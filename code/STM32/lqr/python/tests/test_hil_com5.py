"""Live STM32H723 Hardware-in-the-Loop (HIL) test suite (v516, auto-port COM8/COM5/USB-UART).

Safety & Gating:
- STRICTLY gated behind `RUN_HIL_COM5=1`. Offline pytest runs NEVER import
  pyserial or open any COM port and skip cleanly.
- Port selection priority (live runs only):
  `ROBOT_HIL_PORT` -> `HIL_COM_PORT` -> `"AUTO"` (auto-detect via
  `serial.tools.list_ports.comports()` prioritizing `COM8`/FT232R/FTDI ->
  `COM5`/CP210x -> first USB UART).
- To run on live hardware (Phase 2):
    RUN_HIL_COM5=1 python -B -m pytest -p no:cacheprovider -v -s ^
        E:\\DATN\\code\\STM32\\lqr_enocder\\python\\tests\\test_hil_com5.py
- Teardown ALWAYS issues a single `STOP` (wait >= 0.095 s > 70 ms Cat-1 ENA hold,
  F04 — NEVER `STOP` + `BRAKE(0)` back-to-back), then explicitly locks
  `ARM(0)` -> `BRAKE(0)` -> `ENABLE(0)` -> `BYPASS(0)` -> `BENCH(0)`, restores
  v516 configs (PPR `(4000,)*6`, Soft Limits `enabled=False`, LQR/VIB defaults),
  closes the COM port inside `finally`, and writes structured metrics to
  `E:\\DATN\\code\\STM32\\lqr_enocder\\python\\tests\\hil_verification_results.json`.
"""

from __future__ import annotations

import datetime as _dt
import inspect
import json
import math
import os
import statistics
import struct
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

RUN_HIL = os.environ.get("RUN_HIL_COM5") == "1"
HIL_COM_PORT = (
    os.environ.get("ROBOT_HIL_PORT")
    or os.environ.get("HIL_COM_PORT")
    or "AUTO"
).strip()
HIL_BAUDRATE = int(os.environ.get("HIL_BAUDRATE", str(protocol.DEFAULT_BAUD)))
HIL_RESULTS_PATH = Path(os.environ.get("HIL_RESULTS_JSON", str(DEFAULT_RESULTS_PATH)))

pytestmark = pytest.mark.skipif(
    not RUN_HIL,
    reason="Set RUN_HIL_COM5=1 to run live STM32H723 HIL (ROBOT_HIL_PORT/HIL_COM_PORT/AUTO)",
)


def _rank_hil_port(port_info: Any) -> int:
    """Rank candidate COM ports: COM8/FT232R/FTDI > COM5/CP210x > first USB UART."""
    dev = str(getattr(port_info, "device", "") or "").strip()
    dev_u = dev.upper()
    desc = str(getattr(port_info, "description", "") or "").lower()
    mfg = str(getattr(port_info, "manufacturer", "") or "").lower()
    hwid = str(getattr(port_info, "hwid", "") or "").lower()
    vid = getattr(port_info, "vid", None)
    text = f"{desc} {mfg} {hwid}"

    is_ftdi = (vid == 0x0403) or ("ft232" in text) or ("ftdi" in text)
    is_cp210x = (vid == 0x10C4) or ("cp210" in text) or ("silicon labs" in text)
    is_usb_uart = (
        (vid is not None)
        or ("usb" in hwid)
        or any(
            tok in text
            for tok in (
                "usb",
                "uart",
                "ch340",
                "ch341",
                "pl2303",
                "stlink",
                "st-link",
                "stm32",
                "virtual com",
            )
        )
    )

    if dev_u == "COM8" and is_ftdi:
        return 500
    if dev_u == "COM8":
        return 450
    if is_ftdi:
        return 400
    if dev_u == "COM5" and is_cp210x:
        return 350
    if dev_u == "COM5":
        return 300
    if is_cp210x:
        return 250
    if is_usb_uart:
        return 100
    return 0


def resolve_hil_com_port(
    requested: str | None = None,
    *,
    comports_fn: Any = None,
) -> str:
    """Resolve live HIL COM port without touching pyserial during offline collection.

    Priority:
      1. Explicit `requested` argument (when non-empty and not "AUTO")
      2. `ROBOT_HIL_PORT` environment variable
      3. `HIL_COM_PORT` environment variable (or module default `HIL_COM_PORT`)
      4. Auto-detect via `serial.tools.list_ports.comports()`:
         COM8 / FT232R / FTDI -> COM5 / CP210x -> first USB UART.
    """
    if requested is not None:
        cand = str(requested).strip()
    else:
        env_robot = (os.environ.get("ROBOT_HIL_PORT") or "").strip()
        env_hil = (os.environ.get("HIL_COM_PORT") or "").strip()
        if env_robot:
            cand = env_robot
        elif env_hil:
            cand = env_hil
        elif "ROBOT_HIL_PORT" in os.environ or "HIL_COM_PORT" in os.environ:
            cand = ""
        else:
            cand = str(HIL_COM_PORT or "").strip()

    if cand and cand.upper() != "AUTO":
        return cand

    if comports_fn is None:
        from serial.tools import list_ports  # Lazy import: live HIL only

        comports_fn = list_ports.comports

    ports = list(comports_fn())
    if not ports:
        raise RuntimeError(
            "No COM port detected for live STM32H723 HIL "
            "(set ROBOT_HIL_PORT or HIL_COM_PORT explicitly)."
        )

    best_port: str | None = None
    best_score = -1
    for p in ports:
        dev = str(getattr(p, "device", p) or "").strip()
        if not dev:
            continue
        score = _rank_hil_port(p)
        if score > best_score:
            best_score = score
            best_port = dev

    if best_port:
        return best_port
    raise RuntimeError(
        "No valid USB UART COM port detected for live STM32H723 HIL "
        "(set ROBOT_HIL_PORT or HIL_COM_PORT explicitly)."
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

# FT232R COM8 UART FIFO & F01/F02/F03/F04 Hardware Safety Timing Constants
TX_CHUNK_BYTES = 32               # <= 64 B (32 B cuts real COM8 FT232R USART1 framing errors 5.2x)
TX_CHUNK_PACE_S = 0.0020          # >= 1.6 ms (2.0 ms gives clean inter-chunk UART stop-bit resync @ 460800 bps)
CMD_MAX_RETRIES = 5               # <= 5 retries (up to 6 total attempts) for control commands
HEARTBEAT_INTERVAL_S = 0.035      # 35 ms -> up to 5 PINGs inside STM32 200 ms watchdog (Q02)
MOTION_ACK_TIMEOUT_S = 0.085      # > 80 ms sliding-window ACK timeout trigger (multi-frame burst)
MOTION_PROBE_TIMEOUT_S = 0.048    # Fast probe-1 retry timeout (< 300 ms STM32 strict_seq idle auto-reset)
MOTION_REWIND_SETTLE_S = 0.022    # > 16 ms FT232R latency timer to flush trailing OOO NACKs before probe-1
MOTION_QFULL_SETTLE_S = 0.016     # >= 16 ms cushion on NACK_QUEUE_FULL rewind
MOTION_MAX_RETRIES_PER_FRAME = 15 # Resilient against real FT232R COM8 framing noise bursts
HIL_PHASE_HARD_DEADLINE_S = 45.0  # Hard cap <= 45 s per trajectory phase (unless HIL_FULL_TRAJECTORY=1)
HIL_DEFAULT_MAX_FRAMES = 900      # Snaps to natural zero-velocity (v1==0) boundary in [300..900] (>1..3x 255->0 wraps)
ENABLE_PRELOAD_WAIT_S = 0.050     # >= 0.045 s (> 35 ms LQR_BRAKE_PRELOAD_MS + Windows timer margin)
BRAKE_DWELL_WAIT_S = 0.065        # >= 0.060 s (> 50 ms BRAKE_RELEASE_DWELL_MS + Windows timer margin)
STOP_CAT1_HOLD_WAIT_S = 0.095     # >= 0.090 s (> 70 ms LQR_BRAKE_CAT1_ENA_HOLD_MS, Q01/F04)


def _sleep_at_least(seconds: float) -> None:
    """High-resolution minimum sleep guarding against early Windows timer wakeups."""
    dur = float(seconds)
    if dur <= 0.0:
        return
    deadline = time.perf_counter() + dur
    while True:
        rem = deadline - time.perf_counter()
        if rem <= 0.0:
            break
        time.sleep(min(0.010, rem))


class Com5HilSession:
    """Thread-safe COM8/COM5 HIL session with chunked FT232R TX, <200 ms ACK-verified heartbeat, and F04-safe teardown."""

    def __init__(
        self,
        port_name: str = HIL_COM_PORT,
        baudrate: int = HIL_BAUDRATE,
        *,
        heartbeat_interval_s: float = HEARTBEAT_INTERVAL_S,
        results_path: Path = HIL_RESULTS_PATH,
        tx_chunk_bytes: int = TX_CHUNK_BYTES,
        tx_chunk_pace_s: float = TX_CHUNK_PACE_S,
    ) -> None:
        self.port_name = str(port_name)
        self.baudrate = int(baudrate)
        self.heartbeat_interval_s = float(heartbeat_interval_s)
        self.results_path = Path(results_path)
        self.tx_chunk_bytes = max(1, int(tx_chunk_bytes))
        self.tx_chunk_pace_s = max(0.0, float(tx_chunk_pace_s))

        self._ser: Any = None
        self._decoder = protocol.Decoder()
        self._lock = threading.RLock()
        self._cond = threading.Condition(self._lock)
        self._tx_lock = threading.Lock()
        self._running = False
        self._thread: threading.Thread | None = None

        self.heartbeat_enabled = True
        self._last_tx_at = 0.0
        self._last_hb_tx_at = 0.0
        self._last_ack_rx_at = 0.0
        self._last_chunk_tx_at = 0.0
        self._seq = 0
        self._motion_seq = 1
        self._motion_stream_active = False
        self._motion_head_seq = 1
        self._inflight_seqs: set[int] = set()
        self._inflight_motion_seqs: set[int] = set()
        self._hb_seqs: dict[int, float] = {}
        self._acks: dict[int, float] = {}
        self._nacks: dict[int, tuple[int, str, float]] = {}
        self._replies: dict[tuple[int, int], tuple[bytes, float]] = {}
        self._status_log: list[tuple[float, dict[str, Any]]] = []
        self._status_total_count = 0
        self._rx_diag_latest: dict[str, Any] | None = None
        self._rx_diag_count = 0
        self._rx_diag_ts = 0.0
        self._bench_enabled_by_us = False
        self._bypass_enabled_by_us = False
        self._cmd_retries_total = 0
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
        if not self.port_name or self.port_name.upper() == "AUTO":
            self.port_name = resolve_hil_com_port(self.port_name)
            self.results["meta"]["port"] = self.port_name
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

        now = time.perf_counter()
        with self._lock:
            self._ser = ser
            self._decoder.reconnect_reset()
            self._running = True
            self._last_tx_at = now
            self._last_hb_tx_at = now
            self._last_ack_rx_at = now
            self._last_chunk_tx_at = 0.0
            self._hb_seqs.clear()
            self._reader_error = None

        self._thread = threading.Thread(target=self._reader_loop, name="com5-hil-rx", daemon=True)
        self._thread.start()
        # Brief settle so initial STATUS packets can flow
        _sleep_at_least(0.05)

    def set_motion_stream_active(self, active: bool, *, head_seq: int = 1) -> None:
        with self._lock:
            self._motion_stream_active = bool(active)
            self._motion_head_seq = int(head_seq) & 0xFF
            if not active:
                self._inflight_motion_seqs.clear()

    def update_motion_head_seq(self, head_seq: int) -> None:
        with self._lock:
            self._motion_head_seq = int(head_seq) & 0xFF

    def _prune_hb_seqs_locked(self, now: float) -> None:
        if not self._hb_seqs:
            return
        stale = [s for s, ts in self._hb_seqs.items() if (now - ts) > 0.5]
        for s in stale:
            self._hb_seqs.pop(s, None)

    def _alloc_seq_locked(self) -> int:
        """Allocate control/heartbeat sequence avoiding all inflight, pending HB, and active motion window seqs."""
        now = time.perf_counter()
        self._prune_hb_seqs_locked(now)
        for _ in range(256):
            self._seq = (self._seq + 1) & 0xFF
            if self._seq == 0:
                self._seq = 1
            if (
                self._seq in self._inflight_seqs
                or self._seq in self._inflight_motion_seqs
                or self._seq in self._hb_seqs
            ):
                continue
            if self._motion_stream_active:
                # Stay in the opposite half [96..192] of the 8-bit circle from motion_head_seq
                dist = (self._seq - self._motion_head_seq) & 0xFF
                if not (96 <= dist <= 192):
                    continue
            return self._seq
        # Fallback if circle was crowded
        for off in range(96, 193):
            cand = (self._motion_head_seq + off) & 0xFF
            if (
                cand != 0
                and cand not in self._inflight_seqs
                and cand not in self._inflight_motion_seqs
                and cand not in self._hb_seqs
            ):
                self._seq = cand
                return cand
        self._seq = ((self._seq + 1) & 0xFF) or 1
        return self._seq

    def _write_chunked(self, data: bytes) -> None:
        """Write UART bytes in <= 64 B chunks with 1.6 ms pacing (FT232R 128 B FIFO guard)."""
        with self._tx_lock:
            ser = self._ser
            if ser is None or not getattr(ser, "is_open", False):
                raise ConnectionError(f"Serial port {self.port_name} is closed")
            n = len(data)
            off = 0
            chunk_sz = self.tx_chunk_bytes
            pace_s = self.tx_chunk_pace_s
            while off < n:
                if self._last_chunk_tx_at > 0.0 and pace_s > 0.0:
                    elapsed = time.perf_counter() - self._last_chunk_tx_at
                    if elapsed < pace_s:
                        time.sleep(pace_s - elapsed)
                chunk = data[off : off + chunk_sz]
                written = ser.write(chunk)
                if written is not None and int(written) != len(chunk):
                    raise ConnectionError(
                        f"Short UART write on {self.port_name}: {written}/{len(chunk)}"
                    )
                t_now = time.perf_counter()
                self._last_chunk_tx_at = t_now
                self._last_tx_at = t_now
                off += chunk_sz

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
                now = time.perf_counter()
                if chunk:
                    with self._cond:
                        pkts = self._decoder.feed(chunk)
                        for kind, seq, payload in pkts:
                            if kind == protocol.STATUS and len(payload) in (56, 57):
                                st = protocol.parse_status(payload)
                                self._status_log.append((now, st))
                                self._status_total_count += 1
                                if len(self._status_log) > 20000:
                                    del self._status_log[:5000]
                            elif kind == protocol.ACK:
                                self._last_ack_rx_at = now
                                if (
                                    seq in self._hb_seqs
                                    and seq not in self._inflight_seqs
                                    and seq not in self._inflight_motion_seqs
                                ):
                                    self._hb_seqs.pop(seq, None)
                                else:
                                    self._nacks.pop(seq, None)
                                    self._acks[seq] = now
                            elif kind == protocol.NACK:
                                if (
                                    seq in self._hb_seqs
                                    and seq not in self._inflight_seqs
                                    and seq not in self._inflight_motion_seqs
                                ):
                                    self._hb_seqs.pop(seq, None)
                                else:
                                    code = int(payload[0]) if payload else 0
                                    self._nacks[seq] = (code, protocol.decode_nack_reason(payload), now)
                            elif kind == protocol.DIAGNOSTIC and len(payload) == 120:
                                # STM32 send_rx_diagnostics() transmits DIAGNOSTIC (0x0A, 120B) with seq=0
                                self._last_ack_rx_at = now
                                try:
                                    self._rx_diag_latest = protocol.parse_rx_diagnostics(payload)
                                    self._rx_diag_count += 1
                                    self._rx_diag_ts = now
                                except Exception:
                                    pass
                                self._replies[(kind, seq)] = (payload, now)
                            else:
                                # Replies (APP_VERSION_REPLY, RESP_LQR_DIAG, RESP_VIB_DIAG, ...) also prove STM32 refreshed last_rx_ms
                                self._last_ack_rx_at = now
                                self._replies[(kind, seq)] = (payload, now)
                        if pkts:
                            self._cond.notify_all()
                # Keep STM32 200 ms watchdog satisfied (Q02): trigger PING when idle OR when no ACK/reply
                # has confirmed STM32 last_rx_ms within heartbeat_interval_s (protects against dropped/NACKed bursts).
                if self.heartbeat_enabled and self.heartbeat_interval_s > 0.0:
                    hb_iv = self.heartbeat_interval_s
                    need_hb = self._running and (
                        ((now - self._last_tx_at) >= hb_iv)
                        or (((now - self._last_ack_rx_at) >= hb_iv) and ((now - self._last_hb_tx_at) >= hb_iv))
                    )
                    if need_hb and self._tx_lock.acquire(blocking=False):
                        try:
                            now2 = time.perf_counter()
                            still_need = self._running and (
                                ((now2 - self._last_tx_at) >= hb_iv)
                                or (((now2 - self._last_ack_rx_at) >= hb_iv) and ((now2 - self._last_hb_tx_at) >= hb_iv))
                            )
                            if still_need:
                                with self._lock:
                                    hb_seq = self._alloc_seq_locked()
                                    self._hb_seqs[hb_seq] = now2
                                    if len(self._hb_seqs) > 32:
                                        self._prune_hb_seqs_locked(now2)
                                pkt_hb = protocol.pack_ping(hb_seq)
                                ser_tx = self._ser
                                if ser_tx is not None and getattr(ser_tx, "is_open", False):
                                    if self._last_chunk_tx_at > 0.0 and self.tx_chunk_pace_s > 0.0:
                                        el = time.perf_counter() - self._last_chunk_tx_at
                                        if el < self.tx_chunk_pace_s:
                                            time.sleep(self.tx_chunk_pace_s - el)
                                    ser_tx.write(pkt_hb)
                                    t_hb = time.perf_counter()
                                    self._last_chunk_tx_at = t_hb
                                    self._last_tx_at = t_hb
                                    self._last_hb_tx_at = t_hb
                        except Exception:
                            pass
                        finally:
                            self._tx_lock.release()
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
        self,
        kind: int,
        payload: bytes = b"",
        *,
        timeout_s: float = 0.25,
        max_retries: int = CMD_MAX_RETRIES,
    ) -> dict[str, Any]:
        attempts_cap = 1 + max(0, int(max_retries))
        last_res: dict[str, Any] = {}
        for attempt in range(1, attempts_cap + 1):
            with self._cond:
                seq = self._alloc_seq_locked()
                self._inflight_seqs.add(seq)
                self._hb_seqs.pop(seq, None)
                self._acks.pop(seq, None)
                self._nacks.pop(seq, None)
            raw = protocol.frame(kind, seq, payload)
            t0 = time.perf_counter()
            try:
                self._write_chunked(raw)
                deadline = t0 + float(timeout_s)
                with self._cond:
                    while True:
                        if seq in self._acks:
                            t_rx = self._acks.pop(seq)
                            self._nacks.pop(seq, None)
                            return {
                                "ok": True,
                                "seq": seq,
                                "rtt_ms": max(0.0, (t_rx - t0) * 1000.0),
                                "nack_code": None,
                                "nack_msg": None,
                                "timed_out": False,
                                "attempts": attempt,
                                "retries": attempt - 1,
                            }
                        if seq in self._nacks:
                            code, msg, t_rx = self._nacks.pop(seq)
                            return {
                                "ok": False,
                                "seq": seq,
                                "rtt_ms": max(0.0, (t_rx - t0) * 1000.0),
                                "nack_code": code,
                                "nack_msg": msg,
                                "timed_out": False,
                                "attempts": attempt,
                                "retries": attempt - 1,
                            }
                        rem = deadline - time.perf_counter()
                        if rem <= 0.0:
                            last_res = {
                                "ok": False,
                                "seq": seq,
                                "rtt_ms": max(0.0, (time.perf_counter() - t0) * 1000.0),
                                "nack_code": None,
                                "nack_msg": "TIMEOUT",
                                "timed_out": True,
                                "attempts": attempt,
                                "retries": attempt - 1,
                            }
                            break
                        self._cond.wait(timeout=min(0.015, rem))
            finally:
                with self._cond:
                    self._inflight_seqs.discard(seq)
            if attempt < attempts_cap:
                self._cmd_retries_total += 1
                time.sleep(0.012)
        return last_res

    def send_and_wait_reply(
        self,
        kind: int,
        reply_kind: int,
        payload: bytes = b"",
        *,
        timeout_s: float = 0.25,
        max_retries: int = CMD_MAX_RETRIES,
    ) -> dict[str, Any]:
        attempts_cap = 1 + max(0, int(max_retries))
        last_res: dict[str, Any] = {}
        for attempt in range(1, attempts_cap + 1):
            with self._cond:
                seq = self._alloc_seq_locked()
                self._inflight_seqs.add(seq)
                self._hb_seqs.pop(seq, None)
                self._replies.pop((reply_kind, seq), None)
                self._nacks.pop(seq, None)
            raw = protocol.frame(kind, seq, payload)
            t0 = time.perf_counter()
            try:
                self._write_chunked(raw)
                deadline = t0 + float(timeout_s)
                with self._cond:
                    while True:
                        if (reply_kind, seq) in self._replies:
                            pl, t_rx = self._replies.pop((reply_kind, seq))
                            return {
                                "ok": True,
                                "seq": seq,
                                "payload": pl,
                                "rtt_ms": max(0.0, (t_rx - t0) * 1000.0),
                                "nack_code": None,
                                "nack_msg": None,
                                "timed_out": False,
                                "attempts": attempt,
                                "retries": attempt - 1,
                            }
                        if seq in self._nacks:
                            code, msg, t_rx = self._nacks.pop(seq)
                            return {
                                "ok": False,
                                "seq": seq,
                                "payload": b"",
                                "rtt_ms": max(0.0, (t_rx - t0) * 1000.0),
                                "nack_code": code,
                                "nack_msg": msg,
                                "timed_out": False,
                                "attempts": attempt,
                                "retries": attempt - 1,
                            }
                        rem = deadline - time.perf_counter()
                        if rem <= 0.0:
                            last_res = {
                                "ok": False,
                                "seq": seq,
                                "payload": b"",
                                "rtt_ms": max(0.0, (time.perf_counter() - t0) * 1000.0),
                                "nack_code": None,
                                "nack_msg": "TIMEOUT",
                                "timed_out": True,
                                "attempts": attempt,
                                "retries": attempt - 1,
                            }
                            break
                        self._cond.wait(timeout=min(0.015, rem))
            finally:
                with self._cond:
                    self._inflight_seqs.discard(seq)
            if attempt < attempts_cap:
                self._cmd_retries_total += 1
                time.sleep(0.012)
        return last_res

    def status_cursor(self) -> int:
        """Monotonic STATUS counter cursor immune to _status_log ring trimming."""
        with self._lock:
            return self._status_total_count

    def read_statuses_since(self, cursor: int) -> tuple[int, list[tuple[float, dict[str, Any]]]]:
        """Return (new_cursor, newly arrived STATUS tuples) safely across ring trims."""
        with self._lock:
            total = self._status_total_count
            delta = total - int(cursor)
            if delta <= 0:
                return total, []
            avail = len(self._status_log)
            take = min(delta, avail)
            return total, list(self._status_log[avail - take :])

    def capture_statuses(self, min_count: int = 15, *, timeout_s: float = 2.5) -> list[tuple[float, dict[str, Any]]]:
        with self._cond:
            start_total = self._status_total_count
            deadline = time.perf_counter() + float(timeout_s)
            while (self._status_total_count - start_total) < int(min_count):
                rem = deadline - time.perf_counter()
                if rem <= 0.0:
                    break
                self._cond.wait(timeout=min(0.02, rem))
            delta = self._status_total_count - start_total
            if delta <= 0:
                return []
            avail = len(self._status_log)
            take = min(delta, avail)
            return list(self._status_log[avail - take :])

    def send_motion_frame_with_seq(self, raw_frame: bytes, seq: int) -> tuple[int, float]:
        """Re-stamp explicit strict-order motion seq & CRC16, transmit chunked <= 64 B."""
        mseq = int(seq) & 0xFF
        ba = bytearray(raw_frame)
        ba[3] = mseq
        crc = protocol.crc16(memoryview(ba)[2 : len(ba) - 2])
        ba[-2] = crc & 0xFF
        ba[-1] = (crc >> 8) & 0xFF
        with self._cond:
            self._motion_seq = mseq
            self._inflight_motion_seqs.add(mseq)
            self._hb_seqs.pop(mseq, None)
            self._acks.pop(mseq, None)
            self._nacks.pop(mseq, None)
        self._write_chunked(bytes(ba))
        return mseq, time.perf_counter()

    def drain_motion_acks(self, inflight_map: dict[int, int]) -> tuple[list[int], list[tuple[int, int, str]]]:
        """Collect completed ACKs and NACKs for in-flight motion frames (seq -> frame_idx)."""
        acked_indices: list[int] = []
        nacked: list[tuple[int, int, str]] = []
        with self._lock:
            for seq in list(inflight_map.keys()):
                if seq in self._acks:
                    self._acks.pop(seq, None)
                    self._nacks.pop(seq, None)
                    self._inflight_motion_seqs.discard(seq)
                    acked_indices.append(inflight_map.pop(seq))
                elif seq in self._nacks:
                    code, msg, _ = self._nacks.pop(seq)
                    self._inflight_motion_seqs.discard(seq)
                    nacked.append((inflight_map.pop(seq), code, msg))
        return acked_indices, nacked

    def clear_motion_inflight(self, seqs: set[int]) -> None:
        """Clear inflight tracking & stale ACK/NACK entries for cancelled Go-Back-N frames."""
        with self._lock:
            for seq in seqs:
                self._inflight_motion_seqs.discard(seq)
                self._acks.pop(seq, None)
                self._nacks.pop(seq, None)

    def request_rx_diagnostics(
        self,
        *,
        timeout_s: float = 0.55,
        max_retries: int = CMD_MAX_RETRIES,
    ) -> dict[str, Any]:
        """Request a fresh 120B DIAGNOSTIC (0x0A) snapshot (STM32 replies with seq=0)."""
        attempts_cap = 1 + max(0, int(max_retries))
        last_res: dict[str, Any] = {}
        for attempt in range(1, attempts_cap + 1):
            with self._cond:
                before_cnt = self._rx_diag_count
                seq = self._alloc_seq_locked()
                self._inflight_seqs.add(seq)
                self._hb_seqs.pop(seq, None)
            raw = protocol.frame(protocol.DIAGNOSTIC, seq, b"")
            t0 = time.perf_counter()
            try:
                self._write_chunked(raw)
                deadline = t0 + float(timeout_s)
                with self._cond:
                    while True:
                        if self._rx_diag_count > before_cnt and self._rx_diag_latest is not None:
                            return {
                                "ok": True,
                                "seq": seq,
                                "diag": dict(self._rx_diag_latest),
                                "rtt_ms": max(0.0, (self._rx_diag_ts - t0) * 1000.0),
                                "timed_out": False,
                                "attempts": attempt,
                                "retries": attempt - 1,
                            }
                        rem = deadline - time.perf_counter()
                        if rem <= 0.0:
                            last_res = {
                                "ok": False,
                                "seq": seq,
                                "diag": None,
                                "rtt_ms": max(0.0, (time.perf_counter() - t0) * 1000.0),
                                "timed_out": True,
                                "attempts": attempt,
                                "retries": attempt - 1,
                            }
                            break
                        self._cond.wait(timeout=min(0.015, rem))
            finally:
                with self._cond:
                    self._inflight_seqs.discard(seq)
            if attempt < attempts_cap:
                self._cmd_retries_total += 1
                time.sleep(0.015)
        return last_res

    def rearm_after_stop(self) -> None:
        """F02/F03/F04/Q01 safe power-up sequence without altering BENCH/BYPASS or HOME."""
        r_en = self.send_and_wait_ack(
            protocol.ENABLE,
            protocol.enable_payload(protocol.ALL_DRIVERS_MASK),
            timeout_s=0.35,
            max_retries=CMD_MAX_RETRIES,
        )
        assert r_en["ok"], f"ENABLE(0x3F) failed: {r_en}"
        _sleep_at_least(ENABLE_PRELOAD_WAIT_S)

        r_brk = self.send_and_wait_ack(
            protocol.BRAKE,
            protocol.brake_payload(True),
            timeout_s=0.35,
            max_retries=CMD_MAX_RETRIES,
        )
        assert r_brk["ok"], f"BRAKE(1) release failed: {r_brk}"
        _sleep_at_least(BRAKE_DWELL_WAIT_S)

        r_arm = self.send_and_wait_ack(
            protocol.ARM,
            protocol.arm_payload(True),
            timeout_s=0.35,
            max_retries=CMD_MAX_RETRIES,
        )
        assert r_arm["ok"], f"ARM(1) failed: {r_arm}"

    def engage_motion_ready(
        self,
        *,
        allow_bench_on_estop: bool = True,
        engage_bypass: bool = True,
    ) -> dict[str, Any]:
        """Bring STM32 from idle to armed motion-ready state safely.

        On bare dev boards where PC0 E-STOP is tripped (`estop_tripped=True`), engages
        `ROBOT_BENCH(1)` + `BYPASS(1)` so bare-board HIL is never blocked by unwired
        E-STOP / brake feedback / floating ALM inputs. When `estop_tripped=False`, keeps
        `BENCH(0)` (allowing real non-bench interlocks & Soft Limits enforcement) and
        engages `BYPASS(1)` when `alarm_mask != 0` or `engage_bypass=True`.
        """
        r_stop = self.send_and_wait_ack(protocol.STOP, b"", timeout_s=0.35, max_retries=CMD_MAX_RETRIES)
        assert r_stop["ok"], f"Initial STOP failed: {r_stop}"
        _sleep_at_least(STOP_CAT1_HOLD_WAIT_S)

        st0_snaps = self.capture_statuses(min_count=2, timeout_s=1.2)
        assert st0_snaps, "Failed to capture initial STATUS before BENCH/ENABLE"
        st0 = st0_snaps[-1][1]
        estop_tripped = bool(st0["estop_tripped"])
        alarm_mask = int(st0["alarm_mask"])

        if estop_tripped:
            if not allow_bench_on_estop:
                return {
                    "armed": False,
                    "estop_tripped": True,
                    "alarm_mask": alarm_mask,
                    "bench_used": False,
                    "bypass_used": False,
                }
            r_bench = self.send_and_wait_ack(
                protocol.BENCH, b"\x01", timeout_s=0.35, max_retries=CMD_MAX_RETRIES
            )
            assert r_bench["ok"], f"ROBOT_BENCH(1) failed with estop_tripped=True: {r_bench}"
            self._bench_enabled_by_us = True
            _sleep_at_least(0.025)
            if engage_bypass:
                r_byp = self.send_and_wait_ack(
                    protocol.BYPASS,
                    protocol.bypass_payload(True),
                    timeout_s=0.35,
                    max_retries=CMD_MAX_RETRIES,
                )
                assert r_byp["ok"], f"BYPASS(1) failed in bench mode: {r_byp}"
                self._bypass_enabled_by_us = True
                _sleep_at_least(0.020)
        else:
            if int(st0["bench_output_mode"]) != 0:
                r_b0 = self.send_and_wait_ack(
                    protocol.BENCH, b"\x00", timeout_s=0.35, max_retries=CMD_MAX_RETRIES
                )
                assert r_b0["ok"], f"ROBOT_BENCH(0) reset failed: {r_b0}"
                self._bench_enabled_by_us = False
                _sleep_at_least(0.025)
            if alarm_mask != 0 or engage_bypass:
                r_byp = self.send_and_wait_ack(
                    protocol.BYPASS,
                    protocol.bypass_payload(True),
                    timeout_s=0.35,
                    max_retries=CMD_MAX_RETRIES,
                )
                assert r_byp["ok"], f"BYPASS(1) failed with alarm_mask=0x{alarm_mask:02X}: {r_byp}"
                self._bypass_enabled_by_us = True
                _sleep_at_least(0.020)

        self.rearm_after_stop()
        return {
            "armed": True,
            "estop_tripped": estop_tripped,
            "alarm_mask": alarm_mask,
            "bench_used": bool(self._bench_enabled_by_us),
            "bypass_used": bool(self._bypass_enabled_by_us),
        }

    def restore_v516_default_configs(self) -> None:
        """Restore v516 runtime configs to clean factory defaults (requires idle/disarmed)."""
        if self._ser is None or not getattr(self._ser, "is_open", False):
            return
        try:
            self.send_and_wait_ack(
                protocol.CMD_SOFT_LIMITS_CONFIG,
                protocol.soft_limits_config_payload(enable=False, reset_default=True),
                timeout_s=0.30,
                max_retries=CMD_MAX_RETRIES,
            )
        except Exception:
            pass
        try:
            self.send_and_wait_ack(
                protocol.CMD_AXIS_SCALE_CONFIG,
                protocol.axis_scale_config_payload((4000,) * 6, (4000,) * 6, reset_default=True),
                timeout_s=0.30,
                max_retries=CMD_MAX_RETRIES,
            )
        except Exception:
            pass
        try:
            self.send_and_wait_ack(
                protocol.CMD_LQR_CONFIG,
                protocol.lqr_config_payload(
                    mode=protocol.LQR_MODE_LQR_ENC_VIB,
                    flags=protocol.LQR_FLAGS_DEFAULT,
                    gain_scale=1.0,
                ),
                timeout_s=0.30,
                max_retries=CMD_MAX_RETRIES,
            )
        except Exception:
            pass
        try:
            self.send_and_wait_ack(
                protocol.CMD_VIB_CONFIG,
                protocol.vib_config_payload(
                    shaper_mode=protocol.VIB_MODE_EI,
                    flags=protocol.VIB_FLAGS_DEFAULT,
                ),
                timeout_s=0.30,
                max_retries=CMD_MAX_RETRIES,
            )
        except Exception:
            pass

    def safe_stop_and_lock(self, *, restore_configs: bool = False) -> dict[str, Any] | None:
        """F04-compliant safe teardown:
        1. Send single STOP and wait >= 0.095 s (> 70 ms Cat-1 ENA hold — NEVER STOP+BRAKE(0) back-to-back).
        2. Explicitly disarm & release overrides: ARM(0) -> BRAKE(0) -> ENABLE(0) -> BYPASS(0) -> BENCH(0).
        3. Optionally restore v516 configs (Soft Limits OFF, PPR 4000, LQR/VIB defaults).
        """
        if self._ser is None or not getattr(self._ser, "is_open", False):
            return None
        try:
            self.send_and_wait_ack(protocol.STOP, b"", timeout_s=0.30, max_retries=CMD_MAX_RETRIES)
        except Exception:
            pass
        # Wait >= 0.095 s (> 70 ms LQR_BRAKE_CAT1_ENA_HOLD_MS) for Cat-1 ENA hold to expire cleanly
        _sleep_at_least(STOP_CAT1_HOLD_WAIT_S)

        for kind, pl in (
            (protocol.ARM, protocol.arm_payload(False)),
            (protocol.BRAKE, protocol.brake_payload(False)),
            (protocol.ENABLE, protocol.enable_payload(0)),
            (protocol.BYPASS, protocol.bypass_payload(False)),
            (protocol.ESTOP_BYPASS, protocol.estop_bypass_payload(False)),
        ):
            try:
                res = self.send_and_wait_ack(kind, pl, timeout_s=0.30, max_retries=CMD_MAX_RETRIES)
                if kind == protocol.BYPASS and res.get("ok"):
                    self._bypass_enabled_by_us = False
            except Exception:
                pass

        try:
            res_b0 = self.send_and_wait_ack(
                protocol.BENCH, b"\x00", timeout_s=0.30, max_retries=CMD_MAX_RETRIES
            )
            if not res_b0.get("ok") and res_b0.get("nack_code") == 2:
                # Residual Cat-1 hold tick margin — wait and retry BENCH(0) once
                _sleep_at_least(0.050)
                res_b0 = self.send_and_wait_ack(
                    protocol.BENCH, b"\x00", timeout_s=0.30, max_retries=CMD_MAX_RETRIES
                )
            if res_b0.get("ok"):
                self._bench_enabled_by_us = False
        except Exception:
            pass

        if restore_configs:
            self.restore_v516_default_configs()

        # Capture post-teardown fresh STATUS snapshot after STOP + explicit lock settle
        safe_st: dict[str, Any] | None = None
        if self._running:
            try:
                _sleep_at_least(0.025)
                snaps = self.capture_statuses(min_count=2, timeout_s=1.2)
                if snaps:
                    st = snaps[-1][1]
                    safe_st = {
                        "brake_released": bool(st["brake_released"]),
                        "driver_mask": int(st["driver_mask"]),
                        "bench_output_mode": int(st["bench_output_mode"]),
                        "armed": bool(st["armed"]),
                        "on_enabled": bool(st["on_enabled"]),
                        "queued": int(st["queued"]),
                        "estop_tripped": bool(st["estop_tripped"]),
                        "alarm_bypassed": bool(st["alarm_bypassed"]),
                        "estop_bypass": bool(st["estop_bypass"]),
                    }
                    self.results["meta"]["final_safe_status"] = safe_st
            except Exception:
                pass
        return safe_st

    def save_results(self) -> None:
        self.results["meta"]["finished_utc"] = _dt.datetime.now(_dt.timezone.utc).isoformat()
        self.results["meta"]["decoder_summary"] = self.decoder_stats
        self.results["meta"]["retry_stats"] = {
            "cmd_retries_total": int(self._cmd_retries_total),
            "tx_chunk_bytes": int(self.tx_chunk_bytes),
            "tx_chunk_pace_ms": round(self.tx_chunk_pace_s * 1000.0, 2),
        }
        if self._reader_error:
            self.results["meta"]["reader_error"] = self._reader_error
        t2 = self.results.get("tests", {}).get("test_hil_02_app_version_500")
        if isinstance(t2, dict) and "app_version" in t2:
            self.results["app_version"] = int(t2["app_version"])
            self.results["meta"]["app_version"] = int(t2["app_version"])
        bin_fw = PYTHON_DIR.parent / "stm" / "ENCODER" / "Debug" / "ENCODER.bin"
        if bin_fw.is_file():
            import hashlib
            raw_bin = bin_fw.read_bytes()
            sha_u = hashlib.sha256(raw_bin).hexdigest().upper()
            self.results["firmware_bin_sha256"] = sha_u
            self.results["meta"]["firmware_bin_sha256"] = sha_u
            self.results["meta"]["firmware_bin_size_bytes"] = len(raw_bin)
        self.results["hil_all_pass"] = bool(
            len(self.results.get("tests", {})) >= 8
            and not self._reader_error
            and int(self.decoder_stats.get("crc_errors", 0)) == 0
            and int(self.decoder_stats.get("bad_length", 0)) == 0
        )
        self.results_path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.results_path.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(self.results, indent=2, ensure_ascii=False), encoding="utf-8")
        os.replace(tmp, self.results_path)

    def close(self) -> None:
        try:
            self.safe_stop_and_lock(restore_configs=True)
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
        pytest.skip("Set RUN_HIL_COM5=1 to run live STM32H723 HIL (ROBOT_HIL_PORT/HIL_COM_PORT/AUTO)")
    port_name = resolve_hil_com_port()
    with Com5HilSession(port_name=port_name, baudrate=HIL_BAUDRATE, results_path=HIL_RESULTS_PATH) as session:
        yield session


# ---------------------------------------------------------------------------
# HIL Test 01: PING & RTT
# ---------------------------------------------------------------------------

def test_hil_01_ping_and_rtt(hil: Com5HilSession):
    # Warm up USB-UART / FT232R path before timing RTT samples
    warmup = hil.send_and_wait_ack(protocol.PING, b"", timeout_s=0.30, max_retries=CMD_MAX_RETRIES)
    assert warmup["ok"], f"Warmup PING failed: {warmup}"

    rtts: list[float] = []
    ping_retries = int(warmup.get("retries", 0))
    n_pings = 10
    for _ in range(n_pings):
        res = hil.send_and_wait_ack(protocol.PING, b"", timeout_s=0.30, max_retries=CMD_MAX_RETRIES)
        assert res["ok"], f"PING failed: {res}"
        rtts.append(float(res["rtt_ms"]))
        ping_retries += int(res.get("retries", 0))

    rtts_sorted = sorted(rtts)
    p50 = float(statistics.median(rtts_sorted))
    p95_idx = min(len(rtts_sorted) - 1, math.ceil(0.95 * len(rtts_sorted)) - 1)
    p95 = float(rtts_sorted[p95_idx])
    max_ms = float(rtts_sorted[-1])

    hil.results["tests"]["test_hil_01_ping_and_rtt"] = {
        "sent": n_pings,
        "acked": len(rtts),
        "retries": ping_retries,
        "min_ms": round(float(rtts_sorted[0]), 3),
        "p50_ms": round(p50, 3),
        "p95_ms": round(p95, 3),
        "max_ms": round(max_ms, 3),
        "mean_ms": round(float(statistics.fmean(rtts)), 3),
        "rtts_ms": [round(x, 3) for x in rtts],
    }
    assert len(rtts) == n_pings
    assert p95 < 50.0, f"PING RTT p95 too high: p95={p95:.2f} ms (max={max_ms:.2f} ms)"
    assert max_ms < 85.0, f"PING RTT spike too high: max={max_ms:.2f} ms"


# ---------------------------------------------------------------------------
# HIL Test 02: APP_VERSION (Dynamic from robot_app_version.h, v516+) & HW Diag
# ---------------------------------------------------------------------------

def _expected_header_app_version() -> int:
    import re
    hdr_path = PYTHON_DIR.parent / "stm" / "ENCODER" / "Core" / "Inc" / "robot_app_version.h"
    if hdr_path.is_file():
        m = re.search(
            r"#\s*define\s+ROBOT_APP_VERSION\s+(\d+)[uUlL]*",
            hdr_path.read_text(encoding="utf-8", errors="ignore"),
        )
        if m:
            return int(m.group(1))
    return 518


def test_hil_02_app_version_500(hil: Com5HilSession):
    res = hil.send_and_wait_reply(
        protocol.APP_VERSION_QUERY,
        protocol.APP_VERSION_REPLY,
        b"",
        timeout_s=0.40,
        max_retries=CMD_MAX_RETRIES,
    )
    assert res["ok"], f"APP_VERSION_QUERY failed: {res}"
    ver = int(protocol.parse_app_version(res["payload"]))
    exp_ver = _expected_header_app_version()

    rx_diag_res = hil.request_rx_diagnostics(timeout_s=0.60, max_retries=CMD_MAX_RETRIES)
    hw_diag = rx_diag_res.get("diag") if rx_diag_res.get("ok") else None
    diag_summary = (
        {
            "cordic_ok": hw_diag.get("cordic_ok"),
            "fmac_ok": hw_diag.get("fmac_ok"),
            "mdma_ok": hw_diag.get("mdma_ok"),
            "dma_qualified": hw_diag.get("dma_qualified"),
            "system_core_clock_hz": hw_diag.get("system_core_clock_hz"),
            "supervisor_hz": hw_diag.get("supervisor_hz"),
            "wcet_last_us": hw_diag.get("wcet_last_us"),
            "wcet_max_us": hw_diag.get("wcet_max_us"),
            "mcu_temp_c": hw_diag.get("mcu_temp_c"),
            "vdda_mv": hw_diag.get("vdda_mv"),
        }
        if isinstance(hw_diag, dict)
        else None
    )

    hil.results["tests"]["test_hil_02_app_version_500"] = {
        "app_version": ver,
        "expected_header_version": exp_ver,
        "retries": int(res.get("retries", 0)),
        "rtt_ms": round(float(res["rtt_ms"]), 3),
        "rx_diagnostics": diag_summary,
    }
    assert ver >= 518 and ver == exp_ver, (
        f"Expected STM32H723 APP_VERSION == {exp_ver} (>= 518), got {ver}"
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
    dwt_wcet_profiles: list[dict[str, Any]] = []
    max_wcet_us = 0.0
    try:
        for mode_name, mode_val in modes:
            flag_variants = (flags_default, 0x1F & flags_default) if mode_val != 0 else (0,)
            for cf in flag_variants:
                pl_cfg = _build_config_payload(cfg_builder, mode=mode_val, comp_flags=cf, gain_scale=1.0)
                ack = hil.send_and_wait_ack(cmd_cfg, pl_cfg, timeout_s=0.40, max_retries=CMD_MAX_RETRIES)
                assert ack["ok"], f"LQR_CONFIG (mode={mode_name}/{mode_val}, flags=0x{cf:02X}) rejected: {ack}"
                _sleep_at_least(0.04)

                r1 = hil.send_and_wait_reply(cmd_diag, resp_diag, b"", timeout_s=0.40, max_retries=CMD_MAX_RETRIES)
                assert r1["ok"], f"LQR_DIAG #1 failed for {mode_name}: {r1}"
                d1 = unpack_diag(r1["payload"])
                _sleep_at_least(0.055)

                r2 = hil.send_and_wait_reply(cmd_diag, resp_diag, b"", timeout_s=0.40, max_retries=CMD_MAX_RETRIES)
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
                        "wcet_max_us": round(float(d2.get("wcet_max_us", exec_us)), 2),
                        "tick_delta": t2 - t1,
                        "tau_nm": list(d2["tau_nm"]) if "tau_nm" in d2 else (list(d2["tau_cmd_nm"]) if "tau_cmd_nm" in d2 else None),
                        "d_hat_nm": list(d2["d_hat_nm"]) if "d_hat_nm" in d2 else (list(d2["tau_nn_nm"]) if "tau_nn_nm" in d2 else None),
                        "enc_err_deg": list(d2["enc_err_deg"]) if "enc_err_deg" in d2 else None,
                        "w_trim_deg_s": list(d2["w_trim_deg_s"]) if "w_trim_deg_s" in d2 else None,
                        "vib_rms_deg": list(d2["vib_rms_deg"]) if "vib_rms_deg" in d2 else None,
                    }
                )

        # v516 DWT WCET profile sweep across VIB flags 0x77 / 0x07 / 0x57 / 0x00
        # under active LQR_MODE_LQR_ENC_VIB (4, flags=0xFF). Switching prev_vf resets
        # g_ctx.wcet_max_us = 0 in lqr_enc_vib_apply_vib_config() for clean per-profile DWT peaks.
        ack_rst_v = hil.send_and_wait_ack(
            protocol.CMD_VIB_CONFIG,
            protocol.vib_config_payload(shaper_mode=protocol.VIB_MODE_OFF, flags=0x00),
            timeout_s=0.40,
            max_retries=CMD_MAX_RETRIES,
        )
        assert ack_rst_v["ok"], f"VIB reset before DWT WCET sweep failed: {ack_rst_v}"
        ack_lqr4 = hil.send_and_wait_ack(
            cmd_cfg,
            protocol.lqr_config_payload(
                mode=protocol.LQR_MODE_LQR_ENC_VIB,
                flags=flags_default,
                gain_scale=1.0,
            ),
            timeout_s=0.40,
            max_retries=CMD_MAX_RETRIES,
        )
        assert ack_lqr4["ok"], f"LQR_CONFIG(mode=4, flags=0xFF) before DWT sweep failed: {ack_lqr4}"

        wcet_sweep_cfgs = (
            ("0x77_full_ekf_lugre_comp_ei5", protocol.VIB_MODE_EI, 0x77),
            ("0x07_default_notch_shaper_rg", protocol.VIB_MODE_EI, 0x07),
            ("0x57_ekf_comp_no_lugre_ei5", protocol.VIB_MODE_EI, 0x57),
            ("0x00_vib_bypass", protocol.VIB_MODE_OFF, 0x00),
        )
        for prof_name, sh_mode, vf in wcet_sweep_cfgs:
            ack_v = hil.send_and_wait_ack(
                protocol.CMD_VIB_CONFIG,
                protocol.vib_config_payload(shaper_mode=sh_mode, flags=vf),
                timeout_s=0.40,
                max_retries=CMD_MAX_RETRIES,
            )
            assert ack_v["ok"], f"VIB_CONFIG({prof_name}, flags=0x{vf:02X}) failed: {ack_v}"
            _sleep_at_least(0.080)

            rl = hil.send_and_wait_reply(cmd_diag, resp_diag, b"", timeout_s=0.40, max_retries=CMD_MAX_RETRIES)
            assert rl["ok"], f"LQR_DIAG failed for DWT profile {prof_name}: {rl}"
            dl = unpack_diag(rl["payload"])

            rv = hil.send_and_wait_reply(
                protocol.CMD_VIB_DIAG, protocol.RESP_VIB_DIAG, b"", timeout_s=0.40, max_retries=CMD_MAX_RETRIES
            )
            assert rv["ok"], f"VIB_DIAG failed for DWT profile {prof_name}: {rv}"
            dv = protocol.unpack_vib_diag(rv["payload"])
            assert int(dv["flags"]) == vf, (
                f"VIB flags readback mismatch for {prof_name}: sent 0x{vf:02X}, got 0x{int(dv['flags']):02X}"
            )

            rx_d = hil.request_rx_diagnostics(timeout_s=0.55, max_retries=CMD_MAX_RETRIES)
            rx_diag_d = rx_d.get("diag") if rx_d.get("ok") else None
            wc_lqr = float(dl["wcet_us"])
            wc_max_lqr = float(dl.get("wcet_max_us", wc_lqr))
            rx_last = int(rx_diag_d["wcet_last_us"]) if isinstance(rx_diag_d, dict) else None
            rx_max = int(rx_diag_d["wcet_max_us"]) if isinstance(rx_diag_d, dict) else None

            assert math.isfinite(wc_lqr) and 0.0 <= wc_lqr < 500.0, (
                f"DWT WCET out of budget for {prof_name}: wcet_us={wc_lqr}"
            )
            assert math.isfinite(wc_max_lqr) and 0.0 <= wc_max_lqr < 500.0, (
                f"DWT wcet_max_us out of budget for {prof_name}: wcet_max_us={wc_max_lqr}"
            )
            if rx_max is not None:
                assert 0 <= rx_max < 500, f"0x0A DWT wcet_max_us exceeded 500 us for {prof_name}: {rx_max}"

            max_wcet_us = max(max_wcet_us, wc_lqr, wc_max_lqr, float(rx_max or 0))
            dwt_wcet_profiles.append(
                {
                    "profile": prof_name,
                    "lqr_mode": int(dl["mode"]),
                    "shaper_mode": int(dv["shaper_mode"]),
                    "vib_flags": vf,
                    "vib_flags_hex": f"0x{vf:02X}",
                    "wcet_us": round(wc_lqr, 2),
                    "wcet_max_us": round(wc_max_lqr, 2),
                    "rx_diag_wcet_last_us": rx_last,
                    "rx_diag_wcet_max_us": rx_max,
                    "tick_count": int(dl["tick_count"]),
                }
            )
    finally:
        # Restore LQR & VIB firmware defaults safely after sweep
        try:
            hil.send_and_wait_ack(
                cmd_cfg,
                protocol.lqr_config_payload(
                    mode=protocol.LQR_MODE_LQR_ENC_VIB,
                    flags=flags_default,
                    gain_scale=1.0,
                ),
                timeout_s=0.30,
                max_retries=CMD_MAX_RETRIES,
            )
            hil.send_and_wait_ack(
                protocol.CMD_VIB_CONFIG,
                protocol.vib_config_payload(
                    shaper_mode=protocol.VIB_MODE_EI,
                    flags=protocol.VIB_FLAGS_DEFAULT,
                ),
                timeout_s=0.30,
                max_retries=CMD_MAX_RETRIES,
            )
        except Exception:
            pass

    hil.results["tests"]["test_hil_04_lqr_modes_and_wcet"] = {
        "modes_tested": len(records),
        "max_wcet_us": round(max_wcet_us, 2),
        "dwt_wcet_profiles": dwt_wcet_profiles,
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
    enc_strict_roundtrip: dict[str, Any] = {}
    max_wcet_us = 0.0
    try:
        for mode_name, mode_val in modes:
            fl_req = 0 if mode_val == 0 else vib_flags_def
            pl_cfg = _build_config_payload(cfg_builder, mode=mode_val, comp_flags=fl_req)
            ack = hil.send_and_wait_ack(cmd_cfg, pl_cfg, timeout_s=0.40, max_retries=CMD_MAX_RETRIES)
            assert ack["ok"], f"VIB_CONFIG (mode={mode_name}/{mode_val}) rejected: {ack}"
            _sleep_at_least(0.04)

            rep1 = hil.send_and_wait_reply(cmd_diag, resp_diag, b"", timeout_s=0.40, max_retries=CMD_MAX_RETRIES)
            assert rep1["ok"], f"VIB_DIAG #1 failed for {mode_name}: {rep1}"
            d1 = unpack_diag(rep1["payload"])
            _sleep_at_least(0.045)

            rep = hil.send_and_wait_reply(cmd_diag, resp_diag, b"", timeout_s=0.40, max_retries=CMD_MAX_RETRIES)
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

        # v516 VIB_FLAG_ENC_STRICT (0x80) roundtrip via 0x32/0x33/0xB3
        pl_strict_on = protocol.vib_config_payload(
            shaper_mode=protocol.VIB_MODE_EI,
            flags=protocol.VIB_FLAGS_V505_FULL,
            enable_enc_strict=True,
        )
        ack_s_on = hil.send_and_wait_ack(cmd_cfg, pl_strict_on, timeout_s=0.40, max_retries=CMD_MAX_RETRIES)
        assert ack_s_on["ok"], f"VIB_CONFIG(0xF7, VIB_FLAG_ENC_STRICT=1) rejected: {ack_s_on}"
        _sleep_at_least(0.030)

        rep_s_on = hil.send_and_wait_reply(cmd_diag, resp_diag, b"", timeout_s=0.40, max_retries=CMD_MAX_RETRIES)
        assert rep_s_on["ok"], f"VIB_DIAG after enabling VIB_FLAG_ENC_STRICT failed: {rep_s_on}"
        d_s_on = unpack_diag(rep_s_on["payload"])
        assert (int(d_s_on["flags"]) & protocol.VIB_FLAG_ENC_STRICT) == protocol.VIB_FLAG_ENC_STRICT, (
            f"VIB_FLAG_ENC_STRICT (0x80) not set in 0xB3: flags=0x{int(d_s_on['flags']):02X}"
        )
        assert bool(d_s_on.get("enable_enc_strict")) is True
        assert int(d_s_on["flags"]) == (protocol.VIB_FLAGS_V505_FULL | protocol.VIB_FLAG_ENC_STRICT)

        # Restore cleanly to 0x77 (VIB_FLAGS_V505_FULL, bit 0x80 cleared) and verify 0xB3
        pl_strict_off = protocol.vib_config_payload(
            shaper_mode=protocol.VIB_MODE_EI,
            flags=protocol.VIB_FLAGS_V505_FULL,
            enable_enc_strict=False,
        )
        ack_s_off = hil.send_and_wait_ack(cmd_cfg, pl_strict_off, timeout_s=0.40, max_retries=CMD_MAX_RETRIES)
        assert ack_s_off["ok"], f"VIB_CONFIG(0x77 restore) rejected: {ack_s_off}"
        _sleep_at_least(0.030)

        rep_s_off = hil.send_and_wait_reply(cmd_diag, resp_diag, b"", timeout_s=0.40, max_retries=CMD_MAX_RETRIES)
        assert rep_s_off["ok"], f"VIB_DIAG after restoring 0x77 failed: {rep_s_off}"
        d_s_off = unpack_diag(rep_s_off["payload"])
        assert (int(d_s_off["flags"]) & protocol.VIB_FLAG_ENC_STRICT) == 0, (
            f"VIB_FLAG_ENC_STRICT (0x80) still set after 0x77 restore: flags=0x{int(d_s_off['flags']):02X}"
        )
        assert bool(d_s_off.get("enable_enc_strict")) is False
        assert int(d_s_off["flags"]) == protocol.VIB_FLAGS_V505_FULL

        enc_strict_roundtrip = {
            "enabled_flags_hex": f"0x{int(d_s_on['flags']):02X}",
            "enabled_bit_0x80": bool(d_s_on.get("enable_enc_strict")),
            "restored_flags_hex": f"0x{int(d_s_off['flags']):02X}",
            "restored_bit_0x80": bool(d_s_off.get("enable_enc_strict")),
        }
    finally:
        try:
            pl_clean = protocol.vib_config_payload(
                shaper_mode=protocol.VIB_MODE_EI,
                flags=protocol.VIB_FLAGS_V505_FULL,
                enable_enc_strict=False,
            )
            hil.send_and_wait_ack(cmd_cfg, pl_clean, timeout_s=0.30, max_retries=CMD_MAX_RETRIES)
        except Exception:
            pass

    hil.results["tests"]["test_hil_05_vibration_modes_and_diag"] = {
        "modes_tested": len(records),
        "max_wcet_us": round(max_wcet_us, 2),
        "enc_strict_0x80_roundtrip": enc_strict_roundtrip,
        "records": records,
    }


# ---------------------------------------------------------------------------
# HIL Test 06: Safe Trajectory Stream (Short / Medium / Long)
# ---------------------------------------------------------------------------

def _plan_and_pack_trajectory(
    xlsx_path: Path,
    scales: tuple[float, ...],
    origin_steps: tuple[int, ...] | None = None,
    *,
    max_frames: int | None = None,
) -> dict[str, Any]:
    """Pre-compute trajectory and pre-pack PVT/MOVE frames off-line (before BENCH(1)/ARM(1), Q02).

    When `max_frames` is set (default live HIL bounded-phase mode, <= 45 s/phase), slices at the
    nearest natural zero-velocity (v1 == 0) pen-lift boundary in [300..max_frames] so every phase
    exercises 255->0 seq wraparound, stops smoothly at v1 == 0, and verifies exact 0-step closure.
    Set `HIL_FULL_TRAJECTORY=1` to stream 100% of all planned segments end-to-end.
    """
    from modules import trajectory  # Lazy import so HIL 01..05 stays decoupled from trajectory.py

    assert xlsx_path.is_file(), f"Missing trajectory file for HIL: {xlsx_path}"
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
    full_dur_s = float(plan["total_time_s"])
    pts = plan["points"]
    if pvt_segs:
        n_planned = len(pvt_segs)
        use_segs = pvt_segs
        if max_frames is not None and n_planned > int(max_frames):
            cap = int(max_frames)
            zero_v1 = [idx + 1 for idx, s in enumerate(pvt_segs[:cap]) if all(abs(float(v)) < 1e-6 for v in s[3])]
            valid_stops = [k for k in zero_v1 if k >= 300]
            slice_n = valid_stops[0] if valid_stops else cap
            use_segs = pvt_segs[:slice_n]
        frames = protocol.pack_pvt_frames_batch(use_segs, start_seq=1, as_bytes=False)
        stream_mode = "PVT_0x26"
        planned_dur_s = sum(int(round(float(s[0]))) for s in use_segs) * (protocol.PVT_SLOT_US * 1e-6)
        if origin_steps is not None and len(use_segs) < n_planned:
            expected_final_steps = tuple(
                int(origin_steps[i]) + sum(int(round(float(s[1][i]))) for s in use_segs) for i in range(6)
            )
        else:
            expected_final_steps = tuple(int(round(float(pts[-1][1 + i]) * scales[i])) for i in range(6))
    else:
        segs = plan["segments"]
        n_planned = len(segs)
        use_segs = segs[: int(max_frames)] if (max_frames is not None and n_planned > int(max_frames)) else segs
        frames = protocol.pack_move_frames_batch(use_segs, start_seq=1, as_bytes=False)
        stream_mode = "MOVE_0x04"
        planned_dur_s = full_dur_s * (len(use_segs) / max(1, n_planned))
        expected_final_steps = tuple(int(round(float(pts[min(len(pts) - 1, len(use_segs))][1 + i]) * scales[i])) for i in range(6))

    assert len(frames) > 0, f"Trajectory planner produced 0 frames for {xlsx_path}"
    return {
        "frames": frames,
        "n_planned": n_planned,
        "stream_mode": stream_mode,
        "planned_dur_s": planned_dur_s,
        "full_planned_dur_s": full_dur_s,
        "expected_final_steps": expected_final_steps,
    }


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
    planned_bundle: dict[str, Any] | None = None,
) -> dict[str, Any]:
    assert xlsx_path.is_file(), f"Missing trajectory file for HIL ({label}): {xlsx_path}"
    full_mode = os.environ.get("HIL_FULL_TRAJECTORY") == "1"
    bundle = (
        planned_bundle
        if planned_bundle is not None
        else _plan_and_pack_trajectory(
            xlsx_path,
            scales,
            origin_steps,
            max_frames=(None if full_mode else HIL_DEFAULT_MAX_FRAMES),
        )
    )
    frames: list[bytes] = bundle["frames"]
    n_planned: int = int(bundle.get("n_planned", len(frames)))
    stream_mode: str = bundle["stream_mode"]
    planned_dur_s: float = float(bundle["planned_dur_s"])
    expected_final_steps: tuple[int, ...] = tuple(bundle["expected_final_steps"])
    print(
        f"\n[HIL-06] START {label}: file={xlsx_path.name} frames={len(frames)}/{n_planned} "
        f"dur={planned_dur_s:.2f}s lqr={lqr_mode} vib={vib_mode}",
        flush=True,
    )

    # Configure LQR & Anti-Vibration mode for this trajectory run
    pl_lqr = protocol.lqr_config_payload(mode=lqr_mode, flags=(lqr_flags if lqr_mode else 0), gain_scale=1.0)
    r_lqr = hil.send_and_wait_ack(
        protocol.CMD_LQR_CONFIG, pl_lqr, timeout_s=0.40, max_retries=CMD_MAX_RETRIES
    )
    assert r_lqr["ok"], f"LQR_CONFIG(mode={lqr_mode}) failed before {label}: {r_lqr}"
    pl_vib = protocol.vib_config_payload(shaper_mode=vib_mode, flags=(vib_flags if vib_mode else 0))
    r_vib = hil.send_and_wait_ack(
        protocol.CMD_VIB_CONFIG, pl_vib, timeout_s=0.40, max_retries=CMD_MAX_RETRIES
    )
    assert r_vib["ok"], f"VIB_CONFIG(mode={vib_mode}) failed before {label}: {r_vib}"
    _sleep_at_least(0.03)

    # Sync HOME origin while idle before starting each run (resets STM32 strict_seq_mode)
    r_home = hil.send_and_wait_ack(
        protocol.HOME, protocol.home_payload(origin_steps), timeout_s=0.40, max_retries=CMD_MAX_RETRIES
    )
    assert r_home["ok"], f"HOME sync failed before {label}: {r_home}"
    _sleep_at_least(0.05)

    # Enable STM32 STREAM_SEQ_LOCK (0x2B) with dedicated sequential 0..255 motion sequence
    start_motion_seq = 1
    r_slock = hil.send_and_wait_ack(
        protocol.STREAM_SEQ_LOCK,
        protocol.stream_seq_lock_payload(start_seq=start_motion_seq, enable=1),
        timeout_s=0.40,
        max_retries=CMD_MAX_RETRIES,
    )
    assert r_slock["ok"], f"STREAM_SEQ_LOCK(start={start_motion_seq}) failed before {label}: {r_slock}"

    start_snaps = hil.capture_statuses(min_count=2, timeout_s=1.2)
    assert start_snaps, f"Failed to capture initial STATUS before {label}"
    st_start = start_snaps[-1][1]
    enc_zero_ref = tuple(int(x) for x in st_start["encoder"])
    cmd_start_ref = tuple(int(x) for x in st_start["commanded"])
    dec_before = hil.decoder_stats
    status_cursor = hil.status_cursor()

    n_frames = len(frames)
    acked_base = 0
    next_send = 0
    inflight_sent_at: dict[int, float] = {}     # f_idx -> tx perf_counter timestamp
    inflight_seq_to_fidx: dict[int, int] = {}   # seq -> f_idx
    retries_by_fidx: dict[int, int] = {}
    acks_total = 0
    qfull_retries = 0
    ooo_retries = 0
    timeout_retries = 0
    rewind_events = 0
    max_retries_on_single_frame = 0
    fatal_nacks: list[tuple[int, int, str]] = []
    status_trace: list[tuple[float, dict[str, Any]]] = [start_snaps[-1]]
    mid_lqr_diags: list[dict[str, Any]] = []
    mid_vib_diags: list[dict[str, Any]] = []
    t_run_start = time.perf_counter()
    last_motion_ack_at = t_run_start
    rearm_slock_after_fidx: int | None = None
    next_diag_poll = t_run_start + 1.0
    poll_lqr_next = True
    max_window = 12
    cwnd = max_window

    def _frame_seq(idx: int) -> int:
        return (start_motion_seq + idx) & 0xFF

    def _advance_base_to(confirmed_fidx: int) -> None:
        nonlocal acked_base, acks_total, cwnd, last_motion_ack_at
        if confirmed_fidx < acked_base:
            return
        newly_acked = (confirmed_fidx + 1) - acked_base
        acks_total += newly_acked
        cleared_seqs: set[int] = set()
        for idx_done in range(acked_base, confirmed_fidx + 1):
            inflight_sent_at.pop(idx_done, None)
            s_done = _frame_seq(idx_done)
            inflight_seq_to_fidx.pop(s_done, None)
            cleared_seqs.add(s_done)
        if cleared_seqs:
            hil.clear_motion_inflight(cleared_seqs)
        acked_base = confirmed_fidx + 1
        last_motion_ack_at = time.perf_counter()
        hil.update_motion_head_seq(_frame_seq(acked_base))
        if rearm_slock_after_fidx is None and cwnd < max_window:
            cwnd = min(max_window, max(1, cwnd * 2))

    def _rewind_to_base(reason_kind: str, wait_s: float = MOTION_REWIND_SETTLE_S) -> None:
        nonlocal next_send, rewind_events, max_retries_on_single_frame, cwnd
        # Wait > 16 ms FT232R latency timer so trailing ACKs/NACK_OUT_OF_ORDER from the
        # aborted burst drain completely before probing acked_base (prevents stale-NACK cascades).
        _sleep_at_least(wait_s)
        # Harvest any ACK that arrived during the settle window before rewinding
        late_acked, _ = hil.drain_motion_acks(inflight_seq_to_fidx)
        if late_acked:
            _advance_base_to(max(late_acked))
        if acked_base >= n_frames:
            inflight_sent_at.clear()
            inflight_seq_to_fidx.clear()
            next_send = n_frames
            return

        cancelled_seqs = {_frame_seq(idx) for idx in list(inflight_sent_at.keys()) if idx >= acked_base}
        cancelled_seqs.update(seq for seq, idx in list(inflight_seq_to_fidx.items()) if idx >= acked_base)
        hil.clear_motion_inflight(cancelled_seqs)
        for idx in list(inflight_sent_at.keys()):
            if idx >= acked_base:
                inflight_sent_at.pop(idx, None)
        for seq, idx in list(inflight_seq_to_fidx.items()):
            if idx >= acked_base:
                inflight_seq_to_fidx.pop(seq, None)

        next_send = acked_base
        rewind_events += 1
        # Probe-1 slow-start on OOO/timeout rewind so any ultra-late stale NACK on seq+1..seq+k is ignored
        cwnd = min(cwnd, 4) if reason_kind == "qfull" else 1
        if reason_kind != "qfull":
            cnt = retries_by_fidx.get(acked_base, 0) + 1
            retries_by_fidx[acked_base] = cnt
            if cnt > max_retries_on_single_frame:
                max_retries_on_single_frame = cnt
            assert cnt <= MOTION_MAX_RETRIES_PER_FRAME, (
                f"Exceeded {MOTION_MAX_RETRIES_PER_FRAME} motion retries on {label} "
                f"frame={acked_base}/{n_frames} (seq={_frame_seq(acked_base)}, reason={reason_kind})"
            )

    def _record_diag_sample(now_ts: float, *, want_lqr: bool, timeout_s: float, max_retries: int) -> None:
        if want_lqr:
            rl = hil.send_and_wait_reply(
                protocol.CMD_LQR_DIAG, protocol.RESP_LQR_DIAG, b"", timeout_s=timeout_s, max_retries=max_retries
            )
            if rl["ok"]:
                dl = protocol.unpack_lqr_diag(rl["payload"])
                assert _all_finite_numbers(dl), f"Non-finite mid-stream LQR diag on {label}: {dl}"
                mid_lqr_diags.append({
                    "t_s": round(now_ts - t_run_start, 2),
                    "mode": int(dl["mode"]),
                    "wcet_us": int(dl["wcet_us"]),
                    "tick_count": int(dl["tick_count"]),
                    "tau_nm": [round(float(x), 3) for x in dl["tau_nm"]],
                    "enc_err_deg": [round(float(x), 4) for x in dl["enc_err_deg"]],
                    "w_trim_deg_s": [round(float(x), 4) for x in dl["w_trim_deg_s"]],
                    "vib_rms_deg": [round(float(x), 5) for x in dl["vib_rms_deg"]],
                })
        else:
            rv = hil.send_and_wait_reply(
                protocol.CMD_VIB_DIAG, protocol.RESP_VIB_DIAG, b"", timeout_s=timeout_s, max_retries=max_retries
            )
            if rv["ok"]:
                dv = protocol.unpack_vib_diag(rv["payload"])
                assert _all_finite_numbers(dv), f"Non-finite mid-stream VIB diag on {label}: {dv}"
                mid_vib_diags.append({
                    "t_s": round(now_ts - t_run_start, 2),
                    "shaper_mode": int(dv["shaper_mode"]),
                    "res_guard_scale_permille": int(dv["res_guard_scale_permille"]),
                    "sample_count": int(dv["sample_count"]),
                    "vib_rms_deg": [round(float(x), 5) for x in dv["vib_rms_deg"]],
                    "peak_freq_hz": [round(float(x), 3) for x in dv["peak_freq_hz"]],
                })

    if full_mode:
        stream_timeout_s = max(25.0, planned_dur_s * 3.0 + 15.0)
        drain_budget_s = max(10.0, planned_dur_s * 1.5 + 8.0)
    else:
        stream_timeout_s = min(HIL_PHASE_HARD_DEADLINE_S, max(25.0, planned_dur_s * 4.5 + 10.0))
        drain_budget_s = 8.0
    next_progress_log = t_run_start + 5.0
    q_mcu = int(st_start["queued"])

    hil.set_motion_stream_active(True, head_seq=_frame_seq(0))
    try:
        while acked_base < n_frames:
            now_loop = time.perf_counter()
            if now_loop >= next_progress_log:
                next_progress_log = now_loop + 5.0
                print(
                    f"[HIL-06]   {label}: acked={acked_base}/{n_frames} ({100.0 * acked_base / max(1, n_frames):.1f}%) "
                    f"q_mcu={q_mcu} ooo={ooo_retries} to={timeout_retries} qf={qfull_retries} dt={now_loop - t_run_start:.1f}s",
                    flush=True,
                )
            if (now_loop - t_run_start) > stream_timeout_s:
                msg = (
                    f"HIL stream timeout ({stream_timeout_s:.1f}s) on {label}: acked={acked_base}/{n_frames}, "
                    f"next_send={next_send}, inflight={len(inflight_sent_at)}, q_mcu={q_mcu}, "
                    f"rewinds={rewind_events}, ooo={ooo_retries}, to={timeout_retries}, qfull={qfull_retries}"
                )
                print(f"[HIL-06] TIMEOUT {msg}", flush=True)
                raise TimeoutError(msg)

            # Drain ACKs / NACKs first
            acked, nacked = hil.drain_motion_acks(inflight_seq_to_fidx)
            if acked:
                # Under STREAM_SEQ_LOCK, ACK for frame k cumulatively confirms all frames <= k
                _advance_base_to(max(acked))
                if acked_base >= n_frames:
                    break

            need_rewind_reason: str | None = None
            for f_idx, code, msg in nacked:
                if f_idx < acked_base:
                    continue
                if code == protocol.NACK_QUEUE_FULL:
                    qfull_retries += 1
                    need_rewind_reason = "qfull"
                elif code == protocol.NACK_OUT_OF_ORDER:
                    ooo_retries += 1
                    if need_rewind_reason is None:
                        need_rewind_reason = "ooo"
                else:
                    fatal_nacks.append((f_idx, code, msg))
            if fatal_nacks:
                print(f"[HIL-06] FATAL_NACK {label}: {fatal_nacks[:5]}", flush=True)
                raise AssertionError(f"Fatal NACK during {label} stream: {fatal_nacks[:5]}")
            if need_rewind_reason is not None:
                _rewind_to_base(
                    need_rewind_reason,
                    wait_s=(MOTION_QFULL_SETTLE_S if need_rewind_reason == "qfull" else MOTION_REWIND_SETTLE_S),
                )
                continue

            # Sliding-window ACK timeout check (fast probe-1 retry avoids STM32 300 ms strict_seq idle auto-reset)
            if acked_base in inflight_sent_at:
                age_s = now_loop - inflight_sent_at[acked_base]
                is_single_probe = (len(inflight_sent_at) == 1)
                eff_timeout_s = MOTION_PROBE_TIMEOUT_S if is_single_probe else MOTION_ACK_TIMEOUT_S
                if age_s > eff_timeout_s:
                    timeout_retries += 1
                    if (now_loop - last_motion_ack_at) >= 0.220 and rearm_slock_after_fidx is None:
                        rearm_slock_after_fidx = acked_base
                    _rewind_to_base(
                        "timeout",
                        wait_s=(0.002 if is_single_probe else MOTION_REWIND_SETTLE_S),
                    )
                    continue

            # Once the in-doubt frame after a >= 220 ms stall is ACK'd and inflight is empty,
            # re-assert STREAM_SEQ_LOCK at acked_base before resuming bursts (guards main.c 300 ms idle unlock).
            if (
                rearm_slock_after_fidx is not None
                and acked_base > rearm_slock_after_fidx
                and not inflight_sent_at
                and acked_base == next_send
                and acked_base < n_frames
            ):
                r_relock = hil.send_and_wait_ack(
                    protocol.STREAM_SEQ_LOCK,
                    protocol.stream_seq_lock_payload(start_seq=_frame_seq(acked_base), enable=1),
                    timeout_s=0.25,
                    max_retries=CMD_MAX_RETRIES,
                )
                assert r_relock["ok"], f"STREAM_SEQ_LOCK re-arm failed on {label} at frame={acked_base}: {r_relock}"
                rearm_slock_after_fidx = None
                last_motion_ack_at = time.perf_counter()
                cwnd = 2

            # Snapshot latest statuses via monotonic cursor (immune to ring trim)
            status_cursor, new_sts = hil.read_statuses_since(status_cursor)
            if new_sts:
                status_trace.extend(new_sts)
                q_mcu = int(new_sts[-1][1]["queued"])

            # Best-effort single-shot alternating LQR/VIB diag poll ONLY when STM32 queue has >= 160 ms
            # cushion (prevents stalling motion queue > 300 ms and resetting STM32 strict_seq_mode).
            if (
                now_loop >= next_diag_poll
                and (len(mid_lqr_diags) < 8 or len(mid_vib_diags) < 8)
                and q_mcu >= 16
                and next_send < n_frames
            ):
                next_diag_poll = now_loop + max(1.2, planned_dur_s / 12.0)
                _record_diag_sample(now_loop, want_lqr=poll_lqr_next, timeout_s=0.10, max_retries=0)
                poll_lqr_next = not poll_lqr_next

            remaining = n_frames - next_send
            win_free = max(0, cwnd - len(inflight_sent_at))
            batch = min(
                win_free,
                protocol.compute_lookahead_queue_pacing_batch(
                    q_mcu,
                    len(inflight_sent_at),
                    remaining,
                    queue_cap=protocol.QUEUE_CAP,
                    low_watermark=16,
                    high_watermark=28,
                    max_batch=4,
                ),
            )
            sent_now = 0
            for _ in range(batch):
                if next_send >= n_frames:
                    break
                f_idx = next_send
                mseq = _frame_seq(f_idx)
                _, t_tx = hil.send_motion_frame_with_seq(frames[f_idx], mseq)
                inflight_sent_at[f_idx] = t_tx
                inflight_seq_to_fidx[mseq] = f_idx
                next_send += 1
                sent_now += 1

            if sent_now == 0:
                time.sleep(0.002)
    finally:
        hil.set_motion_stream_active(False)

    t_all_acked = time.perf_counter()
    # Wait for STM32 motion queue drain (fresh STATUS >= t_all_acked with queued == 0 and MOVING == 0)
    drain_deadline = t_all_acked + drain_budget_s
    completed = False
    while time.perf_counter() < drain_deadline:
        status_cursor, new_sts = hil.read_statuses_since(status_cursor)
        if new_sts:
            status_trace.extend(new_sts)
            for ts_st, st_cur in reversed(new_sts):
                if ts_st >= t_all_acked:
                    is_moving = bool(int(st_cur["flags"]) & protocol.STATUS_FLAG_MOVING)
                    if int(st_cur["queued"]) == 0 and not is_moving:
                        completed = True
                    break
            if completed:
                break
        time.sleep(0.008)

    actual_dur_s = time.perf_counter() - t_run_start
    # Ensure at least 1 LQR & 1 VIB diagnostic snapshot even on fast trajectories
    if not mid_lqr_diags:
        _record_diag_sample(time.perf_counter(), want_lqr=True, timeout_s=0.35, max_retries=CMD_MAX_RETRIES)
    if not mid_vib_diags:
        _record_diag_sample(time.perf_counter(), want_lqr=False, timeout_s=0.35, max_retries=CMD_MAX_RETRIES)

    # Capture 100 ms post-motion settle tail
    settle_samples = hil.capture_statuses(min_count=5, timeout_s=0.8)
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
        # On unwired bench STM32 (encoders frozen at 0), enc_alive_mask == 0 so trim is exact 0.
        max_live_wcet = max((d["wcet_us"] for d in mid_lqr_diags), default=0)
        assert max_live_wcet < 500, f"Live motion WCET exceeded 500 us on {label}: {max_live_wcet} us"
        if not active_enc_axes:
            assert max_step_closure_err == 0, (
                f"Non-zero STM32 STEP closure error on unwired bench board ({label}): "
                f"final={final_cmd}, expected={expected_final_steps}, diff={step_closure_err}"
            )

    print(
        f"[HIL-06] DONE {label}: {n_frames}/{n_planned} frames in {actual_dur_s:.2f}s "
        f"(planned {planned_dur_s:.2f}s) ooo={ooo_retries} to={timeout_retries} qf={qfull_retries} "
        f"max_step_err={max_step_closure_err} wcet_max={max((d['wcet_us'] for d in mid_lqr_diags), default=None)}us",
        flush=True,
    )
    return {
        "file": xlsx_path.name,
        "lqr_mode": lqr_mode,
        "vib_mode": vib_mode,
        "stream_mode": stream_mode,
        "stream_seq_lock": True,
        "n_frames_planned": n_planned,
        "n_frames": n_frames,
        "acks_total": acks_total,
        "queue_full_retries": qfull_retries,
        "ooo_retries": ooo_retries,
        "timeout_retries": timeout_retries,
        "rewind_events": rewind_events,
        "max_retries_on_single_frame": max_retries_on_single_frame,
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
        ("short_lqr_enc_vib_ei5", DU_LIEU_TEST_DIR / "01_chu_A.xlsx", 4, 3),
        ("short_lqr_enc_vib_2mode", DU_LIEU_TEST_DIR / "01_chu_A.xlsx", 4, 4),
        ("medium_lqr_enc_vib_ei5", DU_LIEU_TEST_DIR / "05_tu_TAM.xlsx", 4, 3),
        ("long_cau_hoc_hoc_nua_hoc_mai_ei5", DU_LIEU_TEST_DIR / "15_cau_HOC_HOC_NUA_HOC_MAI.xlsx", 4, 3),
    )

    scales = tsr.step_scales(tsr.MOTOR_PULSES_PER_REV)
    enc_cpd = tsr.encoder_counts_per_degree()
    _, origin_steps = protocol.angles_to_origin_steps(
        tsr.Q_HOME_DO, scales=scales, validate_limits=True
    )

    # Pre-plan & pre-pack ALL unique trajectories BEFORE engaging BENCH(1)/ENABLE/BRAKE(1)/ARM(1)
    # so heavy Python/NumPy/openpyxl CPU work never stalls the STM32 200 ms watchdog (Q02).
    full_mode = os.environ.get("HIL_FULL_TRAJECTORY") == "1"
    preplanned: dict[Path, dict[str, Any]] = {}
    for _, xlsx_path, _, _ in trajectories:
        if xlsx_path not in preplanned:
            preplanned[xlsx_path] = _plan_and_pack_trajectory(
                xlsx_path,
                scales,
                origin_steps,
                max_frames=(None if full_mode else HIL_DEFAULT_MAX_FRAMES),
            )

    run_metrics: dict[str, Any] = {}
    safe_st_after: dict[str, Any] | None = None
    try:
        # 1..3. Engage safe motion state (ROBOT_BENCH(1) + BYPASS(1) on bare COM8 with
        #       estop_tripped=True, then ENABLE(0x3F) -> BRAKE(1) -> ARM(1)).
        hil.engage_motion_ready(allow_bench_on_estop=True, engage_bypass=True)

        # 4. Stream baseline + active LQR+VIB (0x77 full v516 stack) short, medium, and long trajectories
        for label, xlsx_path, lqr_m, vib_m in trajectories:
            run_metrics[label] = _stream_single_trajectory(
                hil,
                label,
                xlsx_path,
                origin_steps,
                scales,
                enc_cpd,
                lqr_mode=lqr_m,
                vib_mode=vib_m,
                vib_flags=(protocol.VIB_FLAGS_V505_FULL if vib_m > 0 else 0),
                planned_bundle=preplanned[xlsx_path],
            )
    finally:
        # ALWAYS return STM32 to safe halted, PB14-locked & config-restored state
        safe_st_after = hil.safe_stop_and_lock(restore_configs=True)

    assert safe_st_after is not None, "Failed to capture post-teardown STATUS snapshot"
    assert not safe_st_after["brake_released"], f"Teardown unsafe: brake_released=True ({safe_st_after})"
    assert safe_st_after["driver_mask"] == 0, f"Teardown unsafe: driver_mask!=0 ({safe_st_after})"
    assert safe_st_after["bench_output_mode"] == 0, f"Teardown unsafe: bench_output_mode!=0 ({safe_st_after})"
    assert not safe_st_after["armed"], f"Teardown unsafe: armed=True ({safe_st_after})"
    assert not safe_st_after["alarm_bypassed"], f"Teardown unsafe: alarm_bypassed=True ({safe_st_after})"

    hil.results["tests"]["test_hil_06_safe_trajectory_stream_short_med_long"] = run_metrics


# ---------------------------------------------------------------------------
# HIL Test 07: v516 Dynamic PPR (0x34/0x35/0xB5) & Opt-In Soft Limits (0x36/0x37/0xB7)
# ---------------------------------------------------------------------------

def test_hil_07_v516_dynamic_ppr_and_soft_limits(hil: Com5HilSession):
    gear_ratios_i = (18, 70, 100, 33, 21, 1)
    default_ppr = (4000,) * 6
    default_spr = tuple(r * p for r, p in zip(gear_ratios_i, default_ppr))
    custom_ppr = (3200, 3200, 3200, 1600, 1600, 800)
    custom_cpr = (4000,) * 6
    custom_spr = tuple(r * p for r, p in zip(gear_ratios_i, custom_ppr))

    default_min_mdeg = (-170000, 30000, -60000, -180000, -120000, -360000)
    default_max_mdeg = (170000, 130000, 90000, 180000, 120000, 360000)
    # Tight bounds centered on Q_HOME_DO=(0, 90, 0, 0, -90, 0): K1 in [-0.20, +0.20] deg ([-40, +40] steps @ 4000 PPR)
    tight_min_mdeg = (-200, 85000, -5000, -5000, -95000, -5000)
    tight_max_mdeg = (200, 95000, 5000, 5000, -85000, 5000)

    ppr_metrics: dict[str, Any] = {}
    soft_metrics: dict[str, Any] = {}
    safe_st_after: dict[str, Any] | None = None

    try:
        # Ensure clean OFF / disarmed / non-bench baseline before testing 0x34..0x37
        hil.safe_stop_and_lock(restore_configs=True)

        # ---- PART A: 0x34 / 0x35 / 0xB5 Dynamic PPR Roundtrip ----
        r_q0 = hil.send_and_wait_reply(
            protocol.CMD_AXIS_SCALE_QUERY,
            protocol.RESP_AXIS_SCALE,
            b"",
            timeout_s=0.40,
            max_retries=CMD_MAX_RETRIES,
        )
        assert r_q0["ok"], f"AXIS_SCALE_QUERY initial failed: {r_q0}"
        as0 = protocol.parse_axis_scale_resp(r_q0["payload"])
        assert as0["version"] == protocol.AXIS_SCALE_WIRE_VERSION
        assert as0["motor_ppr"] == default_ppr
        assert as0["enc_cpr"] == default_ppr
        assert as0["joint_steps_per_rev"] == default_spr
        assert as0["non_default_ppr"] is False

        # Negative validation: out-of-range motor_ppr (100 < 200) must return NACK=1
        bad_ppr_pl = struct.pack("<BBH6H6H", 1, 0, 0, 100, 4000, 4000, 4000, 4000, 4000, *default_ppr)
        r_bad_ppr = hil.send_and_wait_ack(
            protocol.CMD_AXIS_SCALE_CONFIG, bad_ppr_pl, timeout_s=0.35, max_retries=CMD_MAX_RETRIES
        )
        assert (not r_bad_ppr["ok"]) and r_bad_ppr["nack_code"] == 1, (
            f"Expected NACK=1 for invalid PPR=100, got: {r_bad_ppr}"
        )

        # Change PPR while OFF/unhomed -> ACK + 0xB5 exact readback
        r_set_ppr = hil.send_and_wait_ack(
            protocol.CMD_AXIS_SCALE_CONFIG,
            protocol.axis_scale_config_payload(custom_ppr, custom_cpr),
            timeout_s=0.40,
            max_retries=CMD_MAX_RETRIES,
        )
        assert r_set_ppr["ok"], f"AXIS_SCALE_CONFIG(custom_ppr) failed while OFF: {r_set_ppr}"

        r_q1 = hil.send_and_wait_reply(
            protocol.CMD_AXIS_SCALE_QUERY,
            protocol.RESP_AXIS_SCALE,
            b"",
            timeout_s=0.40,
            max_retries=CMD_MAX_RETRIES,
        )
        assert r_q1["ok"], f"AXIS_SCALE_QUERY after custom PPR failed: {r_q1}"
        as1 = protocol.parse_axis_scale_resp(r_q1["payload"])
        assert as1["motor_ppr"] == custom_ppr, f"PPR mismatch: {as1}"
        assert as1["enc_cpr"] == custom_cpr, f"CPR mismatch: {as1}"
        assert as1["joint_steps_per_rev"] == custom_spr, f"joint_steps_per_rev mismatch: {as1}"
        assert as1["non_default_ppr"] is True
        assert as1["dh_homed_valid"] is False

        # Engage ON + HOME(24B) with custom PPR scales -> 0x34 must be NACKed (reason=2) while ON/homed
        custom_scales = tsr.step_scales(custom_ppr)
        _, custom_origin_steps = protocol.angles_to_origin_steps(
            tsr.Q_HOME_DO, scales=custom_scales, validate_limits=True
        )
        hil.engage_motion_ready(allow_bench_on_estop=True, engage_bypass=True)
        r_home_c = hil.send_and_wait_ack(
            protocol.HOME, protocol.home_payload(custom_origin_steps), timeout_s=0.40, max_retries=CMD_MAX_RETRIES
        )
        assert r_home_c["ok"], f"HOME(custom_origin_steps) failed: {r_home_c}"

        r_q_on = hil.send_and_wait_reply(
            protocol.CMD_AXIS_SCALE_QUERY,
            protocol.RESP_AXIS_SCALE,
            b"",
            timeout_s=0.40,
            max_retries=CMD_MAX_RETRIES,
        )
        assert r_q_on["ok"], f"AXIS_SCALE_QUERY while ON/homed failed: {r_q_on}"
        as_on = protocol.parse_axis_scale_resp(r_q_on["payload"])
        assert as_on["dh_homed_valid"] is True, f"Expected dh_homed_valid=True after 24B HOME: {as_on}"

        r_ppr_nack_on = hil.send_and_wait_ack(
            protocol.CMD_AXIS_SCALE_CONFIG,
            protocol.axis_scale_config_payload(default_ppr, default_ppr),
            timeout_s=0.40,
            max_retries=CMD_MAX_RETRIES,
        )
        assert (not r_ppr_nack_on["ok"]) and r_ppr_nack_on["nack_code"] == 2, (
            f"Expected NACK=2 when changing PPR while ON/homed, got: {r_ppr_nack_on}"
        )

        # Disarm cleanly -> restore PPR to (4000,)*6 -> verify 0xB5
        hil.safe_stop_and_lock(restore_configs=False)
        r_rst_ppr = hil.send_and_wait_ack(
            protocol.CMD_AXIS_SCALE_CONFIG,
            protocol.axis_scale_config_payload(default_ppr, default_ppr, reset_default=True),
            timeout_s=0.40,
            max_retries=CMD_MAX_RETRIES,
        )
        assert r_rst_ppr["ok"], f"AXIS_SCALE_CONFIG reset_default failed: {r_rst_ppr}"

        r_q2 = hil.send_and_wait_reply(
            protocol.CMD_AXIS_SCALE_QUERY,
            protocol.RESP_AXIS_SCALE,
            b"",
            timeout_s=0.40,
            max_retries=CMD_MAX_RETRIES,
        )
        assert r_q2["ok"], f"AXIS_SCALE_QUERY after restore failed: {r_q2}"
        as2 = protocol.parse_axis_scale_resp(r_q2["payload"])
        assert as2["motor_ppr"] == default_ppr
        assert as2["enc_cpr"] == default_ppr
        assert as2["joint_steps_per_rev"] == default_spr
        assert as2["non_default_ppr"] is False

        ppr_metrics = {
            "initial_ppr": list(as0["motor_ppr"]),
            "custom_ppr_readback": list(as1["motor_ppr"]),
            "custom_joint_steps_per_rev": list(as1["joint_steps_per_rev"]),
            "invalid_ppr_nack_code": int(r_bad_ppr["nack_code"]),
            "while_on_homed_nack_code": int(r_ppr_nack_on["nack_code"]),
            "restored_ppr": list(as2["motor_ppr"]),
            "restored_non_default_flag": bool(as2["non_default_ppr"]),
        }

        # ---- PART B: 0x36 / 0x37 / 0xB7 Opt-In Soft Limits & NACK=11 ----
        r_sq0 = hil.send_and_wait_reply(
            protocol.CMD_SOFT_LIMITS_QUERY,
            protocol.RESP_SOFT_LIMITS,
            b"",
            timeout_s=0.40,
            max_retries=CMD_MAX_RETRIES,
        )
        assert r_sq0["ok"], f"SOFT_LIMITS_QUERY initial failed: {r_sq0}"
        sl0 = protocol.parse_soft_limits_resp(r_sq0["payload"])
        assert sl0["version"] == protocol.SOFT_LIMITS_WIRE_VERSION
        assert sl0["enabled"] is False
        assert sl0["effective_active"] is False
        assert sl0["bypass_not_enabled"] is True

        # Negative validation: invalid bounds (min >= max on K1) must return NACK=1
        bad_sl_pl = struct.pack(
            "<BBBBHH6i6i",
            1, 1, 0x3F, 0, 500, 0,
            10000, 30000, -60000, -180000, -120000, -360000,
            10000, 130000, 90000, 180000, 120000, 360000,
        )
        r_bad_sl = hil.send_and_wait_ack(
            protocol.CMD_SOFT_LIMITS_CONFIG, bad_sl_pl, timeout_s=0.35, max_retries=CMD_MAX_RETRIES
        )
        assert (not r_bad_sl["ok"]) and r_bad_sl["nack_code"] == 1, (
            f"Expected NACK=1 for invalid min>=max soft limits, got: {r_bad_sl}"
        )

        # Enable opt-in tight limits -> ACK + 0xB7 exact readback
        r_sl_on = hil.send_and_wait_ack(
            protocol.CMD_SOFT_LIMITS_CONFIG,
            protocol.soft_limits_config_payload(
                True,
                tight_min_mdeg,
                tight_max_mdeg,
                axis_mask=0x3F,
                margin_mdeg=500,
                clear_trip=True,
            ),
            timeout_s=0.40,
            max_retries=CMD_MAX_RETRIES,
        )
        assert r_sl_on["ok"], f"SOFT_LIMITS_CONFIG(enable=True) failed: {r_sl_on}"

        r_sq1 = hil.send_and_wait_reply(
            protocol.CMD_SOFT_LIMITS_QUERY,
            protocol.RESP_SOFT_LIMITS,
            b"",
            timeout_s=0.40,
            max_retries=CMD_MAX_RETRIES,
        )
        assert r_sq1["ok"], f"SOFT_LIMITS_QUERY after enable failed: {r_sq1}"
        sl1 = protocol.parse_soft_limits_resp(r_sq1["payload"])
        assert sl1["enabled"] is True
        assert sl1["axis_mask"] == 0x3F
        assert sl1["margin_mdeg"] == 500
        assert sl1["min_mdeg"] == tight_min_mdeg
        assert sl1["max_mdeg"] == tight_max_mdeg
        assert sl1["bypass_not_enabled"] is False
        assert sl1["bypass_bench_active"] is False

        # Compute Q_HOME_DO origin steps & +60-step (+0.30 deg > +0.20 deg) K1 out-of-bounds commands
        scales_def = tsr.step_scales(tsr.MOTOR_PULSES_PER_REV)
        _, origin_steps = protocol.angles_to_origin_steps(
            tsr.Q_HOME_DO, scales=scales_def, validate_limits=True
        )
        oob_move_target = (origin_steps[0] + 60, *origin_steps[1:])
        oob_move_pl = protocol.move_payload(60000, oob_move_target)
        oob_pvt_pl = protocol.pvt_payload(24000, (60, 0, 0, 0, 0, 0), (0.0,) * 6, (0.0,) * 6)

        st_chk = hil.capture_statuses(min_count=2, timeout_s=1.2)
        assert st_chk, "Failed to read STATUS before soft-limit enforcement check"
        estop_now = bool(st_chk[-1][1]["estop_tripped"])

        if not estop_now:
            # Non-bench live board (PC0 E-STOP HIGH): arm with BENCH(0) -> HOME(24B) -> NACK=11!
            hil.engage_motion_ready(allow_bench_on_estop=False, engage_bypass=True)
            r_hm = hil.send_and_wait_ack(
                protocol.HOME, protocol.home_payload(origin_steps), timeout_s=0.40, max_retries=CMD_MAX_RETRIES
            )
            assert r_hm["ok"], f"HOME(origin_steps) failed before soft-limit enforcement: {r_hm}"

            r_sq_act = hil.send_and_wait_reply(
                protocol.CMD_SOFT_LIMITS_QUERY,
                protocol.RESP_SOFT_LIMITS,
                b"",
                timeout_s=0.40,
                max_retries=CMD_MAX_RETRIES,
            )
            assert r_sq_act["ok"]
            sl_act = protocol.parse_soft_limits_resp(r_sq_act["payload"])
            assert sl_act["enabled"] is True
            assert sl_act["dh_homed_valid"] is True
            assert sl_act["bypass_bench_active"] is False
            assert sl_act["bypass_reason"] == 0
            assert sl_act["effective_active"] is True

            r_oob_pvt = hil.send_and_wait_ack(
                protocol.PVT, oob_pvt_pl, timeout_s=0.40, max_retries=CMD_MAX_RETRIES
            )
            assert (not r_oob_pvt["ok"]) and r_oob_pvt["nack_code"] == protocol.NACK_SOFT_LIMIT, (
                f"Expected NACK_SOFT_LIMIT (11) for out-of-bounds PVT, got: {r_oob_pvt}"
            )
            r_oob_mv = hil.send_and_wait_ack(
                protocol.MOVE, oob_move_pl, timeout_s=0.40, max_retries=CMD_MAX_RETRIES
            )
            assert (not r_oob_mv["ok"]) and r_oob_mv["nack_code"] == protocol.NACK_SOFT_LIMIT, (
                f"Expected NACK_SOFT_LIMIT (11) for out-of-bounds MOVE, got: {r_oob_mv}"
            )

            r_sq_rej = hil.send_and_wait_reply(
                protocol.CMD_SOFT_LIMITS_QUERY,
                protocol.RESP_SOFT_LIMITS,
                b"",
                timeout_s=0.40,
                max_retries=CMD_MAX_RETRIES,
            )
            assert r_sq_rej["ok"]
            sl_rej = protocol.parse_soft_limits_resp(r_sq_rej["payload"])
            assert sl_rej["last_reject_axis"] == 0, f"Expected last_reject_axis==0 (K1): {sl_rej}"

            soft_metrics = {
                "estop_tripped": False,
                "nack_11_verified": True,
                "nack_11_status": "LIVE_NON_BENCH_ENFORCED",
                "pvt_nack_code": int(r_oob_pvt["nack_code"]),
                "move_nack_code": int(r_oob_mv["nack_code"]),
                "last_reject_axis": int(sl_rej["last_reject_axis"]),
                "effective_active_armed": True,
                "bypass_reason_armed": int(sl_act["bypass_reason"]),
                "invalid_bounds_nack_code": int(r_bad_sl["nack_code"]),
            }
        else:
            # Bare COM8 dev board (PC0 E-STOP LOW -> estop_tripped=True):
            # Per main.c:1184 soft_limits_active_axis() requires !bench_active, while PL d
            # E-STOP blocks non-bench ENABLE/ARM/MOVE with NACK=2. Verify EVERY live firmware
            # gate on chip: (1) non-bench ENABLE blocked (NACK=2), (2) BENCH(1)+HOME(24B)
            # sets dh_homed_valid=True & bypass_bench_active=True (bypass_reason=0x02,
            # effective_active=False), (3) BENCH(0) clears bypass_bench_active & blocks OOB
            # MOVE with NACK=2 (never accepted unsafely).
            r_en_blk = hil.send_and_wait_ack(
                protocol.ENABLE, protocol.enable_payload(protocol.ALL_DRIVERS_MASK), timeout_s=0.35, max_retries=2
            )
            assert (not r_en_blk["ok"]) and r_en_blk["nack_code"] == 2, (
                f"Expected PL d E-STOP NACK=2 for non-bench ENABLE(0x3F), got: {r_en_blk}"
            )

            hil.engage_motion_ready(allow_bench_on_estop=True, engage_bypass=True)
            r_hm_b = hil.send_and_wait_ack(
                protocol.HOME, protocol.home_payload(origin_steps), timeout_s=0.40, max_retries=CMD_MAX_RETRIES
            )
            assert r_hm_b["ok"], f"HOME(origin_steps) under BENCH(1) failed: {r_hm_b}"

            r_sq_bch = hil.send_and_wait_reply(
                protocol.CMD_SOFT_LIMITS_QUERY,
                protocol.RESP_SOFT_LIMITS,
                b"",
                timeout_s=0.40,
                max_retries=CMD_MAX_RETRIES,
            )
            assert r_sq_bch["ok"]
            sl_bch = protocol.parse_soft_limits_resp(r_sq_bch["payload"])
            assert sl_bch["enabled"] is True
            assert sl_bch["dh_homed_valid"] is True
            assert sl_bch["bypass_bench_active"] is True
            assert sl_bch["bypass_not_homed"] is False
            assert sl_bch["bypass_reason"] == 0x02
            assert sl_bch["effective_active"] is False

            # Drop out of BENCH(1) -> BENCH(0) cleanly (STOP + 95 ms + BENCH(0)) and verify bypass clears
            r_st_b = hil.send_and_wait_ack(protocol.STOP, b"", timeout_s=0.30, max_retries=CMD_MAX_RETRIES)
            assert r_st_b["ok"]
            _sleep_at_least(STOP_CAT1_HOLD_WAIT_S)
            r_b0 = hil.send_and_wait_ack(protocol.BENCH, b"\x00", timeout_s=0.30, max_retries=CMD_MAX_RETRIES)
            assert r_b0["ok"], f"BENCH(0) failed in soft-limit check: {r_b0}"
            hil._bench_enabled_by_us = False

            r_sq_nb = hil.send_and_wait_reply(
                protocol.CMD_SOFT_LIMITS_QUERY,
                protocol.RESP_SOFT_LIMITS,
                b"",
                timeout_s=0.40,
                max_retries=CMD_MAX_RETRIES,
            )
            assert r_sq_nb["ok"]
            sl_nb = protocol.parse_soft_limits_resp(r_sq_nb["payload"])
            assert sl_nb["enabled"] is True
            assert sl_nb["bypass_bench_active"] is False

            # Out-of-bounds MOVE while non-bench E-STOP tripped must be rejected (NACK=2), never accepted
            r_oob_nb = hil.send_and_wait_ack(
                protocol.MOVE, oob_move_pl, timeout_s=0.35, max_retries=2
            )
            assert (not r_oob_nb["ok"]) and r_oob_nb["nack_code"] == 2, (
                f"Expected NACK=2 for non-bench OOB MOVE under E-STOP, got: {r_oob_nb}"
            )
            print(
                f"\n[HIL-07] Soft Limits 0x36/0x37/0xB7 verified on bare COM8 (estop_tripped=True): "
                f"BENCH(1) bypass_reason=0x{sl_bch['bypass_reason']:02X}, post-BENCH(0) "
                f"effective_active={sl_nb['effective_active']} dh_homed_valid={sl_nb['dh_homed_valid']}; "
                f"live NACK=11 requires PC0 E-STOP=HIGH (main.c:1184 !bench_active).",
                flush=True,
            )
            soft_metrics = {
                "estop_tripped": True,
                "nack_11_verified": False,
                "nack_11_status": "BYPASSED_BY_BARE_BOARD_PC0_ESTOP_BENCH_MODE",
                "nack_11_note": (
                    "Bare COM8 board has PC0 E-STOP LOW (estop_tripped=True), requiring ROBOT_BENCH(1); "
                    "per main.c:1184 soft_limits_active_axis() intentionally sets bypass_bench_active=True "
                    "(bypass_reason=0x02) in bench mode, while non-bench motion is blocked by PL d E-STOP (NACK=2). "
                    "Pull PC0 E-STOP HIGH to exercise live non-bench NACK=11."
                ),
                "bench_bypass_reason": int(sl_bch["bypass_reason"]),
                "bench_dh_homed_valid": bool(sl_bch["dh_homed_valid"]),
                "post_bench0_effective_active": bool(sl_nb["effective_active"]),
                "post_bench0_dh_homed_valid": bool(sl_nb["dh_homed_valid"]),
                "non_bench_estop_nack_code": int(r_oob_nb["nack_code"]),
                "invalid_bounds_nack_code": int(r_bad_sl["nack_code"]),
            }

        # Disable & reset Soft Limits back to default -> ACK + 0xB7 verification
        hil.safe_stop_and_lock(restore_configs=False)
        r_sl_off = hil.send_and_wait_ack(
            protocol.CMD_SOFT_LIMITS_CONFIG,
            protocol.soft_limits_config_payload(enable=False, reset_default=True),
            timeout_s=0.40,
            max_retries=CMD_MAX_RETRIES,
        )
        assert r_sl_off["ok"], f"SOFT_LIMITS_CONFIG(enable=False, reset_default=True) failed: {r_sl_off}"

        r_sq2 = hil.send_and_wait_reply(
            protocol.CMD_SOFT_LIMITS_QUERY,
            protocol.RESP_SOFT_LIMITS,
            b"",
            timeout_s=0.40,
            max_retries=CMD_MAX_RETRIES,
        )
        assert r_sq2["ok"], f"SOFT_LIMITS_QUERY after reset failed: {r_sq2}"
        sl2 = protocol.parse_soft_limits_resp(r_sq2["payload"])
        assert sl2["enabled"] is False
        assert sl2["effective_active"] is False
        assert sl2["tripped_mask"] == 0
        assert sl2["last_reject_axis"] == 0xFF
        assert sl2["min_mdeg"] == default_min_mdeg
        assert sl2["max_mdeg"] == default_max_mdeg
        soft_metrics["restored_enabled"] = bool(sl2["enabled"])
        soft_metrics["restored_default_bounds"] = True
    finally:
        safe_st_after = hil.safe_stop_and_lock(restore_configs=True)

    assert safe_st_after is not None, "Failed to capture post-teardown STATUS after test_hil_07"
    assert not safe_st_after["brake_released"] and safe_st_after["driver_mask"] == 0
    assert safe_st_after["bench_output_mode"] == 0 and not safe_st_after["armed"]
    assert not safe_st_after["alarm_bypassed"]

    hil.results["tests"]["test_hil_07_v516_dynamic_ppr_and_soft_limits"] = {
        "dynamic_ppr_0x34_0x35_0xB5": ppr_metrics,
        "soft_limits_0x36_0x37_0xB7": soft_metrics,
    }


# ---------------------------------------------------------------------------
# HIL Test 08: v516 Q21-04 Multi-STOP & CLEAR_HELD Zero Step Drift Invariant
# ---------------------------------------------------------------------------

def _build_smooth_pvt_burst(
    total_dp: tuple[int, ...],
    *,
    n_segs: int = 10,
    dt_slots: int = 6000,
) -> list[tuple[int, tuple[int, ...], tuple[float, ...], tuple[float, ...]]]:
    """Generate a C1-smooth monotone cubic-Hermite PVT burst with v(0)=v(T)=0 and exact sum(dp)==total_dp.

    Uses discrete Fritsch-Carlson harmonic-mean knot velocities derived from the rounded
    integer dp_k so every segment strictly obeys STM32 `pvt_hermite_analyze()`
    (dp==0 => v0==v1==0, same-sign endpoints, and zero interior velocity reversal).
    """
    n = max(2, int(n_segs))
    dt_s = float(dt_slots) * (protocol.PVT_SLOT_US * 1e-6)
    pos_prev = [0] * 6
    dps: list[tuple[int, ...]] = []
    for k in range(n):
        u1 = (k + 1) / n
        if k + 1 == n:
            pos_next = [int(d) for d in total_dp]
        else:
            frac = u1 - math.sin(2.0 * math.pi * u1) / (2.0 * math.pi)
            pos_next = [int(round(d * frac)) for d in total_dp]
        dps.append(tuple(pos_next[ax] - pos_prev[ax] for ax in range(6)))
        pos_prev = pos_next

    v_knots: list[list[float]] = [[0.0] * 6 for _ in range(n + 1)]
    for k in range(1, n):
        for ax in range(6):
            m_prev = float(dps[k - 1][ax]) / dt_s
            m_next = float(dps[k][ax]) / dt_s
            if m_prev * m_next > 0.0:
                v_knots[k][ax] = (2.0 * m_prev * m_next) / (m_prev + m_next)

    segs: list[tuple[int, tuple[int, ...], tuple[float, ...], tuple[float, ...]]] = []
    for k in range(n):
        v0_k: list[float] = []
        v1_k: list[float] = []
        for ax in range(6):
            dp_i = dps[k][ax]
            if dp_i == 0:
                v0_k.append(0.0)
                v1_k.append(0.0)
            else:
                v_avg = float(dp_i) / dt_s
                a_v0, a_v1 = v_knots[k][ax], v_knots[k + 1][ax]
                cap = 2.8 * abs(v_avg)
                s_v = abs(a_v0) + abs(a_v1)
                if s_v > cap and s_v > 0.0:
                    sc = cap / s_v
                    a_v0 *= sc
                    a_v1 *= sc
                v0_k.append(a_v0)
                v1_k.append(a_v1)
        segs.append((int(dt_slots), dps[k], tuple(v0_k), tuple(v1_k)))
    return segs


def _stream_pvt_burst_strict(
    hil: Com5HilSession,
    frames: list[bytes],
    *,
    label: str,
    wait_drain: bool = True,
) -> dict[str, Any]:
    """Stream a short PVT_0x26 burst under STREAM_SEQ_LOCK with Go-Back-N recovery.

    When `wait_drain=False`, returns immediately once all frames are ACK'd (zero bytes
    in-flight on UART while STM32 still holds queued motion in hardware RAM) so the
    caller can inject a race-free mid-flight `STOP` or `CLEAR_HELD`.
    """
    n_frames = len(frames)
    assert n_frames > 0
    start_seq = 1
    r_sl = hil.send_and_wait_ack(
        protocol.STREAM_SEQ_LOCK,
        protocol.stream_seq_lock_payload(start_seq=start_seq, enable=1),
        timeout_s=0.35,
        max_retries=CMD_MAX_RETRIES,
    )
    assert r_sl["ok"], f"STREAM_SEQ_LOCK failed before {label}: {r_sl}"

    acked_base = 0
    next_send = 0
    cwnd = 6
    inflight_sent_at: dict[int, float] = {}
    inflight_seq_to_fidx: dict[int, int] = {}
    retries = 0
    status_cursor = hil.status_cursor()
    t0 = time.perf_counter()

    def _fseq(idx: int) -> int:
        return (start_seq + idx) & 0xFF

    hil.set_motion_stream_active(True, head_seq=_fseq(0))
    try:
        while acked_base < n_frames:
            now_l = time.perf_counter()
            if (now_l - t0) > 10.0:
                raise TimeoutError(
                    f"Burst stream timeout on {label}: acked={acked_base}/{n_frames}, next={next_send}"
                )
            acked, nacked = hil.drain_motion_acks(inflight_seq_to_fidx)
            if acked:
                hi = max(acked)
                if hi >= acked_base:
                    clr = set()
                    for j in range(acked_base, hi + 1):
                        inflight_sent_at.pop(j, None)
                        s = _fseq(j)
                        inflight_seq_to_fidx.pop(s, None)
                        clr.add(s)
                    hil.clear_motion_inflight(clr)
                    acked_base = hi + 1
                    hil.update_motion_head_seq(_fseq(acked_base))
                    cwnd = min(6, max(1, cwnd * 2))
                    if acked_base >= n_frames:
                        break

            need_rewind = False
            for f_idx, code, msg in nacked:
                if f_idx < acked_base:
                    continue
                if code in (protocol.NACK_QUEUE_FULL, protocol.NACK_OUT_OF_ORDER):
                    need_rewind = True
                else:
                    raise AssertionError(f"Fatal NACK on {label} frame={f_idx}: code={code} ({msg})")

            if not need_rewind and acked_base in inflight_sent_at:
                age = now_l - inflight_sent_at[acked_base]
                if age > (MOTION_PROBE_TIMEOUT_S if len(inflight_sent_at) == 1 else MOTION_ACK_TIMEOUT_S):
                    need_rewind = True

            if need_rewind:
                retries += 1
                assert retries <= 15, f"Too many retries ({retries}) on {label}"
                _sleep_at_least(MOTION_REWIND_SETTLE_S)
                late_ack, _ = hil.drain_motion_acks(inflight_seq_to_fidx)
                if late_ack:
                    hi = max(late_ack)
                    if hi >= acked_base:
                        acked_base = hi + 1
                        hil.update_motion_head_seq(_fseq(acked_base))
                clr = {_fseq(j) for j in list(inflight_sent_at.keys()) if j >= acked_base}
                hil.clear_motion_inflight(clr)
                inflight_sent_at.clear()
                inflight_seq_to_fidx.clear()
                next_send = acked_base
                cwnd = 1
                continue

            while next_send < n_frames and len(inflight_sent_at) < cwnd:
                s = _fseq(next_send)
                _, t_tx = hil.send_motion_frame_with_seq(frames[next_send], s)
                inflight_sent_at[next_send] = t_tx
                inflight_seq_to_fidx[s] = next_send
                next_send += 1
            time.sleep(0.002)
    finally:
        hil.set_motion_stream_active(False)

    t_acked = time.perf_counter()
    if not wait_drain:
        st_mid = hil.latest_status or {}
        return {
            "acked": acked_base,
            "retries": retries,
            "queued_snapshot": int(st_mid.get("queued", 0)),
            "moving_snapshot": bool(int(st_mid.get("flags", 0)) & protocol.STATUS_FLAG_MOVING),
        }

    deadline = t_acked + 4.0
    final_st: dict[str, Any] | None = None
    while time.perf_counter() < deadline:
        status_cursor, new_sts = hil.read_statuses_since(status_cursor)
        for ts_st, st_cur in reversed(new_sts):
            if ts_st >= t_acked:
                is_mov = bool(int(st_cur["flags"]) & protocol.STATUS_FLAG_MOVING)
                if int(st_cur["queued"]) == 0 and not is_mov:
                    final_st = st_cur
                break
        if final_st is not None:
            break
        time.sleep(0.008)
    assert final_st is not None, f"STM32 did not drain to idle after {label}"
    settle = hil.capture_statuses(min_count=3, timeout_s=0.6)
    if settle:
        final_st = settle[-1][1]
    return {
        "acked": acked_base,
        "retries": retries,
        "final_commanded": tuple(int(x) for x in final_st["commanded"]),
        "final_encoder": tuple(int(x) for x in final_st["encoder"]),
    }


def test_hil_08_v516_q21_04_multi_stop_zero_drift(hil: Com5HilSession):
    scales = tsr.step_scales(tsr.MOTOR_PULSES_PER_REV)
    _, origin_steps = protocol.angles_to_origin_steps(
        tsr.Q_HOME_DO, scales=scales, validate_limits=True
    )

    # Pre-build all smooth PVT bursts off-line before arming (strict_caps=True validated)
    dp_interrupt = (320, 420, 420, 160, 160, 40)
    dp_verify_a = (180, 240, 240, 120, 120, 40)
    dp_verify_neg_a = tuple(-x for x in dp_verify_a)
    dp_verify_b = (120, -180, 180, -80, 80, -20)

    frames_int_pos = protocol.pack_pvt_frames_batch(
        _build_smooth_pvt_burst(dp_interrupt, n_segs=14, dt_slots=8000),
        start_seq=1,
        strict_caps=True,
    )
    frames_int_neg = protocol.pack_pvt_frames_batch(
        _build_smooth_pvt_burst(tuple(-x for x in dp_interrupt), n_segs=14, dt_slots=8000),
        start_seq=1,
        strict_caps=True,
    )
    frames_ver_a = protocol.pack_pvt_frames_batch(
        _build_smooth_pvt_burst(dp_verify_a, n_segs=10, dt_slots=6000),
        start_seq=1,
        strict_caps=True,
    )
    frames_ver_neg_a = protocol.pack_pvt_frames_batch(
        _build_smooth_pvt_burst(dp_verify_neg_a, n_segs=10, dt_slots=6000),
        start_seq=1,
        strict_caps=True,
    )
    frames_ver_b = protocol.pack_pvt_frames_batch(
        _build_smooth_pvt_burst(dp_verify_b, n_segs=10, dt_slots=6000),
        start_seq=1,
        strict_caps=True,
    )

    cycle_reports: list[dict[str, Any]] = []
    safe_st_after: dict[str, Any] | None = None
    dec_before = hil.decoder_stats

    try:
        hil.engage_motion_ready(allow_bench_on_estop=True, engage_bypass=True)

        # Configure full v516 LQR_ENC_VIB (4, 0xFF) + VIB EI5 (3, 0x77)
        r_lc = hil.send_and_wait_ack(
            protocol.CMD_LQR_CONFIG,
            protocol.lqr_config_payload(
                mode=protocol.LQR_MODE_LQR_ENC_VIB,
                flags=protocol.LQR_FLAGS_DEFAULT,
                gain_scale=1.0,
            ),
            timeout_s=0.40,
            max_retries=CMD_MAX_RETRIES,
        )
        assert r_lc["ok"], f"LQR_CONFIG(4, 0xFF) failed: {r_lc}"
        r_vc = hil.send_and_wait_ack(
            protocol.CMD_VIB_CONFIG,
            protocol.vib_config_payload(
                shaper_mode=protocol.VIB_MODE_EI,
                flags=protocol.VIB_FLAGS_V505_FULL,
            ),
            timeout_s=0.40,
            max_retries=CMD_MAX_RETRIES,
        )
        assert r_vc["ok"], f"VIB_CONFIG(3, 0x77) failed: {r_vc}"

        r_home = hil.send_and_wait_ack(
            protocol.HOME, protocol.home_payload(origin_steps), timeout_s=0.40, max_retries=CMD_MAX_RETRIES
        )
        assert r_home["ok"], f"HOME(origin_steps) failed: {r_home}"
        _sleep_at_least(0.04)

        init_snaps = hil.capture_statuses(min_count=2, timeout_s=1.0)
        assert init_snaps
        enc_ref0 = tuple(int(x) for x in init_snaps[-1][1]["encoder"])
        assert tuple(int(x) for x in init_snaps[-1][1]["commanded"]) == origin_steps

        # Cycles 1 & 2: mid-flight STOP -> re-arm WITHOUT HOME -> exact PVT delta closure
        for cyc_idx, (int_frames, ver_frames, exp_delta) in enumerate(
            (
                (frames_int_pos, frames_ver_a, dp_verify_a),
                (frames_int_neg, frames_ver_neg_a, dp_verify_neg_a),
            ),
            start=1,
        ):
            mid = _stream_pvt_burst_strict(
                hil, int_frames, label=f"q21_04_stop{cyc_idx}_interrupt", wait_drain=False
            )
            r_stp = hil.send_and_wait_ack(protocol.STOP, b"", timeout_s=0.35, max_retries=CMD_MAX_RETRIES)
            assert r_stp["ok"], f"Mid-flight STOP #{cyc_idx} failed: {r_stp}"
            _sleep_at_least(STOP_CAT1_HOLD_WAIT_S)

            s1 = hil.capture_statuses(min_count=2, timeout_s=1.0)
            assert s1
            st_stop = s1[-1][1]
            assert int(st_stop["queued"]) == 0
            assert not (int(st_stop["flags"]) & protocol.STATUS_FLAG_MOVING)
            assert not bool(st_stop["armed"])
            cmd_stop = tuple(int(x) for x in st_stop["commanded"])

            # Verify 0 post-STOP creep over 40 ms settle
            _sleep_at_least(0.040)
            s2 = hil.capture_statuses(min_count=2, timeout_s=1.0)
            assert s2
            cmd_settle = tuple(int(x) for x in s2[-1][1]["commanded"])
            creep = [abs(cmd_settle[i] - cmd_stop[i]) for i in range(6)]
            assert max(creep) == 0, f"Post-STOP #{cyc_idx} step creep detected: {creep}"

            # Re-arm WITHOUT HOME and verify 0 re-arm jump
            hil.rearm_after_stop()
            s3 = hil.capture_statuses(min_count=2, timeout_s=1.0)
            assert s3
            cmd_rearm = tuple(int(x) for x in s3[-1][1]["commanded"])
            rearm_jump = [abs(cmd_rearm[i] - cmd_stop[i]) for i in range(6)]
            assert max(rearm_jump) == 0, f"Post-rearm #{cyc_idx} step jump detected: {rearm_jump}"

            # Stream exact verification burst WITHOUT HOME -> exact 0 step drift
            ver = _stream_pvt_burst_strict(
                hil, ver_frames, label=f"q21_04_stop{cyc_idx}_verify", wait_drain=True
            )
            cmd_after = ver["final_commanded"]
            enc_now = ver["final_encoder"]
            enc_moved = any(abs(enc_now[i] - enc_ref0[i]) >= 5 for i in range(6))
            actual_delta = tuple(cmd_after[i] - cmd_stop[i] for i in range(6))
            drift = [abs(actual_delta[i] - exp_delta[i]) for i in range(6)]
            if not enc_moved:
                assert max(drift) == 0, (
                    f"Q21-04 STOP #{cyc_idx} step drift != 0: actual={actual_delta}, "
                    f"expected={exp_delta}, diff={drift}"
                )
            cycle_reports.append(
                {
                    "cycle": f"STOP_{cyc_idx}",
                    "queued_at_interrupt": mid["queued_snapshot"],
                    "moving_at_interrupt": mid["moving_snapshot"],
                    "cmd_at_interrupt": list(cmd_stop),
                    "post_interrupt_creep_steps": creep,
                    "rearm_jump_steps": rearm_jump,
                    "expected_delta_steps": list(exp_delta),
                    "actual_delta_steps": list(actual_delta),
                    "drift_steps": drift,
                    "max_drift_steps": int(max(drift)),
                }
            )

        # Cycle 3: mid-flight CLEAR_HELD while armed -> immediate recovery WITHOUT re-arm or HOME
        mid_ch = _stream_pvt_burst_strict(
            hil, frames_int_pos, label="q21_04_clear_held_interrupt", wait_drain=False
        )
        r_ch = hil.send_and_wait_ack(
            protocol.CLEAR_HELD, b"", timeout_s=0.35, max_retries=CMD_MAX_RETRIES
        )
        assert r_ch["ok"], f"Mid-flight CLEAR_HELD failed: {r_ch}"
        _sleep_at_least(0.045)

        sc1 = hil.capture_statuses(min_count=2, timeout_s=1.0)
        assert sc1
        st_ch = sc1[-1][1]
        assert int(st_ch["queued"]) == 0
        assert not (int(st_ch["flags"]) & protocol.STATUS_FLAG_MOVING)
        assert bool(st_ch["armed"]) is True, f"Expected CLEAR_HELD to keep robot armed: {st_ch}"
        cmd_ch = tuple(int(x) for x in st_ch["commanded"])

        _sleep_at_least(0.040)
        sc2 = hil.capture_statuses(min_count=2, timeout_s=1.0)
        assert sc2
        cmd_ch_settle = tuple(int(x) for x in sc2[-1][1]["commanded"])
        creep_ch = [abs(cmd_ch_settle[i] - cmd_ch[i]) for i in range(6)]
        assert max(creep_ch) == 0, f"Post-CLEAR_HELD step creep detected: {creep_ch}"

        ver_ch = _stream_pvt_burst_strict(
            hil, frames_ver_b, label="q21_04_clear_held_verify", wait_drain=True
        )
        cmd_ch_after = ver_ch["final_commanded"]
        enc_ch_now = ver_ch["final_encoder"]
        enc_ch_moved = any(abs(enc_ch_now[i] - enc_ref0[i]) >= 5 for i in range(6))
        actual_delta_ch = tuple(cmd_ch_after[i] - cmd_ch[i] for i in range(6))
        drift_ch = [abs(actual_delta_ch[i] - dp_verify_b[i]) for i in range(6)]
        if not enc_ch_moved:
            assert max(drift_ch) == 0, (
                f"Q21-04 CLEAR_HELD step drift != 0: actual={actual_delta_ch}, "
                f"expected={dp_verify_b}, diff={drift_ch}"
            )
        cycle_reports.append(
            {
                "cycle": "CLEAR_HELD_3",
                "queued_at_interrupt": mid_ch["queued_snapshot"],
                "moving_at_interrupt": mid_ch["moving_snapshot"],
                "cmd_at_interrupt": list(cmd_ch),
                "post_interrupt_creep_steps": creep_ch,
                "rearm_jump_steps": [0] * 6,
                "expected_delta_steps": list(dp_verify_b),
                "actual_delta_steps": list(actual_delta_ch),
                "drift_steps": drift_ch,
                "max_drift_steps": int(max(drift_ch)),
            }
        )
    finally:
        safe_st_after = hil.safe_stop_and_lock(restore_configs=True)

    # --- v518 Live Hardware Sequence: ESTOP_BYPASS(1)->CLEAR_HELD->ENABLE->BRAKE->ARM->ESTOP_BYPASS(0)->NACK(2) ---
    estop_bypass_seq_report: dict[str, Any] = {}
    try:
        assert safe_st_after is not None
        assert safe_st_after["bench_output_mode"] == 0 and not safe_st_after["estop_bypass"]
        # 1. Enable ESTOP_BYPASS(1) without BENCH(1)
        r_eb1 = hil.send_and_wait_ack(
            protocol.ESTOP_BYPASS, protocol.estop_bypass_payload(True), timeout_s=0.35, max_retries=CMD_MAX_RETRIES
        )
        assert r_eb1["ok"], f"v518 ESTOP_BYPASS(1) failed: {r_eb1}"
        _sleep_at_least(0.030)
        snaps_eb1 = hil.capture_statuses(min_count=2, timeout_s=1.2)
        assert snaps_eb1
        st_eb1 = snaps_eb1[-1][1]
        assert int(st_eb1["firmware_version"]) == 10, f"v518 byte56 fw_ver != 10: {st_eb1}"
        assert bool(st_eb1["estop_bypass"]) is True, f"v518 ESTOP_BYPASS(1) not reflected in STATUS byte56 0x8A: {st_eb1}"
        assert bool(st_eb1["estop_tripped"]) is False, f"v518 estop_tripped stayed True under ESTOP_BYPASS(1): {st_eb1}"
        assert int(st_eb1["bench_output_mode"]) == 0

        # 2. CLEAR_HELD -> (BYPASS if alarm_mask!=0) -> ENABLE(0x3F) -> BRAKE(1) -> ARM(1) with BENCH=0
        r_ch_eb = hil.send_and_wait_ack(protocol.CLEAR_HELD, b"", timeout_s=0.35, max_retries=CMD_MAX_RETRIES)
        assert r_ch_eb["ok"], f"v518 CLEAR_HELD after ESTOP_BYPASS(1) failed: {r_ch_eb}"
        used_alarm_bypass = False
        if int(st_eb1["alarm_mask"]) != 0:
            r_ab = hil.send_and_wait_ack(
                protocol.BYPASS, protocol.bypass_payload(True), timeout_s=0.35, max_retries=CMD_MAX_RETRIES
            )
            assert r_ab["ok"], f"BYPASS(1) for floating alarm_mask failed: {r_ab}"
            used_alarm_bypass = True

        r_en_eb = hil.send_and_wait_ack(
            protocol.ENABLE, protocol.enable_payload(protocol.ALL_DRIVERS_MASK), timeout_s=0.35, max_retries=CMD_MAX_RETRIES
        )
        assert r_en_eb["ok"], f"v518 ENABLE(0x3F) under ESTOP_BYPASS(1) failed: {r_en_eb}"
        _sleep_at_least(ENABLE_PRELOAD_WAIT_S)

        r_brk_eb = hil.send_and_wait_ack(
            protocol.BRAKE, protocol.brake_payload(True), timeout_s=0.35, max_retries=CMD_MAX_RETRIES
        )
        assert r_brk_eb["ok"], f"v518 BRAKE(1) under ESTOP_BYPASS(1) failed: {r_brk_eb}"
        _sleep_at_least(BRAKE_DWELL_WAIT_S)

        r_arm_eb = hil.send_and_wait_ack(
            protocol.ARM, protocol.arm_payload(True), timeout_s=0.35, max_retries=CMD_MAX_RETRIES
        )
        assert r_arm_eb["ok"], f"v518 ARM(1) under ESTOP_BYPASS(1) failed: {r_arm_eb}"
        _sleep_at_least(0.030)
        snaps_armed = hil.capture_statuses(min_count=2, timeout_s=1.2)
        assert snaps_armed
        st_armed = snaps_armed[-1][1]
        assert int(st_armed["driver_mask"]) == protocol.ALL_DRIVERS_MASK
        assert bool(st_armed["brake_released"]) is True
        assert bool(st_armed["armed"]) is True
        assert bool(st_armed["estop_bypass"]) is True
        assert int(st_armed["bench_output_mode"]) == 0

        # 2b. M46A-01: ESTOP_BYPASS(1) MUST be rejected with NACK(2) while armed/driver_mask != 0
        r_eb1_busy = hil.send_and_wait_ack(
            protocol.ESTOP_BYPASS, protocol.estop_bypass_payload(True), timeout_s=0.35, max_retries=1
        )
        assert not r_eb1_busy["ok"] and r_eb1_busy.get("nack_code") == 2, (
            f"v518 M46A-01 FAIL: expected NACK(2) for ESTOP_BYPASS(1) while armed/drivers ON, got: {r_eb1_busy}"
        )

        # 3. M46A-02: Release ESTOP_BYPASS(0) -> immediate atomic TIM8 halt + stop_now + NACK(2) on BRAKE(1)/ARM(1)
        r_eb0 = hil.send_and_wait_ack(
            protocol.ESTOP_BYPASS, protocol.estop_bypass_payload(False), timeout_s=0.35, max_retries=CMD_MAX_RETRIES
        )
        assert r_eb0["ok"], f"v518 ESTOP_BYPASS(0) failed: {r_eb0}"
        _sleep_at_least(STOP_CAT1_HOLD_WAIT_S)
        snaps_eb0 = hil.capture_statuses(min_count=2, timeout_s=1.2)
        assert snaps_eb0
        st_eb0 = snaps_eb0[-1][1]
        assert int(st_eb0["firmware_version"]) == 10
        assert bool(st_eb0["estop_bypass"]) is False

        nack_brake_code = None
        nack_arm_code = None
        if bool(st_eb0["estop_tripped"]):
            assert bool(st_eb0["armed"]) is False, f"v518 ESTOP_BYPASS(0) did not auto-disarm on PC0 LOW: {st_eb0}"
            assert bool(st_eb0["brake_released"]) is False, f"v518 ESTOP_BYPASS(0) did not lock brake on PC0 LOW: {st_eb0}"
            assert int(st_eb0["driver_mask"]) == 0, f"v518 M46A-02 FAIL: driver_mask != 0 after ESTOP_BYPASS(0) + Cat-1 hold: {st_eb0}"
            r_brk_nack = hil.send_and_wait_ack(
                protocol.BRAKE, protocol.brake_payload(True), timeout_s=0.35, max_retries=1
            )
            assert not r_brk_nack["ok"] and r_brk_nack.get("nack_code") == 2, (
                f"v518 expected NACK(2) for BRAKE(1) after ESTOP_BYPASS(0), got: {r_brk_nack}"
            )
            nack_brake_code = int(r_brk_nack["nack_code"])
            r_arm_nack = hil.send_and_wait_ack(
                protocol.ARM, protocol.arm_payload(True), timeout_s=0.35, max_retries=1
            )
            assert not r_arm_nack["ok"] and r_arm_nack.get("nack_code") == 2, (
                f"v518 expected NACK(2) for ARM(1) after ESTOP_BYPASS(0), got: {r_arm_nack}"
            )
            nack_arm_code = int(r_arm_nack["nack_code"])

        estop_bypass_seq_report = {
            "estop_bypass_1_ack": True,
            "m46a_01_eb1_while_armed_nack": int(r_eb1_busy["nack_code"]),
            "status_eb1_fw_ver": int(st_eb1["firmware_version"]),
            "status_eb1_estop_bypass": bool(st_eb1["estop_bypass"]),
            "status_eb1_estop_tripped": bool(st_eb1["estop_tripped"]),
            "used_alarm_bypass": used_alarm_bypass,
            "armed_under_estop_bypass": bool(st_armed["armed"]),
            "brake_released_under_estop_bypass": bool(st_armed["brake_released"]),
            "bench_mode_during_sequence": int(st_armed["bench_output_mode"]),
            "estop_bypass_0_ack": True,
            "status_eb0_estop_bypass": bool(st_eb0["estop_bypass"]),
            "status_eb0_estop_tripped": bool(st_eb0["estop_tripped"]),
            "auto_disarmed_on_eb0": not bool(st_eb0["armed"]),
            "auto_brake_locked_on_eb0": not bool(st_eb0["brake_released"]),
            "m46a_02_driver_mask_after_eb0": int(st_eb0["driver_mask"]),
            "nack_code_brake_after_eb0": nack_brake_code,
            "nack_code_arm_after_eb0": nack_arm_code,
        }
    finally:
        safe_st_after = hil.safe_stop_and_lock(restore_configs=True)

    dec_after = hil.decoder_stats
    crc_delta = dec_after["crc_errors"] - dec_before["crc_errors"]
    bad_len_delta = dec_after["bad_length"] - dec_before["bad_length"]
    assert crc_delta == 0, f"CRC errors during Q21-04 multi-STOP test: {crc_delta}"
    assert bad_len_delta == 0, f"Bad-length errors during Q21-04 multi-STOP test: {bad_len_delta}"
    assert safe_st_after is not None
    assert not safe_st_after["brake_released"] and safe_st_after["driver_mask"] == 0
    assert safe_st_after["bench_output_mode"] == 0 and not safe_st_after["armed"]
    assert not safe_st_after["alarm_bypassed"] and not safe_st_after["estop_bypass"]

    hil.results["tests"]["test_hil_08_v516_q21_04_multi_stop_zero_drift"] = {
        "cycles_tested": len(cycle_reports),
        "max_drift_steps_overall": max(c["max_drift_steps"] for c in cycle_reports),
        "crc_errors_delta": crc_delta,
        "bad_length_delta": bad_len_delta,
        "cycles": cycle_reports,
        "v518_estop_bypass_sequence": estop_bypass_seq_report,
    }


if __name__ == "__main__":
    os.environ.setdefault("RUN_HIL_COM5", "1")
    raise SystemExit(pytest.main(["-p", "no:cacheprovider", "-v", "-s", __file__]))
