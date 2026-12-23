"""Protocol codec & C-firmware parity test suite for E:\\DATN\\code\\STM32\\lqr_enocder.

Covers:
1. CRC16/CCITT-FALSE standard vector (0x29B1) & C lookup-table parity with main.c.
2. Cold importtime budget of modules/protocol.py (< 15 ms, lazy numpy).
3. Full round-trip (frame / pack_frame_into / Decoder) for all legacy commands
   (PING..BYPASS, PVT, SET_BAUD, FEED_OVERRIDE, PVT_BATCH, PVT_Q46, STREAM_SEQ,
   GET_DISCONNECT_POSE, CLEAR_DISCONNECT_POSE, DISCONNECT_POSE).
4. Decoder edge cases: byte-by-byte fragmentation, noise resync, CRC errors,
   bad payload length, buffer compaction, overflow cap, reconnect_reset().
5. New LQR (0x30/0x31/0xB1), Anti-Vibration (0x32/0x33/0xB3), and APP_VERSION=500
   codecs & C firmware cross-checks against stm/ENCODER/Core/Src/main.c.
"""

from __future__ import annotations

import math
import re
import struct
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

PYTHON_DIR = Path(__file__).resolve().parents[1]
PROJECT_DIR = PYTHON_DIR.parent
MAIN_C_PATH = PROJECT_DIR / "stm" / "ENCODER" / "Core" / "Src" / "main.c"
APP_VERSION_H_PATH = PROJECT_DIR / "stm" / "ENCODER" / "Core" / "Inc" / "robot_app_version.h"

if str(PYTHON_DIR) not in sys.path:
    sys.path.insert(0, str(PYTHON_DIR))

from modules import protocol  # noqa: E402


# ---------------------------------------------------------------------------
# Helpers & Single-Source-Of-Truth (SSOT) v509 Gain Table
# ---------------------------------------------------------------------------

_V509_GAIN_SSOT: tuple[tuple[str, float], ...] = (
    ("LQR_V505_LUGRE_LPF_ALPHA", 0.52),
    ("LQR_V508_LUGRE_VEPS_SCALE", 1.20),
    ("LQR_V509_LUGRE_KEP", 20.0),
    ("LQR_V507_EKF_EV_BLEND", 0.16),
    ("LQR_V505_EKF_LAMBDA_D", 0.940),
    ("LQR_V509_EKF_GAMMA_SCALE", 0.60),
)
_V509_GAIN_SSOT_MAP: dict[str, float] = dict(_V509_GAIN_SSOT)


def _extract_c_float_macro(src: str, macro: str) -> float:
    m = re.search(rf"#\s*define\s+{re.escape(macro)}\s+\(?\s*([+-]?\d+(?:\.\d+)?)[fF]?\s*\)?", src)
    assert m is not None, f"Missing C #define {macro}"
    return float(m.group(1))


def _read_text(path: Path) -> str:
    return path.read_text(encoding="utf-8", errors="replace")


def _encode_status_v10(
    *,
    uptime_ms: int = 123456,
    flags: int = 0x03,
    faults: int = 0x00,
    encoder: tuple[int, ...] = (10, -20, 30, -40, 50, -60),
    commanded: tuple[int, ...] = (100, 200, -300, 400, -500, 600),
    queued: int = 7,
    driver_mask: int = 0x3F,
    bench_output_mode: int = 0,
    rx_overflow: bool = False,
    alarm_bypassed: bool = False,
    brake_released: bool = True,
    firmware_version: int = 10,
) -> bytes:
    rq = (
        (queued & 0x1F)
        | ((driver_mask & 0x07) << 5)
        | ((bench_output_mode & 0x03) << 8)
        | ((1 if rx_overflow else 0) << 10)
        | ((driver_mask & 0x38) << 8)
        | (0x4000 if alarm_bypassed else 0)
        | (0x8000 if brake_released else 0)
    )
    return struct.pack(
        "<IBB6i6iHB",
        uptime_ms,
        flags & 0xFF,
        faults & 0xFF,
        *encoder,
        *commanded,
        rq & 0xFFFF,
        firmware_version & 0xFF,
    )


def _encode_status_legacy56(
    *,
    uptime_ms: int = 654321,
    flags: int = 0x01,
    faults: int = 0x02,
    encoder: tuple[int, ...] = (1, 2, 3, 4, 5, 6),
    commanded: tuple[int, ...] = (11, 22, 33, 44, 55, 66),
    queued: int = 5,
    brake_released: bool = True,
) -> bytes:
    rq = (queued & 0xFF) | (0x8000 if brake_released else 0)
    return struct.pack(
        "<IBB6i6iH",
        uptime_ms,
        flags & 0xFF,
        faults & 0xFF,
        *encoder,
        *commanded,
        rq & 0xFFFF,
    )


def _roundtrip_one(kind: int, seq: int, payload: bytes = b"") -> tuple[int, int, bytes]:
    raw_frame = protocol.frame(kind, seq, payload)
    buf = bytearray(len(raw_frame) + 11)
    written = protocol.pack_frame_into(buf, 5, kind, seq, payload)
    assert written == len(raw_frame)
    assert bytes(buf[5 : 5 + written]) == raw_frame

    mv_out = protocol.frame(kind, seq, payload, out=buf, offset=3)
    assert bytes(mv_out) == raw_frame

    dec = protocol.Decoder()
    pkts = dec.feed(raw_frame)
    assert len(pkts) == 1, f"Expected 1 decoded packet for kind=0x{kind:02X}, len={len(payload)}, got {pkts}"
    assert dec.bad == 0
    assert dec.crc_errors == 0
    assert dec.bad_length == 0
    assert dec.pending_bytes() == 0
    return pkts[0]


def _resolve_attr(mod, names: tuple[str, ...]):
    for name in names:
        if hasattr(mod, name):
            return name, getattr(mod, name)
    return None, None


def _parse_c_cmd_defs(src: str) -> dict[str, int]:
    """Extract numeric C #define and enum assignments for ROBOT_* / CMD_* / RESP_*."""
    out: dict[str, int] = {}
    for m in re.finditer(
        r"#\s*define\s+((?:ROBOT|CMD|RESP)_[A-Z0-9_]+)\s+(0x[0-9A-Fa-f]+|\d+)[uUlL]*",
        src,
    ):
        out[m.group(1)] = int(m.group(2), 0)
    enum_m = re.search(r"enum\s+robot_type\s*\{([^}]*)\}", src, re.S)
    if enum_m:
        val = -1
        for item in enum_m.group(1).split(","):
            tok = re.sub(r"/\*.*?\*/", "", item, flags=re.S).strip()
            if not tok:
                continue
            if "=" in tok:
                k, v = tok.split("=", 1)
                k = k.strip()
                v = re.sub(r"[uUlL]+$", "", v.strip())
                val = int(v, 0)
            else:
                k = tok
                val += 1
            out[k] = val
    return out


# ---------------------------------------------------------------------------
# 1. CRC16 & Cold Importtime
# ---------------------------------------------------------------------------

def test_crc16_ccitt_false_standard_vector_and_c_table_parity():
    assert protocol.crc16(b"123456789") == 0x29B1
    assert protocol.crc16(b"") == 0xFFFF
    assert protocol.crc16(b"\x00") == 0xE1F0
    all_bytes = bytes(range(256))
    c1 = protocol.crc16(all_bytes)
    assert c1 == protocol.crc16(memoryview(all_bytes))

    # Cross-check C lookup table in main.c bit-for-bit against protocol.crc16
    src = _read_text(MAIN_C_PATH)
    m = re.search(r"robot_crc16_table\[256\][^{]*\{([^}]*)\}", src, re.S)
    assert m is not None, "robot_crc16_table[256] missing from main.c"
    table = [int(x, 16) for x in re.findall(r"0x([0-9a-fA-F]+)u?", m.group(1))]
    assert len(table) == 256

    def c_sw_crc16(data: bytes) -> int:
        crc = 0xFFFF
        for b in data:
            crc = ((crc << 8) ^ table[((crc >> 8) ^ b) & 0xFF]) & 0xFFFF
        return crc

    for sample in (b"", b"123456789", all_bytes, protocol.pack_ping(7)[2:-2]):
        assert c_sw_crc16(sample) == protocol.crc16(sample)


def test_protocol_cold_importtime_and_lazy_numpy():
    code = (
        "import sys, time; "
        f"sys.path.insert(0, {str(PYTHON_DIR)!r}); "
        "t0 = time.perf_counter(); "
        "import modules.protocol as p; "
        "dt_ms = (time.perf_counter() - t0) * 1000.0; "
        "has_np = 'numpy' in sys.modules; "
        "crc_ok = (p.crc16(b'123456789') == 0x29B1); "
        "print(f'{dt_ms:.3f},{int(has_np)},{int(crc_ok)}')"
    )
    timings = []
    for _ in range(3):
        proc = subprocess.run(
            [sys.executable, "-B", "-c", code],
            capture_output=True,
            text=True,
            check=True,
            timeout=15,
        )
        parts = proc.stdout.strip().split(",")
        assert len(parts) == 3, f"Unexpected subprocess output: {proc.stdout!r}"
        dt_ms, has_np, crc_ok = float(parts[0]), int(parts[1]), int(parts[2])
        assert has_np == 0, "modules.protocol eagerly imported numpy at top-level!"
        assert crc_ok == 1
        timings.append(dt_ms)

    best_ms = min(timings)
    assert best_ms < 15.0, f"protocol.py cold importtime too slow: best={best_ms:.2f} ms (runs={timings})"


# ---------------------------------------------------------------------------
# 2. All Legacy Commands Round-Trip
# ---------------------------------------------------------------------------

def test_legacy_control_commands_roundtrip():
    # PING (1), STOP (5), ACK (7), APP_VERSION_QUERY (12), RESUME (16), CLEAR_HELD (17)
    for idx, kind in enumerate(
        (
            protocol.PING,
            protocol.STOP,
            protocol.ACK,
            protocol.APP_VERSION_QUERY,
            protocol.RESUME,
            protocol.CLEAR_HELD,
            protocol.GET_DISCONNECT_POSE,
            protocol.CLEAR_DISCONNECT_POSE,
        )
    ):
        k, s, p = _roundtrip_one(kind, (10 + idx) & 0xFF, b"")
        assert (k, s, p) == (kind, (10 + idx) & 0xFF, b"")

    # Pack helpers match frame()
    assert protocol.pack_ping(3) == protocol.frame(protocol.PING, 3, b"")
    assert protocol.pack_stop(4) == protocol.frame(protocol.STOP, 4, b"")
    assert protocol.pack_resume(5) == protocol.frame(protocol.RESUME, 5, b"")
    assert protocol.pack_app_version_query(6) == protocol.frame(protocol.APP_VERSION_QUERY, 6, b"")
    assert protocol.pack_get_disconnect_pose(7) == protocol.frame(protocol.GET_DISCONNECT_POSE, 7, b"")
    assert protocol.pack_clear_disconnect_pose(8) == protocol.frame(protocol.CLEAR_DISCONNECT_POSE, 8, b"")

    # 1-byte commands: ARM (2), ENABLE (11), BRAKE (18), BYPASS (19)
    for kind, pl in (
        (protocol.ARM, protocol.arm_payload(False)),
        (protocol.ARM, protocol.arm_payload(True)),
        (protocol.ENABLE, protocol.enable_payload(0x00)),
        (protocol.ENABLE, protocol.enable_payload(0x3F)),
        (protocol.ENABLE, protocol.enable_payload((True, False, True, False, True, False))),
        (protocol.BRAKE, protocol.brake_payload(False)),
        (protocol.BRAKE, protocol.brake_payload(True)),
        (protocol.BYPASS, protocol.bypass_payload(False)),
        (protocol.BYPASS, protocol.bypass_payload(True)),
    ):
        k, s, p = _roundtrip_one(kind, 42, pl)
        assert (k, s, p) == (kind, 42, pl)

    # ENABLE single-axis toggle helpers
    assert protocol.driver_states_to_mask((True, False, True, False, True, True)) == 0b110101
    assert protocol.driver_mask_to_states(0b110101) == (True, False, True, False, True, True)
    fr_ax, new_m = protocol.pack_enable_axis(2, enabled=True, current_mask=0x01, seq=9)
    assert new_m == 0x05
    assert protocol.Decoder().feed(fr_ax) == [(protocol.ENABLE, 9, b"\x05")]

    # NACK (8): 0B and 1B
    assert _roundtrip_one(protocol.NACK, 20, b"") == (protocol.NACK, 20, b"")
    for code in range(1, 11):
        k, s, p = _roundtrip_one(protocol.NACK, code, bytes((code,)))
        assert (k, s, p) == (protocol.NACK, code, bytes((code,)))
        msg = protocol.decode_nack_reason(p)
        assert str(code) in msg

    # APP_VERSION_REPLY (13): 2B
    ver_pl = struct.pack("<H", 500)
    k, s, p = _roundtrip_one(protocol.APP_VERSION_REPLY, 99, ver_pl)
    assert (k, s) == (protocol.APP_VERSION_REPLY, 99)
    assert protocol.parse_app_version(p) == 500
    with pytest.raises(ValueError):
        protocol.parse_app_version(b"\x00\x00")
    with pytest.raises(ValueError):
        protocol.parse_app_version(b"\x01")


def test_legacy_home_and_pause_roundtrip():
    # HOME (3): 0B and 24B
    assert _roundtrip_one(protocol.HOME, 1, protocol.home_payload(None)) == (protocol.HOME, 1, b"")
    origin_steps = (0, 70000, -123456, 55555, -21000, 999)
    h24 = protocol.home_payload(origin_steps)
    assert len(h24) == 24
    k, s, p = _roundtrip_one(protocol.HOME, 2, h24)
    assert (k, s) == (protocol.HOME, 2)
    assert struct.unpack("<6i", p) == origin_steps

    fr_ha, steps_ha, q_ha = protocol.pack_home_angles((0.0, 90.0, 0.0, 0.0, -90.0, 0.0), seq=11, ppr=4000)
    assert q_ha == (0.0, 90.0, 0.0, 0.0, -90.0, 0.0)
    decoded = protocol.Decoder().feed(fr_ha)
    assert decoded == [(protocol.HOME, 11, struct.pack("<6i", *steps_ha))]

    # PAUSE (15): 0B and 24B
    assert _roundtrip_one(protocol.PAUSE, 3, b"") == (protocol.PAUSE, 3, b"")
    decel = (15000, 20000, 20000, 18000, 12000, 5000)
    p24 = protocol.pause_payload(decel)
    assert len(p24) == 24
    k, s, p = _roundtrip_one(protocol.PAUSE, 4, p24)
    assert (k, s) == (protocol.PAUSE, 4)
    assert struct.unpack("<6I", p) == decel
    assert protocol.pack_pause(seq=4, decel_rates=decel) == protocol.frame(protocol.PAUSE, 4, p24)
    with pytest.raises(ValueError):
        protocol.pause_payload((0, 1, 1, 1, 1, 1))
    with pytest.raises(ValueError):
        protocol.pause_payload((200001, 1, 1, 1, 1, 1))


def test_legacy_move_16b_28b_and_vectorized_batch_roundtrip():
    # Single 28B MOVE
    t28 = (1000, -2000, 300000, -400000, 500, -600)
    pl28 = protocol.move_payload(20000, t28)
    assert len(pl28) == 28
    k, s, p = _roundtrip_one(protocol.MOVE, 7, pl28)
    assert (k, s, p) == (protocol.MOVE, 7, pl28)
    assert struct.unpack("<I6i", p) == (20000, *t28)

    # Batch 28B (both <8 scalar CRC path and >=8 vectorized LUT16 CRC path)
    for count in (3, 16):
        segs = [(10000 + 100 * i, (i * 10, -i * 20, i * 30, -i * 40, i * 50, -i * 60)) for i in range(count)]
        frames = protocol.pack_move_frames_batch(segs, start_seq=250, compact_16b=False, as_bytes=False)
        assert len(frames) == count
        dec = protocol.Decoder()
        raw_stream = b"".join(frames)
        pkts = dec.feed(raw_stream)
        assert len(pkts) == count
        assert dec.bad == 0 and dec.crc_errors == 0 and dec.bad_length == 0
        for i, (dt_us, tgts) in enumerate(segs):
            exp_seq = (250 + i) & 0xFF
            exp_pl = protocol.move_payload(dt_us, tgts)
            assert frames[i] == protocol.frame(protocol.MOVE, exp_seq, exp_pl)
            assert pkts[i] == (protocol.MOVE, exp_seq, exp_pl)

    # Batch 16B compact delta (both <8 and >=8 vectorized LUT16 CRC path)
    for count in (4, 12):
        deltas = [(20000, (10 + i, -10 - i, 5, -5, 1, -1)) for i in range(count)]
        frames16 = protocol.pack_move_frames_batch(deltas, start_seq=10, compact_16b=True, as_bytes=False)
        raw16 = protocol.pack_move_frames_batch(deltas, start_seq=10, compact_16b=True, as_bytes=True)
        assert b"".join(frames16) == raw16
        dec = protocol.Decoder()
        pkts = dec.feed(raw16)
        assert len(pkts) == count
        for i, (dt_us, dlts) in enumerate(deltas):
            exp_seq = (10 + i) & 0xFF
            exp_pl = struct.pack("<6hI", *dlts, dt_us)
            assert len(exp_pl) == 16
            assert frames16[i] == protocol.frame(protocol.MOVE, exp_seq, exp_pl)
            assert pkts[i] == (protocol.MOVE, exp_seq, exp_pl)

    # Validation checks
    with pytest.raises(ValueError):
        protocol.move_payload(1990, (0,) * 6)
    with pytest.raises(ValueError):
        protocol.move_payload(60010, (0,) * 6)
    with pytest.raises(ValueError):
        protocol.move_payload(10005, (0,) * 6)
    with pytest.raises(ValueError):
        protocol.segments_array_to_move_payloads([(10000, (40000, 0, 0, 0, 0, 0))], compact_16b=True)


def test_legacy_status_56b_and_57b_and_batch_roundtrip():
    enc = (101, -202, 303, -404, 505, -606)
    cmd = (1000, 2000, -3000, 4000, -5000, 6000)
    pl57 = _encode_status_v10(
        uptime_ms=987654,
        flags=protocol.STATUS_FLAG_ON | protocol.STATUS_FLAG_HOMED | protocol.STATUS_FLAG_MOVING,
        faults=0x05,
        encoder=enc,
        commanded=cmd,
        queued=19,
        driver_mask=0x2B,
        bench_output_mode=1,
        rx_overflow=True,
        alarm_bypassed=True,
        brake_released=True,
        firmware_version=10,
    )
    assert len(pl57) == 57
    k, s, p = _roundtrip_one(protocol.STATUS, 55, pl57)
    assert (k, s) == (protocol.STATUS, 55)
    st = protocol.parse_status(p)
    assert st["uptime_ms"] == 987654
    assert st["encoder"] == enc
    assert st["commanded"] == cmd
    assert st["queued"] == 19
    assert st["driver_mask"] == 0x2B
    assert st["bench_output_mode"] == 1
    assert st["rx_overflow"] is True
    assert st["alarm_bypassed"] is True
    assert st["brake_released"] is True
    assert st["motion_permitted"] is True
    assert st["firmware_version"] == 10
    assert st["alarm_mask"] == 0x05
    assert st["estop_tripped"] is False

    alm = protocol.decode_axis_alarms(st)
    assert alm["joint_alarms"] == (True, False, True, False, False, False)
    assert alm["effective_alarms"] == (False,) * 6  # bypassed=True
    assert alm["alarm_labels"] == ("K1", "K3")

    # 56B legacy status
    pl56 = _encode_status_legacy56(
        uptime_ms=111222,
        flags=protocol.STATUS_FLAG_ON,
        faults=protocol.FAULT_ESTOP_BIT | 0x02,
        encoder=enc,
        commanded=cmd,
        queued=9,
        brake_released=True,
    )
    assert len(pl56) == 56
    k56, s56, p56 = _roundtrip_one(protocol.STATUS, 56, pl56)
    assert (k56, s56) == (protocol.STATUS, 56)
    st56 = protocol.parse_status(p56)
    assert st56["uptime_ms"] == 111222
    assert st56["queued"] == 9
    assert st56["estop_tripped"] is True
    assert st56["motion_permitted"] is False
    assert st56["firmware_version"] == 0

    # Batch parse list vs numpy arrays parity
    blob = pl57 * 4
    as_list = protocol.parse_status_batch(blob, as_arrays=False)
    as_arr = protocol.parse_status_batch(blob, as_arrays=True)
    assert len(as_list) == 4 and as_arr["count"] == 4
    assert np.array_equal(as_arr["encoder"][0], np.array(enc, dtype=np.int32))
    assert np.array_equal(as_arr["commanded"][0], np.array(cmd, dtype=np.int32))
    assert int(as_arr["driver_mask"][0]) == 0x2B
    assert bool(as_arr["brake_released"][0]) is True
    assert bool(as_arr["alarm_bypassed"][0]) is True


def test_legacy_diagnostic_120b_roundtrip():
    u10 = (1000, 0, 0, 0, 0, 500, 0xF0000100, 0x0000000D, 0xC0000000, 0x00000077)
    tail16 = bytes(range(16))
    u16 = (
        1, 1, protocol.PFR1_MAGIC, 5555, 1000, 1200, 2400, 4800,
        550000000, (1000 << 16) | 1000, protocol.PFR2_MAGIC, 3, 100, 900, 50, 1,
    )
    pl120 = struct.pack("<10I16s16I", *u10, tail16, *u16)
    assert len(pl120) == 120
    k, s, p = _roundtrip_one(protocol.DIAGNOSTIC, 13, pl120)
    assert (k, s) == (protocol.DIAGNOSTIC, 13)
    d = protocol.parse_rx_diagnostics(p, strict_magic=True)
    assert d["pfr1_valid"] is True
    assert d["pfr2_valid"] is True
    assert d["dma_qualified"] is True
    assert d["run_clean_completion"] is True
    assert d["system_core_clock_hz"] == 550000000


def test_legacy_pvt_set_baud_feed_override_stream_seq_disconnect_pose():
    # PVT (0x26) single + scalar batch (<8) + vectorized batch (>=8)
    dp = (120, -240, 360, -480, 60, -30)
    v0 = (100.0, -200.0, 300.0, -400.0, 50.0, -25.0)
    v1 = (150.0, -150.0, 250.0, -350.0, 75.0, -12.5)
    pl52 = protocol.pvt_payload(4000, dp, v0, v1)
    assert len(pl52) == 52
    k, s, p = _roundtrip_one(protocol.PVT, 31, pl52)
    assert (k, s) == (protocol.PVT, 31)
    up = protocol.unpack_pvt_payload(p)
    assert up["dt_slots"] == 4000
    assert up["dp"] == dp
    assert all(abs(a - b) <= 1e-6 for a, b in zip(up["v0_step_s"], v0))
    assert all(abs(a - b) <= 1e-6 for a, b in zip(up["v1_step_s"], v1))

    pvt_segs = [(4000, dp, v0, v1) for _ in range(10)]
    pvt_frames = protocol.pack_pvt_frames_batch(pvt_segs, start_seq=20, as_bytes=False)
    assert len(pvt_frames) == 10
    dec = protocol.Decoder()
    pkts = dec.feed(b"".join(pvt_frames))
    assert len(pkts) == 10 and dec.crc_errors == 0 and dec.bad == 0
    for i, fr in enumerate(pvt_frames):
        assert fr == protocol.frame(protocol.PVT, (20 + i) & 0xFF, pl52)

    # SET_BAUD (0x27)
    for baud in protocol.SUPPORTED_BAUDS:
        fr_b = protocol.pack_set_baud(baud, seq=12)
        pkts_b = protocol.Decoder().feed(fr_b)
        assert pkts_b == [(protocol.SET_BAUD, 12, struct.pack("<I", baud))]
    with pytest.raises(ValueError):
        protocol.set_baud_payload(115200)

    # FEED_OVERRIDE (0x28)
    for req_pm, exp_pm in ((10, 50), (50, 50), (1000, 1000), (1500, 1500), (3000, 1500)):
        fr_f = protocol.pack_feed_override(req_pm, seq=14)
        pkts_f = protocol.Decoder().feed(fr_f)
        assert pkts_f == [(protocol.FEED_OVERRIDE, 14, struct.pack("<H", exp_pm))]
    with pytest.raises(ValueError):
        protocol.feed_override_payload(float("nan"))

    # PVT_BATCH (0x29): 1, 2, 3 segs (40B, 80B, 120B) + int16 overflow fallback to PVT (0x26)
    for k_segs in (1, 2, 3):
        pl_b = protocol.pvt_batch_payload(pvt_segs[:k_segs])
        assert len(pl_b) == 40 * k_segs
        kd, sd, pd = _roundtrip_one(protocol.PVT_BATCH, k_segs, pl_b)
        assert (kd, sd) == (protocol.PVT_BATCH, k_segs)
        unpacked_b = protocol.unpack_pvt_batch_payload(pd)
        assert len(unpacked_b) == k_segs
        assert unpacked_b[0]["dp"] == dp

    mixed_segs = [
        (4000, (10, -10, 5, -5, 1, -1), v0, v1),
        (4000, (50000, 0, 0, 0, 0, 0), v0, v1),  # exceeds int16 -> fallback to PVT 0x26
        (4000, (20, -20, 3, -3, 2, -2), v0, v1),
    ]
    batch_frames, counts = protocol.pack_pvt_batch_frames(mixed_segs, start_seq=5, return_counts=True)
    assert counts == [1, 1, 1]
    dec_m = protocol.Decoder()
    pkts_m = dec_m.feed(b"".join(batch_frames))
    assert [pk[0] for pk in pkts_m] == [protocol.PVT_BATCH, protocol.PVT, protocol.PVT_BATCH]

    # PVT_Q46 (0x2A): 124B single + vectorized batch parity
    pl_q46 = protocol.pvt_q46_payload((4000, dp, v0, v1))
    assert len(pl_q46) == 124
    kq, sq, pq = _roundtrip_one(protocol.PVT_Q46, 77, pl_q46)
    assert (kq, sq) == (protocol.PVT_Q46, 77)
    uq = protocol.unpack_pvt_q46_payload(pq)
    assert uq["dt_slots"] == 4000
    assert uq["dp"] == dp
    assert 50 <= uq["safe_feed_permille"] <= 1500
    assert len(uq["vel_q46"]) == 6 and len(uq["acc_q46"]) == 6 and len(uq["jrk_q46"]) == 6

    q46_frames = protocol.pack_pvt_q46_frames(pvt_segs, start_seq=100, as_bytes=False)
    assert len(q46_frames) == 10
    assert q46_frames[0] == protocol.frame(protocol.PVT_Q46, 100, pl_q46)
    dec_q = protocol.Decoder()
    pkts_q = dec_q.feed(b"".join(q46_frames))
    assert len(pkts_q) == 10 and dec_q.crc_errors == 0 and dec_q.bad == 0

    # STREAM_SEQ (0x2B): 0B, 1B, 2B
    assert _roundtrip_one(protocol.STREAM_SEQ, 1, b"") == (protocol.STREAM_SEQ, 1, b"")
    assert _roundtrip_one(protocol.STREAM_SEQ, 2, protocol.stream_seq_lock_payload(17, enable=1)) == (
        protocol.STREAM_SEQ,
        2,
        b"\x11",
    )
    assert _roundtrip_one(protocol.STREAM_SEQ, 3, protocol.stream_seq_payload(1, 33)) == (
        protocol.STREAM_SEQ,
        3,
        b"\x01\x21",
    )
    assert _roundtrip_one(protocol.STREAM_SEQ, 4, protocol.stream_seq_payload(0, 0)) == (
        protocol.STREAM_SEQ,
        4,
        b"\x00\x00",
    )

    # DISCONNECT_POSE (0x95): 49B payload & 57B full frame decode
    dp_steps = (100, 70000, -500, 200, -21000, 50)
    dp_enc = (98, 69995, -498, 199, -20997, 50)
    pl49 = protocol.disconnect_pose_payload(True, dp_steps, dp_enc)
    assert len(pl49) == 49
    fr57 = protocol.pack_disconnect_pose_reply(True, dp_steps, dp_enc, seq=61)
    assert len(fr57) == 57
    kd, sd, pd = _roundtrip_one(protocol.DISCONNECT_POSE, 61, pl49)
    assert (kd, sd) == (protocol.DISCONNECT_POSE, 61)
    parsed_pl = protocol.decode_disconnect_pose_payload(pd)
    parsed_fr = protocol.decode_disconnect_pose_payload(fr57)
    assert parsed_pl == parsed_fr
    assert parsed_pl["valid"] is True
    assert parsed_pl["steps"] == dp_steps
    assert parsed_pl["enc"] == dp_enc
    assert all(math.isfinite(x) for x in parsed_pl["step_deg"])
    assert all(math.isfinite(x) for x in parsed_pl["enc_deg"])


# ---------------------------------------------------------------------------
# 3. Decoder Edge Cases
# ---------------------------------------------------------------------------

def test_decoder_byte_by_byte_fragmentation_and_noise_resync():
    frames = [
        protocol.pack_ping(1),
        protocol.pack_arm(True, seq=2),
        protocol.pack_home(seq=3, origin_steps=(0, 70000, 0, 0, -21000, 0)),
        protocol.frame(protocol.STATUS, 4, _encode_status_v10()),
        protocol.pack_stop(5),
    ]
    # Interleave leading garbage, split-boundary 0xA5, and fake SOF with bad kind/len
    stream = (
        b"\x00\xFF\x12\xA5"  # leading garbage ending in 0xA5 right before real SOF
        + frames[0]
        + b"\xDE\xAD\xBE\xEF"
        + frames[1]
        + b"\xA5\x5A\xFE\x00\x00\x00\x00\x00"  # fake SOF with unknown kind 0xFE
        + frames[2]
        + frames[3]
        + b"\xAA\xBB"
        + frames[4]
    )

    dec = protocol.Decoder()
    decoded = []
    for i in range(len(stream)):
        decoded.extend(dec.feed(stream[i : i + 1]))

    assert [k for k, _, _ in decoded] == [
        protocol.PING,
        protocol.ARM,
        protocol.HOME,
        protocol.STATUS,
        protocol.STOP,
    ]
    assert [s for _, s, _ in decoded] == [1, 2, 3, 4, 5]
    assert dec.crc_errors == 0
    assert dec.bad_length >= 1
    assert dec.resync_count >= 2
    assert dec.bad > 0
    assert dec.pending_bytes() == 0


def test_decoder_corrupted_crc_and_bad_length_rejection():
    valid_ping = protocol.pack_ping(10)
    valid_arm = protocol.pack_arm(True, seq=11)

    # 1. Corrupt CRC byte
    bad_crc = bytearray(protocol.pack_home(seq=12, origin_steps=(1, 2, 3, 4, 5, 6)))
    bad_crc[-1] ^= 0x01

    # 2. Corrupt payload byte (also breaks CRC)
    bad_payload = bytearray(protocol.pack_arm(True, seq=13))
    bad_payload[6] ^= 0x80

    # 3. Bad payload length for known command (PING with 2B payload)
    bad_len_ping = protocol.frame(protocol.PING, 14, b"\x01\x02")

    # 4. Payload length > 128 manually crafted in header
    oversized_hdr = b"\xA5\x5A" + struct.pack("<BBH", protocol.STATUS, 15, 200) + b"\x00\x00"

    dec = protocol.Decoder()
    out = dec.feed(
        bytes(bad_crc)
        + valid_ping
        + bytes(bad_payload)
        + bad_len_ping
        + oversized_hdr
        + valid_arm
    )
    assert out == [(protocol.PING, 10, b""), (protocol.ARM, 11, b"\x01")]
    assert dec.crc_errors == 2
    assert dec.bad_length == 2
    assert dec.resync_count >= 4


def test_decoder_compaction_overflow_cap_and_reconnect_reset():
    # Compaction threshold
    dec = protocol.Decoder(max_buffer_bytes=512, compaction_threshold=64)
    burst = b"".join(protocol.pack_ping(i & 0xFF) for i in range(20))  # 160 bytes >= 64
    out = dec.feed(burst)
    assert len(out) == 20
    assert dec._read_pos == 0
    assert len(dec.data) == 0
    assert dec.pending_bytes() == 0

    # Overflow cap: inject truncated high-length valid-looking stream + garbage without final
    dec_cap = protocol.Decoder(max_buffer_bytes=272, compaction_threshold=64)
    # Build a valid header claiming 124B PVT_Q46, then feed only partial bytes repeatedly?
    # Better: feed 200 bytes of noise with no SOF, then verify buffer bounded; then force >272 pending
    # by feeding 300 bytes starting with a valid header that is never completed? Wait: 124+8 = 132 < 272.
    # To hit `rem > max_buffer_bytes` we verify the cap invariant directly by feeding large chunks.
    dec_cap.data.extend(b"\x01" * 400)
    dec_cap.feed(b"\xA5")  # incomplete 1B SOF after garbage triggers discard & cap
    assert dec_cap.pending_bytes() <= dec_cap.max_buffer_bytes
    assert dec_cap.bad >= 400

    # Trailing partial bytes flushed when final=True
    dec_fin = protocol.Decoder()
    partial = protocol.pack_arm(True, seq=1)[:5]
    assert dec_fin.feed(partial) == []
    assert dec_fin.pending_bytes() == 5
    assert dec_fin.feed(b"", final=True) == []
    assert dec_fin.pending_bytes() == 0
    assert dec_fin.bad == 5

    # reconnect_reset(preserve_bad_count=False / True)
    dec_r = protocol.Decoder()
    # Feed 4 garbage bytes + 4-byte partial PING frame (total 8B so feed() scans past garbage)
    dec_r.feed(b"\xFF\xEE\xDD\xCC" + protocol.pack_ping(1)[:4])
    assert dec_r.pending_bytes() == 4
    assert dec_r.bad == 4
    dropped1 = dec_r.reconnect_reset(preserve_bad_count=True)
    assert dropped1 == 4
    assert dec_r.pending_bytes() == 0
    assert dec_r.bad == 4
    assert dec_r.reconnect_count == 1

    dec_r.feed(b"\xAA\xBB\xCC" + protocol.pack_ping(2)[:3])
    dropped2 = dec_r.reconnect_reset(preserve_bad_count=False)
    assert dropped2 == 6
    assert dec_r.bad == 0
    assert dec_r.crc_errors == 0
    assert dec_r.bad_length == 0
    assert dec_r.resync_count == 0
    assert dec_r.reconnect_count == 2


# ---------------------------------------------------------------------------
# 4. Legacy C Firmware Parity (main.c)
# ---------------------------------------------------------------------------

def test_legacy_c_protocol_parity_with_main_c():
    src = _read_text(MAIN_C_PATH)
    c_defs = _parse_c_cmd_defs(src)

    expected = {
        "ROBOT_PING": protocol.PING,
        "ROBOT_ARM": protocol.ARM,
        "ROBOT_HOME": protocol.HOME,
        "ROBOT_MOVE": protocol.MOVE,
        "ROBOT_STOP": protocol.STOP,
        "ROBOT_STATUS": protocol.STATUS,
        "ROBOT_ACK": protocol.ACK,
        "ROBOT_NACK": protocol.NACK,
        "ROBOT_ENABLE": protocol.ENABLE,
        "ROBOT_APP_VERSION_QUERY": protocol.APP_VERSION_QUERY,
        "ROBOT_APP_VERSION_REPLY": protocol.APP_VERSION_REPLY,
        "ROBOT_PAUSE": protocol.PAUSE,
        "ROBOT_RESUME": protocol.RESUME,
        "ROBOT_BRAKE": protocol.BRAKE,
        "ROBOT_BYPASS": protocol.BYPASS,
        "ROBOT_PVT": protocol.PVT,
        "ROBOT_SET_BAUD": protocol.SET_BAUD,
        "ROBOT_FEED_OVERRIDE": protocol.FEED_OVERRIDE,
        "ROBOT_PVT_BATCH": protocol.PVT_BATCH,
        "ROBOT_PVT_Q46": protocol.PVT_Q46,
        "ROBOT_STREAM_SEQ_LOCK": protocol.STREAM_SEQ_LOCK,
        "ROBOT_GET_DISCONNECT_POSE": protocol.GET_DISCONNECT_POSE,
        "ROBOT_CLEAR_DISCONNECT_POSE": protocol.CLEAR_DISCONNECT_POSE,
        "ROBOT_DISCONNECT_POSE": protocol.DISCONNECT_POSE,
    }
    for name, py_val in expected.items():
        assert name in c_defs, f"Missing {name} in main.c"
        assert c_defs[name] == py_val, f"Mismatch for {name}: main.c={c_defs[name]} vs protocol.py={py_val}"


# ---------------------------------------------------------------------------
# 5. NEW Firmware v500, LQR (0x30/0x31/0xB1) & Anti-Vibration (0x32/0x33/0xB3)
# ---------------------------------------------------------------------------

def test_firmware_app_version_500_ssot():
    import hashlib

    hdr = _read_text(APP_VERSION_H_PATH)
    m = re.search(r"#\s*define\s+ROBOT_APP_VERSION\s+(\d+)[uUlL]*", hdr)
    assert m is not None, f"ROBOT_APP_VERSION macro not found in {APP_VERSION_H_PATH}"
    ver = int(m.group(1))
    assert ver == 522, (
        f"Expected ROBOT_APP_VERSION == 522 in robot_app_version.h, got {ver}"
    )
    stm_enc_dir = PROJECT_DIR / "stm" / "ENCODER"
    nap_v522 = stm_enc_dir / "nap_code_lqr_v522.bat"
    nap_latest = stm_enc_dir / "nap_code_lqr.bat"
    assert nap_v522.is_file(), f"Missing 1-click v522 flasher script: {nap_v522}"
    assert nap_latest.is_file(), f"Missing default 1-click flasher script: {nap_latest}"
    nap_v522_txt = _read_text(nap_v522)
    nap_latest_txt = _read_text(nap_latest)
    assert "mode=UR" in nap_v522_txt, "v522 flasher script missing mode=UR comment/flag"
    assert "nap_code_lqr.bat" in nap_v522_txt, "v522 flasher wrapper must delegate to nap_code_lqr.bat"
    assert "mode=UR" in nap_latest_txt, "nap_code_lqr.bat missing mode=UR under-reset flag"
    bin_fw = stm_enc_dir / "Debug" / "ENCODER.bin"
    assert bin_fw.is_file(), f"Missing ENCODER.bin: {bin_fw}"
    raw_bin = bin_fw.read_bytes()
    assert len(raw_bin) == 169_600, f"Expected ENCODER.bin == 169,600 B for v522, got {len(raw_bin)} B"
    sha_hex = hashlib.sha256(raw_bin).hexdigest()
    expected_sha256 = "c3a775718bfa5b7cb88cfd0adbd6b156d189d6d192236e6422d81140833ddd6f"
    assert sha_hex == expected_sha256, f"Unexpected v522 ENCODER.bin SHA256: {sha_hex}"


def test_lqr_protocol_0x30_0x31_0xB1_codec_and_decoder():
    assert protocol.CMD_LQR_CONFIG == protocol.LQR_CONFIG == protocol.ROBOT_LQR_CONFIG == 0x30
    assert protocol.CMD_LQR_DIAG == protocol.LQR_DIAG == protocol.ROBOT_LQR_DIAG == 0x31
    assert protocol.RESP_LQR_DIAG == protocol.ROBOT_RESP_LQR_DIAG == 0xB1
    assert protocol.LQR_CONFIG_PAYLOAD_SIZE == 18
    assert protocol.LQR_DIAG_PAYLOAD_SIZE == 128

    # Modes 0..4 and flag bitmasks
    assert protocol.LQR_MODE_OFF == 0
    assert protocol.LQR_MODE_NOENC == 1
    assert protocol.LQR_MODE_PC_PRECOMP == 2
    assert protocol.LQR_MODE_LQR_ENC == 3
    assert protocol.LQR_MODE_LQR_ENC_VIB == 4
    assert protocol.LQR_FLAGS_ALL == protocol.LQR_FLAGS_DEFAULT == 0xFF

    # Round-trip 0x30 LQR_CONFIG (18B: <BBf6H) for all 5 modes
    kp_milli = (1000, 1200, 950, 1100, 800, 1500)
    for mode_v in (0, 1, 2, 3, 4):
        flags_v = 0x00 if mode_v == 0 else (0x1F if mode_v == 3 else 0xFF)
        fr_cfg = protocol.pack_lqr_config(
            mode=mode_v,
            flags=flags_v,
            gain_scale=1.25,
            axis_kp_milli=kp_milli,
            seq=11 + mode_v,
        )
        assert len(fr_cfg) == 8 + 18
        dec = protocol.Decoder()
        pkts_cfg = dec.feed(fr_cfg)
        assert len(pkts_cfg) == 1 and dec.bad == 0 and dec.crc_errors == 0 and dec.bad_length == 0
        k_c, s_c, pl_c = pkts_cfg[0]
        assert (k_c, s_c, len(pl_c)) == (0x30, 11 + mode_v, 18)

        parsed_pl = protocol.unpack_lqr_config(pl_c)
        parsed_fr = protocol.parse_lqr_config(fr_cfg)
        assert parsed_pl == parsed_fr
        assert parsed_pl["mode"] == parsed_pl["lqr_mode"] == mode_v
        assert parsed_pl["flags"] == parsed_pl["comp_flags"] == flags_v
        assert abs(parsed_pl["gain_scale"] - 1.25) < 1e-6
        assert parsed_pl["axis_kp_milli"] == kp_milli
        assert parsed_pl["enable_enc_fb"] is bool(flags_v & protocol.LQR_FLAG_ENC_FB)
        assert parsed_pl["enable_zvd"] is bool(flags_v & protocol.LQR_FLAG_ZVD)

    # Validation checks on 0x30
    with pytest.raises(ValueError):
        protocol.lqr_config_payload(mode=5)
    with pytest.raises(ValueError):
        protocol.lqr_config_payload(mode=1, gain_scale=0.01)
    with pytest.raises(ValueError):
        protocol.lqr_config_payload(mode=1, gain_scale=5.0)
    with pytest.raises(ValueError):
        protocol.lqr_config_payload(mode=1, axis_kp_milli=(1000, 1000))
    with pytest.raises(ValueError):
        protocol.lqr_config_payload(mode=1, axis_kp_milli=(5000, 1000, 1000, 1000, 1000, 1000))

    # Full-frame CRC mismatch rejection in parse_lqr_config
    bad_cfg = bytearray(protocol.pack_lqr_config(mode=3, seq=1))
    bad_cfg[-1] ^= 0xFF
    with pytest.raises(ValueError):
        protocol.parse_lqr_config(bytes(bad_cfg))

    # Round-trip 0x31 LQR_DIAG query (0B)
    fr_q = protocol.pack_lqr_diag(seq=12)
    assert protocol.Decoder().feed(fr_q) == [(0x31, 12, b"")]

    # Round-trip 0xB1 RESP_LQR_DIAG (128B: <BBHI6f6f6f6f6f)
    tau_nm = (1.5, -2.5, 3.25, -0.75, 0.5, -0.125)
    d_hat_nm = (0.1, -0.2, 0.3, -0.05, 0.02, -0.01)
    enc_err_deg = (0.01, -0.02, 0.015, -0.005, 0.003, -0.001)
    w_trim_deg_s = (0.5, -0.4, 0.3, -0.2, 0.1, -0.05)
    vib_rms_deg = (0.002, 0.003, 0.004, 0.001, 0.001, 0.0005)
    fr_r = protocol.pack_resp_lqr_diag(
        seq=12,
        mode=protocol.LQR_MODE_LQR_ENC_VIB,
        flags=0xFF,
        wcet_us=43,
        tick_count=98765,
        tau_nm=tau_nm,
        d_hat_nm=d_hat_nm,
        enc_err_deg=enc_err_deg,
        w_trim_deg_s=w_trim_deg_s,
        vib_rms_deg=vib_rms_deg,
    )
    assert len(fr_r) == 8 + 128
    dec_r = protocol.Decoder()
    pkts_r = dec_r.feed(fr_r)
    assert len(pkts_r) == 1 and dec_r.bad == 0 and dec_r.crc_errors == 0 and dec_r.bad_length == 0
    k_r, s_r, pl_r = pkts_r[0]
    assert (k_r, s_r, len(pl_r)) == (0xB1, 12, 128)
    parsed_r = protocol.unpack_lqr_diag(pl_r)
    assert parsed_r == protocol.parse_lqr_diag(fr_r)
    assert parsed_r["mode"] == parsed_r["lqr_mode"] == protocol.LQR_MODE_LQR_ENC_VIB
    assert parsed_r["flags"] == parsed_r["comp_flags"] == 0xFF
    assert parsed_r["wcet_us"] == 43
    assert parsed_r["tick_count"] == 98765
    for field_name, exp_vec in (
        ("tau_nm", tau_nm),
        ("d_hat_nm", d_hat_nm),
        ("enc_err_deg", enc_err_deg),
        ("w_trim_deg_s", w_trim_deg_s),
        ("vib_rms_deg", vib_rms_deg),
    ):
        assert all(abs(a - b) < 1e-5 for a, b in zip(parsed_r[field_name], exp_vec)), field_name

    # Decoder must reject invalid payload lengths on 0x30, 0x31, 0xB1
    dec_bad = protocol.Decoder()
    assert dec_bad.feed(protocol.frame(0x30, 1, b"\x00" * 5)) == []
    assert dec_bad.feed(protocol.frame(0x31, 2, b"\x00\x01")) == []
    assert dec_bad.feed(protocol.frame(0xB1, 3, b"\x00" * 64)) == []
    assert dec_bad.bad_length == 3


def test_lqr_protocol_c_firmware_parity():
    src = _read_text(MAIN_C_PATH)
    c_defs = _parse_c_cmd_defs(src)
    vals = set(c_defs.values())
    assert 0x30 in vals, "Command ID 0x30 (LQR_CONFIG) not defined in main.c — awaiting @FwDev"
    assert 0x31 in vals, "Command ID 0x31 (LQR_DIAG) not defined in main.c — awaiting @FwDev"
    assert 0xB1 in vals, "Response ID 0xB1 (RESP_LQR_DIAG) not defined in main.c — awaiting @FwDev"

    assert re.search(r"case\s+(?:ROBOT_|CMD_)?LQR_CONFIG\s*:", src), "Missing switch case for LQR_CONFIG (0x30) in main.c"
    assert re.search(r"case\s+(?:ROBOT_|CMD_)?LQR_DIAG\s*:", src), "Missing switch case for LQR_DIAG (0x31) in main.c"
    assert re.search(r"ROBOT_RESP_LQR_DIAG|RESP_LQR_DIAG", src), "Missing RESP_LQR_DIAG in main.c"
    assert "18u" in src and "128u" in src, "Expected LQR payload sizes 18u and 128u in main.c"


def test_vib_protocol_0x32_0x33_0xB3_codec_and_decoder():
    assert protocol.CMD_VIB_CONFIG == protocol.VIB_CONFIG == protocol.ROBOT_VIB_CONFIG == 0x32
    assert protocol.CMD_VIB_DIAG == protocol.VIB_DIAG == protocol.ROBOT_VIB_DIAG == 0x33
    assert protocol.RESP_VIB_DIAG == protocol.ROBOT_RESP_VIB_DIAG == 0xB3
    assert protocol.VIB_CONFIG_PAYLOAD_SIZE == 20
    assert protocol.VIB_DIAG_PAYLOAD_SIZE == 56

    # Modes 0..5
    assert (
        protocol.VIB_MODE_OFF,
        protocol.VIB_MODE_ZV,
        protocol.VIB_MODE_ZVD,
        protocol.VIB_MODE_EI,
        protocol.VIB_MODE_2MODE,
        protocol.VIB_MODE_NOTCH,
    ) == (0, 1, 2, 3, 4, 5)

    # Round-trip 0x32 VIB_CONFIG (20B: <BBH4f) for all 6 modes
    for mode_v in range(6):
        fr_cfg = protocol.pack_vib_config(
            shaper_mode=mode_v,
            flags=protocol.VIB_FLAGS_DEFAULT,
            reserved=0,
            fn1_hz=7.116,
            zeta1=0.035,
            fn2_hz=9.764,
            zeta2=0.048,
            seq=21 + mode_v,
        )
        assert len(fr_cfg) == 8 + 20
        dec = protocol.Decoder()
        pkts_cfg = dec.feed(fr_cfg)
        assert len(pkts_cfg) == 1 and dec.bad == 0 and dec.crc_errors == 0 and dec.bad_length == 0
        k_c, s_c, pl_c = pkts_cfg[0]
        assert (k_c, s_c, len(pl_c)) == (0x32, 21 + mode_v, 20)
        parsed_pl = protocol.unpack_vib_config(pl_c)
        parsed_fr = protocol.parse_vib_config(fr_cfg)
        assert parsed_pl == parsed_fr
        assert parsed_pl["shaper_mode"] == parsed_pl["mode"] == mode_v
        assert parsed_pl["flags"] == protocol.VIB_FLAGS_DEFAULT
        assert abs(parsed_pl["fn1_hz"] - 7.116) < 1e-4
        assert abs(parsed_pl["zeta1"] - 0.035) < 1e-5
        assert abs(parsed_pl["fn2_hz"] - 9.764) < 1e-4
        assert abs(parsed_pl["zeta2"] - 0.048) < 1e-5

    # Validation checks on 0x32 (including v503 notch_q packing into reserved field)
    pl_nq = protocol.vib_config_payload(shaper_mode=3, flags=7, notch_q=4.5)
    parsed_nq = protocol.unpack_vib_config(pl_nq)
    assert parsed_nq["reserved"] == 450, f"Expected notch_q=4.5 -> reserved=450, got {parsed_nq}"
    with pytest.raises(ValueError):
        protocol.vib_config_payload(shaper_mode=6)
    with pytest.raises(ValueError):
        protocol.vib_config_payload(shaper_mode=2, fn1_hz=0.5)
    with pytest.raises(ValueError):
        protocol.vib_config_payload(shaper_mode=2, zeta1=0.95)

    # Round-trip 0x33 VIB_DIAG query (0B)
    fr_q = protocol.pack_vib_diag(seq=22)
    assert protocol.Decoder().feed(fr_q) == [(0x33, 22, b"")]

    # Round-trip 0xB3 RESP_VIB_DIAG (56B: <BBHI6f6f)
    v_rms = (0.011, 0.022, 0.033, 0.004, 0.005, 0.006)
    p_hz = (7.12, 9.76, 16.6, 22.0, 28.5, 45.0)
    fr_r = protocol.pack_resp_vib_diag(
        seq=22,
        shaper_mode=protocol.VIB_MODE_ZVD,
        flags=protocol.VIB_FLAGS_DEFAULT,
        reserved=920,
        sample_count=12345,
        vib_rms_deg=v_rms,
        peak_freq_hz=p_hz,
    )
    assert len(fr_r) == 8 + 56
    dec_r = protocol.Decoder()
    pkts_r = dec_r.feed(fr_r)
    assert len(pkts_r) == 1 and dec_r.bad == 0 and dec_r.crc_errors == 0 and dec_r.bad_length == 0
    k_r, s_r, pl_r = pkts_r[0]
    assert (k_r, s_r, len(pl_r)) == (0xB3, 22, 56)
    parsed_r = protocol.unpack_vib_diag(pl_r)
    assert parsed_r == protocol.parse_vib_diag(fr_r)
    assert parsed_r["shaper_mode"] == parsed_r["mode"] == protocol.VIB_MODE_ZVD
    assert parsed_r["flags"] == protocol.VIB_FLAGS_DEFAULT
    assert parsed_r["res_guard_scale_permille"] == 920
    assert parsed_r["sample_count"] == 12345
    assert all(abs(a - b) < 1e-5 for a, b in zip(parsed_r["vib_rms_deg"], v_rms))
    assert all(abs(a - b) < 1e-4 for a, b in zip(parsed_r["peak_freq_hz"], p_hz))

    # Decoder must reject invalid payload lengths on 0x32, 0x33, 0xB3
    dec_bad = protocol.Decoder()
    assert dec_bad.feed(protocol.frame(0x32, 1, b"\x00" * 10)) == []
    assert dec_bad.feed(protocol.frame(0x33, 2, b"\x00\x01")) == []
    assert dec_bad.feed(protocol.frame(0xB3, 3, b"\x00" * 12)) == []
    assert dec_bad.bad_length == 3


def test_vib_protocol_c_firmware_parity():
    src = _read_text(MAIN_C_PATH)
    c_defs = _parse_c_cmd_defs(src)
    vals = set(c_defs.values())
    assert 0x32 in vals, "Command ID 0x32 (VIB_CONFIG) not defined in main.c — awaiting @FwDev"
    assert 0x33 in vals, "Command ID 0x33 (VIB_DIAG) not defined in main.c — awaiting @FwDev"
    assert 0xB3 in vals, "Response ID 0xB3 (RESP_VIB_DIAG) not defined in main.c — awaiting @FwDev"

    assert re.search(
        r"case\s+(?:ROBOT_|CMD_)?(?:VIB|ANTIVIB)_CONFIG\s*:", src
    ), "Missing switch case for VIB_CONFIG (0x32) in main.c"
    assert re.search(
        r"case\s+(?:ROBOT_|CMD_)?(?:VIB|ANTIVIB)_DIAG\s*:", src
    ), "Missing switch case for VIB_DIAG (0x33) in main.c"
    assert re.search(r"ROBOT_RESP_VIB_DIAG|RESP_VIB_DIAG", src), "Missing RESP_VIB_DIAG in main.c"
    assert "20u" in src and "56u" in src, "Expected VIB payload sizes 20u and 56u in main.c"

    # Bit-exact CMD 0x32 Python <-> C v504 wire struct & notch_q scaling parity
    lqr_h = _read_text(PROJECT_DIR / "stm" / "ENCODER" / "Core" / "Inc" / "lqr_enc_vib.h")
    lqr_c = _read_text(PROJECT_DIR / "stm" / "ENCODER" / "Core" / "Src" / "lqr_enc_vib.c")
    assert "sizeof(vib_config_wire_t) == 20U" in lqr_h
    assert "sizeof(vib_diag_wire_t) == 56U" in lqr_h
    assert "LQR_VIB_NOTCH_Q_DEFAULT" in lqr_c and "(4.5f)" in lqr_c
    assert "LQR_VIB_NOTCH_Q_SCALE" in lqr_c and "(0.01f)" in lqr_c
    assert "LQR_VIB_NOTCH_Q_MIN" in lqr_c and "(0.5f)" in lqr_c
    assert "LQR_VIB_NOTCH_Q_MAX" in lqr_c and "(30.0f)" in lqr_c
    assert "LQR_SHAPER_XFADE_TICKS" in lqr_c and "(32U)" in lqr_c
    assert "lqr_enc_vib_get_wcet_stats" in lqr_h and "lqr_enc_vib_get_shaper_state" in lqr_h

    # Verify raw wire bytes <BBH4f> match C vib_config_wire_t layout bit-for-bit across presets
    for sm, fl, nq, f1, z1, f2, z2 in (
        (3, 0x07, 4.5, 12.252, 0.035, 14.539, 0.035),
        (4, 0x07, 6.25, 12.252, 0.035, 14.539, 0.035),
        (0, 0x00, 0.5, 12.252, 0.035, 14.539, 0.035),
        (5, 0x01, 30.0, 12.252, 0.035, 14.539, 0.035),
    ):
        pl = protocol.vib_config_payload(
            shaper_mode=sm, flags=fl, notch_q=nq, fn1_hz=f1, zeta1=z1, fn2_hz=f2, zeta2=z2
        )
        assert len(pl) == 20
        exp_res = int(round(nq * 100.0))
        exp_bytes = struct.pack("<BBH4f", sm, fl, exp_res, f1, z1, f2, z2)
        assert pl == exp_bytes, f"Wire mismatch on 0x32: {pl.hex()} != {exp_bytes.hex()}"
        unpacked = protocol.unpack_vib_config(pl)
        assert unpacked["reserved"] == exp_res
        assert abs(unpacked["notch_q"] - nq) < 1e-5
    # reserved=0 must decode to default notch_q=4.5 matching C else branch
    pl_def = protocol.vib_config_payload(shaper_mode=3, flags=7, reserved=0)
    assert pl_def[2:4] == b"\x00\x00"
    assert abs(protocol.unpack_vib_config(pl_def)["notch_q"] - 4.5) < 1e-6

    # Bit-exact v505 extended flags parity (0x32 & 0xB3) between lqr_enc_vib.h and protocol.py
    assert protocol.VIB_FLAG_COMPLIANCE == 0x10
    assert protocol.VIB_FLAG_LUGRE_FRIC == 0x20
    assert protocol.VIB_FLAG_EKF_VEL == 0x40
    assert protocol.VIB_FLAGS_V505_FULL == 0x77
    assert re.search(r"#define\s+VIB_FLAG_COMPLIANCE\s+\(0x10U\)", lqr_h)
    assert re.search(r"#define\s+VIB_FLAG_LUGRE_FRIC\s+\(0x20U\)", lqr_h)
    assert re.search(r"#define\s+VIB_FLAG_EKF_VEL\s+\(0x40U\)", lqr_h)
    assert re.search(r"#define\s+VIB_FLAGS_V505_FULL\s+\(0x77U\)", lqr_h)
    assert "lqr_enc_vib_get_v505_state" in lqr_h
    # v509 Parallel EKF parity lock (1:1 with _V509_GAIN_SSOT & lqr_encoder_ctrl.py)
    exp_ev_blend = _V509_GAIN_SSOT_MAP["LQR_V507_EKF_EV_BLEND"]
    got_ev_blend = _extract_c_float_macro(lqr_c, "LQR_V507_EKF_EV_BLEND")
    assert math.isclose(got_ev_blend, exp_ev_blend, rel_tol=0.0, abs_tol=1e-9), (
        f"v509 regression: LQR_V507_EKF_EV_BLEND={got_ev_blend} != {exp_ev_blend} in lqr_enc_vib.c"
    )
    assert "ekf_q_hat" in lqr_c and "ekf_dq_hat" in lqr_c

    # Round-trip CMD 0x32 & RESP 0xB3 with VIB_FLAGS_V505_FULL (0x77) and individual bits
    for fl_v5 in (0x07, 0x17, 0x27, 0x47, 0x77):
        fr_32 = protocol.pack_vib_config(
            shaper_mode=protocol.VIB_MODE_2MODE,
            flags=fl_v5,
            notch_q=4.5,
            fn1_hz=12.252,
            zeta1=0.035,
            fn2_hz=14.539,
            zeta2=0.035,
            seq=35,
        )
        pkts_32 = protocol.Decoder().feed(fr_32)
        assert len(pkts_32) == 1 and pkts_32[0][0] == 0x32 and len(pkts_32[0][2]) == 20
        u32 = protocol.unpack_vib_config(pkts_32[0][2])
        assert u32["flags"] == fl_v5
        assert u32["enable_compliance"] is bool(fl_v5 & 0x10)
        assert u32["enable_lugre_fric"] is bool(fl_v5 & 0x20)
        assert u32["enable_ekf_vel"] is bool(fl_v5 & 0x40)

        fr_b3 = protocol.pack_resp_vib_diag(
            seq=35,
            shaper_mode=protocol.VIB_MODE_2MODE,
            flags=fl_v5,
            reserved=1000,
            sample_count=505,
            vib_rms_deg=(0.005,) * 6,
            peak_freq_hz=(12.252, 14.539, 16.6, 25.79, 0.0, 0.0),
        )
        pkts_b3 = protocol.Decoder().feed(fr_b3)
        assert len(pkts_b3) == 1 and pkts_b3[0][0] == 0xB3 and len(pkts_b3[0][2]) == 56
        ub3 = protocol.unpack_vib_diag(pkts_b3[0][2])
        assert ub3["flags"] == fl_v5
        assert ub3["enable_compliance"] is bool(fl_v5 & 0x10)
        assert ub3["enable_lugre_fric"] is bool(fl_v5 & 0x20)
        assert ub3["enable_ekf_vel"] is bool(fl_v5 & 0x40)

    # Round 5 Cycle 2 M3 regression guards:
    # (a) Malformed header length with valid CRC must be rejected by _unwrap_frame_or_payload
    good_pl = protocol.vib_config_payload(shaper_mode=4, flags=0x77, notch_q=4.5)
    bad_hdr = bytearray(struct.pack("<2sBBH", b"\xAA\x55", 0x32, 1, 99) + good_pl)
    bad_crc = protocol.crc16(bytes(bad_hdr[2:]))
    bad_frame = bytes(bad_hdr) + struct.pack("<H", bad_crc)
    with pytest.raises(ValueError):
        protocol.parse_vib_config(bad_frame)

    # (b) Float32 boundary round-trip: zeta1=0.85, zeta2=0.85 must survive parse -> repack cleanly
    pl_z85 = protocol.vib_config_payload(shaper_mode=3, flags=0x07, zeta1=0.85, zeta2=0.85)
    u_z85 = protocol.parse_vib_config(pl_z85)
    pl_z85_rt = protocol.vib_config_payload(
        shaper_mode=u_z85["shaper_mode"],
        flags=u_z85["flags"],
        reserved=u_z85["reserved"],
        fn1_hz=u_z85["fn1_hz"],
        zeta1=u_z85["zeta1"],
        fn2_hz=u_z85["fn2_hz"],
        zeta2=u_z85["zeta2"],
    )
    assert pl_z85_rt == pl_z85

    # (c) parse_vib_config clamps notch_q to [0.5..30.0] matching C lqr_enc_vib.c
    pl_low_q = struct.pack("<BBH4f", 3, 0x07, 1, 12.252, 0.035, 14.539, 0.035)
    pl_hi_q = struct.pack("<BBH4f", 3, 0x07, 65535, 12.252, 0.035, 14.539, 0.035)
    assert abs(protocol.parse_vib_config(pl_low_q)["notch_q"] - 0.5) < 1e-6
    assert abs(protocol.parse_vib_config(pl_hi_q)["notch_q"] - 30.0) < 1e-6

    # (d) Inf / NaN in axis_kp_milli & wcet_us must raise ValueError (never OverflowError)
    with pytest.raises(ValueError):
        protocol.lqr_config_payload(mode=3, axis_kp_milli=(float("inf"), 1000, 1000, 1000, 1000, 1000))
    with pytest.raises(ValueError):
        protocol.lqr_config_payload(mode=3, axis_kp_milli=(float("nan"), 1000, 1000, 1000, 1000, 1000))
    with pytest.raises(ValueError):
        protocol.lqr_diag_payload(wcet_us=float("inf"))
    with pytest.raises(ValueError):
        protocol.lqr_diag_payload(wcet_us=float("nan"))


# ---------------------------------------------------------------------------
# 6. v508 Regression & C-Firmware Static Guards (F01/F02/F03/F10/F11/F12/F18)
# ---------------------------------------------------------------------------

def test_f18_protocol_v508_regression_guards():
    # (1) DIAGNOSTIC (0x0A / 10) must allow both 0-byte query and 120-byte response
    diag_lens = protocol._VALID_FRAME_LENS[protocol.DIAGNOSTIC]
    assert protocol.DIAGNOSTIC == 10
    assert 0 in diag_lens and 120 in diag_lens, f"Unexpected _VALID_FRAME_LENS[10]: {diag_lens}"

    dec = protocol.Decoder()
    fr_diag_query = protocol.frame(protocol.DIAGNOSTIC, 7, b"")
    assert dec.feed(fr_diag_query) == [(protocol.DIAGNOSTIC, 7, b"")]
    assert dec.bad == 0 and dec.bad_length == 0
    assert dec.feed(protocol.frame(protocol.DIAGNOSTIC, 8, b"\x00")) == []
    assert dec.bad_length == 1

    # (2) pack_frame_into & frame(out=...) must reject negative offsets
    with pytest.raises(ValueError):
        protocol.pack_frame_into(bytearray(32), -1, 1, 0, b"")
    with pytest.raises(ValueError):
        protocol.frame(1, 0, b"", out=bytearray(32), offset=-1)

    # (3) lqr_config_payload & vib_config_payload must reject unknown kwargs with TypeError
    with pytest.raises(TypeError):
        protocol.lqr_config_payload(unknown_typo=123)
    with pytest.raises(TypeError):
        protocol.vib_config_payload(unknown_typo=123)
    with pytest.raises(TypeError):
        protocol.pack_lqr_config(unknown_typo=123)
    with pytest.raises(TypeError):
        protocol.pack_vib_config(unknown_typo=123)

    # Known compatibility aliases must remain accepted
    assert len(protocol.lqr_config_payload(lqr_mode=3, comp_flags=0xFF)) == 18
    assert len(protocol.vib_config_payload(mode=3, notch_q=4.5)) == 20


def test_v508_firmware_source_static_guards():
    main_c = _read_text(MAIN_C_PATH)
    lqr_c = _read_text(PROJECT_DIR / "stm" / "ENCODER" / "Core" / "Src" / "lqr_enc_vib.c")

    # F01 / F31A-01 (v517 C28A): PVT fast-path supports LQR trim directly under can_step && !do_subslot_ramp;
    # STEP/MOVE fast-path retains strict !lqr_cl_active guard.
    assert re.search(
        r"if\s*\(\s*ROBOT_LIKELY\s*\(\s*can_step\s*&&\s*(?:!lqr_cl_active\s*&&\s*)?!do_subslot_ramp\s*&&\s*feed_q24\s*==\s*FEED_ONE_Q24\b",
        main_c,
    ), "F01/F31A-01 regression: missing PVT fast-path guard in dma_fill_half_pvt (main.c)"
    assert re.search(
        r"if\s*\(\s*ROBOT_LIKELY\s*\(\s*!dma_phase\s*&&\s*can_step_m\s*&&\s*!lqr_cl_active\b",
        main_c,
    ), "F01 regression: missing !lqr_cl_active guard in STEP/MOVE single-slot fast-path (main.c)"

    # F02: preserve dma_fault before clearing in stop_now() and TIM6_DAC_IRQHandler()
    m_stop = re.search(
        r"static\s+void\s+stop_now\s*\(\s*void\s*\)\s*\{(.*?)^\}",
        main_c,
        flags=re.DOTALL | re.MULTILINE,
    )
    assert m_stop is not None, "stop_now() not found in main.c"
    stop_body = m_stop.group(1)
    idx_save = stop_body.find("const uint8_t was_dma_fault = dma_fault;")
    idx_quiesce = stop_body.find("dma_quiesce();")
    idx_clear = stop_body.find("dma_fault=0;")
    idx_cut = stop_body.find("was_dma_fault ||")
    assert idx_save != -1, "F02 regression: missing `was_dma_fault = dma_fault` in stop_now()"
    assert idx_quiesce != -1 and idx_save < idx_quiesce, "F02 regression: was_dma_fault must precede dma_quiesce()"
    assert idx_clear != -1 and idx_save < idx_clear, "F02 regression: was_dma_fault must precede dma_fault=0"
    assert idx_cut != -1 and idx_cut > idx_save, "F02 regression: estop_cut must use was_dma_fault"

    m_tim6 = re.search(
        r"void\s+TIM6_DAC_IRQHandler\s*\(\s*void\s*\)\s*\{(.*?)^\}",
        main_c,
        flags=re.DOTALL | re.MULTILINE,
    )
    assert m_tim6 is not None, "TIM6_DAC_IRQHandler() not found in main.c"
    tim6_body = m_tim6.group(1)
    idx_had = tim6_body.find("const uint8_t had_dma_fault = dma_fault;")
    idx_call_stop = tim6_body.find("stop_now();")
    idx_post_chk = tim6_body.find("had_dma_fault || dma_fault")
    assert idx_had != -1, "F02 regression: missing `had_dma_fault = dma_fault` in TIM6_DAC_IRQHandler()"
    assert idx_call_stop != -1 and idx_had < idx_call_stop, "F02 regression: had_dma_fault must precede stop_now()"
    assert idx_post_chk != -1 and idx_post_chk > idx_call_stop, (
        "F02 regression: TIM6_DAC_IRQHandler must re-check had_dma_fault after stop_now()"
    )

    # F03: volatile E-STOP debounce state & IRQ-disabled double-check inside ROBOT_BRAKE
    for var_name in (
        "estop_tripped",
        "estop_latched",
        "estop_boot_settle_ticks",
        "estop_high_cnt",
        "estop_low_cnt",
    ):
        assert re.search(rf"static\s+volatile\s+uint8_t\s+{var_name}\b", main_c), (
            f"F03 regression: `{var_name}` must be declared volatile in main.c"
        )
    m_brk = re.search(
        r"case\s+ROBOT_BRAKE\s*:\s*\{(.*?)^\s*break;\s*\r?\n\s*\}",
        main_c,
        flags=re.DOTALL | re.MULTILINE,
    )
    assert m_brk is not None, "case ROBOT_BRAKE not found in main.c"
    brk_body = m_brk.group(1)
    idx_di = brk_body.find("__disable_irq();")
    assert idx_di != -1, "F03 regression: missing __disable_irq() in case ROBOT_BRAKE"
    brk_after_di = brk_body[idx_di:]
    # F01 PL d: PC0/E-STOP is NEVER bypassed by bypass_alarm inside ROBOT_BRAKE
    assert "bypass_alarm" not in brk_body, (
        "F01 PL d regression: bypass_alarm must never mask PC0 E-STOP in ROBOT_BRAKE"
    )
    m_dchk = re.search(
        r"if\s*\(\s*ROBOT_UNLIKELY\s*\(\s*!bench_active\s*&&\s*is_estop_tripped\s*\(\s*\)\s*\)\s*\)",
        brk_after_di,
    )
    idx_rel = brk_after_di.find("brake_released = req;")
    assert m_dchk is not None, "F03/F01 regression: missing E-STOP double-check inside __disable_irq() in ROBOT_BRAKE"
    assert idx_rel != -1 and m_dchk.start() < idx_rel, (
        "F03 regression: E-STOP double-check must occur before brake_released = req"
    )

    # F10: bumpless multi-turn wrap shift updates ekf_q_hat[ax] += q_shift
    assert re.search(r"g_ctx\.lqr_st\.q_hat\[ax\]\s*\+=\s*q_shift;", lqr_c), (
        "F10 regression: missing q_hat[ax] += q_shift in lqr_enc_vib.c"
    )
    assert re.search(r"g_ctx\.ekf_q_hat\[ax\]\s*\+=\s*q_shift;", lqr_c), (
        "F10 regression: missing ekf_q_hat[ax] += q_shift in lqr_enc_vib.c"
    )

    # F11: unused uart_tx_dma_buf removed & BENCH_LOOPBACK_SELF_TEST disabled (0)
    assert "uart_tx_dma_buf" not in main_c, "F11 regression: dead uart_tx_dma_buf still present in main.c"
    assert re.search(r"#\s*define\s+BENCH_LOOPBACK_SELF_TEST\s+0\b", main_c), (
        "F11 regression: BENCH_LOOPBACK_SELF_TEST must default to 0 in main.c"
    )

    # F12/v509: symmetric LuGre LPF alpha (1:1 with _V509_GAIN_SSOT) & v508_tau_fric_dob_state in lqr_enc_vib.c
    exp_lugre_alpha = _V509_GAIN_SSOT_MAP["LQR_V505_LUGRE_LPF_ALPHA"]
    got_lugre_alpha = _extract_c_float_macro(lqr_c, "LQR_V505_LUGRE_LPF_ALPHA")
    assert math.isclose(got_lugre_alpha, exp_lugre_alpha, rel_tol=0.0, abs_tol=1e-9), (
        f"v509 regression: LQR_V505_LUGRE_LPF_ALPHA={got_lugre_alpha} != {exp_lugre_alpha} in lqr_enc_vib.c"
    )
    assert re.search(r"float\b[^;]*\bv508_tau_fric_dob_state\s*\[\s*LQR_ENC_VIB_AXES\s*\]\s*;", lqr_c), (
        "F12 regression: missing v508_tau_fric_dob_state[LQR_ENC_VIB_AXES] in lqr_enc_vib.c"
    )
    assert "g_ctx.v508_tau_fric_dob_state[i]" in lqr_c, (
        "F12 regression: v508_tau_fric_dob_state not active in DOB filter path in lqr_enc_vib.c"
    )


def test_v509_ssot_constants_c_python_parity():
    """Verify 1:1 v509 SSOT constants across C firmware & Python, plus protocol.py LOC & cold import < 5 ms."""
    lqr_c_path = PROJECT_DIR / "stm" / "ENCODER" / "Core" / "Src" / "lqr_enc_vib.c"
    deep_h_path = PROJECT_DIR / "stm" / "ENCODER" / "Core" / "Inc" / "stm32_deep_lqr_thuphap_6dof.h"
    lqr_py_path = PYTHON_DIR / "modules" / "lqr_encoder_ctrl.py"
    proto_py_path = PYTHON_DIR / "modules" / "protocol.py"

    lqr_c = _read_text(lqr_c_path)
    deep_h = _read_text(deep_h_path)
    main_c = _read_text(MAIN_C_PATH)
    lqr_py_src = _read_text(lqr_py_path)
    proto_py_lines = _read_text(proto_py_path).splitlines()

    def _extract_c_uint(src: str, macro: str) -> int:
        m = re.search(rf"#\s*define\s+{re.escape(macro)}\s+\(?\s*(\d+)[uUlL]*\s*\)?", src)
        assert m is not None, f"Missing C #define {macro}"
        return int(m.group(1))

    def _extract_py_float(src: str, name: str) -> float:
        m = re.search(rf"^\s*{re.escape(name)}\s*=\s*([+-]?\d+(?:\.\d+)?)\b", src, flags=re.MULTILINE)
        assert m is not None, f"Missing Python constant {name} in lqr_encoder_ctrl.py"
        return float(m.group(1))

    # 1. Six v509 C <-> Python parity constants (SSOT: _V509_GAIN_SSOT)
    from modules import lqr_encoder_ctrl as lqr_py_mod

    for const_name, expected_val in _V509_GAIN_SSOT:
        c_val = _extract_c_float_macro(lqr_c, const_name)
        py_src_val = _extract_py_float(lqr_py_src, const_name)
        py_mod_val = float(getattr(lqr_py_mod, const_name))
        assert math.isclose(c_val, expected_val, rel_tol=0.0, abs_tol=1e-9), (
            f"C {const_name}={c_val} != expected {expected_val}"
        )
        assert math.isclose(py_src_val, expected_val, rel_tol=0.0, abs_tol=1e-9), (
            f"Python src {const_name}={py_src_val} != expected {expected_val}"
        )
        assert math.isclose(py_mod_val, c_val, rel_tol=0.0, abs_tol=1e-9), (
            f"C/Python mismatch for {const_name}: C={c_val} vs Python={py_mod_val}"
        )

    assert tuple(float(x) for x in lqr_py_mod.LQR_V505_LUGRE_LPF_ALPHA_AX) == (
        _V509_GAIN_SSOT_MAP["LQR_V505_LUGRE_LPF_ALPHA"],
    ) * 6

    # 2. Brake timing constants: LQR_BRAKE_CAT1_ENA_HOLD_MS == 70, LQR_BRAKE_PRELOAD_MS == 35
    assert _extract_c_uint(deep_h, "LQR_BRAKE_CAT1_ENA_HOLD_MS") == 70
    assert _extract_c_uint(main_c, "LQR_BRAKE_CAT1_ENA_HOLD_MS") == 70
    assert _extract_c_uint(deep_h, "LQR_BRAKE_PRELOAD_MS") == 35
    assert _extract_c_uint(main_c, "LQR_BRAKE_PRELOAD_MS") == 35
    assert int(getattr(lqr_py_mod, "LQR_BRAKE_PRELOAD_MS")) == 35
    assert _extract_c_uint(main_c, "BRAKE_RELEASE_DWELL_MS") == 50

    # 3. protocol.py LOC <= 1,550 and cold importtime < 5.0 ms (lazy numpy)
    assert len(proto_py_lines) <= 1550, (
        f"protocol.py LOC budget exceeded: {len(proto_py_lines)} > 1550"
    )
    code = (
        "import sys, time; "
        f"sys.path.insert(0, {str(PYTHON_DIR)!r}); "
        "t0 = time.perf_counter(); "
        "import modules.protocol as p; "
        "dt_ms = (time.perf_counter() - t0) * 1000.0; "
        "has_np = 'numpy' in sys.modules; "
        "crc_ok = (p.crc16(b'123456789') == 0x29B1); "
        "print(f'{dt_ms:.3f},{int(has_np)},{int(crc_ok)}')"
    )
    timings = []
    for _ in range(5):
        proc = subprocess.run(
            [sys.executable, "-B", "-c", code],
            capture_output=True,
            text=True,
            check=True,
            timeout=15,
        )
        parts = proc.stdout.strip().split(",")
        assert len(parts) == 3, f"Unexpected subprocess output: {proc.stdout!r}"
        dt_ms, has_np, crc_ok = float(parts[0]), int(parts[1]), int(parts[2])
        assert has_np == 0, "modules.protocol eagerly imported numpy at top-level!"
        assert crc_ok == 1
        timings.append(dt_ms)
    best_ms = min(timings)
    assert best_ms < 5.0, (
        f"protocol.py cold importtime exceeded 5.0 ms budget: best={best_ms:.2f} ms (runs={timings})"
    )


# ---------------------------------------------------------------------------
# 7. B1-I05 Overlap Regression Tests (M01 & Q04)
# ---------------------------------------------------------------------------

def test_m01_vib_flags_bitmask_and_shaper_tail_flush_guards():
    """M01 Regression:
    1) Verify exact VIB_FLAG_* bitmask parity across lqr_enc_vib.h, lqr_enc_vib.c,
       protocol.py, vibration_shaper.py, lqr_encoder_ctrl.py, and hmi_lqr_vib_panels.py
       (specifically VIB_FLAG_NOTCH=0x01, VIB_FLAG_SHAPER=0x02, VIB_FLAG_RES_GUARD=0x04).
    2) Verify C shaper tail flush path (lqr_enc_vib_shaper_tail_active in lqr_enc_vib.c
       and shaper_tail_ticks_rem countdown/clear/gating in main.c).
    3) Verify single-bit wire round-trip isolation on CMD 0x32 and RESP 0xB3.
    """
    from modules import hmi_lqr_vib_panels as hmi, lqr_encoder_ctrl as lec, vibration_shaper as vs

    lqr_h = _read_text(PROJECT_DIR / "stm" / "ENCODER" / "Core" / "Inc" / "lqr_enc_vib.h")
    lqr_c = _read_text(PROJECT_DIR / "stm" / "ENCODER" / "Core" / "Src" / "lqr_enc_vib.c")
    main_c = _read_text(MAIN_C_PATH)

    # 1. Exact bitmask SSOT across C header & all Python modules (0x01 Notch != 0x02 Shaper != 0x04 ResGuard/Campbell)
    expected_vib_flags = (
        ("VIB_FLAG_NOTCH", 0x01),
        ("VIB_FLAG_SHAPER", 0x02),
        ("VIB_FLAG_RES_GUARD", 0x04),
        ("VIB_FLAG_ADAPTIVE", 0x08),
        ("VIB_FLAG_COMPLIANCE", 0x10),
        ("VIB_FLAG_LUGRE_FRIC", 0x20),
        ("VIB_FLAG_EKF_VEL", 0x40),
        ("VIB_FLAGS_DEFAULT", 0x07),
        ("VIB_FLAGS_V505_FULL", 0x77),
    )
    for name, val in expected_vib_flags:
        m = re.search(rf"#\s*define\s+{re.escape(name)}\s+\(\s*(0x[0-9A-Fa-f]+)[uUlL]*\s*\)", lqr_h)
        assert m is not None, f"M01 FAIL: Missing #define {name} in lqr_enc_vib.h"
        c_val = int(m.group(1), 16)
        assert c_val == val, f"M01 FAIL: lqr_enc_vib.h {name}=0x{c_val:02X} != 0x{val:02X}"
        assert int(getattr(protocol, name)) == val, f"M01 FAIL: protocol.{name} != 0x{val:02X}"
        assert int(getattr(vs, name)) == val, f"M01 FAIL: vibration_shaper.{name} != 0x{val:02X}"
        assert int(getattr(lec, name)) == val, f"M01 FAIL: lqr_encoder_ctrl.{name} != 0x{val:02X}"
        if hasattr(hmi, name):
            assert int(getattr(hmi, name)) == val, f"M01 FAIL: hmi_lqr_vib_panels.{name} != 0x{val:02X}"

    # Verify lqr_enc_vib.c gates each subsystem with its exact non-swapped bitmask
    assert re.search(r"\(\s*g_ctx\.vib_flags\s*&\s*VIB_FLAG_SHAPER\s*\)\s*!=\s*0U", lqr_c), (
        "M01 FAIL: Q31 shaper gate missing VIB_FLAG_SHAPER (0x02) in lqr_enc_vib.c"
    )
    assert re.search(r"\(\s*g_ctx\.vib_flags\s*&\s*VIB_FLAG_NOTCH\s*\)\s*!=\s*0U", lqr_c), (
        "M01 FAIL: Biquad notch gate missing VIB_FLAG_NOTCH (0x01) in lqr_enc_vib.c"
    )
    assert re.search(r"\(\s*g_ctx\.vib_flags\s*&\s*VIB_FLAG_RES_GUARD\s*\)\s*!=\s*0U", lqr_c), (
        "M01 FAIL: Campbell speed guard gate missing VIB_FLAG_RES_GUARD (0x04) in lqr_enc_vib.c"
    )

    # 2. Shaper Q31 exact unity sum & tail flush guards (lqr_enc_vib.c + main.c)
    assert re.search(r"#\s*define\s+LQR_SHAPER_Q31_ONE\s+\(\s*2147483648LL\s*\)", lqr_c), (
        "M01 FAIL: Missing LQR_SHAPER_Q31_ONE (1LL << 31) in lqr_enc_vib.c"
    )
    assert "dst->weight_q31[max_idx] += (LQR_SHAPER_Q31_ONE - q31_sum);" in lqr_c, (
        "M01 FAIL: Missing exact Q31 unity-sum remainder correction in lqr_enc_vib.c"
    )
    assert "g_ctx.shaper_tail_active = shaper_or_xfade && (max_abs_rf >= 0.5f);" in lqr_c, (
        "M01 FAIL: Missing 0.5-step shaper_tail_active predicate in lqr_enc_vib.c"
    )
    assert "bool lqr_enc_vib_shaper_tail_active(void)" in lqr_h and "bool lqr_enc_vib_shaper_tail_active(void)" in lqr_c
    assert "float lqr_enc_vib_get_max_abs_ref_frac(void)" in lqr_h

    # Verify main.c shaper_tail_ticks_rem arm / countdown / pause-reset clear / DMA completion gate
    assert re.search(r"#\s*define\s+LQR_SHAPER_TAIL_MAX_MS\s+160u\b", main_c), (
        "M01 FAIL: Missing LQR_SHAPER_TAIL_MAX_MS 160u in main.c"
    )
    assert re.search(r"static\s+volatile\s+uint16_t\s+shaper_tail_ticks_rem\b", main_c), (
        "M01 FAIL: Missing volatile shaper_tail_ticks_rem in main.c"
    )
    assert "shaper_tail_ticks_rem = LQR_SHAPER_TAIL_MAX_MS;" in main_c
    assert "shaper_tail_ticks_rem--;" in main_c
    assert re.search(r"shaper_tail_ticks_rem\s*==\s*0u\s*\|\|\s*pause_requested", main_c), (
        "M01 FAIL: DMA idle completion must wait for shaper_tail_ticks_rem == 0u (unless paused)"
    )

    # 3. Single-bit wire round-trip isolation on CMD 0x32 & RESP 0xB3 (0x01 vs 0x02 vs 0x04)
    for bit, key in (
        (0x01, "enable_notch"),
        (0x02, "enable_shaper"),
        (0x04, "enable_res_guard"),
    ):
        fr_32 = protocol.pack_vib_config(shaper_mode=protocol.VIB_MODE_EI, flags=bit, seq=bit)
        pkts_32 = protocol.Decoder().feed(fr_32)
        assert len(pkts_32) == 1 and pkts_32[0][0] == 0x32
        u32 = protocol.parse_vib_config(pkts_32[0][2])
        assert u32["flags"] == bit
        assert u32[key] is True
        for other_bit, other_key in ((0x01, "enable_notch"), (0x02, "enable_shaper"), (0x04, "enable_res_guard")):
            if other_bit != bit:
                assert u32[other_key] is False

        fr_b3 = protocol.pack_resp_vib_diag(seq=bit, shaper_mode=protocol.VIB_MODE_EI, flags=bit, reserved=950, sample_count=10)
        pkts_b3 = protocol.Decoder().feed(fr_b3)
        assert len(pkts_b3) == 1 and pkts_b3[0][0] == 0xB3
        ub3 = protocol.parse_vib_diag(pkts_b3[0][2])
        assert ub3["flags"] == bit and ub3[key] is True


def test_q04_protocol_multithread_getattr_stress_and_boundary_guards():
    """Q04 Regression:
    1) Multi-thread stress test (6 concurrent threads x 12 clean subprocesses) immediately after
       `import modules.protocol` calling Decoder, parse_status, pack_lqr_config, pack_vib_config
       must produce 0 AttributeError / race exceptions in PEP 562 __getattr__.
    2) Cold importtime guard < 5.0 ms with lazy numpy.
    3) decode_disconnect_pose_payload rejects mismatched hdr_len (e.g. 0x0099) even with valid CRC.
    4) pvt_q46_payload raises ValueError (NEVER struct.error) on malformed array lengths or out-of-range fields.
    """
    # 1. Clean-subprocess 6-thread x 12-round __getattr__ race stress test
    race_script = (
        "import sys, struct, threading\n"
        f"sys.path.insert(0, {str(PYTHON_DIR)!r})\n"
        "import modules.protocol as p\n"
        "status57 = struct.pack('<IBB6i6iHB', 1234, 3, 0, 1,-2,3,-4,5,-6, 10,-20,30,-40,50,-60, 0x8000, 10)\n"
        "n_threads = 6\n"
        "barrier = threading.Barrier(n_threads)\n"
        "errors = []\n"
        "def _worker(tid):\n"
        "    try:\n"
        "        barrier.wait(timeout=5.0)\n"
        "        dec = p.Decoder()\n"
        "        st = p.parse_status(status57)\n"
        "        f_lqr = p.pack_lqr_config(mode=4, flags=0xFF, gain_scale=1.0, seq=tid)\n"
        "        f_vib = p.pack_vib_config(shaper_mode=3, flags=0x07, seq=tid)\n"
        "        pkts = dec.feed(f_lqr + f_vib)\n"
        "        if len(pkts) != 2 or st['uptime_ms'] != 1234 or dec.bad != 0:\n"
        "            errors.append(f'T{tid}:bad_decode')\n"
        "    except Exception as exc:\n"
        "        errors.append(f'T{tid}:{type(exc).__name__}:{exc}')\n"
        "ts = [threading.Thread(target=_worker, args=(i,)) for i in range(n_threads)]\n"
        "for t in ts: t.start()\n"
        "for t in ts: t.join(timeout=10.0)\n"
        "assert not errors, errors\n"
        "print('RACE_OK')\n"
    )
    for round_idx in range(12):
        proc = subprocess.run(
            [sys.executable, "-B", "-c", race_script],
            capture_output=True,
            text=True,
            timeout=15,
        )
        assert proc.returncode == 0 and proc.stdout.strip() == "RACE_OK", (
            f"Q04 multithread __getattr__ race failed on round {round_idx + 1}: "
            f"rc={proc.returncode}, out={proc.stdout!r}, err={proc.stderr!r}"
        )

    # 2. Cold importtime < 5.0 ms guard (lazy numpy)
    imp_code = (
        "import sys, time; "
        f"sys.path.insert(0, {str(PYTHON_DIR)!r}); "
        "t0 = time.perf_counter(); "
        "import modules.protocol as p; "
        "dt_ms = (time.perf_counter() - t0) * 1000.0; "
        "print(f'{dt_ms:.3f},{int(\"numpy\" in sys.modules)},{int(p.crc16(b\"123456789\") == 0x29B1)}')"
    )
    cold_runs = []
    for _ in range(5):
        p_imp = subprocess.run(
            [sys.executable, "-B", "-c", imp_code],
            capture_output=True,
            text=True,
            check=True,
            timeout=15,
        )
        dt_ms, has_np, crc_ok = p_imp.stdout.strip().split(",")
        assert int(has_np) == 0, "Q04 FAIL: modules.protocol eagerly imported numpy"
        assert int(crc_ok) == 1
        cold_runs.append(float(dt_ms))
    assert min(cold_runs) < 5.0, f"Q04 FAIL: cold importtime {min(cold_runs):.2f} ms >= 5.0 ms (runs={cold_runs})"

    # 3. decode_disconnect_pose_payload rejects bad hdr_len (0x0099 / 0x0000 / 0x0030) even with valid CRC16
    good_dp_pl = protocol.disconnect_pose_payload(True, (10, -20, 30, -40, 50, -60), (1, -2, 3, -4, 5, -6))
    assert len(good_dp_pl) == protocol.DISCONNECT_POSE_PAYLOAD_SIZE == 49
    good_dp_fr = protocol.pack_disconnect_pose_reply(True, (10, -20, 30, -40, 50, -60), (1, -2, 3, -4, 5, -6), seq=9)
    parsed_dp = protocol.decode_disconnect_pose_payload(good_dp_fr)
    assert parsed_dp["valid"] is True and parsed_dp["steps"] == (10, -20, 30, -40, 50, -60)

    for bad_hdr_len in (0x0099, 0x0000, 0x0030):
        body = struct.pack("<BBH", protocol.DISCONNECT_POSE, 9, bad_hdr_len) + good_dp_pl
        bad_fr = protocol.SOF + body + struct.pack("<H", protocol.crc16(body))
        assert len(bad_fr) == 57
        with pytest.raises(ValueError):
            protocol.decode_disconnect_pose_payload(bad_fr)

    # 4. pvt_q46_payload boundary guards: MUST raise ValueError (never struct.error or OverflowError)
    z6 = (0,) * 6
    bad_q46_cases = (
        ("dt_below_min", (799, 1000, z6, z6, z6, z6, z6)),
        ("dt_above_max", (24001, 1000, z6, z6, z6, z6, z6)),
        ("dt_nan", (float("nan"), 1000, z6, z6, z6, z6, z6)),
        ("dp_len5", (1000, 1000, (0,) * 5, z6, z6, z6, z6)),
        ("dp_len7", (1000, 1000, (0,) * 7, z6, z6, z6, z6)),
        ("dp_i16_hi", (1000, 1000, (32768, 0, 0, 0, 0, 0), z6, z6, z6, z6)),
        ("dp_i16_lo", (1000, 1000, (-32769, 0, 0, 0, 0, 0), z6, z6, z6, z6)),
        ("v1_len5", (1000, 1000, z6, (0,) * 5, z6, z6, z6)),
        ("v1_i16_oob", (1000, 1000, z6, (40000, 0, 0, 0, 0, 0), z6, z6, z6)),
        ("vel_q46_len5", (1000, 1000, z6, z6, (0,) * 5, z6, z6)),
        ("vel_q46_i48_hi", (1000, 1000, z6, z6, (1 << 47, 0, 0, 0, 0, 0), z6, z6)),
        ("acc_q46_i48_lo", (1000, 1000, z6, z6, z6, (-(1 << 47) - 1, 0, 0, 0, 0, 0), z6)),
        ("jrk_len5", (1000, 1000, z6, z6, z6, z6, (0,) * 5)),
        ("jrk_i32_oob", (1000, 1000, z6, z6, z6, z6, (2147483648, 0, 0, 0, 0, 0))),
        ("arg9_vhi_oob", (1000, 1000, z6, z6, z6, (40000, 0, 0, 0, 0, 0), z6, z6, z6)),
        ("arg9_ahi_oob", (1000, 1000, z6, z6, z6, z6, z6, (-40000, 0, 0, 0, 0, 0), z6)),
        ("arg9_alo_len5", (1000, 1000, z6, z6, z6, z6, (0,) * 5, z6, z6)),
    )
    for label, call_args in bad_q46_cases:
        try:
            protocol.pvt_q46_payload(*call_args)
        except ValueError:
            pass
        except Exception as exc:
            pytest.fail(
                f"Q04 FAIL [{label}]: expected ValueError, got {type(exc).__name__}: {exc}"
            )
        else:
            pytest.fail(f"Q04 FAIL [{label}]: pvt_q46_payload did not raise ValueError")

    # 5. Q04 v511 API hygiene: _thread.allocate_lock(), pack_stream_seq removed, pack_stream_seq_lock kept,
    #    pack_pause(None) rejects 0-byte PAUSE with ValueError
    proto_src = _read_text(PYTHON_DIR / "modules" / "protocol.py")
    assert "from _thread import allocate_lock as _allocate_lock" in proto_src
    assert "_EXT_LOCK = _allocate_lock()" in proto_src
    assert not hasattr(protocol, "pack_stream_seq"), "Q04 FAIL: legacy pack_stream_seq must be removed"
    assert callable(getattr(protocol, "pack_stream_seq_lock", None)), "Q04 FAIL: pack_stream_seq_lock missing"
    fr_sl = protocol.pack_stream_seq_lock(start_seq=12, seq=3, enable=1)
    assert protocol.Decoder().feed(fr_sl) == [(protocol.STREAM_SEQ_LOCK, 3, b"\x0c")]
    with pytest.raises(ValueError):
        protocol.pack_pause(seq=0, decel_rates=None)
    with pytest.raises(ValueError):
        protocol.pack_pause()


def test_v511_q01_q02_q07_firmware_safety_and_tau_limit_guards():
    """v511 SSOT Regression Guards (Q01 / Q02 / Q07):
    - Q01: ROBOT_BRAKE(1) blocks release while brake_hold_ena_ticks > 0u, and TIM6_DAC_IRQHandler
      countdown guards with `brake_hold_ena_ticks > 0u && !on_enabled && !brake_released`.
    - Q02: bench_active declared `static volatile uint8_t` and reset to 0u on watchdog timeout (`wd_expired`).
    - Q07: C header `LQR_TAU_LIMIT_NM[6]` matches rated limits (J3=54.0 Nm, J4=30.0 Nm).
    """
    main_c = _read_text(MAIN_C_PATH)
    deep_h = _read_text(PROJECT_DIR / "stm" / "ENCODER" / "Core" / "Inc" / "stm32_deep_lqr_thuphap_6dof.h")

    # Q01: ROBOT_BRAKE blocks release while brake_hold_ena_ticks > 0u & TIM6 checks && !brake_released
    m_brk = re.search(
        r"case\s+ROBOT_BRAKE\s*:\s*\{(.*?)^\s*break;\s*\r?\n\s*\}",
        main_c,
        flags=re.DOTALL | re.MULTILINE,
    )
    assert m_brk is not None, "Q01 FAIL: case ROBOT_BRAKE not found in main.c"
    brk_body = m_brk.group(1)
    assert re.search(r"\(\s*brake_hold_ena_ticks\s*>\s*0u\s*\)", brk_body), (
        "Q01 FAIL: ROBOT_BRAKE(1) missing brake_hold_ena_ticks > 0u interlock in main.c"
    )
    tim6_guard_hits = re.findall(
        r"else\s+if\s*\(\s*brake_hold_ena_ticks\s*>\s*0u\s*&&\s*!on_enabled\s*&&\s*!brake_released\s*\)",
        main_c,
    )
    assert len(tim6_guard_hits) >= 2, (
        f"Q01 FAIL: Expected TIM6 brake_hold_ena_ticks countdown guard with `&& !brake_released` in both paths, found {len(tim6_guard_hits)}"
    )

    # Q02: volatile bench_active + reset to 0u on wd_expired
    assert re.search(r"static\s+volatile\s+uint8_t\s+bench_active\b", main_c), (
        "Q02 FAIL: bench_active must be declared `static volatile uint8_t` in main.c"
    )
    wd_bench_resets = re.findall(
        r"if\s*\(\s*ROBOT_UNLIKELY\s*\(\s*wd_expired\s*&&\s*bench_active\s*!=\s*0u\s*\)\s*\)\s*\{(?:[^{}]|\{[^{}]*\})*bench_active\s*=\s*0u;",
        main_c,
        flags=re.DOTALL,
    )
    assert len(wd_bench_resets) >= 2, (
        f"Q02 FAIL: Expected wd_expired bench_active=0u reset in both TIM6 branches, found {len(wd_bench_resets)}"
    )

    # Q07: C header LQR_TAU_LIMIT_NM[6] = {22.5, 128.0, 54.0, 30.0, 26.5, 0.85}
    m_tau = re.search(r"LQR_TAU_LIMIT_NM\s*\[\s*6\s*\]\s*=\s*\{([^}]+)\}\s*;", deep_h, flags=re.S)
    assert m_tau is not None, "Q07 FAIL: LQR_TAU_LIMIT_NM[6] not found in stm32_deep_lqr_thuphap_6dof.h"
    tau_vals = [float(x) for x in re.findall(r"[-+]?\d+(?:\.\d+)?", m_tau.group(1))]
    assert len(tau_vals) == 6, f"Q07 FAIL: Expected 6 LQR_TAU_LIMIT_NM entries, got {tau_vals}"
    expected_tau = (22.5, 128.0, 54.0, 30.0, 26.5, 0.85)
    for idx, (got_v, exp_v) in enumerate(zip(tau_vals, expected_tau)):
        assert math.isclose(got_v, exp_v, abs_tol=1e-6), (
            f"Q07 FAIL: LQR_TAU_LIMIT_NM[{idx}]={got_v} != {exp_v} (K3=54.0, K4=30.0)"
        )


def test_v513_safety_pld_h01_h05_f01_r01_and_q06_mode1u_guards():
    """v513 SSOT Regression Guards (H01 / H05 / F01 / R01 / Q06):
    - H01: Fault-safe 0-push naked handler dropping PB14=LOW (brake) + STEP1..6=LOW via BSRR.
    - H05: 5-tier PL d NVIC hierarchy EXTI0(0) > DMA1_S4(1) > SysTick(2) > TIM6(3) > USART1/DMA2(4).
    - F01: lqr_enc_vib_sync_origin_ex decouples enc_origin_steps from LQR_HOME_ABS_STEPS.
    - R01: PAUSE/IDLE DOB freeze via `dob_run_now = trim_enabled_global && g_ctx.prev_trim_enabled`.
    - Q06: LQR_V512_J1_3FLOP_ENABLE=1U, KD_MODE=1U, KD_SCALE=0.40, KD_VEL_K=25.0, BL_GAIN=0.61, BL_TANH_GAIN=800.0.
    """
    stm_core = PROJECT_DIR / "stm" / "ENCODER" / "Core"
    main_c = _read_text(MAIN_C_PATH)
    lqr_c = _read_text(stm_core / "Src" / "lqr_enc_vib.c")
    it_c = _read_text(stm_core / "Src" / "stm32h7xx_it.c")
    hal_conf_h = _read_text(stm_core / "Inc" / "stm32h7xx_hal_conf.h")

    # H01: Fault-Safe 0-push naked handler & all 5 exception vectors branching directly
    assert re.search(
        r"__attribute__\s*\(\(\s*used\s*,\s*naked\s*,\s*noreturn\s*\)\)\s*static\s+void\s+robot_fault_safe_halt_pld\s*\(\s*void\s*\)",
        it_c,
        flags=re.S,
    ), "H01 FAIL: missing naked noreturn robot_fault_safe_halt_pld in stm32h7xx_it.c"
    assert "0x5802" in it_c and "#0x4010" in it_c, (
        "H01 FAIL: missing direct GPIOB->BSRR PB14=LOW (BR14) fail-safe drop in stm32h7xx_it.c"
    )
    for vec in ("NMI_Handler", "HardFault_Handler", "MemManage_Handler", "BusFault_Handler", "UsageFault_Handler"):
        assert re.search(
            rf"__attribute__\s*\(\(\s*naked\s*\)\)\s*void\s+{vec}\s*\(\s*void\s*\)\s*\{{[^}}]*b\s+robot_fault_safe_halt_pld",
            it_c,
            flags=re.S,
        ), f"H01 FAIL: {vec} must be __attribute__((naked)) branching directly to robot_fault_safe_halt_pld"

    # H05: 5-tier NVIC priority hierarchy EXTI0(0) > DMA1_Stream4(1) > SysTick(2) > TIM6(3) > USART1/DMA2(4)
    nvic_expected = {
        "EXTI0_IRQn": 0,
        "DMA1_Stream4_IRQn": 1,
        "TIM6_DAC_IRQn": 3,
        "USART1_IRQn": 4,
        "DMA2_Stream0_IRQn": 4,
        "DMA2_Stream1_IRQn": 4,
    }
    for irqn, prio in nvic_expected.items():
        assert re.search(rf"NVIC_SetPriority\s*\(\s*{irqn}\s*,\s*{prio}\s*\)", main_c), (
            f"H05 FAIL: expected NVIC_SetPriority({irqn}, {prio}) in main.c"
        )
    assert re.search(r"#\s*define\s+TICK_INT_PRIORITY\s+\(\s*\(uint32_t\)\s*2UL\s*\)", hal_conf_h), (
        "H05 FAIL: expected TICK_INT_PRIORITY == 2UL in stm32h7xx_hal_conf.h"
    )

    # F01: sync_origin_ex decouples encoder origin from DH origin
    assert re.search(r"void\s+lqr_enc_vib_sync_origin_ex\s*\(", lqr_c), (
        "F01 FAIL: missing lqr_enc_vib_sync_origin_ex in lqr_enc_vib.c"
    )
    assert re.search(
        r"lqr_enc_vib_sync_origin_ex\s*\(\s*home_origin_steps\s*,\s*LQR_HOME_ABS_STEPS\s*,\s*home_enc_rel64\s*\)",
        main_c,
    ), "F01 FAIL: main.c must call lqr_enc_vib_sync_origin_ex(home_origin_steps, LQR_HOME_ABS_STEPS, home_enc_rel64)"

    # R01: PAUSE / IDLE DOB state freeze
    assert re.search(
        r"const\s+bool\s+dob_run_now\s*=\s*trim_enabled_global\s*&&\s*g_ctx\.prev_trim_enabled\s*;",
        lqr_c,
    ), "R01 FAIL: missing dob_run_now PAUSE DOB freeze gate in lqr_enc_vib.c"
    assert re.search(
        r"if\s*\(\s*\(st->tick_count\s*>\s*LQR_DOB_START_TICK\)\s*&&\s*dob_run_now\s*\)",
        lqr_c,
    ), "R01 FAIL: DOB update not gated by dob_run_now in lqr_enc_vib.c"

    # Q06 + J1-D (v514/v515/v517): J1 3-FLOP Mode 1U & J1-only LuGre veps softening H <-> C <-> Python parity
    lqr_h = _read_text(stm_core / "Inc" / "lqr_enc_vib.h")
    lqr_hc = lqr_h + "\n" + lqr_c
    from modules import lqr_encoder_ctrl as lqr_py_mod

    for macro, exp_int in (("LQR_V512_J1_3FLOP_ENABLE", 1), ("LQR_V512_J1_KD_MODE", 1)):
        m_u = re.search(rf"#\s*define\s+{macro}\s+\(?\s*(\d+)[uUlL]*\s*\)?", lqr_hc)
        assert m_u is not None and int(m_u.group(1)) == exp_int, (
            f"Q06 FAIL: expected {macro} == {exp_int}U in lqr_enc_vib.{{h,c}}"
        )
        assert macro in lqr_c, f"Q06 FAIL: {macro} not referenced in lqr_enc_vib.c"
    for macro, exp_f in (
        ("LQR_V512_J1_KD_SCALE", 0.40),
        ("LQR_V512_J1_KD_VEL_K", 25.0),
        ("LQR_V512_J1_BL_GAIN", 0.80),
        ("LQR_V512_J1_BL_TANH_GAIN", 800.0),
        ("LQR_V514_J1_LUGRE_VEPS_SCALE", 1.60),
    ):
        got_h = _extract_c_float_macro(lqr_h, macro)
        got_py = float(getattr(lqr_py_mod, macro))
        assert macro in lqr_c, f"Q06/J1-D FAIL: {macro} not used in lqr_enc_vib.c"
        assert math.isclose(got_h, exp_f, rel_tol=0.0, abs_tol=1e-9), (
            f"Q06/J1-D FAIL: {macro}={got_h} != {exp_f} in lqr_enc_vib.h"
        )
        assert math.isclose(got_py, exp_f, rel_tol=0.0, abs_tol=1e-9), (
            f"Q06/J1-D FAIL: {macro}={got_py} != {exp_f} in lqr_encoder_ctrl.py"
        )


def test_v515_dynamic_ppr_0x34_0x35_0xB5_and_soft_limits_0x36_0x37_0xB7_codec():
    """v515 Codec Roundtrip & C Wire Parity:
    - 0x34/0x35/0xB5 Dynamic PPR (28/0/52 B, reset_default=True).
    - 0x36/0x37/0xB7 Opt-in Soft Limits (56/0/60 B <BBBBHHBBBB6i6i, NACK_SOFT_LIMIT=11).
    """
    main_c = _read_text(MAIN_C_PATH)
    c_defs = _parse_c_cmd_defs(main_c)
    for cname, py_val in (
        ("ROBOT_AXIS_SCALE_CONFIG", 0x34),
        ("ROBOT_AXIS_SCALE_QUERY", 0x35),
        ("ROBOT_RESP_AXIS_SCALE", 0xB5),
        ("ROBOT_SOFT_LIMITS_CONFIG", 0x36),
        ("ROBOT_SOFT_LIMITS_QUERY", 0x37),
        ("ROBOT_RESP_SOFT_LIMITS", 0xB7),
    ):
        assert c_defs.get(cname) == py_val, f"C/Py command ID mismatch for {cname}: {c_defs.get(cname)} != {py_val}"
    assert protocol.CMD_AXIS_SCALE_CONFIG == protocol.AXIS_SCALE_CONFIG == 0x34
    assert protocol.CMD_AXIS_SCALE_QUERY == protocol.AXIS_SCALE_QUERY == 0x35
    assert protocol.RESP_AXIS_SCALE == 0xB5
    assert protocol.CMD_SOFT_LIMITS_CONFIG == protocol.SOFT_LIMITS_CONFIG == 0x36
    assert protocol.CMD_SOFT_LIMITS_QUERY == protocol.SOFT_LIMITS_QUERY == 0x37
    assert protocol.RESP_SOFT_LIMITS == 0xB7
    assert protocol.NACK_SOFT_LIMIT == 11
    assert protocol.NACK_REASON_CODES[11] == "SOFT_LIMIT_EXCEEDED"
    assert "SOFT_LIMIT_EXCEEDED" in protocol.decode_nack_reason(11)
    assert re.search(r"#\s*define\s+NACK_SOFT_LIMIT\s+11u?\b", main_c)

    # 1. 0x34 / 0x35 / 0xB5 Dynamic PPR round-trip (28 B / 0 B / 52 B)
    mp = (4000, 4000, 4000, 4000, 4000, 3200)
    ec = (4000, 4000, 4000, 4000, 4000, 4000)
    p34 = protocol.axis_scale_config_payload(mp, ec)
    assert len(p34) == 28
    fr34 = protocol.pack_axis_scale_config(mp, ec, seq=17)
    dec34 = protocol.Decoder().feed(fr34)
    assert len(dec34) == 1 and dec34[0][0] == 0x34 and dec34[0][1] == 17 and len(dec34[0][2]) == 28
    parsed34 = protocol.parse_axis_scale_config(fr34)
    assert parsed34["version"] == 1 and parsed34["reset_default"] is False
    assert parsed34["motor_ppr"] == mp and parsed34["enc_cpr"] == ec

    # reset_default=True allows zeroed/arbitrary u16 fields & sets bit 0
    fr34_rst = protocol.pack_axis_scale_config((0,) * 6, (0,) * 6, seq=18, reset_default=True)
    parsed34_rst = protocol.parse_axis_scale_config(fr34_rst)
    assert parsed34_rst["reset_default"] is True and parsed34_rst["flags"] == 1

    # 0x35 query (0 B payload)
    fr35 = protocol.pack_axis_scale_query(seq=19)
    assert protocol.Decoder().feed(fr35) == [(0x35, 19, b"")]

    # 0xB5 response (52 B payload)
    p_b5 = protocol.axis_scale_resp_payload(flags=3, motor_ppr=mp, enc_cpr=ec)
    assert len(p_b5) == 52
    fr_b5 = protocol.pack_resp_axis_scale(seq=20, flags=3, motor_ppr=mp, enc_cpr=ec)
    parsed_b5 = protocol.parse_axis_scale_resp(fr_b5)
    assert parsed_b5["non_default_ppr"] is True and parsed_b5["dh_homed_valid"] is True
    assert parsed_b5["motor_ppr"] == mp and parsed_b5["enc_cpr"] == ec
    assert parsed_b5["joint_steps_per_rev"] == (18 * 4000, 70 * 4000, 100 * 4000, 33 * 4000, 21 * 4000, 1 * 3200)

    for bad_call in (
        lambda: protocol.axis_scale_config_payload((100,) * 6, ec),
        lambda: protocol.axis_scale_config_payload(mp, (100,) * 6),
        lambda: protocol.axis_scale_config_payload(mp, ec, version=2),
        lambda: protocol.axis_scale_config_payload(mp, ec, reserved=1),
    ):
        with pytest.raises(ValueError):
            bad_call()

    # 2. 0x36 / 0x37 / 0xB7 Opt-in Soft Limits round-trip (56 B / 0 B / 60 B)
    lo_mdeg = (-170000, 30000, -60000, -180000, -120000, -360000)
    hi_mdeg = (170000, 130000, 90000, 180000, 120000, 360000)
    p36 = protocol.soft_limits_config_payload(
        True, lo_mdeg, hi_mdeg, axis_mask=0x3F, margin_mdeg=500, clear_trip=True
    )
    assert len(p36) == 56
    fr36 = protocol.pack_soft_limits_config(
        True, lo_mdeg, hi_mdeg, seq=21, axis_mask=0x3F, margin_mdeg=500, clear_trip=True
    )
    dec36 = protocol.Decoder().feed(fr36)
    assert len(dec36) == 1 and dec36[0][0] == 0x36 and dec36[0][1] == 21 and len(dec36[0][2]) == 56
    parsed36 = protocol.parse_soft_limits_config(fr36)
    assert parsed36["enabled"] is True and parsed36["axis_mask"] == 0x3F
    assert parsed36["clear_trip"] is True and parsed36["reset_default"] is False
    assert parsed36["margin_mdeg"] == 500 and math.isclose(parsed36["margin_deg"], 0.5)
    assert parsed36["min_mdeg"] == lo_mdeg and parsed36["max_mdeg"] == hi_mdeg

    fr36_rst = protocol.pack_soft_limits_config(False, seq=22, reset_default=True)
    assert protocol.parse_soft_limits_config(fr36_rst)["reset_default"] is True

    fr37 = protocol.pack_soft_limits_query(seq=23)
    assert protocol.Decoder().feed(fr37) == [(0x37, 23, b"")]

    p_b7 = protocol.soft_limits_resp_payload(
        enabled=True, axis_mask=0x3F, effective_active=False, margin_mdeg=750,
        dh_homed_valid=True, tripped_mask=0x04, last_reject_axis=2, bypass_reason=0x02,
        min_mdeg=lo_mdeg, max_mdeg=hi_mdeg,
    )
    assert len(p_b7) == 60
    assert struct.calcsize("<BBBBHHBBBB6i6i") == 60
    fr_b7 = protocol.pack_resp_soft_limits(
        seq=24, enabled=True, axis_mask=0x3F, effective_active=False, margin_mdeg=750,
        dh_homed_valid=True, tripped_mask=0x04, last_reject_axis=2, bypass_reason=0x02,
        min_mdeg=lo_mdeg, max_mdeg=hi_mdeg,
    )
    parsed_b7 = protocol.parse_soft_limits_resp(fr_b7)
    assert parsed_b7["enabled"] is True and parsed_b7["effective_active"] is False
    assert parsed_b7["dh_homed_valid"] is True and parsed_b7["tripped_mask"] == 0x04
    assert parsed_b7["last_reject_axis"] == 2 and parsed_b7["bypass_bench_active"] is True
    assert parsed_b7["bypass_not_enabled"] is False and parsed_b7["bypass_not_homed"] is False
    assert parsed_b7["min_mdeg"] == lo_mdeg and parsed_b7["max_mdeg"] == hi_mdeg

    for bad_sl in (
        lambda: protocol.soft_limits_config_payload(True, (10000,) * 6, (10000,) * 6),
        lambda: protocol.soft_limits_config_payload(True, lo_mdeg, hi_mdeg, margin_mdeg=50),
        lambda: protocol.soft_limits_config_payload(True, lo_mdeg, hi_mdeg, axis_mask=0x40),
    ):
        with pytest.raises(ValueError):
            bad_sl()


def test_v515_p02_status_p04_disconnect_enc_cpr_and_p05_q46_guards():
    """v515 Protocol Guards:
    - P02: parse_status / parse_status_batch motion_permitted=False when ALM1=1 & bypass=0.
    - P04: decode_disconnect_pose_payload(..., enc_cpr=...) scales encoder independently of motor PPR.
    - P05: has_split int16 guard, fits_q46_wire/_q46_fit_check fallback, strict_caps, NaN/Inf rejection on 0x2A.
    """
    import numpy as np

    # P02: STATUS v10 with on=1, brake_released=1, ALM1=1 (faults=0x01), bypass=0 vs bypass=1
    q_drv_brk_nobyp = 0x8000 | (0x3F << 5)  # bit15=brake, bit14=0 (bypass=0)
    q_drv_brk_byp = 0xC000 | (0x3F << 5)    # bit15=brake, bit14=1 (bypass=1)
    st_alm_nobyp = struct.pack("<IBB6i6iHB", 1000, 0x01, 0x01, *((0,) * 12), q_drv_brk_nobyp, 10)
    st_alm_byp = struct.pack("<IBB6i6iHB", 1020, 0x01, 0x01, *((0,) * 12), q_drv_brk_byp, 10)
    st_estop_byp = struct.pack("<IBB6i6iHB", 1040, 0x01, 0x41, *((0,) * 12), q_drv_brk_byp, 10)

    s0 = protocol.parse_status(st_alm_nobyp)
    s1 = protocol.parse_status(st_alm_byp)
    s2 = protocol.parse_status(st_estop_byp)
    assert s0["alarm_mask"] == 0x01 and s0["alarm_bypassed"] is False and s0["motion_permitted"] is False
    assert s1["alarm_mask"] == 0x01 and s1["alarm_bypassed"] is True and s1["motion_permitted"] is True
    assert s2["estop_tripped"] is True and s2["motion_permitted"] is False

    batch_buf = st_alm_nobyp + st_alm_byp + st_estop_byp
    b_list = protocol.parse_status_batch(batch_buf)
    assert [x["motion_permitted"] for x in b_list] == [False, True, False]
    b_arr = protocol.parse_status_batch(batch_buf, as_arrays=True)
    assert b_arr["motion_permitted"].tolist() == [False, True, False]

    # P04: decode_disconnect_pose_payload(..., enc_cpr=...)
    # Axis 0 gear=18: motor_ppr=1600 -> 80 steps/deg; enc_cpr=4000 -> 200 cnt/deg
    # Axis 5 gear=1:  motor_ppr=3200 -> 8.8889 steps/deg; enc_cpr=2000 -> 5.5556 cnt/deg
    steps_in = (800, 0, 0, 0, 0, 320)   # J1 = +10.0 deg, J6 = +36.0 deg
    enc_in = (2000, 0, 0, 0, 0, 100)    # J1 = +10.0 deg (@4000 CPR), J6 = +18.0 deg (@2000 CPR)
    dp_payload = protocol.disconnect_pose_payload(True, steps_in, enc_in)
    dec_dp = protocol.decode_disconnect_pose_payload(
        dp_payload, ppr=1600, k6_ppr=3200, enc_cpr=(4000, 4000, 4000, 4000, 4000, 2000)
    )
    assert dec_dp["valid"] is True
    assert math.isclose(dec_dp["step_deg"][0], 10.0, abs_tol=1e-6)
    assert math.isclose(dec_dp["enc_deg"][0], 10.0, abs_tol=1e-6)
    assert math.isclose(dec_dp["step_deg"][5], 36.0, abs_tol=1e-6)
    assert math.isclose(dec_dp["enc_deg"][5], 18.0, abs_tol=1e-6)
    for bad_cpr in (True, 0, -4000, float("nan"), (4000,) * 5):
        with pytest.raises(ValueError):
            protocol.decode_disconnect_pose_payload(dp_payload, enc_cpr=bad_cpr)

    # P05a: has_split int16/uint32 guard on pack_pvt_q46_frames
    z16 = np.zeros((1, 6), dtype=np.int64)
    base_split = {
        "dt_slots": np.array([1000], dtype=np.int64),
        "dp": z16,
        "v1_raw": z16,
        "vel_lo": z16,
        "vel_hi": z16,
        "acc_lo": z16,
        "acc_hi": z16,
        "jrk_q46": z16,
    }
    assert len(protocol.pack_pvt_q46_frames(base_split)) == 1
    for bad_key, bad_val in (("vel_hi", 40000), ("acc_hi", -40000), ("vel_lo", -1), ("acc_lo", 1 << 32)):
        bad_d = dict(base_split)
        arr = np.zeros((1, 6), dtype=np.int64)
        arr[0, 0] = bad_val
        bad_d[bad_key] = arr
        with pytest.raises(ValueError):
            protocol.pack_pvt_q46_frames(bad_d)

    # P05b: fits_q46_wire / _q46_fit_check selective fallback (0x2A -> 0x26)
    z26 = np.zeros((2, 6), dtype=np.int64)
    dp_mix = np.zeros((2, 6), dtype=np.int64)
    dp_mix[1, 0] = 40000  # exceeds int16 -> forces row 1 fallback to 0x26
    d_mix = {
        "dt_slots": np.array([1000, 1000], dtype=np.int64),
        "dp": dp_mix,
        "v0_raw": z26,
        "v1_raw": z26,
        "vel_q46": z26,
        "acc_q46": z26,
        "jrk_q46": z26,
        "fits_q46_wire": np.array([True, True], dtype=np.bool_),
    }
    frames_mix = protocol.pack_pvt_q46_frames(d_mix)
    assert len(frames_mix) == 2
    assert protocol.Decoder().feed(frames_mix[0])[0][0] == protocol.PVT_Q46
    assert protocol.Decoder().feed(frames_mix[1])[0][0] == protocol.PVT

    d_flag_fb = dict(d_mix, dp=z26, fits_q46_wire=np.array([True, False], dtype=np.bool_))
    frames_fb = protocol.pack_pvt_q46_frames(d_flag_fb)
    assert protocol.Decoder().feed(frames_fb[0])[0][0] == protocol.PVT_Q46
    assert protocol.Decoder().feed(frames_fb[1])[0][0] == protocol.PVT

    # P05c: strict_caps rejects wrist K4..K6 > 50 kHz & base K1..K3 > 200 kHz
    wrist_over_seg = [{"dt_slots": 1000, "dp": [0, 0, 0, 800, 0, 0], "v0": [0, 0, 0, 12000, 0, 0], "v1": [0, 0, 0, 12000, 0, 0]}]
    with pytest.raises(ValueError):
        protocol.pack_pvt_q46_frames(wrist_over_seg, strict_caps=True)
    d_vq_over = dict(base_split)
    vq_over = np.zeros((1, 6), dtype=np.int64)
    vq_over[0, 3] = ((1 << 46) * 202) // 1600 + 1000  # K4 > 50.5 kHz
    d_vq_over.pop("vel_lo"); d_vq_over.pop("vel_hi"); d_vq_over.pop("acc_lo"); d_vq_over.pop("acc_hi")
    d_vq_over["vel_q46"] = vq_over
    d_vq_over["acc_q46"] = z16
    with pytest.raises(ValueError):
        protocol.pack_pvt_q46_frames(d_vq_over, strict_caps=True)
    # v515 polish F04: strict_caps=True MUST still reject |vq_chk| > cap_q46 even when v0_raw is present
    d_vq_over_with_v0 = dict(d_vq_over, v0_raw=z16)
    with pytest.raises(ValueError):
        protocol.pack_pvt_q46_frames(d_vq_over_with_v0, strict_caps=True)

    # P05d: NaN/Inf rejection on 0x2A
    z6 = (0,) * 6
    for bad_q46 in (
        (1000, 1000, (float("nan"), 0, 0, 0, 0, 0), z6, z6, z6, z6),
        (1000, 1000, z6, (float("inf"), 0, 0, 0, 0, 0), z6, z6, z6),
        (float("inf"), 1000, z6, z6, z6, z6, z6),
    ):
        with pytest.raises(ValueError):
            protocol.pvt_q46_payload(*bad_q46)
    with pytest.raises(ValueError):
        protocol.pack_pvt_q46_frames(
            [{"dt_slots": 1000, "dp": [float("nan"), 0, 0, 0, 0, 0], "v0": [0] * 6, "v1": [0] * 6}]
        )


def test_v515_c21_firmware_static_safety_and_fault_zero_stack_guards():
    """v515 C21 Static Guards:
    - P01: !bench_active on ROBOT_ENABLE E-STOP interlock in main.c.
    - M01: lqr_enc_vib_get_accepted_enc declared/defined/called in main.c.
    - M05(i): lqr_enc_vib_set_catchup_hold_mask declared/defined/called in main.c catch-up loop.
    - Fault Handler = 0 B stack verified via compiler stack-usage (.su).
    """
    stm_dir = PROJECT_DIR / "stm" / "ENCODER"
    stm_core = stm_dir / "Core"
    main_c = _read_text(MAIN_C_PATH)
    lqr_c = _read_text(stm_core / "Src" / "lqr_enc_vib.c")
    lqr_h = _read_text(stm_core / "Inc" / "lqr_enc_vib.h")
    it_su_path = stm_dir / "Debug" / "Core" / "Src" / "stm32h7xx_it.su"

    # P01: !bench_active inside case ROBOT_ENABLE E-STOP interlock
    m_en = re.search(r"case\s+ROBOT_ENABLE\s*:(.*?)break;", main_c, flags=re.S)
    assert m_en is not None, "P01 FAIL: case ROBOT_ENABLE not found in main.c"
    en_body = m_en.group(1)
    assert re.search(
        r"\(\s*req_mask\s*!=\s*0u\s*\)\s*&&\s*!bench_active\s*&&\s*\(\s*is_estop_tripped\s*\(\s*\)\s*\|\|\s*estop_latched\s*\)",
        en_body,
    ), "P01 FAIL: missing !bench_active E-STOP interlock inside case ROBOT_ENABLE"

    # M01: lqr_enc_vib_get_accepted_enc
    assert re.search(r"void\s+lqr_enc_vib_get_accepted_enc\s*\(", lqr_h), "M01 FAIL: missing decl in lqr_enc_vib.h"
    assert re.search(r"void\s+lqr_enc_vib_get_accepted_enc\s*\(", lqr_c), "M01 FAIL: missing def in lqr_enc_vib.c"
    assert "lqr_enc_vib_get_accepted_enc(lqr_prev_enc_rel64);" in main_c, "M01 FAIL: missing call in main.c"

    # M05(i) + v515 polish F03: catchup hold mask, get_glitch_hold & catchup_held_ticks
    assert re.search(r"void\s+lqr_enc_vib_set_catchup_hold_mask\s*\(\s*uint8_t\s+mask\s*\)", lqr_h), (
        "M05(i) FAIL: missing decl in lqr_enc_vib.h"
    )
    assert re.search(r"void\s+lqr_enc_vib_set_catchup_hold_mask\s*\(\s*uint8_t\s+mask\s*\)", lqr_c), (
        "M05(i) FAIL: missing def in lqr_enc_vib.c"
    )
    assert re.search(
        r"lqr_enc_vib_set_catchup_hold_mask\s*\(\s*\(\s*k\s*<\s*dt_ticks_snap\s*\)\s*\?\s*catchup_glitch_mask\s*:\s*0u\s*\)\s*;",
        main_c,
    ), "M05(i) FAIL: missing catchup hold mask call in main.c"
    assert re.search(r"void\s+lqr_enc_vib_get_glitch_hold\s*\(", lqr_h), "F03 FAIL: missing get_glitch_hold decl in lqr_enc_vib.h"
    assert re.search(r"void\s+lqr_enc_vib_get_glitch_hold\s*\(", lqr_c), "F03 FAIL: missing get_glitch_hold def in lqr_enc_vib.c"
    assert "lqr_enc_vib_get_glitch_hold(prev_hold);" in main_c, "F03 FAIL: missing get_glitch_hold call in main.c"
    assert "catchup_held_ticks[LQR_ENC_VIB_AXES]" in lqr_c and "g_ctx.catchup_held_ticks[ax]++;" in lqr_c, (
        "F03 FAIL: missing catchup_held_ticks tracking in lqr_enc_vib.c"
    )
    assert "status_fault_latched |= 0x80u;" in main_c, "F03 FAIL: missing status_fault_latched |= 0x80u in main.c"
    m_arm = re.search(r"case\s+ROBOT_ARM\s*:(.*?)break;", main_c, flags=re.S)
    assert m_arm is not None and re.search(r"status_fault_latched\s*&=\s*\(uint8_t\)\s*~0x80u\s*;", m_arm.group(1)), (
        "F03 FAIL: missing status_fault_latched &= (uint8_t)~0x80u clear in case ROBOT_ARM"
    )

    # Fault Handler = 0 B stack in compiler .su artifact
    assert it_su_path.is_file(), f"Missing compiler stack-usage file: {it_su_path}"
    su_txt = _read_text(it_su_path)
    for fn in (
        "robot_fault_safe_halt_pld",
        "NMI_Handler",
        "HardFault_Handler",
        "MemManage_Handler",
        "BusFault_Handler",
        "UsageFault_Handler",
    ):
        m_su = re.search(rf":{fn}\s+(\d+)\s+", su_txt)
        assert m_su is not None and int(m_su.group(1)) == 0, (
            f"C21 FAIL: expected 0 B stack for {fn} in stm32h7xx_it.su, got {m_su.group(1) if m_su else 'missing'}"
        )


def test_v516_protocol_f21b_07_to_10_q46_scales_soft_limits_and_ns_guards():
    """v516 protocol.py F21B-07..10 Regression Guards:
    - F21B-07: pack_pvt_q46_frames strict_caps=False, missing-field/shape validation, np.rint rounding.
    - F21B-08: _resolve_joint_limits_and_scales supports 6-tuple ppr + k6_ppr override cleanly.
    - F21B-09: soft_limits_config_payload rejects inf/-inf/nan/bool cleanly.
    - F21B-10: _ns / pack_move_frames_batch rejects NaN/Inf cleanly.
    """
    import numpy as np

    # F21B-07a: strict_caps=False accepts legacy fast segment; missing fields & bad shapes raise cleanly
    fast_seg = [{"dt_slots": 1000, "dp": [0, 0, 0, 800, 0, 0], "v0": [0, 0, 0, 12000, 0, 0], "v1": [0, 0, 0, 12000, 0, 0]}]
    fr_ns = protocol.pack_pvt_q46_frames(fast_seg, strict_caps=False)
    assert len(fr_ns) == 1 and protocol.Decoder().feed(fr_ns[0])[0][0] == protocol.PVT_Q46

    z16 = np.zeros((1, 6), dtype=np.int64)
    for bad_dict in (
        {"dt_slots": np.array([1000]), "dp": np.zeros((1, 5), dtype=np.int64), "v1_raw": z16, "vel_q46": z16, "acc_q46": z16, "jrk_q46": z16},
        {"dt_slots": np.array([1000]), "dp": z16, "v1_raw": z16, "jrk_q46": z16},  # missing vel_q46/acc_q46
        {"dt_slots": np.array([1000]), "v1_raw": z16, "vel_q46": z16, "acc_q46": z16, "jrk_q46": z16},  # missing dp
    ):
        with pytest.raises((KeyError, ValueError, TypeError)):
            protocol.pack_pvt_q46_frames(bad_dict, strict_caps=False)

    # F21B-07b: np.rint rounding (not truncation) on float 2D array PVT inputs
    arr_flt = np.array([[1000.6, 10.6, -10.6, 0.0, 0.0, 0.0, 0.0, 100.0, -100.0, 0.0, 0.0, 0.0, 0.0, 100.0, -100.0, 0.0, 0.0, 0.0, 0.0]], dtype=np.float64)
    fr_rint = protocol.pack_pvt_frames_batch(arr_flt)
    dec_rint = protocol.Decoder().feed(fr_rint[0])
    up_rint = protocol.unpack_pvt_payload(dec_rint[0][2])
    assert up_rint["dt_slots"] == 1001
    assert up_rint["dp"][:2] == (11, -11)

    # F21B-08: _resolve_joint_limits_and_scales with 6-tuple ppr + k6_ppr override
    ppr6 = (1600, 4000, 4000, 4000, 4000, 4000)
    qmin, qmax, sc, _tsr = protocol._resolve_joint_limits_and_scales(ppr=ppr6, k6_ppr=3200)
    assert len(qmin) == 6 and len(qmax) == 6 and len(sc) == 6
    expected_sc = (18 * 1600 / 360.0, 70 * 4000 / 360.0, 100 * 4000 / 360.0, 33 * 4000 / 360.0, 21 * 4000 / 360.0, 1 * 3200 / 360.0)
    for got_s, exp_s in zip(sc, expected_sc):
        assert math.isclose(got_s, exp_s, rel_tol=1e-9, abs_tol=1e-9)
    for bad_ppr in ((4000,) * 5, True, -4000, float("nan")):
        with pytest.raises(ValueError):
            protocol._resolve_joint_limits_and_scales(ppr=bad_ppr)

    # F21B-09: soft_limits_config_payload rejects inf/-inf/nan/bool cleanly
    for bad_sl in (
        lambda: protocol.soft_limits_config_payload(True, margin_mdeg=float("inf")),
        lambda: protocol.soft_limits_config_payload(True, margin_mdeg=float("-inf")),
        lambda: protocol.soft_limits_config_payload(True, margin_deg=float("nan")),
        lambda: protocol.soft_limits_config_payload(True, margin_mdeg=True),
        lambda: protocol.soft_limits_config_payload(True, margin_deg=False),
        lambda: protocol.soft_limits_config_payload(True, min_deg=(float("-inf"), 30, -60, -180, -120, -360)),
        lambda: protocol.soft_limits_config_payload(True, max_deg=(float("inf"), 130, 90, 180, 120, 360)),
        lambda: protocol.soft_limits_config_payload(True, min_mdeg=(True, 30000, -60000, -180000, -120000, -360000)),
    ):
        with pytest.raises(ValueError):
            bad_sl()

    # F21B-10: _ns rejects NaN/Inf on both 2D ndarray and dict/list paths
    bad_arr_nan = np.array([[20000.0, float("nan"), 0.0, 0.0, 0.0, 0.0, 0.0]], dtype=np.float64)
    bad_arr_inf = np.array([[float("inf"), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]], dtype=np.float64)
    for bad_seg in (
        bad_arr_nan,
        bad_arr_inf,
        [{"interval_us": 20000, "steps": (float("nan"), 0, 0, 0, 0, 0)}],
        [{"interval_us": float("inf"), "steps": (0, 0, 0, 0, 0, 0)}],
    ):
        with pytest.raises(ValueError):
            protocol._ns(bad_seg)


def test_v516_fault_enc_bit_and_vib_flag_enc_strict_0x80_codec():
    """v516 0x80 Flag Guards:
    - FAULT_ENC_BIT == 0x80 decoded in parse_status, parse_status_batch & decode_axis_alarms.
    - VIB_FLAG_ENC_STRICT == 0x80 round-trips in pack_vib_config/parse_vib_config/parse_vib_diag and matches main.c.
    """
    assert protocol.FAULT_ENC_BIT == 0x80
    assert protocol.VIB_FLAG_ENC_STRICT == 0x80

    # STATUS with faults = 0x80 (FAULT_ENC_BIT) vs 0x00
    q_ok = 0x8000 | (0x3F << 5)
    st_enc = struct.pack("<IBB6i6iHB", 2000, 0x01, 0x80, *((0,) * 12), q_ok, 10)
    st_clr = struct.pack("<IBB6i6iHB", 2020, 0x01, 0x00, *((0,) * 12), q_ok, 10)
    p_enc = protocol.parse_status(st_enc)
    p_clr = protocol.parse_status(st_clr)
    assert p_enc["enc_fault_latched"] is True and p_enc["motion_permitted"] is False
    assert p_clr["enc_fault_latched"] is False and p_clr["motion_permitted"] is True
    b_arr = protocol.parse_status_batch(st_enc + st_clr, as_arrays=True)
    assert b_arr["enc_fault_latched"].tolist() == [True, False]
    alm = protocol.decode_axis_alarms({"enc_fault_latched": True})
    assert alm["enc_fault_latched"] is True and (alm["faults"] & 0x80) == 0x80

    # VIB_CONFIG / VIB_DIAG enable_enc_strict bit (0x80)
    fr_on = protocol.pack_vib_config(shaper_mode=4, flags=0x77, enable_enc_strict=True, seq=31)
    cfg_on = protocol.parse_vib_config(fr_on)
    assert (cfg_on["flags"] & 0x80) == 0x80 and cfg_on["enable_enc_strict"] is True
    fr_off = protocol.pack_vib_config(shaper_mode=4, flags=0xF7, enable_enc_strict=False, seq=32)
    cfg_off = protocol.parse_vib_config(fr_off)
    assert (cfg_off["flags"] & 0x80) == 0 and cfg_off["enable_enc_strict"] is False
    fr_diag = protocol.pack_resp_vib_diag(seq=33, shaper_mode=4, flags=0xF7)
    diag = protocol.parse_vib_diag(fr_diag)
    assert (diag["flags"] & 0x80) == 0x80 and diag["enable_enc_strict"] is True

    main_c = _read_text(MAIN_C_PATH)
    assert re.search(r"\(\s*cur_vib_flags\s*&\s*VIB_FLAG_ENC_STRICT\s*\)\s*!=\s*0u", main_c), (
        "v516 FAIL: main.c missing opt-in VIB_FLAG_ENC_STRICT check"
    )


def test_v516_itcm_budget_fault_zero_stack_and_q21_04_trim_invariant():
    """v516 Firmware Footprint & Safety Guards:
    - ITCM (.itcm_text) <= 52.0% of 64,512 B (0xFC00) in Debug/ENCODER.map.
    - 5 Fault Handlers + robot_fault_safe_halt_pld == 0 B stack in stm32h7xx_it.su.
    - Q21-04 trim-invariant: sub_i32_sat_i64(commanded[i], lqr_trim_consumed[i]) used consistently in main.c.
    - protocol.py slim budget <= 1,350 LOC.
    """
    stm_dir = PROJECT_DIR / "stm" / "ENCODER"
    map_txt = _read_text(stm_dir / "Debug" / "ENCODER.map")
    m_itcm = re.search(r"^\.itcm_text\s+0x[0-9a-fA-F]+\s+0x([0-9a-fA-F]+)", map_txt, flags=re.M)
    assert m_itcm is not None, "v516 FAIL: .itcm_text section not found in Debug/ENCODER.map"
    itcm_bytes = int(m_itcm.group(1), 16)
    itcm_pct = (itcm_bytes / 64512.0) * 100.0
    assert itcm_pct <= 52.0, f"v516 FAIL: ITCM usage {itcm_bytes} B ({itcm_pct:.2f}%) exceeds 52.0% budget"

    su_txt = _read_text(stm_dir / "Debug" / "Core" / "Src" / "stm32h7xx_it.su")
    for fn in ("robot_fault_safe_halt_pld", "NMI_Handler", "HardFault_Handler", "MemManage_Handler", "BusFault_Handler", "UsageFault_Handler"):
        m_su = re.search(rf":{fn}\s+(\d+)\s+", su_txt)
        assert m_su is not None and int(m_su.group(1)) == 0, f"v516 FAIL: {fn} stack != 0 B"

    main_c = _read_text(MAIN_C_PATH)
    assert "int32_t sub_i32_sat_i64(int32_t a, int32_t b)" in main_c, "Q21-04 FAIL: missing sub_i32_sat_i64 helper in main.c"
    trim_uses = re.findall(r"sub_i32_sat_i64\s*\(\s*commanded\s*\[\s*i\s*\]\s*,\s*lqr_trim_consumed\s*\[\s*i\s*\]\s*\)", main_c)
    assert len(trim_uses) >= 4, f"Q21-04 FAIL: expected >=4 sub_i32_sat_i64(commanded[i], lqr_trim_consumed[i]) sites, found {len(trim_uses)}"

    proto_loc = len(_read_text(PYTHON_DIR / "modules" / "protocol.py").splitlines())
    assert proto_loc <= 1350, f"v516 FAIL: protocol.py LOC {proto_loc} > 1350"


def test_v517_f31b_04_q31_05_bool_and_np_bool_rejection_across_protocol_apis():
    """v517 F31B-04 / Q31-05: Python bool and numpy.bool_ MUST raise ValueError in numeric protocol fields."""
    import numpy as np

    bad_bools = (True, False, np.bool_(True), np.bool_(False))
    for b in bad_bools:
        with pytest.raises(ValueError):
            protocol.frame(protocol.PING, b)
        with pytest.raises(ValueError):
            protocol.lqr_config_payload(mode=b)
        with pytest.raises(ValueError):
            protocol.lqr_config_payload(flags=b)
        with pytest.raises(ValueError):
            protocol.vib_config_payload(shaper_mode=b)
        with pytest.raises(ValueError):
            protocol.vib_config_payload(flags=b)
        with pytest.raises(ValueError):
            protocol.axis_scale_config_payload(flags=b)
        with pytest.raises(ValueError):
            protocol.soft_limits_config_payload(True, axis_mask=b)
        with pytest.raises(ValueError):
            protocol.soft_limits_config_payload(True, margin_deg=b)
        with pytest.raises(ValueError):
            protocol.soft_limits_config_payload(True, flags=b)


def test_v517_q31_06_m31_11_resp_bounds_2mode_zero_fn_and_diag_nan_inf_rejection():
    """v517 Q31-06 & M31-11:
    - Q31-06: vib_config_payload 2MODE with fn2==0 uses effective default 14.539 Hz -> rejects
      delay > 511 ms (fn1=2.0, fn2=0.0 -> 569.1 ms) and eff fn2 <= eff fn1 (fn1=15.0, fn2=0.0);
      parse_axis_scale_resp (0xB5) rejects version!=1, ppr=0, cpr=0, joint_steps_per_rev=0;
      parse_soft_limits_resp (0xB7) rejects version!=1 and min >= max.
    - M31-11: parse_lqr_diag (0xB1) & parse_vib_diag (0xB3) reject NaN/+Inf/-Inf floats.
    """
    # Q31-06a: 2MODE effective default fn1/fn2 when 0
    with pytest.raises(ValueError, match="511ms"):
        protocol.vib_config_payload(shaper_mode=protocol.VIB_MODE_2MODE, fn1_hz=2.0, fn2_hz=0.0)
    with pytest.raises(ValueError, match="fn2<=fn1"):
        protocol.vib_config_payload(shaper_mode=protocol.VIB_MODE_2MODE, fn1_hz=15.0, fn2_hz=0.0)
    assert len(protocol.vib_config_payload(shaper_mode=protocol.VIB_MODE_2MODE, fn1_hz=0.0, fn2_hz=0.0)) == 20

    # Q31-06b: parse_axis_scale_resp (0xB5, 52 B) strict bounds
    with pytest.raises(ValueError):
        protocol.parse_axis_scale_resp(protocol.axis_scale_resp_payload(version=2))
    bad_ppr_0 = struct.pack("<BBH6H6H6I", 1, 0, 0, *([0] * 6), *([4000] * 6), *([72000] * 6))
    bad_cpr_0 = struct.pack("<BBH6H6H6I", 1, 0, 0, *([4000] * 6), *([0] * 6), *([72000] * 6))
    bad_spr_0 = struct.pack("<BBH6H6H6I", 1, 0, 0, *([4000] * 6), *([4000] * 6), *([0] * 6))
    for bad_b5 in (bad_ppr_0, bad_cpr_0, bad_spr_0):
        with pytest.raises(ValueError):
            protocol.parse_axis_scale_resp(bad_b5)

    # Q31-06c: parse_soft_limits_resp (0xB7) strict version & min < max
    with pytest.raises(ValueError):
        protocol.parse_soft_limits_resp(protocol.soft_limits_resp_payload(version=2))
    with pytest.raises(ValueError):
        protocol.parse_soft_limits_resp(
            protocol.soft_limits_resp_payload(min_mdeg=(1000,) * 6, max_mdeg=(1000,) * 6)
        )

    # M31-11: parse_lqr_diag & parse_vib_diag reject NaN/+Inf/-Inf
    for bad_f in (float("nan"), float("inf"), float("-inf")):
        lqr_bad = struct.pack("<BBHI30f", 4, 0xFF, 49, 100, bad_f, *([0.0] * 29))
        vib_bad = struct.pack("<BBHI12f", 3, 0x77, 1000, 100, *([0.0] * 5), bad_f, *([0.0] * 6))
        with pytest.raises(ValueError, match="non-finite"):
            protocol.parse_lqr_diag(lqr_bad)
        with pytest.raises(ValueError, match="non-finite"):
            protocol.parse_vib_diag(vib_bad)


def test_v517_itcm_budget_49pct_zero_rodata_isr_fault_zero_stack_and_proto_loc():
    """v517 Footprint & Hard Real-Time Invariants:
    - ITCM (.itcm_text) <= 49.0% of 64,512 B in Debug/ENCODER.map.
    - ITCM_RODATA_REFS == 0 (0 B Flash .rodata literal references inside .itcm_text in ENCODER.elf).
    - 5 Fault Handlers + robot_fault_safe_halt_pld == 0 B stack in stm32h7xx_it.su.
    - protocol.py <= 1,350 LOC.
    """
    import glob

    stm_dir = PROJECT_DIR / "stm" / "ENCODER"
    map_txt = _read_text(stm_dir / "Debug" / "ENCODER.map")
    m_itcm = re.search(r"^\.itcm_text\s+0x[0-9a-fA-F]+\s+0x([0-9a-fA-F]+)", map_txt, flags=re.M)
    assert m_itcm is not None, "v517 FAIL: .itcm_text section missing in Debug/ENCODER.map"
    itcm_bytes = int(m_itcm.group(1), 16)
    itcm_pct = (itcm_bytes / 64512.0) * 100.0
    assert itcm_pct <= 49.0, f"v517 FAIL: ITCM {itcm_bytes} B ({itcm_pct:.2f}%) > 49.0% budget"

    m_ro = re.search(r"^\.rodata\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)", map_txt, flags=re.M)
    assert m_ro is not None, "v517 FAIL: .rodata section missing in Debug/ENCODER.map"
    ro_lo = int(m_ro.group(1), 16)
    ro_hi = ro_lo + int(m_ro.group(2), 16)

    objdump = next(
        (
            p
            for pat in (
                r"C:\ST\**\arm-none-eabi-objdump.exe",
                r"C:\Program Files*\**\arm-none-eabi-objdump.exe",
            )
            for p in glob.glob(pat, recursive=True)
        ),
        None,
    )
    assert objdump is not None, "v517 FAIL: arm-none-eabi-objdump.exe not found"
    elf_path = stm_dir / "Debug" / "ENCODER.elf"
    cp = subprocess.run([objdump, "-d", "-j", ".itcm_text", str(elf_path)], capture_output=True, text=True, timeout=30)
    assert cp.returncode == 0, f"objdump failed: {cp.stderr}"
    ro_refs = [
        ln.strip()
        for ln in cp.stdout.splitlines()
        if ".word" in ln
        and (mw := re.search(r"\.word\s+0x([0-9a-fA-F]+)", ln)) is not None
        and ro_lo <= int(mw.group(1), 16) < ro_hi
    ]
    assert len(ro_refs) == 0, f"v517 FAIL: ITCM_RODATA_REFS={len(ro_refs)} != 0: {ro_refs[:5]}"

    su_txt = _read_text(stm_dir / "Debug" / "Core" / "Src" / "stm32h7xx_it.su")
    for fn in ("robot_fault_safe_halt_pld", "NMI_Handler", "HardFault_Handler", "MemManage_Handler", "BusFault_Handler", "UsageFault_Handler"):
        m_su = re.search(rf":{fn}\s+(\d+)\s+", su_txt)
        assert m_su is not None and int(m_su.group(1)) == 0, f"v517 FAIL: {fn} stack != 0 B"

    proto_loc = len(_read_text(PYTHON_DIR / "modules" / "protocol.py").splitlines())
    assert proto_loc <= 1350, f"v517 FAIL: protocol.py LOC {proto_loc} > 1350"


def test_v517_m36a_02_strict_integer_no_truncation_no_overflow_guards():
    """v517 M36A-02: Strict integer validation across _nb_i & protocol payload builders:
    1.5, +inf, -inf, nan, and bool/np.bool_ (except soft_limits enable=bool) MUST raise
    ValueError without silent truncation or OverflowError.
    """
    import numpy as np

    bad_all = (1.5, float("inf"), float("-inf"), float("nan"), True, False, np.bool_(True), np.bool_(False))
    bad_nonbool = (1.5, float("inf"), float("-inf"), float("nan"))

    assert len(protocol.soft_limits_config_payload(True)) == 56
    assert len(protocol.soft_limits_config_payload(False)) == 56

    for bad in bad_nonbool:
        with pytest.raises(ValueError):
            protocol.soft_limits_config_payload(bad)

    for bad in bad_all:
        with pytest.raises(ValueError):
            protocol._nb_i(bad, "m36a")
        with pytest.raises(ValueError):
            protocol.soft_limits_config_payload(True, axis_mask=bad)
        with pytest.raises(ValueError):
            protocol.soft_limits_config_payload(True, flags=bad)
        with pytest.raises(ValueError):
            protocol.pause_payload((bad,) * 6)
        with pytest.raises(ValueError):
            protocol.move_payload(bad, (0,) * 6)
        with pytest.raises(ValueError):
            protocol.move_payload(10000, (bad, 0, 0, 0, 0, 0))
        with pytest.raises(ValueError):
            protocol.lqr_config_payload(mode=bad)
        with pytest.raises(ValueError):
            protocol.lqr_config_payload(flags=bad)
        with pytest.raises(ValueError):
            protocol.vib_config_payload(shaper_mode=bad)
        with pytest.raises(ValueError):
            protocol.vib_config_payload(flags=bad)
        with pytest.raises(ValueError):
            protocol.axis_scale_config_payload(flags=bad)
        with pytest.raises(ValueError):
            protocol.axis_scale_config_payload(motor_ppr=bad)


def test_v518_q41_20_fuzz_split_diag_f41b_05_06_option1b_and_estop_bypass():
    """v518 Batch 5 / Q41-20 Protocol Codec & Security Regression Lock:
    1) 10,000 B random/adversarial noise fuzz (including fake A5 5A headers & bad CRCs) with valid frames interleaved.
    2) Split 136 B RESP_LQR_DIAG (0xB1) containing a valid 8 B ACK inside payload -> NO premature ACK decode
       on partial chunk (Q41-04 lock), exact full decode on chunk 2, plus idle_resync() recovery on truncated garbage.
    3) F41B-05: 8-thread concurrent _ensure_ext() / __getattr__ in fresh python -B subprocess (0 NameError/race).
    4) F41B-06: strict_caps=True rejects INT64_MIN, 1e30 (0 RuntimeWarning), (2,1) broadcast, and K4 > 50kHz.
    5) Option 1B Hybrid: _CORE_CONST lookups keep _EXT_DONE=False; dir(protocol) loads ext & lists full API.
    6) ROBOT_ESTOP_BYPASS=20 (1B payload) & STATUS byte56=0x8A -> firmware_version==10, estop_bypass==True.
    """
    import random
    import warnings
    import numpy as np

    # --- 1. 10,000 B adversarial noise fuzz with interleaved valid frames ---
    rng = random.Random(20260518)
    valid_specs = [
        (protocol.PING, 11, b""),
        (protocol.ACK, 22, b""),
        (protocol.ROBOT_ESTOP_BYPASS, 33, protocol.estop_bypass_payload(True)),
        (protocol.STATUS, 44, struct.pack("<IBB6i6iHB", 12345, 0x01, 0x00, *(0,) * 6, *(100,) * 6, 0x8000, 0x8A)),
        (protocol.RESP_LQR_DIAG, 55, bytes((i * 7 + 3) & 0xFF for i in range(128))),
    ]
    stream = bytearray()
    for idx_v, (vk, vs, vp) in enumerate(valid_specs):
        # 2,000 B adversarial noise per gap (10,000 B total noise) with injected fake A5 5A headers
        noise = bytearray(rng.getrandbits(8) for _ in range(2000))
        for pos in range(0, 1980, 97):
            noise[pos : pos + 6] = bytes((0xA5, 0x5A, protocol.STATUS, idx_v, 57, 0))
        stream.extend(noise)
        stream.extend(protocol.frame(vk, vs, vp))
    dec_fz = protocol.Decoder()
    got_fz: list[tuple[int, int, bytes]] = []
    cur = 0
    while cur < len(stream):
        step = rng.randint(1, 37)
        got_fz.extend(dec_fz.feed(bytes(stream[cur : cur + step])))
        cur += step
    got_fz.extend(dec_fz.feed(b"", final=True))
    assert dec_fz.bad >= 9000 and dec_fz.resync_count >= 1
    for exp in valid_specs:
        assert exp in got_fz, f"Q41-20 FUZZ FAIL: missing valid frame {exp[0]}/{exp[1]} from noisy stream!"

    # --- 2. Split 136 B RESP_LQR_DIAG containing an embedded valid 8 B ACK (Q41-04 lock) ---
    inner_ack = protocol.frame(protocol.ACK, 0x42, b"")
    assert len(inner_ack) == 8
    diag_payload = bytearray(128)
    diag_payload[16:24] = inner_ack
    diag_frame = protocol.frame(protocol.RESP_LQR_DIAG, 0x5A, bytes(diag_payload))
    assert len(diag_frame) == 136

    dec_sp = protocol.Decoder()
    # Chunk 1 contains full header + embedded valid 8 B ACK, but stops at byte 64 (< 136)
    out_p1 = dec_sp.feed(diag_frame[:64])
    assert out_p1 == [], f"Q41-04 FAIL: premature decode on split 136B frame: {out_p1!r}"
    assert dec_sp.pending_bytes() == 64
    out_p2 = dec_sp.feed(diag_frame[64:])
    assert out_p2 == [(protocol.RESP_LQR_DIAG, 0x5A, bytes(diag_payload))], (
        f"Q41-04 FAIL: split 136B RESP_LQR_DIAG corrupted: {len(out_p2)} frames"
    )
    assert dec_sp.crc_errors == 0 and dec_sp.resync_count == 0 and dec_sp.pending_bytes() == 0

    # Truncated fake 136 B header followed by a real 8 B ACK -> idle_resync() recovers the real ACK cleanly
    dec_ir = protocol.Decoder()
    fake_hdr = bytes((0xA5, 0x5A, protocol.RESP_LQR_DIAG, 0x01, 128, 0)) + b"\x00" * 10 + inner_ack
    assert dec_ir.feed(fake_hdr) == []
    assert dec_ir.pending_bytes() == len(fake_hdr)
    recovered = dec_ir.idle_resync()
    assert recovered == [(protocol.ACK, 0x42, b"")], f"Q41-04 FAIL: idle_resync() did not recover ACK: {recovered!r}"

    # --- 3. F41B-05 + Option 1B Hybrid: fresh subprocess _CORE_CONST fast-path, dir(protocol), 8-thread _ensure_ext ---
    opt1b_code = (
        f"import sys\n"
        f"sys.path.insert(0, {str(PYTHON_DIR)!r})\n"
        "from modules import protocol as pr\n"
        "assert pr.PING == 1 and pr.ESTOP_BYPASS == 20 and pr.CMD_ESTOP_BYPASS == 20 and pr.STATUS_FW_ESTOP_BYPASS_BIT == 0x80\n"
        "assert pr._EXT_DONE is False, 'Option 1B FAIL: _CORE_CONST lookup triggered _ensure_ext!'\n"
        "d = dir(pr)\n"
        "assert pr._EXT_DONE is True and len(d) >= 350\n"
        "for sym in ('ROBOT_ESTOP_BYPASS', 'pack_estop_bypass', 'pack_lqr_config', 'parse_soft_limits_resp', 'PVT_STRUCT', 'STATUS_STRUCT'):\n"
        "    assert sym in d, f'Option 1B FAIL: missing {sym} in dir(protocol)'\n"
        "print('OPT1B_OK')\n"
    )
    out_opt1b = subprocess.check_output([sys.executable, "-B", "-c", opt1b_code], text=True, timeout=15).strip()
    assert out_opt1b == "OPT1B_OK"

    f41b05_code = (
        f"import sys, threading\n"
        f"sys.path.insert(0, {str(PYTHON_DIR)!r})\n"
        "from modules import protocol as pr\n"
        "b = threading.Barrier(8)\n"
        "errs = []\n"
        "syms = ('pack_lqr_config','parse_lqr_diag','pack_vib_config','parse_vib_diag',"
        "'pack_axis_scale_config','parse_axis_scale_resp','pack_soft_limits_config','parse_soft_limits_resp')\n"
        "def w(i):\n"
        "    try:\n"
        "        b.wait(timeout=5)\n"
        "        fn = getattr(pr, syms[i])\n"
        "        assert callable(fn)\n"
        "    except Exception as e:\n"
        "        errs.append(repr(e))\n"
        "ts = [threading.Thread(target=w, args=(i,)) for i in range(8)]\n"
        "[t.start() for t in ts]\n"
        "[t.join(timeout=10) for t in ts]\n"
        "assert not errs and pr._EXT_DONE is True, f'F41B-05 FAIL: {errs}'\n"
        "print('F41B05_OK')\n"
    )
    out_f41b05 = subprocess.check_output([sys.executable, "-B", "-c", f41b05_code], text=True, timeout=15).strip()
    assert out_f41b05 == "F41B05_OK"

    # --- 4. F41B-06: strict_caps=True rejects INT64_MIN, 1e30 (0 RuntimeWarning), (2,1) broadcast, K4 > 50kHz ---
    with warnings.catch_warnings(record=True) as wrec:
        warnings.simplefilter("always", RuntimeWarning)
        # INT64_MIN in v0/dp must raise ValueError (never silently emit -32000 on K4)
        bad_int64 = [(4000, (0, 0, 0, 0, 0, 0), (0, 0, 0, -(1 << 63), 0, 0), (0,) * 6)]
        with pytest.raises(ValueError):
            protocol.pack_pvt_frames_batch(bad_int64, strict_caps=True)
        bad_arr_int64 = np.zeros((1, 19), dtype=np.int64)
        bad_arr_int64[0, 0] = 4000
        bad_arr_int64[0, 10] = -(1 << 63)
        with pytest.raises(ValueError):
            protocol.pack_pvt_frames_batch(bad_arr_int64, strict_caps=True)
        # 1e30 float overflow must raise ValueError with 0 RuntimeWarning
        bad_1e30 = np.zeros((1, 19), dtype=np.float64)
        bad_1e30[0, 0] = 4000.0
        bad_1e30[0, 4] = 1.0e30
        with pytest.raises(ValueError):
            protocol.pack_pvt_frames_batch(bad_1e30, strict_caps=True)
        # (2, 1) array must NOT broadcast silently to 6 axes
        bad_bcast = [(4000, np.ones((2, 1), dtype=np.int64), (0,) * 6, (0,) * 6)]
        with pytest.raises(ValueError):
            protocol.pack_pvt_frames_batch(bad_bcast, strict_caps=True)
        # K4 velocity 60,000 Hz > 50,000 Hz cap must raise ValueError under strict_caps=True
        bad_k4 = [(4000, (0,) * 6, (0.0, 0.0, 0.0, 60000.0, 0.0, 0.0), (0.0,) * 6)]
        with pytest.raises(ValueError):
            protocol.pack_pvt_frames_batch(bad_k4, strict_caps=True)
        with pytest.raises(ValueError):
            protocol.pack_pvt_batch_frames(bad_k4, strict_caps=True)
        with pytest.raises(ValueError):
            protocol.pack_pvt_q46_frames(bad_k4, strict_caps=True)
    rt_warns = [w for w in wrec if issubclass(w.category, RuntimeWarning)]
    assert rt_warns == [], f"F41B-06 FAIL: unexpected RuntimeWarning: {[str(w.message) for w in rt_warns]}"

    # --- 5. ROBOT_ESTOP_BYPASS=20 (1B payload), M46B-02 strict bool/0/1, M46B-05 record_size=57 & STATUS byte56=0x8A ---
    assert protocol.ROBOT_ESTOP_BYPASS == protocol.ESTOP_BYPASS == protocol.CMD_ESTOP_BYPASS == 20
    assert protocol.STATUS_FW_ESTOP_BYPASS_BIT == 0x80
    assert protocol.estop_bypass_payload(True) == b"\x01"
    assert protocol.estop_bypass_payload(False) == b"\x00"
    assert protocol.estop_bypass_payload(1) == b"\x01"
    assert protocol.estop_bypass_payload(0) == b"\x00"
    assert protocol.estop_bypass_payload(np.bool_(True)) == b"\x01"
    assert protocol.estop_bypass_payload(np.bool_(False)) == b"\x00"
    for bad_eb in ("false", "0", "1", 2, -1, 1.5, float("nan"), float("inf"), None, [1]):
        with pytest.raises(ValueError):
            protocol.estop_bypass_payload(bad_eb)
        with pytest.raises(ValueError):
            protocol.pack_estop_bypass(bad_eb, seq=1)
    for en_flag, sq in ((True, 33), (False, 34)):
        fr = protocol.pack_estop_bypass(en_flag, seq=sq)
        dec_eb = protocol.Decoder()
        pkts = dec_eb.feed(fr)
        assert pkts == [(20, sq, b"\x01" if en_flag else b"\x00")]

    st_8a_raw = struct.pack("<IBB6i6iHB", 7777, 0x01, 0x00, *(0,) * 6, *(0,) * 6, 0x8000, 0x8A)
    st_0a_raw = struct.pack("<IBB6i6iHB", 7780, 0x00, 0x40, *(0,) * 6, *(0,) * 6, 0x0000, 0x0A)
    st_8a = protocol.parse_status(st_8a_raw)
    st_0a = protocol.parse_status(st_0a_raw)
    assert st_8a["firmware_version"] == 10 and st_8a["estop_bypass"] is True and st_8a["estop_bypassed"] is True
    assert st_0a["firmware_version"] == 10 and st_0a["estop_bypass"] is False and st_0a["estop_bypassed"] is False
    # M46B-05: unpack_status_from(p56, 0, record_size=57) MUST raise ValueError (no silent 56B fallback)
    p56 = st_0a_raw[:56]
    assert len(p56) == 56
    assert protocol.unpack_status_from(p56, 0, record_size=56)["firmware_version"] == 0
    with pytest.raises(ValueError):
        protocol.unpack_status_from(p56, 0, record_size=57)
    with pytest.raises(ValueError):
        protocol.unpack_status_from(st_0a_raw, 0, record_size=58)
    batch_st = protocol.parse_status_batch(st_8a_raw + st_0a_raw, as_arrays=False)
    assert len(batch_st) == 2
    assert batch_st[0]["firmware_version"] == 10 and batch_st[0]["estop_bypass"] is True
    assert batch_st[1]["firmware_version"] == 10 and batch_st[1]["estop_bypass"] is False





