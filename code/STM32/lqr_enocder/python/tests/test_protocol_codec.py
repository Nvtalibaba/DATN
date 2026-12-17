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
# Helpers
# ---------------------------------------------------------------------------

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
    hdr = _read_text(APP_VERSION_H_PATH)
    m = re.search(r"#\s*define\s+ROBOT_APP_VERSION\s+(\d+)[uUlL]*", hdr)
    assert m is not None, f"ROBOT_APP_VERSION macro not found in {APP_VERSION_H_PATH}"
    ver = int(m.group(1))
    assert ver >= 500, (
        f"Expected ROBOT_APP_VERSION >= 500 in robot_app_version.h, got {ver} "
        "(awaiting @FwDev v500+ upgrade)"
    )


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

    # Validation checks on 0x32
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
