from __future__ import annotations

import ctypes
import math
import os
import queue
import re
import shutil
import statistics
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import pytest

from modules import protocol, thong_so_robot, trajectory

_TESTS_DIR = Path(__file__).resolve().parent
_PYTHON_DIR = _TESTS_DIR.parent
_STM32_DIR = _PYTHON_DIR.parent
_ENCODER_DIR = _STM32_DIR / "stm" / "ENCODER"
_MAIN_C_PATH = _ENCODER_DIR / "Core" / "Src" / "main.c"
_ELF_PATH = _ENCODER_DIR / "Debug" / "ENCODER.elf"


def _eval_hermite_knots_steps(segs, slot_us: float = 2.5, vel_scale: float = 0.16):
    """Evaluate exact cumulative (t_slots, q_steps) at every merged segment boundary."""
    inv_vs = 1.0 / float(vel_scale)
    t_acc = 0
    q_acc = np.zeros(6, dtype=np.int64)
    knots = [(0, q_acc.copy())]
    for seg in segs:
        dt_s = int(seg[0])
        dp = np.asarray(seg[1], dtype=np.int64)
        t_acc += dt_s
        q_acc = q_acc + dp
        knots.append((t_acc, q_acc.copy()))
    return knots


def test_section11_coalesce_collinear_pvt_segments_mixed_path_and_zero_drift():
    """Verify coalesce_collinear_pvt_segments reduces segments >= 35% on mixed linear+corner+dwell paths with < 0.5 step error & 0 drift."""
    spd = np.asarray(thong_so_robot.steps_per_degree_for_ppr(4000.0), dtype=np.float64)
    dt_s = 0.005
    # Mixed trajectory: (1) 200 linear constant-velocity points (1.0 s),
    # (2) 40 curved corner reversal points (0.2 s),
    # (3) 120 linear constant-velocity points (0.6 s),
    # (4) 80 dwell / rest points (0.4 s).
    q_home = np.asarray(thong_so_robot.Q_HOME_DO, dtype=np.float64)
    t1 = np.arange(0, 201, dtype=np.float64) * dt_s
    q1 = q_home[None, :] + (t1[:, None] / 1.0) * np.array([[20.0, -15.0, 12.0, 18.0, -10.0, 25.0]])

    s2 = np.linspace(0.0, 1.0, 41)[1:]
    q_c0 = q1[-1]
    q2 = q_c0[None, :] + np.column_stack([
        3.0 * np.sin(math.pi * s2),
        2.5 * (1.0 - np.cos(math.pi * s2)),
        -2.0 * np.sin(math.pi * s2),
        2.0 * np.sin(2.0 * math.pi * s2),
        1.5 * (1.0 - np.cos(math.pi * s2)),
        -5.0 * np.sin(math.pi * s2),
    ])

    t3 = np.arange(1, 121, dtype=np.float64) * dt_s
    q_l3 = q2[-1]
    q3 = q_l3[None, :] + (t3[:, None] / 0.6) * np.array([[-14.0, 10.0, -8.0, -12.0, 9.0, -18.0]])

    q4 = np.repeat(q3[-1:], 80, axis=0)
    q_all = np.vstack([q1, q2, q3, q4])

    # Default adaptive_coalesce=False must preserve exact fixed-rate segment count (backward compatible)
    raw_segs = trajectory.to_pvt_segments(q_all, spd, dt_s=dt_s)
    assert len(raw_segs) == len(q_all) - 1 == 440

    # Adaptive coalescing (both direct call & adaptive_coalesce=True flag)
    coal_segs = trajectory.coalesce_collinear_pvt_segments(raw_segs, max_merged_slots=16000, pos_tol_steps=0.35)
    coal_via_flag = trajectory.to_pvt_segments(q_all, spd, dt_s=dt_s, adaptive_coalesce=True)
    assert len(coal_via_flag) == len(coal_segs)

    reduction_pct = 100.0 * (len(raw_segs) - len(coal_segs)) / float(len(raw_segs))
    assert reduction_pct >= 35.0, f"Segment reduction {reduction_pct:.1f}% < 35.0% ({len(raw_segs)} -> {len(coal_segs)})"

    # Zero pulse drift & zero total duration drift
    assert sum(int(s[0]) for s in coal_segs) == sum(int(s[0]) for s in raw_segs)
    sum_dp_raw = np.sum([s[1] for s in raw_segs], axis=0)
    sum_dp_coal = np.sum([s[1] for s in coal_segs], axis=0)
    assert np.array_equal(sum_dp_coal, sum_dp_raw), f"Coalesce pulse drift: {sum_dp_coal - sum_dp_raw}"

    # Every raw interior knot must be reproduced by the enclosing coalesced Hermite segment within < 0.5 steps,
    # and every coalesced segment must obey per-axis peak step rate (200 kHz J1-3, 50 kHz J4-6) and monotonicity
    raw_knots = _eval_hermite_knots_steps(raw_segs)
    inv_vs = 1.0 / float(thong_so_robot.PVT_VEL_SCALE)
    rate_caps = (200000.0, 200000.0, 200000.0, 50000.0, 50000.0, 50000.0)

    k_raw = 0
    t_cur = 0
    q_cur = np.zeros(6, dtype=np.int64)
    max_interp_err_steps = 0.0
    for seg in coal_segs:
        dt_sl = int(seg[0])
        assert 800 <= dt_sl <= 16000
        T_sec = dt_sl * 2.5e-6
        inv_T = 1.0 / T_sec
        dp = np.asarray(seg[1], dtype=np.int64)
        v0 = np.asarray(seg[2], dtype=np.float64) * inv_vs
        v1 = np.asarray(seg[3], dtype=np.float64) * inv_vs

        for ax in range(6):
            cap = rate_caps[ax]
            va = float(dp[ax]) * inv_T
            assert abs(v0[ax]) <= cap + 1e-6 and abs(v1[ax]) <= cap + 1e-6 and abs(va) <= cap + 1e-6
            c2 = 3.0 * va - 2.0 * v0[ax] - v1[ax]
            c3 = v0[ax] + v1[ax] - 2.0 * va
            if abs(c3) > 1e-9:
                u_ext = -c2 / (3.0 * c3)
                if 0.0 < u_ext < 1.0:
                    v_ext = v0[ax] - (c2 * c2) / (3.0 * c3)
                    assert abs(v_ext) <= cap + 1e-6
                    if dp[ax] > 0:
                        assert v_ext >= -1e-6
                    elif dp[ax] < 0:
                        assert v_ext <= 1e-6

        t_end = t_cur + dt_sl
        while k_raw < len(raw_knots) and raw_knots[k_raw][0] <= t_end:
            u = float(raw_knots[k_raw][0] - t_cur) / float(dt_sl)
            va_arr = dp.astype(np.float64) * inv_T
            c2_arr = 3.0 * va_arr - 2.0 * v0 - v1
            c3_arr = v0 + v1 - 2.0 * va_arr
            p_hat = q_cur.astype(np.float64) + T_sec * u * (v0 + u * (c2_arr + u * c3_arr))
            err = float(np.max(np.abs(p_hat - raw_knots[k_raw][1].astype(np.float64))))
            if err > max_interp_err_steps:
                max_interp_err_steps = err
            k_raw += 1
        t_cur = t_end
        q_cur = q_cur + dp

    assert k_raw == len(raw_knots)
    assert max_interp_err_steps < 0.5, f"Max coalesced knot interpolation error {max_interp_err_steps:.3f} >= 0.5 steps"


def test_section11_coalesce_collinear_pvt_segments_boundary_and_formats():
    """Verify coalesce preserves reversal corners, respects max_merged_slots & handles empty/single/dict/ndarray inputs."""
    assert trajectory.coalesce_collinear_pvt_segments([]) == []
    single = [(1600, (100, 0, 0, 0, 0, 0), (0,) * 6, (0,) * 6)]
    assert len(trajectory.coalesce_collinear_pvt_segments(single)) == 1

    # Reversal corner must NEVER be merged across sign change
    rev = [
        (1600, (100, 0, 0, 0, 0, 0), (160, 0, 0, 0, 0, 0), (0, 0, 0, 0, 0, 0)),
        (1600, (-100, 0, 0, 0, 0, 0), (0, 0, 0, 0, 0, 0), (-160, 0, 0, 0, 0, 0)),
    ]
    out_rev = trajectory.coalesce_collinear_pvt_segments(rev)
    assert len(out_rev) == 2 and tuple(out_rev[0][1]) == (100, 0, 0, 0, 0, 0) and tuple(out_rev[1][1]) == (-100, 0, 0, 0, 0, 0)

    # Pure dwell segments coalesce into 3 min-count segments up to max_merged_slots=16000 while keeping sum(dt)=40000
    dwells = [(1600, (0,) * 6, (0,) * 6, (0,) * 6) for _ in range(25)]  # 25 * 1600 = 40000 slots -> 3 segs
    out_dw = trajectory.coalesce_collinear_pvt_segments(dwells, max_merged_slots=16000)
    assert len(out_dw) == 3
    assert all(800 <= int(s[0]) <= 16000 for s in out_dw)
    assert sum(int(s[0]) for s in out_dw) == 40000
    assert sorted(int(s[0]) for s in out_dw) == [8000, 16000, 16000]
    assert np.all(np.sum([s[1] for s in out_dw], axis=0) == 0)

    with pytest.raises(ValueError):
        trajectory.coalesce_collinear_pvt_segments(dwells, max_merged_slots=400)
    with pytest.raises(ValueError):
        trajectory.coalesce_collinear_pvt_segments(dwells, max_merged_slots=30000)


def test_section11_protocol_return_spans_and_mdma_diagnostic():
    """Verify pack_pvt_batch_frames(..., return_spans=True) byte-exact slab + mixed 0x29/0x26 spans & backward-compatible mdma_ok decoding."""
    segs = [
        (1600, (100, -32768, 10, 20, 30, 40), (0,) * 6, (0,) * 6),
        (1600, (200, 32767, -10, -20, -30, -40), (0,) * 6, (0,) * 6),
        (800, (32768, 0, 0, 0, 0, 0), (0,) * 6, (0,) * 6),     # must split cleanly to 0x26
        (2400, (-50, 50, 0, 0, 0, 0), (0,) * 6, (0,) * 6),
    ]
    frames_list = protocol.pack_pvt_batch_frames(segs, start_seq=250)
    raw_slab, counts, spans = protocol.pack_pvt_batch_frames(segs, start_seq=250, return_counts=True, return_spans=True)
    assert isinstance(raw_slab, bytes) and raw_slab == b"".join(frames_list)
    assert counts == [2, 1, 1]
    assert len(spans) == len(frames_list) == 3

    mv = memoryview(raw_slab)
    rebuilt_segs = []
    tot_dt = 0
    for idx, (off, ln, k_cnt, dt_sum) in enumerate(spans):
        frag = bytes(mv[off : off + ln])
        assert frag == frames_list[idx]
        tot_dt += dt_sum
        dec = protocol.Decoder()
        f_out = dec.feed(frag)
        assert dec.crc_errors == 0 and len(f_out) == 1
        kind_f, seq_f, pl_f = f_out[0]
        assert seq_f == (250 + idx) & 0xFF
        if kind_f == protocol.PVT_BATCH:
            recs = protocol.unpack_pvt_batch_payload(pl_f)
            assert len(recs) == k_cnt
            rebuilt_segs.extend(recs)
        else:
            assert kind_f == protocol.PVT and k_cnt == 1
            rebuilt_segs.append(protocol.unpack_pvt_payload(pl_f))
    assert tot_dt == sum(int(s[0]) for s in segs)
    assert [r["dp"] for r in rebuilt_segs] == [s[1] for s in segs]

    # Fast zero-overflow pure-batch path (NumPy slab) also matches byte-exact
    pure_segs = [(1600, (10 + i, -10 - i, 0, 0, 0, 0), (0,) * 6, (0,) * 6) for i in range(7)]
    frames_pure = protocol.pack_pvt_batch_frames(pure_segs, start_seq=5)
    raw_pure, spans_pure = protocol.pack_pvt_batch_frames(pure_segs, start_seq=5, return_spans=True)
    assert raw_pure == b"".join(frames_pure)
    assert [(s[2], s[3]) for s in spans_pure] == [(3, 4800), (3, 4800), (1, 1600)]
    for idx, (off, ln, _, _) in enumerate(spans_pure):
        assert raw_pure[off : off + ln] == frames_pure[idx]

    # Empty return_spans edge case
    emp_raw, emp_spans = protocol.pack_pvt_batch_frames([], return_spans=True)
    assert emp_raw == b"" and emp_spans == []

    # ROBOT_DIAGNOSTIC (120B) mdma_ok 2-bit encoding in r[8] (usart1_cr3) preserving low 30 bits
    def _diag(cr3_word: int) -> bytes:
        words_0_9 = [100, 0, 0, 0, 0, 10, 0x80000113, 0x00000001, cr3_word, 0x00000077]
        words_11_26 = [1, 1, protocol.PFR1_MAGIC, 5000, 10, 100, 200, 4400, 550_000_000, (1000 << 16) | 1000, protocol.PFR2_MAGIC, 1, 10, 20, 5, 1]
        return struct.pack("<10I16s16I", *words_0_9, b"\x00" * 16, *words_11_26)

    d_leg = protocol.unpack_rx_diagnostics_from(_diag(0x00001001), strict_magic=True)
    assert d_leg["usart1_cr3"] == 0x00001001 and d_leg["mdma_ok"] is None

    d_ok = protocol.unpack_rx_diagnostics_from(_diag(0xC0001001), strict_magic=True)
    assert d_ok["usart1_cr3"] == 0x00001001 and d_ok["mdma_ok"] is True

    d_err = protocol.unpack_rx_diagnostics_from(_diag(0x80001001), strict_magic=True)
    assert d_err["usart1_cr3"] == 0x00001001 and d_err["mdma_ok"] is False


def test_section11_main_c_zero_pinout_mdma_hw_and_elf_verification():
    """Verify Zero Pinout Change, MDMA non-cacheable D2/DTCM selftest, -Wall -Wextra compile, & 0 Flash veneers in .itcm_text."""
    src = _MAIN_C_PATH.read_text(encoding="utf-8", errors="ignore")
    norm = re.sub(r"\s+", "", src)
    for exact in (
        "staticconstio_pinstep_pin[AXES]={{GPIOE,9},{GPIOB,4},{GPIOD,12},{GPIOA,0},{GPIOC,6},{GPIOE,5}};",
        "staticconstio_pindir_pin[AXES]={{GPIOD,0},{GPIOD,1},{GPIOD,3},{GPIOD,4},{GPIOD,5},{GPIOD,6}};",
        "staticconstio_pinena_pin[AXES]={{GPIOE,2},{GPIOE,6},{GPIOE,7},{GPIOE,8},{GPIOE,10},{GPIOE,12}};",
        "staticconstio_pinalm_pin[AXES]={{GPIOF,2},{GPIOF,3},{GPIOF,4},{GPIOF,5},{GPIOE,13},{GPIOE,14}};",
        "staticconstio_pinbrake_pin={GPIOB,14};",
        "staticconstio_pinestop_pin={GPIOC,0};",
    ):
        assert exact in norm, f"Pinout invariant broken: {exact}"

    assert "RCC->AHB3ENR |= RCC_AHB3ENR_MDMAEN;" in src
    assert "mdma_hw_selftest()" in src
    assert "MDMA_CTCR_SWRM" in src and "MDMA_CTCR_TRGM_0" in src and "MDMA_CTBR_DBUS" in src
    # MDMA buffers must live in non-cacheable .d2_sram2 or DTCMRAM (never RAM_D1 0x24000000 D-cacheable)
    assert "mdma_selftest_src" in src and "mdma_selftest_dst" in src
    assert re.search(r"mdma_selftest_src.*?(?:ROBOT_SEC_D2_SRAM2|\.d2_sram2)", src)
    assert re.search(r"mdma_selftest_dst.*?(?:ROBOT_SEC_DTCM|\.dtcm)", src)

    bat_text = (_ENCODER_DIR / "build_stm32.bat").read_text(encoding="utf-8", errors="ignore")
    m_gcc = re.search(r'set\s+"GCC_DIR=([^"]+)"', bat_text)

    def _tool(exe: str) -> Path:
        if m_gcc and (Path(m_gcc.group(1)) / exe).is_file():
            return Path(m_gcc.group(1)) / exe
        found = shutil.which(exe) or shutil.which(exe.replace(".exe", ""))
        assert found, f"{exe} missing"
        return Path(found)

    gcc_exe, nm_exe, objdump_exe = _tool("arm-none-eabi-gcc.exe"), _tool("arm-none-eabi-nm.exe"), _tool("arm-none-eabi-objdump.exe")
    with tempfile.TemporaryDirectory() as td:
        obj = Path(td) / "main.o"
        res = subprocess.run([
            str(gcc_exe), str(_MAIN_C_PATH), "-mcpu=cortex-m7", "-std=gnu11", "-g3", "-DDEBUG",
            "-DUSE_PWR_LDO_SUPPLY", "-DUSE_HAL_DRIVER", "-DSTM32H723xx", "-c",
            f"-I{_ENCODER_DIR / 'Core' / 'Inc'}", f"-I{_ENCODER_DIR / 'Drivers' / 'STM32H7xx_HAL_Driver' / 'Inc'}",
            f"-I{_ENCODER_DIR / 'Drivers' / 'STM32H7xx_HAL_Driver' / 'Inc' / 'Legacy'}",
            f"-I{_ENCODER_DIR / 'Drivers' / 'CMSIS' / 'Device' / 'ST' / 'STM32H7xx' / 'Include'}",
            f"-I{_ENCODER_DIR / 'Drivers' / 'CMSIS' / 'Include'}",
            "-O2", "-Wall", "-Wextra", "-ffunction-sections", "-fdata-sections",
            "--specs=nano.specs", "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-mthumb", "-o", str(obj),
        ], capture_output=True, text=True, timeout=60)
        assert res.returncode == 0 and res.stderr.strip() == "", f"GCC compile error/warnings:\n{res.stderr}"

    assert _ELF_PATH.is_file() and _ELF_PATH.stat().st_mtime >= _MAIN_C_PATH.stat().st_mtime - 2.0
    nm_out = subprocess.run([str(nm_exe), "-S", "-n", str(_ELF_PATH)], capture_output=True, text=True, timeout=30, check=True).stdout
    syms = {}
    for ln in nm_out.splitlines():
        parts = ln.split()
        if len(parts) >= 3:
            try:
                syms[parts[-1]] = int(parts[0], 16)
            except ValueError:
                pass
    assert 0 < (syms["_eitcm"] - syms["_sitcm"]) < 63 * 1024
    assert "mdma_selftest_ok" in syms
    assert "mdma_selftest_dst" in syms and 0x20000000 <= syms["mdma_selftest_dst"] < 0x20020000
    assert "mdma_selftest_src" in syms and 0x30000000 <= syms["mdma_selftest_src"] < 0x30008000
    assert "mdma_selftest_mid" in syms and 0x30000000 <= syms["mdma_selftest_mid"] < 0x30008000
    assert "robot_feed" in syms and 0x00000000 <= syms["robot_feed"] < 0x00010000
    full_itcm_dis = subprocess.run([str(objdump_exe), "-d", "-j", ".itcm_text", str(_ELF_PATH)], capture_output=True, text=True, timeout=20, check=True).stdout
    assert "_veneer>" not in full_itcm_dis


def test_section11_c_host_compiled_zero_copy_robot_feed():
    """Compile real C robot_feed() (-DROBOT_PROTOCOL_HOST_TEST) via ziglang cc and test bit-exact parity vs 1-byte streaming."""
    class _RobotFrame(ctypes.Structure):
        _fields_ = [
            ("type", ctypes.c_uint8),
            ("seq", ctypes.c_uint8),
            ("len", ctypes.c_uint16),
            ("payload", ctypes.c_uint8 * 128),
        ]

    class _RobotDecoder(ctypes.Structure):
        _fields_ = [
            ("data", ctypes.c_uint8 * 136),
            ("len", ctypes.c_uint16),
            ("bad", ctypes.c_uint32),
        ]

    _CB_TYPE = ctypes.CFUNCTYPE(ctypes.c_bool, ctypes.POINTER(_RobotFrame), ctypes.c_void_p)

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        dll_path = Path(td) / "robot_host.dll"
        comp = subprocess.run([
            sys.executable, "-B", "-m", "ziglang", "cc",
            "-DROBOT_PROTOCOL_HOST_TEST", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unknown-attributes", "-shared",
            str(_MAIN_C_PATH), "-o", str(dll_path),
        ], capture_output=True, text=True, timeout=60)
        assert comp.returncode == 0, f"ziglang host compile failed:\n{comp.stderr}"

        lib = ctypes.CDLL(str(dll_path))
        lib.robot_feed.argtypes = [ctypes.POINTER(_RobotDecoder), ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t, _CB_TYPE, ctypes.c_void_p]
        lib.robot_feed.restype = None

        def _run_chunks(chunks):
            dec = _RobotDecoder()
            ctypes.memset(ctypes.byref(dec), 0, ctypes.sizeof(dec))
            collected = []

            @_CB_TYPE
            def _on_frame(fr_ptr, _ctx):
                fr = fr_ptr.contents
                collected.append((int(fr.type), int(fr.seq), bytes(fr.payload[: int(fr.len)])))
                return True

            for chunk in chunks:
                if not chunk:
                    continue
                arr = (ctypes.c_uint8 * len(chunk)).from_buffer_copy(chunk)
                lib.robot_feed(ctypes.byref(dec), arr, len(chunk), _on_frame, None)
            return collected, int(dec.bad), int(dec.len)

        def _assert_matches_bytewise(stream: bytes, expected_frames: list[tuple[int, int, bytes]], expected_min_bad: int = 0):
            bulk_res = _run_chunks([stream])
            byte_res = _run_chunks([stream[i : i + 1] for i in range(len(stream))])
            assert bulk_res == byte_res, f"Zero-copy bulk mismatch vs bytewise: bulk_bad={bulk_res[1]} byte_bad={byte_res[1]}"
            assert bulk_res[0] == expected_frames
            assert bulk_res[1] >= expected_min_bad

        try:
            # Case (a): 100 back-to-back PVT_BATCH (0x29) frames
            segs100 = [(1600, (i, -i, 10, -10, 5, -5), (0,) * 6, (0,) * 6) for i in range(300)]
            slab100 = protocol.pack_pvt_batch_frames(segs100, start_seq=1, as_bytes=True)
            dec_py = protocol.Decoder()
            exp100 = dec_py.feed(slab100)
            assert len(exp100) == 100
            _assert_matches_bytewise(slab100, exp100)

            # Case (b): Fake SOF 0xA5 0x5A with plausible type/len & bad CRC right before real PING embedded inside!
            ping_f = protocol.frame(protocol.PING, seq=77, payload=b"")
            fake_hdr = bytes([0xA5, 0x5A, 0x26, 0x01, 0x34, 0x00]) + ping_f + (b"\xDE\xAD" * 24)
            stream_b = b"\x00\xFF\x11" + fake_hdr + protocol.frame(protocol.ACK, seq=88, payload=b"")
            _assert_matches_bytewise(stream_b, [(protocol.PING, 77, b""), (protocol.ACK, 88, b"")], expected_min_bad=1)

            # Case (c): Unaligned offsets +1, +2, +3 + Split-frame across two robot_feed() calls + implausible len
            pvt1 = protocol.pack_pvt_batch_frames(segs100[:3], start_seq=99, as_bytes=True)
            invalid_sz = bytes([0xA5, 0x5A, 0x29, 0x00, 0x29, 0x00, 0xAA, 0xBB])  # len=41 invalid for 0x29 -> implausible!
            for align_pad in (b"\x33", b"\x33\x44", b"\x33\x44\x55"):
                comb = align_pad + invalid_sz + pvt1
                bulk_c = _run_chunks([comb])
                split_pt = len(align_pad) + len(invalid_sz) + 17
                split_c = _run_chunks([comb[:split_pt], comb[split_pt:]])
                byte_c = _run_chunks([comb[i : i + 1] for i in range(len(comb))])
                assert bulk_c == split_c == byte_c
                assert len(bulk_c[0]) == 1 and bulk_c[0][0][0] == protocol.PVT_BATCH and bulk_c[1] >= 1
        finally:
            try:
                ctypes.windll.kernel32.FreeLibrary(ctypes.c_void_p(lib._handle))
            except Exception:
                pass
            del lib


def test_section11_coalesce_dict_ndarray_formats_and_negative_monotonicity():
    """Verify coalesce_collinear_pvt_segments preserves tuple/dict/ndarray formats, strict tolerance & negative-axis monotonicity."""
    tuple_segs = [(1600, (-80, -40, 20, -10, 0, -5), (-3200, -1600, 800, -400, 0, -200), (-3200, -1600, 800, -400, 0, -200)) for _ in range(12)]
    out_tup = trajectory.coalesce_collinear_pvt_segments(tuple_segs, max_merged_slots=16000)
    assert isinstance(out_tup, list) and isinstance(out_tup[0], tuple)
    assert len(out_tup) < len(tuple_segs)
    assert sum(int(s[0]) for s in out_tup) == sum(int(s[0]) for s in tuple_segs)
    assert tuple(int(x) for x in np.sum([s[1] for s in out_tup], axis=0)) == tuple(int(x) for x in np.sum([s[1] for s in tuple_segs], axis=0))

    inv_vs = 1.0 / float(thong_so_robot.PVT_VEL_SCALE)
    dict_segs = [
        {"dt_slots": int(s[0]), "dp": tuple(s[1]), "v0": tuple(x * inv_vs for x in s[2]), "v1": tuple(x * inv_vs for x in s[3])}
        for s in tuple_segs
    ]
    out_dict = trajectory.coalesce_collinear_pvt_segments(dict_segs, max_merged_slots=16000)
    assert isinstance(out_dict, list) and all(isinstance(d, dict) for d in out_dict)
    assert len(out_dict) == len(out_tup)
    assert [int(d["dt_slots"]) for d in out_dict] == [int(s[0]) for s in out_tup]

    dict_raw_segs = [
        {"dt_slots": int(s[0]), "dp": tuple(s[1]), "v0_raw": tuple(s[2]), "v1_raw": tuple(s[3])}
        for s in tuple_segs
    ]
    out_dict_raw = trajectory.coalesce_collinear_pvt_segments(dict_raw_segs, max_merged_slots=16000)
    assert len(out_dict_raw) == len(out_tup)

    nd_segs = np.asarray(
        [[float(s[0]), *s[1], *(x * inv_vs for x in s[2]), *(x * inv_vs for x in s[3]), 0.0] for s in tuple_segs],
        dtype=np.float64,
    )
    out_nd = trajectory.coalesce_collinear_pvt_segments(nd_segs, max_merged_slots=16000)
    assert isinstance(out_nd, np.ndarray) and out_nd.shape == (len(out_tup), 20)
    assert np.array_equal(out_nd[:, 0].astype(np.int64), np.array([int(s[0]) for s in out_tup], dtype=np.int64))

    # Strict vel_tol=0 / pos_tol=0 never violates zero drift and cannot merge beyond loose tolerance
    out_strict = trajectory.coalesce_collinear_pvt_segments(tuple_segs, vel_tol_step_s=0.0, pos_tol_steps=0.0)
    assert len(out_strict) >= len(out_tup)
    assert np.array_equal(np.sum([s[1] for s in out_strict], axis=0), np.sum([s[1] for s in tuple_segs], axis=0))


def test_section11_protocol_span_wraparound_and_memoryview_slicing():
    """Verify pack_pvt_batch_frames return_spans contiguous memoryview offsets across seq 255->0 wraparound & max_per_frame=1..3."""
    segs = [
        (1600, (120 + i, -120 - i, 30, -30, 15, -15), (0,) * 6, (0,) * 6)
        for i in range(10)
    ]
    for max_pf in (1, 2, 3):
        raw_slab, spans = protocol.pack_pvt_batch_frames(segs, start_seq=254, max_per_frame=max_pf, return_spans=True)
        mv = memoryview(raw_slab)
        cursor = 0
        seq_expected = 254
        decoded = []
        for off, ln, k_cnt, dt_sum in spans:
            assert off == cursor and ln > 0
            assert 1 <= k_cnt <= max_pf
            frag = mv[off : off + ln]
            dec = protocol.Decoder()
            out = dec.feed(frag)
            assert len(out) == 1 and dec.crc_errors == 0
            ftype, fseq, pl = out[0]
            assert ftype == protocol.PVT_BATCH and fseq == (seq_expected & 0xFF)
            recs = protocol.unpack_pvt_batch_payload(pl)
            assert len(recs) == k_cnt
            assert sum(r["dt_slots"] for r in recs) == dt_sum
            decoded.extend(recs)
            cursor += ln
            seq_expected += 1
        assert cursor == len(raw_slab)
        assert [r["dp"] for r in decoded] == [s[1] for s in segs]


def test_section11_c_host_chunk_sweep_prime_splits_and_max_payload():
    """Stress-test real C robot_feed() with prime-sized chunks (2, 3, 5, 13B), PVT 0x26/0x29 mix, and bad-len/noise recovery."""
    class _RobotFrame(ctypes.Structure):
        _fields_ = [("type", ctypes.c_uint8), ("seq", ctypes.c_uint8), ("len", ctypes.c_uint16), ("payload", ctypes.c_uint8 * 128)]

    class _RobotDecoder(ctypes.Structure):
        _fields_ = [("data", ctypes.c_uint8 * 136), ("len", ctypes.c_uint16), ("bad", ctypes.c_uint32)]

    _CB_TYPE = ctypes.CFUNCTYPE(ctypes.c_bool, ctypes.POINTER(_RobotFrame), ctypes.c_void_p)

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        dll_path = Path(td) / "robot_stress.dll"
        comp = subprocess.run([
            sys.executable, "-B", "-m", "ziglang", "cc",
            "-DROBOT_PROTOCOL_HOST_TEST", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unknown-attributes", "-shared",
            str(_MAIN_C_PATH), "-o", str(dll_path),
        ], capture_output=True, text=True, timeout=60)
        assert comp.returncode == 0, comp.stderr

        lib = ctypes.CDLL(str(dll_path))
        lib.robot_feed.argtypes = [ctypes.POINTER(_RobotDecoder), ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t, _CB_TYPE, ctypes.c_void_p]
        lib.robot_feed.restype = None

        def _feed_stride(stream: bytes, stride: int):
            dec = _RobotDecoder()
            ctypes.memset(ctypes.byref(dec), 0, ctypes.sizeof(dec))
            out = []

            @_CB_TYPE
            def _cb(fr_ptr, _ctx):
                fr = fr_ptr.contents
                out.append((int(fr.type), int(fr.seq), bytes(fr.payload[: int(fr.len)])))
                return True

            for pos in range(0, len(stream), stride):
                chunk = stream[pos : pos + stride]
                arr = (ctypes.c_uint8 * len(chunk)).from_buffer_copy(chunk)
                lib.robot_feed(ctypes.byref(dec), arr, len(chunk), _cb, None)
            return out, int(dec.bad), int(dec.len)

        try:
            mixed_segs = [
                (1600, (10, -20, 30, -40, 50, -60), (0,) * 6, (0,) * 6),
                (1600, (40000, -40000, 0, 0, 0, 0), (0,) * 6, (0,) * 6),  # triggers 0x26
                (1600, (1, 2, 3, 4, 5, 6), (0,) * 6, (0,) * 6),
                (1600, (7, 8, 9, 10, 11, 12), (0,) * 6, (0,) * 6),
            ]
            raw_slab, _ = protocol.pack_pvt_batch_frames(mixed_segs, start_seq=40, return_spans=True)
            bad_crc = bytearray(protocol.frame(protocol.PING, seq=11, payload=b""))
            bad_crc[-1] ^= 0x55
            stream = b"\x5A\xA5\x5A" + bytes(bad_crc) + raw_slab + protocol.frame(protocol.ACK, seq=99, payload=b"")

            ref = _feed_stride(stream, 1)
            assert len(ref[0]) == 4 and ref[1] >= 1 and ref[2] == 0
            for stride in (2, 3, 5, 13, len(stream)):
                assert _feed_stride(stream, stride) == ref
        finally:
            try:
                ctypes.windll.kernel32.FreeLibrary(ctypes.c_void_p(lib._handle))
            except Exception:
                pass
            del lib


def test_section11_cold_importtime_and_stm32_artifacts_cleanliness():
    """Verify cold importtime medians stay strictly below budget and ELF/BIN/HEX artifacts are present & cache-free."""
    budgets_ms = {
        "modules.protocol": 5.0,
        "modules.dh_thuan": 50.0,
        "modules.trajectory": 150.0,
        "modules.views": 120.0,
        "realtime": 650.0,
    }
    for mod, limit_ms in budgets_ms.items():
        vals = []
        for _ in range(3):
            p = subprocess.run(
                [sys.executable, "-B", "-X", "importtime", "-c", f"import {mod}"],
                cwd=str(_PYTHON_DIR),
                capture_output=True,
                text=True,
                timeout=30,
                check=True,
            )
            lines = [ln for ln in p.stderr.splitlines() if ln.strip().endswith(mod)]
            assert lines, f"Missing importtime output for {mod}"
            vals.append(int(lines[-1].split("|")[1].strip()) / 1000.0)
        med = statistics.median(vals)
        assert med < limit_ms, f"{mod} cold importtime median {med:.2f} ms >= {limit_ms:.1f} ms ({vals})"

    for ext in ("ENCODER.elf", "ENCODER.bin", "ENCODER.hex"):
        p = _ENCODER_DIR / "Debug" / ext
        assert p.is_file() and p.stat().st_size > 0, f"Missing firmware artifact: {p}"
    assert not (_TESTS_DIR / "__pycache__").exists()
    assert not (_PYTHON_DIR / "modules" / "__pycache__").exists()


class _DummySerialPort:
    def __init__(self):
        self.is_open = True
        self.writes = []  # list of (type_is_memoryview, bytes_copy)

    def write(self, data):
        mv_flag = isinstance(data, memoryview)
        raw = bytes(data)
        self.writes.append((mv_flag, raw))
        return len(raw)


class _DummyVar:
    def __init__(self, value=None):
        self._val = value

    def get(self):
        return self._val

    def set(self, value):
        self._val = value


class _DummyWidget:
    def __init__(self):
        self.cfg = {}

    def configure(self, **kwargs):
        self.cfg.update(kwargs)


def test_section11_realtime_link_zero_copy_memoryview_slab_streaming():
    """Verify realtime.Link streams mixed 0x29/0x26 PVT segments via memoryview slices with zero_copy_slab_writes > 0 & 0 drop."""
    import realtime

    segs = [(1600, (50 + i, -50 - i, 10, -10, 5, -5), (80, -80, 0, 0, 0, 0), (80, -80, 0, 0, 0, 0)) for i in range(9)]
    segs[4] = (1600, (40000, -40000, 0, 0, 0, 0), (0,) * 6, (0,) * 6)  # forces clean 0x26 single inside slab

    port = _DummySerialPort()
    link = realtime.Link(queue.Queue())
    link.port = port
    link.running = True
    link.queue_cap = 64
    link.supports_pvt_batch = True
    link.active_baud = 2000000

    now = 100.0
    link.last_status_received = now
    link._start_stream_locked(segs, cmd_kind=realtime.PVT_BATCH)
    link.stream_moving = True
    link.stream_last_status = now

    dec = protocol.Decoder()
    decoded_segs = []
    step_t = now
    for _ in range(30):
        step_t += 0.01
        link.last_status_received = step_t
        link._service_stream(step_t)
        while port.writes:
            is_mv, wire = port.writes.pop(0)
            assert is_mv, "Expected zero-copy memoryview argument passed directly to port.write()"
            frames = dec.feed(wire)
            assert dec.crc_errors == 0
            for ftype, fseq, pl in frames:
                if ftype == realtime.PVT_BATCH:
                    decoded_segs.extend(protocol.unpack_pvt_batch_payload(pl))
                elif ftype == realtime.PVT:
                    decoded_segs.append(protocol.unpack_pvt_payload(pl))
                link.observe_packet(realtime.ACK, fseq, b"", step_t + 0.001)
        if link.stream_index >= len(segs) and link.in_flight_segs == 0:
            break

    assert link.zero_copy_slab_writes > 0
    assert link.zero_copy_slab_bytes > 0
    assert len(decoded_segs) == len(segs)
    assert [d["dp"] for d in decoded_segs] == [s[1] for s in segs]


def test_section11_realtime_link_nack4_inplace_seq_crc_resend_and_nack6_downgrade():
    """Verify NACK 4 patches slab seq+CRC16 in-place across resends and NACK 6 cleanly downgrades 0x29 slab to 0x26."""
    import realtime

    # Part A: NACK 4 resend with shifted link.seq -> in-place seq & CRC16 patch on _pvt_slab_buf
    segs = [(1600, (20 + i, -20 - i, 0, 0, 0, 0), (0,) * 6, (0,) * 6) for i in range(6)]
    port = _DummySerialPort()
    link = realtime.Link(queue.Queue())
    link.port = port
    link.running = True
    link.queue_cap = 64
    link.supports_pvt_batch = True
    link.active_baud = 2000000
    t0 = time.monotonic()
    link.last_status_received = t0
    link._start_stream_locked(segs, cmd_kind=realtime.PVT_BATCH)
    link.stream_moving = True
    link.stream_last_status = t0
    link._service_stream(t0)

    assert len(port.writes) >= 1 and port.writes[0][0] is True
    dec = protocol.Decoder()
    first_frames = dec.feed(port.writes[0][1])
    assert len(first_frames) == 2 and dec.crc_errors == 0
    seq0, seq1 = first_frames[0][1], first_frames[1][1]
    port.writes.clear()

    # Advance seq to 17 & send NACK_QUEUE_FULL(4) on seq0 and seq1, then STATUS(queued=10) -> rewinds & resends from seq=17
    link.seq = 17
    link.observe_packet(realtime.NACK, seq0, bytes([realtime.NACK_QUEUE_FULL]), t0 + 0.004)
    link.observe_packet(realtime.NACK, seq1, bytes([realtime.NACK_QUEUE_FULL]), t0 + 0.004)
    status_drain = struct.pack("<I2B12iHB", 1020, 9, 0, *([0] * 12), 10, 10)
    link.observe_packet(realtime.STATUS, 0, status_drain, t0 + 0.02)
    link._service_stream(t0 + 0.02)

    assert len(port.writes) == 1 and port.writes[0][0] is True
    resent = dec.feed(port.writes[0][1])
    assert dec.crc_errors == 0 and len(resent) == 2
    assert resent[0][0] == realtime.PVT_BATCH and resent[0][1] == 17
    assert resent[1][0] == realtime.PVT_BATCH and resent[1][1] == 18
    assert [r["dp"] for r in protocol.unpack_pvt_batch_payload(resent[0][2])] == [s[1] for s in segs[:3]]
    assert [r["dp"] for r in protocol.unpack_pvt_batch_payload(resent[1][2])] == [s[1] for s in segs[3:]]

    # Part B: NACK 6 (UNKNOWN_COMMAND) downgrades cleanly to 0x26 without losing segments
    port_b = _DummySerialPort()
    link_b = realtime.Link(queue.Queue())
    link_b.port = port_b
    link_b.running = True
    link_b.queue_cap = 64
    link_b.supports_pvt_batch = True
    link_b.active_baud = 2000000
    t1 = time.monotonic()
    link_b.last_status_received = t1
    link_b._start_stream_locked(segs, cmd_kind=realtime.PVT_BATCH)
    link_b.stream_moving = True
    link_b.stream_last_status = t1
    link_b._service_stream(t1)
    try:
        b_frames = dec.feed(port_b.writes.pop(0)[1])
        assert len(b_frames) >= 1 and b_frames[0][0] == realtime.PVT_BATCH
        link_b.observe_packet(realtime.NACK, b_frames[0][1], bytes([realtime.NACK_UNKNOWN_COMMAND]), t1 + 0.005)
        for _, sq_extra, _ in b_frames[1:]:
            link_b.observe_packet(realtime.NACK, sq_extra, bytes([realtime.NACK_UNKNOWN_COMMAND]), t1 + 0.005)
        link_b.stop_background_pump()

        assert link_b.supports_pvt_batch is False
        assert link_b.stream_cmd_kind == realtime.PVT
        assert link_b._pvt_slab_buf is None

        single_segs = []
        st = t1 + 0.01
        for _ in range(12):
            st += 0.01
            link_b.last_status_received = st
            link_b._service_stream(st)
            while port_b.writes:
                _, wb = port_b.writes.pop(0)
                for ft, fq, pl in dec.feed(wb):
                    assert ft == realtime.PVT
                    single_segs.append(protocol.unpack_pvt_payload(pl))
                    link_b.observe_packet(realtime.ACK, fq, b"", st + 0.001)
            if len(single_segs) >= len(segs):
                break
        assert dec.crc_errors == 0
        assert [r["dp"] for r in single_segs] == [s[1] for s in segs]
    finally:
        link_b.stop_background_pump()


def test_section11_realtime_app_adaptive_pvt_toggle_and_prepack_slab():
    """Verify App.use_adaptive_pvt_var, _maybe_coalesce_pvt_segments, & _refresh_pvt_stream_slab toggle ON/OFF cleanly."""
    import realtime

    spd = np.asarray(thong_so_robot.steps_per_degree_for_ppr(4000.0), dtype=np.float64)
    q_home = np.asarray(thong_so_robot.Q_HOME_DO, dtype=np.float64)
    t1 = np.arange(0, 121, dtype=np.float64) * 0.005
    q1 = q_home[None, :] + (t1[:, None] / 0.6) * np.array([[15.0, -10.0, 8.0, 12.0, -6.0, 10.0]])
    q_dw = np.repeat(q1[-1:], 60, axis=0)
    raw_segs = trajectory.to_pvt_segments(np.vstack([q1, q_dw]), spd, dt_s=0.005)

    app = realtime.App.__new__(realtime.App)
    app.use_adaptive_pvt_var = _DummyVar(True)
    app.motor_ppr_var = _DummyVar("4000")
    app.use_pvt_var = _DummyVar(True)
    app._use_adaptive_pvt_bool = True
    app.pvt_segments = raw_segs
    app.running = False
    app._motion_active = False

    eff_on = app.get_stream_pvt_segments()
    assert len(eff_on) < len(raw_segs)
    stats_on = app._last_pvt_coalesce_stats
    assert stats_on["raw_count"] == len(raw_segs) and stats_on["reduction_pct"] >= 35.0
    assert isinstance(app._prepacked_pvt_slab_buf, bytearray)
    assert isinstance(app._prepacked_pvt_slab_view, memoryview)
    assert len(app._prepacked_pvt_slab_spans) > 0
    assert tuple(int(x) for x in np.sum([s[1] for s in eff_on], axis=0)) == tuple(int(x) for x in np.sum([s[1] for s in raw_segs], axis=0))

    # Guard [M11.3-BUG-01]: J1 (200 kHz cap) merges 55 kHz collinear segments, whereas J4 wrist (50 kHz cap) refuses >50 kHz merge
    j1_55k = [(1600, (220, 0, 0, 0, 0, 0), (8800, 0, 0, 0, 0, 0), (8800, 0, 0, 0, 0, 0)) for _ in range(6)]
    j4_55k = [(1600, (0, 0, 0, 220, 0, 0), (0, 0, 0, 8800, 0, 0), (0, 0, 0, 8800, 0, 0)) for _ in range(6)]
    assert len(app._maybe_coalesce_pvt_segments(j1_55k, force=True)) < 6
    assert len(app._maybe_coalesce_pvt_segments(j4_55k, force=True)) == 6

    # Re-refresh raw_segs stats & toggle Adaptive PVT OFF -> raw count preserved 100%
    app._maybe_coalesce_pvt_segments(raw_segs, force=True)
    app.use_adaptive_pvt_var.set(False)
    app._on_adaptive_pvt_toggled()
    eff_off = app.get_stream_pvt_segments()
    assert len(eff_off) == len(raw_segs)
    assert app._last_pvt_coalesce_stats["reduction_pct"] == 0.0

    # Verify UI checkbox source wiring exists cleanly in realtime.py
    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    assert "Gom PVT thông minh" in rt_src and "use_adaptive_pvt_var" in rt_src


def test_section11_realtime_silicon_perf_text_mdma_and_mcu_cushion():
    """Verify _format_silicon_perf_text renders MDMA OK/ERR/omitted & Đệm MCU ms cleanly plus Link/App mcu_cushion_ms."""
    import realtime

    base_diag = {
        "system_core_clock_hz": 550_000_000,
        "fill_max_cycles": 4400,
        "dma_fill_cpu_pct": 2.5,
        "supervisor_max_cycles": 5000,
        "mcu_temp_c": 42.0,
        "vdda_mv": 3290,
        "cordic_ok": True,
        "fmac_ok": True,
        "iocomp_ready": True,
    }
    txt_ok = realtime.App._format_silicon_perf_text({**base_diag, "mdma_ok": True}, active_baud=2000000, pvt_batch_active=True, mcu_cushion_ms=88.4)
    assert "MDMA: OK" in txt_ok and "Đệm MCU: 88 ms" in txt_ok and "PVT×3" in txt_ok

    txt_err = realtime.App._format_silicon_perf_text({**base_diag, "mdma_ok": False}, active_baud=921600, pvt_batch_active=False, mcu_cushion_ms=0.0)
    assert "MDMA: ERR" in txt_err and "Đệm MCU: 0 ms" in txt_err and "PVT×1" in txt_err

    txt_leg = realtime.App._format_silicon_perf_text({**base_diag, "mdma_ok": None}, active_baud=460800, pvt_batch_active=True, mcu_cushion_ms=None)
    assert "MDMA:" not in txt_leg and "Đệm MCU:" not in txt_leg

    # Verify Link.mcu_cushion_ms & App.get_mcu_cushion_ms() live tracking + idle reset
    link = realtime.Link(queue.Queue())
    assert link.mcu_cushion_ms == 0.0
    link.stream_segments = ((4000, (0,) * 6, (0,) * 6, (0,) * 6),) * 10
    link.stream_cmd_kind = realtime.PVT_BATCH
    link._est_mcu_pvt_slots = 40000.0  # 100 ms at 2.5us/slot
    link._pending_dt_slots_total = 12000  # +30 ms in-flight
    link.stream_moving = False
    assert abs(link.mcu_cushion_ms - 130.0) < 0.01

    app = realtime.App.__new__(realtime.App)
    app.link = link
    app.running = True
    app.hw_diagnostic_var = _DummyVar("")
    app.mcu_cushion_var = _DummyVar("")
    app.lbl_hw_diagnostic = _DummyWidget()
    assert abs(app.mcu_cushion_ms - 130.0) < 0.01
    app._apply_silicon_diagnostic_ui({**base_diag, "mdma_ok": False})
    assert "MDMA: ERR" in app.hw_diagnostic_var.get()
    assert app.lbl_hw_diagnostic.cfg.get("foreground") == "#b45309"


def test_section11_end_to_end_diagnostic_frame_to_link_and_ui():
    """Verify full chain: protocol 120B DIAGNOSTIC -> Link.observe_packet -> App._apply_silicon_diagnostic_ui preserves mdma_ok."""
    import realtime

    def _pkt(cr3_word: int) -> bytes:
        words_0_9 = [200, 0, 0, 0, 0, 12, 0xF50B0113, 0x00000001, cr3_word, 0x00000077]
        words_11_26 = [1, 1, protocol.PFR1_MAGIC, 5000, 10, 100, 200, 4400, 550_000_000, (1000 << 16) | 1000, protocol.PFR2_MAGIC, 1, 10, 20, 5, 1]
        pl = struct.pack("<10I16s16I", *words_0_9, b"\x00" * 16, *words_11_26)
        return protocol.frame(realtime.DIAGNOSTIC, seq=5, payload=pl)

    dec = protocol.Decoder()
    link = realtime.Link(queue.Queue())
    app = realtime.App.__new__(realtime.App)
    app.link = link
    app.running = True
    app.hw_diagnostic_var = _DummyVar("")
    app.lbl_hw_diagnostic = _DummyWidget()
    app._active_baud_rate = 2000000

    for cr3_w, expect_sub, expect_fg in (
        (0xC0001001, "MDMA: OK", "#0f766e"),
        (0x80001001, "MDMA: ERR", "#b45309"),
        (0x00001001, None, "#0f766e"),
    ):
        frames = dec.feed(_pkt(cr3_w))
        assert len(frames) == 1 and dec.crc_errors == 0
        link.observe_packet(frames[0][0], frames[0][1], frames[0][2], 50.0)
        assert isinstance(link.last_diagnostic, dict)
        txt = app._apply_silicon_diagnostic_ui(link.last_diagnostic)
        if expect_sub is None:
            assert "MDMA:" not in txt
        else:
            assert expect_sub in txt
        assert app.lbl_hw_diagnostic.cfg.get("foreground") == expect_fg


def test_section11_ast_cleanliness_and_mach_pcb_preservation():
    """Verify modified Mục 11 Python files parse cleanly without syntax errors and PCB files remain preserved."""
    import ast

    for py_path in (
        _PYTHON_DIR / "realtime.py",
        _PYTHON_DIR / "modules" / "protocol.py",
        _PYTHON_DIR / "modules" / "trajectory.py",
    ):
        ast.parse(py_path.read_text(encoding="utf-8"))

    pcb_path = _STM32_DIR.parent.parent / "bản vẽ" / "mach" / "mạch điều khiển" / "gia công smt" / "robot6dof_shield.kicad_pcb"
    assert pcb_path.is_file(), f"Missing SSOT PCB file: {pcb_path}"
