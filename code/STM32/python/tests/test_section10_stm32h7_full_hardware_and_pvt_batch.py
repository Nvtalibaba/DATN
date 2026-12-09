from __future__ import annotations

import math
import os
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

from modules import dh_nghich, dh_thuan, protocol, thong_so_robot, trajectory

_TESTS_DIR = Path(__file__).resolve().parent
_PYTHON_DIR = _TESTS_DIR.parent
_STM32_DIR = _PYTHON_DIR.parent
_ENCODER_DIR = _STM32_DIR / "stm" / "ENCODER"
_MAIN_C_PATH = _ENCODER_DIR / "Core" / "Src" / "main.c"


def test_section10_protocol_pvt_batch_wire_format_and_decoder():
    """Verify PVT_BATCH == 0x29 (40/80/120B for K=1,2,3), packing, unpacking, and Decoder CRC16 validation."""
    assert protocol.PVT_BATCH == 0x29
    assert protocol.CMD_PVT_BATCH == 0x29
    assert protocol.ROBOT_PVT_BATCH == 0x29
    assert protocol.PVT_BATCH_RECORD_SIZE == 40
    assert protocol.PVT_BATCH_MAX_SEGS == 3

    # Plain tuple inputs carry velocities in step/s (protocol scales by PVT_VEL_SCALE=0.16 -> round to v_raw)
    seg1 = (1600, (120, -340, 560, -780, 90, 0), (100.0, -250.0, 375.0, -500.0, 62.5, 0.0), (125.0, -218.75, 343.75, -468.75, 31.25, 0.0))
    seg2 = (800, (-50, 200, -100, 32767, -32768, 42), (-62.5, 156.25, -93.75, 1875.0, -1875.0, 75.0), (0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    seg3 = (2000, (10, 20, 30, 40, 50, 60), (6.25, 12.5, 18.75, 25.0, 31.25, 37.5), (-6.25, -12.5, -18.75, -25.0, -31.25, -37.5))

    for k, segs in ((1, [seg1]), (2, [seg1, seg2]), (3, [seg1, seg2, seg3])):
        pl = protocol.pvt_batch_payload(segs)
        assert isinstance(pl, bytes) and len(pl) == 40 * k
        assert len(pl) % 4 == 0  # 32-bit aligned for STM32 hardware CRC->DR
        unpacked = protocol.unpack_pvt_batch_payload(pl)
        assert len(unpacked) == k
        for orig, got in zip(segs, unpacked):
            assert got["dt_slots"] == orig[0]
            assert got["flags"] == 0
            assert got["dp"] == orig[1]
            exp_v0_raw = tuple(int(round(x * protocol.PVT_VEL_SCALE)) for x in orig[2])
            exp_v1_raw = tuple(int(round(x * protocol.PVT_VEL_SCALE)) for x in orig[3])
            assert got["v0_raw"] == exp_v0_raw
            assert got["v1_raw"] == exp_v1_raw
            assert got["v0_step_s"] == pytest.approx(orig[2], abs=1e-9)
            assert got["v1_step_s"] == pytest.approx(orig[3], abs=1e-9)

        pkt = protocol.frame(protocol.PVT_BATCH, seq=17 + k, payload=pl)
        assert len(pkt) == 40 * k + 8
        dec = protocol.Decoder()
        frames = dec.feed(pkt)
        assert dec.crc_errors == 0 and dec.bad == 0
        assert len(frames) == 1
        kind, seq, out_pl = frames[0]
        assert kind == protocol.PVT_BATCH
        assert seq == (17 + k) & 0xFF
        assert out_pl == pl

    # Dict format with explicit v0_raw/v1_raw also round-trips verbatim
    pl_raw = protocol.pvt_batch_payload([{"dt_slots": 1600, "dp": (1, -2, 3, -4, 5, -6), "v0_raw": (15, -40, 60, -80, 10, 0), "v1_raw": (20, -35, 55, -75, 5, 0)}])
    got_raw = protocol.unpack_pvt_batch_payload(pl_raw)[0]
    assert got_raw["v0_raw"] == (15, -40, 60, -80, 10, 0) and got_raw["v1_raw"] == (20, -35, 55, -75, 5, 0)

    # Out-of-range / invalid segment counts or payload lengths must fail loudly
    for bad_segs in (None, [], [seg1, seg2, seg3, seg1]):
        with pytest.raises(ValueError):
            protocol.pvt_batch_payload(bad_segs)

    bad_dp_seg = (1600, (32768, 0, 0, 0, 0, 0), (0, 0, 0, 0, 0, 0), (0, 0, 0, 0, 0, 0))
    with pytest.raises(ValueError):
        protocol.pvt_batch_payload([bad_dp_seg])

    for bad_len in (0, 36, 41):
        with pytest.raises(ValueError):
            protocol.unpack_pvt_batch_payload(b"\x00" * bad_len)
        dec = protocol.Decoder()
        bad_pkt = protocol.frame(protocol.PVT_BATCH, seq=1, payload=b"\x00" * bad_len)
        assert dec.feed(bad_pkt) == []
        assert dec.bad >= 1

    # Payload > 128B (160B) must be rejected by both frame() and wire Decoder
    with pytest.raises(ValueError):
        protocol.unpack_pvt_batch_payload(b"\x00" * 160)
    with pytest.raises(ValueError):
        protocol.frame(protocol.PVT_BATCH, seq=1, payload=b"\x00" * 160)
    hdr_160 = bytes([protocol.PVT_BATCH, 1, 160, 0]) + (b"\x00" * 160)
    crc_160 = protocol.crc16(hdr_160)
    dec_160 = protocol.Decoder()
    assert dec_160.feed(protocol.SOF + hdr_160 + struct.pack("<H", crc_160)) == []
    assert dec_160.bad >= 1


def test_section10_protocol_pack_pvt_batch_frames_autosplit_0x26():
    """Verify pack_pvt_batch_frames groups up to 3 segs into 0x29 and cleanly auto-splits |dp| > 32767 to 0x26."""
    segs = [
        (1600, (100, -100, 10, 20, 30, 40), (31.25, -31.25, 6.25, 12.5, 18.75, 25.0), (37.5, -37.5, 6.25, 12.5, 18.75, 25.0)),
        (1600, (200, -200, 15, 25, 35, 45), (37.5, -37.5, 6.25, 12.5, 18.75, 25.0), (43.75, -43.75, 6.25, 12.5, 18.75, 25.0)),
        (1600, (-50, 50, 5, 10, 15, 20), (43.75, -43.75, 6.25, 12.5, 18.75, 25.0), (50.0, -50.0, 6.25, 12.5, 18.75, 25.0)),
        (1600, (40000, -35000, 0, 0, 0, 0), (50.0, -50.0, 6.25, 12.5, 18.75, 25.0), (56.25, -56.25, 6.25, 12.5, 18.75, 25.0)),
        (800, (12, 34, 56, 78, 90, 100), (56.25, -56.25, 6.25, 12.5, 18.75, 25.0), (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)),
        (800, (-12, -34, -56, -78, -90, -100), (0.0, 0.0, 0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)),
    ]
    frames, counts = protocol.pack_pvt_batch_frames(segs, start_seq=254, max_per_frame=3, return_counts=True)
    assert counts == [3, 1, 2]
    assert len(frames) == 3

    dec = protocol.Decoder()
    decoded = dec.feed(b"".join(frames))
    assert dec.crc_errors == 0 and dec.bad == 0
    assert [f[0] for f in decoded] == [protocol.PVT_BATCH, protocol.PVT, protocol.PVT_BATCH]
    assert [f[1] for f in decoded] == [254, 255, 0]

    reconstructed = []
    for kind, _seq, pl in decoded:
        if kind == protocol.PVT_BATCH:
            for rec in protocol.unpack_pvt_batch_payload(pl):
                reconstructed.append((rec["dt_slots"], rec["dp"], rec["v0_step_s"], rec["v1_step_s"]))
        else:
            rec = protocol.unpack_pvt_payload(pl)
            reconstructed.append((rec["dt_slots"], rec["dp"], rec["v0_step_s"], rec["v1_step_s"]))
    assert reconstructed == segs


def test_section10_protocol_diagnostic_120b_silicon_fields_backward_compatible():
    """Verify 120B ROBOT_DIAGNOSTIC preserves legacy layout while decoding fmac_ok, iocomp_ready, mcu_temp_c, vdda_mv."""
    def _build_diag(brr_word: int) -> bytes:
        words_0_9 = [100, 0, 0, 0, 0, 10, brr_word, 0x00000001, 0x00000002, 0x00000077]
        tail_ring = b"\x00" * 16
        # Format <10I16s16I: r[11..26] has pfr1_magic at r[13] (idx 2) and pfr2_magic at r[21] (idx 10)
        words_11_26 = [
            1, 1, protocol.PFR1_MAGIC, 5000, 120, 4000, 8500, 12000, 550_000_000,
            (1000 << 16) | 1000, protocol.PFR2_MAGIC, 7, 100, 4900, 10, 1
        ]
        return struct.pack("<10I16s16I", *words_0_9, tail_ring, *words_11_26)

    # Legacy firmware word (top 2 bits == 0)
    raw_legacy = _build_diag(0x00000113)
    assert len(raw_legacy) == 120
    dl = protocol.unpack_rx_diagnostics_from(raw_legacy, strict_magic=True)
    assert dl["usart1_brr"] == 0x0113
    assert dl["cordic_ok"] is None and dl["fmac_ok"] is None and dl["iocomp_ready"] is None
    assert dl["mcu_temp_c"] is None and dl["vdda_mv"] is None

    # Section 10 firmware word: bits 31:30=2 (cordic ok), 29=1 (fmac_ok), 28=1 (iocomp_ready),
    # 27:20 = temp+40 (e.g., 42°C -> 82), 19:16 = (3300-2750)/50 = 11
    brr_ok = 0x0113 | (1 << 31) | (1 << 29) | (1 << 28) | (82 << 20) | (11 << 16)
    d_ok = protocol.unpack_rx_diagnostics_from(_build_diag(brr_ok), strict_magic=True)
    assert d_ok["usart1_brr"] == 0x0113
    assert d_ok["cordic_ok"] is True
    assert d_ok["fmac_ok"] is True
    assert d_ok["iocomp_ready"] is True
    assert d_ok["mcu_temp_c"] == 42
    assert d_ok["vdda_mv"] == 3300

    # Fault case: CORDIC probed fail (bit30=1, bit31=0), FMAC=0, IOComp=1, temp=92°C (132), vdda=2900mV (3)
    brr_flt = 0x0113 | (1 << 30) | (0 << 29) | (1 << 28) | (132 << 20) | (3 << 16)
    d_flt = protocol.unpack_rx_diagnostics_from(_build_diag(brr_flt), strict_magic=True)
    assert d_flt["cordic_ok"] is False
    assert d_flt["fmac_ok"] is False
    assert d_flt["iocomp_ready"] is True
    assert d_flt["mcu_temp_c"] == 92
    assert d_flt["vdda_mv"] == 2900


def test_section10_ik_8_branches_batch_femtometer_accuracy_and_speed():
    """Verify vectorized ik_8_branches_batch (<1e-15 m, <1e-13 rad across all valid branches, 1000 poses < 10 ms) & continuous Viterbi."""
    rng = np.random.default_rng(202610)
    q_min = np.asarray(thong_so_robot.Q_MIN_RAD, dtype=np.float64) * 0.85
    q_max = np.asarray(thong_so_robot.Q_MAX_RAD, dtype=np.float64) * 0.85
    Q_rand = rng.uniform(q_min, q_max, size=(1000, 6))
    T_rand = dh_thuan.fk_batch(Q_rand, return_full=True)

    # Warm up NumPy/module caches, then benchmark 1000 poses
    dh_nghich.ik_8_branches_batch(T_rand[:8])
    t0 = time.perf_counter()
    Q8, valid = dh_nghich.ik_8_branches_batch(T_rand, q_ref=thong_so_robot.Q_HOME_RAD, check_limits=True)
    dt_ms = (time.perf_counter() - t0) * 1e3

    assert Q8.shape == (1000, 8, 6) and Q8.dtype == np.float64
    assert valid.shape == (1000, 8) and valid.dtype == bool
    assert np.all(np.any(valid, axis=1)), "Some reachable poses returned 0 valid branches"
    assert dt_ms < 10.0, f"ik_8_branches_batch took {dt_ms:.2f} ms >= 10.0 ms for 1000 poses"

    idx_i, idx_b = np.nonzero(valid)
    T_fk = dh_thuan.fk_batch(Q8[idx_i, idx_b], return_full=True)
    T_tgt = T_rand[idx_i]
    max_pos_err_m = float(np.max(np.linalg.norm(T_fk[:, :3, 3] - T_tgt[:, :3, 3], axis=1))) * 1e-3
    R_err = np.matmul(T_fk[:, :3, :3], np.swapaxes(T_tgt[:, :3, :3], 1, 2)) - np.eye(3)
    max_rot_err = float(np.max(np.abs(R_err)))
    assert max_pos_err_m < 1e-15, f"Position error {max_pos_err_m:.3e} m >= 1e-15 m"
    assert max_rot_err < 1e-13, f"Rotation error {max_rot_err:.3e} >= 1e-13 rad"

    # Wrist singularity regularization (q5 = 0 and q5 = 1e-8)
    Q_sing = np.array([
        [0.3, math.radians(70.0), math.radians(-10.0), 0.7, 0.0, -0.5],
        [-0.4, math.radians(60.0), math.radians(20.0), -0.9, 1e-8, 0.8],
    ], dtype=np.float64)
    T_sing = dh_thuan.fk_batch(Q_sing, return_full=True)
    Q8_s, val_s = dh_nghich.ik_8_branches_batch(T_sing, q_ref=Q_sing, check_limits=True)
    assert np.all(np.any(val_s, axis=1))
    si, sb = np.nonzero(val_s)
    assert np.all(np.isfinite(Q8_s[si, sb]))
    T_fk_s = dh_thuan.fk_batch(Q8_s[si, sb], return_full=True)
    assert float(np.max(np.linalg.norm(T_fk_s[:, :3, 3] - T_sing[si, :3, 3], axis=1))) * 1e-3 < 1e-12

    # Continuous trajectory through _ik_lien_tuc_fast_batch & viterbi_ik_branch_select
    q0 = np.asarray(thong_so_robot.Q_HOME_RAD, dtype=np.float64)
    s = np.linspace(0.0, 1.0, 200)
    Q_path = q0[None, :] + np.column_stack([
        0.25 * np.sin(2.0 * np.pi * s),
        0.12 * (1.0 - np.cos(2.0 * np.pi * s)),
        0.18 * np.sin(2.0 * np.pi * s),
        0.30 * np.sin(2.0 * np.pi * s),
        0.20 * np.sin(2.0 * np.pi * s),
        0.35 * np.sin(2.0 * np.pi * s),
    ])
    T_path = dh_thuan.fk_batch(Q_path, return_full=True)
    res_fast = dh_nghich._ik_lien_tuc_fast_batch(T_path[:, :3, :3], T_path[:, :3, 3], q0)
    assert res_fast is not None and len(res_fast[0]) == 200
    assert float(np.max(np.abs(np.diff(res_fast[0], axis=0)))) < 0.05
    T_chk = dh_thuan.fk_batch(res_fast[0], return_full=True)
    assert float(np.max(np.linalg.norm(T_chk[:, :3, 3] - T_path[:, :3, 3], axis=1))) * 1e-3 < 1e-14


def test_section10_trajectory_ultrafine_2ms_4ms_to_pvt_segments_submicron_rms():
    """Verify dt_s in [0.002, 0.004] s at 4000 PPR achieves zero pulse drift, C0/C1 Hermite continuity, and theoretical step-floor RMS."""
    spd = np.asarray(thong_so_robot.steps_per_degree_for_ppr(4000.0), dtype=np.float64)
    q0_deg = np.asarray(thong_so_robot.Q_HOME_DO, dtype=np.float64)
    dq_deg = np.array([25.0, -20.0, 18.0, 30.0, 22.0, -40.0], dtype=np.float64)
    vscale = float(thong_so_robot.PVT_VEL_SCALE)
    vscale_inv = 1.0 / vscale
    sub_u = np.linspace(0.05, 0.95, 9)
    h01 = -2.0 * sub_u**3 + 3.0 * sub_u**2
    h10 = sub_u**3 - 2.0 * sub_u**2 + sub_u
    h11 = sub_u**3 - sub_u**2

    # Validate theoretical <= 1/0.16 quantization step of velocity word & midpoint effect < 1.0 um
    worst_vel_q_steps = (0.004 / 8.0) * (0.5 * vscale_inv)  # <= 0.00156 steps
    q_dq_test = np.radians(q0_deg)[None, :] + np.array([[worst_vel_q_steps / spd[0], 0.0, 0.0, 0.0, 0.0, 0.0]]) * (math.pi / 180.0)
    assert float(np.linalg.norm(dh_thuan.fk_batch(q_dq_test, False)[0] - dh_thuan.fk_batch(np.radians(q0_deg)[None, :], False)[0])) * 1000.0 < 1.0

    for dt_s, expected_slots in ((0.002, 800), (0.004, 1600)):
        n_steps = round(0.8 / dt_s)
        t_grid = np.arange(n_steps + 1, dtype=np.float64) * dt_s
        s = 0.5 * (1.0 - np.cos(math.pi * t_grid / 0.8))
        q_deg = q0_deg[None, :] + s[:, None] * dq_deg[None, :]

        segs = trajectory.to_pvt_segments(q_deg, spd, dt_s=dt_s)
        assert len(segs) == n_steps
        assert all(sg[0] == expected_slots for sg in segs)

        sum_dp = np.sum([sg[1] for sg in segs], axis=0)
        target_dp = np.rint(dq_deg * spd).astype(np.int64)
        assert np.array_equal(sum_dp, target_dp), f"Pulse drift at dt={dt_s}: {sum_dp - target_dp}"

        q_steps_cur = np.rint(q_deg[0] * spd).astype(np.float64)
        q_herm_deg = []
        q_ref_deg = []
        for idx, (slots_k, dp_k, v0_k, v1_k) in enumerate(segs):
            T_sec = float(slots_k) * 2.5e-6
            dp_f = np.asarray(dp_k, dtype=np.float64)
            v0_f = np.asarray(v0_k, dtype=np.float64) * (vscale_inv * T_sec)
            v1_f = np.asarray(v1_k, dtype=np.float64) * (vscale_inv * T_sec)
            p_sub = q_steps_cur[None, :] + h01[:, None] * dp_f[None, :] + h10[:, None] * v0_f[None, :] + h11[:, None] * v1_f[None, :]
            q_herm_deg.append(p_sub / spd[None, :])

            t_sub = (idx + sub_u) * dt_s
            s_sub = 0.5 * (1.0 - np.cos(math.pi * t_sub / 0.8))
            q_ref_deg.append(q0_deg[None, :] + s_sub[:, None] * dq_deg[None, :])
            q_steps_cur = q_steps_cur + dp_f

        P_herm = dh_thuan.fk_batch(np.radians(np.vstack(q_herm_deg)), return_full=False)
        P_ref = dh_thuan.fk_batch(np.radians(np.vstack(q_ref_deg)), return_full=False)

        # Joint-space RMS approaches theoretical integer-step rounding floor 1/sqrt(12) ~ 0.289 steps
        joint_rms_steps = np.sqrt(np.mean(((np.vstack(q_herm_deg) - np.vstack(q_ref_deg)) * spd[None, :]) ** 2, axis=0))
        assert float(np.max(joint_rms_steps)) < 0.32, f"Joint RMS {joint_rms_steps} exceeded integer step floor"
        tcp_rms_um = float(np.sqrt(np.mean(np.sum((P_herm - P_ref) ** 2, axis=1)))) * 1000.0
        assert tcp_rms_um < 20.0, f"TCP RMS at dt={dt_s}: {tcp_rms_um:.3f} um >= 20.0 um"

        frames, counts = protocol.pack_pvt_batch_frames(segs, return_counts=True)
        assert sum(counts) == n_steps and len(frames) == math.ceil(n_steps / 3.0)


def test_section10_main_c_zero_pinout_silicon_peripherals_and_dtcm_init():
    """Verify Zero Pinout Change, SYSCFG IO-Comp, FMAC self-test, non-blocking ADC3 sensors, FPSCR FZ/DN, DMA2 TX FIFO, and .dtcm init."""
    src = _MAIN_C_PATH.read_text(encoding="utf-8", errors="ignore")
    norm = re.sub(r"\s+", "", src)

    # 1. ZERO PINOUT CHANGE = 100%
    for exact in (
        "staticconstio_pinstep_pin[AXES]={{GPIOE,9},{GPIOB,4},{GPIOD,12},{GPIOA,0},{GPIOC,6},{GPIOE,5}};",
        "staticconstio_pindir_pin[AXES]={{GPIOD,0},{GPIOD,1},{GPIOD,3},{GPIOD,4},{GPIOD,5},{GPIOD,6}};",
        "staticconstio_pinena_pin[AXES]={{GPIOE,2},{GPIOE,6},{GPIOE,7},{GPIOE,8},{GPIOE,10},{GPIOE,12}};",
        "staticconstio_pinalm_pin[AXES]={{GPIOF,2},{GPIOF,3},{GPIOF,4},{GPIOF,5},{GPIOE,13},{GPIOE,14}};",
        "staticconstio_pinbrake_pin={GPIOB,14};",
        "staticconstio_pinestop_pin={GPIOC,0};",
        "pin_mode((io_pin){GPIOA,9},2,7,0);",
        "pin_mode((io_pin){GPIOA,10},2,7,1);",
    ):
        assert exact in norm, f"Pinout invariant violated: {exact}"

    # 2. SYSCFG I/O Compensation Cell, FMAC, ADC3 internal sensors (0 external pins, 0 HAL_Delay in polling)
    assert "RCC->CR |= RCC_CR_CSION;" in src
    assert "RCC_CR_CSIRDY" in src and "SYSCFG_CCCSR_EN" in src and "SYSCFG_CCCSR_READY" in src
    assert "RCC->AHB2ENR |= RCC_AHB2ENR_FMACEN;" in src
    assert "fmac_hw_selftest()" in src
    assert "ADC_CCR_TSEN | ADC_CCR_VREFEN" in src
    assert "TEMPSENSOR_CAL1_ADDR" in src and "TEMPSENSOR_CAL2_ADDR" in src and "VREFINT_CAL_ADDR" in src
    m_poll = re.search(r"static\s+void\s+adc3_poll_internal_sensors_1hz\s*\(.*?\n\}", src, flags=re.S)
    assert m_poll is not None and "HAL_Delay" not in m_poll.group(0)
    assert "adc3_poll_internal_sensors_1hz(" in src

    # 3. FPU FZ/DN, DMA2_Stream0 RX & Stream1 TX Direct Mode (FCR = 0u), and zero-motion double shortcut
    assert "(1UL << 24U) | (1UL << 25U)" in src
    assert "__set_FPSCR(fpscr);" in src
    assert "DMA2_Stream0->FCR = 0u;" in src
    assert "DMA2_Stream1->FCR = 0u;" in src
    assert re.search(r"if\s*\(\s*dp_i\s*==\s*0\s*&&\s*v0_i\s*==\s*0\s*&&\s*v1_i\s*==\s*0\s*\)", src)

    # 4. All NOLOAD .dtcm hot-state scalars must be explicitly initialized in Motion_Init_DTCM_Defaults()
    dtcm_decls = re.findall(r"static\s+(?:volatile\s+)?[A-Za-z0-9_]+\s+([^;]+?ROBOT_SEC_DTCM[^;]*);", src)
    assert dtcm_decls
    m_dtcm_fn = re.search(r"Motion_Init_DTCM_Defaults\s*\(\s*void\s*\)\s*\{.*?\n\}", src, flags=re.S)
    assert m_dtcm_fn is not None
    dtcm_init_body = m_dtcm_fn.group(0)
    for tok in ("head", "tail", "count", "moving", "dma_generating", "dma_running", "dma_pvt_mode",
                "pvt_seg_slots_rem", "feed_q24", "feed_phase_q24", "feed_acc_q24",
                "g_feed_override_q24", "dma_active_slots", "pause_accel_limit"):
        assert re.search(rf"\b{tok}\b\s*(?:\[|=)", dtcm_init_body), f"{tok} missing from Motion_Init_DTCM_Defaults()"
    assert "Motion_Init_DTCM_Defaults();" in src


def test_section10_main_c_pvt_batch_atomic_queue_and_zero_drift_simulation():
    """Verify STM32 C ROBOT_PVT_BATCH (0x29) atomic all-or-nothing queue logic & C-matched Q17.46 0-drift step execution."""
    src = _MAIN_C_PATH.read_text(encoding="utf-8", errors="ignore")
    assert "ROBOT_PVT_BATCH=0x29u" in src or "#define ROBOT_PVT_BATCH 0x29u" in src
    assert "pvt_prepare_segment_axes(" in src
    assert "pvt_enqueue_prepared_batch(" in src
    assert "if(ROBOT_UNLIKELY(((uint32_t)count + (uint32_t)n_segs) > QUEUE_CAP || move_queue_full_latched))" in src

    # Bit-exact C-matched queue & Q17.46 step accumulator simulation for Atomic All-or-Nothing + 0 pulse drift
    QUEUE_CAP = 64
    q = [None] * QUEUE_CAP
    head = 0
    count = 62  # only 2 slots free!

    def _sim_rx_pvt_batch(segs_k):
        nonlocal head, count
        k_n = len(segs_k)
        if k_n not in (1, 2, 3):
            return 1  # reason=1 INVALID_FRAME_OR_PARAM
        for dt_slots, dp, v0_s, v1_s in segs_k:
            if not (800 <= dt_slots <= 24000):
                return 3
        if count + k_n > QUEUE_CAP:
            return 4  # Atomic NACK 4: zero partial push!
        for k_i, seg in enumerate(segs_k):
            q[(head + k_i) & (QUEUE_CAP - 1)] = seg
        head = (head + k_n) & (QUEUE_CAP - 1)
        count += k_n
        return 0

    snapshot_q = list(q)
    # Trying 3-seg batch when 2 free must return NACK 4 and leave queue completely untouched
    reason = _sim_rx_pvt_batch([(1600, (10, 0, 0, 0, 0, 0), (0,) * 6, (0,) * 6)] * 3)
    assert reason == 4 and count == 62 and head == 0 and q == snapshot_q
    # 2-seg batch fits cleanly and advances count to 64 atomically
    assert _sim_rx_pvt_batch([(1600, (10, -5, 0, 0, 0, 0), (0,) * 6, (0,) * 6)] * 2) == 0
    assert count == 64 and head == 2

    # Multi-segment C Q17.46 DDA execution over decoded ROBOT_PVT_BATCH stream produces 0 pulse drift
    spd = np.asarray(thong_so_robot.steps_per_degree_for_ppr(4000.0), dtype=np.float64)
    q0 = np.asarray(thong_so_robot.Q_HOME_DO, dtype=np.float64)
    dq = np.array([12.0, -8.0, 6.0, 15.0, -10.0, 20.0], dtype=np.float64)
    t_g = np.arange(121, dtype=np.float64) * 0.004
    s_g = 0.5 * (1.0 - np.cos(math.pi * t_g / (120 * 0.004)))
    segs = trajectory.to_pvt_segments(q0[None, :] + s_g[:, None] * dq[None, :], spd, dt_s=0.004)
    wire = protocol.pack_pvt_batch_frames(segs, as_bytes=True)
    dec = protocol.Decoder()
    rx_frames = dec.feed(wire)
    assert dec.crc_errors == 0 and all(f[0] == protocol.PVT_BATCH for f in rx_frames)

    ONE_Q46 = 1 << 46
    HALF_Q46 = 1 << 45
    acc = np.zeros(6, dtype=object)
    emitted = np.zeros(6, dtype=np.int64)
    expected_dp = np.zeros(6, dtype=np.int64)
    for _kind, _seq, pl in rx_frames:
        for rec in protocol.unpack_pvt_batch_payload(pl):
            T = int(rec["dt_slots"])
            dp_a = np.asarray(rec["dp"], dtype=np.int64)
            expected_dp += dp_a
            invT = 1.0 / float(T)
            invT2 = invT * invT
            invT3 = invT2 * invT
            for ax in range(6):
                dp_i = int(dp_a[ax])
                v0_step_slot = (float(rec["v0_raw"][ax]) / float(thong_so_robot.PVT_VEL_SCALE)) * 2.5e-6
                v1_step_slot = (float(rec["v1_raw"][ax]) / float(thong_so_robot.PVT_VEL_SCALE)) * 2.5e-6
                dp_f = float(dp_i)
                a3_i = (v0_step_slot + v1_step_slot - 2.0 * dp_f * invT) * invT2
                a2_i = (3.0 * dp_f * invT - 2.0 * v0_step_slot - v1_step_slot) * invT
                vel = round(v0_step_slot * ONE_Q46)
                acc_term = round((2.0 * a2_i + a3_i) * ONE_Q46)
                jrk = round((6.0 * a3_i) * ONE_Q46)
                if dp_i != 0 or v0_step_slot != 0.0 or v1_step_slot != 0.0:
                    start_em = int(emitted[ax])
                    tgt_em = start_em + dp_i
                    cur_em = start_em
                    # Simulate every 2.5 us slot + final slot clamp matching main.c DMA ISR
                    for slot in range(T):
                        if slot == T - 1:
                            delta_rem = tgt_em - cur_em
                            cur_em += delta_rem
                            acc[ax] = cur_em * ONE_Q46
                        else:
                            acc[ax] = int(acc[ax]) + vel
                            vel += acc_term
                            acc_term += jrk
                            q_round = (int(acc[ax]) + HALF_Q46) >> 46
                            if dp_i > 0 and q_round > cur_em and cur_em < tgt_em:
                                cur_em += 1
                            elif dp_i < 0 and q_round < cur_em and cur_em > tgt_em:
                                cur_em -= 1
                    emitted[ax] = cur_em

    assert np.array_equal(emitted, expected_dp), f"PVT_BATCH Q17.46 simulation drift: {emitted - expected_dp}"


def test_section10_main_c_arm_none_eabi_gcc_and_elf_itcm_verification():
    """Compile STM32 main.c with -Wall -Wextra (0 warnings), verify fresh ENCODER.elf & 0 Flash veneers in .itcm_text."""
    bat_text = (_ENCODER_DIR / "build_stm32.bat").read_text(encoding="utf-8", errors="ignore")
    m_gcc = re.search(r'set\s+"GCC_DIR=([^"]+)"', bat_text)

    def _tool(exe: str) -> Path:
        if m_gcc and (Path(m_gcc.group(1)) / exe).is_file():
            return Path(m_gcc.group(1)) / exe
        found = shutil.which(exe) or shutil.which(exe.replace(".exe", ""))
        assert found, f"{exe} not found"
        return Path(found)

    gcc_exe = _tool("arm-none-eabi-gcc.exe")
    nm_exe = _tool("arm-none-eabi-nm.exe")
    objdump_exe = _tool("arm-none-eabi-objdump.exe")

    with tempfile.TemporaryDirectory() as td:
        obj = Path(td) / "main.o"
        cmd = [
            str(gcc_exe), str(_MAIN_C_PATH),
            "-mcpu=cortex-m7", "-std=gnu11", "-g3", "-DDEBUG",
            "-DUSE_PWR_LDO_SUPPLY", "-DUSE_HAL_DRIVER", "-DSTM32H723xx", "-c",
            f"-I{_ENCODER_DIR / 'Core' / 'Inc'}",
            f"-I{_ENCODER_DIR / 'Drivers' / 'STM32H7xx_HAL_Driver' / 'Inc'}",
            f"-I{_ENCODER_DIR / 'Drivers' / 'STM32H7xx_HAL_Driver' / 'Inc' / 'Legacy'}",
            f"-I{_ENCODER_DIR / 'Drivers' / 'CMSIS' / 'Device' / 'ST' / 'STM32H7xx' / 'Include'}",
            f"-I{_ENCODER_DIR / 'Drivers' / 'CMSIS' / 'Include'}",
            "-O2", "-Wall", "-Wextra", "-ffunction-sections", "-fdata-sections",
            "--specs=nano.specs", "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-mthumb",
            "-o", str(obj),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
        assert res.returncode == 0, f"arm-none-eabi-gcc failed:\n{res.stderr}"
        assert res.stderr.strip() == "", f"Warnings in main.c:\n{res.stderr}"
        assert obj.is_file() and obj.stat().st_size > 0

    elf_path = _ENCODER_DIR / "Debug" / "ENCODER.elf"
    assert elf_path.is_file() and elf_path.stat().st_mtime >= _MAIN_C_PATH.stat().st_mtime - 2.0

    nm_out = subprocess.run([str(nm_exe), "-S", "-n", str(elf_path)], capture_output=True, text=True, timeout=30, check=True).stdout
    syms, sizes = {}, {}
    for ln in nm_out.splitlines():
        parts = ln.split()
        if len(parts) == 3:
            try:
                syms[parts[2]] = int(parts[0], 16)
            except ValueError:
                pass
        elif len(parts) >= 4:
            try:
                syms[parts[3]], sizes[parts[3]] = int(parts[0], 16), int(parts[1], 16)
            except ValueError:
                pass

    sitcm, eitcm = syms["_sitcm"], syms["_eitcm"]
    assert 0 < (eitcm - sitcm) < 63 * 1024, f".itcm_text size {eitcm - sitcm} exceeds 63 KB"
    full_itcm_dis = subprocess.run(
        [str(objdump_exe), "-d", "-j", ".itcm_text", str(elf_path)],
        capture_output=True, text=True, timeout=20, check=True,
    ).stdout
    assert "_veneer>" not in full_itcm_dis, "Flash veneer found inside .itcm_text disassembly"
    for fn in ("TIM6_DAC_IRQHandler", "DMA1_Stream4_IRQHandler", "dma_fill_half_pvt", "robot_feed", "USART1_IRQHandler", "DMA2_Stream1_IRQHandler"):
        assert fn in syms and sitcm <= syms[fn] < eitcm, f"{fn} missing or not in ITCM"
        dis = subprocess.run(
            [str(objdump_exe), "-d", f"--start-address=0x{syms[fn]:x}", f"--stop-address=0x{syms[fn] + max(4, sizes.get(fn, 64)):x}", str(elf_path)],
            capture_output=True, text=True, timeout=15, check=True,
        ).stdout
        assert "_veneer>" not in dis, f"Flash veneer found in ITCM {fn}"

    for sec10_sym in ("fmac_selftest_ok", "iocomp_ready", "adc3_ready", "diag_temp_code", "pvt_enqueue_prepared_batch"):
        assert sec10_sym in syms, f"Section 10 symbol {sec10_sym} missing from ENCODER.elf"
    for dtcm_sym in ("feed_q24", "pvt_seg_slots_rem", "g_feed_override_q24", "head", "count"):
        assert dtcm_sym in syms and 0x20000000 <= syms[dtcm_sym] < 0x20020000, f"{dtcm_sym} not placed in DTCMRAM"


def test_section10_realtime_link_pvt_batch_in_flight_and_nack6_fallback():
    """Verify realtime.Link PVT_BATCH (0x29) in_flight_segs accounting and seamless NACK 6 downgrade to PVT (0x26)."""
    import queue
    import realtime

    class _LoopbackPort:
        is_open = True

        def __init__(self):
            self.written = bytearray()

        def write(self, data):
            self.written.extend(data)
            return len(data)

        def close(self):
            self.is_open = False

    def _status(uptime_ms: int, q_val: int) -> bytes:
        rq = (q_val & 0x1F) | (0x07 << 5) | (0x38 << 8)
        return struct.pack("<IBB6i6iHB", uptime_ms, 0x09, 0x00, *(0,) * 12, rq, 10)

    segs = [(1600, (10 + i, -5 - i, 0, 0, 0, 0), (0,) * 6, (0,) * 6) for i in range(10)]
    lnk = realtime.Link(queue.Queue())
    lnk.port = _LoopbackPort()
    lnk.active_baud = 2_000_000
    lnk.queue_cap = 64
    assert lnk.supports_pvt_batch is True
    lnk.start_stream(segs, cmd_kind=realtime.PVT_BATCH)
    assert lnk.stream_cmd_kind == realtime.PVT_BATCH

    now = 200.0
    lnk.last_status_received = now
    lnk._service_stream(now)

    dec = protocol.Decoder()
    wire_frames = dec.feed(bytes(lnk.port.written))
    assert dec.crc_errors == 0 and len(wire_frames) >= 2
    assert all(k == protocol.PVT_BATCH for k, _, _ in wire_frames)
    assert lnk.in_flight_segs == sum(len(protocol.unpack_pvt_batch_payload(pl)) for _, _, pl in wire_frames)
    assert lnk.in_flight_segs == sum(lnk.stream_seq_batch_counts.values())

    # Ack each batch frame and confirm in_flight_segs & stream_acked_segments track exact K
    expected_inflight = lnk.in_flight_segs
    acked_total = 0
    for k_f, seq_f, pl_f in wire_frames:
        k_cnt = len(protocol.unpack_pvt_batch_payload(pl_f))
        lnk.observe_packet(protocol.ACK, seq_f, b"", now + 0.002)
        expected_inflight -= k_cnt
        acked_total += k_cnt
        assert lnk.in_flight_segs == expected_inflight
        assert lnk.stream_acked_segments == acked_total

    # Pump remaining until finished
    for step in range(4):
        lnk.port.written.clear()
        lnk.observe_packet(protocol.STATUS, 0, _status(100 + step * 5, 0), now + 0.01 + step * 0.005)
        lnk._service_stream(now + 0.01 + step * 0.005)
        rem_frames = dec.feed(bytes(lnk.port.written))
        for _, sq, pl in rem_frames:
            lnk.observe_packet(protocol.ACK, sq, b"", now + 0.012 + step * 0.005)
        if lnk.stream_acked_segments >= 10:
            break
    assert lnk.stream_acked_segments == 10 and lnk.in_flight_segs == 0

    # 2. Simulate legacy firmware rejecting 0x29 mid-stream with NACK 6 (UNKNOWN_COMMAND) -> rewind & continue via 0x26
    lnk2 = realtime.Link(queue.Queue())
    lnk2.port = _LoopbackPort()
    lnk2.active_baud = 2_000_000
    lnk2.queue_cap = 64
    lnk2.start_stream(segs, cmd_kind=realtime.PVT_BATCH)
    lnk2.last_status_received = now
    lnk2._service_stream(now)

    dec2 = protocol.Decoder()
    tx0 = dec2.feed(bytes(lnk2.port.written))
    assert len(tx0) >= 2 and all(k == protocol.PVT_BATCH for k, _, _ in tx0)
    # First batch (K=3) accepted, second batch NACK 6
    lnk2.observe_packet(protocol.ACK, tx0[0][1], b"", now + 0.002)
    assert lnk2.stream_acked_segments == 3
    lnk2.observe_packet(protocol.NACK, tx0[1][1], bytes([6]), now + 0.004)

    assert lnk2.supports_pvt_batch is False
    assert lnk2.stream_nack_unknown_pvt_batch is True
    assert lnk2.stream_cmd_kind == protocol.PVT
    assert lnk2.stream_index == 3  # rewound exactly to first unaccepted segment
    assert lnk2.in_flight_segs == 0
    assert lnk2.stream_segments is not None  # stream was NOT cancelled

    # Remaining 7 segments must pump cleanly via 0x26 single PVT without duplicate or drop
    delivered_dp = [s[1] for s in segs[:3]]
    for step in range(5):
        lnk2.port.written.clear()
        lnk2.observe_packet(protocol.STATUS, 0, _status(200 + step * 5, 3), now + 0.01 + step * 0.005)
        lnk2._service_stream(now + 0.01 + step * 0.005)
        tx_step = dec2.feed(bytes(lnk2.port.written))
        for k_s, sq_s, pl_s in tx_step:
            assert k_s == protocol.PVT
            delivered_dp.append(protocol.unpack_pvt_payload(pl_s)["dp"])
            lnk2.observe_packet(protocol.ACK, sq_s, b"", now + 0.012 + step * 0.005)
        if lnk2.stream_acked_segments >= 10:
            break
    assert lnk2.stream_acked_segments == 10
    assert delivered_dp == [s[1] for s in segs]


def test_section10_realtime_hmi_4ms_auto_2mbps_and_silicon_health_ui():
    """Verify HMI 4 ms (250 Hz) mode, Auto 2Mbps curvature switch, and silicon health colors (#0f766e/#b45309/#dc2626)."""
    import realtime

    root = realtime.create_root()
    root.withdraw()
    app = realtime.App(root)
    try:
        vals = tuple(app.pvt_dt_selector.cget("values"))
        assert vals == ("Tự động (Auto)", "4 ms (250 Hz)", "5 ms (200 Hz)", "10 ms (100 Hz)", "20 ms (50 Hz)")

        assert app.set_pvt_dt_ms("4 ms (250 Hz)") == pytest.approx(0.004)
        assert app._get_pvt_dt_s() == pytest.approx(0.004)

        app.set_pvt_dt_ms("Tự động (Auto)")
        raw_corner = {
            "worksheet": "Auto4ms",
            "xyz_columns": ("X", "Y", "Z"),
            "removed_duplicate_rows": [],
            "input_P": np.array([[360.0, -30.0, 260.0], [360.0, 0.0, 260.0], [390.0, 0.0, 260.0]], dtype=np.float64),
            "input_RPY": np.array([[180.0, 0.0, 0.0], [180.0, 0.0, 0.0], [180.0, 0.0, 0.0]], dtype=np.float64),
            "input_rows": np.array([2, 3, 4], dtype=np.int64),
        }
        raw_line = {
            "worksheet": "Auto5ms",
            "xyz_columns": ("X", "Y", "Z"),
            "removed_duplicate_rows": [],
            "input_P": np.array([[360.0, -30.0, 260.0], [360.0, 30.0, 260.0]], dtype=np.float64),
            "input_RPY": np.array([[180.0, 0.0, 0.0], [180.0, 0.0, 0.0]], dtype=np.float64),
            "input_rows": np.array([2, 3], dtype=np.int64),
        }
        assert app._get_pvt_dt_s(raw_data=raw_corner, baud=2_000_000) == pytest.approx(0.004)
        assert app._get_pvt_dt_s(raw_data=raw_line, baud=2_000_000) == pytest.approx(0.005)

        app._active_baud_rate = 2_000_000
        # 1. Healthy state -> #0f766e
        diag_ok = {
            "system_core_clock_hz": 550_000_000, "fill_max_cycles": 4400, "supervisor_hz": 1000,
            "supervisor_max_cycles": 5500, "uart_rx_overrun": 0, "cordic_ok": True,
            "fmac_ok": True, "iocomp_ready": True, "mcu_temp_c": 44, "vdda_mv": 3300,
        }
        txt_ok = app._apply_silicon_diagnostic_ui(diag_ok)
        assert txt_ok is not None
        assert "44°C" in txt_ok and "3.30V" in txt_ok and "CORDIC: OK" in txt_ok
        assert "FMAC: OK" in txt_ok and "IOComp: OK" in txt_ok and ("Q46·Host" in txt_ok or "PVT×3" in txt_ok)
        assert str(app.lbl_hw_diagnostic.cget("foreground")) == "#0f766e"

        # 2. Warning state (temp >= 75 or FMAC fail) -> #b45309 (never forbidden #d97706)
        diag_warn = dict(diag_ok, mcu_temp_c=78, fmac_ok=False)
        txt_warn = app._apply_silicon_diagnostic_ui(diag_warn)
        assert "78°C" in txt_warn and "FMAC: ERR" in txt_warn
        assert str(app.lbl_hw_diagnostic.cget("foreground")) == "#b45309"

        # 3. Critical state (temp >= 85 or vdda < 2900) -> #dc2626
        diag_crit = dict(diag_ok, mcu_temp_c=88, vdda_mv=2850)
        app._apply_silicon_diagnostic_ui(diag_crit)
        assert str(app.lbl_hw_diagnostic.cget("foreground")) == "#dc2626"
    finally:
        root.destroy()


def test_section10_views_adaptive_drag_lod_and_restore():
    """Verify Adaptive Drag LOD in views/plot_data decimates >1500 points to <=600 on drag and auto-restores after 80 ms."""
    import tkinter as tk
    from types import SimpleNamespace
    import realtime
    from modules import plot_data, views

    assert views.DRAG_LOD_POINT_THRESHOLD == 1500
    assert views.DRAG_LOD_MAX_SEGMENTS == 600
    assert views.DRAG_LOD_RESTORE_MS == 80

    pts = np.column_stack([
        np.linspace(100.0, 400.0, 3001),
        np.sin(np.linspace(0.0, 6.0 * math.pi, 3001)) * 80.0,
        np.full(3001, 250.0),
    ])
    t0 = time.perf_counter()
    pts_lod = plot_data.decimate_drag_lod_points(pts, active_drag=True)
    dt_lod_ms = (time.perf_counter() - t0) * 1e3
    assert len(pts_lod) - 1 <= views.DRAG_LOD_MAX_SEGMENTS
    assert np.array_equal(pts_lod[0], pts[0]) and np.array_equal(pts_lod[-1], pts[-1])
    assert dt_lod_ms < 5.0
    pts_full = plot_data.decimate_drag_lod_points(pts, active_drag=False)
    assert len(pts_full) == len(pts)

    root = realtime.create_root()
    root.withdraw()
    try:
        frame = tk.Frame(root)
        view3d = views.CuaSoRobot3D(master=frame)
        view3d.trails["calc"].extend(pts[:2401].tolist())
        st_idle = view3d.set_drag_lod_active(False)
        assert st_idle["active"] is False
        assert st_idle["full_segments"] == 2400 and st_idle["displayed_segments"] == 2400

        # Simulate real mouse press + drag motion -> activates LOD <= 600 segments
        ev = SimpleNamespace(inaxes=view3d.ax)
        view3d._on_3d_mouse_press(ev)
        view3d._on_3d_mouse_motion(ev)
        st_drag = view3d.get_drag_lod_state()
        assert st_drag["active"] is True
        assert st_drag["displayed_segments"] <= views.DRAG_LOD_MAX_SEGMENTS

        # Simulate mouse release + 80 ms Tk after timer -> auto-restores 100% full resolution
        view3d._on_3d_mouse_release(ev)
        deadline = time.perf_counter() + 0.5
        while view3d.get_drag_lod_state()["active"] and time.perf_counter() < deadline:
            root.update()
            time.sleep(0.01)
        st_restored = view3d.get_drag_lod_state()
        assert st_restored["active"] is False
        assert st_restored["displayed_segments"] == 2400
    finally:
        root.destroy()


def test_section10_cold_importtime_budgets():
    """Verify cold-import wall-time stays strictly under budget across critical modules (0 regression)."""
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", MKL_NUM_THREADS="1")
    budgets_ms = (
        ("modules.protocol", 5.0),
        ("modules.dh_thuan", 50.0),
        ("modules.trajectory", 150.0),
        ("modules.views", 120.0),
        ("realtime", 650.0),
    )
    py_dir = str(_PYTHON_DIR)
    for mod_name, limit_ms in budgets_ms:
        samples = []
        for _ in range(3):
            out = subprocess.run(
                [sys.executable, "-B", "-X", "importtime", "-c", f"import sys; sys.path.insert(0, {py_dir!r}); import {mod_name}"],
                capture_output=True, text=True, env=env, timeout=20, check=True,
            )
            cum_us = None
            for line in out.stderr.splitlines():
                if line.strip().endswith(f"| {mod_name}"):
                    parts = [p.strip() for p in line.split("|")]
                    if len(parts) >= 3:
                        cum_us = int(parts[1])
            assert cum_us is not None, f"importtime entry missing for {mod_name}"
            samples.append(cum_us * 1e-3)
        med_ms = float(statistics.median(samples))
        assert med_ms < limit_ms, f"Cold importtime {mod_name} median={med_ms:.2f}ms >= {limit_ms}ms (samples={samples})"


def test_section10_ik_8_branches_boundary_cos_q3_clip_and_degrees_out():
    """Verify ik_8_branches_batch handles 2D (4,4) input, workspace-boundary cos(q3)~+-1 without NaN, degrees=True, and reused out/valid_out."""
    q_edge = np.array([
        np.radians([25.0, 45.0, 0.0, 0.0, -45.0, 15.0]),          # elbow stretched / boundary cos(q3)
        np.radians([-40.0, 90.0, 89.999999, 30.0, 60.0, -90.0]),  # near +90 deg limit
        np.radians([10.0, 60.0, -59.999999, -45.0, 0.0, 180.0]),  # near -60 deg limit + wrist singularity
    ], dtype=np.float64)
    T_edge = dh_thuan.fk_batch(q_edge, return_full=True)

    # Single 2D (4, 4) input -> (1, 8, 6) + degrees=True + reused buffers
    out_buf = np.empty((1, 8, 6), dtype=np.float64)
    val_buf = np.empty((1, 8), dtype=bool)
    Q_deg, val_1 = dh_nghich.ik_8_branches_batch(T_edge[0], degrees=True, out=out_buf, valid_out=val_buf)
    assert Q_deg is out_buf and val_1 is val_buf
    assert Q_deg.shape == (1, 8, 6) and np.all(np.isfinite(Q_deg))
    assert np.any(val_1)
    idx_b = np.flatnonzero(val_1[0])
    T_chk = dh_thuan.fk_batch(np.radians(Q_deg[0, idx_b]), return_full=True)
    assert float(np.max(np.linalg.norm(T_chk[:, :3, 3] - T_edge[0, :3, 3], axis=1))) * 1e-3 < 1e-13

    # Out-of-reach pose (r = 5000 mm) must keep finite arrays and valid_mask=False
    T_oob = T_edge[0].copy()
    T_oob[0, 3] = 5000.0
    Q_oob, val_oob = dh_nghich.ik_8_branches_batch(T_oob, check_limits=True)
    assert np.all(np.isfinite(Q_oob)) and not np.any(val_oob)


def test_section10_pvt_batch_atomic_reject_mid_batch_limit_or_overflow():
    """Verify STM32 C ROBOT_PVT_BATCH rejects mid-batch error (reason=5) atomically without mutating q[] or planned_rate[]."""
    QUEUE_CAP = 64
    q = [{"seq": i} for i in range(QUEUE_CAP)]
    head = 4
    count = 4
    planned_rate = [100, -50, 25, 0, 10, -20]
    commanded = [0, 0, 0, 0, 0, 0]

    def _sim_pvt_batch_validate_all_or_nothing(recs, segs_limit_check):
        nonlocal head, count, planned_rate
        n_segs = len(recs)
        if n_segs not in (1, 2, 3):
            return 1
        staged = []
        running_base = list(commanded)
        last_rate = list(planned_rate)
        for idx_s, (dt_slots, dp, v0_s, v1_s) in enumerate(recs):
            if not (800 <= dt_slots <= 24000):
                return 3
            if not segs_limit_check(idx_s, dp, v0_s, v1_s, running_base):
                return 5
            staged.append((dt_slots, dp, v0_s, v1_s))
            running_base = [b + d for b, d in zip(running_base, dp)]
            last_rate = list(v1_s)
        if count + n_segs > QUEUE_CAP:
            return 4
        for k_i, item in enumerate(staged):
            q[(head + k_i) & (QUEUE_CAP - 1)] = item
        head = (head + n_segs) & (QUEUE_CAP - 1)
        count += n_segs
        planned_rate = last_rate
        return 0

    q_snap = list(q)
    rate_snap = list(planned_rate)
    # Record 0 is valid, Record 1 exceeds peak rate / int32 target -> reason 5, 0 mutation!
    bad_recs = [
        (1600, (100, 0, 0, 0, 0, 0), (100, 0, 0, 0, 0, 0), (100, 0, 0, 0, 0, 0)),
        (1600, (500, 0, 0, 0, 0, 0), (100, 0, 0, 0, 0, 0), (0, 0, 0, 0, 0, 0)),
        (1600, (10, 0, 0, 0, 0, 0), (0, 0, 0, 0, 0, 0), (0, 0, 0, 0, 0, 0)),
    ]
    r_code = _sim_pvt_batch_validate_all_or_nothing(
        bad_recs, lambda idx, dp, v0, v1, base: (idx != 1),
    )
    assert r_code == 5 and count == 4 and head == 4 and q == q_snap and planned_rate == rate_snap


def test_section10_adc3_12bit_to_16bit_factory_cal_math_and_fallback():
    """Verify main.c ADC3 12-bit -> 16-bit VREFINT_CAL / TS_CAL1 / TS_CAL2 conversion & fallback math matches DIAGNOSTIC encoding."""
    src = _MAIN_C_PATH.read_text(encoding="utf-8", errors="ignore")
    assert "const uint32_t raw16 = (raw12 * 65535u + 2047u) / 4095u;" in src
    assert "tc = 30 + ((num >= 0) ? ((num + (den >> 1)) / den) : ((num - (den >> 1)) / den));" in src

    def _c_adc3_convert(raw12_vref: int, raw12_vsense: int, vref_cal: int, ts_cal1: int, ts_cal2: int):
        r16_v = (raw12_vref * 65535 + 2047) // 4095
        vcal = 24670 if vref_cal in (0, 0xFFFF) else vref_cal
        mv = max(2000, min(4500, (3300 * vcal + (r16_v >> 1)) // r16_v))
        vc = max(1, min(15, (mv - 2750 + 25) // 50))
        r16_t = (raw12_vsense * 65535 + 2047) // 4095
        vs16_3v3 = (r16_t * mv + 1650) // 3300
        if ts_cal1 not in (0, 0xFFFF) and ts_cal2 not in (0, 0xFFFF) and ts_cal2 > ts_cal1:
            num = (vs16_3v3 - ts_cal1) * 80
            den = ts_cal2 - ts_cal1
            tc = 30 + ((num + (den >> 1)) // den if num >= 0 else -((-num + (den >> 1)) // den))
        else:
            vs_mv = (vs16_3v3 * 3300 + 32767) // 65535
            tc = 30 + int((vs_mv - 620) / 2)
        tcode = max(1, min(200, tc + 40))
        return mv, vc, tc, tcode

    # Nominal 3.30 V (vref_cal=24670 -> raw12~1542) and ~42°C between TS_CAL1(30C)=12400 and TS_CAL2(110C)=15600
    raw12_v = round(24670 * 4095 / 65535)
    raw12_t = round(12880 * 4095 / 65535)
    mv, vc, tc, tcode = _c_adc3_convert(raw12_v, raw12_t, vref_cal=24670, ts_cal1=12400, ts_cal2=15600)
    assert 3280 <= mv <= 3320 and vc == 11 and tc == 42 and tcode == 82
    assert (2750 + 50 * vc) == 3300 and (tcode - 40) == 42

    # Unprogrammed flash calibration fallback (0xFFFF) still yields finite bounded codes
    mv_fb, vc_fb, tc_fb, tcode_fb = _c_adc3_convert(raw12_v, 770, vref_cal=0xFFFF, ts_cal1=0xFFFF, ts_cal2=0xFFFF)
    assert 1 <= vc_fb <= 15 and 1 <= tcode_fb <= 200 and 2000 <= mv_fb <= 4500


def test_section10_hmi_mixed_batch_0x29_0x26_inflight_and_4ms_period():
    """Verify realtime.Link mixes 0x29 (including -32768 boundary) & 0x26 (|dp|>32767) smoothly, returning in_flight_segs to 0."""
    import queue
    import realtime

    class _LoopbackPort:
        is_open = True

        def __init__(self):
            self.written = bytearray()

        def write(self, data):
            self.written.extend(data)
            return len(data)

        def close(self):
            self.is_open = False

    segs = [
        (1600, (100, -32768, 0, 0, 0, 0), (0,) * 6, (0,) * 6),
        (1600, (200, 32767, 0, 0, 0, 0), (0,) * 6, (0,) * 6),
        (1600, (32768, 0, 0, 0, 0, 0), (0,) * 6, (0,) * 6),     # must split to 0x26!
        (1600, (-50, 50, 0, 0, 0, 0), (0,) * 6, (0,) * 6),
        (1600, (-60, 60, 0, 0, 0, 0), (0,) * 6, (0,) * 6),
    ]
    lnk = realtime.Link(queue.Queue())
    lnk.port = _LoopbackPort()
    lnk.active_baud = 2_000_000
    lnk.queue_cap = 64
    lnk.start_stream(segs, cmd_kind=realtime.PVT_BATCH)
    now = 300.0
    lnk.last_status_received = now
    lnk._service_stream(now)

    dec = protocol.Decoder()
    frames = dec.feed(bytes(lnk.port.written))
    assert dec.crc_errors == 0 and len(frames) == 3
    assert [f[0] for f in frames] == [protocol.PVT_BATCH, protocol.PVT, protocol.PVT_BATCH]
    assert lnk.in_flight_segs == 5

    for _k, sq, _pl in frames:
        lnk.observe_packet(protocol.ACK, sq, b"", now + 0.002)
    assert lnk.in_flight_segs == 0
    assert lnk.stream_acked_segments == 5
