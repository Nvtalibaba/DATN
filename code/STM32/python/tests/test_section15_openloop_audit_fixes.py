from __future__ import annotations

import ctypes
import math
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import warnings
from pathlib import Path

import numpy as np
import pytest

from modules import dh_nghich, dh_thuan, manual, plot_data, protocol, telemetry_capture, thong_so_robot, trajectory, trajectory_legacy, views

_TESTS_DIR = Path(__file__).resolve().parent
_PYTHON_DIR = _TESTS_DIR.parent
_STM32_DIR = _PYTHON_DIR.parent
_ENCODER_DIR = _STM32_DIR / "stm" / "ENCODER"
_MAIN_C_PATH = _ENCODER_DIR / "Core" / "Src" / "main.c"
if str(_TESTS_DIR) not in sys.path:
    sys.path.insert(0, str(_TESTS_DIR))


def test_section15_sync_app_version_dtcm_hot_isr_and_bounded_waits():
    """Verify main.c line 1 passes tools/sync_app_version.py, hot ISR flags use ROBOT_ISR_DTCM, bounded waits, subslot ramp, and Mục 14 MDMA preserved."""
    sync_py = _ENCODER_DIR / "tools" / "sync_app_version.py"
    res = subprocess.run([sys.executable, "-B", str(sync_py)], cwd=str(_ENCODER_DIR), capture_output=True, text=True, timeout=15)
    assert res.returncode == 0, f"sync_app_version.py failed: {res.stderr}"

    src = _MAIN_C_PATH.read_text(encoding="utf-8")
    assert src.splitlines()[0].startswith("/* v460 */"), f"Expected /* v460 */ on line 1, got: {src.splitlines()[0]!r}"
    for tok in (
        "static volatile uint8_t cordic_selftest_ok ROBOT_ISR_DTCM;",
        "static volatile uint8_t mdma_wave_ok ROBOT_ISR_DTCM;",
        "static volatile uint32_t mdma_rt_transfers ROBOT_ISR_DTCM",
        "cordic_selftest_ok = 0u;",
        "mdma_wave_ok = 0u;",
        "mdma_rt_transfers = 0u;",
        "do_subslot_ramp",
        "feed_ramp_prev_q24",
        "feed_ramp_interp_active",
        "mdma_sync_drain_pending",
        "mdma_kick_wave_2d_to_sram1",
        "step_pin[AXES]={{GPIOE,9},{GPIOB,4},{GPIOD,12},{GPIOA,0},{GPIOC,6},{GPIOE,5}}",
        "dir_pin_bit[AXES]={1u<<0,1u<<1,1u<<3,1u<<4,1u<<5,1u<<6}",
        "brake_pin={GPIOB,14}",
    ):
        assert tok in src, f"Missing expected Mục 15/14 token in main.c: {tok}"

    assert "while(CORDIC->CSR & CORDIC_CSR_RRDY)" not in src
    assert "while(step_stream[p]->CR&DMA_SxCR_EN)" not in src
    assert "while(DMA2_Stream1->CR & DMA_SxCR_EN) {}" not in src

    # Check ENCODER.elf freshness & 0 ITCM veneers/aeabi regressions
    elf_path = _ENCODER_DIR / "Debug" / "ENCODER.elf"
    map_path = _ENCODER_DIR / "Debug" / "ENCODER.map"
    assert elf_path.is_file() and map_path.is_file()
    assert elf_path.stat().st_mtime >= _MAIN_C_PATH.stat().st_mtime - 1.0, "ENCODER.elf is older than main.c!"
    bat_text = (_ENCODER_DIR / "build_stm32.bat").read_text(encoding="utf-8", errors="ignore")
    m_gcc = re.search(r'set\s+"GCC_DIR=([^"]+)"', bat_text)
    nm_path = Path(m_gcc.group(1)) / "arm-none-eabi-nm.exe" if m_gcc else None
    if nm_path is None or not nm_path.is_file():
        found_nm = shutil.which("arm-none-eabi-nm.exe") or shutil.which("arm-none-eabi-nm")
        nm_path = Path(found_nm) if found_nm else None
    if nm_path is not None and nm_path.is_file():
        nm_res = subprocess.run([str(nm_path), "-n", str(elf_path)], capture_output=True, text=True, timeout=20, check=True)
        itcm_lines = [ln for ln in nm_res.stdout.splitlines() if ln.strip().startswith("0000")]
        veneers = [ln for ln in itcm_lines if "veneer" in ln.lower()]
        aeabi = [ln for ln in itcm_lines if "__aeabi_" in ln]
        assert not veneers and not aeabi, f"ITCM regression: veneers={veneers}, aeabi={aeabi}"


def test_section15_q46_0x2a_smooth_turning_point_apex_and_0x29_fifo_qfull_latch():
    """Verify ROBOT_PVT_Q46 (0x2A) accepts valid turning-point reversals (dp=0,v1!=0 & dp*v1<0) bit-exact vs 0x26, rejects bad v1 with NACK 5, and 0x29 latches queue_full at count=62."""
    from test_section12_host_q46_offload_and_mdma_runtime import _compile_runtime_dll, _free_dll

    apex_segs = [
        (1600, (0, 120, -80, 0, 1, -1), (64, 400, -300, 48, 80, -80), (-64, 400, -300, -48, -40, 40)),
        (1600, (2, -2, 0, 0, -1, 1), (-64, 400, -300, -48, -40, 40), (64, 0, 0, 48, 0, 0)),
        (2400, (-2, -118, 80, 0, 0, 0), (64, 0, 0, 48, 0, 0), (0, 0, 0, 0, 0, 0)),
    ]
    q46 = trajectory.precompute_q46_segments(apex_segs, as_arrays=True)
    assert bool(q46["fits_q46_wire"].all())

    wire_2a = protocol.pack_pvt_q46_frames(q46, start_seq=1, as_bytes=True)
    wire_26 = protocol.pack_pvt_frames_batch(apex_segs, start_seq=1, as_bytes=True)

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        lib = _compile_runtime_dll(td)
        try:
            def _exec(wire: bytes):
                lib.rt_reset_state()
                w = (ctypes.c_uint8 * len(wire)).from_buffer_copy(wire)
                tx = (ctypes.c_uint8 * 1024)()
                tn = lib.rt_feed_wire(w, len(wire), tx, 1024)
                dec = protocol.Decoder()
                replies = dec.feed(bytes(tx[:tn]))
                assert all(r[0] == protocol.ACK for r in replies), f"Unexpected NACK on valid apex segments: {replies}"
                cmd = (ctypes.c_int32 * 6)()
                wave = (ctypes.c_uint32 * (5 * 128))()
                for h in range(80):
                    busy = lib.rt_step_half(h & 1, wave, cmd)
                    if not busy and h > 6:
                        break
                return tuple(int(cmd[i]) for i in range(6))

            cmd_2a = _exec(wire_2a)
            assert cmd_2a == (0, 0, 0, 0, 0, 0), f"Expected 0 closed-loop drift on 0x2A apex segments, got {cmd_2a}"
            # Legacy 0x26 intentionally keeps pvt_hermite_peak_ok monotonicity lock (test_open_loop_pvt_zvd_toppra) while 0x2A supports smooth turning-point apexes
            lib.rt_reset_state()
            tn_26 = lib.rt_feed_wire((ctypes.c_uint8 * len(wire_26)).from_buffer_copy(wire_26), len(wire_26), (tx26 := (ctypes.c_uint8 * 1024)()), 1024)
            rep_26 = protocol.Decoder().feed(bytes(tx26[:tn_26]))
            assert rep_26 and all(r[0] == protocol.NACK and r[2][0] == 5 for r in rep_26)

            # Verify spoofed v1 endpoint mismatch on 0x2A is rejected with NACK 5!
            bad_pl = bytearray(protocol.pvt_q46_payload(
                1600, 1000, (0, 120, -80, 0, 1, -1), (9000, 400, -300, -48, -40, 40),
                tuple(int(x) for x in q46["vel_q46"][0]),
                tuple(int(x) for x in q46["acc_q46"][0]),
                tuple(int(x) for x in q46["jrk_q46"][0]),
            ))
            lib.rt_reset_state()
            w_bad = protocol.frame(protocol.PVT_Q46, 77, bytes(bad_pl))
            tx_b = (ctypes.c_uint8 * 256)()
            tn_b = lib.rt_feed_wire((ctypes.c_uint8 * len(w_bad)).from_buffer_copy(w_bad), len(w_bad), tx_b, 256)
            rep_b = protocol.Decoder().feed(bytes(tx_b[:tn_b]))
            assert len(rep_b) == 1 and rep_b[0][0] == protocol.NACK and rep_b[0][2][0] == 5

            # Verify FIFO latch when count == 62 and a 3-segment 0x29 batch arrives followed by a 1-segment 0x29 packet!
            lib.rt_reset_state()
            seg1 = [(800, (10, 0, 0, 0, 0, 0), (40, 0, 0, 0, 0, 0), (40, 0, 0, 0, 0, 0))]
            w62 = protocol.pack_pvt_frames_batch(seg1 * 62, start_seq=1, as_bytes=True)
            tx = (ctypes.c_uint8 * 2048)()
            tn = lib.rt_feed_wire((ctypes.c_uint8 * len(w62)).from_buffer_copy(w62), len(w62), tx, 2048)
            acks62 = protocol.Decoder().feed(bytes(tx[:tn]))
            assert len(acks62) == 62 and all(a[0] == protocol.ACK for a in acks62)

            f_batch3 = protocol.frame(protocol.PVT_BATCH, 100, protocol.pvt_batch_payload(seg1 * 3))
            f_batch1 = protocol.frame(protocol.PVT_BATCH, 101, protocol.pvt_batch_payload(seg1 * 1))
            burst = f_batch3 + f_batch1
            tn2 = lib.rt_feed_wire((ctypes.c_uint8 * len(burst)).from_buffer_copy(burst), len(burst), tx, 2048)
            rep2 = protocol.Decoder().feed(bytes(tx[:tn2]))
            assert len(rep2) == 2
            assert rep2[0][0] == protocol.NACK and rep2[0][2][0] == 4
            assert rep2[1][0] == protocol.NACK and rep2[1][2][0] == 4, "Trailing 1-seg packet jumped ahead out-of-order after 3-seg NACK 4!"
        finally:
            _free_dll(lib)
            del lib


def test_section15_subslot_2_5us_feed_ramp_c_runtime_zero_drift():
    """Verify do_subslot_ramp smooth 2.5 us feed interpolation under dynamic FEED_OVERRIDE switches completes 0x2A with zero step drift."""
    from test_section12_host_q46_offload_and_mdma_runtime import _compile_runtime_dll, _free_dll

    spd = np.asarray(thong_so_robot.steps_per_degree_for_ppr(400.0), dtype=np.float64)
    q0 = np.asarray(thong_so_robot.Q_HOME_DO, dtype=np.float64)
    q_arr = np.vstack([
        q0,
        q0 + np.array([1.2, -0.8, 0.5, 0.6, -0.4, 1.0]),
        q0 + np.array([2.5, -1.4, 0.9, 1.0, -0.6, 1.8]),
        q0 + np.array([2.5, -1.4, 0.9, 1.0, -0.6, 1.8]),
    ])
    segs = trajectory.to_pvt_segments(q_arr, spd, dt_s=0.020, max_rate=(200000.0, 200000.0, 200000.0, 50000.0, 50000.0, 50000.0))
    expected_dp = tuple(int(x) for x in np.sum([s[1] for s in segs], axis=0))
    wire_2a = protocol.pack_pvt_q46_frames(segs, start_seq=1, as_bytes=True)

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        lib = _compile_runtime_dll(td)
        try:
            lib.rt_reset_state()
            tx = (ctypes.c_uint8 * 2048)()
            tn = lib.rt_feed_wire((ctypes.c_uint8 * len(wire_2a)).from_buffer_copy(wire_2a), len(wire_2a), tx, 2048)
            acks = protocol.Decoder().feed(bytes(tx[:tn]))
            assert len(acks) == len(segs) and all(a[0] == protocol.ACK for a in acks)

            init_w = (ctypes.c_uint32 * (5 * 256))()
            lib.rt_start_pvt(init_w)
            half_w = (ctypes.c_uint32 * (5 * 128))()
            cmd6 = (ctypes.c_int32 * 6)()
            ov_seq = {
                1: protocol.frame(protocol.FEED_OVERRIDE, 80, struct.pack("<H", 500)),
                3: protocol.frame(protocol.FEED_OVERRIDE, 81, struct.pack("<H", 1400)),
                6: protocol.frame(protocol.FEED_OVERRIDE, 82, struct.pack("<H", 1000)),
            }
            for step_i in range(2500):
                if step_i in ov_seq:
                    b = ov_seq[step_i]
                    lib.rt_feed_wire((ctypes.c_uint8 * len(b)).from_buffer_copy(b), len(b), tx, 2048)
                more = lib.rt_step_half(step_i & 1, half_w, cmd6)
                if not more:
                    break
            assert not more and tuple(int(cmd6[i]) for i in range(6)) == expected_dp
        finally:
            _free_dll(lib)
            del lib


def test_section15_exact_6dof_gravity_compliance_ff_alpha2_so3_and_dh_lru_isolation():
    """Verify exact 6-DOF CAD dU/dq gravity (including J4 torsion), >99% open-loop Z-sag cancellation, alpha^2 safe feed limit, SO(3) C2 spline, and DH d6 LRU isolation."""
    try:
        thong_so_robot.set_active_dh_profile("standard_136")
        q_test = np.array([22.0, 35.0, -20.0, 65.0, -55.0, 30.0], dtype=np.float64)
        tau_ana = trajectory.compute_gravity_torque_nm_batch(q_test, payload_mass_kg=0.50, g_m_s2=9.80665)
        assert abs(float(tau_ana[3])) > 0.05, f"Expected non-zero J4 wrist torsion, got {tau_ana}"

        def _pot_u(qd: np.ndarray) -> float:
            pts_m = dh_thuan.fk_all_joints_batch(np.radians(qd)[None, :], return_transforms=False)[0] * 1e-3
            m = thong_so_robot.CAD_LINK_MASSES_KG
            c_u = 0.5 * (pts_m[1] + pts_m[2])
            c_e = pts_m[2]
            c_f = 0.5 * (pts_m[2] + pts_m[4])
            c_w4 = pts_m[4]
            c_w5 = 0.5 * (pts_m[4] + pts_m[6])
            return 9.80665 * (m[1] * c_u[2] + m[2] * c_e[2] + m[3] * c_f[2] + m[4] * c_w4[2] + (m[5] + 0.50) * c_w5[2])

        h = 1e-5
        tau_fd = np.zeros(6)
        for j in range(6):
            dq = np.zeros(6)
            dq[j] = h
            tau_fd[j] = (_pot_u(q_test + dq) - _pot_u(q_test - dq)) / (2.0 * math.radians(h))
        assert float(np.max(np.abs(tau_ana - tau_fd))) < 1e-6

        # Open-loop harmonic compliance FF cancels > 99% vertical Z sag while keeping exact endpoints
        t_col = np.linspace(0.0, 1.0, 101)
        q_path = np.column_stack([
            np.zeros(101),
            90.0 - 45.0 * np.sin(np.pi * t_col),
            -20.0 * np.sin(np.pi * t_col),
            35.0 * np.sin(np.pi * t_col),
            -90.0 + 35.0 * np.sin(np.pi * t_col),
            np.zeros(101),
        ])
        q_cmd_ff = trajectory.apply_openloop_torsional_compliance_ff(q_path, dt_s=0.01, scale=1.0, preserve_endpoints=True)
        assert np.allclose(q_cmd_ff[0], q_path[0], atol=0.0) and np.allclose(q_cmd_ff[-1], q_path[-1], atol=0.0)
        mid = 50
        qdd_mid = (q_path[mid + 1] - 2.0 * q_path[mid] + q_path[mid - 1]) / (0.01 * 0.01)
        dq_sag_raw = trajectory.compute_openloop_harmonic_deflection_deg(q_path[mid], qdd_deg_s2=qdd_mid, q_ref_deg=q_path[0], payload_mass_kg=0.35)
        dq_sag_ff = trajectory.compute_openloop_harmonic_deflection_deg(q_cmd_ff[mid], qdd_deg_s2=qdd_mid, q_ref_deg=q_path[0], payload_mass_kg=0.35)
        z_nom = float(dh_thuan.fk_all(np.radians(q_path[mid]))[-1, 2, 3])
        z_uncomp = float(dh_thuan.fk_all(np.radians(q_path[mid] - dq_sag_raw))[-1, 2, 3])
        z_comp = float(dh_thuan.fk_all(np.radians(q_cmd_ff[mid] - dq_sag_ff))[-1, 2, 3])
        assert abs(z_comp - z_nom) < 0.01 * abs(z_uncomp - z_nom)

        # Alpha^2 safe feed override limit drops quadratically on high-acceleration trajectories
        pts_hi_acc = [(k * 0.01, float(20.0 * math.sin(6.0 * k * 0.01)), 90.0, 0.0, 0.0, -90.0, 0.0) for k in range(80)]
        pct_hi = trajectory.compute_trajectory_safe_feed_override_max_pct(pts_hi_acc, pulses_per_rev=400.0, max_pct=150.0)
        assert 5.0 <= pct_hi < 150.0, f"Expected alpha^2 safe feed override < 150% for aggressive trajectory, got {pct_hi}"

        # SO(3) C2 quaternion interpolation stays on S^3 (||q||==1) and sharp corner locks smoothly
        q_knots = np.array([
            [1.0, 0.0, 0.0, 0.0],
            [math.cos(0.15), math.sin(0.15), 0.0, 0.0],
            [math.cos(0.30), math.sin(0.30), 0.0, 0.0],
            [math.cos(0.30), 0.0, math.sin(0.30), 0.0],
        ], dtype=np.float64)
        arc_exp = np.array([0.0, 1.0, 2.0, 3.0], dtype=np.float64)
        c_eval = np.linspace(0.0, 3.0, 61)
        q_so3, idx_so3, u_so3 = trajectory_legacy._interp_quats_so3_c2(c_eval, arc_exp, q_knots, np)
        assert q_so3.shape == (61, 4) and len(idx_so3) == 61 and len(u_so3) == 61
        assert float(np.max(np.abs(np.linalg.norm(q_so3, axis=1) - 1.0))) < 1e-12

        # Verify Cartesian TCP Jog helper plan_cartesian_jog moves FK TCP cleanly by +2.0 mm in X with finite C2 S-curve segments
        spd = thong_so_robot.steps_per_degree_for_ppr(4000.0)
        q_home_jog = list(thong_so_robot.Q_HOME_DO)
        if hasattr(manual, "plan_cartesian_jog"):
            tgt_jog, pts_jog, segs_jog = manual.plan_cartesian_jog(q_home_jog, delta_xyz_mm=(2.0, 0.0, 0.0), scales=spd)
            T_start = dh_thuan.fk_all(np.radians(q_home_jog))[-1]
            T_end = dh_thuan.fk_all(np.radians(tgt_jog))[-1]
            assert float(abs((T_end[0, 3] - T_start[0, 3]) - 2.0)) < 1e-3 and len(pts_jog) >= 2 and len(segs_jog) >= 1

        # Verify DH d6 profile switch invalidates/isolates Section 13 _IK_GEOM_LRU_CACHE
        P_in = np.array([[230.0, -20.0, 150.0], [240.0, 0.0, 150.0], [250.0, 20.0, 150.0]], dtype=np.float64)
        RPY_in = np.array([[0.0, 180.0, 0.0], [0.0, 180.0, 0.0], [0.0, 180.0, 0.0]], dtype=np.float64)
        raw_d2 = {
            "input_P": P_in,
            "input_RPY": RPY_in,
            "input_rows": [2, 3, 4],
            "is_6d_orient": True,
            "worksheet": "D2",
            "xyz_columns": ("X", "Y", "Z"),
            "removed_duplicate_rows": [],
        }
        info_136: dict = {}
        pts_136 = trajectory.excel_cycle(None, 5.0, steps_per_degree=spd, info=info_136, max_rate=24000.0, max_accel=72000.0, pulses_per_rev=4000.0, allow_above_hardware=True, raw_data=raw_d2)
        thong_so_robot.set_active_dh_profile("solidworks_2024_brush_258")
        info_258: dict = {}
        pts_258 = trajectory.excel_cycle(None, 5.0, steps_per_degree=spd, info=info_258, max_rate=24000.0, max_accel=72000.0, pulses_per_rev=4000.0, allow_above_hardware=True, raw_data=raw_d2)
        assert info_258.get("ik_cache_hit") is False, "Expected IK cache miss after switching d6 from 136.0 to 258.62 mm!"
        mid_q_136 = np.asarray(pts_136[len(pts_136) // 2][1:7], dtype=np.float64)
        mid_q_258 = np.asarray(pts_258[len(pts_258) // 2][1:7], dtype=np.float64)
        assert float(np.max(np.abs(mid_q_136 - mid_q_258))) > 1.0
    finally:
        thong_so_robot.set_active_dh_profile("standard_136")


def test_section15_pause_under_feed_override_zero_phase_jump_teach_and_ui_glyphs():
    """Verify PAUSE under Feed Override=50% freezes virtual phase cleanly, Teach Undo/Export/Import works, Mục 15 UI controls exist, and 0 Glyph warnings."""
    import tkinter as tk
    import realtime

    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        root = realtime.create_root()
        root.withdraw()
        try:
            app = realtime.App(root)
            # Verify Mục 15 UI controls present cleanly
            assert hasattr(app, "compliance_ff_var") and hasattr(app, "compliance_ff_selector")
            assert hasattr(app, "cart_jog_buttons") and len(app.cart_jog_buttons) >= 6
            assert hasattr(app, "jog_cartesian_openloop")
            assert hasattr(app, "teach_pop_last_waypoint")
            assert hasattr(app, "teach_export_waypoints")
            assert hasattr(app, "teach_import_waypoints")
            assert "standard_136" in thong_so_robot.DH_PROFILES
            assert "solidworks_2024_brush_258" in thong_so_robot.DH_PROFILES

            pts = [(k * 0.1, float(k), 90.0, 0.0, 0.0, -90.0, 0.0) for k in range(51)]
            app.points = pts
            app.running = True
            app.run_started_at = 100.0
            app._feed_override_pct = 50.0
            app._feed_override_touched_in_run = True

            q_before = app._planned_at(104.0)  # 4.0s physical * 0.50 = 2.0s virtual -> q0 == 20.0 deg
            assert q_before is not None and abs(q_before[0] - 20.0) < 0.25

            app.paused = True
            app.t_paused = 4.0
            app._pause_started_at = 104.0
            q_paused = app._planned_at(108.0)
            assert q_paused is not None and abs(q_paused[0] - 20.0) < 0.25, (
                f"PAUSE under 50% Feed Override jumped virtual phase to physical t_paused: {q_paused[0]} vs 20.0!"
            )

            app.paused = False
            app.t_paused = None
            app._pause_started_at = None
            app._pause_duration_accum = 4.0
            q_resumed = app._planned_at(108.2)
            assert q_resumed is not None and abs(q_resumed[0] - 21.0) < 0.35

            app.running = False
            app.teach_waypoints = []
            app.commanded = [0, 7000, 0, 0, -5250, 0]
            app.teach_add_current_pose()
            app.commanded = [200, 7200, -100, 50, -5100, 100]
            app.teach_add_current_pose()
            assert len(app.teach_waypoints) == 2
            with tempfile.TemporaryDirectory() as td:
                jp = Path(td) / "teach_test.json"
                assert app.teach_export_waypoints(jp) == 2
                assert app.teach_pop_last_waypoint() == 1
                assert app.teach_import_waypoints(jp) == 2
        finally:
            try:
                app.shutdown()
            except Exception:
                pass
            try:
                root.destroy()
            except Exception:
                pass

    glyph_warns = [w for w in caught if "Glyph" in str(w.message)]
    assert not glyph_warns, f"Unexpected Matplotlib Glyph warnings: {glyph_warns}"


def test_section15_m14_optimizations_preserved_and_zero_cache_junk():
    """Verify Mục 15 integration did NOT erase any Mục 14 optimization (manual.plan_manual_pvt <= 40 segs, fast replay < 20ms, Zero Pinout Change, 0 caches)."""
    spd = thong_so_robot.steps_per_degree_for_ppr(400.0)
    q0 = list(thong_so_robot.Q_HOME_DO)
    q1 = [q0[0] + 45.0, q0[1] - 25.0, q0[2] + 30.0, q0[3] - 18.0, q0[4] + 12.0, q0[5] - 36.0]
    t0 = time.perf_counter()
    _, segs = manual.plan_manual_pvt(q0, q1, spd, [90.0] * 6, [250.0] * 6, allow_above_hardware=True, adaptive_coalesce=True)
    dt_ms = (time.perf_counter() - t0) * 1000.0
    assert dt_ms < 2.5 and len(segs) <= 40
    expected_dp = tuple(int(round(q1[i] * spd[i])) - int(round(q0[i] * spd[i])) for i in range(6))
    assert tuple(sum(int(s[1][ax]) for s in segs) for ax in range(6)) == expected_dp

    # Fast JSONL replay still < 20 ms for 5k STATUS
    s57 = protocol.STATUS_STRUCT
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        p = Path(td) / "m15_fast5k.jsonl"
        cap = telemetry_capture.Capture(p, batch_size=256)
        try:
            pl = s57.pack(1000, 1, 0, 1, 2, 3, 4, 5, 6, 1, 2, 3, 4, 5, 6, 0x8001, 10)
            for i in range(5000):
                assert cap.packet(protocol.STATUS, i & 0xFF, pl, 10.0 + i * 0.01)
                if i == 2499:
                    cap.flush()
            cap.flush()
        finally:
            cap.close()
        _ = telemetry_capture.replay_capture_status_stream(p)  # warm lazy imports before timing
        dt_rep = float("inf")
        out = {}
        for _ in range(2):
            t_r0 = time.perf_counter()
            out = telemetry_capture.replay_capture_status_stream(p)
            dt_rep = min(dt_rep, (time.perf_counter() - t_r0) * 1000.0)
        assert len(out["uptime_ms"]) == 5000 and dt_rep < 20.0, f"5k fast replay regressed: {dt_rep:.2f}ms"

    junk = [d for d in _STM32_DIR.rglob("*") if d.is_dir() and d.name in ("__pycache__", ".pytest_cache")]
    assert not junk, f"Unexpected cache directories: {junk}"


def test_section15_manual_cartesian_jog_and_realtime_0x2a_sync():
    """Verify open-loop Cartesian TCP Jog (XYZ/RPY) integrates cleanly with 0x2A Q46 streaming and plan_manual_pvt without breaking Mục 14."""
    import realtime

    spd = thong_so_robot.steps_per_degree_for_ppr(400.0)
    q_home = list(thong_so_robot.Q_HOME_DO)
    assert hasattr(manual, "plan_cartesian_jog"), "Missing manual.plan_cartesian_jog from Mục 15"
    tgt_deg, pts_jog, segs_jog = manual.plan_cartesian_jog(q_home, delta_xyz_mm=(0.0, 0.0, 3.0), scales=spd)
    T0 = dh_thuan.fk_all(np.radians(q_home))[-1]
    T1 = dh_thuan.fk_all(np.radians(tgt_deg))[-1]
    assert abs(float(T1[2, 3] - T0[2, 3]) - 3.0) < 1e-3 and len(pts_jog) >= 2 and len(segs_jog) >= 1

    root = realtime.create_root()
    root.withdraw()
    planned_targets = []
    try:
        app = realtime.App(root)
        app.running = False
        app.homed = True
        app.commanded = [int(round(q_home[i] * spd[i])) for i in range(6)]
        app._plan_to = lambda target: (planned_targets.append(list(target)), True)[1]
        ok = app.jog_cartesian_openloop(dx_mm=2.5, dy_mm=-1.5, dz_mm=0.0)
        assert ok is True and len(planned_targets) == 1
        T2 = dh_thuan.fk_all(np.radians(planned_targets[0]))[-1]
        assert abs(float(T2[0, 3] - T0[0, 3]) - 2.5) < 1e-3
        assert abs(float(T2[1, 3] - T0[1, 3]) + 1.5) < 1e-3
    finally:
        try:
            app.shutdown()
        except Exception:
            pass
        try:
            root.destroy()
        except Exception:
            pass


def test_section15_encoder_1000ppr_x4_ti12_4000_cpr_and_decoupled_step_400_4000():
    """Verify 1000 PPR motor disc x4 TI12 STM32H723 timers = 4000 counts/rev shaft, decoupled from 400 vs 4000 STEP microstepping in trajectory/manual."""
    ioc_path = _ENCODER_DIR / "ENCODER.ioc"
    ioc_txt = ioc_path.read_text(encoding="utf-8", errors="ignore")
    main_src = _MAIN_C_PATH.read_text(encoding="utf-8", errors="ignore")

    for tim_name, expected_period in (
        ("TIM1", "65535"),
        ("TIM2", "4294967295"),
        ("TIM3", "65535"),
        ("TIM4", "65535"),
        ("TIM23", "4294967295"),
        ("TIM24", "4294967295"),
    ):
        assert f"{tim_name}.EncoderMode=TIM_ENCODERMODE_TI12" in ioc_txt
        assert f"{tim_name}.Prescaler=0" in ioc_txt
        assert f"{tim_name}.Period={expected_period}" in ioc_txt

    assert "t->CCER=0; t->SMCR=TIM_SMCR_SMS_0|TIM_SMCR_SMS_1; /* encoder mode TI12 */" in main_src
    assert "#define ENC_16BIT_MASK 0x0Du" in main_src

    # Physical optical disc 1000 PPR (channel A + B) x4 quadrature TI12 = 4000 counts/motor-rev
    physical_disc_ppr = 1000
    ti12_quadrature_factor = 4
    motor_cpr = physical_disc_ppr * ti12_quadrature_factor
    assert motor_cpr == 4000
    assert thong_so_robot.MOTOR_ENCODER_OPTICAL_PPR == 1000.0
    assert thong_so_robot.ENCODER_QUADRATURE_MULT == 4
    assert thong_so_robot.ENCODER_COUNTS_PER_REV == 4000.0

    enc_scales = tuple(motor_cpr * r / 360.0 for r in thong_so_robot.GEAR_RATIOS)
    assert thong_so_robot.ENCODER_COUNTS_PER_DEG == pytest.approx(enc_scales, rel=1e-12)
    assert thong_so_robot.encoder_counts_per_degree() == pytest.approx(enc_scales, rel=1e-12)
    spd_400 = thong_so_robot.steps_per_degree_for_ppr(400.0)
    spd_4000 = thong_so_robot.steps_per_degree_for_ppr(4000.0)
    for ax in range(6):
        assert math.isclose(spd_4000[ax], enc_scales[ax], rel_tol=1e-12)
        assert math.isclose(enc_scales[ax] / spd_400[ax], 10.0, rel_tol=1e-12)

    # Rotate every motor +1 mechanical rev -> exact joint angle delta = 360 / ratio_i
    q0 = list(thong_so_robot.Q_HOME_DO)
    dq_1rev = [360.0 / r for r in thong_so_robot.GEAR_RATIOS]
    q1 = [q0[i] + dq_1rev[i] for i in range(6)]
    enc_counts_1rev = [int(round(dq_1rev[i] * enc_scales[i])) for i in range(6)]
    assert enc_counts_1rev == [4000] * 6

    _, segs_400 = manual.plan_manual_pvt(q0, q1, spd_400, [40.0] * 6, [120.0] * 6, allow_above_hardware=True)
    _, segs_4000 = manual.plan_manual_pvt(q0, q1, spd_4000, [40.0] * 6, [120.0] * 6, allow_above_hardware=True)
    tot_400 = [sum(int(s[1][ax]) for s in segs_400) for ax in range(6)]
    tot_4000 = [sum(int(s[1][ax]) for s in segs_4000) for ax in range(6)]
    assert tot_400 == [400] * 6
    assert tot_4000 == [4000] * 6
    assert all(math.isclose(tot_400[i] / spd_400[i], enc_counts_1rev[i] / enc_scales[i], abs_tol=1e-9) for i in range(6))

    # trajectory.to_pvt_segments produces exact 400 vs 4000 step counts representing identical joint trajectory
    t_arr = np.linspace(0.0, 0.2, 11)[:, None] / 0.2
    q_traj = np.asarray(q0, dtype=np.float64)[None, :] + t_arr * np.asarray(dq_1rev, dtype=np.float64)[None, :]
    pvt_400 = trajectory.to_pvt_segments(q_traj, spd_400, dt_s=0.020)
    pvt_4000 = trajectory.to_pvt_segments(q_traj, spd_4000, dt_s=0.020)
    assert [sum(int(s[1][ax]) for s in pvt_400) for ax in range(6)] == [400] * 6
    assert [sum(int(s[1][ax]) for s in pvt_4000) for ax in range(6)] == [4000] * 6


def test_section15_realtime_step400_vs_enc4000_tracking_rms_and_plot_views_zero_scale_skew():
    """Verify realtime.App, plot_data.compute_tracking_rms_deg & views decode exact joint deg with 0 10x/4x skew even when step_scale (400) != enc_scale (4000 x4)."""
    import realtime

    root = realtime.create_root()
    root.withdraw()
    try:
        app = realtime.App(root)
        # Default startup scales: STEP = 400*r/360, ENCODER (TI12 x4 on 1000 PPR) = 4000*r/360
        expected_step400 = [400.0 * r / 360.0 for r in thong_so_robot.GEAR_RATIOS]
        expected_enc4000 = [4000.0 * r / 360.0 for r in thong_so_robot.GEAR_RATIOS]
        assert [float(v.get()) for v in app.step_entry] == [pytest.approx(x, rel=1e-5) for x in expected_step400]
        assert [float(v.get()) for v in app.encoder_entry] == [pytest.approx(x, rel=1e-5) for x in expected_enc4000]

        fw_ver = int(getattr(realtime, "FIRMWARE_VERSION", 12))
        s57 = protocol.STATUS_STRUCT
        home_deg = tuple(float(x) for x in thong_so_robot.Q_HOME_DO)
        dq_1rev = tuple(360.0 / float(r) for r in thong_so_robot.GEAR_RATIOS)
        target_1rev_deg = tuple(home_deg[i] + dq_1rev[i] for i in range(6))

        # Case A: step_scale = 400*r/360 (10x smaller than enc_scale = 4000*r/360)
        app.running = True
        app.run_started_at = 10.0
        app.points = [(0.0, *home_deg), (1.0, *target_1rev_deg)]
        app.history.clear()
        for step_k, frac in ((0, 0.0), (1, 0.5), (2, 1.0)):
            cmd_raw = tuple(int(round((home_deg[i] + frac * dq_1rev[i]) * expected_step400[i])) for i in range(6))
            enc_raw = tuple(int(round((frac * dq_1rev[i]) * expected_enc4000[i])) for i in range(6))
            pl = s57.pack(1000 + int(round(frac * 1000)), 0x03, 0, *enc_raw, *cmd_raw, 0x8000, fw_ver)
            app._status(pl, 10.0 + frac, defer_ui=True)

        assert all(abs(app.last_target[i] - target_1rev_deg[i]) < 1e-3 for i in range(6))
        assert all(abs(app.last_actual[i] - target_1rev_deg[i]) < 1e-3 for i in range(6))
        rms_a, peak_a = app.plot_data.compute_tracking_rms_deg(window=10)
        rms_pd, peak_pd = plot_data.compute_tracking_rms_deg(app.history, window=10)
        assert rms_a < 1e-3 and peak_a < 1e-3 and rms_pd < 1e-3 and peak_pd < 1e-3

        # Inject calibrated +20 TI12 encoder count lag on J6 (r=1 -> 20 / 11.111111 = 1.800 deg)
        cmd_lag = tuple(int(round(target_1rev_deg[i] * expected_step400[i])) for i in range(6))
        enc_lag = [int(round(dq_1rev[i] * expected_enc4000[i])) for i in range(6)]
        enc_lag[5] += 20
        pl_lag = s57.pack(2020, 0x03, 0, *enc_lag, *cmd_lag, 0x8000, fw_ver)
        app._status(pl_lag, 11.02, defer_ui=True)
        rms_1, peak_1 = plot_data.compute_tracking_rms_deg(app.last_target, app.last_actual)
        assert math.isclose(peak_1, 20.0 / expected_enc4000[5], rel_tol=1e-4, abs_tol=1e-4)

        # Case B: switch HBS57 DIP to 4000 steps/rev (step_scale == enc_scale = 4000*r/360)
        app.history.clear()
        for i, v in enumerate(app.step_entry):
            v.set(f"{expected_enc4000[i]:.6f}")
        app._last_rendered_cmd_raw = None
        app._last_cmd_raw = None
        app._last_act_raw = None
        cmd_4k = tuple(int(round(target_1rev_deg[i] * expected_enc4000[i])) for i in range(6))
        enc_4k = tuple(int(round(dq_1rev[i] * expected_enc4000[i])) for i in range(6))
        pl_4k = s57.pack(2000, 0x03, 0, *enc_4k, *cmd_4k, 0x8000, fw_ver)
        app._status(pl_4k, 11.0, defer_ui=True)
        assert all(abs(app.last_target[i] - target_1rev_deg[i]) < 1e-3 for i in range(6))
        assert all(abs(app.last_actual[i] - target_1rev_deg[i]) < 1e-3 for i in range(6))
        rms_b, peak_b = app.plot_data.compute_tracking_rms_deg(window=10)
        assert rms_b < 1e-3 and peak_b < 1e-3

        # 3D views trajectory normalization stays invariant between 400 and 4000 PPR step scale trajectories
        pts400, _ = manual.plan_manual(home_deg, target_1rev_deg, expected_step400, [40.0] * 6, [120.0] * 6, allow_above_hardware=True)
        pts4000, _ = manual.plan_manual(home_deg, target_1rev_deg, expected_enc4000, [40.0] * 6, [120.0] * 6, allow_above_hardware=True)
        p400 = views._normalize_trajectory_points_for_3d(pts400)
        p4000 = views._normalize_trajectory_points_for_3d(pts4000)
        assert p400 is not None and p4000 is not None and len(p400) == 3 and len(p4000) == 3
        assert np.allclose(p400[0][-1], p4000[0][-1], atol=1e-3) and np.allclose(p400[2][-1], p4000[2][-1], atol=1e-3)
    finally:
        try:
            app.shutdown()
        except Exception:
            pass
        try:
            root.destroy()
        except Exception:
            pass
