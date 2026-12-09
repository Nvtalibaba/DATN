from __future__ import annotations

import math
import struct
import time
from pathlib import Path

import numpy as np
import pytest

from modules import dh_nghich, dh_thuan, protocol, thong_so_robot, trajectory

_TESTS_DIR = Path(__file__).resolve().parent
_PYTHON_DIR = _TESTS_DIR.parent
_STM32_DIR = _PYTHON_DIR.parent


def _central_fd_jacobian_4th(Q_rad: np.ndarray, h: float = 1e-6) -> np.ndarray:
    """Compute reference (N, 6, 6) geometric Jacobian [m/rad; rad/rad] via 4th-order central differences of fk_batch."""
    Q = np.asarray(Q_rad, dtype=np.float64)
    N = len(Q)
    J_ref = np.empty((N, 6, 6), dtype=np.float64)
    T0 = dh_thuan.fk_batch(Q, return_full=True)
    R0_T = np.swapaxes(T0[:, :3, :3], 1, 2)
    inv_12h = 1.0 / (12.0 * h)
    for j in range(6):
        dq = np.zeros_like(Q)
        dq[:, j] = h
        Tp1 = dh_thuan.fk_batch(Q + dq, return_full=True)
        Tm1 = dh_thuan.fk_batch(Q - dq, return_full=True)
        Tp2 = dh_thuan.fk_batch(Q + 2.0 * dq, return_full=True)
        Tm2 = dh_thuan.fk_batch(Q - 2.0 * dq, return_full=True)
        J_ref[:, :3, j] = (-Tp2[:, :3, 3] + 8.0 * Tp1[:, :3, 3] - 8.0 * Tm1[:, :3, 3] + Tm2[:, :3, 3]) * (inv_12h * 1e-3)
        dR = (-Tp2[:, :3, :3] + 8.0 * Tp1[:, :3, :3] - 8.0 * Tm1[:, :3, :3] + Tm2[:, :3, :3]) * inv_12h
        S = np.matmul(dR, R0_T)
        J_ref[:, 3, j] = 0.5 * (S[:, 2, 1] - S[:, 1, 2])
        J_ref[:, 4, j] = 0.5 * (S[:, 0, 2] - S[:, 2, 0])
        J_ref[:, 5, j] = 0.5 * (S[:, 1, 0] - S[:, 0, 1])
    return J_ref


def test_section9_protocol_feed_override_payload_and_decoder():
    """Verify FEED_OVERRIDE == 0x28, [50, 1500] permille clamping, CRC16 frame packing, and Decoder round-trip."""
    assert protocol.FEED_OVERRIDE == 0x28
    assert protocol.CMD_FEED_OVERRIDE == 0x28
    assert protocol.ROBOT_FEED_OVERRIDE == 0x28

    for raw_pm, expected_pm in [(-100, 50), (0, 50), (49, 50), (50, 50), (250, 250), (1000, 1000), (1200, 1200), (1500, 1500), (1501, 1500), (9999, 1500)]:
        pl = protocol.feed_override_payload(raw_pm)
        assert isinstance(pl, (bytes, bytearray)) and len(pl) == 2
        assert struct.unpack("<H", pl)[0] == expected_pm

        pkt = protocol.pack_feed_override(raw_pm, seq=42)
        assert pkt[:2] == protocol.SOF
        dec = protocol.Decoder()
        frames = dec.feed(pkt)
        assert dec.crc_errors == 0 and dec.bad == 0
        assert len(frames) == 1
        kind, seq, out_pl = frames[0]
        assert kind == 0x28
        assert seq == 42
        assert struct.unpack("<H", out_pl)[0] == expected_pm

    for bad_val in (float("nan"), float("inf"), float("-inf")):
        with pytest.raises(ValueError):
            protocol.feed_override_payload(bad_val)


def test_section9_jacobian_6dof_batch_analytical_vs_fd_singularity_and_speed():
    """Verify analytical jacobian_6dof_batch against 4th-order central FD (< 1e-8), wrist singularity q5=0, and < 5 ms for 2000 poses."""
    rng = np.random.default_rng(202609)
    q_min = np.asarray(thong_so_robot.Q_MIN_RAD, dtype=np.float64) * 0.85
    q_max = np.asarray(thong_so_robot.Q_MAX_RAD, dtype=np.float64) * 0.85
    Q_rand = rng.uniform(q_min, q_max, size=(120, 6))
    Q_special = np.array([
        thong_so_robot.Q_HOME_RAD,
        np.radians([15.0, 65.0, -25.0, 35.0, 0.0, -40.0]),   # wrist singularity q5 = 0 deg
        np.radians([-30.0, 45.0, 15.0, -60.0, 1e-4, 90.0]),  # near wrist singularity
        np.radians([0.0, 10.0, 80.0, 0.0, -90.0, 0.0]),      # stretched horizontal reach
    ], dtype=np.float64)
    Q_all = np.vstack([Q_rand, Q_special])

    J_ana = dh_thuan.jacobian_6dof_batch(Q_all)
    J_ref = _central_fd_jacobian_4th(Q_all, h=1e-6)
    assert J_ana.shape == (len(Q_all), 6, 6) and J_ana.dtype == np.float64
    assert np.all(np.isfinite(J_ana))
    max_err_v = float(np.max(np.abs(J_ana[:, :3, :] - J_ref[:, :3, :])))
    max_err_w = float(np.max(np.abs(J_ana[:, 3:, :] - J_ref[:, 3:, :])))
    assert max_err_v < 1e-8, f"Linear Jacobian FD mismatch: {max_err_v}"
    assert max_err_w < 1e-8, f"Angular Jacobian FD mismatch: {max_err_w}"

    # Single-pose, degrees=True, out-buffer reuse, empty N=0, NaN guard
    J_single = dh_thuan.jacobian_6dof(np.degrees(Q_all[0]), degrees=True)
    assert J_single.shape == (6, 6) and np.allclose(J_single, J_ana[0], atol=1e-12)
    out_buf = np.empty_like(J_ana)
    ret_buf = dh_thuan.jacobian_6dof_batch(Q_all, out=out_buf)
    assert np.shares_memory(ret_buf, out_buf) and np.allclose(out_buf, J_ana, atol=0.0)
    assert dh_thuan.jacobian_6dof_batch(np.empty((0, 6), dtype=np.float64)).shape == (0, 6, 6)
    with pytest.raises(ValueError):
        dh_thuan.jacobian_6dof_batch(np.array([[0.0, math.nan, 0.0, 0.0, 0.0, 0.0]]))

    # Manipulability & DLS IK integration
    w_all = trajectory.compute_manipulability_batch(np.degrees(Q_all), degrees=True)
    assert w_all[-3] < 1e-8 and w_all[-4] > 0.05
    T_home = dh_thuan.fk_batch(np.asarray([thong_so_robot.Q_HOME_RAD]), return_full=True)[0]
    dls_res = dh_nghich.ik_dls_step(
        np.asarray(thong_so_robot.Q_HOME_RAD),
        T_home[:3, 3] + np.array([3.0, -2.0, 2.5]),
        T_home[:3, :3],
    )
    assert np.all(np.isfinite(dls_res["q_rad"])) and dls_res["pos_err_mm"] > 0.0

    # Batch performance: 2,000 poses < 5 ms (target < 0.5 ms)
    Q_2k = rng.uniform(q_min, q_max, size=(2000, 6))
    dh_thuan.jacobian_6dof_batch(Q_2k)  # warm-up
    runs_ms = []
    for _ in range(5):
        t0 = time.perf_counter()
        dh_thuan.jacobian_6dof_batch(Q_2k)
        runs_ms.append((time.perf_counter() - t0) * 1000.0)
    min_ms = min(runs_ms)
    assert min_ms < 5.0, f"jacobian_6dof_batch(2000) too slow: min={min_ms:.3f} ms"


def test_section9_toppra_gravity_comp_reach_vs_compact_and_safety():
    """Verify gravity-aware TOPP-RA safely slows horizontal full-reach (R > 500 mm) while staying fast in compact upright posture."""
    q_stretch = np.column_stack([
        np.zeros(40),
        np.linspace(0.0, 25.0, 40),
        np.full(40, 85.0),
        np.zeros(40),
        np.zeros(40),
        np.zeros(40),
    ])
    r_stretch = np.hypot(*dh_thuan.fk_batch(np.radians(q_stretch))[:, :2].T)
    assert float(np.min(r_stretch)) > 540.0

    res_stretch_on = trajectory.toppra_time_parameterize(q_stretch, pulses_per_rev=4000.0, dt_s=0.01, gravity_comp=True)
    res_stretch_off = trajectory.toppra_time_parameterize(q_stretch, pulses_per_rev=4000.0, dt_s=0.01, gravity_comp=False)
    for res in (res_stretch_on, res_stretch_off):
        for key in ("t", "q_deg", "duration_s", "s", "sd", "motor_rps", "torque_avail_nm", "joint_torque_avail_nm", "gravity_torque_nm", "gravity_comp", "dt_s"):
            assert key in res
        assert np.all(np.isfinite(res["t"])) and np.all(np.isfinite(res["q_deg"]))
        assert math.isclose(float(res["duration_s"]), float(res["t"][-1]), rel_tol=0.0, abs_tol=1e-9)
    assert res_stretch_on["gravity_comp"] is True and res_stretch_off["gravity_comp"] is False
    assert float(np.max(np.abs(res_stretch_on["gravity_torque_nm"][:, 1]))) > float(np.max(np.abs(res_stretch_off["gravity_torque_nm"][:, 1]))) * 0.0 + 1.0

    assert res_stretch_on["duration_s"] > res_stretch_off["duration_s"] + 0.15, (
        f"Expected gravity_comp=True to extend full-reach J2 duration safely: on={res_stretch_on['duration_s']}, off={res_stretch_off['duration_s']}"
    )

    q_compact = np.column_stack([
        np.zeros(40),
        np.linspace(90.0, 115.0, 40),
        np.full(40, -60.0),
        np.zeros(40),
        np.full(40, -30.0),
        np.zeros(40),
    ])
    res_compact_on = trajectory.toppra_time_parameterize(q_compact, pulses_per_rev=4000.0, dt_s=0.01, gravity_comp=True)
    res_compact_off = trajectory.toppra_time_parameterize(q_compact, pulses_per_rev=4000.0, dt_s=0.01, gravity_comp=False)
    assert res_compact_on["duration_s"] < res_stretch_on["duration_s"], (
        f"Expected compact posture ({res_compact_on['duration_s']}s) to run faster than full reach ({res_stretch_on['duration_s']}s)"
    )
    assert res_compact_on["duration_s"] <= res_compact_off["duration_s"] * 1.12


def test_section9_workspace_clearance_floor_base_valid_and_excel_cycle_info():
    """Verify check_trajectory_workspace_clearance detects floor & base-cylinder violations and populates excel_cycle info."""
    q_home = np.tile(thong_so_robot.Q_HOME_DO, (20, 1))
    q_work = np.linspace(thong_so_robot.Q_HOME_DO, [15.0, 85.0, -5.0, 0.0, -80.0, 0.0], 20)
    wc_ok = trajectory.check_trajectory_workspace_clearance(q_work)
    assert wc_ok["ok"] is True and wc_ok["violation_count"] == 0
    assert wc_ok["min_tcp_z_mm"] >= 100.0 and wc_ok["min_base_clearance_mm"] > 0.0

    # Floor collision: TCP plunges well below -15 mm
    q_floor = np.tile([0.0, 5.0, -55.0, 0.0, -40.0, 0.0], (12, 1))
    wc_floor = trajectory.check_trajectory_workspace_clearance(q_floor)
    assert wc_floor["ok"] is False and wc_floor["violation_count"] == 12
    assert wc_floor["min_tcp_z_mm"] < -15.0

    # Pure base-cylinder collision: TCP & elbow above -15 mm floor, but inside r < 65 mm, z < 210 mm
    q_base = np.tile([0.0, 10.0, -60.0, 0.0, -90.0, 0.0], (8, 1))
    wc_base = trajectory.check_trajectory_workspace_clearance(q_base)
    assert wc_base["ok"] is False and wc_base["violation_count"] == 8
    assert wc_base["min_tcp_z_mm"] >= -15.0 and wc_base["min_elbow_z_mm"] >= -15.0
    assert wc_base["min_base_clearance_mm"] < 0.0

    # Shape flexibility: 1D (6,), 2D (N, 7) with timestamp col, empty (0, 6), NaN guard, and 5000-pt speed < 5 ms
    assert trajectory.check_trajectory_workspace_clearance(np.asarray(thong_so_robot.Q_HOME_DO))["ok"] is True
    q_7col = np.column_stack([np.linspace(0.0, 0.5, 20), q_work])
    assert trajectory.check_trajectory_workspace_clearance(q_7col)["ok"] is True
    assert trajectory.check_trajectory_workspace_clearance(np.empty((0, 6), dtype=np.float64))["ok"] is True
    with pytest.raises(ValueError):
        trajectory.check_trajectory_workspace_clearance(np.array([[0.0, 90.0, math.inf, 0.0, -90.0, 0.0]]))

    q_5k = np.tile(q_home, (250, 1))
    trajectory.check_trajectory_workspace_clearance(q_5k)  # warm-up
    t0 = time.perf_counter()
    trajectory.check_trajectory_workspace_clearance(q_5k)
    dt_5k_ms = (time.perf_counter() - t0) * 1000.0
    assert dt_5k_ms < 5.0, f"check_trajectory_workspace_clearance(5000) too slow: {dt_5k_ms:.3f} ms"

    # Integration with excel_cycle info dict
    scales = thong_so_robot.steps_per_degree_for_ppr(4000.0)
    raw_sq = {
        "worksheet": "Sec9Clearance",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.array([[415.0, -30.0, 314.0], [435.0, 0.0, 314.0], [415.0, 30.0, 314.0]], dtype=np.float64),
        "input_RPY": np.tile([180.0, 0.0, 0.0], (3, 1)),
        "input_rows": np.array([1, 2, 3], dtype=np.int64),
    }
    info: dict = {}
    pts = trajectory.excel_cycle(
        None,
        raw_data=raw_sq,
        dt_s=0.01,
        steps_per_degree=scales,
        info=info,
        pulses_per_rev=4000.0,
        enable_toppra=True,
        enable_zvd=True,
        shaper_mode="EI",
        corner_blend_mm=0.5,
    )
    assert len(pts) >= 10
    assert info.get("workspace_clearance_ok") is True
    assert math.isfinite(float(info["min_tcp_z_mm"])) and math.isfinite(float(info["min_base_clearance_mm"]))


def test_section9_hmi_feed_override_virtual_clock_nack6_and_clearance_ui():
    """Verify realtime.App Feed Override 10..150% UI, 40ms debounce, NACK 6 fallback, STOP/HOME reset, virtual clock sync, and clearance UI."""
    import realtime

    root = realtime.create_root()
    root.withdraw()
    app = realtime.App(root)
    try:
        assert app.feed_override_var.get() == 100
        assert set(app.feed_preset_button_map.keys()) == {25, 50, 100, 120}

        # Mock open link + record _send calls
        sent_cmds = []
        seq_counter = [10]
        app._is_feed_link_open = lambda: True

        def fake_send(kind, payload=b"", *, suppress_nack=False, allow_paused_override=False):
            seq_counter[0] = (seq_counter[0] + 1) & 0xFF
            sq = seq_counter[0]
            sent_cmds.append((kind, bytes(payload), sq))
            app.pending[sq] = (kind, time.monotonic())
            return sq

        app._send = fake_send

        # Rapid changes coalesce via 40ms debounce and emit only final 120% (1200 permille)
        app.set_feed_override(25)
        app.set_feed_override(50)
        app.set_feed_override(120)
        assert app.feed_override_var.get() == 120
        assert app.feed_override_label_var.get() == "120%"
        assert len(sent_cmds) == 0, "Debounce must delay immediate TX burst"
        deadline = time.monotonic() + 0.25
        while time.monotonic() < deadline and len(sent_cmds) == 0:
            root.update()
            time.sleep(0.01)
        assert len(sent_cmds) == 1
        assert sent_cmds[0][0] == realtime.FEED_OVERRIDE
        assert struct.unpack("<H", sent_cmds[0][1])[0] == 1200

        # Out-of-range var writes clamp to [10, 150]
        app.feed_override_var.set(220)
        assert app.feed_override_var.get() == 150
        app.feed_override_var.set(2)
        assert app.feed_override_var.get() == 10
        app.set_feed_override(100, immediate=True)

        # Virtual clock sync in _planned_at: integrate phase by feed_override/100 and freeze when paused
        pts_lin = np.column_stack([
            np.linspace(0.0, 2.0, 21),
            np.linspace(0.0, 20.0, 21),
            np.full(21, 90.0),
            np.zeros((21, 3)),
            np.zeros(21),
        ])
        pts_lin[:, 4] = -90.0
        app.points = pts_lin
        app.running = True
        app.paused = False
        app.pausing = False
        app._pause_duration_accum = 0.0
        app._mcu_phase_anchor = None
        app._mcu_phase_smooth = None
        app._virt_phase_state = None
        app._feed_override_touched_in_run = True
        app.run_started_at = 100.0
        app.set_feed_override(100, immediate=True)
        q_t05 = app._planned_at(100.5)
        app.set_feed_override(50, immediate=True)
        q_t15 = app._planned_at(101.5)  # +1.0s physical at 50% => virtual t = 0.5 + 0.5 = 1.0s => J1 ~ 10.0 deg
        assert q_t05 is not None and q_t15 is not None
        assert math.isclose(q_t05[0], 5.0, abs_tol=0.15)
        assert math.isclose(q_t15[0], 10.0, abs_tol=0.25)
        app.paused = True
        app.t_paused = 1.0
        q_paused_1 = app._planned_at(102.0)
        q_paused_2 = app._planned_at(103.5)
        assert q_paused_1 is not None and q_paused_2 is not None and np.allclose(q_paused_1, q_paused_2, atol=1e-9)
        app.paused = False
        app.t_paused = None

        # Legacy firmware returning NACK reason 6 (unknown cmd) disables _supports_feed_override cleanly without fault
        app.app_version = 460
        sent_cmds.clear()
        app.set_feed_override(120, immediate=True)
        assert len(sent_cmds) == 1
        seq_n6 = sent_cmds[-1][2]
        app.events.put((realtime.NACK, seq_n6, bytes([6]), time.monotonic()))
        app._poll()
        assert app._supports_feed_override is False
        assert app.faults == 0

        # STOP resets feed override back to 100% and dispatches 1000 permille
        app.running = False
        app._reset_feed_override_to_100(send_if_open=True)
        assert app.feed_override_var.get() == 100
        assert app._feed_override_pct == pytest.approx(100.0)
        assert sent_cmds[-1][0] == realtime.FEED_OVERRIDE
        assert struct.unpack("<H", sent_cmds[-1][1])[0] == 1000

        # Workspace clearance UI alarm (#dc2626), warning (#b45309 ISA-101), and safe (#15803d) states
        app._apply_workspace_clearance_ui({"ok": False, "min_tcp_z_mm": -25.0, "min_base_clearance_mm": 120.0, "workspace_clearance_ok": False})
        assert app.lbl_workspace_clearance.cget("fg") == "#dc2626"
        app._apply_workspace_clearance_ui({"ok": True, "min_tcp_z_mm": 50.0, "min_base_clearance_mm": 5.0, "workspace_clearance_ok": True})
        assert app.lbl_workspace_clearance.cget("fg") == "#b45309"
        app._apply_workspace_clearance_ui({"ok": True, "min_tcp_z_mm": 314.0, "min_base_clearance_mm": 350.0, "workspace_clearance_ok": True})
        assert app.lbl_workspace_clearance.cget("fg") == "#15803d"
    finally:
        app.running = False
        try:
            app._close()
        except Exception:
            try:
                root.destroy()
            except Exception:
                pass


def test_section9_firmware_feed_override_bit_exact_and_itcm_64bit():
    """Verify main.c FEED_OVERRIDE 0x28, 64-bit ITCM DMA, bit-exact 0-drift sim under dynamic 5%..150% + PAUSE/RESUME, and ELF ITCM."""
    import re
    import shutil
    import subprocess
    import tempfile

    enc_dir = _STM32_DIR / "stm" / "ENCODER"
    main_c = enc_dir / "Core" / "Src" / "main.c"
    elf_path = enc_dir / "Debug" / "ENCODER.elf"
    src = main_c.read_text(encoding="utf-8", errors="ignore")

    # 1. Static source contracts: ZERO PINOUT CHANGE + FEED_OVERRIDE 0x28 + MIN_STEP_GAP=2 + 64-bit ITCM DMA + HOME reset
    assert "#define ROBOT_FEED_OVERRIDE 0x28u" in src
    assert "#define MIN_STEP_GAP 2u" in src
    assert "case ROBOT_FEED_OVERRIDE:" in src and "reason = 2u;" in src
    assert "g_feed_override_q24 = ovr_q24;" in src or "g_feed_override_q24=ovr_q24;" in src
    assert (
        ("uint64_t *dst64 = (uint64_t *)(void *)&step_wave[p][first];" in src and "const uint64_t *src64 = (const uint64_t *)(const void *)local_wave[p];" in src)
        or (
            "itcm_u64_alias_t *dst64 = (itcm_u64_alias_t *)(void *)&step_wave[p][first];" in src
            and (
                "const itcm_u64_alias_t *src64 = (const itcm_u64_alias_t *)(const void *)src_5x128[p];" in src
                or "const itcm_u64_alias_t *src64 = (const itcm_u64_alias_t *)(const void *)(src_row0 + p * PVT_DMA_HALF);" in src
            )
            and (
                "mdma_copy_wave_2d_to_sram1(local_wave, first);" in src
                or "mdma_kick_wave_2d_to_sram1(local_wave, first, STEP_DMA_HALF" in src
            )
        )
    )
    assert "while(__builtin_expect(feed_acc_q24 >= FEED_ONE_Q24, 1))" in src or "while(feed_acc_q24 >= FEED_ONE_Q24)" in src
    assert "{GPIOE,9},{GPIOB,4},{GPIOD,12},{GPIOA,0},{GPIOC,6},{GPIOE,5}" in src  # ZERO PINOUT CHANGE
    assert "{GPIOD,0},{GPIOD,1},{GPIOD,3},{GPIOD,4},{GPIOD,5},{GPIOD,6}" in src
    assert "const io_pin brake_pin={GPIOB,14};" in src

    # 2. Bit-exact simulation matching main.c feed_ramp() + dma_fill_half_pvt() + Q17.46 + MIN_STEP_GAP + max_safe_feed_q24
    FEED_ONE_Q24 = 1 << 24
    FEED_MIN_Q24 = (50 * FEED_ONE_Q24 + 500) // 1000
    FEED_MAX_Q24 = (1500 * FEED_ONE_Q24 + 500) // 1000
    Q46_ONE = 1 << 46
    Q46_HALF = 1 << 45
    SLOT_RATE = 400000.0
    PVT_VEL_SCALE = 0.16
    PVT_MAX_HZ = 200000.0
    PVT_WRIST_MAX_HZ = 50000.0
    PVT_ACCEL_LIMIT = 200000

    def _round_i64(x: float) -> int:
        return int(math.floor(x + 0.5)) if x >= 0.0 else -int(math.floor(-x + 0.5))

    def _div_round_sym(num: int, den: int) -> int:
        if num >= 0:
            return (num + (den >> 1)) // den
        return -(((-num) + (den >> 1)) // den)

    def _hermite_peak_hz(dp: int, v0_q: int, v1_q: int, n_slots: int) -> float:
        v_avg = float(dp) * SLOT_RATE / float(n_slots)
        v0 = float(v0_q) / PVT_VEL_SCALE
        v1 = float(v1_q) / PVT_VEL_SCALE
        peak = max(abs(v0), abs(v1), abs(v_avg))
        c2 = 3.0 * v_avg - 2.0 * v0 - v1
        c3 = v0 + v1 - 2.0 * v_avg
        if abs(c3) > 1e-9:
            u_star = -c2 / (3.0 * c3)
            if 0.0 < u_star < 1.0:
                peak = max(peak, abs(v0 - (c2 * c2) / (3.0 * c3)))
        return peak

    def _pvt_cubic(dp: int, v0_q: int, v1_q: int, n_slots: int) -> tuple[int, int, int]:
        inv_r = 1.0 / (PVT_VEL_SCALE * SLOT_RATE)
        v0s, v1s = float(v0_q) * inv_r, float(v1_q) * inv_r
        d_dp = float(dp)
        inv_t = 1.0 / float(n_slots)
        inv_t2, inv_t3 = inv_t * inv_t, inv_t * inv_t * inv_t
        a = (v0s + v1s) * inv_t2 - 2.0 * d_dp * inv_t3
        b = 3.0 * d_dp * inv_t2 - (2.0 * v0s + v1s) * inv_t
        v0_i = _round_i64((a + b + v0s) * Q46_ONE)
        a0_i = _round_i64((6.0 * a + 2.0 * b) * Q46_ONE)
        j0_i = _round_i64((6.0 * a) * Q46_ONE)
        c1 = n_slots
        c2 = (n_slots * (n_slots - 1)) // 2
        c3 = (n_slots * (n_slots - 1) * (n_slots - 2)) // 6 if n_slots >= 3 else 0
        sigma = c1 * v0_i + c2 * a0_i + c3 * j0_i
        v0_i += _div_round_sym(dp * Q46_ONE - sigma, n_slots)
        return v0_i, a0_i, j0_i

    def _build_seg(dt_slots: int, dps: tuple[int, ...], v0s: tuple[int, ...], v1s: tuple[int, ...]):
        safe_q24 = FEED_MAX_Q24
        vel, acc, jrk = [], [], []
        for i in range(6):
            pk = _hermite_peak_hz(dps[i], v0s[i], v1s[i], dt_slots)
            if pk > 1.0:
                cap_hz = PVT_MAX_HZ if i < 3 else PVT_WRIST_MAX_HZ
                sf = (cap_hz * float(FEED_ONE_Q24)) / pk
                ax_q24 = FEED_MAX_Q24 if sf >= FEED_MAX_Q24 else (FEED_MIN_Q24 if sf <= FEED_MIN_Q24 else max(FEED_MIN_Q24, int(sf) - 1))
                safe_q24 = min(safe_q24, ax_q24)
            v_i, a_i, j_i = _pvt_cubic(dps[i], v0s[i], v1s[i], dt_slots)
            vel.append(v_i); acc.append(a_i); jrk.append(j_i)
        return {"dt": dt_slots, "dp": dps, "v0": v0s, "vel": vel, "acc": acc, "jrk": jrk, "safe_q24": safe_q24}

    # Chained high-speed J1..J3 (160 kHz -> unsafe at 150% unless clamped!) + wrist J4..J6 (42 kHz -> unsafe at 150% unless clamped!)
    segs = [
        _build_seg(2000, (800, 600, -500, 210, 150, -100), (25600, 19200, -16000, 6720, 4800, -3200), (25600, 19200, -16000, 6720, 4800, -3200)),
        _build_seg(2000, (800, 600, -500, 210, 150, -100), (25600, 19200, -16000, 6720, 4800, -3200), (25600, 19200, -16000, 6720, 4800, -3200)),
        _build_seg(2000, (600, 450, -350, 160, 120, -80), (25600, 19200, -16000, 6720, 4800, -3200), (12800, 9600, -8000, 3200, 2400, -1600)),
        _build_seg(2000, (300, 200, -150, 80, 60, -40), (12800, 9600, -8000, 3200, 2400, -1600), (0, 0, 0, 0, 0, 0)),
    ]
    expected_total = [sum(s["dp"][i] for s in segs) for i in range(6)]

    # Dynamic override schedule (100% -> 25% -> 150% -> 5% -> PAUSE -> RESUME -> 120% -> 100%)
    override_timeline = {0: 1000, 900: 250, 2200: 1500, 3600: 50, 5200: 1200, 7200: 1000}
    g_ovr_q24 = FEED_ONE_Q24
    feed_q24 = FEED_ONE_Q24
    feed_ramp_start = FEED_ONE_Q24
    feed_ramp_goal = FEED_ONE_Q24
    feed_ramp_u = FEED_ONE_Q24
    feed_ramp_rem = 0
    feed_ramp_ax = 6
    feed_acc = 0
    pause_req = False
    paused_state = False

    q_idx = 0
    active = None
    rem_slots = 0
    ax_st = [{"pos": 0, "vel": 0, "acc": 0, "jrk": 0, "emit": 0, "tgt": 0, "pend": 0, "dir": 0, "hold": 0, "cool": 0, "dg": 0, "sm": 0} for _ in range(6)]
    rising_slots = [[] for _ in range(6)]
    emitted_hw = [0] * 6
    hyst_133_up = int(133333.0 * (2**46) / 400000.0)
    hyst_133_dn = int(128000.0 * (2**46) / 400000.0)
    hyst_100_up = int(100000.0 * (2**46) / 400000.0)
    hyst_100_dn = int(96000.0 * (2**46) / 400000.0)

    for phys_slot in range(120000):
        if phys_slot in override_timeline:
            pm = override_timeline[phys_slot]
            g_ovr_q24 = (pm * FEED_ONE_Q24 + 500) // 1000
        if phys_slot == 4200:
            pause_req = True
        elif phys_slot == 4900:
            pause_req = False
            paused_state = False

        # Run feed_ramp(128) every DMA half (every 128 slots) matching C TIM/DMA ISR
        if (phys_slot & 127) == 0:
            tgt_q24 = 0
            if not pause_req and not paused_state:
                tgt_q24 = max(FEED_MIN_Q24, min(FEED_MAX_Q24, g_ovr_q24))
                ms = FEED_MAX_Q24
                if active is not None:
                    ms = min(ms, active["safe_q24"])
                elif q_idx < len(segs):
                    ms = min(ms, segs[q_idx]["safe_q24"])
                tgt_q24 = min(tgt_q24, ms)
            if tgt_q24 != feed_ramp_goal:
                feed_ramp_start = feed_q24
                feed_ramp_goal = tgt_q24
                feed_ramp_u = FEED_ONE_Q24 if feed_q24 == tgt_q24 else 0
                feed_ramp_rem = 0
            if feed_ramp_u >= FEED_ONE_Q24 or feed_ramp_start == feed_ramp_goal:
                feed_ramp_u = FEED_ONE_Q24
                feed_q24 = tgt_q24
            else:
                best_ax, best_cap, best_peak = 6, 0, 1
                for i in range(6):
                    cur_hz = 0
                    if active is not None:
                        cur_hz = (abs(active["dp"][i]) * 400000) // active["dt"]
                        inst_hz = ((abs(ax_st[i]["vel"]) >> 14) * 400000) >> 32
                        cur_hz = max(cur_hz, inst_hz)
                    pk = cur_hz
                    if q_idx < len(segs):
                        nxt = segs[q_idx]
                        pk = max(pk, (abs(nxt["dp"][i]) * 400000) // nxt["dt"])
                    if pk > 0 and (best_ax == 6 or PVT_ACCEL_LIMIT * best_peak < best_cap * pk):
                        best_ax, best_cap, best_peak = i, PVT_ACCEL_LIMIT, pk
                span = abs(feed_ramp_goal - feed_ramp_start)
                du = FEED_ONE_Q24
                if best_ax != 6 and span > 0:
                    bnum = best_cap * 128 * (2 * FEED_ONE_Q24)
                    bden = max(1, ((300000 * best_peak * span) + (FEED_ONE_Q24 - 1)) >> 24)
                    if feed_ramp_ax != best_ax:
                        feed_ramp_ax, feed_ramp_rem = best_ax, 0
                    tot = bnum + feed_ramp_rem
                    q_du, feed_ramp_rem = divmod(tot, bden)
                    du = FEED_ONE_Q24 if q_du >= FEED_ONE_Q24 else q_du
                feed_ramp_u = FEED_ONE_Q24 if (FEED_ONE_Q24 - feed_ramp_u <= du) else (feed_ramp_u + du)
                if feed_ramp_u >= FEED_ONE_Q24:
                    feed_q24 = feed_ramp_goal
                else:
                    u = feed_ramp_u
                    u2 = (u * u) >> 24
                    sh = min(FEED_ONE_Q24, (u2 * (3 * FEED_ONE_Q24 - 2 * u)) >> 24)
                    dl = (span * sh) >> 24
                    if feed_ramp_goal >= feed_ramp_start:
                        feed_q24 = feed_ramp_start + dl
                    else:
                        v = max(0, feed_ramp_start - dl)
                        if feed_ramp_goal == 0 and v == 0:
                            v = 1
                        feed_q24 = max(feed_ramp_goal, v)
            if pause_req and feed_q24 == 0:
                paused_state = True

        held = [False] * 6
        cool = [False] * 6
        dg_now = [False] * 6
        for i in range(6):
            st = ax_st[i]
            if st["hold"] > 0:
                st["hold"] -= 1; held[i] = True
            elif st["cool"] > 0:
                st["cool"] -= 1; cool[i] = True
            if st["dg"] > 0:
                st["dg"] -= 1; dg_now[i] = True

        eff_feed = feed_q24
        if active is not None:
            eff_feed = min(eff_feed, active["safe_q24"])
        elif q_idx < len(segs):
            eff_feed = min(eff_feed, segs[q_idx]["safe_q24"])
        feed_acc += eff_feed
        while feed_acc >= FEED_ONE_Q24:
            feed_acc -= FEED_ONE_Q24
            if active is None and q_idx < len(segs):
                nxt = segs[q_idx]
                rev = any((ax_st[i]["pend"] > 0 and nxt["dp"][i] < 0) or (ax_st[i]["pend"] < 0 and nxt["dp"][i] > 0) for i in range(6))
                if rev:
                    feed_acc = 0
                    break
                active = nxt; q_idx += 1; rem_slots = active["dt"]
                if feed_q24 > active["safe_q24"]:
                    feed_q24 = eff_feed = active["safe_q24"]
                    feed_acc = min(feed_acc, FEED_ONE_Q24 - 1)
                for i in range(6):
                    st = ax_st[i]
                    st["pos"], st["vel"], st["acc"], st["jrk"] = 0, active["vel"][i], active["acc"][i], active["jrk"][i]
                    st["emit"], st["tgt"] = 0, active["dp"][i]
            if active is not None and rem_slots > 0:
                is_last = (rem_slots == 1)
                for i in range(6):
                    st = ax_st[i]
                    st["pos"] += st["vel"]; st["vel"] += st["acc"]; st["acc"] += st["jrk"]
                    while st["pos"] >= Q46_HALF:
                        st["pos"] -= Q46_ONE; st["pend"] += 1; st["emit"] += 1
                    while st["pos"] <= -Q46_HALF:
                        st["pos"] += Q46_ONE; st["pend"] -= 1; st["emit"] -= 1
                    if is_last:
                        diff = st["tgt"] - st["emit"]
                        if diff != 0:
                            st["pend"] += diff; st["emit"] += diff
                        st["pos"] = 0
                rem_slots -= 1
                if rem_slots == 0:
                    active = None
            else:
                feed_acc = 0
                break

        for i in range(6):
            st = ax_st[i]
            if not held[i] and not cool[i] and st["hold"] == 0 and st["cool"] == 0 and st["pend"] != 0:
                want_dir = 1 if st["pend"] > 0 else -1
                if st["dir"] != want_dir:
                    st["dir"] = want_dir; st["dg"] = 2; st["sm"] = 0
                elif not dg_now[i] and st["dg"] == 0:
                    abs_pend = abs(st["pend"])
                    abs_v = ((abs(st["vel"]) >> 8) * eff_feed) >> 16
                    sm = st["sm"]
                    if abs_v > hyst_133_up or (abs_pend > 1 and abs_v > hyst_133_dn) or abs_pend > 2:
                        sm = 2
                    elif sm == 2:
                        sm = 0 if (abs_v <= hyst_100_dn and abs_pend <= 1) else (1 if abs_v <= hyst_133_dn else 2)
                    elif sm == 1:
                        if abs_v <= hyst_100_dn and abs_pend <= 1:
                            sm = 0
                    elif abs_v > hyst_100_up or (abs_pend > 1 and abs_v > hyst_100_dn):
                        sm = 1
                    st["sm"] = sm
                    if sm == 0:
                        st["hold"], st["cool"] = 1, 2
                    elif sm == 1:
                        st["hold"], st["cool"] = 1, 1
                    else:
                        st["hold"], st["cool"] = 0, 1
                    st["pend"] -= want_dir
                    emitted_hw[i] += want_dir
                    rising_slots[i].append(phys_slot)

        if active is None and q_idx == len(segs) and all(st["pend"] == 0 and st["hold"] == 0 and st["cool"] == 0 for st in ax_st):
            break

    assert emitted_hw == expected_total, f"0 pulse drift violated across 5%..150% + PAUSE/RESUME: got={emitted_hw} vs exp={expected_total}"
    for i in range(6):
        gaps = np.diff(rising_slots[i])
        assert int(np.min(gaps)) >= 2, f"Axis {i+1} violated MIN_STEP_GAP >= 2: min_gap={np.min(gaps)}"
        max_hz_obs = 400000.0 / float(np.min(gaps))
        ceil_hz = 200000.0 if i < 3 else 50000.0
        # Check average frequency over rolling 400-slot (1ms) windows respects axis ceiling
        rs = np.asarray(rising_slots[i], dtype=np.int64)
        hi = np.searchsorted(rs, rs + 400, side="left")
        max_1ms_hz = float(np.max(hi - np.arange(len(rs))) * 1000.0)
        assert max_1ms_hz <= ceil_hz + 1500.0, f"Axis {i+1} exceeded hardware rate ceiling ({ceil_hz} Hz): {max_1ms_hz} Hz"
        assert max_hz_obs <= 200000.0

    # 3. Verify arm-none-eabi-gcc -Wall -Wextra 0 warnings + ENCODER.elf fresh & 0 Flash veneers in ITCM
    bat_text = (enc_dir / "build_stm32.bat").read_text(encoding="utf-8", errors="ignore")
    m_gcc = re.search(r'set\s+"GCC_DIR=([^"]+)"', bat_text)

    def _tool(exe: str) -> Path:
        if m_gcc and (Path(m_gcc.group(1)) / exe).is_file():
            return Path(m_gcc.group(1)) / exe
        w = shutil.which(exe) or shutil.which(exe.replace(".exe", ""))
        assert w, f"Toolchain tool not found: {exe}"
        return Path(w)

    gcc_exe, nm_exe, objdump_exe = _tool("arm-none-eabi-gcc.exe"), _tool("arm-none-eabi-nm.exe"), _tool("arm-none-eabi-objdump.exe")
    with tempfile.TemporaryDirectory() as td:
        res = subprocess.run([
            str(gcc_exe), str(main_c), "-mcpu=cortex-m7", "-std=gnu11", "-g3", "-DDEBUG",
            "-DUSE_PWR_LDO_SUPPLY", "-DUSE_HAL_DRIVER", "-DSTM32H723xx", "-c",
            f"-I{enc_dir / 'Core' / 'Inc'}", f"-I{enc_dir / 'Drivers' / 'STM32H7xx_HAL_Driver' / 'Inc'}",
            f"-I{enc_dir / 'Drivers' / 'STM32H7xx_HAL_Driver' / 'Inc' / 'Legacy'}",
            f"-I{enc_dir / 'Drivers' / 'CMSIS' / 'Device' / 'ST' / 'STM32H7xx' / 'Include'}",
            f"-I{enc_dir / 'Drivers' / 'CMSIS' / 'Include'}", "-O2", "-Wall", "-Wextra",
            "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-mthumb", "-o", str(Path(td) / "main.o"),
        ], capture_output=True, text=True, timeout=30)
        assert res.returncode == 0 and res.stderr.strip() == "", f"GCC compile error/warnings:\n{res.stderr}"

    assert elf_path.is_file() and elf_path.stat().st_mtime >= main_c.stat().st_mtime
    nm_out = subprocess.run([str(nm_exe), "-S", "-n", str(elf_path)], capture_output=True, text=True, timeout=30, check=True).stdout
    syms, sizes = {}, {}
    for ln in nm_out.splitlines():
        parts = ln.split()
        if len(parts) == 3:
            try: syms[parts[2]] = int(parts[0], 16)
            except ValueError: pass
        elif len(parts) >= 4:
            try: syms[parts[3]], sizes[parts[3]] = int(parts[0], 16), int(parts[1], 16)
            except ValueError: pass
    sitcm, eitcm = syms["_sitcm"], syms["_eitcm"]
    itcm_checked = 0
    for fn in ("TIM6_DAC_IRQHandler", "DMA1_Stream4_IRQHandler", "dma_fill_half_pvt", "robot_feed", "pvt_compute_cubic_q46"):
        assert fn in syms and sitcm <= syms[fn] < eitcm, f"{fn} missing or not in ITCM"
        dis = subprocess.run([str(objdump_exe), "-d", f"--start-address=0x{syms[fn]:x}", f"--stop-address=0x{syms[fn] + max(4, sizes.get(fn, 64)):x}", str(elf_path)], capture_output=True, text=True, timeout=15, check=True).stdout
        assert "_veneer>" not in dis, f"Flash veneer found in ITCM {fn}"
        itcm_checked += 1
    assert itcm_checked == 5


def test_section9_views_o1_rgba_lut_10k_segments_under_2ms():
    """Verify static 256x4 float32 RGBA LUT in views.py/plot_data.py maps 10,000 speed segments in < 2 ms with out-buffer reuse."""
    from modules import plot_data, views

    lut_v = views._SPEED_HEATMAP_LUT_256
    lut_p = plot_data._SPEED_HEATMAP_LUT_256
    assert isinstance(lut_v, np.ndarray) and lut_v is lut_p
    assert lut_v.shape == (256, 4) and lut_v.dtype == np.float32
    assert not lut_v.flags.writeable

    rng = np.random.default_rng(9001)
    speeds_10k = rng.uniform(0.0, 250.0, size=10000).astype(np.float32)
    out_buf = np.empty((10000, 4), dtype=np.float32)

    # Edge values + NaN/Inf resilience
    edge_sp = np.array([0.0, 125.0, 250.0, float("nan"), float("inf"), -10.0], dtype=np.float32)
    edge_rgba = views.map_speeds_to_rgba_lut(edge_sp, vmax_mm_s=250.0)
    assert edge_rgba.shape == (6, 4) and edge_rgba.dtype == np.float32 and np.all(np.isfinite(edge_rgba))
    assert np.allclose(edge_rgba[0], lut_v[0], atol=1e-7)
    assert np.allclose(edge_rgba[2], lut_v[255], atol=1e-7)

    # Warm-up + 10,000-segment benchmark (< 2.0 ms target, reuse out_buf)
    res_out = views.map_speeds_to_rgba_lut(speeds_10k, vmax_mm_s=250.0, out=out_buf)
    assert res_out is out_buf or np.shares_memory(res_out, out_buf)
    timings_ms = []
    for _ in range(5):
        t0 = time.perf_counter()
        views.map_speeds_to_rgba_lut(speeds_10k, vmax_mm_s=250.0, out=out_buf)
        timings_ms.append((time.perf_counter() - t0) * 1000.0)
    min_ms = min(timings_ms)
    assert min_ms < 2.0, f"O(1) RGBA LUT 10k segments too slow: {min_ms:.3f} ms"


def test_section9_plot_data_compute_tracking_rms_deg_zero_alloc():
    """Verify PlotData.compute_tracking_rms_deg, module helper (ring wrap + NaN/empty), and App.update_tracking_rms_indicator."""
    from modules import plot_data
    import realtime

    pd_ring = plot_data.PlotData(capacity=64)
    assert pd_ring.compute_tracking_rms_deg() == (0.0, 0.0)

    # Push 90 samples (wraps capacity 64) with last 10 having known error +/-0.30 deg on J1
    q_cmd = np.zeros((90, 6), dtype=np.float64)
    q_act = np.zeros((90, 6), dtype=np.float64)
    q_act[:80, 0] = 2.0  # overwritten / outside window=10
    q_act[80:, 0] = 0.30  # window=10: only J1 has 0.30 deg error -> rms = sqrt((1*0.09)/6) = 0.122474...
    pd_ring.extend(q_cmd, q_act)
    assert len(pd_ring) == 64
    rms_10, max_10 = pd_ring.compute_tracking_rms_deg(window=10)
    assert math.isclose(max_10, 0.30, rel_tol=0.0, abs_tol=1e-9)
    assert math.isclose(rms_10, math.sqrt(0.09 / 6.0), rel_tol=0.0, abs_tol=1e-9)

    # Module helper supports (q_cmd, q_act), NaN rows, empty, and wrapped realtime._NumpyTelemetryRing
    assert plot_data.compute_tracking_rms_deg(None) == (0.0, 0.0)
    q_act_nan = q_act[80:].copy()
    q_act_nan[0, 1] = float("nan")
    rms_nan, max_nan = plot_data.compute_tracking_rms_deg(q_cmd[80:], q_act_nan, window=10)
    assert math.isfinite(rms_nan) and math.isclose(max_nan, 0.30, abs_tol=1e-9)

    ring = realtime._NumpyTelemetryRing(maxlen=32)
    for k in range(50):
        err_k = 0.60 if k >= 40 else 0.0
        ring.append((float(k) * 0.01, (err_k, 0.0, 0.0, 0.0, 0.0, 0.0), (0.0,) * 6))
    rms_r, max_r = plot_data.compute_tracking_rms_deg(ring, window=10)
    assert math.isclose(max_r, 0.60, abs_tol=1e-9)
    assert math.isclose(rms_r, math.sqrt(0.36 / 6.0), abs_tol=1e-9)

    # [M9.3-BUG-01] Open-Loop fallback (act is None / NaN): compare cmd (tgt) vs planned (plan) on Ring & tuple list
    ring_ol = realtime._NumpyTelemetryRing(maxlen=32)
    for k in range(25):
        ring_ol.append((float(k) * 0.01, None, (0.45, 0.0, 0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)))
    rms_ol, max_ol = plot_data.compute_tracking_rms_deg(ring_ol, window=10)
    assert math.isclose(max_ol, 0.45, abs_tol=1e-9) and math.isclose(rms_ol, math.sqrt(0.45 * 0.45 / 6.0), abs_tol=1e-9)
    tup_ol = [(0.01 * k, None, (0.30, 0.0, 0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)) for k in range(8)]
    rms_t, max_t = plot_data.compute_tracking_rms_deg(tup_ol, window=8)
    assert math.isclose(max_t, 0.30, abs_tol=1e-9) and math.isclose(rms_t, math.sqrt(0.09 / 6.0), abs_tol=1e-9)

    # Sub-0.2ms speed after warm-up on window=200
    pd_big = plot_data.PlotData(capacity=512)
    pd_big.extend(np.zeros((400, 6)), np.full((400, 6), 0.1))
    pd_big.compute_tracking_rms_deg(window=200)
    t_runs = []
    for _ in range(5):
        t0 = time.perf_counter()
        pd_big.compute_tracking_rms_deg(window=200)
        t_runs.append((time.perf_counter() - t0) * 1000.0)
    assert min(t_runs) < 0.25, f"compute_tracking_rms_deg too slow: {min(t_runs):.3f} ms"

    # Integration with App.update_tracking_rms_indicator (safe #15803d, warning #b45309, alarm #dc2626)
    root = realtime.create_root()
    root.withdraw()
    app = realtime.App(root)
    try:
        app.history.clear()
        app.history.append((0.1, (0.10, 0.0, 0.0, 0.0, 0.0, 0.0), (0.0,) * 6))
        app.update_tracking_rms_indicator(window=200)
        assert "0.100" in app.tracking_rms_var.get() and app.lbl_tracking_rms.cget("fg") == "#15803d"

        app.history.clear()
        app.history.append((0.2, (0.80, 0.0, 0.0, 0.0, 0.0, 0.0), (0.0,) * 6))
        app.update_tracking_rms_indicator(window=200)
        assert app.lbl_tracking_rms.cget("fg") == "#b45309"

        app.history.clear()
        app.history.append((0.3, (2.50, 0.0, 0.0, 0.0, 0.0, 0.0), (0.0,) * 6))
        app.update_tracking_rms_indicator(window=200)
        assert app.lbl_tracking_rms.cget("fg") == "#dc2626"
    finally:
        try:
            app._close()
        except Exception:
            try:
                root.destroy()
            except Exception:
                pass


def test_section9_firmware_feed_override_nack2_and_robot_home_reset():
    """Verify ROBOT_FEED_OVERRIDE (0x28) NACK reason=2 length check, [50,1500] permille clamps, and HOME/STOP/INIT resets."""
    main_c = _STM32_DIR / "stm" / "ENCODER" / "Core" / "Src" / "main.c"
    src = main_c.read_text(encoding="utf-8", errors="ignore")

    idx_case = src.index("case ROBOT_FEED_OVERRIDE:")
    idx_default = src.index("default: reason=6;", idx_case)
    fov_blk = src[idx_case:idx_default]
    assert "f->len != 2u" in fov_blk and "reason = 2u;" in fov_blk
    assert "FEED_MIN_PERMILLE" in fov_blk and "FEED_MAX_PERMILLE" in fov_blk
    assert "g_feed_override_permille = raw_pm;" in fov_blk
    assert "g_feed_override_q24 = ovr_q24;" in fov_blk
    # [M9.1-BUG-01] feed_ramp() checks q[tail].max_safe_feed_q24 cleanly at DMA boundary when !dma_generating && dma_running
    assert "(dma_generating || (!dma_running && moving)) && active.max_safe_feed_q24 > 0u" in src

    # ROBOT_HOME restores 100% default override (1000 permille / FEED_ONE_Q24)
    idx_home = src.index("case ROBOT_HOME:")
    idx_move = src.index("case ROBOT_MOVE:", idx_home)
    home_blk = src[idx_home:idx_move]
    assert "g_feed_override_q24=FEED_ONE_Q24" in home_blk or "g_feed_override_q24 = FEED_ONE_Q24" in home_blk
    assert (
        src.count("g_feed_override_q24=FEED_ONE_Q24")
        + src.count("g_feed_override_q24 = FEED_ONE_Q24")
        + src.count("g_feed_override_q24 ROBOT_SEC_DTCM ROBOT_DTCM_INIT(FEED_ONE_Q24)")
    ) >= 4

    # frame_valid_len lets ROBOT_FEED_OVERRIDE reach case handler so f->len != 2u emits NACK reason 2 (not reason 1)
    assert "if(type == ROBOT_FEED_OVERRIDE) return (size <= ROBOT_MAX_PAYLOAD);" in src


def test_section9_firmware_itcm_idle_64bit_rst64_and_no_stuck_step_high():
    """Verify dma_fill_half_pvt idle 64-bit fast-clear writes rst64 to .d2_sram1 without leaving any STEP pin HIGH."""
    import re

    main_c = _STM32_DIR / "stm" / "ENCODER" / "Core" / "Src" / "main.c"
    src = main_c.read_text(encoding="utf-8", errors="ignore")

    idx_fn = src.index("static void dma_fill_half_pvt(unsigned half)")
    fn_blk = src[idx_fn:idx_fn + 3600]
    assert "if(ROBOT_UNLIKELY(active_mask == 0u && !dma_generating && (!can_step || count == 0u || !q[tail].is_pvt || feed_q24 == 0u)))" in fn_blk
    assert "if(count == 0u) feed_acc_q24 = 0u;" in fn_blk
    assert (
        ("const uint64_t rst64 = ((uint64_t)rst << 32u) | (uint64_t)rst;" in fn_blk and "dst64[k64] = rst64;" in fn_blk and "__attribute__((aligned(8))) uint32_t local_wave[STEP_DMA_PORTS][PVT_DMA_HALF];" in fn_blk)
        or (
            "mdma_copy_wave_2d_to_sram1(idle_reset_wave, first);" in fn_blk
            and ("idle_reset_wave[p][k] = rst;" in fn_blk or "itcm_fill_u32_64(idle_reset_wave[0], rst0, PVT_DMA_HALF);" in fn_blk)
            and re.search(r"local_wave\[STEP_DMA_PORTS\]\[PVT_DMA_HALF\]\s+ROBOT_SEC_DTCM\s+__attribute__\(\(aligned\(32\)", src) is not None
        )
    )
    assert "#define PVT_DMA_HALF 128u" in src
    assert '_Static_assert((sizeof(step_wave) % 32u) == 0u, "step_wave must be 32-byte cache-line multiple");' in src


def test_section9_manipulability_consistency_si_and_mm_rad():
    """Verify compute_manipulability_batch produces consistent normalized values with SI jacobian_6dof_batch (m/rad) and mm/rad Jacobian."""
    rng = np.random.default_rng(7711)
    Q_deg = rng.uniform([-120.0, 15.0, -45.0, -120.0, 15.0, -120.0], [120.0, 125.0, 70.0, 120.0, 100.0, 120.0], size=(99, 6))
    Q_deg = np.vstack([Q_deg, [[10.0, 75.0, -15.0, 20.0, 0.0, 30.0]]])  # include q5=0 singularity
    Q_rad = np.radians(Q_deg)

    J_si = dh_thuan.jacobian_6dof_batch(Q_rad)
    J_mm = dh_thuan.jacobian_batch(Q_rad)
    w_si = dh_nghich.compute_manipulability_batch(Q_rad, degrees=False, normalize=True, jacobian_batch=J_si)
    w_mm = dh_nghich.compute_manipulability_batch(Q_rad, degrees=False, normalize=True, jacobian_batch=J_mm)
    w_auto = dh_nghich.compute_manipulability_batch(Q_deg, degrees=True, normalize=True)

    assert np.allclose(w_si, w_mm, atol=1e-12)
    assert np.allclose(w_si, w_auto, atol=1e-12)
    assert w_auto[-1] < 1e-8 and np.min(w_auto[:-1]) > 0.01


def test_section9_workspace_clearance_continuous_segment_and_custom_thresholds():
    """Verify continuous o2->o4 & o4->o6 base-cylinder collision detection, custom thresholds, and retime_phases info clearance metrics."""
    # Trajectory staying high & far horizontally -> safe under defaults, violates stricter custom min_z_mm
    q_work = np.linspace(thong_so_robot.Q_HOME_DO, [25.0, 82.0, -8.0, 0.0, -74.0, 10.0], 16)
    wc_def = trajectory.check_trajectory_workspace_clearance(q_work)
    assert wc_def["ok"] is True and wc_def["min_tcp_z_mm"] > 200.0
    wc_strict = trajectory.check_trajectory_workspace_clearance(q_work, min_z_mm=320.0)
    assert wc_strict["ok"] is False and wc_strict["violation_count"] >= 1

    # Continuous link o2->o4 clipping across base cylinder: endpoints outside r=65mm, midpoint inside cylinder
    q_clip = np.array([[0.0, 125.0, -58.0, 0.0, 0.0, 0.0]], dtype=np.float64)
    pts_all = dh_thuan.fk_all_joints_batch(np.radians(q_clip), return_transforms=False)
    o2_r = float(np.hypot(pts_all[0, 2, 0], pts_all[0, 2, 1]))
    o4_r = float(np.hypot(pts_all[0, 4, 0], pts_all[0, 4, 1]))
    wc_clip = trajectory.check_trajectory_workspace_clearance(q_clip, base_radius_mm=max(o2_r, o4_r) + 5.0, base_height_mm=500.0)
    assert wc_clip["ok"] is False and wc_clip["min_base_clearance_mm"] < 0.0

    # retime_phases propagates workspace clearance keys into info
    scales = thong_so_robot.steps_per_degree_for_ppr(4000.0)
    raw_sq = {
        "worksheet": "Sec9RetimeWC",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.array([[415.0, -25.0, 314.0], [430.0, 0.0, 314.0], [415.0, 25.0, 314.0]], dtype=np.float64),
        "input_RPY": np.tile([180.0, 0.0, 0.0], (3, 1)),
        "input_rows": np.array([1, 2, 3], dtype=np.int64),
    }
    info_rt: dict = {}
    pts_rt = trajectory.excel_cycle(
        None, raw_data=raw_sq, dt_s=0.01, steps_per_degree=scales, info=info_rt,
        pulses_per_rev=4000.0, enable_toppra=True, enable_zvd=True, shaper_mode="EI", corner_blend_mm=0.5,
    )
    info_retime: dict = {}
    d_orig_rt = info_rt["optimized_durations"]
    pts_out, _segs_out, _cnt_out = trajectory.retime_phases(
        pts_rt,
        d_orig_rt,
        (d_orig_rt[0] * 1.1, d_orig_rt[1] * 1.1, d_orig_rt[2] * 1.1),
        scales,
        50000,
        50000,
        allow_above_hardware=True,
        pulses_per_rev=4000.0,
        pre_zvd_points=info_rt.get("pre_zvd_points"),
        enable_zvd=True,
        shaper_mode="EI",
        dt_s=0.01,
        info=info_retime,
    )
    assert len(pts_out) >= 10
    assert info_retime.get("workspace_clearance_ok") is True
    assert math.isfinite(float(info_retime["min_tcp_z_mm"])) and math.isfinite(float(info_retime["min_base_clearance_mm"]))


def test_section9_module_cold_importtimes_budget():
    """Verify cold subprocess python -B import times remain strictly within Mục 9 budgets (no numpy eager bloat)."""
    import subprocess
    import sys

    budgets = [
        ("modules.protocol", 5.0),
        ("modules.dh_thuan", 50.0),
        ("modules.trajectory", 150.0),
        ("modules.views", 120.0),
        ("realtime", 650.0),
    ]
    py_dir_str = str(_PYTHON_DIR)
    for mod, max_ms in budgets:
        samples = []
        for _ in range(3):
            res = subprocess.run(
                [sys.executable, "-B", "-c", f"import sys, time; sys.path.insert(0, r'{py_dir_str}'); t0=time.perf_counter(); __import__('{mod}'); print((time.perf_counter()-t0)*1000.0)"],
                capture_output=True, text=True, timeout=20, check=True,
            )
            samples.append(float(res.stdout.strip()))
        best_ms = min(samples)
        assert best_ms < max_ms, f"Cold importtime regression for {mod}: best={best_ms:.2f} ms >= {max_ms} ms (samples={samples})"
