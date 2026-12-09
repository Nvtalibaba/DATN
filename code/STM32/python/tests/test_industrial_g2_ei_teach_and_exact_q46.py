import math
import sys
import time
from pathlib import Path

import numpy as np
import pytest

PYTHON_DIR = Path(__file__).resolve().parents[1]
if str(PYTHON_DIR) not in sys.path:
    sys.path.insert(0, str(PYTHON_DIR))


def _simulate_2nd_order_residual_pp(u_cmd: np.ndarray, dt: float, f_hz: float, zeta: float = 0.035) -> float:
    """Exact discrete simulation of underdamped mode x_ddot + 2*z*w*x_dot + w^2*x = w^2*u during settle tail."""
    wn = 2.0 * math.pi * f_hz
    sub = max(8, int(math.ceil(dt / 0.00025)))
    h = dt / float(sub)
    x = float(u_cmd[0])
    v = 0.0
    u_tail = float(u_cmd[-1])
    for i in range(len(u_cmd) - 1):
        u0 = float(u_cmd[i])
        du = float(u_cmd[i + 1] - u0) / float(sub)
        for s in range(sub):
            u_cur = u0 + du * (s + 0.5)
            k1_x = v
            k1_v = wn * wn * (u_cur - x) - 2.0 * zeta * wn * v
            xm = x + 0.5 * h * k1_x
            vm = v + 0.5 * h * k1_v
            k2_x = vm
            k2_v = wn * wn * (u_cur - xm) - 2.0 * zeta * wn * vm
            x += h * k2_x
            v += h * k2_v
    tail_steps = max(40, int(math.ceil(0.30 / h)))
    tail_vals = np.empty(tail_steps, dtype=np.float64)
    for k in range(tail_steps):
        k1_x = v
        k1_v = wn * wn * (u_tail - x) - 2.0 * zeta * wn * v
        xm = x + 0.5 * h * k1_x
        vm = v + 0.5 * h * k1_v
        k2_x = vm
        k2_v = wn * wn * (u_tail - xm) - 2.0 * zeta * wn * vm
        x += h * k2_x
        v += h * k2_v
        tail_vals[k] = x - u_tail
    return float(np.max(tail_vals) - np.min(tail_vals))


def _min_dist_point_to_polyline(pt: np.ndarray, poly: np.ndarray) -> float:
    p0 = poly[:-1]
    p1 = poly[1:]
    seg = p1 - p0
    seg_len2 = np.sum(seg * seg, axis=1)
    safe_len2 = np.where(seg_len2 > 1e-18, seg_len2, 1.0)
    t = np.clip(np.sum((pt[None, :] - p0) * seg, axis=1) / safe_len2, 0.0, 1.0)
    proj = p0 + t[:, None] * seg
    return float(np.min(np.linalg.norm(proj - pt[None, :], axis=1)))


def test_g2_corner_blend_bounded_curvature_slerp_and_faster_excel_cycle():
    """Verify blend_corners_g2_bounded keeps vertex error <= max_dev_mm, protects vertical Z, keeps SO(3) & speeds up zig-zag excel_cycle."""
    from modules import thong_so_robot as ts, trajectory

    # Multi-corner zig-zag in XY + vertical pen drop/lift at the start and end
    P_mm = np.array(
        [
            [320.0, -40.0, 315.0],
            [320.0, -40.0, 300.0],  # sharp vertical touch-down (protected)
            [350.0, -40.0, 300.0],
            [350.0, 0.0, 300.0],
            [385.0, 0.0, 300.0],
            [385.0, 40.0, 300.0],
            [385.0, 40.0, 315.0],   # sharp vertical lift-off (protected)
        ],
        dtype=np.float64,
    )
    rpy = np.array(
        [
            [0.0, math.pi * 0.5, -0.10],
            [0.0, math.pi * 0.5, -0.05],
            [0.05, math.pi * 0.5, 0.0],
            [0.0, math.pi * 0.5, 0.05],
            [-0.05, math.pi * 0.5, 0.10],
            [0.0, math.pi * 0.5, 0.15],
            [0.0, math.pi * 0.5, 0.20],
        ],
        dtype=np.float64,
    )
    max_dev = 0.5
    p_blend, rpy_blend = trajectory.blend_corners_g2_bounded(
        P_mm, rpy, max_dev_mm=max_dev, protect_vertical_z=True, samples_per_corner=9
    )
    assert p_blend.shape[0] > P_mm.shape[0]
    assert rpy_blend.shape == (p_blend.shape[0], 3)
    assert np.allclose(p_blend[0], P_mm[0], atol=1e-12)
    assert np.allclose(p_blend[-1], P_mm[-1], atol=1e-12)

    # Vertical pen-touch / pen-lift vertices must remain exact sharp points
    assert any(np.allclose(row, P_mm[1], atol=1e-9) for row in p_blend), "Vertical touchdown corner was erroneously rounded"
    assert any(np.allclose(row, P_mm[-2], atol=1e-9) for row in p_blend), "Vertical lift-off corner was erroneously rounded"

    # Planar zig-zag vertices (2, 3, 4) must be within <= max_dev_mm + 1e-6 of blended polyline
    for k in (2, 3, 4):
        dev_k = _min_dist_point_to_polyline(P_mm[k], p_blend)
        assert dev_k <= max_dev + 1e-6, f"Vertex {k} exceeded max_dev_mm={max_dev}: dev={dev_k}"

    # Verify SO(3) rotation-matrix path support and RPY SLERP with varying RPY angles
    rpy_var = rpy.copy()
    rpy_var[:, 2] = np.linspace(-0.25, 0.25, len(P_mm))
    p_rpy_v, rpy_v_out = trajectory.blend_corners_g2_bounded(
        P_mm, rpy_var, max_dev_mm=0.5, protect_vertical_z=True, samples_per_corner=9
    )
    assert len(p_rpy_v) == len(p_blend) and rpy_v_out.shape == (len(p_rpy_v), 3)
    assert np.all(np.isfinite(rpy_v_out))
    R_seq = np.zeros((len(P_mm), 3, 3), dtype=np.float64)
    for i, (r, p, y) in enumerate(rpy):
        cr, sr = math.cos(r), math.sin(r)
        cp, sp = math.cos(p), math.sin(p)
        cy, sy = math.cos(y), math.sin(y)
        R_seq[i] = np.array(
            [
                [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                [-sp, cp * sr, cp * cr],
            ],
            dtype=np.float64,
        )
    p_rot, R_out = trajectory.blend_corners_g2_bounded(P_mm, R_seq, max_dev_mm=0.5, samples_per_corner=9)
    assert R_out.shape == (len(p_rot), 3, 3)
    eye3 = np.eye(3, dtype=np.float64)[None, :, :]
    ortho_err = float(np.max(np.abs(np.matmul(np.swapaxes(R_out, 1, 2), R_out) - eye3)))
    assert ortho_err < 1e-11, f"SO(3) orthogonality broken in G2 SLERP: err={ortho_err}"

    # 0-deg hairpin reversal (cos_th <= -0.985) must NOT round cusp and must preserve vertex + RPY[1]
    p_hair = np.array([[300.0, 0.0, 250.0], [330.0, 0.0, 250.0], [300.0, 0.0, 250.0]], dtype=np.float64)
    rpy_hair = np.array([[180.0, 0.0, 0.0], [180.0, 0.0, 60.0], [180.0, 0.0, 0.0]], dtype=np.float64)
    p_h_out, rpy_h_out = trajectory.blend_corners_g2_bounded(p_hair, rpy_hair, max_dev_mm=0.5)
    assert np.allclose(p_h_out, p_hair, atol=1e-9), f"0-deg hairpin vertex altered: {p_h_out}"
    assert np.allclose(rpy_h_out, rpy_hair, atol=1e-9), f"0-deg hairpin RPY altered: {rpy_h_out}"

    # Faster zig-zag cycle in TOPP-RA mode with corner_blend_mm=0.5 vs corner_blend_mm=0.0 + 0 pulse drift
    spd = np.asarray(ts.steps_per_degree_for_ppr(400.0), dtype=np.float64)
    zz_pts = np.array(
        [
            [330.0, -45.0, 290.0],
            [330.0, 45.0, 290.0],
            [350.0, 45.0, 290.0],
            [350.0, -45.0, 290.0],
            [370.0, -45.0, 290.0],
            [370.0, 45.0, 290.0],
            [390.0, 45.0, 290.0],
            [390.0, -45.0, 290.0],
        ],
        dtype=np.float64,
    )
    raw_zz = {
        "worksheet": "ZigZag",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": zz_pts,
        "input_RPY": np.tile(np.array([180.0, 0.0, 0.0], dtype=np.float64), (len(zz_pts), 1)),
        "input_rows": np.arange(2, 2 + len(zz_pts), dtype=np.int64),
    }
    info_orig = {}
    pts_orig = trajectory.excel_cycle(
        None,
        spacing_mm=2.0,
        dt_s=0.010,
        steps_per_degree=spd,
        info=info_orig,
        max_rate=50000,
        max_accel=50000,
        allow_above_hardware=True,
        raw_data=raw_zz,
        enable_toppra=True,
        shaper_mode="OFF",
        corner_blend_mm=0.0,
        pulses_per_rev=400.0,
    )
    info_blend = {}
    pts_blend = trajectory.excel_cycle(
        None,
        spacing_mm=2.0,
        dt_s=0.010,
        steps_per_degree=spd,
        info=info_blend,
        max_rate=50000,
        max_accel=50000,
        allow_above_hardware=True,
        raw_data=raw_zz,
        enable_toppra=True,
        shaper_mode="OFF",
        corner_blend_mm=0.5,
        pulses_per_rev=400.0,
    )
    assert info_orig["corner_blend_mm"] == 0.0 and info_blend["corner_blend_mm"] == 0.5
    t_orig_d1 = float(info_orig["optimized_durations"][1])
    t_blend_d1 = float(info_blend["optimized_durations"][1])
    assert t_blend_d1 < t_orig_d1, f"G2 corner blend did not speed up zig-zag D1: {t_blend_d1:.4f} >= {t_orig_d1:.4f}"

    pvt_b = trajectory.to_pvt_segments(pts_blend, spd, max_rate=200000.0, vel_scale=1.0)
    dp_sum = np.sum([seg[1] for seg in pvt_b], axis=0)
    assert np.all(dp_sum == 0), f"Non-zero closed-cycle pulse drift on G2 blended cycle: {dp_sum}"


def test_ei_shaper_wide_freq_robustness_25pct_beats_zvd_and_retime_phases():
    """Verify EI shaper reduces residual vibration >= 85% over ±25% (12.45..20.75 Hz), outperforms ZVD at ±25% edges, and survives retime_phases."""
    from modules import thong_so_robot as ts, trajectory

    f_nom = 16.60
    zeta = 0.035
    test_freqs = (12.45, 14.50, 16.60, 18.70, 20.75)

    for dt in (0.005, 0.010, 0.020):
        n_ramp = max(8, int(round(0.20 / dt)))
        q_in = np.concatenate([np.zeros(4), np.linspace(0.0, 25.0, n_ramp), np.full(4, 25.0)])
        q_ei = trajectory.apply_unified_zvd_shaper(q_in, dt, f_nom_hz=f_nom, zeta=zeta, mode="EI", v_tol=0.05)
        q_zvd = trajectory.apply_unified_zvd_shaper(q_in, dt, f_nom_hz=f_nom, zeta=zeta, mode="ZVD")
        assert abs(float(q_ei[0]) - float(q_in[0])) < 1e-12
        assert abs(float(q_ei[-1]) - float(q_in[-1])) < 1e-12

        ratios_ei = {}
        ratios_zvd = {}
        for f_actual in test_freqs:
            vib_off = _simulate_2nd_order_residual_pp(q_in, dt, f_actual, zeta=zeta)
            vib_ei = _simulate_2nd_order_residual_pp(q_ei, dt, f_actual, zeta=zeta)
            vib_zvd = _simulate_2nd_order_residual_pp(q_zvd, dt, f_actual, zeta=zeta)
            r_ei = vib_ei / max(vib_off, 1e-12)
            r_zvd = vib_zvd / max(vib_off, 1e-12)
            ratios_ei[f_actual] = r_ei
            ratios_zvd[f_actual] = r_zvd
            assert r_ei <= 0.15, (
                f"EI failed >= 85% attenuation at dt={dt}, f={f_actual} Hz: remaining={r_ei:.4f}"
            )
        assert ratios_ei[12.45] < ratios_zvd[12.45], (
            f"EI did not beat ZVD at -25% edge (12.45 Hz, dt={dt}): EI={ratios_ei[12.45]:.4f} vs ZVD={ratios_zvd[12.45]:.4f}"
        )
        assert ratios_ei[20.75] < ratios_zvd[20.75], (
            f"EI did not beat ZVD at +25% edge (20.75 Hz, dt={dt}): EI={ratios_ei[20.75]:.4f} vs ZVD={ratios_zvd[20.75]:.4f}"
        )

    # Full excel_cycle + retime_phases with shaper_mode="EI"
    spd = np.asarray(ts.steps_per_degree_for_ppr(400.0), dtype=np.float64)
    raw_line = {
        "worksheet": "EITest",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.array([[350.0, -35.0, 295.0], [410.0, 35.0, 295.0]], dtype=np.float64),
        "input_RPY": np.tile(np.array([180.0, 0.0, 0.0], dtype=np.float64), (2, 1)),
        "input_rows": np.array([2, 3], dtype=np.int64),
    }
    info_ei = {}
    pts_ei = trajectory.excel_cycle(
        None,
        spacing_mm=2.0,
        dt_s=0.010,
        steps_per_degree=spd,
        info=info_ei,
        max_rate=50000,
        max_accel=50000,
        allow_above_hardware=True,
        raw_data=raw_line,
        enable_toppra=True,
        shaper_mode="EI",
        corner_blend_mm=0.2,
        pulses_per_rev=400.0,
    )
    assert info_ei["shaper_mode"] == "EI"
    assert info_ei["zvd_enabled"] is True
    assert "min_manipulability" in info_ei and info_ei["min_manipulability"] > 0.0
    d_orig = info_ei["optimized_durations"]
    req_d = (d_orig[0] * 1.15, d_orig[1] * 1.15, d_orig[2] * 1.15)
    info_rt = {}
    pts_rt, _segs_rt, _counts_rt = trajectory.retime_phases(
        pts_ei,
        d_orig,
        req_d,
        spd,
        50000,
        50000,
        allow_above_hardware=True,
        pulses_per_rev=400.0,
        pre_zvd_points=info_ei.get("pre_zvd_points"),
        enable_zvd=True,
        shaper_mode="EI",
        dt_s=0.010,
        info=info_rt,
    )
    assert info_rt["shaper_mode"] == "EI"
    assert len(pts_rt) >= len(pts_ei)
    pvt_rt = trajectory.to_pvt_segments(pts_rt, spd, max_rate=200000.0, vel_scale=1.0)
    dp_sum_rt = np.sum([seg[1] for seg in pvt_rt], axis=0)
    assert np.all(np.abs(dp_sum_rt) <= 1), f"Pulse drift after EI retime_phases: {dp_sum_rt}"


def test_yoshikawa_compute_manipulability_batch_speed_and_singularity_drop():
    """Verify compute_manipulability_batch runs < 5 ms for 2,000 poses, stays >= 0, and drops sharply as q5 -> 0 deg."""
    from modules import dh_nghich

    home_deg = np.array([0.0, 90.0, 0.0, 0.0, -90.0, 0.0], dtype=np.float64)
    _ = dh_nghich.compute_manipulability_batch(home_deg, degrees=True)  # warm up lazy norm/numpy

    rng = np.random.default_rng(2026)
    Q_2000 = np.radians(home_deg[None, :] + rng.uniform(-30.0, 30.0, size=(2000, 6)))
    t0 = time.perf_counter()
    w_2000 = dh_nghich.compute_manipulability_batch(Q_2000)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    assert w_2000.shape == (2000,)
    assert np.all(np.isfinite(w_2000)) and np.all(w_2000 >= 0.0)
    assert elapsed_ms < 5.0, f"compute_manipulability_batch too slow for 2000 samples: {elapsed_ms:.2f} ms"

    # Wrist singularity drop as q5 moves from -45 deg toward 0 deg
    q_sweep = np.repeat(home_deg[None, :], 4, axis=0)
    q_sweep[:, 4] = np.array([-45.0, -15.0, -2.0, 0.0], dtype=np.float64)
    w_sweep = dh_nghich.compute_manipulability_batch(q_sweep, degrees=True)
    assert w_sweep[0] > w_sweep[1] > w_sweep[2] > w_sweep[3] >= 0.0
    assert w_sweep[3] < 0.02 * w_sweep[0], f"Expected dramatic singularity drop at q5=0: {w_sweep}"


def test_firmware_main_c_q46_exact_128bit_residual_compensation_24k_slots_zero_snap():
    """Verify main.c Q17.46 128-bit residual compensation achieves natural diff == 0 before is_last_slot up to 24,000 slots & zero pinout change."""
    main_c_path = Path(__file__).resolve().parents[2] / "stm" / "ENCODER" / "Core" / "Src" / "main.c"
    src = main_c_path.read_text(encoding="utf-8")
    for token in (
        "} pvt_i128_t;",
        "pvt_mul_u64_i64",
        "pvt_div_round_i128_u32",
        "v0_i64 += pvt_div_round_i128_u32(err, n_slots);",
        "step_pin[AXES]={{GPIOE,9},{GPIOB,4},{GPIOD,12},{GPIOA,0},{GPIOC,6},{GPIOE,5}}",
        "dir_pin_bit[AXES]={1u<<0,1u<<1,1u<<3,1u<<4,1u<<5,1u<<6}",
        "brake_pin={GPIOB,14}",
        "USART1",
    ):
        assert token in src, f"Missing expected firmware symbol/pinout in main.c: {token}"

    Q46_ONE = 1 << 46
    Q46_HALF = 1 << 45
    INV_RATE = 1.0 / (0.16 * 400000.0)

    def _round_i64(x: float) -> int:
        return int(x + 0.5) if x >= 0.0 else int(x - 0.5)

    def _div_round_sym(num: int, den: int) -> int:
        if den <= 0:
            return 0
        neg = num < 0
        mag = -num if neg else num
        q = (mag + (den >> 1)) // den
        return -q if neg else q

    def _pvt_cubic_128bit_exact(dp: int, v0_q: int, v1_q: int, dt_slots: int) -> tuple[int, int, int]:
        n_slots = dt_slots if dt_slots > 0 else 1
        v0s = float(v0_q) * INV_RATE
        v1s = float(v1_q) * INV_RATE
        d_dp = float(dp)
        inv_t = 1.0 / float(n_slots)
        inv_t2 = inv_t * inv_t
        inv_t3 = inv_t2 * inv_t
        a = (v0s + v1s) * inv_t2 - 2.0 * d_dp * inv_t3
        b = 3.0 * d_dp * inv_t2 - (2.0 * v0s + v1s) * inv_t
        c = v0s
        q_scale = float(Q46_ONE)
        v0_i = _round_i64((a + b + c) * q_scale)
        a0_i = _round_i64((6.0 * a + 2.0 * b) * q_scale)
        j0_i = _round_i64((6.0 * a) * q_scale)
        c1 = n_slots
        c2 = (n_slots * (n_slots - 1)) // 2
        c3 = (n_slots * (n_slots - 1) * (n_slots - 2)) // 6 if n_slots >= 3 else 0
        sigma = c1 * v0_i + c2 * a0_i + c3 * j0_i
        target = dp * Q46_ONE
        v0_i += _div_round_sym(target - sigma, n_slots)
        return v0_i, a0_i, j0_i

    cases = [
        # (dt_slots, dp, v0_q, v1_q) covering short -> 24,000 slots, positive/negative/zero/asymmetric
        (10, 1, 10, 10),
        (400, 150, 1200, 1200),
        (4000, 1987, 3100, 3210),
        (4000, -1987, -3100, -3210),
        (12000, 6123, 0, 8192),
        (20000, 10999, 6400, 2100),
        (24000, 11731, 4123, 7891),
        (24000, -11731, -4123, -7891),
        (24000, 0, 0, 0),
    ]
    for dt_slots, dp, v0_q, v1_q in cases:
        vel, acc, jrk = _pvt_cubic_128bit_exact(dp, v0_q, v1_q, dt_slots)
        pos = 0
        emitted = 0
        for _ in range(dt_slots):
            pos += vel
            vel += acc
            acc += jrk
            while pos >= Q46_HALF:
                pos -= Q46_ONE
                emitted += 1
            while pos <= -Q46_HALF:
                pos += Q46_ONE
                emitted -= 1
        diff_before_snap = dp - emitted
        assert diff_before_snap == 0, (
            f"Natural Q17.46 integral missed target at dt_slots={dt_slots}, dp={dp}: diff={diff_before_snap}, pos_q46={pos}"
        )
        assert abs(pos) <= (dt_slots // 2) + 1, (
            f"Residual pos_q46 too large at dt_slots={dt_slots}: |pos|={abs(pos)}"
        )


def test_hmi_teach_waypoints_ei_shaper_and_g2_blend_flow():
    """Verify realtime.App Teach Waypoints + EI shaper + G2 0.5mm blend two-way sync, w_min diagnostics, and 0 pulse drift."""
    import realtime

    root = realtime.create_root()
    root.withdraw()
    app = realtime.App(root)
    try:
        app._reset_all_trajectory_defaults()
        app.set_motor_ppr("4000")
        app.apply_safe_nema23_45v_limits(validate_now=False)
        app.use_pvt_var.set(True)
        app.use_toppra_var.set(True)
        app.set_pvt_dt_ms("10 ms (100 Hz)")

        # Two-way sync between shaper_mode_var and use_zvd_var
        app.shaper_mode_var.set("EI Bền vững (±28%)")
        assert app.use_zvd_var.get() is True
        app.use_zvd_var.set(False)
        assert app._parse_shaper_mode(app.shaper_mode_var.get(), default="OFF") == "OFF"
        app.use_zvd_var.set(True)
        assert app._parse_shaper_mode(app.shaper_mode_var.get(), default="OFF") == "ZVD"

        # Enable EI + 0.5 mm G2 blend
        app.shaper_mode_var.set("EI Bền vững (±28%)")
        app.corner_blend_var.set("0.5 mm")
        assert app._parse_shaper_mode(app.shaper_mode_var.get()) == "EI"

        # < 2 waypoints must safely refuse
        app.teach_clear_waypoints()
        assert len(app.teach_waypoints) == 0
        assert app.teach_apply_as_trajectory(auto_calculate=False) is False
        app.teach_add_current_pose((0.0, 90.0, 0.0, 0.0, -90.0, 0.0))
        assert app.teach_apply_as_trajectory(auto_calculate=False) is False

        # Teach 3 distinct reachable waypoints forming a crisp corner
        app.teach_clear_waypoints()
        app.teach_add_current_pose((0.0, 90.0, 0.0, 0.0, -90.0, 0.0))
        app.teach_add_current_pose((10.0, 95.0, -10.0, 0.0, -85.0, 5.0))
        app.teach_add_current_pose((20.0, 90.0, 0.0, 0.0, -90.0, 10.0))
        assert len(app.teach_waypoints) == 3

        notes = []
        orig_note = app._note
        app._note = lambda msg, *args, **kwargs: (notes.append(str(msg)), orig_note(msg, *args, **kwargs))[-1]
        ok = app.teach_apply_as_trajectory(auto_calculate=True)
        assert ok is True, f"teach_apply_as_trajectory failed: notes={notes}"
        assert app.points is not None and len(app.points) >= 10
        assert app.pvt_segments is not None and len(app.pvt_segments) >= 10

        dp_sum = np.sum([seg[1] for seg in app.pvt_segments], axis=0)
        assert np.all(dp_sum == 0), f"Closed Teach->PVT trajectory drifted pulses: {dp_sum}"
        assert any("w_min=" in m for m in notes), f"Missing w_min diagnostic in notes: {notes}"
        assert (app._last_trajectory_info or {}).get("shaper_mode") == "EI"
        assert (app._last_trajectory_info or {}).get("corner_blend_mm") == pytest.approx(0.5)

        # Interlock guard when app.running = True: widgets disabled & teach_clear_waypoints does not erase points
        app.running = True
        app._update_control_buttons_interlock()
        for w_name in ("shaper_mode_selector", "corner_blend_selector", "btn_teach_apply", "btn_teach_clear"):
            w_obj = getattr(app, w_name, None)
            if w_obj is not None:
                assert str(w_obj.cget("state")) == "disabled", f"{w_name} must be disabled while running=True"
        app.teach_clear_waypoints()
        assert len(app.teach_waypoints) == 3, "teach_clear_waypoints erased waypoints while running=True"
    finally:
        app.running = False
        try:
            app._close()
        except Exception:
            try:
                root.destroy()
            except Exception:
                pass


def test_hmi_manual_timing_retime_preserves_ei_shaper_and_g2_blend():
    """Verify _apply_manual_timing() preserves EI shaper + 0.5mm G2 corner blend and produces zero closed-loop pulse drift."""
    import realtime

    root = realtime.create_root()
    root.withdraw()
    app = realtime.App(root)
    try:
        app._reset_all_trajectory_defaults()
        app.set_motor_ppr("4000")
        app.apply_safe_nema23_45v_limits(validate_now=False)
        app.use_pvt_var.set(True)
        app.use_toppra_var.set(True)
        app.set_pvt_dt_ms("10 ms (100 Hz)")
        app.shaper_mode_var.set("EI Bền vững (±28%)")
        app.corner_blend_var.set("0.5 mm")

        app.teach_clear_waypoints()
        app.teach_add_current_pose((0.0, 90.0, 0.0, 0.0, -90.0, 0.0))
        app.teach_add_current_pose((15.0, 95.0, -12.0, 0.0, -83.0, 0.0))
        app.teach_add_current_pose((25.0, 88.0, -5.0, 0.0, -83.0, 10.0))
        assert app.teach_apply_as_trajectory(auto_calculate=True) is True
        d_orig = tuple(app.plan_phase_durations)
        assert len(d_orig) == 3 and all(d > 0.0 for d in d_orig)

        scaled = [round(d * 1.4, 4) for d in d_orig]
        for entry_w, val_s in zip((app.entry_t_d1, app.entry_t_d2, app.entry_t_d3), scaled):
            entry_w.delete(0, "end")
            entry_w.insert(0, f"{val_s:.4f}")
        app._apply_manual_timing()

        assert (app._last_trajectory_info or {}).get("shaper_mode") == "EI"
        assert app.pvt_segments is not None and len(app.pvt_segments) >= 10
        t_new_total = float(app.points[-1][0])
        assert abs(t_new_total - sum(scaled)) <= 0.15, (
            f"Manual timing NO-OP: expected total ~{sum(scaled):.3f}s, got {t_new_total:.3f}s (orig={sum(d_orig):.3f}s)"
        )
        dp_sum = np.sum([seg[1] for seg in app.pvt_segments], axis=0)
        assert np.all(dp_sum == 0), f"Manual timing EI retime drifted pulses: {dp_sum}"
    finally:
        try:
            app._close()
        except Exception:
            try:
                root.destroy()
            except Exception:
                pass


def test_corner_blend_0_0_legacy_equivalence_and_ei_60ms_nyquist():
    """Verify corner_blend_mm=0.0 matches legacy excel_cycle 100% and EI mode works cleanly at coarse dt=60ms."""
    from modules import thong_so_robot as ts, trajectory

    spd = np.asarray(ts.steps_per_degree_for_ppr(400.0), dtype=np.float64)
    raw_sq = {
        "worksheet": "CompatCheck",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.array(
            [
                [350.0, -30.0, 295.0],
                [385.0, -30.0, 295.0],
                [385.0, 30.0, 295.0],
            ],
            dtype=np.float64,
        ),
        "input_RPY": np.tile(np.array([180.0, 0.0, 0.0], dtype=np.float64), (3, 1)),
        "input_rows": np.array([2, 3, 4], dtype=np.int64),
    }
    pts_legacy = trajectory.excel_cycle(
        None,
        spacing_mm=2.0,
        dt_s=0.010,
        steps_per_degree=spd,
        max_rate=50000,
        max_accel=50000,
        allow_above_hardware=True,
        raw_data=raw_sq,
        enable_zvd=True,
        pulses_per_rev=400.0,
    )
    pts_default = trajectory.excel_cycle(
        None,
        spacing_mm=2.0,
        dt_s=0.010,
        steps_per_degree=spd,
        max_rate=50000,
        max_accel=50000,
        allow_above_hardware=True,
        raw_data=raw_sq,
        enable_zvd=True,
        corner_blend_mm=0.0,
        shaper_mode="ZVD",
        pulses_per_rev=400.0,
    )
    assert np.allclose(np.asarray(pts_legacy), np.asarray(pts_default), atol=1e-12)

    # Coarse dt = 0.060 s (f_s = 16.67 Hz near f_nom = 16.60 Hz): EI mode must keep endpoints & attenuate
    q_ramp = np.concatenate([np.zeros(2), np.linspace(0.0, 20.0, 6), np.full(2, 20.0)])
    q_ei_60 = trajectory.apply_unified_zvd_shaper(q_ramp, 0.060, f_nom_hz=16.60, zeta=0.035, mode="EI")
    assert q_ei_60.shape[0] > q_ramp.shape[0]
    assert np.all(np.isfinite(q_ei_60))
    assert abs(float(q_ei_60[0]) - float(q_ramp[0])) < 1e-12
    assert abs(float(q_ei_60[-1]) - float(q_ramp[-1])) < 1e-12
    vib_raw = _simulate_2nd_order_residual_pp(q_ramp, 0.060, 16.60, zeta=0.035)
    vib_ei60 = _simulate_2nd_order_residual_pp(q_ei_60, 0.060, 16.60, zeta=0.035)
    assert vib_ei60 < 0.25 * vib_raw, f"EI at dt=60ms weak attenuation: {vib_ei60:.4f} vs {vib_raw:.4f}"


def test_telemetry_capture_batch_write_64lines_and_oserror_resilience(tmp_path):
    """Verify TelemetryCapture uses >= 64-line batching to cut disk I/O syscalls and survives OSError safely."""
    import json
    from modules import telemetry_capture

    assert telemetry_capture.DEFAULT_BATCH_LINES >= 64
    log_file = tmp_path / "run_batch_test.jsonl"
    cap = telemetry_capture.Capture(log_file, metadata={"mode": "M8_TEST"})
    try:
        for k in range(256):
            cap.record({"seq": k, "q": [float(k) * 0.1] * 6})
        cap.flush(timeout=2.0)
        assert cap.flush_batches <= 12, f"Expected batched disk flushes (<=12), got {cap.flush_batches}"
    finally:
        cap.close()

    lines = log_file.read_text(encoding="utf-8").splitlines()
    assert len(lines) == 258  # 1 metadata + 256 telemetry lines + 1 close summary footer
    assert json.loads(lines[-2])["seq"] == 255
    assert json.loads(lines[-1]).get("end") is True

    # OSError resilience on flush/write must not raise or crash worker thread
    err_file = tmp_path / "run_err_test.jsonl"
    cap_err = telemetry_capture.Capture(err_file, metadata={"mode": "ERR_TEST"}, batch_size=64)

    class _FailStream:
        def write(self, _s):
            raise OSError("disk full simulated")

        def flush(self):
            raise OSError("disk full simulated")

        def close(self):
            pass

    try:
        with cap_err._io_lock:
            old_stream = cap_err.stream
            cap_err.stream = _FailStream()
        try:
            old_stream.close()
        except Exception:
            pass
        for k in range(70):
            cap_err.record({"seq": k})
        cap_err.flush(timeout=1.0)
        assert cap_err.write_errors >= 1
        assert cap_err.dropped >= 1
    finally:
        cap_err.close()

    # [M8.2-BUG-02] Context manager `with Capture(...)` and `stop()` alias
    ctx_file = tmp_path / "run_ctx_test.jsonl"
    with telemetry_capture.Capture(ctx_file, metadata={"mode": "CTX"}) as cap_ctx:
        cap_ctx.record({"seq": 10})
        cap_ctx.record({"seq": 11})
    assert cap_ctx._closed is True
    ctx_lines = ctx_file.read_text(encoding="utf-8").splitlines()
    assert len(ctx_lines) == 4 and json.loads(ctx_lines[-2])["seq"] == 11

    stop_file = tmp_path / "run_stop_test.jsonl"
    cap_stop = telemetry_capture.Capture(stop_file, metadata={"mode": "STOP"})
    cap_stop.record({"seq": 22})
    cap_stop.stop()
    assert cap_stop._closed is True


def test_firmware_build_and_elf_itcm_q46_zero_veneers():
    """Verify main.c compiles clean with -Wall -Wextra (0 warnings) and ENCODER.elf .itcm_text hot handlers contain 0 Flash veneers."""
    import re
    import shutil
    import subprocess
    import tempfile

    enc_dir = Path(__file__).resolve().parents[2] / "stm" / "ENCODER"
    main_c = enc_dir / "Core" / "Src" / "main.c"
    elf_path = enc_dir / "Debug" / "ENCODER.elf"
    bat_text = (enc_dir / "build_stm32.bat").read_text(encoding="utf-8", errors="ignore")
    m_gcc = re.search(r'set\s+"GCC_DIR=([^"]+)"', bat_text)

    def _tool(exe: str) -> Path:
        if m_gcc:
            p = Path(m_gcc.group(1)) / exe
            if p.is_file():
                return p
        w = shutil.which(exe) or shutil.which(exe.replace(".exe", ""))
        assert w, f"Toolchain tool not found: {exe}"
        return Path(w)

    gcc_exe = _tool("arm-none-eabi-gcc.exe")
    nm_exe = _tool("arm-none-eabi-nm.exe")
    objdump_exe = _tool("arm-none-eabi-objdump.exe")

    with tempfile.TemporaryDirectory() as td:
        out_o = Path(td) / "main.o"
        cmd = [
            str(gcc_exe),
            str(main_c),
            "-mcpu=cortex-m7",
            "-std=gnu11",
            "-g3",
            "-DDEBUG",
            "-DUSE_PWR_LDO_SUPPLY",
            "-DUSE_HAL_DRIVER",
            "-DSTM32H723xx",
            "-c",
            f"-I{enc_dir / 'Core' / 'Inc'}",
            f"-I{enc_dir / 'Drivers' / 'STM32H7xx_HAL_Driver' / 'Inc'}",
            f"-I{enc_dir / 'Drivers' / 'STM32H7xx_HAL_Driver' / 'Inc' / 'Legacy'}",
            f"-I{enc_dir / 'Drivers' / 'CMSIS' / 'Device' / 'ST' / 'STM32H7xx' / 'Include'}",
            f"-I{enc_dir / 'Drivers' / 'CMSIS' / 'Include'}",
            "-O2",
            "-Wall",
            "-Wextra",
            "-mfpu=fpv5-d16",
            "-mfloat-abi=hard",
            "-mthumb",
            "-o",
            str(out_o),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
        assert res.returncode == 0, f"GCC failed:\n{res.stderr}"
        assert res.stderr.strip() == "", f"Expected 0 warnings, got:\n{res.stderr}"

    assert elf_path.is_file() and elf_path.stat().st_mtime >= main_c.stat().st_mtime, "ENCODER.elf stale relative to main.c"
    nm_out = subprocess.run([str(nm_exe), "-S", "-n", str(elf_path)], capture_output=True, text=True, timeout=30, check=True).stdout
    syms = {}
    sizes = {}
    for ln in nm_out.splitlines():
        parts = ln.split()
        if len(parts) == 3:
            try:
                syms[parts[2]] = int(parts[0], 16)
            except ValueError:
                pass
        elif len(parts) >= 4:
            try:
                syms[parts[3]] = int(parts[0], 16)
                sizes[parts[3]] = int(parts[1], 16)
            except ValueError:
                pass

    sitcm, eitcm = syms["_sitcm"], syms["_eitcm"]
    hot_funcs = [fn for fn in ("TIM6_DAC_IRQHandler", "DMA1_Stream4_IRQHandler", "dma_fill_half_pvt", "robot_feed", "pvt_compute_cubic_q46") if fn in syms]
    assert len(hot_funcs) >= 4
    for fn in hot_funcs:
        addr = syms[fn]
        assert sitcm <= addr < eitcm, f"{fn} not in ITCM: 0x{addr:x}"
        sz = max(4, sizes.get(fn, 64))
        dis = subprocess.run(
            [str(objdump_exe), "-d", f"--start-address=0x{addr:x}", f"--stop-address=0x{addr + sz:x}", str(elf_path)],
            capture_output=True,
            text=True,
            timeout=15,
            check=True,
        ).stdout
        assert "_veneer>" not in dis, f"Flash veneer found in ITCM function {fn}:\n{dis}"


def test_3d_tcp_speed_heatmap_profile_rendering_and_fast_60fps():
    """Verify compute_tcp_speed_profile & CuaSoRobot3D 3D TCP Speed Heatmap rendering and 60 FPS budget."""
    import matplotlib.pyplot as plt
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from modules import plot_data, views

    # Analytic 1D variable-speed path: x(t) = 350 + 50*t^2 -> v(t) = 100*t mm/s
    t_arr = np.linspace(0.0, 1.0, 51)
    pts_3d = np.column_stack([350.0 + 50.0 * (t_arr ** 2), np.zeros_like(t_arr), np.full_like(t_arr, 295.0)])
    speeds = plot_data.compute_tcp_speed_profile(pts_3d, timestamps=t_arr)
    assert speeds.shape == (50,)
    assert np.all(np.isfinite(speeds))
    assert speeds[0] < speeds[25] < speeds[-1]
    assert speeds[0] == pytest.approx(1.0, abs=0.2)
    assert speeds[-1] == pytest.approx(99.0, abs=0.5)

    c3d = plot_data.CuaSoRobot3D()
    try:
        agg = FigureCanvasAgg(c3d.fig)
        if not hasattr(agg, "blit"):
            agg.blit = lambda bbox=None: None
        c3d.canvas = agg
        dyn_arts = [
            c3d._robot_lines_collection,
            *c3d.robot_artists.values(),
            *c3d.trail_artists.values(),
            c3d.curvature_collection,
            c3d.speed_heatmap_collection,
        ]
        c3d.fast_cache = views.FastBlitAxisCache(c3d.ax, agg, dyn_arts)
        c3d.set_trails(calc_pts=pts_3d, trail_times={"calc": t_arr.tolist()})
        c3d.set_show_speed_heatmap(True, robot_type="calc")
        assert c3d.get_show_speed_heatmap() is True
        assert c3d.speed_heatmap_collection.get_visible() is True

        stats = c3d.get_tcp_speed_heatmap_values(robot_type="calc")
        assert stats["points_count"] == 51
        assert 0.0 < stats["min_speed_mm_s"] < stats["mean_speed_mm_s"] < stats["max_speed_mm_s"]

        # Warm up background blit cache once, then measure 20 incremental frames against 60 FPS (16.6 ms) budget
        c3d.update_pose(q_calc=(0.0, 90.0, 0.0, 0.0, -90.0, 0.0))
        t0 = time.perf_counter()
        for k in range(1, 21):
            c3d.update_pose(q_calc=(float(k), 90.0, 0.0, 0.0, -90.0, 0.0))
        per_frame_ms = ((time.perf_counter() - t0) * 1000.0) / 20.0
        assert per_frame_ms < 16.6, f"3D Speed Heatmap frame update missed 60 FPS budget: {per_frame_ms:.2f} ms"

        c3d.set_show_speed_heatmap(False)
        assert c3d.get_show_speed_heatmap() is False
        assert c3d.speed_heatmap_collection.get_visible() is False

        # [M8.2-BUG-01] Static 100-point trail: ON -> OFF -> ON must restore all 99 colored segments immediately
        t_100 = np.linspace(0.0, 2.0, 100)
        pts_100 = np.column_stack([340.0 + 30.0 * t_100, np.zeros(100), np.full(100, 295.0)])
        c3d.set_trails(calc_pts=pts_100, trail_times={"calc": t_100.tolist()})
        c3d.set_show_speed_heatmap(True, robot_type="calc")
        assert len(c3d.speed_heatmap_collection._segments3d) == 99 and c3d.speed_heatmap_collection.get_visible() is True
        c3d.set_show_speed_heatmap(False, robot_type="calc")
        assert len(c3d.speed_heatmap_collection._segments3d) == 0 and c3d.speed_heatmap_collection.get_visible() is False
        c3d.set_show_speed_heatmap(True, robot_type="calc")
        assert len(c3d.speed_heatmap_collection._segments3d) == 99 and c3d.speed_heatmap_collection.get_visible() is True
    finally:
        plt.close(c3d.fig)

    # Verify views.show_3d_robot & views.show_simulation Speed Heatmap integration
    import realtime
    root_v = realtime.create_root()
    root_v.withdraw()
    try:
        w_live = views.show_3d_robot(root_v)
        try:
            w_live.set_trails(calc_pts=pts_3d, trail_times={"calc": t_arr.tolist()})
            w_live.set_show_speed_heatmap(True, robot_type="calc")
            assert w_live.get_show_speed_heatmap() is True
            v_live = w_live.get_tcp_speed_heatmap_values(robot_type="calc")
            assert v_live["max_speed_mm_s"] >= v_live["min_speed_mm_s"] > 0.0
        finally:
            w_live.destroy()

        sim_pts = np.column_stack([np.linspace(0.0, 1.0, 16), np.linspace(0.0, 25.0, 16), np.full(16, 90.0), np.zeros(16), np.zeros(16), np.full(16, -90.0), np.zeros(16)])
        w_sim = views.show_simulation(root_v, sim_pts)
        try:
            w_sim.set_show_speed_heatmap(True)
            assert w_sim.get_show_speed_heatmap() is True
            v_sim = w_sim.get_tcp_speed_heatmap_values()
            assert v_sim["max_speed_mm_s"] >= v_sim["min_speed_mm_s"] >= 0.0
        finally:
            w_sim.destroy()
    finally:
        root_v.destroy()


def test_module_cold_importtimes_within_budget_after_m8():
    """Verify cold subprocess importtimes (no bytecode) remain well below M8 targets: protocol<5ms, trajectory<150ms, realtime<650ms."""
    import os
    import subprocess

    env = dict(os.environ)
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    env["OPENBLAS_NUM_THREADS"] = "1"
    env["OMP_NUM_THREADS"] = "1"
    env["MKL_NUM_THREADS"] = "1"
    targets = (
        ("modules.protocol", 5.0),
        ("modules.trajectory", 150.0),
        ("realtime", 650.0),
    )
    for mod, budget_ms in targets:
        samples = []
        for _ in range(3):
            out = subprocess.check_output(
                [sys.executable, "-B", "-c", f"import time; t0=time.perf_counter(); __import__('{mod}'); print((time.perf_counter()-t0)*1000.0)"],
                cwd=str(PYTHON_DIR),
                env=env,
                text=True,
                timeout=15,
            )
            samples.append(float(out.strip()))
        med = sorted(samples)[1]
        assert med < budget_ms, f"Cold importtime regression for {mod}: median={med:.2f} ms (samples={samples}) >= {budget_ms} ms"


def test_m8_1_audit_fixes_slerp_180_dup_retime_inherit_and_manip_guards():
    """Lock down M8.1 fixes [BUG-01..07]: ±180 SO(3) SLERP unwrap, dup-vertex merge + odd samples, retime info inheritance, and manip NaN/shape guards."""
    from modules import dh_nghich, dh_thuan, thong_so_robot as ts, trajectory

    # [BUG-01 & BUG-04] ±180 deg RPY crossover with consecutive duplicate vertex + even samples_per_corner
    p_dup = np.array(
        [
            [330.0, -30.0, 295.0],
            [360.0, -30.0, 295.0],
            [360.0, -30.0, 295.0],  # duplicate corner vertex
            [360.0, 30.0, 295.0],
        ],
        dtype=np.float64,
    )
    rpy_wrap = np.array(
        [
            [180.0, 0.0, 177.0],
            [180.0, 0.0, -179.0],
            [180.0, 0.0, -179.0],
            [180.0, 0.0, -177.0],
        ],
        dtype=np.float64,
    )
    p_bl, rpy_bl = trajectory.blend_corners_g2_bounded(
        p_dup, rpy_wrap, max_dev_mm=1.0, samples_per_corner=6
    )
    assert len(p_bl) >= 7
    dev_corner = _min_dist_point_to_polyline(np.array([360.0, -30.0, 295.0]), p_bl)
    assert dev_corner <= 1.0 + 1e-6, f"Merged dup corner dev exceeded 1.0mm: {dev_corner}"

    # Verify total SO(3) geodesic angle on SLERP across ±180 is ~6 deg, NOT ~354+ deg
    def _rpy_to_R(row):
        rr = np.radians(row)
        cr, sr = math.cos(rr[0]), math.sin(rr[0])
        cp, sp = math.cos(rr[1]), math.sin(rr[1])
        cy, sy = math.cos(rr[2]), math.sin(rr[2])
        return np.array(
            [
                [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                [-sp, cp * sr, cp * cr],
            ],
            dtype=np.float64,
        )

    R_seq = np.stack([_rpy_to_R(r) for r in rpy_bl], axis=0)
    step_angles_deg = []
    for i in range(len(R_seq) - 1):
        tr = float(np.trace(R_seq[i].T @ R_seq[i + 1]))
        ang = math.degrees(math.acos(max(-1.0, min(1.0, 0.5 * (tr - 1.0)))))
        step_angles_deg.append(ang)
    assert sum(step_angles_deg) == pytest.approx(6.0, abs=0.2), (
        f"SO(3) wrapped around 360 deg instead of short 6 deg arc: total={sum(step_angles_deg):.3f}"
    )

    # [BUG-06] retime_phases inherits shaper_mode=None & updates info['min_manipulability']
    spd = np.asarray(ts.steps_per_degree_for_ppr(400.0), dtype=np.float64)
    raw_seg = {
        "worksheet": "InheritCheck",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.array([[350.0, -25.0, 295.0], [400.0, 25.0, 295.0]], dtype=np.float64),
        "input_RPY": np.tile(np.array([180.0, 0.0, 0.0], dtype=np.float64), (2, 1)),
        "input_rows": np.array([2, 3], dtype=np.int64),
    }
    info_c = {}
    pts_c = trajectory.excel_cycle(
        None,
        spacing_mm=2.0,
        dt_s=0.060,
        steps_per_degree=spd,
        info=info_c,
        max_rate=50000,
        max_accel=50000,
        allow_above_hardware=True,
        raw_data=raw_seg,
        enable_toppra=True,
        shaper_mode="EI",
        pulses_per_rev=400.0,
    )
    d0 = info_c["optimized_durations"]
    info_rt = {"shaper_mode": "EI", "zvd_enabled": True}
    pts_rt, _segs, _cnts = trajectory.retime_phases(
        pts_c,
        d0,
        (d0[0] * 1.1, d0[1] * 1.1, d0[2] * 1.1),
        spd,
        50000,
        50000,
        allow_above_hardware=True,
        pulses_per_rev=400.0,
        pre_zvd_points=info_c.get("pre_zvd_points"),
        enable_zvd=None,
        shaper_mode=None,
        dt_s=0.060,
        info=info_rt,
    )
    assert info_rt.get("shaper_mode") == "EI"
    assert info_rt.get("min_manipulability", 0.0) > 0.0 and len(pts_rt) >= len(pts_c)

    # [BUG-07] compute_manipulability_batch rejects wrong shape or NaN/Inf
    with pytest.raises(ValueError):
        dh_nghich.compute_manipulability_batch(np.zeros((5,), dtype=np.float64))
    with pytest.raises(ValueError):
        dh_nghich.compute_manipulability_batch(np.array([0.0, 90.0, float("nan"), 0.0, -90.0, 0.0]))
    assert math.isfinite(float(dh_thuan.fk_all(np.radians([0.0, 90.0, 0.0, 0.0, -90.0, 0.0]))[-1, 0, 3]))

    # [M8.1-BUG-02 & BUG-03] Star5 TOPPRA corner_blend_mm=0.5 finishes d1 < 5.0s; 1,300-vertex zig-zag does not overflow 100k limit
    angles_star = np.linspace(0.0, 2.0 * math.pi, 11) + math.pi * 0.5
    radii_star = np.array([35.0 if i % 2 == 0 else 12.0 for i in range(11)], dtype=np.float64)
    p_star = np.column_stack(
        [
            365.0 + radii_star * np.sin(angles_star),
            radii_star * np.cos(angles_star),
            np.full(11, 295.0),
        ]
    )
    raw_star = {
        "worksheet": "Star5",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": p_star,
        "input_RPY": np.tile(np.array([180.0, 0.0, 0.0], dtype=np.float64), (len(p_star), 1)),
        "input_rows": np.arange(2, 2 + len(p_star), dtype=np.int64),
    }
    info_star = {}
    pts_star = trajectory.excel_cycle(
        None,
        spacing_mm=2.0,
        dt_s=0.010,
        steps_per_degree=spd,
        info=info_star,
        max_rate=50000,
        max_accel=50000,
        allow_above_hardware=True,
        raw_data=raw_star,
        enable_toppra=True,
        shaper_mode="OFF",
        corner_blend_mm=0.5,
        pulses_per_rev=400.0,
    )
    assert float(info_star["optimized_durations"][1]) < 5.0, (
        f"Star5 TOPPRA G2 bloated D1 duration: {info_star['optimized_durations']}"
    )
    assert len(pts_star) >= 20

    # 1,300-vertex zig-zag path with corner_blend_mm=0.5 must succeed cleanly without >100k point error
    n_zz = 1300
    t_zz = np.arange(n_zz, dtype=np.float64)
    p_1300 = np.column_stack(
        [
            335.0 + 0.04 * t_zz,
            18.0 * np.where((np.arange(n_zz) % 2) == 0, -1.0, 1.0),
            np.full(n_zz, 295.0),
        ]
    )
    raw_1300 = {
        "worksheet": "ZigZag1300",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": p_1300,
        "input_RPY": np.tile(np.array([180.0, 0.0, 0.0], dtype=np.float64), (n_zz, 1)),
        "input_rows": np.arange(2, 2 + n_zz, dtype=np.int64),
    }
    pts_1300 = trajectory.excel_cycle(
        None,
        spacing_mm=10.0,
        dt_s=0.020,
        steps_per_degree=spd,
        max_rate=50000,
        max_accel=50000,
        allow_above_hardware=True,
        raw_data=raw_1300,
        enable_toppra=False,
        shaper_mode="OFF",
        corner_blend_mm=0.5,
        pulses_per_rev=400.0,
    )
    assert 1300 < len(pts_1300) <= 100000


def test_m8_3_audit_fixes_limit_replan_cache_unhomed_teach_and_manual_ei():
    """Lock down M8.3 fixes [BUG-01..04]: cancel limit_replan_id on calc, bust blend cache on retime, safe unhomed teach default, manual EI mode_info."""
    import queue
    import realtime

    root = realtime.create_root()
    root.withdraw()
    app = realtime.App(root)
    try:
        app._reset_all_trajectory_defaults()
        app.set_motor_ppr("4000")
        app.apply_safe_nema23_45v_limits(validate_now=False)
        app.use_pvt_var.set(True)
        app.use_toppra_var.set(True)
        app.set_pvt_dt_ms("10 ms (100 Hz)")

        # [M8.3-BUG-03] Unhomed with dirty zero last_target & untouched jog_entries must use Q_HOME_DO (0,90,0,0,-90,0)
        app.homed = False
        app.last_target = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        wp_safe = app.teach_add_current_pose()
        assert wp_safe["q_deg"] == (0.0, 90.0, 0.0, 0.0, -90.0, 0.0)
        assert wp_safe["xyz_mm"] == pytest.approx((415.0, 0.0, 314.0), abs=1e-6)

        # Teach 3 sharp-corner waypoints & verify [M8.3-BUG-01] + [M8.3-BUG-02]
        app.teach_clear_waypoints()
        app.teach_add_current_pose((0.0, 90.0, 0.0, 0.0, -90.0, 0.0))
        app.teach_add_current_pose((15.0, 82.0, -10.0, 0.0, -75.0, 0.0))
        app.teach_add_current_pose((-10.0, 78.0, -15.0, 0.0, -70.0, 10.0))
        app.shaper_mode_var.set("EI Bền vững (±28%)")
        app.corner_blend_var.set("0.0 mm (Gốc)")
        assert app.teach_apply_as_trajectory(auto_calculate=True) is True
        assert app._last_trajectory_info.get("corner_blend_mm") == pytest.approx(0.0)
        pts_blend0 = np.asarray(app.points, dtype=np.float64)[:, 1:].copy()

        # Trigger _limits_edited() debounce timer, then immediately compute -> timer cancelled & segments preserved after 650 ms
        app.corner_blend_var.set("1.0 mm")
        app._limits_edited()
        assert app.limit_replan_id is not None
        app._calculate_trajectory_time()
        assert app.limit_replan_id is None
        pts_blend1_calc = np.asarray(app.points, dtype=np.float64)
        pvt_blend1_calc = list(app.pvt_segments)
        deadline = time.monotonic() + 0.70
        while time.monotonic() < deadline:
            root.update()
            time.sleep(0.02)
        assert app.segments is not None and app.pvt_segments is not None and len(app.pvt_segments) == len(pvt_blend1_calc)

        # Switch blend 0.0 -> 1.0 AFTER loading trajectory and run _apply_manual_timing(): must NOT reuse stale 0.0 mm cache
        app.corner_blend_var.set("0.0 mm (Gốc)")
        assert app.teach_apply_as_trajectory(auto_calculate=True) is True
        pts_0_reload = np.asarray(app.points, dtype=np.float64)
        app.corner_blend_var.set("1.0 mm")
        app._apply_manual_timing()
        assert app._last_trajectory_info.get("corner_blend_mm") == pytest.approx(1.0)
        pts_1_manual = np.asarray(app.points, dtype=np.float64)
        assert pts_1_manual.shape != pts_0_reload.shape or not np.allclose(pts_1_manual[:, 1:], pts_blend0[: len(pts_1_manual)], atol=1e-3)
        assert len(pts_blend1_calc) >= 10

        # [M8.3-BUG-04] Manual _plan_to with EI shaper records shaper_mode == "EI" in _motion_mode_info
        app.firmware_version = realtime.FIRMWARE_VERSION
        app.app_version = 460
        app.on = True
        app.homed = True
        app.faults = 0
        app.last_status = time.monotonic()
        app._is_ping_link_active = lambda: True
        app._check_brake_interlock = lambda *_a: True
        app._brake_released_state = True
        app.running = False
        app.paused = False
        app.pausing = False
        app.firmware_moving = False
        app.queue_estimate = 0
        app.manual_plan_token = None
        app.shaper_mode_var.set("EI Bền vững (±28%)")
        scales_m = app._scales(app.step_entry)
        app.commanded = tuple(int(round(q * sc)) for q, sc in zip(realtime.HOME_ANGLE, scales_m))
        while True:
            try:
                app.events.get_nowait()
            except queue.Empty:
                break
        assert app._plan_to([8.0, 92.0, -4.0, 0.0, -88.0, 0.0]) is True
        dl_ev = time.monotonic() + 3.0
        while time.monotonic() < dl_ev:
            app._poll()
            root.update()
            if app.manual_plan_token is None:
                break
            time.sleep(0.02)
        assert app.manual_plan_token is None
        assert (app._motion_mode_info or {}).get("shaper_mode") == "EI"
    finally:
        app.running = False
        try:
            app._close()
        except Exception:
            try:
                root.destroy()
            except Exception:
                pass
