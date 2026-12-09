"""Kiểm thử độc lập chuỗi tọa độ Excel 6D (X, Y, Z, Roll, Pitch, Yaw) cho cánh tay robot 6-DOF STM32."""

from __future__ import annotations

import math
import re
import struct
import subprocess
import sys
import tempfile
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk

import numpy as np
import openpyxl
import pytest

import realtime
from modules import dh_nghich, dh_thuan, plot_data, protocol, telemetry_capture, thong_so_robot, trajectory, trajectory_legacy, views


_TESTS_DIR = Path(__file__).resolve().parent
_PYTHON_DIR = _TESTS_DIR.parent
_TEST_SCALES = (20.0, 77.78, 111.11, 36.67, 23.33, 1.11)


def _write_xlsx(path: Path, rows: list[list[object]], sheet_name: str = "POINTS_XYZ_MM") -> Path:
    wb = openpyxl.Workbook()
    ws = wb.active
    ws.title = sheet_name
    for row in rows:
        ws.append(list(row))
    wb.save(path)
    wb.close()
    return path


def _so3_angle_rad(R1: np.ndarray, R2: np.ndarray) -> float:
    tr = float(np.trace(R1.T @ R2))
    cos_a = max(-1.0, min(1.0, 0.5 * (tr - 1.0)))
    return math.acos(cos_a)


def _expected_rpy_matrix(rpy_deg_row) -> np.ndarray:
    rx, ry, rz = np.radians(np.asarray(rpy_deg_row, dtype=np.float64))
    return dh_nghich.rpy_sang_R(float(rx), float(ry), float(rz))


@pytest.fixture(scope="module")
def headless_app():
    root = realtime.create_root()
    root.withdraw()
    app = realtime.App(root)
    try:
        yield app
    finally:
        try:
            app._close()
        except Exception:
            try:
                root.destroy()
            except Exception:
                pass


# ---------------------------------------------------------------------------
# (a) Input formats, units, backward compatibility, and strict rejection
# ---------------------------------------------------------------------------


def test_a1_excel_6d_headers_units_rad_aliases_and_y_vs_yaw_separation():
    """Hỗ trợ Roll/Pitch/Yaw, (deg/°/độ), Rx/Ry/Rz, tự đổi (rad)->deg và tách biệt Y (mm) khỏi Yaw."""
    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)

        # 1) Chuẩn tiếng Việt/Anh có đơn vị (mm), (deg), (°), (độ)
        p_deg = _write_xlsx(
            td_path / "std_deg.xlsx",
            [
                ["X (mm)", "Y (mm)", "Z (mm)", "Roll (°)", "Pitch (deg)", "Yaw (độ)"],
                [380.0, 10.0, 330.0, 180.0, 0.0, 0.0],
                [360.0, -25.0, 345.0, 175.0, 12.5, -15.0],
            ],
        )
        res_ui = realtime.App._parse_and_validate_excel_d2(str(p_deg))
        res_leg = trajectory_legacy.doc_d1_realtime_excel(str(p_deg))
        assert res_ui["orientation_mode"] == "6D"
        assert res_leg["has_rpy"] is True
        for res in (res_ui, res_leg):
            assert np.allclose(res["input_P"], [[380.0, 10.0, 330.0], [360.0, -25.0, 345.0]], atol=1e-12)
            assert np.allclose(res["input_RPY"], [[180.0, 0.0, 0.0], [175.0, 12.5, -15.0]], atol=1e-12)

        # 2) Alias Rx/Ry/Rz kèm (rad) -> tự động đổi sang độ, không nhầm cột Y với Yaw
        p_rad = _write_xlsx(
            td_path / "rx_ry_rz_rad.xlsx",
            [
                ["X", "Y", "Z", "Rx (rad)", "Ry [rad]", "Rz_rad"],
                [380.0, 42.0, 330.0, math.pi, 0.0, 0.0],
                [360.0, -18.5, 340.0, -math.pi, math.pi / 6.0, -math.pi / 4.0],
            ],
            sheet_name="XYZ_SPLINE",
        )
        res_rad_ui = realtime.App._parse_and_validate_excel_d2(str(p_rad))
        res_rad_leg = trajectory_legacy.doc_d1_realtime_excel(str(p_rad))
        for res in (res_rad_ui, res_rad_leg):
            assert res["worksheet"] == "XYZ_SPLINE"
            assert np.allclose(res["input_P"][:, 1], [42.0, -18.5], atol=1e-12)
            assert np.allclose(
                res["input_RPY"],
                [[180.0, 0.0, 0.0], [-180.0, 30.0, -45.0]],
                atol=1e-9,
            )

        # 3) Tên biến thể goc_roll / theta / psi (với cột Y đơn lẻ vẫn là tọa độ Y)
        p_alias = _write_xlsx(
            td_path / "alias_phi_theta_psi.xlsx",
            [
                ["X (mm)", "Y", "Z (mm)", "goc_roll", "theta (deg)", "psi (°)"],
                [390.0, 12.0, 325.0, 178.0, 5.0, -8.0],
                [370.0, 22.0, 335.0, 172.0, 10.0, 14.0],
            ],
        )
        res_alias = realtime.App._parse_and_validate_excel_d2(str(p_alias))
        assert np.allclose(res_alias["input_P"][:, 1], [12.0, 22.0], atol=1e-12)
        assert np.allclose(res_alias["input_RPY"], [[178.0, 5.0, -8.0], [172.0, 10.0, 14.0]], atol=1e-12)


def test_a2_excel_headerless_6col_3d_compat_and_partial_rpy():
    """Hỗ trợ sheet 6 cột không tiêu đề, 3 cột XYZ tương thích ngược & thiếu một phần cột góc."""
    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)

        # 6 cột không tiêu đề
        p_nohdr = _write_xlsx(
            td_path / "headerless_6col.xlsx",
            [
                [380.0, 0.0, 330.0, 180.0, 0.0, 0.0],
                [360.0, 20.0, 340.0, 175.0, 8.0, -12.0],
            ],
        )
        res_nh_ui = realtime.App._parse_and_validate_excel_d2(str(p_nohdr))
        res_nh_leg = trajectory_legacy.doc_d1_realtime_excel(str(p_nohdr))
        assert res_nh_ui["orientation_mode"] == "6D"
        assert res_nh_leg["has_rpy"] is True
        for res in (res_nh_ui, res_nh_leg):
            assert res["rpy_columns"] == (3, 4, 5)
            assert np.allclose(res["input_RPY"], [[180.0, 0.0, 0.0], [175.0, 8.0, -12.0]], atol=1e-12)

        # 3 cột XYZ tương thích ngược -> mặc định (180, 0, 0)
        p_3d = _write_xlsx(
            td_path / "xyz_3col.xlsx",
            [
                ["X", "Y", "Z"],
                [380.0, 0.0, 330.0],
                [360.0, 15.0, 340.0],
            ],
        )
        res_3d_ui = realtime.App._parse_and_validate_excel_d2(str(p_3d))
        res_3d_leg = trajectory_legacy.doc_d1_realtime_excel(str(p_3d))
        assert res_3d_ui["orientation_mode"] == "3D"
        assert res_3d_leg["has_rpy"] is False
        for res in (res_3d_ui, res_3d_leg):
            assert np.allclose(res["input_RPY"], [[180.0, 0.0, 0.0], [180.0, 0.0, 0.0]], atol=1e-12)

        # Chỉ có X, Y, Z, Pitch -> Roll kế thừa 180.0, Yaw kế thừa 0.0
        p_partial = _write_xlsx(
            td_path / "partial_pitch.xlsx",
            [
                ["X", "Y", "Z", "Pitch"],
                [380.0, 0.0, 330.0, 5.0],
                [360.0, 15.0, 340.0, -10.0],
            ],
        )
        res_p_ui = realtime.App._parse_and_validate_excel_d2(str(p_partial))
        res_p_leg = trajectory_legacy.doc_d1_realtime_excel(str(p_partial))
        assert res_p_ui["orientation_mode"] == "6D"
        assert res_p_leg["has_rpy"] is True
        for res in (res_p_ui, res_p_leg):
            assert np.allclose(res["input_RPY"], [[180.0, 5.0, 0.0], [180.0, -10.0, 0.0]], atol=1e-12)


@pytest.mark.parametrize(
    "case_name,rows",
    [
        (
            "text_in_angle",
            [
                ["X", "Y", "Z", "Roll", "Pitch", "Yaw"],
                [380.0, 0.0, 330.0, 180.0, 0.0, 0.0],
                [360.0, 10.0, 340.0, "abc", 5.0, 0.0],
            ],
        ),
        (
            "bool_in_angle",
            [
                ["X", "Y", "Z", "Roll", "Pitch", "Yaw"],
                [380.0, 0.0, 330.0, 180.0, 0.0, 0.0],
                [360.0, 10.0, 340.0, True, 5.0, 0.0],
            ],
        ),
        (
            "formula_error",
            [
                ["X", "Y", "Z", "Roll", "Pitch", "Yaw"],
                [380.0, 0.0, 330.0, 180.0, 0.0, 0.0],
                [360.0, 10.0, 340.0, "#VALUE!", 5.0, 0.0],
            ],
        ),
        (
            "nan_string",
            [
                ["X", "Y", "Z", "Roll", "Pitch", "Yaw"],
                [380.0, 0.0, 330.0, 180.0, 0.0, 0.0],
                [360.0, 10.0, 340.0, "NaN", 5.0, 0.0],
            ],
        ),
        (
            "angle_over_3600",
            [
                ["X", "Y", "Z", "Roll", "Pitch", "Yaw"],
                [380.0, 0.0, 330.0, 180.0, 0.0, 0.0],
                [360.0, 10.0, 340.0, 3600.5, 0.0, 0.0],
            ],
        ),
        (
            "interleaved_blank_row",
            [
                ["X", "Y", "Z", "Roll", "Pitch", "Yaw"],
                [380.0, 0.0, 330.0, 180.0, 0.0, 0.0],
                [None, None, None, None, None, None],
                [360.0, 10.0, 340.0, 175.0, 5.0, 0.0],
            ],
        ),
    ],
)
def test_a3_excel_validation_rejects_bad_cells_nan_range_and_blank_rows(case_name, rows):
    """Từ chối chặt chẽ chữ, bool, #VALUE!, NaN/Inf, |góc| > 3600° và dòng trống xen kẽ."""
    with tempfile.TemporaryDirectory() as td:
        p = _write_xlsx(Path(td) / f"{case_name}.xlsx", rows)
        with pytest.raises((ValueError, trajectory_legacy.LoiNhap)):
            realtime.App._parse_and_validate_excel_d2(str(p))
        with pytest.raises((ValueError, trajectory_legacy.LoiNhap)):
            trajectory_legacy.doc_d1_realtime_excel(str(p))


def test_a4_nonfinite_float_nan_inf_rejected_in_raw_paths():
    """Từ chối float('nan') / float('inf') trên cả tao_d1_di_qua_diem & tao_d1_theo_buoc."""
    p_bad = np.array([[380.0, 0.0, 330.0], [360.0, 10.0, 340.0]], dtype=np.float64)
    rpy_nan = np.array([[180.0, 0.0, 0.0], [float("nan"), 0.0, 0.0]], dtype=np.float64)
    rpy_inf = np.array([[180.0, 0.0, 0.0], [180.0, float("inf"), 0.0]], dtype=np.float64)
    for bad_rpy in (rpy_nan, rpy_inf):
        with pytest.raises(trajectory_legacy.LoiNhap):
            trajectory_legacy.tao_d1_di_qua_diem(p_bad, bad_rpy, [2, 3])
        with pytest.raises(trajectory_legacy.LoiNhap):
            trajectory_legacy.tao_d1_theo_buoc(p_bad, bad_rpy, [2, 3], 2.0)


# ---------------------------------------------------------------------------
# (b) In-place tool rotation (Delta XYZ = 0, Delta RPY != 0) & 6D duplicate filter
# ---------------------------------------------------------------------------


def test_b1_inplace_rotation_kept_and_true_6d_duplicates_filtered():
    """Dòng trùng cả XYZ & RPY bị lọc; dòng trùng XYZ nhưng khác RPY được giữ nguyên và chạy thông suốt."""
    rows = [
        ["X", "Y", "Z", "Roll", "Pitch", "Yaw"],
        [360.0, 0.0, 340.0, 175.0, 0.0, 0.0],
        [360.0, 0.0, 340.0, 175.0, 0.0, 0.0],
        [360.0, 0.0, 340.0, -175.0, 10.0, -15.0],
        [360.0, 0.0, 340.0, -175.0, 10.0, -15.0],
        [360.0, 0.0, 340.0, 180.0, 0.0, 10.0],
    ]
    with tempfile.TemporaryDirectory() as td:
        p = _write_xlsx(Path(td) / "inplace_rot.xlsx", rows)

        ui_raw = realtime.App._parse_and_validate_excel_d2(str(p))
        leg_raw = trajectory_legacy.doc_d1_realtime_excel(str(p))
        for res in (ui_raw, leg_raw):
            assert res["removed_duplicate_rows"] == [3, 5]
            assert len(res["input_P"]) == 3
            assert np.allclose(res["input_P"], [[360.0, 0.0, 340.0]] * 3, atol=1e-12)

        d_pass = trajectory_legacy.tao_d1_di_qua_diem(leg_raw["input_P"], leg_raw["input_RPY"], leg_raw["input_rows"], sample_count=3)
        assert len(d_pass["P"]) == 3
        assert np.allclose(d_pass["distances"], 0.0, atol=1e-12)
        assert float(np.sum(d_pass["distances_se3"])) > 5.0

        d_step = trajectory_legacy.tao_d1_theo_buoc(leg_raw["input_P"], leg_raw["input_RPY"], leg_raw["input_rows"], 2.0)
        assert len(d_step["P"]) >= 10
        assert np.allclose(d_step["P"], [360.0, 0.0, 340.0], atol=1e-12)
        assert not np.allclose(d_step["RPY"][0], d_step["RPY"][1])

        info: dict = {}
        pts = trajectory.excel_cycle(
            str(p),
            spacing_mm=2.0,
            dt_s=0.03,
            steps_per_degree=_TEST_SCALES,
            info=info,
        )
        assert len(pts) >= 10
        assert info["has_rpy_variation"] is True
        assert info["raw_d2_length_mm"] == pytest.approx(0.0, abs=1e-12)
        assert info["raw_d2_se3_length_mm"] > 5.0
        assert len(info["segments"]) == len(pts) - 1


def test_b2_pure_3d_constant_rpy_bit_exact_se3_equals_euclidean():
    """Với quỹ đạo 3D hằng RPY, metric SE(3) distances_se3 khớp chính xác Euclid 3D distances."""
    p = np.array([[415.0, 0.0, 314.0], [390.0, 15.0, 325.0], [365.0, 0.0, 340.0]], dtype=np.float64)
    r = np.array([[180.0, 0.0, 0.0]] * 3, dtype=np.float64)
    d1 = trajectory_legacy.tao_d1_theo_buoc(p, r, [2, 3, 4], 2.0)
    assert np.allclose(d1["distances_se3"], d1["distances"], atol=1e-12, rtol=0.0)


# ---------------------------------------------------------------------------
# (c) +-180 deg Euler wrap via SO(3) Quaternion SLERP
# ---------------------------------------------------------------------------


def test_c1_euler_180_wrap_takes_short_geodesic_arc_across_pipeline():
    """Roll +177° -> -177° đi cung ngắn 6° qua 180°, không quay vòng dài 354° qua 0° trên toàn pipeline."""
    rows = [
        ["X", "Y", "Z", "Roll", "Pitch", "Yaw"],
        [370.0, -10.0, 340.0, 177.0, 0.0, 0.0],
        [370.0, 10.0, 340.0, -177.0, 0.0, 0.0],
    ]
    R_start = _expected_rpy_matrix([177.0, 0.0, 0.0])
    max_geodesic_rad = math.radians(6.0) + 1e-6

    with tempfile.TemporaryDirectory() as td:
        p = _write_xlsx(Path(td) / "wrap180.xlsx", rows)
        raw = trajectory_legacy.doc_d1_realtime_excel(str(p))

        d_pass = trajectory_legacy.tao_d1_di_qua_diem(raw["input_P"], raw["input_RPY"], raw["input_rows"], sample_count=25)
        d_step = trajectory_legacy.tao_d1_theo_buoc(raw["input_P"], raw["input_RPY"], raw["input_rows"], 2.0)
        for name, d_obj in (("tao_d1_di_qua_diem", d_pass), ("tao_d1_theo_buoc", d_step)):
            for rpy_row in d_obj["RPY"]:
                R_cur = _expected_rpy_matrix(rpy_row)
                assert R_cur[2, 2] < -0.99, f"{name} đi nhầm vòng dài qua 0° tại {rpy_row}"
                assert _so3_angle_rad(R_start, R_cur) <= max_geodesic_rad, f"{name} lệch cung ngắn > 6° tại {rpy_row}"

        info: dict = {}
        pts = trajectory.excel_cycle(
            str(p),
            spacing_mm=2.0,
            dt_s=0.03,
            steps_per_degree=_TEST_SCALES,
            info=info,
        )
        n_d, n_d1, _ = info["phase_points"]
        d1_slice = pts[n_d - 1 : n_d - 1 + n_d1]
        for pt in d1_slice:
            R_fk = dh_thuan.fk_all(np.radians(pt[1:]))[-1][:3, :3]
            assert R_fk[2, 2] < -0.99, f"excel_cycle pha D2 đi vòng dài tại q={pt[1:]}"
            assert _so3_angle_rad(R_start, R_fk) <= max_geodesic_rad

        _, q_3d, _ = views._normalize_trajectory_points_for_3d({"P": d_step["P"], "RPY": d_step["RPY"]})
        assert len(q_3d) == len(d_step["P"])
        for q_row in q_3d:
            R_3d = dh_thuan.fk_all(np.radians(q_row))[-1][:3, :3]
            assert R_3d[2, 2] < -0.99, f"views 3D đi vòng dài tại q={q_row}"
            assert _so3_angle_rad(R_start, R_3d) <= max_geodesic_rad


# ---------------------------------------------------------------------------
# (d) 6-DOF kinematics precision, hardware limits, and 0 pulse drift
# ---------------------------------------------------------------------------


def test_d1_mixed_6d_kinematics_limits_and_zero_pulse_drift():
    """Quỹ đạo 6D hỗn hợp đạt sai số FK < 1e-9 (vị trí & SO(3)), 0 pulse drift & đúng giới hạn phần cứng."""
    waypoints_p = np.array(
        [
            [415.0, 0.0, 314.0],
            [360.0, 0.0, 340.0],
            [360.0, 0.0, 340.0],
            [380.0, 30.0, 330.0],
        ],
        dtype=np.float64,
    )
    waypoints_rpy = np.array(
        [
            [180.0, 0.0, 0.0],
            [177.0, 10.0, -10.0],
            [-177.0, 15.0, 15.0],
            [180.0, 0.0, 0.0],
        ],
        dtype=np.float64,
    )
    rows = [["X", "Y", "Z", "Roll", "Pitch", "Yaw"]] + [
        [float(px), float(py), float(pz), float(rr), float(rp), float(ry)]
        for (px, py, pz), (rr, rp, ry) in zip(waypoints_p, waypoints_rpy)
    ]

    with tempfile.TemporaryDirectory() as td:
        p = _write_xlsx(Path(td) / "mixed_6d.xlsx", rows)

        raw = trajectory_legacy.doc_d1_realtime_excel(str(p))
        d_step = trajectory_legacy.tao_d1_theo_buoc(raw["input_P"], raw["input_RPY"], raw["input_rows"], 2.0)
        q_rad, errors, jumps = trajectory_legacy.giai_ik(d_step["P"], d_step["RPY"], trajectory_legacy.Q_NHA)
        assert not errors and not jumps

        eye3 = np.eye(3, dtype=np.float64)
        for wp_idx in d_step["waypoint_indices"]:
            T_fk = dh_thuan.fk_all(q_rad[wp_idx])[-1]
            pos_err_m = float(np.linalg.norm(T_fk[:3, 3] - d_step["P"][wp_idx])) * 1e-3
            R_exp = _expected_rpy_matrix(d_step["RPY"][wp_idx])
            rot_err = float(np.linalg.norm(T_fk[:3, :3].T @ R_exp - eye3))
            assert pos_err_m < 1e-9, f"Sai số vị trí FK tại knot {wp_idx}: {pos_err_m} m"
            assert rot_err < 1e-9, f"Sai số xoay SO(3) tại knot {wp_idx}: {rot_err}"

        info: dict = {}
        points = trajectory.excel_cycle(
            str(p),
            spacing_mm=2.0,
            dt_s=0.03,
            steps_per_degree=_TEST_SCALES,
            info=info,
        )
        assert np.allclose(points[0][1:], thong_so_robot.Q_HOME_DO, atol=1e-9)
        assert np.allclose(points[-1][1:], thong_so_robot.Q_HOME_DO, atol=1e-9)

        segments = list(trajectory.to_segments(points, _TEST_SCALES, max_rate=50000, max_accel=20000))
        assert len(segments) == len(points) - 1

        home_steps = np.rint(np.asarray(thong_so_robot.Q_HOME_DO, dtype=np.float64) * np.asarray(_TEST_SCALES, dtype=np.float64)).astype(np.int64)
        cur_steps = home_steps.copy()
        prev_rates = np.zeros(6, dtype=np.float64)
        net_delta = np.zeros(6, dtype=np.int64)

        for dt_us, target_tuple in segments:
            assert 2000 <= dt_us <= 60000 and (dt_us % 10 == 0)
            nxt = np.asarray(target_tuple, dtype=np.int64)
            delta = nxt - cur_steps
            net_delta += delta
            rates = delta * (1_000_000.0 / float(dt_us))
            assert np.all(np.abs(rates) <= 50000.0 + 1e-6)
            allowance = 20000.0 * (float(dt_us) * 1e-6) + (1_000_000.0 / float(dt_us)) + 1e-6
            assert np.all(np.abs(rates - prev_rates) <= allowance)
            cur_steps = nxt
            prev_rates = rates

        assert np.array_equal(cur_steps, home_steps)
        assert np.array_equal(net_delta, np.zeros(6, dtype=np.int64))


# ---------------------------------------------------------------------------
# (e) Headless GUI, 3D views, plot diagnostics & importtime budgets
# ---------------------------------------------------------------------------


def test_e1_headless_gui_load_validate_calc_time_and_6d_plots(headless_app):
    """GUI headless nạp Excel 6D -> Kiểm tra quỹ đạo (không cần V/A) -> Tính thời gian -> views/plot 6D."""
    app = headless_app
    rows = [
        ["X", "Y", "Z", "Roll", "Pitch", "Yaw"],
        [415.0, 0.0, 314.0, 180.0, 0.0, 0.0],
        [360.0, 0.0, 340.0, 177.0, 10.0, -10.0],
        [360.0, 0.0, 340.0, -177.0, 15.0, 15.0],
        [380.0, 30.0, 330.0, 180.0, 0.0, 0.0],
    ]
    with tempfile.TemporaryDirectory() as td:
        p = _write_xlsx(Path(td) / "gui_6d.xlsx", rows)

        app._load(str(p))
        assert app.raw_d2 is not None
        assert app.raw_d2.get("orientation_mode") == "6D"
        assert "6D RPY" in app.d2_info_text.get()

        for e in app.trajectory_vmax_entries:
            e.delete(0, "end")
        for e in app.trajectory_amax_entries:
            e.delete(0, "end")
        pts_preview = app._ensure_preview_points_from_d2()
        assert pts_preview is not None and len(pts_preview) >= 4

        if "Bước d1 mm" in app.timing_entries:
            app.timing_entries["Bước d1 mm"].delete(0, "end")
            app.timing_entries["Bước d1 mm"].insert(0, "2.0")
        for e in app.trajectory_vmax_entries:
            e.insert(0, "5")
        for e in app.trajectory_amax_entries:
            e.insert(0, "10")
        app._calculate_trajectory_time()
        app.root.update_idletasks()
        assert getattr(app, "points", None) is not None and len(app.points) >= 10
        assert getattr(app, "segments", None) is not None and len(app.segments) == len(app.points) - 1

        pk = plot_data.planned_kinematics(app.points)
        for k in ("t", "q_deg", "xyz_mm", "rpy_deg", "drpy_deg_s", "ddrpy_deg_s2", "v_tcp_mm_s"):
            assert k in pk and len(pk[k]) == len(app.points)
            assert np.all(np.isfinite(pk[k]))

        rpy_res = plot_data.cartesian_quantities(pk["t"], pk["rpy_deg"], None)
        assert rpy_res["vi_tri"]["calc"].shape == (len(pk["t"]), 3)
        assert np.all(np.isfinite(rpy_res["vi_tri"]["calc"]))
        assert np.all(np.isfinite(rpy_res["van_toc"]["calc"]))
        assert np.all(np.isfinite(rpy_res["gia_toc"]["calc"]))

        stack = [app.root]
        while stack:
            w = stack.pop()
            if isinstance(w, (tk.Scrollbar, ttk.Scrollbar)) and str(w.cget("orient")) == "horizontal":
                pytest.fail(f"Phát hiện thanh cuộn ngang cấm trong UI: {w}")
            try:
                stack.extend(w.winfo_children())
            except Exception:
                pass


def test_e2_importtime_budgets_protocol_trajectory_realtime():
    """Ngân sách importtime: protocol < 5 ms, trajectory < 150 ms, App UI < 650 ms (python -B sạch)."""
    def _measure_import_ms(mod_name: str, runs: int = 3) -> float:
        code = (
            "import time\n"
            "t0 = time.perf_counter()\n"
            f"__import__({mod_name!r})\n"
            "print((time.perf_counter() - t0) * 1000.0)\n"
        )
        vals = []
        for _ in range(runs):
            res = subprocess.run(
                [sys.executable, "-B", "-c", code],
                cwd=str(_PYTHON_DIR),
                capture_output=True,
                text=True,
                check=True,
            )
            vals.append(float(res.stdout.strip().splitlines()[-1]))
        return min(vals)

    t_proto = _measure_import_ms("modules.protocol")
    t_traj = _measure_import_ms("modules.trajectory")
    t_rt = _measure_import_ms("realtime")

    assert t_proto < 5.0, f"protocol importtime {t_proto:.2f} ms >= 5 ms"
    assert t_traj < 150.0, f"trajectory importtime {t_traj:.2f} ms >= 150 ms"
    assert t_rt < 650.0, f"App UI importtime {t_rt:.2f} ms >= 650 ms"


def test_a5_reversed_columns_and_comma_decimals():
    """Đảo thứ tự cột (Yaw, Pitch, Roll, Z, Y, X) và số thập phân dấu phẩy + khoảng trắng."""
    with tempfile.TemporaryDirectory() as td:
        p = _write_xlsx(
            Path(td) / "rev_comma.xlsx",
            [
                ["X", "Yaw", "Z", "Pitch", "Y", "Roll"],
                [380.0, " -10,5 ", 330.0, " 5,5 ", " 12,5 ", 180.0],
                [360.0, 15.0, 340.0, -10.0, 20.0, -175.0],
            ],
        )
        ui = realtime.App._parse_and_validate_excel_d2(str(p))
        leg = trajectory_legacy.doc_d1_realtime_excel(str(p))
        for res in (ui, leg):
            assert np.allclose(res["input_P"], [[380.0, 12.5, 330.0], [360.0, 20.0, 340.0]], atol=1e-12)
            assert np.allclose(res["input_RPY"], [[180.0, 5.5, -10.5], [-175.0, -10.0, 15.0]], atol=1e-12)


def test_c2_pitch_90_gimbal_lock_slerp_endpoint_and_so3_continuity():
    """SLERP & trích xuất RPY qua gimbal lock Pitch = ±90° giữ liên tục SO(3) và chính xác 2 đầu mút."""
    eye3 = np.eye(3, dtype=np.float64)
    for pitch_sign in (90.0, -90.0):
        p_gl = np.array([[360.0, 0.0, 340.0], [360.0, 12.0, 340.0]], dtype=np.float64)
        rpy_gl = np.array([[15.0, pitch_sign, 25.0], [45.0, pitch_sign, -35.0]], dtype=np.float64)
        d_gl = trajectory_legacy.tao_d1_di_qua_diem(p_gl, rpy_gl, [2, 3], sample_count=21)
        R_start = _expected_rpy_matrix(rpy_gl[0])
        R_end = _expected_rpy_matrix(rpy_gl[-1])
        R_seq = [_expected_rpy_matrix(row) for row in d_gl["RPY"]]
        assert np.allclose(R_seq[0], R_start, atol=1e-12)
        assert np.allclose(R_seq[-1], R_end, atol=1e-12)
        for k, Rk in enumerate(R_seq):
            assert float(np.linalg.norm(Rk.T @ Rk - eye3)) < 1e-12
            if k > 0:
                assert _so3_angle_rad(R_seq[k - 1], Rk) < math.radians(10.0)


def test_d2_retime_and_slice_on_inplace_6d_rotation():
    """retime_phases & slice_remaining_trajectory hoạt động đúng trên quỹ đạo 6D xoay tại chỗ (ΔXYZ = 0)."""
    rows = [
        ["X", "Y", "Z", "Roll", "Pitch", "Yaw"],
        [360.0, 0.0, 340.0, 175.0, 0.0, 0.0],
        [360.0, 0.0, 340.0, -175.0, 15.0, -15.0],
        [360.0, 0.0, 340.0, 180.0, 0.0, 10.0],
    ]
    with tempfile.TemporaryDirectory() as td:
        p = _write_xlsx(Path(td) / "retime_slice_rot.xlsx", rows)
        info: dict = {}
        pts = trajectory.excel_cycle(
            str(p),
            spacing_mm=2.0,
            dt_s=0.03,
            steps_per_degree=_TEST_SCALES,
            info=info,
        )
        d1, d2, d3 = info["optimized_durations"]
        new_pts, new_segs, actual_durs = trajectory.retime_phases(
            pts,
            (d1, d2, d3),
            (d1 * 1.25, d2 * 1.25, d3 * 1.25),
            _TEST_SCALES,
            50000,
            20000,
        )
        assert len(new_pts) >= 10 and len(new_segs) == len(new_pts) - 1
        assert actual_durs[1] >= d2 * 1.20
        assert np.allclose(new_pts[-1][1:], thong_so_robot.Q_HOME_DO, atol=1e-9)

        rem_pts, rem_segs = trajectory.slice_remaining_trajectory(
            pts,
            len(pts) // 2,
            _TEST_SCALES,
            max_rate=50000,
            max_accel=20000,
        )
        assert len(rem_pts) >= 2 and len(rem_segs) == len(rem_pts) - 1
        assert np.allclose(rem_pts[-1][1:], thong_so_robot.Q_HOME_DO, atol=1e-9)


def test_e3_dothi_descartes_xyz_rpy_toggle_and_cleanup():
    """DoThiDescartes chuyển đổi qua lại XYZ <-> RPY cập nhật đúng nhãn trục, chú thích và đóng sạch."""
    t_arr = np.linspace(0.0, 2.0, 41)
    xyz = np.column_stack([360.0 + 10.0 * np.sin(t_arr), np.zeros_like(t_arr), 340.0 * np.ones_like(t_arr)])
    rpy = np.column_stack([180.0 + 15.0 * np.sin(t_arr), 10.0 * np.cos(t_arr), -12.0 * np.sin(t_arr)])
    g = plot_data.DoThiDescartes()
    try:
        g.set_data(t_arr, xyz, rpy_calc=rpy)
        g.set_display_space("rpy")
        assert "ROLL" in g.fig._suptitle.get_text().upper()
        assert g.axes["vi_tri"].get_ylabel() == "Góc (°)"
        assert g.axes["van_toc"].get_ylabel() == "Tốc độ (°/s)"
        assert g.axes["gia_toc"].get_ylabel() == "Gia tốc (°/s²)"
        g.set_display_space("xyz")
        assert g.axes["vi_tri"].get_ylabel() == "Vị trí (mm)"
        assert g.axes["van_toc"].get_ylabel() == "Vận tốc (mm/s)"
    finally:
        g.close()


def test_d3_stm32_pc0_estop_failsafe_bit6_protocol_and_diag():
    """Kiểm tra firmware PC0 E-STOP (không còn lỗi estop_nc_detected), bit 6 (0x40) trên protocol & cảnh báo realtime."""
    import struct
    main_c_path = _PYTHON_DIR.parent / "stm" / "ENCODER" / "Core" / "Src" / "main.c"
    c_src = main_c_path.read_text(encoding="utf-8")
    assert "estop_pin={GPIOC,0}" in c_src
    assert "estop_nc_detected" not in c_src, "Lỗi Fail-Dangerous: vẫn còn cờ estop_nc_detected làm mù PC0 E-STOP khi nhấn sẵn lúc bật nguồn"
    assert "read_estop_raw_high" in c_src
    assert "update_estop_debounce" in c_src
    assert "is_estop_tripped()" in c_src and "stop_now()" in c_src
    assert "0x40" in c_src, "Firmware chưa gắn bit 6 (0x40) của PC0 E-STOP vào STATUS.faults"

    # Kiểm chứng protocol.parse_status & parse_status_batch giải mã bit 6 (0x40) của E-STOP
    # Layout 57B: <IBB6i6iHB (uptime, flags, faults, 6x enc, 6x cmd, rq_aux, fw_ver)
    # flags=0x01 (ON), faults=0x40 (PC0 E-STOP tripped), rq_aux=0x8000 (brake_released bit 15) | ver=10
    pkt_estop = struct.pack("<IBB6i6iHB", 1000, 0x01, 0x40, *([0] * 6), *([0] * 6), 0x8000, 10)
    st = protocol.parse_status(pkt_estop)
    assert st["faults"] == 0x40
    assert st["alarm_mask"] == 0
    assert st["estop_tripped"] is True

    batch = protocol.parse_status_batch(pkt_estop, as_arrays=True)
    assert bool(batch["estop_tripped"][0]) is True
    assert bool(batch["motion_permitted"][0]) is False

    # Kiểm chứng realtime.get_diag_status_message(0x40) không bị & 63 cắt mất bit E-STOP
    diag_kind, diag_msg = realtime.get_diag_status_message(0x40)
    assert "estop" in diag_kind.lower() or "e-stop" in diag_msg.lower(), f"Mất cảnh báo E-STOP: {(diag_kind, diag_msg)}"


def test_a6_headerless_4_or_5_col_rejected():
    """Sheet không tiêu đề chỉ chấp nhận 3 hoặc 6 cột số; 4 hoặc 5 cột phải bị từ chối."""
    with tempfile.TemporaryDirectory() as td:
        for ncols, name in ((4, "hl_4col.xlsx"), (5, "hl_5col.xlsx")):
            rows = [
                [380.0, 0.0, 330.0, 180.0, 0.0][:ncols],
                [360.0, 10.0, 340.0, 175.0, 5.0][:ncols],
            ]
            p = _write_xlsx(Path(td) / name, rows)
            with pytest.raises((ValueError, trajectory_legacy.LoiNhap)):
                realtime.App._parse_and_validate_excel_d2(str(p))
            with pytest.raises((ValueError, trajectory_legacy.LoiNhap)):
                trajectory_legacy.doc_d1_realtime_excel(str(p))


def test_b3_compute_trajectory_digest_sensitive_to_rpy_changes(headless_app):
    """Cùng tọa độ XYZ nhưng đổi Roll/Pitch/Yaw phải tạo digest khác nhau để không dùng nhầm cache cũ."""
    app = headless_app
    p_in = np.array([[360.0, 0.0, 340.0], [380.0, 10.0, 330.0]], dtype=np.float64)
    raw1 = {"input_P": p_in, "input_RPY": np.array([[180.0, 0.0, 0.0], [180.0, 0.0, 0.0]], dtype=np.float64)}
    raw2 = {"input_P": p_in, "input_RPY": np.array([[180.0, 0.0, 0.0], [170.0, 15.0, -20.0]], dtype=np.float64)}
    d1 = app._compute_trajectory_digest("same.xlsx", raw1, 2.0, (50,) * 6, (100,) * 6, _TEST_SCALES)
    d2 = app._compute_trajectory_digest("same.xlsx", raw2, 2.0, (50,) * 6, (100,) * 6, _TEST_SCALES)
    assert d1 != d2


def test_e4_plot_data_sing_p0_gimbal_lock_and_set_time_window_rpy():
    """Khởi tạo tại sing_p[0] (Pitch=±90°) và DoThiDescartes.set_time_window() ở chế độ RPY hoạt động ổn định."""
    rpy_seq = np.array([[10.0, 90.0, 20.0], [25.0, 88.0, 10.0], [40.0, -90.0, -30.0]], dtype=np.float64)
    R_batch = np.stack([_expected_rpy_matrix(r) for r in rpy_seq], axis=0)
    rpy_out = plot_data._R_batch_to_unwrapped_rpy_deg(R_batch)
    assert rpy_out.shape == (3, 3) and np.all(np.isfinite(rpy_out))
    for k in range(3):
        assert np.allclose(_expected_rpy_matrix(rpy_out[k]), R_batch[k], atol=1e-11)

    t_arr = np.linspace(0.0, 2.0, 41)
    xyz = np.column_stack([360.0 + 10.0 * np.sin(t_arr), np.zeros_like(t_arr), 340.0 * np.ones_like(t_arr)])
    rpy = np.column_stack([180.0 + 15.0 * np.sin(t_arr), 10.0 * np.cos(t_arr), -12.0 * np.sin(t_arr)])
    g = plot_data.DoThiDescartes()
    try:
        g.set_display_space("rpy")
        g.set_data(t_arr, xyz, rpy_calc=rpy)
        g.set_time_window(0.2, 1.5)
        x0, x1 = g.axes["vi_tri"].get_xlim()
        assert x0 >= 0.15 and x1 <= 1.55
    finally:
        g.close()


def test_a7_reversed_rad_columns_and_csv_gimbal_lock():
    """Đảo toàn bộ thứ tự cột kèm (rad) có khoảng trắng & _csv_points_to_raw chính xác tại gimbal lock ±90°."""
    with tempfile.TemporaryDirectory() as td:
        p = _write_xlsx(
            Path(td) / "full_rev_rad.xlsx",
            [
                ["Yaw ( rad )", "goc roll", "Pitch", "Z (mm)", "Y", "X (mm)"],
                [math.pi / 4.0, 178.0, 5.0, 330.0, 10.0, 380.0],
                [-math.pi / 6.0, -178.0, -5.0, 340.0, -15.0, 360.0],
            ],
        )
        ui = realtime.App._parse_and_validate_excel_d2(str(p))
        leg = trajectory_legacy.doc_d1_realtime_excel(str(p))
        for res in (ui, leg):
            assert np.allclose(res["input_P"], [[380.0, 10.0, 330.0], [360.0, -15.0, 340.0]], atol=1e-12)
            assert np.allclose(res["input_RPY"], [[178.0, 5.0, 45.0], [-178.0, -5.0, -30.0]], atol=1e-9)

    q_test = np.array(
        [
            [0.0, 60.0, 30.0, 0.0, -90.0, 0.0],
            [0.0, 90.0, 0.0, 25.0, 0.0, -15.0],  # q2+q3+q5 = 90° -> Pitch singularity
        ],
        dtype=np.float64,
    )
    pts_csv = [(0.0, *q_test[0]), (0.5, *q_test[1])]
    raw_csv = trajectory_legacy._csv_points_to_raw(pts_csv)
    for k in range(2):
        R_fk = dh_thuan.fk_all(np.radians(q_test[k]))[-1][:3, :3]
        R_rec = _expected_rpy_matrix(raw_csv["input_RPY"][k])
        assert np.allclose(R_rec, R_fk, atol=1e-12)


def test_e5_plot_cartesian_rpy_wrap_and_dothi_init_rpy():
    """cartesian_quantities(mode='RPY') chống nhảy gai ±180°, DoThiDescartes(che_do='rpy') đúng nhãn ngay lúc khởi tạo."""
    t = np.linspace(0.0, 0.4, 201)
    roll_unwrapped = 180.0 + 15.0 * np.sin(2.0 * math.pi * t / 0.2)
    # Vận tốc lý thuyết lớn nhất = 15 * 2*pi / 0.2 ≈ 471.24 °/s
    roll_wrapped = ((roll_unwrapped + 180.0) % 360.0) - 180.0
    rpy_wrapped = np.column_stack([roll_wrapped, np.zeros_like(t), np.zeros_like(t)])

    # mode="RPY": góc unwrapped liên tục (không nhảy bậc 360°, biên độ ~30° quanh ±180°), cột 3 là quãng đường góc (~120°)
    q_rpy = plot_data.cartesian_quantities(t, rpy_wrapped, mode="RPY")
    assert q_rpy.shape == (len(t), 3) and np.all(np.isfinite(q_rpy))
    assert float(np.ptp(q_rpy[:, 0])) <= 31.0 and float(np.max(np.abs(np.diff(q_rpy[:, 0])))) <= 2.0
    for k in (0, 50, 100, 150, 200):
        assert _so3_angle_rad(_expected_rpy_matrix(q_rpy[k]), _expected_rpy_matrix(rpy_wrapped[k])) < 1e-9

    q_rpy_arc = plot_data.cartesian_quantities(t, rpy_wrapped, mode="RPY", include_path=True)
    assert q_rpy_arc.shape == (len(t), 4) and np.all(np.isfinite(q_rpy_arc))
    assert 115.0 <= float(q_rpy_arc[-1, 3]) <= 125.0

    # mode="Vận tốc RPY": đạo hàm góc qua nhánh cắt ±180° không nổ gai giả (> 5,000 °/s) & cột 3 khớp ||ω||_2 trên SO(3)
    w_res = plot_data.cartesian_quantities(t, rpy_wrapped, mode="Vận tốc RPY")
    assert w_res.shape == (len(t), 3) and np.all(np.isfinite(w_res))
    assert float(np.max(np.abs(w_res))) < 600.0, f"Nổ gai vận tốc góc qua nhánh cắt ±180°: max={np.max(np.abs(w_res))}"

    w_with_speed = plot_data.cartesian_quantities(t, rpy_wrapped, mode="Vận tốc RPY", include_path=True)
    assert w_with_speed.shape == (len(t), 4) and np.all(np.isfinite(w_with_speed))
    omega_so3 = plot_data._rpy_rates_to_so3_omega_deg_s(q_rpy, w_res)
    expected_norm = np.linalg.norm(omega_so3, axis=1)
    assert np.allclose(w_with_speed[2:-2, 3], expected_norm[2:-2], rtol=0.05, atol=10.0)

    g = plot_data.DoThiDescartes(che_do="rpy")
    try:
        assert g.axes["vi_tri"].get_ylabel() == "Góc (°)"
        assert g.axes["van_toc"].get_ylabel() == "Tốc độ (°/s)"
        assert g.axes["gia_toc"].get_ylabel() == "Gia tốc (°/s²)"
        xyz = np.column_stack([380.0 * np.ones_like(t), np.zeros_like(t), 340.0 * np.ones_like(t)])
        g.set_data(t, xyz)  # thiếu rpy_calc -> KHÔNG được vẽ X=380 mm làm Roll=380°
        y_roll = np.asarray(g.lines["vi_tri"]["x"].get_ydata(), dtype=float)
        assert y_roll.size == 0 or not np.any(np.abs(y_roll - 380.0) < 1.0)
        g.set_data(t, xyz, rpy_calc=rpy_wrapped)
        y_roll2 = np.asarray(g.lines["vi_tri"]["x"].get_ydata(), dtype=float)
        assert y_roll2.size >= 2 and float(np.max(np.abs(y_roll2))) <= 200.0
        g.set_display_space("xyz")
        y_x = np.asarray(g.lines["vi_tri"]["x"].get_ydata(), dtype=float)
        assert y_x.size >= 2 and np.allclose(y_x, 380.0, atol=1e-6)
    finally:
        g.close()


def test_d4_home_tcp_wrist_constants_singularity_margin_and_large_yaw_step():
    """Hằng số HOME_TCP/WRIST khớp FK (<1e-12), elbow_margin đúng tại Home & q3=±90°, Yaw thô 0->120->240->360 hợp lệ."""
    T_home = dh_thuan.fk_all(np.asarray(thong_so_robot.Q_HOME_RAD, dtype=np.float64))
    assert np.allclose(thong_so_robot.HOME_WRIST_POS_MM, T_home[4][:3, 3], atol=1e-12)
    assert np.allclose(thong_so_robot.HOME_TCP_POS_MM, T_home[6][:3, 3], atol=1e-12)

    m_res = dh_nghich.singularity_margin_and_branch_continuity_batch(
        np.radians([thong_so_robot.Q_HOME_DO, [0.0, 90.0, 90.0, 0.0, -90.0, 0.0], [0.0, 90.0, -90.0, 0.0, -90.0, 0.0]])
    )
    assert m_res["elbow_margin"][0] == pytest.approx(1.0, abs=1e-12)
    assert bool(m_res["is_near_singularity"][0]) is False
    assert float(m_res["elbow_margin"][1]) < 1e-9 and bool(m_res["is_near_singularity"][1]) is True
    assert float(m_res["elbow_margin"][2]) < 1e-9 and bool(m_res["is_near_singularity"][2]) is True

    with tempfile.TemporaryDirectory() as td:
        p = _write_xlsx(
            Path(td) / "yaw_360.xlsx",
            [
                ["X", "Y", "Z", "Roll", "Pitch", "Yaw"],
                [360.0, 0.0, 340.0, 180.0, 0.0, 0.0],
                [360.0, 0.0, 340.0, 180.0, 0.0, 120.0],
                [360.0, 0.0, 340.0, 180.0, 0.0, 240.0],
                [360.0, 0.0, 340.0, 180.0, 0.0, 360.0],
            ],
        )
        info: dict = {}
        pts = trajectory.excel_cycle(str(p), spacing_mm=2.0, dt_s=0.03, steps_per_degree=_TEST_SCALES, info=info)
        assert len(pts) >= 20 and len(info["segments"]) == len(pts) - 1


def test_a8_pitch_do_so3_180_dedup_trailing_note_and_telemetry_ndarray_meta(headless_app):
    """Đồng bộ Pitch (do)/pitch_do, lọc trùng +180° vs -180° SO(3), bỏ qua dòng chữ cột Note & telemetry_capture ndarray."""
    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        # 1) Pitch (do) / pitch_do không bị rơi về 0.0° + dòng đuôi chỉ có chữ cột Note
        p_do = _write_xlsx(
            td_path / "pitch_do_note.xlsx",
            [
                ["X", "Y", "Z", "Roll (do)", "Pitch (do)", "Yaw (do)", "Note"],
                [380.0, 0.0, 330.0, 180.0, 12.5, -5.0, "ok"],
                [360.0, 10.0, 340.0, 175.0, -8.5, 10.0, "end"],
                [None, None, None, None, None, None, "Ghi chu cuoi bang"],
            ],
        )
        ui = realtime.App._parse_and_validate_excel_d2(str(p_do))
        leg = trajectory_legacy.doc_d1_realtime_excel(str(p_do))
        for res in (ui, leg):
            assert np.allclose(res["input_RPY"][:, 1], [12.5, -8.5], atol=1e-12)
            assert len(res["input_P"]) == 2

        p_low = _write_xlsx(
            td_path / "pitch_do_lower.xlsx",
            [
                ["x", "y", "z", "pitch_do"],
                [380.0, 0.0, 330.0, 15.0],
                [360.0, 10.0, 340.0, -20.0],
            ],
        )
        assert np.allclose(realtime.App._parse_and_validate_excel_d2(str(p_low))["input_RPY"][:, 1], [15.0, -20.0], atol=1e-12)
        assert np.allclose(trajectory_legacy.doc_d1_realtime_excel(str(p_low))["input_RPY"][:, 1], [15.0, -20.0], atol=1e-12)

        # 2) Cùng XYZ với Roll = +180° và Roll = -180° là trùng SO(3) -> lọc vào removed_duplicate_rows & Kiểm tra quỹ đạo PASS
        p_dup180 = _write_xlsx(
            td_path / "dup_180.xlsx",
            [
                ["X", "Y", "Z", "Roll", "Pitch", "Yaw"],
                [380.0, 0.0, 330.0, 180.0, 0.0, 0.0],
                [380.0, 0.0, 330.0, -180.0, 0.0, 0.0],  # trùng hướng SO(3) hàng 3 -> lọc
                [360.0, 10.0, 340.0, 175.0, 5.0, 0.0],
            ],
        )
        ui_180 = realtime.App._parse_and_validate_excel_d2(str(p_dup180))
        leg_180 = trajectory_legacy.doc_d1_realtime_excel(str(p_dup180))
        for res in (ui_180, leg_180):
            assert res["removed_duplicate_rows"] == [3]
            assert len(res["input_P"]) == 2

        app = headless_app
        app._load(str(p_dup180))
        pts_prev = app._ensure_preview_points_from_d2()
        assert pts_prev is not None and len(pts_prev) >= 2

        # 3) telemetry_capture.Capture tuần tự hóa metadata có np.ndarray an toàn
        cap_path = td_path / "cap_ndarray.jsonl"
        cap = telemetry_capture.Capture(str(cap_path), metadata={"scales": np.array([20.0, 77.78])})
        cap.close()
        assert cap_path.exists() and "20.0" in cap_path.read_text(encoding="utf-8")


def test_fw_02_04_05_08_09_protocol_ring_and_telemetry():
    """Kiểm tra rx_ring >= 2048 ([FW-05]), Decoder.feed thoát nhanh khỏi nhiễu A5 5A ([FW-04]), driver_mask 6 bit & motion_permitted ([FW-02]), move_payload ([FW-08]) và prune_telemetry_files ([FW-09])."""
    main_c_path = _PYTHON_DIR.parent / "stm" / "ENCODER" / "Core" / "Src" / "main.c"
    c_src = main_c_path.read_text(encoding="utf-8")
    m_def = re.search(r"#define\s+UART_RX_RING_SIZE\s+(\d+)u?", c_src)
    m_ring = re.search(r"\brx_ring\s*\[\s*(\d+)\s*\]", c_src)
    ring_sz = int(m_def.group(1)) if m_def else (int(m_ring.group(1)) if m_ring else 0)
    assert ring_sz >= 2048, f"rx_ring quá nhỏ (< 2048): {ring_sz}"

    # [FW-04]: 6 byte giả A5 5A FF 00 78 00 ngay trước ROBOT_STOP phải giải mã ra STOP lập tức (< 50 ms)
    dec = protocol.Decoder()
    stop_pkt = protocol.frame(protocol.STOP, 7, b"")
    t0 = time.perf_counter()
    frames = dec.feed(b"\xA5\x5A\xFF\x00\x78\x00" + stop_pkt)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    assert (protocol.STOP, 7, b"") in frames, f"Decoder.feed bị kẹt bởi header giả trước ROBOT_STOP: {frames}"
    assert elapsed_ms < 50.0, f"Decoder.feed quá chậm ({elapsed_ms:.2f} ms)"

    # [FW-02]: giải mã đầy đủ 6-bit driver_mask (ENA1..3 ở payload[54] bits 5..7, ENA4..6 ở payload[55] bits 3..5) không đụng rx_overflow (aux&0x04) & motion_permitted
    # queued=5, drv=0x3F, bench=2, rx_overflow=0, bypass=0, brake=1, ver=10
    rq_full_drv = 0x8000 | (5 | ((0x3F & 0x07) << 5)) | (((2 & 0x03) | (0x3F & 0x38)) << 8)
    pkt_on0 = struct.pack("<IBB6i6iHB", 1000, 0x00, 0x00, *([0] * 6), *([0] * 6), rq_full_drv, 10)
    b_on0 = protocol.parse_status_batch(pkt_on0, as_arrays=True)
    assert bool(b_on0["motion_permitted"][0]) is False
    pkt_drv = struct.pack("<IBB6i6iHB", 1000, 0x03, 0x00, *([0] * 6), *([0] * 6), rq_full_drv, 10)
    st_drv = protocol.parse_status(pkt_drv)
    assert st_drv["driver_mask"] == 0x3F, f"driver_mask sai: {st_drv['driver_mask']:#x}"
    assert st_drv["rx_overflow"] is False, "driver_mask đè lên bit rx_overflow (aux & 0x04)"
    assert st_drv["bench_output_mode"] == 2 and st_drv["queued"] == 5 and st_drv["motion_permitted"] is True
    b_drv = protocol.parse_status_batch(pkt_drv, as_arrays=True)
    assert int(b_drv["driver_mask"][0]) == 0x3F and bool(b_drv["rx_overflow"][0]) is False
    assert int(b_drv["bench_output_mode"][0]) == 2 and int(b_drv["queued"][0]) == 5 and bool(b_drv["motion_permitted"][0]) is True
    # Khi chỉ bật cờ rx_overflow (0x0400) và driver_mask=0 -> không rò sang driver_mask
    pkt_ovf = struct.pack("<IBB6i6iHB", 1000, 0x03, 0x00, *([0] * 6), *([0] * 6), 0x8000 | 0x0400 | 5, 10)
    st_ovf = protocol.parse_status(pkt_ovf)
    assert st_ovf["driver_mask"] == 0 and st_ovf["rx_overflow"] is True and st_ovf["queued"] == 5
    # [FW-02 Vòng 2]: ALM1..6 (faults=0x01, byp=0) là monitor-only, khớp main.c permitted() -> motion_permitted=True
    pkt_alm = struct.pack("<IBB6i6iHB", 1000, 0x03, 0x01, *([0] * 6), *([0] * 6), 0x8000 | 5, 10)
    assert protocol.parse_status(pkt_alm)["motion_permitted"] is True
    assert bool(protocol.parse_status_batch(pkt_alm, as_arrays=True)["motion_permitted"][0]) is True

    # [FW-08]: move_payload từ chối dt_us sai hoặc int32 tràn bằng ValueError (không rò struct.error)
    with pytest.raises((ValueError, TypeError)):
        protocol.move_payload(1999, (0,) * 6)
    with pytest.raises((ValueError, TypeError)):
        protocol.move_payload(60001, (0,) * 6)
    with pytest.raises(ValueError):
        protocol.move_payload(2000, (1 << 31, 0, 0, 0, 0, 0))

    # [FW-09]: prune_telemetry_files & Capture(max_files=1) trong TemporaryDirectory (không cần 'du_lieu') giữ đúng 1 tệp
    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        for i in range(3):
            f = td_path / f"run_00{i}.jsonl"
            f.write_text('{"k":1}\n', encoding="utf-8")
        cap = telemetry_capture.Capture(str(td_path / "run_099.jsonl"), max_files=1)
        cap.close()
        left = list(td_path.glob("run_*.jsonl"))
        assert len(left) == 1 and left[0].name == "run_099.jsonl", f"Capture(max_files=1) còn {len(left)} tệp: {left}"


def test_kin_01_to_09_cycle_retime_slice_excel_march_reach_and_import():
    """Kiểm định 6D KIN-01..09: xoay tại chỗ giữa đường, A max=10 v/s², slice_remaining, Excel Sheet2/P/R, _march_se3, ngoài tầm với & cold importtime < 150ms."""
    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        # [KIN-01]: Xoay tại chỗ giữa đường (Yaw 0 -> 45°) rồi tịnh tiến
        p_rot_mid = _write_xlsx(
            td_path / "rot_mid.xlsx",
            [
                ["X", "Y", "Z", "Roll", "Pitch", "Yaw"],
                [360.0, 0.0, 340.0, 180.0, 0.0, 0.0],
                [360.0, 0.0, 340.0, 180.0, 0.0, 45.0],
                [380.0, 10.0, 330.0, 180.0, 0.0, 45.0],
            ],
        )
        info_mid: dict = {}
        pts_mid = trajectory.excel_cycle(str(p_rot_mid), spacing_mm=2.0, dt_s=0.03, steps_per_degree=_TEST_SCALES, info=info_mid)
        assert len(pts_mid) >= 10 and len(info_mid["segments"]) == len(pts_mid) - 1

        # [KIN-02] & [KIN-03]: Đoạn ngắn 6D với Amax=4000 STEP/s², retime_phases & slice_remaining_trajectory ở k = n - 1
        p_short = _write_xlsx(
            td_path / "short_6d.xlsx",
            [
                ["X", "Y", "Z", "Roll", "Pitch", "Yaw"],
                [360.0, 0.0, 340.0, 180.0, 0.0, 0.0],
                [380.0, 10.0, 330.0, 175.0, 5.0, -10.0],
            ],
        )
        info_short: dict = {}
        vmax = (20000.0,) * 6
        amax = (4000.0,) * 6
        pts_s = trajectory.excel_cycle(
            str(p_short), spacing_mm=2.0, max_rate=vmax, max_accel=amax, steps_per_degree=_TEST_SCALES, info=info_short
        )
        assert pts_s[-1][0] < 20.0, f"[KIN-02] Quỹ đạo ngắn 6D bị giãn thời gian quá lớn: {pts_s[-1][0]:.2f}s"
        durs = info_short["optimized_durations"]
        new_pts, new_segs, act_durs = trajectory.retime_phases(
            pts_s, durs, (durs[0], max(durs[1], 4.0), durs[2]), _TEST_SCALES, vmax, amax
        )
        assert len(new_segs) == len(new_pts) - 1 and new_pts[-1][0] < 25.0
        rem_last_pts, rem_last_segs = trajectory.slice_remaining_trajectory(
            new_pts, len(new_pts) - 1, _TEST_SCALES, max_rate=vmax, max_accel=amax
        )
        assert len(rem_last_pts) >= 2 and len(rem_last_segs) >= 1
        mid_k = max(2, len(new_pts) // 2)
        rem_mid_pts, _ = trajectory.slice_remaining_trajectory(
            new_pts, mid_k, _TEST_SCALES, max_rate=vmax, max_accel=amax
        )
        orig_rem_t = new_pts[-1][0] - new_pts[mid_k][0]
        if orig_rem_t > 0.2:
            assert rem_mid_pts[-1][0] >= orig_rem_t * 0.6, (
                f"[KIN-03] slice_remaining_trajectory tăng tốc quá mức: {rem_mid_pts[-1][0]:.3f}s vs gốc {orig_rem_t:.3f}s"
            )

        # [KIN-04]: Headerless 6 cột có Sheet2 trống
        p_hl_s2 = _write_xlsx(
            td_path / "hl_sheet2.xlsx",
            [[380.0, 0.0, 330.0, 180.0, 0.0, 0.0], [360.0, 10.0, 340.0, 175.0, 5.0, -5.0]],
        )
        wb = openpyxl.load_workbook(p_hl_s2)
        wb.create_sheet("Sheet2")
        wb.save(p_hl_s2)
        wb.close()
        leg_s2 = trajectory_legacy.doc_d1_realtime_excel(str(p_hl_s2))
        assert len(leg_s2["input_P"]) == 2 and leg_s2["input_RPY"].shape == (2, 3)

        # [KIN-04 & HMI-04 Vòng 2/3]: Cả doc_d1_realtime_excel lẫn App._parse_and_validate_excel_d2 đọc headerless 6 cột thưa RPY
        p_hl_sparse_rpy = _write_xlsx(
            td_path / "hl_sparse_rpy.xlsx",
            [[350.0, 0.0, 250.0, None, None, None], [360.0, 10.0, 250.0, None, None, 45.0]],
        )
        leg_sp = trajectory_legacy.doc_d1_realtime_excel(str(p_hl_sparse_rpy))
        ui_sp = realtime.App._parse_and_validate_excel_d2(str(p_hl_sparse_rpy))
        assert np.allclose(leg_sp["input_RPY"], [[180.0, 0.0, 0.0], [180.0, 0.0, 45.0]], atol=1e-9)
        assert np.allclose(ui_sp["input_RPY"], [[180.0, 0.0, 0.0], [180.0, 0.0, 45.0]], atol=1e-9)

    # [KIN-05 Vòng 2]: tao_d1_theo_buoc giữ đỉnh xoay liên tiếp & lay_mau_d2_thich_ung_do_cong giữ góc xoay cuối 45°
    P_consec = np.array([[360.0, 0.0, 340.0], [360.0, 0.0, 340.0], [360.0, 0.0, 340.0]], dtype=np.float64)
    R_consec = np.array([[180.0, 0.0, 0.0], [180.0, 0.0, 30.0], [180.0, 25.0, 30.0]], dtype=np.float64)
    d1_consec = trajectory_legacy.tao_d1_theo_buoc(P_consec, R_consec, [1, 2, 3], 2.0)
    R_mid_target = _expected_rpy_matrix([180.0, 0.0, 30.0])
    min_ang = min(_so3_angle_rad(_expected_rpy_matrix(r), R_mid_target) for r in d1_consec["RPY"])
    assert min_ang < 0.02, f"[KIN-05] tao_d1_theo_buoc/_march_se3 bỏ qua đỉnh xoay trung gian (lệch {math.degrees(min_ang):.2f}°)"

    P_tail_rot = np.array([[350.0, 0.0, 250.0], [360.0, 0.0, 250.0], [360.0, 0.0, 250.0]], dtype=np.float64)
    R_tail_rot = np.array([[180.0, 0.0, 0.0], [180.0, 0.0, 0.0], [180.0, 0.0, 45.0]], dtype=np.float64)
    d2_curv = trajectory_legacy.lay_mau_d2_thich_ung_do_cong({"P": P_tail_rot, "RPY": R_tail_rot}, d_base=2.0, d_min=0.5)
    assert _so3_angle_rad(_expected_rpy_matrix(d2_curv["RPY"][-1]), _expected_rpy_matrix([180.0, 0.0, 45.0])) < 0.02

    # [KIN-07 Vòng 2]: Ngoài tầm với [5000,0,250] VÀ tư thế trong tầm với nhưng cả 8 nhánh đều vi phạm [Q_MIN, Q_MAX]
    out_ik = dh_nghich.solve_ik_optimal_branch_path_batch(np.eye(3)[None], np.array([[5000.0, 0.0, 250.0]]))
    assert not bool(np.any(out_ik["valid_mask"])), f"[KIN-07] Ngoài tầm với vẫn trả valid_mask=True: {out_ik['valid_mask']}"
    T_lim = dh_thuan.fk_all(np.radians([0.0, -45.0, 0.0, 0.0, -90.0, 0.0]))[-1]
    out_lim = dh_nghich.solve_ik_optimal_branch_path_batch(T_lim[:3, :3][None], T_lim[:3, 3][None])
    assert not bool(np.any(out_lim["valid_mask"])), f"[KIN-07] Tư thế vượt giới hạn cả 8 nhánh vẫn gán valid_mask=True: {out_lim['valid_mask']}"

    # [KIN-08]: _csv_points_to_raw khử trùng định hướng SO(3) quanh ±180° (q1=0, q2=90, q3=0, q4=0, q5=-90, q6=0 vs tương đương SO(3))
    pts_csv_dup = [
        (0.0, 0.0, 90.0, 0.0, 0.0, -90.0, 0.0),
        (0.2, 0.0, 90.0, 0.0, 0.0, -90.0, 0.0),
        (0.5, 5.0, 85.0, 5.0, 0.0, -85.0, 5.0),
    ]
    raw_csv_dup = trajectory_legacy._csv_points_to_raw(pts_csv_dup)
    assert len(raw_csv_dup["input_P"]) == 2 and len(raw_csv_dup["removed_duplicate_rows"]) == 1

    # [KIN-09]: Cold import modules.trajectory_legacy < 150 ms
    t_imp = subprocess.check_output(
        [
            sys.executable,
            "-B",
            "-c",
            "import sys,time; sys.path.insert(0, r'" + str(_PYTHON_DIR) + "'); t0=time.perf_counter(); import modules.trajectory_legacy; print((time.perf_counter()-t0)*1000.0)",
        ],
        text=True,
    ).strip()
    assert float(t_imp) < 150.0, f"[KIN-09] Cold import trajectory_legacy chậm ({float(t_imp):.1f} ms >= 150 ms)"


def test_hmi_01_06_07_09_verified_validate_failsafe_and_trace_cleanup(headless_app):
    """Kiểm định HMI-01/06/07/09: model_verified=True, _validate không đòi Vmax/Amax, ngắt COM #4b5563, không rò rỉ trace_add."""
    app = headless_app
    # [HMI-01] & [PLOT-01]: mặc định model_verified=True không cần truyền tay tham số
    assert app.model_verified is True
    q_arr = np.array([thong_so_robot.Q_HOME_DO, [5.0, 85.0, 5.0, 0.0, -85.0, 0.0]], dtype=np.float64)
    xyz = plot_data.quantities(np.array([0.0, 0.5]), q_arr, mode="XYZ")
    rpy_noarg = plot_data.quantities(np.array([0.0, 0.5]), q_arr, mode="RPY")
    assert xyz.shape == (2, 3) and bool(np.all(np.isfinite(xyz)))
    assert rpy_noarg.shape == (2, 3) and bool(np.all(np.isfinite(rpy_noarg)))

    # [HMI-07]: _disconnect đặt nút chuyển động về #4b5563 & reset driver_states
    app._disconnect(silent=True)
    assert app.driver_states == [False] * 6
    btn_run = app.__dict__.get("btn_run") or app.__dict__.get("btn_run_qd")
    if btn_run is not None:
        assert str(btn_run.cget("bg")).lower() == "#4b5563"

    # [HMI-05] & [HMI-09]: Mở & đóng _open_graph() 3 lần có đủ Combobox 'RPY' và không rò rỉ trace_add
    app._open_graph()
    gwin = app.__dict__.get("graph_window")
    if gwin is not None and gwin.winfo_exists():
        stack, combos = [gwin], []
        while stack:
            cur = stack.pop()
            if isinstance(cur, ttk.Combobox) and "RPY" in tuple(cur.cget("values")):
                combos.append(cur)
            try:
                stack.extend(cur.winfo_children())
            except Exception:
                pass
        assert combos, "[HMI-05] Combobox đồ thị _open_graph thiếu mục 'RPY'"
        gwin.destroy()
    app.root.update()
    base_traces = len(app.graph_mode.trace_info()) if hasattr(app, "graph_mode") and app.graph_mode is not None else 0
    for _ in range(3):
        app._open_graph()
        gwin = app.__dict__.get("graph_window")
        if gwin is not None and gwin.winfo_exists():
            gwin.destroy()
        app.root.update()
    after_traces = len(app.graph_mode.trace_info()) if hasattr(app, "graph_mode") and app.graph_mode is not None else 0
    assert after_traces <= base_traces, f"Rò rỉ trace_add trên graph_mode: {base_traces} -> {after_traces}"

    # [HMI-04 Vòng 2]: từ chối tiêu đề ['P', 'X', 'Y', 'Z'] và _normalize_raw_d2_in_ram(ndarray 4 cột)
    with pytest.raises(ValueError):
        app._normalize_raw_d2_in_ram(np.zeros((2, 4), dtype=np.float64))
    with tempfile.TemporaryDirectory() as td_bad:
        p_pxyz = _write_xlsx(Path(td_bad) / "pxyz.xlsx", [["P", "X", "Y", "Z"], [1.0, 360.0, 0.0, 340.0], [2.0, 370.0, 10.0, 330.0]])
        with pytest.raises((ValueError, trajectory_legacy.LoiNhap)):
            realtime.App._parse_and_validate_excel_d2(str(p_pxyz))

    # [HMI-06]: _validate thành công khi Vmax/Amax để trống VÀ không ngầm sinh app.segments / gọi excel_cycle
    with tempfile.TemporaryDirectory() as td:
        p = _write_xlsx(
            Path(td) / "val_no_vmax.xlsx",
            [
                ["X", "Y", "Z", "Roll", "Pitch", "Yaw"],
                [380.0, 0.0, 330.0, 180.0, 0.0, 0.0],
                [360.0, 10.0, 340.0, 175.0, 5.0, 0.0],
            ],
        )
        app._load(str(p))
        saved_vmax = [e.get() for e in (app.__dict__.get("trajectory_vmax_entries") or [])]
        saved_amax = [e.get() for e in (app.__dict__.get("trajectory_amax_entries") or [])]
        try:
            for e in app.__dict__.get("trajectory_vmax_entries") or []:
                e.delete(0, "end")
            for e in app.__dict__.get("trajectory_amax_entries") or []:
                e.delete(0, "end")
            app.segments = None
            app._validate()
            assert app.raw_d2 is not None and len(app.raw_d2["input_P"]) == 2
            assert app.segments is None, "[HMI-06] _validate() tự động chạy excel_cycle sinh app.segments trái phép"
            # [HMI-02] & [HMI-01 encoder_trail]: homed=False vẫn tính last_target; homed=True ghi encoder_trail > 0
            pkt_no_home = protocol.parse_status(
                struct.pack("<IBB6i6iHB", 2000, 0x01, 0x00, *([0] * 6), 200, 0, 0, 0, 0, 0, 0x8000, protocol.FIRMWARE_VERSION)
            )
            app._status(pkt_no_home, time.monotonic())
            assert app.last_target is not None and abs(float(app.last_target[0]) - 10.0) < 0.25, (
                f"[HMI-02] last_target vẫn None khi homed=False: {app.last_target}"
            )
            if hasattr(app, "ignore_encoder_hil"):
                app.ignore_encoder_hil = False
            if hasattr(app, "ignore_encoder_var") and app.ignore_encoder_var is not None:
                app.ignore_encoder_var.set(False)
            app.running = True
            app.encoder_trail.clear()
            pkt_homed = protocol.parse_status(
                struct.pack("<IBB6i6iHB", 2100, 0x03, 0x00, 200, 0, 0, 0, 0, 0, 200, 0, 0, 0, 0, 0, 0x8000, protocol.FIRMWARE_VERSION)
            )
            app._status(pkt_homed, time.monotonic())
            assert len(app.encoder_trail) > 0, "[HMI-01] encoder_trail rỗng sau STATUS(homed=True)"
            # App._decimate_min_max bảo toàn NaN
            t_dm = np.linspace(0.0, 20.0, 2500)
            v_dm = np.sin(t_dm)
            v_dm[1234] = np.nan
            _, v_dm_out = app._decimate_min_max(t_dm, v_dm, max_pts=200)
            assert np.any(~np.isfinite(v_dm_out)), "App._decimate_min_max xóa mất NaN ngăn cách"
            # [HMI-03 Vòng 3]: Gói STATUS cuối (moving=False, queued=0) sau Pause->Resume khi mcu_time == cur_last_t vẫn ghi đủ đích 10.0° vào app.history
            app.points = [(0.0, *thong_so_robot.Q_HOME_DO), (1.0, 10.0, 90.0, 0.0, 0.0, -90.0, 0.0)]
            app.run_started_at = 100.0
            app._planned_duration_s = 1.0
            app._run_origin_mcu_time = 10.0
            app._pause_mcu_accum = 0.2
            app._pause_mcu_started_at = None
            app.paused = app.pausing = False
            app._pause_cmd_latch_until = 0.0
            app.running = True
            app.history.clear()
            pkt_tail_mov = protocol.parse_status(
                struct.pack("<IBB6i6iHB", 11200, 0x0B, 0x00, *([0] * 6), 195, 0, 0, 0, 0, 0, 0x8000 | 1, protocol.FIRMWARE_VERSION)
            )
            app._status(pkt_tail_mov, time.monotonic())
            pkt_tail_done = protocol.parse_status(
                struct.pack("<IBB6i6iHB", 11220, 0x03, 0x00, *([0] * 6), 200, 0, 0, 0, 0, 0, 0x8000, protocol.FIRMWARE_VERSION)
            )
            app._status(pkt_tail_done, time.monotonic())
            if isinstance(app.history, realtime._NumpyTelemetryRing):
                _, _, rep_h, _ = app.history.get_continuous_arrays()
                last_q1_hist = float(rep_h[-1, 0])
            else:
                last_q1_hist = float(app.history[-1][2][0])
            assert abs(last_q1_hist - 10.0) < 0.05, f"[HMI-03] Rơi gói STATUS cuối sau Pause->Resume (chỉ tới {last_q1_hist:.3f}° thay vì 10.0°)"
            app.history.clear()
            # _planned_at(150_000.0) lúc nhàn rỗi (run_started_at=None, running=False) không trả None
            app.points = [(0.0, *thong_so_robot.Q_HOME_DO), (1.0, *thong_so_robot.Q_HOME_DO)]
            app.run_started_at = None
            app.running = False
            app._stream_plot_frozen = False
            assert app._planned_at(150_000.0) is not None, "[HMI-03] _planned_at(>1e5) trả None lúc chưa chạy"
        finally:
            for e, v in zip(app.__dict__.get("trajectory_vmax_entries") or [], saved_vmax):
                e.delete(0, "end")
                e.insert(0, v)
            for e, v in zip(app.__dict__.get("trajectory_amax_entries") or [], saved_amax):
                e.delete(0, "end")
                e.insert(0, v)


def test_plot_02_04_and_viz_01_02_03_contracts(headless_app):
    """Kiểm định PLOT-02/04 & VIZ-01/03: Đúng Gimbal lock ±90°, đạo hàm quanh 89.95°, CuaSoRobot3D triad theo model hiện, LTTB/Min-Max & show_path."""
    # [PLOT-02 Vòng 2]: Đúng Gimbal lock Pitch = -90° (R[2,0]=+1.0) & Pitch = +90° (R[2,0]=-1.0)
    q_gl = np.array([[0.0, 90.0, 0.0, 0.0, 0.0, 25.0], [0.0, 90.0, 0.0, 180.0, 0.0, 35.0]], dtype=np.float64)
    rpy_rec = plot_data.extract_tcp_rpy_deg_from_joints(q_gl, unwrap=False)
    for k in range(2):
        R_fk = dh_thuan.fk_all(np.radians(q_gl[k]))[-1, :3, :3]
        assert abs(abs(float(R_fk[2, 0])) - 1.0) < 1e-12 or abs(float(R_fk[2, 0])) >= 0.8
        assert np.allclose(_expected_rpy_matrix(rpy_rec[k]), R_fk, atol=1e-9)
    # Quỹ đạo RPY lướt sát 89.95° không nổ đạo hàm bất thường
    t_89 = np.linspace(0.0, 1.0, 101)
    rpy_89 = np.column_stack([20.0 * t_89, 89.0 + 0.95 * np.sin(math.pi * t_89), -10.0 * t_89])
    a_89 = plot_data.cartesian_quantities(t_89, rpy_89, mode="Gia tốc RPY")
    assert np.all(np.isfinite(a_89)) and float(np.max(np.abs(a_89))) < 50000.0, f"[PLOT-02] Nổ gia tốc RPY ở 89.95°: {np.max(np.abs(a_89))}"

    # CuaSoRobot3D & views.show_3d_robot: get_tcp_orientation tại Gimbal Lock ±90° có sin(roll ± yaw) != 0 thật sự & triad bám model 'stm' khi 'calc' ẩn
    q_gl_nz_list = (
        [35.0, 90.0, 0.0, 180.0, 0.0, 0.0],   # Pitch = +90°, R[1,2]=+0.5736 (sin != 0)
        [35.0, 90.0, 0.0, 0.0, 0.0, 0.0],     # Pitch = -90°, R[1,2]=+0.5736 (sin != 0)
        [0.0, 90.0, 0.0, 20.0, 0.0, 35.0],    # Góc chếch Pitch = -35°
    )
    win3d = plot_data.CuaSoRobot3D(master=headless_app.root)
    win_sr = views.show_3d_robot(headless_app.root, lambda: {"q_calc": thong_so_robot.Q_HOME_DO, "q_stm": thong_so_robot.Q_HOME_DO, "q_enc": thong_so_robot.Q_HOME_DO})
    try:
        assert hasattr(win_sr, "fig") and hasattr(win_sr, "canvas")
        for q_test_gl in q_gl_nz_list:
            R_gl_fk = dh_thuan.fk_all(np.radians(q_test_gl))[-1, :3, :3]
            win3d.update_pose(q_calc=q_test_gl, q_stm=thong_so_robot.Q_HOME_DO, q_enc=thong_so_robot.Q_HOME_DO)
            ori3d = win3d.get_tcp_orientation("calc")
            R_gl_3d = _expected_rpy_matrix([ori3d["roll_deg"], ori3d["pitch_deg"], ori3d["yaw_deg"]])
            assert float(np.linalg.norm(R_gl_3d - R_gl_fk)) < 1e-9, f"[PLOT-02] CuaSoRobot3D sai dấu Gimbal Lock cho q={q_test_gl}: {ori3d}"
            win_sr.update_pose(q_calc=q_test_gl, q_stm=thong_so_robot.Q_HOME_DO, q_enc=thong_so_robot.Q_HOME_DO)
            ori_sr = win_sr.get_tcp_orientation("calc")
            R_gl_sr = _expected_rpy_matrix([ori_sr["roll_deg"], ori_sr["pitch_deg"], ori_sr["yaw_deg"]])
            assert float(np.linalg.norm(R_gl_sr - R_gl_fk)) < 1e-9, f"[PLOT-02] show_3d_robot sai dấu Gimbal Lock cho q={q_test_gl}: {ori_sr}"

        q_stm_test = [15.0, 75.0, 10.0, 0.0, -85.0, 0.0]
        win3d.set_model_visible("calc", False)
        win3d.set_model_visible("stm", True)
        win3d.set_show_tcp_frame(True)
        win3d.update_pose(q_calc=q_gl_nz_list[0], q_stm=q_stm_test, q_enc=thong_so_robot.Q_HOME_DO)
        tx, ty, tz = win3d.tcp_frame_artists["x"].get_data_3d()
        p_stm_fk = dh_thuan.fk_all(np.radians(q_stm_test))[-1, :3, 3]
        assert np.allclose([tx[0], ty[0], tz[0]], p_stm_fk, atol=1e-2), (
            f"Triad vẫn dính 'calc' khi calc ẩn: origin={[tx[0], ty[0], tz[0]]} vs stm={p_stm_fk.tolist()}"
        )
    finally:
        win3d.close()
        win_sr.destroy()
        headless_app.root.update()

    # [PLOT-04]: LTTB & Min-Max bảo toàn đỉnh 500.0 cạnh NaN và giữ ranh giới NaN
    t_n = np.linspace(0.0, 10.0, 2000)
    y_n = np.sin(t_n)
    y_n[999] = 500.0
    y_n[1000] = np.nan
    tl, yl = plot_data.lttb_downsampling(t_n, y_n, n_bins=120)
    assert np.any(~np.isfinite(yl)) and float(np.nanmax(yl)) >= 499.0, "[PLOT-04] LTTB làm mất đỉnh 500.0 hoặc NaN"

    y_2d = np.column_stack([y_n] + [np.cos(t_n) for _ in range(5)])
    y_2d[1000, :] = np.nan
    tm, ym = views.decimate_minmax_envelope_batch(t_n, y_2d, target_points=120)
    assert np.any(~np.isfinite(ym[:, 0])) and float(np.nanmax(ym[:, 0])) >= 499.0

    # [VIZ-03]: show_path trên quỹ đạo xoay tại chỗ (ΔXYZ=0) không sập/cắt cụt & đóng gọn
    P_spin = np.tile([360.0, 0.0, 340.0], (50, 1))
    rpy_spin = np.column_stack([180.0 * np.ones(50), np.zeros(50), np.linspace(0.0, 45.0, 50)])
    win = views.show_path(headless_app.root, {"P": P_spin, "RPY": rpy_spin})
    try:
        headless_app.root.update()
        xlim = win.ax.get_xlim()
        assert (xlim[1] - xlim[0]) >= 20.0, f"Khung 3D xoay tại chỗ bị co hẹp quá mức: {xlim}"
    finally:
        win.destroy()
        headless_app.root.update()
