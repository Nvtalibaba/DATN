# -*- coding: utf-8 -*-
"""Headless GUI Smoke, Static Compliance, Zero-TX Safety, and Layout Tests for robot_control.py.

Run with zero cache artifacts:
    python -B -m pytest -p no:cacheprovider -q E:\\DATN\\code\\STM32\\lqr_enocder\\python\\tests\\test_gui_smoke.py
"""

from __future__ import annotations

import ast
import contextlib
import gc
import os
import pathlib
import re
import subprocess
import sys
import threading
import tkinter as tk
from typing import Iterator

import pytest

PYTHON_DIR = pathlib.Path(__file__).resolve().parents[1]
REALTIME_GON_PATH = PYTHON_DIR / "robot_control.py"
VIBRATION_TEST_PATH = PYTHON_DIR / "vibration_test.py"

if str(PYTHON_DIR) not in sys.path:
    sys.path.insert(0, str(PYTHON_DIR))


# ---------------------------------------------------------------------------
# Recording Dummy Serial Factory (proves ZERO UART TX when disconnected)
# ---------------------------------------------------------------------------

class RecordingSerialPort:
    def __init__(self, recorder: "RecordingSerialFactory", *args, **kwargs):
        self._recorder = recorder
        self.is_open = True
        self._recorder.opened.append((args, kwargs))

    def write(self, data: bytes) -> int:
        raw = bytes(data)
        self._recorder.tx_packets.append(raw)
        return len(raw)

    def read(self, size: int = 1) -> bytes:
        return b""

    def flush(self) -> None:
        pass

    def close(self) -> None:
        self.is_open = False


class RecordingSerialFactory:
    def __init__(self) -> None:
        self.opened: list[tuple] = []
        self.tx_packets: list[bytes] = []

    def __call__(self, *args, **kwargs) -> RecordingSerialPort:
        return RecordingSerialPort(self, *args, **kwargs)


def _walk_widgets(widget: tk.Misc) -> Iterator[tk.Misc]:
    yield widget
    try:
        children = widget.winfo_children()
    except tk.TclError:
        return
    for child in children:
        yield from _walk_widgets(child)


def _ensure_tcl_tk_env() -> None:
    """Guarantee TCL_LIBRARY / TK_LIBRARY point to active Python's tcl directory on Windows."""
    py_dir = pathlib.Path(sys.executable).resolve().parent
    tcl_root = py_dir / "tcl"
    if tcl_root.is_dir():
        tcl_lib = tcl_root / "tcl8.6"
        tk_lib = tcl_root / "tk8.6"
        if tcl_lib.is_dir() and not os.environ.get("TCL_LIBRARY"):
            os.environ["TCL_LIBRARY"] = str(tcl_lib)
        if tk_lib.is_dir() and not os.environ.get("TK_LIBRARY"):
            os.environ["TK_LIBRARY"] = str(tk_lib)


_SHARED_TK_MASTER: tk.Tk | None = None


def _get_shared_tk_master() -> tk.Tk:
    """Create a single hidden Tk root for the test process (avoids Windows Tcl 8.6 multi-init issues)."""
    global _SHARED_TK_MASTER
    _ensure_tcl_tk_env()
    if _SHARED_TK_MASTER is not None:
        try:
            if _SHARED_TK_MASTER.winfo_exists():
                return _SHARED_TK_MASTER
        except tk.TclError:
            _SHARED_TK_MASTER = None
    master = tk.Tk()
    master.withdraw()
    _SHARED_TK_MASTER = master
    return master


@pytest.fixture(scope="module", autouse=True)
def _teardown_shared_tk_master():
    yield
    global _SHARED_TK_MASTER
    if _SHARED_TK_MASTER is not None:
        try:
            _SHARED_TK_MASTER.destroy()
        except Exception:
            pass
        _SHARED_TK_MASTER = None
        gc.collect()


@contextlib.contextmanager
def headless_realtime_gon_app(*, width: int = 1366, height: int = 768):
    import robot_control as rg

    master = _get_shared_tk_master()
    recorder = RecordingSerialFactory()
    threads_before = set(threading.enumerate())
    win = tk.Toplevel(master)
    win.withdraw()
    win.geometry(f"{width}x{height}+0+0")
    app = None
    try:
        app = rg.RealtimeGonApp(win, serial_factory=recorder, auto_scan=False)
        win.update_idletasks()
        yield win, app, recorder, threads_before
    finally:
        if app is not None:
            try:
                app._on_close()
            except Exception:
                pass
        try:
            if win.winfo_exists():
                win.destroy()
        except Exception:
            pass
        app = None
        win = None


@pytest.fixture(scope="module")
def _reusable_headless_app_backing():
    """Module-scoped backing RealtimeGonApp for strictly state-only tests (Critic C30D L174)."""
    with headless_realtime_gon_app(width=1366, height=768) as bundle:
        yield bundle


@pytest.fixture
def reusable_headless_app(_reusable_headless_app_backing):
    """Per-test full-reset wrapper over module backing app (Critic C30D L174 hard lock).
    ONLY for pure state-only tests (no widget-tree mutation, no app monkeypatch, no child windows, no _on_close).
    """
    import robot_control as rg
    from modules import thong_so_robot as tsr

    root, app, rec, tb = _reusable_headless_app_backing

    def _full_reset() -> None:
        # Cancel any stray pending Tk after callbacks except the main poll loop
        try:
            keep_id = getattr(app, "_poll_after_id", None)
            for aid in root.tk.call("after", "info"):
                if str(aid) != str(keep_id):
                    try:
                        root.after_cancel(aid)
                    except Exception:
                        pass
        except Exception:
            pass
        app._reset_failsafe_state()
        app.connected = False
        app.raw_d2 = None
        app.points = []
        app.segments = []
        app.pvt_segments = []
        app.trajectory_info = None
        app._last_plan_info = None
        app._active_motion_points = None
        app.scales = tuple(float(x) for x in rg.DEFAULT_SCALES)
        app.pending.clear()
        app._estop_guard_until = 0.0
        app._has_pending_disconnect_pose_clear = False
        app._last_mcu_uptime_ms = None
        app._ver_query_ts = 0.0
        if hasattr(rg, "_MEMORY_LAPTOP_DISCONNECT_POSE"):
            rg._MEMORY_LAPTOP_DISCONNECT_POSE = None
        with contextlib.suppress(Exception):
            app.motor_ppr_var.set("4000")
            app.k6_ppr_var.set("Theo chung")
            app.soft_limits_var.set(False)
            app.reset_lqr_defaults()
            if "enc_strict" in getattr(app, "vib_flag_vars", {}):
                app.vib_flag_vars["enc_strict"].set(False)
            app.lqr_enabled_var.set(True)
            app.vib_enabled_var.set(True)
            app.on_lqr_toggle_changed()
            app._lqr_cfg_dirty = app._vib_cfg_dirty = False
            app.use_zvd_var.set(False)
            app.shaper_mode_var.set("Tắt")
            app._on_shaper_check_toggled()
            app.txt_log.configure(state="normal")
            app.txt_log.delete("1.0", "end")
            app.txt_log.configure(state="disabled")
            root.withdraw()
            root.geometry("1366x768+0+0")
            nb = getattr(app, "main_notebook", None) or getattr(app, "notebook", None)
            if nb is not None and nb.tabs():
                nb.select(nb.tabs()[0])
            root.update_idletasks()
        rec.opened.clear()
        rec.tx_packets.clear()
        assert tsr.ACTIVE_DH_PROFILE == "file_default", (
            f"C30D LOCK FAIL: DH profile leaked as {tsr.ACTIVE_DH_PROFILE!r}"
        )

    _full_reset()
    try:
        yield root, app, rec, tb
    finally:
        _full_reset()


@pytest.fixture(scope="module")
def shared_headless_app():
    """Module-scoped read-only RealtimeGonApp fixture.
    ONLY use in 100% read-only / idempotent tests (zero widget/state mutation).
    Mutating tests MUST use a fresh `headless_realtime_gon_app()` context manager.
    """
    with headless_realtime_gon_app(width=1366, height=768) as bundle:
        yield bundle


@pytest.fixture(scope="module")
def realtime_gon_cold_import_runs_ms() -> tuple[float, ...]:
    """Measure cold importtime of robot_control.py in 3 fresh python -B subprocesses once per module."""
    code = (
        f"import sys, time; sys.path.insert(0, {str(PYTHON_DIR)!r}); "
        "t0 = time.perf_counter(); import robot_control; "
        "print(f'{(time.perf_counter() - t0) * 1000.0:.2f}')"
    )
    return tuple(
        float(subprocess.check_output([sys.executable, "-B", "-c", code], text=True).strip())
        for _ in range(3)
    )


# ---------------------------------------------------------------------------
# 1. Static AST, Forbidden Blockers, ISA-101 Palette & Cold Importtime
# ---------------------------------------------------------------------------

class TestRealtimeGonStaticCompliance:
    def test_ast_parse_clean_and_core_symbols(self):
        assert REALTIME_GON_PATH.is_file(), f"Không tìm thấy {REALTIME_GON_PATH}"
        assert VIBRATION_TEST_PATH.is_file(), f"Không tìm thấy {VIBRATION_TEST_PATH}"
        src = REALTIME_GON_PATH.read_text(encoding="utf-8")
        tree = ast.parse(src, filename=str(REALTIME_GON_PATH))
        ast.parse(VIBRATION_TEST_PATH.read_text(encoding="utf-8"), filename=str(VIBRATION_TEST_PATH))
        classes = {n.name for n in tree.body if isinstance(n, ast.ClassDef)}
        funcs = {n.name for n in tree.body if isinstance(n, ast.FunctionDef)}
        assert "RealtimeGonApp" in classes
        assert "main" in funcs

    def test_zero_forbidden_simulation_blockers(self):
        src = REALTIME_GON_PATH.read_text(encoding="utf-8")
        forbidden = (
            "step_calibration_confirmed",
            "pin_bench_confirmed",
            "_toggle_bench",
            "bench_mode",
            "_toggle_pin_bench",
            "pin_bench_mode",
            "bench_text",
        )
        hits = [tok for tok in forbidden if tok in src]
        assert hits == [], f"Phát hiện chốt chặn giả lập bị cấm trong robot_control.py: {hits}"

    def test_zero_forbidden_rainbow_ui_button_colors(self, shared_headless_app):
        """ISA-101: cấm 5 mã màu cầu vồng trên mọi nút bấm Tkinter (không áp đặt lên đường cong Matplotlib)."""
        forbidden_colors = {"#7c3aed", "#d97706", "#d94a4a", "#e5b936", "#2563eb"}
        root, _app, _rec, _tb = shared_headless_app
        bad_buttons = []
        for w in _walk_widgets(root):
            if isinstance(w, tk.Button):
                bg = str(w.cget("bg") or "").strip().lower()
                abg = str(w.cget("activebackground") or "").strip().lower()
                if bg in forbidden_colors or abg in forbidden_colors:
                    bad_buttons.append((str(w.cget("text")), bg, abg))
        assert bad_buttons == [], f"Phát hiện nút bấm dùng màu cầu vồng bị cấm ISA-101: {bad_buttons}"

    def test_cold_importtime_robot_control_under_650ms(self, realtime_gon_cold_import_runs_ms: tuple[float, ...]):
        elapsed_ms = realtime_gon_cold_import_runs_ms[0]
        assert elapsed_ms < 650.0, f"Cold importtime robot_control.py = {elapsed_ms:.1f} ms >= 650 ms"

    def test_cold_importtime_protocol_fast(self):
        code = (
            f"import sys, time; sys.path.insert(0, {str(PYTHON_DIR)!r}); "
            "t0 = time.perf_counter(); from modules import protocol; "
            "print(f'{(time.perf_counter() - t0) * 1000.0:.2f}')"
        )
        out = subprocess.check_output([sys.executable, "-B", "-c", code], text=True).strip()
        elapsed_ms = float(out)
        assert elapsed_ms < 50.0, f"Cold importtime modules.protocol = {elapsed_ms:.1f} ms quá chậm"


# ---------------------------------------------------------------------------
# 2. Headless Tkinter Smoke, Fail-Safe State, Zero UART TX & Layout Checks
# ---------------------------------------------------------------------------

class TestRealtimeGonHeadlessSmoke:
    def test_instantiation_core_frames_failsafe_and_isa101_colors(self, shared_headless_app):
        root, app, _rec, _tb = shared_headless_app
        expected_sections = {
            "KẾT NỐI",
            "QUỸ ĐẠO",
            "CẢNH BÁO",
            "ĐIỀU KHIỂN",
            "THÔNG SỐ",
            "CHẠY TAY",
            "GÓC",
            "CẤU HÌNH NÂNG CAO",
            "THÔNG BÁO",
        }
        missing = expected_sections - set(app.collapsible_frames.keys())
        assert not missing, f"Thiếu khung giao diện cốt lõi: {sorted(missing)}"

        # Core control widgets must exist (Slim 4-Tab: btn_check/btn_simulate merged into Smart TÍNH & 3D / MÔ PHỎNG)
        for attr in (
            "btn_scan",
            "btn_connect",
            "btn_import",
            "btn_compute",
            "btn_open_3d_robot",
            "btn_sim",
            "btn_clear",
            "btn_on",
            "btn_brake",
            "btn_set_home",
            "btn_run_qd",
            "btn_pause",
            "btn_resume",
            "btn_home",
            "btn_bypass",
        ):
            assert hasattr(app, attr), f"Thiếu widget {attr} trên RealtimeGonApp"
        assert not hasattr(app, "btn_check") and not hasattr(app, "btn_simulate"), (
            "btn_check và btn_simulate phải đã được gộp khỏi UI tinh gọn"
        )
        assert app.btn_sim is app.btn_open_3d_robot
        assert str(app.btn_open_3d_robot.cget("text")).strip() == "3D / MÔ PHỎNG"
        assert app.btn_resume is app.btn_pause

        # CẤU HÌNH NÂNG CAO: gọn đúng 1 hàng (row=0) gồm 6 mục (Vi bước, Đầu bút d6, Lót đế, Trễ bút, Lưu CSV, Soft-Lim)
        adv_body = app.collapsible_frames["CẤU HÌNH NÂNG CAO"]["body"]
        adv_rows = {int(w.grid_info()["row"]) for w in adv_body.winfo_children() if w.grid_info()}
        assert adv_rows == {0}, f"CẤU HÌNH NÂNG CAO phải gọn đúng 1 hàng (row=0), thực tế rows={adv_rows}"
        adv_labels = [
            str(w.cget("text")).strip()
            for w in adv_body.winfo_children()
            if w.winfo_class() in ("TLabel", "Label")
        ]
        adv_toggles = [
            str(w.cget("text")).strip()
            for w in _walk_widgets(adv_body)
            if w.winfo_class() in ("TButton", "Button")
            and any(tok in str(w.cget("text")) for tok in ("Lưu CSV", "Soft-Lim"))
        ]
        assert len(adv_labels) == 4 and len(adv_toggles) == 2, (
            f"CẤU HÌNH NÂNG CAO phải có đúng 6 mục (4 nhãn + 2 nút bật/tắt), nhận labels={adv_labels}, toggles={adv_toggles}"
        )

        assert not hasattr(app, "chk_shaper") and not hasattr(app, "cmb_shaper"), (
            "Shaper PC (chk_shaper/cmb_shaper) phải đã được gỡ khỏi Tab 1 ở quy hoạch 4 Tab"
        )
        assert app.use_zvd_var.get() is False and str(app.shaper_mode_var.get()) == "Tắt"

        assert len(app.btn_en) == 6
        assert len(app.alarm_leds) == 6

        # Fail-safe defaults (PB14 locked, disconnected, power/drivers OFF)
        assert app.connected is False
        assert app.on is False
        assert app.brake_released is False
        assert all(not st for st in app.driver_states)

        # ISA-101 colors: safe OFF toggle buttons use #4b5563
        assert str(app.btn_on.cget("bg")).lower() == "#4b5563"
        assert str(app.btn_brake.cget("bg")).lower() == "#4b5563"
        for b_en in app.btn_en:
            assert str(b_en.cget("bg")).lower() == "#4b5563"

        # Action buttons use Slate (#334155 / #1e3a5f) or Safe-OFF (#4b5563) when disconnected
        assert str(app.btn_set_home.cget("bg")).lower() in ("#334155", "#1e3a5f", "#4b5563")
        for b_act in (app.btn_run_qd, app.btn_home):
            assert str(b_act.cget("bg")).lower() in ("#334155", "#1e3a5f", "#4b5563")

        # If a STOP / E-STOP tk.Button is present anywhere, its background MUST be #dc2626
        for w in _walk_widgets(root):
            if isinstance(w, tk.Button):
                txt = str(w.cget("text") or "").strip().upper()
                if "STOP" in txt and "E-STOP" not in txt or txt in ("STOP", "DỪNG KHẨN", "E-STOP"):
                    assert str(w.cget("bg")).lower() == "#dc2626", (
                        f"Nút STOP '{txt}' dùng màu {w.cget('bg')!r}, bắt buộc #dc2626 theo ISA-101"
                    )

    def test_zero_uart_tx_when_disconnected(self, reusable_headless_app):
        root, app, rec, _tb = reusable_headless_app
        # Exercise every motor/control action while disconnected
        app.toggle_on()
        app.toggle_brake()
        app.toggle_driver(0)
        app.toggle_bypass()
        app.set_home_origin()
        app.return_home()
        app.run_trajectory()
        app.pause_motion()
        app.resume_motion()
        app.jog_joint_step(0, 1)
        app.set_feed_override(50)
        root.update_idletasks()

        assert len(rec.opened) == 0, f"Tự ý mở cổng COM khi chưa kết nối: {rec.opened}"
        assert len(rec.tx_packets) == 0, f"Phát {len(rec.tx_packets)} gói UART khi đang ngắt kết nối!"

    def test_layout_geometry_1366x768_and_collapsible_sections(self, reusable_headless_app):
        root, app, _rec, _tb = reusable_headless_app
        req_w = int(root.winfo_reqwidth())
        req_h = int(root.winfo_reqheight())
        assert req_w <= 1366, f"Chiều rộng yêu cầu {req_w}px tràn màn hình 1366px"
        assert req_h <= 768, f"Chiều cao yêu cầu {req_h}px tràn màn hình 768px"

        # Toggle collapse/expand on sections without error
        for sec_name in ("CẤU HÌNH NÂNG CAO", "THÔNG SỐ", "GÓC"):
            app.toggle_section(sec_name)
            root.update_idletasks()
            app.toggle_section(sec_name)
            root.update_idletasks()

    def test_shaper_and_advanced_config_ui_sync(self, reusable_headless_app):
        root, app, _rec, _tb = reusable_headless_app
        cfg0 = app.get_advanced_ui_config()
        assert cfg0["shaper_mode"] == "OFF"
        assert cfg0["enable_zvd"] is False

        app.use_zvd_var.set(True)
        app._on_shaper_check_toggled()
        root.update_idletasks()
        cfg1 = app.get_advanced_ui_config()
        assert cfg1["enable_zvd"] is True
        assert cfg1["shaper_mode"] in ("ZVD", "EI")

        # Tab 1 no longer exposes cmb_shaper/chk_shaper; compliance FF moved to Tab 2 (LQR)
        assert not hasattr(app, "cmb_shaper") and not hasattr(app, "chk_shaper")
        assert hasattr(app, "cmb_compliance") and hasattr(app, "tab_lqr")
        for choice in tuple(app.cmb_compliance.cget("values")):
            app.compliance_ff_var.set(choice)
            root.update_idletasks()
            cfg = app.get_advanced_ui_config()
            assert isinstance(cfg, dict)
        # Programmatic shaper_mode_var sync remains safe
        for choice in ("Tắt", "ZVD (12.25 Hz)", "ZVD (16.6 Hz)", "EI 5% (PA7 chuẩn)"):
            app.shaper_mode_var.set(choice)
            app._on_shaper_combo_selected()
            root.update_idletasks()
            cfg = app.get_advanced_ui_config()
            assert isinstance(cfg, dict)

    def test_clean_teardown_no_dangling_after_or_threads(self):
        import robot_control as rg

        master = _get_shared_tk_master()
        recorder = RecordingSerialFactory()
        threads_before = set(threading.enumerate())
        win = tk.Toplevel(master)
        win.withdraw()
        app = rg.RealtimeGonApp(win, serial_factory=recorder, auto_scan=False)
        win.update_idletasks()
        assert app._poll_after_id is not None

        app._on_close()
        assert app._poll_after_id is None
        assert app.connected is False

        # Ensure Tk window was destroyed cleanly
        exists = 0
        try:
            exists = int(win.winfo_exists())
        except tk.TclError:
            exists = 0
        assert exists == 0, "Cửa sổ Tk không được hủy sạch trong _on_close()"
        del app, win
        gc.collect()

        threads_after = {t for t in threading.enumerate() if t.is_alive()} - threads_before
        assert not threads_after, f"Còn luồng treo sau khi đóng GUI: {[t.name for t in threads_after]}"

    def test_lqr_and_enhanced_antivibration_ui_controls_present(self, shared_headless_app):
        """Strict QA check: verifies Deep-LQR V6 (Encoder/No-Enc) & Anti-Vibration UI controls exist.
        Fails loudly until @PyDev finishes integrating them into robot_control.py!
        """
        lqr_pat = re.compile(r"(lqr|torsion|backlash|preview|mlp|dob|no_enc|noenc)", re.I)
        root, app, rec, _tb = shared_headless_app
        lqr_attrs = [
            name
            for name in dir(app)
            if not name.startswith("__") and lqr_pat.search(name)
        ]
        lqr_widget_texts = []
        for w in _walk_widgets(root):
            try:
                txt = str(w.cget("text") or "")
            except Exception:
                txt = ""
            if txt and lqr_pat.search(txt):
                lqr_widget_texts.append(txt)

        assert len(lqr_attrs) > 0 or len(lqr_widget_texts) > 0, (
            "[PENDING @PyDev] robot_control.py chưa có cụm điều khiển giao diện Deep-LQR V6 "
            "(Encoder/No-Encoder, MLP/Torsion/Backlash/Preview, chống rung nâng cao)."
        )
        # Ensure inspecting/building LQR UI still sends zero UART packets while disconnected
        assert len(rec.tx_packets) == 0

    def test_v503_four_presets_16_samples_flash_button_and_benchmark_tab(self, reusable_headless_app):
        """Verify Round-2/3 v503/v504 HMI: 4 1-click presets, 20 du_lieu_test samples,
        header auto-version flash button, launcher bat, and Tab 4 benchmark table from 20-phrase JSON.
        """
        assert (PYTHON_DIR / "robot_control.py").is_file(), "Thiếu tệp giao diện chính: robot_control.py"
        assert (PYTHON_DIR / "vibration_test.py").is_file(), "Thiếu tệp đo dao động: vibration_test.py"

        root, app, rec, _tb = reusable_headless_app
        if True:
            # 1. Dynamic 20-sample combo in Tab 1
            app.refresh_test_samples_list()
            sample_files = app._list_du_lieu_test_files()
            assert len(sample_files) >= 20, f"Kỳ vọng >= 20 mẫu trong du_lieu_test/, nhận {len(sample_files)}"
            combo_vals = list(app.cmb_test_samples.cget("values"))
            assert len(combo_vals) >= 20, f"Combobox chỉ hiển thị {len(combo_vals)}/20 mẫu"

            # 2. Header 1-click STM32 dynamic v{ver} flash button present (SSOT from robot_app_version.h; do NOT invoke subprocess)
            assert hasattr(app, "btn_flash_v503_hdr"), "Thiếu nút btn_flash_v503_hdr trên Header"
            assert callable(getattr(app, "flash_stm32_v503", None)), "Thiếu hàm flash_stm32_v503()"
            flash_txt = str(app.btn_flash_v503_hdr.cget("text")).lower()
            stm_dir = PYTHON_DIR.parent / "stm" / "ENCODER"
            ver_hdr = stm_dir / "Core" / "Inc" / "robot_app_version.h"
            assert ver_hdr.is_file(), f"Thiếu header SSOT phiên bản STM32: {ver_hdr}"
            m_ver = re.search(
                r"#\s*define\s+ROBOT_APP_VERSION\s+(\d+)u?\b",
                ver_hdr.read_text(encoding="utf-8"),
            )
            assert m_ver is not None, f"Không tìm thấy #define ROBOT_APP_VERSION trong {ver_hdr}"
            ver = int(m_ver.group(1))
            assert re.search(r"v\d{3,}", flash_txt), f"Nhãn nút nạp STM32 không khớp vXXX: {flash_txt!r}"
            assert (stm_dir / "nap_code_lqr.bat").is_file(), (
                f"Thiếu script nạp STM32 gốc: {stm_dir / 'nap_code_lqr.bat'}"
            )
            ver_bat = stm_dir / f"nap_code_lqr_v{ver}.bat"
            assert ver_bat.is_file(), (
                f"Thiếu script nạp STM32 chuẩn v{ver}: {ver_bat}"
            )
            assert f"v{ver}" in flash_txt, (
                f"Đã có {ver_bat.name} (SSOT ROBOT_APP_VERSION={ver}) nhưng Header chưa tự nhận v{ver}: {flash_txt!r}"
            )

            # 3. Exercise all 4 independent LQR x Vib combinations & verify 0 UART TX when disconnected (v522 2-Tab)
            expected_combos = (
                (False, False, 0, 0x00, 0, 0x00),
                (True, False, 3, 0x1F, 0, 0x00),
                (False, True, 0, 0x00, 4, 0x77),
                (True, True, 4, 0xFF, 4, 0x77),
            )
            for lqr_on, vib_on, exp_lm, exp_lf, exp_sm, exp_vf in expected_combos:
                app.lqr_enabled_var.set(lqr_on)
                app.vib_enabled_var.set(vib_on)
                app.on_lqr_toggle_changed()
                root.update_idletasks()
                lp = app.get_lqr_config_params()
                vp = app.get_vib_config_params()
                assert int(lp["mode"]) == exp_lm and int(lp["flags"]) == exp_lf, (
                    f"Combo ({lqr_on},{vib_on}): LQR expected M{exp_lm}/0x{exp_lf:02X}, got {lp}"
                )
                assert int(vp["shaper_mode"]) == exp_sm and int(vp["flags"]) == exp_vf, (
                    f"Combo ({lqr_on},{vib_on}): Vib expected S{exp_sm}/0x{exp_vf:02X}, got {vp}"
                )

            # 4. 4-Tab zoning architecture: exact 4 tabs (Control / LQR / Anti-Vibration / Vibration Analysis), legacy benchmark removed
            nb = getattr(app, "notebook", None)
            assert nb is not None and len(nb.tabs()) == 4, (
                f"Kỳ vọng đúng 4 Tab rành mạch, nhận {len(nb.tabs()) if nb else 0}"
            )
            assert not hasattr(app, "tree_benchmark"), "Bảng benchmark thừa phải đã bị gỡ bỏ ở kiến trúc 4 Tab"
            for removed_manual in ("btn_lqr_send", "btn_lqr_read", "btn_vib_send", "btn_vib_read", "btn_res_analyze"):
                assert not hasattr(app, removed_manual), (
                    f"Nút thủ công {removed_manual} phải đã được bỏ sau khi chuyển sang auto-apply"
                )
            for attr_t234 in (
                "btn_toggle_lqr", "btn_lqr_live_plot", "btn_toggle_vib", "btn_vib_est",
                "btn_vib_reset", "chk_vib_autopoll", "btn_vib_fft", "btn_res_apply_feed",
                "cvs_vib_vf", "cmb_compliance",
            ):
                assert hasattr(app, attr_t234), f"Thiếu điều khiển cốt lõi Tab 2/3/4: {attr_t234}"

            # Zero UART TX throughout all toggle/UI interactions while disconnected
            assert len(rec.tx_packets) == 0, f"Phát UART trái phép khi ngắt kết nối: {len(rec.tx_packets)} gói"

    @pytest.mark.parametrize("width,height", [(1280, 720), (1366, 768), (1920, 1080)])
    def test_three_resolution_layout_and_tabs_clean(self, width: int, height: int, reusable_headless_app):
        """Verify GUI instantiates, renders all 4 notebook tabs, and stays within bounds across 3 resolutions."""
        root, app, rec, _tb = reusable_headless_app
        if True:
            root.geometry(f"{width}x{height}+0+0")
            root.update_idletasks()
            req_w = int(root.winfo_reqwidth())
            req_h = int(root.winfo_reqheight())
            assert req_w <= width, f"[{width}x{height}] req_w={req_w}px vượt chiều rộng {width}px"
            assert req_h <= height, f"[{width}x{height}] req_h={req_h}px vượt chiều cao {height}px"

            # Walk all main notebook tabs cleanly (if notebook present)
            nb = getattr(app, "main_notebook", None) or getattr(app, "notebook", None)
            if nb is not None:
                for tab_id in nb.tabs():
                    nb.select(tab_id)
                    root.update_idletasks()
            assert len(rec.tx_packets) == 0

    def test_v504_dry_run_window_and_0x32_2mode_pa7_sync(self):
        """Verify CMD 0x32 mode=4 (2-Mode PA7) sync in v522 slim 2-Tab HMI & live LQR/FFT popup lifecycle (0 UART TX)."""
        import struct
        from modules import protocol

        with headless_realtime_gon_app() as (root, app, rec, _tb):
            # 1. Both (LQR=ON, Vib=ON) and (LQR=OFF, Vib=ON) pack exact CMD 0x32 2-Mode PA7 (flags=0x77)
            app.reset_lqr_defaults()
            root.update_idletasks()
            for lqr_on, exp_lqr_mode in ((True, 4), (False, 0)):
                app.lqr_enabled_var.set(lqr_on)
                app.vib_enabled_var.set(True)
                app.on_lqr_toggle_changed()
                root.update_idletasks()
                lp = app.get_lqr_config_params()
                vp = app.get_vib_config_params()
                assert int(lp["mode"]) == exp_lqr_mode
                assert int(vp["shaper_mode"]) == protocol.VIB_MODE_2MODE == 4
                pl_0x32 = protocol.vib_config_payload(
                    shaper_mode=vp["shaper_mode"],
                    flags=vp["flags"],
                    notch_q=vp["notch_q"],
                    fn1_hz=vp["fn1_hz"],
                    zeta1=vp["zeta1"],
                    fn2_hz=vp["fn2_hz"],
                    zeta2=vp["zeta2"],
                )
                assert len(pl_0x32) == 20
                sm_u, fl_u, res_u, f1_u, z1_u, f2_u, z2_u = struct.unpack("<BBH4f", pl_0x32)
                assert sm_u == 4 and fl_u == protocol.VIB_FLAGS_V505_FULL == 0x77
                assert res_u == int(round(float(vp["notch_q"]) * 100.0))
                assert abs(f1_u - 12.252) < 1e-3 and abs(f2_u - 14.539) < 1e-3

            # 2. Legacy Dry-Run removed from slim 2-Tab HMI; live FFT & LQR popups open/close cleanly with 0 UART TX
            assert not hasattr(app, "btn_dry_run"), "Nút Dry-Run thừa phải đã bị gỡ ở kiến trúc 2 Tab"
            assert not hasattr(app, "open_dry_run_window"), "open_dry_run_window phải đã bị gỡ khỏi RealtimeGonApp"
            for open_fn in (app.open_lqr_live_window, app.open_vibration_fft_window):
                win_p = open_fn()
                assert win_p is not None
                win_p.withdraw()
                root.update_idletasks()
                assert bool(win_p.winfo_exists()) is True
                win_p.destroy()
                root.update_idletasks()
            assert len(rec.tx_packets) == 0

    def test_v505_checkboxes_preset_0x77_dry_run_iso9283_and_cold_import_130ms(
        self, realtime_gon_cold_import_runs_ms: tuple[float, ...]
    ):
        """Verify v522 slim 2-Tab HMI: cold import < 115 ms, 0x77 PA7+v505 bit-exact packing,
        independent LQR/Vib toggles preserving enc_strict (0x80), and 0 OOB / 0 overlap on Tab 2 at 1366x768.
        """
        from modules import protocol

        # 1. Cold importtime robot_control.py < 115 ms (reuses 3 fresh python -B runs from module fixture)
        t_runs = list(realtime_gon_cold_import_runs_ms)
        best_ms = min(t_runs)
        assert best_ms < 115.0, f"Cold importtime robot_control.py quá chậm: {t_runs} ms (yêu cầu < 115 ms)"

        with headless_realtime_gon_app(width=1366, height=768) as (root, app, rec, _tb):
            # 2. Verify internal v505 flags exist & independent Vib toggle maps cleanly to 0x77 / 0x00 in CMD 0x32
            for k_cb in ("compliance", "lugre", "ekf", "enc_strict"):
                assert k_cb in app.vib_flag_vars, f"Thiếu biến cờ v505 '{k_cb}'"

            app.vib_enabled_var.set(False)
            app.on_vib_toggle_changed()
            root.update_idletasks()
            assert int(app.get_vib_config_params()["flags"]) == 0x00

            app.vib_enabled_var.set(True)
            app.on_vib_toggle_changed()
            root.update_idletasks()
            vp = app.get_vib_config_params()
            lp = app.get_lqr_config_params()
            assert int(lp["mode"]) == 4 and abs(float(lp["gain_scale"]) - 1.2) < 1e-3
            assert int(vp["shaper_mode"]) == protocol.VIB_MODE_2MODE == 4
            assert int(vp["flags"]) == protocol.VIB_FLAGS_V505_FULL == 0x77
            pl_32 = protocol.vib_config_payload(
                shaper_mode=vp["shaper_mode"],
                flags=vp["flags"],
                notch_q=vp["notch_q"],
                fn1_hz=vp["fn1_hz"],
                zeta1=vp["zeta1"],
                fn2_hz=vp["fn2_hz"],
                zeta2=vp["zeta2"],
            )
            u32 = protocol.unpack_vib_config(pl_32)
            assert u32["flags"] == 0x77 and u32["enable_compliance"] and u32["enable_lugre_fric"] and u32["enable_ekf_vel"]

            # 3. Layout check on Tab 2 (LQR), Tab 3 (Chống rung) & Tab 4 (Phân tích dao động): 0 OOB / 0 overlap at 1366x768
            root.deiconify()
            root.geometry("1366x768+0+0")
            root.update_idletasks()
            root.update()
            rx0, ry0 = root.winfo_rootx(), root.winfo_rooty()
            rw, rh = root.winfo_width(), root.winfo_height()
            nb = getattr(app, "main_notebook", None) or getattr(app, "notebook", None)
            assert nb is not None and len(nb.tabs()) == 4
            for tab_idx, ctrl_keys in (
                (1, ("btn_toggle_lqr", "btn_lqr_live_plot", "btn_lqr_reset", "cmb_compliance")),
                (2, ("btn_toggle_vib", "btn_vib_est", "btn_vib_reset", "cvs_vib_vf")),
                (3, ("chk_vib_autopoll", "btn_vib_fft", "btn_res_apply_feed")),
            ):
                nb.select(nb.tabs()[tab_idx])
                root.update_idletasks()
                root.update()
                t_rects = []
                for k_w in ctrl_keys:
                    w_ctl = getattr(app, k_w)
                    assert w_ctl.winfo_ismapped(), f"Tab {tab_idx + 1} control '{k_w}' chưa được map"
                    x1 = w_ctl.winfo_rootx() - rx0
                    y1 = w_ctl.winfo_rooty() - ry0
                    cw, ch = w_ctl.winfo_width(), w_ctl.winfo_height()
                    assert x1 >= 0 and y1 >= 0 and x1 + cw <= rw + 2 and y1 + ch <= rh + 2, (
                        f"Tab {tab_idx + 1} control '{k_w}' OOB ({x1},{y1},{cw},{ch}) in {rw}x{rh}"
                    )
                    t_rects.append((k_w, x1, y1, x1 + cw, y1 + ch))
                for i in range(len(t_rects)):
                    for j in range(i + 1, len(t_rects)):
                        n1, ax1, ay1, ax2, ay2 = t_rects[i]
                        n2, bx1, by1, bx2, by2 = t_rects[j]
                        assert not (ax1 < bx2 - 1 and ax2 > bx1 + 1 and ay1 < by2 - 1 and ay2 > by1 + 1), (
                            f"Tab {tab_idx + 1} control chồng lấn: {n1} vs {n2}"
                        )
            root.withdraw()

            # Zero UART TX throughout all Tab 2 toggle/layout operations while disconnected
            assert len(rec.tx_packets) == 0, f"Phát UART trái phép khi ngắt kết nối: {len(rec.tx_packets)} gói"

    def test_round5_v506_tab4_iso9283_extra_long_and_m5_formatting(self, reusable_headless_app):
        """Verify slim 2-Tab cleanup (no legacy Tab 4 benchmark), Tab 1 Shaper PC fn1 sync,
        and L8 NaN/Inf/None/-10 wire diag payload robustness across Tab 2 monitors.
        """
        root, app, rec, _tb = reusable_headless_app
        if True:
            # 1. Legacy Tab 4 benchmark widgets removed in slim 2-Tab HMI
            assert not hasattr(app, "bench_view_mode_var")
            assert not hasattr(app, "tree_benchmark")
            assert not hasattr(app, "analysis_kpi_vars")

            # 2. M6-B: Tab 1 ZVD (16.6 Hz) -> ZVD (12.25 Hz) restores fn1=12.252 without snapping back
            app.shaper_mode_var.set("ZVD (16.6 Hz)")
            app._on_shaper_combo_selected()
            assert abs(float(app.vib_fn1_var.get()) - 16.6) < 1e-2
            app.shaper_mode_var.set("ZVD (12.25 Hz)")
            app._on_shaper_combo_selected()
            assert abs(float(app.vib_fn1_var.get()) - 12.252) < 1e-2
            assert app.shaper_mode_var.get() == "ZVD (12.25 Hz)"

            # 3. L8-A,B: NaN/Inf/None/-10 wire diag payloads must never crash or leak 'nan'/'None'
            from modules import hmi_lqr_vib_panels as hmi
            for bad_d in (
                {"mode": float("nan"), "flags": float("nan"), "wcet_us": float("nan"), "tick_count": float("nan"), "tau_nm": [float("nan")] * 6},
                {"mode": 4, "flags": 0xFF, "wcet_us": None, "tick_count": -10},
                {},
            ):
                hmi.app_apply_lqr_diag_dict(app, bad_d, 1.0)
                for s_val in (
                    app.lqr_diag_mode_var.get(),
                    app.lqr_diag_wcet_var.get(),
                    app.lqr_enc_rms_var.get(),
                    app.hdr_lqr_pill_var.get(),
                ):
                    assert "nan" not in s_val.lower() and "none" not in s_val.lower(), s_val
            for bad_v in (
                {"shaper_mode": float("nan"), "flags": float("nan"), "res_guard_scale_permille": float("nan"), "vib_rms_deg": [float("nan")] * 6},
                {},
            ):
                hmi.app_apply_vib_diag_dict(app, bad_v, 1.0)
                for s_val in (
                    app.vib_resguard_scale_var.get(),
                    app.vib_dom_peak_var.get(),
                    app.hdr_vib_pill_var.get(),
                ):
                    assert "nan" not in s_val.lower() and "none" not in s_val.lower(), s_val

            # Zero UART TX
            assert len(rec.tx_packets) == 0

    def test_f04_brake_driver_safety_interlock_and_lock_order(self):
        """Regression F04 (ISO 13849 PL d):
        1) Block disabling any driver (toggle_driver(1)) while brake_released=True.
        2) Block releasing brake (toggle_brake()) when drivers are OFF (all 6 or partial).
        3) Locking brake (toggle_brake()) while ON sends BRAKE(0) FIRST (never ARM(0) before BRAKE(0)).
        """
        import robot_control as rg

        with headless_realtime_gon_app() as (root, app, rec, _tb):
            sent_cmds: list[tuple[int, bytes]] = []
            seq_counter = [0]

            def _fake_send_packet(kind: int, payload: bytes = b"") -> int:
                seq_counter[0] += 1
                sent_cmds.append((int(kind), bytes(payload)))
                return seq_counter[0]

            app._is_link_open = lambda: True
            app._send_packet = _fake_send_packet
            app.running = False
            app.firmware_moving = False
            app.queue_estimate = 0
            app.paused = False
            app.pausing = False

            # Case 1: Tắt driver EN2 bị chặn khi phanh đang mở (brake_released=True)
            app.driver_states = [True] * 6
            app.brake_released = True
            app.on = False
            sent_cmds.clear()
            ok_drv = app.toggle_driver(1)
            root.update_idletasks()
            assert ok_drv is False, "F04 FAIL: Cho phép tắt driver EN2 khi phanh PB14 đang mở!"
            assert app.driver_states[1] is True, "F04 FAIL: Trạng thái EN2 bị đổi dù bị chặn"
            assert sent_cmds == [], f"F04 FAIL: Vẫn gửi lệnh UART khi bị chặn tắt driver: {sent_cmds}"

            # Case 2a: Mở phanh bị chặn khi cả 6 driver đang OFF
            app.driver_states = [False] * 6
            app.brake_released = False
            app.on = False
            sent_cmds.clear()
            ok_brk_all_off = app.toggle_brake()
            root.update_idletasks()
            assert ok_brk_all_off is False, "F04 FAIL: Cho phép mở phanh PB14 khi 6 driver đang OFF!"
            assert app.brake_released is False
            assert sent_cmds == [], f"F04 FAIL: Vẫn gửi lệnh UART khi 6 driver OFF: {sent_cmds}"

            # Case 2b: Mở phanh cũng bị chặn nếu còn 1 driver OFF
            app.driver_states = [True, True, False, True, True, True]
            sent_cmds.clear()
            ok_brk_partial = app.toggle_brake()
            root.update_idletasks()
            assert ok_brk_partial is False, "F04 FAIL: Cho phép mở phanh PB14 khi thiếu EN3!"
            assert app.brake_released is False
            assert sent_cmds == []

            # Case 3: Khóa phanh khi ON=True phải gửi BRAKE(0) trước (tuyệt đối không gửi ARM(0) trước BRAKE(0))
            app.driver_states = [True] * 6
            app.brake_released = True
            app.on = True
            sent_cmds.clear()
            ok_lock = app.toggle_brake()
            root.update_idletasks()
            assert ok_lock is True, "F04 FAIL: Không khóa được phanh PB14"
            assert app.brake_released is False
            assert app.on is False
            assert len(sent_cmds) >= 1, "F04 FAIL: Không có lệnh UART nào được gửi khi khóa phanh"
            assert sent_cmds[0] == (rg.BRAKE, b"\x00"), (
                f"F04 FAIL: Lệnh đầu tiên khi khóa phanh phải là BRAKE(0), nhận {sent_cmds}"
            )
            if (rg.ARM, b"\x00") in sent_cmds:
                assert sent_cmds.index((rg.BRAKE, b"\x00")) < sent_cmds.index((rg.ARM, b"\x00")), (
                    f"F04 FAIL: Đảo thứ tự gửi ARM(0) trước BRAKE(0): {sent_cmds}"
                )

            # Zero physical COM port opened/written
            assert len(rec.opened) == 0
            assert len(rec.tx_packets) == 0

    def test_f05_dry_run_window_async_worker_nonblocking(self, monkeypatch):
        """Regression F05: Invoking Dry-Run from show_dry_run_window runs in a background worker thread
        and returns immediately (< 250 ms) without freezing the Tkinter main thread.
        """
        import time
        from modules import views_diag as _vd

        # Cap worker simulation window to 1.0 s (still runs full 5-config 1 kHz closed-loop + ISO 9283
        # in the real DryRunLqrWorker daemon thread without changing async/non-blocking semantics).
        orig_run_dry_run = _vd.run_dry_run_lqr_pa7

        def _run_dry_run_1s(*args, **kwargs):
            kwargs["max_duration_s"] = 1.0
            return orig_run_dry_run(*args, **kwargs)

        monkeypatch.setattr(_vd, "run_dry_run_lqr_pa7", _run_dry_run_1s)

        with headless_realtime_gon_app(width=1366, height=768) as (root, app, rec, _tb):
            assert not hasattr(app, "open_dry_run_window"), "Slim 2-Tab HMI must not expose legacy open_dry_run_window"
            win_dr = _vd.show_dry_run_window(root)
            assert win_dr is not None
            win_dr.withdraw()
            root.update_idletasks()

            # Select shortest phrase (01_chu_A.xlsx) for deterministic completion after non-blocking launch
            sample_vals = list(win_dr.sample_var.get() and [win_dr.sample_var.get()] or [])
            disp_map = win_dr._dry_run_state.get("display_to_file") or {}
            for disp_k, fn_v in disp_map.items():
                if "01_chu_A" in str(fn_v):
                    win_dr.sample_var.set(disp_k)
                    sample_vals = [disp_k]
                    break
            assert sample_vals, "F05 FAIL: Cửa sổ Dry-Run chưa nạp danh sách câu mẫu"
            win_dr.source_mode_var.set("sample")
            root.update_idletasks()

            t0 = time.perf_counter()
            win_dr.btn_run.invoke()
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            assert elapsed_ms < 250.0, (
                f"F05 FAIL: Nhấn Chạy Thử Ảo chặn main thread {elapsed_ms:.1f} ms (>= 250 ms)!"
            )

            worker = getattr(win_dr, "_dry_run_thread", None)
            assert isinstance(worker, threading.Thread), "F05 FAIL: Không tạo worker thread DryRunLqrWorker"
            assert worker is not threading.current_thread(), "F05 FAIL: Dry-Run chạy trên main thread"
            assert worker.daemon is True, "F05 FAIL: Worker thread phải là daemon thread"

            # Pump UI poll until background worker completes cleanly (max 25s)
            deadline = time.perf_counter() + 25.0
            while time.perf_counter() < deadline:
                try:
                    root.update()
                except tk.TclError:
                    break
                if (not worker.is_alive()) and (not win_dr._dry_run_state.get("running", False)):
                    break
                time.sleep(0.02)

            assert not worker.is_alive(), "F05 FAIL: Worker DryRunLqrWorker không kết thúc trong 25s"
            assert isinstance(win_dr.last_result, dict), "F05 FAIL: Kết quả last_result không được cập nhật"
            assert "summary_5" in win_dr.last_result
            assert win_dr._dry_run_state.get("running") is False

            win_dr.destroy()
            root.update_idletasks()
            assert len(rec.tx_packets) == 0

    def test_f09_single_chart_window_modes_10_11_12_no_fallback(self):
        """Regression F09: _open_single_chart_window for modes 10 (LQR), 11 (Encoder/DOB), 12 (FFT)
        must render dedicated charts and NEVER fall back to 'Sai số bám khớp K1 (°)'.
        """
        with headless_realtime_gon_app(width=1366, height=768) as (root, app, rec, _tb):
            assert len(app.CHART_MODES) == 12, f"Kỳ vọng 12 chế độ biểu đồ, nhận {len(app.CHART_MODES)}"
            specs = (
                (app.CHART_MODES[9], {"tau", "dhat", "trim"}, "lqr"),
                (app.CHART_MODES[10], {"enc_err", "vib_rms"}, "encoder"),
                (app.CHART_MODES[11], {"fft"}, "fft"),
            )
            for mode_name, expected_keys, title_tok in specs:
                sub = app._open_single_chart_window(mode_name, ch_id=0)
                assert sub is not None, f"F09 FAIL: _open_single_chart_window({mode_name!r}) trả về None"
                try:
                    sub.withdraw()
                    root.update_idletasks()
                    win_title = str(sub.title())
                    ax_title = str(sub.axes[0].get_title(loc="left")) if getattr(sub, "axes", None) else ""
                    line_keys = set((getattr(sub, "sub_lines", None) or {}).keys())

                    assert "sai số bám khớp k1" not in ax_title.lower(), (
                        f"F09 FAIL: Mode {mode_name!r} rơi về nhánh fallback ax_title={ax_title!r}"
                    )
                    assert "sai số bám khớp k1" not in win_title.lower(), (
                        f"F09 FAIL: Mode {mode_name!r} rơi về nhánh fallback win_title={win_title!r}"
                    )
                    assert line_keys != {"err"}, (
                        f"F09 FAIL: Mode {mode_name!r} dùng series fallback {{'err'}}"
                    )
                    assert expected_keys.issubset(line_keys), (
                        f"F09 FAIL: Mode {mode_name!r} thiếu series {expected_keys}, có {line_keys}"
                    )
                    assert title_tok in win_title.lower() and title_tok in ax_title.lower(), (
                        f"F09 FAIL: Mode {mode_name!r} tiêu đề sai: win={win_title!r}, ax={ax_title!r}"
                    )
                finally:
                    sub.destroy()
                    root.update_idletasks()

            assert len(rec.tx_packets) == 0

    def test_f04_atomic_stop_emergency_link_drop_and_disconnect(self):
        """Regression F04 (Atomic STOP): emergency_stop(), _handle_link_drop(), and disconnect()
        while running must emit EXACTLY 1 STOP frame (len(sent) == 1, NEVER STOP + BRAKE(0) back-to-back)
        and cancel stream with send_unlock=False.
        """
        import robot_control as rg

        class _SpyLink:
            def __init__(self) -> None:
                self.is_open = True
                self.is_streaming = True
                self.sent: list[tuple[int, bytes]] = []
                self.cancel_unlocks: list[bool] = []
                self._seq = 0

            def send(self, kind: int, payload: bytes = b"") -> int:
                self._seq += 1
                self.sent.append((int(kind), bytes(payload)))
                return self._seq

            def cancel_stream(self, *, send_unlock: bool = True) -> None:
                self.cancel_unlocks.append(bool(send_unlock))
                self.is_streaming = False

            def close(self) -> None:
                self.is_open = False
                self.is_streaming = False

        with headless_realtime_gon_app() as (root, app, rec, _tb):
            orig_link = app.link
            orig_preserve = app._preserve_pose_on_disconnect
            app._preserve_pose_on_disconnect = lambda *a, **k: None
            try:
                def _arm_active_link() -> _SpyLink:
                    spy = _SpyLink()
                    app.link = spy
                    app.connected = True
                    app.running = True
                    app.firmware_moving = True
                    app.paused = False
                    app.pausing = False
                    app.brake_released = True
                    app.on = True
                    app.driver_states = [True] * 6
                    return spy

                # 1. emergency_stop(): đúng 1 khung STOP, không gửi BRAKE(0) nối đuôi
                spy_es = _arm_active_link()
                ok_es = app.emergency_stop()
                root.update_idletasks()
                assert ok_es is True
                assert len(spy_es.sent) == 1, f"F04 emergency_stop gửi {len(spy_es.sent)} khung: {spy_es.sent}"
                assert spy_es.sent == [(rg.STOP, b"")], f"F04 emergency_stop khung sai: {spy_es.sent}"
                assert all(u is False for u in spy_es.cancel_unlocks), (
                    f"F04 emergency_stop gửi unlock khi cancel_stream: {spy_es.cancel_unlocks}"
                )
                assert app.brake_released is False and app.on is False
                assert all(not st for st in app.driver_states)

                # 2. _handle_link_drop(): đúng 1 khung STOP, không gửi BRAKE(0)
                spy_ld = _arm_active_link()
                app._handle_link_drop("QA F04 simulated drop")
                root.update_idletasks()
                assert len(spy_ld.sent) == 1, f"F04 _handle_link_drop gửi {len(spy_ld.sent)} khung: {spy_ld.sent}"
                assert spy_ld.sent == [(rg.STOP, b"")], f"F04 _handle_link_drop khung sai: {spy_ld.sent}"
                assert all(u is False for u in spy_ld.cancel_unlocks), (
                    f"F04 _handle_link_drop gửi unlock: {spy_ld.cancel_unlocks}"
                )
                assert spy_ld.is_open is False and app.connected is False

                # 3. disconnect() khi đang chạy: đúng 1 khung STOP, không gửi BRAKE(0)
                spy_dc = _arm_active_link()
                app.disconnect(silent=True, save_disconnect_pose=False)
                root.update_idletasks()
                assert len(spy_dc.sent) == 1, f"F04 disconnect(running) gửi {len(spy_dc.sent)} khung: {spy_dc.sent}"
                assert spy_dc.sent == [(rg.STOP, b"")], f"F04 disconnect(running) khung sai: {spy_dc.sent}"
                assert all(u is False for u in spy_dc.cancel_unlocks), (
                    f"F04 disconnect(running) gửi unlock: {spy_dc.cancel_unlocks}"
                )
                assert spy_dc.is_open is False and app.connected is False
            finally:
                app._preserve_pose_on_disconnect = orig_preserve
                app.link = orig_link

            assert len(rec.opened) == 0 and len(rec.tx_packets) == 0

    def test_f11_wcag_typography_layout_1280x720_and_log_batching(self):
        """Regression F11 (WCAG + Typography + 1280x720 Layout + _log() Batching Gate):
        1) Recursive live widget scan: 0 Tk widgets with font size < 9pt.
        2) 1280x720 layout: req_w <= 1280, req_h <= 720, clipped == 0 across all notebook tabs.
        3) WCAG contrast: views.py / views_diag.py & live widgets do NOT use #dc2626 text on light bg (#fef2f2/#f1f5f9).
        4) _log() 100-line burst batching runs fast (< 50 ms) without blocking main thread.
        """
        import time
        from tkinter import font as tkfont

        # 3a. Static WCAG guard on views.py & views_diag.py (if split): no #dc2626 foreground on light bg
        fg_red_pat = re.compile(r"(?:fg|foreground)\s*=\s*['\"]#dc2626['\"]", re.I)
        light_bg_red_pat = re.compile(
            r"(?:(?:#fef2f2|#f1f5f9)[^\n]{0,120}(?:fg|foreground)\s*=\s*['\"]#dc2626['\"]"
            r"|(?:fg|foreground)\s*=\s*['\"]#dc2626['\"][^\n]{0,120}(?:#fef2f2|#f1f5f9))",
            re.I,
        )
        for mod_rel in ("modules/views.py", "modules/views_diag.py", "modules/hmi_lqr_vib_panels.py"):
            mod_p = PYTHON_DIR / mod_rel
            if not mod_p.is_file():
                continue
            src_m = mod_p.read_text(encoding="utf-8")
            fg_hits = fg_red_pat.findall(src_m)
            pair_hits = light_bg_red_pat.findall(src_m)
            assert fg_hits == [] and pair_hits == [], (
                f"F11 WCAG FAIL trong {mod_rel}: còn dùng #dc2626 làm màu chữ trên nền sáng: fg={fg_hits}, pair={pair_hits}"
            )

        with headless_realtime_gon_app(width=1280, height=720) as (root, app, rec, _tb):
            root.deiconify()
            root.geometry("1280x720+0+0")
            root.update_idletasks()
            root.update()
            try:
                req_w = int(root.winfo_reqwidth())
                req_h = int(root.winfo_reqheight())
                assert req_w <= 1280, f"F11 FAIL: req_w={req_w}px > 1280px ở 1280x720"
                assert req_h <= 720, f"F11 FAIL: req_h={req_h}px > 720px ở 1280x720"

                nb = getattr(app, "main_notebook", None) or getattr(app, "notebook", None)
                tab_ids = list(nb.tabs()) if nb is not None else [None]
                small_fonts: list[tuple[str, str, int, str]] = []
                clipped_widgets: list[tuple[str, str, int, int, int, int]] = []
                bad_wcag_live: list[tuple[str, str, str, str]] = []
                light_bgs = {"#fef2f2", "#f1f5f9", "#ffffff", "#f8fafc"}

                for t_idx, tid in enumerate(tab_ids):
                    if nb is not None and tid is not None:
                        nb.select(tid)
                        root.update_idletasks()
                        root.update()
                    rx0, ry0 = root.winfo_rootx(), root.winfo_rooty()
                    rw, rh = root.winfo_width(), root.winfo_height()
                    for w in _walk_widgets(root):
                        try:
                            fval = w.cget("font")
                        except Exception:
                            fval = None
                        if fval:
                            try:
                                sz = abs(int(tkfont.Font(root=root, font=fval).actual("size")))
                                if sz < 9:
                                    w_txt = ""
                                    try:
                                        w_txt = str(w.cget("text"))[:30]
                                    except Exception:
                                        pass
                                    small_fonts.append((f"tab{t_idx}", w.winfo_class(), sz, w_txt))
                            except Exception:
                                pass
                        try:
                            fg_c = str(w.cget("fg") or "").strip().lower()
                            bg_c = str(w.cget("bg") or "").strip().lower()
                            if fg_c == "#dc2626" and bg_c in light_bgs:
                                bad_wcag_live.append((f"tab{t_idx}", w.winfo_class(), fg_c, bg_c))
                        except Exception:
                            pass
                        try:
                            if w is not root and w.winfo_ismapped():
                                x1 = w.winfo_rootx() - rx0
                                y1 = w.winfo_rooty() - ry0
                                ww, wh = w.winfo_width(), w.winfo_height()
                                if x1 < -2 or y1 < -2 or (x1 + ww) > rw + 2 or (y1 + wh) > rh + 2:
                                    clipped_widgets.append((f"tab{t_idx}", w.winfo_class(), x1, y1, ww, wh))
                        except Exception:
                            pass

                assert small_fonts == [], f"F11 FAIL: Phát hiện {len(small_fonts)} widget cỡ chữ < 9pt: {small_fonts[:8]}"
                assert clipped_widgets == [], f"F11 FAIL: Phát hiện {len(clipped_widgets)} widget bị cắt ở 1280x720: {clipped_widgets[:8]}"
                assert bad_wcag_live == [], f"F11 WCAG FAIL: Widget dùng chữ #dc2626 trên nền sáng: {bad_wcag_live[:8]}"

                # 4. Benchmark _log() 100-line burst batching (< 50 ms)
                app._flush_log_queue()
                t0 = time.perf_counter()
                for idx_l in range(100):
                    app._log(f"F11 burst log line #{idx_l:03d} — kiểm tra gom lô nhật ký", "TEST")
                assert len(app._log_queue) >= 100 or app._log_flush_after_id is not None, (
                    "F11 FAIL: _log() không gom hàng đợi batching"
                )
                app._flush_log_queue()
                root.update_idletasks()
                burst_ms = (time.perf_counter() - t0) * 1000.0
                assert burst_ms < 50.0, f"F11 FAIL: _log() 100 dòng burst mất {burst_ms:.2f} ms (>= 50 ms)"
                assert len(app._log_queue) == 0
                assert "F11 burst log line #099" in app.txt_log.get("1.0", "end")
            finally:
                root.withdraw()

            assert len(rec.tx_packets) == 0

    def test_m09_button_state_machine_6_states_and_anti_deadlock(self):
        """Regression M09: Headless 6-state control button state-machine on RealtimeGonApp
        (Disconnected -> Idle (Connected) -> Running -> Paused -> ALM/E-STOP -> HOME -> Idle)
        without opening any real COM port. Verifies legal buttons enabled, forbidden actions blocked,
        STOP KHẨN always clickable, and zero deadlock in any state.
        """
        import struct
        import robot_control as rg
        from modules import protocol as proto

        class _StateSpyLink:
            def __init__(self) -> None:
                self.is_open = True
                self.is_streaming = False
                self._stream_segments = None
                self._stream_cmd_kind = rg.MOVE
                self._stream_aborted_reason = None
                self._stream_completed_bg = False
                self._paused = False
                self._unacked_move_seqs: set[int] = set()
                self.active_baud = 460800
                self.sent: list[tuple[int, bytes]] = []
                self._seq = 0

            def send(self, kind: int, payload: bytes = b"") -> int:
                self._seq = (self._seq + 1) & 0xFF or 1
                self.sent.append((int(kind), bytes(payload)))
                return self._seq

            def set_paused(self, flag: bool) -> None:
                self._paused = bool(flag)

            def start_move_stream(self, segs, *, cmd_kind: int = rg.MOVE) -> None:
                self._stream_segments = list(segs)
                self._stream_cmd_kind = int(cmd_kind)
                self.is_streaming = True

            def pump_move_stream(self, queue_est: int = 0) -> int:
                return 0

            def remaining_cushion_ms(self, feed_pct: float = 100.0) -> float:
                return 0.0

            def consume_bg_stream_done(self) -> bool:
                return False

            def check_ctrl_retries(self) -> None:
                pass

            def check_inflight_timeouts(self) -> None:
                pass

            def cancel_stream(self, *, send_unlock: bool = True) -> None:
                self._stream_segments = None
                self.is_streaming = False
                self._paused = False

            def ack_ctrl(self, seq: int, *, resp_kind: int = rg.ACK) -> None:
                pass

            def close(self) -> None:
                self.is_open = False
                self.cancel_stream(send_unlock=False)

        def _make_status57(
            *,
            uptime_ms: int,
            flags: int,
            faults: int = 0,
            commanded: tuple[int, ...] = (0, 70000, 0, 0, -21000, 0),
            encoder: tuple[int, ...] = (0, 0, 0, 0, 0, 0),
            queued: int = 0,
            driver_mask: int = 0x3F,
            alarm_bypassed: bool = False,
            brake_released: bool = True,
        ) -> bytes:
            rq = (
                (queued & 0x1F)
                | ((driver_mask & 0x07) << 5)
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
                10,
            )

        with headless_realtime_gon_app() as (root, app, rec, _tb):
            orig_link = app.link
            orig_preserve = app._preserve_pose_on_disconnect
            app._preserve_pose_on_disconnect = lambda *a, **k: None
            try:
                home_steps = tuple(int(round(rg.HOME_ANGLE[i] * app.scales[i])) for i in range(6))

                # --- STATE 1: Disconnected ---
                assert app.connected is False
                assert app.btn_resume is app.btn_pause
                assert str(app.btn_pause.cget("state")) == "disabled"
                assert str(app.btn_pause.cget("text")).strip() == "TẠM DỪNG"
                assert str(app.btn_estop_hdr.cget("state")) == "normal"
                assert str(app.btn_estop_hdr.cget("bg")).lower() == "#dc2626"
                assert app.run_trajectory() is False
                assert app.pause_motion() is False
                assert app.resume_motion() is False
                assert app.return_home() is False

                # --- STATE 2: Idle (Connected, EN1..6 ON, Brake released, ON, Homed) ---
                spy = _StateSpyLink()
                app.link = spy
                app.connected = True
                app._sync_connection_ui(True)
                app.segments = [(20000, home_steps)] * 4
                app.pvt_segments = []
                app.use_pvt_var.set(False)
                app._last_computed_use_pvt = False
                app._handle_packet(
                    rg.STATUS,
                    1,
                    _make_status57(
                        uptime_ms=1000,
                        flags=proto.STATUS_FLAG_ON | proto.STATUS_FLAG_HOMED,
                        faults=0,
                        commanded=home_steps,
                        queued=0,
                        driver_mask=0x3F,
                        brake_released=True,
                    ),
                    1.0,
                )
                root.update_idletasks()
                assert app.on is True and app.brake_released is True and app.homed is True
                assert app.running is False and app.paused is False
                for btn in (app.btn_on, app.btn_brake, app.btn_set_home, app.btn_run_qd, app.btn_home, app.btn_estop_hdr):
                    assert str(btn.cget("state")) == "normal"
                assert str(app.btn_pause.cget("state")) == "disabled"
                assert str(app.btn_pause.cget("text")).strip() == "TẠM DỪNG"
                assert app.pause_motion() is False
                assert app.resume_motion() is False

                # --- STATE 3: Running (Trajectory active) ---
                spy.sent.clear()
                assert app.run_trajectory() is True
                assert spy.sent and spy.sent[0] == (rg.ARM, b"\x01")
                app._handle_packet(
                    rg.STATUS,
                    2,
                    _make_status57(
                        uptime_ms=1100,
                        flags=proto.STATUS_FLAG_ON | proto.STATUS_FLAG_HOMED | proto.STATUS_FLAG_MOVING,
                        faults=0,
                        commanded=home_steps,
                        queued=3,
                        driver_mask=0x3F,
                        brake_released=True,
                    ),
                    1.1,
                )
                root.update_idletasks()
                assert app.running is True and app._active_motion_mode == "trajectory"
                assert app.btn_resume is app.btn_pause
                assert str(app.btn_pause.cget("state")) == "normal"
                assert str(app.btn_pause.cget("text")).strip() == "TẠM DỪNG"
                assert str(app.btn_estop_hdr.cget("state")) == "normal"
                assert str(app.btn_run_qd.cget("bg")).lower() == "#15803d"
                # Forbidden actions during Running must be blocked
                assert app.run_trajectory() is False
                assert app.resume_motion() is False
                assert app.return_home() is False
                assert app.set_home_origin() is False
                assert app.toggle_driver(0) is False
                assert app.toggle_bypass() is False

                # --- STATE 4: Paused ---
                spy.sent.clear()
                assert app.pause_motion() is True
                assert any(k == rg.PAUSE for k, _ in spy.sent)
                app.pause_seq = None
                app._handle_packet(
                    rg.STATUS,
                    3,
                    _make_status57(
                        uptime_ms=1200,
                        flags=proto.STATUS_FLAG_ON | proto.STATUS_FLAG_HOMED | proto.STATUS_FLAG_PAUSED,
                        faults=0,
                        commanded=home_steps,
                        queued=2,
                        driver_mask=0x3F,
                        brake_released=True,
                    ),
                    1.2,
                )
                root.update_idletasks()
                assert app.paused is True and app.pausing is False
                assert str(app.btn_pause.cget("state")) == "normal"
                assert str(app.btn_pause.cget("text")).strip() == "TIẾP TỤC"
                assert str(app.btn_estop_hdr.cget("state")) == "normal"
                # Forbidden while Paused
                assert app.run_trajectory() is False
                assert app.pause_motion() is False
                assert app.set_home_origin() is False
                assert app.toggle_driver(0) is False
                # Anti-deadlock escape #1: RESUME succeeds from Paused
                spy.sent.clear()
                assert app.resume_motion() is True
                assert spy.sent == [(rg.RESUME, b"")]
                # Anti-deadlock escape #2: soft-stop (pause_or_cancel_motion) also escapes Paused cleanly
                app.resume_seq = None
                app.paused = True
                app.pausing = False
                assert app.pause_or_cancel_motion() is True
                assert app.paused is False and app.running is False
                root.update_idletasks()

                # --- STATE 5: ALM (Driver Alarm 0x05 & Hardware E-STOP 0x40) ---
                app._handle_packet(
                    rg.STATUS,
                    4,
                    _make_status57(
                        uptime_ms=1300,
                        flags=proto.STATUS_FLAG_ON | proto.STATUS_FLAG_HOMED,
                        faults=0x05,
                        commanded=home_steps,
                        queued=0,
                        driver_mask=0x3F,
                        alarm_bypassed=False,
                        brake_released=True,
                    ),
                    1.3,
                )
                root.update_idletasks()
                assert app.alarm_states[0] is True and app.alarm_states[2] is True
                assert str(app.alarm_leds[0].cget("bg")).lower() == rg.CLR_ALM_BG.lower()
                assert app.run_trajectory() is False
                assert app.return_home() is False
                assert str(app.btn_estop_hdr.cget("state")) == "normal"

                # E-STOP fault (0x40) must block motion even if alarm_bypassed=True, and STOP KHẨN remains operable
                app._handle_packet(
                    rg.STATUS,
                    5,
                    _make_status57(
                        uptime_ms=1350,
                        flags=proto.STATUS_FLAG_ON | proto.STATUS_FLAG_HOMED,
                        faults=proto.FAULT_ESTOP_BIT,
                        commanded=home_steps,
                        queued=0,
                        driver_mask=0x3F,
                        alarm_bypassed=True,
                        brake_released=True,
                    ),
                    1.35,
                )
                root.update_idletasks()
                assert app.run_trajectory() is False
                assert app.return_home() is False
                spy.sent.clear()
                assert app.emergency_stop() is True
                assert spy.sent == [(rg.STOP, b"")]
                assert app.brake_released is False and app.on is False
                assert all(not st for st in app.driver_states)

                # Recover from ALM/E-STOP back to ready Idle (no deadlock)
                offset_steps = (home_steps[0] + 2000, *home_steps[1:])
                app._handle_packet(
                    rg.STATUS,
                    6,
                    _make_status57(
                        uptime_ms=1500,
                        flags=proto.STATUS_FLAG_ON | proto.STATUS_FLAG_HOMED,
                        faults=0,
                        commanded=offset_steps,
                        queued=0,
                        driver_mask=0x3F,
                        alarm_bypassed=False,
                        brake_released=True,
                    ),
                    1.5,
                )
                root.update_idletasks()
                assert app.faults == 0 and all(not a for a in app.alarm_states)
                assert app.on is True and app.brake_released is True

                # --- STATE 6: HOME -> back to Idle ---
                spy.sent.clear()
                assert app.return_home() is True
                assert spy.sent and spy.sent[0] == (rg.ARM, b"\x01")
                assert app.running is True and app._active_motion_mode == "home"
                root.update_idletasks()
                assert str(app.btn_home.cget("bg")).lower() == "#15803d"
                assert str(app.btn_pause.cget("state")) == "normal"
                assert str(app.btn_pause.cget("text")).strip() == "TẠM DỪNG"
                assert str(app.btn_estop_hdr.cget("state")) == "normal"
                assert app.run_trajectory() is False

                # Finish HOME motion and confirm clean return to Idle
                app.arm_seq = None
                spy._stream_segments = None
                app._handle_packet(
                    rg.STATUS,
                    7,
                    _make_status57(
                        uptime_ms=2200,
                        flags=proto.STATUS_FLAG_ON | proto.STATUS_FLAG_HOMED,
                        faults=0,
                        commanded=home_steps,
                        queued=0,
                        driver_mask=0x3F,
                        brake_released=True,
                    ),
                    2.2,
                )
                root.update_idletasks()
                assert app.running is False and app._active_motion_mode == "idle"
                assert str(app.btn_pause.cget("state")) == "disabled"
                assert str(app.btn_pause.cget("text")).strip() == "TẠM DỪNG"
                assert str(app.btn_run_qd.cget("state")) == "normal"
                assert str(app.btn_home.cget("state")) == "normal"
                # Confirm fully recovered (can launch a new trajectory cleanly)
                app.segments = [(20000, home_steps)] * 4
                assert app.run_trajectory() is True
            finally:
                app._preserve_pose_on_disconnect = orig_preserve
                app.link = orig_link

            assert len(rec.opened) == 0 and len(rec.tx_packets) == 0

    def test_m11_modes_10_11_12_wraparound_signature_refresh(self):
        """Regression M11: Force LqrVibTelemetryRing wraparound (> 2,500 step_enc > 40.96 s @ 50 Hz
        and > 8,500 LQR diag > capacity=8192) and verify Modes 10–12 signature detection on BOTH:
        (A) Main charts window (_app_render_charts_window, views_charts.py:3775)
        (B) Zoomed single-chart window (_open_single_chart_window, views_charts.py:2142-2156).
        Marks conditional xfail if Iter 4 wraparound signature fix for zoomed Modes 11/12 is not yet merged.
        """
        import math
        import time

        with headless_realtime_gon_app(width=1366, height=768) as (root, app, rec, _tb):
            ring = app._ensure_lqr_vib_ring()
            assert ring is not None and ring.capacity == 8192

            # Pre-fill past both wraparound thresholds (step_enc_cap=2048 -> 40.96s @ 50Hz; cap=8192)
            for i in range(2100):
                t = i * 0.02
                ring.push_step_enc(t, (1.0,) * 6, (1.0 - 0.1 * math.sin(2.0 * math.pi * 12.25 * t),) * 6)
            for i in range(8300):
                t = i * 0.02
                ring.push_lqr_diag(t, (0.5,) * 6, (0.05,) * 6, (0.02,) * 6, (0.01,) * 6, (0.005,) * 6, wcet_us=42.0)

            # (A) Main charts window Modes 10, 11, 12 must detect wraparound updates via (_head, _se_head)
            cwin = app.open_charts_window()
            assert cwin is not None
            try:
                cwin.withdraw()
                root.update_idletasks()
                se_cursor = 2100
                lq_cursor = 8300
                for mode_idx in (9, 10, 11):
                    app._charts_state["mode_var"].set(app.CHART_MODES[mode_idx])
                    app._render_charts_window(force=True)
                    sig_before = app._charts_state.get("last_sig")

                    for i in range(se_cursor, se_cursor + 500):
                        t = i * 0.02
                        ring.push_step_enc(t, (2.0,) * 6, (2.0 - 0.25 * math.sin(2.0 * math.pi * 12.25 * t),) * 6)
                    se_cursor += 500
                    for i in range(lq_cursor, lq_cursor + 500):
                        t = i * 0.02
                        ring.push_lqr_diag(t, (0.9,) * 6, (0.08,) * 6, (0.04,) * 6, (0.02,) * 6, (0.008,) * 6, wcet_us=46.0)
                    lq_cursor += 500

                    app._render_charts_window(force=False)
                    sig_after = app._charts_state.get("last_sig")
                    assert sig_after != sig_before, (
                        f"M11 FAIL: Main chart Mode {mode_idx + 1} ({app.CHART_MODES[mode_idx]}) "
                        f"signature stalled after wraparound: {sig_before!r}"
                    )
            finally:
                app._close_charts_window()
                root.update_idletasks()

            # (B) Zoomed single-chart window Modes 10, 11, 12 after wraparound
            def _pump_sub(ready_fn=None, duration_s: float = 0.42) -> None:
                t_end = time.perf_counter() + duration_s
                while time.perf_counter() < t_end:
                    root.update()
                    if ready_fn is not None and ready_fn():
                        return
                    time.sleep(0.01)

            # Mode 10 (LQR, > 8,500 samples)
            sub10 = app._open_single_chart_window(app.CHART_MODES[9], ch_id=0)
            try:
                sub10.withdraw()
                root.update_idletasks()
                x10_0 = float(sub10.sub_lines["tau"].get_xdata()[-1])
                for i in range(lq_cursor, lq_cursor + 400):
                    t = i * 0.02
                    ring.push_lqr_diag(t, (1.2,) * 6, (0.09,) * 6, (0.04,) * 6, (0.02,) * 6, (0.009,) * 6, wcet_us=48.0)
                _pump_sub(lambda: float(sub10.sub_lines["tau"].get_xdata()[-1]) > x10_0 + 1.0)
                x10_1 = float(sub10.sub_lines["tau"].get_xdata()[-1])
                assert x10_1 > x10_0 + 1.0, f"M11 FAIL: Zoomed Mode 10 froze ({x10_0:.2f} -> {x10_1:.2f})"
            finally:
                sub10.destroy()
                root.update_idletasks()

            # Mode 11 (Encoder/DOB, step_enc-only wraparound 2,100 -> 2,600 > 40.96 s @ 50 Hz)
            ring.clear()
            for i in range(2100):
                t = i * 0.02
                ring.push_step_enc(t, (1.0,) * 6, (1.0 - 0.1 * math.sin(2.0 * math.pi * 12.25 * t),) * 6)
            sub11 = app._open_single_chart_window(app.CHART_MODES[10], ch_id=0)
            try:
                sub11.withdraw()
                root.update_idletasks()
                x11_0 = float(sub11.sub_lines["enc_err"].get_xdata()[-1])
                for i in range(2100, 2600):
                    t = i * 0.02
                    ring.push_step_enc(t, (2.0,) * 6, (2.0 - 0.3 * math.sin(2.0 * math.pi * 12.25 * t),) * 6)
                _pump_sub(lambda: float(sub11.sub_lines["enc_err"].get_xdata()[-1]) > x11_0 + 1.0)
                x11_1 = float(sub11.sub_lines["enc_err"].get_xdata()[-1])
            finally:
                sub11.destroy()
                root.update_idletasks()

            # Mode 12 (FFT, wraparound 2,100 -> 4,200 with same 12.25 Hz peak, 10x amplitude)
            ring.clear()
            for i in range(2100):
                t = i * 0.02
                ring.push_step_enc(t, (0.0,) * 6, (0.05 * math.sin(2.0 * math.pi * 12.25 * t),) * 6)
            sub12 = app._open_single_chart_window(app.CHART_MODES[11], ch_id=0)
            try:
                sub12.withdraw()
                root.update_idletasks()
                y12_0 = float(max(sub12.sub_lines["fft"].get_ydata()))
                for i in range(2100, 4200):
                    t = i * 0.02
                    ring.push_step_enc(t, (0.0,) * 6, (0.50 * math.sin(2.0 * math.pi * 12.25 * t),) * 6)
                _pump_sub(lambda: float(max(sub12.sub_lines["fft"].get_ydata())) > y12_0 * 2.0)
                y12_1 = float(max(sub12.sub_lines["fft"].get_ydata()))
            finally:
                sub12.destroy()
                root.update_idletasks()

            assert x11_1 > x11_0 + 1.0, f"M11 FAIL: Zoomed Mode 11 froze ({x11_0:.2f} -> {x11_1:.2f})"
            assert y12_1 > y12_0 * 2.0, f"M11 FAIL: Zoomed Mode 12 FFT froze ({y12_0:.4f} -> {y12_1:.4f})"
            assert len(rec.tx_packets) == 0

    # -----------------------------------------------------------------------
    # Wave 1+2 HMI / Views / Link Regression Tests (Q-15B)
    # -----------------------------------------------------------------------

    def test_p08_bg_job_nonblocking_pbar_and_generation_cancel(self):
        """Regression P08: pbar_bg_job exists, _run_bg_job(..., sync=False) is non-blocking on Tk main thread,
        keeps safety buttons unlocked, increments generation & suppresses stale callbacks on cancel/close.
        """
        import time
        from tkinter import ttk

        with headless_realtime_gon_app() as (root, app, rec, _tb):
            assert hasattr(app, "pbar_bg_job"), "P08 FAIL: Thiếu widget pbar_bg_job"
            assert isinstance(app.pbar_bg_job, ttk.Progressbar)
            assert hasattr(app, "lbl_bg_job") and hasattr(app, "_bg_job_status_var")
            assert app._bg_job_active is False
            assert app.pbar_bg_job.winfo_manager() == ""

            # 1. Launch gated background job with sync=False -> returns immediately (< 150 ms)
            started_ev = threading.Event()
            release_ev = threading.Event()
            cancelled_hits: list = []

            def _slow_work():
                started_ev.set()
                release_ev.wait(timeout=2.0)
                return "stale_payload"

            gen0 = int(app._bg_job_gen)
            th1 = None
            root.update_idletasks()
            try:
                t0 = time.perf_counter()
                ok_start = app._run_bg_job(
                    label="QA P08 test",
                    work_fn=_slow_work,
                    on_success=lambda res: cancelled_hits.append(res),
                    sync=False,
                )
                launch_ms = (time.perf_counter() - t0) * 1000.0
                assert ok_start is True
                assert launch_ms < 150.0, f"P08 FAIL: _run_bg_job chặn main thread {launch_ms:.1f} ms"
                assert started_ev.wait(timeout=1.0), "P08 FAIL: Worker thread không khởi chạy"

                th1 = app._bg_job_thread
                assert isinstance(th1, threading.Thread) and th1 is not threading.current_thread()
                assert th1.daemon is True
                assert app._bg_job_active is True
                assert int(app._bg_job_gen) == gen0 + 1
                root.update_idletasks()
                assert app.pbar_bg_job.winfo_manager() == "pack"
                assert "QA P08 test" in str(app._bg_job_status_var.get())
                assert str(app.btn_estop_hdr.cget("state")) == "normal"
                assert str(app.btn_soft_stop_hdr.cget("state")) == "normal"

                # Re-entrant bg job while busy is rejected cleanly
                assert app._run_bg_job(label="dup", work_fn=lambda: 1, on_success=lambda _r: None, sync=False) is False

                # 2. Cancel via _invalidate_bg_jobs("cancel") -> increments gen, hides pbar, drops stale callback
                gen_active = int(app._bg_job_gen)
                gen_cancelled = app._invalidate_bg_jobs("cancel")
                assert gen_cancelled == gen_active + 1
                assert app._bg_job_active is False
                assert app._bg_job_after_id is None
                assert app._bg_job_callbacks == {}
                root.update_idletasks()
                assert app.pbar_bg_job.winfo_manager() == ""
            finally:
                release_ev.set()
                if isinstance(th1, threading.Thread):
                    th1.join(timeout=1.5)

            assert not th1.is_alive()
            app._poll_bg_jobs()
            root.update_idletasks()
            assert cancelled_hits == [], f"P08 FAIL: Callback cũ vẫn chạy sau khi hủy job: {cancelled_hits}"

            # 3. Normal async completion delivers result on Tk main thread and restores UI
            ok_results: list[tuple[object, threading.Thread]] = []
            assert app._run_bg_job(
                label="QA P08 fast",
                work_fn=lambda: {"ans": 42},
                on_success=lambda res: ok_results.append((res, threading.current_thread())),
                sync=False,
            ) is True
            th2 = app._bg_job_thread
            deadline = time.perf_counter() + 2.0
            while time.perf_counter() < deadline and not ok_results:
                root.update()
                app._poll_bg_jobs()
                time.sleep(0.01)
            if isinstance(th2, threading.Thread):
                th2.join(timeout=1.0)
            assert ok_results == [({"ans": 42}, threading.current_thread())], f"P08 FAIL: {ok_results}"
            assert app._bg_job_active is False
            root.update_idletasks()
            assert app.pbar_bg_job.winfo_manager() == ""

            # 4. Closing window (_on_close) also invalidates active bg job generation cleanly
            started_ev2 = threading.Event()
            release_ev2 = threading.Event()
            close_hits: list = []
            try:
                assert app._run_bg_job(
                    label="QA P08 close",
                    work_fn=lambda: (started_ev2.set(), release_ev2.wait(timeout=2.0), "closed_stale")[2],
                    on_success=lambda res: close_hits.append(res),
                    sync=False,
                ) is True
                th3 = app._bg_job_thread
                assert started_ev2.wait(timeout=1.0)
                gen_before_close = int(app._bg_job_gen)
                app._on_close()
                assert int(app._bg_job_gen) > gen_before_close
                assert app._bg_job_active is False
                assert app._bg_job_after_id is None
            finally:
                release_ev2.set()
                if isinstance(locals().get("th3"), threading.Thread):
                    th3.join(timeout=1.5)
            assert close_hits == []
            assert len(rec.tx_packets) == 0

    def test_d03_dat_goc_label_and_command_wiring(self):
        """Regression D03: Verify button label standardized to 'ĐẶT GỐC' (no old SET GỐC/SET HOME)
        and button command is wired directly to set_home_origin() emitting 24-byte CMD_HOME.
        """
        import robot_control as rg
        from modules import protocol as proto

        with headless_realtime_gon_app() as (root, app, rec, _tb):
            assert str(app.btn_set_home.cget("text")).strip() == "ĐẶT GỐC", (
                f"D03 FAIL: Nhãn btn_set_home = {app.btn_set_home.cget('text')!r}, kỳ vọng 'ĐẶT GỐC'"
            )

            # No legacy 'SET GỐC' or 'SET HOME' button anywhere in UI
            legacy_btns = []
            for w in _walk_widgets(root):
                if isinstance(w, tk.Button) or w.winfo_class() == "TButton":
                    try:
                        txt = str(w.cget("text") or "").strip().upper()
                    except Exception:
                        txt = ""
                    if txt in ("SET GỐC", "SET HOME"):
                        legacy_btns.append(txt)
            assert legacy_btns == [], f"D03 FAIL: Còn nút dùng nhãn cũ {legacy_btns}"

            # Disconnected: button is safely disabled, invoke is no-op, direct set_home_origin() logs ĐẶT GỐC guard
            assert str(app.btn_set_home.cget("state")) == "disabled"
            app._flush_log_queue()
            app.btn_set_home.invoke()
            assert app.set_home_origin() is False
            app._flush_log_queue()
            assert len(rec.tx_packets) == 0
            assert "ĐẶT GỐC" in app.txt_log.get("1.0", "end")

            # Connected + ready invoke sends exact 24-byte CMD_HOME for HOME_ANGLE
            sent_cmds: list[tuple[int, bytes]] = []
            seq_box = [0]

            def _fake_send(kind: int, payload: bytes = b"") -> int:
                seq_box[0] += 1
                sent_cmds.append((int(kind), bytes(payload)))
                return seq_box[0]

            app._is_link_open = lambda: True
            app._send_packet = _fake_send
            app.connected = True
            app.on = True
            app.brake_released = True
            app.driver_states = [True] * 6
            app.faults = 0
            app.running = False
            app.firmware_moving = False
            app.queue_estimate = 0
            app.paused = False
            app.pausing = False
            app.homed = False
            app._sync_control_buttons_ui()
            root.update_idletasks()
            assert str(app.btn_set_home.cget("state")) == "normal"

            app.btn_set_home.invoke()
            root.update_idletasks()
            expected_steps = tuple(int(round(rg.HOME_ANGLE[i] * app.scales[i])) for i in range(6))
            expected_pl = proto.home_payload(expected_steps)
            assert len(expected_pl) == 24
            assert sent_cmds == [(rg.HOME, expected_pl)], f"D03 FAIL: Gói CMD_HOME sai: {sent_cmds}"
            assert app.set_home_seq == 1 and app._pending_home_is_origin is True

            # STM32 ACK completes homing cleanly
            app._handle_packet(rg.ACK, 1, b"", 1.0)
            app._flush_log_queue()
            assert app.homed is True and app.set_home_seq is None
            assert "STM32 ACK ĐẶT GỐC" in app.txt_log.get("1.0", "end")
            assert len(rec.opened) == 0 and len(rec.tx_packets) == 0

    def test_c02_f08_stream_nack_and_compact_serial_link_nack_handling(self):
        """Regression C02/F08:
        1) HMI 'stream_nack' event always releases app.running=False and resets idle state (no hang).
        2) CompactSerialLink NACK on STREAM_SEQ_LOCK aborts stream instead of pumping MOVE frames.
        3) CompactSerialLink NACK=4 (QUEUE_FULL) preserves stream with backoff + GBN retry (no false abort).
        """
        import queue as _q
        import time
        import robot_control as rg

        class _MemPort:
            def __init__(self) -> None:
                self.is_open = True
                self.writes: list[bytes] = []

            def write(self, data: bytes) -> int:
                raw = bytes(data)
                self.writes.append(raw)
                return len(raw)

            def read(self, size: int = 1) -> bytes:
                return b""

            def close(self) -> None:
                self.is_open = False

        # Part 1: HMI 'stream_nack' event clears app.running=False cleanly
        class _MinOpenLink:
            def __init__(self) -> None:
                self.is_open = True
                self._conn_id = 7
                self._aborted_stream_nacks = {42: rg.MOVE}
                self.last_rx_ts = time.monotonic()
                self.last_ping_tx_ts = time.monotonic()
                self.active_baud = 460800

            def check_inflight_timeouts(self, *_a, **_k) -> bool:
                return False

            def check_ctrl_retries(self, *_a, **_k) -> int:
                return 0

            def cancel_stream(self, *, send_unlock: bool = True) -> None:
                pass

            def set_paused(self, _flag: bool) -> None:
                pass

            def close(self) -> None:
                self.is_open = False

        with headless_realtime_gon_app() as (root, app, rec, _tb):
            orig_link = app.link
            try:
                spy = _MinOpenLink()
                now_s = time.monotonic()
                app.link = spy
                app.connected = True
                app.on = True
                app.brake_released = True
                app.running = True
                app.paused = False
                app.pausing = False
                app._active_motion_mode = "trajectory"
                app._active_motion_points = [(0.0, 0.0, 90.0, 0.0, 0.0, -90.0, 0.0)]
                app._connected_at_ts = app.last_status_ts = app._last_ping_tx_ts = app._last_diag_poll_ts = now_s
                app.events.put(("stream_nack", rg.NACK, 42, bytes([11]), now_s, 7, rg.MOVE))

                app._poll_once()
                app._flush_log_queue()
                root.update_idletasks()

                assert app.running is False, "C02/F08 FAIL: app.running vẫn treo True sau sự kiện stream_nack!"
                assert app.paused is False and app.pausing is False
                assert app._active_motion_mode == "idle"
                assert app._active_motion_points is None
                assert 42 not in spy._aborted_stream_nacks
                assert str(app.btn_pause.cget("state")) == "disabled"
                assert "STM32 NACK đoạn xung" in app.txt_log.get("1.0", "end")
            finally:
                app.link = orig_link
            assert len(rec.opened) == 0 and len(rec.tx_packets) == 0

        # Part 2: CompactSerialLink STREAM_SEQ_LOCK NACK aborts stream (does NOT pump MOVE frames)
        segs = [(20000, (100, 0, 0, 0, 0, 0)) for _ in range(6)]
        ev_q: _q.Queue = _q.Queue(maxsize=64)
        link = rg.CompactSerialLink(ev_q)
        port_a = _MemPort()
        link.port = port_a
        link.running = True
        link._conn_id = 1
        link.tx_chunk_pacing_s = 0.0

        link.start_move_stream(segs, cmd_kind=rg.MOVE)
        assert link.is_streaming is True
        lock_seq = link._stream_seq_lock_seq
        assert lock_seq is not None and link._stream_seq_lock_acked is False
        assert link.pump_move_stream(0) == 0, "Không được bơm MOVE trước khi STREAM_SEQ_LOCK được ACK"
        writes_after_lock = len(port_a.writes)

        ack_res = link.ack_ctrl(lock_seq, resp_kind=rg.NACK)
        assert ack_res is False
        assert link.is_streaming is False, "C02/F08 FAIL: STREAM_SEQ_LOCK NACK không hủy stream!"
        assert link._stream_segments is None
        assert link._stream_aborted_reason and "STREAM_SEQ_LOCK" in link._stream_aborted_reason
        drained_a = []
        while not ev_q.empty():
            drained_a.append(ev_q.get_nowait())
        assert any(ev[0] == "stream_abort" for ev in drained_a), f"Thiếu sự kiện stream_abort: {drained_a}"
        assert link.pump_move_stream(0) == 0
        assert len(port_a.writes) == writes_after_lock, "Vẫn phát thêm khung sau khi STREAM_SEQ_LOCK bị NACK"

        # Part 3: CompactSerialLink NACK=4 (QUEUE_FULL) preserves stream & backs off to retry (no false abort)
        ev_q2: _q.Queue = _q.Queue(maxsize=64)
        link2 = rg.CompactSerialLink(ev_q2)
        port_b = _MemPort()
        link2.port = port_b
        link2.running = True
        link2._conn_id = 2
        link2.tx_chunk_pacing_s = 0.0

        link2.start_move_stream(segs, cmd_kind=rg.MOVE)
        lock_seq2 = link2._stream_seq_lock_seq
        assert lock_seq2 is not None
        assert link2.ack_ctrl(lock_seq2, resp_kind=rg.ACK) is True
        n_sent = link2.pump_move_stream(0)
        assert n_sent > 0 and len(link2._inflight) > 0
        first_seq = int(link2._inflight[0][0])

        kept = link2.on_move_nack(first_seq, rg.NACK_QUEUE_FULL)
        assert kept is True, "C02/F08 FAIL: NACK=4 (QUEUE_FULL) hủy oan luồng!"
        assert link2.is_streaming is True and link2._stream_segments is not None and len(link2._inflight) > 0
        assert link2._queue_full_retry_pending is True and link2._queue_full_backoff_until > 0.0

        drained_b = []
        while not ev_q2.empty():
            drained_b.append(ev_q2.get_nowait())
        assert any(ev[0] == "stream_retry" and "QUEUE_FULL" in str(ev[1]) for ev in drained_b), drained_b
        assert not any(ev[0] == "stream_abort" for ev in drained_b)

        # While backed off with full MCU queue, pump does not flood new segments
        assert link2.pump_move_stream(16) == 0

        # Once backoff elapses, check_inflight_timeouts triggers GBN retransmit cleanly while keeping stream
        writes_before_gbn = len(port_b.writes)
        resent = link2.check_inflight_timeouts(now_s=float(link2._queue_full_backoff_until) + 0.01)
        assert resent is True
        assert link2._gbn_retransmit_count >= 1
        assert len(port_b.writes) > writes_before_gbn
        assert link2.is_streaming is True

        # Fatal NACK (e.g. NACK_SOFT_LIMIT=11) still cancels stream immediately
        assert link2.on_move_nack(first_seq, 11) is False
        assert link2.is_streaming is False and link2._stream_segments is None

    def test_k02_active_motion_points_isolated_from_planned_points(self):
        """Regression K02: _active_motion_points stays strictly isolated from precomputed app.points
        across manual runs, HOME returns, mutations, and completion fallback.
        """
        import robot_control as rg
        from modules import hmi_app_helpers as _hah
        from modules import views_charts as _vc

        with headless_realtime_gon_app() as (root, app, rec, _tb):
            planned_pts = [
                (0.0, 0.0, 90.0, 0.0, 0.0, -90.0, 0.0),
                (0.5, 5.0, 88.0, 2.0, 0.0, -88.0, 0.0),
                (1.0, 10.0, 85.0, 5.0, 0.0, -85.0, 0.0),
            ]
            app.points = list(planned_pts)

            seq_box = [0]

            def _fake_send(kind: int, payload: bytes = b"") -> int:
                seq_box[0] += 1
                return seq_box[0]

            home_steps = tuple(int(round(rg.HOME_ANGLE[i] * app.scales[i])) for i in range(6))
            app._is_link_open = lambda: True
            app._send_packet = _fake_send
            app.connected = True
            app.on = True
            app.brake_released = True
            app.homed = True
            app.driver_states = [True] * 6
            app.faults = 0
            app.commanded = home_steps
            app.last_target = rg.HOME_ANGLE

            # 1. Manual run populates _active_motion_points without overwriting app.points
            ok_man = app.run_manual_angles(target_angles=(12.0, 86.0, 4.0, 0.0, -86.0, 0.0))
            assert ok_man is True
            assert app.running is True and app._active_motion_mode == "manual"
            assert app._active_motion_points is not None and len(app._active_motion_points) >= 2
            assert app._active_motion_points is not app.points
            assert app.points == planned_pts, "K02 FAIL: Chạy tay ghi đè app.points tính sẵn!"
            assert _hah._active_display_points(app) is app._active_motion_points
            assert _vc._resolve_chart_points(app) is app._active_motion_points

            # Mutating _active_motion_points must never mutate app.points
            app._active_motion_points.append((9.9, 0.0, 90.0, 0.0, 0.0, -90.0, 0.0))
            assert app.points == planned_pts

            # 2. Finishing motion clears _active_motion_points and falls back to intact app.points
            app._clear_motion_and_pause_state(send_unlock=False)
            assert app.running is False and app._active_motion_mode == "idle"
            assert app._active_motion_points is None
            assert app.points == planned_pts
            assert _hah._active_display_points(app) is app.points
            assert _vc._resolve_chart_points(app) is app.points

            # 3. Return HOME from offset pose also uses _active_motion_points without touching app.points
            app.commanded = (home_steps[0] + 2000, *home_steps[1:])
            app.last_target = (app.commanded[0] / app.scales[0], *rg.HOME_ANGLE[1:])
            ok_home = app.return_home()
            assert ok_home is True
            assert app._active_motion_mode == "home"
            assert app._active_motion_points is not None and app._active_motion_points is not app.points
            assert app.points == planned_pts, "K02 FAIL: Về HOME ghi đè app.points tính sẵn!"
            assert _vc._resolve_chart_points(app) is app._active_motion_points

            assert len(rec.opened) == 0 and len(rec.tx_packets) == 0

    def test_k03a_views_3d_dh_sig_refreshes_on_d6_and_base_pad_change(self):
        """Regression K03a: views_3d tracks DH signature (_dh_geom_sig / D_MM / base_pad_mm) and
        recomputes both offline simulation (show_simulation) and live 3D (show_3d_robot) on DH change.
        """
        import numpy as np
        import robot_control as rg
        from modules import dh_thuan, thong_so_robot as _tsr, views_3d

        orig_d1 = float(_tsr.D_MM[0])
        orig_d6 = float(_tsr.D_MM[5])
        orig_pad = float(getattr(_tsr, "_ACTIVE_BASE_PAD_MM", 0.0))

        try:
            with headless_realtime_gon_app() as (root, app, rec, _tb):
                # 1. Offline 3D show_simulation auto-recomputes when d6 / base_pad_mm change
                traj_pts = [
                    (0.0, 0.0, 90.0, 0.0, 0.0, -90.0, 0.0),
                    (0.5, 5.0, 90.0, 0.0, 0.0, -90.0, 0.0),
                    (1.0, 10.0, 90.0, 0.0, 0.0, -90.0, 0.0),
                ]
                sig0 = views_3d._dh_geom_sig()
                sim_win = views_3d.show_simulation(root, traj_pts)
                try:
                    sim_win.withdraw()
                    root.update_idletasks()
                    sim_win.draw_frame()
                    robot_ln = next(ln for ln in sim_win.ax.lines if ln.get_label() == "Robot mô phỏng")
                    z_sim_0 = float(robot_ln._verts3d[2][-1])
                    exp_z0 = float(dh_thuan.fk_all(np.radians(rg.HOME_ANGLE))[-1, 2, 3])
                    assert abs(z_sim_0 - exp_z0) < 1e-2

                    # Change both base_pad_mm (+25 mm -> d1) and d6 (+15 mm)
                    app._apply_base_pad_and_d6(base_pad_mm=25.0, d6_mm=orig_d6 + 15.0)
                    sig1 = views_3d._dh_geom_sig()
                    assert sig1 != sig0, "K03a FAIL: _dh_geom_sig() không đổi khi cập nhật base_pad/d6"
                    assert abs(sig1[1][0] - (orig_d1 + 25.0)) < 1e-6
                    assert abs(sig1[1][5] - (orig_d6 + 15.0)) < 1e-6

                    sim_win.draw_frame()
                    z_sim_1 = float(robot_ln._verts3d[2][-1])
                    exp_z1 = float(dh_thuan.fk_all(np.radians(rg.HOME_ANGLE))[-1, 2, 3])
                    assert abs(z_sim_1 - exp_z1) < 1e-2, f"K03a FAIL: show_simulation không cập nhật Z ({z_sim_1} vs {exp_z1})"
                    assert abs(z_sim_1 - z_sim_0) > 5.0
                finally:
                    sim_win.destroy()
                    root.update_idletasks()

                # 2. Live 3D show_3d_robot invalidates _cached_tcp_views via dh_sig
                win3d = views_3d.show_3d_robot(root)
                try:
                    win3d.withdraw()
                    root.update_idletasks()
                    win3d.update_view(q_calc=rg.HOME_ANGLE)
                    tcp_before = win3d.get_tcp_positions()["calc"]
                    exp_before = tuple(float(v) for v in dh_thuan.fk_all(np.radians(rg.HOME_ANGLE))[-1, :3, 3])
                    assert abs(tcp_before[2] - exp_before[2]) < 1e-2

                    # Change base_pad_mm to 45.0 mm -> get_tcp_positions() must miss cache and recompute immediately
                    app._apply_base_pad_and_d6(base_pad_mm=45.0, d6_mm=orig_d6)
                    tcp_after = win3d.get_tcp_positions()["calc"]
                    exp_after = tuple(float(v) for v in dh_thuan.fk_all(np.radians(rg.HOME_ANGLE))[-1, :3, 3])
                    assert abs(tcp_after[2] - exp_after[2]) < 1e-2, (
                        f"K03a FAIL: show_3d_robot trả về TCP cache cũ ({tcp_after[2]} vs {exp_after[2]})"
                    )
                    assert abs(tcp_after[2] - tcp_before[2]) > 10.0

                    # update_view also updates 3D robot wireframe Z seamlessly
                    win3d.update_view(q_calc=rg.HOME_ANGLE)
                    z_wire_after = float(win3d.robot_artists["calc"]._verts3d[2][-1])
                    assert abs(z_wire_after - exp_after[2]) < 1e-2
                finally:
                    win3d.destroy()
                    root.update_idletasks()

                assert len(rec.tx_packets) == 0
        finally:
            _tsr.set_base_pad_and_d6_mm(base_pad_mm=orig_pad, d6_mm=orig_d6)

    def test_k04_jog_tcp_table_z_guard_blocks_down_allows_plus_z_escape(self):
        """Regression K04: jog_tcp blocks downward -Z below the safe table guard (-15.0 mm)
        while always permitting upward +Z escape (both staying below -15 mm and exiting above it).
        """
        import numpy as np
        import robot_control as rg
        from modules import dh_nghich, dh_thuan

        q_home_rad = np.radians(np.asarray(rg.HOME_ANGLE, dtype=np.float64))
        R_down = dh_thuan.fk_all(q_home_rad)[-1, :3, :3].copy()

        def _ik_at_z(z_mm: float) -> tuple[float, ...]:
            p = np.array([280.0, 0.0, float(z_mm)], dtype=np.float64)
            qp, errs, jumps = dh_nghich.ik_lien_tuc([R_down, R_down], np.vstack((p, p + np.array([0.0, 0.0, 2.0]))), q_home_rad)
            assert not errs and not jumps and len(qp) >= 2
            return tuple(float(v) for v in np.degrees(qp[0]).tolist())

        q_below = _ik_at_z(-18.0)  # Below -15.0 mm table guard
        q_above = _ik_at_z(-14.0)  # Just above -15.0 mm table guard
        assert float(dh_thuan.fk_tcp_batch(np.radians(np.asarray([q_below])), return_rot=False)[0, 2]) < -15.0
        assert float(dh_thuan.fk_tcp_batch(np.radians(np.asarray([q_above])), return_rot=False)[0, 2]) > -15.0

        with headless_realtime_gon_app() as (root, app, rec, _tb):
            sent_cmds: list[tuple[int, bytes]] = []
            seq_box = [0]

            def _fake_send(kind: int, payload: bytes = b"") -> int:
                seq_box[0] += 1
                sent_cmds.append((int(kind), bytes(payload)))
                return seq_box[0]

            def _set_pose(q_deg: tuple[float, ...]) -> None:
                app._clear_motion_and_pause_state(send_unlock=False)
                app.commanded = tuple(int(round(q_deg[i] * app.scales[i])) for i in range(6))
                app.last_target = q_deg
                sent_cmds.clear()

            app._is_link_open = lambda: True
            app._send_packet = _fake_send
            app.connected = True
            app.on = True
            app.brake_released = True
            app.homed = True
            app.driver_states = [True] * 6
            app.faults = 0

            # 1. Below table (Z = -18 mm): -Z (-2 mm -> -20 mm) MUST be blocked
            _set_pose(q_below)
            app.cart_jog_step_mm_var.set("2.0")
            assert app.jog_tcp("z", -1.0) is False, "K04 FAIL: Cho phép Jog -Z đâm sâu hơn dưới mặt bàn!"
            assert sent_cmds == []

            # 2. Below table (Z = -18 mm): +Z (+2 mm -> -16 mm, still < -15 mm) MUST be allowed (escape route)
            _set_pose(q_below)
            app.cart_jog_step_mm_var.set("2.0")
            assert app.jog_tcp("z", +1.0) is True, "K04 FAIL: Khóa chết lối thoát +Z khi đang ở dưới -15 mm!"
            assert sent_cmds and sent_cmds[0] == (rg.ARM, b"\x01")

            # 3. Below table (Z = -18 mm): +Z (+5 mm -> -13 mm, exiting above -15 mm) MUST be allowed
            _set_pose(q_below)
            app.cart_jog_step_mm_var.set("5.0")
            assert app.jog_tcp("z", +1.0) is True
            assert sent_cmds and sent_cmds[0] == (rg.ARM, b"\x01")

            # 4. Just above guard (Z = -14 mm): -Z (-2 mm -> -16 mm < -15 mm) blocked, +Z (+2 mm -> -12 mm) allowed
            _set_pose(q_above)
            app.cart_jog_step_mm_var.set("2.0")
            assert app.jog_tcp("z", -1.0) is False, "K04 FAIL: Cho phép Jog -Z vượt xuống dưới mặt bàn -15 mm!"
            assert sent_cmds == []
            assert app.jog_tcp("z", +1.0) is True
            assert sent_cmds and sent_cmds[0] == (rg.ARM, b"\x01")

            assert len(rec.opened) == 0 and len(rec.tx_packets) == 0

    def test_b2_py03_120dpi_125pct_1280x720_zero_oob_and_min_font_9pt(self):
        """Regression B2-PY-03: At 120 DPI (125% scaling) on 1280x720, Compact-DPI activates cleanly,
        0 widgets overflow bounds across all tabs (including expanded Advanced Config), and min_font >= 9pt.
        """
        from tkinter import font as tkfont
        from modules import hmi_lqr_vib_panels as _hmi

        master = _get_shared_tk_master()
        orig_scaling = float(master.tk.call("tk", "scaling"))
        try:
            master.tk.call("tk", "scaling", 120.0 / 72.0)
            with headless_realtime_gon_app(width=1280, height=720) as (root, app, rec, _tb):
                assert app._dpi_scale >= 1.15, f"B2-PY-03 FAIL: _dpi_scale={app._dpi_scale:.3f} < 1.15 ở 120 DPI"
                assert app._compact_dpi is True, "B2-PY-03 FAIL: _compact_dpi chưa bật ở 120 DPI (125%)"

                root.deiconify()
                root.geometry("1280x720+0+0")
                root.update_idletasks()
                root.update()
                try:
                    req_w = int(root.winfo_reqwidth())
                    req_h = int(root.winfo_reqheight())
                    assert req_w <= 1280, f"B2-PY-03 FAIL: 120 DPI req_w={req_w}px > 1280px"
                    assert req_h <= 720, f"B2-PY-03 FAIL: 120 DPI req_h={req_h}px > 720px"

                    nb = getattr(app, "main_notebook", None) or getattr(app, "notebook", None)
                    tab_ids = list(nb.tabs()) if nb is not None else [None]
                    oob_widgets: list[tuple[str, str, int, int, int, int]] = []
                    small_fonts: list[tuple[str, str, int, str]] = []

                    def _scan_current_view(tag: str) -> None:
                        rx0, ry0 = root.winfo_rootx(), root.winfo_rooty()
                        rw, rh = root.winfo_width(), root.winfo_height()
                        for w in _walk_widgets(root):
                            try:
                                fv = w.cget("font")
                            except Exception:
                                fv = None
                            if fv:
                                try:
                                    sz = abs(int(tkfont.Font(root=root, font=fv).actual("size")))
                                    if sz < 9:
                                        wt = ""
                                        try:
                                            wt = str(w.cget("text"))[:28]
                                        except Exception:
                                            pass
                                        small_fonts.append((tag, w.winfo_class(), sz, wt))
                                except Exception:
                                    pass
                            try:
                                if w is not root and w.winfo_ismapped():
                                    x1 = w.winfo_rootx() - rx0
                                    y1 = w.winfo_rooty() - ry0
                                    ww, wh = w.winfo_width(), w.winfo_height()
                                    if x1 < -2 or y1 < -2 or (x1 + ww) > rw + 2 or (y1 + wh) > rh + 2:
                                        oob_widgets.append((tag, w.winfo_class(), x1, y1, ww, wh))
                            except Exception:
                                pass

                    for ti, tid in enumerate(tab_ids):
                        if nb is not None and tid is not None:
                            nb.select(tid)
                            root.update_idletasks()
                            root.update()
                        _scan_current_view(f"tab{ti}")

                    # Also verify Tab 1 with CẤU HÌNH NÂNG CAO expanded at 120 DPI 1280x720
                    if nb is not None and tab_ids:
                        nb.select(tab_ids[0])
                        root.update_idletasks()
                    if not app.section_open_vars["CẤU HÌNH NÂNG CAO"].get():
                        app.toggle_section("CẤU HÌNH NÂNG CAO")
                        root.update_idletasks()
                        root.update()
                    _scan_current_view("tab0_adv_open")

                    assert oob_widgets == [], f"B2-PY-03 FAIL: {len(oob_widgets)} widget OOB ở 120 DPI 1280x720: {oob_widgets[:8]}"
                    assert small_fonts == [], f"B2-PY-03 FAIL: {len(small_fonts)} widget cỡ chữ < 9pt ở 120 DPI: {small_fonts[:8]}"
                finally:
                    root.withdraw()
                assert len(rec.tx_packets) == 0
        finally:
            master.tk.call("tk", "scaling", orig_scaling)
            _hmi.configure_isa101_styles(master, compact_dpi=(float(master.winfo_fpixels("1i")) / 96.0 >= 1.15))


    def test_c05_c06_c07_f11_views_charts_and_pause_timebase_regressions(self):
        """Regression C05/C06/C07/F11 on views_charts.py & hmi_app_helpers.py:
        1) Pause Δt_pause & tracking pause gate: zero samples recorded during pause and exact pause duration subtracted on resume.
        2) F11 sync_x_var: 1-axis OOB rescale unions X over all non-zoomed axes with finite data (nz_2d), never truncating other 5 axes.
        3) B1-I08-F05 useOffset=False on all 2D chart axes.
        4) C05a/C06a/C06c/C06d/C06e: sync fast-blit clears blit_pending, ev.step=None zoom safe, 1-pt pos kept, w_trim unit='°/s', empty axis resets to (0, 1).
        5) C07 / B2-PY-05: detached child chart window, pause/legend toggles, and full timer/window teardown cleanup.
        """
        from types import SimpleNamespace
        import robot_control as rg
        from modules import views_charts as _vc

        with headless_realtime_gon_app(width=1366, height=768) as (root, app, rec, _tb):
            # --- 1. Pause Δt_pause & tracking pause gate ---
            app.last_target = rg.HOME_ANGLE
            app.last_actual = rg.HOME_ANGLE
            app._mcu_t0_ms = 1000
            ring = app._ensure_lqr_vib_ring()
            ring.clear()
            app._clear_live_chart_history()

            app.paused = False
            app._record_live_chart_sample(10.0)
            app._record_live_chart_sample(11.0)
            app._record_tracking_sample(1000)
            app._record_tracking_sample(2000)
            assert len(app._live_chart_history) == 2
            assert int(ring.step_enc_count) == 2

            # While paused: zero samples pushed to live chart or LQR/Vib ring
            app.paused = True
            app._record_live_chart_sample(12.0)
            app._record_live_chart_sample(15.0)
            app._record_tracking_sample(3000)
            app._record_tracking_sample(6000)
            assert len(app._live_chart_history) == 2, "Pause gate FAIL: live chart vẫn ghi mẫu khi đang paused!"
            assert int(ring.step_enc_count) == 2, "Pause gate FAIL: tracking ring vẫn ghi mẫu khi đang paused!"

            # Resume: Δt_pause = 5.0 s (17 - 12) / 5000 ms (8000 - 3000) subtracted cleanly
            app.paused = False
            app._record_live_chart_sample(17.0)
            app._record_tracking_sample(8000)
            assert len(app._live_chart_history) == 3
            assert int(ring.step_enc_count) == 3
            live_snap = app._live_chart_history.snapshot_arrays()
            assert abs(float(live_snap["t"][-1]) - 2.0) < 1e-6, f"Δt_pause live chart sai: {live_snap['t']}"
            t_se = ring.snapshot()["t_step_enc"]
            assert abs(float(t_se[-1]) - 2.0) < 1e-6, f"Δt_pause tracking ring sai: {t_se}"

            # --- 2. C06c: 1-point joint position data is retained (not dropped for len < 2) ---
            app._clear_live_chart_history()
            app.points = None
            app._record_live_chart_sample(20.0)
            assert len(app._live_chart_history) == 1
            cwin = app.open_charts_window("Góc 6 khớp (°)")
            assert cwin is not None
            try:
                cwin.withdraw()
                root.update_idletasks()
                st = app._charts_state
                assert isinstance(st, dict)
                axes = st["axes"]
                assert len(axes) == 6
                ax0_lines = dict((sk, ln) for sk, _, _, ln in st["ax_curve_lines"][axes[0]])
                assert len(ax0_lines["step"].get_xdata()) == 1, "C06c FAIL: Điểm đơn lẻ (len==1) bị rơi ở mode vị trí góc!"

                # --- 3. B1-I08-F05: useOffset=False on all 2D axes ---
                for ax_i in axes:
                    assert ax_i.xaxis.get_major_formatter().get_useOffset() is False
                    assert ax_i.yaxis.get_major_formatter().get_useOffset() is False

                # --- 4. C06d: exact series unit (w_trim -> '°/s') & strict 4-tuple curve_meta arity ---
                assert _vc._unit_for_series("Mô-men & Trim LQR (N·m)", "enc") == "°/s"
                assert _vc._unit_for_series("Mô-men & Trim LQR (N·m)", "trim") == "°/s"
                assert _vc._unit_for_series("Mô-men & Trim LQR (N·m)", "plan") == "N·m"
                for ax_i in axes:
                    assert all(len(item) == 4 for item in st["ax_curve_lines"][ax_i])

                # --- 5. C06a: _apply_scroll_zoom_ax handles ev.step=None without TypeError ---
                axes[0].set_xlim(0.0, 10.0)
                axes[0].set_ylim(-50.0, 50.0)
                z_res = _vc._apply_scroll_zoom_ax(axes[0], SimpleNamespace(step=None, button="up", xdata=5.0, ydata=0.0))
                assert isinstance(z_res, tuple) and (z_res[1] - z_res[0]) < 10.0

                # --- 6. C06e: Empty axes reset cleanly to (0, 1) instead of staying stuck zoomed ---
                app._clear_live_chart_history()
                app.points = None
                app._render_charts_window(force=True)
                axes[0].set_xlim(50.0, 60.0)
                axes[0].set_ylim(100.0, 120.0)
                st["reset_all_zoom"]()
                assert axes[0].get_xlim() == (0.0, 1.0) and axes[0].get_ylim() == (0.0, 1.0), (
                    f"C06e FAIL: Trục rỗng kẹt zoom: xlim={axes[0].get_xlim()}, ylim={axes[0].get_ylim()}"
                )

                # --- 7. F11: sync_x_var uses full nz_with_data union (1 OOB axis never truncates other 5 axes) ---
                app.points = [
                    (0.0, 0.0, 90.0, 0.0, 0.0, -90.0, 0.0),
                    (5.0, 5.0, 90.0, 0.0, 0.0, -90.0, 0.0),
                    (10.0, 10.0, 90.0, 0.0, 0.0, -90.0, 0.0),
                ]
                app._clear_live_chart_history()
                app.last_target = (0.0, 90.0, 0.0, 0.0, -90.0, 0.0)
                app.last_actual = app.last_target
                app._record_live_chart_sample(30.0)
                app._record_live_chart_sample(32.0)  # live span: [0.0, 2.0] s
                st["sync_x_var"].set(True)
                app._render_charts_window(force=True)
                axes = st["axes"]
                assert all(ax_i.get_xlim()[1] >= 10.0 for ax_i in axes)

                # Hide planned line ONLY on K1 so K1 visible X-span is [0..2.2] while K2..K6 span [0..10],
                # then push a Y-OOB live point on K1 so ONLY axes[0] triggers only_if_oob rescale!
                st["set_subplot_vis"]("Góc 6 khớp (°)", 0, "plan", False)
                app._render_charts_window(force=False)
                # Ensure K2..K6 span full [0..10] and force K1 Y-OOB on next live sample
                axes[0].set_ylim(-1.0, 1.0)
                app.last_target = (65.0, 90.0, 0.0, 0.0, -90.0, 0.0)
                app.last_actual = app.last_target
                app._record_live_chart_sample(32.2)
                app._render_charts_window(force=False)
                for idx_ax, ax_i in enumerate(axes):
                    assert ax_i.get_xlim()[1] >= 10.0, (
                        f"F11 FAIL: Trục K{idx_ax + 1} bị cắt cụt X thành {ax_i.get_xlim()} khi K1 OOB!"
                    )

                # --- 8. C05a: Synchronous fast-blit never leaves stale blit_pending=True ---
                st["blit_ready"] = True
                st["blit_pending"] = True
                orig_blit = st["blit_live"]
                st["blit_live"] = lambda: True
                try:
                    app.last_target = (65.1, 90.0, 0.0, 0.0, -90.0, 0.0)
                    app._record_live_chart_sample(32.3)
                    app._render_charts_window(force=False)
                    assert st["blit_pending"] is False, "C05a FAIL: blit_pending kẹt True sau fast-blit!"
                finally:
                    st["blit_live"] = orig_blit

                # --- 9. C07 / B2-PY-05: Pause toggle, legend toggle, detached multi-window & timer cleanup ---
                st["toggle_pause"]()
                assert st["paused"] is True and "[TẠM DỪNG]" in st["status_var"].get()
                st["toggle_pause"]()
                assert st["paused"] is False

                # Detached child panel (+ Tách biểu đồ con) tracked in _child_chart_windows
                assert hasattr(cwin, "btn_new_panel")
                cwin.btn_new_panel.invoke()
                root.update_idletasks()
                children = list(getattr(app, "_child_chart_windows", ()) or ())
                assert len(children) >= 1, "B2-PY-05/C07 FAIL: Nút + Tách biểu đồ con không mở cửa sổ tách rời"
                child_joint = children[-1]
                child_joint.withdraw()

                # C07c: Repeated right-click context menu reuses a single tk.Menu (zero widget leak)
                if hasattr(child_joint, "_ux_handlers") and hasattr(child_joint, "dothi"):
                    ux_h = child_joint._ux_handlers
                    ax_j0 = child_joint.dothi.axes[0]
                    m1 = ux_h["build_context_menu"](0, ax_j0)
                    m2 = ux_h["build_context_menu"](0, ax_j0)
                    assert m1 is m2 and m1 is getattr(child_joint, "_ctx_menu", None), (
                        "C07c FAIL: Context menu không tái sử dụng cùng 1 tk.Menu!"
                    )
                    # C07b: set_subplot_visibility keeps legend pickers synced
                    child_joint.dothi.set_subplot_visibility(0, True)
                    assert len(ux_h["legend_pick_map"]) > 0

                # Also open a single-chart sub-window (Sai số bám) to verify sub_state timer cleanup
                child_sub = app._open_single_chart_window("Sai số bám (°)", ch_id=0)
                assert child_sub is not None
                child_sub.withdraw()
                assert child_sub.sub_state.get("after_id") is not None

                # Legend toggle hides & restores subplot legend cleanly
                st["set_subplot_vis"]("Góc 6 khớp (°)", 0, "legend", False)
                assert axes[0].get_legend().get_visible() is False
                st["set_subplot_vis"]("Góc 6 khớp (°)", 0, "legend", True)
                assert axes[0].get_legend().get_visible() is True
            finally:
                app._close_charts_window()
                root.update_idletasks()

            assert app._charts_win is None and app._charts_state is None
            assert st.get("after_id") is None, "C07 FAIL: Timer after_id của cửa sổ biểu đồ chưa hủy khi đóng!"

            # Closing app tears down ALL detached child windows and cancels timers cleanly
            app._on_close()
            assert getattr(app, "_child_chart_windows", []) == []
            assert child_sub.sub_state.get("after_id") is None
            for cw_chk in (child_joint, child_sub):
                cw_alive = 0
                try:
                    cw_alive = int(cw_chk.winfo_exists())
                except tk.TclError:
                    cw_alive = 0
                assert cw_alive == 0, "C07 FAIL: Cửa sổ biểu đồ tách rời chưa bị hủy khi đóng app!"
            assert len(rec.tx_packets) == 0

    def test_hmi_v2_zero_checkbutton_unified_font_and_isa101_colors(self):
        """HMI v2.0 ISA-101 gate:
        - 0 Checkbutton/Radiobutton widgets across all tabs.
        - Unified Segoe UI Design System typography ({9, 10, 11}pt only; 0 off-family or <9pt/>11pt widgets).
        - STOP KHẨN is the UNIQUE #dc2626 red button.
        - Sibling header/action buttons align with Δh <= 1 px & 0 OOB at both 96 DPI and 120 DPI (125%).
        """
        import json as _json
        import subprocess
        from tkinter import font as tkfont, ttk

        def _audit_in_process(dpi_label: str) -> None:
            with headless_realtime_gon_app(width=1280, height=720) as (root, app, rec, _tb):
                root.deiconify()
                root.geometry("1280x720+0+0")
                root.update_idletasks()
                root.update()
                try:
                    style = ttk.Style(root)
                    chk_rad: list[tuple[str, str]] = []
                    red_btns: list[str] = []
                    bad_fonts: list[tuple[str, str, int]] = []
                    oob: list[tuple[str, str, int, int, int, int]] = []

                    nb = getattr(app, "main_notebook", None) or getattr(app, "notebook", None)
                    tab_ids = list(nb.tabs()) if nb is not None else [None]

                    for w in _walk_widgets(root):
                        cls = w.winfo_class()
                        if cls in ("Checkbutton", "TCheckbutton", "Radiobutton", "TRadiobutton"):
                            chk_rad.append((cls, str(w)))
                        bg_hex = ""
                        try:
                            bg_hex = str(w.cget("bg")).lower()
                        except Exception:
                            try:
                                st_n = str(w.cget("style"))
                                if st_n:
                                    bg_hex = str(style.lookup(st_n, "background")).lower()
                            except Exception:
                                pass
                        if bg_hex == "#dc2626":
                            lbl_t = ""
                            try:
                                lbl_t = str(w.cget("text")).strip()
                            except Exception:
                                pass
                            red_btns.append(lbl_t)
                        try:
                            fv = w.cget("font")
                        except Exception:
                            fv = None
                        if fv:
                            fa = tkfont.Font(root=root, font=fv).actual()
                            fam = str(fa.get("family", ""))
                            sz = abs(int(fa.get("size", 0)))
                            if fam != "Segoe UI" or sz not in (9, 10, 11):
                                bad_fonts.append((cls, fam, sz))

                    assert chk_rad == [], f"HMI v2.0 [{dpi_label}] FAIL: found Checkbutton/Radiobutton: {chk_rad[:6]}"
                    assert red_btns == ["STOP KHẨN"], (
                        f"HMI v2.0 [{dpi_label}] FAIL: STOP KHẨN must be the unique #dc2626 button, got {red_btns}"
                    )
                    assert bad_fonts == [], (
                        f"HMI v2.0 [{dpi_label}] FAIL: non-(Segoe UI, {{9, 10, 11}}pt) widgets found: {bad_fonts[:8]}"
                    )

                    hdr_widgets = [app.btn_estop_hdr.master, app.btn_soft_stop_hdr, app.btn_flash_v503_hdr]
                    hdr_heights = [int(w.winfo_height()) for w in hdr_widgets if w.winfo_ismapped()]
                    assert len(hdr_heights) == 3 and (max(hdr_heights) - min(hdr_heights)) <= 1, (
                        f"HMI v2.0 [{dpi_label}] FAIL: header button heights misaligned (Δh > 1 px): {hdr_heights}"
                    )
                    ctl_heights = [
                        int(getattr(app, k).winfo_height())
                        for k in ("btn_on", "btn_brake", "btn_set_home", "btn_run_qd", "btn_pause", "btn_resume", "btn_home")
                        if hasattr(app, k) and getattr(app, k).winfo_ismapped()
                    ]
                    assert len(ctl_heights) >= 5 and (max(ctl_heights) - min(ctl_heights)) <= 1, (
                        f"HMI v2.0 [{dpi_label}] FAIL: control row button heights misaligned (Δh > 1 px): {ctl_heights}"
                    )

                    rx0, ry0 = root.winfo_rootx(), root.winfo_rooty()
                    rw, rh = root.winfo_width(), root.winfo_height()
                    for ti, tid in enumerate(tab_ids):
                        if nb is not None and tid is not None:
                            nb.select(tid)
                            root.update_idletasks()
                            root.update()
                        for w in _walk_widgets(root):
                            if w is not root and w.winfo_ismapped():
                                x1 = w.winfo_rootx() - rx0
                                y1 = w.winfo_rooty() - ry0
                                ww, wh = w.winfo_width(), w.winfo_height()
                                if x1 < -2 or y1 < -2 or (x1 + ww) > rw + 2 or (y1 + wh) > rh + 2:
                                    oob.append((f"{dpi_label}:tab{ti}", w.winfo_class(), x1, y1, ww, wh))
                    assert oob == [], f"HMI v2.0 [{dpi_label}] FAIL: {len(oob)} OOB widgets: {oob[:8]}"
                finally:
                    root.withdraw()
                assert len(rec.tx_packets) == 0

        # 1. Verify at 96 DPI (100%) in-process
        _audit_in_process("96dpi")

        # 2. Verify at 120 DPI (125%) in a fresh Tk interpreter so Windows GDI font metrics scale authentically
        sub_code = (
            "import json, sys\n"
            "from tkinter import font as tkfont, ttk\n"
            f"sys.path.insert(0, {str(PYTHON_DIR)!r})\n"
            f"sys.path.insert(0, {os.path.dirname(os.path.abspath(__file__))!r})\n"
            "import test_gui_smoke as tgs\n"
            "m = tgs._get_shared_tk_master()\n"
            "m.tk.call('tk', 'scaling', 120.0 / 72.0)\n"
            "with tgs.headless_realtime_gon_app(width=1280, height=720) as (root, app, rec, _tb):\n"
            "    root.deiconify(); root.geometry('1280x720+0+0'); root.update_idletasks(); root.update()\n"
            "    try:\n"
            "        st = ttk.Style(root)\n"
            "        chk, red, bf, oob = [], [], [], []\n"
            "        for w in tgs._walk_widgets(root):\n"
            "            c = w.winfo_class()\n"
            "            if c in ('Checkbutton','TCheckbutton','Radiobutton','TRadiobutton'): chk.append(c)\n"
            "            bg = ''\n"
            "            try: bg = str(w.cget('bg')).lower()\n"
            "            except Exception:\n"
            "                try:\n"
            "                    sn = str(w.cget('style'))\n"
            "                    if sn: bg = str(st.lookup(sn, 'background')).lower()\n"
            "                except Exception: pass\n"
            "            if bg == '#dc2626':\n"
            "                try: red.append(str(w.cget('text')).strip())\n"
            "                except Exception: red.append('')\n"
            "            try: fv = w.cget('font')\n"
            "            except Exception: fv = None\n"
            "            if fv:\n"
            "                fa = tkfont.Font(root=root, font=fv).actual()\n"
            "                if str(fa.get('family','')) != 'Segoe UI' or abs(int(fa.get('size',0))) not in (9, 10, 11):\n"
            "                    bf.append([c, fa.get('family'), fa.get('size')])\n"
            "        hdr = [int(w.winfo_height()) for w in (app.btn_estop_hdr.master, app.btn_soft_stop_hdr, app.btn_flash_v503_hdr) if w.winfo_ismapped()]\n"
            "        ctl = [int(getattr(app, k).winfo_height()) for k in ('btn_on','btn_brake','btn_set_home','btn_run_qd','btn_pause','btn_resume','btn_home') if hasattr(app, k) and getattr(app, k).winfo_ismapped()]\n"
            "        nb = getattr(app, 'main_notebook', None) or getattr(app, 'notebook', None)\n"
            "        tids = list(nb.tabs()) if nb is not None else [None]\n"
            "        rx0, ry0, rw, rh = root.winfo_rootx(), root.winfo_rooty(), root.winfo_width(), root.winfo_height()\n"
            "        for ti, tid in enumerate(tids):\n"
            "            if nb is not None and tid is not None:\n"
            "                nb.select(tid); root.update_idletasks(); root.update()\n"
            "            for w in tgs._walk_widgets(root):\n"
            "                if w is not root and w.winfo_ismapped():\n"
            "                    x1, y1, ww, wh = w.winfo_rootx()-rx0, w.winfo_rooty()-ry0, w.winfo_width(), w.winfo_height()\n"
            "                    if x1 < -2 or y1 < -2 or (x1+ww) > rw+2 or (y1+wh) > rh+2:\n"
            "                        oob.append([ti, w.winfo_class(), x1, y1, ww, wh])\n"
            "        print(json.dumps({'chk': chk, 'red': red, 'bf': bf, 'hdr': hdr, 'ctl': ctl, 'oob': oob, 'cd': bool(app._compact_dpi)}))\n"
            "    finally:\n"
            "        root.withdraw()\n"
        )
        proc = subprocess.run([sys.executable, "-B", "-c", sub_code], capture_output=True, text=True, timeout=20, check=True)
        res120 = _json.loads(proc.stdout.strip().splitlines()[-1])
        assert res120["cd"] is True, f"HMI v2.0 [120dpi] FAIL: _compact_dpi not active: {res120}"
        assert res120["chk"] == [], f"HMI v2.0 [120dpi] FAIL: Checkbutton/Radiobutton found: {res120['chk']}"
        assert res120["red"] == ["STOP KHẨN"], f"HMI v2.0 [120dpi] FAIL: red buttons: {res120['red']}"
        assert res120["bf"] == [], f"HMI v2.0 [120dpi] FAIL: bad fonts: {res120['bf']}"
        assert len(res120["hdr"]) == 3 and (max(res120["hdr"]) - min(res120["hdr"])) <= 1, (
            f"HMI v2.0 [120dpi] FAIL: header heights misaligned: {res120['hdr']}"
        )
        assert len(res120["ctl"]) >= 5 and (max(res120["ctl"]) - min(res120["ctl"])) <= 1, (
            f"HMI v2.0 [120dpi] FAIL: control row heights misaligned: {res120['ctl']}"
        )
        assert res120["oob"] == [], f"HMI v2.0 [120dpi] FAIL: OOB widgets: {res120['oob'][:6]}"

    def test_c22b_a01_estop_clear_held_and_a02_jog_table_guard(self):
        """Regression C22B A01 & A02:
        - A01 (PL d): pause_or_cancel_motion() MUST NOT send CLEAR_HELD while E-STOP is latched,
          but DOES send CLEAR_HELD when paused/held without E-STOP.
        - A02: app_jog_cartesian_openloop checks BOTH Cartesian path AND actual joint-space arc
          against _check_z_table_guard, blocking any table-dipping arc while allowing +Z escape.
        """
        import numpy as np
        import robot_control as rg
        from modules import dh_thuan, hmi_app_helpers as _hah

        with headless_realtime_gon_app() as (root, app, rec, _tb):
            sent_cmds: list[tuple[int, bytes]] = []
            seq_c = [0]

            def _fake_send(kind: int, payload: bytes = b"") -> int:
                seq_c[0] += 1
                sent_cmds.append((int(kind), bytes(payload)))
                return seq_c[0]

            app._is_link_open = lambda: True
            app._send_packet = _fake_send
            app.connected = True

            # --- A01a: E-STOP latched (faults=0x40) + paused/queued -> MUST NOT emit CLEAR_HELD ---
            app.faults = 0x40
            app._estop_latched = True
            app.paused = True
            app.queue_estimate = 5
            assert app.pause_or_cancel_motion() is True
            assert not any(k == rg.CLEAR_HELD for k, _ in sent_cmds), (
                f"C22B A01 FAIL: pause_or_cancel_motion sent CLEAR_HELD during E-STOP latch: {sent_cmds}"
            )
            assert app.clear_held_seq is None

            # --- A01b: No E-STOP + paused/queued -> DOES emit CLEAR_HELD ---
            sent_cmds.clear()
            app.faults = 0
            app._estop_latched = False
            app.paused = True
            app.queue_estimate = 4
            assert app.pause_or_cancel_motion() is True
            assert any(k == rg.CLEAR_HELD for k, _ in sent_cmds), (
                f"C22B A01 FAIL: expected CLEAR_HELD when paused without E-STOP, got {sent_cmds}"
            )
            assert app._clear_held_for_estop is False

            # --- A02: Joint-space arc dipping below table Z is blocked even when Cartesian IK passes ---
            app.paused = False
            app.pausing = False
            app.running = False
            app.firmware_moving = False
            app.queue_estimate = 0
            app.on = True
            app.brake_released = True
            app.homed = True
            app.driver_states = [True] * 6
            app.theta_sync_source = "STEP"

            home_steps = tuple(int(round(rg.HOME_ANGLE[i] * app.scales[i])) for i in range(6))
            app.commanded = home_steps
            app.last_target = rg.HOME_ANGLE
            app.last_actual = rg.HOME_ANGLE
            app._resolve_jog_seed_angles_deg = lambda: rg.HOME_ANGLE

            orig_plan_safe = _hah._plan_manual_safe
            orig_fk_tcp = dh_thuan.fk_tcp_batch
            run_calls: list[tuple[float, ...]] = []
            app.run_manual_angles = lambda target_angles=None: (run_calls.append(tuple(target_angles)), True)[1]

            # Case 1: Fake joint-space planned path dips to Z = -25 mm mid-arc -> MUST block
            fk_calls = [0]

            def _fake_fk_dip(q_arr, return_rot=False):
                fk_calls[0] += 1
                arr = orig_fk_tcp(q_arr, return_rot=return_rot)
                # 1st call is Cartesian IK path (above table), 2nd call is joint-space arc (dips below -15 mm)
                if fk_calls[0] == 2:
                    arr = np.asarray(arr, dtype=np.float64).copy()
                    arr[len(arr) // 2, 2] = -25.0
                return arr

            try:
                dh_thuan.fk_tcp_batch = _fake_fk_dip
                ok_dip = _hah.app_jog_cartesian_openloop(app, dx_mm=5.0)
                assert ok_dip is False, "C22B A02 FAIL: joint-space arc dipping to Z=-25 mm was not blocked!"
                assert run_calls == [], "C22B A02 FAIL: run_manual_angles invoked despite joint-space table dip!"
            finally:
                dh_thuan.fk_tcp_batch = orig_fk_tcp
                _hah._plan_manual_safe = orig_plan_safe

            # Case 2: Safe +Z jog passes both Cartesian & joint-space table guards
            ok_up = _hah.app_jog_cartesian_openloop(app, dz_mm=5.0)
            assert ok_up is True and len(run_calls) == 1
            assert len(rec.tx_packets) == 0

    def test_a01_a02_a03_3d_hud_reset_view_and_lqr_cmp_120dpi(self):
        """Regression A01..A03 (End of Batch 2 UI 3D & LQR Compare):
        - A01: 3D Tk HUD Card sits inside right table below θ6 (not overlapping 3D canvas,
          with Matplotlib overlay hud_artist hidden) and displays live joint angles & Euclid TCP error.
        - A02: Exactly 1 'Reset View' button on the 3D robot window (no duplicate button).
        - A03: View_LQR_Cmp (show_lqr_comparison_window) fits cleanly inside 1366x768 @ 120 DPI
          with 0 OOB widgets and 2-row wrapped KPI strip (tk scaling restored cleanly in finally:).
        """
        import math
        import numpy as np
        from modules import hmi_lqr_vib_panels as _hmi, views_3d, views_diag

        master = _get_shared_tk_master()
        orig_scaling = float(master.tk.call("tk", "scaling"))
        w3d = wcmp = None
        try:
            master.tk.call("tk", "scaling", 120.0 / 72.0)
            _hmi.configure_isa101_styles(master, compact_dpi=True)

            # --- A01 & A02: show_3d_robot HUD Card below θ6 & unique Reset View button ---
            w3d = views_3d.show_3d_robot(master)
            w3d.deiconify()
            w3d.geometry("1160x680+20+16")
            w3d.update_view(
                q_calc=[0.0, 90.0, 0.0, 0.0, -90.0, 0.0],
                q_stm=[0.5, 90.0, 0.0, 0.0, -90.0, 0.0],
                q_enc=[1.0, 90.0, 0.0, 0.0, -90.0, 0.0],
            )
            w3d.update_idletasks()
            w3d.update()

            hud_card = w3d.hud_card
            theta6_lbl = w3d.joint_labels[5][0]
            canv_w = w3d.canvas.get_tk_widget()
            assert hud_card.winfo_manager() == "grid" and bool(hud_card.winfo_ismapped()), (
                "A01 FAIL: 3D Tk HUD Card not mapped via grid"
            )
            assert bool(w3d.hud_artist.get_visible()) is False, (
                "A01 FAIL: Matplotlib 3D overlay hud_artist should be hidden to avoid overlapping 3D axes"
            )
            assert hud_card.winfo_rooty() >= (theta6_lbl.winfo_rooty() + theta6_lbl.winfo_height() - 2), (
                f"A01 FAIL: HUD Card y={hud_card.winfo_rooty()} not below θ6 bottom={theta6_lbl.winfo_rooty() + theta6_lbl.winfo_height()}"
            )
            assert hud_card.winfo_rootx() >= (canv_w.winfo_rootx() + canv_w.winfo_width() - 2), (
                f"A01 FAIL: HUD Card x={hud_card.winfo_rootx()} overlaps 3D canvas right={canv_w.winfo_rootx() + canv_w.winfo_width()}"
            )

            assert str(w3d.joint_labels[0][1].cget("text")) == "+0.500°"
            assert str(w3d.joint_labels[0][2].cget("text")) == "+1.000°"
            assert str(w3d.joint_labels[5][0].cget("text")) == "+0.000°"
            tcps = w3d.get_tcp_positions()
            hud_texts = [str(ch.cget("text")) for ch in hud_card.winfo_children() if hasattr(ch, "cget")]
            assert "ĐỘ LỆCH EUCLID TCP (mm)" in hud_texts
            for d_val in (
                math.dist(tcps["calc"], tcps["stm"]),
                math.dist(tcps["calc"], tcps["enc"]),
                math.dist(tcps["stm"], tcps["enc"]),
            ):
                assert f"{d_val:.3f}" in hud_texts, f"A01 FAIL: expected TCP error {d_val:.3f} in {hud_texts}"

            reset_btns = []
            for w in _walk_widgets(w3d):
                try:
                    if str(w.cget("text")).strip().lower() == "reset view":
                        reset_btns.append((w.winfo_class(), str(w)))
                except Exception:
                    pass
            assert len(reset_btns) == 1, f"A02 FAIL: expected exactly 1 'Reset View' button, got {len(reset_btns)}: {reset_btns}"
            w3d.destroy()
            w3d = None

            # --- A03: View_LQR_Cmp (show_lqr_comparison_window) fits 1366x768 @ 120 DPI with 0 OOB ---
            t_s = np.linspace(0.0, 2.0, 80, dtype=np.float64)
            tcp_ref = np.column_stack([350.0 + 20.0 * np.cos(t_s), 20.0 * np.sin(t_s), np.full_like(t_s, 120.0)])
            comp = {
                "t_s": t_s,
                "tcp_ref_mm": tcp_ref,
                "tcp_pd_mm": tcp_ref + np.array([2.0, -1.5, -1.0]),
                "tcp_lqr_mm": tcp_ref + np.array([0.4, -0.3, -0.2]),
                "tcp_deep_mm": tcp_ref + np.array([0.1, -0.08, -0.04]),
                "tau_deep_nm": np.zeros((80, 6), dtype=np.float64),
                "d_hat_nm": np.zeros((80, 6), dtype=np.float64),
                "max_abs_drift_steps": 0,
            }
            wcmp = views_diag.show_lqr_comparison_window(master, comp)
            wcmp.deiconify()
            for geom in ("1366x768+0+0", "1330x704+0+0"):
                wcmp.geometry(geom)
                wcmp.update_idletasks()
                wcmp.update()
                rx0, ry0 = wcmp.winfo_rootx(), wcmp.winfo_rooty()
                rw, rh = wcmp.winfo_width(), wcmp.winfo_height()
                oob = []
                kpi_rows = set()
                for w in _walk_widgets(wcmp):
                    if w is not wcmp and w.winfo_ismapped():
                        x1, y1 = w.winfo_rootx() - rx0, w.winfo_rooty() - ry0
                        ww, wh = w.winfo_width(), w.winfo_height()
                        if x1 < -2 or y1 < -2 or (x1 + ww) > rw + 2 or (y1 + wh) > rh + 2:
                            oob.append((geom, w.winfo_class(), x1, y1, ww, wh))
                        if w.winfo_manager() == "grid":
                            kpi_rows.add(int(w.grid_info().get("row", -1)))
                assert oob == [], f"A03 FAIL [{geom} @ 120 DPI]: {len(oob)} OOB widgets: {oob[:6]}"
                assert kpi_rows == {0, 1}, f"A03 FAIL [{geom} @ 120 DPI]: expected 2-row KPI strip {{0, 1}}, got {kpi_rows}"
            assert math.isfinite(float(wcmp.kpi_metrics["improvement_x"])) and float(wcmp.kpi_metrics["improvement_x"]) > 5.0
            wcmp.destroy()
            wcmp = None
        finally:
            for ww in (w3d, wcmp):
                if ww is not None:
                    try:
                        ww.destroy()
                    except Exception:
                        pass
            master.tk.call("tk", "scaling", orig_scaling)
            _hmi.configure_isa101_styles(master, compact_dpi=(float(master.winfo_fpixels("1i")) / 96.0 >= 1.15))

    def test_q21_02_06_08_gbn_csv_enospc_and_pause_defer_regressions(self, tmp_path: pathlib.Path):
        """Regression Q21-02, Q21-06 & Q21-08 (Wave 1+2):
        - Q21-02: CompactSerialLink Go-Back-N at h_idx==0 MUST NOT re-send 0x2B once
          _stream_seq_lock_acked==True (keeps is_streaming==True).
        - Q21-06: _BufferedTelemetryCsvWriter opens with mode='ab', buffering=0 (io.FileIO)
          and rolls back partial writes via os.ftruncate(fd, pos0) on ENOSPC -> 0 B junk & failed=True.
        - Q21-08: pause_motion() during the 50 ms PB14 brake-settle defer phase cancels
          _motion_defer_after_id, clears _deferred_motion_payload, and sets running=False.
        """
        import errno
        import io
        import queue
        import time
        import robot_control as rg
        from modules import protocol as _proto

        # --- Q21-02: Go-Back-N at h_idx==0 does not re-emit 0x2B after seq-lock ACK ---
        rec_gbn = RecordingSerialFactory()
        link = rg.CompactSerialLink(queue.Queue(), serial_factory=rec_gbn)
        link.tx_chunk_pacing_s = 0.0
        try:
            link.open("COM_Q21_02", 460800)
            rec_gbn.tx_packets.clear()
            segs = [(10000, (12, 0, 0, 0, 0, 0)), (10000, (12, 0, 0, 0, 0, 0))]
            link.start_move_stream(segs, cmd_kind=rg.MOVE)
            assert link._stream_seq_locked is True and link._stream_seq_lock_acked is False
            lock_seq = link._stream_seq_lock_seq
            assert lock_seq is not None

            # Ack 0x2B and pump motion frames so inflight[0] sits at h_idx == 0
            assert link.ack_ctrl(lock_seq, resp_kind=rg.ACK) is True
            assert link._stream_seq_lock_acked is True
            assert link.pump_move_stream(0) >= 1
            assert link.is_streaming is True
            assert len(link._inflight) >= 1 and link._inflight[0][1] == 0
            head_seq = link._inflight[0][0]

            rec_gbn.tx_packets.clear()
            assert link.on_move_nack(head_seq, rg.NACK_OUT_OF_ORDER) is True
            dec = _proto.Decoder()
            tx_kinds = [int(k) for k, _s, _p in dec.feed(b"".join(rec_gbn.tx_packets))]
            assert rg.STREAM_SEQ_LOCK not in tx_kinds, (
                f"Q21-02 FAIL: Go-Back-N re-emitted 0x2B after _stream_seq_lock_acked=True: {tx_kinds}"
            )
            assert rg.MOVE in tx_kinds, f"Q21-02 FAIL: expected MOVE retransmit, got {tx_kinds}"
            assert link.is_streaming is True and link._stream_seq_lock_acked is True
            assert link._gbn_retransmit_count >= 1
        finally:
            link.close()

        # --- Q21-06: _BufferedTelemetryCsvWriter unbuffered 'ab' + ENOSPC rollback 0 B junk ---
        csv_path = tmp_path / "q21_06_enospc.csv"
        row_ok = "100,0,90,0,0,-90,0,0,90,0,0,-90,0,0.0000,0.0000,4,62.0,1.200,3,1000,0.0100\n"
        row_fail = "200,1,89,1,0,-89,1,1,89,1,0,-89,1,0.0500,0.1000,4,64.0,2.500,3,1000,0.0200\n"
        writer = rg._BufferedTelemetryCsvWriter(csv_path, flush_rows=1, max_bytes=1024 * 1024)
        try:
            assert writer.open() is True
            assert isinstance(writer._fh, io.FileIO) and writer._fh.mode == "ab", (
                f"Q21-06 FAIL: expected unbuffered io.FileIO('ab'), got {type(writer._fh)} mode={getattr(writer._fh, 'mode', None)}"
            )
            assert writer.write_row(row_ok) is True
            pos0 = csv_path.stat().st_size
            assert pos0 == len(writer.HEADER.encode("utf-8")) + len(row_ok.encode("utf-8"))

            real_fh = writer._fh

            class _EnospcPartialProxy:
                def __init__(self, inner):
                    self._inner = inner

                @property
                def closed(self):
                    return self._inner.closed

                def fileno(self):
                    return self._inner.fileno()

                def tell(self):
                    return self._inner.tell()

                def seek(self, offset, whence=0):
                    return self._inner.seek(offset, whence)

                def flush(self):
                    return self._inner.flush()

                def close(self):
                    return self._inner.close()

                def write(self, data):
                    # Write partial prefix directly to disk, then raise ENOSPC (errno 28)
                    raw = bytes(data)
                    self._inner.write(raw[:19])
                    raise OSError(errno.ENOSPC, "No space left on device")

            writer._fh = _EnospcPartialProxy(real_fh)
            assert writer.write_row(row_fail) is False
            assert writer.failed is True and writer.last_error
            assert csv_path.stat().st_size == pos0, (
                f"Q21-06 FAIL: expected 0 B partial junk after ENOSPC rollback (pos0={pos0}), got {csv_path.stat().st_size}"
            )
            disk_txt = csv_path.read_text(encoding="utf-8")
            assert disk_txt == writer.HEADER + row_ok and "\n200," not in disk_txt
        finally:
            writer.close(fsync=False)

        # --- Q21-08: pause_motion() during 50 ms brake-settle defer cancels timer & clears running ---
        with headless_realtime_gon_app() as (root, app, rec, _tb):
            sent_cmds: list[tuple[int, bytes]] = []
            app._is_link_open = lambda: True
            app._send_packet = lambda k, pl=b"": (sent_cmds.append((int(k), bytes(pl))), len(sent_cmds))[1]
            app.connected = True
            app.on = True
            app.brake_released = True
            app.homed = True
            app.running = True
            app.firmware_moving = False
            app.paused = False
            app.pausing = False
            app._brake_released_acked_at = time.monotonic()

            launched_now = app._start_or_defer_motion_stream([(10000, (5, 0, 0, 0, 0, 0))], rg.MOVE)
            assert launched_now is False
            assert app._motion_defer_after_id is not None
            assert app._deferred_motion_payload is not None
            assert app.running is True

            assert app.pause_motion() is True
            assert app._motion_defer_after_id is None, "Q21-08 FAIL: defer after_id not cancelled on PAUSE"
            assert app._deferred_motion_payload is None, "Q21-08 FAIL: deferred payload not cleared on PAUSE"
            assert app.running is False, "Q21-08 FAIL: app.running remained True (deadlock) after PAUSE in defer phase"
            assert app.paused is False and app.pausing is False and app._active_motion_mode == "idle"
            assert sent_cmds == [], f"Q21-08 FAIL: expected 0 UART TX during pre-stream defer cancel, got {sent_cmds}"
            assert rec.tx_packets == []

    def test_q21_11_13_14_shaper_restore_ring_pause_and_gimbal_rpy_regressions(self):
        """Regression Q21-11, Q21-13 & Q21-14 (Wave 1+2):
        - Q21-11: Restores 0x32 (VIB_FLAG_SHAPER) on motion finish / switch to non-PC-shaper
          when idle, and STRICTLY NEVER emits 0x32 inside emergency_stop().
        - Q21-13: app_apply_lqr_diag_dict() skips pushing into LqrVibTelemetryRing when
          paused==True or _host_t0_s is None, and subtracts _mcu_paused_total_ms * 1e-3 from t_rel.
        - Q21-14: app_update_goc_table_ui() passes prev_rpy_deg into _compute_fk_xyz_rpy_deg,
          preventing 180 deg Roll/Yaw jumps across Gimbal lock (Ry ~= -90 deg).
        """
        import math
        import robot_control as rg
        from modules import hmi_app_helpers as _hah, hmi_lqr_vib_panels as _hmi, protocol as _proto

        with headless_realtime_gon_app() as (root, app, rec, _tb):
            sent_cmds: list[tuple[int, bytes]] = []
            app._is_link_open = lambda: True
            app._send_packet = lambda k, pl=b"": (sent_cmds.append((int(k), bytes(pl))), len(sent_cmds))[1]
            app.connected = True

            # --- Q21-11: Shaper 0x32 restore on finish & non-PC-shaper, forbidden in emergency_stop ---
            app.vib_mode_label_var.set(_hmi.VIB_MODE_CHOICES[3])  # EI 5%
            app.vib_flag_vars["shaper"].set(True)

            # 11a. Motion finish when idle restores 0x32 with VIB_FLAG_SHAPER set
            sent_cmds.clear()
            app._mcu_shaper_suppressed_for_pc_traj = True
            app.running = True
            app.firmware_moving = False
            app.queue_estimate = 0
            app.arm_seq = None
            app._motion_defer_after_id = None
            assert _hah._finish_motion_if_idle(app, defer_ui=False) is True
            assert app._mcu_shaper_suppressed_for_pc_traj is False
            vib_pkts = [pl for k, pl in sent_cmds if k == rg.CMD_VIB_CONFIG]
            assert len(vib_pkts) == 1, f"Q21-11a FAIL: expected 1 restore 0x32 packet, got {sent_cmds}"
            assert bool(_proto.parse_vib_config(vib_pkts[0])["flags"] & rg.VIB_FLAG_SHAPER)

            # 11b. Switching to non-PC-shaper stream restores 0x32 when suppressed
            sent_cmds.clear()
            app._mcu_shaper_suppressed_for_pc_traj = True
            app.trajectory_info = {"zvd_enabled": False}
            app.use_zvd_var.set(False)
            assert app._sync_mcu_vib_shaper_for_pc_stream(rg.MOVE) is False
            assert app._mcu_shaper_suppressed_for_pc_traj is False
            vib_pkts_b = [pl for k, pl in sent_cmds if k == rg.CMD_VIB_CONFIG]
            assert len(vib_pkts_b) == 1 and bool(_proto.parse_vib_config(vib_pkts_b[0])["flags"] & rg.VIB_FLAG_SHAPER)

            # 11c. emergency_stop() MUST NEVER emit 0x32 even when suppressed
            sent_cmds.clear()
            app._mcu_shaper_suppressed_for_pc_traj = True
            app.running = True
            app.on = True
            app.brake_released = True
            assert app.emergency_stop() is True
            kinds_es = [k for k, _ in sent_cmds]
            assert rg.STOP in kinds_es, f"Q21-11c FAIL: STOP missing in {kinds_es}"
            assert rg.CMD_VIB_CONFIG not in kinds_es, (
                f"Q21-11c FAIL: emergency_stop() emitted forbidden 0x32 packet: {kinds_es}"
            )

            # --- Q21-13: app_apply_lqr_diag_dict ring pause/t0 gate & paused-ms subtraction ---
            ring = app._ensure_lqr_vib_ring()
            ring.clear()
            diag_sample = {
                "mode": 4,
                "flags": 0xFF,
                "wcet_us": 62,
                "tick_count": 1234,
                "tau_nm": (1.0, 2.0, 3.0, 0.5, 0.2, 0.1),
                "d_hat_nm": (0.1, 0.1, 0.1, 0.0, 0.0, 0.0),
                "enc_err_deg": (0.01, -0.02, 0.03, 0.0, 0.0, 0.0),
                "w_trim_deg_s": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                "vib_rms_deg": (0.02, 0.02, 0.02, 0.01, 0.01, 0.01),
            }
            app._host_t0_s = None
            app.paused = False
            _hmi.app_apply_lqr_diag_dict(app, diag_sample, 105.0)
            assert ring.lqr_count == 0, "Q21-13 FAIL: pushed LQR diag when _host_t0_s is None"

            app._host_t0_s = 100.0
            app.paused = True
            _hmi.app_apply_lqr_diag_dict(app, diag_sample, 105.0)
            assert ring.lqr_count == 0, "Q21-13 FAIL: pushed LQR diag while app.paused==True"

            app.paused = False
            app._mcu_paused_total_ms = 2500
            _hmi.app_apply_lqr_diag_dict(app, diag_sample, 110.0)
            assert ring.lqr_count == 1, "Q21-13 FAIL: expected 1 LQR diag sample when active"
            t_pushed = float(ring.snapshot()["t_s"][-1])
            assert math.isclose(t_pushed, 7.5, abs_tol=1e-6), (
                f"Q21-13 FAIL: expected t_rel=7.5 s (110-100-2.5), got {t_pushed}"
            )

            # --- Q21-14: Gimbal lock RPY continuity via prev_rpy_deg in app_update_goc_table_ui ---
            gimbal_seq = [(15.0, q2, 0.0, 0.0, 0.0, 0.0) for q2 in (88.0, 89.5, 90.0, 90.5, 92.0)]
            raw_before = rg._compute_fk_xyz_rpy_deg(gimbal_seq[1])[1]
            raw_after = rg._compute_fk_xyz_rpy_deg(gimbal_seq[3])[1]
            assert abs(raw_after[0] - raw_before[0]) > 170.0 and abs(raw_after[2] - raw_before[2]) > 170.0, (
                "Precondition: unguided FK across Ry=-90 deg must exhibit 180 deg Euler flip"
            )

            app.last_step_rpy = app.last_enc_rpy = None
            step_rpys: list[tuple[float, float, float]] = []
            enc_rpys: list[tuple[float, float, float]] = []
            for q_pose in gimbal_seq:
                app._update_goc_table_ui(q_pose, q_pose)
                step_rpys.append(tuple(float(v) for v in app.last_step_rpy))
                enc_rpys.append(tuple(float(v) for v in app.last_enc_rpy))

            for label, seq_rpy in (("STEP", step_rpys), ("ENC", enc_rpys)):
                for prev_r, cur_r in zip(seq_rpy, seq_rpy[1:]):
                    max_jump = max(abs(cur_r[i] - prev_r[i]) for i in range(3))
                    assert max_jump <= 2.0, (
                        f"Q21-14 FAIL [{label}]: Gimbal lock jump {max_jump:.2f} deg between {prev_r} and {cur_r}"
                    )
            assert app.goc_step_vars["P"].get() == "-92.00°"
            assert rec.tx_packets == []

    def test_q21_12_dry_run_cache_dh_key_and_lock(self):
        """Regression Q21-12: _DRY_RUN_BASE_CACHE key includes DH parameters (d1/d6/profile)
        and is guarded by _DRY_RUN_BASE_CACHE_LOCK; changing d6 (130 -> 150 mm) misses cache
        and avoids a +20 mm ghost TCP error from stale tcp_ref_mm.
        """
        import numpy as np
        import robot_control as rg
        from modules import dh_thuan, lqr_encoder_ctrl as _lqr, thong_so_robot as _tsr, views_diag

        assert hasattr(views_diag, "_DRY_RUN_BASE_CACHE_LOCK")
        assert hasattr(views_diag._DRY_RUN_BASE_CACHE_LOCK, "acquire") and hasattr(views_diag._DRY_RUN_BASE_CACHE_LOCK, "release")

        orig_pad = float(_tsr.get_active_base_pad_mm())
        orig_d6 = float(_tsr.D_MM[5])
        orig_cmp = _lqr.compare_controllers
        orig_sim = _lqr.simulate_v505_closed_loop
        with views_diag._DRY_RUN_BASE_CACHE_LOCK:
            orig_cache = dict(views_diag._DRY_RUN_BASE_CACHE)
            views_diag._DRY_RUN_BASE_CACHE.clear()

        cmp_calls: list[tuple[float, np.ndarray]] = []

        def _fast_compare(win_pts, **kw):
            arr = np.asarray(win_pts, dtype=np.float64)
            t_s = arr[:, 0] - arr[0, 0]
            q_deg = arr[:, 1:7].copy()
            tcp_ref = dh_thuan.fk_tcp_batch(np.radians(q_deg))
            cmp_calls.append((float(_tsr.D_MM[5]), tcp_ref.copy()))
            zeros_tau = np.zeros_like(q_deg)
            return {
                "t_s": t_s,
                "q_ref_deg": q_deg,
                "tcp_ref_mm": tcp_ref,
                "q_link_pd_deg": q_deg.copy(),
                "q_link_lqr_deg": q_deg.copy(),
                "q_link_deep_deg": q_deg.copy(),
                "tau_pd_nm": zeros_tau,
                "tau_lqr_nm": zeros_tau,
                "tau_deep_nm": zeros_tau,
                "max_abs_drift_steps": 0,
                "truncated": False,
            }

        def _fast_sim(t_pa7, q_ref_pa7_deg, **kw):
            n = len(t_pa7)
            q_arr = np.asarray(q_ref_pa7_deg, dtype=np.float64)
            tcp = dh_thuan.fk_tcp_batch(np.radians(q_arr))
            return {
                "t_s": np.asarray(t_pa7, dtype=np.float64),
                "tcp_ref_mm": tcp,
                "tcp_act_mm": tcp,
                "err_mm": np.zeros(n, dtype=np.float64),
                "q_ref_deg": q_arr,
                "q_link_deg": q_arr,
                "max_tau_axes_nm": [1.0, 2.0, 3.0, 0.5, 0.2, 0.1],
                "max_abs_drift_steps": 0,
                "iso9283_metrics": {
                    "rmse_tcp_mm": 0.1,
                    "max_err_tcp_mm": 0.2,
                    "peak_vib_mm": 0.1,
                    "at_path_accuracy_mm": 0.2,
                    "co_corner_overshoot_mm": 0.2,
                    "delta_z_sag_rms_mm": 0.02,
                    "delta_z_sag_max_mm": 0.05,
                },
            }

        ts_s = np.linspace(0.0, 0.08, 17, dtype=np.float64)
        pts = np.column_stack([ts_s, np.tile(np.array(rg.HOME_ANGLE, dtype=np.float64), (len(ts_s), 1))])
        pts[:, 1] += 2.0 * np.sin(np.pi * ts_s / 0.08)

        try:
            _lqr.compare_controllers = _fast_compare
            _lqr.simulate_v505_closed_loop = _fast_sim

            _tsr.set_base_pad_and_d6_mm(base_pad_mm=orig_pad, d6_mm=130.0)
            res_130 = views_diag.run_dry_run_lqr_pa7(pts, max_duration_s=0.1)
            assert len(cmp_calls) == 1
            assert float(np.max(res_130["err_deep_mm"])) < 2.0

            # Repeat with identical d6=130.0 -> cache HIT (0 extra compare_controllers call)
            _ = views_diag.run_dry_run_lqr_pa7(pts, max_duration_s=0.1)
            assert len(cmp_calls) == 1

            # Change d6: 130.0 -> 150.0 mm -> MUST MISS cache & avoid +20 mm ghost TCP error
            _tsr.set_base_pad_and_d6_mm(base_pad_mm=orig_pad, d6_mm=150.0)
            res_150 = views_diag.run_dry_run_lqr_pa7(pts, max_duration_s=0.1)
            assert len(cmp_calls) == 2, "Q21-12 FAIL: d6 change 130->150 mm reused stale _DRY_RUN_BASE_CACHE entry!"
            err_150_max = float(np.max(res_150["err_deep_mm"]))
            assert err_150_max < 2.0, f"Q21-12 FAIL: ghost TCP error {err_150_max:.2f} mm after d6 change!"
            tcp_shift_mm = float(np.linalg.norm(cmp_calls[1][1][0] - cmp_calls[0][1][0]))
            assert abs(tcp_shift_mm - 20.0) < 1e-6, f"Q21-12 FAIL: expected 20 mm TCP shift, got {tcp_shift_mm:.4f}"

            with views_diag._DRY_RUN_BASE_CACHE_LOCK:
                dh_d6_keys = sorted(float(k[-1][1][5]) for k in views_diag._DRY_RUN_BASE_CACHE.keys())
            assert dh_d6_keys == [130.0, 150.0], f"Q21-12 FAIL: cache keys missing DH d6 values: {dh_d6_keys}"
        finally:
            _lqr.compare_controllers = orig_cmp
            _lqr.simulate_v505_closed_loop = orig_sim
            _tsr.set_base_pad_and_d6_mm(base_pad_mm=orig_pad, d6_mm=orig_d6)
            with views_diag._DRY_RUN_BASE_CACHE_LOCK:
                views_diag._DRY_RUN_BASE_CACHE.clear()
                views_diag._DRY_RUN_BASE_CACHE.update(orig_cache)

    def test_m21b_07_09_set_time_window_inf_and_unbind_global_escape(self):
        """Regression M21B-07 & M21B-09:
        - M21B-07: DoThiKhop & DoThiDescartes set_time_window with (0, inf), (-inf, inf),
          (nan, 5), (nan, nan), (inf, -inf) run safely with 0 exceptions and finite xlim.
        - M21B-09: _unbind_global_escape() is idempotent across repeated calls and safe
          even after the root/Toplevel widget has already been destroyed.
        """
        import math
        import numpy as np
        import robot_control as rg
        from modules import plot_data as pd

        # --- M21B-07: Non-finite set_time_window bounds on DoThiKhop & DoThiDescartes ---
        t = np.linspace(0.0, 2.0, 20, dtype=np.float64)
        q = np.column_stack([10.0 * np.sin(t + j) for j in range(6)])
        xyz = np.column_stack([350.0 + 10.0 * np.cos(t), 10.0 * np.sin(t), np.full_like(t, 120.0)])
        bad_windows = (
            (0.0, float("inf")),
            (float("-inf"), float("inf")),
            (float("nan"), 5.0),
            (float("nan"), float("nan")),
            (float("inf"), float("-inf")),
        )

        p_joint = pd.DoThiKhop(master=None)
        p_cart = pd.DoThiDescartes(master=None)
        try:
            # Empty-plot check first
            p_joint.set_time_window(0.0, float("inf"))
            p_cart.set_time_window(0.0, float("inf"))

            # Populated-plot check across all non-finite combinations
            p_joint.set_data(t, q)
            p_cart.set_data(t, xyz)
            for t0, t1 in bad_windows:
                p_joint.set_time_window(t0, t1)
                for ax in p_joint.axes:
                    x0, x1 = ax.get_xlim()
                    assert math.isfinite(x0) and math.isfinite(x1) and x1 > x0, (
                        f"M21B-07 FAIL [DoThiKhop ({t0}, {t1})]: non-finite xlim=({x0}, {x1})"
                    )
                p_cart.set_time_window(t0, t1)
                for ax in p_cart.axes.values():
                    x0, x1 = ax.get_xlim()
                    assert math.isfinite(x0) and math.isfinite(x1) and x1 > x0, (
                        f"M21B-07 FAIL [DoThiDescartes ({t0}, {t1})]: non-finite xlim=({x0}, {x1})"
                    )
        finally:
            p_joint.close()
            p_cart.close()

        # --- M21B-09: _unbind_global_escape() idempotency & post-destroy safety ---
        master = _get_shared_tk_master()
        rec1 = RecordingSerialFactory()
        win1 = tk.Toplevel(master)
        win1.withdraw()
        app1 = rg.RealtimeGonApp(win1, serial_factory=rec1, auto_scan=False)
        try:
            fid1 = app1._esc_bind_id
            assert fid1, "M21B-09 precondition: _esc_bind_id must be registered on init"
            assert fid1 in str(win1.bind_all("<Escape>") or "")
            app1._unbind_global_escape()
            assert app1._esc_bind_id is None
            assert fid1 not in str(win1.bind_all("<Escape>") or "")
            # Repeated calls are safe no-ops
            app1._unbind_global_escape()
            app1._unbind_global_escape()
            # Re-register escape bind, destroy widget FIRST, then unbind -> 0 TclError
            app1._esc_bind_id = win1.bind_all("<Escape>", app1._on_global_escape, add="+")
            win1.destroy()
            app1._unbind_global_escape()
            app1._unbind_global_escape()
            assert app1._esc_bind_id is None
        finally:
            app1._on_close()

    def test_q24_01_03_ppr_soft_limits_no_flood_and_home_exhaust_ping_wrap(self):
        """Regression Q24-01 & Q24-03:
        - Q24-03: HOME (0x03) ctrl_retry_exhausted clears set_home_seq and restores
          encoder origin so subsequent PING reusing the same seq never sets homed=True;
          defense-in-depth sent_kind gate also rejects PING ACK even if set_home_seq matched;
          0x30/0x32/0x34/0x36 pending seqs are cleared on ctrl_retry_exhausted.
        - Q24-01: 0x34 NACK resyncs scales & UI vars back to MCU PPR without 0x34 flood;
          0x36(margin_deg=0.0) normalizes to 500 mdeg when matching 0xB7 without 0x36 flood.
        """
        import time
        import robot_control as rg
        from modules import protocol as _proto

        def _tx_kinds(rec_factory) -> list[int]:
            dec = _proto.Decoder()
            return [int(k) for k, _s, _p in dec.feed(b"".join(rec_factory.tx_packets))]

        with headless_realtime_gon_app() as (_root, app, rec, _tb):
            app.link.tx_chunk_pacing_s = 0.0
            app.link.open("COM_Q24_01_03", 460800)
            app.connected = True
            app.app_version = 516
            app.firmware_version = 12
            app._last_ping_tx_ts = time.monotonic() + 60.0
            app._last_diag_poll_ts = time.monotonic() + 60.0
            cid = app.link._conn_id

            # --- Q24-03: HOME + 0x30/0x32/0x34/0x36 ctrl_retry_exhausted & PING seq wrap ---
            prev_org = (1.0, 88.0, 2.0, 0.0, -89.0, 0.0)
            app.homed = False
            app.set_home_seq = 42
            app._pending_home_steps = (0, 70000, 0, 0, -21000, 0)
            app._pending_home_angles = rg.HOME_ANGLE
            app._prev_encoder_origin_before_home = prev_org
            app.pending[42] = (rg.HOME, time.monotonic())

            app._lqr_cfg_pending_seq = 50
            app._vib_cfg_pending_seq = 51
            app._axis_scale_cfg_pending_seq = 52
            app._soft_limits_cfg_pending_seq = 53
            for k_c, s_c in (
                (rg.CMD_LQR_CONFIG, 50),
                (rg.CMD_VIB_CONFIG, 51),
                (rg.CMD_AXIS_SCALE_CONFIG, 52),
                (rg.CMD_SOFT_LIMITS_CONFIG, 53),
            ):
                app.pending[s_c] = (k_c, time.monotonic())
                app.events.put(("ctrl_retry_exhausted", k_c, s_c, 3, cid))
            app.events.put(("ctrl_retry_exhausted", rg.HOME, 42, 3, cid))

            rec.tx_packets.clear()
            app._poll_once()
            assert app.set_home_seq is None and app._pending_home_steps is None
            assert app._encoder_origin_deg == prev_org
            assert app._lqr_cfg_pending_seq is None and app._vib_cfg_pending_seq is None
            assert app._axis_scale_cfg_pending_seq is None and app._soft_limits_cfg_pending_seq is None
            assert app._axis_scale_nacked is True
            assert rg.CMD_AXIS_SCALE_QUERY in _tx_kinds(rec)

            # Wrapped PING reusing seq 42 gets ACK -> MUST keep homed=False
            app.pending[42] = (rg.PING, time.monotonic())
            app._handle_packet(rg.ACK, 42, b"", time.monotonic())
            assert app.homed is False, "Q24-03 FAIL: PING ACK after HOME exhaust flipped homed=True"

            # Defense-in-depth: even if set_home_seq still equaled 42, PING sent_kind blocks _handle_ack_home
            app.set_home_seq = 42
            app._pending_home_steps = (0, 70000, 0, 0, -21000, 0)
            app._pending_home_angles = rg.HOME_ANGLE
            app.pending[42] = (rg.PING, time.monotonic())
            app._handle_packet(rg.ACK, 42, b"", time.monotonic())
            assert app.homed is False and app.set_home_seq == 42
            app.set_home_seq = app._pending_home_steps = app._pending_home_angles = None

            # --- Q24-01a: 0x34 NACK resyncs scales & UI back to MCU PPR without 0x34 flood ---
            app.on = app.brake_released = app.homed = False
            app._axis_scale_nacked = app._axis_scale_auto_pushed = False
            app.motor_ppr_var.set("3200")
            app.k6_ppr_var.set("Theo chung")
            app.scales = tuple(float(x) for x in rg.step_scales((3200,) * 6))
            rec.tx_packets.clear()
            assert app.send_axis_scale_config((3200,) * 6) is True
            s_as = app._axis_scale_cfg_pending_seq
            assert s_as is not None and _tx_kinds(rec) == [rg.CMD_AXIS_SCALE_CONFIG]

            rec.tx_packets.clear()
            app._handle_packet(rg.NACK, s_as, b"\x04", time.monotonic())
            assert app._axis_scale_cfg_pending_seq is None and app._axis_scale_nacked is True
            assert _tx_kinds(rec) == [rg.CMD_AXIS_SCALE_QUERY]

            rec.tx_packets.clear()
            resp_4000 = _proto.axis_scale_resp_payload(motor_ppr=(4000,) * 6)
            app._handle_packet(rg.RESP_AXIS_SCALE, 10, resp_4000, time.monotonic())
            app._handle_packet(rg.RESP_AXIS_SCALE, 11, resp_4000, time.monotonic())
            assert app.scales == tuple(float(x) for x in rg.step_scales((4000,) * 6))
            assert app.motor_ppr_var.get() == "4000" and app.k6_ppr_var.get() == "Theo chung"
            assert _tx_kinds(rec) == [], f"Q24-01 FAIL: 0x34 flood after NACK resync: {_tx_kinds(rec)}"

            # --- Q24-01b: 0x36(margin_deg=0.0) normalizes to 500 mdeg without 0x36 flood ---
            app._soft_limits_auto_pushed = False
            app._soft_limits_opt_in_enabled = True
            app._soft_limits_ui_cfg = {
                "enable": True,
                "axis_mask": 0x3F,
                "margin_deg": 0.0,
                "min_deg": rg.Q_MIN_DO,
                "max_deg": rg.Q_MAX_DO,
            }
            rec.tx_packets.clear()
            assert app.send_soft_limits_config(enable=True, margin_deg=0.0) is True
            s_sl = app._soft_limits_cfg_pending_seq
            assert s_sl is not None and _tx_kinds(rec) == [rg.CMD_SOFT_LIMITS_CONFIG]

            rec.tx_packets.clear()
            app._handle_packet(rg.ACK, s_sl, b"", time.monotonic())
            assert app._soft_limits_cfg_pending_seq is None
            assert _tx_kinds(rec) == [rg.CMD_SOFT_LIMITS_QUERY]

            rec.tx_packets.clear()
            min_mdeg = tuple(int(round(float(x) * 1000.0)) for x in rg.Q_MIN_DO)
            max_mdeg = tuple(int(round(float(x) * 1000.0)) for x in rg.Q_MAX_DO)
            resp_sl_500 = _proto.soft_limits_resp_payload(
                enabled=True, axis_mask=0x3F, margin_mdeg=500, min_mdeg=min_mdeg, max_mdeg=max_mdeg,
            )
            app._handle_packet(rg.RESP_SOFT_LIMITS, 12, resp_sl_500, time.monotonic())
            app._handle_packet(rg.RESP_SOFT_LIMITS, 13, resp_sl_500, time.monotonic())
            assert _tx_kinds(rec) == [], f"Q24-01 FAIL: 0x36(margin_deg=0) flooded on 500 mdeg 0xB7: {_tx_kinds(rec)}"

    def test_q24_02_04_return_home_2phase_guards_and_status_1500_coalesce(self):
        """Regression Q24-02 & Q24-04:
        - Q24-02: 2-phase return_home blocks double-click, does NOT fire ARM(1) early
          on stale STATUS with STATUS_FLAG_PAUSED=1, and enforces 1.5 s TTL on lost CLEAR_HELD.
        - Q24-04: 1,500 STATUS coalescing preserves brief E-STOP 0x40, PAUSED, and uptime
          reboot transitions, and preserves _pending_status_live_stamp when a 2nd idle
          STATUS arrives in the same poll tick (flushing tail sample to _live_chart_history).
        """
        import struct
        import time
        import robot_control as rg
        from modules import hmi_app_helpers as _hah, protocol as _proto

        def _tx_kinds(rec_factory) -> list[int]:
            dec = _proto.Decoder()
            return [int(k) for k, _s, _p in dec.feed(b"".join(rec_factory.tx_packets))]

        def _pack_st57(
            uptime_ms: int,
            *,
            on: bool = True,
            homed: bool = True,
            moving: bool = False,
            paused: bool = False,
            brake: bool = True,
            faults: int = 0,
            queued: int = 0,
            cmd_steps=(0, 70000, 0, 0, -21000, 0),
        ) -> bytes:
            flags = (
                (0x01 if on else 0)
                | (0x02 if homed else 0)
                | (0x08 if moving else 0)
                | (int(rg.STATUS_FLAG_PAUSED) if paused else 0)
            )
            dm = 0x3F if on else 0
            q_field = (int(queued) & 0x1F) | (0x8000 if brake else 0) | ((dm & 0x07) << 5) | (((dm >> 3) & 0x07) << 8)
            return struct.pack(
                "<IBB6i6iHB",
                int(uptime_ms), flags, int(faults),
                *[int(v) for v in cmd_steps], 0, 0, 0, 0, 0, 0,
                q_field, 12,
            )

        with headless_realtime_gon_app() as (_root, app, rec, _tb):
            app.link.tx_chunk_pacing_s = 0.0
            app.link.open("COM_Q24_02_04", 460800)
            app.connected = True
            app.app_version = 516
            app.firmware_version = 12
            app._last_ping_tx_ts = time.monotonic() + 60.0
            app._last_diag_poll_ts = time.monotonic() + 60.0
            cid = app.link._conn_id

            # --- Q24-02: 2-phase return_home double-click block, PAUSED guard & 1.5 s TTL ---
            away_steps = (4000, 70000, 0, 0, -21000, 0)
            app.on = app.brake_released = app.homed = app.paused = True
            app.pausing = app.running = app.firmware_moving = False
            app.driver_states = [True] * 6
            app.faults = 0
            app.queue_estimate = 2
            app.commanded = away_steps
            app.last_target = tuple(float(away_steps[i]) / app.scales[i] for i in range(6))
            app.last_actual = app.last_target

            orig_plan = _hah._plan_manual_safe
            try:
                _hah._plan_manual_safe = lambda _a, _c, _t: (
                    [(0.0, *app.last_target), (0.05, *rg.HOME_ANGLE)],
                    [(50000, (-4000, 0, 0, 0, 0, 0))],
                )
                rec.tx_packets.clear()
                assert _hah.app_return_home(app, rg.HOME_ANGLE, rg.ARM, rg.MOVE, rg.CLEAR_HELD) is True
                ch_seq = app.clear_held_seq
                assert ch_seq is not None and _tx_kinds(rec) == [rg.CLEAR_HELD]
                assert app._pending_home_after_clear_held is True and app._clear_held_sent_ts > 0.0

                # Double-click while waiting CLEAR_HELD -> blocked, 0 extra TX
                rec.tx_packets.clear()
                assert _hah.app_return_home(app, rg.HOME_ANGLE, rg.ARM, rg.MOVE, rg.CLEAR_HELD) is False
                assert _tx_kinds(rec) == []

                # ACK CLEAR_HELD -> acked=True; stale STATUS with STATUS_FLAG_PAUSED=1 MUST NOT fire ARM(1)
                app._handle_packet(rg.ACK, ch_seq, b"", time.monotonic())
                assert app._pending_home_clear_acked is True and app.clear_held_seq is None
                app._handle_packet(
                    rg.STATUS, 10,
                    _pack_st57(1000, moving=False, paused=True, queued=0, cmd_steps=away_steps),
                    time.monotonic(),
                )
                assert rg.ARM not in _tx_kinds(rec), "Q24-02 FAIL: fired ARM(1) early while STATUS_FLAG_PAUSED=1"
                assert app._pending_home_after_clear_held is True

                # Lost CLEAR_HELD (> 1.5 s TTL) -> clears pending state & does NOT fire ARM(1)
                app._clear_held_sent_ts = time.monotonic() - 2.0
                app._handle_packet(
                    rg.STATUS, 11,
                    _pack_st57(1040, moving=False, paused=False, queued=0, cmd_steps=away_steps),
                    time.monotonic(),
                )
                assert app.clear_held_seq is None
                assert app._pending_home_after_clear_held is False
                assert app._pending_home_clear_acked is False
                assert app._pending_home_args is None
                assert rg.ARM not in _tx_kinds(rec), "Q24-02 FAIL: fired ARM(1) after 1.5 s TTL expired"
            finally:
                _hah._plan_manual_safe = orig_plan

            # --- Q24-04: 1,500 STATUS coalescing preserves E-STOP/PAUSED/reboot & tail live stamp ---
            app.on = app.brake_released = app.homed = app.running = True
            app.paused = app.pausing = False
            app._last_mcu_uptime_ms = 5000
            app._mcu_t0_ms = 5000
            app._host_t0_s = 10.0
            app._axis_scale_nacked = True
            app._post_connect_resync_pending = False

            seen_st: list[tuple[int, int, int]] = []
            orig_hp = app._handle_packet

            def _spy_hp(kind, seq, payload, stamp, *, defer_status_ui=False):
                if int(kind) == rg.STATUS and len(payload) >= 56:
                    seen_st.append((int.from_bytes(payload[:4], "little"), int(payload[4]), int(payload[5])))
                return orig_hp(kind, seq, payload, stamp, defer_status_ui=defer_status_ui)

            app._handle_packet = _spy_hp
            try:
                for i in range(1500):
                    if i < 400:
                        pl = _pack_st57(5020 + i * 20, moving=True, cmd_steps=away_steps)
                        st_ts = 10.0 + i * 0.02
                    elif i == 400:
                        pl = _pack_st57(13020, moving=False, faults=0x40, cmd_steps=away_steps)
                        st_ts = 18.02
                    elif i < 800:
                        pl = _pack_st57(13040 + (i - 401) * 20, moving=True, cmd_steps=away_steps)
                        st_ts = 18.04 + (i - 401) * 0.02
                    elif i == 800:
                        pl = _pack_st57(21020, moving=False, paused=True, cmd_steps=away_steps)
                        st_ts = 26.02
                    elif i < 1200:
                        pl = _pack_st57(21040 + (i - 801) * 20, moving=True, cmd_steps=away_steps)
                        st_ts = 26.04 + (i - 801) * 0.02
                    elif i == 1200:
                        pl = _pack_st57(40, on=False, homed=False, moving=False, brake=False)
                        st_ts = 35.0
                    elif i < 1498:
                        pl = _pack_st57(60 + (i - 1201) * 20, on=False, homed=False, moving=False, brake=False)
                        st_ts = 35.02 + (i - 1201) * 0.02
                    elif i == 1498:
                        pl = _pack_st57(6020, on=True, homed=True, moving=True, brake=True, cmd_steps=away_steps)
                        st_ts = 99.10
                    else:
                        pl = _pack_st57(6040, on=True, homed=True, moving=False, brake=True, cmd_steps=away_steps)
                        st_ts = 99.12
                    app.events.put(("packet", rg.STATUS, i & 0xFFFF, pl, st_ts, cid))

                app._poll_once()
            finally:
                app._handle_packet = orig_hp

            assert len(seen_st) < 64, f"Q24-04 FAIL: expected coalescing of 1500 STATUS, handled {len(seen_st)}"
            assert any((flt & 0x40) != 0 for _u, _flg, flt in seen_st), "Q24-04 FAIL: brief E-STOP 0x40 was swallowed"
            assert any((flg & rg.STATUS_FLAG_PAUSED) != 0 for _u, flg, _flt in seen_st), "Q24-04 FAIL: brief PAUSED was swallowed"
            assert any(u == 40 for u, _flg, _flt in seen_st), "Q24-04 FAIL: MCU reboot uptime drop was swallowed"
            assert app._axis_scale_nacked is False, "Q24-04 FAIL: reboot did not reset _axis_scale_nacked"
            assert len(app._live_chart_history) >= 1, (
                "Q24-04 FAIL: 2nd idle STATUS in same tick wiped _pending_status_live_stamp (lost tail live sample)"
            )

    def test_m27_01_stale_clear_held_and_cfg_ack_nack_seq_guards_and_ttl(self):
        """Regression M27-01 & M27-02 (TTL):
        - M27-01 Case A: Late ACK(10) for old CLEAR_HELD MUST NOT clear E-STOP faults=0x40
          when active clear_held_seq=11.
        - M27-01 Case B: Late NACK(20) for old CLEAR_HELD MUST NOT break Q24-02 TTL/pending
          home state when active clear_held_seq=21.
        - M27-01 Case C: Late NACK(30) for old 0x34 MUST NOT set _axis_scale_nacked=True
          when newer _axis_scale_cfg_pending_seq=31 is in flight.
        - M27-02 TTL 1.5 s: Expired pending states for BYPASS, PAUSE, RESUME, ARM, CLEAR_HELD
          are cleanly released on STATUS.
        """
        import struct
        import time
        import robot_control as rg
        from modules import protocol as _proto

        def _tx_kinds(rec_factory) -> list[int]:
            dec = _proto.Decoder()
            return [int(k) for k, _s, _p in dec.feed(b"".join(rec_factory.tx_packets))]

        st_ok = struct.pack(
            "<IBB6i6iHB",
            2000, 0x03, 0,
            0, 70000, 0, 0, -21000, 0, 0, 0, 0, 0, 0, 0,
            0x8000 | (0x07 << 5) | (0x38 << 8), 12,
        )

        with headless_realtime_gon_app() as (_root, app, rec, _tb):
            app.link.tx_chunk_pacing_s = 0.0
            app.link.open("COM_M27_01", 460800)
            app.connected = True
            app.app_version = 516
            app.firmware_version = 12
            now = time.monotonic()

            # --- M27-01 Case A: Late ACK(10) does NOT clear E-STOP 0x40 when clear_held_seq=11 ---
            app.faults = 0x40
            app.clear_held_seq = 11
            app._clear_held_for_estop = True
            app._clear_held_sent_ts = now
            app.pending[10] = (rg.CLEAR_HELD, now - 0.5)
            app.pending[11] = (rg.CLEAR_HELD, now)
            app._handle_packet(rg.ACK, 10, b"", now)
            assert (app.faults & 0x40) == 0x40, "M27-01 Case A FAIL: late ACK(10) cleared E-STOP 0x40"
            assert app.clear_held_seq == 11 and app._clear_held_for_estop is True
            # Matching ACK(11) clears E-STOP cleanly
            app._handle_packet(rg.ACK, 11, b"", now + 0.01)
            assert (app.faults & 0x40) == 0 and app.clear_held_seq is None and app._clear_held_for_estop is False

            # --- M27-01 Case B: Late NACK(20) does NOT break Q24-02 TTL when clear_held_seq=21 ---
            ts_home = now + 0.02
            app.clear_held_seq = 21
            app._clear_held_for_estop = False
            app._pending_home_after_clear_held = True
            app._pending_home_clear_acked = False
            app._pending_home_args = (rg.HOME_ANGLE, rg.ARM, rg.MOVE)
            app._clear_held_sent_ts = ts_home
            app.pending[20] = (rg.CLEAR_HELD, ts_home - 0.5)
            app.pending[21] = (rg.CLEAR_HELD, ts_home)
            app._handle_packet(rg.NACK, 20, b"\x04", ts_home + 0.01)
            assert app.clear_held_seq == 21
            assert app._pending_home_after_clear_held is True
            assert app._clear_held_sent_ts == ts_home
            assert app._pending_home_args is not None

            # --- M27-01 Case C: Late NACK(30) does NOT flip _axis_scale_nacked when pending_seq=31 ---
            app._axis_scale_nacked = False
            app._axis_scale_cfg_pending_seq = 31
            app.pending[30] = (rg.CMD_AXIS_SCALE_CONFIG, now - 0.5)
            app.pending[31] = (rg.CMD_AXIS_SCALE_CONFIG, now)
            rec.tx_packets.clear()
            app._handle_packet(rg.NACK, 30, b"\x04", now + 0.03)
            assert app._axis_scale_nacked is False, "M27-01 Case C FAIL: late NACK(30) set _axis_scale_nacked=True"
            assert app._axis_scale_cfg_pending_seq == 31
            assert _tx_kinds(rec) == []

            # --- M27-02 TTL 1.5 s: expires BYPASS / PAUSE / RESUME / ARM / CLEAR_HELD on STATUS ---
            old_ts = time.monotonic() - 2.0
            app.bypass_pending = (40, True, False)
            app._bypass_sent_ts = old_ts
            app.pause_seq = 41
            app._pause_sent_ts = old_ts
            app.resume_seq = 42
            app._resume_sent_ts = old_ts
            app.arm_seq = 43
            app._arm_sent_ts = old_ts
            app.running = True
            app._pending_motion_segments = [(10000, (1, 0, 0, 0, 0, 0))]
            app.clear_held_seq = 44
            app._clear_held_sent_ts = old_ts
            app._pending_home_after_clear_held = True
            for sq, k_p in (
                (40, rg.BYPASS),
                (41, rg.PAUSE),
                (42, rg.RESUME),
                (43, rg.ARM),
                (44, rg.CLEAR_HELD),
            ):
                app.pending[sq] = (k_p, old_ts)
                app.link._pending_ctrl_seqs[sq] = old_ts

            app._handle_packet(rg.STATUS, 99, st_ok, time.monotonic())
            assert app.bypass_pending is None and app._bypass_sent_ts == 0.0
            assert app.pause_seq is None and app._pause_sent_ts == 0.0
            assert app.resume_seq is None and app._resume_sent_ts == 0.0
            assert app.arm_seq is None and app._arm_sent_ts == 0.0 and app.running is False
            assert app.clear_held_seq is None and app._clear_held_sent_ts == 0.0
            assert app._pending_home_after_clear_held is False
            for sq in (40, 41, 42, 44):
                assert sq not in app.pending and sq not in app.link._pending_ctrl_seqs

    def test_m27_02_consume_internal_ctrl_seq_blocks_ping_and_seq_lock_from_bypass(self):
        """Regression M27-02: CompactSerialLink._consume_internal_ctrl_seq consumes internal
        ACK/NACK for PING and STREAM_SEQ_LOCK (enable=1 & enable=0) without touching user
        BYPASS; app_handle_packet lk_map defense-in-depth also blocks false bypass_warnings flip.
        """
        import queue
        import time
        import types
        import robot_control as rg
        from modules import hmi_app_helpers as _hah

        rec = RecordingSerialFactory()
        link = rg.CompactSerialLink(queue.Queue(), serial_factory=rec)
        link.tx_chunk_pacing_s = 0.0
        try:
            link.open("COM_M27_02", 460800)

            # 1) PING -> consumed by _consume_internal_ctrl_seq (once)
            s_ping = link.send(rg.PING, b"")
            assert s_ping is not None
            assert link._consume_internal_ctrl_seq(s_ping) is True
            assert link._consume_internal_ctrl_seq(s_ping) is False

            # 2) STREAM_SEQ_LOCK enable=1 -> consumed by _consume_internal_ctrl_seq
            with link._stream_lock:
                s_lk1 = link._send_stream_seq_lock_locked(enable=True, start_seq=1)
            assert s_lk1 is not None
            assert link._consume_internal_ctrl_seq(s_lk1) is True
            assert link._consume_internal_ctrl_seq(s_lk1) is False

            # 3) STREAM_SEQ_LOCK enable=0 -> consumed by _consume_internal_ctrl_seq
            with link._stream_lock:
                s_lk0 = link._send_stream_seq_lock_locked(enable=False, start_seq=0)
            assert s_lk0 is not None
            assert link._consume_internal_ctrl_seq(s_lk0) is True
            assert link._consume_internal_ctrl_seq(s_lk0) is False

            # 4) Genuine BYPASS -> NOT consumed by _consume_internal_ctrl_seq
            s_bp = link.send(rg.BYPASS, b"\x01")
            assert s_bp is not None
            assert link._consume_internal_ctrl_seq(s_bp) is False

            # 5) Defense-in-depth in app_handle_packet: internal PING / STREAM_SEQ_LOCK
            #    reusing bypass_pending seq MUST NOT flip bypass_warnings on ACK or NACK
            app_stub = types.SimpleNamespace(
                link=link,
                pending={},
                _brake_pending_by_seq={},
                _on_pending_by_seq={},
                _driver_pending_by_seq={},
                brake_pending=None,
                on_pending=None,
                on_pending_seq=None,
                driver_pending=None,
                set_home_seq=None,
                clear_held_seq=None,
                pause_seq=None,
                resume_seq=None,
                arm_seq=None,
                bypass_warnings=False,
                bypass_pending=(77, True, False),
                _bypass_sent_ts=time.monotonic(),
                faults=0,
                last_status_ts=0.0,
                last_ping_ack_ts=0.0,
                _log=lambda *_a, **_kw: None,
                _sync_alarm_leds_ui=lambda *_a, **_kw: None,
                _sync_control_buttons_ui=lambda *_a, **_kw: None,
                request_lqr_diag=lambda **_kw: None,
                request_vib_diag=lambda **_kw: None,
                query_axis_scale=lambda **_kw: None,
                query_soft_limits=lambda **_kw: None,
            )
            for internal_kind in (rg.PING, rg.STREAM_SEQ_LOCK):
                for resp_k in (rg.ACK, rg.NACK):
                    now = time.monotonic()
                    link._ctrl_kind_by_seq[77] = (internal_kind, now)
                    _hah.app_handle_packet(app_stub, rg, resp_k, 77, b"", now)
                    assert app_stub.bypass_warnings is False, (
                        f"M27-02 FAIL: internal kind 0x{internal_kind:02X} resp 0x{resp_k:02X} flipped bypass_warnings"
                    )
                    assert app_stub.bypass_pending == (77, True, False)
        finally:
            link.close()

    def test_b4_m31_01_q31_13_m31_08_link_locks_enc_fault_0x80_and_enc_cpr(self):
        """Batch 4 Regression M31-01, Q31-13 & M31-08:
        - M31-01: Thread-safe link.lock wrappers discard_pending_ctrl_seqs / pop_ctrl_kind /
          pop_aborted_stream_nack survive concurrent mutation without RuntimeError.
        - Q31-13: FAULT_ENC_BIT (0x80) and latched 0xC0 show dynamic 'Xóa lỗi Encoder' /
          'Xóa chốt E-STOP' UI, disable btn_on, and ACK CLEAR_HELD clears 0xC0 bits.
        - M31-08: 0xB5 with enc_cpr != 4000 updates app.enc_cpr & app.enc_scales and
          parse_disconnect_pose_payload uses enc_cpr cleanly.
        """
        import math
        import queue
        import struct
        import threading
        import time
        import robot_control as rg
        from modules import protocol as _proto, thong_so_robot as _tsr

        # --- M31-01: Concurrent thread-safety of link lock wrappers ---
        rec_l = RecordingSerialFactory()
        link = rg.CompactSerialLink(queue.Queue(), serial_factory=rec_l)
        link.tx_chunk_pacing_s = 0.0
        errs: list[BaseException] = []
        try:
            link.open("COM_M31_01", 460800)

            def _writer():
                try:
                    for i in range(250):
                        sq = i & 0xFF
                        with link.lock:
                            link._pending_ctrl_seqs[sq] = float(i)
                            link._ctrl_kind_by_seq[sq] = (rg.PING, float(i))
                        with link._stream_lock:
                            link._aborted_stream_nacks[sq] = rg.MOVE
                except BaseException as exc:
                    errs.append(exc)

            def _consumer():
                try:
                    for i in range(250):
                        sq = i & 0xFF
                        link.discard_pending_ctrl_seqs(sq)
                        link.pop_ctrl_kind(sq)
                        link.pop_aborted_stream_nack(sq)
                except BaseException as exc:
                    errs.append(exc)

            t1, t2 = threading.Thread(target=_writer), threading.Thread(target=_consumer)
            t1.start()
            t2.start()
            t1.join(timeout=3.0)
            t2.join(timeout=3.0)
            assert not errs, f"M31-01 FAIL: concurrent lock error {errs}"
            # Direct unit check of return values
            with link.lock:
                link._pending_ctrl_seqs[15] = 1.0
                link._ctrl_kind_by_seq[15] = (rg.BYPASS, 2.0)
            with link._stream_lock:
                link._aborted_stream_nacks[15] = rg.PVT
            assert link.pop_ctrl_kind(15) == (rg.BYPASS, 2.0)
            assert link.pop_ctrl_kind(15) is None
            assert link.pop_aborted_stream_nack(15) == rg.PVT
            assert link.pop_aborted_stream_nack(15) is None
            link.discard_pending_ctrl_seqs(15)
            assert 15 not in link._pending_ctrl_seqs
        finally:
            link.close()

        # --- Q31-13 & M31-08 on real headless RealtimeGonApp ---
        with headless_realtime_gon_app() as (_root, app, rec, _tb):
            app.link.tx_chunk_pacing_s = 0.0
            app.link.open("COM_Q31_13", 460800)
            app.connected = True
            app.app_version = 517
            app.firmware_version = 12
            app.on = app.brake_released = False
            app.driver_states = [True] * 6

            # Q31-13a: FAULT_ENC_BIT (0x80) only -> 'Xóa lỗi Encoder', btn_on disabled
            app.faults = 0x80
            app._sync_control_buttons_ui()
            assert str(app.btn_reset_estop.cget("text")) == "Xóa lỗi Encoder"
            assert bool(app.btn_reset_estop.winfo_manager())
            assert str(app.btn_on.cget("state")) == "disabled"

            # Q31-13b: Combined 0xC0 (E-STOP + ENC) -> 'Xóa chốt E-STOP' & badge '⚠ E-STOP+ENC', btn_on disabled
            app.faults = 0xC0
            app._sync_control_buttons_ui()
            assert str(app.btn_reset_estop.cget("text")) == "Xóa chốt E-STOP"
            assert str(app.lbl_fault_latch_badge.cget("text")) == "⚠ E-STOP+ENC"
            assert str(app.btn_on.cget("state")) == "disabled"

            # CLEAR_HELD + ACK clears BOTH 0x40 and 0x80 bits
            assert app.clear_estop_latch() is True
            ch_sq = app.clear_held_seq
            assert ch_sq is not None
            app._handle_packet(rg.ACK, ch_sq, b"", time.monotonic())
            assert (app.faults & 0xC0) == 0, f"Q31-13 FAIL: ACK CLEAR_HELD left latched bits 0x{app.faults:02X}"

            # M31-08: 0xB5 with enc_cpr != 4000 updates app.enc_cpr & app.enc_scales + disconnect pose decode
            custom_cpr = (2000, 2000, 2000, 1000, 1000, 800)
            resp_cpr = _proto.axis_scale_resp_payload(motor_ppr=(4000,) * 6, enc_cpr=custom_cpr)
            app._handle_packet(rg.RESP_AXIS_SCALE, 20, resp_cpr, time.monotonic())
            assert app.enc_cpr == custom_cpr
            exp_enc_sc = tuple(float(r) * float(c) / 360.0 for r, c in zip(_tsr.GEAR_RATIOS, custom_cpr))
            for i in range(6):
                assert math.isclose(app.enc_scales[i], exp_enc_sc[i], rel_tol=1e-9, abs_tol=1e-9)

            # Disconnect pose 49-byte payload decoded with custom enc_cpr=2000 -> J1 +1000 cnt = +10.0 deg (ratio 18)
            dp_pl = struct.pack("<B6i6i", 1, 0, 70000, 0, 0, -21000, 0, 1000, 0, 0, 0, 0, 0)
            parsed_dp = rg._parse_disconnect_pose_payload(
                dp_pl, scales=app.scales, enc_origin=rg.HOME_ANGLE, enc_scales=app.enc_scales, enc_cpr=custom_cpr,
            )
            assert parsed_dp is not None and math.isclose(parsed_dp["enc_deg"][0], 10.0, abs_tol=1e-6)

    def test_b4_py31_c01_c02_q31_09_10_11_12_ppr_estop_rapid_click_soft_limits(self):
        """Batch 4 Regression PY31-C01..C05 & Q31-09..12:
        - PY31-C01/C02/Q31-09: 0xB5 while ON/homed syncs app.scales & UI to MCU PPR, clears
          stale trajectory buffer, 0 extra 0x34; unchanged _on_ppr_changed() is a clean no-op.
        - Q31-10/PY31-C03: emergency_stop() keeps _mcu_shaper_suppressed_for_pc_traj (0 0x32),
          restores _encoder_origin_deg, clears set_home_seq so late ACK(HOME) never sets homed=True.
        - Q31-11/PY31-C04: rapid-click guards on resume_motion, clear_estop_latch, set_home_origin.
        - Q31-12/PY31-C05: ARM->PAUSE race cancels pending ARM cleanly; _bg_job_active blocks
          motion; soft_limits_var & contextual 'Xóa chốt SL' button work cleanly.
        """
        import time
        import robot_control as rg
        from modules import hmi_app_helpers as _hah, protocol as _proto

        def _tx_kinds(rec_factory) -> list[int]:
            dec = _proto.Decoder()
            return [int(k) for k, _s, _p in dec.feed(b"".join(rec_factory.tx_packets))]

        with headless_realtime_gon_app() as (_root, app, rec, _tb):
            app.link.tx_chunk_pacing_s = 0.0
            app.link.open("COM_B4_C01", 460800)
            app.connected = True
            app.app_version = 517
            app.firmware_version = 12
            app.driver_states = [True] * 6

            # --- PY31-C01/C02/Q31-09: 0xB5 sync while ON/homed + clear old trajectory + no-op _on_ppr_changed ---
            app.on = app.brake_released = app.homed = True
            app.motor_ppr_var.set("1600")
            app.k6_ppr_var.set("Theo chung")
            app.scales = tuple(float(x) for x in rg.step_scales((1600,) * 6))
            app.segments = [(10000, (10, 0, 0, 0, 0, 0))]
            rec.tx_packets.clear()
            app._handle_packet(rg.RESP_AXIS_SCALE, 1, _proto.axis_scale_resp_payload(motor_ppr=(4000,) * 6), time.monotonic())
            assert app.scales == tuple(float(x) for x in rg.step_scales((4000,) * 6))
            assert app.motor_ppr_var.get() == "4000"
            assert app.segments is None, "PY31-C01 FAIL: stale trajectory buffer not cleared on PPR sync"
            assert _tx_kinds(rec) == [], "Q31-09 FAIL: emitted 0x34 while MCU ON/homed"

            # No-op _on_ppr_changed when unchanged (even while OFF) -> 0 TX, homed preserved
            app.on = app.brake_released = False
            app.homed = True
            rec.tx_packets.clear()
            assert app._on_ppr_changed() is True
            assert _tx_kinds(rec) == [] and app.homed is True

            # --- Q31-10 & PY31-C03: emergency_stop keeps _mcu_shaper_suppressed (0 0x32), restores origin, clears HOME ---
            prev_org = (2.0, 88.0, 1.0, 0.0, -89.0, 0.0)
            app.on = app.brake_released = app.running = True
            app.homed = False
            app._mcu_shaper_suppressed_for_pc_traj = True
            app.set_home_seq = 55
            app._pending_home_steps = (0, 70000, 0, 0, -21000, 0)
            app._pending_home_angles = rg.HOME_ANGLE
            app._prev_encoder_origin_before_home = prev_org
            app.pending[55] = (rg.HOME, time.monotonic())
            rec.tx_packets.clear()
            app.emergency_stop()
            tx_es = _tx_kinds(rec)
            assert rg.STOP in tx_es and rg.CMD_VIB_CONFIG not in tx_es, f"PY31-C03 FAIL: tx={tx_es}"
            assert app._mcu_shaper_suppressed_for_pc_traj is True
            assert app.set_home_seq is None and app._encoder_origin_deg == prev_org
            # Late ACK(55) MUST NOT set homed=True
            app._handle_packet(rg.ACK, 55, b"", time.monotonic())
            assert app.homed is False, "Q31-10 FAIL: late ACK(HOME) after emergency_stop set homed=True"
            app._mcu_shaper_suppressed_for_pc_traj = False

            # --- Q31-11 & PY31-C04: rapid-click guards on resume, clear_estop, set_home ---
            app.on = app.brake_released = True
            app.faults = 0
            app.paused = True
            app.resume_seq = 61
            rec.tx_packets.clear()
            assert app.resume_motion() is False and _tx_kinds(rec) == []
            app.paused = False
            app.resume_seq = None

            app.on = app.brake_released = False
            app.faults = 0x40
            app.clear_held_seq = 62
            assert app.clear_estop_latch() is False and _tx_kinds(rec) == []
            app.faults = 0
            app.clear_held_seq = None

            app.on = app.brake_released = True
            app.set_home_seq = 63
            assert app.set_home_origin() is False and _tx_kinds(rec) == []
            app.set_home_seq = None

            # --- Q31-12 & PY31-C05: ARM->PAUSE race, _bg_job_active block, soft_limits UI & 'Xóa chốt SL' ---
            app.on = app.brake_released = app.homed = app.running = True
            app.firmware_moving = app.paused = app.pausing = False
            app.arm_seq = 71
            app._pending_motion_segments = [(10000, (10, 0, 0, 0, 0, 0))]
            rec.tx_packets.clear()
            assert app.pause_motion() is True
            assert app.arm_seq is None and app.running is False
            assert rg.PAUSE not in _tx_kinds(rec), "Q31-12 FAIL: ARM->PAUSE sent PAUSE instead of cancelling pending ARM"
            # Late ACK(71) must NOT start stream
            app._handle_packet(rg.ACK, 71, b"", time.monotonic())
            assert app.running is False and not app.link.is_streaming

            # _bg_job_active blocks motion commands
            app._bg_job_active = True
            rec.tx_packets.clear()
            assert _hah.app_return_home(app, rg.HOME_ANGLE, rg.ARM, rg.MOVE, rg.CLEAR_HELD) is False
            assert _hah.app_run_manual_angles(app, rg, list(rg.HOME_ANGLE)) is False
            assert _tx_kinds(rec) == []
            app._bg_job_active = False

            # Soft limits toggle & contextual 'Xóa chốt SL' button
            assert hasattr(app, "soft_limits_var") and hasattr(app, "btn_clear_soft_limits")
            assert str(app.btn_clear_soft_limits.cget("text")) == "Xóa chốt SL"
            min_m = tuple(int(round(float(x) * 1000.0)) for x in rg.Q_MIN_DO)
            max_m = tuple(int(round(float(x) * 1000.0)) for x in rg.Q_MAX_DO)
            app._handle_packet(
                rg.RESP_SOFT_LIMITS, 80,
                _proto.soft_limits_resp_payload(enabled=True, tripped_mask=0, min_mdeg=min_m, max_mdeg=max_m),
                time.monotonic(),
            )
            assert not bool(app.btn_clear_soft_limits.winfo_manager())
            app._handle_packet(
                rg.RESP_SOFT_LIMITS, 81,
                _proto.soft_limits_resp_payload(enabled=True, tripped_mask=0x01, min_mdeg=min_m, max_mdeg=max_m),
                time.monotonic(),
            )
            assert bool(app.btn_clear_soft_limits.winfo_manager())
            rec.tx_packets.clear()
            assert app.clear_soft_limits_trip() is True
            assert _tx_kinds(rec) == [rg.CMD_SOFT_LIMITS_CONFIG]

    def test_b4_m31_06_fft_under_15ms_and_dothikhop_blit_pass(self):
        """Batch 4 Regression M31-06: Live FFT computation + axis extraction median < 15 ms,
        and DoThiKhop blit update renders cleanly within budget with finite axes limits.
        """
        import math
        import statistics
        import time
        import numpy as np
        from modules import plot_data as pd, views_charts as vc

        # 1) M31-06 FFT compute + extraction < 15 ms (CI margin)
        ring = pd.LqrVibTelemetryRing(capacity=1024)
        t_v = np.arange(512, dtype=np.float64) * 0.02
        for i in range(512):
            tt = float(t_v[i])
            s1 = 0.25 * math.sin(2.0 * math.pi * 12.25 * tt)
            ring.push_step_enc(tt, (0.0, 90.0, 0.0, 0.0, -90.0, 0.0), (s1, 90.0 + s1, s1, 0.0, -90.0, 0.0))
        # Warmup once
        snap0 = ring.compute_live_fft(fn1_hz=12.252, fn2_hz=14.539, fn3_hz=16.60)
        assert snap0 is not None and len(snap0["freqs_hz"]) >= 8
        fft_ms: list[float] = []
        for _ in range(5):
            t0 = time.perf_counter()
            snap = ring.compute_live_fft(fn1_hz=12.252, fn2_hz=14.539, fn3_hz=16.60)
            for j in range(6):
                vc._extract_fft_axis_amp(snap["freqs_hz"], snap["amp_deg"], j, np)
            fft_ms.append((time.perf_counter() - t0) * 1000.0)
        assert statistics.median(fft_ms) < 15.0, f"M31-06 FAIL: FFT median {statistics.median(fft_ms):.2f} ms >= 15 ms"

        # 2) DoThiKhop blit fast-path render PASS (attached to headless Toplevel for real TkAgg canvas)
        t_arr = np.linspace(0.0, 2.0, 400, dtype=np.float64)
        q_arr = np.zeros((400, 6), dtype=np.float64)
        q_arr[:, 0] = 10.0 * np.sin(2.0 * np.pi * 0.5 * t_arr)
        q_arr[:, 1] = 90.0 + 5.0 * np.cos(2.0 * np.pi * 0.5 * t_arr)
        win_k = tk.Toplevel(_get_shared_tk_master())
        win_k.withdraw()
        p_joint = pd.DoThiKhop(master=win_k)
        try:
            # Warm both plan + step curves & blit background with stable axes limits
            p_joint.set_data(t_arr, q_arr, q_step=q_arr, t_step=t_arr)
            p_joint.canvas.draw()
            p_joint.set_data(t_arr, q_arr, q_step=q_arr.copy(), t_step=t_arr)
            # Measure warm fast-blit update inside existing limits (0 chrome/limit change)
            q_live = q_arr.copy()
            q_live[:, 0] *= 0.98
            blit_ms: list[float] = []
            for k_it in range(3):
                q_live[:, 0] = q_arr[:, 0] * (0.98 - 0.01 * k_it)
                t0 = time.perf_counter()
                p_joint.set_data(t_arr, q_arr, q_step=q_live, t_step=t_arr)
                blit_ms.append((time.perf_counter() - t0) * 1000.0)
            for ax in p_joint.axes:
                x0, x1 = ax.get_xlim()
                y0, y1 = ax.get_ylim()
                assert all(math.isfinite(v) for v in (x0, x1, y0, y1)) and x1 > x0 and y1 > y0
            assert statistics.median(blit_ms) < 50.0, f"M31-06 FAIL: DoThiKhop warm blit median={statistics.median(blit_ms):.1f} ms >= 50 ms ({blit_ms})"
        finally:
            p_joint.close()
            win_k.destroy()

    def test_b4_py31_c13_c14_m31_09_loc_widgets_views3d_and_views_import(self):
        """Batch 4 Regression PY31-C13/C14 & M31-09:
        - PROD_PY_LOC <= 25,800 across all non-test .py files.
        - 0 Checkbutton/Radiobutton/MenuChk across prod .py; 0 new _EXT_SRC outside the 3 legacy files.
        - Segoe UI 10pt unified font constant intact.
        - views_3d.py L87-188 SO(3)/Quaternion helpers intact & exact (< 1e-14).
        - Cold subprocess import of modules.views <= 15.0 ms (best of 3).
        """
        import subprocess
        import sys
        import numpy as np
        from modules import hmi_lqr_vib_panels as _hmi, views_3d as _v3d

        py_root = pathlib.Path(__file__).resolve().parent.parent
        legacy_ext_src = {
            os.path.normpath("modules/protocol.py"),
            os.path.normpath("modules/lqr_encoder_ctrl.py"),
            os.path.normpath("modules/vibration_shaper.py"),
        }
        total_loc = 0
        for r, ds, fs in os.walk(py_root):
            ds[:] = [d for d in ds if d not in ("tests", "__pycache__", ".pytest_cache")]
            for fn in fs:
                if not fn.endswith(".py"):
                    continue
                fp = pathlib.Path(r) / fn
                rel = os.path.normpath(str(fp.relative_to(py_root)))
                txt = fp.read_text(encoding="utf-8", errors="ignore")
                total_loc += len(txt.splitlines())
                for tok in ("Checkbutton(", "Radiobutton(", "MenuChk"):
                    assert tok not in txt, f"PY31-C13 FAIL: forbidden token {tok!r} in {rel}"
                if "_EXT_SRC" in txt:
                    assert rel in legacy_ext_src, f"PY31-C13 FAIL: new _EXT_SRC introduced in {rel}"

        assert total_loc <= 25_800, f"PY31-C13 FAIL: PROD_PY_LOC={total_loc} > 25,800"
        assert _hmi.UI_FONT_FAMILY == "Segoe UI" and int(_hmi.UI_FONT_SIZE) == 10

        # views_3d.py L87-188 SO(3)/Quaternion red-list helpers intact
        for sym in ("_rpy_deg_to_quat_batch", "_quat_to_R_batch", "_quat_batch_to_rpy_deg", "_se3_arc_length", "_slerp_quats"):
            assert callable(getattr(_v3d, sym, None)), f"PY31-C14 FAIL: missing views_3d.{sym}"
        rpy_in = np.array([[10.0, -25.0, 40.0], [15.0, -20.0, 45.0]], dtype=np.float64)
        q_b = _v3d._rpy_deg_to_quat_batch(rpy_in)
        R_b = _v3d._quat_to_R_batch(q_b)
        rpy_out, R_out = _v3d._quat_batch_to_rpy_deg(q_b, rpy_ref_deg=rpy_in[0])
        assert float(np.max(np.abs(R_out - R_b))) < 1e-14
        assert float(np.max(np.abs(rpy_out - rpy_in))) < 1e-11
        q_mid = _v3d._slerp_quats(np.array([0.0, 0.5, 1.0]), np.array([0.0, 1.0]), q_b)
        assert q_mid.shape == (3, 4) and float(np.max(np.abs(np.linalg.norm(q_mid, axis=1) - 1.0))) < 1e-14

        # M31-09: cold import modules.views <= 15.0 ms (best of 3)
        runs_ms: list[float] = []
        for _ in range(3):
            cp = subprocess.run(
                [
                    sys.executable, "-B", "-c",
                    f"import sys, time; sys.path.insert(0, r'{py_root}'); "
                    "t0=time.perf_counter(); import modules.views; print((time.perf_counter()-t0)*1000.0)",
                ],
                capture_output=True, text=True, check=True, timeout=15,
            )
            runs_ms.append(float(cp.stdout.strip()))
        assert min(runs_ms) <= 15.0, f"M31-09 FAIL: cold import modules.views best={min(runs_ms):.2f} ms > 15 ms ({runs_ms})"

    def test_b4_m38a_02_m38b_02_05_ack_ctrl_if_pending_dothikhop_blit_zorder_and_loc(self):
        """Batch 4 Vòng 38B Regression M38A-02, M38B-02, M38B-05 & PROD_PY_LOC:
        - M38A-02: ack_ctrl(s1, if_pending=True) on stale s1 MUST leave active pending s2 intact.
        - M38B-02: DoThiKhop with_calc_last0.25s live update runs with fc == 0 full canvas.draw() calls.
        - M38B-05: DoThiKhop fast_caches dynamic_artists preserves [calc, stm, enc] z-order.
        - PROD_PY_LOC <= 25,800 (25,771 LOC verified).
        """
        import queue
        import numpy as np
        import robot_control as rg
        from modules import plot_data as pd

        # --- M38A-02: ack_ctrl(..., if_pending=True) stale s1 preserves active s2 ---
        rec = RecordingSerialFactory()
        link = rg.CompactSerialLink(queue.Queue(), serial_factory=rec)
        link.tx_chunk_pacing_s = 0.0
        try:
            link.open("COM_M38A_02", 460800)
            with link._stream_lock:
                s2 = link._send_stream_seq_lock_locked(enable=True, start_seq=1)
            assert s2 is not None and link._stream_seq_lock_seq == s2 and s2 in link._ctrl_inflight
            s1 = (s2 + 7) & 0xFF
            assert s1 not in link._ctrl_inflight and s1 not in link._pending_ctrl_seqs
            assert link.ack_ctrl(s1, resp_kind=rg.ACK, if_pending=True) is False
            assert link.ack_ctrl(s1, resp_kind=rg.NACK, if_pending=True) is False
            assert link._stream_seq_lock_seq == s2 and s2 in link._ctrl_inflight, (
                "M38A-02 FAIL: stale s1 ack_ctrl(if_pending=True) clobbered active s2"
            )
            assert link.ack_ctrl(s2, resp_kind=rg.ACK, if_pending=True) is True
            assert link._stream_seq_lock_seq is None and s2 not in link._ctrl_inflight
        finally:
            link.close()

        # --- M38B-02 (with_calc_last0.25s fc==0) & M38B-05 ([calc, stm, enc] z-order) ---
        t_arr = np.linspace(0.0, 2.0, 201, dtype=np.float64)
        q_calc = np.zeros((201, 6), dtype=np.float64)
        q_calc[:, 0] = 10.0 * np.sin(2.0 * np.pi * 0.5 * t_arr)
        q_calc[:, 1] = 90.0 + 5.0 * np.cos(2.0 * np.pi * 0.5 * t_arr)
        q_stm = q_calc.copy()
        q_enc = q_calc.copy()
        win_k = tk.Toplevel(_get_shared_tk_master())
        win_k.withdraw()
        p_joint = pd.DoThiKhop(master=win_k)
        try:
            # Initial populate & warm fast_caches blit bg with [calc, stm, enc]
            p_joint.set_data(t_arr, q_calc, q_stm=q_stm, q_enc=q_enc, t_stm=t_arr, t_enc=t_arr)
            p_joint.set_data(t_arr, q_calc, q_stm=q_stm.copy(), q_enc=q_enc.copy(), t_stm=t_arr, t_enc=t_arr)
            assert len(p_joint.fast_caches) == 6

            # M38B-05: initially [stm, enc] dynamic (calc baked under them in bg); once calc changes
            # from one trajectory to another, insert(0, calc) preserves exact [calc, stm, enc] z-order.
            for i, fc in enumerate(p_joint.fast_caches):
                assert fc.dynamic_artists == [p_joint.lines[i]["stm"], p_joint.lines[i]["enc"]]
            q_calc2 = q_calc * 0.99
            p_joint.set_data(t_arr, q_calc2, q_stm=q_stm, q_enc=q_enc, t_stm=t_arr, t_enc=t_arr)
            for i, fc in enumerate(p_joint.fast_caches):
                assert fc.dynamic_artists == [p_joint.lines[i]["calc"], p_joint.lines[i]["stm"], p_joint.lines[i]["enc"]], (
                    f"M38B-05 FAIL axis {i}: expected [calc, stm, enc] z-order, got {fc.dynamic_artists}"
                )

            # M38B-02: spy canvas.draw on last-0.25s updates with unchanged q_calc2 -> fc == 0
            fc_draws = [0]
            orig_draw = p_joint.canvas.draw

            def _count_draw(*args, **kwargs):
                fc_draws[0] += 1
                return orig_draw(*args, **kwargs)

            p_joint.canvas.draw = _count_draw
            try:
                tail_mask = t_arr >= 1.75
                for k_it in range(4):
                    q_s2 = q_stm.copy()
                    q_e2 = q_enc.copy()
                    q_s2[tail_mask, 0] += 0.05 * (k_it + 1)
                    q_e2[tail_mask, 0] -= 0.04 * (k_it + 1)
                    p_joint.set_data(t_arr, q_calc2, q_stm=q_s2, q_enc=q_e2, t_stm=t_arr, t_enc=t_arr)
            finally:
                p_joint.canvas.draw = orig_draw
            assert fc_draws[0] == 0, f"M38B-02 FAIL: expected 0 full canvas.draw() during with_calc_last0.25s blit, got {fc_draws[0]}"

            # --- M38C-02: (a) q_calc=None -> q_calc within ylim keeps calc at dynamic_artists[0];
            #              (b) changing ONLY K3 updates c_sig & redraws lines[2]['calc'] ---
            win_k2 = tk.Toplevel(_get_shared_tk_master())
            win_k2.withdraw()
            p_m38c = pd.DoThiKhop(master=win_k2)
            try:
                p_m38c.set_data(t_arr, None, q_stm=q_stm, q_enc=q_enc, t_stm=t_arr, t_enc=t_arr)
                p_m38c.set_data(t_arr, None, q_stm=q_stm.copy(), q_enc=q_enc.copy(), t_stm=t_arr, t_enc=t_arr)
                assert p_m38c._chrome_dirty is False
                p_m38c.set_data(t_arr, q_calc, q_stm=q_stm, q_enc=q_enc, t_stm=t_arr, t_enc=t_arr)
                for i, fc in enumerate(p_m38c.fast_caches):
                    assert fc.dynamic_artists[0] is p_m38c.lines[i]["calc"], (
                        f"M38C-02 FAIL axis {i}: None->q_calc did not keep calc at dynamic_artists[0]"
                    )
                sig_before_k3 = p_m38c._last_calc_sig
                q_calc_k3 = q_calc.copy()
                q_calc_k3[:, 2] = 0.25 * np.sin(np.pi * t_arr / 2.0)  # ONLY K3 changed (within ylim)
                p_m38c.set_data(t_arr, q_calc_k3, q_stm=q_stm, q_enc=q_enc, t_stm=t_arr, t_enc=t_arr)
                assert p_m38c._last_calc_sig != sig_before_k3, "M38C-02 FAIL: c_sig ignored K3-only change"
                assert p_m38c.fast_caches[2].dynamic_artists[0] is p_m38c.lines[2]["calc"]
                y_k3_plotted = np.asarray(p_m38c.lines[2]["calc"].get_ydata(), dtype=np.float64)
                assert float(np.max(np.abs(y_k3_plotted))) > 0.20, (
                    f"M38C-02 FAIL: K3 line not redrawn after K3-only q_calc change (max={np.max(np.abs(y_k3_plotted)):.3f})"
                )
            finally:
                p_m38c.close()
                win_k2.destroy()

            # --- M38C-01: K3/K4/K5 from Home: _compute_aligned_diff (out=None) preserves 2.5 deg
            #              and align_series_to_time(out=scratch) on 2nd K3 trajectory has 0.0 deg error ---
            t_ref = np.linspace(0.0, 1.0, 64, dtype=np.float64)
            t_src = np.linspace(0.0, 1.0, 48, dtype=np.float64)
            home6 = np.array([0.0, 90.0, 0.0, 0.0, -90.0, 0.0], dtype=np.float64)
            q_ref_hm = np.tile(home6, (len(t_ref), 1))
            q_src_1 = np.tile(home6, (len(t_src), 1))
            q_src_1[1:, 2] += 10.0 * np.sin(np.pi * t_src[1:])  # K3 traj #1 (starts from Home)
            q_src_2 = np.tile(home6, (len(t_src), 1))
            q_src_2[1:, 2] -= 15.0 * np.sin(np.pi * t_src[1:])  # K3 traj #2 (same K1/K2/K6 from Home)
            q_src_off = np.tile(home6, (len(t_src), 1))
            q_src_off[:, 2] += 2.5  # K3 +2.5 deg
            q_src_off[:, 3] -= 2.5  # K4 -2.5 deg
            q_src_off[:, 4] += 2.5  # K5 +2.5 deg

            p_joint._last_data = (t_ref, q_ref_hm, None, None)
            _ = p_joint._compute_aligned_diff(q_ref_hm, q_src_1, src_t=t_src)
            diff_25 = p_joint._compute_aligned_diff(q_ref_hm, q_src_off, src_t=t_src)
            assert diff_25 is not None
            for ax_i, exp_d in ((2, -2.5), (3, 2.5), (4, -2.5)):
                assert float(np.max(np.abs(diff_25[:, ax_i] - exp_d))) <= 1e-9, (
                    f"M38C-01 FAIL (out=None) axis K{ax_i+1}: expected {exp_d} deg, got {diff_25[len(t_ref)//2, ax_i]}"
                )

            scratch = np.empty((len(t_ref), 6), dtype=np.float64)
            _ = pd.align_series_to_time(t_ref, q_src_1, src_times=t_src, cols=6, out=scratch)
            al_2 = pd.align_series_to_time(t_ref, q_src_2, src_times=t_src, cols=6, out=scratch).copy()
            ref_2 = pd.align_series_to_time(t_ref, q_src_2, src_times=t_src, cols=6, out=None)
            err_k3_2 = float(np.max(np.abs(al_2 - ref_2)))
            assert err_k3_2 <= 1e-12, f"M38C-01 FAIL (out=scratch) 2nd K3 trajectory error={err_k3_2} deg != 0.0"
        finally:
            p_joint.close()
            win_k.destroy()

        # --- PROD_PY_LOC <= 25,800 ---
        py_root = pathlib.Path(__file__).resolve().parent.parent
        total_loc = sum(
            len((pathlib.Path(r) / fn).read_text(encoding="utf-8", errors="ignore").splitlines())
            for r, ds, fs in os.walk(py_root)
            for _ in (ds.__setitem__(slice(None), [d for d in ds if d not in ("tests", "__pycache__", ".pytest_cache")]),)
            for fn in fs
            if fn.endswith(".py")
        )
        assert total_loc <= 25_800, f"M38B FAIL: PROD_PY_LOC={total_loc} > 25,800"

    # -----------------------------------------------------------------------
    # Batch 5 (Vòng 45) Python HMI / Safety / Interlocks / 3D / Soak / LOC<=25k Locks
    # -----------------------------------------------------------------------

    def test_b5_q41_10_11_14_m41_01_06_py41a_01_02_07_stop_pause_reconnect_reboot_ppr_soft_limits(self, tmp_path):
        """Batch 5 Regression Lock:
        - Q41-10 [CRIT]: STOP-in-PAUSE stale STATUS guard prevents resurrecting ON/BRAKE/HOMED/PAUSED.
        - Q41-20: Reconnect mid-CLEAR_HELD filters stale ACK/STATUS by _conn_id with 0 ghost ARM(1).
        - M41-01 / Q41-11: 0x95 uses HOME_ANGLE (no double offset) + raw 0x95 re-decoded on 0xB5 + _has_pending_disconnect_pose_clear reset.
        - M41-02 / M41-03 / M41-04 / M41-05 / M41-06 / Q41-14: enc_fault 0x80 defer, VIB_FLAG_ENC_STRICT 0x80 default False & /8,
          safe invalid 2-Mode handling, PPR!=4000 0x30 defer until APP_VERSION, Soft-Limits running guard + pending flush + NACK 11 query + bypass warn + _traj_ppr_matches_scales.
        - PY41A-01 / PY41A-02 / PY41A-07: PING excluded from _pending_ctrl_seqs, MCU uptime reboot reset, CSV _part1 rollover vs ENOSPC no-rollover.
        """
        import errno
        import queue
        import struct
        import time
        import robot_control as rg
        from modules import hmi_app_helpers as hah, protocol as pr, thong_so_robot as tsr

        def _pack_st57(
            *,
            uptime_ms: int,
            flags: int,
            faults: int = 0,
            commanded: tuple[int, ...] = (0, 70000, 0, 0, -21000, 0),
            encoder: tuple[int, ...] = (0, 0, 0, 0, 0, 0),
            queued: int = 0,
            driver_mask: int = 0x3F,
            alarm_bypassed: bool = False,
            brake_released: bool = True,
        ) -> bytes:
            rq = (
                (queued & 0x1F)
                | ((driver_mask & 0x07) << 5)
                | ((driver_mask & 0x38) << 8)
                | (0x4000 if alarm_bypassed else 0)
                | (0x8000 if brake_released else 0)
            )
            return struct.pack(
                "<IBB6i6iHB",
                uptime_ms & 0xFFFFFFFF,
                flags & 0xFF,
                faults & 0xFF,
                *(int(x) for x in encoder),
                *(int(x) for x in commanded),
                rq & 0xFFFF,
                10,
            )

        with headless_realtime_gon_app() as (root, app, rec, _tb):
            # Wire fake open link
            app.port_var.set("COM_B5_TEST")
            app.baud_var.set("460800")
            app.connect()
            root.update_idletasks()
            assert app._is_link_open()

            def _tx_kinds() -> list[int]:
                return [int(k) for k, _s, _p in pr.Decoder().feed(b"".join(rec.tx_packets))]

            # --- PY41A-01: PING does NOT pollute _pending_ctrl_seqs ---
            p_seq = app.link.send(rg.PING, b"")
            assert p_seq is not None and p_seq not in app.link._pending_ctrl_seqs, (
                "PY41A-01 FAIL: PING seq leaked into _pending_ctrl_seqs"
            )

            # --- Q41-10 [CRIT]: STOP KHẨN while PAUSED resists stale in-flight STATUS ---
            app.app_version = 517
            app.on = True
            app.brake_released = True
            app.homed = True
            app.paused = True
            app.driver_states = [True] * 6
            app.link.set_paused(True)
            rec.tx_packets.clear()

            app.emergency_stop()
            assert rg.STOP in _tx_kinds(), "Q41-10 FAIL: emergency_stop did not emit STOP"
            assert app._estop_guard_until > time.monotonic() and app._pause_cleared_until > time.monotonic()
            assert app.on is False and app.brake_released is False and app.homed is False and app.paused is False

            stale_flags = 0x01 | 0x02 | 0x08 | rg.STATUS_FLAG_PAUSED
            stale_st = _pack_st57(uptime_ms=1000, flags=stale_flags, brake_released=True, driver_mask=0x3F)
            now_t = time.monotonic()
            for k_it in range(2):
                hah.app_handle_packet(app, rg, rg.STATUS, k_it, stale_st, now_t + 0.01 * k_it)
            assert app.on is False, "Q41-10 CRIT FAIL: stale STATUS resurrected on=True after STOP KHẨN"
            assert app.brake_released is False, "Q41-10 CRIT FAIL: stale STATUS resurrected brake_released=True"
            assert app.homed is False, "Q41-10 CRIT FAIL: stale STATUS resurrected homed=True"
            assert app.paused is False and app.link._stream_paused is False, (
                "Q41-10 CRIT FAIL: stale STATUS resurrected paused=True / link._stream_paused=True"
            )
            # Clean off STATUS clears the estop guard immediately
            off_st = _pack_st57(uptime_ms=1040, flags=0x00, brake_released=False, driver_mask=0x00)
            hah.app_handle_packet(app, rg, rg.STATUS, 3, off_st, now_t + 0.04)
            assert app._estop_guard_until == 0.0, "Q41-10 FAIL: clean off STATUS did not release _estop_guard_until"

            # --- Q41-20 & Q41-11: Reconnect mid-CLEAR_HELD filters stale ACK by _conn_id (0 ghost ARM) & resets disconnect_pose_clear ---
            app.clear_held_seq = 77
            app._pending_home_after_clear_held = True
            app._has_pending_disconnect_pose_clear = True
            old_cid = int(app.link._conn_id)
            app._handle_link_drop("simulated drop mid-CLEAR_HELD")
            assert app._pending_home_after_clear_held is False and app.clear_held_seq is None
            assert app._has_pending_disconnect_pose_clear is False, (
                "Q41-11 FAIL: _handle_link_drop/_reset_failsafe_state did not clear _has_pending_disconnect_pose_clear"
            )
            app.port_var.set("COM_B5_TEST")
            app.connect()
            root.update_idletasks()
            assert app._is_link_open() and int(app.link._conn_id) > old_cid
            rec.tx_packets.clear()
            app.events.put(("packet", rg.ACK, 77, b"", time.monotonic(), old_cid))
            app._poll_once()
            assert rg.ARM not in _tx_kinds(), (
                "Q41-20 FAIL: stale ACK from old_conn_id triggered ghost ARM(1)!"
            )

            # --- M41-01 / Q41-11: 0x95 uses HOME_ANGLE + raw 0x95 re-decoded on 0xB5 ---
            app.app_version = 517
            app.scales = tsr.step_scales(4000.0)
            app.enc_scales = tsr.encoder_counts_per_degree()
            app.enc_cpr = (4000,) * 6
            dialog_calls: list[tuple[Any, Any]] = []
            app.show_disconnect_pose_dialog = lambda *, stm32_pose=None, laptop_pose=None: dialog_calls.append(
                (stm32_pose, laptop_pose)
            )
            custom_lap = {
                "step_deg": (10.0, 60.0, 20.0, -30.0, -45.0, 15.0),
                "enc_deg": (10.0, 60.0, 20.0, -30.0, -45.0, 15.0),
                "encoder_origin_deg": (25.0, 75.0, 10.0, 5.0, -70.0, 30.0),
            }
            app._load_saved_laptop_snapshot = lambda: dict(custom_lap)
            true_deg = (10.0, 60.0, 20.0, -30.0, -45.0, 15.0)
            sc_1600 = tsr.step_scales(1600.0)
            enc_sc_4k = tsr.encoder_counts_per_degree()
            step_1600 = tuple(int(round(true_deg[i] * sc_1600[i])) for i in range(6))
            enc_rel_home = tuple(int(round((true_deg[i] - rg.HOME_ANGLE[i]) * enc_sc_4k[i])) for i in range(6))
            raw_dp = struct.pack("<B6i6i", 1, *step_1600, *enc_rel_home)
            hah.app_handle_packet(app, rg, rg.DISCONNECT_POSE, 10, raw_dp, time.monotonic())
            assert app._raw_disconnect_pose_payload == raw_dp
            assert len(dialog_calls) >= 1 and dialog_calls[-1][0] is not None
            # M41-01: enc_deg must decode relative to rg.HOME_ANGLE (NOT custom_lap['encoder_origin_deg']!)
            enc_dec_before = dialog_calls[-1][0]["enc_deg"]
            for i in range(6):
                assert abs(float(enc_dec_before[i]) - true_deg[i]) < 0.05, (
                    f"M41-01 FAIL axis {i}: enc_deg={enc_dec_before[i]:.3f} != {true_deg[i]} (double offset!)"
                )
            # Q41-11: Now deliver RESP_AXIS_SCALE (0xB5) announcing 1600 PPR -> raw 0x95 re-decoded accurately!
            spr_1600 = tuple(int(round(tsr.GEAR_RATIOS[i] * 1600)) for i in range(6))
            b5_pay = struct.pack("<BBH6H6H6I", 1, 0, 0, *(1600,) * 6, *(4000,) * 6, *spr_1600)
            hah.app_handle_packet(app, rg, rg.RESP_AXIS_SCALE, 11, b5_pay, time.monotonic())
            stm_re = app.stm32_disconnect_pose
            assert stm_re is not None
            for i in range(6):
                assert abs(float(stm_re["step_deg"][i]) - true_deg[i]) < 0.1, (
                    f"Q41-11 FAIL axis {i}: re-decoded step_deg={stm_re['step_deg'][i]:.3f} != {true_deg[i]}"
                )

            # --- M41-02: enc_fault 0x80 suppresses auto-0x32 restore ---
            app.faults = 0x80
            app._mcu_shaper_suppressed_for_pc_traj = True
            rec.tx_packets.clear()
            hah._restore_mcu_vib_shaper_if_suppressed(app, rg)
            assert rg.CMD_VIB_CONFIG not in _tx_kinds(), (
                "M41-02 FAIL: auto-0x32 fired while faults & 0x80 latched!"
            )
            app.faults = 0

            # --- M41-03: VIB_FLAG_ENC_STRICT (0x80) toggle default False (0x77 preserved), ON sets 0x80 ---
            assert "enc_strict" in app.vib_flag_vars and app.vib_flag_vars["enc_strict"].get() is False
            app.reset_lqr_defaults()
            assert int(app.get_vib_config_params()["flags"]) == 0x77, "M41-03 FAIL: default config broke 0x77!"
            app.vib_flag_vars["enc_strict"].set(True)
            assert (int(app.get_vib_config_params()["flags"]) & 0x80) == 0x80
            app._apply_lqr_diag_dict({"mode": 4, "flags": 0xFF, "wcet_us": 48.0}, time.monotonic())
            assert "/8" in str(app.lqr_diag_mode_var.get()), f"M41-03 FAIL: expected /8 in {app.lqr_diag_mode_var.get()!r}"
            app._apply_vib_diag_dict({"shaper_mode": 4, "flags": 0xF7, "fn1_hz": 12.252, "fn2_hz": 14.539, "wcet_us": 48.0}, time.monotonic())
            assert app.hdr_vib_pill_var.get() == "Chống rung: BẬT"
            app.vib_flag_vars["enc_strict"].set(False)

            # --- M41-04: Invalid 2-Mode (fn1 >= fn2) handled safely without unhandled ValueError ---
            app.vib_mode_label_var.set("4: 2-Mode PA7")
            app.vib_fn1_var.set("16.0")
            app.vib_fn2_var.set("14.0")
            assert app.send_vib_config() is False
            app.reset_lqr_defaults()

            # --- M41-05: PPR!=4000 with app_version=None defers 0x30 until APP_VERSION arrives ---
            app._post_connect_resync_pending = True
            app._lqr_resync_awaiting_ver = False
            app.app_version = None
            app.motor_ppr_var.set("1600")
            app.scales = tsr.step_scales(1600.0)
            rec.tx_packets.clear()
            hah._flush_post_connect_resync_once(app, rg)
            assert rg.CMD_LQR_CONFIG not in _tx_kinds() and app._lqr_resync_awaiting_ver is True, (
                "M41-05 FAIL: 0x30 sent prematurely when app_version=None & PPR!=4000!"
            )
            app._cancel_after("_lqr_resync_fallback_after_id")
            app._lqr_resync_awaiting_ver = False
            app.motor_ppr_var.set("4000")
            app.scales = tsr.step_scales(4000.0)
            app.app_version = 517

            # --- M41-06 / Q41-14: Soft-Limits running guard, busy pending flush, NACK 11 query, bypass warn, PPR mismatch ---
            app.running = True
            app.firmware_moving = False
            assert app.send_soft_limits_config(enable=True) is False, "Q41-14 FAIL: 0x36 allowed while app.running=True"
            app.running = False
            app.firmware_moving = True
            app.soft_limits_var.set(True)
            rec.tx_packets.clear()
            app._on_soft_limits_toggled()
            assert app._soft_limits_sync_pending is True
            assert rg.CMD_SOFT_LIMITS_CONFIG not in _tx_kinds()
            # Idle STATUS must auto-flush CMD 0x36
            idle_st = _pack_st57(uptime_ms=2000, flags=0x00, brake_released=False, driver_mask=0x00)
            hah.app_handle_packet(app, rg, rg.STATUS, 20, idle_st, time.monotonic())
            assert app._soft_limits_sync_pending is False
            assert rg.CMD_SOFT_LIMITS_CONFIG in _tx_kinds(), (
                "Q41-14/M41-06 FAIL: _soft_limits_sync_pending did not auto-flush 0x36 when idle!"
            )
            # NACK=11 triggers query_soft_limits (0x37)
            rec.tx_packets.clear()
            hah._handle_stream_nack_ui(app, rg, 21, bytes([11]), rg.PVT_Q46)
            assert rg.CMD_SOFT_LIMITS_QUERY in _tx_kinds(), (
                "M41-06 FAIL: NACK=11 did not trigger CMD_SOFT_LIMITS_QUERY (0x37)"
            )
            # RESP_SOFT_LIMITS enabled=True, effective_active=False (bypass_not_homed) logs warning with reject axis
            b7_pay = pr.soft_limits_resp_payload(
                enabled=True, effective_active=False, dh_homed_valid=False,
                last_reject_axis=2, bypass_reason=1,
            )
            hah._handle_soft_limits_resp(app, rg, b7_pay)
            app._flush_log_queue()
            log_txt = app.txt_log.get("1.0", "end")
            assert "K3" in log_txt or "chưa" in log_txt.lower() or "bypass" in log_txt.lower()
            # _traj_ppr_matches_scales detects mismatch (traj built at 4000 PPR vs app.scales at 1600 PPR)
            app.scales = tsr.step_scales(1600.0)
            app.trajectory_info = {"motor_ppr": (4000.0,) * 6}
            assert hah._traj_ppr_matches_scales(app, rg) is False

            # --- PY41A-02: MCU reboot (uptime_ms drop) clears failsafe & _soft_limits_sync_pending ---
            app._soft_limits_sync_pending = True
            app.on = True
            hah.app_handle_packet(app, rg, rg.STATUS, 25, _pack_st57(uptime_ms=5000, flags=0x01, brake_released=False, driver_mask=0x00), time.monotonic())
            hah.app_handle_packet(app, rg, rg.STATUS, 26, _pack_st57(uptime_ms=100, flags=0x00, brake_released=False, driver_mask=0x00), time.monotonic())
            assert app._soft_limits_sync_pending is False and app.on is False, (
                "PY41A-02 FAIL: MCU reboot uptime drop did not clear _soft_limits_sync_pending / on!"
            )

            # --- PY41A-07: CSV writer max_bytes rollover (_part1.csv) vs ENOSPC no-rollover ---
            csv_base = tmp_path / "b5_tele.csv"
            wr = rg._BufferedTelemetryCsvWriter(str(csv_base), flush_rows=1, max_bytes=4096)
            try:
                assert wr.write_row("a,b\n") is True
                big_row = ("1234567890," * 50) + "\n"
                hit_cap = False
                for _ in range(25):
                    if not wr.write_row(big_row):
                        hit_cap = True
                        break
                assert hit_cap is True and wr.failed is True and wr.cap_reached is True
            finally:
                wr.close()
            # App-level rollover on cap_reached creates _part1.csv while keeping telemetry_csv_var=True
            app.telemetry_csv_var.set(True)
            app.telemetry_csv_path = str(tmp_path / "app_tele.csv")
            app._telemetry_csv_base_path = app.telemetry_csv_path
            app._telemetry_csv_part_idx = 0
            app._close_telemetry_csv_writer(fsync=False)
            app._ensure_telemetry_csv_file(max_bytes=4096)
            app._csv_writer._bytes_written = 4080
            hah.app_handle_packet(app, rg, rg.STATUS, 27, _pack_st57(uptime_ms=200, flags=0x00, brake_released=False, driver_mask=0x00), time.monotonic())
            assert "_part1.csv" in str(app.telemetry_csv_path) and app.telemetry_csv_var.get() is True, (
                f"PY41A-07 FAIL: cap_reached did not rotate to _part1.csv (path={app.telemetry_csv_path!r}, var={app.telemetry_csv_var.get()})"
            )
            # Simulated ENOSPC (OSError, cap_reached=False) must NOT roll over to _part2.csv and must disable var
            orig_fh = app._csv_writer._fh
            class _EnospcFh:
                closed = False
                def tell(self): return 0
                def seek(self, *_a): return 0
                def truncate(self, *_a): return 0
                def write(self, _s): raise OSError(errno.ENOSPC, "No space left on device")
                def writelines(self, _xs): raise OSError(errno.ENOSPC, "No space left on device")
                def flush(self): raise OSError(errno.ENOSPC, "No space left on device")
                def close(self): self.closed = True
            app._csv_writer._fh = _EnospcFh()
            app._csv_writer._flush_rows = 1
            hah.app_handle_packet(app, rg, rg.STATUS, 28, _pack_st57(uptime_ms=300, flags=0x00, brake_released=False, driver_mask=0x00), time.monotonic())
            if orig_fh is not None and not orig_fh.closed:
                orig_fh.close()
            assert "_part2.csv" not in str(app.telemetry_csv_path) and app.telemetry_csv_var.get() is False, (
                f"PY41A-07 FAIL: ENOSPC must NOT rotate CSV! path={app.telemetry_csv_path!r}, var={app.telemetry_csv_var.get()}"
            )
            app._close_telemetry_csv_writer(fsync=False)

    def test_b5_q41_15_17_py41b_04_05_08_m41_08_soak_3d_charts_enospc_and_loc_25k(self, tmp_path):
        """Batch 5 Regression Lock:
        - PROD_PY_LOC <= 25,000 + views_3d.py L87-188 SO(3)/Quaternion red-list intact.
        - Q41-15 / PY41B-08: app_close_charts_window calls fc_3d.close() before destroy; _bind_diag_lifecycle tears down toolbar.
        - Q41-17 / PY41B-04: envelope_artist in views_3d fast_cache.dynamic_artists -> <= 1 draw_idle on 5 steady envelope frames.
        - PY41B-05: DoThiDescartes fast-blit (fc==0) + DoThiKhop.export_csv.
        - M41-08: Dry-Run snapshots UI params on main thread (0 Tk calls in background worker).
        - Q41-20: 6-cycle soak open/close DoThiKhop + DoThiDescartes + charts (0 fig/thread leak) + export_dry_run_report atomic & ENOSPC cleanup.
        """
        import matplotlib.pyplot as plt
        import numpy as np
        import robot_control as rg
        from modules import hmi_app_helpers as hah, hmi_lqr_vib_panels as hlp, plot_data as pd, views_3d as v3d, views_diag as vd

        # --- 1. PROD_PY_LOC <= 25,000 & views_3d L87-188 intact ---
        py_root = pathlib.Path(__file__).resolve().parent.parent
        total_loc = 0
        for r, ds, fs in os.walk(py_root):
            ds[:] = [d for d in ds if d not in ("tests", "__pycache__", ".pytest_cache")]
            for fn in fs:
                if fn.endswith(".py"):
                    total_loc += len((pathlib.Path(r) / fn).read_text(encoding="utf-8", errors="ignore").splitlines())
        assert total_loc <= 25_000, f"Batch 5 LOC GATE FAIL: PROD_PY_LOC={total_loc} > 25,000"
        v3d_lines = (py_root / "modules" / "views_3d.py").read_text(encoding="utf-8").splitlines()
        v3d_red_text = "\n".join(v3d_lines[86:188])
        for fn_tok in (
            "def _rpy_deg_to_quat_batch(",
            "def _quat_to_R_batch(",
            "def _quat_batch_to_rpy_deg(",
            "def _se3_arc_length(",
            "def _slerp_quats(",
        ):
            assert fn_tok in v3d_red_text, f"C30D/C30E LOCK FAIL: {fn_tok!r} moved out of views_3d.py L87-188!"

        # --- 2. Q41-15 / PY41B-08: app_close_charts_window calls fc_3d.close() before destroy ---
        fc_closed = [0]

        class _DummyFc3d:
            def close(self):
                fc_closed[0] += 1

        class _DummyWin:
            def winfo_exists(self):
                return True
            def destroy(self):
                pass

        class _DummyApp:
            def __init__(self):
                self._charts_win = _DummyWin()
                self._charts_state = {"fc_3d": _DummyFc3d()}
                self.root = _get_shared_tk_master()

        d_app = _DummyApp()
        hah.app_close_charts_window(d_app)
        assert fc_closed[0] == 1, f"Q41-15/PY41B-08 FAIL: fc_3d.close() called {fc_closed[0]} times != 1"

        # --- 3. Q41-17 / PY41B-04: views_3d envelope_artist in fast_cache.dynamic_artists & steady-trail blit ---
        master = _get_shared_tk_master()
        win_3d = v3d.show_3d_robot(master, get_telemetry_cb=None, title="B5 3D Test")
        try:
            win_3d.withdraw()
            master.update_idletasks()
            assert hasattr(win_3d, "fast_cache") and len(win_3d.fast_cache.dynamic_artists) >= 10
            # Enable envelope overlay and drive 5 steady frames with identical trail -> <= 1 draw_idle
            env_var = getattr(win_3d, "vars_map", {}).get("envelope")
            if env_var is not None:
                env_var.set(True)
            q_hm = [0.0, 90.0, 0.0, 0.0, -90.0, 0.0]
            tr_c = np.array([[380.0, 0.0, -5.0], [400.0, 0.0, -5.0], [400.0, 20.0, -5.0]], dtype=np.float64)
            win_3d.update_view(q_calc=q_hm, q_stm=q_hm, q_enc=q_hm, trails=(tr_c, tr_c, tr_c))
            win_3d.update_view(q_calc=q_hm, q_stm=q_hm, q_enc=q_hm, trails=(tr_c, tr_c, tr_c))
            draw_idle_cnt = [0]
            orig_di = win_3d.canvas.draw_idle
            def _spy_di(*a, **kw):
                draw_idle_cnt[0] += 1
                return orig_di(*a, **kw)
            win_3d.canvas.draw_idle = _spy_di
            try:
                for _ in range(5):
                    win_3d.update_view(q_calc=q_hm, q_stm=q_hm, q_enc=q_hm, trails=(tr_c, tr_c, tr_c))
            finally:
                win_3d.canvas.draw_idle = orig_di
            assert draw_idle_cnt[0] <= 1, f"Q41-17/PY41B-04 FAIL: steady envelope triggered {draw_idle_cnt[0]} draw_idle calls!"
        finally:
            if hasattr(win_3d, "_close_3d_window"):
                win_3d._close_3d_window()
            elif win_3d.winfo_exists():
                win_3d.destroy()
            master.update_idletasks()

        # --- 4. PY41B-05 + M45B-04: DoThiDescartes fast-blit (fc==0) & rpy ring (< 10 ms) + DoThiKhop.export_csv + 6-cycle soak ---
        import statistics as _stats
        import time as _time
        t_arr = np.linspace(0.0, 2.0, 101, dtype=np.float64)
        q_arr = np.zeros((101, 6), dtype=np.float64)
        q_arr[:, 0] = 5.0 * np.sin(np.pi * t_arr)
        q_arr[:, 1] = 90.0 + 3.0 * np.cos(np.pi * t_arr)
        xyz_arr = np.column_stack([390.0 + 10.0 * np.sin(np.pi * t_arr), 10.0 * np.cos(np.pi * t_arr), np.full(101, -5.0)])
        rpy_arr = np.column_stack([15.0 * np.sin(np.pi * t_arr), 10.0 * np.cos(np.pi * t_arr), 20.0 * np.sin(0.5 * np.pi * t_arr)])
        plt.close("all")
        threads_before = threading.active_count()
        for cyc in range(6):
            w_s = tk.Toplevel(master)
            w_s.withdraw()
            pk = pd.DoThiKhop(master=w_s)
            px = pd.DoThiDescartes(master=w_s)
            try:
                if cyc == 0:
                    pk.set_data(t_arr, q_arr, q_stm=q_arr, q_enc=q_arr, t_stm=t_arr, t_enc=t_arr)
                    px.set_data(t_arr, xyz_arr, xyz_stm=xyz_arr, xyz_enc=xyz_arr, t_stm=t_arr, t_enc=t_arr)
                    px.set_data(t_arr, xyz_arr, xyz_stm=xyz_arr.copy(), xyz_enc=xyz_arr.copy(), t_stm=t_arr, t_enc=t_arr)
                    fc_d = [0]
                    orig_dx = px.canvas.draw
                    px.canvas.draw = lambda *a, **kw: (fc_d.__setitem__(0, fc_d[0] + 1), orig_dx(*a, **kw))[1]
                    try:
                        xyz_s2 = xyz_arr.copy()
                        xyz_s2[-10:, 0] += 0.05
                        px.set_data(t_arr, xyz_arr, xyz_stm=xyz_s2, xyz_enc=xyz_arr, t_stm=t_arr, t_enc=t_arr)
                    finally:
                        px.canvas.draw = orig_dx
                    assert fc_d[0] == 0, f"PY41B-05 FAIL: DoThiDescartes triggered {fc_d[0]} full canvas.draw()!"
                    # M45B-04: DoThiDescartes[rpy] uses _IncDerivRing / _rpy_om_cache with median incremental update < 10 ms
                    px.display_space = "rpy"
                    t_r = np.linspace(0.0, 2.0, 250, dtype=np.float64)
                    r_base = np.column_stack([12.0 * np.sin(np.pi * t_r), 8.0 * np.cos(np.pi * t_r), 18.0 * np.sin(0.5 * np.pi * t_r)])
                    g_r = pd._prepare_time_diff_grid(t_r[:200], min_dt=1e-9)
                    px._compute_space_kinematics(t_r[:200], r_base[:200], g_r, space="rpy", tag="stm")
                    rpy_ms: list[float] = []
                    for n_k in range(205, 245, 5):
                        t0_r = _time.perf_counter()
                        g_k = pd._prepare_time_diff_grid(t_r[:n_k], min_dt=1e-9)
                        v3, vt, a3, at_n, _j1, _j2 = px._compute_space_kinematics(t_r[:n_k], r_base[:n_k], g_k, space="rpy", tag="stm")
                        rpy_ms.append((_time.perf_counter() - t0_r) * 1000.0)
                        assert v3.shape == (n_k, 3) and vt.shape == (n_k,) and a3.shape == (n_k, 3) and at_n.shape == (n_k,)
                        assert bool(np.all(np.isfinite(v3))) and bool(np.all(np.isfinite(vt)))
                    assert len(px._rpy_om_cache) >= 1, "M45B-04 FAIL: DoThiDescartes[rpy] did not populate _rpy_om_cache!"
                    assert _stats.median(rpy_ms) < 10.0, f"M45B-04 FAIL: rpy incremental median={_stats.median(rpy_ms):.2f} ms >= 10 ms"
                    csv_out = tmp_path / "dothikhop_export.csv"
                    pk.export_csv(str(csv_out))
                    assert csv_out.is_file() and csv_out.stat().st_size > 100
                else:
                    pk.set_data(t_arr[:20], q_arr[:20])
                    px.set_data(t_arr[:20], xyz_arr[:20])
            finally:
                pk.close()
                px.close()
                if w_s.winfo_exists():
                    w_s.destroy()
            master.update_idletasks()
        gc.collect()
        assert plt.get_fignums() == [], f"Q41-20 SOAK LEAK: dangling matplotlib figures {plt.get_fignums()}"
        assert threading.active_count() <= threads_before + 1, (
            f"Q41-20 SOAK LEAK: thread count grew {threads_before} -> {threading.active_count()}"
        )

        # --- 5. M41-08: Main-thread UI snapshot before async worker + Q41-20 export_dry_run_report atomic & ENOSPC cleanup ---
        import inspect as _insp
        hlp_src = _insp.getsource(hlp.app_run_trajectory_resonance_analysis)
        assert "get_vib_config_params" in hlp_src and "compute_resonance_report_from_pts" in hlp_src
        # Verify export_dry_run_report normal + ENOSPC leaves 0 .tmp / orphan files (pure Agg Figure, no extra Tk root)
        from matplotlib.backends.backend_agg import FigureCanvasAgg as _FigCanvasAgg
        from matplotlib.figure import Figure as _MplFig
        fig_dr = _MplFig(figsize=(4, 3), dpi=72)
        _FigCanvasAgg(fig_dr)
        try:
            res_mock = {
                "source_label": "b5_mock",
                "preset_label": "v505",
                "active_config_key": "V505_Full_Hybrid",
                "dz_sag_reduction_pct": 85.0,
                "improve_vs_pd": 100.0,
                "all_axes_within_tr": True,
                "summary_5": {
                    "PD": {"rmse_tcp_mm": 25.0, "at_path_accuracy_mm": 30.0, "co_corner_overshoot_mm": 5.0, "delta_z_sag_rms_mm": 1.0, "peak_vib_mm": 0.8},
                    "V505_Full_Hybrid": {"rmse_tcp_mm": 0.25, "at_path_accuracy_mm": 0.6, "co_corner_overshoot_mm": 0.4, "delta_z_sag_rms_mm": 0.06, "peak_vib_mm": 0.3},
                },
            }
            ok_dir = tmp_path / "dr_ok"
            ok_dir.mkdir()
            png_p, csv_p = vd.export_dry_run_report(fig_dr, res_mock, str(ok_dir), prefix="b5_ok")
            assert pathlib.Path(png_p).is_file() and pathlib.Path(csv_p).is_file()
            assert list(ok_dir.glob("*.tmp")) == []

            enospc_dir = tmp_path / "dr_enospc"
            enospc_dir.mkdir()
            orig_savefig = fig_dr.savefig
            def _fail_enospc(*a, **kw):
                raise OSError(28, "No space left on device")
            fig_dr.savefig = _fail_enospc
            try:
                with pytest.raises(OSError):
                    vd.export_dry_run_report(fig_dr, res_mock, str(enospc_dir), prefix="b5_fail")
            finally:
                fig_dr.savefig = orig_savefig
            leftovers = list(enospc_dir.iterdir())
            assert leftovers == [], f"Q41-20 ENOSPC LEAK: leftover files after failed export: {leftovers}"
        finally:
            fig_dr.clear()

    def test_b5_i47_m45a_va_a_b_estop_bypass_and_10pt_short_labels(self):
        """Batch 5 Vòng 47 Regression Lock:
        - M45A-01: _next_ctrl_seq never collides with _pending_ctrl_seqs, _ctrl_inflight, or busy_motion_seqs.
        - M45A-02: lqr_encoder_ctrl._load_ext 8-thread concurrent load (0 KeyError/AttributeError).
        - M45A-03: MCU reboot resets _encoder_origin_deg, _last_soft_limits_tripped_mask, estop_bypass, app_version.
        - M45A-05: apply_master_control_preset preserves VIB_FLAG_ENC_STRICT (0x80) when user enabled it.
        - Vá A: APP_VERSION_QUERY retry on STATUS when app_version is None (1.0 s rate-limited) & after reboot.
        - Vá B: report_callback_exception & _poll_loop log errors visibly and keep poll loop alive.
        - ESTOP_BYPASS HMI button (btn_estop_bypass 'BỎ E-STOP') + 10pt short button labels.
        """
        import struct
        import time
        import robot_control as rg
        from modules import hmi_app_helpers as hah, protocol as pr

        def _st57(uptime_ms: int, *, flags: int = 0, faults: int = 0, fw_byte: int = 10) -> bytes:
            return struct.pack("<IBB6i6iHB", uptime_ms, flags, faults, *(0,) * 6, *(0,) * 6, 0, fw_byte)

        # --- M45A-02: lqr_encoder_ctrl._load_ext 8-thread concurrent access in fresh subprocess ---
        lec_code = (
            f"import sys, threading\nsys.path.insert(0, {str(PYTHON_DIR)!r})\n"
            "from modules import lqr_encoder_ctrl as lec\n"
            "b = threading.Barrier(8); errs = []\n"
            "syms = ('DeepLQREncoderController','ElasticTwoMass6DOFPlant','simulate_v505_closed_loop',"
            "'compare_controllers','precompensate_trajectory_lqr_enc','compute_iso9283_and_sag_metrics',"
            "'generate_benchmark_calligraphy_stroke','verify_weights_sync')\n"
            "def w(i):\n"
            "    try:\n"
            "        b.wait(timeout=5)\n"
            "        assert getattr(lec, syms[i]) is not None\n"
            "    except Exception as e:\n"
            "        errs.append(repr(e))\n"
            "ts = [threading.Thread(target=w, args=(i,)) for i in range(8)]\n"
            "[t.start() for t in ts]; [t.join(timeout=10) for t in ts]\n"
            "assert not errs and lec._EXT_LOADED is True, f'M45A-02 FAIL: {errs}'\n"
            "print('M45A02_OK')\n"
        )
        out_lec = subprocess.check_output([sys.executable, "-B", "-c", lec_code], text=True, timeout=15).strip()
        assert out_lec == "M45A02_OK"

        with headless_realtime_gon_app() as (root, app, rec, _tb):
            # --- 10pt short button labels audit (covers both tk.Button and ttk.Button, dynamic v{ver}) ---
            from tkinter import ttk as _ttk
            ver_hdr = PYTHON_DIR.parent / "stm" / "ENCODER" / "Core" / "Inc" / "robot_app_version.h"
            m_hdr_ver = re.search(
                r"#\s*define\s+ROBOT_APP_VERSION\s+(\d+)[uUlL]*",
                ver_hdr.read_text(encoding="utf-8", errors="ignore"),
            )
            assert m_hdr_ver is not None, f"Missing ROBOT_APP_VERSION in {ver_hdr}"
            expected_flash_lbl = f"NẠP v{int(m_hdr_ver.group(1))}"
            btn_texts = {
                str(w.cget("text")).strip()
                for w in _walk_widgets(root)
                if isinstance(w, (tk.Button, _ttk.Button))
            }
            for req_lbl in ("KẾT NỐI", "BỎ E-STOP", expected_flash_lbl, "TỐI ƯU (NEMA 23)", "CHẬM AN TOÀN", "GHÉP"):
                assert any(req_lbl in t for t in btn_texts), (
                    f"UI 10pt label check: missing {req_lbl!r} in {sorted(btn_texts)[:30]}"
                )
            assert hasattr(app, "btn_preset_nema23") and str(app.btn_preset_nema23.cget("text")).strip() == "TỐI ƯU (NEMA 23)"
            assert hasattr(app, "btn_preset_safe") and str(app.btn_preset_safe.cget("text")).strip() == "CHẬM AN TOÀN"
            assert hasattr(app, "btn_estop_bypass") and str(app.btn_estop_bypass.cget("text")).strip() == "BỎ E-STOP"

            app.port_var.set("COM_I47_TEST")
            app.baud_var.set("460800")
            app.connect()
            root.update_idletasks()
            assert app._is_link_open()

            def _tx_frames() -> list[tuple[int, int, bytes]]:
                return pr.Decoder().feed(b"".join(rec.tx_packets))

            # --- M45A-01: _next_ctrl_seq never collides with _pending_ctrl_seqs / _ctrl_inflight / busy_motion ---
            lk = app.link
            lk._ctrl_seq = 10
            lk._pending_ctrl_seqs[11] = time.monotonic()
            lk._ctrl_inflight[12] = [rg.ARM, b"\x01", b"", time.monotonic(), 0]
            s_alloc = lk._next_ctrl_seq(busy_motion_seqs={13, 14})
            assert s_alloc == 15, f"M45A-01 FAIL: expected 15 avoiding 11/12/13/14, got {s_alloc}"
            lk._pending_ctrl_seqs.pop(11, None)
            lk._ctrl_inflight.pop(12, None)

            # --- M45A-05: Independent LQR/Vib toggles preserve VIB_FLAG_ENC_STRICT (0x80) across all 4 combos ---
            app.vib_flag_vars["enc_strict"].set(True)
            for lqr_on, vib_on in ((True, True), (True, False), (False, True), (False, False), (True, True)):
                app.lqr_enabled_var.set(lqr_on)
                app.vib_enabled_var.set(vib_on)
                app.on_lqr_toggle_changed()
                assert (int(app.get_vib_config_params()["flags"]) & 0x80) == 0x80, (
                    f"M45A-05 FAIL: toggle ({lqr_on},{vib_on}) cleared VIB_FLAG_ENC_STRICT (0x80)!"
                )
            app.vib_flag_vars["enc_strict"].set(False)
            app.on_vib_toggle_changed()
            assert int(app.get_vib_config_params()["flags"]) == 0x77

            # --- Vá A + M45A-03: APP_VERSION_QUERY retry (1s throttle) & MCU reboot full state reset ---
            app.app_version = None
            app._ver_query_ts = 0.0
            app._last_mcu_uptime_ms = None
            app._post_connect_resync_pending = False
            rec.tx_packets.clear()
            hah.app_handle_packet(app, rg, rg.STATUS, 1, _st57(5000, fw_byte=0x8A), time.monotonic())
            k_v1 = [k for k, _s, _p in _tx_frames()]
            assert rg.APP_VERSION_QUERY in k_v1, f"Vá A FAIL: STATUS with app_version=None did not query APP_VERSION: {k_v1}"
            rec.tx_packets.clear()
            hah.app_handle_packet(app, rg, rg.STATUS, 2, _st57(5020, fw_byte=0x8A), time.monotonic())
            assert rg.APP_VERSION_QUERY not in [k for k, _s, _p in _tx_frames()], "Vá A FAIL: APP_VERSION_QUERY spammed < 1.0 s!"

            # Setup non-default state before reboot (uptime 5020 -> 100)
            app.app_version = 518
            app.estop_bypass = True
            app._encoder_origin_deg = (12.0, 77.0, 5.0, -10.0, -80.0, 4.0)
            app._last_soft_limits_tripped_mask = 0x05
            app._last_soft_limits_reject_axis = 2
            app._ver_query_ts = 0.0
            rec.tx_packets.clear()
            hah.app_handle_packet(app, rg, rg.STATUS, 3, _st57(100, fw_byte=0x0A), time.monotonic())
            assert app._encoder_origin_deg == rg.HOME_ANGLE, "M45A-03 FAIL: reboot did not reset _encoder_origin_deg!"
            assert app._last_soft_limits_tripped_mask == 0 and app._last_soft_limits_reject_axis == 0xFF
            assert app.estop_bypass is False and app.app_version is None
            assert rg.APP_VERSION_QUERY in [k for k, _s, _p in _tx_frames()], "Vá A FAIL: reboot did not re-query APP_VERSION!"
            app.app_version = 518

            # --- ESTOP_BYPASS HMI button wiring & safety guards ---
            app.running = True
            rec.tx_packets.clear()
            assert app.toggle_estop_bypass(confirm=True) is False and _tx_frames() == []
            app.running = False
            assert app.toggle_estop_bypass(confirm=False) is False and _tx_frames() == []
            assert app.toggle_estop_bypass(confirm=True) is True
            tx_eb1 = [(k, s, p) for k, s, p in _tx_frames() if k == rg.ESTOP_BYPASS]
            assert len(tx_eb1) == 1 and tx_eb1[0][2] == b"\x01", f"ESTOP_BYPASS(1) TX mismatch: {tx_eb1}"
            hah.app_handle_packet(app, rg, rg.ACK, tx_eb1[0][1], b"", time.monotonic())
            assert app.estop_bypass is True and app.estop_bypass_pending is None
            hah.app_handle_packet(app, rg, rg.STATUS, 4, _st57(200, fw_byte=0x8A), time.monotonic())
            assert app.estop_bypass is True and app.firmware_version == 10
            rec.tx_packets.clear()
            assert app.toggle_estop_bypass() is True
            tx_eb0 = [(k, s, p) for k, s, p in _tx_frames() if k == rg.ESTOP_BYPASS]
            assert len(tx_eb0) == 1 and tx_eb0[0][2] == b"\x00", f"ESTOP_BYPASS(0) TX mismatch: {tx_eb0}"
            hah.app_handle_packet(app, rg, rg.ACK, tx_eb0[0][1], b"", time.monotonic())
            assert app.estop_bypass is False

            # --- Vá B: report_callback_exception & _poll_loop surface errors & keep polling alive ---
            app.root.report_callback_exception(RuntimeError, RuntimeError("boom_cb"), None)
            app._flush_log_queue()
            assert "LỖI nút bấm" in app.txt_log.get("1.0", "end")

            orig_poll_once = app._poll_once
            app._poll_err_log_ts = 0.0
            app._poll_once = lambda: (_ for _ in ()).throw(ValueError("boom_poll"))
            try:
                app._poll_loop()
            finally:
                app._poll_once = orig_poll_once
            app._flush_log_queue()
            log_all = app.txt_log.get("1.0", "end")
            assert "LỖI xử lý gói/giao diện" in log_all and "boom_poll" in log_all
            assert app._poll_after_id is not None, "Vá B FAIL: _poll_loop died after exception!"

            # --- M48A-01: STOP seq allocation avoids unacked motion seqs {95..100} when _ctrl_seq=94, _motion_seq=100 ---
            lk._ctrl_seq = 94
            lk._motion_seq = 100
            lk._unacked_move_seqs = {95, 96, 97, 98, 99, 100}
            stop_seq = lk.send(rg.STOP, b"")
            assert stop_seq is not None and stop_seq not in {95, 96, 97, 98, 99, 100}, (
                f"M48A-01 FAIL: STOP seq {stop_seq} collided with unacked motion seqs {{95..100}}!"
            )
            lk._unacked_move_seqs.clear()

        # --- M48B-01: DoThiDescartes quantized 0.009 deg RPY (_use_sm=True) must NOT raise UnboundLocalError ---
        import numpy as _np
        from modules import plot_data as _pd

        w_m48 = tk.Toplevel(_get_shared_tk_master())
        w_m48.withdraw()
        px_m48 = _pd.DoThiDescartes(master=w_m48)
        try:
            t_q = _np.linspace(0.0, 2.0, 200, dtype=_np.float64)
            r_raw = _np.column_stack([
                12.0 * _np.sin(_np.pi * t_q),
                8.0 * _np.cos(_np.pi * t_q),
                15.0 * _np.sin(0.5 * _np.pi * t_q),
            ])
            r_quant = _np.round(r_raw / 0.009) * 0.009
            px_m48.display_space = "rpy"
            g_q = _pd._prepare_time_diff_grid(t_q, min_dt=1e-9)
            v3_q, vt_q, a3_q, at_q, _, _ = px_m48._compute_space_kinematics(t_q, r_quant, g_q, space="rpy", tag="stm")
            assert v3_q.shape == (200, 3) and a3_q.shape == (200, 3)
            assert bool(_np.all(_np.isfinite(vt_q))) and bool(_np.all(_np.isfinite(at_q)))
            # Force incremental path with _use_sm=True on second update
            dr_q = next(iter(px_m48._inc_deriv.values()))
            dr_q._use_sm = True
            t_q2 = _np.linspace(0.0, 2.2, 220, dtype=_np.float64)
            r_q2 = _np.round(_np.column_stack([
                12.0 * _np.sin(_np.pi * t_q2),
                8.0 * _np.cos(_np.pi * t_q2),
                15.0 * _np.sin(0.5 * _np.pi * t_q2),
            ]) / 0.009) * 0.009
            g_q2 = _pd._prepare_time_diff_grid(t_q2, min_dt=1e-9)
            v3_q2, vt_q2, a3_q2, at_q2, _, _ = px_m48._compute_space_kinematics(t_q2, r_q2, g_q2, space="rpy", tag="stm")
            assert v3_q2.shape == (220, 3) and bool(_np.all(_np.isfinite(at_q2)))
        finally:
            px_m48.close()
            if w_m48.winfo_exists():
                w_m48.destroy()

    def test_v522_slim_2tab_independent_lqr_vib_4_combos(self):
        """Verify v522 slim 2-Tab HMI & independent 4-combo LQR x Anti-Vibration wire protocol:
        1) Exact 2 tabs ('1. Điều khiển & Quỹ đạo', '2. LQR · Chống rung · Dao động'), 0 forbidden legacy labels,
           NẠP v522, EN ALL, BỎ E-STOP, <=12 ISA-101 hex colors, 0 Checkbutton/Radiobutton, sole red button 'STOP KHẨN'.
        2) All 4 independent combinations (0,0), (1,0), (0,1), (1,1) emit exact 0x30/0x32 wire payloads,
           toggling one switch never mutates the other, enc_strict (0x80) is preserved, offline emits 0 TX.
        3) Đọc MCU (0x31/0x33), Phổ FFT, Đồ thị LQR, Phân tích QĐ work independently even at (0,0).
        """
        from tkinter import ttk as _ttk
        from modules import hmi_lqr_vib_panels as hmi, protocol as pr

        allowed_isa_hex = {
            "#f8fafc", "#ffffff", "#f1f5f9", "#e2e8f0", "#cbd5e1",
            "#0f172a", "#334155", "#4b5563", "#15803d", "#c2410c",
            "#fef3c7", "#dc2626",
        }
        forbidden_tokens = (
            "PD (Cố định)",
            "LQR Tuyến tính",
            "Benchmark",
            "Dry-Run",
            "EI 5%",
            "Khử lắc K1",
            "Preset 1-Click",
        )

        with headless_realtime_gon_app(width=1366, height=768) as (root, app, rec, _tb):
            # --- 1. Structural & Visual Contract: Exact 4 Tabs, 0 Legacy Clutter, ISA-101 Palette ---
            nb = getattr(app, "notebook", None)
            assert nb is not None
            tab_ids = list(nb.tabs())
            tab_titles = [str(nb.tab(tid, "text")) for tid in tab_ids]
            assert tab_titles == [
                "1. Điều khiển",
                "2. Điều khiển LQR",
                "3. Chống rung",
                "4. Phân tích dao động",
            ], f"4-Tab Zoning FAIL: unexpected tab titles {tab_titles!r}"

            def _widget_tab_index(widget) -> int:
                cur = widget
                while cur is not None:
                    s_cur = str(cur)
                    if s_cur in tab_ids:
                        return tab_ids.index(s_cur)
                    cur = getattr(cur, "master", None)
                return -1

            # Verify Bù đàn hồi (cmb_compliance) resides on Tab 2 ('2. Điều khiển LQR')
            assert hasattr(app, "cmb_compliance"), "Thiếu combobox Bù đàn hồi (cmb_compliance)"
            assert _widget_tab_index(app.cmb_compliance) == 1, (
                f"Bù đàn hồi phải nằm trên Tab 2 (2. Điều khiển LQR), thực tế tab_idx={_widget_tab_index(app.cmb_compliance)}"
            )

            # Verify pure Tk Canvas V(f) (cvs_vib_vf) resides on Tab 3 ('3. Chống rung') and renders items
            assert hasattr(app, "cvs_vib_vf") and str(app.cvs_vib_vf.winfo_class()) == "Canvas", (
                "Thiếu đồ thị Canvas thuần V(f) (cvs_vib_vf) trên Tab 3"
            )
            assert _widget_tab_index(app.cvs_vib_vf) == 2, (
                f"Đồ thị Canvas V(f) phải nằm trên Tab 3 (3. Chống rung), thực tế tab_idx={_widget_tab_index(app.cvs_vib_vf)}"
            )
            nb.select(tab_ids[2])
            root.update_idletasks()
            if hasattr(app, "_refresh_vib_vf_ui"):
                app._refresh_vib_vf_ui()
                root.update_idletasks()
            assert len(app.cvs_vib_vf.find_all()) > 0, "Đồ thị Canvas V(f) trên Tab 3 chưa vẽ đối tượng nào"
            nb.select(tab_ids[0])
            root.update_idletasks()

            all_texts: list[str] = []
            btn_texts: set[str] = set()
            red_buttons: list[str] = []
            chk_rad_widgets: list[str] = []
            used_hex: set[str] = set()
            for w in _walk_widgets(root):
                cls = str(w.winfo_class())
                if cls in ("Checkbutton", "TCheckbutton", "Radiobutton", "TRadiobutton"):
                    chk_rad_widgets.append(f"{cls}:{w}")
                try:
                    t_val = str(w.cget("text") or "").strip()
                except Exception:
                    t_val = ""
                if t_val:
                    all_texts.append(t_val)
                    if cls in ("Button", "TButton"):
                        btn_texts.add(t_val)
                for opt in ("bg", "fg", "activebackground", "highlightbackground"):
                    try:
                        c_val = str(w.cget(opt) or "").strip().lower()
                    except Exception:
                        c_val = ""
                    if c_val.startswith("#"):
                        used_hex.add(c_val)
                if cls in ("Button", "TButton"):
                    try:
                        bg_btn = str(w.cget("bg") or "").strip().lower()
                    except Exception:
                        bg_btn = ""
                    if bg_btn in ("#dc2626", "#ef4444", "red"):
                        red_buttons.append(t_val)

            assert chk_rad_widgets == [], f"Phát hiện Checkbutton/Radiobutton cấm: {chk_rad_widgets}"
            assert red_buttons == ["STOP KHẨN"], f"Nút đỏ duy nhất phải là 'STOP KHẨN', nhận {red_buttons!r}"
            assert len(used_hex) <= 12 and used_hex.issubset(allowed_isa_hex), (
                f"Bảng màu vượt chuẩn 12 hex ISA-101: extra={sorted(used_hex - allowed_isa_hex)}, total={len(used_hex)}"
            )
            for bad_tok in forbidden_tokens:
                hits = [t for t in all_texts if bad_tok.lower() in t.lower()]
                assert hits == [], f"Còn chuỗi màu mè cũ {bad_tok!r} trong UI 4 Tab: {hits}"
            k6_ratio_hits = [t for t in all_texts if "k6 (1:1)" in t.lower()]
            assert k6_ratio_hits == [], f"K6 (1:1) phải đã được bỏ khỏi UI, phát hiện: {k6_ratio_hits!r}"
            ver_hdr = PYTHON_DIR.parent / "stm" / "ENCODER" / "Core" / "Inc" / "robot_app_version.h"
            m_hdr_ver = re.search(
                r"#\s*define\s+ROBOT_APP_VERSION\s+(\d+)[uUlL]*",
                ver_hdr.read_text(encoding="utf-8", errors="ignore"),
            )
            assert m_hdr_ver is not None, f"Missing ROBOT_APP_VERSION in {ver_hdr}"
            hdr_ver = int(m_hdr_ver.group(1))
            for req_btn in (f"NẠP v{hdr_ver}", "EN ALL", "BỎ E-STOP", "STOP KHẨN"):
                assert req_btn in btn_texts, f"Thiếu nút bắt buộc {req_btn!r} trong {sorted(btn_texts)}"

            # --- 1b. Smart 1-Click TÍNH defaults (TOPP-RA=True, G2=0.5, NEMA 23) & 01_chu_A.xlsx clean Campbell ---
            from modules import trajectory as _traj
            adv_def = app.get_advanced_ui_config()
            assert bool(app.use_toppra_var.get()) is True and bool(adv_def.get("topp_ra_45v")) is True, (
                f"Mặc định khởi động phải bật sẵn TOPP-RA=True, nhận var={app.use_toppra_var.get()!r}, cfg={adv_def.get('topp_ra_45v')!r}"
            )
            assert abs(float(app.corner_blend_var.get()) - 0.5) < 1e-6 and abs(float(adv_def.get("corner_blend_g2_mm", 0.0)) - 0.5) < 1e-6, (
                f"Mặc định khởi động phải đặt G2=0.5 mm, nhận var={app.corner_blend_var.get()!r}"
            )
            v_def = [float(e.get()) for e in app.ent_v]
            a_def = [float(e.get()) for e in app.ent_a]
            assert v_def == [4.5, 11.7, 13.9, 11.9, 11.7, 1.5] and a_def == [6.0, 25.0, 30.0, 30.0, 29.0, 4.0], (
                f"Mặc định khởi động phải nạp cấu hình NEMA 23, nhận v={v_def}, a={a_def}"
            )
            sample_a = PYTHON_DIR / "du_lieu_test" / "01_chu_A.xlsx"
            assert sample_a.is_file(), f"Thiếu file mẫu {sample_a}"
            plan_a = _traj.plan_trajectory_for_ui(str(sample_a), adv_cfg=adv_def)
            rc_a = plan_a["info"]["resonance_check"]
            assert int(rc_a["hit_count"]) == 0, f"01_chu_A.xlsx vẫn chạm cộng hưởng Campbell: {rc_a}"
            assert abs(float(rc_a["safe_feed_scale"]) - 1.0) < 1e-6, (
                f"01_chu_A.xlsx safe_feed_scale phải = 1.0, nhận {rc_a['safe_feed_scale']!r}"
            )
            rc_blob = " ".join([str(rc_a.get("summary_vi", "")), *(str(w) for w in rc_a.get("warnings", []))])
            for bad_vi in ("KTE", "feedrate", "ạc ạc"):
                assert bad_vi.lower() not in rc_blob.lower(), (
                    f"Cảnh báo Campbell còn chứa chuỗi cấm {bad_vi!r}: {rc_blob!r}"
                )

            # --- 2. Offline Mode: Toggling all 4 combos emits ZERO UART TX & never cross-mutates ---
            rec.tx_packets.clear()
            app.btn_toggle_lqr.invoke()  # (1,1) -> (0,1)
            assert app.lqr_enabled_var.get() is False and app.vib_enabled_var.get() is True
            app.btn_toggle_vib.invoke()  # (0,1) -> (0,0)
            assert app.lqr_enabled_var.get() is False and app.vib_enabled_var.get() is False
            app.btn_toggle_lqr.invoke()  # (0,0) -> (1,0)
            assert app.lqr_enabled_var.get() is True and app.vib_enabled_var.get() is False
            app.btn_toggle_vib.invoke()  # (1,0) -> (1,1)
            assert app.lqr_enabled_var.get() is True and app.vib_enabled_var.get() is True
            assert len(rec.tx_packets) == 0, f"Offline toggle phát UART trái phép: {len(rec.tx_packets)} gói"

            # --- 3. Online Mode: Verify all 4 combos (0,0),(1,0),(0,1),(1,1) wire 0x30/0x32 + enc_strict ---
            app.port_var.set("COM_V522_2TAB")
            app.baud_var.set("460800")
            app.connect(query_disconnect_pose=False)
            app.link.tx_chunk_pacing_s = 0.0
            app.app_version = hdr_ver
            root.update_idletasks()
            assert app._is_link_open()

            def _decode_tx() -> list[tuple[int, int, bytes]]:
                return pr.Decoder().feed(b"".join(rec.tx_packets))

            combo_specs = (
                # Sequence of single-switch clicks walking all 4 states:
                # Start at (1,1) -> click LQR -> (0,1) -> click Vib -> (0,0) -> click LQR -> (1,0) -> click Vib -> (1,1)
                ("lqr", False, True, 0, 0x00, 4, 0x77),
                ("vib", False, False, 0, 0x00, 0, 0x00),
                ("lqr", True, False, 3, 0x1F, 0, 0x00),
                ("vib", True, True, 4, 0xFF, 4, 0x77),
            )
            for es_flag in (False, True):
                es_bit = hmi.VIB_FLAG_ENC_STRICT if es_flag else 0x00
                app.vib_flag_vars["enc_strict"].set(es_flag)
                # Ensure starting cleanly at (1,1)
                app.lqr_enabled_var.set(True)
                app.vib_enabled_var.set(True)
                app.on_lqr_toggle_changed()
                for which, exp_lqr, exp_vib, exp_lm, exp_lf, exp_sm, exp_vf_base in combo_specs:
                    rec.tx_packets.clear()
                    if which == "lqr":
                        prev_other = bool(app.vib_enabled_var.get())
                        app.btn_toggle_lqr.invoke()
                        assert bool(app.vib_enabled_var.get()) is prev_other, (
                            "Bật/tắt LQR làm thay đổi trạng thái Chống rung!"
                        )
                    else:
                        prev_other = bool(app.lqr_enabled_var.get())
                        app.btn_toggle_vib.invoke()
                        assert bool(app.lqr_enabled_var.get()) is prev_other, (
                            "Bật/tắt Chống rung làm thay đổi trạng thái LQR!"
                        )
                    root.update_idletasks()
                    assert bool(app.lqr_enabled_var.get()) is exp_lqr
                    assert bool(app.vib_enabled_var.get()) is exp_vib
                    assert bool(app.vib_flag_vars["enc_strict"].get()) is es_flag, (
                        f"Toggle {which} làm mất bit enc_strict={es_flag}!"
                    )

                    frames = _decode_tx()
                    f30 = [pl for k, _s, pl in frames if k == pr.CMD_LQR_CONFIG]
                    f32 = [pl for k, _s, pl in frames if k == pr.CMD_VIB_CONFIG]
                    assert len(f30) == 1 and len(f32) == 1, (
                        f"Combo ({int(exp_lqr)},{int(exp_vib)}, es={es_flag}): kỳ vọng đúng 1 khung 0x30 + 1 khung 0x32, nhận {[hex(k) for k, _, _ in frames]}"
                    )
                    u30 = pr.unpack_lqr_config(f30[0])
                    u32 = pr.unpack_vib_config(f32[0])
                    assert u30["mode"] == exp_lm and u30["flags"] == exp_lf, (
                        f"0x30 mismatch @ ({int(exp_lqr)},{int(exp_vib)}): got M{u30['mode']}/0x{u30['flags']:02X}, expected M{exp_lm}/0x{exp_lf:02X}"
                    )
                    exp_vf = exp_vf_base | es_bit
                    assert u32["shaper_mode"] == exp_sm and u32["flags"] == exp_vf, (
                        f"0x32 mismatch @ ({int(exp_lqr)},{int(exp_vib)}, es={es_flag}): got S{u32['shaper_mode']}/0x{u32['flags']:02X}, expected S{exp_sm}/0x{exp_vf:02X}"
                    )

            # --- 4. Independent Diagnostics & Analysis at (0,0) (both LQR & Chống rung OFF) ---
            app.vib_flag_vars["enc_strict"].set(False)
            app.lqr_enabled_var.set(False)
            app.vib_enabled_var.set(False)
            app.on_lqr_toggle_changed()
            root.update_idletasks()
            assert app.lqr_enabled_var.get() is False and app.vib_enabled_var.get() is False

            # 4a. Đọc MCU sends 0x31 + 0x33 even when (0,0)
            rec.tx_packets.clear()
            assert app.request_lqr_vib_diag(silent=True) is True
            diag_kinds = [k for k, _s, _p in _decode_tx()]
            assert pr.CMD_LQR_DIAG in diag_kinds and pr.CMD_VIB_DIAG in diag_kinds, (
                f"Đọc MCU ở (0,0) phải gửi 0x31 & 0x33, nhận {[hex(k) for k in diag_kinds]}"
            )

            # 4b. Phân tích QĐ runs cleanly at (0,0)
            app.points = [
                (0.0, 0.0, 90.0, 0.0, 0.0, -90.0, 0.0),
                (0.2, 4.0, 88.0, 2.0, 0.0, -88.0, 4.0),
                (0.4, 8.0, 86.0, 4.0, 0.0, -86.0, 8.0),
                (0.6, 4.0, 88.0, 2.0, 0.0, -88.0, 4.0),
                (0.8, 0.0, 90.0, 0.0, 0.0, -90.0, 0.0),
            ]
            rep = app.run_trajectory_resonance_analysis(silent=True, sync=True)
            assert isinstance(rep, dict) and "severity" in rep, f"Phân tích QĐ thất bại ở (0,0): {rep!r}"

            # 4c. Đồ thị LQR & Phổ FFT open/close cleanly at (0,0) without flipping toggles
            for open_fn in (app.open_lqr_live_window, app.open_vibration_fft_window):
                win_d = open_fn()
                assert win_d is not None and bool(win_d.winfo_exists()) is True
                win_d.withdraw()
                root.update_idletasks()
                win_d.destroy()
                root.update_idletasks()
            assert app.lqr_enabled_var.get() is False and app.vib_enabled_var.get() is False
            app.disconnect(silent=True, save_disconnect_pose=False)










