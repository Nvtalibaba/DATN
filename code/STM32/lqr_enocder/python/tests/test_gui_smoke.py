# -*- coding: utf-8 -*-
"""Headless GUI Smoke, Static Compliance, Zero-TX Safety, and Layout Tests for realtime_gon.py.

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
REALTIME_GON_PATH = PYTHON_DIR / "realtime_gon.py"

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
    import realtime_gon as rg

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
        gc.collect()


# ---------------------------------------------------------------------------
# 1. Static AST, Forbidden Blockers, ISA-101 Palette & Cold Importtime
# ---------------------------------------------------------------------------

class TestRealtimeGonStaticCompliance:
    def test_ast_parse_clean_and_core_symbols(self):
        assert REALTIME_GON_PATH.is_file(), f"Không tìm thấy {REALTIME_GON_PATH}"
        src = REALTIME_GON_PATH.read_text(encoding="utf-8")
        tree = ast.parse(src, filename=str(REALTIME_GON_PATH))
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
        assert hits == [], f"Phát hiện chốt chặn giả lập bị cấm trong realtime_gon.py: {hits}"

    def test_zero_forbidden_rainbow_ui_button_colors(self):
        """ISA-101: cấm 5 mã màu cầu vồng trên mọi nút bấm Tkinter (không áp đặt lên đường cong Matplotlib)."""
        forbidden_colors = {"#7c3aed", "#d97706", "#d94a4a", "#e5b936", "#2563eb"}
        with headless_realtime_gon_app() as (root, _app, _rec, _tb):
            bad_buttons = []
            for w in _walk_widgets(root):
                if isinstance(w, tk.Button):
                    bg = str(w.cget("bg") or "").strip().lower()
                    abg = str(w.cget("activebackground") or "").strip().lower()
                    if bg in forbidden_colors or abg in forbidden_colors:
                        bad_buttons.append((str(w.cget("text")), bg, abg))
            assert bad_buttons == [], f"Phát hiện nút bấm dùng màu cầu vồng bị cấm ISA-101: {bad_buttons}"

    def test_cold_importtime_realtime_gon_under_650ms(self):
        code = (
            f"import sys, time; sys.path.insert(0, {str(PYTHON_DIR)!r}); "
            "t0 = time.perf_counter(); import realtime_gon; "
            "print(f'{(time.perf_counter() - t0) * 1000.0:.2f}')"
        )
        out = subprocess.check_output([sys.executable, "-B", "-c", code], text=True).strip()
        elapsed_ms = float(out)
        assert elapsed_ms < 650.0, f"Cold importtime realtime_gon.py = {elapsed_ms:.1f} ms >= 650 ms"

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
    def test_instantiation_core_frames_failsafe_and_isa101_colors(self):
        with headless_realtime_gon_app() as (root, app, _rec, _tb):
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

            # Core control widgets must exist
            for attr in (
                "btn_scan",
                "btn_connect",
                "btn_import",
                "btn_check",
                "btn_compute",
                "btn_simulate",
                "btn_clear",
                "btn_on",
                "btn_brake",
                "btn_set_home",
                "btn_run_qd",
                "btn_pause",
                "btn_resume",
                "btn_home",
                "btn_bypass",
                "chk_shaper",
                "cmb_shaper",
            ):
                assert hasattr(app, attr), f"Thiếu widget {attr} trên RealtimeGonApp"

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
            assert str(app.btn_set_home.cget("bg")).lower() in ("#334155", "#1e3a5f")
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

    def test_zero_uart_tx_when_disconnected(self):
        with headless_realtime_gon_app() as (root, app, rec, _tb):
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

    def test_layout_geometry_1366x768_and_collapsible_sections(self):
        with headless_realtime_gon_app(width=1366, height=768) as (root, app, _rec, _tb):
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

    def test_shaper_and_advanced_config_ui_sync(self):
        with headless_realtime_gon_app() as (root, app, _rec, _tb):
            cfg0 = app.get_advanced_ui_config()
            assert cfg0["shaper_mode"] == "OFF"
            assert cfg0["enable_zvd"] is False

            app.use_zvd_var.set(True)
            app._on_shaper_check_toggled()
            root.update_idletasks()
            cfg1 = app.get_advanced_ui_config()
            assert cfg1["enable_zvd"] is True
            assert cfg1["shaper_mode"] in ("ZVD", "EI")

            # Cycle through all shaper combobox choices cleanly
            for choice in tuple(app.cmb_shaper.cget("values")):
                app.shaper_mode_var.set(choice)
                app._on_shaper_combo_selected()
                root.update_idletasks()
                cfg = app.get_advanced_ui_config()
                assert isinstance(cfg, dict)

    def test_clean_teardown_no_dangling_after_or_threads(self):
        import realtime_gon as rg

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

    def test_lqr_and_enhanced_antivibration_ui_controls_present(self):
        """Strict QA check: verifies Deep-LQR V6 (Encoder/No-Enc) & Anti-Vibration UI controls exist.
        Fails loudly until @PyDev finishes integrating them into realtime_gon.py!
        """
        lqr_pat = re.compile(r"(lqr|torsion|backlash|preview|mlp|dob|no_enc|noenc)", re.I)
        with headless_realtime_gon_app() as (root, app, rec, _tb):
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
                "[PENDING @PyDev] realtime_gon.py chưa có cụm điều khiển giao diện Deep-LQR V6 "
                "(Encoder/No-Encoder, MLP/Torsion/Backlash/Preview, chống rung nâng cao)."
            )
            # Ensure inspecting/building LQR UI still sends zero UART packets while disconnected
            assert len(rec.tx_packets) == 0
