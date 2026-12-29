# -*- coding: utf-8 -*-
"""Tab 6 — Quay trục K6 độc lập (1..80 vòng/s & Chu trình tự động) trong `robot_control.py` (ISA-101 Light).

Dùng chung cổng COM `app.link` của `robot_control.py`, chạy HOÀN TOÀN ĐỘC LẬP (không cần HOME):
- Tự tạm tắt LQR (0x30), Chống rung (0x32), Soft-Limits (0x36 nếu FW >= v515), đặt Feed=1000‰ (0x28),
  tự kích hoạt an toàn EN(0x3F) -> 60 ms -> BRAKE(1) -> 80 ms -> ARM(1) khi chưa bật.
- Phát `ROBOT_PVT (0x26)` chu kỳ 20 ms (`dt_slots = 8000`) giữ đệm 6..10 đoạn, trần cứng 200,000 Hz
  (kẹp an toàn 198,000 Hz, gia tốc <= 190,000 Hz/s, kiểm đỉnh Hermite), mặc định 4000 PPR, tự phát hiện lệch DIP.
- Tự động khôi phục lại LQR / Chống rung / Soft-Limits / Feed cũ ngay khi dừng êm hoặc kết thúc chu trình.
"""
from __future__ import annotations

import math
import queue
import struct
import threading
import time
import tkinter as tk
from collections import deque
from contextlib import suppress
from tkinter import ttk
from typing import Any

from modules import hmi_lqr_vib_panels as _hmi
from modules import protocol as _proto

# Hằng số giao thức & giới hạn phần cứng trục K6 (khớp main.c v1_5 / v1_6 = 200 kHz)
DT_S = 0.020
DT_SLOTS = 8000  # 20 ms @ 400 kHz (2.5 us/slot)
HW_MAX_STEP_HZ = 200000.0
SAFE_MAX_STEP_HZ = 198000.0
SAFE_MAX_ACCEL_HZ_S = 190000.0
MAX_ACCEL_RPS2 = 200.0
K6_ENC_CPR = 4000.0
DEFAULT_PPR = 4000
PPR_CHOICES = (400, 500, 600, 800, 1000, 1600, 2000, 4000)
QUICK_SPEEDS = (1, 5, 10, 20, 40, 60, 80)
QUEUE_LOW = 6
QUEUE_HIGH = 10

CLR_BG = _hmi.ISA_BG_WINDOW
CLR_CARD = _hmi.ISA_BG_CARD
CLR_HDR = _hmi.ISA_BG_SURFACE
CLR_BDR = _hmi.ISA_BORDER_CARD
CLR_TXT = _hmi.ISA_TEXT_PRIMARY
CLR_SUB = _hmi.ISA_TEXT_SECONDARY
CLR_MUTED = _hmi.ISA_TEXT_MUTED
CLR_BLUE = _hmi.ISA_ACCENT
CLR_TEAL = "#0f766e"
CLR_GREEN = _hmi.ISA_READY_GREEN
CLR_RED = _hmi.ISA_ALARM_RED
CLR_AMBER = "#b45309"


def detect_dip_mismatch(v_cmd_rps: float, v_enc_rps: float, ppr: int) -> str:
    """Phát hiện tự động lệch DIP switch driver K6 so với PPR đang chọn trên giao diện."""
    ac, ae = abs(float(v_cmd_rps)), abs(float(v_enc_rps))
    if ac < 2.0 or ae < 0.4:
        return ""
    ratio = ac / ae
    if 0.74 <= ratio <= 1.35:
        return ""
    est_raw = float(ppr) * ratio
    nearest = min(PPR_CHOICES, key=lambda c: abs(c - est_raw))
    est_ppr = nearest if abs(nearest - est_raw) <= 0.18 * nearest else max(200, int(round(est_raw / 100.0) * 100))
    return f"⚠ Lệch tỉ lệ! Encoder đo {ae:.2f} v/s vs lệnh {ac:.2f} v/s — DIP driver K6 thực tế khoảng {est_ppr} PPR!"


def hermite_peak_hz(dp: int, v0_hz: float, v1_hz: float, dt_s: float = DT_S) -> float:
    """Tính vận tốc đỉnh tức thời (Hz) của đường cong Cubic Hermite trên 1 đoạn PVT."""
    peak = max(abs(float(v0_hz)), abs(float(v1_hz)))
    if dt_s <= 0.0:
        return peak
    v0_s = float(v0_hz) * dt_s
    v1_s = float(v1_hz) * dt_s
    a = 3.0 * (v0_s + v1_s - 2.0 * float(dp))
    b = 2.0 * (3.0 * float(dp) - 2.0 * v0_s - v1_s)
    if abs(a) > 1e-12:
        u = -b / (2.0 * a)
        if 0.0 < u < 1.0:
            peak = max(peak, abs((a * u * u + b * u + v0_s) / dt_s))
    return peak


class K6RampGenerator:
    """Bộ tạo đoạn PVT 20 ms tăng/giảm tốc mượt, 0 trôi xung, bảo đảm <= 200,000 Hz & <= 190,000 Hz/s."""

    def __init__(self) -> None:
        self.cur_rps: float = 0.0
        self.frac_steps: float = 0.0

    def reset(self) -> None:
        self.cur_rps = 0.0
        self.frac_steps = 0.0

    @staticmethod
    def max_safe_rps(ppr: int) -> float:
        return SAFE_MAX_STEP_HZ / max(1.0, float(ppr))

    @staticmethod
    def max_hw_rps(ppr: int) -> float:
        return HW_MAX_STEP_HZ / max(1.0, float(ppr))

    def next_segment(
        self,
        goal_rps: float,
        ppr: int,
        accel_rps2: float,
        *,
        dt_s: float = DT_S,
        dt_slots: int = DT_SLOTS,
        max_accel_hz_s: float = SAFE_MAX_ACCEL_HZ_S,
    ) -> dict[str, Any]:
        ppr_f = max(200.0, float(ppr))
        acc_rps2 = min(max(0.5, float(accel_rps2)), float(max_accel_hz_s) / ppr_f)
        max_rps = SAFE_MAX_STEP_HZ / ppr_f
        goal_clamped = max(-max_rps, min(max_rps, float(goal_rps)))

        v0_rps = max(-max_rps, min(max_rps, float(self.cur_rps)))
        dv_max = acc_rps2 * dt_s
        diff = goal_clamped - v0_rps
        v1_rps = goal_clamped if abs(diff) <= dv_max else (v0_rps + math.copysign(dv_max, diff))

        v0_hz = max(-SAFE_MAX_STEP_HZ, min(SAFE_MAX_STEP_HZ, v0_rps * ppr_f))
        v1_hz = max(-SAFE_MAX_STEP_HZ, min(SAFE_MAX_STEP_HZ, v1_rps * ppr_f))

        raw_dp = 0.5 * (v0_hz + v1_hz) * dt_s + self.frac_steps
        dp = int(round(raw_dp))
        max_dp = int(math.floor(SAFE_MAX_STEP_HZ * dt_s))
        dp = max(-max_dp, min(max_dp, dp))

        peak_hz = hermite_peak_hz(dp, v0_hz, v1_hz, dt_s)
        while peak_hz > HW_MAX_STEP_HZ - 50.0 and dp != 0:
            dp -= 1 if dp > 0 else -1
            peak_hz = hermite_peak_hz(dp, v0_hz, v1_hz, dt_s)

        self.frac_steps = raw_dp - float(dp)
        if abs(self.frac_steps) > 1.5:
            self.frac_steps = math.copysign(0.5, self.frac_steps)
        if v1_hz == 0.0 and dp == 0:
            self.frac_steps = 0.0

        self.cur_rps = v1_hz / ppr_f
        payload = _proto.pvt_payload(dt_slots, (0, 0, 0, 0, 0, dp), (0.0, 0.0, 0.0, 0.0, 0.0, v0_hz), (0.0, 0.0, 0.0, 0.0, 0.0, v1_hz))
        return {
            "dt_slots": dt_slots,
            "dp": dp,
            "v0_hz": v0_hz,
            "v1_hz": v1_hz,
            "v1_rps": self.cur_rps,
            "peak_hz": peak_hz,
            "accel_hz_s": abs(v1_hz - v0_hz) / max(dt_s, 1e-9),
            "payload": payload,
            "at_zero": (v0_hz == 0.0 and v1_hz == 0.0 and dp == 0),
        }


class K6CycleProfile:
    """Bộ lập lịch chu trình tự động 5 pha (Khởi động -> Tăng -> Giữ -> Giảm -> Kết thúc) từng bước 20 ms."""

    def __init__(
        self,
        *,
        v_start_rps: float,
        v_peak_rps: float,
        t_up_s: float,
        t_hold_s: float,
        t_down_s: float,
        stop_at_end: bool,
        direction: int,
        ppr: int,
        dt_s: float = DT_S,
    ) -> None:
        self.dt_s = float(dt_s)
        self.ppr = max(200, int(ppr))
        self.direction = 1 if int(direction) >= 0 else -1
        self.stop_at_end = bool(stop_at_end)

        max_rps = K6RampGenerator.max_safe_rps(self.ppr)
        self.v_start_mag = min(max(0.1, min(80.0, float(v_start_rps))), max_rps)
        self.v_peak_mag = min(max(0.1, min(80.0, float(v_peak_rps))), max_rps)
        self.vs = self.direction * self.v_start_mag
        self.vp = self.direction * self.v_peak_mag

        dv_hz = abs(self.vp - self.vs) * float(self.ppr)
        min_ramp_s = dv_hz / SAFE_MAX_ACCEL_HZ_S if dv_hz > 0.0 else 0.0
        eff_up_s = max(0.2, min(3600.0, float(t_up_s)), min_ramp_s)
        eff_down_s = max(0.2, min(3600.0, float(t_down_s)), min_ramp_s)
        eff_hold_s = max(0.0, min(3600.0, float(t_hold_s)))

        self.n_up = max(1, int(round(eff_up_s / self.dt_s)))
        self.n_hold = max(0, int(round(eff_hold_s / self.dt_s)))
        self.n_down = max(1, int(round(eff_down_s / self.dt_s)))
        self.total_main_steps = max(1, self.n_up + self.n_hold + self.n_down)

        self.phase = "PRE_START"
        self.step_in_phase = 0
        self.done_main_steps = 0

    def progress_info(self) -> tuple[str, float]:
        pct = min(100.0, 100.0 * float(self.done_main_steps) / float(self.total_main_steps))
        if self.phase == "PRE_START":
            return f"Khởi động: tăng mượt tới {self.v_start_mag:.1f} v/s...", 0.0
        if self.phase == "RAMP_UP":
            return f"Tăng tốc: {self.step_in_phase * self.dt_s:.1f} / {self.n_up * self.dt_s:.1f} s", pct
        if self.phase == "HOLD":
            return f"Giữ tốc: {self.step_in_phase * self.dt_s:.1f} / {self.n_hold * self.dt_s:.1f} s", pct
        if self.phase == "RAMP_DOWN":
            return f"Giảm tốc: {self.step_in_phase * self.dt_s:.1f} / {self.n_down * self.dt_s:.1f} s", pct
        return "Hoàn tất chu trình!", 100.0

    def next_segment(self, ramp: K6RampGenerator, accel_rps2: float) -> tuple[dict[str, Any] | None, str, float, bool]:
        if self.phase == "PRE_START":
            if abs(ramp.cur_rps - self.vs) <= 1e-6:
                self.phase = "RAMP_UP"
                self.step_in_phase = 0
            else:
                seg = ramp.next_segment(self.vs, self.ppr, accel_rps2, dt_s=self.dt_s)
                if abs(ramp.cur_rps - self.vs) <= 1e-6:
                    self.phase = "RAMP_UP"
                    self.step_in_phase = 0
                lbl, pct = self.progress_info()
                return seg, lbl, pct, False

        if self.phase == "RAMP_UP":
            self.step_in_phase += 1
            self.done_main_steps += 1
            u = float(self.step_in_phase) / float(self.n_up)
            goal = self.vs + (self.vp - self.vs) * u
            acc_req = abs(self.vp - self.vs) / (self.n_up * self.dt_s) + 1.0
            seg = ramp.next_segment(goal, self.ppr, max(accel_rps2, acc_req), dt_s=self.dt_s)
            lbl, pct = self.progress_info()
            if self.step_in_phase >= self.n_up:
                self.phase = "HOLD" if self.n_hold > 0 else "RAMP_DOWN"
                self.step_in_phase = 0
            return seg, lbl, pct, False

        if self.phase == "HOLD":
            self.step_in_phase += 1
            self.done_main_steps += 1
            seg = ramp.next_segment(self.vp, self.ppr, max(accel_rps2, 50.0), dt_s=self.dt_s)
            lbl, pct = self.progress_info()
            if self.step_in_phase >= self.n_hold:
                self.phase = "RAMP_DOWN"
                self.step_in_phase = 0
            return seg, lbl, pct, False

        if self.phase == "RAMP_DOWN":
            self.step_in_phase += 1
            self.done_main_steps += 1
            u = float(self.step_in_phase) / float(self.n_down)
            goal = self.vp + (self.vs - self.vp) * u
            acc_req = abs(self.vp - self.vs) / (self.n_down * self.dt_s) + 1.0
            seg = ramp.next_segment(goal, self.ppr, max(accel_rps2, acc_req), dt_s=self.dt_s)
            lbl, pct = self.progress_info()
            finished = False
            if self.step_in_phase >= self.n_down:
                self.phase = "DONE"
                finished = True
            return seg, lbl, pct, finished

        return None, "Hoàn tất chu trình!", 100.0, True


# ---------------------------------------------------------------------------
# BỘ CHẠY NỀN ĐỘC LẬP DÙNG CHUNG `app.link` (KHÔNG MỞ CỔNG COM THỨ 2)
# ---------------------------------------------------------------------------
class K6SharedLinkRunner:
    """Bơm PVT 20 ms trục K6 qua `app.link.send(...)`, giữ đệm 6..10 đoạn & tự khôi phục cấu hình cũ."""

    def __init__(self, app, on_ui_event, *, sleep_fn=None) -> None:
        self.app = app
        self._on_ui_event = on_ui_event
        self._sleep = sleep_fn if sleep_fn is not None else time.sleep

        self._lock = threading.Lock()
        self._abort_ev = threading.Event()
        self._cmd_q: queue.Queue = queue.Queue()
        self._thread: threading.Thread | None = None

        self.target_rps: float = 10.0
        self.direction: int = 1
        self.ppr: int = DEFAULT_PPR
        self.accel_rps2: float = 20.0
        self.ramp = K6RampGenerator()

        # Theo dõi gói do K6 gửi để không spam log Tab 1 và tính chính xác in_flight
        self._seq_lock = threading.Lock()
        self._owned_seqs: set[int] = set()
        self._unacked_pvt_seqs: set[int] = set()

        # Dữ liệu sống cập nhật từ STATUS của app
        self._queued_mcu: int = 0
        self._faults: int = 0
        self._mcu_on: bool = False
        self._mcu_brake: bool = False
        self._last_enc6: int | None = None
        self._last_up_ms: int | None = None
        self._last_enc_move_t: float = time.monotonic()
        self.enc_rps_ema: float = 0.0
        self.state: str = "IDLE"
        self.cur_step_hz: float = 0.0
        self.cycle_text: str = "Sẵn sàng chạy chu trình."
        self.cycle_pct: float = 0.0
        self._armed_grace_until: float = 0.0
        self._saved_cfg: dict[str, Any] | None = None

    def is_running(self) -> bool:
        return bool(self._thread is not None and self._thread.is_alive())

    def update_params(self, *, target_rps=None, direction=None, ppr=None, accel_rps2=None) -> None:
        with self._lock:
            if target_rps is not None:
                self.target_rps = max(0.1, min(80.0, float(target_rps)))
            if direction is not None:
                self.direction = 1 if int(direction) >= 0 else -1
            if ppr is not None:
                self.ppr = max(200, int(ppr))
            if accel_rps2 is not None:
                self.accel_rps2 = max(2.0, min(MAX_ACCEL_RPS2, float(accel_rps2)))

    def _send_via_link(self, kind: int, payload: bytes, *, is_pvt: bool = False) -> int | None:
        link = getattr(self.app, "link", None)
        if link is None or not link.is_open:
            return None
        seq = link.send(int(kind), bytes(payload), track_retry=False)
        if seq is not None:
            s_i = int(seq)
            with self._seq_lock:
                self._owned_seqs.add(s_i)
                if len(self._owned_seqs) > 128:
                    self._owned_seqs.clear()
                    self._owned_seqs.add(s_i)
                if is_pvt:
                    self._unacked_pvt_seqs.add(s_i)
        return seq

    def consume_ack_nack(self, accepted: bool, seq: int, payload: bytes) -> bool:
        """Nhận ACK/NACK cho các gói do Tab 6 gửi để không làm nhiễu bảng pending/log Tab 1."""
        s_i = int(seq)
        with self._seq_lock:
            if s_i not in self._owned_seqs:
                return False
            self._owned_seqs.discard(s_i)
            self._unacked_pvt_seqs.discard(s_i)
        if not accepted:
            code = int(payload[0]) if payload else 0
            if code != _proto.NACK_QUEUE_FULL:
                self._on_ui_event(("nack", _proto.decode_nack_reason(payload)))
        return True

    def on_status(self, uptime_ms: int, enc6: int, queued: int, flags: int, faults: int, on_en: bool, brake_rel: bool) -> None:
        del flags
        now = time.monotonic()
        self._queued_mcu = int(queued)
        self._faults = int(faults)
        self._mcu_on = bool(on_en)
        self._mcu_brake = bool(brake_rel)

        if self._last_enc6 is not None and self._last_up_ms is not None:
            dt_ms = (int(uptime_ms) - self._last_up_ms) & 0xFFFFFFFF
            if 1 <= dt_ms <= 500:
                d_enc = int(enc6) - self._last_enc6
                inst_rps = float(d_enc) / (K6_ENC_CPR * (dt_ms * 1e-3))
                self.enc_rps_ema = 0.25 * inst_rps + 0.75 * self.enc_rps_ema
                if d_enc != 0:
                    self._last_enc_move_t = now
                elif (now - self._last_enc_move_t) > 0.16 and abs(self.enc_rps_ema) < 0.02:
                    self.enc_rps_ema = 0.0
        self._last_enc6 = int(enc6)
        self._last_up_ms = int(uptime_ms)

        # Kiểm tra an toàn phần cứng khi K6 đang chạy:
        # - Lỗi cứng E-STOP / Encoder (0xC0) ngắt tức thì kể cả trong lúc khởi động.
        # - Kiểm tra ON/BRAKE chỉ bật sau khi hết thời gian chờ _armed_grace_until (tránh tự hủy khi đang tuần tự EN -> BRAKE -> ARM).
        if self.is_running():
            hard_fault = (int(faults) & 0xC0) != 0
            state_lost = (now >= self._armed_grace_until) and ((not self._mcu_on) or (not self._mcu_brake))
            if hard_fault or state_lost:
                why = (
                    "STM32 kích E-STOP"
                    if (int(faults) & 0x40)
                    else ("STM32 báo lỗi Encoder (0x80)" if (int(faults) & 0x80) else "STM32 đã tắt ON hoặc khóa PHANH PB14")
                )
                self._abort_ev.set()
                self._on_ui_event(("mcu_abort", f"Đã tự dừng K6 an toàn: {why}."))

        self._on_ui_event(("telemetry", self.ramp.cur_rps, self.enc_rps_ema, self.cur_step_hz, self._queued_mcu, self.state, self._faults, self.cycle_text, self.cycle_pct))

    def start_session(self, saved_cfg: dict[str, Any], *, cycle_cfg: dict[str, Any] | None = None) -> None:
        if self.is_running():
            if cycle_cfg is not None:
                self._cmd_q.put(("START_CYCLE", dict(cycle_cfg)))
            else:
                self._cmd_q.put(("START_MANUAL", None))
            return

        self._abort_ev.clear()
        while True:
            try:
                self._cmd_q.get_nowait()
            except queue.Empty:
                break
        with self._seq_lock:
            self._owned_seqs.clear()
            self._unacked_pvt_seqs.clear()
        self.ramp.reset()
        self._saved_cfg = dict(saved_cfg)
        # Đặt cửa sổ chờ trước khi mở luồng để STATUS đến trong lúc tuần tự EN->BRAKE->ARM không tự hủy phiên K6
        self._armed_grace_until = time.monotonic() + 1.20
        self._thread = threading.Thread(target=self._run_loop, args=(dict(saved_cfg), cycle_cfg), daemon=True)
        self._thread.start()

    def request_soft_stop(self) -> None:
        if self.is_running():
            self._cmd_q.put(("SOFT_STOP", None))

    def force_stop(self, *, restore_cfg: bool = False) -> None:
        self._abort_ev.set()
        th = self._thread
        if th is not None and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=0.5)
        self._thread = None
        self.state = "IDLE"
        self.cur_step_hz = 0.0
        self.ramp.reset()
        with self._seq_lock:
            self._owned_seqs.clear()
            self._unacked_pvt_seqs.clear()
        self.app._k6_speed_active = False
        if getattr(self.app, "_active_motion_mode", "") == "k6_speed":
            self.app._active_motion_mode = "idle"
        if restore_cfg:
            self._on_ui_event(("restore_done", self._saved_cfg, True, "Đã dừng K6."))

    def _send_startup_commands(self, snap: dict[str, Any]) -> None:
        """Tắt tạm LQR/Chống rung/Soft-Limits, đặt Feed=1000‰, tự bật EN/BRAKE/ARM nếu chưa sẵn sàng."""
        self._send_via_link(_proto.CMD_LQR_CONFIG, _proto.lqr_config_payload(mode=0, flags=0, gain_scale=1.0, axis_kp_milli=(1000,) * 6))
        self._send_via_link(_proto.CMD_VIB_CONFIG, _proto.vib_config_payload(shaper_mode=0, flags=0))
        if int(snap.get("app_version", 0) or 0) >= 515:
            self._send_via_link(_proto.CMD_SOFT_LIMITS_CONFIG, _proto.soft_limits_config_payload(enable=False))
        self._send_via_link(_proto.FEED_OVERRIDE, _proto.feed_override_payload(1000))
        if snap.get("need_en", True):
            self._send_via_link(_proto.ENABLE, _proto.enable_payload(0x3F))
            self._sleep(0.060)
        if snap.get("need_brake", True):
            self._send_via_link(_proto.BRAKE, _proto.brake_payload(True))
            self._sleep(0.080)
        if snap.get("need_arm", True):
            self._send_via_link(_proto.ARM, _proto.arm_payload(True))
            self._sleep(0.040)

    def _run_loop(self, snap: dict[str, Any], init_cycle_cfg: dict[str, Any] | None) -> None:
        restore_on_exit = True
        exit_msg = "Đã dừng êm K6 về 0 vòng/s và khôi phục cấu hình."
        cycle: K6CycleProfile | None = None
        try:
            self._send_startup_commands(snap)
            self._armed_grace_until = time.monotonic() + 0.50

            if init_cycle_cfg is not None:
                with self._lock:
                    d_sgn, ppr_cur = self.direction, self.ppr
                cycle = K6CycleProfile(
                    v_start_rps=init_cycle_cfg["v_start"],
                    v_peak_rps=init_cycle_cfg["v_peak"],
                    t_up_s=init_cycle_cfg["t_up"],
                    t_hold_s=init_cycle_cfg["t_hold"],
                    t_down_s=init_cycle_cfg["t_down"],
                    stop_at_end=init_cycle_cfg["stop_at_end"],
                    direction=d_sgn,
                    ppr=ppr_cur,
                )
                self.state = "CYCLE"
                self.cycle_text, self.cycle_pct = cycle.progress_info()
                self._on_ui_event(("state", "CYCLE", f"Đang chạy chu trình K6: {cycle.v_start_mag:g} → {cycle.v_peak_mag:g} → {cycle.v_start_mag:g} v/s."))
            else:
                self.state = "RUNNING"
                self._on_ui_event(("state", "RUNNING", "Đang quay K6 độc lập (đã tạm tắt LQR / Chống rung / Soft-Limits)."))

            while not self._abort_ev.is_set():
                link = getattr(self.app, "link", None)
                if link is None or not link.is_open:
                    restore_on_exit = False
                    exit_msg = "Đã dừng K6 do mất kết nối COM."
                    break

                # Xử lý lệnh đổi chế độ khi đang chạy
                while True:
                    try:
                        cmd, arg = self._cmd_q.get_nowait()
                    except queue.Empty:
                        break
                    if cmd == "SOFT_STOP":
                        cycle = None
                        self.state = "STOPPING"
                        self.cycle_text = "Đang giảm tốc êm về 0 vòng/s..."
                        self._on_ui_event(("state", "STOPPING", "Đang giảm tốc êm K6 về 0 vòng/s..."))
                    elif cmd == "START_MANUAL":
                        cycle = None
                        self.state = "RUNNING"
                        self._on_ui_event(("state", "RUNNING", "Đang quay K6 theo vận tốc mục tiêu (chế độ tay)."))
                    elif cmd == "START_CYCLE" and isinstance(arg, dict):
                        with self._lock:
                            d_sgn, ppr_cur = self.direction, self.ppr
                        cycle = K6CycleProfile(
                            v_start_rps=arg["v_start"],
                            v_peak_rps=arg["v_peak"],
                            t_up_s=arg["t_up"],
                            t_hold_s=arg["t_hold"],
                            t_down_s=arg["t_down"],
                            stop_at_end=arg["stop_at_end"],
                            direction=d_sgn,
                            ppr=ppr_cur,
                        )
                        self.state = "CYCLE"
                        self.cycle_text, self.cycle_pct = cycle.progress_info()
                        self._on_ui_event(("state", "CYCLE", f"Đang chạy chu trình K6: {cycle.v_start_mag:g} → {cycle.v_peak_mag:g} → {cycle.v_start_mag:g} v/s."))

                with self._lock:
                    t_rps, d_sgn, ppr_cur, acc_cur = self.target_rps, self.direction, self.ppr, self.accel_rps2

                with self._seq_lock:
                    unacked = len(self._unacked_pvt_seqs)
                q_mcu = max(int(self._queued_mcu), int(getattr(link, "_mcu_queued_bg", 0) or 0))
                in_flight = q_mcu + unacked

                finished_stop = False
                while in_flight < QUEUE_HIGH and not self._abort_ev.is_set():
                    if self.state == "CYCLE" and cycle is not None:
                        seg, self.cycle_text, self.cycle_pct, cyc_done = cycle.next_segment(self.ramp, acc_cur)
                        if seg is not None:
                            self.cur_step_hz = float(seg["v1_hz"])
                            if self._send_via_link(_proto.PVT, seg["payload"], is_pvt=True) is None:
                                restore_on_exit = False
                                finished_stop = True
                                break
                            in_flight += 1
                        if cyc_done:
                            stop_after = cycle.stop_at_end
                            v_hold = cycle.v_start_mag
                            cycle = None
                            self.cycle_pct = 100.0
                            if stop_after:
                                self.state = "STOPPING"
                                self.cycle_text = "Hoàn tất chu trình — đang dừng êm về 0 v/s..."
                                self._on_ui_event(("state", "STOPPING", self.cycle_text))
                            else:
                                with self._lock:
                                    self.target_rps = v_hold
                                self.state = "RUNNING"
                                self.cycle_text = f"Hoàn tất chu trình — giữ quay đều {v_hold:g} v/s."
                                self._on_ui_event(("state", "RUNNING", self.cycle_text))
                            break
                    else:
                        goal = (d_sgn * t_rps) if self.state == "RUNNING" else 0.0
                        seg = self.ramp.next_segment(goal, ppr_cur, acc_cur)
                        self.cur_step_hz = float(seg["v1_hz"])
                        if self.state == "STOPPING" and seg["at_zero"]:
                            finished_stop = True
                            break
                        if self._send_via_link(_proto.PVT, seg["payload"], is_pvt=True) is None:
                            restore_on_exit = False
                            finished_stop = True
                            break
                        in_flight += 1
                        if in_flight >= QUEUE_LOW and self.state == "STOPPING" and abs(seg["v1_rps"]) < 1e-6:
                            break

                self._on_ui_event(("telemetry", self.ramp.cur_rps, self.enc_rps_ema, self.cur_step_hz, q_mcu, self.state, self._faults, self.cycle_text, self.cycle_pct))

                if finished_stop:
                    # Chờ đệm STM32 xả về 0 và cờ firmware_moving tắt (tối đa 0.8 s) trước khi khôi phục cấu hình cũ
                    t_wait = time.monotonic() + 0.80
                    while time.monotonic() < t_wait and not self._abort_ev.is_set():
                        q_now = max(int(self._queued_mcu), int(getattr(link, "_mcu_queued_bg", 0) or 0))
                        if q_now == 0 and not bool(getattr(self.app, "firmware_moving", False)):
                            break
                        self._sleep(0.020)
                    if "Hoàn tất chu trình" in self.cycle_text:
                        self.cycle_text = "Hoàn tất chu trình! Đã dừng êm về 0 v/s."
                    break

                self._sleep(0.008)

            if self._abort_ev.is_set():
                restore_on_exit = False
                exit_msg = "Đã dừng K6."
        except Exception as exc:
            restore_on_exit = False
            exit_msg = f"Lỗi luồng K6: {exc}"
        finally:
            self.state = "IDLE"
            self.cur_step_hz = 0.0
            self.ramp.reset()
            self._on_ui_event(("restore_done", snap, restore_on_exit, exit_msg))


# ---------------------------------------------------------------------------
# GIAO DIỆN TAB 6 (ISA-101 LIGHT 2 CỘT CÂN XỨNG TRONG `robot_control.py`)
# ---------------------------------------------------------------------------
class _K6SpeedTabController:
    def __init__(self, app, parent) -> None:
        self.app = app
        self.root = app.root
        self.outer = tk.Frame(parent, bg=CLR_BG)
        self._ui_q: queue.Queue = queue.Queue()
        self._direction = 1
        self._state = "IDLE"
        self._dip_warn_msg = ""
        self._poll_after_id = None
        self._chart_hist: deque[tuple[float, float, float]] = deque(maxlen=200)
        self._last_chart_push_t: float = 0.0
        self._dip_row_widgets: dict[int, tuple[tk.Label, ...]] = {}
        self.cvs_k6_vel: tk.Canvas | None = None

        self.runner = K6SharedLinkRunner(app, self._enqueue_ui_event)
        self._build_ui()
        self._schedule_ui_pump()

    def _enqueue_ui_event(self, ev: tuple) -> None:
        with suppress(Exception):
            self._ui_q.put_nowait(ev)

    def _schedule_ui_pump(self) -> None:
        if getattr(self.app, "_closed", False):
            return
        with suppress(Exception):
            self._poll_after_id = self.root.after(45, self._drain_ui_events)

    def _mk_btn(self, parent, text, cmd, *, bg=CLR_HDR, fg=CLR_TXT, bold=False, padx=8, pady=3, size=9):
        return tk.Button(
            parent,
            text=text,
            command=cmd,
            bg=bg,
            fg=fg,
            activebackground=bg,
            activeforeground=fg,
            font=("Segoe UI", size, "bold" if bold else "normal"),
            relief="solid",
            bd=1,
            cursor="hand2",
            padx=padx,
            pady=pady,
        )

    def _mk_card(self, parent, title: str):
        outer = tk.Frame(parent, bg=CLR_CARD, highlightbackground=CLR_BDR, highlightthickness=1)
        tk.Label(outer, text=title, bg=CLR_HDR, fg=CLR_TXT, font=("Segoe UI", 8, "bold"), anchor="w", padx=8, pady=2).pack(fill="x")
        tk.Frame(outer, bg=CLR_BDR, height=1).pack(fill="x")
        body = tk.Frame(outer, bg=CLR_CARD, padx=8, pady=5)
        body.pack(fill="both", expand=True)
        return outer, body

    def _build_ui(self) -> None:
        # Banner đầu trang: chế độ độc lập + trạng thái kết nối dùng chung Tab 1
        top = tk.Frame(self.outer, bg="#eff6ff", highlightbackground="#bfdbfe", highlightthickness=1, padx=8, pady=3)
        top.pack(fill="x", padx=6, pady=(4, 4))
        self.conn_badge_var = tk.StringVar(master=self.root, value="Chưa kết nối — kết nối COM ở Tab 1")
        self.lbl_conn = tk.Label(top, textvariable=self.conn_badge_var, bg="#e2e8f0", fg=CLR_SUB, font=("Segoe UI", 8, "bold"), padx=8, pady=1)
        self.lbl_conn.pack(side="right", padx=(8, 0))
        tk.Label(
            top,
            text="Chạy độc lập — không cần HOME, tự tạm tắt LQR / Chống rung / Soft-Limit khi quay K6 và tự khôi phục khi dừng êm.",
            bg="#eff6ff",
            fg="#1e3a8a",
            font=("Segoe UI", 8, "bold"),
            anchor="w",
        ).pack(side="left", fill="x", expand=True)

        # Lưới chính 2 cột cân đối: Trái 46% (Điều khiển + Chu trình + Bảng DIP) | Phải 54% (Giám sát + Đồ thị tốc độ 20 s)
        body = tk.Frame(self.outer, bg=CLR_BG)
        body.pack(fill="both", expand=True, padx=6, pady=(0, 5))
        body.columnconfigure(0, weight=46, minsize=520)
        body.columnconfigure(1, weight=54, minsize=540)
        body.rowconfigure(0, weight=1)

        left = tk.Frame(body, bg=CLR_BG)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        left.columnconfigure(0, weight=1)
        left.rowconfigure(0, weight=0)
        left.rowconfigure(1, weight=0)
        left.rowconfigure(2, weight=1)

        # === CARD 1: ĐIỀU KHIỂN VẬN TỐC TAY ===
        c_ctrl, b_ctrl = self._mk_card(left, f"1. ĐIỀU KHIỂN VẬN TỐC KHÂU 6 (1 .. 80 vòng/s · ROBOT_PVT 0x26 · {_hmi.HMI_APP_VERSION})")
        c_ctrl.grid(row=0, column=0, sticky="ew", pady=(0, 5))

        self.speed_var = tk.DoubleVar(master=self.root, value=10.0)
        self.speed_entry_var = tk.StringVar(master=self.root, value="10.0")
        self.ppr_var = tk.StringVar(master=self.root, value=str(DEFAULT_PPR))
        self.accel_var = tk.StringVar(master=self.root, value="20")
        self.target_hdr_var = tk.StringVar(master=self.root, value="Mục tiêu: +10.0 v/s (600 RPM)")

        r_spd = tk.Frame(b_ctrl, bg=CLR_CARD)
        r_spd.pack(fill="x", pady=(0, 2))
        tk.Label(r_spd, textvariable=self.target_hdr_var, bg=CLR_CARD, fg=CLR_BLUE, font=("Segoe UI", 9, "bold")).pack(side="left")
        tk.Label(r_spd, text="v/s", bg=CLR_CARD, fg=CLR_SUB, font=("Segoe UI", 8)).pack(side="right")
        self._mk_btn(r_spd, "Áp", self.apply_speed_entry, bg=CLR_BLUE, fg="#ffffff", bold=True, padx=8, pady=1, size=8).pack(side="right", padx=(4, 4))
        self.ent_speed = ttk.Entry(r_spd, textvariable=self.speed_entry_var, width=6, justify="center", font=("Consolas", 9, "bold"))
        self.ent_speed.pack(side="right", padx=(4, 0))
        self.ent_speed.bind("<Return>", lambda _e=None: self.apply_speed_entry(), add="+")
        tk.Label(r_spd, text="Nhập (1..80):", bg=CLR_CARD, fg=CLR_SUB, font=("Segoe UI", 8, "bold")).pack(side="right")

        self.scale_speed = tk.Scale(
            b_ctrl,
            from_=1.0,
            to=80.0,
            resolution=0.5,
            orient="horizontal",
            variable=self.speed_var,
            command=self._on_slider_change,
            showvalue=False,
            bg=CLR_CARD,
            troughcolor="#dbeafe",
            activebackground=CLR_BLUE,
            highlightthickness=0,
            sliderlength=22,
            width=12,
        )
        self.scale_speed.pack(fill="x", pady=(0, 3))

        r_q = tk.Frame(b_ctrl, bg=CLR_CARD)
        r_q.pack(fill="x", pady=(0, 4))
        for i, v_q in enumerate(QUICK_SPEEDS):
            r_q.columnconfigure(i, weight=1, uniform="k6_qs")
            self._mk_btn(r_q, f"{v_q} v/s", lambda v=float(v_q): self.set_target_speed(v), padx=2, pady=1, size=8).grid(row=0, column=i, sticky="ew", padx=(0 if i == 0 else 2, 0 if i == len(QUICK_SPEEDS) - 1 else 2))

        r_cfg = tk.Frame(b_ctrl, bg=CLR_CARD)
        r_cfg.pack(fill="x", pady=(0, 5))
        tk.Label(r_cfg, text="Chiều:", bg=CLR_CARD, fg=CLR_SUB, font=("Segoe UI", 8, "bold")).pack(side="left", padx=(0, 3))
        self.btn_dir_fwd = self._mk_btn(r_cfg, "Thuận (+)", lambda: self.set_direction(1), padx=6, pady=1, size=8)
        self.btn_dir_rev = self._mk_btn(r_cfg, "Nghịch (-)", lambda: self.set_direction(-1), padx=6, pady=1, size=8)
        self.btn_dir_fwd.pack(side="left", padx=(0, 2))
        self.btn_dir_rev.pack(side="left", padx=(0, 8))

        tk.Label(r_cfg, text="PPR K6:", bg=CLR_CARD, fg=CLR_SUB, font=("Segoe UI", 8, "bold")).pack(side="left", padx=(0, 3))
        self.cmb_ppr = ttk.Combobox(r_cfg, textvariable=self.ppr_var, values=[str(p) for p in PPR_CHOICES], width=6, state="readonly", justify="center")
        self.cmb_ppr.pack(side="left", padx=(0, 8))
        self.cmb_ppr.bind("<<ComboboxSelected>>", lambda _e=None: self._sync_params(), add="+")

        tk.Label(r_cfg, text="Gia tốc (v/s²):", bg=CLR_CARD, fg=CLR_SUB, font=("Segoe UI", 8, "bold")).pack(side="left", padx=(0, 3))
        self.ent_accel = ttk.Entry(r_cfg, textvariable=self.accel_var, width=5, justify="center")
        self.ent_accel.pack(side="left")
        self.ent_accel.bind("<Return>", lambda _e=None: self._sync_params(), add="+")
        self.ent_accel.bind("<FocusOut>", lambda _e=None: self._sync_params(), add="+")

        r_act = tk.Frame(b_ctrl, bg=CLR_CARD)
        r_act.pack(fill="x")
        for i in range(3):
            r_act.columnconfigure(i, weight=1, uniform="k6_act")
        self.btn_run = self._mk_btn(r_act, "▶ CHẠY K6", self.on_run, bg=CLR_GREEN, fg="#ffffff", bold=True, pady=3, size=9)
        self.btn_soft = self._mk_btn(r_act, "|| DỪNG ÊM", self.on_soft_stop, bg="#475569", fg="#ffffff", bold=True, pady=3, size=9)
        self.btn_estop = self._mk_btn(r_act, "■ STOP KHẨN", self.on_estop, bg=CLR_RED, fg="#ffffff", bold=True, pady=3, size=9)
        self.btn_run.grid(row=0, column=0, sticky="ew", padx=(0, 3))
        self.btn_soft.grid(row=0, column=1, sticky="ew", padx=3)
        self.btn_estop.grid(row=0, column=2, sticky="ew", padx=(3, 0))

        # === CARD 2: CHU TRÌNH TỰ ĐỘNG ===
        c_cyc, b_cyc = self._mk_card(left, "2. CHU TRÌNH TỰ ĐỘNG (TĂNG → GIỮ → GIẢM THEO THỜI GIAN)")
        c_cyc.grid(row=1, column=0, sticky="ew", pady=(0, 5))

        self.cyc_v0_var = tk.StringVar(master=self.root, value="1.0")
        self.cyc_v1_var = tk.StringVar(master=self.root, value="80.0")
        self.cyc_tup_var = tk.StringVar(master=self.root, value="5.0")
        self.cyc_thold_var = tk.StringVar(master=self.root, value="5.0")
        self.cyc_tdown_var = tk.StringVar(master=self.root, value="5.0")
        self.cyc_stop_end_var = tk.BooleanVar(master=self.root, value=True)
        self.cyc_phase_var = tk.StringVar(master=self.root, value="Sẵn sàng: 1 → 80 → 1 v/s (Tăng 5 s · Giữ 5 s · Về đầu 5 s)")

        r_c1 = tk.Frame(b_cyc, bg=CLR_CARD)
        r_c1.pack(fill="x", pady=(0, 4))
        for ci_c, (lbl_c, var_c) in enumerate((("Từ (v/s)", self.cyc_v0_var), ("Lên (v/s)", self.cyc_v1_var), ("Tăng (s)", self.cyc_tup_var), ("Giữ (s)", self.cyc_thold_var), ("Về đầu (s)", self.cyc_tdown_var))):
            r_c1.columnconfigure(ci_c, weight=1, uniform="k6_c5")
            cell_c = tk.Frame(r_c1, bg=CLR_CARD)
            cell_c.grid(row=0, column=ci_c, sticky="ew", padx=(0 if ci_c == 0 else 3, 0 if ci_c == 4 else 3))
            tk.Label(cell_c, text=lbl_c, bg=CLR_CARD, fg=CLR_SUB, font=("Segoe UI", 8, "bold"), anchor="w").pack(fill="x")
            ec = ttk.Entry(cell_c, textvariable=var_c, width=6, justify="center")
            ec.pack(fill="x", pady=(1, 0))
            ec.bind("<FocusOut>", lambda _e=None: self._refresh_limit_banner(), add="+")
            ec.bind("<Return>", lambda _e=None: self._refresh_limit_banner(), add="+")

        r_c2 = tk.Frame(b_cyc, bg=CLR_CARD)
        r_c2.pack(fill="x", pady=(0, 4))
        self.chk_cyc_stop = tk.Checkbutton(r_c2, text="Dừng về 0 sau khi xong (bỏ chọn để giữ ở V đầu)", variable=self.cyc_stop_end_var, bg=CLR_CARD, fg=CLR_TXT, activebackground=CLR_CARD, selectcolor="#ffffff", font=("Segoe UI", 8, "bold"), cursor="hand2")
        self.chk_cyc_stop.pack(side="left")
        self.btn_run_cycle = self._mk_btn(r_c2, "▶ CHẠY CHU TRÌNH", self.on_run_cycle, bg=CLR_TEAL, fg="#ffffff", bold=True, padx=10, pady=2, size=8)
        self.btn_run_cycle.pack(side="right")

        tk.Label(b_cyc, textvariable=self.cyc_phase_var, bg=CLR_CARD, fg=CLR_TEAL, font=("Segoe UI", 8, "bold"), anchor="w").pack(fill="x", pady=(0, 2))
        self.prog_cycle = ttk.Progressbar(b_cyc, mode="determinate", maximum=100.0)
        self.prog_cycle.pack(fill="x")

        # === CARD 3 (TRÁI DƯỚI, weight=1): QUY ĐỔI VI BƯỚC DIP HBS57 & AN TOÀN K6 ===
        c_dip, b_dip = self._mk_card(left, "3. QUY ĐỔI VI BƯỚC (DIP HBS57) & AN TOÀN K6")
        c_dip.grid(row=2, column=0, sticky="nsew")
        b_dip.columnconfigure(0, weight=1)
        b_dip.rowconfigure(0, weight=1)

        dip_tbl = tk.Frame(b_dip, bg=CLR_BDR, bd=0)
        dip_tbl.grid(row=0, column=0, sticky="nsew", pady=(0, 4))
        dip_tbl.columnconfigure(0, weight=20, uniform="k6_dip")
        dip_tbl.columnconfigure(1, weight=32, uniform="k6_dip")
        dip_tbl.columnconfigure(2, weight=22, uniform="k6_dip")
        dip_tbl.columnconfigure(3, weight=26, uniform="k6_dip")
        for ci_h, h_txt, h_anc in ((0, "Vi bước", "center"), (1, "Trần 200 kHz", "center"), (2, "An toàn", "center"), (3, "Khuyên dùng", "w")):
            tk.Label(dip_tbl, text=h_txt, bg="#e2e8f0", fg=CLR_TXT, font=("Segoe UI", 8, "bold"), anchor=h_anc, padx=5, pady=2).grid(row=0, column=ci_h, sticky="nsew", padx=(1 if ci_h == 0 else 0, 1), pady=(1, 1))
        self._dip_row_widgets = {}
        for ri_d, (ppr_val, ppr_s, hw_s, safe_s, note_s) in enumerate((
            (4000, "4000 PPR", "50.0 v/s (3000 RPM)", "49.5 v/s", "Mặc định êm"),
            (2000, "2000 PPR", "100.0 → 80.0 v/s", "80.0 v/s", "Đủ 80 v/s (4800 RPM)"),
            (1000, "1000 PPR", "200.0 → 80.0 v/s", "80.0 v/s", "Đủ 80 v/s (dư biên)"),
            (400, "400 PPR", "500.0 → 80.0 v/s", "80.0 v/s", "Tốc cao / bước thô"),
        ), start=1):
            dip_tbl.rowconfigure(ri_d, weight=1, minsize=21)
            r_bg = CLR_CARD if (ri_d % 2 == 1) else CLR_HDR
            row_lbls = []
            for ci_d, txt_d, anc_d in ((0, ppr_s, "center"), (1, hw_s, "center"), (2, safe_s, "center"), (3, note_s, "w")):
                ld = tk.Label(dip_tbl, text=txt_d, bg=r_bg, fg=CLR_TXT, font=("Segoe UI", 8, "bold" if ci_d in (0, 2) else "normal"), anchor=anc_d, padx=5, pady=1)
                ld.grid(row=ri_d, column=ci_d, sticky="nsew", padx=(1 if ci_d == 0 else 0, 1), pady=(0, 1))
                row_lbls.append(ld)
            self._dip_row_widgets[ppr_val] = tuple(row_lbls)

        tk.Label(
            b_dip,
            text=(
                "• Khâu 6 truyền trực tiếp 1:1, Encoder motor 4000 xung/vòng — đặt PPR khớp công tắc DIP trên driver HBS57.\n"
                "• Bấm STOP KHẨN (Esc) hoặc DỪNG LỆNH trên thanh trên sẽ ngắt K6 tức thì."
            ),
            bg=CLR_HDR,
            fg=CLR_MUTED,
            font=("Segoe UI", 8),
            anchor="w",
            justify="left",
            padx=6,
            pady=3,
            highlightthickness=1,
            highlightbackground="#e2e8f0",
        ).grid(row=1, column=0, sticky="ew")

        # === CỘT PHẢI: CARD 4 — GIÁM SÁT TRỰC TIẾP & ĐỒ THỊ VẬN TỐC K6 ===
        c_mon, b_mon = self._mk_card(body, "4. GIÁM SÁT TRỰC TIẾP & ĐỒ THỊ VẬN TỐC K6 (200,000 Hz)")
        c_mon.grid(row=0, column=1, sticky="nsew")

        self.v_cmd_var = tk.StringVar(master=self.root, value="0.00 v/s  (0 RPM)")
        self.v_enc_var = tk.StringVar(master=self.root, value="0.00 v/s  (0 RPM)")
        self.hz_var = tk.StringVar(master=self.root, value="0 / 200,000 Hz")
        self.q_var = tk.StringVar(master=self.root, value="0 / 64  ·  IDLE")

        kpi_grid = tk.Frame(b_mon, bg=CLR_CARD)
        kpi_grid.pack(fill="x", pady=(0, 5))
        kpi_grid.columnconfigure(0, weight=1, uniform="k6_k2")
        kpi_grid.columnconfigure(1, weight=1, uniform="k6_k2")
        for idx_k, (ttl, var, col) in enumerate((
            ("V lệnh (PVT)", self.v_cmd_var, CLR_BLUE),
            ("V đo Encoder K6", self.v_enc_var, CLR_GREEN),
            ("Tần số xung STEP", self.hz_var, CLR_TXT),
            ("Đệm STM32 / Trạng thái", self.q_var, CLR_SUB),
        )):
            r_k, c_k = divmod(idx_k, 2)
            box = tk.Frame(kpi_grid, bg=CLR_HDR, highlightbackground=CLR_BDR, highlightthickness=1, padx=8, pady=4)
            box.grid(row=r_k, column=c_k, sticky="nsew", padx=(0 if c_k == 0 else 4, 0 if c_k == 1 else 4), pady=(0 if r_k == 0 else 4, 0))
            tk.Label(box, text=ttl, bg=CLR_HDR, fg=CLR_MUTED, font=("Segoe UI", 8, "bold"), anchor="w").pack(fill="x")
            tk.Label(box, textvariable=var, bg=CLR_HDR, fg=col, font=("Consolas", 10, "bold"), anchor="w").pack(fill="x", pady=(1, 0))

        self.warn_var = tk.StringVar(master=self.root, value="")
        self.lbl_warn = tk.Label(b_mon, textvariable=self.warn_var, bg="#eff6ff", fg="#1e3a8a", font=("Segoe UI", 8, "bold"), anchor="w", justify="left", wraplength=520, padx=7, pady=4, relief="solid", bd=1)
        self.lbl_warn.pack(fill="x", pady=(0, 5))
        b_mon.bind("<Configure>", lambda e: self.lbl_warn.configure(wraplength=max(280, e.width - 26)), add="+")

        self.status_var = tk.StringVar(master=self.root, value="Kết nối COM ở Tab 1 → bấm [▶ CHẠY K6] hoặc [▶ CHẠY CHU TRÌNH].")
        self.lbl_status = tk.Label(b_mon, textvariable=self.status_var, bg="#f8fafc", fg=CLR_SUB, font=("Segoe UI", 8), anchor="w", justify="left", wraplength=520, padx=7, pady=3, relief="solid", bd=1)
        self.lbl_status.pack(fill="x", pady=(0, 5))
        b_mon.bind("<Configure>", lambda e: self.lbl_status.configure(wraplength=max(280, e.width - 26)), add="+")

        # Khung đồ thị vận tốc K6 (tk.Canvas thuần, 0 Matplotlib, 20 s gần nhất)
        chart_hdr = tk.Frame(b_mon, bg=CLR_CARD)
        chart_hdr.pack(fill="x", pady=(0, 2))
        tk.Label(chart_hdr, text="ĐỒ THỊ VẬN TỐC K6 (20 s gần nhất)", bg=CLR_CARD, fg=CLR_SUB, font=("Segoe UI", 8, "bold")).pack(side="left")
        tk.Label(chart_hdr, text="--- Trần 200 kHz", bg=CLR_CARD, fg=CLR_RED, font=("Segoe UI", 8, "bold")).pack(side="right", padx=(8, 0))
        tk.Label(chart_hdr, text="─── V đo Encoder", bg=CLR_CARD, fg=CLR_GREEN, font=("Segoe UI", 8, "bold")).pack(side="right", padx=(8, 0))
        tk.Label(chart_hdr, text="--- V lệnh (PVT)", bg=CLR_CARD, fg=CLR_BLUE, font=("Segoe UI", 8, "bold")).pack(side="right")

        self.cvs_k6_vel = tk.Canvas(b_mon, bg="#ffffff", height=210, bd=0, highlightthickness=1, highlightbackground=CLR_BDR, takefocus=0)
        self.cvs_k6_vel.pack(fill="both", expand=True)
        self.cvs_k6_vel.bind("<Configure>", lambda _e=None: self._redraw_vel_chart(), add="+")

        self.set_direction(1)
        self._sync_params()
        self._redraw_vel_chart()

    def _read_ppr(self) -> int:
        with suppress(ValueError, TypeError):
            return max(200, int(float(self.ppr_var.get())))
        return DEFAULT_PPR

    def _read_accel(self) -> float:
        with suppress(ValueError, TypeError):
            return max(2.0, min(MAX_ACCEL_RPS2, float(self.accel_var.get().replace(",", "."))))
        return 20.0

    def _read_cycle_cfg(self) -> dict[str, Any]:
        def _f(var, lo: float, hi: float, name: str) -> float:
            try:
                v = float(str(var.get()).strip().replace(",", "."))
            except ValueError as exc:
                raise ValueError(f"{name} phải là số hợp lệ") from exc
            if not math.isfinite(v) or v < lo or v > hi:
                raise ValueError(f"{name} phải nằm trong [{lo:g}..{hi:g}]")
            return v

        return {
            "v_start": _f(self.cyc_v0_var, 0.1, 80.0, "Từ (v/s)"),
            "v_peak": _f(self.cyc_v1_var, 0.1, 80.0, "Lên (v/s)"),
            "t_up": _f(self.cyc_tup_var, 0.2, 3600.0, "Tăng (s)"),
            "t_hold": _f(self.cyc_thold_var, 0.0, 3600.0, "Giữ (s)"),
            "t_down": _f(self.cyc_tdown_var, 0.2, 3600.0, "Về đầu (s)"),
            "stop_at_end": bool(self.cyc_stop_end_var.get()),
        }

    def _highlight_dip_table(self, ppr: int) -> None:
        for idx_r, (p_key, lbls) in enumerate(self._dip_row_widgets.items()):
            active = int(p_key) == int(ppr)
            base_bg = "#dbeafe" if active else (CLR_CARD if (idx_r % 2 == 0) else CLR_HDR)
            base_fg = "#1e3a8a" if active else CLR_TXT
            for ci_l, lw in enumerate(lbls):
                with suppress(Exception):
                    lw.configure(bg=base_bg, fg=base_fg, font=("Segoe UI", 8, "bold" if (active or ci_l in (0, 2)) else "normal"))

    def push_chart_sample(self, v_cmd_rps: float, v_enc_rps: float, t_s: float | None = None, *, force: bool = False) -> None:
        now = time.monotonic() if t_s is None else float(t_s)
        if not force and (now - self._last_chart_push_t) < 0.08:
            return
        self._last_chart_push_t = now
        self._chart_hist.append((now, float(v_cmd_rps), float(v_enc_rps)))
        self._redraw_vel_chart()

    def _redraw_vel_chart(self) -> None:
        cvs = self.cvs_k6_vel
        if cvs is None:
            return
        with suppress(Exception):
            if not cvs.winfo_exists():
                return
            w = max(280, int(cvs.winfo_width()))
            h = max(140, int(cvs.winfo_height()))
            cvs.delete("all")
            pad_l, pad_r, pad_t, pad_b = 44, 14, 14, 26
            pw, ph = max(80, w - pad_l - pad_r), max(60, h - pad_t - pad_b)

            ppr = self._read_ppr()
            hw_lim = min(80.0, K6RampGenerator.max_hw_rps(ppr))
            hist = list(self._chart_hist)
            has_neg = any((vc < -0.1 or ve < -0.1) for _t, vc, ve in hist) or (self._direction < 0 and not hist)
            max_mag = max([hw_lim, 10.0, *(max(abs(vc), abs(ve)) for _t, vc, ve in hist)])
            y_top = math.ceil(max_mag * 1.12 / 10.0) * 10.0
            y_bot = -y_top if has_neg else 0.0

            sx = lambda dt_rel: pad_l + max(0.0, min(1.0, (float(dt_rel) + 20.0) / 20.0)) * pw
            sy = lambda v: pad_t + ph - ((max(y_bot, min(y_top, float(v))) - y_bot) / max(1e-6, y_top - y_bot)) * ph

            cvs.create_rectangle(pad_l, pad_t, pad_l + pw, pad_t + ph, fill="#ffffff", outline=CLR_BDR, width=1)
            # Lưới Y
            n_yt = 5
            for i in range(n_yt):
                yv = y_bot + (y_top - y_bot) * (i / (n_yt - 1))
                yy = sy(yv)
                if 0 < i < n_yt - 1:
                    cvs.create_line(pad_l + 1, yy, pad_l + pw - 1, yy, fill="#e2e8f0", width=1)
                cvs.create_text(pad_l - 5, yy, text=f"{yv:+.0f}" if has_neg else f"{yv:.0f}", anchor="e", font=("Segoe UI", 8), fill=CLR_MUTED)
            if has_neg:
                y0 = sy(0.0)
                cvs.create_line(pad_l + 1, y0, pad_l + pw - 1, y0, fill="#94a3b8", width=1)

            # Lưới X (-20 s .. 0 s)
            for dt_x in (-20, -15, -10, -5, 0):
                xx = sx(dt_x)
                if -20 < dt_x < 0:
                    cvs.create_line(xx, pad_t + 1, xx, pad_t + ph - 1, fill="#e2e8f0", width=1)
                cvs.create_text(xx, pad_t + ph + 3, text=f"{dt_x}s", anchor="n", font=("Segoe UI", 8), fill=CLR_MUTED)
            cvs.create_text(pad_l + 4, pad_t + 2, text="v/s", anchor="nw", font=("Segoe UI", 7, "bold"), fill=CLR_MUTED)

            # Đường trần cứng 200 kHz theo PPR
            for lim_v in ((hw_lim, -hw_lim) if has_neg else (hw_lim,)):
                yl = sy(lim_v)
                cvs.create_line(pad_l + 1, yl, pad_l + pw - 1, yl, fill=CLR_RED, width=1.1, dash=(4, 3))
            cvs.create_text(pad_l + pw - 4, sy(hw_lim) - 2, text=f"Trần {hw_lim:.1f} v/s ({ppr} PPR)", anchor="se", font=("Segoe UI", 7, "bold"), fill=CLR_RED)

            if len(hist) < 2:
                cvs.create_text(
                    pad_l + pw // 2,
                    pad_t + ph // 2,
                    text="Đồ thị vận tốc 20 s gần nhất\nBấm [▶ CHẠY K6] hoặc [▶ CHẠY CHU TRÌNH] để ghi trực tiếp",
                    font=("Segoe UI", 8),
                    fill=CLR_MUTED,
                    justify="center",
                )
                return

            t_now = hist[-1][0]
            pts_cmd: list[float] = []
            pts_enc: list[float] = []
            for ts, vc, ve in hist:
                dt_rel = ts - t_now
                if dt_rel < -20.5:
                    continue
                xx = sx(dt_rel)
                pts_cmd.extend((xx, sy(vc)))
                pts_enc.extend((xx, sy(ve)))
            if len(pts_enc) >= 4:
                cvs.create_line(*pts_enc, fill=CLR_GREEN, width=2.2)
            if len(pts_cmd) >= 4:
                cvs.create_line(*pts_cmd, fill=CLR_BLUE, width=1.6, dash=(5, 4))

    def _refresh_limit_banner(self) -> None:
        spd = max(1.0, min(80.0, float(self.speed_var.get())))
        ppr = self._read_ppr()
        sgn = "+" if self._direction >= 0 else "-"
        self.target_hdr_var.set(f"Mục tiêu: {sgn}{spd:.1f} v/s ({spd * 60.0:.0f} RPM)")
        self._highlight_dip_table(ppr)
        self._redraw_vel_chart()

        cyc_max = 0.0
        with suppress(Exception):
            cc = self._read_cycle_cfg()
            cyc_max = max(float(cc["v_start"]), float(cc["v_peak"]))
            if self._state != "CYCLE":
                self.cyc_phase_var.set(f"Sẵn sàng: {cc['v_start']:g} → {cc['v_peak']:g} → {cc['v_start']:g} v/s (Tăng {cc['t_up']:g} s · Giữ {cc['t_hold']:g} s · Về đầu {cc['t_down']:g} s)")

        if self._dip_warn_msg:
            self.warn_var.set(self._dip_warn_msg)
            self.lbl_warn.configure(bg="#fef3c7", fg="#92400e")
            return

        req_hz = spd * ppr
        hw_max_rps = K6RampGenerator.max_hw_rps(ppr)
        if req_hz > HW_MAX_STEP_HZ or (cyc_max * ppr > HW_MAX_STEP_HZ):
            self.warn_var.set(
                f"⚠ Trần cứng 200 kHz (STM32 + Driver HBS57): ở {ppr} PPR tối đa {hw_max_rps:.1f} v/s ({hw_max_rps * 60.0:.0f} RPM). "
                f"Muốn chạy đủ 80 v/s hãy gạt DIP driver K6 xuống 2000 PPR trở xuống!"
            )
            self.lbl_warn.configure(bg="#fef3c7", fg="#92400e")
        else:
            self.warn_var.set(f"✓ Hợp lệ ({req_hz:,.0f} / 200,000 Hz) · Vi bước {ppr} PPR (khớp DIP driver K6) — tối đa {hw_max_rps:.1f} v/s ({hw_max_rps * 60.0:.0f} RPM).")
            self.lbl_warn.configure(bg="#dcfce7", fg="#14532d")

    def _sync_params(self) -> None:
        spd = max(1.0, min(80.0, float(self.speed_var.get())))
        ppr = self._read_ppr()
        acc = self._read_accel()
        self.accel_var.set(f"{acc:g}")
        self._refresh_limit_banner()
        self.runner.update_params(target_rps=spd, direction=self._direction, ppr=ppr, accel_rps2=acc)

    def _on_slider_change(self, val: str) -> None:
        spd = max(1.0, min(80.0, float(val)))
        self.speed_entry_var.set(f"{spd:.1f}")
        self._sync_params()

    def set_target_speed(self, spd: float) -> None:
        v = max(1.0, min(80.0, float(spd)))
        self.speed_var.set(v)
        self.speed_entry_var.set(f"{v:.1f}")
        self._sync_params()

    def apply_speed_entry(self) -> None:
        try:
            v = float(self.speed_entry_var.get().strip().replace(",", "."))
        except ValueError:
            self.status_var.set("⚠ Vận tốc phải là số trong khoảng 1 .. 80 vòng/s.")
            return
        self.set_target_speed(v)

    def set_direction(self, d: int) -> None:
        self._direction = 1 if int(d) >= 0 else -1
        is_fwd = self._direction > 0
        self.btn_dir_fwd.configure(bg=CLR_BLUE if is_fwd else CLR_HDR, fg="#ffffff" if is_fwd else CLR_TXT, font=("Segoe UI", 8, "bold" if is_fwd else "normal"))
        self.btn_dir_rev.configure(bg=CLR_AMBER if not is_fwd else CLR_HDR, fg="#ffffff" if not is_fwd else CLR_TXT, font=("Segoe UI", 8, "bold" if not is_fwd else "normal"))
        self._sync_params()
        if self._state == "RUNNING":
            self.status_var.set(f"Đổi chiều quay sang {'Thuận (+)' if is_fwd else 'Nghịch (-)'} — đang giảm tốc êm qua 0...")

    def sync_connection_state(self, connected: bool) -> None:
        if connected:
            tr = getattr(getattr(self.app, "link", None), "transport_kind", "COM")
            dev = getattr(getattr(self.app, "link", None), "active_port_device", "")
            self.conn_badge_var.set(f"ĐÃ KẾT NỐI ({tr}) · {dev}" if dev else f"ĐÃ KẾT NỐI ({tr})")
            self.lbl_conn.configure(bg=CLR_GREEN, fg="#ffffff")
        else:
            self._dip_warn_msg = ""
            self.conn_badge_var.set("Chưa kết nối — kết nối COM ở Tab 1")
            self.lbl_conn.configure(bg="#e2e8f0", fg=CLR_SUB)
            self._refresh_limit_banner()

    def _can_start_k6(self) -> tuple[bool, str]:
        if not self.app._is_link_open():
            return False, "⚠ Chưa kết nối STM32! Hãy kết nối COM ở Tab 1 trước."
        if not bool(getattr(self.app, "_k6_speed_active", False)):
            if bool(self.app.running or self.app.paused or self.app.pausing or self.app.firmware_moving):
                return False, "⚠ CHẶN QUAY K6: Robot đang chạy quỹ đạo hoặc chạy tay ở Tab 1 — hãy dừng trước!"
        if callable(fn_vm := getattr(self.app, "_vib_measure_is_active", None)) and fn_vm():
            return False, "⚠ CHẶN QUAY K6: Tab 4b đang đo gõ xung — hãy bấm [DỪNG ĐO] trước!"
        return True, ""

    def _capture_app_cfg_snapshot(self) -> dict[str, Any]:
        app = self.app
        feed_prev = 100
        with suppress(Exception):
            feed_prev = int(app.feed_override_var.get())
        sl_on = bool(getattr(app, "_soft_limits_opt_in_enabled", False) or (getattr(app, "soft_limits_var", None) is not None and bool(app.soft_limits_var.get())))
        return {
            "lqr_was_on": bool(app.lqr_enabled_var.get()) if hasattr(app, "lqr_enabled_var") else True,
            "vib_was_on": bool(app.vib_enabled_var.get()) if hasattr(app, "vib_enabled_var") else True,
            "soft_limits_was_on": sl_on,
            "feed_pct_prev": max(10, min(150, feed_prev)),
            "app_version": int(getattr(app, "app_version", 0) or 0),
            "need_en": not (len(app.driver_states) == 6 and all(app.driver_states)),
            "need_brake": not bool(app.brake_released),
            "need_arm": not bool(app.on),
        }

    def _restore_app_cfg(self, snap: dict[str, Any] | None) -> None:
        app = self.app
        if not snap or not app._is_link_open():
            return
        with suppress(Exception):
            app.send_lqr_config()
        with suppress(Exception):
            app.send_vib_config()
        if int(getattr(app, "app_version", 0) or snap.get("app_version", 0) or 0) >= 515:
            sl_en = bool(snap.get("soft_limits_was_on", False))
            with suppress(Exception):
                if not app.send_soft_limits_config(enable=sl_en):
                    pl = _proto.soft_limits_config_payload(enable=sl_en)
                    app._send_packet(_proto.CMD_SOFT_LIMITS_CONFIG, pl)
        with suppress(Exception):
            app._send_feed_override_packet(int(snap.get("feed_pct_prev", 100)))

    def on_run(self) -> bool:
        ok, err = self._can_start_k6()
        if not ok:
            self.status_var.set(err)
            return False
        self.apply_speed_entry()
        snap = self._capture_app_cfg_snapshot()
        self.app._k6_speed_active = True
        self.app._active_motion_mode = "k6_speed"
        self.app._sync_control_buttons_ui()
        self.runner.start_session(snap, cycle_cfg=None)
        self.app._log(f"Bắt đầu quay trục K6 độc lập (mục tiêu {self._direction * float(self.speed_var.get()):+.1f} v/s, {self._read_ppr()} PPR)", "K6")
        return True

    def on_run_cycle(self) -> bool:
        ok, err = self._can_start_k6()
        if not ok:
            self.status_var.set(err)
            return False
        try:
            cyc_cfg = self._read_cycle_cfg()
        except ValueError as exc:
            self.status_var.set(f"⚠ Thông số chu trình không hợp lệ: {exc}")
            return False
        self._sync_params()
        self.prog_cycle["value"] = 0.0
        snap = self._capture_app_cfg_snapshot()
        self.app._k6_speed_active = True
        self.app._active_motion_mode = "k6_speed"
        self.app._sync_control_buttons_ui()
        self.runner.start_session(snap, cycle_cfg=cyc_cfg)
        self.app._log(f"Bắt đầu chu trình tự động K6 ({cyc_cfg['v_start']:g}→{cyc_cfg['v_peak']:g}→{cyc_cfg['v_start']:g} v/s, {self._read_ppr()} PPR)", "K6")
        return True

    def on_soft_stop(self) -> None:
        if self.runner.is_running():
            self.runner.request_soft_stop()
        else:
            self.status_var.set("Trục K6 đang đứng yên (IDLE).")

    def on_estop(self) -> None:
        self.force_stop(send_stop=True, restore_cfg=False)

    def force_stop(self, *, send_stop: bool = False, restore_cfg: bool = False) -> None:
        was_active = bool(getattr(self.app, "_k6_speed_active", False)) or self.runner.is_running()
        self.runner.force_stop(restore_cfg=restore_cfg)
        self._state = "IDLE"
        self._dip_warn_msg = ""
        self._refresh_limit_banner()
        if send_stop:
            self.app.emergency_stop()
        elif was_active:
            self.status_var.set("Đã dừng khẩn K6.")
            with suppress(Exception):
                self.app._sync_control_buttons_ui()

    def _drain_ui_events(self) -> None:
        self._poll_after_id = None
        if getattr(self.app, "_closed", False):
            return
        try:
            for _ in range(48):
                ev = self._ui_q.get_nowait()
                tag = ev[0]
                if tag == "state":
                    self._state = str(ev[1])
                    self.status_var.set(str(ev[2]))
                elif tag == "nack":
                    self.status_var.set(f"⚠ STM32 NACK: {ev[1]}")
                    self.app._log(f"K6 NACK: {ev[1]}", "K6")
                elif tag == "mcu_abort":
                    self.status_var.set(f"⚠ {ev[1]}")
                    self.app._log(str(ev[1]), "AN TOÀN")
                elif tag == "restore_done":
                    snap, do_restore, msg = ev[1], bool(ev[2]), str(ev[3])
                    self._state = "IDLE"
                    self.app._k6_speed_active = False
                    if getattr(self.app, "_active_motion_mode", "") == "k6_speed":
                        self.app._active_motion_mode = "idle"
                    self._dip_warn_msg = ""
                    if do_restore:
                        self._restore_app_cfg(snap)
                    self.app._sync_control_buttons_ui()
                    self._refresh_limit_banner()
                    self.status_var.set(msg)
                    if msg:
                        self.app._log(msg, "K6")
                elif tag == "telemetry":
                    v_cmd, v_enc, hz, q_mcu, st_s, flt, cyc_txt, cyc_pct = ev[1:]
                    self._state = str(st_s)
                    self.v_cmd_var.set(f"{v_cmd:+.2f} v/s  ({v_cmd * 60.0:+.0f} RPM)")
                    self.v_enc_var.set(f"{v_enc:+.2f} v/s  ({v_enc * 60.0:+.0f} RPM)")
                    self.hz_var.set(f"{abs(hz):,.0f} / 200,000 Hz")
                    flt_s = f" · FLT 0x{int(flt):02X}" if int(flt) else ""
                    self.q_var.set(f"{int(q_mcu)} / 64  ·  {st_s}{flt_s}")
                    if st_s in ("RUNNING", "CYCLE", "STOPPING") or abs(v_cmd) > 1e-3 or abs(v_enc) > 0.05:
                        self.push_chart_sample(v_cmd, v_enc)
                    dip_msg = detect_dip_mismatch(v_cmd, v_enc, self._read_ppr()) if st_s in ("RUNNING", "CYCLE") else ""
                    if dip_msg != self._dip_warn_msg:
                        self._dip_warn_msg = dip_msg
                        self._refresh_limit_banner()
                    if st_s == "CYCLE" or "Hoàn tất chu trình" in str(cyc_txt):
                        self.cyc_phase_var.set(str(cyc_txt))
                        self.prog_cycle["value"] = float(cyc_pct)
        except queue.Empty:
            pass
        self._schedule_ui_pump()

    def close(self) -> None:
        if self._poll_after_id is not None:
            with suppress(Exception):
                self.root.after_cancel(self._poll_after_id)
            self._poll_after_id = None
        self.force_stop(send_stop=False, restore_cfg=False)


def build_tab_k6_speed(app, parent) -> tk.Frame:
    """Khởi tạo Tab 6 (Quay trục K6 độc lập) và gắn hook dùng chung `app.link` vào `app`."""
    app._k6_speed_active = False
    ctrl = _K6SpeedTabController(app, parent)
    app._k6_speed_ctrl = ctrl
    app._k6_speed_on_status = ctrl.runner.on_status
    app._k6_speed_consume_ack_nack = ctrl.runner.consume_ack_nack
    app._k6_speed_soft_stop = ctrl.on_soft_stop
    app._k6_speed_force_stop = ctrl.force_stop
    app._k6_speed_sync_conn = ctrl.sync_connection_state
    app._k6_speed_close = ctrl.close
    app._k6_speed_drain_ui = ctrl._drain_ui_events
    return ctrl.outer


__all__ = [
    "DT_S",
    "DT_SLOTS",
    "HW_MAX_STEP_HZ",
    "SAFE_MAX_STEP_HZ",
    "SAFE_MAX_ACCEL_HZ_S",
    "DEFAULT_PPR",
    "PPR_CHOICES",
    "hermite_peak_hz",
    "detect_dip_mismatch",
    "K6RampGenerator",
    "K6CycleProfile",
    "K6SharedLinkRunner",
    "build_tab_k6_speed",
]
