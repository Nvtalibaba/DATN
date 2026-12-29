# -*- coding: utf-8 -*-
"""Bộ ghi hộp đen chẩn đoán thời gian thực (0 chặn luồng chính, nén 1 tệp .zip khi dừng)."""
from contextlib import suppress
import csv
import io
import json
import math
import os
import threading
import time
import zipfile

PVT_SLOT_US = 2.5

STATUS_CSV_HEADER = (
    "pc_t_s", "mcu_ms", "dt_pc_ms", "dt_mcu_ms", "flags", "faults", "status_aux",
    "moving", "queued", "buffer_ms", "feed_pct", "dma_fill_us", "isr_cpu_pct",
    "uart_rx_framing", "uart_rx_overrun", "uart_rx_noise", "dma_rx_err", "uart_err_total",
    "wcet_us", "res_guard_pct",
    *(f"cmd_step{i}" for i in range(1, 7)),
    *(f"enc_raw{i}" for i in range(1, 7)),
    *(f"q_cmd{i}" for i in range(1, 7)),
    *(f"q_enc{i}" for i in range(1, 7)),
    *(f"err_deg{i}" for i in range(1, 7)),
    *(f"dq_cmd{i}" for i in range(1, 7)),
    *(f"dq_enc{i}" for i in range(1, 7)),
)

DIAG_CSV_HEADER = (
    "pc_t_s", "kind", "mode", "flags", "wcet_us", "tick_or_samples", "res_guard_permille",
    *(f"tau{i}" for i in range(1, 7)),
    *(f"d_hat{i}" for i in range(1, 7)),
    *(f"enc_err{i}" for i in range(1, 7)),
    *(f"w_trim{i}" for i in range(1, 7)),
    *(f"vib_rms{i}" for i in range(1, 7)),
    *(f"peak_hz{i}" for i in range(1, 7)),
)

PVT_CSV_HEADER = (
    "batch_id", "seg_idx", "kind", "dt_us",
    *(f"dp{i}" for i in range(1, 7)),
    *(f"v0_{i}" for i in range(1, 7)),
    *(f"v1_{i}" for i in range(1, 7)),
    *(f"dv_seam{i}" for i in range(1, 7)),
)


def _sf(val, default=0.0):
    with suppress(TypeError, ValueError):
        v = float(val)
        if math.isfinite(v):
            return v
    return float(default)


def _si(val, default=0):
    with suppress(TypeError, ValueError):
        return int(round(float(val)))
    return int(default)


def _extract_diag_metrics(diag):
    """Trích các chỉ số phần cứng + bộ đếm lỗi UART từ gói DIAGNOSTIC (0x0A)."""
    if not isinstance(diag, dict):
        return (0.0, 0.0, 0, 0, 0, 0, 0)
    clk_hz = _sf(diag.get("system_core_clock_hz") or diag.get("system_core_clock"), 550_000_000.0)
    clk_mhz = max(1.0, clk_hz / 1e6)
    cyc_max = _sf(diag.get("fill_max_cycles"), 0.0)
    dma_fill_us = cyc_max / clk_mhz
    isr_raw = diag.get("isr_cpu_pct")
    if isr_raw is not None and math.isfinite(_sf(isr_raw, float("nan"))):
        isr_pct = min(100.0, max(0.0, _sf(isr_raw, 0.0)))
    else:
        sup_hz = max(1.0, _sf(diag.get("supervisor_max_hz") or diag.get("supervisor_hz"), 1000.0))
        sup_cyc = _sf(diag.get("supervisor_max_cycles"), 0.0)
        isr_pct = min(100.0, (100.0 * cyc_max / max(1.0, clk_hz * 0.000320)) + (100.0 * sup_cyc / max(1.0, clk_hz / sup_hz)))
    u_fr = max(0, _si(diag.get("uart_rx_framing"), 0))
    u_ov = max(0, _si(diag.get("uart_rx_overrun"), 0))
    u_no = max(0, _si(diag.get("uart_rx_noise"), 0))
    u_dma = max(0, _si(diag.get("dma_rx_err") if diag.get("dma_rx_err") is not None else diag.get("decoder_bad"), 0))
    u_tot = u_fr + u_ov + u_no + u_dma
    return (dma_fill_us, isr_pct, u_fr, u_ov, u_no, u_dma, u_tot)


def _extract_usb_diag_snapshot(diag):
    """Trích an toàn trường chẩn đoán USB-C (tương thích cả gói 120 B cũ lẫn 132 B v527)."""
    if not isinstance(diag, dict): return None
    keys = ("transport_mode", "transport_label", "usb_configured", "usb_dtr", "usb_suspended", "usb_rx_total", "usb_tx_drops", "usb_rx_drops", "usb_tx_total")
    return {k: diag[k] for k in keys if diag.get(k) is not None} or None


def capture_app_config_snapshot(app):
    """Chụp toàn bộ cấu hình hiện hành của giao diện (an toàn khi offline/online)."""
    adv = {}
    with suppress(Exception):
        adv = dict(app.get_advanced_ui_config())
    lqr = {}
    with suppress(Exception):
        lqr = dict(app.get_lqr_config_params())
    vib = {}
    with suppress(Exception):
        vib = dict(app.get_vib_config_params())

    def _gv(attr, default=None):
        v = getattr(app, attr, None)
        if v is None:
            return default
        with suppress(Exception):
            return v.get()
        return default

    link = getattr(app, "link", None)
    is_open = bool(getattr(app, "_is_link_open", lambda: False)())
    baud = int(getattr(link, "active_baud", 0) or 0) if is_open else _si(_gv("baud_var", 460800), 460800)
    port_str = str(_gv("port_var", "") or "")
    if is_open and link is not None:
        is_usb_link = bool(getattr(link, "is_usb_cdc", False))
    else:
        meta_map = getattr(app, "_port_meta_by_dev", None)
        p_dev = port_str.split("[", 1)[0].split("(", 1)[0].strip().split()[0] if port_str.strip() else ""
        if isinstance(meta_map, dict) and p_dev in meta_map:
            is_usb_link = bool(meta_map[p_dev].get("is_usb_cdc", False))
        else:
            is_usb_link = "[USB-C" in port_str.upper()
    transport = "USB-C" if is_usb_link else "UART"
    usb_diag = _extract_usb_diag_snapshot(getattr(app, "last_diagnostic", None))
    if isinstance(usb_diag, dict) and "usb" in str(usb_diag.get("transport_label") or "").lower():
        transport = "USB-C"
    res_chk = getattr(app, "_last_resonance_check", None)
    campbell_sum = str(res_chk.get("summary_vi", "")) if isinstance(res_chk, dict) else ""
    durs = getattr(app, "durations", None)
    enc_strict_v = getattr(app, "vib_flag_vars", {}).get("enc_strict")
    enc_strict = bool(enc_strict_v.get()) if enc_strict_v is not None else bool(int(vib.get("flags", 0)) & 0x80)
    excel_p = getattr(app, "excel_path", None)
    traj_src = os.path.basename(str(excel_p)) if excel_p else ("quick_compose" if getattr(app, "raw_d2", None) is not None else "none")
    d6_mm = _sf(adv.get("pen_d6_mm"), 0.0)
    if d6_mm <= 0.0 and callable(getattr(app, "_active_d6_mm", None)):
        with suppress(Exception):
            d6_mm = float(app._active_d6_mm())
    from modules import hmi_lqr_vib_panels as _hmi
    fw_v = getattr(app, "app_version", None)
    return {
        "connected": bool(getattr(app, "connected", False)),
        "transport": transport,
        "usb_diag": usb_diag,
        "hmi_version": _hmi.HMI_APP_VERSION,
        "fw_ver": fw_v,
        "fw_ver_str": _hmi.format_app_version(fw_v),
        "status_fw_ver": getattr(app, "firmware_version", None),
        "port": port_str,
        "baud": int(baud),
        "motor_ppr": [float(x) for x in (adv.get("axis_pprs") or (4000.0,) * 6)],
        "scales": [round(float(x), 6) for x in (getattr(app, "scales", ()) or ())],
        "enc_cpr": [int(x) for x in (getattr(app, "enc_cpr", (4000,) * 6) or ())],
        "d6_mm": round(float(d6_mm), 4),
        "base_offset_mm": round(_sf(adv.get("base_pad_mm"), _sf(_gv("base_pad_mm_var", 0.0), 0.0)), 4),
        "brush_lag_mm": round(_sf(adv.get("pen_delay_mm"), _sf(_gv("brush_lag_var", 0.0), 0.0)), 4),
        "driver_delay_ms": [round(_sf(x, 0.0), 3) for x in (adv.get("driver_delay_ms") or tuple(_sf(v.get(), 0.0) for v in (getattr(app, "driver_delay_vars", ()) or ())) or (0.0,) * 6)][:6],
        "feed_pct": int(_si(_gv("feed_override_var", 100), 100)),
        "lqr_enabled": bool(_gv("lqr_enabled_var", True)),
        "lqr_mode": int(lqr.get("mode", 0)),
        "lqr_flags": int(lqr.get("flags", 0)),
        "lqr_gain": round(_sf(lqr.get("gain_scale"), 1.00), 4),
        "lqr_kp": [round(float(m) * 0.001, 4) for m in (lqr.get("axis_kp_milli") or (1000,) * 6)],
        "lqr_compliance": str(_gv("compliance_ff_var", "Tắt (0%)") or ""),
        "enc_strict": bool(enc_strict),
        "vib_enabled": bool(_gv("vib_enabled_var", True)),
        "vib_shaper_mode": int(vib.get("shaper_mode", 0)),
        "vib_flags": int(vib.get("flags", 0)),
        "vib_fn1": round(_sf(vib.get("fn1_hz"), 7.50), 4),
        "vib_z1": round(_sf(vib.get("zeta1"), 0.035), 4),
        "vib_fn2": round(_sf(vib.get("fn2_hz"), 10.20), 4),
        "vib_z2": round(_sf(vib.get("zeta2"), 0.035), 4),
        "vib_notch_q": round(_sf(vib.get("notch_q"), 4.5), 3),
        "pc_shaper_mode": str(adv.get("shaper_mode", "OFF") or "OFF"),
        "toppra": bool(_gv("use_toppra_var", True)),
        "g2": str(_gv("corner_blend_var", "0.5") or ""),
        "pvt_dt_mode": str(_gv("pvt_dt_var", "Tự động") or ""),
        "pvt_q17": bool(_gv("use_pvt_var", True)),
        "merge_pvt": bool(_gv("use_adaptive_pvt_var", True)),
        "q46_pc": bool(_gv("use_host_q46_var", True)),
        "soft_lim": bool(_gv("soft_limits_var", False)),
        "bypass_alm": bool(getattr(app, "bypass_warnings", False)),
        "bypass_estop": bool(getattr(app, "estop_bypass", False)),
        "traj_source": traj_src,
        "traj_durations": ([round(float(x), 4) for x in durs] if isinstance(durs, (tuple, list)) else None),
        "campbell_summary": campbell_sum,
    }


def _iter_normalized_segments(segments, kind_label):
    """Chuẩn hóa mọi định dạng đoạn PVT/Q46/MOVE sang tuple (dt_us, dp6, v0_6, v1_6)."""
    if not segments:
        return
    is_pvt = any(tok in str(kind_label).upper() for tok in ("PVT", "Q46", "38", "41", "42", "0X26", "0X29", "0X2A"))
    raw_t = getattr(segments, "_pvt_raw", None)
    if isinstance(raw_t, tuple) and len(raw_t) == 5 and float(raw_t[4]) > 0.0:
        dt_slots, dp, v0_raw, v1_raw, vscale = raw_t
        inv_vs = 1.0 / float(vscale)
        n_seg = len(dt_slots)
        for i in range(n_seg):
            dt_us = float(dt_slots[i]) * PVT_SLOT_US
            dpi = tuple(int(dp[i][j]) for j in range(6))
            v0i = tuple(float(v0_raw[i][j]) * inv_vs for j in range(6))
            v1i = tuple(float(v1_raw[i][j]) * inv_vs for j in range(6))
            yield (dt_us, dpi, v0i, v1i)
        return
    for it in segments:
        if isinstance(it, dict):
            if "dt_slots" in it or "slots" in it:
                dt_us = float(it.get("dt_slots", it.get("slots", 0.0))) * PVT_SLOT_US
            else:
                dt_us = float(it.get("dt_us", it.get("interval_us", 0.0)))
            dp_raw = it.get("dp", it.get("steps", it.get("deltas", (0,) * 6)))
            dpi = tuple(int(round(float(dp_raw[j]))) for j in range(6))
            dt_s = max(1e-6, dt_us * 1e-6)
            v_avg = tuple(float(dpi[j]) / dt_s for j in range(6))
            v0_r, v1_r = it.get("v0", it.get("v_start")), it.get("v1", it.get("v_end"))
            v0i = tuple(float(v0_r[j]) for j in range(6)) if (v0_r is not None and len(v0_r) >= 6) else v_avg
            v1i = tuple(float(v1_r[j]) for j in range(6)) if (v1_r is not None and len(v1_r) >= 6) else v_avg
            yield (dt_us, dpi, v0i, v1i)
        elif isinstance(it, (tuple, list)):
            ln = len(it)
            if ln == 4 and hasattr(it[1], "__len__") and len(it[1]) >= 6:
                dt_us = float(it[0]) * (PVT_SLOT_US if is_pvt else 1.0)
                dpi = tuple(int(round(float(it[1][j]))) for j in range(6))
                v0i = tuple(float(it[2][j]) for j in range(6))
                v1i = tuple(float(it[3][j]) for j in range(6))
                yield (dt_us, dpi, v0i, v1i)
            elif ln >= 19:
                dt_us = float(it[0]) * (PVT_SLOT_US if is_pvt else 1.0)
                dpi = tuple(int(round(float(it[1 + j]))) for j in range(6))
                v0i = tuple(float(it[7 + j]) for j in range(6))
                v1i = tuple(float(it[13 + j]) for j in range(6))
                yield (dt_us, dpi, v0i, v1i)
            elif ln == 2 and hasattr(it[1], "__len__") and len(it[1]) >= 6:
                dt_us = float(it[0])
                dpi = tuple(int(round(float(it[1][j]))) for j in range(6))
                dt_s = max(1e-6, dt_us * 1e-6)
                v_avg = tuple(float(dpi[j]) / dt_s for j in range(6))
                yield (dt_us, dpi, v_avg, v_avg)


class BlackBoxRecorder:
    """Bộ ghi hộp đen in-RAM (thread-safe, 0 I/O đĩa khi đang chạy, nén .zip khi dừng)."""

    MAX_STATUS_ROWS = 120_000
    MAX_DIAG_ROWS = 30_000
    MAX_PVT_ROWS = 120_000
    MAX_EVENT_ROWS = 50_000

    def __init__(self):
        self._lock = threading.Lock()
        self.active = False
        self._t0_mono = 0.0
        self._started_wall = ""
        self._config_start = {}
        self._status_rows = []
        self._diag_rows = []
        self._pvt_rows = []
        self._events = []
        self._seen_pvt_batch_ids = set()
        self._batch_counter = 0
        self._prev_pc_t = None
        self._prev_mcu_ms = None
        self._prev_q_cmd = None
        self._prev_q_enc = None
        self._last_wcet_us = -1
        self._last_res_guard_pct = 100.0
        self._last_diag_metrics = (0.0, 0.0, 0, 0, 0, 0, 0)
        self._uart_err_start = None
        self._uart_err_end = None
        self._last_usb_diag = None
        self._last_pump_ts = None
        self._stream_active = False
        self._stream_pumped_any = False
        self._stream_tail_drain = False
        self._status_stream_phase = []
        self._status_truncated = False
        self._pvt_truncated = False
        self._config_changes_count = 0

    def start(self, app):
        with self._lock:
            self._t0_mono = time.monotonic()
            self._started_wall = time.strftime("%Y-%m-%dT%H:%M:%S")
            self._config_start = capture_app_config_snapshot(app)
            self._status_rows.clear()
            self._status_stream_phase.clear()
            self._diag_rows.clear()
            self._pvt_rows.clear()
            self._events.clear()
            self._seen_pvt_batch_ids.clear()
            self._batch_counter = 0
            self._prev_pc_t = self._prev_mcu_ms = self._prev_q_cmd = self._prev_q_enc = None
            self._last_pump_ts = None
            self._stream_active = False
            self._stream_pumped_any = False
            self._stream_tail_drain = False
            self._status_truncated = self._pvt_truncated = False
            self._config_changes_count = 0
            # Khởi tạo baseline từ snapshot hiện có của app
            last_diag = getattr(app, "last_diagnostic", None)
            self._last_diag_metrics = _extract_diag_metrics(last_diag)
            self._last_usb_diag = _extract_usb_diag_snapshot(last_diag)
            if isinstance(last_diag, dict):
                _, _, fr, ov, no, dm, tot = self._last_diag_metrics
                self._uart_err_start = {"framing": fr, "overrun": ov, "noise": no, "dma_rx_err": dm, "total": tot}
                self._uart_err_end = dict(self._uart_err_start)
            else:
                self._uart_err_start = self._uart_err_end = None
            l_lqr = getattr(app, "_last_lqr_diag", None)
            self._last_wcet_us = _si(l_lqr.get("wcet_us"), -1) if isinstance(l_lqr, dict) else -1
            l_vib = getattr(app, "_last_vib_diag", None)
            rg_pm = _si(l_vib.get("res_guard_scale_permille", l_vib.get("reserved", 1000)), 1000) if isinstance(l_vib, dict) else 1000
            self._last_res_guard_pct = (rg_pm * 0.1) if rg_pm > 0 else 100.0
            self.active = True
            self._append_event_locked(0.0, "RECORDER", "Bắt đầu ghi log hộp đen chẩn đoán")
        # Tự động ghi sẵn quỹ đạo đã tính trước khi bấm GHI LOG
        with suppress(Exception):
            if getattr(app, "pvt_segments", None):
                kind_lbl = "PVT_Q46" if bool(getattr(app, "use_host_q46_var", None) and app.use_host_q46_var.get()) else "PVT"
                self.on_segments(app.pvt_segments, kind_lbl, source_tag="preloaded_traj")
            elif getattr(app, "segments", None):
                self.on_segments(app.segments, "MOVE", source_tag="preloaded_traj")
        return True

    def _rel_t(self, stamp=None):
        now = time.monotonic() if stamp is None else float(stamp)
        return max(0.0, now - self._t0_mono)

    def _append_event_locked(self, pc_t_s, tag, message):
        if len(self._events) >= self.MAX_EVENT_ROWS:
            return
        self._events.append((float(pc_t_s), time.strftime("%H:%M:%S"), str(tag), str(message)))

    def on_event(self, tag, message, *, stamp=None):
        if not self.active:
            return
        with self._lock:
            if not self.active:
                return
            t_u, m_l = str(tag).upper(), str(message).lower()
            if t_u == "STREAM_START":
                self._stream_active = True
                self._stream_pumped_any = False
                self._stream_tail_drain = False
                self._last_pump_ts = None
            elif t_u == "STREAM_DONE":
                self._stream_active = False
                self._stream_tail_drain = True
                self._last_pump_ts = None
            elif t_u in ("STREAM_CANCEL", "STREAM_ABORT"):
                self._stream_active = False
                self._stream_pumped_any = False
                self._stream_tail_drain = False
                self._last_pump_ts = None
            elif t_u == "TX_CMD" and ("kind=0x03" in m_l or "kind=0x08" in m_l):
                # STOP (0x03) / ARM (0x08) mở chu kỳ mới -> xóa mốc _last_pump_ts tránh báo STALL giả giữa 2 lượt
                self._last_pump_ts = None
                if "kind=0x03" in m_l:
                    self._stream_active = False
                    self._stream_pumped_any = False
                    self._stream_tail_drain = False
            if t_u == "CONFIG" or (t_u in ("LOG:LQR", "LOG:CHỐNG RUNG", "LOG:CẤU HÌNH", "LOG:THÔNG SỐ") and not m_l.startswith("chưa kết nối com: không thể đọc")) or (t_u == "LOG:ĐIỀU KHIỂN" and ("feed override" in m_l or "cảnh báo topp-ra" in m_l)):
                self._config_changes_count += 1
            self._append_event_locked(self._rel_t(stamp), tag, message)

    def on_stream_pump(self, seq_first, seq_last, seg_count, mcu_queued, inflight_len, *, stamp=None):
        if not self.active:
            return
        with self._lock:
            if not self.active:
                return
            now = time.monotonic() if stamp is None else float(stamp)
            gap_ms = ((now - self._last_pump_ts) * 1000.0) if (self._stream_active and self._last_pump_ts is not None) else 0.0
            self._last_pump_ts = now
            self._stream_active = True
            self._stream_pumped_any = True
            self._stream_tail_drain = False
            stall_s = f" [STALL {gap_ms:.1f}ms]" if gap_ms > 30.0 else ""
            self._append_event_locked(max(0.0, now - self._t0_mono), "STREAM_TX", f"pump seq={seq_first}..{seq_last} segs={seg_count} mcu_q={mcu_queued} inflight={inflight_len}{stall_s}")

    def on_rx_diagnostic(self, diag_dict, *, stamp=None):
        if not self.active or not isinstance(diag_dict, dict):
            return
        with self._lock:
            if not self.active:
                return
            prev_tot = self._last_diag_metrics[6]
            dm = _extract_diag_metrics(diag_dict)
            self._last_diag_metrics = dm
            if (u_d := _extract_usb_diag_snapshot(diag_dict)) is not None:
                self._last_usb_diag = u_d
            u_snap = {"framing": dm[2], "overrun": dm[3], "noise": dm[4], "dma_rx_err": dm[5], "total": dm[6]}
            if self._uart_err_start is None:
                self._uart_err_start = dict(u_snap)
            self._uart_err_end = dict(u_snap)
            if dm[6] > prev_tot or dm[0] > 200.0 or dm[1] > 60.0:
                self._append_event_locked(
                    self._rel_t(stamp),
                    "DIAG_0x0A",
                    f"dma_fill={dm[0]:.1f}us isr={dm[1]:.1f}% uart_err={dm[6]} (fr={dm[2]} ov={dm[3]} no={dm[4]} dma={dm[5]})",
                )

    def on_lqr_diag(self, d, *, stamp=None):
        if not self.active or not isinstance(d, dict):
            return
        with self._lock:
            if not self.active:
                return
            t_s = self._rel_t(stamp)
            wcet = _si(d.get("wcet_us"), -1)
            if wcet >= 0:
                self._last_wcet_us = wcet
            if len(self._diag_rows) < self.MAX_DIAG_ROWS:
                def _v6(k):
                    raw = d.get(k) or (0.0,) * 6
                    return tuple(_sf(raw[j], 0.0) if j < len(raw) else 0.0 for j in range(6))
                self._diag_rows.append((
                    t_s, "LQR_0xB1", _si(d.get("mode", d.get("lqr_mode")), 0),
                    _si(d.get("flags", d.get("comp_flags")), 0),
                    wcet, _si(d.get("tick_count"), 0), "",
                    *_v6("tau_nm"), *_v6("d_hat_nm"), *_v6("enc_err_deg"), *_v6("w_trim_deg_s"), *_v6("vib_rms_deg"),
                    "", "", "", "", "", "",
                ))

    def on_vib_diag(self, d, *, stamp=None):
        if not self.active or not isinstance(d, dict):
            return
        with self._lock:
            if not self.active:
                return
            t_s = self._rel_t(stamp)
            rg_pm = _si(d.get("res_guard_scale_permille", d.get("reserved", 1000)), 1000)
            if rg_pm > 0:
                self._last_res_guard_pct = rg_pm * 0.1
            if len(self._diag_rows) < self.MAX_DIAG_ROWS:
                def _v6(k):
                    raw = d.get(k) or (0.0,) * 6
                    return tuple(_sf(raw[j], 0.0) if j < len(raw) else 0.0 for j in range(6))
                self._diag_rows.append((
                    t_s, "VIB_0xB3", _si(d.get("shaper_mode", d.get("mode")), 0),
                    _si(d.get("flags"), 0),
                    "", _si(d.get("sample_count"), 0), rg_pm,
                    *("",) * 24,
                    *_v6("vib_rms_deg"), *_v6("peak_freq_hz"),
                ))

    def on_segments(self, segments, kind_label, *, source_tag="batch"):
        if not self.active or not segments:
            return 0
        seg_key = (id(segments), len(segments), str(kind_label))
        with self._lock:
            if not self.active or seg_key in self._seen_pvt_batch_ids:
                return 0
            self._seen_pvt_batch_ids.add(seg_key)
            self._batch_counter += 1
            bid = f"{self._batch_counter:02d}_{source_tag}"
        # Chuẩn hóa ngoài lock để không khóa luồng chính/reader lâu
        parsed_rows = []
        prev_v1 = None
        for idx, (dt_us, dp6, v0_6, v1_6) in enumerate(_iter_normalized_segments(segments, kind_label)):
            if prev_v1 is None:
                dv6 = (0.0,) * 6
            else:
                dv6 = tuple(v0_6[j] - prev_v1[j] for j in range(6))
            prev_v1 = v1_6
            parsed_rows.append((bid, idx, str(kind_label), dt_us, *dp6, *v0_6, *v1_6, *dv6))
        with self._lock:
            if not self.active:
                return 0
            room = max(0, self.MAX_PVT_ROWS - len(self._pvt_rows))
            if room < len(parsed_rows):
                self._pvt_truncated = True
                parsed_rows = parsed_rows[:room]
            self._pvt_rows.extend(parsed_rows)
            self._append_event_locked(self._rel_t(), "PVT_BATCH", f"Đã ghi {len(parsed_rows)} đoạn ({kind_label}, batch={bid})")
            return len(parsed_rows)

    def on_status(self, st_dict, raw_payload, app, *, stamp=None):
        """Ghi 1 khung STATUS thô ở đủ 50-100 Hz (O(1) append vào list RAM, 0 đĩa)."""
        if not self.active or not isinstance(st_dict, dict):
            return
        now_s = time.monotonic() if stamp is None else float(stamp)
        pc_t = max(0.0, now_s - self._t0_mono)
        mcu_ms = int(st_dict.get("uptime_ms", 0))
        flags = int(st_dict.get("flags", 0))
        faults = int(st_dict.get("faults", 0))
        status_aux = int(raw_payload[55]) if (raw_payload is not None and len(raw_payload) >= 56) else 0
        moving = 1 if bool(st_dict.get("moving", flags & 0x08)) else 0
        queued = int(st_dict.get("queued", 0))
        cmd_raw = tuple(int(x) for x in st_dict.get("commanded", (0,) * 6))
        enc_raw = tuple(int(x) for x in st_dict.get("encoder", (0,) * 6))
        scales = getattr(app, "scales", (200.0,) * 6)
        enc_scales = getattr(app, "enc_scales", (200.0,) * 6)
        enc_org = getattr(app, "_encoder_origin_deg", None) or (0.0, 90.0, 0.0, 0.0, -90.0, 0.0)
        q_cmd = tuple(float(cmd_raw[j]) / float(scales[j]) for j in range(6))
        q_enc = tuple(float(enc_org[j]) + float(enc_raw[j]) / float(enc_scales[j]) for j in range(6))
        err_deg = tuple(q_cmd[j] - q_enc[j] for j in range(6))
        feed_pct = _sf(getattr(getattr(app, "feed_override_var", None), "get", lambda: 100.0)(), 100.0)
        if queued <= 0:
            buffer_ms = 0.0
        else:
            infl_ms = 0.0
            link = getattr(app, "link", None)
            if link is not None and callable(getattr(link, "remaining_cushion_ms", None)):
                with suppress(Exception):
                    infl_ms = float(link.remaining_cushion_ms(feed_pct))
            buffer_ms = infl_ms + (float(queued) * 15.0) / max(0.10, feed_pct * 0.01)

        with self._lock:
            if not self.active:
                return
            if len(self._status_rows) >= self.MAX_STATUS_ROWS:
                self._status_truncated = True
                return
            dt_pc_ms = ((pc_t - self._prev_pc_t) * 1000.0) if self._prev_pc_t is not None else 0.0
            dt_mcu_ms = float(mcu_ms - self._prev_mcu_ms) if self._prev_mcu_ms is not None else 0.0
            if self._prev_q_cmd is not None and (dt_mcu_ms > 0.5 or dt_pc_ms > 0.5):
                dt_s = (dt_mcu_ms * 1e-3) if (0.5 < dt_mcu_ms < 5000.0) else max(1e-4, dt_pc_ms * 1e-3)
                dq_cmd = tuple((q_cmd[j] - self._prev_q_cmd[j]) / dt_s for j in range(6))
                dq_enc = tuple((q_enc[j] - self._prev_q_enc[j]) / dt_s for j in range(6))
            else:
                dq_cmd = (0.0,) * 6
                dq_enc = (0.0,) * 6
            self._prev_pc_t = pc_t
            self._prev_mcu_ms = mcu_ms
            self._prev_q_cmd = q_cmd
            self._prev_q_enc = q_enc
            dma_us, isr_pct, u_fr, u_ov, u_no, u_dma, u_tot = self._last_diag_metrics
            self._status_rows.append((
                pc_t, mcu_ms, dt_pc_ms, dt_mcu_ms, flags, faults, status_aux,
                moving, queued, buffer_ms, feed_pct, dma_us, isr_pct,
                u_fr, u_ov, u_no, u_dma, u_tot, self._last_wcet_us, self._last_res_guard_pct,
                *cmd_raw, *enc_raw, *q_cmd, *q_enc, *err_deg, *dq_cmd, *dq_enc,
            ))
            # Phân tách pha ARM khởi động / giữa lượt đang bơm / xả đuôi sau STREAM_DONE để không báo giả UNDERRUN
            if not moving:
                self._stream_tail_drain = False
                if not self._stream_active:
                    self._last_pump_ts = None
            link_obj = getattr(app, "link", None)
            host_has_rem = False
            if link_obj is not None:
                segs_l = getattr(link_obj, "_stream_segments", None)
                if segs_l is not None:
                    host_has_rem = True
            if self._stream_active and self._stream_pumped_any:
                phase_tag = "streaming"
            elif self._stream_tail_drain:
                phase_tag = "tail_drain"
            elif self._stream_active and (not self._stream_pumped_any):
                phase_tag = "arm"
            elif host_has_rem:
                phase_tag = "streaming"
            else:
                phase_tag = "tail_drain" if moving else "idle"
            self._status_stream_phase.append(phase_tag)
            if moving and phase_tag == "streaming" and (queued == 0 or buffer_ms <= 0.0):
                self._append_event_locked(pc_t, "UNDERRUN", f"mcu_ms={mcu_ms} moving=1 queued={queued} buffer_ms={buffer_ms:.1f}")
            elif moving and (dt_mcu_ms > 35.0 or dt_pc_ms > 45.0):
                self._append_event_locked(pc_t, "STALL", f"mcu_ms={mcu_ms} dt_mcu={dt_mcu_ms:.1f}ms dt_pc={dt_pc_ms:.1f}ms queued={queued}")

    def _compute_anomalies(self, status_rows, diag_rows, pvt_rows, events, duration_s, uart_start, uart_end, status_phases=None):
        n_st = len(status_rows)
        n_lqr = sum(1 for r in diag_rows if r[1] == "LQR_0xB1")
        n_vib = sum(1 for r in diag_rows if r[1] == "VIB_0xB3")
        max_dt_pc = 0.0
        max_dt_mcu = 0.0
        min_buf_mv = None
        min_q_mv = None
        underruns = 0
        tail_drain_frames = 0
        arm_frames = 0
        max_dma_us = 0.0
        max_isr_pct = 0.0
        max_wcet = 0
        min_rg = 100.0
        max_err = [0.0] * 6
        max_dq_cmd = [0.0] * 6
        max_dq_enc = [0.0] * 6
        max_ddq_cmd = [0.0] * 6
        max_ddq_enc = [0.0] * 6
        candidates = []

        # Chỉ số cột trong status_rows:
        # 0:pc_t, 1:mcu_ms, 2:dt_pc, 3:dt_mcu, 7:moving, 8:queued, 9:buffer_ms,
        # 11:dma_fill_us, 12:isr_cpu_pct, 17:uart_err_total, 18:wcet_us, 19:res_guard_pct,
        # 44..49:err_deg, 50..55:dq_cmd, 56..61:dq_enc
        prev_r = None
        for idx, r in enumerate(status_rows):
            pc_t, mcu_ms, dt_pc, dt_mcu = r[0], r[1], r[2], r[3]
            moving, queued, buf_ms = r[7], r[8], r[9]
            phase_i = status_phases[idx] if (status_phases is not None and idx < len(status_phases)) else "streaming"
            if idx > 0:
                if dt_pc > max_dt_pc:
                    max_dt_pc = dt_pc
                if dt_mcu > max_dt_mcu:
                    max_dt_mcu = dt_mcu
            if r[11] > max_dma_us:
                max_dma_us = r[11]
            if r[12] > max_isr_pct:
                max_isr_pct = r[12]
            if r[18] > max_wcet:
                max_wcet = int(r[18])
            if 0.0 < r[19] < min_rg:
                min_rg = r[19]
            if moving:
                if phase_i == "streaming":
                    if min_buf_mv is None or buf_ms < min_buf_mv:
                        min_buf_mv = buf_ms
                    if min_q_mv is None or queued < min_q_mv:
                        min_q_mv = queued
                    if queued == 0 or buf_ms <= 0.0:
                        underruns += 1
                elif phase_i == "tail_drain":
                    tail_drain_frames += 1
                elif phase_i == "arm":
                    arm_frames += 1

            cur_ddq_c = [0.0] * 6
            cur_ddq_e = [0.0] * 6
            dt_s = (dt_mcu * 1e-3) if (0.5 < dt_mcu < 5000.0) else (dt_pc * 1e-3 if dt_pc > 0.5 else 0.0)
            for j in range(6):
                ae = abs(r[44 + j])
                if ae > max_err[j]:
                    max_err[j] = ae
                adc = abs(r[50 + j])
                if adc > max_dq_cmd[j]:
                    max_dq_cmd[j] = adc
                ade = abs(r[56 + j])
                if ade > max_dq_enc[j]:
                    max_dq_enc[j] = ade
                if prev_r is not None and dt_s > 1e-4:
                    dd_c = (r[50 + j] - prev_r[50 + j]) / dt_s
                    dd_e = (r[56 + j] - prev_r[56 + j]) / dt_s
                    cur_ddq_c[j], cur_ddq_e[j] = dd_c, dd_e
                    if abs(dd_c) > max_ddq_cmd[j]:
                        max_ddq_cmd[j] = abs(dd_c)
                    if abs(dd_e) > max_ddq_enc[j]:
                        max_ddq_enc[j] = abs(dd_e)

            # Chấm điểm sự kiện bất thường để gom top10_jerk_events
            if idx > 0:
                best_j_c = max(range(6), key=lambda k: abs(cur_ddq_c[k]))
                best_j_e = max(range(6), key=lambda k: abs(cur_ddq_e[k]))
                peak_dd_c = abs(cur_ddq_c[best_j_c])
                peak_dd_e = abs(cur_ddq_e[best_j_e])
                u_jump = (r[17] - prev_r[17]) if prev_r is not None else 0
                is_und = bool(moving and phase_i == "streaming" and (queued == 0 or buf_ms <= 0.0))
                score = 0.0
                kind_ev = None
                ax_ev = best_j_e + 1
                detail = ""
                if is_und:
                    score = 10000.0 + max(peak_dd_e, peak_dd_c)
                    kind_ev = "buffer_underrun"
                    detail = f"Đệm STM32 cạn khi đang chạy (queued={queued}, buffer={buf_ms:.1f}ms)"
                elif u_jump > 0:
                    score = 8000.0 + u_jump * 100.0
                    kind_ev = "uart_err_jump"
                    detail = f"Lỗi UART tăng +{u_jump} (tổng {r[17]})"
                elif dt_mcu > 30.0 or dt_pc > 45.0:
                    score = 5000.0 + max(dt_mcu, dt_pc) * 20.0
                    kind_ev = "timing_gap"
                    detail = f"Trễ khung STATUS (dt_mcu={dt_mcu:.1f}ms, dt_pc={dt_pc:.1f}ms, q={queued})"
                elif max(peak_dd_c, peak_dd_e) > 5.0:
                    score = max(peak_dd_c, peak_dd_e)
                    if peak_dd_e >= peak_dd_c:
                        kind_ev, ax_ev = "enc_accel_spike", best_j_e + 1
                        detail = f"Giật Encoder K{ax_ev}: ddq_enc={cur_ddq_e[best_j_e]:+.1f} deg/s2 (dq={r[56+best_j_e]:+.1f})"
                    else:
                        kind_ev, ax_ev = "cmd_accel_spike", best_j_c + 1
                        detail = f"Giật lệnh K{ax_ev}: ddq_cmd={cur_ddq_c[best_j_c]:+.1f} deg/s2 (dq={r[50+best_j_c]:+.1f})"
                if kind_ev is not None:
                    candidates.append({
                        "pc_t_s": round(pc_t, 4),
                        "mcu_ms": mcu_ms,
                        "kind": kind_ev,
                        "score": round(score, 2),
                        "axis": f"K{ax_ev}",
                        "dt_mcu_ms": round(dt_mcu, 2),
                        "dt_pc_ms": round(dt_pc, 2),
                        "queued": queued,
                        "buffer_ms": round(buf_ms, 2),
                        "ddq_cmd_deg_s2": round(cur_ddq_c[ax_ev - 1], 2),
                        "ddq_enc_deg_s2": round(cur_ddq_e[ax_ev - 1], 2),
                        "dq_cmd_deg_s": round(r[50 + ax_ev - 1], 2),
                        "dq_enc_deg_s": round(r[56 + ax_ev - 1], 2),
                        "err_deg": round(r[44 + ax_ev - 1], 4),
                        "detail": detail,
                    })
            prev_r = r

        # Bổ sung thống kê wcet / res_guard từ gói 0xB1 / 0xB3 (kể cả khi chưa có STATUS sau đó)
        for dr in diag_rows:
            if dr[1] == "LQR_0xB1" and isinstance(dr[4], (int, float)) and int(dr[4]) > max_wcet:
                max_wcet = int(dr[4])
            elif dr[1] == "VIB_0xB3" and isinstance(dr[6], (int, float)) and 0 < int(dr[6]) and (int(dr[6]) * 0.1) < min_rg:
                min_rg = int(dr[6]) * 0.1

        # Kiểm tra bước nhảy vận tốc ở mối nối giữa 2 đoạn PVT liên tiếp (dv_seam1..6 ở chỉ số 22..27)
        pvt_max_seam = [0.0] * 6
        for pr in pvt_rows:
            if pr[1] <= 0:
                continue
            best_j = 0
            best_v = 0.0
            for j in range(6):
                av = abs(pr[22 + j])
                if av > pvt_max_seam[j]:
                    pvt_max_seam[j] = av
                if av > best_v:
                    best_v, best_j = av, j
            if best_v > 50.0:
                candidates.append({
                    "pc_t_s": -1.0,
                    "mcu_ms": -1,
                    "kind": "pvt_seam_jump",
                    "score": round(4000.0 + best_v, 2),
                    "axis": f"K{best_j + 1}",
                    "batch_id": pr[0],
                    "seg_idx": pr[1],
                    "dv_seam_step_s": round(pr[22 + best_j], 2),
                    "detail": f"Mối nối PVT {pr[0]}[{pr[1]}] nhảy vận tốc K{best_j + 1}: dv={pr[22 + best_j]:+.1f} step/s",
                })

        candidates.sort(key=lambda x: x["score"], reverse=True)
        top10 = candidates[:10]

        zero_u = {"framing": 0, "overrun": 0, "noise": 0, "dma_rx_err": 0, "total": 0}
        u_st = dict(uart_start) if isinstance(uart_start, dict) else dict(zero_u)
        u_en = dict(uart_end) if isinstance(uart_end, dict) else dict(u_st)
        u_dl = {k: int(u_en.get(k, 0) - u_st.get(k, 0)) for k in ("framing", "overrun", "noise", "dma_rx_err", "total")}

        return {
            "duration_s": round(float(duration_s), 3),
            "status_frames": n_st,
            "lqr_diag_frames": n_lqr,
            "vib_diag_frames": n_vib,
            "pvt_segments_logged": len(pvt_rows),
            "event_count": len(events),
            "status_truncated": bool(self._status_truncated),
            "pvt_truncated": bool(self._pvt_truncated),
            "max_dt_pc_ms": round(max_dt_pc, 2),
            "max_dt_mcu_ms": round(max_dt_mcu, 2),
            "min_buffer_ms_while_moving": (round(min_buf_mv, 2) if min_buf_mv is not None else None),
            "min_queued_while_moving": (int(min_q_mv) if min_q_mv is not None else None),
            "underrun_frames_while_moving": int(underruns),
            "tail_drain_frames": int(tail_drain_frames),
            "arm_frames": int(arm_frames),
            "uart_err_start": u_st,
            "uart_err_end": u_en,
            "uart_err_delta": u_dl,
            "max_dma_fill_us": round(max_dma_us, 2),
            "max_isr_cpu_pct": round(max_isr_pct, 2),
            "max_wcet_us": int(max_wcet),
            "min_res_guard_pct": round(min_rg, 2),
            "max_abs_err_deg": [round(x, 4) for x in max_err],
            "max_dq_cmd_deg_s": [round(x, 2) for x in max_dq_cmd],
            "max_dq_enc_deg_s": [round(x, 2) for x in max_dq_enc],
            "max_ddq_cmd_deg_s2": [round(x, 2) for x in max_ddq_cmd],
            "max_ddq_enc_deg_s2": [round(x, 2) for x in max_ddq_enc],
            "pvt_max_seam_dv_step_s": [round(x, 2) for x in pvt_max_seam],
            "top10_jerk_events": top10,
        }

    def stop_and_save(self, app, out_dir):
        """Dừng ghi, tính anomalies và nén 5 tệp vào 1 tệp debug_run_YYYYMMDD_HHMMSS.zip."""
        with self._lock:
            if not self.active:
                return None, None
            self.active = False
            duration_s = max(0.0, time.monotonic() - self._t0_mono)
            self._append_event_locked(duration_s, "RECORDER", "Dừng ghi và xuất tệp .zip hộp đen")
            status_rows = list(self._status_rows)
            status_phases = list(self._status_stream_phase)
            diag_rows = list(self._diag_rows)
            pvt_rows = list(self._pvt_rows)
            events = list(self._events)
            cfg_start = dict(self._config_start)
            started_wall = self._started_wall
            uart_start = dict(self._uart_err_start) if self._uart_err_start is not None else None
            uart_end = dict(self._uart_err_end) if self._uart_err_end is not None else None
            last_usb_diag = dict(self._last_usb_diag) if isinstance(self._last_usb_diag, dict) else None
            cfg_chg_cnt = int(self._config_changes_count)
            self._config_changes_count = 0
            self._status_rows.clear()
            self._status_stream_phase.clear()
            self._diag_rows.clear()
            self._pvt_rows.clear()
            self._events.clear()
            self._seen_pvt_batch_ids.clear()
            self._stream_active = self._stream_pumped_any = self._stream_tail_drain = False
            self._last_pump_ts = None

        cfg_end = capture_app_config_snapshot(app)
        anomalies = self._compute_anomalies(status_rows, diag_rows, pvt_rows, events, duration_s, uart_start, uart_end, status_phases=status_phases)
        pc_dec_bad = 0
        with suppress(Exception):
            dec = getattr(getattr(app, "link", None), "_decoder", None)
            if dec is not None:
                pc_dec_bad = int(getattr(dec, "bad", 0) or 0)
        anomalies["pc_decoder_bad"] = pc_dec_bad

        usb_diag_final = cfg_end.get("usb_diag") or last_usb_diag or cfg_start.get("usb_diag")
        transport_final = cfg_end.get("transport") or cfg_start.get("transport") or "UART"
        meta = {
            "schema_version": "1.0",
            "hmi_version": cfg_end.get("hmi_version") or cfg_start.get("hmi_version"),
            "fw_ver_str": cfg_end.get("fw_ver_str") or cfg_start.get("fw_ver_str"),
            "started_at": started_wall,
            "stopped_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "duration_s": round(duration_s, 3),
            "transport": transport_final,
            "usb_diag": usb_diag_final,
            "config_start": cfg_start,
            "config_end": cfg_end,
            "config_changes_count": cfg_chg_cnt,
            "anomalies": anomalies,
        }

        ts_name = time.strftime("%Y%m%d_%H%M%S")
        base_out = os.path.abspath(out_dir)
        zip_path = os.path.join(base_out, f"debug_run_{ts_name}.zip")
        suffix = 1
        while os.path.exists(zip_path):
            zip_path = os.path.join(base_out, f"debug_run_{ts_name}_{suffix}.zip")
            suffix += 1

        def _fmt_csv(header, rows, fmt_row):
            buf = io.StringIO()
            w = csv.writer(buf, lineterminator="\n")
            w.writerow(header)
            for row in rows:
                w.writerow(fmt_row(row))
            return buf.getvalue().encode("utf-8")

        def _fmt_status(r):
            return (
                f"{r[0]:.4f}", r[1], f"{r[2]:.2f}", f"{r[3]:.2f}", r[4], r[5], r[6],
                r[7], r[8], f"{r[9]:.2f}", f"{r[10]:.1f}", f"{r[11]:.2f}", f"{r[12]:.2f}",
                r[13], r[14], r[15], r[16], r[17], r[18], f"{r[19]:.1f}",
                *r[20:32],
                *(f"{x:.4f}" for x in r[32:50]),
                *(f"{x:.2f}" for x in r[50:62]),
            )

        def _fmt_diag(r):
            out = [f"{r[0]:.4f}", r[1], r[2], r[3], r[4], r[5], r[6]]
            for v in r[7:]:
                out.append(f"{v:.4f}" if isinstance(v, float) else v)
            return out

        def _fmt_pvt(r):
            return (
                r[0], r[1], r[2], f"{r[3]:.1f}",
                *r[4:10],
                *(f"{x:.2f}" for x in r[10:28]),
            )

        ev_lines = [f"[{t_s:09.4f}s] [{hms}] [{tag}] {msg}" for (t_s, hms, tag, msg) in events]
        ev_bytes = ("\n".join(ev_lines) + ("\n" if ev_lines else "")).encode("utf-8")

        with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
            zf.writestr("01_summary_meta.json", json.dumps(meta, ensure_ascii=False, indent=2).encode("utf-8"))
            zf.writestr("02_status_telemetry.csv", _fmt_csv(STATUS_CSV_HEADER, status_rows, _fmt_status))
            zf.writestr("03_lqr_vib_diag.csv", _fmt_csv(DIAG_CSV_HEADER, diag_rows, _fmt_diag))
            zf.writestr("04_planned_pvt_segments.csv", _fmt_csv(PVT_CSV_HEADER, pvt_rows, _fmt_pvt))
            zf.writestr("05_events_and_log.txt", ev_bytes)

        return zip_path, anomalies
