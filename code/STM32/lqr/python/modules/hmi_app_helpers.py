# -*- coding: utf-8 -*-
"""Lazy-loaded UI & motion helpers delegated from modules.hmi_lqr_vib_panels."""
import _thread
import math
import os
import time
from modules import hmi_lqr_vib_panels as _hmi
suppress, _LazyMod = _hmi.suppress, _hmi._LazyMod
re, struct, tk, ttk, threading = _LazyMod("re"), _LazyMod("struct"), _LazyMod("tkinter"), _LazyMod("tkinter.ttk"), _LazyMod("threading")
_BG_COMPUTE_LOCK = _thread.allocate_lock()
_LAST_COM_PORT_RAM = ""
STM32_USB_CDC_VID, STM32_USB_CDC_PID, USB_C_BAUD_DISPLAY = 0x0483, 0x5740, "12 Mbps"
USB_C_5V_SAFETY_HINT = "Đang dùng USB-C: nhớ rút jumper JP_5V_MCU1 nếu đang cấp nguồn 5V ngoài cho mạch Shield"
def extract_com_device(port_text):
    """Tách tên cổng COM gốc từ nhãn Combobox ('COM7 [USB-C STM32]' -> 'COM7', 'COM5' -> 'COM5')."""
    s = str(port_text or "").strip()
    for sep in ("[", "("):
        if sep in s: s = s.split(sep, 1)[0].strip()
    return s.split()[0].strip() if s else ""
def _parse_usb_hex_id(val):
    if val is None or isinstance(val, bool): return None
    if isinstance(val, int): return val
    if not (s := str(val).strip()): return None
    with suppress(ValueError): return int(s, 16) if s.lower().startswith("0x") else int(s, 10)
    return None
def _pos_baud_str(val):
    s = str(val or "").strip()
    return s if (s.isdigit() and int(s) > 0) else ""
def _port_fields(port_info):
    g = (lambda k, d=None: port_info.get(k, d)) if isinstance(port_info, dict) else (lambda k, d=None: getattr(port_info, k, d))
    dev_raw = (g("device") or g("port") or "") if isinstance(port_info, dict) else g("device", port_info)
    return extract_com_device(dev_raw), _parse_usb_hex_id(g("vid")), _parse_usb_hex_id(g("pid")), str(g("product") or ""), str(g("description") or ""), str(g("hwid") or "")
def is_stm32_usb_cdc_port(port_info):
    """Nhận diện cổng USB-C CDC-ACM của STM32H723 (VID=0x0483/PID=0x5740; loại trừ tuyệt đối ST-Link VCP)."""
    if port_info is None: return False
    if isinstance(port_info, str):
        sl = port_info.lower()
        if "stlink" in sl or "st-link" in sl: return False
        if (m_pid := re.search(r"(?:vid_0483[&+]pid_|0483:)([0-9a-f]{4})", sl)) and m_pid.group(1) != "5740": return False
        return any(tok in sl for tok in ("[usb-c", "stm32h723 robot 6-dof", "stmicroelectronics virtual com", "vid_0483&pid_5740", "0483:5740"))
    _dev, vid, pid, prod, desc, hwid = _port_fields(port_info)
    hwid_l, text_l = hwid.lower(), f"{prod} {desc}".lower()
    if any(tok in text_l or tok in hwid_l for tok in ("stlink", "st-link")): return False
    if vid == STM32_USB_CDC_VID and pid is not None and pid != STM32_USB_CDC_PID: return False
    if (m_pid := re.search(r"(?:vid_0483[&+]pid_|0483:)([0-9a-f]{4})", hwid_l)) and m_pid.group(1) != "5740": return False
    if (vid == STM32_USB_CDC_VID and pid == STM32_USB_CDC_PID) or ("vid_0483&pid_5740" in hwid_l) or ("0483:5740" in hwid_l): return True
    if ("stm32h723 robot 6-dof" in text_l) or ("stmicroelectronics virtual com" in text_l): return True
    return ("usb serial" in text_l) and (vid == STM32_USB_CDC_VID or ("vid_0483" in hwid_l) or ("0483:" in hwid_l))
def format_port_label(device, is_usb_cdc):
    """Định dạng nhãn cổng COM rõ kênh: 'COMx [USB-C STM32]' hoặc 'COMy [UART]'."""
    return f"{dev} [USB-C STM32]" if (dev := extract_com_device(device)) and bool(is_usb_cdc) else (f"{dev} [UART]" if dev else "")
def _port_natural_sort_key(dev):
    return tuple((0, int(p)) if p.isdigit() else (1, p.lower()) for p in re.split(r"(\d+)", str(dev or "")) if p)
def classify_serial_port(port_info):
    """Phân loại 1 đối tượng cổng từ serial.tools.list_ports.comports() thành metadata chuẩn."""
    dev, vid, pid, prod, desc, hwid = _port_fields(port_info)
    is_usb, dl = is_stm32_usb_cdc_port(port_info), f"{prod} {desc}".lower()
    if is_usb: score = 200
    elif any(k in dl for k in ("ftdi", "ft232", "cp210", "ch340", "usb serial", "uart", "stlink", "st-link", "stm")): score = 60
    else: score = 20 if (desc and desc.lower() != "n/a") else 0
    return {"device": dev, "is_usb_cdc": is_usb, "transport": "USB-C" if is_usb else "UART", "label": format_port_label(dev, is_usb), "desc": desc, "product": prod, "vid": vid, "pid": pid, "hwid": hwid, "score": score}
def scan_classified_com_ports(comports_fn=None):
    """Quét và xếp hạng cổng COM dùng chung cho robot_control.py và vibration_test.py (ưu tiên USB-C STM32)."""
    if comports_fn is None:
        from serial.tools import list_ports as _lp
        comports_fn = _lp.comports
    by_dev = {}
    for item in list(comports_fn()):
        meta = classify_serial_port(item)
        if (dev := meta["device"]) and ((prev := by_dev.get(dev)) is None or meta["score"] > prev["score"]): by_dev[dev] = meta
    entries = sorted(by_dev.values(), key=lambda m: (0 if m["is_usb_cdc"] else 1, -int(m["score"]), _port_natural_sort_key(m["device"])))
    pref = entries[0] if entries else None
    return {"entries": entries, "labels": [m["label"] for m in entries], "devices": [m["device"] for m in entries], "meta_by_dev": {m["device"]: m for m in entries}, "preferred_label": pref["label"] if pref else None, "preferred_device": pref["device"] if pref else None, "has_usb_cdc": any(m["is_usb_cdc"] for m in entries)}
def _resolve_port_is_usb_cdc(app, port_raw, port_dev, rg=None):
    """Xác định kênh USB-C hay UART cho cổng đang chọn (khớp cả 'COM7' thô lẫn 'COM7 [USB-C STM32]')."""
    meta_map = getattr(app, "_port_meta_by_dev", None)
    if isinstance(meta_map, dict) and port_dev in meta_map: return bool(meta_map[port_dev].get("is_usb_cdc", False))
    if "[usb-c" in str(port_raw or "").lower(): return True
    if rg is not None and getattr(app, "_auto_scan", True) and not meta_map and port_dev:
        with suppress(Exception):
            scan = scan_classified_com_ports(comports_fn=rg._get_list_ports_module().comports)
            app._port_meta_by_dev = dict(scan["meta_by_dev"])
            if port_dev in scan["meta_by_dev"]: return bool(scan["meta_by_dev"][port_dev]["is_usb_cdc"])
    return False
def sync_baud_entry_for_port(app, rg=None):
    """Đồng bộ ô BAUD theo cổng đang chọn/kết nối: USB-C -> '12 Mbps' (disabled), UART -> khôi phục baud số."""
    baud_var, ent_baud = getattr(app, "baud_var", None), getattr(app, "ent_baud", None)
    def_baud = str(int(getattr(rg, "DEFAULT_BAUD", getattr(app, "DEFAULT_BAUD", 460800)) or 460800))
    is_conn, link = bool(getattr(app, "connected", False)), getattr(app, "link", None)
    if is_conn and link is not None and getattr(link, "is_open", False):
        is_usb = bool(getattr(link, "is_usb_cdc", False))
    else:
        port_raw = ""
        if (pv := getattr(app, "port_var", None)) is not None:
            with suppress(Exception): port_raw = str(pv.get() or "").strip()
        is_usb = _resolve_port_is_usb_cdc(app, port_raw, extract_com_device(port_raw), rg=rg)
    if baud_var is not None:
        cur_b = ""
        with suppress(Exception): cur_b = str(baud_var.get() or "").strip()
        if valid_b := _pos_baud_str(cur_b):
            app._saved_uart_baud = valid_b
        elif is_usb and not getattr(app, "_saved_uart_baud", None):
            app._saved_uart_baud = def_baud
        if is_usb and cur_b != USB_C_BAUD_DISPLAY:
            with suppress(Exception): baud_var.set(USB_C_BAUD_DISPLAY)
        elif (not is_usb) and not valid_b:
            restore_val = _pos_baud_str(getattr(app, "_saved_uart_baud", "")) or def_baud
            with suppress(Exception): baud_var.set(restore_val)
    if ent_baud is not None: _try_cfg(ent_baud, state="disabled" if (is_usb or is_conn) else "normal")
    return is_usb
_BG_LOCKED_CONTROLS = ("btn_import", "btn_check", "btn_compute", "btn_simulate", "btn_quick_compose", "btn_load_sample", "btn_refresh_samples", "btn_res_analyze", "btn_run_qd", "cmb_test_samples", "cmb_dh_d6", "btn_edit_d6", "ent_base_pad_mm", "cmb_ppr", "cmb_motor_ppr",)
_BG_READONLY_COMBOS = frozenset(("cmb_test_samples", "cmb_ppr", "cmb_motor_ppr"))
_BG_DH_PPR_CONTROLS = frozenset(("cmb_dh_d6", "btn_edit_d6", "ent_base_pad_mm", "cmb_ppr", "cmb_motor_ppr"))
def _try_cfg(w, **kw):
    if w is not None:
        with suppress(Exception): w.configure(**kw)
def _pack_vis(w, show, **kw):
    if w is None: return
    with suppress(Exception):
        mapped = bool(w.winfo_manager())
        if show and not mapped: w.pack(**kw)
        elif not show and mapped: w.pack_forget()
def _call_done(on_done, val):
    if callable(on_done): on_done(val)
    return val
_fail = _hmi._log_ret
_log_ok = lambda app, msg, tag, ret = True: _hmi._log_ret(app, msg, tag, ret)
_gw = _hmi._gw
def _sync_ret(app, msg, tag, ret = False):
    app._sync_control_buttons_ui()
    return _hmi._log_ret(app, msg, tag, ret)
def _clear_estop_guard(app, *, clear_guard = True):
    if clear_guard: app._estop_guard_until = 0.0
    app._estop_pending_seq = None
    if callable(c_fn := getattr(app, "_cancel_estop_retry", None)): c_fn()
def _restore_bg_controls(app, attrs):
    d6_open = bool(getattr(app, "_d6_edit_unlocked", False))
    for attr in attrs:
        if attr != "btn_run_qd": _try_cfg(getattr(app, attr, None), state=("normal" if d6_open else "readonly") if attr == "cmb_dh_d6" else ("readonly" if attr in _BG_READONLY_COMBOS else "normal"))
def _schedule_dh_unlock_poll(app):
    if getattr(app, "_closed", False): return
    if callable(cancel_fn := getattr(app, "_cancel_after", None)): cancel_fn("_bg_dh_unlock_after_id")
    def _tick():
        app._bg_dh_unlock_after_id = None
        if getattr(app, "_closed", False) or getattr(app, "_bg_job_active", False): return
        if not _BG_COMPUTE_LOCK.locked(): return _restore_bg_controls(app, _BG_DH_PPR_CONTROLS)
        with suppress(Exception): app._bg_dh_unlock_after_id = app.root.after(40, _tick)
    with suppress(Exception): app._bg_dh_unlock_after_id = app.root.after(40, _tick)
def _should_run_bg_sync(app, sync = None):
    return bool(sync) if sync is not None else bool(getattr(app, "_force_sync_bg_jobs", False) or os.environ.get("PYTEST_CURRENT_TEST"))
def _sync_dh_on_main_thread(base_pad_mm, d6_mm):
    from modules import thong_so_robot as _tsr
    if abs(float(d6_mm) - float(_tsr.D_MM[5])) <= 1e-9 and abs(float(base_pad_mm) - float(getattr(_tsr, "_ACTIVE_BASE_PAD_MM", 0.0))) <= 1e-9: return
    with (getattr(_tsr, "DH_GEOMETRY_LOCK", None) or suppress()): _tsr.set_base_pad_and_d6_mm(base_pad_mm=float(base_pad_mm), d6_mm=float(d6_mm))
def _clear_bg_state(app):
    app._bg_job_active, app._bg_job_label, app._bg_job_thread = False, "", None
    app_set_bg_job_ui(app, False)
def app_set_bg_job_ui(app, busy, label = ""):
    """Bật/tắt Progressbar nền + con trỏ watch; TUYỆT ĐỐI không khóa STOP KHẨN / DỪNG LỆNH / XÓA."""
    pbar, lbl, sv = getattr(app, "pbar_bg_job", None), getattr(app, "lbl_bg_job", None), getattr(app, "_bg_job_status_var", None)
    _try_cfg(getattr(app, "root", None), cursor="watch" if busy else "")
    with suppress(Exception):
        if sv is not None: sv.set((f"⏳ {label}..." if label else "⏳ Đang xử lý...") if busy else "")
        if pbar is not None: pbar.start(12) if busy else pbar.stop()
    _pack_vis(pbar, busy, side="right", padx=(4, 6), pady=0)
    _pack_vis(lbl, busy, side="right", padx=(6, 0), pady=0)
    if busy:
        for attr in ("btn_estop_hdr", "btn_soft_stop_hdr"): _try_cfg(getattr(app, attr, None), cursor="hand2")
        for attr in _BG_LOCKED_CONTROLS: _try_cfg(getattr(app, attr, None), state="disabled")
    elif not getattr(app, "_closed", False):
        dh_busy = bool(_BG_COMPUTE_LOCK.locked())
        _restore_bg_controls(app, tuple(a for a in _BG_LOCKED_CONTROLS if not (dh_busy and a in _BG_DH_PPR_CONTROLS)))
        if dh_busy: _schedule_dh_unlock_poll(app)
    if not getattr(app, "_closed", False):
        with suppress(Exception): app._sync_control_buttons_ui()
def _drain_q(q):
    out = []
    if q is not None:
        with suppress(Exception):
            while True: out.append(q.get_nowait())
    return out
def app_invalidate_bg_jobs(app, reason = ""):
    app._bg_job_gen = int(getattr(app, "_bg_job_gen", 0)) + 1
    if isinstance(cbs := getattr(app, "_bg_job_callbacks", None), dict): cbs.clear()
    app._cancel_after("_bg_job_after_id")
    _drain_q(getattr(app, "_bg_job_queue", None))
    if getattr(app, "_bg_job_active", False): _clear_bg_state(app)
    return int(app._bg_job_gen)
def app_poll_bg_jobs(app):
    app._bg_job_after_id = None
    cbs, handled = getattr(app, "_bg_job_callbacks", None), False
    for gen, ok_flag, payload in _drain_q(getattr(app, "_bg_job_queue", None)):
        cb_pair = cbs.pop(gen, None) if isinstance(cbs, dict) else None
        if getattr(app, "_closed", False) or gen != getattr(app, "_bg_job_gen", -1): continue
        _clear_bg_state(app)
        if cb_pair is not None and callable(cb := (cb_pair[0] if ok_flag else cb_pair[1])):
            try:
                cb(payload)
            except Exception as exc_cb:
                with suppress(Exception): app._log(f"LỖI xử lý kết quả tác vụ nền: {_fmt_err_vi(app, exc_cb, 'xử lý tác vụ nền')}", "HỆ THỐNG")
        handled = True
    if getattr(app, "_bg_job_active", False) and not getattr(app, "_closed", False) and getattr(app, "_bg_job_after_id", None) is None:
        with suppress(Exception): app._bg_job_after_id = app.root.after(25, app._poll_bg_jobs)
    return handled
def app_run_bg_job(app, *, label, work_fn, on_success, on_error=None, sync = None):
    if _should_run_bg_sync(app, sync):
        try:
            return on_success(work_fn())
        except Exception as exc: return on_error(exc) if callable(on_error) else False
    if getattr(app, "_closed", False): return False
    if getattr(app, "_bg_job_active", False): return _fail(app, f"Đang thực hiện '{getattr(app, '_bg_job_label', '')}', vui lòng đợi hoàn tất...", "QUỸ ĐẠO")
    gen = int(getattr(app, "_bg_job_gen", 0)) + 1
    app._bg_job_gen, app._bg_job_active, app._bg_job_label = gen, True, str(label)
    cbs = app._bg_job_callbacks if isinstance(getattr(app, "_bg_job_callbacks", None), dict) else {}
    cbs[gen], app._bg_job_callbacks = (on_success, on_error), cbs
    if getattr(app, "_bg_job_queue", None) is None: app._bg_job_queue = __import__("queue").Queue()
    app_set_bg_job_ui(app, True, label=label)
    app._cancel_after("_bg_job_after_id")
    with suppress(Exception): app._bg_job_after_id = app.root.after(25, app._poll_bg_jobs)
    def _worker():
        with _BG_COMPUTE_LOCK:
            if getattr(app, "_closed", False) or gen != getattr(app, "_bg_job_gen", -1): return
            try:
                ok_f, pay = True, work_fn()
            except Exception as exc: ok_f, pay = False, exc
        if not getattr(app, "_closed", False) and gen == getattr(app, "_bg_job_gen", -1):
            with suppress(Exception): app._bg_job_queue.put((gen, ok_f, pay))
    app._bg_job_thread = threading.Thread(target=_worker, name=f"HmiBgWorker-{gen}", daemon=True)
    app._bg_job_thread.start()
    return True
def _last_com_temp_path():
    with suppress(Exception):
        import tempfile
        p = os.path.abspath(os.path.join(tempfile.gettempdir(), "stm32_robot6dof_last_com.txt"))
        return None if p.lower().startswith("e:\\datn") else p
    return None
def _load_last_connected_port(app):
    global _LAST_COM_PORT_RAM
    for cand in (getattr(app, "_dropped_com_port", ""), getattr(app, "_last_connected_port", ""), _LAST_COM_PORT_RAM):
        if s := str(cand or "").strip(): return s
    if (p := _last_com_temp_path()) and os.path.isfile(p):
        with suppress(OSError), open(p, "r", encoding="utf-8") as fh:
            if re.fullmatch(r"[A-Za-z0-9_./:-]{2,32}", raw := fh.read(64).strip()):
                _LAST_COM_PORT_RAM = raw
                return raw
    return ""
def _remember_connected_port(app, port):
    global _LAST_COM_PORT_RAM
    if not (p_s := extract_com_device(port)): return
    app._last_connected_port = _LAST_COM_PORT_RAM = p_s
    if getattr(app, "_auto_scan", True) and (dst := _last_com_temp_path()):
        with suppress(OSError), open(dst, "w", encoding="utf-8") as fh:
            fh.write(p_s)
            app._wrote_temp_last_com = True
def _active_display_points(app):
    act = getattr(app, "_active_motion_points", None)
    return act if (act is not None and len(act) > 0 and getattr(app, "_active_motion_mode", None) in ("manual", "home") and bool(getattr(app, "running", False))) else (app.points if (app.points is not None and len(app.points) > 0) else app.checked_points)
def _live_hist_snapshot(hist):
    if not hist: return None
    if callable(snap_fn := getattr(hist, "snapshot_arrays", None)): return snap_fn()
    return {"t": [float(r[0]) for r in rows], "q_step": [r[1] for r in rows], "q_enc": [r[2] for r in rows], "xyz_step": [r[3] for r in rows], "rpy_step": [r[4] for r in rows], "xyz_enc": [r[5] for r in rows], "rpy_enc": [r[6] for r in rows], "is_list": True} if (rows := list(hist)) else None
def _fmt_err_vi(app, exc, context = ""):
    fmt_fn = getattr(app, "_format_operator_error_vi", None)
    return str(fmt_fn(exc, context)) if callable(fmt_fn) else str(exc)
def _clear_traj_results(app, *, clear_info = False):
    app.checked_points = app.points = app.segments = app.pvt_segments = None
    if clear_info: app.durations = app.trajectory_info = app._planned_fk_cache = None
def _blocking_faults(app):
    return app.faults if not app.bypass_warnings else (app.faults & ~0x3F)
def _pop_link_map(link, method_name, dict_attr, lock_attr, seq):
    if link is None: return None
    if callable(fn := getattr(link, method_name, None)): return fn(int(seq))
    with (getattr(link, lock_attr, None) or suppress()): return mp.pop(int(seq), None) if isinstance(mp := getattr(link, dict_attr, None), dict) else None
def _check_guards(app, tag, checks):
    for bad, msg in checks:
        if bad: return _fail(app, msg, tag)
    return True
def _check_motion_interlocks(app, tag, verb, *, busy_bad, busy_msg, off_msg, home_hint):
    return _check_guards(app, tag, ((not app._is_link_open(), off_msg), (bool(getattr(app, "_bg_job_active", False)), f"CHẶN {verb}: Đang có tác vụ tính toán nền — vui lòng đợi hoàn tất"), (busy_bad, busy_msg), (not app.brake_released, f"CHẶN {verb}: Phanh (PB14) đang KHÓA — hãy mở PHANH trước"), (not app.on, f"CHẶN {verb}: Hệ thống chưa bật ON"), (not app.homed, f"CHẶN {verb}: Chưa xác lập gốc tọa độ — hãy bấm {home_hint} trước"), (bool(_blocking_faults(app)), f"CHẶN {verb}: Đang có cảnh báo ALM/E-STOP chưa bỏ qua")))
def _reset_live_chart_clock(app):
    app._live_chart_history.clear()
    app._live_chart_t0 = app._live_chart_pause_started_s = None
    app._live_chart_paused_total_s = 0.0
def _restore_mcu_vib_shaper_if_suppressed(app, rg=None):
    if not getattr(app, "_mcu_shaper_suppressed_for_pc_traj", False) or not app._is_link_open() or (int(getattr(app, "faults", 0) or 0) & 0xC0): return False
    vp = app.get_vib_config_params()
    vib_flag_shaper, cmd_vib_cfg = int(getattr(rg, "VIB_FLAG_SHAPER", _hmi.VIB_FLAG_SHAPER)), int(getattr(rg, "CMD_VIB_CONFIG", 0x32))
    app._mcu_shaper_suppressed_for_pc_traj = False
    if not (int(vp["flags"]) & vib_flag_shaper) or (int(vp["shaper_mode"]) == 4 and float(vp["fn2_hz"]) <= float(vp["fn1_hz"])) or app._estimate_shaper_max_delay_ms(vp) > 511.0: return False
    try:
        payload = app._pack_vib_config_safe(vp["shaper_mode"], vp["flags"], int(round(float(vp["notch_q"]) * 100.0)), vp["fn1_hz"], vp["zeta1"], vp["fn2_hz"], vp["zeta2"])
    except ValueError as exc: return _fail(app, f"CẢNH BÁO: Không khôi phục được Input Shaper MCU ({exc})", "CHỐNG RUNG")
    if (seq_v := app._send_packet(cmd_vib_cfg, payload)) is None:
        app._mcu_shaper_suppressed_for_pc_traj = True
        return False
    app._vib_cfg_pending_seq = int(seq_v)
    return _log_ok(app, f"Đã khôi phục Input Shaper MCU (0x32 seq {seq_v}, flags=0x{int(vp['flags']):02X}) sau khi kết thúc quỹ đạo PC", "CHỐNG RUNG")
def _abort_motion_ui(app, rg=None, msg = None, tag = "AN TOÀN", *, send_unlock = False):
    app._clear_motion_and_pause_state(send_unlock=send_unlock)
    _restore_mcu_vib_shaper_if_suppressed(app, rg)
    return _sync_ret(app, msg, tag, None) if msg else app._sync_control_buttons_ui()
def _finish_motion_if_idle(app, *, defer_ui = False):
    if not app.firmware_moving and app.queue_estimate == 0 and app.link._stream_segments is None and app.arm_seq is None and app._motion_defer_after_id is None:
        app.running, app._active_motion_mode, app._active_motion_points = False, "idle", None
        _restore_mcu_vib_shaper_if_suppressed(app)
        if not defer_ui: app._sync_control_buttons_ui()
        app._log("Đã hoàn tất phát xung hành trình", "STM32")
        return True
    return False
def _update_ts_flag(app, attr, prev, now):
    if not now: setattr(app, attr, None)
    elif not prev or getattr(app, attr, None) is None: setattr(app, attr, time.monotonic())
def _assert_no_self_collision(ws, err_prefix):
    import numpy as np
    no_sc = ws.get("no_self_collision")
    if not (bool(np.all(no_sc)) if no_sc is not None else bool(ws.get("all_no_self_collision", True))): raise ValueError(f"{err_prefix} (khoảng hở tối thiểu {float(np.min(ws.get('min_clearance_mm', 0.0))):.1f} mm < 60.0 mm)")
    return ws
def _check_self_collision_qrad(q_rad, err_prefix):
    from modules import dh_thuan as _dh
    return _assert_no_self_collision(_dh.check_workspace_and_self_collision_batch(q_rad), err_prefix)
def _lift_existing_popup(app, slot_key):
    if isinstance(slots := getattr(app, "_singleton_popups", None), dict) and (win := slots.get(slot_key)) is not None:
        with suppress(Exception):
            if win.winfo_exists():
                win.deiconify()
                win.lift()
                win.focus_force()
                return win
        slots.pop(slot_key, None)
    return None
def _register_singleton_popup(app, slot_key, win):
    if win is None: return None
    slots = app._singleton_popups = app._singleton_popups if isinstance(getattr(app, "_singleton_popups", None), dict) else {}
    slots[slot_key] = win
    app._register_child_chart_window(win)
    with suppress(Exception): win.bind("<Destroy>", lambda ev, k=slot_key, wr=win: (slots.pop(k, None) if (getattr(ev, "widget", None) is wr and slots.get(k) is wr) else None), add="+")
    return win
def _open_child_view(app, tag, err_lbl, fn, *, singleton_key = None):
    if singleton_key and (old_w := _lift_existing_popup(app, singleton_key)) is not None: return old_w
    try:
        win = fn()
        return _register_singleton_popup(app, singleton_key, win) if singleton_key else (app._register_child_chart_window(win) or win)
    except Exception as exc: return _fail(app, f"LỖI mở {err_lbl}: {exc}", tag, None)
def _open_views_fn(app, tag, err_lbl, fn_name, *args, singleton_key = None, **kw):
    return _open_child_view(app, tag, err_lbl, lambda: getattr(__import__("modules.views", fromlist=[fn_name]), fn_name)(app.root, *args, **kw), singleton_key=singleton_key)
def _pack_bitmask(var_map, bit_specs):
    return sum(bit for fk, bit in bit_specs if (v := var_map.get(fk)) is not None and bool(v.get()))
def _set_vib_params_ui(app, shaper_mode, flags, fn1, z1, fn2, z2, nq):
    choices, fl_i = _hmi.VIB_MODE_CHOICES, int(flags)
    app.vib_mode_label_var.set(choices[max(0, min(len(choices) - 1, int(shaper_mode)))])
    for fk, bit in _hmi._VIB_FLAG_BITS:
        if fk in app.vib_flag_vars: app.vib_flag_vars[fk].set(bool(fl_i & bit))
    for var, val, fmt in ((app.vib_fn1_var, fn1, ".3f"), (app.vib_zeta1_var, z1, ".3f"), (app.vib_fn2_var, fn2, ".3f"), (app.vib_zeta2_var, z2, ".3f"), (app.vib_notch_q_var, nq, ".1f")): var.set(format(float(val), fmt))
def _set_theta_entries(app, angles, fmt = "g", *, dirty = False):
    for idx, ent in enumerate(app.ent_theta):
        ent.delete(0, tk.END)
        ent.insert(0, format(float(angles[idx]), fmt))
    app._theta_dirty, app._theta_from_enc_unmodified = dirty, False
def _clamp_target_steps_in_limits(angles_deg, scales):
    from modules import thong_so_robot as _tsr
    return tuple(max(math.ceil(float(_tsr.Q_MIN_DO[i]) * float(scales[i]) - 1e-9), min(math.floor(float(_tsr.Q_MAX_DO[i]) * float(scales[i]) + 1e-9), int(round(float(angles_deg[i]) * float(scales[i]))))) for i in range(6))
def _plan_manual_safe(app, cur_q, target_q):
    from modules.manual import plan_manual, plan_manual_pvt
    from modules import thong_so_robot as _tsr
    _, _, rates, accels = app._read_motor_limits_steps()
    safe_r, safe_a = tuple(min(float(r), 50000.0) for r in rates), tuple(min(float(a), 20000.0) for a in accels)
    vmax_deg, amax_deg = [min(360.0, max(1.0, safe_r[i] / app.scales[i])) for i in range(6)], [min(1000.0, max(1.0, safe_a[i] / app.scales[i])) for i in range(6)]
    cur_plan, tgt_plan, tgt_steps, has_oob = [], [], _clamp_target_steps_in_limits(target_q, app.scales), False
    for i in range(6):
        lo, hi, sc = float(_tsr.Q_MIN_DO[i]), float(_tsr.Q_MAX_DO[i]), float(app.scales[i])
        tol, ci, ti = min(0.05, 0.55 / max(1.0, sc)), float(cur_q[i]), float(target_q[i])
        if lo - tol <= ci <= hi + tol: ci = max(lo, min(hi, ci))
        elif lo <= ti <= hi: has_oob = True
        else: raise ValueError(f"Vị trí chạy tay vượt giới hạn khớp K{i + 1} ({ci:.2f}° → {ti:.2f}°, biên [{lo:g}, {hi:g}]°)")
        cur_plan.append(ci)
        tgt_plan.append(max(lo, min(hi, float(tgt_steps[i]) / sc if int(round(ti * sc)) != tgt_steps[i] else ti)))
    kw_oob = {"allow_recovery_from_oob": True} if has_oob else {}
    if bool(getattr(app, "use_pvt_var", None) and app.use_pvt_var.get()):
        adapt = bool(getattr(app, "use_adaptive_pvt_var", None) and app.use_adaptive_pvt_var.get())
        return plan_manual_pvt(cur_plan, tgt_plan, app.scales, vmax_deg, amax_deg, motor_rate_steps=safe_r, motor_accel_steps=safe_a, allow_above_hardware=False, adaptive_coalesce=adapt, **kw_oob)
    return plan_manual(cur_plan, tgt_plan, app.scales, vmax_deg, amax_deg, motor_rate_steps=safe_r, motor_accel_steps=safe_a, allow_above_hardware=False, **kw_oob)
def _cfg_grid(parent, cols=(), rows=()):
    for spec in cols: parent.columnconfigure(spec[0], weight=spec[1], **({k: v for k, v in (("minsize", spec[2] if len(spec) > 2 else 0), ("uniform", spec[3] if len(spec) > 3 else "")) if v}))
    for ri, wt in rows: parent.rowconfigure(ri, weight=wt)
def app_show_disconnect_pose_dialog(app, stm32_pose = None, laptop_pose = None):
    stm_p = stm32_pose if stm32_pose is not None else app.stm32_disconnect_pose
    lap_p = laptop_pose if laptop_pose is not None else app._load_saved_laptop_snapshot()
    if stm_p is None and lap_p is None: return None
    app.stm32_disconnect_pose, app.laptop_disconnect_pose = stm_p, lap_p
    app._close_disconnect_pose_dialog()
    dlg = app.disconnect_pose_dialog = tk.Toplevel(app.root)
    dlg.title("Khôi phục & Đồng bộ góc sau khi mất kết nối STM32")
    dlg.configure(bg=_hmi.ISA_BG_APP)
    dlg.transient(app.root)
    tk.Label(dlg, text="Chọn bảng góc thực tế để đồng bộ lại tọa độ STM32 (hoặc chọn Không lưu để tự đặt góc mới):", font=_hmi.FONT_UI_BOLD, bg=_hmi.ISA_BG_APP, fg=_hmi.ISA_TEXT_PRIMARY, padx=10, pady=6).pack(fill="x")
    tables_row = ttk.Frame(dlg, style="App.TFrame", padding=(10, 4))
    tables_row.pack(fill="both", expand=True)
    for col_idx, title_txt, pose_dict in ((0, "Bảng 1: Lưu dưới STM32", stm_p), (1, "Bảng 2: Lưu trên Laptop", lap_p)):
        tables_row.columnconfigure(col_idx, weight=1, uniform="pose_tbl")
        card = _gw(ttk.LabelFrame(tables_row, text=title_txt, style="Card.TLabelframe", padding=(8, 6)), 0, col_idx, "nsew", 4)
        _cfg_grid(card, ((0, 0, 40), (1, 1), (2, 1)))
        for c_i, h_t, st_k, px in ((0, "Khớp", "w", 0), (1, "TÍNH TOÁN (°)", "e", 6), (2, "ENC (°)", "e", 6)): _gw(ttk.Label(card, text=h_t, style="Hdr.TLabel"), 0, c_i, st_k, px, (0, 3))
        s_deg, e_deg = (pose_dict.get("step_deg"), pose_dict.get("enc_deg")) if isinstance(pose_dict, dict) else (None, None)
        for ax in range(6):
            _gw(ttk.Label(card, text=f"K{ax + 1}", style="Card.TLabel"), ax + 1, 0, "w", 0, 1)
            for c_i, arr in ((1, s_deg), (2, e_deg)): _gw(ttk.Label(card, text=f"{float(arr[ax]):+.4f}°" if (arr is not None and len(arr) == 6) else "—", style="Card.TLabel"), ax + 1, c_i, "e", 6, 1)
    btn_bar = ttk.Frame(dlg, style="App.TFrame", padding=(10, 8))
    btn_bar.pack(fill="x")
    app.disconnect_pose_buttons = {}
    for c_idx, (c_key, c_lbl, c_ok) in enumerate((("stm32_step", "Dùng STM32 (TT)", stm_p is not None and stm_p.get("step_deg") is not None), ("stm32_enc", "Dùng STM32 (ENC)", stm_p is not None and stm_p.get("enc_deg") is not None), ("laptop_step", "Dùng Laptop (TT)", lap_p is not None and lap_p.get("step_deg") is not None), ("laptop_enc", "Dùng Laptop (ENC)", lap_p is not None and lap_p.get("enc_deg") is not None), ("discard", "Không lưu (Tự set góc mới)", True),)):
        btn_bar.columnconfigure(c_idx, weight=1)
        app.disconnect_pose_buttons[c_key] = _gw(_hmi.make_btn(btn_bar, c_lbl, lambda k=c_key: app.apply_disconnect_pose_choice(k), role="neutral", state="normal" if c_ok else "disabled"), 0, c_idx, "ew", 3)
    dlg.protocol("WM_DELETE_WINDOW", lambda: app.apply_disconnect_pose_choice("discard"))
    return dlg
def app_build_frame_ket_noi(app, parent):
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    def _build_kn_hdr(hdr):
        app.lbl_conn_status = _hmi._pw(
            tk.Label(hdr, textvariable=app.conn_status_var, text="CHƯA", font=_hmi.FONT_UI_SM_BOLD, bg=_hmi.ISA_BG_SURFACE, fg=_hmi.ISA_TEXT_MUTED, relief="flat", bd=0, highlightthickness=1, highlightbackground=_hmi.ISA_BG_BTN_HOVER, padx=6, pady=0),
            "right",
            (4, 6 if not cd else 4),
            1,
        )
    frm, body = app._create_collapsible_section(parent, "KẾT NỐI", "btn_toggle_ket_noi", body_padding=(6, 3), extra_header_builder=_build_kn_hdr)
    app.frm_ket_noi = _gw(frm, 0, 0, "ew", 0, (0, 3))
    body.columnconfigure(0, weight=1)
    body.rowconfigure(0, minsize=23 if hi_dpi else 24, weight=0)
    body.rowconfigure(1, minsize=25 if hi_dpi else 26, weight=0)

    # Hàng 0: Chọn cổng & tốc độ Baud trước
    r0 = _gw(ttk.Frame(body, style="Card.TFrame"), 0, 0, "nsew", 0, (0, 2))
    _cfg_grid(r0, ((0, 0), (1, 1), (2, 0), (3, 0)), ((0, 1),))
    port_tip = f"Cổng kết nối STM32: ưu tiên [USB-C STM32] (CDC-ACM tốc độ cao) hoặc [UART].\n{USB_C_5V_SAFETY_HINT}."
    lbl_port = _gw(tk.Label(r0, text="Cổng:", font=_hmi.FONT_UI_SM_BOLD, bg=_hmi.ISA_BG_CARD, fg=_hmi.ISA_TEXT_SECONDARY), 0, 0, "w", (0, 4))
    app.cmb_port = _gw(ttk.Combobox(r0, textvariable=app.port_var, width=11 if cd else 13, exportselection=0), 0, 1, "nsew", (0, 6))
    _hmi.attach_tooltip(lbl_port, port_tip)
    _hmi.attach_tooltip(app.cmb_port, port_tip)
    baud_tip = "Baud rate (bps): Tốc độ truyền dữ liệu UART giữa máy tính và STM32 (mặc định 460800 bps); khi chọn cổng [USB-C STM32] tự hiển thị '12 Mbps' (USB-FS CDC-ACM)."
    lbl_baud = _gw(tk.Label(r0, text="Baud:", font=_hmi.FONT_UI_SM_BOLD, bg=_hmi.ISA_BG_CARD, fg=_hmi.ISA_TEXT_SECONDARY), 0, 2, "w", (0, 3))
    app.ent_baud = _gw(ttk.Entry(r0, textvariable=app.baud_var, width=7, justify="center", exportselection=0), 0, 3, "nsew")
    _hmi.attach_tooltip(lbl_baud, baud_tip)
    _hmi.attach_tooltip(app.ent_baud, baud_tip)

    # Hàng 1: Quét cổng (phụ) & Kết nối (chính duy nhất)
    r1 = _gw(ttk.Frame(body, style="Card.TFrame"), 1, 0, "nsew", 0, 0)
    _cfg_grid(r1, ((0, 1), (1, 2)), ((0, 1),))
    app.btn_scan = _gw(_hmi.make_btn(r1, "QUÉT", app.scan_ports, role="neutral", compact=True), 0, 0, "nsew", (0, 4), 0)
    app.btn_connect = _gw(_hmi.make_btn(r1, "KẾT NỐI", app.toggle_connection, role="primary", compact=True), 0, 1, "nsew", 0, 0)

    def _on_port_selection_changed(_ev=None):
        if getattr(app, "_closed", False): return
        sync_baud_entry_for_port(app)
        if not getattr(app, "connected", False) and callable(getattr(app, "_update_hw_status_line", None)):
            with suppress(Exception): app._update_hw_status_line(None)
    for ev_nm in ("<<ComboboxSelected>>", "<FocusOut>", "<Return>"):
        app.cmb_port.bind(ev_nm, _on_port_selection_changed, add="+")
    with suppress(Exception): app._port_var_trace_id = app.port_var.trace_add("write", lambda *_a: _on_port_selection_changed())
    sync_baud_entry_for_port(app)


def app_build_frame_quy_dao(app, parent):
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    frm, body = app._create_collapsible_section(parent, "QUỸ ĐẠO", "btn_toggle_quy_dao", body_padding=(6, 3))
    app.frm_quy_dao = _gw(frm, 1, 0, "ew", 0, (0, 3))
    body.columnconfigure(0, weight=1)
    for ri in (0, 1, 2):
        body.rowconfigure(ri, minsize=22 if hi_dpi else 23, weight=0)
    body.rowconfigure(3, minsize=25 if hi_dpi else 26, weight=0)

    # Tầng 1 (Hàng 0-1): Nguồn dữ liệu (Ghép chữ nhanh + Mẫu / Nhập Excel) thẳng cột nhãn & thẳng mép phải nút
    _hmi.build_quick_compose_row(app, body, row=0, include_import=True)

    # Tầng 2 (Hàng 2): Tham số nội suy d (mm) & T(s) — nhãn width=8 thẳng dọc với Ghép chữ: & Mẫu (N):
    r2_l = _gw(ttk.Frame(body, style="Card.TFrame"), 2, 0, "nsew", 0, (0, 2))
    _cfg_grid(r2_l, ((0, 0), (1, 0), (2, 0), (3, 1)), ((0, 1),))
    d_tip = "Bước chia nội suy không gian d (mm): Khoảng cách giữa 2 điểm liên tiếp khi tạo quỹ đạo vẽ (nhỏ hơn → mượt hơn)."
    t_tip = "T(s): Thời gian chạy thủ công cho 3 đoạn d1, d2, d3 (giây); bỏ bật để tự tính tối ưu theo giới hạn động cơ."
    lbl_d = _gw(tk.Label(r2_l, text="d (mm):", font=_hmi.FONT_UI_SM_BOLD, bg=_hmi.ISA_BG_CARD, fg=_hmi.ISA_TEXT_SECONDARY, width=8, anchor="w"), 0, 0, "w", (0, 4))
    app.ent_step_mm = _gw(ttk.Entry(r2_l, textvariable=app.step_mm_var, width=4, justify="center", exportselection=0), 0, 1, "nsew", (0, 5))
    _hmi.attach_tooltip(lbl_d, d_tip)
    _hmi.attach_tooltip(app.ent_step_mm, d_tip)
    app.chk_manual_time = _gw(_hmi.make_toggle_btn(r2_l, "T(s)", app.manual_time_var, command=app._on_manual_time_toggled, compact=True, tooltip=t_tip), 0, 2, "nsew", (0, 4))
    app.ent_seg_times = _gw(ttk.Entry(r2_l, textvariable=app.seg_times_var, width=7 if hi_dpi else 9, exportselection=0), 0, 3, "nsew")
    _hmi.attach_tooltip(app.ent_seg_times, t_tip)

    # Tầng 3 (Hàng 3, đáy): Hành động chính duy nhất [TÍNH QUỸ ĐẠO] (primary) & [XÓA] (neutral)
    r3_l = _gw(ttk.Frame(body, style="Card.TFrame"), 3, 0, "nsew", 0, 0)
    _cfg_grid(r3_l, ((0, 3), (1, 1)), ((0, 1),))
    app.btn_compute = _gw(_hmi.make_btn(r3_l, "TÍNH QUỸ ĐẠO", app.compute_trajectory, role="primary", compact=True), 0, 0, "nsew", (0, 4), 0)
    app.btn_clear = _gw(_hmi.make_btn(r3_l, "XÓA", app.clear_trajectory, role="neutral", compact=True), 0, 1, "nsew", 0, 0)


def app_build_frame_canh_bao(app, parent):
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    def _build_cb_hdr(hdr):
        app.btn_reset_estop = _hmi.make_btn(hdr, "Xóa chốt E-STOP", app.clear_estop_latch, role="warning", compact=True, tooltip="Xóa chốt E-STOP / lỗi Encoder (0xC0): gửi CLEAR_HELD → bật EN1..6 → PHANH → ON.")
        app.lbl_fault_latch_badge = tk.Label(hdr, text="", font=_hmi.FONT_UI_SM_BOLD, bg=_hmi.ISA_ALARM_SOFT, fg=_hmi.ISA_ALARM_DARK, padx=4, pady=0, relief="flat", bd=0, highlightthickness=1, highlightbackground=_hmi.ISA_BORDER_CARD)
    frm, body = app._create_collapsible_section(parent, "CẢNH BÁO", "btn_toggle_canh_bao", body_padding=(6, 3), extra_header_builder=_build_cb_hdr)
    app.frm_canh_bao = _gw(frm, 2, 0, "ew", 0, (0, 3))
    _cfg_grid(body, ((0, 0), (1, 0), (2, 1)), ((0, 0),))
    body.rowconfigure(0, minsize=24 if hi_dpi else 25, weight=0)
    led_box = _gw(ttk.Frame(body, style="Card.TFrame"), 0, 0, "nsew", 0, 0)
    _cfg_grid(led_box, tuple((ci, 1, 22 if cd else 23, "alm_led") for ci in range(6)), ((0, 1),))
    app.alarm_leds = [
        _gw(
            tk.Label(led_box, text=f"K{idx + 1}", font=_hmi.FONT_UI_SM_BOLD, bg=_hmi.ISA_BG_SURFACE, fg=_hmi.ISA_TEXT_PRIMARY, relief="flat", bd=0, highlightthickness=1, highlightbackground=_hmi.ISA_BORDER_CARD, width=2, padx=1, pady=1),
            0,
            idx,
            "nsew",
            (0 if idx == 0 else 2, 0),
        )
        for idx in range(6)
    ]
    _gw(tk.Frame(body, bg=_hmi.ISA_BORDER_CARD, width=1), 0, 1, "ns", 5, 1)
    btn_box = _gw(ttk.Frame(body, style="Card.TFrame"), 0, 2, "nsew")
    _cfg_grid(btn_box, ((0, 46), (1, 54)), ((0, 1),))
    cb_kw = {"font": _hmi.FONT_UI_SM_BOLD, "pady": 0} if cd else {"pady": 1}
    app.btn_bypass = _gw(_hmi.make_hw_btn(btn_box, "BỎ QUA", app.toggle_bypass, bg=_hmi.ISA_OFF_GRAY, padx=3, tooltip="Bỏ qua tạm thời cảnh báo lỗi Driver ALM (K1..K6) khi cần kiểm tra kỹ thuật.", **cb_kw), 0, 0, "nsew", (0, 3))
    app.btn_estop_bypass = _gw(_hmi.make_hw_btn(btn_box, "BỎ E-STOP", app.toggle_estop_bypass, bg=_hmi.ISA_OFF_GRAY, padx=3, tooltip="Bỏ qua tạm thời tín hiệu công tắc dừng khẩn E-STOP phần cứng khi thử nghiệm (CMD 0x14).", **cb_kw), 0, 1, "nsew", (2, 0))


def app_build_frame_thong_so(app, parent, default_v, default_a):
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    frm, body = app._create_collapsible_section(parent, "THÔNG SỐ", "btn_toggle_thong_so", body_padding=(6, 3), hdr_height=27 if cd else 28)
    app.frm_thong_so = _gw(frm, 0, 0, "new")
    hdr_r_h = 25 if cd else 24
    rh_row = 33 if cd else 32
    body.columnconfigure(0, weight=1)
    body.rowconfigure(0, weight=0)
    body.rowconfigure(1, minsize=36 if cd else 35, weight=0)

    tbl = _gw(tk.Frame(body, bg=_hmi.ISA_BORDER_CARD, bd=0), 0, 0, "ew")
    tbl.columnconfigure(0, weight=0, minsize=30 if cd else 32)
    tbl.columnconfigure(1, weight=1, uniform="va_col")
    tbl.columnconfigure(2, weight=1, uniform="va_col")
    tbl.rowconfigure(0, minsize=hdr_r_h, weight=0)
    for ci, htxt in enumerate(("Khớp", "v/s", "v/s²")):
        _gw(tk.Label(tbl, text=htxt, font=_hmi.FONT_UI_SM_BOLD, bg=_hmi.ISA_BG_BTN_HOVER, fg=_hmi.ISA_TEXT_PRIMARY, anchor="center", padx=3, pady=1), 0, ci, "nsew", (1 if ci == 0 else 0, 1), (1, 1))

    app.ent_v, app.ent_a = [], []
    for idx in range(6):
        r_idx = idx + 1
        tbl.rowconfigure(r_idx, minsize=rh_row, weight=0)
        r_bg = _hmi.ISA_BG_CARD if (r_idx % 2 == 1) else _hmi.ISA_BG_SURFACE
        _gw(tk.Label(tbl, text=f"K{r_idx}", font=_hmi.FONT_UI_SM_BOLD, bg=r_bg, fg=_hmi.ISA_TEXT_SECONDARY, anchor="center", padx=3, pady=1), r_idx, 0, "nsew", (1, 1), (0, 1))

        c_v = _gw(tk.Frame(tbl, bg=r_bg, bd=0, highlightthickness=0), r_idx, 1, "nsew", (0, 1), (0, 1))
        c_v.columnconfigure(0, weight=1)
        c_v.rowconfigure(0, weight=1)
        ev = _gw(ttk.Entry(c_v, width=6, justify="center", exportselection=0), 0, 0, "ew", 4, 0)
        ev.insert(0, f"{default_v[idx]:g}")
        app.ent_v.append(ev)

        c_a = _gw(tk.Frame(tbl, bg=r_bg, bd=0, highlightthickness=0), r_idx, 2, "nsew", (0, 1), (0, 1))
        c_a.columnconfigure(0, weight=1)
        c_a.rowconfigure(0, weight=1)
        ea = _gw(ttk.Entry(c_a, width=6, justify="center", exportselection=0), 0, 0, "ew", 4, 0)
        ea.insert(0, f"{default_a[idx]:g}")
        app.ent_a.append(ea)

    preset_box = _gw(ttk.Frame(body, style="Card.TFrame"), 1, 0, "nsew", 0, (5, 0))
    _cfg_grid(preset_box, ((0, 53), (1, 47)), ((0, 1),))
    app.preset_buttons = {}
    for p_idx, (lbl_txt, attr_name, vals, reset_d) in enumerate(app.PRESET_DEFINITIONS):
        r_p, c_p = divmod(p_idx, 2)
        p_tip = "NEMA 23: Cấu hình vận tốc/gia tốc tối ưu theo giới hạn an toàn động cơ bước NEMA 23 nguồn 45V." if "NEMA 23" in lbl_txt else None
        btn_p = _gw(_hmi.make_btn(preset_box, lbl_txt, lambda n=lbl_txt, v=vals, rd=reset_d: app.apply_preset(n, v, reset_step_d=rd), role="neutral", compact=True, style="UI.NeutralTight.TButton", tooltip=p_tip), r_p, c_p, "nsew", (0, 2) if c_p == 0 else (2, 0), 0)
        setattr(app, attr_name, btn_p)
        app.preset_buttons[lbl_txt] = btn_p


def app_build_feed_and_hw_strip(app, parent):
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    strip = app.frm_feed_hw_strip = _gw(tk.Frame(parent, bg=_hmi.ISA_BG_CARD, highlightbackground=_hmi.ISA_BORDER_CARD, highlightthickness=1, padx=5 if cd else 7, pady=1 if hi_dpi else 2), 1, 0, "ew", 0, (0, 2), columnspan=2)
    strip.columnconfigure(0, weight=1)
    feed_row = _gw(ttk.Frame(strip, style="Card.TFrame"), 0, 0, "ew")
    feed_tip = "Feed Override (%): Tỉ lệ điều chỉnh nhanh tốc độ chạy quỹ đạo theo thời gian thực (10% – 150%)."
    lbl_feed_h = _hmi._pw(ttk.Label(feed_row, text="Feed %:", style="Hdr.TLabel"), "left", (0, 4))
    app.lbl_feed_pct = _hmi._pw(tk.Label(feed_row, textvariable=app.feed_pct_label_var, font=_hmi.FONT_UI_BOLD, bg=_hmi.ISA_BG_SURFACE, fg=_hmi.ISA_TEXT_PRIMARY, highlightthickness=1, highlightbackground=_hmi.ISA_BG_BTN_HOVER, padx=6, pady=0, width=5), "left", (0, 6))
    _hmi.attach_tooltip(lbl_feed_h, feed_tip)
    _hmi.attach_tooltip(app.lbl_feed_pct, feed_tip)
    app.scl_feed = _hmi._pw(_hmi.make_flat_slider(feed_row, from_=10, to=150, command=app._on_feed_scale_drag, bg=_hmi.ISA_BG_CARD, height=22), "left", (0, 8), fill="x", expand=True)
    app.scl_feed.set(100)
    seg_feed = app._seg_feed = _hmi._pw(_hmi.make_seg_group(feed_row, ((25, "25%"), (50, "50%"), (100, "100%"), (120, "120%")), app.feed_override_var, command=lambda p: app.set_feed_override(int(p)), compact=True, uniform=None, padx=2, bg=_hmi.ISA_BG_CARD), "left")
    app.feed_preset_buttons, app.feed_preset_button_map = list(seg_feed.button_list), dict(seg_feed.buttons)
    for pct, b_fp in seg_feed.buttons.items(): setattr(app, f"btn_feed_{pct}", b_fp)
    app.lbl_tracking_rms = _hmi._pw(tk.Label(feed_row, textvariable=app.tracking_rms_var, font=_hmi.FONT_UI_SM_BOLD, bg=_hmi.ISA_BG_SURFACE, fg=_hmi.ISA_TEXT_SECONDARY, highlightthickness=1, highlightbackground=_hmi.ISA_BG_BTN_HOVER, padx=6, pady=1), "right", (8, 0))
    _hmi.attach_tooltip(app.lbl_tracking_rms, "Sai số bám khớp (Tính toán − Encoder): giá trị hiệu dụng trung bình (RMS) và sai lệch cực đại (Max).")
    hw_row = _gw(tk.Frame(strip, bg=_hmi.ISA_BG_SURFACE, highlightbackground=_hmi.ISA_BG_BTN_HOVER, highlightthickness=1, padx=6, pady=1 if hi_dpi else 2), 1, 0, "ew", 0, (2 if hi_dpi else 3, 0))
    app.lbl_hw_status = _hmi._pw(tk.Label(hw_row, textvariable=app.hw_status_var, font=_hmi.FONT_UI_SM, bg=_hmi.ISA_BG_SURFACE, fg=_hmi.ISA_TEXT_MUTED, anchor="w"), "left")
    _hmi.attach_tooltip(app.lbl_hw_status, "Trạng thái phần cứng STM32H723: xung nhịp 550 MHz, thời gian nạp DMA, tải ngắt ISR CPU, tốc độ UART, trạng thái HW và chế độ Q46.")
    app.lbl_mcu_cushion = _hmi._pw(tk.Label(hw_row, textvariable=app.mcu_cushion_var, font=_hmi.FONT_UI_SM_BOLD, bg=_hmi.ISA_BG_SURFACE, fg=_hmi.ISA_TEXT_SECONDARY, padx=4), "right")
    _hmi.attach_tooltip(app.lbl_mcu_cushion, "Thời lượng quỹ đạo còn lưu trong hàng đợi đệm (buffer) trên STM32 chờ phát xung.")
def app_close_charts_window(app):
    if getattr(app, "_closing_charts_win", False): return
    app._closing_charts_win = True
    try:
        st, win = app._charts_state, app._charts_win
        if isinstance(st, dict):
            for fn in ((lambda: st.pop("fc_3d", None).close()), (lambda: app.root.after_cancel(st.pop("after_id", None)))):
                with suppress(Exception): fn()
            if (c_old := st.get("canvas")) is not None:
                for cid in (st.get("mpl_cids") or ()):
                    with suppress(Exception): c_old.mpl_disconnect(cid)
            with suppress(Exception):
                from modules import plot_data as _pd
                _pd._teardown_mpl_tk_widgets(c_old, st.get("toolbar"))
                _pd._close_mpl_figure(st.get("fig"))
        app._charts_state = app._charts_win = None
        if win is not None:
            with suppress(Exception):
                if win.winfo_exists(): (getattr(win, "_orig_destroy", None) or win.destroy)()
    finally: app._closing_charts_win = False
def app_compute_planned_xyz_rpy_cached(app, rg, pts):
    if not pts: return None, None, None, None
    fk_fn, d1_now, d6_now = rg._compute_fk_xyz_rpy_deg, float(rg._tsr.D_MM[0]), float(app._active_d6_mm())
    p0, p_last = pts[0], pts[-1]
    ckey = (id(pts), len(pts), float(p0[0]), float(p0[1]), float(p_last[0]), float(p_last[1]), d1_now, d6_now)
    if isinstance(app_pc := getattr(app, "_planned_fk_cache", None), dict) and app_pc.get("key") == ckey: return app_pc["t"], app_pc["q"], app_pc["xyz"], app_pc["rpy"]
    pc = app._charts_state.get("plan_cache") if isinstance(app._charts_state, dict) else None
    if isinstance(pc, dict) and pc.get("base_key") == (id(pts), len(pts)) and pc.get("tcp_d1_d6") == (d1_now, d6_now) and all(pc.get(k) is not None for k in ("t", "q", "xyz", "rpy")):
        app._planned_fk_cache = {"key": ckey, **{k: pc[k] for k in ("t", "q", "xyz", "rpy")}}
        return pc["t"], pc["q"], pc["xyz"], pc["rpy"]
    import numpy as np
    from modules import plot_data as _pd, views_charts as _vc
    arr_p = np.asarray(pts, dtype=np.float64)
    t_c, q_c = arr_p[:, 0], arr_p[:, 1:7]
    xyz_arr, rpy_arr = _vc._compute_planned_tcp_fast(pts, q_c, d6_now, rg._tsr, _pd, np, fk_fn=fk_fn)
    app._planned_fk_cache = {"key": ckey, "t": t_c, "q": q_c, "xyz": xyz_arr, "rpy": rpy_arr}
    return t_c, q_c, xyz_arr, rpy_arr
def _build_views_data_cb(app, *, cartesian = False):
    def _get_cb():
        pts, snap, out, t_calc, t_stm = _active_display_points(app), _live_hist_snapshot(app._live_chart_history), {}, None, None
        if pts:
            if cartesian:
                tc_arr, qc_arr, xc_arr, rc_arr = app._compute_planned_xyz_rpy_cached(pts)
                if tc_arr is not None:
                    t_calc = tc_arr
                    out.update(t_calc=tc_arr, q_calc=qc_arr, xyz_calc=xc_arr, rpy_calc=rc_arr)
            else:
                t_calc = pts._t_view if hasattr(pts, "_t_view") else [float(p[0]) for p in pts]
                out.update(t_calc=t_calc, q_calc=pts._q_view if hasattr(pts, "_q_view") else [tuple(float(v) for v in p[1:7]) for p in pts])
        if snap is not None:
            t_enc = snap["t"]
            if cartesian:
                xe, re_ = snap["xyz_enc"], snap["rpy_enc"]
                out.update(t_enc=t_enc, enc_times=t_enc, xyz_enc=xe, enc_xyz=xe, rpy_enc=re_)
            else: out.update(t_enc=t_enc, q_enc=snap["q_enc"])
        out["times"] = t_calc if t_calc is not None else (snap["t"] if snap is not None else [])
        return out
    return _get_cb
def app_open_views_joint_window(app, *, che_do = "vi_tri", initial_joint=None):
    return _open_views_fn(app, "BIỂU ĐỒ", "đồ thị khớp", "show_joint_graph", che_do=che_do, get_data_cb=_build_views_data_cb(app), initial_joint=initial_joint, on_child_created=app._register_child_chart_window, singleton_key="views_joint")
def app_open_views_cartesian_window(app, *, mode = "vi_tri", single_table = False, initial_comp = None):
    return _open_views_fn(app, "BIỂU ĐỒ", "đồ thị TCP", "show_cartesian_graph", mode=mode, get_data_cb=_build_views_data_cb(app, cartesian=True), single_table=bool(single_table), initial_comp=initial_comp, singleton_key="views_cartesian")
def app_reset_all_charts_zoom(app):
    if isinstance(st := app._charts_state, dict): return fn() if callable(fn := (st.get("reset_all_zoom") or st.get("reset_zoom_fn"))) else __import__("modules.views_charts", fromlist=["_reset_all_charts_zoom_safe"])._reset_all_charts_zoom_safe(app)
def app_sync_chart_channel_bar(app):
    if not isinstance(st := app._charts_state, dict): return
    grp, lbl_txt, labels = app._chart_channel_spec(st["mode_var"].get())
    if grp == "none" or not labels: return [(_pack_vis(st[k_w], False)) for k_w in ("sep_mid", "chan_lbl", "chan_row")] and None
    st["chan_lbl_var"].set(lbl_txt)
    for k_w, pkw in (("sep_mid", {"side": "left", "fill": "y", "padx": (6, 6), "pady": 1}), ("chan_lbl", {"side": "left", "padx": (0, 4)}), ("chan_row", {"side": "left"})): _pack_vis(st[k_w], True, **pkw)
    flags, style_fn, chan_colors = st["chan_state"][grp], st["style_toggle"], st.get("chan_colors")
    for i, btn in enumerate(st["chan_btns"]):
        if i >= len(labels):
            btn.pack_forget()
            continue
        btn.configure(text=labels[i], command=lambda gg=grp, ii=i: app._toggle_chart_channel(gg, ii))
        try:
            style_fn(btn, bool(flags[i]))
        except TypeError: style_fn(btn, bool(flags[i]), chan_colors[i % len(chan_colors)] if chan_colors else None)
        _pack_vis(btn, True, side="left", padx=(0, 3), before=st["sep_chan"])
def app_schedule_charts_refresh(app):
    st, win = app._charts_state, app._charts_win
    if not isinstance(st, dict) or win is None: return
    with suppress(Exception):
        if (old_aid := st.pop("after_id", None)) is not None: app.root.after_cancel(old_aid)
    alive = False
    with suppress(Exception): alive = bool(win.winfo_exists())
    if not alive: return app._close_charts_window()
    app._render_charts_window(force=False)
    with suppress(Exception): st["after_id"] = app.root.after(max(250, min(600, int(float(st.get("last_draw_ms", 25.0)) * 2.5))), app._schedule_charts_refresh)
def _validate_raw_d2_worker(raw_d2, spacing, q_home_do):
    import numpy as np
    from modules import trajectory as _tr
    res = _tr.validate_excel_trajectory(raw_d2, spacing_mm=spacing, q_home_deg=q_home_do, check_workspace=True, check_clearance=True)
    raw_pts, ws = res["points"], res.get("workspace")
    pts_chk = raw_pts if hasattr(raw_pts, "_data") else list(raw_pts)
    q_deg_arr = raw_pts._q_view if hasattr(raw_pts, "_q_view") else np.asarray(pts_chk, dtype=np.float64)[:, 1:7]
    if not isinstance(ws, dict) or "no_self_collision" not in ws: _check_self_collision_qrad(np.radians(q_deg_arr), "Phát hiện nguy cơ tự va chạm liên đốt trên quỹ đạo")
    else: _assert_no_self_collision(ws, "Phát hiện nguy cơ tự va chạm liên đốt trên quỹ đạo")
    return pts_chk, tuple(res.get("warnings") or ())
def _commit_checked_points(app, pts_chk, spacing, warns):
    app.checked_points, app._planned_fk_cache = pts_chk, None
    if app.points is None: app.points = pts_chk
    return _log_ok(app, f"KIỂM TRA ĐẠT: {len(app.checked_points)} điểm chia theo d = {spacing:g} mm · nghiệm IK 6-DOF hợp lệ{f' ({'; '.join(warns)})' if warns else ''}", "QUỸ ĐẠO")
def _run_load_and_validate_d2(app, *, label, tag, load_fn, path_val=None, log_loaded_fn=None, err_prefix, err_ctx, sync = None, on_done=None, clear_info = False, return_chk_ok = False, q_home_do = None, check_only = False):
    if app._is_motion_busy(): return _fail(app, "Không thể KIỂM TRA quỹ đạo khi robot đang chạy hoặc đang tạm dừng" if check_only else "Không thể nạp/thay đổi quỹ đạo khi robot đang chạy hoặc đang tạm dừng", tag)
    try:
        from modules import thong_so_robot as _tsr
        spacing, q_hd = app._read_step_mm(), (q_home_do if q_home_do is not None else tuple(float(x) for x in _tsr.Q_HOME_DO))
        _sync_dh_on_main_thread(float(getattr(app, "_last_valid_base_pad_mm", 0.0)), float(app._active_d6_mm()))
    except Exception as exc:
        if check_only: app.checked_points = None
        return _fail(app, f"{err_prefix}: {_fmt_err_vi(app, exc, err_ctx)}", tag)
    def _work():
        rd2 = load_fn()
        if check_only: return rd2, True, None, *_validate_raw_d2_worker(rd2, spacing, q_hd)
        try:
            return rd2, True, None, *_validate_raw_d2_worker(rd2, spacing, q_hd)
        except Exception as exc_chk: return rd2, False, exc_chk, None, ()
    def _on_ok(pay):
        rd2, chk_ok, chk_err, pts_chk, warns = pay
        if check_only:
            app.raw_d2 = app.raw_d2 if app.raw_d2 is not None else rd2
            _commit_checked_points(app, pts_chk, spacing, warns)
            return _call_done(on_done, True)
        app.raw_d2, app.excel_path = rd2, path_val
        _clear_traj_results(app, clear_info=clear_info)
        app._log(log_loaded_fn(rd2), tag)
        if chk_ok: _commit_checked_points(app, pts_chk, spacing, warns)
        else:
            app.checked_points = None
            app._log(f"KIỂM TRA KHÔNG ĐẠT: {_fmt_err_vi(app, chk_err, 'kiểm tra quỹ đạo')}", "QUỸ ĐẠO")
        return _call_done(on_done, bool(chk_ok) if return_chk_ok else True)
    def _on_err(exc):
        if check_only: app.checked_points = None
        app._log(f"{err_prefix}: {_fmt_err_vi(app, exc, err_ctx)}", tag)
        return _call_done(on_done, False)
    return app_run_bg_job(app, label=label, work_fn=_work, on_success=_on_ok, on_error=_on_err, sync=sync)
def app_load_selected_test_sample(app, sample_key = None, *, sync = None, on_done=None):
    if not (raw_sel := str(app.test_sample_file_var.get() if sample_key is None else sample_key).strip()): return False
    fname, full_path = _hmi._resolve_test_sample_path(app, raw_sel)
    if not os.path.isfile(full_path): return _fail(app, f"Không tìm thấy tệp mẫu: {full_path}", "QUỸ ĐẠO")
    load_fn = app._load_raw_d2_file
    return _run_load_and_validate_d2(app, label=f"Đang nạp {fname}", tag="QUỸ ĐẠO", load_fn=lambda: load_fn(full_path), path_val=full_path, log_loaded_fn=lambda r: f"Đã nạp câu mẫu du_lieu_test\\{fname} ({len(r.get('P', ())) if isinstance(r, dict) else 0} điểm D2)", err_prefix=f"LỖI nạp {fname}", err_ctx=f"nạp tệp {fname}", sync=sync, on_done=on_done,)
def app_compose_quick_vietnamese_text(app, text = None, *, sync = None, on_done=None):
    raw_txt = str(app.quick_compose_text_var.get() if text is None else text).replace("\\n", "\n").strip()
    if not raw_txt:
        return _fail(app, "Hãy nhập chuỗi ký tự tiếng Việt cần ghép (vd: VIỆT NAM)", "GHÉP CHỮ")
    from modules import hmi_ghep_chu_tab as _hgc
    try:
        params = _hgc.read_compose_params_from_app(app, override_text=raw_txt)
    except Exception as exc:
        return _fail(app, f"LỖI tham số ghép chữ: {_fmt_err_vi(app, exc, 'ghép chữ')}", "GHÉP CHỮ")
    def _compose_in_ram():
        import math as _m
        from modules.ghep_chu.ti_le_chu_viet import tao_quy_dao_ti_le_chu_viet
        qd = tao_quy_dao_ti_le_chu_viet(**params)
        auto_note = ""
        if not qd.meta.get("vua_tam_voi_va_ik", False):
            cb = ((qd.meta.get("ti_le_chu_viet") or {}).get("canh_bao_tam_voi") or {})
            u_max = cb.get("u_max_vua_tam_voi_mm")
            if u_max is not None and _m.isfinite(float(u_max)) and float(u_max) >= 10.0 and float(u_max) < float(params["co_chu_mm"]):
                u_fit = max(10.0, _m.floor(float(u_max) * 2.0) / 2.0 - 0.5)
                qd2 = tao_quy_dao_ti_le_chu_viet(**{**params, "co_chu_mm": u_fit})
                if qd2.meta.get("vua_tam_voi_va_ik", False):
                    auto_note = f" · tự co 1u từ {float(params['co_chu_mm']):g}→{u_fit:g} mm cho vừa tầm với"
                    qd = qd2
        rd2 = qd.to_raw_d2()
        rd2["_gc_quydao"] = qd
        rd2["_gc_auto_note"] = auto_note
        return rd2
    def _log_composed(rd2):
        qd = rd2.pop("_gc_quydao", None)
        auto_note = str(rd2.pop("_gc_auto_note", "") or "")
        u_used = float(params["co_chu_mm"])
        if qd is not None:
            app._gc_last_quydao = qd
            u_used = float((qd.meta or {}).get("co_chu_mm", u_used))
            if hasattr(app, "gc_text_var"):
                with suppress(Exception): app.gc_text_var.set(raw_txt.replace("\n", "\\n"))
            if hasattr(app, "gc_verdict_var") and hasattr(app, "txt_gc_info"):
                with suppress(Exception): _hgc._update_info_and_verdict(app, qd)
        disp_txt = raw_txt.replace("\n", " / ")
        return f"ĐÃ GHÉP CHỮ QĐ 31/2002 '{disp_txt}': {len(rd2['P'])} điểm (1u={u_used:g} mm, 6-DOF + độ đậm nét){auto_note}"
    disp_lbl = raw_txt.replace("\n", " / ")
    return _run_load_and_validate_d2(app, label=f"Đang ghép '{disp_lbl[:16]}'", tag="GHÉP CHỮ", load_fn=_compose_in_ram, path_val=f"<Ghép chữ QĐ31: {disp_lbl}>", log_loaded_fn=_log_composed, err_prefix=f"LỖI GHÉP CHỮ '{disp_lbl}'", err_ctx="ghép chữ", sync=sync, on_done=on_done, return_chk_ok=True)
def app_sync_lqr_vib_independent_state(app, *, send_if_open = False, mark_dirty = False, source = ""):
    """Đồng bộ 4 tổ hợp độc lập 100% (LQR 0/1 × Chống rung 0/1) khớp firmware v522 (0x30 + 0x32)."""
    lqr_on = bool(app.lqr_enabled_var.get()) if hasattr(app, "lqr_enabled_var") else True
    vib_on = bool(app.vib_enabled_var.get()) if hasattr(app, "vib_enabled_var") else True
    cur_es = _hmi.VIB_FLAG_ENC_STRICT if ((ev := getattr(app, "vib_flag_vars", {}).get("enc_strict")) is not None and bool(ev.get())) else 0
    lqr_mode = 4 if (lqr_on and vib_on) else (3 if lqr_on else 0)
    lqr_flags = 0xFF if (lqr_on and vib_on) else (0x1F if lqr_on else 0x00)
    shaper_mode = 4 if vib_on else 0
    vib_flags = (_hmi.VIB_FLAGS_V505_FULL if vib_on else 0x00) | cur_es
    app.lqr_mode_label_var.set(_hmi.LQR_MODE_CHOICES[lqr_mode])
    for fk, bit in _hmi._LQR_FLAG_BITS:
        if fk in app.lqr_flag_vars: app.lqr_flag_vars[fk].set(bool(lqr_flags & bit))
    app.vib_mode_label_var.set(_hmi.VIB_MODE_CHOICES[shaper_mode])
    for fk, bit in _hmi._VIB_FLAG_BITS:
        if fk in app.vib_flag_vars: app.vib_flag_vars[fk].set(bool(vib_flags & bit))
    if hasattr(app, "use_zvd_var"): app.use_zvd_var.set(bool(vib_on))
    if hasattr(app, "shaper_mode_var"): app.shaper_mode_var.set("2-Mode ZVD" if vib_on else "Tắt")
    app.hdr_lqr_pill_var.set("LQR: BẬT" if lqr_on else "LQR: TẮT")
    app.hdr_vib_pill_var.set("Chống rung: BẬT" if vib_on else "Chống rung: TẮT")
    if send_if_open and app._is_link_open():
        ok30, ok32 = bool(app.send_lqr_config()), bool(app.send_vib_config())
        if ok30: app._lqr_cfg_dirty = False
        if ok32: app._vib_cfg_dirty = False
    elif mark_dirty and app._is_link_open():
        app._lqr_cfg_dirty = app._vib_cfg_dirty = True
    elif not app._is_link_open():
        app._lqr_cfg_dirty = app._vib_cfg_dirty = False
        if source: app._log(f"Cập nhật cục bộ ({source}): LQR={'BẬT' if lqr_on else 'TẮT'} (M{lqr_mode}, 0x{lqr_flags:02X}) · Chống rung={'BẬT' if vib_on else 'TẮT'} (S{shaper_mode}, 0x{vib_flags:02X})", "LQR")
    if callable(getattr(app, "_refresh_vib_vf_ui", None)): app._refresh_vib_vf_ui()
    if callable(fn_r4 := getattr(app, "_tab4a_refresh_chart", None)):
        with suppress(Exception): fn_r4(force=False, if_visible=False)
    if callable(getattr(app, "_sync_control_buttons_ui", None)): app._sync_control_buttons_ui()
    lqr_cfg, vib_cfg = app.get_lqr_config_params(), app.get_vib_config_params()
    app._last_offline_lqr_sig = (int(lqr_cfg["mode"]), int(lqr_cfg["flags"]), round(float(lqr_cfg["gain_scale"]), 2), tuple(int(x) for x in lqr_cfg["axis_kp_milli"]))
    app._last_vib_shaper_sig = (int(vib_cfg["shaper_mode"]), bool(int(vib_cfg["flags"]) & _hmi.VIB_FLAG_SHAPER), round(float(vib_cfg["fn1_hz"]), 3), round(float(vib_cfg["zeta1"]), 3), round(float(vib_cfg["fn2_hz"]), 3), round(float(vib_cfg["zeta2"]), 3), round(float(vib_cfg["notch_q"]), 1), bool(int(vib_cfg["flags"]) & _hmi.VIB_FLAG_ENC_STRICT))
    return {"lqr_on": lqr_on, "vib_on": vib_on, "lqr_cfg": lqr_cfg, "vib_cfg": vib_cfg}
def app_get_lqr_config_params(app):
    mode = 4
    with suppress(Exception): mode = int(str(app.lqr_mode_label_var.get() or "4:").split(":", 1)[0].strip())
    return {"mode": max(0, min(4, mode)), "flags": _pack_bitmask(app.lqr_flag_vars, _hmi._LQR_FLAG_BITS), "gain_scale": app._parse_float_safe(app.lqr_gain_scale_var.get(), 1.00, 0.05, 4.0), "axis_kp_milli": tuple(int(round(app._parse_float_safe(app.lqr_kp_vars[i].get(), 1.0, 0.0, 4.0) * 1000.0)) for i in range(6))}
def app_reset_lqr_defaults(app):
    _hmi._apply_lqr_vib_ui_values(app, 4, 1.00, 0xFF, (1.00,) * 6, 4, _hmi.VIB_FLAGS_V505_FULL, _hmi.PA7_FN1_HZ, _hmi.PA7_ZETA1, _hmi.PA7_FN2_HZ, _hmi.PA7_ZETA2, _hmi.PA7_NOTCH_Q)
    if hasattr(app, "compliance_ff_var"): app.compliance_ff_var.set("Tắt (0%)")
    for vd in getattr(app, "driver_delay_vars", ())[:6]: vd.set("0")
    app_sync_lqr_vib_independent_state(app, send_if_open=app._is_link_open())
    app._log(f"Đã khôi phục mặc định: LQR BẬT (Gain 1.00, Kp=1.00, Bù đàn hồi=Tắt) + Chống rung PA7 BẬT (fn1={_hmi.PA7_FN1_HZ:.2f}, fn2={_hmi.PA7_FN2_HZ:.2f} Hz, Q={_hmi.PA7_NOTCH_Q:.1f})", "LQR")
def app_reset_lqr_only_defaults(app):
    if hasattr(app, "lqr_enabled_var"): app.lqr_enabled_var.set(True)
    app._syncing_gain_slider = True
    try:
        app.lqr_gain_scale_var.set("1.00")
        if (sl_v := getattr(app, "lqr_gain_slider_var", None)) is not None: sl_v.set(1.00)
    finally: app._syncing_gain_slider = False
    for v_kp in app.lqr_kp_vars[:6]: v_kp.set("1.00")
    if hasattr(app, "compliance_ff_var"): app.compliance_ff_var.set("Tắt (0%)")
    if "enc_strict" in getattr(app, "vib_flag_vars", {}): app.vib_flag_vars["enc_strict"].set(False)
    app_sync_lqr_vib_independent_state(app, send_if_open=app._is_link_open())
    app._log("Đã khôi phục mặc định LQR: BẬT (Gain 1.00, Kp=1.00, Bù đàn hồi=Tắt, Khóa Enc=TẮT)", "LQR")
def app_reset_vib_defaults(app):
    if hasattr(app, "vib_enabled_var"): app.vib_enabled_var.set(True)
    for var, val, fmt in ((app.vib_fn1_var, _hmi.PA7_FN1_HZ, ".3f"), (app.vib_zeta1_var, _hmi.PA7_ZETA1, ".3f"), (app.vib_fn2_var, _hmi.PA7_FN2_HZ, ".3f"), (app.vib_zeta2_var, _hmi.PA7_ZETA2, ".3f"), (app.vib_notch_q_var, _hmi.PA7_NOTCH_Q, ".1f")): var.set(format(float(val), fmt))
    for vd in getattr(app, "driver_delay_vars", ())[:6]: vd.set("0")
    app_sync_lqr_vib_independent_state(app, send_if_open=app._is_link_open())
    app._log(f"Đã khôi phục mặc định Chống rung PA7: BẬT (fn1={_hmi.PA7_FN1_HZ:.2f}, z1={_hmi.PA7_ZETA1:.3f}, fn2={_hmi.PA7_FN2_HZ:.2f}, z2={_hmi.PA7_ZETA2:.3f} Hz, Q={_hmi.PA7_NOTCH_Q:.1f}, trễ pha=0 ms)", "CHỐNG RUNG")
def app_get_vib_config_params(app):
    shaper_mode, notch_q = 4, app._parse_float_safe(app.vib_notch_q_var.get(), _hmi.PA7_NOTCH_Q, 1.0, 20.0)
    with suppress(Exception): shaper_mode = int(str(app.vib_mode_label_var.get() or "4:").split(":", 1)[0].strip())
    return {"shaper_mode": max(0, min(5, shaper_mode)), "flags": _pack_bitmask(app.vib_flag_vars, _hmi._VIB_FLAG_BITS), "reserved": int(round(notch_q * 100.0)), "notch_q": notch_q, "fn1_hz": app._parse_float_safe(app.vib_fn1_var.get(), _hmi.PA7_FN1_HZ, 1.5, 250.0), "zeta1": app._parse_float_safe(app.vib_zeta1_var.get(), _hmi.PA7_ZETA1, 0.0, 0.85), "fn2_hz": app._parse_float_safe(app.vib_fn2_var.get(), _hmi.PA7_FN2_HZ, 1.5, 250.0), "zeta2": app._parse_float_safe(app.vib_zeta2_var.get(), _hmi.PA7_ZETA2, 0.0, 0.85)}
def app_on_vib_ui_changed(app, *, sync_tab1 = None, mark_dirty = True, auto_send = False):
    vp = app.get_vib_config_params()
    sm, vfl = int(vp["shaper_mode"]), int(vp["flags"])
    shaper_eff = (sm != 0) and (bool(vfl & _hmi.VIB_FLAG_SHAPER) or sm == 5)
    mode_map = {0: "Tắt", 1: "ZV (2 xung)", 2: "ZVD (3 xung)", 3: "EI 5% (PA7 chuẩn)", 4: "2-Mode ZVD", 5: "Biquad Notch"}
    cur_sig = (sm, bool(vfl & _hmi.VIB_FLAG_SHAPER), round(float(vp["fn1_hz"]), 3), round(float(vp["zeta1"]), 3), round(float(vp["fn2_hz"]), 3), round(float(vp["zeta2"]), 3), round(float(vp["notch_q"]), 1), bool(vfl & _hmi.VIB_FLAG_ENC_STRICT))
    prev_sig = getattr(app, "_last_vib_shaper_sig", None)
    app._last_vib_shaper_sig = cur_sig
    if sync_tab1 is not False:
        if hasattr(app, "use_zvd_var"): app.use_zvd_var.set(bool(shaper_eff))
        if hasattr(app, "shaper_mode_var"): app.shaper_mode_var.set(mode_map.get(sm, "2-Mode ZVD") if shaper_eff else "Tắt")
    if mark_dirty and prev_sig is not None and app._is_link_open(): app._vib_cfg_dirty = True
    app.hdr_vib_pill_var.set("Chống rung: BẬT" if shaper_eff else "Chống rung: TẮT")
    if callable(getattr(app, "_refresh_vib_vf_ui", None)): app._refresh_vib_vf_ui()
    if callable(fn_r4 := getattr(app, "_tab4a_refresh_chart", None)):
        with suppress(Exception): fn_r4(force=False, if_visible=False)
    if mark_dirty and prev_sig is not None and callable(getattr(app, "_sync_control_buttons_ui", None)): app._sync_control_buttons_ui()
    if auto_send:
        if app._is_link_open() and callable(auto_fn := getattr(app, "_schedule_auto_send_vib", None)): auto_fn(0)
        elif (not app._is_link_open()) and prev_sig is not None and cur_sig != prev_sig:
            app._log(f"Cập nhật Chống rung cục bộ: Mode={sm}, flags=0x{vfl:02X}, fn1={float(vp['fn1_hz']):.3f}, z1={float(vp['zeta1']):.3f}, fn2={float(vp['fn2_hz']):.3f}, z2={float(vp['zeta2']):.3f}, Q={float(vp['notch_q']):.1f}, Khóa Enc={'BẬT' if (vfl & _hmi.VIB_FLAG_ENC_STRICT) else 'TẮT'}", "CHỐNG RUNG")
def app_get_lqr_plot_snapshot(app):
    if (ring := app._ensure_lqr_vib_ring()) is not None and len(ring) >= 2 and (snap := ring.snapshot()).get("t_s") is not None and len(snap["t_s"]) >= 2: return snap
    return {}
def app_get_live_or_sim_fft(app):
    vp, fn3 = app.get_vib_config_params(), _hmi.PA7_FN3_HZ
    if (ring := app._ensure_lqr_vib_ring()) is not None and getattr(ring, "step_enc_count", 0) >= 16 and isinstance(res := ring.compute_live_fft(fn1_hz=vp["fn1_hz"], fn2_hz=vp["fn2_hz"], fn3_hz=fn3), dict) and res.get("freqs_hz") is not None and len(res["freqs_hz"]) >= 2: return res
    if (mon := app._ensure_vib_monitor()) is not None and len(mon) >= 16: return mon.compute_fft(fn1_hz=vp["fn1_hz"], fn2_hz=vp["fn2_hz"], fn3_hz=fn3)
    with suppress(Exception):
        import numpy as np
        from modules import vibration_shaper as _vs
        if len(app._live_chart_history) >= 16 and (snap := _live_hist_snapshot(app._live_chart_history)) is not None: return _vs.compute_vibration_fft_rms(np.asarray(snap["t"], float), np.asarray(snap["q_step"], float), np.asarray(snap["q_enc"], float), fn1_hz=vp["fn1_hz"], fn2_hz=vp["fn2_hz"], fn3_hz=fn3)
    return {}
def app_open_lqr_live_window(app):
    return _open_views_fn(app, "LQR", "cửa sổ giám sát LQR Live", "show_lqr_live_window", get_lqr_data_cb=app._get_lqr_plot_snapshot, singleton_key="show_lqr_live")
def app_open_vibration_fft_window(app, *, show_vf = False):
    win = _open_views_fn(app, "CHỐNG RUNG", "cửa sổ phổ FFT dao động", "show_vibration_fft_window", get_fft_cb=app._get_live_or_sim_fft, initial_fft=app._get_live_or_sim_fft() or None, shaper_cfg=app.get_vib_config_params(), initial_show_vf=bool(show_vf), singleton_key="show_vibration_fft")
    if show_vf and win is not None and callable(tog := getattr(win, "toggle_sensitivity_curve", None)):
        with suppress(Exception): tog(True)
    return win
def _resolve_calculated_pose_deg(app, home_angle, *, t_live=None, prefer_pts_start=False):
    pts, m_mode = _active_display_points(app), getattr(app, "_active_motion_mode", None)
    if pts:
        t_arr, q_arr, _, _ = app._compute_planned_xyz_rpy_cached(pts)
        if q_arr is not None and len(q_arr) > 0:
            snap = _live_hist_snapshot(getattr(app, "_live_chart_history", None)) if t_live is None else None
            t_cur = float(t_live) if t_live is not None else (float(snap["t"][-1]) if (snap is not None and len(snap["t"]) > 0) else None)
            if t_cur is not None and t_arr is not None and len(t_arr) >= 2 and (prefer_pts_start or bool(getattr(app, "running", False)) or bool(getattr(app, "firmware_moving", False)) or bool(getattr(app, "paused", False)) or m_mode not in ("manual", "home", "idle", None)):
                import numpy as np
                idx_hi = int(np.searchsorted(t_arr, t_cur, side="right"))
                if idx_hi <= 0 or idx_hi >= len(t_arr): return tuple(float(v) for v in q_arr[0 if idx_hi <= 0 else -1])
                t0_i, t1_i = float(t_arr[idx_hi - 1]), float(t_arr[idx_hi])
                alpha = max(0.0, min(1.0, (t_cur - t0_i) / (t1_i - t0_i) if t1_i > t0_i else 0.0))
                return tuple(float(v) for v in (q_arr[idx_hi - 1] * (1.0 - alpha) + q_arr[idx_hi] * alpha))
            if t_cur is None and (prefer_pts_start or (not app._is_link_open() and not getattr(app, "_theta_dirty", False) and app.last_target is None)) and m_mode not in ("manual", "home"):
                return tuple(float(v) for v in q_arr[0])
    if not app._is_link_open() and getattr(app, "_theta_dirty", False):
        with suppress(Exception): return app._parse_theta_entries()
    if isinstance(app.last_target, (tuple, list)) and len(app.last_target) == 6: return tuple(float(x) for x in app.last_target)
    return tuple(float(app.commanded[i]) / float(app.scales[i]) for i in range(6)) if (isinstance(getattr(app, "commanded", None), (tuple, list)) and len(app.commanded) == 6) else home_angle
def app_open_3d_robot_window(app, home_angle):
    def _get_3d_telemetry():
        pts = _active_display_points(app)
        snap = _live_hist_snapshot(getattr(app, "_live_chart_history", None))
        m_mode = getattr(app, "_active_motion_mode", None)
        c_tr, t_c = None, None
        if pts:
            t_arr, _, xyz_arr, _ = app._compute_planned_xyz_rpy_cached(pts)
            if xyz_arr is not None and len(xyz_arr) > 0:
                c_tr, t_c = xyz_arr, t_arr
        q_calc = _resolve_calculated_pose_deg(app, home_angle, prefer_pts_start=True)
        q_enc = app.last_actual if app.last_actual is not None else (home_angle if not app._is_link_open() else q_calc)
        e_tr, t_e = (snap["xyz_enc"], snap["t"]) if snap is not None else (None, None)
        has_tr = (c_tr is not None) or (e_tr is not None and len(e_tr) > 0)
        return {
            "q_calc": q_calc,
            "q_stm": None,
            "q_enc": q_enc,
            "motion_mode": m_mode,
            "trails": {"calc": c_tr, "stm": None, "enc": e_tr} if has_tr else None,
            "trail_times": {"calc": t_c, "stm": None, "enc": t_e} if has_tr else None,
        }
    return _open_views_fn(
        app,
        "3D",
        "cửa sổ 3D Robot",
        "show_3d_robot",
        get_telemetry_cb=_get_3d_telemetry,
        get_trajectory_cb=lambda: (app.points or app.checked_points),
        singleton_key="show_3d_robot",
    )
def app_create_collapsible_section(app, parent, title, btn_attr, *, initial_open = True, body_padding=(6, 3), extra_header_builder=None, display_title = None, hdr_height = None):
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    disp = str(display_title).strip() if display_title else str(title)
    open_var = tk.BooleanVar(master=app.root, value=bool(initial_open))
    card = tk.Frame(parent, bg=_hmi.ISA_BG_CARD, highlightbackground=_hmi.ISA_BORDER_CARD, highlightthickness=1, bd=0)
    hdr = tk.Frame(card, bg=_hmi.ISA_BG_SURFACE, bd=0, highlightthickness=0)
    if hdr_height:
        hdr.configure(height=int(hdr_height))
        hdr.pack_propagate(False)
    hdr.pack(side="top", fill="x")
    btn_tog = tk.Button(hdr, text=f"{'▾' if initial_open else '▸'} {disp}", font=_hmi.FONT_UI_SM_BOLD if cd else _hmi.FONT_UI_BOLD, bg=_hmi.ISA_BG_SURFACE, fg=_hmi.ISA_TEXT_PRIMARY, activebackground=_hmi.ISA_BG_BTN_HOVER, activeforeground=_hmi.ISA_TEXT_PRIMARY, relief="flat", bd=0, highlightthickness=0, takefocus=0, anchor="w", padx=4 if (cd and hdr_height) else (5 if (cd or hdr_height) else 7), pady=0 if (hi_dpi or cd) else 1, cursor="hand2", command=lambda t=title: app.toggle_section(t))
    btn_tog.pack(side="left", fill="y" if hdr_height else "none")
    if callable(extra_header_builder): extra_header_builder(hdr)
    sep = tk.Frame(card, bg=_hmi.ISA_BG_BTN_HOVER, height=1, bd=0, highlightthickness=0)
    bp = (min(body_padding[0], 5), min(body_padding[1], 3)) if cd else body_padding
    body, spacer = ttk.Frame(card, style="Card.TFrame", padding=bp), tk.Frame(card, height=1, bg=_hmi.ISA_BG_CARD, bd=0, highlightthickness=0)
    if initial_open:
        sep.pack(side="top", fill="x")
        body.pack(side="top", fill="both", expand=True)
    app.collapsible_frames[title] = {"title": title, "display_title": disp, "frame": card, "body": body, "sep": sep, "spacer": spacer, "button": btn_tog, "open_var": open_var}
    app.section_toggle_buttons[title], app.section_bodies[title], app.section_open_vars[title] = btn_tog, body, open_var
    setattr(app, btn_attr, btn_tog)
    return card, body


def app_toggle_section(app, title, open_state = None):
    info = app.collapsible_frames.get(title) or next((v for k, v in app.collapsible_frames.items() if k.upper() == str(title).strip().upper()), None)
    if info is None: raise KeyError(f"Không tìm thấy khung '{title}'")
    nxt, body, sep = ((not bool(info["open_var"].get())) if open_state is None else bool(open_state)), info["body"], info.get("sep")
    info["open_var"].set(nxt)
    disp = info.get("display_title") or info["title"]
    info["button"].configure(text=f"{'▾' if nxt else '▸'} {disp}")
    if sep is not None: _pack_vis(sep, nxt, side="top", fill="x")
    _pack_vis(body, nxt, side="top", fill="both", expand=True)
    app_reflow_tab1(app)
    if callable(sash_fn := getattr(app, "_apply_paned_responsive_sash", None)) and str(info["title"]).upper() != "THÔNG BÁO":
        with suppress(Exception):
            app.root.update_idletasks()
            sash_fn()
            app.root.after_idle(sash_fn)
    return nxt


def app_reflow_tab1(app):
    """Khóa gọn bố cục Tab 1 v2_2 (weight=0 cho 4 cột & hàng K1..K6) — 0 kéo giãn khe trắng, 0 phình nút ở mọi độ phân giải."""
    with suppress(Exception):
        cols = getattr(app, "_tab1_cols", ())
        if len(cols) >= 4:
            for ri in range(4):
                cols[0].rowconfigure(ri, weight=0)
            cols[0].rowconfigure(4, weight=0)
            for ci in (1, 2, 3):
                cols[ci].rowconfigure(0, weight=0)


def app_build_ui(app):
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    if not isinstance(getattr(app, "_tooltips", None), dict): app._tooltips = {}
    app.root._app_tooltips = app._tooltips
    _hmi.build_top_header_bar(app, app.root)
    app.main_paned = tk.PanedWindow(app.root, orient="vertical", sashwidth=4 if cd else 6, sashrelief="flat", bg=_hmi.ISA_BORDER_CARD, bd=0, opaqueresize=True)
    app.main_paned.pack(fill="both", expand=True, padx=4 if cd else 6, pady=(0, 2 if cd else 4))
    nb_host = ttk.Frame(app.main_paned, style="App.TFrame")
    _cfg_grid(nb_host, ((0, 1),), ((0, 1),))
    app.notebook = _gw(ttk.Notebook(nb_host, style="HMI.TNotebook"), 0, 0, "nsew")
    upper_pane = app.tab_control = ttk.Frame(app.notebook, style="App.TFrame", padding=(4, 2) if cd else (6, 3))
    _cfg_grid(
        upper_pane,
        ((0, 27, 336 if cd else 330), (1, 73, 926 if cd else 880)),
        ((0, 0), (1, 0), (2, 0), (3, 1)),
    )

    gap_x = 3 if cd else 4
    # CỘT TRÁI GỐC: KẾT NỐI -> QUỸ ĐẠO -> CẢNH BÁO -> ĐIỀU KHIỂN (chiều cao tự nhiên gọn chặt)
    left_col = _gw(ttk.Frame(upper_pane, style="App.TFrame"), 0, 0, "new", (0, gap_x), (0, 3))
    left_col.columnconfigure(0, weight=1)

    # VÙNG PHẢI 2 TẦNG: trên = 3 cột song song khóa chiều cao từng dòng K1..K6 (weight=0), dưới = Card JOG KHÔNG GIAN TCP 50%|50% khớp đáy Cột 0
    right_zone = _gw(ttk.Frame(upper_pane, style="App.TFrame"), 0, 1, "nsew", (gap_x, 0), (0, 3))
    _cfg_grid(right_zone, ((0, 1),), ((0, 0), (1, 1)))

    right_top = _gw(ttk.Frame(right_zone, style="App.TFrame"), 0, 0, "ew")
    _cfg_grid(
        right_top,
        (
            (0, 28 if cd else 26, 266 if cd else 242),
            (1, 28 if cd else 27, 262 if cd else 244),
            (2, 44 if cd else 47, 398 if cd else 394),
        ),
        ((0, 0),),
    )
    r_cols = []
    for ci, px in ((0, (0, gap_x)), (1, (gap_x, gap_x)), (2, (gap_x, 0))):
        cf = _gw(ttk.Frame(right_top, style="App.TFrame"), 0, ci, "new", px, 0)
        cf.columnconfigure(0, weight=1)
        r_cols.append(cf)

    for fn, c_w in (
        (app._build_frame_ket_noi, left_col),
        (app._build_frame_quy_dao, left_col),
        (app._build_frame_canh_bao, left_col),
        (app._build_frame_dieu_khien, left_col),
        (app._build_frame_thong_so, r_cols[0]),
        (app._build_frame_chay_tay, r_cols[1]),
        (app._build_frame_goc, r_cols[2]),
    ):
        fn(c_w)
    _hmi.app_build_jog_tcp_strip(app, right_zone)
    app._build_feed_and_hw_strip(upper_pane)
    app._build_frame_cau_hinh_nang_cao(upper_pane)
    _gw(tk.Frame(upper_pane, bg=_hmi.ISA_BG_WINDOW, height=1), 3, 0, "nsew", columnspan=2)
    app._tab1_cols = (left_col, r_cols[0], r_cols[1], r_cols[2])
    app_reflow_tab1(app)
    app.tab_lqr = _hmi.build_tab_lqr_only(app, app.notebook)
    app.tab_vib = _hmi.build_tab_vibration_only(app, app.notebook)
    app.tab_analysis = _hmi.build_tab_vib_analysis(app, app.notebook)
    from modules import hmi_ghep_chu_tab as _hgc
    app.tab_ghep_chu = _hgc.build_tab_ghep_chu(app, app.notebook)
    from modules import hmi_k6_speed_tab as _hk6
    app.tab_k6_speed = _hk6.build_tab_k6_speed(app, app.notebook)
    for tab_w, tab_t in ((app.tab_control, "1. Điều khiển"), (app.tab_lqr, "2. Điều khiển LQR"), (app.tab_vib, "3. Chống rung"), (app.tab_analysis, "4. Phân tích dao động"), (app.tab_ghep_chu, "5. Ghép chữ"), (app.tab_k6_speed, "6. Quay trục K6")): app.notebook.add(tab_w, text=tab_t)
    def _clear_entry_selections(_ev=None):
        with suppress(Exception):
            for ent in (getattr(app, "ent_lqr_gain", None), getattr(app, "ent_baud", None), getattr(app, "ent_step_mm", None), getattr(app, "ent_quick_text", None), getattr(app, "ent_gc_text", None), *(getattr(app, "lqr_kp_entries", ()) or ()), *(getattr(app, "vib_param_entries", ()) or ()), *((getattr(app, "_gc_entries", None) or {}).values())):
                if ent is not None and ent.winfo_exists(): ent.selection_clear()
            if (fw := app.root.focus_get()) is not None and fw.winfo_class() in ("Entry", "TEntry", "TCombobox"):
                app.notebook.focus_set()
            sel_tab = str(app.notebook.select())
            if callable(fn_t2 := getattr(app, "_tab2_set_visible", None)):
                fn_t2(sel_tab == str(app.tab_lqr))
            if sel_tab == str(app.tab_vib) and callable(getattr(app, "_refresh_vib_vf_ui", None)):
                app._refresh_vib_vf_ui()
            if sel_tab == str(app.tab_analysis):
                sub_nb = getattr(app, "vib_analysis_nb", None)
                sel_sub = str(sub_nb.select()) if (sub_nb is not None and sub_nb.winfo_exists()) else ""
                if callable(fn_t4a := getattr(app, "_tab4a_set_visible", None)):
                    fn_t4a(sel_sub == str(getattr(app, "tab_vib_campbell", "")))
                if sel_sub == str(getattr(app, "tab_vib_measure", "")) and callable(fn_vm := getattr(app, "_vib_measure_ensure_canvas", None)):
                    fn_vm()
            elif callable(fn_t4a := getattr(app, "_tab4a_set_visible", None)):
                fn_t4a(False)
            if callable(sash_fn := getattr(app, "_apply_paned_responsive_sash", None)) and getattr(app, "main_paned", None) is not None and app.main_paned.winfo_ismapped():
                sash_fn()
    app.notebook.bind("<<NotebookTabChanged>>", _clear_entry_selections, add="+")
    with suppress(Exception): app.root.after_idle(_clear_entry_selections)
    bottom_pane = ttk.Frame(app.main_paned, style="App.TFrame")
    _cfg_grid(bottom_pane, ((0, 1),), ((0, 1),))
    app._build_frame_thong_bao(bottom_pane)
    app.main_paned.add(nb_host, stretch="always", minsize=280 if cd else 320)
    app.main_paned.add(bottom_pane, stretch="never", minsize=54 if cd else 56)
    app._user_dragged_log_sash, app._paned_autosized_tall, app._paned_cfg_after_id, app._paned_sash_inited = False, False, None, False
    def _on_paned_press(ev):
        with suppress(Exception):
            if any("sash" in str(tok).lower() for tok in (app.main_paned.identify(ev.x, ev.y) or ())): app._user_dragged_log_sash = True
    def _apply_paned_responsive_sash():
        app._paned_cfg_after_id = None
        with suppress(Exception):
            if not app.main_paned.winfo_exists() or getattr(app, "_log_expanded", False) or getattr(app, "_user_dragged_log_sash", False): return
            app.root.update_idletasks()
            h_p = int(app.main_paned.winfo_height())
            if h_p <= 380: return
            sash_w = 4 if cd else 6
            cur_tab = str(app.notebook.select() or "")
            is_tab1 = (not cur_tab) or (cur_tab == str(app.tab_control))
            adv_open = bool((v_adv := app.section_open_vars.get("CẤU HÌNH NÂNG CAO")) is not None and v_adv.get())
            log_min = (56 if (cd or adv_open or h_p < 660) else 64) + sash_w
            if is_tab1:
                nb_h, tc_h = int(app.notebook.winfo_height()), int(app.tab_control.winfo_height())
                tab_bar_h = (nb_h - tc_h) if (nb_h > 40 and tc_h > 20 and 18 <= (nb_h - tc_h) <= 48) else (28 if cd else 32)
                r0_h = max(int(left_col.winfo_reqheight()), int(right_zone.winfo_reqheight()))
                r1_h = int(app.frm_feed_hw_strip.winfo_reqheight())
                r2_h = int(app.frm_cau_hinh_nang_cao.winfo_reqheight())
                # Tổng chiều cao chính xác 3 hàng nội dung Tab 1 + padding upper_pane (KHÔNG kéo 85% tạo mảng xám trống!)
                tc_exact = r0_h + r1_h + r2_h + (10 if cd else 12)
                tab1_need = max(int(app.tab_control.winfo_reqheight()), tc_exact) + tab_bar_h + 2
                up_h = min(h_p - log_min, max(280 if cd else 320, tab1_need))
            else:
                nb_req = int(nb_host.winfo_reqheight())
                up_h = min(h_p - log_min, max(nb_req + 8, int(h_p * 0.85)))
            app.main_paned.sash_place(0, 0, max(280 if cd else 320, up_h))
            app._paned_autosized_tall = up_h < h_p - 100
    app._apply_paned_responsive_sash = _apply_paned_responsive_sash
    def _on_paned_configure(_ev=None):
        app._cancel_after("_paned_cfg_after_id")
        if not getattr(app, "_paned_sash_inited", False) and int(app.main_paned.winfo_height()) > 420:
            app._paned_sash_inited = True
            _apply_paned_responsive_sash()
        with suppress(Exception): app._paned_cfg_after_id = app.root.after(50, _apply_paned_responsive_sash)
    for ev, fn in (("<ButtonPress-1>", _on_paned_press), ("<Configure>", _on_paned_configure), ("<Destroy>", lambda _e=None: app._cancel_after("_paned_cfg_after_id"))): app.main_paned.bind(ev, fn, add="+")
def app_load_raw_d2_file(file_path):
    """Đọc tệp D2 (.xlsx/.xlsm qua _read_excel_d2_fast 0-openpyxl, fallback openpyxl khi cần; .csv qua load_csv)."""
    from modules import trajectory as _tr, trajectory_legacy as _old_tr
    ext = os.path.splitext(file_path)[1].lower()
    return _old_tr._csv_points_to_raw(_tr.load_csv(file_path)) if ext == ".csv" else (fast_fn(file_path, _old_tr) if (ext in (".xlsx", ".xlsm") and callable(fast_fn := getattr(_tr, "_read_excel_d2_fast", None))) else _old_tr.doc_d1_realtime_excel(file_path))
def app_check_trajectory(app, q_home_do, *, sync = None, on_done=None):
    if not _check_guards(app, "QUỸ ĐẠO", ((app._is_motion_busy(), "Không thể KIỂM TRA quỹ đạo khi robot đang chạy hoặc đang tạm dừng"), (app.raw_d2 is None and not app.excel_path, "Chưa nạp file quỹ đạo D2; hãy bấm NHẬP trước khi KIỂM TRA"))): return False
    snap_raw, snap_path, load_fn = app.raw_d2, app.excel_path, app._load_raw_d2_file
    return _run_load_and_validate_d2(app, label="Đang kiểm tra quỹ đạo", tag="QUỸ ĐẠO", load_fn=lambda: snap_raw if snap_raw is not None else load_fn(snap_path), err_prefix="KIỂM TRA KHÔNG ĐẠT", err_ctx="kiểm tra quỹ đạo", sync=sync, on_done=on_done, q_home_do=q_home_do, check_only=True)
def app_parse_manual_segment_times(raw_text, auto_durations):
    if not (txt := str(raw_text or "").strip()): return auto_durations, True
    def _parse_seg_t(tok_s, label):
        try:
            v = float(str(tok_s).strip().replace(",", "."))
        except ValueError as exc: raise ValueError(f"{label} không phải số hợp lệ ({tok_s!r}) — cần số thực trong [0.05, 3600.0] giây") from exc
        if not math.isfinite(v) or not (0.05 <= v <= 3600.0): raise ValueError(f"{label} = {tok_s!r} vượt giới hạn an toàn [0.05, 3600.0] giây")
        return v
    def _resolve_three(parts):
        if len(parts) != 3: raise ValueError("Ô (5) T(s) phải nhập đủ 3 đoạn 'd1, d2, d3' (hoặc để trống để tự tính)")
        return tuple(float(auto_durations[i]) if (not p or p in ("-", "auto", "AUTO")) else _parse_seg_t(p, f"Thời gian đoạn d{i + 1}") for i, p in enumerate(parts)), False
    def _scale_total(tok):
        sc = _parse_seg_t(tok, "Tổng thời gian T(s)") / max(1e-9, sum(float(x) for x in auto_durations))
        return tuple(float(x) * sc for x in auto_durations), False
    if any(sep in txt for sep in ("/", ";")): return _resolve_three([p.strip() for p in re.split(r"[/;]", txt)])
    if re.fullmatch(r"[+-]?\d+,\d+", txt): return _scale_total(txt)
    ws = txt.split()
    if len(ws) == 3 and not any(t.endswith(",") or t.startswith(",") for t in ws): return _resolve_three(ws)
    if "," in txt: return _resolve_three([p.strip() for p in txt.split(",")])
    if len(ws) == 1: return _scale_total(ws[0])
    raise ValueError("Ô (5) T(s) cần nhập 3 giá trị 'd1 d2 d3' (ví dụ: '2.0, 4.0, 2.0') hoặc để trống để tự tính")
def app_compute_trajectory(app, step_scales_fn, move_kind, *, sync = None, on_done=None):
    if not _check_guards(app, "QUỸ ĐẠO", ((app._is_motion_busy(), "Không thể TÍNH lại quỹ đạo khi robot đang chạy hoặc đang tạm dừng"), (app.raw_d2 is None and not app.excel_path, "Chưa nạp file quỹ đạo D2; hãy bấm NHẬP trước khi TÍNH"))): return False
    try:
        spacing, (v_rps, a_rps2, rates, accels), adv_cfg = app._read_step_mm(), app._read_motor_limits_steps(), dict(app.get_advanced_ui_config())
        pprs, use_pvt_now = tuple(float(x) for x in adv_cfg["axis_pprs"]), bool(adv_cfg.get("use_pvt_0x26", True))
        scales_snap = tuple(float(x) for x in step_scales_fn(pprs))
        v_eff = v_rps if use_pvt_now else tuple(min(float(rates[i]), 50000.0) / pprs[i] for i in range(6))
        a_eff = a_rps2 if use_pvt_now else tuple(min(float(accels[i]), 20000.0) / pprs[i] for i in range(6))
        use_manual, raw_seg_txt, vp_snap = bool(app.manual_time_var.get()), str(app.ent_seg_times.get() or ""), dict(app.get_vib_config_params())
        _sync_dh_on_main_thread(float(adv_cfg.get("base_pad_mm", getattr(app, "_last_valid_base_pad_mm", 0.0))), float(adv_cfg.get("pen_d6_mm", app._active_d6_mm())))
        if use_manual and raw_seg_txt.strip(): app_parse_manual_segment_times(raw_seg_txt, (1.0, 1.0, 1.0))
    except Exception as exc:
        app.segments = app.pvt_segments = app.durations = None
        return _fail(app, f"LỖI TÍNH QUỸ ĐẠO: {_fmt_err_vi(app, exc, 'tính quỹ đạo')}", "QUỸ ĐẠO")
    snap_raw, snap_path, load_fn = app.raw_d2, app.excel_path, app._load_raw_d2_file
    pkw = {"spacing_mm": spacing, "v_max_rps": v_eff, "a_max_rps2": a_eff, "motor_ppr": pprs, "use_pvt": use_pvt_now, "adv_cfg": adv_cfg}
    def _work():
        import numpy as np
        from modules import trajectory as _tr
        rd2 = snap_raw if snap_raw is not None else load_fn(snap_path)
        if use_manual and raw_seg_txt.strip():
            p_a, fb_a = app_parse_manual_segment_times(raw_seg_txt, (1.0, 1.0, 1.0))
            if not fb_a and p_a == app_parse_manual_segment_times(raw_seg_txt, (2.0, 3.0, 5.0))[0]: res = _tr.plan_trajectory_for_ui(rd2, manual_timing=True, phase_durations=p_a, **pkw)
            else:
                auto_p = _tr.plan_trajectory_for_ui(rd2, manual_timing=False, **pkw)
                phase_req, fb_u = app_parse_manual_segment_times(raw_seg_txt, tuple(float(x) for x in auto_p["auto_durations"]))
                res = auto_p if fb_u else _tr.plan_trajectory_for_ui(rd2, manual_timing=True, phase_durations=phase_req, **pkw)
        else: res = _tr.plan_trajectory_for_ui(rd2, manual_timing=False, **pkw)
        raw_pts = res["points"]
        pts_p = raw_pts if hasattr(raw_pts, "_data") else list(raw_pts)
        if len(pts_p): _check_self_collision_qrad(np.radians(raw_pts._q_view if hasattr(raw_pts, "_q_view") else np.asarray(pts_p, dtype=np.float64)[:, 1:7]), "Quỹ đạo sau quy hoạch có nguy cơ tự va chạm liên đốt")
        info = res["info"]
        res_chk = (info or {}).get("resonance_check") if isinstance(info, dict) else None
        if not isinstance(res_chk, dict) and len(pts_p) >= 3:
            with suppress(Exception): res_chk = _hmi.compute_resonance_report_from_pts(pts_p, vp_snap, pprs)
        return (rd2, pts_p, list(res["segments"]), res.get("pvt_segments"), tuple(float(x) for x in res["durations"]), info, res_chk)
    def _on_ok(pay):
        rd2, pts_p, segs, raw_pvt, durs, info, res_chk = pay
        app.raw_d2 = rd2 if app.raw_d2 is None else app.raw_d2
        if (cur_mcu_ppr := getattr(app, "_last_confirmed_mcu_ppr", None)) is not None and any(abs((mcu_sc := tuple(float(x) for x in step_scales_fn(cur_mcu_ppr)))[i] - scales_snap[i]) > 1e-6 for i in range(6)):
            app.scales = mcu_sc
            app.segments = app.pvt_segments = app.trajectory_info = app._planned_fk_cache = None
            app._log(f"CẢNH BÁO: Vi bước MCU đã đổi sang {cur_mcu_ppr} trong lúc tính nền — giữ scales theo MCU và hủy bộ đệm quỹ đạo cũ, hãy TÍNH lại!", "CẤU HÌNH")
            return _call_done(on_done, False)
        app.scales, app.points, app._planned_fk_cache, app.segments = scales_snap, pts_p, None, segs
        app.pvt_segments, app.durations, app.trajectory_info, app._last_computed_use_pvt = (raw_pvt if (use_pvt_now and raw_pvt) else None), durs, info, use_pvt_now
        if not use_manual: app.seg_times_var.set(f"{durs[0]:.2f}, {durs[1]:.2f}, {durs[2]:.2f}")
        cmd_k = app._resolve_trajectory_stream_cmd_kind()
        n_stream = len(app.pvt_segments) if (cmd_k != move_kind and app.pvt_segments) else len(segs)
        app._log(f"TÍNH QUỸ ĐẠO ĐẠT ({'thời gian tay' if (use_manual and raw_seg_txt.strip()) else 'tự tính thời gian'}): d1={durs[0]:.2f}s, d2={durs[1]:.2f}s, d3={durs[2]:.2f}s · Tổng T={float(pts_p[-1][0]) if len(pts_p) else sum(durs):.2f}s · {n_stream} đoạn {app._motion_kind_label(cmd_k)}", "QUỸ ĐẠO")
        with suppress(Exception):
            if isinstance(res_chk, dict): app._apply_resonance_report(res_chk)
            if (rec := getattr(app, "_diag_recorder", None)) is not None and rec.active:
                if app.pvt_segments: rec.on_segments(app.pvt_segments, app._motion_kind_label(cmd_k), source_tag="computed_traj")
                elif app.segments: rec.on_segments(app.segments, "MOVE (0x04)", source_tag="computed_traj")
        return _call_done(on_done, True)
    def _on_err(exc):
        app.segments = app.pvt_segments = app.durations = None
        app._log(f"LỖI TÍNH QUỸ ĐẠO: {_fmt_err_vi(app, exc, 'tính quỹ đạo')}", "QUỸ ĐẠO")
        return _call_done(on_done, False)
    return app_run_bg_job(app, label="Đang tính quỹ đạo", work_fn=_work, on_success=_on_ok, on_error=_on_err, sync=sync)
def app_simulate_trajectory(app, *, sync = None):
    pts = app.points or app.checked_points
    if not pts and (app.raw_d2 is not None or app.excel_path):
        if not _should_run_bg_sync(app, sync):
            app.check_trajectory(sync=False, on_done=lambda ok: app_simulate_trajectory(app, sync=True) if ok else None)
            return None
        if not app.check_trajectory(sync=True): return None
        pts = app.points or app.checked_points
    if not pts: return _fail(app, "Chưa có dữ liệu quỹ đạo; hãy NHẬP và KIỂM TRA/TÍNH trước khi MÔ PHỎNG", "QUỸ ĐẠO", None)
    if (old_w := _lift_existing_popup(app, "show_simulation")) is not None: return old_w
    win = _open_views_fn(app, "QUỸ ĐẠO", "mô phỏng 3D", "show_simulation", pts, lambda: app._log("Đã hoàn tất mô phỏng quỹ đạo 3D (không phát xung UART)", "QUỸ ĐẠO"), singleton_key="show_simulation")
    return _log_ok(app, "Đang mở cửa sổ mô phỏng quỹ đạo 3D...", "QUỸ ĐẠO", win) if win is not None else None
def _arm_manual_or_home(app, pts, segs, arm_cmd, move_cmd, mode_name, planned_from, *, on_after_arm=None):
    pts_copy = list(pts) if pts is not None else None
    segs_copy = segs if (pts is None or getattr(segs, "_pvt_raw", None) is not None) else list(segs)
    if (seq := app._send_packet(arm_cmd, b"\x01")) is None: return None
    try:
        on_after_arm() if callable(on_after_arm) else (_restore_mcu_vib_shaper_if_suppressed(app) if mode_name in ("manual", "home") else None)
    except Exception as exc:
        with suppress(Exception): app._send_packet(arm_cmd, b"\x00")
        app._clear_motion_and_pause_state(send_unlock=False)
        return _sync_ret(app, f"LỖI đồng bộ cấu hình sau ARM (đã tự hủy ARM): {_fmt_err_vi(app, exc, 'đồng bộ cấu hình')}", "AN TOÀN", None)
    app._active_motion_points, app.arm_seq, app._arm_sent_ts, app._pending_motion_segments = pts_copy, int(seq), time.monotonic(), segs_copy
    app._pending_motion_cmd_kind, app._planned_home_from_steps, app._active_motion_mode = move_cmd, planned_from, mode_name
    _reset_live_chart_clock(app)
    app.running, app.paused, app.pausing, app._pause_latched_until = True, False, False, 0.0
    app._sync_control_buttons_ui()
    return int(seq)
def _compute_cur_q_deg(app, default = (0.0, 90.0, 0.0, 0.0, -90.0, 0.0)):
    if isinstance(app.last_target, (tuple, list)) and len(app.last_target) == 6: return tuple(float(app.last_target[i]) if int(round(float(app.last_target[i]) * app.scales[i])) == int(app.commanded[i]) else (float(app.commanded[i]) / app.scales[i]) for i in range(6))
    return tuple(float(app.commanded[i]) / float(app.scales[i]) for i in range(6)) if (isinstance(app.commanded, (tuple, list)) and len(app.commanded) == 6) else default
def _cur_q_deg(app, default = (0.0, 90.0, 0.0, 0.0, -90.0, 0.0)):
    return fn() if callable(fn := getattr(app, "_get_current_robot_angles_deg", None)) else _compute_cur_q_deg(app, default)
def _resolve_manual_stream_cmd(app, pts, segs, fallback_cmd, start_steps):
    if not (bool(getattr(app, "use_pvt_var", None) and app.use_pvt_var.get()) and pts is not None and len(pts) >= 2 and segs is not None and len(segs) >= 1 and isinstance(start_steps, (tuple, list)) and len(start_steps) == 6):
        return segs, fallback_cmd
    with suppress(Exception):
        from modules import protocol as _pr
        adapt = bool(getattr(app, "use_adaptive_pvt_var", None) and app.use_adaptive_pvt_var.get())
        host_q46 = bool(getattr(app, "use_host_q46_var", None) and app.use_host_q46_var.get())
        cmd_k = getattr(_pr, "PVT_Q46", 0x2A) if host_q46 else (getattr(_pr, "PVT_BATCH", 0x29) if adapt else getattr(_pr, "PVT", 0x26))
        if isinstance(segs[0], tuple) and len(segs[0]) == 4:
            end_s = _clamp_target_steps_in_limits(pts[-1][1:7], app.scales)
            exp_d = tuple(end_s[i] - int(start_steps[i]) for i in range(6))
            if all(any(int(d) != 0 for d in s[1]) for s in segs) and tuple(sum(int(s[1][j]) for s in segs) for j in range(6)) == exp_d:
                return segs, cmd_k
        if len(pts) >= 3 and len(segs) >= 2 and isinstance(segs[0], tuple) and len(segs[0]) == 2:
            from modules import trajectory as _tr
            pvt_segs = _tr.to_pvt_segments(pts, app.scales, rest_endpoints=True, adaptive_coalesce=adapt, auto_subdivide=True)
            end_s = tuple(int(x) for x in segs[-1][1])
            exp_d = tuple(end_s[i] - int(start_steps[i]) for i in range(6))
            if pvt_segs and all(any(int(d) != 0 for d in s[1]) for s in pvt_segs) and tuple(sum(int(s[1][j]) for s in pvt_segs) for j in range(6)) == exp_d:
                return pvt_segs, cmd_k
    return segs, fallback_cmd
def _launch_home_now(app, home_angle, arm_cmd, move_cmd):
    try:
        cur_q, cur_steps = list(_cur_q_deg(app, home_angle)), tuple(int(app.commanded[i]) for i in range(6))
        home_steps = tuple(int(round(home_angle[i] * app.scales[i])) for i in range(6))
        pts, segs = (None, None) if cur_steps == home_steps else _plan_manual_safe(app, cur_q, home_angle)
        if not segs:
            if not app._is_theta_entry_focused(): _set_theta_entries(app, home_angle)
            return _sync_ret(app, "Robot đã đứng sẵn tại vị trí gốc HOME (0, 90, 0, 0, -90, 0)° — Đã ở vị trí HOME", "ĐIỀU KHIỂN", True)
        stream_segs, stream_cmd = _resolve_manual_stream_cmd(app, pts, segs, move_cmd, cur_steps)
        if (seq := _arm_manual_or_home(app, pts, stream_segs, arm_cmd, stream_cmd, "home", cur_steps)) is None:
            app._sync_control_buttons_ui()
            return False
        return _log_ok(app, f"Bắt đầu về HOME (0, 90, 0, 0, -90, 0)° ({len(stream_segs)} đoạn {app._motion_kind_label(stream_cmd)}, ARM seq {seq})", "ĐIỀU KHIỂN")
    except Exception as exc: return _sync_ret(app, f"Lỗi lập lịch về HOME: {_fmt_err_vi(app, exc, 'lập lịch về HOME')}", "ĐIỀU KHIỂN")
def app_return_home(app, home_angle, arm_cmd, move_cmd, clear_held_cmd):
    if getattr(app, "_pending_home_after_clear_held", False) or app.clear_held_seq is not None: return _fail(app, "Đang chờ STM32 xác nhận CLEAR_HELD trước khi về HOME — bỏ qua bấm lặp", "ĐIỀU KHIỂN")
    was_paused = bool(app.paused or app.pausing)
    if not _check_motion_interlocks(app, "ĐIỀU KHIỂN", "VỀ HOME", busy_bad=(not was_paused and (app.running or app.firmware_moving or app.queue_estimate > 0)), busy_msg="Robot đang phát xung; hãy TẠM DỪNG hoặc đợi xong trước khi về HOME", off_msg="Chưa kết nối COM: không phát xung về HOME khi chưa kết nối", home_hint="ĐẶT GỐC hoặc LƯU GÓC"):
        return False
    if not was_paused: return _launch_home_now(app, home_angle, arm_cmd, move_cmd)
    app._clear_motion_and_pause_state()
    app._pause_cleared_until = time.monotonic() + 0.6
    if (ch_seq := app._send_packet(clear_held_cmd, b"")) is None:
        app._sync_control_buttons_ui()
        return False
    app.clear_held_seq, app._clear_held_for_estop, app._clear_held_sent_ts = int(ch_seq), False, time.monotonic()
    app._pending_home_after_clear_held, app._pending_home_clear_acked, app._pending_home_args = True, False, (home_angle, arm_cmd, move_cmd)
    return _sync_ret(app, f"Đã gửi CLEAR_HELD (seq {ch_seq}, giữ ON & PHANH mở) — chờ ACK + 1 gói STATUS tươi rồi tự lập lịch về HOME", "ĐIỀU KHIỂN", True)
def app_run_manual_angles(app, rg, target_angles=None):
    try:
        target_q = app._parse_theta_entries(target_angles)
    except ValueError as exc: return _fail(app, f"Không thể CHẠY TAY: {exc}", "CHẠY TAY")
    if not _check_motion_interlocks(app, "CHẠY TAY", "CHẠY", busy_bad=app._is_motion_busy(), busy_msg="Robot đang bận phát xung hoặc đang tạm dừng; hãy đợi hành trình hiện tại kết thúc", off_msg="Chưa kết nối COM: không phát xung UART khi chưa kết nối", home_hint="LƯU GÓC"): return False
    try:
        cur_q, cur_steps = list(_cur_q_deg(app, rg.HOME_ANGLE)), tuple(int(app.commanded[i]) for i in range(6))
        if target_angles is None and getattr(app, "_theta_from_enc_unmodified", False) and not app._check_enc_step_divergence(cur_q, "CHẠY", 0.2): return False
        pts, segs = (None, None) if cur_steps == _clamp_target_steps_in_limits(target_q, app.scales) else _plan_manual_safe(app, cur_q, target_q)
        if not segs: return _log_ok(app, "Robot đã đứng sẵn tại đúng bộ góc đích θ (°)", "CHẠY TAY")
        stream_segs, stream_cmd = _resolve_manual_stream_cmd(app, pts, segs, rg.MOVE, cur_steps)
        if (seq := _arm_manual_or_home(app, pts, stream_segs, rg.ARM, stream_cmd, "manual", None)) is None: return False
        return _log_ok(app, f"Bắt đầu CHẠY TAY tới ({', '.join(f'{v:.2f}' for v in target_q)})° ({len(stream_segs)} đoạn {app._motion_kind_label(stream_cmd)}, ARM seq {seq})", "CHẠY TAY")
    except Exception as exc: return _fail(app, f"Lỗi lập lịch CHẠY TAY: {_fmt_err_vi(app, exc, 'lập lịch chạy tay')}", "CHẠY TAY")
def _check_tcp_path_safety(q_rad, z_msg, sc_msg):
    import numpy as np
    from modules import dh_thuan
    z_pts = dh_thuan.fk_tcp_batch(q_rad, return_rot=False)[:, 2]
    z_start, z_end, z_min_next = float(z_pts[0]), float(z_pts[-1]), float(np.min(z_pts[1:]))
    if z_min_next < -15.0 and not ((z_start < -15.0) and (z_end > z_start + 1e-6) and bool(np.all(np.diff(z_pts) >= -1e-3))): raise ValueError(f"{z_msg} (Z={z_min_next:.2f} mm < -15.0 mm)")
    _check_self_collision_qrad(q_rad, sc_msg)
def app_jog_cartesian_openloop(app, dx_mm=0.0, dy_mm=0.0, dz_mm=0.0, droll_deg=0.0, dpitch_deg=0.0, dyaw_deg=0.0):
    if app.running or app.paused or app.pausing or app.firmware_moving or int(app.queue_estimate or 0) > 0 or bool(getattr(app, "_bg_job_active", False)): return _fail(app, "Robot đang bận phát xung, tạm dừng hoặc đang tính nền; đợi dừng hẳn trước khi Jog TCP/Bút", "CHẠY TAY")
    try:
        import numpy as np
        from modules import dh_nghich, dh_thuan
        q0_rad = np.radians(np.asarray(app._resolve_jog_seed_angles_deg(), dtype=np.float64))
        T0 = dh_thuan.fk_all(q0_rad)[-1]
        dxyz, drpy = np.array([float(dx_mm), float(dy_mm), float(dz_mm)], float), np.array([float(droll_deg), float(dpitch_deg), float(dyaw_deg)], float)
        if not (np.all(np.isfinite(dxyz)) and np.all(np.isfinite(drpy))): raise ValueError("Tham số Jog TCP/Bút không hữu hạn")
        p_target, has_rot = T0[:3, 3] + dxyz, bool(np.any(np.abs(drpy) > 1e-9))
        R_target = (dh_nghich.rpy_sang_R(*(math.radians(float(v)) for v in drpy)) @ T0[:3, :3]) if has_rot else T0[:3, :3].copy()
        dist_mm, rot_deg = float(np.linalg.norm(dxyz)), float(np.linalg.norm(drpy))
        if dist_mm > 10.0 or rot_deg > 5.0:
            n_pts = max(2, int(math.ceil(max(dist_mm / 5.0, rot_deg / 5.0))) + 1)
            fracs = np.linspace(0.0, 1.0, n_pts)
            R_seq = __import__("modules.trajectory", fromlist=["_slerp_pair_seq"])._slerp_pair_seq(T0[:3, :3], R_target, fracs, True, None) if has_rot else ([T0[:3, :3]] * n_pts)
            q_path, ik_errs, ik_jumps = dh_nghich.ik_lien_tuc(R_seq, T0[:3, 3][None, :] + fracs[:, None] * dxyz[None, :], q0_rad)
        else: q_path, ik_errs, ik_jumps = dh_nghich.ik_lien_tuc([T0[:3, :3], R_target], np.vstack((T0[:3, 3], p_target)), q0_rad)
        if ik_errs or ik_jumps or len(q_path) < 2: raise ValueError("Bước Jog TCP/Bút vượt biên khớp hoặc ngoài vùng làm việc an toàn")
        _check_tcp_path_safety(np.asarray(q_path, dtype=np.float64), "Bước Jog TCP/Bút đâm xuống dưới mặt bàn an toàn", "Bước Jog TCP/Bút có nguy cơ tự va chạm liên đốt")
        target_deg = app._parse_theta_entries(tuple(float(x) for x in np.degrees(q_path[-1]).tolist()))
        cur_js_deg, q_js_deg = (list(_cur_q_deg(app)) if app._is_link_open() else tuple(float(x) for x in np.degrees(q0_rad).tolist())), None
        with suppress(Exception):
            pts_js, _ = _plan_manual_safe(app, cur_js_deg, target_deg)
            if pts_js and len(pts_js) >= 2: q_js_deg = np.asarray([p[1:7] for p in pts_js], dtype=np.float64)
        if q_js_deg is None:
            u_js = np.linspace(0.0, 1.0, 33)[:, None]
            q_js_deg = np.asarray(cur_js_deg, float)[None, :] * (1.0 - u_js) + np.asarray(target_deg, float)[None, :] * u_js
        _check_tcp_path_safety(np.radians(q_js_deg), "Quỹ đạo khớp thực chạy khi Jog TCP/Bút võng dưới mặt bàn an toàn", "Quỹ đạo khớp thực chạy khi Jog TCP/Bút có nguy cơ tự va chạm liên đốt")
        if not app._is_link_open():
            _set_theta_entries(app, target_deg, ".4f", dirty=True)
            app._update_goc_table_ui(target_deg, app.last_actual or target_deg)
            return _fail(app, f"Jog TCP offline -> TCP=({p_target[0]:.2f}, {p_target[1]:.2f}, {p_target[2]:.2f}) mm, θ=({', '.join(f'{v:.2f}' for v in target_deg)})° (chưa kết nối COM nên không phát UART)", "CHẠY TAY")
        if not app._check_enc_step_divergence(list(_cur_q_deg(app)), "Jog TCP/Bút", 0.25): return False
        if ok_run := app.run_manual_angles(target_angles=target_deg): app._pending_jog_tcp_angles = target_deg
        return ok_run
    except Exception as exc: return _fail(app, f"Không thể Jog TCP/Bút: {_fmt_err_vi(app, exc, 'jog TCP/Bút')}", "CHẠY TAY")
def app_apply_preset(app, rg, name, values=None, *, reset_step_d = False):
    if app._is_motion_busy(): return _fail(app, "Không đổi preset thông số khi robot đang chạy hoặc tạm dừng", "THÔNG SỐ")
    name_u, step_set = str(name or "").strip().upper(), None
    if values == "SAFE_DEFAULT" or name_u in ("MẶC ĐỊNH", "MAC DINH", "DEFAULT"): v_vals, a_vals, step_set = rg.DEFAULT_SAFE_V_RPS, rg.DEFAULT_SAFE_A_RPS2, ("2" if reset_step_d else None)
    elif values == "SAFE_SLOW" or name_u in ("CHẬM AN TOÀN", "CHAM AN TOAN", "SAFE_SLOW"):
        from modules import thong_so_robot as _tsr
        pr_safe = _tsr.get_limit_preset("AN TOÀN")
        v_vals, a_vals, step_set = tuple(float(x) for x in pr_safe["v_rps"]), tuple(float(x) for x in pr_safe["a_rps2"]), ("2" if reset_step_d else None)
    elif values == "NEMA23_45V" or name_u in ("TỐI ƯU (NEMA 23)", "TOI UU (NEMA 23)", "TRẦN NEMA 23", "NEMA 23", "NEMA23_45V"):
        v_vals, a_vals, step_set = tuple(float(x) for x in rg.SAFE_MOTOR_RPS_45V), tuple(float(x) for x in rg.SAFE_MOTOR_ACCEL_RPS2_45V), ("2" if reset_step_d else None)
    else:
        preset_d = None
        with suppress(Exception):
            from modules import thong_so_robot as _tsr
            if callable(get_pr_fn := getattr(_tsr, "get_limit_preset", None)): preset_d = get_pr_fn(name)
        if isinstance(preset_d, dict) and "v_rps" in preset_d and "a_rps2" in preset_d:
            v_vals, a_vals = tuple(float(x) for x in preset_d["v_rps"]), tuple(float(x) for x in preset_d["a_rps2"])
            step_set = (f"{float(preset_d['spacing_mm']):g}" if preset_d.get("spacing_mm") is not None else "2") if reset_step_d else None
        else: v_vals, a_vals, step_set = (float(values[0]),) * 6, (float(values[1]),) * 6, ("2" if reset_step_d else None)
    for idx in range(6):
        for ent, val in ((app.ent_v[idx], v_vals[idx]), (app.ent_a[idx], a_vals[idx])):
            ent.delete(0, tk.END)
            ent.insert(0, f"{val:g}")
    if step_set is not None: app.step_mm_var.set(step_set)
    return _log_ok(app, f"Đã áp dụng preset '{name}': v/s = ({', '.join(f'{x:g}' for x in v_vals)}), v/s² = ({', '.join(f'{x:g}' for x in a_vals)})", "THÔNG SỐ")
def _call_fk_with_prev(fk_fn, q_deg, d6_mm, prev_rpy):
    try:
        return fk_fn(q_deg, d6_override_mm=d6_mm, prev_rpy_deg=prev_rpy)
    except TypeError: return fk_fn(q_deg, d6_override_mm=d6_mm)
def app_update_goc_table_ui(app, rg, step_deg=None, enc_deg=None):
    home_angle, enc_scales, goc_row_keys, fk_fn, d6_now = rg.HOME_ANGLE, getattr(app, "enc_scales", rg.DEFAULT_ENC_SCALES), rg.GOC_ROW_KEYS, rg._compute_fk_xyz_rpy_deg, app._active_d6_mm()
    if step_deg is None: step_deg = _resolve_calculated_pose_deg(app, home_angle)
    enc_valid = enc_deg is not False
    if enc_deg is False: enc_deg = home_angle
    elif enc_deg is None:
        enc_org = app._encoder_origin_deg or home_angle
        enc_deg = app.last_actual if (isinstance(app.last_actual, (tuple, list)) and len(app.last_actual) == 6) else tuple(float(enc_org[i]) + float(app._last_enc_raw[i]) / enc_scales[i] for i in range(6))
    with suppress(Exception):
        s_key = tuple(round(float(x), 4) for x in step_deg) if (isinstance(step_deg, (tuple, list)) and len(step_deg) == 6) else None
        e_key = (tuple(round(float(x), 4) for x in enc_deg) if (enc_valid and isinstance(enc_deg, (tuple, list)) and len(enc_deg) == 6) else None)
        g_sig = (s_key, e_key, enc_valid, round(float(d6_now), 6), round(float(rg._tsr.D_MM[0]), 6), app.last_step_xyz_mm is not None, (app.last_enc_xyz_mm is not None) if enc_valid else True)
        if s_key is not None and getattr(app, "_goc_ui_last_sig", None) == g_sig: return
        app._goc_ui_last_sig = g_sig
    def _eval_vec(raw_q, allow, xyz_attr, rpy_attr):
        if allow:
            with suppress(Exception):
                q_t = tuple(float(x) for x in raw_q)
                if len(q_t) == 6 and all(math.isfinite(v) for v in q_t):
                    xyz, rpy = _call_fk_with_prev(fk_fn, q_t, d6_now, getattr(app, rpy_attr, None))
                    setattr(app, xyz_attr, xyz)
                    setattr(app, rpy_attr, rpy)
                    return (*q_t, *rpy, *xyz)
        return None
    s_vals, e_vals = _eval_vec(step_deg, True, "last_step_xyz_mm", "last_step_rpy"), _eval_vec(enc_deg, enc_valid, "last_enc_xyz_mm", "last_enc_rpy")
    for idx, k in enumerate(goc_row_keys):
        unit = " mm" if k in ("x", "y", "z") else "°"
        for vmap, vals in ((app.goc_step_vars, s_vals), (app.goc_enc_vars, e_vals)):
            if (sv := vmap.get(k)) is not None and sv.get() != (txt := f"{vals[idx]:+.2f}{unit}" if vals is not None else "--"): sv.set(txt)
    q_lo, q_hi = rg._tsr.Q_MIN_DO, rg._tsr.Q_MAX_DO
    cache = app._goc_cell_style_cache = app._goc_cell_style_cache if isinstance(getattr(app, "_goc_cell_style_cache", None), dict) else {}
    c_warn, c_bad = (_hmi.ISA_WARN_SOFT, _hmi.ISA_WARN_AMBER), (_hmi.ISA_WARN_AMBER, "#ffffff")
    for col_tag, lmap, vals, c_ok in (("s", getattr(app, "lbl_goc_step", None), s_vals, (_hmi.ISA_BG_WINDOW, _hmi.ISA_TEXT_PRIMARY)), ("e", getattr(app, "lbl_goc_enc", None), e_vals, (_hmi.ISA_BG_SURFACE, _hmi.ISA_TEXT_PRIMARY))):
        if not isinstance(lmap, dict): continue
        for j in range(6):
            if (lbl := lmap.get(goc_row_keys[j])) is None: continue
            qv = float(vals[j]) if vals is not None else None
            mg = min(qv - float(q_lo[j]), float(q_hi[j]) - qv) if qv is not None else 999.0
            st_c = c_ok if qv is None else (c_bad if (mg < 3.0 or (j == 4 and abs(qv) < 3.0)) else (c_warn if (mg < 10.0 or (j == 4 and abs(qv) < 8.0)) else c_ok))
            if cache.get((col_tag, j)) != st_c:
                cache[(col_tag, j)] = st_c
                _try_cfg(lbl, bg=st_c[0], fg=st_c[1])
    q5_min = min((abs(float(v[4])) for v in (s_vals, e_vals) if v is not None and math.isfinite(float(v[4]))), default=90.0)
    if (s_lbl := getattr(app, "lbl_singularity_hud", None)) is not None and (s_var := getattr(app, "singularity_hud_var", None)) is not None:
        s_txt = f"⚠ Kỳ dị |q5|={q5_min:.1f}°" if q5_min < 8.0 else ""
        with suppress(Exception):
            if s_var.get() != s_txt: s_var.set(s_txt)
        if q5_min < 8.0 and cache.get("sing") != (sc_hud := (c_bad if q5_min < 3.0 else c_warn)):
            cache["sing"] = sc_hud
            _try_cfg(s_lbl, bg=sc_hud[0], fg=sc_hud[1])
        _pack_vis(s_lbl, q5_min < 8.0, side="right", padx=(2, 2))
def app_apply_base_pad_and_d6(app, rg, base_pad_mm=None, d6_mm=None):
    tsr_mod, fk_fn = rg._tsr, rg._compute_fk_xyz_rpy_deg
    pad_val, d6_val = (app._last_valid_base_pad_mm if base_pad_mm is None else float(base_pad_mm)), (app._active_d6_mm() if d6_mm is None else float(d6_mm))
    with (getattr(tsr_mod, "DH_GEOMETRY_LOCK", None) or suppress()): tsr_mod.set_base_pad_and_d6_mm(base_pad_mm=pad_val, d6_mm=d6_val)
    app._planned_fk_cache = None
    if hist_live := getattr(app, "_live_chart_history", None):
        with suppress(Exception):
            if (not isinstance(hist_live, list)) and callable(getattr(hist_live, "to_arrays", None)) and getattr(hist_live, "_xyz_step", None) is not None and getattr(fk_fn, "__name__", "") == "_compute_fk_xyz_rpy_deg":
                import numpy as np
                from modules import dh_thuan as _dh, plot_data as _pd
                arrs, dd6, s, e = hist_live.to_arrays(copy=True), d6_val - float(_dh._D6_VAL), hist_live._head, hist_live._head + hist_live._count
                for qk, xa, ra, ua, pra, pua, hpa in (("q_step", "_xyz_step", "_rpy_step", "_rpy_step_unw", "_prev_rs", "_prev_rs_u", "_has_rs"), ("q_enc", "_xyz_enc", "_rpy_enc", "_rpy_enc_unw", "_prev_re", "_prev_re_u", "_has_re")):
                    q_deg = arrs[qk]
                    fin, xyz, rpy = np.all(np.isfinite(q_deg), axis=1), np.full((len(q_deg), 3), np.nan, dtype=np.float64), np.full((len(q_deg), 3), np.nan, dtype=np.float64)
                    if np.any(fin):
                        r_b, p_b = _dh.fk_tcp_batch(np.radians(q_deg[fin]), return_rot=True)
                        xyz[fin], rpy[fin] = ((p_b + dd6 * r_b[:, :, 2]) if abs(dd6) > 1e-12 else p_b), _pd._R_batch_to_unwrapped_rpy_deg(r_b)
                    getattr(hist_live, xa)[s:e], getattr(hist_live, ra)[s:e], getattr(hist_live, ua)[s:e] = xyz, rpy, rpy
                    if len(rpy):
                        pr, pu, hp = getattr(hist_live, pra), getattr(hist_live, pua), getattr(hist_live, hpa)
                        for c in range(3):
                            hp[c] = math.isfinite(v := float(rpy[-1, c]))
                            if hp[c]: pr[c] = pu[c] = v
                for m_c in (hist_live._qty_cache, hist_live._qt_map, hist_live._drv_map, hist_live._mm_map): m_c.clear()
                hist_live._qty_cache_rev, hist_live._err_seq0, hist_live._err_seq1, hist_live._rev, hist_live._write_seq = -1, -1, -1, hist_live._rev + 1, hist_live._write_seq + 1
            else:
                prev_s, prev_e, rows = None, None, []
                for it in list(hist_live):
                    xs, prev_s = _call_fk_with_prev(fk_fn, it[1], d6_val, prev_s)
                    xe, prev_e = _call_fk_with_prev(fk_fn, it[2], d6_val, prev_e)
                    rows.append((it[0], it[1], it[2], xs, prev_s, xe, prev_e))
                if isinstance(hist_live, list): hist_live[:] = rows
                else:
                    hist_live.clear()
                    push_fn = getattr(hist_live, "push", None)
                    for r_i in rows: push_fn(*r_i) if callable(push_fn) else hist_live.append(r_i)
    if isinstance(st_c := getattr(app, "_charts_state", None), dict):
        st_c["plan_cache"] = st_c["last_sig"] = None
        if getattr(app, "_charts_win", None) is not None:
            if callable(inv_fn := st_c.get("invalidate_blit")): inv_fn()
            with suppress(Exception): app._render_charts_window(force=True)
def format_operator_error_vi(exc, context = ""):
    raw = str(exc or "").strip()
    low, ctx, exc_low = raw.lower(), str(context or "").strip(), type(exc).__name__.lower()
    is_com = any(k in ctx.lower() for k in ("com", "cổng", "uart", "kết nối", "quét"))
    for cond, msg in (
        (isinstance(exc, PermissionError) or any(t in low for t in ("permissionerror", "access is denied", "permission denied", "errno 13")), "Cổng COM đang bận hoặc bị phần mềm khác chiếm giữ (hãy đóng CubeIDE/Serial Monitor/cửa sổ nạp rồi thử lại)" if is_com else "Không có quyền truy cập hoặc tệp đang được mở bởi phần mềm khác (hãy đóng Excel/ứng dụng đang mở tệp rồi thử lại)"),
        (isinstance(exc, FileNotFoundError) or any(t in low for t in ("filenotfounderror", "no such file", "cannot find the file", "cannot find the path", "the system cannot find", "errno 2")), "Không tìm thấy cổng COM đã chọn (kiểm tra dây USB/ST-Link rồi bấm Quét lại)" if is_com else "Không tìm thấy tệp hoặc đường dẫn đã chọn (hãy kiểm tra lại vị trí tệp)"),
        (isinstance(exc, IsADirectoryError), "Đường dẫn đã chọn là thư mục, không phải tệp hợp lệ"),
        (isinstance(exc, TimeoutError) or "timed out" in low or "timeout" in low, "Hết thời gian chờ phản hồi từ thiết bị/tệp — kiểm tra kết nối rồi thử lại"),
        (isinstance(exc, UnicodeDecodeError), "Tệp không đúng bảng mã UTF-8/CSV hợp lệ — hãy lưu lại dưới dạng .xlsx hoặc CSV UTF-8"),
        ("badzipfile" in exc_low or "not a zip file" in low or "bad zip file" in low, "Tệp Excel bị hỏng hoặc không đúng định dạng .xlsx/.xlsm"),
    ):
        if cond: return msg
    if isinstance(exc, ValueError):
        if any(t in low for t in ("could not convert string to float", "invalid literal for", "cannot convert")): return "Giá trị nhập không phải số hợp lệ — vui lòng chỉ nhập chữ số (dùng dấu '.' cho số thập phân)"
        if any(ord(ch) > 127 for ch in raw) and not any(t in low for t in ("could not convert", "invalid literal", "not enough values", "too many values", "cannot reshape", "operands could not")): return raw
        return f"Dữ liệu không hợp lệ{f' khi {ctx}' if ctx else ''} — vui lòng kiểm tra lại giá trị nhập"
    if isinstance(exc, OSError) or "serial" in exc_low:
        return ("Kết nối cổng COM bị gián đoạn (kiểm tra dây cáp USB và nguồn STM32 rồi kết nối lại)" if any(t in low for t in ("semaphore", "clearcommerror", "write", "device")) else "Không mở được cổng COM — kiểm tra dây cáp USB, chọn đúng cổng và đóng các phần mềm đang dùng cổng") if (is_com or "could not open port" in low or "serial" in exc_low) else "Lỗi đọc/ghi tệp hoặc thiết bị hệ thống — kiểm tra quyền truy cập và đường dẫn rồi thử lại"
    return raw if (any(ord(ch) > 127 for ch in raw) and "traceback" not in low and "error(" not in low) else (f"Thao tác {ctx} không thành công — kiểm tra lại dữ liệu/kết nối rồi thử lại" if ctx else "Thao tác không thành công — kiểm tra lại dữ liệu/kết nối rồi thử lại")
def parse_disconnect_pose_payload(payload, scales, enc_origin, enc_scales, proto_mod, *, enc_cpr = None):
    if callable(parse_fn := getattr(proto_mod, "decode_disconnect_pose_payload", None) or getattr(proto_mod, "parse_disconnect_pose", None)):
        res, used_cpr = None, False
        for kw, has_cpr in ((({"scales": scales, "origin_deg": enc_origin, "enc_cpr": enc_cpr}, True),) if enc_cpr is not None else ()) + (({"scales": scales, "origin_deg": enc_origin}, False), ({"scales": scales}, False)):
            try:
                res, used_cpr = parse_fn(payload, **kw), has_cpr
                break
            except TypeError: continue
            except ValueError: break
        if isinstance(res, dict):
            if not res.get("valid", True): return None
            step_raw = tuple(int(x) for x in (res.get("steps") if res.get("steps") is not None else (res.get("step_raw") or res.get("commanded") or (0,) * 6)))
            enc_raw = tuple(int(x) for x in (res.get("enc") if res.get("enc") is not None else (res.get("enc_raw") or res.get("encoder") or (0,) * 6)))
            step_deg = tuple(float(step_raw[i]) / float(scales[i]) for i in range(6)) if res.get("step_deg") is None else tuple(float(x) for x in res["step_deg"])
            enc_deg = tuple(float(x) for x in res["enc_deg"]) if (used_cpr and res.get("enc_deg") is not None) else tuple(float(enc_origin[i]) + float(enc_raw[i]) / float(enc_scales[i]) for i in range(6))
            return {"valid": True, "steps": step_raw, "enc": enc_raw, "step_raw": step_raw, "enc_raw": enc_raw, "step_deg": step_deg, "enc_deg": enc_deg}
    raw, n = bytes(payload or b""), len(payload or b"")
    off = 1 if ((n == 49 or n >= 50) and raw[0]) else (5 if (n == 53 and raw[4]) else (0 if n == 48 else -1))
    if off < 0: return None
    vals = struct.unpack("<6i6i", raw[off : off + 48])
    step_raw, enc_raw = tuple(int(x) for x in vals[:6]), tuple(int(x) for x in vals[6:12])
    return {"valid": True, "step_raw": step_raw, "enc_raw": enc_raw, "step_deg": tuple(float(step_raw[i]) / float(scales[i]) for i in range(6)), "enc_deg": tuple(float(enc_origin[i]) + float(enc_raw[i]) / float(enc_scales[i]) for i in range(6))}
def _dh_controls_busy(app):
    return bool(app._is_motion_busy() or getattr(app, "_bg_job_active", False) or _BG_COMPUTE_LOCK.locked())
def _commit_dh_geometry(app, base_pad_mm, d6_mm, log_msg):
    app._apply_base_pad_and_d6(base_pad_mm=base_pad_mm, d6_mm=d6_mm)
    _clear_traj_results(app, clear_info=True)
    app._last_computed_use_pvt = None
    app._update_goc_table_ui()
    app._log(log_msg, "CẤU HÌNH")
    return True
def app_on_base_pad_changed(app, tsr_mod, fmt_d6_fn):
    prev_s = "0.0" if abs(app._last_valid_base_pad_mm) < 1e-12 else fmt_d6_fn(app._last_valid_base_pad_mm)
    if _dh_controls_busy(app):
        app.base_pad_mm_var.set(prev_s)
        return _fail(app, f"Không thể đổi độ cao Lót đế (mm) khi robot đang chạy/tính quỹ đạo — giữ nguyên {prev_s} mm", "CẤU HÌNH")
    raw_val = str(app.base_pad_mm_var.get() or "").strip().replace(",", ".")
    try:
        if not (math.isfinite(pad_val := float(raw_val)) and 0.0 <= pad_val <= 200.0): raise ValueError
    except ValueError:
        app.base_pad_mm_var.set(prev_s)
        return _fail(app, f"Độ cao Lót đế (mm) không hợp lệ ({raw_val!r}; cần số thực trong [0, 200]) — khôi phục {prev_s} mm", "CẤU HÌNH")
    app._last_valid_base_pad_mm, disp = pad_val, ("0.0" if abs(pad_val) < 1e-12 else fmt_d6_fn(pad_val))
    if app.base_pad_mm_var.get().strip() != disp: app.base_pad_mm_var.set(disp)
    return _commit_dh_geometry(app, pad_val, app._active_d6_mm(), f"Đã đặt Lót đế = {disp} mm -> d1 = {fmt_d6_fn(float(tsr_mod.D_MM[0]))} mm (đã xóa bộ đệm quỹ đạo cũ, hãy TÍNH lại)")
def app_toggle_edit_d6(app):
    if _dh_controls_busy(app): return _fail(app, "Không thể sửa độ dài Đầu bút d6 khi robot đang chạy hoặc đang tính quỹ đạo", "CẤU HÌNH")
    cmb, unlocking = getattr(app, "cmb_dh_d6", None), (not app._d6_edit_unlocked)
    if not unlocking: app._on_dh_d6_changed()
    app._d6_edit_unlocked = unlocking
    _try_cfg(cmb, state="normal" if unlocking else "readonly")
    if cmb is not None and unlocking:
        with suppress(Exception):
            cmb.focus_set()
            cmb.selection_range(0, tk.END)
            cmb.icursor(tk.END)
    _try_cfg(getattr(app, "btn_edit_d6", None), text="Khóa d6" if unlocking else "Sửa d6")
    return _log_ok(app, "Đã mở khóa ô Đầu bút d6 — gõ số mm mới rồi nhấn Enter (không lưu ra đĩa)" if unlocking else f"Đã khóa ô Đầu bút d6 tại {app.dh_profile_var.get()}", "CẤU HÌNH", unlocking)
def app_on_dh_d6_changed(app, tsr_mod, def_d6_fn, fmt_d6_fn):
    d6_file = def_d6_fn()
    prev = getattr(app, "_last_valid_dh_profile", getattr(app, "_default_dh_label", f"Mặc định {fmt_d6_fn(d6_file)} mm"))
    if _dh_controls_busy(app):
        if prev: app.dh_profile_var.set(prev)
        return _fail(app, "Không thể đổi Đầu bút d6 khi robot đang chạy hoặc đang tính quỹ đạo — đã khôi phục giá trị cũ", "CẤU HÌNH")
    raw_val = str(app.dh_profile_var.get() or "").strip()
    low = raw_val.lower()
    def _commit_d6(d6_val, log_msg, disp = None):
        if disp is not None: app.dh_profile_var.set(disp)
        app._last_valid_dh_profile = raw_val if disp is None else disp
        return _commit_dh_geometry(app, app._last_valid_base_pad_mm, d6_val, log_msg)
    for cond, d6_v, msg in ((low.startswith(("mặc định", "mac dinh")) or low == "file_default", d6_file, f"Đã chọn Đầu bút d6 mặc định theo file ({fmt_d6_fn(float(d6_file))} mm)"), (any(t in low for t in ("chuẩn", "chuan", "mặt bích")) or low == "standard_136", 136.0, f"Đã chọn cấu hình Đầu bút d6: {raw_val}"), (any(t in low for t in ("cad", "solidworks", "lqr")), d6_file, f"Đã chọn cấu hình Đầu bút d6: {raw_val}"),):
        if cond: return _commit_d6(d6_v, msg)
    if m := re.fullmatch(r"([+-]?\d+(?:[.,]\d+)?)\s*(?:mm)?", raw_val, flags=re.I):
        with suppress(ValueError):
            if math.isfinite(d6_num := float(m.group(1).replace(",", "."))) and 0.0 < d6_num <= 600.0: return _commit_d6(d6_num, f"Đã đặt độ dài Đầu bút d6 = {fmt_d6_fn(d6_num)} mm (tạm thời, không lưu ra đĩa)", disp=f"{fmt_d6_fn(d6_num)} mm")
    app.dh_profile_var.set(prev)
    return _fail(app, f"Độ dài Đầu bút d6 không hợp lệ ({raw_val!r}; cần chọn danh sách hoặc nhập số mm trong (0, 600]) — khôi phục {prev!r}", "CẤU HÌNH")
def app_get_advanced_ui_config(app, vib_flag_notch, lqr_flag_notch):
    vib_p, lqr_p = app.get_vib_config_params(), app.get_lqr_config_params()
    vib_fl, lqr_fl = int(vib_p["flags"]), int(lqr_p["flags"])
    raw_sh = str(app.shaper_mode_var.get() or "")
    up_sh = raw_sh.upper()
    if (not app.use_zvd_var.get()) or raw_sh == "Tắt" or up_sh.startswith("0:"):
        shaper_code = "OFF"
    else:
        shaper_code = next((code for toks, code in ((("2-MODE", "2MODE"), "2-MODE"), (("NOTCH",), "NOTCH"), (("EI",), "EI"), (("ZVD",), "ZVD"), (("ZV",), "ZV")) if any(t in up_sh for t in toks)), "2-MODE")
    fn1_val = 16.60 if "16.6" in raw_sh else float(vib_p["fn1_hz"])
    base_pad_mm = app._parse_float_safe(app.base_pad_mm_var.get(), float(app._last_valid_base_pad_mm), 0.0, 200.0)
    dd_vars = getattr(app, "driver_delay_vars", None) or ()
    driver_delay_ms = tuple(app._parse_float_safe(dd_vars[i].get(), 0.0, -100.0, 100.0) for i in range(6)) if len(dd_vars) >= 6 else (0.0,) * 6
    mcu_notch = int(vib_p["shaper_mode"]) > 0 and bool(vib_fl & vib_flag_notch) and (int(lqr_p["mode"]) == 4 or int(lqr_p["mode"]) == 0 or bool(lqr_fl & lqr_flag_notch) or shaper_code == "NOTCH")
    raw_cfg = {
        "ppr": app.motor_ppr_var.get() or 4000, "k6_ppr": app.k6_ppr_var.get(),
        "pen_delay_mm": app._parse_float_safe(app.brush_lag_var.get(), 0.0, 0.0, 6.0),
        "driver_delay_ms": driver_delay_ms,
        "use_pvt_0x26": bool(app.use_pvt_var.get()), "merge_pvt": bool(app.use_adaptive_pvt_var.get()), "precompute_q46_0x2a": bool(app.use_host_q46_var.get()),
        "pvt_period_mode": app.pvt_dt_var.get(), "input_shaper": shaper_code, "shaper_mode": shaper_code,
        "shaper_fn1_hz": fn1_val, "shaper_zeta1": float(vib_p["zeta1"]), "shaper_fn2_hz": float(vib_p["fn2_hz"]), "shaper_zeta2": float(vib_p["zeta2"]), "notch_q": float(vib_p["notch_q"]),
        "notch_enable": (not mcu_notch) and ((bool(vib_fl & vib_flag_notch) and shaper_code != "OFF") or shaper_code == "NOTCH"),
        "lqr_mode": int(lqr_p["mode"]), "lqr_flags": lqr_fl, "lqr_gain_scale": float(lqr_p["gain_scale"]), "lqr_axis_kp_scale": tuple(float(m) / 1000.0 for m in lqr_p["axis_kp_milli"]),
        "corner_blend_g2_mm": app.corner_blend_var.get(), "compliance_comp": app.compliance_ff_var.get(),
        "pen_d6_mm": app._active_d6_mm(), "base_pad_mm": base_pad_mm, "topp_ra_45v": bool(app.use_toppra_var.get()),
    }
    with suppress(Exception):
        from modules import trajectory as _tr
        if callable(norm_fn := getattr(_tr, "normalize_advanced_ui_config", None)) and isinstance(res_cfg := norm_fn(raw_cfg), dict):
            res_cfg.setdefault("base_pad_mm", base_pad_mm)
            return res_cfg
    ppr_f = app._parse_float_safe(raw_cfg["ppr"], 4000.0, 1.0, 1e9)
    k6_raw = str(raw_cfg["k6_ppr"] or "").strip()
    k6_f = ppr_f if k6_raw in ("", "Theo chung") else app._parse_float_safe(k6_raw, ppr_f, 1.0, 1e9)
    raw_cfg.update(ppr=ppr_f, k6_ppr=(None if k6_raw in ("", "Theo chung") else k6_f), axis_pprs=(ppr_f,) * 5 + (k6_f,), shaper_mode=shaper_code, enable_zvd=(shaper_code != "OFF"))
    return raw_cfg
def app_apply_disconnect_pose_choice(app, rg, choice):
    home_cmd, clear_cmd = rg.HOME, rg.CLEAR_DISCONNECT_POSE
    key, stm_p, lap_p = str(choice).strip().lower(), app.stm32_disconnect_pose, app.laptop_disconnect_pose
    if key == "discard":
        if app._is_link_open(): app._send_packet(clear_cmd, b"")
        app._pending_home_clear_disconnect_pose = app._has_pending_disconnect_pose_clear = False
        app._clear_saved_disconnect_snapshots()
        app._close_disconnect_pose_dialog()
        return _log_ok(app, "Đã chọn Không lưu: xóa snapshot mất kết nối và chờ người dùng tự đặt góc mới", "CHẠY TAY")
    label_map = {"stm32_step": ("STM32 (Tính toán)", stm_p.get("step_deg") if isinstance(stm_p, dict) else None), "stm32_enc": ("STM32 (ENC)", stm_p.get("enc_deg") if isinstance(stm_p, dict) else None), "laptop_step": ("Laptop (Tính toán)", lap_p.get("step_deg") if isinstance(lap_p, dict) else None), "laptop_enc": ("Laptop (ENC)", lap_p.get("enc_deg") if isinstance(lap_p, dict) else None),}
    if key not in label_map or label_map[key][1] is None: return _fail(app, f"Bảng góc '{choice}' không có dữ liệu hợp lệ để áp dụng", "CHẠY TAY")
    src_label, raw_angles = label_map[key]
    try:
        selected_angles = app._parse_theta_entries(raw_angles)
    except ValueError as exc: return _fail(app, f"Góc trong bảng {src_label} vượt giới hạn an toàn: {exc}", "CHẠY TAY")
    q_fmt = ", ".join(f"{v:.4f}" for v in selected_angles)
    if app._is_link_open() and app.on and app.brake_released:
        if app.set_home_seq is not None: return _fail(app, "Đang chờ STM32 xác nhận lệnh HOME 24-byte trước đó — bỏ qua bấm lặp", "CHẠY TAY")
        _set_theta_entries(app, selected_angles, ".4f", dirty=False)
        origin_steps = _clamp_target_steps_in_limits(selected_angles, app.scales)
        app._prev_encoder_origin_before_home = app._encoder_origin_deg
        if (sq_h := app._send_packet(home_cmd, struct.pack("<6i", *origin_steps))) is None:
            app._prev_encoder_origin_before_home = None
            return _fail(app, f"Không gửi được lệnh HOME 24-byte cho bảng {src_label}; giữ nguyên snapshot", "CHẠY TAY")
        app.set_home_seq, app._pending_home_steps, app._pending_home_angles = int(sq_h), origin_steps, selected_angles
        app._pending_home_is_origin, app._pending_home_clear_disconnect_pose = False, True
        app._close_disconnect_pose_dialog()
        return _log_ok(app, f"Đã gửi HOME 24-byte từ bảng {src_label}: ({q_fmt})° (seq {sq_h}) — chờ STM32 ACK trước khi gửi 0x2E & xóa snapshot", "CHẠY TAY")
    _set_theta_entries(app, selected_angles, ".4f", dirty=True)
    if app._is_link_open():
        app._has_pending_disconnect_pose_clear = True
        msg = f"Đã nạp bảng {src_label}: ({q_fmt})° vào CHẠY TAY (giữ nguyên snapshot vì đang fail-safe) — bật EN1..6 → PHANH → ON rồi bấm LƯU GÓC để xác nhận"
    else:
        app._update_goc_table_ui(selected_angles, selected_angles)
        msg = f"Đã nạp bảng {src_label}: ({q_fmt})° vào CHẠY TAY (offline, giữ nguyên snapshot)"
    app._close_disconnect_pose_dialog()
    return _log_ok(app, msg, "CHẠY TAY")
def app_sync_control_buttons_ui(app, colors, *, force = False):
    clr_on, clr_off, clr_neu, clr_byp, clr_acc = colors["on"], colors["off"], colors["neu"], colors["byp"], colors["acc"]
    is_conn = bool(app.connected)
    is_online_on, is_br_open = bool(is_conn and app.on), bool(is_conn and app.brake_released)
    drv_st = tuple(bool(app.driver_states[i]) for i in range(6)) if len(app.driver_states) >= 6 else (False,) * 6
    all_en_on, any_en_on = bool(is_conn and all(drv_st)), bool(is_conn and any(drv_st))
    is_paused = bool(is_online_on and (app.paused or app.pausing))
    is_active_run = bool(is_online_on and (app.running or app.firmware_moving) and not is_paused)
    is_busy, bg_busy = bool(app._is_motion_busy()), bool(getattr(app, "_bg_job_active", False))
    pending_home_ch = bool(getattr(app, "_pending_home_after_clear_held", False) or getattr(app, "clear_held_seq", None) is not None)
    fault_i = int(app.faults or 0)
    has_blk, has_estop, has_enc_flt = bool(is_conn and _blocking_faults(app)), bool(is_conn and (fault_i & 0x40)), bool(is_conn and (fault_i & 0x80))
    fault_latched = bool(has_estop or has_enc_flt)
    can_set_home = bool(is_online_on and is_br_open and not is_busy and not has_blk)
    can_motion = bool(can_set_home and app.homed and not bg_busy)
    lqr_dirty, vib_dirty = bool(getattr(app, "_lqr_cfg_dirty", False)), bool(getattr(app, "_vib_cfg_dirty", False))
    sig = (is_conn, is_online_on, is_br_open, drv_st, is_paused, is_active_run, is_busy, bg_busy, pending_home_ch, has_blk, has_estop, has_enc_flt, bool(app.homed), str(app._active_motion_mode), bool(app.bypass_warnings), bool(getattr(app, "estop_bypass", False)), lqr_dirty, vib_dirty)
    if (not force) and getattr(app, "_ctrl_ui_last_sig", None) == sig: return
    app._ctrl_ui_last_sig = sig
    dis_fg, btn_set_home_ref = "#ffffff", getattr(app, "btn_set_home", None)
    btn_pause_ref, btn_resume_ref = getattr(app, "btn_pause", None), getattr(app, "btn_resume", None)
    merged_pause = (btn_pause_ref is not None) and (btn_resume_ref is None or btn_resume_ref is btn_pause_ref)
    for attr, bg_c, en_ok in (
        ("btn_on", clr_on if is_online_on else clr_off, is_conn and (is_online_on or (is_br_open and not fault_latched))),
        ("btn_brake", clr_on if is_br_open else clr_off, is_conn and ((not is_active_run) if is_br_open else (all_en_on and not is_busy and not fault_latched))),
        ("btn_set_home", clr_on if (is_conn and app.homed) else (clr_neu if is_online_on else clr_off), can_set_home),
        ("btn_run_qd", clr_on if (is_active_run and app._active_motion_mode == "trajectory") else (clr_neu if is_online_on else clr_off), can_motion),
        ("btn_pause", (clr_acc if is_paused else (clr_byp if is_active_run else clr_off)) if merged_pause else (clr_byp if is_active_run else clr_off), (is_paused or is_active_run) if merged_pause else is_active_run),
        ("btn_resume", clr_acc if is_paused else clr_off, is_paused),
        ("btn_home", clr_on if (is_active_run and app._active_motion_mode == "home") else (clr_neu if is_online_on else clr_off), is_online_on and is_br_open and app.homed and not is_active_run and not has_blk and not pending_home_ch and not bg_busy),
        ("btn_bypass", clr_byp if app.bypass_warnings else clr_off, is_conn and not is_busy),
        ("btn_estop_bypass", colors.get("ebyp", "#c2410c") if getattr(app, "estop_bypass", False) else clr_off, is_conn and (bool(getattr(app, "estop_bypass", False)) or not is_busy)),
    ):
        if attr == "btn_resume" and merged_pause: continue
        if (btn := getattr(app, attr, None)) is not None and not (attr == "btn_home" and btn is btn_set_home_ref):
            extra = {"text": "BỎ E-STOP"} if attr == "btn_estop_bypass" else ({"text": "TIẾP TỤC" if is_paused else "TẠM DỪNG"} if (attr == "btn_pause" and merged_pause) else {})
            _try_cfg(btn, bg=bg_c, fg="white", disabledforeground=dis_fg, state="normal" if en_ok else "disabled", **extra)
    b_es_clr, lbl_fl = getattr(app, "btn_reset_estop", None), getattr(app, "lbl_fault_latch_badge", None)
    if fault_latched:
        _try_cfg(b_es_clr, text=("Xóa chốt E-STOP" if has_estop else "Xóa lỗi Encoder"), state="normal" if (not is_busy and (not has_estop or (not is_online_on and not is_br_open))) else "disabled")
        _try_cfg(lbl_fl, text=("⚠ E-STOP+ENC" if (has_estop and has_enc_flt) else ("⚠ E-STOP" if has_estop else "⚠ LỖI ENC")))
    _pack_vis(b_es_clr, fault_latched, side="right", padx=(4, 2))
    _pack_vis(lbl_fl, fault_latched, side="right", padx=(4, 2))
    if (b_sl := getattr(app, "btn_clear_soft_limits", None)) is not None: _try_cfg(b_sl, state="normal" if (is_conn and not is_busy) else "disabled")
    if (b_ena := getattr(app, "btn_en_all", None)) is not None:
        _try_cfg(b_ena, text="TẮT EN" if all_en_on else "EN ALL", bg=clr_on if all_en_on else (clr_byp if any_en_on else clr_off), fg="white", disabledforeground=dis_fg, state="normal" if (is_conn and not is_busy and not (all_en_on and (is_br_open or is_online_on))) else "disabled")
    for idx, b_en in enumerate(getattr(app, "btn_en", ())):
        is_en = bool(is_conn and drv_st[idx])
        _try_cfg(b_en, bg=clr_on if is_en else clr_off, fg="white", disabledforeground=dis_fg, state="normal" if (is_conn and not is_busy and not (is_en and (is_br_open or is_online_on))) else "disabled")
    can_edit_traj = bool(not is_busy and not bg_busy)
    for attr_nm, en_flag in (("btn_save_angle", can_set_home), ("btn_run", can_motion), ("btn_lqr_read", is_conn), ("btn_vib_read", is_conn), ("btn_lqr_send", True), ("btn_vib_send", True), ("btn_clear", not is_busy), *((a, can_edit_traj) for a in ("btn_import", "btn_check", "btn_compute", "btn_quick_compose", "btn_load_sample", "btn_refresh_samples"))):
        _try_cfg(getattr(app, attr_nm, None), state="normal" if en_flag else "disabled")
    _try_cfg(getattr(app, "btn_lqr_send", None), text=("Lưu cấu hình" if not is_conn else ("Gửi STM32 *" if lqr_dirty else "Gửi STM32")))
    _try_cfg(getattr(app, "btn_vib_send", None), text=("Lưu cấu hình" if not is_conn else ("Gửi STM32 *" if vib_dirty else "Gửi STM32")))
    _try_cfg(getattr(app, "cmb_test_samples", None), state="readonly" if can_edit_traj else "disabled")
    jog_st = "normal" if can_motion else "disabled"
    for b_j in tuple(getattr(app, "btn_minus", ())) + tuple(getattr(app, "btn_plus", ())) + tuple(getattr(app, "cart_jog_buttons", {}).values()): _try_cfg(b_j, state=jog_st)
def app_scan_ports(app, rg, silent = False):
    try:
        scan = scan_classified_com_ports(comports_fn=rg._get_list_ports_module().comports)
    except Exception as exc:
        return _fail(app, f"Không quét được cổng COM: {_fmt_err_vi(app, exc, 'quét cổng COM')}", "KẾT NỐI", []) if not silent else []
    labels, meta_by_dev = list(scan["labels"]), dict(scan["meta_by_dev"])
    app._port_meta_by_dev, app.cmb_port["values"] = meta_by_dev, labels
    last_dev, dropped_dev, cur_dev = extract_com_device(_load_last_connected_port(app)), extract_com_device(getattr(app, "_dropped_com_port", "")), extract_com_device(app.port_var.get().strip())
    hint_note = ""
    if cur_dev and cur_dev in meta_by_dev: app.port_var.set(meta_by_dev[cur_dev]["label"])
    elif dropped_dev and dropped_dev in meta_by_dev:
        app.port_var.set(meta_by_dev[dropped_dev]["label"])
        hint_note = f" · Gợi ý cổng vừa mất kết nối: {meta_by_dev[dropped_dev]['label']} (không tự ON/nhả phanh)"
    elif scan["has_usb_cdc"]:
        pick_lbl = meta_by_dev[last_dev]["label"] if (last_dev and last_dev in meta_by_dev and meta_by_dev[last_dev]["is_usb_cdc"]) else (scan["preferred_label"] or labels[0])
        app.port_var.set(pick_lbl)
        hint_note = f" · Ưu tiên cổng USB-C STM32: {pick_lbl}"
    elif last_dev and last_dev in meta_by_dev:
        app.port_var.set(meta_by_dev[last_dev]["label"])
        hint_note = f" · Gợi ý cổng gần nhất: {meta_by_dev[last_dev]['label']} (đã chọn sẵn — không tự ON/nhả phanh)"
    elif labels:
        app.port_var.set(scan["preferred_label"] or labels[0])
        hint_note = f" · Cổng cũ ({last_dev}) chưa cắm lại" if last_dev else ""
    elif last_dev: hint_note = f" (gợi ý cổng cũ: {last_dev})"
    sync_baud_entry_for_port(app, rg)
    if not getattr(app, "connected", False) and callable(getattr(app, "_update_hw_status_line", None)):
        with suppress(Exception): app._update_hw_status_line(None)
    if not silent: app._log((f"Đã quét {len(labels)} cổng COM: {', '.join(labels)}" if labels else "Không tìm thấy cổng COM nào đang cắm") + hint_note, "KẾT NỐI")
    return labels
def app_import_trajectory(app, file_path = None, *, sync = None, on_done=None):
    if app._is_motion_busy(): return _fail(app, "Không thể NHẬP quỹ đạo mới khi robot đang chạy hoặc đang tạm dừng", "QUỸ ĐẠO")
    if file_path is None:
        from tkinter import filedialog
        dlg_kw = {"parent": app.root, "title": "Chọn file Excel / CSV quỹ đạo D2", "filetypes": [("Excel / CSV", "*.xlsx *.xlsm *.csv"), ("Tất cả tệp", "*.*")]}
        if callable(d_fn := getattr(app, "_du_lieu_test_dir", None)) and (init_dir := d_fn()) and os.path.isdir(init_dir): dlg_kw["initialdir"] = init_dir
        if not (file_path := filedialog.askopenfilename(**dlg_kw)): return False
    if not os.path.isfile(file_path): return _fail(app, f"Không tìm thấy file quỹ đạo: {file_path}", "QUỸ ĐẠO")
    abs_fp, load_fn = os.path.abspath(file_path), app._load_raw_d2_file
    return _run_load_and_validate_d2(app, label=f"Đang nhập {os.path.basename(abs_fp)}", tag="QUỸ ĐẠO", load_fn=lambda: load_fn(abs_fp), path_val=abs_fp, log_loaded_fn=lambda r: f"Đã nhập quỹ đạo '{os.path.basename(abs_fp)}' ({len(r['input_P'])} điểm gốc D2)", err_prefix="Lỗi đọc file quỹ đạo", err_ctx="đọc tệp quỹ đạo", sync=sync, on_done=on_done, clear_info=True,)
_PENDING_SEQ_TTL_S = 1.5
def _get_pending_map(app, attr, now_s):
    if not isinstance(mp := getattr(app, attr, None), dict):
        mp = {}
        setattr(app, attr, mp)
    for k in [k for k, v in mp.items() if (now_s - float(v[-1])) > _PENDING_SEQ_TTL_S]: mp.pop(k, None)
    return mp
def _sync_pending_legacy(app, now_s):
    br_mp, on_mp, dr_mp = (_get_pending_map(app, a, now_s) for a in ("_brake_pending_by_seq", "_on_pending_by_seq", "_driver_pending_by_seq"))
    for mp, tr_a, lg_a, fmt_v in ((br_mp, "_brake_pending_tracked", "brake_pending", lambda sq, v: (int(sq), bool(v[0]))), (on_mp, "_on_pending_tracked", "on_pending", lambda sq, v: (int(sq), bool(v[0]), bool(v[1]))), (dr_mp, "_driver_pending_tracked", "driver_pending", lambda sq, v: (int(sq), list(v[0]))),):
        if mp:
            sq, val = next(reversed(mp.items()))
            setattr(app, lg_a, fmt_v(sq, val))
            if lg_a == "on_pending": app.on_pending_seq = int(sq)
        elif getattr(app, tr_a, False):
            setattr(app, lg_a, None)
            setattr(app, tr_a, False)
            if lg_a == "on_pending": app.on_pending_seq = None
    return br_mp, on_mp, dr_mp
def _clear_pending_home(app, *, clear_sent_ts = False):
    app._pending_home_after_clear_held = app._pending_home_clear_acked = False
    app._pending_home_args = None
    if clear_sent_ts: app._clear_held_sent_ts = 0.0
def _clear_home_origin_pending(app, *, restore_origin = False):
    prev_org = getattr(app, "_prev_encoder_origin_before_home", None)
    app.set_home_seq = app._pending_home_steps = app._pending_home_angles = app._prev_encoder_origin_before_home = None
    app._pending_home_is_origin = app._pending_home_clear_disconnect_pose = False
    if restore_origin and prev_org is not None: app._encoder_origin_deg = prev_org
def _cancel_for_safe_off(app, now_s):
    app._clear_motion_and_pause_state()
    app._pause_cleared_until = now_s + 0.6
def _track_pending_cmd(app, map_attr, tracked_attr, legacy_attr, seq, map_val, legacy_val, now_s):
    _get_pending_map(app, map_attr, now_s)[int(seq)] = map_val
    setattr(app, tracked_attr, True)
    setattr(app, legacy_attr, legacy_val)
def app_toggle_brake(app, brake_cmd, release = None):
    if not app._is_link_open():
        app.brake_released = False
        return _sync_ret(app, "Chưa kết nối COM: giữ PHANH ở trạng thái KHÓA an toàn (PB14 fail-safe)", "PHANH PB14")
    if not (app.paused or app.pausing) and (app.running or app.firmware_moving or app.queue_estimate > 0): return _fail(app, "Chặn đóng/nhả PHANH khi đang phát xung chuyển động", "PHANH PB14")
    now_s, requested = time.monotonic(), ((not app.brake_released) if release is None else bool(release))
    br_mp = _get_pending_map(app, "_brake_pending_by_seq", now_s)
    if requested:
        if any(bool(v[0]) for v in br_mp.values()): return _fail(app, "Đang chờ STM32 xác nhận lệnh MỞ PHANH PB14 trước đó — bỏ qua bấm lặp", "PHANH PB14")
        if not (len(app.driver_states) == 6 and all(app.driver_states)):
            off_axes = [f"EN{i + 1}" for i in range(6) if i >= len(app.driver_states) or not app.driver_states[i]]
            app.brake_released, app._brake_released_acked_at = False, None
            return _sync_ret(app, f"CHẶN MỞ PHANH PB14: Phải bật đủ 6 driver EN1..EN6 trước khi nhả phanh để giữ tải trọng lực (đang tắt: {', '.join(off_axes)})!", "AN TOÀN")
        if (ena_ts := getattr(app, "_ena_all_acked_at", None)) is not None and (elapsed_ms := (now_s - float(ena_ts)) * 1000.0) < float(app.BRAKE_PRELOAD_MS):
            app.brake_released, app._brake_released_acked_at = False, None
            return _sync_ret(app, f"CẢNH BÁO CHẶN MỞ PHANH PB14: Đang nạp từ thông giữ tải 6 driver EN (còn {max(1, int(math.ceil(float(app.BRAKE_PRELOAD_MS) - elapsed_ms)))} ms / {int(app.BRAKE_PRELOAD_MS)} ms — LQR_BRAKE_PRELOAD_MS)!", "AN TOÀN")
    else:
        _cancel_for_safe_off(app, now_s)
        if app.on:
            app.on, app.on_pending_seq, app.on_pending = False, None, None
            _get_pending_map(app, "_on_pending_by_seq", now_s).clear()
    prev_br = bool(app.brake_released)
    if (seq := app._send_packet(brake_cmd, b"\x01" if requested else b"\x00")) is None:
        app._sync_control_buttons_ui()
        return False
    app.brake_released = requested
    _track_pending_cmd(app, "_brake_pending_by_seq", "_brake_pending_tracked", "brake_pending", seq, (bool(requested), now_s), (int(seq), requested), now_s)
    _update_ts_flag(app, "_brake_released_acked_at", prev_br, requested)
    return _sync_ret(app, f"Đã gửi lệnh {'MỞ' if requested else 'KHÓA'} PHANH PB14 (seq {seq})", "PHANH PB14", True)
def app_clear_estop_latch(app, clear_held_cmd):
    flt_i = int(app.faults or 0)
    has_estop, only_enc = bool(flt_i & 0x40), bool((flt_i & 0x80) and not (flt_i & 0x40))
    if not _check_guards(app, "AN TOÀN", ((not app._is_link_open(), "Chưa kết nối COM: không gửi lệnh xóa chốt lỗi"), (app.clear_held_seq is not None, "Đang chờ STM32 xác nhận lệnh CLEAR_HELD trước đó — bỏ qua bấm lặp"), (app._is_motion_busy(), "Chặn xóa chốt lỗi khi robot đang chuyển động/tạm dừng"), (bool(has_estop and (app.on or app.brake_released)), "Hãy tắt ON và khóa PHANH PB14 trước khi xóa chốt E-STOP"))): return False
    if (seq := app._send_packet(clear_held_cmd, b"")) is None: return False
    app.clear_held_seq, app._clear_held_for_estop, app._clear_held_sent_ts = int(seq), True, time.monotonic()
    msg = f"Đã gửi CLEAR_HELD xóa lỗi Encoder (giữ nguyên EN1..6, PHANH, ON) (seq {seq}) — chờ STM32 ACK để chạy tiếp" if only_enc else f"Đã gửi CLEAR_HELD (seq {seq}) xóa chốt E-STOP (sau khi xoay nhả nút nấm PC0) — chờ STM32 ACK rồi bật EN1..6 → PHANH → ON"
    return _sync_ret(app, msg, "AN TOÀN", True)
def app_toggle_on(app, arm_cmd, clear_held_cmd = None):
    if not app._is_link_open():
        app.on = False
        app._clear_motion_and_pause_state()
        return _sync_ret(app, "Chưa kết nối COM: không gửi lệnh ON", "ĐIỀU KHIỂN")
    now_s, requested, prev_on = time.monotonic(), not app.on, bool(app.on)
    on_mp = _get_pending_map(app, "_on_pending_by_seq", now_s)
    if requested:
        if any(bool(v[0]) for v in on_mp.values()): return _fail(app, "Đang chờ STM32 xác nhận lệnh BẬT ON trước đó — bỏ qua bấm lặp", "ĐIỀU KHIỂN")
        if not app.brake_released or (int(app.faults or 0) & 0xC0):
            app.on = False
            return _sync_ret(app, "CHẶN BẬT ON: Phanh (PB14) đang KHÓA — hãy bấm mở PHANH trước!" if not app.brake_released else ("CHẶN BẬT ON: Đang chốt lỗi Encoder (0x80) — hãy bấm [Xóa lỗi Encoder] trước!" if not (int(app.faults or 0) & 0x40) else "CHẶN BẬT ON: Đang chốt E-STOP (0x40) — hãy khóa PHANH và bấm [Xóa chốt E-STOP] trước!"), "ĐIỀU KHIỂN" if not app.brake_released else "AN TOÀN")
    else: _cancel_for_safe_off(app, now_s)
    if (seq := app._send_packet(arm_cmd, b"\x01" if requested else b"\x00")) is None:
        if not requested: app.on = False
        app._sync_control_buttons_ui()
        return False
    app.on, app.on_pending_seq = requested, int(seq)
    _track_pending_cmd(app, "_on_pending_by_seq", "_on_pending_tracked", "on_pending", seq, (bool(requested), prev_on, now_s), (int(seq), bool(requested), prev_on), now_s)
    if requested and not app._is_motion_busy(): _restore_mcu_vib_shaper_if_suppressed(app)
    return _sync_ret(app, f"Đã gửi lệnh {'BẬT' if requested else 'TẮT'} hệ thống ON (seq {seq})", "ĐIỀU KHIỂN", True)
def app_toggle_driver(app, enable_cmd, axis_idx):
    if not (0 <= int(axis_idx) < 6): return False
    if not _check_guards(app, "ĐIỀU KHIỂN", ((not app._is_link_open(), f"Chưa kết nối COM: không gửi lệnh EN{axis_idx + 1}"), (bool(app.running or app.firmware_moving or app.queue_estimate > 0), "Đợi robot dừng hẳn trước khi đổi trạng thái EN driver"))):
        app._sync_control_buttons_ui()
        return False
    prev_states, proposed = list(app.driver_states), list(app.driver_states)
    proposed[axis_idx] = not proposed[axis_idx]
    if (not proposed[axis_idx]) and (app.brake_released or app.on): return _sync_ret(app, f"CHẶN TẮT EN{axis_idx + 1}: Phanh PB14 đang MỞ hoặc hệ thống đang ON — hãy tắt ON và khóa PHANH trước khi ngắt driver!", "AN TOÀN")
    mask = sum((1 << i) for i in range(6) if proposed[i])
    if (seq := app._send_packet(enable_cmd, bytes([mask]))) is None: return False
    now_s = time.monotonic()
    app.driver_states = proposed
    _track_pending_cmd(app, "_driver_pending_by_seq", "_driver_pending_tracked", "driver_pending", seq, (prev_states, proposed, now_s), (int(seq), prev_states), now_s)
    _update_ts_flag(app, "_ena_all_acked_at", len(prev_states) == 6 and all(prev_states), len(proposed) == 6 and all(proposed))
    return _sync_ret(app, f"Đã gửi lệnh EN{axis_idx + 1} -> {'BẬT' if proposed[axis_idx] else 'TẮT'} (mask=0x{mask:02X}, seq {seq})", "ĐIỀU KHIỂN", True)
def app_toggle_all_drivers(app, enable_cmd, enable = None):
    if not _check_guards(app, "ĐIỀU KHIỂN", ((not app._is_link_open(), "Chưa kết nối COM: không gửi lệnh EN ALL"), (bool(app.running or app.firmware_moving or app.queue_estimate > 0), "Đợi robot dừng hẳn trước khi bật/tắt EN ALL"))):
        app._sync_control_buttons_ui()
        return False
    prev_states = list(app.driver_states) if len(app.driver_states) == 6 else [False] * 6
    target_on = (not all(prev_states)) if enable is None else bool(enable)
    if (not target_on) and (app.brake_released or app.on): return _sync_ret(app, "CHẶN TẮT EN ALL: Phanh PB14 đang MỞ hoặc hệ thống đang ON — hãy tắt ON và khóa PHANH trước khi ngắt 6 driver!", "AN TOÀN")
    proposed, mask = [target_on] * 6, (0x3F if target_on else 0x00)
    if (seq := app._send_packet(enable_cmd, bytes([mask]))) is None: return False
    now_s = time.monotonic()
    app.driver_states = proposed
    _track_pending_cmd(app, "_driver_pending_by_seq", "_driver_pending_tracked", "driver_pending", seq, (prev_states, proposed, now_s), (int(seq), prev_states), now_s)
    _update_ts_flag(app, "_ena_all_acked_at", all(prev_states), target_on)
    return _sync_ret(app, f"Đã gửi lệnh EN ALL -> {'BẬT cả 6 trục' if target_on else 'TẮT cả 6 trục'} (mask=0x{mask:02X}, seq {seq})", "ĐIỀU KHIỂN", True)
def _flush_deferred_enc_fault_resync(app, rg):
    if (int(getattr(app, "faults", 0) or 0) & 0x80) or not app._is_link_open(): return
    if getattr(app, "_deferred_resync_after_enc_fault", False) and not app.firmware_moving and not app.paused and not app.pausing:
        app._deferred_resync_after_enc_fault = False
        with suppress(Exception):
            app.send_lqr_config()
            app.send_vib_config()
    if not app._is_motion_busy(): _restore_mcu_vib_shaper_if_suppressed(app, rg)
def _query_v515_once(app):
    if not getattr(app, "_v515_scale_limits_queried", False):
        app._v515_scale_limits_queried, app._v515_resync_awaiting_ver = True, False
        with suppress(Exception):
            app.query_axis_scale(silent=True)
            app.query_soft_limits(silent=True)
def _flush_post_connect_resync_once(app, rg):
    """Q21-03 + M41-02/05: Đồng bộ 2 pha một lần sau STATUS đầu; hoãn 0x30/0x32 khi lỗi 0x80 & hoãn 0x30 khi PPR!=4000 chờ app_version."""
    if not getattr(app, "_post_connect_resync_pending", False) or not app._is_link_open(): return
    app._post_connect_resync_pending = False
    with suppress(Exception): app._send_feed_override_packet(max(10, min(150, int(round(float(app.feed_override_var.get() or 100))))))
    if (int(getattr(app, "faults", 0) or 0) & 0x80) != 0: app._deferred_resync_after_enc_fault = True
    elif not app.firmware_moving and not app.paused and not app.pausing:
        with suppress(Exception):
            pprs = tuple(int(round(float(x))) for x in app.get_advanced_ui_config()["axis_pprs"])
            if app.app_version is None and pprs != (4000,) * 6:
                app._lqr_resync_awaiting_ver = True
                app._cancel_after("_lqr_resync_fallback_after_id")
                def _lqr_fb():
                    app._lqr_resync_fallback_after_id = None
                    if getattr(app, "_lqr_resync_awaiting_ver", False) and not getattr(app, "_closed", False) and app._is_link_open() and not app.firmware_moving and not app.paused and not app.pausing and not (int(getattr(app, "faults", 0) or 0) & 0x80):
                        app._lqr_resync_awaiting_ver = False
                        with suppress(Exception): app.send_lqr_config()
                with suppress(Exception): app._lqr_resync_fallback_after_id = app.root.after(250, _lqr_fb)
            else: app.send_lqr_config()
            app.send_vib_config()
    if int(app.app_version or 0) >= 515: _query_v515_once(app)
    else: app._v515_resync_awaiting_ver = True
def _handle_stream_nack_ui(app, rg, seq, payload, k_eff):
    _pop_link_map(getattr(app, "link", None), "pop_aborted_stream_nack", "_aborted_stream_nacks", "_stream_lock", seq)
    app.running = app.paused = app.pausing = False
    app._active_motion_mode, app._active_motion_points = "idle", None
    nack_code = int(payload[0]) if payload else -1
    if nack_code == 2 or (int(getattr(app, "faults", 0) or 0) & 0xC0): app._deferred_resync_after_enc_fault = True
    else: _restore_mcu_vib_shaper_if_suppressed(app, rg)
    if nack_code == rg.NACK_SOFT_LIMIT:
        with suppress(Exception): app.query_soft_limits(silent=True)
    _sync_ret(app, f"STM32 NACK đoạn xung {app._motion_kind_label(k_eff)} (seq {seq}): {rg._decode_nack_text(payload)}", "STM32")
def _expire_stale_ctrl_seqs(app, rg, now_mono):
    link, disc_fn = getattr(app, "link", None), getattr(rg, "_discard_link_ctrl_seqs", None)
    def _pop_s(sq):
        if sq is not None:
            app.pending.pop(int(sq), None)
            if callable(disc_fn): disc_fn(link, sq)
    for _sa, _ta in (("bypass_pending", "_bypass_sent_ts"), ("estop_bypass_pending", "_estop_bypass_sent_ts"), ("pause_seq", "_pause_sent_ts"), ("resume_seq", "_resume_sent_ts")):
        if (_val := getattr(app, _sa, None)) is not None and (_tv := float(getattr(app, _ta, 0.0) or 0.0)) > 0.0 and (now_mono - _tv) > _PENDING_SEQ_TTL_S:
            _pop_s(_val[0] if isinstance(_val, tuple) else _val)
            setattr(app, _sa, None)
            setattr(app, _ta, 0.0)
    if app.arm_seq is not None and (arm_ts := float(getattr(app, "_arm_sent_ts", 0.0) or 0.0)) > 0.0 and (now_mono - arm_ts) > _PENDING_SEQ_TTL_S:
        app._clear_motion_and_pause_state(send_unlock=False)
        _restore_mcu_vib_shaper_if_suppressed(app, rg)
        app._log("CẢNH BÁO: Quá hạn chờ ACK ARM (1.5 s) — đã hủy phiên chờ phát xung chuyển động", "ĐIỀU KHIỂN")
    if (app.clear_held_seq is not None or getattr(app, "_pending_home_after_clear_held", False)) and (ch_ts := float(getattr(app, "_clear_held_sent_ts", 0.0) or 0.0)) > 0.0 and (now_mono - ch_ts) > _PENDING_SEQ_TTL_S:
        _pop_s(app.clear_held_seq)
        app.clear_held_seq, app._clear_held_for_estop = None, False
        _clear_pending_home(app, clear_sent_ts=True)
        app._log("CẢNH BÁO: Quá hạn chờ ACK/STATUS CLEAR_HELD (1.5 s) — đã hủy trạng thái chờ về HOME/xóa hàng đợi", "ĐIỀU KHIỂN")
def _handle_status_packet(app, rg, payload, stamp, defer_status_ui):
    try:
        st = rg._parse_status_payload(payload)
    except ValueError as exc:
        app._log(str(exc), "STM32")
        return
    now_mono, flags_val = time.monotonic(), int(st.get("flags", 0))
    uptime_i, prev_up = int(st.get("uptime_ms", 0)), getattr(app, "_last_mcu_uptime_ms", None)
    if prev_up is not None and uptime_i + 100 < int(prev_up):
        _clear_estop_guard(app)
        if callable(ca := getattr(app, "_cancel_after", None)): ca("_lqr_resync_fallback_after_id")
        app._clear_motion_and_pause_state(send_unlock=False)
        if callable(fn_fr := getattr(app, "_sync_feed_reset_on_mcu_stop", None)): fn_fr()
        rg.RealtimeGonApp._clear_pending_ctrl_maps(app, clear_link_all=True, restore_origin=True)
        rg._set_attrs(app, False, "estop_bypass _ppr_rehome_required _mcu_shaper_suppressed_for_pc_traj _soft_limits_sync_pending _deferred_resync_after_enc_fault _lqr_resync_awaiting_ver _axis_scale_nacked _axis_scale_auto_pushed _soft_limits_auto_pushed _soft_limits_nacked _v515_scale_limits_queried")
        app.app_version, app._encoder_origin_deg, app._raw_disconnect_pose_payload = None, rg.HOME_ANGLE, None
        app._last_soft_limits_tripped_mask, app._last_soft_limits_reject_axis = 0, 0xFF
        _pack_vis(getattr(app, "btn_clear_soft_limits", None), False)
        app._pause_cleared_until, app._post_connect_resync_pending = 0.0, True
        app._reset_telemetry_rings_on_reboot_or_start(clear_live_chart=True)
        app._log(f"[AN TOÀN] CẢNH BÁO: Phát hiện STM32 khởi động lại đột ngột (uptime {prev_up} ms → {uptime_i} ms) — đã hủy luồng chuyển động & đồng bộ fail-safe!", "AN TOÀN")
    br_mp, on_mp, dr_mp = _sync_pending_legacy(app, now_mono)
    _expire_stale_ctrl_seqs(app, rg, now_mono)
    if getattr(app, "app_version", None) is None and app._is_link_open() and (now_mono - float(getattr(app, "_ver_query_ts", 0.0) or 0.0)) >= 1.0:
        app._ver_query_ts = now_mono
        app._send_packet(rg.APP_VERSION_QUERY, b"")
    app.last_status_ts, app.firmware_version = float(stamp), int(st.get("firmware_version", 0))
    app.commanded, app._last_enc_raw = tuple(int(x) for x in st["commanded"]), tuple(int(x) for x in st["encoder"])
    st_on, st_br, st_mv, st_faults = bool(st.get("on", st.get("on_enabled", flags_val & 0x01))), st.get("brake_released"), bool(st.get("moving", flags_val & 0x08)), int(st.get("faults", 0))
    st_p, st_ping, prev_faults = bool(flags_val & rg.STATUS_FLAG_PAUSED), bool(flags_val & rg.STATUS_FLAG_PAUSING), int(getattr(app, "faults", 0) or 0)
    estop_rec = bool((prev_faults & 0x40) and not (st_faults & 0x40) and not st_mv and not st_p and not st_ping and prev_up is not None and uptime_i > int(prev_up))
    estop_guard = False
    if now_mono < float(getattr(app, "_estop_guard_until", 0.0) or 0.0):
        if ((not st_on) and (not bool(st_br)) and (not st_p) and (not st_ping) and (not st_mv)) or estop_rec: _clear_estop_guard(app)
        else: estop_guard = True
    elif (not st_on) and (not bool(st_br)) and getattr(app, "_estop_retry_after_id", None) is not None: _clear_estop_guard(app, clear_guard=False)
    app.queue_estimate, app.firmware_moving = (0, False) if estop_guard else (int(st.get("queued", 0)), st_mv)
    if callable(fn_vm := getattr(app, "_vib_measure_on_status", None)):
        with suppress(Exception): fn_vm(uptime_i, app._last_enc_raw)
    if callable(fn_k6 := getattr(app, "_k6_speed_on_status", None)):
        with suppress(Exception): fn_k6(uptime_i, int(app._last_enc_raw[5]), int(st.get("queued", 0)), flags_val, st_faults, st_on, bool(st_br))
    if (rec := getattr(app, "_diag_recorder", None)) is not None and rec.active:
        with suppress(Exception): rec.on_status(st, payload, app, stamp=stamp)
    app.commissioning_locked = bool(st.get("commissioning_locked", flags_val & 0x10))
    prev_on_st = bool(app.on)
    if not estop_guard:
        if app.set_home_seq is None: app.homed = False if getattr(app, "_ppr_rehome_required", False) else bool(st.get("homed", flags_val & 0x02))
        if not on_mp and app.on_pending_seq is None and app.on_pending is None: app.on = st_on
        if st_br is not None and not br_mp and app.brake_pending is None:
            prev_br_st, app.brake_released = bool(app.brake_released), bool(st_br)
            _update_ts_flag(app, "_brake_released_acked_at", prev_br_st, app.brake_released)
        if "driver_mask" in st and not dr_mp and app.driver_pending is None and app.firmware_version >= 10:
            prev_all_st, dm = (len(app.driver_states) == 6 and all(app.driver_states)), int(st["driver_mask"]) & 0x3F
            app.driver_states = [bool((dm >> i) & 1) for i in range(6)]
            _update_ts_flag(app, "_ena_all_acked_at", prev_all_st, all(app.driver_states))
    if prev_on_st and (not app.on) and callable(fn_fr := getattr(app, "_sync_feed_reset_on_mcu_stop", None)): fn_fr()
    if st.get("alarm_bypassed") is not None and app.bypass_pending is None: app.bypass_warnings = bool(st["alarm_bypassed"])
    if (st_eb := st.get("estop_bypass", st.get("estop_bypassed"))) is not None and getattr(app, "estop_bypass_pending", None) is None: app.estop_bypass = bool(st_eb)
    turning_off = any(not bool(v[0]) for v in on_mp.values()) or bool(app.on_pending is not None and len(app.on_pending) >= 2 and not app.on_pending[1])
    if estop_guard or not app.on or turning_off:
        _clear_pending_home(app)
        app._clear_motion_and_pause_state(send_unlock=not estop_guard) if (app.paused or app.pausing or app.running) else app.link.set_paused(False)
    elif app.pause_seq is None and app.resume_seq is None and app.clear_held_seq is None:
        if not st_p and not st_ping:
            app._pause_cleared_until = 0.0
            if (app.paused or app.pausing) and now_mono >= getattr(app, "_pause_latched_until", 0.0):
                app.paused = app.pausing = False
                app.link.set_paused(False)
        elif now_mono >= getattr(app, "_pause_cleared_until", 0.0):
            if st_p:
                app._pause_latched_until, app.paused, app.pausing = 0.0, True, False
                app.link.set_paused(True)
            elif st_ping: app.pausing = True
    app.faults = st_faults
    if (app.faults & 0x80) and (app.running or app.paused or app.pausing or getattr(app.link, "_stream_segments", None) is not None):
        app._clear_motion_and_pause_state(send_unlock=False)
        app._deferred_resync_after_enc_fault = True
    if not (prev_faults & 0x80) and (app.faults & 0x80):
        if not (app.faults & 0x40): app._log("LỖI ENC (0x80): STM32 đã dừng động cơ, giữ nguyên ON/PHANH/EN1..6 — bấm [Xóa lỗi Encoder] để chạy tiếp", "AN TOÀN")
        with suppress(Exception): app.query_soft_limits(silent=True)
    elif (prev_faults & 0x80) and not (app.faults & 0x80): _flush_deferred_enc_fault_resync(app, rg)
    if not defer_status_ui:
        app._sync_alarm_leds_ui(app.faults)
        app._sync_control_buttons_ui()
    enc_org, enc_sc = (app._encoder_origin_deg or rg.HOME_ANGLE), getattr(app, "enc_scales", rg.DEFAULT_ENC_SCALES)
    sc_key = (app.scales, enc_sc)
    if getattr(app, "_inv_scales_cache_key", None) != sc_key:
        app._inv_scales_cache_key = sc_key
        app._inv_scales_cache = (tuple(1.0 / float(s) for s in app.scales), tuple(1.0 / float(s) for s in enc_sc))
    inv_sc, inv_esc = app._inv_scales_cache
    cmd_deg = tuple(float(app.commanded[i]) * inv_sc[i] for i in range(6))
    app.last_target = tuple(float(x) for x in app.last_target) if (app._pending_home_steps is None and isinstance(app.last_target, (tuple, list)) and len(app.last_target) == 6 and all(int(round(float(app.last_target[i]) * float(app.scales[i]))) == int(app.commanded[i]) for i in range(6))) else cmd_deg
    if app.homed: app._last_known_pose_deg = app.last_target
    enc_raw = app._last_enc_raw
    app.last_actual = tuple(float(enc_org[i]) + float(enc_raw[i]) * inv_esc[i] for i in range(6))
    app._last_mcu_uptime_ms = uptime_i
    app._mcu_t0_ms = uptime_i if getattr(app, "_mcu_t0_ms", None) is None else app._mcu_t0_ms
    app._host_t0_s = float(stamp) if getattr(app, "_host_t0_s", None) is None else app._host_t0_s
    _flush_post_connect_resync_once(app, rg)
    if defer_status_ui:
        app._record_tracking_sample(uptime_i)
        app._pending_status_ui_uptime = uptime_i
        if app.running or app.firmware_moving or app.paused: app._pending_status_live_stamp = float(stamp)
    else:
        app._update_tracking_and_cushion(uptime_i)
        app._update_goc_table_ui(None, app.last_actual)
        if app.running or app.firmware_moving or app.paused: app._record_live_chart_sample(float(stamp))
        app._sync_theta_entries_from_live(force=False)
    if app.firmware_moving and not app.running and not estop_guard and not getattr(app, "_k6_speed_active", False): app._active_motion_mode = "trajectory"
    if app._awaiting_reconnect_pose_dialog and app.disconnect_pose_dialog is None:
        conn_ts = float(getattr(app, "_connected_at_ts", 0.0) or 0.0)
        if conn_ts <= 0.0 or (now_mono - conn_ts) >= 0.25:
            app._awaiting_reconnect_pose_dialog = False
            if (lap_snap := app._load_saved_laptop_snapshot()) is not None:
                lap_org = (lap_snap.get("encoder_origin_deg") if isinstance(lap_snap, dict) else None) or enc_org
                enc_deg_fb = tuple(float(lap_org[i]) + float(enc_raw[i]) / float(enc_sc[i]) for i in range(6))
                app.stm32_disconnect_pose = {"valid": True, "step_raw": app.commanded, "enc_raw": enc_raw, "step_deg": cmd_deg, "enc_deg": enc_deg_fb}
                app.show_disconnect_pose_dialog(stm32_pose=app.stm32_disconnect_pose, laptop_pose=lap_snap)
    if getattr(app, "_pending_home_after_clear_held", False) and getattr(app, "_pending_home_clear_acked", False):
        if not app.on or not app.brake_released or not app.homed or bool(_blocking_faults(app)): _clear_pending_home(app, clear_sent_ts=True)
        elif not app.firmware_moving and not app.paused and not app.pausing and not (flags_val & (rg.STATUS_FLAG_PAUSED | rg.STATUS_FLAG_PAUSING)) and int(app.queue_estimate or 0) == 0 and app.clear_held_seq is None:
            h_args = getattr(app, "_pending_home_args", None) or (rg.HOME_ANGLE, rg.ARM, rg.MOVE)
            _clear_pending_home(app, clear_sent_ts=True)
            _launch_home_now(app, *h_args)
    if app.running and not app.paused and not app.pausing and not (int(app.faults or 0) & 0xC0):
        app._pump_move_stream_safe(app.queue_estimate)
        _finish_motion_if_idle(app, defer_ui=defer_status_ui)
    elif not app.running and not app.firmware_moving and not app.paused and not app.pausing and app._active_motion_mode in ("trajectory", "home"):
        app._active_motion_mode, app._active_motion_points = "idle", None
        if not defer_status_ui: app._sync_control_buttons_ui()
    if getattr(app, "_soft_limits_sync_pending", False) and not app._is_motion_busy() and app._is_link_open() and int(app.app_version or 0) >= 515:
        if app.send_soft_limits_config(enable=bool(app._soft_limits_opt_in_enabled)): app._soft_limits_sync_pending = False
def _sync_ui_ppr_from_mcu(app, rg, mcu_ppr):
    app.scales = tuple(float(x) for x in rg.step_scales(mcu_ppr))
    if len(set(mcu_ppr[:5])) == 1:
        m_s, k6_s = str(mcu_ppr[0]), ("Theo chung" if mcu_ppr[5] == mcu_ppr[0] else str(mcu_ppr[5]))
        for attr_v, val_s in (("motor_ppr_var", m_s), ("k6_ppr_var", k6_s)):
            if (v_obj := getattr(app, attr_v, None)) is not None: v_obj.set(val_s)
        app._last_motor_ppr_val, app._last_k6_ppr_val = m_s, k6_s
    app.segments = app.pvt_segments = app.trajectory_info = app._last_computed_use_pvt = app._planned_fk_cache = None
def _handle_axis_scale_resp(app, rg, payload):
    with suppress(Exception):
        app._last_axis_scale_resp = d_as = rg._proto.parse_axis_scale_resp(payload)
        if isinstance(raw_cpr := d_as.get("enc_cpr"), (tuple, list)) and len(raw_cpr) == 6:
            app.enc_cpr = tuple(int(c) if int(c) > 0 else 4000 for c in raw_cpr)
            app.enc_scales = tuple(float(r) * float(c) / 360.0 for r, c in zip(rg._tsr.GEAR_RATIOS, app.enc_cpr))
        mcu_ppr, ui_ppr = tuple(int(x) for x in d_as["motor_ppr"]), tuple(int(round(float(x))) for x in app.get_advanced_ui_config()["axis_pprs"])
        prev_mcu_ppr, ppr_before = getattr(app, "_last_confirmed_mcu_ppr", None), getattr(app, "_ppr_before_change", None)
        app._last_confirmed_mcu_ppr = mcu_ppr
        if (raw_dp := getattr(app, "_raw_disconnect_pose_payload", None)) is not None and (stm_re := rg._parse_disconnect_pose_payload(raw_dp, scales=tuple(float(x) for x in rg.step_scales(mcu_ppr)), enc_origin=rg.HOME_ANGLE, enc_scales=getattr(app, "enc_scales", rg.DEFAULT_ENC_SCALES), enc_cpr=getattr(app, "enc_cpr", None))) is not None:
            app.stm32_disconnect_pose, app._raw_disconnect_pose_payload = stm_re, None
            if rg._win_alive(getattr(app, "disconnect_pose_dialog", None)): app.show_disconnect_pose_dialog(stm32_pose=stm_re, laptop_pose=app.laptop_disconnect_pose)
        can_clear_rehome = bool(d_as.get("dh_homed_valid")) or (prev_mcu_ppr is not None and mcu_ppr == prev_mcu_ppr) or (ppr_before is not None and mcu_ppr == ppr_before)
        nacked = bool(getattr(app, "_axis_scale_nacked", False))
        if mcu_ppr != ui_ppr and (not nacked) and (not getattr(app, "_axis_scale_auto_pushed", False)) and not app.on and not app.brake_released and not app.homed and not app._is_motion_busy() and int(app.app_version or 0) >= 515:
            app._axis_scale_auto_pushed = True
            app.send_axis_scale_config(ui_ppr)
            return
        if mcu_ppr != ui_ppr:
            _sync_ui_ppr_from_mcu(app, rg, mcu_ppr)
            app._log(f"CẢNH BÁO: STM32 từ chối/quá hạn 0x34 — đã đồng bộ scales & UI về Vi bước MCU {mcu_ppr} và xóa bộ đệm quỹ đạo cũ" if nacked else f"CẢNH BÁO: Vi bước MCU {mcu_ppr} khác UI {ui_ppr} — đã đồng bộ scales & UI về MCU {mcu_ppr} và xóa quỹ đạo cũ (không ghi đè 0x34 khi MCU đang ON/phanh/homed/bận)", "CẤU HÌNH")
        app._axis_scale_nacked = False
        if can_clear_rehome: app._ppr_rehome_required = False
def _handle_soft_limits_resp(app, rg, payload):
    with suppress(Exception):
        app._last_soft_limits_resp = d_sl = rg._proto.parse_soft_limits_resp(payload)
        tripped, lra = int(d_sl.get("tripped_mask", 0) or 0), int(d_sl.get("last_reject_axis", 0xFF))
        lra_s = f" · trục từ chối gần nhất: K{lra + 1}" if 0 <= lra < 6 else ""
        if tripped != 0 and tripped != int(getattr(app, "_last_soft_limits_tripped_mask", 0) or 0): app._log(f"CẢNH BÁO SOFT-LIMITS (0xB7): Khớp {', '.join(f'K{i + 1}' for i in range(6) if tripped & (1 << i))} chạm giới hạn mềm MCU (mask=0x{tripped:02X}{lra_s}) — lùi khỏi biên rồi bấm [Xóa chốt SL]!", "AN TOÀN")
        elif 0 <= lra < 6 and lra != getattr(app, "_last_soft_limits_reject_axis", 0xFF): app._log(f"CẢNH BÁO SOFT-LIMITS (0xB7): STM32 từ chối lệnh vượt biên mềm tại khớp K{lra + 1}", "AN TOÀN")
        app._last_soft_limits_tripped_mask, app._last_soft_limits_reject_axis = tripped, lra
        b_sl = getattr(app, "btn_clear_soft_limits", None)
        _pack_vis(b_sl, tripped != 0, side="left", padx=(3, 0))
        if tripped != 0: _try_cfg(b_sl, state="normal" if (app._is_link_open() and not app._is_motion_busy()) else "disabled")
        en_mcu, eff_act = bool(d_sl["enabled"]), bool(d_sl.get("effective_active", True))
        if en_mcu and not eff_act:
            reasons = [r for cond, r in ((d_sl.get("bypass_not_homed"), "chưa ĐẶT GỐC/homed (bypass_not_homed)"), (d_sl.get("bypass_bench_active"), "đang chế độ bench (bypass_bench_active)")) if cond]
            app._log(f"CẢNH BÁO SOFT-LIMITS (0xB7): Đã bật enable=True nhưng CHƯA có hiệu lực ({', '.join(reasons) if reasons else 'chưa kích hoạt'}{lra_s})", "AN TOÀN")
        if getattr(app, "_soft_limits_nacked", False):
            app._soft_limits_nacked, app._soft_limits_opt_in_enabled = False, en_mcu
            app._soft_limits_ui_cfg = {"enable": en_mcu, "axis_mask": int(d_sl["axis_mask"]), "margin_deg": float(d_sl["margin_deg"]), "min_deg": tuple(d_sl["min_deg"]), "max_deg": tuple(d_sl["max_deg"])}
            if (sv := getattr(app, "soft_limits_var", None)) is not None: sv.set(en_mcu)
            app._log(f"CẢNH BÁO: STM32 từ chối/quá hạn 0x36 — đã đồng bộ Soft-Limits UI về trạng thái MCU (enable={en_mcu})", "CẤU HÌNH")
            return
        sl_ui = getattr(app, "_soft_limits_ui_cfg", None)
        is_d = isinstance(sl_ui, dict)
        opt_en = bool(sl_ui.get("enable", False)) if is_d else bool(getattr(app, "_soft_limits_opt_in_enabled", False))
        if not (is_d or opt_en):
            if (sv := getattr(app, "soft_limits_var", None)) is not None and bool(sv.get()) != en_mcu: sv.set(en_mcu)
            return
        want_mask = (int(sl_ui.get("axis_mask", 0x3F)) if is_d else 0x3F) & 0x3F
        want_mdeg = (int(round(float(sl_ui.get("margin_deg", 0.5)) * 1000.0)) if is_d else 500) or 500
        want_lo = tuple(int(round(float(x) * 1000.0)) for x in (sl_ui["min_deg"] if (is_d and sl_ui.get("min_deg") is not None) else rg.Q_MIN_DO))
        want_hi = tuple(int(round(float(x) * 1000.0)) for x in (sl_ui["max_deg"] if (is_d and sl_ui.get("max_deg") is not None) else rg.Q_MAX_DO))
        if (en_mcu, int(d_sl["axis_mask"]), int(d_sl["margin_mdeg"]), tuple(d_sl["min_mdeg"]), tuple(d_sl["max_mdeg"])) != (opt_en, want_mask, want_mdeg, want_lo, want_hi) and not getattr(app, "_soft_limits_auto_pushed", False) and not app.firmware_moving and not app.paused and not app.pausing and int(app.app_version or 0) >= 515:
            app._soft_limits_auto_pushed = True
            app.send_soft_limits_config(enable=opt_en, min_deg=tuple(x * 0.001 for x in want_lo), max_deg=tuple(x * 0.001 for x in want_hi), axis_mask=want_mask, margin_deg=want_mdeg * 0.001)
def _handle_app_version_pkt(app, rg, payload):
    if len(payload) < 2: return
    ver, exp_ver = int(struct.unpack("<H", payload[:2])[0]), _hmi.get_expected_stm32_version(rg._THIS_DIR)
    app.app_version, is_old = ver, (exp_ver is not None and ver < int(exp_ver))
    ver_s, exp_s = _hmi.format_app_version(ver), _hmi.format_app_version(exp_ver)
    if hasattr(app, "hdr_fw_pill_var"): app.hdr_fw_pill_var.set(f"FW {ver_s} ⚠ (cần {exp_s})" if is_old else f"FW {ver_s} ✓")
    _try_cfg(getattr(app, "lbl_hdr_fw_pill", None), bg=_hmi.ISA_WARN_BG if is_old else _hmi.ISA_BG_WINDOW, fg=_hmi.ISA_WARN_AMBER if is_old else _hmi.ISA_TEXT_SECONDARY)
    app._log(f"CẢNH BÁO LỆCH PHIÊN BẢN FW: STM32 đang chạy {ver_s} < {exp_s} — khuyến nghị nạp lại Firmware {exp_s}!" if is_old else f"STM32 xác nhận mã ứng dụng {ver_s}", "STM32")
    if ver >= 515 and bool(getattr(app, "lqr_enabled_var", None) and app.lqr_enabled_var.get()) and "enc_fb" in getattr(app, "lqr_flag_vars", {}) and not bool(app.lqr_flag_vars["enc_fb"].get()):
        app.lqr_flag_vars["enc_fb"].set(True)
        app._enc_fb_disabled_by_legacy_ppr_guard = False
    if getattr(app, "_lqr_resync_awaiting_ver", False):
        app._cancel_after("_lqr_resync_fallback_after_id")
        app._lqr_resync_awaiting_ver = False
        if not app.firmware_moving and not app.paused and not app.pausing and not (int(getattr(app, "faults", 0) or 0) & 0x80):
            with suppress(Exception): app.send_lqr_config()
    if ver >= 515 and getattr(app, "_v515_resync_awaiting_ver", False) and app.last_status_ts > 0.0: _query_v515_once(app)
def _pop_ack_pending(app, mp, legacy_attr, s_int):
    ent, leg = mp.pop(s_int, None), getattr(app, legacy_attr, None)
    if leg is not None and leg[0] == s_int: setattr(app, legacy_attr, None)
    return ent, leg
def _finish_ack_ui(app, now_s, msg, tag = "STM32"):
    _sync_pending_legacy(app, now_s)
    app._sync_control_buttons_ui()
    app._log(msg, tag)
def _handle_ack_brake(app, rg, accepted, s_int, payload, br_mp, now_s):
    br_ent, br_leg = _pop_ack_pending(app, br_mp, "brake_pending", s_int)
    req_br = bool(br_ent[0]) if br_ent is not None else bool(br_leg[1])
    if accepted:
        if not (req_br and any(not bool(v[0]) for v in br_mp.values())):
            app.brake_released = req_br
            _update_ts_flag(app, "_brake_released_acked_at", False, app.brake_released)
            if not app.brake_released:
                app.on = False
                app._clear_motion_and_pause_state()
        msg = f"STM32 ACK PHANH PB14 -> {'MỞ' if app.brake_released else 'KHÓA'}"
    else:
        br_mp.clear()
        app.brake_pending, app.brake_released, app._brake_released_acked_at, app.on = None, False, None, False
        app._clear_motion_and_pause_state()
        es_hint = (" — chốt E-STOP PC0 đang khóa, hãy xoay nhả nút nấm rồi bấm [Xóa chốt E-STOP]" if (int(app.faults) & 0x40) else (" — đang có lỗi Encoder (0x80), hãy bấm [Xóa lỗi Encoder] để chạy tiếp" if (int(app.faults) & 0x80) else ""))
        msg = f"STM32 từ chối lệnh PHANH ({rg._decode_nack_text(payload)}); giữ KHÓA an toàn{es_hint}"
    _finish_ack_ui(app, now_s, msg)
def _handle_ack_driver(app, rg, accepted, s_int, payload, dr_mp, now_s):
    dr_ent, dr_leg = _pop_ack_pending(app, dr_mp, "driver_pending", s_int)
    prev_drv = list(dr_ent[0]) if dr_ent is not None else list(dr_leg[1])
    if not accepted:
        dr_mp.clear()
        app.driver_pending, app.driver_states = None, prev_drv
        if not (len(app.driver_states) == 6 and all(app.driver_states)): app._ena_all_acked_at = None
        msg = f"STM32 từ chối lệnh EN driver: {rg._decode_nack_text(payload)}"
    else:
        _update_ts_flag(app, "_ena_all_acked_at", len(prev_drv) == 6 and all(prev_drv), len(app.driver_states) == 6 and all(app.driver_states))
        msg = "STM32 ACK cập nhật EN1..EN6"
    _finish_ack_ui(app, now_s, msg)
def _handle_ack_on(app, rg, accepted, s_int, payload, on_mp, now_s):
    on_ent, pend_info = _pop_ack_pending(app, on_mp, "on_pending", s_int)
    if app.on_pending_seq == s_int or app.on_pending is None: app.on_pending_seq = None
    req_on = bool(on_ent[0]) if on_ent is not None else (bool(pend_info[1]) if (pend_info is not None and len(pend_info) >= 2) else bool(app.on))
    if accepted:
        if not (req_on and any(not bool(v[0]) for v in on_mp.values())): app.on = req_on
    else:
        on_mp.clear()
        app.on_pending_seq, app.on_pending, app.on = None, None, False
    if not app.on: app._clear_motion_and_pause_state()
    elif accepted and not app._is_motion_busy(): _restore_mcu_vib_shaper_if_suppressed(app, rg)
    _finish_ack_ui(app, now_s, f"STM32 ACK trạng thái ON = {'BẬT' if app.on else 'TẮT'}" if accepted else f"STM32 từ chối lệnh ON: {rg._decode_nack_text(payload)}")
def _handle_ack_home(app, rg, accepted, payload):
    steps_h, angles_h, is_org = app._pending_home_steps, app._pending_home_angles, bool(app._pending_home_is_origin)
    clr_dp = bool(getattr(app, "_pending_home_clear_disconnect_pose", False) or getattr(app, "_has_pending_disconnect_pose_clear", False))
    _clear_home_origin_pending(app, restore_origin=(not accepted))
    if accepted and steps_h is not None and angles_h is not None:
        app.homed, app._ppr_rehome_required, app.commanded = True, False, tuple(int(x) for x in steps_h)
        app.last_target = app._last_known_pose_deg = tuple(float(x) for x in angles_h)
        app._encoder_origin_deg, app.last_step_rpy, app.last_enc_rpy = (rg.HOME_ANGLE if is_org else app.last_target), None, None
        if is_org and not app._is_theta_entry_focused(): _set_theta_entries(app, app.last_target)
        elif getattr(app, "_theta_from_enc_unmodified", False): app._theta_from_enc_unmodified = False
        if clr_dp:
            app._has_pending_disconnect_pose_clear = False
            if app._is_link_open(): app._send_packet(rg.CLEAR_DISCONNECT_POSE, b"")
            app._clear_saved_disconnect_snapshots()
        app._update_goc_table_ui(app.last_target, app.last_target)
        msg = f"STM32 ACK {'ĐẶT GỐC' if is_org else 'LƯU GÓC'}: đã đồng bộ tọa độ hiện tại ({', '.join(f'{v:.4f}' for v in app.last_target)})° và mốc Encoder{' · đã gửi 0x2E & xóa snapshot' if clr_dp else ''}"
    else: msg = f"STM32 từ chối đặt gốc/lưu góc: {rg._decode_nack_text(payload)}"
    _sync_ret(app, msg, "STM32")
def _handle_ack_arm(app, rg, accepted, payload):
    app.arm_seq, app._arm_sent_ts, segs_to_run, cmd_kind_to_run = None, 0.0, app._pending_motion_segments, int(getattr(app, "_pending_motion_cmd_kind", rg.MOVE))
    app._pending_motion_segments, app._pending_motion_cmd_kind, planned_from, app._planned_home_from_steps = None, rg.MOVE, app._planned_home_from_steps, None
    jog_tcp_ang, app._pending_jog_tcp_angles = getattr(app, "_pending_jog_tcp_angles", None), None
    if accepted and segs_to_run:
        if app.paused or app.pausing or not app.running or not app.on or not app.brake_released: return _abort_motion_ui(app, rg, "Đã hủy khởi động luồng xung sau ACK ARM do lệnh tạm dừng/ngắt đang hiệu lực", "ĐIỀU KHIỂN")
        if jog_tcp_ang is not None and not app._is_theta_entry_focused(): _set_theta_entries(app, jog_tcp_ang, ".4f", dirty=True)
        if app._active_motion_mode == "home" and planned_from is not None:
            live_steps, home_steps = tuple(int(app.commanded[i]) for i in range(6)), tuple(int(round(rg.HOME_ANGLE[i] * app.scales[i])) for i in range(6))
            if live_steps != planned_from:
                if live_steps == home_steps:
                    app.running, app._active_motion_mode, app._active_motion_points = False, "idle", None
                    app._sync_control_buttons_ui()
                    return app._log("Robot đã đứng sẵn tại vị trí gốc HOME (0, 90, 0, 0, -90, 0)°", "STM32")
                with suppress(Exception):
                    pts_re, segs_re = _plan_manual_safe(app, [float(live_steps[i]) / app.scales[i] for i in range(6)], rg.HOME_ANGLE)
                    if segs_re:
                        st_re, ck_re = _resolve_manual_stream_cmd(app, pts_re, segs_re, rg.MOVE, live_steps)
                        app._active_motion_points, segs_to_run, cmd_kind_to_run = list(pts_re), list(st_re), ck_re
        app._start_or_defer_motion_stream(segs_to_run, cmd_kind_to_run)
    elif not accepted: _abort_motion_ui(app, rg, f"STM32 từ chối ARM chuyển động: {rg._decode_nack_text(payload)}", "STM32", send_unlock=True)
_CFG_PENDING_SPECS = (
    ("CMD_LQR_CONFIG", "_lqr_cfg_pending_seq", None, "LQR", "STM32 ACK cấu hình Deep-LQR V6 (0x30)", "STM32 NACK cấu hình LQR (0x30)", "request_lqr_diag"),
    ("CMD_VIB_CONFIG", "_vib_cfg_pending_seq", None, "CHỐNG RUNG", "STM32 ACK cấu hình Chống rung PA7 (0x32)", "STM32 NACK cấu hình Chống rung (0x32)", "request_vib_diag"),
    ("CMD_AXIS_SCALE_CONFIG", "_axis_scale_cfg_pending_seq", "_axis_scale_nacked", "CẤU HÌNH", "STM32 ACK tỉ số Vi bước PPR (0x34)", "STM32 NACK tỉ số Vi bước PPR (0x34)", "query_axis_scale"),
    ("CMD_SOFT_LIMITS_CONFIG", "_soft_limits_cfg_pending_seq", "_soft_limits_nacked", "CẤU HÌNH", "STM32 ACK giới hạn mềm Soft-Limits (0x36)", "STM32 NACK giới hạn mềm Soft-Limits (0x36)", "query_soft_limits"),
)
def _handle_resp_pkt(app, rg, kind, payload, stamp):
    if kind == rg.APP_VERSION_REPLY: return _handle_app_version_pkt(app, rg, payload)
    if kind == rg.DIAGNOSTIC:
        if callable(unpack_fn := getattr(rg._proto, "unpack_rx_diagnostics_from", None)) and len(payload) >= 120:
            with suppress(Exception):
                app.last_diagnostic = unpack_fn(payload, 0)
                app._update_hw_status_line(app.last_diagnostic)
                if (rec := getattr(app, "_diag_recorder", None)) is not None and rec.active: rec.on_rx_diagnostic(app.last_diagnostic, stamp=stamp)
        return
    if kind in (rg.RESP_LQR_DIAG, rg.RESP_VIB_DIAG):
        p_fn, a_fn = (app._parse_lqr_diag_safe, app._apply_lqr_diag_dict) if kind == rg.RESP_LQR_DIAG else (app._parse_vib_diag_safe, app._apply_vib_diag_dict)
        with suppress(Exception):
            if isinstance(d_pkt := p_fn(payload), dict):
                a_fn(d_pkt, stamp)
                if (rec := getattr(app, "_diag_recorder", None)) is not None and rec.active: (rec.on_lqr_diag if kind == rg.RESP_LQR_DIAG else rec.on_vib_diag)(d_pkt, stamp=stamp)
        return
    if kind in (rg.RESP_AXIS_SCALE, rg.RESP_SOFT_LIMITS): return (_handle_axis_scale_resp if kind == rg.RESP_AXIS_SCALE else _handle_soft_limits_resp)(app, rg, payload)
    app._awaiting_reconnect_pose_dialog, app._raw_disconnect_pose_payload = False, (bytes(payload) if payload is not None else None)
    lap_snap, stm_snap = app._load_saved_laptop_snapshot(), rg._parse_disconnect_pose_payload(payload, scales=app.scales, enc_origin=rg.HOME_ANGLE, enc_scales=getattr(app, "enc_scales", rg.DEFAULT_ENC_SCALES), enc_cpr=getattr(app, "enc_cpr", None))
    if stm_snap is not None or lap_snap is not None:
        app.stm32_disconnect_pose = stm_snap
        app.show_disconnect_pose_dialog(stm32_pose=stm_snap, laptop_pose=lap_snap)
def app_handle_packet(app, rg, kind, seq, payload, stamp, *, defer_status_ui = False):
    app.last_ping_ack_ts = max(app.last_ping_ack_ts, float(stamp))
    if kind == rg.STATUS: return _handle_status_packet(app, rg, payload, stamp, defer_status_ui)
    s_int = int(seq)
    if kind in (rg.APP_VERSION_REPLY, rg.DIAGNOSTIC, rg.RESP_LQR_DIAG, rg.RESP_VIB_DIAG, rg.RESP_AXIS_SCALE, rg.RESP_SOFT_LIMITS, rg.DISCONNECT_POSE):
        app.pending.pop(s_int, None)
        if callable(ack_fn := getattr(getattr(app, "link", None), "ack_ctrl", None)):
            try: ack_fn(s_int, resp_kind=kind, if_pending=True)
            except TypeError: ack_fn(s_int, resp_kind=kind)
        return _handle_resp_pkt(app, rg, kind, payload, stamp)
    if kind not in (rg.ACK, rg.NACK): return
    accepted, now_s, link = (kind == rg.ACK), time.monotonic(), getattr(app, "link", None)
    br_mp, on_mp, dr_mp = _sync_pending_legacy(app, now_s)
    sent, lk_ent = app.pending.pop(s_int, None), _pop_link_map(link, "pop_ctrl_kind", "_ctrl_kind_by_seq", "lock", s_int)
    sent_kind = int(lk_ent[0]) if (lk_ent is not None and (sent is None or not isinstance(sent[1], (int, float)) or float(lk_ent[1]) >= float(sent[1]))) else (sent[0] if sent is not None else None)
    aborted_k = _pop_link_map(link, "pop_aborted_stream_nack", "_aborted_stream_nacks", "_stream_lock", s_int)
    if aborted_k is None and sent_kind not in rg._MOTION_STREAM_KINDS and s_int not in app.link._unacked_move_seqs: app.link.ack_ctrl(s_int, resp_kind=kind)
    if callable(fn_k6a := getattr(app, "_k6_speed_consume_ack_nack", None)) and fn_k6a(accepted, s_int, payload): return
    if sent_kind == rg.STOP or (getattr(app, "_estop_pending_seq", None) == s_int and sent_kind is None):
        if accepted: _clear_estop_guard(app, clear_guard=False)
        return
    if sent_kind in (rg.PING, rg.CMD_LQR_DIAG, rg.CMD_VIB_DIAG, rg.STREAM_SEQ_LOCK, rg.APP_VERSION_QUERY, rg.DIAGNOSTIC, rg.CMD_AXIS_SCALE_QUERY, rg.CMD_SOFT_LIMITS_QUERY, rg.GET_DISCONNECT_POSE): return
    if sent_kind in (rg.FEED_OVERRIDE, rg.SET_BAUD, rg.CLEAR_DISCONNECT_POSE):
        if not accepted: app._log(f"STM32 NACK lệnh 0x{int(sent_kind):02X} (seq {s_int}): {rg._decode_nack_text(payload)}", "STM32")
        return
    if (s_int in br_mp or (app.brake_pending is not None and app.brake_pending[0] == s_int)) and (sent_kind in (None, rg.BRAKE)): return _handle_ack_brake(app, rg, accepted, s_int, payload, br_mp, now_s)
    if app.bypass_pending is not None and app.bypass_pending[0] == s_int and (sent_kind in (None, rg.BYPASS)):
        bp_info, app.bypass_pending, app._bypass_sent_ts = app.bypass_pending, None, 0.0
        app.bypass_warnings = bool(bp_info[1]) if accepted else (bool(bp_info[2]) if len(bp_info) >= 3 else bool(app.bypass_warnings))
        app._sync_alarm_leds_ui(app.faults if app.last_status_ts > 0 else None)
        st_txt = "BẬT" if app.bypass_warnings else "TẮT"
        return app._log(f"STM32 ACK chế độ BỎ QUA cảnh báo = {st_txt}" if accepted else f"STM32 từ chối BỎ QUA cảnh báo ({rg._decode_nack_text(payload)}); giữ nguyên = {st_txt}", "STM32")
    if getattr(app, "estop_bypass_pending", None) is not None and app.estop_bypass_pending[0] == s_int and (sent_kind in (None, rg.ESTOP_BYPASS)):
        eb_info, app.estop_bypass_pending, app._estop_bypass_sent_ts = app.estop_bypass_pending, None, 0.0
        app.estop_bypass = bool(eb_info[1]) if accepted else (bool(eb_info[2]) if len(eb_info) >= 3 else bool(app.estop_bypass))
        app._sync_alarm_leds_ui(app.faults if app.last_status_ts > 0 else None)
        app._sync_control_buttons_ui()
        if accepted and app.estop_bypass:
            app._log("[AN TOÀN] Đã BỎ QUA E-STOP (chỉ test bàn)", "AN TOÀN")
            if (int(app.faults or 0) & 0x40) and not app.on and not app.brake_released and app.clear_held_seq is None and (ch_seq := app._send_packet(rg.CLEAR_HELD, b"")) is not None: app.clear_held_seq, app._clear_held_for_estop, app._clear_held_sent_ts = int(ch_seq), True, time.monotonic()
        else: app._log("[AN TOÀN] Đã KHÔI PHỤC bảo vệ E-STOP phần cứng (PC0)" if accepted else f"STM32 từ chối BỎ QUA E-STOP ({rg._decode_nack_text(payload)}); giữ nguyên = {'BẬT' if app.estop_bypass else 'TẮT'}", "AN TOÀN")
        return
    if (s_int in dr_mp or (app.driver_pending is not None and app.driver_pending[0] == s_int)) and (sent_kind in (None, rg.ENABLE)): return _handle_ack_driver(app, rg, accepted, s_int, payload, dr_mp, now_s)
    if app.set_home_seq == s_int and (sent_kind in (None, rg.HOME)): return _handle_ack_home(app, rg, accepted, payload)
    if sent_kind == rg.CLEAR_HELD or (app.clear_held_seq == s_int and sent_kind is None):
        if app.clear_held_seq != s_int: return
        app.clear_held_seq, was_es, app._clear_held_for_estop = None, bool(getattr(app, "_clear_held_for_estop", False)), False
        if was_es:
            app._clear_held_sent_ts, prev_flt = 0.0, int(app.faults or 0)
            if accepted:
                app.faults = prev_flt & ~0xC0
                _flush_deferred_enc_fault_resync(app, rg)
            only_enc = bool((prev_flt & 0x80) and not (prev_flt & 0x40))
            return _sync_ret(app, ("STM32 ACK CLEAR_HELD: đã xóa lỗi Encoder (0x80) — giữ nguyên EN1..6, PHANH, ON, sẵn sàng chạy tiếp" if only_enc else "STM32 ACK CLEAR_HELD: đã xóa chốt E-STOP/Encoder — có thể bật EN1..6 → PHANH → ON") if accepted else (f"STM32 từ chối xóa chốt lỗi Encoder ({rg._decode_nack_text(payload)})" if only_enc else f"STM32 từ chối xóa chốt E-STOP ({rg._decode_nack_text(payload)}): nút nấm PC0 còn nhấn hoặc chưa đủ 20 ms nhả — xoay nhả PC0 rồi thử lại"), "AN TOÀN", None)
        if getattr(app, "_pending_home_after_clear_held", False):
            app._pending_home_clear_acked = accepted
            if not accepted: _clear_pending_home(app, clear_sent_ts=True)
            return _sync_ret(app, "STM32 ACK CLEAR_HELD: đang chờ 1 gói STATUS tươi để lập lịch về HOME" if accepted else f"STM32 từ chối CLEAR_HELD ({rg._decode_nack_text(payload)}) — đã hủy chờ về HOME", "STM32", None)
        app._clear_held_sent_ts = 0.0
        return _sync_ret(app, "STM32 ACK CLEAR_HELD: đã xóa hàng đợi tạm dừng, giữ nguyên ON & PHANH" if accepted else f"STM32 bỏ qua CLEAR_HELD ({rg._decode_nack_text(payload)})", "STM32", None)
    for cmd_attr, seq_attr, nack_attr, tag_c, ok_m, err_m, req_nm in _CFG_PENDING_SPECS:
        cmd_k, cur_p = getattr(rg, cmd_attr), getattr(app, seq_attr, None)
        if sent_kind == cmd_k or (cur_p == s_int and sent_kind is None):
            if cur_p is not None and cur_p != s_int: return
            if cur_p == s_int: setattr(app, seq_attr, None)
            if nack_attr is not None: setattr(app, nack_attr, not accepted)
            if accepted and cmd_attr == "CMD_LQR_CONFIG":
                app._lqr_cfg_dirty = False
                app._sync_control_buttons_ui()
            elif accepted and cmd_attr == "CMD_VIB_CONFIG":
                app._vib_cfg_dirty = False
                app._sync_control_buttons_ui()
            app._log(ok_m if accepted else f"{err_m}: {rg._decode_nack_text(payload)}", tag_c)
            if accepted or nack_attr is not None: getattr(app, req_nm)(silent=True)
            return
    if app.pause_seq == s_int and (sent_kind in (None, rg.PAUSE)):
        app.pause_seq, app._pause_sent_ts, app.pausing, app.paused, app._pause_latched_until = None, 0.0, bool(accepted), False, (now_s + 0.5) if accepted else 0.0
        app.link.set_paused(accepted)
        return _sync_ret(app, "STM32 ACK TẠM DỪNG: đang giảm tốc giữ vị trí (chờ STATUS_FLAG_PAUSED)" if accepted else f"STM32 từ chối TẠM DỪNG: {rg._decode_nack_text(payload)}", "STM32", None)
    if app.resume_seq == s_int and (sent_kind in (None, rg.RESUME)):
        app.resume_seq, app._resume_sent_ts = None, 0.0
        if accepted:
            app.paused, app.pausing, app._pause_latched_until, app._pause_cleared_until = False, False, 0.0, now_s + 0.5
            app.link.set_paused(False)
            app._pump_move_stream_safe(app.queue_estimate)
        return _sync_ret(app, "STM32 ACK TIẾP TỤC: tiếp tục phát xung hành trình" if accepted else f"STM32 từ chối TIẾP TỤC: {rg._decode_nack_text(payload)}", "STM32", None)
    if app.arm_seq == s_int and (sent_kind in (None, rg.ARM)): return _handle_ack_arm(app, rg, accepted, payload)
    if (s_int in on_mp or app.on_pending_seq == s_int or (app.on_pending is not None and app.on_pending[0] == s_int)) and (sent_kind in (None, rg.ARM)): return _handle_ack_on(app, rg, accepted, s_int, payload, on_mp, now_s)
    if aborted_k is not None or sent_kind in rg._MOTION_STREAM_KINDS or s_int in app.link._unacked_move_seqs or (sent_kind is None and app.link._stream_completed_bg):
        k_eff = aborted_k if aborted_k is not None else (sent_kind if sent_kind in rg._MOTION_STREAM_KINDS else app.link._stream_cmd_kind)
        if aborted_k is not None and not accepted: return _handle_stream_nack_ui(app, rg, s_int, payload, k_eff)
        nack_code = int(payload[0]) if (not accepted and payload) else -1
        if not accepted and nack_code in (rg.NACK_OUT_OF_ORDER, rg.NACK_QUEUE_FULL): return None if app.link.on_move_nack(s_int, nack_code) else _abort_motion_ui(app, rg, app.link._stream_aborted_reason or f"STM32 NACK={nack_code} đoạn xung {app._motion_kind_label(k_eff)} (seq {seq}): dừng an toàn")
        stream_done = app.link.on_move_ack(s_int, accepted, nack_reason=(None if accepted else nack_code)) or (accepted and app.link.consume_bg_stream_done())
        if not accepted: _handle_stream_nack_ui(app, rg, s_int, payload, k_eff)
        elif not app.paused and not app.pausing: _finish_motion_if_idle(app, defer_ui=False) if stream_done else app._pump_move_stream_safe(app.queue_estimate)
def app_on_global_escape(app, event=None):
    if getattr(app, "_closed", False): return None
    with suppress(Exception):
        if not app.root.winfo_exists(): return None
    if not (app.running or app.firmware_moving or app.on or app.brake_released):
        with suppress(Exception):
            if (w := getattr(event, "widget", None)) is not None:
                w_cls, w_path = str(w.winfo_class() or ""), str(w)
                if w_cls == "TCombobox" or "popdown" in w_path.lower():
                    pop_path = w_path if "popdown" in w_path.lower() else app.root.tk.call("ttk::combobox::PopdownWindow", w_path)
                    if str(app.root.tk.call("winfo", "ismapped", pop_path)) == "1":
                        with suppress(Exception): app.root.tk.call("ttk::combobox::Unpost", w_path)
                        return "break"
                if w_cls in ("Entry", "TEntry", "Text", "Spinbox", "TSpinbox", "Menu"): return None
            if app.root.grab_current() is not None: return None
    app.emergency_stop()
    return "break"
def app_capture_laptop_disconnect_snapshot(app, rg, *, persist_to_disk = True):
    step_deg = app.last_target
    if not (isinstance(step_deg, (tuple, list)) and len(step_deg) == 6):
        step_deg = tuple(float(app.commanded[i]) / float(app.scales[i]) for i in range(6)) if (app.homed and isinstance(app.commanded, (tuple, list)) and len(app.commanded) == 6) else (tuple(float(x) for x in app._last_known_pose_deg) if (isinstance(app._last_known_pose_deg, (tuple, list)) and len(app._last_known_pose_deg) == 6) else None)
        if step_deg is None: return None
    step_deg_t, enc_org, enc_sc = tuple(float(x) for x in step_deg), (app._encoder_origin_deg or rg.HOME_ANGLE), getattr(app, "enc_scales", rg.DEFAULT_ENC_SCALES)
    enc_deg_t = tuple(float(x) for x in app.last_actual) if (isinstance(app.last_actual, (tuple, list)) and len(app.last_actual) == 6) else tuple(float(enc_org[i]) + float(app._last_enc_raw[i]) / float(enc_sc[i]) for i in range(6))
    eo_t = tuple(float(x) for x in enc_org)
    snap = {"valid": True, "step_deg": step_deg_t, "enc_deg": enc_deg_t, "encoder_origin_deg": eo_t, "step_raw": tuple(int(x) for x in app.commanded), "enc_raw": tuple(int(x) for x in app._last_enc_raw), "timestamp": time.time()}
    app.laptop_disconnect_pose, rg._MEMORY_LAPTOP_DISCONNECT_POSE = snap, dict(snap)
    if persist_to_disk and callable(save_fn := getattr(rg._proto, "save_laptop_disconnect_pose", None)):
        with suppress(Exception):
            try: save_fn(step_deg_t, enc_deg=enc_deg_t, encoder_origin_deg=eo_t)
            except TypeError: save_fn(step_deg_t, enc_deg=enc_deg_t)
            app._wrote_temp_disconnect_pose = True
    return snap
def app_load_saved_laptop_snapshot(app, rg):
    if isinstance(app.laptop_disconnect_pose, dict) and app.laptop_disconnect_pose.get("valid", True): return app.laptop_disconnect_pose
    if callable(load_fn := getattr(rg._proto, "load_laptop_disconnect_pose", None)):
        with suppress(Exception):
            if isinstance(loaded := load_fn(), dict) and loaded.get("step_deg") is not None:
                app.laptop_disconnect_pose = loaded
                return loaded
    if isinstance(rg._MEMORY_LAPTOP_DISCONNECT_POSE, dict):
        app.laptop_disconnect_pose = dict(rg._MEMORY_LAPTOP_DISCONNECT_POSE)
        return app.laptop_disconnect_pose
    return None
def app_connect(app, rg, *, query_disconnect_pose = True):
    port_raw, raw_baud = app.port_var.get().strip(), app.ent_baud.get().strip()
    if not (port_dev := extract_com_device(port_raw)): return _fail(app, "Chưa chọn cổng COM ở ô (2) để kết nối", "KẾT NỐI")
    is_usb_cdc = _resolve_port_is_usb_cdc(app, port_raw, port_dev, rg=rg)
    fallback_baud = int(_pos_baud_str(getattr(app, "_saved_uart_baud", "")) or rg.DEFAULT_BAUD)
    if is_usb_cdc:
        if rb_ok := _pos_baud_str(raw_baud): app._saved_uart_baud, baud = rb_ok, int(rb_ok)
        else: baud = fallback_baud
    else:
        if raw_baud == USB_C_BAUD_DISPLAY:
            raw_baud = str(fallback_baud)
            with suppress(Exception): app.baud_var.set(raw_baud)
        try:
            if (baud := int(raw_baud)) <= 0: raise ValueError
        except ValueError: return _fail(app, f"Tốc độ BAUD không hợp lệ ({raw_baud!r}); hãy nhập số nguyên dương (mặc định {rg.DEFAULT_BAUD})", "KẾT NỐI")
        app._saved_uart_baud = str(baud)
    had_saved = app._load_saved_laptop_snapshot() is not None
    try:
        if app.link.is_open: app.disconnect(silent=True, save_disconnect_pose=False)
        app._reset_failsafe_state()
        now_t = time.monotonic()
        app.link.open(port_dev, baud, is_usb_cdc=is_usb_cdc)
        _remember_connected_port(app, port_dev)
        app._dropped_com_port, app._connected_at_ts, app._watchdog_miss_count, app._last_ping_tx_ts, app.last_status_ts, app.last_ping_ack_ts = "", now_t, 0, now_t, 0.0, 0.0
        app._last_mcu_uptime_ms = app._mcu_t0_ms = app._host_t0_s = app._mcu_pause_started_ms = None
        app._mcu_paused_total_ms, app._post_connect_resync_pending, app._awaiting_reconnect_pose_dialog = 0, True, bool(had_saved)
        app._sync_connection_ui(True)
        app._sync_control_buttons_ui()
        if had_saved or query_disconnect_pose: app._send_packet(rg.GET_DISCONNECT_POSE, b"")
        app._update_hw_status_line()
        if is_usb_cdc:
            app._log(f"Đã kết nối {port_dev} [USB-C STM32] (CDC-ACM) · chờ STATUS từ STM32", "KẾT NỐI")
            app._log(f"LƯU Ý AN TOÀN 5V: {USB_C_5V_SAFETY_HINT}", "AN TOÀN")
            return True
        return _log_ok(app, f"Đã kết nối {port_dev} [UART] @ {baud} bps · chờ STATUS từ STM32", "KẾT NỐI")
    except Exception as exc:
        if app.link is not None:
            with suppress(Exception): app.link.close()
        app._reset_failsafe_state()
        tr_tag = "USB-C" if is_usb_cdc else f"UART @ {baud} bps"
        return _fail(app, f"Không mở được cổng {port_dev} ({tr_tag}): {_fmt_err_vi(app, exc, 'kết nối cổng COM')}", "KẾT NỐI")
def _teardown_link(app, rg, *, is_drop, reason = "", silent = False, save_disconnect_pose = None):
    if callable(fn_k6s := getattr(app, "_k6_speed_force_stop", None)):
        with suppress(Exception): fn_k6s(send_stop=False, restore_cfg=False)
    if callable(fn_vms := getattr(app, "_vib_measure_stop", None)):
        with suppress(Exception): fn_vms(reason="Đã dừng đo do ngắt kết nối COM.")
    app._invalidate_bg_jobs("link_drop" if is_drop else "disconnect")
    app._cancel_feed_send_timer()
    app._cancel_after("_lqr_autosend_after_id")
    app._cancel_after("_vib_autosend_after_id")
    app._close_disconnect_pose_dialog()
    if callable(close_csv := getattr(app, "_close_telemetry_csv_writer", None)):
        with suppress(Exception): close_csv(fsync=True)
    if is_drop:
        if drop_p := extract_com_device(str(getattr(app, "_last_connected_port", "") or "").strip() or app.port_var.get().strip()):
            app._dropped_com_port = drop_p
            _remember_connected_port(app, drop_p)
        app._preserve_pose_on_disconnect()
    elif app.connected or (app.link is not None and app.link.is_open): app._preserve_pose_on_disconnect(persist_to_disk=((not silent) if save_disconnect_pose is None else bool(save_disconnect_pose)))
    if app.link is not None and (is_drop or app.link.is_open):
        with suppress(Exception):
            if is_drop or app.running or app.firmware_moving or app.paused or app.pausing or getattr(app.link, "is_streaming", False):
                if app.link.is_open: app.link.send(rg.STOP, b"")
                app.link.cancel_stream(send_unlock=False)
            else:
                app.link.cancel_stream(send_unlock=True)
                if app.brake_released or app.on: app.link.send(rg.BRAKE, b"\x00")
        app.link.close()
    app.last_target = app.last_actual = app.last_step_rpy = app.last_enc_rpy = None
    app._reset_failsafe_state()
    if is_drop:
        app._awaiting_reconnect_pose_dialog = app.laptop_disconnect_pose is not None
        app._log(f"Mất kết nối STM32 ({reason}) — đã lập tức dừng robot, khóa phanh PB14, lưu góc Laptop và chuyển về CHƯA", "KẾT NỐI")
    elif not silent: app._log("Đã ngắt kết nối COM an toàn; dừng xung, khóa PHANH PB14, tắt ON và EN1..EN6", "KẾT NỐI")
def app_disconnect(app, rg, silent = False, *, save_disconnect_pose = None):
    _teardown_link(app, rg, is_drop=False, silent=silent, save_disconnect_pose=save_disconnect_pose)
def app_handle_link_drop(app, rg, reason):
    _teardown_link(app, rg, is_drop=True, reason=reason)
def app_sync_mcu_vib_shaper_for_pc_stream(app, rg, cmd_kind):
    t_info = app.trajectory_info if isinstance(app.trajectory_info, dict) else {}
    sh_info = t_info.get("shaper_info") if isinstance(t_info.get("shaper_info"), dict) else {}
    pc_shaped = bool(t_info.get("zvd_enabled")) and str(sh_info.get("mode") or t_info.get("shaper_mode") or "").strip().upper() not in ("", "OFF", "NONE", "NOTCH")
    if not pc_shaped and int(cmd_kind) != rg.MOVE and bool(app.use_zvd_var.get()):
        adv = app.get_advanced_ui_config()
        pc_shaped = bool(adv.get("enable_zvd")) and str(adv.get("shaper_mode", "OFF")).upper() not in ("OFF", "NOTCH")
    if not app._is_link_open(): return False
    if not pc_shaped:
        _restore_mcu_vib_shaper_if_suppressed(app, rg)
        return False
    vp = app.get_vib_config_params()
    last_mcu_fl = app._last_vib_diag.get("flags") if isinstance(app._last_vib_diag, dict) else None
    if not (bool(int(vp["flags"]) & rg.VIB_FLAG_SHAPER) or (last_mcu_fl is None) or bool(int(last_mcu_fl) & rg.VIB_FLAG_SHAPER)): return False
    eff_flags = int(vp["flags"]) & (~rg.VIB_FLAG_SHAPER & 0xFF)
    if (int(vp["shaper_mode"]) == 4 and float(vp["fn2_hz"]) <= float(vp["fn1_hz"])) or app._estimate_shaper_max_delay_ms(vp) > 511.0: return _fail(app, "CẢNH BÁO: Bỏ qua tắt Shaper MCU (0x32) do tham số fn1/fn2 không hợp lệ", "CHỐNG RUNG")
    try:
        payload = app._pack_vib_config_safe(vp["shaper_mode"], eff_flags, int(round(float(vp["notch_q"]) * 100.0)), vp["fn1_hz"], vp["zeta1"], vp["fn2_hz"], vp["zeta2"])
    except ValueError as exc: return _fail(app, f"CẢNH BÁO: Bỏ qua tắt Shaper MCU (0x32) do lỗi tham số ({exc})", "CHỐNG RUNG")
    if (seq_v := app._send_packet(rg.CMD_VIB_CONFIG, payload)) is None: return False
    app._vib_cfg_pending_seq, app._mcu_shaper_suppressed_for_pc_traj = int(seq_v), True
    return _log_ok(app, f"Chống double-shaping (M01): đã tắt bit VIB_FLAG_SHAPER (0x02) trên STM32 (0x32 seq {seq_v}, flags=0x{eff_flags:02X})", "CHỐNG RUNG")
def _traj_ppr_matches_scales(app, rg):
    t_info = app.trajectory_info if isinstance(getattr(app, "trajectory_info", None), dict) else None
    if not t_info or t_info.get("motor_ppr") is None: return True
    raw_mp = t_info["motor_ppr"]
    mp6 = (float(raw_mp),) * 6 if isinstance(raw_mp, (int, float)) else tuple(float(x) for x in raw_mp)
    if len(mp6) != 6: return True
    t_scales, cur_scales = tuple(float(x) for x in rg.step_scales(mp6)), tuple(float(x) for x in getattr(app, "scales", rg.DEFAULT_SCALES))
    return len(cur_scales) == 6 and all(abs(t_scales[i] - cur_scales[i]) <= 1e-6 for i in range(6))
def app_run_trajectory(app, rg, *, sync = None):
    if not _check_guards(app, "ĐIỀU KHIỂN", ((not app._is_link_open(), "Chưa kết nối COM: không phát xung CHẠY QĐ khi chưa kết nối"), (bool(getattr(app, "_bg_job_active", False)), "CHẶN CHẠY QĐ: Đang có tác vụ tính toán nền — vui lòng đợi hoàn tất"), (app._is_motion_busy(), "Robot đang phát xung hoặc đang tạm dừng; hãy đợi xong hoặc TIẾP TỤC"))):
        return False
    def _arm_and_stream():
        if not _check_motion_interlocks(app, "ĐIỀU KHIỂN", "CHẠY QĐ", busy_bad=app._is_motion_busy(), busy_msg="Robot đang phát xung hoặc đang tạm dừng; hãy đợi xong hoặc TIẾP TỤC", off_msg="Chưa kết nối COM: không phát xung CHẠY QĐ khi chưa kết nối", home_hint="ĐẶT GỐC hoặc LƯU GÓC"): return False
        if not _traj_ppr_matches_scales(app, rg):
            app.segments = app.pvt_segments = app.trajectory_info = app._planned_fk_cache = None
            return _fail(app, "CẢNH BÁO CHẶN CHẠY QĐ: Vi bước PPR của quỹ đạo đã tính không khớp với tỉ số scales/MCU hiện hành — hãy bấm TÍNH lại!", "CẤU HÌNH")
        cmd_kind = app._resolve_trajectory_stream_cmd_kind()
        stream_segs = (app.pvt_segments if getattr(app.pvt_segments, "_pvt_raw", None) is not None else list(app.pvt_segments)) if (cmd_kind != rg.MOVE and app.pvt_segments) else list(app.segments or ())
        if not stream_segs: return _fail(app, "Chưa có đoạn xung hợp lệ để phát; hãy bấm TÍNH lại", "QUỸ ĐẠO")
        if (seq := _arm_manual_or_home(app, None, stream_segs, rg.ARM, cmd_kind, "trajectory", None, on_after_arm=lambda: app._sync_mcu_vib_shaper_for_pc_stream(cmd_kind))) is None: return False
        return _log_ok(app, f"Bắt đầu CHẠY QĐ ({len(stream_segs)} đoạn {app._motion_kind_label(cmd_kind)}, ARM seq {seq})", "ĐIỀU KHIỂN")
    want_pvt, has_src, ppr_bad = bool(app.use_pvt_var.get()), (app.raw_d2 is not None or app.excel_path is not None), (not _traj_ppr_matches_scales(app, rg))
    if ppr_bad:
        app.segments = app.pvt_segments = app.trajectory_info = app._planned_fk_cache = None
        app._log("CẢNH BÁO: Quỹ đạo cũ lệch Vi bước PPR hiện hành — buộc TÍNH lại theo scales mới!", "CẤU HÌNH")
    if ppr_bad or (not app.segments and not app.pvt_segments) or (has_src and ((want_pvt and not app.pvt_segments) or (not want_pvt and app._last_computed_use_pvt is True))):
        if not has_src: return _fail(app, "Chưa có quỹ đạo đã TÍNH khớp PPR hiện hành; hãy bấm NHẬP và TÍNH trước khi CHẠY QĐ", "ĐIỀU KHIỂN")
        return (bool(app.compute_trajectory(sync=True)) and _arm_and_stream()) if _should_run_bg_sync(app, sync) else bool(app.compute_trajectory(sync=False, on_done=lambda ok: _arm_and_stream() if ok else False))
    return _arm_and_stream()
def app_update_hw_status_line(app, rg, diag = None):
    is_open, link = bool(app._is_link_open()), getattr(app, "link", None)
    baud_now = link.active_baud if (is_open and link is not None) else int(_pos_baud_str(getattr(app, "_saved_uart_baud", "")) or rg.DEFAULT_BAUD)
    if not is_open:
        with suppress(Exception):
            if rb_ok := _pos_baud_str(app.baud_var.get()): baud_now = int(rb_ok)
    mode_tag = "Q46" if (app.use_pvt_var.get() and app.use_host_q46_var.get()) else ("PVT" if app.use_pvt_var.get() else "MOVE")
    if is_open and link is not None: is_usb_now = bool(getattr(link, "is_usb_cdc", False))
    else:
        port_raw = ""
        with suppress(Exception): port_raw = str(app.port_var.get() or "").strip()
        is_usb_now = _resolve_port_is_usb_cdc(app, port_raw, extract_com_device(port_raw))
    if isinstance(diag, dict):
        clk_hz = float(diag.get("system_core_clock_hz") or diag.get("system_core_clock") or 550_000_000)
        clk_mhz, cyc_max = int(round(clk_hz / 1e6)), float(diag.get("fill_max_cycles", 0) or 0)
        dma_us, isr_raw = cyc_max / max(1.0, float(clk_mhz)), diag.get("isr_cpu_pct")
        isr_pct = min(100.0, max(0.0, float(isr_raw))) if (isr_raw is not None and math.isfinite(float(isr_raw))) else min(100.0, (100.0 * cyc_max / max(1.0, clk_hz * 0.000320)) + (100.0 * float(diag.get("supervisor_max_cycles", 0) or 0) / max(1.0, clk_hz / max(1.0, float(diag.get("supervisor_max_hz") or diag.get("supervisor_hz") or 1000)))))
        uart_err = sum(int(diag.get(k, 0) or 0) for k in ("uart_rx_framing", "uart_rx_overrun", "uart_rx_noise", "decoder_bad"))
        temp_s = f"{int(diag['mcu_temp_c'])}°C" if diag.get("mcu_temp_c") is not None else "--°C"
        vdda_s = f"{float(diag['vdda_mv']) / 1000.0:.2f}V" if diag.get("vdda_mv") is not None else "--V"
        hw_str = "·".join(lbl_h if diag.get(k_h) is True else (f"{lbl_h}:FAIL" if diag.get(k_h) is False else f"{lbl_h}:?") for lbl_h, k_h in (("CORDIC", "cordic_ok"), ("FMAC", "fmac_ok"), ("MDMA", "mdma_ok"), ("IOComp", "iocomp_ready")))
        if "usb" in str(diag.get("transport_label") or "").lower(): is_usb_now = True
        if is_usb_now:
            usb_parts = [s for cond, s in ((diag.get("usb_dtr") is not None, f"DTR:{1 if diag.get('usb_dtr') else 0}"), (diag.get("usb_rx_total") is not None, f"RX:{int(diag.get('usb_rx_total') or 0)}"), (diag.get("usb_tx_drops") is not None, f"{int(diag.get('usb_tx_drops') or 0)} drop")) if cond]
            link_str = f"USB-C 12 Mbps ({', '.join(usb_parts)})" if usb_parts else "USB-C 12 Mbps"
        else: link_str = f"UART: {baud_now} bps ({uart_err} err)"
    else:
        clk_mhz, dma_us, isr_pct, temp_s, vdda_s, hw_str = 550, 0.0, 0.0, "--°C", "--V", "HW: offline"
        link_str = "USB-C 12 Mbps" if is_usb_now else f"UART: {baud_now} bps (0 err)"
    app.hw_status_var.set(f"H723 @ {clk_mhz}MHz | DMA fill: {dma_us:.1f} µs | ISR CPU: {isr_pct:.1f}% | {link_str} | {temp_s} | {vdda_s} | {hw_str} | {mode_tag}")
def app_record_tracking_sample(app, uptime_ms):
    if not (isinstance(app.last_target, (tuple, list)) and isinstance(app.last_actual, (tuple, list)) and len(app.last_target) == 6 and len(app.last_actual) == 6 and all(math.isfinite(float(v)) for v in (*app.last_target, *app.last_actual))): return
    diffs = [abs(float(app.last_target[i]) - float(app.last_actual[i])) for i in range(6)]
    rms, mx, up_i = math.sqrt(sum(d * d for d in diffs) / 6.0), max(diffs), int(uptime_ms)
    app._last_tracking_rms_deg, app._last_tracking_max_deg = rms, mx
    if bool(getattr(app, "paused", False)):
        if getattr(app, "_mcu_pause_started_ms", None) is None: app._mcu_pause_started_ms = up_i
    else:
        if (p0_ms := getattr(app, "_mcu_pause_started_ms", None)) is not None: app._mcu_paused_total_ms, app._mcu_pause_started_ms = int(getattr(app, "_mcu_paused_total_ms", 0) or 0) + max(0, up_i - int(p0_ms)), None
        t_rel_mcu = max(0.0, float(up_i - (int(app._mcu_t0_ms) if app._mcu_t0_ms is not None else up_i) - int(getattr(app, "_mcu_paused_total_ms", 0) or 0)) * 1e-3)
        active_trk = bool(app.running or app.firmware_moving or app.on)
        with suppress(Exception):
            ring = getattr(app, "_lqr_vib_ring", None)
            if ring is None and active_trk: ring = app._ensure_lqr_vib_ring()
            if ring is not None: ring.push_step_enc(t_rel_mcu, app.last_target, app.last_actual)
            mon = getattr(app, "_vib_monitor", None)
            if mon is None and active_trk: mon = app._ensure_vib_monitor()
            if mon is not None: mon.push(t_rel_mcu, app.last_target, app.last_actual)
    if not app.telemetry_csv_var.get(): return
    app.telemetry_rows.append((up_i, *app.last_target, *app.last_actual))
    if len(app.telemetry_rows) > 5000: del app.telemetry_rows[:1000]
    if app._ensure_telemetry_csv_file() and app._csv_writer is not None:
        dl, dv = (app._last_lqr_diag if isinstance(app._last_lqr_diag, dict) else None), (app._last_vib_diag if isinstance(app._last_vib_diag, dict) else None)
        _fnum = lambda d, k, df, cast: cast(d.get(k, df)) if (d and isinstance(d.get(k), (int, float)) and math.isfinite(float(d.get(k)))) else df
        l_t3 = float(dl["tau_nm"][2]) if (dl and isinstance(dl.get("tau_nm"), (list, tuple)) and len(dl["tau_nm"]) >= 3 and math.isfinite(float(dl["tau_nm"][2]))) else 0.0
        v_rm = max((float(x) for x in (dv.get("vib_rms_deg") or ()) if math.isfinite(float(x))), default=0.0) if dv else 0.0
        line = f"{up_i},{','.join(f'{float(v):.4f}' for v in (*app.last_target, *app.last_actual))},{rms:.4f},{mx:.4f},{_fnum(dl,'mode',-1,int)},{_fnum(dl,'wcet_us',0.0,float):.1f},{l_t3:.3f},{_fnum(dv,'shaper_mode',-1,int)},{_fnum(dv,'res_guard_scale_permille',1000,int)},{v_rm:.4f}\n"
        if not app._csv_writer.write_row(line):
            w_old = app._csv_writer
            if getattr(w_old, "cap_reached", False):
                old_mb = getattr(w_old, "_max_bytes", None)
                app._close_telemetry_csv_writer(fsync=False)
                if (new_p := app._rotate_telemetry_csv_path()) is not None and app._ensure_telemetry_csv_file(max_bytes=old_mb) and app._csv_writer is not None and app._csv_writer.write_row(line): return app._log(f"Đã xoay tệp Telemetry CSV sang {new_p}", "CẤU HÌNH")
                w_old = app._csv_writer or w_old
            err_s = (w_old.last_error if w_old is not None else None) or "Lỗi ghi đĩa"
            app._close_telemetry_csv_writer(fsync=False)
            with suppress(Exception): app.telemetry_csv_var.set(False)
            app._log(f"CẢNH BÁO: Tạm tắt ghi Telemetry CSV do lỗi ghi đĩa: {err_s}", "CẤU HÌNH")
def _coalesce_status_events(raw_evs, is_st, st_key, init_up):
    if sum(1 for e in raw_evs if is_st(e)) <= 64: return raw_evs
    evs, prev_sig, prev_up = [], None, init_up
    for e in raw_evs:
        if is_st(e):
            sig, up = st_key(e[3])
            if prev_sig is not None and sig == prev_sig and up + 100 >= prev_up: evs[-1] = e
            else: evs.append(e)
            prev_sig, prev_up = (None if (prev_up >= 0 and up + 100 < prev_up) else sig), up
        else:
            evs.append(e)
            prev_sig = None
    return evs
def app_poll_once(app, rg):
    app_poll_bg_jobs(app)
    cur_cid = getattr(app.link, "_conn_id", None) if app.link is not None else None
    app._pending_status_ui_uptime = app._pending_status_live_stamp = None
    _stale = lambda ev, idx: (len(ev) > idx and ev[idx] is not None and cur_cid is not None and int(ev[idx]) != int(cur_cid))
    _is_st = lambda e: e[0] == "packet" and int(e[1]) == rg.STATUS
    _st_key = lambda pl: (((pl[4], pl[5], pl[54] & 0xE0, pl[55]) if len(pl) >= 56 else ((pl[4], pl[5]) if len(pl) >= 6 else None)), (int.from_bytes(pl[:4], "little") if len(pl) >= 4 else -1))
    init_up = -1 if getattr(app, "_last_mcu_uptime_ms", None) is None else int(app._last_mcu_uptime_ms)
    rec = getattr(app, "_diag_recorder", None)
    rec_on = bool(rec is not None and rec.active)
    vib_rec_on = bool(callable(fn_va := getattr(app, "_vib_measure_is_active", None)) and fn_va())
    keep_all_st = rec_on or vib_rec_on
    raw_evs = _drain_q(app.events)
    evs = raw_evs if keep_all_st else _coalesce_status_events(raw_evs, _is_st, _st_key, init_up)
    last_st_idx, t_poll0, st_handled, last_h_sig, last_h_up = next((i for i in range(len(evs) - 1, -1, -1) if _is_st(evs[i])), -1), time.perf_counter(), 0, None, init_up
    for idx_e, ev in enumerate(evs):
        tag = ev[0]
        if tag == "disconnect" and not _stale(ev, 2):
            if rec_on: rec.on_event("DISCONNECT", str(ev[1]))
            app._pending_status_ui_uptime = app._pending_status_live_stamp = None
            if app.connected or (app.link is not None and app.link.is_open): app._handle_link_drop(str(ev[1]))
            break
        elif tag == "motion_ack" and app.connected and not _stale(ev, 5):
            app.last_ping_ack_ts = max(app.last_ping_ack_ts, float(ev[4]))
            if app.link.consume_bg_stream_done() and not app.paused and not app.pausing:
                if rec_on: rec.on_event("STREAM_DONE", f"motion_ack seq={int(ev[2])}", stamp=ev[4])
                _finish_motion_if_idle(app, defer_ui=False)
        elif tag == "stream_nack" and app.connected and not _stale(ev, 5):
            if rec_on: rec.on_event("STREAM_NACK", f"seq={int(ev[2])} kind=0x{int(ev[6]) if len(ev) > 6 else int(rg.MOVE):02X} code={int(ev[3][0]) if ev[3] else -1}", stamp=ev[4])
            app.last_ping_ack_ts = max(app.last_ping_ack_ts, float(ev[4]))
            _handle_stream_nack_ui(app, rg, int(ev[2]), ev[3], int(ev[6]) if len(ev) > 6 else rg.MOVE)
        elif tag == "packet" and app.connected and not _stale(ev, 5):
            is_st = int(ev[1]) == rg.STATUS
            if is_st and not keep_all_st:
                cur_sig, cur_up = _st_key(ev[3])
                if idx_e != last_st_idx and (st_handled >= 64 or (st_handled > 0 and (time.perf_counter() - t_poll0) > 0.0045)) and cur_sig is not None and cur_sig == last_h_sig and cur_up + 100 >= last_h_up: continue
                last_h_sig, last_h_up = cur_sig, cur_up
            app._handle_packet(ev[1], ev[2], ev[3], ev[4], defer_status_ui=is_st)
            st_handled += int(is_st)
            cur_cid = getattr(app.link, "_conn_id", None) if app.link is not None else None
        elif tag == "stream_retry" and not _stale(ev, 2):
            if rec_on: rec.on_event("STREAM_RETRY", str(ev[1]))
            app._log(str(ev[1]), "UART")
        elif tag == "stream_abort" and not _stale(ev, 2):
            if rec_on: rec.on_event("STREAM_ABORT", str(ev[1]))
            _abort_motion_ui(app, rg, str(ev[1]), "AN TOÀN")
            msg_l, flt_i = str(ev[1]).lower(), int(getattr(app, "faults", 0) or 0)
            if ((not app.on) or (not app.brake_released) or bool(flt_i & 0x40) or ("tắt on" in msg_l) or ("e-stop" in msg_l)) and callable(fn_fr := getattr(app, "_sync_feed_reset_on_mcu_stop", None)): fn_fr()
        elif tag == "ctrl_retry_exhausted" and not _stale(ev, 4):
            k_ex, s_ex = int(ev[1]), int(ev[2])
            if rec_on: rec.on_event("CTRL_TIMEOUT", f"kind=0x{k_ex:02X} seq={s_ex} retries={int(ev[3])}")
            app.pending.pop(s_ex, None)
            if k_ex == rg.HOME and app.set_home_seq == s_ex:
                _clear_home_origin_pending(app, restore_origin=True)
                app._sync_control_buttons_ui()
            elif (spec := next((sp for sp in _CFG_PENDING_SPECS if getattr(rg, sp[0]) == k_ex), None)) is not None and getattr(app, spec[1], None) in (None, s_ex):
                setattr(app, spec[1], None)
                if spec[2] is not None:
                    setattr(app, spec[2], True)
                    if app._is_link_open(): getattr(app, spec[6])(silent=True)
            app._log(f"CẢNH BÁO: Lệnh điều khiển 0x{k_ex:02X} (seq {s_ex}) quá hạn ACK sau {int(ev[3])} lần thử lại", "UART")
    if app._pending_status_ui_uptime is not None and app.connected:
        up_ms, app._pending_status_ui_uptime = app._pending_status_ui_uptime, None
        app._flush_status_ui_once(up_ms)
    if not app.connected: return
    if not app.link.is_open: return app._handle_link_drop("Cổng COM đã đóng")
    now_s = time.monotonic()
    try:
        app.link.check_inflight_timeouts(now_s)
        app.link.check_ctrl_retries(now_s)
    except Exception as exc:
        if isinstance(exc, OSError) or type(exc).__name__ in ("SerialException", "SerialTimeoutException"): return app._handle_link_drop(f"Lỗi truyền lại UART: {_fmt_err_vi(app, exc, 'truyền lại cổng COM')}")
    if (now_s - max(app._last_ping_tx_ts, float(getattr(app.link, "last_ping_tx_ts", 0.0) or 0.0))) >= 0.12:
        app._last_ping_tx_ts = now_s
        app._send_packet(rg.PING, b"")
    if bool(app.lqr_autopoll_var.get()) and (now_s - app._last_diag_poll_ts) >= 0.25:
        app._last_diag_poll_ts = now_s
        with suppress(Exception):
            app._send_packet(rg.CMD_LQR_DIAG, b"")
            app._send_packet(rg.CMD_VIB_DIAG, b"")
    if rec_on and (now_s - float(getattr(app, "_last_diag_0a_poll_ts", 0.0) or 0.0)) >= 0.50:
        app._last_diag_0a_poll_ts = now_s
        with suppress(Exception): app._send_packet(rg.DIAGNOSTIC, b"")
    last_rx = max(app.last_status_ts, app.last_ping_ack_ts, float(getattr(app.link, "last_rx_ts", 0.0) or 0.0))
    wd_stale = (((now_s - last_rx) > app._link_watchdog_timeout_s) if last_rx > 0.0 else ((now_s - app._connected_at_ts) > max(3.0, app._link_watchdog_timeout_s))) if app._connected_at_ts > 0.0 else False
    app._watchdog_miss_count = (app._watchdog_miss_count + 1) if wd_stale else 0
    if app._watchdog_miss_count >= 2:
        app._watchdog_miss_count = 0
        app._handle_link_drop("Quá hạn phản hồi STATUS/PING từ STM32")
def _send_home_origin_cmd(app, rg, angles_deg, is_origin, tag, fmt):
    verb = "ĐẶT GỐC" if is_origin else "LƯU GÓC"
    if not _check_guards(app, tag, ((not app._is_link_open(), f"Chưa kết nối COM: không gửi lệnh {verb} xuống STM32"), (app.set_home_seq is not None, f"Đang chờ STM32 xác nhận lệnh {verb} trước đó — bỏ qua bấm lặp"), (not app.brake_released or not app.on, f"Chưa {verb}: hãy bật EN1..EN6 → mở PHANH → bật ON trước khi {'đặt gốc' if is_origin else 'đồng bộ góc'}"), (bool(_blocking_faults(app)), f"Chưa {verb}: đang có cảnh báo ALM/E-STOP chưa xử lý"))): return False
    steps = _clamp_target_steps_in_limits(angles_deg, app.scales)
    if (seq := app._send_packet(rg.HOME, rg._proto.home_payload(steps))) is None: return False
    app.set_home_seq, app._pending_home_steps, app._pending_home_angles, app._pending_home_is_origin = int(seq), steps, angles_deg, is_origin
    return _log_ok(app, f"Đã gửi {verb} ({', '.join(format(v, fmt) for v in angles_deg)})° (HOME 24-byte, seq {seq}) tới STM32", tag)
def app_set_home_origin(app, rg):
    return _fail(app, "Chưa ĐẶT GỐC: robot đang chạy hoặc đang tạm dừng chuyển động", "ĐIỀU KHIỂN") if app._is_motion_busy() else _send_home_origin_cmd(app, rg, rg.HOME_ANGLE, True, "ĐIỀU KHIỂN", "g")
def app_save_current_angle_as_origin(app, rg, angles_deg=None):
    if app._is_motion_busy(): return _fail(app, "Chưa LƯU GÓC: robot đang chạy, tạm dừng hoặc còn lệnh trong hàng đợi", "CHẠY TAY")
    try: q_cur = app._parse_theta_entries(angles_deg)
    except ValueError as exc: return _fail(app, f"Không thể LƯU GÓC: {exc}", "CHẠY TAY")
    return _send_home_origin_cmd(app, rg, q_cur, False, "CHẠY TAY", ".4f")
def app_pause_motion(app, rg):
    if not _check_guards(app, "ĐIỀU KHIỂN", ((not app._is_link_open(), "Chưa kết nối COM: không gửi lệnh TẠM DỪNG"), (app.pause_seq is not None, "Đang chờ STM32 xác nhận lệnh TẠM DỪNG trước đó — bỏ qua bấm lặp"), (not app.on or not app.brake_released, "Chỉ TẠM DỪNG khi hệ thống đang bật ON và mở PHANH"), ((not app.running and not app.firmware_moving) or app.paused or app.pausing, "Chỉ TẠM DỪNG khi robot đang chạy quỹ đạo hoặc chạy tay"))):
        app._sync_control_buttons_ui()
        return False
    if not app.firmware_moving and not getattr(app.link, "is_streaming", False) and (app.arm_seq is not None or app._motion_defer_after_id is not None or app._deferred_motion_payload is not None):
        _abort_motion_ui(app, rg, "Đã hủy lệnh chuyển động đang chờ ACK ARM (không gửi PAUSE xuống STM32)" if app.arm_seq is not None else "Đã hủy lệnh chuyển động trong pha chờ nhả phanh PB14 (không gửi PAUSE xuống STM32)", "ĐIỀU KHIỂN")
        return True
    app._pause_cleared_until = 0.0
    app.link.set_paused(True)
    if (seq := app._send_packet(rg.PAUSE, app._pack_pause_caps_payload())) is None:
        app.link.set_paused(False)
        app._sync_control_buttons_ui()
        return False
    now_t = time.monotonic()
    app.pause_seq, app.resume_seq, app.pausing, app._pause_latched_until, app._pause_sent_ts, app._resume_sent_ts = int(seq), None, True, now_t + 0.5, now_t, 0.0
    return _sync_ret(app, f"Đã gửi lệnh TẠM DỪNG chuyển động tại chỗ (PAUSE seq {seq})", "ĐIỀU KHIỂN", True)
def app_resume_motion(app, rg):
    if not _check_guards(app, "ĐIỀU KHIỂN", ((not app._is_link_open(), "Chưa kết nối COM: không gửi lệnh TIẾP TỤC"), (app.resume_seq is not None, "Đang chờ STM32 xác nhận lệnh TIẾP TỤC trước đó — bỏ qua bấm lặp"), (not app.paused and not app.pausing, "Chưa có chuyển động đang tạm dừng để TIẾP TỤC"))):
        app._sync_control_buttons_ui()
        return False
    if not app.brake_released or not app.on:
        app._clear_motion_and_pause_state()
        return _sync_ret(app, "CHẶN TIẾP TỤC: Cần giữ mở PHANH (PB14) và bật ON", "ĐIỀU KHIỂN")
    if _blocking_faults(app): return _fail(app, "CHẶN TIẾP TỤC: Đang có cảnh báo ALM/E-STOP chưa xử lý", "ĐIỀU KHIỂN")
    if (seq := app._send_packet(rg.RESUME, b"")) is None: return False
    app.resume_seq, app.pause_seq, app._pause_latched_until, app._resume_sent_ts, app._pause_sent_ts = int(seq), None, 0.0, time.monotonic(), 0.0
    return _log_ok(app, f"Đã gửi lệnh TIẾP TỤC chuyển động (RESUME seq {seq})", "ĐIỀU KHIỂN")
def __getattr__(name):
    if name.startswith(("ISA_", "FONT_", "PA7_", "LQR_", "VIB_")): return getattr(_hmi, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
