# v314
"""Bounded asynchronous logging of packets received by the serial decoder,
with automatic file-count retention and resilient recovery for runtime telemetry in du_lieu/."""
import binascii
import json
import math
from pathlib import Path
import queue
import threading
import time
import weakref

DEFAULT_MAX_TELEMETRY_FILES = 20
DEFAULT_BATCH_LINES = 64
DEFAULT_FLUSH_INTERVAL_S = 1.0
_FLUSH_WAKE = object()
_isfinite = math.isfinite
_FAST_DICT_KEYS = frozenset(("t", "host_monotonic", "kind", "seq", "payload", "payload_hex", "dropped_before"))
_FAST_KIND_STRS = frozenset(("STATUS", "DIAGNOSTIC", "ACK", "NACK", "PING", "APP_VERSION_REPLY", "MOVE", "PVT", "PVT_BATCH", "PVT_Q46", "CMD_LQR_CONFIG", "CMD_LQR_DIAG", "RESP_LQR_DIAG", "LQR_CONFIG", "LQR_DIAG"))


def _try_fast_dict_jsonl(obj: dict):
    """Fast-path JSONL formatter for standard binary packet dicts (0 json.dumps calls)."""
    if not obj or len(obj) > 7:
        return None
    parts = []
    p_app = parts.append
    for k, v in obj.items():
        if k not in _FAST_DICT_KEYS:
            return None
        tv = type(v)
        if k == "kind":
            if tv is int:
                p_app(f'"kind": {v}')
            elif tv is str and v in _FAST_KIND_STRS:
                p_app(f'"kind": "{v}"')
            else:
                return None
        elif k in ("seq", "dropped_before"):
            if tv is not int:
                return None
            p_app(f'"{k}": {v}')
        elif k in ("t", "host_monotonic"):
            if tv is int:
                p_app(f'"{k}": {v}')
            elif tv is float and _isfinite(v):
                p_app(f'"{k}": {v!r}')
            else:
                return None
        elif k == "payload":
            if isinstance(v, (bytes, bytearray, memoryview)):
                p_app(f'"payload": "{v.hex()}"')
            else:
                return None
        elif k == "payload_hex":
            if tv is str and '"' not in v and "\\" not in v and "\n" not in v and "\r" not in v:
                p_app(f'"payload_hex": "{v}"')
            else:
                return None
        else:
            return None
    return "{" + ", ".join(parts) + "}\n"


def _json_default(obj):
    """Chuyển đổi an toàn NumPy ndarray/scalar hoặc kiểu lạ sang dạng chuẩn JSON."""
    if callable(getattr(obj, "tolist", None)):
        try:
            return obj.tolist()
        except Exception:
            pass
    if callable(getattr(obj, "item", None)):
        try:
            return obj.item()
        except Exception:
            pass
    if isinstance(obj, (bytes, bytearray, memoryview)):
        return bytes(obj).hex()
    if isinstance(obj, (set, frozenset, tuple)):
        return list(obj)
    return str(obj)


def _coerce_max_files(max_files):
    try:
        val = int(float(max_files))
        return val if val >= 1 else 1
    except (ValueError, TypeError, OverflowError):
        return DEFAULT_MAX_TELEMETRY_FILES


def prune_telemetry_files(folder, max_files=DEFAULT_MAX_TELEMETRY_FILES, exclude=None):
    """Tự động dọn các tệp run_*.jsonl cũ vượt quá giới hạn max_files trong thư mục telemetry,
    bảo toàn tuyệt đối tệp đang mở ghi (exclude)."""
    folder_path = Path(folder)
    limit = _coerce_max_files(max_files)
    try:
        if not folder_path.is_dir():
            return 0
    except OSError:
        return 0
    try:
        excl_resolved = Path(exclude).resolve() if exclude is not None else None
    except OSError:
        excl_resolved = None
    candidates = []
    try:
        entries = [entry for entry in folder_path.iterdir() if entry.name.startswith("run_") and entry.name.endswith(".jsonl")]
    except OSError:
        return 0
    excluded_count = 0
    for entry in entries:
        try:
            if excl_resolved is not None and entry.resolve() == excl_resolved:
                excluded_count += 1
                continue
            candidates.append((entry.stat().st_mtime_ns, entry.name, entry))
        except OSError:
            continue
    allowed_candidates = max(0, limit - excluded_count)
    if len(candidates) <= allowed_candidates:
        return 0
    candidates.sort()
    removed = 0
    for _, _, old_file in candidates[: len(candidates) - allowed_candidates]:
        try:
            old_file.unlink(missing_ok=True)
            removed += 1
        except OSError:
            pass
    return removed


def iter_capture_records(path, kinds=None, stats=None):
    """Đọc phát lại theo luồng tiết kiệm RAM O(1) cho tệp telemetry .jsonl từ du_lieu/,
    hỗ trợ lọc tùy chọn theo kinds và thống kê dòng hỏng mà không văng ngoại lệ."""
    has_stats = isinstance(stats, dict)
    if has_stats:
        stats.setdefault("malformed_lines", 0)
        stats.setdefault("total_records", 0)
        stats.setdefault("yielded_records", 0)
    kind_set = set(kinds) if kinds is not None else None
    file_path = Path(path)
    try:
        if not file_path.is_file():
            return
    except OSError:
        return
    loads = json.loads
    try:
        with file_path.open("r", encoding="utf-8", errors="replace") as stream:
            for raw_line in stream:
                line = raw_line.strip()
                if not line:
                    continue
                try:
                    row = loads(line)
                except (json.JSONDecodeError, ValueError):
                    if has_stats:
                        stats["malformed_lines"] += 1
                    continue
                if isinstance(row, dict):
                    if has_stats:
                        stats["total_records"] += 1
                    if kind_set is not None and row.get("kind") not in kind_set:
                        continue
                    row_payload_hex = row.get("payload_hex") or row.get("payload")
                    if isinstance(row_payload_hex, str) and "payload_hex" not in row:
                        row["payload_hex"] = row_payload_hex
                    if has_stats:
                        stats["yielded_records"] += 1
                    yield row
                elif has_stats:
                    stats["malformed_lines"] += 1
    except OSError:
        return


def read_capture_records(path):
    """Đọc an toàn tệp telemetry .jsonl từ du_lieu/, tự động bỏ qua dòng ghi dở/hỏng JSON
    (ví dụ mất nguồn đột ngột khi chạy robot thật) mà không văng JSONDecodeError.
    Trả về tuple (metadata, packets, end_summary).
    """
    metadata = None
    packets = []
    end_summary = None
    pkt_append = packets.append
    for row in iter_capture_records(path):
        if "metadata" in row and metadata is None:
            metadata = row["metadata"]
        elif row.get("end") is True:
            end_summary = row
        else:
            pkt_append(row)
    return metadata, packets, end_summary


def replay_capture_status_stream(path):
    """Đọc tệp .jsonl trong du_lieu/ theo luồng an toàn (tự động bật giải mã hàng loạt
    vector hóa parse_status_batch khi các bản ghi STATUS cùng cỡ và đúng thứ tự thời gian),
    lọc và giải mã STATUS (kèm DIAGNOSTIC nếu có) thành dict cấu trúc sẵn sàng nạp lại lên
    3D/Đồ thị; an toàn với cả tệp rỗng, không tồn tại hoặc cắt dở giữa chừng."""
    from .protocol import (
        DIAGNOSTIC,
        LEGACY_STATUS_STRUCT,
        RX_DIAG_STRUCT,
        STATUS,
        STATUS_STRUCT,
        _gnp,
        parse_rx_diagnostics,
        parse_status_batch,
    )

    metadata = None
    end_summary = None
    uptime_ms = []
    times_s = []
    encoder = []
    commanded = []
    faults = []
    estop_tripped = []
    flags = []
    queued = []
    brake_released = []
    alarm_bypassed = []
    rx_overflow = []
    firmware_version = []
    rpy_list = []
    has_rpy = False
    diagnostics = []
    max_dropped_before = 0
    st_size = STATUS_STRUCT.size
    leg_size = LEGACY_STATUS_STRUCT.size
    st_hex_len = st_size * 2
    leg_hex_len = leg_size * 2
    st_unpack = STATUS_STRUCT.unpack_from
    leg_unpack = LEGACY_STATUS_STRUCT.unpack_from
    diag_size = RX_DIAG_STRUCT.size
    valid_kinds = frozenset((STATUS, "STATUS", DIAGNOSTIC, "DIAGNOSTIC"))
    status_kinds = frozenset((STATUS, "STATUS"))
    diag_kinds = frozenset((DIAGNOSTIC, "DIAGNOSTIC"))
    fromhex = bytes.fromhex
    prev_host_key = -1.0
    prev_diag_key = -1.0
    need_sort = False
    diag_need_sort = False
    all_have_host_key = True
    diag_entries = []
    diag_append = diag_entries.append

    file_path = Path(path)
    fast_lane_done = False
    try:
        if file_path.is_file():
            fsize = file_path.stat().st_size
            if fsize == 0:
                rows_iterable = ()
                fast_lane_done = True
            elif fsize <= 67108864:
                raw_file = file_path.read_bytes()
                # Ultra-fast C-bytes lane for standard Capture .jsonl files (0 per-STATUS json.loads & 0 per-line float() calls)
                hex_b_chunks = []
                hb_app = hex_b_chunks.append
                other_b_lines = []
                ob_app = other_b_lines.append
                p_int = b'{"kind": 6, "seq": '
                p_str = b'{"kind": "STATUS", "seq": '
                suf_db0 = b', "dropped_before": 0}'
                tag_ph = b'"payload_hex": "'
                tag_hm = b'", "host_monotonic": '
                prev_hm_b = b""
                prev_dot = -2
                prev_hm_f = -1.0
                fast_ok = True
                fast_sz = 0
                for bln in raw_file.splitlines():
                    if not bln:
                        continue
                    if bln.endswith(b"\r"):
                        bln = bln[:-1]
                        if not bln:
                            continue
                    if (bln.startswith(p_int) or bln.startswith(p_str)) and bln.endswith(suf_db0):
                        i_ph = bln.find(tag_ph, 18)
                        if i_ph > 0:
                            i_end57 = i_ph + 16 + st_hex_len
                            i_end56 = i_ph + 16 + leg_hex_len
                            if bln[i_end57 : i_end57 + 21] == tag_hm:
                                cur_sz = st_size
                                i_end = i_end57
                            elif bln[i_end56 : i_end56 + 21] == tag_hm:
                                cur_sz = leg_size
                                i_end = i_end56
                            else:
                                cur_sz = 0
                                i_end = 0
                            if cur_sz != 0 and (fast_sz == 0 or fast_sz == cur_sz):
                                hm_b = bln[i_end + 21 : -22]
                                dot = hm_b.find(b".")
                                if dot == prev_dot and hm_b >= prev_hm_b and b"e" not in hm_b and b"E" not in hm_b and not hm_b.startswith(b"-"):
                                    prev_hm_b = hm_b
                                    fast_sz = cur_sz
                                    hb_app(bln[i_ph + 16 : i_end])
                                    continue
                                try:
                                    hm_f = float(hm_b)
                                except ValueError:
                                    fast_ok = False
                                    break
                                if _isfinite(hm_f) and hm_f >= prev_hm_f:
                                    prev_hm_f = hm_f
                                    prev_hm_b = hm_b
                                    prev_dot = dot if (dot > 0 and b"e" not in hm_b and b"E" not in hm_b and not hm_b.startswith(b"-")) else -3
                                    fast_sz = cur_sz
                                    hb_app(bln[i_ph + 16 : i_end])
                                    continue
                                fast_ok = False
                                break
                        fast_ok = False
                        break
                    if b'"STATUS"' in bln or b'"kind": 6' in bln or b'"kind":6' in bln:
                        fast_ok = False
                        break
                    ob_app(bln)

                if fast_ok and hex_b_chunks and fast_sz in (st_size, leg_size):
                    try:
                        slab_fast = binascii.unhexlify(b"".join(hex_b_chunks))
                    except (binascii.Error, ValueError):
                        slab_fast = None
                    if slab_fast is not None and len(slab_fast) == len(hex_b_chunks) * fast_sz:
                        loads_fn = json.loads
                        other_idx = 0
                        for ob in other_b_lines:
                            s_ob = ob.strip().decode("utf-8", errors="replace")
                            if not s_ob:
                                continue
                            try:
                                row = loads_fn(s_ob)
                            except (json.JSONDecodeError, ValueError):
                                continue
                            if not isinstance(row, dict):
                                continue
                            if "metadata" in row and metadata is None:
                                metadata = row["metadata"]
                                continue
                            if row.get("end") is True:
                                end_summary = row
                                continue
                            cur_oi = other_idx
                            other_idx += 1
                            db = row.get("dropped_before")
                            if isinstance(db, (int, float)) and not isinstance(db, bool):
                                db_i = int(db)
                                if db_i > max_dropped_before:
                                    max_dropped_before = db_i
                            if row.get("kind") in diag_kinds:
                                ph = row.get("payload_hex") or row.get("payload")
                                if isinstance(ph, str) and ph:
                                    try:
                                        raw_d = fromhex(ph)
                                    except ValueError:
                                        continue
                                elif isinstance(ph, (bytes, bytearray, memoryview)):
                                    raw_d = ph
                                else:
                                    continue
                                if len(raw_d) == diag_size:
                                    try:
                                        diag = parse_rx_diagnostics(raw_d)
                                    except ValueError:
                                        continue
                                    try:
                                        seq_v = int(row.get("seq", 0) or 0)
                                    except (ValueError, TypeError):
                                        seq_v = 0
                                    diag["seq"] = seq_v
                                    hm_v = row.get("host_monotonic")
                                    d_key = float(hm_v) if (isinstance(hm_v, (int, float)) and not isinstance(hm_v, bool) and _isfinite(float(hm_v))) else float("inf")
                                    if d_key < prev_diag_key:
                                        diag_need_sort = True
                                    prev_diag_key = d_key
                                    diag_append((d_key, cur_oi, seq_v, diag))
                        if diag_need_sort and len(diag_entries) > 1:
                            diag_entries.sort(key=lambda item: (item[0], item[1], item[2]))
                        np = _gnp()
                        arrs = parse_status_batch(slab_fast, as_arrays=True, record_size=fast_sz)
                        up_np = arrs["uptime_ms"]
                        uptime_ms = up_np.tolist()
                        times_s = (((up_np.astype(np.uint64) - np.uint64(int(up_np[0]))) & np.uint64(0xFFFFFFFF)).astype(np.float64) * 0.001).tolist()
                        ec = arrs["encoder"]
                        cc = arrs["commanded"]
                        encoder = list(zip(ec[:, 0].tolist(), ec[:, 1].tolist(), ec[:, 2].tolist(), ec[:, 3].tolist(), ec[:, 4].tolist(), ec[:, 5].tolist()))
                        commanded = list(zip(cc[:, 0].tolist(), cc[:, 1].tolist(), cc[:, 2].tolist(), cc[:, 3].tolist(), cc[:, 4].tolist(), cc[:, 5].tolist()))
                        faults = arrs["faults"].tolist()
                        estop_tripped = arrs["estop_tripped"].tolist()
                        flags = arrs["flags"].tolist()
                        queued = arrs["queued"].tolist()
                        brake_released = arrs["brake_released"].tolist()
                        fwv_np = arrs["firmware_version"]
                        alarm_bypassed = ((fwv_np >= 10) & arrs["alarm_bypassed"]).tolist()
                        rx_overflow = arrs["rx_overflow"].tolist()
                        firmware_version = fwv_np.tolist()
                        rows_iterable = ()
                        fast_lane_done = True

                if not fast_lane_done:
                    txt = raw_file.decode("utf-8", errors="replace")
                    clean_lines = [s for s in (ln.strip() for ln in txt.splitlines()) if s]
                    if clean_lines:
                        try:
                            parsed_all = json.loads("[" + ",".join(clean_lines) + "]")
                            rows_iterable = parsed_all if all(isinstance(r, dict) for r in parsed_all) else None
                        except (json.JSONDecodeError, ValueError):
                            rows_iterable = None
                    else:
                        rows_iterable = ()
            else:
                rows_iterable = None
        else:
            rows_iterable = ()
    except OSError:
        rows_iterable = ()

    if rows_iterable is None:
        rows_iterable = iter_capture_records(path)

    raw_status_items = []
    raw_status_append = raw_status_items.append
    hex_only_chunks = []
    hex_chunk_append = hex_only_chunks.append
    all_hex_str = True
    uniform_st_size = 0  # 0 = unset, 57 or 56 = uniform, -1 = mixed

    idx = 0
    for row in rows_iterable:
        if "metadata" in row and metadata is None:
            metadata = row["metadata"]
            continue
        if row.get("end") is True:
            end_summary = row
            continue
        cur_idx = idx
        idx += 1
        db = row.get("dropped_before")
        if isinstance(db, (int, float)) and not isinstance(db, bool):
            db_i = int(db)
            if db_i > max_dropped_before:
                max_dropped_before = db_i
        kind = row.get("kind")
        if kind not in valid_kinds:
            continue
        payload_hex = row.get("payload_hex") or row.get("payload")
        hm = row.get("host_monotonic")
        if isinstance(hm, (int, float)) and not isinstance(hm, bool):
            host_key = float(hm)
            if not _isfinite(host_key):
                host_key = None
                all_have_host_key = False
            else:
                if host_key < prev_host_key:
                    need_sort = True
                prev_host_key = host_key
        else:
            host_key = None
            all_have_host_key = False

        if kind in status_kinds:
            row_rpy = row.get("rpy")
            if row_rpy is not None:
                has_rpy = True
            if isinstance(payload_hex, str) and payload_hex:
                hlen = len(payload_hex)
                if hlen == st_hex_len:
                    rlen = st_size
                elif hlen == leg_hex_len:
                    rlen = leg_size
                else:
                    try:
                        raw_b = fromhex(payload_hex)
                    except (ValueError, TypeError):
                        continue
                    rlen = len(raw_b)
                    if rlen not in (st_size, leg_size):
                        continue
                    all_hex_str = False
                    payload_hex = raw_b
                if all_hex_str:
                    hex_chunk_append(payload_hex)
            elif isinstance(payload_hex, (bytes, bytearray, memoryview)):
                rlen = len(payload_hex)
                if rlen not in (st_size, leg_size):
                    continue
                all_hex_str = False
            else:
                continue

            if uniform_st_size == 0:
                uniform_st_size = rlen
            elif uniform_st_size != rlen:
                uniform_st_size = -1
            raw_status_append((host_key, cur_idx, row, payload_hex, row_rpy))
        elif kind in diag_kinds:
            if isinstance(payload_hex, (bytes, bytearray, memoryview)):
                raw = payload_hex
            elif isinstance(payload_hex, str) and payload_hex:
                try:
                    raw = fromhex(payload_hex)
                except (ValueError, TypeError):
                    continue
            else:
                continue
            if len(raw) != diag_size:
                continue
            try:
                seq_val = int(row.get("seq", 0) or 0)
            except (ValueError, TypeError):
                seq_val = 0
            try:
                diag = parse_rx_diagnostics(raw)
            except ValueError:
                continue
            diag["seq"] = seq_val
            d_key = host_key if host_key is not None else float("inf")
            if d_key < prev_diag_key:
                diag_need_sort = True
            prev_diag_key = d_key
            diag_append((d_key, cur_idx, seq_val, diag))

    if diag_need_sort and len(diag_entries) > 1:
        diag_entries.sort(key=lambda item: (item[0], item[1], item[2]))

    used_fast_batch = False
    if raw_status_items and not (need_sort and len(raw_status_items) > 1 and all_have_host_key) and uniform_st_size in (st_size, leg_size):
        slab = None
        if all_hex_str and len(hex_only_chunks) == len(raw_status_items):
            try:
                slab = bytearray.fromhex("".join(hex_only_chunks))
            except ValueError:
                slab = None
        elif not all_hex_str:
            slab = bytearray()
            slab_ext = slab.extend
            ok_slab = True
            for _, _, _, ph, _ in raw_status_items:
                if isinstance(ph, str):
                    try:
                        b = fromhex(ph)
                    except ValueError:
                        ok_slab = False
                        break
                    if len(b) != uniform_st_size:
                        ok_slab = False
                        break
                    slab_ext(b)
                else:
                    slab_ext(ph)
            if not ok_slab:
                slab = None
        if slab is not None and len(slab) == len(raw_status_items) * uniform_st_size:
            np = _gnp()
            arrs = parse_status_batch(slab, as_arrays=True, record_size=uniform_st_size)
            if arrs and arrs.get("count") == len(raw_status_items):
                up_np = arrs["uptime_ms"]
                uptime_ms = up_np.tolist()
                times_s = (((up_np.astype(np.uint64) - np.uint64(int(up_np[0]))) & np.uint64(0xFFFFFFFF)).astype(np.float64) * 0.001).tolist()
                ec = arrs["encoder"]
                cc = arrs["commanded"]
                encoder = list(zip(ec[:, 0].tolist(), ec[:, 1].tolist(), ec[:, 2].tolist(), ec[:, 3].tolist(), ec[:, 4].tolist(), ec[:, 5].tolist()))
                commanded = list(zip(cc[:, 0].tolist(), cc[:, 1].tolist(), cc[:, 2].tolist(), cc[:, 3].tolist(), cc[:, 4].tolist(), cc[:, 5].tolist()))
                faults = arrs["faults"].tolist()
                estop_tripped = arrs["estop_tripped"].tolist()
                flags = arrs["flags"].tolist()
                queued = arrs["queued"].tolist()
                brake_released = arrs["brake_released"].tolist()
                fwv_np = arrs["firmware_version"]
                alarm_bypassed = ((fwv_np >= 10) & arrs["alarm_bypassed"]).tolist()
                rx_overflow = arrs["rx_overflow"].tolist()
                firmware_version = fwv_np.tolist()
                if has_rpy:
                    rpy_list = [it[4] for it in raw_status_items]
                used_fast_batch = True

    if not used_fast_batch and raw_status_items:
        status_entries = []
        status_append = status_entries.append
        for host_key, cur_idx, row, ph, row_rpy in raw_status_items:
            if isinstance(ph, str):
                try:
                    raw = fromhex(ph)
                except (ValueError, TypeError):
                    continue
            else:
                raw = ph
            rlen = len(raw)
            if rlen == st_size:
                u = st_unpack(raw, 0)
                ver = int(u[16])
                brk = bool(u[15] & 0x8000) if ver >= 9 else (bool(u[1] & 1) if ver >= 1 else bool((u[15] & 0x8000) or (u[1] & 1)))
                rx_ovf = bool((u[15] & 0x0400) or (ver == 0 and (u[15] & 0x0200) and u[1] == 0 and u[2] == 0 and u[0] == 0))
                qv = (u[15] & 0x1F) if ver >= 10 else (u[15] & 0xFF)
                st = (u[0], u[1], u[2], u[3:9], u[9:15], qv, brk, bool(u[15] & 0x4000) if ver >= 10 else False, rx_ovf, ver, bool(u[2] & 0x40), row_rpy)
            elif rlen == leg_size:
                u = leg_unpack(raw, 0)
                rx_ovf = bool((u[15] & 0x0400) or ((u[15] & 0x0200) and u[1] == 0 and u[2] == 0 and u[0] == 0))
                st = (u[0], u[1], u[2], u[3:9], u[9:15], u[15] & 0xFF, bool((u[15] & 0x8000) or (u[1] & 1)), False, rx_ovf, 0, bool(u[2] & 0x40), row_rpy)
            else:
                continue
            status_append((host_key, cur_idx, st))
        if need_sort and len(status_entries) > 1 and all_have_host_key:
            status_entries.sort(key=lambda item: (item[0], item[1]))
        t0_ms = None
        up_append = uptime_ms.append
        ts_append = times_s.append
        enc_append = encoder.append
        cmd_append = commanded.append
        flt_append = faults.append
        est_append = estop_tripped.append
        flg_append = flags.append
        q_append = queued.append
        brk_append = brake_released.append
        byp_append = alarm_bypassed.append
        rxo_append = rx_overflow.append
        fwv_append = firmware_version.append
        rpy_append = rpy_list.append
        for _, _, st in status_entries:
            up = st[0]
            if t0_ms is None:
                t0_ms = up
            up_append(up)
            ts_append(((up - t0_ms) & 0xFFFFFFFF) * 0.001)
            flg_append(st[1])
            flt_append(st[2])
            enc_append(st[3])
            cmd_append(st[4])
            q_append(st[5])
            brk_append(st[6])
            byp_append(st[7])
            rxo_append(st[8])
            fwv_append(st[9])
            est_append(st[10])
            if has_rpy:
                rpy_append(st[11])

    if diag_Entries := diag_entries:
        diagnostics = [item[3] for item in diag_Entries]

    if isinstance(end_summary, dict) and isinstance(end_summary.get("dropped"), int):
        dropped = max(end_summary["dropped"], max_dropped_before)
    else:
        dropped = max_dropped_before

    class _ReplayStreamDict(dict):
        def __iter__(self):
            n_st = len(self.get("uptime_ms", ()))
            if n_st == 0:
                return iter(())
            rpy_seq = self.get("rpy")
            for i in range(n_st):
                item = {
                    "uptime_ms": self["uptime_ms"][i],
                    "times_s": self["times_s"][i],
                    "encoder": self["encoder"][i],
                    "commanded": self["commanded"][i],
                    "faults": self["faults"][i],
                    "estop_tripped": self["estop_tripped"][i],
                    "flags": self["flags"][i],
                    "queued": self["queued"][i],
                    "brake_released": self["brake_released"][i],
                    "alarm_bypassed": self["alarm_bypassed"][i],
                    "rx_overflow": self["rx_overflow"][i],
                    "firmware_version": self["firmware_version"][i],
                }
                if rpy_seq is not None:
                    item["rpy"] = rpy_seq[i]
                yield item

    out = _ReplayStreamDict({
        "metadata": metadata,
        "status_count": len(uptime_ms),
        "uptime_ms": uptime_ms,
        "times_s": times_s,
        "encoder": encoder,
        "commanded": commanded,
        "faults": faults,
        "estop_tripped": estop_tripped,
        "flags": flags,
        "queued": queued,
        "brake_released": brake_released,
        "alarm_bypassed": alarm_bypassed,
        "rx_overflow": rx_overflow,
        "firmware_version": firmware_version,
        "diagnostics": diagnostics,
        "diagnostics_count": len(diagnostics),
        "dropped": dropped,
        "complete": end_summary is not None,
    })
    if has_rpy:
        out["rpy"] = rpy_list
    return out


class Capture:
    def __init__(
        self,
        path,
        metadata=None,
        max_files=DEFAULT_MAX_TELEMETRY_FILES,
        batch_size=DEFAULT_BATCH_LINES,
        flush_interval_s=DEFAULT_FLUSH_INTERVAL_S,
    ):
        self.path = Path(path)
        self.max_files = max(1, int(max_files))
        self.batch_size = max(1, int(batch_size))
        self.flush_interval_s = max(0.01, float(flush_interval_s))
        self.queue = queue.Queue(maxsize=4096)
        self._q_put_nowait = self.queue.put_nowait
        self._monotonic = time.monotonic
        self.dropped = 0
        self.write_errors = 0
        self.flush_batches = 0
        self.error = None
        self._write_disabled = False
        self._closed = False
        self._io_lock = threading.Lock()
        self._write_op_lock = threading.Lock()
        self._flush_cond = threading.Condition(self._io_lock)
        self._seq_lock = threading.Lock()
        self._enqueued_seq = 0
        self._flushed_seq = 0
        self._flush_req_seq = 0
        self.stream = None
        self.worker = None
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self.stream = self.path.open('w', encoding='utf-8')
            self._flush_unlocked(json.dumps({'metadata': metadata}, ensure_ascii=False, default=_json_default) + '\n')
            self._safe_prune(self.max_files, exclude=self.path)
            if not self._write_disabled:
                self.worker = threading.Thread(
                    target=Capture._write_weak,
                    args=(weakref.ref(self), self.queue, self.batch_size, self.flush_interval_s, self._monotonic),
                    daemon=True,
                )
                self.worker.start()
        except (OSError, ValueError) as exc:
            self._disable_unlocked(exc)
            self.stream = None
        except Exception:
            self._closed = True
            st = self.stream
            self.stream = None
            if st is not None:
                try:
                    st.close()
                except (OSError, ValueError):
                    pass
            raise

    @property
    def closed(self):
        return self._closed

    @property
    def disk_disabled(self):
        return self._write_disabled

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        try:
            self.close()
        except Exception:
            pass
        return False

    def stop(self):
        return self.close()

    def __del__(self):
        try:
            if not getattr(self, "_closed", True):
                self.close()
        except Exception:
            pass

    def _disable_unlocked(self, exc, lost=0):
        """Lỗi I/O (quyền, đĩa đầy, tệp bị khóa): đếm lỗi, đóng tệp êm và chuyển chế độ bỏ qua ghi."""
        self.write_errors += 1
        self.error = str(exc)
        self._write_disabled = True
        self._add_dropped(lost)
        st = self.stream
        self.stream = None
        if st is not None:
            try:
                st.close()
            except (OSError, ValueError):
                pass

    def _add_dropped(self, count=1):
        if count <= 0:
            return
        with self._seq_lock:
            self.dropped += int(count)

    def _safe_prune(self, max_files, exclude=None):
        try:
            return prune_telemetry_files(self.path.parent, max_files=max_files, exclude=exclude)
        except (OSError, ValueError):
            return 0

    def _flush_unlocked(self, text=None):
        stream = self.stream
        if self._write_disabled or stream is None or getattr(stream, "closed", False):
            if text:
                self._add_dropped(text.count('\n'))
            return False
        try:
            if text:
                with self._write_op_lock:
                    stream.write(text)
                    stream.flush()
            else:
                with self._write_op_lock:
                    stream.flush()
            return True
        except (OSError, ValueError) as exc:
            self._disable_unlocked(exc, text.count('\n') if text else 0)
            return False

    def _enqueue_entry(self, entry):
        with self._seq_lock:
            seq = self._enqueued_seq + 1
            try:
                self._q_put_nowait((seq, entry))
                self._enqueued_seq = seq
                return True
            except queue.Full:
                self.dropped += 1
                return False

    def flush(self, timeout: float = 0.5):
        if self._closed or self._write_disabled:
            return False
        with self._seq_lock:
            target_seq = self._enqueued_seq
        with self._io_lock:
            ok = True
            if self.worker is not None and self.worker.is_alive():
                if target_seq > self._flushed_seq:
                    if target_seq > self._flush_req_seq:
                        self._flush_req_seq = target_seq
                    if self.queue.qsize() == 0:
                        try:
                            self._q_put_nowait(_FLUSH_WAKE)
                        except queue.Full:
                            pass
                ok = bool(self._flush_cond.wait_for(
                    lambda: (self._flushed_seq >= target_seq) or self._write_disabled or self._closed,
                    timeout=max(0.01, float(timeout)),
                ))
            if not ok or self._write_disabled or self._closed or self._flushed_seq < target_seq:
                return False
            return self._flush_unlocked()

    def record(self, kind, seq=0, payload=b"", received=None):
        """Không bao giờ ném ngoại lệ ra luồng UART: mọi lỗi chỉ tăng bộ đếm dropped/write_errors."""
        try:
            return self._record(kind, seq, payload, received)
        except Exception:
            self._add_dropped(1)
            return False

    def _record(self, kind, seq, payload, received):
        if self._closed:
            return False
        if self._write_disabled:
            self._add_dropped(1)
            return False
        if isinstance(kind, float) and isinstance(payload, (int, float)) and isinstance(received, (bytes, bytearray, memoryview)):
            received, kind, seq, payload = kind, seq, int(payload), received
        if isinstance(kind, dict):
            entry = dict(kind)
            if "host_monotonic" not in entry:
                entry["host_monotonic"] = self._monotonic() if received is None else received
            if "dropped_before" not in entry:
                with self._seq_lock:
                    entry["dropped_before"] = self.dropped
            return self._enqueue_entry(entry)
        return bool(self.packet(kind, seq, payload, self._monotonic() if received is None else received))

    def packet(self, kind, seq, payload, received):
        if self._closed:
            return False
        if self._write_disabled:
            self._add_dropped(1)
            return False
        try:
            if isinstance(payload, (bytes, bytearray, memoryview)):
                p_hex = payload.hex()
            else:
                mv = memoryview(payload)
                try:
                    p_hex = mv.hex()
                finally:
                    mv.release()
            with self._seq_lock:
                dropped_snap = self.dropped
            if (
                (type(kind) is int or (type(kind) is str and kind in _FAST_KIND_STRS))
                and type(seq) is int
                and (type(received) is int or (type(received) is float and _isfinite(received)))
            ):
                return self._enqueue_entry((kind, seq, p_hex, received, dropped_snap))
            entry = {
                "kind": kind,
                "seq": seq,
                "payload_hex": p_hex,
                "host_monotonic": received,
                "dropped_before": dropped_snap,
            }
            return self._enqueue_entry(entry)
        except Exception as exc:
            self._add_dropped(1)
            with self._io_lock:
                self.write_errors += 1
                self.error = str(exc)
            return False

    def _write(self):
        Capture._write_weak(weakref.ref(self), self.queue, self.batch_size, self.flush_interval_s, self._monotonic)

    @staticmethod
    def _write_weak(self_ref, q, batch_limit, flush_iv, mono):
        cap = None
        try:
            dumps = json.dumps
            q_get = q.get
            q_get_nowait = q.get_nowait
            pending_lines = []
            pending_append = pending_lines.append
            pending_max_seq = 0
            last_flush_mono = mono()

            def _serialize_line(obj):
                tobj = type(obj)
                if tobj is tuple and len(obj) == 5:
                    k0 = obj[0]
                    k_json = f'"{k0}"' if type(k0) is str else f"{k0}"
                    return f'{{"kind": {k_json}, "seq": {obj[1]}, "payload_hex": "{obj[2]}", "host_monotonic": {obj[3]!r}, "dropped_before": {obj[4]}}}\n'
                if tobj is dict:
                    fast_ln = _try_fast_dict_jsonl(obj)
                    if fast_ln is not None:
                        return fast_ln
                try:
                    return dumps(obj, ensure_ascii=False, default=_json_default) + '\n'
                except (TypeError, ValueError):
                    return dumps(str(obj), ensure_ascii=False, default=_json_default) + '\n'

            def _commit_pending(c):
                nonlocal last_flush_mono
                n_lines = len(pending_lines)
                if c is None:
                    pending_lines.clear()
                    last_flush_mono = mono()
                    return
                if n_lines == 0:
                    with c._io_lock:
                        if pending_max_seq > c._flushed_seq:
                            c._flushed_seq = pending_max_seq
                        c._flush_cond.notify_all()
                    last_flush_mono = mono()
                    return
                payload_str = ''.join(pending_lines)
                pending_lines.clear()
                with c._io_lock:
                    stream = c.stream
                    disabled = c._write_disabled
                if not disabled and stream is not None:
                    write_exc = None
                    try:
                        with c._write_op_lock:
                            stream.write(payload_str)
                            stream.flush()
                    except (OSError, ValueError) as exc:
                        write_exc = exc
                    with c._io_lock:
                        if write_exc is not None:
                            if not c._write_disabled:
                                c._disable_unlocked(write_exc, n_lines)
                            else:
                                c._add_dropped(n_lines)
                        else:
                            c.flush_batches += 1
                        if pending_max_seq > c._flushed_seq:
                            c._flushed_seq = pending_max_seq
                        c._flush_cond.notify_all()
                else:
                    c._add_dropped(n_lines)
                    with c._io_lock:
                        if pending_max_seq > c._flushed_seq:
                            c._flushed_seq = pending_max_seq
                        c._flush_cond.notify_all()
                last_flush_mono = mono()

            def _ingest_item(c, raw_obj):
                nonlocal pending_max_seq
                if isinstance(raw_obj, tuple) and len(raw_obj) == 2 and isinstance(raw_obj[0], int):
                    seq_i, item_i = raw_obj
                    if seq_i > pending_max_seq:
                        pending_max_seq = seq_i
                else:
                    item_i = raw_obj
                    flushed_cur = c._flushed_seq if c is not None else 0
                    pending_max_seq = max(pending_max_seq, flushed_cur) + 1
                if c is None:
                    return
                if c._write_disabled:
                    c._add_dropped(1)
                    return
                pending_append(_serialize_line(item_i))

            while True:
                cap = None
                if not pending_lines:
                    raw_item = q_get()
                else:
                    rem_wait = (last_flush_mono + flush_iv) - mono()
                    if rem_wait <= 0.0:
                        cap = self_ref()
                        _commit_pending(cap)
                        cap = None
                        continue
                    try:
                        raw_item = q_get(timeout=rem_wait)
                    except queue.Empty:
                        cap = self_ref()
                        _commit_pending(cap)
                        cap = None
                        continue
                cap = self_ref()
                if raw_item is None or cap is None:
                    _commit_pending(cap)
                    break
                force_flush = (raw_item is _FLUSH_WAKE)
                if not force_flush:
                    if not pending_lines:
                        last_flush_mono = mono()
                    _ingest_item(cap, raw_item)
                stop_sentinel = False
                while len(pending_lines) < batch_limit:
                    try:
                        nxt_raw = q_get_nowait()
                    except queue.Empty:
                        break
                    if nxt_raw is None:
                        stop_sentinel = True
                        break
                    if nxt_raw is _FLUSH_WAKE:
                        force_flush = True
                        continue
                    if not pending_lines:
                        last_flush_mono = mono()
                    _ingest_item(cap, nxt_raw)
                req_seq = cap._flush_req_seq
                if (
                    stop_sentinel
                    or force_flush
                    or len(pending_lines) >= batch_limit
                    or (req_seq > cap._flushed_seq and pending_max_seq >= req_seq)
                    or (pending_lines and (mono() - last_flush_mono) >= flush_iv)
                ):
                    _commit_pending(cap)
                elif cap._write_disabled and pending_max_seq > cap._flushed_seq:
                    _commit_pending(cap)
                if stop_sentinel:
                    break
                cap = None
            if cap is None:
                cap = self_ref()
            if cap is not None:
                with cap._io_lock:
                    if not cap._write_disabled:
                        with cap._seq_lock:
                            dropped_final = cap.dropped
                        cap._flush_unlocked(
                            dumps(dict(end=True, dropped=dropped_final, write_errors=cap.write_errors, host_monotonic=cap._monotonic()), default=_json_default) + '\n'
                        )
                    cap._flush_cond.notify_all()
        except (OSError, ValueError) as exc:
            cap = self_ref()
            if cap is not None:
                with cap._io_lock:
                    cap._disable_unlocked(exc)
                    cap._flush_cond.notify_all()
        except Exception as exc:
            cap = self_ref()
            if cap is not None:
                with cap._io_lock:
                    cap.error = str(exc)
                    cap._flush_cond.notify_all()
        finally:
            cap = self_ref()
            if cap is not None:
                with cap._io_lock:
                    st = cap.stream
                    cap.stream = None
                    if st is not None:
                        try:
                            st.close()
                        except (OSError, ValueError) as exc:
                            cap.write_errors += 1
                            cap.error = str(exc)
                            cap._write_disabled = True
                    cap._flush_cond.notify_all()
            cap = None

    @property
    def has_io_error(self):
        return bool(self.write_errors > 0 or self.error is not None)

    def get_health_status(self):
        with self._io_lock:
            err = self.error
            w_err = int(self.write_errors)
            disabled = bool(self._write_disabled)
        with self._seq_lock:
            drp = int(self.dropped)
        return {
            "ok": bool(w_err == 0 and err is None),
            "write_errors": w_err,
            "dropped": drp,
            "error": err,
            "disk_disabled": disabled,
        }

    def close(self):
        if self._closed:
            with self._io_lock:
                err = self.error
                w_err = self.write_errors
            if err and w_err == 0:
                raise RuntimeError(err)
            return self.get_health_status()
        self._closed = True
        if self.worker is not None:
            try:
                self.queue.put(None, timeout=2)
            except queue.Full:
                dropped_on_close = 0
                while True:
                    try:
                        item = self.queue.get_nowait()
                    except queue.Empty:
                        break
                    if item is not None and item is not _FLUSH_WAKE:
                        dropped_on_close += 1
                if dropped_on_close > 0:
                    with self._seq_lock:
                        self.dropped += dropped_on_close
                try:
                    self.queue.put(None, timeout=2)
                except queue.Full:
                    pass
            self.worker.join(2)
            if self.worker.is_alive():
                dropped_on_close = 0
                while True:
                    try:
                        item = self.queue.get_nowait()
                    except queue.Empty:
                        break
                    if item is not None and item is not _FLUSH_WAKE:
                        dropped_on_close += 1
                if dropped_on_close > 0:
                    with self._seq_lock:
                        self.dropped += dropped_on_close
        else:
            dropped_on_close = 0
            while True:
                try:
                    item = self.queue.get_nowait()
                except queue.Empty:
                    break
                if item is not None and item is not _FLUSH_WAKE:
                    dropped_on_close += 1
            if dropped_on_close > 0:
                with self._seq_lock:
                    self.dropped += dropped_on_close
            with self._io_lock:
                st = self.stream
                self.stream = None
                if st is not None:
                    try:
                        st.close()
                    except (OSError, ValueError) as exc:
                        self.write_errors += 1
                        self.error = str(exc)
                        self._write_disabled = True
        self._safe_prune(self.max_files, exclude=self.path)
        if self.worker is not None and self.worker.is_alive():
            with self._io_lock:
                w_err = self.write_errors
            if w_err == 0:
                raise RuntimeError('Telemetry writer did not finish; keep the log for recovery')
            return self.get_health_status()
        with self._io_lock:
            err = self.error
            w_err = self.write_errors
        if err and w_err == 0:
            raise RuntimeError(err)
        return self.get_health_status()


def replay_capture_lqr_diag_stream(path):
    """Đọc tệp telemetry .jsonl và giải mã tuần tự các gói RESP_LQR_DIAG (0xB1) thành danh sách dict."""
    from .protocol import RESP_LQR_DIAG, unpack_lqr_diag_from

    lqr_kinds = frozenset((RESP_LQR_DIAG, "RESP_LQR_DIAG", "LQR_DIAG"))
    file_path = Path(path)
    results = []
    try:
        if not file_path.is_file():
            return results
        with file_path.open("r", encoding="utf-8", errors="replace") as f:
            for line in f:
                s = line.strip()
                if not s:
                    continue
                try:
                    rec = json.loads(s)
                except Exception:
                    continue
                if not isinstance(rec, dict) or rec.get("kind") not in lqr_kinds:
                    continue
                p_hex = rec.get("payload_hex") or rec.get("payload")
                if not isinstance(p_hex, str) or len(p_hex) < 256:
                    continue
                try:
                    raw = bytes.fromhex(p_hex)
                    d = unpack_lqr_diag_from(raw, 0)
                except Exception:
                    continue
                d["seq"] = int(rec.get("seq", 0))
                d["received"] = float(rec.get("host_monotonic", rec.get("t", 0.0)) or 0.0)
                results.append(d)
    except OSError:
        return results
    return results
