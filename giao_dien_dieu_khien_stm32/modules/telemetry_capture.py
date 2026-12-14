# v314
"""Bounded asynchronous logging of packets received by the serial decoder,
with automatic file-count retention and resilient recovery for runtime telemetry in du_lieu/."""
import json
from pathlib import Path
import queue
import threading
import time

DEFAULT_MAX_TELEMETRY_FILES = 20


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
    if len(entries) <= limit:
        return 0
    for entry in entries:
        try:
            if excl_resolved is not None and entry.resolve() == excl_resolved:
                continue
            candidates.append((entry.stat().st_mtime_ns, entry.name, entry))
        except OSError:
            continue
    if len(candidates) <= limit:
        return 0
    candidates.sort()
    removed = 0
    for _, _, old_file in candidates[: len(candidates) - limit]:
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
    """Đọc tệp .jsonl trong du_lieu/ theo luồng O(1) qua iter_capture_records, tự động lọc và giải mã
    các bản ghi STATUS (kèm DIAGNOSTIC nếu có) thành dict cấu trúc sẵn sàng nạp lại lên
    3D/Đồ thị; an toàn với cả tệp rỗng, không tồn tại hoặc cắt dở giữa chừng."""
    from .protocol import (
        DIAGNOSTIC,
        LEGACY_STATUS_STRUCT,
        RX_DIAG_STRUCT,
        STATUS,
        STATUS_STRUCT,
        parse_rx_diagnostics,
        parse_status,
    )

    metadata = None
    end_summary = None
    uptime_ms = []
    times_s = []
    encoder = []
    commanded = []
    faults = []
    flags = []
    queued = []
    brake_released = []
    alarm_bypassed = []
    rx_overflow = []
    firmware_version = []
    diagnostics = []
    max_dropped_before = 0
    st_size = STATUS_STRUCT.size
    leg_size = LEGACY_STATUS_STRUCT.size
    st_unpack = STATUS_STRUCT.unpack_from
    leg_unpack = LEGACY_STATUS_STRUCT.unpack_from
    diag_size = RX_DIAG_STRUCT.size
    valid_kinds = frozenset((STATUS, "STATUS", DIAGNOSTIC, "DIAGNOSTIC"))
    status_kinds = frozenset((STATUS, "STATUS"))
    diag_kinds = frozenset((DIAGNOSTIC, "DIAGNOSTIC"))
    status_entries = []
    diag_entries = []
    status_append = status_entries.append
    diag_append = diag_entries.append
    fromhex = bytes.fromhex
    prev_host_key = -1.0
    prev_diag_key = -1.0
    need_sort = False
    diag_need_sort = False
    all_have_host_key = True

    idx = 0
    for row in iter_capture_records(path):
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
        if isinstance(payload_hex, (bytes, bytearray, memoryview)):
            raw = payload_hex
        elif isinstance(payload_hex, str) and payload_hex:
            try:
                raw = fromhex(payload_hex)
            except (ValueError, TypeError):
                continue
        else:
            continue
        hm = row.get("host_monotonic")
        if isinstance(hm, (int, float)):
            host_key = float(hm)
            if host_key != host_key or host_key == float("inf") or host_key == float("-inf"):
                host_key = None
                all_have_host_key = False
            else:
                if host_key < prev_host_key:
                    need_sort = True
                prev_host_key = host_key
        else:
            host_key = None
            all_have_host_key = False
        try:
            seq_val = int(row.get("seq", 0) or 0)
        except (ValueError, TypeError):
            seq_val = 0
        if kind in status_kinds:
            rlen = len(raw)
            if rlen == st_size:
                u = st_unpack(raw, 0)
                ver = int(u[16])
                brk = bool(u[15] & 0x8000) if ver >= 9 else (bool(u[1] & 1) if ver >= 1 else bool((u[15] & 0x8000) or (u[1] & 1)))
                rx_ovf = bool((u[15] & 0x0400) or (ver == 0 and (u[15] & 0x0200) and u[1] == 0 and u[2] == 0 and u[0] == 0))
                st = (u[0], u[1], u[2], u[3:9], u[9:15], u[15] & 0xFF, brk, bool(u[15] & 0x4000) if ver >= 10 else False, rx_ovf, ver)
            elif rlen == leg_size:
                u = leg_unpack(raw, 0)
                rx_ovf = bool((u[15] & 0x0400) or ((u[15] & 0x0200) and u[1] == 0 and u[2] == 0 and u[0] == 0))
                st = (u[0], u[1], u[2], u[3:9], u[9:15], u[15] & 0xFF, bool((u[15] & 0x8000) or (u[1] & 1)), False, rx_ovf, 0)
            else:
                continue
            status_append((host_key, cur_idx, seq_val, st))
        elif kind in diag_kinds:
            if len(raw) != diag_size:
                continue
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

    if need_sort and len(status_entries) > 1 and all_have_host_key:
        status_entries.sort(key=lambda item: (item[0], item[1]))
    if diag_need_sort and len(diag_entries) > 1:
        diag_entries.sort(key=lambda item: (item[0], item[1], item[2]))

    t0_ms = None
    up_append = uptime_ms.append
    ts_append = times_s.append
    enc_append = encoder.append
    cmd_append = commanded.append
    flt_append = faults.append
    flg_append = flags.append
    q_append = queued.append
    brk_append = brake_released.append
    byp_append = alarm_bypassed.append
    rxo_append = rx_overflow.append
    fwv_append = firmware_version.append
    for _, _, _, st in status_entries:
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
            return (
                {
                    "uptime_ms": self["uptime_ms"][i],
                    "times_s": self["times_s"][i],
                    "encoder": self["encoder"][i],
                    "commanded": self["commanded"][i],
                    "faults": self["faults"][i],
                    "flags": self["flags"][i],
                    "queued": self["queued"][i],
                    "brake_released": self["brake_released"][i],
                    "alarm_bypassed": self["alarm_bypassed"][i],
                    "rx_overflow": self["rx_overflow"][i],
                    "firmware_version": self["firmware_version"][i],
                }
                for i in range(n_st)
            )

    return _ReplayStreamDict({
        "metadata": metadata,
        "status_count": len(uptime_ms),
        "uptime_ms": uptime_ms,
        "times_s": times_s,
        "encoder": encoder,
        "commanded": commanded,
        "faults": faults,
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


class Capture:
    def __init__(self, path, metadata=None, max_files=DEFAULT_MAX_TELEMETRY_FILES):
        self.path = Path(path)
        self.max_files = max(1, int(max_files))
        self.queue = queue.Queue(maxsize=4096)
        self._q_put_nowait = self.queue.put_nowait
        self._q_get = self.queue.get
        self._q_get_nowait = self.queue.get_nowait
        self._monotonic = time.monotonic
        self.dropped = 0
        self.write_errors = 0
        self.error = None
        self._write_disabled = False
        self._closed = False
        self._io_lock = threading.Lock()
        self._flush_cond = threading.Condition(self._io_lock)
        self._seq_lock = threading.Lock()
        self._enqueued_seq = 0
        self._flushed_seq = 0
        self.stream = None
        self.worker = None
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self.stream = self.path.open('w', encoding='utf-8')
            self._flush_unlocked(json.dumps({'metadata': metadata}, ensure_ascii=False) + '\n')
            if "du_lieu" in self.path.parts:
                self._safe_prune(max(1, self.max_files - 1), exclude=self.path)
            if not self._write_disabled:
                self.worker = threading.Thread(target=self._write, daemon=True)
                self.worker.start()
        except (OSError, ValueError) as exc:
            self._disable_unlocked(exc)
            self.stream = None
        except Exception:
            self._closed = True
            if self.stream is not None:
                try:
                    self.stream.close()
                except OSError:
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

    def _disable_unlocked(self, exc, lost=0):
        """Lỗi I/O (quyền, đĩa đầy, tệp bị khóa): đếm lỗi, đóng tệp êm và chuyển chế độ bỏ qua ghi."""
        self.write_errors += 1
        self.error = str(exc)
        self._write_disabled = True
        self._add_dropped(lost)
        if self.stream is not None:
            try:
                self.stream.close()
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
                stream.write(text)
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
            entry = {
                "kind": kind,
                "seq": seq,
                "payload_hex": p_hex,
                "host_monotonic": received,
                "dropped_before": dropped_snap,
            }
            return self._enqueue_entry(entry)
        except Exception as exc:
            with self._io_lock:
                self.write_errors += 1
                self.error = str(exc)
            return False

    def _write(self):
        try:
            dumps = json.dumps
            q_get = self._q_get
            q_get_nowait = self._q_get_nowait
            while True:
                raw_item = q_get()
                if raw_item is None:
                    break
                if isinstance(raw_item, tuple) and len(raw_item) == 2 and isinstance(raw_item[0], int):
                    max_seq, item = raw_item
                else:
                    max_seq, item = self._flushed_seq + 1, raw_item
                if self._write_disabled:
                    self._add_dropped(1)
                    with self._io_lock:
                        if max_seq > self._flushed_seq:
                            self._flushed_seq = max_seq
                        self._flush_cond.notify_all()
                    continue
                try:
                    lines = [dumps(item, ensure_ascii=False) + '\n']
                except (TypeError, ValueError):
                    lines = [dumps(str(item), ensure_ascii=False) + '\n']
                lines_append = lines.append
                # Gom batch tối đa 64 gói mỗi lần ghi để giảm syscall I/O khi streaming tốc độ cao
                stop_sentinel = False
                for _ in range(63):
                    try:
                        nxt_raw = q_get_nowait()
                    except queue.Empty:
                        break
                    if nxt_raw is None:
                        stop_sentinel = True
                        break
                    if isinstance(nxt_raw, tuple) and len(nxt_raw) == 2 and isinstance(nxt_raw[0], int):
                        nxt_seq, nxt = nxt_raw
                        if nxt_seq > max_seq:
                            max_seq = nxt_seq
                    else:
                        nxt = nxt_raw
                        max_seq += 1
                    if self._write_disabled:
                        self._add_dropped(1)
                        continue
                    try:
                        lines_append(dumps(nxt, ensure_ascii=False) + '\n')
                    except (TypeError, ValueError):
                        lines_append(dumps(str(nxt), ensure_ascii=False) + '\n')
                with self._io_lock:
                    if lines:
                        stream = self.stream
                        if not self._write_disabled and stream is not None:
                            try:
                                stream.write(''.join(lines))
                                stream.flush()
                            except (OSError, ValueError) as exc:
                                self._disable_unlocked(exc, len(lines))
                        else:
                            self._add_dropped(len(lines))
                    if max_seq > self._flushed_seq:
                        self._flushed_seq = max_seq
                    self._flush_cond.notify_all()
                if stop_sentinel:
                    break
            with self._io_lock:
                if not self._write_disabled:
                    with self._seq_lock:
                        dropped_final = self.dropped
                    self._flush_unlocked(
                        dumps(dict(end=True, dropped=dropped_final, write_errors=self.write_errors, host_monotonic=self._monotonic())) + '\n'
                    )
                self._flush_cond.notify_all()
        except (OSError, ValueError) as exc:
            with self._io_lock:
                self._disable_unlocked(exc)
                self._flush_cond.notify_all()
        except Exception as exc:
            with self._io_lock:
                self.error = str(exc)
                self._flush_cond.notify_all()
        finally:
            with self._io_lock:
                if self.stream is not None:
                    try:
                        self.stream.close()
                    except (OSError, ValueError) as exc:
                        self.write_errors += 1
                        self.error = str(exc)
                        self._write_disabled = True
                self._flush_cond.notify_all()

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
                    if item is not None:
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
                    if item is not None:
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
                if item is not None:
                    dropped_on_close += 1
            if dropped_on_close > 0:
                with self._seq_lock:
                    self.dropped += dropped_on_close
            with self._io_lock:
                if self.stream is not None:
                    try:
                        self.stream.close()
                    except (OSError, ValueError) as exc:
                        self.write_errors += 1
                        self.error = str(exc)
                        self._write_disabled = True
        if "du_lieu" in self.path.parts:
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
