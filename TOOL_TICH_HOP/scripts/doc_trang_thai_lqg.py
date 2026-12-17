r"""Đọc trạng thái điều khiển 0x31 -> 0x96 (70 B hoặc 86 B) theo chu kỳ và xuất CSV — LỆNH 17b.

CHỈ chạy khi người dùng truyền rõ `--cong COMx` (tuyệt đối không tự mở cổng COM khi import).

Ví dụ:
    python TOOL_TICH_HOP/scripts/doc_trang_thai_lqg.py --cong COM5 --so-mau 100
"""
from __future__ import annotations

import argparse
import csv
from datetime import datetime
import os
from pathlib import Path
import sys
import time
from typing import Any, Callable, Dict, List, Optional

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
sys.dont_write_bytecode = True

TOOL_ROOT = Path(__file__).resolve().parents[1]
RESULTS_DIR = TOOL_ROOT / "results"
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.stm32_link import (  # noqa: E402
    CTRL_DWT_MHZ,
    ROBOT_CTRL_STATUS_REPLY,
    TelemetryDecoder,
    ctrl_status_v461_frame,
)

CSV_FIELDS: List[str] = (
    [
        "ts_iso",
        "mau",
        "tick",
        "mode",
        "mode_name",
        "apply",
        "max_cycles",
        "max_us",
        "dat_100us",
        "payload_len",
        "alarm_trip_mask",
        "flags",
        "commloss_events",
        "image_b",
        "closed_loop_tripped",
        "residual_comp",
        "iwdg_enabled",
        "commloss_decel_active",
    ]
    + [f"u_{j}" for j in range(6)]
    + [f"hold_{j}" for j in range(6)]
    + [f"e_q_{j}" for j in range(6)]
    + [f"bu_da_phat_{j}" for j in range(6)]
)


def _doc_mot_khung_0x96(
    ser: Any,
    dec: TelemetryDecoder,
    seq: int,
    *,
    timeout_s: float = 0.35,
    clock_fn: Callable[[], float] = time.monotonic,
) -> Optional[Dict[str, Any]]:
    req = ctrl_status_v461_frame(seq=seq)
    ser.write(req)
    deadline = clock_fn() + float(timeout_s)
    while clock_fn() < deadline:
        n_wait = int(getattr(ser, "in_waiting", 0) or 0)
        chunk = ser.read(max(1, n_wait))
        if chunk:
            for item in dec.feed(chunk):
                if item.get("type") == ROBOT_CTRL_STATUS_REPLY:
                    return item
        else:
            break
    # Đọc nốt phần còn lại nếu mock/serial trả hết trong lượt cuối
    n_wait = int(getattr(ser, "in_waiting", 0) or 0)
    if n_wait > 0:
        for item in dec.feed(ser.read(n_wait)):
            if item.get("type") == ROBOT_CTRL_STATUS_REPLY:
                return item
    return None


def poll_trang_thai_lqg_tren_kenh(
    ser: Any,
    csv_path: Path,
    *,
    chu_ky_ms: float = 100.0,
    so_mau: int = 0,
    timeout_s: float = 0.35,
    sleep_fn: Callable[[float], None] = time.sleep,
    clock_fn: Callable[[], float] = time.monotonic,
) -> Dict[str, Any]:
    """Gửi 0x31 định kỳ trên kênh nối tiếp đã mở, giải mã 0x96 (70/86 B), ghi CSV và đánh giá <= 100 us."""
    csv_path = Path(csv_path)
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    dec = TelemetryDecoder()
    period_s = max(0.01, float(chu_ky_ms) / 1000.0)
    max_cyc_peak = 0
    max_us_peak = 0.0
    n_ok = 0
    n_timeout = 0
    seq = 0
    last_item: Optional[Dict[str, Any]] = None

    with csv_path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        writer.writeheader()
        try:
            mau_i = 0
            while so_mau <= 0 or mau_i < int(so_mau):
                t_start = clock_fn()
                mau_i += 1
                item = _doc_mot_khung_0x96(ser, dec, seq, timeout_s=timeout_s, clock_fn=clock_fn)
                seq = (seq + 1) & 0xFF
                if item is None:
                    n_timeout += 1
                    print(f"[{mau_i}] TIMEOUT chờ phản hồi 0x96", flush=True)
                else:
                    n_ok += 1
                    last_item = item
                    cyc = int(item["max_cycles"])
                    max_us = float(item.get("max_us", float(cyc) / CTRL_DWT_MHZ))
                    dat_row = max_us <= 100.0
                    if cyc > max_cyc_peak:
                        max_cyc_peak = cyc
                    if max_us > max_us_peak:
                        max_us_peak = max_us
                    row: Dict[str, Any] = {
                        "ts_iso": datetime.now().isoformat(timespec="milliseconds"),
                        "mau": mau_i,
                        "tick": int(item["tick"]),
                        "mode": int(item["mode"]),
                        "mode_name": str(item["mode_name"]),
                        "apply": int(item["apply"]),
                        "max_cycles": cyc,
                        "max_us": round(max_us, 3),
                        "dat_100us": int(dat_row),
                        "payload_len": int(item.get("payload_len", 70)),
                        "alarm_trip_mask": int(item.get("alarm_trip_mask", 0)),
                        "flags": int(item.get("flags", 0)),
                        "commloss_events": int(item.get("commloss_events", 0)),
                        "image_b": int(bool(item.get("image_b", False))),
                        "closed_loop_tripped": int(bool(item.get("closed_loop_tripped", False))),
                        "residual_comp": int(bool(item.get("residual_comp", False))),
                        "iwdg_enabled": int(bool(item.get("iwdg_enabled", False))),
                        "commloss_decel_active": int(bool(item.get("commloss_decel_active", False))),
                    }
                    for j in range(6):
                        row[f"u_{j}"] = round(float(item["u"][j]), 7)
                        row[f"hold_{j}"] = int(item["hold"][j])
                        row[f"e_q_{j}"] = round(float(item["e_q"][j]), 7)
                        row[f"bu_da_phat_{j}"] = int(item.get("bu_da_phat", [0] * 6)[j])
                    writer.writerow(row)
                    f.flush()
                    if mau_i == 1 or (mau_i % 10 == 0) or (so_mau > 0 and mau_i == so_mau):
                        print(
                            f"[{mau_i}] mode={item['mode_name']} apply={item['apply']} tick={item['tick']} "
                            f"cyc={cyc} ({max_us:.2f} us <= 100: {'ĐẠT' if dat_row else 'KHÔNG ĐẠT'}) "
                            f"flags=0x{int(item.get('flags', 0)):02X} alarm=0x{int(item.get('alarm_trip_mask', 0)):02X}",
                            flush=True,
                        )
                elapsed = clock_fn() - t_start
                rem = period_s - elapsed
                if rem > 0.0 and (so_mau <= 0 or mau_i < int(so_mau)):
                    sleep_fn(rem)
        except KeyboardInterrupt:
            pass

    dat_chung = (n_ok > 0) and (max_us_peak <= 100.0)
    verdict = "ĐẠT" if dat_chung else "KHÔNG ĐẠT"
    print(
        f"KET LUAN 0x96: {verdict} | mau_ok={n_ok}, timeout={n_timeout} | "
        f"max_cycles_peak={max_cyc_peak} ({max_us_peak:.2f} us, nguong <= 100.0 us) | csv={csv_path}",
        flush=True,
    )
    return {
        "ok": dat_chung,
        "verdict": verdict,
        "n_ok": n_ok,
        "n_timeout": n_timeout,
        "max_cycles_peak": max_cyc_peak,
        "max_us_peak": max_us_peak,
        "csv_path": str(csv_path),
        "last_item": last_item,
    }


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Đọc trạng thái LQR/LQG 0x31->0x96 định kỳ (100 ms)")
    parser.add_argument("--cong", required=True, help="Tên cổng COM (bắt buộc, ví dụ COM5)")
    parser.add_argument("--baud", type=int, default=460800, help="Baudrate (mặc định 460800)")
    parser.add_argument("--chu-ky-ms", type=float, default=100.0, help="Chu kỳ hỏi 0x31 (ms, mặc định 100)")
    parser.add_argument("--so-mau", type=int, default=0, help="Số mẫu đọc (0 = chạy đến khi Ctrl+C)")
    parser.add_argument("--timeout-s", type=float, default=0.35, help="Timeout chờ khung 0x96 (s)")
    parser.add_argument("--out", type=str, default="", help="Đường dẫn file CSV đầu ra")
    args = parser.parse_args(argv)

    try:
        import serial  # type: ignore
    except ImportError as exc:
        print(f"Thiếu thư viện pyserial: {exc}", file=sys.stderr)
        return 1

    out_path = (
        Path(args.out)
        if args.out
        else RESULTS_DIR / f"log_0x96_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
    )
    with serial.Serial(
        args.cong, int(args.baud), bytesize=8, parity="N", stopbits=1, timeout=0.05
    ) as ser:
        res = poll_trang_thai_lqg_tren_kenh(
            ser,
            out_path,
            chu_ky_ms=float(args.chu_ky_ms),
            so_mau=int(args.so_mau),
            timeout_s=float(args.timeout_s),
        )
    return 0 if res["ok"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
