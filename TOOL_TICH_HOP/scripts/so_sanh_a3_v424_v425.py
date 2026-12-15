"""Lập bảng đối chiếu từng bài A3 giữa V42.4 và V42.5: results/A3_V424_vs_V425.csv."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

TOOL_ROOT = Path(__file__).resolve().parents[1]
RESULTS_DIR = TOOL_ROOT / "results"

CONFIGS_6: tuple[str, ...] = (
    "KHONG",
    "LQR_v2",
    "LQG_v2_fw",
    "KHONG_BT",
    "LQR_v2_BT",
    "LQG_v2_fw_BT",
)


def _read_csv_map(path: Path) -> Dict[str, Dict[str, str]]:
    with path.open("r", encoding="utf-8-sig", newline="") as fh:
        rows = list(csv.DictReader(fh))
    return {r["id"]: r for r in rows}


def _read_meta(path: Path) -> Dict[str, Any]:
    if not path.is_file():
        return {}
    return json.loads(path.read_text(encoding="utf-8"))


def lap_bang_so_sanh(
    v424_csv: Path = RESULTS_DIR / "A3_so_sanh_12_bai.csv",
    v425_csv: Path = RESULTS_DIR / "A3_so_sanh_12_bai_V425.csv",
    out_csv: Path = RESULTS_DIR / "A3_V424_vs_V425.csv",
    meta24_path: Path = RESULTS_DIR / "A3_meta.json",
    meta25_path: Path = RESULTS_DIR / "A3_meta_V425.json",
) -> List[Dict[str, Any]]:
    """So sánh đủ 12 bài × 6 cấu hình + so_phan + dt_us + chunk_s + thời gian lập lịch giữa V42.4 và V42.5."""
    m24 = _read_csv_map(v424_csv)
    m25 = _read_csv_map(v425_csv)
    meta24 = _read_meta(meta24_path)
    meta25 = _read_meta(meta25_path)

    chunk24_def = float((meta24.get("lap_lich") or {}).get("chunk_s", 60.0))
    chunk25_def = float((meta25.get("lap_lich") or {}).get("chunk_s", 60.0))
    chunk24_map = meta24.get("chunk_s_theo_bai") or {}
    chunk25_map = meta25.get("chunk_s_theo_bai") or {}
    diff_chunk_mm = float((meta25.get("kiem_chung_chia_khoi") or meta24.get("kiem_chung_chia_khoi") or {}).get("abs_diff_load_mm", 0.004652))

    luu_y_tham_khao = (
        f"V42.4 & V42.5 đều chia khối chunk_s={chunk25_def:.1f}s (lệch chia khối đo được {diff_chunk_mm:.4f} mm "
        f"~0,0047 mm trên phép thử 48s); khác quỹ đạo & thời gian lập lịch nên so sánh RMS chỉ mang tính tham khảo "
        f"(mô hình tuyến tính, tham số k_nom/khối lượng giả định)."
    )

    ordered_ids = [f"B{i}" for i in range(1, 13)]
    out_rows: List[Dict[str, Any]] = []

    for bid in ordered_ids:
        if bid not in m24 or bid not in m25:
            raise KeyError(f"Thiếu bài {bid} trong {v424_csv.name} hoặc {v425_csv.name}")
        r24 = m24[bid]
        r25 = m25[bid]

        sp24 = int(r24["so_phan"])
        sp25 = int(r25["so_phan"])
        dt_us24 = int(r24["dt_us_lap_lich"])
        dt_us25 = int(r25["dt_us_lap_lich"])
        dt24 = int(round(dt_us24 / 1000.0))
        dt25 = int(round(dt_us25 / 1000.0))
        cs24 = float(chunk24_map.get(bid, chunk24_def))
        cs25 = float(chunk25_map.get(bid, chunk25_def))
        t24 = float(r24["t_lap_lich_s"])
        t25 = float(r25["t_lap_lich_s"])

        row: Dict[str, Any] = {
            "id": bid,
            "chuoi": r25["chuoi"],
            "co_chu_mm": float(r25["co_chu_mm"]),
            "so_phan_V424": sp24,
            "so_phan_V425": sp25,
            "delta_so_phan": sp25 - sp24,
            "dt_us_V424": dt_us24,
            "dt_us_V425": dt_us25,
            "dt_ms_V424": dt24,
            "dt_ms_V425": dt25,
            "delta_dt_ms": dt25 - dt24,
            "chunk_s_V424": round(cs24, 1),
            "chunk_s_V425": round(cs25, 1),
            "t_lap_lich_V424_s": round(t24, 2),
            "t_lap_lich_V425_s": round(t25, 2),
            "delta_t_s": round(t25 - t24, 2),
            "delta_t_pct": round(100.0 * (t25 - t24) / t24, 2) if t24 > 0 else 0.0,
        }

        xau_di_tags: List[str] = []
        xau_di_bt = False
        for cfg in CONFIGS_6:
            col = f"{cfg}_TCP_RMS_mm"
            v24 = float(r24[col])
            v25 = float(r25[col])
            dv = v25 - v24
            dpct = 100.0 * dv / v24 if v24 > 0 else 0.0
            row[f"{cfg}_V424_mm"] = round(v24, 5)
            row[f"{cfg}_V425_mm"] = round(v25, 5)
            row[f"delta_{cfg}_mm"] = round(dv, 5)
            row[f"delta_{cfg}_pct"] = round(dpct, 2)
            if dv > 0.0005:
                xau_di_tags.append(f"{cfg}:+{dv:.4f}mm(+{dpct:.1f}%)")
                if cfg.endswith("_BT"):
                    xau_di_bt = True

        if dt_us25 > dt_us24:
            xau_di_tags.append(f"dt_us:{dt_us24}->{dt_us25}")
        if t25 - t24 > 10.0:
            xau_di_tags.append(f"T:+{t25 - t24:.1f}s(+{row['delta_t_pct']:.1f}%)")

        row["xau_di_tcp_bt"] = xau_di_bt
        row["xau_di_chi_tiet"] = "; ".join(xau_di_tags) if xau_di_tags else "Không xấu đi"
        row["ghi_chu_so_sanh"] = (
            f"{'Có chỉ số tăng/xấu đi' if xau_di_tags else 'Cải thiện/tương đương'} — {luu_y_tham_khao}"
        )
        out_rows.append(row)

    # Dòng tổng hợp TRUNG_BINH
    avg_row: Dict[str, Any] = {
        "id": "TRUNG_BINH",
        "chuoi": "12 bài chuẩn",
        "co_chu_mm": "",
        "so_phan_V424": round(sum(float(r["so_phan_V424"]) for r in out_rows) / len(out_rows), 2),
        "so_phan_V425": round(sum(float(r["so_phan_V425"]) for r in out_rows) / len(out_rows), 2),
        "delta_so_phan": round(sum(float(r["delta_so_phan"]) for r in out_rows) / len(out_rows), 2),
        "dt_us_V424": round(sum(float(r["dt_us_V424"]) for r in out_rows) / len(out_rows), 1),
        "dt_us_V425": round(sum(float(r["dt_us_V425"]) for r in out_rows) / len(out_rows), 1),
        "dt_ms_V424": round(sum(float(r["dt_ms_V424"]) for r in out_rows) / len(out_rows), 2),
        "dt_ms_V425": round(sum(float(r["dt_ms_V425"]) for r in out_rows) / len(out_rows), 2),
        "delta_dt_ms": round(sum(float(r["delta_dt_ms"]) for r in out_rows) / len(out_rows), 2),
        "chunk_s_V424": round(chunk24_def, 1),
        "chunk_s_V425": round(chunk25_def, 1),
        "t_lap_lich_V424_s": round(sum(float(r["t_lap_lich_V424_s"]) for r in out_rows) / len(out_rows), 2),
        "t_lap_lich_V425_s": round(sum(float(r["t_lap_lich_V425_s"]) for r in out_rows) / len(out_rows), 2),
        "delta_t_s": round(sum(float(r["delta_t_s"]) for r in out_rows) / len(out_rows), 2),
        "delta_t_pct": round(sum(float(r["delta_t_pct"]) for r in out_rows) / len(out_rows), 2),
    }
    for cfg in CONFIGS_6:
        m_v24 = sum(float(r[f"{cfg}_V424_mm"]) for r in out_rows) / len(out_rows)
        m_v25 = sum(float(r[f"{cfg}_V425_mm"]) for r in out_rows) / len(out_rows)
        dm = m_v25 - m_v24
        avg_row[f"{cfg}_V424_mm"] = round(m_v24, 5)
        avg_row[f"{cfg}_V425_mm"] = round(m_v25, 5)
        avg_row[f"delta_{cfg}_mm"] = round(dm, 5)
        avg_row[f"delta_{cfg}_pct"] = round(100.0 * dm / m_v24, 2) if m_v24 > 0 else 0.0

    bad_bt_ids = [r["id"] for r in out_rows if r["xau_di_tcp_bt"]]
    avg_row["xau_di_tcp_bt"] = bool(bad_bt_ids)
    avg_row["xau_di_chi_tiet"] = f"Bài có TCP BT tăng >0.0005mm: {','.join(bad_bt_ids) if bad_bt_ids else 'Không có'}"
    avg_row["ghi_chu_so_sanh"] = luu_y_tham_khao
    out_rows.append(avg_row)

    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with out_csv.open("w", newline="", encoding="utf-8-sig") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(out_rows[0].keys()))
        writer.writeheader()
        writer.writerows(out_rows)
    return out_rows


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Đối chiếu A3 giữa V42.4 và V42.5")
    parser.add_argument("--v424", type=Path, default=RESULTS_DIR / "A3_so_sanh_12_bai.csv")
    parser.add_argument("--v425", type=Path, default=RESULTS_DIR / "A3_so_sanh_12_bai_V425.csv")
    parser.add_argument("--out", type=Path, default=RESULTS_DIR / "A3_V424_vs_V425.csv")
    args = parser.parse_args(argv)
    rows = lap_bang_so_sanh(args.v424, args.v425, args.out)
    print(f"Đã xuất {args.out} ({len(rows)} dòng).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
