"""Kiểm chứng LENH 09c: sai số cung s chuẩn TOPP (|dZ| <= 0,020 mm, |dXY| <= 0,050 mm),
đối chứng 1 phần dt=20 ms, lượng tử bước STEP và cổng B1 Z <= 1,60 mm / B3x.

Không ghi đè `results/A3_kiem_lenh09b_da_phan.csv`. Xuất kết quả mới tại
`TOOL_TICH_HOP/results/A3_kiem_lenh09c_cung_s.csv`.
"""
from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")

import csv
import gc
from pathlib import Path
import sys
import time
from typing import Any, Dict, List, Tuple

import numpy as np

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.dieu_khien import (
    DEFAULT_MAX_ACCEL,
    DEFAULT_MAX_RATE,
    PEN_DOWN_S_DXY_MAX_MM,
    PEN_DOWN_S_DZ_MAX_MM,
    SCALES_STEP_PER_DEG,
    _load_giao_dien_modules,
    kiem_tra_quy_dao,
    tao_quy_dao_kem_hien_thi,
)
from tich_hop.kiem_move_firmware import kiem_tra_points_firmware
from tich_hop.lap_lich_khong_deu import MAX_SEGMENTS_TIMER4, do_sai_so_but_xuong_theo_s


CASES: List[Tuple[str, str, float]] = [
    ("A", "A", 40.0),
    ("HOA", "HOA", 40.0),
    ("HOA_QUA", "HOA QUẢ", 40.0),
    ("B1", "ABCDE GYIKL MNOPR", 32.0),
    ("B2", "ĐÔ VUI AN CƠM XIN", 28.0),
    ("B3", "C UB Ă XODT ĐNÔĐƯ", 31.0),
    ("B4", "MAÔS KVĂĐ P TD Ư", 38.0),
    ("B5", "ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ", 31.0),
    ("B6", "ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ", 25.0),
    ("B7", "ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ", 31.0),
    ("B8", "QUÊ HƯƠNG", 40.0),
    ("B9", "HỌC HỎI", 40.0),
    ("B10", "TIẾNG VIỆT", 35.0),
    ("B11", "ĐẸP NGÃ VÀ", 33.0),
    ("B12", "HOA QUẢ", 40.0),
]

REF_1P20_IDS = {"A", "HOA", "HOA_QUA", "B1", "B10"}


def main() -> int:
    mods = _load_giao_dien_modules()
    traj = mods["trajectory"]
    dh = mods["dh_thuan"]
    rates = [int(DEFAULT_MAX_RATE)] * 6
    accels = [int(DEFAULT_MAX_ACCEL)] * 6

    out_csv = TOOL_ROOT / "results" / "A3_kiem_lenh09c_cung_s.csv"
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    rows: List[Dict[str, Any]] = []

    for cid, text, u in CASES:
        t0 = time.perf_counter()
        qd, ht = tao_quy_dao_kem_hien_thi(text, co_chu_mm=u)
        kh = kiem_tra_quy_dao(qd)
        fw = kiem_tra_points_firmware(
            kh.points,
            SCALES_STEP_PER_DEG,
            step_limit_hz=kh.max_rate,
            accel_limit_hz_s=kh.max_accel,
        )

        n1, n2, _ = kh.phase_points
        i0 = max(0, int(n1) - 1) if n2 > 0 else 0
        i1 = min(kh.n_points, i0 + int(n2)) if n2 > 0 else kh.n_points
        pts_d2 = kh.points_goc[i0:i1]
        m_s = do_sai_so_but_xuong_theo_s(qd, pts_d2, dh_thuan=dh)

        dz_s = round(float(m_s["max_dz_but_xuong_mm"]), 6)
        dxy_s = round(float(m_s["max_dxy_but_xuong_mm"]), 6)
        dz_q = round(float(m_s["max_dz_step_quant_mm"]), 5)
        dxy_q = round(float(m_s["max_dxy_step_quant_mm"]), 5)
        dat_cung_s = bool(dz_s <= PEN_DOWN_S_DZ_MAX_MM and dxy_s <= PEN_DOWN_S_DXY_MAX_MM)

        cac_phan = (kh.info or {}).get("cac_phan") or []
        so_phan = int((kh.info or {}).get("so_phan", 1) or 1)
        moves_per_part = [int(p["so_move"]) for p in cac_phan] if cac_phan else [int(kh.n_segments)]
        max_mv_phan = max(moves_per_part)
        dts_ms = sorted(set(float(p["dt_us"]) / 1000.0 for p in cac_phan)) if cac_phan else [kh.dt_us_thuc_te / 1000.0]

        # Đối chứng 1 phần ở dt = 20 ms
        ref_status = "KHONG_DOI_CHUNG"
        ref_segs = ""
        ref_dz_s = ""
        ref_dxy_s = ""
        ref_dz_q = ""
        ref_dxy_q = ""
        if cid in REF_1P20_IDS:
            pts_in = np.column_stack([qd.t_s - qd.t_s[0], qd.q_deg])
            try:
                p20_raw, _ = traj.fit_timing(
                    pts_in, SCALES_STEP_PER_DEG, interval_us=20000, max_rate=rates, max_accel=accels
                )
                p20 = np.asarray(p20_raw, dtype=np.float64)
                m20 = do_sai_so_but_xuong_theo_s(qd, p20, dh_thuan=dh)
                ref_status = "OK_1P_20MS"
                ref_segs = str(len(p20) - 1)
                ref_dz_s = str(round(float(m20["max_dz_but_xuong_mm"]), 6))
                ref_dxy_s = str(round(float(m20["max_dxy_but_xuong_mm"]), 6))
                ref_dz_q = str(round(float(m20["max_dz_step_quant_mm"]), 5))
                ref_dxy_q = str(round(float(m20["max_dxy_step_quant_mm"]), 5))
            except Exception as exc_ref:
                ref_status = f"ERR:{exc_ref}"

        b1 = ht.get("b1") or {}
        b3x = ht.get("b3x") or {}
        compose_b1_z = (qd.meta.get("compose_summary") or {}).get("b1_z_max_mm")
        b1_assessed = bool(b1.get("spline_assessed", False))
        b1_xy_max = round(float((b1.get("xy_mm") or {}).get("max", -1.0)), 4) if b1.get("xy_mm") else -1.0
        b1_z_max = round(float((b1.get("z_mm") or {}).get("max", -1.0)), 4) if b1.get("z_mm") else -1.0
        b1_ax_max = round(float((b1.get("axis_deg") or {}).get("max", -1.0)), 3) if b1.get("axis_deg") else -1.0
        b3x_p95 = round(float(b3x.get("p95", -1.0)), 3) if b3x.get("p95") is not None else -1.0
        b3x_max = round(float(b3x.get("max", -1.0)), 3) if b3x.get("max") is not None else -1.0

        dat_b3x = b3x.get("meets_v31_target")
        dat_b1_z_1p6 = b1.get("passes_z_1p6")
        dat_c6_v31 = ht.get("dat_c6_v31")
        dat_dieu_khien = (
            kh.ok
            and (not bool((kh.info or {}).get("vuot_timer4")))
            and (max_mv_phan <= MAX_SEGMENTS_TIMER4)
            and fw.ok
            and dat_cung_s
        )
        dt_wall = time.perf_counter() - t0
        row = {
            "bai_id": cid,
            "chuoi": text,
            "u_mm": u,
            "so_phan": so_phan,
            "so_diem_cat_trong_net": int((kh.info or {}).get("so_diem_cat_trong_net", 0) or 0),
            "max_move_phan": max_mv_phan,
            "tong_move": int(kh.n_segments),
            "cac_dt_ms": ";".join(f"{x:g}" for x in dts_ms),
            "d2_s": round(float(kh.phase_durations_s[1]), 2),
            "fw_move_loi": int(fw.so_loi),
            "max_dz_s_mm": dz_s,
            "max_dxy_s_mm": dxy_s,
            "dat_cung_s": dat_cung_s,
            "max_dz_step_quant_mm": dz_q,
            "max_dxy_step_quant_mm": dxy_q,
            "ref_1p20_status": ref_status,
            "ref_1p20_segs": ref_segs,
            "ref_1p20_dz_s_mm": ref_dz_s,
            "ref_1p20_dxy_s_mm": ref_dxy_s,
            "ref_1p20_dz_q_mm": ref_dz_q,
            "ref_1p20_dxy_q_mm": ref_dxy_q,
            "compose_b1_z_mm": round(float(compose_b1_z), 4) if compose_b1_z is not None else -1.0,
            "b1_spline_assessed": b1_assessed,
            "b1_xy_max_mm": b1_xy_max,
            "b1_z_max_mm": b1_z_max,
            "b1_ax_max_deg": b1_ax_max,
            "b3x_p95_deg": b3x_p95,
            "b3x_max_deg": b3x_max,
            "dat_b3x": dat_b3x,
            "dat_b1_z_1p6": dat_b1_z_1p6,
            "dat_c6_v31": dat_c6_v31,
            "dat_dieu_khien_cung_s": dat_dieu_khien,
            "elapsed_s": round(dt_wall, 2),
        }
        rows.append(row)
        print(
            f"{cid:8s} u={u:4.1f} parts={so_phan:2d} cut_in={row['so_diem_cat_trong_net']:2d} "
            f"max_mv={max_mv_phan:5d} dt={row['cac_dt_ms']:16s} d2={row['d2_s']:8.2f}s "
            f"dz_s={dz_s:.5f} dxy_s={dxy_s:.5f} dat_s={dat_cung_s} "
            f"B1_Z={b1_z_max:.3f} B1_ax={b1_ax_max:.2f} c6_v31={dat_c6_v31} ({dt_wall:.1f}s)",
            flush=True,
        )
        del qd, ht, kh
        gc.collect()

    fieldnames = list(rows[0].keys()) if rows else []
    with out_csv.open("w", encoding="utf-8-sig", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    n_pass_s = sum(1 for r in rows if r["dat_dieu_khien_cung_s"])
    print(f"SAVED: {out_csv} ({len(rows)} rows, dat_dieu_khien_cung_s={n_pass_s}/{len(rows)})")
    return 0 if n_pass_s == len(rows) else 1


if __name__ == "__main__":
    raise SystemExit(main())
