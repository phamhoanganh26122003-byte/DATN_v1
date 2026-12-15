"""Kiểm chứng đủ 5 bước LENH 09b dưới thông số mặc định (V42.5, fit_timing, 50/10, tỉ lệ chữ Việt BẬT).

Chạy tuần tự từng bài để tiết kiệm RAM, xuất bảng CSV tại
`TOOL_TICH_HOP/results/A3_kiem_lenh09b_da_phan.csv`.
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
import tempfile
import time
from typing import Any, Dict, List, Tuple

import numpy as np

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.dieu_khien import (
    SCALES_STEP_PER_DEG,
    _load_giao_dien_modules,
    kiem_tra_quy_dao,
    tao_quy_dao_kem_hien_thi,
)
from tich_hop.kiem_move_firmware import kiem_tra_points_firmware
from tich_hop.lap_lich_khong_deu import MAX_SEGMENTS_TIMER4
from tich_hop.lqg.gains import DEFAULT_LQG_V2_HEADER, DEFAULT_LQR_HEADER, doc_he_so, doc_he_so_lqr
from tich_hop.lqg.mo_phong import mo_phong_3_che_do
from tich_hop.xuat_excel import xuat_quydao_ra_xlsx


CASES: List[Tuple[str, str, float]] = [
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


def _do_lech_hinh_hoc_but_xuong(mods: Dict[str, Any], qd: Any, kh: Any) -> Tuple[float, float]:
    """Đo max |dZ| và |dXY| (mm) trên pha d2 bút xuống do lượng tử hóa bước STEP (MOVE)."""
    dh = mods["dh_thuan"]
    n1, n2, _ = kh.phase_points
    i0 = max(0, int(n1) - 1) if n2 > 0 else 0
    i1 = min(kh.n_points, i0 + int(n2)) if n2 > 0 else kh.n_points
    pts_d2 = kh.points_goc[i0:i1]
    pd_plan = np.asarray(kh.but_xuong_planned[i0:i1], dtype=bool)
    if not np.any(pd_plan):
        return 0.0, 0.0

    sc = np.asarray(SCALES_STEP_PER_DEG, dtype=np.float64)
    q_cont = np.asarray(pts_d2[pd_plan, 1:7], dtype=np.float64)
    q_quant = np.rint(q_cont * sc[None, :]) / sc[None, :]
    xyz_cont = dh.fk_batch(np.radians(q_cont))
    xyz_quant = dh.fk_batch(np.radians(q_quant))
    diff = np.abs(xyz_quant - xyz_cont)
    d_z = float(np.max(diff[:, 2]))
    d_xy = float(np.max(np.hypot(diff[:, 0], diff[:, 1])))
    return round(d_z, 5), round(d_xy, 5)


def _mo_phong_khong_tran_ram(
    q_rad: np.ndarray,
    t_arr: np.ndarray,
    pd_arr: Any,
    gains_lqg: Dict[str, Any],
    lqr_gains: Dict[str, Any],
) -> Tuple[float, float, float]:
    """Chạy mo_phong_3_che_do toàn pha; tự động chia khối 120s khi chuỗi quá dài để không tràn RAM."""
    import math

    try:
        sim = mo_phong_3_che_do(
            q_rad,
            t_arr,
            gains=gains_lqg,
            lqr_gains=lqr_gains,
            but_xuong=pd_arr if (pd_arr is not None and np.any(pd_arr)) else None,
            bu_truoc=False,
            use_tau_lqg=False,
            quantize=True,
            vi_buoc=2,
            luu_lich_su=False,
        )
        return (
            float(sim["KHONG"]["metrics"]["TCP_RMS_mm"]),
            float(sim["LQR"]["metrics"]["TCP_RMS_mm"]),
            float(sim["LQG"]["metrics"]["TCP_RMS_mm"]),
        )
    except MemoryError:
        gc.collect()
        dur_total = float(t_arr[-1] - t_arr[0])
        blk_s = 120.0
        n_blks = max(1, int(math.ceil(dur_total / blk_s)))
        acc: Dict[str, List[Tuple[float, int]]] = {"KHONG": [], "LQR": [], "LQG": []}
        for b_idx in range(n_blks):
            tb0 = b_idx * blk_s
            tb1 = min(dur_total, (b_idx + 1) * blk_s)
            if tb1 - tb0 <= 1e-6:
                continue
            j0 = max(0, int(np.searchsorted(t_arr, tb0, side="left")))
            j1 = min(len(t_arr), int(np.searchsorted(t_arr, tb1, side="right")))
            if j1 - j0 < 2:
                continue
            sb = mo_phong_3_che_do(
                q_rad[j0:j1],
                t_arr[j0:j1] - t_arr[j0],
                gains=gains_lqg,
                lqr_gains=lqr_gains,
                but_xuong=pd_arr[j0:j1] if (pd_arr is not None and np.any(pd_arr[j0:j1])) else None,
                bu_truoc=False,
                use_tau_lqg=False,
                quantize=True,
                vi_buoc=2,
                luu_lich_su=False,
            )
            for mk in ("KHONG", "LQR", "LQG"):
                m = sb[mk]["metrics"]
                w = int(m.get("n_pen_down_samples", m.get("n_samples", j1 - j0)) or 1)
                acc[mk].append((float(m["TCP_RMS_mm"]), w))
            del sb
            gc.collect()

        def _rms_agg(items: List[Tuple[float, int]]) -> float:
            w_tot = sum(w for _, w in items) or 1
            return float(np.sqrt(sum((v * v) * w for v, w in items) / w_tot))

        return _rms_agg(acc["KHONG"]), _rms_agg(acc["LQR"]), _rms_agg(acc["LQG"])


def main() -> int:
    mods = _load_giao_dien_modules()
    gains_lqg = doc_he_so(DEFAULT_LQG_V2_HEADER)
    lqr_gains = doc_he_so_lqr(DEFAULT_LQR_HEADER)
    out_csv = TOOL_ROOT / "results" / "A3_kiem_lenh09b_da_phan.csv"
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    rows: List[Dict[str, Any]] = []

    with tempfile.TemporaryDirectory() as tmp_dir:
        tmp_p = Path(tmp_dir)
        for cid, text, u in CASES:
            t0 = time.perf_counter()
            qd, ht = tao_quy_dao_kem_hien_thi(text, co_chu_mm=u)
            ik_ok = bool((qd.meta.get("ik") or {}).get("ok", True))
            tl_meta = qd.meta.get("ti_le_chu_viet") or {}
            tv_ok = not bool((tl_meta.get("canh_bao_tam_voi") or {}).get("vuot_tam_voi"))
            b1 = ht.get("b1") or {}
            b3x = ht.get("b3x") or {}

            kh = kiem_tra_quy_dao(qd)
            fw = kiem_tra_points_firmware(
                kh.points,
                SCALES_STEP_PER_DEG,
                step_limit_hz=kh.max_rate,
                accel_limit_hz_s=kh.max_accel,
            )
            cac_phan = (kh.info or {}).get("cac_phan") or []
            so_phan = int((kh.info or {}).get("so_phan", 1) or 1)
            moves_per_part = [int(p["so_move"]) for p in cac_phan] if cac_phan else [int(kh.n_segments)]
            max_mv_phan = max(moves_per_part)
            dts_ms = sorted(set(float(p["dt_us"]) / 1000.0 for p in cac_phan)) if cac_phan else [kh.dt_us_thuc_te / 1000.0]

            dz_max, dxy_max = _do_lech_hinh_hoc_but_xuong(mods, qd, kh)

            # Bước 4: mô phỏng toàn pha d2 (tự chia khối 120s nếu gặp MemoryError)
            n1, n2, _ = kh.phase_points
            i0 = max(0, int(n1) - 1) if n2 > 0 else 0
            i1 = min(kh.n_points, i0 + int(n2)) if n2 > 0 else kh.n_points
            pts_sim = kh.points_goc[i0:i1]
            pd_sim = kh.but_xuong_planned[i0:i1]
            rms_0, rms_lqr, rms_lqg = _mo_phong_khong_tran_ram(
                np.radians(pts_sim[:, 1:7]),
                pts_sim[:, 0] - pts_sim[0, 0],
                pd_sim,
                gains_lqg,
                lqr_gains,
            )

            # Bước 5: Xuất Excel & kiểm đọc ngược <= 1e-6 mm
            ex_res = xuat_quydao_ra_xlsx(qd, tmp_p / f"{cid}.xlsx")

            dat_all = (
                ik_ok
                and tv_ok
                and kh.ok
                and (not bool(kh.info.get("vuot_timer4")))
                and (max_mv_phan <= MAX_SEGMENTS_TIMER4)
                and fw.ok
                and bool(b3x.get("meets_v31_target"))
                and bool(ex_res.get("ok"))
                and float(ex_res.get("max_xyz_mm", 1.0)) <= 1e-6
            )
            dt_wall = time.perf_counter() - t0
            row = {
                "bai_id": cid,
                "chuoi": text,
                "u_mm": u,
                "so_phan": so_phan,
                "so_move_moi_phan": ";".join(str(x) for x in moves_per_part),
                "max_move_phan": max_mv_phan,
                "tong_move": int(kh.n_segments),
                "cac_dt_ms": ";".join(f"{x:g}" for x in dts_ms),
                "d2_s": round(float(kh.phase_durations_s[1]), 2),
                "tong_thoi_gian_s": round(float(kh.duration_s), 2),
                "fw_move_loi": int(fw.so_loi),
                "max_dZ_mm": dz_max,
                "max_dXY_mm": dxy_max,
                "b1_xy_max_mm": round(float((b1.get("xy_mm") or {}).get("max", -1.0)), 4),
                "b1_z_max_mm": round(float((b1.get("z_mm") or {}).get("max", -1.0)), 4),
                "b1_ax_max_deg": round(float((b1.get("axis_deg") or {}).get("max", -1.0)), 3),
                "b3x_p95_deg": round(float(b3x.get("p95", -1.0)), 3),
                "b3x_max_deg": round(float(b3x.get("max", -1.0)), 3),
                "dat_v31": bool(b3x.get("meets_v31_target")),
                "tcp_rms_khong_mm": round(rms_0, 4),
                "tcp_rms_lqr_mm": round(rms_lqr, 4),
                "tcp_rms_lqg_mm": round(rms_lqg, 4),
                "excel_err_mm": float(ex_res.get("max_xyz_mm", 0.0)),
                "dat_5_buoc": bool(dat_all),
                "elapsed_s": round(dt_wall, 2),
            }
            rows.append(row)
            print(
                f"{cid:8s} u={u:4.1f} parts={so_phan:2d} max_mv={max_mv_phan:5d} "
                f"dt={row['cac_dt_ms']:10s} d2={row['d2_s']:7.2f}s fw_err={fw.so_loi} "
                f"dZ={dz_max:.4f} dXY={dxy_max:.4f} B3x_max={row['b3x_max_deg']:.3f} "
                f"TCP_0={rms_0:.4f} TCP_LQR={rms_lqr:.4f} dat={dat_all} ({dt_wall:.1f}s)",
                flush=True,
            )
            del qd, ht, kh
            gc.collect()

    fieldnames = list(rows[0].keys()) if rows else []
    with out_csv.open("w", encoding="utf-8-sig", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    print(f"SAVED: {out_csv} ({len(rows)} rows, passed={sum(1 for r in rows if r['dat_5_buoc'])}/{len(rows)})")
    return 0 if all(r["dat_5_buoc"] for r in rows) else 1


if __name__ == "__main__":
    raise SystemExit(main())
