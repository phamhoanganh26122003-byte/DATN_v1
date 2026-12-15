"""Quét tham số mô phỏng vi bước (1, 2, 4, 8, 16) cho bài A và B12 ở 50/10 (CHỈ MÔ PHỎNG).

Không sửa firmware, không đụng tới lệnh MOVE/STEP_LIMIT/ACCEL/Timer4.
Xuất: TOOL_TICH_HOP/results/A2_vi_buoc_mo_phong.csv
"""
from __future__ import annotations

import csv
import gc
import os
from pathlib import Path
import sys
import time
from typing import Any, Dict, List, Tuple

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
sys.dont_write_bytecode = True

import numpy as np

TOOL_ROOT = Path(__file__).resolve().parents[1]
RESULTS_DIR = TOOL_ROOT / "results"
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.dieu_khien import kiem_tra_quy_dao  # noqa: E402
from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402
from tich_hop.lqg.gains import DEFAULT_LQG_V2_HEADER, DEFAULT_LQR_HEADER, doc_he_so, doc_he_so_lqr  # noqa: E402
from tich_hop.lqg.mo_phong import mo_phong_3_che_do  # noqa: E402

VI_BUOC_LIST: Tuple[int, ...] = (1, 2, 4, 8, 16)
NHIEU_DC_MRAD_LIST: Tuple[float, ...] = (0.0, 1.0, 2.0)
CHU_QUY_CHUAN: Tuple[Tuple[str, str, float, str], ...] = (
    ("A", "A", 40.0, "V42.4"),
    ("B12", "HOA QUẢ", 40.0, "V42.4"),
)

CSV_FIELDS = [
    "bai",
    "chuoi",
    "phien_ban",
    "v_rps",
    "a_rps2",
    "dt_s",
    "dur_s",
    "vi_buoc",
    "step_per_rev_sim",
    "nhieu_dc_mrad",
    "mode",
    "TCP_RMS_mm",
    "TCP_max_mm",
    "pct_cai_thien_vs_KHONG",
    "tong_xung_bu_s",
    "pct_vuot_nguong_tb",
    "pct_vuot_nguong_max",
    "u_RMS_max_mrad",
    "e_q_RMS_mrad",
    "PSD_e_v_max",
    "c_fast_used",
]


def _chuan_bi_pha_viet(chuoi: str, co_chu_mm: float, ver: str, v_rps: float = 50.0, a_rps2: float = 10.0) -> Tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    qd = tao_quy_dao(chuoi, co_chu_mm=co_chu_mm, cfg={"phien_ban_xu_ly_anh": ver, "ti_le_chu_viet": False})
    kh = None
    for dt_s in (0.02, 0.03, 0.04, 0.05, 0.06):
        cand = kiem_tra_quy_dao(qd, v_max_rps=v_rps, a_max_rps2=a_rps2, dt_s=dt_s, che_do_lap_lich="fit_timing", bu_truoc=False)
        if cand.ok:
            kh = cand
            break
    if kh is None or not kh.ok:
        raise RuntimeError(f"Lập lịch thất bại cho {chuoi!r}")
    n1, n2, _ = kh.phase_points
    i0 = max(0, int(n1) - 1) if n2 > 0 else 0
    i1 = min(kh.n_points, i0 + int(n2)) if n2 > 0 else kh.n_points
    pts = kh.points_goc[i0:i1]
    pd_arr = np.ascontiguousarray(kh.but_xuong_planned[i0:i1], dtype=bool)
    t_arr = np.ascontiguousarray(pts[:, 0] - float(pts[0, 0]), dtype=np.float64)
    q_rad = np.ascontiguousarray(np.radians(pts[:, 1:7]), dtype=np.float64)
    return t_arr, q_rad, pd_arr, float(kh.dt_s)


def run_sweep(out_csv: Path = RESULTS_DIR / "A2_vi_buoc_mo_phong.csv") -> List[Dict[str, Any]]:
    g2 = doc_he_so(DEFAULT_LQG_V2_HEADER)
    lqr2 = doc_he_so_lqr(DEFAULT_LQR_HEADER)
    rows: List[Dict[str, Any]] = []
    t_start_all = time.perf_counter()

    for bai, chuoi, co_mm, ver in CHU_QUY_CHUAN:
        t_arr, q_rad, pd_arr, dt_s = _chuan_bi_pha_viet(chuoi, co_mm, ver, v_rps=50.0, a_rps2=10.0)
        dur_s = float(t_arr[-1] - t_arr[0])
        print(f"[CHUAN BI] {bai} ({chuoi!r}, {ver}): dt_s={dt_s}, dur_s={dur_s:.2f}s, n_pts={len(t_arr)}", flush=True)

        for vb in VI_BUOC_LIST:
            for dist_mrad in NHIEU_DC_MRAD_LIST:
                dist_vec = np.full(6, dist_mrad * 1e-3, dtype=np.float64) if dist_mrad > 0.0 else None
                t0 = time.perf_counter()
                res = mo_phong_3_che_do(
                    q_rad,
                    t_arr,
                    gains=g2,
                    lqr_gains=lqr2,
                    but_xuong=pd_arr,
                    bu_truoc=False,
                    use_tau_lqg=False,
                    quantize=True,
                    delay_s=0.00048,
                    mass_scale=1.0,
                    k_scale=1.0,
                    motor_disturb_rad=dist_vec,
                    vi_buoc=vb,
                    luu_lich_su=False,
                    use_c_fast=True,
                )
                elapsed = time.perf_counter() - t0
                khong_rms = float(res["KHONG"]["metrics"]["TCP_RMS_mm"])
                for mode_name in ("KHONG", "LQR", "LQG"):
                    mt = res[mode_name]["metrics"]
                    meta = res[mode_name]["meta"]
                    rms = float(mt["TCP_RMS_mm"])
                    imp = 0.0 if khong_rms <= 0.0 else 100.0 * (khong_rms - rms) / khong_rms
                    xb_s = float(sum(mt["extra_STEP_per_s"]))
                    thr_pct = [float(x) for x in mt["u_over_thr_pct"]]
                    u_rms_max = float(max(mt["u_RMS_rad"])) * 1000.0
                    eq_rms = float(np.sqrt(np.mean(np.square(mt["e_q_RMS_rad"])))) * 1000.0
                    psd_max = float(max(mt["e_v_psd_band_rms"]))
                    row = {
                        "bai": bai,
                        "chuoi": chuoi,
                        "phien_ban": ver,
                        "v_rps": 50.0,
                        "a_rps2": 10.0,
                        "dt_s": dt_s,
                        "dur_s": round(dur_s, 3),
                        "vi_buoc": vb,
                        "step_per_rev_sim": 200 * vb,
                        "nhieu_dc_mrad": dist_mrad,
                        "mode": "LQG_v2_fw(tau=0)" if mode_name == "LQG" else mode_name,
                        "TCP_RMS_mm": round(rms, 6),
                        "TCP_max_mm": round(float(mt["TCP_max_mm"]), 6),
                        "pct_cai_thien_vs_KHONG": round(imp, 4),
                        "tong_xung_bu_s": round(xb_s, 3),
                        "pct_vuot_nguong_tb": round(float(np.mean(thr_pct)), 3),
                        "pct_vuot_nguong_max": round(float(np.max(thr_pct)), 3),
                        "u_RMS_max_mrad": round(u_rms_max, 4),
                        "e_q_RMS_mrad": round(eq_rms, 4),
                        "PSD_e_v_max": round(psd_max, 5),
                        "c_fast_used": bool(meta.get("c_fast_used", False)),
                    }
                    rows.append(row)
                print(
                    f"  {bai} vb={vb:2d} dist={dist_mrad:.0f} ({elapsed:.2f}s): "
                    f"KHONG={khong_rms:.4f} | LQR={res['LQR']['metrics']['TCP_RMS_mm']:.4f} "
                    f"({sum(res['LQR']['metrics']['extra_STEP_per_s']):.1f}/s) | "
                    f"LQG={res['LQG']['metrics']['TCP_RMS_mm']:.4f} "
                    f"({sum(res['LQG']['metrics']['extra_STEP_per_s']):.1f}/s)",
                    flush=True,
                )
                del res
                gc.collect()

    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with out_csv.open("w", encoding="utf-8-sig", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=CSV_FIELDS)
        w.writeheader()
        w.writerows(rows)
    print(f"DONE {len(rows)} rows -> {out_csv} in {time.perf_counter() - t_start_all:.1f}s")
    return rows


if __name__ == "__main__":
    run_sweep()
