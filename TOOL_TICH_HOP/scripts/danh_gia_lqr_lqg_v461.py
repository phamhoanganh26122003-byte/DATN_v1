"""Đánh giá vòng kín LQR / LQG v461 (4000 PPR, cộng hưởng 16.60 Hz, giới hạn an toàn 45V) — LENH 14.

Chạy:
    python TOOL_TICH_HOP/scripts/danh_gia_lqr_lqg_v461.py

Xuất:
    TOOL_TICH_HOP/results/A4_lqr_lqg_v461.csv
"""
from __future__ import annotations

import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Tuple

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")
sys.dont_write_bytecode = True

import numpy as np

TOOL_ROOT = Path(__file__).resolve().parents[1]
RESULTS_DIR = TOOL_ROOT / "results"
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.dieu_khien import kiem_tra_quy_dao  # noqa: E402
from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402
from tich_hop.lqg.gains import (  # noqa: E402
    DEFAULT_LQG_V461_HEADER,
    DEFAULT_LQR_V461_HEADER,
    doc_he_so,
    doc_he_so_lqr,
)
from tich_hop.lqg.mo_phong import mo_phong_3_che_do  # noqa: E402
from tich_hop.nguon_dong_hoc import lay_thong_so_nguon  # noqa: E402

BAI_5_V461: List[Tuple[str, str, float]] = [
    ("A", "A", 40.0),
    ("HOA", "HOA", 40.0),
    ("HOA_QUA", "HOA QUA", 40.0),
    ("B1", "ABCDE GYIKL MNOPR", 32.0),
    ("B12", "HOA QUẢ", 40.0),
]

LICH_2_V461: List[Tuple[str, str, float, str]] = [
    ("pvt_nhanh_nhat", "viet_nhanh_nhat", 0.01, "OFF"),
    ("em_pvt", "em_hon", 0.02, "SC+ZVD16.6Hz"),
]

NHIEU_MRAD_3: Tuple[float, ...] = (0.0, 1.0, 2.0)

CSV_OUT = RESULTS_DIR / "A4_lqr_lqg_v461.csv"


def _detect_limit_cycle(holds: np.ndarray, ts: float = 0.001) -> Tuple[float, bool]:
    """Đếm tần suất đảo chiều ±1 bước liên tiếp trong <= 25 ms (chu kỳ giới hạn rung bước)."""
    if holds is None or len(holds) < 4:
        return 0.0, False
    dur_s = max(float(len(holds) - 1) * ts, 1e-6)
    max_win = max(1, int(round(0.025 / ts)))
    flips_total = 0
    for j in range(holds.shape[1]):
        dh = np.diff(holds[:, j].astype(np.int64))
        nz = np.flatnonzero(dh != 0)
        if len(nz) < 2:
            continue
        prev_idx = int(nz[0])
        prev_val = int(dh[prev_idx])
        for idx in nz[1:]:
            idx_i = int(idx)
            val = int(dh[idx_i])
            if (idx_i - prev_idx) <= max_win and abs(val) == 1 and abs(prev_val) == 1 and val == -prev_val:
                flips_total += 1
            prev_idx = idx_i
            prev_val = val
    rate = float(flips_total) / dur_s
    return rate, bool(rate > 5.0)


def _lap_lich_d2_v461(
    chuoi: str,
    co_chu_mm: float,
    *,
    che_do_lap_lich: str,
    spec: Any,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, float, float, float, str]:
    """Lập lịch ĐÚNG theo luồng LENH 13 (`tich_hop.dieu_khien.kiem_tra_quy_dao`, PVT Q46 v461)."""
    qd = tao_quy_dao(
        chuoi,
        co_chu_mm=float(co_chu_mm),
        vi_tri_giay=spec.default_paper_center_xyz,
        cfg={"phien_ban_xu_ly_anh": "V42.5"},
    )
    kh = kiem_tra_quy_dao(qd, che_do_lap_lich=che_do_lap_lich, bu_truoc=False)
    if not kh.ok:
        raise RuntimeError(f"Lập lịch LENH 13 '{che_do_lap_lich}' lỗi trên '{chuoi}': {kh.issues}")
    n1, n2, _ = kh.phase_points
    i0 = max(0, int(n1) - 1) if n2 > 0 else 0
    i1 = min(kh.n_points, i0 + int(n2)) if n2 > 0 else kh.n_points
    pts_d2 = kh.points_goc[i0:i1]
    t_d2 = pts_d2[:, 0] - pts_d2[0, 0]
    q_d2_rad = np.radians(pts_d2[:, 1:7])
    pd_d2 = np.asarray(kh.but_xuong_planned[i0:i1], dtype=bool)
    if not np.any(pd_d2):
        pd_d2 = np.ones(len(t_d2), dtype=bool)
    t_tong_s = float(kh.points_goc[-1, 0] - kh.points_goc[0, 0])
    dt_thuc = float(kh.dt_us_thuc_te) * 1e-6
    is_pvt = int(bool(getattr(kh, "pvt_segments", ())))
    nguon_lich = f"dieu_khien.kiem_tra_quy_dao(che_do={che_do_lap_lich}, nguon=v461, pvt={is_pvt})"
    return t_d2, q_d2_rad, pd_d2, float(t_d2[-1]), t_tong_s, dt_thuc, nguon_lich


def _chay_mo_phong_hop_ly(
    q_rad: np.ndarray,
    t_s: np.ndarray,
    pd: np.ndarray,
    g461: dict,
    lqr461: dict,
    dist_mrad: float,
) -> Tuple[Dict[str, Any], Dict[str, Tuple[float, bool]]]:
    """Chạy mô phỏng 1kHz C DLL (phân khối 60s nếu > 90s để giới hạn RAM nhưng vẫn kiểm chu kỳ giới hạn)."""
    dist_vec = None if abs(dist_mrad) < 1e-12 else np.full(6, dist_mrad * 1e-3, dtype=np.float64)
    ts = float(g461["TS"])
    dur = float(t_s[-1] - t_s[0])

    if dur <= 90.0:
        res = mo_phong_3_che_do(
            q_rad,
            t_s,
            gains=g461,
            lqr_gains=lqr461,
            but_xuong=pd,
            bu_truoc=False,
            quantize=True,
            motor_disturb_rad=dist_vec,
            luu_lich_su=True,
            use_c_fast=True,
            model="v461",
        )
        lc = {m: _detect_limit_cycle(res[m].get("xung_bu"), ts=ts) for m in ("KHONG", "LQR", "LQG")}
        return res, lc

    # Chia khối <= 60s cho bài rất dài; lưu lịch sử ở khối đầu để kiểm chu kỳ giới hạn
    chunk_s = 60.0
    edges = np.arange(float(t_s[0]), float(t_s[-1]), chunk_s)
    if len(edges) == 0 or edges[-1] < float(t_s[-1]) - 0.5:
        edges = np.append(edges, float(t_s[-1]))
    else:
        edges[-1] = float(t_s[-1])

    agg: Dict[str, Dict[str, Any]] = {}
    lc_out: Dict[str, Tuple[float, bool]] = {"KHONG": (0.0, False), "LQR": (0.0, False), "LQG": (0.0, False)}
    for m in ("KHONG", "LQR", "LQG"):
        agg[m] = {
            "w_pd": 0,
            "w_all": 0,
            "rms_sq_sum": 0.0,
            "max_mm": 0.0,
            "psd_sq_w": np.zeros(6, dtype=np.float64),
            "u_sq_w": np.zeros(6, dtype=np.float64),
            "xb_sum": np.zeros(6, dtype=np.float64),
            "u_thr_w": np.zeros(6, dtype=np.float64),
            "dur_sum": 0.0,
            "c_fast": True,
        }

    for ci in range(len(edges) - 1):
        t0, t1 = float(edges[ci]), float(edges[ci + 1])
        mask = (t_s >= t0 - 1e-9) & (t_s <= t1 + 1e-9)
        if np.sum(mask) < 3:
            continue
        tc = t_s[mask] - t_s[mask][0]
        qc = q_rad[mask]
        pdc = pd[mask]
        save_hist = (ci == 0)
        rc = mo_phong_3_che_do(
            qc,
            tc,
            gains=g461,
            lqr_gains=lqr461,
            but_xuong=pdc,
            bu_truoc=False,
            quantize=True,
            motor_disturb_rad=dist_vec,
            luu_lich_su=save_hist,
            use_c_fast=True,
            model="v461",
        )
        n_pd = int(np.sum(pdc) * round(tc[-1] / ts / max(len(tc) - 1, 1))) if False else max(1, int(np.sum(pdc)))
        dur_c = float(tc[-1])
        n_c = max(1, int(round(dur_c / ts)))
        for m in ("KHONG", "LQR", "LQG"):
            mt = rc[m]["metrics"]
            a = agg[m]
            a["c_fast"] = a["c_fast"] and bool(rc[m]["meta"].get("c_fast_used"))
            if mt["TCP_RMS_mm"] is not None:
                a["rms_sq_sum"] += (float(mt["TCP_RMS_mm"]) ** 2) * n_pd
                a["w_pd"] += n_pd
                a["max_mm"] = max(a["max_mm"], float(mt["TCP_max_mm"]))
            if mt["e_v_psd_band_rms"] is not None:
                a["psd_sq_w"] += (np.asarray(mt["e_v_psd_band_rms"], dtype=np.float64) ** 2) * n_pd
            a["u_sq_w"] += (np.asarray(mt["u_RMS_rad"], dtype=np.float64) ** 2) * n_c
            a["xb_sum"] += np.asarray(mt["extra_STEP_per_s"], dtype=np.float64) * dur_c
            a["u_thr_w"] += np.asarray(mt["u_over_thr_pct"], dtype=np.float64) * n_c
            a["w_all"] += n_c
            a["dur_sum"] += dur_c
            if save_hist:
                lc_out[m] = _detect_limit_cycle(rc[m].get("xung_bu"), ts=ts)

    merged: Dict[str, Any] = {}
    for m in ("KHONG", "LQR", "LQG"):
        a = agg[m]
        w_pd = max(1, a["w_pd"])
        w_all = max(1, a["w_all"])
        merged[m] = {
            "metrics": {
                "TCP_RMS_mm": float(np.sqrt(a["rms_sq_sum"] / w_pd)),
                "TCP_max_mm": float(a["max_mm"]),
                "e_v_psd_band_rms": np.sqrt(a["psd_sq_w"] / w_pd).tolist(),
                "u_RMS_rad": np.sqrt(a["u_sq_w"] / w_all).tolist(),
                "extra_STEP_per_s": (a["xb_sum"] / max(1e-6, a["dur_sum"])).tolist(),
                "u_over_thr_pct": (a["u_thr_w"] / w_all).tolist(),
            },
            "meta": {"c_fast_used": a["c_fast"]},
        }
    return merged, lc_out


def _eval_one_bai(
    bai_id: str,
    chuoi: str,
    co: float,
    spec: Any,
    g461: dict,
    lqr461: dict,
) -> Tuple[List[Dict[str, Any]], List[str]]:
    rows: List[Dict[str, Any]] = []
    fail_list: List[str] = []
    tong_by_lich: Dict[str, float] = {}
    for lich_id, che_do_lich, _dt_nom, shp in LICH_2_V461:
        t_d2, q_d2, pd_d2, dur_s, tong_s, dt_thuc, nguon_lich = _lap_lich_d2_v461(
            chuoi, co, che_do_lap_lich=che_do_lich, spec=spec
        )
        tong_by_lich[lich_id] = tong_s
        for nhieu_mrad in NHIEU_MRAD_3:
            res, lc = _chay_mo_phong_hop_ly(q_d2, t_d2, pd_d2, g461, lqr461, nhieu_mrad)
            m_k = res["KHONG"]["metrics"]
            rms_k = float(m_k["TCP_RMS_mm"])
            max_k = float(m_k["TCP_max_mm"])
            psd_k = float(np.sum(m_k["e_v_psd_band_rms"] or 0.0))

            r_lqr = float(res["LQR"]["metrics"]["TCP_RMS_mm"])
            r_lqg = float(res["LQG"]["metrics"]["TCP_RMS_mm"])
            x_lqr = float(res["LQR"]["metrics"]["TCP_max_mm"])
            x_lqg = float(res["LQG"]["metrics"]["TCP_max_mm"])
            xb_lqr = float(np.sum(res["LQR"]["metrics"]["extra_STEP_per_s"]))
            xb_lqg = float(np.sum(res["LQG"]["metrics"]["extra_STEP_per_s"]))

            for che_do in ("KHONG", "LQR", "LQG"):
                mt = res[che_do]["metrics"]
                rms = float(mt["TCP_RMS_mm"])
                mx = float(mt["TCP_max_mm"])
                imp_rms = 100.0 * (rms_k - rms) / max(rms_k, 1e-9)
                imp_max = 100.0 * (max_k - mx) / max(max_k, 1e-9)
                psd_sum = float(np.sum(mt["e_v_psd_band_rms"] or 0.0))
                imp_psd = 100.0 * (psd_k - psd_sum) / max(psd_k, 1e-9)
                u_mrad = float(np.linalg.norm(mt["u_RMS_rad"]) * 1000.0)
                xbs = float(np.sum(mt["extra_STEP_per_s"]))
                vuot = float(np.max(mt["u_over_thr_pct"]))
                osc_rate, has_lc = lc[che_do]
                c_used = bool(res[che_do]["meta"]["c_fast_used"])

                if che_do == "KHONG":
                    dat = True
                elif nhieu_mrad == 0.0:
                    dat = (imp_rms >= 0.0) and (imp_max >= 0.0) and (not has_lc) and c_used
                else:
                    dat_non_deg = (imp_rms > 0.0) and (imp_max >= 0.0) and (xbs > 0.0) and (not has_lc) and c_used
                    dat = dat_non_deg and (r_lqg <= r_lqr + 1e-4 if che_do == "LQG" else True)

                if not dat:
                    fail_list.append(
                        f"{bai_id}/{lich_id}/d={nhieu_mrad:g}mrad/{che_do}: "
                        f"RMS={rms:.4f}({imp_rms:+.2f}%), MAX={mx:.4f}({imp_max:+.2f}%), "
                        f"xbs={xbs:.1f}, osc={osc_rate:.2f}/s"
                    )

                rows.append({
                    "bai": bai_id,
                    "chuoi": chuoi,
                    "co_chu_mm": co,
                    "lich": lich_id,
                    "nguon_lich": nguon_lich,
                    "dt_s": round(dt_thuc, 4),
                    "shaper": shp,
                    "t_s": round(dur_s, 3),
                    "t_d2_s": round(dur_s, 3),
                    "t_tong_s": round(tong_s, 3),
                    "nhieu_mrad": nhieu_mrad,
                    "che_do": che_do,
                    "tcp_rms_mm": round(rms, 5),
                    "tcp_max_mm": round(mx, 5),
                    "cai_thien_rms_pct": round(imp_rms, 2),
                    "cai_thien_max_pct": round(imp_max, 2),
                    "psd_ev_sum": round(psd_sum, 4),
                    "cai_thien_psd_pct": round(imp_psd, 2),
                    "u_rms_mrad": round(u_mrad, 4),
                    "xung_bu_s": round(xbs, 2),
                    "ti_le_vuot_nguong_pct": round(vuot, 2),
                    "osc_flip_s": round(osc_rate, 3),
                    "chu_ky_gioi_han": int(has_lc),
                    "c_fast_used": int(c_used),
                    "dat_muc_tieu": int(dat),
                })
            print(
                f"[{bai_id:7s} {lich_id:14s} d2={dur_s:5.1f}s tong={tong_s:5.1f}s d={nhieu_mrad:g}] "
                f"K={rms_k:.4f}/{max_k:.4f} | LQR={r_lqr:.4f}({100*(rms_k-r_lqr)/rms_k:+.1f}% max{100*(max_k-x_lqr)/max_k:+.1f}% xb={xb_lqr:4.1f}) | "
                f"LQG={r_lqg:.4f}({100*(rms_k-r_lqg)/rms_k:+.1f}% max{100*(max_k-x_lqg)/max_k:+.1f}% xb={xb_lqg:4.1f})",
                flush=True,
            )
    if tong_by_lich["em_pvt"] <= tong_by_lich["pvt_nhanh_nhat"]:
        fail_list.append(
            f"{bai_id}: em_pvt ({tong_by_lich['em_pvt']:.2f}s) <= pvt_nhanh_nhat ({tong_by_lich['pvt_nhanh_nhat']:.2f}s)"
        )
    return rows, fail_list


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Danh gia vong kin LQR/LQG v461 tren lich LENH 13")
    parser.add_argument("--worker-bai", type=str, default="", help="Chay doc lap 1 bai trong subprocess")
    parser.add_argument("--worker-out", type=str, default="", help="File JSON output cua worker")
    parser.add_argument("--in-process", action="store_true", help="Chay truc tiep khong tach subprocess")
    args = parser.parse_args(argv)

    t0 = time.perf_counter()
    if args.worker_bai:
        by_id = {b[0]: b for b in BAI_5_V461}
        if args.worker_bai not in by_id:
            raise KeyError(f"Khong tim thay bai {args.worker_bai}")
        bai_id, chuoi, co = by_id[args.worker_bai]
        spec = lay_thong_so_nguon("v461")
        g461 = doc_he_so(DEFAULT_LQG_V461_HEADER)
        lqr461 = doc_he_so_lqr(DEFAULT_LQR_V461_HEADER)
        rows, fail_list = _eval_one_bai(bai_id, chuoi, co, spec, g461, lqr461)
        if args.worker_out:
            Path(args.worker_out).write_text(
                json.dumps({"rows": rows, "failures": fail_list}, ensure_ascii=False),
                encoding="utf-8",
            )
        return 0 if not fail_list else 2

    rows: List[Dict[str, Any]] = []
    fail_list: List[str] = []

    if args.in_process:
        spec = lay_thong_so_nguon("v461")
        g461 = doc_he_so(DEFAULT_LQG_V461_HEADER)
        lqr461 = doc_he_so_lqr(DEFAULT_LQR_V461_HEADER)
        for bai_id, chuoi, co in BAI_5_V461:
            r_b, f_b = _eval_one_bai(bai_id, chuoi, co, spec, g461, lqr461)
            rows.extend(r_b)
            fail_list.extend(f_b)
    else:
        env = os.environ.copy()
        env["OPENBLAS_NUM_THREADS"] = "1"
        env["OMP_NUM_THREADS"] = "1"
        env["MKL_NUM_THREADS"] = "1"
        env["MPLBACKEND"] = "Agg"
        env["PYTHONDONTWRITEBYTECODE"] = "1"
        env["PYTHONUNBUFFERED"] = "1"
        with tempfile.TemporaryDirectory() as tmpdir:
            for bai_id, _, _ in BAI_5_V461:
                out_json = Path(tmpdir) / f"{bai_id}.json"
                cmd = [
                    sys.executable,
                    str(Path(__file__).resolve()),
                    "--worker-bai",
                    bai_id,
                    "--worker-out",
                    str(out_json),
                ]
                proc = subprocess.run(cmd, env=env, check=False)
                if not out_json.is_file():
                    raise RuntimeError(f"Subprocess bai {bai_id} thoat ma {proc.returncode} khong co file {out_json}")
                data = json.loads(out_json.read_text(encoding="utf-8"))
                rows.extend(data["rows"])
                fail_list.extend(data["failures"])

    CSV_OUT.parent.mkdir(parents=True, exist_ok=True)
    fields = list(rows[0].keys())
    with CSV_OUT.open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)

    n_pass = sum(r["dat_muc_tieu"] for r in rows)
    print(f"\nXong {len(rows)} dong trong {time.perf_counter()-t0:.1f}s -> {CSV_OUT}")
    print(f"DAT: {n_pass}/{len(rows)}")
    if fail_list:
        print("FAILURES:")
        for fl in fail_list:
            print(" ", fl)
    return 0 if not fail_list else 2


if __name__ == "__main__":
    raise SystemExit(main())
