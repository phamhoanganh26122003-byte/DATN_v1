r"""Quét 34 ký tự cho ứng viên lai `hybrid` nhiều mức `w_ref` + đo tương quan Pearson nhịp viết vs V42.5 gốc.

Xuất:
- TOOL_TICH_HOP/results/A2_thoi_gian_34_ky_tu_V425_dinh_thoi_lai_v2.csv
- TOOL_TICH_HOP/results/a2_time_34_20261215/hybrid_v2_summary.json

Chạy:
    set OPENBLAS_NUM_THREADS=1
    set OMP_NUM_THREADS=1
    set MKL_NUM_THREADS=1
    set MPLBACKEND=Agg
    set PYTHONDONTWRITEBYTECODE=1
    set PYTHONPATH=TOOL_TICH_HOP\results\host_build\deps
    E:\datn\.venv\Scripts\python.exe TOOL_TICH_HOP/scripts/kiem_dinh_thoi_v425_hybrid_v2.py
"""
from __future__ import annotations

import argparse
import csv
import json
import os
from pathlib import Path
import sys
import time
from typing import Any, Dict, List, Optional, Sequence

import numpy as np

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
sys.dont_write_bytecode = True

SCRIPT_PATH = Path(__file__).resolve()
TOOL_ROOT = SCRIPT_PATH.parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop import dieu_khien as dk_mod  # noqa: E402
from tich_hop.dinh_thoi_v425 import (  # noqa: E402
    sha256_hinh_hoc,
    tinh_thoi_gian_moi,
    tinh_tuong_quan_nhip_viet,
)
from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402

NPZ_DIR = TOOL_ROOT / "results" / "a2_time_34_20261215"
V1_CSV = TOOL_ROOT / "results" / "A2_thoi_gian_34_ky_tu_V425_dinh_thoi_lai.csv"
OUT_V2_CSV = TOOL_ROOT / "results" / "A2_thoi_gian_34_ky_tu_V425_dinh_thoi_lai_v2.csv"
OUT_SUMMARY = NPZ_DIR / "hybrid_v2_summary.json"


def _fit_timing_from_arr(t_s: np.ndarray, q_deg: np.ndarray, v_rps: float, a_rps2: float, dt_s: float) -> Dict[str, Any]:
    tr = dk_mod._load_giao_dien_modules()["trajectory"]
    sc = np.asarray(dk_mod.SCALES_STEP_PER_DEG, dtype=np.float64)
    src = np.column_stack([t_s - t_s[0], q_deg])
    rates, accels = tr.motor_limits_to_steps(float(v_rps), float(a_rps2))
    try:
        pp, segs = tr.fit_timing(
            src,
            sc,
            interval_us=int(round(float(dt_s) * 1_000_000)),
            max_rate=rates,
            max_accel=accels,
        )
        pp_arr = np.asarray(pp, dtype=np.float64)
        pf = tr.preflight_check_batch(pp_arr, sc, max_rate=rates, max_accel=accels)
        return {
            "d2_s": round(float(pp_arr[-1, 0]), 4),
            "n_segments": int(len(segs)),
            "status": "OK" if pf.get("is_valid") else "PREFLIGHT_FAILED",
            "error": "",
        }
    except Exception as exc:
        return {
            "d2_s": None,
            "n_segments": None,
            "status": "ERROR",
            "error": f"{type(exc).__name__}: {exc}",
        }


def _col_key(label: str) -> str:
    return label.replace(".", "_")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--w-refs",
        nargs="+",
        type=float,
        default=[100.0, 200.0, 250.0, 300.0, 350.0, 400.0, 800.0, 1500.0, 3000.0],
    )
    args = parser.parse_args()
    w_refs: List[float] = [float(w) for w in args.w_refs]

    v1_rows = list(csv.DictReader(V1_CSV.open("r", encoding="utf-8-sig")))
    assert len(v1_rows) == 68
    v1_map = {(r["ky_tu"], float(r["A_rps2"])): r for r in v1_rows}
    chars = list(dict.fromkeys(r["ky_tu"] for r in v1_rows))
    assert len(chars) == 34

    candidates: List[Tuple[str, str, Optional[float]]] = [("uniform_knots", "uniform_knots", None)]
    for w in w_refs:
        lbl = f"hybrid_{int(w)}" if float(w).is_integer() else f"hybrid_{w:g}"
        candidates.append((lbl, "hybrid", float(w)))
    candidates.append(("joint_Linf_STEP", "joint_Linf_STEP", None))

    fields: List[str] = [
        "ky_tu", "A_rps2", "V_rps", "dt_s",
        "d2_V424_s", "status_V424",
        "d2_V425_goc_s", "status_V425_goc",
        "sha_hinh_hoc_truoc",
        "B3x_max_deg", "dung_2c", "B1_Z_max_mm", "cong_c6_dat",
    ]
    for lbl, _, _ in candidates:
        k = _col_key(lbl)
        fields.extend([
            f"d2_{k}_s",
            f"ratio_{k}_vs_V424",
            f"ratio_{k}_vs_V425",
            f"preflight_{k}",
            f"pearson_nhip_{k}",
            f"toc_do_hang_{k}",
            f"sha_trung_{k}",
        ])

    t0 = time.perf_counter()
    out_rows: List[Dict[str, Any]] = []
    # Luu theo ung vien de tinh thong ke tong hop
    stats_acc: Dict[str, Dict[float, List[Dict[str, Any]]]] = {
        lbl: {50.0: [], 10.0: []} for lbl, _, _ in candidates
    }
    v424_by_acc: Dict[float, Dict[str, Optional[float]]] = {50.0: {}, 10.0: {}}
    v425_by_acc: Dict[float, Dict[str, Optional[float]]] = {50.0: {}, 10.0: {}}

    for idx, ch in enumerate(chars, 1):
        npz = np.load(NPZ_DIR / f"V42.5_{ord(ch[0])}.npz")
        t_orig = np.asarray(npz["t"], dtype=np.float64)
        q_deg = np.asarray(npz["q"], dtype=np.float64)
        xyz = np.asarray(npz["xyz"], dtype=np.float64)
        pd = np.asarray(npz["pd"], dtype=bool)
        r50_v1 = v1_map[(ch, 50.0)]
        sha_v1 = r50_v1["sha_hinh_hoc_truoc"]

        # Xac nhan NPZ co cung hinh hoc voi quy dao V42.5 cua v1
        qd5_chk = tao_quy_dao(ch, co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.5", "che_do_dinh_thoi_v425": "tat"})
        sha_chk = sha256_hinh_hoc(qd5_chk.xyz_mm, qd5_chk.rpy_deg, qd5_chk.q_deg, qd5_chk.but_xuong)
        assert sha_chk == sha_v1, f"SHA khong khop o {ch}: {sha_chk} != {sha_v1}"
        assert np.allclose(qd5_chk.xyz_mm, xyz, atol=1e-12) and np.allclose(qd5_chk.q_deg, q_deg, atol=1e-12)

        t_cands: Dict[str, np.ndarray] = {}
        nhip_cands: Dict[str, Dict[str, Any]] = {}
        for lbl, mode, w_ref in candidates:
            t_new, _ = tinh_thoi_gian_moi(
                t_orig, xyz, q_deg, che_do=mode, hybrid_w_ref_step_per_s=w_ref,
            )
            t_cands[lbl] = t_new
            nhip_cands[lbl] = tinh_tuong_quan_nhip_viet(xyz, pd, t_orig, t_new)

        # Doi chieu qua API tao_quy_dao tren nhom chu mau (A, T, E mu, O moc, M)
        if ch in ("A", "T", "Ê", "Ơ", "M"):
            for lbl, mode, w_ref in candidates:
                if mode == "hybrid" and w_ref in (200.0, 400.0, 800.0):
                    qd_api = tao_quy_dao(
                        ch, co_chu_mm=40.0,
                        cfg={"phien_ban_xu_ly_anh": "V42.5", "che_do_dinh_thoi_v425": "hybrid", "hybrid_w_ref_step_per_s": w_ref},
                    )
                    assert np.allclose(qd_api.t_s - qd_api.t_s[0], t_cands[lbl] - t_cands[lbl][0], atol=1e-12)
                    assert qd_api.meta["dinh_thoi_v425"]["hinh_hoc_trung_khop"]

        for accel in (50.0, 10.0):
            rv1 = v1_map[(ch, accel)]
            d2_4 = float(rv1["d2_V424_s"]) if rv1["d2_V424_s"] else None
            d2_5 = float(rv1["d2_V425_goc_s"]) if rv1["d2_V425_goc_s"] else None
            v424_by_acc[accel][ch] = d2_4 if rv1["status_V424"] == "OK" else None
            v425_by_acc[accel][ch] = d2_5 if rv1["status_V425_goc"] == "OK" else None

            row: Dict[str, Any] = {
                "ky_tu": ch,
                "A_rps2": accel,
                "V_rps": 50.0,
                "dt_s": 0.02,
                "d2_V424_s": d2_4,
                "status_V424": rv1["status_V424"],
                "d2_V425_goc_s": d2_5,
                "status_V425_goc": rv1["status_V425_goc"],
                "sha_hinh_hoc_truoc": sha_v1,
                "B3x_max_deg": rv1["B3x_max_deg"],
                "dung_2c": rv1["dung_2c"],
                "B1_Z_max_mm": rv1["B1_Z_max_mm"],
                "cong_c6_dat": rv1["cong_c6_dat"],
            }
            for lbl, mode, _ in candidates:
                k = _col_key(lbl)
                if lbl in ("uniform_knots", "joint_Linf_STEP"):
                    d2_m = float(rv1[f"d2_{lbl}_s"]) if rv1[f"d2_{lbl}_s"] else None
                    st_m = rv1[f"preflight_{lbl}"]
                else:
                    rm = _fit_timing_from_arr(t_cands[lbl], q_deg, 50.0, accel, 0.02)
                    d2_m = rm["d2_s"]
                    st_m = rm["status"]
                r4 = round(d2_m / d2_4, 4) if (d2_m and d2_4) else None
                r5 = round(d2_m / d2_5, 4) if (d2_m and d2_5) else None
                pr = nhip_cands[lbl]["pearson_r"]
                row[f"d2_{k}_s"] = d2_m
                row[f"ratio_{k}_vs_V424"] = r4
                row[f"ratio_{k}_vs_V425"] = r5
                row[f"preflight_{k}"] = st_m
                row[f"pearson_nhip_{k}"] = round(float(pr), 4) if pr is not None else None
                row[f"toc_do_hang_{k}"] = bool(nhip_cands[lbl].get("toc_do_hang", False))
                row[f"sha_trung_{k}"] = True
                stats_acc[lbl][accel].append({
                    "ch": ch,
                    "d2": d2_m,
                    "status": st_m,
                    "ratio_v424": r4,
                    "pearson_r": pr,
                    "toc_do_hang": bool(nhip_cands[lbl].get("toc_do_hang", False)),
                })
            out_rows.append(row)

        if idx % 5 == 0 or ch in ("A", "D", "Ê", "H", "Ơ", "T"):
            r_last50 = out_rows[-2]
            brief = " ".join(
                f"{lbl}={r_last50[f'd2_{_col_key(lbl)}_s']}({r_last50[f'ratio_{_col_key(lbl)}_vs_V424']}x)"
                for lbl, _, _ in candidates if lbl != "joint_Linf_STEP"
            )
            print(f"[v2] {idx:2d}/34 {ch} | V424={r_last50['d2_V424_s']} | {brief}", flush=True)

    OUT_V2_CSV.parent.mkdir(parents=True, exist_ok=True)
    with OUT_V2_CSV.open("w", encoding="utf-8-sig", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields)
        w.writeheader()
        w.writerows(out_rows)

    summary = _build_summary(candidates, stats_acc, v424_by_acc, v425_by_acc)
    summary["wall_s"] = round(time.perf_counter() - t0, 2)
    OUT_SUMMARY.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"[v2] Hoan tat 68 dong -> {OUT_V2_CSV} ({summary['wall_s']}s)", flush=True)
    return 0


def _build_summary(
    candidates: List[Tuple[str, str, Optional[float]]],
    stats_acc: Dict[str, Dict[float, List[Dict[str, Any]]]],
    v424_by_acc: Dict[float, Dict[str, Optional[float]]],
    v425_by_acc: Dict[float, Dict[str, Optional[float]]],
) -> Dict[str, Any]:
    sum4_50 = round(sum(v for v in v424_by_acc[50.0].values() if v is not None), 2)
    sum4_10 = round(sum(v for v in v424_by_acc[10.0].values() if v is not None), 2)
    sum5_50 = round(sum(v for v in v425_by_acc[50.0].values() if v is not None), 2)
    sum5_10 = round(sum(v for v in v425_by_acc[10.0].values() if v is not None), 2)
    sum5_33_50 = round(sum(v for ch, v in v425_by_acc[50.0].items() if ch != "H" and v is not None), 2)
    sum5_33_10 = round(sum(v for ch, v in v425_by_acc[10.0].items() if ch != "H" and v is not None), 2)

    out: Dict[str, Any] = {
        "baselines": {
            "V424_sum33_50_50": sum4_50,
            "V424_sum33_50_10": sum4_10,
            "V425_sum34_50_50": sum5_50,
            "V425_sum33_50_50": sum5_33_50,
            "V425_sum34_50_10": sum5_10,
            "V425_sum33_50_10": sum5_33_10,
        },
        "candidates": {},
    }
    for lbl, mode, w_ref in candidates:
        c_info: Dict[str, Any] = {"mode": mode, "w_ref": w_ref}
        ok_both = True
        sum_le_both = True
        no_gt12_both = True
        for accel, base_sum4, tag in ((50.0, sum4_50, "50_50"), (10.0, sum4_10, "50_10")):
            lst = stats_acc[lbl][accel]
            ok_cnt = sum(1 for r in lst if r["status"] == "OK")
            sum34 = round(sum(float(r["d2"]) for r in lst if r["status"] == "OK" and r["d2"] is not None), 2)
            sum33 = round(sum(float(r["d2"]) for r in lst if r["ch"] != "H" and r["status"] == "OK" and r["d2"] is not None), 2)
            gt12 = [
                {"ky_tu": r["ch"], "ratio_vs_V424": r["ratio_v424"], "d2_s": r["d2"]}
                for r in lst
                if r["ratio_v424"] is not None and r["ratio_v424"] > 1.2 + 1e-9
            ]
            gt12.sort(key=lambda x: x["ratio_vs_V424"], reverse=True)
            ratios = [r["ratio_v424"] for r in lst if r["ratio_v424"] is not None]
            max_r = max(ratios) if ratios else None
            max_ch = next((r["ch"] for r in lst if r["ratio_v424"] == max_r), None)
            c_info[tag] = {
                "ok_count": ok_cnt,
                "sum34_s": sum34,
                "sum33_noH_s": sum33,
                "ratio_sum33_vs_V424": round(sum33 / base_sum4, 4),
                "max_char": max_ch,
                "max_char_ratio_vs_V424": max_r,
                "n_gt_1_2x": len(gt12),
                "chars_gt_1_2x": gt12,
            }
            if ok_cnt != 34:
                ok_both = False
            if sum33 > base_sum4 + 1e-6:
                sum_le_both = False
            if gt12:
                no_gt12_both = False

        p_list = stats_acc[lbl][50.0]
        valid_p = [float(r["pearson_r"]) for r in p_list if r["pearson_r"] is not None]
        const_chars = [r["ch"] for r in p_list if r["toc_do_hang"]]
        c_info["pearson"] = {
            "n_valid": len(valid_p),
            "n_const_speed": len(const_chars),
            "const_chars": const_chars,
            "mean_valid": round(float(np.mean(valid_p)), 4) if valid_p else None,
            "min_valid": round(float(np.min(valid_p)), 4) if valid_p else None,
            "max_valid": round(float(np.max(valid_p)), 4) if valid_p else None,
            "mean_with_const_as_0": round(float(sum(valid_p) / 34.0), 4),
        }
        c_info["dat_tieu_chi_claude"] = bool(ok_both and sum_le_both and no_gt12_both)
        out["candidates"][lbl] = c_info
    return out


if __name__ == "__main__":
    raise SystemExit(main())
