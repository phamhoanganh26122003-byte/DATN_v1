"""Kiem chung 12 bai chuan V42.4: so sanh QuyDao (bo nho) voi Excel tool cu xuat ra.

Chay:
    python TOOL_TICH_HOP/scripts/kiem_12_bai_a1.py
    python TOOL_TICH_HOP/scripts/kiem_12_bai_a1.py --only B5

Ket qua luu tai:
    TOOL_TICH_HOP/ket_qua/A1_kiem_12_bai.csv
"""
from __future__ import annotations

import argparse
import csv
import gc
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile
import time
from typing import Any, Dict, List, Tuple

import numpy as np
import openpyxl

os.environ.setdefault("MPLBACKEND", "Agg")
sys.dont_write_bytecode = True

SCRIPT_PATH = Path(__file__).resolve()
TOOL_ROOT = SCRIPT_PATH.parents[1]
TOOL_CACHE_DIR = TOOL_ROOT / ".cache_chu"
REPO_ROOT = TOOL_ROOT.parent
XU_LY_ANH_ROOT = REPO_ROOT / "xu_ly_anh" / "GOI_THU_PHAP_V42_4_20261213" / "HE_THONG" / "CHUONG_TRINH"
ROBOT_V22_DIR = REPO_ROOT / "xu_ly_anh" / "GOI_THU_PHAP_V42_4_20261213" / "HE_THONG" / "ROBOT_V2_2"

if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))
if str(XU_LY_ANH_ROOT) not in sys.path:
    sys.path.insert(0, str(XU_LY_ANH_ROOT))

import core.robot_compose as rc  # noqa: E402
import core.robot_d1_export as rde  # noqa: E402
import core.v21_plan as vp  # noqa: E402
from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402

BAI_CHUAN_12: List[Tuple[str, str, float]] = [
    ("B1", "ABCDE GYIKL MNOPR", 40.0),
    ("B2", "ĐÔ VUI AN CƠM XIN", 32.0),
    ("B3", "C UB Ă XODT ĐNÔĐƯ", 40.0),
    ("B4", "MAÔS KVĂĐ P TD Ư", 60.0),
    ("B5", "ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ", 0.0),
    ("B6", "ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ", 25.0),
    ("B7", "ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ", 40.0),
    ("B8", "QUÊ HƯƠNG", 40.0),
    ("B9", "HỌC HỎI", 40.0),
    ("B10", "TIẾNG VIỆT", 35.0),
    ("B11", "ĐẸP NGÃ VÀ", 40.0),
    ("B12", "HOA QUẢ", 40.0),
]

CSV_FIELDS = [
    "id",
    "chuoi",
    "co_chu_mm",
    "so_phan",
    "so_diem_quydao",
    "so_diem_excel_tong",
    "max_err_xyz_mm",
    "max_err_rpy_deg",
    "max_err_t_s",
    "khop_excel",
    "ik_status",
    "ik_loi",
    "ik_nhay",
    "t_tool_cu_s",
    "t_tao_quy_dao_s",
    "nhanh_hon_pct",
    "d1_step_mm",
    "ghi_chu",
]


def _tool_disk_cache_paths(tool_root: Path, rd: Path, cfg_sig: str) -> Tuple[Path, Path]:
    key = hashlib.sha256(
        f"{rc._DISK_CACHE_VERSION}|{rc._run_files_sig(rd)}|{cfg_sig}".encode("utf-8")
    ).hexdigest()[:24]
    return TOOL_CACHE_DIR / f"letter_{key}.npz", TOOL_CACHE_DIR / f"letter_{key}.json"


def _doc_excel_7cot(path: Path) -> np.ndarray:
    wb = openpyxl.load_workbook(path, data_only=True, read_only=True)
    try:
        ws = wb.active
        rows = []
        for idx, r in enumerate(ws.iter_rows(values_only=True)):
            if idx == 0 or not r or r[0] is None:
                continue
            rows.append([float(v) for v in r[:7]])
        return np.asarray(rows, dtype=np.float64)
    finally:
        wb.close()


def _prewarm_chu_bai(cfg_base: Dict[str, Any], items: List[Tuple[str, str, float]]) -> float:
    from core.expressive_path import EXPRESSIVE_DEFAULTS

    cfg_letter = dict(cfg_base)
    if not bool(cfg_letter.get("teardrop_for_robot", False)):
        cfg_letter["blob_teardrop_min_radius_mm"] = 0.0
        cfg_letter["blob_offset_detour"] = True
    lcfg_keys = sorted(
        set(EXPRESSIVE_DEFAULTS)
        | {
            "z_press_cap_mm",
            "max_press_mm",
            "min_press_mm",
            "lift_mm",
            "paper_to_reading_deg",
            "interp_tol_mm",
            "video_contact_gap_mm",
            "video_light_gap_press",
            "path_auto_select",
            "denoise_aruco_tracking_glitches",
        }
    )
    try:
        from core.v42_noi_thang import V42_DEFAULTS as _V42D, V42_PHIEN_BAN as _V42V

        cfg_letter.setdefault("_v42_phien_ban", _V42V)
        lcfg_keys = sorted(set(lcfg_keys) | set(_V42D) | {"_v42_phien_ban"})
    except Exception:
        pass
    cfg_sig = hashlib.sha256(
        json.dumps({k: cfg_letter.get(k) for k in lcfg_keys}, sort_keys=True, default=str).encode()
    ).hexdigest()[:16]
    Rr = rde.paper_to_reading(cfg_letter)

    unique_runs: List[Tuple[str, Path]] = []
    seen_rd = set()
    for _, text, _ in items:
        for tok in rc.tokenize(text):
            if tok in (" ", "\n"):
                continue
            rr = rc._resolve_token_runs(XU_LY_ANH_ROOT, tok)
            if not rr.get("ok"):
                raise RuntimeError(f"Thieu du lieu cho ky tu '{tok}': {rr}")
            for lbl, rd in ((rr["base_tok"], rr["base_rd"]), (rr.get("tone_key"), rr.get("tone_rd"))):
                if rd is not None:
                    rkey = str(Path(rd).resolve())
                    if rkey not in seen_rd:
                        seen_rd.add(rkey)
                        unique_runs.append((str(lbl), Path(rd)))

    print(f"=== PRE-WARM {len(unique_runs)} ky tu/dau duy nhat vao .cache_chu/ ===", flush=True)
    t_start = time.perf_counter()
    for idx, (lbl, rd) in enumerate(unique_runs, 1):
        t_ch = time.perf_counter()
        rc._load_single_run_entry(XU_LY_ANH_ROOT, rd, cfg_letter, cfg_sig, Rr, use_disk_cache=True)
        print(f"  [{idx:02d}/{len(unique_runs):02d}] {lbl}: {time.perf_counter() - t_ch:.2f}s", flush=True)
    t_warm = time.perf_counter() - t_start
    print(f"=== PRE-WARM XONG trong {t_warm:.2f}s ===", flush=True)
    return t_warm


def _chay_tool_cu(text: str, co_chu_mm: float, cfg_old: Dict[str, Any]) -> Tuple[List[np.ndarray], float]:
    vp._PLAN_CACHE.clear()
    vp._IK_CACHE.clear()
    t0 = time.perf_counter()
    with tempfile.TemporaryDirectory(prefix="ag_old_12bai_") as td:
        man = rc.compose_text(
            XU_LY_ANH_ROOT,
            text,
            mode="EXPRESSIVE",
            config=cfg_old,
            layout={"letter_height_mm": float(co_chu_mm), "gap_mm": 8.0, "line_gap_mm": 15.0},
            out_dir=Path(td),
            check_ik=True,
        )
        parts = man.get("parts") or []
        if parts:
            files = [Path(td) / str(pm["file"]) for pm in parts]
        else:
            files = [Path(td) / str(man["file"])]
        arrays = [_doc_excel_7cot(f) for f in files]
    dt = time.perf_counter() - t0
    return arrays, dt


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", nargs="*", help="Chi chay cac bai co ID trong danh sach (vd: --only B5)")
    ap.add_argument("--resume", action="store_true", help="Giu cac bai da co trong A1_kiem_12_bai.csv va chay tiep phan con thieu")
    args = ap.parse_args()

    out_csv = TOOL_ROOT / "ket_qua" / "A1_kiem_12_bai.csv"
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    TOOL_CACHE_DIR.mkdir(parents=True, exist_ok=True)

    existing_rows: List[Dict[str, Any]] = []
    done_ids = set()
    if args.resume and out_csv.is_file():
        with out_csv.open("r", encoding="utf-8-sig", newline="") as f_in:
            for row in csv.DictReader(f_in):
                existing_rows.append(row)
                done_ids.add(row["id"])

    items = BAI_CHUAN_12
    if args.only:
        only_set = {s.upper() for s in args.only}
        items = [it for it in BAI_CHUAN_12 if it[0] in only_set]
        if not items:
            raise ValueError(f"Khong tim thay ID bai nao trong {args.only}")
    elif args.resume and done_ids:
        items = [it for it in BAI_CHUAN_12 if it[0] not in done_ids]

    raw_cfg = json.loads((XU_LY_ANH_ROOT / "configs" / "tool_config.json").read_text("utf-8"))[
        "robot_d1_export"
    ]
    cfg_old = dict(rde.DEFAULTS)
    cfg_old.update(raw_cfg)
    cfg_old.update(
        v21_dir=str(ROBOT_V22_DIR),
        planner_dir=str(ROBOT_V22_DIR),
        letter_disk_cache=True,
    )

    old_disk_cache_paths = rc._disk_cache_paths
    rc._disk_cache_paths = _tool_disk_cache_paths
    try:
        t_warm_s = _prewarm_chu_bai(cfg_old, items) if items else 0.0

        rows_out: List[Dict[str, Any]] = list(existing_rows) if args.resume else []
        all_match = all(str(r.get("khop_excel", "")).lower() == "true" for r in rows_out)

        # Neu chay day du 12 bai hoac resume, ghi giu existing_rows va append tiep
        write_full_csv = not bool(args.only)
        f_csv = out_csv.open("w", encoding="utf-8-sig", newline="") if write_full_csv else None
        writer = csv.DictWriter(f_csv, fieldnames=CSV_FIELDS) if f_csv is not None else None
        if writer is not None and f_csv is not None:
            writer.writeheader()
            for r_old in rows_out:
                writer.writerow(r_old)
            f_csv.flush()

        try:
            print("=== SO SANH CONG BANG (CLEAR _PLAN_CACHE/_IK_CACHE): TOOL CU vs tao_quy_dao ===", flush=True)
            for bid, text, h_mm in items:
                arrays_old, dt_old = _chay_tool_cu(text, h_mm, cfg_old)

                vp._PLAN_CACHE.clear()
                vp._IK_CACHE.clear()
                t0 = time.perf_counter()
                qd = tao_quy_dao(text, co_chu_mm=h_mm, khoang_chu=8.0, khoang_dong=15.0)
                dt_new = time.perf_counter() - t0
                qd.validate(check_consecutive_xyz=True, check_joint_limits=(qd.q_deg is not None))

                arrays_new = qd.tach_cac_phan()
                notes: List[str] = []
                if len(arrays_old) != len(arrays_new):
                    notes.append(f"lech_so_phan: old={len(arrays_old)} vs new={len(arrays_new)}")
                    max_xyz = float("inf")
                    max_rpy = float("inf")
                    max_t = float("inf")
                    khop = False
                else:
                    shape_ok = all(a.shape == b.shape for a, b in zip(arrays_old, arrays_new))
                    if not shape_ok:
                        s_old = [a.shape[0] for a in arrays_old]
                        s_new = [b.shape[0] for b in arrays_new]
                        notes.append(f"lech_shape: old={s_old} vs new={s_new}")
                        max_xyz = float("inf")
                        max_rpy = float("inf")
                        max_t = float("inf")
                        khop = False
                    else:
                        max_xyz = max(
                            float(np.max(np.abs(a[:, :3] - b[:, :3]))) for a, b in zip(arrays_old, arrays_new)
                        )
                        max_rpy = max(
                            float(np.max(np.abs(a[:, 3:6] - b[:, 3:6]))) for a, b in zip(arrays_old, arrays_new)
                        )
                        max_t = max(
                            float(np.max(np.abs(a[:, 6] - b[:, 6]))) for a, b in zip(arrays_old, arrays_new)
                        )
                        khop = (max_xyz <= 1e-6) and (max_rpy <= 1e-6)

                if not khop:
                    all_match = False

                ik = qd.meta["ik"]
                if not ik["ok"]:
                    fp0 = ik["failed_points"][0] if ik["failed_points"] else {}
                    notes.append(f"IK_loi_diem_dau={fp0}")
                if ik["jump_count"] > 0:
                    notes.append(f"IK_nhay={ik['jump_count']}")

                nhanh_hon = ((dt_old - dt_new) / dt_old * 100.0) if dt_old > 1e-9 else 0.0
                n_old_tot = sum(len(a) for a in arrays_old)
                rec = {
                    "id": bid,
                    "chuoi": text,
                    "co_chu_mm": h_mm,
                    "so_phan": len(arrays_new),
                    "so_diem_quydao": len(qd),
                    "so_diem_excel_tong": n_old_tot,
                    "max_err_xyz_mm": f"{max_xyz:.3e}" if np.isfinite(max_xyz) else "INF",
                    "max_err_rpy_deg": f"{max_rpy:.3e}" if np.isfinite(max_rpy) else "INF",
                    "max_err_t_s": f"{max_t:.3e}" if np.isfinite(max_t) else "INF",
                    "khop_excel": khop,
                    "ik_status": ik["status"],
                    "ik_loi": ik["failed_count"],
                    "ik_nhay": ik["jump_count"],
                    "t_tool_cu_s": round(dt_old, 3),
                    "t_tao_quy_dao_s": round(dt_new, 3),
                    "nhanh_hon_pct": round(nhanh_hon, 2),
                    "d1_step_mm": qd.meta.get("d1_step_mm"),
                    "ghi_chu": "; ".join(notes),
                }
                rows_out.append(rec)
                if writer is not None and f_csv is not None:
                    writer.writerow(rec)
                    f_csv.flush()
                print(
                    f"  {bid:3s} | khop={str(khop):5s} | maxXYZ={rec['max_err_xyz_mm']} | "
                    f"maxRPY={rec['max_err_rpy_deg']} | IK={ik['status']}({ik['failed_count']}) | "
                    f"old={dt_old:.2f}s | new={dt_new:.2f}s ({nhanh_hon:+.1f}%)"
                    + (f" | {rec['ghi_chu']}" if rec["ghi_chu"] else ""),
                    flush=True,
                )
                gc.collect()
        finally:
            if f_csv is not None:
                f_csv.close()

        tot_old = sum(float(r["t_tool_cu_s"]) for r in rows_out)
        tot_new = sum(float(r["t_tao_quy_dao_s"]) for r in rows_out)
        n_match = sum(1 for r in rows_out if str(r["khop_excel"]).lower() == "true")
        print(
            f"=== TONG KET ({len(rows_out)} bai): khop={n_match}/{len(rows_out)} | "
            f"warm={t_warm_s:.2f}s | old={tot_old:.2f}s | new={tot_new:.2f}s ===",
            flush=True,
        )
        return 0 if all_match else 2
    finally:
        rc._disk_cache_paths = old_disk_cache_paths


if __name__ == "__main__":
    raise SystemExit(main())
