"""Kiểm độc lập thay Codex theo [CLAUDE 19:54]:
1) Chạy bản C firmware oracle (`results/codex_tang_toc_20261215/move_oracle.dll`) trực tiếp qua ctypes
   trên toàn bộ kế hoạch TOPP và TOPP+vid95 của 34 ký tự + 12 bài (KHÔNG dùng `kiem_move_firmware.py`)
   -> `TOOL_TICH_HOP/results/A2_kiem_doc_lap_TOPP_oracle_C.csv`.
2) Kiểm tra tỉ lệ chữ + TOPP+vid95 cho 5 bài vừa tầm với ở cỡ gốc (B6, B8, B9, B10, B12; V42.4 & V42.5)
   với đủ cổng: timer4 <= 29000, C oracle 0 lỗi, preflight, B1 Z, nghiêng, IK, |dZ|/|dXY| bút xuống, khe hở >= 0,3u.
3) Thử CHỈ tự xuống dòng (KHÔNG giảm u) theo vùng với cho 7 bài vượt tầm với (B1-B5, B7, B11; V42.4 & V42.5),
   báo số dòng cần và bài nào vừa + kiểm TOPP+vid95; bài nào vẫn không vừa thì giữ cảnh báo + u_max
   -> `TOOL_TICH_HOP/ket_qua/C6_kiem_12_bai_ti_le_chu_TOPP.csv`.
"""
from __future__ import annotations

import argparse
import csv
import ctypes
import gc
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
sys.dont_write_bytecode = True

import numpy as np

SCRIPT_PATH = Path(__file__).resolve()
TOOL_ROOT = SCRIPT_PATH.parents[1]
RESULTS_DIR = TOOL_ROOT / "results"
KET_QUA_DIR = TOOL_ROOT / "ket_qua"
ORACLE_DLL_PATH = RESULTS_DIR / "codex_tang_toc_20261215" / "move_oracle.dll"
NPZ_34_DIR = RESULTS_DIR / "a2_time_34_20261215"
REF_34_CSV = RESULTS_DIR / "A2_lap_lich_khong_deu_34_ky_tu.csv"
REF_12_CSV = RESULTS_DIR / "A2_lap_lich_khong_deu_12_bai.csv"

OUT_ORACLE_CSV = RESULTS_DIR / "A2_kiem_doc_lap_TOPP_oracle_C.csv"
OUT_TILE_TOPP_CSV = KET_QUA_DIR / "C6_kiem_12_bai_ti_le_chu_TOPP.csv"
OUT_TILE_TOPP_V2_CSV = KET_QUA_DIR / "C6_kiem_12_bai_ti_le_chu_TOPP_v2.csv"

KHO_GIAY_LIST: Tuple[Tuple[str, float, float], ...] = (
    ("A4_ngang", 267.0, 180.0),
    ("A3_ngang", 400.0, 267.0),
)

if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from scripts.kiem_12_bai_a1 import BAI_CHUAN_12  # noqa: E402
from tich_hop import ghep_chu as gc_mod  # noqa: E402
from tich_hop.dieu_khien import SCALES_STEP_PER_DEG, _load_giao_dien_modules  # noqa: E402
from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402
from tich_hop.lap_lich_khong_deu import (  # noqa: E402
    MAX_SEGMENTS_TIMER4,
    do_sai_so_but_xuong_theo_s,
    do_toc_do_dau_but_tren_giay,
    do_toc_do_video_nguon,
    lap_ke_hoach_khong_deu,
)
from tich_hop.quy_dao import QuyDao  # noqa: E402
from tich_hop.ti_le_chu_viet import (  # noqa: E402
    bo_cuc_va_ghep_ti_le,
    chuyen_sang_he_robot_cung,
    kiem_tra_tam_voi_va_ik_ti_le,
)

KY_TU_34_MAC_DINH: Tuple[str, ...] = (
    "A", "Ă", "Â", "B", "C", "D", "Đ", "E", "Ê", "G", "H", "I", "K", "L",
    "M", "N", "O", "Ô", "Ơ", "P", "Q", "R", "S", "T", "U", "Ư", "V", "X",
    "Y", "Á", "À", "Ả", "Ã", "Ạ",
)
PHIEN_BAN_LIST: Tuple[str, ...] = ("V42.4", "V42.5")
TOC_DO_MUC: Tuple[Tuple[float, float], ...] = ((50.0, 50.0), (50.0, 10.0))

BAI_VUA_GOC = {"B6", "B8", "B9", "B10", "B12"}
BAI_VUOT_GOC = {"B1", "B2", "B3", "B4", "B5", "B7", "B11"}

_DLL_CACHE: Optional[ctypes.CDLL] = None


def _load_oracle_dll() -> ctypes.CDLL:
    global _DLL_CACHE
    if _DLL_CACHE is not None:
        return _DLL_CACHE
    if not ORACLE_DLL_PATH.is_file():
        raise FileNotFoundError(f"Không tìm thấy bản C oracle: {ORACLE_DLL_PATH}")
    dll = ctypes.CDLL(str(ORACLE_DLL_PATH))
    ptr_i32 = ctypes.POINTER(ctypes.c_int32)
    dll.move_oracle.argtypes = [
        ctypes.c_uint32,
        ptr_i32,
        ptr_i32,
        ptr_i32,
        ctypes.c_int,
        ptr_i32,
    ]
    dll.move_oracle.restype = ctypes.c_int
    _DLL_CACHE = dll
    return dll


def kiem_tra_points_oracle_c(points: np.ndarray, *, kiem_tra_dung_cuoi: bool = True) -> Dict[str, Any]:
    """Kiểm từng đoạn MOVE trong `points` chỉ bằng bản C oracle `move_oracle.dll`."""
    dll = _load_oracle_dll()
    ptr_i32 = ctypes.POINTER(ctypes.c_int32)
    pts = np.asarray(points, dtype=np.float64)
    sc = np.asarray(SCALES_STEP_PER_DEG, dtype=np.float64)
    steps_all = np.rint(pts[:, 1:7] * sc[None, :]).astype(np.int32)
    t_all = pts[:, 0]

    base = np.ascontiguousarray(steps_all[0].copy(), dtype=np.int32)
    rates = np.zeros(6, dtype=np.int32)
    out_rate = np.zeros(6, dtype=np.int32)
    has_prev = 0
    last_us = 20000

    n_segs = max(0, len(pts) - 1)
    r_counts = {2: 0, 3: 0, 5: 0, 7: 0, "other": 0}
    so_loi_chuoi = 0
    first_err = ""

    fn = dll.move_oracle
    for k in range(n_segs):
        us = int(round((float(t_all[k + 1]) - float(t_all[k])) * 1_000_000.0))
        target = np.ascontiguousarray(steps_all[k + 1], dtype=np.int32)
        reason = int(
            fn(
                ctypes.c_uint32(max(us, 0)),
                base.ctypes.data_as(ptr_i32),
                rates.ctypes.data_as(ptr_i32),
                target.ctypes.data_as(ptr_i32),
                ctypes.c_int(has_prev),
                out_rate.ctypes.data_as(ptr_i32),
            )
        )
        if reason != 0:
            so_loi_chuoi += 1
            if reason in r_counts:
                r_counts[reason] += 1
            else:
                r_counts["other"] += 1
            if not first_err:
                first_err = f"seg={k},us={us},reason={reason}"
        else:
            np.copyto(base, target)
            np.copyto(rates, out_rate)
            has_prev = 1
            if us > 0:
                last_us = us

    loi_dung_cuoi = 0
    if kiem_tra_dung_cuoi and has_prev:
        stop_reason = int(
            fn(
                ctypes.c_uint32(last_us),
                base.ctypes.data_as(ptr_i32),
                rates.ctypes.data_as(ptr_i32),
                base.ctypes.data_as(ptr_i32),
                ctypes.c_int(1),
                out_rate.ctypes.data_as(ptr_i32),
            )
        )
        if stop_reason != 0:
            loi_dung_cuoi = 1
            if stop_reason in r_counts:
                r_counts[stop_reason] += 1
            else:
                r_counts["other"] += 1
            if not first_err:
                first_err = f"stop_last,us={last_us},reason={stop_reason}"

    so_loi_tong = so_loi_chuoi + loi_dung_cuoi
    return {
        "n_segs": n_segs,
        "c_so_loi_chuoi": so_loi_chuoi,
        "c_loi_dung_cuoi": loi_dung_cuoi,
        "c_so_loi_tong": so_loi_tong,
        "c_r2": r_counts[2],
        "c_r3": r_counts[3],
        "c_r5": r_counts[5],
        "c_r7": r_counts[7],
        "c_r_khac": r_counts["other"],
        "c_ok": so_loi_tong == 0,
        "c_loi_dau_tien": first_err,
    }


def _don_cache_xla() -> None:
    for mods in (gc_mod._XLA_CACHE or {}).values():
        vp = mods.get("v21_plan")
        if vp is not None:
            getattr(vp, "_PLAN_CACHE", {}).clear()
            getattr(vp, "_IK_CACHE", {}).clear()
        rc = mods.get("robot_compose")
        if rc is not None:
            getattr(rc, "_LETTER_CACHE", {}).clear()
    gc.collect()


def _worker_env() -> Dict[str, str]:
    env = dict(os.environ)
    env["OPENBLAS_NUM_THREADS"] = "1"
    env["OMP_NUM_THREADS"] = "1"
    env["MKL_NUM_THREADS"] = "1"
    env["MPLBACKEND"] = "Agg"
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    return env


def _doc_ref_map(csv_path: Path, key_cols: Sequence[str]) -> Dict[Tuple[str, ...], Dict[str, str]]:
    if not csv_path.is_file():
        return {}
    out: Dict[Tuple[str, ...], Dict[str, str]] = {}
    with csv_path.open("r", encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            k = tuple(str(row.get(c, "")) for c in key_cols)
            out[k] = row
    return out


def _trich_pha_d2(kh: Any) -> Tuple[np.ndarray, np.ndarray]:
    n1, n2, _ = kh.phase_points
    i0 = max(0, int(n1) - 1) if n2 > 0 else 0
    i1 = min(len(kh.points), i0 + int(n2)) if n2 > 0 else len(kh.points)
    return kh.points[i0:i1], kh.but_xuong_planned[i0:i1]


def _tilt_max_deg(rpy_deg: np.ndarray) -> float:
    rx = np.radians(rpy_deg[:, 0])
    ry = np.radians(rpy_deg[:, 1])
    r22 = np.cos(ry) * np.cos(rx)
    return float(np.max(np.degrees(np.arccos(np.clip(-r22, -1.0, 1.0)))))


def _kiem_topp_va_oracle_c(
    qd: QuyDao,
    *,
    v_rps: float,
    a_rps2: float,
    v_giay_max_mm_s: Optional[float],
) -> Tuple[Any, Dict[str, Any]]:
    kh_full = lap_ke_hoach_khong_deu(
        qd,
        bat_co=True,
        v_max_rps=float(v_rps),
        a_max_rps2=float(a_rps2),
        dt_s=0.02,
        auto_nang_dt=True,
        max_segments_file=MAX_SEGMENTS_TIMER4,
        v_giay_max_mm_s=v_giay_max_mm_s,
    )
    res = kiem_tra_points_oracle_c(kh_full.points, kiem_tra_dung_cuoi=True)
    parts = qd.tach_cac_phan()
    so_doan_phan_max = int(kh_full.n_segments)
    so_loi_phan = 0
    if kh_full.n_segments > MAX_SEGMENTS_TIMER4 and len(parts) > 1:
        so_doan_phan_max = 0
        for p_idx in range(len(parts)):
            kh_p = lap_ke_hoach_khong_deu(
                qd,
                bat_co=True,
                v_max_rps=float(v_rps),
                a_max_rps2=float(a_rps2),
                dt_s=0.02,
                part_index=p_idx,
                auto_nang_dt=True,
                max_segments_file=MAX_SEGMENTS_TIMER4,
                v_giay_max_mm_s=v_giay_max_mm_s,
            )
            so_doan_phan_max = max(so_doan_phan_max, int(kh_p.n_segments))
            rp = kiem_tra_points_oracle_c(kh_p.points, kiem_tra_dung_cuoi=True)
            so_loi_phan += int(rp["c_so_loi_tong"])
            res["c_r2"] += rp["c_r2"]
            res["c_r3"] += rp["c_r3"]
            res["c_r5"] += rp["c_r5"]
            res["c_r7"] += rp["c_r7"]
            res["c_r_khac"] += rp["c_r_khac"]
            if not res["c_loi_dau_tien"] and rp["c_loi_dau_tien"]:
                res["c_loi_dau_tien"] = f"part={p_idx}:{rp['c_loi_dau_tien']}"
    res["c_so_loi_phan"] = so_loi_phan
    res["c_so_loi_tong"] = int(res["c_so_loi_tong"]) + so_loi_phan
    res["c_ok"] = res["c_so_loi_tong"] == 0
    res["so_doan_phan_max"] = so_doan_phan_max
    return kh_full, res


def _worker_oracle_34(ver: str) -> List[Dict[str, Any]]:
    ref_map = _doc_ref_map(REF_34_CSV, ("id", "phien_ban", "v_rps", "a_rps2"))
    chars = list(dict.fromkeys(k[0] for k in ref_map.keys())) or list(KY_TU_34_MAC_DINH)
    rows: List[Dict[str, Any]] = []
    for ch in chars:
        npz_p = NPZ_34_DIR / f"{ver}_{ord(ch)}.npz"
        with np.load(npz_p) as z:
            qd = QuyDao(
                t_s=np.asarray(z["t"], dtype=np.float64),
                xyz_mm=np.asarray(z["xyz"], dtype=np.float64),
                rpy_deg=np.asarray(z["rpy"], dtype=np.float64),
                q_deg=np.asarray(z["q"], dtype=np.float64),
                but_xuong=np.asarray(z["pd"], dtype=bool),
                meta={"chuoi": ch, "phien_ban_xu_ly_anh": ver},
            )
        vv = do_toc_do_video_nguon(qd)
        v_vid = float(vv["v_video_p95_mm_s"])
        for v_rps, a_rps2 in TOC_DO_MUC:
            ref = ref_map.get((ch, ver, str(int(v_rps)), str(int(a_rps2))), {})
            for pa_name, v_cap, bang_col in (
                ("TOPP", None, "d2_moi_s"),
                ("TOPP+vid95", v_vid if v_vid > 0 else None, "d2_topp_video_s"),
            ):
                kh, oc = _kiem_topp_va_oracle_c(qd, v_rps=v_rps, a_rps2=a_rps2, v_giay_max_mm_s=v_cap)
                d2_s = round(float(kh.phase_durations_s[1]), 4)
                d2_ref = float(ref[bang_col]) if ref.get(bang_col) else ""
                chenh = round(abs(d2_s - d2_ref), 6) if isinstance(d2_ref, float) else ""
                rows.append(
                    {
                        "bo": "34_ky_tu",
                        "id": ch,
                        "chuoi": ch,
                        "co_chu_mm": 40.0,
                        "phien_ban": ver,
                        "phuong_an": pa_name,
                        "v_rps": int(v_rps),
                        "a_rps2": int(a_rps2),
                        "v_tran_video_mm_s": "" if v_cap is None else round(float(v_cap), 3),
                        "kh_ok": bool(kh.ok),
                        "dt_us": int(kh.dt_us_thuc_te),
                        "d2_s": d2_s,
                        "tong_t_s": round(float(kh.duration_s), 4),
                        "so_doan": int(kh.n_segments),
                        "max_doan_phan": int(oc["so_doan_phan_max"]),
                        "timer4_ok": int(oc["so_doan_phan_max"]) <= MAX_SEGMENTS_TIMER4,
                        "preflight_ok": bool(kh.preflight.get("is_valid", False)),
                        "d2_bang_s": d2_ref,
                        "chenh_d2_vs_bang_s": chenh,
                        "c_so_loi_chuoi": int(oc["c_so_loi_chuoi"]),
                        "c_loi_dung_cuoi": int(oc["c_loi_dung_cuoi"]),
                        "c_so_loi_phan": int(oc["c_so_loi_phan"]),
                        "c_so_loi_tong": int(oc["c_so_loi_tong"]),
                        "c_r3": int(oc["c_r3"]),
                        "c_r5": int(oc["c_r5"]),
                        "c_r7": int(oc["c_r7"]),
                        "c_oracle_ok": bool(oc["c_ok"]),
                        "c_loi_dau_tien": oc["c_loi_dau_tien"],
                    }
                )
    return rows


def _worker_oracle_12(ver: str) -> List[Dict[str, Any]]:
    ref_map = _doc_ref_map(REF_12_CSV, ("id", "phien_ban", "v_rps", "a_rps2"))
    rows: List[Dict[str, Any]] = []
    for bid, chuoi, co_goc in BAI_CHUAN_12:
        _don_cache_xla()
        qd = tao_quy_dao(chuoi, co_chu_mm=float(co_goc), cfg={"phien_ban_xu_ly_anh": ver})
        co_thuc = float(qd.meta.get("co_chu_mm", co_goc))
        vv = do_toc_do_video_nguon(qd)
        v_vid = float(vv["v_video_p95_mm_s"])
        for v_rps, a_rps2 in TOC_DO_MUC:
            ref = ref_map.get((bid, ver, str(int(v_rps)), str(int(a_rps2))), {})
            for pa_name, v_cap, bang_col in (
                ("TOPP", None, "d2_moi_s"),
                ("TOPP+vid95", v_vid if v_vid > 0 else None, "d2_topp_video_s"),
            ):
                kh, oc = _kiem_topp_va_oracle_c(qd, v_rps=v_rps, a_rps2=a_rps2, v_giay_max_mm_s=v_cap)
                d2_s = round(float(kh.phase_durations_s[1]), 4)
                d2_ref = float(ref[bang_col]) if ref.get(bang_col) else ""
                chenh = round(abs(d2_s - d2_ref), 6) if isinstance(d2_ref, float) else ""
                rows.append(
                    {
                        "bo": "12_bai",
                        "id": bid,
                        "chuoi": chuoi,
                        "co_chu_mm": round(co_thuc, 2),
                        "phien_ban": ver,
                        "phuong_an": pa_name,
                        "v_rps": int(v_rps),
                        "a_rps2": int(a_rps2),
                        "v_tran_video_mm_s": "" if v_cap is None else round(float(v_cap), 3),
                        "kh_ok": bool(kh.ok),
                        "dt_us": int(kh.dt_us_thuc_te),
                        "d2_s": d2_s,
                        "tong_t_s": round(float(kh.duration_s), 4),
                        "so_doan": int(kh.n_segments),
                        "max_doan_phan": int(oc["so_doan_phan_max"]),
                        "timer4_ok": int(oc["so_doan_phan_max"]) <= MAX_SEGMENTS_TIMER4,
                        "preflight_ok": bool(kh.preflight.get("is_valid", False)),
                        "d2_bang_s": d2_ref,
                        "chenh_d2_vs_bang_s": chenh,
                        "c_so_loi_chuoi": int(oc["c_so_loi_chuoi"]),
                        "c_loi_dung_cuoi": int(oc["c_loi_dung_cuoi"]),
                        "c_so_loi_phan": int(oc["c_so_loi_phan"]),
                        "c_so_loi_tong": int(oc["c_so_loi_tong"]),
                        "c_r3": int(oc["c_r3"]),
                        "c_r5": int(oc["c_r5"]),
                        "c_r7": int(oc["c_r7"]),
                        "c_oracle_ok": bool(oc["c_ok"]),
                        "c_loi_dau_tien": oc["c_loi_dau_tien"],
                    }
                )
    return rows


def run_mode_oracle() -> int:
    t0 = time.perf_counter()
    all_rows: List[Dict[str, Any]] = []
    env = _worker_env()
    with tempfile.TemporaryDirectory(prefix="ag_oracle_c_") as tmp:
        tmp_d = Path(tmp)
        for kind, flag in (("34", "--worker-oracle-34"), ("12", "--worker-oracle-12")):
            for ver in PHIEN_BAN_LIST:
                out_j = tmp_d / f"{kind}_{ver}.json"
                subprocess.run(
                    [sys.executable, str(SCRIPT_PATH), flag, ver, str(out_j)],
                    check=True,
                    env=env,
                )
                part_rows = json.loads(out_j.read_text(encoding="utf-8"))
                all_rows.extend(part_rows)
                ok_cnt = sum(1 for r in part_rows if r["c_oracle_ok"])
                err_tot = sum(int(r["c_so_loi_tong"]) for r in part_rows)
                max_diff = max((float(r["chenh_d2_vs_bang_s"]) for r in part_rows if r["chenh_d2_vs_bang_s"] != ""), default=0.0)
                print(
                    f"[oracle {kind}/{ver}] rows={len(part_rows)} c_ok={ok_cnt}/{len(part_rows)} "
                    f"c_err_tot={err_tot} max_d2_diff={max_diff:.6f}s",
                    flush=True,
                )

    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    with OUT_ORACLE_CSV.open("w", encoding="utf-8-sig", newline="") as f:
        fn = list(all_rows[0].keys())
        w = csv.DictWriter(f, fieldnames=fn)
        w.writeheader()
        w.writerows(all_rows)
    tot_ok = sum(1 for r in all_rows if r["c_oracle_ok"])
    tot_err = sum(int(r["c_so_loi_tong"]) for r in all_rows)
    print(
        f"HOAN_TAT_ORACLE ({time.perf_counter()-t0:.1f}s): {tot_ok}/{len(all_rows)} C-oracle OK "
        f"(tong_loi={tot_err}) -> {OUT_ORACLE_CSV}",
        flush=True,
    )
    return 0


def _tat_ca_phan_hoach_dong(words: Sequence[str]) -> List[List[str]]:
    """Sinh mọi cách chia dòng hợp lệ giữ đúng thứ tự từ (không bẻ giữa từ)."""
    n = len(words)
    if n <= 1:
        return [list(words)]
    out: List[List[str]] = []
    for mask in range(1 << (n - 1)):
        lines: List[List[str]] = [[words[0]]]
        for i in range(n - 1):
            if (mask >> i) & 1:
                lines.append([words[i + 1]])
            else:
                lines[-1].append(words[i + 1])
        out.append([" ".join(ln) for ln in lines])
    return out


def _tim_bo_cuc_chia_dong_vua(
    chuoi: str,
    u_mm: float,
    ver: str,
    ik_mod: Any,
    ts_mod: Any,
) -> Dict[str, Any]:
    """Thử CHỈ chia dòng (không giảm `u`) để tìm các phương án vừa tầm với + IK."""
    words = [w for w in str(chuoi).replace("\n", " ").split(" ") if w]
    partitions = _tat_ca_phan_hoach_dong(words)
    ok_cands: List[Dict[str, Any]] = []
    best_any: Optional[Dict[str, Any]] = None

    for lines in partitions:
        text_split = "\n".join(lines)
        bc = bo_cuc_va_ghep_ti_le(text_split, float(u_mm), ver, chieu_rong_dong_mm=0.0, tu_xuong_dong=False)
        xyz, rpy = chuyen_sang_he_robot_cung(bc)
        chk = kiem_tra_tam_voi_va_ik_ti_le(xyz, rpy, ik_mod, ts_mod)
        tv = chk["tam_voi_robot"]
        ik = chk["ik_info"]
        blk = bc["block_box_read_mm"]
        cand = {
            "n_lines": len(lines),
            "text_split": text_split,
            "label": " / ".join(lines),
            "vua": bool(chk["vua_tam_voi_va_ik"]),
            "r_3d_max_mm": float(tv["r_3d_max_mm"]),
            "q_min_margin_deg": float(ik["q_min_margin_deg"]) if ik.get("q_min_margin_deg") is not None else -999.0,
            "ik_fail": int(ik["failed_count"]),
            "w_mm": round(float(blk[2] - blk[0]), 2),
            "h_mm": round(float(blk[3] - blk[1]), 2),
        }
        if best_any is None or (cand["ik_fail"], cand["r_3d_max_mm"]) < (best_any["ik_fail"], best_any["r_3d_max_mm"]):
            best_any = cand
        if cand["vua"]:
            ok_cands.append(cand)

    if ok_cands:
        # Ưu tiên khoảng r_3d_max nhỏ nhất; nếu gần bằng nhau ưu tiên margin góc khớp lớn nhất và ít dòng nhất
        chosen = min(ok_cands, key=lambda c: (round(c["r_3d_max_mm"], 2), -c["q_min_margin_deg"], c["n_lines"]))
        so_dong_ok = sorted({int(c["n_lines"]) for c in ok_cands})
        return {
            "vua_bang_xuong_dong": True,
            "cac_so_dong_vua": ",".join(str(x) for x in so_dong_ok),
            "so_dong_vua_min": int(min(so_dong_ok)),
            "so_dong_chon": int(chosen["n_lines"]),
            "bo_cuc_dong_chon": chosen["label"],
            "text_chon": chosen["text_split"],
            "w_mm": chosen["w_mm"],
            "h_mm": chosen["h_mm"],
            "r_3d_tot_nhat_mm": chosen["r_3d_max_mm"],
        }

    # Không vừa ở bất kỳ phân hoạch nào tại u hiện tại: tính u_max lớn nhất vừa khi chia dòng tốt nhất
    u_max_vua_dong = 0.0
    best_u_layout = best_any["label"] if best_any else ""
    best_u_lines = best_any["n_lines"] if best_any else len(words)

    def _fits_u_split(u_t: float, txt_sp: str) -> bool:
        bc_t = bo_cuc_va_ghep_ti_le(txt_sp, u_t, ver, chieu_rong_dong_mm=0.0, tu_xuong_dong=False)
        xyz_t, rpy_t = chuyen_sang_he_robot_cung(bc_t)
        return bool(kiem_tra_tam_voi_va_ik_ti_le(xyz_t, rpy_t, ik_mod, ts_mod)["vua_tam_voi_va_ik"])

    # Tìm phân hoạch 2..len(words) dòng tốt nhất cho u tối đa
    for cand_l in sorted(partitions, key=lambda ls: (len(ls) == 1, abs(len(ls) - 3))):
        txt_c = "\n".join(cand_l)
        lo, hi = 10.0, float(u_mm)
        if not _fits_u_split(lo, txt_c):
            continue
        best_c = lo
        for _ in range(12):
            mid = 0.5 * (lo + hi)
            if _fits_u_split(mid, txt_c):
                best_c = mid
                lo = mid
            else:
                hi = mid
        if best_c > u_max_vua_dong:
            u_max_vua_dong = best_c
            best_u_layout = " / ".join(cand_l)
            best_u_lines = len(cand_l)

    return {
        "vua_bang_xuong_dong": False,
        "cac_so_dong_vua": "",
        "so_dong_vua_min": 0,
        "so_dong_chon": 0,
        "bo_cuc_dong_chon": f"KHONG_VUA_O_U={u_mm:g} (u_max~{u_max_vua_dong:.1f}mm o {best_u_lines} dong: {best_u_layout})",
        "text_chon": None,
        "w_mm": best_any["w_mm"] if best_any else 0.0,
        "h_mm": best_any["h_mm"] if best_any else 0.0,
        "r_3d_tot_nhat_mm": best_any["r_3d_max_mm"] if best_any else 0.0,
        "u_max_vua_dong_mm": round(float(u_max_vua_dong), 1),
    }


def _worker_tile_topp(ver: str) -> List[Dict[str, Any]]:
    ik_mod, ts_mod = gc_mod._load_giao_dien_ik()
    dh_thuan = _load_giao_dien_modules()["dh_thuan"]
    rows: List[Dict[str, Any]] = []

    for bid, chuoi, co_goc in BAI_CHUAN_12:
        _don_cache_xla()
        u_use = 40.0 if float(co_goc) <= 0.0 else float(co_goc)
        nhom_bai = "vua_tam_voi_goc" if bid in BAI_VUA_GOC else "vuot_tam_voi_a4_goc"

        if bid in BAI_VUA_GOC:
            qd = tao_quy_dao(chuoi, co_chu_mm=u_use, cfg={"phien_ban_xu_ly_anh": ver, "ti_le_chu_viet": True})
            tl = qd.meta["ti_le_chu_viet"]
            ik = qd.meta["ik"]
            tv = qd.meta["tam_voi_robot"]
            comp = qd.meta.get("compose_summary") or {}
            blk = tl["block_box_read_mm"]
            b1_z = comp.get("b1_z_max_mm")
            tilt_m = _tilt_max_deg(qd.rpy_deg)
            z_lim = float(np.max(qd.xyz_mm[qd.but_xuong, 2])) + 1.0 if np.any(qd.but_xuong) else None
            vv = do_toc_do_video_nguon(qd)
            v_vid = float(vv["v_video_p95_mm_s"])

            for v_rps, a_rps2 in TOC_DO_MUC:
                kh, oc = _kiem_topp_va_oracle_c(
                    qd,
                    v_rps=v_rps,
                    a_rps2=a_rps2,
                    v_giay_max_mm_s=v_vid if v_vid > 0 else None,
                )
                pts_d2, pd_d2 = _trich_pha_d2(kh)
                vg = do_toc_do_dau_but_tren_giay(pts_d2, pd_d2, z_max_giay_mm=z_lim, dh_thuan=dh_thuan)
                ss = do_sai_so_but_xuong_theo_s(qd, pts_d2, dh_thuan=dh_thuan)
                timer4_ok = int(oc["so_doan_phan_max"]) <= MAX_SEGMENTS_TIMER4
                pre_ok = bool(kh.preflight.get("is_valid", False))
                dat_all = bool(
                    tv["trong_tam_voi_hinh_hoc"]
                    and ik["ok"]
                    and int(ik["jump_count"]) == 0
                    and not tl["tu_thu_nho"]
                    and bool(tl.get("dat_khe_ho_03u", True))
                    and (b1_z is None or float(b1_z) <= 1.60 + 1e-9)
                    and tilt_m <= 45.0 + 1e-9
                    and timer4_ok
                    and pre_ok
                    and oc["c_ok"]
                    and float(ss["max_dz_but_xuong_mm"]) <= 0.02 + 1e-9
                    and float(ss["max_dxy_but_xuong_mm"]) <= 0.05 + 1e-9
                )
                rows.append(
                    {
                        "phien_ban": ver,
                        "bai_id": bid,
                        "nhom_bai": nhom_bai,
                        "chuoi": chuoi,
                        "u_yeu_cau_mm": u_use,
                        "co_chu_goc_mm": float(co_goc),
                        "tu_thu_nho": bool(tl["tu_thu_nho"]),
                        "vua_bang_xuong_dong": True,
                        "cac_so_dong_vua": str(len(tl["baselines_read_y_mm"])),
                        "so_dong_vua_min": len(tl["baselines_read_y_mm"]),
                        "so_dong_chon": len(tl["baselines_read_y_mm"]),
                        "bo_cuc_dong_chon": chuoi,
                        "chieu_rong_khoi_mm": round(float(blk[2] - blk[0]), 2),
                        "chieu_cao_khoi_mm": round(float(blk[3] - blk[1]), 2),
                        "u_max_vua_a4_mm": u_use,
                        "u_max_vua_dong_mm": u_use,
                        "tam_voi_ok": tv["trong_tam_voi_hinh_hoc"],
                        "r_3d_max_mm": tv["r_3d_max_mm"],
                        "ik_ok": ik["ok"],
                        "ik_jump_count": ik["jump_count"],
                        "q_min_margin_deg": ik.get("q_min_margin_deg"),
                        "b1_z_max_mm": b1_z,
                        "tilt_max_deg": round(tilt_m, 3),
                        "khe_ho_nho_nhat_mm": tl.get("khe_ho_nho_nhat_mm", ""),
                        "khe_ho_nho_nhat_u": tl.get("khe_ho_nho_nhat_u", ""),
                        "dat_khe_ho_03u": tl.get("dat_khe_ho_03u", True),
                        "v_rps": int(v_rps),
                        "a_rps2": int(a_rps2),
                        "v_tran_video_mm_s": round(v_vid, 3),
                        "dt_us": int(kh.dt_us_thuc_te),
                        "d2_s": round(float(kh.phase_durations_s[1]), 4),
                        "tong_t_s": round(float(kh.duration_s), 4),
                        "so_doan": int(kh.n_segments),
                        "max_doan_phan": int(oc["so_doan_phan_max"]),
                        "timer4_ok": timer4_ok,
                        "preflight_ok": pre_ok,
                        "c_so_loi_tong": int(oc["c_so_loi_tong"]),
                        "c_oracle_ok": bool(oc["c_ok"]),
                        "v_giay_p95_mm_s": round(float(vg["v_giay_p95_mm_s"]), 3),
                        "max_dz_but_xuong_mm": round(float(ss["max_dz_but_xuong_mm"]), 5),
                        "max_dxy_but_xuong_mm": round(float(ss["max_dxy_but_xuong_mm"]), 5),
                        "dat_toan_bo": dat_all,
                        "ghi_chu": "",
                    }
                )
        else:
            # Phần (3): bài vượt tầm với ở bố cục A4 gốc — giữ u gốc, thử chỉ chia dòng
            qd_a4 = tao_quy_dao(chuoi, co_chu_mm=u_use, cfg={"phien_ban_xu_ly_anh": ver, "ti_le_chu_viet": True})
            cb_a4 = (qd_a4.meta["ti_le_chu_viet"].get("canh_bao_tam_voi") or {})
            u_max_a4 = cb_a4.get("u_max_vua_tam_voi_mm", "")
            split_info = _tim_bo_cuc_chia_dong_vua(chuoi, u_use, ver, ik_mod, ts_mod)

            if split_info["vua_bang_xuong_dong"] and split_info["text_chon"] is not None:
                qd_sp = tao_quy_dao(
                    split_info["text_chon"],
                    co_chu_mm=u_use,
                    vi_tri_giay={"wrap": False},
                    cfg={"phien_ban_xu_ly_anh": ver, "ti_le_chu_viet": True},
                )
                tl = qd_sp.meta["ti_le_chu_viet"]
                ik = qd_sp.meta["ik"]
                tv = qd_sp.meta["tam_voi_robot"]
                comp = qd_sp.meta.get("compose_summary") or {}
                b1_z = comp.get("b1_z_max_mm")
                tilt_m = _tilt_max_deg(qd_sp.rpy_deg)
                z_lim = float(np.max(qd_sp.xyz_mm[qd_sp.but_xuong, 2])) + 1.0 if np.any(qd_sp.but_xuong) else None
                vv = do_toc_do_video_nguon(qd_sp)
                v_vid = float(vv["v_video_p95_mm_s"])

                for v_rps, a_rps2 in TOC_DO_MUC:
                    kh, oc = _kiem_topp_va_oracle_c(
                        qd_sp,
                        v_rps=v_rps,
                        a_rps2=a_rps2,
                        v_giay_max_mm_s=v_vid if v_vid > 0 else None,
                    )
                    pts_d2, pd_d2 = _trich_pha_d2(kh)
                    vg = do_toc_do_dau_but_tren_giay(pts_d2, pd_d2, z_max_giay_mm=z_lim, dh_thuan=dh_thuan)
                    ss = do_sai_so_but_xuong_theo_s(qd_sp, pts_d2, dh_thuan=dh_thuan)
                    timer4_ok = int(oc["so_doan_phan_max"]) <= MAX_SEGMENTS_TIMER4
                    pre_ok = bool(kh.preflight.get("is_valid", False))
                    dat_all = bool(
                        tv["trong_tam_voi_hinh_hoc"]
                        and ik["ok"]
                        and int(ik["jump_count"]) == 0
                        and not tl["tu_thu_nho"]
                        and bool(tl.get("dat_khe_ho_03u", True))
                        and (b1_z is None or float(b1_z) <= 1.60 + 1e-9)
                        and tilt_m <= 45.0 + 1e-9
                        and timer4_ok
                        and pre_ok
                        and oc["c_ok"]
                        and float(ss["max_dz_but_xuong_mm"]) <= 0.02 + 1e-9
                        and float(ss["max_dxy_but_xuong_mm"]) <= 0.05 + 1e-9
                    )
                    rows.append(
                        {
                            "phien_ban": ver,
                            "bai_id": bid,
                            "nhom_bai": nhom_bai,
                            "chuoi": chuoi,
                            "u_yeu_cau_mm": u_use,
                            "co_chu_goc_mm": float(co_goc),
                            "tu_thu_nho": bool(tl["tu_thu_nho"]),
                            "vua_bang_xuong_dong": True,
                            "cac_so_dong_vua": split_info["cac_so_dong_vua"],
                            "so_dong_vua_min": split_info["so_dong_vua_min"],
                            "so_dong_chon": split_info["so_dong_chon"],
                            "bo_cuc_dong_chon": split_info["bo_cuc_dong_chon"],
                            "chieu_rong_khoi_mm": split_info["w_mm"],
                            "chieu_cao_khoi_mm": split_info["h_mm"],
                            "u_max_vua_a4_mm": u_max_a4,
                            "u_max_vua_dong_mm": u_use,
                            "tam_voi_ok": tv["trong_tam_voi_hinh_hoc"],
                            "r_3d_max_mm": tv["r_3d_max_mm"],
                            "ik_ok": ik["ok"],
                            "ik_jump_count": ik["jump_count"],
                            "q_min_margin_deg": ik.get("q_min_margin_deg"),
                            "b1_z_max_mm": b1_z,
                            "tilt_max_deg": round(tilt_m, 3),
                            "khe_ho_nho_nhat_mm": tl.get("khe_ho_nho_nhat_mm", ""),
                            "khe_ho_nho_nhat_u": tl.get("khe_ho_nho_nhat_u", ""),
                            "dat_khe_ho_03u": tl.get("dat_khe_ho_03u", True),
                            "v_rps": int(v_rps),
                            "a_rps2": int(a_rps2),
                            "v_tran_video_mm_s": round(v_vid, 3),
                            "dt_us": int(kh.dt_us_thuc_te),
                            "d2_s": round(float(kh.phase_durations_s[1]), 4),
                            "tong_t_s": round(float(kh.duration_s), 4),
                            "so_doan": int(kh.n_segments),
                            "max_doan_phan": int(oc["so_doan_phan_max"]),
                            "timer4_ok": timer4_ok,
                            "preflight_ok": pre_ok,
                            "c_so_loi_tong": int(oc["c_so_loi_tong"]),
                            "c_oracle_ok": bool(oc["c_ok"]),
                            "v_giay_p95_mm_s": round(float(vg["v_giay_p95_mm_s"]), 3),
                            "max_dz_but_xuong_mm": round(float(ss["max_dz_but_xuong_mm"]), 5),
                            "max_dxy_but_xuong_mm": round(float(ss["max_dxy_but_xuong_mm"]), 5),
                            "dat_toan_bo": dat_all,
                            "ghi_chu": (
                                "Vuot tam voi khi ep A4 (267mm) nhung VUA 100% khi chi chia dong theo vung voi "
                                "(giu nguyen u; co the vuot chieu ngang A4 297mm)"
                            ),
                        }
                    )
            else:
                tl_a4 = qd_a4.meta["ti_le_chu_viet"]
                rows.append(
                    {
                        "phien_ban": ver,
                        "bai_id": bid,
                        "nhom_bai": nhom_bai,
                        "chuoi": chuoi,
                        "u_yeu_cau_mm": u_use,
                        "co_chu_goc_mm": float(co_goc),
                        "tu_thu_nho": False,
                        "vua_bang_xuong_dong": False,
                        "cac_so_dong_vua": "",
                        "so_dong_vua_min": 0,
                        "so_dong_chon": 0,
                        "bo_cuc_dong_chon": split_info["bo_cuc_dong_chon"],
                        "chieu_rong_khoi_mm": split_info["w_mm"],
                        "chieu_cao_khoi_mm": split_info["h_mm"],
                        "u_max_vua_a4_mm": u_max_a4,
                        "u_max_vua_dong_mm": split_info.get("u_max_vua_dong_mm", ""),
                        "tam_voi_ok": qd_a4.meta["tam_voi_robot"]["trong_tam_voi_hinh_hoc"],
                        "r_3d_max_mm": split_info["r_3d_tot_nhat_mm"],
                        "ik_ok": False,
                        "ik_jump_count": 0,
                        "q_min_margin_deg": "",
                        "b1_z_max_mm": (qd_a4.meta.get("compose_summary") or {}).get("b1_z_max_mm"),
                        "tilt_max_deg": round(_tilt_max_deg(qd_a4.rpy_deg), 3),
                        "khe_ho_nho_nhat_mm": tl_a4.get("khe_ho_nho_nhat_mm", ""),
                        "khe_ho_nho_nhat_u": tl_a4.get("khe_ho_nho_nhat_u", ""),
                        "dat_khe_ho_03u": tl_a4.get("dat_khe_ho_03u", True),
                        "v_rps": "",
                        "a_rps2": "",
                        "v_tran_video_mm_s": "",
                        "dt_us": 0,
                        "d2_s": "",
                        "tong_t_s": "",
                        "so_doan": 0,
                        "max_doan_phan": 0,
                        "timer4_ok": False,
                        "preflight_ok": False,
                        "c_so_loi_tong": 0,
                        "c_oracle_ok": False,
                        "v_giay_p95_mm_s": "",
                        "max_dz_but_xuong_mm": "",
                        "max_dxy_but_xuong_mm": "",
                        "dat_toan_bo": "VUOT_TAM_VOI_DA_BAO",
                        "ghi_chu": cb_a4.get("thong_bao", "Vuot tam voi o moi bo cuc dong tai u=60mm"),
                    }
                )
    return rows


def run_mode_tile_topp() -> int:
    t0 = time.perf_counter()
    rows: List[Dict[str, Any]] = []
    env = _worker_env()
    with tempfile.TemporaryDirectory(prefix="ag_tile_topp_") as tmp:
        tmp_d = Path(tmp)
        for ver in PHIEN_BAN_LIST:
            out_j = tmp_d / f"tile_{ver}.json"
            subprocess.run(
                [sys.executable, str(SCRIPT_PATH), "--worker-tile-topp", ver, str(out_j)],
                check=True,
                env=env,
            )
            part_rows = json.loads(out_j.read_text(encoding="utf-8"))
            rows.extend(part_rows)
            n_dat = sum(1 for r in part_rows if r["dat_toan_bo"] is True)
            n_bao = sum(1 for r in part_rows if r["dat_toan_bo"] == "VUOT_TAM_VOI_DA_BAO")
            print(f"[tile_topp/{ver}] rows={len(part_rows)} dat_toan_bo={n_dat} vuot_da_bao={n_bao}", flush=True)

    KET_QUA_DIR.mkdir(parents=True, exist_ok=True)
    with OUT_TILE_TOPP_CSV.open("w", encoding="utf-8-sig", newline="") as f:
        fn = list(rows[0].keys())
        w = csv.DictWriter(f, fieldnames=fn)
        w.writeheader()
        w.writerows(rows)
    print(f"HOAN_TAT_TILE_TOPP ({time.perf_counter()-t0:.1f}s): {len(rows)} dong -> {OUT_TILE_TOPP_CSV}", flush=True)
    return 0


def _tim_bo_cuc_giao_giay_va_tam_voi(
    chuoi: str,
    u_mm: float,
    ver: str,
    w_lim: float,
    h_lim: float,
    ik_mod: Any,
    ts_mod: Any,
) -> Dict[str, Any]:
    """Tìm bố cục chia dòng (KHÔNG giảm `u`) đạt GIAO của vừa khổ giấy (`w_lim x h_lim`) VÀ vừa tầm với + IK."""
    words = [w for w in str(chuoi).replace("\n", " ").split(" ") if w]
    partitions = _tat_ca_phan_hoach_dong(words)
    ok_both: List[Dict[str, Any]] = []
    reach_only_count = 0
    best_near: Optional[Dict[str, Any]] = None

    for lines in partitions:
        text_split = "\n".join(lines)
        bc = bo_cuc_va_ghep_ti_le(text_split, float(u_mm), ver, chieu_rong_dong_mm=0.0, tu_xuong_dong=False)
        blk = bc["block_box_read_mm"]
        w_mm = float(blk[2] - blk[0])
        h_mm = float(blk[3] - blk[1])
        vua_giay = (w_mm <= float(w_lim) + 1e-6) and (h_mm <= float(h_lim) + 1e-6)
        xyz, rpy = chuyen_sang_he_robot_cung(bc)
        chk = kiem_tra_tam_voi_va_ik_ti_le(xyz, rpy, ik_mod, ts_mod)
        tv = chk["tam_voi_robot"]
        ik = chk["ik_info"]
        vua_tv = bool(chk["vua_tam_voi_va_ik"])
        if vua_tv and not vua_giay:
            reach_only_count += 1

        over_ratio = max(w_mm / float(w_lim), h_mm / float(h_lim), 1.0)
        cand = {
            "n_lines": len(lines),
            "text_split": text_split,
            "label": " / ".join(lines),
            "w_mm": round(w_mm, 2),
            "h_mm": round(h_mm, 2),
            "r_3d_max_mm": float(tv["r_3d_max_mm"]),
            "q_min_margin_deg": float(ik["q_min_margin_deg"]) if ik.get("q_min_margin_deg") is not None else -999.0,
            "ik_fail": int(ik["failed_count"]),
            "over_ratio": over_ratio,
        }
        if best_near is None or (cand["over_ratio"], cand["ik_fail"], cand["r_3d_max_mm"]) < (
            best_near["over_ratio"],
            best_near["ik_fail"],
            best_near["r_3d_max_mm"],
        ):
            best_near = cand
        if vua_giay and vua_tv:
            ok_both.append(cand)

    if ok_both:
        chosen = min(ok_both, key=lambda c: (round(c["r_3d_max_mm"], 2), -c["q_min_margin_deg"], c["n_lines"]))
        so_dong_ok = sorted({int(c["n_lines"]) for c in ok_both})
        return {
            "vua_giay": True,
            "vua_tam_voi_khong_rang_buoc_giay": True,
            "vua_giao": True,
            "cac_so_dong_vua": ",".join(str(x) for x in so_dong_ok),
            "so_dong_vua_min": int(min(so_dong_ok)),
            "so_dong_chon": int(chosen["n_lines"]),
            "bo_cuc_dong_chon": chosen["label"],
            "text_chon": chosen["text_split"],
            "w_mm": chosen["w_mm"],
            "h_mm": chosen["h_mm"],
            "r_3d_max_mm": chosen["r_3d_max_mm"],
            "u_max_vua_kho_giay_mm": float(u_mm),
            "so_dong_de_xuat_u_max": int(chosen["n_lines"]),
            "bo_cuc_de_xuat_u_max": chosen["label"],
        }

    # Không vừa giao (khổ giấy ∩ tầm với) ở cỡ u_mm: tính u_max vừa CẢ khổ giấy và tầm với (không tự thu nhỏ)
    best_u = 0.0
    best_u_n = 0
    best_u_lbl = ""
    for lines in partitions:
        txt_c = "\n".join(lines)
        bc0 = bo_cuc_va_ghep_ti_le(txt_c, 40.0, ver, chieu_rong_dong_mm=0.0, tu_xuong_dong=False)
        b0 = bc0["block_box_read_mm"]
        w0, h0 = max(float(b0[2] - b0[0]), 1e-6), max(float(b0[3] - b0[1]), 1e-6)
        u_geo = min(float(u_mm), 40.0 * float(w_lim) / w0, 40.0 * float(h_lim) / h0)
        if u_geo <= best_u + 0.05:
            continue

        def _fits_both(u_t: float) -> bool:
            bc_t = bo_cuc_va_ghep_ti_le(txt_c, u_t, ver, chieu_rong_dong_mm=0.0, tu_xuong_dong=False)
            bt = bc_t["block_box_read_mm"]
            if (float(bt[2] - bt[0]) > float(w_lim) + 1e-6) or (float(bt[3] - bt[1]) > float(h_lim) + 1e-6):
                return False
            xyz_t, rpy_t = chuyen_sang_he_robot_cung(bc_t)
            return bool(kiem_tra_tam_voi_va_ik_ti_le(xyz_t, rpy_t, ik_mod, ts_mod)["vua_tam_voi_va_ik"])

        lo, hi = 4.0, u_geo
        if not _fits_both(lo):
            continue
        if _fits_both(hi):
            bu = hi
        else:
            bu = lo
            for _ in range(11):
                mid = 0.5 * (lo + hi)
                if _fits_both(mid):
                    bu = mid
                    lo = mid
                else:
                    hi = mid
        if bu > best_u:
            best_u = bu
            best_u_n = len(lines)
            best_u_lbl = " / ".join(lines)

    return {
        "vua_giay": False,
        "vua_tam_voi_khong_rang_buoc_giay": reach_only_count > 0,
        "vua_giao": False,
        "cac_so_dong_vua": "",
        "so_dong_vua_min": 0,
        "so_dong_chon": 0,
        "bo_cuc_dong_chon": best_near["label"] if best_near else chuoi,
        "text_chon": None,
        "w_mm": best_near["w_mm"] if best_near else 0.0,
        "h_mm": best_near["h_mm"] if best_near else 0.0,
        "r_3d_max_mm": best_near["r_3d_max_mm"] if best_near else 0.0,
        "u_max_vua_kho_giay_mm": round(float(best_u), 1),
        "so_dong_de_xuat_u_max": int(best_u_n),
        "bo_cuc_de_xuat_u_max": best_u_lbl,
    }


def _worker_tile_topp_v2(ver: str) -> List[Dict[str, Any]]:
    ik_mod, ts_mod = gc_mod._load_giao_dien_ik()
    dh_thuan = _load_giao_dien_modules()["dh_thuan"]
    rows: List[Dict[str, Any]] = []

    for bid, chuoi, co_goc in BAI_CHUAN_12:
        _don_cache_xla()
        u_use = 40.0 if float(co_goc) <= 0.0 else float(co_goc)
        nhom_bai = "vua_tam_voi_goc" if bid in BAI_VUA_GOC else "vuot_tam_voi_a4_goc"

        for kho_giay, w_lim, h_lim in KHO_GIAY_LIST:
            ten_giay_ngan = "A4" if kho_giay.startswith("A4") else "A3"
            info = _tim_bo_cuc_giao_giay_va_tam_voi(chuoi, u_use, ver, w_lim, h_lim, ik_mod, ts_mod)

            if info["vua_giao"] and info["text_chon"] is not None:
                qd = tao_quy_dao(
                    info["text_chon"],
                    co_chu_mm=u_use,
                    vi_tri_giay={"wrap": False},
                    cfg={"phien_ban_xu_ly_anh": ver, "ti_le_chu_viet": True},
                )
                tl = qd.meta["ti_le_chu_viet"]
                ik = qd.meta["ik"]
                tv = qd.meta["tam_voi_robot"]
                comp = qd.meta.get("compose_summary") or {}
                b1_z = comp.get("b1_z_max_mm")
                tilt_m = _tilt_max_deg(qd.rpy_deg)
                z_lim = float(np.max(qd.xyz_mm[qd.but_xuong, 2])) + 1.0 if np.any(qd.but_xuong) else None
                vv = do_toc_do_video_nguon(qd)
                v_vid = float(vv["v_video_p95_mm_s"])

                for v_rps, a_rps2 in TOC_DO_MUC:
                    kh, oc = _kiem_topp_va_oracle_c(
                        qd,
                        v_rps=v_rps,
                        a_rps2=a_rps2,
                        v_giay_max_mm_s=v_vid if v_vid > 0 else None,
                    )
                    pts_d2, pd_d2 = _trich_pha_d2(kh)
                    vg = do_toc_do_dau_but_tren_giay(pts_d2, pd_d2, z_max_giay_mm=z_lim, dh_thuan=dh_thuan)
                    ss = do_sai_so_but_xuong_theo_s(qd, pts_d2, dh_thuan=dh_thuan)
                    timer4_ok = int(oc["so_doan_phan_max"]) <= MAX_SEGMENTS_TIMER4
                    pre_ok = bool(kh.preflight.get("is_valid", False))
                    dat_all = bool(
                        info["vua_giay"]
                        and tv["trong_tam_voi_hinh_hoc"]
                        and ik["ok"]
                        and int(ik["jump_count"]) == 0
                        and not tl["tu_thu_nho"]
                        and bool(tl.get("dat_khe_ho_03u", True))
                        and (b1_z is None or float(b1_z) <= 1.60 + 1e-9)
                        and tilt_m <= 45.0 + 1e-9
                        and timer4_ok
                        and pre_ok
                        and oc["c_ok"]
                        and float(ss["max_dz_but_xuong_mm"]) <= 0.02 + 1e-9
                        and float(ss["max_dxy_but_xuong_mm"]) <= 0.05 + 1e-9
                    )
                    rows.append(
                        {
                            "phien_ban": ver,
                            "bai_id": bid,
                            "nhom_bai": nhom_bai,
                            "chuoi": chuoi,
                            "u_yeu_cau_mm": u_use,
                            "co_chu_goc_mm": float(co_goc),
                            "kho_giay": kho_giay,
                            "gioi_han_giay_mm": f"{w_lim:g}x{h_lim:g}",
                            "vua_giay": True,
                            "vua_tam_voi_khong_rang_buoc_giay": True,
                            "vua_giao_giay_va_tam_voi": True,
                            "tu_thu_nho": False,
                            "cac_so_dong_vua": info["cac_so_dong_vua"],
                            "so_dong_chon": info["so_dong_chon"],
                            "bo_cuc_dong_chon": info["bo_cuc_dong_chon"],
                            "chieu_rong_khoi_mm": info["w_mm"],
                            "chieu_cao_khoi_mm": info["h_mm"],
                            "u_max_vua_kho_giay_mm": u_use,
                            "so_dong_de_xuat_u_max": info["so_dong_chon"],
                            "bo_cuc_de_xuat_u_max": info["bo_cuc_dong_chon"],
                            "tam_voi_ok": tv["trong_tam_voi_hinh_hoc"],
                            "r_3d_max_mm": tv["r_3d_max_mm"],
                            "ik_ok": ik["ok"],
                            "ik_jump_count": ik["jump_count"],
                            "q_min_margin_deg": ik.get("q_min_margin_deg"),
                            "b1_z_max_mm": b1_z,
                            "tilt_max_deg": round(tilt_m, 3),
                            "khe_ho_nho_nhat_mm": tl.get("khe_ho_nho_nhat_mm", ""),
                            "khe_ho_nho_nhat_u": tl.get("khe_ho_nho_nhat_u", ""),
                            "dat_khe_ho_03u": tl.get("dat_khe_ho_03u", True),
                            "v_rps": int(v_rps),
                            "a_rps2": int(a_rps2),
                            "v_tran_video_mm_s": round(v_vid, 3),
                            "dt_us": int(kh.dt_us_thuc_te),
                            "d2_s": round(float(kh.phase_durations_s[1]), 4),
                            "tong_t_s": round(float(kh.duration_s), 4),
                            "so_doan": int(kh.n_segments),
                            "max_doan_phan": int(oc["so_doan_phan_max"]),
                            "timer4_ok": timer4_ok,
                            "preflight_ok": pre_ok,
                            "c_so_loi_tong": int(oc["c_so_loi_tong"]),
                            "c_oracle_ok": bool(oc["c_ok"]),
                            "v_giay_p95_mm_s": round(float(vg["v_giay_p95_mm_s"]), 3),
                            "max_dz_but_xuong_mm": round(float(ss["max_dz_but_xuong_mm"]), 5),
                            "max_dxy_but_xuong_mm": round(float(ss["max_dxy_but_xuong_mm"]), 5),
                            "dat_toan_bo": dat_all,
                            "ghi_chu": f"Dat GIAO (tam voi robot & kho giay {ten_giay_ngan}) o u={u_use:g}mm",
                        }
                    )
            else:
                if info["vua_tam_voi_khong_rang_buoc_giay"]:
                    st_lbl = "KHONG_VUA_GIAY_DA_BAO"
                    note_str = (
                        f"chi vua tam voi, KHONG vua {ten_giay_ngan} ({w_lim:g}x{h_lim:g}mm) o u={u_use:g}mm; "
                        f"de xuat u_max={info['u_max_vua_kho_giay_mm']}mm ({info['so_dong_de_xuat_u_max']} dong: {info['bo_cuc_de_xuat_u_max']})"
                    )
                else:
                    st_lbl = "VUOT_CA_GIAY_VA_TAM_VOI"
                    note_str = (
                        f"VUOT CA tam voi robot VA {ten_giay_ngan} ({w_lim:g}x{h_lim:g}mm) o u={u_use:g}mm; "
                        f"de xuat u_max={info['u_max_vua_kho_giay_mm']}mm ({info['so_dong_de_xuat_u_max']} dong: {info['bo_cuc_de_xuat_u_max']})"
                    )
                rows.append(
                    {
                        "phien_ban": ver,
                        "bai_id": bid,
                        "nhom_bai": nhom_bai,
                        "chuoi": chuoi,
                        "u_yeu_cau_mm": u_use,
                        "co_chu_goc_mm": float(co_goc),
                        "kho_giay": kho_giay,
                        "gioi_han_giay_mm": f"{w_lim:g}x{h_lim:g}",
                        "vua_giay": False,
                        "vua_tam_voi_khong_rang_buoc_giay": bool(info["vua_tam_voi_khong_rang_buoc_giay"]),
                        "vua_giao_giay_va_tam_voi": False,
                        "tu_thu_nho": False,
                        "cac_so_dong_vua": "",
                        "so_dong_chon": 0,
                        "bo_cuc_dong_chon": info["bo_cuc_dong_chon"],
                        "chieu_rong_khoi_mm": info["w_mm"],
                        "chieu_cao_khoi_mm": info["h_mm"],
                        "u_max_vua_kho_giay_mm": info["u_max_vua_kho_giay_mm"],
                        "so_dong_de_xuat_u_max": info["so_dong_de_xuat_u_max"],
                        "bo_cuc_de_xuat_u_max": info["bo_cuc_de_xuat_u_max"],
                        "tam_voi_ok": bool(info["vua_tam_voi_khong_rang_buoc_giay"]),
                        "r_3d_max_mm": info["r_3d_max_mm"],
                        "ik_ok": bool(info["vua_tam_voi_khong_rang_buoc_giay"]),
                        "ik_jump_count": 0,
                        "q_min_margin_deg": "",
                        "b1_z_max_mm": "",
                        "tilt_max_deg": "",
                        "khe_ho_nho_nhat_mm": "",
                        "khe_ho_nho_nhat_u": "",
                        "dat_khe_ho_03u": True,
                        "v_rps": "",
                        "a_rps2": "",
                        "v_tran_video_mm_s": "",
                        "dt_us": 0,
                        "d2_s": "",
                        "tong_t_s": "",
                        "so_doan": 0,
                        "max_doan_phan": 0,
                        "timer4_ok": False,
                        "preflight_ok": False,
                        "c_so_loi_tong": 0,
                        "c_oracle_ok": False,
                        "v_giay_p95_mm_s": "",
                        "max_dz_but_xuong_mm": "",
                        "max_dxy_but_xuong_mm": "",
                        "dat_toan_bo": st_lbl,
                        "ghi_chu": note_str,
                    }
                )
    return rows


def run_mode_tile_topp_v2() -> int:
    t0 = time.perf_counter()
    rows: List[Dict[str, Any]] = []
    env = _worker_env()
    with tempfile.TemporaryDirectory(prefix="ag_tile_topp_v2_") as tmp:
        tmp_d = Path(tmp)
        for ver in PHIEN_BAN_LIST:
            out_j = tmp_d / f"tile_v2_{ver}.json"
            subprocess.run(
                [sys.executable, str(SCRIPT_PATH), "--worker-tile-topp-v2", ver, str(out_j)],
                check=True,
                env=env,
            )
            part_rows = json.loads(out_j.read_text(encoding="utf-8"))
            rows.extend(part_rows)
            n_dat = sum(1 for r in part_rows if r["dat_toan_bo"] is True)
            n_kg = sum(1 for r in part_rows if r["dat_toan_bo"] == "KHONG_VUA_GIAY_DA_BAO")
            n_vc = sum(1 for r in part_rows if r["dat_toan_bo"] == "VUOT_CA_GIAY_VA_TAM_VOI")
            print(f"[tile_topp_v2/{ver}] rows={len(part_rows)} dat={n_dat} chi_vua_tv_ko_vua_giay={n_kg} vuot_ca_2={n_vc}", flush=True)

    KET_QUA_DIR.mkdir(parents=True, exist_ok=True)
    with OUT_TILE_TOPP_V2_CSV.open("w", encoding="utf-8-sig", newline="") as f:
        fn = list(rows[0].keys())
        w = csv.DictWriter(f, fieldnames=fn)
        w.writeheader()
        w.writerows(rows)
    print(f"HOAN_TAT_TILE_TOPP_V2 ({time.perf_counter()-t0:.1f}s): {len(rows)} dong -> {OUT_TILE_TOPP_V2_CSV}", flush=True)
    return 0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=("oracle", "tile_topp", "tile_topp_v2", "all"), default="all")
    parser.add_argument("--worker-oracle-34", nargs=2, default=None)
    parser.add_argument("--worker-oracle-12", nargs=2, default=None)
    parser.add_argument("--worker-tile-topp", nargs=2, default=None)
    parser.add_argument("--worker-tile-topp-v2", nargs=2, default=None)
    args = parser.parse_args()

    if args.worker_oracle_34 is not None:
        ver, out_p = args.worker_oracle_34
        Path(out_p).write_text(json.dumps(_worker_oracle_34(ver), ensure_ascii=False), encoding="utf-8")
        return 0
    if args.worker_oracle_12 is not None:
        ver, out_p = args.worker_oracle_12
        Path(out_p).write_text(json.dumps(_worker_oracle_12(ver), ensure_ascii=False), encoding="utf-8")
        return 0
    if args.worker_tile_topp is not None:
        ver, out_p = args.worker_tile_topp
        Path(out_p).write_text(json.dumps(_worker_tile_topp(ver), ensure_ascii=False), encoding="utf-8")
        return 0
    if args.worker_tile_topp_v2 is not None:
        ver, out_p = args.worker_tile_topp_v2
        Path(out_p).write_text(json.dumps(_worker_tile_topp_v2(ver), ensure_ascii=False), encoding="utf-8")
        return 0

    if args.mode in ("oracle", "all"):
        run_mode_oracle()
    if args.mode in ("tile_topp", "all"):
        run_mode_tile_topp()
    if args.mode == "tile_topp_v2":
        run_mode_tile_topp_v2()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
