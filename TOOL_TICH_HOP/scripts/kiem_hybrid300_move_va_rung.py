"""Kiểm tra MOVE theo luật firmware STM32 và mô phỏng rung C4/A3 cho V42.5 `hybrid(w_ref=300.0)`.

Hai chế độ chạy độc lập để quản lý RAM an toàn:
1. `--mode move`:
   Kiểm 34 ký tự (40 mm) + 12 bài chuẩn (B1..B12) với V42.5 + `hybrid(w_ref=300.0)`
   qua `fit_timing` ở (50/50) và (50/10), đối chiếu `tich_hop/kiem_move_firmware.py`
   trên cả giới hạn firmware (50000 Hz, 20000 Hz/s) và giới hạn PC (`kh.max_rate`, `kh.max_accel`).
   Xuất: `TOOL_TICH_HOP/results/A2_hybrid300_kiem_move_firmware.csv`.
2. `--mode rung`:
   Mô phỏng C4/A3 (6 cấu hình: KHONG / LQR_v2 / LQG_v2_fw × Không/Có bù trước,
   chỉ dùng encoder — KHÔNG IMU, `chunk_s=60.0`) cho chữ A, B1, B12 (40 mm, 50/50)
   giữa `V42.4`, `V42.5_goc` (`tat`) và `V42.5_hybrid300`, bổ sung tốc độ đầu bút
   trên giấy lớn nhất và trung bình (mm/s).
   Xuất: `TOOL_TICH_HOP/results/A2_hybrid300_rung.csv` và `A2_hybrid300_rung_meta.json`.
"""
from __future__ import annotations

import argparse
import csv
import datetime
import gc
import json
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
OUT_MOVE_CSV = RESULTS_DIR / "A2_hybrid300_kiem_move_firmware.csv"
OUT_RUNG_CSV = RESULTS_DIR / "A2_hybrid300_rung.csv"
OUT_RUNG_META = RESULTS_DIR / "A2_hybrid300_rung_meta.json"
V2_34_CSV = RESULTS_DIR / "A2_thoi_gian_34_ky_tu_V425_dinh_thoi_lai_v2.csv"

if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from scripts.chay_so_sanh_12_bai import _mo_phong_theo_khoi  # noqa: E402
from scripts.kiem_12_bai_a1 import BAI_CHUAN_12  # noqa: E402
from tich_hop import dieu_khien as dk_mod  # noqa: E402
from tich_hop import ghep_chu as gc_mod  # noqa: E402
from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402
from tich_hop.kiem_move_firmware import (  # noqa: E402
    ACCEL_LIMIT_HZ_S,
    STEP_LIMIT_HZ,
    KetQuaKiemMove,
    kiem_tra_points_firmware,
)
from tich_hop.lqg.gains import (  # noqa: E402
    DEFAULT_LQG_V2_HEADER,
    DEFAULT_LQR_HEADER,
    doc_he_so,
    doc_he_so_lqr,
)
from tich_hop.so_sanh import (  # noqa: E402
    CAM_BIEN_CHUAN,
    GHI_CHU_MO_HINH,
    NHAN_RUNG_ENCODER,
    _fk_enc_mm,
)

KY_TU_34_MAC_DINH: Tuple[str, ...] = (
    "A", "Ă", "Â", "B", "C", "D", "Đ", "E", "Ê", "G", "H", "I", "K", "L",
    "M", "N", "O", "Ô", "Ơ", "P", "Q", "R", "S", "T", "U", "Ư", "V", "X",
    "Y", "Á", "À", "Ả", "Ã", "Ạ",
)

CA_MUC_SPEED: Tuple[Tuple[float, float], ...] = (
    (50.0, 50.0),
    (50.0, 10.0),
)

DT_CANDIDATES_S: Tuple[float, ...] = (0.02, 0.03, 0.04, 0.05, 0.06)
HYBRID_W_REF: float = 300.0

MOVE_FIELDS: List[str] = [
    "bo",
    "id",
    "chuoi",
    "co_chu_mm",
    "phien_ban",
    "che_do_dinh_thoi",
    "w_ref_step_s",
    "v_rps",
    "a_rps2",
    "dt_us_sched",
    "kh_ok",
    "n_points",
    "so_doan",
    "d1_s",
    "d2_s",
    "d3_s",
    "tong_t_s",
    "fw_ok",
    "fw_so_loi",
    "fw_loi_r3",
    "fw_loi_r5",
    "fw_loi_r7",
    "fw_loi_khac",
    "fw_max_rate_hz",
    "fw_max_rate_ratio",
    "fw_max_delta_rate_ratio",
    "fw_loi_dau_tien",
    "pc_ok",
    "pc_so_loi",
    "pc_loi_r3",
    "pc_loi_r5",
    "pc_loi_r7",
    "pc_loi_khac",
    "pc_max_rate_ratio",
    "pc_max_delta_rate_ratio",
    "pc_loi_dau_tien",
    "kh_issues",
]

RUNG_DOI_TUONG: Tuple[Tuple[str, str, float], ...] = (
    ("A", "A", 40.0),
    ("B1", "ABCDE GYIKL MNOPR", 40.0),
    ("B12", "HOA QUẢ", 40.0),
)

RUNG_BIEN_THE: Tuple[Tuple[str, str, str, Optional[float]], ...] = (
    ("V42.4", "V42.4", "tat", None),
    ("V42.5_goc", "V42.5", "tat", None),
    ("V42.5_hybrid300", "V42.5", "hybrid", HYBRID_W_REF),
)

RUNG_FIELDS: List[str] = [
    "id",
    "chuoi",
    "co_chu_mm",
    "bien_the",
    "phien_ban",
    "che_do_dinh_thoi",
    "w_ref_step_s",
    "v_rps",
    "a_rps2",
    "dt_us_sched",
    "d1_s",
    "d2_s",
    "d3_s",
    "tong_t_s",
    "so_doan",
    "so_mau_sim",
    "so_mau_but_xuong",
    "v_tcp_but_xuong_max_mm_s",
    "v_tcp_but_xuong_p95_mm_s",
    "v_tcp_but_xuong_tb_mm_s",
    "v_xy_but_xuong_max_mm_s",
    "v_xy_but_xuong_tb_mm_s",
    "cau_hinh",
    "che_do_ctrl",
    "bu_truoc",
    "TCP_load_RMS_mm",
    "TCP_load_max_mm",
    "TCP_enc_RMS_mm",
    "TCP_enc_max_mm",
    "e_v_psd_band_rms_max",
    "e_v_psd_band_rms_j1_j6",
    "e_v_psd_peak_hz_at_max",
    "u_RMS_max_rad",
    "xung_bu_per_s_tong",
    "chenh_TCP_load_RMS_vs_V425_goc_mm",
    "chenh_TCP_load_RMS_vs_V425_goc_pct",
    "chenh_PSD_ev_vs_V425_goc_pct",
    "chenh_TCP_load_RMS_vs_V424_mm",
    "chenh_TCP_load_RMS_vs_V424_pct",
    "chenh_PSD_ev_vs_V424_pct",
    "cam_bien",
    "nhan_rung",
    "ghi_chu",
]


def _worker_env() -> Dict[str, str]:
    env = dict(os.environ)
    env["OPENBLAS_NUM_THREADS"] = "1"
    env["OMP_NUM_THREADS"] = "1"
    env["MKL_NUM_THREADS"] = "1"
    env["MPLBACKEND"] = "Agg"
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    return env


def _doc_34_ky_tu() -> List[str]:
    if V2_34_CSV.is_file():
        with V2_34_CSV.open("r", encoding="utf-8-sig", newline="") as f:
            chars = list(dict.fromkeys(r["ky_tu"] for r in csv.DictReader(f) if r.get("ky_tu")))
        if len(chars) == 34:
            return chars
    return list(KY_TU_34_MAC_DINH)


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


def _lap_lich_fit_timing(
    qd: Any,
    v_rps: float,
    a_rps2: float,
    dt_candidates: Sequence[float] = DT_CANDIDATES_S,
) -> Any:
    last_kh = None
    for dt_s in dt_candidates:
        try:
            kh = dk_mod.kiem_tra_quy_dao(
                qd,
                v_max_rps=float(v_rps),
                a_max_rps2=float(a_rps2),
                dt_s=float(dt_s),
                che_do_lap_lich="fit_timing",
                bu_truoc=False,
            )
            last_kh = kh
            if kh.ok:
                return kh
        except Exception:
            continue
    if last_kh is None:
        raise RuntimeError(f"fit_timing thất bại trên mọi mức dt_s={list(dt_candidates)}")
    return last_kh


def _dem_loi_theo_reason(kq: KetQuaKiemMove) -> Tuple[int, int, int, int, str]:
    r3 = sum(1 for e in kq.cac_loi if int(e.reason) == 3)
    r5 = sum(1 for e in kq.cac_loi if int(e.reason) == 5)
    r7 = sum(1 for e in kq.cac_loi if int(e.reason) == 7)
    khac = sum(1 for e in kq.cac_loi if int(e.reason) not in (3, 5, 7))
    first = ""
    if kq.loi_dau_tien is not None:
        e0 = kq.loi_dau_tien
        first = f"idx={e0.index},reason={e0.reason},J{e0.axis},us={e0.us}:{e0.chi_tiet}"
    return r3, r5, r7, khac, first


def _worker_move_item(bo: str, item_id: str, chuoi: str, co_chu_mm: float, out_json: Path) -> None:
    _don_cache_xla()
    cfg = {
        "phien_ban_xu_ly_anh": "V42.5",
        "che_do_dinh_thoi_v425": "hybrid",
        "hybrid_w_ref_step_per_s": HYBRID_W_REF,
    }
    qd = tao_quy_dao(chuoi, co_chu_mm=float(co_chu_mm), cfg=cfg)
    ver_that = str(qd.meta.get("phien_ban_xu_ly_anh", ""))
    dt_meta = qd.meta.get("dinh_thoi_v425") or {}
    mode_that = str(dt_meta.get("che_do", "")) if isinstance(dt_meta, dict) else ""
    if ver_that != "V42.5" or mode_that != "hybrid":
        raise RuntimeError(f"Sai cấu hình QuyDao ở {item_id}: ver={ver_that}, mode={mode_that}")

    ts_mod = dk_mod._load_giao_dien_modules()["thong_so_robot"]
    q_min = np.asarray(ts_mod.Q_MIN_DO, dtype=np.float64)
    q_max = np.asarray(ts_mod.Q_MAX_DO, dtype=np.float64)

    rows: List[Dict[str, Any]] = []
    for v_rps, a_rps2 in CA_MUC_SPEED:
        kh = _lap_lich_fit_timing(qd, v_rps=v_rps, a_rps2=a_rps2)
        kq_fw = kiem_tra_points_firmware(
            kh.points,
            dk_mod.SCALES_STEP_PER_DEG,
            q_min_deg=q_min,
            q_max_deg=q_max,
            step_limit_hz=STEP_LIMIT_HZ,
            accel_limit_hz_s=ACCEL_LIMIT_HZ_S,
            kiem_tra_dung_cuoi=True,
            gioi_han_so_loi=5000,
        )
        kq_pc = kiem_tra_points_firmware(
            kh.points,
            dk_mod.SCALES_STEP_PER_DEG,
            q_min_deg=q_min,
            q_max_deg=q_max,
            step_limit_hz=kh.max_rate,
            accel_limit_hz_s=kh.max_accel,
            kiem_tra_dung_cuoi=True,
            gioi_han_so_loi=5000,
        )
        fw_r3, fw_r5, fw_r7, fw_khac, fw_first = _dem_loi_theo_reason(kq_fw)
        pc_r3, pc_r5, pc_r7, pc_khac, pc_first = _dem_loi_theo_reason(kq_pc)
        d1_s, d2_s, d3_s = kh.phase_durations_s
        rows.append(
            {
                "bo": bo,
                "id": item_id,
                "chuoi": chuoi,
                "co_chu_mm": float(co_chu_mm),
                "phien_ban": ver_that,
                "che_do_dinh_thoi": mode_that,
                "w_ref_step_s": HYBRID_W_REF,
                "v_rps": float(v_rps),
                "a_rps2": float(a_rps2),
                "dt_us_sched": int(kh.dt_us_thuc_te),
                "kh_ok": bool(kh.ok),
                "n_points": int(kh.n_points),
                "so_doan": int(kh.n_segments),
                "d1_s": round(float(d1_s), 4),
                "d2_s": round(float(d2_s), 4),
                "d3_s": round(float(d3_s), 4),
                "tong_t_s": round(float(kh.duration_s), 4),
                "fw_ok": bool(kq_fw.ok),
                "fw_so_loi": int(kq_fw.so_loi),
                "fw_loi_r3": int(fw_r3),
                "fw_loi_r5": int(fw_r5),
                "fw_loi_r7": int(fw_r7),
                "fw_loi_khac": int(fw_khac),
                "fw_max_rate_hz": int(kq_fw.max_rate_hz),
                "fw_max_rate_ratio": round(float(kq_fw.max_rate_ratio), 6),
                "fw_max_delta_rate_ratio": round(float(kq_fw.max_delta_rate_ratio), 6),
                "fw_loi_dau_tien": fw_first,
                "pc_ok": bool(kq_pc.ok),
                "pc_so_loi": int(kq_pc.so_loi),
                "pc_loi_r3": int(pc_r3),
                "pc_loi_r5": int(pc_r5),
                "pc_loi_r7": int(pc_r7),
                "pc_loi_khac": int(pc_khac),
                "pc_max_rate_ratio": round(float(kq_pc.max_rate_ratio), 6),
                "pc_max_delta_rate_ratio": round(float(kq_pc.max_delta_rate_ratio), 6),
                "pc_loi_dau_tien": pc_first,
                "kh_issues": "; ".join(kh.issues[:3]),
            }
        )

    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(rows, ensure_ascii=False), encoding="utf-8")


def run_mode_move() -> int:
    t0 = time.perf_counter()
    chars = _doc_34_ky_tu()
    items: List[Tuple[str, str, str, float]] = [("34_ky_tu", ch, ch, 40.0) for ch in chars]
    items.extend(("12_bai", bid, chuoi, float(co)) for bid, chuoi, co in BAI_CHUAN_12)

    all_rows: List[Dict[str, Any]] = []
    env = _worker_env()
    with tempfile.TemporaryDirectory(prefix="ag_h300_move_") as tmp:
        tmp_dir = Path(tmp)
        for idx, (bo, item_id, chuoi, co_mm) in enumerate(items, 1):
            out_j = tmp_dir / f"move_{idx:03d}.json"
            subprocess.run(
                [
                    sys.executable,
                    str(SCRIPT_PATH),
                    "--worker-move-item",
                    bo,
                    item_id,
                    chuoi,
                    str(co_mm),
                    str(out_j),
                ],
                check=True,
                env=env,
            )
            rows = json.loads(out_j.read_text(encoding="utf-8"))
            all_rows.extend(rows)
            if idx % 10 == 0 or idx == len(items):
                print(
                    f"[move {idx}/{len(items)}] {bo}:{item_id} -> "
                    + ", ".join(
                        f"A={int(r['a_rps2'])}:d2={r['d2_s']}s fw_ok={r['fw_ok']}(loi={r['fw_so_loi']}) pc_ok={r['pc_ok']}"
                        for r in rows
                    ),
                    flush=True,
                )

    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    with OUT_MOVE_CSV.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=MOVE_FIELDS)
        w.writeheader()
        for r in all_rows:
            w.writerow({k: r.get(k, "") for k in MOVE_FIELDS})

    fw_fail = sum(1 for r in all_rows if not r["fw_ok"])
    pc_fail = sum(1 for r in all_rows if not r["pc_ok"])
    r3_tot = sum(int(r["fw_loi_r3"]) for r in all_rows)
    r5_tot = sum(int(r["fw_loi_r5"]) for r in all_rows)
    r7_tot = sum(int(r["fw_loi_r7"]) for r in all_rows)
    elapsed = time.perf_counter() - t0
    print(
        f"HOAN_TAT_MOVE rows={len(all_rows)} fw_fail={fw_fail} pc_fail={pc_fail} "
        f"(fw r3={r3_tot}, r5={r5_tot}, r7={r7_tot}) trong {elapsed:.1f}s -> {OUT_MOVE_CSV}",
        flush=True,
    )
    return 0


def _tinh_toc_do_dau_but(q_sched_rad: np.ndarray, t_sched: np.ndarray, pd_sched: np.ndarray) -> Dict[str, float]:
    xyz_mm = _fk_enc_mm(q_sched_rad)
    dxyz = np.diff(xyz_mm, axis=0)
    dt = np.diff(t_sched)
    mask_pd = np.asarray(pd_sched[:-1] & pd_sched[1:] & (dt > 1e-9), dtype=bool)
    if not np.any(mask_pd):
        return {
            "v_tcp_but_xuong_max_mm_s": 0.0,
            "v_tcp_but_xuong_p95_mm_s": 0.0,
            "v_tcp_but_xuong_tb_mm_s": 0.0,
            "v_xy_but_xuong_max_mm_s": 0.0,
            "v_xy_but_xuong_tb_mm_s": 0.0,
        }
    dt_pd = dt[mask_pd]
    ds_3d = np.linalg.norm(dxyz[mask_pd], axis=1)
    ds_xy = np.linalg.norm(dxyz[mask_pd, :2], axis=1)
    v_3d = ds_3d / dt_pd
    v_xy = ds_xy / dt_pd
    return {
        "v_tcp_but_xuong_max_mm_s": float(np.max(v_3d)),
        "v_tcp_but_xuong_p95_mm_s": float(np.percentile(v_3d, 95.0)),
        "v_tcp_but_xuong_tb_mm_s": float(np.sum(ds_3d) / np.sum(dt_pd)),
        "v_xy_but_xuong_max_mm_s": float(np.max(v_xy)),
        "v_xy_but_xuong_tb_mm_s": float(np.sum(ds_xy) / np.sum(dt_pd)),
    }


def _worker_chuan_bi_rung(oid: str, bien_the: str, out_npz: Path) -> None:
    by_oid = {o[0]: o for o in RUNG_DOI_TUONG}
    by_var = {v[0]: v for v in RUNG_BIEN_THE}
    _, chuoi, co_mm = by_oid[oid]
    _, phien_ban, che_do_dt, w_ref = by_var[bien_the]

    cfg: Dict[str, Any] = {"phien_ban_xu_ly_anh": phien_ban}
    if phien_ban == "V42.5":
        cfg["che_do_dinh_thoi_v425"] = che_do_dt
        if w_ref is not None:
            cfg["hybrid_w_ref_step_per_s"] = float(w_ref)

    qd = tao_quy_dao(chuoi, co_chu_mm=float(co_mm), cfg=cfg)
    ver_that = str(qd.meta.get("phien_ban_xu_ly_anh", ""))
    if ver_that != phien_ban:
        raise RuntimeError(f"Sai phien ban {ver_that} != {phien_ban} o {oid}")

    kh = _lap_lich_fit_timing(qd, v_rps=50.0, a_rps2=50.0)
    if not kh.ok:
        raise RuntimeError(f"Lập lịch thất bại {oid}/{bien_the}: {kh.issues}")

    n1, n2, _ = kh.phase_points
    i_d2_start = max(0, int(n1) - 1) if n2 > 0 else 0
    i_d2_end = min(len(kh.points), i_d2_start + int(n2)) if n2 > 0 else len(kh.points)

    t_sched = np.ascontiguousarray(kh.points[i_d2_start:i_d2_end, 0] - float(kh.points[i_d2_start, 0]), dtype=np.float64)
    q_sched_rad = np.ascontiguousarray(np.radians(kh.points[i_d2_start:i_d2_end, 1:7]), dtype=np.float64)
    pd_sched = np.ascontiguousarray(kh.but_xuong_planned[i_d2_start:i_d2_end], dtype=bool)
    speeds = _tinh_toc_do_dau_but(q_sched_rad, t_sched, pd_sched)

    out_npz.parent.mkdir(parents=True, exist_ok=True)
    np.savez(out_npz, t_sched=t_sched, q_sched_rad=q_sched_rad, pd_sched=pd_sched)
    d1_s, d2_s, d3_s = kh.phase_durations_s
    dt_meta = qd.meta.get("dinh_thoi_v425") or {}
    mode_that = str(dt_meta.get("che_do", "tat")) if isinstance(dt_meta, dict) else "tat"
    meta = {
        "id": oid,
        "chuoi": chuoi,
        "co_chu_mm": float(co_mm),
        "bien_the": bien_the,
        "phien_ban": ver_that,
        "che_do_dinh_thoi": mode_that,
        "w_ref_step_s": "" if w_ref is None else float(w_ref),
        "v_rps": 50.0,
        "a_rps2": 50.0,
        "dt_us_sched": int(kh.dt_us_thuc_te),
        "d1_s": round(float(d1_s), 4),
        "d2_s": round(float(d2_s), 4),
        "d3_s": round(float(d3_s), 4),
        "tong_t_s": round(float(kh.duration_s), 4),
        "so_doan": int(kh.n_segments),
        **{k: round(float(v), 4) for k, v in speeds.items()},
    }
    out_npz.with_suffix(".json").write_text(json.dumps(meta, ensure_ascii=False), encoding="utf-8")


def _worker_mo_phong_rung(npz_path: Path, out_json: Path, chunk_s: float = 60.0) -> None:
    meta = json.loads(npz_path.with_suffix(".json").read_text(encoding="utf-8"))
    with np.load(npz_path) as data:
        t_sched = np.asarray(data["t_sched"], dtype=np.float64)
        q_sched_rad = np.asarray(data["q_sched_rad"], dtype=np.float64)
        pd_sched = np.asarray(data["pd_sched"], dtype=bool)

    g_v2 = doc_he_so(DEFAULT_LQG_V2_HEADER)
    lqr_v2 = doc_he_so_lqr(DEFAULT_LQR_HEADER)

    runs, _ = _mo_phong_theo_khoi(
        meta["id"],
        q_sched_rad,
        t_sched,
        pd_sched,
        g_v2,
        lqr_v2,
        max_chunk_s=float(chunk_s),
        pad_s=1.0,
        luu_doan_b12=False,
    )

    rows_out: List[Dict[str, Any]] = []
    for run in runs:
        cs = run["chi_so"]
        psd_rms = [float(x) for x in cs["e_v_psd_band_rms"]]
        psd_pk = [float(x) for x in cs["e_v_psd_peak_hz"]]
        j_pk = int(np.argmax(psd_rms)) if psd_rms else 0
        key_cfg = run["nhan"].split(" | ", 1)[-1]
        rows_out.append(
            {
                "id": meta["id"],
                "chuoi": meta["chuoi"],
                "co_chu_mm": meta["co_chu_mm"],
                "bien_the": meta["bien_the"],
                "phien_ban": meta["phien_ban"],
                "che_do_dinh_thoi": meta["che_do_dinh_thoi"],
                "w_ref_step_s": meta["w_ref_step_s"],
                "v_rps": int(round(meta["v_rps"])),
                "a_rps2": int(round(meta["a_rps2"])),
                "dt_us_sched": int(meta["dt_us_sched"]),
                "d1_s": meta["d1_s"],
                "d2_s": meta["d2_s"],
                "d3_s": meta["d3_s"],
                "tong_t_s": meta["tong_t_s"],
                "so_doan": int(meta["so_doan"]),
                "so_mau_sim": int(cs["so_mau"]),
                "so_mau_but_xuong": int(cs["so_mau_but_xuong"]),
                "v_tcp_but_xuong_max_mm_s": meta["v_tcp_but_xuong_max_mm_s"],
                "v_tcp_but_xuong_p95_mm_s": meta["v_tcp_but_xuong_p95_mm_s"],
                "v_tcp_but_xuong_tb_mm_s": meta["v_tcp_but_xuong_tb_mm_s"],
                "v_xy_but_xuong_max_mm_s": meta["v_xy_but_xuong_max_mm_s"],
                "v_xy_but_xuong_tb_mm_s": meta["v_xy_but_xuong_tb_mm_s"],
                "cau_hinh": key_cfg,
                "che_do_ctrl": run["che_do"],
                "bu_truoc": bool(run["bu_truoc"]),
                "TCP_load_RMS_mm": round(float(cs["TCP_load_RMS_mm"]), 6),
                "TCP_load_max_mm": round(float(cs["TCP_load_max_mm"]), 6),
                "TCP_enc_RMS_mm": round(float(cs["TCP_enc_RMS_mm"]), 6),
                "TCP_enc_max_mm": round(float(cs["TCP_enc_max_mm"]), 6),
                "e_v_psd_band_rms_max": round(float(max(psd_rms) if psd_rms else 0.0), 6),
                "e_v_psd_band_rms_j1_j6": json.dumps([round(x, 5) for x in psd_rms]),
                "e_v_psd_peak_hz_at_max": round(float(psd_pk[j_pk] if psd_pk else 0.0), 3),
                "u_RMS_max_rad": round(float(max(cs["u_RMS_rad"])), 6),
                "xung_bu_per_s_tong": round(float(cs["xung_bu_per_s_tong"]), 4),
                "cam_bien": CAM_BIEN_CHUAN,
                "nhan_rung": NHAN_RUNG_ENCODER,
                "ghi_chu": GHI_CHU_MO_HINH,
            }
        )

    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(rows_out, ensure_ascii=False), encoding="utf-8")


def _gan_chenh_lech(all_rows: List[Dict[str, Any]], ref_bien_the: str, col_mm: str, col_pct: str, col_psd_pct: str) -> None:
    ref_map = {(r["id"], r["cau_hinh"]): r for r in all_rows if r["bien_the"] == ref_bien_the}
    for r in all_rows:
        b = ref_map.get((r["id"], r["cau_hinh"]))
        if b is not None and float(b["TCP_load_RMS_mm"]) > 0.0:
            diff_mm = float(r["TCP_load_RMS_mm"]) - float(b["TCP_load_RMS_mm"])
            r[col_mm] = round(diff_mm, 6)
            r[col_pct] = round(100.0 * diff_mm / float(b["TCP_load_RMS_mm"]), 2)
        else:
            r[col_mm] = ""
            r[col_pct] = ""

        if b is not None and float(b["e_v_psd_band_rms_max"]) > 0.0:
            r[col_psd_pct] = round(
                100.0 * (float(r["e_v_psd_band_rms_max"]) - float(b["e_v_psd_band_rms_max"])) / float(b["e_v_psd_band_rms_max"]),
                2,
            )
        else:
            r[col_psd_pct] = ""


def run_mode_rung(chunk_s: float = 60.0) -> int:
    t0 = time.perf_counter()
    cases = [(oid, bien_the) for oid, _, _ in RUNG_DOI_TUONG for bien_the, _, _, _ in RUNG_BIEN_THE]
    all_rows: List[Dict[str, Any]] = []
    env = _worker_env()

    with tempfile.TemporaryDirectory(prefix="ag_h300_rung_") as tmp:
        tmp_dir = Path(tmp)
        for idx, (oid, bien_the) in enumerate(cases, 1):
            npz_p = tmp_dir / f"{oid}_{bien_the}.npz"
            out_j = tmp_dir / f"{oid}_{bien_the}_sim.json"
            print(f"[rung {idx}/{len(cases)}] Chuan bi {oid}/{bien_the}...", flush=True)
            subprocess.run(
                [sys.executable, str(SCRIPT_PATH), "--worker-chuan-bi", oid, bien_the, str(npz_p)],
                check=True,
                env=env,
            )
            print(f"[rung {idx}/{len(cases)}] Mo phong C4/A3 {oid}/{bien_the} (chunk_s={chunk_s})...", flush=True)
            subprocess.run(
                [
                    sys.executable,
                    str(SCRIPT_PATH),
                    "--chunk-s",
                    str(chunk_s),
                    "--worker-mo-phong",
                    str(npz_p),
                    str(out_j),
                ],
                check=True,
                env=env,
            )
            rows = json.loads(out_j.read_text(encoding="utf-8"))
            all_rows.extend(rows)
            khong = next(r for r in rows if r["cau_hinh"] == "KHONG")
            kbt = next(r for r in rows if r["cau_hinh"] == "KHONG_BT")
            lqg = next(r for r in rows if r["cau_hinh"] == "LQG_v2_fw")
            lqg_bt = next(r for r in rows if r["cau_hinh"] == "LQG_v2_fw_BT")
            print(
                f"  -> d2={khong['d2_s']}s, v_but_max={khong['v_tcp_but_xuong_max_mm_s']}mm/s, "
                f"v_but_tb={khong['v_tcp_but_xuong_tb_mm_s']}mm/s, "
                f"KHONG={khong['TCP_load_RMS_mm']:.5f}mm, KHONG_BT={kbt['TCP_load_RMS_mm']:.5f}mm, "
                f"LQG={lqg['TCP_load_RMS_mm']:.5f}mm, LQG_BT={lqg_bt['TCP_load_RMS_mm']:.5f}mm, "
                f"PSD_max={khong['e_v_psd_band_rms_max']:.5f}",
                flush=True,
            )

    _gan_chenh_lech(
        all_rows,
        "V42.5_goc",
        "chenh_TCP_load_RMS_vs_V425_goc_mm",
        "chenh_TCP_load_RMS_vs_V425_goc_pct",
        "chenh_PSD_ev_vs_V425_goc_pct",
    )
    _gan_chenh_lech(
        all_rows,
        "V42.4",
        "chenh_TCP_load_RMS_vs_V424_mm",
        "chenh_TCP_load_RMS_vs_V424_pct",
        "chenh_PSD_ev_vs_V424_pct",
    )

    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    with OUT_RUNG_CSV.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=RUNG_FIELDS)
        w.writeheader()
        for r in all_rows:
            w.writerow({k: r.get(k, "") for k in RUNG_FIELDS})

    meta_out = {
        "thoi_diem": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "mo_hinh": GHI_CHU_MO_HINH,
        "cam_bien": CAM_BIEN_CHUAN,
        "nhan_rung": NHAN_RUNG_ENCODER,
        "chunk_s": float(chunk_s),
        "tau_lqg_fw": 0,
        "so_ca": len(cases),
        "so_dong": len(all_rows),
        "doi_tuong": [{"id": o, "chuoi": c, "co_chu_mm": h} for o, c, h in RUNG_DOI_TUONG],
        "bien_the": [{"ten": b, "phien_ban": p, "che_do_dinh_thoi": m, "w_ref": w} for b, p, m, w in RUNG_BIEN_THE],
        "gains_lqg_v2": str(DEFAULT_LQG_V2_HEADER),
        "gains_lqr_v2": str(DEFAULT_LQR_HEADER),
        "thoi_gian_chay_s": round(time.perf_counter() - t0, 2),
    }
    OUT_RUNG_META.write_text(json.dumps(meta_out, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"HOAN_TAT_RUNG rows={len(all_rows)} -> {OUT_RUNG_CSV} + {OUT_RUNG_META}", flush=True)
    return 0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=("move", "rung"), default=None)
    parser.add_argument("--chunk-s", type=float, default=60.0)
    parser.add_argument("--worker-move-item", nargs=5, default=None)
    parser.add_argument("--worker-chuan-bi", nargs=3, default=None)
    parser.add_argument("--worker-mo-phong", nargs=2, default=None)
    args = parser.parse_args()

    if args.worker_move_item is not None:
        bo, item_id, chuoi, co_s, out_p = args.worker_move_item
        _worker_move_item(bo, item_id, chuoi, float(co_s), Path(out_p))
        return 0
    if args.worker_chuan_bi is not None:
        oid, bien_the, out_p = args.worker_chuan_bi
        _worker_chuan_bi_rung(oid, bien_the, Path(out_p))
        return 0
    if args.worker_mo_phong is not None:
        npz_p, out_j = args.worker_mo_phong
        _worker_mo_phong_rung(Path(npz_p), Path(out_j), chunk_s=float(args.chunk_s))
        return 0

    if args.mode == "move":
        return run_mode_move()
    if args.mode == "rung":
        return run_mode_rung(chunk_s=float(args.chunk_s))
    parser.error("Cần truyền --mode move hoặc --mode rung")
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
