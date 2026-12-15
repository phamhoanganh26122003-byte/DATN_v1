"""Đánh giá TOPP, TOPP+trần p95 cũ, TOPP+trần video, hybrid(300) và fit_timing — Mốc 2c LENH 07 + [CLAUDE 14:15 & 15:36].

Đo trên:
- 34 ký tự (40 mm, V42.4 & V42.5, mức 50/10 & 50/50 = 136 dòng)
  -> TOOL_TICH_HOP/results/A2_lap_lich_khong_deu_34_ky_tu.csv
- 12 bài chuẩn B1..B12 (V42.4 & V42.5, mức 50/10 & 50/50 = 48 dòng; so 5 phương án:
  fit_timing gốc / fit_timing+hybrid300 / TOPP / TOPP+tran_p95_cu / TOPP+tran_video)
  -> TOOL_TICH_HOP/results/A2_lap_lich_khong_deu_12_bai.csv

Bổ sung theo [CLAUDE 15:36]:
- Đo chuẩn hình học CHỈ trong đoạn bút xuống tại CÙNG cung tham số `s`: max |dZ| <= 0,02 mm, max |dXY| <= 0,05 mm.
- Đo tốc độ viết thật từ video (`t_s` nguồn: p50, p95, TB, mm/s).
- Thêm phương án TOPP + trần = p95 tốc độ video nguồn (`TOPP + tran_video`).
- Mọi kế hoạch mới đều qua 2a với 0 lỗi.
"""
from __future__ import annotations

import argparse
import csv
import gc
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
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
OUT_34_CSV = RESULTS_DIR / "A2_lap_lich_khong_deu_34_ky_tu.csv"
OUT_12_CSV = RESULTS_DIR / "A2_lap_lich_khong_deu_12_bai.csv"
BENCH_34_REF = RESULTS_DIR / "A2_thoi_gian_34_ky_tu_V424_vs_V425.csv"

if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from scripts.kiem_12_bai_a1 import BAI_CHUAN_12  # noqa: E402
from tich_hop.dieu_khien import SCALES_STEP_PER_DEG, kiem_tra_quy_dao  # noqa: E402
from tich_hop.dinh_thoi_v425 import ap_dung_dinh_thoi_quydao  # noqa: E402
from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402
from tich_hop.kiem_move_firmware import ACCEL_LIMIT_HZ_S, STEP_LIMIT_HZ, kiem_tra_points_firmware  # noqa: E402
from tich_hop.lap_lich_khong_deu import (  # noqa: E402
    MAX_POINTS_LIMIT,
    MAX_SEGMENTS_TIMER4,
    _load_giao_dien_modules,
    do_sai_so_but_xuong_theo_s,
    do_sai_so_hinh_hoc_quy_dao,
    do_toc_do_dau_but_tren_giay,
    do_toc_do_video_nguon,
    lap_ke_hoach_khong_deu,
)

KY_TU_34_MAC_DINH: Tuple[str, ...] = (
    "A", "Ă", "Â", "B", "C", "D", "Đ", "E", "Ê", "G", "H", "I", "K", "L",
    "M", "N", "O", "Ô", "Ơ", "P", "Q", "R", "S", "T", "U", "Ư", "V", "X",
    "Y", "Á", "À", "Ả", "Ã", "Ạ",
)

CA_MUC_TOC_DO: Tuple[Tuple[float, float], ...] = (
    (50.0, 50.0),
    (50.0, 10.0),
)

PHIEN_BAN_LIST: Tuple[str, ...] = ("V42.4", "V42.5")

FIELDS_34: List[str] = [
    "bo",
    "id",
    "chuoi",
    "co_chu_mm",
    "phien_ban",
    "v_rps",
    "a_rps2",
    "n_knots",
    "so_phan",
    "v_video_p50_mm_s",
    "v_video_p95_mm_s",
    "v_video_tb_mm_s",
    "dt_us_cu",
    "d2_cu_s",
    "tong_t_cu_s",
    "so_doan_cu",
    "ty_le_tran_toc_do_cu_pc",
    "ty_le_tran_toc_do_cu_fw",
    "v_giay_cu_max_mm_s",
    "v_giay_cu_p95_mm_s",
    "v_giay_cu_tb_mm_s",
    "trang_thai_cu",
    "loi_cu",
    "dt_us_moi",
    "d2_moi_s",
    "tong_t_moi_s",
    "so_doan_moi",
    "max_doan_moi_phan",
    "ty_le_tran_toc_do_moi_pc",
    "ty_le_tran_toc_do_moi_fw",
    "he_so_nhanh_hon_d2",
    "v_giay_moi_max_mm_s",
    "v_giay_moi_p95_mm_s",
    "v_giay_moi_tb_mm_s",
    "vong_sua_cuc_bo",
    "vong_sua_toan_cuc",
    "kh_moi_ok",
    "kiem_2a_fw_ok",
    "kiem_2a_fw_so_loi",
    "kiem_2a_pc_ok",
    "kiem_2a_pc_so_loi",
    "preflight_ok",
    "mau_le_100k_ok",
    "timer4_ok",
    "max_dz_but_xuong_mm",
    "max_dxy_but_xuong_mm",
    "max_dz_step_quant_mm",
    "max_dxy_step_quant_mm",
    "z_exact_min_mm",
    "z_moi_min_mm",
    "so_sanh_hinh_hoc_voi",
    "max_err_xyz_mm",
    "max_err_q_deg",
    "tilt_goc_max_deg",
    "tilt_moi_max_deg",
    "tilt_lech_deg",
    "v_tran_giay_mm_s",
    "dt_us_topp_tran",
    "d2_topp_tran_s",
    "tong_t_topp_tran_s",
    "so_doan_topp_tran",
    "max_doan_phan_topp_tran",
    "he_so_nhanh_hon_topp_tran",
    "v_giay_topp_tran_max_mm_s",
    "v_giay_topp_tran_p95_mm_s",
    "v_giay_topp_tran_tb_mm_s",
    "kiem_2a_fw_topp_tran_ok",
    "kiem_2a_fw_topp_tran_so_loi",
    "kiem_2a_pc_topp_tran_ok",
    "preflight_topp_tran_ok",
    "timer4_topp_tran_ok",
    "max_dz_topp_tran_mm",
    "max_dxy_topp_tran_mm",
    "v_tran_video_mm_s",
    "dt_us_topp_video",
    "d2_topp_video_s",
    "tong_t_topp_video_s",
    "so_doan_topp_video",
    "max_doan_phan_topp_video",
    "he_so_nhanh_hon_topp_video",
    "v_giay_topp_video_max_mm_s",
    "v_giay_topp_video_p95_mm_s",
    "v_giay_topp_video_tb_mm_s",
    "kiem_2a_fw_topp_video_ok",
    "kiem_2a_fw_topp_video_so_loi",
    "kiem_2a_pc_topp_video_ok",
    "preflight_topp_video_ok",
    "timer4_topp_video_ok",
    "max_dz_topp_video_mm",
    "max_dxy_topp_video_mm",
]

FIELDS_12: List[str] = list(FIELDS_34) + [
    "dt_us_hyb300",
    "d2_hyb300_s",
    "tong_t_hyb300_s",
    "so_doan_hyb300",
    "trang_thai_hyb300",
    "loi_hyb300",
    "he_so_nhanh_hon_hyb300",
    "v_giay_hyb300_max_mm_s",
    "v_giay_hyb300_p95_mm_s",
    "v_giay_hyb300_tb_mm_s",
    "kiem_2a_fw_hyb300_ok",
    "kiem_2a_fw_hyb300_so_loi",
]


def _doc_danh_sach_34_ky_tu() -> List[str]:
    if BENCH_34_REF.is_file():
        with BENCH_34_REF.open("r", encoding="utf-8-sig", newline="") as f:
            rows = list(csv.DictReader(f))
        chars = list(dict.fromkeys(r["character"] for r in rows if r.get("character")))
        if len(chars) == 34:
            return chars
    return list(KY_TU_34_MAC_DINH)


def _don_cache_xla() -> None:
    for mod_name in ("core.v21_plan",):
        mod = sys.modules.get(mod_name)
        if mod is not None:
            for attr in ("_PLAN_CACHE", "_IK_CACHE"):
                obj = getattr(mod, attr, None)
                if isinstance(obj, dict):
                    obj.clear()
    gc.collect()


def _trich_pha_d2(kh: Any) -> Tuple[np.ndarray, np.ndarray]:
    n1, n2, _ = kh.phase_points
    i0 = max(0, int(n1) - 1) if n2 > 0 else 0
    i1 = min(len(kh.points), i0 + int(n2)) if n2 > 0 else len(kh.points)
    return kh.points[i0:i1], kh.but_xuong_planned[i0:i1]


def _chay_fit_timing_cu(
    qd: Any,
    v_rps: float,
    a_rps2: float,
    cand_dt_s: Sequence[float],
) -> Tuple[Optional[Any], int, str, str]:
    last_err = ""
    for dt_s in cand_dt_s:
        try:
            kh = kiem_tra_quy_dao(
                qd,
                v_max_rps=float(v_rps),
                a_max_rps2=float(a_rps2),
                dt_s=float(dt_s),
                che_do_lap_lich="fit_timing",
                bu_truoc=False,
            )
            if kh.ok:
                return kh, int(round(dt_s * 1_000_000)), "OK", ""
            last_err = "; ".join(kh.issues[:2]) if kh.issues else "kh.ok=False"
        except Exception as exc:
            last_err = f"{type(exc).__name__}: {exc}"
    return None, 0, "ERROR", last_err[:220]


def _kiem_nhieu_phan_topp(
    qd: Any,
    kh_full: Any,
    *,
    v_rps: float,
    a_rps2: float,
    v_giay_max_mm_s: Optional[float],
    q_min: np.ndarray,
    q_max: np.ndarray,
) -> Tuple[int, bool, int, bool, int]:
    kq_fw = kiem_tra_points_firmware(
        kh_full.points,
        SCALES_STEP_PER_DEG,
        q_min_deg=q_min,
        q_max_deg=q_max,
        step_limit_hz=STEP_LIMIT_HZ,
        accel_limit_hz_s=ACCEL_LIMIT_HZ_S,
        kiem_tra_dung_cuoi=True,
    )
    kq_pc = kiem_tra_points_firmware(
        kh_full.points,
        SCALES_STEP_PER_DEG,
        q_min_deg=q_min,
        q_max_deg=q_max,
        step_limit_hz=kh_full.max_rate,
        accel_limit_hz_s=kh_full.max_accel,
        kiem_tra_dung_cuoi=True,
    )
    fw_ok = bool(kq_fw.ok and kq_fw.so_loi == 0)
    fw_err = int(kq_fw.so_loi)
    pc_ok = bool(kq_pc.ok and kq_pc.so_loi == 0)
    pc_err = int(kq_pc.so_loi)

    parts = qd.tach_cac_phan()
    if kh_full.n_segments <= MAX_SEGMENTS_TIMER4 or len(parts) <= 1:
        max_doan_phan = int(kh_full.n_segments)
    else:
        max_doan_phan = 0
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
            max_doan_phan = max(max_doan_phan, int(kh_p.n_segments))
            fw_ok = fw_ok and bool(kh_p.info["kiem_2a_fw"]["ok"])
            fw_err += int(kh_p.info["kiem_2a_fw"]["so_loi"])
            pc_ok = pc_ok and bool(kh_p.info["kiem_2a_pc"]["ok"])
            pc_err += int(kh_p.info["kiem_2a_pc"]["so_loi"])

    return max_doan_phan, fw_ok, fw_err, pc_ok, pc_err


def _danh_gia_mot_quy_dao(
    *,
    bo: str,
    item_id: str,
    chuoi: str,
    co_chu_mm: float,
    phien_ban: str,
    qd: Any,
    qd_hyb300: Optional[Any],
    v_rps: float,
    a_rps2: float,
    cand_dt_cu_s: Sequence[float],
    v_tran_giay_ref_mm_s: Optional[float],
) -> Tuple[Dict[str, Any], Optional[float]]:
    mods = _load_giao_dien_modules()
    ts_mod = mods["thong_so_robot"]
    dh_thuan = mods["dh_thuan"]
    q_min = np.asarray(ts_mod.Q_MIN_DO, dtype=np.float64)
    q_max = np.asarray(ts_mod.Q_MAX_DO, dtype=np.float64)

    parts = qd.tach_cac_phan()
    so_phan = len(parts)
    n_knots = int(len(qd.t_s))
    z_lim_giay = float(np.max(qd.xyz_mm[qd.but_xuong, 2])) + 1.0 if np.any(qd.but_xuong) else None
    vv = do_toc_do_video_nguon(qd)

    # 1. Phương án 1: fit_timing gốc
    kh_cu, dt_us_cu, st_cu, err_cu = _chay_fit_timing_cu(qd, v_rps, a_rps2, cand_dt_cu_s)
    v_cu_p95_out: Optional[float] = None
    if kh_cu is not None:
        kq_cu_pc = kiem_tra_points_firmware(
            kh_cu.points,
            SCALES_STEP_PER_DEG,
            q_min_deg=q_min,
            q_max_deg=q_max,
            step_limit_hz=kh_cu.max_rate,
            accel_limit_hz_s=kh_cu.max_accel,
            kiem_tra_dung_cuoi=True,
        )
        kq_cu_fw = kiem_tra_points_firmware(
            kh_cu.points,
            SCALES_STEP_PER_DEG,
            q_min_deg=q_min,
            q_max_deg=q_max,
            step_limit_hz=STEP_LIMIT_HZ,
            accel_limit_hz_s=ACCEL_LIMIT_HZ_S,
            kiem_tra_dung_cuoi=True,
        )
        pts_cu_d2, pd_cu_d2 = _trich_pha_d2(kh_cu)
        vg_cu = do_toc_do_dau_but_tren_giay(pts_cu_d2, pd_cu_d2, z_max_giay_mm=z_lim_giay, dh_thuan=dh_thuan)
        v_cu_p95_out = float(vg_cu["v_giay_p95_mm_s"])
        d2_cu_s = float(kh_cu.phase_durations_s[1])
        tong_t_cu_s = float(kh_cu.duration_s)
        so_doan_cu = int(kh_cu.n_segments)
        rate_ratio_cu_pc = float(kq_cu_pc.max_rate_ratio)
        rate_ratio_cu_fw = float(kq_cu_fw.max_rate_ratio)
    else:
        vg_cu = {"v_giay_max_mm_s": float("nan"), "v_giay_p95_mm_s": float("nan"), "v_giay_tb_mm_s": float("nan")}
        d2_cu_s = float("nan")
        tong_t_cu_s = float("nan")
        so_doan_cu = 0
        rate_ratio_cu_pc = float("nan")
        rate_ratio_cu_fw = float("nan")

    v_tran_eff = v_tran_giay_ref_mm_s
    if v_tran_eff is None and phien_ban == "V42.4" and int(round(a_rps2)) == 50 and v_cu_p95_out is not None:
        v_tran_eff = v_cu_p95_out

    # 2. Phương án 3: TOPP không giãn đều (không trần giấy)
    kh_moi = lap_ke_hoach_khong_deu(
        qd,
        bat_co=True,
        v_max_rps=float(v_rps),
        a_max_rps2=float(a_rps2),
        dt_s=0.02,
        auto_nang_dt=True,
        max_segments_file=MAX_SEGMENTS_TIMER4,
        v_giay_max_mm_s=None,
    )
    max_doan_phan, fw_ok, fw_err, pc_ok, pc_err = _kiem_nhieu_phan_topp(
        qd, kh_moi, v_rps=v_rps, a_rps2=a_rps2, v_giay_max_mm_s=None, q_min=q_min, q_max=q_max
    )
    kq_moi_pc = kiem_tra_points_firmware(
        kh_moi.points,
        SCALES_STEP_PER_DEG,
        q_min_deg=q_min,
        q_max_deg=q_max,
        step_limit_hz=kh_moi.max_rate,
        accel_limit_hz_s=kh_moi.max_accel,
        kiem_tra_dung_cuoi=True,
    )
    kq_moi_fw = kiem_tra_points_firmware(
        kh_moi.points,
        SCALES_STEP_PER_DEG,
        q_min_deg=q_min,
        q_max_deg=q_max,
        step_limit_hz=STEP_LIMIT_HZ,
        accel_limit_hz_s=ACCEL_LIMIT_HZ_S,
        kiem_tra_dung_cuoi=True,
    )

    pts_moi_d2, pd_moi_d2 = _trich_pha_d2(kh_moi)
    vg_moi = do_toc_do_dau_but_tren_giay(pts_moi_d2, pd_moi_d2, z_max_giay_mm=z_lim_giay, dh_thuan=dh_thuan)
    ss_pd = do_sai_so_but_xuong_theo_s(qd, pts_moi_d2, dh_thuan=dh_thuan)

    if kh_cu is not None:
        pts_cu_ref, _ = _trich_pha_d2(kh_cu)
        q_ref_d2 = pts_cu_ref[:, 1:7]
        ss_voi = "fit_timing_cu"
    else:
        q_ref_d2 = qd.q_deg
        ss_voi = "qd_goc"

    err_all = do_sai_so_hinh_hoc_quy_dao(q_ref_d2, pts_moi_d2[:, 1:7])
    d2_moi_s = float(kh_moi.phase_durations_s[1])
    he_so = (d2_cu_s / d2_moi_s) if (np.isfinite(d2_cu_s) and d2_moi_s > 0.0) else float("nan")
    nu_info = kh_moi.info.get("non_uniform", {})

    # 3. Phương án 4: TOPP + trần = p95 fit_timing V42.4 50/50
    topp_tran_fields: Dict[str, Any] = {
        "v_tran_giay_mm_s": "",
        "dt_us_topp_tran": "",
        "d2_topp_tran_s": "",
        "tong_t_topp_tran_s": "",
        "so_doan_topp_tran": "",
        "max_doan_phan_topp_tran": "",
        "he_so_nhanh_hon_topp_tran": "",
        "v_giay_topp_tran_max_mm_s": "",
        "v_giay_topp_tran_p95_mm_s": "",
        "v_giay_topp_tran_tb_mm_s": "",
        "kiem_2a_fw_topp_tran_ok": "",
        "kiem_2a_fw_topp_tran_so_loi": "",
        "kiem_2a_pc_topp_tran_ok": "",
        "preflight_topp_tran_ok": "",
        "timer4_topp_tran_ok": "",
        "max_dz_topp_tran_mm": "",
        "max_dxy_topp_tran_mm": "",
    }
    if v_tran_eff is not None and v_tran_eff > 0.0:
        kh_tran = lap_ke_hoach_khong_deu(
            qd,
            bat_co=True,
            v_max_rps=float(v_rps),
            a_max_rps2=float(a_rps2),
            dt_s=0.02,
            auto_nang_dt=True,
            max_segments_file=MAX_SEGMENTS_TIMER4,
            v_giay_max_mm_s=float(v_tran_eff),
        )
        max_dp_tr, fw_tr_ok, fw_tr_err, pc_tr_ok, _ = _kiem_nhieu_phan_topp(
            qd, kh_tran, v_rps=v_rps, a_rps2=a_rps2, v_giay_max_mm_s=float(v_tran_eff), q_min=q_min, q_max=q_max
        )
        pts_tr_d2, pd_tr_d2 = _trich_pha_d2(kh_tran)
        vg_tr = do_toc_do_dau_but_tren_giay(pts_tr_d2, pd_tr_d2, z_max_giay_mm=z_lim_giay, dh_thuan=dh_thuan)
        ss_tr = do_sai_so_but_xuong_theo_s(qd, pts_tr_d2, dh_thuan=dh_thuan)
        d2_tr_s = float(kh_tran.phase_durations_s[1])
        hs_tr = (d2_cu_s / d2_tr_s) if (np.isfinite(d2_cu_s) and d2_tr_s > 0.0) else float("nan")
        topp_tran_fields = {
            "v_tran_giay_mm_s": round(float(v_tran_eff), 3),
            "dt_us_topp_tran": int(kh_tran.dt_us_thuc_te),
            "d2_topp_tran_s": round(d2_tr_s, 4),
            "tong_t_topp_tran_s": round(float(kh_tran.duration_s), 4),
            "so_doan_topp_tran": int(kh_tran.n_segments),
            "max_doan_phan_topp_tran": int(max_dp_tr),
            "he_so_nhanh_hon_topp_tran": round(hs_tr, 3) if np.isfinite(hs_tr) else "",
            "v_giay_topp_tran_max_mm_s": round(float(vg_tr["v_giay_max_mm_s"]), 3),
            "v_giay_topp_tran_p95_mm_s": round(float(vg_tr["v_giay_p95_mm_s"]), 3),
            "v_giay_topp_tran_tb_mm_s": round(float(vg_tr["v_giay_tb_mm_s"]), 3),
            "kiem_2a_fw_topp_tran_ok": fw_tr_ok,
            "kiem_2a_fw_topp_tran_so_loi": fw_tr_err,
            "kiem_2a_pc_topp_tran_ok": pc_tr_ok,
            "preflight_topp_tran_ok": bool(kh_tran.preflight.get("is_valid", False)),
            "timer4_topp_tran_ok": max_dp_tr <= MAX_SEGMENTS_TIMER4,
            "max_dz_topp_tran_mm": round(float(ss_tr["max_dz_but_xuong_mm"]), 5),
            "max_dxy_topp_tran_mm": round(float(ss_tr["max_dxy_but_xuong_mm"]), 5),
        }

    # 4. Phương án 5: TOPP + trần = p95 tốc độ video nguồn (`vv['v_video_p95_mm_s']`)
    v_vid_cap = float(vv["v_video_p95_mm_s"])
    kh_vid = lap_ke_hoach_khong_deu(
        qd,
        bat_co=True,
        v_max_rps=float(v_rps),
        a_max_rps2=float(a_rps2),
        dt_s=0.02,
        auto_nang_dt=True,
        max_segments_file=MAX_SEGMENTS_TIMER4,
        v_giay_max_mm_s=v_vid_cap if v_vid_cap > 0.0 else None,
    )
    max_dp_vd, fw_vd_ok, fw_vd_err, pc_vd_ok, _ = _kiem_nhieu_phan_topp(
        qd, kh_vid, v_rps=v_rps, a_rps2=a_rps2, v_giay_max_mm_s=v_vid_cap if v_vid_cap > 0.0 else None, q_min=q_min, q_max=q_max
    )
    pts_vd_d2, pd_vd_d2 = _trich_pha_d2(kh_vid)
    vg_vd = do_toc_do_dau_but_tren_giay(pts_vd_d2, pd_vd_d2, z_max_giay_mm=z_lim_giay, dh_thuan=dh_thuan)
    ss_vd = do_sai_so_but_xuong_theo_s(qd, pts_vd_d2, dh_thuan=dh_thuan)
    d2_vd_s = float(kh_vid.phase_durations_s[1])
    hs_vd = (d2_cu_s / d2_vd_s) if (np.isfinite(d2_cu_s) and d2_vd_s > 0.0) else float("nan")

    row: Dict[str, Any] = {
        "bo": bo,
        "id": item_id,
        "chuoi": chuoi,
        "co_chu_mm": round(float(co_chu_mm), 2),
        "phien_ban": phien_ban,
        "v_rps": int(round(v_rps)),
        "a_rps2": int(round(a_rps2)),
        "n_knots": n_knots,
        "so_phan": so_phan,
        "v_video_p50_mm_s": round(float(vv["v_video_p50_mm_s"]), 3),
        "v_video_p95_mm_s": round(float(vv["v_video_p95_mm_s"]), 3),
        "v_video_tb_mm_s": round(float(vv["v_video_tb_mm_s"]), 3),
        "dt_us_cu": int(dt_us_cu),
        "d2_cu_s": round(d2_cu_s, 4) if np.isfinite(d2_cu_s) else "",
        "tong_t_cu_s": round(tong_t_cu_s, 4) if np.isfinite(tong_t_cu_s) else "",
        "so_doan_cu": int(so_doan_cu),
        "ty_le_tran_toc_do_cu_pc": round(rate_ratio_cu_pc, 5) if np.isfinite(rate_ratio_cu_pc) else "",
        "ty_le_tran_toc_do_cu_fw": round(rate_ratio_cu_fw, 5) if np.isfinite(rate_ratio_cu_fw) else "",
        "v_giay_cu_max_mm_s": round(float(vg_cu["v_giay_max_mm_s"]), 3) if np.isfinite(vg_cu["v_giay_max_mm_s"]) else "",
        "v_giay_cu_p95_mm_s": round(float(vg_cu["v_giay_p95_mm_s"]), 3) if np.isfinite(vg_cu["v_giay_p95_mm_s"]) else "",
        "v_giay_cu_tb_mm_s": round(float(vg_cu["v_giay_tb_mm_s"]), 3) if np.isfinite(vg_cu["v_giay_tb_mm_s"]) else "",
        "trang_thai_cu": st_cu,
        "loi_cu": err_cu,
        "dt_us_moi": int(kh_moi.dt_us_thuc_te),
        "d2_moi_s": round(d2_moi_s, 4),
        "tong_t_moi_s": round(float(kh_moi.duration_s), 4),
        "so_doan_moi": int(kh_moi.n_segments),
        "max_doan_moi_phan": int(max_doan_phan),
        "ty_le_tran_toc_do_moi_pc": round(float(kq_moi_pc.max_rate_ratio), 5),
        "ty_le_tran_toc_do_moi_fw": round(float(kq_moi_fw.max_rate_ratio), 5),
        "he_so_nhanh_hon_d2": round(he_so, 3) if np.isfinite(he_so) else "",
        "v_giay_moi_max_mm_s": round(float(vg_moi["v_giay_max_mm_s"]), 3),
        "v_giay_moi_p95_mm_s": round(float(vg_moi["v_giay_p95_mm_s"]), 3),
        "v_giay_moi_tb_mm_s": round(float(vg_moi["v_giay_tb_mm_s"]), 3),
        "vong_sua_cuc_bo": int(nu_info.get("so_vong_sua_cuc_bo", 0)),
        "vong_sua_toan_cuc": int(nu_info.get("so_vong_sua_toan_cuc", 0)),
        "kh_moi_ok": bool(kh_moi.ok),
        "kiem_2a_fw_ok": fw_ok,
        "kiem_2a_fw_so_loi": fw_err,
        "kiem_2a_pc_ok": pc_ok,
        "kiem_2a_pc_so_loi": pc_err,
        "preflight_ok": bool(kh_moi.preflight.get("is_valid", False)),
        "mau_le_100k_ok": int(kh_moi.n_points) <= MAX_POINTS_LIMIT,
        "timer4_ok": max_doan_phan <= MAX_SEGMENTS_TIMER4,
        "max_dz_but_xuong_mm": round(float(ss_pd["max_dz_but_xuong_mm"]), 5),
        "max_dxy_but_xuong_mm": round(float(ss_pd["max_dxy_but_xuong_mm"]), 5),
        "max_dz_step_quant_mm": round(float(ss_pd["max_dz_step_quant_mm"]), 5),
        "max_dxy_step_quant_mm": round(float(ss_pd["max_dxy_step_quant_mm"]), 5),
        "z_exact_min_mm": round(float(ss_pd["z_exact_min_mm"]), 4),
        "z_moi_min_mm": round(float(ss_pd["z_moi_min_mm"]), 4),
        "so_sanh_hinh_hoc_voi": ss_voi,
        "max_err_xyz_mm": round(float(err_all["max_err_xyz_mm"]), 5),
        "max_err_q_deg": round(float(err_all["max_err_q_deg"]), 5),
        "tilt_goc_max_deg": round(float(err_all["tilt_cu_max_deg"]), 4),
        "tilt_moi_max_deg": round(float(err_all["tilt_moi_max_deg"]), 4),
        "tilt_lech_deg": round(float(err_all["tilt_lech_deg"]), 5),
        **topp_tran_fields,
        "v_tran_video_mm_s": round(v_vid_cap, 3),
        "dt_us_topp_video": int(kh_vid.dt_us_thuc_te),
        "d2_topp_video_s": round(d2_vd_s, 4),
        "tong_t_topp_video_s": round(float(kh_vid.duration_s), 4),
        "so_doan_topp_video": int(kh_vid.n_segments),
        "max_doan_phan_topp_video": int(max_dp_vd),
        "he_so_nhanh_hon_topp_video": round(hs_vd, 3) if np.isfinite(hs_vd) else "",
        "v_giay_topp_video_max_mm_s": round(float(vg_vd["v_giay_max_mm_s"]), 3),
        "v_giay_topp_video_p95_mm_s": round(float(vg_vd["v_giay_p95_mm_s"]), 3),
        "v_giay_topp_video_tb_mm_s": round(float(vg_vd["v_giay_tb_mm_s"]), 3),
        "kiem_2a_fw_topp_video_ok": fw_vd_ok,
        "kiem_2a_fw_topp_video_so_loi": fw_vd_err,
        "kiem_2a_pc_topp_video_ok": pc_vd_ok,
        "preflight_topp_video_ok": bool(kh_vid.preflight.get("is_valid", False)),
        "timer4_topp_video_ok": max_dp_vd <= MAX_SEGMENTS_TIMER4,
        "max_dz_topp_video_mm": round(float(ss_vd["max_dz_but_xuong_mm"]), 5),
        "max_dxy_topp_video_mm": round(float(ss_vd["max_dxy_but_xuong_mm"]), 5),
    }

    # 5. Phương án 2 (bảng 12 bài): fit_timing + hybrid(300) của luồng A2
    if bo == "12_bai" and qd_hyb300 is not None:
        kh_hyb, dt_us_hyb, st_hyb, err_hyb = _chay_fit_timing_cu(qd_hyb300, v_rps, a_rps2, cand_dt_cu_s)
        if kh_hyb is not None:
            kq_hyb_fw = kiem_tra_points_firmware(
                kh_hyb.points,
                SCALES_STEP_PER_DEG,
                q_min_deg=q_min,
                q_max_deg=q_max,
                step_limit_hz=STEP_LIMIT_HZ,
                accel_limit_hz_s=ACCEL_LIMIT_HZ_S,
                kiem_tra_dung_cuoi=True,
            )
            pts_hyb_d2, pd_hyb_d2 = _trich_pha_d2(kh_hyb)
            vg_hyb = do_toc_do_dau_but_tren_giay(pts_hyb_d2, pd_hyb_d2, z_max_giay_mm=z_lim_giay, dh_thuan=dh_thuan)
            d2_hyb_s = float(kh_hyb.phase_durations_s[1])
            hs_hyb = (d2_cu_s / d2_hyb_s) if (np.isfinite(d2_cu_s) and d2_hyb_s > 0.0) else float("nan")
            row.update(
                {
                    "dt_us_hyb300": int(dt_us_hyb),
                    "d2_hyb300_s": round(d2_hyb_s, 4),
                    "tong_t_hyb300_s": round(float(kh_hyb.duration_s), 4),
                    "so_doan_hyb300": int(kh_hyb.n_segments),
                    "trang_thai_hyb300": st_hyb,
                    "loi_hyb300": err_hyb,
                    "he_so_nhanh_hon_hyb300": round(hs_hyb, 3) if np.isfinite(hs_hyb) else "",
                    "v_giay_hyb300_max_mm_s": round(float(vg_hyb["v_giay_max_mm_s"]), 3),
                    "v_giay_hyb300_p95_mm_s": round(float(vg_hyb["v_giay_p95_mm_s"]), 3),
                    "v_giay_hyb300_tb_mm_s": round(float(vg_hyb["v_giay_tb_mm_s"]), 3),
                    "kiem_2a_fw_hyb300_ok": bool(kq_hyb_fw.ok and kq_hyb_fw.so_loi == 0),
                    "kiem_2a_fw_hyb300_so_loi": int(kq_hyb_fw.so_loi),
                }
            )
        else:
            row.update(
                {
                    "dt_us_hyb300": 0,
                    "d2_hyb300_s": "",
                    "tong_t_hyb300_s": "",
                    "so_doan_hyb300": 0,
                    "trang_thai_hyb300": st_hyb,
                    "loi_hyb300": err_hyb,
                    "he_so_nhanh_hon_hyb300": "",
                    "v_giay_hyb300_max_mm_s": "",
                    "v_giay_hyb300_p95_mm_s": "",
                    "v_giay_hyb300_tb_mm_s": "",
                    "kiem_2a_fw_hyb300_ok": False,
                    "kiem_2a_fw_hyb300_so_loi": "",
                }
            )

    return row, v_cu_p95_out


def _worker_nhom(
    bo: str,
    phien_ban: str,
    out_json: Path,
    ref_in_json: Optional[Path],
    ref_out_json: Optional[Path],
) -> None:
    """Chạy 1 phiên bản (V42.4 hoặc V42.5) cho 34 ký tự hoặc 12 bài trong 1 tiến trình sạch RAM."""
    rows: List[Dict[str, Any]] = []
    if bo == "34_ky_tu":
        items = [(ch, ch, 40.0) for ch in _doc_danh_sach_34_ky_tu()]
        cand_dt_cu = (0.02,)
    elif bo == "12_bai":
        items = list(BAI_CHUAN_12)
        cand_dt_cu = (0.02, 0.03, 0.04, 0.05, 0.06)
    else:
        raise ValueError(f"bo không hợp lệ: {bo}")

    ref_map: Dict[str, float] = {}
    if ref_in_json is not None and ref_in_json.is_file():
        ref_map = {str(k): float(v) for k, v in json.loads(ref_in_json.read_text(encoding="utf-8")).items()}

    for idx, (item_id, chuoi, co_mm) in enumerate(items, 1):
        print(f"[{bo} {phien_ban} {idx}/{len(items)}] Dang tao quy dao {item_id}...", flush=True)
        qd = tao_quy_dao(chuoi, co_chu_mm=float(co_mm), cfg={"phien_ban_xu_ly_anh": phien_ban})
        ver_that = str(qd.meta.get("phien_ban_xu_ly_anh", ""))
        if ver_that != phien_ban:
            raise RuntimeError(f"Sai phiên bản thực tế {ver_that} != {phien_ban} ở {item_id}")

        qd_hyb300 = (
            ap_dung_dinh_thoi_quydao(qd, che_do="hybrid", hybrid_w_ref_step_per_s=300.0) if bo == "12_bai" else None
        )
        print(f"[{bo} {phien_ban} {idx}/{len(items)}] Xong quy dao {item_id}: n_knots={len(qd.t_s)}", flush=True)

        for v_rps, a_rps2 in CA_MUC_TOC_DO:
            row, v_p95_cu = _danh_gia_mot_quy_dao(
                bo=bo,
                item_id=item_id,
                chuoi=chuoi,
                co_chu_mm=float(co_mm),
                phien_ban=phien_ban,
                qd=qd,
                qd_hyb300=qd_hyb300,
                v_rps=v_rps,
                a_rps2=a_rps2,
                cand_dt_cu_s=cand_dt_cu,
                v_tran_giay_ref_mm_s=ref_map.get(item_id),
            )
            if phien_ban == "V42.4" and int(round(a_rps2)) == 50 and v_p95_cu is not None:
                ref_map[item_id] = float(v_p95_cu)
            rows.append(row)
            hyb_msg = f" hyb300={row.get('d2_hyb300_s', '')}s" if bo == "12_bai" else ""
            print(
                f"[{bo} {phien_ban} {idx}/{len(items)}] {item_id} ({int(v_rps)}/{int(a_rps2)}): "
                f"d2={row['d2_cu_s']} -> TOPP={row['d2_moi_s']}s | TOPP+vid={row['d2_topp_video_s']}s (vid95={row['v_video_p95_mm_s']}) "
                f"| TOPP+tran={row['d2_topp_tran_s']}s{hyb_msg} "
                f"| dZ={row['max_dz_but_xuong_mm']}mm dXY={row['max_dxy_but_xuong_mm']}mm | 2a={row['kiem_2a_fw_so_loi']}",
                flush=True,
            )

        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(json.dumps(rows, ensure_ascii=False), encoding="utf-8")
        del qd, qd_hyb300
        _don_cache_xla()

    missing_ids = [r["id"] for r in rows if r["v_tran_giay_mm_s"] == ""]
    if missing_ids and ref_map:
        med_p95 = float(np.median(list(ref_map.values())))
        for mid in sorted(set(missing_ids)):
            ref_map.setdefault(mid, med_p95)
            qd = tao_quy_dao(
                mid if bo == "34_ky_tu" else dict((b[0], b[1]) for b in BAI_CHUAN_12)[mid],
                co_chu_mm=40.0,
                cfg={"phien_ban_xu_ly_anh": phien_ban},
            )
            qd_hyb = ap_dung_dinh_thoi_quydao(qd, che_do="hybrid", hybrid_w_ref_step_per_s=300.0) if bo == "12_bai" else None
            for i_r, r in enumerate(rows):
                if r["id"] == mid and r["v_tran_giay_mm_s"] == "":
                    new_r, _ = _danh_gia_mot_quy_dao(
                        bo=bo,
                        item_id=mid,
                        chuoi=r["chuoi"],
                        co_chu_mm=float(r["co_chu_mm"]),
                        phien_ban=phien_ban,
                        qd=qd,
                        qd_hyb300=qd_hyb,
                        v_rps=float(r["v_rps"]),
                        a_rps2=float(r["a_rps2"]),
                        cand_dt_cu_s=cand_dt_cu,
                        v_tran_giay_ref_mm_s=ref_map[mid],
                    )
                    rows[i_r] = new_r
            del qd, qd_hyb
            _don_cache_xla()

    out_json.write_text(json.dumps(rows, ensure_ascii=False), encoding="utf-8")
    if ref_out_json is not None:
        ref_out_json.write_text(json.dumps(ref_map, ensure_ascii=False), encoding="utf-8")


def _ghi_csv(path: Path, rows: List[Dict[str, Any]], fields: Sequence[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(fields))
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in fields})


def _chay_bo_qua_subprocess(bo: str, out_csv: Path, fields: Sequence[str]) -> List[Dict[str, Any]]:
    all_rows: List[Dict[str, Any]] = []
    with tempfile.TemporaryDirectory(prefix=f"ag_2c_{bo}_") as tmp:
        tmp_dir = Path(tmp)
        ref_json = tmp_dir / f"{bo}_v_p95_ref.json"
        env = dict(os.environ)
        env.setdefault("OPENBLAS_NUM_THREADS", "1")
        env.setdefault("OMP_NUM_THREADS", "1")
        env.setdefault("MKL_NUM_THREADS", "1")
        env.setdefault("MPLBACKEND", "Agg")
        env["PYTHONDONTWRITEBYTECODE"] = "1"

        for ver in PHIEN_BAN_LIST:
            out_json = tmp_dir / f"{bo}_{ver}.json"
            cmd = [
                sys.executable,
                str(SCRIPT_PATH),
                "--worker-bo",
                bo,
                "--worker-ver",
                ver,
                "--worker-out",
                str(out_json),
            ]
            if ref_json.is_file():
                cmd.extend(["--ref-in-json", str(ref_json)])
            if ver == "V42.4":
                cmd.extend(["--ref-out-json", str(ref_json)])
            subprocess.run(cmd, check=True, env=env)
            rows = json.loads(out_json.read_text(encoding="utf-8"))
            all_rows.extend(rows)

    _ghi_csv(out_csv, all_rows, fields)
    return all_rows


def _in_tom_tat(ten: str, rows: List[Dict[str, Any]]) -> None:
    total = len(rows)
    fw_ok = sum(1 for r in rows if r["kiem_2a_fw_ok"])
    fw_vd_ok = sum(1 for r in rows if r["kiem_2a_fw_topp_video_ok"])
    fw_tr_ok = sum(1 for r in rows if r["kiem_2a_fw_topp_tran_ok"])
    t4_ok = sum(1 for r in rows if r["timer4_ok"])
    t4_vd_ok = sum(1 for r in rows if r["timer4_topp_video_ok"])
    max_dz = max(float(r["max_dz_but_xuong_mm"]) for r in rows)
    max_dxy = max(float(r["max_dxy_but_xuong_mm"]) for r in rows)
    max_dz_vd = max(float(r["max_dz_topp_video_mm"]) for r in rows)
    max_dxy_vd = max(float(r["max_dxy_topp_video_mm"]) for r in rows)
    print(f"\n=== TONG KET {ten} ({total} dong) ===")
    print(f"TOPP: 2a_fw={fw_ok}/{total}, timer4={t4_ok}/{total}, max|dZ|={max_dz:.5f}mm, max|dXY|={max_dxy:.5f}mm")
    print(f"TOPP+vid95: 2a_fw={fw_vd_ok}/{total}, timer4={t4_vd_ok}/{total}, max|dZ|={max_dz_vd:.5f}mm, max|dXY|={max_dxy_vd:.5f}mm")
    print(f"TOPP+tran_cu: 2a_fw={fw_tr_ok}/{total}")
    for ver in PHIEN_BAN_LIST:
        for v_rps, a_rps2 in CA_MUC_TOC_DO:
            sub = [r for r in rows if r["phien_ban"] == ver and r["v_rps"] == int(v_rps) and r["a_rps2"] == int(a_rps2)]
            d2o = [float(r["d2_cu_s"]) for r in sub if r["d2_cu_s"] != ""]
            d2n = [float(r["d2_moi_s"]) for r in sub]
            d2vd = [float(r["d2_topp_video_s"]) for r in sub]
            d2tr = [float(r["d2_topp_tran_s"]) for r in sub if r["d2_topp_tran_s"] != ""]
            hyb_s = [float(r["d2_hyb300_s"]) for r in sub if r.get("d2_hyb300_s", "") != ""]
            hyb_msg = f", hyb300={np.mean(hyb_s):.2f}s (ok={len(hyb_s)}/{len(sub)})" if hyb_s or "d2_hyb300_s" in sub[0] else ""
            print(
                f"  {ver} {int(v_rps)}/{int(a_rps2)}: cu={np.mean(d2o):.2f}s (ok={len(d2o)}/{len(sub)}) | "
                f"TOPP={np.mean(d2n):.2f}s | TOPP+vid95={np.mean(d2vd):.2f}s | TOPP+tran={np.mean(d2tr):.2f}s{hyb_msg}"
            )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--bo", choices=("34_ky_tu", "12_bai", "ca_hai"), default="ca_hai")
    parser.add_argument("--worker-bo", default="")
    parser.add_argument("--worker-ver", default="")
    parser.add_argument("--worker-out", default="")
    parser.add_argument("--ref-in-json", default="")
    parser.add_argument("--ref-out-json", default="")
    args = parser.parse_args()

    if args.worker_bo:
        _worker_nhom(
            args.worker_bo,
            args.worker_ver,
            Path(args.worker_out),
            Path(args.ref_in_json) if args.ref_in_json else None,
            Path(args.ref_out_json) if args.ref_out_json else None,
        )
        return 0

    if args.bo in ("34_ky_tu", "ca_hai"):
        rows34 = _chay_bo_qua_subprocess("34_ky_tu", OUT_34_CSV, FIELDS_34)
        _in_tom_tat("34 KY TU", rows34)
    if args.bo in ("12_bai", "ca_hai"):
        rows12 = _chay_bo_qua_subprocess("12_bai", OUT_12_CSV, FIELDS_12)
        _in_tom_tat("12 BAI CHUAN", rows12)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
