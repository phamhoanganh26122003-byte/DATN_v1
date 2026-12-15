"""Mô phỏng rung C4/A3 quét trần tốc độ giấy (Mốc 2d LENH 07 + [CLAUDE 19:53]).

Đối tượng:
- Chữ A (40 mm), Bài B12 ("HOA QUẢ", 40 mm), Bài B1 ("ABCDE GYIKL MNOPR", 40 mm), cả V42.4 và V42.5,
  ở cả 2 mức gia tốc 50/50 và 50/10 (tổng 96 ca × 2 cấu hình = 192 dòng):
  1. fit_timing gốc
  2. TOPP (`lap_lich_khong_deu`, không trần giấy)
  3. TOPP_tran_video (`v_giay_max_mm_s = p95 tốc độ video nguồn`)
  4. TOPP_v30 (`v_giay_max_mm_s = 30.0 mm/s`)
  5. TOPP_v20 (`v_giay_max_mm_s = 20.0 mm/s`)
  6. TOPP_v15 (`v_giay_max_mm_s = 15.0 mm/s`)
  7. TOPP_v10 (`v_giay_max_mm_s = 10.0 mm/s`)
  8. TOPP_v5  (`v_giay_max_mm_s = 5.0 mm/s`)

- Dùng đúng `chunk_s = 60.0 s`, cùng gains (`lqg_gains_v2.h` + `lqr_gains.h`), chỉ encoder (KHÔNG IMU; PSD e_v 1-100 Hz),
  tích lũy 2 cấu hình bắt buộc `KHONG` và `LQG_v2_fw_BT` (y hệt `chay_so_sanh_12_bai._mo_phong_theo_khoi`),
  tách tiến trình chuẩn bị `.npz` và mô phỏng theo từng ca + checkpoint ngoài repo để chạy tuần tự an toàn RAM.

Xuất file MỚI:
- TOOL_TICH_HOP/results/A2_rung_lap_lich_khong_deu.csv
- TOOL_TICH_HOP/results/A2_rung_lap_lich_khong_deu_meta.json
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
from typing import Any, Dict, List, Optional, Tuple

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
sys.dont_write_bytecode = True

SCRIPT_PATH = Path(__file__).resolve()
TOOL_ROOT = SCRIPT_PATH.parents[1]
RESULTS_DIR = TOOL_ROOT / "results"
OUT_CSV = RESULTS_DIR / "A2_rung_lap_lich_khong_deu.csv"
OUT_META = RESULTS_DIR / "A2_rung_lap_lich_khong_deu_meta.json"
DEFAULT_CKPT = Path(
    r"C:\Users\ADMIN\.gemini\antigravity\brain\e8709b75-c7a5-47e2-aa1f-1bc98836b99c\scratch\ag_2d_ckpt.json"
)

if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

DOI_TUONG_2D: Dict[str, Tuple[str, float]] = {
    "A": ("A", 40.0),
    "B12": ("HOA QUẢ", 40.0),
    "B1": ("ABCDE GYIKL MNOPR", 40.0),
}

PHIEN_BAN_2D: Tuple[str, ...] = ("V42.4", "V42.5")
MUC_VA_2D: Tuple[Tuple[float, float], ...] = ((50.0, 50.0), (50.0, 10.0))

SCHEDULES_2D: Tuple[Tuple[str, Any], ...] = (
    ("fit_timing", None),
    ("lap_lich_khong_deu", None),
    ("TOPP_tran_video", "VIDEO_P95"),
    ("TOPP_v30", 30.0),
    ("TOPP_v20", 20.0),
    ("TOPP_v15", 15.0),
    ("TOPP_v10", 10.0),
    ("TOPP_v5", 5.0),
)

FIELDS_2D: List[str] = [
    "id",
    "chuoi",
    "co_chu_mm",
    "phien_ban",
    "che_do_lap_lich",
    "v_rps",
    "a_rps2",
    "v_tran_giay_mm_s",
    "dt_us_sched",
    "d2_s",
    "so_doan",
    "kiem_2a_fw_so_loi",
    "v_giay_max_mm_s",
    "v_giay_p95_mm_s",
    "v_giay_tb_mm_s",
    "v_video_p95_mm_s",
    "max_dz_but_xuong_mm",
    "max_dxy_but_xuong_mm",
    "so_mau_sim",
    "so_mau_but_xuong",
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
    "chenh_TCP_load_RMS_vs_cu_50_50_mm",
    "chenh_TCP_load_RMS_vs_cu_50_50_pct",
    "chenh_PSD_ev_vs_cu_50_50_pct",
    "chenh_TCP_load_RMS_vs_cu_cung_va_mm",
    "chenh_TCP_load_RMS_vs_cu_cung_va_pct",
    "chenh_PSD_ev_vs_cu_cung_va_pct",
    "dat_nguong_rms10_psd25_vs_50_50",
    "dat_nguong_rms10_psd25_vs_cung_va",
    "cam_bien",
    "nhan_rung",
    "ghi_chu",
]


def _lap_lich_fit_timing(qd: Any, *, v_rps: float, a_rps2: float) -> Tuple[Any, int]:
    """Lập lịch fit_timing gốc bắt đầu từ 0,02 s khớp A2_hybrid300_rung.csv và danh_gia."""
    from tich_hop.dieu_khien import kiem_tra_quy_dao

    kh_last = None
    for dt_s in (0.02, 0.03, 0.04, 0.05, 0.06):
        kh_last = kiem_tra_quy_dao(
            qd,
            v_max_rps=float(v_rps),
            a_max_rps2=float(a_rps2),
            dt_s=float(dt_s),
            che_do_lap_lich="fit_timing",
            bu_truoc=False,
        )
        if kh_last.ok:
            return kh_last, int(round(dt_s * 1_000_000))
    raise RuntimeError(f"fit_timing that bai tren ca 5 muc dt_s: {getattr(kh_last, 'issues', [])}")


def _mo_phong_theo_khoi_2cfg(
    bai_id: str,
    q_sched_rad: Any,
    t_sched: Any,
    pd_sched: Any,
    g_v2: Dict[str, Any],
    lqr_v2: Dict[str, Any],
    *,
    max_chunk_s: float = 60.0,
    pad_s: float = 1.0,
) -> List[Dict[str, Any]]:
    """Mô phỏng bit-identical theo khối <=60 s chỉ cho 2 cấu hình KHONG và LQG_v2_fw_BT."""
    import numpy as np
    from scripts.chay_so_sanh_12_bai import (
        _BoTichLuyChiSo,
        _chia_khoi_theo_thoi_gian,
        _don_mang_khong_dung,
        _mo_phong_co_thu_lai,
    )

    chunks = _chia_khoi_theo_thoi_gian(t_sched, pd_sched, max_chunk_s=max_chunk_s)
    acc_khong = _BoTichLuyChiSo("KHONG", "KHONG", False, 0)
    acc_lqg_bt = _BoTichLuyChiSo("LQG_v2_fw_BT", "LQG", True, 2)

    for c_idx, (i0, i1) in enumerate(chunks):
        t_start_core = float(t_sched[i0])
        if c_idx == 0:
            i_pad = i0
        else:
            t_pad_tgt = max(float(t_sched[0]), t_start_core - pad_s)
            i_pad = max(0, int(np.searchsorted(t_sched, t_pad_tgt, side="left")))

        t_local = t_sched[i_pad : i1 + 1] - float(t_sched[i_pad])
        q_local = q_sched_rad[i_pad : i1 + 1]
        pd_local = pd_sched[i_pad : i1 + 1].copy()
        if i0 > i_pad:
            pd_local[: (i0 - i_pad)] = False
        t_core_rel = t_start_core - float(t_sched[i_pad])

        r_no_bt = _mo_phong_co_thu_lai(
            q_local,
            t_local,
            gains=g_v2,
            lqr_gains=lqr_v2,
            but_xuong=pd_local,
            bu_truoc=False,
            use_tau_lqg=False,
            quantize=True,
            luu_lich_su=True,
            use_c_fast=True,
        )
        _don_mang_khong_dung(r_no_bt)
        entry_k = r_no_bt.pop("KHONG")
        del r_no_bt
        gc.collect()
        acc_khong.cong_them(entry_k, t_core_rel=t_core_rel, skip_first_sample=(c_idx > 0))
        del entry_k
        gc.collect()

        r_bt = _mo_phong_co_thu_lai(
            q_local,
            t_local,
            gains=g_v2,
            lqr_gains=lqr_v2,
            but_xuong=pd_local,
            bu_truoc=True,
            use_tau_lqg=False,
            quantize=True,
            luu_lich_su=True,
            use_c_fast=True,
        )
        _don_mang_khong_dung(r_bt)
        entry_lqg = r_bt.pop("LQG")
        del r_bt
        gc.collect()
        acc_lqg_bt.cong_them(entry_lqg, t_core_rel=t_core_rel, skip_first_sample=(c_idx > 0))
        del entry_lqg
        gc.collect()

    return [acc_khong.ket_xuat_lan_chay(bai_id), acc_lqg_bt.ket_xuat_lan_chay(bai_id)]


def _worker_chuan_bi(
    oid: str,
    ver: str,
    che_do_lap_lich: str,
    v_rps: float,
    a_rps2: float,
    v_giay_max_s: Optional[float],
    out_npz: Path,
) -> None:
    import numpy as np
    from tich_hop.dieu_khien import SCALES_STEP_PER_DEG, _load_giao_dien_modules
    from tich_hop.ghep_chu import tao_quy_dao
    from tich_hop.kiem_move_firmware import kiem_tra_points_firmware
    from tich_hop.lap_lich_khong_deu import (
        MAX_SEGMENTS_TIMER4,
        do_sai_so_but_xuong_theo_s,
        do_toc_do_dau_but_tren_giay,
        do_toc_do_video_nguon,
        lap_ke_hoach_khong_deu,
    )

    chuoi, co_mm = DOI_TUONG_2D[oid]
    qd = tao_quy_dao(chuoi, co_chu_mm=float(co_mm), cfg={"phien_ban_xu_ly_anh": ver, "ti_le_chu_viet": False})
    ver_that = str(qd.meta.get("phien_ban_xu_ly_anh", ""))
    if ver_that != ver:
        raise RuntimeError(f"Sai phien ban {ver_that} != {ver} o {oid}")

    vv = do_toc_do_video_nguon(qd)
    vg_eff = v_giay_max_s
    if che_do_lap_lich == "TOPP_tran_video":
        vg_eff = float(vv["v_video_p95_mm_s"]) if vv["v_video_p95_mm_s"] > 0.0 else None

    if che_do_lap_lich == "fit_timing":
        kh, dt_us_sched = _lap_lich_fit_timing(qd, v_rps=v_rps, a_rps2=a_rps2)
    else:
        kh = lap_ke_hoach_khong_deu(
            qd,
            bat_co=True,
            v_max_rps=float(v_rps),
            a_max_rps2=float(a_rps2),
            dt_s=0.02,
            auto_nang_dt=True,
            max_segments_file=MAX_SEGMENTS_TIMER4,
            v_giay_max_mm_s=vg_eff,
        )
        dt_us_sched = int(kh.dt_us_thuc_te)

    if not kh.ok:
        raise RuntimeError(f"Ke hoach khong dat cho {oid} {ver} {che_do_lap_lich}: {kh.issues}")

    k2a = kiem_tra_points_firmware(kh.points, SCALES_STEP_PER_DEG)
    fw_so_loi = int(k2a.so_loi)
    if fw_so_loi != 0:
        raise RuntimeError(
            f"2a MOVE fail ({fw_so_loi} loi: {k2a.loi_dau_tien}) cho {oid} {ver} {che_do_lap_lich} {v_rps}/{a_rps2}"
        )

    n1, n2, _ = kh.phase_points
    i_d2_start = max(0, int(n1) - 1) if n2 > 0 else 0
    i_d2_end = min(len(kh.points), i_d2_start + int(n2)) if n2 > 0 else len(kh.points)

    pts_d2 = kh.points[i_d2_start:i_d2_end]
    pd_d2 = kh.but_xuong_planned[i_d2_start:i_d2_end]
    dh_thuan = _load_giao_dien_modules()["dh_thuan"]
    z_lim_giay = float(np.max(qd.xyz_mm[qd.but_xuong, 2])) + 1.0 if np.any(qd.but_xuong) else None
    vg = do_toc_do_dau_but_tren_giay(pts_d2, pd_d2, z_max_giay_mm=z_lim_giay, dh_thuan=dh_thuan)
    ss_pd = do_sai_so_but_xuong_theo_s(qd, pts_d2, dh_thuan=dh_thuan)

    t_sched = np.ascontiguousarray(pts_d2[:, 0] - float(pts_d2[0, 0]), dtype=np.float64)
    q_sched_rad = np.ascontiguousarray(np.radians(pts_d2[:, 1:7]), dtype=np.float64)
    pd_sched = np.ascontiguousarray(pd_d2, dtype=bool)

    out_npz.parent.mkdir(parents=True, exist_ok=True)
    np.savez(out_npz, t_sched=t_sched, q_sched_rad=q_sched_rad, pd_sched=pd_sched)
    meta = {
        "id": oid,
        "chuoi": chuoi,
        "co_chu_mm": float(co_mm),
        "phien_ban": ver_that,
        "che_do_lap_lich": che_do_lap_lich,
        "v_rps": float(v_rps),
        "a_rps2": float(a_rps2),
        "v_tran_giay_mm_s": None if vg_eff is None else float(vg_eff),
        "dt_us_sched": int(dt_us_sched),
        "d2_s": float(kh.phase_durations_s[1]),
        "so_doan": int(kh.n_segments),
        "kiem_2a_fw_so_loi": fw_so_loi,
        "v_giay_max_mm_s": round(float(vg["v_giay_max_mm_s"]), 3),
        "v_giay_p95_mm_s": round(float(vg["v_giay_p95_mm_s"]), 3),
        "v_giay_tb_mm_s": round(float(vg["v_giay_tb_mm_s"]), 3),
        "v_video_p95_mm_s": round(float(vv["v_video_p95_mm_s"]), 3),
        "max_dz_but_xuong_mm": round(float(ss_pd["max_dz_but_xuong_mm"]), 5),
        "max_dxy_but_xuong_mm": round(float(ss_pd["max_dxy_but_xuong_mm"]), 5),
    }
    out_npz.with_suffix(".json").write_text(json.dumps(meta, ensure_ascii=False), encoding="utf-8")


def _worker_mo_phong(npz_path: Path, out_json: Path, chunk_s: float = 60.0) -> None:
    import numpy as np
    from tich_hop.lqg.gains import DEFAULT_LQG_V2_HEADER, DEFAULT_LQR_HEADER, doc_he_so, doc_he_so_lqr
    from tich_hop.so_sanh import CAM_BIEN_CHUAN, GHI_CHU_MO_HINH, NHAN_RUNG_ENCODER

    meta = json.loads(npz_path.with_suffix(".json").read_text(encoding="utf-8"))
    with np.load(npz_path) as data:
        t_sched = np.asarray(data["t_sched"], dtype=np.float64)
        q_sched_rad = np.asarray(data["q_sched_rad"], dtype=np.float64)
        pd_sched = np.asarray(data["pd_sched"], dtype=bool)

    g_v2 = doc_he_so(DEFAULT_LQG_V2_HEADER)
    lqr_v2 = doc_he_so_lqr(DEFAULT_LQR_HEADER)

    runs = _mo_phong_theo_khoi_2cfg(
        meta["id"],
        q_sched_rad,
        t_sched,
        pd_sched,
        g_v2,
        lqr_v2,
        max_chunk_s=float(chunk_s),
        pad_s=1.0,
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
                "phien_ban": meta["phien_ban"],
                "che_do_lap_lich": meta["che_do_lap_lich"],
                "v_rps": int(round(meta["v_rps"])),
                "a_rps2": int(round(meta["a_rps2"])),
                "v_tran_giay_mm_s": "" if meta["v_tran_giay_mm_s"] is None else round(float(meta["v_tran_giay_mm_s"]), 3),
                "dt_us_sched": int(meta["dt_us_sched"]),
                "d2_s": round(float(meta["d2_s"]), 4),
                "so_doan": int(meta["so_doan"]),
                "kiem_2a_fw_so_loi": int(meta["kiem_2a_fw_so_loi"]),
                "v_giay_max_mm_s": meta["v_giay_max_mm_s"],
                "v_giay_p95_mm_s": meta["v_giay_p95_mm_s"],
                "v_giay_tb_mm_s": meta["v_giay_tb_mm_s"],
                "v_video_p95_mm_s": meta["v_video_p95_mm_s"],
                "max_dz_but_xuong_mm": meta["max_dz_but_xuong_mm"],
                "max_dxy_but_xuong_mm": meta["max_dxy_but_xuong_mm"],
                "so_mau_sim": int(cs["so_mau"]),
                "so_mau_but_xuong": int(cs["so_mau_but_xuong"]),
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


def _tao_ke_hoach_day_du(doi_tuong_list: Tuple[str, ...]) -> List[Tuple[str, str, str, float, float, Optional[float]]]:
    plan: List[Tuple[str, str, str, float, float, Optional[float]]] = []
    for oid in doi_tuong_list:
        for ver in PHIEN_BAN_2D:
            for v_rps, a_rps2 in MUC_VA_2D:
                for sched, v_cap in SCHEDULES_2D:
                    vg = None if v_cap == "VIDEO_P95" else v_cap
                    plan.append((oid, ver, sched, float(v_rps), float(a_rps2), vg))
    return plan


def _xuat_csv_va_meta(ckpt_cases: Dict[str, List[Dict[str, Any]]], chunk_s: float) -> None:
    from tich_hop.lqg.gains import DEFAULT_LQG_V2_HEADER, DEFAULT_LQR_HEADER
    from tich_hop.so_sanh import CAM_BIEN_CHUAN, GHI_CHU_MO_HINH, NHAN_RUNG_ENCODER

    ordered_tags: List[str] = []
    for oid, ver, sched, vr, ar, _ in _tao_ke_hoach_day_du(("A", "B12", "B1")):
        tag = f"{oid}_{ver}_{sched}_{int(vr)}_{int(ar)}"
        if tag in ckpt_cases:
            ordered_tags.append(tag)
    for tag in ckpt_cases:
        if tag not in ordered_tags:
            ordered_tags.append(tag)

    all_rows: List[Dict[str, Any]] = []
    for tag in ordered_tags:
        for r in ckpt_cases[tag]:
            all_rows.append(dict(r))

    base_50_50: Dict[Tuple[str, str, str], Dict[str, Any]] = {}
    base_cung_va: Dict[Tuple[str, str, int, int, str], Dict[str, Any]] = {}
    for r in all_rows:
        if r["che_do_lap_lich"] == "fit_timing":
            base_cung_va[(r["id"], r["phien_ban"], int(r["v_rps"]), int(r["a_rps2"]), r["cau_hinh"])] = r
            if int(r["v_rps"]) == 50 and int(r["a_rps2"]) == 50:
                base_50_50[(r["id"], r["phien_ban"], r["cau_hinh"])] = r

    for r in all_rows:
        b50 = base_50_50.get((r["id"], r["phien_ban"], r["cau_hinh"]))
        if b50 is not None and b50["TCP_load_RMS_mm"] > 0 and b50["e_v_psd_band_rms_max"] > 0:
            d_mm = float(r["TCP_load_RMS_mm"]) - float(b50["TCP_load_RMS_mm"])
            d_pct = 100.0 * d_mm / float(b50["TCP_load_RMS_mm"])
            p_pct = 100.0 * (float(r["e_v_psd_band_rms_max"]) - float(b50["e_v_psd_band_rms_max"])) / float(
                b50["e_v_psd_band_rms_max"]
            )
            r["chenh_TCP_load_RMS_vs_cu_50_50_mm"] = round(d_mm, 6)
            r["chenh_TCP_load_RMS_vs_cu_50_50_pct"] = round(d_pct, 2)
            r["chenh_PSD_ev_vs_cu_50_50_pct"] = round(p_pct, 2)
            r["dat_nguong_rms10_psd25_vs_50_50"] = bool(d_pct <= 10.0 and p_pct <= 25.0)
        else:
            r["chenh_TCP_load_RMS_vs_cu_50_50_mm"] = ""
            r["chenh_TCP_load_RMS_vs_cu_50_50_pct"] = ""
            r["chenh_PSD_ev_vs_cu_50_50_pct"] = ""
            r["dat_nguong_rms10_psd25_vs_50_50"] = ""

        bc = base_cung_va.get((r["id"], r["phien_ban"], int(r["v_rps"]), int(r["a_rps2"]), r["cau_hinh"]))
        if bc is not None and bc["TCP_load_RMS_mm"] > 0 and bc["e_v_psd_band_rms_max"] > 0:
            d_mm_c = float(r["TCP_load_RMS_mm"]) - float(bc["TCP_load_RMS_mm"])
            d_pct_c = 100.0 * d_mm_c / float(bc["TCP_load_RMS_mm"])
            p_pct_c = 100.0 * (float(r["e_v_psd_band_rms_max"]) - float(bc["e_v_psd_band_rms_max"])) / float(
                bc["e_v_psd_band_rms_max"]
            )
            r["chenh_TCP_load_RMS_vs_cu_cung_va_mm"] = round(d_mm_c, 6)
            r["chenh_TCP_load_RMS_vs_cu_cung_va_pct"] = round(d_pct_c, 2)
            r["chenh_PSD_ev_vs_cu_cung_va_pct"] = round(p_pct_c, 2)
            r["dat_nguong_rms10_psd25_vs_cung_va"] = bool(d_pct_c <= 10.0 and p_pct_c <= 25.0)
        else:
            r["chenh_TCP_load_RMS_vs_cu_cung_va_mm"] = ""
            r["chenh_TCP_load_RMS_vs_cu_cung_va_pct"] = ""
            r["chenh_PSD_ev_vs_cu_cung_va_pct"] = ""
            r["dat_nguong_rms10_psd25_vs_cung_va"] = ""

    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    with OUT_CSV.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS_2D)
        w.writeheader()
        for r in all_rows:
            w.writerow({k: r.get(k, "") for k in FIELDS_2D})

    meta_out = {
        "thoi_diem": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "mo_hinh": GHI_CHU_MO_HINH,
        "cam_bien": CAM_BIEN_CHUAN,
        "nhan_rung": NHAN_RUNG_ENCODER,
        "chunk_s": float(chunk_s),
        "tau_lqg_fw": 0,
        "cau_hinh_mo_phong": ["KHONG", "LQG_v2_fw_BT"],
        "so_ca_da_xong": len(ordered_tags),
        "so_dong": len(all_rows),
        "doi_tuong": DOI_TUONG_2D,
        "phien_ban": list(PHIEN_BAN_2D),
        "muc_va": [[int(v), int(a)] for v, a in MUC_VA_2D],
        "lich_quet": [s for s, _ in SCHEDULES_2D],
        "nguong_chap_nhan_bt": {"TCP_load_RMS_max_pct": 10.0, "PSD_ev_max_pct": 25.0},
        "gains_lqg_v2": str(DEFAULT_LQG_V2_HEADER),
        "gains_lqr_v2": str(DEFAULT_LQR_HEADER),
    }
    OUT_META.write_text(json.dumps(meta_out, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"Da ghi {OUT_CSV} ({len(ordered_tags)} ca / {len(all_rows)} dong) va {OUT_META}", flush=True)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--chunk-s", type=float, default=60.0)
    parser.add_argument("--doi-tuong", type=str, default="A,B12,B1")
    parser.add_argument("--ckpt-path", type=Path, default=DEFAULT_CKPT)
    parser.add_argument("--worker-chuan-bi", nargs=7, default=None)
    parser.add_argument("--worker-mo-phong", nargs=2, default=None)
    args = parser.parse_args()

    if args.worker_chuan_bi is not None:
        oid, ver, sched, vr, ar, vg_raw, out_p = args.worker_chuan_bi
        vg_cap = None if vg_raw in ("NONE", "none", "") else float(vg_raw)
        _worker_chuan_bi(oid, ver, sched, float(vr), float(ar), vg_cap, Path(out_p))
        return 0
    if args.worker_mo_phong is not None:
        npz_p, out_j = args.worker_mo_phong
        _worker_mo_phong(Path(npz_p), Path(out_j), chunk_s=float(args.chunk_s))
        return 0

    doi_tuong_req = tuple(x.strip() for x in args.doi_tuong.split(",") if x.strip())
    for oid in doi_tuong_req:
        if oid not in DOI_TUONG_2D:
            raise ValueError(f"Doi tuong khong hop le: {oid}")

    ckpt_path: Path = args.ckpt_path
    ckpt_cases: Dict[str, List[Dict[str, Any]]] = {}
    if ckpt_path.exists():
        ckpt_cases = json.loads(ckpt_path.read_text(encoding="utf-8")).get("cases", {})
        print(f"Nap checkpoint tu {ckpt_path}: {len(ckpt_cases)} ca da xong", flush=True)

    env = dict(os.environ)
    env.setdefault("OPENBLAS_NUM_THREADS", "1")
    env.setdefault("OMP_NUM_THREADS", "1")
    env.setdefault("MKL_NUM_THREADS", "1")
    env.setdefault("MPLBACKEND", "Agg")
    env["PYTHONDONTWRITEBYTECODE"] = "1"

    plan = _tao_ke_hoach_day_du(doi_tuong_req)
    with tempfile.TemporaryDirectory(prefix="ag_2d_") as tmp:
        tmp_dir = Path(tmp)
        for idx, (oid, ver, sched, v_rps, a_rps2, v_cap) in enumerate(plan, 1):
            tag = f"{oid}_{ver}_{sched}_{int(v_rps)}_{int(a_rps2)}"
            if tag in ckpt_cases:
                print(f"[2d {idx}/{len(plan)}] Bo qua (da co trong ckpt): {tag}", flush=True)
                continue

            vg_str = "NONE" if v_cap is None else str(v_cap)
            npz_p = tmp_dir / f"{tag}.npz"
            out_j = tmp_dir / f"{tag}_sim.json"
            print(f"[2d {idx}/{len(plan)}] Chuan bi {tag} (vg_cap={vg_str})...", flush=True)
            subprocess.run(
                [
                    sys.executable,
                    str(SCRIPT_PATH),
                    "--worker-chuan-bi",
                    oid,
                    ver,
                    sched,
                    str(v_rps),
                    str(a_rps2),
                    vg_str,
                    str(npz_p),
                ],
                check=True,
                env=env,
            )

            print(f"[2d {idx}/{len(plan)}] Mo phong C4/A3 {tag}...", flush=True)
            subprocess.run(
                [
                    sys.executable,
                    str(SCRIPT_PATH),
                    "--chunk-s",
                    str(args.chunk_s),
                    "--worker-mo-phong",
                    str(npz_p),
                    str(out_j),
                ],
                check=True,
                env=env,
            )
            rows = json.loads(out_j.read_text(encoding="utf-8"))
            ckpt_cases[tag] = rows
            ckpt_path.parent.mkdir(parents=True, exist_ok=True)
            ckpt_path.write_text(json.dumps({"cases": ckpt_cases}, ensure_ascii=False), encoding="utf-8")

            k_r = next(r for r in rows if r["cau_hinh"] == "KHONG")
            bt_r = next(r for r in rows if r["cau_hinh"] == "LQG_v2_fw_BT")
            print(
                f"  -> d2={k_r['d2_s']}s, v_p95={k_r['v_giay_p95_mm_s']}mm/s, v_max={k_r['v_giay_max_mm_s']}mm/s, "
                f"|dZ|={k_r['max_dz_but_xuong_mm']}mm, |dXY|={k_r['max_dxy_but_xuong_mm']}mm, "
                f"KHONG_RMS={k_r['TCP_load_RMS_mm']:.6f}(PSD={k_r['e_v_psd_band_rms_max']:.6f}), "
                f"BT_RMS={bt_r['TCP_load_RMS_mm']:.6f}(PSD={bt_r['e_v_psd_band_rms_max']:.6f})",
                flush=True,
            )

            if npz_p.exists():
                npz_p.unlink()
            if npz_p.with_suffix(".json").exists():
                npz_p.with_suffix(".json").unlink()
            if out_j.exists():
                out_j.unlink()

    _xuat_csv_va_meta(ckpt_cases, chunk_s=float(args.chunk_s))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
