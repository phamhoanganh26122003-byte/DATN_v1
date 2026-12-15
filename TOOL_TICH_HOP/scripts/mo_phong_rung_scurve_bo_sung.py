"""Mô phỏng rung C4/A3 bổ sung [CLAUDE 20:41]: trần 3–4 mm/s và S-curve giới hạn giật (Mốc 2d bổ sung).

Đối tượng: `A` (40 mm) và `B12` ("HOA QUẢ", 40 mm), cả `V42.4` & `V42.5`, ở cả `50/50` và `50/10`:
1. Trần tốc độ giấy thấp `v_tran = 3, 4 mm/s` với TOPP (`t_giat_s = None`) -> 16 ca.
2. Biến thể TOPP giới hạn giật S-curve (`t_giat_s` in {0.05, 0.10, 0.20, 0.50} s <=> J/a = 20, 10, 5, 2 s⁻¹)
   kết hợp trần `v_tran` in {5, 10, 15} mm/s -> 96 ca.
Tổng: 112 ca × {KHONG, LQG_v2_fw_BT} = 224 dòng, `chunk_s = 60.0 s`, chỉ encoder (`KHÔNG IMU`),
khóa `"ti_le_chu_viet": False`, đối chiếu trực tiếp với baseline `fit_timing` trong `A2_rung_lap_lich_khong_deu.csv`.

Xuất file MỚI:
- TOOL_TICH_HOP/results/A2_rung_scurve_bo_sung.csv
- TOOL_TICH_HOP/results/A2_rung_scurve_bo_sung_meta.json
"""
from __future__ import annotations

import argparse
import csv
import datetime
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
BASE_CSV = RESULTS_DIR / "A2_rung_lap_lich_khong_deu.csv"
OUT_CSV = RESULTS_DIR / "A2_rung_scurve_bo_sung.csv"
OUT_META = RESULTS_DIR / "A2_rung_scurve_bo_sung_meta.json"
DEFAULT_CKPT = Path(
    r"C:\Users\ADMIN\.gemini\antigravity\brain\e8709b75-c7a5-47e2-aa1f-1bc98836b99c\scratch\ag_2d_scurve_ckpt.json"
)

if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

DOI_TUONG_SC: Dict[str, Tuple[str, float]] = {
    "A": ("A", 40.0),
    "B12": ("HOA QUẢ", 40.0),
}
PHIEN_BAN_SC: Tuple[str, ...] = ("V42.4", "V42.5")
MUC_VA_SC: Tuple[Tuple[float, float], ...] = ((50.0, 50.0), (50.0, 10.0))
T_GIAT_SWEEP_S: Tuple[float, ...] = (0.05, 0.10, 0.20, 0.50)
V_CAP_SC_SWEEP: Tuple[float, ...] = (5.0, 10.0, 15.0)
V_CAP_LOW_SWEEP: Tuple[float, ...] = (4.0, 3.0)

FIELDS_SC: List[str] = [
    "id",
    "chuoi",
    "co_chu_mm",
    "phien_ban",
    "che_do_lap_lich",
    "v_rps",
    "a_rps2",
    "v_tran_giay_mm_s",
    "t_giat_s",
    "j_chia_a_1_per_s",
    "dt_us_sched",
    "d2_s",
    "he_so_nhanh_hon_vs_cung_va",
    "he_so_nhanh_hon_vs_50_50",
    "so_doan",
    "timer4_ok",
    "kiem_2a_fw_so_loi",
    "v_giay_max_mm_s",
    "v_giay_p95_mm_s",
    "v_giay_tb_mm_s",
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
    "e_v_psd_band_rms_max",
    "e_v_psd_band_rms_j1_j6",
    "e_v_psd_peak_hz_at_max",
    "u_RMS_max_rad",
    "xung_bu_per_s_tong",
    "chenh_TCP_load_RMS_vs_cu_cung_va_mm",
    "chenh_TCP_load_RMS_vs_cu_cung_va_pct",
    "chenh_PSD_ev_vs_cu_cung_va_pct",
    "chenh_TCP_load_RMS_vs_cu_50_50_mm",
    "chenh_TCP_load_RMS_vs_cu_50_50_pct",
    "chenh_PSD_ev_vs_cu_50_50_pct",
    "dat_nguong_rms10_psd25_vs_cung_va",
    "dat_nguong_rms10_psd25_vs_50_50",
    "dat_rms10_bo_qua_psd_vs_cung_va",
    "dat_rms10_bo_qua_psd_vs_50_50",
    "cam_bien",
    "nhan_rung",
    "ghi_chu",
]


def _worker_chuan_bi(
    oid: str,
    ver: str,
    che_do: str,
    v_rps: float,
    a_rps2: float,
    v_cap: float,
    t_giat_s: Optional[float],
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
        lap_ke_hoach_khong_deu,
    )

    chuoi, co_mm = DOI_TUONG_SC[oid]
    qd = tao_quy_dao(chuoi, co_chu_mm=float(co_mm), cfg={"phien_ban_xu_ly_anh": ver, "ti_le_chu_viet": False})
    ver_that = str(qd.meta.get("phien_ban_xu_ly_anh", ""))
    if ver_that != ver:
        raise RuntimeError(f"Sai phien ban {ver_that} != {ver} o {oid}")

    kh = lap_ke_hoach_khong_deu(
        qd,
        bat_co=True,
        v_max_rps=float(v_rps),
        a_max_rps2=float(a_rps2),
        dt_s=0.02,
        auto_nang_dt=True,
        max_segments_file=MAX_SEGMENTS_TIMER4,
        v_giay_max_mm_s=float(v_cap),
        t_giat_s=t_giat_s,
    )
    if not kh.ok:
        raise RuntimeError(f"Ke hoach khong dat cho {oid} {ver} {che_do}: {kh.issues}")
    if int(kh.n_segments) > MAX_SEGMENTS_TIMER4:
        raise RuntimeError(f"Vuot timer4 ({kh.n_segments} > {MAX_SEGMENTS_TIMER4}) cho {oid} {ver} {che_do}")

    k2a = kiem_tra_points_firmware(kh.points, SCALES_STEP_PER_DEG)
    fw_so_loi = int(k2a.so_loi)
    if fw_so_loi != 0:
        raise RuntimeError(f"2a MOVE fail ({fw_so_loi} loi: {k2a.loi_dau_tien}) cho {oid} {ver} {che_do}")

    n1, n2, _ = kh.phase_points
    i_d2_start = max(0, int(n1) - 1) if n2 > 0 else 0
    i_d2_end = min(len(kh.points), i_d2_start + int(n2)) if n2 > 0 else len(kh.points)

    pts_d2 = kh.points[i_d2_start:i_d2_end]
    pd_d2 = kh.but_xuong_planned[i_d2_start:i_d2_end]
    dh_thuan = _load_giao_dien_modules()["dh_thuan"]
    z_lim_giay = float(np.max(qd.xyz_mm[qd.but_xuong, 2])) + 1.0 if np.any(qd.but_xuong) else None
    vg = do_toc_do_dau_but_tren_giay(pts_d2, pd_d2, z_max_giay_mm=z_lim_giay, dh_thuan=dh_thuan)
    ss_pd = do_sai_so_but_xuong_theo_s(qd, pts_d2, dh_thuan=dh_thuan)

    if float(ss_pd["max_dz_but_xuong_mm"]) > 0.020 or float(ss_pd["max_dxy_but_xuong_mm"]) > 0.050:
        raise RuntimeError(
            f"Vuot sai so hinh hoc o {oid} {ver} {che_do}: "
            f"dZ={ss_pd['max_dz_but_xuong_mm']:.5f}, dXY={ss_pd['max_dxy_but_xuong_mm']:.5f}"
        )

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
        "che_do_lap_lich": che_do,
        "v_rps": float(v_rps),
        "a_rps2": float(a_rps2),
        "v_tran_giay_mm_s": float(v_cap),
        "t_giat_s": None if t_giat_s is None else float(t_giat_s),
        "j_chia_a_1_per_s": "" if t_giat_s is None else round(1.0 / float(t_giat_s), 3),
        "dt_us_sched": int(kh.dt_us_thuc_te),
        "d2_s": float(kh.phase_durations_s[1]),
        "so_doan": int(kh.n_segments),
        "timer4_ok": bool(kh.n_segments <= MAX_SEGMENTS_TIMER4),
        "kiem_2a_fw_so_loi": fw_so_loi,
        "v_giay_max_mm_s": round(float(vg["v_giay_max_mm_s"]), 3),
        "v_giay_p95_mm_s": round(float(vg["v_giay_p95_mm_s"]), 3),
        "v_giay_tb_mm_s": round(float(vg["v_giay_tb_mm_s"]), 3),
        "max_dz_but_xuong_mm": round(float(ss_pd["max_dz_but_xuong_mm"]), 5),
        "max_dxy_but_xuong_mm": round(float(ss_pd["max_dxy_but_xuong_mm"]), 5),
    }
    out_npz.with_suffix(".json").write_text(json.dumps(meta, ensure_ascii=False), encoding="utf-8")


def _worker_mo_phong(npz_path: Path, out_json: Path, chunk_s: float = 60.0) -> None:
    import numpy as np
    from scripts.mo_phong_rung_lap_lich_khong_deu import _mo_phong_theo_khoi_2cfg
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
                "v_tran_giay_mm_s": meta["v_tran_giay_mm_s"],
                "t_giat_s": "" if meta["t_giat_s"] is None else meta["t_giat_s"],
                "j_chia_a_1_per_s": meta["j_chia_a_1_per_s"],
                "dt_us_sched": int(meta["dt_us_sched"]),
                "d2_s": round(float(meta["d2_s"]), 4),
                "so_doan": int(meta["so_doan"]),
                "timer4_ok": bool(meta["timer4_ok"]),
                "kiem_2a_fw_so_loi": int(meta["kiem_2a_fw_so_loi"]),
                "v_giay_max_mm_s": meta["v_giay_max_mm_s"],
                "v_giay_p95_mm_s": meta["v_giay_p95_mm_s"],
                "v_giay_tb_mm_s": meta["v_giay_tb_mm_s"],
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


def _tao_ke_hoach_bo_sung(
    doi_tuong_list: Tuple[str, ...],
) -> List[Tuple[str, str, str, float, float, float, Optional[float], str]]:
    plan: List[Tuple[str, str, str, float, float, float, Optional[float], str]] = []
    for oid in doi_tuong_list:
        for ver in PHIEN_BAN_SC:
            for vr, ar in MUC_VA_SC:
                for v_cap in V_CAP_LOW_SWEEP:
                    che_do = f"TOPP_v{int(v_cap)}"
                    tag = f"{oid}_{ver}_{che_do}_{int(vr)}_{int(ar)}"
                    plan.append((oid, ver, che_do, float(vr), float(ar), float(v_cap), None, tag))
                for tj in T_GIAT_SWEEP_S:
                    for v_cap in V_CAP_SC_SWEEP:
                        che_do = f"TOPP_SC_Tj{int(round(tj * 1000)):03d}_v{int(v_cap)}"
                        tag = f"{oid}_{ver}_{che_do}_{int(vr)}_{int(ar)}"
                        plan.append((oid, ver, che_do, float(vr), float(ar), float(v_cap), float(tj), tag))
    return plan


def _tai_baseline_fit_timing() -> Tuple[Dict[Tuple[str, str, int, int, str], Dict[str, float]], Dict[Tuple[str, str, str], Dict[str, float]]]:
    base_cung_va: Dict[Tuple[str, str, int, int, str], Dict[str, float]] = {}
    base_50_50: Dict[Tuple[str, str, str], Dict[str, float]] = {}
    with BASE_CSV.open("r", encoding="utf-8-sig", newline="") as f:
        for r in csv.DictReader(f):
            if r["che_do_lap_lich"] != "fit_timing":
                continue
            item = {
                "d2_s": float(r["d2_s"]),
                "TCP_load_RMS_mm": float(r["TCP_load_RMS_mm"]),
                "e_v_psd_band_rms_max": float(r["e_v_psd_band_rms_max"]),
            }
            vr, ar = int(r["v_rps"]), int(r["a_rps2"])
            base_cung_va[(r["id"], r["phien_ban"], vr, ar, r["cau_hinh"])] = item
            if vr == 50 and ar == 50:
                base_50_50[(r["id"], r["phien_ban"], r["cau_hinh"])] = item
    return base_cung_va, base_50_50


def _xuat_csv_va_meta(ckpt_cases: Dict[str, List[Dict[str, Any]]], chunk_s: float) -> None:
    from tich_hop.lqg.gains import DEFAULT_LQG_V2_HEADER, DEFAULT_LQR_HEADER
    from tich_hop.so_sanh import CAM_BIEN_CHUAN, GHI_CHU_MO_HINH, NHAN_RUNG_ENCODER

    base_cung_va, base_50_50 = _tai_baseline_fit_timing()
    ordered_tags = [x[7] for x in _tao_ke_hoach_bo_sung(("A", "B12")) if x[7] in ckpt_cases]
    for tag in ckpt_cases:
        if tag not in ordered_tags:
            ordered_tags.append(tag)

    all_rows: List[Dict[str, Any]] = []
    for tag in ordered_tags:
        for r in ckpt_cases[tag]:
            row = dict(r)
            bc = base_cung_va[(row["id"], row["phien_ban"], int(row["v_rps"]), int(row["a_rps2"]), row["cau_hinh"])]
            b50 = base_50_50[(row["id"], row["phien_ban"], row["cau_hinh"])]

            row["he_so_nhanh_hon_vs_cung_va"] = round(bc["d2_s"] / max(float(row["d2_s"]), 1e-6), 2)
            row["he_so_nhanh_hon_vs_50_50"] = round(b50["d2_s"] / max(float(row["d2_s"]), 1e-6), 2)

            d_c = float(row["TCP_load_RMS_mm"]) - bc["TCP_load_RMS_mm"]
            dp_c = 100.0 * d_c / bc["TCP_load_RMS_mm"]
            pp_c = 100.0 * (float(row["e_v_psd_band_rms_max"]) - bc["e_v_psd_band_rms_max"]) / bc["e_v_psd_band_rms_max"]
            row["chenh_TCP_load_RMS_vs_cu_cung_va_mm"] = round(d_c, 6)
            row["chenh_TCP_load_RMS_vs_cu_cung_va_pct"] = round(dp_c, 2)
            row["chenh_PSD_ev_vs_cu_cung_va_pct"] = round(pp_c, 2)
            row["dat_nguong_rms10_psd25_vs_cung_va"] = bool(dp_c <= 10.0 and pp_c <= 25.0)
            row["dat_rms10_bo_qua_psd_vs_cung_va"] = bool(dp_c <= 10.0)

            d_50 = float(row["TCP_load_RMS_mm"]) - b50["TCP_load_RMS_mm"]
            dp_50 = 100.0 * d_50 / b50["TCP_load_RMS_mm"]
            pp_50 = 100.0 * (float(row["e_v_psd_band_rms_max"]) - b50["e_v_psd_band_rms_max"]) / b50["e_v_psd_band_rms_max"]
            row["chenh_TCP_load_RMS_vs_cu_50_50_mm"] = round(d_50, 6)
            row["chenh_TCP_load_RMS_vs_cu_50_50_pct"] = round(dp_50, 2)
            row["chenh_PSD_ev_vs_cu_50_50_pct"] = round(pp_50, 2)
            row["dat_nguong_rms10_psd25_vs_50_50"] = bool(dp_50 <= 10.0 and pp_50 <= 25.0)
            row["dat_rms10_bo_qua_psd_vs_50_50"] = bool(dp_50 <= 10.0)
            all_rows.append(row)

    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    with OUT_CSV.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS_SC)
        w.writeheader()
        for r in all_rows:
            w.writerow({k: r.get(k, "") for k in FIELDS_SC})

    meta_out = {
        "thoi_diem": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "mo_hinh": GHI_CHU_MO_HINH,
        "cam_bien": CAM_BIEN_CHUAN,
        "nhan_rung": NHAN_RUNG_ENCODER,
        "chunk_s": float(chunk_s),
        "tau_lqg_fw": 0,
        "baseline_csv": str(BASE_CSV),
        "so_ca_da_xong": len(ordered_tags),
        "so_dong": len(all_rows),
        "doi_tuong": DOI_TUONG_SC,
        "phien_ban": list(PHIEN_BAN_SC),
        "t_giat_s_sweep": list(T_GIAT_SWEEP_S),
        "v_cap_sc_sweep": list(V_CAP_SC_SWEEP),
        "v_cap_low_sweep": list(V_CAP_LOW_SWEEP),
        "gains_lqg_v2": str(DEFAULT_LQG_V2_HEADER),
        "gains_lqr_v2": str(DEFAULT_LQR_HEADER),
    }
    OUT_META.write_text(json.dumps(meta_out, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"Da ghi {OUT_CSV} ({len(ordered_tags)} ca / {len(all_rows)} dong) va {OUT_META}", flush=True)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--chunk-s", type=float, default=60.0)
    parser.add_argument("--doi-tuong", type=str, default="A,B12")
    parser.add_argument("--ckpt-path", type=Path, default=DEFAULT_CKPT)
    parser.add_argument("--worker-chuan-bi", nargs=8, default=None)
    parser.add_argument("--worker-mo-phong", nargs=2, default=None)
    args = parser.parse_args()

    if args.worker_chuan_bi is not None:
        oid, ver, che_do, vr, ar, v_cap_s, tj_raw, out_p = args.worker_chuan_bi
        tj_val = None if tj_raw in ("NONE", "none", "") else float(tj_raw)
        _worker_chuan_bi(oid, ver, che_do, float(vr), float(ar), float(v_cap_s), tj_val, Path(out_p))
        return 0
    if args.worker_mo_phong is not None:
        npz_p, out_j = args.worker_mo_phong
        _worker_mo_phong(Path(npz_p), Path(out_j), chunk_s=float(args.chunk_s))
        return 0

    doi_tuong_req = tuple(x.strip() for x in args.doi_tuong.split(",") if x.strip())
    for oid in doi_tuong_req:
        if oid not in DOI_TUONG_SC:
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

    plan = _tao_ke_hoach_bo_sung(doi_tuong_req)
    with tempfile.TemporaryDirectory(prefix="ag_2d_sc_") as tmp:
        tmp_dir = Path(tmp)
        for idx, (oid, ver, che_do, vr, ar, v_cap, tj, tag) in enumerate(plan, 1):
            if tag in ckpt_cases:
                print(f"[2d_sc {idx}/{len(plan)}] Bo qua (da co trong ckpt): {tag}", flush=True)
                continue
            tj_str = "NONE" if tj is None else str(tj)
            npz_p = tmp_dir / f"{tag}.npz"
            out_j = tmp_dir / f"{tag}_sim.json"
            print(f"[2d_sc {idx}/{len(plan)}] Chuan bi {tag}...", flush=True)
            subprocess.run(
                [
                    sys.executable,
                    str(SCRIPT_PATH),
                    "--worker-chuan-bi",
                    oid,
                    ver,
                    che_do,
                    str(vr),
                    str(ar),
                    str(v_cap),
                    tj_str,
                    str(npz_p),
                ],
                check=True,
                env=env,
            )
            print(f"[2d_sc {idx}/{len(plan)}] Mo phong C4/A3 {tag}...", flush=True)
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

            bt_r = next(r for r in rows if r["cau_hinh"] == "LQG_v2_fw_BT")
            print(
                f"  -> d2={bt_r['d2_s']}s, v_p95={bt_r['v_giay_p95_mm_s']}, "
                f"|dZ|={bt_r['max_dz_but_xuong_mm']}, |dXY|={bt_r['max_dxy_but_xuong_mm']}, "
                f"BT_RMS={bt_r['TCP_load_RMS_mm']:.6f}, PSD={bt_r['e_v_psd_band_rms_max']:.6f}",
                flush=True,
            )
            for p_tmp in (npz_p, npz_p.with_suffix(".json"), out_j):
                if p_tmp.exists():
                    p_tmp.unlink()

    _xuat_csv_va_meta(ckpt_cases, chunk_s=float(args.chunk_s))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
