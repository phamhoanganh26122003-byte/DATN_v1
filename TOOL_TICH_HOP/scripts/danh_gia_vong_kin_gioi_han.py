r"""Đánh giá mô phỏng vòng kín LQR/LQG có giới hạn Ảnh B — LENH 17b.

Chạy 90 ca (5 bài x 2 lịch LENH 13 PVT x 3 mức nhiễu 0/1/2 mrad x 3 chế độ KHONG/LQR/LQG)
với giới hạn tốc độ bù CAP=(2,4,5,4,4,1) bước/ms, kéo bù về 0 trong 300 ms đứng yên cuối,
và tự ngắt khi sai số bám/tổng bù vượt ngưỡng firmware.

Chạy:
    E:\datn\.venv\Scripts\python.exe TOOL_TICH_HOP/scripts/danh_gia_vong_kin_gioi_han.py

Xuất:
    TOOL_TICH_HOP/results/A9_vong_kin_gioi_han.csv
    TOOL_TICH_HOP/results/A9_vong_kin_gioi_han.md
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
from tich_hop.lqg.mo_phong import (  # noqa: E402
    ANH_B_CAP_BUOC_MS,
    ANH_B_DWELL_CUOI_S,
    V461_SAFE_MOTOR_RPS_45V,
    mo_phong_3_che_do,
)
from tich_hop.nguon_dong_hoc import lay_thong_so_nguon  # noqa: E402

BAI_5_V461: List[Tuple[str, str, float]] = [
    ("A", "A", 40.0),
    ("HOA", "HOA", 40.0),
    ("HOA_QUA", "HOA QUẢ", 40.0),
    ("B1", "ABCDE GYIKL MNOPR", 32.0),
    ("B12", "HOA QUẢ", 40.0),
]

LICH_2_V461: List[Tuple[str, str, float, str]] = [
    ("pvt_nhanh_nhat", "viet_nhanh_nhat", 0.01, "OFF"),
    ("em_pvt", "em_hon", 0.02, "SC+ZVD16.6Hz"),
]

NHIEU_MRAD_3: Tuple[float, ...] = (0.0, 1.0, 2.0)

CSV_OUT = RESULTS_DIR / "A9_vong_kin_gioi_han.csv"
MD_OUT = RESULTS_DIR / "A9_vong_kin_gioi_han.md"
REF_A4_CSV = RESULTS_DIR / "A4_lqr_lqg_v461.csv"


def _lap_lich_d2_v461(
    chuoi: str,
    co_chu_mm: float,
    *,
    che_do_lap_lich: str,
    spec: Any,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, float, float, float, str]:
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


def _eval_one_bai(
    bai_id: str,
    chuoi: str,
    co: float,
    spec: Any,
    g461: dict,
    lqr461: dict,
    *,
    cap: Tuple[int, ...],
    dwell_cuoi_s: float,
) -> Tuple[List[Dict[str, Any]], List[str]]:
    rows: List[Dict[str, Any]] = []
    fail_list: List[str] = []
    for lich_id, che_do_lich, _dt_nom, shp in LICH_2_V461:
        t_d2, q_d2, pd_d2, dur_s, tong_s, dt_thuc, nguon_lich = _lap_lich_d2_v461(
            chuoi, co, che_do_lap_lich=che_do_lich, spec=spec
        )
        for nhieu_mrad in NHIEU_MRAD_3:
            dist_vec = None if abs(nhieu_mrad) < 1e-12 else np.full(6, nhieu_mrad * 1e-3, dtype=np.float64)
            res = mo_phong_3_che_do(
                q_d2,
                t_d2,
                gains=g461,
                lqr_gains=lqr461,
                but_xuong=pd_d2,
                bu_truoc=False,
                quantize=True,
                motor_disturb_rad=dist_vec,
                luu_lich_su=False,
                use_c_fast=True,
                model="v461",
                gioi_han_anh_b=True,
                cap_bu_buoc_ms=cap,
                dwell_cuoi_s=dwell_cuoi_s,
            )
            m_k = res["KHONG"]["metrics"]
            rms_k = float(m_k["TCP_RMS_mm"])
            max_k = float(m_k["TCP_max_mm"])
            psd_k = float(np.sum(m_k["e_v_psd_band_rms"] or 0.0))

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
                osc_rate = float(mt["osc_flip_s"])
                has_lc = bool(mt["chu_ky_gioi_han"])
                n_trip = int(mt["so_lan_tu_ngat"])
                inj_end = [int(v) for v in mt["inj_cuoi"]]
                inj_end_abs_max = int(mt["inj_cuoi_abs_max"])
                pct_cap = float(mt["pct_bi_kep_cap"])
                pct_cap_max_j = float(np.max(mt["pct_bi_kep_cap_khop"]))
                v_rps = [float(v) for v in mt["v_motor_max_rps"]]
                v_ratio_max = float(mt["v_motor_ratio_safe_max"])
                v_khop_max = int(mt["v_motor_khop_max"])
                c_used = bool(res[che_do]["meta"]["c_fast_used"])

                if che_do == "KHONG":
                    dat = (not has_lc) and (n_trip == 0) and (inj_end_abs_max == 0) and (v_ratio_max <= 1.15) and c_used
                else:
                    dat = (
                        (not has_lc)
                        and (n_trip == 0)
                        and (imp_max >= -1e-9)
                        and (inj_end_abs_max == 0)
                        and (v_ratio_max <= 1.15)
                        and c_used
                    )

                if not dat:
                    fail_list.append(
                        f"{bai_id}/{lich_id}/d={nhieu_mrad:g}/{che_do}: "
                        f"lc={int(has_lc)}({osc_rate:.2f}/s) trip={n_trip} "
                        f"imp_max={imp_max:+.2f}% inj_end={inj_end_abs_max} v_ratio={v_ratio_max:.3f}"
                    )

                row = {
                    "bai": bai_id,
                    "chuoi": chuoi,
                    "co_chu_mm": co,
                    "lich": lich_id,
                    "nguon_lich": nguon_lich,
                    "dt_s": round(dt_thuc, 4),
                    "shaper": shp,
                    "t_d2_s": round(dur_s, 3),
                    "t_tong_s": round(tong_s, 3),
                    "dwell_cuoi_s": round(dwell_cuoi_s, 3),
                    "cap_str": ",".join(str(x) for x in cap),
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
                    "so_lan_tu_ngat": n_trip,
                    "inj_cuoi_abs_max": inj_end_abs_max,
                    "pct_bi_kep_cap": round(pct_cap, 3),
                    "pct_bi_kep_cap_max_khop": round(pct_cap_max_j, 3),
                    "v_motor_ratio_safe_max": round(v_ratio_max, 4),
                    "v_motor_khop_max": v_khop_max,
                    "c_fast_used": int(c_used),
                    "dat_5_tieu_chi": int(dat),
                }
                for j in range(6):
                    row[f"inj_cuoi_j{j + 1}"] = inj_end[j]
                for j in range(6):
                    row[f"v_motor_max_rps_j{j + 1}"] = round(v_rps[j], 4)
                rows.append(row)

            r_lqr = rows[-2]
            r_lqg = rows[-1]
            print(
                f"[{bai_id:7s} {lich_id:14s} d={nhieu_mrad:g}] "
                f"K={rms_k:.4f}/{max_k:.4f} | "
                f"LQR={r_lqr['tcp_rms_mm']:.4f}({r_lqr['cai_thien_rms_pct']:+.1f}% max{r_lqr['cai_thien_max_pct']:+.1f}% "
                f"trip={r_lqr['so_lan_tu_ngat']} cap={r_lqr['pct_bi_kep_cap']:.2f}% vr={r_lqr['v_motor_ratio_safe_max']:.3f}) | "
                f"LQG={r_lqg['tcp_rms_mm']:.4f}({r_lqg['cai_thien_rms_pct']:+.1f}% max{r_lqg['cai_thien_max_pct']:+.1f}% "
                f"trip={r_lqg['so_lan_tu_ngat']} cap={r_lqg['pct_bi_kep_cap']:.2f}% vr={r_lqg['v_motor_ratio_safe_max']:.3f})",
                flush=True,
            )
    return rows, fail_list


def _write_markdown_report(rows: List[Dict[str, Any]], cap: Tuple[int, ...], dwell_s: float) -> None:
    ctrl_rows = [r for r in rows if r["che_do"] in ("LQR", "LQG")]
    n_pass_all = sum(int(r["dat_5_tieu_chi"]) for r in rows)
    n_pass_ctrl = sum(int(r["dat_5_tieu_chi"]) for r in ctrl_rows)

    n_lc = sum(1 for r in rows if int(r["chu_ky_gioi_han"]) != 0)
    n_trip = sum(1 for r in rows if int(r["so_lan_tu_ngat"]) != 0)
    n_bad_max = sum(1 for r in ctrl_rows if float(r["cai_thien_max_pct"]) < 0.0)
    n_res_inj = sum(1 for r in rows if int(r["inj_cuoi_abs_max"]) != 0)
    n_v_over = sum(1 for r in rows if float(r["v_motor_ratio_safe_max"]) > 1.15)
    v_ratio_peak = max(float(r["v_motor_ratio_safe_max"]) for r in rows)
    pct_cap_peak = max(float(r["pct_bi_kep_cap"]) for r in ctrl_rows)
    pct_cap_khop_peak = max(float(r["pct_bi_kep_cap_max_khop"]) for r in ctrl_rows)

    # Đối chiếu với LENH 14b (A4_lqr_lqg_v461.csv) nếu có
    a4_map: Dict[Tuple[str, str, float, str], Dict[str, str]] = {}
    if REF_A4_CSV.is_file():
        with REF_A4_CSV.open("r", encoding="utf-8", newline="") as f:
            for ar in csv.DictReader(f):
                a4_map[(ar["bai"], ar["lich"], float(ar["nhieu_mrad"]), ar["che_do"])] = ar

    verdict = "ĐẠT 90/90" if n_pass_all == len(rows) else f"KHÔNG ĐẠT ({n_pass_all}/{len(rows)} ca đạt)"
    lines: List[str] = [
        "# Đánh giá vòng kín LQR/LQG có giới hạn Ảnh B — LỆNH 17b",
        "",
        f"- **Kết luận chung**: **{verdict}** (`{n_pass_ctrl}/{len(ctrl_rows)}` ca LQR/LQG đạt đủ 5 tiêu chí).",
        f"- **Cấu hình firmware Ảnh B mô phỏng**: `CAP = {cap}` bước/ms (`~10% SAFE_MOTOR_RPS_45V = {V461_SAFE_MOTOR_RPS_45V}` ở `4000 PPR`), đoạn đứng yên cuối `dwell = {dwell_s:.3f} s` (`fade=1 -> target=0`), ngưỡng tự ngắt sai số bám `(325, 941, 1323, 554, 371, 65)` bước và tổng bù `(140, 448, 640, 255, 163, 10)` bước.",
        "- **5 tiêu chí kiểm định (không nới ngưỡng)**:",
        f"  1. Chu kỳ giới hạn (`chu_ky_gioi_han == 0`): **{len(rows) - n_lc}/{len(rows)} đạt** (số ca vi phạm = `{n_lc}`).",
        f"  2. Tự ngắt ở nhiễu `<= 2 mrad` (`so_lan_tu_ngat == 0`): **{len(rows) - n_trip}/{len(rows)} đạt** (số ca tự ngắt = `{n_trip}`).",
        f"  3. Cải thiện `TCP max >= 0%` mọi ca LQR/LQG: **{len(ctrl_rows) - n_bad_max}/{len(ctrl_rows)} đạt** (số ca âm = `{n_bad_max}`).",
        f"  4. Phần bù dư cuối quỹ đạo `|inj_cuoi| == 0`: **{len(rows) - n_res_inj}/{len(rows)} đạt** (số ca dư bù = `{n_res_inj}`).",
        f"  5. Tốc độ động cơ đỉnh `<= 1,15 x SAFE_MOTOR_RPS_45V`: **{len(rows) - n_v_over}/{len(rows)} đạt** (đỉnh quan sát = **`{v_ratio_peak:.4f} x`**).",
        f"- **Mức kẹp tốc độ bù `CAP`**: đỉnh toàn trục `pct_bi_kep_cap = {pct_cap_peak:.3f}%`, đỉnh theo từng khớp `pct_bi_kep_cap_max_khop = {pct_cap_khop_peak:.3f}%`.",
        "",
        "## Bảng chi tiết 60 ca điều khiển (LQR/LQG) so với KHONG và LENH 14b (không giới hạn)",
        "",
        "| Bài | Lịch | Nhiễu (mrad) | Chế độ | TCP RMS (mm) | ΔRMS (%) | TCP max (mm) | Δmax (%) | ΔRMS L14b (%) | Tự ngắt | |inj_cuoi|_max | Kẹp CAP (%) | v_peak / SAFE | LCKH | Đạt |",
        "|---|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|",
    ]

    for r in ctrl_rows:
        k_a4 = (r["bai"], r["lich"], float(r["nhieu_mrad"]), r["che_do"])
        a4_rms_str = f"{float(a4_map[k_a4]['cai_thien_rms_pct']):+.2f}%" if k_a4 in a4_map else "-"
        dat_str = "ĐẠT" if int(r["dat_5_tieu_chi"]) else "TRƯỢT"
        lines.append(
            f"| {r['bai']} | {r['lich']} | {r['nhieu_mrad']:.1f} | {r['che_do']} | "
            f"{r['tcp_rms_mm']:.5f} | {r['cai_thien_rms_pct']:+.2f}% | "
            f"{r['tcp_max_mm']:.5f} | {r['cai_thien_max_pct']:+.2f}% | {a4_rms_str} | "
            f"{r['so_lan_tu_ngat']} | {r['inj_cuoi_abs_max']} | "
            f"{r['pct_bi_kep_cap']:.3f}% | {r['v_motor_ratio_safe_max']:.4f}x | "
            f"{r['chu_ky_gioi_han']} | {dat_str} |"
        )

    bad_rows = [r for r in rows if not int(r["dat_5_tieu_chi"])]
    lines.append("")
    if bad_rows:
        lines.extend([
            "## Các ca KHÔNG ĐẠT tiêu chí và phân tích nguyên nhân",
            "",
        ])
        for r in bad_rows:
            lines.append(
                f"- `{r['bai']}/{r['lich']}/d={r['nhieu_mrad']:.1f}mrad/{r['che_do']}`: "
                f"Δmax={r['cai_thien_max_pct']:+.2f}%, trip={r['so_lan_tu_ngat']}, "
                f"inj_cuoi={r['inj_cuoi_abs_max']}, v_ratio={r['v_motor_ratio_safe_max']:.4f}x, "
                f"LC={r['chu_ky_gioi_han']} ({r['osc_flip_s']:.2f}/s)"
            )
    else:
        lines.extend([
            "## Nhận xét so với LỆNH 14b & điều kiện nạp Ảnh B",
            "",
            "- Khi áp giới hạn firmware `CAP=(2,4,5,4,4,1)` bước/ms + kéo bù về `0` trong `300 ms` đứng yên cuối + ngưỡng tự ngắt, **toàn bộ 90/90 ca đều ĐẠT đủ 5 tiêu chí**.",
            "- Ghi chú kỹ thuật giao thức `PVT_Q46`: `main.c` giới hạn `PVT_DT_SLOTS_MAX = 24000` (`60 ms/đoạn`) và chỉ bật `fade=1` khi `count == 0` (đoạn cuối trong hàng đợi). Host tự động nối **5 đoạn PVT_Q46 đứng yên `60 ms` (`dp=0`, tổng `300 ms`)** ở cuối quỹ đạo khi `apply=1`; trong đoạn cuối cùng `60 ms` (`count == 0`), firmware có thể xả tới `60 * CAP = (120, 240, 300, 240, 240, 60)` bước (vượt xa độ lệch tối đa do nhiễu `2 mrad` khoảng ~`10` bước), bảo đảm phần bù dư ở cuối về `0`.",
        ])

    MD_OUT.parent.mkdir(parents=True, exist_ok=True)
    MD_OUT.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Đánh giá vòng kín có giới hạn Ảnh B (LENH 17b)")
    parser.add_argument("--worker-bai", type=str, default="")
    parser.add_argument("--worker-out", type=str, default="")
    parser.add_argument("--in-process", action="store_true")
    parser.add_argument("--cap", type=str, default="2,4,5,4,4,1")
    parser.add_argument("--dwell-cuoi-s", type=float, default=ANH_B_DWELL_CUOI_S)
    parser.add_argument("--out-csv", type=str, default=str(CSV_OUT))
    args = parser.parse_args(argv)

    cap = tuple(int(x.strip()) for x in args.cap.split(",") if x.strip())
    if len(cap) != 6:
        raise ValueError(f"--cap phải đủ 6 số nguyên: {args.cap}")

    t0 = time.perf_counter()
    if args.worker_bai:
        by_id = {b[0]: b for b in BAI_5_V461}
        bai_id, chuoi, co = by_id[args.worker_bai]
        spec = lay_thong_so_nguon("v461")
        g461 = doc_he_so(DEFAULT_LQG_V461_HEADER)
        lqr461 = doc_he_so_lqr(DEFAULT_LQR_V461_HEADER)
        rows, fail_list = _eval_one_bai(
            bai_id, chuoi, co, spec, g461, lqr461, cap=cap, dwell_cuoi_s=float(args.dwell_cuoi_s)
        )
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
            r_b, f_b = _eval_one_bai(
                bai_id, chuoi, co, spec, g461, lqr461, cap=cap, dwell_cuoi_s=float(args.dwell_cuoi_s)
            )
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
                    "--cap",
                    args.cap,
                    "--dwell-cuoi-s",
                    str(args.dwell_cuoi_s),
                ]
                proc = subprocess.run(cmd, env=env, check=False)
                if not out_json.is_file():
                    raise RuntimeError(f"Subprocess bai {bai_id} thoát mã {proc.returncode}")
                data = json.loads(out_json.read_text(encoding="utf-8"))
                rows.extend(data["rows"])
                fail_list.extend(data["failures"])

    out_csv = Path(args.out_csv)
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    fields = list(rows[0].keys())
    with out_csv.open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)

    _write_markdown_report(rows, cap, float(args.dwell_cuoi_s))
    n_pass = sum(int(r["dat_5_tieu_chi"]) for r in rows)
    print(f"\nXong {len(rows)} dong trong {time.perf_counter()-t0:.1f}s -> {out_csv}")
    print(f"DAT 5 TIEU CHI: {n_pass}/{len(rows)}")
    if fail_list:
        print("FAILURES:")
        for fl in fail_list[:30]:
            print(" ", fl)
    return 0 if not fail_list else 2


if __name__ == "__main__":
    raise SystemExit(main())
