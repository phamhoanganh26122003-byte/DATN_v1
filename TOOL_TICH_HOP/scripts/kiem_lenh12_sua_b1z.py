"""Kiểm chứng LENH 12: đối chiếu TRƯỚC vs SAU sửa B1 Z <= 1,60 mm cho 34 ký tự C6 + 5 dấu thanh + 15 bài.

Ghi bảng kết quả đầy đủ tại `TOOL_TICH_HOP/results/A3_sua_b1z.csv`.
"""
from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")

import csv
import gc
from pathlib import Path
import sys
import time
from typing import Any, Dict, List, Tuple

import numpy as np

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from scripts.kiem_lenh09c_cung_s_va_b1 import CASES  # noqa: E402
from tich_hop.dieu_khien import (  # noqa: E402
    _kiem_tra_oracle_c_move,
    _load_giao_dien_modules,
    kiem_tra_quy_dao,
    tao_quy_dao_kem_hien_thi,
)
from tich_hop.ghep_chu import _load_xu_ly_anh_modules  # noqa: E402
from tich_hop.kiem_move_firmware import kiem_tra_points_firmware  # noqa: E402
from tich_hop.lap_lich_khong_deu import do_sai_so_but_xuong_theo_s  # noqa: E402
from tich_hop.ti_le_chu_viet import lay_dau_thanh_chuan, lay_ky_tu_chuan, tao_quy_dao_dau_thanh_doc_lap  # noqa: E402
from tich_hop.xuat_excel import _measure_c6_raw_glyph, _measure_scaled_b1  # noqa: E402


CHARS_34_C6: List[str] = [
    "A", "Ă", "Â", "B", "C", "D", "Đ", "E", "Ê", "G", "H", "I", "K", "L",
    "M", "N", "O", "Ô", "Ơ", "P", "Q", "R", "S", "T", "U", "Ư", "V", "X",
    "Y", "Á", "À", "Ả", "Ã", "Ạ",
]
TONES_5: List[str] = ["DAU_HOI", "DAU_HUYEN", "DAU_NANG", "DAU_NGA", "DAU_SAC"]


def _load_before_15() -> Dict[str, Dict[str, str]]:
    p = TOOL_ROOT / "results" / "A3_kiem_lenh09c_cung_s.csv"
    out: Dict[str, Dict[str, str]] = {}
    if p.is_file():
        with p.open("r", encoding="utf-8-sig", newline="") as fh:
            for row in csv.DictReader(fh):
                out[str(row["bai_id"])] = row
    return out


def _load_before_fast() -> Dict[str, Dict[str, str]]:
    p = TOOL_ROOT / "results" / "A2_viet_nhanh_nhat.csv"
    out: Dict[str, Dict[str, str]] = {}
    if p.is_file():
        with p.open("r", encoding="utf-8-sig", newline="") as fh:
            for row in csv.DictReader(fh):
                if row.get("ung_vien") == "TOPP_dt10_max":
                    out[str(row["bai_id"])] = row
    return out


def _load_before_c6() -> Dict[str, Dict[str, str]]:
    p = TOOL_ROOT / "ket_qua" / "C6_K34_truoc_sau.csv"
    out: Dict[str, Dict[str, str]] = {}
    if p.is_file():
        with p.open("r", encoding="utf-8-sig", newline="") as fh:
            for row in csv.DictReader(fh):
                out[str(row["ky_tu"])] = row
    return out


def _check_fw_and_s(qd, kh, dh) -> Tuple[int, int, float, float, bool]:
    fw_py = kiem_tra_points_firmware(
        kh.points, kh.scales, step_limit_hz=kh.max_rate, accel_limit_hz_s=kh.max_accel
    )
    oc = _kiem_tra_oracle_c_move(kh.points, kh.segments)
    n1, n2, _ = kh.phase_points
    i0 = max(0, int(n1) - 1) if int(n2) > 0 else 0
    pts_d2 = kh.points_goc[i0 : i0 + int(n2)]
    ms = do_sai_so_but_xuong_theo_s(qd, pts_d2, dh_thuan=dh)
    dz_s = float(ms["max_dz_but_xuong_mm"])
    dxy_s = float(ms["max_dxy_but_xuong_mm"])
    ok_all = bool(
        kh.ok
        and fw_py.ok
        and int(oc.get("so_loi", 0)) == 0
        and dz_s <= 0.020 + 1e-9
        and dxy_s <= 0.050 + 1e-9
    )
    return int(fw_py.so_loi), int(oc.get("so_loi", 0)), dz_s, dxy_s, ok_all


def main() -> int:
    mods_gd = _load_giao_dien_modules()
    dh = mods_gd["dh_thuan"]
    bef15 = _load_before_15()
    bef_fast = _load_before_fast()
    bef_c6 = _load_before_c6()

    rows: List[Dict[str, Any]] = []

    # 1) 34 ký tự chuẩn C6 (40 mm, tỉ lệ chữ Việt + C6 gốc)
    for idx_c, ch in enumerate(CHARS_34_C6, start=1):
        t0 = time.perf_counter()
        c6_raw = _measure_c6_raw_glyph(ch, "V42.5")
        qd, ht = tao_quy_dao_kem_hien_thi(ch, co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.5"})
        kh = kiem_tra_quy_dao(qd, che_do_lap_lich="viet_nhanh_nhat", bu_truoc=False)
        fw_py_err, fw_c_err, dz_s, dxy_s, ok_move = _check_fw_and_s(qd, kh, dh)
        b1 = ht.get("b1") or {}
        b3x = ht.get("b3x") or {}
        b1_z_new = float(((b1.get("z_mm") or {}).get("max")) or 999.0)
        b1_xy_new = float(((b1.get("xy_mm") or {}).get("max")) or 999.0)
        b1_ax_new = float(((b1.get("axis_deg") or {}).get("max")) or 999.0)
        b3x_new = float(b3x.get("max") if b3x.get("max") is not None else c6_raw["b3x_max_deg"])
        ik_ok = bool((qd.meta.get("ik") or {}).get("ok")) and int((qd.meta.get("ik") or {}).get("jump_count", 0)) == 0
        c6_ok = (b1_z_new <= 1.60 + 1e-6) and (b3x_new <= 1.0 + 1e-6) and (not c6_raw["dung_2c"]) and ik_ok
        bc6 = bef_c6.get(ch, {})
        rows.append(
            {
                "loai": "KY_TU_34",
                "id": f"K{idx_c:02d}_{ch}",
                "chuoi": ch,
                "u_mm": 40.0,
                "so_nut_d1": len(qd),
                "truoc_b1_z_mm": bc6.get("V425_B1_z_max_mm", ""),
                "truoc_b1_xy_mm": "",
                "truoc_b1_ax_deg": "",
                "truoc_b3x_max_deg": bc6.get("V425_B3x_max_deg", ""),
                "truoc_dat_c6": bc6.get("dat_muc_tieu_C6", ""),
                "sau_b1_z_raw_mm": round(float(c6_raw["b1_z_raw_max_mm"]), 4),
                "sau_b1_z_mm": round(b1_z_new, 4),
                "sau_b1_xy_mm": round(b1_xy_new, 4),
                "sau_b1_ax_deg": round(b1_ax_new, 3),
                "sau_b3x_max_deg": round(b3x_new, 4),
                "dung_2c": bool(c6_raw["dung_2c"]),
                "ik_ok": ik_ok,
                "khe_ho_min_u": "",
                "dat_c6_v31": bool(c6_ok and bool(ht.get("dat_c6_v31"))),
                "topp_d2_s": round(float(kh.phase_durations_s[1]), 3),
                "topp_tong_s": round(float(kh.duration_s), 3),
                "topp_move": int(kh.n_segments),
                "fw_py_loi": fw_py_err,
                "fw_oracle_c_loi": fw_c_err,
                "dz_s_mm": round(dz_s, 6),
                "dxy_s_mm": round(dxy_s, 6),
                "dat_tat_ca": bool(c6_ok and ok_move),
                "elapsed_s": round(time.perf_counter() - t0, 2),
            }
        )
        print(f"[K34 {idx_c:02d}/34] {ch:3s} n={len(qd):3d} B1_Z={b1_z_new:.4f} AX={b1_ax_new:.3f} B3x={b3x_new:.3f} ok={rows[-1]['dat_tat_ca']}", flush=True)
        gc.collect()

    # 2) 5 dấu thanh độc lập ở cỡ 60 mm
    for idx_t, tk in enumerate(TONES_5, start=1):
        t0 = time.perf_counter()
        qd_t, raw_t = tao_quy_dao_dau_thanh_doc_lap(tk, co_chu_mm=60.0, phien_ban="V42.5")
        ref_t = np.column_stack([raw_t["dense_xyz"], raw_t["dense_rpy"], raw_t["dense_t"]])
        b1_t = _measure_scaled_b1(qd_t, "V42.5", dense_ref=ref_t, d1_step_mm=0.0)
        kh_t = kiem_tra_quy_dao(qd_t, che_do_lap_lich="viet_nhanh_nhat", bu_truoc=False)
        fw_py_err, fw_c_err, dz_s, dxy_s, ok_move = _check_fw_and_s(qd_t, kh_t, dh)
        b1_z_t = float(b1_t["b1_z_max_mm"])
        b1_xy_t = float(b1_t["b1_xy_max_mm"])
        b3x_t = float(b1_t["b3x_max_deg"])
        ik_ok = bool((qd_t.meta.get("ik") or {}).get("ok"))
        ok_t = (b1_z_t <= 1.60 + 1e-6) and (b3x_t <= 1.0 + 1e-6) and ik_ok and ok_move
        rows.append(
            {
                "loai": "DAU_THANH_5",
                "id": f"T{idx_t:02d}_{tk}",
                "chuoi": tk,
                "u_mm": 60.0,
                "so_nut_d1": len(qd_t),
                "truoc_b1_z_mm": "",
                "truoc_b1_xy_mm": "",
                "truoc_b1_ax_deg": "",
                "truoc_b3x_max_deg": "",
                "truoc_dat_c6": "",
                "sau_b1_z_raw_mm": round(b1_z_t, 4),
                "sau_b1_z_mm": round(b1_z_t, 4),
                "sau_b1_xy_mm": round(b1_xy_t, 4),
                "sau_b1_ax_deg": "",
                "sau_b3x_max_deg": round(b3x_t, 4),
                "dung_2c": False,
                "ik_ok": ik_ok,
                "khe_ho_min_u": "",
                "dat_c6_v31": bool((b1_z_t <= 1.60 + 1e-6) and (b3x_t <= 1.0 + 1e-6)),
                "topp_d2_s": round(float(kh_t.phase_durations_s[1]), 3),
                "topp_tong_s": round(float(kh_t.duration_s), 3),
                "topp_move": int(kh_t.n_segments),
                "fw_py_loi": fw_py_err,
                "fw_oracle_c_loi": fw_c_err,
                "dz_s_mm": round(dz_s, 6),
                "dxy_s_mm": round(dxy_s, 6),
                "dat_tat_ca": ok_t,
                "elapsed_s": round(time.perf_counter() - t0, 2),
            }
        )
        print(f"[TONE {idx_t}/5] {tk:10s} n={len(qd_t):3d} B1_Z={b1_z_t:.4f} B3x={b3x_t:.3f} ok={ok_t}", flush=True)
        gc.collect()

    # 3) 15 bài (A, HOA, HOA_QUA, B1..B12)
    for idx_b, (cid, txt, u) in enumerate(CASES, start=1):
        t0 = time.perf_counter()
        qd, ht = tao_quy_dao_kem_hien_thi(txt, co_chu_mm=u, cfg={"phien_ban_xu_ly_anh": "V42.5"})
        kh = kiem_tra_quy_dao(qd, che_do_lap_lich="viet_nhanh_nhat", bu_truoc=False)
        fw_py_err, fw_c_err, dz_s, dxy_s, ok_move = _check_fw_and_s(qd, kh, dh)
        b1 = ht.get("b1") or {}
        b3x = ht.get("b3x") or {}
        tl = qd.meta.get("ti_le_chu_viet") or {}
        kh_u = (tl.get("khe_ho_than_chu") or {}).get("khe_ho_nho_nhat_u", "")
        b1_z_new = float(((b1.get("z_mm") or {}).get("max")) or 999.0)
        b1_xy_new = float(((b1.get("xy_mm") or {}).get("max")) or 999.0)
        b1_ax_new = float(((b1.get("axis_deg") or {}).get("max")) or 999.0)
        b3x_new = float(b3x.get("max") or 0.0)
        ik_ok = bool((qd.meta.get("ik") or {}).get("ok")) and int((qd.meta.get("ik") or {}).get("jump_count", 0)) == 0
        c6_v31_ok = ht.get("dat_c6_v31") is True and (b1_z_new <= 1.60 + 1e-6) and (b3x_new <= 1.0 + 1e-6)
        b0 = bef15.get(cid, {})
        bf = bef_fast.get(cid, {})
        ok_b = bool(c6_v31_ok and ik_ok and ok_move)
        rows.append(
            {
                "loai": "BAI_15",
                "id": cid,
                "chuoi": txt,
                "u_mm": u,
                "so_nut_d1": len(qd),
                "truoc_b1_z_mm": b0.get("b1_z_max_mm", bf.get("b1_z_mm", "")),
                "truoc_b1_xy_mm": b0.get("b1_xy_max_mm", ""),
                "truoc_b1_ax_deg": b0.get("b1_ax_max_deg", ""),
                "truoc_b3x_max_deg": b0.get("b3x_max_deg", ""),
                "truoc_dat_c6": b0.get("dat_c6_v31", ""),
                "sau_b1_z_raw_mm": round(float(b1.get("compose_z_max_mm", b1_z_new)), 4),
                "sau_b1_z_mm": round(b1_z_new, 4),
                "sau_b1_xy_mm": round(b1_xy_new, 4),
                "sau_b1_ax_deg": round(b1_ax_new, 3),
                "sau_b3x_max_deg": round(b3x_new, 4),
                "dung_2c": False,
                "ik_ok": ik_ok,
                "khe_ho_min_u": kh_u,
                "dat_c6_v31": bool(c6_v31_ok),
                "topp_d2_s": round(float(kh.phase_durations_s[1]), 3),
                "topp_tong_s": round(float(kh.duration_s), 3),
                "topp_move": int(kh.n_segments),
                "fw_py_loi": fw_py_err,
                "fw_oracle_c_loi": fw_c_err,
                "dz_s_mm": round(dz_s, 6),
                "dxy_s_mm": round(dxy_s, 6),
                "dat_tat_ca": ok_b,
                "elapsed_s": round(time.perf_counter() - t0, 2),
            }
        )
        print(f"[B15 {idx_b:02d}/15] {cid:7s} n={len(qd):4d} B1_Z={b0.get('b1_z_max_mm','?')}->{b1_z_new:.4f} AX={b1_ax_new:.3f} TOPP={kh.duration_s:.2f}s ok={ok_b}", flush=True)
        gc.collect()

    out_csv = TOOL_ROOT / "results" / "A3_sua_b1z.csv"
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with out_csv.open("w", encoding="utf-8-sig", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    n_k34_ok = sum(1 for r in rows if r["loai"] == "KY_TU_34" and r["dat_tat_ca"])
    n_t5_ok = sum(1 for r in rows if r["loai"] == "DAU_THANH_5" and r["dat_tat_ca"])
    n_b15_ok = sum(1 for r in rows if r["loai"] == "BAI_15" and r["dat_tat_ca"])
    print(f"SUMMARY: K34={n_k34_ok}/34 | TONES={n_t5_ok}/5 | BAI15={n_b15_ok}/15 -> {out_csv}")
    return 0 if (n_k34_ok == 34 and n_t5_ok == 5 and n_b15_ok == 15) else 1


if __name__ == "__main__":
    raise SystemExit(main())
