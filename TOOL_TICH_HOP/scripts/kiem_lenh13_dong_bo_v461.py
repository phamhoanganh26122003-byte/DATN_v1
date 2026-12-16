"""Quét đầy đủ LENH 13 — đồng bộ động học + giới hạn + lập lịch v461 (PVT Q46 & MOVE) vs datn_v1."""
from __future__ import annotations

import argparse
import csv
from pathlib import Path
import sys
import time
from typing import Any, Dict, List

import numpy as np

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.dieu_khien import (
    DieuKhienSTM32,
    kiem_tra_quy_dao,
    tao_quy_dao_kem_hien_thi,
)
from tich_hop.ghep_chu import tao_quy_dao
from tich_hop.nguon_dong_hoc import kiem_tra_fk_home, lay_thong_so_nguon, nap_modules_nguon
from tich_hop.ti_le_chu_viet import tao_quy_dao_dau_thanh_doc_lap

CHARS_34 = [
    "A", "Ă", "Â", "B", "C", "D", "Đ", "E", "Ê", "G", "H", "I", "K", "L",
    "M", "N", "O", "Ô", "Ơ", "P", "Q", "R", "S", "T", "U", "Ư", "V", "X", "Y",
    "Á", "À", "Ả", "Ã", "Ạ",
]
TONES_5 = ["DAU_HOI", "DAU_HUYEN", "DAU_NANG", "DAU_NGA", "DAU_SAC"]
CASES_15 = [
    ("A", "A", 40.0),
    ("HOA", "HOA", 40.0),
    ("HOA_QUA", "HOA QUẢ", 40.0),
    ("B1", "ABCDE GYIKL MNOPR", 32.0),
    ("B2", "ĐÔ VUI AN CƠM XIN", 28.0),
    ("B3", "C UB Ă XODT ĐNÔĐƯ", 31.0),
    ("B4", "MAÔS KVĂĐ P TD Ư", 38.0),
    ("B5", "ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ", 31.0),
    ("B6", "ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ", 25.0),
    ("B7", "ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ", 31.0),
    ("B8", "QUÊ HƯƠNG", 40.0),
    ("B9", "HỌC HỎI", 40.0),
    ("B10", "TIẾNG VIỆT", 35.0),
    ("B11", "ĐẸP NGÃ VÀ", 33.0),
    ("B12", "HOA QUẢ", 40.0),
]


def _tilt_max(rpy_deg: np.ndarray) -> float:
    r_x = np.radians(rpy_deg[:, 0])
    r_y = np.radians(rpy_deg[:, 1])
    cos_t = np.clip(-np.cos(r_x) * np.cos(r_y), -1.0, 1.0)
    return float(np.degrees(np.arccos(cos_t)).max())


def _min_abs_sin_q5(q_deg: np.ndarray | None) -> float:
    if q_deg is None or len(q_deg) == 0:
        return 0.0
    return float(np.min(np.abs(np.sin(np.radians(q_deg[:, 4])))))


def _eval_one(nhom: str, ten: str, text_or_tone: str, co_chu_mm: float, *, include_old: bool = True) -> Dict[str, Any]:
    is_tone = nhom == "DAU_5"
    if is_tone:
        qd_v, _ = tao_quy_dao_dau_thanh_doc_lap(text_or_tone, co_chu_mm=co_chu_mm, phien_ban="V42.5", nguon_datn="v461")
        b1_z = None
        b3x_max = 0.0
        c6_ok = bool(qd_v.meta["ik"]["ok"])
        khe_ho_min_u = ""
    else:
        qd_v, ht_v = tao_quy_dao_kem_hien_thi(text_or_tone, co_chu_mm=co_chu_mm, cfg={"phien_ban_xu_ly_anh": "V42.5", "nguon_datn": "v461"})
        b1_z = float((ht_v.get("b1") or {}).get("z_mm", {}).get("max", -1.0)) if isinstance(ht_v.get("b1"), dict) else -1.0
        b3x_max = float((ht_v.get("b3x") or {}).get("max_deg", 0.0) or 0.0)
        c6_ok = bool(ht_v.get("dat_c6_v31") is True)
        tl_m = qd_v.meta.get("ti_le_chu_viet") or {}
        kh_val = tl_m.get("khe_ho_nho_nhat_u")
        khe_ho_min_u = "" if kh_val is None else round(float(kh_val), 4)

    ik_m = qd_v.meta.get("ik") or {}
    ik_ok = bool(ik_m.get("ok", False))
    ik_fail = int(ik_m.get("failed_count", 0))
    q_rng = ik_m.get("q_range_deg") or [[0, 0]] * 6
    q2_min, q2_max = float(q_rng[1][0]), float(q_rng[1][1])
    min_s5 = _min_abs_sin_q5(qd_v.q_deg)
    tilt_mx = _tilt_max(qd_v.rpy_deg)
    cb_tv = (qd_v.meta.get("ti_le_chu_viet") or {}).get("canh_bao_tam_voi") or {}
    u_max_v461 = float(cb_tv.get("u_max_vua_tam_voi_mm", co_chu_mm)) if not ik_ok else float(co_chu_mm)

    kh_pvt = kiem_tra_quy_dao(qd_v, che_do_lap_lich="viet_nhanh_nhat", tinh_so_sanh_em=False, nguon_datn="v461")
    kh_em = kiem_tra_quy_dao(qd_v, che_do_lap_lich="em_hon", tinh_so_sanh_em=False, nguon_datn="v461")
    kh_mv = kiem_tra_quy_dao(qd_v, che_do_lap_lich="move_an_toan", tinh_so_sanh_em=False, nguon_datn="v461")

    # Kiểm giả lập đóng gói Q46 qua DieuKhienSTM32 trên mỗi ca đạt
    sim_q46_ok = False
    if kh_pvt.ok:
        ctl = DieuKhienSTM32(gia_lap=True, nguon_datn="v461")
        ctl.ket_noi_gia_lap()
        ctl.bat_dong_co(True)
        ctl.ve_home()
        rep_sim = ctl.gui_va_chay(kh_pvt)
        sim_q46_ok = bool(rep_sim.get("ok") and rep_sim.get("kieu_lenh") == "PVT_Q46")

    cu_tong = ""
    cu_ik_ok = ""
    if include_old:
        if is_tone:
            qd_old, _ = tao_quy_dao_dau_thanh_doc_lap(text_or_tone, co_chu_mm=co_chu_mm, phien_ban="V42.5", nguon_datn="datn_v1")
        else:
            qd_old = tao_quy_dao(text_or_tone, co_chu_mm=co_chu_mm, cfg={"phien_ban_xu_ly_anh": "V42.5", "nguon_datn": "datn_v1"})
        cu_ik_ok = bool((qd_old.meta.get("ik") or {}).get("ok", False))
        if cu_ik_ok:
            # Dùng giới hạn an toàn tương đương datn_v1 để đối chiếu công bằng (hoặc mặc định datn_v1)
            kh_old = kiem_tra_quy_dao(qd_old, che_do_lap_lich="viet_nhanh_nhat", tinh_so_sanh_em=False, nguon_datn="datn_v1")
            cu_tong = round(float(kh_old.duration_s), 3) if kh_old.ok else ""

    pvt_py = kh_pvt.info.get("kiem_2a_pc") or {}
    pvt_orc = kh_pvt.info.get("oracle_c") or {}
    mv_fw = kh_mv.info.get("kiem_2a_fw") or {}
    mv_orc = kh_mv.info.get("oracle_c") or {}

    return {
        "nhom": nhom,
        "ten": ten,
        "co_chu_mm": float(co_chu_mm),
        "u_max_v461_mm": round(u_max_v461, 1),
        "vua_tam_voi_v461": ik_ok,
        "ik_fail_v461": ik_fail,
        "q2_min_deg": round(q2_min, 2),
        "q2_max_deg": round(q2_max, 2),
        "min_abs_sin_q5": round(min_s5, 4),
        "c6_dat": c6_ok,
        "b3x_max_deg": round(b3x_max, 3),
        "b1_z_max_mm": "" if b1_z is None else round(b1_z, 4),
        "tilt_max_deg": round(tilt_mx, 2),
        "khe_ho_min_u": khe_ho_min_u,
        "pvt_ok": bool(kh_pvt.ok and sim_q46_ok),
        "pvt_so_doan": int(kh_pvt.n_segments),
        "pvt_dt_ms": round(float(kh_pvt.dt_us_thuc_te) / 1000.0, 2),
        "pvt_thoi_gian_d2_s": round(float(kh_pvt.phase_durations_s[1]), 3),
        "pvt_thoi_gian_tong_s": round(float(kh_pvt.duration_s), 3),
        "pvt_loi_fw_py": int(pvt_py.get("fw_py_loi", 0)),
        "pvt_loi_oracle_c": int(pvt_orc.get("so_loi", 0)),
        "pvt_loi_accel_pc": int(pvt_py.get("pc_accel_loi", 0)),
        "pvt_dz_s_mm": round(float(kh_pvt.info.get("max_dz_s_mm", 0.0) or 0.0), 5),
        "pvt_dxy_s_mm": round(float(kh_pvt.info.get("max_dxy_s_mm", 0.0) or 0.0), 5),
        "em_pvt_tong_s": round(float(kh_em.duration_s), 3) if kh_em.ok else "",
        "em_pvt_ok": bool(kh_em.ok),
        "move_ok": bool(kh_mv.ok),
        "move_so_doan": int(kh_mv.n_segments),
        "move_thoi_gian_d2_s": round(float(kh_mv.phase_durations_s[1]), 3),
        "move_thoi_gian_tong_s": round(float(kh_mv.duration_s), 3),
        "move_loi_fw_py": int(mv_fw.get("so_loi", 0)),
        "move_loi_oracle_c": int(mv_orc.get("so_loi", 0)),
        "move_dz_s_mm": round(float(kh_mv.info.get("max_dz_s_mm", 0.0) or 0.0), 5),
        "move_dxy_s_mm": round(float(kh_mv.info.get("max_dxy_s_mm", 0.0) or 0.0), 5),
        "cu_datn_v1_thoi_gian_tong_s": cu_tong,
        "cu_datn_v1_ik_ok": cu_ik_ok,
        "ghi_chu": "; ".join(kh_pvt.issues[:2] + kh_mv.issues[:1]) if (kh_pvt.issues or kh_mv.issues) else "",
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--smoke", action="store_true", help="Chỉ chạy A, HOA, B10 để kiểm nhanh")
    parser.add_argument("--out", default=str(TOOL_ROOT / "results" / "A4_dong_bo_v461.csv"))
    args = parser.parse_args()

    fk_chk = kiem_tra_fk_home("v461")
    spec = lay_thong_so_nguon("v461")
    print("FK HOME v461:", fk_chk)
    assert fk_chk["ok"], fk_chk

    t0 = time.perf_counter()
    rows: List[Dict[str, Any]] = []
    if args.smoke:
        for nm, tx, uu in [("A", "A", 40.0), ("HOA", "HOA", 40.0), ("B10", "TIẾNG VIỆT", 35.0)]:
            r = _eval_one("BAI_15", nm, tx, uu)
            rows.append(r)
            print(f"{nm}: ik={r['vua_tam_voi_v461']} pvt={r['pvt_ok']} ({r['pvt_thoi_gian_tong_s']}s, orc={r['pvt_loi_oracle_c']}, acc_pc={r['pvt_loi_accel_pc']}) move={r['move_ok']} ({r['move_thoi_gian_tong_s']}s) old={r['cu_datn_v1_thoi_gian_tong_s']}s")
        return

    for ch in CHARS_34:
        r = _eval_one("KY_TU_34", ch, ch, 60.0)
        rows.append(r)
        print(f"[34] {ch}: ok_pvt={r['pvt_ok']} ({r['pvt_thoi_gian_tong_s']}s) ok_mv={r['move_ok']} ({r['move_thoi_gian_tong_s']}s) c6={r['c6_dat']} b1z={r['b1_z_max_mm']}")

    for tn in TONES_5:
        r = _eval_one("DAU_5", tn, tn, 60.0)
        rows.append(r)
        print(f"[5] {tn}: ok_pvt={r['pvt_ok']} ({r['pvt_thoi_gian_tong_s']}s) ok_mv={r['move_ok']} ({r['move_thoi_gian_tong_s']}s)")

    for nm, tx, uu in CASES_15:
        r = _eval_one("BAI_15", nm, tx, uu)
        rows.append(r)
        print(f"[15] {nm}(u={uu}): ok_pvt={r['pvt_ok']} ({r['pvt_thoi_gian_tong_s']}s) ok_mv={r['move_ok']} ({r['move_thoi_gian_tong_s']}s) b1z={r['b1_z_max_mm']} old={r['cu_datn_v1_thoi_gian_tong_s']}s")

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = list(rows[0].keys())
    with out_path.open("w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=fieldnames)
        w.writeheader()
        w.writerows(rows)

    n_pvt_ok = sum(1 for r in rows if r["pvt_ok"])
    n_mv_ok = sum(1 for r in rows if r["move_ok"])
    n_em_ok = sum(1 for r in rows if r["em_pvt_ok"])
    print(f"HOAN TAT {len(rows)} ca trong {time.perf_counter() - t0:.1f}s -> {out_path}")
    print(f"TONG HOP: PVT_Q46={n_pvt_ok}/{len(rows)}, EM_PVT={n_em_ok}/{len(rows)}, MOVE={n_mv_ok}/{len(rows)}")


if __name__ == "__main__":
    main()
