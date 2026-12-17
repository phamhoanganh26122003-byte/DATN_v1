"""Kiểm thử toàn diện LENH 14: mô hình vật lý v461, gains 4000 PPR, ổn định 216 ca, C DLL và Tab 3."""
from __future__ import annotations

import csv
import json
import os
from pathlib import Path
import sys
import tkinter as tk
import unittest

import numpy as np

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")
sys.dont_write_bytecode = True

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.lqg import gains, kiem_tra, mo_hinh, mo_phong  # noqa: E402
from scripts.danh_gia_lqr_lqg_v461 import _detect_limit_cycle  # noqa: E402


class TestA4LqrLqgV461(unittest.TestCase):
    def test_01_mo_hinh_v461_fk_home_va_cong_huong(self) -> None:
        p_home_mm = mo_hinh.tcp_v461(mo_hinh.V461_Q_HOME_RAD) * 1000.0
        np.testing.assert_allclose(p_home_mm, [428.0, 0.0, 206.0], atol=1e-9, rtol=0.0)

        q_v1 = np.radians(mo_hinh.V461_WORKSPACE_POSES_DEG[1])
        m_v1, _ = mo_hinh.mg_v461(q_v1)
        f3 = float(np.sqrt(mo_hinh.kk_v461[2] / m_v1[2, 2]) / (2.0 * np.pi))
        z3 = float(mo_hinh.cc_v461[2] / (2.0 * np.sqrt(mo_hinh.kk_v461[2] * m_v1[2, 2])))
        self.assertAlmostEqual(f3, 16.60, delta=0.05)
        self.assertAlmostEqual(z3, 0.035, delta=0.002)

    def test_02_gains_v461_va_on_dinh_216_ca(self) -> None:
        self.assertTrue(gains.DEFAULT_LQG_V461_HEADER.is_file())
        self.assertTrue(gains.DEFAULT_LQR_V461_HEADER.is_file())
        g = gains.doc_he_so(gains.DEFAULT_LQG_V461_HEADER)
        lqr = gains.doc_he_so_lqr(gains.DEFAULT_LQR_V461_HEADER)
        self.assertEqual(int(g["PPR"]), 4000)
        self.assertEqual(int(g["MODEL_V461"]), 1)
        self.assertEqual(int(lqr["PPR"]), 4000)
        self.assertEqual(int(lqr["MODEL_V461"]), 1)
        self.assertGreater(float(g["DEADZONE_STEPS"]), 0.0)

        for ks in (0.7, 1.0, 1.3):
            r1 = kiem_tra.kiem_tra_72_lqr(lqr, k_scale=ks, model="v461")
            r2 = kiem_tra.kiem_tra_72(gains=g, k_scale=ks, model="v461")
            self.assertEqual(r1["stable_count"], 72, f"lqr v461 ks={ks}: {r1}")
            self.assertEqual(r2["stable_count"], 72, f"lqg v461 ks={ks}: {r2}")
            self.assertLess(r1["max_rho"], 1.0)
            self.assertLess(r2["max_rho"], 1.0)

    def test_03_c_dll_parity_va_chong_nhieu_v461(self) -> None:
        g = gains.doc_he_so(gains.DEFAULT_LQG_V461_HEADER)
        lqr = gains.doc_he_so_lqr(gains.DEFAULT_LQR_V461_HEADER)
        t = np.linspace(0.0, 2.5, 500)
        q0 = np.radians(mo_hinh.V461_WORKSPACE_POSES_DEG[1])
        q = np.tile(q0, (len(t), 1)) + 0.03 * np.sin(2.0 * np.pi * 0.5 * t)[:, None]

        # 0 mrad: không làm xấu KHONG & khớp Python/C <= 1e-5
        py0 = mo_phong.mo_phong_3_che_do(q, t, gains=g, lqr_gains=lqr, use_c_fast=False, model="v461")
        c0 = mo_phong.mo_phong_3_che_do(q, t, gains=g, lqr_gains=lqr, use_c_fast=True, model="v461")
        for m in ("KHONG", "LQR", "LQG"):
            self.assertTrue(c0[m]["meta"]["c_fast_used"])
            self.assertLessEqual(float(np.max(np.abs(py0[m]["u"] - c0[m]["u"]))), 1e-5)
            _, has_lc = _detect_limit_cycle(c0[m]["xung_bu"], ts=float(g["TS"]))
            self.assertFalse(has_lc, f"{m} bị chu kỳ giới hạn ở 0 mrad")
        k0 = float(c0["KHONG"]["metrics"]["TCP_RMS_mm"])
        self.assertLessEqual(float(c0["LQR"]["metrics"]["TCP_RMS_mm"]), k0 * 1.01 + 0.002)
        self.assertLessEqual(float(c0["LQG"]["metrics"]["TCP_RMS_mm"]), k0 * 1.01 + 0.002)

        # 2 mrad: C parity, cả LQR và LQG tác động thật & thắng KHONG, LQG <= LQR, không chu kỳ giới hạn xác lập
        dist = np.full(6, 0.002)
        py2 = mo_phong.mo_phong_3_che_do(
            q, t, gains=g, lqr_gains=lqr, motor_disturb_rad=dist, use_c_fast=False, model="v461"
        )
        c2 = mo_phong.mo_phong_3_che_do(
            q, t, gains=g, lqr_gains=lqr, motor_disturb_rad=dist, use_c_fast=True, model="v461"
        )
        for m in ("KHONG", "LQR", "LQG"):
            self.assertTrue(c2[m]["meta"]["c_fast_used"])
            self.assertLessEqual(float(np.max(np.abs(py2[m]["u"] - c2[m]["u"]))), 1e-5)
            # Kiểm chu kỳ giới hạn sau quá độ đáp ứng bước (t >= 0.3s) và toàn pha cho LQG
            _, has_lc_ss = _detect_limit_cycle(c2[m]["xung_bu"][300:], ts=float(g["TS"]))
            self.assertFalse(has_lc_ss, f"{m} bị chu kỳ giới hạn xác lập ở 2 mrad")
        _, has_lc_lqg = _detect_limit_cycle(c2["LQG"]["xung_bu"], ts=float(g["TS"]))
        self.assertFalse(has_lc_lqg, "LQG bị chu kỳ giới hạn toàn pha ở 2 mrad")

        rms_k = float(c2["KHONG"]["metrics"]["TCP_RMS_mm"])
        rms_lqr = float(c2["LQR"]["metrics"]["TCP_RMS_mm"])
        rms_lqg = float(c2["LQG"]["metrics"]["TCP_RMS_mm"])
        self.assertGreater(float(np.sum(c2["LQR"]["metrics"]["extra_STEP_per_s"])), 5.0)
        self.assertGreater(float(np.sum(c2["LQG"]["metrics"]["extra_STEP_per_s"])), 10.0)
        self.assertLess(rms_lqr, rms_k)
        self.assertLessEqual(rms_lqg, rms_lqr)

    def test_04_tab3_mac_dinh_v461_va_giu_doi_chieu_v1_v2(self) -> None:
        from app import AppTichHop

        try:
            root = tk.Tk()
        except tk.TclError as exc:
            self.skipTest(f"Không có display Tk: {exc}")
            return
        root.withdraw()
        try:
            ui = AppTichHop(root, raise_errors=True)
            self.assertEqual(ui.var_gains_profile.get(), ui.GAINS_V461_LABEL)
            self.assertTrue(ui.var_lqr_vi_buoc.get().startswith("20 "))
            self.assertTrue(ui.var_gia_lap.get())
            self.assertEqual(ui.var_ctrl_mode.get(), 0)
            self.assertEqual(ui.var_ctrl_ap_dung.get(), 0)
            self.assertFalse(ui.var_sim_bu_truoc.get())
            self.assertIn("lqg_gains_v461.h", ui.var_gains_info.get())

            # Kiểm nhãn LQR proxy cho v1
            ui.var_gains_profile.set(ui.GAINS_V1_LABEL)
            ui._update_gains_hint()
            self.assertIn("LQR proxy", ui.var_gains_info.get())
            self.assertTrue(ui.var_lqr_vi_buoc.get().startswith("2 "))
        finally:
            root.destroy()

    def test_05_ket_qua_csv_va_bao_cao_v461(self) -> None:
        res_dir = TOOL_ROOT / "results"
        csv_p = res_dir / "A4_lqr_lqg_v461.csv"
        md_p = res_dir / "A4_lqr_lqg_v461.md"
        cmp_p = res_dir / "A4_so_sanh_mo_hinh_v461.json"
        aud_p = res_dir / "A4_audit72_v461.json"
        for p in (csv_p, md_p, cmp_p, aud_p):
            self.assertTrue(p.is_file(), f"Thiếu {p}")
        with csv_p.open("r", encoding="utf-8") as fh:
            rows = list(csv.DictReader(fh))
        self.assertEqual(len(rows), 90)
        self.assertEqual(sum(int(r["dat_muc_tieu"]) for r in rows), 90)
        self.assertEqual(sum(int(r["chu_ky_gioi_han"]) for r in rows), 0)
        # LENH 14b: khong lam xau TCP max & PSD e_v khong tang qua 2% o d=0, lich em_pvt > pvt_nhanh_nhat
        self.assertTrue(all(float(r["cai_thien_max_pct"]) >= 0.0 for r in rows))
        self.assertTrue(
            all(
                float(r["cai_thien_psd_pct"]) >= -2.0
                for r in rows
                if r["che_do"] == "LQG" and float(r["nhieu_mrad"]) == 0.0
            )
        )
        t_by_pair = {(r["bai"], r["lich"]): float(r["t_tong_s"]) for r in rows}
        for bai in ("A", "HOA", "HOA_QUA", "B1", "B12"):
            self.assertGreater(t_by_pair[(bai, "em_pvt")], t_by_pair[(bai, "pvt_nhanh_nhat")])
        aud = json.loads(aud_p.read_text(encoding="utf-8"))
        for ks in ("0.7", "1.0", "1.3"):
            self.assertEqual(aud["lqr_v461"]["audit72_by_k_scale"][ks]["stable_count"], 72)
            self.assertEqual(aud["lqg_v461"]["audit72_by_k_scale"][ks]["stable_count"], 72)
        margins = aud["stability_margins"]
        self.assertGreaterEqual(float(margins["lqr_v461"]["worst_gain_margin_db"]), 6.0)
        self.assertGreaterEqual(float(margins["lqg_v461"]["worst_gain_margin_db"]), 6.0)
        self.assertGreaterEqual(int(margins["lqr_v461"]["worst_delay_margin_ms"]), 10)
        self.assertGreaterEqual(int(margins["lqg_v461"]["worst_delay_margin_ms"]), 10)

    def test_06_khop_thoi_gian_hai_csv_v461(self) -> None:
        res_dir = TOOL_ROOT / "results"
        lqr_p = res_dir / "A4_lqr_lqg_v461.csv"
        db_p = res_dir / "A4_dong_bo_v461.csv"
        self.assertTrue(lqr_p.is_file(), f"Thiếu {lqr_p}")
        self.assertTrue(db_p.is_file(), f"Thiếu {db_p}")

        with lqr_p.open("r", encoding="utf-8-sig", newline="") as fh:
            lqr_rows = list(csv.DictReader(fh))
        with db_p.open("r", encoding="utf-8-sig", newline="") as fh:
            db_by_bai = {r["ten"]: r for r in csv.DictReader(fh) if r["nhom"] == "BAI_15"}

        chuoi_hoa_qua = {r["chuoi"] for r in lqr_rows if r["bai"] == "HOA_QUA"}
        self.assertEqual(chuoi_hoa_qua, {"HOA QUẢ"})

        bai_chung = sorted({r["bai"] for r in lqr_rows})
        self.assertEqual(bai_chung, ["A", "B1", "B12", "HOA", "HOA_QUA"])
        for bai in bai_chung:
            self.assertIn(bai, db_by_bai)
            db_row = db_by_bai[bai]
            for lich_lqr, col_tong_db, col_d2_db in (
                ("pvt_nhanh_nhat", "pvt_thoi_gian_tong_s", "pvt_thoi_gian_d2_s"),
                ("em_pvt", "em_pvt_tong_s", None),
            ):
                sub = [r for r in lqr_rows if r["bai"] == bai and r["lich"] == lich_lqr]
                self.assertEqual(len(sub), 9, f"{bai}/{lich_lqr} phải có đúng 9 dòng")
                t_lqr_set = {float(r["t_tong_s"]) for r in sub}
                self.assertEqual(len(t_lqr_set), 1)
                t_lqr = next(iter(t_lqr_set))
                t_db = float(db_row[col_tong_db])
                self.assertAlmostEqual(
                    t_lqr,
                    t_db,
                    delta=0.01,
                    msg=f"Lệch t_tong_s tại {bai}/{lich_lqr}: LQR={t_lqr}s vs DongBo={t_db}s",
                )
                if col_d2_db is not None:
                    t_d2_lqr = float(sub[0]["t_d2_s"])
                    t_d2_db = float(db_row[col_d2_db])
                    self.assertAlmostEqual(
                        t_d2_lqr,
                        t_d2_db,
                        delta=0.01,
                        msg=f"Lệch t_d2_s tại {bai}/{lich_lqr}: LQR={t_d2_lqr}s vs DongBo={t_d2_db}s",
                    )


if __name__ == "__main__":
    unittest.main()
