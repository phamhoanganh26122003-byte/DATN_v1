"""Kiểm thử LENH_ANTIGRAVITY_10: bỏ giới hạn di sản 29 000, kiểm băng thông 460 800 & chế độ 'Viết nhanh nhất'."""
from __future__ import annotations

import os
import sys
import unittest

sys.dont_write_bytecode = True

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

from pathlib import Path

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.dieu_khien import (  # noqa: E402
    DEFAULT_BAUDRATE,
    SCALES_STEP_PER_DEG,
    kiem_tra_bang_thong_va_hang_doi_16,
    kiem_tra_quy_dao,
    tao_quy_dao_kem_hien_thi,
)
from tich_hop.kiem_move_firmware import kiem_tra_points_firmware  # noqa: E402
from tich_hop.lap_lich_khong_deu import GIOI_HAN_DOAN_CU, do_sai_so_but_xuong_theo_s  # noqa: E402


class TestLenh10VietNhanhNhat(unittest.TestCase):
    def test_01_bo_gioi_han_29000_nhung_giu_gioi_han_that(self) -> None:
        self.assertFalse(GIOI_HAN_DOAN_CU)

        # Bài test LENH 10 kiểm cơ chế bỏ trần 29k của fit_timing ở nguon datn_v1 (400 ppr)
        qd_hoa, _ = tao_quy_dao_kem_hien_thi("HOA", co_chu_mm=40.0, cfg={"nguon_datn": "datn_v1"})
        kh_fit = kiem_tra_quy_dao(
            qd_hoa,
            v_max_rps=50.0,
            a_max_rps2=50.0,
            dt_s=0.02,
            che_do_lap_lich="fit_timing",
            bu_truoc=False,
            nguon_datn="datn_v1",
        )
        self.assertTrue(kh_fit.ok, f"HOA fit_timing 50/50 phải OK khi bỏ trần 29k: {kh_fit.issues}")
        self.assertGreater(kh_fit.n_segments, 29_000)
        self.assertEqual(int((kh_fit.info or {}).get("so_phan", 1)), 1)
        self.assertFalse(bool((kh_fit.info or {}).get("vuot_timer4")))
        self.assertTrue(bool(((kh_fit.info or {}).get("bang_thong") or {}).get("ok")))
        self.assertEqual(int(((kh_fit.info or {}).get("oracle_c") or {}).get("so_loi", 0)), 0)

        # Giới hạn firmware 50 000 step/s và 20 000 step/s² KHÔNG bị nới (kiểm cả datn_v1 lẫn v461)
        qd_a, _ = tao_quy_dao_kem_hien_thi("A", co_chu_mm=40.0, cfg={"nguon_datn": "datn_v1"})
        kh_over = kiem_tra_quy_dao(qd_a, v_max_rps=130.0, a_max_rps2=55.0, nguon_datn="datn_v1")
        self.assertFalse(kh_over.ok)
        self.assertTrue(any("vượt trần firmware" in iss for iss in kh_over.issues))

    def test_02_bang_thong_460800_va_hang_doi_16(self) -> None:
        segs_10 = [(10_000, (10 * i, 0, 0, 0, 0, 0)) for i in range(1, 201)]
        bt_10 = kiem_tra_bang_thong_va_hang_doi_16(segs_10, baudrate=DEFAULT_BAUDRATE, queue_cap=16)
        self.assertTrue(bt_10["ok"], f"dt=10ms phải đạt băng thông: {bt_10}")
        self.assertEqual(bt_10["move_frame_bytes"], 36)
        self.assertEqual(bt_10["dt_min_full_duplex_us"], 2000)
        self.assertEqual(bt_10["dt_min_an_toan_us"], 10000)
        self.assertLess(bt_10["tx_util_pct"], 10.0)
        self.assertLess(bt_10["rx_util_pct_mode2"], 80.0)
        self.assertEqual(bt_10["q16_underrun"], 0)
        self.assertEqual(bt_10["q16_overflow"], 0)

        segs_20 = [(20_000, (10 * i, 0, 0, 0, 0, 0)) for i in range(1, 201)]
        bt_20 = kiem_tra_bang_thong_va_hang_doi_16(segs_20, baudrate=DEFAULT_BAUDRATE, queue_cap=16)
        self.assertTrue(bt_20["ok"])
        self.assertEqual(bt_20["q16_underrun"], 0)
        self.assertEqual(bt_20["q16_overflow"], 0)

        segs_bad = [(1_000, (10 * i, 0, 0, 0, 0, 0)) for i in range(1, 21)]
        bt_bad = kiem_tra_bang_thong_va_hang_doi_16(segs_bad, baudrate=DEFAULT_BAUDRATE, queue_cap=16)
        self.assertFalse(bt_bad["ok"])

    def test_03_viet_nhanh_nhat_va_em_hon_tren_a_hoa_hoa_qua(self) -> None:
        for text in ("A", "HOA", "HOA QUẢ"):
            qd, ht = tao_quy_dao_kem_hien_thi(text, co_chu_mm=40.0)
            kh = kiem_tra_quy_dao(qd)
            self.assertTrue(kh.ok, f"{text} mặc định phải OK: {kh.issues}")
            self.assertEqual(kh.che_do_lap_lich, "viet_nhanh_nhat")
            self.assertTrue(bool(((kh.info or {}).get("bang_thong") or {}).get("ok")))
            orc = (kh.info or {}).get("oracle_c") or {}
            if orc.get("available"):
                self.assertEqual(int(orc.get("so_loi", -1)), 0)
            fw = kiem_tra_points_firmware(
                kh.points,
                SCALES_STEP_PER_DEG,
                step_limit_hz=kh.max_rate,
                accel_limit_hz_s=kh.max_accel,
                kiem_tra_dung_cuoi=True,
            )
            self.assertTrue(fw.ok, f"{text} lỗi Python 2a: {fw.loi_dau_tien}")

            n1, n2, _ = kh.phase_points
            i0 = max(0, int(n1) - 1) if n2 > 0 else 0
            ms = do_sai_so_but_xuong_theo_s(qd, kh.points_goc[i0 : i0 + int(n2)])
            self.assertLessEqual(float(ms["max_dz_but_xuong_mm"]), 0.020)
            self.assertLessEqual(float(ms["max_dxy_but_xuong_mm"]), 0.050)
            adv = (kh.info or {}).get("an_toan_nang_cao") or {}
            self.assertLessEqual(float(adv.get("tilt_max_deg", 0.0)), 45.0)
            self.assertGreater(float((kh.info or {}).get("he_so_nhanh_vs_em") or 0.0), 1.0)
            self.assertTrue(bool(ht.get("dat_c6_v31")))

        # Kiểm 'HOA' chế độ 'em_hon' (S-curve)
        qd_hoa, _ = tao_quy_dao_kem_hien_thi("HOA", co_chu_mm=40.0)
        kh_em = kiem_tra_quy_dao(qd_hoa, che_do_lap_lich="em_hon")
        self.assertTrue(kh_em.ok, f"HOA chế độ 'em_hon' phải OK: {kh_em.issues}")
        self.assertEqual(kh_em.che_do_lap_lich, "em_hon")
        self.assertAlmostEqual(float((kh_em.info or {}).get("t_giat_s") or 0.0), 0.1, places=6)
        self.assertEqual(int(((kh_em.info or {}).get("oracle_c") or {}).get("so_loi", 0)), 0)

    def test_04_giao_dien_tab1_hoa_5_buoc_va_nhanh_hon_x(self) -> None:
        import tkinter as tk
        from app import AppTichHop

        try:
            root = tk.Tk()
        except tk.TclError as exc:
            self.skipTest(f"Không có display Tk: {exc}")
            return
        root.withdraw()
        try:
            ui = AppTichHop(root, raise_errors=False)
            self.assertEqual(ui.var_chuoi.get(), "HOA")
            self.assertEqual(ui.var_plan_mode.get(), ui.PLAN_FAST_LABEL)
            self.assertTrue(ui.var_gia_lap.get())
            self.assertFalse(ui.var_bu_truoc.get())
            self.assertEqual(ui.var_ctrl_mode.get(), 0)
            self.assertEqual(ui.var_ctrl_ap_dung.get(), 0)

            kl = ui.on_chay_kiem_tra_day_du()
            self.assertTrue(kl["ok"], f"HOA 5 bước phải đạt: {kl}")
            self.assertIn("nhanh hơn ×", kl.get("text", ""))
            self.assertIn("nhanh hơn ×", ui.var_banner_kh.get())
            self.assertTrue(ui.ctl.gia_lap)
            self.assertIn(ui.ctl.port_name, (None, "GIA_LAP"))
        finally:
            root.destroy()


if __name__ == "__main__":
    unittest.main()
