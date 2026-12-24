"""Unit test cho LENH_CODEX_03: tỉ lệ chữ Việt QĐ 31/2002, lưới ô li 0,5u và phép đồng dạng."""
from __future__ import annotations

import gc
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")
sys.dont_write_bytecode = True

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop import dieu_khien as dk_mod  # noqa: E402
from tich_hop import ghep_chu as gc_mod  # noqa: E402
from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402
from tich_hop.kiem_move_firmware import ACCEL_LIMIT_HZ_S, STEP_LIMIT_HZ, kiem_tra_points_firmware  # noqa: E402
from tich_hop.lap_lich_khong_deu import (  # noqa: E402
    CHO_PHEP_LAP_LICH_KHONG_DEU,
    MAX_SEGMENTS_TIMER4,
    lap_ke_hoach_khong_deu,
)
from tich_hop.ti_le_chu_viet import (  # noqa: E402
    ENV_TI_LE_CHU_VIET,
    MAC_DINH_TI_LE_CHU_VIET,
    _robot_to_reading_canon,
    _spec_ky_tu,
    doc_cau_hinh_ti_le_chu_viet,
    lay_che_do_ti_le_chu_viet_mac_dinh,
    lay_dau_thanh_chuan,
    lay_he_so_chu_cao_u,
    lay_ky_tu_chuan,
)


def _procrustes_no_rot_err_mm(xy_new: np.ndarray, xy_canon: np.ndarray, scale: float) -> float:
    """Sai lệch lớn nhất sau khi bỏ tịnh tiến và chia đúng hệ số đồng dạng `scale` (không cho xoay)."""
    pts_scaled_back = (xy_new - np.mean(xy_new, axis=0)) / float(scale)
    pts_ref = xy_canon - np.mean(xy_canon, axis=0)
    # Dịch tịnh tiến tối ưu (trung bình = 0) đã khớp; kiểm khoảng cách từng điểm
    return float(np.max(np.linalg.norm(pts_scaled_back - pts_ref, axis=1)))


class TestTiLeChuDongDang(unittest.TestCase):
    def tearDown(self) -> None:
        for mods in (gc_mod._XLA_CACHE or {}).values():
            vp = mods.get("v21_plan")
            if vp is not None:
                getattr(vp, "_PLAN_CACHE", {}).clear()
                getattr(vp, "_IK_CACHE", {}).clear()
            rc = mods.get("robot_compose")
            if rc is not None:
                getattr(rc, "_LETTER_CACHE", {}).clear()
        gc.collect()

    def test_mac_dinh_va_ti_le_chu_hoa_va_bo_cuc_nhieu_dong(self) -> None:
        clean_env = {k: v for k, v in os.environ.items() if k != ENV_TI_LE_CHU_VIET}
        with patch.dict(os.environ, clean_env, clear=True):
            self.assertTrue(MAC_DINH_TI_LE_CHU_VIET)
            self.assertTrue(lay_che_do_ti_le_chu_viet_mac_dinh())
            self.assertFalse(lay_che_do_ti_le_chu_viet_mac_dinh({"ti_le_chu_viet": False}))

        cfg_tbl = doc_cau_hinh_ti_le_chu_viet()
        self.assertAlmostEqual(lay_he_so_chu_cao_u(cfg_tbl), 2.5)
        # Kiểm hệ số chữ cao đọc động từ JSON (ví dụ 2.17u = 130/60)
        cfg_217 = {**cfg_tbl, "don_vi_mac_dinh": {**cfg_tbl["don_vi_mac_dinh"], "he_so_chu_cao_u": 2.17}}
        self.assertAlmostEqual(_spec_ky_tu("H", cfg_217)["tong_cao_u"], 2.17)
        self.assertAlmostEqual(_spec_ky_tu("G", cfg_217)["y_bot_u"], -1.17)

        qd = tao_quy_dao("hoa", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.5"})
        tl = qd.meta["ti_le_chu_viet"]
        self.assertTrue(tl["bat"])
        self.assertEqual(tl["u_mm"], 40.0)
        self.assertEqual(tl["o_li_mm"], 20.0)
        recs = tl["char_records"]
        self.assertEqual([r["base_tok"] for r in recs], ["H", "O", "A"])
        # h = 2,5u (100mm), o = 1u (40mm), a = 1u (40mm), sai số <= 5% u
        self.assertLessEqual(abs(recs[0]["thuc_te_cao_mm"] - 100.0), 2.0)
        self.assertLessEqual(abs(recs[1]["thuc_te_cao_mm"] - 40.0), 2.0)
        self.assertLessEqual(abs(recs[2]["thuc_te_cao_mm"] - 40.0), 2.0)
        self.assertEqual(len({r["baseline_y_mm"] for r in recs}), 1)
        self.assertTrue(qd.meta["ik"]["ok"])
        self.assertEqual(qd.meta["ik"]["jump_count"], 0)

        # Kiểm nhiều dòng >= 5u khi có xuống dòng
        qd_2l = tao_quy_dao(
            "hoa\nquê",
            co_chu_mm=30.0,
            cfg={"phien_ban_xu_ly_anh": "V42.5", "ti_le_chu_viet": True},
        )
        ys = qd_2l.meta["ti_le_chu_viet"]["baselines_read_y_mm"]
        self.assertEqual(len(ys), 2)
        self.assertGreaterEqual(ys[1] - ys[0], 5.0 * 30.0 - 1e-6)

        # Kiểm khe hở thân chữ liền kề >= 0,3u (kể cả chữ có đuôi dưới như g, y, q)
        for sample in ("hoa", "quê hương", "học hỏi", "tiếng việt", "giải", "ABCDE GYIKL MNOPR", "ĐẸP NGÃ VÀ"):
            qd_s = tao_quy_dao(sample, co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.5", "ti_le_chu_viet": True})
            tl_s = qd_s.meta["ti_le_chu_viet"]
            self.assertTrue(tl_s["dat_khe_ho_03u"], f"Khe hở < 0.3u ở {sample!r}: {tl_s['khe_ho_theo_tieng_str']}")
            self.assertGreaterEqual(tl_s["khe_ho_nho_nhat_u"], 0.3 - 1e-6)

    def test_dong_dang_kho_co_va_giay_xoay_15_do(self) -> None:
        test_chars = ["A", "H", "G", "P", "Ê", "Ơ", "K", "X", "Á", "Ạ"]
        for ver in ("V42.5",):
            for ch in test_chars:
                for u_mm in (20.0, 40.0, 60.0):
                    with self.subTest(ver=ver, ch=ch, u=u_mm):
                        qd0 = tao_quy_dao(
                            ch,
                            co_chu_mm=u_mm,
                            vi_tri_giay={"tam_xy_mm": [400.0, 0.0], "paper_yaw_deg": 0.0},
                            cfg={"phien_ban_xu_ly_anh": ver, "ti_le_chu_viet": True, "chan_goc_but": False, "do_dam_net": {"bat": False}},
                        )
                        qd15 = tao_quy_dao(
                            ch,
                            co_chu_mm=u_mm,
                            vi_tri_giay={"tam_xy_mm": [400.0, 0.0], "paper_yaw_deg": 15.0},
                            cfg={"phien_ban_xu_ly_anh": ver, "ti_le_chu_viet": True, "chan_goc_but": False, "do_dam_net": {"bat": False}},
                        )
                        rec0 = qd0.meta["ti_le_chu_viet"]["char_records"][0]
                        g_base = lay_ky_tu_chuan(rec0["base_tok"], ver)
                        i0, i1 = rec0["base_idx_range"]

                        xy0_read, z0 = _robot_to_reading_canon(qd0.xyz_mm, center_xy=(400.0, 0.0), paper_z=0.0)
                        err_proc = _procrustes_no_rot_err_mm(xy0_read[i0:i1], g_base["xy_read"], rec0["scale_factor"])
                        self.assertLessEqual(err_proc, 0.01)
                        self.assertLessEqual(float(np.max(np.abs(z0[i0:i1] - g_base["z_abs"]))), 1e-6)
                        d_rpy0 = np.max(np.abs(qd0.rpy_deg[i0:i1] - g_base["rpy_deg"]))
                        self.assertLessEqual(float(d_rpy0), 1e-6)
                        self.assertTrue(np.array_equal(qd0.but_xuong[i0:i1], g_base["but_xuong"]))

                        if rec0["tone_idx_range"] is not None:
                            ti0, ti1 = rec0["tone_idx_range"]
                            tn_info = rec0["tone_info"]
                            g_tone = lay_dau_thanh_chuan(tn_info["tone_key"], ver)
                            err_t = _procrustes_no_rot_err_mm(xy0_read[ti0:ti1], g_tone["xy_read"], tn_info["s_tone"])
                            self.assertLessEqual(err_t, 0.01)
                            self.assertLessEqual(float(np.max(np.abs(z0[ti0:ti1] - g_tone["z_abs"]))), 1e-6)
                            self.assertLessEqual(float(np.max(np.abs(qd0.rpy_deg[ti0:ti1] - g_tone["rpy_deg"]))), 1e-6)

                        # Kiểm phép quay giấy 15°: XY xoay cứng 15°, Z không đổi, Roll/Pitch không đổi, Yaw +15°
                        self.assertEqual(len(qd15), len(qd0))
                        self.assertLessEqual(float(np.max(np.abs(qd15.xyz_mm[:, 2] - qd0.xyz_mm[:, 2]))), 1e-6)
                        self.assertLessEqual(float(np.max(np.abs(qd15.rpy_deg[:, 0] - qd0.rpy_deg[:, 0]))), 1e-6)
                        self.assertLessEqual(float(np.max(np.abs(qd15.rpy_deg[:, 1] - qd0.rpy_deg[:, 1]))), 1e-6)
                        self.assertLessEqual(float(np.max(np.abs((qd15.rpy_deg[:, 2] - qd0.rpy_deg[:, 2]) - 15.0))), 1e-6)

                        th = np.radians(15.0)
                        c_th, s_th = np.cos(th), np.sin(th)
                        dx0 = qd0.xyz_mm[:, 0] - 400.0
                        dy0 = qd0.xyz_mm[:, 1]
                        rx_exp = 400.0 + c_th * dx0 - s_th * dy0
                        ry_exp = s_th * dx0 + c_th * dy0
                        self.assertLessEqual(float(np.max(np.hypot(qd15.xyz_mm[:, 0] - rx_exp, qd15.xyz_mm[:, 1] - ry_exp))), 1e-6)

                        self.assertTrue(qd0.meta["ik"]["ok"])
                        self.assertEqual(qd0.meta["ik"]["jump_count"], 0)
                        self.assertTrue(qd15.meta["ik"]["ok"])
                        self.assertEqual(qd15.meta["ik"]["jump_count"], 0)

    def test_vuot_tam_voi_khong_tu_thu_nho_va_tuong_thich_hybrid300_topp(self) -> None:
        # Bài dài ở cỡ u=60mm chắc chắn vượt tầm với: KHÔNG được tự thu nhỏ, phải báo u_max + chia dòng
        qd_over = tao_quy_dao(
            "ABCDE GYIKL MNOPR",
            co_chu_mm=60.0,
            cfg={"phien_ban_xu_ly_anh": "V42.5", "ti_le_chu_viet": True},
        )
        self.assertEqual(qd_over.meta["co_chu_mm"], 60.0)
        cb = qd_over.meta["ti_le_chu_viet"]["canh_bao_tam_voi"]
        self.assertIsNotNone(cb)
        self.assertTrue(cb["vuot_tam_voi"])
        self.assertFalse(cb["tu_thu_nho"])
        self.assertGreater(cb["u_max_vua_tam_voi_mm"], 0.0)
        self.assertLess(cb["u_max_vua_tam_voi_mm"], 60.0)
        self.assertTrue(cb["de_xuat_chia_dong"])

        # Kết hợp cả 3 cờ: tỉ lệ chữ Việt + V42.5 hybrid(300) + TOPP-RA (lap_ke_hoach_khong_deu)
        qd_all = tao_quy_dao(
            "HOA QUẢ",
            co_chu_mm=30.0,
            cfg={
                "phien_ban_xu_ly_anh": "V42.5",
                "ti_le_chu_viet": True,
                "che_do_dinh_thoi_v425": "hybrid",
                "hybrid_w_ref_step_per_s": 300.0,
                "nguon_datn": "datn_v1",
            },
        )
        self.assertTrue(qd_all.meta["ti_le_chu_viet"]["bat"])
        self.assertEqual(qd_all.meta["dinh_thoi_v425"]["che_do"], "hybrid")
        from tich_hop.nguon_dong_hoc import lay_thong_so_nguon
        scales_cu = lay_thong_so_nguon("datn_v1").scales_step_per_deg
        kh_topp = lap_ke_hoach_khong_deu(qd_all, bat_co=True, v_max_rps=50.0, a_max_rps2=50.0, dt_s=0.02, nguon_datn="datn_v1", che_do_xuat="move")
        self.assertTrue(kh_topp.ok)
        kq_fw = kiem_tra_points_firmware(
            kh_topp.points,
            scales_cu,
            step_limit_hz=STEP_LIMIT_HZ,
            accel_limit_hz_s=ACCEL_LIMIT_HZ_S,
            kiem_tra_dung_cuoi=True,
        )
        self.assertTrue(kq_fw.ok, f"MOVE lỗi: {kq_fw.loi_dau_tien}")
        self.assertEqual(kq_fw.so_loi, 0)

    def test_chieu_rong_chu_chi_co_gian_x_va_giu_z_rpy_ik(self) -> None:
        qd1 = tao_quy_dao("HOA", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.5", "he_so_rong": 1.0, "chan_goc_but": False, "do_dam_net": {"bat": False}})
        qd08 = tao_quy_dao("HOA", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.5", "he_so_rong": 0.8, "chan_goc_but": False, "do_dam_net": {"bat": False}})
        self.assertTrue(qd1.meta["ti_le_chu_viet"]["dong_dang"])
        self.assertFalse(qd08.meta["ti_le_chu_viet"]["dong_dang"])
        self.assertTrue(qd08.meta["ik"]["ok"])
        self.assertEqual(qd08.meta["ik"]["jump_count"], 0)
        # Từng chữ cái: chỉ X trong mặt giấy co giãn 0.8x; Z, RPY, but_xuong và chiều cao Y giữ nguyên 100%
        recs1 = qd1.meta["ti_le_chu_viet"]["char_records"]
        recs08 = qd08.meta["ti_le_chu_viet"]["char_records"]
        self.assertEqual(len(recs1), len(recs08))
        for r1, r08 in zip(recs1, recs08):
            a0, a1 = r1["base_idx_range"]
            b0, b1 = r08["base_idx_range"]
            self.assertEqual(a1 - a0, b1 - b0)
            self.assertTrue(np.array_equal(qd08.but_xuong[b0:b1], qd1.but_xuong[a0:a1]))
            self.assertLessEqual(float(np.max(np.abs(qd08.xyz_mm[b0:b1, 2] - qd1.xyz_mm[a0:a1, 2]))), 1e-6)
            self.assertLessEqual(float(np.max(np.abs(qd08.rpy_deg[b0:b1] - qd1.rpy_deg[a0:a1]))), 1e-6)
            self.assertAlmostEqual(r08["thuc_te_cao_mm"], r1["thuc_te_cao_mm"], delta=0.05)
            # Trong hệ robot (yaw=0): Y robot = -X đọc nên bề rộng theo Y robot co giãn đúng 0.8x
            self.assertAlmostEqual(
                float(np.ptp(qd08.xyz_mm[b0:b1, 1])) / max(float(np.ptp(qd1.xyz_mm[a0:a1, 1])), 1e-6),
                0.8,
                delta=1e-4,
            )

    def test_gui_mac_dinh_hoa_40_he_so_rong_va_topp(self) -> None:
        import tkinter as tk
        from app import AppTichHop

        try:
            root = tk.Tk()
        except tk.TclError as exc:
            self.skipTest(f"Môi trường không có display Tk: {exc}")
            return
        root.withdraw()
        try:
            ui = AppTichHop(root, raise_errors=True)
            # Đã bỏ ô tick tỉ lệ chữ & ô khổ giấy; giữ các ô mới theo [CLAUDE 22:08]
            self.assertFalse(hasattr(ui, "var_ti_le_chu_viet"))
            self.assertFalse(hasattr(ui, "var_kho_giay"))
            self.assertTrue(hasattr(ui, "var_he_so_rong"))
            self.assertTrue(hasattr(ui, "var_kc_tu"))
            self.assertEqual(ui.var_plan_mode.get(), ui.PLAN_SMOOTH_LABEL)      # C53: mặc định êm
            self.assertIn(ui.PLAN_SMOOTH_LABEL, list(ui.cmb_plan_mode["values"]))
            self.assertIn(ui.PLAN_FIT_LABEL, list(ui.cmb_plan_mode["values"]))
            self.assertIn(ui.PLAN_TOPP_LABEL, list(ui.cmb_plan_mode["values"]))

            # Mặc định HOA cỡ 40 -> h ≈ 100 mm, o/a ≈ 40 mm, khoảng cách mặc định theo u
            ui.var_chuoi.set("HOA")
            ui.var_co_chu.set("40")
            qd = ui.on_tao_va_xem()
            assert qd is not None and ui.hien_thi is not None
            tl = qd.meta["ti_le_chu_viet"]
            self.assertTrue(tl["bat"])
            self.assertEqual(tl["kho_giay"], "FREE")
            self.assertAlmostEqual(tl["khoang_chu_mm"], 12.0, delta=0.01)
            self.assertAlmostEqual(tl["khoang_tu_mm"], 40.0, delta=0.01)
            self.assertAlmostEqual(tl["khoang_dong_mm"], 200.0, delta=0.01)
            recs = tl["char_records"]
            self.assertLessEqual(abs(recs[0]["thuc_te_cao_mm"] - 100.0), 2.0)
            self.assertLessEqual(abs(recs[1]["thuc_te_cao_mm"] - 40.0), 2.0)
            self.assertLessEqual(abs(recs[2]["thuc_te_cao_mm"] - 40.0), 2.0)
            ptd = ui.hien_thi["processed_true_dense"]
            self.assertGreater(float(np.ptp(ptd[ui.hien_thi["but_xuong_ref"], 0])), 90.0)

            # Kiểm định HOA cỡ 40 trên lịch mặc định (êm) và chuyển đổi sang fit_timing / TOPP
            kh_fast = ui.on_kiem_tra_kha_thi()
            assert kh_fast is not None
            self.assertTrue(kh_fast.ok, f"HOA mặc định phải ĐẠT: {kh_fast.issues}")
            self.assertFalse(bool((kh_fast.info or {}).get("vuot_timer4")))
            ui.var_plan_mode.set(ui.PLAN_FIT_LABEL)
            ui.var_vmax_rps.set("12.5")
            ui.var_amax_rps2.set("5")
            kh_fit = ui.on_kiem_tra_kha_thi()
            self.assertIsNotNone(kh_fit)
            assert kh_fit is not None
            self.assertTrue(kh_fit.ok, f"HOA fit_timing 12.5/5 (4000 ppr) phải ĐẠT: {kh_fit.issues}")
            self.assertFalse(bool((kh_fit.info or {}).get("vuot_timer4")))
            ui.var_plan_mode.set(ui.PLAN_TOPP_LABEL)
            kh_topp = ui.on_kiem_tra_kha_thi()
            assert kh_topp is not None
            self.assertTrue(kh_topp.ok)
            self.assertFalse(CHO_PHEP_LAP_LICH_KHONG_DEU)

            # Kiểm vượt tầm với khi khổ FREE: cảnh báo đỏ + không tự thu nhỏ
            ui.var_plan_mode.set(ui.PLAN_FAST_LABEL)
            ui.var_chuoi.set("ABCDE GYIKL MNOPR")
            ui.var_co_chu.set("60")
            qd_over = ui.on_tao_va_xem()
            assert qd_over is not None
            self.assertEqual(qd_over.meta["co_chu_mm"], 60.0)
            self.assertTrue(qd_over.meta["ti_le_chu_viet"]["canh_bao_tam_voi"]["vuot_tam_voi"])
            self.assertFalse(qd_over.meta["ti_le_chu_viet"]["canh_bao_tam_voi"]["tu_thu_nho"])
            self.assertEqual(str(ui.lbl_banner_kh.cget("foreground")), "#B91C1C")
        finally:
            root.destroy()


if __name__ == "__main__":
    unittest.main()
