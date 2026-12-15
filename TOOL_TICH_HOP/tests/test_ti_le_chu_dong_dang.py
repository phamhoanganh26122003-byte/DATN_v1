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
from tich_hop.lap_lich_khong_deu import lap_ke_hoach_khong_deu  # noqa: E402
from tich_hop.ti_le_chu_viet import (  # noqa: E402
    ENV_TI_LE_CHU_VIET,
    MAC_DINH_TI_LE_CHU_VIET,
    _robot_to_reading_canon,
    lay_che_do_ti_le_chu_viet_mac_dinh,
    lay_dau_thanh_chuan,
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
            self.assertFalse(MAC_DINH_TI_LE_CHU_VIET)
            self.assertFalse(lay_che_do_ti_le_chu_viet_mac_dinh())

        qd = tao_quy_dao("hoa", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.4", "ti_le_chu_viet": True})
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
            cfg={"phien_ban_xu_ly_anh": "V42.4", "ti_le_chu_viet": True},
        )
        ys = qd_2l.meta["ti_le_chu_viet"]["baselines_read_y_mm"]
        self.assertEqual(len(ys), 2)
        self.assertGreaterEqual(ys[1] - ys[0], 5.0 * 30.0 - 1e-6)

        # Kiểm khe hở thân chữ liền kề >= 0,3u (kể cả chữ có đuôi dưới như g, y, q)
        for sample in ("hoa", "quê hương", "học hỏi", "tiếng việt", "giải", "ABCDE GYIKL MNOPR", "ĐẸP NGÃ VÀ"):
            qd_s = tao_quy_dao(sample, co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.4", "ti_le_chu_viet": True})
            tl_s = qd_s.meta["ti_le_chu_viet"]
            self.assertTrue(tl_s["dat_khe_ho_03u"], f"Khe hở < 0.3u ở {sample!r}: {tl_s['khe_ho_theo_tieng_str']}")
            self.assertGreaterEqual(tl_s["khe_ho_nho_nhat_u"], 0.3 - 1e-6)

    def test_dong_dang_kho_co_va_giay_xoay_15_do(self) -> None:
        test_chars = ["A", "H", "G", "P", "Ê", "Ơ", "K", "X", "Á", "Ạ"]
        for ver in ("V42.4", "V42.5"):
            for ch in test_chars:
                for u_mm in (20.0, 40.0, 60.0):
                    with self.subTest(ver=ver, ch=ch, u=u_mm):
                        qd0 = tao_quy_dao(
                            ch,
                            co_chu_mm=u_mm,
                            vi_tri_giay={"tam_xy_mm": [400.0, 0.0], "paper_yaw_deg": 0.0},
                            cfg={"phien_ban_xu_ly_anh": ver, "ti_le_chu_viet": True},
                        )
                        qd15 = tao_quy_dao(
                            ch,
                            co_chu_mm=u_mm,
                            vi_tri_giay={"tam_xy_mm": [400.0, 0.0], "paper_yaw_deg": 15.0},
                            cfg={"phien_ban_xu_ly_anh": ver, "ti_le_chu_viet": True},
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
            cfg={"phien_ban_xu_ly_anh": "V42.4", "ti_le_chu_viet": True},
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
            },
        )
        self.assertTrue(qd_all.meta["ti_le_chu_viet"]["bat"])
        self.assertEqual(qd_all.meta["dinh_thoi_v425"]["che_do"], "hybrid")
        kh_topp = lap_ke_hoach_khong_deu(qd_all, bat_co=True, v_max_rps=50.0, a_max_rps2=50.0, dt_s=0.02)
        self.assertTrue(kh_topp.ok)
        kq_fw = kiem_tra_points_firmware(
            kh_topp.points,
            dk_mod.SCALES_STEP_PER_DEG,
            step_limit_hz=STEP_LIMIT_HZ,
            accel_limit_hz_s=ACCEL_LIMIT_HZ_S,
            kiem_tra_dung_cuoi=True,
        )
        self.assertTrue(kq_fw.ok, f"MOVE lỗi: {kq_fw.loi_dau_tien}")
        self.assertEqual(kq_fw.so_loi, 0)


if __name__ == "__main__":
    unittest.main()
