"""Unit test cho 1b: dinh_thoi_v425 (sau co cau hinh, mac dinh TAT, giu nguyen 100% hinh hoc V42.5)."""
from __future__ import annotations

import hashlib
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
REPO_ROOT = TOOL_ROOT.parent
V424_ROOT = REPO_ROOT / "xu_ly_anh" / "GOI_THU_PHAP_V42_4_20261213" / "HE_THONG" / "CHUONG_TRINH"

if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop import ghep_chu as gc_mod  # noqa: E402
from tich_hop.dieu_khien import kiem_tra_quy_dao  # noqa: E402
from tich_hop.dinh_thoi_v425 import (  # noqa: E402
    ENV_DINH_THOI_V425,
    MAC_DINH_DINH_THOI_V425,
    MAC_DINH_HYBRID_W_REF_STEP_S,
    lay_che_do_dinh_thoi_mac_dinh,
    sha256_hinh_hoc,
    tinh_tuong_quan_nhip_viet,
)
from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402


class TestA2DinhThoiV425(unittest.TestCase):
    def tearDown(self) -> None:
        import gc

        for mods in (gc_mod._XLA_CACHE or {}).values():
            vp = mods.get("v21_plan")
            if vp is not None:
                getattr(vp, "_PLAN_CACHE", {}).clear()
                getattr(vp, "_IK_CACHE", {}).clear()
            rc = mods.get("robot_compose")
            if rc is not None:
                getattr(rc, "_LETTER_CACHE", {}).clear()
        gc.collect()

    def test_mac_dinh_la_v425_va_co_retime_tat(self) -> None:
        clean_env = {
            k: v
            for k, v in os.environ.items()
            if k not in ("TOOL_TICH_HOP_XLA_VERSION", ENV_DINH_THOI_V425)
        }
        with patch.dict(os.environ, clean_env, clear=True):
            self.assertEqual(gc_mod.MAC_DINH_PHIEN_BAN_XLA, "V42.5")
            self.assertEqual(gc_mod.lay_phien_ban_xla_mac_dinh(), "V42.5")
            self.assertEqual(MAC_DINH_DINH_THOI_V425, "tat")
            self.assertEqual(lay_che_do_dinh_thoi_mac_dinh(), "tat")
            # Mốc 1b (thời gian tuyệt đối & mapped_V424_time_by_arc) đo trên chữ gốc trước khi bật mặc định tỉ lệ chữ
            qd_v425_default = tao_quy_dao("I", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.5", "ti_le_chu_viet": False})
            self.assertNotIn("dinh_thoi_v425", qd_v425_default.meta)

    def test_bao_loi_che_do_sai_va_giu_sha_goi_goc(self) -> None:
        with self.assertRaises(ValueError):
            tao_quy_dao(
                "I",
                co_chu_mm=40.0,
                cfg={"phien_ban_xu_ly_anh": "V42.5", "che_do_dinh_thoi_v425": "che_do_la"},
            )

        expected = {
            "core/v42_noi_thang.py": "4a0f708c",
            "core/v42_diem_sach.py": "7466cf47",
            "core/expressive_path.py": "88a9910b",
            "core/robot_compose.py": "7c91eb67",
            "configs/tool_config.json": "482371e9",
        }
        for rel, prefix in expected.items():
            p = V424_ROOT / rel
            digest = hashlib.sha1(p.read_bytes()).hexdigest()
            self.assertTrue(digest.startswith(prefix), f"SHA-1 {rel} thay doi: {digest}")

    def test_chu_a_v425_dinh_thoi_lai_giu_hinh_hoc_va_khop_do_nhay(self) -> None:
        # Đối chiếu mốc fit_timing 400 PPR trên nguồn datn_v1 (96.34 / 106.26 / 119.50 s)
        qd_goc = tao_quy_dao(
            "A",
            co_chu_mm=40.0,
            cfg={"phien_ban_xu_ly_anh": "V42.5", "che_do_dinh_thoi_v425": "tat", "ti_le_chu_viet": False, "nguon_datn": "datn_v1"},
        )
        sha_goc = sha256_hinh_hoc(qd_goc.xyz_mm, qd_goc.rpy_deg, qd_goc.q_deg, qd_goc.but_xuong)

        for mode, exp_d2 in (
            ("mapped_V424_time_by_arc", 96.34),
            ("uniform_knots", 106.26),
            ("XYZ_arc", 119.50),
        ):
            with self.subTest(mode=mode):
                qd_new = tao_quy_dao(
                    "A",
                    co_chu_mm=40.0,
                    cfg={"phien_ban_xu_ly_anh": "V42.5", "che_do_dinh_thoi_v425": mode, "ti_le_chu_viet": False, "nguon_datn": "datn_v1"},
                )
                self.assertTrue(np.array_equal(qd_new.xyz_mm, qd_goc.xyz_mm))
                self.assertTrue(np.array_equal(qd_new.rpy_deg, qd_goc.rpy_deg))
                self.assertTrue(np.array_equal(qd_new.but_xuong, qd_goc.but_xuong))
                assert qd_goc.q_deg is not None and qd_new.q_deg is not None
                self.assertTrue(np.array_equal(qd_new.q_deg, qd_goc.q_deg))

                sha_new = sha256_hinh_hoc(qd_new.xyz_mm, qd_new.rpy_deg, qd_new.q_deg, qd_new.but_xuong)
                self.assertEqual(sha_new, sha_goc)
                dt_meta = qd_new.meta["dinh_thoi_v425"]
                self.assertEqual(dt_meta["che_do"], mode)
                self.assertTrue(dt_meta["kich_hoat"])
                self.assertTrue(dt_meta["hinh_hoc_trung_khop"])
                self.assertEqual(dt_meta["sha256_hinh_hoc_truoc"], sha_goc)
                self.assertEqual(dt_meta["sha256_hinh_hoc_sau"], sha_goc)

                kh = kiem_tra_quy_dao(
                    qd_new, v_max_rps=50.0, a_max_rps2=50.0, dt_s=0.02, bu_truoc=False, che_do_lap_lich="fit_timing", nguon_datn="datn_v1"
                )
                self.assertTrue(kh.ok, f"{mode} khong dat lap lich: {kh.issues}")
                self.assertAlmostEqual(kh.phase_durations_s[1], exp_d2, delta=0.05)

    def test_chuoi_nhieu_chu_hoa_qua_mapped_v424_time_by_arc(self) -> None:
        qd_goc = tao_quy_dao(
            "HOA QUẢ",
            co_chu_mm=40.0,
            khoang_chu=8.0,
            khoang_dong=15.0,
            cfg={"phien_ban_xu_ly_anh": "V42.5", "che_do_dinh_thoi_v425": "tat", "ti_le_chu_viet": False, "nguon_datn": "datn_v1"},
        )
        qd_new = tao_quy_dao(
            "HOA QUẢ",
            co_chu_mm=40.0,
            khoang_chu=8.0,
            khoang_dong=15.0,
            cfg={"phien_ban_xu_ly_anh": "V42.5", "che_do_dinh_thoi_v425": "mapped_V424_time_by_arc", "ti_le_chu_viet": False, "nguon_datn": "datn_v1"},
        )
        self.assertEqual(
            sha256_hinh_hoc(qd_goc.xyz_mm, qd_goc.rpy_deg, qd_goc.q_deg, qd_goc.but_xuong),
            sha256_hinh_hoc(qd_new.xyz_mm, qd_new.rpy_deg, qd_new.q_deg, qd_new.but_xuong),
        )
        kh = kiem_tra_quy_dao(
            qd_new, v_max_rps=50.0, a_max_rps2=50.0, dt_s=0.03, bu_truoc=False, che_do_lap_lich="fit_timing", nguon_datn="datn_v1"
        )
        self.assertTrue(kh.ok, f"HOA QUA mapped_V424 khong dat: {kh.issues}")

    def test_hybrid_va_tuong_quan_nhip_viet_pearson(self) -> None:
        self.assertAlmostEqual(MAC_DINH_HYBRID_W_REF_STEP_S, 300.0)
        qd_goc = tao_quy_dao(
            "A",
            co_chu_mm=40.0,
            cfg={"phien_ban_xu_ly_anh": "V42.5", "che_do_dinh_thoi_v425": "tat", "ti_le_chu_viet": False, "nguon_datn": "datn_v1"},
        )
        sha_goc = sha256_hinh_hoc(qd_goc.xyz_mm, qd_goc.rpy_deg, qd_goc.q_deg, qd_goc.but_xuong)
        qd_h = tao_quy_dao(
            "A",
            co_chu_mm=40.0,
            cfg={"phien_ban_xu_ly_anh": "V42.5", "che_do_dinh_thoi_v425": "hybrid", "ti_le_chu_viet": False, "nguon_datn": "datn_v1"},
        )
        qd_h300 = tao_quy_dao(
            "A",
            co_chu_mm=40.0,
            cfg={"phien_ban_xu_ly_anh": "V42.5", "che_do_dinh_thoi_v425": "hybrid:300", "ti_le_chu_viet": False, "nguon_datn": "datn_v1"},
        )
        self.assertTrue(np.allclose(qd_h.t_s, qd_h300.t_s, atol=1e-12))
        self.assertEqual(
            sha256_hinh_hoc(qd_h.xyz_mm, qd_h.rpy_deg, qd_h.q_deg, qd_h.but_xuong),
            sha_goc,
        )
        dt_meta = qd_h.meta["dinh_thoi_v425"]
        self.assertEqual(dt_meta["che_do"], "hybrid")
        self.assertAlmostEqual(float(dt_meta["hybrid_w_ref_step_per_s"]), 300.0)
        self.assertTrue(dt_meta["hinh_hoc_trung_khop"])
        self.assertIsNotNone(dt_meta["pearson_nhip_viet"])
        self.assertGreaterEqual(float(dt_meta["pearson_nhip_viet"]), -1.0)
        self.assertLessEqual(float(dt_meta["pearson_nhip_viet"]), 1.0)

        kh = kiem_tra_quy_dao(
            qd_h, v_max_rps=50.0, a_max_rps2=50.0, dt_s=0.02, bu_truoc=False, che_do_lap_lich="fit_timing", nguon_datn="datn_v1"
        )
        self.assertTrue(kh.ok)
        # Sau LENH 09c, 1 phan 20 ms cua hybrid:300 (33.16 s) co dZ_s=0.0776 > 0.020 mm
        # nen bo chia da phan tu dong chia nho giu sai so cung s <= 0.020/0.050 mm.
        self.assertTrue(kh.info.get("dat_cung_s"))
        self.assertLessEqual(float(kh.info.get("max_dz_s_mm", 99.0)), 0.020 + 1e-6)
        self.assertLessEqual(float(kh.info.get("max_dxy_s_mm", 99.0)), 0.050 + 1e-6)
        self.assertAlmostEqual(kh.phase_durations_s[1], 18.40, delta=0.05)

        nhip_self = tinh_tuong_quan_nhip_viet(qd_goc.xyz_mm, qd_goc.but_xuong, qd_goc.t_s, qd_goc.t_s)
        self.assertAlmostEqual(float(nhip_self["pearson_r"]), 1.0, places=9)

        with self.assertRaises(ValueError):
            tao_quy_dao(
                "I",
                co_chu_mm=40.0,
                cfg={"phien_ban_xu_ly_anh": "V42.5", "che_do_dinh_thoi_v425": "hybrid:-10"},
            )


if __name__ == "__main__":
    unittest.main()
