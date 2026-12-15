"""Unit test cho A1: QuyDao va ghep_chu trong bo nho (khong mo COM, khong ghi ngoai TOOL_TICH_HOP)."""
from __future__ import annotations

import os
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
import openpyxl

os.environ.setdefault("MPLBACKEND", "Agg")
sys.dont_write_bytecode = True

TOOL_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = TOOL_ROOT.parent
XU_LY_ANH_ROOT = REPO_ROOT / "xu_ly_anh" / "GOI_THU_PHAP_V42_4_20261213" / "HE_THONG" / "CHUONG_TRINH"
ROBOT_V22_DIR = REPO_ROOT / "xu_ly_anh" / "GOI_THU_PHAP_V42_4_20261213" / "HE_THONG" / "ROBOT_V2_2"
GIAO_DIEN_ROOT = REPO_ROOT / "giao_dien_dieu_khien_stm32"

if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop import ghep_chu as gc_mod  # noqa: E402
from tich_hop.quy_dao import EXCEL_HEADER, QuyDao  # noqa: E402
from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402


def _make_sample_quydao(n: int = 10, with_q: bool = True) -> QuyDao:
    t = np.linspace(0.0, 0.9, n, dtype=np.float64)
    xyz = np.column_stack(
        [
            np.linspace(380.0, 410.0, n),
            np.linspace(-10.0, 10.0, n),
            np.linspace(15.0, -2.0, n),
        ]
    )
    rpy = np.tile(np.array([180.0, 0.0, 0.0], dtype=np.float64), (n, 1))
    but = xyz[:, 2] < -0.01
    q = np.zeros((n, 6), dtype=np.float64) if with_q else None
    if q is not None:
        q[:, 1] = 60.0
        q[:, 4] = -60.0
    return QuyDao(
        t_s=t,
        xyz_mm=xyz,
        rpy_deg=rpy,
        but_xuong=but,
        q_deg=q,
        meta={"chuoi": "TEST", "co_chu_mm": 40.0},
    )


class TestQuyDao(unittest.TestCase):
    def test_validate_ok_and_errors(self) -> None:
        qd = _make_sample_quydao(10, with_q=True)
        qd.validate(check_consecutive_xyz=True, check_joint_limits=True)

        # t_s khong tang nghiem ngat
        bad_t = _make_sample_quydao(5)
        bad_t.t_s[2] = bad_t.t_s[1]
        with self.assertRaises(ValueError):
            bad_t.validate()

        # NaN trong xyz_mm
        bad_nan = _make_sample_quydao(5)
        bad_nan.xyz_mm[1, 0] = np.nan
        with self.assertRaises(ValueError):
            bad_nan.validate()

        # Sai shape rpy_deg
        bad_shape = QuyDao(
            t_s=np.array([0.0, 0.1, 0.2]),
            xyz_mm=np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]]),
            rpy_deg=np.zeros((2, 3)),
            but_xuong=np.array([False, True, False]),
        )
        with self.assertRaises(ValueError):
            bad_shape.validate()

        # q_deg vuot gioi han khop
        bad_q = _make_sample_quydao(5, with_q=True)
        bad_q.q_deg[0, 1] = 175.0  # J2 max = 150
        with self.assertRaises(ValueError):
            bad_q.validate(check_joint_limits=True)

        # Trung XYZ lien tiep khi bat check_consecutive_xyz
        dup_xyz = _make_sample_quydao(4, with_q=False)
        dup_xyz.xyz_mm[2] = dup_xyz.xyz_mm[1]
        with self.assertRaises(ValueError):
            dup_xyz.validate(check_consecutive_xyz=True)

    def test_excel_rows_raw_d2_and_npz_roundtrip(self) -> None:
        for with_q in (True, False):
            qd = _make_sample_quydao(8, with_q=with_q)
            rows_no_hdr = qd.to_excel_rows(include_header=False)
            rows_hdr = qd.to_excel_rows(include_header=True)
            self.assertEqual(len(rows_no_hdr), 8)
            self.assertEqual(len(rows_hdr), 9)
            self.assertEqual(rows_hdr[0], EXCEL_HEADER)
            self.assertEqual(len(rows_no_hdr[0]), 7)

            raw_d2 = qd.to_raw_d2()
            self.assertEqual(raw_d2["worksheet"], "RAM_QUY_DAO")
            self.assertEqual(len(raw_d2["input_P"]), 8)
            self.assertEqual(len(raw_d2["input_RPY"]), 8)

            with tempfile.TemporaryDirectory() as td:
                npz_path = qd.save_npz(Path(td) / "test_qd.npz")
                qd2 = QuyDao.load_npz(npz_path)
                qd2.validate()
                np.testing.assert_array_equal(qd2.t_s, qd.t_s)
                np.testing.assert_array_equal(qd2.xyz_mm, qd.xyz_mm)
                np.testing.assert_array_equal(qd2.rpy_deg, qd.rpy_deg)
                np.testing.assert_array_equal(qd2.but_xuong, qd.but_xuong)
                if with_q:
                    np.testing.assert_array_equal(qd2.q_deg, qd.q_deg)
                else:
                    self.assertIsNone(qd2.q_deg)
                self.assertEqual(qd2.meta["chuoi"], "TEST")


class TestGhepChu(unittest.TestCase):
    def test_khoa_goc_va_an_toan(self) -> None:
        with self.assertRaises(ValueError):
            tao_quy_dao("L", 40.0, cfg={"small_tilt_keep": 0.5})
        with self.assertRaises(ValueError):
            tao_quy_dao("L", 40.0, cfg={"lock_true_video_angle": False})
        with self.assertRaises(ValueError):
            tao_quy_dao("L", 40.0, cfg={"max_tilt_deg": 55.0})
        with self.assertRaises(ValueError):
            tao_quy_dao("L", 40.0, cfg={"z_press_cap_mm": 12.0})

    def test_khop_excel_cu_hoa_qua_va_excel_cycle_ram(self) -> None:
        import json

        active_root = gc_mod.XU_LY_ANH_ROOT
        mods_active = gc_mod._load_xu_ly_anh_modules()
        rc = mods_active["robot_compose"]
        rde = mods_active["robot_d1_export"]

        raw_cfg = json.loads((active_root / "configs" / "tool_config.json").read_text("utf-8"))[
            "robot_d1_export"
        ]
        cfg_old = dict(rde.DEFAULTS)
        cfg_old.update(raw_cfg)
        cfg_old.update(
            v21_dir=str(ROBOT_V22_DIR),
            planner_dir=str(ROBOT_V22_DIR),
            letter_data_root=str(XU_LY_ANH_ROOT),
            letter_disk_cache=False,
        )

        # 1) Tao bang tao_quy_dao (tat ti_le_chu_viet de doi chieu truc tiep moc Excel V42.4 cu <= 1e-6)
        qd = tao_quy_dao(
            "HOA QUẢ",
            co_chu_mm=40.0,
            khoang_chu=8.0,
            khoang_dong=15.0,
            cfg={"ti_le_chu_viet": False},
        )
        qd.validate(check_consecutive_xyz=True, check_joint_limits=True)
        self.assertIsNotNone(qd.q_deg)
        self.assertTrue(qd.meta["ik"]["ok"])
        self.assertIn("tong_hop", qd.meta["sha1_xu_ly_anh"])

        # 2) Xuat Excel bang compose_text cua phien ban mac dinh vao thu muc tam de doi chieu <= 1e-6
        with tempfile.TemporaryDirectory() as td:
            man_old = rc.compose_text(
                active_root,
                "HOA QUẢ",
                config=cfg_old,
                layout={"letter_height_mm": 40.0, "gap_mm": 8.0, "line_gap_mm": 15.0},
                out_dir=Path(td),
                check_ik=True,
            )
            xlsx_files = [Path(td) / man_old["file"]]
            wb = openpyxl.load_workbook(xlsx_files[0], data_only=True)
            ws = wb.active
            excel_rows = [
                r[:7] for r in list(ws.iter_rows(values_only=True))[1:] if r and r[0] is not None
            ]
            wb.close()
            arr_old = np.asarray(excel_rows, dtype=np.float64)

        parts_qd = qd.tach_cac_phan()
        self.assertEqual(len(parts_qd), 1)
        self.assertEqual(parts_qd[0].shape, arr_old.shape)
        max_xyz = float(np.max(np.abs(parts_qd[0][:, :3] - arr_old[:, :3])))
        max_rpy = float(np.max(np.abs(parts_qd[0][:, 3:6] - arr_old[:, 3:6])))
        max_t = float(np.max(np.abs(parts_qd[0][:, 6] - arr_old[:, 6])))
        self.assertLessEqual(max_xyz, 1e-6)
        self.assertLessEqual(max_rpy, 1e-6)
        self.assertLessEqual(max_t, 1e-6)

        # 3) Nap thang QuyDao.to_raw_d2() (chu "L") vao excel_cycle cua giao_dien (khong qua Excel)
        qd_l = tao_quy_dao("L", co_chu_mm=40.0)
        gd_str = str(GIAO_DIEN_ROOT)
        if gd_str not in sys.path:
            sys.path.insert(0, gd_str)
        from modules.trajectory import excel_cycle, to_segments  # type: ignore

        ratios = (18, 70, 100, 33, 21, 1)
        scales = tuple(400.0 * r / 360.0 for r in ratios)
        info = {}
        pts = excel_cycle(
            None,
            spacing_mm=3.0,
            dt_s=0.03,
            steps_per_degree=scales,
            info=info,
            max_rate=50000,
            max_accel=20000,
            raw_data=qd_l.to_raw_d2(),
        )
        segs = list(to_segments(pts, scales, max_rate=50000, max_accel=20000))
        self.assertGreater(len(pts), 10)
        self.assertGreater(len(segs), 10)

    def test_khong_gioi_han_a4_va_bao_loi_ik_ngoai_tam_voi(self) -> None:
        # Khong gioi han A4/A3: bo wrap/fit theo to giay
        qd_free = tao_quy_dao(
            "L I L",
            co_chu_mm=40.0,
            vi_tri_giay={"kho_giay": "KHONG", "tam_xy_mm": [400.0, 0.0]},
        )
        qd_free.validate()
        self.assertFalse(qd_free.meta["vi_tri_giay"]["wrap"])

        # Dat giay xa ngoai tam voi robot -> phai bao diem IK loi ro rang
        qd_out = tao_quy_dao(
            "L",
            co_chu_mm=40.0,
            vi_tri_giay={"tam_xy_mm": [2000.0, 0.0]},
        )
        qd_out.validate(check_joint_limits=False)
        self.assertIsNone(qd_out.q_deg)
        self.assertFalse(qd_out.meta["ik"]["ok"])
        self.assertGreater(qd_out.meta["ik"]["failed_count"], 0)
        self.assertGreater(len(qd_out.meta["ik"]["failed_points"]), 0)
        self.assertFalse(qd_out.meta["tam_voi_robot"]["trong_tam_voi_hinh_hoc"])


if __name__ == "__main__":
    unittest.main()
