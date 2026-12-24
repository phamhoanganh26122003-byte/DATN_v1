"""C21 (20/12/2026): gộp bảng STM32 đầy đủ (realtime.py) vào tool — không mở COM thật."""
from __future__ import annotations

import os
import shutil
import tempfile
import tkinter as tk
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tich_hop import bang_stm32_day_du as bsd

BANG_CU = bsd.REALTIME_REPO if bsd.REALTIME_REPO.is_file() else bsd.REALTIME_V461_KEM   # realtime.py kiểu cũ, mở cửa sổ riêng


class TestC21NhanDienNguon(unittest.TestCase):
    def test_repo_la_v460_cu_khoa_com(self) -> None:
        with patch.dict(os.environ, {bsd.ENV_REALTIME: str(BANG_CU)}):
            n = bsd.tim_realtime()
        if n.phien_ban != "v460_cu":
            self.skipTest("C33: giao diện v460 đã bỏ khỏi repo, realtime.py đi kèm là v461")
        self.assertEqual(n.phien_ban, "v460_cu")
        self.assertFalse(n.cho_phep_com)
        self.assertEqual(n.nguon_chon, "env")

    @unittest.skipUnless(bsd.THONG_SO_V461.exists(), "thiếu nguon_v461")
    def test_ban_v461_cho_phep_com(self) -> None:
        d = Path(tempfile.mkdtemp())
        try:
            (d / "modules").mkdir()
            shutil.copyfile(bsd.THONG_SO_V461, d / "modules" / "thong_so_robot.py")
            (d / "realtime.py").write_text("# gia lap\n", encoding="utf-8")
            n = bsd.tim_realtime(d / "realtime.py")
            self.assertEqual(n.phien_ban, "v461")
            self.assertTrue(n.cho_phep_com)
            (d / "modules" / "thong_so_robot.py").write_text("X = 1\n", encoding="utf-8")
            self.assertEqual(bsd.tim_realtime(d / "realtime.py").phien_ban, "khong_ro")
        finally:
            shutil.rmtree(d, ignore_errors=True)


class TestC21GopGiaoDien(unittest.TestCase):
    def test_mo_bang_dua_quy_dao_mot_chu_com(self) -> None:
        from app import AppTichHop

        root = tk.Tk()
        root.withdraw()
        try:
            with patch.dict(os.environ, {bsd.ENV_REALTIME: str(BANG_CU)}):
                ui = AppTichHop(root, raise_errors=True)
                self.assertIn("5. Robot thật", [ui.notebook.tab(t, "text") for t in ui.notebook.tabs()])
                ui.var_chuoi.set("H")
                qd = ui.on_tao_va_xem()
                self.assertIsNotNone(qd)
                bang = ui.on_mo_bang_stm32()
                self.assertIsNotNone(bang)
                self.assertTrue(ui._bang_stm32_dang_mo())
                # v460: Link.open bị khóa (RuntimeError); v461: cổng không tồn tại (OSError). Cả hai đều không mở COM thật
                with self.assertRaises((RuntimeError, OSError)):
                    bang.app.link.open("COM_KHONG_TON_TAI", 460800)
                self.assertFalse(bang.dang_ket_noi())
                # một chủ COM: Tab 2 không kết nối COM thật khi bảng mở
                ui.var_gia_lap.set(False)
                with self.assertRaises(RuntimeError):
                    ui.on_ket_noi()
                ui.var_gia_lap.set(True)
                res = ui.on_dua_quy_dao_sang_bang()
                self.assertIsNotNone(res)
                pts = np.asarray(bang.app.raw_d2_points, dtype=float)
                xyz = np.asarray(ui.quy_dao.xyz_mm, dtype=float)
                self.assertGreaterEqual(len(pts), 2)
                # mọi điểm bảng nạp là điểm của QuyDao (bảng chỉ bỏ dòng trùng)
                d = np.min(np.linalg.norm(pts[:, None, :3] - xyz[None, :, :], axis=2), axis=1)
                self.assertLessEqual(float(d.max()), 1e-9)
                np.testing.assert_allclose(pts[0, :3], xyz[0], atol=1e-9)
                np.testing.assert_allclose(pts[-1, :3], xyz[-1], atol=1e-9)
                self.assertTrue(Path(res["file_tam"]).is_file())
                ui.on_dong_bang_stm32()
                self.assertFalse(ui._bang_stm32_dang_mo())
                ui.on_ket_noi()  # giả lập: được phép sau khi đóng bảng
                self.assertTrue(ui.ctl.connected)
                ui.on_ngat_ket_noi()
        finally:
            try:
                root.destroy()
            except tk.TclError:
                pass


@unittest.skipUnless(bsd.REALTIME_V461_KEM.is_file(), "thiếu nguon_v461/python/realtime.py")
class TestC21BangV461(unittest.TestCase):
    def test_mo_bang_v461_dua_quy_dao_khong_mo_com(self) -> None:
        from app import AppTichHop

        n = bsd.tim_realtime(bsd.REALTIME_V461_KEM)
        self.assertEqual(n.phien_ban, "v461")
        self.assertTrue(n.cho_phep_com)
        root = tk.Tk()
        root.withdraw()
        try:
            with patch.dict(os.environ, {bsd.ENV_REALTIME: str(bsd.REALTIME_V461_KEM)}):
                ui = AppTichHop(root, raise_errors=True)
                ui.var_chuoi.set("H")
                self.assertIsNotNone(ui.on_tao_va_xem())
                with patch("serial.Serial", side_effect=AssertionError("không được mở COM trong test")):
                    bang = ui.on_mo_bang_stm32()
                    self.assertIsNotNone(bang)
                    self.assertEqual(bang.nguon.phien_ban, "v461")
                    self.assertFalse(bang.dang_ket_noi())
                    self.assertEqual(int(bang.mod.QUEUE_CAP), 64)
                    res = ui.on_dua_quy_dao_sang_bang()
                    self.assertIsNotNone(res)
                    pts = np.asarray(bang.app.raw_d2_points, dtype=float)
                    xyz = np.asarray(ui.quy_dao.xyz_mm, dtype=float)
                    d = np.min(np.linalg.norm(pts[:, None, :3] - xyz[None, :, :], axis=2), axis=1)
                    self.assertLessEqual(float(d.max()), 1e-9)
                    ui.var_gia_lap.set(False)
                    with self.assertRaises(RuntimeError):
                        ui.on_ket_noi()
                    ui.var_gia_lap.set(True)
                    ui.on_dong_bang_stm32()
                self.assertFalse(ui._bang_stm32_dang_mo())
        finally:
            try:
                root.destroy()
            except tk.TclError:
                pass


if __name__ == "__main__":
    unittest.main()
