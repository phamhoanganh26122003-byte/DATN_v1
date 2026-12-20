"""C22 (20/12/2026): form STM32 v461 làm cửa sổ chính, nhúng ghép chữ RPY + xử lý rung LQR/LQG. Không mở COM."""
from __future__ import annotations

import tkinter as tk
import unittest
from unittest.mock import MagicMock, PropertyMock, patch

import numpy as np

from tich_hop import bang_stm32_day_du as bsd


@unittest.skipUnless(bsd.REALTIME_V461_KEM.is_file(), "thiếu nguon_v461/python/realtime.py")
class TestC22FormV461(unittest.TestCase):
    def test_form_v461_ghep_chu_rpy_va_lenh_rung(self) -> None:
        from tich_hop.form_v461 import KIND_CTRL_MODE, TIEU_DE_GHEP, TIEU_DE_RUNG, tao_lop_form
        from tich_hop.stm32_link import encode_ctrl_status_v461_payload

        FormV461, nguon = tao_lop_form(bsd.REALTIME_V461_KEM)
        self.assertEqual(nguon.phien_ban, "v461")
        root = tk.Tk()
        root.withdraw()
        with patch("serial.Serial", side_effect=AssertionError("không được mở COM trong test")):
            f = FormV461(root, raise_errors=True)
            try:
                self.assertIn(TIEU_DE_GHEP, f.features)
                self.assertIn(TIEU_DE_RUNG, f.features)
                # ghép chữ + RPY → nạp vào form bằng hàm nạp gốc
                f.tth_var_chuoi.set("H")
                f.tth_var_co.set("40")
                res = f.tth_ghep_va_nap()
                self.assertIsNotNone(res)
                qd = f._tth_engine.quy_dao
                pts = np.asarray(f.raw_d2_points, dtype=float)
                d = np.min(np.linalg.norm(pts[:, None, :3] - np.asarray(qd.xyz_mm)[None, :, :], axis=2), axis=1)
                self.assertLessEqual(float(d.max()), 1e-9)
                self.assertEqual(len(f.raw_d2_rpy), len(pts))
                self.assertIn("lech_huong_deg", res["kiem_rpy_dau_but"])
                self.assertLessEqual(res["kiem_rpy_dau_but"]["lech_huong_deg"], 1e-6)
                # lệnh rung: chưa kết nối → chặn
                with self.assertRaises(RuntimeError):
                    f.tth_gui_che_do()
                # giả lập link mở (không có cổng thật)
                p_open = patch.object(type(f.link), "is_open", new_callable=PropertyMock, return_value=True)
                p_open.start()
                f.link.send = MagicMock()
                f.tth_var_mode.set(3)
                f.tth_var_apply.set(0)
                self.assertTrue(f.tth_gui_che_do())
                self.assertEqual(f.link.send.call_args_list[0].args, (KIND_CTRL_MODE, bytes([3, 0])))
                # áp dụng khi firmware chưa báo ảnh B → chặn
                f.tth_var_apply.set(1)
                with self.assertRaises(RuntimeError):
                    f.tth_gui_che_do()
                # khung 0x96 ảnh B qua hook observe_packet
                pl = encode_ctrl_status_v461_payload(3, 0, 1, 1000, [0] * 6, [0] * 6, [0] * 6, flags=0x10, ext86=True)
                f.link.observe_packet(0x96, 1, pl, 0.0)
                self.assertTrue(f._tth_status["image_b"])
                f.link.send.reset_mock()
                self.assertTrue(f.tth_gui_che_do())
                self.assertEqual(f.link.send.call_args_list[0].args, (KIND_CTRL_MODE, bytes([3, 1])))
                # mode 0 không được áp dụng; robot đang chạy → chặn
                f.tth_var_mode.set(0)
                with self.assertRaises(ValueError):
                    f.tth_gui_che_do()
                f.tth_var_mode.set(1)
                f.tth_var_apply.set(0)
                f.running = True
                with self.assertRaises(RuntimeError):
                    f.tth_gui_che_do()
                f.running = False
                p_open.stop()
            finally:
                try:
                    f._close()
                except Exception:
                    pass


if __name__ == "__main__":
    unittest.main()
