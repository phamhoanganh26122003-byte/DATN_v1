"""Kiểm thử A2 (không COM, không Excel): chuỗi -> QuyDao -> kiểm tra -> MOVE giả lập -> log -> GUI 4 tab."""
from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

import sys

sys.dont_write_bytecode = True

import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.dieu_khien import (
    DieuKhienSTM32,
    _load_giao_dien_modules,
    doc_log_thuc_nghiem,
    dong_goi_khung_move,
    kiem_tra_quy_dao,
    so_sanh_nhieu_log,
)
from tich_hop.ghep_chu import tao_quy_dao
from tich_hop.lqg.gains import doc_he_so
from tich_hop.stm32_link import SET_CTRL_MODE, TELEM_CTRL, TelemetryLog


class TestA2LuongDieuKhienKhongExcel(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.qd = tao_quy_dao("A", co_chu_mm=40.0)
        cls.kh = kiem_tra_quy_dao(cls.qd, bu_truoc=False)

    def test_01_luong_chuoi_quydao_kiemtra_move_gialap_khong_excel(self) -> None:
        """Chặn toàn bộ openpyxl.Workbook / load_workbook để chứng minh không đọc/ghi Excel."""
        import openpyxl

        def _cam_excel(*_args, **_kwargs):
            raise AssertionError("CẤM đọc/ghi Excel trong luồng điều khiển A2!")

        with (
            patch.object(openpyxl, "Workbook", side_effect=_cam_excel),
            patch.object(openpyxl, "load_workbook", side_effect=_cam_excel),
        ):
            qd = tao_quy_dao("A", co_chu_mm=40.0)
            kh = kiem_tra_quy_dao(qd, bu_truoc=False)
            self.assertTrue(kh.ok, f"Kế hoạch thất bại: {kh.issues}")
            self.assertGreater(kh.n_points, 10)
            self.assertGreater(kh.n_segments, 10)
            self.assertEqual(len(kh.prepacked_payloads), kh.n_segments)
            self.assertTrue(all(len(p) == 28 for p in kh.prepacked_payloads))

            ctl = DieuKhienSTM32(gia_lap=True)
            ctl.ket_noi_gia_lap()
            ctl.bat_dong_co(True)
            ctl.ve_home()

            with tempfile.TemporaryDirectory() as tmp:
                log_path = Path(tmp) / "run_gialap_test.jsonl"
                res = ctl.gui_va_chay(kh, log_path=log_path)
                self.assertTrue(res["ok"])
                self.assertTrue(res["gia_lap"])
                self.assertEqual(res["n_move_frames"], kh.n_segments)
                self.assertEqual(res["n_total_frames"], 1 + kh.n_segments)
                self.assertTrue(np.allclose(ctl.q_enc_deg, kh.points[-1, 1:7], atol=1e-2))
                self.assertTrue(log_path.is_file())

                # Kiểm chứng từng khung MOVE giải mã tròn qua protocol.Decoder
                proto = _load_giao_dien_modules()["protocol"]
                frames = dong_goi_khung_move(kh, start_seq=0)
                dec = proto.Decoder()
                decoded = dec.feed(b"".join(frames[:200]))
                self.assertEqual(dec.crc_errors, 0)
                self.assertEqual(len(decoded), min(200, len(frames)))
                self.assertTrue(all(item[0] == proto.MOVE and len(item[2]) == 28 for item in decoded))

                # Đọc lại file telemetry schema 2
                parsed = doc_log_thuc_nghiem(log_path, label="Giả lập KHONG")
                self.assertEqual(parsed["schema"], 2)
                self.assertEqual(parsed["cam_bien"], "chi_encoder_khong_IMU")
                self.assertGreater(parsed["n_samples"], 50)
                self.assertTrue(np.isfinite(parsed["metrics"]["TCP_RMS_mm"]))
                self.assertGreater(max(parsed["metrics"]["e_v_psd_band_rms"]), 0.0)

    def test_02_bu_truoc_mac_dinh_tat_va_tuy_chon_bat(self) -> None:
        self.assertFalse(self.kh.bu_truoc)
        self.assertIsNone(self.kh.du_bu_truoc_rad)
        kh_bt = kiem_tra_quy_dao(self.qd, bu_truoc=True)
        self.assertTrue(kh_bt.bu_truoc)
        self.assertIsNotNone(kh_bt.du_bu_truoc_rad)
        assert kh_bt.du_bu_truoc_rad is not None
        self.assertEqual(kh_bt.du_bu_truoc_rad.shape, (kh_bt.n_points, 6))
        self.assertTrue(np.all(np.isfinite(kh_bt.du_bu_truoc_rad)))
        self.assertGreater(np.max(np.abs(kh_bt.du_bu_truoc_rad)), 0.0)
        self.assertTrue(kh_bt.ok, f"Bù trước vượt giới hạn không mong đợi: {kh_bt.issues}")

    def test_03_khoa_doi_che_do_set_ctrl_mode_khi_dang_chay(self) -> None:
        proto = _load_giao_dien_modules()["protocol"]
        ctl = DieuKhienSTM32(gia_lap=True)
        ctl.ket_noi_gia_lap()
        frame = ctl.dat_che_do_dieu_khien(2, 0)
        decoded = proto.Decoder().feed(frame)
        self.assertEqual(len(decoded), 1)
        self.assertEqual(decoded[0][0], SET_CTRL_MODE)
        self.assertEqual(decoded[0][2], b"\x02\x00")

        ctl.running = True
        with self.assertRaises(RuntimeError):
            ctl.dat_che_do_dieu_khien(1, 1)
        ctl.running = False

        ctl.firmware_moving = True
        with self.assertRaises(RuntimeError):
            ctl.dat_che_do_dieu_khien(0, 0)
        ctl.firmware_moving = False

        ctl.queue_estimate = 3
        with self.assertRaises(RuntimeError):
            ctl.dat_che_do_dieu_khien(2, 1)

    def test_04_doc_va_so_sanh_log_schema2_schema1_va_type20(self) -> None:
        proto = _load_giao_dien_modules()["protocol"]
        gains = doc_he_so()
        with tempfile.TemporaryDirectory() as tmp:
            tdir = Path(tmp)
            p_s2 = tdir / "run_schema2_lqg.jsonl"
            p_s1 = tdir / "run_schema1_lqr.jsonl"
            p_t20 = tdir / "run_type20_khong.jsonl"

            # 1) Schema 2 (chỉ encoder + dòng hỏng giữa file)
            tlog2 = TelemetryLog(p_s2, gains=gains)
            n = 120
            for k in range(n):
                p = bytearray(116)
                struct.pack_into("<BBHIBBBBII", p, 0, 0, 2, k, k * 4000, 2, 1, 0, 0, 0, 300)
                q_ref = 0.05 * np.sin(2 * np.pi * 0.5 * (k * 0.004))
                struct.pack_into("<6i", p, 20, *[int(round(q_ref / gains["DQ_STEP"][j])) for j in range(6)])
                struct.pack_into("<6i", p, 44, *[int(round((q_ref - 2e-4) / (gains["DELTA_ENC"][j] * gains["ENC_SIGN"][j]))) for j in range(6)])
                struct.pack_into("<6h", p, 68, *([15] * 6))
                struct.pack_into("<6h", p, 80, *([250] * 6))
                struct.pack_into("<6h", p, 92, *([k % 3] * 6))
                struct.pack_into("<6h", p, 104, *([20] * 6))
                tlog2.feed(proto.frame(TELEM_CTRL, k & 0xFF, bytes(p)))
            with p_s2.open("a", encoding="utf-8") as fh:
                fh.write("{corrupted_json_line\n")

            # 2) Schema 1 cũ (nhét giá trị IMU giả lớn ở offset 104..116, xác nhận bị bỏ qua)
            tlog1 = TelemetryLog(p_s1, gains=gains)
            for k in range(80):
                p = bytearray(116)
                struct.pack_into("<BBHIBBBBII", p, 0, 0, 1, k, k * 5000, 1, 1, 1, 0, k * 5000, 350)
                struct.pack_into("<6i", p, 20, *([100] * 6))
                struct.pack_into("<6i", p, 44, *([90] * 6))
                struct.pack_into("<6h", p, 104, 16384, -16384, 16384, 500, -500, 500)
                tlog1.feed(proto.frame(TELEM_CTRL, k & 0xFF, bytes(p)))

            # 3) Legacy type 20
            tlog20 = TelemetryLog(p_t20, gains=gains)
            for k in range(60):
                p20 = struct.pack("<IHBB24f6h", k * 10, k, 0, 0, *([0.0] * 24), *([0] * 6))
                tlog20.feed(proto.frame(20, k & 0xFF, p20))

            r2 = doc_log_thuc_nghiem(p_s2, label="LQG schema 2")
            r1 = doc_log_thuc_nghiem(p_s1, label="LQR schema 1")
            r0 = doc_log_thuc_nghiem(p_t20, label="KHONG type 20")

            self.assertEqual(r2["malformed_lines"], 1)
            self.assertEqual(r2["n_samples"], n)
            self.assertEqual(r1["schema"], 1)
            self.assertEqual(r0["schema"], 0)
            self.assertNotIn("acc_raw", r1)

            table = so_sanh_nhieu_log([r0, r1, r2])
            self.assertEqual(len(table), 3)
            self.assertEqual([row["mode_name"] for row in table], ["KHONG", "LQR", "LQG"])

    def test_05_app_gui_4_tab_va_trang_thai_mac_dinh(self) -> None:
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
            self.assertEqual(len(ui.notebook.tabs()), 4)
            self.assertTrue(ui.var_gia_lap.get())
            self.assertFalse(ui.var_bu_truoc.get())
            self.assertEqual(ui.var_ctrl_mode.get(), 0)
            self.assertEqual(ui.var_ctrl_ap_dung.get(), 0)

            ui.var_chuoi.set("A")
            ui.var_co_chu.set("40")
            qd_ui = ui.on_tao_va_xem()
            self.assertIsNotNone(qd_ui)
            assert qd_ui is not None
            self.assertGreater(len(qd_ui), 10)

            ui.ke_hoach = self.kh
            ui._draw_ghep_chu_plot()
            ui._update_ghep_info_box()
            ui._refresh_status_views()
            root.update_idletasks()
        finally:
            root.destroy()


if __name__ == "__main__":
    unittest.main()
