"""Kiểm thử A2 (không COM, không Excel):
- Luồng chuỗi -> QuyDao -> kiểm tra khả thi -> MOVE giả lập -> log -> GUI 4 tab
- Mặc định giao_dien (Baud 460800 8N1, V=50 rps, A=10 rps², trần 125/50 rps)
- Tách thời gian viết vs di chuyển & đối chiếu fit_timing vs excel_cycle
- Hiển thị hướng đọc, đường đã xử lý dày + robot + nút chỉnh 2a/2c + B1/B3x
- Tab LQR/LQG dùng lqg_gains_v2.h + lqr_gains.h khớp results/C4_so_sanh.csv
"""
from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

import sys

sys.dont_write_bytecode = True

import csv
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
    CAP_AMAX_RPS2,
    CAP_MAX_ACCEL,
    CAP_MAX_RATE,
    CAP_VMAX_RPS,
    DEFAULT_AMAX_RPS2,
    DEFAULT_BAUDRATE,
    DEFAULT_MAX_ACCEL,
    DEFAULT_MAX_RATE,
    DEFAULT_VMAX_RPS,
    DieuKhienSTM32,
    SERIAL_FORMAT,
    _load_giao_dien_modules,
    chuyen_sang_huong_doc,
    doc_log_thuc_nghiem,
    dong_goi_khung_move,
    kiem_tra_quy_dao,
    so_sanh_nhieu_log,
    tao_quy_dao_kem_hien_thi,
)
from tich_hop.ghep_chu import tao_quy_dao
from tich_hop.lqg.gains import DEFAULT_LQG_V2_HEADER, DEFAULT_LQR_HEADER, doc_he_so, doc_he_so_lqr
from tich_hop.stm32_link import SET_CTRL_MODE, TELEM_CTRL, TelemetryLog


class TestA2LuongDieuKhienKhongExcel(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.qd = tao_quy_dao("A", co_chu_mm=40.0)
        cls.kh = kiem_tra_quy_dao(cls.qd, bu_truoc=False)

    def tearDown(self) -> None:
        import gc
        import matplotlib.pyplot as plt

        plt.close("all")
        gc.collect()

    def test_00_mac_dinh_va_tran_lay_tu_giao_dien(self) -> None:
        # LENH 13: đồng bộ mặc định sang nguon_v461 (4000 ppr, NEMA23 45V an toàn, MOVE trần 50k/20k = 12.5/5 rps)
        self.assertEqual(DEFAULT_BAUDRATE, 460800)
        self.assertEqual(SERIAL_FORMAT, "8N1")
        self.assertAlmostEqual(DEFAULT_VMAX_RPS, 4.5)
        self.assertAlmostEqual(DEFAULT_AMAX_RPS2, 6.0)
        self.assertEqual(DEFAULT_MAX_RATE, 18000)
        self.assertEqual(DEFAULT_MAX_ACCEL, 24000)
        self.assertAlmostEqual(CAP_VMAX_RPS, 13.9)
        self.assertAlmostEqual(CAP_AMAX_RPS2, 30.0)
        self.assertEqual(CAP_MAX_RATE, 55600)
        self.assertEqual(CAP_MAX_ACCEL, 120000)

        kh_vuot = kiem_tra_quy_dao(self.qd, v_max_rps=130.0, a_max_rps2=55.0)
        self.assertFalse(kh_vuot.ok)
        self.assertTrue(len(kh_vuot.issues) > 0)
        kh_vuot_cu = kiem_tra_quy_dao(self.qd, v_max_rps=130.0, a_max_rps2=55.0, nguon_datn="datn_v1")
        self.assertFalse(kh_vuot_cu.ok)
        self.assertTrue(any("vượt trần firmware" in iss for iss in kh_vuot_cu.issues))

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
            self.assertEqual(kh.che_do_lap_lich, "viet_nhanh_nhat")
            self.assertGreaterEqual(kh.dt_us_thuc_te, 10000)
            self.assertLessEqual(kh.dt_us_thuc_te, 60000)
            self.assertEqual(kh.dt_us_thuc_te % 10, 0)
            self.assertFalse(bool((kh.info or {}).get("vuot_timer4")))
            self.assertTrue(bool(((kh.info or {}).get("bang_thong") or {}).get("ok")))
            self.assertEqual(int(((kh.info or {}).get("oracle_c") or {}).get("so_loi", 0)), 0)
            self.assertGreater(kh.thoi_gian_viet_s, 0.5)
            self.assertGreater(kh.thoi_gian_di_chuyen_s, 0.1)
            self.assertAlmostEqual(
                kh.thoi_gian_viet_s + kh.thoi_gian_di_chuyen_s, kh.duration_s, delta=0.05
            )
            self.assertEqual(len(kh.prepacked_payloads), kh.n_segments)
            # LENH 13: v461 mặc định xuất PVT_Q46 khung 132B (cũng kiểm lại được đường MOVE 28B trên datn_v1)
            self.assertEqual(kh.kieu_lenh, "PVT_Q46")
            self.assertTrue(all(len(p) == 132 for p in kh.prepacked_payloads))

            # Mốc đối chiếu fit_timing trên datn_v1 (400 ppr) theo phiên bản XLA (V42.4=111.12s, V42.5=244.74s)
            qd_c4 = tao_quy_dao("A", co_chu_mm=40.0, cfg={"ti_le_chu_viet": False, "nguon_datn": "datn_v1"})
            kh_c4 = kiem_tra_quy_dao(
                qd_c4, v_max_rps=50.0, a_max_rps2=50.0, bu_truoc=False, che_do_lap_lich="fit_timing", nguon_datn="datn_v1"
            )
            self.assertTrue(kh_c4.ok)
            ver_c4 = qd_c4.meta["phien_ban_xu_ly_anh"]
            expected_d2_s = 111.12 if ver_c4 == "V42.4" else 244.74
            self.assertAlmostEqual(kh_c4.phase_durations_s[1], expected_d2_s, delta=0.05)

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

                proto = _load_giao_dien_modules()["protocol"]
                frames = dong_goi_khung_move(kh, start_seq=0)
                dec = proto.Decoder()
                decoded = dec.feed(b"".join(frames[:200]))
                self.assertEqual(dec.crc_errors, 0)
                self.assertEqual(len(decoded), min(200, len(frames)))
                pvt_id = getattr(proto, "PVT_Q46", 0x2A)
                self.assertTrue(all(item[0] == pvt_id and len(item[2]) == 124 for item in decoded))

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
        proto = _load_giao_dien_modules("datn_v1")["protocol"]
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
        gains = doc_he_so(DEFAULT_LQG_V2_HEADER)
        with tempfile.TemporaryDirectory() as tmp:
            tdir = Path(tmp)
            p_s2 = tdir / "run_schema2_lqg.jsonl"
            p_s1 = tdir / "run_schema1_lqr.jsonl"
            p_t20 = tdir / "run_type20_khong.jsonl"

            tlog2 = TelemetryLog(p_s2, gains=gains)
            n = 120
            for k in range(n):
                p = bytearray(116)
                struct.pack_into("<BBHIBBBBII", p, 0, 0, 2, k, k * 4000, 2, 1, 0, 0, 0, 300)
                q_ref = 0.05 * np.sin(2 * np.pi * 0.5 * (k * 0.004))
                struct.pack_into("<6i", p, 20, *[int(round(q_ref / gains["DQ_STEP"][j])) for j in range(6)])
                struct.pack_into(
                    "<6i",
                    p,
                    44,
                    *[int(round((q_ref - 2e-4) / (gains["DELTA_ENC"][j] * gains["ENC_SIGN"][j]))) for j in range(6)],
                )
                struct.pack_into("<6h", p, 68, *([15] * 6))
                struct.pack_into("<6h", p, 80, *([250] * 6))
                struct.pack_into("<6h", p, 92, *([k % 3] * 6))
                struct.pack_into("<6h", p, 104, *([20] * 6))
                tlog2.feed(proto.frame(TELEM_CTRL, k & 0xFF, bytes(p)))
            with p_s2.open("a", encoding="utf-8") as fh:
                fh.write("{corrupted_json_line\n")

            tlog1 = TelemetryLog(p_s1, gains=gains)
            for k in range(80):
                p = bytearray(116)
                struct.pack_into("<BBHIBBBBII", p, 0, 0, 1, k, k * 5000, 1, 1, 1, 0, k * 5000, 350)
                struct.pack_into("<6i", p, 20, *([100] * 6))
                struct.pack_into("<6i", p, 44, *([90] * 6))
                struct.pack_into("<6h", p, 104, 16384, -16384, 16384, 500, -500, 500)
                tlog1.feed(proto.frame(TELEM_CTRL, k & 0xFF, bytes(p)))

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
            self.assertEqual(len(ui.notebook.tabs()), 5)  # C21 (20/12): thêm Tab 5 "Bảng STM32 đầy đủ"
            self.assertTrue(ui.var_gia_lap.get())
            self.assertFalse(ui.var_bu_truoc.get())
            self.assertEqual(ui.var_ctrl_mode.get(), 0)
            self.assertEqual(ui.var_ctrl_ap_dung.get(), 0)
            self.assertEqual(ui.var_baud.get(), "460800")
            # LENH 13: mặc định v461 (NEMA23 45V: max V=13.9 vòng/s, A=30 vòng/s² @ 4000 xung/vòng)
            self.assertEqual(ui._selected_nguon_datn(), "v461")
            self.assertEqual(ui.var_vmax_rps.get(), "13.9")
            self.assertEqual(ui.var_amax_rps2.get(), "30")
            self.assertEqual(ui.var_plan_mode.get(), ui.PLAN_FAST_LABEL)
            self.assertIn(ui.PLAN_SMOOTH_LABEL, list(ui.cmb_plan_mode["values"]))
            self.assertIn(ui.PLAN_FIT_LABEL, list(ui.cmb_plan_mode["values"]))
            self.assertIn(ui.PLAN_TOPP_LABEL, list(ui.cmb_plan_mode["values"]))
            self.assertTrue(hasattr(ui, "var_he_so_rong"))
            self.assertEqual(ui.var_gains_profile.get(), ui.GAINS_V461_LABEL)
            self.assertEqual(ui.var_view_frame.get(), "reading")
            self.assertEqual(ui._selected_xla_version(), "V42.5")
            xla_vals = list(ui.cmb_xla_version["values"])
            self.assertTrue(any("V42.5" in v for v in xla_vals))
            self.assertTrue(any("V42.4" in v for v in xla_vals))
            self.assertIn("GIẢ LẬP - an toàn", ui.var_banner_conn.get())
            self.assertIn("lqg_gains_v461.h", ui.var_gains_info.get())
            ui.var_gains_profile.set(ui.GAINS_V2_LABEL)
            ui._update_gains_hint()
            self.assertIn("lqg_gains_v2.h", ui.var_gains_info.get())

            ui.var_chuoi.set("A")
            ui.var_co_chu.set("40")
            qd_ui = ui.on_tao_va_xem()
            self.assertIsNotNone(qd_ui)
            assert qd_ui is not None
            self.assertGreater(len(qd_ui), 10)
            self.assertIsNotNone(ui.hien_thi)
            root.update_idletasks()
        finally:
            root.destroy()

    def test_06_hien_thi_huong_doc_da_xu_ly_day_va_b1_b3x(self) -> None:
        import openpyxl

        def _cam_excel(*_args, **_kwargs):
            raise AssertionError("CẤM đọc/ghi Excel trong tao_quy_dao_kem_hien_thi!")

        for version in ("V42.4", "V42.5"):
            with self.subTest(version=version), patch.dict(os.environ, {"TOOL_TICH_HOP_XLA_VERSION": version}):
                self._kiem_hien_thi_theo_phien_ban(version, _cam_excel, openpyxl)

    def _kiem_hien_thi_theo_phien_ban(self, version, _cam_excel, openpyxl):
        # Kiểm mặt nạ nút chỉnh 2a & b3x của luồng compose_text gốc V42.4/V42.5 (trước bước co giãn tỉ lệ)
        with (
            patch.object(openpyxl, "Workbook", side_effect=_cam_excel),
            patch.object(openpyxl, "load_workbook", side_effect=_cam_excel),
        ):
            qd, ht = tao_quy_dao_kem_hien_thi(
                "A", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": version, "ti_le_chu_viet": False}
            )

        ptd = ht["processed_true_dense"]
        self.assertGreater(len(ptd), len(qd))
        self.assertGreater(len(ht["robot_curve_xyz"]), len(qd))
        self.assertEqual(len(ht["s_ref_mm"]), len(ptd))
        self.assertEqual(len(ht["s_nodes_mm"]), len(qd))
        self.assertEqual(qd.meta["phien_ban_xu_ly_anh"], version)
        if version == "V42.4":
            self.assertGreater(int(np.sum(ht["adj_mask_nodes"])), 0)
        else:
            self.assertEqual(int(np.sum(ht["adj_mask_nodes"])), 0)
            self.assertEqual(int(np.sum(ht["adj_mask_ref"])), 0)
            self.assertEqual(int(ht["b3x"]["adjusted_samples"]), 0)
            from tich_hop import ghep_chu as gc_mod
            rde = gc_mod._load_xu_ly_anh_modules(version)["robot_d1_export"]
            P = np.column_stack([np.arange(12.), np.zeros(12), np.array([-3., -1., 1., 2., 2., -2., -2., 1.5, 2., 1.5, -1., -3.])])
            A = np.column_stack([np.linspace(-.2, .3, 12), np.zeros(12), np.ones(12)])
            A /= np.linalg.norm(A, axis=1)[:, None]
            out = rde.stabilize_touchdown_lift_angles({"t": np.linspace(0, 1, 12), "P": P.copy(), "A": A.copy()}, {})
            on = P[:, 2] > .01
            np.testing.assert_allclose(out["P"][on], P[on], atol=1e-12, rtol=0)
            np.testing.assert_allclose(out["A"][on], A[on], atol=1e-12, rtol=0)
            self.assertFalse(bool(np.any(out["touchdown_lift_adjusted_mask"])))

        b1 = ht["b1"]
        b3x = ht["b3x"]
        self.assertEqual(b1.get("status"), "OK")
        self.assertEqual(b3x.get("status"), "OK")
        self.assertLessEqual(float(b3x["p95"]), 0.1)
        self.assertTrue(bool(b3x["meets_v31_target"]))

        rd = chuyen_sang_huong_doc(ptd[:, :3], ht["T_robot_paper"])
        self.assertGreater(float(np.ptp(rd[:, 0])), 30.0)
        self.assertGreater(float(np.ptp(rd[:, 1])), 30.0)

    def test_07_tab_lqr_v2_khop_c4_so_sanh_csv(self) -> None:
        for version in ("V42.4", "V42.5"):
            with self.subTest(version=version), patch.dict(os.environ, {"TOOL_TICH_HOP_XLA_VERSION": version}):
                self._kiem_c4_theo_phien_ban(version)

    def _kiem_c4_theo_phien_ban(self, version):
        import gc
        import tkinter as tk
        from app import AppTichHop
        from tich_hop import ghep_chu as gc_mod

        xla = gc_mod._XLA_CACHE or {}
        vp = xla.get("v21_plan")
        if vp is not None:
            getattr(vp, "_PLAN_CACHE", {}).clear()
            getattr(vp, "_IK_CACHE", {}).clear()
        gc.collect()

        # Đối chiếu với C4_so_sanh*.csv & C4_meta_V425.json khóa SHA256 (nguon datn_v1 cũ 400 ppr)
        qd = tao_quy_dao("A", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": version, "ti_le_chu_viet": False, "nguon_datn": "datn_v1"})
        self.assertEqual(qd.meta["phien_ban_xu_ly_anh"], version)
        c4_csv = TOOL_ROOT / "results" / ("C4_so_sanh.csv" if version == "V42.4" else "C4_so_sanh_V425.csv")
        baseline_meta = None
        if version == "V42.5":
            import hashlib
            import json
            baseline_meta = json.loads((TOOL_ROOT / "results" / "C4_meta_V425.json").read_text("utf-8"))
            data = np.ascontiguousarray(np.c_[qd.t_s, qd.xyz_mm, qd.rpy_deg, qd.q_deg, qd.but_xuong])
            digest = hashlib.sha256()
            digest.update(str((data.shape, data.dtype.str)).encode())
            digest.update(data.tobytes())
            self.assertEqual(digest.hexdigest(), baseline_meta["qd_sha256"])
            self.assertEqual(baseline_meta["gains_lqg_sha256"], doc_he_so(DEFAULT_LQG_V2_HEADER)["sha256"])
            self.assertEqual(baseline_meta["gains_lqr_sha256"], doc_he_so_lqr(DEFAULT_LQR_HEADER)["sha256"])
        self.assertTrue(c4_csv.is_file(), f"Thiếu {c4_csv}")
        with c4_csv.open("r", encoding="utf-8-sig") as fh:
            rows = list(csv.DictReader(fh))
        if version == "V42.5":
            rows = [r for r in rows if r["version"] == version and r["scope"] == "full_d2"]
            self.assertEqual(len(rows), 6)
            for r in rows:
                self.assertEqual(r["qd_sha256"], baseline_meta["qd_sha256"])
                self.assertEqual(r["input_sha256"], baseline_meta["scopes"]["full_d2"]["input_sha256"])

        def _find_c4(kich_ban: str, mode: str) -> tuple[float, float]:
            for r in rows:
                if r["bai_test"] == "chuoi_A" and r["kich_ban"] == kich_ban and r["mode"] == mode:
                    return float(r["TCP_RMS_mm"]), float(r["TCP_max_mm"])
            raise AssertionError(f"Không thấy chuoi_A/{kich_ban}/{mode} trong C4_so_sanh.csv")

        try:
            root = tk.Tk()
        except tk.TclError as exc:
            self.skipTest(f"Môi trường không có display Tk: {exc}")
            return
        root.withdraw()
        try:
            ui = AppTichHop(root, raise_errors=True)
            # Bài test C4 đối chiếu bộ gains v2 (400 PPR, nguồn datn_v1) theo C4_so_sanh*.csv
            ui.var_nguon_datn.set(ui.NGUON_DATN_V1_LABEL)
            ui._on_nguon_datn_changed()
            ui.var_gains_profile.set(ui.GAINS_V2_LABEL)
            ui._update_gains_hint()
            ui.quy_dao = qd
            ui.ke_hoach = kiem_tra_quy_dao(
                qd, v_max_rps=50.0, a_max_rps2=50.0, dt_s=0.02, bu_truoc=False, che_do_lap_lich="fit_timing", nguon_datn="datn_v1"
            )
            self.assertTrue(ui.ke_hoach.ok)
            if version == "V42.5":
                kh = ui.ke_hoach
                n1, n2, _ = kh.phase_points
                i0 = n1 - 1
                pts = kh.points_goc[i0:i0 + n2]
                t = pts[:, 0] - pts[0, 0]
                self.assertGreater(float(t[-1]), 150.)
                scope = baseline_meta["scopes"]["full_d2"]
                self.assertAlmostEqual(float(t[-1]), scope["duration_s"], delta=1e-9)

            # 1) Không bù trước: KHONG phải khớp sau_lap_lich_gd_khong_bt
            ui.var_sim_dung_lich.set(True)
            ui.var_sim_bu_truoc.set(False)
            ui.var_sim_tau_lqg.set(False)
            res_nobt = ui.on_mo_phong_3_che_do()
            assert res_nobt is not None
            exp_khong_rms, exp_khong_max = _find_c4("sau_lap_lich_gd_khong_bt", "KHONG")
            self.assertAlmostEqual(res_nobt["KHONG"]["metrics"]["TCP_RMS_mm"], exp_khong_rms, delta=1e-4)
            self.assertAlmostEqual(res_nobt["KHONG"]["metrics"]["TCP_max_mm"], exp_khong_max, delta=1e-4)
            # Xác nhận dùng đúng SHA256 lqg_gains_v2.h & lqr_gains.h
            self.assertEqual(res_nobt["LQG"]["meta"]["gains_sha256"], doc_he_so(DEFAULT_LQG_V2_HEADER)["sha256"])
            self.assertEqual(res_nobt["LQR"]["meta"]["lqr_sha256"], doc_he_so_lqr(DEFAULT_LQR_HEADER)["sha256"])

            # 2) Có bù trước + use_tau_lqg=False: khớp hoàn toàn KHONG+BT, LQR+BT, LQG_v2_fw(tau=0)+BT
            import gc
            del res_nobt
            ui.sim_plot_results = None
            ui.sim_metrics = None
            gc.collect()
            ui.var_sim_bu_truoc.set(True)
            res_bt = ui.on_mo_phong_3_che_do()
            assert res_bt is not None
            for gui_k, c4_mode in [("KHONG", "KHONG+BT"), ("LQR", "LQR+BT"), ("LQG", "LQG_v2_fw(tau=0)+BT")]:
                exp_rms, exp_max = _find_c4("sau_lap_lich_gd_xung_that", c4_mode)
                self.assertAlmostEqual(res_bt[gui_k]["metrics"]["TCP_RMS_mm"], exp_rms, delta=1e-4)
                self.assertAlmostEqual(res_bt[gui_k]["metrics"]["TCP_max_mm"], exp_max, delta=1e-4)
        finally:
            root.destroy()


if __name__ == "__main__":
    unittest.main()
