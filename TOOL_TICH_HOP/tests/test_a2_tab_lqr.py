"""Kiểm tra Tab 3 (LQR/LQG) trong app.py theo LENH 08 [CLAUDE 01:05].

Xác nhận:
1. Mặc định an toàn giữ nguyên (`mode=0`, `ap_dung=0`, `bu_truoc=False`, `disturb=0`).
2. Khi quỹ đạo êm (không nhiễu, `Tổng xung_bu/s = 0`), Tab 3 hiển thị rõ cảnh báo giới hạn lượng tử bước
   (`KHÔNG TÁC ĐỘNG`), bảng chỉ số có cột `% cải thiện` & `Kết luận` và đồ thị vẽ toàn pha (>20 s).
3. Khi có nhiễu kích ngưỡng (vd `Nhiễu ĐC thử = 2 mrad`), 3 chế độ `KHONG / LQR / LQG` cho kết quả khác nhau,
   `LQR` đạt kết luận `Tốt` (`xung_bu/s > 0`, cải thiện TCP RMS > 0%) và các tùy chọn vẽ (ẩn/hiện từng chế độ,
   lọc TB trượt, lưới 'Tất cả 6 khớp') hoạt động đúng.
"""
from __future__ import annotations

from pathlib import Path
import sys
import tkinter as tk
import unittest

import numpy as np

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from app import AppTichHop  # noqa: E402
from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402


def _make_root() -> tk.Tk:
    root = tk.Tk()
    root.withdraw()
    return root


class TestA2TabLqrLqg(unittest.TestCase):
    def test_01_mac_dinh_an_toan_va_canh_bao_khong_tac_dong(self) -> None:
        root = _make_root()
        try:
            ui = AppTichHop(root, raise_errors=True)
            self.assertEqual(ui.var_ctrl_mode.get(), 0)
            self.assertEqual(ui.var_ctrl_ap_dung.get(), 0)
            self.assertFalse(ui.var_sim_bu_truoc.get())
            self.assertFalse(ui.var_sim_tau_lqg.get())
            self.assertEqual(ui.var_lqr_disturb_mrad.get(), "0")
            # Bài test này kiểm hành vi lượng tử bước trên bộ gains v2 cũ (400 PPR, nguon datn_v1)
            ui.var_nguon_datn.set(ui.NGUON_DATN_V1_LABEL)
            ui._on_nguon_datn_changed()
            ui.var_gains_profile.set(ui.GAINS_V2_LABEL)
            ui._update_gains_hint()

            ui.quy_dao = tao_quy_dao("A", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.4", "ti_le_chu_viet": False, "nguon_datn": "datn_v1"})
            ui.var_plan_mode.set(ui.PLAN_FIT_LABEL)
            ui.var_vmax_rps.set("50")
            ui.var_amax_rps2.set("10")
            ui.on_kiem_tra_kha_thi()
            self.assertIsNotNone(ui.ke_hoach)
            assert ui.ke_hoach is not None and ui.ke_hoach.ok

            ui.var_sim_dung_lich.set(True)
            ui.var_sim_bu_truoc.set(False)
            res = ui.on_mo_phong_3_che_do()
            self.assertIsNotNone(res)
            assert res is not None

            # Bảng chỉ số 3 dòng + cột '% cải thiện' + 'Kết luận'
            rows = [ui.tree_sim.item(iid, "values") for iid in ui.tree_sim.get_children()]
            self.assertEqual(len(rows), 3)
            self.assertEqual(rows[0][4], "Mốc gốc")
            self.assertEqual(rows[1][4], "Không tác động")
            self.assertEqual(rows[2][4], "Không tác động")

            # Cảnh báo rõ khi bộ điều khiển không tác động vì lượng tử bước (chưa hiện dòng LQG xấu hơn)
            warn_txt = ui.var_lqr_warn.get()
            self.assertIn("KHÔNG TÁC ĐỘNG", warn_txt)
            self.assertIn("DQ_STEP", warn_txt)
            self.assertNotIn("LQG v2 chưa mô hình nhiễu phía động cơ", warn_txt)

            # Chẩn đoán L1 đủ góc 1 xung và % vượt ngưỡng
            diag = ui.sim_meta_info["diag_l1"]
            self.assertEqual(len(diag["dq_step_mrad"]), 6)
            self.assertEqual(diag["lqr_pct_u_over_thr"], [0.0] * 6)
            self.assertEqual(diag["lqg_pct_u_over_thr"], [0.0] * 6)

            # Kiểm tra mặc định TOÀN PHA (> 300 s với chữ A 50/10) và thanh tiến trình 100%
            self.assertEqual(ui.var_lqr_vi_buoc.get(), "2 (400 mặc định)")
            self.assertIn("toàn pha", ui.sim_meta_info["plot_window_note"])
            self.assertAlmostEqual(float(ui.pb_lqr["value"]), 100.0, places=3)
            self.assertIn("100%", ui.var_lqr_progress.get())
            t_span = float(ui.sim_plot_results["KHONG"]["t_s"][-1] - ui.sim_plot_results["KHONG"]["t_s"][0])
            self.assertGreater(t_span, 300.0)
        finally:
            root.destroy()

    def test_02_khi_co_nhieu_3_che_do_khac_nhau_va_tuy_chon_ve(self) -> None:
        root = _make_root()
        try:
            ui = AppTichHop(root, raise_errors=True)
            # Bài test này kiểm cảnh báo LQG v2 khi gặp nhiễu động cơ ở cấu hình 400 PPR cũ (datn_v1)
            ui.var_nguon_datn.set(ui.NGUON_DATN_V1_LABEL)
            ui._on_nguon_datn_changed()
            ui.var_gains_profile.set(ui.GAINS_V2_LABEL)
            ui._update_gains_hint()
            ui.quy_dao = tao_quy_dao("A", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.4", "ti_le_chu_viet": False, "nguon_datn": "datn_v1"})
            ui.var_plan_mode.set(ui.PLAN_FIT_LABEL)
            ui.var_vmax_rps.set("50")
            ui.var_amax_rps2.set("10")
            ui.on_kiem_tra_kha_thi()

            # Dùng một cửa sổ nhanh 40s ở 50/50 để test nhanh phản ứng 3 chế độ khi có nhiễu 2 mrad
            ui.var_vmax_rps.set("50")
            ui.var_amax_rps2.set("50")
            ui.on_kiem_tra_kha_thi()
            ui.var_lqr_disturb_mrad.set("2.0")
            res = ui.on_mo_phong_3_che_do()
            self.assertIsNotNone(res)
            assert res is not None

            rms_vals = [float(res[k]["metrics"]["TCP_RMS_mm"]) for k in ("KHONG", "LQR", "LQG")]
            # 3 chế độ phải khác nhau khi có nhiễu kích ngưỡng
            self.assertNotAlmostEqual(rms_vals[0], rms_vals[1], places=3)
            self.assertNotAlmostEqual(rms_vals[0], rms_vals[2], places=3)
            self.assertNotAlmostEqual(rms_vals[1], rms_vals[2], places=3)
            self.assertGreater(float(np.sum(res["LQR"]["metrics"]["extra_STEP_per_s"])), 1.0)

            rows = [ui.tree_sim.item(iid, "values") for iid in ui.tree_sim.get_children()]
            self.assertEqual(rows[1][4], "Tốt")
            self.assertTrue(str(rows[1][3]).startswith("+"))
            self.assertNotIn("KHÔNG TÁC ĐỘNG", ui.var_lqr_warn.get())
            self.assertIn(
                "LQG v2 chưa mô hình nhiễu phía động cơ - có thể làm sai lệch TĂNG; dùng LQR khi thử nghiệm",
                ui.var_lqr_warn.get(),
            )

            # Kiểm ẩn/hiện từng đường trên 1 khớp
            n_lines_all = sum(len(ax.get_lines()) for ax in ui.fig_lqr.axes)
            ui.var_lqr_show_lqg.set(False)
            ui._draw_lqr_plots()
            n_lines_nolqg = sum(len(ax.get_lines()) for ax in ui.fig_lqr.axes)
            self.assertLess(n_lines_nolqg, n_lines_all)

            # Kiểm lưới "Tất cả 6 khớp" (6 ô J1..J6)
            ui.var_lqr_show_lqg.set(True)
            ui.var_sim_joint.set("Tất cả 6 khớp")
            ui._draw_lqr_plots()
            self.assertEqual(len(ui.fig_lqr.axes), 6)
        finally:
            root.destroy()

    def test_03_tham_so_mo_phong_vi_buoc_khop_c_va_tang_xung_bu(self) -> None:
        from tich_hop.lqg.gains import DEFAULT_LQG_V2_HEADER, DEFAULT_LQR_HEADER, doc_he_so, doc_he_so_lqr
        from tich_hop.lqg.mo_phong import mo_phong_3_che_do

        g2 = doc_he_so(DEFAULT_LQG_V2_HEADER)
        lqr2 = doc_he_so_lqr(DEFAULT_LQR_HEADER)
        t = np.linspace(0.0, 2.0, 101)
        q = np.column_stack([0.05 * np.sin(2.0 * np.pi * 0.5 * t) for _ in range(6)])
        dist = np.full(6, 0.002)

        for bad in (0, 3, 32, True):
            with self.assertRaises(ValueError):
                mo_phong_3_che_do(q, t, gains=g2, lqr_gains=lqr2, vi_buoc=bad, luu_lich_su=False)

        res_by_vb = {}
        for vb in (1, 2, 4, 8, 16):
            rc = mo_phong_3_che_do(
                q, t, gains=g2, lqr_gains=lqr2, motor_disturb_rad=dist, vi_buoc=vb, luu_lich_su=False, use_c_fast=True
            )
            rp = mo_phong_3_che_do(
                q, t, gains=g2, lqr_gains=lqr2, motor_disturb_rad=dist, vi_buoc=vb, luu_lich_su=False, use_c_fast=False
            )
            self.assertEqual(rc["LQR"]["meta"]["vi_buoc"], vb)
            self.assertEqual(rc["LQR"]["meta"]["step_per_rev_sim"], 200 * vb)
            for m in ("KHONG", "LQR", "LQG"):
                self.assertAlmostEqual(rc[m]["metrics"]["TCP_RMS_mm"], rp[m]["metrics"]["TCP_RMS_mm"], delta=1e-6)
                self.assertAlmostEqual(
                    float(np.sum(rc[m]["metrics"]["extra_STEP_per_s"])),
                    float(np.sum(rp[m]["metrics"]["extra_STEP_per_s"])),
                    delta=1e-6,
                )
            res_by_vb[vb] = rc

        # Tăng vi bước 2 -> 16 làm tăng xung bù LQR và giảm sai số TCP RMS khi có nhiễu
        self.assertGreater(
            float(np.sum(res_by_vb[16]["LQR"]["metrics"]["extra_STEP_per_s"])),
            float(np.sum(res_by_vb[2]["LQR"]["metrics"]["extra_STEP_per_s"])),
        )
        self.assertLess(
            res_by_vb[16]["LQR"]["metrics"]["TCP_RMS_mm"],
            res_by_vb[2]["LQR"]["metrics"]["TCP_RMS_mm"],
        )


if __name__ == "__main__":
    unittest.main()
