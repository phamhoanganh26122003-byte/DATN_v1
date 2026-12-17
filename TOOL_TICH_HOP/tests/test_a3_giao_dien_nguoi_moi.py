"""Kiểm thử giao diện người mới (LENH 09): XLA V42.5 mặc định, luồng 1 nút, Nâng cao thu gọn,
tooltip tiếng Việt, kiểm đầu vào, xuất Excel tổng quát, menu Trợ giúp & xác nhận nút nguy hiểm."""
from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")

import sys

sys.dont_write_bytecode = True

import csv
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
import openpyxl

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.ghep_chu import MAC_DINH_PHIEN_BAN_XLA, lay_phien_ban_xla_mac_dinh, tao_quy_dao
from tich_hop.quy_dao import EXCEL_HEADER
from tich_hop.xuat_excel import (
    DANH_SACH_34_KY_TU_CHUAN,
    doc_cau_truc_mau_excel,
    xuat_bo_excel_theo_co_chu,
    xuat_quydao_ra_xlsx,
)


def _new_tk_root():
    import tkinter as tk

    root = tk.Tk()
    root.withdraw()
    return root


class TestLenh09XlaVaXuatExcel(unittest.TestCase):
    def tearDown(self) -> None:
        import gc
        import matplotlib.pyplot as plt

        plt.close("all")
        gc.collect()

    def test_x1_mac_dinh_v425_va_giu_tuy_chon_v424(self) -> None:
        clean_env = {k: v for k, v in os.environ.items() if k != "TOOL_TICH_HOP_XLA_VERSION"}
        with patch.dict(os.environ, clean_env, clear=True):
            self.assertEqual(MAC_DINH_PHIEN_BAN_XLA, "V42.5")
            self.assertEqual(lay_phien_ban_xla_mac_dinh(), "V42.5")
            qd5 = tao_quy_dao("I", co_chu_mm=40.0)
            self.assertEqual(qd5.meta["phien_ban_xu_ly_anh"], "V42.5")
            qd4 = tao_quy_dao("I", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.4"})
            self.assertEqual(qd4.meta["phien_ban_xu_ly_anh"], "V42.4")

    def test_xuat_excel_chuoi_va_bo_theo_co_chu_50mm(self) -> None:
        self.assertEqual(len(DANH_SACH_34_KY_TU_CHUAN), 34)
        spec = doc_cau_truc_mau_excel()
        self.assertEqual(spec["sheet_name"], "QUY_DAO")
        self.assertEqual(spec["header"], EXCEL_HEADER)
        self.assertEqual(len(spec["tokens"]), 34)

        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            # 1) Xuất chuỗi bất kỳ ở cỡ 50 mm
            qd_hoa = tao_quy_dao("HOA", co_chu_mm=50.0)
            out_one = td_p / "HOA_50.xlsx"
            res1 = xuat_quydao_ra_xlsx(qd_hoa, out_one)
            self.assertTrue(res1["ok"])
            self.assertTrue(out_one.is_file())
            self.assertEqual(res1["sheet_name"], "QUY_DAO")
            self.assertEqual(res1["header"], EXCEL_HEADER)
            self.assertLessEqual(res1["max_xyz_mm"], 1e-6)
            self.assertLessEqual(res1["max_rpy_deg"], 1e-6)
            self.assertLessEqual(res1["max_t_s"], 1e-6)

            # 2) Xuất tập đại diện bộ Excel cỡ 50 mm (chữ 1u, chữ 2.5u lên, chữ 2.5u xuống, dấu thanh)
            rep_tokens = ["A", "H", "G", "DAU_SAC"]
            res_set = xuat_bo_excel_theo_co_chu(
                out_dir=td_p / "bo_50",
                co_chu_mm=50.0,
                he_so_rong=1.0,
                tokens=rep_tokens,
                tao_zip=True,
                kiem_c6_day_du=True,
            )
            self.assertTrue(res_set["ok"], f"Xuất bộ 50 mm trượt: {res_set['failed_tokens']}")
            self.assertEqual(res_set["phien_ban"], "V42.5")
            self.assertEqual(res_set["passed"], len(rep_tokens))
            self.assertEqual(len(res_set["files"]), len(rep_tokens))
            self.assertTrue(Path(res_set["zip_path"]).is_file())

            with Path(res_set["csv_path"]).open("r", encoding="utf-8-sig") as fh:
                rows = {r["ky_tu"]: r for r in csv.DictReader(fh)}
            # Chiều cao 'A' = 1u = 50 mm; 'H' và 'G' = 2.5u = 125 mm (sai số <= 5% u)
            self.assertLessEqual(abs(float(rows["A"]["thuc_te_cao_mm"]) - 50.0), 0.05 * 50.0)
            self.assertLessEqual(abs(float(rows["H"]["thuc_te_cao_mm"]) - 125.0), 0.05 * 50.0)
            self.assertLessEqual(abs(float(rows["G"]["thuc_te_cao_mm"]) - 125.0), 0.05 * 50.0)
            self.assertLessEqual(float(rows["DAU_SAC"]["thuc_te_cao_mm"]), 0.5 * 50.0 + 0.05 * 50.0)

            for tok in rep_tokens:
                fp = Path(res_set["excel_dir"]) / f"{tok}.xlsx"
                self.assertTrue(fp.is_file())
                wb = openpyxl.load_workbook(fp, data_only=True)
                self.assertEqual(wb.sheetnames, ["QUY_DAO"])
                ws = wb["QUY_DAO"]
                self.assertEqual([ws.cell(1, c).value for c in range(1, 8)], EXCEL_HEADER)
                self.assertGreater(ws.max_row, 5)
                wb.close()


class TestLenh09AppNguoiMoi(unittest.TestCase):
    def tearDown(self) -> None:
        import gc
        import matplotlib.pyplot as plt

        plt.close("all")
        gc.collect()

    def test_bo_cuc_gon_nang_cao_thu_gon_tooltip_va_thanh_trang_thai(self) -> None:
        import tkinter as tk
        from tkinter import ttk
        from app import AppTichHop

        try:
            root = _new_tk_root()
        except tk.TclError as exc:
            self.skipTest(f"Không có display Tk: {exc}")
            return
        try:
            ui = AppTichHop(root, raise_errors=False)
            self.assertFalse(ui._adv_expanded)
            self.assertEqual(ui.frm_adv_body.winfo_manager(), "")
            self.assertIn("GIẢ LẬP - an toàn", ui.var_banner_conn.get())
            self.assertEqual(ui._selected_xla_version(), "V42.5")
            self.assertIn("V42.5", str(ui.grp_b1_b3x.cget("text")))

            # Toggle mở rồi đóng Nâng cao + chọn V42.4 cập nhật nhãn động
            ui.toggle_nang_cao()
            self.assertTrue(ui._adv_expanded)
            self.assertEqual(ui.frm_adv_body.winfo_manager(), "pack")
            ui.var_xla_version.set(ui.XLA_V424_LABEL)
            ui._on_xla_version_changed()
            self.assertEqual(ui._selected_xla_version(), "V42.4")
            self.assertIn("V42.4", str(ui.grp_b1_b3x.cget("text")))
            ui.toggle_nang_cao(False)
            self.assertFalse(ui._adv_expanded)

            # Kiểm mọi ô/nút chính trên cả 4 tab đều có tooltip tiếng Việt
            for tab in (ui.tab_ghep, ui.tab_dieu_khien, ui.tab_lqr, ui.tab_thuc_nghiem):
                stack = [tab]
                while stack:
                    w = stack.pop()
                    if isinstance(w, (ttk.Button, ttk.Entry, ttk.Combobox, ttk.Checkbutton, ttk.Radiobutton)):
                        tip = getattr(w, "_tooltip_text", "")
                        self.assertTrue(
                            isinstance(tip, str) and len(tip.strip()) >= 8,
                            f"Thiếu tooltip tiếng Việt cho widget {w} ({type(w).__name__})",
                        )
                    stack.extend(w.winfo_children())
        finally:
            root.destroy()

    def test_kiem_dau_vao_sai_to_do_khong_bat_loi_python(self) -> None:
        import tkinter as tk
        from app import AppTichHop

        try:
            root = _new_tk_root()
        except tk.TclError as exc:
            self.skipTest(f"Không có display Tk: {exc}")
            return
        try:
            ui = AppTichHop(root, raise_errors=False)

            bad_cases = [
                ("chuoi", "", "chuoi"),
                ("chuoi", "A@1", "chuoi"),
                ("co_chu", "-5", "co_chu"),
                ("co_chu", "abc", "co_chu"),
                ("co_chu", "999", "co_chu"),
                ("he_so_rong", "0", "he_so_rong"),
                ("vmax_rps", "250", "vmax_rps"),
                ("amax_rps2", "99", "amax_rps2"),
            ]
            for attr, val, key in bad_cases:
                ui.var_chuoi.set("HOA")
                ui.var_co_chu.set("40")
                ui.var_he_so_rong.set("")
                ui.var_vmax_rps.set("50")
                ui.var_amax_rps2.set("10")
                getattr(ui, f"var_{attr}").set(val)

                with patch("app.messagebox.showerror") as m_err:
                    kl = ui.on_chay_kiem_tra_day_du()
                    self.assertFalse(kl["ok"])
                    self.assertEqual(kl["failed_step"], 1)
                    self.assertIn(key, ui.input_errors)
                    self.assertEqual(ui.step_states[1], "fail")
                    self.assertEqual(str(ui._input_entries[key].cget("style")), "Invalid.TEntry")
                    self.assertIn("KHÔNG ĐẠT", ui.var_ket_luan.get())
                    self.assertIn("Cách sửa:", ui.var_ket_luan.get())
                    self.assertEqual(m_err.call_count, 0, "Không được bật messagebox lỗi Python khi nhập sai!")
        finally:
            root.destroy()

    def test_luong_1_nut_dat_khong_dat_xuat_excel_tro_giup_va_xac_nhan_nguy_hiem(self) -> None:
        import tkinter as tk
        from app import AppTichHop

        try:
            root = _new_tk_root()
        except tk.TclError as exc:
            self.skipTest(f"Không có display Tk: {exc}")
            return
        try:
            ui = AppTichHop(root, raise_errors=False)
            ui.var_chuoi.set("A")
            ui.var_co_chu.set("40")

            # 1) Luồng 1 nút ĐẠT (Bước 1 -> Bước 4)
            kl = ui.on_chay_kiem_tra_day_du()
            self.assertTrue(kl["ok"], f"Luồng 1 nút phải ĐẠT: {kl}")
            for s in (1, 2, 3, 4):
                self.assertEqual(ui.step_states[s], "ok")
            self.assertIn("ĐẠT", ui.var_ket_luan.get())
            self.assertIn("GIẢ LẬP - an toàn", ui.var_banner_conn.get())

            # 2) Bước 5: Xuất Excel chuỗi đang xem -> đèn Bước 5 xanh
            with tempfile.TemporaryDirectory() as td:
                xlsx_p = Path(td) / "chu_A_40.xlsx"
                res_ex = ui.xuat_excel_chuoi_hien_tai(xlsx_p)
                self.assertTrue(res_ex["ok"])
                self.assertEqual(ui.step_states[5], "ok")
                self.assertTrue(xlsx_p.is_file())

            # 3) Menu Trợ giúp: mở cửa sổ Hướng dẫn nhanh 5 bước & kiểm tra đóng sạch
            win_help = ui.on_mo_huong_dan_nhanh()
            self.assertTrue(win_help.winfo_exists())
            self.assertIn("5 bước", win_help.title())
            win_help.destroy()

            # 4) Nút nguy hiểm phải hỏi xác nhận & chặn cứng apply=1 theo LENH 15b
            # 4a) Người dùng chọn Không (False) -> chặn Gửi & chạy; apply=1 bị chặn cứng ở GUI
            with patch("app.messagebox.askyesno", return_value=False) as m_ask:
                res_cancel = ui.on_gui_va_chay()
                self.assertIsNone(res_cancel)
                self.assertEqual(m_ask.call_count, 1)

            ui.var_ctrl_mode.set(2)
            ui.var_ctrl_ap_dung.set(1)
            with patch("app.messagebox.showerror") as m_err:
                frame_block = ui.on_gui_ctrl_mode()
                self.assertIsNone(frame_block)
                self.assertEqual(m_err.call_count, 1)
            self.assertEqual(ui.var_ctrl_ap_dung.get(), 0)
            self.assertEqual(ui.ctl.ctrl_ap_dung, 0)

            # 4b) Quan sát (ap_dung=0) không cần hộp thoại nguy hiểm
            with patch("app.messagebox.askyesno", return_value=False) as m_ask0:
                ui.ctl.ket_noi_gia_lap()
                ui.var_ctrl_mode.set(1)
                ui.var_ctrl_ap_dung.set(0)
                f0 = ui.on_gui_ctrl_mode()
                self.assertIsNotNone(f0)
                self.assertEqual(m_ask0.call_count, 0)

            # 4c) Người dùng xác nhận Có (True) -> cho phép Gửi & chạy ở chế độ quan sát (apply=0)
            ui.var_ctrl_mode.set(2)
            ui.var_ctrl_ap_dung.set(0)
            f2 = ui.on_gui_ctrl_mode()
            self.assertIsNotNone(f2)
            self.assertEqual(ui.ctl.ctrl_ap_dung, 0)
            with patch("app.messagebox.askyesno", return_value=True) as m_ask_yes:
                with tempfile.TemporaryDirectory() as td2:
                    ui.ctl.bat_dong_co(True)
                    ui.ctl.ve_home()
                    res_run = ui.on_gui_va_chay(log_path=Path(td2) / "run_ok.jsonl")
                    self.assertIsNotNone(res_run)
                    self.assertTrue(res_run["ok"])
                self.assertEqual(m_ask_yes.call_count, 1)

            # 5) Ca KHÔNG ĐẠT tầm với -> đèn Bước 2 đỏ, Kết luận nêu rõ lý do + cách sửa
            ui.var_chuoi.set("HOA QUẢ")
            ui.var_co_chu.set("120")
            ui.var_giay_x.set("620")
            kl_fail = ui.on_chay_kiem_tra_day_du()
            self.assertFalse(kl_fail["ok"])
            self.assertEqual(kl_fail["failed_step"], 2)
            self.assertEqual(ui.step_states[2], "fail")
            self.assertIn("KHÔNG ĐẠT", ui.var_ket_luan.get())
            self.assertIn("Cách sửa:", ui.var_ket_luan.get())
        finally:
            root.destroy()

    def test_lenh09b_hoa_mac_dinh_5_buoc_b1_b3x_khung_nhin(self) -> None:
        import tkinter as tk
        from app import AppTichHop
        from tich_hop.dieu_khien import SCALES_STEP_PER_DEG
        from tich_hop.kiem_move_firmware import kiem_tra_points_firmware

        try:
            root = _new_tk_root()
        except tk.TclError as exc:
            self.skipTest(f"Không có display Tk: {exc}")
            return
        try:
            ui = AppTichHop(root, raise_errors=False)
            self.assertEqual(ui.var_chuoi.get(), "HOA")
            self.assertEqual(ui.var_co_chu.get(), "40")

            # 1) Thông số mặc định ('HOA' 40 mm + V42.5 + Viết nhanh nhất 125/50) phải ĐẠT cả 5 bước
            kl = ui.on_chay_kiem_tra_day_du()
            self.assertTrue(kl["ok"], f"'HOA' mặc định phải ĐẠT: {kl}")
            self.assertIn("nhanh hơn ×", kl.get("text", ""))
            for s in (1, 2, 3, 4):
                self.assertEqual(ui.step_states[s], "ok")
            assert ui.ke_hoach is not None
            self.assertFalse(bool((ui.ke_hoach.info or {}).get("vuot_timer4")))
            self.assertTrue(bool(((ui.ke_hoach.info or {}).get("bang_thong") or {}).get("ok")))
            self.assertEqual(int(((ui.ke_hoach.info or {}).get("oracle_c") or {}).get("so_loi", 0)), 0)
            fw = kiem_tra_points_firmware(
                ui.ke_hoach.points,
                SCALES_STEP_PER_DEG,
                step_limit_hz=ui.ke_hoach.max_rate,
                accel_limit_hz_s=ui.ke_hoach.max_accel,
            )
            self.assertTrue(fw.ok, f"Lỗi MOVE firmware trên 'HOA': {fw.loi_dau_tien}")

            # 1b) LENH 09c: kiểm sai số cung s chuẩn TOPP trên 'HOA' mặc định (<= 0.020 / 0.050 mm)
            from tich_hop.lap_lich_khong_deu import do_sai_so_but_xuong_theo_s

            assert ui.quy_dao is not None
            n1, n2, _ = ui.ke_hoach.phase_points
            i0_d2 = max(0, int(n1) - 1) if n2 > 0 else 0
            pts_d2 = ui.ke_hoach.points_goc[i0_d2 : i0_d2 + int(n2)]
            m_s = do_sai_so_but_xuong_theo_s(ui.quy_dao, pts_d2)
            self.assertLessEqual(float(m_s["max_dz_but_xuong_mm"]), 0.020)
            self.assertLessEqual(float(m_s["max_dxy_but_xuong_mm"]), 0.050)
            self.assertTrue(bool((ui.ke_hoach.info or {}).get("dat_cung_s")))

            with tempfile.TemporaryDirectory() as td:
                res_ex = ui.xuat_excel_chuoi_hien_tai(Path(td) / "HOA_40.xlsx")
                self.assertTrue(res_ex["ok"])
                self.assertEqual(ui.step_states[5], "ok")

            # 2) Bảng Kiểm toán độ chính xác V42.5 phải có số thật và 'ĐẠT' (không còn '-' / 'CẦN XEM')
            rows = ui.tree_b1_b3x.get_children()
            self.assertEqual(len(rows), 1)
            vals = ui.tree_b1_b3x.item(rows[0], "values")
            for idx_col in range(6):
                self.assertNotEqual(str(vals[idx_col]).strip(), "-", f"Cột {idx_col} không được là '-'")
            self.assertEqual(str(vals[7]).strip(), "ĐẠT")

            # 3) Khung nhìn đồ thị Tab 1 tự khớp theo chữ 'HOA' (giữ tỉ lệ 1:1, không giãn -200..200)
            self.assertEqual(float(ui.ax_ghep_path.get_aspect()), 1.0)
            x0, x1 = ui.ax_ghep_path.get_xlim()
            self.assertLess(float(x1 - x0), 260.0)
        finally:
            root.destroy()

    def test_lenh09c_cong_cung_s_va_khong_dat_khi_b1_z_vuot_1p6(self) -> None:
        import tkinter as tk
        from app import AppTichHop
        from tich_hop.dieu_khien import SCALES_STEP_PER_DEG, kiem_tra_quy_dao, tao_quy_dao_kem_hien_thi
        from tich_hop.kiem_move_firmware import kiem_tra_points_firmware
        from tich_hop.lap_lich_khong_deu import do_sai_so_but_xuong_theo_s

        # 1) 'HOA QUẢ' 40 mm mặc định phải ĐẠT 0 lỗi MOVE, cung s <= 0.02/0.05 mm, băng thông OK & B1 Z <= 1.60 mm
        qd_hq, ht_hq = tao_quy_dao_kem_hien_thi("HOA QUẢ", co_chu_mm=40.0)
        kh_hq = kiem_tra_quy_dao(qd_hq)
        self.assertTrue(kh_hq.ok, f"HOA QUẢ phải OK: {kh_hq.issues}")
        self.assertFalse(bool((kh_hq.info or {}).get("vuot_timer4")))
        self.assertTrue(bool(((kh_hq.info or {}).get("bang_thong") or {}).get("ok")))
        self.assertTrue(bool((kh_hq.info or {}).get("dat_cung_s")))
        fw_hq = kiem_tra_points_firmware(
            kh_hq.points,
            SCALES_STEP_PER_DEG,
            step_limit_hz=kh_hq.max_rate,
            accel_limit_hz_s=kh_hq.max_accel,
        )
        self.assertTrue(fw_hq.ok)
        n1, n2, _ = kh_hq.phase_points
        i0_d2 = max(0, int(n1) - 1) if n2 > 0 else 0
        ms_hq = do_sai_so_but_xuong_theo_s(qd_hq, kh_hq.points_goc[i0_d2 : i0_d2 + int(n2)])
        self.assertLessEqual(float(ms_hq["max_dz_but_xuong_mm"]), 0.020)
        self.assertLessEqual(float(ms_hq["max_dxy_but_xuong_mm"]), 0.050)
        self.assertTrue(bool(ht_hq.get("dat_c6_v31")))

        # 2) LENH 12: B10 ('TIẾNG VIỆT' 35 mm) sau sửa tận gốc phải ĐẠT B1 Z <= 1.60 mm
        #    đồng thời khóa cổng từ chối KHÔNG ĐẠT nếu gặp mẫu B1 Z > 1.60 mm.
        try:
            root = _new_tk_root()
        except tk.TclError as exc:
            self.skipTest(f"Không có display Tk: {exc}")
            return
        try:
            ui = AppTichHop(root, raise_errors=False)
            ui.var_chuoi.set("TIẾNG VIỆT")
            ui.var_co_chu.set("35")
            qd_b10 = ui.on_tao_va_xem()
            self.assertIsNotNone(qd_b10)
            assert ui.hien_thi is not None
            b1_z_max = float(((ui.hien_thi.get("b1") or {}).get("z_mm") or {}).get("max", 0.0))
            self.assertLessEqual(b1_z_max, 1.60)
            self.assertIs(ui.hien_thi.get("dat_c6_v31"), True)
            rows = ui.tree_b1_b3x.get_children()
            self.assertEqual(len(rows), 1)
            vals = ui.tree_b1_b3x.item(rows[0], "values")
            self.assertEqual(str(vals[7]), "ĐẠT")

            # Khóa cổng B1 Z > 1.60 mm bằng mẫu kiểm toán tổng hợp
            ui.hien_thi = {
                **ui.hien_thi,
                "b1": {
                    **(ui.hien_thi.get("b1") or {}),
                    "z_mm": {"p95": 0.8, "max": 2.15},
                    "spline_assessed": True,
                    "passes_z_1p6": False,
                },
                "dat_c6_v31": False,
                "ly_do_c6_v31": ["B1 Z max = 2.150 mm > 1,60 mm"],
            }
            ui._populate_b1_b3x_table()
            vals_fail = ui.tree_b1_b3x.item(ui.tree_b1_b3x.get_children()[0], "values")
            self.assertIn("KHÔNG ĐẠT", str(vals_fail[7]))

            with patch.object(ui, "on_tao_va_xem", return_value=qd_b10):
                kl_bad = ui.on_chay_kiem_tra_day_du()
            self.assertFalse(kl_bad["ok"])
            self.assertEqual(kl_bad["failed_step"], 2)
            self.assertIn("B1 Z", " ".join(kl_bad["reasons"]))
            self.assertIn("Cách sửa:", kl_bad["text"])
        finally:
            root.destroy()

    def test_lenh12_sua_b1z_va_excel_cot_t_nhanh(self) -> None:
        from tich_hop.dieu_khien import tao_quy_dao_kem_hien_thi
        from tich_hop.xuat_excel import gan_cot_t_theo_lap_lich, kiem_tra_doc_nguoc_xlsx, xuat_quydao_ra_xlsx

        for cid, txt, u in (
            ("B2", "ĐÔ VUI AN CƠM XIN", 28.0),
            ("B3", "C UB Ă XODT ĐNÔĐƯ", 31.0),
            ("B8", "QUÊ HƯƠNG", 40.0),
            ("B10", "TIẾNG VIỆT", 35.0),
        ):
            with self.subTest(bai=cid):
                qd, ht = tao_quy_dao_kem_hien_thi(txt, co_chu_mm=u, cfg={"phien_ban_xu_ly_anh": "V42.5"})
                b1_z = float(((ht.get("b1") or {}).get("z_mm") or {}).get("max", 999.0))
                self.assertLessEqual(b1_z, 1.60, f"{cid} B1 Z={b1_z} > 1.60")
                self.assertIs(ht.get("dat_c6_v31"), True, f"{cid} dat_c6_v31={ht.get('dat_c6_v31')}")

        qd_a = tao_quy_dao("A", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.5"})
        qd_fast, meta_t = gan_cot_t_theo_lap_lich(qd_a, "viet_nhanh_nhat")
        qd_em, _ = gan_cot_t_theo_lap_lich(qd_a, "em_hon")
        # Trên v461 (4000 ppr + NEMA23 45V) PVT Q46 đạt 14.67s <= 15s và nhanh hơn chế độ êm; trên datn_v1 nhanh hơn cả gốc 13.27s
        self.assertLessEqual(float(qd_fast.t_s[-1]), 15.0)
        self.assertLess(float(qd_fast.t_s[-1]), float(qd_em.t_s[-1]))
        qd_a_cu = tao_quy_dao("A", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.5", "nguon_datn": "datn_v1"})
        qd_fast_cu, _ = gan_cot_t_theo_lap_lich(qd_a_cu, "viet_nhanh_nhat", nguon_datn="datn_v1")
        self.assertLess(float(qd_fast_cu.t_s[-1]), float(qd_a_cu.t_s[-1]))
        self.assertTrue(np.allclose(qd_fast.xyz_mm, qd_a.xyz_mm, atol=1e-12))
        self.assertTrue(np.allclose(qd_fast.rpy_deg, qd_a.rpy_deg, atol=1e-12))
        self.assertTrue(bool(meta_t["dat_cung_s"]))

        with tempfile.TemporaryDirectory() as td:
            dest = Path(td) / "A_nhanh.xlsx"
            res = xuat_quydao_ra_xlsx(qd_a, dest, che_do_lap_lich_cot_t="viet_nhanh_nhat")
            self.assertTrue(res["ok"])
            self.assertEqual(res["che_do_lap_lich_cot_t"], "viet_nhanh_nhat")
            self.assertLessEqual(float(res["max_t_s"]), 1e-6)
            wb = openpyxl.load_workbook(dest, data_only=True)
            try:
                self.assertEqual(wb.sheetnames, ["QUY_DAO"])
                ws = wb["QUY_DAO"]
                self.assertEqual([ws.cell(1, c).value for c in range(1, 8)], list(EXCEL_HEADER))
                t_last_xlsx = float(ws.cell(ws.max_row, 7).value)
                self.assertAlmostEqual(t_last_xlsx, float(qd_fast.t_s[-1]), delta=1e-5)
            finally:
                wb.close()


if __name__ == "__main__":
    unittest.main()
