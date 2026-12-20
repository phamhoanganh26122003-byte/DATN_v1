"""Form điều khiển STM32 v461 làm CỬA SỔ CHÍNH, nhúng code tool tích hợp (C22, 20/12/2026).

Yêu cầu người dùng: dùng form `realtime.py` v461 nhưng nhúng code của tool: ghép chữ (có roll/pitch/yaw
đầu bút) và xử lý rung cánh tay (LQR/LQG).

- KHÔNG sửa `realtime.py`: lớp `FormV461` kế thừa `App` của bản v461 (nạp chỉ đọc qua
  `bang_stm32_day_du.nap_realtime`) và chèn 2 khối vào trang "Vận hành":
    * "Ghép chữ + Roll/Pitch/Yaw đầu bút (tool tích hợp)" — đặt TRƯỚC khối "Quỹ đạo trên PC".
    * "Xử lý rung cánh tay — LQR / LQG (tool tích hợp)" — đặt SAU khối "Điều khiển robot thật qua STM32".
- Bộ máy tính toán = `AppTichHop` của tool (ẩn trong Toplevel), nên ghép chữ, cổng RPY, LQR/LQG,
  so sánh rung dùng ĐÚNG code đã kiểm của tool (V42.5, nguồn v461, gains v461).
- Quỹ đạo ghép chữ nạp vào form bằng đúng hàm `App._load` (đi qua mọi bước kiểm gốc của form).
- Lệnh chế độ LQR/LQG gửi bằng `Link.send(0x30, [mode, ap_dung])` của chính form (cùng cổng COM, một chủ).
  An toàn: chỉ khi robot đứng yên; mặc định 0 = Quan sát; Áp dụng=1 bị chặn nếu firmware chưa báo ảnh B
  (cờ 0x10 trong khung 0x96) và luôn hỏi xác nhận; mode 0 không được Áp dụng. Không IMU. Bù trước TẮT.
"""
from __future__ import annotations

import time
from pathlib import Path
from typing import Any, Dict, Optional

from tich_hop.bang_stm32_day_du import THU_MUC_TAM, nap_realtime, tim_realtime

TIEU_DE_GHEP = "Ghép chữ + Roll/Pitch/Yaw đầu bút (tool tích hợp)"
TIEU_DE_RUNG = "Xử lý rung cánh tay — LQR / LQG (tool tích hợp)"
_CHEN_TRUOC = "Quỹ đạo trên PC / mô phỏng offline"
_CHEN_SAU = "Điều khiển robot thật qua STM32"
KIND_CTRL_MODE = 0x30
KIND_CTRL_STATUS = 0x31
KIND_CTRL_STATUS_REPLY = 0x96
TEN_CHE_DO = {0: "0 KHÔNG", 1: "1 LQR", 2: "2 LQG", 3: "3 LQG ghép"}


def link_dang_mo(link: Any) -> bool:
    """`Link.is_open` là hàm ở v460 nhưng là property ở v461."""
    if link is None:
        return False
    try:
        v = link.is_open
        return bool(v() if callable(v) else v)
    except Exception:
        return False


def tao_lop_form(realtime_py: Optional[Path] = None, *, bat_buoc_v461: bool = True):
    """Trả về (lớp FormV461, NguonRealtime). Từ chối nếu bản realtime.py không phải v461."""
    nguon = tim_realtime(realtime_py)
    if bat_buoc_v461 and nguon.phien_ban != "v461":
        raise RuntimeError(f"Form tích hợp chỉ chạy trên realtime.py v461. {nguon.path}: {nguon.ghi_chu}")
    rt = nap_realtime(nguon.path)
    App = rt.App

    class FormV461(App):  # type: ignore[misc, valid-type]
        def __init__(self, root: Any, *, raise_errors: bool = False) -> None:
            self._tth_raise = bool(raise_errors)
            self._tth_engine = None
            self._tth_status: Optional[Dict[str, Any]] = None
            self._tth_last_load: Optional[Dict[str, Any]] = None
            self._tth_added = set()
            App.__init__(self, root)
            try:
                root.title("Robot 6 trục · STM32 v461 · Ghép chữ + RPY + Chống rung LQR/LQG (tool tích hợp)")
            except Exception:
                pass
            self._tth_hook_link()

        # ---------------- chèn khối vào form gốc ----------------
        def _section(self, parent, title, children, level=1):
            if title == _CHEN_TRUOC and TIEU_DE_GHEP not in self._tth_added:
                self._tth_added.add(TIEU_DE_GHEP)
                App._section(self, parent, TIEU_DE_GHEP, self._tth_build_ghep)
            body = App._section(self, parent, title, children, level)
            if title == _CHEN_SAU and TIEU_DE_RUNG not in self._tth_added:
                self._tth_added.add(TIEU_DE_RUNG)
                App._section(self, parent, TIEU_DE_RUNG, self._tth_build_rung)
            return body

        # ---------------- bộ máy tool (ẩn) ----------------
        def _tth_engine_get(self):
            eng = self.__dict__.get("_tth_engine")
            if eng is not None:
                return eng
            import tkinter as tk
            from app import AppTichHop

            win = tk.Toplevel(self.root)
            win.withdraw()
            eng = AppTichHop(win, raise_errors=self._tth_raise)
            try:
                win.title("Tool tích hợp — chi tiết ghép chữ / LQR-LQG (mở từ form v461)")
                win.protocol("WM_DELETE_WINDOW", win.withdraw)  # đóng = ẩn, form chính vẫn chạy
            except Exception:
                pass
            self._tth_engine = eng
            self._tth_engine_win = win
            return eng

        def _tth_err(self, title: str, exc: Exception) -> None:
            if self._tth_raise:
                raise exc
            from tkinter import messagebox

            messagebox.showerror(title, str(exc), parent=self.root)

        def _tth_log(self, msg: str) -> None:
            try:
                self._note(msg, source="TOOL TÍCH HỢP")
            except Exception:
                pass

        # ---------------- khối GHÉP CHỮ + RPY ----------------
        def _tth_build_ghep(self, parent) -> None:
            import tkinter as tk
            from tkinter import ttk

            self.tth_var_chuoi = tk.StringVar(master=self.root, value="HOA")
            self.tth_var_co = tk.StringVar(master=self.root, value="40")
            self.tth_var_info = tk.StringVar(
                master=self.root,
                value="Nhập chữ → 'Ghép chữ & nạp vào form': quỹ đạo XYZ + roll/pitch/yaw đầu bút (V42.5, động học v461) "
                      "qua cổng kiểm RPY rồi nạp bằng hàm nạp gốc của form.")
            row = ttk.Frame(parent)
            row.pack(fill="x", pady=(1, 1))
            ttk.Label(row, text="Chuỗi chữ:").pack(side="left")
            ttk.Entry(row, textvariable=self.tth_var_chuoi, width=24).pack(side="left", padx=(2, 8))
            ttk.Label(row, text="Cỡ chữ (mm):").pack(side="left")
            ttk.Entry(row, textvariable=self.tth_var_co, width=6).pack(side="left", padx=(2, 8))
            ttk.Button(row, text="Ghép chữ & nạp vào form", command=self.tth_ghep_va_nap).pack(side="left", padx=2)
            ttk.Button(row, text="Chi tiết ghép chữ…", command=lambda: self.tth_mo_chi_tiet(0)).pack(side="left", padx=2)
            ttk.Label(parent, textvariable=self.tth_var_info, wraplength=620, justify="left").pack(anchor="w", pady=(1, 1))

        def tth_ghep_va_nap(self) -> Optional[Dict[str, Any]]:
            from tich_hop.xuat_excel import xuat_quydao_ra_xlsx

            try:
                d = self.__dict__
                if d.get("running") or d.get("queue_estimate") or d.get("firmware_moving"):
                    raise RuntimeError("Robot đang chạy: dừng hẳn trước khi đổi quỹ đạo.")
                eng = self._tth_engine_get()
                eng.var_chuoi.set(self.tth_var_chuoi.get())
                eng.var_co_chu.set(self.tth_var_co.get())
                qd = eng.on_tao_va_xem()
                if qd is None:
                    raise RuntimeError("Ghép chữ không đạt (xem chi tiết ghép chữ để biết lỗi đầu vào).")
                spec = eng._spec_nguon_hien_tai()
                if spec.nguon != "v461":
                    raise RuntimeError(f"Tool đang chọn nguồn động học '{spec.nguon}', form này cần v461.")
                ok_in, vals, _ = eng.kiem_tra_dau_vao(cap_nhat_ket_luan=False)
                THU_MUC_TAM.mkdir(parents=True, exist_ok=True)
                ten = "".join(c if c.isalnum() else "_" for c in str(qd.meta.get("chuoi", "chuoi")))[:40] or "chuoi"
                dest = THU_MUC_TAM / f"form_v461_{ten}_{time.strftime('%Y%m%d_%H%M%S')}.xlsx"
                res = dict(xuat_quydao_ra_xlsx(
                    qd, dest,
                    v_max_rps=float(vals["vmax_rps"]) if ok_in else float(max(spec.safe_motor_rps)),
                    a_max_rps2=float(vals["amax_rps2"]) if ok_in else float(max(spec.safe_motor_accel_rps2)),
                    nguon_datn="v461",
                ))
                if self._load(str(dest)) is False:
                    raise RuntimeError(f"Form từ chối quỹ đạo (xem nhật ký). File: {dest}")
                import numpy as np

                rpy = np.asarray(qd.rpy_deg, dtype=float)
                krpy = res.get("kiem_rpy_dau_but") or {}
                res.update(file_tam=str(dest), so_diem_form=len(self.__dict__.get("raw_d2_points") or []))
                msg = (f"ĐÃ NẠP '{qd.meta.get('chuoi', '')}' cỡ {self.tth_var_co.get()} mm: {res['so_diem_form']} điểm; "
                       f"roll {rpy[:, 0].min():.1f}…{rpy[:, 0].max():.1f}°, pitch {rpy[:, 1].min():.1f}…{rpy[:, 1].max():.1f}°, "
                       f"yaw {rpy[:, 2].min():.1f}…{rpy[:, 2].max():.1f}°")
                if "lech_huong_deg" in krpy:
                    msg += f"; cổng RPY ĐẠT (lệch {krpy['lech_huong_deg']:.1e}°, {krpy['lech_vi_tri_mm']:.1e} mm)"
                msg += ". Tiếp: 'Kiểm tra quỹ đạo' / 'Tính thời gian' trong khối dưới."
                self.tth_var_info.set(msg)
                self._tth_log(msg)
                self._tth_last_load = res
                return res
            except Exception as exc:
                self._tth_err("Ghép chữ", exc)
                return None

        def tth_mo_chi_tiet(self, tab: int) -> None:
            try:
                eng = self._tth_engine_get()
                self._tth_engine_win.deiconify()
                self._tth_engine_win.lift()
                tabs = (eng.tab_ghep, eng.tab_dieu_khien, eng.tab_lqr, eng.tab_thuc_nghiem)
                eng.notebook.select(tabs[tab])
            except Exception as exc:
                self._tth_err("Mở chi tiết", exc)

        # ---------------- khối XỬ LÝ RUNG LQR/LQG ----------------
        def _tth_build_rung(self, parent) -> None:
            import tkinter as tk
            from tkinter import ttk

            self.tth_var_mode = tk.IntVar(master=self.root, value=0)
            self.tth_var_apply = tk.IntVar(master=self.root, value=0)
            self.tth_var_rung = tk.StringVar(
                master=self.root,
                value="Firmware: chưa đọc trạng thái 0x96. Mặc định 0 = Quan sát (không cộng xung bù). Bù trước TẮT. Không IMU.")
            r1 = ttk.Frame(parent)
            r1.pack(fill="x", pady=(1, 1))
            ttk.Label(r1, text="Bộ điều khiển:").pack(side="left")
            for m, txt in TEN_CHE_DO.items():
                ttk.Radiobutton(r1, text=txt, value=m, variable=self.tth_var_mode).pack(side="left", padx=2)
            ttk.Label(r1, text="  |  ").pack(side="left")
            ttk.Radiobutton(r1, text="0 Quan sát", value=0, variable=self.tth_var_apply).pack(side="left", padx=2)
            ttk.Radiobutton(r1, text="1 Áp dụng", value=1, variable=self.tth_var_apply).pack(side="left", padx=2)
            r2 = ttk.Frame(parent)
            r2.pack(fill="x", pady=(1, 1))
            ttk.Button(r2, text="Gửi chế độ xuống STM32 (0x30)", command=self.tth_gui_che_do).pack(side="left", padx=2)
            ttk.Button(r2, text="Đọc trạng thái (0x31)", command=self.tth_doc_trang_thai).pack(side="left", padx=2)
            ttk.Button(r2, text="Mô phỏng so sánh KHÔNG / LQR / LQG", command=self.tth_so_sanh_rung).pack(side="left", padx=2)
            ttk.Button(r2, text="Chi tiết LQR/LQG…", command=lambda: self.tth_mo_chi_tiet(2)).pack(side="left", padx=2)
            ttk.Label(parent, textvariable=self.tth_var_rung, wraplength=620, justify="left").pack(anchor="w", pady=(1, 1))

        def _tth_hook_link(self) -> None:
            link = self.__dict__.get("link")
            if link is None or getattr(link, "_tth_hooked", False):
                return
            goc = link.observe_packet

            def observe(kind, seq, payload, stamp, _goc=goc):
                if kind == KIND_CTRL_STATUS_REPLY:
                    try:
                        from tich_hop.stm32_link import decode_ctrl_status_v461

                        st = decode_ctrl_status_v461(bytes(payload))
                        self._tth_status = st
                        self.root.after(0, self._tth_hien_trang_thai)
                    except Exception:
                        pass
                return _goc(kind, seq, payload, stamp)

            link.observe_packet = observe
            link._tth_hooked = True

        def _tth_hien_trang_thai(self) -> None:
            st = self._tth_status
            if not st:
                return
            self.tth_var_rung.set(
                f"Firmware 0x96: chế độ {st['mode']} ({st['mode_name']}), áp dụng={st['apply']}, ảnh {'B (vòng kín)' if st['image_b'] else 'A (chỉ quan sát)'}, "
                f"chu kỳ max {st['max_us']:.1f} µs, tự ngắt={'CÓ' if st['closed_loop_tripped'] else 'không'}, "
                f"ALARM mask=0x{st['alarm_trip_mask']:02X}.")

        def _tth_robot_dung_yen(self) -> bool:
            d = self.__dict__
            return not (d.get("running") or d.get("queue_estimate") or d.get("firmware_moving") or d.get("paused"))

        def tth_gui_che_do(self) -> bool:
            try:
                mode = int(self.tth_var_mode.get())
                ap = int(self.tth_var_apply.get())
                if mode not in TEN_CHE_DO or ap not in (0, 1):
                    raise ValueError("Chế độ không hợp lệ")
                link = self.__dict__.get("link")
                if not link_dang_mo(link):
                    raise RuntimeError("Chưa kết nối STM32 (bấm 'Kết nối' trong khối Kết nối STM32).")
                if not self._tth_robot_dung_yen():
                    raise RuntimeError("Chỉ đổi bộ điều khiển khi robot đứng yên (không chạy/tạm dừng/còn hàng đợi).")
                if ap == 1:
                    if mode == 0:
                        raise ValueError("Không thể Áp dụng với chế độ 0 KHÔNG.")
                    st = self._tth_status
                    if not st or not st.get("image_b"):
                        raise RuntimeError("Firmware chưa báo ảnh B (vòng kín) qua 0x96 → chỉ cho phép 0 = Quan sát. "
                                           "Bấm 'Đọc trạng thái (0x31)' sau khi nạp ảnh B.")
                    if not self._tth_raise:
                        from tkinter import messagebox

                        if not messagebox.askyesno(
                            "Xác nhận ÁP DỤNG",
                            f"Cộng xung bù {TEN_CHE_DO[mode]} THẬT ra động cơ?\nRobot phải đứng yên, tay sẵn sàng nút STOP.",
                            parent=self.root):
                            return False
                link.send(KIND_CTRL_MODE, bytes([mode, ap]))
                self._tth_log(f"Đã gửi 0x30 chế độ {TEN_CHE_DO[mode]}, áp dụng={ap}.")
                try:
                    link.send(KIND_CTRL_STATUS, b"")
                except Exception:
                    pass
                return True
            except Exception as exc:
                self._tth_err("Gửi chế độ LQR/LQG", exc)
                return False

        def tth_doc_trang_thai(self) -> bool:
            try:
                link = self.__dict__.get("link")
                if not link_dang_mo(link):
                    raise RuntimeError("Chưa kết nối STM32.")
                link.send(KIND_CTRL_STATUS, b"")
                return True
            except Exception as exc:
                self._tth_err("Đọc trạng thái 0x31", exc)
                return False

        def tth_so_sanh_rung(self) -> Optional[Dict[str, Any]]:
            try:
                eng = self._tth_engine_get()
                if eng.quy_dao is None:
                    eng.var_chuoi.set(self.tth_var_chuoi.get())
                    eng.var_co_chu.set(self.tth_var_co.get())
                eng.var_gains_profile.set(eng.GAINS_V461_LABEL)
                # Mô phỏng trên quỹ đạo ĐÃ LẬP LỊCH (pha viết d2) như robot sẽ chạy, không dùng thời gian thô của QuyDao
                eng.var_sim_dung_lich.set(True)
                if eng.ke_hoach is None or not eng.ke_hoach.ok:
                    kh = eng.on_kiem_tra_kha_thi()
                    if kh is None or not kh.ok:
                        raise RuntimeError("Kiểm tra khả thi/lập lịch không đạt — không mô phỏng rung trên quỹ đạo thô.")
                kq = eng.on_so_sanh_rung()
                if kq is not None:
                    self.tth_var_rung.set("Mô phỏng (chưa phải robot thật): " + eng.var_rung_encoder_info.get())
                    self._tth_log(self.tth_var_rung.get())
                return kq
            except Exception as exc:
                self._tth_err("So sánh rung", exc)
                return None

    FormV461.__name__ = "FormV461"
    return FormV461, nguon


def chay(realtime_py: Optional[Path] = None) -> None:
    """Mở form v461 tích hợp làm cửa sổ chính."""
    FormV461, _ = tao_lop_form(realtime_py)
    import sys

    rt = sys.modules[FormV461.__mro__[1].__module__]
    root = rt.create_root()
    FormV461(root)
    root.mainloop()
