"""Giao diện tích hợp TOOL_TICH_HOP: Ghép chữ · Điều khiển · LQR/LQG · Thực nghiệm.

Đặc điểm bắt buộc:
- Không đọc/ghi Excel trong luồng ghép chữ -> kiểm tra khả thi -> đóng gói PVT Q46 / MOVE (chỉ xuất Excel khi người dùng bấm 'Xuất Excel...').
- Xử lý ảnh mặc định: V42.5 (đạt C6 34/34), giữ tùy chọn V42.4 gốc trong mục Nâng cao để đối chiếu.
- Nguồn động học mặc định: DATN v461 (DH a2=330, d1=134, d4=373, d6=258 mm; q2 in [30, 130]°; 4000 xung/vòng; PVT Q46 + MOVE an toàn; QUEUE_CAP=64; giữ tùy chọn datn_v1 cũ để đối chiếu).
- Mặc định GIẢ LẬP (không mở cổng COM), baud UART mặc định 460800 8N1 (hỗ trợ 460800 / 921600 / 2000000).
- Giới hạn Vmax/Amax mặc định & trần an toàn theo động cơ NEMA23 45V từng khớp của nguon_v461 (4,5..13,9 vòng/s; 4..30 vòng/s²).
- Tab Ghép chữ hỗ trợ luồng 1 nút cho người mới (thanh 5 bước có đèn trạng thái + Kết luận dễ hiểu + khung Nâng cao thu gọn mặc định).
- Tab LQR/LQG chỉ dùng một bộ hệ số, đúng bộ đang nhúng trong STM32 (tich_hop/d_lqr_lqg/lqg_toi_uu.py).
- KHÔNG dùng IMU — chỉ tín hiệu encoder (schema 2, PSD e_v 1-100 Hz).
"""
from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

import sys

sys.dont_write_bytecode = True

import argparse
import gc
import math
import time
from pathlib import Path
import tempfile
import tkinter as tk
from tkinter import filedialog, messagebox, scrolledtext, ttk
from typing import Any, Dict, List, Optional, Tuple

import matplotlib

matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.collections import LineCollection
from matplotlib.figure import Figure
from matplotlib.patches import Rectangle
import numpy as np

TOOL_ROOT = Path(__file__).resolve().parent
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.b_lap_lich.dieu_khien import (
    BAUDRATE_CHOICES,
    BAUDRATE_SOURCE,
    CAP_AMAX_RPS2,
    CAP_MAX_ACCEL,
    CAP_MAX_RATE,
    CAP_VMAX_RPS,
    DEFAULT_AMAX_RPS2,
    DEFAULT_BAUDRATE,
    DEFAULT_MAX_ACCEL,
    DEFAULT_MAX_RATE,
    DEFAULT_SPACING_MM,
    DEFAULT_VMAX_RPS,
    DieuKhienSTM32,
    KeHoachChay,
    LIMITS_SOURCE,
    MOTOR_STEP_PULSES_PER_REV,
    SERIAL_FORMAT,
    chuyen_sang_huong_doc,
    doc_log_thuc_nghiem,
    kiem_tra_quy_dao,
    liet_ke_cong_com,
    so_sanh_nhieu_log,
    tao_quy_dao_kem_hien_thi,
)
from tich_hop.a_ghep_chu.ghep_chu import lay_phien_ban_xla_mac_dinh
from tich_hop.dung_chung.nguon_dong_hoc import NGUON_DATN_MAC_DINH, chuan_hoa_nguon_datn, dang_dung_nguon_mo, lay_thong_so_nguon
from tich_hop.d_lqr_lqg.gains import (
    DEFAULT_LQG_V461_HEADER,
    DEFAULT_LQR_V461_HEADER,
    doc_he_so,
    doc_he_so_lqr,
)
from tich_hop.dung_chung.quy_dao import QuyDao
from tich_hop.e_robot_that.tab_robot_that import TabRobotThat
from tich_hop.e_robot_that.stm32_link import CHE_DO
NGUONG_MAT_MOC_BUOC = 300   # C41: robot đứng yên mà encoder lệch lệnh quá mức này là STM32 còn giữ mốc cũ
ROBOT_MO_PHONG = (          # C55: (tên, hệ số khối lượng, hệ số độ cứng) của robot mô phỏng; bộ điều khiển luôn chỉ biết mô hình danh định
    ("Đúng mô hình", 1.0, 1.0),
    ("Lệch: nặng +20 %, mềm −20 %", 1.2, 0.8),
    ("Lệch: nhẹ −20 %, cứng +25 %", 0.8, 1.25),
)
CHE_DO_RT = {0: "KHÔNG", 1: "LQR", 3: "LQG"}  # C29: tên chế độ trên robot thật (firmware v463)
from tich_hop.a_ghep_chu.ti_le_chu_viet import doc_cau_hinh_ti_le_chu_viet, lay_he_so_chu_cao_u, phan_tich_ky_tu_viet


def _parse_float(text: str, label: str, default: Optional[float] = None) -> Optional[float]:
    raw = text.strip().replace(",", ".")
    if not raw:
        return default
    try:
        val = float(raw)
    except ValueError as exc:
        raise ValueError(f"{label} phải là số thực hợp lệ (nhận '{text}')") from exc
    if not math.isfinite(val):
        raise ValueError(f"{label} phải là số hữu hạn (nhận '{text}')")
    return val


class _ToolTip:
    """Chú giải nổi tiếng Việt khi rê chuột vào ô nhập hoặc nút bấm."""

    def __init__(self, widget: tk.Widget, text: str, *, delay_ms: int = 350) -> None:
        self.widget = widget
        self.text = str(text)
        self.delay_ms = int(delay_ms)
        self._after_id: Optional[str] = None
        self._tip_win: Optional[tk.Toplevel] = None
        setattr(widget, "_tooltip_text", self.text)
        widget.bind("<Enter>", self._on_enter, add="+")
        widget.bind("<Leave>", self._on_leave, add="+")
        widget.bind("<ButtonPress>", self._on_leave, add="+")

    def _on_enter(self, _event: Any = None) -> None:
        self._cancel()
        try:
            self._after_id = self.widget.after(self.delay_ms, self._show)
        except tk.TclError:
            self._after_id = None

    def _on_leave(self, _event: Any = None) -> None:
        self._cancel()
        self._hide()

    def _cancel(self) -> None:
        if self._after_id is not None:
            try:
                self.widget.after_cancel(self._after_id)
            except tk.TclError:
                pass
            self._after_id = None

    def _show(self) -> None:
        if self._tip_win is not None:
            return
        try:
            if not self.widget.winfo_exists() or not self.widget.winfo_ismapped():
                return
            x = self.widget.winfo_rootx() + 18
            y = self.widget.winfo_rooty() + self.widget.winfo_height() + 6
            tw = tk.Toplevel(self.widget)
            tw.wm_overrideredirect(True)
            tw.wm_geometry(f"+{x}+{y}")
            lbl = tk.Label(
                tw,
                text=self.text,
                justify=tk.LEFT,
                background="#FFFBEB",
                foreground="#1F2937",
                relief=tk.SOLID,
                borderwidth=1,
                padx=7,
                pady=4,
                wraplength=320,
                font=("TkDefaultFont", 8),
            )
            lbl.pack()
            self._tip_win = tw
        except tk.TclError:
            self._tip_win = None

    def _hide(self) -> None:
        if self._tip_win is not None:
            try:
                self._tip_win.destroy()
            except tk.TclError:
                pass
            self._tip_win = None


class AppTichHop(TabRobotThat):
    """Cửa sổ chính 4 tab của TOOL_TICH_HOP."""

    NGUON_V461_LABEL = "DATN v461 mới nhất (d6=258, 4000 ppr — mặc định)"
    NGUON_DATN_V1_LABEL = "DATN_v1 cũ (d6=136, 400 ppr — đối chiếu)"
    PLAN_FAST_LABEL = "Viết nhanh nhất — dễ giật tay máy"
    PLAN_SMOOTH_LABEL = "Êm, chống giật (mặc định)"
    PLAN_MOVE_SAFE_LABEL = "MOVE an toàn (50 kHz / 20k step/s²)"
    PLAN_FIT_LABEL = "fit_timing (d1+d2+d3, dt=20ms — đối chiếu)"
    PLAN_EXCEL_LABEL = "excel_cycle (spline C2, đối chiếu)"
    PLAN_TOPP_LABEL = "TOPP+vid95 (thử nghiệm)"
    XLA_V425_LABEL = "V42.5 (mặc định — C6 34/34)"
    XLA_V424_LABEL = "V42.4 (gốc — đối chiếu)"

    STEP_TITLES = (
        (1, "1. Nhập chữ & cỡ chữ"),
        (2, "2. Tạo & xem"),
        (3, "3. Kiểm tra khả thi"),
        (4, "4. Mô phỏng (LQR 3 chế độ)"),
        (5, "5. Xuất Excel"),
    )

    def __init__(self, root: Optional[tk.Tk] = None, *, raise_errors: bool = False) -> None:
        self.root = root or tk.Tk()
        self._raise_errors: bool = bool(raise_errors)
        self.root.title(
            "TOOL TÍCH HỢP 6-DOF — Ghép chữ · Điều khiển · LQR/LQG (v2) · Thực nghiệm (Không Excel · Không IMU)"
        )
        self.root.geometry("1420x900")
        self.root.minsize(1180, 760)

        self.ctl = DieuKhienSTM32(gia_lap=True)
        self.quy_dao: Optional[QuyDao] = None
        self.hien_thi: Optional[Dict[str, Any]] = None
        self.ke_hoach: Optional[KeHoachChay] = None

        self.sim_metrics: Optional[Dict[str, Any]] = None
        self.sim_plot_results: Optional[Dict[str, Any]] = None
        self.sim_meta_info: Dict[str, Any] = {}
        self.exp_runs: List[Dict[str, Any]] = []

        self._tooltips: List[_ToolTip] = []
        self._input_entries: Dict[str, ttk.Entry] = {}
        self.input_errors: Dict[str, str] = {}
        self.step_states: Dict[int, str] = {i: ("ok" if i == 1 else "idle") for i, _ in self.STEP_TITLES}
        self._step_dots: Dict[int, tk.Label] = {}
        self._step_boxes: Dict[int, tk.Frame] = {}
        self.ket_luan_day_du: Dict[str, Any] = {}
        self._adv_expanded: bool = False
        self._help_win: Optional[tk.Toplevel] = None
        self._auto_confirm_for_capture: bool = False
        self._last_excel_export: Optional[Dict[str, Any]] = None

        self._gains_v461 = doc_he_so(DEFAULT_LQG_V461_HEADER)
        self._lqr_v461 = doc_he_so_lqr(DEFAULT_LQR_V461_HEADER)

        self._init_vars()
        self._build_ui()
        self._update_limits_hint()
        self._update_gains_hint()
        self.kiem_tra_dau_vao(cap_nhat_ket_luan=False)
        self._refresh_status_views()

    def _add_tooltip(self, widget: Optional[tk.Widget], text: str) -> None:
        if widget is None:
            return
        self._tooltips.append(_ToolTip(widget, text))

    def _label_for_xla_version(self, ver: str) -> str:
        return self.XLA_V425_LABEL if str(ver).upper().startswith("V42.5") else self.XLA_V424_LABEL

    def _selected_xla_version(self) -> str:
        raw = str(self.var_xla_version.get() or "").upper()
        if "V42.4" in raw:
            return "V42.4"
        return "V42.5"

    def _label_for_nguon_datn(self, nguon: str) -> str:
        return self.NGUON_DATN_V1_LABEL if chuan_hoa_nguon_datn(nguon) == "datn_v1" else self.NGUON_V461_LABEL

    def _selected_nguon_datn(self) -> str:
        raw = str(self.var_nguon_datn.get() or "").upper() if hasattr(self, "var_nguon_datn") else NGUON_DATN_MAC_DINH.upper()
        if "DATN_V1" in raw or "CŨ" in raw or "400 PPR" in raw:
            return "datn_v1"
        return "v461"

    def _spec_nguon_hien_tai(self):
        return lay_thong_so_nguon(self._selected_nguon_datn())

    def _show_error(self, title: str, exc: Exception) -> None:
        if self._raise_errors:
            raise exc
        messagebox.showerror(title, str(exc))

    def _init_vars(self) -> None:
        # Tab Ghép chữ (mặc định cố định bật tỉ lệ chữ Việt QĐ 31/2002, khổ giấy FREE, XLA V42.5)
        self.var_chuoi = tk.StringVar(value="HOA")
        self.var_co_chu = tk.StringVar(value="40")
        self.var_he_so_rong = tk.StringVar(value="")
        self.var_kc_chu = tk.StringVar(value="")
        self.var_kc_tu = tk.StringVar(value="")
        self.var_kc_dong = tk.StringVar(value="")
        self.var_giay_x = tk.StringVar(value="")
        self.var_giay_y = tk.StringVar(value="")
        self.var_giay_z = tk.StringVar(value="")

        self.var_nguon_datn = tk.StringVar(value=self._label_for_nguon_datn(NGUON_DATN_MAC_DINH))
        self.var_xla_version = tk.StringVar(value=self._label_for_xla_version(lay_phien_ban_xla_mac_dinh()))
        self.var_spacing = tk.StringVar(value=f"{DEFAULT_SPACING_MM:.1f}")
        spec0 = lay_thong_so_nguon(NGUON_DATN_MAC_DINH)
        v_def0 = max(spec0.safe_motor_rps) if spec0.nguon == "v461" else float(CAP_VMAX_RPS)
        a_def0 = max(spec0.safe_motor_accel_rps2) if spec0.nguon == "v461" else float(CAP_AMAX_RPS2)
        self.var_vmax_rps = tk.StringVar(value=f"{v_def0:g}")
        self.var_amax_rps2 = tk.StringVar(value=f"{a_def0:g}")
        self.var_limits_hint = tk.StringVar(value="")
        self.var_dh_summary = tk.StringVar(
            value=f"Nguồn: {spec0.nguon} | a2={spec0.a_mm[1]:g}, d1={spec0.d_mm[0]:g}, d4={spec0.d_mm[3]:g}, d6={spec0.d_mm[5]:g} mm | q2=[{spec0.q_min_deg[1]:g}, {spec0.q_max_deg[1]:g}]° | {spec0.pulses_per_rev:g} ppr | QUEUE={spec0.queue_cap}"
        )
        self.var_plan_mode = tk.StringVar(value=self.PLAN_SMOOTH_LABEL)   # C53
        self.var_excel_theo_lap_lich = tk.BooleanVar(value=True)
        # 20/12 Claude: Excel = chuoi tu the dau but theo thoi gian thuc 10 ms (thay du lieu cu), mac dinh BAT
        self.var_excel_thoi_gian_thuc = tk.BooleanVar(value=True)
        self.var_view_frame = tk.StringVar(value="reading")
        self.var_ket_luan = tk.StringVar(
            value="Sẵn sàng: Bấm 'Chạy kiểm tra đầy đủ' để kiểm từ Bước 2 đến Bước 4 (không ghi Excel trung gian)."
        )

        # Tab Điều khiển (460800 8N1 lấy từ giao_dien / firmware)
        self.var_gia_lap = tk.BooleanVar(value=True)
        self.var_com_port = tk.StringVar(value="")
        self.var_baud = tk.StringVar(value=str(DEFAULT_BAUDRATE))

        # Tab LQR/LQG (mặc định v461 4000 PPR khi đã sinh; dự phòng v2 nếu chưa có)
        self.var_ctrl_mode = tk.IntVar(value=0)
        self.var_ctrl_ap_dung = tk.IntVar(value=0)
        self.var_gains_info = tk.StringVar(value="")
        self.var_sim_dung_lich = tk.BooleanVar(value=True)
        self.var_sim_robot = tk.StringVar(value=ROBOT_MO_PHONG[0][0])
        self.var_rung_encoder_info = tk.StringVar(value="")
        self._lqg_ghep_tk = None
        self._chu_da_tao: Optional[Tuple[str, str]] = None      # (chữ, cỡ) của quỹ đạo tạo gần nhất, để Tab 5 biết Tab 1 đã gõ chữ khác
        self.var_sim_joint = tk.StringVar(value="J2")

        # Tab Thực nghiệm
        self.var_exp_joint = tk.StringVar(value="J2")

        # Thanh trạng thái trên cùng
        self.var_banner_conn = tk.StringVar(
            value=f"GIẢ LẬP - an toàn | Chưa kết nối ({DEFAULT_BAUDRATE} {SERIAL_FORMAT})"
        )
        self.var_banner_qd = tk.StringVar(value="Quỹ đạo: Chưa tạo")
        self.var_banner_kh = tk.StringVar(value="Khả thi: Chưa kiểm")
        self.var_banner_mode = tk.StringVar(value="Robot thật: chưa kết nối")

    def _build_menubar(self) -> None:
        menubar = tk.Menu(self.root)
        menu_help = tk.Menu(menubar, tearoff=0)
        menu_help.add_command(label="Hướng dẫn nhanh 5 bước", command=self.on_mo_huong_dan_nhanh)
        menu_help.add_command(label="Mở thư mục kết quả", command=self.on_mo_thu_muc_ket_qua)
        menubar.add_cascade(label="Trợ giúp", menu=menu_help)
        self.root.config(menu=menubar)
        self._menubar = menubar
        self._menu_help = menu_help

    def _build_ui(self) -> None:
        style = ttk.Style(self.root)
        if "clam" in style.theme_names():
            style.theme_use("clam")
        style.configure("Normal.TEntry", fieldbackground="#FFFFFF", foreground="#111827")
        style.configure("Invalid.TEntry", fieldbackground="#FEE2E2", foreground="#991B1B")
        style.configure("Primary.TButton", font=("TkDefaultFont", 9, "bold"))

        self._build_menubar()

        banner = ttk.Frame(self.root, padding=(10, 5))
        banner.pack(fill=tk.X)
        self.lbl_banner_conn: Optional[ttk.Label] = None
        self.lbl_banner_kh: Optional[ttk.Label] = None
        for var in (
            self.var_banner_conn,
            self.var_banner_qd,
            self.var_banner_kh,
            self.var_banner_mode,
        ):
            lbl = ttk.Label(banner, textvariable=var, relief=tk.GROOVE, padding=(8, 3))
            if var is self.var_banner_mode:
                lbl.pack(side=tk.RIGHT, padx=4, before=self.lbl_banner_conn)   # chiếm chỗ trước để không bị cắt chữ
            else:
                lbl.pack(side=tk.LEFT, padx=4, fill=tk.X, expand=True)
            if var is self.var_banner_conn:
                self.lbl_banner_conn = lbl
            elif var is self.var_banner_kh:
                self.lbl_banner_kh = lbl

        self._add_tooltip(self.lbl_banner_conn, "Trạng thái kết nối STM32 hiện tại. Luôn hiện 'GIẢ LẬP - an toàn' khi chưa mở cổng COM thật.")
        self._add_tooltip(self.lbl_banner_kh, "Kết quả kiểm tra khả thi robot & bộ đếm Timer4.")

        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 8))

        self.tab_ghep = ttk.Frame(self.notebook, padding=6)
        self.tab_dieu_khien = ttk.Frame(self.notebook, padding=8)
        self.tab_lqr = ttk.Frame(self.notebook, padding=6)
        self.tab_thuc_nghiem = ttk.Frame(self.notebook, padding=6)
        self.tab_bang_stm32 = ttk.Frame(self.notebook, padding=8)

        self.notebook.add(self.tab_ghep, text="1. Ghép chữ")
        self.notebook.add(self.tab_dieu_khien, text="2. Điều khiển")
        self.notebook.add(self.tab_lqr, text="3. Mô phỏng LQR/LQG")
        self.notebook.add(self.tab_thuc_nghiem, text="4. Thực nghiệm")
        self.notebook.add(self.tab_bang_stm32, text="5. Robot thật")  # C35: dieu khien robot that (COM) chi o tab nay

        self._build_tab_ghep_chu()
        self._build_tab_dieu_khien()
        self._build_tab_lqr_lqg()
        self._build_tab_thuc_nghiem()
        self._build_tab_bang_stm32()
        self._attach_tab3_tooltips()

    def _attach_tab3_tooltips(self) -> None:
        """Chỉ gắn chú giải cho các ô mà tên gọi chưa nói đủ."""
        mapping = {
            "▶ Mô phỏng KHÔNG / LQR / LQG": "Chạy cùng quỹ đạo qua 3 chế độ, dùng đúng bộ hệ số đang nhúng trong STM32.",
            "Rung từng khớp…": "Mở bảng và đồ thị rung của từng khớp, lưu CSV/PNG vào ket_qua/so_sanh_rung.",
            "Dùng quỹ đạo đã lập lịch": "Mô phỏng đúng quỹ đạo sẽ phát xuống robot. Bỏ tick: dùng quỹ đạo gốc trước khi lập lịch.",
            "Làm mượt": "Trung bình trượt 0,25 s để dễ đọc xu hướng.",
            "Tín hiệu gốc": "Hiện thêm tín hiệu chưa lọc, có răng cưa do độ phân giải encoder.",
            "▶ Nâng cao": "Nhiễu thử, dùng quỹ đạo chưa lập lịch. Bình thường không cần chỉnh.",
            "Sang robot thật →": "Mở Tab 5 để nạp firmware và chạy trên robot.",
            "KHÔNG": "Hiện hoặc ẩn đường KHÔNG bù trên đồ thị.",
            "LQR": "Hiện hoặc ẩn đường LQR trên đồ thị.",
            "LQG": "Hiện hoặc ẩn đường LQG trên đồ thị.",
            "Xem đoạn": "Chỉ vẽ khoảng thời gian đã nhập (hoặc bấm Enter trong ô).",
            "Toàn bộ": "Vẽ lại toàn bộ thời gian viết.",
        }

        o_nhap = {
            str(self.var_sim_joint): "Khớp hiện trên đồ thị, hoặc cả 6 khớp cùng lúc.",
            str(self.var_sim_robot): "Đúng mô hình: LQR và LQG ra gần như nhau. Chọn robot lệch để thấy phần encoder của LQG giúp được bao nhiêu.",
            str(self.var_lqr_disturb_mrad): "Nhiễu thử đặt vào phía động cơ, đơn vị mrad. 0 = không thêm nhiễu.",
            str(self.var_lqr_t_start): "Thời điểm đầu của đoạn cần xem, giây.",
            str(self.var_lqr_t_end): "Thời điểm cuối của đoạn cần xem, giây.",
        }

        def _walk(parent: tk.Widget) -> None:
            for ch in parent.winfo_children():
                tip = None
                if isinstance(ch, (ttk.Button, ttk.Checkbutton, ttk.Radiobutton)):
                    tip = mapping.get(str(ch.cget("text"))) or f"Chế độ STM32 bản cũ: {ch.cget('text')}"   # khung ẩn, giữ cho mã cũ
                elif isinstance(ch, ttk.Combobox):
                    tip = o_nhap.get(str(ch.cget("textvariable")), "Chọn một giá trị trong danh sách.")
                elif isinstance(ch, ttk.Entry):
                    tip = o_nhap.get(str(ch.cget("textvariable")), "Nhập số rồi bấm Enter.")
                if tip:
                    self._add_tooltip(ch, tip)
                _walk(ch)

        _walk(self.tab_lqr)

    # ------------------------------------------------------------------
    # Tab 5: Robot thật (màn hình ở tich_hop/e_robot_that/tab_robot_that.py; phần gửi lệnh/ghi dữ liệu ở đây)
    # ------------------------------------------------------------------
    def _mo_thu_muc(self, p: Path) -> None:
        try:
            Path(p).mkdir(parents=True, exist_ok=True)
            if sys.platform.startswith("win"):
                os.startfile(str(p))  # type: ignore[attr-defined]
        except Exception as exc:
            self._show_error("Không mở được thư mục", exc)

    def _rt_kenh(self, bat_buoc: bool = True) -> Optional[Any]:
        b = self.bang_stm32 if self._bang_stm32_dang_mo() else None
        k = getattr(b, "kenh", None) if b is not None else None
        if bat_buoc:
            if b is None:
                raise RuntimeError("Chưa mở được giao diện điều khiển: bấm lại vào Tab 5.")
            if k is None:
                raise RuntimeError("Bảng đang KHÓA COM (không phải realtime.py v461) — không gửi lệnh xuống robot được.")
            if not b.dang_ket_noi():
                raise RuntimeError("Robot chưa kết nối: chọn cổng COM rồi bấm KẾT NỐI.")
        return k

    def on_rt_chay(self, mode: int) -> bool:
        """C36: một nút = gửi chế độ (0 thường / 1 LQR / 3 LQG, vòng kín cho 1 và 3) rồi chạy quỹ đạo THẬT bằng run_qd của bảng."""
        try:
            if self._nap_ban:
                raise RuntimeError("Đang nạp firmware: đợi xong rồi mới chạy.")
            self._rt_kenh()
            b = self.bang_stm32
            if b.dang_chay():
                raise RuntimeError("Robot đang chạy: đợi xong hoặc bấm STOP rồi mới chạy lần mới.")
            if not b.so_diem():
                raise RuntimeError("Chưa có quỹ đạo: tạo chữ ở Tab 1 'Ghép chữ' rồi quay lại Tab 5.")
            # C58 (24/12): 5 lần chạy chữ m lúc 11:24-11:35 robot chạy lịch bảng tự tính mà không ai để ý: K3 giật gấp đôi, u đảo dấu liên tục
            if getattr(b, "gon", False) and str(getattr(b, "lich_dang_dung", "")).startswith("bảng tự tính: bạn đã bật tùy chọn nâng cao"):
                tl = messagebox.askyesnocancel(
                    "Robot chưa dùng lịch êm",
                    "Trong bảng đang bật tùy chọn nâng cao (Chống rung, TOPP-RA, Bù trễ bút, Bù đàn hồi hoặc Bo góc G2), nên robot sẽ chạy lịch "
                    "của bảng. Lịch này giật hơn và làm LQR/LQG rung thêm.\n\n"
                    "Có: tắt các tùy chọn đó và chạy lịch êm của tool (nên chọn).\nKhông: vẫn chạy lịch của bảng.\nHủy: chưa chạy.", icon="warning")
                if tl is None:
                    return False
                if tl and not b.dung_lich_em():
                    raise RuntimeError(f"Chưa chuyển được sang lịch êm ({b.lich_dang_dung}). Bấm đưa chữ vào lại từ Tab 1.")
        except Exception as exc:
            self._show_error("Chưa chạy được", exc)
            return False
        mode = int(mode)
        ap = 0 if mode == 0 else 1
        self.var_rt_mode.set(mode)
        self.var_rt_apply.set(bool(ap))
        r = self.on_rt_gui_che_do(mode=mode, ap=ap)
        if r is None:
            self.var_rt_lan_chay.set("Chưa chạy: STM32 chưa nhận chế độ.")
            return False
        try:
            if not b.chay_quy_dao():
                raise RuntimeError(b.ghi_chu_cuoi() or "Bảng chưa cho chạy, xem nhật ký của bảng.")
        except Exception as exc:
            self._show_error("Lỗi lệnh chạy quỹ đạo của bảng", exc)
            return False
        ten = {0: "BÌNH THƯỜNG (không bù)", 1: "CÓ LQR (bù xung thật)", 3: "CÓ LQG (bù xung thật)"}[mode]
        self.var_rt_lan_chay.set(f"Đang chạy: {ten}. Xem nhật ký bảng nếu robot không chạy (phanh/kích hoạt/gốc).")
        return True

    def on_rt_lay_lai_goc(self) -> bool:
        """C48: đặt lại gốc tọa độ bằng góc STM32 lưu lúc mất kết nối (theo code ko_encoder). Không phát xung."""
        try:
            self._rt_kenh()
            b = self.bang_stm32
            q = b.goc_truoc_khi_mat_ket_noi()
            if not messagebox.askyesno(
                    "Lấy lại góc trước khi mất kết nối",
                    "STM32 đã lưu góc lúc mất kết nối:\n\n" + "\n".join(f"   K{i + 1} = {v:.3f}°" for i, v in enumerate(q))
                    + "\n\nChỉ chọn Có nếu từ lúc đó cánh tay KHÔNG bị đẩy, võng hay rơi. Không chắc thì chọn Không, "
                      "đưa robot về đúng HOME rồi bấm Đặt gốc.\nRobot không chuyển động ở bước này.", icon="warning", default="no"):
                return False
            if not b.dat_lai_goc(q):
                raise RuntimeError("Bảng chưa cho đặt góc: bấm Kích hoạt (phanh, driver, ON) trước. Lý do cụ thể ở nhật ký của bảng.")
            self.var_rt_lan_chay.set("Đã gửi góc cũ xuống STM32. Xem nhật ký bảng báo đã đặt gốc rồi mới chạy.")
            return True
        except Exception as exc:
            self._show_error("Chưa lấy lại được góc", exc)
            return False

    def on_rt_stop(self) -> None:
        try:
            if self._bang_stm32_dang_mo():
                self.bang_stm32.dung()
                self.var_rt_lan_chay.set("Đã gửi STOP.")
        except Exception as exc:
            self._show_error("Lỗi STOP", exc)

    def on_rt_gui_che_do(self, mode: Optional[int] = None, ap: Optional[int] = None) -> Optional[Dict[str, Any]]:
        try:
            k = self._rt_kenh()
            if self.bang_stm32.dang_chay():
                raise RuntimeError("Robot đang chạy: chỉ đổi chế độ khi robot đứng yên.")
            mode = int(self.var_rt_mode.get()) if mode is None else int(mode)
            ap = int(bool(self.var_rt_apply.get())) if ap is None else int(ap)
            anh_b = bool((k.trang_thai_96 or {}).get("image_b"))
            if ap:
                st = k.doc_trang_thai()
                anh_b = bool((st or {}).get("image_b"))
                if not anh_b:
                    raise RuntimeError("STM32 đang chạy firmware cũ, không bù LQR/LQG được. Bấm NẠP LQR/LQG.")
                if not messagebox.askyesno("Bật vòng kín trên robot thật",
                                           f"Chế độ {CHE_DO_RT.get(mode, mode)}: STM32 sẽ bù xung thật vào động cơ.\n"
                                           + ("" if mode != 1 else
                                              "LQR không xem encoder: động cơ trượt bước thì chỉ còn ALARM của driver báo, bạn phải tự quan sát.\n"
                                              if st.get("lqr_bo_qua_encoder") else
                                              "Firmware trên STM32 là bản cũ: encoder sai thì LQR vẫn bị tự ngắt. Muốn bỏ thì bấm NẠP LQR/LQG.\n") +
                                           "Có người đứng cạnh nút dừng khẩn và vùng làm việc trống?", icon="warning", default="no"):
                    return None
            r = k.gui_che_do(mode, ap, cho_phep_ap_dung=anh_b)
            if r["kq"] != "ack":
                ly = {2: "sai tham số", 3: "firmware cũ không cho vòng kín", 4: "robot đang bận/chạy"}.get(int(r["ly_do"] or 0), str(r["ly_do"]))
                raise RuntimeError(f"STM32 không nhận chế độ: {r['kq']} ({ly}).")
            self._rt_mode_da_gui = mode
            them = "đang gửi dữ liệu 1 kHz" if r["du_lieu_1khz"] else "firmware cũ, chỉ có dữ liệu 100 Hz"
            self.var_rt_info.set(f"STM32 đã nhận chế độ {CHE_DO_RT.get(mode, mode)}{' có bù xung' if ap else ''}; {them}.")
            try:
                self.var_rt_lan_chay.set("Lần chạy tới: " + ("BÌNH THƯỜNG" if mode == 0 else f"CÓ {CHE_DO_RT[mode]}" + (" (bù thật)" if ap else " (chỉ đo)")))
            except Exception:
                pass
            return r
        except Exception as exc:
            self._show_error("Lỗi gửi chế độ LQR/LQG", exc)
            return None

    def on_rt_doc_trang_thai(self) -> Optional[Dict[str, Any]]:
        try:
            k = self._rt_kenh()
            st = k.doc_trang_thai()
            if st is None:
                raise RuntimeError("STM32 không trả lời: firmware chưa có LQR/LQG hoặc mất liên lạc.")
            self.var_rt_info.set(
                f"STM32: chế độ {CHE_DO_RT.get(st['mode'], st['mode'])}, bù xung thật {'BẬT' if st['apply'] else 'TẮT'}, "
                f"tính LQG lâu nhất {st['max_us']:.1f} µs/1000 µs, {'cho phép bù' if st.get('image_b') else 'firmware cũ không cho bù'}, "
                f"tự ngắt vì an toàn: {'CÓ' if st.get('closed_loop_tripped') else 'không'}, xung bù đang giữ {st['hold']}"
            )
            return st
        except Exception as exc:
            self._show_error("Lỗi đọc trạng thái 0x96", exc)
            return None

    def _rt_nhan_che_do(self) -> str:
        m = self._rt_mode_da_gui
        return {0: "KHONG", 1: "LQR", 3: "LQG"}.get(m, "chua_gui") if m is not None else "chua_gui"

    def on_rt_ghi_tay(self) -> None:
        try:
            k = self._rt_kenh()
            if k.dang_ghi:
                p = k.dung_ghi()
                self.btn_rt_ghi.configure(text="Bắt đầu ghi")
                if p is not None:
                    self._rt_xong_mot_lan(Path(p))
            else:
                p = k.bat_dau_ghi(nhan=self._rt_nhan_che_do(), meta=self._rt_meta())
                self.btn_rt_ghi.configure(text="Dừng ghi")
                self.var_rt_info.set(f"Đang ghi: {p}")
        except Exception as exc:
            self._show_error("Lỗi ghi dữ liệu robot", exc)

    def _rt_chay_tay(self) -> bool:
        f = getattr(self.bang_stm32, "dang_chay_tay", None) if self._bang_stm32_dang_mo() else None
        return bool(f()) if callable(f) else False

    def _rt_meta(self) -> Dict[str, Any]:
        qd = getattr(self, "quy_dao", None)
        tay = self._rt_chay_tay()
        m = {"chuoi": ("" if tay or qd is None else qd.meta.get("chuoi", "")), "che_do": self._rt_mode_da_gui,
             "kieu": "chay_tay" if tay else "quy_dao"}
        if not tay and qd is not None:                        # C55: đủ để dựng lại đúng quỹ đạo đã chạy khi phân tích sau này
            m.update(co_chu_mm=qd.meta.get("co_chu_mm"), lich=getattr(self.bang_stm32, "lich_dang_dung", ""), che_do_lap_lich=self._selected_plan_mode_code())
            L = getattr(self.bang_stm32, "_lich_tool", None)
            if L and m["lich"] == "lịch của tool":            # C60: thông số lịch đã gửi, để hồ sơ xuất ra ghi đúng lần chạy đó
                m["thong_so_lich"] = {"v_vong_s": [round(float(x), 3) for x in L["v_rps"]], "a_vong_s2": [round(float(x), 2) for x in L["a_rps2"]],
                                      "tong_s": round(float(L["points"][-1][0]), 3), "so_doan": int(len(L["dt_slots"]))}
        return m

    def _rt_tu_bat_du_lieu(self, k: Any, b: Any) -> None:
        """Vừa nối COM: gửi chế độ KHÔNG bù một lần để STM32 bắt đầu gửi encoder 1 kHz (đồ thị rung cần dữ liệu này)."""
        now = time.monotonic()
        if self._rt_noi_tu == 0.0:
            self._rt_noi_tu = now
        if k.so_khung_tlm != self._rt_khung_truoc:      # đang có dữ liệu 1 kHz
            self._rt_khung_truoc, self._rt_noi_tu = k.so_khung_tlm, now
            return
        if self._rt_mode_da_gui is not None or self._rt_thu_bat >= 3 or now - self._rt_noi_tu < 3.0:
            return
        self._rt_noi_tu = now
        self._rt_thu_bat += 1
        r = k.gui_che_do(0, 0)
        if r["kq"] == "ack":
            self._rt_mode_da_gui = 0
            self.var_rt_info.set("Đã nối STM32, chế độ KHÔNG bù. Mỗi lần robot chạy, tool tự ghi và mở được đồ thị rung.")

    def _rt_lay_lai_moc(self, k: Any) -> None:
        """C41: 'Đặt gốc' đổi gốc encoder nhưng STM32 vẫn giữ mốc sai số cũ (K2 lệch 70 000 bước, bị cắt ở 32 768).
        Robot đứng yên mà sai số quá lớn → gửi lại đúng chế độ đang có để lấy mốc mới. Chỉ làm khi KHÔNG bù xung."""
        d = getattr(k, "tlm_cuoi", None)
        now = time.monotonic()
        if not d or d.get("dang_phat") or self._rt_tu_ghi_dang or k.dang_ghi or now - self._rt_moc_tu < 5.0:
            return
        if max(abs(int(x)) for x in d["e"][-1]) < NGUONG_MAT_MOC_BUOC:
            return
        self._rt_moc_tu = now
        if d.get("apply"):
            self.var_rt_info.set("Mốc encoder chưa đúng (vừa Đặt gốc?). Mở Nâng cao, bấm 'Gửi chế độ' lại trước khi chạy.")
            return
        k.gui_che_do(int(d.get("mode", 0)), 0)

    def _rt_xong_mot_lan(self, p: Path) -> None:
        """C42: phân tích + vẽ ở tiến trình riêng, kết quả về qua _rt_nhan_tien_trinh (không làm khựng luồng COM)."""
        self._rt_logs.append(p)
        self.btn_rt_1lan.configure(state="normal")
        self.var_rt_info.set(f"Đã ghi {p.name}, đang phân tích…")
        self._rt_mo_tien_trinh(p, ve=bool(self.var_rt_tu_ve.get()), lay_kq=True)

    def _rt_nhan_tien_trinh(self) -> None:
        while True:
            try:
                p, r = self._rt_q.get_nowait()
            except Exception:
                return
            if r.get("loi"):
                self.var_rt_info.set(f"Đã ghi {p.name} nhưng chưa phân tích được: {r['loi']}")
                continue
            km = {True: "hệ số khớp mô phỏng", False: "hệ số KHÔNG KHỚP mô phỏng, cần nạp lại firmware", None: "firmware cũ, chưa có mã hệ số"}[r["khop_ma"]]
            self._rt_nhan_ket_qua(p, r)
            self.var_rt_info.set(
                f"Xong {r['ten_che_do']}{' (chạy tay)' if r['kieu'] == 'chay_tay' else ''}: rung {self._rt_chu_rung(r)}, {r['so_mau_chay']} mẫu, mất {r['mat_mau']}; {km}. "
                f"File: {p.name}"
            )
            if r.get("khop_hong"):
                self.var_rt_info.set("KHÔNG DÙNG ĐƯỢC số rung lần này: encoder " + ", ".join(f"K{j}" for j in r["khop_hong"])
                                     + " không theo lệnh. Kiểm dây encoder, tiếp đất và vị trí thật của robot trước khi chạy tiếp."
                                     + (" STM32 đã tự ngắt bù." if r.get("ngat") else ""))

    def _rt_tick(self) -> None:
        try:
            self._rt_cap_nhat_den()
        except Exception:
            pass
        try:
            self._rt_nhan_tien_trinh()
        except Exception:
            pass
        try:
            k = self._rt_kenh(bat_buoc=False)
            b = self.bang_stm32 if self._bang_stm32_dang_mo() else None
            if k is not None and b is not None and b.dang_ket_noi():
                chay = b.dang_chay()
                now = time.monotonic()
                if not chay:
                    self._rt_tu_bat_du_lieu(k, b)
                    self._rt_lay_lai_moc(k)
                    d = k.tlm_cuoi or {}
                    if d.get("da_ngat") and int(d.get("mode", 0)) != 0:     # C45: log 23/12 12:17: 6 lần 'LQG' đều đã khóa bù từ trước
                        self.var_rt_lan_chay.set(f"{CHE_DO_RT.get(int(d['mode']), '')} ĐANG BỊ KHÓA BÙ (tự ngắt): chạy bây giờ là KHÔNG bù. "
                                                 "Kiểm encoder, Đặt gốc, rồi Nâng cao → Gửi chế độ lại.")
                if self.var_rt_tu_ghi.get() and chay and not k.dang_ghi:
                    p = k.bat_dau_ghi(nhan=("TAY_" if self._rt_chay_tay() else "") + self._rt_nhan_che_do(), meta=self._rt_meta())
                    self._rt_tu_ghi_dang = True
                    self.var_rt_info.set(f"Robot đang chạy — tự ghi: {p.name}")
                if self._rt_tu_ghi_dang:
                    if chay:
                        self._rt_dung_tu = 0.0
                    elif self._rt_dung_tu == 0.0:
                        self._rt_dung_tu = now
                    elif now - self._rt_dung_tu > 1.5:
                        p = k.dung_ghi()
                        self._rt_tu_ghi_dang = False
                        self._rt_dung_tu = 0.0
                        if p is not None:
                            self._rt_xong_mot_lan(Path(p))
                elif not k.dang_ghi and k.so_khung_tlm and not chay:
                    tt = k.tom_tat()
                    km = {True: "KHỚP", False: "KHÔNG KHỚP", None: "?"}[tt["khop_ma"]]
                    self.var_rt_info.set(f"STM32 đang gửi {tt['mau_moi_s']:.0f} mẫu/s, mất {tt['mat_mau']}. Hệ số LQR/LQG trong STM32 so với mô phỏng: {km}.")
            else:
                self._rt_noi_tu, self._rt_thu_bat, self._rt_mode_da_gui = 0.0, 0, None
        except Exception:
            pass
        self._hen("rt_tick", 300, self._rt_tick)

    def on_rt_so_sanh(self, paths: Optional[List[Path]] = None) -> Optional[List[Dict[str, Any]]]:
        from tich_hop.e_robot_that.du_lieu_robot import THU_MUC_LOG, bang_chu, so_sanh_log, ve_so_sanh
        from tich_hop.e_robot_that.ve_rung import ve_chuoi_tin_hieu

        try:
            if paths is None:
                fs = filedialog.askopenfilenames(title="Chọn các file dữ liệu robot (cùng quỹ đạo, khác chế độ)",
                                                 initialdir=str(THU_MUC_LOG), filetypes=[("Dữ liệu robot", "*.jsonl")])
                paths = [Path(x) for x in fs] if fs else list(self._rt_logs)
            if not paths:
                raise RuntimeError("Chưa có file dữ liệu: chạy quỹ đạo trong bảng (tự ghi) với từng chế độ trước.")
            if len(paths) == 1:
                self.on_rt_xem_mot_lan(paths[0])
                return None
            if self._bang_stm32_dang_mo() and self.bang_stm32.dang_chay():
                raise RuntimeError("Robot đang chạy: đợi xong rồi mới so sánh, vẽ lúc này có thể làm mất liên lạc STM32.")
            rows = so_sanh_log(paths)
            # C59: tên theo lần chạy mới nhất trong nhóm, nên bấm so sánh lại cùng các file thì ghi đè, không đẻ thêm file
            stamp = max("_".join(p.stem.split("_")[1:3]) for p in paths) + f"_{len(paths)}lan"
            png = ve_so_sanh(rows, THU_MUC_LOG / f"so_sanh_{stamp}.png")
            png2 = ve_chuoi_tin_hieu(rows, THU_MUC_LOG / f"so_sanh_{stamp}_tung_buoc.png")
            md = bang_chu(rows)
            (THU_MUC_LOG / f"so_sanh_{stamp}.md").write_text(md + "\n", encoding="utf-8")
            self._mo_so_sanh_robot(rows, [("So sánh", png)] + ([("Từ góc tới rung", png2)] if png2 else []))
            return rows
        except Exception as exc:
            self._show_error("Lỗi so sánh dữ liệu robot", exc)
            return None

    def _mo_so_sanh_robot(self, rows: List[Dict[str, Any]], hinh: List[Tuple[str, Path]]) -> tk.Toplevel:
        """C59: bảng số ở trên, đồ thị ở dưới theo thẻ, tự thu cho vừa màn hình."""
        win = tk.Toplevel(self.root)
        win.title("So sánh rung trên robot thật")
        db = all(r.get("rung_dau_but_um") is not None for r in rows)
        cot = [("cd", "Chế độ", 90), ("db", "Rung đầu bút (µm)" if db else "Rung góc J1–J5 (mrad)", 150), ("g", "Giảm so với KHÔNG", 130), ("k", "Khoảng tin cậy 95 %", 140)] \
            + [(f"j{j}", f"J{j + 1} (mrad)", 75) for j in range(5)] + [("m", "Mẫu thiếu", 75), ("h", "Hệ số", 80), ("f", "File", 240)]
        tr = ttk.Treeview(win, columns=[c[0] for c in cot], show="headings", height=min(6, len(rows)))
        for c, t, w in cot:
            tr.heading(c, text=t); tr.column(c, width=w, anchor=tk.CENTER)
        for r in rows:
            g, k = r.get("giam_%"), r.get("giam_ktc")
            v = "encoder sai " + ",".join(f"K{j}" for j in r["khop_hong"]) if r.get("khop_hong") else "mốc" if r["che_do"] == [0] and k is None else "—" if g is None else f"{g:.1f} %"
            tr.insert("", tk.END, values=[r["ten_che_do"], f"{r['rung_dau_but_um']:.1f}" if db else f"{r['rung_enc_tong_mrad']:.4f}", v,
                                          "—" if k is None else f"{k[0]:.0f} đến {k[1]:.0f} %", *[f"{x:.3f}" for x in r["rung_enc_mrad"][:5]], r["mat_mau"],
                                          {True: "KHỚP", False: "KHÔNG KHỚP", None: "—"}[r["khop_ma"]], Path(r["file"]).name])
        tr.pack(fill=tk.X, padx=6, pady=6)
        nb = ttk.Notebook(win); nb.pack(fill=tk.BOTH, expand=True)
        for ten, p in hinh:
            f = ttk.Frame(nb); nb.add(f, text=ten)
            try:
                from PIL import Image, ImageTk  # type: ignore
                im = Image.open(p); im.thumbnail((win.winfo_screenwidth() - 40, win.winfo_screenheight() - 260), Image.LANCZOS)
                lb = ttk.Label(f); lb.image = ImageTk.PhotoImage(im, master=win); lb.configure(image=lb.image); lb.pack()
            except Exception as exc:
                ttk.Label(f, text=f"Không mở được hình ({exc}). File: {p}").pack()
        from tich_hop.e_robot_that.ve_rung import CACH_TINH
        f = ttk.Frame(nb); nb.add(f, text="Cách tính và nguồn")
        tx = scrolledtext.ScrolledText(f, wrap=tk.WORD, font=("TkDefaultFont", 10), padx=12, pady=8)
        tx.insert("1.0", CACH_TINH); tx.configure(state="disabled"); tx.pack(fill=tk.BOTH, expand=True)      # chỉ đọc, vẫn bôi đen chép được
        nut = ttk.Frame(win); nut.pack(fill=tk.X, padx=6, pady=(4, 0))
        b = ttk.Button(nut, text="Xuất hồ sơ các lần chạy này", command=lambda: self.on_rt_xuat_ho_so([Path(r["file"]) for r in rows])); b.pack(side=tk.RIGHT)
        self._add_tooltip(b, "Ra một thư mục có báo cáo, đồ thị, thông số, công thức và số liệu gốc để gửi người khác kiểm tra.")
        ttk.Label(win, foreground="#475569", text="Đo ở encoder động cơ rồi tính ra đầu bút. Phần rung do tay đàn hồi sau hộp số thì encoder không thấy. "
                  f"Hình và bảng lưu ở {Path(hinh[0][1]).parent}").pack(anchor=tk.W, padx=6, pady=(0, 4))
        return win

    def _bang_stm32_dang_mo(self) -> bool:
        b = getattr(self, "bang_stm32", None)
        return b is not None and not b.da_dong

    def on_mo_bang_stm32(self) -> Optional[Any]:
        from tich_hop.e_robot_that.bang_stm32_day_du import BangStm32DayDu, tim_realtime

        if self._bang_stm32_dang_mo():
            try:
                self.bang_stm32.win.lift()
            except Exception:
                pass
            return self.bang_stm32
        if self._nap_ban:
            self._show_error("Đang nạp firmware", RuntimeError("Đợi nạp xong rồi mới mở bảng điều khiển."))
            return None
        if self.ctl.connected and not self.ctl.gia_lap:
            self._show_error(
                "Một cổng COM, một chủ",
                RuntimeError("Tab 2/4 đang kết nối COM thật. Bấm Ngắt ở Tab 2 trước khi mở bảng STM32 đầy đủ."),
            )
            return None
        try:
            nguon = tim_realtime()
            self.bang_stm32 = BangStm32DayDu(self.root, nguon, on_dong=self._on_bang_stm32_dong,
                                             giu_hen_gio=lambda: self._hen_ma.values(), on_nap=self.on_nap, khung=self.khung_bang)
            if self.bang_stm32.nhung:
                self._rt_hien_trang(False)
            self._dong_mau_nen()
        except FileNotFoundError as exc:           # bản tải về không kèm phần mềm robot: ghi ngay trong tab, không bật hộp lỗi
            self.bang_stm32 = None
            if getattr(self, "_nhan_thieu", None) is None:
                self._nhan_thieu = ttk.Label(self.khung_bang, text=str(exc), justify=tk.CENTER, wraplength=760, font=("Segoe UI", 11))
                self._nhan_thieu.place(relx=0.5, rely=0.3, anchor=tk.CENTER)
            return None
        except Exception as exc:
            self.bang_stm32 = None
            self._show_error("Lỗi mở bảng STM32 đầy đủ", exc)
            return None
        khoa = "" if nguon.cho_phep_com else " — KHÓA COM THẬT"
        self.var_bang_trang_thai.set(f"Bảng đang mở ({nguon.phien_ban}{khoa})." + ("" if nguon.cho_phep_com else f" {nguon.ghi_chu}"))
        self.var_bang_nguon.set(f"Bảng điều khiển: {nguon.path} ({nguon.phien_ban})")
        return self.bang_stm32

    def _on_bang_stm32_dong(self) -> None:
        self.bang_stm32 = None
        self._rt_mode_da_gui = None
        if hasattr(self, "var_bang_trang_thai"):
            self.var_bang_trang_thai.set("Bảng đã đóng, COM đã ngắt.")

    def on_dong_bang_stm32(self) -> None:
        if self._bang_stm32_dang_mo():
            self.bang_stm32.dong()

    def on_dua_quy_dao_sang_bang(self) -> Optional[Dict[str, Any]]:
        try:
            if self.quy_dao is None and self.on_tao_va_xem() is None:
                raise RuntimeError("Chưa có quỹ đạo: nhập chữ ở Tab 1 và bấm tạo trước.")
            assert self.quy_dao is not None
            bang = self.on_mo_bang_stm32()
            if bang is None:
                return None
            ok_in, vals, _ = self.kiem_tra_dau_vao(cap_nhat_ket_luan=False)
            spec_xl = self._spec_nguon_hien_tai()
            # C54: gửi kèm lịch đã kiểm (chế độ chọn ở Tab 1) để robot chạy đúng lịch đó, không để bảng tự lập lịch lại
            kh = None
            if ok_in and spec_xl.nguon == "v461":
                kh = kiem_tra_quy_dao(self.quy_dao, spacing_mm=float(vals["spacing"]), v_max_rps=float(vals["vmax_rps"]), a_max_rps2=float(vals["amax_rps2"]),
                                      che_do_lap_lich=self._selected_plan_mode_code(), nguon_datn="v461")
                if not kh.ok:
                    raise RuntimeError("Lịch chạy không đạt kiểm tra: " + "; ".join(kh.issues[:3]))
                self.ke_hoach = kh
                self._set_step_status(3, "ok")
                self._refresh_status_views()
            res = bang.dua_quy_dao(
                self.quy_dao,
                ke_hoach=kh,
                ten=str(self.quy_dao.meta.get("chuoi", "chuoi")),
                v_max_rps=float(vals["vmax_rps"]) if ok_in else float(max(spec_xl.safe_motor_rps)),
                a_max_rps2=float(vals["amax_rps2"]) if ok_in else float(max(spec_xl.safe_motor_accel_rps2)),
                nguon_datn=spec_xl.nguon,
            )
            self.var_bang_trang_thai.set(
                f"Đã đưa '{self.quy_dao.meta.get('chuoi', '')}' vào giao diện điều khiển: {res['so_diem_bang']} điểm. Đang dùng {res.get('lich', 'lịch bảng tự tính')}."
            )
            self._qd_da_dua = self.quy_dao
            self._rt_xoa_ket_qua()
            return res
        except Exception as exc:
            self._show_error("Lỗi đưa quỹ đạo vào giao diện điều khiển", exc)
            return None

    # ------------------------------------------------------------------
    # Tab 1: Ghép chữ (luồng người mới 5 bước + Nâng cao thu gọn)
    # ------------------------------------------------------------------
    def _build_step_bar(self, parent: ttk.Frame) -> None:
        bar = ttk.LabelFrame(parent, text="Quy trình 5 bước cho người mới", padding=(6, 4))
        bar.pack(side=tk.TOP, fill=tk.X, pady=(0, 5))
        step_tips = {
            1: "Bước 1: Nhập chuỗi chữ tiếng Việt (không ký tự đặc biệt) và chiều cao chữ a/o (10..120 mm).",
            2: "Bước 2: Ghép quỹ đạo trong RAM theo QĐ 31/2002 và kiểm tra IK/tầm với robot.",
            3: "Bước 3: Lập lịch PVT Q46 / MOVE theo giới hạn NEMA23 45V (hàng đợi 64 ô v461, 4000 xung/vòng), 0 lỗi oracle C.",
            4: "Bước 4: Mô phỏng 3 chế độ (KHONG, LQR, LQG) để xem mức giảm rung & sai số đầu bút.",
            5: "Bước 5: Xuất file Excel (.xlsx cấu trúc QUY_DAO 7 cột) khi cần lưu quỹ đạo hoặc bộ 34 ký tự.",
        }
        for idx, (step_no, title) in enumerate(self.STEP_TITLES):
            if idx > 0:
                ttk.Label(bar, text="→", foreground="#6B7280", font=("TkDefaultFont", 10, "bold")).pack(
                    side=tk.LEFT, padx=3
                )
            box = tk.Frame(bar, bd=1, relief=tk.GROOVE, background="#F9FAFB", padx=8, pady=3)
            box.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
            dot = tk.Label(box, text="●", foreground="#9CA3AF", background="#F9FAFB", font=("TkDefaultFont", 10, "bold"))
            dot.pack(side=tk.LEFT, padx=(0, 5))
            lbl = tk.Label(box, text=title, background="#F9FAFB", foreground="#111827", font=("TkDefaultFont", 8, "bold"))
            lbl.pack(side=tk.LEFT)
            self._step_boxes[step_no] = box
            self._step_dots[step_no] = dot
            self._add_tooltip(box, step_tips[step_no])
            self._add_tooltip(lbl, step_tips[step_no])
            self._set_step_status(step_no, self.step_states.get(step_no, "idle"))

    def _set_step_status(self, step_no: int, state: str) -> None:
        self.step_states[step_no] = state
        dot = self._step_dots.get(step_no)
        box = self._step_boxes.get(step_no)
        if state == "ok":
            dot_col, bg = "#16A34A", "#ECFDF5"
        elif state == "fail":
            dot_col, bg = "#DC2626", "#FEF2F2"
        else:
            dot_col, bg = "#9CA3AF", "#F9FAFB"
        if dot is not None:
            dot.configure(foreground=dot_col, background=bg)
        if box is not None:
            box.configure(background=bg)
            for ch in box.winfo_children():
                if isinstance(ch, tk.Label) and ch is not dot:
                    ch.configure(background=bg)

    def _set_ket_luan(self, trang_thai: str, text: str) -> None:
        self.var_ket_luan.set(text)
        if trang_thai == "ok":
            bg, fg = "#DCFCE7", "#14532D"
        elif trang_thai == "fail":
            bg, fg = "#FEE2E2", "#7F1D1D"
        else:
            bg, fg = "#F3F4F6", "#1F2937"
        if getattr(self, "lbl_ket_luan", None) is not None:
            self.lbl_ket_luan.configure(background=bg, foreground=fg)

    def toggle_nang_cao(self, force: Optional[bool] = None) -> None:
        target = (not self._adv_expanded) if force is None else bool(force)
        self._adv_expanded = target
        if target:
            self.frm_adv_body.pack(fill=tk.X, pady=(4, 0))
            self.btn_toggle_adv.configure(text="▼ Nâng cao (thông số kỹ thuật)")
        else:
            self.frm_adv_body.pack_forget()
            self.btn_toggle_adv.configure(text="▶ Nâng cao (thông số kỹ thuật)")

    def _build_tab_ghep_chu(self) -> None:
        self._build_step_bar(self.tab_ghep)

        body = ttk.Frame(self.tab_ghep)
        body.pack(fill=tk.BOTH, expand=True)

        left = ttk.Frame(body, width=385)
        left.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))

        grp_in = ttk.LabelFrame(left, text="Thông số cơ bản (RAM, tỉ lệ chữ Việt QĐ 31/2002)", padding=6)
        grp_in.pack(fill=tk.X, pady=(0, 5))

        basic_fields = [
            ("chuoi", "Chuỗi ký tự:", self.var_chuoi, "Nhập chữ cái/từ tiếng Việt cần viết (hỗ trợ cả chữ hoa/thường và dấu thanh). Mặc định: 'HOA'."),
            ("co_chu", "Chiều cao chữ (a/o, mm):", self.var_co_chu, "Chiều cao 1u của chữ 'a/o' (đơn vị: mm). Mặc định: 40 mm. Hợp lệ: 10..120 mm (b/h/k/l/g/y tự nhân 2,5u)."),
            ("he_so_rong", "Chiều rộng chữ (hệ số):", self.var_he_so_rong, "Hệ số co giãn ngang chữ (không đơn vị). Để trống = 1,0 (giữ tỉ lệ chuẩn). Hợp lệ: 0,4..2,0."),
            ("kc_chu", "Khoảng cách chữ (mm):", self.var_kc_chu, "Khe hở ngang giữa 2 chữ liền nhau (mm). Để trống = 0,3u. Hợp lệ: 0..200 mm."),
            ("kc_tu", "Khoảng cách từ (mm):", self.var_kc_tu, "Khoảng cách giữa các từ cách bởi dấu cách (mm). Để trống = 1u. Hợp lệ: 0..300 mm."),
            ("kc_dong", "Khoảng cách dòng (mm):", self.var_kc_dong, "Khoảng cách giữa các dòng kẻ chân (mm). Để trống = 5u. Hợp lệ: 10..500 mm."),
        ]
        for r, (key, text, var, tip) in enumerate(basic_fields):
            lbl = ttk.Label(grp_in, text=text)
            lbl.grid(row=r, column=0, sticky=tk.W, pady=2)
            ent = ttk.Entry(grp_in, textvariable=var, width=16, style="Normal.TEntry")
            ent.grid(row=r, column=1, sticky=tk.EW, padx=(6, 0), pady=2)
            ent.bind("<KeyRelease>", lambda _e: self._on_input_changed())
            ent.bind("<FocusOut>", lambda _e: self._on_input_changed())
            self._input_entries[key] = ent
            self._add_tooltip(lbl, tip)
            self._add_tooltip(ent, tip)
        grp_in.columnconfigure(1, weight=1)

        # Nút luồng 1 chạm + Xuất Excel cho người mới
        hero_row = ttk.Frame(left)
        hero_row.pack(fill=tk.X, pady=(0, 4))
        self.btn_chay_day_du = ttk.Button(
            hero_row,
            text="Chạy kiểm tra đầy đủ (2→4)",
            style="Primary.TButton",
            command=self.on_chay_kiem_tra_day_du,
        )
        self.btn_chay_day_du.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        self._add_tooltip(
            self.btn_chay_day_du,
            "Chạy tự động từ Bước 2 đến Bước 4: Tạo & xem quỹ đạo → Kiểm tra khả thi → Mô phỏng LQR 3 chế độ và đưa ra Kết luận dễ hiểu.",
        )

        self.btn_xuat_excel = ttk.Button(
            hero_row,
            text="Xuất Excel...",
            command=self.on_xuat_excel,
        )
        self.btn_xuat_excel.pack(side=tk.LEFT)
        self._add_tooltip(
            self.btn_xuat_excel,
            "Xuất quỹ đạo chuỗi hiện tại (1 file .xlsx) hoặc cả bộ 34 ký tự theo cỡ chữ đang nhập (đúng mẫu QUY_DAO 7 cột). "
            "Mỗi file được đọc lại và kiểm roll/pitch/yaw = hướng đầu bút trước khi báo ĐẠT.",
        )
        self.btn_kiem_rpy = ttk.Button(hero_row, text="Kiểm RPY đầu bút...", command=self.on_kiem_rpy_file)
        self.btn_kiem_rpy.pack(side=tk.LEFT, padx=(4, 0))
        self._add_tooltip(
            self.btn_kiem_rpy,
            "Chọn file Excel (QUY_DAO + KHOP) bất kỳ: tính lại tư thế đầu bút từ góc khớp bằng FK chuẩn (DH v461, "
            "đầu bút = khung 6, trục bút +Z6) và so với x y z rx ry rz trong file. Quy ước R = Rz(rz)·Ry(ry)·Rx(rx).",
        )

        grp_btn = ttk.Frame(left)
        grp_btn.pack(fill=tk.X, pady=(0, 5))
        self.btn_tao_va_xem = ttk.Button(grp_btn, text="Tạo & xem", command=self.on_tao_va_xem)
        self.btn_tao_va_xem.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3))
        self._add_tooltip(self.btn_tao_va_xem, "Bước 2: Ghép quỹ đạo chữ trong RAM và vẽ đường chữ + góc RPY + kiểm IK.")

        self.btn_kiem_kha_thi = ttk.Button(grp_btn, text="Kiểm tra khả thi", command=self.on_kiem_tra_kha_thi)
        self.btn_kiem_kha_thi.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3))
        self._add_tooltip(self.btn_kiem_kha_thi, "Bước 3: Lập lịch PVT Q46 / MOVE và kiểm giới hạn NEMA23 45V, khớp q2..q6, Z an toàn, băng thông UART & oracle C.")

        self.btn_gui_chay_tab1 = ttk.Button(grp_btn, text="Gửi & chạy", command=self.on_gui_va_chay)
        self.btn_gui_chay_tab1.pack(side=tk.LEFT, fill=tk.X, expand=True)
        self._add_tooltip(self.btn_gui_chay_tab1, "HÀNH ĐỘNG CHẠY ROBOT: Luôn hỏi hộp thoại xác nhận trước khi gửi chuỗi PVT Q46 / MOVE (mặc định GIẢ LẬP).")

        # Khung Kết luận dễ hiểu
        grp_kl = ttk.LabelFrame(left, text="Kết luận kiểm tra", padding=4)
        grp_kl.pack(fill=tk.X, pady=(0, 5))
        self.lbl_ket_luan = tk.Label(
            grp_kl,
            textvariable=self.var_ket_luan,
            justify=tk.LEFT,
            anchor=tk.NW,
            background="#F3F4F6",
            foreground="#1F2937",
            relief=tk.FLAT,
            padx=6,
            pady=5,
            wraplength=355,
            font=("TkDefaultFont", 8),
        )
        self.lbl_ket_luan.pack(fill=tk.X)
        self._add_tooltip(self.lbl_ket_luan, "Tóm tắt ĐẠT / KHÔNG ĐẠT cùng lý do cụ thể và cách sửa nếu có lỗi.")

        # Khung Nâng cao (thu gọn mặc định)
        grp_adv = ttk.Frame(left)
        grp_adv.pack(fill=tk.X, pady=(0, 5))
        self.btn_toggle_adv = ttk.Button(
            grp_adv,
            text="▶ Nâng cao (thông số kỹ thuật)",
            command=self.toggle_nang_cao,
        )
        self.btn_toggle_adv.pack(fill=tk.X)
        self._add_tooltip(
            self.btn_toggle_adv,
            "Mở/đóng các thông số kỹ thuật: bước d1, V/A max, bộ lập lịch, bù trước, tâm/mặt giấy, phiên bản xử lý ảnh (thu gọn mặc định).",
        )

        self.frm_adv_body = ttk.LabelFrame(grp_adv, text="Thông số kỹ thuật (mặc định v461 + V42.5)", padding=6)
        # Không pack frm_adv_body lúc khởi tạo -> thu gọn mặc định

        ttk.Label(self.frm_adv_body, text="Nguồn động học:").grid(row=0, column=0, sticky=tk.W, pady=1)
        self.cmb_nguon_datn = ttk.Combobox(
            self.frm_adv_body,
            textvariable=self.var_nguon_datn,
            values=(self.NGUON_V461_LABEL,),   # C33: chi con v461 (robot that)
            state="readonly",
            width=26,
        )
        self.cmb_nguon_datn.grid(row=0, column=1, sticky=tk.EW, padx=(6, 0), pady=1)
        self.cmb_nguon_datn.bind("<<ComboboxSelected>>", lambda _e: self._on_nguon_datn_changed())
        self._add_tooltip(
            self.cmb_nguon_datn,
            "Thông số động học & giới hạn v461 (robot thật): a2=330, d1=134, d4=373, d6=258 mm, q2 30..130°, 4000 xung/vòng, PVT Q46.",
        )

        ttk.Label(self.frm_adv_body, text="Xử lý ảnh:").grid(row=1, column=0, sticky=tk.W, pady=1)
        self.cmb_xla_version = ttk.Combobox(
            self.frm_adv_body,
            textvariable=self.var_xla_version,
            values=(self.XLA_V425_LABEL,),   # C33: chi con V42.5
            state="readonly",
            width=26,
        )
        self.cmb_xla_version.grid(row=1, column=1, sticky=tk.EW, padx=(6, 0), pady=1)
        self.cmb_xla_version.bind("<<ComboboxSelected>>", lambda _e: self._on_xla_version_changed())
        self._add_tooltip(
            self.cmb_xla_version,
            "Xử lý ảnh V42.5 (đạt C6 34/34) — bản duy nhất.",
        )

        adv_num_fields = [
            ("giay_x", "Tâm giấy X (mm):", self.var_giay_x, "Tọa độ X tâm giấy trên hệ robot (mm). Trống = 400 mm. Hợp lệ: 150..650 mm."),
            ("giay_y", "Tâm giấy Y (mm):", self.var_giay_y, "Tọa độ Y tâm giấy trên hệ robot (mm). Trống = 0 mm. Hợp lệ: -350..350 mm."),
            ("giay_z", "Mặt giấy Z (mm):", self.var_giay_z, "Độ cao mặt giấy Z (mm). Trống = 0 mm theo chuẩn v461. Hợp lệ: -150..250 mm."),
            ("spacing", "Bước d1 (mm):", self.var_spacing, "Khoảng cách lấy mẫu d1 cho lập lịch (mm). Mặc định: 2,0 mm. Hợp lệ: 0,5..20,0 mm."),
            ("vmax_rps", "V max (vòng/s):", self.var_vmax_rps, f"Vận tốc tối đa trục tham chiếu (vòng/s). v461 mặc định theo NEMA23 45V (tối đa J3={CAP_VMAX_RPS:g} rps, mỗi trục vẫn tự kẹp theo bảng an toàn riêng)."),
            ("amax_rps2", "A max (vòng/s²):", self.var_amax_rps2, f"Gia tốc tối đa trục tham chiếu (vòng/s²). v461 mặc định theo NEMA23 45V (tối đa J3/J4={CAP_AMAX_RPS2:g} rps²; chế độ MOVE tự kẹp 5 rps² = 20k step/s²)."),
        ]
        for idx_f, (key, text, var, tip) in enumerate(adv_num_fields, start=2):
            lbl = ttk.Label(self.frm_adv_body, text=text)
            lbl.grid(row=idx_f, column=0, sticky=tk.W, pady=1)
            ent = ttk.Entry(self.frm_adv_body, textvariable=var, width=16, style="Normal.TEntry")
            ent.grid(row=idx_f, column=1, sticky=tk.EW, padx=(6, 0), pady=1)
            if key in ("vmax_rps", "amax_rps2"):
                ent.bind("<KeyRelease>", lambda _e: (self._update_limits_hint(), self._on_input_changed()))
            else:
                ent.bind("<KeyRelease>", lambda _e: self._on_input_changed())
            ent.bind("<FocusOut>", lambda _e: self._on_input_changed())
            self._input_entries[key] = ent
            self._add_tooltip(lbl, tip)
            self._add_tooltip(ent, tip)

        ttk.Label(self.frm_adv_body, textvariable=self.var_limits_hint, foreground="#1F4E79", wraplength=330).grid(
            row=8, column=0, columnspan=2, sticky=tk.W, pady=(2, 2)
        )
        ttk.Label(
            self.frm_adv_body,
            textvariable=self.var_dh_summary,
            foreground="#444444",
            font=("TkDefaultFont", 8),
            wraplength=330,
        ).grid(row=9, column=0, columnspan=2, sticky=tk.W)

        preset_row = ttk.Frame(self.frm_adv_body)
        preset_row.grid(row=10, column=0, columnspan=2, sticky=tk.EW, pady=(3, 2))
        b_fw = ttk.Button(preset_row, text="An toàn NEMA23 45V", command=self._apply_nguon_default_limits)
        b_fw.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3))
        self._add_tooltip(b_fw, "Đặt giới hạn an toàn NEMA23 45V theo nguon_v461 (V=4.5..13.9 vòng/s, A=4..30 vòng/s² @ 4000 xung/vòng) cho PVT Q46.")
        b_mv = ttk.Button(preset_row, text="Trần MOVE (12.5/5)", command=lambda: self._apply_limit_preset(12.5, 5.0))
        b_mv.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3))
        self._add_tooltip(b_mv, "Đặt V=12.5 vòng/s (50 000 step/s), A=5 vòng/s² (20 000 step/s²) — đúng trần firmware lệnh MOVE tại 4000 xung/vòng.")
        b_gd = ttk.Button(preset_row, text="Nhẹ (4.5/4)", command=lambda: self._apply_limit_preset(4.5, 4.0))
        b_gd.pack(side=tk.LEFT, fill=tk.X, expand=True)
        self._add_tooltip(b_gd, "Đặt mức đồng đều tối thiểu an toàn cho cả 6 khớp (V=4.5 vòng/s, A=4.0 vòng/s²).")

        ttk.Label(self.frm_adv_body, text="Bộ lập lịch:").grid(row=11, column=0, sticky=tk.W, pady=2)
        self.cmb_plan_mode = ttk.Combobox(
            self.frm_adv_body,
            textvariable=self.var_plan_mode,
            values=(self.PLAN_SMOOTH_LABEL, self.PLAN_FAST_LABEL) if dang_dung_nguon_mo() else (
                self.PLAN_FAST_LABEL,
                self.PLAN_SMOOTH_LABEL,
                self.PLAN_MOVE_SAFE_LABEL,
                self.PLAN_FIT_LABEL,
                self.PLAN_EXCEL_LABEL,
                self.PLAN_TOPP_LABEL,
            ),
            state="readonly",
            width=26,
        )
        self.cmb_plan_mode.grid(row=11, column=1, sticky=tk.EW, padx=(6, 0), pady=2)
        self._add_tooltip(
            self.cmb_plan_mode,
            "Chọn bộ lập lịch: mặc định 'Êm, chống giật' (đổi gia tốc từ từ, ≤ 15 vòng/s²); 'Viết nhanh nhất' viết nhanh hơn ~1,6 lần nhưng dễ giật; 'MOVE an toàn (50 kHz / 20k step/s²)'; hoặc fit_timing/excel_cycle.",
        )

        self.chk_excel_lap_lich = ttk.Checkbutton(
            self.frm_adv_body,
            text="Xuất cột t Excel theo bộ lập lịch đang chọn",
            variable=self.var_excel_theo_lap_lich,
        )
        self.chk_excel_lap_lich.grid(row=13, column=0, columnspan=2, sticky=tk.W, pady=(2, 0))
        self.chk_excel_tgt = ttk.Checkbutton(
            self.frm_adv_body,
            text="Xuất Excel theo thời gian thực 10 ms (tư thế đầu bút, có sheet KHOP)",
            variable=self.var_excel_thoi_gian_thuc,
        )
        self.chk_excel_tgt.grid(row=14, column=0, columnspan=2, sticky=tk.W, pady=(2, 0))
        self._add_tooltip(
            self.chk_excel_tgt,
            "Mỗi dòng 10 ms = FK v461 của khớp nội suy (như firmware MOVE): x y z = ngòi bút, rx ry rz = roll/pitch/yaw khâu cuối. "
            "Kiểm IK→FK trùng tư thế, trục bút +Z6 hướng xuống, ấn bút ≤ 8 mm trước khi ghi.",
        )
        self._add_tooltip(
            self.chk_excel_lap_lich,
            "Khi bật, cột thời gian t (cột 7) trong file .xlsx sẽ lấy đúng thời gian chạy thực tế của bộ lập lịch đang chọn; tắt để giữ cột t gốc.",
        )
        self.frm_adv_body.columnconfigure(1, weight=1)

        grp_info = ttk.LabelFrame(left, text="Thông tin quỹ đạo & tách thời gian", padding=5)
        grp_info.pack(fill=tk.BOTH, expand=True)
        self.txt_ghep_info = scrolledtext.ScrolledText(grp_info, height=9, width=42, wrap=tk.WORD, font=("Consolas", 8))
        self.txt_ghep_info.tag_configure("warn_red", foreground="#B91C1C", font=("Consolas", 8, "bold"))
        self.txt_ghep_info.pack(fill=tk.BOTH, expand=True)

        # Cột phải: đường chữ + RPY theo cung + bảng B1/B3x
        right = ttk.Frame(body)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        bar_view = ttk.Frame(right)
        bar_view.pack(fill=tk.X, pady=(0, 3))
        ttk.Label(bar_view, text="Hệ tọa độ vẽ:", font=("TkDefaultFont", 9, "bold")).pack(side=tk.LEFT)
        rb_read = ttk.Radiobutton(
            bar_view,
            text="Hướng đọc trên giấy (chuẩn)",
            value="reading",
            variable=self.var_view_frame,
            command=self._draw_ghep_chu_plot,
        )
        rb_read.pack(side=tk.LEFT, padx=(8, 4))
        self._add_tooltip(rb_read, "Hiển thị chữ đúng chiều đọc trên trang giấy kèm lưới ô li 0,5u.")
        rb_rob = ttk.Radiobutton(
            bar_view,
            text="Hệ robot (X, Y)",
            value="robot",
            variable=self.var_view_frame,
            command=self._draw_ghep_chu_plot,
        )
        rb_rob.pack(side=tk.LEFT, padx=4)
        self._add_tooltip(rb_rob, "Hiển thị tọa độ XY thô trong hệ quy chiếu robot.")

        ver_init = self._selected_xla_version()
        self.grp_b1_b3x = ttk.LabelFrame(
            right,
            text=f"Kiểm toán độ chính xác {ver_init} (B1 spline vs tham chiếu & B3x góc bút vs đã xử lý)",
            padding=4,
        )
        self.grp_b1_b3x.pack(side=tk.BOTTOM, fill=tk.X, pady=(4, 0))
        b_cols = ("b1_xy", "b1_z", "b1_ax", "b3x_p95", "b3x_max", "goc_sua", "target")
        self.tree_b1_b3x = ttk.Treeview(self.grp_b1_b3x, columns=b_cols, show="headings", height=1)
        for c, h, w in [
            ("b1_xy", "B1 xy p95/max (mm)", 145),
            ("b1_z", "B1 z p95/max (mm)", 140),
            ("b1_ax", "B1 trục p95/max (°)", 145),
            ("b3x_p95", "B3x p95 (°)", 90),
            ("b3x_max", "B3x max (°)", 90),
            ("goc_sua", "Góc sửa so với video TB/max (°)", 200),
            ("target", "Đạt C6/V31", 145),
        ]:
            self.tree_b1_b3x.heading(c, text=h)
            self.tree_b1_b3x.column(c, width=w, anchor=tk.CENTER)
        self.tree_b1_b3x.pack(fill=tk.X)
        self._add_tooltip(self.tree_b1_b3x, "B3x: góc bút trên đường robot so với góc của chuỗi chữ. Góc sửa: phần góc bút đã chỉnh khỏi góc đo trong video để bút không xoay tại chỗ.")

        plot_box = ttk.LabelFrame(right, text="Đường ĐÃ XỬ LÝ dày + đường robot + nút d1 + RPY theo cung", padding=4)
        plot_box.pack(fill=tk.BOTH, expand=True)
        self.fig_ghep = Figure(figsize=(8.6, 6.2), dpi=96)
        gs = self.fig_ghep.add_gridspec(2, 3, height_ratios=[2.15, 1.0], hspace=0.38, wspace=0.28)
        self.ax_ghep_path = self.fig_ghep.add_subplot(gs[0, :])
        self.ax_ghep_roll = self.fig_ghep.add_subplot(gs[1, 0])
        self.ax_ghep_pitch = self.fig_ghep.add_subplot(gs[1, 1])
        self.ax_ghep_yaw = self.fig_ghep.add_subplot(gs[1, 2])
        self.canvas_ghep = FigureCanvasTkAgg(self.fig_ghep, master=plot_box)
        self.canvas_ghep.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self._draw_ghep_chu_plot()

    def _on_xla_version_changed(self) -> None:
        ver = self._selected_xla_version()
        self.grp_b1_b3x.configure(
            text=f"Kiểm toán độ chính xác {ver} (B1 spline vs tham chiếu & B3x góc bút vs đã xử lý)"
        )

    def _on_nguon_datn_changed(self) -> None:
        spec = self._spec_nguon_hien_tai()
        if not self.ctl.connected:
            self.ctl = DieuKhienSTM32(gia_lap=bool(self.var_gia_lap.get()), nguon_datn=spec.nguon)
        if hasattr(self, "cmb_baud"):
            self.cmb_baud["values"] = spec.baudrate_choices
        self.var_baud.set(str(spec.default_baudrate))
        v_def = max(spec.safe_motor_rps)
        a_def = max(spec.safe_motor_accel_rps2)
        self.var_vmax_rps.set(f"{v_def:g}")
        self.var_amax_rps2.set(f"{a_def:g}")
        self.var_dh_summary.set(
            f"Nguồn: {spec.nguon} | a2={spec.a_mm[1]:g}, d1={spec.d_mm[0]:g}, d4={spec.d_mm[3]:g}, d6={spec.d_mm[5]:g} mm | q2=[{spec.q_min_deg[1]:g}, {spec.q_max_deg[1]:g}]° | {spec.pulses_per_rev:g} ppr | QUEUE={spec.queue_cap}"
        )
        if hasattr(self, "lbl_ctrl_uart_info"):
            self.lbl_ctrl_uart_info.configure(
                text=f"Khung UART: {SERIAL_FORMAT} | Nguồn: {spec.nguon} ({spec.pulses_per_rev:g} ppr, QUEUE={spec.queue_cap})"
            )
        self.quy_dao = None
        self.hien_thi = None
        self.ke_hoach = None
        self._set_step_status(2, "idle")
        self._set_step_status(3, "idle")
        self._set_step_status(4, "idle")
        self._update_limits_hint()
        self.kiem_tra_dau_vao(cap_nhat_ket_luan=False)
        self._draw_ghep_chu_plot()
        self._update_ghep_info_box()
        self._refresh_status_views()

    def _apply_nguon_default_limits(self) -> None:
        spec = self._spec_nguon_hien_tai()
        self._apply_limit_preset(max(spec.safe_motor_rps), max(spec.safe_motor_accel_rps2))

    def _on_input_changed(self) -> None:
        self.kiem_tra_dau_vao(cap_nhat_ket_luan=False)

    def kiem_tra_dau_vao(self, *, cap_nhat_ket_luan: bool = True) -> Tuple[bool, Dict[str, Any], List[str]]:
        """Kiểm toàn bộ ô nhập Tab 1; tô đỏ các ô sai và trả thông báo tiếng Việt thân thiện."""
        errors: Dict[str, str] = {}
        remedies: List[str] = []
        vals: Dict[str, Any] = {}

        # 1) Chuỗi ký tự
        chuoi = self.var_chuoi.get().strip()
        if not chuoi:
            errors["chuoi"] = "Chưa nhập chuỗi ký tự."
            remedies.append("Nhập ít nhất 1 chữ cái tiếng Việt vào ô 'Chuỗi ký tự' (ví dụ: HOA).")
        else:
            try:
                nhom = set((doc_cau_hinh_ti_le_chu_viet().get("nhom_ky_tu") or {}).keys())
                bad_chars: List[str] = []
                for ch in chuoi:
                    if ch in (" ", "\n", "\t", "\r"):
                        continue
                    info = phan_tich_ky_tu_viet(ch)
                    b_tok = info.get("base_tok", "")
                    if b_tok not in nhom:
                        if ch not in bad_chars:
                            bad_chars.append(ch)
                if bad_chars:
                    errors["chuoi"] = f"Ký tự chưa hỗ trợ: {', '.join(repr(c) for c in bad_chars[:5])}."
                    remedies.append("Chỉ dùng chữ cái tiếng Việt A..Y (kèm dấu tiếng Việt) và dấu cách.")
            except Exception as exc:
                errors["chuoi"] = f"Không kiểm được cấu hình ký tự ({exc})."
                remedies.append("Kiểm tra file configs/ti_le_chu_viet.json.")
        vals["chuoi"] = chuoi

        def _chk_num(
            key: str,
            label: str,
            var: tk.StringVar,
            default: Optional[float],
            lo: float,
            hi: float,
            *,
            strict_lo: bool = False,
            unit: str = "",
            fix_hint: str = "",
        ) -> Optional[float]:
            try:
                num = _parse_float(var.get(), label, default)
            except ValueError as exc:
                errors[key] = str(exc)
                remedies.append(fix_hint or f"Nhập số hợp lệ cho '{label}' trong khoảng [{lo:g}, {hi:g}] {unit}.".strip())
                return None
            if num is None:
                return None
            bad = (num <= lo) if strict_lo else (num < lo)
            if bad or num > hi:
                op = ">" if strict_lo else ">="
                errors[key] = f"{label}={num:g} {unit} ngoài khoảng ({op} {lo:g} và <= {hi:g}).".strip()
                remedies.append(fix_hint or f"Đặt '{label}' trong khoảng ({lo:g}..{hi:g} {unit}).".strip())
                return None
            return float(num)

        vals["co_chu_mm"] = _chk_num(
            "co_chu", "Chiều cao chữ (a/o)", self.var_co_chu, 40.0, 10.0, 120.0, unit="mm",
            fix_hint="Đặt 'Chiều cao chữ (a/o)' từ 10 đến 120 mm (khuyến nghị 30..60 mm).",
        )
        vals["he_so_rong"] = _chk_num(
            "he_so_rong", "Chiều rộng chữ", self.var_he_so_rong, 1.0, 0.4, 2.0,
            fix_hint="Để trống (=1,0) hoặc đặt 'Chiều rộng chữ' từ 0,4 đến 2,0.",
        )
        vals["kc_chu"] = _chk_num("kc_chu", "Khoảng cách chữ", self.var_kc_chu, None, 0.0, 200.0, unit="mm")
        vals["kc_tu"] = _chk_num("kc_tu", "Khoảng cách từ", self.var_kc_tu, None, 0.0, 300.0, unit="mm")
        vals["kc_dong"] = _chk_num("kc_dong", "Khoảng cách dòng", self.var_kc_dong, None, 10.0, 500.0, unit="mm")
        vals["giay_x"] = _chk_num("giay_x", "Tâm giấy X", self.var_giay_x, None, 150.0, 650.0, unit="mm")
        vals["giay_y"] = _chk_num("giay_y", "Tâm giấy Y", self.var_giay_y, None, -350.0, 350.0, unit="mm")
        vals["giay_z"] = _chk_num("giay_z", "Mặt giấy Z", self.var_giay_z, None, -150.0, 250.0, unit="mm")
        vals["spacing"] = _chk_num("spacing", "Bước d1", self.var_spacing, DEFAULT_SPACING_MM, 0.5, 20.0, unit="mm")
        spec = self._spec_nguon_hien_tai()
        v_cap_ng = float(max(spec.safe_motor_rps))
        a_cap_ng = float(max(spec.safe_motor_accel_rps2))
        v_def_ng = v_cap_ng if spec.nguon == "v461" else float(DEFAULT_VMAX_RPS)
        a_def_ng = a_cap_ng if spec.nguon == "v461" else float(DEFAULT_AMAX_RPS2)
        vals["vmax_rps"] = _chk_num(
            "vmax_rps", "V max", self.var_vmax_rps, v_def_ng, 0.0, v_cap_ng, strict_lo=True, unit="vòng/s",
            fix_hint=f"Đặt V max trong (0..{v_cap_ng:g}] vòng/s (hoặc mở Nâng cao bấm 'An toàn NEMA23 45V').",
        )
        vals["amax_rps2"] = _chk_num(
            "amax_rps2", "A max", self.var_amax_rps2, a_def_ng, 0.0, a_cap_ng, strict_lo=True, unit="vòng/s²",
            fix_hint=f"Đặt A max trong (0..{a_cap_ng:g}] vòng/s² (hoặc mở Nâng cao bấm 'An toàn NEMA23 45V').",
        )

        self.input_errors = dict(errors)
        for key, ent in self._input_entries.items():
            try:
                ent.configure(style="Invalid.TEntry" if key in errors else "Normal.TEntry")
            except tk.TclError:
                pass

        ok = len(errors) == 0
        self._set_step_status(1, "ok" if ok else "fail")
        if (not ok) and cap_nhat_ket_luan:
            reasons = " | ".join(errors.values())
            tips = " ".join(remedies[:2])
            self._set_ket_luan("fail", f"KHÔNG ĐẠT (Bước 1 — Đầu vào): {reasons}\nCách sửa: {tips}")
        return ok, vals, remedies

    def _apply_limit_preset(self, v_rps: float, a_rps2: float) -> None:
        self.var_vmax_rps.set(f"{v_rps:g}")
        self.var_amax_rps2.set(f"{a_rps2:g}")
        self._update_limits_hint()

    def _update_limits_hint(self) -> None:
        try:
            spec = self._spec_nguon_hien_tai()
            v_cap_ng = float(max(spec.safe_motor_rps))
            a_cap_ng = float(max(spec.safe_motor_accel_rps2))
            ppr = float(spec.pulses_per_rev)
            v_rps = float(_parse_float(self.var_vmax_rps.get(), "V max", v_cap_ng) or v_cap_ng)
            a_rps2 = float(_parse_float(self.var_amax_rps2.get(), "A max", a_cap_ng) or a_cap_ng)
            r_step = int(round(v_rps * ppr))
            a_step = int(round(a_rps2 * ppr))
            over = []
            if v_rps > v_cap_ng + 1e-6:
                over.append(f"V>{v_cap_ng:g}")
            if a_rps2 > a_cap_ng + 1e-6:
                over.append(f"A>{a_cap_ng:g}")
            warn_s = f" [VƯỢT GIỚI HẠN AN TOÀN: {', '.join(over)}]" if over else ""
            if spec.nguon == "v461":
                self.var_limits_hint.set(
                    f"Quy đổi ({ppr:g} step/vòng): V={r_step} step/s, A={a_step} step/s² | NEMA23 45V J1..J6 V=(4.5..13.9), A=(4..30) | MOVE kẹp 50k/20k{warn_s}"
                )
            else:
                self.var_limits_hint.set(
                    f"Quy đổi ({ppr:g} step/vòng): V={r_step} step/s (≤{spec.move_fw_step_limit_hz}), A={a_step} step/s² (≤{spec.move_fw_accel_limit_hz_s}){warn_s}"
                )
        except ValueError as exc:
            self.var_limits_hint.set(str(exc))

    def _draw_ghep_chu_plot(self) -> None:
        ax = self.ax_ghep_path
        ax_r, ax_p, ax_y = self.ax_ghep_roll, self.ax_ghep_pitch, self.ax_ghep_yaw
        for a in (ax, ax_r, ax_p, ax_y):
            a.clear()
            a.grid(True, linestyle=":", alpha=0.5)

        mode_view = self.var_view_frame.get()
        is_reading = mode_view == "reading"

        if self.quy_dao is None:
            ax.set_title("Mô phỏng đường chữ (Chưa có quỹ đạo)")
            ax_r.set_title("Rx Roll (°)")
            ax_p.set_title("Ry Pitch (°)")
            ax_y.set_title("Rz Yaw (°)")
            self.fig_ghep.subplots_adjust(left=0.07, right=0.82, top=0.93, bottom=0.09, hspace=0.42, wspace=0.26)
            self.canvas_ghep.draw()
            return

        ht = self.hien_thi or {}
        t_rp = ht.get("T_robot_paper")
        ptd = ht.get("processed_true_dense")
        bt_ref = ht.get("but_xuong_ref")
        width_ref = ht.get("width_mm_ref")
        robot_xyz = ht.get("robot_curve_xyz")
        adj_nodes = ht.get("adj_mask_nodes")

        def _tx(pts_xyz: np.ndarray) -> np.ndarray:
            if is_reading:
                return chuyen_sang_huong_doc(pts_xyz, t_rp)
            return np.asarray(pts_xyz[:, :3], dtype=np.float64)

        # 1) Bề rộng nét mực mô phỏng + đường ĐÃ XỬ LÝ dày (k=1.0)
        if ptd is not None and len(ptd) >= 2 and bt_ref is not None:
            p_ref = _tx(ptd[:, :3])
            on_seg = bt_ref[:-1] & bt_ref[1:]
            if np.any(on_seg):
                segs = np.stack([p_ref[:-1, :2][on_seg], p_ref[1:, :2][on_seg]], axis=1)
                if width_ref is not None and len(width_ref) == len(ptd):
                    w_seg = 0.5 * (width_ref[:-1][on_seg] + width_ref[1:][on_seg])
                    lw_ink = np.clip(w_seg * 1.4, 2.5, 16.0)
                    lc_ink = LineCollection(segs, colors="#9FC5E8", linewidths=lw_ink, alpha=0.45, zorder=1)
                    ax.add_collection(lc_ink)
                lc_ref = LineCollection(segs, colors="#0B5394", linewidths=2.1, alpha=0.95, zorder=2)
                ax.add_collection(lc_ref)
                # Dummy line cho legend của LineCollection
                ax.plot([], [], color="#9FC5E8", linewidth=6.0, alpha=0.5, label="Bề rộng mực mô phỏng")
                ax.plot([], [], color="#0B5394", linewidth=2.1, label="Đã xử lý dày (k=1,0)")

        # 2) Đường robot (spline v2_1 + FK)
        if robot_xyz is not None and len(robot_xyz) >= 2:
            r_xy = _tx(robot_xyz)
            ax.plot(r_xy[:, 0], r_xy[:, 1], color="#CC4125", linewidth=1.05, alpha=0.88, zorder=3, label="Đường đầu bút robot")

        # 3) Nút d1 xuất & nhấc bút + tô nút chỉnh 2a/2c
        n_xy = _tx(self.quy_dao.xyz_mm)
        pd_n = np.asarray(self.quy_dao.but_xuong, dtype=bool)
        if adj_nodes is None or len(adj_nodes) != len(n_xy):
            adj_nodes = np.zeros(len(n_xy), dtype=bool)
        else:
            adj_nodes = np.asarray(adj_nodes, dtype=bool)

        # Vẽ đường nhấc bút mảnh nét đứt giữa các nút khi bút lên
        n_pts = len(n_xy)
        idx = 0
        lbl_air = False
        while idx < n_pts:
            st = bool(pd_n[idx])
            j = idx + 1
            while j < n_pts and bool(pd_n[j]) == st:
                j += 1
            if not st:
                s0 = max(0, idx - 1)
                e0 = min(n_pts, j + 1)
                if e0 - s0 >= 2:
                    ax.plot(
                        n_xy[s0:e0, 0],
                        n_xy[s0:e0, 1],
                        color="#E69138",
                        linewidth=0.85,
                        linestyle="--",
                        alpha=0.75,
                        zorder=2,
                        label="Nhấc bút" if not lbl_air else None,
                    )
                    lbl_air = True
            idx = j

        unt_mask = pd_n & (~adj_nodes)
        if np.any(unt_mask):
            ax.scatter(n_xy[unt_mask, 0], n_xy[unt_mask, 1], s=11, color="#3C78D8", zorder=4, label="Nút d1")
        if np.any(adj_nodes):
            ax.scatter(
                n_xy[adj_nodes, 0],
                n_xy[adj_nodes, 1],
                s=44,
                color="#FF2D2D",
                edgecolors="black",
                linewidths=0.7,
                zorder=5,
                label=f"Nút chỉnh 2a/2c ({int(adj_nodes.sum())})",
            )

        ax.scatter([n_xy[0, 0]], [n_xy[0, 1]], color="#38761D", s=45, zorder=6, label="Đầu")
        ax.scatter([n_xy[-1, 0]], [n_xy[-1, 1]], color="#990000", marker="x", s=50, zorder=6, label="Cuối")

        # Vẽ lưới ô li 0,5u (khi bật chế độ tỉ lệ chữ Việt QĐ 31/2002)
        tl_meta = (self.quy_dao.meta or {}).get("ti_le_chu_viet") or {}
        if is_reading and tl_meta.get("bat"):
            u_mm = float(tl_meta.get("u_mm", 40.0))
            o_li = float(tl_meta.get("o_li_mm", 0.5 * u_mm))
            blk = tl_meta.get("block_box_read_mm") or [
                float(n_xy[:, 0].min()),
                float(n_xy[:, 1].min()),
                float(n_xy[:, 0].max()),
                float(n_xy[:, 1].max()),
            ]
            bx0, by0, bx1, by1 = float(blk[0]), float(blk[1]), float(blk[2]), float(blk[3])
            baselines_r = [float(y) for y in (tl_meta.get("baselines_read_y_mm") or [])]
            has_descender = any(
                float(r.get("muc_tieu_y_bot_u", r.get("y_bot_u", 0.0))) < -1e-6
                for r in (tl_meta.get("char_records") or [])
            ) or (len(baselines_r) > 0 and by1 > max(baselines_r) + 0.15 * u_mm)

            x_pad_l = max(0.35 * u_mm, 8.0)
            x_pad_r = max(0.95 * u_mm, 24.0)
            x_lo = bx0 - x_pad_l
            x_hi = bx1 + x_pad_r
            x_lbl = bx1 + max(0.15 * u_mm, 4.0)

            # Lưới đứng cách đều 1 ô li (0,5u) ôm gọn theo khung chữ
            if o_li > 1e-6:
                gx = np.arange(math.floor(x_lo / o_li) * o_li, x_hi + 0.25 * o_li, o_li)
                for xv in gx:
                    if x_lo - 1e-6 <= xv <= x_hi + 1e-6:
                        ax.axvline(float(xv), color="#CBD5E1", linewidth=0.6, alpha=0.72, zorder=0)

            h_cao_u = float(tl_meta.get("he_so_chu_cao_u", 2.5))
            duong_u_raw = list(tl_meta.get("cac_duong_luoi_u") or [-1.5, -1.0, 0.0, 1.0, 1.25, 1.5, 2.0, 2.5])
            duong_u = sorted(set(duong_u_raw + [-0.5, 0.5]))
            if not has_descender:
                duong_u = [lv for lv in duong_u if float(lv) >= -0.5 - 1e-6]
            lbl_moc = {round(1.0 - h_cao_u, 4), -1.0, 0.0, 1.0, 1.25, 1.5, 2.0, round(h_cao_u, 4)}
            for b_idx, y_base in enumerate(baselines_r):
                for lv in duong_u:
                    lv_f = float(lv)
                    y_lv = float(y_base) - lv_f * u_mm
                    is_base = abs(lv_f) < 1e-9
                    is_1u = abs(lv_f - 1.0) < 1e-9
                    is_25u = abs(lv_f - h_cao_u) < 1e-6
                    is_half_grid = abs((lv_f / 0.5) - round(lv_f / 0.5)) < 1e-6
                    if is_base:
                        col_l, lw_l, ls_l, alp = "#1D4ED8", 1.65, "-", 0.92
                    elif is_1u:
                        col_l, lw_l, ls_l, alp = "#2563EB", 1.20, "-", 0.88
                    elif is_25u:
                        col_l, lw_l, ls_l, alp = "#059669", 1.20, "-", 0.88
                    elif is_half_grid:
                        col_l, lw_l, ls_l, alp = "#93C5FD", 0.72, "-", 0.78
                    else:
                        col_l, lw_l, ls_l, alp = "#D97706", 0.80, "--", 0.85
                    ax.axhline(y_lv, color=col_l, linewidth=lw_l, linestyle=ls_l, alpha=alp, zorder=0)
                    if b_idx == 0 and any(abs(lv_f - m) < 1e-6 for m in lbl_moc):
                        lbl_lv = "0 (chân)" if is_base else f"{lv_f:g}u"
                        fw_l = "bold" if (is_base or is_1u or is_25u) else "normal"
                        ax.text(x_lbl, y_lv, f" {lbl_lv}", fontsize=6.8, fontweight=fw_l, color=col_l, va="center", ha="left")

            y_top_lim = min(by0, (min(baselines_r) - h_cao_u * u_mm) if baselines_r else by0) - 0.25 * u_mm
            if has_descender:
                y_bot_lim = max(by1, (max(baselines_r) + (h_cao_u - 1.0) * u_mm) if baselines_r else by1) + 0.25 * u_mm
            else:
                y_bot_lim = max(by1, max(baselines_r) if baselines_r else by1) + 0.45 * u_mm

            # Khung vùng viết khi chọn khổ giấy A4/A3
            kg_cur = str(tl_meta.get("kho_giay") or "FREE").upper()
            vung_viet = tl_meta.get("vung_viet_mm")
            if kg_cur in ("A4", "A3") and isinstance(vung_viet, (list, tuple)) and len(vung_viet) == 2:
                vw, vh = float(vung_viet[0]), float(vung_viet[1])
                vua_g = bool(tl_meta.get("vua_giay", True))
                box_col = "#16A34A" if vua_g else "#DC2626"
                rect = Rectangle(
                    (-0.5 * vw, -0.5 * vh),
                    vw,
                    vh,
                    fill=False,
                    edgecolor=box_col,
                    linewidth=1.25,
                    linestyle="--",
                    zorder=1,
                    label=f"Vùng viết {kg_cur} ({vw:.0f}×{vh:.0f}mm)",
                )
                ax.add_patch(rect)

            ax.set_aspect("equal", adjustable="box")
            ax.set_xlim(x_lo, x_hi)
            ax.set_ylim(y_bot_lim, y_top_lim)
        else:
            x0_r, x1_r = float(n_xy[:, 0].min()), float(n_xy[:, 0].max())
            y0_r, y1_r = float(n_xy[:, 1].min()), float(n_xy[:, 1].max())
            pad_x = max(0.10 * max(x1_r - x0_r, 1.0), 10.0)
            pad_y = max(0.10 * max(y1_r - y0_r, 1.0), 10.0)
            ax.set_aspect("equal", adjustable="box")
            ax.set_xlim(x0_r - pad_x, x1_r + pad_x)
            if is_reading:
                ax.set_ylim(y1_r + pad_y, y0_r - pad_y)
            else:
                ax.set_ylim(y0_r - pad_y, y1_r + pad_y)

        if is_reading:
            ax.set_xlabel("X đọc trên giấy (mm)", fontsize=8)
            ax.set_ylabel("Y trên giấy (mm)", fontsize=8)
            chuoi_tit = self.quy_dao.meta.get("chuoi", "")
            if tl_meta.get("bat"):
                ax.set_title(
                    f"Chữ '{chuoi_tit}' — Tỉ lệ QĐ 31/2002 (1u={float(tl_meta.get('u_mm', 40.0)):g}mm, ô li={float(tl_meta.get('o_li_mm', 20.0)):g}mm)",
                    fontsize=9.5,
                )
            else:
                ax.set_title(f"Chữ '{chuoi_tit}' — Hướng đọc trên giấy (đã xử lý dày vs robot vs nút d1)", fontsize=9.5)
        else:
            ax.set_xlabel("X robot (mm)", fontsize=8)
            ax.set_ylabel("Y robot (mm)", fontsize=8)
            ax.set_title(f"Chữ '{self.quy_dao.meta.get('chuoi', '')}' — Hệ tọa độ robot", fontsize=9.5)
        ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1.0), fontsize=7.5, borderaxespad=0.0)

        # 4) Đồ thị Roll / Pitch / Yaw theo cung s (mm): đã xử lý vs xuất + tô nút chỉnh 2a/2c
        s_ref = ht.get("s_ref_mm")
        s_nodes = ht.get("s_nodes_mm")
        ord_ref = np.argsort(s_ref) if s_ref is not None and len(s_ref) == len(ptd) else None
        rpy_labels = [("Roll Rx (°)", 0, ax_r), ("Pitch Ry (°)", 1, ax_p), ("Yaw Rz (°)", 2, ax_y)]
        for title_r, col_i, axis_r in rpy_labels:
            axis_r.set_title(title_r, fontsize=8.5)
            axis_r.set_xlabel("Cung s (mm)", fontsize=7.5)
            if ptd is not None and s_ref is not None and ord_ref is not None and bt_ref is not None:
                m_ref = bt_ref
                axis_r.plot(
                    s_ref[m_ref],
                    ptd[m_ref, 3 + col_i],
                    color="#0B5394",
                    linewidth=1.3,
                    label="Đã xử lý" if col_i == 0 else None,
                )
            if s_nodes is not None and len(s_nodes) == len(self.quy_dao.rpy_deg):
                # Chỉ nối nét các điểm bút xuống theo thứ tự điểm để không vạch đường chéo khi nhảy cung
                axis_r.scatter(
                    s_nodes[pd_n],
                    self.quy_dao.rpy_deg[pd_n, col_i],
                    color="#E69138",
                    s=12,
                    alpha=0.9,
                    zorder=3,
                    label="Xuất (nút d1)" if col_i == 0 else None,
                )
                if np.any(adj_nodes):
                    axis_r.scatter(
                        s_nodes[adj_nodes],
                        self.quy_dao.rpy_deg[adj_nodes, col_i],
                        color="#FF2D2D",
                        edgecolors="black",
                        s=30,
                        zorder=5,
                        label="Nút chỉnh 2a/2c" if col_i == 0 else None,
                    )
            axis_r.tick_params(labelsize=7.5)
        ax_r.legend(loc="best", fontsize=7)

        self.fig_ghep.subplots_adjust(left=0.07, right=0.81, top=0.93, bottom=0.09, hspace=0.42, wspace=0.26)
        self.canvas_ghep.draw()

    def _populate_b1_b3x_table(self) -> None:
        if hasattr(self, "grp_b1_b3x") and self.quy_dao is not None:
            ver = str((self.quy_dao.meta or {}).get("phien_ban_xu_ly_anh") or self._selected_xla_version())
            self.grp_b1_b3x.configure(
                text=f"Kiểm toán độ chính xác {ver} (B1 spline vs tham chiếu & B3x góc bút vs đã xử lý)"
            )
        for row_id in self.tree_b1_b3x.get_children():
            self.tree_b1_b3x.delete(row_id)
        ht = self.hien_thi or {}
        b1 = ht.get("b1") or {}
        b3x = ht.get("b3x") or {}
        if not b1 and not b3x:
            return
        xy = b1.get("xy_mm") or {}
        zz = b1.get("z_mm") or {}
        ax = b1.get("axis_deg") or {}
        xy_txt = f"{xy.get('p95', 0):.3f} / {xy.get('max', 0):.3f}" if xy else "-"
        z_txt = f"{zz.get('p95', 0):.3f} / {zz.get('max', 0):.3f}" if zz else "-"
        ax_txt = f"{ax.get('p95', 0):.3f} / {ax.get('max', 0):.3f}" if ax else "-"
        b3x_p95 = f"{b3x['p95']:.3f}" if b3x.get("p95") is not None else "-"
        b3x_max = f"{b3x['max']:.3f}" if b3x.get("max") is not None else "-"
        gs = ht.get("goc_sua_video")
        meets_b3x = b3x.get("meets_v31_target")
        z_max_val = zz.get("max") if isinstance(zz, dict) else None
        b1_assessed = bool(b1.get("spline_assessed", bool(xy)))
        b1_z_ok = b1.get("passes_z_1p6")
        if b1_z_ok is None and b1_assessed and z_max_val is not None:
            b1_z_ok = bool(float(z_max_val) <= 1.60 + 1e-6)

        if b1_z_ok is False and meets_b3x is False:
            ok_txt = "KHÔNG ĐẠT (B1 Z & B3x)"
        elif b1_z_ok is False:
            ok_txt = "KHÔNG ĐẠT (B1 Z>1.6)"
        elif meets_b3x is False:
            ok_txt = "KHÔNG ĐẠT (B3x)"
        elif meets_b3x is True and b1_z_ok is True:
            ok_txt = "ĐẠT"
        elif meets_b3x is True and not b1_assessed:
            ok_txt = "Chưa đủ B1 spline"
        else:
            ok_txt = "Không áp dụng"
        self.tree_b1_b3x.insert("", tk.END, values=(xy_txt, z_txt, ax_txt, b3x_p95, b3x_max, f"{gs[0]:.1f} / {gs[1]:.1f}" if gs else "-", ok_txt))

    # ------------------------------------------------------------------
    # Tab 2: Điều khiển
    # ------------------------------------------------------------------
    def _build_tab_dieu_khien(self) -> None:
        top = ttk.Frame(self.tab_dieu_khien)
        top.pack(fill=tk.X, pady=(0, 8))

        grp_conn = ttk.LabelFrame(top, text="Kết nối STM32 (mặc định GIẢ LẬP)", padding=8)
        grp_conn.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 6))

        chk_sim = ttk.Checkbutton(
            grp_conn,
            text="Chế độ GIẢ LẬP (không mở cổng COM)",
            variable=self.var_gia_lap,
            command=self._on_toggle_gia_lap,
        )
        chk_sim.grid(row=0, column=0, columnspan=4, sticky=tk.W, pady=(0, 6))
        self._add_tooltip(chk_sim, "Giữ BẬT để chạy thử an toàn trong phần mềm (không mở cổng COM thật).")

        ttk.Label(grp_conn, text="Cổng COM:").grid(row=1, column=0, sticky=tk.W)
        self.cmb_com = ttk.Combobox(grp_conn, textvariable=self.var_com_port, width=12, values=liet_ke_cong_com())
        self.cmb_com.grid(row=1, column=1, padx=4)
        self._add_tooltip(self.cmb_com, "Chọn cổng COM nối với STM32 khi bỏ chế độ Giả lập.")

        ttk.Label(grp_conn, text="Baud:").grid(row=1, column=2, sticky=tk.W)
        self.cmb_baud = ttk.Combobox(
            grp_conn, textvariable=self.var_baud, width=10, values=BAUDRATE_CHOICES
        )
        self.cmb_baud.grid(row=1, column=3, padx=4)
        self._add_tooltip(self.cmb_baud, f"Tốc độ UART (mặc định {DEFAULT_BAUDRATE} {SERIAL_FORMAT} theo firmware STM32).")

        spec_c = self._spec_nguon_hien_tai()
        self.lbl_ctrl_uart_info = ttk.Label(
            grp_conn,
            text=f"Khung UART: {SERIAL_FORMAT} | Nguồn: {spec_c.nguon} ({spec_c.pulses_per_rev:g} ppr, QUEUE={spec_c.queue_cap})",
            foreground="#1F4E79",
            font=("TkDefaultFont", 8),
        )
        self.lbl_ctrl_uart_info.grid(row=2, column=0, columnspan=4, sticky=tk.W, pady=(4, 2))

        btn_row = ttk.Frame(grp_conn)
        btn_row.grid(row=3, column=0, columnspan=4, sticky=tk.W, pady=(4, 0))
        b_ref = ttk.Button(btn_row, text="Làm mới COM", command=self.on_refresh_com)
        b_ref.pack(side=tk.LEFT, padx=2)
        self._add_tooltip(b_ref, "Quét lại danh sách cổng COM đang cắm trên máy tính.")
        b_con = ttk.Button(btn_row, text="Kết nối", command=self.on_ket_noi)
        b_con.pack(side=tk.LEFT, padx=2)
        self._add_tooltip(b_con, "Mở kết nối GIẢ LẬP (nếu đang tick Giả lập) hoặc cổng COM thật.")
        b_dis = ttk.Button(btn_row, text="Ngắt", command=self.on_ngat_ket_noi)
        b_dis.pack(side=tk.LEFT, padx=2)
        self._add_tooltip(b_dis, "Đóng kết nối STM32 / Giả lập an toàn.")

        grp_cmd = ttk.LabelFrame(top, text="Lệnh an toàn cánh tay (tái dùng protocol)", padding=8)
        grp_cmd.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(6, 0))

        row1 = ttk.Frame(grp_cmd)
        row1.pack(fill=tk.X, pady=2)
        b_on = ttk.Button(row1, text="ON", command=lambda: self.on_enable(True))
        b_on.pack(side=tk.LEFT, padx=3, expand=True, fill=tk.X)
        self._add_tooltip(b_on, "Bật kích hoạt động cơ 6 trục (ENABLE ON).")
        b_off = ttk.Button(row1, text="OFF", command=lambda: self.on_enable(False))
        b_off.pack(side=tk.LEFT, padx=3, expand=True, fill=tk.X)
        self._add_tooltip(b_off, "Tắt kích hoạt động cơ (ENABLE OFF).")
        b_hm = ttk.Button(row1, text="HOME", command=self.on_home)
        b_hm.pack(side=tk.LEFT, padx=3, expand=True, fill=tk.X)
        self._add_tooltip(b_hm, "Đưa cánh tay về vị trí HOME tham chiếu.")
        self.btn_arm_chay_tab2 = ttk.Button(row1, text="ARM & Chạy", command=self.on_gui_va_chay)
        self.btn_arm_chay_tab2.pack(side=tk.LEFT, padx=3, expand=True, fill=tk.X)
        self._add_tooltip(self.btn_arm_chay_tab2, "LỆNH NGUY HIỂM: Có hộp thoại xác nhận trước khi gửi quỹ đạo & ARM chạy.")

        row2 = ttk.Frame(grp_cmd)
        row2.pack(fill=tk.X, pady=2)
        b_pa = ttk.Button(row2, text="PAUSE", command=self.on_pause)
        b_pa.pack(side=tk.LEFT, padx=3, expand=True, fill=tk.X)
        self._add_tooltip(b_pa, "Tạm dừng chuyển động hiện tại.")
        b_re = ttk.Button(row2, text="RESUME", command=self.on_resume)
        b_re.pack(side=tk.LEFT, padx=3, expand=True, fill=tk.X)
        self._add_tooltip(b_re, "Tiếp tục quỹ đạo đang tạm dừng.")
        b_st = ttk.Button(row2, text="STOP Khẩn cấp", command=self.on_stop)
        b_st.pack(side=tk.LEFT, padx=3, expand=True, fill=tk.X)
        self._add_tooltip(b_st, "Dừng khẩn cấp ngay lập tức và xóa hàng đợi lệnh.")

        self.var_safety_line = tk.StringVar(value="ON=0 | HOMED=0 | RUNNING=0 | FAULTS=0 | QUEUE=0")
        ttk.Label(grp_cmd, textvariable=self.var_safety_line, font=("TkDefaultFont", 9, "bold")).pack(anchor=tk.W, pady=(6, 0))

        mid = ttk.LabelFrame(self.tab_dieu_khien, text="Trạng thái 6 khớp hiện tại", padding=6)
        mid.pack(fill=tk.X, pady=(0, 8))
        cols = ("joint", "q_deg", "steps", "limits")
        self.tree_joints = ttk.Treeview(mid, columns=cols, show="headings", height=6)
        for c, h, w in [
            ("joint", "Khớp", 80),
            ("q_deg", "Góc thực tế (°)", 180),
            ("steps", "Góc mong muốn (xung)", 180),
            ("limits", "Giới hạn cơ khí (°)", 220),
        ]:
            self.tree_joints.heading(c, text=h)
            self.tree_joints.column(c, width=w, anchor=tk.CENTER)
        self.tree_joints.pack(fill=tk.X)

        bot = ttk.LabelFrame(self.tab_dieu_khien, text="Nhật ký giao thức & chạy", padding=6)
        bot.pack(fill=tk.BOTH, expand=True)
        self.txt_ctrl_log = scrolledtext.ScrolledText(bot, height=12, wrap=tk.WORD)
        self.txt_ctrl_log.pack(fill=tk.BOTH, expand=True)

    # ------------------------------------------------------------------
    # Tab 3: LQR/LQG
    # ------------------------------------------------------------------
    def _build_tab_lqr_lqg(self) -> None:
        self.var_lqr_show_khong = tk.BooleanVar(value=True)
        self.var_lqr_show_lqr = tk.BooleanVar(value=True)
        self.var_lqr_show_lqg = tk.BooleanVar(value=True)
        self.var_lqr_smooth = tk.BooleanVar(value=True)
        self.var_lqr_show_raw = tk.BooleanVar(value=False)
        self.var_lqr_disturb_mrad = tk.StringVar(value="0")
        self.var_lqr_progress = tk.StringVar(value="Sẵn sàng")
        self.var_lqr_t_start = tk.StringVar(value="")
        self.var_lqr_t_end = tk.StringVar(value="")
        self.var_lqr_warn = tk.StringVar(
            value="Chưa mô phỏng. Bấm 'Mô phỏng KHÔNG / LQR / LQG'."
        )

        top = ttk.Frame(self.tab_lqr)
        top.pack(fill=tk.X, pady=(0, 4))

        self.var_lqg_fw_status = tk.StringVar(value="Trạng thái 0x96: chưa đọc (GIẢ LẬP)")
        self.var_lqg_safety_status = tk.StringVar(
            value="An toàn 0x96: chưa đọc (ALARM=0x00 | IWDG=? | Giảm tốc mất LL=? | Vòng kín=? | Tự ngắt=? | Dư bù=? | Mất LL=0)"
        )
        self.last_lqg_status: Optional[Dict[str, Any]] = None

        grp_mode = ttk.LabelFrame(top, text="Chế độ STM32 (0x30 / 0x31 — v461+LENH15)", padding=6)
        # C35: Tab 3 chi MO PHONG. Khung gui che do STM32 khong hien (dieu khien robot that o Tab 5); widget van tao de code cu dung.

        # 21/12: chỉ 3 trường hợp KHÔNG / LQR / LQG (LQG = bản tối ưu duy nhất, mã 3 trên firmware v463)
        for col, (m, txt) in enumerate([(0, "0 KHÔNG"), (1, "1 LQR"), (3, "3 LQG")]):
            ttk.Radiobutton(grp_mode, text=txt, value=m, variable=self.var_ctrl_mode).grid(row=0, column=col, padx=4, sticky=tk.W)
        ttk.Radiobutton(grp_mode, text="0 Quan sát", value=0, variable=self.var_ctrl_ap_dung).grid(row=1, column=0, padx=4, sticky=tk.W)
        self.rb_ctrl_ap_dung_1 = ttk.Radiobutton(
            grp_mode,
            text="1 Áp dụng (khóa)",
            value=1,
            variable=self.var_ctrl_ap_dung,
            state="disabled",
        )
        self.rb_ctrl_ap_dung_1.grid(row=1, column=1, columnspan=2, padx=4, sticky=tk.W)
        ttk.Button(grp_mode, text="Gửi chế độ (0x30)", command=self.on_gui_ctrl_mode).grid(
            row=2, column=0, columnspan=1, sticky=tk.EW, pady=(4, 0), padx=(0, 3)
        )
        self.btn_doc_trang_thai_lqg = ttk.Button(
            grp_mode,
            text="Đọc trạng thái LQG",
            command=self.on_doc_trang_thai_lqg,
        )
        self.btn_doc_trang_thai_lqg.grid(
            row=2, column=1, columnspan=2, sticky=tk.EW, pady=(4, 0)
        )
        self.lbl_fw_lenh15_mode = ttk.Label(
            grp_mode,
            text="Firmware v461+LENH15: chỉ quan sát",
            foreground="#9A3412",
            font=("Segoe UI", 8, "bold"),
        )
        self.lbl_fw_lenh15_mode.grid(row=3, column=0, columnspan=3, sticky=tk.W, pady=(3, 0))
        self.lbl_lqg_fw_status = ttk.Label(
            grp_mode,
            textvariable=self.var_lqg_fw_status,
            foreground="#1F4E79",
            font=("Consolas", 8),
            wraplength=260,
            justify=tk.LEFT,
        )
        self.lbl_lqg_fw_status.grid(row=4, column=0, columnspan=3, sticky=tk.W, pady=(2, 0))
        self.lbl_lqg_safety_status = ttk.Label(
            grp_mode,
            textvariable=self.var_lqg_safety_status,
            foreground="#334155",
            font=("Consolas", 8),
            wraplength=260,
            justify=tk.LEFT,
        )
        self.lbl_lqg_safety_status.grid(row=5, column=0, columnspan=3, sticky=tk.W, pady=(2, 0))

        # ---- hàng lệnh: một nút chính, còn lại là phụ
        self.var_sim_qd = tk.StringVar(value="")
        hang = ttk.Frame(top)
        hang.pack(fill=tk.X)
        st = ttk.Style(self.root)
        st.configure("Chinh.TButton", font=("TkDefaultFont", 10, "bold"), padding=(10, 6))
        self.btn_sim = ttk.Button(hang, text="▶ Mô phỏng KHÔNG / LQR / LQG", style="Chinh.TButton", command=self.on_mo_phong_3_che_do)
        self.btn_sim.pack(side=tk.LEFT)
        self.btn_sim_rung = ttk.Button(hang, text="Rung từng khớp…", command=self.on_so_sanh_rung)
        self.btn_sim_rung.pack(side=tk.LEFT, padx=(6, 0))
        ttk.Label(hang, text="Robot mô phỏng:").pack(side=tk.LEFT, padx=(10, 3))
        ttk.Combobox(hang, textvariable=self.var_sim_robot, values=[x[0] for x in ROBOT_MO_PHONG], width=30, state="readonly").pack(side=tk.LEFT)
        self.btn_sim_nc = ttk.Button(hang, text="▶ Nâng cao", command=self._sim_bat_tat_nang_cao)
        self.btn_sim_nc.pack(side=tk.LEFT, padx=(6, 0))
        ttk.Button(hang, text="Sang robot thật →", command=lambda: self.notebook.select(self.tab_bang_stm32)).pack(side=tk.RIGHT)
        pb_box = ttk.Frame(hang)
        pb_box.pack(side=tk.RIGHT, padx=(6, 12))
        self.pb_lqr = ttk.Progressbar(pb_box, mode="determinate", maximum=100.0, length=120)
        self.pb_lqr.pack(side=tk.LEFT, padx=(0, 5))
        ttk.Label(pb_box, textvariable=self.var_lqr_progress, foreground="#374151").pack(side=tk.LEFT)
        ttk.Label(top, textvariable=self.var_sim_qd, foreground="#1F4E79").pack(anchor=tk.W, pady=(4, 0))

        # ---- ba thẻ kết quả
        the = ttk.Frame(top)
        the.pack(fill=tk.X, pady=(6, 0))
        self._sim_the: Dict[str, Dict[str, Any]] = {}
        for c, (k, ten, mau) in enumerate((("KHONG", "KHÔNG bù (mốc)", "#4A5568"), ("LQR", "LQR", "#1D4ED8"), ("LQG", "LQG", "#DC2626"))):
            the.columnconfigure(c, weight=1, uniform="the")
            o = tk.Frame(the, bg="white", bd=1, relief=tk.SOLID)
            o.grid(row=0, column=c, sticky=tk.NSEW, padx=(0 if c == 0 else 6, 0))
            tk.Frame(o, bg=mau, width=5).pack(side=tk.LEFT, fill=tk.Y)
            n = tk.Frame(o, bg="white", padx=10, pady=5)
            n.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
            tk.Label(n, text=ten, bg="white", fg=mau, font=("TkDefaultFont", 10, "bold"), anchor=tk.W).pack(fill=tk.X)
            v1, v2 = tk.StringVar(value="—"), tk.StringVar(value="chưa mô phỏng")
            l1 = tk.Label(n, textvariable=v1, bg="white", fg="#111827", font=("TkDefaultFont", 15, "bold"), anchor=tk.W)
            l1.pack(fill=tk.X)
            tk.Label(n, textvariable=v2, bg="white", fg="#4B5563", anchor=tk.W).pack(fill=tk.X)
            self._sim_the[k] = {"lon": v1, "nho": v2, "lbl": l1}

        # ---- nâng cao (thu gọn)
        nc = self.frm_sim_nc = ttk.LabelFrame(top, text="Nâng cao", padding=6)
        ttk.Label(nc, textvariable=self.var_gains_info, foreground="#1F4E79").grid(row=0, column=0, columnspan=6, sticky=tk.W)
        ttk.Checkbutton(nc, text="Dùng quỹ đạo đã lập lịch", variable=self.var_sim_dung_lich).grid(row=1, column=0, sticky=tk.W)
        ttk.Label(nc, text="Nhiễu động cơ (mrad):").grid(row=1, column=2, sticky=tk.E)
        ttk.Entry(nc, textvariable=self.var_lqr_disturb_mrad, width=6).grid(row=1, column=3, sticky=tk.W, padx=(3, 8))

        bot = ttk.LabelFrame(self.tab_lqr, text="Số liệu chi tiết (mô phỏng, chưa phải đo trên robot)", padding=4)
        bot.pack(side=tk.BOTTOM, fill=tk.X, pady=(4, 0))
        self.lbl_lqr_warn = tk.Label(bot, textvariable=self.var_lqr_warn, anchor=tk.W, justify=tk.LEFT, wraplength=1350,
                                     bg="#FFF8E1", fg="#7C4D00", padx=6, pady=2, font=("Segoe UI", 9, "bold"))
        self.lbl_lqr_warn.pack(fill=tk.X, pady=(0, 2))
        cols = ("mode", "tcp_rms", "tcp_max", "improve", "verdict", "eq_rms", "ev_rms", "psd_rms", "psd_pk", "u_rms", "xung_s")
        self.tree_sim = ttk.Treeview(bot, columns=cols, show="headings", height=3)
        st.configure("Treeview.Heading", font=("TkDefaultFont", 8, "bold"))
        for c, h, w in (("mode", "Chế độ", 80), ("tcp_rms", "Sai số bút RMS (mm)", 135), ("tcp_max", "Sai số bút max (mm)", 135),
                        ("improve", "Giảm so với mốc", 110), ("verdict", "Kết luận", 95), ("eq_rms", "Sai góc J1–J5 (mrad)", 145),
                        ("ev_rms", "Sai vận tốc (rad/s)", 120), ("psd_rms", "Rung 1–100 Hz", 100), ("psd_pk", "Đỉnh rung (Hz)", 100),
                        ("u_rms", "Lệnh bù (mrad)", 105), ("xung_s", "Xung bù/s", 80)):
            self.tree_sim.heading(c, text=h)
            self.tree_sim.column(c, width=w, minwidth=60, anchor=tk.CENTER)
        self.tree_sim.tag_configure("verdict_base", background="#F5F5F5", foreground="#333333")
        self.tree_sim.tag_configure("verdict_good", background="#E8F5E9", foreground="#1B5E20")
        self.tree_sim.tag_configure("verdict_none", background="#FFF8E1", foreground="#8D6E00")
        self.tree_sim.tag_configure("verdict_bad", background="#FFEBEE", foreground="#B71C1C")
        self.tree_sim.pack(fill=tk.X)

        mid = ttk.Frame(self.tab_lqr)
        mid.pack(fill=tk.BOTH, expand=True)
        plot_ctrl = ttk.Frame(mid, padding=(2, 1))
        plot_ctrl.pack(fill=tk.X)
        ttk.Label(plot_ctrl, text="Khớp:").pack(side=tk.LEFT)
        cmb_j = ttk.Combobox(plot_ctrl, textvariable=self.var_sim_joint, values=[f"J{i}" for i in range(1, 7)] + ["Tất cả 6 khớp"],
                             width=12, state="readonly")
        cmb_j.pack(side=tk.LEFT, padx=(3, 10))
        cmb_j.bind("<<ComboboxSelected>>", lambda _e: self._draw_lqr_plots())
        for txt, var in (("KHÔNG", self.var_lqr_show_khong), ("LQR", self.var_lqr_show_lqr), ("LQG", self.var_lqr_show_lqg),
                         ("Làm mượt", self.var_lqr_smooth), ("Tín hiệu gốc", self.var_lqr_show_raw)):
            ttk.Checkbutton(plot_ctrl, text=txt, variable=var, command=self._draw_lqr_plots).pack(side=tk.LEFT, padx=(0, 6))
        ttk.Label(plot_ctrl, text="Từ").pack(side=tk.LEFT, padx=(6, 2))
        for var, sau in ((self.var_lqr_t_start, "đến"), (self.var_lqr_t_end, "s")):
            o = ttk.Entry(plot_ctrl, textvariable=var, width=5)
            o.pack(side=tk.LEFT)
            o.bind("<Return>", lambda _e: self._draw_lqr_plots())
            ttk.Label(plot_ctrl, text=sau).pack(side=tk.LEFT, padx=3)
        ttk.Button(plot_ctrl, text="Xem đoạn", command=self._draw_lqr_plots).pack(side=tk.LEFT, padx=(3, 2))
        ttk.Button(plot_ctrl, text="Toàn bộ", command=self._on_lqr_reset_time_window).pack(side=tk.LEFT)

        self.fig_lqr = Figure(figsize=(10.5, 2.2), dpi=86)
        self.axes_lqr = self.fig_lqr.subplots(2, 2)
        self.canvas_lqr = FigureCanvasTkAgg(self.fig_lqr, master=mid)

        from matplotlib.backends.backend_tkagg import NavigationToolbar2Tk

        self.toolbar_lqr = NavigationToolbar2Tk(self.canvas_lqr, plot_ctrl, pack_toolbar=False)
        self.toolbar_lqr.update()
        self.toolbar_lqr.pack(side=tk.RIGHT, padx=(6, 0))
        self.canvas_lqr.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        self._draw_lqr_plots()

    def _sim_bat_tat_nang_cao(self) -> None:
        mo = not self.frm_sim_nc.winfo_manager()
        self.frm_sim_nc.pack(fill=tk.X, pady=(6, 0)) if mo else self.frm_sim_nc.pack_forget()
        self.btn_sim_nc.configure(text="▼ Nâng cao" if mo else "▶ Nâng cao")

    def _cap_nhat_dong_quy_dao(self) -> None:
        qd = self.quy_dao
        if qd is None:
            self.var_sim_qd.set("Chưa có quỹ đạo: bấm Mô phỏng sẽ tạo từ chữ ở Tab 1.")
            return
        kh = self.ke_hoach
        self.var_sim_qd.set(f"Quỹ đạo '{qd.meta.get('chuoi', '')}', cỡ {float(qd.meta.get('co_chu_mm') or 0):g} mm"
                            + (f", {kh.duration_s:.1f} s, đã lập lịch" if kh is not None and kh.ok else ", chưa lập lịch"))

    def _cap_nhat_the_mo_phong(self) -> None:
        """Ba thẻ lớn: rung đầu bút (số quyết định nét chữ), kèm rung khâu và sai số đầu bút."""
        sm, rung = self.sim_metrics or {}, getattr(self, "sim_rung", None) or {}
        b, goc = rung.get("KHONG"), (sm.get("KHONG") or {}).get("metrics", {}).get("TCP_RMS_mm")
        for k, o in self._sim_the.items():
            r, v = rung.get(k), (sm.get(k) or {}).get("metrics", {}).get("TCP_RMS_mm")
            if r is None or v is None:
                o["lon"].set("—"); o["nho"].set("chưa mô phỏng"); o["lbl"].configure(fg="#111827")
                continue
            if k == "KHONG" or not goc:
                o["lon"].set(f"rung đầu bút {r['rung_tcp_mm']:.4f} mm")
                o["nho"].set(f"rung khâu J1–J5 {r['rung_khau_J1_5_mrad']:.3f} mrad; sai số đầu bút {v:.3f} mm")
                continue
            g, gk, sai = (100.0 * (1.0 - x / y) if y else 0.0 for x, y in ((r["rung_tcp_mm"], b["rung_tcp_mm"]),
                          (r["rung_khau_J1_5_mrad"], b["rung_khau_J1_5_mrad"]), (v, goc)))
            o["lon"].set(f"{'giảm rung' if g >= 0 else 'RUNG TĂNG'} {abs(g):.1f} %")
            o["lbl"].configure(fg="#15803D" if g >= 0.5 else "#B91C1C" if g <= -0.5 else "#92400E")
            o["nho"].set(f"đầu bút còn {r['rung_tcp_mm']:.4f} mm; khâu {'giảm' if gk >= 0 else 'TĂNG'} {abs(gk):.0f} %; sai số {'giảm' if sai >= 0 else 'TĂNG'} {abs(sai):.0f} %")

    def _update_gains_hint(self) -> None:
        self.var_gains_info.set("Bộ hệ số: cùng bộ nhúng trong firmware, encoder 4000 xung/vòng.")

    @staticmethod
    def _lqr_moving_avg(arr: np.ndarray, t_arr: np.ndarray, tau_s: float = 0.25) -> np.ndarray:
        """Lọc trung bình trượt không trễ pha để đọc xu hướng tín hiệu bị răng cưa lượng tử encoder."""
        y = np.asarray(arr, dtype=np.float64)
        if len(y) < 5 or len(t_arr) < 5:
            return y
        dt = max(1e-6, float(t_arr[-1] - t_arr[0]) / float(len(t_arr) - 1))
        win = max(3, int(round(tau_s / dt)) | 1)
        win = min(win, max(3, (len(y) // 3) | 1))
        if win < 3:
            return y
        pad_l = win // 2
        pad_r = win - 1 - pad_l
        y_pad = np.pad(y, (pad_l, pad_r), mode="edge")
        return np.convolve(y_pad, np.ones(win, dtype=np.float64) / float(win), mode="valid")

    def _on_lqr_reset_time_window(self) -> None:
        self.var_lqr_t_start.set("")
        self.var_lqr_t_end.set("")
        self._draw_lqr_plots()

    def _draw_lqr_plots(self) -> None:
        sel_joint = self.var_sim_joint.get().strip()
        is_all6 = sel_joint == "Tất cả 6 khớp"
        self.fig_lqr.clear()
        if not self.sim_plot_results:
            self.fig_lqr.text(0.5, 0.5, "Đồ thị góc, vận tốc, lệnh bù và sai lệch từng khớp sẽ hiện ở đây sau khi mô phỏng.",
                              ha="center", va="center", color="#6B7280", fontsize=11)
            self.canvas_lqr.draw_idle()
            return

        show_map = {
            "KHONG": bool(self.var_lqr_show_khong.get()),
            "LQR": bool(self.var_lqr_show_lqr.get()),
            "LQG": bool(self.var_lqr_show_lqg.get()),
        }
        styles = {
            "KHONG": {"color": "#4A5568", "ls": "-", "lw": 1.6, "alpha": 0.85, "zorder": 2},
            "LQR": {"color": "#1D4ED8", "ls": "-.", "lw": 1.4, "alpha": 0.95, "zorder": 3},
            "LQG": {"color": "#DC2626", "ls": ":", "lw": 1.6, "alpha": 0.95, "zorder": 4},
        }
        use_smooth = bool(self.var_lqr_smooth.get())
        show_raw = bool(self.var_lqr_show_raw.get()) or (not use_smooth)

        t_lo = _parse_float(self.var_lqr_t_start.get(), "t từ", default=None)
        t_hi = _parse_float(self.var_lqr_t_end.get(), "t đến", default=None)

        sfx = ""
        if self.sim_meta_info.get("plot_window_note"):
            sfx = f" ({self.sim_meta_info['plot_window_note']})"

        if is_all6:
            axes = self.fig_lqr.subplots(2, 3)
            self.axes_lqr = axes
            diag = self.sim_meta_info.get("diag_l1", {})
            thr_mrad = diag.get("u_thr_mrad", [0.0] * 6)
            for j in range(6):
                ax = axes[j // 3, j % 3]
                ax.grid(True, linestyle=":", alpha=0.5)
                um_lqg = diag.get("lqg_u_max_mrad", [0.0] * 6)[j] if diag else 0.0
                um_lqr = diag.get("lqr_u_max_mrad", [0.0] * 6)[j] if diag else 0.0
                ax.set_title(
                    f"J{j + 1}: e_q (mrad) | u_max LQR={um_lqr:.2f} LQG={um_lqg:.2f} (ngưỡng {thr_mrad[j]:.2f})",
                    fontsize=7.8,
                )
                ax.set_xlabel("t (s)", fontsize=7.5)
            if self.sim_plot_results:
                first = next(iter(self.sim_plot_results.values()))
                t_full = np.asarray(first["t_s"], dtype=np.float64)
                mask = np.ones(len(t_full), dtype=bool)
                if t_lo is not None:
                    mask &= t_full >= float(t_lo)
                if t_hi is not None:
                    mask &= t_full <= float(t_hi)
                if not np.any(mask):
                    mask[:] = True
                t_sub = t_full[mask]
                for j in range(6):
                    ax = axes[j // 3, j % 3]
                    for name, entry in self.sim_plot_results.items():
                        if not show_map.get(name, True):
                            continue
                        st = styles.get(name, styles["KHONG"])
                        eq_m = np.asarray(entry["e_q"], dtype=np.float64)[mask, j] * 1000.0
                        if show_raw and use_smooth:
                            ax.plot(t_sub, eq_m, color=st["color"], linewidth=0.5, alpha=0.22, zorder=1)
                        y_plot = self._lqr_moving_avg(eq_m, t_sub) if use_smooth else eq_m
                        ax.plot(
                            t_sub,
                            y_plot,
                            color=st["color"],
                            linestyle=st["ls"],
                            linewidth=st["lw"],
                            alpha=st["alpha"],
                            zorder=st["zorder"],
                            label=name,
                        )
                    if j == 0:
                        ax.legend(loc="best", fontsize=7, ncol=3)
            self.fig_lqr.subplots_adjust(left=0.045, right=0.985, top=0.90, bottom=0.11, hspace=0.38, wspace=0.18)
            self.canvas_lqr.draw()
            return

        j_idx = max(0, min(5, int(sel_joint.replace("J", "")) - 1))
        axes = self.fig_lqr.subplots(2, 2)
        self.axes_lqr = axes
        for r in range(2):
            for c in range(2):
                axes[r, c].grid(True, linestyle=":", alpha=0.5)

        axes[0, 0].set_title(f"VÀO vị trí q (rad) — J{j_idx + 1}{sfx}", fontsize=9.0)
        v_mode_txt = "TB trượt + nền gốc" if (use_smooth and show_raw) else ("TB trượt" if use_smooth else "gốc")
        axes[0, 1].set_title(
            f"VÀO vận tốc v (rad/s) — J{j_idx + 1} ({v_mode_txt})",
            fontsize=9.0,
        )
        axes[1, 0].set_title(f"RA điều khiển u (mrad) & ngưỡng 1 bước / xung bù — J{j_idx + 1}", fontsize=9.0)
        axes[1, 1].set_title(f"RA sai lệch e_q (mrad) & e_v (rad/s, trục phải) — J{j_idx + 1}", fontsize=9.0)

        if self.sim_plot_results:
            first = next(iter(self.sim_plot_results.values()))
            t_full = np.asarray(first["t_s"], dtype=np.float64)
            mask = np.ones(len(t_full), dtype=bool)
            if t_lo is not None:
                mask &= t_full >= float(t_lo)
            if t_hi is not None:
                mask &= t_full <= float(t_hi)
            if not np.any(mask):
                mask[:] = True
            ts = t_full[mask]

            axes[0, 0].plot(ts, np.asarray(first["q_ref"], dtype=np.float64)[mask, j_idx], "k--", linewidth=1.3, label="q_ref", zorder=5)
            axes[0, 1].plot(ts, np.asarray(first["v_ref"], dtype=np.float64)[mask, j_idx], "k--", linewidth=1.3, label="v_ref", zorder=5)

            diag = self.sim_meta_info.get("diag_l1", {})
            thr_j = float(diag.get("u_thr_mrad", [0.0] * 6)[j_idx]) if diag else 0.0
            if thr_j > 0.0:
                axes[1, 0].axhline(thr_j, color="#D97706", linestyle="--", linewidth=1.0, alpha=0.85, label=f"±ngưỡng 1 bước ({thr_j:.3f})")
                axes[1, 0].axhline(-thr_j, color="#D97706", linestyle="--", linewidth=1.0, alpha=0.85)

            ax_xb = axes[1, 0].twinx()
            ax_ev = axes[1, 1].twinx()
            ax_xb.set_ylabel("xung_bu (step)", fontsize=7.5, color="#6B7280")
            ax_ev.set_ylabel("e_v lọc (rad/s)", fontsize=7.5, color="#6B7280")
            ax_xb.tick_params(axis="y", labelsize=7.5)
            ax_ev.tick_params(axis="y", labelsize=7.5)

            for name, entry in self.sim_plot_results.items():
                if not show_map.get(name, True):
                    continue
                st = styles.get(name, styles["KHONG"])
                q_e = np.asarray(entry["q_enc"], dtype=np.float64)[mask, j_idx]
                v_e = np.asarray(entry["v_enc"], dtype=np.float64)[mask, j_idx]
                u_m = np.asarray(entry["u"], dtype=np.float64)[mask, j_idx] * 1000.0
                eq_m = np.asarray(entry["e_q"], dtype=np.float64)[mask, j_idx] * 1000.0
                ev_r = np.asarray(entry["e_v"], dtype=np.float64)[mask, j_idx]
                xb = np.asarray(entry["xung_bu"], dtype=np.float64)[mask, j_idx]

                axes[0, 0].plot(ts, q_e, color=st["color"], linestyle=st["ls"], linewidth=st["lw"], alpha=st["alpha"], zorder=st["zorder"], label=f"q {name}")

                if show_raw and use_smooth:
                    axes[0, 1].plot(ts, v_e, color=st["color"], linewidth=0.55, alpha=0.20, zorder=1)
                v_plot = self._lqr_moving_avg(v_e, ts) if use_smooth else v_e
                axes[0, 1].plot(ts, v_plot, color=st["color"], linestyle=st["ls"], linewidth=st["lw"], alpha=st["alpha"], zorder=st["zorder"], label=f"v {name}")

                axes[1, 0].plot(ts, u_m, color=st["color"], linestyle=st["ls"], linewidth=st["lw"], alpha=st["alpha"], zorder=st["zorder"], label=f"u {name}")
                if name != "KHONG" and np.any(xb != 0):
                    ax_xb.step(ts, xb, where="post", color=st["color"], linestyle="--", linewidth=0.9, alpha=0.55)

                if show_raw and use_smooth:
                    axes[1, 1].plot(ts, eq_m, color=st["color"], linewidth=0.55, alpha=0.20, zorder=1)
                eq_plot = self._lqr_moving_avg(eq_m, ts) if use_smooth else eq_m
                axes[1, 1].plot(ts, eq_plot, color=st["color"], linestyle=st["ls"], linewidth=st["lw"], alpha=st["alpha"], zorder=st["zorder"], label=f"e_q {name}")
                ev_plot = self._lqr_moving_avg(ev_r, ts) if use_smooth else ev_r
                ax_ev.plot(ts, ev_plot, color=st["color"], linestyle=":", linewidth=0.9, alpha=0.50)

            for r in range(2):
                for c in range(2):
                    axes[r, c].legend(loc="best", fontsize=7, ncol=2)
                    if r == 1:
                        axes[r, c].set_xlabel("t (s)", fontsize=8)
        self.fig_lqr.subplots_adjust(left=0.055, right=0.935, top=0.91, bottom=0.11, hspace=0.42, wspace=0.20)
        self.canvas_lqr.draw()

    # ------------------------------------------------------------------
    # Tab 4: Thực nghiệm
    # ------------------------------------------------------------------
    def _build_tab_thuc_nghiem(self) -> None:
        bar = ttk.Frame(self.tab_thuc_nghiem)
        bar.pack(fill=tk.X, pady=(0, 6))
        b_load = ttk.Button(bar, text="Nạp file run_*.jsonl", command=self.on_nap_log_thuc_nghiem)
        b_load.pack(side=tk.LEFT, padx=3)
        self._add_tooltip(b_load, "Nạp một hoặc nhiều file telemetry run_*.jsonl để so sánh kết quả chạy.")
        b_clr = ttk.Button(bar, text="Xóa danh sách", command=self.on_xoa_log_thuc_nghiem)
        b_clr.pack(side=tk.LEFT, padx=3)
        self._add_tooltip(b_clr, "Xóa danh sách log thực nghiệm đang hiển thị.")
        ttk.Label(bar, text="Khớp vẽ:").pack(side=tk.LEFT, padx=(14, 4))
        cmb = ttk.Combobox(
            bar,
            textvariable=self.var_exp_joint,
            values=[f"J{i}" for i in range(1, 7)],
            width=6,
            state="readonly",
        )
        cmb.pack(side=tk.LEFT)
        cmb.bind("<<ComboboxSelected>>", lambda _e: self._draw_exp_plots())
        self._add_tooltip(cmb, "Chọn khớp J1..J6 để vẽ đồ thị thực nghiệm.")
        ttk.Label(
            bar,
            text="(Chỉ tín hiệu encoder: q_ref, v_ref, q_enc, v_enc, u, xung_bu, e_q, e_v, PSD e_v 1-100Hz — KHÔNG IMU)",
        ).pack(side=tk.LEFT, padx=12)

        tbl_frame = ttk.LabelFrame(self.tab_thuc_nghiem, text="Bảng so sánh các lần chạy thực nghiệm", padding=4)
        tbl_frame.pack(fill=tk.X, pady=(0, 6))
        cols = ("label", "mode", "schema", "samples", "tcp_rms", "tcp_max", "eq_rms", "ev_rms", "psd_rms", "u_rms", "xung_s")
        self.tree_exp = ttk.Treeview(tbl_frame, columns=cols, show="headings", height=4)
        for c, h, w in [
            ("label", "Lần chạy", 180),
            ("mode", "Chế độ", 80),
            ("schema", "Schema", 65),
            ("samples", "Số mẫu", 70),
            ("tcp_rms", "TCP RMS (mm)", 100),
            ("tcp_max", "TCP max (mm)", 100),
            ("eq_rms", "e_q RMS (mrad)", 110),
            ("ev_rms", "e_v RMS (rad/s)", 110),
            ("psd_rms", "PSD e_v 1-100Hz", 115),
            ("u_rms", "u RMS (mrad)", 100),
            ("xung_s", "xung_bu/s", 90),
        ]:
            self.tree_exp.heading(c, text=h)
            self.tree_exp.column(c, width=w, anchor=tk.CENTER)
        self.tree_exp.pack(fill=tk.X)

        plot_frame = ttk.Frame(self.tab_thuc_nghiem)
        plot_frame.pack(fill=tk.BOTH, expand=True)
        self.fig_exp = Figure(figsize=(10.5, 4.8), dpi=95)
        self.axes_exp = self.fig_exp.subplots(2, 2)
        self.canvas_exp = FigureCanvasTkAgg(self.fig_exp, master=plot_frame)
        self.canvas_exp.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self._draw_exp_plots()

    def _draw_exp_plots(self) -> None:
        j_idx = max(0, min(5, int(self.var_exp_joint.get().replace("J", "")) - 1))
        axes = self.axes_exp
        for r in range(2):
            for c in range(2):
                axes[r, c].clear()
                axes[r, c].grid(True, linestyle=":", alpha=0.5)
        axes[0, 0].set_title(f"Encoder q_enc vs q_ref (rad) — J{j_idx + 1}")
        axes[0, 1].set_title(f"Sai lệch bám vị trí e_q (mrad) — J{j_idx + 1}")
        axes[1, 0].set_title(f"Sai lệch vận tốc e_v (rad/s) — J{j_idx + 1}")
        axes[1, 1].set_title(f"Điều khiển u (mrad) & xung bù — J{j_idx + 1}")

        if self.exp_runs:
            palette = ["#1F77B4", "#D62728", "#2CA02C", "#9467BD", "#FF7F0E"]
            for idx, run in enumerate(self.exp_runs):
                col = palette[idx % len(palette)]
                t = run["t_s"] - run["t_s"][0]
                lbl = run["label"]
                if idx == 0:
                    axes[0, 0].plot(t, run["q_ref"][:, j_idx], "k--", linewidth=1.1, label="q_ref")
                axes[0, 0].plot(t, run["q_enc"][:, j_idx], color=col, linewidth=1.1, label=lbl)
                axes[0, 1].plot(t, run["e_q"][:, j_idx] * 1000.0, color=col, linewidth=1.1, label=lbl)
                axes[1, 0].plot(t, run["e_v"][:, j_idx], color=col, linewidth=1.1, label=lbl)
                axes[1, 1].plot(t, run["u"][:, j_idx] * 1000.0, color=col, linewidth=1.1, label=lbl)
            for r in range(2):
                for c in range(2):
                    axes[r, c].legend(loc="best", fontsize=7)
                    axes[r, c].set_xlabel("t tương đối (s)", fontsize=8)
        self.fig_exp.tight_layout()
        self.canvas_exp.draw()

    # ------------------------------------------------------------------
    # Hành động & làm mới trạng thái
    # ------------------------------------------------------------------
    def _refresh_status_views(self) -> None:
        baud_txt = f"{self.var_baud.get().strip() or DEFAULT_BAUDRATE} {SERIAL_FORMAT}"
        if self.ctl.connected:
            if self.ctl.gia_lap:
                conn_txt = f"GIẢ LẬP - an toàn | Đã kết nối ({self.ctl.port_name} | {baud_txt})"
                conn_col = "#15803D"
            else:
                conn_txt = f"COM THẬT: {self.ctl.port_name} ({baud_txt})"
                conn_col = "#B91C1C"
        else:
            conn_txt = f"GIẢ LẬP - an toàn | Chưa kết nối ({baud_txt})"
            conn_col = "#15803D"
        self.var_banner_conn.set(conn_txt)
        if getattr(self, "lbl_banner_conn", None) is not None:
            self.lbl_banner_conn.configure(foreground=conn_col)

        if self.quy_dao is None:
            self.var_banner_qd.set("Quỹ đạo: Chưa tạo")
        else:
            ik_err = int((self.quy_dao.meta.get("ik") or {}).get("failed_count", 0) or 0)
            self.var_banner_qd.set(
                f"Quỹ đạo '{self.quy_dao.meta.get('chuoi', '')}': {len(self.quy_dao)} nút d1 | IK lỗi: {ik_err}"
            )

        tl_meta = ((self.quy_dao.meta or {}).get("ti_le_chu_viet") or {}) if self.quy_dao is not None else {}
        cb_giay = tl_meta.get("canh_bao_kho_giay") or {}
        cb_tv = tl_meta.get("canh_bao_tam_voi") or {}

        kh_color = "#111827"
        if self.ke_hoach is None:
            if cb_giay.get("vua_giay") is False:
                kg = cb_giay.get("kho_giay", "GIẤY")
                u_mx = float(cb_giay.get("u_max_mm", 0.0) or 0.0)
                nd = int(cb_giay.get("so_dong_de_xuat", 1) or 1)
                self.var_banner_kh.set(
                    f"Khả thi: KHÔNG VỪA {kg} (u_max={u_mx:.1f}mm, {nd} dòng — KHÔNG tự thu nhỏ)"
                )
                kh_color = "#B91C1C"
            elif cb_tv.get("vuot_tam_voi"):
                u_mx = float(cb_tv.get("u_max_vua_tam_voi_mm", 0.0) or 0.0)
                self.var_banner_kh.set(
                    f"Khả thi: VƯỢT TẦM VỚI (u_max={u_mx:.1f}mm — KHÔNG tự thu nhỏ)"
                )
                kh_color = "#B91C1C"
            else:
                self.var_banner_kh.set("Khả thi: Chưa kiểm")
        else:
            kh = self.ke_hoach
            if cb_giay.get("vua_giay") is False:
                kg = cb_giay.get("kho_giay", "GIẤY")
                u_mx = float(cb_giay.get("u_max_mm", 0.0) or 0.0)
                nd = int(cb_giay.get("so_dong_de_xuat", 1) or 1)
                self.var_banner_kh.set(
                    f"Khả thi: KHÔNG VỪA {kg} (u_max={u_mx:.1f}mm, {nd} dòng) — KHÔNG ĐẠT"
                )
                kh_color = "#B91C1C"
            elif kh.info.get("vuot_timer4"):
                t4_lim = int(kh.info.get("max_segments_timer4", 29000))
                st = "ĐẠT" if kh.ok else "KHÔNG ĐẠT"
                seg_txt = f"{kh.n_segments}>{t4_lim}" if kh.n_segments > 0 else f">{t4_lim}"
                self.var_banner_kh.set(
                    f"Khả thi: {st} — VƯỢT {seg_txt} (gợi ý 'Viết nhanh nhất')"
                )
                kh_color = "#B91C1C"
            else:
                st = "ĐẠT" if kh.ok else "KHÔNG ĐẠT"
                n_ph = int((kh.info or {}).get("so_phan", 1) or 1)
                cmd_lbl = "PVT Q46" if getattr(kh, "kieu_lenh", "MOVE") == "PVT_Q46" else "MOVE"
                hs_em = (kh.info or {}).get("he_so_nhanh_vs_em")
                em_tag = f" | nhanh hơn ×{float(hs_em):.1f} so với chế độ êm" if hs_em else ""
                if n_ph > 1:
                    max_mv_p = int((kh.info or {}).get("max_segments_phan", kh.n_segments))
                    self.var_banner_kh.set(
                        f"Khả thi: {st} ({n_ph} phần, max {max_mv_p} {cmd_lbl}/phần | viết {kh.thoi_gian_viet_s:.1f}s / dự kiến {kh.duration_s:.1f}s{em_tag})"
                    )
                else:
                    self.var_banner_kh.set(
                        f"Khả thi: {st} ({kh.n_segments} {cmd_lbl} | viết {kh.thoi_gian_viet_s:.1f}s / dự kiến {kh.duration_s:.1f}s{em_tag})"
                    )
                kh_color = "#15803D" if kh.ok else "#B91C1C"
        if getattr(self, "lbl_banner_kh", None) is not None:
            self.lbl_banner_kh.configure(foreground=kh_color)

        # banner "Robot thật" do Tab 5 cập nhật (_rt_cap_nhat_den)

        self._cap_nhat_dong_quy_dao()
        self.var_safety_line.set(
            f"ON={int(self.ctl.on)} | HOMED={int(self.ctl.homed)} | RUNNING={int(self.ctl.running)} "
            f"| PAUSED={int(self.ctl.paused)} | FAULTS={self.ctl.faults} | QUEUE={self.ctl.queue_estimate}"
        )

        for row_id in self.tree_joints.get_children():
            self.tree_joints.delete(row_id)
        ts = self.ctl._mods["thong_so_robot"]
        for j in range(6):
            self.tree_joints.insert(
                "",
                tk.END,
                values=(
                    f"J{j + 1}",
                    f"{self.ctl.q_enc_deg[j]:+.2f}°",
                    f"{int(self.ctl.commanded_steps[j])}",
                    f"[{ts.Q_MIN_DO[j]:.0f}°, {ts.Q_MAX_DO[j]:.0f}°]",
                ),
            )

        self.txt_ctrl_log.delete("1.0", tk.END)
        if self.ctl.logs:
            self.txt_ctrl_log.insert(tk.END, "\n".join(self.ctl.logs[-100:]) + "\n")
            self.txt_ctrl_log.see(tk.END)

    def _update_ghep_info_box(self) -> None:
        entries: List[Tuple[str, bool]] = []
        if self.quy_dao is not None:
            qd = self.quy_dao
            ik_meta = qd.meta.get("ik") or {}
            ht = self.hien_thi or {}
            ptd_len = len(ht["processed_true_dense"]) if ht.get("processed_true_dense") is not None else len(qd)
            entries.append((f"Chuỗi: '{qd.meta.get('chuoi', '')}' | Cỡ chữ (1u): {qd.meta.get('co_chu_mm')} mm", False))
            entries.append((f"Nút d1: {len(qd)} | Đã xử lý dày: {ptd_len} | Số phần: {len(qd.tach_cac_phan())}", False))
            entries.append((f"Thời lượng video QuyDao: {float(qd.t_s[-1]):.2f} s | IK lỗi: {int(ik_meta.get('failed_count', 0) or 0)}", False))
            gb = qd.meta.get("goc_but") or {}
            if gb:
                entries.append((f"Góc bút: xoay tại chỗ {gb.get('xoay_tai_cho_do', 0):g}°, đổi nhanh nhất {gb.get('do_moi_mm_max', 0):g}°/mm kéo", False))
            tl_m = (qd.meta or {}).get("ti_le_chu_viet") or {}
            if tl_m.get("bat"):
                kg_str = str(tl_m.get("kho_giay") or "FREE")
                h_cao_u = float(tl_m.get("he_so_chu_cao_u", 2.5))
                w_hs = float(tl_m.get("he_so_rong", 1.0))
                entries.append((
                    f"Tỉ lệ QĐ 31/2002 (cố định): 1u={tl_m.get('u_mm'):g}mm | cao={h_cao_u:g}u | rộng={w_hs:g}x | giấy={kg_str}",
                    False,
                ))
                entries.append((
                    f"Ô li={tl_m.get('o_li_mm'):g}mm | chữ={tl_m.get('khoang_chu_mm', 0):g} | từ={tl_m.get('khoang_tu_mm', 0):g} | dòng={tl_m.get('khoang_dong_mm', 0):g} mm",
                    False,
                ))
                recs = tl_m.get("char_records") or []
                if recs:
                    char_sz = ", ".join(
                        f"{r['raw_char']}={float(r['thuc_te_cao_mm']):.1f}mm({float(r['muc_tieu_cao_u']):g}u)"
                        for r in recs[:10]
                    )
                    entries.append((f"Chiều cao chữ: {char_sz}", False))
                if tl_m.get("khe_ho_nho_nhat_mm") is not None:
                    entries.append((
                        f"Khe hở thân chữ min: {tl_m.get('khe_ho_nho_nhat_mm')} mm ({tl_m.get('khe_ho_nho_nhat_u')}u)",
                        False,
                    ))
                cb_giay = tl_m.get("canh_bao_kho_giay") or {}
                if cb_giay.get("vua_giay") is False:
                    entries.append((f"[CẢNH BÁO KHỔ GIẤY] {cb_giay.get('thong_bao')}", True))
                cb_tv = tl_m.get("canh_bao_tam_voi") or {}
                if cb_tv.get("vuot_tam_voi"):
                    entries.append((f"[CẢNH BÁO TẦM VỚI] {cb_tv.get('thong_bao')}", True))
        if self.ke_hoach is not None:
            kh = self.ke_hoach
            entries.append(("-" * 38, False))
            cmd_lbl = "PVT Q46 (132B)" if getattr(kh, "kieu_lenh", "MOVE") == "PVT_Q46" else "MOVE (36B)"
            q_cap_kh = int(((kh.info or {}).get("bang_thong") or {}).get("queue_cap", self._spec_nguon_hien_tai().queue_cap))
            entries.append((f"Khả thi: {'ĐẠT' if kh.ok else 'KHÔNG ĐẠT'} ({kh.che_do_lap_lich} | {kh.nguon_datn}, dt={kh.dt_us_thuc_te / 1000.0:g} ms)", not kh.ok))
            entries.append((f"Lập lịch: {kh.n_points} điểm | {kh.n_segments} đoạn {cmd_lbl} (queue {q_cap_kh} ô)", bool(kh.info.get("vuot_timer4"))))
            cac_phan_info = (kh.info or {}).get("cac_phan") or []
            if len(cac_phan_info) > 1 or bool((kh.info or {}).get("chia_phan_tu_dong")):
                mv_list = [int(p.get("so_move", 0)) for p in cac_phan_info]
                dts_ms = [float(d) / 1000.0 for d in ((kh.info or {}).get("cac_dt_us") or [kh.dt_us_thuc_te])]
                entries.append((
                    f"Chia phần (nhấc bút): {len(cac_phan_info)} phần | max {kh.info.get('max_segments_phan', kh.n_segments)} {cmd_lbl}/phần | dt={dts_ms} ms | /phần={mv_list}",
                    False,
                ))
            entries.append((f"Giới hạn đỉnh: V={kh.v_max_rps:g} vòng/s ({max(kh.max_rate)} step/s), A={kh.a_max_rps2:g} vòng/s² ({max(kh.max_accel)} step/s²)", False))
            entries.append((f"Thời gian dự kiến: {kh.duration_s:.2f} s", False))
            loc_i = (kh.info or {}).get("loc_quy_dao")
            if loc_i:
                entries.append(((f"Lọc rung quỹ đạo: BẬT, nét lệch nhiều nhất {loc_i.get('lech_net_max_mm', 0):.2f} mm" if loc_i.get("bat")
                                 else "Lọc rung quỹ đạo: TẮT cho chuỗi này (xem cảnh báo)"), not loc_i.get("bat")))
            hs_em = (kh.info or {}).get("he_so_nhanh_vs_em")
            t_em = (kh.info or {}).get("thoi_gian_che_do_em_s")
            if hs_em and t_em:
                entries.append((f"  - Nhanh hơn ×{float(hs_em):.2f} so với chế độ êm (S-curve: {float(t_em):.2f} s)", False))
            entries.append((f"  - Thời gian viết (bút xuống): {kh.thoi_gian_viet_s:.2f} s", False))
            entries.append((
                f"  - Thời gian di chuyển: {kh.thoi_gian_di_chuyen_s:.2f} s "
                f"(nhấc bút d2: {kh.thoi_gian_nhac_but_s:.2f} s + nối Home d1/d3: {kh.thoi_gian_noi_home_s:.2f} s)",
                False,
            ))
            entries.append((f"  - Pha d1 / d2 / d3: {kh.phase_durations_s[0]:.2f} / {kh.phase_durations_s[1]:.2f} / {kh.phase_durations_s[2]:.2f} s", False))
            bt_m = (kh.info or {}).get("bang_thong") or {}
            if bt_m:
                u_key = "q64_underrun" if "q64_underrun" in bt_m else "q16_underrun"
                o_key = "q64_overflow" if "q64_overflow" in bt_m else "q16_overflow"
                entries.append((
                    f"UART {bt_m.get('baudrate', 460800)} baud: TX {bt_m.get('tx_util_pct')}% | RX(m2) {bt_m.get('rx_util_pct_mode2')}% | Q{q_cap_kh} underrun={bt_m.get(u_key, 0)}, overflow={bt_m.get(o_key, 0)}",
                    not bool(bt_m.get("ok", True)),
                ))
            orc_m = (kh.info or {}).get("oracle_c") or {}
            if orc_m.get("available"):
                dll_name = "v461_oracle.dll" if kh.nguon_datn == "v461" else "move_oracle.dll"
                entries.append((f"Oracle C {dll_name}: {orc_m.get('so_loi', 0)} lỗi {cmd_lbl}", not bool(orc_m.get("ok", True))))
            for iss in kh.issues:
                entries.append((f"[LỖI] {iss}", True))
            for warn in kh.warnings:
                entries.append((f"[CẢNH BÁO] {warn}", False))
        self.txt_ghep_info.delete("1.0", tk.END)
        for text_line, is_red in entries:
            if is_red:
                self.txt_ghep_info.insert(tk.END, text_line + "\n", "warn_red")
            else:
                self.txt_ghep_info.insert(tk.END, text_line + "\n")

    def on_tao_va_xem(self) -> Optional[QuyDao]:
        try:
            ok_in, vals, remedies = self.kiem_tra_dau_vao(cap_nhat_ket_luan=True)
            if not ok_in:
                err_msg = "; ".join(self.input_errors.values())
                self._set_step_status(2, "fail")
                self._set_step_status(3, "idle")
                self._set_step_status(4, "idle")
                if self._raise_errors:
                    raise ValueError(err_msg)
                return None

            chuoi = vals["chuoi"]
            co_chu = float(vals["co_chu_mm"])
            he_so_rong = float(vals["he_so_rong"])
            kc_chu = vals["kc_chu"]
            kc_tu = vals["kc_tu"]
            kc_dong = vals["kc_dong"]
            vx = vals["giay_x"]
            vy = vals["giay_y"]
            vz = vals["giay_z"]
            vi_tri: Dict[str, Any] = {"kho_giay": "FREE"}
            if vx is not None:
                vi_tri["x_mm"] = vx
            if vy is not None:
                vi_tri["y_mm"] = vy
            if vz is not None:
                vi_tri["z_mm"] = vz

            ver = self._selected_xla_version()
            nguon_eff = self._selected_nguon_datn()
            cfg_tl: Dict[str, Any] = {
                "ti_le_chu_viet": True,
                "he_so_rong": he_so_rong,
                "phien_ban_xu_ly_anh": ver,
                "nguon_datn": nguon_eff,
            }
            if kc_chu is not None:
                cfg_tl["khoang_chu_mm"] = float(kc_chu)
            if kc_tu is not None:
                cfg_tl["khoang_tu_mm"] = float(kc_tu)
            if kc_dong is not None:
                cfg_tl["khoang_dong_mm"] = float(kc_dong)

            self.quy_dao, self.hien_thi = tao_quy_dao_kem_hien_thi(
                chuoi,
                co_chu_mm=co_chu,
                khoang_chu=float(kc_chu) if kc_chu is not None else 0.3 * co_chu,
                khoang_dong=float(kc_dong) if kc_dong is not None else 5.0 * co_chu,
                vi_tri_giay=vi_tri,
                cfg=cfg_tl,
            )
            self.ke_hoach = None
            self._chu_da_tao = (self.var_chuoi.get().strip(), self.var_co_chu.get().strip())
            ik_ok = bool((self.quy_dao.meta.get("ik") or {}).get("ok", True))
            tv_ok = not bool(((self.quy_dao.meta.get("ti_le_chu_viet") or {}).get("canh_bao_tam_voi") or {}).get("vuot_tam_voi"))
            self._set_step_status(2, "ok" if (ik_ok and tv_ok) else "fail")
            self._set_step_status(3, "idle")
            self._set_step_status(4, "idle")
            self._populate_b1_b3x_table()
            self._draw_ghep_chu_plot()
            self._update_ghep_info_box()
            self._refresh_status_views()
            return self.quy_dao
        except Exception as exc:
            self._set_step_status(2, "fail")
            self._set_ket_luan("fail", f"KHÔNG ĐẠT (Bước 2 — Tạo quỹ đạo): {exc}\nCách sửa: Kiểm tra lại chuỗi chữ, cỡ chữ hoặc tọa độ tâm giấy.")
            self._show_error("Lỗi Tạo & xem", exc)
            return None

    def _selected_plan_mode_code(self) -> str:
        plan_sel = self.var_plan_mode.get()
        if plan_sel == self.PLAN_FAST_LABEL:
            return "viet_nhanh_nhat"
        if plan_sel == self.PLAN_SMOOTH_LABEL:
            return "em_hon"
        if plan_sel == self.PLAN_MOVE_SAFE_LABEL:
            return "move_an_toan"
        if plan_sel == self.PLAN_EXCEL_LABEL:
            return "excel_cycle"
        if plan_sel == self.PLAN_TOPP_LABEL:
            return "topp_thu_nghiem"
        if "Cân bằng" in str(plan_sel):
            return "can_bang"
        return "fit_timing"

    def on_kiem_tra_kha_thi(self) -> Optional[KeHoachChay]:
        try:
            ok_in, vals, _ = self.kiem_tra_dau_vao(cap_nhat_ket_luan=True)
            if not ok_in:
                self._set_step_status(3, "fail")
                if self._raise_errors:
                    raise ValueError("; ".join(self.input_errors.values()))
                return None

            if self.quy_dao is None:
                if self.on_tao_va_xem() is None:
                    return None
            assert self.quy_dao is not None
            spacing = float(vals["spacing"])
            v_rps = float(vals["vmax_rps"])
            a_rps2 = float(vals["amax_rps2"])
            che_do = self._selected_plan_mode_code()
            nguon_eff = self._selected_nguon_datn()

            self.ke_hoach = kiem_tra_quy_dao(
                self.quy_dao,
                spacing_mm=spacing,
                v_max_rps=v_rps,
                a_max_rps2=a_rps2,
                che_do_lap_lich=che_do,
                nguon_datn=nguon_eff,
            )
            self._set_step_status(3, "ok" if self.ke_hoach.ok else "fail")
            self._set_step_status(4, "idle")
            self._update_limits_hint()
            self._update_ghep_info_box()
            self._refresh_status_views()
            return self.ke_hoach
        except Exception as exc:
            self._set_step_status(3, "fail")
            self._set_ket_luan("fail", f"KHÔNG ĐẠT (Bước 3 — Khả thi): {exc}\nCách sửa: Giảm cỡ chữ, chia dòng hoặc kiểm tra V/A trong Nâng cao.")
            self._show_error("Lỗi Kiểm tra khả thi", exc)
            return None

    def _confirm_dangerous_action(self, title: str, message: str) -> bool:
        if getattr(self, "_auto_confirm_for_capture", False):
            return True
        return bool(messagebox.askyesno(title, message, icon="warning", default="no"))

    def on_chay_kiem_tra_day_du(self) -> Dict[str, Any]:
        """Luồng 1 nút cho người mới: Bước 1 (đầu vào) -> Bước 2 (Tạo & xem) -> Bước 3 (Khả thi) -> Bước 4 (Mô phỏng LQR 3 chế độ)."""
        self.ket_luan_day_du = {"ok": False, "failed_step": None, "reasons": [], "remedies": []}

        # Bước 1: Kiểm tra đầu vào
        ok_in, vals, remedies_in = self.kiem_tra_dau_vao(cap_nhat_ket_luan=True)
        if not ok_in:
            self._set_step_status(2, "idle")
            self._set_step_status(3, "idle")
            self._set_step_status(4, "idle")
            self.ket_luan_day_du = {
                "ok": False,
                "failed_step": 1,
                "reasons": list(self.input_errors.values()),
                "remedies": remedies_in,
                "text": self.var_ket_luan.get(),
            }
            return dict(self.ket_luan_day_du)

        # Bước 2: Tạo & xem
        qd = self.on_tao_va_xem()
        if qd is None:
            self.ket_luan_day_du = {
                "ok": False,
                "failed_step": 2,
                "reasons": ["Không tạo được quỹ đạo."],
                "remedies": ["Kiểm tra chuỗi ký tự và cỡ chữ."],
                "text": self.var_ket_luan.get(),
            }
            return dict(self.ket_luan_day_du)

        ik_meta = qd.meta.get("ik") or {}
        tl_meta = (qd.meta.get("ti_le_chu_viet") or {})
        cb_tv = tl_meta.get("canh_bao_tam_voi") or {}
        reasons_2: List[str] = []
        remedies_2: List[str] = []
        if cb_tv.get("vuot_tam_voi"):
            u_mx = float(cb_tv.get("u_max_vua_tam_voi_mm", 0.0) or 0.0)
            reasons_2.append(f"Vượt tầm với robot (cỡ tối đa vừa tầm là {u_mx:.1f} mm).")
            remedies_2.append(f"Giảm 'Chiều cao chữ' xuống <= {u_mx:.0f} mm hoặc xuống dòng ngắn hơn.")
        if not bool(ik_meta.get("ok", True)):
            reasons_2.append(f"IK lỗi {int(ik_meta.get('failed_count', 0))} điểm.")
            remedies_2.append("Giảm chiều cao chữ hoặc đưa Tâm giấy X/Y về gần (400, 0) mm trong mục Nâng cao.")
        if self.hien_thi and self.hien_thi.get("dat_c6_v31") is False:
            ly_do_c6 = [str(x) for x in (self.hien_thi.get("ly_do_c6_v31") or []) if str(x).strip()]
            reasons_2.append(f"Kiểm toán C6/V31 không đạt ({'; '.join(ly_do_c6) or 'vượt ngưỡng B1 Z / B3x'}).")
            remedies_2.append("Tăng chiều cao chữ, giữ Chiều rộng chữ = 1,0 hoặc chọn XLA V42.5 trong mục Nâng cao.")
        if reasons_2:
            self._set_step_status(2, "fail")
            self._set_step_status(3, "idle")
            self._set_step_status(4, "idle")
            txt = f"KHÔNG ĐẠT (Bước 2 — Ghép chữ & IK): {' '.join(reasons_2)}\nCách sửa: {' '.join(remedies_2)}"
            self._set_ket_luan("fail", txt)
            self.ket_luan_day_du = {"ok": False, "failed_step": 2, "reasons": reasons_2, "remedies": remedies_2, "text": txt}
            return dict(self.ket_luan_day_du)
        self._set_step_status(2, "ok")

        # Bước 3: Kiểm tra khả thi
        kh = self.on_kiem_tra_kha_thi()
        if kh is None or not kh.ok:
            reasons_3 = list(kh.issues) if kh is not None and kh.issues else ["Lập lịch thất bại."]
            remedies_3: List[str] = []
            if kh is not None and kh.info.get("vuot_timer4"):
                remedies_3.append("Hãy mở 'Nâng cao' đổi bộ lập lịch hoặc viết chuỗi ngắn hơn.")
            else:
                remedies_3.append("Mở 'Nâng cao' kiểm tra lại V/A hoặc chọn bộ lập lịch 'Êm hơn'.")
            self._set_step_status(3, "fail")
            self._set_step_status(4, "idle")
            txt = f"KHÔNG ĐẠT (Bước 3 — Khả thi): {'; '.join(reasons_3)}\nCách sửa: {' '.join(remedies_3)}"
            self._set_ket_luan("fail", txt)
            self.ket_luan_day_du = {"ok": False, "failed_step": 3, "reasons": reasons_3, "remedies": remedies_3, "text": txt}
            return dict(self.ket_luan_day_du)
        self._set_step_status(3, "ok")
        import gc
        gc.collect()

        # Bước 4: Mô phỏng LQR 3 chế độ (gọi nguyên vẹn hàm on_mo_phong_3_che_do)
        sim_m = self.on_mo_phong_3_che_do()
        if not sim_m:
            self._set_step_status(4, "fail")
            txt = "KHÔNG ĐẠT (Bước 4 — Mô phỏng LQR): Không chạy được mô phỏng 3 chế độ.\nCách sửa: Kiểm tra RAM trống hoặc thu ngắn chuỗi chữ."
            self._set_ket_luan("fail", txt)
            self.ket_luan_day_du = {"ok": False, "failed_step": 4, "reasons": ["Mô phỏng lỗi"], "remedies": ["Thử chuỗi ngắn hơn"], "text": txt}
            return dict(self.ket_luan_day_du)

        self._set_step_status(4, "ok")
        rms_0 = sim_m["KHONG"]["metrics"].get("TCP_RMS_mm")
        rms_q = sim_m["LQG"]["metrics"].get("TCP_RMS_mm")
        ver = str((qd.meta or {}).get("phien_ban_xu_ly_anh") or self._selected_xla_version())
        sim_note = (
            f"TCP RMS: KHÔNG={rms_0:.4f} mm | LQG={rms_q:.4f} mm"
            if (rms_0 is not None and rms_q is not None)
            else "Mô phỏng xong"
        )
        n_ph = int((kh.info or {}).get("so_phan", 1) or 1)
        cmd_lbl = "PVT Q46" if getattr(kh, "kieu_lenh", "MOVE") == "PVT_Q46" else "MOVE"
        part_txt = (
            f"chia {n_ph} phần (max {kh.info.get('max_segments_phan', kh.n_segments)} {cmd_lbl}/phần, dt={(kh.dt_us_thuc_te / 1000.0):g} ms)"
            if n_ph > 1
            else f"{kh.n_segments} {cmd_lbl} (dt={(kh.dt_us_thuc_te / 1000.0):g} ms)"
        )
        hs_em = (kh.info or {}).get("he_so_nhanh_vs_em")
        t_em = (kh.info or {}).get("thoi_gian_che_do_em_s")
        nhanh_txt = (
            f" — nhanh hơn ×{float(hs_em):.2f} so với chế độ êm ({float(t_em):.1f}s)"
            if (hs_em and t_em)
            else ""
        )
        txt = (
            f"ĐẠT TOÀN BỘ ({kh.nguon_datn}, XLA {ver}): '{qd.meta.get('chuoi', '')}' (a={qd.meta.get('co_chu_mm'):g} mm) — "
            f"{part_txt}, viết {kh.thoi_gian_viet_s:.1f}s / dự kiến {kh.duration_s:.1f}s{nhanh_txt}. "
            f"{sim_note}.\n"
            f"Bước tiếp theo: Bấm 'Xuất Excel...' để lưu file hoặc sang Tab 2/3 để kiểm tra chi tiết (đang GIẢ LẬP - an toàn)."
        )
        self._set_ket_luan("ok", txt)
        self.ket_luan_day_du = {
            "ok": True,
            "failed_step": None,
            "ver": ver,
            "n_segments": kh.n_segments,
            "duration_s": kh.duration_s,
            "he_so_nhanh_vs_em": hs_em,
            "thoi_gian_che_do_em_s": t_em,
            "tcp_rms_khong_mm": rms_0,
            "tcp_rms_lqg_mm": rms_q,
            "text": txt,
        }
        return dict(self.ket_luan_day_du)

    def xuat_excel_chuoi_hien_tai(
        self,
        dest_path: Path,
        *,
        che_do_lap_lich_cot_t: Optional[str] = None,
    ) -> Dict[str, Any]:
        """Xuất QuyDao của chuỗi đang nhập ra 1 file `.xlsx` cấu trúc QUY_DAO 7 cột."""
        from tich_hop.a_ghep_chu.xuat_excel import xuat_quydao_ra_xlsx

        if self.quy_dao is None:
            if self.on_tao_va_xem() is None:
                raise RuntimeError("Không tạo được quỹ đạo để xuất Excel.")
        assert self.quy_dao is not None
        ok_in, vals, _ = self.kiem_tra_dau_vao(cap_nhat_ket_luan=False)
        spec_xl = self._spec_nguon_hien_tai()
        v_rps = float(vals["vmax_rps"]) if ok_in else float(max(spec_xl.safe_motor_rps))
        a_rps2 = float(vals["amax_rps2"]) if ok_in else float(max(spec_xl.safe_motor_accel_rps2))
        mode_t = che_do_lap_lich_cot_t
        if mode_t is None and self.var_excel_theo_lap_lich.get():
            mode_t = self._selected_plan_mode_code()
        res = xuat_quydao_ra_xlsx(
            self.quy_dao,
            Path(dest_path),
            che_do_lap_lich_cot_t=mode_t,
            v_max_rps=v_rps,
            a_max_rps2=a_rps2,
            nguon_datn=spec_xl.nguon,
            thoi_gian_thuc_10ms=bool(self.var_excel_thoi_gian_thuc.get()),
        )
        self._last_excel_export = res
        self._set_step_status(5, "ok")
        mode_msg = f", cột t theo '{mode_t}'" if res.get("che_do_lap_lich_cot_t") else ""
        krpy = res.get("kiem_rpy_dau_but") or {}
        rpy_msg = (f" RPY đầu bút ĐẠT: lệch hướng {krpy['lech_huong_deg']:.1e}°, lệch vị trí {krpy['lech_vi_tri_mm']:.1e} mm."
                   if "lech_huong_deg" in krpy else "")
        self._set_ket_luan(
            "ok",
            f"ĐẠT Bước 5 — Đã xuất Excel chuỗi '{self.quy_dao.meta.get('chuoi', '')}': {dest_path} "
            f"({res['rows']} dòng{mode_msg}, sai lệch đọc ngược <= {res['max_xyz_mm']:.2e} mm).{rpy_msg}",
        )
        return res

    def xuat_bo_excel_hien_tai(
        self,
        out_dir: Path,
        *,
        tokens: Optional[List[str]] = None,
        tao_zip: bool = True,
        kiem_c6_day_du: bool = True,
        che_do_lap_lich_cot_t: Optional[str] = None,
    ) -> Dict[str, Any]:
        """Xuất bộ Excel 34 ký tự (hoặc tập con) theo cỡ chữ đang nhập trên Tab 1."""
        from tich_hop.a_ghep_chu.xuat_excel import xuat_bo_excel_theo_co_chu

        ok_in, vals, remedies = self.kiem_tra_dau_vao(cap_nhat_ket_luan=True)
        if not ok_in:
            self._set_step_status(5, "fail")
            raise ValueError("; ".join(self.input_errors.values()))
        mode_t = che_do_lap_lich_cot_t
        if mode_t is None and self.var_excel_theo_lap_lich.get():
            mode_t = self._selected_plan_mode_code()
        res = xuat_bo_excel_theo_co_chu(
            out_dir=Path(out_dir),
            co_chu_mm=float(vals["co_chu_mm"]),
            he_so_rong=float(vals["he_so_rong"]),
            phien_ban=self._selected_xla_version(),
            nguon_datn=self._selected_nguon_datn(),
            tokens=tokens,
            tao_zip=tao_zip,
            kiem_c6_day_du=kiem_c6_day_du,
            che_do_lap_lich_cot_t=mode_t,
            v_max_rps=float(vals["vmax_rps"]),
            a_max_rps2=float(vals["amax_rps2"]),
            thoi_gian_thuc_10ms=bool(self.var_excel_thoi_gian_thuc.get()),
        )
        self._last_excel_export = res
        self._set_step_status(5, "ok" if res["ok"] else "fail")
        if res["ok"]:
            self._set_ket_luan(
                "ok",
                f"ĐẠT Bước 5 — Đã xuất bộ Excel {res['passed']}/{res['total']} ký tự "
                f"(a={res['co_chu_mm']:g} mm, XLA {res['phien_ban']}) tại: {res['out_dir']}",
            )
        else:
            self._set_ket_luan(
                "fail",
                f"KHÔNG ĐẠT Bước 5 — Bộ Excel đạt {res['passed']}/{res['total']}. "
                f"Xem chi tiết trong {res['csv_path']}.",
            )
        return res

    def on_xuat_excel(self) -> Optional[Dict[str, Any]]:
        """Nút 'Xuất Excel...': cho chọn xuất 1 file chuỗi hiện tại hoặc cả bộ 34 ký tự theo cỡ chữ."""
        try:
            ok_in, vals, _ = self.kiem_tra_dau_vao(cap_nhat_ket_luan=True)
            if not ok_in:
                self._set_step_status(5, "fail")
                return None

            choice = messagebox.askyesnocancel(
                "Xuất Excel quỹ đạo (cấu trúc QUY_DAO 7 cột)",
                "Chọn kiểu xuất Excel:\n"
                "- Chọn 'Yes' (Có): Xuất quỹ đạo CHUỖI HIỆN TẠI thành 1 file .xlsx.\n"
                "- Chọn 'No' (Không): Xuất CẢ BỘ 34 KÝ TỰ theo cỡ chữ đang nhập (mất ~2 phút).\n"
                "- Chọn 'Cancel' (Hủy): Thoát không xuất.",
            )
            if choice is None:
                return None
            default_dir = TOOL_ROOT / "ket_qua"
            default_dir.mkdir(parents=True, exist_ok=True)
            if choice is True:
                fn = filedialog.asksaveasfilename(
                    title="Lưu file Excel quỹ đạo (QUY_DAO 7 cột)",
                    initialdir=str(default_dir),
                    initialfile=f"quydao_{vals['chuoi'] or 'chu'}_co{vals['co_chu_mm']:g}.xlsx",
                    defaultextension=".xlsx",
                    filetypes=[("Excel Workbook", "*.xlsx")],
                )
                if not fn:
                    return None
                res = self.xuat_excel_chuoi_hien_tai(Path(fn))
                from tich_hop.c_kiem_an_toan.kiem_rpy_dau_but import tom_tat as _tt_rpy
                krpy = res.get("kiem_rpy_dau_but") or {}
                messagebox.showinfo(
                    "Xuất Excel thành công",
                    f"Đã xuất file: {res['path']}\nSố dòng: {res['rows']} | Sheet: {res['sheet_name']}\nSai lệch đọc ngược max: {res['max_xyz_mm']:.2e} mm"
                    + (f"\n{_tt_rpy(krpy)}" if krpy else ""),
                )
                return res

            folder = filedialog.askdirectory(
                title=f"Chọn thư mục lưu bộ 34 file Excel (cỡ chữ a={vals['co_chu_mm']:g} mm)",
                initialdir=str(default_dir),
            )
            if not folder:
                return None
            out_dir = Path(folder) / f"bo_excel_co{vals['co_chu_mm']:g}_{self._selected_xla_version()}"
            res = self.xuat_bo_excel_hien_tai(out_dir, tao_zip=True, kiem_c6_day_du=True)
            messagebox.showinfo(
                "Xuất bộ Excel hoàn tất",
                f"Đã xuất {res['passed']}/{res['total']} ký tự (XLA {res['phien_ban']}, a={res['co_chu_mm']:g} mm).\n"
                f"Báo cáo kiểm: {res['csv_path']}\nFile nén ZIP: {res.get('zip_path') or 'Không'}",
            )
            return res
        except Exception as exc:
            self._set_step_status(5, "fail")
            self._set_ket_luan("fail", f"KHÔNG ĐẠT Bước 5 (Xuất Excel): {exc}")
            self._show_error("Lỗi Xuất Excel", exc)
            return None

    def kiem_rpy_file_excel(self, path: Path) -> Dict[str, Any]:
        """20/12 Claude: kiểm roll/pitch/yaw đầu bút của một file Excel đã có (không sửa file)."""
        from tich_hop.c_kiem_an_toan.kiem_rpy_dau_but import kiem_file_excel, tom_tat
        q = None
        if self.quy_dao is not None and self.quy_dao.q_deg is not None:
            q = self.quy_dao.q_deg
        try:
            kq = kiem_file_excel(Path(path), nguon_datn=self._spec_nguon_hien_tai().nguon)
        except Exception:
            kq = kiem_file_excel(Path(path), q_deg=q, nguon_datn=self._spec_nguon_hien_tai().nguon)
        if not kq.get("dat") and "lech_huong_deg" not in kq and q is not None:
            kq = kiem_file_excel(Path(path), q_deg=q, nguon_datn=self._spec_nguon_hien_tai().nguon)
        self._set_ket_luan("ok" if kq.get("dat") else "fail", f"{Path(path).name}: {tom_tat(kq)}")
        return kq

    def on_kiem_rpy_file(self) -> Optional[Dict[str, Any]]:
        try:
            fn = filedialog.askopenfilename(
                title="Chọn file Excel quỹ đạo để kiểm roll/pitch/yaw đầu bút",
                initialdir=str(TOOL_ROOT / "ket_qua"),
                filetypes=[("Excel Workbook", "*.xlsx")],
            )
            if not fn:
                return None
            kq = self.kiem_rpy_file_excel(Path(fn))
            from tich_hop.c_kiem_an_toan.kiem_rpy_dau_but import tom_tat
            (messagebox.showinfo if kq.get("dat") else messagebox.showwarning)(
                "Kiểm roll/pitch/yaw đầu bút",
                f"{Path(fn).name}\n{tom_tat(kq)}\n\nQuy ước: x y z (mm) trong base robot (Z lên); "
                "R = Rz(rz)·Ry(ry)·Rx(rx); đầu bút = khung 6, trục bút +Z6.",
            )
            return kq
        except Exception as exc:
            self._show_error("Lỗi kiểm RPY đầu bút", exc)
            return None

    def on_gui_va_chay(self, log_path: Optional[Path] = None, *, confirm: bool = True) -> Optional[Dict[str, Any]]:
        try:
            if self.ke_hoach is None:
                if self.on_kiem_tra_kha_thi() is None:
                    return None
            assert self.ke_hoach is not None
            if not self.ke_hoach.ok:
                raise RuntimeError("Kế hoạch chưa đạt kiểm tra khả thi: " + "; ".join(self.ke_hoach.issues))

            if confirm:
                mode_env = "GIẢ LẬP (an toàn, không mở COM)" if self.ctl.gia_lap else f"COM THẬT ({self.var_com_port.get() or self.ctl.port_name})"
                chuoi_txt = (self.quy_dao.meta.get("chuoi", "") if self.quy_dao is not None else "")
                cmd_dlg = "PVT Q46" if getattr(self.ke_hoach, "kieu_lenh", "MOVE") == "PVT_Q46" else "MOVE"
                msg = (
                    f"Xác nhận ARM & Gửi lệnh {cmd_dlg} chạy quỹ đạo '{chuoi_txt}'?\n\n"
                    f"- Môi trường: {mode_env}\n"
                    f"- Nguồn: {self.ke_hoach.nguon_datn} | Số đoạn {cmd_dlg}: {self.ke_hoach.n_segments} | Tổng thời gian: {self.ke_hoach.duration_s:.1f} s\n"
                    f"- Chế độ STM32: {self.ctl.ctrl_mode} ({CHE_DO.get(self.ctl.ctrl_mode, '')}) | "
                    f"{'Áp dụng' if self.ctl.ctrl_ap_dung else 'Quan sát'}\n\n"
                    "Nếu chạy robot thật, hãy kiểm tra E-Stop và chắc chắn đã chạy khô an toàn!"
                )
                if not self._confirm_dangerous_action("Xác nhận ARM & Chạy robot", msg):
                    return None

            if self.ctl.gia_lap and not self.ctl.connected:
                self.ctl.ket_noi_gia_lap()
                self.ctl.bat_dong_co(True)
                self.ctl.ve_home()
            res = self.ctl.gui_va_chay(self.ke_hoach, log_path=log_path)
            self._refresh_status_views()
            return res
        except Exception as exc:
            self._show_error("Lỗi Gửi & chạy", exc)
            return None

    def _on_toggle_gia_lap(self) -> None:
        if self.ctl.connected:
            self.ctl.ngat_ket_noi()
        self.ctl.gia_lap = bool(self.var_gia_lap.get())
        self._refresh_status_views()

    def on_refresh_com(self) -> None:
        ports = liet_ke_cong_com()
        self.cmb_com["values"] = ports
        if ports and not self.var_com_port.get():
            self.var_com_port.set(ports[0])

    def on_ket_noi(self) -> None:
        try:
            self.ctl.gia_lap = bool(self.var_gia_lap.get())
            if not self.ctl.gia_lap and self._bang_stm32_dang_mo():
                raise RuntimeError(
                    "Bảng STM32 đầy đủ (Tab 5) đang mở và giữ quyền cổng COM. "
                    "Đóng bảng trước khi kết nối COM thật ở Tab 2/4 (một cổng COM, một chủ)."
                )
            if self.ctl.gia_lap:
                self.ctl.ket_noi_gia_lap()
            else:
                baud = int(round(float(self.var_baud.get().strip() or DEFAULT_BAUDRATE)))
                self.ctl.ket_noi_com(self.var_com_port.get(), baud)
            self._refresh_status_views()
        except Exception as exc:
            self._show_error("Lỗi kết nối", exc)

    def on_ngat_ket_noi(self) -> None:
        self.ctl.ngat_ket_noi()
        self.last_lqg_status = None
        if hasattr(self, "var_ctrl_ap_dung"):
            self.var_ctrl_ap_dung.set(0)
        if hasattr(self, "rb_ctrl_ap_dung_1"):
            self.rb_ctrl_ap_dung_1.configure(state="disabled", text="1 Áp dụng (khóa)")
        if hasattr(self, "lbl_fw_lenh15_mode"):
            self.lbl_fw_lenh15_mode.configure(text="Firmware v461+LENH15: chỉ quan sát", foreground="#9A3412")
        if hasattr(self, "var_lqg_safety_status"):
            self.var_lqg_safety_status.set(
                "An toàn 0x96: đã ngắt (ALARM=0x00 | IWDG=? | Giảm tốc mất LL=? | Vòng kín=? | Tự ngắt=? | Dư bù=? | Mất LL=0)"
            )
        self._refresh_status_views()

    def on_enable(self, enable: bool) -> None:
        try:
            self.ctl.bat_dong_co(enable)
            self._refresh_status_views()
        except Exception as exc:
            self._show_error("Lỗi ON/OFF", exc)

    def on_home(self) -> None:
        try:
            self.ctl.ve_home()
            self._refresh_status_views()
        except Exception as exc:
            self._show_error("Lỗi HOME", exc)

    def on_pause(self) -> None:
        try:
            self.ctl.tam_dung()
            self._refresh_status_views()
        except Exception as exc:
            self._show_error("Lỗi PAUSE", exc)

    def on_resume(self) -> None:
        try:
            self.ctl.tiep_tuc()
            self._refresh_status_views()
        except Exception as exc:
            self._show_error("Lỗi RESUME", exc)

    def on_stop(self) -> None:
        try:
            self.ctl.dung_khan_cap()
            self._refresh_status_views()
        except Exception as exc:
            self._show_error("Lỗi STOP", exc)

    def _cap_nhat_trang_thai_an_toan_0x96(self, st: Dict[str, Any]) -> None:
        has_ext = bool(st.get("has_safety_ext", False))
        is_img_b = bool(st.get("image_b", False))
        alm = int(st.get("alarm_trip_mask", 0))
        iwdg_txt = ("BẬT" if st.get("iwdg_enabled") else "TẮT") if has_ext else "?(70B)"
        cl_en = bool(st.get("commloss_decel_enabled", False))
        cl_act = bool(st.get("commloss_decel_active", False))
        cl_txt = ("ĐANG GIẢM TỐC" if cl_act else ("BẬT" if cl_en else "TẮT")) if has_ext else "?(70B)"
        img_txt = "Vòng kín: cho phép" if is_img_b else ("Vòng kín: khóa (firmware cũ)" if has_ext else "70B cũ")
        trip_txt = "ĐÃ NGẮT" if st.get("closed_loop_tripped") else "KHÔNG"
        res_txt = "CÒN DƯ BÙ" if st.get("residual_comp") else "0"
        cl_cnt = int(st.get("commloss_events", 0))
        self.var_lqg_safety_status.set(
            f"An toàn 0x96: ALARM=0x{alm:02X} | IWDG={iwdg_txt} | Giảm tốc mất LL={cl_txt} | "
            f"{img_txt} | Tự ngắt={trip_txt} | Dư bù={res_txt} | Mất LL={cl_cnt}"
        )
        if is_img_b:
            self.rb_ctrl_ap_dung_1.configure(state="normal", text="1 Áp dụng (bù thật)")
            self.lbl_fw_lenh15_mode.configure(
                text="Firmware cho phép vòng kín (cần xác nhận)",
                foreground="#166534",
            )
        else:
            self.var_ctrl_ap_dung.set(0)
            self.rb_ctrl_ap_dung_1.configure(state="disabled", text="1 Áp dụng (khóa)")
            self.lbl_fw_lenh15_mode.configure(
                text="Firmware v461+LENH15: chỉ quan sát",
                foreground="#9A3412",
            )

    def on_gui_ctrl_mode(self, *, confirm: bool = True) -> Optional[bytes]:
        try:
            mode_i = int(self.var_ctrl_mode.get())
            ap_i = int(self.var_ctrl_ap_dung.get())
            if ap_i != 0:
                is_img_b = bool((self.last_lqg_status or {}).get("image_b", False)) and bool(
                    getattr(self.ctl, "fw_cho_phep_ap_dung", False)
                )
                if not is_img_b:
                    self.var_ctrl_ap_dung.set(0)
                    raise ValueError(
                        "Firmware v461+LENH15 chỉ cho phép chế độ quan sát (apply=0). "
                        "Chỉ mở khóa apply=1 khi firmware báo cho phép vòng kín qua 0x96[71] bit 4."
                    )
                if mode_i not in (1, 3):
                    self.var_ctrl_ap_dung.set(0)
                    raise ValueError("Không thể bật apply=1 với mode=0 (KHÔNG). Hãy chọn LQR hoặc LQG.")
                if confirm:
                    ok = messagebox.askyesno(
                        "Xác nhận bật vòng kín LQR/LQG (bù xung thật)",
                        "CẢNH BÁO AN TOÀN VÒNG KÍN:\n"
                        f"• Sẽ gửi lệnh 0x30 [mode={mode_i}, apply=1] cho phép firmware bù xung thực tế (CAP=2,4,5,4,4,1 bước/ms).\n"
                        "• Mọi lần chạy PVT khi apply=1 sẽ tự động nối 300 ms đứng yên ở cuối để kéo bù về 0.\n"
                        "• Chỉ tiếp tục nếu đang giám sát robot thật (hoặc GIẢ LẬP) và sẵn sàng STOP khẩn cấp.\n\n"
                        "Bạn có chắc chắn muốn bật apply=1?",
                    )
                    if not ok:
                        self.var_ctrl_ap_dung.set(0)
                        return None
            if self._selected_nguon_datn() == "v461":
                frame = self.ctl.dat_che_do_dieu_khien_v461(
                    mode_i,
                    ap_i,
                    cho_phep_ap_dung=(ap_i == 1),
                )
            else:
                frame = self.ctl.dat_che_do_dieu_khien(mode_i, ap_i)
            self._refresh_status_views()
            return frame
        except Exception as exc:
            self._show_error("Bị chặn đổi chế độ", exc)
            return None

    def on_doc_trang_thai_lqg(self) -> Optional[Dict[str, Any]]:
        try:
            if self.ctl.gia_lap:
                self.ctl.ctrl_mode = int(self.var_ctrl_mode.get())
                if not bool((self.last_lqg_status or {}).get("image_b", False)):
                    self.ctl.ctrl_ap_dung = 0
            st = self.ctl.doc_trang_thai_lqg_v461(
                sim_plot_results=self.sim_plot_results,
                sim_metrics=self.sim_metrics,
                gia_lap_anh_b=bool(getattr(self, "_gia_lap_anh_b", False)),
            )
            self.last_lqg_status = st
            max_u_mrad = max(abs(float(x)) for x in st["u"]) * 1000.0
            max_eq_mrad = max(abs(float(x)) for x in st["e_q"]) * 1000.0
            sum_hold = sum(abs(int(x)) for x in st["hold"])
            tag_sim = "GIẢ LẬP" if st.get("gia_lap") else "COM"
            max_us = float(st.get("max_us", float(st["max_cycles"]) / 550.0))
            self.var_lqg_fw_status.set(
                f"0x96 [{tag_sim}]: {st['mode_name']} (apply={st['apply']}) | tick={st['tick']} | "
                f"cyc={st['max_cycles']} ({max_us:.1f}us) | max|u|={max_u_mrad:.2f}mrad | |hold|={sum_hold} | max|e_q|={max_eq_mrad:.2f}mrad"
            )
            self._cap_nhat_trang_thai_an_toan_0x96(st)
            self._refresh_status_views()
            return st
        except Exception as exc:
            self._show_error("Lỗi đọc trạng thái LQG (0x31/0x96)", exc)
            return None

    def on_don_ban_cu(self) -> str:
        """C55: bỏ bộ nhớ đệm, Excel tạm, sao lưu firmware cũ do tool tự tạo. Đợi khi robot không chạy."""
        b = self.bang_stm32 if self._bang_stm32_dang_mo() else None
        if self._nap_ban or (b is not None and b.dang_chay()):
            self.root.after(60000, self.on_don_ban_cu)
            return ""
        from tich_hop.dung_chung.don_ban_cu import don_ban_cu
        t = don_ban_cu()
        if t:
            self._nhat_ky(t)
        return t

    def on_mo_thu_muc_ket_qua(self) -> Path:
        kq_dir = TOOL_ROOT / "ket_qua"
        kq_dir.mkdir(parents=True, exist_ok=True)
        try:
            if hasattr(os, "startfile"):
                os.startfile(str(kq_dir))  # type: ignore[attr-defined]
        except Exception as exc:
            self._show_error("Không mở được thư mục kết quả", exc)
        return kq_dir

    def on_mo_huong_dan_nhanh(self) -> tk.Toplevel:
        if self._help_win is not None:
            try:
                if self._help_win.winfo_exists():
                    self._help_win.lift()
                    self._help_win.focus_force()
                    return self._help_win
            except tk.TclError:
                self._help_win = None

        win = tk.Toplevel(self.root)
        win.title("Hướng dẫn nhanh 5 bước — TOOL TÍCH HỢP 6-DOF")
        win.geometry("760x500")
        win.transient(self.root)
        self._help_win = win

        frm = ttk.Frame(win, padding=10)
        frm.pack(fill=tk.BOTH, expand=True)

        ttk.Label(
            frm,
            text="QUY TRÌNH 5 BƯỚC DỄ DÙNG (GIẢ LẬP an toàn | DATN v461 4000 ppr + PVT Q46 + XLA V42.5)",
            font=("TkDefaultFont", 11, "bold"),
            foreground="#1E3A8A",
        ).pack(anchor=tk.W, pady=(0, 6))

        cv = tk.Canvas(frm, height=130, bg="#F8FAFC", highlightthickness=1, highlightbackground="#CBD5E1")
        cv.pack(fill=tk.X, pady=(0, 8))
        steps_vis = [
            ("1. Nhập chữ\n& cỡ chữ (a/o)", "#EFF6FF", "#2563EB"),
            ("2. Tạo & xem\nquỹ đạo RAM", "#ECFDF5", "#059669"),
            ("3. Kiểm tra\nkhả thi & Timer4", "#ECFDF5", "#059669"),
            ("4. Mô phỏng\nLQR 3 chế độ", "#EEF2FF", "#4338CA"),
            ("5. Xuất Excel\n(nếu cần lưu)", "#FEF3C7", "#D97706"),
        ]
        x_cur = 18
        for idx, (s_txt, fill_c, bd_c) in enumerate(steps_vis):
            cv.create_rectangle(x_cur, 18, x_cur + 126, 86, fill=fill_c, outline=bd_c, width=2)
            cv.create_text(x_cur + 63, 52, text=s_txt, font=("TkDefaultFont", 8, "bold"), fill="#111827", justify=tk.CENTER)
            if idx < len(steps_vis) - 1:
                cv.create_line(x_cur + 128, 52, x_cur + 144, 52, arrow=tk.LAST, width=2, fill="#475569")
            x_cur += 146
        cv.create_oval(20, 100, 32, 112, fill="#9CA3AF", outline="")
        cv.create_text(38, 106, text="Xám: Chưa chạy", anchor=tk.W, font=("TkDefaultFont", 8))
        cv.create_oval(160, 100, 172, 112, fill="#16A34A", outline="")
        cv.create_text(178, 106, text="Xanh: Đạt chuẩn", anchor=tk.W, font=("TkDefaultFont", 8))
        cv.create_oval(300, 100, 312, 112, fill="#DC2626", outline="")
        cv.create_text(318, 106, text="Đỏ: Lỗi — xem Kết luận để biết cách sửa", anchor=tk.W, font=("TkDefaultFont", 8))

        guide_txt = (
            "• Bước 1 (Nhập thông số cơ bản): Nhập chuỗi chữ tiếng Việt (A..Y, có dấu), chiều cao chữ 'a/o' (10..120 mm). "
            "Ô nào nhập sai sẽ tô đỏ và báo rõ cách sửa ngay.\n"
            "• Bước 2–4 (Chỉ 1 nút): Bấm 'Chạy kiểm tra đầy đủ (2→4)'. Phần mềm tự ghép quỹ đạo theo QĐ 31/2002 (mặc định V42.5 đạt C6 34/34), "
            "kiểm tra tầm với/IK/Timer4 và chạy mô phỏng LQR/LQG 3 chế độ rồi hiện KẾT LUẬN ĐẠT/KHÔNG ĐẠT.\n"
            "• Bước 5 (Tùy chọn): Bấm 'Xuất Excel...' để lưu file .xlsx cho chuỗi hiện tại hoặc cả bộ 34 ký tự theo cỡ chữ đang nhập.\n"
            "• Thông số kỹ thuật ít dùng (V/A max, bước d1, bộ lập lịch, tâm giấy, V42.4) được thu gọn trong mục 'Nâng cao'.\n"
            "• An toàn robot thật: Luôn khởi động ở chế độ 'GIẢ LẬP - an toàn' (mode=0, ap_dung=0). Mọi nút nguy hiểm ('Gửi & chạy', 'ARM & Chạy', 'SET_CTRL_MODE Áp dụng=1') đều có hộp thoại xác nhận."
        )
        lbl_body = ttk.Label(frm, text=guide_txt, justify=tk.LEFT, wraplength=720)
        lbl_body.pack(fill=tk.BOTH, expand=True, pady=(0, 8))

        btn_f = ttk.Frame(frm)
        btn_f.pack(fill=tk.X)
        ttk.Button(btn_f, text="Mở thư mục kết quả", command=self.on_mo_thu_muc_ket_qua).pack(side=tk.LEFT)
        ttk.Button(btn_f, text="Đóng", command=win.destroy).pack(side=tk.RIGHT)
        return win

    def _quy_dao_mo_phong(self) -> Tuple[np.ndarray, np.ndarray, Optional[np.ndarray], str]:
        """(góc khớp rad, t, bút xuống, mô tả) đưa vào mô phỏng: đúng cả đường HOME → viết → HOME mà robot chạy.
        Trước C55 chỉ lấy đoạn viết rồi cắt ngang lúc tay còn vươn: xung bù bị thả đột ngột, đồ thị có cú vọt giả ở cuối."""
        assert self.quy_dao is not None
        kh = self.ke_hoach
        if bool(self.var_sim_dung_lich.get()) and kh is not None and kh.ok:
            pd = np.asarray(kh.but_xuong_planned, bool)
            return np.radians(kh.points_goc[:, 1:7]), kh.points_goc[:, 0] - kh.points_goc[0, 0], pd if pd.any() else None, "HOME → viết → HOME"
        if self.quy_dao.q_deg is None:
            raise RuntimeError("QuyDao chưa có góc khớp IK hợp lệ để mô phỏng")
        return np.radians(self.quy_dao.q_deg), self.quy_dao.t_s - self.quy_dao.t_s[0], self.quy_dao.but_xuong, "chỉ đoạn viết, chưa lập lịch"

    def _robot_mo_phong(self) -> Tuple[str, float, float]:
        return next((x for x in ROBOT_MO_PHONG if x[0] == self.var_sim_robot.get()), ROBOT_MO_PHONG[0])

    def on_so_sanh_rung(self) -> Optional[Dict[str, Any]]:
        """Mô phỏng cùng quỹ đạo ở KHÔNG / LQR / LQG, mở cửa sổ so sánh rung từng khâu và lưu PNG/CSV vào ket_qua/so_sanh_rung/."""
        try:
            from tich_hop.d_lqr_lqg.so_sanh_rung import bang_so_sanh, luu_ket_qua, tinh_so_sanh, ve_hinh
            if self.quy_dao is None and self.on_tao_va_xem() is None:
                return None
            q_rad, t_arr, pd_arr, _ = self._quy_dao_mo_phong()
            ten_rb, m_s, k_s = self._robot_mo_phong()
            self.var_lqr_progress.set("Đang mô phỏng KHÔNG / LQR / LQG để so sánh…")
            try:
                self.root.update_idletasks()
            except tk.TclError:
                pass
            kq = tinh_so_sanh(q_rad, t_arr, self._gains_v461, self._lqr_v461, but_xuong=pd_arr, mass_scale=m_s, k_scale=k_s)
            kq["robot"] = ten_rb
            chuoi = str(self.quy_dao.meta.get("chuoi", "quy_dao")) if isinstance(self.quy_dao.meta, dict) else "quy_dao"
            tieu_de = f"'{chuoi}': KHÔNG / LQR / LQG (mô phỏng, chưa phải robot thật). Robot mô phỏng: {ten_rb.lower()}"
            ten_an_toan = "".join(ch if ch.isalnum() else "_" for ch in chuoi)[:40] or "quy_dao"
            luu = luu_ket_qua(kq, TOOL_ROOT / "ket_qua" / "so_sanh_rung", ten_an_toan, tieu_de)   # C55: một chữ một bộ file, lần sau ghi đè
            rows = bang_so_sanh(kq)
            self.so_sanh_rung = {"kq": kq, "bang": rows, "file": luu}
            r_l = kq["che_do"]["LQR"]; r_g = kq["che_do"]["LQG"]
            self.var_rung_encoder_info.set(
                f"So sánh '{chuoi}' (giảm so với KHÔNG): LQR rung đầu bút {r_l['giam_rung_tcp_%']:.1f}%, rung khâu {r_l['giam_rung_khau_%']:.1f}% | "
                f"LQG rung đầu bút {r_g['giam_rung_tcp_%']:.1f}%, rung khâu {r_g['giam_rung_khau_%']:.1f}% (đã lưu {luu['csv']})")
            self.var_lqr_progress.set("So sánh xong")
            try:
                self._mo_cua_so_so_sanh(rows, ve_hinh(kq, tieu_de), tieu_de)
            except tk.TclError:
                pass
            return self.so_sanh_rung
        except Exception as exc:
            self._show_error("So sánh rung", exc)
            return None

    def _mo_cua_so_so_sanh(self, rows, figs, tieu_de: str) -> None:
        win = tk.Toplevel(self.root)
        win.title("So sánh rung: KHÔNG / LQR / LQG")
        win.geometry("1280x900")
        ttk.Label(win, text=tieu_de, font=("Segoe UI", 10, "bold")).pack(anchor=tk.W, padx=8, pady=(6, 2))
        nb = ttk.Notebook(win); nb.pack(fill=tk.BOTH, expand=True, padx=6, pady=6)
        frm = ttk.Frame(nb); nb.add(frm, text="Bảng so sánh")
        cot = [("che_do", "Chế độ", 80), ("rung_dau_but_5Hz_mm", "Rung đầu bút (mm)", 130), ("giam_rung_dau_but_%", "giảm %", 65),
               ("rung_khau_J1_5_mrad", "Rung khâu J1–J5 (mrad)", 155), ("giam_rung_khau_%", "giảm %", 65)] + \
              [(f"khau_J{j}_mrad", f"Khâu {j}", 70) for j in range(1, 7)] + [(f"encoder_J{j}_mrad", f"Động cơ {j}", 78) for j in range(1, 7)] + \
              [("TCP_RMS_mm", "Lệch đầu bút RMS (mm)", 150), ("giam_TCP_RMS_%", "giảm %", 65), ("TCP_max_mm", "Lệch lớn nhất (mm)", 130), ("tu_ngat", "Tự ngắt", 65)]
        tv = ttk.Treeview(frm, columns=[c[0] for c in cot], show="headings", height=4)
        for c, t, w in cot:
            tv.heading(c, text=t); tv.column(c, width=w, minwidth=w, anchor=tk.CENTER, stretch=False)
        for r in rows:
            tv.insert("", tk.END, values=[r[c[0]] for c in cot])
        xs = ttk.Scrollbar(frm, orient=tk.HORIZONTAL, command=tv.xview); tv.configure(xscrollcommand=xs.set)
        tv.pack(fill=tk.X, padx=4, pady=4); xs.pack(fill=tk.X, padx=4)
        ttk.Label(frm, justify=tk.LEFT, wraplength=1200, text=(
            "Rung đầu bút: sai số đầu bút trên 5 Hz lúc viết. Rung khâu: rung thật của từng khâu, 5–40 Hz; đây là số cần giảm.\n"
            "Động cơ: rung đo ở encoder. Bật LQR/LQG thì J2–J5 ở động cơ có thể tăng, vì động cơ cố ý đi lệch một chút để giữ khâu đứng yên. "
            "Robot thật chỉ có encoder ở động cơ nên đồ thị ở Tab 5 là số này, không phải rung khâu.\n"
            "Khâu 6 không bù: một xung đã là 1,57 mrad, bù chỉ làm giật thêm.\n"
            "LQR và LQG gần bằng nhau khi robot mô phỏng đúng hệt mô hình, vì encoder không thấy sai khác nào để sửa. "
            "Chọn 'Robot mô phỏng: Lệch…' ở Tab 3 để thấy phần LQG làm thêm.")).pack(anchor=tk.W, padx=6, pady=6)
        for ten, lab in (("tong_quan", "Tổng quan"), ("vao_ra", "Tín hiệu vào / ra")):
            f = ttk.Frame(nb); nb.add(f, text=lab)
            cv = FigureCanvasTkAgg(figs[ten], master=f); cv.draw()
            cv.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    def _bao_rung(self, res: Dict[str, Any]) -> None:
        """Rung đầu bút, rung từng khâu và rung ở encoder của 3 chế độ, cùng cách tính với cửa sổ 'Rung từng khớp'."""
        from tich_hop.d_lqr_lqg.so_sanh_rung import chi_so_rung

        self.sim_rung = {k: chi_so_rung(e) for k, e in res.items()}
        b = self.sim_rung["KHONG"]
        self.var_rung_encoder_info.set("Rung khâu J1–J5 (5–40 Hz): " + "   ".join(
            f"{k} {r['rung_khau_J1_5_mrad']:.3f} mrad" + ("" if k == "KHONG" else f" ({100 * (1 - r['rung_khau_J1_5_mrad'] / b['rung_khau_J1_5_mrad']):+.1f}%)")
            for k, r in self.sim_rung.items()))

    def on_mo_phong_3_che_do(self) -> Optional[Dict[str, Any]]:
        try:
            from tich_hop.d_lqr_lqg import lqg_toi_uu
            from tich_hop.d_lqr_lqg.mo_phong import mo_phong_3_che_do

            if self.quy_dao is None and self.on_tao_va_xem() is None:
                return None
            q_rad, t_arr, pd_arr, mo_ta = self._quy_dao_mo_phong()
            ten_rb, m_s, k_s = self._robot_mo_phong()
            g = self._gains_v461
            if self._lqg_ghep_tk is None:
                self._lqg_ghep_tk = lqg_toi_uu.thiet_ke(g)
            disturb_mrad = float(_parse_float(self.var_lqr_disturb_mrad.get(), "Nhiễu động cơ thử (mrad)", default=0.0) or 0.0)
            self.var_rung_encoder_info.set("")
            self._update_gains_hint()
            self.sim_rung = self.sim_metrics = self.sim_plot_results = None
            gc.collect()

            def _upd_prog(pct: float, msg: str) -> None:
                self.pb_lqr["value"] = max(0.0, min(100.0, float(pct)))
                self.var_lqr_progress.set(msg)
                try:
                    self.root.update_idletasks()
                except tk.TclError:
                    pass

            dur = float(t_arr[-1] - t_arr[0])
            _upd_prog(5.0, f"Đang mô phỏng {dur:.0f} s, 3 chế độ…")
            try:
                res = mo_phong_3_che_do(q_rad, t_arr, gains=g, lqr_gains=self._lqr_v461, but_xuong=pd_arr, use_tau_lqg=True, mass_scale=m_s, k_scale=k_s,
                                        motor_disturb_rad=np.full(6, disturb_mrad * 1e-3) if abs(disturb_mrad) > 0.0 else None,
                                        model="v461", gioi_han_anh_b=True, luu_lich_su=True, **lqg_toi_uu.kw_mo_phong(None, self._lqg_ghep_tk))
            except MemoryError as exc:
                raise RuntimeError(f"Máy không đủ bộ nhớ cho chuỗi {dur:.0f} s: đóng bớt chương trình hoặc chia chuỗi ngắn hơn.") from exc
            _upd_prog(80.0, "Đang vẽ đồ thị…")
            dq_mrad = np.asarray(g["DQ_STEP"], dtype=np.float64) * 1000.0
            n = len(res["KHONG"]["t_s"])
            sl = slice(0, n, max(1, n // 4500))
            t0 = float(res["KHONG"]["t_s"][0])
            self.sim_plot_results = {k: {"t_s": np.asarray(e["t_s"][sl], dtype=np.float64) - t0,
                                         **{f: np.array(e[f][sl]) for f in ("q_ref", "v_ref", "q_enc", "v_enc", "u", "xung_bu", "e_q", "e_v")}} for k, e in res.items()}
            u_max = {k: np.abs(np.asarray(e["u"], dtype=np.float64)).max(axis=0) * 1000.0 for k, e in res.items()}
            self._bao_rung(res)
            self.sim_metrics = {k: {f: e[f] for f in ("mode", "ap_dung", "metrics", "meta")} for k, e in res.items()}
            del res
            gc.collect()
            self.sim_meta_info = {
                "duration_s": dur, "robot": ten_rb,
                "plot_window_note": f"{mo_ta}, {dur:.1f} s | robot: {ten_rb.lower()}" + (f" | nhiễu {disturb_mrad:g} mrad" if abs(disturb_mrad) > 0.0 else ""),
                "diag_l1": {"dq_step_mrad": dq_mrad.tolist(), "u_thr_mrad": (lqg_toi_uu.HYST * dq_mrad).tolist(),
                            "lqr_u_max_mrad": u_max["LQR"].tolist(), "lqg_u_max_mrad": u_max["LQG"].tolist(), "disturb_mrad": disturb_mrad},
            }
            self.var_lqr_t_start.set("")
            self.var_lqr_t_end.set("")
            self._populate_sim_table()
            self._cap_nhat_the_mo_phong()
            self._draw_lqr_plots()
            _upd_prog(100.0, f"Xong ({dur:.1f} s)")
            return self.sim_metrics
        except Exception as exc:
            self._show_error("Lỗi mô phỏng 3 chế độ", exc)
            return None

    def _populate_sim_table(self) -> None:
        for row_id in self.tree_sim.get_children():
            self.tree_sim.delete(row_id)
        if not self.sim_metrics:
            return
        khong_rms = self.sim_metrics["KHONG"]["metrics"].get("TCP_RMS_mm")

        sum_xung_lqr = 0.0
        sum_xung_lqg = 0.0
        best_lbl = ""
        best_pct = 0.0
        lqg_worse_than_khong = False
        for name, entry in self.sim_metrics.items():
            m = entry["metrics"]
            lbl = "KHÔNG" if name == "KHONG" else name
            cur_rms = m["TCP_RMS_mm"]
            tcp_rms = f"{cur_rms:.5f}" if cur_rms is not None else "-"
            tcp_max = f"{m['TCP_max_mm']:.5f}" if m["TCP_max_mm"] is not None else "-"
            eq_rms = f"{float(np.linalg.norm(np.asarray(m['e_q_RMS_rad'])[:5])) * 1000.0:.3f}" if m["e_q_RMS_rad"] is not None else "-"
            ev_rms = f"{float(np.linalg.norm(np.asarray(m['e_v_RMS_rad_s'])[:5])):.4f}" if m["e_v_RMS_rad_s"] is not None else "-"
            psd_rms = f"{float(np.max(np.asarray(m['e_v_psd_band_rms'])[:5])):.4f}" if m["e_v_psd_band_rms"] is not None else "-"
            psd_pk = f"{float(np.max(m['e_v_psd_peak_hz'])):.1f}" if m["e_v_psd_peak_hz"] is not None else "-"
            u_rms = f"{float(np.max(m['u_RMS_rad'])) * 1000.0:.3f}"
            xb_val = float(np.sum(m["extra_STEP_per_s"]))
            xung_s = f"{xb_val:.2f}"
            if name == "LQR":
                sum_xung_lqr = xb_val
            elif name == "LQG":
                sum_xung_lqg = xb_val
                if cur_rms is not None and khong_rms is not None and float(cur_rms) > float(khong_rms) + 1e-6:
                    lqg_worse_than_khong = True

            if name == "KHONG" or cur_rms is None or khong_rms is None or float(khong_rms) <= 0.0:
                improve_str = "—"
                verdict_str = "Mốc gốc"
                row_tag = "verdict_base"
            else:
                imp_pct = 100.0 * (float(khong_rms) - float(cur_rms)) / float(khong_rms)
                if xb_val <= 1e-6 and abs(float(cur_rms) - float(khong_rms)) <= 1e-7:
                    improve_str = "+0.00%"
                    verdict_str = "Không tác động"
                    row_tag = "verdict_none"
                elif imp_pct >= 0.5:
                    improve_str = f"+{imp_pct:.2f}%"
                    verdict_str = "Tốt"
                    row_tag = "verdict_good"
                    if imp_pct > best_pct:
                        best_pct, best_lbl = imp_pct, lbl
                elif imp_pct <= -0.5:
                    improve_str = f"{imp_pct:.2f}%"
                    verdict_str = "Xấu hơn"
                    row_tag = "verdict_bad"
                else:
                    improve_str = f"{imp_pct:+.2f}%"
                    verdict_str = "Tác động nhỏ"
                    row_tag = "verdict_none"

            self.tree_sim.insert(
                "",
                tk.END,
                values=(lbl, tcp_rms, tcp_max, improve_str, verdict_str, eq_rms, ev_rms, psd_rms, psd_pk, u_rms, xung_s),
                tags=(row_tag,),
            )

        diag = self.sim_meta_info.get("diag_l1", {})
        lqg_warn_line = (
            "\nLQG đang kém hơn KHÔNG bù trên quỹ đạo này: đừng dùng LQG, thử LQR hoặc giảm tốc độ."
            if lqg_worse_than_khong
            else ""
        )
        if sum_xung_lqr <= 1e-6 and sum_xung_lqg <= 1e-6:
            lqr_um = diag.get("lqr_u_max_mrad", [0.0] * 6)
            lqg_um = diag.get("lqg_u_max_mrad", [0.0] * 6)
            thr_m = diag.get("u_thr_mrad", [0.0] * 6)
            j_sel = 1
            if self.var_sim_joint.get().startswith("J"):
                j_sel = max(0, min(5, int(self.var_sim_joint.get()[1:]) - 1))
            self.var_lqr_warn.set(
                f"Bộ điều khiển không phát xung bù: quỹ đạo quá êm, lệnh bù lớn nhất J{j_sel+1} "
                f"LQR {lqr_um[j_sel]:.3f} / LQG {lqg_um[j_sel]:.3f} mrad, nhỏ hơn ngưỡng 1 xung ({thr_m[j_sel]:.3f} mrad). "
                f"Muốn thấy tác dụng, thử 'Nhiễu động cơ' 2 mrad trong Nâng cao.{lqg_warn_line}"
            )
            self.lbl_lqr_warn.configure(bg="#FFF3CD", fg="#7C4D00")
        else:
            if best_lbl:
                msg = (
                    f"{best_lbl} tốt nhất: sai số đầu bút giảm {best_pct:.1f} % so với KHÔNG bù.{lqg_warn_line}"
                )
                self.lbl_lqr_warn.configure(bg="#E8F5E9", fg="#1B5E20")
            else:
                msg = (
                    f"Có phát xung bù nhưng sai số đầu bút không giảm rõ; xem cột 'Giảm so với mốc'.{lqg_warn_line}"
                )
                self.lbl_lqr_warn.configure(bg="#E3F2FD", fg="#0D47A1")
            self.var_lqr_warn.set(msg)

    def nap_cac_log_thuc_nghiem(self, paths: List[Path]) -> None:
        for p in paths:
            data = doc_log_thuc_nghiem(p)
            self.exp_runs.append(data)
        self._populate_exp_table()
        self._draw_exp_plots()

    def _populate_exp_table(self) -> None:
        for row_id in self.tree_exp.get_children():
            self.tree_exp.delete(row_id)
        for row in so_sanh_nhieu_log(self.exp_runs):
            self.tree_exp.insert(
                "",
                tk.END,
                values=(
                    row["label"],
                    f"{row['mode']} {row['mode_name']}",
                    f"v{row['schema']}",
                    row["n_samples"],
                    f"{row['TCP_RMS_mm']:.4f}",
                    f"{row['TCP_max_mm']:.4f}",
                    f"{row['e_q_RMS_mrad_max']:.3f}",
                    f"{row['e_v_RMS_max']:.4f}",
                    f"{row['psd_ev_rms_max']:.4f}",
                    f"{row['u_RMS_mrad_max']:.3f}",
                    f"{row['extra_STEP_per_s_sum']:.1f}",
                ),
            )

    def on_nap_log_thuc_nghiem(self) -> None:
        selected = filedialog.askopenfilenames(
            title="Chọn file log thực nghiệm run_*.jsonl",
            filetypes=[("Telemetry JSONL", "*.jsonl"), ("Tất cả", "*.*")],
        )
        if not selected:
            return
        try:
            self.nap_cac_log_thuc_nghiem([Path(s) for s in selected])
        except Exception as exc:
            messagebox.showerror("Lỗi đọc log thực nghiệm", str(exc))

    def on_xoa_log_thuc_nghiem(self) -> None:
        self.exp_runs.clear()
        self._populate_exp_table()
        self._draw_exp_plots()


def _grab_tk_window_win32(root: tk.Tk):
    """Chụp toàn bộ cửa sổ Tk bằng Win32 PrintWindow (không phụ thuộc desktop screen DC)."""
    import ctypes
    import ctypes.wintypes as wt
    from PIL import Image

    class BITMAPINFOHEADER(ctypes.Structure):
        _fields_ = [
            ("biSize", wt.DWORD),
            ("biWidth", wt.LONG),
            ("biHeight", wt.LONG),
            ("biPlanes", wt.WORD),
            ("biBitCount", wt.WORD),
            ("biCompression", wt.DWORD),
            ("biSizeImage", wt.DWORD),
            ("biXPelsPerMeter", wt.LONG),
            ("biYPelsPerMeter", wt.LONG),
            ("biClrUsed", wt.DWORD),
            ("biClrImportant", wt.DWORD),
        ]

    user32 = ctypes.windll.user32
    gdi32 = ctypes.windll.gdi32
    hwnd = int(root.winfo_id())
    parent = user32.GetParent(hwnd)
    target = parent if parent else hwnd

    rect = wt.RECT()
    user32.GetWindowRect(target, ctypes.byref(rect))
    w = max(1, int(rect.right - rect.left))
    h = max(1, int(rect.bottom - rect.top))

    hdc_wnd = user32.GetWindowDC(target)
    hdc_mem = gdi32.CreateCompatibleDC(hdc_wnd)
    hbmp = gdi32.CreateCompatibleBitmap(hdc_wnd, w, h)
    old = gdi32.SelectObject(hdc_mem, hbmp)
    try:
        ok = user32.PrintWindow(target, hdc_mem, 2)
        if not ok:
            ok = user32.PrintWindow(target, hdc_mem, 0)
        if not ok:
            raise OSError("PrintWindow thất bại")

        bmi = BITMAPINFOHEADER()
        bmi.biSize = ctypes.sizeof(BITMAPINFOHEADER)
        bmi.biWidth = w
        bmi.biHeight = -h
        bmi.biPlanes = 1
        bmi.biBitCount = 32
        bmi.biCompression = 0

        buf = (ctypes.c_ubyte * (w * h * 4))()
        gdi32.GetDIBits(hdc_mem, hbmp, 0, h, buf, ctypes.byref(bmi), 0)
        arr = np.frombuffer(buf, dtype=np.uint8).reshape((h, w, 4))
        rgb = arr[:, :, [2, 1, 0]].copy()
        return Image.fromarray(rgb, mode="RGB")
    finally:
        gdi32.SelectObject(hdc_mem, old)
        gdi32.DeleteObject(hbmp)
        gdi32.DeleteDC(hdc_mem)
        user32.ReleaseDC(target, hdc_wnd)


def _chup_anh_cac_tab(out_dir: Path) -> List[Path]:
    """Tự động chạy bài mẫu ('A' 40 mm) với đúng mặc định thật của GUI/C4 và chụp đủ 4 tab."""
    import ctypes
    import time

    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass

    out_dir.mkdir(parents=True, exist_ok=True)
    root = tk.Tk()
    app = AppTichHop(root, raise_errors=True)
    app.var_chuoi.set("A")
    app.var_co_chu.set("40")
    root.geometry("1420x880+30+20")
    root.update()

    # Tạo quỹ đạo + kiểm tra khả thi bằng đúng mặc định giao_dien (50 rps / 10 rps2, fit_timing)
    app.on_tao_va_xem()
    app.on_kiem_tra_kha_thi()

    saved_paths: List[Path] = []
    with tempfile.TemporaryDirectory() as tmp_dir:
        tmp = Path(tmp_dir)
        log_files: List[Path] = []
        app.ctl.ket_noi_gia_lap()
        app.ctl.bat_dong_co(True)
        for mode_idx, ap_dung, ten in [(0, 0, "khong"), (1, 1, "lqr"), (2, 1, "lqg")]:
            app.ctl.ve_home()
            app.ctl.dat_che_do_dieu_khien(mode_idx, ap_dung)
            lp = tmp / f"run_gialap_{ten}.jsonl"
            app.ctl.gui_va_chay(app.ke_hoach, log_path=lp)
            log_files.append(lp)

        app.var_ctrl_mode.set(2)
        app.var_ctrl_ap_dung.set(1)
        sim_m = app.on_mo_phong_3_che_do()
        assert sim_m is not None
        assert sim_m["LQG"]["metrics"]["TCP_RMS_mm"] <= sim_m["KHONG"]["metrics"]["TCP_RMS_mm"] + 1e-4

        app.nap_cac_log_thuc_nghiem(log_files)
        app._refresh_status_views()

        tab_files = [
            (0, "A2_tab_ghep_chu.png"),
            (1, "A2_tab_dieu_khien.png"),
            (2, "A2_tab_lqr_lqg.png"),
            (3, "A2_tab_thuc_nghiem.png"),
        ]
        for tab_idx, fname in tab_files:
            app.notebook.select(tab_idx)
            root.update_idletasks()
            root.update()
            time.sleep(0.18)
            root.update()
            img = _grab_tk_window_win32(root)
            dest = out_dir / fname
            img.save(dest)
            saved_paths.append(dest)

    root.destroy()
    return saved_paths


def _chup_anh_tab_ghep_chu_ti_le(dest_path: Path, chuoi: str = "HOA", co_chu: str = "40") -> Path:
    """Mở tool ở trạng thái mặc định (tỉ lệ chữ Việt BẬT sẵn), vẽ chữ mẫu và chụp Tab 1."""
    import ctypes
    import time

    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass

    dest_path.parent.mkdir(parents=True, exist_ok=True)
    root = tk.Tk()
    app = AppTichHop(root, raise_errors=True)
    app.var_chuoi.set(chuoi)
    app.var_co_chu.set(co_chu)
    root.geometry("1420x880+30+20")
    root.update()

    app.on_tao_va_xem()
    app.on_kiem_tra_kha_thi()
    app.notebook.select(0)
    root.update_idletasks()
    root.update()
    time.sleep(0.25)
    root.update()

    img = _grab_tk_window_win32(root)
    img.save(dest_path)
    root.destroy()
    return dest_path


def _chup_anh_a3_giao_dien(out_dir: Path) -> List[Path]:
    """Chụp bộ ảnh giao diện người mới (LENH 09): 4 tab + luồng 1 nút & bước 5 Xuất Excel."""
    import ctypes
    import time

    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass

    out_dir.mkdir(parents=True, exist_ok=True)
    root = tk.Tk()
    app = AppTichHop(root, raise_errors=True)
    app._auto_confirm_for_capture = True
    app.var_chuoi.set("HOA")
    app.var_co_chu.set("40")
    root.geometry("1420x900+30+20")
    root.update()

    # Chạy luồng 1 nút cho người mới (Bước 1 -> Bước 4) với chuỗi mặc định 'HOA' 40 mm
    kl = app.on_chay_kiem_tra_day_du()
    assert kl.get("ok"), f"Luồng 1 nút thất bại khi chụp ảnh: {kl}"

    saved_paths: List[Path] = []
    app.notebook.select(0)
    root.update_idletasks()
    root.update()
    time.sleep(0.22)
    root.update()
    p_tab1 = out_dir / "A3_giao_dien_tab1_ghep_chu.png"
    _grab_tk_window_win32(root).save(p_tab1)
    saved_paths.append(p_tab1)

    with tempfile.TemporaryDirectory() as tmp_dir:
        tmp = Path(tmp_dir)
        # Thử Bước 5 Xuất Excel vào thư mục tạm để đèn Bước 5 sáng xanh trong ảnh luồng 1 nút
        app.xuat_excel_chuoi_hien_tai(tmp / "HOA_40mm.xlsx")
        app.notebook.select(0)
        root.update_idletasks()
        root.update()
        time.sleep(0.20)
        root.update()
        p_flow = out_dir / "A3_giao_dien_luong_1_nut.png"
        _grab_tk_window_win32(root).save(p_flow)
        saved_paths.append(p_flow)

        log_files: List[Path] = []
        app.ctl.ket_noi_gia_lap()
        app.ctl.bat_dong_co(True)
        for mode_idx, ap_dung, ten in [(0, 0, "khong"), (1, 1, "lqr"), (2, 1, "lqg")]:
            app.ctl.ve_home()
            app.ctl.dat_che_do_dieu_khien(mode_idx, ap_dung)
            lp = tmp / f"run_gialap_{ten}.jsonl"
            app.ctl.gui_va_chay(app.ke_hoach, log_path=lp)
            log_files.append(lp)

        app.var_ctrl_mode.set(2)
        app.var_ctrl_ap_dung.set(1)
        app.nap_cac_log_thuc_nghiem(log_files)
        app._refresh_status_views()

        for tab_idx, fname in [
            (1, "A3_giao_dien_tab2_dieu_khien.png"),
            (2, "A3_giao_dien_tab3_lqr_lqg.png"),
            (3, "A3_giao_dien_tab4_thuc_nghiem.png"),
        ]:
            app.notebook.select(tab_idx)
            root.update_idletasks()
            root.update()
            time.sleep(0.20)
            root.update()
            dest = out_dir / fname
            _grab_tk_window_win32(root).save(dest)
            saved_paths.append(dest)

    root.destroy()
    return saved_paths


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="TOOL_TICH_HOP GUI")
    parser.add_argument(
        "--capture-screenshots",
        type=Path,
        default=None,
        help="Chụp ảnh 4 tab mẫu (chế độ giả lập, không COM) vào thư mục đích rồi thoát",
    )
    parser.add_argument(
        "--capture-ti-le-chu",
        type=Path,
        default=None,
        help="Chụp ảnh Tab 1 ('HOA' 40 mm với tỉ lệ chữ tiếng Việt mặc định BẬT) vào file PNG đích rồi thoát",
    )
    parser.add_argument(
        "--capture-a3-ui",
        type=Path,
        default=None,
        help="Chụp bộ 5 ảnh giao diện người mới (LENH 09: 4 tab + luồng 1 nút) vào thư mục đích rồi thoát",
    )
    args = parser.parse_args(argv)
    if args.capture_a3_ui is not None:
        paths = _chup_anh_a3_giao_dien(args.capture_a3_ui)
        for p in paths:
            print(f"SAVED:{p}")
        return 0
    if args.capture_ti_le_chu is not None:
        out = _chup_anh_tab_ghep_chu_ti_le(args.capture_ti_le_chu)
        print(f"SAVED:{out}")
        return 0
    if args.capture_screenshots is not None:
        paths = _chup_anh_cac_tab(args.capture_screenshots)
        for p in paths:
            print(f"SAVED:{p}")
        return 0

    app = AppTichHop()
    if sys.platform == "win32":
        app.root.state("zoomed")
    from tich_hop.e_robot_that.bang_stm32_day_du import tim_realtime
    try:                                          # có phần mềm robot thì mở thẳng Tab 5, không có thì bắt đầu ở Tab 1
        tim_realtime()
        app.notebook.select(app.tab_bang_stm32)
    except FileNotFoundError:
        app.notebook.select(app.tab_ghep)
    app.root.after(4000, app.on_don_ban_cu)
    app.root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
