"""Giao diện tích hợp TOOL_TICH_HOP (A2): Ghép chữ · Điều khiển · LQR/LQG · Thực nghiệm.

Đặc điểm bắt buộc:
- Không đọc/ghi Excel trong luồng ghép chữ -> kiểm tra khả thi -> đóng gói MOVE.
- Mặc định GIẢ LẬP (không mở cổng COM), baud UART mặc định lấy từ giao_dien/firmware (460800 8N1).
- Giới hạn Vmax/Amax mặc định & trần lấy trực tiếp từ giao_dien_dieu_khien_stm32 (50/10 vòng/s, trần 125/50 vòng/s).
- Tab Ghép chữ mặc định vẽ theo hướng đọc trên giấy, chồng đường ĐÃ XỬ LÝ dày + robot + nút d1 + tô nút chỉnh 2a/2c,
  kèm đồ thị Roll/Pitch/Yaw theo cung và bảng B1/B3x.
- Tab LQR/LQG mặc định dùng bộ gains C4 v2 (lqg_gains_v2.h + lqr_gains.h) và hiển thị rõ tên file + SHA.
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

from tich_hop.dieu_khien import (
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
from tich_hop.lqg.gains import (
    DEFAULT_HEADER,
    DEFAULT_LQG_V2_HEADER,
    DEFAULT_LQR_HEADER,
    doc_he_so,
    doc_he_so_lqr,
)
from tich_hop.quy_dao import QuyDao
from tich_hop.stm32_link import CHE_DO


def _parse_float(text: str, label: str, default: Optional[float] = None) -> Optional[float]:
    raw = text.strip().replace(",", ".")
    if not raw:
        return default
    try:
        return float(raw)
    except ValueError as exc:
        raise ValueError(f"{label} phải là số thực hợp lệ (nhận '{text}')") from exc


class AppTichHop:
    """Cửa sổ chính 4 tab của TOOL_TICH_HOP."""

    GAINS_V2_LABEL = "v2 (lqg_gains_v2.h + lqr_gains.h — C4)"
    GAINS_V1_LABEL = "v1 gốc (lqg_gains.h — đối chiếu)"
    PLAN_FIT_LABEL = "fit_timing (d1+d2+d3, dt=20ms — khớp C4)"
    PLAN_EXCEL_LABEL = "excel_cycle (spline C2, dt tự hạ 10ms)"
    PLAN_TOPP_LABEL = "TOPP (thử nghiệm, rung cao hơn)"

    def __init__(self, root: Optional[tk.Tk] = None, *, raise_errors: bool = False) -> None:
        self.root = root or tk.Tk()
        self._raise_errors: bool = bool(raise_errors)
        self.root.title(
            "TOOL TÍCH HỢP 6-DOF — Ghép chữ · Điều khiển · LQR/LQG (v2) · Thực nghiệm (Không Excel · Không IMU)"
        )
        self.root.geometry("1420x880")
        self.root.minsize(1160, 740)

        self.ctl = DieuKhienSTM32(gia_lap=True)
        self.quy_dao: Optional[QuyDao] = None
        self.hien_thi: Optional[Dict[str, Any]] = None
        self.ke_hoach: Optional[KeHoachChay] = None

        self.sim_metrics: Optional[Dict[str, Any]] = None
        self.sim_plot_results: Optional[Dict[str, Any]] = None
        self.sim_meta_info: Dict[str, Any] = {}
        self.exp_runs: List[Dict[str, Any]] = []

        self._gains_v2 = doc_he_so(DEFAULT_LQG_V2_HEADER)
        self._lqr_v2 = doc_he_so_lqr(DEFAULT_LQR_HEADER)
        self._gains_v1 = doc_he_so(DEFAULT_HEADER)

        self._init_vars()
        self._build_ui()
        self._update_limits_hint()
        self._update_gains_hint()
        self._refresh_status_views()

    def _show_error(self, title: str, exc: Exception) -> None:
        if self._raise_errors:
            raise exc
        messagebox.showerror(title, str(exc))

    def _init_vars(self) -> None:
        # Tab Ghép chữ (mặc định cố định bật tỉ lệ chữ Việt QĐ 31/2002, khổ giấy FREE)
        self.var_chuoi = tk.StringVar(value="HOA")
        self.var_co_chu = tk.StringVar(value="40")
        self.var_he_so_rong = tk.StringVar(value="")
        self.var_kc_chu = tk.StringVar(value="")
        self.var_kc_tu = tk.StringVar(value="")
        self.var_kc_dong = tk.StringVar(value="")
        self.var_giay_x = tk.StringVar(value="")
        self.var_giay_y = tk.StringVar(value="")
        self.var_giay_z = tk.StringVar(value="")

        self.var_spacing = tk.StringVar(value=f"{DEFAULT_SPACING_MM:.1f}")
        self.var_vmax_rps = tk.StringVar(value=f"{DEFAULT_VMAX_RPS:g}")
        self.var_amax_rps2 = tk.StringVar(value=f"{DEFAULT_AMAX_RPS2:g}")
        self.var_limits_hint = tk.StringVar(value="")
        self.var_plan_mode = tk.StringVar(value=self.PLAN_FIT_LABEL)
        self.var_bu_truoc = tk.BooleanVar(value=False)
        self.var_view_frame = tk.StringVar(value="reading")

        # Tab Điều khiển (460800 8N1 lấy từ giao_dien / firmware)
        self.var_gia_lap = tk.BooleanVar(value=True)
        self.var_com_port = tk.StringVar(value="")
        self.var_baud = tk.StringVar(value=str(DEFAULT_BAUDRATE))

        # Tab LQR/LQG (mặc định nạp lqg_gains_v2.h + lqr_gains.h)
        self.var_ctrl_mode = tk.IntVar(value=0)
        self.var_ctrl_ap_dung = tk.IntVar(value=0)
        self.var_gains_profile = tk.StringVar(value=self.GAINS_V2_LABEL)
        self.var_gains_info = tk.StringVar(value="")
        self.var_sim_dung_lich = tk.BooleanVar(value=True)
        self.var_sim_bu_truoc = tk.BooleanVar(value=False)
        self.var_sim_tau_lqg = tk.BooleanVar(value=False)
        self.var_sim_joint = tk.StringVar(value="J2")

        # Tab Thực nghiệm
        self.var_exp_joint = tk.StringVar(value="J2")

        # Thanh trạng thái trên cùng
        self.var_banner_conn = tk.StringVar(value=f"Kết nối: Chưa kết nối (GIẢ LẬP | {DEFAULT_BAUDRATE} {SERIAL_FORMAT})")
        self.var_banner_qd = tk.StringVar(value="Quỹ đạo: Chưa tạo")
        self.var_banner_kh = tk.StringVar(value="Khả thi: Chưa kiểm")
        self.var_banner_mode = tk.StringVar(value="Chế độ: 0 KHONG | Quan sát | Bù trước: TẮT")

    def _build_ui(self) -> None:
        style = ttk.Style(self.root)
        if "clam" in style.theme_names():
            style.theme_use("clam")

        banner = ttk.Frame(self.root, padding=(10, 5))
        banner.pack(fill=tk.X)
        self.lbl_banner_kh: Optional[ttk.Label] = None
        for var in (
            self.var_banner_conn,
            self.var_banner_qd,
            self.var_banner_kh,
            self.var_banner_mode,
        ):
            lbl = ttk.Label(banner, textvariable=var, relief=tk.GROOVE, padding=(8, 3))
            lbl.pack(side=tk.LEFT, padx=4, fill=tk.X, expand=True)
            if var is self.var_banner_kh:
                self.lbl_banner_kh = lbl

        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 8))

        self.tab_ghep = ttk.Frame(self.notebook, padding=6)
        self.tab_dieu_khien = ttk.Frame(self.notebook, padding=8)
        self.tab_lqr = ttk.Frame(self.notebook, padding=6)
        self.tab_thuc_nghiem = ttk.Frame(self.notebook, padding=6)

        self.notebook.add(self.tab_ghep, text="1. Ghép chữ")
        self.notebook.add(self.tab_dieu_khien, text="2. Điều khiển")
        self.notebook.add(self.tab_lqr, text="3. LQR/LQG")
        self.notebook.add(self.tab_thuc_nghiem, text="4. Thực nghiệm")

        self._build_tab_ghep_chu()
        self._build_tab_dieu_khien()
        self._build_tab_lqr_lqg()
        self._build_tab_thuc_nghiem()

    # ------------------------------------------------------------------
    # Tab 1: Ghép chữ
    # ------------------------------------------------------------------
    def _build_tab_ghep_chu(self) -> None:
        left = ttk.Frame(self.tab_ghep, width=375)
        left.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))

        grp_in = ttk.LabelFrame(left, text="Thông số ghép chữ (RAM, không Excel)", padding=6)
        grp_in.pack(fill=tk.X, pady=(0, 5))

        fields = [
            ("Chuỗi ký tự:", self.var_chuoi),
            ("Chiều cao chữ (a/o, mm):", self.var_co_chu),
            ("Chiều rộng chữ (hệ số, trống=1,0):", self.var_he_so_rong),
            ("Khoảng cách chữ (mm, trống=0,3u):", self.var_kc_chu),
            ("Khoảng cách từ (mm, trống=1u):", self.var_kc_tu),
            ("Khoảng cách dòng (mm, trống=5u):", self.var_kc_dong),
            ("Tâm giấy X (trống=mặc định):", self.var_giay_x),
            ("Tâm giấy Y (trống=mặc định):", self.var_giay_y),
            ("Mặt giấy Z (trống=mặc định):", self.var_giay_z),
        ]
        for r, (text, var) in enumerate(fields):
            ttk.Label(grp_in, text=text).grid(row=r, column=0, sticky=tk.W, pady=1)
            ttk.Entry(grp_in, textvariable=var, width=15).grid(row=r, column=1, sticky=tk.EW, padx=(6, 0), pady=1)
        grp_in.columnconfigure(1, weight=1)

        grp_plan = ttk.LabelFrame(left, text="Tham số lập lịch & giới hạn (giao_dien / FW v31)", padding=6)
        grp_plan.pack(fill=tk.X, pady=(0, 5))

        ttk.Label(grp_plan, text="Bước d1 (mm):").grid(row=0, column=0, sticky=tk.W, pady=1)
        ttk.Entry(grp_plan, textvariable=self.var_spacing, width=14).grid(row=0, column=1, sticky=tk.EW, padx=(6, 0), pady=1)

        ttk.Label(grp_plan, text="V max (vòng/s):").grid(row=1, column=0, sticky=tk.W, pady=1)
        e_v = ttk.Entry(grp_plan, textvariable=self.var_vmax_rps, width=14)
        e_v.grid(row=1, column=1, sticky=tk.EW, padx=(6, 0), pady=1)
        e_v.bind("<KeyRelease>", lambda _e: self._update_limits_hint())

        ttk.Label(grp_plan, text="A max (vòng/s²):").grid(row=2, column=0, sticky=tk.W, pady=1)
        e_a = ttk.Entry(grp_plan, textvariable=self.var_amax_rps2, width=14)
        e_a.grid(row=2, column=1, sticky=tk.EW, padx=(6, 0), pady=1)
        e_a.bind("<KeyRelease>", lambda _e: self._update_limits_hint())

        ttk.Label(grp_plan, textvariable=self.var_limits_hint, foreground="#1F4E79", wraplength=340).grid(
            row=3, column=0, columnspan=2, sticky=tk.W, pady=(2, 2)
        )
        ttk.Label(
            grp_plan,
            text=f"Nguồn: realtime.py L426-427 ({DEFAULT_VMAX_RPS:g}/{DEFAULT_AMAX_RPS2:g}) · FW v31 trần ({CAP_VMAX_RPS:g}/{CAP_AMAX_RPS2:g})",
            foreground="#444444",
            font=("TkDefaultFont", 8),
        ).grid(row=4, column=0, columnspan=2, sticky=tk.W)

        preset_row = ttk.Frame(grp_plan)
        preset_row.grid(row=5, column=0, columnspan=2, sticky=tk.EW, pady=(3, 2))
        ttk.Button(preset_row, text="Mặc định GD (50/10)", command=lambda: self._apply_limit_preset(50.0, 10.0)).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3)
        )
        ttk.Button(preset_row, text="Mức C4 (50/50)", command=lambda: self._apply_limit_preset(50.0, 50.0)).pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )

        ttk.Label(grp_plan, text="Bộ lập lịch:").grid(row=6, column=0, sticky=tk.W, pady=2)
        self.cmb_plan_mode = ttk.Combobox(
            grp_plan,
            textvariable=self.var_plan_mode,
            values=(self.PLAN_FIT_LABEL, self.PLAN_EXCEL_LABEL, self.PLAN_TOPP_LABEL),
            state="readonly",
            width=26,
        )
        self.cmb_plan_mode.grid(row=6, column=1, sticky=tk.EW, padx=(6, 0), pady=2)

        ttk.Checkbutton(
            grp_plan,
            text="Bù trước biến dạng đàn hồi (PC, mặc định TẮT)",
            variable=self.var_bu_truoc,
            command=self._refresh_status_views,
        ).grid(row=7, column=0, columnspan=2, sticky=tk.W, pady=(2, 0))
        grp_plan.columnconfigure(1, weight=1)

        grp_btn = ttk.Frame(left)
        grp_btn.pack(fill=tk.X, pady=(0, 5))
        ttk.Button(grp_btn, text="Tạo & xem", command=self.on_tao_va_xem).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3))
        ttk.Button(grp_btn, text="Kiểm tra khả thi", command=self.on_kiem_tra_kha_thi).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3))
        ttk.Button(grp_btn, text="Gửi & chạy", command=self.on_gui_va_chay).pack(side=tk.LEFT, fill=tk.X, expand=True)

        grp_info = ttk.LabelFrame(left, text="Thông tin quỹ đạo & tách thời gian", padding=5)
        grp_info.pack(fill=tk.BOTH, expand=True)
        self.txt_ghep_info = scrolledtext.ScrolledText(grp_info, height=11, width=42, wrap=tk.WORD, font=("Consolas", 8))
        self.txt_ghep_info.tag_configure("warn_red", foreground="#B91C1C", font=("Consolas", 8, "bold"))
        self.txt_ghep_info.pack(fill=tk.BOTH, expand=True)

        # Cột phải: đường chữ + RPY theo cung + bảng B1/B3x
        right = ttk.Frame(self.tab_ghep)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        bar_view = ttk.Frame(right)
        bar_view.pack(fill=tk.X, pady=(0, 3))
        ttk.Label(bar_view, text="Hệ tọa độ vẽ:", font=("TkDefaultFont", 9, "bold")).pack(side=tk.LEFT)
        ttk.Radiobutton(
            bar_view,
            text="Hướng đọc trên giấy (chuẩn)",
            value="reading",
            variable=self.var_view_frame,
            command=self._draw_ghep_chu_plot,
        ).pack(side=tk.LEFT, padx=(8, 4))
        ttk.Radiobutton(
            bar_view,
            text="Hệ robot (X, Y)",
            value="robot",
            variable=self.var_view_frame,
            command=self._draw_ghep_chu_plot,
        ).pack(side=tk.LEFT, padx=4)

        b_frame = ttk.LabelFrame(right, text="Kiểm toán độ chính xác V42.4 (B1 spline vs tham chiếu & B3x góc bút vs đã xử lý)", padding=4)
        b_frame.pack(side=tk.BOTTOM, fill=tk.X, pady=(4, 0))
        b_cols = ("b1_xy", "b1_z", "b1_ax", "b3x_p95", "b3x_max", "b3x_unt", "adj_cnt", "target")
        self.tree_b1_b3x = ttk.Treeview(b_frame, columns=b_cols, show="headings", height=1)
        for c, h, w in [
            ("b1_xy", "B1 xy p95/max (mm)", 145),
            ("b1_z", "B1 z p95/max (mm)", 140),
            ("b1_ax", "B1 trục p95/max (°)", 145),
            ("b3x_p95", "B3x p95 (°)", 90),
            ("b3x_max", "B3x max (°)", 90),
            ("b3x_unt", "B3x max k-chỉnh (°)", 125),
            ("adj_cnt", "Nút chỉnh 2a/2c", 110),
            ("target", "Đạt V31", 80),
        ]:
            self.tree_b1_b3x.heading(c, text=h)
            self.tree_b1_b3x.column(c, width=w, anchor=tk.CENTER)
        self.tree_b1_b3x.pack(fill=tk.X)

        plot_box = ttk.LabelFrame(right, text="Đường ĐÃ XỬ LÝ dày + đường robot + nút d1 + RPY theo cung", padding=4)
        plot_box.pack(fill=tk.BOTH, expand=True)
        self.fig_ghep = Figure(figsize=(8.6, 6.4), dpi=96)
        gs = self.fig_ghep.add_gridspec(2, 3, height_ratios=[2.15, 1.0], hspace=0.38, wspace=0.28)
        self.ax_ghep_path = self.fig_ghep.add_subplot(gs[0, :])
        self.ax_ghep_roll = self.fig_ghep.add_subplot(gs[1, 0])
        self.ax_ghep_pitch = self.fig_ghep.add_subplot(gs[1, 1])
        self.ax_ghep_yaw = self.fig_ghep.add_subplot(gs[1, 2])
        self.canvas_ghep = FigureCanvasTkAgg(self.fig_ghep, master=plot_box)
        self.canvas_ghep.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self._draw_ghep_chu_plot()

    def _apply_limit_preset(self, v_rps: float, a_rps2: float) -> None:
        self.var_vmax_rps.set(f"{v_rps:g}")
        self.var_amax_rps2.set(f"{a_rps2:g}")
        self._update_limits_hint()

    def _update_limits_hint(self) -> None:
        try:
            v_rps = float(_parse_float(self.var_vmax_rps.get(), "V max", DEFAULT_VMAX_RPS) or DEFAULT_VMAX_RPS)
            a_rps2 = float(_parse_float(self.var_amax_rps2.get(), "A max", DEFAULT_AMAX_RPS2) or DEFAULT_AMAX_RPS2)
            r_step = int(round(v_rps * MOTOR_STEP_PULSES_PER_REV))
            a_step = int(round(a_rps2 * MOTOR_STEP_PULSES_PER_REV))
            over = []
            if r_step > CAP_MAX_RATE:
                over.append(f"V>{CAP_VMAX_RPS:g}")
            if a_step > CAP_MAX_ACCEL:
                over.append(f"A>{CAP_AMAX_RPS2:g}")
            warn_s = f" [VƯỢT TRẦN FW: {', '.join(over)}]" if over else ""
            self.var_limits_hint.set(
                f"Quy đổi (400 step/vòng): V={r_step} step/s (≤{CAP_MAX_RATE}), A={a_step} step/s² (≤{CAP_MAX_ACCEL}){warn_s}"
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
            ax.plot(r_xy[:, 0], r_xy[:, 1], color="#CC4125", linewidth=1.05, alpha=0.88, zorder=3, label="Đường robot v2_1")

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
            x_min_g = float(blk[0]) - 0.5 * u_mm
            x_max_g = float(blk[2]) + 0.75 * u_mm
            # Lưới đứng cách đều 1 ô li (0,5u)
            if o_li > 1e-6:
                gx = np.arange(math.floor(x_min_g / o_li) * o_li, x_max_g + 0.5 * o_li, o_li)
                for xv in gx:
                    ax.axvline(float(xv), color="#CBD5E1", linewidth=0.6, alpha=0.72, zorder=0)

            h_cao_u = float(tl_meta.get("he_so_chu_cao_u", 2.5))
            duong_u_raw = list(tl_meta.get("cac_duong_luoi_u") or [-1.5, -1.0, 0.0, 1.0, 1.25, 1.5, 2.0, 2.5])
            duong_u = sorted(set(duong_u_raw + [-0.5, 0.5]))
            lbl_moc = {round(1.0 - h_cao_u, 4), -1.0, 0.0, 1.0, 1.25, 1.5, 2.0, round(h_cao_u, 4)}
            for b_idx, y_base in enumerate(tl_meta.get("baselines_read_y_mm") or []):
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
                        ax.text(x_max_g, y_lv, f" {lbl_lv}", fontsize=6.8, fontweight=fw_l, color=col_l, va="center", ha="left")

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

        ax.autoscale_view()
        if is_reading and tl_meta.get("bat"):
            u_mm = float(tl_meta.get("u_mm", 40.0))
            blk = tl_meta.get("block_box_read_mm") or [float(n_xy[:, 0].min()), float(n_xy[:, 1].min()), float(n_xy[:, 0].max()), float(n_xy[:, 1].max())]
            cur_x0, cur_x1 = ax.get_xlim()
            ax.set_xlim(min(cur_x0, float(blk[0]) - 0.65 * u_mm), max(cur_x1, float(blk[2]) + 1.45 * u_mm))
        ax.set_aspect("equal", adjustable="datalim")
        if is_reading:
            ax.invert_yaxis()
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
        b3x_unt = f"{b3x['untouched_max']:.3f}" if b3x.get("untouched_max") is not None else "-"
        adj_cnt = int(b3x.get("adjusted_samples", int(np.sum(ht.get("adj_mask_nodes", [])))))
        ok_txt = "ĐẠT" if b3x.get("meets_v31_target") else "CẦN XEM"
        self.tree_b1_b3x.insert("", tk.END, values=(xy_txt, z_txt, ax_txt, b3x_p95, b3x_max, b3x_unt, adj_cnt, ok_txt))

    # ------------------------------------------------------------------
    # Tab 2: Điều khiển
    # ------------------------------------------------------------------
    def _build_tab_dieu_khien(self) -> None:
        top = ttk.Frame(self.tab_dieu_khien)
        top.pack(fill=tk.X, pady=(0, 8))

        grp_conn = ttk.LabelFrame(top, text="Kết nối STM32 (mặc định GIẢ LẬP)", padding=8)
        grp_conn.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 6))

        ttk.Checkbutton(
            grp_conn,
            text="Chế độ GIẢ LẬP (không mở cổng COM)",
            variable=self.var_gia_lap,
            command=self._on_toggle_gia_lap,
        ).grid(row=0, column=0, columnspan=4, sticky=tk.W, pady=(0, 6))

        ttk.Label(grp_conn, text="Cổng COM:").grid(row=1, column=0, sticky=tk.W)
        self.cmb_com = ttk.Combobox(grp_conn, textvariable=self.var_com_port, width=12, values=liet_ke_cong_com())
        self.cmb_com.grid(row=1, column=1, padx=4)

        ttk.Label(grp_conn, text="Baud:").grid(row=1, column=2, sticky=tk.W)
        self.cmb_baud = ttk.Combobox(
            grp_conn, textvariable=self.var_baud, width=10, values=BAUDRATE_CHOICES
        )
        self.cmb_baud.grid(row=1, column=3, padx=4)

        ttk.Label(
            grp_conn,
            text=f"Khung UART: {SERIAL_FORMAT} | Nguồn: {BAUDRATE_SOURCE}",
            foreground="#1F4E79",
            font=("TkDefaultFont", 8),
        ).grid(row=2, column=0, columnspan=4, sticky=tk.W, pady=(4, 2))

        btn_row = ttk.Frame(grp_conn)
        btn_row.grid(row=3, column=0, columnspan=4, sticky=tk.W, pady=(4, 0))
        ttk.Button(btn_row, text="Làm mới COM", command=self.on_refresh_com).pack(side=tk.LEFT, padx=2)
        ttk.Button(btn_row, text="Kết nối", command=self.on_ket_noi).pack(side=tk.LEFT, padx=2)
        ttk.Button(btn_row, text="Ngắt", command=self.on_ngat_ket_noi).pack(side=tk.LEFT, padx=2)

        grp_cmd = ttk.LabelFrame(top, text="Lệnh an toàn cánh tay (tái dùng protocol)", padding=8)
        grp_cmd.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(6, 0))

        row1 = ttk.Frame(grp_cmd)
        row1.pack(fill=tk.X, pady=2)
        ttk.Button(row1, text="ON", command=lambda: self.on_enable(True)).pack(side=tk.LEFT, padx=3, expand=True, fill=tk.X)
        ttk.Button(row1, text="OFF", command=lambda: self.on_enable(False)).pack(side=tk.LEFT, padx=3, expand=True, fill=tk.X)
        ttk.Button(row1, text="HOME", command=self.on_home).pack(side=tk.LEFT, padx=3, expand=True, fill=tk.X)
        ttk.Button(row1, text="ARM & Chạy", command=self.on_gui_va_chay).pack(side=tk.LEFT, padx=3, expand=True, fill=tk.X)

        row2 = ttk.Frame(grp_cmd)
        row2.pack(fill=tk.X, pady=2)
        ttk.Button(row2, text="PAUSE", command=self.on_pause).pack(side=tk.LEFT, padx=3, expand=True, fill=tk.X)
        ttk.Button(row2, text="RESUME", command=self.on_resume).pack(side=tk.LEFT, padx=3, expand=True, fill=tk.X)
        ttk.Button(row2, text="STOP Khẩn cấp", command=self.on_stop).pack(side=tk.LEFT, padx=3, expand=True, fill=tk.X)

        self.var_safety_line = tk.StringVar(value="ON=0 | HOMED=0 | RUNNING=0 | FAULTS=0 | QUEUE=0")
        ttk.Label(grp_cmd, textvariable=self.var_safety_line, font=("TkDefaultFont", 9, "bold")).pack(anchor=tk.W, pady=(6, 0))

        mid = ttk.LabelFrame(self.tab_dieu_khien, text="Trạng thái 6 khớp hiện tại (encoder / bước)", padding=6)
        mid.pack(fill=tk.X, pady=(0, 8))
        cols = ("joint", "q_deg", "steps", "limits")
        self.tree_joints = ttk.Treeview(mid, columns=cols, show="headings", height=6)
        for c, h, w in [
            ("joint", "Khớp", 80),
            ("q_deg", "Góc hiện tại (°)", 180),
            ("steps", "Vị trí lệnh (step)", 180),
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
        top = ttk.Frame(self.tab_lqr)
        top.pack(fill=tk.X, pady=(0, 4))

        grp_mode = ttk.LabelFrame(top, text="Chế độ STM32 (SET_CTRL_MODE = 22)", padding=6)
        grp_mode.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 6))

        for m, txt in [(0, "0 KHÔNG"), (1, "1 LQR"), (2, "2 LQG")]:
            ttk.Radiobutton(grp_mode, text=txt, value=m, variable=self.var_ctrl_mode).grid(row=0, column=m, padx=4, sticky=tk.W)
        ttk.Radiobutton(grp_mode, text="0 Quan sát", value=0, variable=self.var_ctrl_ap_dung).grid(row=1, column=0, padx=4, sticky=tk.W)
        ttk.Radiobutton(grp_mode, text="1 Áp dụng", value=1, variable=self.var_ctrl_ap_dung).grid(row=1, column=1, columnspan=2, padx=4, sticky=tk.W)
        ttk.Button(grp_mode, text="Gửi SET_CTRL_MODE (=22)", command=self.on_gui_ctrl_mode).grid(
            row=2, column=0, columnspan=3, sticky=tk.EW, pady=(6, 0)
        )

        grp_sim = ttk.LabelFrame(top, text="Mô phỏng 3 chế độ (tich_hop.lqg.mo_phong — khớp C4_so_sanh.csv)", padding=6)
        grp_sim.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        ttk.Label(grp_sim, text="Bộ gains:").grid(row=0, column=0, sticky=tk.W)
        cmb_gains = ttk.Combobox(
            grp_sim,
            textvariable=self.var_gains_profile,
            values=(self.GAINS_V2_LABEL, self.GAINS_V1_LABEL),
            state="readonly",
            width=36,
        )
        cmb_gains.grid(row=0, column=1, sticky=tk.W, padx=(4, 8))
        cmb_gains.bind("<<ComboboxSelected>>", lambda _e: self._update_gains_hint())

        ttk.Checkbutton(
            grp_sim,
            text="Dùng quỹ đạo sau lập lịch (toàn pha d2)",
            variable=self.var_sim_dung_lich,
        ).grid(row=0, column=2, sticky=tk.W)

        ttk.Checkbutton(
            grp_sim,
            text="Bật bù trước biến dạng (+BT)",
            variable=self.var_sim_bu_truoc,
        ).grid(row=1, column=0, sticky=tk.W)
        ttk.Checkbutton(
            grp_sim,
            text="LQG dùng tau_ff (tắt = LQG_v2_fw(tau=0) khớp FW)",
            variable=self.var_sim_tau_lqg,
        ).grid(row=1, column=1, sticky=tk.W, padx=4)

        j_box = ttk.Frame(grp_sim)
        j_box.grid(row=1, column=2, sticky=tk.W)
        ttk.Label(j_box, text="Khớp vẽ:").pack(side=tk.LEFT)
        cmb_j = ttk.Combobox(
            j_box,
            textvariable=self.var_sim_joint,
            values=[f"J{i}" for i in range(1, 7)],
            width=5,
            state="readonly",
        )
        cmb_j.pack(side=tk.LEFT, padx=4)
        cmb_j.bind("<<ComboboxSelected>>", lambda _e: self._draw_lqr_plots())

        ttk.Button(grp_sim, text="Mô phỏng 3 chế độ", command=self.on_mo_phong_3_che_do).grid(
            row=0, column=3, rowspan=2, padx=(10, 0), sticky=tk.NS
        )
        ttk.Label(grp_sim, textvariable=self.var_gains_info, foreground="#1F4E79", font=("Consolas", 8)).grid(
            row=2, column=0, columnspan=4, sticky=tk.W, pady=(4, 0)
        )

        bot = ttk.LabelFrame(
            self.tab_lqr,
            text="Bảng chỉ số mô phỏng trên toàn pha viết (Chỉ encoder — KHÔNG IMU; thông số cơ học giả định tạm)",
            padding=4,
        )
        bot.pack(side=tk.BOTTOM, fill=tk.X, pady=(4, 0))
        cols = ("mode", "tcp_rms", "tcp_max", "eq_rms", "ev_rms", "psd_rms", "psd_pk", "u_rms", "xung_s")
        self.tree_sim = ttk.Treeview(bot, columns=cols, show="headings", height=3)
        headers = [
            ("mode", "Chế độ", 175),
            ("tcp_rms", "TCP RMS (mm)", 105),
            ("tcp_max", "TCP max (mm)", 105),
            ("eq_rms", "e_q RMS max (mrad)", 125),
            ("ev_rms", "e_v RMS max (rad/s)", 130),
            ("psd_rms", "PSD e_v 1-100Hz", 120),
            ("psd_pk", "Đỉnh PSD (Hz)", 105),
            ("u_rms", "u RMS max (mrad)", 120),
            ("xung_s", "Tổng xung_bu/s", 110),
        ]
        for c, h, w in headers:
            self.tree_sim.heading(c, text=h)
            self.tree_sim.column(c, width=w, anchor=tk.CENTER)
        self.tree_sim.pack(fill=tk.X)

        mid = ttk.Frame(self.tab_lqr)
        mid.pack(fill=tk.BOTH, expand=True)
        self.fig_lqr = Figure(figsize=(10.5, 3.8), dpi=92)
        self.axes_lqr = self.fig_lqr.subplots(2, 2)
        self.canvas_lqr = FigureCanvasTkAgg(self.fig_lqr, master=mid)
        self.canvas_lqr.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self._draw_lqr_plots()

    def _selected_gains_pair(self) -> Tuple[Dict[str, Any], Any, str]:
        if self.var_gains_profile.get() == self.GAINS_V1_LABEL:
            return self._gains_v1, False, "v1"
        return self._gains_v2, self._lqr_v2, "v2"

    def _update_gains_hint(self) -> None:
        g_sel, lqr_sel, tag = self._selected_gains_pair()
        sha_lqg = str(g_sel.get("sha256", ""))[:12]
        if tag == "v2":
            sha_lqr = str(lqr_sel.get("sha256", ""))[:12]
            txt = f"Bộ gains: LQG v2 (lqg_gains_v2.h, SHA={sha_lqg}) | LQR v2 (lqr_gains.h, SHA={sha_lqr})"
        else:
            txt = f"Bộ gains: LQG v1 gốc (lqg_gains.h, SHA={sha_lqg}) | LQR proxy v1 (lqr_gains=False)"
        self.var_gains_info.set(txt)

    def _draw_lqr_plots(self) -> None:
        j_idx = max(0, min(5, int(self.var_sim_joint.get().replace("J", "")) - 1))
        axes = self.axes_lqr
        for r in range(2):
            for c in range(2):
                axes[r, c].clear()
                axes[r, c].grid(True, linestyle=":", alpha=0.5)

        sfx = ""
        if self.sim_meta_info.get("plot_window_note"):
            sfx = f" ({self.sim_meta_info['plot_window_note']})"
        axes[0, 0].set_title(f"VÀO vị trí q (rad) — J{j_idx + 1}{sfx}", fontsize=9.5)
        axes[0, 1].set_title(f"VÀO vận tốc v (rad/s) — J{j_idx + 1}", fontsize=9.5)
        axes[1, 0].set_title(f"RA điều khiển u (mrad) & xung bù — J{j_idx + 1}", fontsize=9.5)
        axes[1, 1].set_title(f"RA sai lệch e_q (mrad) & e_v (rad/s) — J{j_idx + 1}", fontsize=9.5)

        if self.sim_plot_results:
            colors = {"KHONG": "#555555", "LQR": "#1F77B4", "LQG": "#D62728"}
            first = next(iter(self.sim_plot_results.values()))
            t = first["t_s"]
            stride = max(1, len(t) // 3000)
            ts = t[::stride]
            axes[0, 0].plot(ts, first["q_ref"][::stride, j_idx], "k--", linewidth=1.2, label="q_ref")
            axes[0, 1].plot(ts, first["v_ref"][::stride, j_idx], "k--", linewidth=1.2, label="v_ref")

            for name, entry in self.sim_plot_results.items():
                col = colors.get(name, "#2CA02C")
                axes[0, 0].plot(ts, entry["q_enc"][::stride, j_idx], color=col, linewidth=1.1, label=f"q_enc {name}")
                axes[0, 1].plot(ts, entry["v_enc"][::stride, j_idx], color=col, linewidth=1.1, label=f"v_enc {name}")
                axes[1, 0].plot(ts, entry["u"][::stride, j_idx] * 1000.0, color=col, linewidth=1.1, label=f"u {name}")
                axes[1, 1].plot(ts, entry["e_q"][::stride, j_idx] * 1000.0, color=col, linewidth=1.1, label=f"e_q {name}")

            for r in range(2):
                for c in range(2):
                    axes[r, c].legend(loc="best", fontsize=7, ncol=2)
                    axes[r, c].set_xlabel("t (s)", fontsize=8)
        self.fig_lqr.tight_layout()
        self.canvas_lqr.draw()

    # ------------------------------------------------------------------
    # Tab 4: Thực nghiệm
    # ------------------------------------------------------------------
    def _build_tab_thuc_nghiem(self) -> None:
        bar = ttk.Frame(self.tab_thuc_nghiem)
        bar.pack(fill=tk.X, pady=(0, 6))
        ttk.Button(bar, text="Nạp file run_*.jsonl", command=self.on_nap_log_thuc_nghiem).pack(side=tk.LEFT, padx=3)
        ttk.Button(bar, text="Xóa danh sách", command=self.on_xoa_log_thuc_nghiem).pack(side=tk.LEFT, padx=3)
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
            conn_txt = f"Kết nối: {self.ctl.port_name} ({baud_txt})"
        else:
            conn_txt = f"Kết nối: Chưa kết nối ({'GIẢ LẬP' if self.ctl.gia_lap else 'COM'} | {baud_txt})"
        self.var_banner_conn.set(conn_txt)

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
                    f"Khả thi: {st} — VƯỢT TIMER4 ({seg_txt}, gợi ý chọn TOPP)"
                )
                kh_color = "#B91C1C"
            else:
                st = "ĐẠT" if kh.ok else "KHÔNG ĐẠT"
                self.var_banner_kh.set(
                    f"Khả thi: {st} ({kh.n_segments} MOVE | viết {kh.thoi_gian_viet_s:.1f}s / tổng {kh.duration_s:.1f}s)"
                )
                kh_color = "#15803D" if kh.ok else "#B91C1C"
        if getattr(self, "lbl_banner_kh", None) is not None:
            self.lbl_banner_kh.configure(foreground=kh_color)

        mode_name = CHE_DO.get(self.ctl.ctrl_mode, str(self.ctl.ctrl_mode))
        ad_txt = "Áp dụng" if self.ctl.ctrl_ap_dung else "Quan sát"
        bt_txt = "BẬT" if self.var_bu_truoc.get() else "TẮT"
        self.var_banner_mode.set(f"Chế độ: {self.ctl.ctrl_mode} {mode_name} | {ad_txt} | Bù trước: {bt_txt}")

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
            entries.append((f"Khả thi: {'ĐẠT' if kh.ok else 'KHÔNG ĐẠT'} ({kh.che_do_lap_lich}, dt={kh.dt_us_thuc_te / 1000.0:g} ms)", not kh.ok))
            entries.append((f"Lập lịch: {kh.n_points} điểm | {kh.n_segments} khung MOVE (28B)", bool(kh.info.get("vuot_timer4"))))
            entries.append((f"Giới hạn: V={kh.v_max_rps:g} vòng/s ({max(kh.max_rate)} step/s), A={kh.a_max_rps2:g} vòng/s² ({max(kh.max_accel)} step/s²)", False))
            entries.append((f"Tổng thời gian: {kh.duration_s:.2f} s", False))
            entries.append((f"  - Thời gian viết (bút xuống): {kh.thoi_gian_viet_s:.2f} s", False))
            entries.append((
                f"  - Thời gian di chuyển: {kh.thoi_gian_di_chuyen_s:.2f} s "
                f"(nhấc bút d2: {kh.thoi_gian_nhac_but_s:.2f} s + nối Home d1/d3: {kh.thoi_gian_noi_home_s:.2f} s)",
                False,
            ))
            entries.append((f"  - Pha d1 / d2 / d3: {kh.phase_durations_s[0]:.2f} / {kh.phase_durations_s[1]:.2f} / {kh.phase_durations_s[2]:.2f} s", False))
            entries.append((f"Bù trước biến dạng: {'BẬT' if kh.bu_truoc else 'TẮT'}", False))
            for iss in kh.issues:
                entries.append((f"[LỖI] {iss}", True))
            for warn in kh.warnings:
                is_t4 = "Timer4" in warn or "TOPP" in warn
                entries.append((f"[CẢNH BÁO{' TIMER4' if is_t4 else ''}] {warn}", is_t4))
        self.txt_ghep_info.delete("1.0", tk.END)
        for text_line, is_red in entries:
            if is_red:
                self.txt_ghep_info.insert(tk.END, text_line + "\n", "warn_red")
            else:
                self.txt_ghep_info.insert(tk.END, text_line + "\n")

    def on_tao_va_xem(self) -> Optional[QuyDao]:
        try:
            chuoi = self.var_chuoi.get().strip()
            if not chuoi:
                raise ValueError("Chưa nhập chuỗi ký tự")
            co_chu = float(_parse_float(self.var_co_chu.get(), "Chiều cao chữ (a/o)", 40.0) or 40.0)
            he_so_rong = float(_parse_float(self.var_he_so_rong.get(), "Chiều rộng chữ", 1.0) or 1.0)
            kc_chu = _parse_float(self.var_kc_chu.get(), "Khoảng cách chữ", None)
            kc_tu = _parse_float(self.var_kc_tu.get(), "Khoảng cách từ", None)
            kc_dong = _parse_float(self.var_kc_dong.get(), "Khoảng cách dòng", None)
            vx = _parse_float(self.var_giay_x.get(), "Tâm giấy X", None)
            vy = _parse_float(self.var_giay_y.get(), "Tâm giấy Y", None)
            vz = _parse_float(self.var_giay_z.get(), "Mặt giấy Z", None)
            vi_tri: Dict[str, Any] = {"kho_giay": "FREE"}
            if vx is not None:
                vi_tri["x_mm"] = vx
            if vy is not None:
                vi_tri["y_mm"] = vy
            if vz is not None:
                vi_tri["z_mm"] = vz

            cfg_tl: Dict[str, Any] = {"ti_le_chu_viet": True, "he_so_rong": he_so_rong}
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
            self._populate_b1_b3x_table()
            self._draw_ghep_chu_plot()
            self._update_ghep_info_box()
            self._refresh_status_views()
            return self.quy_dao
        except Exception as exc:
            self._show_error("Lỗi Tạo & xem", exc)
            return None

    def on_kiem_tra_kha_thi(self) -> Optional[KeHoachChay]:
        try:
            if self.quy_dao is None:
                if self.on_tao_va_xem() is None:
                    return None
            assert self.quy_dao is not None
            spacing = float(_parse_float(self.var_spacing.get(), "Bước d1", DEFAULT_SPACING_MM) or DEFAULT_SPACING_MM)
            v_rps = float(_parse_float(self.var_vmax_rps.get(), "V max (vòng/s)", DEFAULT_VMAX_RPS) or DEFAULT_VMAX_RPS)
            a_rps2 = float(_parse_float(self.var_amax_rps2.get(), "A max (vòng/s²)", DEFAULT_AMAX_RPS2) or DEFAULT_AMAX_RPS2)
            plan_sel = self.var_plan_mode.get()
            if plan_sel == self.PLAN_EXCEL_LABEL:
                che_do = "excel_cycle"
            elif plan_sel == self.PLAN_TOPP_LABEL:
                che_do = "topp_thu_nghiem"
            else:
                che_do = "fit_timing"

            self.ke_hoach = kiem_tra_quy_dao(
                self.quy_dao,
                spacing_mm=spacing,
                v_max_rps=v_rps,
                a_max_rps2=a_rps2,
                bu_truoc=bool(self.var_bu_truoc.get()),
                che_do_lap_lich=che_do,
            )
            self._update_limits_hint()
            self._update_ghep_info_box()
            self._refresh_status_views()
            return self.ke_hoach
        except Exception as exc:
            self._show_error("Lỗi Kiểm tra khả thi", exc)
            return None

    def on_gui_va_chay(self, log_path: Optional[Path] = None) -> Optional[Dict[str, Any]]:
        try:
            if self.ke_hoach is None:
                if self.on_kiem_tra_kha_thi() is None:
                    return None
            assert self.ke_hoach is not None
            if not self.ke_hoach.ok:
                raise RuntimeError("Kế hoạch chưa đạt kiểm tra khả thi: " + "; ".join(self.ke_hoach.issues))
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

    def on_gui_ctrl_mode(self) -> None:
        try:
            self.ctl.dat_che_do_dieu_khien(int(self.var_ctrl_mode.get()), int(self.var_ctrl_ap_dung.get()))
            self._refresh_status_views()
        except Exception as exc:
            self._show_error("Bị chặn đổi chế độ", exc)

    def on_mo_phong_3_che_do(self) -> Optional[Dict[str, Any]]:
        try:
            from tich_hop.lqg.mo_phong import mo_phong_3_che_do

            if self.quy_dao is None:
                if self.on_tao_va_xem() is None:
                    return None
            use_plan = bool(self.var_sim_dung_lich.get()) and (self.ke_hoach is not None) and self.ke_hoach.ok
            if use_plan and self.ke_hoach is not None:
                kh = self.ke_hoach
                n1, n2, _ = kh.phase_points
                i0 = max(0, int(n1) - 1) if n2 > 0 else 0
                i1 = min(kh.n_points, i0 + int(n2)) if n2 > 0 else kh.n_points
                pts = kh.points_goc[i0:i1]
                pd_sub = kh.but_xuong_planned[i0:i1]
                t_arr = pts[:, 0] - pts[0, 0]
                q_rad = np.radians(pts[:, 1:7])
                pd_arr = pd_sub if np.any(pd_sub) else None
            else:
                assert self.quy_dao is not None
                if self.quy_dao.q_deg is None:
                    raise RuntimeError("QuyDao chưa có góc khớp IK hợp lệ để mô phỏng")
                t_arr = self.quy_dao.t_s - self.quy_dao.t_s[0]
                q_rad = np.radians(self.quy_dao.q_deg)
                pd_arr = self.quy_dao.but_xuong

            g_sel, lqr_sel, tag = self._selected_gains_pair()
            bu_on = bool(self.var_sim_bu_truoc.get())
            tau_on = bool(self.var_sim_tau_lqg.get())
            self._update_gains_hint()
            self.sim_metrics = None
            self.sim_plot_results = None
            gc.collect()

            dur_total = float(t_arr[-1] - t_arr[0])
            # 1) Tính chỉ số trên toàn pha viết bằng luu_lich_su=False (nếu quá dài >150s hoặc thiếu RAM commit, dùng tối đa 120s đại diện)
            t_eval, q_eval, pd_eval = t_arr, q_rad, pd_arr
            metrics_scope = f"toàn pha {dur_total:.1f}s"
            if dur_total > 150.0:
                bt_idx_m = np.flatnonzero(pd_arr) if pd_arr is not None else np.array([], dtype=int)
                m0 = max(0, int(bt_idx_m[0]) - 20) if len(bt_idx_m) else 0
                t_sub_m = t_arr[m0:] - t_arr[m0]
                keep_m = t_sub_m <= 120.0
                t_eval = t_sub_m[keep_m]
                q_eval = q_rad[m0:][keep_m]
                pd_eval = pd_arr[m0:][keep_m] if pd_arr is not None else None
                metrics_scope = f"mẫu {float(t_eval[-1]):.0f}s/{dur_total:.1f}s"

            try:
                self.sim_metrics = mo_phong_3_che_do(
                    q_eval,
                    t_eval,
                    gains=g_sel,
                    lqr_gains=lqr_sel,
                    but_xuong=pd_eval,
                    bu_truoc=bu_on,
                    use_tau_lqg=tau_on,
                    quantize=True,
                    delay_s=0.00048,
                    mass_scale=1.0,
                    k_scale=1.0,
                    luu_lich_su=False,
                )
            except MemoryError:
                gc.collect()
                bt_idx_m = np.flatnonzero(pd_eval) if pd_eval is not None else np.array([], dtype=int)
                m0 = max(0, int(bt_idx_m[0]) - 20) if len(bt_idx_m) else 0
                t_sub_m = t_eval[m0:] - t_eval[m0]
                keep_m = t_sub_m <= 60.0
                t_eval = t_sub_m[keep_m]
                q_eval = q_eval[m0:][keep_m]
                pd_eval = pd_eval[m0:][keep_m] if pd_eval is not None else None
                metrics_scope = f"mẫu {float(t_eval[-1]):.0f}s/{dur_total:.1f}s"
                self.sim_metrics = mo_phong_3_che_do(
                    q_eval,
                    t_eval,
                    gains=g_sel,
                    lqr_gains=lqr_sel,
                    but_xuong=pd_eval,
                    bu_truoc=bu_on,
                    use_tau_lqg=tau_on,
                    quantize=True,
                    delay_s=0.00048,
                    mass_scale=1.0,
                    k_scale=1.0,
                    luu_lich_su=False,
                )

            # 2) Lấy đường cong vẽ đồ thị VÀO/RA (cửa sổ tối đa 20s để tiết kiệm RAM X float32)
            dur_eval = float(t_eval[-1] - t_eval[0])
            if dur_eval <= 20.0:
                plot_res = mo_phong_3_che_do(
                    q_eval,
                    t_eval,
                    gains=g_sel,
                    lqr_gains=lqr_sel,
                    but_xuong=pd_eval,
                    bu_truoc=bu_on,
                    use_tau_lqg=tau_on,
                    quantize=True,
                    delay_s=0.00048,
                    mass_scale=1.0,
                    k_scale=1.0,
                    luu_lich_su=True,
                )
                win_note = metrics_scope
            else:
                bt_idx = np.flatnonzero(pd_eval) if pd_eval is not None else np.array([], dtype=int)
                p0 = max(0, int(bt_idx[0]) - 20) if len(bt_idx) else 0
                t_sub = t_eval[p0:] - t_eval[p0]
                keep = t_sub <= 20.0
                t_win = t_sub[keep]
                q_win = q_eval[p0:][keep]
                pd_win = pd_eval[p0:][keep] if pd_eval is not None else None
                plot_res = mo_phong_3_che_do(
                    q_win,
                    t_win,
                    gains=g_sel,
                    lqr_gains=lqr_sel,
                    but_xuong=pd_win,
                    bu_truoc=bu_on,
                    use_tau_lqg=tau_on,
                    quantize=True,
                    delay_s=0.00048,
                    mass_scale=1.0,
                    k_scale=1.0,
                    luu_lich_su=True,
                )
                win_note = f"vẽ {float(t_win[-1]):.0f}s | bảng {metrics_scope}"

            self.sim_plot_results = plot_res
            self.sim_meta_info = {
                "gains_tag": tag,
                "gains_sha": g_sel.get("sha256"),
                "lqr_sha": lqr_sel.get("sha256") if isinstance(lqr_sel, dict) else None,
                "duration_s": dur_total,
                "plot_window_note": win_note,
                "bu_truoc": bu_on,
                "use_tau_lqg": tau_on,
            }
            self._populate_sim_table()
            self._draw_lqr_plots()
            gc.collect()
            return self.sim_metrics
        except Exception as exc:
            self._show_error("Lỗi mô phỏng 3 chế độ", exc)
            return None

    def _populate_sim_table(self) -> None:
        for row_id in self.tree_sim.get_children():
            self.tree_sim.delete(row_id)
        if not self.sim_metrics:
            return
        tag = self.sim_meta_info.get("gains_tag", "v2")
        bt_sfx = "+BT" if self.var_sim_bu_truoc.get() else ""
        tau_on = bool(self.var_sim_bu_truoc.get() and self.var_sim_tau_lqg.get())
        for name, entry in self.sim_metrics.items():
            m = entry["metrics"]
            if name == "KHONG":
                lbl = f"KHONG{bt_sfx}"
            elif name == "LQR":
                lbl = (f"LQR{bt_sfx}" if tag == "v2" else f"LQR_proxy_v1{bt_sfx}")
            else:
                if tag == "v2":
                    lbl = (f"LQG_v2_pc(tau){bt_sfx}" if tau_on else f"LQG_v2_fw(tau=0){bt_sfx}")
                else:
                    lbl = f"LQG_goc_v1{bt_sfx}"
            tcp_rms = f"{m['TCP_RMS_mm']:.5f}" if m["TCP_RMS_mm"] is not None else "-"
            tcp_max = f"{m['TCP_max_mm']:.5f}" if m["TCP_max_mm"] is not None else "-"
            eq_rms = f"{float(np.max(m['e_q_RMS_rad'])) * 1000.0:.3f}" if m["e_q_RMS_rad"] is not None else "-"
            ev_rms = f"{float(np.max(m['e_v_RMS_rad_s'])):.4f}" if m["e_v_RMS_rad_s"] is not None else "-"
            psd_rms = f"{float(np.max(m['e_v_psd_band_rms'])):.4f}" if m["e_v_psd_band_rms"] is not None else "-"
            psd_pk = f"{float(np.max(m['e_v_psd_peak_hz'])):.1f}" if m["e_v_psd_peak_hz"] is not None else "-"
            u_rms = f"{float(np.max(m['u_RMS_rad'])) * 1000.0:.3f}"
            xung_s = f"{float(np.sum(m['extra_STEP_per_s'])):.2f}"
            self.tree_sim.insert(
                "", tk.END, values=(lbl, tcp_rms, tcp_max, eq_rms, ev_rms, psd_rms, psd_pk, u_rms, xung_s)
            )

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
        # Chạy mô phỏng với đúng bộ gains v2 mặc định (lqg_gains_v2.h + lqr_gains.h)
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
    args = parser.parse_args(argv)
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
    app.root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
