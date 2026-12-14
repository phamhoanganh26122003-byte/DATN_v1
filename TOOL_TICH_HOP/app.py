"""Giao diện tích hợp TOOL_TICH_HOP (A2): Ghép chữ -> Điều khiển -> LQR/LQG -> Thực nghiệm.

Chạy hoàn toàn trong RAM giữa các bước ghép chữ - kiểm tra khả thi - đóng gói MOVE (không Excel trung gian).
Mặc định bật chế độ GIẢ LẬP (không mở cổng COM), chế độ điều khiển 0 (KHONG), bù trước TẮT, KHÔNG dùng IMU.
"""
from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

import sys

sys.dont_write_bytecode = True

import argparse
from pathlib import Path
import tempfile
import tkinter as tk
from tkinter import filedialog, messagebox, scrolledtext, ttk
from typing import Any, Dict, List, Optional

import matplotlib

matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
import numpy as np

TOOL_ROOT = Path(__file__).resolve().parent
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.dieu_khien import (
    DEFAULT_MAX_ACCEL,
    DEFAULT_MAX_RATE,
    DEFAULT_SPACING_MM,
    DieuKhienSTM32,
    KeHoachChay,
    doc_log_thuc_nghiem,
    kiem_tra_quy_dao,
    liet_ke_cong_com,
    so_sanh_nhieu_log,
)
from tich_hop.ghep_chu import tao_quy_dao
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


def _parse_int(text: str, label: str) -> int:
    raw = text.strip()
    try:
        return int(round(float(raw)))
    except ValueError as exc:
        raise ValueError(f"{label} phải là số nguyên hợp lệ (nhận '{text}')") from exc


class AppTichHop:
    """Cửa sổ chính 4 tab của TOOL_TICH_HOP."""

    def __init__(self, root: Optional[tk.Tk] = None, *, raise_errors: bool = False) -> None:
        self.root = root or tk.Tk()
        self._raise_errors: bool = bool(raise_errors)
        self.root.title("TOOL TÍCH HỢP 6-DOF — Ghép chữ · Điều khiển · LQR/LQG · Thực nghiệm (Không Excel · Không IMU)")
        self.root.geometry("1320x840")
        self.root.minsize(1100, 720)

        self.ctl = DieuKhienSTM32(gia_lap=True)
        self.quy_dao: Optional[QuyDao] = None
        self.ke_hoach: Optional[KeHoachChay] = None
        self.sim_results: Optional[Dict[str, Any]] = None
        self.sim_time_range: Optional[tuple[float, float]] = None
        self.exp_runs: List[Dict[str, Any]] = []

        self._init_vars()
        self._build_ui()
        self._refresh_status_views()

    def _show_error(self, title: str, exc: Exception) -> None:
        if self._raise_errors:
            raise exc
        messagebox.showerror(title, str(exc))

    def _init_vars(self) -> None:
        # Tab Ghép chữ
        self.var_chuoi = tk.StringVar(value="HOA")
        self.var_co_chu = tk.StringVar(value="40")
        self.var_kc_chu = tk.StringVar(value="8")
        self.var_kc_dong = tk.StringVar(value="15")
        self.var_giay_x = tk.StringVar(value="")
        self.var_giay_y = tk.StringVar(value="")
        self.var_giay_z = tk.StringVar(value="")
        self.var_kho_giay = tk.StringVar(value="FREE")
        self.var_spacing = tk.StringVar(value=f"{DEFAULT_SPACING_MM:.1f}")
        self.var_vmax = tk.StringVar(value=str(DEFAULT_MAX_RATE))
        self.var_amax = tk.StringVar(value=str(DEFAULT_MAX_ACCEL))
        self.var_bu_truoc = tk.BooleanVar(value=False)

        # Tab Điều khiển
        self.var_gia_lap = tk.BooleanVar(value=True)
        self.var_com_port = tk.StringVar(value="")
        self.var_baud = tk.StringVar(value="115200")

        # Tab LQR/LQG
        self.var_ctrl_mode = tk.IntVar(value=0)
        self.var_ctrl_ap_dung = tk.IntVar(value=0)
        self.var_sim_dung_lich = tk.BooleanVar(value=True)
        self.var_sim_bu_truoc = tk.BooleanVar(value=False)
        self.var_sim_tau_lqg = tk.BooleanVar(value=False)
        self.var_sim_joint = tk.StringVar(value="J2")

        # Tab Thực nghiệm
        self.var_exp_joint = tk.StringVar(value="J2")

        # Thanh trạng thái trên cùng
        self.var_banner_conn = tk.StringVar(value="Kết nối: Chưa kết nối (GIẢ LẬP)")
        self.var_banner_qd = tk.StringVar(value="Quỹ đạo: Chưa tạo")
        self.var_banner_kh = tk.StringVar(value="Khả thi: Chưa kiểm")
        self.var_banner_mode = tk.StringVar(value="Chế độ: 0 KHONG | Quan sát | Bù trước: TẮT")

    def _build_ui(self) -> None:
        style = ttk.Style(self.root)
        if "clam" in style.theme_names():
            style.theme_use("clam")

        banner = ttk.Frame(self.root, padding=(10, 6))
        banner.pack(fill=tk.X)
        for var in (
            self.var_banner_conn,
            self.var_banner_qd,
            self.var_banner_kh,
            self.var_banner_mode,
        ):
            lbl = ttk.Label(banner, textvariable=var, relief=tk.GROOVE, padding=(8, 3))
            lbl.pack(side=tk.LEFT, padx=4, fill=tk.X, expand=True)

        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 8))

        self.tab_ghep = ttk.Frame(self.notebook, padding=8)
        self.tab_dieu_khien = ttk.Frame(self.notebook, padding=8)
        self.tab_lqr = ttk.Frame(self.notebook, padding=8)
        self.tab_thuc_nghiem = ttk.Frame(self.notebook, padding=8)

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
        left = ttk.Frame(self.tab_ghep, width=390)
        left.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))

        grp_in = ttk.LabelFrame(left, text="Thông số ghép chữ (RAM, không Excel)", padding=8)
        grp_in.pack(fill=tk.X, pady=(0, 6))

        fields = [
            ("Chuỗi ký tự:", self.var_chuoi),
            ("Cỡ chữ (mm):", self.var_co_chu),
            ("Khoảng chữ (mm):", self.var_kc_chu),
            ("Khoảng dòng (mm):", self.var_kc_dong),
            ("Tâm giấy X (trống=mặc định):", self.var_giay_x),
            ("Tâm giấy Y (trống=mặc định):", self.var_giay_y),
            ("Mặt giấy Z (trống=mặc định):", self.var_giay_z),
            ("Khổ giấy (FREE/A4/A3):", self.var_kho_giay),
        ]
        for r, (text, var) in enumerate(fields):
            ttk.Label(grp_in, text=text).grid(row=r, column=0, sticky=tk.W, pady=2)
            ttk.Entry(grp_in, textvariable=var, width=18).grid(row=r, column=1, sticky=tk.EW, padx=(6, 0), pady=2)
        grp_in.columnconfigure(1, weight=1)

        grp_plan = ttk.LabelFrame(left, text="Tham số lập lịch & an toàn", padding=8)
        grp_plan.pack(fill=tk.X, pady=(0, 6))
        for r, (text, var) in enumerate([
            ("Bước d1 (mm):", self.var_spacing),
            ("V max (step/s):", self.var_vmax),
            ("A max (step/s²):", self.var_amax),
        ]):
            ttk.Label(grp_plan, text=text).grid(row=r, column=0, sticky=tk.W, pady=2)
            ttk.Entry(grp_plan, textvariable=var, width=16).grid(row=r, column=1, sticky=tk.EW, padx=(6, 0), pady=2)
        ttk.Checkbutton(
            grp_plan,
            text="Bù trước biến dạng đàn hồi (PC, mặc định TẮT)",
            variable=self.var_bu_truoc,
            command=self._refresh_status_views,
        ).grid(row=3, column=0, columnspan=2, sticky=tk.W, pady=(6, 0))
        grp_plan.columnconfigure(1, weight=1)

        grp_btn = ttk.Frame(left)
        grp_btn.pack(fill=tk.X, pady=(0, 6))
        ttk.Button(grp_btn, text="Tạo & xem", command=self.on_tao_va_xem).pack(fill=tk.X, pady=2)
        ttk.Button(grp_btn, text="Kiểm tra khả thi", command=self.on_kiem_tra_kha_thi).pack(fill=tk.X, pady=2)
        ttk.Button(grp_btn, text="Gửi & chạy (Giả lập / COM)", command=self.on_gui_va_chay).pack(fill=tk.X, pady=2)

        grp_info = ttk.LabelFrame(left, text="Thông tin quỹ đạo & kiểm tra", padding=6)
        grp_info.pack(fill=tk.BOTH, expand=True)
        self.txt_ghep_info = scrolledtext.ScrolledText(grp_info, height=12, width=42, wrap=tk.WORD)
        self.txt_ghep_info.pack(fill=tk.BOTH, expand=True)

        right = ttk.LabelFrame(self.tab_ghep, text="Mô phỏng đường bút 2D (từ QuyDao trong bộ nhớ)", padding=6)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.fig_ghep = Figure(figsize=(7.2, 5.8), dpi=100)
        self.ax_ghep = self.fig_ghep.add_subplot(111)
        self.canvas_ghep = FigureCanvasTkAgg(self.fig_ghep, master=right)
        self.canvas_ghep.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self._draw_ghep_chu_plot()

    def _draw_ghep_chu_plot(self) -> None:
        ax = self.ax_ghep
        ax.clear()
        ax.set_title("Mô phỏng nét chữ (Chưa có quỹ đạo)" if self.quy_dao is None else f"Mô phỏng nét chữ: '{self.quy_dao.meta.get('chuoi', '')}'")
        ax.set_xlabel("X robot (mm)")
        ax.set_ylabel("Y robot (mm)")
        ax.grid(True, linestyle=":", alpha=0.5)
        if self.quy_dao is not None:
            xyz = self.quy_dao.xyz_mm
            pd = self.quy_dao.but_xuong
            # Vẽ các đoạn nhấc bút nét đứt màu cam
            n = len(xyz)
            i = 0
            labeled_down = False
            labeled_up = False
            while i < n:
                state = bool(pd[i])
                j = i + 1
                while j < n and bool(pd[j]) == state:
                    j += 1
                seg_start = max(0, i - 1) if not state and i > 0 else i
                seg = xyz[seg_start:j]
                if len(seg) >= 2:
                    if state:
                        lbl = "Bút xuống (viết)" if not labeled_down else None
                        ax.plot(seg[:, 0], seg[:, 1], color="#0B5394", linewidth=2.0, label=lbl)
                        labeled_down = True
                    else:
                        lbl = "Nhấc bút (di chuyển)" if not labeled_up else None
                        ax.plot(seg[:, 0], seg[:, 1], color="#E69138", linewidth=1.0, linestyle="--", alpha=0.8, label=lbl)
                        labeled_up = True
                i = j
            ax.scatter([xyz[0, 0]], [xyz[0, 1]], color="#38761D", s=45, zorder=5, label="Đầu")
            ax.scatter([xyz[-1, 0]], [xyz[-1, 1]], color="#CC0000", s=45, zorder=5, label="Cuối")
            ax.set_aspect("equal", adjustable="datalim")
            ax.legend(loc="best", fontsize=8)
        self.fig_ghep.tight_layout()
        self.canvas_ghep.draw()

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
        self.cmb_com = ttk.Combobox(grp_conn, textvariable=self.var_com_port, width=14, values=liet_ke_cong_com())
        self.cmb_com.grid(row=1, column=1, padx=4)
        ttk.Label(grp_conn, text="Baud:").grid(row=1, column=2, sticky=tk.W)
        ttk.Entry(grp_conn, textvariable=self.var_baud, width=9).grid(row=1, column=3, padx=4)

        btn_row = ttk.Frame(grp_conn)
        btn_row.grid(row=2, column=0, columnspan=4, sticky=tk.W, pady=(6, 0))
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
        top.pack(fill=tk.X, pady=(0, 6))

        grp_mode = ttk.LabelFrame(top, text="Chế độ STM32 (SET_CTRL_MODE = 22)", padding=6)
        grp_mode.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 6))

        for m, txt in [(0, "0 KHÔNG"), (1, "1 LQR"), (2, "2 LQG")]:
            ttk.Radiobutton(grp_mode, text=txt, value=m, variable=self.var_ctrl_mode).grid(row=0, column=m, padx=4, sticky=tk.W)
        ttk.Radiobutton(grp_mode, text="0 Quan sát", value=0, variable=self.var_ctrl_ap_dung).grid(row=1, column=0, padx=4, sticky=tk.W)
        ttk.Radiobutton(grp_mode, text="1 Áp dụng", value=1, variable=self.var_ctrl_ap_dung).grid(row=1, column=1, columnspan=2, padx=4, sticky=tk.W)
        ttk.Button(grp_mode, text="Gửi SET_CTRL_MODE (=22)", command=self.on_gui_ctrl_mode).grid(
            row=2, column=0, columnspan=3, sticky=tk.EW, pady=(6, 0)
        )

        grp_sim = ttk.LabelFrame(top, text="Mô phỏng 3 chế độ (tich_hop.lqg.mo_phong)", padding=6)
        grp_sim.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        ttk.Checkbutton(
            grp_sim,
            text="Dùng quỹ đạo sau lập lịch (pha viết d2, tối đa 25s)",
            variable=self.var_sim_dung_lich,
        ).grid(row=0, column=0, columnspan=2, sticky=tk.W)
        ttk.Checkbutton(
            grp_sim,
            text="Bật bù trước biến dạng (+BT)",
            variable=self.var_sim_bu_truoc,
        ).grid(row=0, column=2, sticky=tk.W, padx=6)
        ttk.Checkbutton(
            grp_sim,
            text="LQG dùng tau_ff (tắt = LQG_v2(0) khớp firmware)",
            variable=self.var_sim_tau_lqg,
        ).grid(row=1, column=0, columnspan=2, sticky=tk.W)

        ttk.Label(grp_sim, text="Khớp vẽ:").grid(row=1, column=2, sticky=tk.W, padx=6)
        cmb_j = ttk.Combobox(
            grp_sim,
            textvariable=self.var_sim_joint,
            values=[f"J{i}" for i in range(1, 7)],
            width=6,
            state="readonly",
        )
        cmb_j.grid(row=1, column=3, sticky=tk.W)
        cmb_j.bind("<<ComboboxSelected>>", lambda _e: self._draw_lqr_plots())
        ttk.Button(grp_sim, text="Mô phỏng 3 chế độ", command=self.on_mo_phong_3_che_do).grid(
            row=0, column=4, rowspan=2, padx=(10, 0), sticky=tk.NS
        )

        bot = ttk.LabelFrame(
            self.tab_lqr,
            text="Bảng chỉ số mô phỏng (Chỉ encoder — KHÔNG IMU; thông số cơ học giả định tạm)",
            padding=4,
        )
        bot.pack(side=tk.BOTTOM, fill=tk.X, pady=(6, 0))
        cols = ("mode", "tcp_rms", "tcp_max", "eq_rms", "ev_rms", "psd_rms", "psd_pk", "u_rms", "xung_s")
        self.tree_sim = ttk.Treeview(bot, columns=cols, show="headings", height=3)
        headers = [
            ("mode", "Chế độ", 150),
            ("tcp_rms", "TCP RMS (mm)", 110),
            ("tcp_max", "TCP max (mm)", 110),
            ("eq_rms", "e_q RMS max (mrad)", 130),
            ("ev_rms", "e_v RMS max (rad/s)", 135),
            ("psd_rms", "PSD e_v 1-100Hz", 125),
            ("psd_pk", "Đỉnh PSD (Hz)", 110),
            ("u_rms", "u RMS max (mrad)", 125),
            ("xung_s", "Tổng xung_bu/s", 115),
        ]
        for c, h, w in headers:
            self.tree_sim.heading(c, text=h)
            self.tree_sim.column(c, width=w, anchor=tk.CENTER)
        self.tree_sim.pack(fill=tk.X)

        mid = ttk.Frame(self.tab_lqr)
        mid.pack(fill=tk.BOTH, expand=True)
        self.fig_lqr = Figure(figsize=(10.5, 3.6), dpi=90)
        self.axes_lqr = self.fig_lqr.subplots(2, 2)
        self.canvas_lqr = FigureCanvasTkAgg(self.fig_lqr, master=mid)
        self.canvas_lqr.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self._draw_lqr_plots()

    def _draw_lqr_plots(self) -> None:
        j_idx = max(0, min(5, int(self.var_sim_joint.get().replace("J", "")) - 1))
        axes = self.axes_lqr
        for r in range(2):
            for c in range(2):
                axes[r, c].clear()
                axes[r, c].grid(True, linestyle=":", alpha=0.5)

        axes[0, 0].set_title(f"VÀO vị trí q (rad) — J{j_idx + 1}")
        axes[0, 1].set_title(f"VÀO vận tốc v (rad/s) — J{j_idx + 1}")
        axes[1, 0].set_title(f"RA điều khiển u (mrad) & xung bù — J{j_idx + 1}")
        axes[1, 1].set_title(f"RA sai lệch e_q (mrad) & e_v (rad/s) — J{j_idx + 1}")

        if self.sim_results:
            colors = {"KHONG": "#555555", "LQR": "#1F77B4", "LQG": "#D62728"}
            first = next(iter(self.sim_results.values()))
            t = first["t_s"]
            axes[0, 0].plot(t, first["q_ref"][:, j_idx], "k--", linewidth=1.2, label="q_ref")
            axes[0, 1].plot(t, first["v_ref"][:, j_idx], "k--", linewidth=1.2, label="v_ref")

            for name, entry in self.sim_results.items():
                col = colors.get(name, "#2CA02C")
                axes[0, 0].plot(t, entry["q_enc"][:, j_idx], color=col, linewidth=1.1, label=f"q_enc {name}")
                axes[0, 1].plot(t, entry["v_enc"][:, j_idx], color=col, linewidth=1.1, label=f"v_enc {name}")
                axes[1, 0].plot(t, entry["u"][:, j_idx] * 1000.0, color=col, linewidth=1.1, label=f"u {name}")
                axes[1, 1].plot(t, entry["e_q"][:, j_idx] * 1000.0, color=col, linewidth=1.1, label=f"e_q {name}")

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
        if self.ctl.connected:
            conn_txt = f"Kết nối: {self.ctl.port_name}"
        else:
            conn_txt = "Kết nối: Chưa kết nối (" + ("GIẢ LẬP" if self.ctl.gia_lap else "COM") + ")"
        self.var_banner_conn.set(conn_txt)

        if self.quy_dao is None:
            self.var_banner_qd.set("Quỹ đạo: Chưa tạo")
        else:
            ik_err = int((self.quy_dao.meta.get("ik") or {}).get("n_failed", 0) or 0)
            self.var_banner_qd.set(
                f"Quỹ đạo '{self.quy_dao.meta.get('chuoi', '')}': {len(self.quy_dao)} điểm | IK lỗi: {ik_err}"
            )

        if self.ke_hoach is None:
            self.var_banner_kh.set("Khả thi: Chưa kiểm")
        else:
            st = "ĐẠT" if self.ke_hoach.ok else "KHÔNG ĐẠT"
            self.var_banner_kh.set(
                f"Khả thi: {st} ({self.ke_hoach.n_segments} MOVE, {self.ke_hoach.duration_s:.1f}s)"
            )

        mode_name = CHE_DO.get(self.ctl.ctrl_mode, str(self.ctl.ctrl_mode))
        ad_txt = "Áp dụng" if self.ctl.ctrl_ap_dung else "Quan sát"
        bt_txt = "BẬT" if self.var_bu_truoc.get() else "TẮT"
        self.var_banner_mode.set(f"Chế độ: {self.ctl.ctrl_mode} {mode_name} | {ad_txt} | Bù trước: {bt_txt}")

        self.var_safety_line.set(
            f"ON={int(self.ctl.on)} | HOMED={int(self.ctl.homed)} | RUNNING={int(self.ctl.running)} "
            f"| PAUSED={int(self.ctl.paused)} | FAULTS={self.ctl.faults} | QUEUE={self.ctl.queue_estimate}"
        )

        # Cập nhật bảng 6 khớp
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

        # Đồng bộ log điều khiển
        self.txt_ctrl_log.delete("1.0", tk.END)
        if self.ctl.logs:
            self.txt_ctrl_log.insert(tk.END, "\n".join(self.ctl.logs[-100:]) + "\n")
            self.txt_ctrl_log.see(tk.END)

    def _update_ghep_info_box(self) -> None:
        lines: List[str] = []
        if self.quy_dao is not None:
            qd = self.quy_dao
            ik_meta = qd.meta.get("ik") or {}
            lines.append(f"Chuỗi: '{qd.meta.get('chuoi', '')}' | Cỡ chữ: {qd.meta.get('co_chu_mm')} mm")
            lines.append(f"Số điểm: {len(qd)} | Số phần: {len(qd.tach_cac_phan())}")
            lines.append(f"Thời lượng video QuyDao: {float(qd.t_s[-1]):.2f} s")
            lines.append(f"Bút xuống: {int(np.sum(qd.but_xuong))}/{len(qd)} điểm | Điểm lỗi IK: {int(ik_meta.get('n_failed', 0) or 0)}")
            if qd.q_deg is None:
                lines.append("CẢNH BÁO: Không giải được IK cho một số điểm!")
        if self.ke_hoach is not None:
            kh = self.ke_hoach
            lines.append("-" * 38)
            lines.append(f"Kiểm tra khả thi: {'ĐẠT' if kh.ok else 'KHÔNG ĐẠT'}")
            lines.append(f"Lập lịch: {kh.n_points} điểm | {kh.n_segments} khung MOVE (28B/khung)")
            lines.append(f"Thời gian d1/d2/d3: {kh.phase_durations_s[0]:.2f} / {kh.phase_durations_s[1]:.2f} / {kh.phase_durations_s[2]:.2f} s")
            lines.append(f"Bù trước biến dạng: {'BẬT' if kh.bu_truoc else 'TẮT'}")
            for iss in kh.issues:
                lines.append(f"[LỖI] {iss}")
            for warn in kh.warnings:
                lines.append(f"[CẢNH BÁO] {warn}")
        self.txt_ghep_info.delete("1.0", tk.END)
        self.txt_ghep_info.insert(tk.END, "\n".join(lines))

    def on_tao_va_xem(self) -> Optional[QuyDao]:
        try:
            chuoi = self.var_chuoi.get().strip()
            if not chuoi:
                raise ValueError("Chưa nhập chuỗi ký tự")
            co_chu = float(_parse_float(self.var_co_chu.get(), "Cỡ chữ", 40.0) or 40.0)
            kc_chu = float(_parse_float(self.var_kc_chu.get(), "Khoảng chữ", 8.0) or 8.0)
            kc_dong = float(_parse_float(self.var_kc_dong.get(), "Khoảng dòng", 15.0) or 15.0)
            vx = _parse_float(self.var_giay_x.get(), "Tâm giấy X", None)
            vy = _parse_float(self.var_giay_y.get(), "Tâm giấy Y", None)
            vz = _parse_float(self.var_giay_z.get(), "Mặt giấy Z", None)
            kho_giay = self.var_kho_giay.get().strip() or "FREE"
            vi_tri: Dict[str, Any] = {"kho_giay": kho_giay}
            if vx is not None:
                vi_tri["x_mm"] = vx
            if vy is not None:
                vi_tri["y_mm"] = vy
            if vz is not None:
                vi_tri["z_mm"] = vz

            self.quy_dao = tao_quy_dao(
                chuoi,
                co_chu_mm=co_chu,
                khoang_chu=kc_chu,
                khoang_dong=kc_dong,
                vi_tri_giay=vi_tri,
            )
            self.ke_hoach = None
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
            vmax = _parse_int(self.var_vmax.get(), "V max")
            amax = _parse_int(self.var_amax.get(), "A max")
            self.ke_hoach = kiem_tra_quy_dao(
                self.quy_dao,
                spacing_mm=spacing,
                max_rate=vmax,
                max_accel=amax,
                bu_truoc=bool(self.var_bu_truoc.get()),
            )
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
                self.ctl.ket_noi_com(self.var_com_port.get(), int(self.var_baud.get()))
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
                bt_idx = np.flatnonzero(kh.but_xuong_planned)
                if len(bt_idx):
                    i0 = max(0, int(bt_idx[0]) - 50)
                    i1 = kh.n_points
                else:
                    n1, n2, _ = kh.phase_points
                    i0 = max(0, int(n1) - 1) if n2 > 0 else 0
                    i1 = min(kh.n_points, i0 + int(n2)) if n2 > 0 else kh.n_points
                pts = kh.points_goc[i0:i1]
                pd_sub = kh.but_xuong_planned[i0:i1]
                # Giới hạn 25 giây đầu chứa pha bút xuống để vẽ và tính 1 kHz phản hồi nhanh trên UI
                t_rel = pts[:, 0] - pts[0, 0]
                keep = t_rel <= 25.0
                if np.sum(keep) >= 10:
                    pts = pts[keep]
                    pd_sub = pd_sub[keep]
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

            bu_on = bool(self.var_sim_bu_truoc.get())
            tau_on = bool(self.var_sim_tau_lqg.get())
            self.sim_time_range = (float(t_arr[0]), float(t_arr[-1]))
            self.sim_results = mo_phong_3_che_do(
                q_rad,
                t_arr,
                but_xuong=pd_arr,
                bu_truoc=bu_on,
                use_tau_lqg=tau_on,
                luu_lich_su=True,
            )
            self._populate_sim_table()
            self._draw_lqr_plots()
            return self.sim_results
        except Exception as exc:
            self._show_error("Lỗi mô phỏng 3 chế độ", exc)
            return None

    def _populate_sim_table(self) -> None:
        for row_id in self.tree_sim.get_children():
            self.tree_sim.delete(row_id)
        if not self.sim_results:
            return
        bt_sfx = "+BT" if self.var_sim_bu_truoc.get() else ""
        tau_lbl = "tau" if (self.var_sim_bu_truoc.get() and self.var_sim_tau_lqg.get()) else "0"
        for name, entry in self.sim_results.items():
            m = entry["metrics"]
            lbl = f"{name}{bt_sfx}" if name != "LQG" else f"LQG_v2({tau_lbl}){bt_sfx}"
            tcp_rms = f"{m['TCP_RMS_mm']:.4f}" if m["TCP_RMS_mm"] is not None else "-"
            tcp_max = f"{m['TCP_max_mm']:.4f}" if m["TCP_max_mm"] is not None else "-"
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
    """Tự động chạy bài mẫu ở chế độ Giả lập và chụp đủ 4 tab vào out_dir/A2_*.png."""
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
    root.geometry("1320x840+40+30")
    root.update()

    # Chuẩn bị đủ dữ liệu thực trên cả 4 tab ở chế độ Giả lập (không COM)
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
        app.on_mo_phong_3_che_do()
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
            time.sleep(0.15)
            root.update()
            img = _grab_tk_window_win32(root)
            dest = out_dir / fname
            img.save(dest)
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
    args = parser.parse_args(argv)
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
