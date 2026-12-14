"""Unified Simulation Window: Measured B0 + Parametric C2 Curve (Cubic/Quintic + SO(3)) + Robot 6DOF IK/FK.

Does not import or write to E:/datn at runtime. Keeps MEASURED B0 playback strictly separate
from DERIVED curve trajectories and SIMULATION_ONLY / MEASURED Robot DH IK/FK playback.
"""
from __future__ import annotations

import math
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from .tinh_quy_dao_runtime.tinh_quy_dao import GiaoDien
from .trajectory_simulator import SimulatorData

FIT_MODE_LABELS = {
    "Làm trơn có dung sai (BOUNDED_SMOOTHING)": "bounded_smoothing",
    "Nội suy khớp điểm (EXACT_INTERPOLATION)": "exact_interpolation",
}
SPLINE_MODE_LABELS = {
    "Cubic spline C2 (Mặc định)": "cubic_c2",
    "Quintic spline (So sánh / Jerk)": "quintic",
}
TARGET_POINT_UI_LABELS = {
    "Đầu bút danh định (-88 mm)": "NOMINAL_TIP",
    "Tâm đáy marker (B0)": "MARKER_BASE",
    "Điểm tiếp xúc ước lượng": "CONTACT_ESTIMATE",
}


class TinhQuyDaoPlayer(GiaoDien):
    """Unified simulation window offering B0 playback, Parametric C2 Curve mode, and Robot 6DOF IK/FK."""

    def __init__(self, root: Any, initial_path: Path) -> None:
        import tkinter as tk
        from tkinter import ttk

        self.tk, self.root = tk, root
        self.data = SimulatorData(Path(initial_path))
        self.tier_var = tk.StringVar(value="accepted")
        self.frame_mode_var = tk.StringVar(value="b0")
        self.playing = False
        self.cur_idx = 0
        self._after_id = None
        self._setting_slider = False
        self.telemetry_var = tk.StringVar()

        # Curve state & controls (ĐIỀU CHỈNH PHẠM VI Items 1..10)
        self.curve_result: Optional[Dict[str, Any]] = None
        self.curve_enabled = False
        self.last_curve_export: Optional[Path] = None
        self.fit_mode_ui_var = tk.StringVar(value=list(FIT_MODE_LABELS)[0])
        self.spline_mode_ui_var = tk.StringVar(value=list(SPLINE_MODE_LABELS)[0])
        self.target_point_ui_var = tk.StringVar(value=list(TARGET_POINT_UI_LABELS)[0])
        self.curve_tolerance_var = tk.StringVar(value="3.0")
        self.curve_rot_tol_var = tk.StringVar(value="5.0")
        self.curve_subdiv_var = tk.StringVar(value="5")
        self.curve_first_var = tk.StringVar()
        self.curve_last_var = tk.StringVar()
        self.show_source_dots_var = tk.BooleanVar(value=True)
        self.show_straight_polyline_var = tk.BooleanVar(value=False)  # Rule 8: default OFF!
        self.show_marker_var = tk.BooleanVar(value=False)
        self.curve_summary_var = tk.StringVar(value="Chế độ đường cong: chưa dựng (đang xem điểm đo gốc).")
        self.b0_notice_var = tk.StringVar(
            value="Hiệu chuẩn PROVISIONAL_CALIBRATION. Dữ liệu đo trong B0; đường nối thẳng mặc định TẮT."
        )

        self.root.title("Mô phỏng — Quỹ đạo bút (B0 MEASURED / Đường cong C2) & Robot 6DOF (IK/FK)")
        self.root.geometry("1280x880")

        mode_bar = ttk.Frame(root, padding=(8, 6, 8, 2))
        mode_bar.pack(fill="x")
        ttk.Label(mode_bar, text="Chọn chế độ mô phỏng:", font=("Segoe UI", 9, "bold")).pack(side="left", padx=(0, 8))
        ttk.Button(mode_bar, text="1. Quỹ đạo bút & Đường cong tham số (B0)", command=lambda: self.select_mode("b0")).pack(side="left", padx=4)
        ttk.Button(mode_bar, text="2. Robot 6DOF bám quỹ đạo bằng IK/FK", command=lambda: self.select_mode("robot")).pack(side="left", padx=4)

        self.main_nb = ttk.Notebook(root)
        self.main_nb.pack(fill="both", expand=True, padx=6, pady=4)
        self.b0_tab = ttk.Frame(self.main_nb)
        self.robot_tab = ttk.Frame(self.main_nb)
        self.main_nb.add(self.b0_tab, text="Bút đo được & Đường cong C2 (B0)")
        self.main_nb.add(self.robot_tab, text="Robot 6DOF IK/FK")
        self.main_nb.bind("<<NotebookTabChanged>>", self._on_tab_changed)

        # ---- Tab 1: B0 Measured + Parametric Curve C2 Controls ----
        ttk.Label(self.b0_tab, textvariable=self.b0_notice_var, foreground="#925200", padding=(8, 4, 8, 0)).pack(anchor="w")

        row_c1 = ttk.Frame(self.b0_tab, padding=(8, 4))
        row_c1.pack(fill="x")
        ttk.Label(row_c1, text="Kiểu dựng:").pack(side="left")
        ttk.Combobox(row_c1, textvariable=self.fit_mode_ui_var, values=list(FIT_MODE_LABELS), state="readonly", width=36).pack(side="left", padx=(3, 8))
        ttk.Label(row_c1, text="Bậc spline:").pack(side="left")
        ttk.Combobox(row_c1, textvariable=self.spline_mode_ui_var, values=list(SPLINE_MODE_LABELS), state="readonly", width=26).pack(side="left", padx=(3, 8))
        ttk.Label(row_c1, text="Điểm dựng đường:").pack(side="left")
        tp_cb = ttk.Combobox(row_c1, textvariable=self.target_point_ui_var, values=list(TARGET_POINT_UI_LABELS), state="readonly", width=26)
        tp_cb.pack(side="left", padx=3)
        tp_cb.bind("<<ComboboxSelected>>", lambda _e: self._on_view_option_change())

        row_c2 = ttk.Frame(self.b0_tab, padding=(8, 2))
        row_c2.pack(fill="x")
        ttk.Button(row_c2, text="Tạo / Áp dụng đường cong", command=self.apply_curve).pack(side="left")
        ttk.Button(row_c2, text="Xem điểm đo gốc", command=self.show_measured).pack(side="left", padx=4)
        ttk.Button(row_c2, text="Xuất đường cong Excel", command=self.export_curve_excel).pack(side="left", padx=4)
        ttk.Button(row_c2, text="Mở đường cong Excel…", command=self.open_curve_excel).pack(side="left", padx=4)
        ttk.Button(row_c2, text="Gửi sang Robot 6DOF →", command=self.send_curve_to_robot).pack(side="left", padx=4)
        ttk.Label(row_c2, text="Dung sai XYZ (mm):").pack(side="left", padx=(10, 2))
        ttk.Entry(row_c2, textvariable=self.curve_tolerance_var, width=5).pack(side="left")
        ttk.Label(row_c2, text="Mật độ mẫu:").pack(side="left", padx=(8, 2))
        ttk.Entry(row_c2, textvariable=self.curve_subdiv_var, width=4).pack(side="left")
        ttk.Label(row_c2, text="Frame từ/đến:").pack(side="left", padx=(8, 2))
        ttk.Entry(row_c2, textvariable=self.curve_first_var, width=5).pack(side="left", padx=2)
        ttk.Entry(row_c2, textvariable=self.curve_last_var, width=5).pack(side="left", padx=2)

        row_c3 = ttk.Frame(self.b0_tab, padding=(8, 2))
        row_c3.pack(fill="x")
        ttk.Checkbutton(row_c3, text="Hiện điểm nguồn (chấm)", variable=self.show_source_dots_var, command=self._on_view_option_change).pack(side="left")
        ttk.Checkbutton(row_c3, text="Hiện đường nối thẳng gốc (đối chiếu)", variable=self.show_straight_polyline_var, command=self._on_view_option_change).pack(side="left", padx=10)
        ttk.Checkbutton(row_c3, text="Hiện tâm marker (B0)", variable=self.show_marker_var, command=self._on_view_option_change).pack(side="left", padx=4)
        ttk.Label(row_c3, textvariable=self.curve_summary_var, foreground="#1e3a8a", font=("Consolas", 8, "bold")).pack(side="right", padx=6)

        controls = ttk.Frame(self.b0_tab, padding=(8, 4))
        controls.pack(fill="x")
        self.play_btn = ttk.Button(controls, text="Phát", command=self.toggle_play)
        self.play_btn.pack(side="left")
        ttk.Button(controls, text="Về đầu", command=self.reset).pack(side="left", padx=5)
        ttk.Button(controls, text="Mẫu trước", command=lambda: self.set_index(self.cur_idx - 1)).pack(side="left")
        ttk.Button(controls, text="Mẫu sau", command=lambda: self.set_index(self.cur_idx + 1)).pack(side="left", padx=5)
        self.speed_var = tk.StringVar(value="1x")
        ttk.Combobox(controls, textvariable=self.speed_var, values=("0.25x", "0.5x", "1x", "2x"), state="readonly", width=7).pack(side="right")

        self.slider = ttk.Scale(self.b0_tab, from_=0, to=max(1, len(self.data.rows("accepted")) - 1), command=self._seek)
        self.slider.pack(fill="x", padx=10)
        ttk.Label(self.b0_tab, textvariable=self.telemetry_var, font=("Consolas", 8), padding=(10, 3), wraplength=1220, justify="left").pack(fill="x")

        self._dung_minh_hoa(self.b0_tab)
        self.canvas = self.cv_quy_dao
        self._init_persistent_b0_artists()

        self._raw_arrays = self.data.trajectory_arrays("accepted", "b0")
        self._arrays = self._raw_arrays
        self._bounds = self.data.bounds("accepted", "b0")
        self._rows = self.data.rows("accepted")
        self._play_rows: List[Dict[str, Any]] = self._rows

        # Build the robot tab only when requested; measured playback needs no IK UI.
        self._robot_panel = None

        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self._refresh_static_paths()
        self.set_index(0)

    @property
    def robot_panel(self):
        if self._robot_panel is None:
            from .robot_simulator import RobotTrajectoryPanel
            self._robot_panel = RobotTrajectoryPanel(
                self.robot_tab,
                source_xlsx_path=self.data.path,
                run_dir=self.data.path.parent,
                calibration_status=str(self.data.metadata.get("calibration_status", "PROVISIONAL_CALIBRATION")),
            )
        return self._robot_panel

    def _selected_target_point(self) -> str:
        return TARGET_POINT_UI_LABELS.get(self.target_point_ui_var.get(), "NOMINAL_TIP")

    def _init_persistent_b0_artists(self) -> None:
        ax = self.ax_quy_dao
        ax.clear()
        ax.view_init(25.0, -60.0)
        self._l_source_dots = ax.plot([], [], [], "o", color="#64748b", markersize=2.8, alpha=0.65, label="Điểm nguồn")[0]
        self._l_straight_ref = ax.plot([], [], [], "--", color="#94a3b8", linewidth=0.9, alpha=0.65, label="Đo nối thẳng (đối chiếu)")[0]
        self._l_marker_bg = ax.plot([], [], [], "-", color="#cbd5e1", linewidth=0.9, label="Tâm marker")[0]
        self._l_curve_path = ax.plot([], [], [], "-", color="#0284c7", linewidth=2.0, label="Đường cong C2")[0]
        self._l_pen_stick = ax.plot([], [], [], "-", color="#111827", linewidth=3.2)[0]
        self._l_pen_marker = ax.plot([], [], [], "o", color="#125fbd", markersize=5)[0]
        self._l_pen_tip = ax.plot([], [], [], "o", color="#dc2626", markersize=5)[0]
        self._triad_cur = [ax.plot([], [], [], color=c, linewidth=2.0)[0] for c in ("r", "g", "b")]
        self._txt_missing = ax.text2D(0.03, 0.90, "", transform=ax.transAxes, color="#b91c1c", fontweight="bold", fontsize=9)
        ax.set_xlabel("X (mm)")
        ax.set_ylabel("Y (mm)")
        ax.set_zlabel("Z (mm)")
        ax.legend(loc="upper right", fontsize=7)

    def _on_view_option_change(self) -> None:
        self._refresh_static_paths()
        self.set_index(self.cur_idx)

    def _refresh_static_paths(self) -> None:
        raw = self._raw_arrays
        tp = self._selected_target_point()
        use_marker = (tp == "MARKER_BASE")
        src_x = raw["bx"] if use_marker else raw["tx"]
        src_y = raw["by"] if use_marker else raw["ty"]
        src_z = raw["bz"] if use_marker else raw["tz"]

        if self.show_source_dots_var.get():
            self._l_source_dots.set_data_3d(src_x, src_y, src_z)
            self._l_source_dots.set_visible(True)
        else:
            self._l_source_dots.set_visible(False)

        if self.show_straight_polyline_var.get():
            self._l_straight_ref.set_data_3d(src_x, src_y, src_z)
            self._l_straight_ref.set_visible(True)
        else:
            self._l_straight_ref.set_visible(False)

        if self.curve_enabled and self.curve_result is not None:
            arr = self._arrays
            sm = self.curve_result.get("settings", {}).get("spline_mode", "cubic_c2")
            fm = self.curve_result.get("settings", {}).get("fit_mode", "bounded_smoothing")
            col = "#0284c7" if sm == "cubic_c2" else "#7c3aed"
            lbl = ("Cubic C2 " if sm == "cubic_c2" else "Quintic ") + ("khớp điểm" if fm == "exact_interpolation" else "làm trơn")
            self._l_curve_path.set_color(col)
            self._l_curve_path.set_label(lbl)
            self._l_curve_path.set_data_3d(arr["px"], arr["py"], arr["pz"])
            self._l_curve_path.set_visible(True)
            if self.show_marker_var.get():
                self._l_marker_bg.set_data_3d(arr["bx"], arr["by"], arr["bz"])
                self._l_marker_bg.set_visible(True)
            else:
                self._l_marker_bg.set_visible(False)
        else:
            self._l_curve_path.set_visible(False)
            if self.show_marker_var.get():
                self._l_marker_bg.set_data_3d(raw["bx"], raw["by"], raw["bz"])
                self._l_marker_bg.set_visible(True)
            else:
                self._l_marker_bg.set_visible(False)

        ax = self.ax_quy_dao
        for setter, limits in zip((ax.set_xlim, ax.set_ylim, ax.set_zlim), self._bounds):
            setter(*limits)
        ax.set_box_aspect(tuple(max(1.0, hi - lo) for lo, hi in self._bounds))
        ax.legend(loc="upper right", fontsize=7)
        self.canvas.draw_idle()

    def select_mode(self, mode: str) -> None:
        if mode == "robot":
            self.pause()
            self.robot_panel  # Materialize even when no saved robot file exists.
            self.main_nb.select(self.robot_tab)
            rx = self.data.path.parent / "robot_trajectory.xlsx"
            if self.last_curve_export is None and rx.is_file() and self.robot_panel.dataset is None:
                self.robot_panel.load_robot_xlsx(rx)
        else:
            if self._robot_panel is not None:
                self._robot_panel.pause()
            self.main_nb.select(self.b0_tab)

    def _on_tab_changed(self, _ev: Any = None) -> None:
        cur = self.main_nb.select()
        if str(cur) == str(self.robot_tab):
            self.pause()
            self.robot_panel
            rx = self.data.path.parent / "robot_trajectory.xlsx"
            if self.last_curve_export is None and rx.is_file() and self.robot_panel.dataset is None:
                self.robot_panel.load_robot_xlsx(rx)
        else:
            if self._robot_panel is not None:
                self._robot_panel.pause()

    def _seek(self, value: Any) -> None:
        if not self._setting_slider:
            self.pause()
            self.set_index(round(float(value)))

    def _activate_curve_result(self, result: Dict[str, Any]) -> None:
        from .curve_smoothing import curve_arrays
        self.curve_result = result
        self.curve_enabled = True
        self._arrays = curve_arrays(result)
        self._play_rows = result["samples"]
        self.slider.config(from_=0, to=max(1, len(self._play_rows) - 1))
        self.main_nb.tab(self.b0_tab, text="Đường cong C2 (DẪN XUẤT)")

        fitted = [s for s in result["segments"] if s.get("fitted")]
        max_dev = max((s["max_source_deviation_mm"] for s in fitted), default=0.0)
        max_ov = max((s["max_chord_deviation_mm"] for s in fitted), default=0.0)
        warns = sum(1 for s in fitted if s.get("oscillation_warning"))
        c2_ok = all(s.get("is_c2_continuous") for s in fitted if s.get("count", 0) >= 4)
        st = result.get("settings", {})
        fm_can = result.get("fit_mode_canonical") or ("EXACT_INTERPOLATION" if st.get("fit_mode") == "exact_interpolation" else "ROBUST_BOUNDED_SMOOTHING")
        acc_st = result.get("acceptance_status", "REVIEW")
        self.b0_notice_var.set(
            f"QUỸ ĐẠO DẪN XUẤT [{result['trajectory_kind']}] | Trạng thái: {acc_st} | Hướng: {result.get('orientation_causality','OFFLINE_USES_FUTURE_FRAMES')}"
        )
        self.curve_summary_var.set(
            f"{fm_can} [{acc_st}] | Mẫu={len(self._play_rows)} | Lệch max={max_dev:.3f}mm | Overshoot max={max_ov:.2f}mm | C2={c2_ok} | Warn={warns}"
        )
        self._refresh_static_paths()
        self.set_index(0)

    def apply_curve(self) -> Optional[Dict[str, Any]]:
        from tkinter import messagebox
        from .curve_smoothing import CurveSettings, build_curve

        self.pause()
        try:
            settings = CurveSettings(
                spline_mode=SPLINE_MODE_LABELS[self.spline_mode_ui_var.get()],
                fit_mode=FIT_MODE_LABELS[self.fit_mode_ui_var.get()],
                target_point=self._selected_target_point(),
                max_deviation_mm=float(self.curve_tolerance_var.get()),
                max_rot_deviation_deg=float(self.curve_rot_tol_var.get()),
                subdivisions=int(self.curve_subdiv_var.get()),
                first_frame=int(self.curve_first_var.get()) if self.curve_first_var.get().strip() else None,
                last_frame=int(self.curve_last_var.get()) if self.curve_last_var.get().strip() else None,
            )
            result = build_curve(self.data, settings)
            if not result["samples"]:
                raise ValueError("Không có đoạn liên tục đủ dữ liệu trong khoảng đã chọn.")
            self._activate_curve_result(result)
            return result
        except Exception as exc:
            messagebox.showerror("Chưa tạo được đường cong", str(exc), parent=self.root)
            return None

    def show_measured(self) -> None:
        self.pause()
        self.curve_enabled = False
        self._arrays = self._raw_arrays
        self._play_rows = self._rows
        self.slider.config(from_=0, to=max(1, len(self._play_rows) - 1))
        self.main_nb.tab(self.b0_tab, text="Bút đo được & Đường cong C2 (B0)")
        self.b0_notice_var.set("Hiệu chuẩn PROVISIONAL_CALIBRATION. Dữ liệu đo trong B0; đường nối thẳng mặc định TẮT.")
        self.curve_summary_var.set("Chế độ điểm đo gốc (không nối thẳng mặc định).")
        self._refresh_static_paths()
        self.set_index(min(self.cur_idx, len(self._play_rows) - 1))

    def export_curve_excel(self) -> Optional[Path]:
        from tkinter import messagebox
        from .curve_smoothing import export_curve

        if self.apply_curve() is None:
            return None
        try:
            output = export_curve(self.curve_result, self.data.path.parent / "curve_runs")  # type: ignore[arg-type]
            self.last_curve_export = output
            self.robot_panel.set_source_file(output / "curve_trajectory.xlsx", run_dir=output)
            messagebox.showinfo(
                "Đã xuất đường cong",
                f"{output}\nFile đường cong dẫn xuất gồm CURVE_SAMPLES, SOURCE_TIMELINE, SEGMENT_METRICS và METADATA.\nĐã gán làm nguồn sẵn sàng cho Robot 6DOF.",
                parent=self.root,
            )
            return output
        except Exception as exc:
            messagebox.showerror("Không xuất được đường cong", str(exc), parent=self.root)
            return None

    def send_curve_to_robot(self) -> Optional[Dict[str, Any]]:
        out_dir = self.last_curve_export
        if not self.curve_enabled or out_dir is None or not (out_dir / "curve_trajectory.xlsx").is_file():
            out_dir = self.export_curve_excel()
            if out_dir is None:
                return None
        curve_xlsx = out_dir / "curve_trajectory.xlsx"
        self.robot_panel.set_source_file(curve_xlsx, run_dir=out_dir)
        self.select_mode("robot")
        return self.robot_panel.compute_and_load(force=False)

    def open_curve_excel(self) -> None:
        from tkinter import filedialog, messagebox
        from .curve_smoothing import read_curve

        init_dir = str(self.data.path.parent / "curve_runs") if (self.data.path.parent / "curve_runs").exists() else str(self.data.path.parent)
        path = filedialog.askopenfilename(
            parent=self.root,
            initialdir=init_dir,
            title="Mở file đường cong Excel đã xuất",
            filetypes=[("Đường cong Excel", "curve_trajectory*.xlsx *.xlsx")],
        )
        if not path:
            return
        try:
            result = read_curve(path, self.data)
            self.pause()
            self.last_curve_export = Path(path).resolve().parent
            self.robot_panel.set_source_file(Path(path).resolve(), run_dir=self.last_curve_export)
            # Sync UI point & mode selectors with reopened file
            tp = result.get("target_point", "NOMINAL_TIP")
            for k, v in TARGET_POINT_UI_LABELS.items():
                if v == tp:
                    self.target_point_ui_var.set(k)
            st = result.get("settings", {})
            for k, v in SPLINE_MODE_LABELS.items():
                if v == st.get("spline_mode"):
                    self.spline_mode_ui_var.set(k)
            for k, v in FIT_MODE_LABELS.items():
                if v == st.get("fit_mode"):
                    self.fit_mode_ui_var.set(k)
            self._activate_curve_result(result)
        except Exception as exc:
            messagebox.showerror("Không mở được đường cong", str(exc), parent=self.root)

    def set_index(self, index: int) -> None:
        if not self._play_rows:
            return
        n = len(self._play_rows)
        self.cur_idx = min(n - 1, max(0, int(index)))
        self._setting_slider = True
        self.slider.set(self.cur_idx)
        self._setting_slider = False
        row = self._play_rows[self.cur_idx]

        nan_a = np.array([math.nan], dtype=np.float64)
        nan1 = (nan_a, nan_a, nan_a)

        def _s3(ln: Any, xs: Any, ys: Any, zs: Any) -> None:
            ln.set_data_3d(np.asarray(xs, dtype=np.float64), np.asarray(ys, dtype=np.float64), np.asarray(zs, dtype=np.float64))

        if self.curve_enabled and self.curve_result is not None:
            pose = row["pose"]
            xyz = np.asarray(pose["xyz"], dtype=np.float64)
            tip = np.asarray(pose["tip"], dtype=np.float64)
            rot = pose["R"]
            _s3(self._l_pen_stick, [xyz[0], tip[0]], [xyz[1], tip[1]], [xyz[2], tip[2]])
            _s3(self._l_pen_marker, [xyz[0]], [xyz[1]], [xyz[2]])
            _s3(self._l_pen_tip, [tip[0]], [tip[1]], [tip[2]])
            for axis, ln in enumerate(self._triad_cur):
                end = xyz + rot[:, axis] * 18.0
                _s3(ln, [xyz[0], end[0]], [xyz[1], end[1]], [xyz[2], end[2]])
            self._txt_missing.set_text("")

            seg_id = row["segment_id"]
            seg_info = next((s for s in self.curve_result["segments"] if s["segment_id"] == seg_id), {})
            pts_txt = str(row["pts"]) if row.get("pts") is not None else f"nội_suy(f{row['left_frame_id']}..f{row['right_frame_id']})"
            tgt_xyz = pose.get("target_xyz", pose["tip"])
            status = (
                f"DẪN XUẤT {self.curve_result['trajectory_kind']} | Mẫu {self.cur_idx+1}/{n} (ID={row.get('sample_id', self.cur_idx+1)}) | "
                f"Seg={seg_id} [{seg_info.get('continuity_achieved','')}] | t={row['timestamp_s']:.6f}s | {row['sample_kind']} | PTS={pts_txt}\n"
                f"Target({row.get('target_point','NOMINAL_TIP')})=({tgt_xyz[0]:.2f}, {tgt_xyz[1]:.2f}, {tgt_xyz[2]:.2f}) mm | "
                f"RPY=({pose['rpy'][0]:.2f}°, {pose['rpy'][1]:.2f}°, {pose['rpy'][2]:.2f}°) | "
                f"|v|={row.get('speed_mm_s',0):.1f} mm/s | |a|={row.get('accel_mm_s2',0):.1f} mm/s² | |j|={row.get('jerk_mm_s3',0):.0f} mm/s³ | |ω|={row.get('ang_vel_deg_s',0):.1f}°/s"
            )
            self.l_R.config(text=np.array2string(rot, precision=4, suppress_small=True))
            self.l_goc.config(text=f"Hướng bút SO(3) ({self.curve_result['orientation_method']})")
            self.l_xem.config(text=f"{self.data.path.name} · ĐƯỜNG CONG DẪN XUẤT ({row.get('target_point','NOMINAL_TIP')})")
        else:
            pose = row["b0"]
            if pose["valid"]:
                xyz, tip, rot = np.asarray(pose["xyz"]), np.asarray(pose["tip"]), pose["R"]
                _s3(self._l_pen_stick, [xyz[0], tip[0]], [xyz[1], tip[1]], [xyz[2], tip[2]])
                _s3(self._l_pen_marker, [xyz[0]], [xyz[1]], [xyz[2]])
                _s3(self._l_pen_tip, [tip[0]], [tip[1]], [tip[2]])
                for axis, ln in enumerate(self._triad_cur):
                    end = xyz + rot[:, axis] * 18.0
                    _s3(ln, [xyz[0], end[0]], [xyz[1], end[1]], [xyz[2], end[2]])
                self._txt_missing.set_text("")
                self.l_R.config(text=np.array2string(rot, precision=4, suppress_small=True))
                self.l_goc.config(text="Hướng bút từ quaternion đo gốc")
                tp = self._selected_target_point()
                tp_xyz = pose["xyz"] if tp == "MARKER_BASE" else pose["tip"]
                status = (
                    f"MEASURED Frame {row['frame_id']} ({self.cur_idx+1}/{n}) · t={row['timestamp_s']:.6f}s · PTS={row['pts']} · {row['pose_status']}\n"
                    f"{tp} XYZ (mm): ({tp_xyz[0]:.3f}, {tp_xyz[1]:.3f}, {tp_xyz[2]:.3f}) | "
                    f"Roll/Pitch/Yaw (°): ({pose['rpy'][0]:.3f}, {pose['rpy'][1]:.3f}, {pose['rpy'][2]:.3f})"
                )
            else:
                self._l_pen_stick.set_data_3d(*nan1)
                self._l_pen_marker.set_data_3d(*nan1)
                self._l_pen_tip.set_data_3d(*nan1)
                for ln in self._triad_cur:
                    ln.set_data_3d(*nan1)
                self._txt_missing.set_text(f"MẤT DỮ LIỆU f{row['frame_id']} ({row['pose_status']})\nKhông nội suy • Không giữ cũ")
                self.l_R.config(text="")
                self.l_goc.config(text="Mất dữ liệu / cần kiểm tra")
                status = (
                    f"MEASURED Frame {row['frame_id']} ({self.cur_idx+1}/{n}) · t={row['timestamp_s']:.6f}s · {row['pose_status']}\n"
                    "Không có pose được chấp nhận — không nội suy, không giữ lại pose cũ."
                )
            self.l_xem.config(text=f"{self.data.path.name} · B0 cố định · MEASURED (nối thẳng mặc định TẮT)")

        self.telemetry_var.set(status)
        self.canvas.draw_idle()

    def pause(self) -> None:
        self.playing = False
        self.play_btn.config(text="Phát")
        if self._after_id is not None:
            self.root.after_cancel(self._after_id)
            self._after_id = None

    def reset(self) -> None:
        self.pause()
        self.set_index(0)

    def toggle_play(self) -> None:
        if self.playing:
            self.pause()
            return
        if self.cur_idx >= len(self._play_rows) - 1:
            self.set_index(0)
        self.playing = True
        self.play_btn.config(text="Tạm dừng")
        self._wall_start = time.perf_counter()
        self._time_start = float(self._play_rows[self.cur_idx]["timestamp_s"])
        self._speed = float(self.speed_var.get().rstrip("x"))
        self._next()

    def _next(self) -> None:
        self._after_id = None
        if not self.playing or self.cur_idx >= len(self._play_rows) - 1:
            self.pause()
            return
        cur_row = self._play_rows[self.cur_idx]
        nxt_row = self._play_rows[self.cur_idx + 1]
        next_time = float(nxt_row["timestamp_s"])
        if not math.isfinite(next_time):
            self.pause()
            return
        # When jumping across a segment break in curve mode, step after a brief visual pause without interpolating gap
        if self.curve_enabled and nxt_row.get("segment_id") != cur_row.get("segment_id"):
            delay = max(30, min(400, round((next_time - float(cur_row["timestamp_s"])) * 1000 / max(0.1, self._speed))))
            self._after_id = self.root.after(delay, self._advance_cross_gap)
            return
        due = self._wall_start + (next_time - self._time_start) / max(0.1, self._speed)
        delay = max(1, round((due - time.perf_counter()) * 1000))
        self._after_id = self.root.after(delay, self._advance)

    def _advance_cross_gap(self) -> None:
        self._after_id = None
        if self.playing:
            self.set_index(self.cur_idx + 1)
            self._wall_start = time.perf_counter()
            self._time_start = float(self._play_rows[self.cur_idx]["timestamp_s"])
            self._next()

    def _advance(self) -> None:
        self._after_id = None
        if self.playing:
            self.set_index(self.cur_idx + 1)
            self._next()

    def close(self) -> None:
        self.pause()
        if self._robot_panel is not None:
            self._robot_panel.pause()
        self.root.destroy()
