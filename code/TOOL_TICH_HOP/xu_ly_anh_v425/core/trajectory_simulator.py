"""3D Visual Pen Trajectory Simulator driven directly by trajectory.xlsx or CSV exports.

Visual-measurement playback only (no video re-processing, no IK/FK, no robot control).
Breaks paths cleanly at missing/unaccepted intervals without interpolation or stale hold.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from .b0_reference import quat_to_R, TCP_LOCAL_MM, TIP_LOCAL_MM
from .xlsx_export import VALID_POSE_STATUSES, read_trajectory_xlsx

SHAFT_TOP_LOCAL_MM = np.array([0.0, 0.0, 43.5], dtype=np.float64)


def _sf(v: Any) -> float:
    if v is None or v == "" or str(v).strip().lower() in ("none", "null", "nan"):
        return math.nan
    try:
        fv = float(v)
        return fv if math.isfinite(fv) else math.nan
    except (TypeError, ValueError):
        return math.nan


def _parse_tier_rows(raw_rows: List[Dict[str, Any]], tier: str, manifest: Dict[str, Any]) -> List[Dict[str, Any]]:
    out: List[Dict[str, Any]] = []
    prev_ts: Optional[float] = None
    for raw in raw_rows:
        fid_f = _sf(raw.get("frame_id"))
        fid = int(fid_f) if math.isfinite(fid_f) else len(out)
        ts = _sf(raw.get("timestamp_s"))
        dt = _sf(raw.get("delta_t_s"))
        if not math.isfinite(dt) and math.isfinite(ts) and prev_ts is not None:
            dt = ts - prev_ts
        if math.isfinite(ts):
            prev_ts = ts

        st = str(raw.get("pose_status", "TRACKING_LOST"))
        tr = str(raw.get("trust_tier", ""))
        acc_flag = raw.get("accepted_intrinsic") in (True, "True", "true", "1", 1) or tr == "ACCEPTED_INTRINSIC"

        def _extract(prefix_style: str) -> Dict[str, Any]:
            if prefix_style == "xlsx_primary":
                kx, ky, kz = ("X_mm", "Y_mm", "Z_mm")
                kr, kp, kyw = ("Roll_deg", "Pitch_deg", "Yaw_deg")
                kqx, kqy, kqz, kqw = ("qx", "qy", "qz", "qw")
                ktx, kty, ktz = ("TCP_X_mm", "TCP_Y_mm", "TCP_Z_mm")
                knx, kny, knz = ("Nominal_Tip_X_mm", "Nominal_Tip_Y_mm", "Nominal_Tip_Z_mm")
            elif prefix_style == "xlsx_cam":
                kx, ky, kz = ("Cam_X_mm", "Cam_Y_mm", "Cam_Z_mm")
                kr, kp, kyw = ("Cam_Roll_deg", "Cam_Pitch_deg", "Cam_Yaw_deg")
                kqx, kqy, kqz, kqw = ("Cam_qx", "Cam_qy", "Cam_qz", "Cam_qw")
                ktx, kty, ktz = ("tcp_x_cam_mm", "tcp_y_cam_mm", "tcp_z_cam_mm")
                knx, kny, knz = ("tip_x_cam_mm", "tip_y_cam_mm", "tip_z_cam_mm")
            elif prefix_style == "csv_rel":
                kx, ky, kz = ("x_rel_mm", "y_rel_mm", "z_rel_mm")
                kr, kp, kyw = ("roll_rel_deg", "pitch_rel_deg", "yaw_rel_deg")
                kqx, kqy, kqz, kqw = ("qx_rel", "qy_rel", "qz_rel", "qw_rel")
                ktx, kty, ktz = ("tcp_x_rel_mm", "tcp_y_rel_mm", "tcp_z_rel_mm")
                knx, kny, knz = ("tip_x_rel_mm", "tip_y_rel_mm", "tip_z_rel_mm")
            elif prefix_style == "csv_b0":
                kx, ky, kz = ("x_B0_mm", "y_B0_mm", "z_B0_mm")
                kr, kp, kyw = ("roll_B0_deg", "pitch_B0_deg", "yaw_B0_deg")
                kqx, kqy, kqz, kqw = ("qx_rel", "qy_rel", "qz_rel", "qw_rel")
                ktx, kty, ktz = ("tcp_x_rel_mm", "tcp_y_rel_mm", "tcp_z_rel_mm")
                knx, kny, knz = ("nominal_tip_x_B0_mm", "nominal_tip_y_B0_mm", "nominal_tip_z_B0_mm")
            else:
                kx, ky, kz = ("x_mm", "y_mm", "z_mm")
                kr, kp, kyw = ("roll_deg", "pitch_deg", "yaw_deg")
                kqx, kqy, kqz, kqw = ("qx", "qy", "qz", "qw")
                ktx, kty, ktz = ("tcp_x_cam_mm", "tcp_y_cam_mm", "tcp_z_cam_mm")
                knx, kny, knz = ("tip_x_cam_mm", "tip_y_cam_mm", "tip_z_cam_mm")

            xyz = (_sf(raw.get(kx)), _sf(raw.get(ky)), _sf(raw.get(kz)))
            rpy = (_sf(raw.get(kr)), _sf(raw.get(kp)), _sf(raw.get(kyw)))
            quat = (_sf(raw.get(kqx)), _sf(raw.get(kqy)), _sf(raw.get(kqz)), _sf(raw.get(kqw)))
            valid = (
                st in VALID_POSE_STATUSES
                and all(math.isfinite(v) for v in xyz)
                and all(math.isfinite(v) for v in quat)
                and sum(q * q for q in quat) > 1e-12
            )
            if not valid:
                return {"valid": False, "xyz": (math.nan,) * 3, "rpy": (math.nan,) * 3, "quat": (math.nan,) * 4, "tcp": (math.nan,) * 3, "tip": (math.nan,) * 3}
            R = quat_to_R(*quat)
            p_vec = np.asarray(xyz, dtype=np.float64)
            tcp = (_sf(raw.get(ktx)), _sf(raw.get(kty)), _sf(raw.get(ktz)))
            if not all(math.isfinite(v) for v in tcp):
                t_c = R @ TCP_LOCAL_MM + p_vec
                tcp = (float(t_c[0]), float(t_c[1]), float(t_c[2]))
            tip = (_sf(raw.get(knx)), _sf(raw.get(kny)), _sf(raw.get(knz)))
            if not all(math.isfinite(v) for v in tip):
                n_c = R @ TIP_LOCAL_MM + p_vec
                tip = (float(n_c[0]), float(n_c[1]), float(n_c[2]))
            cx_c = _sf(raw.get("contact_x_B0_mm") if "contact_x_B0_mm" in raw else raw.get("Contact_X_mm"))
            cy_c = _sf(raw.get("contact_y_B0_mm") if "contact_y_B0_mm" in raw else raw.get("Contact_Y_mm"))
            cz_c = _sf(raw.get("contact_z_B0_mm") if "contact_z_B0_mm" in raw else raw.get("Contact_Z_mm"))
            contact = (
                {"valid": True, "xyz": (cx_c, cy_c, cz_c), "source": str(raw.get("contact_3d_source", "DERIVED_NIB_CONTACT"))}
                if (math.isfinite(cx_c) and math.isfinite(cy_c) and math.isfinite(cz_c))
                else {"valid": False, "xyz": (math.nan, math.nan, math.nan), "source": ""}
            )
            return {"valid": True, "xyz": xyz, "rpy": rpy, "quat": quat, "tcp": tcp, "tip": tip, "R": R, "contact": contact}

        is_xlsx_style = "X_mm" in raw
        if is_xlsx_style:
            coord_raw = str(raw.get("coordinate_frame") or "")
            p_pose = _extract("xlsx_primary")
            c_pose = _extract("xlsx_cam")
            b0_pose = p_pose if ("B0" in coord_raw or str(raw.get("reference_frame_id", "")).strip() not in ("", "None")) else c_pose
        else:
            b0_pose = _extract("csv_rel") if math.isfinite(_sf(raw.get("x_rel_mm"))) else (
                _extract("csv_b0") if math.isfinite(_sf(raw.get("x_B0_mm"))) else _extract("csv_cam")
            )
            c_pose = _extract("csv_cam")
            if tier == "accepted" and raw.get("accepted_intrinsic") is not None and not acc_flag:
                b0_pose = {"valid": False, "xyz": (math.nan,) * 3, "rpy": (math.nan,) * 3, "quat": (math.nan,) * 4, "tcp": (math.nan,) * 3, "tip": (math.nan,) * 3}
                c_pose = dict(b0_pose)

        out.append({
            "frame_id": fid,
            "pts": str(raw.get("pts", "")),
            "time_base": str(raw.get("time_base", "")),
            "timestamp_s": ts,
            "delta_t_s": dt,
            "pose_status": st,
            "measurement_source": str(raw.get("measurement_source", "NONE")),
            "observation_source": str(raw.get("observation_source") or raw.get("measurement_source", "NONE")),
            "estimate_source": str(raw.get("estimate_source", "")),
            "acceptance_decision": str(raw.get("acceptance_decision", "")),
            "review_required": raw.get("review_required") in (True, "True", "true", "1", 1),
            "accepted_for_downstream": raw.get("accepted_for_downstream") in (True, "True", "true", "1", 1) if raw.get("accepted_for_downstream") is not None else acc_flag,
            "b0_mode": str(raw.get("b0_mode", "")),
            "trust_tier": tr or ("ACCEPTED_INTRINSIC" if b0_pose["valid"] else "LOST_OR_NOT_PROCESSED"),
            "review_reason": str(raw.get("review_reason") or raw.get("trust_reason") or ""),
            "reprojection_error_px": _sf(raw.get("reprojection_error_px")),
            "fisher_sigma_z_mm": _sf(raw.get("fisher_sigma_z_mm")),
            "coordinate_frame": str(raw.get("coordinate_frame") or "B0_FIXED"),
            "reference_frame_id": str(raw.get("reference_frame_id", manifest.get("reference_frame_id", ""))),
            "calibration_status": str(raw.get("calibration_status", manifest.get("calibration_status", "PROVISIONAL_CALIBRATION"))),
            "geometry_version": str(raw.get("geometry_version", manifest.get("geometry_version", ""))),
            "processing_mode": str(raw.get("processing_mode", manifest.get("mode", ""))),
            "optimization_stage": str(raw.get("optimization_stage", manifest.get("optimization_stage", ""))),
            "b0": b0_pose,
            "camera": c_pose,
        })
    return out


class SimulatorData:
    """Read-only loader for trajectory.xlsx or exported CSV trajectories."""

    def __init__(self, source_path: Path) -> None:
        p = Path(source_path).resolve()
        if p.is_dir():
            if (p / "trajectory.xlsx").exists():
                p = p / "trajectory.xlsx"
            elif (p / "trajectory_diagnostic.csv").exists():
                p = p / "trajectory_diagnostic.csv"
            elif (p / "trajectory_final.csv").exists():
                p = p / "trajectory_final.csv"
            else:
                raise FileNotFoundError(f"No trajectory.xlsx or trajectory CSV found in {p}")
        self.path = p
        self.source_type = p.suffix.lower().lstrip(".")
        self.metadata: Dict[str, Any] = {}
        self.summary: Dict[str, Any] = {}

        if self.source_type == "xlsx":
            wb = read_trajectory_xlsx(p)
            self.metadata = {str(k): v for k, v in wb["metadata"].items()}
            self.summary = {str(k): v for k, v in wb["summary"].items()}
            self.tiers: Dict[str, List[Dict[str, Any]]] = {
                "accepted": _parse_tier_rows(wb["accepted"], "accepted", self.metadata),
                "diagnostic": _parse_tier_rows(wb["diagnostic"], "diagnostic", self.metadata),
            }
        elif self.source_type == "csv":
            with p.open("r", encoding="utf-8-sig", newline="") as f:
                raw_rows = list(csv.DictReader(f))
            man_path = p.parent / "manifest.json"
            if man_path.exists():
                m = json.loads(man_path.read_text("utf-8-sig"))
                self.metadata = {
                    "run_status": m.get("status", "UNKNOWN"),
                    "source_video": m.get("source", ""),
                    "mode": m.get("mode", ""),
                    "optimization_stage": m.get("optimization_stage", ""),
                    "calibration_status": m.get("calibration_status", "PROVISIONAL_CALIBRATION"),
                    "geometry_version": m.get("geometry_version", ""),
                    "reference_frame_id": m.get("reference_frame_id", ""),
                    "source_frames": m.get("source_frames", len(raw_rows)),
                }
            # If user directly opens diagnostic/final CSV, build both views if accepted_intrinsic column exists
            self.tiers = {
                "accepted": _parse_tier_rows(raw_rows, "accepted", self.metadata),
                "diagnostic": _parse_tier_rows(raw_rows, "diagnostic", self.metadata),
            }
        else:
            raise ValueError(f"Unsupported trajectory file type: {p.suffix}")

        if not self.tiers["accepted"] and not self.tiers["diagnostic"]:
            raise ValueError(f"No trajectory rows found in {p}")

    def rows(self, tier: str = "accepted") -> List[Dict[str, Any]]:
        return self.tiers.get(tier, self.tiers["accepted"])

    def trajectory_arrays(self, tier: str = "accepted", frame_mode: str = "b0") -> Dict[str, np.ndarray]:
        rlist = self.rows(tier)
        bx, by, bz, tx, ty, tz = [], [], [], [], [], []
        prev_fid: Optional[int] = None
        for r in rlist:
            fid = int(r["frame_id"])
            if prev_fid is not None and fid - prev_fid > 1:
                for arr in (bx, by, bz, tx, ty, tz):
                    arr.append(math.nan)
            p = r["b0"] if frame_mode == "b0" else r["camera"]
            if p["valid"]:
                bx.append(p["xyz"][0]); by.append(p["xyz"][1]); bz.append(p["xyz"][2])
                tx.append(p["tip"][0]); ty.append(p["tip"][1]); tz.append(p["tip"][2])
            else:
                for arr in (bx, by, bz, tx, ty, tz):
                    arr.append(math.nan)
            prev_fid = fid
        return {
            "bx": np.asarray(bx, float), "by": np.asarray(by, float), "bz": np.asarray(bz, float),
            "tx": np.asarray(tx, float), "ty": np.asarray(ty, float), "tz": np.asarray(tz, float),
        }

    def missing_indices(self, tier: str = "accepted", frame_mode: str = "b0") -> List[int]:
        rlist = self.rows(tier)
        return [i for i, r in enumerate(rlist) if not (r["b0"] if frame_mode == "b0" else r["camera"])["valid"]]

    def bounds(self, tier: str = "accepted", frame_mode: str = "b0") -> Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float]]:
        arr = self.trajectory_arrays(tier, frame_mode)
        xs = np.concatenate([arr["bx"], arr["tx"]])
        ys = np.concatenate([arr["by"], arr["ty"]])
        zs = np.concatenate([arr["bz"], arr["tz"]])
        def _lim(v: np.ndarray) -> Tuple[float, float]:
            fin = v[np.isfinite(v)]
            if len(fin) == 0:
                return (-100.0, 100.0)
            lo, hi = float(np.min(fin)), float(np.max(fin))
            pad = max(25.0, 0.12 * (hi - lo))
            return (lo - pad, hi + pad)
        return _lim(xs), _lim(ys), _lim(zs)

    def next_delay_ms(self, idx: int, tier: str, speed: float) -> int:
        rlist = self.rows(tier)
        if idx + 1 >= len(rlist):
            return 33
        t0 = rlist[idx]["timestamp_s"]
        t1 = rlist[idx + 1]["timestamp_s"]
        if math.isfinite(t0) and math.isfinite(t1) and t1 > t0:
            dt = min(2.0, max(0.002, (t1 - t0) / max(0.05, speed)))
            return max(1, int(round(dt * 1000.0)))
        return max(1, int(round(33.33 / max(0.05, speed))))


class TrajectorySimulatorApp:
    """Interactive Tkinter + Matplotlib 3D simulator for trajectory.xlsx and CSV exports."""

    def __init__(self, root: Any, initial_path: Optional[Path] = None) -> None:
        import tkinter as tk
        from tkinter import filedialog, messagebox, ttk
        import matplotlib
        matplotlib.use("TkAgg")
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
        from matplotlib.figure import Figure

        self.tk = tk
        self.ttk = ttk
        self.filedialog = filedialog
        self.messagebox = messagebox
        self.root = root
        self.root.title("VideoPose XYZ — Mô phỏng Quỹ đạo 3D từ Excel / CSV (Quaternion + B0)")
        self.root.geometry("1220x860")

        self.data: Optional[SimulatorData] = None
        self.tier_var = tk.StringVar(value="accepted")
        self.frame_mode_var = tk.StringVar(value="b0")
        self.speed_var = tk.StringVar(value="1.0x")
        self.file_var = tk.StringVar()
        self.banner_var = tk.StringVar(
            value="Mô phỏng chuyển động bút từ kết quả thị giác trong hệ B0 cố định — KHÔNG phải mô phỏng động học robot (không IK/FK). Đầu bút 88 mm là nominal tip, chưa phải điểm tiếp xúc mực thực."
        )
        self.telemetry_var = tk.StringVar(value="Hãy mở file trajectory.xlsx hoặc file CSV đã xuất để mô phỏng 3D.")
        self.slider_var = tk.IntVar(value=0)
        self.cur_idx = 0
        self.playing = False
        self._after_id: Optional[str] = None

        top = ttk.Frame(root, padding=8)
        top.pack(fill="x")
        ttk.Button(top, text="Mở trajectory.xlsx / CSV…", command=self.choose_file).pack(side="left", padx=4)
        ttk.Entry(top, textvariable=self.file_var, width=42).pack(side="left", padx=4, fill="x", expand=True)
        ttk.Label(top, text="Tập dữ liệu:").pack(side="left", padx=(6, 2))
        ttk.Radiobutton(top, text="Accepted (Tin cậy nội tại)", variable=self.tier_var, value="accepted", command=self.on_dataset_change).pack(side="left")
        ttk.Radiobutton(top, text="Diagnostic (Gồm REVIEW)", variable=self.tier_var, value="diagnostic", command=self.on_dataset_change).pack(side="left", padx=(2, 8))
        ttk.Label(top, text="Hệ:").pack(side="left")
        ttk.Radiobutton(top, text="B0 cố định", variable=self.frame_mode_var, value="b0", command=self.on_dataset_change).pack(side="left")
        ttk.Radiobutton(top, text="Camera", variable=self.frame_mode_var, value="camera", command=self.on_dataset_change).pack(side="left", padx=(2, 6))
        ttk.Button(top, text="Reset góc nhìn", command=self.reset_view).pack(side="left", padx=4)

        ttk.Label(root, textvariable=self.banner_var, foreground="#985500", padding=(10, 2), wraplength=1180).pack(anchor="w")

        self.fig = Figure(figsize=(8.8, 5.8), dpi=100)
        self.ax = self.fig.add_subplot(111, projection="3d")
        self.canvas = FigureCanvasTkAgg(self.fig, master=root)
        toolbar = NavigationToolbar2Tk(self.canvas, root)
        toolbar.update()
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=8, pady=4)

        ctrl = ttk.Frame(root, padding=(8, 4))
        ctrl.pack(fill="x")
        self.play_btn = ttk.Button(ctrl, text="Play", command=self.toggle_play)
        self.play_btn.pack(side="left", padx=3)
        ttk.Button(ctrl, text="< Frame", command=lambda: self.step(-1)).pack(side="left", padx=3)
        ttk.Button(ctrl, text="Frame >", command=lambda: self.step(1)).pack(side="left", padx=3)
        ttk.Button(ctrl, text="<< Mất dữ liệu", command=lambda: self.jump_missing(-1)).pack(side="left", padx=(8, 2))
        ttk.Button(ctrl, text="Mất dữ liệu >>", command=lambda: self.jump_missing(1)).pack(side="left", padx=2)
        ttk.Label(ctrl, text="Tốc độ:").pack(side="left", padx=(10, 2))
        ttk.Combobox(ctrl, textvariable=self.speed_var, values=["0.25x", "0.5x", "1.0x", "2.0x", "4.0x"], state="readonly", width=7).pack(side="left")

        self.slider = ttk.Scale(ctrl, from_=0, to=10, orient="horizontal", variable=self.slider_var, command=self.on_slider)
        self.slider.pack(side="left", fill="x", expand=True, padx=10)

        ttk.Label(root, textvariable=self.telemetry_var, font=("Consolas", 9), padding=(10, 6), justify="left", wraplength=1180).pack(fill="x")

        # Artists initialized inside _rebuild_scene
        self._line_shaft = None
        self._line_ax_x = None
        self._line_ax_y = None
        self._line_ax_z = None
        self._pt_base = None
        self._pt_tcp = None
        self._pt_tip = None
        self._missing_text = None

        self.root.bind("<Destroy>", self._on_destroy, add="+")
        if initial_path is not None and Path(initial_path).exists():
            self.load_file(Path(initial_path))

    def _on_destroy(self, event: Any) -> None:
        if event.widget is self.root and self._after_id is not None:
            try:
                self.root.after_cancel(self._after_id)
            except Exception:
                pass
            self._after_id = None

    def choose_file(self) -> None:
        path = self.filedialog.askopenfilename(
            title="Chọn file trajectory.xlsx hoặc CSV đã xuất",
            filetypes=[("Excel / CSV", "*.xlsx *.csv"), ("Excel", "*.xlsx"), ("CSV", "*.csv"), ("Tất cả", "*.*")],
        )
        if path:
            self.load_file(Path(path))

    def load_file(self, path: Path) -> None:
        self.playing = False
        self.play_btn.config(text="Play")
        self.data = SimulatorData(path)
        self.file_var.set(str(self.data.path))
        self.cur_idx = 0
        self.on_dataset_change()

    def on_dataset_change(self) -> None:
        if not self.data:
            return
        tier = self.tier_var.get()
        rlist = self.data.rows(tier)
        self.slider.configure(from_=0, to=max(0, len(rlist) - 1))
        self.cur_idx = min(self.cur_idx, max(0, len(rlist) - 1))
        self._rebuild_scene()
        self.set_index(self.cur_idx)

    def reset_view(self) -> None:
        self.ax.view_init(elev=25, azim=-60)
        self.canvas.draw_idle()

    def _rebuild_scene(self) -> None:
        if not self.data:
            return
        tier = self.tier_var.get()
        fmode = self.frame_mode_var.get()
        arr = self.data.trajectory_arrays(tier, fmode)
        xlim, ylim, zlim = self.data.bounds(tier, fmode)

        self.ax.clear()
        self.ax.plot(arr["bx"], arr["by"], arr["bz"], lw=1.2, color="#15803d", label="Tam day marker")
        self.ax.plot(arr["tx"], arr["ty"], arr["tz"], lw=0.9, ls="--", color="#dc2626", alpha=0.8, label="Nominal Tip (-88mm)")

        if fmode == "b0":
            # Fixed B0 origin reference triad
            self.ax.plot([0, 25], [0, 0], [0, 0], color="#991b1b", lw=1.0, alpha=0.5)
            self.ax.plot([0, 0], [0, 25], [0, 0], color="#166534", lw=1.0, alpha=0.5)
            self.ax.plot([0, 0], [0, 0], [0, 25], color="#1e40af", lw=1.0, alpha=0.5)

        (self._line_shaft,) = self.ax.plot([math.nan], [math.nan], [math.nan], lw=3.0, color="#111827", label="Than but -> Tip 88mm")
        (self._line_ax_x,) = self.ax.plot([math.nan], [math.nan], [math.nan], lw=2.0, color="#ef4444")
        (self._line_ax_y,) = self.ax.plot([math.nan], [math.nan], [math.nan], lw=2.0, color="#22c55e")
        (self._line_ax_z,) = self.ax.plot([math.nan], [math.nan], [math.nan], lw=2.0, color="#3b82f6")
        (self._pt_base,) = self.ax.plot([math.nan], [math.nan], [math.nan], marker="o", markersize=6, color="#0284c7", linestyle="None", label="Base O")
        (self._pt_tcp,) = self.ax.plot([math.nan], [math.nan], [math.nan], marker="s", markersize=5, color="#f59e0b", linestyle="None", label="TCP (-50mm)")
        (self._pt_tip,) = self.ax.plot([math.nan], [math.nan], [math.nan], marker="^", markersize=7, color="#dc2626", linestyle="None", label="Nominal Tip (-88mm)")

        self._missing_text = self.ax.text2D(
            0.5, 0.92, "", transform=self.ax.transAxes, ha="center", va="top",
            fontsize=11, fontweight="bold", color="#b91c1c",
            bbox=dict(boxstyle="round,pad=0.35", facecolor="#fee2e2", edgecolor="#dc2626", alpha=0.92),
        )
        self._missing_text.set_visible(False)

        self.ax.set_xlim(*xlim)
        self.ax.set_ylim(*ylim)
        self.ax.set_zlim(*zlim)
        self.ax.set_xlabel(f"X_{fmode} (mm)")
        self.ax.set_ylabel(f"Y_{fmode} (mm)")
        self.ax.set_zlabel(f"Z_{fmode} (mm)")
        st_lbl = self.data.metadata.get("run_status", "")
        cal_lbl = self.data.metadata.get("calibration_status", "PROVISIONAL_CALIBRATION")
        self.ax.set_title(f"Mo phong 3D ({tier.upper()} | {fmode.upper()}) | Status={st_lbl} | {cal_lbl}", fontsize=10)
        self.ax.legend(loc="upper left", fontsize=7.5)
        self.ax.view_init(elev=25, azim=-60)
        self.canvas.draw_idle()

    def set_index(self, idx: int, from_slider: bool = False) -> None:
        if not self.data:
            return
        tier = self.tier_var.get()
        fmode = self.frame_mode_var.get()
        rlist = self.data.rows(tier)
        if not rlist:
            return
        idx = max(0, min(len(rlist) - 1, int(idx)))
        self.cur_idx = idx
        if not from_slider:
            self.slider_var.set(idx)
        row = rlist[idx]
        p = row["b0"] if fmode == "b0" else row["camera"]

        t_s = row["timestamp_s"]
        dt_s = row["delta_t_s"]
        dt_txt = f"{dt_s:.4f}s" if math.isfinite(dt_s) else "None"
        t_txt = f"{t_s:.4f}s" if math.isfinite(t_s) else "None"

        if p["valid"]:
            bx, by, bz = p["xyz"]
            rx, py, yw = p["rpy"]
            qx, qy, qz, qw = p["quat"]
            tcx, tcy, tcz = p["tcp"]
            nx, ny, nz = p["tip"]
            R = p["R"]
            pos = np.array([bx, by, bz], dtype=np.float64)
            top_pt = R @ SHAFT_TOP_LOCAL_MM + pos
            tip_pt = np.array([nx, ny, nz], dtype=np.float64)
            ax_len = 28.0
            px_end = pos + R[:, 0] * ax_len
            py_end = pos + R[:, 1] * ax_len
            pz_end = pos + R[:, 2] * ax_len

            def _sd3(ln: Any, xs: Sequence[float], ys: Sequence[float], zs: Sequence[float]) -> None:
                ln.set_data_3d(np.asarray(xs, dtype=np.float64), np.asarray(ys, dtype=np.float64), np.asarray(zs, dtype=np.float64))

            _sd3(self._line_shaft, [top_pt[0], tip_pt[0]], [top_pt[1], tip_pt[1]], [top_pt[2], tip_pt[2]])
            _sd3(self._line_ax_x, [pos[0], px_end[0]], [pos[1], px_end[1]], [pos[2], px_end[2]])
            _sd3(self._line_ax_y, [pos[0], py_end[0]], [pos[1], py_end[1]], [pos[2], py_end[2]])
            _sd3(self._line_ax_z, [pos[0], pz_end[0]], [pos[1], pz_end[1]], [pos[2], pz_end[2]])
            _sd3(self._pt_base, [bx], [by], [bz])
            _sd3(self._pt_tcp, [tcx], [tcy], [tcz])
            _sd3(self._pt_tip, [nx], [ny], [nz])
            if self._missing_text is not None:
                self._missing_text.set_visible(False)

            line1 = (
                f"Frame {row['frame_id']} (idx {idx+1}/{len(rlist)}) | PTS={row['pts']} ({row['time_base']}) | t={t_txt} | dt={dt_txt} | "
                f"{row['pose_status']} | {row['trust_tier']} | src={row['measurement_source']}"
            )
            line2 = (
                f"[{row['coordinate_frame']}] Base=({bx:+.2f}, {by:+.2f}, {bz:+.2f}) mm | RPY_ZYX=({rx:+.2f}, {py:+.2f}, {yw:+.2f}) deg | "
                f"Quat[x,y,z,w]=({qx:+.4f}, {qy:+.4f}, {qz:+.4f}, {qw:+.4f})"
            )
            line3 = (
                f"TCP(-50mm)=({tcx:+.2f}, {tcy:+.2f}, {tcz:+.2f}) mm | NominalTip(-88mm)=({nx:+.2f}, {ny:+.2f}, {nz:+.2f}) mm [CHUA PHAI DIEM MUC THUC] | "
                f"reproj={row['reprojection_error_px']:.2f}px | {row['calibration_status']} | {row['review_reason']}"
            )
        else:
            nan_arr = np.array([math.nan], dtype=np.float64)
            for ln in (self._line_shaft, self._line_ax_x, self._line_ax_y, self._line_ax_z, self._pt_base, self._pt_tcp, self._pt_tip):
                ln.set_data_3d(nan_arr, nan_arr, nan_arr)
            if self._missing_text is not None:
                self._missing_text.set_text(f"MAT DU LIEU / MISSING f{row['frame_id']} ({row['pose_status']})\nKhong giu pose cu - khong noi suy")
                self._missing_text.set_visible(True)
            line1 = (
                f"Frame {row['frame_id']} (idx {idx+1}/{len(rlist)}) | PTS={row['pts']} ({row['time_base']}) | t={t_txt} | dt={dt_txt} | "
                f"MAT DU LIEU ({row['pose_status']} / {row['trust_tier']})"
            )
            line2 = "XYZ / RPY / Quaternion: [TRONG — khong dien 0, khong lap lai pose cu, khong noi suy]"
            line3 = f"Calibration={row['calibration_status']} | Geom={row['geometry_version']} | {row['review_reason']}"

        self.telemetry_var.set(f"{line1}\n{line2}\n{line3}")
        self.canvas.draw_idle()

    def on_slider(self, _val: Any) -> None:
        pos = int(round(float(self.slider_var.get())))
        if pos != self.cur_idx:
            self.set_index(pos, from_slider=True)

    def step(self, delta: int) -> None:
        self.set_index(self.cur_idx + delta)

    def jump_missing(self, direction: int) -> None:
        if not self.data:
            return
        miss = self.data.missing_indices(self.tier_var.get(), self.frame_mode_var.get())
        if not miss:
            self.telemetry_var.set("Không có khoảng mất dữ liệu trong tập đang xem.")
            return
        if direction > 0:
            nxt = next((i for i in miss if i > self.cur_idx), miss[0])
        else:
            nxt = next((i for i in reversed(miss) if i < self.cur_idx), miss[-1])
        self.set_index(nxt)

    def toggle_play(self) -> None:
        if not self.data:
            return
        self.playing = not self.playing
        self.play_btn.config(text="Pause" if self.playing else "Play")
        if self.playing:
            self._schedule_next()

    def _schedule_next(self) -> None:
        if not self.playing or not self.data:
            return
        tier = self.tier_var.get()
        rlist = self.data.rows(tier)
        if self.cur_idx + 1 >= len(rlist):
            self.playing = False
            self.play_btn.config(text="Play")
            return
        spd = float(self.speed_var.get().rstrip("x"))
        delay_ms = self.data.next_delay_ms(self.cur_idx, tier, spd)
        self._after_id = self.root.after(delay_ms, self._advance_playback)

    def _advance_playback(self) -> None:
        self._after_id = None
        if not self.playing or not self.data:
            return
        self.set_index(self.cur_idx + 1)
        self._schedule_next()


def main() -> None:
    p = argparse.ArgumentParser(description="VideoPose XYZ 3D Excel/CSV Trajectory Simulator")
    p.add_argument("--input", type=Path, default=None, help="Path to trajectory.xlsx, CSV, or run directory")
    p.add_argument("--smoke-test", action="store_true", help="Headless verify Excel/CSV load, step, missing gap, toggle")
    args = p.parse_args()
    import tkinter as tk

    root = tk.Tk()
    if args.smoke_test:
        root.withdraw()
    app = TrajectorySimulatorApp(root, initial_path=args.input)
    if args.smoke_test:
        root.update_idletasks()
        assert app.data is not None, "Simulator failed to load input file"
        r_acc = app.data.rows("accepted")
        assert len(r_acc) > 0
        app.set_index(0)
        app.set_index(len(r_acc) - 1)
        miss = app.data.missing_indices("accepted", "b0")
        if miss:
            app.set_index(miss[0])
        app.tier_var.set("diagnostic")
        app.on_dataset_change()
        root.update_idletasks()
        root.destroy()
        print("SIMULATOR_SMOKE_OK")
        return
    root.mainloop()


if __name__ == "__main__":
    main()
