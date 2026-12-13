"""Single unified user application for calligraphy character catalog, pose extraction, Excel export, and 3D simulation.

Self-contained entry point (run from any working directory):
    python TOOL_THU_PHAP/tool.py
"""
from __future__ import annotations

import argparse
import json
import os
import queue
import sys
import threading
import time
import unicodedata
from pathlib import Path
from typing import Any, Dict, List, Optional

os.environ.setdefault("OPENCV_OPENCL_DEVICE", "disabled")

TOOL_ROOT = Path(__file__).resolve().parent
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from core.catalog import CATEGORIES, CatalogManager, safe_char_slug
from core.pose_runner import (
    discover_sample_runs,
    ensure_run_excel,
    expected_default_hashes,
    run_sample_pose,
    verify_run_excel_parity,
)

MODE_CHOICES = {
    "Accuracy — B1 Mặc định (đủ frame, không kéo lệch quan sát)": ("accuracy", "b1"),
    "Accuracy — B2 [EXPERIMENTAL] (tối ưu theo chuỗi)": ("accuracy", "b2"),
    "Causal — Streaming tuần tự (chỉ dùng frame quá khứ)": ("causal", "causal"),
    "Low-latency — Realtime mô phỏng MP4 (có thể bỏ frame)": ("realtime", "causal"),
}
DETECTOR_CHOICES = ["sharpness_roi", "c2_roi_gated", "baseline"]
CONFIRM_STATES = ["DA_XAC_NHAN", "CAN_XAC_NHAN", "KHONG_PHAI_CHU"]
FILTER_CHOICES = ["KY_TU_VA_XAC_NHAN", "KY_TU", "CAN_XAC_NHAN", "XOAY_BUT", "HIEU_CHUAN", "TAT_CA"]
FILTER_LABELS = {
    "KY_TU_VA_XAC_NHAN": "Ký tự & Cần xác nhận (mặc định)",
    "KY_TU": "Chỉ KY_TU đã gán nhãn",
    "CAN_XAC_NHAN": "Chỉ CAN_XAC_NHAN",
    "XOAY_BUT": "XOAY_BUT (bài kiểm tra xoay bút)",
    "HIEU_CHUAN": "HIEU_CHUAN (video bàn cờ)",
    "TAT_CA": "Tất cả 26 video",
}


class ThuPhapToolApp:
    """Unified Vietnamese desktop UI for TOOL_THU_PHAP."""

    def __init__(self, root: Any, initial_query: str = "", *, defer_startup: bool = False) -> None:
        import tkinter as tk
        from tkinter import filedialog, messagebox, ttk

        self.tk = tk
        self.ttk = ttk
        self.filedialog = filedialog
        self.messagebox = messagebox
        self.root = root
        self.root.title("TOOL THƯ PHÁP — Ký tự, Quỹ đạo XYZ–Góc (B0), Excel & Mô phỏng 3D")
        self.root.geometry("1420x930")

        self.catalog = CatalogManager(TOOL_ROOT)
        self.tool_cfg = self._load_tool_cfg()
        self.samples: List[Dict[str, Any]] = []
        self.accent_suggestions: List[Dict[str, Any]] = []
        self.current_sample: Optional[Dict[str, Any]] = None
        self.current_runs: List[Dict[str, Any]] = []
        self.current_run: Optional[Dict[str, Any]] = None

        self.worker: Optional[threading.Thread] = None
        self.cancel_ev = threading.Event()
        self.pause_ev = threading.Event()

        # Tk Variables
        self.search_var = tk.StringVar(value=initial_query)
        self.cat_filter_var = tk.StringVar(value="KY_TU")
        self.img_mode_var = tk.StringVar(value="evidence")
        self.edit_cat_var = tk.StringVar(value="KY_TU")
        self.edit_label_var = tk.StringVar()
        self.edit_status_var = tk.StringVar(value="DA_XAC_NHAN")
        self.edit_fid_var = tk.StringVar()
        self.edit_note_var = tk.StringVar()
        self.mode_var = tk.StringVar(value=list(MODE_CHOICES)[0])
        self.processing_mode_choices = [key for key, value in MODE_CHOICES.items() if value in (("accuracy", "b1"), ("realtime", "causal"))]
        self.det_var = tk.StringVar(value=DETECTOR_CHOICES[0])
        self.run_pick_var = tk.StringVar()

        self.source_info_var = tk.StringVar(value="Chưa chọn mẫu.")
        self.sample_summary_var = tk.StringVar(value="Chọn một mẫu ký tự")
        self.compat_lock_var = tk.StringVar(value="")
        self.empty_notice_var = tk.StringVar(value="")
        self.suggestion_var = tk.StringVar(value="")
        self.run_status_var = tk.StringVar(
            value=(
                "Mặc định B1 | B2 [EXPERIMENTAL] | PROVISIONAL_CALIBRATION | B0 cố định đáy khối marker | "
                "lông 40 mm | TCP -50 mm | nominal tip -88 mm (chưa phải điểm mực thực) | không ép trơn quỹ đạo."
            )
        )
        self.parity_var = tk.StringVar(value="Chọn mẫu, tạo file Excel rồi xem mô phỏng.")
        self.live_var = tk.StringVar(value="")
        self._live_last_s = 0.0
        self._photo = None
        self._thumb_cache: Dict[str, Any] = {}
        self._parity_cache: Dict[tuple, Dict[str, Any]] = {}
        self._startup_ready = False
        self._startup_loading = defer_startup
        self._defer_features = defer_startup
        self._startup_after_id = None
        self._progress_after_id = None
        self._progress_events = queue.SimpleQueue()
        self._closed = False
        self._startup_queue = queue.Queue()
        self._prepared_runs: Dict[str, List[Dict[str, Any]]] = {}
        self._prepared_thumbnail = None

        self._build_ui()
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        if defer_startup:
            self.parity_var.set("Đang tải danh mục và kết quả đã lưu…")
            self._update_actions()
            # Let Windows paint the usable window before any disk scan or image decode.
            self._startup_after_id = self.root.after(20, self._begin_startup)
        else:
            self.refresh_samples(select_first=True)
            self._startup_ready = True

    def _begin_startup(self) -> None:
        self._startup_after_id = None
        def prepare() -> None:
            try:
                self.catalog.scan_all_samples()
                matches = self.catalog.search_samples_detailed(self.search_var_initial, "KY_TU")["exact"]
                runs = {}
                thumbnail = None
                if matches:
                    sample = matches[0]
                    runs[sample["sample_key"]] = discover_sample_runs(TOOL_ROOT, sample)
                    path = Path(sample.get("evidence_image") or "")
                    if path.is_file():
                        from PIL import Image
                        key = f"{path}|{path.stat().st_mtime_ns}"
                        with Image.open(path) as image:
                            image.thumbnail((500, 210))
                            thumbnail = (key, image.copy())
                self._startup_queue.put((runs, thumbnail, None))
            except Exception as exc:
                self._startup_queue.put(({}, None, str(exc)))

        # No Tk calls from the worker, including StringVar.get / root.after.
        self.search_var_initial = self.search_var.get()
        threading.Thread(target=prepare, daemon=True, name="catalog-startup").start()
        self._startup_after_id = self.root.after(25, self._poll_startup)

    def _poll_startup(self) -> None:
        self._startup_after_id = None
        if self._closed:
            return
        try:
            runs, thumbnail, error = self._startup_queue.get_nowait()
        except queue.Empty:
            self._startup_after_id = self.root.after(25, self._poll_startup)
            return
        self._prepared_runs = runs
        self._prepared_thumbnail = thumbnail
        self._startup_loading = False
        if error:
            self.parity_var.set(f"Không tải được danh mục: {error}")
            self._startup_error = error
        else:
            self.refresh_samples(select_first=True)
        self._startup_ready = True

    def _load_tool_cfg(self) -> Dict[str, Any]:
        p = TOOL_ROOT / "configs" / "tool_config.json"
        if p.is_file():
            try:
                return json.loads(p.read_text("utf-8"))
            except Exception:
                pass
        return {}

    def _build_ui(self) -> None:
        from core.simple_ui import build_simple_ui
        build_simple_ui(self)

    def open_sample_manager(self) -> None:
        if self._startup_loading:
            self.parity_var.set("Đang tải danh mục, vui lòng đợi trong giây lát…")
            return
        from core.simple_ui import show_sample_manager
        show_sample_manager(self)

    def _update_actions(self) -> None:
        busy = bool(self.worker and self.worker.is_alive())
        eligible = bool(self.current_sample and self.current_sample.get("eligible_for_pose", False))
        ready = bool(eligible and self.current_run and self.current_run.get("compatible")
                     and self.current_run.get("status") == "COMPLETE"
                     and self.current_run.get("optimization_stage", "").lower() in ("b1", "causal", "causal_streaming"))
        self.export_main_btn.configure(state="normal" if eligible and not busy else "disabled")
        self.run_new_btn.configure(state="normal" if eligible and not busy else "disabled")
        self.sim_btn.configure(state="normal" if ready and not busy else "disabled")
        self.excel_btn.configure(state="normal" if ready and not busy else "disabled")
        self.cancel_btn.configure(state="normal" if busy else "disabled")
        if busy:
            if not self.progress_bar.winfo_manager():
                self.progress_bar.pack(fill="x", pady=(4, 0))
            self.progress_bar.start(15)
        else:
            self.progress_bar.stop()
            self.progress_bar.pack_forget()

    def cancel_processing(self) -> None:
        self.cancel_ev.set()
        self.pause_ev.clear()
        self.parity_var.set("Đang dừng và lưu phần dữ liệu đã xử lý…")

    def _verified_excel(self) -> Optional[Path]:
        run = self.current_run
        if not run or not run.get("compatible") or run.get("status") != "COMPLETE" or run.get("optimization_stage", "").lower() not in ("b1", "causal", "causal_streaming"):
            self.messagebox.showinfo("Chưa có kết quả hoàn chỉnh", "Cần kết quả B1 hoặc causal/realtime hoàn chỉnh và Excel khớp dữ liệu trước khi mô phỏng.")
            return None
        try:
            rdir = Path(run["run_dir"])
            xp = rdir / "trajectory.xlsx"
            dp = rdir / "trajectory_diagnostic.jsonl"
            ck = (
                str(rdir),
                xp.stat().st_mtime_ns if xp.is_file() else -1,
                dp.stat().st_mtime_ns if dp.is_file() else -1,
            )
            report = self._parity_cache.get(ck)
            if report is None:
                report = verify_run_excel_parity(rdir)
                if report.get("ok"):
                    self._parity_cache[ck] = report
            if not report.get("ok"):
                raise ValueError("Excel không khớp dữ liệu đã lưu. Xem chi tiết kết quả trước khi mô phỏng.")
            return Path(report["xlsx_path"])
        except Exception as exc:
            self.messagebox.showerror("Chưa thể mở kết quả", str(exc))
            return None

    def open_excel(self) -> None:
        path = self._verified_excel()
        if path is not None:
            try:
                os.startfile(str(path))
            except OSError as exc:
                self.messagebox.showerror("Không mở được Excel", str(exc))

    def clear_search(self) -> None:
        self.search_var.set("")
        self.cat_filter_var.set("KY_TU")
        self.refresh_samples(select_first=True)

    def refresh_samples(self, select_first: bool = False, select_key: Optional[str] = None) -> None:
        if self._startup_loading:
            return
        query = self.search_var.get().strip()
        cat = self.cat_filter_var.get()
        res = self.catalog.search_samples_detailed(query, cat)
        self.samples = res["exact"]
        self.accent_suggestions = res["accentless_suggestions"]
        self.tree.delete(*self.tree.get_children())
        for s in self.samples:
            iid = s["sample_key"]
            compat_tag = "Chưa đủ điều kiện" if not s.get("eligible_for_pose", True) else "Có thể xử lý"
            self.tree.insert(
                "",
                "end",
                iid=iid,
                values=(s["char_label"], s["category"], s["mau_id"], s["confirmation_status"], compat_tag, s["video_name"]),
            )
        if self.accent_suggestions and query:
            alt_labels = ", ".join(sorted({f"'{x['char_label']}' ({x['video_name']})" for x in self.accent_suggestions}))
            self.suggestion_var.set(f"Gợi ý gần giống không dấu (riêng biệt, không trộn vào kết quả khớp chính xác): {alt_labels}")
        else:
            self.suggestion_var.set("")

        if not self.samples:
            if query:
                self.empty_notice_var.set(
                    f"Chưa có mẫu '{query}'. Vào Quản lý mẫu để thêm video hoặc xem mẫu cần xác nhận."
                )
            else:
                self.empty_notice_var.set("Không có mẫu phù hợp với bộ lọc hiện tại.")
            self.current_sample = None
            self.sample_summary_var.set("Chưa có mẫu phù hợp")
            self.source_info_var.set("Chưa có mẫu.")
            self.compat_lock_var.set("")
            self.img_label.config(image="")
            self.refresh_runs()
        else:
            self.empty_notice_var.set("")
            target_iid = select_key if (select_key and any(s["sample_key"] == select_key for s in self.samples)) else (
                self.samples[0]["sample_key"] if select_first else None
            )
            if target_iid:
                self.tree.selection_set(target_iid)
                self.tree.focus(target_iid)
                self.load_sample_by_key(target_iid)

    def on_select_sample(self, _event: Any = None) -> None:
        sel = self.tree.selection()
        if sel and (not self.current_sample or self.current_sample["sample_key"] != sel[0]):
            self.load_sample_by_key(sel[0])

    def load_sample_by_key(self, sample_key: str) -> None:
        s = next((x for x in self.samples if x["sample_key"] == sample_key), None)
        if s is None:
            return
        self.current_sample = s
        self.sample_summary_var.set(f"Ký tự {s['char_label']} · {s['mau_id']} · {s['video_name']}")
        self.edit_cat_var.set(s["category"])
        self.edit_label_var.set(s["char_label"])
        self.edit_status_var.set(s["confirmation_status"])
        self.edit_fid_var.set(str(s.get("evidence_frame_id") or ""))
        self.edit_note_var.set(s.get("evidence_note", ""))

        cands = ", ".join(s.get("proposed_candidates") or []) or "Không"
        hist_n = len(s.get("history") or [])
        comp = s.get("compatibility") or {}
        src_ok = "CÓ FILE" if s.get("source_exists") else "THIẾU FILE VIDEO NGUỒN (dùng 'Liên kết lại video…')"
        geom_name = comp.get("recommended_geometry", self.tool_cfg.get("default_geometry", "marker_geometry_24face_transfer_40_47.json"))
        cal_txt = comp.get("calibration_status", "PROVISIONAL_CALIBRATION")
        block_txt = comp.get("block_type", "?")
        cp_hex = f"U+{ord(s['char_label']):04X}" if len(s["char_label"]) == 1 else "multi-char"

        info = (
            f"Nhãn: '{s['char_label']}' ({cp_hex} | thư mục: {s['folder_slug']}/{s['mau_id']}) | Nhóm: {s['category']} ({s['confirmation_status']})\n"
            f"Video: {s['video_name']} [{src_ok}] | {s['source_path']}\n"
            f"SHA-256: {s['sha256'][:20]}... | Frames: {s['frame_count']} | Bằng chứng: f{s['evidence_frame_id']} | PTS={s['evidence_pts']} ({s['evidence_time_base']})\n"
            f"Khối marker: {block_txt} | Geometry: {geom_name} | Calibration: {cal_txt} | Tương thích: {s.get('compatibility_status')}\n"
            f"Nét sẵn/mới: {s.get('preexisting_ink_note') or '-'} | Đề xuất (CAN_XAC_NHAN): {cands} | Lịch sử sửa: {hist_n}"
        )
        self.source_info_var.set(info)

        eligible = bool(s.get("eligible_for_pose", True))
        if not eligible:
            self.compat_lock_var.set(f"CHUA_DU_DIEU_KIEN — KHÓA XUẤT POSE/EXCEL HỢP LỆ: {s.get('lock_reason')}")
            self.export_main_btn.config(state="disabled")
            self.run_new_btn.config(state="disabled")
        else:
            self.compat_lock_var.set("" if s.get("source_exists") else "CẢNH BÁO: File video nguồn không còn tại đường dẫn đã lưu. Hãy bấm 'Liên kết lại video…' để trỏ tới file đúng SHA-256.")
            self.export_main_btn.config(state="normal")
            self.run_new_btn.config(state="normal")

        self.render_sample_image()
        self.refresh_runs()

    def render_sample_image(self) -> None:
        from PIL import Image, ImageTk
        s = self.current_sample
        if not s:
            return
        use_strip = self.img_mode_var.get() == "strip" and s.get("strip_image")
        p = Path(s["strip_image"]) if use_strip else Path(s.get("evidence_image") or "")
        if not p.is_file():
            self.img_label.config(image="", text="Chưa có ảnh bằng chứng")
            return
        ck = f"{p}|{p.stat().st_mtime_ns}"
        ph = self._thumb_cache.get(ck)
        if ph is None:
            if self._prepared_thumbnail and self._prepared_thumbnail[0] == ck:
                ph = ImageTk.PhotoImage(self._prepared_thumbnail[1], master=self.root)
                self._prepared_thumbnail = None
            else:
                with Image.open(p) as im:
                    im.thumbnail((500, 210))
                    ph = ImageTk.PhotoImage(im, master=self.root)
            self._thumb_cache[ck] = ph
        self._photo = ph
        self.img_label.config(image=self._photo, text="")

    def open_full_evidence_image(self) -> None:
        from PIL import Image, ImageTk
        s = self.current_sample
        if not s or not s.get("evidence_image"):
            return
        p = Path(s["strip_image"]) if (self.img_mode_var.get() == "strip" and s.get("strip_image")) else Path(s["evidence_image"])
        if p.is_file():
            win = self.tk.Toplevel(self.root)
            win.title(f"Ảnh bằng chứng gốc — {s['video_name']} (f{s['evidence_frame_id']})")
            im = Image.open(p)
            im.thumbnail((1280, 760))
            ph = ImageTk.PhotoImage(im, master=win)
            lbl = self.ttk.Label(win, image=ph)
            lbl.image = ph
            lbl.pack(padx=6, pady=6)

    def refresh_runs(self) -> None:
        s = self.current_sample
        if not s:
            self.current_runs = []
            self.current_run = None
            self.run_combo.configure(values=[])
            self.run_pick_var.set("")
            self._update_actions()
            return
        self.current_runs = self._prepared_runs.pop(s["sample_key"], None)
        if self.current_runs is None:
            self.current_runs = discover_sample_runs(TOOL_ROOT, s)
        labels = [r["label"] for r in self.current_runs]
        self.run_combo.configure(values=labels)
        if labels:
            preferred = next((r for r in self.current_runs if r.get("compatible") and r["status"] == "COMPLETE"
                              and r["mode"] == "accuracy" and r["optimization_stage"].lower() == "b1"), self.current_runs[0])
            self.run_pick_var.set(preferred["label"])
            self.on_select_run()
        else:
            self.run_pick_var.set("")
            self.current_run = None
            if not s.get("eligible_for_pose", True):
                self.parity_var.set("CHUA_DU_DIEU_KIEN: Mẫu bị khóa xuất pose/Excel do không tương thích geometry/calibration.")
            else:
                self.parity_var.set("Mẫu chưa có run B1/Excel. Bấm '1. Xuất XYZ + góc + Excel' để chạy và xuất Excel.")
        self._update_actions()

    def on_select_run(self, _event: Any = None) -> None:
        lbl = self.run_pick_var.get()
        for r in self.current_runs:
            if r["label"] == lbl:
                self.current_run = r
                if not r.get("compatible", True):
                    self.parity_var.set(f"RUN BỊ KHÓA (CHUA_DU_DIEU_KIEN): {r.get('incompatibility_reason')} -> {r['run_dir']}")
                else:
                    self.parity_var.set(
                        f"{'Đã có kết quả' if r['status'] == 'COMPLETE' else 'Kết quả chưa hoàn chỉnh'}: "
                        f"{r['accepted_intrinsic']}/{r['source_frames']} frame đạt tiêu chí nội tại ({r['accepted_pct']:.1f}%). "
                        "Các khoảng thiếu dữ liệu sẽ được ngắt khi mô phỏng."
                    )
                from core.focal_status import old_focal_warning
                warning = old_focal_warning(r["run_dir"])
                if warning:
                    self.parity_var.set(self.parity_var.get() + "\n" + warning)
                self._update_actions()
                return

    def _select_run_path(self, path: Path) -> bool:
        target = Path(path).resolve()
        for run in self.current_runs:
            if Path(run["run_dir"]).resolve() == target:
                self.run_pick_var.set(run["label"])
                self.on_select_run()
                return True
        return False

    def relink_missing_source(self) -> None:
        if not self.current_sample:
            return
        path = self.filedialog.askopenfilename(
            title=f"Chọn lại file video {self.current_sample['video_name']} (khớp SHA-256 gốc)",
            filetypes=[("Video", "*.mp4 *.MP4 *.mov *.MOV *.avi *.mkv"), ("Tất cả", "*.*")],
        )
        if not path:
            return
        try:
            updated = self.catalog.relink_video_source(Path(self.current_sample["sample_dir"]), Path(path), verify_sha256=True)
            self.refresh_samples(select_key=updated.get("sample_key"))
            self.parity_var.set(f"Đã liên kết lại video nguồn khớp SHA-256: {updated['source_path']}")
        except Exception as exc:
            self.messagebox.showerror("Liên kết nguồn thất bại", str(exc))

    def save_manual_label(self) -> None:
        if not self.current_sample:
            return
        new_cat = self.edit_cat_var.get()
        new_lbl = self.edit_label_var.get().strip()
        new_st = self.edit_status_var.get()
        note = self.edit_note_var.get().strip()
        fid_str = self.edit_fid_var.get().strip()
        fid_val = int(fid_str) if fid_str.isdigit() else None
        updated = self.catalog.edit_or_confirm_label(
            Path(self.current_sample["sample_dir"]),
            new_cat,
            new_lbl,
            new_st,
            note=note,
            new_evidence_frame_id=fid_val,
        )
        if self.search_var.get().strip() and unicodedata.normalize("NFC", self.search_var.get().strip()).lower() != unicodedata.normalize("NFC", updated["char_label"]).lower():
            self.search_var.set(updated["char_label"])
        self.cat_filter_var.set("KY_TU_VA_XAC_NHAN" if new_cat in ("KY_TU", "CAN_XAC_NHAN") else new_cat)
        self.refresh_samples(select_key=updated.get("sample_key"))
        self.parity_var.set(f"Đã lưu nhãn '{updated['char_label']}' ({updated['category']} / {updated['confirmation_status']}) và ghi lịch sử vào nhan_ky_tu.json.")

    def add_video_for_query(self) -> None:
        path = self.filedialog.askopenfilename(
            title="Chọn video MP4/MOV thực nghiệm cho mẫu mới",
            filetypes=[("Video", "*.mp4 *.MP4 *.mov *.MOV *.avi *.mkv"), ("Tất cả", "*.*")],
        )
        if not path:
            return
        lbl = self.search_var.get().strip() or self.edit_label_var.get().strip() or Path(path).stem
        cat = "KY_TU" if lbl not in ("CAN_XAC_NHAN", "XOAY_BUT", "HIEU_CHUAN") else lbl
        added = self.catalog.add_sample(
            Path(path),
            category=cat,
            char_label=lbl,
            confirmation_status="CAN_XAC_NHAN" if cat == "CAN_XAC_NHAN" else "DA_XAC_NHAN",
            evidence_note="Thêm thủ công từ giao diện tool.py",
        )
        self.cat_filter_var.set("KY_TU_VA_XAC_NHAN" if cat in ("KY_TU", "CAN_XAC_NHAN") else cat)
        self.refresh_samples(select_key=added.get("sample_key"))
        self.parity_var.set(f"Đã thêm mẫu mới {added.get('sample_key')} từ {Path(path).name}.")

    def export_xyz_and_excel(self) -> Optional[Dict[str, Any]]:
        """Primary single-click button: reuse verified compatible run+Excel if already matching mode/stage, else process."""
        if not self.current_sample:
            self.messagebox.showinfo("Chưa chọn mẫu", "Hãy chọn một mẫu ký tự hoặc thêm video trước.")
            return None
        if not self.current_sample.get("eligible_for_pose", True):
            msg = f"CHUA_DU_DIEU_KIEN: {self.current_sample.get('lock_reason')}"
            self.messagebox.showwarning("Khóa xuất pose/Excel", msg)
            self.parity_var.set(msg)
            return None

        req_mode, req_stage = MODE_CHOICES[self.mode_var.get()]
        req_det = self.det_var.get()
        matching = [
            r for r in self.current_runs
            if r["compatible"]
            and r["status"] == "COMPLETE"
            and r["mode"] == req_mode
            and r["optimization_stage"] == req_stage
            and r["manifest"].get("detector") == req_det
        ]
        if matching:
            chosen = matching[0]
            self.current_run = chosen
            self.run_pick_var.set(chosen["label"])
            try:
                rep = verify_run_excel_parity(chosen["run_dir"])
                if not rep.get("ok"):
                    raise ValueError("Excel không khớp dữ liệu đã lưu.")
            except Exception as exc:
                self.messagebox.showerror("Không xuất được Excel", str(exc))
                return None
            self.refresh_runs()
            self._select_run_path(chosen["run_dir"])
            self.parity_var.set(
                f"Excel sẵn sàng. {rep['accepted_count']}/{rep['rows_xlsx']} frame đạt tiêu chí nội tại. Bấm Xem mô phỏng."
            )
            return rep
        self.start_processing(force_new=True)
        return None

    def start_processing(self, force_new: bool = False) -> None:
        del force_new
        if not self.current_sample:
            self.messagebox.showinfo("Chưa chọn mẫu", "Hãy chọn một mẫu ký tự hoặc thêm video trước.")
            return
        if not self.current_sample.get("eligible_for_pose", True):
            msg = f"CHUA_DU_DIEU_KIEN: {self.current_sample.get('lock_reason')}"
            self.messagebox.showwarning("Khóa xử lý pose", msg)
            self.parity_var.set(msg)
            return
        if not self.current_sample.get("source_exists"):
            self.messagebox.showwarning("Thiếu video nguồn", "File video nguồn không tồn tại tại đường dẫn cũ. Hãy bấm 'Liên kết lại video…' trước.")
            return
        if self.worker and self.worker.is_alive():
            return
        sample = dict(self.current_sample)
        mode, opt_stage = MODE_CHOICES[self.mode_var.get()]
        det = self.det_var.get()
        self.cancel_ev.clear()
        self.pause_ev.clear()
        self.export_main_btn.config(state="disabled")
        self.run_new_btn.config(state="disabled")
        self.parity_var.set(f"Đang xử lý {sample['video_name']} ({mode}/{opt_stage})...")

        def _prog(ev: Dict[str, Any]) -> None:
            if ev.get("kind") == "status":
                self._progress_events.put(("status", ev["message"]))
            elif ev.get("kind") == "frame":
                now = time.perf_counter()
                if now - self._live_last_s >= 0.1:  # <= 10 Hz UI refresh; processing is never blocked
                    self._live_last_s = now
                    from core.simple_ui import format_live_pose
                    txt = format_live_pose(ev.get("row") or {})
                    self._progress_events.put(("live", txt))

        def _work() -> None:
            try:
                out_run = run_sample_pose(
                    sample,
                    TOOL_ROOT,
                    mode=mode,
                    opt_stage=opt_stage,
                    detector=det,
                    render=True,
                    progress=_prog,
                    cancel=self.cancel_ev,
                    pause=self.pause_ev,
                )
                self.catalog.link_run_to_sample(Path(sample["sample_dir"]), out_run)
                rep = verify_run_excel_parity(out_run)
                self._progress_events.put(("finished", (out_run, rep)))
            except Exception as exc:
                self._progress_events.put(("error", str(exc)))
            finally:
                self._progress_events.put(("actions", None))

        self.worker = threading.Thread(target=_work, daemon=True)
        self.worker.start()
        self._progress_after_id = self.root.after(25, self._poll_processing_events)
        self._update_actions()

    def _poll_processing_events(self) -> None:
        """The worker never calls Tk: GUI stalls cannot block video processing."""
        self._progress_after_id = None
        if self._closed:
            return
        for _ in range(30):
            try:
                kind, value = self._progress_events.get_nowait()
            except queue.Empty:
                break
            if kind == "status":
                self.parity_var.set(value)
            elif kind == "live":
                self.live_var.set(value)
            elif kind == "finished":
                self._on_run_finished(*value)
            elif kind == "error":
                self.parity_var.set(f"Lỗi chạy xử lý: {value}")
            elif kind == "actions":
                self._update_actions()
        if (self.worker and self.worker.is_alive()) or not self._progress_events.empty():
            self._progress_after_id = self.root.after(25, self._poll_processing_events)
        else:
            self._update_actions()

    def _on_run_finished(self, out_run: Path, rep: Dict[str, Any]) -> None:
        self._last_finished_run = Path(out_run)
        self._last_finished_parity = rep
        if self.current_sample:
            self.load_sample_by_key(self.current_sample["sample_key"])
            self._select_run_path(out_run)
        if not rep.get("ok"):
            self.parity_var.set("Kết quả Excel chưa khớp dữ liệu. Chưa thể dùng để mô phỏng.")
        elif rep["run_status"] == "COMPLETE":
            self.parity_var.set(f"Excel sẵn sàng: {rep['accepted_count']}/{rep['rows_xlsx']} frame đạt tiêu chí nội tại. Bấm Xem mô phỏng.")
        else:
            self.parity_var.set("Đã lưu phần dữ liệu đã xử lý. Kết quả chưa hoàn chỉnh; xem trong Quản lý mẫu.")

    def toggle_pause(self) -> None:
        if self.pause_ev.is_set():
            self.pause_ev.clear()
            self.parity_var.set("Đã tiếp tục xử lý.")
        else:
            self.pause_ev.set()
            self.parity_var.set("Đang tạm dừng xử lý.")

    def export_and_check_excel(self) -> Optional[Dict[str, Any]]:
        if not self.current_run:
            self.messagebox.showinfo("Chưa có run", "Hãy chọn run hợp lệ hoặc bấm '1. Xuất XYZ + góc + Excel'.")
            return None
        if not self.current_run.get("compatible", True):
            msg = f"CHUA_DU_DIEU_KIEN: {self.current_run.get('incompatibility_reason')}"
            self.messagebox.showwarning("Khóa xuất Excel", msg)
            self.parity_var.set(msg)
            return None
        rep = verify_run_excel_parity(self.current_run["run_dir"])
        self.refresh_runs()
        self.parity_var.set(
            f"Excel OK={rep['ok']} | status={rep['run_status']} | rows={rep['rows_xlsx']} (accepted={rep['accepted_count']}) | "
            f"max_xyz_diff={rep['max_xyz_diff_mm']:.2e}mm | max_q_diff={rep['max_q_diff']:.2e} -> {Path(rep['xlsx_path']).name}"
        )
        return rep

    def open_robot_panel(self) -> None:
        """Robot window: paper/Z placement, stroke interpolation choice, export for this letter, compose several letters."""
        from core.robot_panel import open_robot_panel
        self.robot_panel = open_robot_panel(self)

    def open_simulator(self) -> None:
        xlsx_p = self._verified_excel()
        if xlsx_p is None:
            return
        if self._defer_features:
            self._open_viewer_async("core.tinh_quy_dao_player", "TinhQuyDaoPlayer", {"initial_path": xlsx_p}, "Mô phỏng quỹ đạo")
            return
        from core.tinh_quy_dao_player import TinhQuyDaoPlayer
        win = self.tk.Toplevel(self.root)
        self.simulator_app = TinhQuyDaoPlayer(win, initial_path=xlsx_p)

    def _open_viewer_async(self, module_name: str, class_name: str, kwargs: Dict[str, Any], title: str) -> None:
        """Paint a loading window immediately; load native libraries off the Tk thread."""
        import importlib
        win = self.tk.Toplevel(self.root)
        win.title(title)
        win.geometry("640x180")
        label = self.ttk.Label(win, text="Đang nạp công cụ, vui lòng đợi…", padding=24)
        label.pack(fill="x")
        progress = self.ttk.Progressbar(win, mode="indeterminate")
        progress.pack(fill="x", padx=24)
        progress.start(15)
        results = queue.Queue()

        def load() -> None:
            try:
                viewer_class = getattr(importlib.import_module(module_name), class_name)
                results.put((viewer_class, None))
            except Exception as exc:
                results.put((None, str(exc)))

        def poll() -> None:
            if self._closed or not win.winfo_exists():
                return
            try:
                viewer_class, error = results.get_nowait()
            except queue.Empty:
                self.root.after(25, poll)
                return
            progress.stop()
            if error:
                label.config(text=f"Không mở được công cụ: {error}", wraplength=580)
                return
            label.destroy()
            progress.destroy()
            try:
                viewer = viewer_class(win, **kwargs)
                if class_name == "TinhQuyDaoPlayer":
                    self.simulator_app = viewer
            except Exception as exc:
                self.ttk.Label(win, text=f"Không mở được dữ liệu: {exc}", wraplength=580, padding=24).pack()

        threading.Thread(target=load, daemon=True, name="viewer-import").start()
        self.root.after(25, poll)

    def open_inspector(self) -> None:
        if not self.current_run:
            self.messagebox.showinfo("Chưa có run", "Hãy chọn run hợp lệ trước.")
            return
        if not self.current_run.get("compatible", True):
            self.messagebox.showwarning("Khóa Inspector", f"CHUA_DU_DIEU_KIEN: {self.current_run.get('incompatibility_reason')}")
            return
        if self._defer_features:
            self._open_viewer_async("core.result_inspector", "ResultInspectorApp", {"initial_run": self.current_run["run_dir"]}, "Kiểm tra kết quả")
            return
        from core.result_inspector import ResultInspectorApp
        win = self.tk.Toplevel(self.root)
        ResultInspectorApp(win, initial_run=self.current_run["run_dir"])

    def open_run_folder(self) -> None:
        target = self.current_run["run_dir"] if self.current_run else self.catalog.outputs_dir
        target.mkdir(parents=True, exist_ok=True)
        os.startfile(str(target))

    def close(self) -> None:
        self._closed = True
        if self._progress_after_id is not None:
            self.root.after_cancel(self._progress_after_id)
            self._progress_after_id = None
        if self._startup_after_id is not None:
            self.root.after_cancel(self._startup_after_id)
            self._startup_after_id = None
        if self.worker and self.worker.is_alive():
            self.cancel_ev.set()
            self.pause_ev.clear()
        self.root.destroy()


def main() -> None:
    # Resolve Tcl/Tk relative to the interpreter, never a machine-specific drive.
    for variable, folder in (("TCL_LIBRARY", "tcl8.6"), ("TK_LIBRARY", "tk8.6")):
        candidate = Path(sys.base_prefix) / "tcl" / folder
        existing = os.environ.get(variable)
        if candidate.is_dir() and (not existing or not Path(existing).is_dir()):
            os.environ[variable] = str(candidate)
    p = argparse.ArgumentParser(description="TOOL THƯ PHÁP — Tra cứu chữ, trích xuất XYZ–Góc, xuất Excel & Mô phỏng 3D")
    p.add_argument("--query", default="", help="Ký tự khởi đầu cần tìm (vd: C)")
    p.add_argument("--smoke-test", action="store_true", help="Headless verify UI load, Unicode exact search, lock gate, Excel & Simulator launch")
    p.add_argument("--startup-check", type=Path, help="Measure visible window and catalog readiness, save JSON, then close")
    p.add_argument("--giao-dien-cu", action="store_true", help="Mở giao diện cũ (tra cứu mẫu, xử lý video, chọn chế độ)")
    args = p.parse_args()
    if not (args.giao_dien_cu or args.smoke_test or args.startup_check or args.query):
        # Mặc định: mở thẳng màn hình ghép chữ → mô phỏng → xuất quỹ đạo (chế độ xử lý cố định)
        from core.robot_main import main as robot_main
        robot_main()
        return

    import tkinter as tk
    root = tk.Tk()
    if args.smoke_test:
        root.withdraw()
    start = time.perf_counter()
    app = ThuPhapToolApp(root, initial_query=args.query, defer_startup=not args.smoke_test)
    if args.startup_check:
        root.update_idletasks()
        painted = time.perf_counter() - start
        def finish_check() -> None:
            if not app._startup_ready:
                root.after(25, finish_check)
                return
            result = {"window_paint_s": painted, "catalog_ready_s": time.perf_counter() - start,
                      "samples": len(app.samples), "cwd": str(Path.cwd()),
                      "error": getattr(app, "_startup_error", None),
                      "heavy_modules_loaded": [m for m in ("cv2", "numpy", "scipy", "av", "openpyxl", "matplotlib") if m in sys.modules]}
            args.startup_check.parent.mkdir(parents=True, exist_ok=True)
            args.startup_check.write_text(json.dumps(result, indent=2), encoding="utf-8")
            print(json.dumps(result), flush=True)
            app.close()
        root.after(25, finish_check)
    if args.smoke_test:
        root.update_idletasks()
        assert len(app.catalog.scan_all_samples()) >= 27
        # Verify XOAY_BUT and HIEU_CHUAN excluded in default KY_TU_VA_XAC_NHAN view
        assert all(s["category"] in ("KY_TU", "CAN_XAC_NHAN") for s in app.samples)
        # Verify Unicode exact search separation (A vs Ă/Â, D vs Đ)
        app.search_var.set("D")
        app.refresh_samples(select_first=True)
        assert [s["char_label"] for s in app.samples] == ["D"]
        assert any(s["char_label"] == "Đ" for s in app.accent_suggestions)
        app.search_var.set("Đ")
        app.refresh_samples(select_first=True)
        assert [s["char_label"] for s in app.samples] == ["Đ"]
        # Check the selected sample's actual compatibility. A now has a
        # supported 24-face sample; the old MVI3365 sample may be archived.
        app.search_var.set("A")
        app.refresh_samples(select_first=True)
        assert app.current_sample is not None
        eligible = bool(app.current_sample["eligible_for_pose"])
        assert app.export_main_btn.instate(["disabled"]) == (not eligible)
        assert ("CHUA_DU_DIEU_KIEN" in app.compat_lock_var.get()) == (not eligible)
        if args.query:
            app.search_var.set(args.query)
            app.refresh_samples(select_first=True)
            assert app.current_sample is not None
        root.destroy()
        print("TOOL_THU_PHAP_SMOKE_OK")
        return
    root.mainloop()


if __name__ == "__main__":
    main()
