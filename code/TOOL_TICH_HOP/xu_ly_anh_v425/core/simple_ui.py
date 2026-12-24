"""Small user-facing workflow; research controls stay out of the main screen."""
from __future__ import annotations


def build_simple_ui(app):
    tk, ttk = app.tk, app.ttk
    app.root.title("Thư pháp — Xuất tọa độ và mô phỏng")
    app.root.geometry("1120x760")
    app.root.minsize(960, 680)
    style = ttk.Style(app.root)
    style.configure("Title.TLabel", font=("Segoe UI", 19, "bold"))
    style.configure("Action.TButton", font=("Segoe UI", 11, "bold"), padding=(14, 10))

    header = ttk.Frame(app.root, padding=(20, 16, 20, 8))
    header.pack(fill="x")
    ttk.Label(header, text="Thư pháp", style="Title.TLabel").pack(side="left")
    ttk.Button(header, text="Quản lý mẫu…", command=app.open_sample_manager).pack(side="right")
    ttk.Label(app.root, text="Chọn ký tự → Tạo file Excel → Xem mô phỏng", padding=(20, 0, 20, 10)).pack(anchor="w")

    search = ttk.Frame(app.root, padding=(20, 0, 20, 8))
    search.pack(fill="x")
    ttk.Label(search, text="Ký tự:").pack(side="left")
    entry = ttk.Entry(search, textvariable=app.search_var, width=14, font=("Segoe UI", 13))
    entry.pack(side="left", padx=8)
    entry.bind("<Return>", lambda _e: app.refresh_samples(select_first=True))
    ttk.Button(search, text="Tìm", command=lambda: app.refresh_samples(select_first=True)).pack(side="left")
    ttk.Button(search, text="Tất cả ký tự", command=app.clear_search).pack(side="left", padx=8)
    entry.focus_set()
    ttk.Label(app.root, textvariable=app.empty_notice_var, foreground="#b91c1c", wraplength=1040, padding=(20, 0)).pack(anchor="w")
    ttk.Label(app.root, textvariable=app.suggestion_var, foreground="#795500", wraplength=1040, padding=(20, 0)).pack(anchor="w")

    # Reserve the footer first so compatibility information remains visible even
    # on displays with Windows scaling or a smaller usable height.
    ttk.Label(app.root, text="Hệ trục tại đáy khối bút • mm / độ • Hiệu chuẩn camera còn tạm thời", padding=(20, 8)).pack(side="bottom", fill="x")

    body = ttk.Frame(app.root, padding=(20, 8))
    body.pack(fill="both", expand=True)
    body.columnconfigure(0, weight=2, minsize=360)
    body.columnconfigure(1, weight=3)
    body.rowconfigure(0, weight=1)
    left = ttk.LabelFrame(body, text="1. Chọn mẫu", padding=8)
    left.grid(row=0, column=0, sticky="nsew", padx=(0, 14))
    cols = ("label", "cat", "mau", "status", "compat", "video")
    app.tree = ttk.Treeview(left, columns=cols, displaycolumns=("label", "mau", "compat"), show="headings", height=15)
    for col, title, width in (("label", "Ký tự", 80), ("mau", "Mẫu", 80), ("compat", "Trạng thái", 155)):
        app.tree.heading(col, text=title)
        app.tree.column(col, width=width, minwidth=65, anchor="w")
    scroll = ttk.Scrollbar(left, orient="vertical", command=app.tree.yview)
    app.tree.configure(yscrollcommand=scroll.set)
    scroll.pack(side="right", fill="y")
    app.tree.pack(fill="both", expand=True)
    app.tree.bind("<<TreeviewSelect>>", app.on_select_sample)

    right = ttk.Frame(body)
    right.grid(row=0, column=1, sticky="nsew")
    ttk.Label(right, textvariable=app.sample_summary_var, font=("Segoe UI", 12, "bold"), wraplength=540).pack(anchor="w", pady=(0, 8))
    app.img_label = ttk.Label(right, anchor="center")
    app.img_label.pack(fill="both", expand=True)
    ttk.Button(right, text="Xem ảnh nét viết", command=app.open_full_evidence_image).pack(anchor="e", pady=4)
    ttk.Label(right, textvariable=app.compat_lock_var, foreground="#b91c1c", wraplength=540).pack(fill="x", pady=4)
    actions = ttk.Frame(right)
    actions.pack(fill="x", pady=(10, 4))
    ttk.Label(actions, text="Chế độ xử lý:").pack(anchor="w")
    ttk.Combobox(actions, textvariable=app.mode_var, values=app.processing_mode_choices,
                 state="readonly", width=54).pack(fill="x", pady=(2, 8))
    app.export_main_btn = ttk.Button(actions, text="2. Tạo XYZ, góc và Excel", style="Action.TButton", command=app.export_xyz_and_excel)
    app.export_main_btn.pack(fill="x", pady=(0, 6))
    app.sim_btn = ttk.Button(actions, text="3. Xem mô phỏng", style="Action.TButton", command=app.open_simulator)
    app.sim_btn.pack(fill="x")
    ttk.Button(actions, text="4. Robot: viết chữ · mô phỏng · xuất Excel…", style="Action.TButton",
               command=app.open_robot_panel).pack(fill="x", pady=(6, 0))
    files = ttk.Frame(right)
    files.pack(fill="x", pady=6)
    app.excel_btn = ttk.Button(files, text="Mở Excel", command=app.open_excel)
    app.excel_btn.pack(side="left")
    ttk.Button(files, text="Thư mục kết quả", command=app.open_run_folder).pack(side="left", padx=6)
    app.cancel_btn = ttk.Button(files, text="Dừng xử lý", command=app.cancel_processing, state="disabled")
    app.cancel_btn.pack(side="right")
    app.progress_bar = ttk.Progressbar(right, mode="indeterminate")
    app.progress_bar.pack(fill="x", pady=(4, 0))
    ttk.Label(right, textvariable=app.parity_var, foreground="#155679", wraplength=540).pack(fill="x", pady=8)
    # Live XYZ + rotation readout while a video is processed (updated <= 10 Hz from progress 'frame' events).
    live_var = getattr(app, "live_var", None)
    if live_var is not None:
        ttk.Label(right, textvariable=live_var, font=("Consolas", 10), foreground="#0f5132", justify="left").pack(fill="x", pady=(0, 6))

    # Existing workflow methods also update these controls. They are available only
    # in the manager, never exposed as extra choices on the main screen.
    app._hidden_controls = ttk.Frame(app.root)
    app.run_combo = ttk.Combobox(app._hidden_controls, textvariable=app.run_pick_var, state="readonly")
    app.run_new_btn = ttk.Button(app._hidden_controls, command=lambda: app.start_processing(force_new=True))
    app.insp_btn = ttk.Button(app._hidden_controls, command=app.open_inspector)


def show_sample_manager(app):
    tk, ttk = app.tk, app.ttk
    win = tk.Toplevel(app.root)
    win.title("Quản lý mẫu và chi tiết")
    win.geometry("820x640")
    win.transient(app.root)
    tabs = ttk.Notebook(win)
    tabs.pack(fill="both", expand=True, padx=12, pady=12)
    sample = ttk.Frame(tabs, padding=12)
    detail = ttk.Frame(tabs, padding=12)
    tabs.add(sample, text="Mẫu ký tự")
    tabs.add(detail, text="Thông tin kết quả")
    ttk.Label(sample, text="Danh sách hiển thị:").grid(row=0, column=0, sticky="w")
    filters = ttk.Combobox(sample, textvariable=app.cat_filter_var, state="readonly", values=("KY_TU", "CAN_XAC_NHAN", "KY_TU_VA_XAC_NHAN"), width=28)
    filters.grid(row=0, column=1, sticky="w", pady=6)
    filters.bind("<<ComboboxSelected>>", lambda _e: app.refresh_samples(select_first=True))
    for row, label, variable in ((1, "Ký tự", app.edit_label_var), (2, "Ghi chú", app.edit_note_var)):
        ttk.Label(sample, text=label).grid(row=row, column=0, sticky="w", pady=6)
        ttk.Entry(sample, textvariable=variable, width=45).grid(row=row, column=1, sticky="ew")
    ttk.Label(sample, text="Nhóm").grid(row=3, column=0, sticky="w", pady=6)
    ttk.Combobox(sample, textvariable=app.edit_cat_var, state="readonly", values=("KY_TU", "CAN_XAC_NHAN", "XOAY_BUT", "HIEU_CHUAN")).grid(row=3, column=1, sticky="w")
    ttk.Label(sample, text="Xác nhận nhãn").grid(row=4, column=0, sticky="w", pady=6)
    ttk.Combobox(sample, textvariable=app.edit_status_var, state="readonly", values=("DA_XAC_NHAN", "CAN_XAC_NHAN", "KHONG_PHAI_CHU")).grid(row=4, column=1, sticky="w")
    ttk.Button(sample, text="Lưu nhãn", command=app.save_manual_label).grid(row=5, column=1, sticky="w", pady=12)
    ttk.Button(sample, text="Thêm video cho ký tự…", command=app.add_video_for_query).grid(row=6, column=1, sticky="w", pady=6)
    ttk.Button(sample, text="Tìm lại video nguồn…", command=app.relink_missing_source).grid(row=7, column=1, sticky="w", pady=6)
    ttk.Label(detail, textvariable=app.source_info_var, wraplength=740, justify="left").pack(fill="x", pady=8)
    ttk.Label(detail, text="Các kết quả đã lưu (có thể gồm bản chưa hoàn tất):").pack(anchor="w", pady=(12, 4))
    runs = ttk.Combobox(detail, textvariable=app.run_pick_var, values=[r["label"] for r in app.current_runs], state="readonly")
    runs.pack(fill="x")
    runs.bind("<<ComboboxSelected>>", app.on_select_run)
    ttk.Button(detail, text="Kiểm tra ảnh gốc và pose…", command=app.open_inspector).pack(anchor="w", pady=12)
    ttk.Button(detail, text="Xử lý lại mẫu hiện tại", command=lambda: app.start_processing(force_new=True)).pack(anchor="w")
    ttk.Label(detail, text="Mặc định xử lý đủ frame bằng B1. Bản chưa hoàn tất chỉ dùng kiểm tra, không dùng làm kết quả mô phỏng chính.", wraplength=740).pack(anchor="w", pady=12)
    ttk.Button(win, text="Đóng", command=win.destroy).pack(pady=(0, 12))
    return win


def _num(row, key, fmt="{:8.2f}"):
    try:
        v = float(row.get(key))
    except (TypeError, ValueError):
        return "     —  "
    return fmt.format(v) if v == v else "     —  "


def format_live_pose(row):
    """One-glance live text for a streaming pose row: measured values + separate DERIVED filtered values."""
    if not row:
        return ""
    rel = row.get("x_rel_mm") not in (None, "") and _num(row, "x_rel_mm").strip() != "—"
    sfx, frame = ("_rel", "B0") if rel else ("", "camera")
    st = str(row.get("pose_status", ""))
    lines = [
        f"Trực tiếp f{row.get('frame_id', '?')}  {st}  ({frame}, đo trực tiếp)",
        "  XYZ mm  :" + _num(row, f"x{sfx}_mm") + _num(row, f"y{sfx}_mm") + _num(row, f"z{sfx}_mm"),
        "  R/P/Y ° :" + _num(row, f"roll{sfx}_deg") + _num(row, f"pitch{sfx}_deg") + _num(row, f"yaw{sfx}_deg"),
    ]
    fkey = "x_rel_filt_mm" if rel else "x_filt_mm"
    if _num(row, fkey).strip() != "—":
        fs = "_rel_filt" if rel else "_filt"
        lines.append("  Lọc*    :" + _num(row, f"x{fs}_mm") + _num(row, f"y{fs}_mm") + _num(row, f"z{fs}_mm")
                     + " |" + _num(row, f"roll{fs}_deg", "{:7.1f}") + _num(row, f"pitch{fs}_deg", "{:7.1f}") + _num(row, f"yaw{fs}_deg", "{:7.1f}"))
    lines.append(f"  {_num(row, 'processing_wall_ms', '{:.1f}').strip()} ms/frame • bố cục marker: {row.get('layout_version', 'CAD')}"
                 + ("  (*lọc nhân quả = kênh DERIVED)" if len(lines) > 3 else ""))
    return "\n".join(lines)
