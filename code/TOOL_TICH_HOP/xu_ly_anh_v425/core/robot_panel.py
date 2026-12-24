"""Cửa sổ "4. Robot": gõ chữ → mô phỏng → xuất MỘT file Excel cho v2_1.

Không còn chọn chế độ / cách nội suy: mọi chữ dùng một đường tối ưu duy nhất (spline bậc 5 làm trơn nhất trong sai
số cho phép trên mỗi lần đặt bút, lực nhấn theo độ dày mực, nghiêng & tốc độ theo bút đo được, nhấc/hạ bút dọc trục
bút, mọi di chuyển minimum-jerk). Người dùng chỉ chỉnh kích thước, vị trí tờ giấy, Z và giới hạn an toàn.
"""
from __future__ import annotations

import json
import os
import queue
import threading
import traceback
from pathlib import Path
from typing import Any, Dict

from .robot_d1_export import DEFAULTS
from .expressive_path import EXPRESSIVE_DEFAULTS

# (key, label, where): where = cfg (robot_d1_export) or lay (layout)
# V31 bổ sung: bỏ write_speed_mm_s vì v2_1 tự tính thời gian theo V/A khớp từ Arduino (plan_auto_cycle, durations=None).
FIELDS = (
    ("letter_height_mm", "Cỡ chữ — thân chữ (mm, 0 = Tự vừa A4)", "lay"),
    ("gap_mm", "Khoảng cách giữa chữ (mm)", "lay"),
    ("line_gap_mm", "Khoảng cách dòng (mm)", "lay"),
    ("press_scale", "Tỷ lệ độ ấn (1,0 = theo cỡ)", "cfg"),
    ("v22_speed_scale", "Tốc độ chạy (×) [0,3–1,0]", "cfg"),
    ("letter_center_robot_mm.0", "Tâm tờ giấy X (mm)", "cfg"),
    ("letter_center_robot_mm.1", "Tâm tờ giấy Y (mm)", "cfg"),
    ("paper_z_robot_mm", "Z mặt giấy (mm)", "cfg"),
    ("z_offset_mm", "Chỉnh Z (+ nâng / − hạ, mm)", "cfg"),
    ("paper_yaw_deg", "Xoay tờ giấy quanh Z (độ)", "cfg"),
    ("margin_mm", "Lề giấy (mm)", "cfg"),
    ("z_press_cap_mm", "Giới hạn độ ấn trần (mm)", "cfg"),
    ("max_press_mm", "Nhấn lông bút tối đa (mm)", "cfg"),
    ("lift_mm", "Nhấc bút cao (mm)", "cfg"),
    ("max_tilt_deg", "Nghiêng bút tối đa (độ)", "cfg"),
)
SHEETS = ("A4", "A5", "A3")
LETTERS = ("A", "Ă", "Â", "B", "C", "D", "Đ", "E", "Ê", "G", "H", "I", "K", "L", "M", "N", "O", "Ô", "Ơ",
           "P", "Q", "R", "S", "T", "U", "Ư", "V", "X", "Y")


def format_v21_timing_readonly(res: Dict[str, Any], is_forecast: bool = False) -> str:
    """V31 bổ sung: định dạng khối thông tin CHỈ ĐỌC về thời gian viết, tốc độ ngòi v2_1 tự tính
    và T tay tối thiểu d/d1/d2 (nếu muốn chạy chậm hơn thì nhập T lớn hơn trong v2_1, số đoạn ≤ 30.000)."""
    if not isinstance(res, dict):
        return "Chưa có dữ liệu (bấm 'Dự báo nhanh' hoặc 'Mô phỏng')."
    if is_forecast:
        pname = res.get("planner_name", "v2_2")
        t_est = res.get("est_write_time_s")
        v_est = res.get("est_tip_speed_mm_s")
        segs = res.get("est_segments_total")
        n_files = res.get("est_files")
        st = res.get("est_d1_mm")
        return "\n".join([
            f"Thời gian viết ước tính ({pname} tự động, d1={st:g} mm): ≈ {t_est} s · {n_files} file · tổng ≈ {segs} đoạn"
            if st is not None else f"Thời gian viết ước tính ({pname} tự động): ≈ {t_est} s",
            f"Tốc độ ngòi ước tính ({pname} tự động): ≈ {v_est} mm/s" if v_est is not None else "Tốc độ ngòi ước tính: xem sau 'Mô phỏng'",
            f"T tay tối thiểu d/d1/d2: tính chính xác sau 'Mô phỏng' hoặc 'Xuất file Excel' (trên {pname} có thể chỉnh 'Tốc độ (×)' từ 0,3–1,0; số đoạn mỗi file vẫn phải ≤ 30.000).",
        ])

    rob = res.get("robot") or {}
    parts = res.get("parts") or []
    rtc = rob.get("realtime_v2_1") or {}
    t4 = rob.get("timer4_v2_1") or {}
    sp = rob.get("split_plan") or {}
    feas = rob.get("feasibility") or {}
    st = rob.get("d1_step_mm")
    pname = rob.get("planner_name") or rtc.get("planner_name") or feas.get("planner_name") or "v2_2"
    sp_v = float(rob.get("v22_speed_scale", rtc.get("speed_scale", 1.0)))
    sp_lbl = f"{pname} ×{sp_v:g}" if pname == "v2_2" else pname

    def _mt_str(t4_d: Dict[str, Any], prefix: str = "") -> Any:
        mt = (t4_d or {}).get("manual_T") or {}
        if mt.get("status") == "OK":
            return f"{prefix}{mt['T_d_s']:g}/{mt['T_d1_s']:g}/{mt['T_d2_s']:g} s"
        return None

    if parts:
        t_tot = sp.get("total_s")
        v_list = []
        for p_ in parts:
            v_p = (p_.get("realtime_v2_1") or {}).get("toc_do_ngoi_mm_s")
            if v_p is None:
                v_p = (p_.get("feasibility") or {}).get("tip_speed_p50_mm_s")
            if v_p is not None:
                v_list.append(float(v_p))
        v_txt = (
            f"{min(v_list):.2f}–{max(v_list):.2f} mm/s" if len(v_list) >= 2 and abs(max(v_list) - min(v_list)) > 0.05
            else (f"{v_list[0]:.2f} mm/s" if v_list else "N/A")
        )
        mts = [_mt_str(p_.get("timer4_v2_1"), p_["file"].replace("chay_quy_dao_robot_", "F").replace(".xlsx", "") + ": ") for p_ in parts]
        mts = [x for x in mts if x]
        mt_line = "T tay tối thiểu d/d1/d2: " + (" · ".join(mts) if mts else "chưa tính")
        return "\n".join([
            f"Thời gian viết ước tính ({sp_lbl} tự động, d1={st:g} mm): tổng ≈ {t_tot} s ({len(parts)} file, mỗi file ≤ 29.000 đoạn)",
            f"Tốc độ ngòi ước tính ({sp_lbl} tự động): ≈ {v_txt}",
            f"{mt_line} — nạp bằng {pname} Realtime ở Tốc độ (×) từ {sp_v:g} đến 1,0 (không đặt thấp hơn {sp_v:g}).",
        ])

    t_v = rtc.get("t_viet_s")
    segs = ((t4.get("arduino") or {}).get("segments") or rtc.get("segments"))
    v_n = rtc.get("toc_do_ngoi_mm_s")
    if v_n is None:
        v_n = feas.get("tip_speed_p50_mm_s")
    mt_one = _mt_str(t4)
    dt_txt = (
        f"Δt={feas.get('d1_dt_min')}/{feas.get('d1_dt_p50')}/{feas.get('d1_dt_max')} s/nút"
        if feas.get("d1_dt_min") is not None else (f"Δt={feas.get('dt_real_s')} s/nút" if feas.get("dt_real_s") else "")
    )
    return "\n".join([
        f"Thời gian viết ước tính ({sp_lbl} tự động, d1={st:g} mm): ≈ {t_v} s ({segs}/29.000 đoạn)"
        if st is not None else f"Thời gian viết ước tính ({sp_lbl} tự động): ≈ {t_v} s",
        f"Tốc độ ngòi ước tính ({sp_lbl} tự động): ≈ {v_n} mm/s ({dt_txt})"
        if dt_txt else f"Tốc độ ngòi ước tính ({sp_lbl} tự động): ≈ {v_n} mm/s",
        f"T tay tối thiểu d/d1/d2: {mt_one or 'chưa tính'} — nạp bằng {pname} Realtime ở Tốc độ (×) từ {sp_v:g} đến 1,0 (số đoạn vẫn phải ≤ 30.000).",
    ])


def _get(d: Dict[str, Any], key: str) -> Any:
    if "." in key:
        k, i = key.split(".")
        return d[k][int(i)]
    return d[key]


def _set(d: Dict[str, Any], key: str, v: float) -> None:
    if "." in key:
        k, i = key.split(".")
        lst = list(d[k])
        lst[int(i)] = v
        d[k] = lst
    else:
        d[key] = v


def open_robot_panel(app) -> Any:
    tk, ttk = app.tk, app.ttk
    from .robot_compose import LAYOUT_DEFAULTS, compose_text
    tool_root = Path(app.catalog.tool_root)
    cfg_path = tool_root / "configs" / "tool_config.json"
    base = dict(DEFAULTS)
    base.update(EXPRESSIVE_DEFAULTS)
    base.update((app.tool_cfg or {}).get("robot_d1_export", {}))
    base.setdefault("margin_mm", 15.0)
    lay0 = dict(LAYOUT_DEFAULTS)
    lay0["letter_height_mm"] = float(base.get("compose_letter_height_mm", lay0["letter_height_mm"]))
    lay0["gap_mm"] = float(base.get("compose_gap_mm", lay0["gap_mm"]))
    lay0["line_gap_mm"] = float(base.get("compose_line_gap_mm", lay0["line_gap_mm"]))
    base.setdefault("press_scale", 1.0)

    win = tk.Toplevel(app.root)
    win.title("Thư pháp robot — ghép chữ · mô phỏng · xuất quỹ đạo Excel")
    win.geometry("1280x820")
    left = ttk.Frame(win, padding=10)
    left.pack(side="left", fill="y")
    right = ttk.Frame(win, padding=(0, 10, 10, 10))
    right.pack(side="left", fill="both", expand=True)

    ttk.Label(left, text="Chữ cần viết", font=("Segoe UI", 11, "bold")).grid(row=0, column=0, columnspan=2, sticky="w")
    cur = ""
    try:
        cur = (app.current_sample or {}).get("char_label", "") or ""
    except Exception:
        pass
    text_var = tk.StringVar(value=str(cur or base.get("compose_text", "") or "A"))
    entry = ttk.Entry(left, textvariable=text_var, width=30, font=("Segoe UI", 14))
    entry.grid(row=1, column=0, columnspan=2, sticky="we", pady=(2, 6))
    # bàn phím chữ: bấm để ghép; chữ chưa có video đã xử lý thì mờ đi
    from .robot_compose import resolve_letter_run
    keys = ttk.Frame(left)
    keys.grid(row=2, column=0, columnspan=2, sticky="we", pady=(0, 6))

    def put(s_: str) -> None:
        entry.insert("insert", s_)
        entry.focus_set()

    def back() -> None:
        i = entry.index("insert")
        if i > 0:
            entry.delete(i - 1)
        entry.focus_set()
    ncol = 9
    key_btns = {}
    for i, ch in enumerate(LETTERS):
        bt = ttk.Button(keys, text=ch, width=3, command=lambda c=ch: put(c))
        bt.grid(row=i // ncol, column=i % ncol, padx=1, pady=1)
        key_btns[ch] = bt
    avail_q: "queue.Queue" = queue.Queue()

    def find_avail() -> None:
        miss = []
        for ch in LETTERS:
            try:
                if resolve_letter_run(tool_root, ch)[0] is None:
                    miss.append(ch)
            except Exception:
                miss.append(ch)
        avail_q.put(miss)

    def poll_avail() -> None:
        try:
            miss = avail_q.get_nowait()
        except queue.Empty:
            win.after(300, poll_avail)
            return
        for ch in miss:
            key_btns[ch].state(["disabled"])
    threading.Thread(target=find_avail, daemon=True).start()
    krow = len(LETTERS) // ncol + 1
    ttk.Button(keys, text="Dấu cách", command=lambda: put(" ")).grid(row=krow, column=0, columnspan=3, sticky="we", padx=1, pady=1)
    ttk.Button(keys, text="⌫ Xóa 1", command=back).grid(row=krow, column=3, columnspan=3, sticky="we", padx=1, pady=1)
    ttk.Button(keys, text="Xóa hết", command=lambda: text_var.set("")).grid(row=krow, column=6, columnspan=3, sticky="we", padx=1, pady=1)
    ttk.Label(left, foreground="#555", wraplength=330,
              text="Bấm chữ để ghép (hoặc gõ). Dấu cách = khoảng trắng. Chữ viết trái → phải, khối chữ căn giữa tờ giấy.").grid(
        row=3, column=0, columnspan=2, sticky="w", pady=(0, 8))
    vars_: Dict[str, Any] = {}
    r = 4
    # kích thước chữ luôn hiện; thông số đặt giấy / an toàn của robot gói trong mục "Thiết lập robot" (ít khi đổi)
    adv = ttk.Frame(left)
    adv_open = {"on": False}
    ar = 0
    for key, label, where in FIELDS:
        basic = where == "lay" or key in ("z_press_cap_mm", "press_scale", "v22_speed_scale")
        parent, row_ = (left, r) if basic else (adv, ar)
        ttk.Label(parent, text=label).grid(row=row_, column=0, sticky="w", pady=2)
        src = lay0 if where == "lay" else base
        v = tk.StringVar(value=str(_get(src, key)))
        ttk.Entry(parent, textvariable=v, width=10).grid(row=row_, column=1, sticky="w", padx=(8, 0))
        vars_[key] = (v, where, label)
        if basic:
            r += 1
        else:
            ar += 1
    ttk.Label(left, text="Bước d1").grid(row=r, column=0, sticky="w", pady=2)
    D1_CHOICES = ("3 mm (mặc định, nhanh)", "2 mm (chính xác hơn)")
    d1_init = D1_CHOICES[1] if float(base.get("d1_step_mm", 3.0)) <= 2.5 else D1_CHOICES[0]
    d1_step_var = tk.StringVar(value=d1_init)
    ttk.Combobox(left, textvariable=d1_step_var, values=D1_CHOICES, state="readonly", width=22).grid(
        row=r, column=1, sticky="w", padx=(8, 0), pady=2)
    r += 1
    ttk.Label(left, text="Giới hạn firmware").grid(row=r, column=0, sticky="w", pady=2)
    FW_CHOICES = ("30000 đoạn (firmware cũ — mặc định)", "55000 đoạn (firmware mới v34_55k)")
    fw_init = FW_CHOICES[1] if int(base.get("firmware_max_segments", 30000)) >= 55000 else FW_CHOICES[0]
    fw_lim_var = tk.StringVar(value=fw_init)
    ttk.Combobox(left, textvariable=fw_lim_var, values=FW_CHOICES, state="readonly", width=30).grid(
        row=r, column=1, sticky="w", padx=(8, 0), pady=2)
    r += 1
    ttk.Label(left, text="Giấy").grid(row=r, column=0, sticky="w", pady=2)
    sheet_row = ttk.Frame(left)
    sheet_row.grid(row=r, column=1, sticky="w", padx=(8, 0))
    sheet_var = tk.StringVar(value=str(base.get("sheet", "A4")))
    ttk.Combobox(sheet_row, textvariable=sheet_var, values=SHEETS, state="readonly", width=5).pack(side="left")
    orient_var = tk.StringVar(value="ngang" if base.get("sheet_orientation", "landscape") == "landscape" else "dọc")
    ttk.Combobox(sheet_row, textvariable=orient_var, values=("ngang", "dọc"), state="readonly", width=6).pack(side="left", padx=4)
    r += 1
    dry_var = tk.BooleanVar(value=bool(base.get("dry_run", False)))
    ttk.Checkbutton(left, variable=dry_var,
                    text="Chạy khô (+30 mm) — nhấc trên không kiểm quỹ đạo trước khi viết thật").grid(
        row=r, column=0, columnspan=2, sticky="w", pady=2)
    r += 1
    fine_var = tk.BooleanVar(value=bool(base.get("d1_step_auto", False)))
    ttk.Checkbutton(left, variable=fine_var,
                    text="Chữ nhỏ (≤ 60 mm): ưu tiên nét đẹp — d1 = 1 mm, viết chậm hơn ~1,7×").grid(
        row=r, column=0, columnspan=2, sticky="w", pady=2)
    r += 1
    ink_dip_var = tk.BooleanVar(value=bool(base.get("ink_dip_enabled", False)))
    ttk.Checkbutton(left, variable=ink_dip_var,
                    text="Chấm mực (tắt mặc định — cần đo tọa độ nghiên mực trước)").grid(
        row=r, column=0, columnspan=2, sticky="w", pady=2)
    r += 1
    adv_btn = ttk.Button(left, text="▸ Thiết lập robot (vị trí giấy, Z, an toàn)")
    adv_btn.grid(row=r, column=0, columnspan=2, sticky="we", pady=(6, 0))
    adv_row = r + 1

    def toggle_adv() -> None:
        adv_open["on"] = not adv_open["on"]
        if adv_open["on"]:
            adv.grid(row=adv_row, column=0, columnspan=2, sticky="we", pady=(4, 0))
            adv_btn.configure(text="▾ Thiết lập robot (vị trí giấy, Z, an toàn)")
        else:
            adv.grid_remove()
            adv_btn.configure(text="▸ Thiết lập robot (vị trí giấy, Z, an toàn)")
    adv_btn.configure(command=toggle_adv)
    r += 2

    btns = ttk.Frame(left)
    btns.grid(row=r, column=0, columnspan=2, sticky="we", pady=(14, 4))
    timing_box = ttk.LabelFrame(left, text="Thời gian & tốc độ v2_1 (tự động — chỉ đọc)", padding=6)
    timing_box.grid(row=r + 1, column=0, columnspan=2, sticky="we", pady=(4, 4))
    v21_timing_var = tk.StringVar(value="Bấm 'Dự báo nhanh' hoặc 'Mô phỏng' để xem thời gian, tốc độ ngòi và T tay tối thiểu d/d1/d2.")
    ttk.Label(timing_box, textvariable=v21_timing_var, foreground="#0f5132", wraplength=320, justify="left").pack(anchor="w")
    status = tk.StringVar(value="Bấm 'Mô phỏng' để xem trước, 'Xuất file Excel' để lưu file chạy robot.")
    ttk.Label(left, textvariable=status, foreground="#1d4ed8", wraplength=330).grid(row=r + 2, column=0, columnspan=2, sticky="w")
    summary = tk.StringVar(value="")
    ttk.Label(left, textvariable=summary, wraplength=330, justify="left").grid(row=r + 3, column=0, columnspan=2, sticky="w", pady=(6, 0))
    ttk.Label(left, foreground="#555", wraplength=330, justify="left",
              text="Đường đi: spline bậc 5 mượt nhất (lệch tâm nét ≤ 0,5 mm), giữ góc nghiêng thật 100% từ video (k=1,0), "
                   "lực nhấn theo độ dày nét; hạ/nhấc bút dọc trục bút. Thời gian viết & tốc độ ngòi do v2_1 tự tính theo "
                   "giới hạn V/A khớp từ Arduino (≤ 30.000 đoạn/file). z âm trong Excel = độ nhấn xuống giấy.").grid(
        row=r + 4, column=0, columnspan=2, sticky="w", pady=(10, 0))

    canvas = tk.Canvas(right, bg="white", highlightthickness=1, highlightbackground="#ccc")
    canvas.pack(fill="both", expand=True)
    state: Dict[str, Any] = dict(img=None, photo=None, last=None, view="ink")

    def show_image(path: Path) -> None:
        try:
            from PIL import Image
            with Image.open(path) as im:
                state["img"] = im.convert("RGB")
            redraw()
        except Exception as exc:
            status.set(f"Không mở được ảnh mô phỏng: {exc}")

    def redraw(_evt=None) -> None:
        im = state.get("img")
        if im is None:
            return
        from PIL import ImageTk
        cw, ch = max(canvas.winfo_width(), 200), max(canvas.winfo_height(), 200)
        s = min(cw / im.width, ch / im.height)
        im2 = im.resize((max(int(im.width * s), 1), max(int(im.height * s), 1)))
        state["photo"] = ImageTk.PhotoImage(im2, master=win)
        canvas.delete("all")
        canvas.create_image(cw // 2, ch // 2, image=state["photo"])

    canvas.bind("<Configure>", redraw)

    def read_inputs():
        cfg = dict(base)
        lay = dict(lay0)
        for key, (v, where, label) in vars_.items():
            try:
                val = float(v.get().replace(",", "."))
            except ValueError:
                raise ValueError(f"Giá trị không hợp lệ: {label} = '{v.get()}'")
            _set(lay if where == "lay" else cfg, key, val)
        cfg["dry_run"] = bool(dry_var.get())
        cfg["d1_step_auto"] = bool(fine_var.get())
        cfg["d1_step_mm"] = 2.0 if d1_step_var.get().startswith("2") else 3.0
        cfg["v21_step_mm"] = cfg["d1_step_mm"]
        fw_lim_sel = 55000 if fw_lim_var.get().startswith("55000") else 30000
        cfg["firmware_max_segments"] = fw_lim_sel
        cfg["max_segments_per_file"] = fw_lim_sel - 1000
        cfg["ink_dip_enabled"] = bool(ink_dip_var.get())
        cfg["write_speed_mm_s"] = 0.0
        cfg["speed_scale"] = 1.0
        cfg["sheet"] = sheet_var.get()
        cfg["sheet_orientation"] = "landscape" if orient_var.get() == "ngang" else "portrait"
        lay["sheet"], lay["sheet_orientation"], lay["margin_mm"] = cfg["sheet"], cfg["sheet_orientation"], cfg["margin_mm"]
        if cfg["max_press_mm"] <= 0 or cfg["z_press_cap_mm"] <= 0 or cfg["lift_mm"] <= 0 or lay["letter_height_mm"] < 0 or float(cfg.get("press_scale", 1.0)) <= 0:
            raise ValueError("Giới hạn độ ấn, tỷ lệ độ ấn, nhấn tối đa, nhấc bút phải > 0; chiều cao chữ ≥ 0")
        sp_in = float(cfg.get("v22_speed_scale", 1.0))
        if not (0.3 - 1e-9 <= sp_in <= 1.0 + 1e-9):
            raise ValueError(f"Tốc độ chạy (×) phải trong khoảng [0,3; 1,0] (đang nhập {sp_in:g})")
        cfg["v22_speed_scale"] = round(sp_in, 4)
        txt = text_var.get().strip()
        if not txt:
            raise ValueError("Chưa nhập chữ cần viết")
        return txt, cfg, lay

    q: "queue.Queue" = queue.Queue()
    busy = {"on": False}

    def run(final: bool, dry_half: bool = False) -> None:
        if busy["on"]:
            return
        try:
            txt, cfg, lay = read_inputs()
        except ValueError as exc:
            app.messagebox.showerror("Sai giá trị", str(exc), parent=win)
            return
        if dry_half:
            cfg = dict(cfg, dry_run=True, v22_speed_scale=0.5)
            final = True
        out = None if final else tool_root / "outputs" / "_ghep_chu" / "_mo_phong_xem_truoc"
        busy["on"] = True
        status.set(
            "Đang xuất bộ chạy khô +30 mm ở tốc độ 0,5 (tự chia file ≤ 29.000 đoạn)…" if dry_half
            else ("Đang tạo đường đi và mô phỏng…" if not final else "Đang xuất file Excel và kiểm tra IK…")
        )

        def work():
            try:
                q.put(("ok", compose_text(tool_root, txt, config=cfg, layout=lay, out_dir=out, check_ik=True), final))
            except Exception as exc:
                msg = str(exc) if "Thiếu dữ liệu cho" in str(exc) else f"{type(exc).__name__}: {exc}\n{traceback.format_exc(limit=3)}"
                q.put(("err", msg, final))
        threading.Thread(target=work, daemon=True).start()
        win.after(150, poll)

    def poll() -> None:
        try:
            kind, res, final = q.get_nowait()
        except queue.Empty:
            win.after(150, poll)
            return
        busy["on"] = False
        if kind == "err":
            status.set("Lỗi: " + res.splitlines()[0])
            app.messagebox.showerror("Lỗi", res, parent=win)
            return
        state["last"] = res
        out = Path(res["out_dir"])
        show_image(out / (res.get("nib_image", "ngoi_but.png") if state.get("view") == "nib" else res.get("image", "mo_phong.png")))
        sim, rob = res.get("simulation", {}), res.get("robot", {})
        ik = (rob.get("ik_check_v2_1") or {}).get("status", "?")
        sh = res.get("sheet", {})
        v21_timing_var.set(format_v21_timing_readonly(res, is_forecast=False))
        lines = [f"Chữ: {res.get('text')}   ·   IK v2_1: {ik}",
                 f"Khung chữ trên giấy: {sim.get('text_box_mm')} mm" + ("" if sh.get("text_fits", True) else "  (⚠ VƯỢT KHỔ GIẤY — giữ nguyên cỡ nhập V31)"),
                 f"Số lần đặt bút: {sim.get('pen_downs')}   ·   {rob.get('rows')} điểm d1   ·   nghiêng tối đa: {sim.get('tilt_deg_max')}°",
                 f"Nhấn z: {sim.get('press_mm_min_max')} mm   ·   nét dự đoán: {sim.get('ink_width_mm_min_max')} mm",
                 f"Z robot: {rob.get('z_robot_mm_min')} … {rob.get('z_robot_mm_max')} mm"]
        if (sim.get("press_deep_frac") or 0) > 0.02:
            lines.append(f"⚠ Nhấn ≥ 25 mm ở {round(100 * sim['press_deep_frac'])}% điểm (max {sim['press_mm_min_max'][1]} mm): "
                         "lông bút robot phải dài hơn mức nhấn; độ nhấn là mô hình bút người (PROVISIONAL) — chạy thử với Z offset dương trước.")
        rtc = rob.get("realtime_v2_1") or {}
        parts = res.get("parts") or []
        if rtc.get("status") == "CHAY_DUOC":
            lines.append(f"v2_1 Realtime (bước {rtc.get('step_mm')} mm): chạy được · viết ≈ {rtc.get('t_viet_s')} s · ngòi ≈ {rtc.get('toc_do_ngoi_mm_s')} mm/s")
        of = rob.get("one_file") or {}
        if of.get("status") == "MOT_FILE":
            sh = of.get("shave") or {}
            lines.append("1 file cho cả bài (đã kiểm đủ: ≤ 30000 đoạn, Timer4, 16 bit)"
                         + (f" · đã bo tròn góc lúc nhấc bút để vừa 1 file (nét trên giấy lệch tối đa {sh.get('paper_dev_max_mm')} mm)"
                            if sh and sh.get("status") == "SHAVED" else ""))
        elif of.get("status") == "KHONG_VUA_1_FILE":
            lines.append("⚠ Bài quá dài cho 1 file (giới hạn Arduino ≈ 600 s / file): " + str(of.get("reason", ""))[:120]
                         + " → đã chia file. Giảm số chữ hoặc cỡ chữ để còn 1 file.")
        if parts:
            sp = rob.get("split_plan") or {}
            one = sp.get("one_file_s")
            lines.append(f"v2_1 Realtime: {len(parts)} file, mỗi file đã kiểm đủ (≤ 30000 đoạn, Timer4, 16 bit) — nạp và chạy LẦN LƯỢT: "
                         + ", ".join(f"{p_['file']} ≈ {(p_.get('realtime_v2_1') or {}).get('t_viet_s')} s" for p_ in parts)
                         + f" · tổng ≈ {sp.get('total_s')} s · xem HUONG_DAN_NAP_FILE.txt")
        elif rtc and rtc.get("status") != "CHAY_DUOC":
            lines.append(f"v2_1 Realtime: {rtc.get('status')} {rtc.get('error', '')[:120]}")
        kn, t4 = rob.get("d1_knots") or {}, rob.get("timer4_v2_1") or {}
        st_ = rob.get("d1_step_mm")
        if st_ is not None and abs(float(st_) - 2.0) > 1e-9:
            why = ("để cả bài vừa 1 file (giới hạn Arduino 30000 đoạn)" if float(st_) > 2.0
                   else "để nét chữ nhỏ không bị cắt góc")
            lines.append(f"⚠ QUAN TRỌNG: trong v2_1 Realtime đặt 'Khoảng cách hai điểm d1' = {float(st_):g} mm (không phải 2) {why}.")
        if kn.get("status") == "D1_KNOTS":
            lines.append(f"Excel = điểm d1 đã nội suy sẵn: {kn.get('n_knots')} điểm cách đều {kn.get('step_mm'):g} mm "
                         f"(từ {kn.get('n_dense')} điểm đường cong) — v2_1 đặt bước d1 = {kn.get('step_mm'):g} mm sẽ dùng đúng các điểm này.")
        elif kn:
            lines.append(f"Điểm d1: {kn.get('status')} — Excel giữ đường dày.")
        if t4.get("status") in ("TIMER4_OK", "TIMER4_OK_SHIFTED"):
            ar = t4.get("arduino") or {}
            lines.append("Arduino: đã kiểm Timer4 + giới hạn 16 bit (độ dời gói ≤ 32000, tick ≤ 65535, khoảng chờ ≤ 65535)"
                         + (f" · max {ar.get('delta_abs_max')}/32000, {ar.get('segments')} gói, xung gần nhất {ar.get('pulse_spacing_min_ticks')} tick ≥ 40"
                            if ar else "")
                         + (f" · dịch cả chữ {t4.get('shift_xy_mm')} mm để tránh lỗi Timer4" if t4["status"] == "TIMER4_OK_SHIFTED" else ""))
        elif t4:
            lines.append(f"⚠ Timer4: {t4.get('status')} {str(t4.get('error') or '')[:100]}")
        def _mt(t4_, name_=""):
            mt = (t4_ or {}).get("manual_T") or {}
            if mt.get("status") == "OK":
                return (f"{name_}T d = {mt['T_d_s']:g}, T d1 = {mt['T_d1_s']:g}, T d2 = {mt['T_d2_s']:g} s")
            return None
        mts = [_mt(p_.get("timer4_v2_1"), p_["file"].replace("chay_quy_dao_robot_", "").replace(".xlsx", "") + ": ") for p_ in parts] \
            if parts else [_mt(t4)]
        mts = [m_ for m_ in mts if m_]
        if mts:
            lines.append("Nếu chọn 'Nhập T từng đoạn' trong v2_1: nhập đúng " + " · ".join(mts)
                         + " (T nhỏ hơn → v2_1 báo vượt V/A; T khác chưa được kiểm Timer4 — tốt nhất để T tự động).")
        from .d1_preview import summary_line
        lines.append(summary_line(rob.get("d1_curve")))
        feas = rob.get("feasibility")
        if isinstance(feas, dict) and feas.get("status") not in (None, "CHIA_FILE"):
            from .feasibility import feasibility_log_line
            lines.append(feasibility_log_line(feas))
            for w_ in (feas.get("warnings") or [])[:3]:
                lines.append("⚠ " + w_)
        summary.set("\n".join(lines))
        if final:
            status.set((f"Đã xuất {len(parts)} file chạy lần lượt trong {out}: " + ", ".join(p_['file'] for p_ in parts))
                       if parts else f"Đã xuất: {out / res['file']}")
        else:
            status.set("Mô phỏng xong. Nếu ưng ý bấm 'Xuất file Excel'.")
        if ik != "IK_OK" and not str(ik).startswith("SKIPPED"):
            app.messagebox.showwarning("IK chưa đạt", f"Kiểm tra IK v2_1: {ik}. Hãy đổi tâm tờ giấy / chiều cao chữ / nghiêng tối đa.", parent=win)

    def open_folder() -> None:
        res = state.get("last")
        from .robot_compose import ket_qua_root
        p = Path(res["out_dir"]) if res else ket_qua_root(tool_root)
        try:
            os.startfile(str(p))  # type: ignore[attr-defined]
        except Exception:
            app.messagebox.showinfo("Thư mục", str(p), parent=win)

    def save_defaults() -> None:
        try:
            txt, cfg, lay = read_inputs()
            full = json.loads(cfg_path.read_text("utf-8-sig"))
            rd = full.setdefault("robot_d1_export", {})
            for key, (v, where, label) in vars_.items():
                k = key.split(".")[0]
                if where == "cfg":
                    rd[k] = cfg[k]
            rd["compose_letter_height_mm"] = lay["letter_height_mm"]
            rd["compose_gap_mm"] = lay["gap_mm"]
            rd["compose_line_gap_mm"] = lay["line_gap_mm"]
            rd["press_scale"] = float(cfg.get("press_scale", 1.0))
            rd["v22_speed_scale"] = float(cfg.get("v22_speed_scale", 1.0))
            rd["d1_step_mm"] = float(cfg.get("d1_step_mm", 3.0))
            rd["v21_step_mm"] = float(cfg.get("d1_step_mm", 3.0))
            rd["firmware_max_segments"] = int(cfg.get("firmware_max_segments", 30000))
            rd["max_segments_per_file"] = int(cfg.get("firmware_max_segments", 30000)) - 1000
            rd["write_speed_mm_s"] = 0.0
            rd["speed_scale"] = 1.0
            rd["sheet"], rd["sheet_orientation"] = cfg["sheet"], cfg["sheet_orientation"]
            rd["d1_step_auto"] = bool(cfg.get("d1_step_auto", False))
            rd["ink_dip_enabled"] = bool(cfg.get("ink_dip_enabled", False))
            cfg_path.write_text(json.dumps(full, ensure_ascii=False, indent=2), encoding="utf-8")
            app.tool_cfg = full
            status.set("Đã lưu làm mặc định (configs/tool_config.json).")
        except Exception as exc:
            app.messagebox.showerror("Không lưu được", str(exc), parent=win)

    def measure_paper_3pts() -> None:
        dlg = tk.Toplevel(win)
        dlg.title("Đo mặt giấy 3 điểm (R4)")
        dlg.transient(win)
        frm = ttk.Frame(dlg, padding=10)
        frm.pack(fill="both", expand=True)
        ttk.Label(frm, text="Nhập tọa độ (x, y, z) mm đo bằng tay khi bút chạm mặt giấy tại 3 góc A4:",
                  wraplength=360).grid(row=0, column=0, columnspan=4, sticky="w", pady=(0, 6))
        plane0 = base.get("paper_plane") or {}
        pts0 = plane0.get("points_xyz_mm") or [[310.0, -130.0, 0.0], [310.0, 130.0, 0.0], [490.0, 0.0, 0.0]]
        entries = []
        for idx, lbl in enumerate(("Góc 1 (x, y, z)", "Góc 2 (x, y, z)", "Góc 3 (x, y, z)")):
            ttk.Label(frm, text=lbl).grid(row=idx + 1, column=0, sticky="w", pady=2)
            row_vars = []
            for j in range(3):
                sv = tk.StringVar(value=str(pts0[idx][j] if idx < len(pts0) else 0.0))
                ttk.Entry(frm, textvariable=sv, width=9).grid(row=idx + 1, column=j + 1, padx=3, pady=2)
                row_vars.append(sv)
            entries.append(row_vars)

        def _save_plane() -> None:
            try:
                pts = [[float(sv.get().replace(",", ".")) for sv in rv] for rv in entries]
                from tools.do_mat_giay_3_diem import save_paper_plane_to_config
                res_p = save_paper_plane_to_config(pts[0], pts[1], pts[2], cfg_path=cfg_path)
                base["paper_plane"] = res_p
                base["paper_z_robot_mm"] = res_p["z_at_center_mm"]
                if "paper_z_robot_mm" in vars_:
                    vars_["paper_z_robot_mm"][0].set(str(res_p["z_at_center_mm"]))
                status.set(f"Đã lưu mặt giấy 3 điểm: nghiêng {res_p['tilt_deg']}°, chênh trên A4 = {res_p['z_span_on_a4_mm']} mm.")
                dlg.destroy()
            except Exception as exc:
                app.messagebox.showerror("Lỗi đo mặt giấy 3 điểm", str(exc), parent=dlg)

        ttk.Button(frm, text="Lưu mặt phẳng giấy", command=_save_plane).grid(row=5, column=0, columnspan=4, sticky="we", pady=(8, 0))

    def run_forecast() -> None:
        if busy["on"]:
            return
        try:
            txt, cfg, lay = read_inputs()
        except ValueError as exc:
            app.messagebox.showerror("Sai giá trị", str(exc), parent=win)
            return
        busy["on"] = True
        status.set("Đang dự báo nhanh (số đoạn, số file, bước d1, vượt A4)…")

        def _fwork():
            try:
                from .robot_compose import forecast_compose
                q.put(("forecast", forecast_compose(tool_root, txt, config=cfg, layout=lay), False))
            except Exception as exc:
                q.put(("err", f"{type(exc).__name__}: {exc}", False))
        threading.Thread(target=_fwork, daemon=True).start()
        win.after(150, poll_forecast)

    def poll_forecast() -> None:
        try:
            kind, res, _ = q.get_nowait()
        except queue.Empty:
            win.after(150, poll_forecast)
            return
        busy["on"] = False
        if kind == "err":
            status.set("Lỗi dự báo: " + str(res).splitlines()[0])
            return
        if not res.get("ok"):
            status.set("Dự báo: " + str(res.get("error", "")))
            summary.set(str(res.get("error", "")))
            return
        status.set("Dự báo xong (khóa góc thật video k = 1,0).")
        v21_timing_var.set(format_v21_timing_readonly(res, is_forecast=True))
        summary.set(res.get("summary_text", ""))

    ttk.Button(btns, text="Dự báo nhanh (đoạn / file / A4)", command=run_forecast).pack(fill="x", pady=(0, 4))
    ttk.Button(btns, text="Mô phỏng", style="Action.TButton", command=lambda: run(False)).pack(fill="x")
    ttk.Button(btns, text="Xuất file Excel", style="Action.TButton", command=lambda: run(True)).pack(fill="x", pady=4)
    ttk.Button(btns, text="Xuất bộ chạy khô +30 mm ở tốc độ 0,5", command=lambda: run(True, dry_half=True)).pack(fill="x", pady=(0, 4))
    def show_view(v: str) -> None:
        state["view"] = v
        res = state.get("last")
        if not res:
            status.set("Bấm 'Mô phỏng' trước.")
            return
        name = res.get("nib_image", "ngoi_but.png") if v == "nib" else res.get("image", "mo_phong.png")
        show_image(Path(res["out_dir"]) / name)
        n = res.get("nib")
        if v == "nib" and isinstance(n, dict):
            status.set(f"Ngòi bút: X {n['x_range']} · Y {n['y_range']} · Z {n['z_range']} mm · nhấn ≤ {n['press_max_mm']} mm · "
                       f"nghiêng ≤ {n['tilt_max_deg']}° · rx {n['rx_range']} · ry {n['ry_range']} · rz {n['rz_range']}°")
    row1 = ttk.Frame(btns)
    row1.pack(fill="x", pady=(0, 4))
    ttk.Button(row1, text="Xem mực trên giấy", command=lambda: show_view("ink")).pack(side="left", expand=True, fill="x")
    ttk.Button(row1, text="Xem ngòi bút (XYZ, góc)", command=lambda: show_view("nib")).pack(side="left", expand=True, fill="x", padx=(4, 0))
    row2 = ttk.Frame(btns)
    row2.pack(fill="x", pady=(0, 4))
    ttk.Button(row2, text="Mở thư mục kết quả", command=open_folder).pack(side="left", expand=True, fill="x")
    ttk.Button(row2, text="Lưu làm mặc định", command=save_defaults).pack(side="left", expand=True, fill="x", padx=(4, 0))
    ttk.Button(btns, text="Đo mặt giấy 3 điểm", command=measure_paper_3pts).pack(fill="x")
    win.after(300, poll_avail)
    win.after(300, lambda: run(False))
    return win
