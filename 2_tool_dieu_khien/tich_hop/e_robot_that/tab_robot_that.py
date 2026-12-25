"""Tab 5 "Robot thật": một màn hình đi theo đúng thứ tự làm việc ở xưởng.

① Nạp firmware LQR/LQG → ② Kết nối → ③ Quỹ đạo → ④ Chạy KHÔNG / LQR / LQG → ⑤ So sánh rung.
Phần logic gửi lệnh/ghi dữ liệu (`on_rt_*`) nằm ở app.py; file này chỉ dựng màn hình, đèn trạng thái và việc nạp firmware.
"""
from __future__ import annotations

import queue
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, scrolledtext, ttk
from typing import Any, Callable, Dict, List, Optional

from . import nap_firmware as nf

XANH, DO, VANG, XAM = "#16A34A", "#DC2626", "#D97706", "#9CA3AF"
MAU_CHU = {"ok": XANH, "loi": DO, "cho": VANG, "": "#374151"}
CHUA_CO_CHU = "Chưa có chữ: tạo ở Tab 1 'Ghép chữ', quay lại đây là chữ tự vào giao diện."
CAC_BUOC = ("1. Nạp firmware", "2. Kết nối", "3. Quỹ đạo", "4. Chạy & ghi", "5. So sánh")


class TabRobotThat:
    """Mixin cho AppTichHop."""

    # ================================================================ dựng màn hình
    def _build_tab_bang_stm32(self) -> None:
        from .bang_stm32_day_du import tim_realtime
        from .du_lieu_robot import THU_MUC_LOG, ma_thiet_ke_tool

        self.bang_stm32 = None
        self.var_bang_nguon = tk.StringVar(value="")
        self.var_bang_trang_thai = tk.StringVar(value="Bảng điều khiển chưa mở.")
        self.var_rt_mode = tk.IntVar(value=0)
        self.var_rt_apply = tk.BooleanVar(value=False)
        self.var_rt_tu_ghi = tk.BooleanVar(value=True)
        self.var_rt_info = tk.StringVar(value="Chưa có lần chạy nào.")
        self.var_rt_lan_chay = tk.StringVar(value="Bước tiếp: chọn cổng COM rồi bấm KẾT NỐI.")
        self._rt_logs: List[Path] = []
        self._rt_ho_so_ban = False
        self.var_rt_tu_ve = tk.BooleanVar(value=True)
        self._rt_do_thi: Any = None
        self._rt_q: "queue.Queue[tuple]" = queue.Queue()
        self._rt_moc_tu = 0.0
        self._rt_kq: Dict[str, Dict[str, Any]] = {}
        self._rt_tu_ghi_dang = False
        self._rt_dung_tu = 0.0
        self._rt_mode_da_gui: Optional[int] = None
        self._rt_noi_tu, self._rt_thu_bat, self._rt_khung_truoc = 0.0, 0, 0
        self._hen_ma: Dict[str, str] = {}
        self._nhan_nen: List[tk.Label] = []

        self._nap_q: "queue.Queue[tuple]" = queue.Queue()
        self._nap_ban = False
        self._nap_hong = False                                   # C56: lần nạp cuối hỏng, chip chưa có chương trình đúng
        self._nap_xong_lan_cuoi: Optional[str] = None
        self._nap_bo_mach: Optional[Dict[str, Any]] = None
        self._nap_cli: Optional[Path] = None
        self._nap_file = nf.BIN_MAC_DINH
        self._nap_kiem: Dict[str, Any] = {}
        mt = ma_thiet_ke_tool()
        self._ma_tool: Optional[int] = mt.get("ma") if mt.get("ok") else None
        self._ma_tool_loi = "" if mt.get("ok") else str(mt.get("ly_do", ""))

        tab = self.tab_bang_stm32
        st = ttk.Style(self.root)
        st.configure("Buoc.TLabelframe.Label", font=("TkDefaultFont", 10, "bold"), foreground="#1E3A5F")
        st.configure("Chinh.TButton", font=("TkDefaultFont", 10, "bold"), padding=(10, 6))

        # C54: màn hình chính của tab = một dải lệnh của tool + nguyên giao diện điều khiển của DATN_code_goc.
        # Nạp firmware, bảng so sánh, nhật ký, chỉnh tay nằm ở trang "Chi tiết" (nút ở góc phải).
        self._qd_da_dua: Any = None
        self._dung_dai_lenh(tab)
        self.khung_bang = ttk.Frame(tab)
        self.khung_bang.pack(fill=tk.BOTH, expand=True)
        self.trang_chi_tiet = ttk.Frame(tab)
        tab = self.trang_chi_tiet

        # --- thanh 5 bước
        bar = ttk.Frame(tab)
        bar.pack(fill=tk.X, pady=(0, 6))
        self._rt_den: List[tk.Label] = []
        for i, ten in enumerate(CAC_BUOC):
            if i:
                ttk.Label(bar, text="→", foreground=XAM).pack(side=tk.LEFT, padx=2)
            o = tk.Frame(bar, bd=1, relief=tk.GROOVE, bg="#F9FAFB", padx=8, pady=3)
            o.pack(side=tk.LEFT, fill=tk.X, expand=True)
            d = tk.Label(o, text="●", fg=XAM, bg="#F9FAFB", font=("TkDefaultFont", 11, "bold"))
            d.pack(side=tk.LEFT, padx=(0, 5))
            tk.Label(o, text=ten, bg="#F9FAFB", fg="#111827", font=("TkDefaultFont", 9, "bold")).pack(side=tk.LEFT)
            self._rt_den.append(d)

        than = ttk.Frame(tab)
        than.pack(fill=tk.X)
        than.columnconfigure(0, weight=1, uniform="c")
        than.columnconfigure(1, weight=1, uniform="c")
        trai, phai = ttk.Frame(than), ttk.Frame(than)
        trai.grid(row=0, column=0, sticky=tk.NSEW, padx=(0, 4))
        phai.grid(row=0, column=1, sticky=tk.NSEW, padx=(4, 0))
        nk = ttk.LabelFrame(tab, text="Nhật ký", padding=4)
        nk.pack(fill=tk.BOTH, expand=True)
        self.txt_rt_log = scrolledtext.ScrolledText(nk, height=6, font=("Consolas", 9), state="disabled", wrap=tk.WORD)
        self.txt_rt_log.pack(fill=tk.BOTH, expand=True)

        self._dung_the_firmware(self._the(trai, "Nạp firmware LQR / LQG vào STM32"))
        self._dung_the_ket_noi(self._the(trai, "Kết nối lại sau khi mất COM"))
        self._dung_the_so_sanh(self._the(phai, "So sánh rung 3 chế độ (encoder ở động cơ, không phải ở khâu)"), THU_MUC_LOG)
        self._dung_nang_cao(phai, THU_MUC_LOG)

        try:
            n = tim_realtime()
            self.var_bang_nguon.set(f"Bảng điều khiển: {n.path} ({n.phien_ban})" + ("" if n.cho_phep_com else " — KHÓA COM"))
        except Exception as exc:
            self.var_bang_nguon.set(f"Không tìm thấy realtime.py: {exc}")
        self._nap_kiem_file()
        self.root.after(50, self._nap_tim_cli)
        self._hen("rt_tick", 300, self._rt_tick)
        self._hen("nap_bom", 120, self._nap_bom)
        self._rt_hien_trang(False)
        self.notebook.bind("<<NotebookTabChanged>>", self._rt_khi_doi_tab, add="+")
        try:
            self.root.protocol("WM_DELETE_WINDOW", self._dong_app)
        except Exception:
            pass

    def _the(self, cha: tk.Widget, ten: str) -> ttk.LabelFrame:
        f = ttk.LabelFrame(cha, text=ten, padding=(10, 6), style="Buoc.TLabelframe")
        f.pack(fill=tk.X, pady=(0, 6))
        return f

    def _hen(self, ten: str, ms: int, ham: Callable[[], None]) -> None:
        """Hẹn giờ của tool; bảng realtime.py không được hủy các mã này (xem BangStm32DayDu._giu_hen_gio)."""
        try:
            self._hen_ma[ten] = str(self.root.after(ms, ham))
        except Exception:
            pass

    def _dong_mau_nen(self) -> None:
        """Bảng realtime.py đổi kiểu ttk chung → cho nền các dòng chữ của Tab 5 theo kiểu mới."""
        bg = ttk.Style(self.root).lookup("TFrame", "background")
        for lb in self._nhan_nen:
            try:
                lb.configure(bg=bg or lb.cget("bg"))
            except Exception:
                pass

    def _dong(self, cha: tk.Widget, bien: tk.StringVar, rong: int = 640, **kw: Any) -> tk.Label:
        bg = ttk.Style(cha).lookup("TFrame", "background") or "#dcdad5"
        lb = tk.Label(cha, textvariable=bien, justify=tk.LEFT, anchor=tk.W, wraplength=rong, bg=bg, **kw)
        lb.pack(fill=tk.X, anchor=tk.W, pady=1)
        self._nhan_nen.append(lb)
        lb.bind("<Configure>", lambda e: lb.configure(wraplength=max(200, e.width - 6)))
        return lb

    def _dung_the_firmware(self, f: ttk.LabelFrame) -> None:
        self.var_nap_file = tk.StringVar()
        self.var_nap_cli = tk.StringVar(value="Đang tìm chương trình nạp…")
        self.var_nap_bo = tk.StringVar(value="Bo mạch: chưa đọc.")
        self.var_nap_tt = tk.StringVar(value="")
        h = ttk.Frame(f)
        h.pack(fill=tk.X)
        self.btn_nap_chon = ttk.Button(h, text="Chọn file…", command=self.on_nap_chon_file)
        self.btn_nap_chon.pack(side=tk.RIGHT, padx=(6, 0))
        w = ttk.Frame(h)
        w.pack(side=tk.LEFT, fill=tk.X, expand=True)
        self.lbl_nap_file = self._dong(w, self.var_nap_file, 480)
        h2 = ttk.Frame(f)
        h2.pack(fill=tk.X)
        self.btn_nap_cli = ttk.Button(h2, text="Chỉ đường dẫn…", command=self.on_nap_chon_cli)
        w2 = ttk.Frame(h2)
        w2.pack(side=tk.LEFT, fill=tk.X, expand=True)
        self.lbl_nap_cli = self._dong(w2, self.var_nap_cli, 480)
        self.lbl_nap_bo = self._dong(f, self.var_nap_bo)
        r = ttk.Frame(f)
        r.pack(fill=tk.X, pady=(2, 0))
        self.btn_nap_doc = ttk.Button(r, text="Kiểm tra bo mạch", command=self.on_nap_doc_bo)
        self.btn_nap_doc.pack(side=tk.LEFT, padx=(0, 6))
        self.btn_nap = ttk.Button(r, text="⬇ NẠP BẢN MỚI NHẤT", style="Chinh.TButton", command=self.on_nap)
        self.btn_nap.pack(side=tk.LEFT, padx=(0, 6))
        self.pb_nap = ttk.Progressbar(r, maximum=100, length=120)
        self.pb_nap.pack(side=tk.RIGHT, fill=tk.X, expand=True, padx=(8, 0))
        self.lbl_nap_tt = self._dong(f, self.var_nap_tt, font=("TkDefaultFont", 9, "bold"))
        self._add_tooltip(self.btn_nap_doc, "Chỉ đọc qua ST-LINK: loại chip, điện áp, firmware đang nằm trong chip. Không reset, không ghi.")
        self._add_tooltip(self.btn_nap, "Tự biên dịch nếu mã C đã đổi → so với chip → sao lưu bản cũ → nạp → kiểm ngược → khởi động lại STM32. Hỏi xác nhận một lần.")
        self._add_tooltip(self.btn_nap_chon, "Chọn file .bin khác (ví dụ khôi phục bản sao lưu trong ket_qua/sao_luu_firmware).")

    def _dung_the_ket_noi(self, f: ttk.LabelFrame) -> None:
        r = ttk.Frame(f)
        r.pack(fill=tk.X)
        self.btn_rt_lay_goc = ttk.Button(r, text="Lấy lại góc sau mất kết nối", command=self.on_rt_lay_lai_goc)
        self.btn_rt_lay_goc.pack(side=tk.LEFT)
        self._add_tooltip(self.btn_rt_lay_goc, "Dùng khi rớt COM giữa chừng: kết nối lại, nhả phanh, bật EN và ON, rồi bấm nút này. "
                                               "STM32 trả lại góc (theo xung) lúc rớt. Robot không chuyển động.")
        self.lbl_bang_tt = self._dong(f, self.var_bang_trang_thai)

    def _dung_dai_lenh(self, tab: tk.Widget) -> None:
        """Dải lệnh trên cùng: chạy KHÔNG / LQR / LQG, dừng. Chữ lấy từ Tab 1 'Ghép chữ' (C55: bỏ ô nhập chữ trùng ở đây);
        phần nối COM, phanh, ON ở ngay giao diện bên dưới."""
        r0 = ttk.Frame(tab)
        r0.pack(fill=tk.X)
        tip = {0: "Chạy quỹ đạo, không bù. Chạy lần này trước để có mốc so sánh.",
               1: "Bật LQR trên STM32, bù xung thật vào động cơ. Có hộp xác nhận.",
               3: "Bật LQG (Kalman + LQR) trên STM32, bù xung thật vào động cơ. Có hộp xác nhận."}
        self.var_rt_o: Dict[int, tk.StringVar] = {}
        self.btn_rt_stop = tk.Button(r0, text="■ DỪNG ROBOT", bg="#B91C1C", fg="white", activebackground="#7F1D1D", activeforeground="white",
                                     font=("Segoe UI", 11, "bold"), relief="flat", padx=16, pady=4, command=self.on_rt_stop)
        self.btn_rt_stop.pack(side=tk.RIGHT)
        self._add_tooltip(self.btn_rt_stop, "Dừng chuyển động, hủy quỹ đạo, tắt bù LQR/LQG. Không thay cho nút dừng khẩn trên tủ điện.")
        for m, t in ((0, "▶ Chạy KHÔNG bù"), (1, "▶ Chạy LQR"), (3, "▶ Chạy LQG")):
            b = ttk.Button(r0, text=t, style="Chinh.TButton", command=lambda m=m: self.on_rt_chay(m))
            b.pack(side=tk.LEFT, padx=(0, 6))
            setattr(self, f"btn_rt_chay_{m}", b)
            self._add_tooltip(b, tip[m])
            self.var_rt_o[m] = tk.StringVar(value="chưa chạy")
        r1 = ttk.Frame(tab)
        r1.pack(fill=tk.X, pady=(3, 4))
        self.btn_rt_chi_tiet = ttk.Button(r1, text="Nạp firmware, chi tiết ▸", command=lambda: self._rt_hien_trang(None))
        self.btn_rt_chi_tiet.pack(side=tk.RIGHT, padx=(6, 0))
        self.btn_rt_ho_so = ttk.Button(r1, text="Xuất hồ sơ", command=self.on_rt_xuat_ho_so)
        self.btn_rt_ho_so.pack(side=tk.RIGHT, padx=(6, 0))
        self._add_tooltip(self.btn_rt_ho_so, "Gom mọi lần chạy cùng chữ và cùng hệ số với lần mới nhất thành một thư mục để gửi người khác kiểm tra: "
                                             "báo cáo, đồ thị, thông số, công thức, số liệu gốc.")
        self.btn_rt_ss = ttk.Button(r1, text="So sánh 3 chế độ", state="disabled", command=self._rt_so_sanh_nhanh)
        self.btn_rt_ss.pack(side=tk.RIGHT, padx=(6, 0))
        self.btn_rt_1lan = ttk.Button(r1, text="Đồ thị rung lần vừa chạy", state="disabled", command=self.on_rt_xem_mot_lan)
        self.btn_rt_1lan.pack(side=tk.RIGHT, padx=(6, 0))
        self._add_tooltip(self.btn_rt_1lan, "Rung từng khớp của lần chạy gần nhất, kể cả chạy tay một khâu. Đo bằng encoder ở động cơ.")
        chu = ttk.Frame(r1)
        chu.pack(side=tk.LEFT, fill=tk.X, expand=True)
        self.lbl_rt_lan = self._dong(chu, self.var_rt_lan_chay, font=("TkDefaultFont", 10, "bold"), fg="#9A3412")
        self.var_rt_qd = tk.StringVar(value=CHUA_CO_CHU)
        self.lbl_rt_qd = self._dong(chu, self.var_rt_qd)

    def _rt_hien_trang(self, chi_tiet: Optional[bool]) -> None:
        """Đổi giữa giao diện điều khiển và trang chi tiết (None = đảo)."""
        if chi_tiet is None:
            chi_tiet = not self.trang_chi_tiet.winfo_manager()
        an, hien = (self.khung_bang, self.trang_chi_tiet) if chi_tiet else (self.trang_chi_tiet, self.khung_bang)
        an.pack_forget()
        hien.pack(fill=tk.BOTH, expand=True)
        self.btn_rt_chi_tiet.configure(text="◂ Về giao diện điều khiển" if chi_tiet else "Nạp firmware, chi tiết ▸")

    def _rt_khi_doi_tab(self, _e: Any = None) -> None:
        """Vào Tab 5: mở sẵn giao diện điều khiển và đưa chữ vừa tạo vào, khỏi bấm thêm bước nào."""
        if self.notebook.select() != str(self.tab_bang_stm32) or self._nap_ban or (self.ctl.connected and not self.ctl.gia_lap):
            return
        b = self.on_mo_bang_stm32() if not self._bang_stm32_dang_mo() else self.bang_stm32
        if b is None or b.dang_chay():
            return
        if self._chu_o_tab1_da_doi():                          # gõ chữ mới ở Tab 1 mà quên bấm tạo: tạo luôn, không chạy nhầm chữ cũ
            if self.on_tao_va_xem() is None:
                return
        if self.quy_dao is not None and self._qd_da_dua is not self.quy_dao:
            self.on_dua_quy_dao_sang_bang()

    def _chu_o_tab1_da_doi(self) -> bool:
        """Tab 1 đang ghi chữ hoặc cỡ khác với quỹ đạo đã tạo gần nhất."""
        o = (self.var_chuoi.get().strip(), self.var_co_chu.get().strip())
        return self.quy_dao is not None and self._chu_da_tao is not None and bool(o[0]) and o != self._chu_da_tao

    def _dung_the_so_sanh(self, f: ttk.LabelFrame, thu_muc: Path) -> None:
        cot = (("che_do", "Chế độ", 90), ("rung", "Rung đầu bút", 140), ("giam", "Giảm so với KHÔNG", 140), ("dl", "Dữ liệu", 190))
        self.tree_rt = ttk.Treeview(f, columns=[c[0] for c in cot], show="headings", height=3)
        for c, t, w in cot:
            self.tree_rt.heading(c, text=t)
            self.tree_rt.column(c, width=w, minwidth=60, anchor=tk.CENTER)
        self.tree_rt.pack(fill=tk.X)
        r = ttk.Frame(f)
        r.pack(fill=tk.X, pady=(6, 0))
        b = ttk.Button(r, text="File cũ…", command=self.on_rt_so_sanh)
        b.pack(side=tk.LEFT, padx=(0, 6))
        self._add_tooltip(b, "Chọn 1 file: xem đồ thị rung lần đó. Chọn nhiều file: so sánh các chế độ.")
        ttk.Button(r, text="Mở thư mục", command=lambda: self._mo_thu_muc(thu_muc)).pack(side=tk.LEFT)
        ttk.Checkbutton(f, text="Tự mở đồ thị rung sau mỗi lần robot chạy", variable=self.var_rt_tu_ve).pack(anchor=tk.W, pady=(4, 0))
        self._rt_ve_bang()

    def _dung_nang_cao(self, cha: tk.Widget, thu_muc: Path) -> None:
        g = ttk.Frame(cha)
        g.pack(fill=tk.X)
        self.btn_rt_nc = ttk.Button(g, text="▶ Nâng cao", command=self._rt_bat_tat_nang_cao)
        self.btn_rt_nc.pack(anchor=tk.W)
        f = self.frm_rt_nc = ttk.LabelFrame(g, text="Chỉnh tay", padding=8)
        r1 = ttk.Frame(f)
        r1.pack(anchor=tk.W)
        for v, t in ((0, "KHÔNG"), (1, "LQR"), (3, "LQG")):
            ttk.Radiobutton(r1, text=t, value=v, variable=self.var_rt_mode).pack(side=tk.LEFT, padx=(0, 6))
        ttk.Checkbutton(r1, text="Bù xung thật (bỏ tick = chỉ đo)", variable=self.var_rt_apply).pack(side=tk.LEFT, padx=(6, 0))
        r2 = ttk.Frame(f)
        r2.pack(anchor=tk.W, pady=(6, 0))
        self.btn_rt_gui = ttk.Button(r2, text="Gửi chế độ", command=self.on_rt_gui_che_do)
        self.btn_rt_gui.pack(side=tk.LEFT, padx=(0, 6))
        ttk.Button(r2, text="Đọc trạng thái STM32", command=self.on_rt_doc_trang_thai).pack(side=tk.LEFT, padx=(0, 6))
        self.btn_rt_ghi = ttk.Button(r2, text="Bắt đầu ghi", command=self.on_rt_ghi_tay)
        self.btn_rt_ghi.pack(side=tk.LEFT)
        self._dong(f, self.var_rt_info, fg="#1F4E79")
        ttk.Checkbutton(f, text="Tự ghi dữ liệu mỗi lần chạy", variable=self.var_rt_tu_ghi).pack(anchor=tk.W, pady=(6, 0))
        self._dong(f, self.var_bang_nguon, fg="#475569")
        self._add_tooltip(self.btn_rt_gui, "Gửi chế độ mà không chạy quỹ đạo. STM32 từ chối khi robot đang chạy.")

    def _rt_bat_tat_nang_cao(self) -> None:
        mo = not self.frm_rt_nc.winfo_manager()
        self.frm_rt_nc.pack(fill=tk.X, pady=(4, 0)) if mo else self.frm_rt_nc.pack_forget()
        self.btn_rt_nc.configure(text="▼ Nâng cao" if mo else "▶ Nâng cao")

    def _dong_app(self) -> None:
        if self._nap_ban:
            messagebox.showwarning("Đang nạp firmware", "Đợi nạp xong rồi mới đóng tool; tắt giữa chừng làm firmware dở dang.")
            return
        try:
            self._rt_dong_do_thi()
            self.on_dong_bang_stm32()          # ngắt COM của bảng trước khi thoát
        finally:
            try:
                if self.ctl.connected:
                    self.ctl.ngat_ket_noi()
            except Exception:
                pass
            self.root.destroy()

    # ================================================================ nạp firmware
    def _nap_tim_cli(self) -> None:
        self._nap_cli = nf.tim_programmer()
        if self._nap_cli is None:
            self.var_nap_cli.set("Chương trình nạp: chưa thấy STM32_Programmer_CLI (có sẵn trong CubeProgrammer hoặc STM32CubeIDE).")
            self.lbl_nap_cli.configure(fg=DO)
            self.btn_nap_cli.pack(side=tk.RIGHT, padx=(6, 0))
        else:
            nguon = "đi kèm STM32CubeIDE" if "externaltools" in str(self._nap_cli) else "STM32CubeProgrammer"
            self.var_nap_cli.set(f"✓ Chương trình nạp: {nguon}")
            self.lbl_nap_cli.configure(fg=XANH)
            self.btn_nap_cli.pack_forget()
        self._nap_cap_nhat_nut()

    def _nap_kiem_file(self) -> None:
        r = self._nap_kiem = nf.kiem_file(self._nap_file, self._ma_tool)
        ten = Path(self._nap_file).name
        if not r["ok"]:
            self.var_nap_file.set(f"✗ {ten}: {r['loi']}")
            mau = DO
        elif Path(self._nap_file) == nf.BIN_MAC_DINH and nf.nguon_da_doi():
            self.var_nap_file.set("⚠ Mã C đã đổi sau lần biên dịch trước. Bấm Nạp thì tool tự biên dịch rồi nạp bản mới.")
            mau = VANG
        elif r["khop_ma"] is False:
            self.var_nap_file.set(f"⚠ {ten} ({r['kich_thuoc'] / 1024:.0f} KB): hệ số LQR/LQG KHÁC tool. Mô phỏng ở Tab 3 sẽ không khớp robot.")
            mau = VANG
        elif r["khop_ma"] is None:
            self.var_nap_file.set(f"⚠ {ten}: không đối chiếu được hệ số LQR/LQG ({self._ma_tool_loi}).")
            mau = VANG
        else:
            sha = "file nguyên vẹn, " if r["khop_sha"] else ""
            self.var_nap_file.set(f"✓ {ten} ({r['kich_thuoc'] / 1024:.0f} KB): {sha}hệ số LQR/LQG khớp mô phỏng (mã {self._ma_tool:08X})")
            mau = XANH
        self.lbl_nap_file.configure(fg=mau)
        self._nap_cap_nhat_nut()

    def on_nap_chon_file(self) -> None:
        fn = filedialog.askopenfilename(title="Chọn firmware .bin", initialdir=str(Path(self._nap_file).parent), filetypes=[("Firmware", "*.bin")])
        if fn:
            self._nap_file = Path(fn)
            self._nap_kiem_file()

    def on_nap_chon_cli(self) -> None:
        fn = filedialog.askopenfilename(title="Chọn STM32_Programmer_CLI", filetypes=[("STM32_Programmer_CLI", "STM32_Programmer_CLI*"), ("Tất cả", "*.*")])
        if not fn:
            return
        if not Path(fn).name.lower().startswith("stm32_programmer_cli"):
            self._show_error("Sai chương trình", nf.LoiNap("Cần chọn đúng file STM32_Programmer_CLI."))
            return
        nf.luu_cau_hinh(Path(fn))
        self._nap_tim_cli()

    def _nap_ly_do_khoa(self) -> str:
        """Vì sao chưa nạp được; '' = được nạp."""
        if self._nap_ban:
            return "Đang làm việc với ST-LINK…"
        if self._nap_cli is None:
            return "Chưa có chương trình nạp."
        if not self._nap_kiem.get("ok"):
            return "File firmware chưa hợp lệ."
        b = self.bang_stm32 if self._bang_stm32_dang_mo() else None
        if b is not None and b.dang_chay():
            return "Robot đang chạy."
        if b is not None and b.dang_ket_noi():
            if not getattr(b, "gon", False):
                return "Ngắt COM trước khi nạp."
        if self.ctl.connected and not self.ctl.gia_lap:
            return "Ngắt COM ở Tab 2 trước khi nạp."
        return ""

    def _nap_cap_nhat_nut(self) -> None:
        ly = self._nap_ly_do_khoa()
        moi = Path(self._nap_file) == nf.BIN_MAC_DINH
        self.btn_nap.configure(state="disabled" if ly else "normal", text="⬇ NẠP BẢN MỚI NHẤT" if moi else "⬇ Nạp file đã chọn")
        self.btn_nap_doc.configure(state="disabled" if ly else "normal")
        if not self._nap_ban and self._nap_xong_lan_cuoi is None:
            self._nap_bao(ly or ("Sẵn sàng nạp. Đang KẾT NỐI thì tool tự khóa PHANH, không cần tắt nguồn động lực."), "cho" if ly else "ok")

    def _nap_bao(self, t: str, muc: str = "") -> None:
        if self.var_nap_tt.get() != t:
            self.var_nap_tt.set(t)
        self.lbl_nap_tt.configure(fg=MAU_CHU[muc])

    def _nap_viec(self, ten: str, ham: Callable[[Callable[[str], None]], Any], xong: Callable[[Any], None]) -> None:
        """Chạy việc với ST-LINK ở luồng phụ; giao diện không đứng, nút STOP vẫn bấm được."""
        ly = self._nap_ly_do_khoa()
        if ly:
            raise nf.LoiNap(ly)
        self._nap_ban = True
        self._nap_xong_lan_cuoi = None
        self._nhat_ky(f"=== {time.strftime('%H:%M:%S')} {ten} ===")
        self.pb_nap["value"] = 0
        self._nap_cap_nhat_nut()
        self._nap_bao(f"{ten}…", "cho")

        def _chay() -> None:
            try:
                kq = ham(lambda d: self._nap_q.put(("dong", d)))
                self._nap_q.put(("xong", xong, kq))
            except Exception as exc:
                self._nap_q.put(("loi", ten, exc))

        self._nap_luong = threading.Thread(target=_chay, daemon=False, name="nap_firmware")
        self._nap_luong.start()

    def _nap_bom(self) -> None:
        """Chuyển tin từ luồng nạp về giao diện."""
        loi = None
        try:
            while True:
                m = self._nap_q.get_nowait()
                if m[0] == "dong":
                    p = nf.phan_tram(m[1])
                    if p is not None:
                        self.pb_nap["value"] = p
                    else:
                        self._nhat_ky(m[1])
                elif m[0] == "buoc":
                    self._nap_bao(m[1], "cho")
                elif m[0] == "xong":
                    self._nap_ban = False
                    self.pb_nap["value"] = 100
                    m[1](m[2])
                    self._nap_cap_nhat_nut()
                else:
                    self._nap_ban = False
                    self.pb_nap["value"] = 0
                    self._nhat_ky(f"LỖI: {m[2]}")
                    self._nap_xong_lan_cuoi = "loi"
                    self._nap_hong = self._nap_hong or bool(getattr(m[2], "da_hong", False))
                    self._nap_bao(f"✗ {m[1]}: {m[2]}", "loi")
                    self._nap_cap_nhat_nut()
                    loi = m[2]
        except queue.Empty:
            pass
        self._hen("nap_bom", 120, self._nap_bom)
        if loi is not None and self._raise_errors:
            raise loi

    def on_nap_doc_bo(self) -> None:
        cli, f = self._nap_cli, Path(self._nap_file)

        def _viec(noi: Callable[[str], None]) -> Dict[str, Any]:
            tt = nf.doc_bo_mach(cli, noi)
            tt["anh"] = nf.nhan_dien_anh(nf.doc_flash(cli, noi), f, self._ma_tool)
            tt["loi"] = nf.danh_thuc(cli, noi)
            return tt

        try:
            self._nap_viec("Đọc bo mạch", _viec, self._nap_nhan_bo)
        except Exception as exc:
            self._show_error("Chưa đọc được bo mạch", exc)

    def _nap_nhan_bo(self, tt: Dict[str, Any]) -> None:
        self._nap_bo_mach = tt
        a = tt["anh"]
        v = f", {tt['dien_ap']:.2f} V" if tt.get("dien_ap") else ""
        self.var_nap_bo.set(f"Bo mạch: STM32H723{v}. Trong chip: {a['mo_ta']}.")
        self.lbl_nap_bo.configure(fg=XANH if a["trung"] else VANG)
        self._nap_xong_lan_cuoi = "doc"
        them = {"da_khoi_dong_lai": " STM32 đang bị dừng, tool đã cho chạy lại: KẾT NỐI lại và SÉT GỐC.",
                "dung": " ⚠ STM32 đang bị dừng: bấm RESET trên bo hoặc tắt bật nguồn bo STM32.",
                "khong_ro": " Nếu KẾT NỐI mà không thấy nhiệt độ: bấm RESET trên bo STM32."}.get(tt.get("loi"), "")
        self._nap_bao(("✓ Không cần nạp lại." if a["trung"] else "Nên nạp firmware LQR/LQG trước khi chạy.") + them, "ok" if a["trung"] and tt.get("loi") != "dung" else "cho")

    def on_nap(self) -> bool:
        """C52: một nút. Bản mới nhất → (biên dịch nếu mã C đã đổi) → so với chip → sao lưu → nạp → kiểm ngược → mở lại bảng."""
        ly = self._nap_ly_do_khoa()
        if ly:
            self._show_error("Chưa nạp được", nf.LoiNap(ly))
            return False
        moi_nhat = Path(self._nap_file) == nf.BIN_MAC_DINH
        dich = moi_nhat and nf.nguon_da_doi()
        gcc = nf.tim_gcc() if dich else None
        if dich and gcc is None:
            self._show_error("Chưa nạp được", nf.LoiNap(
                "Mã C trong firmware đã đổi sau lần biên dịch trước, nhưng không thấy trình biên dịch của STM32CubeIDE. "
                "Cài STM32CubeIDE rồi bấm lại, hoặc bấm 'Chọn file…' để nạp một file .bin có sẵn."))
            return False
        self._nap_kiem_file()
        k = self._nap_kiem
        if not k["ok"] and not dich:
            self._show_error("File không hợp lệ", nf.LoiNap(k["loi"]))
            return False
        b = self.bang_stm32 if self._bang_stm32_dang_mo() else None
        mo_lai = b is not None
        # C56: chỉ cho để nguồn động lực khi chính STM32 đang báo ON tắt, PHANH khóa (đã nối COM) và lần nạp trước không hỏng
        # C58: đang ON / nhả phanh thì tool tự khóa PHANH, tắt ON sau khi người dùng bấm Có, và chỉ nạp khi STM32 báo về là đã khóa
        de_nguon = b is not None and b.stm32_tra_loi() and getattr(b, "gon", False) and not self._nap_hong
        dang_giu = b is not None and b.dang_giu_robot()
        ban = ("BẢN MỚI NHẤT, biên dịch lại từ mã C vừa đổi" if dich else
               f"BẢN MỚI NHẤT, mã hệ số {self._ma_tool:08X}" if moi_nhat and k["khop_ma"] else
               f"{Path(self._nap_file).name} (file bạn chọn)" + ("" if k["khop_ma"] else "\n⚠ File này KHÔNG có bộ hệ số LQR/LQG của tool."))
        if not messagebox.askyesno(
                "Nạp firmware xuống STM32",
                f"Sẽ nạp: {ban}\n\n"
                + (("KHÔNG cần tắt nguồn động lực.\n"
                    + ("Bấm Có thì tool khóa PHANH, tắt ON, đợi STM32 báo đã khóa rồi mới nạp; phanh được giữ khóa trong lúc ghi.\n" if dang_giu else
                       "STM32 báo PHANH đang khóa, ON đang tắt; phanh được giữ khóa trong lúc ghi.\n")
                    + "Lúc ST-LINK vừa nối có một khoảng rất ngắn chân phanh chưa được điều khiển, khớp không có phanh cũng có thể nhích: "
                      "đừng để ai, vật gì trong tầm với, tay để sẵn ở nút dừng khẩn.\n\n") if de_nguon else
                   ("Lần nạp trước bị hỏng, chip không giữ phanh được: tắt nguồn động lực và đỡ cánh tay rồi mới bấm Có.\n\n" if self._nap_hong else
                    "Tool chưa nối được với STM32 nên không biết PHANH đang khóa hay mở.\n"
                    "Nên bấm Không, KẾT NỐI trước để tool tự khóa phanh. Vẫn nạp luôn thì tắt nguồn động lực và đỡ cánh tay.\n\n"))
                + ("Tool sẽ tự ngắt COM, nạp xong mở lại bảng điều khiển.\n" if mo_lai else "")
                + "Bản đang có trong chip được sao lưu trước.\n\n"
                + ("Cánh tay đang đứng yên và không ai trong tầm với?" if de_nguon else "Nguồn động lực đã tắt và cánh tay đã được đỡ?"), icon="warning", default="no"):
            return False
        if b is not None and b.dang_giu_robot():
            try:
                if not b.khoa_phanh_tat_on():
                    raise nf.LoiNap("Đã gửi lệnh khóa PHANH nhưng STM32 chưa báo về là đã khóa. Chưa nạp gì. Bấm PHANH bằng tay trong bảng rồi thử lại; nếu STM32 im hẳn thì ngắt kết nối, tắt nguồn động lực rồi mới nạp.")
            except Exception as exc:
                self._show_error("Chưa nạp được", exc)
                return False
        if mo_lai:
            self.on_dong_bang_stm32()
        self._rt_hien_trang(True)                                # tiến trình nạp nằm ở trang chi tiết
        cli, f, sha = self._nap_cli, Path(self._nap_file), k["sha256"]

        def _viec(noi: Callable[[str], None]) -> Dict[str, Any]:
            nonlocal sha
            if dich:
                self._nap_q.put(("buoc", "Đang biên dịch mã C mới…"))
                nf.bien_dich(gcc, noi)
                sha = nf.kiem_file(f)["sha256"]
            self._nap_q.put(("buoc", "Đang so với bản trong chip…"))
            if nf.chip_da_co(cli, f, noi):
                return {"da_co": True, "mo_lai": mo_lai, "da_khoi_dong_lai": nf.khoi_dong_lai(cli, noi)}      # vừa đọc bằng ST-LINK, lõi có thể đang đứng
            self._nap_q.put(("buoc", "1/2 Đang sao lưu firmware đang có trong chip…"))
            luu = nf.luu_sao_luu(nf.doc_flash(cli, noi))
            self._nap_q.put(("buoc", "2/2 Đang nạp và kiểm ngược. Không rút cáp…"))
            r = nf.nap(cli, f, sha, noi)
            r.update(sao_luu=luu, mo_lai=mo_lai)
            return r

        try:
            self._nap_viec("Nạp firmware", _viec, self._nap_nhan_xong)
        except Exception as exc:
            self._show_error("Chưa nạp được", exc)
            return False
        return True

    def _nap_nhan_xong(self, r: Dict[str, Any]) -> None:
        from .du_lieu_robot import ma_thiet_ke_tool
        mt = ma_thiet_ke_tool()                                 # mã C vừa biên dịch lại có thể mang bộ hệ số mới
        self._ma_tool, self._ma_tool_loi = (mt["ma"], "") if mt["ok"] else (None, mt["ly_do"])
        ten = "bản mới nhất" if Path(self._nap_file) == nf.BIN_MAC_DINH else Path(self._nap_file).name
        self._nap_bo_mach = {"anh": {"trung": True, "mo_ta": "vừa nạp"}}
        self.var_nap_bo.set(f"Bo mạch: STM32H723. Trong chip: {ten}" + (" (đã có sẵn)." if r.get("da_co") else " (vừa nạp)."))
        self.lbl_nap_bo.configure(fg=XANH)
        luu = f" Bản cũ: ket_qua/sao_luu_firmware/{r['sao_luu'].name}." if r.get("sao_luu") else ""
        self._nap_file = nf.BIN_MAC_DINH                        # lần bấm sau lại là bản mới nhất
        self._nap_kiem_file()
        self._nap_xong_lan_cuoi = "nap"
        self._nap_hong = False
        self.on_don_ban_cu()                                    # chỉ giữ bản sao lưu vừa lấy ra khỏi chip
        self._nap_bao(("✓ STM32 đã có đúng bản này, không cần ghi lại. " + ("Đã khởi động lại STM32: KẾT NỐI, đưa robot về HOME rồi SÉT GỐC." if r.get("da_khoi_dong_lai") else
                       "⚠ Chưa khởi động lại được: bấm RESET trên bo STM32 rồi KẾT NỐI.")) if r.get("da_co") else
                      f"✓ Nạp xong {ten}, kiểm ngược đạt.{luu} STM32 quên góc gốc: KẾT NỐI, đưa robot về HOME rồi SÉT GỐC.", "ok")
        if r.get("mo_lai"):
            self.root.after(200, self.on_mo_bang_stm32)

    def _nhat_ky(self, dong: str) -> None:
        """Một nhật ký chung: việc nạp firmware, kết quả từng lần chạy, lỗi."""
        t = self.txt_rt_log
        t.configure(state="normal")
        t.insert(tk.END, dong.rstrip() + "\n")
        if int(t.index("end-1c").split(".")[0]) > 600:
            t.delete("1.0", "100.0")
        t.see(tk.END)
        t.configure(state="disabled")

    # ================================================================ kết quả các lần chạy
    def _rt_nhan_ket_qua(self, p: Path, r: Dict[str, Any]) -> None:
        """Giữ lần chạy mới nhất của từng chế độ."""
        self._nhat_ky(f"{time.strftime('%H:%M:%S')} {r['ten_che_do']}: rung {self._rt_chu_rung(r)}, từng khớp (mrad) "
                      + " ".join(f"{x:.4f}" for x in r["rung_enc_mrad"]) + f"; mất {r['mat_mau']} mẫu; {p}")
        if r.get("kieu") == "chay_tay":          # chạy tay không cùng quỹ đạo với bài viết → không đưa vào bảng so sánh
            return
        cd = list(r.get("che_do") or [])
        m = int(cd[0]) if len(cd) == 1 else (self._rt_mode_da_gui if not cd else None)
        if m in (0, 1, 3):
            self._rt_kq[str(m)] = {k: v for k, v in r.items() if not k.startswith("_")} | {"file": p}
        self._rt_ve_bang()

    @staticmethod
    def _rt_chu_rung(r: Dict[str, Any]) -> str:
        """C59: rung quy ra đầu bút (µm); file cũ thiếu trạng thái thì mới dùng góc J1–J5."""
        return f"đầu bút {r['rung_dau_but_um']:.1f} µm" if r.get("rung_dau_but_um") is not None else f"góc J1–J5 {r['rung_enc_tong_mrad']:.4f} mrad"

    def _rt_ve_bang(self) -> None:
        self.tree_rt.delete(*self.tree_rt.get_children())
        g = self._rt_kq.get("0")
        db = bool(self._rt_kq) and all(r.get("rung_dau_but_um") is not None for r in self._rt_kq.values())
        khoa, dv = ("rung_dau_but_um", "{:.1f} µm") if db else ("rung_enc_tong_mrad", "{:.4f} mrad")
        for m, ten in ((0, "KHÔNG"), (1, "LQR"), (3, "LQG")):
            r = self._rt_kq.get(str(m))
            if r is None:
                self.tree_rt.insert("", tk.END, values=(ten, "—", "—", "chưa chạy"))
                continue
            v = float(r[khoa])
            if r.get("khop_hong"):
                giam = "encoder sai " + ",".join(f"K{j}" for j in r["khop_hong"])
            elif g is not None and g.get("khop_hong"):
                giam = "mốc KHÔNG bị hỏng"
            elif m == 0:
                giam = "mốc"
            elif g is None:
                giam = "cần chạy KHÔNG"
            elif float(g[khoa]) <= 0:
                giam = "—"
            else:
                giam = f"{100 * (1 - v / float(g[khoa])):+.1f} %"
            dl = "bù đã TỰ NGẮT" if r.get("ngat") else "hệ số KHÔNG khớp" if r.get("khop_ma") is False else "encoder dao động → tự về LQR" if r.get("ve_lqr") else (f"mất {r['mat_mau']} mẫu" if r.get("mat_mau") else "đủ mẫu")
            self.tree_rt.insert("", tk.END, values=(ten, dv.format(v), giam, dl))
            self.var_rt_o[m].set("đã chạy: " + dv.format(v))
        self.btn_rt_ss.configure(state="normal" if len(self._rt_kq) >= 2 else "disabled")

    def _rt_xoa_ket_qua(self) -> None:
        """Đổi quỹ đạo thì bỏ kết quả cũ khỏi bảng: chỉ so sánh các lần chạy cùng một quỹ đạo (file vẫn còn)."""
        self._rt_kq.clear()
        for v in self.var_rt_o.values():
            v.set("chưa chạy")
        self._rt_ve_bang()

    def _rt_so_sanh_nhanh(self) -> Any:
        return self.on_rt_so_sanh([self._rt_kq[k]["file"] for k in ("0", "1", "3") if k in self._rt_kq])

    def on_rt_xem_mot_lan(self, path: Optional[Path] = None) -> bool:
        """Đồ thị rung của một lần chạy (mặc định: lần gần nhất), mở ở tiến trình riêng nên không ảnh hưởng robot."""
        if path is None:
            if not self._rt_logs:
                self._show_error("Chưa xem được đồ thị rung",
                                 RuntimeError("Chưa có lần chạy nào được ghi: nối COM rồi cho robot chạy một lần."))
                return False
            path = self._rt_logs[-1]
        return self._rt_mo_tien_trinh(Path(path), ve=True, lay_kq=False)

    def _rt_mo_tien_trinh(self, path: Path, *, ve: bool, lay_kq: bool) -> bool:
        import json
        import os
        import subprocess
        import sys
        import threading

        lenh = [sys.executable, "-m", "tich_hop.e_robot_that.xem_rung", str(path)] + ([] if ve else ["--khong-ve"])
        co = 0x08000000 | 0x00004000 if sys.platform == "win32" else 0     # không cửa sổ console, ưu tiên thấp hơn tool
        try:
            if ve:
                self._rt_dong_do_thi()                                      # chỉ giữ một cửa sổ đồ thị
            tt = subprocess.Popen(lenh, cwd=str(Path(__file__).resolve().parents[2]), stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                  stderr=subprocess.DEVNULL, creationflags=co, env={**os.environ, "PYTHONIOENCODING": "utf-8"})
        except Exception as exc:
            self._show_error("Chưa mở được đồ thị rung", exc)
            return False
        if ve:
            self._rt_do_thi = tt

        def _doc() -> None:
            try:
                r = json.loads(tt.stdout.readline().decode("utf-8"))
            except Exception:
                r = {"loi": "tiến trình phân tích dừng giữa chừng"}
            if lay_kq:
                self._rt_q.put((Path(path), r))
            tt.wait()
        threading.Thread(target=_doc, daemon=True).start()
        return True

    # ================================================================ C60: xuất hồ sơ kết quả
    def on_rt_xuat_ho_so(self, paths: Optional[List[Path]] = None) -> bool:
        """Một thư mục tự đủ để gửi người khác. Tính ở tiến trình riêng; không làm khi robot đang chạy."""
        import json
        import os
        import subprocess
        import sys
        from tich_hop.e_robot_that import ho_so as hs

        try:
            if self._rt_ho_so_ban:
                raise RuntimeError("Đang xuất hồ sơ, đợi xong rồi bấm lại.")
            b = self.bang_stm32 if self._bang_stm32_dang_mo() else None
            if b is not None and (b.dang_chay() or getattr(getattr(b, "kenh", None), "dang_ghi", False)):
                raise RuntimeError("Robot đang chạy hoặc tool đang ghi: đợi xong rồi mới xuất hồ sơ.")
            ds = [Path(p) for p in paths] if paths else hs.cung_nhom_moi_nhat()
            if not ds:
                raise RuntimeError("Chưa có lần chạy quỹ đạo nào được ghi: cho robot chạy một lần trước.")
            m = hs._meta(ds[-1]) or {}
            dem = hs.dem_che_do(ds)
            thieu = "" if "KHÔNG" in dem and ("LQR" in dem or "LQG" in dem) else "\n\nCần có cả KHÔNG bù và LQR hoặc LQG thì mới tính được mức giảm rung."
            if not messagebox.askyesno("Xuất hồ sơ kết quả", f"Chữ “{m.get('chuoi', '')}”, cỡ {float(m.get('co_chu_mm') or 0):g} mm.\nCác lần chạy: {dem}.{thieu}\n\n"
                                       f"Thư mục khoảng {hs.uoc_dung_luong_mb(ds):.0f} MB, lưu ở results\\ho_so\\{hs.ten_thu_muc(ds)}.\n\nXuất bây giờ?"):
                return False
            co = 0x08000000 | 0x00004000 if sys.platform == "win32" else 0
            tt = subprocess.Popen([sys.executable, "-m", "tich_hop.e_robot_that.ho_so", str(hs.THU_MUC_HO_SO), *map(str, ds)], cwd=str(Path(__file__).resolve().parents[2]),
                                  stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, creationflags=co,
                                  env={**os.environ, "PYTHONIOENCODING": "utf-8", "OPENBLAS_NUM_THREADS": "1"})
        except Exception as exc:
            self._show_error("Chưa xuất được hồ sơ", exc)
            return False
        self._rt_ho_so_ban = True
        self.btn_rt_ho_so.configure(text="Đang xuất…", state="disabled")
        q: "queue.Queue[dict]" = queue.Queue()

        def _doc() -> None:
            cuoi = {"loi": "phần xuất hồ sơ dừng giữa chừng"}
            for d in tt.stdout:
                try:
                    cuoi = json.loads(d.decode("utf-8"))
                except ValueError:
                    continue
                if "buoc" in cuoi:
                    q.put(cuoi)
            tt.wait()
            q.put(cuoi if "xong" in cuoi or "loi" in cuoi else {"loi": "phần xuất hồ sơ dừng giữa chừng"})
        threading.Thread(target=_doc, daemon=True).start()
        self._rt_theo_ho_so(q)
        return True

    def _rt_theo_ho_so(self, q: "queue.Queue[dict]") -> None:
        import os

        while True:
            try:
                d = q.get_nowait()
            except queue.Empty:
                self._hen("rt_ho_so", 200, lambda: self._rt_theo_ho_so(q))
                return
            if "buoc" in d:
                self.var_rt_lan_chay.set("Xuất hồ sơ: " + d["buoc"])
                continue
            self._rt_ho_so_ban = False
            self.btn_rt_ho_so.configure(text="Xuất hồ sơ", state="normal")
            if "loi" in d:
                self.var_rt_lan_chay.set("Chưa xuất được hồ sơ.")
                self._show_error("Chưa xuất được hồ sơ", RuntimeError(d["loi"]))
                return
            self.var_rt_lan_chay.set(f"Đã xuất hồ sơ ({d['mb']:g} MB): {d['xong']}. Gửi cả thư mục, người nhận mở BAO_CAO.html.")
            if hasattr(os, "startfile"):
                try:
                    os.startfile(d["xong"])
                except OSError:
                    pass
            return

    def _rt_dong_do_thi(self) -> None:
        tt, self._rt_do_thi = self._rt_do_thi, None
        if tt is not None and tt.poll() is None:
            tt.terminate()

    # ================================================================ đèn trạng thái (gọi mỗi 0,3 s)
    def _rt_cap_nhat_den(self) -> None:
        b = self.bang_stm32 if self._bang_stm32_dang_mo() else None
        noi = b is not None and b.dang_ket_noi()
        chay = b is not None and b.dang_chay()
        k = getattr(b, "kenh", None) if b is not None else None
        ma_fw = getattr(k, "ma_fw", None) if k is not None else None
        anh = (self._nap_bo_mach or {}).get("anh") or {}
        fw_ok = anh.get("trung") or (ma_fw is not None and ma_fw == self._ma_tool)
        fw_sai = self._nap_xong_lan_cuoi == "loi" or (ma_fw is not None and ma_fw != self._ma_tool)
        n_diem = b.so_diem() if b is not None else 0               # C54: trước đây đọc biến của bảng cũ, giao diện gọn luôn ra 0 nên nút chạy bị khóa
        mau = [
            DO if fw_sai else XANH if fw_ok else VANG if self._nap_ban else XAM,
            XANH if noi else VANG if b is not None else XAM,
            XANH if n_diem else VANG if self.quy_dao is not None else XAM,
            VANG if chay else XANH if len(self._rt_kq) == 3 else XAM,
            XANH if len(self._rt_kq) >= 2 and "0" in self._rt_kq else XAM,
        ]
        for d, c in zip(self._rt_den, mau):
            if str(d.cget("fg")) != c:
                d.configure(fg=c)
        for o in (self.tab_ghep, self.tab_dieu_khien, self.tab_lqr, self.tab_thuc_nghiem):   # C42: tính toán nặng làm khựng luồng COM
            tt = "disabled" if chay else "normal"
            if str(self.notebook.tab(o, "state")) != tt:
                self.notebook.tab(o, state=tt)
        qd = self.quy_dao
        if qd is not None:
            t = f"'{qd.meta.get('chuoi', '')}', cỡ {float(qd.meta.get('co_chu_mm') or 0):g} mm. " + (
                f"Đã đưa vào ({n_diem} điểm), chạy bằng {b.lich_dang_dung}." if n_diem and self._qd_da_dua is qd else
                "Chưa đưa được vào giao diện: sang Tab 1 bấm tạo lại chữ rồi quay lại đây.")
            if self.var_rt_qd.get() != t:
                self.var_rt_qd.set(t)
        chay_duoc = "normal" if (noi and b.stm32_tra_loi() and n_diem and not chay and k is not None and not self._nap_hong) else "disabled"
        for m in (0, 1, 3):
            w = getattr(self, f"btn_rt_chay_{m}")
            if str(w.cget("state")) != chay_duoc:
                w.configure(state=chay_duoc)
        viec = ("lần nạp vừa rồi HỎNG, chip chưa có chương trình đúng. Đừng bật ON; mở 'Nạp firmware, chi tiết' và nạp lại." if self._nap_hong else
                b.viec_tiep_theo() if b is not None else "chưa mở được giao diện điều khiển, xem trang chi tiết.") or (
            "" if n_diem else "sang Tab 1 'Ghép chữ' tạo chữ rồi quay lại đây, chữ tự vào giao diện.")
        if viec and not chay:
            t = "Bước tiếp: " + viec
            if self.var_rt_lan_chay.get() != t:
                self.var_rt_lan_chay.set(t)
        elif self.var_rt_lan_chay.get().startswith(("Chưa chạy được", "Bước tiếp:")):
            self.var_rt_lan_chay.set("Sẵn sàng. Chạy KHÔNG bù trước để lấy mốc.")
        ten = {0: "KHÔNG bù", 1: "LQR", 3: "LQG"}.get(self._rt_mode_da_gui, "chưa gửi chế độ") if noi else ""
        t = f"Robot thật: {'ĐANG CHẠY' if chay else 'đã kết nối'} ({ten})" if noi else "Robot thật: chưa kết nối"
        if self.var_banner_mode.get() != t:
            self.var_banner_mode.set(t)
        self._nap_cap_nhat_nut()
