"""Tool robot viết chữ: tab Ghép chữ, tab Điều khiển robot và tab Điều khiển LQR.

Đặc điểm bắt buộc:
- Không đọc/ghi Excel trong luồng ghép chữ -> kiểm tra khả thi -> đóng gói PVT Q46 / MOVE (chỉ xuất Excel khi người dùng bấm 'Xuất Excel...').
- Xử lý ảnh mặc định: V42.5 (đạt C6 34/34).
- Nguồn động học mặc định: DATN v461 (DH a2=330, d1=134, d4=373, d6=258 mm; q2 in [30, 130]°; 4000 xung/vòng; PVT Q46 + MOVE an toàn; QUEUE_CAP=64; giữ tùy chọn datn_v1 cũ để đối chiếu).
- Giới hạn v/s, v/s² và trần an toàn theo động cơ NEMA23 45V từng khớp của nguon_v461 (4,5..13,9 vòng/s; 4..30 vòng/s²).
- Tab Ghép chữ chỉ ghép và xem chữ. Tab Điều khiển robot tự lập lịch, kiểm và chạy, lấy v/s, v/s², Lót đế ở khung THÔNG SỐ của chính tab đó.
- K (LQR), L (Kalman) chỉnh ở cửa sổ K, L (tich_hop/e_robot_that/cua_so_kl.py), đúng bộ đang nằm trong mã STM32.
- KHÔNG dùng IMU, chỉ dùng encoder ở động cơ.
"""
from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

import sys

sys.dont_write_bytecode = True

import math
import time
from pathlib import Path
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

from tich_hop.e_robot_that.du_lieu_robot import DO_MOI_MRAD
from tich_hop.b_lap_lich.dieu_khien import (
    DEFAULT_SPACING_MM,
    KeHoachChay,
    chuyen_sang_huong_doc,
    kiem_tra_quy_dao,
    tao_quy_dao_kem_hien_thi,
)
from tich_hop.a_ghep_chu.chu_hoan_thien import dau_file
from tich_hop.a_ghep_chu.ghep_chu import lay_phien_ban_xla_mac_dinh
from tich_hop.dung_chung.nguon_dong_hoc import NGUON_DATN_MAC_DINH, chuan_hoa_nguon_datn, dat_dau_but, dau_but_mm, lay_thong_so_nguon
from tich_hop.dung_chung.quy_dao import QuyDao
from tich_hop.e_robot_that.tab_robot_that import TabRobotThat
NGUONG_MAT_MOC_BUOC = 300   # C41: robot đứng yên mà encoder lệch lệnh quá mức này là STM32 còn giữ mốc cũ
CHE_DO_RT = {0: "KHÔNG", 1: "LQR", 3: "LQG cũ", 4: "LQG"}  # chế độ trên STM32; 3 là LQG trước 26/12, chỉ còn để đọc dữ liệu cũ
from tich_hop.a_ghep_chu.ti_le_chu_viet import doc_cau_hinh_ti_le_chu_viet, phan_tich_ky_tu_viet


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
    """Cửa sổ chính, ba tab: Ghép chữ, Điều khiển robot và Điều khiển LQR."""

    NGUON_V461_LABEL = "DATN v461 mới nhất (d6=258, 4000 ppr — mặc định)"
    NGUON_DATN_V1_LABEL = "DATN_v1 cũ (d6=136, 400 ppr — đối chiếu)"
    D6_LECH_MAX_MM = 60.0      # tự chọn: chặn gõ nhầm d6 (ví dụ 24,95), vì d6 quá ngắn thì cổ tay hạ sát mặt giấy
    XLA_V425_LABEL = "V42.5 (mặc định — C6 34/34)"
    XLA_V424_LABEL = "V42.4 (gốc — đối chiếu)"

    def __init__(self, root: Optional[tk.Tk] = None, *, raise_errors: bool = False) -> None:
        self.root = root or tk.Tk()
        self._raise_errors: bool = bool(raise_errors)
        self.root.title("Robot viết chữ: ghép chữ, điều khiển robot. Bản C116, 31/12/2026: LQG 6 khớp, viết 5–8 giây")
        self.root.geometry("1420x900")
        self.root.minsize(1180, 760)

        self.quy_dao: Optional[QuyDao] = None
        self.hien_thi: Optional[Dict[str, Any]] = None
        self.ke_hoach: Optional[KeHoachChay] = None

        self._tooltips: List[_ToolTip] = []
        self._input_entries: Dict[str, ttk.Entry] = {}
        self.input_errors: Dict[str, str] = {}
        self._adv_expanded: bool = False
        self._help_win: Optional[tk.Toplevel] = None
        self._auto_confirm_for_capture: bool = False
        self._last_excel_export: Optional[Dict[str, Any]] = None

        self._init_vars()
        self._build_ui()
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
        self.var_excel_theo_lap_lich = tk.BooleanVar(value=True)
        # 20/12: Excel = chuoi tu the dau but theo thoi gian thuc 10 ms (thay du lieu cu), mac dinh BAT
        self.var_excel_thoi_gian_thuc = tk.BooleanVar(value=True)
        self.var_view_frame = tk.StringVar(value="reading")
        self.var_ket_luan = tk.StringVar(
            value="Nhập chữ rồi bấm Tạo & xem. Lập lịch, kiểm và chạy robot: tab Điều khiển robot."
        )

        self._tu_tinh: Optional[List[Any]] = None               # [giá trị các ô, lúc thấy lần đầu, đã thử chưa] của lần tự tính lại
        self._d6_da_tao = 258.0                                 # đầu bút d6 (mm) lúc tạo quỹ đạo gần nhất
        self._o_da_tao: Optional[Tuple[str, ...]] = None        # các ô nhập lúc tạo quỹ đạo gần nhất, để biết quỹ đạo đang giữ có còn đúng với ô nhập không
        self._o_da_lap: Optional[Tuple[str, ...]] = None        # như trên, cho lịch chạy
        self._o_da_dua: Optional[Tuple[str, ...]] = None        # như trên, cho lịch đang nằm trong bảng ở tab Điều khiển robot
        self._dang_dua = False

        # Thanh trạng thái trên cùng
        self.var_banner_qd = tk.StringVar(value="Quỹ đạo: Chưa tạo")
        self.var_banner_kh = tk.StringVar(value="Khả thi: Chưa kiểm")
        self.var_banner_mode = tk.StringVar(value="Robot thật: chưa kết nối")

    def _build_menubar(self) -> None:
        menubar = tk.Menu(self.root)
        menu_help = tk.Menu(menubar, tearoff=0)
        menu_help.add_command(label="Hướng dẫn nhanh", command=self.on_mo_huong_dan_nhanh)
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
        self.lbl_banner_kh: Optional[ttk.Label] = None
        lbl_rt = ttk.Label(banner, textvariable=self.var_banner_mode, relief=tk.GROOVE, padding=(8, 3))
        lbl_rt.pack(side=tk.RIGHT, padx=4)                 # chiếm chỗ trước để không bị cắt chữ
        for var in (self.var_banner_qd, self.var_banner_kh):
            lbl = ttk.Label(banner, textvariable=var, relief=tk.GROOVE, padding=(8, 3))
            lbl.pack(side=tk.LEFT, padx=4, fill=tk.X, expand=True)
            if var is self.var_banner_kh:
                self.lbl_banner_kh = lbl
        self._add_tooltip(self.lbl_banner_kh, "Lịch chạy gần nhất và kết quả kiểm: tầm với, giới hạn khớp, tốc độ, gia tốc, số đoạn gửi STM32.")

        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 8))

        self.tab_ghep = ttk.Frame(self.notebook, padding=6)
        self.tab_bang_stm32 = ttk.Frame(self.notebook, padding=8)
        self.tab_lqr = ttk.Frame(self.notebook)

        self.notebook.add(self.tab_ghep, text="1. Ghép chữ")
        self.notebook.add(self.tab_bang_stm32, text="2. Điều khiển robot")
        self.notebook.add(self.tab_lqr, text="3. Điều khiển LQR")

        self._build_tab_ghep_chu()
        self._build_tab_bang_stm32()
        from tich_hop.e_robot_that.giao_dien_lqr import TrangLQR

        self.trang_lqr = TrangLQR(self, self.tab_lqr)

    # ------------------------------------------------------------------
    # Tab Điều khiển robot (màn hình ở tich_hop/e_robot_that/tab_robot_that.py; phần gửi lệnh/ghi dữ liệu ở đây)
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
                raise RuntimeError("Chưa mở được giao diện điều khiển: bấm lại vào tab Điều khiển robot.")
            if k is None:
                raise RuntimeError("Bảng đang KHÓA COM (không phải realtime.py v461) — không gửi lệnh xuống robot được.")
            if not b.dang_ket_noi():
                raise RuntimeError("Robot chưa kết nối: chọn cổng COM rồi bấm KẾT NỐI.")
        return k

    def on_rt_chay(self, mode: Optional[int] = None) -> bool:
        """Gửi chế độ đang chọn (0 Chạy thường, 4 Chạy LQG) rồi chạy quỹ đạo THẬT bằng nút chạy của bảng."""
        try:
            if mode is not None:
                self.var_rt_cd.set(4 if int(mode) else 0)
            mode = int(self.var_rt_cd.get())
            if self._nap_ban:
                raise RuntimeError("Đang nạp firmware: đợi xong rồi mới chạy.")
            self._rt_kenh()
            b = self.bang_stm32
            if b.dang_chay():
                raise RuntimeError("Robot đang chạy: đợi xong hoặc bấm STOP rồi mới chạy lần mới.")
            if not b.so_diem():
                raise RuntimeError("Chưa có quỹ đạo: tạo chữ ở tab Ghép chữ rồi quay lại tab Điều khiển robot.")
            if self._rt_tinh_lai_neu_doi() is False:
                self.var_rt_lan_chay.set("Chưa chạy: " + ("ô nhập ở tab Ghép chữ chưa đúng. " + " ".join(self.input_errors.values()) if self.input_errors else "chữ hoặc thông số vừa đổi chưa đạt kiểm tra."))
                return False
            if getattr(b, "excel_da_doi", lambda: False)() and b.app.compute_trajectory() is False:      # file tự NHẬP: đổi v/s, v/s² mà quên TÍNH thì tính lại, không chạy lịch cũ
                self.var_rt_lan_chay.set("Chưa chạy: thông số vừa đổi, tính lại không được. " + str(b.ghi_chu_cuoi() or "Xem nhật ký của bảng.")); return False
            # Chữ của tool luôn chạy lịch êm (log 28/12 13:57, chữ "d", lịch bảng tự tính: khớp 3 gia tốc tới 47 vòng/s², trần an toàn 30, lịch êm chỉ 15).
            # Lịch êm bị mất vì lý do gì thì tự đưa lại chữ, tính lại; không hỏi, và không bao giờ chạy lịch khác thay vào.
            rieng = lambda: str(getattr(b, "lich_dang_dung", "")) if getattr(b, "gon", False) and str(getattr(b, "lich_dang_dung", "")).startswith("bảng tự tính: ") else ""
            if getattr(b, "gon", False) and b.giu_chu_cua_tool():
                b.tat_o_mat_lich_em()
            if rieng() and not b.dung_lich_em():
                self._o_da_dua = None
                if self.on_dua_quy_dao_sang_bang() is None:
                    self.var_rt_lan_chay.set("Chưa chạy: chưa lập được lịch êm cho chữ này."); return False
                if rieng():
                    raise RuntimeError("Chưa lập được lịch êm: " + rieng().partition(": ")[2] + ".")
            if not self._rt_chon_lich(mode):                  # LQG chạy lịch đã cộng phần bù, chạy thường thì lịch gốc
                return False
        except Exception as exc:
            self._show_error("Chưa chạy được", exc)
            return False
        ap = 0 if mode == 0 else 1
        self.var_rt_mode.set(mode)
        self.var_rt_apply.set(bool(ap))
        r = self.on_rt_gui_che_do(mode=mode, ap=ap)
        if r is None:
            self.var_rt_lan_chay.set("Chưa chạy: bạn chưa xác nhận Chạy LQG." if mode == 4 and not self._rt_da_hoi else "Chưa chạy: STM32 chưa nhận chế độ.")
            return False
        try:
            self._rt_dang_goi = True                           # nút CHẠY QĐ của bảng cũng đi vào hàm này: đánh dấu để không gọi vòng
            if not b.chay_quy_dao():
                raise RuntimeError(b.ghi_chu_cuoi() or "Bảng chưa cho chạy, xem nhật ký của bảng.")
        except Exception as exc:
            self._show_error("Lỗi lệnh chạy quỹ đạo của bảng", exc)
            return False
        finally:
            self._rt_dang_goi = False
        ten = {0: "Chạy thường, không bù", 4: "Chạy LQG, có bù"}[mode]
        self.var_rt_lan_chay.set(f"Đang chạy: {ten}. Xem ô THÔNG BÁO nếu robot không chạy (phanh/kích hoạt/gốc).")
        return True

    def _rt_chon_lich(self, mode: int) -> bool:
        """C79: đưa đúng lịch vào bảng trước khi chạy. False = chưa chạy (đang tính phần bù)."""
        b = self.bang_stm32
        if mode != 4:
            if getattr(b, "dang_bu_san", lambda: False)():
                b.doi_lich(self._bs_goc)
            return True
        from tich_hop.b_lap_lich import bu_san as bs
        excel = self._rt_la_excel()
        if excel:                                             # file tự NHẬP: u tính lúc bảng lập lịch
            from tich_hop.e_robot_that.noi_u_excel import san_sang_excel
            ly = san_sang_excel(b)
            if ly:
                raise RuntimeError("Chưa chạy LQG được: " + ly)
        st = self._rt_kenh().doc_trang_thai() or {}
        if not st.get("co_c83"):
            raise RuntimeError("Firmware trên STM32 chưa có LQG mới. Bấm 'Nạp firmware, chi tiết' rồi nạp bản mới nhất.")
        if excel:
            return True
        if self._bs_ban:
            raise RuntimeError("Đang tính phần bù cho cả bài, đợi vài giây rồi bấm lại.")
        if self._bs_kh is None or self._bs_goc is not self._kh_da_dua:
            ly = bs.dung_duoc(self._kh_da_dua) or ("" if self._qd_da_dua is self.quy_dao else "chữ này chưa đưa vào giao diện điều khiển")
            if ly:
                raise RuntimeError("Chưa chạy LQG được: " + ly + ".")
            self._bs_kh = None
            self._rt_tinh_bu_san()
            return False
        if not b.dang_bu_san():
            b.doi_lich(self._bs_kh)
        ly = bs.kiem_truoc_khi_gui(self._bs_kh, bs.CHE_DO_LQG)      # cổng cuối: lịch, tên gọi, chế độ và khung gửi phải khớp nhau
        if ly:
            raise RuntimeError("Chưa chạy LQG được: " + ly + ".")
        return True

    def _rt_khop_lich_voi_che_do(self) -> bool:
        """Nút CHẠY QĐ của bảng chạy theo chế độ đang chọn, bảng gọi vào đây trước khi chạy. Lịch phải đi đúng cặp với chế độ trên STM32: LQG có phần bù, còn lại là lịch gốc.
        Lệch nhau thì đổi lịch cho khớp (nếu không sẽ bù hai lần hoặc thiếu phần LQR); chưa đổi được thì không chạy."""
        if not self._rt_dang_goi:
            self.on_rt_chay()
            return False                                      # đã chạy (hoặc đã báo lý do) trong on_rt_chay, bảng không chạy thêm lần nữa
        if self._tay_tra is not None:                         # vừa chạy tay có bù xong: trả STM32 về chế độ cũ trước khi chạy quỹ đạo
            from tich_hop.e_robot_that.chay_tay_co_bu import tra_che_do
            tra_che_do(self)
        m = int(self._rt_mode_da_gui or 0) if self._rt_ap_da_gui else 0
        if self._rt_la_excel():                               # on_rt_chay vừa kiểm u; lúc này bảng đang giữ bản đã cộng u nên không kiểm lại được
            return True
        if self.bang_stm32.dang_bu_san() == (m == 4):
            return True
        try:
            return self._rt_chon_lich(m)
        except Exception as exc:
            self._show_error("Chưa chạy được", exc)
            return False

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
            self.var_rt_lan_chay.set("Đã gửi góc cũ xuống STM32. Xem ô THÔNG BÁO báo đã đặt gốc rồi mới chạy.")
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
            if mode != 4:                                        # không để KHÔNG/LQR chạy cùng lịch đã cộng phần LQR của LQG (bù hai lần)
                self._rt_chon_lich(mode)
            ap = int(bool(self.var_rt_apply.get())) if ap is None else int(ap)
            if mode == 4 and ap and (self._rt_la_excel() or not getattr(self.bang_stm32, "dang_bu_san", lambda: False)()) and not self._rt_chon_lich(mode):      # gửi tay ở mục Nâng cao: quỹ đạo cũng phải có phần LQR
                raise RuntimeError("Chưa gửi: đang tính phần bù cho cả bài, đợi vài giây rồi bấm lại.")
            anh_b = bool((k.trang_thai_96 or {}).get("image_b"))
            if ap:
                st = k.doc_trang_thai()
                anh_b = bool((st or {}).get("image_b"))
                if not anh_b:
                    raise RuntimeError("STM32 đang chạy firmware cũ, không chạy LQG được. Bấm NẠP LQR/LQG.")
                from tich_hop.e_robot_that.chay_tay_co_bu import xac_nhan_lqg
                if not xac_nhan_lqg(self):
                    return None
            r = k.gui_che_do(mode, ap, cho_phep_ap_dung=anh_b)
            if r["kq"] != "ack":
                ly = {2: "sai tham số", 3: "firmware cũ không cho vòng kín", 4: "robot đang bận/chạy"}.get(int(r["ly_do"] or 0), str(r["ly_do"]))
                raise RuntimeError(f"STM32 không nhận chế độ: {r['kq']} ({ly}).")
            self._rt_mode_da_gui, self._rt_ap_da_gui = mode, ap
            self._tay_tra = None                               # bạn vừa chọn chế độ khác: không trả về chế độ trước lúc chạy tay nữa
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

    def _rt_nhan_che_do(self) -> str:
        m = self._rt_mode_da_gui
        return {0: "KHONG", 1: "LQR", 3: "LQG_CU", 4: "LQG"}.get(m, "chua_gui") if m is not None else "chua_gui"

    def _rt_chay_tay(self) -> bool:
        f = getattr(self.bang_stm32, "dang_chay_tay", None) if self._bang_stm32_dang_mo() else None
        return bool(f()) if callable(f) else False

    def _rt_meta(self) -> Dict[str, Any]:
        excel = self._rt_la_excel()
        qd = None if excel else getattr(self, "quy_dao", None)      # file tự NHẬP: không ghi tên và đường gốc của chữ ở tab Ghép chữ vào log
        tay = self._rt_chay_tay()
        m = {"chuoi": ("" if tay or qd is None else qd.meta.get("chuoi", "")), "che_do": self._rt_mode_da_gui,
             "kieu": "chay_tay" if tay else "quy_dao"}
        m["d6_mm"] = float(getattr(self.bang_stm32, "d6_dang_dung", lambda: 258.0)())      # chiều dài bút của lần chạy này, để tính rung đầu bút từ log cho đúng
        if excel and not tay:
            m["lich"] = "bảng tự tính, file tự nhập"
        if not tay and qd is not None:                        # C55: đủ để dựng lại đúng quỹ đạo đã chạy khi phân tích sau này
            from tich_hop.b_lap_lich.duong_lien_mach import tuy_chon as _tc

            m.update(co_chu_mm=qd.meta.get("co_chu_mm"), lich=getattr(self.bang_stm32, "lich_dang_dung", ""), che_do_lap_lich=self._selected_plan_mode_code())
            if getattr(self.bang_stm32, "dang_bu_san", lambda: False)() and self._bs_kh is not None:      # C79: góc mong muốn trong log này đã kèm phần bù
                m["bu_san"] = self._bs_kh.info["bu_san"]
            tg = (getattr(getattr(self, "_kh_da_dua", None), "info", None) or {}).get("thoi_gian_chu")      # lịch tự chọn tốc độ: ghi tốc độ đã chọn và thời gian mỗi chữ
            m["v_viet_mm_s"] = round(float(tg["v_viet_mm_s"] if tg else _tc()["v_viet_mm_s"]), 1)
            if tg:
                m["thoi_gian_chu"] = {k: tg[k] for k in ("u", "so_chu", "viet_moi_chu_s", "tong_s", "dat")}
            that = ((getattr(getattr(self, "_kh_da_dua", None), "info", None) or {}).get("loc_quy_dao") or {}).get("v_viet_mm_s")
            if that:
                m["v_viet_that_mm_s"] = round(float(that), 1)          # tốc độ bút trung bình của lịch; số trên là mức đặt cho đoạn thẳng
            if self._rt_mode_da_gui == 4:
                from tich_hop.d_lqr_lqg.lqg_phan_lech import KHOA_BO, doc_h
                from tich_hop.e_robot_that.nap_firmware import nguon_da_doi
                try:
                    bo = doc_h(); m["bo_kl_chua_nap"] = nguon_da_doi(); m["bo_kl"] = {k: list(bo[k]) for k in (*KHOA_BO, "gon")}      # K, L trong mã STM32 của tool lúc chạy; cửa sổ K, L kiểm lại với xung bù robot báo về
                except ValueError as exc:
                    m["bo_kl_loi"] = str(exc)
            goc = getattr(getattr(self, "_kh_da_dua", None), "points_goc", None)
            if goc is not None and m["lich"] == "lịch của tool":       # C79: đường chữ gốc, để sau này so encoder với đường này; so với lệnh thì lần LQG không cùng nghĩa với các lần khác
                g = np.asarray(goc, float); m["duong_goc"] = {"nut_ms": round(float(np.median(np.diff(g[:, 0]))) * 1000, 3), "goc_do_x1e5": np.rint(g[:, 1:7] * 1e5).astype(int).tolist()}
                if "bu_san" in m:
                    from tich_hop.b_lap_lich.bu_san import bu_tay
                    goc = g[:, 1:7].copy(); goc[:, 0] += bu_tay(g[:, 0] - g[0, 0], g[:, 1:7], float(m["bu_san"].get("tay_lac", 0.0)))      # chỗ động cơ khớp 1 phải tới đã kể cánh tay lắc: các phép đo rung và lệch so với đường này
                    m["duong_goc"]["goc_do_x1e5"] = np.rint(goc * 1e5).astype(int).tolist()
                    m["duong_goc"]["phan_bu_do_x1e5"] = (np.rint(np.asarray(self._bs_kh.points_goc, float)[:, 1:7] * 1e5).astype(int) - np.rint(goc * 1e5).astype(int)).tolist()
            L = getattr(self.bang_stm32, "_lich_tool", None)
            if L and L.get("lot_de"):
                m["lot_de_mm"] = L["lot_de"]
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
            self._rt_mode_da_gui, self._rt_ap_da_gui = 0, 0
            self.var_rt_info.set("Đã nối STM32. Mỗi lần robot chạy, tool tự ghi và mở được đồ thị rung.")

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
            self.var_rt_info.set("Mốc encoder chưa đúng (vừa SÉT GỐC?). Bấm chạy thì tool tự lấy mốc mới.")
            return
        k.gui_che_do(int(d.get("mode", 0)), 0)

    def _rt_xong_mot_lan(self, p: Path) -> None:
        """C42: phân tích + vẽ ở tiến trình riêng, kết quả về qua _rt_nhan_tien_trinh (không làm khựng luồng COM)."""
        self._rt_logs.append(p)
        self.var_rt_info.set(f"Đã ghi {p.name}, đang phân tích…")
        self._rt_mo_tien_trinh(p, ve=False, lay_kq=True)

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
            elif 4 in (r.get("che_do") or []):               # robot tự báo số hiệu bộ LQG đang chạy: biết chắc là bản mới hay cũ
                from tich_hop.e_robot_that.du_lieu_robot import SO_HIEU_LQG, TEN_BAN_LQG

                sh = r.get("so_hieu_lqg")
                self.var_rt_info.set((f"✓ Robot chạy LQG bản {TEN_BAN_LQG[sh]}. " if sh == SO_HIEU_LQG else
                                      f"⚠ ROBOT VẪN CHẠY LQG CŨ ({TEN_BAN_LQG.get(sh, 'trước C105')}): mở 'Nạp firmware, chi tiết' rồi bấm NẠP. ") + self.var_rt_info.get())

    def _rt_tu_tinh_lai(self) -> None:
        """Đổi ô nào của bảng (v/s, v/s², d6, Lót đế, Vi bước; với file Excel thêm d, T(s), tùy chọn nâng cao) thì tự tính lại, không đợi bấm TÍNH.
        Đang gõ thì đợi 2 giây không đổi nữa; mỗi giá trị chỉ thử một lần, nên số sai không báo lỗi lặp đi lặp lại."""
        b = self.bang_stm32 if self._bang_stm32_dang_mo() else None
        if b is None or not getattr(b, "gon", False) or b.dang_chay() or self._dang_dua or self._nap_ban or self.notebook.select() != str(self.tab_bang_stm32):
            self._tu_tinh = None; return
        o, chu = None, b.giu_chu_cua_tool() and self._qd_da_dua is self.quy_dao
        if chu:
            b.tat_o_mat_lich_em(dang_go=b.dang_go())
            if self._o_da_dua != self._o_lich():
                try:
                    b.gioi_han_truc(); o = self._o_lich()
                except ValueError:                              # ô v/s, v/s² còn trống hoặc sai
                    o = None
        elif b.excel_da_doi():
            o = b._o_tinh()
        if o is None:
            self._tu_tinh = None; return
        now = time.monotonic()
        if self._tu_tinh is None or self._tu_tinh[0] != o:
            self._tu_tinh = [o, now, False]; return
        if self._tu_tinh[2] or now - self._tu_tinh[1] < (2.0 if b.dang_go() else 0.5):
            return
        self._tu_tinh[2] = True
        if chu:
            self.on_dua_quy_dao_sang_bang()
        else:
            b.app.compute_trajectory()

    def _rt_tick(self) -> None:
        try:
            self._rt_cap_nhat_den()
        except Exception:
            pass
        try:
            self._rt_tu_tinh_lai()
        except Exception as exc:
            self._nhat_ky(f"{time.strftime('%H:%M:%S')} Chưa tự tính lại được: {exc}")
        try:
            self._rt_nhan_bu_san()
            self._rt_nhan_so_sanh()
        except Exception:
            pass
        try:
            self._rt_nhan_tien_trinh()
        except Exception:
            pass
        try:
            from tich_hop.e_robot_that.chay_tay_co_bu import nhip
            nhip(self)
        except Exception as exc:
            print(f"[chạy tay có bù] {exc}")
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
                        self.var_rt_lan_chay.set(f"{CHE_DO_RT.get(int(d['mode']), '')} ĐÃ TỰ NGẮT BÙ ở lần chạy trước. "
                                                 "Kiểm encoder và SÉT GỐC lại rồi mới chạy tiếp.")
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
                self._rt_da_hoi = False                        # nối lại COM thì hỏi lại trước lần chạy LQG đầu tiên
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
            if self._rt_co_lqg(paths):                     # quỹ đạo của LQG đã kèm phần LQR: phải dựng lại chuyển động đầu bút rồi mới so được
                self._rt_so_sanh_dau_but(paths)
                return None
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
        cot = [("cd", "Chế độ", 90), ("goc", "Rung góc J1–J5 (độ)", 140), ("g", "Giảm so với chạy thường", 150), ("k", "Khoảng tin cậy 95 %", 140)] \
            + ([("db", "Quy ra đầu bút (µm)", 135), ("gdb", "Đầu bút giảm", 100)] if db else []) \
            + [(f"j{j}", f"J{j + 1} (độ)", 75) for j in range(5)] + [("m", "Mẫu thiếu", 75), ("h", "Hệ số", 80), ("f", "File", 240)]
        tr = ttk.Treeview(win, columns=[c[0] for c in cot], show="headings", height=min(6, len(rows)))
        for c, t, w in cot:
            tr.heading(c, text=t); tr.column(c, width=w, anchor=tk.CENTER)
        for r in rows:
            g, k, gd = r.get("giam_goc_%"), r.get("giam_goc_ktc"), r.get("giam_%")
            v = "encoder sai " + ",".join(f"K{j}" for j in r["khop_hong"]) if r.get("khop_hong") else "mốc" if r["che_do"] == [0] and k is None else "—" if g is None else f"{g:.1f} %"
            tr.insert("", tk.END, values=[r["ten_che_do"], f"{r['rung_enc_tong_mrad'] * DO_MOI_MRAD:.4f}", v,
                                          "—" if k is None else f"{k[0]:.0f} đến {k[1]:.0f} %", *([f"{r['rung_dau_but_um']:.1f}", "—" if gd is None or r["che_do"] == [0] else f"{gd:.1f} %"] if db else []),
                                          *[f"{x * DO_MOI_MRAD:.4f}" for x in r["rung_enc_mrad"][:5]], r["mat_mau"],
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
        ttk.Label(win, foreground="#475569", text="Mọi biểu đồ góc dùng đơn vị độ, đo ở encoder động cơ. Phần rung do tay đàn hồi sau hộp số thì encoder không thấy. "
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
        try:
            nguon = tim_realtime()
            self.bang_stm32 = BangStm32DayDu(self.root, nguon, on_dong=self._on_bang_stm32_dong,
                                             giu_hen_gio=lambda: self._hen_ma.values(), on_nap=self.on_nap, khung=self.khung_bang)
            if self.bang_stm32.la_gon():
                self.bang_stm32.khi_doi_lot_de = self.bang_stm32.khi_doi_d6 = self._rt_doi_lot_de
                self.bang_stm32.truoc_khi_tinh = self._rt_tinh_lai_neu_doi
                self.bang_stm32.truoc_khi_chay = self._rt_khop_lich_voi_che_do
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
        """Kiểm chữ, lập lịch theo thông số ở tab Điều khiển robot, kiểm lịch, rồi đưa vào bảng. Không đạt bước nào thì báo và không đưa."""
        if self._dang_dua:
            return None
        self._dang_dua = True
        try:
            self._bo_ban_cu()
            if self.quy_dao is None and self.on_tao_va_xem() is None:
                raise RuntimeError("Chưa có quỹ đạo: nhập chữ ở tab Ghép chữ và bấm tạo trước.")
            assert self.quy_dao is not None
            bang = self.on_mo_bang_stm32()
            if bang is None:
                return None
            loi = self._loi_cua_chu()
            if loi:
                raise RuntimeError(loi)
            spec_xl = self._spec_nguon_hien_tai()
            v_rps, a_rps2 = self._gioi_han_truc()
            # C54: gửi kèm lịch đã kiểm để robot chạy đúng lịch đó, không để bảng tự lập lịch lại
            kh, lot = None, 0.0
            if spec_xl.nguon == "v461":
                lot, d6 = bang.lot_de_mm(), bang.d6_mm()
                if abs(d6 - 258.0) > self.D6_LECH_MAX_MM:
                    raise RuntimeError(f"Đầu bút d6 = {d6:g} mm, khác bút 258 mm quá {self.D6_LECH_MAX_MM:g} mm, có thể gõ nhầm. Sửa lại ô Đầu bút d6 rồi nhấn Enter.")
                doi = dat_dau_but(d6)
                if doi or abs(self._d6_da_tao - d6) > 1e-9:          # góc khớp của chữ tính với chiều dài bút cũ: tạo và kiểm lại chữ
                    if self.on_tao_va_xem() is None or self.quy_dao is None:
                        self._o_da_dua = None; return None
                    if self._loi_cua_chu():
                        raise RuntimeError(f"Với đầu bút d6 = {d6:g} mm: {self._loi_cua_chu()}")
                    bang._ghi_bang(f"Đã tính lại chữ theo đầu bút d6 = {d6:g} mm.".replace(".", ",", 1) if d6 % 1 else f"Đã tính lại chữ theo đầu bút d6 = {d6:g} mm.")
                kh = self._lap_lich(self._quy_dao_theo_lot_de(lot))
                if not kh.ok:
                    raise RuntimeError("Lịch chạy không đạt kiểm tra: " + "; ".join(kh.issues[:3]))
                self.ke_hoach, self._o_da_lap = kh, self._o_lich()
                self._refresh_status_views()
            res = bang.dua_quy_dao(
                self.quy_dao,
                ke_hoach=kh,
                lot_de=lot,
                d6=dau_but_mm(),
                gioi_han=(v_rps, a_rps2),
                ten=str(self.quy_dao.meta.get("chuoi", "chuoi")),
                v_max_rps=v_rps,
                a_max_rps2=a_rps2,
                nguon_datn=spec_xl.nguon,
            )
            self.var_bang_trang_thai.set(
                f"Đã đưa '{self.quy_dao.meta.get('chuoi', '')}' vào giao diện điều khiển: {res['so_diem_bang']} điểm. Đang dùng {res.get('lich', 'lịch bảng tự tính')}."
            )
            self._qd_da_dua, self._o_da_dua = self.quy_dao, self._o_lich()
            if kh is not None:
                bang._ghi_bang(f"Đã kiểm lịch '{self.quy_dao.meta.get('chuoi', '')}': đạt tầm với, giới hạn khớp, tốc độ, gia tốc. "
                               f"Dài {kh.duration_s:.1f} s, {kh.n_segments} đoạn." + "".join(f" Lưu ý: {x}." for x in kh.warnings[:3]))
            self._rt_xoa_bu_san()
            self._kh_da_dua = kh
            self._rt_xoa_ket_qua()
            self._rt_tinh_san_lqr()                        # phần LQR của LQG tính ngay ở tiến trình riêng, lúc bấm chạy LQG thì đã xong
            return res
        except Exception as exc:
            self._o_da_dua = None                          # lần bấm chạy sau phải lập và kiểm lại
            self._tu_tinh = [self._o_lich(), 0.0, True]      # đã báo lỗi với đúng các số này rồi: không tự thử lại cho tới khi đổi số
            self._show_error("Lỗi đưa quỹ đạo vào giao diện điều khiển", exc)
            return None
        finally:
            self._dang_dua = False

    # ------------------------------------------------------------------
    # Tab Ghép chữ: chỉ ghép và xem; lập lịch, kiểm, chạy nằm ở tab Điều khiển robot
    # ------------------------------------------------------------------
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
            self.btn_toggle_adv.configure(text="▼ Chỗ đặt giấy, tùy chọn Excel")
        else:
            self.frm_adv_body.pack_forget()
            self.btn_toggle_adv.configure(text="▶ Chỗ đặt giấy, tùy chọn Excel")

    def _build_tab_ghep_chu(self) -> None:
        body = ttk.Frame(self.tab_ghep)
        body.pack(fill=tk.BOTH, expand=True)

        left = ttk.Frame(body, width=385)
        left.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))

        grp_in = ttk.LabelFrame(left, text="Chữ cần viết (tỉ lệ theo QĐ 31/2002)", padding=6)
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

        # Tab này chỉ ghép và xem chữ. Lập lịch, kiểm và chạy: tab Điều khiển robot.
        grp_btn = ttk.Frame(left)
        grp_btn.pack(fill=tk.X, pady=(0, 5))
        self.btn_tao_va_xem = ttk.Button(grp_btn, text="Tạo & xem", style="Primary.TButton", command=self.on_tao_va_xem)
        self.btn_tao_va_xem.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        self._add_tooltip(self.btn_tao_va_xem, "Ghép chữ và vẽ đường bút, góc bút.")
        self.btn_sang_robot = ttk.Button(grp_btn, text="Sang điều khiển robot →", command=self.on_sang_robot_that)
        self.btn_sang_robot.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        self._add_tooltip(self.btn_sang_robot, "Mở tab Điều khiển robot. Ở đó chữ này tự được lập lịch, kiểm và đưa vào giao diện robot.")
        self.btn_xuat_excel = ttk.Button(grp_btn, text="Xuất Excel...", command=self.on_xuat_excel)
        self.btn_xuat_excel.pack(side=tk.LEFT)
        self._add_tooltip(
            self.btn_xuat_excel,
            "Xuất quỹ đạo chuỗi hiện tại (1 file .xlsx) hoặc cả bộ 34 ký tự theo cỡ chữ đang nhập (đúng mẫu QUY_DAO 7 cột). "
            "Mỗi file được đọc lại và kiểm roll/pitch/yaw = hướng đầu bút trước khi báo ĐẠT.",
        )
        grp_anh = ttk.Frame(left)
        grp_anh.pack(fill=tk.X, pady=(0, 5))
        self.btn_xu_ly_anh = ttk.Button(grp_anh, text="Xử lý ảnh từ video...", command=lambda: self._mo_xu_ly_anh("CHAY.cmd"))
        self.btn_xu_ly_anh.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        self._add_tooltip(self.btn_xu_ly_anh, "Mở 1_xu_ly_anh: chạy 12 bước từ video, xong gõ NAP để đưa chữ vào tool này. Nạp xong bấm Tạo & xem là thấy chữ mới, không phải mở lại tool.")
        self.btn_ket_qua_anh = ttk.Button(grp_anh, text="Kết quả 34 chữ", command=lambda: self._mo_xu_ly_anh("ket_qua"))
        self.btn_ket_qua_anh.pack(side=tk.LEFT)
        self._add_tooltip(self.btn_ket_qua_anh, "Mở thư mục kết quả xử lý ảnh: mỗi chữ có hình 12 bước, Excel và số đo.")
        self.lbl_ket_luan = tk.Label(left, textvariable=self.var_ket_luan, justify=tk.LEFT, anchor=tk.NW, background="#F3F4F6",
                                     foreground="#1F2937", padx=6, pady=5, wraplength=365, font=("TkDefaultFont", 9))
        self.lbl_ket_luan.pack(fill=tk.X, pady=(0, 5))

        # Khung Nâng cao (thu gọn mặc định)
        grp_adv = ttk.Frame(left)
        grp_adv.pack(fill=tk.X, pady=(0, 5))
        self.btn_toggle_adv = ttk.Button(grp_adv, text="▶ Chỗ đặt giấy, tùy chọn Excel", command=self.toggle_nang_cao)
        self.btn_toggle_adv.pack(fill=tk.X)
        self.frm_adv_body = ttk.LabelFrame(grp_adv, text="Bỏ trống ô nào thì ô đó lấy mặc định", padding=6)      # chưa pack: thu gọn sẵn
        for r, (key, text, var, tip) in enumerate((
            ("giay_x", "Tâm giấy X (mm):", self.var_giay_x, "Tọa độ X tâm giấy trên hệ robot. Trống = 400 mm. Hợp lệ: 150..650 mm."),
            ("giay_y", "Tâm giấy Y (mm):", self.var_giay_y, "Tọa độ Y tâm giấy trên hệ robot. Trống = 0 mm. Hợp lệ: -350..350 mm."),
            ("giay_z", "Mặt giấy Z (mm):", self.var_giay_z, "Độ cao mặt giấy. Trống = 0 mm. Đế robot kê cao thì dùng ô Lót đế ở tab Điều khiển robot. Hợp lệ: -150..250 mm."),
        )):
            lbl = ttk.Label(self.frm_adv_body, text=text)
            lbl.grid(row=r, column=0, sticky=tk.W, pady=1)
            ent = ttk.Entry(self.frm_adv_body, textvariable=var, width=16, style="Normal.TEntry")
            ent.grid(row=r, column=1, sticky=tk.EW, padx=(6, 0), pady=1)
            ent.bind("<KeyRelease>", lambda _e: self._on_input_changed())
            ent.bind("<FocusOut>", lambda _e: self._on_input_changed())
            self._input_entries[key] = ent
            self._add_tooltip(lbl, tip)
            self._add_tooltip(ent, tip)
        self.chk_excel_lap_lich = ttk.Checkbutton(self.frm_adv_body, text="Excel: cột t theo lịch robot chạy", variable=self.var_excel_theo_lap_lich)
        self.chk_excel_lap_lich.grid(row=3, column=0, columnspan=2, sticky=tk.W, pady=(4, 0))
        self._add_tooltip(self.chk_excel_lap_lich, "Bật: cột t là thời gian robot chạy thật theo lịch. Tắt: giữ thời gian gốc của chữ.")
        self.chk_excel_tgt = ttk.Checkbutton(self.frm_adv_body, text="Excel: mỗi dòng 10 ms, có thêm sheet KHOP", variable=self.var_excel_thoi_gian_thuc)
        self.chk_excel_tgt.grid(row=4, column=0, columnspan=2, sticky=tk.W, pady=(2, 0))
        self._add_tooltip(
            self.chk_excel_tgt,
            "Mỗi dòng 10 ms = FK v461 của khớp nội suy: x y z = ngòi bút, rx ry rz = roll/pitch/yaw khâu cuối. "
            "Kiểm IK→FK trùng tư thế, trục bút +Z6 hướng xuống, ấn bút ≤ 8 mm trước khi ghi.",
        )
        self.frm_adv_body.columnconfigure(1, weight=1)

        grp_info = ttk.LabelFrame(left, text="Thông tin chữ", padding=5)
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

        plot_box = ttk.LabelFrame(right, text="Đường bút và góc bút", padding=4)
        plot_box.pack(fill=tk.BOTH, expand=True)
        self.fig_ghep = Figure(figsize=(8.6, 6.2), dpi=96)
        gs = self.fig_ghep.add_gridspec(2, 3, height_ratios=[2.15, 1.0], hspace=0.38, wspace=0.28)
        self.ax_ghep_path = self.fig_ghep.add_subplot(gs[0, :])
        self.ax_ghep_roll = self.fig_ghep.add_subplot(gs[1, 0])
        self.ax_ghep_pitch = self.fig_ghep.add_subplot(gs[1, 1])
        self.ax_ghep_yaw = self.fig_ghep.add_subplot(gs[1, 2])
        self.ax_vung = self.fig_ghep.add_axes([0.835, 0.385, 0.155, 0.25])      # bản đồ nhỏ: khối chữ nằm đâu trong vùng viết
        self.ax_vung.set_axis_off()
        self.canvas_ghep = FigureCanvasTkAgg(self.fig_ghep, master=plot_box)
        self.canvas_ghep.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self._draw_ghep_chu_plot()

    def _on_input_changed(self) -> None:
        self.kiem_tra_dau_vao(cap_nhat_ket_luan=False)

    def kiem_tra_dau_vao(self, *, cap_nhat_ket_luan: bool = True) -> Tuple[bool, Dict[str, Any], List[str]]:
        """Kiểm toàn bộ ô nhập tab Ghép chữ; tô đỏ các ô sai và trả thông báo tiếng Việt thân thiện."""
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
        self.input_errors = dict(errors)
        for key, ent in self._input_entries.items():
            try:
                ent.configure(style="Invalid.TEntry" if key in errors else "Normal.TEntry")
            except tk.TclError:
                pass

        ok = len(errors) == 0
        if (not ok) and cap_nhat_ket_luan:
            reasons = " | ".join(errors.values())
            tips = " ".join(remedies[:2])
            self._set_ket_luan("fail", f"Ô nhập chưa đúng: {reasons}\nCách sửa: {tips}")
        return ok, vals, remedies

    def _draw_ghep_chu_plot(self) -> None:
        ax = self.ax_ghep_path
        ax_r, ax_p, ax_y = self.ax_ghep_roll, self.ax_ghep_pitch, self.ax_ghep_yaw
        for a in (ax, ax_r, ax_p, ax_y):
            a.clear()
            a.grid(True, linestyle=":", alpha=0.5)

        mode_view = self.var_view_frame.get()
        is_reading = mode_view == "reading"
        self._ve_vung()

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
        muc_in, lc_ink = None, None
        if ptd is not None and len(ptd) >= 2 and bt_ref is not None:
            p_ref = _tx(ptd[:, :3])
            on_seg = bt_ref[:-1] & bt_ref[1:]
            nt = ((self.quy_dao.meta or {}).get("do_dam_net") or {}).get("ngoi_that") or {}
            mi = nt.get("muc_xy")
            if mi is not None and len(mi) == len(ptd):         # vẽ chỗ MỰC in ra (chạy sau cán bút) và bề rộng nét theo số đo của bút thật
                muc_in = _tx(np.column_stack([np.asarray(mi, float), ptd[:, 2]]))
                width_ref = np.asarray(nt["muc_rong"], float)
            if np.any(on_seg):
                segs = np.stack([p_ref[:-1, :2][on_seg], p_ref[1:, :2][on_seg]], axis=1)
                if width_ref is not None and len(width_ref) == len(ptd):
                    w_seg = 0.5 * (width_ref[:-1][on_seg] + width_ref[1:][on_seg])
                    lw_ink = np.clip(w_seg * 1.4, 2.5, 16.0)
                    lc_ink = LineCollection(segs if muc_in is None else np.stack([muc_in[:-1, :2][on_seg], muc_in[1:, :2][on_seg]], axis=1), colors="#9FC5E8", linewidths=lw_ink, alpha=0.45 if muc_in is None else 1.0, zorder=1, capstyle="round")
                    ax.add_collection(lc_ink)
                lc_ref = LineCollection(segs, colors="#0B5394", linewidths=2.1, alpha=0.95, zorder=2)
                ax.add_collection(lc_ref)
                # Dummy line cho legend của LineCollection
                ax.plot([], [], color="#9FC5E8", linewidth=6.0, alpha=0.5, label="Bề rộng mực mô phỏng" if muc_in is None else "Mực dự kiến trên giấy")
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
        if muc_in is not None and lc_ink is not None:          # nét mực vẽ đúng bề rộng thật theo tỉ lệ của hình
            self.canvas_ghep.draw()
            a0, a1 = ax.transData.transform([(0.0, 0.0), (1.0, 0.0)]); lc_ink.set_linewidths(np.maximum(w_seg * abs(a1[0] - a0[0]) * 72.0 / self.fig_ghep.dpi, 0.5))
        self.canvas_ghep.draw()

    # ------------------------------------------------------------------
    # Hành động & làm mới trạng thái
    # ------------------------------------------------------------------
    def _ve_vung(self) -> None:
        """Nhìn từ trên xuống theo chiều đọc chữ, robot ở dưới: vành xanh là vùng viết, nét xanh đậm là chữ đang có."""
        from matplotlib.patches import Circle, Wedge
        from tich_hop.a_ghep_chu.vung_viet import R_NGOAI, R_TRONG

        a = self.ax_vung
        a.clear(); a.set_axis_off(); a.set_aspect("equal")
        a.add_patch(Wedge((0, 0), R_NGOAI, 0, 180, width=R_NGOAI - R_TRONG, facecolor="#DCFCE7", edgecolor="#16A34A", linewidth=1.0))
        a.add_patch(Circle((0, 0), 45, facecolor="#475569", edgecolor="none"))
        a.text(0, 60, "Robot", ha="center", va="bottom", fontsize=7, color="#334155")
        chu = f"Vùng viết: cách robot {R_TRONG:.0f}–{R_NGOAI:.0f} mm"
        if self.quy_dao is not None:
            vv = self._vung_robot(); p = self.quy_dao.xyz_mm; bx = np.asarray(self.quy_dao.but_xuong, bool)
            a.scatter(-p[bx, 1], p[bx, 0], s=0.6, color="#1D4ED8" if vv.get("dat", True) else "#DC2626")
            if vv:
                chu += f"\nChữ này: {vv['r_min_mm']:.0f}–{vv['r_max_mm']:.0f} mm" + ("" if vv["dat"] else ", NGOÀI VÙNG")
        a.text(0, -75, chu, ha="center", va="top", fontsize=6.6, color="#334155")
        a.set_xlim(-R_NGOAI - 20, R_NGOAI + 20); a.set_ylim(-250, R_NGOAI + 20)

    def _refresh_status_views(self) -> None:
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
                    f"Lịch chạy: KHÔNG VỪA {kg} (u_max={u_mx:.1f}mm, {nd} dòng — KHÔNG tự thu nhỏ)"
                )
                kh_color = "#B91C1C"
            elif cb_tv.get("vuot_tam_voi"):
                u_mx = float(cb_tv.get("u_max_vua_tam_voi_mm", 0.0) or 0.0)
                self.var_banner_kh.set(
                    f"Lịch chạy: VƯỢT TẦM VỚI (u_max={u_mx:.1f}mm — KHÔNG tự thu nhỏ)"
                )
                kh_color = "#B91C1C"
            else:
                self.var_banner_kh.set("Lịch chạy: tab Điều khiển robot tự lập và kiểm")
        else:
            kh = self.ke_hoach
            if cb_giay.get("vua_giay") is False:
                kg = cb_giay.get("kho_giay", "GIẤY")
                u_mx = float(cb_giay.get("u_max_mm", 0.0) or 0.0)
                nd = int(cb_giay.get("so_dong_de_xuat", 1) or 1)
                self.var_banner_kh.set(
                    f"Lịch chạy: KHÔNG VỪA {kg} (u_max={u_mx:.1f}mm, {nd} dòng) — KHÔNG ĐẠT"
                )
                kh_color = "#B91C1C"
            elif kh.info.get("vuot_timer4"):
                t4_lim = int(kh.info.get("max_segments_timer4", 29000))
                st = "ĐẠT" if kh.ok else "KHÔNG ĐẠT"
                seg_txt = f"{kh.n_segments}>{t4_lim}" if kh.n_segments > 0 else f">{t4_lim}"
                self.var_banner_kh.set(
                    f"Lịch chạy: {st} — VƯỢT {seg_txt} (chia chữ ra nhiều lần viết)"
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
                        f"Lịch chạy: {st} ({n_ph} phần, max {max_mv_p} {cmd_lbl}/phần | viết {kh.thoi_gian_viet_s:.1f}s / dự kiến {kh.duration_s:.1f}s{em_tag})"
                    )
                else:
                    self.var_banner_kh.set(
                        f"Lịch chạy: {st} ({kh.n_segments} {cmd_lbl} | viết {kh.thoi_gian_viet_s:.1f}s / dự kiến {kh.duration_s:.1f}s{em_tag})"
                    )
                kh_color = "#15803D" if kh.ok else "#B91C1C"
        if getattr(self, "lbl_banner_kh", None) is not None:
            self.lbl_banner_kh.configure(foreground=kh_color)

        # banner "Robot thật" do tab Điều khiển robot cập nhật (_rt_cap_nhat_den)

    def _update_ghep_info_box(self) -> None:
        entries: List[Tuple[str, bool]] = []
        if self.quy_dao is not None:
            qd = self.quy_dao
            ik_meta = qd.meta.get("ik") or {}
            ht = self.hien_thi or {}
            ptd_len = len(ht["processed_true_dense"]) if ht.get("processed_true_dense") is not None else len(qd)
            entries.append((f"Chuỗi: '{qd.meta.get('chuoi', '')}' | Cỡ chữ (1u): {qd.meta.get('co_chu_mm')} mm", False))
            vv = self._vung_robot(qd)
            if vv:
                entries.append((f"Vùng viết: {len(vv['dong'])} dòng ({' / '.join(vv['dong'])}), đầu bút cách robot {vv['r_min_mm']:.0f}–{vv['r_max_mm']:.0f} mm"
                                + (f", tay duỗi {vv['duoi_tay'] * 100:.0f} %, khớp còn cách giới hạn {vv['du_khop_do']:g}°" if "duoi_tay" in vv else "") + ". " + ("Đạt." if vv["dat"] else "KHÔNG ĐẠT: " + "; ".join(vv["ly_do"])), not vv["dat"]))
            entries.append((f"Nút d1: {len(qd)} | Đã xử lý dày: {ptd_len} | Số phần: {len(qd.tach_cac_phan())}", False))
            entries.append((f"Thời lượng video QuyDao: {float(qd.t_s[-1]):.2f} s | IK lỗi: {int(ik_meta.get('failed_count', 0) or 0)}", False))
            gb = qd.meta.get("goc_but") or {}
            if gb:
                entries.append((f"Góc bút: xoay tại chỗ {gb.get('xoay_tai_cho_do', 0):g}°, đổi nhanh nhất {gb.get('do_moi_mm_max', 0):g}°/mm kéo", False))
            dd = (qd.meta or {}).get("do_dam_net") or {}; nt = dd.get("ngoi_that")
            if nt:
                entries.append((f"Theo số đo lúc xử lý ảnh: nét rộng {100 * float(dd.get('be_rong_u') or 0):.1f} % chiều cao chữ, cỡ này là {dd.get('be_rong_dich_mm'):g} mm", False))
                s = f"Độ ấn Z tự tính theo cỡ chữ: trung bình {nt['an_tb_mm']:g} mm, nét rộng khoảng {nt['rong_tb_mm']:g} mm" + (f"; cán bút đi trước mực {nt['keo_le_tb_mm']:g} mm" if nt["bu_keo_le"] else f"; lông bút kéo lê sau cán khoảng {nt['keo_le_tb_mm']:g} mm")
                entries.append((s, False)); dich = float(dd.get("be_rong_dich_mm") or 0.0)
                if 0 < dich < nt["rong_nho_nhat_mm"] - 0.05 and qd.meta.get("co_chu_mm"):
                    entries.append((f"Bút đang lắp viết nét hẹp nhất khoảng {nt['rong_nho_nhat_mm']:g} mm nên chữ đậm hơn mẫu. "
                                    f"Từ cỡ {math.ceil(nt['rong_nho_nhat_mm'] / dich * float(qd.meta['co_chu_mm'])):d} mm trở lên thì đúng tỉ lệ, hoặc thay bút nhỏ hơn.", False))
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
                        f"{r['raw_char']}={float(r['thuc_te_cao_mm']):.1f}mm({float(r['muc_tieu_cao_u']):.3g}u)"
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
        self.txt_ghep_info.delete("1.0", tk.END)
        for text_line, is_red in entries:
            if is_red:
                self.txt_ghep_info.insert(tk.END, text_line + "\n", "warn_red")
            else:
                self.txt_ghep_info.insert(tk.END, text_line + "\n")

    def _o_quy_dao(self) -> Tuple[str, ...]:
        """Mọi ô nhập làm đổi quỹ đạo."""
        o = (self.var_chuoi, self.var_co_chu, self.var_he_so_rong, self.var_kc_chu, self.var_kc_tu, self.var_kc_dong, self.var_giay_x, self.var_giay_y, self.var_giay_z)
        return tuple(str(v.get()).strip() for v in o) + (str(self._selected_xla_version()), str(self._selected_nguon_datn()), str(dau_file()))

    def _o_lich(self) -> Tuple[str, ...]:
        """Mọi ô nhập chỉ làm đổi lịch chạy."""
        try:
            gh = str(self._gioi_han_truc())
        except ValueError as exc:                          # ô v/s để trống: báo khi lập lịch
            gh = str(exc)
        b = getattr(self, "bang_stm32", None) if self._bang_stm32_dang_mo() else None
        o = f"d6 {b.d6_dang_dung():g}, vi bước {b.vi_buoc()}" if getattr(b, "gon", False) else ""
        from tich_hop.b_lap_lich.thoi_gian_chu import MUC_CHON
        return (gh, self._selected_plan_mode_code(), o, MUC_CHON[0])

    def _bo_ban_cu(self) -> None:
        """Ô nhập đã đổi sau lần tạo gần nhất thì bỏ quỹ đạo (hoặc lịch) cũ, để bước đang bấm tạo lại đúng cái đang hiện trên màn hình.
        Trước gói 6: gõ chữ khác rồi bấm Kiểm tra, Xuất Excel, Mô phỏng hay Chạy thì vẫn làm trên chữ cũ, không báo gì."""
        if self.quy_dao is not None and self._o_da_tao is not None and self._o_da_tao != self._o_quy_dao():
            self.quy_dao = self.hien_thi = self.ke_hoach = None
        if self.ke_hoach is not None and self._o_da_lap is not None and self._o_da_lap != self._o_lich():
            self.ke_hoach = None

    def on_tao_va_xem(self) -> Optional[QuyDao]:
        try:
            ok_in, vals, remedies = self.kiem_tra_dau_vao(cap_nhat_ket_luan=True)
            if not ok_in:
                err_msg = "; ".join(self.input_errors.values())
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
            vi_tri: Dict[str, Any] = {"kho_giay": "FREE", "vung_viet": True}      # chữ dài quá vùng viết của robot thì tự xuống dòng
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

            self._tham_so_tao = dict(chuoi=chuoi, co_chu_mm=co_chu, khoang_chu=float(kc_chu) if kc_chu is not None else 0.3 * co_chu,
                                     khoang_dong=float(kc_dong) if kc_dong is not None else 5.0 * co_chu, vi_tri_giay=vi_tri, cfg=cfg_tl)
            self.quy_dao, self.hien_thi = tao_quy_dao_kem_hien_thi(**self._tham_so_tao)
            self.ke_hoach = None
            vv = self._vung_robot()
            if vv.get("dat"):                              # lập lịch với Lót đế phải giữ đúng cách ngắt dòng đang hiện trên màn hình
                vi_tri["vung_viet"] = {"chuoi": vv["chuoi"], "khoang_dong_u": vv["khoang_dong_u"]}
            self._o_da_tao, self._d6_da_tao = self._o_quy_dao(), dau_but_mm()
            self._draw_ghep_chu_plot()
            self._update_ghep_info_box()
            self._refresh_status_views()
            loi = self._loi_cua_chu()
            self._set_ket_luan("fail" if loi else "ok", loi or f"Đã tạo '{chuoi}'{self._chu_dong(vv)}. Sang tab Điều khiển robot để robot tự lập lịch, kiểm và chạy.")
            return self.quy_dao
        except Exception as exc:
            self._set_ket_luan("fail", f"Chưa tạo được chữ: {exc}\nCách sửa: Kiểm tra lại chuỗi chữ, cỡ chữ hoặc tọa độ tâm giấy.")
            self._show_error("Lỗi Tạo & xem", exc)
            return None

    def _vung_robot(self, qd: Optional[QuyDao] = None) -> Dict[str, Any]:
        qd = qd or self.quy_dao
        return ((qd.meta.get("ti_le_chu_viet") or {}).get("vung_viet_robot") or {}) if qd is not None else {}

    @staticmethod
    def _chu_dong(vv: Dict[str, Any]) -> str:
        d = vv.get("dong") or []
        return f", dài quá vùng viết của robot nên tự xuống {len(d)} dòng: " + " / ".join(d) if len(d) > 1 else ""

    def _loi_cua_chu(self) -> str:
        """Chữ vừa ghép có chỗ nào robot không viết được hoặc sai hình quá ngưỡng. '' = không có. Tab Điều khiển robot không nhận chữ còn lỗi."""
        assert self.quy_dao is not None
        ly, m = [], self.quy_dao.meta or {}
        tv = (m.get("ti_le_chu_viet") or {}).get("canh_bao_tam_voi") or {}
        vv = self._vung_robot()
        if vv and not vv.get("dat"):
            co = float(vv.get("co_lon_nhat_mm") or 0)
            ly.append("ra ngoài vùng viết của robot dù đã thử xuống dòng (" + "; ".join(vv.get("ly_do") or []) + "). "
                      + (f"Giảm cỡ chữ xuống {co:.0f} mm thì vừa" if co else "Đưa tâm giấy về gần (400, 0) mm hoặc viết từng tiếng"))
        if tv.get("vuot_tam_voi"):
            ly.append(f"vượt tầm với của robot, cỡ lớn nhất còn vừa là {float(tv.get('u_max_vua_tam_voi_mm') or 0):.0f} mm")
        ik = m.get("ik") or {}
        if not bool(ik.get("ok", True)) and not vv:
            ly.append(f"{int(ik.get('failed_count', 0) or 0)} điểm robot không với tới được, giảm cỡ chữ hoặc đưa tâm giấy về gần (400, 0) mm")
        if self.hien_thi and self.hien_thi.get("dat_c6_v31") is False:
            ly.append("đường bút lệch chữ mẫu quá ngưỡng (" + ("; ".join(str(x) for x in self.hien_thi.get("ly_do_c6_v31") or []) or "B1 Z hoặc B3x")
                      + "), tăng cỡ chữ hoặc để chiều rộng chữ = 1")
        return "Chữ chưa đạt: " + "; ".join(ly) + "." if ly else ""

    def _mo_xu_ly_anh(self, ten: str) -> None:
        """Mở phần xử lý ảnh nằm cạnh tool. Không mở lúc robot đang chạy, vì máy bận thì STM32 hết lệnh và tự dừng."""
        p = TOOL_ROOT.parent / "1_xu_ly_anh" / ten
        try:
            if self._bang_stm32_dang_mo() and self.bang_stm32.dang_chay():
                raise RuntimeError("Robot đang chạy. Chờ robot dừng rồi mới xử lý ảnh.")
            if not p.exists():
                raise FileNotFoundError(f"Không thấy {p}. Giữ thư mục 1_xu_ly_anh nằm cạnh thư mục tool.")
            if not hasattr(os, "startfile"):
                raise RuntimeError(f"Máy này không phải Windows. Mở bằng tay: {p}")
            os.startfile(str(p))  # type: ignore[attr-defined]
        except Exception as exc:
            self._show_error("Chưa mở được phần xử lý ảnh", exc)

    def on_sang_robot_that(self) -> None:
        """Tạo chữ nếu chưa tạo hoặc vừa sửa, rồi mở tab Điều khiển robot; tab Điều khiển robot tự đưa chữ vào."""
        self._bo_ban_cu()
        if self.quy_dao is None and self.on_tao_va_xem() is None:
            return
        self.notebook.select(self.tab_bang_stm32)

    def _gioi_han_truc(self) -> Tuple[Tuple[float, ...], Tuple[float, ...]]:
        """v/s và v/s² từng khớp để lập lịch: số trong khung THÔNG SỐ của tab Điều khiển robot, không bao giờ vượt mức an toàn của động cơ."""
        spec = self._spec_nguon_hien_tai()
        v, a = np.asarray(spec.safe_motor_rps, float), np.asarray(spec.safe_motor_accel_rps2, float)
        b = getattr(self, "bang_stm32", None) if self._bang_stm32_dang_mo() else None
        gh = b.gioi_han_truc() if hasattr(b, "gioi_han_truc") else None
        if gh is not None:
            v, a = np.minimum(v, gh[0]), np.minimum(a, gh[1])
        return tuple(float(x) for x in v), tuple(float(x) for x in a)

    def _lap_lich(self, qd: QuyDao) -> KeHoachChay:
        """Lập và kiểm lịch theo v/s, v/s² đang đặt ở tab Điều khiển robot. Mọi cổng kiểm chạy trong kiem_tra_quy_dao."""
        v, a = self._gioi_han_truc()
        return kiem_tra_quy_dao(qd, spacing_mm=DEFAULT_SPACING_MM, v_max_rps=v, a_max_rps2=a, che_do_lap_lich=self._selected_plan_mode_code(),
                                nguon_datn=self._selected_nguon_datn())

    def _rt_tinh_lai_neu_doi(self) -> Optional[bool]:
        """Trước mỗi lần bảng TÍNH hoặc robot chạy: chữ, v/s, v/s², Lót đế hay kiểu lịch đã khác lúc đưa vào thì lập và kiểm lại lịch.
        None: không có gì đổi. False: lập lại không đạt, chưa được chạy."""
        b = self.bang_stm32
        if self._dang_dua or not getattr(b, "giu_chu_cua_tool", lambda: False)() or b.dang_chay():
            return None
        b.lot_de_mm(); b.d6_mm()                           # Lót đế, Đầu bút d6 gõ mà chưa nhấn Enter
        if self._chu_o_tab1_da_doi() and self.on_tao_va_xem() is None:
            return False
        if self.quy_dao is not None and self._qd_da_dua is self.quy_dao and self._o_da_dua == self._o_lich():
            return None
        return self.on_dua_quy_dao_sang_bang() is not None

    def _quy_dao_theo_lot_de(self, lot: float) -> QuyDao:
        """Đế robot kê cao thêm `lot` mm thì với robot mặt giấy thấp đi đúng `lot` mm: tạo lại cùng chữ với mặt giấy hạ xuống."""
        assert self.quy_dao is not None
        if abs(lot) < 1e-9:
            return self.quy_dao
        ts = getattr(self, "_tham_so_tao", None)
        if ts is None:
            raise RuntimeError("Có Lót đế thì phải tạo lại chữ ở tab Ghép chữ trước khi đưa vào.")
        vt = dict(ts["vi_tri_giay"])
        vt["z_mm"] = float(vt.get("z_mm", self._spec_nguon_hien_tai().default_paper_center_xyz[2])) - lot
        qd = tao_quy_dao_kem_hien_thi(**{**ts, "vi_tri_giay": vt})[0]
        vv = self._vung_robot(qd)
        if vv and not vv.get("dat"):
            raise RuntimeError(f"Với Lót đế {lot:g} mm chữ ra ngoài vùng viết của robot: " + "; ".join(vv.get("ly_do") or []) + ". Giảm cỡ chữ.")
        return qd

    def _rt_doi_lot_de(self) -> None:
        """Ô Lót đế hoặc Đầu bút d6 vừa đổi: tính lại lịch của chữ đang có trong bảng, để không bao giờ chạy lịch của độ cao cũ."""
        if not self._dang_dua and self.quy_dao is not None and self._qd_da_dua is self.quy_dao and self.bang_stm32.giu_chu_cua_tool():      # đang giữ file Excel tự NHẬP thì không đưa chữ đè lên; _rt_tu_tinh_lai lo phần đó
            self._o_da_dua = None
            self.on_dua_quy_dao_sang_bang()

    def _selected_plan_mode_code(self) -> str:
        """Robot luôn chạy lịch êm; hàm này giữ lại để các nơi ghi tên kiểu lịch vào log, Excel dùng chung một chỗ."""
        return "em_hon"

    def on_kiem_tra_kha_thi(self) -> Optional[KeHoachChay]:
        try:
            ok_in, vals, _ = self.kiem_tra_dau_vao(cap_nhat_ket_luan=True)
            if not ok_in:
                if self._raise_errors:
                    raise ValueError("; ".join(self.input_errors.values()))
                return None

            self._bo_ban_cu()
            if self.quy_dao is None:
                if self.on_tao_va_xem() is None:
                    return None
            assert self.quy_dao is not None
            self.ke_hoach = self._lap_lich(self.quy_dao)
            self._o_da_lap = self._o_lich()
            self._update_ghep_info_box()
            self._refresh_status_views()
            return self.ke_hoach
        except Exception as exc:
            self._set_ket_luan("fail", f"Chưa lập được lịch chạy: {exc}\nCách sửa: giảm cỡ chữ, chia dòng, hoặc xem lại v/s, v/s² ở tab Điều khiển robot.")
            self._show_error("Lỗi Kiểm tra khả thi", exc)
            return None

    def _confirm_dangerous_action(self, title: str, message: str) -> bool:
        if getattr(self, "_auto_confirm_for_capture", False):
            return True
        return bool(messagebox.askyesno(title, message, icon="warning", default="no"))

    def xuat_excel_chuoi_hien_tai(
        self,
        dest_path: Path,
        *,
        che_do_lap_lich_cot_t: Optional[str] = None,
    ) -> Dict[str, Any]:
        """Xuất QuyDao của chuỗi đang nhập ra 1 file `.xlsx` cấu trúc QUY_DAO 7 cột."""
        from tich_hop.a_ghep_chu.xuat_excel import xuat_quydao_ra_xlsx

        self._bo_ban_cu()
        if self.quy_dao is None:
            if self.on_tao_va_xem() is None:
                raise RuntimeError("Không tạo được quỹ đạo để xuất Excel.")
        assert self.quy_dao is not None
        ok_in, vals, _ = self.kiem_tra_dau_vao(cap_nhat_ket_luan=False)
        spec_xl = self._spec_nguon_hien_tai()
        v_rps, a_rps2 = self._gioi_han_truc()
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
        mode_msg = f", cột t theo '{mode_t}'" if res.get("che_do_lap_lich_cot_t") else ""
        krpy = res.get("kiem_rpy_dau_but") or {}
        rpy_msg = (f" RPY đầu bút ĐẠT: lệch hướng {krpy['lech_huong_deg']:.1e}°, lệch vị trí {krpy['lech_vi_tri_mm']:.1e} mm."
                   if "lech_huong_deg" in krpy else "")
        self._set_ket_luan(
            "ok",
            f"Đã xuất Excel chuỗi '{self.quy_dao.meta.get('chuoi', '')}': {dest_path} "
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
        """Xuất bộ Excel 34 ký tự (hoặc tập con) theo cỡ chữ đang nhập trên tab Ghép chữ."""
        from tich_hop.a_ghep_chu.xuat_excel import xuat_bo_excel_theo_co_chu

        ok_in, vals, remedies = self.kiem_tra_dau_vao(cap_nhat_ket_luan=True)
        if not ok_in:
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
            v_max_rps=self._gioi_han_truc()[0],
            a_max_rps2=self._gioi_han_truc()[1],
            thoi_gian_thuc_10ms=bool(self.var_excel_thoi_gian_thuc.get()),
        )
        self._last_excel_export = res
        if res["ok"]:
            self._set_ket_luan(
                "ok",
                f"Đã xuất bộ Excel {res['passed']}/{res['total']} ký tự "
                f"(a={res['co_chu_mm']:g} mm, XLA {res['phien_ban']}) tại: {res['out_dir']}",
            )
        else:
            self._set_ket_luan(
                "fail",
                f"CHƯA ĐẠT: bộ Excel đạt {res['passed']}/{res['total']}. "
                f"Xem chi tiết trong {res['csv_path']}.",
            )
        return res

    def on_xuat_excel(self) -> Optional[Dict[str, Any]]:
        """Nút 'Xuất Excel...': cho chọn xuất 1 file chuỗi hiện tại hoặc cả bộ 34 ký tự theo cỡ chữ."""
        try:
            ok_in, vals, _ = self.kiem_tra_dau_vao(cap_nhat_ket_luan=True)
            if not ok_in:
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
            self._set_ket_luan("fail", f"Chưa xuất được Excel: {exc}")
            self._show_error("Lỗi Xuất Excel", exc)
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
        win.title("Hướng dẫn nhanh")
        win.geometry("760x360")
        win.transient(self.root)
        self._help_win = win

        frm = ttk.Frame(win, padding=10)
        frm.pack(fill=tk.BOTH, expand=True)

        ttk.Label(
            frm,
            text="Gõ chữ ở tab Ghép chữ, chạy ở tab Điều khiển robot",
            font=("TkDefaultFont", 11, "bold"),
            foreground="#1E3A8A",
        ).pack(anchor=tk.W, pady=(0, 6))

        guide_txt = (
            "1. Tab Ghép chữ: nhập chữ (A..Y, có dấu), chiều cao chữ a, o từ 10 đến 120 mm, bấm 'Tạo & xem'. Ô nhập sai sẽ tô đỏ. "
            "Muốn lưu file thì bấm 'Xuất Excel...'.\n\n"
            "   Chuỗi dài quá vùng viết (cách robot 230–600 mm) thì tool tự xuống dòng ở khoảng trắng; vẫn không vừa thì báo cỡ chữ lớn nhất còn viết được. "
            "2. Bấm 'Sang điều khiển robot'. Tool tự lập lịch, mỗi chữ viết 5 đến 8 giây theo v/s, v/s² đang đặt, kiểm tầm với, giới hạn khớp, tốc độ, gia tốc, rồi đưa chữ vào bảng. "
            "Không đạt thì báo lý do và không cho chạy. Đổi v/s, v/s², d6, Lót đế thì tool tự lập và kiểm lại.\n\n"
            "3. Chọn Chạy thường hoặc Chạy LQG ở dải trên cùng, dùng chung cho cả chạy tay. Đoạn đi vào và đoạn về HOME luôn dài 2 giây.\n\n"
            "4. Nút 'K, L và rung…' ở tab Điều khiển LQR: xem rung đầu bút trước và sau LQG từ log robot thật, đổi các số sinh ra K (LQR) và L (Kalman), dò từng số, "
            "rồi ghi vào firmware và bấm NẠP.\n\n"
            "Khi chạy robot thật phải có người đứng cạnh nút dừng khẩn."
        )
        lbl_body = ttk.Label(frm, text=guide_txt, justify=tk.LEFT, wraplength=720)
        lbl_body.pack(fill=tk.BOTH, expand=True, pady=(0, 8))

        btn_f = ttk.Frame(frm)
        btn_f.pack(fill=tk.X)
        ttk.Button(btn_f, text="Mở thư mục kết quả", command=self.on_mo_thu_muc_ket_qua).pack(side=tk.LEFT)
        ttk.Button(btn_f, text="Đóng", command=win.destroy).pack(side=tk.RIGHT)
        return win


def main() -> int:
    app = AppTichHop()
    if sys.platform == "win32":
        app.root.state("zoomed")
    from tich_hop.e_robot_that.bang_stm32_day_du import tim_realtime
    try:                                          # có phần mềm robot thì mở thẳng tab Điều khiển robot, không có thì bắt đầu ở tab Ghép chữ
        tim_realtime()
        app.notebook.select(app.tab_bang_stm32)
    except FileNotFoundError:
        app.notebook.select(app.tab_ghep)
    app.root.after(4000, app.on_don_ban_cu)
    app.root.mainloop()
    return 0


try:                                                  # u cho file Excel, tự dừng khi mất bước: nối vào bảng điều khiển và kênh STM32
    from tich_hop.e_robot_that import noi_u_excel as _noi
    _thieu = _noi.gan(AppTichHop)
    if _thieu:
        print("[u cho Excel] chưa nối được:", ", ".join(_thieu))
except Exception as _loi:
    print("[u cho Excel] chưa nối được:", _loi)


if __name__ == "__main__":
    raise SystemExit(main())
