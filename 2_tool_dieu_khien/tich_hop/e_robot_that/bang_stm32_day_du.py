"""Gộp bảng điều khiển STM32 đầy đủ (`realtime.py`) vào tool tích hợp (C21, 20/12/2026).

- Nạp CHỈ ĐỌC `realtime.py` (không sửa file gốc), tạo `App` trong một `tk.Toplevel` của tool,
  dùng chung một vòng `mainloop` với `app.py`.
- Chọn nguồn theo thứ tự: biến môi trường `TOOL_TICH_HOP_REALTIME_PY` → `configs/bang_stm32.json`
  (`realtime_py`)
  → `nguon_v461/python/realtime.py` (bản sao v461 kèm tool) → `giao_dien_dieu_khien_stm32/realtime.py` của repo (bản CŨ v460: 400 xung/vòng, DH cũ).
- Nhận diện phiên bản bằng SHA256 của `modules/thong_so_robot.py` so với `nguon_v461` và bản repo.
  Chỉ bản v461 được mở cổng COM thật; bản khác bị KHÓA COM (chỉ xem, giả lập, mô phỏng).
- Một chủ cổng COM: khi tool (Tab 2/4) đang kết nối COM thật thì không mở bảng; khi bảng đang mở
  thì tool khóa nút Kết nối COM thật (xử lý ở `app.py`).
- Đưa quỹ đạo sang bảng: ghi `QuyDao` hiện tại ra file tạm trong `ket_qua/_tam_bang_stm32/`
  bằng `xuat_quydao_ra_xlsx` (có cổng RPY đầu bút) rồi gọi đúng hàm nạp `App._load(path)` của
  `realtime.py` → quỹ đạo qua NGUYÊN VẸN mọi bước kiểm của bảng gốc; người dùng không phải xuất/nạp tay.
Không nới ngưỡng nào; không mở COM khi chưa bấm Kết nối trong bảng.

C29 (21/12/2026): gắn KÊNH LQR/LQG của tool (`tich_hop/e_robot_that/du_lieu_robot.py`) vào cổng COM của bảng — bộ chạm đặt trước
bộ giải mã của bảng nhặt khung 0x96/0x97 + ACK/NACK lệnh tool; tool gửi 0x30/0x31 qua `link.send` của bảng; ghi dữ liệu
robot thật (0x97 1 kHz + STATUS) để đo % giảm rung. Bảng vẫn là chủ duy nhất của cổng COM và của mọi lệnh chuyển động.
"""
from __future__ import annotations

import hashlib
import importlib.abc
import importlib.util
import json
import os
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
TOOL_ROOT = Path(__file__).resolve().parents[2]
REALTIME_REPO = REPO_ROOT / "giao_dien_dieu_khien_stm32" / "realtime.py"
from ..dung_chung.duong_dan import NGUON_V461  # noqa: E402

REALTIME_V461_KEM = NGUON_V461 / "python" / "realtime.py"  # bản sao chỉ đọc (SHA trong MANIFEST)
CAU_HINH = TOOL_ROOT / "configs" / "bang_stm32.json"
THONG_SO_V461 = NGUON_V461 / "python" / "modules" / "thong_so_robot.py"
THONG_SO_V460 = REPO_ROOT / "giao_dien_dieu_khien_stm32" / "modules" / "thong_so_robot.py"
THU_MUC_TAM = TOOL_ROOT / "ket_qua" / "_tam_bang_stm32"
ENV_REALTIME = "TOOL_TICH_HOP_REALTIME_PY"
# C51: giao diện gọn mới nhất. Nạp tại chỗ, không chép vào repo và không sửa (mã của Nvtalibaba, LICENSE: All rights reserved).
# DATN_code_goc nằm cạnh DATN_v1; tool ở DATN_v1/code/TOOL_TICH_HOP (bố cục cũ: DATN_v1/TOOL_TICH_HOP) nên dò từ trong ra ngoài.
_GON = Path("DATN_code_goc/code/STM32/ko_encoder/python/realtime_gon.py")
_GON_MOI = Path("DATN_code_goc/code/STM32/ko_lqr/python/realtime_gon.py")      # từ 25/12 tác giả đổi tên thư mục ko_encoder thành ko_lqr, nội dung trùng từng byte
# Máy không còn DATN_code_goc thì dùng bản nằm trong E:\STM32 (cùng giao thức v461, chỉ thiếu nút nạp firmware trong bảng; tool có nút nạp riêng).
_NOI_GON = [p / g for p in TOOL_ROOT.parents for g in (_GON_MOI, _GON)] + [Path("E:/STM32/STM32/python/realtime_gon.py")]
GIAO_DIEN_GON_MAY = next((p for p in _NOI_GON if p.is_file()), TOOL_ROOT.parents[min(1, len(TOOL_ROOT.parents) - 1)] / _GON)
# C48: hai file CHỈ VẼ ĐỒ THỊ đã có bản mới kèm tool. Nếu cạnh realtime.py còn đúng bản cũ này thì dùng bản kèm tool
# File ở đó khác bản cũ, tức người dùng đã tự cập nhật, thì giữ nguyên file của họ.
DO_THI_CU = {"plot_data": "1de2d9603104b1a9", "views": "652d931d664397a3"}

_LOCK = threading.RLock()
_MOD_CACHE: Dict[str, Any] = {}
_SO_BANG_MO = [0]  # số bảng đang mở (không đổi nguồn realtime.py khi > 0)
_BO_CHAM_HIEN: List[Any] = [None]  # C29: bộ chạm đang gắn (None = bảng nhận byte nguyên vẹn)


@dataclass
class NguonRealtime:
    path: Path
    phien_ban: str  # "v461" | "v460_cu" | "khong_ro"
    nguon_chon: str  # env | config | may_v461 | repo
    cho_phep_com: bool
    ghi_chu: str = ""
    ung_vien: List[str] = field(default_factory=list)


def _sha256(p: Path) -> Optional[str]:
    try:
        return hashlib.sha256(p.read_bytes()).hexdigest()
    except OSError:
        return None


def nhan_dien_phien_ban(realtime_py: Path) -> str:
    """So SHA256 `modules/thong_so_robot.py` cạnh `realtime.py` với bản v461 (nguon_v461) và bản repo v460."""
    ts = Path(realtime_py).parent / "modules" / "thong_so_robot.py"
    h = _sha256(ts)
    if h is None:
        return "khong_ro"
    if THONG_SO_V461.exists() and h == _sha256(THONG_SO_V461):
        return "v461"
    if THONG_SO_V460.exists() and h == _sha256(THONG_SO_V460):
        return "v460_cu"
    return "khong_ro"


def _doc_cau_hinh() -> Optional[Path]:
    try:
        data = json.loads(CAU_HINH.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    raw = str(data.get("realtime_py") or "").strip()
    return Path(raw) if raw else None


def tim_realtime(uu_tien: Optional[Path] = None) -> NguonRealtime:
    """Tìm `realtime.py` theo thứ tự ưu tiên; luôn trả về được (cuối cùng là bản repo)."""
    ung_vien: List[Tuple[str, Optional[Path]]] = [
        ("tham_so", Path(uu_tien) if uu_tien else None),
        ("env", Path(os.environ[ENV_REALTIME]) if os.environ.get(ENV_REALTIME, "").strip() else None),
        ("goc", GIAO_DIEN_GON_MAY),                      # C54: có DATN_code_goc thì dùng luôn giao diện đó, không cần chọn
        ("config", _doc_cau_hinh()),
        ("kem_v461", REALTIME_V461_KEM),
        ("repo", REALTIME_REPO),
    ]
    da_thu: List[str] = []
    for nguon, p in ung_vien:
        if p is None:
            continue
        da_thu.append(str(p))
        if p.is_file():
            pb = nhan_dien_phien_ban(p)
            ok_com = pb == "v461"
            if pb == "v461":
                gc = "Bản v461 (trùng nguon_v461): cho phép COM thật."
            elif pb == "v460_cu":
                gc = ("Bản CŨ v460 (400 xung/vòng, DH cũ) — KHÔNG khớp robot v461 (4000 xung/vòng). "
                      "Khóa COM thật; chỉ xem/giả lập. Chỉ đường dẫn tới realtime.py v461 trong configs/bang_stm32.json.")
            else:
                gc = ("Không nhận diện được phiên bản (thong_so_robot.py không trùng v461/v460). "
                      "Khóa COM thật để an toàn.")
            return NguonRealtime(p, pb, nguon, ok_com, gc, da_thu)
    raise FileNotFoundError("Repo không kèm giao diện điều khiển robot, vì đó là mã của tác giả khác.\nTab Ghép chữ dùng được đầy đủ. "
                            "Muốn chạy robot thật, xem mục 'Chạy robot thật' trong README của thư mục 2_tool_dieu_khien.")


class _DoThiMoi(importlib.abc.MetaPathFinder):
    """Cho `modules.plot_data` / `modules.views` của thư mục `goc` lấy từ nguon_v461; các module khác đi đường bình thường."""

    def __init__(self, goc: str, ten: Dict[str, Path]) -> None:
        self.goc, self.ten = goc, ten

    def find_spec(self, fullname: str, path: Any = None, target: Any = None) -> Any:
        f = self.ten.get(fullname)
        if f is None or not path or os.path.normcase(os.path.abspath(list(path)[0])) != self.goc:
            return None
        return importlib.util.spec_from_file_location(fullname, str(f))


def _gan_do_thi_moi(thu_muc: Path) -> List[str]:
    """Trả tên các file đồ thị được thay bằng bản kèm tool (rỗng nếu không cần thay)."""
    sys.meta_path[:] = [m for m in sys.meta_path if not isinstance(m, _DoThiMoi)]
    kem, goc = REALTIME_V461_KEM.parent / "modules", Path(thu_muc) / "modules"
    if nhan_dien_phien_ban(Path(thu_muc) / "realtime.py") != "v461":
        return []
    ten = {f"modules.{t}": kem / f"{t}.py" for t, cu in DO_THI_CU.items()
           if (_sha256(goc / f"{t}.py") or "").startswith(cu) and (kem / f"{t}.py").is_file()}
    if len(ten) != len(DO_THI_CU):          # hai file đi cùng nhau, không trộn cũ với mới
        return []
    sys.meta_path.insert(0, _DoThiMoi(os.path.normcase(os.path.abspath(goc)), ten))
    return sorted(ten)


def nap_realtime(path: Path) -> Any:
    """Nạp `realtime.py` dưới tên module riêng; gói `modules` của nó được đặt cạnh trên sys.path.

    Nếu đã có gói `modules` khác thư mục trong sys.modules thì gỡ để tránh trộn v460/v461.
    """
    path = Path(path).resolve()
    key = str(path)
    with _LOCK:
        thu_muc = str(path.parent)
        if key in _MOD_CACHE:
            mod_hien = sys.modules.get("modules")
            goc_hien = os.path.dirname(os.path.dirname(os.path.abspath(getattr(mod_hien, "__file__", "") or ""))) if mod_hien else ""
            if mod_hien is None or os.path.normcase(goc_hien) == os.path.normcase(thu_muc):
                return _MOD_CACHE[key]
            _MOD_CACHE.pop(key, None)
        mod_cu = sys.modules.get("modules")
        if mod_cu is not None:
            goc = os.path.dirname(os.path.dirname(os.path.abspath(getattr(mod_cu, "__file__", "") or "")))
            if os.path.normcase(goc) != os.path.normcase(thu_muc):
                if _SO_BANG_MO[0] > 0:
                    raise RuntimeError("Đang mở bảng của một realtime.py khác; đóng bảng đó trước khi đổi nguồn.")
                _MOD_CACHE.clear()
                for name in [n for n in sys.modules if n == "modules" or n.startswith("modules.")]:
                    del sys.modules[name]
        if thu_muc not in sys.path:
            sys.path.insert(0, thu_muc)
        _gan_do_thi_moi(path.parent)
        ten = "realtime_bang_stm32_" + hashlib.sha1(key.encode()).hexdigest()[:8]
        spec = importlib.util.spec_from_file_location(ten, str(path))
        if spec is None or spec.loader is None:
            raise ImportError(f"Không nạp được {path}")
        mod = importlib.util.module_from_spec(spec)
        sys.modules[ten] = mod
        old_dwb = sys.dont_write_bytecode
        sys.dont_write_bytecode = True  # không ghi __pycache__ vào thư mục nguồn chỉ-đọc
        try:
            spec.loader.exec_module(mod)
        except Exception:
            sys.modules.pop(ten, None)
            raise
        finally:
            sys.dont_write_bytecode = old_dwb
        _MOD_CACHE[key] = mod
        return mod


# ---------------------------------------------------------------- C56: tự nhận đúng cổng COM của STM32
_VID_UART = {0x10C4: "CP2102", 0x1A86: "CH340", 0x0403: "FTDI", 0x0483: "ST"}


def _loai_cong(p: Any) -> str:
    """'CP2102' | 'CH340' | 'FTDI' | 'ST' | 'Bluetooth' | 'khác'."""
    chu = f"{getattr(p, 'description', '') or ''} {getattr(p, 'hwid', '') or ''}".lower()
    if "bthenum" in chu or "bluetooth" in chu:
        return "Bluetooth"
    return _VID_UART.get(getattr(p, "vid", None), "khác")


def _cac_cong() -> List[Tuple[str, str]]:
    """[(COMx, loại)], cổng dễ là STM32 nhất đứng trước, Bluetooth đứng cuối."""
    from serial.tools import list_ports

    thu_tu = {"CP2102": 0, "CH340": 1, "FTDI": 2, "ST": 3, "khác": 4, "Bluetooth": 9}
    return sorted(((str(p.device), _loai_cong(p)) for p in list_ports.comports()), key=lambda x: (thu_tu[x[1]], len(x[0]), x[0]))


def co_khung_status(b: bytes) -> bool:
    """Trong dãy byte có ít nhất một khung STATUS (loại 6, 57 byte) đúng CRC không."""
    from binascii import crc_hqx

    i = b.find(b"\xa5\x5a\x06")
    while i >= 0:
        k = b[i:i + 65]
        if len(k) == 65 and k[4:6] == b"\x39\x00" and crc_hqx(k[2:63], 0xFFFF) == k[63] | k[64] << 8:
            return True
        i = b.find(b"\xa5\x5a\x06", i + 1)
    return False


def nghe_stm32(cong: str, baud: int, giay: float = 0.5, mo: Optional[Callable[..., Any]] = None) -> Optional[bool]:
    """Chỉ nghe, không gửi byte nào: True = có STM32 ở cổng này, False = im lặng, None = không mở được (chương trình khác đang giữ)."""
    try:
        if mo is None:
            import serial

            p = serial.Serial(None, int(baud), timeout=0.05)
            p.port, p.dtr, p.rts = cong, False, False
            p.open()
        else:
            p = mo(cong, int(baud))
    except Exception:
        return None
    b, het = b"", time.monotonic() + giay
    try:
        while time.monotonic() < het:
            b = (b + p.read(256))[-4096:]
            if co_khung_status(b):
                return True
    except Exception:
        pass
    finally:
        try:
            p.close()
        except Exception:
            pass
    return False


class BangStm32DayDu:
    """Bọc một `realtime.App` trong Toplevel của tool."""

    _bao_cong = ""              # kết quả nghe các cổng COM ở lần KẾT NỐI gần nhất, khi không cổng nào có STM32

    def __init__(self, master: Any, nguon: Optional[NguonRealtime] = None, on_dong: Any = None,
                 giu_hen_gio: Optional[Callable[[], Any]] = None, on_nap: Optional[Callable[[], Any]] = None, khung: Any = None) -> None:
        """`khung`: chỗ trong tab Điều khiển robot để đặt thẳng giao diện của DATN_code_goc; bảng cũ (realtime.py) vẫn mở cửa sổ riêng."""
        import tkinter as tk

        self.nguon = nguon or tim_realtime()
        self.mod = nap_realtime(self.nguon.path)
        self.nhung = khung is not None and hasattr(self.mod, "RealtimeGonApp")
        if self.nhung:
            from tich_hop.e_robot_that.bang_nhung import KhungNhung

            self.win: Any = KhungNhung(khung)
            self.win.pack(fill=tk.BOTH, expand=True)
        else:
            self.win = tk.Toplevel(master)
        self._giu_hen_gio(giu_hen_gio)
        self._on_dong = on_dong
        self.da_dong = False
        self.app = self.mod.App(self.win)
        self.gon = hasattr(self.app, "import_trajectory") and not hasattr(self.app, "_load")   # C51: realtime_gon.py
        if self.gon:
            self._can_cua_so_gon()
            self._doi_nut_nap(on_nap)
            self._gon_nhom_pvt()
            self._gan_d6()
            self._gan_truoc_khi_tinh()
            self._gan_truoc_khi_chay()
        _SO_BANG_MO[0] += 1
        tag = {"v461": "v461", "v460_cu": "BẢN CŨ v460 — KHÓA COM", "khong_ro": "KHÔNG RÕ BẢN — KHÓA COM"}[self.nguon.phien_ban]
        try:
            self.win.title(f"Bảng STM32 đầy đủ ({tag}) · {self.nguon.path}")
        except Exception:
            pass
        self.kenh = None
        self._lich_tool: Optional[Dict[str, Any]] = None
        self.lich_dang_dung = "bảng tự tính"
        self._proto_mod = None
        if not self.nguon.cho_phep_com:
            self._khoa_com()
        else:
            self._gan_kenh_lqg()
            if self.gon:
                self._gan_do_cong()
                from tich_hop.e_robot_that.gui_doan import GuiDoan      # giữ 1,24 s quỹ đạo trong STM32 thay vì 0,32 s, không gửi quá hàng đợi
                def ghi_khung(t: float, r: Dict[str, Any]) -> None:
                    g = getattr(self.kenh, "_ghi", None)
                    if g is not None:
                        g.ghi(t, r)
                self.gui_doan = GuiDoan(self.app.link, self.mod, lambda t: self.app._log(t, "TOOL"), ghi_khung)
        self.win.protocol("WM_DELETE_WINDOW", self.dong)

    def _gon_nhom_pvt(self) -> None:
        """Bỏ khỏi màn hình ba ô PVT, giữ ô Lót đế. Không sửa file của bảng: chỉ ẩn ô và khóa ở giá trị đúng.
        - PVT Q17.46 (0x26): tắt thì robot chạy kiểu MOVE cũ, mất lịch êm và phần LQR của LQG, nên luôn bật.
        - Gom PVT, Tiền tính Q46 (0x2A): chỉ đổi cách đóng gói khung gửi. Đã cho main.c chạy cả ba kiểu khung với cùng một lịch:
          vị trí lệnh 6 khớp ở từng 1 ms trùng nhau từng xung (HOA, NGUYỄN), nên để mặc định."""
        a = self.app
        for ten in ("use_pvt_var", "use_adaptive_pvt_var", "use_host_q46_var"):
            if hasattr(a, ten):
                getattr(a, ten).set(True)
        for ten in ("chk_pvt", "chk_adaptive_pvt", "chk_host_q46"):
            if hasattr(a, ten):
                getattr(a, ten).grid_remove()
        o = getattr(a, "ent_base_pad_mm", None)
        if o is None:
            return
        o.master.grid(row=2, column=6, columnspan=2, sticky="w")
        self.khi_doi_lot_de: Optional[Callable[[], Any]] = None
        goc = a._on_base_pad_changed

        def _doi() -> bool:
            cu = float(a._last_valid_base_pad_mm)
            if self.dang_chay():                                  # đổi giữa chừng thì lịch đang phát không theo độ cao mới
                a.base_pad_mm_var.set(f"{cu:g}")
                self._ghi_bang("Robot đang chạy: chưa đổi Lót đế, đợi robot dừng rồi nhập lại.")
                return False
            kq = goc()
            if self.khi_doi_lot_de is not None and abs(float(a._last_valid_base_pad_mm) - cu) > 1e-9:
                self.khi_doi_lot_de()
            return kq

        a._on_base_pad_changed = _doi

    def _gan_d6(self) -> None:
        """Ô Đầu bút d6: đổi số thì tool lập lại lịch êm theo chiều dài bút mới, như với Lót đế."""
        a = self.app
        self.khi_doi_d6: Optional[Callable[[], Any]] = None
        goc = getattr(a, "_on_dh_d6_changed", None)
        if goc is None:
            return

        def _doi() -> bool:
            cu = self.d6_dang_dung()
            if self.dang_chay():
                if str(a.dh_profile_var.get()).strip() != str(a._last_valid_dh_profile).strip():
                    a.dh_profile_var.set(a._last_valid_dh_profile); self._ghi_bang("Robot đang chạy: chưa đổi Đầu bút d6, đợi robot dừng rồi nhập lại.")
                return False
            kq = goc()
            if self.khi_doi_d6 is not None and abs(self.d6_dang_dung() - cu) > 1e-9:
                self.khi_doi_d6()
            return kq

        a._on_dh_d6_changed = _doi

    def d6_dang_dung(self) -> float:
        """Đầu bút d6 bảng đang áp dụng (mm): số đã nhấn Enter. Hàm _active_d6_mm của bảng đọc thẳng chữ trong ô, kể cả lúc đang gõ dở."""
        ts = getattr(sys.modules.get(type(self.app).__module__), "_tsr", None)
        return float(ts.D_MM[5]) if self.gon and ts is not None else 258.0

    def dang_go(self) -> bool:
        """Con trỏ đang ở một ô nhập của bảng: có thể còn gõ dở."""
        try:
            w = self.win.focus_get(); return w is not None and w.winfo_class() in ("Entry", "TEntry", "TCombobox", "Spinbox", "TSpinbox")
        except Exception:                                      # danh sách thả xuống đang mở thì focus_get của tkinter báo lỗi
            return True

    def vi_buoc(self) -> str:
        """Hai ô Vi bước đang chọn, để biết lịch trong bảng còn đúng số xung mỗi vòng không."""
        return "/".join(str(getattr(self.app, k).get()) for k in ("motor_ppr_var", "k6_ppr_var") if hasattr(self.app, k))

    def d6_mm(self) -> float:
        """Ô Đầu bút d6 của bảng (mm): từ tâm cổ tay tới ngòi bút."""
        a = self.app
        if not self.gon or not hasattr(a, "_last_valid_dh_profile"):
            return 258.0
        if str(a.dh_profile_var.get()).strip() != str(a._last_valid_dh_profile).strip():      # gõ số mà chưa nhấn Enter
            a._on_dh_d6_changed()
        return self.d6_dang_dung()

    def _gan_truoc_khi_tinh(self) -> None:
        """Trước khi bảng TÍNH: đổi v/s, v/s² thì tool lập và kiểm lại lịch êm theo số mới, thay vì rơi về lịch bảng tự tính."""
        a = self.app
        self.truoc_khi_tinh: Optional[Callable[[], Optional[bool]]] = None
        goc = a.compute_trajectory

        def _tinh() -> bool:
            kq = self.truoc_khi_tinh() if self.truoc_khi_tinh is not None else None
            if kq is not None:
                return kq                                        # lập lại xong là bảng đã tính luôn rồi
            if self.giu_chu_cua_tool():
                self.tat_o_mat_lich_em()                        # chữ của tool luôn chạy lịch êm
            else:                                                 # file tự NHẬP: bảng tự tính IK theo d6; phần tính u của tool phải cùng d6
                from ..dung_chung.nguon_dong_hoc import dat_dau_but

                dat_dau_but(self.d6_mm())
            ok = goc(); self._o_da_tinh = self._o_tinh() if ok is not False else None; return ok

        a.compute_trajectory = _tinh
        if hasattr(a, "btn_compute"):
            a.btn_compute.configure(command=_tinh)

    def _o_tinh(self) -> Optional[Tuple[Any, ...]]:
        """Mọi ô làm đổi lịch bảng tự tính: file, v/s, v/s², bước chia, tùy chọn nâng cao, thời gian tay."""
        a = self.app
        try:
            tay = bool(a.manual_time_var.get()); return (id(a.raw_d2), str(a._read_motor_limits_steps()[:2]), a._read_step_mm(), repr(a.get_advanced_ui_config()), tay, a.seg_times_var.get() if tay else "")
        except Exception:                                      # ô trống hoặc sai số: coi như đã đổi, lúc tính lại bảng báo đúng ô
            return None

    def excel_da_doi(self) -> bool:
        """Bảng đang giữ file tự NHẬP mà thông số đã khác lần TÍNH gần nhất (hoặc chưa TÍNH được)."""
        if not self.gon or getattr(self.app, "raw_d2", None) is None or self.giu_chu_cua_tool():
            return False
        o = self._o_tinh(); return o is None or o != getattr(self, "_o_da_tinh", None)

    def _gan_truoc_khi_chay(self) -> None:
        """Nút CHẠY QĐ của bảng cũng phải chạy đúng cặp lịch và chế độ: LQG (chế độ 4) đi với lịch đã cộng phần LQR, còn lại đi với lịch gốc."""
        a = self.app
        self.truoc_khi_chay: Optional[Callable[[], bool]] = None
        goc = a.run_trajectory

        def _chay() -> bool:
            if self.truoc_khi_chay is not None and self.dang_ket_noi() and not self.dang_chay() and not self.truoc_khi_chay():
                return False
            return goc()

        a.run_trajectory = _chay
        if hasattr(a, "btn_run_qd"):
            a.btn_run_qd.configure(command=_chay)

    def gioi_han_truc(self) -> Optional[Tuple[Tuple[float, ...], Tuple[float, ...]]]:
        """v/s, v/s² từng khớp đang ghi trong khung THÔNG SỐ. Ô trống hoặc sai thì ValueError kèm tên trục."""
        if not self.gon or not hasattr(self.app, "_read_motor_limits_steps"):
            return None
        v, a = self.app._read_motor_limits_steps()[:2]
        return tuple(float(x) for x in v), tuple(float(x) for x in a)

    def giu_chu_cua_tool(self) -> bool:
        """Bảng đang giữ chữ do tool đưa vào, không phải file bạn tự NHẬP."""
        d = getattr(self, "_du_lieu_tool", None)
        return d is not None and getattr(self.app, "raw_d2", None) is d

    def lot_de_mm(self) -> float:
        """Ô Lót đế của bảng (mm): đế robot kê cao hơn mặt để giấy bao nhiêu."""
        a = self.app
        if not self.gon or not hasattr(a, "base_pad_mm_var"):
            return 0.0
        try:
            moi = float(str(a.base_pad_mm_var.get() or "0").replace(",", "."))
        except ValueError:
            moi = None
        if moi is None or abs(moi - float(a._last_valid_base_pad_mm)) > 1e-9:      # gõ số mà chưa nhấn Enter
            a._on_base_pad_changed()
        return float(a._last_valid_base_pad_mm)

    def _doi_nut_nap(self, on_nap: Optional[Callable[[], Any]]) -> None:
        """C52: nút 'NẠP FW (v461)' của bảng nạp firmware gốc, mất LQR/LQG. Trong tool, nút đó gọi việc nạp bản LQR/LQG mới nhất."""
        nut = getattr(self.app, "btn_flash_fw", None)
        if nut is None or on_nap is None:
            return
        self.app.flash_fw_btn_var.set("NẠP LQR/LQG\n(mới nhất)")
        nut.configure(command=lambda: self.win.winfo_toplevel().after(10, on_nap) if self.nhung else self.win.master.after(10, on_nap))   # việc nạp sẽ đóng chính cửa sổ này

    # -- C56: bấm KẾT NỐI thì nghe các cổng USB trước, cổng nào có STM32 gửi trạng thái thì dùng cổng đó -----
    def _gan_do_cong(self) -> None:
        goc = self.app.connect
        try:                                                    # lúc mở bảng: chọn sẵn cổng CP2102 thay vì cổng đầu danh sách
            ds = _cac_cong()
            if ds and ds[0][1] != "khác":
                self.app.port_var.set(ds[0][0])
        except Exception:
            pass

        def _ket_noi(*a: Any, **k: Any) -> Any:
            self._bao_cong = ""
            if getattr(self.app.link, "_serial_factory", None) is None:
                try:
                    self._do_cong()
                except Exception:
                    pass                                        # dò cổng chỉ là trợ giúp, không được chặn việc kết nối
            return goc(*a, **k)

        self.app.connect = _ket_noi

    def _do_cong(self) -> None:
        if self.dang_ket_noi():
            return
        cur, baud = self.app.port_var.get().strip(), int(self.app.ent_baud.get().strip())
        ds = _cac_cong()
        ten = dict(ds)
        thu = ([cur] if cur in ten and ten[cur] != "Bluetooth" else []) + [c for c, l in ds if c != cur and l != "Bluetooth"]
        kq: Dict[str, Optional[bool]] = {}
        for c in thu:
            kq[c] = nghe_stm32(c, baud)
            if kq[c]:
                if c != cur:
                    self.app.port_var.set(c)
                    self._ghi_bang(f"STM32 nằm ở {c} ({ten[c]}), không phải {cur or 'cổng đang chọn'}: tool tự chọn {c}.")
                return
        mo_ta = ", ".join(f"{c} ({l}) " + ("bỏ qua" if c not in kq else "đang bị chương trình khác giữ" if kq[c] is None else "im lặng") for c, l in ds)
        self._bao_cong = ("chưa cổng nào có STM32 trả lời: " + (mo_ta or "máy không thấy cổng COM nào") + ". "
                          + ("Đóng giao diện điều khiển kia rồi KẾT NỐI lại. " if None in kq.values() else "")
                          + "Bấm RESET trên bo STM32 (hoặc tắt bật nguồn bo) rồi KẾT NỐI lại; vẫn vậy thì kiểm dây USB-UART.")
        self._ghi_bang("Đã nghe thử: " + self._bao_cong)

    def dang_giu_robot(self) -> bool:
        """Đang bật ON hoặc đã nhả phanh (giao diện gọn): nạp lúc này cánh tay có thể rơi."""
        return bool(getattr(self.app, "on", False) or getattr(self.app, "brake_released", False))

    def khoa_phanh_tat_on(self, cho_s: float = 3.0) -> bool:
        """C58: khóa PHANH rồi tắt ON trước khi nạp. STM32 giữ động cơ thêm một nhịp cho phanh ăn hẳn rồi mới nhả ENA.
        Chỉ trả True khi chính STM32 báo về phanh đã khóa và ON đã tắt."""
        if self.dang_chay() or self.dang_chay_tay():
            raise RuntimeError("Robot đang chạy: bấm STOP, đợi đứng yên rồi mới nạp.")
        if not self.stm32_tra_loi():
            return False
        a = self.app
        if getattr(a, "brake_released", False):
            a.toggle_brake()                                       # nút PHANH của bảng: gửi tắt ON rồi khóa phanh
        elif getattr(a, "on", False):
            a.toggle_on()
        gui = time.monotonic()
        while time.monotonic() < gui + cho_s:
            self.win.update()
            # ô PHANH đổi màu ngay lúc bấm; phải có STATUS mới sau đó 0,3 s mà vẫn báo khóa mới tin
            if time.monotonic() > gui + 0.3 and float(getattr(a, "last_status_ts", 0) or 0) > gui + 0.25 and not self.dang_giu_robot():
                return True
            time.sleep(0.02)
        return False

    def tat_o_mat_lich_em(self, dang_go: bool = False) -> None:
        """C58, C102: chữ của tool luôn chạy lịch êm, nên ô nào của bảng làm mất lịch êm thì tắt và ghi vào nhật ký."""
        a, tat = self.app, []
        for ten, v, goi in (("use_zvd_var", False, "Chống rung"), ("shaper_mode_var", "Tắt", "Chống rung"), ("use_toppra_var", False, "TOPP-RA"), ("corner_blend_var", "0.0 (Gốc)", "Bo góc G2"),
                            ("compliance_ff_var", "Tắt (0%)", "Bù đàn hồi"), ("brush_lag_var", "0.0", "Bù trễ bút"), ("manual_time_var", False, "T(s)")):
            o = getattr(a, ten, None)
            if o is not None and o.get() != v and not (dang_go and ten == "brush_lag_var"):      # ô chữ đang gõ dở thì để yên
                o.set(v); tat += [] if goi in tat else [goi]
        if tat:
            self._ghi_bang("Chữ của tool luôn chạy lịch êm: đã tắt " + ", ".join(tat) + ".")

    def dung_lich_em(self) -> bool:
        """Tính lại với các ô nâng cao đã tắt. True khi robot sẽ chạy lịch của tool."""
        a = self.app
        self.tat_o_mat_lich_em()
        return a.compute_trajectory() is not False and self.lich_dang_dung == "lịch của tool"

    def _can_cua_so_gon(self) -> None:
        """Mở đủ cỡ và kéo vạch chia xuống dưới các khung điều khiển (mở trong tool thì vạch tự nằm quá cao, che mất nút)."""
        try:
            if self.nhung:
                from tich_hop.e_robot_that.bang_nhung import doi_ten

                ghi = self.app._log
                self.app._log = lambda t, *a, **k: ghi(doi_ten(t), *a, **k)
            w, h = self.win.winfo_screenwidth(), self.win.winfo_screenheight()
            self.win.geometry(f"{min(1360, w - 40)}x{min(820, h - 90)}+20+10")
            self.win.update_idletasks()
            p = self.app.main_paned
            p.sash_place(0, 0, self.win.nametowidget(str(p.panes()[0])).winfo_reqheight() + 2)
        except Exception:
            pass                                    # chỉ là cách bày cửa sổ, không được chặn việc mở bảng

    def _giu_hen_gio(self, giu: Optional[Callable[[], Any]]) -> None:
        """realtime.py hủy MỌI hẹn giờ `after` của chương trình khi bấm Kết nối/đóng bảng (nó vốn chạy một mình), kể cả
        vòng tự ghi dữ liệu và vòng nạp firmware của tool. Chặn riêng các hẹn giờ của tool, không sửa realtime.py."""
        if giu is None:
            return
        goc = self.win.after_cancel

        def _huy(ma: Any) -> Any:
            return None if str(ma) in {str(x) for x in giu()} else goc(ma)

        self.win.after_cancel = _huy  # type: ignore[method-assign]

    # -- C29: kênh LQR/LQG trên cổng COM của bảng -------------------------
    def _gan_kenh_lqg(self) -> None:
        from tich_hop.e_robot_that.du_lieu_robot import KenhLqg, tao_lop_bo_giai_ma

        pm = sys.modules.get("modules.protocol")
        if pm is None:
            pm = importlib.import_module("modules.protocol")
        goc = getattr(pm, "_tool_goc_StreamUnpacker", None) or getattr(pm, "StreamUnpacker")
        pm._tool_goc_StreamUnpacker = goc
        self.kenh = KenhLqg(self._gui_lenh, parse_status=getattr(pm, "parse_status", None))
        _BO_CHAM_HIEN[0] = self.kenh.bo_cham
        pm.StreamUnpacker = tao_lop_bo_giai_ma(goc, lambda: _BO_CHAM_HIEN[0])
        self._proto_mod = pm
        link = getattr(self.app, "link", None)
        if hasattr(link, "_decoder"):              # giao diện gọn tạo sẵn bộ giải mã từ lúc mở, thay ngay khi chưa mở COM
            link._decoder = pm.StreamUnpacker()

    def _go_kenh_lqg(self) -> None:
        _BO_CHAM_HIEN[0] = None
        pm = self._proto_mod
        if pm is not None and getattr(pm, "_tool_goc_StreamUnpacker", None) is not None:
            pm.StreamUnpacker = pm._tool_goc_StreamUnpacker
        if self.kenh is not None:
            self.kenh.dung_ghi()

    def _gui_lenh(self, kind: int, payload: bytes) -> Optional[int]:
        if not self.dang_ket_noi():
            return None
        return int(self.app.link.send(int(kind), bytes(payload)))

    # -- C48: lấy lại góc sau khi mất kết nối -----------------------------
    def goc_truoc_khi_mat_ket_noi(self) -> List[float]:
        """6 góc (theo xung STEP) mà STM32 tự lưu lúc mất liên lạc. Báo lỗi nếu không còn dùng được."""
        if not self.dang_ket_noi() or self.kenh is None:
            raise RuntimeError("Bảng chưa kết nối COM: bấm Kết nối trong bảng trước.")
        if self.dang_chay():
            raise RuntimeError("Robot đang chạy.")
        g = self.kenh.doc_goc_mat_ket_noi()
        if g is None:
            raise RuntimeError("STM32 không trả lời, thử lại sau vài giây.")
        if not g["hop_le"]:
            raise RuntimeError("STM32 không có góc đã lưu (chưa từng mất kết nối, hoặc đã mất nguồn). "
                               "Đưa robot về đúng HOME rồi bấm Đặt gốc.")
        st = self.kenh.doc_status_moi()
        if st is None:
            raise RuntimeError("Chưa nhận được trạng thái mới từ STM32.")
        if int(st["flags"]) & 0x02:
            raise RuntimeError("STM32 đang có gốc tọa độ, không cần lấy lại.")
        if tuple(st["commanded"]) != tuple(g["buoc"]):
            raise RuntimeError("Góc đã lưu là của lần mất kết nối cũ, robot đã được đặt gốc lại sau đó. Không dùng.")
        ti_le = self.app.scales if self.la_gon() else self.app._scales(self.app.step_entry)   # đúng tỉ lệ mà hàm đặt gốc của bảng dùng
        return [g["buoc"][i] / float(ti_le[i]) for i in range(6)]

    def dat_lai_goc(self, goc_do: List[float]) -> bool:
        """Gọi đúng hàm 'Set góc đang đứng' của bảng: giữ nguyên mọi điều kiện an toàn của nó. Không phát xung nào."""
        if self.la_gon():
            return bool(self.app.save_current_angle_as_origin(list(goc_do)))
        return bool(self.app._set_current_pose_as_origin(list(goc_do)))

    # -- C51: cùng một cách gọi cho bảng cũ (realtime.py) và giao diện gọn (realtime_gon.py) --
    def la_gon(self) -> bool:
        return bool(getattr(self, "gon", False))

    def so_diem(self) -> int:
        if self.la_gon():
            return len((getattr(self.app, "raw_d2", None) or {}).get("input_P", ()))
        return len(getattr(self.app, "raw_d2_points", None) or [])

    def chay_quy_dao(self) -> bool:
        """Gọi đúng nút chạy của bảng: mọi điều kiện phanh / ON / gốc / cảnh báo của bảng giữ nguyên."""
        if self.la_gon():
            return bool(self.app.run_trajectory())
        self.app._run_trajectory_command()
        return True

    def dung(self) -> None:
        if not self.la_gon():
            self.app._stop_motion_command()
            return
        self.app.link.cancel_stream()              # ngừng nạp đoạn mới trước, rồi mới gửi STOP
        self.app._send_packet(self.mod.STOP, b"")
        self.app._clear_motion_and_pause_state()

    def stm32_tra_loi(self) -> bool:
        """C56: STM32 đã gửi trạng thái về thật chưa. Ô 'CÓ' và màu xanh của ON / PHANH / EN chỉ nghĩa là mở được cổng COM và đã bấm gửi."""
        t = getattr(self.app, "last_status_ts", None)
        return self.dang_ket_noi() and (t is None or float(t or 0) > 0)

    def viec_tiep_theo(self) -> str:
        """Việc cần bấm tiếp trên giao diện để robot chạy được; '' = đủ điều kiện (chỉ có ở giao diện gọn)."""
        a = self.app
        if not self.la_gon():
            return "" if self.dang_ket_noi() else "trong bảng: Kết nối → Kích hoạt → Đặt gốc."
        if not self.dang_ket_noi():
            return "chọn cổng COM rồi bấm KẾT NỐI."
        if not self.stm32_tra_loi():
            return "mở được cổng COM nhưng STM32 KHÔNG TRẢ LỜI: " + (self._bao_cong or "bấm RESET trên bo STM32 (hoặc tắt bật nguồn bo) rồi KẾT NỐI lại, kiểm đúng cổng COM và dây USB-UART.")
        for du, viec in ((a.brake_released, "đỡ cánh tay, bấm PHANH để nhả phanh."), (all(a.driver_states), "bật EN1 đến EN6."),
                         (a.on, "bấm ON."), (a.homed, "robot đang ở HOME thì bấm SÉT GỐC.")):
            if not du:
                return viec
        return ""

    def ghi_chu_cuoi(self) -> str:
        return str(getattr(self.app, "last_note", "") or "") if self.la_gon() else ""

    # -- an toàn ----------------------------------------------------------
    def _khoa_com(self) -> None:
        link = getattr(self.app, "link", None)
        if link is None:
            return
        ly_do = self.nguon.ghi_chu

        def _open_bi_khoa(*_a: Any, **_k: Any) -> None:
            raise RuntimeError("Khóa COM: " + ly_do)

        link.open = _open_bi_khoa  # chặn ở mức Link: mọi đường kết nối của bảng đều đi qua đây
        try:
            (self.app._log if self.la_gon() else self.app._note)("KHÓA COM: " + ly_do, source="TOOL TÍCH HỢP")
        except Exception:
            pass

    def dang_ket_noi(self) -> bool:
        link = getattr(self.app, "link", None)
        try:
            v = link.is_open if link is not None else False
            return bool(v() if callable(v) else v)  # hàm ở v460, property ở v461
        except Exception:
            return False

    def dang_chay(self) -> bool:
        d = getattr(self.app, "__dict__", {})
        return bool(d.get("running") or d.get("queue_estimate") or d.get("firmware_moving"))

    def dang_chay_tay(self) -> bool:
        d = getattr(self.app, "__dict__", {})
        return bool(d.get("manual_motion") or d.get("returning_home") or d.get("_active_motion_mode") in ("manual", "home"))

    # -- quỹ đạo ------------------------------------------------------------
    def _gan_lich_tool(self) -> None:
        """C54: bảng gọn tự lập lịch lại từ file Excel nên trước đây robot KHÔNG chạy lịch êm của tool (và khi K2, K3 vượt 8 vòng/s thì
        vận tốc bị cắt ở 32 000 bước/s). Gắn vào hàm lập lịch trong bộ nhớ: bảng vẫn chạy đủ các bước kiểm của nó, sau đó dùng lịch
        đã kiểm của tool. Không sửa file nào của bảng."""
        tr = importlib.import_module("modules.trajectory")      # bảng chỉ nạp module này khi bấm TÍNH lần đầu, phải nạp trước
        goc = getattr(tr, "_tool_goc_plan_ui", None) or getattr(tr, "plan_trajectory_for_ui", None)
        if goc is None:
            return
        tr._tool_goc_plan_ui = goc
        tr.plan_trajectory_for_ui = lambda du_lieu, **kw: self._thay_lich(tr, goc(du_lieu, **kw), du_lieu, kw)

    def _thay_lich(self, tr: Any, res: Dict[str, Any], du_lieu: Any, kw: Dict[str, Any]) -> Dict[str, Any]:
        """Thay lịch bảng tự tính bằng lịch của tool nếu đúng quỹ đạo tool vừa đưa và không vượt giới hạn đang đặt trong bảng."""
        L = self._lich_tool
        if L is None or L.get("du_lieu") is not du_lieu or self.da_dong:
            if L is not None and not self.da_dong:
                self.lich_dang_dung = "bảng tự tính"          # file tự NHẬP: không giữ nhãn "lịch của tool" của chữ trước
            return res
        adv, ly = kw.get("adv_cfg") or {}, ""
        ppr = [float(x) for x in (adv.get("axis_pprs") or np.broadcast_to(kw.get("motor_ppr", 0.0), 6))]
        v, a = (np.broadcast_to(np.asarray(kw[k], float), 6) for k in ("v_max_rps", "a_max_rps2"))
        # Lịch lập theo đúng v/s, v/s² của bảng (hoặc thấp hơn) thì đã qua cổng kiểm ở mức đó. Đỉnh gia tốc bên trong một đoạn PVT 20 ms còn cộng thêm
        # phần làm tròn xung (riêng lệch 1 xung trong 20 ms đã là 3,75 vòng/s²), nên đỉnh so với mức an toàn của động cơ. Lịch lập theo số khác thì đỉnh vẫn so với số của bảng.
        gh, v_tran, a_tran = L.get("gioi_han"), v, a
        if gh is not None and (np.asarray(gh[0]) <= v + 1e-9).all() and (np.asarray(gh[1]) <= a + 1e-9).all():
            from ..dung_chung.nguon_dong_hoc import lay_thong_so_nguon

            sp = lay_thong_so_nguon("v461")
            v_tran, a_tran = np.asarray(sp.safe_motor_rps, float), np.asarray(sp.safe_motor_accel_rps2, float)
        if kw.get("manual_timing"):
            ly = "bạn đang đặt thời gian tay"
        elif not kw.get("use_pvt", True):
            ly = "bạn đã tắt PVT"
        elif ppr != [4000.0] * 6:
            ly = "Vi bước trong bảng khác 4000 xung/vòng; chọn lại Vi bước (PPR) 4000 và Vi bước K6 'Theo chung'"
        elif abs(float(adv.get("pen_d6_mm", 258.0)) - float(L.get("d6", 258.0))) > 1e-6:
            ly = "Đầu bút d6 đã đổi sau khi đưa chữ vào; đưa chữ vào lại từ tab Ghép chữ"
        elif abs(float(adv.get("base_pad_mm", 0.0)) - float(L.get("lot_de", 0.0))) > 1e-6:
            ly = "Lót đế đã đổi sau khi đưa chữ vào; đưa chữ vào lại từ tab Ghép chữ"
        elif adv.get("enable_zvd") or adv.get("topp_ra_45v") or any(float(adv.get(k) or 0.0) for k in ("corner_blend_g2_mm", "pen_delay_mm", "compliance_comp")):
            ly = "bạn đã bật tùy chọn nâng cao của bảng"
        elif (L["v_rps"] > v_tran + 1e-3).any() or (L["a_rps2"] > a_tran * 1.005 + 0.03).any():
            ly = "giới hạn vận tốc/gia tốc trong bảng thấp hơn lịch của tool"
        elif np.abs(L["v0"]).max() >= 32000 or np.abs(L["v1"]).max() >= 32000:
            ly = "lịch của tool vượt mức vận tốc bảng gửi được"
        self.lich_dang_dung = "bảng tự tính: " + ly if ly else "lịch của tool"
        if ly:
            self._ghi_bang("Dùng lịch bảng tự tính vì " + ly + " (có thể giật hơn).")
            return res
        doan = list(tr._pvt_arrays_to_segments(L["dt_slots"], L["dp"], L["v0"], L["v1"], 1.0))
        info = {**(res.get("info") or {}), "optimized_durations": L["thoi_gian"], "phase_points": L["pha"], "velocity_profile": "lịch êm của tool"}
        m = L.get("loc") or {}; so = lambda x, n: f"{float(x):.{n}f}".replace(".", ",")
        self._ghi_bang(f"Dùng lịch êm của tool: {len(doan)} đoạn, {so(L['points'][-1][0], 1)} s." + (f" Viết {so(m['v_viet_mm_s'], 1)} mm/s, nét lệch nhiều nhất {so(m['lech_net_max_mm'], 2)} mm so với đường chữ." if m.get("v_viet_mm_s") else "") +
                       (" v/s, v/s² cao hơn mức an toàn của động cơ thì dùng mức an toàn." if gh is not None and ((np.asarray(gh[0]) < v - 1e-9).any() or (np.asarray(gh[1]) < a - 1e-9).any()) else ""))
        return {**res, "points": list(L["points"]), "segments": [], "pvt_segments": doan, "durations": L["thoi_gian"],
                "auto_durations": L["thoi_gian"], "total_time_s": float(L["points"][-1][0]), "info": info}

    def _ghi_bang(self, t: str) -> None:
        try:
            (self.app._log if self.la_gon() else self.app._note)(t, "TOOL")
        except Exception:
            pass

    @staticmethod
    def _goi_lich(kh: Any) -> Optional[Dict[str, Any]]:
        """Rút từ kế hoạch đã kiểm của tool đúng những gì cần gửi: các đoạn PVT (vận tốc bước/s) và điểm góc khớp."""
        d = ((getattr(kh, "pvt_q46_info", None) or {}).get("q46_dict")) if kh is not None and kh.ok else None
        if not d or kh.nguon_datn != "v461":
            return None
        i8 = lambda x: np.asarray(x, dtype=np.int64)
        v0, v1 = (np.rint(i8(d[k]) / 0.16).astype(np.int64) for k in ("v0_raw", "v1_raw"))
        dt = i8(d["dt_slots"])[:, None] / 400000.0
        tb = i8(d["dp"]) / dt
        dinh_a = np.maximum(np.abs(6 * tb - 4 * v0 - 2 * v1), np.abs(-6 * tb + 2 * v0 + 4 * v1)) / dt
        P = np.asarray(kh.points_goc, float)
        return {"dt_slots": i8(d["dt_slots"]), "dp": i8(d["dp"]), "v0": v0, "v1": v1,
                "points": [tuple(float(x) for x in p) for p in np.column_stack([P[:, 0] - P[0, 0], P[:, 1:7]])],
                "loc": dict((kh.info or {}).get("loc_quy_dao") or {}), "thoi_gian": tuple(float(x) for x in kh.phase_durations_s), "pha": tuple(int(x) for x in kh.phase_points),
                "v_rps": np.abs(np.concatenate([tb, v0, v1])).max(0) / 4000.0, "a_rps2": dinh_a.max(0) / 4000.0}

    def dang_bu_san(self) -> bool:
        """C79: lịch đang nằm trong bảng là lịch đã bù rung sẵn."""
        return bool((self._lich_tool or {}).get("bu_san")) and self.lich_dang_dung == "lịch của tool" and self.giu_chu_cua_tool()

    def doi_lich(self, ke_hoach: Any) -> None:
        """C79: cùng chữ đang có trong bảng, đổi sang lịch khác của tool (gốc hoặc đã cộng phần LQR để chạy LQG). Bảng tính và kiểm lại như bấm TÍNH."""
        if self.dang_chay():
            raise RuntimeError("Bảng đang chạy quỹ đạo: dừng robot trước khi đổi lịch.")
        lich = self._goi_lich(ke_hoach) if self.la_gon() and self._lich_tool else None
        if lich is None:
            raise RuntimeError("Bảng chưa chạy lịch của tool: đưa chữ vào lại từ tab Ghép chữ.")
        cu = self._lich_tool
        self._lich_tool = {**lich, "du_lieu": cu["du_lieu"], "lot_de": cu.get("lot_de", 0.0), "d6": cu.get("d6", 258.0), "gioi_han": cu.get("gioi_han"), "bu_san": bool((ke_hoach.info.get("bu_san") or {}).get("bat"))}
        if self.app.compute_trajectory() is False or self.lich_dang_dung != "lịch của tool":
            ly = self.lich_dang_dung
            self._lich_tool = cu
            self.app.compute_trajectory()
            raise RuntimeError(f"Bảng không nhận lịch này ({ly}). {self.ghi_chu_cuoi()}")

    def dua_quy_dao(self, qd: Any, *, ten: str = "chuoi", ke_hoach: Any = None, lot_de: float = 0.0, d6: float = 258.0, gioi_han: Any = None, **kw_xuat: Any) -> Dict[str, Any]:
        """Ghi QuyDao ra file tạm (có cổng RPY) rồi nạp bằng hàm `_load` gốc của bảng. `ke_hoach`: lịch đã kiểm của tool, robot chạy đúng lịch này."""
        from tich_hop.a_ghep_chu.xuat_excel import xuat_quydao_ra_xlsx

        if self.dang_chay():                                 # kiểm trước khi bỏ lịch cũ: đang chạy thì mọi thứ giữ nguyên
            raise RuntimeError("Bảng đang chạy quỹ đạo: dừng robot trước khi đổi quỹ đạo.")
        THU_MUC_TAM.mkdir(parents=True, exist_ok=True)
        an_toan = "".join(c if c.isalnum() else "_" for c in str(ten))[:40] or "chuoi"
        dest = THU_MUC_TAM / f"quydao_{an_toan}.xlsx"          # C55: chỉ giữ file của chữ đang dùng, chữ mới vào thì bỏ file chữ cũ
        for cu in THU_MUC_TAM.glob("quydao_*.xlsx"):
            if cu != dest:
                try:
                    cu.unlink()
                except OSError:
                    pass                                          # đang mở trong Excel: để lần sau
        res = xuat_quydao_ra_xlsx(qd, dest, **kw_xuat)
        lich, self._lich_tool, self.lich_dang_dung = self._goi_lich(ke_hoach), None, "bảng tự tính"
        ok = self.app.import_trajectory(str(dest)) if self.la_gon() else self.app._load(str(dest))
        if ok is not False and self.la_gon():
            self._du_lieu_tool = self.app.raw_d2
            if lich is not None:
                self._lich_tool = {**lich, "du_lieu": self.app.raw_d2, "lot_de": float(lot_de), "d6": float(d6), "gioi_han": gioi_han}
                self._gan_lich_tool()
            ok = self.app.compute_trajectory()     # nút TÍNH của giao diện gọn
        if ok is False:
            raise RuntimeError(f"Bảng STM32 từ chối quỹ đạo (xem nhật ký bảng). {self.ghi_chu_cuoi()} File: {dest}")
        res = dict(res)
        res["file_tam"] = str(dest)
        res["so_diem_bang"] = self.so_diem()
        res["lich"] = self.lich_dang_dung
        return res

    # -- đóng ---------------------------------------------------------------
    def dong(self) -> None:
        if self.da_dong:
            return
        self.da_dong = True
        _SO_BANG_MO[0] = max(0, _SO_BANG_MO[0] - 1)
        self._go_kenh_lqg()
        try:
            (self.app._on_close if self.la_gon() else self.app._close)()  # ngắt COM của bảng, hủy after, destroy Toplevel
        except Exception:
            try:
                self.win.destroy()
            except Exception:
                pass
        if callable(self._on_dong):
            try:
                self._on_dong()
            except Exception:
                pass
