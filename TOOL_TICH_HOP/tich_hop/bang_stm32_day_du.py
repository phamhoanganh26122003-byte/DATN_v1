"""Gộp bảng điều khiển STM32 đầy đủ (`realtime.py`) vào tool tích hợp (C21, 20/12/2026).

- Nạp CHỈ ĐỌC `realtime.py` (không sửa file gốc), tạo `App` trong một `tk.Toplevel` của tool,
  dùng chung một vòng `mainloop` với `app.py`.
- Chọn nguồn theo thứ tự: biến môi trường `TOOL_TICH_HOP_REALTIME_PY` → `configs/bang_stm32.json`
  (`realtime_py`) → `E:\\STM32\\STM32\\python\\realtime.py` (bản v461 người dùng chạy robot thật)
  → `nguon_v461/python/realtime.py` (bản sao v461 kèm tool) → `giao_dien_dieu_khien_stm32/realtime.py` của repo (bản CŨ v460: 400 xung/vòng, DH cũ).
- Nhận diện phiên bản bằng SHA256 của `modules/thong_so_robot.py` so với `nguon_v461` và bản repo.
  Chỉ bản v461 được mở cổng COM thật; bản khác bị KHÓA COM (chỉ xem, giả lập, mô phỏng).
- Một chủ cổng COM: khi tool (Tab 2/4) đang kết nối COM thật thì không mở bảng; khi bảng đang mở
  thì tool khóa nút Kết nối COM thật (xử lý ở `app.py`).
- Đưa quỹ đạo sang bảng: ghi `QuyDao` hiện tại ra file tạm trong `results/_tam_bang_stm32/`
  bằng `xuat_quydao_ra_xlsx` (có cổng RPY đầu bút) rồi gọi đúng hàm nạp `App._load(path)` của
  `realtime.py` → quỹ đạo qua NGUYÊN VẸN mọi bước kiểm của bảng gốc; người dùng không phải xuất/nạp tay.
Không nới ngưỡng nào; không mở COM khi chưa bấm Kết nối trong bảng.
"""
from __future__ import annotations

import hashlib
import importlib.util
import json
import os
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

REPO_ROOT = Path(__file__).resolve().parents[2]
TOOL_ROOT = Path(__file__).resolve().parents[1]
REALTIME_REPO = REPO_ROOT / "giao_dien_dieu_khien_stm32" / "realtime.py"
REALTIME_MAY_V461 = Path(r"E:\STM32\STM32\python\realtime.py")
REALTIME_V461_KEM = TOOL_ROOT / "nguon_v461" / "python" / "realtime.py"  # bản sao chỉ đọc (SHA trong MANIFEST)
CAU_HINH = TOOL_ROOT / "configs" / "bang_stm32.json"
THONG_SO_V461 = TOOL_ROOT / "nguon_v461" / "python" / "modules" / "thong_so_robot.py"
THONG_SO_V460 = REPO_ROOT / "giao_dien_dieu_khien_stm32" / "modules" / "thong_so_robot.py"
THU_MUC_TAM = TOOL_ROOT / "results" / "_tam_bang_stm32"
ENV_REALTIME = "TOOL_TICH_HOP_REALTIME_PY"

_LOCK = threading.RLock()
_MOD_CACHE: Dict[str, Any] = {}
_SO_BANG_MO = [0]  # số bảng đang mở (không đổi nguồn realtime.py khi > 0)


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
        ("config", _doc_cau_hinh()),
        ("may_v461", REALTIME_MAY_V461),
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
    raise FileNotFoundError(f"Không tìm thấy realtime.py (đã thử: {da_thu})")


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


class BangStm32DayDu:
    """Bọc một `realtime.App` trong Toplevel của tool."""

    def __init__(self, master: Any, nguon: Optional[NguonRealtime] = None, on_dong: Any = None) -> None:
        import tkinter as tk

        self.nguon = nguon or tim_realtime()
        self.mod = nap_realtime(self.nguon.path)
        self.win = tk.Toplevel(master)
        self._on_dong = on_dong
        self.da_dong = False
        self.app = self.mod.App(self.win)
        _SO_BANG_MO[0] += 1
        tag = {"v461": "v461", "v460_cu": "BẢN CŨ v460 — KHÓA COM", "khong_ro": "KHÔNG RÕ BẢN — KHÓA COM"}[self.nguon.phien_ban]
        try:
            self.win.title(f"Bảng STM32 đầy đủ ({tag}) · {self.nguon.path}")
        except Exception:
            pass
        if not self.nguon.cho_phep_com:
            self._khoa_com()
        self.win.protocol("WM_DELETE_WINDOW", self.dong)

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
            self.app._note("KHÓA COM: " + ly_do, source="TOOL TÍCH HỢP")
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

    # -- quỹ đạo ------------------------------------------------------------
    def dua_quy_dao(self, qd: Any, *, ten: str = "chuoi", **kw_xuat: Any) -> Dict[str, Any]:
        """Ghi QuyDao ra file tạm (có cổng RPY) rồi nạp bằng hàm `_load` gốc của bảng."""
        from tich_hop.xuat_excel import xuat_quydao_ra_xlsx

        if self.dang_chay():
            raise RuntimeError("Bảng đang chạy quỹ đạo: dừng robot trước khi đổi quỹ đạo.")
        THU_MUC_TAM.mkdir(parents=True, exist_ok=True)
        an_toan = "".join(c if c.isalnum() else "_" for c in str(ten))[:40] or "chuoi"
        dest = THU_MUC_TAM / f"quydao_{an_toan}_{time.strftime('%Y%m%d_%H%M%S')}.xlsx"
        res = xuat_quydao_ra_xlsx(qd, dest, **kw_xuat)
        ok = self.app._load(str(dest))
        if ok is False:
            raise RuntimeError(f"Bảng STM32 từ chối quỹ đạo (xem nhật ký bảng). File: {dest}")
        res = dict(res)
        res["file_tam"] = str(dest)
        res["so_diem_bang"] = len(getattr(self.app, "raw_d2_points", None) or [])
        return res

    # -- đóng ---------------------------------------------------------------
    def dong(self) -> None:
        if self.da_dong:
            return
        self.da_dong = True
        _SO_BANG_MO[0] = max(0, _SO_BANG_MO[0] - 1)
        try:
            self.app._close()  # ngắt COM của bảng, hủy after, destroy Toplevel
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
