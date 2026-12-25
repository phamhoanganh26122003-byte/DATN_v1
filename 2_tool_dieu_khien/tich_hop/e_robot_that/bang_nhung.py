"""C54 (23/12/2026): đặt giao diện điều khiển của DATN_code_goc (realtime_gon.py) ngay trong Tab 5 và đổi tên hiển thị.

- `KhungNhung`: một tk.Frame trả lời đủ các hàm cửa sổ mà giao diện đó gọi (title, minsize, protocol…), nên nó chạy trong tab,
  không cần cửa sổ riêng.
- `doi_ten`: STEP → góc mong muốn, ENCODER/ENC → góc thực tế. Chỉ đổi chữ hiện trên màn hình lúc chạy.
Không chép, không sửa file nào của DATN_code_goc.
"""
from __future__ import annotations

import re
import tkinter as tk
from typing import Any, List, Tuple

_CAP = (("STEP − ENC", "{m} − thực tế"), ("STEP - ENC", "{m} - thực tế"), ("STEP/ENC", "{g} / góc thực tế"))
_NUT = {"ST/ENC: STEP": "Lấy góc: mong muốn", "ST/ENC: ENC": "Lấy góc: thực tế"}
_STEP = re.compile(r"(?<![\w/])(?:STEP(?!\w|/(?:°|s|v|độ|đoạn))|Xung STM32)")          # chừa đơn vị STEP/s, STEP/°
_ENC = re.compile(r"(?<![\w/])(?:ENCODER|ENC|[Ee]ncoder)(?![\w.])")                        # chừa tên file ENCODER.bin, ko_encoder


def _hoa(s: str, i: int, chu: str) -> str:
    """Viết hoa nếu đứng đầu nhãn (kể cả sau dấu chấm tròn của chú giải)."""
    return chu[0].upper() + chu[1:] if not re.search(r"\w", s[:i]) else chu


def doi_ten(s: Any) -> Any:
    if not isinstance(s, str) or not ("STEP" in s or "ENC" in s or "ncoder" in s or "Xung STM32" in s):
        return s
    if s in _NUT:
        return _NUT[s]
    for cu, moi in _CAP:
        i = s.find(cu)
        if i >= 0:
            s = s.replace(cu, moi.format(m=_hoa(s, i, "mong muốn"), g=_hoa(s, i, "góc mong muốn")))
    s = _STEP.sub(lambda m: _hoa(m.string, m.start(), "góc mong muốn"), s)
    return _ENC.sub(lambda m: _hoa(m.string, m.start(), "góc thực tế"), s)


_KHUNG: List[str] = []          # đường dẫn Tk của các khung đang nhúng: chỉ đổi chữ ở widget nằm trong đó
_DA_GAN = [False]


def _trong_khung(w: Any) -> bool:
    p = str(getattr(w, "_w", "") or "")
    return any(p.startswith(k) for k in _KHUNG)


def _do_thi_trong_khung(chu: Any) -> bool:
    """Đồ thị của chính tool (so sánh rung, mô phỏng) giữ nguyên chữ 'encoder'."""
    try:
        fig = chu.figure
        fig = getattr(fig, "figure", None) or fig
        return _trong_khung(fig.canvas.get_tk_widget())
    except Exception:
        return False


def _gan_doi_ten() -> None:
    if _DA_GAN[0]:
        return
    _DA_GAN[0] = True
    goc_opt, goc_title = tk.Misc._options, tk.Wm.wm_title

    def _options(self: Any, cnf: Any, kw: Any = None) -> Tuple[Any, ...]:
        r = goc_opt(self, cnf, kw)
        if _KHUNG and _trong_khung(self):
            r = tuple(doi_ten(v) if i and r[i - 1] in ("-text", "-label") else v for i, v in enumerate(r))
        return r

    def wm_title(self: Any, string: Any = None) -> Any:
        return goc_title(self, doi_ten(string) if _KHUNG and _trong_khung(self) else string)

    tk.Misc._options = _options                                 # type: ignore[method-assign]
    tk.Wm.wm_title = tk.Wm.title = wm_title                     # type: ignore[method-assign]
    try:
        from matplotlib.text import Text

        goc_bo_cuc = Text._get_layout

        def _get_layout(self: Any, *a: Any, **k: Any) -> Any:        # chú giải, tiêu đề đồ thị: đổi lúc vẽ, khi đã biết đồ thị nằm ở đâu
            if _KHUNG:
                moi = doi_ten(self._text)
                if moi != self._text and _do_thi_trong_khung(self):
                    self._text = moi
            return goc_bo_cuc(self, *a, **k)

        Text._get_layout = _get_layout
    except Exception:
        pass                                                    # không có matplotlib thì chỉ thiếu phần đồ thị


class KhungNhung(tk.Frame):
    """Khung nằm trong tab, đóng vai cửa sổ gốc cho giao diện điều khiển."""

    def __init__(self, cha: tk.Misc) -> None:
        super().__init__(cha)
        self._tieu_de = ""
        _gan_doi_ten()
        _KHUNG.append(self._w)

    def destroy(self) -> None:
        if self._w in _KHUNG:
            _KHUNG.remove(self._w)
        super().destroy()

    def title(self, s: Any = None) -> str:
        if s is not None:
            self._tieu_de = str(s)
        return self._tieu_de

    def _bo_qua(self, *_a: Any, **_k: Any) -> str:
        """Kích thước và nút đóng là việc của cửa sổ tool."""
        return ""

    minsize = maxsize = protocol = geometry = resizable = iconbitmap = _bo_qua   # type: ignore[assignment]

    def state(self, *_a: Any) -> str:
        return "normal"
