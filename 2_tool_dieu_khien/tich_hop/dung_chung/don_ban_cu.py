"""C55 (23/12/2026): bỏ các bản cũ do CHÍNH TOOL tạo ra, để máy chỉ còn dữ liệu mới nhất.

Xóa hẳn (không vào thùng rác), chỉ trong 5 chỗ sau và chỉ đúng kiểu tên file tool tự đặt:
  1. `.cache_chu/`                     bộ nhớ đệm chữ, B3x, ILC của các phiên bản trước (tool tính lại được bất cứ lúc nào);
  2. `xu_ly_net_chu/outputs/_cache/`  như trên;
  3. `ket_qua/_tam_bang_stm32/`        file Excel tạm của lần đưa chữ trước, chỉ giữ file mới nhất;
  4. `ket_qua/sao_luu_firmware/`       chỉ giữ bản sao lưu mới nhất (bản nằm trong STM32 ngay trước lần nạp gần nhất).
  5. `ket_qua/so_sanh_rung/`           ảnh và bảng so sánh kiểu cũ (tên có ngày giờ); bản mới mỗi chữ một bộ, ghi đè.
KHÔNG đụng tới: log robot thật (`ket_qua/robot_that`), dữ liệu chữ, mọi file bạn tự đặt vào.
"""
from __future__ import annotations

import re
from pathlib import Path
from typing import Iterable, List, Tuple

TOOL = Path(__file__).resolve().parents[2]
_DEM = re.compile(r"^(?:letter_[0-9a-f]{24}|b3x_v1_V42\.\d_\w+|TL\d+_V\d+_\w[\w.]*|[0-9a-f]{64})\.(?:json|npz)$")
_TAM = re.compile(r"^quydao_\w+\.xlsx$")
_SO_SANH = re.compile(r"^\w+_\d{8}_\d{6}_(?:bang\.csv|tong_quan\.png|vao_ra\.png)$")
_SAO_LUU = re.compile(r"^stm32_\d{8}_\d{6}_[0-9a-f]{8}\.bin$")


def _file(d: Path, mau: "re.Pattern[str]") -> List[Path]:
    return sorted((f for f in d.iterdir() if f.is_file() and mau.match(f.name)), key=lambda f: f.stat().st_mtime) if d.is_dir() else []


def can_bo(tool: Path = TOOL) -> List[Path]:
    """Danh sách file cũ sẽ bỏ."""
    from ..a_ghep_chu.ti_le_chu_viet import _GLYPH_CACHE_VERSION

    dem = tool / ".cache_chu"
    bo = [f for f in _file(dem, _DEM) if not f.name.startswith(_GLYPH_CACHE_VERSION)] + _file(dem / "ilc", _DEM)
    bo += _file(tool / "xu_ly_net_chu" / "outputs" / "_cache", _DEM)
    bo += _file(tool / "ket_qua" / "_tam_bang_stm32", _TAM)[:-1]
    bo += _file(tool / "ket_qua" / "sao_luu_firmware", _SAO_LUU)[:-1]
    return bo + _file(tool / "ket_qua" / "so_sanh_rung", _SO_SANH)


def don(files: Iterable[Path]) -> Tuple[int, int]:
    """Xóa; trả (số file, số byte). File đang bị chương trình khác mở thì để lần sau."""
    n = b = 0
    for f in files:
        try:
            k = f.stat().st_size
            f.unlink()
            n, b = n + 1, b + k
        except OSError:
            pass
    d = TOOL / ".cache_chu" / "ilc"
    try:
        d.rmdir()                                    # chỉ xóa được khi đã rỗng
    except OSError:
        pass
    return n, b


def don_ban_cu() -> str:
    n, b = don(can_bo())
    return f"Đã bỏ {n} file cũ do tool tạo ({b / 1e6:.1f} MB): bộ nhớ đệm chữ, Excel tạm, ảnh so sánh cũ, sao lưu firmware cũ." if n else ""


if __name__ == "__main__":
    print(don_ban_cu() or "Không còn bản cũ nào.")
