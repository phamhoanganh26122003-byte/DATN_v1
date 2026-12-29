"""C55 (23/12/2026): bỏ các bản cũ do CHÍNH TOOL tạo ra, để máy chỉ còn dữ liệu mới nhất.

Xóa hẳn (không vào thùng rác), chỉ trong 6 chỗ sau và chỉ đúng kiểu tên file tool tự đặt:
  1. `.cache_chu/`                     bộ nhớ đệm chữ, B3x, ILC của các phiên bản trước (tool tính lại được bất cứ lúc nào);
  2. `xu_ly_net_chu/outputs/_cache/`  như trên;
  3. `ket_qua/_tam_bang_stm32/`        file Excel tạm của lần đưa chữ trước, chỉ giữ file mới nhất;
  4. `ket_qua/sao_luu_firmware/`       chỉ giữ bản sao lưu mới nhất (bản nằm trong STM32 ngay trước lần nạp gần nhất).
  5. `ket_qua/so_sanh_rung/`           ảnh và bảng của tab Mô phỏng đã bỏ.
  6. 7 file mã của các tab đã bỏ (BO_MA), người dùng đồng ý xóa ngày 29/12/2026. Chỉ xóa khi nội dung còn đúng bản đó; bạn đã sửa thì giữ lại.
KHÔNG đụng tới: log robot thật (`ket_qua/robot_that`), dữ liệu chữ, mọi file bạn tự đặt vào.
"""
from __future__ import annotations

import hashlib
import re
from pathlib import Path
from typing import Iterable, List, Tuple

TOOL = Path(__file__).resolve().parents[2]
_DEM = re.compile(r"^(?:letter_[0-9a-f]{24}|b3x_v1_V42\.\d_\w+|TL\d+_V\d+_\w[\w.]*|[0-9a-f]{64})\.(?:json|npz)$")
_TAM = re.compile(r"^quydao_\w+\.xlsx$")
_SO_SANH = re.compile(r"^\w+_(?:bang\.csv|tong_quan\.png|vao_ra\.png)$")
_SAO_LUU = re.compile(r"^stm32_\d{8}_\d{6}_[0-9a-f]{8}\.bin$")

BO_MA = {                                             # đường dẫn trong thư mục tool: SHA-256
    "tich_hop/d_lqr_lqg/mo_phong.py": "b83a6e6355d3dbcc306b2fa96301089efe501e12803987c1d6d1da15c8db4acb",
    "tich_hop/d_lqr_lqg/_sim_fast.c": "cc8f55c6606b8c6205764caea79e4d0118525475bd4c32098ab5f0b8c47cc4b4",
    "tich_hop/d_lqr_lqg/so_sanh_rung.py": "fcb4cf04e6b1c458c83a79e8cb5e5dd76e601a1b16a14030dd6b0507f99bf1ee",
    "tich_hop/d_lqr_lqg/lqg_nhin_truoc.py": "8c031f32039ed564867d2dd887b8ea616170f69823c8c76755265c54cad1e00b",
    "tich_hop/d_lqr_lqg/mo_phong_34_chu.py": "c2fbd7dd4612073b68d88504b21bee63a0574c14a666a658bdf17573a79da6d7",
    "tich_hop/d_lqr_lqg/thu_bo_so.py": "b57f7b37d85d753dde992c8042701db3636578424f4dae33b056adc011490913",
    "tich_hop/e_robot_that/thu_so_sanh.py": "ff6560faa9bb0feea3df6e991a6a320c2c9050c54c7fe5de7cecb03d940526c7",
}


def _file(d: Path, mau: "re.Pattern[str]") -> List[Path]:
    return sorted((f for f in d.iterdir() if f.is_file() and mau.match(f.name)), key=lambda f: f.stat().st_mtime) if d.is_dir() else []


def _ma_da_bo(tool: Path) -> List[Path]:
    ra = []
    for ten, sha in BO_MA.items():
        f = tool / ten
        try:
            if hashlib.sha256(f.read_bytes()).hexdigest() == sha:
                ra.append(f)
        except OSError:                                  # không có file: đã xóa rồi
            pass
    return ra


def can_bo(tool: Path = TOOL) -> List[Path]:
    """Danh sách file cũ sẽ bỏ."""
    from ..a_ghep_chu.ti_le_chu_viet import _GLYPH_CACHE_VERSION

    dem = tool / ".cache_chu"
    bo = [f for f in _file(dem, _DEM) if not f.name.startswith(_GLYPH_CACHE_VERSION)] + _file(dem / "ilc", _DEM)
    bo += _file(tool / "xu_ly_net_chu" / "outputs" / "_cache", _DEM)
    bo += _file(tool / "ket_qua" / "_tam_bang_stm32", _TAM)[:-1]
    bo += _file(tool / "ket_qua" / "sao_luu_firmware", _SAO_LUU)[:-1]
    return bo + _file(tool / "ket_qua" / "so_sanh_rung", _SO_SANH) + _ma_da_bo(tool)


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
    for d in (TOOL / ".cache_chu" / "ilc", TOOL / "ket_qua" / "so_sanh_rung"):
        try:
            d.rmdir()                                # chỉ xóa được khi đã rỗng
        except OSError:
            pass
    return n, b


def don_ban_cu() -> str:
    n, b = don(can_bo())
    return f"Đã bỏ {n} file cũ do tool tạo ({b / 1e6:.1f} MB): bộ nhớ đệm chữ, Excel tạm, ảnh so sánh cũ, sao lưu firmware cũ, mã của các tab đã bỏ." if n else ""


if __name__ == "__main__":
    print(don_ban_cu() or "Không còn bản cũ nào.")
