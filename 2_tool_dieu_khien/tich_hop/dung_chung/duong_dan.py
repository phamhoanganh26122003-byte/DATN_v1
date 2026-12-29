"""Chỗ để các thư mục nằm cạnh tool."""
from pathlib import Path

TOOL_ROOT = Path(__file__).resolve().parents[2]                 # 2_tool_dieu_khien
FIRMWARE = TOOL_ROOT.parent / "4_stm32" / "firmware_stm32_khu_gon"      # dự án STM32CubeIDE đầy đủ, có build/ENCODER_KHU_GON.bin


def tim_nguon_v461() -> Path:
    """Phần mềm điều khiển robot v461 của Nvtalibaba. Không chép vào thư mục này (giấy phép của họ), tool tự tìm bản đã có trên máy:
    cạnh tool, hoặc trong repo DATN_v1 nằm cùng chỗ với thư mục này. Không thấy thì tool dùng động học tự viết, không nối được robot."""
    con = ("DATN_v1/code/TOOL_TICH_HOP/nguon_v461", "DATN_v1/2_tool_dieu_khien/nguon_v461")
    for p in (TOOL_ROOT / "nguon_v461", *(g / c for g in TOOL_ROOT.parents[1:] for c in con)):
        if (p / "python" / "modules" / "thong_so_robot.py").is_file():
            return p
    return TOOL_ROOT / "nguon_v461"


NGUON_V461 = tim_nguon_v461()
