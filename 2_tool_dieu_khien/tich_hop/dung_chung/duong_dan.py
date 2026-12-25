"""Chỗ để các thư mục nằm cạnh tool trong repo."""
from pathlib import Path

TOOL_ROOT = Path(__file__).resolve().parents[2]                 # 2_tool_dieu_khien
FIRMWARE = TOOL_ROOT.parent / "3_stm32_lqr_lqg"                  # có Core/Inc, Core/Src; build/ chỉ có khi bạn tự biên dịch firmware
