"""Chỗ để các thư mục nằm cạnh tool trong repo."""
from pathlib import Path

TOOL_ROOT = Path(__file__).resolve().parents[2]                 # 2_tool_dieu_khien
_STM32 = TOOL_ROOT.parent / "3_stm32_lqr_lqg"
# Dự án firmware đầy đủ (main.c, build/) ở thư mục con; không có thì dùng phần LQR/LQG ở ngoài.
FIRMWARE = next((p for p in (_STM32 / "firmware_stm32_lqr_lqg", _STM32) if (p / "Core" / "Src" / "main.c").is_file()), _STM32)
