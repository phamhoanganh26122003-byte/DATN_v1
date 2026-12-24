"""Nơi để thư mục cạnh tool. Tool chạy được ở cả hai bố cục repo:
  • cũ : DATN_v1/TOOL_TICH_HOP  +  DATN_v1/firmware_stm32_lqr_lqg
  • mới: DATN_v1/code/TOOL_TICH_HOP  +  DATN_v1/code/STM32/lqr_lqg_v461
  • dở dang: tool đã vào code/, firmware còn ở gốc DATN_v1 vì Windows đang giữ thư mục (C51)"""
from pathlib import Path

TOOL_ROOT = Path(__file__).resolve().parents[1]


def thu_muc_firmware() -> Path:
    """Thư mục firmware STM32 đang dùng với tool (có Core/ và build/)."""
    cha = TOOL_ROOT.parent
    ung = (cha / "STM32" / "lqr_lqg_v461", cha / "firmware_stm32_lqr_lqg", cha.parent / "firmware_stm32_lqr_lqg")
    return next((p for p in ung if (p / "Core").is_dir()), ung[0])


FIRMWARE = thu_muc_firmware()
