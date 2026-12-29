"""Nối thư mục này với tool và firmware, để mọi nơi dùng chung MỘT bản mã:
    tich_hop.d_lqr_lqg            mô hình tay máy, hệ số K, L
    tich_hop.b_lap_lich.lq_nhin_truoc   phần LQR nhìn trước của LQG
    4_stm32/…/lqg_rung_khau_v461.c      luật điều khiển C đúng như sẽ nạp"""
import sys
from pathlib import Path

GOC = Path(__file__).resolve().parents[2]
CORE = GOC / "4_stm32" / "firmware_stm32_khu_gon" / "Core"
if str(GOC / "2_tool_dieu_khien") not in sys.path:
    sys.path.insert(0, str(GOC / "2_tool_dieu_khien"))
