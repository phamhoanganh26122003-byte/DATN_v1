"""Thông số robot: bộ đang dùng ở tool, MATLAB và STM32 (d1 = 134, d4 = 373, d6 = 258 mm).
Mô hình SolidWorks (canh_tay_robot_6dof.SLDASM) vẽ d1 = 131, d4 = 365, d6 = 258,62 mm; kích thước robot thật lấy theo bộ trên.

Chỉ sửa bảng dưới đây: a, d tính bằng mm; alpha và giới hạn khớp tính bằng độ.
File này để tra cứu; tool lấy thông số ở 2_tool_dieu_khien, MATLAB ở b1_tham_so_robot.m. KIEM_TRA.cmd so ba nơi với nhau.
"""

import math

#                 Khớp 1  Khớp 2  Khớp 3  Khớp 4  Khớp 5  Khớp 6
A_MM =          (   55.0,  330.0,    0.0,    0.0,    0.0,    0.0)
D_MM =          (  134.0,    0.0,    0.0,  373.0,    0.0,  258.0)  # d6: từ tâm cổ tay đến mũi lông bút
ALPHA_DO =      (   90.0,    0.0,   90.0,  -90.0,   90.0,    0.0)
Q_MIN_DO =      ( -170.0,    0.0,  -60.0, -180.0, -120.0, -360.0)
Q_MAX_DO =      (  170.0,  150.0,   90.0,  180.0,  120.0,  360.0)


def kiem_tra():
    """Kiểm tra dữ liệu và hình học mà công thức IK hiện tại hỗ trợ."""
    bang = (A_MM, D_MM, ALPHA_DO, Q_MIN_DO, Q_MAX_DO)
    if any(len(hang) != 6 or not all(math.isfinite(x) for x in hang) for hang in bang):
        raise ValueError("Bảng thông số robot: mỗi hàng cần đúng 6 số hữu hạn")
    if any(lo >= hi for lo, hi in zip(Q_MIN_DO, Q_MAX_DO)):
        raise ValueError("Giới hạn khớp: Q_MIN_DO phải nhỏ hơn Q_MAX_DO ở mỗi khớp")
    if tuple(ALPHA_DO) != (90.0, 0.0, 90.0, -90.0, 90.0, 0.0) or any(A_MM[i] != 0 for i in (2, 3, 4, 5)) or D_MM[4] != 0:
        raise ValueError("Công thức IK chỉ hỗ trợ alpha=(90,0,90,-90,90,0), a3..a6=0 và d5=0; cần sửa công thức IK nếu đổi các thông số này")
    if A_MM[1] <= 0 or math.hypot(A_MM[2], D_MM[3]) <= 0:
        raise ValueError("Công thức IK yêu cầu a2 > 0 và chiều dài cẳng tay > 0")


kiem_tra()
