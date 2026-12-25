"""Số đo và giới hạn của robot (mm, độ, vòng/s). Bảng DH chuẩn: A_i = Rz(q_i)·Tz(d_i)·Tx(a_i)·Rx(alpha_i)."""
import math

A_MM = (55.0, 330.0, 0.0, 0.0, 0.0, 0.0)
D_MM = (134.0, 0.0, 0.0, 373.0, 0.0, 258.0)
ALPHA_DO = (90.0, 0.0, 90.0, -90.0, 90.0, 0.0)
Q_MIN_DO = (-170.0, 30.0, -60.0, -180.0, -120.0, -360.0)
Q_MAX_DO = (170.0, 130.0, 90.0, 180.0, 120.0, 360.0)
Q_HOME_DO = (0.0, 90.0, 0.0, 0.0, -90.0, 0.0)
Q_HOME_RAD = tuple(math.radians(v) for v in Q_HOME_DO)
HOME_TCP_POS_MM = (A_MM[0] + D_MM[3], 0.0, D_MM[0] + A_MM[1] - D_MM[5])      # tay trên thẳng đứng, bút chúc xuống

# Tầm với hình học khi duỗi thẳng hết tay
_TAY = A_MM[1] + D_MM[3] + D_MM[5]
R_TCP_MAX_MM = A_MM[0] + _TAY
Z_TCP_MIN_MM = D_MM[0] - _TAY
Z_TCP_MAX_MM = D_MM[0] + _TAY

GEAR_RATIOS = (18.0, 70.0, 100.0, 33.0, 21.0, 1.0)
MOTOR_PULSES_PER_REV = 4000.0
ENCODER_COUNTS_PER_REV = 4000.0
SAFE_MOTOR_RPS_45V = (4.5, 11.7, 13.9, 11.9, 11.7, 1.5)
SAFE_MOTOR_ACCEL_RPS2_45V = (6.0, 25.0, 30.0, 30.0, 29.0, 4.0)
FIRMWARE_MAX_STEP_HZ = 50000.0
FIRMWARE_MAX_ACCEL_HZ_S = 20000.0
MCU_QUEUE_CAP = 64
