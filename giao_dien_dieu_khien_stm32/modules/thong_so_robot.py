# v345
"""Thông số robot dùng chung cho tinh_quy_dao.py, dh_nghich.py và dh_thuan.py.

Chỉ sửa bảng dưới đây: a, d tính bằng mm; alpha và giới hạn khớp tính bằng độ.
Khởi động lại chương trình sau khi sửa để các mô đun đọc giá trị mới.
"""

import math

DEG_TO_RAD = math.pi / 180.0
RAD_TO_DEG = 180.0 / math.pi
HALF_PI_RAD = 0.5 * math.pi
TWO_PI_RAD = 2.0 * math.pi
INV_TWO_PI_RAD = 1.0 / TWO_PI_RAD
INV_DEG_TO_RAD = RAD_TO_DEG
INV_RAD_TO_DEG = DEG_TO_RAD

#                 Khớp 1  Khớp 2  Khớp 3  Khớp 4  Khớp 5  Khớp 6
A_MM =          (   55.0,  320.0,    0.0,    0.0,    0.0,    0.0)
D_MM =          (  130.0,    0.0,    0.0,  360.0,    0.0,  136.0)
ALPHA_DO =      (   90.0,    0.0,   90.0,  -90.0,   90.0,    0.0)
ALPHA_RAD =     tuple(math.radians(x) for x in ALPHA_DO)
Q_MIN_DO =      ( -170.0,    0.0,  -60.0, -180.0, -120.0, -360.0)
Q_MAX_DO =      (  170.0,  150.0,   90.0,  180.0,  120.0,  360.0)
Q_HOME_DO =     (    0.0,   90.0,    0.0,    0.0,  -90.0,    0.0)
Q_HOME_RAD =    tuple(math.radians(x) for x in Q_HOME_DO)
Q_MIN_RAD =     tuple(math.radians(x) for x in Q_MIN_DO)
Q_MAX_RAD =     tuple(math.radians(x) for x in Q_MAX_DO)
Q_SPAN_DO =     tuple(hi - lo for lo, hi in zip(Q_MIN_DO, Q_MAX_DO))
Q_SPAN_RAD =    tuple(hi - lo for lo, hi in zip(Q_MIN_RAD, Q_MAX_RAD))
Q_MID_DO =      tuple(0.5 * (lo + hi) for lo, hi in zip(Q_MIN_DO, Q_MAX_DO))
Q_MID_RAD =     tuple(0.5 * (lo + hi) for lo, hi in zip(Q_MIN_RAD, Q_MAX_RAD))
MICRO_JOG_MIN_DO = 0.001
MANUAL_GRID_DT_S = 0.02
MANUAL_GRID_US = round(MANUAL_GRID_DT_S * 1000000)
MANUAL_GRID_FREQ_HZ = 1.0 / MANUAL_GRID_DT_S
INV_MANUAL_GRID_DT_S = MANUAL_GRID_FREQ_HZ
FIRMWARE_MAX_STEP_HZ = 50000.0
FIRMWARE_MAX_ACCEL_HZ_S = 20000.0
MOTOR_PULSES_PER_REV = 400.0
INV_MOTOR_PULSES_PER_REV = 1.0 / MOTOR_PULSES_PER_REV
FIRMWARE_MAX_MOTOR_RPS = FIRMWARE_MAX_STEP_HZ / MOTOR_PULSES_PER_REV
FIRMWARE_MAX_MOTOR_ACCEL_RPS2 = FIRMWARE_MAX_ACCEL_HZ_S / MOTOR_PULSES_PER_REV
E_SHOULDER_MM = D_MM[1] + D_MM[2]
E_SHOULDER_SQ_MM2 = E_SHOULDER_MM * E_SHOULDER_MM
ABS_E_SHOULDER_MM = abs(E_SHOULDER_MM)
L_FOREARM_MM =  math.hypot(A_MM[2], D_MM[3])
L_FOREARM_SQ_MM2 = A_MM[2] * A_MM[2] + D_MM[3] * D_MM[3]
A2_SQ_PLUS_L3_SQ_MM2 = A_MM[1] * A_MM[1] + L_FOREARM_SQ_MM2
DENOM_2A2L3_MM2 = 2.0 * A_MM[1] * L_FOREARM_MM
INV_2A2L3_MM2 = 1.0 / DENOM_2A2L3_MM2 if DENOM_2A2L3_MM2 > 1e-30 else 0.0
PHI_ELBOW_RAD = math.atan2(D_MM[3], A_MM[2])
R_WRIST_MAX_MM = A_MM[1] + L_FOREARM_MM
R_WRIST_MIN_MM = abs(A_MM[1] - L_FOREARM_MM)
R_WRIST_MAX_SQ_MM2 = R_WRIST_MAX_MM * R_WRIST_MAX_MM
R_WRIST_MIN_SQ_MM2 = R_WRIST_MIN_MM * R_WRIST_MIN_MM
A1_BASE_OFFSET_MM = A_MM[0]
A2_UPPER_ARM_MM = A_MM[1]
D1_BASE_HEIGHT_MM = D_MM[0]
D4_FOREARM_MM = D_MM[3]
D6_TCP_OFFSET_MM = D_MM[5]
R_TCP_MAX_MM = A1_BASE_OFFSET_MM + R_WRIST_MAX_MM + D6_TCP_OFFSET_MM
R_TCP_MAX_SQ_MM2 = R_TCP_MAX_MM * R_TCP_MAX_MM
Z_WRIST_MAX_MM = D1_BASE_HEIGHT_MM + R_WRIST_MAX_MM
Z_WRIST_MIN_MM = D1_BASE_HEIGHT_MM - R_WRIST_MAX_MM
Z_TCP_MAX_MM = Z_WRIST_MAX_MM + D6_TCP_OFFSET_MM
Z_TCP_MIN_MM = Z_WRIST_MIN_MM - D6_TCP_OFFSET_MM
A1_SQ_MM2 = A1_BASE_OFFSET_MM * A1_BASE_OFFSET_MM
A2_SQ_MM2 = A2_UPPER_ARM_MM * A2_UPPER_ARM_MM
D1_SQ_MM2 = D1_BASE_HEIGHT_MM * D1_BASE_HEIGHT_MM
D4_SQ_MM2 = D4_FOREARM_MM * D4_FOREARM_MM
D6_SQ_MM2 = D6_TCP_OFFSET_MM * D6_TCP_OFFSET_MM
Q_HALF_SPAN_DO = tuple(0.5 * sp for sp in Q_SPAN_DO)
Q_HALF_SPAN_RAD = tuple(0.5 * sp for sp in Q_SPAN_RAD)
INV_Q_SPAN_DO = tuple(1.0 / sp for sp in Q_SPAN_DO)
INV_Q_SPAN_RAD = tuple(1.0 / sp for sp in Q_SPAN_RAD)
Q_HOME_COS = tuple(math.cos(x) for x in Q_HOME_RAD)
Q_HOME_SIN = tuple(math.sin(x) for x in Q_HOME_RAD)
ALPHA_COS = tuple(0.0 if a % 360.0 in (90.0, 270.0) else 1.0 if a % 360.0 == 0.0 else -1.0 if a % 360.0 == 180.0 else math.cos(math.radians(a)) for a in ALPHA_DO)
ALPHA_SIN = tuple(0.0 if a % 360.0 in (0.0, 180.0) else 1.0 if a % 360.0 == 90.0 else -1.0 if a % 360.0 == 270.0 else math.sin(math.radians(a)) for a in ALPHA_DO)
DH_TABLE_MM_RAD = tuple(zip(A_MM, D_MM, ALPHA_RAD))
DH_STEP_PARAMS_STD = tuple(zip(ALPHA_COS, ALPHA_SIN, A_MM, D_MM))
Q_MIN_TOL_DO = tuple(x - 1e-12 for x in Q_MIN_DO)
Q_MAX_TOL_DO = tuple(x + 1e-12 for x in Q_MAX_DO)
Q_MIN_TOL_RAD = tuple(x - 1e-12 for x in Q_MIN_RAD)
Q_MAX_TOL_RAD = tuple(x + 1e-12 for x in Q_MAX_RAD)
HOME_WRIST_X_MM = A1_BASE_OFFSET_MM
HOME_WRIST_Y_MM = 0.0
HOME_WRIST_Z_MM = D1_BASE_HEIGHT_MM + A2_UPPER_ARM_MM + D4_FOREARM_MM
HOME_TCP_X_MM = A1_BASE_OFFSET_MM + D6_TCP_OFFSET_MM
HOME_TCP_Y_MM = 0.0
HOME_TCP_Z_MM = HOME_WRIST_Z_MM
HOME_WRIST_POS_MM = (HOME_WRIST_X_MM, HOME_WRIST_Y_MM, HOME_WRIST_Z_MM)
HOME_TCP_POS_MM = (HOME_TCP_X_MM, HOME_TCP_Y_MM, HOME_TCP_Z_MM)
HOME_WRIST_DIST_SQ_MM2 = HOME_WRIST_X_MM * HOME_WRIST_X_MM + HOME_WRIST_Y_MM * HOME_WRIST_Y_MM + HOME_WRIST_Z_MM * HOME_WRIST_Z_MM
HOME_TCP_DIST_SQ_MM2 = HOME_TCP_X_MM * HOME_TCP_X_MM + HOME_TCP_Y_MM * HOME_TCP_Y_MM + HOME_TCP_Z_MM * HOME_TCP_Z_MM
HOME_WRIST_DIST_MM = math.sqrt(HOME_WRIST_DIST_SQ_MM2)
HOME_TCP_DIST_MM = math.sqrt(HOME_TCP_DIST_SQ_MM2)


_STD_ALPHA_DO = (90.0, 0.0, 90.0, -90.0, 90.0, 0.0)
_ZERO_A_INDICES = (2, 3, 4, 5)
_BANG_THONG_SO_STD = (A_MM, D_MM, ALPHA_DO, Q_MIN_DO, Q_MAX_DO, Q_HOME_DO)
_INV_MANUAL_GRID_US = 1.0 / MANUAL_GRID_US
_INV_FIRMWARE_MAX_STEP_HZ = 1.0 / FIRMWARE_MAX_STEP_HZ
_INV_FIRMWARE_MAX_ACCEL_HZ_S = 1.0 / FIRMWARE_MAX_ACCEL_HZ_S
_INV_MICRO_JOG_MIN_DO = 1.0 / MICRO_JOG_MIN_DO
_INV_L_FOREARM_MM = 1.0 / L_FOREARM_MM if L_FOREARM_MM > 1e-30 else 0.0
_INV_A2_UPPER_ARM_MM = 1.0 / A2_UPPER_ARM_MM if A2_UPPER_ARM_MM > 1e-30 else 0.0
_INV_R_WRIST_MAX_MM = 1.0 / R_WRIST_MAX_MM if R_WRIST_MAX_MM > 1e-30 else 0.0
_INV_R_TCP_MAX_MM = 1.0 / R_TCP_MAX_MM if R_TCP_MAX_MM > 1e-30 else 0.0
_INV_HOME_WRIST_DIST_MM = 1.0 / HOME_WRIST_DIST_MM if HOME_WRIST_DIST_MM > 1e-30 else 0.0
_INV_HOME_TCP_DIST_MM = 1.0 / HOME_TCP_DIST_MM if HOME_TCP_DIST_MM > 1e-30 else 0.0
_INV_A1_BASE_OFFSET_MM = 1.0 / A1_BASE_OFFSET_MM if A1_BASE_OFFSET_MM > 1e-30 else 0.0
_INV_D1_BASE_HEIGHT_MM = 1.0 / D1_BASE_HEIGHT_MM if D1_BASE_HEIGHT_MM > 1e-30 else 0.0
_INV_D4_FOREARM_MM = 1.0 / D4_FOREARM_MM if D4_FOREARM_MM > 1e-30 else 0.0
_INV_D6_TCP_OFFSET_MM = 1.0 / D6_TCP_OFFSET_MM if D6_TCP_OFFSET_MM > 1e-30 else 0.0
_INV_FIRMWARE_MAX_MOTOR_RPS = 1.0 / FIRMWARE_MAX_MOTOR_RPS
_INV_FIRMWARE_MAX_MOTOR_ACCEL_RPS2 = 1.0 / FIRMWARE_MAX_MOTOR_ACCEL_RPS2
_INV_A1_SQ_MM2 = 1.0 / A1_SQ_MM2 if A1_SQ_MM2 > 1e-30 else 0.0
_INV_A2_SQ_MM2 = 1.0 / A2_SQ_MM2 if A2_SQ_MM2 > 1e-30 else 0.0
_INV_D1_SQ_MM2 = 1.0 / D1_SQ_MM2 if D1_SQ_MM2 > 1e-30 else 0.0
_INV_D4_SQ_MM2 = 1.0 / D4_SQ_MM2 if D4_SQ_MM2 > 1e-30 else 0.0
_INV_D6_SQ_MM2 = 1.0 / D6_SQ_MM2 if D6_SQ_MM2 > 1e-30 else 0.0
_INV_HOME_WRIST_DIST_SQ_MM2 = 1.0 / HOME_WRIST_DIST_SQ_MM2 if HOME_WRIST_DIST_SQ_MM2 > 1e-30 else 0.0
_INV_HOME_TCP_DIST_SQ_MM2 = 1.0 / HOME_TCP_DIST_SQ_MM2 if HOME_TCP_DIST_SQ_MM2 > 1e-30 else 0.0
_INV_R_WRIST_MAX_SQ_MM2 = 1.0 / R_WRIST_MAX_SQ_MM2 if R_WRIST_MAX_SQ_MM2 > 1e-30 else 0.0
_INV_R_TCP_MAX_SQ_MM2 = 1.0 / R_TCP_MAX_SQ_MM2 if R_TCP_MAX_SQ_MM2 > 1e-30 else 0.0


def kiem_tra(_isfinite=math.isfinite, _len=len, _any=any, _all=all, _zip=zip, _isinstance=isinstance, _tuple=tuple, _bool=bool, _std_alpha=_STD_ALPHA_DO, _zero_a_idx=_ZERO_A_INDICES, _bang_std=_BANG_THONG_SO_STD):
    """Kiểm tra dữ liệu và hình học mà công thức IK hiện tại hỗ trợ."""
    bang = _bang_std if (A_MM is _bang_std[0] and D_MM is _bang_std[1] and ALPHA_DO is _bang_std[2] and Q_MIN_DO is _bang_std[3] and Q_MAX_DO is _bang_std[4] and Q_HOME_DO is _bang_std[5]) else (A_MM, D_MM, ALPHA_DO, Q_MIN_DO, Q_MAX_DO, Q_HOME_DO)
    if _any(_len(hang) != 6 or not _all((not _isinstance(x, _bool) and _isfinite(x)) for x in hang) for hang in bang):
        raise ValueError("Bảng thông số robot: mỗi hàng cần đúng 6 số hữu hạn")
    if _any(lo >= hi for lo, hi in _zip(Q_MIN_DO, Q_MAX_DO)) or _any(sp <= 0.0 for sp in Q_SPAN_DO):
        raise ValueError("Giới hạn khớp: Q_MIN_DO phải nhỏ hơn Q_MAX_DO ở mỗi khớp")
    if _any(not (lo <= qh <= hi) for qh, lo, hi in _zip(Q_HOME_DO, Q_MIN_DO, Q_MAX_DO)):
        raise ValueError("Tư thế Q_HOME_DO phải nằm trong giới hạn khớp [Q_MIN_DO, Q_MAX_DO]")
    if _tuple(ALPHA_DO) != _std_alpha or _any(A_MM[i] != 0 for i in _zero_a_idx) or D_MM[4] != 0:
        raise ValueError("Công thức IK trong dh_nghich.py chỉ hỗ trợ alpha=(90,0,90,-90,90,0), a3..a6=0 và d5=0; cần sửa công thức IK nếu đổi các thông số này")
    if A_MM[1] <= 0 or L_FOREARM_MM <= 0 or R_WRIST_MAX_MM <= R_WRIST_MIN_MM:
        raise ValueError("Công thức IK yêu cầu a2 > 0 và chiều dài cẳng tay > 0")


kiem_tra()
