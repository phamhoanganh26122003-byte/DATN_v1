"""CHUẨN HỆ QUY CHIẾU ĐẦU BÚT (20/12/2026, theo yêu cầu người dùng: "hệ quy chiếu phải đúng trước").

Một nguồn duy nhất cho mọi phần của tool (IK/FK, Excel, mô phỏng LQG, MATLAB, firmware) và để đối chiếu
mô phỏng Simscape LQR_LQG_Robot_6DOF_v2 (chỉ đọc).

1. Base {0} (hệ của tool/firmware): DH chuẩn A_i = Rz(q_i) Tz(d_i) Tx(a_i) Rx(alpha_i), theta_i = q_i (không offset).
   +Z0 hướng lên dọc trục khớp 1, gốc ở chân đế (khớp 2 cao d1 trên gốc), mm.
2. Đầu bút {B} ≡ khung 6: gốc = gốc DH6, bút đồng trục +Z6 (mũi bút theo +Z6), T_6_B = I.
3. Tư thế đầu bút trong file: (x, y, z) mm trong {0}; (rx, ry, rz) độ với R_0B = Rz(rz) Ry(ry) Rx(rx)
   (cùng quy ước dh_nghich.rpy_sang_R của v461).
4. Mặt giấy: z = 0 trong {0} (giấy phẳng, mặc định); bút chạm giấy khi z <= 0, ấn tối đa 8 mm.
5. World SolidWorks/Simscape của mô phỏng datn: trục Y hướng lên (g = -Y), CÙNG GỐC với {0}:
   p_world = R_WORLD_TU_BASE @ p_base, R_WORLD_TU_BASE = Rx(+90°) (x_W = x_0, y_W = z_0, z_W = -y_0).
   Đã kiểm: chuỗi CAD datn (compute_robot_kinematics.m) = DH ở trên với bộ chiều dài CAD, lệch ≤ 0,001 mm;
   trục bút CAD trùng +Z6 (lệch 1,6e-5°); mũi bút Simscape (offset [0 113 0] mm trên thân bút) trùng p_tcp_cad0.
6. Chiều dài: CHUẨN = bộ v461 người dùng chốt 17/12 (d1=134, d4=373, d6=258). Bộ CAD M2026 trong datn
   (d1=131, d4=365, d6=258.615) chỉ là THAM KHẢO; cùng góc khớp thì mũi bút lệch tới ~8,6 mm.
"""
from __future__ import annotations

import math
from typing import Callable, Dict, Optional, Sequence, Tuple

import numpy as np

from .he_truc import rpy_deg_sang_R

A_MM: Tuple[float, ...] = (55.0, 330.0, 0.0, 0.0, 0.0, 0.0)
D_MM: Tuple[float, ...] = (134.0, 0.0, 0.0, 373.0, 0.0, 258.0)      # d6 đổi được: nguon_dong_hoc.dat_dau_but. Đọc qua module, đừng import tên này
ALPHA_DO: Tuple[float, ...] = (90.0, 0.0, 90.0, -90.0, 90.0, 0.0)
T_6_BUT = np.eye(4)
GIAY_Z_MM = 0.0
AN_BUT_TOI_DA_MM = 8.0

# Bo chieu dai cua mo hinh CAD/Simscape M2026 (tham khao, KHONG phai chuan)
CAD_M2026_A_MM: Tuple[float, ...] = (55.0, 330.0, 0.0, 0.0, 0.0, 0.0)
CAD_M2026_D_MM: Tuple[float, ...] = (131.0, 0.0, 0.0, 365.0, 0.0, 258.615)

R_WORLD_TU_BASE = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])


def fk_dau_but(q_rad, a_mm: Sequence[float] = A_MM, d_mm: Optional[Sequence[float]] = None):
    """q (N,6) rad -> (R_0B (N,3,3), p_0B (N,3) mm). Khung bút = khung 6 (T_6_BUT = I). d_mm trống: chiều dài đang dùng (D_MM)."""
    d_mm = D_MM if d_mm is None else d_mm
    q = np.atleast_2d(np.asarray(q_rad, float)); n = len(q)
    T = np.tile(np.eye(4), (n, 1, 1))
    for j in range(6):
        c, s = np.cos(q[:, j]), np.sin(q[:, j])
        ca, sa = math.cos(math.radians(ALPHA_DO[j])), math.sin(math.radians(ALPHA_DO[j]))
        A = np.zeros((n, 4, 4))
        A[:, 0, 0], A[:, 0, 1], A[:, 0, 2], A[:, 0, 3] = c, -s * ca, s * sa, a_mm[j] * c
        A[:, 1, 0], A[:, 1, 1], A[:, 1, 2], A[:, 1, 3] = s, c * ca, -c * sa, a_mm[j] * s
        A[:, 2, 1], A[:, 2, 2], A[:, 2, 3] = sa, ca, d_mm[j]
        A[:, 3, 3] = 1.0
        T = T @ A
    T = T @ T_6_BUT
    return T[:, :3, :3], T[:, :3, 3]


def base_sang_world(p_base):
    return np.asarray(p_base, float) @ R_WORLD_TU_BASE.T


def world_sang_base(p_world):
    return np.asarray(p_world, float) @ R_WORLD_TU_BASE


def goc_lech_do(Ra, Rb):
    f = np.linalg.norm(np.asarray(Ra) - np.asarray(Rb), axis=(-2, -1))
    return np.degrees(2.0 * np.arcsin(np.clip(f / (2.0 * math.sqrt(2.0)), 0.0, 1.0)))


def kiem_vi_tri(fk_fn: Callable, q_rad, *, don_vi_m: bool = False, he_world: bool = False,
                a_mm=A_MM, d_mm=None) -> float:
    """Lệch vị trí lớn nhất (mm) giữa fk_fn(q) và chuẩn. fk_fn trả (N,3); m hoặc mm; base hoặc world Simscape."""
    p = np.asarray(fk_fn(np.atleast_2d(q_rad)), float) * (1000.0 if don_vi_m else 1.0)
    if he_world:
        p = world_sang_base(p)
    return float(np.linalg.norm(p - fk_dau_but(q_rad, a_mm, d_mm)[1], axis=1).max())


def kiem_tu_the(xyz_mm, rpy_deg, q_rad) -> Dict[str, float]:
    """Một chuỗi (xyz, rpy) có đúng là tư thế đầu bút của q không."""
    R, p = fk_dau_but(q_rad)
    z6 = R[:, :, 2]
    return {"lech_vi_tri_mm": float(np.linalg.norm(p - np.asarray(xyz_mm, float), axis=1).max()),
            "lech_huong_do": float(goc_lech_do(R, rpy_deg_sang_R(np.asarray(rpy_deg, float))).max()),
            "truc_but_xuong": bool((z6[:, 2] < 0).all()),
            "nghieng_max_do": float(np.degrees(np.arccos(np.clip(-z6[:, 2], -1, 1))).max())}
