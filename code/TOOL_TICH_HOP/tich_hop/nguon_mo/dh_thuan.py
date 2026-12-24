"""Động học thuận: góc khớp (rad) → vị trí (mm) và hướng đầu bút."""
import numpy as np

from .thong_so_robot import A_MM, ALPHA_DO, D_MM

_CA, _SA = np.round(np.cos(np.radians(ALPHA_DO)), 15), np.round(np.sin(np.radians(ALPHA_DO)), 15)


def _khung(Q):
    """(N,6) rad → (N,6,4,4): khung sau từng khớp, tính trong hệ chân đế."""
    Q = np.atleast_2d(np.asarray(Q, float)); n = len(Q); T = np.empty((n, 6, 4, 4)); truoc = np.tile(np.eye(4), (n, 1, 1))
    for j in range(6):
        c, s, A = np.cos(Q[:, j]), np.sin(Q[:, j]), np.zeros((n, 4, 4))
        A[:, 0, 0], A[:, 0, 1], A[:, 0, 2], A[:, 0, 3] = c, -s * _CA[j], s * _SA[j], A_MM[j] * c
        A[:, 1, 0], A[:, 1, 1], A[:, 1, 2], A[:, 1, 3] = s, c * _CA[j], -c * _SA[j], A_MM[j] * s
        A[:, 2, 1], A[:, 2, 2], A[:, 2, 3], A[:, 3, 3] = _SA[j], _CA[j], D_MM[j], 1.0
        truoc = T[:, j] = truoc @ A
    return T


def fk_all(q):
    """6 góc rad → (7,4,4): khung chân đế rồi khung sau từng khớp."""
    T = np.concatenate([np.eye(4)[None], _khung(q)[0]]); T[np.abs(T) < 1e-12] = 0.0
    return T


def fk_batch(Q_rad, return_full=False):
    """(N,3) vị trí đầu bút; `return_full=True` trả cả ma trận (N,4,4)."""
    T = _khung(Q_rad)[:, 5]
    return T if return_full else T[:, :3, 3]


def fk_tcp_batch(Q_rad, return_rot=False):
    T = _khung(Q_rad)[:, 5]
    return (T[:, :3, :3], T[:, :3, 3]) if return_rot else T[:, :3, 3]


def fk_dual_quaternion_batch(Q_rad):
    R, p = fk_tcp_batch(Q_rad, return_rot=True)
    return {"rot": R, "pos": p}


def jacobian_transpose_wrench_batch(Q_rad, wrench):
    """Mô-men khớp (N·mm) giữ cân bằng lực, mô-men `wrench` = (F, M) đặt ở đầu bút."""
    T = _khung(Q_rad); n = len(T); p6 = T[:, 5, :3, 3]; F, M = np.asarray(wrench, float)[:3], np.asarray(wrench, float)[3:]
    z = np.concatenate([np.tile([[[0.0, 0.0, 1.0]]], (n, 1, 1)), T[:, :5, :3, 2]], axis=1)
    o = np.concatenate([np.zeros((n, 1, 3)), T[:, :5, :3, 3]], axis=1)
    return np.cross(z, p6[:, None] - o) @ F + z @ M


def check_workspace_and_self_collision_batch(Q_rad, r_min=150.0, r_max=850.0, z_min=-50.0, z_max=900.0, min_link_clearance=60.0):
    """Đầu bút trong vùng làm việc; bút và cổ tay cách trụ đế ít nhất `min_link_clearance`."""
    T = _khung(Q_rad); p, w = T[:, 5, :3, 3], T[:, 3, :3, 3]; r = np.hypot(p[:, 0], p[:, 1])
    trong = (r >= r_min) & (r <= r_max) & (p[:, 2] >= z_min) & (p[:, 2] <= z_max)
    xa = np.minimum(r, np.hypot(w[:, 0], w[:, 1])) >= min_link_clearance
    return {"all_in_workspace": bool(trong.all()), "all_no_self_collision": bool(xa.all()), "in_workspace": trong, "no_self_collision": xa}
