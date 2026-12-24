"""Động học nghịch dạng đóng: 3 trục cổ tay cắt nhau tại tâm khớp 5 nên tách được vị trí (q1–q3) và hướng (q4–q6).

Ký hiệu: w = p − d6·z6 là tâm cổ tay; trong mặt phẳng cánh tay, tay dưới dài a2, tay trên dài d4."""
import math

import numpy as np

from .dh_thuan import _khung
from .thong_so_robot import A_MM, D_MM, Q_MAX_DO, Q_MIN_DO

Q0_MAC_DINH = "0,90,0,0,-90,0"
_QMIN, _QMAX = np.radians(Q_MIN_DO), np.radians(Q_MAX_DO)
_NHAY = math.radians(30.0)                # hai điểm liền nhau mà một khớp đổi quá 30° là đổi nhánh nghiệm, tay sẽ giật


def rpy_sang_R_nhieu(rpy_rad):
    """(N,3) roll, pitch, yaw rad → R = Rz(yaw)·Ry(pitch)·Rx(roll)."""
    r = np.atleast_2d(np.asarray(rpy_rad, float)); (cx, cy, cz), (sx, sy, sz) = np.cos(r).T, np.sin(r).T
    return np.stack([np.stack([cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx], -1),
                     np.stack([sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx], -1),
                     np.stack([-sy, cy * sx, cy * cx], -1)], -2)


def rpy_sang_R(rx, ry, rz):
    return rpy_sang_R_nhieu([[rx, ry, rz]])[0]


def nghiem(R, P):
    """(N,3,3), (N,3) → (N,8,6) rad: 2 vai × 2 khuỷu × 2 cổ tay; nghiệm không tới được là NaN."""
    R, P = np.asarray(R, float).reshape(-1, 3, 3), np.asarray(P, float).reshape(-1, 3); n = len(R); kq = np.full((n, 8, 6), np.nan)
    w = P - D_MM[5] * R[:, :, 2]; a2, d4 = A_MM[1], D_MM[3]; k = 0
    for vai in (0, 1):
        q1 = np.arctan2(w[:, 1], w[:, 0]) + vai * math.pi
        x = np.cos(q1) * w[:, 0] + np.sin(q1) * w[:, 1] - A_MM[0]; y = w[:, 2] - D_MM[0]
        # tâm cổ tay: x = a2·cos q2 + d4·sin(q2+q3); y = a2·sin q2 − d4·cos(q2+q3)
        s3 = (x * x + y * y - a2 * a2 - d4 * d4) / (2 * a2 * d4)
        with np.errstate(invalid="ignore"):
            c3 = np.sqrt(np.where(np.abs(s3) <= 1 + 1e-12, np.maximum(1 - s3 * s3, 0.0), np.nan))
        for khuyu in (1.0, -1.0):
            q3 = np.arctan2(s3, khuyu * c3)
            u, v = a2 + d4 * s3, -d4 * khuyu * c3
            q2 = np.arctan2(y, x) - np.arctan2(v, u)
            T3 = _khung(np.column_stack([q1, q2, q3, np.zeros((n, 3))]))[:, 2, :3, :3]
            M = np.swapaxes(T3, 1, 2) @ R                       # M = R4·R5·R6 với alpha4 = −90°, alpha5 = +90°
            s5 = np.hypot(M[:, 0, 2], M[:, 1, 2])
            for co in (1.0, -1.0):
                q5 = np.arctan2(co * s5, M[:, 2, 2])
                q4 = np.arctan2(co * M[:, 1, 2], co * M[:, 0, 2]); q6 = np.arctan2(co * M[:, 2, 1], -co * M[:, 2, 0])
                kq[:, k] = np.column_stack([q1, q2, q3, q4, q5, q6]); k += 1
    return kq


def _gan(q, goc):
    """Dời từng góc theo bội 360° về gần `goc` nhất."""
    return q - 2 * math.pi * np.round((q - goc) / (2 * math.pi))


def ik_lien_tuc(Rs, Ps, q0):
    """Đi dọc quỹ đạo, mỗi điểm chọn nghiệm trong giới hạn khớp gần điểm trước nhất.
    Trả (Q rad, [(điểm, lý do)], [(điểm, khớp, góc trước, góc sau)])."""
    N = nghiem(Rs, Ps); Q = np.full((len(N), 6), np.nan); loi, nhay = [], []; truoc = np.asarray(q0, float)
    for i, ung in enumerate(N):
        ung = ung[np.isfinite(ung).all(axis=1)]
        if not len(ung):
            loi.append((i, "ngoài tầm với")); continue
        ung = _gan(ung, truoc)
        for dau in (-1, 1):                                  # sát giới hạn thì thử vòng bên kia
            ung = np.where((ung < _QMIN - 1e-9) & (dau > 0), ung + 2 * math.pi, np.where((ung > _QMAX + 1e-9) & (dau < 0), ung - 2 * math.pi, ung))
        duoc = ((ung >= _QMIN - 1e-9) & (ung <= _QMAX + 1e-9)).all(axis=1)
        if not duoc.any():
            loi.append((i, "vượt giới hạn khớp")); continue
        ung = ung[duoc]; q = ung[np.argmin(((ung - truoc) ** 2).sum(axis=1))]
        if i and np.isfinite(Q[i - 1]).all():
            j = int(np.argmax(np.abs(q - Q[i - 1]))); d = abs(float(q[j] - Q[i - 1, j]))
            if d > _NHAY:
                nhay.append((i, j, float(Q[i - 1, j]), float(q[j])))
        Q[i] = truoc = q
    return Q, loi, nhay


def nullspace_joint_limit_avoidance_batch(Q_rad, **_):
    Q = np.atleast_2d(np.asarray(Q_rad, float))
    return {"is_feasible": ((Q >= _QMIN) & (Q <= _QMAX)).all(axis=1)}


def ik_branch_feasibility_and_dwell_margin_batch(R_list, P_list, wrist_sing_thresh=0.01, elbow_sing_thresh=0.01, shoulder_sing_thresh_mm=5.0):
    R, P = np.asarray(R_list, float), np.asarray(P_list, float); q = nghiem(R, P)[:, 0]; w = P - D_MM[5] * R[:, :, 2]
    return {"is_wrist_singular": np.abs(np.sin(q[:, 4])) < wrist_sing_thresh, "is_elbow_singular": np.abs(np.cos(q[:, 2])) < elbow_sing_thresh,
            "is_shoulder_singular": np.hypot(w[:, 0], w[:, 1]) < shoulder_sing_thresh_mm}
