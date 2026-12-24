"""Đường đầu bút thật sự đi giữa hai điểm tọa độ, tính bằng động học của tay máy.

Tay máy nối các điểm bằng góc khớp chứ không bằng đường thẳng trong không gian, nên giữa hai điểm đầu bút lệch đi một ít.
Cách tính: điểm (X, Y, Z, góc bút) → góc khớp → đường cong bậc 3 theo thời gian → động học thuận → vị trí, hướng đầu bút."""
import numpy as np
from scipy.interpolate import PchipInterpolator


def fallback_robot_curve(a, knots, n_per_knot=20):
    from tich_hop.dung_chung.nguon_mo import dh_nghich, dh_thuan, thong_so_robot as ts
    a, P = np.asarray(a, float), np.asarray(knots["P"], float); R = dh_nghich.rpy_sang_R_nhieu(np.radians(knots["RPY"]))
    Q, loi, nhay = dh_nghich.ik_lien_tuc(R, P, ts.Q_HOME_RAD)
    if loi or nhay:
        return dict(status="FALLBACK_IK_FAILED" if loi else "FALLBACK_IK_BRANCH_JUMP", knots=knots, metrics=None, reason=str((loi or nhay)[0]))
    t = a[:, 6] - a[0, 6] if a.shape[1] > 6 and len(a) == len(P) else np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1) + 1e-6)]
    if not (np.isfinite(t).all() and (np.diff(t) > 0).all()):
        t = np.arange(len(P), dtype=float)                       # chuỗi không có thời gian hợp lệ: coi các điểm cách đều
    duong = PchipInterpolator(t, Q, axis=0)                       # bậc 3, không vọt quá hai điểm hai bên, như lệnh PVT gửi robot
    mau = np.r_[(t[:-1, None] + np.diff(t)[:, None] * np.arange(n_per_knot) / n_per_knot).ravel(), t[-1]]
    q = duong(mau); T, Tn = dh_thuan.fk_batch(q, return_full=True), dh_thuan.fk_batch(Q, return_full=True)
    if np.linalg.norm(Tn[:, :3, 3] - P, axis=1).max() > 0.01:
        return dict(status="FALLBACK_IK_FK_VERIFICATION_FAILED", knots=knots, metrics=None)
    xyz, truc, huong = T[:, :3, 3], T[:, :3, 2], T[:, :3, :3]
    return dict(status="FALLBACK_OFFLINE_JOINT_SPLINE_NOT_PHYSICAL", knots=knots, q_knots_rad=Q, knot_times_s=t, ideal_t_s=mau, firmware_t_s=mau,
                ideal_xyz=xyz, ideal_axis=truc, ideal_R=huong, ideal_q_rad=q, xyz=xyz, axis=truc, R=huong, q_rad=q, fk_knots_xyz=Tn[:, :3, 3],
                phase_times_s=[0.0, float(t[-1]), 0.0], firmware_interpolation="cubic joint spline", provenance={}, axis_frame="T06_Z_HOLDER_TO_TIP",
                calibration_status="PROVISIONAL_NOT_PHYSICAL", source_excel_time_used=True)
