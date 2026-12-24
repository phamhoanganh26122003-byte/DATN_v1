"""TCP = gốc DH6, +Z6 hướng tới ngòi. Góc XYZ ngoại tại, độ, vector cột."""
import math

import numpy as np

# CHỐT 19/12/2026 07:58 (người dùng): lấy số đo của code v461 làm chuẩn cho đầu bút.
# Bút đồng trục +Z6, TCP = ngòi danh nghĩa tại gốc DH6 (d6 = D6_TCP_OFFSET_MM = 258 mm trong
# nguon_v461/python/modules/thong_so_robot.py). Không dùng cấu hình gá vuông góc trong CAD M2026.
# Vì vậy T_6_but = I: XYZ/RPY của quỹ đạo chính là tư thế khung 6 đưa thẳng vào IK.
T_6_BUT = np.eye(4)
D6_CHUAN_MM = 258.0


def rpy_deg_sang_R(rpy_deg):
    """(...,3) -> (...,3,3), R_base_6 = Rz(yaw) Ry(pitch) Rx(roll)."""
    a = np.asarray(rpy_deg, dtype=float)
    if a.shape[-1:] != (3,):
        raise ValueError("Cần bộ ba roll, pitch, yaw")
    x, y, z = np.radians(a.reshape(-1, 3)).T
    cx, sx, cy, sy, cz, sz = np.cos(x), np.sin(x), np.cos(y), np.sin(y), np.cos(z), np.sin(z)
    R = np.empty((len(x), 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 0, 2] = cz*cy, cz*sy*sx-sz*cx, cz*sy*cx+sz*sx
    R[:, 1, 0], R[:, 1, 1], R[:, 1, 2] = sz*cy, sz*sy*sx+cz*cx, sz*sy*cx-cz*sx
    R[:, 2, 0], R[:, 2, 1], R[:, 2, 2] = -sy, cy*sx, cy*cx
    return R.reshape(a.shape[:-1] + (3, 3))


def R_sang_rpy_deg_lien_tuc(R, truoc=None):
    """Chọn nhánh gần mẫu trước. Tại cực giữ roll, giải yaw từ yaw ∓ roll."""
    a = np.asarray(R, dtype=float)
    if a.ndim not in (2, 3) or a.shape[-2:] != (3, 3):
        raise ValueError("Cần ma trận 3×3 hoặc chuỗi ma trận")
    out = np.empty((a.size // 9, 3))
    prev = None if truoc is None else np.radians(truoc)
    for i, r in enumerate(a.reshape(-1, 3, 3)):
        h = math.hypot(r[0, 0], r[1, 0])
        y = math.atan2(-r[2, 0], h)
        if h < 1e-12:
            x = 0.0 if prev is None else prev[0]
            z = math.atan2(-r[0, 1], r[1, 1]) + (x if y > 0 else -x)
        else:
            x = math.atan2(r[2, 1], r[2, 2])
            z = math.atan2(r[1, 0], r[0, 0])
        cur = np.array([x, y, z])
        if prev is None:
            cur[cur == -math.pi] = math.pi
        else:
            choices = np.array([cur, [x + math.pi, math.pi - y, z + math.pi]])
            choices += math.tau * np.rint((prev - choices) / math.tau)
            cur = choices[np.argmin(np.sum((choices - prev)**2, axis=1))]
        out[i] = prev = cur
    if a.ndim == 2:
        return np.array([math.degrees(v) for v in out[0]])
    return np.degrees(out)


def rpy_d1_deg(R):
    """Giữ cách làm tròn và unwrap của Excel D1 khi không đi qua cực."""
    if np.any(np.hypot(R[:, 0, 0], R[:, 1, 0]) < 1e-9):
        return R_sang_rpy_deg_lien_tuc(R)
    a = np.array([R_sang_rpy_deg_lien_tuc(r) for r in R])
    a[a < math.degrees(-math.pi + 1e-6)] = 180.0  # quy ước D1 cũ sát -180°
    return np.degrees(np.unwrap(np.radians(a), axis=0))


def giay_sang_base(cfg):
    """Trả R, tâm giấy. Trục cục bộ song song base khi giấy phẳng, yaw=0.
    Nghiêng tối thiểu từ +Z tới pháp tuyến rồi xoay quanh pháp tuyến.
    z_offset/dry_run vẫn là dịch chuyển theo Z base do bên gọi áp dụng.
    """
    x, y = cfg["letter_center_robot_mm"]
    z = float(cfg["paper_z_robot_mm"])
    plane = cfg.get("paper_plane") or {}
    R = rpy_deg_sang_R([0, 0, cfg.get("paper_yaw_deg", 0)])
    if plane.get("enabled"):
        a, b, c = (float(plane.get(k, 0)) for k in "abc")
        z = a*x + b*y + c
        n = np.array([-a, -b, 1.0]) / math.hypot(a, b, 1.0)
        K = np.array([[0, 0, n[0]], [0, 0, n[1]], [-n[0], -n[1], 0]])
        R = (np.eye(3) + K + K @ K / (1 + n[2])) @ R
    return R, np.array([x, y, z], dtype=float)
