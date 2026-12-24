"""BƯỚC 3 — Lấy đường tim nét (khung xương) và bề rộng nét tại mỗi điểm."""
import cv2
import numpy as np
from chung import PPM


def lam_manh(m: np.ndarray) -> np.ndarray:
    """Làm mảnh Zhang–Suen: ăn dần viền cho tới khi còn đường rộng 1 điểm ảnh."""
    a = np.pad((m > 0).astype(np.uint8), 1)
    while True:
        doi = 0
        for luot in (0, 1):
            p2, p3, p4, p5 = a[:-2, 1:-1], a[:-2, 2:], a[1:-1, 2:], a[2:, 2:]
            p6, p7, p8, p9 = a[2:, 1:-1], a[2:, :-2], a[1:-1, :-2], a[:-2, :-2]
            v = [p2, p3, p4, p5, p6, p7, p8, p9]
            B = sum(x.astype(np.int16) for x in v)
            A = sum(((v[i] == 0) & (v[(i + 1) % 8] == 1)).astype(np.int16) for i in range(8))
            dk = (p2 * p4 * p6 == 0) & (p4 * p6 * p8 == 0) if luot == 0 else (p2 * p4 * p8 == 0) & (p2 * p6 * p8 == 0)
            xoa = (a[1:-1, 1:-1] == 1) & (B >= 2) & (B <= 6) & (A == 1) & dk
            doi += int(xoa.sum())
            a[1:-1, 1:-1][xoa] = 0
        if not doi:
            return a[1:-1, 1:-1] * 255


def xuong_net(m: np.ndarray):
    """Trả (diem_mm Nx2 trên đường tim, ban_kinh_mm N, ảnh khung xương)."""
    x, y, w, h = cv2.boundingRect(m)                               # chỉ xử lý khung chứa chữ cho nhanh
    cat = np.pad(m[y:y + h, x:x + w], 2)
    kc = cv2.distanceTransform(cat, cv2.DIST_L2, 5)                 # khoảng cách tới mép mực = nửa bề rộng
    k = lam_manh(cat)
    v, u = np.nonzero(k)
    anh = np.zeros_like(m)
    anh[y:y + h, x:x + w] = k[2:-2, 2:-2]
    return np.column_stack([u - 2 + x, v - 2 + y]) / PPM, kc[v, u] / PPM, anh
