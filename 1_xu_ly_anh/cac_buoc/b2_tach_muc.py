"""BƯỚC 2 — Tách vết mực khỏi giấy: trừ nền sáng không đều → ngưỡng Otsu → bỏ vụn, bỏ vệt sát mép giấy."""
import cv2
import numpy as np
from chung import PPM


def tach_muc(anh: np.ndarray, vun_mm2: float = 6.0) -> np.ndarray:
    """Trả mặt nạ mực 0/255."""
    nho = cv2.resize(anh, None, fx=0.25, fy=0.25, interpolation=cv2.INTER_AREA)
    nen = cv2.medianBlur(cv2.dilate(nho, np.ones((3, 3), np.uint8)), 151 if min(nho.shape) > 151 else 51)
    nen = cv2.resize(nen, anh.shape[::-1], interpolation=cv2.INTER_LINEAR)
    toi = cv2.subtract(nen, anh)                                    # mực = phần tối hơn nền
    toi = cv2.GaussianBlur(toi, (0, 0), 1.0)
    nguong, m = cv2.threshold(toi, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    if nguong < 25:                                                 # giấy trắng, không có mực thật
        m = np.where(toi > 25, 255, 0).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    n, nhan, tk, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
    H, W = m.shape
    ra = np.zeros_like(m)
    lon = max([tk[i, 4] for i in range(1, n)], default=0)
    for i in range(1, n):
        x, y, w, h, s = tk[i]
        cham_mep = x <= 2 or y <= 2 or x + w >= W - 2 or y + h >= H - 2
        if s >= max(vun_mm2 * PPM ** 2, 0.01 * lon) and not cham_mep:
            ra[nhan == i] = 255
    return lap_lo_nho(ra)


def lap_lo_nho(m: np.ndarray, lo_mm2: float = 4.0) -> np.ndarray:
    """Lấp lỗ li ti trong nét (mực xước) nhưng giữ lòng chữ (A, O, B…)."""
    n, nhan, tk, _ = cv2.connectedComponentsWithStats(255 - m, connectivity=4)
    for i in range(1, n):
        if tk[i, 4] < lo_mm2 * PPM ** 2:
            m[nhan == i] = 255
    return m
