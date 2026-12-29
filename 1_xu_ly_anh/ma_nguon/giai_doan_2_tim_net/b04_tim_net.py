"""BƯỚC 4: ảnh giấy → vết mực → đường tim nét (khung xương) và bề rộng nét.

VÀO   03_giay.png
RA    04_muc.png        mặt nạ mực: 255 là mực, 0 là giấy (cùng cỡ ảnh giấy)
      04_tim_net.csv    x_mm, y_mm, be_rong_mm      từng điểm trên đường tim, hệ giấy, chưa có thứ tự

Trừ nền sáng không đều → ngưỡng Otsu → bỏ vụn, lấp lỗ li ti → làm mảnh Zhang–Suen → khoảng cách tới mép mực = nửa bề rộng."""
from pathlib import Path
import cv2
import numpy as np
from ma_nguon.dung_chung.chung import PPM, anh_sang_giay, can, doc_anh, ghi_anh, ghi_csv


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
    """Trả (điểm tim nét mm hệ giấy, bán kính mm)."""
    x, y, w, h = cv2.boundingRect(m)                               # chỉ xử lý khung chứa chữ cho nhanh
    cat = np.pad(m[y:y + h, x:x + w], 2)
    kc = cv2.distanceTransform(cat, cv2.DIST_L2, 5)                 # khoảng cách tới mép mực = nửa bề rộng
    v, u = np.nonzero(lam_manh(cat))
    return anh_sang_giay(np.column_stack([u - 2 + x, v - 2 + y])), kc[v, u] / PPM


def chay(d: Path, chu: str = "") -> dict:
    anh = doc_anh(can(d, "03_giay.png")[0])
    m = tach_muc(anh)
    if not m.any():
        raise ValueError("không thấy mực trên giấy")
    P, r = xuong_net(m)
    ghi_anh(d / "04_muc.png", m)
    ghi_csv(d / "04_tim_net.csv", {"x_mm": P[:, 0], "y_mm": P[:, 1], "be_rong_mm": 2 * r}, 3)
    return {"diem_tim": len(P), "be_rong_trung_vi_mm": round(float(np.median(2 * r)), 1), "rong_x_cao_mm": np.ptp(P, axis=0).round().astype(int).tolist()}
