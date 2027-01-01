"""Bộ LQG đang chạy trong STM32 (C116, đủ 6 khớp): tính K, L từ các trọng số, đọc và ghi lqg_phan_lech_he_so.h, và tính vòng kín để xem trước rung.

Từng khớp, đơn vị xung động cơ, nhịp 1 ms:
    y(k) = d(k) + n(k) + F u + nhiễu đọc           d: lệch chậm (ma sát, võng tải), v: tốc độ của nó; n: rung riêng của động cơ quanh 110 Hz; khớp 2, 4 thêm gợn bước động cơ
                                                   F: xung bù tới encoder thế nào. Khớp 2..5 trễ T ms; khớp 1, 6 driver lọc lệnh bậc hai 80 rad/s (cờ "loc")
    Kalman:  x^ += L (y - C x^ - F u)              L sinh từ W, W_v, W_n, W_g (d, v, n, gợn đổi nhanh chừng nào) và V (sai số đọc encoder)
    LQR:     u(k) = u(k-1) - K [d^; v^; u cũ]      K sinh từ Q (phạt lệch) và R (phạt đổi u)
    Khớp 1: u đi qua bộ chặn dải quanh tần số cả cánh tay lắc quanh trục đế (3,5-6 Hz) rồi mới phát; Kalman nhìn u đã chặn.
Hai phương trình Riccati giải trong `khop`. Bộ số đang nạp nằm ngay trong file .h (dòng chú thích đầu), không lưu ở đâu khác.
Chỉ cần numpy.   python -m tich_hop.d_lqr_lqg.lqg_phan_lech      in K, L của bộ đang nằm trong file .h
"""
from __future__ import annotations

import re
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

FILE_H = Path(__file__).resolve().parents[3] / "4_stm32" / "firmware_stm32_khu_gon" / "Core" / "Inc" / "lqg_phan_lech_he_so.h"
KHOP = (0, 1, 2, 3, 4, 5)                                    # các khớp chạy LQG. Chỉ số bắt đầu từ 0.
O_K, O_L = ("Q", "R"), ("W", "W_v", "W_n", "W_g", "V")       # ô nào sinh K, ô nào sinh L
KHOA_BO = O_K + O_L

THAM_SO: Dict[str, Tuple[float, ...]] = {                    # bộ C116 (chiều 31/12/2026): như C115, dò tiếp khớp 1 trên 10 log với cánh tay lắc
    #            J1     J2     J3     J4     J5     J6
    "bat":     (1,     1,     1,     1,     1,     1),       # 1: khớp này chạy LQG
    "gon":     (0,     2,     0,     2,     0,     0),       # Kalman có thêm gợn bước động cơ. 1: chu kỳ 80 và 40 xung; 2: thêm 20 xung, thôi bù trên khoảng 40 Hz
    "giu_vao": (1,     0,     0,     0,     1,     0),       # 1: giữ phần khử gợn có sẵn trong firmware; 0: bỏ
    "loc":     (1,     0,     0,     0,     0,     1),       # 1: driver lọc lệnh bậc hai (W_DRV, Z_DRV) thay cho trễ T
    "T_d":     (0.0,   0.9,   1.4,   0.9,   0.2,   0.0),     # ms: encoder theo sau vị trí lệnh mà STM32 đọc được (đo trên 10 log 29-31/12; C110 để 2,0; 2,3; 1,6; 0,8 nên LQG kéo khớp trễ thêm 0,6-1,1 ms); khớp "loc" không dùng
    "T":       (19.8,  2.8,   3.1,   2.4,   2.18,  20.0),    # ms: từ lúc yêu cầu xung bù tới lúc encoder thấy; khớp "loc" không dùng
    "W":       (1.65,  0.1,   1.0,   0.0045, 0.22, 0.05),      # xung mỗi ms
    "W_v":     (0.0,   0.0,   0.0,   0.0,   0.0028, 0.0),    # xung mỗi ms², Kalman đoán cả tốc độ lệch; để 0 là không dùng
    "W_g":     (0.0,   0.017, 0.0,   0.012, 0.0,   0.0),     # xung mỗi ms
    "W_n":     (1.7,   0.2,   0.8,   0.04,  0.2,   1.63),     # xung mỗi ms
    "V":       (1.0,   1.0,   1.0,   1.25,  1.0,   1.0),     # xung
    "Q":       (1.0,   1.0,   1.0,   1.0,   1.0,   1.0),
    "R":       (300.0, 6.0,   3000.0, 1000.0, 265.0, 3e4),
    "u_max":   (20.0,  60.0,  20.0,  20.0,  20.0,  3.0),     # xung, phần u_d
    "v_max":   (1.0,   2.0,   1.0,   2.0,   2.0,   0.5),     # xung mỗi ms, phần u_d
    "nguong":  (1.5,   1.5,   1.5,   3.0,   1.5,   1.5),     # xung RMS trên 60 Hz: quá mức này thì khớp đó tự ngắt LQG
    "chet":    (0.6,   0.6,   0.6,   0.6,   0.52,  1.4),      # xung: vùng chết khi làm tròn. Lớn hơn 1: chỉ phát thêm xung khi chắc chắn lệch
    "chan":    (2.6,   0.0,   0.0,   0.0,   0.0,   0.0),     # Hz: tâm bộ chặn dải cho xung bù; 0: không có
}
C115: Dict[str, Tuple[float, ...]] = {                       # đã chạy trên robot 13:29 và 13:31 ngày 31/12: viết hết "hạnh phúc", không lắc
    **THAM_SO, "W": (2.76, 0.1, 1.0, 0.0045, 0.22, 0.05), "W_n": (0.34, 0.2, 0.8, 0.04, 0.2, 1.63), "R": (1000.0, 6.0, 3000.0, 1000.0, 265.0, 3e4), "chan": (3.4, 0.0, 0.0, 0.0, 0.0, 0.0),
}
C114: Dict[str, Tuple[float, ...]] = {                       # bộ trưa 31/12: KHỚP 1 TỰ LẮC 4,4 Hz trên robot (log 13:03). Chỉ giữ để đọc log cũ, không nạp lại
    **THAM_SO, "chan": (0.0,) * 6, "W": (4.4, 0.1, 1.0, 0.0045, 0.22, 0.05), "W_v": (0.001, 0.0, 0.0, 0.0, 0.0028, 0.0), "W_n": (0.24, 0.2, 0.8, 0.04, 0.2, 1.63), "R": (370.0, 6.0, 3000.0, 1000.0, 265.0, 3e4), "chet": (0.52, 0.6, 0.6, 0.6, 0.52, 1.4),
}
C112: Dict[str, Tuple[float, ...]] = {                       # bộ trưa 31/12, firmware C112 và C113
    **C114, "T": (19.8, 2.8, 3.1, 2.4, 1.6, 20.0), "W": (2.76, 0.1, 1.0, 0.0045, 0.25, 0.05), "W_v": (0.0,) * 6, "W_n": (0.34, 0.2, 0.8, 0.04, 0.06, 1.63), "R": (3800.0, 6.0, 3000.0, 1000.0, 2300.0, 3e4), "chet": (1.0, 0.6, 0.6, 0.6, 0.96, 1.4),
}
C111: Dict[str, Tuple[float, ...]] = {                       # bộ sáng 31/12, đã chạy trên robot từ 09:44
    **C112, "W": (2.0, 0.1, 1.0, 0.0045, 0.25, 0.05), "W_n": (0.3, 0.2, 0.8, 0.04, 0.06, 1.63), "R": (2.4e4, 6.0, 3000.0, 1000.0, 2300.0, 3e4), "chet": (1.2, 0.6, 0.6, 0.6, 0.96, 1.4),
}
C110: Dict[str, Tuple[float, ...]] = {                       # bộ tối 30/12, đã chạy trên robot sáng 31/12
    **C111, "T_d": (0.0, 2.0, 2.3, 1.6, 0.8, 0.0), "W": (0.05, 0.35, 0.2, 0.02, 0.1, 0.05), "W_g": (0.0, 0.004, 0.0, 0.012, 0.0, 0.0), "W_n": (0.63, 0.76, 0.55, 0.05, 0.04, 1.63),
    "R": (1e4, 6.07, 3e4, 300.0, 3e4, 3e4), "chet": (1.4, 0.6, 1.4, 0.6, 1.4, 1.4),
}
C105: Dict[str, Tuple[float, ...]] = {                       # bộ 29/12, để đọc log chạy bằng firmware C105
    "bat": (0, 1, 0, 1, 0, 0), "gon": (0, 0, 0, 1, 0, 0), "giu_vao": (1, 0, 0, 0, 1, 1), "loc": (0,) * 6, "T_d": (0.0, 2.0, 2.3, 1.6, 0.8, 0.0), "T": (19.8, 2.8, 3.1, 2.4, 1.6, 20.0),
    "W": (0.30, 0.30, 0.30, 0.05, 0.30, 0.30), "W_v": (0.0,) * 6, "W_g": (0.0, 0.0, 0.0, 0.004, 0.0, 0.0), "W_n": (0.30, 0.30, 0.30, 0.05, 0.30, 0.30), "V": (1.0, 1.0, 1.0, 1.25, 1.0, 1.0),
    "Q": (1.0,) * 6, "R": (1e4, 30.0, 300.0, 300.0, 300.0, 1e6), "u_max": (20.0, 60.0, 40.0, 20.0, 20.0, 0.0), "v_max": (1.0, 2.0, 2.0, 2.0, 2.0, 0.0), "nguong": (1.5, 1.5, 1.5, 3.0, 1.5, 1e6), "chet": (0.6,) * 6, "chan": (0.0,) * 6,
}
C108 = {**C110, "gon": (0, 0, 0, 1, 0, 0), "W_g": (0.0, 0.0, 0.0, 0.012, 0.0, 0.0)}      # bộ C108, C109 (tối 30/12)
C107 = {**C108, "W": (0.05, 0.35, 0.2, 0.05, 0.2, 0.05), "W_g": (0.0, 0.0, 0.0, 0.004, 0.0, 0.0), "R": (1e4, 6.07, 1000.0, 300.0, 1000.0, 3e4), "chet": (1.4, 0.6, 1.4, 0.6, 1.0, 1.4)}      # bộ chiều 30/12, để đọc log chạy bằng firmware C107
C106 = {**C107, "bat": (1, 1, 1, 1, 1, 0), "giu_vao": (1, 0, 0, 0, 1, 1)}      # bộ 30/12 buổi chiều: khớp 6 chưa chạy LQG
KHOANG = {"Q": (0.01, 1e3), "R": (0.1, 1e5), "W": (0.001, 5.0), "W_v": (0.0, 0.5), "W_n": (0.001, 5.0), "W_g": (0.0002, 0.02), "V": (0.2, 20.0)}      # ngoài khoảng này gần như chắc chắn là gõ nhầm; W_g còn vì dự trữ ổn định bên dưới không tính phần gợn
DU_TRU_MIN = (2.0, 2.0, 4.0, 2.0, 2.0, 2.0)                                             # phải tăng độ lợi ít nhất chừng này lần vòng mới mất ổn định (2 lần = 6 dB, mức hay dùng); khớp 3 lấy 4 lần vì đã từng tự dao động
F_N, ZETA_N = 110.0, 0.30                                    # rung riêng của động cơ: đo ở J3 96-127 Hz
W_DRV, Z_DRV, AV = 80.0, 0.75, 0.98                          # driver khớp 1, 6: rad/s, tắt dần (đo trên 12 log 24/12); AV: tốc độ lệch chậm giảm còn chừng này sau mỗi ms
GON_HET, GON_DOC = {1: (3.2, 3.2), 2: (3.2, 1.7, 0.9)}, {1: (1.6, 1.6), 2: (1.6, 2.5, 5.0)}      # gợn chu kỳ 80, 40, 20 xung: thôi bù khi khớp quay tới chừng này xung mỗi ms, bỏ dần với độ dốc này (LQGL_GON_HET, LQGL_GON_DOC)
MUOT = 40                                                    # ms: driver khớp 1, 6 trên robot thật làm mượt lệnh bằng trung bình trượt; chỉ dùng khi tính thử, K, L vẫn tính theo W_DRV, Z_DRV
CHAN_HEP, CHAN_RONG = 0.05, 1.0                              # tắt dần của tử và mẫu bộ chặn dải
# Cánh tay lắc quanh trục khớp 1 trên bộ truyền không cứng: tần số = TAY_F / tầm với (mm). Đo trên log 13:03 ngày 31/12: tầm với 565 mm lắc 3,7 Hz, 450 mm 4,5 Hz, 400 mm 5,0 Hz; sáu log Chạy thường cho cùng con số.
TAY_F, TAY_K, TAY_Z = 1975.0, 0.10, 0.045                    # tay lắc giật lại động cơ: phần giật TAY_K ở tầm với 450 mm (tăng theo bình phương tầm với), tắt dần TAY_Z
TAY_KIEM = [(r, z, k) for r in (330, 390, 450, 520, 600) for z, k in ((0.02, 0.06), (0.035, 0.1), (0.065, 0.2))]      # các trường hợp dùng để kiểm ổn định
NHO, RO, T_ONG = 8, 2e-4, 0.8                                # T_ONG: phần trễ của đường phát xung trong STM32, ms
CAP = (2, 4, 5, 4, 4, 1)                                     # xung bù đổi tối đa mỗi ms trong firmware (CTRL_INJ_CAP_PER_MS, main.c)
MS_B, MS_XS, MS_TRE = (1.46, 11.7, 0.95, 1.3, 1.75, 0.0), (2.0, 16.0, 2.0, 2.0, 2.0, 1.0), (18, 3, 3, 3, 3, 19)   # ma sát đảo chiều khớp 1..5 mà u của tool đã bù sẵn: KL_MS_B, KL_MS_XS, LQGRK_D_REF trong lqg_rung_khau_v461


# ---------------------------------------------------------------- thiết kế
def riccati(A, B, Q, R, lan=60):
    """P = A'PA - A'PB (R + B'PB)^-1 B'PA + Q, giải bằng phép nhân đôi."""
    n = len(A); a, g, h, eye = A.copy(), B @ np.linalg.solve(R, B.T), Q.copy(), np.eye(n)
    for _ in range(lan):
        w = eye + g @ h; v1 = np.linalg.solve(w, a); v2 = np.linalg.solve(w, g).T
        g2 = g + a @ v2 @ a.T; h2 = h + v1.T @ h @ a; a = a @ v1; d = np.abs(h2 - h).max() / np.abs(h2).max(); g, h = (g2 + g2.T) / 2, (h2 + h2.T) / 2
        if d < 1e-13:
            break
    return h


def mo_hinh_rung():
    w = 2 * np.pi * F_N * 1e-3; s = -ZETA_N * w; wd = w * np.sqrt(1 - ZETA_N ** 2); e = np.exp(s); c, n = np.cos(wd), np.sin(wd)
    return np.array([[e * (c - s / wd * n), e * n / wd], [-e * w * w / wd * n, e * (c + s / wd * n)]])


def mo_hinh_loc() -> np.ndarray:
    """Driver lọc lệnh, một bước 1 ms: (vị trí - lệnh, tốc độ mỗi ms) khi lệnh đứng yên."""
    w = W_DRV * 1e-3; s = -Z_DRV * w; wd = w * np.sqrt(1 - Z_DRV ** 2); e = np.exp(s); c, n = np.cos(wd), np.sin(wd)
    return np.array([[e * (c - s / wd * n), e * n / wd], [-e * w * w / wd * n, e * (c + s / wd * n)]])


def bo_chan(f0: float) -> Optional[np.ndarray]:
    """Bộ chặn dải bậc hai tâm f0 (Hz), 1 kHz: [b0, b1, b2, a1, a2]; None nếu f0 = 0."""
    if not f0:
        return None
    w = 2 * np.pi * f0; k = w / np.tan(w * 5e-4); a0 = k * k + 2 * CHAN_RONG * w * k + w * w; g = 2 * w * w - 2 * k * k
    return np.array([k * k + 2 * CHAN_HEP * w * k + w * w, g, k * k - 2 * CHAN_HEP * w * k + w * w, g, k * k - 2 * CHAN_RONG * w * k + w * w]) / a0


def khop(ts: Dict[str, Sequence[float]], j: int) -> Dict[str, Any]:
    """Giải hai phương trình Riccati của khớp j. Kf: L của [d, v, n, n']; kd, kv, kp, ku: K của [d, v, trạng thái driver, u cũ]."""
    T, W, Wv, V, Wn, Q, R = (float(ts[x][j]) for x in ("T", "W", "W_v", "V", "W_n", "Q", "R")); loc = bool(ts["loc"][j]); An = mo_hinh_rung()
    Ak = np.zeros((4, 4)); Ak[0, :2] = 1 - RO, 1; Ak[1, 1] = AV; Ak[2:, 2:] = An; Ck = np.array([[1.0, 0.0, 1.0, 0.0]]); Vv = np.array([[V * V / 12]])
    P = riccati(Ak.T, Ck.T, np.diag([W * W, Wv * Wv, 0.0, Wn * Wn]) + 1e-14 * np.eye(4), Vv); Kf = (P @ Ck.T / (Ck @ P @ Ck.T + Vv)).ravel()
    if Wv == 0:
        Kf[1] = 0.0
    if loc:                                                  # x = [d, v, vị trí driver, tốc độ driver, u(k-1)]
        F = mo_hinh_loc(); n, i0, le = 5, 1, 0.0; A = np.zeros((n, n)); A[2] = 0, 0, F[0, 0], F[0, 1], 1 - F[0, 0]; A[3] = 0, 0, F[1, 0], F[1, 1], -F[1, 0]; A[4, 4] = 1; B = np.array([[0, 0, 1 - F[0, 0], -F[1, 0], 1.0]]).T; C = np.array([[1.0, 0, 1, 0, 0]])
    else:                                                    # x = [d, v, u(k-1), ..., u(k-i0-1)]
        i0, le = int(T), T - int(T); n = 3 + i0; A = np.zeros((n, n)); A[2, 2] = 1; B = np.zeros((n, 1)); B[2] = 1; C = np.zeros((1, n)); C[0, 0] = 1; C[0, 1 + i0] += 1 - le; C[0, 2 + i0] += le
        for i in range(3, n):
            A[i, i - 1] = 1
    A[:2, :2] = Ak[:2, :2]; Rr = np.array([[R]]); P = riccati(A, B, Q * C.T @ C + 1e-10 * np.eye(n), Rr); K = np.linalg.solve(Rr + B.T @ P @ B, B.T @ P @ A).ravel()
    return dict(Kf=Kf, kd=float(K[0]), kv=float(K[1]), kp=K[2:4] if loc else np.zeros(2), ku=K[4:] if loc else K[2:], An=An, i0=i0, le=le, loc=loc, T=T, chan=bo_chan(float(ts["chan"][j])), tay=j == 0)


def _buoc(a: Dict[str, Any], s: np.ndarray, y: float) -> Tuple[np.ndarray, float]:
    """Một nhịp của bộ điều khiển khi chưa chạm giới hạn, chưa làm tròn: tuyến tính theo (s, y)."""
    if a["chan"] is not None:                                # s = [d, v, n, n', driver, u chưa chặn, hai trạng thái bộ chặn]
        b = a["chan"]; x, h, (f1, f2) = s[:4].copy(), s[4:7], s[7:9]; F = mo_hinh_loc(); x = x + a["Kf"] * (y - h[0] - x[0] - x[2]); ud = h[2] - a["kd"] * x[0] - a["kv"] * x[1] - a["kp"] @ h[:2] - a["ku"][0] * h[2]
        u = b[0] * ud + f1; return np.r_[(1 - RO) * x[0] + x[1], AV * x[1], a["An"] @ x[2:], u + F[0, 0] * (h[0] - u) + F[0, 1] * h[1], F[1, 0] * (h[0] - u) + F[1, 1] * h[1], ud, b[1] * ud - b[3] * u + f2, b[2] * ud - b[4] * u], float(u)
    x, h = s[:4].copy(), s[4:]; loc = a["loc"]; F = mo_hinh_loc(); uT = h[0] if loc else h[a["i0"] - 1] * (1 - a["le"]) + h[a["i0"]] * a["le"]
    x = x + a["Kf"] * (y - uT - x[0] - x[2]); du = -a["kd"] * x[0] - a["kv"] * x[1] - (a["kp"] @ h[:2] + a["ku"][0] * h[2] if loc else a["ku"] @ h); u = (h[2] if loc else h[0]) + du
    x = np.r_[(1 - RO) * x[0] + x[1], AV * x[1], a["An"] @ x[2:]]
    return (np.r_[x, u + F[0, 0] * (h[0] - u) + F[0, 1] * h[1], F[1, 0] * (h[0] - u) + F[1, 1] * h[1], u] if loc else np.r_[x, u, h[:-1]]), float(u)


def dap_ung(a: Dict[str, Any], f: Sequence[float]) -> np.ndarray:
    """u / y của riêng bộ điều khiển (nó tự biết u của mình), tại các tần số f (Hz)."""
    n = (7 if a["loc"] else 4 + len(a["ku"])) + (2 if a["chan"] is not None else 0); M = np.zeros((n, n)); h = np.zeros(n)
    for i in range(n):
        M[:, i], h[i] = _buoc(a, np.eye(n)[i], 0.0)
    g, d = _buoc(a, np.zeros(n), 1.0); return np.array([h @ np.linalg.solve(np.exp(2j * np.pi * x * 1e-3) * np.eye(n) - M, g) + d for x in np.asarray(f, float)])


def dong_co(a: Dict[str, Any], f: np.ndarray, them_ms: float = 0.0) -> np.ndarray:
    """Encoder đi theo xung bù thế nào."""
    s = 2j * np.pi * np.asarray(f, float); return (W_DRV ** 2 / (s * s + 2 * Z_DRV * W_DRV * s + W_DRV ** 2) * np.exp(-s * 1e-3) if a["loc"] else np.exp(-s * a["T"] * 1e-3)) * np.exp(-s * them_ms * 1e-3)


def dong_co_co_tay(f: np.ndarray, tam: float, tat: float, giat: float) -> np.ndarray:
    """Khớp 1 thật: driver làm mượt lệnh MUOT ms, cánh tay (tầm với tam mm) lắc và giật lại động cơ."""
    s = 2j * np.pi * np.asarray(f, float); w = 2 * np.pi * TAY_F / tam; q = np.exp(-s * 1e-3)
    return (1 - q ** MUOT) / (MUOT * (1 - q)) * q * (1 - giat * (tam / 450.0) ** 2 * s * s / (s * s + 2 * tat * w * s + w * w))


def du_tru(a: Dict[str, Any]) -> Tuple[float, float]:
    """(phải tăng độ lợi lên mấy lần thì vòng mới mất ổn định, độ lợi ở 110 Hz). Lấy trường hợp xấu nhất của hai kiểu động cơ:
      1. rung riêng nhẹ 85-135 Hz, tắt dần 0,028, trễ thêm tới 1,5 ms;
      2. driver cộng hưởng 100-130 Hz, tắt dần 0,2-0,3;
      3. riêng khớp 1: cả cánh tay lắc 3,3-6 Hz tùy tầm với (TAY_KIEM). C114 không tính trường hợp này nên robot tự lắc; tính vào thì C114 chỉ còn 0,2 lần.
    Kiểm bằng robot thật: luật C103 của khớp 3 (29/12 tự dao động 118-121 Hz) cho 0,46 lần ở kiểu 1 và 0,69 lần ở kiểu 2, tức dưới 1."""
    f = np.unique(np.r_[np.geomspace(0.05, 60, 500), np.linspace(60, 160, 1000), np.linspace(160, 490, 300), np.linspace(2.5, 8, 551) if a["tay"] else []]); C = dap_ung(a, f); s = 2j * np.pi * f; tot = np.inf; P = []
    for them in (0.0, 1.5):
        P.append(dong_co(a, f, them)); P += [P[-1] * (0.8 + 0.2 * w * w / (s * s + 0.056 * w * s + w * w)) for w in 2 * np.pi * np.array([85, 95, 105, 115, 125, 135.0])]
    P += [dong_co(a, f) * w * w / (s * s + 2 * z * w * s + w * w) * np.exp(s * 2 * z / w) for w in 2 * np.pi * np.array([100, 110, 120, 130.0]) for z in (0.2, 0.25, 0.3)]
    P += [dong_co_co_tay(f, *x) for x in TAY_KIEM] if a["tay"] else []
    for p in P:
        L = C * p; q = np.flatnonzero(np.sign(L.imag[1:]) != np.sign(L.imag[:-1])); re = L.real[q] - L.imag[q] * (L.real[q + 1] - L.real[q]) / (L.imag[q + 1] - L.imag[q]); re = re[re > 0]; tot = min(tot, 1 / re.max()) if len(re) else tot
    return float(tot), float(abs(dap_ung(a, [110.0])[0]))


def con_lai(a: Dict[str, Any], f: Sequence[float]) -> np.ndarray:
    """Lệch tần số f còn lại mấy phần sau khi bù; lớn hơn 1 là rung mạnh thêm."""
    return np.abs(1 / (1 - dap_ung(a, f) * dong_co(a, np.asarray(f, float))))


def tinh(ts: Dict[str, Sequence[float]]) -> List[Dict[str, Any]]:
    return [khop(ts, j) for j in range(6)]


def kiem_bo(ts: Dict[str, Sequence[float]]) -> str:
    """Lý do không được dùng bộ số này; rỗng là được. Số nằm trong khoảng nhưng vòng kém chắc cũng bị chặn."""
    for j in KHOP:
        for k in KHOA_BO:
            if k == "W_g" and not ts["gon"][j] or k == "W_v" and ts["gon"][j]:
                continue
            x, (a, b) = float(ts[k][j]), KHOANG[k]
            if not a <= x <= b:
                return f"khớp {j + 1}: {k} = {x:g} nằm ngoài khoảng {a:g} đến {b:g}".replace(".", ",")
        if not ts["bat"][j]:
            continue
        a = khop(ts, j)
        if not (np.isfinite(a["Kf"]).all() and np.isfinite(a["ku"]).all()):
            return f"khớp {j + 1}: không giải được K, L"
        g = du_tru(a)[0]
        if g < DU_TRU_MIN[j]:
            return f"khớp {j + 1}: dự trữ ổn định chỉ {g:.1f} lần, cần ít nhất {DU_TRU_MIN[j]:g}".replace(".", ",") + ". Tăng R hoặc V, hoặc giảm W"
    return ""


# ---------------------------------------------------------------- file .h
def chu_h(ts: Dict[str, Sequence[float]]) -> str:
    ra = tinh(ts); f = lambda x: f"{float(x):.8g}" + ("" if any(c in f"{float(x):.8g}" for c in ".e") else ".0") + "f"; dong = []
    for j, a in enumerate(ra):
        ku = list(a["ku"]) + [0.0] * (NHO - len(a["ku"])); w2 = (ts['W'][j] ** 2, ts['W_g'][j] ** 2, ts['W_n'][j] ** 2); m = lambda v: "{" + ", ".join(f(x) for x in v) + "}"
        dong.append(f"    {{ {ts['bat'][j]}u, {ts['gon'][j]}u, {ts['giu_vao'][j]}u, {ts['loc'][j]}u, {a['i0']}u, {int(ts['T_d'][j])}u, {f(a['le'])}, {f(ts['T_d'][j] - int(ts['T_d'][j]))}, {m(a['Kf'])}, {m(w2)}, {f(ts['V'][j] ** 2 / 12)}, "
                    f"{f(a['kd'])}, {f(a['kv'])}, {m(a['kp'])}, {m(ku)}, {f(ts['v_max'][j])}, {f(ts['u_max'][j])}, {f(ts['nguong'][j])}, {f(ts['chet'][j])} }}, /* J{j + 1} */")
    An = ra[0]["An"]; ch = ra[0]["chan"]; ch = np.array([1.0, 0, 0, 0, 0]) if ch is None else ch
    return f"""/* TỰ SINH bởi tool: tab Điều khiển robot, nút K, L (lqg_phan_lech.py). Đừng sửa tay.
 * J1..J6: W = {ts['W']}, W_v = {ts['W_v']}, W_g = {ts['W_g']}, W_n = {ts['W_n']}, V = {ts['V']},
 *         Q = {ts['Q']}, R = {ts['R']}, T (ms) = {ts['T']}, T_d = {ts['T_d']}, chan = {ts['chan']}
 * rung riêng động cơ: {F_N:g} Hz, tắt dần {ZETA_N:g} */
#ifndef LQG_PHAN_LECH_HE_SO_H
#define LQG_PHAN_LECH_HE_SO_H
#include <stdint.h>
#define LQGL_NHO {NHO}u
/* thông cao bậc 2, 60 Hz và trung bình trượt 50 ms, để canh xung bù dao động */
#define LQGL_CR_B0 0.7656f
#define LQGL_CR_A1 (-1.47548044f)
#define LQGL_CR_A2 0.58691951f
#define LQGL_CR_LOC 0.0198f
#define LQGL_CR_CHO 60u
#define LQGL_T_ONG {f(T_ONG)} /* ms: trễ của đường phát xung trong STM32 */
#define LQGL_2PI_80 0.078539816f
/* khớp 1: chặn dải quanh {ts['chan'][0]:g} Hz cho xung bù (cánh tay lắc 3,5..6 Hz tùy tầm với): b0, b1, b2, a1, a2 */
static const float LQGL_CHAN1[5] = {{{', '.join(f(x) for x in ch)}}};
typedef struct {{
    uint8_t bat, gon, giu_vao, loc, tre, dc; /* chạy LQG; Kalman có gợn (1: 80, 40 xung; 2: thêm 20 xung); giữ phần bù có sẵn; driver lọc lệnh; phần nguyên của T, T_d */
    float le, dl;              /* phần lẻ của T, T_d */
    float kf[4];               /* K_f không gợn: d, v, n, n' */
    float w2[3], vv;           /* W^2 của d, gợn, n; V^2/12: cho Kalman có gợn */
    float kd, kv, kp[2], ku[LQGL_NHO]; /* K: d, v, driver (vị trí, tốc độ), u(k-1), u(k-2), ... */
    float v_max, u_max, nguong; /* giới hạn đổi mỗi ms, giới hạn u, ngưỡng tự ngắt */
    float chet;                /* xung: u lệch khỏi số xung đang phát quá mức này mới phát thêm */
}} lqgl_hs_t;
#define LQGL_AV {f(AV)} /* v còn lại sau mỗi ms */
/* driver khớp 1, 6 lọc lệnh bậc hai {W_DRV:g} rad/s, tắt dần {Z_DRV:g}: một bước 1 ms */
static const float LQGL_FL[4] = {{{', '.join(f(x) for x in mo_hinh_loc().ravel())}}};
static const float LQGL_AN[4] = {{{', '.join(f(x) for x in An.ravel())}}};
static const lqgl_hs_t LQGL_HS[6] = {{
{chr(10).join(dong)}
}};
#endif
"""


def doc_h(duong: Optional[Path] = None) -> Dict[str, Tuple[float, ...]]:
    """Bộ trọng số ghi trong file .h (dòng chú thích do chính `chu_h` ghi) cùng các cờ và giới hạn trong bảng. Không có file .h (bản tải từ GitHub) thì trả bộ gốc."""
    p = Path(duong or FILE_H)
    if not p.is_file():
        return {k: tuple(v) for k, v in THAM_SO.items()}
    s = p.read_text(encoding="utf-8"); ts: Dict[str, Tuple[float, ...]] = {}
    for k in ("W", "W_v", "W_g", "W_n", "V", "Q", "R", "T", "T_d", "chan"):
        m = re.search(r"(?<![\w])" + k + r"(?: \(ms\))? = \(([^)]*)\)", s)
        if m is None and k == "chan":                        # file .h trước C115
            ts[k] = (0.0,) * 6; continue
        if m is None or len(m.group(1).split(",")) != 6:
            raise ValueError(f"{p.name}: không đọc được {k}")
        ts[k] = tuple(float(x) for x in m.group(1).split(","))
    hang = re.findall(r"^\s*\{ (\d)u, (\d)u, (\d)u, (\d)u, .*\}, ([\d.e+-]+)f, ([\d.e+-]+)f, ([\d.e+-]+)f, ([\d.e+-]+)f \}, /\* J\d \*/", s, re.M)
    if len(hang) != 6:
        raise ValueError(f"{p.name}: bảng hệ số không đủ 6 khớp")
    for i, k in enumerate(("bat", "gon", "giu_vao", "loc")):
        ts[k] = tuple(int(h[i]) for h in hang)
    for i, k in enumerate(("v_max", "u_max", "nguong", "chet"), 4):
        ts[k] = tuple(float(h[i]) for h in hang)
    if chu_h(ts).split("#ifndef", 1)[1] != s.replace("\r\n", "\n").split("#ifndef", 1)[1]:
        raise ValueError(f"{p.name}: K, L trong bảng không khớp với các trọng số ghi ở đầu file (file bị sửa tay?)")
    return ts


def ghi_h(ts: Dict[str, Sequence[float]], duong: Optional[Path] = None) -> bool:
    """Ghi bộ số vào file .h; trả False nếu file đã đúng bộ này rồi (không ghi lại)."""
    ly = kiem_bo(ts)
    if any(ts["chan"][1:]):
        ly = ly or "bộ chặn dải mới chỉ có ở khớp 1"
    if ly:
        raise ValueError(ly)
    p = Path(duong or FILE_H); moi = chu_h(ts)
    if not p.parent.is_dir():
        raise FileNotFoundError(f"không có thư mục {p.parent}: bản này không kèm mã STM32 nên không ghi được bộ số")
    if p.is_file() and p.read_text(encoding="utf-8").split("#ifndef", 1)[1] == moi.split("#ifndef", 1)[1]:
        return False
    with p.open("w", encoding="utf-8", newline="\n") as fh:
        fh.write(moi)
    return True


# ---------------------------------------------------------------- vòng kín
def _tre(u: np.ndarray, T: float) -> np.ndarray:
    """u(k - T), T có phần lẻ thì nội suy thẳng giữa hai mẫu."""
    i, le = int(T), T - int(T); a = np.r_[np.zeros(i), u[:len(u) - i]] if i else u; return a * (1 - le) + np.r_[0.0, a[:-1]] * le


def toi_encoder(u: np.ndarray, j: int, ts: Dict[str, Sequence[float]], tam: Optional[np.ndarray] = None) -> np.ndarray:
    """Xung bù u (mỗi ms một số) hiện ra ở encoder thế nào: trễ T ms; khớp 1, 6: driver làm mượt lệnh bằng trung bình trượt MUOT ms (đo từ log 30/12), khác một chút với bộ lọc bậc hai mà K, L dùng.
    tam (mm, mỗi ms một số; chỉ dùng cho khớp 1): tính cả cánh tay lắc giật lại động cơ."""
    if not ts["loc"][j]:
        return _tre(u, ts["T"][j])
    c = np.r_[np.zeros(MUOT + 1), np.cumsum(np.asarray(u, float))]; v = ((c[MUOT:] - c[:-MUOT]) / MUOT)[:len(u)]
    if j or tam is None:
        return v
    ra = v.copy(); p = xs = v0 = 0.0
    for i, (x, r) in enumerate(zip(v.tolist(), np.maximum(tam, 200.0).tolist())):
        w = 2 * np.pi * TAY_F / r; dv = (x - v0) * 1e3; v0 = x; p += 1e-3 * (-2 * TAY_Z * w * (p - dv) - w * w * xs); xs += 1e-3 * (p - dv); ra[i] = x + TAY_K * (r / 450.0) ** 2 * xs
    return ra


def ma_sat_da_bu(X: np.ndarray, j: int = 1) -> np.ndarray:
    """lqgrk_da_bu_san() của STM32: phần lệch do ma sát đảo chiều của khớp j mà đường lệnh chế độ 4 đã bù sẵn (xung). X: vị trí lệnh, xung, mỗi ms."""
    z = 0.0; ra = np.zeros(len(X)); X = np.rint(X); dx = np.diff(X, prepend=X[:1])
    for i, a in enumerate(dx):
        if a:
            c = 1.0 if a > 0 else -1.0; b = max(0.0, max(0.0, 1 - c * z) ** .5 - abs(a) / (2 * MS_XS[j])); z = c * (1 - b * b)
        ra[i] = z
    v = -MS_B[j] * np.r_[np.zeros(MS_TRE[j]), ra[:-MS_TRE[j]]]; return np.trunc(v + np.where(v < 0, -.5, .5))


def nhieu_ngoai(e: np.ndarray, X: np.ndarray, j: int, ts: Dict[str, Sequence[float]], moc: np.ndarray, da_bu: Optional[np.ndarray] = None, tam: Optional[np.ndarray] = None) -> Tuple[np.ndarray, np.ndarray, float]:
    """Log chạy LQG: (lệch khi không có xung bù, xung bù mỗi ms, sai số tính lại). moc: xung bù robot ghi trong log, 7 ms một số, chỗ không có là NaN.
    Giữa hai mốc thì tính lại xung bù từ encoder bằng đúng phép tính của STM32 rồi nắn theo hai mốc; sau đó lấy e đo được trừ phần đó, trễ T.
    Sai số: RMS (xung) của mức phải nắn thêm sau mỗi 7 ms. ts phải là bộ số robot đã dùng lúc chạy log."""
    if ts["giu_vao"][j]:                                     # khớp 1, 5: số trong log gồm cả phần khử gợn có sẵn, nên chỉ tính lại phần của LQG, phần kia coi như thuộc lệch không bù
        u = vong_kin(e, X, j, ts, da_bu, np.full(len(e), np.nan))["u"]; return np.asarray(e, float) - toi_encoder(u, j, ts, tam), u, 0.0
    u = vong_kin(e, X, j, ts, da_bu, moc)["u"]; i = np.flatnonzero(np.isfinite(moc)); c = np.asarray(moc)[i] - u[i]; u = u + np.interp(np.arange(len(u)), i, c)
    return np.asarray(e, float) - toi_encoder(u, j, ts, tam), u, float(np.sqrt(np.mean(np.diff(c) ** 2)))


def vong_kin(d: np.ndarray, X: np.ndarray, j: int, ts: Dict[str, Sequence[float]], da_bu: Optional[np.ndarray] = None, _moc: Optional[np.ndarray] = None, tam: Optional[np.ndarray] = None) -> Dict[str, Any]:
    """Chạy đúng phép tính của lqg_phan_lech() trong STM32 cho một khớp, trên lệch không bù d (xung, mỗi ms một số) và vị trí lệnh X (xung).
    Động cơ: xung bù tới encoder như `toi_encoder`. da_bu: phần `ma_sat_da_bu` khi đường lệnh đã cộng u của tool.
    Trả e (xung, sau khi bù), u (xung bù), tu_ngat. _moc (chỉ `nhieu_ngoai` dùng): d đã là e đo được, chỉ tính lại u; Kalman nhìn xung bù robot thật sự đã phát."""
    if not ts["bat"][j]:
        return {"e": np.asarray(d, float).copy(), "u": np.zeros(len(d)), "tu_ngat": False}
    a = khop(ts, j); An, i0, le, loc = a["An"], a["i0"], a["le"], a["loc"]; ch1 = None if a["chan"] is None else [float(x) for x in a["chan"]]; c1 = c2 = tp = txs = tq = 0.0; rt = None if j or tam is None else np.maximum(tam, 200.0).tolist(); n = len(d); d = [float(x) for x in d]; tr = [0.0] * n if da_bu is None else [float(x) for x in da_bu]; X = [int(x) for x in np.rint(X)]
    gon = int(ts["gon"][j]); dc, dl = int(ts["T_d"][j]), ts["T_d"][j] - int(ts["T_d"][j]); kd, kv, ku = a["kd"], a["kv"], [float(x) for x in a["ku"]]; kp0, kp1 = (float(x) for x in a["kp"]); f0, f1, f2, f3 = (float(x) for x in mo_hinh_loc().ravel()); lx0 = lx1 = lu0 = lu1 = dv = dv1 = vd = 0.0
    um, vm, ng2 = float(ts["u_max"][j]), float(ts["v_max"][j]), float(ts["nguong"][j]) ** 2; cap = CAP[j]; ch = float(ts["chet"][j]); p80 = 2 * np.pi / 80
    m2 = 2 * (gon + 1) if gon else 0; hv = np.arange(m2 // 2); hv = 2.0 ** hv; het, doc = (np.array(q.get(gon, ())) for q in (GON_HET, GON_DOC)); cs = lambda p: np.c_[np.cos(hv * p), np.sin(hv * p)].ravel(); ig = np.arange(1, m2 + 1)      # gợn chu kỳ 80, 40 (và 20) xung
    nx = m2 + 3; x = np.zeros(nx); Pm = np.diag([1.0] + [4.0] * m2 + [.1, .1]); A = np.eye(nx); A[-2:, -2:] = An; w2 = np.array([ts["W"][j] ** 2] + [ts["W_g"][j] ** 2] * m2 + [0.0, ts["W_n"][j] ** 2]); vv = ts["V"][j] ** 2 / 12
    x0 = x5 = x6 = 0.0; k0, kv0, k1, k2 = (float(v) for v in a["Kf"]); a0, a1, a2, a3 = (float(v) for v in An.ravel())
    us, uo = [0.0] * NHO, [0.0] * NHO; cu = [X[0]] * NHO; phat = [0.0] * (n + 1); ra_e, ra_u = np.empty(n), np.zeros(n); h = yc = 0; nl = hp1 = hp2 = tran = buoc = 0.0; du_moc = 0.0; dem = 0; cat = False
    for i in range(n):
        if loc:                                              # driver khớp 1, 6
            dv0 = dv; dv += ((phat[i - 1] if i else 0.0) - (phat[i - 1 - MUOT] if i > MUOT else 0.0)) / MUOT
            if rt:                                           # cánh tay lắc giật lại động cơ
                w = 2 * np.pi * TAY_F / rt[i]; vv_ = (dv - dv0) * 1e3; tp += 1e-3 * (-2 * TAY_Z * w * (tp - vv_) - w * w * txs); txs += 1e-3 * (tp - vv_); tq = TAY_K * (rt[i] / 450.0) ** 2 * txs
        uT0 = phat[i - i0] if i >= i0 else 0.0; uT1 = phat[i - i0 - 1] if i > i0 else 0.0; e = d[i] if _moc is not None else d[i] + (dv + tq if loc else uT0 * (1 - le) + uT1 * le); ra_e[i] = e; ye = float(np.floor(e + .5)) - tr[i]; xi = X[i]
        if i == 0:
            x0 = x[0] = ye; continue
        if loc:                                              # trừ độ chậm bình thường của driver
            c = lx0 - (xi - X[i - 1]); lx0, lx1 = f0 * c + f1 * lx1, f2 * c + f3 * lx1
        cu = [xi] + cu[:-1]; y = ye - lx0 if loc else ye + (xi - cu[dc]) * (1 - dl) + (xi - cu[dc + 1]) * dl; v = .25 * (xi - cu[4]); av = abs(v); us = [yc + du_moc] + us[:-1]
        if loc:
            c = lu0 - us[0]; lu0, lu1 = us[0] + f0 * c + f1 * lu1, f2 * c + f3 * lu1
        nu = y - (lu0 if loc else us[i0 - 1] * (1 - le) + us[i0] * le)
        if gon:
            C = np.r_[1.0, cs(p80 * ((xi % 80 + ye) % 80)), 1.0, 0.0]; nu -= float(C @ x); hoc = .03 < av < 3.2
            if not hoc:
                Ch = C.copy(); Ch[ig] = 0
            else:
                Ch = C
            Pc = Pm @ Ch; S = vv + float(Ch @ Pc); x = x + Pc * (nu / S); Pm = A @ (Pm - np.outer(Pc, Pc) / S) @ A.T; Pm[np.diag_indices(nx)] += w2; Pm[ig, ig] = np.minimum(Pm[ig, ig], 4.0)
            dh = float(x[0])
        else:
            nu -= x0 + x5; x0 += k0 * nu; vd += kv0 * nu; x5 += k1 * nu; x6 += k2 * nu; dh = x0
        du = -kd * dh - kv * vd - (ku[0] * uo[0] + kp0 * lu0 + kp1 * lu1 if loc else sum(b * c for b, c in zip(ku, uo))); du = max(-vm, min(vm, du)); ud = max(-um, min(um, uo[0] + du)); uo = [ud] + uo[:-1]; ut = ud
        if ch1:
            ut = ch1[0] * ud + c1; c1 = ch1[1] * ud - ch1[3] * ut + c2; c2 = ch1[2] * ud - ch1[4] * ut
        if gon:
            m = np.clip((het - av) * doc, 0.0, 1.0); g = (cs(p80 * (xi % 80 + T_ONG * v)) * x[ig]).reshape(-1, 2).sum(1); ut -= max(-8.0, min(8.0, float(m @ g))); x = A @ x
        else:
            x5, x6 = a0 * x5 + a1 * x6, a2 * x5 + a3 * x6; x0 += vd; vd *= AV
        if abs(ut - h) > ch:
            h = int(ut + .5) if ut >= 0 else int(ut - .5)
        o = .7656 * h + hp1; hp1 = -2 * .7656 * h + 1.47548044 * o + hp2; hp2 = .7656 * h - .58691951 * o; nl += .0198 * (o * o - nl)
        if nl <= ng2:
            dem = 0
        elif dem < 60:
            dem += 1
        elif not cat:
            cat = True; tran = float(abs(h)); buoc = tran / 50
        hh = h
        if cat:
            tran = max(0.0, tran - buoc); m = int(tran + .5); hh = max(-m, min(m, h))
        yc += max(-cap, min(cap, hh - yc)); phat[i] = float(yc); ra_u[i] = yc
        if _moc is not None and _moc[i] == _moc[i]:          # NaN thì khác chính nó: không phải mốc
            du_moc = float(_moc[i]) - yc
    return {"e": ra_e, "u": ra_u, "tu_ngat": cat}


def bang_chu(ts: Dict[str, Sequence[float]]) -> str:
    """K, L và dự trữ ổn định của từng khớp, dạng chữ."""
    x = lambda v: "[" + "; ".join(f"{t:.4f}" for t in v) + "]"; ra = []
    for j in KHOP:
        if not ts["bat"][j]:
            ra.append(f"J{j + 1}: không chạy LQG"); continue
        a = khop(ts, j); g, g110 = du_tru(a)
        ra.append(f"J{j + 1}: K = {x([a['kd'], a['kv'], a['ku'][0]])}   L = {x(a['Kf'])}   dự trữ {g:.1f} lần   độ lợi ở 110 Hz {g110:.3f}")
    return "\n".join(ra)


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8"); print(bang_chu(doc_h()))
