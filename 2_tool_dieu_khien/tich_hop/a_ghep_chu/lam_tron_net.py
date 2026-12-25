"""C53 (23/12/2026, Claude): làm tròn chuỗi tọa độ để tay máy không giật.

Quỹ đạo ghép chữ là các điểm cách nhau khoảng 1,2 mm nối bằng đoạn thẳng, trung bình đổi hướng 4–8° ở MỖI điểm và có
10–24 góc trên 20° mỗi chữ. Mỗi góc bắt khớp đổi vận tốc đột ngột (hoặc hãm lại), lặp lại 10–30 lần/giây, đúng vùng rung của tay máy.

Cách làm, riêng từng nét (bút xuống) và từng quãng nhấc bút:
  1. Giữ nguyên điểm đặt bút, điểm nhấc bút và các mũi nhọn thật (đổi hướng > 60° trong ±1,5 mm; robot dừng ở đó).
  2. Giữa các điểm giữ: chia lại 0,2 mm rồi lấy trung bình Gauss theo chiều dài (σ = 0,6 mm khi viết, 2 mm khi nhấc) cho X, Y, Z và góc bút.
     Trung bình không vượt ra ngoài các điểm gốc, nên không ấn sâu hơn; Z vẫn kẹp ở mức sâu nhất của nét gốc.
  3. Giải IK lại từng điểm trên cùng nhánh khớp. Có điểm nào không giải được hoặc vượt giới hạn khớp thì trả về quỹ đạo gốc.
"""
from __future__ import annotations

from typing import Any, Dict, List, Tuple

import numpy as np
from scipy.ndimage import gaussian_filter1d

from ..dung_chung.he_truc import rpy_deg_sang_R
from .lam_min_quy_dao import ik_newton
from ..dung_chung.quy_dao import QuyDao

SIGMA_XUONG_MM, SIGMA_LEN_MM = 0.6, 2.0
BUOC_XUONG_MM, BUOC_LEN_MM = 0.6, 1.5
MIN_NHON_DO, CUA_SO_NHON_MM = 60.0, 1.5
LUOI_MM = 0.2
DU_AN_MM = 0.008             # chừa 8 µm cho nội suy khớp giữa hai điểm, để độ ấn thật không vượt trần 8 mm


def _mui_nhon(P: np.ndarray, s: np.ndarray) -> List[int]:
    """Chỉ số các mũi nhọn thật: hướng vào và hướng ra (lấy trên ±1,5 mm) lệch nhau > 60°."""
    if s[-1] < 2.0 * CUA_SO_NHON_MM:
        return []
    lay = lambda x: np.column_stack([np.interp(x, s, P[:, k]) for k in range(P.shape[1])])
    truoc, sau = P - lay(np.maximum(s - CUA_SO_NHON_MM, 0.0)), lay(np.minimum(s + CUA_SO_NHON_MM, s[-1])) - P
    n = np.linalg.norm(truoc, axis=1) * np.linalg.norm(sau, axis=1)
    goc = np.degrees(np.arccos(np.clip(np.sum(truoc * sau, axis=1) / np.maximum(n, 1e-9), -1.0, 1.0)))
    goc[(s < 0.5) | (s > s[-1] - 0.5) | (n < 1e-6)] = 0.0
    ra: List[int] = []
    for i in np.argsort(goc)[::-1]:
        if goc[i] < MIN_NHON_DO:
            break
        if all(abs(s[i] - s[j]) > CUA_SO_NHON_MM for j in ra):
            ra.append(int(i))
    return sorted(ra)


def _tron_doan(s: np.ndarray, X: np.ndarray, sigma: float, buoc: float) -> Tuple[np.ndarray, np.ndarray]:
    """Làm trơn các cột X theo chiều dài s, hai đầu giữ nguyên. Trả (s_mới, X_mới)."""
    dai = s[-1] - s[0]
    n = max(2, int(np.ceil(dai / LUOI_MM)) + 1)
    g = np.linspace(s[0], s[-1], n)
    Y = np.column_stack([np.interp(g, s, X[:, k]) for k in range(X.shape[1])])
    sg = min(sigma, dai / 6.0) / (dai / (n - 1))
    if sg > 0.3:
        nen = Y[0] + (Y[-1] - Y[0]) * np.linspace(0.0, 1.0, n)[:, None]      # bỏ phần thẳng để hai đầu đúng bằng 0
        m = min(n - 1, int(4 * sg) + 1)
        D = Y - nen
        D = np.vstack([-D[m:0:-1], D, -D[-2:-m - 2:-1]])                       # phản xạ lẻ: đầu nét đứng yên
        Y = nen + gaussian_filter1d(D, sg, axis=0)[m:m + n]
        Y[0], Y[-1] = X[0], X[-1]
    k = max(2, int(round(dai / buoc)) + 1)
    t = np.linspace(s[0], s[-1], k)
    return t, np.column_stack([np.interp(t, g, Y[:, c]) for c in range(X.shape[1])])


def lam_tron_net(qd: QuyDao, *, q_min_do=None, q_max_do=None) -> Tuple[QuyDao, Dict[str, Any]]:
    """Trả (QuyDao đã làm tròn, thông tin). Không làm được thì trả lại QuyDao gốc."""
    if qd.q_deg is None or len(qd) < 4:
        return qd, {"bat": False, "ly_do": "không có q_deg"}
    P, A, t, pd, q = (np.asarray(x) for x in (qd.xyz_mm, qd.rpy_deg, qd.t_s, qd.but_xuong, qd.q_deg))
    A = np.unwrap(np.asarray(A, float), axis=0, period=360.0)       # C54: +179° và −179° là gần nhau; không gỡ thì trung bình ra 0°, bút xoay ngược
    # chiều dài gồm cả phần quay (1° ~ 0,15 mm) để quãng chỉ quay vẫn có chiều dài
    buoc = np.sqrt(np.sum(np.diff(P, axis=0) ** 2, axis=1) + (0.15 ** 2) * np.sum(np.diff(A, axis=0) ** 2, axis=1))
    doan_xuong = pd[:-1] & pd[1:]
    moc = [0] + [k for k in range(1, len(P) - 1) if doan_xuong[k] != doan_xuong[k - 1]] + [len(P) - 1]
    ra_t, ra_X, ra_q, ra_pd, lech, so_nhon = [t[:1]], [np.hstack([P[:1], A[:1]])], [q[:1]], [pd[:1]], [0.0], 0
    for a, b in zip(moc[:-1], moc[1:]):
        xuong = bool(doan_xuong[a])
        s = np.r_[0.0, np.cumsum(buoc[a:b])]
        giu = np.r_[True, np.diff(s) > 1e-9]; giu[-1] = True
        i = np.flatnonzero(giu) + a; s = s[giu]
        if len(i) >= 2 and s[-1] - s[-2] <= 1e-9:
            i = np.delete(i, -2); s = np.delete(s, -2)
        if len(i) < 2 or s[-1] < 1e-6:                                         # đứng yên: giữ nguyên điểm cuối
            ra_t.append(t[b:b + 1]); ra_X.append(np.hstack([P[b:b + 1], A[b:b + 1]])); ra_q.append(q[b:b + 1]); ra_pd.append(pd[b:b + 1])
            continue
        X = np.hstack([P[i], A[i]])
        nhon = _mui_nhon(P[i], s) if xuong else []
        so_nhon += len(nhon)
        cat = [0] + nhon + [len(i) - 1]
        for c0, c1 in zip(cat[:-1], cat[1:]):
            if c1 <= c0:
                continue
            sm, Xm = _tron_doan(s[c0:c1 + 1], X[c0:c1 + 1], SIGMA_XUONG_MM if xuong else SIGMA_LEN_MM, BUOC_XUONG_MM if xuong else BUOC_LEN_MM)
            Xm[:, 2] = np.maximum(Xm[:, 2], P[a:b + 1, 2].min() + (DU_AN_MM if xuong else 0.0))
            if xuong:
                goc = np.column_stack([np.interp(sm, s, P[i, k]) for k in range(3)])
                lech.append(float(np.linalg.norm(Xm[:, :3] - goc, axis=1).max()))
            ra_t.append(np.interp(sm[1:], s, t[i])); ra_X.append(Xm[1:])
            ra_q.append(np.column_stack([np.interp(sm[1:], s, q[i, k]) for k in range(6)]))
            p = np.full(len(sm) - 1, xuong); ra_pd.append(p)
        ra_pd[-1][-1] = pd[b]
    T, X, Q, K = np.concatenate(ra_t), np.vstack(ra_X), np.vstack(ra_q), np.concatenate(ra_pd)
    R = rpy_deg_sang_R(X[:, 3:6])
    X[:, 3:6] = np.where(np.abs(X[:, 3:6]) > 180.0, (X[:, 3:6] + 180.0) % 360.0 - 180.0, X[:, 3:6])
    qmin = None if q_min_do is None else np.asarray(q_min_do, float); qmax = None if q_max_do is None else np.asarray(q_max_do, float)
    for k in range(len(X)):
        r, ok = ik_newton(X[k, :3], R[k], np.radians(Q[k]))
        r = np.degrees(r)
        if not ok or np.abs(r - Q[k]).max() > 5.0 or (qmin is not None and (np.any(r < qmin - 1e-9) or np.any(r > qmax + 1e-9))):
            return qd, {"bat": False, "ly_do": f"IK không giải được ở điểm {k}"}
        Q[k] = r
    T = np.maximum.accumulate(T); T = T + 1e-7 * np.arange(len(T))               # tăng nghiêm ngặt
    moi = QuyDao(t_s=T, xyz_mm=X[:, :3], rpy_deg=X[:, 3:6], but_xuong=K, q_deg=Q, meta=dict(qd.meta or {}))
    info = {"bat": True, "so_diem_truoc": len(qd), "so_diem_sau": len(T), "so_mui_nhon": so_nhon, "lech_net_max_mm": max(lech)}
    moi.meta["lam_tron_net"] = info
    return moi, info
