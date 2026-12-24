"""C46 (23/12/2026, Claude): bút KHÔNG xoay tại chỗ — góc bút chỉ đổi trong lúc đang kéo nét.

Người dùng 23/12: "góc xoay của bút trên cánh tay robot khi chạy là cố định, hạn chế xoay bút tại chỗ, hoặc đồng thời kết hợp
các đường tì xoay kéo như video, không được xoay tại chỗ".

Đo 34 video (pen_trajectory_on_paper.csv): khi kéo nét tay đổi góc nghiêng TB 0,19 °/mm. Quỹ đạo trước C46 có chỗ đổi
10–25° trong ~3 mm (X, Ô, Ê, V, M), cổ tay J4–J6 phải quay gấp khi đầu bút gần như đứng yên.

Cách làm (hệ giấy, z = 0 là mặt giấy):
  • Trục bút là hàm của QUÃNG ĐƯỜNG KÉO s (mm), không phải của thời gian → s không tăng thì góc không đổi
    (hạ bút, nhấn, nhấc, dừng ở góc nét: giữ nguyên góc).
  • Tốc độ đổi góc ≤ K_GIAY °/mm trên giấy, ≤ K_KHONG °/mm khi nhấc bút chuyển nét.
  • Góc xoay quanh thân bút cố định cả bài (không xoắn).
  • Bút nghiêng quanh ĐIỂM MỰC: chỗ trục bút cắt mặt giấy và độ ấn Z giữ nguyên → nét chữ và cổng B1 Z không đổi.

Góc này nằm sẵn trong dữ liệu 34 chữ (xu_ly_net_chu/data/chu_hoan_thien.npz, xem chu_hoan_thien.py); `ap_dung` chỉ chặn lần cuối.
"""
from __future__ import annotations

from typing import Any, Dict, Tuple

import numpy as np

from ..dung_chung.he_truc import R_sang_rpy_deg_lien_tuc, giay_sang_base, rpy_deg_sang_R

K_GIAY = 1.0        # °/mm trên giấy
K_KHONG = 2.0       # °/mm khi bút nhấc
SIGMA_MM = 4.0      # làm êm dọc nét
LUOI_MM = 0.5
NGHIENG_MAX = 45.0


def _phang(a: np.ndarray) -> np.ndarray:
    """Trục bút (đơn vị, chỉ xuống) → (nghiêng × hướng) phẳng, độ."""
    h = np.hypot(a[:, 0], a[:, 1])
    th = np.degrees(np.arctan2(h, -a[:, 2]))
    return a[:, :2] * (th / np.maximum(h, 1e-12))[:, None]


def _tu_phang(u: np.ndarray) -> np.ndarray:
    th = np.hypot(u[:, 0], u[:, 1])
    k = np.sin(np.radians(th)) / np.maximum(th, 1e-12)
    return np.column_stack([u * k[:, None], -np.cos(np.radians(th))])


def _quay_toi_thieu(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Ma trận quay ngắn nhất đưa a → b (từng hàng)."""
    v = np.cross(a, b)
    c = np.sum(a * b, axis=1)
    K = np.zeros((len(a), 3, 3))
    K[:, 0, 1], K[:, 0, 2], K[:, 1, 0] = -v[:, 2], v[:, 1], v[:, 2]
    K[:, 1, 2], K[:, 2, 0], K[:, 2, 1] = -v[:, 0], -v[:, 1], v[:, 0]
    return np.eye(3)[None] + K + np.einsum("nij,njk->nik", K, K) / (1.0 + c)[:, None, None]


def _gioi_han_doc(u: np.ndarray, toi_da: np.ndarray, vong: int = 6000) -> np.ndarray:
    """Kéo u lại gần nhau cho tới khi |u[i+1] − u[i]| ≤ toi_da[i] (đẩy đều hai đầu, giữ gần dữ liệu gốc)."""
    x = u.copy()
    for _ in range(vong):
        xau = 0.0
        for le in (0, 1):
            i = np.arange(le, len(x) - 1, 2)
            d = x[i + 1] - x[i]
            n = np.linalg.norm(d, axis=1)
            du = np.maximum(0.0, n - toi_da[i])
            xau = max(xau, float(du.max(initial=0.0)))
            p = d * (0.5 * du / np.maximum(n, 1e-12))[:, None]
            x[i] += p
            x[i + 1] -= p
        if xau < 1e-3:
            break
    return x


def _lam_em(u: np.ndarray, sigma: float) -> np.ndarray:
    n = int(np.ceil(4 * sigma))
    if n < 1:
        return u
    w = np.exp(-0.5 * (np.arange(-n, n + 1) / sigma) ** 2)
    w /= w.sum()
    e = np.vstack([np.repeat(u[:1], n, 0), u, np.repeat(u[-1:], n, 0)])
    return np.column_stack([np.convolve(e[:, k], w, "valid") for k in range(u.shape[1])])


def _truc_theo_quang_keo(u: np.ndarray, muc: np.ndarray, tren_giay: np.ndarray, lam_em: bool) -> np.ndarray:
    ds = np.linalg.norm(np.diff(muc, axis=0), axis=1)
    s = np.r_[0.0, np.cumsum(ds)]
    if s[-1] < LUOI_MM:                                   # chấm: giữ một góc
        return np.repeat(np.mean(u, axis=0)[None], len(u), 0)
    n = int(np.ceil(s[-1] / LUOI_MM))
    luoi = np.linspace(0.0, s[-1], n + 1)
    buoc = luoi[1]
    o = np.clip(np.rint(s / buoc).astype(int), 0, n)
    # các điểm trùng quãng đường (dừng, nhấn, nhấc) gộp thành một góc; điểm trên giấy nặng hơn
    w = np.where(tren_giay, 1.0, 0.05)
    W = np.bincount(o, w, n + 1)
    co = W > 0
    U = np.column_stack([np.interp(luoi, luoi[co], np.bincount(o, w * u[:, k], n + 1)[co] / W[co]) for k in range(2)])
    giay = np.zeros(n, bool)                             # ô lưới chạm bất kỳ đoạn nào trên giấy → giới hạn chặt
    for i in np.flatnonzero(tren_giay[1:] | tren_giay[:-1]):
        giay[max(0, int(np.floor(s[i] / buoc - 1e-9))):int(np.ceil(s[i + 1] / buoc + 1e-9))] = True
    if lam_em:
        U = _lam_em(U, SIGMA_MM / buoc)
    U = _gioi_han_doc(U, np.where(giay, K_GIAY, K_KHONG) * buoc * 0.98)
    U = _lam_em(U, 1.0 / buoc) if giay.all() else U
    return np.column_stack([np.interp(s, luoi, U[:, k]) for k in range(2)])


def _tach(p: np.ndarray, R: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Điểm mực (x, y trên giấy) và trục bút từ tọa độ ngòi trong hệ giấy."""
    a = R[:, :, 2]
    return (p - a * (p[:, 2] / a[:, 2])[:, None])[:, :2], a


def _dat_goc(muc: np.ndarray, z: np.ndarray, u: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Tọa độ ngòi + ma trận hướng (hệ giấy) từ điểm mực, Z và góc nghiêng; không xoắn quanh thân bút."""
    th = np.hypot(u[:, 0], u[:, 1])
    a = _tu_phang(u * np.minimum(1.0, NGHIENG_MAX / np.maximum(th, 1e-12))[:, None])
    p = np.column_stack([muc, np.zeros(len(muc))]) + a * (z / a[:, 2])[:, None]
    p[:, 2] = z
    return p, _quay_toi_thieu(np.repeat([[0.0, 0.0, -1.0]], len(a), 0), a) @ np.diag([1.0, -1.0, -1.0])


def sua_goc(muc: np.ndarray, z: np.ndarray, truc: np.ndarray, tren_giay: np.ndarray, *, lam_em: bool = True) -> Tuple[np.ndarray, np.ndarray]:
    return _dat_goc(muc, z, _truc_theo_quang_keo(_phang(truc), muc, tren_giay, lam_em))


def ap_dung(xyz_mm: np.ndarray, rpy_deg: np.ndarray, but_xuong: np.ndarray, cfg: Dict[str, Any], *,
            lam_em: bool = False) -> Tuple[np.ndarray, np.ndarray, Dict[str, Any]]:
    """Chặn lần cuối trong hệ robot (cỡ chữ nhỏ, chỗ nối giữa các chữ). Đã đạt thì trả nguyên dữ liệu."""
    xyz = np.asarray(xyz_mm, float)
    rpy = np.asarray(rpy_deg, float)
    pd = np.asarray(but_xuong, bool)
    Rg, goc = giay_sang_base(cfg)
    goc = np.asarray(goc, float) + [0.0, 0.0, float(cfg.get("z_offset_mm", 0.0) or 0.0)]
    truoc = do_xoay_tai_cho(xyz, rpy, pd, z_giay=goc[2])
    if len(xyz) < 2 or not pd.any() or (truoc["do_moi_mm_max"] <= K_GIAY * 1.02 and truoc["do_moi_mm_khong_max"] <= K_KHONG * 1.02):
        return xyz, rpy, truoc
    p = (xyz - goc) @ Rg
    muc, a = _tach(p, np.einsum("ji,njk->nik", Rg, rpy_deg_sang_R(rpy)))
    p2, R2 = sua_goc(muc, p[:, 2], a, pd, lam_em=lam_em)
    xyz2 = p2 @ Rg.T + goc
    rpy2 = R_sang_rpy_deg_lien_tuc(np.einsum("ij,njk->nik", Rg, R2), rpy[0])
    return xyz2, rpy2, {"truoc": truoc, **do_xoay_tai_cho(xyz2, rpy2, pd, z_giay=goc[2])}


def do_xoay_tai_cho(xyz_mm: np.ndarray, rpy_deg: np.ndarray, but_xuong: np.ndarray, nguong_do_mm: float = 3.0,
                    z_giay: float = 0.0) -> Dict[str, float]:
    """Tổng góc bút đổi trên giấy và phần đổi khi gần như đứng yên (> nguong_do_mm độ cho mỗi mm kéo)."""
    R = rpy_deg_sang_R(rpy_deg)
    c = 0.5 * (np.einsum("nij,nij->n", R[:-1], R[1:]) - 1.0)
    g = np.degrees(np.arccos(np.clip(c, -1.0, 1.0)))
    xyz = np.asarray(xyz_mm, float)
    ds = np.linalg.norm(np.diff(xyz[:, :2] - R[:, :2, 2] * ((xyz[:, 2] - z_giay) / R[:, 2, 2])[:, None], axis=0), axis=1)  # điểm mực
    pd = np.asarray(but_xuong, bool)
    on = pd[1:] & pd[:-1]
    tc = on & (g > 0.05) & (g > nguong_do_mm * ds)
    toc = np.where(g > 0.05, g / np.maximum(ds, 1e-6), 0.0)
    kh = ~pd[1:] & ~pd[:-1]
    return {"do_moi_mm_max": round(float(toc[~kh].max(initial=0.0)), 3), "do_moi_mm_khong_max": round(float(toc[kh].max(initial=0.0)), 3), "xoay_tren_giay_do": round(float(g[on].sum()), 1), "xoay_tai_cho_do": round(float(g[tc].sum()), 1)}
