"""BƯỚC 5 — Góc bút và độ ấn. Góc: đo từ khối 24 mặt ArUco trong video, giới hạn 1°/mm để bút không xoay tại chỗ.
Độ ấn: nét rộng → ấn sâu. Dùng cùng công thức với tool (width_from_press trong core/expressive_path.py)."""
import cv2
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import cKDTree
from chung import PPM, doc_csv, thu_muc_chu, xoay_giay

XOAY_TOI_DA_DO_MM = 1.0
AN_TOI_DA_MM = 8.0
AN_CHAM_MM = 0.3                    # luôn ấn ít nhất chừng này để ngòi chắc chắn chạm giấy
NGHIENG_TOI_DA_DO = 45.0


def nghieng_trong_video(chu: str):
    """(x, y mm; nghiêng °; hướng nghiêng °) tại các khung hình bút chạm giấy."""
    H = [r for r in doc_csv(thu_muc_chu(chu) / "pen_trajectory_on_paper.csv") if r["contact"].strip().lower() in ("true", "1")]
    A = np.array([[float(r[k] or "nan") for k in ("tcp_x_paper_mm", "tcp_y_paper_mm", "pen_tilt_deg", "pen_azimuth_deg")] for r in H])
    A = A[np.isfinite(A).all(1)] if len(A) else np.zeros((0, 4))
    A[:, :2], A[:, 3] = xoay_giay(A[:, :2]), A[:, 3] + 180.0
    return A


def gan_goc(P: np.ndarray, video: np.ndarray) -> np.ndarray:
    """Vectơ nghiêng (tx, ty) = tan(nghiêng)·hướng cho từng điểm; đổi tối đa 1° mỗi mm kéo."""
    if not len(video):
        return np.zeros((len(P), 2))
    # khớp theo tiến trình nét + vị trí, để chỗ nét cắt nhau không lấy nhầm khung hình
    s = np.linspace(0, 1, len(P)); sv = np.linspace(0, 1, len(video))
    d = np.hypot(P[:, None, 0] - video[None, :, 0], P[:, None, 1] - video[None, :, 1]) + 40.0 * np.abs(s[:, None] - sv[None])
    i = d.argmin(1)
    ng = np.radians(np.minimum(video[i, 2], NGHIENG_TOI_DA_DO)); h = np.radians(video[i, 3])
    T = np.column_stack([np.tan(ng) * np.cos(h), np.tan(ng) * np.sin(h)])
    buoc = np.tan(np.radians(XOAY_TOI_DA_DO_MM)) * np.r_[0, np.linalg.norm(np.diff(P, axis=0), axis=1)]
    T[0] = np.median(T[:max(3, len(T) // 20)], axis=0)
    for k in range(1, len(T)):
        v = T[k] - T[k - 1]; n = np.linalg.norm(v)
        if n > buoc[k]:
            T[k] = T[k - 1] + v * (buoc[k] / n)
    return T


def _bang_ngoi():
    """Bảng độ ấn (mm) → bề rộng nét (mm) của ngòi, lấy từ tool: 0–1 mm rộng 3 mm, 8 mm rộng 10 mm."""
    import sys
    from chung import goc_tool
    p = str(goc_tool() / "xu_ly_anh_v425")
    if p not in sys.path:
        sys.path.insert(0, p)
    from core.expressive_path import width_from_press
    z = np.linspace(0, AN_TOI_DA_MM, 161)
    return z, np.maximum.accumulate(np.asarray(width_from_press(z), float))


def do_an(net, ti_le: float, rong_tb_mm: float):
    """Bán kính nét trên giấy (mm) → độ ấn Z (mm, dương = ấn xuống) của từng nét, sau khi đã thu chữ về cỡ viết.
    Nhân bề rộng với một hệ số chung cho cả chữ để bề rộng trung bình bằng `rong_tb_mm` (như tool: chữ nào cũng đậm như nhau), rồi đổi ra độ ấn.
    Ngòi chỉ viết được nét 3–10 mm nên phải tìm hệ số sau khi đã kẹp trong khoảng đó. Trả (danh sách z, hệ số)."""
    z, b = _bang_ngoi(); w = np.concatenate([2 * r * ti_le for _, r in net])
    dai = np.concatenate([np.r_[np.linalg.norm(np.diff(P, axis=0), axis=1), 0] + 1e-6 for P, _ in net])
    thap, cao = 1e-3, 1e3
    for _ in range(60):
        k = (thap * cao) ** 0.5
        thap, cao = (k, cao) if (np.clip(w * k, b[0], b[-1]) * dai).sum() < rong_tb_mm * dai.sum() else (thap, k)
    return [np.maximum(np.interp(2 * r * ti_le * k, b, z), AN_CHAM_MM) for _, r in net], float(k)


def be_rong_tu_an(z_an):
    z, b = _bang_ngoi()
    return np.interp(z_an, z, b)


def khop_be_rong(net, muc: np.ndarray, vong: int = 12):
    """Chỉnh bề rộng từng điểm để nét tô vừa khít vết mực: chỗ mực còn hở thì nới, chỗ tràn thì thu. Đường đi giữ nguyên.
    Mỗi vòng chỉ nhận nếu độ khớp (phần chung / phần hợp) tăng."""
    from b8_kiem_tra import to_lai
    m, net = muc > 0, [(P, r.copy()) for P, r in net]
    dai = [len(P) for P, _ in net]; cat = np.cumsum(dai)[:-1]
    P, r = np.vstack([p for p, _ in net]), np.concatenate([x for _, x in net]); cay = cKDTree(P)
    tach = lambda x: list(zip(np.split(P, cat), np.split(x, cat)))
    mep = cv2.distanceTransform((~m).astype(np.uint8), cv2.DIST_L2, 5) / PPM

    def khop(x):
        ve = to_lai(m.shape, tach(x)) > 0
        return np.count_nonzero(ve & m) / max(1, np.count_nonzero(ve | m)), ve
    diem, ve = khop(r); buoc = 1.0
    for _ in range(vong):
        them = np.zeros(len(P))
        for vung, dau in ((m & ~ve, 1.0), (ve & ~m, -1.0)):
            v, u = np.nonzero(vung)
            if len(u):
                xy = np.column_stack([u, v]) / PPM; d, i = cay.query(xy)
                lech = np.maximum(0.0, d - r[i]) if dau > 0 else np.minimum(mep[v, u], r[i] * 0.5)
                tong = np.bincount(i, lech, len(P)); so = np.bincount(i, minlength=len(P))
                them += dau * tong / np.maximum(so, 1)
        moi = r + buoc * np.concatenate([gaussian_filter1d(x, 2.0, mode="nearest") for x in np.split(them, cat)])
        moi = np.clip(moi, 0.25, None); d2, ve2 = khop(moi)
        if d2 > diem + 1e-4:
            r, diem, ve = moi, d2, ve2
        else:
            buoc *= 0.5
            if buoc < 0.1:
                break
    return tach(r)
