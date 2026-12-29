"""Tâm xoay của bút lông: vệt mực nằm ở đâu khi biết tư thế cán bút.

Cách tính có hai phần:
  1. Tâm xoay C là một điểm cố định trên trục cán, cách đáy khối mã Z_TAM_MM. Chiếu C thẳng xuống giấy được điểm c.
  2. Lông bút mềm bị kéo lê nên vệt mực m đi sau c một đoạn, dài nhất bằng TRE_MM. Mỗi khung hình: nếu |m - c| > TRE_MM thì kéo m về phía c
     cho tới khi |m - c| = TRE_MM; nếu không thì m đứng yên. Trên đường thẳng, đây là nghiệm của dα/ds = -sin α / r, công thức của Karimov
     và cộng sự (2024) cho vệt cọ bị kéo sau cán cọ; r chính là TRE_MM.

Tài liệu (số theo tai_lieu/TAI_LIEU_DAN_CHUNG.md):
  [21] A. Karimov và cộng sự, Physically Motivated Model of a Painting Brush for Robotic Painting and Calligraphy, Robotics 13(6), 94, 2024. DOI 10.3390/robotics13060094
  [22] S. Wang và cộng sự, Robot Calligraphy using Pseudospectral Optimal Control in Conjunction with a Novel Dynamic Brush Model, arXiv:1911.08002, 2020. DOI 10.48550/arXiv.1911.08002
Hai bài này chỉ xét cán cọ thẳng đứng. Phần cán nghiêng (điểm C nằm trên trục, giữa cổ bút và mặt giấy) là phần thêm của đồ án, tìm từ vết mực của 33 video.

Hai số dưới đây tìm từ video người viết, ấn sâu hơn robot. Robot phải đo riêng, không lấy thẳng hai số này."""
from __future__ import annotations
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from ma_nguon.dung_chung.chung import doc_csv, doc_json, lay_mau_deu

Z_TAM_MM = -72.0        # mm dưới đáy khối mã, lúc khối kẹp ở vị trí ngày 3 và 4/12. Khoảng tin cậy 95 %: -78 đến -68 (33 video, lấy mẫu lại theo video 4000 lần)
TRE_MM = 18.0           # mm. Khoảng tin cậy 95 %: 16 đến 24
KHUNG_NGAT = 3          # hai khung chạm giấy cách nhau quá số này thì coi là đã nhấc bút, vệt bắt đầu lại ngay dưới tâm xoay


def diem_tren_truc(R: np.ndarray, p: np.ndarray, z: float) -> np.ndarray:
    """Điểm (0, 0, z) của hệ khối mã đổi sang hệ giấy, mm. R, p là hướng và vị trí khối mã trong hệ giấy."""
    return R[:, :, 2] * z + p


def vet_keo(c: np.ndarray, moi: np.ndarray, tre: float = TRE_MM) -> np.ndarray:
    """Vệt mực kéo sau hình chiếu c của tâm xoay. moi[i] = True ở khung đầu của mỗi lượt chạm giấy."""
    m = np.array(c, float); q = m[0].copy()
    for i in range(len(m)):
        if moi[i] or tre <= 0:
            q = c[i].copy()
        else:
            e = q - c[i]; n = float(np.hypot(e[0], e[1]))
            if n > tre:
                q = c[i] + e * (tre / n)
        m[i] = q
    return m


def nap(d: Path) -> dict | None:
    """Tư thế khối mã trong hệ giấy ở mọi khung hình chạm giấy, và tim nét mực. None khi thiếu file hoặc nét quá ngắn."""
    f = [d / x for x in ("02_tu_the_but.csv", "02_thong_so.json", "03_giay.json", "05_but_tren_giay.csv", "06_thu_tu_net.json")]
    if not all(x.is_file() for x in f):
        return None
    P, ts, g, B, N = doc_csv(f[0]), doc_json(f[1]), doc_json(f[2]), doc_csv(f[3]), doc_json(f[4])
    i = np.flatnonzero((B["cham_giay"] > 0.5) & np.isfinite(P["qx"]))
    G, O = np.array(g["truc_X_Y_Z_trong_he_may_quay"], float), np.array(g["tam_giay_trong_he_may_quay_mm"], float)
    R = G @ Rotation.from_quat(np.column_stack([P[k][i] for k in ("qx", "qy", "qz", "qw")])).as_matrix() if len(i) else np.zeros((0, 3, 3))
    p = (np.column_stack([P[k][i] for k in ("x_mm", "y_mm", "z_mm")]) - O) @ G.T
    Q, T = [], []
    for n in N["net"]:
        q = lay_mau_deu(np.array(n, float)[:, :2], 1.0)[1]
        if len(q) >= 8:
            t = np.gradient(q, axis=0); t = np.column_stack([np.convolve(np.pad(t[:, j], 3, "edge"), np.ones(7) / 7, "valid") for j in (0, 1)])
            Q.append(q); T.append(t / np.maximum(np.linalg.norm(t, axis=1), 1e-9)[:, None])
    if len(i) < 60 or not Q or sum(map(len, Q)) < 60:
        return None
    return {"R": R, "p": p, "khung": i, "moi": np.r_[True, np.diff(i) > KHUNG_NGAT], "do": (P["do_duoc"][i] > 0.5) & (P["so_ma"][i] >= 3), "net": np.vstack(Q), "tiep": np.vstack(T),
            "truot": float(ts["khoi_ma_truot_mm"]), "mui": float(ts["mui_but_trong_khoi_ma_mm"][2]), "co": float(ts["co_but_trong_khoi_ma_mm"][2])}


def hinh_chieu(v: dict, z: float | None = None) -> np.ndarray:
    """Hình chiếu thẳng xuống giấy của tâm xoay. z = None: chỗ trục cán cắt mặt giấy (cách khai cũ của tool)."""
    if z is not None:
        return diem_tren_truc(v["R"], v["p"], z)[:, :2]
    c, a = diem_tren_truc(v["R"], v["p"], v["mui"]), v["R"][:, :, 2]
    return (c - a * (c[:, 2] / a[:, 2])[:, None])[:, :2]


def phan_du(v: dict, m: np.ndarray, lan: int = 4) -> float:
    """Ghép vệt tính được với tim nét theo đúng thứ tự viết, bỏ độ lệch đều của tờ giấy, trả khoảng cách vuông góc nét: trung vị các khung đo được, mm."""
    from ma_nguon.giai_doan_3_don_gian.b08_don_gian_goc import ghep_khung
    b, Q, T, j = np.zeros(2), v["net"], v["tiep"], v["do"]
    for _ in range(lan):
        k = ghep_khung(m + b, Q, 6.0); r = Q[k] - m - b; w = 1 / np.maximum(np.hypot(*r[j].T), 1.0); b = b + (r[j] * w[:, None]).sum(0) / w.sum()
    k = ghep_khung(m + b, Q, 6.0); r = m + b - Q[k]
    return float(np.median(np.abs((np.column_stack([-T[k][:, 1], T[k][:, 0]]) * r).sum(1))[j]))


def cham(d: Path) -> dict:
    """Ba cách khai tâm xoay, so với vết mực của chính video đó (mm, càng nhỏ càng đúng)."""
    v = nap(d)
    if v is None:
        return {"du_truc_cat_giay_mm": None, "du_co_but_mm": None, "du_tam_xoay_mm": None}
    z = Z_TAM_MM + v["truot"]
    return {"du_truc_cat_giay_mm": round(phan_du(v, hinh_chieu(v)), 2), "du_co_but_mm": round(phan_du(v, hinh_chieu(v, v["co"])), 2), "du_tam_xoay_mm": round(phan_du(v, vet_keo(hinh_chieu(v, z), v["moi"])), 2)}
