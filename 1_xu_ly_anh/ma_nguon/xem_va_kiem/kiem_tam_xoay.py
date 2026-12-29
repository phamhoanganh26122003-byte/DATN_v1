"""Kiểm trục bút và tâm xoay của một video, dùng chính ảnh trong video làm chuẩn (dò mép cán bút, không dùng mã ArUco).

VÀO   video, 02_tu_the_but.csv, 02_thong_so.json
RA    12_truc_but.json các số dưới đây; kết luận ĐẠT hay KHÔNG ĐẠT chỉ nói về trục bút

  goc_truc_do       góc giữa trục bút tính từ khối mã và đường giữa cán nhìn thấy trên ảnh, trung vị các khung hình
  lech_can_mm       trục tính được cách đường giữa cán bao nhiêu, đo ở 27 mm dưới đáy khối mã
  lech_mui_mm       kéo dài hai đường tới mũi bút thì chúng cách nhau bao nhiêu
  mui_dai_them_mm   mũi lông lúc nhấc khỏi giấy xa hơn số khai bao nhiêu (trống khi không có khung hình rõ)
  du_truc_cat_giay_mm   coi chỗ trục cán cắt mặt giấy là tâm xoay (cách khai cũ) thì vệt mực tính được cách tim nét mực thật bao nhiêu, đo vuông góc với nét, trung vị
  du_co_but_mm          như trên, coi cổ bút là tâm xoay
  du_tam_xoay_mm        như trên, tâm xoay cách đáy khối mã 72 mm và lông bút bị kéo sau 18 mm (tam_xoay.py). Nhỏ nhất trong ba số thì mô hình này đúng với video đó

Ảnh chỉ cho thấy phần lệch nằm ngang so với hướng nhìn. Phần lệch dọc theo hướng nhìn không kiểm được bằng cách này.
Giới hạn 1,0 độ và 1,0 mm là mức tự chọn: sai 1 độ ở trục làm góc bút của robot sai đúng 1 độ, xem mục 4.6 của báo cáo thuyết minh."""
from pathlib import Path
import cv2
import numpy as np
from scipy.ndimage import gaussian_filter1d, label
from scipy.spatial.transform import Rotation
from ma_nguon.dung_chung.chung import can, doc_csv, doc_json, ghi_json
from ma_nguon.xem_va_kiem import tam_xoay

GIOI_GOC_DO, GIOI_LECH_MM = 1.0, 1.0
Z = np.arange(-120.0, -9.9, 0.25)           # mm dọc trục, 0 ở đáy khối mã, âm về phía mũi
U = np.arange(-30.0, 30.1, 0.25)            # mm ngang trục
GIUA = len(U) // 2


def _chon_khung(P, ts, giay, so_anh):
    """Khung hình bút đi chậm (ít nhòe) và khung hình bút đang nhấc khỏi giấy."""
    p = np.column_stack([P[k] for k in ("x_mm", "y_mm", "z_mm")]); q = np.column_stack([P[k] for k in ("qx", "qy", "qz", "qw")])
    i = np.flatnonzero((P["do_duoc"] > 0.5) & (P["so_ma"] >= 4) & np.isfinite(p).all(1) & np.isfinite(q).all(1))
    v = np.r_[np.inf, np.linalg.norm(np.diff(p, axis=0), axis=1)]; i = i[np.isfinite(v[i])]
    R = np.full((len(p), 3, 3), np.nan); R[i] = Rotation.from_quat(q[i]).as_matrix()
    cao = np.zeros(len(p))
    if giay is not None:
        mui = np.einsum("nij,j->ni", R, np.array(ts["mui_but_trong_khoi_ma_mm"], float)) + p
        cao = (mui - np.array(giay["tam_giay_trong_he_may_quay_mm"], float)) @ np.array(giay["truc_X_Y_Z_trong_he_may_quay"], float)[2]
    deu = lambda a: set(a[np.linspace(0, len(a) - 1, min(so_anh, len(a))).astype(int)]) if len(a) else set()
    cham, nhac = i[v[i] <= np.percentile(v[i], 60)], i[(cao[i] > 8) & (v[i] <= np.percentile(v[i], 75))]
    return p, R, cao, sorted(deu(cham) | deu(nhac))


def _duong_giua(s, sang):
    """(z, u giữa cán) ở từng mức z từ -42 tới -12 mm: hai mép cán lấy ở nửa mức sáng giữa cán tối và nền."""
    ra = []
    for j in np.flatnonzero((Z >= -42) & (Z <= -12)):
        if not sang[j].all():
            continue
        x = s[j]; k = GIUA - 20 + int(np.argmin(x[GIUA - 20:GIUA + 21]))
        nen = np.median(np.r_[x[GIUA - 56:GIUA - 40], x[GIUA + 40:GIUA + 57]]); toi = x[max(0, k - 4):k + 5].min()
        if nen - toi < 25:
            continue
        nua = (nen + toi) / 2; a, b = np.flatnonzero(x[:k] > nua), np.flatnonzero(x[k:] > nua)
        if len(a) and len(b):
            a, b = a[-1], k + b[0]
            u1, u2 = U[a] + 0.25 * (x[a] - nua) / (x[a] - x[a + 1]), U[b - 1] + 0.25 * (nua - x[b - 1]) / (x[b] - x[b - 1])
            if 6 < u2 - u1 < 13:
                ra.append((Z[j], (u1 + u2) / 2))
    return np.array(ra).reshape(-1, 2)


def _mui_long(s, sang):
    """z của mũi lông trên ảnh, hoặc None khi nền không đủ sáng hay có mực gần mũi."""
    v = Z <= -45; m, z = gaussian_filter1d(s, 1.0, axis=0)[v], Z[v]
    if not sang[v].all():
        return None
    nen, toi = np.percentile(m, 80), np.percentile(s[(Z > -60) & (Z < -48)][:, GIUA - 6:GIUA + 7], 10)
    if nen - toi <= 50:
        return None
    den = m < (nen + toi) / 2; L, _ = label(den); goc = L[-20:, GIUA - 8:GIUA + 9]; goc = goc[goc > 0]
    if not len(goc):
        return None
    w = L == np.bincount(goc).argmax(); hang = np.flatnonzero(w.any(1)); z0 = z[hang[0]]
    return float(z0) if z0 > -116 and not den[:max(hang[0] - 1, 0)][-16:].any() and w[hang].sum(1).max() * 0.25 < 26 else None


def kiem(d: Path, video: Path, so_anh: int = 60) -> dict:
    f, = can(d, "02_tu_the_but.csv"); P, ts = doc_csv(f), doc_json(d / "02_thong_so.json")
    giay = doc_json(d / "03_giay.json") if (d / "03_giay.json").is_file() else None
    K, meo = np.array(ts["may_quay"]["K"], float), np.array(ts["may_quay"]["meo"], float).ravel()
    p, R, cao, chon = _chon_khung(P, ts, giay, so_anh); theo = {int(P["khung"][i]): i for i in chon}; hang, mui = [], []
    cap = cv2.VideoCapture(str(video))
    for k in range(max(theo) + 1):
        if k not in theo:
            cap.grab(); continue
        co, anh = cap.read()
        if not co:
            break
        i = theo[k]; a = R[i][:, 2]; n = np.cross(a, p[i]); n /= np.linalg.norm(n)          # mặt phẳng chứa trục bút, quay về phía máy quay
        W = p[i] + Z[:, None, None] * a + U[None, :, None] * n
        uv = cv2.projectPoints(W.reshape(-1, 3), np.zeros(3), np.zeros(3), K, meo)[0].reshape(len(Z), len(U), 2).astype(np.float32)
        s = gaussian_filter1d(cv2.remap(cv2.cvtColor(anh, cv2.COLOR_BGR2GRAY), uv[..., 0], uv[..., 1], cv2.INTER_LINEAR, borderValue=0).astype(float), 1.0, axis=1)
        trong = (uv[..., 0] > 2) & (uv[..., 0] < anh.shape[1] - 3) & (uv[..., 1] > 2) & (uv[..., 1] < anh.shape[0] - 3)
        q = _duong_giua(s, trong)
        if len(q) >= 40 and np.ptp(q[:, 0]) >= 15:
            x, y = q[:, 0] + 27, q[:, 1]; b = np.polyfit(x, y, 1)
            for _ in range(5):                                          # bớt trọng số các mức bị bóng, bị lông bút che
                e = y - np.polyval(b, x); c = max(1.4826 * np.median(abs(e)), 0.05); b = np.polyfit(x, y, 1, w=1 / (1 + (e / (2 * c)) ** 2))
            hang.append((abs(np.degrees(np.arctan(b[0]))), abs(b[1]), abs(b[1] - 61 * b[0])))
        if cao[i] > 8:
            z0 = _mui_long(s, trong)
            if z0 is not None:
                mui.append(ts["mui_but_trong_khoi_ma_mm"][2] - z0)
    cap.release()
    if len(hang) < 10:
        return {"ket_luan": "KHÔNG ĐỦ KHUNG HÌNH RÕ", "so_khung": len(hang)}
    g, c, m = np.median(np.array(hang), axis=0)
    kq = {"ket_luan": "ĐẠT" if g <= GIOI_GOC_DO and c <= GIOI_LECH_MM else "KHÔNG ĐẠT", "so_khung": len(hang), "goc_truc_do": round(float(g), 2), "lech_can_mm": round(float(c), 2), "lech_mui_mm": round(float(m), 2),
          "mui_dai_them_mm": round(float(np.median(mui)), 1) if len(mui) >= 5 else None,
          **tam_xoay.cham(d), "gioi_han": {"goc_truc_do": GIOI_GOC_DO, "lech_can_mm": GIOI_LECH_MM}}
    ghi_json(d / "12_truc_but.json", kq); return kq
