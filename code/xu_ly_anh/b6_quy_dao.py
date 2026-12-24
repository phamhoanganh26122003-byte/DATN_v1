"""BƯỚC 6 — Dựng chuỗi tọa độ ÊM cho robot: thu về cỡ chữ mong muốn (cùng quy ước với tool), làm tròn góc gãy, thêm hạ / nhấc bút, tính thời gian.

Vì sao phải làm êm: nối các điểm bằng đoạn thẳng thì mỗi điểm là một góc gãy, tay máy phải đổi vận tốc đột ngột và rung giật.
  1. làm tròn từng nét (trung bình Gauss theo chiều dài), giữ nguyên hai đầu nét và mũi nhọn thật;
  2. thời gian: chỗ thẳng đi nhanh, chỗ cong đi chậm, dừng hẳn ở đầu nét, cuối nét và mũi nhọn;
  3. gia tốc tăng giảm từ từ (đường cong chữ S, 0,14 s), không nhảy bậc."""
import unicodedata
import numpy as np
from scipy.ndimage import gaussian_filter1d
from chung import DAU, doc_json, goc_tool, lay_mau_deu

CAO_NHAC_MM = 15.0
SIGMA_MM = 0.6                      # độ làm tròn (mm trên chữ đã thu về cỡ viết)
V_VIET, V_NHAC = 30.0, 80.0         # mm/s
A_MAX = 200.0                       # mm/s² (dọc đường và vuông góc đường)
T_EM = 0.14                         # s, thời gian đổi gia tốc
LUOI = 0.1                          # mm


def ti_le_viet(chu: str, net, u: float) -> float:
    """Hệ số thu ảnh về cỡ viết. `u` = chiều cao chữ a, o (mm), đúng quy ước "Cỡ chữ" trong tool và cùng bảng tỉ lệ:
    b, h, g, k, l, y cao 2,5u; d, đ, p, q cao 2u; dấu thanh nằm trong ô 0,5u; dấu nặng 0,22u. Dấu mũ, móc, chấm không tính vào chiều cao thân."""
    bang = doc_json(goc_tool() / "configs" / "ti_le_chu_viet.json"); chu = unicodedata.normalize("NFC", chu).upper()
    hop = lambda S: np.ptp(np.vstack(S), axis=0); S = [P for P, _ in net]
    if chu in DAU:
        d = bang["dau_thanh"]
        return u * (d["dau_nang_max_u"] if chu == "NẶNG" else d["o_vuong_u"]) / max(hop(S).max(), 1e-6)
    nhom = bang["nhom_ky_tu"][chu]; chinh = max(S, key=lambda P: _dai(P)[-1]); tren, cao = chinh[:, 1].min(), np.ptp(chinh[:, 1])      # y ảnh hướng xuống
    than = [P for P in S if P is chinh or not (nhom.get("co_dau_phu") and P[:, 1].min() < tren - 0.15 * cao and P[:, 1].max() <= tren + 0.25 * cao)]
    return u * nhom["tong_cao_u"] / hop(than)[1]


def be_rong_dich(u: float) -> float:
    """Bề rộng nét trung bình (mm) mà tool đang dùng cho mọi chữ ở cỡ u."""
    return u * doc_json(goc_tool() / "configs" / "ti_le_chu_viet.json")["do_dam_net"]["be_rong_u"]


def _dai(P):
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]


def mui_nhon(P, cua_so=1.5, nguong_do=60.0):
    """Chỉ số các mũi nhọn thật của nét (hướng vào và hướng ra lệch > 60°)."""
    s = _dai(P); lay = lambda x: np.column_stack([np.interp(x, s, c) for c in P.T])
    a, b = P - lay(np.maximum(s - cua_so, 0)), lay(np.minimum(s + cua_so, s[-1])) - P
    n = np.linalg.norm(a, axis=1) * np.linalg.norm(b, axis=1)
    g = np.degrees(np.arccos(np.clip((a * b).sum(1) / np.maximum(n, 1e-9), -1, 1))); g[(s < 0.5) | (s > s[-1] - 0.5)] = 0
    ra = []
    for i in np.argsort(g)[::-1]:
        if g[i] < nguong_do:
            break
        if all(abs(s[i] - s[j]) > cua_so for j in ra):
            ra.append(int(i))
    return sorted(ra)


def lam_tron(X):
    """Làm tròn một đoạn (cột 0–2 là x, y, z; các cột sau đi theo). Hai đầu giữ nguyên."""
    n = len(X); s = _dai(X[:, :3])
    if n < 5 or s[-1] < 1.0:
        return X
    sg = min(SIGMA_MM, s[-1] / 6) / (s[-1] / (n - 1)); m = min(n - 1, int(4 * sg) + 1)
    nen = X[0] + (X[-1] - X[0]) * np.linspace(0, 1, n)[:, None]; D = X - nen
    D = np.vstack([-D[m:0:-1], D, -D[-2:-m - 2:-1]])                    # phản xạ lẻ để đầu nét đứng yên
    Y = nen + gaussian_filter1d(D, sg, axis=0)[m:m + n]
    Y[:, 2] = np.maximum(Y[:, 2], X[:, 2].min())                        # không ấn sâu hơn nét gốc
    return Y


def thoi_gian(P, v_max):
    """Thời gian đi hết một đoạn, dừng ở hai đầu. P chia đều LUOI mm. Trả t (s) tại từng điểm."""
    n = len(P); ds = np.linalg.norm(np.diff(P, axis=0), axis=1)
    if n < 3:
        return np.r_[0.0, np.cumsum(np.sqrt(4 * np.maximum(ds, 1e-6) / A_MAX) + T_EM)]
    u = np.diff(P, axis=0) / np.maximum(ds, 1e-9)[:, None]
    cong = gaussian_filter1d(np.r_[0, np.linalg.norm(np.diff(u, axis=0), axis=1) / np.maximum(ds[1:], 1e-9), 0], 5)
    v = np.minimum(v_max, np.sqrt(A_MAX / np.maximum(cong, 1e-6))); v[0] = v[-1] = 0.0
    for k in range(1, n):
        v[k] = min(v[k], np.sqrt(v[k - 1] ** 2 + 2 * A_MAX * ds[k - 1]))
    for k in range(n - 2, -1, -1):
        v[k] = min(v[k], np.sqrt(v[k + 1] ** 2 + 2 * A_MAX * ds[k]))
    t = np.r_[0.0, np.cumsum(2 * ds / np.maximum(v[1:] + v[:-1], 1e-6))]
    s, dt = np.r_[0.0, np.cumsum(ds)], 0.002                              # s(t) rồi lấy trung bình trượt T_EM → gia tốc không nhảy
    tt = np.arange(0, t[-1] + dt, dt); st = np.interp(tt, t, s); w = max(1, int(round(T_EM / dt)))
    st = np.convolve(np.r_[np.zeros(w - 1), st, np.full(w - 1, s[-1])], np.ones(w) / w, "valid")
    st = np.maximum.accumulate(st) + 1e-9 * np.arange(len(st))
    return np.interp(s, st, np.arange(len(st)) * dt)


def _cung_nhac(a, b):
    """Đường nhấc bút từ a tới b: lên, sang, xuống bằng một cung trơn cao CAO_NHAC_MM."""
    L = max(np.linalg.norm(b[:2] - a[:2]), 1e-6); n = max(12, int(np.ceil((L + 2 * CAO_NHAC_MM) / LUOI))); f = np.linspace(0, 1, n)
    ngang = np.clip((f - 0.2) / 0.6, 0, 1); ngang = ngang ** 3 * (10 - 15 * ngang + 6 * ngang ** 2)       # lên một chút rồi mới sang
    X = a + (b - a) * ngang[:, None]
    X[:, 2] = a[2] * (1 - ngang) + b[2] * ngang + (CAO_NHAC_MM + max(0, -min(a[2], b[2]))) * np.sin(np.pi * f) ** 2
    return X


def dung_quy_dao(net, goc, an, tl: float, dt: float = 0.02):
    """net: [(P mm, r mm)], goc: [T], an: [z]. Trả mảng cột: x, y, z, tan_x, tan_y, cham, t (s), v (mm/s). Gốc = tâm chữ, y hướng lên."""
    tam, doan = tam_chu(net), []                                         # doan: [(mảng x y z tx ty, đang viết?)]
    for (P, _), T, z in zip(net, goc, an):
        Q, (T2, z2) = lay_mau_deu((P - tam) * [tl, -tl], LUOI, np.asarray(T) * [1, -1], np.asarray(z))
        X = np.column_stack([Q, -z2, T2])                               # Z âm = ấn xuống giấy
        dau, cuoi = X[0].copy(), X[-1].copy(); dau[2] = cuoi[2] = CAO_NHAC_MM
        doan.append((_cung_nhac(doan[-1][0][-1], X[0]) if doan else np.linspace(dau, X[0], 150), False))
        cat = [0] + mui_nhon(X[:, :3]) + [len(X) - 1]
        doan += [(lam_tron(X[a:b + 1]), True) for a, b in zip(cat[:-1], cat[1:])]
    doan.append((np.linspace(X[-1], cuoi, 150), False))
    ra, t0 = [], 0.0                                                    # lấy điểm cách đều dt giây
    for X, viet in doan:
        t = thoi_gian(X[:, :3], V_VIET if viet else V_NHAC); s = _dai(X[:, :3]); k = max(2, int(np.ceil(t[-1] / dt)) + 1)
        tg = np.linspace(0, t[-1], k); g = np.interp(tg, t, s); v = np.gradient(g, tg); v[0] = v[-1] = 0.0
        Y = np.column_stack([np.column_stack([np.interp(g, s, c) for c in X.T]), np.full(k, float(viet)), t0 + tg, v])
        ra.append(Y if not ra else Y[1:]); t0 += t[-1]
    return np.vstack(ra)


def tam_chu(net):
    tat = np.vstack([p for p, _ in net]); return (tat.min(0) + tat.max(0)) / 2


def do_giat(D):
    """Kiểm chuỗi tọa độ theo thời gian: gia tốc lớn nhất (mm/s²) và bước nhảy vận tốc lớn nhất giữa hai điểm liền nhau (mm/s)."""
    v = np.diff(D[:, :3], axis=0) / np.diff(D[:, 6])[:, None]; nhay = np.linalg.norm(np.diff(v, axis=0), axis=1)
    return {"a_max": float((nhay / np.diff(D[:, 6])[1:]).max()), "nhay_v_max": float(nhay.max())}
