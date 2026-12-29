"""BƯỚC 7: đơn giản hóa nét. Thu chữ về cỡ viết, thay hàng trăm điểm bằng một đường cong trơn có ít điểm điều khiển.

VÀO   06_thu_tu_net.json
RA    07_net_don_gian.json   co_chu_mm 40; ti_le (cỡ viết / cỡ trên giấy); tam_mm (tâm chữ trên giấy)
                             net: mỗi nét có bac 5, nut (knots), diem_dieu_khien [[x, y]…] của spline, dai_mm, số điểm trước và sau, độ lệch so với tim mực
                             tọa độ: mm ở cỡ viết, gốc ở tâm chữ, X sang phải, Y lên trên

  1. Bỏ móc thừa ngắn hơn 3 mm ở đầu và cuối nét.
  2. Chỗ bút quay đầu đi ngược lại đúng đường cũ: tách hai nhánh ra 1,8 mm thành một vòng nhỏ. Nhờ vậy bút không phải dừng hẳn ở mũi nhọn.
     Nét rộng trung bình 5,6 mm nên vòng này nằm lọt trong nét mực.
  3. Tìm đường cong trơn nhất (độ cong đổi ít nhất) mà không điểm nào lệch quá SAI_SO_MM."""
from pathlib import Path
import numpy as np
from scipy.interpolate import splev, splprep
from scipy.ndimage import gaussian_filter1d
from scipy.sparse import diags
from scipy.sparse.linalg import splu
from ma_nguon.dung_chung.chung import CO_CHU_MM, DAU, bang_ti_le, can, chuan, dai, doc_json, ghi_json, lay_mau_deu

SAI_SO_MM = 0.6             # ở cỡ chữ 40 mm
BUOC_SONG_MM = 30.0         # dao động ngắn hơn chừng này bị san phẳng
MOC_THUA_MM = 3.0
R_VONG_MM = 0.9             # nửa khoảng cách hai nhánh ở chỗ quay đầu
LUOI = 0.25


def ti_le_viet(chu: str, net, u: float) -> float:
    """Hệ số thu về cỡ viết, cùng bảng tỉ lệ với tool: u = chiều cao chữ a, o; b, h, g, k, l, y cao 2,5u; d, đ, p, q 2u; dấu thanh nằm trong ô 0,5u; dấu nặng 0,22u."""
    bang = bang_ti_le(); hop = lambda S: np.ptp(np.vstack(S), axis=0)
    if chu in DAU:
        d = bang["dau_thanh"]
        return u * (d["dau_nang_max_u"] if chu == "NẶNG" else d["o_vuong_u"]) / max(hop(net).max(), 1e-6)
    nhom = bang["nhom_ky_tu"][chu]; chinh = max(net, key=lambda P: dai(P)[-1]); tren, cao = chinh[:, 1].max(), np.ptp(chinh[:, 1])
    than = [P for P in net if P is chinh or not (nhom.get("co_dau_phu") and P[:, 1].max() > tren + 0.15 * cao and P[:, 1].min() >= tren - 0.25 * cao)]
    return u * nhom["tong_cao_u"] / hop(than)[1]


def goc_doi(P, cs: float = 0.8):
    """Góc đổi hướng (độ, có dấu) trong phạm vi ±cs mm quanh từng điểm."""
    s = dai(P); f = lambda x: np.column_stack([np.interp(x, s, c) for c in P.T])
    a, b = P - f(np.maximum(s - cs, 0)), f(np.minimum(s + cs, s[-1])) - P
    g = np.degrees(np.arctan2(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0], (a * b).sum(1))); g[(s < cs) | (s > s[-1] - cs)] = 0
    return s, g


def quay_dau(P, nguong: float = 120.0):
    """Chỉ số các chỗ quay đầu (đổi hướng quá `nguong` độ)."""
    s, g = goc_doi(P); o = []
    for i in np.argsort(-np.abs(g)):
        if abs(g[i]) < nguong:
            break
        if all(abs(s[i] - s[j]) > 2.0 for j in o):
            o.append(int(i))
    return sorted(o)


def bo_moc(P, r):
    """Cắt móc ngắn ở hai đầu nét."""
    for _ in range(2):
        k = quay_dau(P, 75.0); s = dai(P)
        dau = [i for i in k if s[i] < MOC_THUA_MM]; cuoi = [i for i in k if s[-1] - s[i] < MOC_THUA_MM]
        a, b = (max(dau) if dau else 0), (min(cuoi) if cuoi else len(P) - 1)
        if b - a < 8 or (a == 0 and b == len(P) - 1):
            break
        P, r = P[a:b + 1], r[a:b + 1]
    return P, r


def bo_vong(P, nguong: float = 120.0):
    """Tách hai nhánh ở chỗ quay đầu để đường đi thành một vòng nhỏ."""
    s = dai(P); D = np.zeros_like(P); k = quay_dau(P, nguong)
    for n, i in enumerate(k):
        L = min(8.0, *(0.45 * abs(s[i] - s[j]) for j in ([k[n - 1]] if n else []) + ([k[n + 1]] if n + 1 < len(k) else [])), s[i], s[-1] - s[i])
        if L < 0.8:
            continue
        f = lambda x: np.array([np.interp(x, s, c) for c in P.T])
        t = f(s[i]) - f(s[i] - min(2.0, L)); t /= max(np.linalg.norm(t), 1e-9); n1 = np.array([-t[1], t[0]])
        ben = np.sign(sum(float((f(s[i] + x) - f(s[i] - x)) @ n1) for x in np.linspace(0.3 * L, L, 6))) or 1.0       # nhánh ra nằm phía nào
        w = np.clip(1 - np.abs(s - s[i]) / L, 0, 1); w = w * w * (3 - 2 * w)
        D += np.where(s < s[i], -1.0, 1.0)[:, None] * (w * R_VONG_MM * ben)[:, None] * n1
    return P + D, s[k]


def duong_tron(P, sai: float = SAI_SO_MM, L: float = BUOC_SONG_MM, vong=()):
    """Cực tiểu Σ w·|x − d|² + (L/2π)⁶·Σ|x'''|², hai đầu giữ nguyên; tăng w ở chỗ lệch quá `sai`. `vong`: chỗ quay đầu (mm dọc nét), bám sát để vòng không bị bóp lại."""
    s, D, _ = lay_mau_deu(P, LUOI); n, h = len(D), s[1]; L = min(L, s[-1] / 1.5)
    T = diags([-1.0, 3.0, -3.0, 1.0], [0, 1, 2, 3], shape=(n - 3, n)) / h ** 3; TT = (L / (2 * np.pi)) ** 6 * (T.T @ T); w = np.ones(n)
    for x in vong:
        w += 300.0 * np.exp(-0.5 * ((s - x) / 2.0) ** 2)
    for _ in range(80):
        W = w.copy(); W[0] = W[-1] = 1e7
        Y = splu((diags(W) + TT).tocsc()).solve(W[:, None] * D); e = np.linalg.norm(Y - D, axis=1)
        if e.max() <= sai:
            break
        w *= np.exp(gaussian_filter1d(np.log(np.maximum((e / (0.85 * sai)) ** 2, 1.0)), 4))
    return D, Y


def gia_tri(n: dict, buoc: float = 0.5):
    """Tính lại một nét từ spline: (s, điểm cách đều `buoc` mm)."""
    tck = [np.asarray(n["nut"], float), list(np.asarray(n["diem_dieu_khien"], float).T), int(n["bac"])]
    P = np.column_stack(splev(np.linspace(0, 1, max(20, int(n["dai_mm"] / 0.05))), tck)); s, Q, _ = lay_mau_deu(P, buoc)
    return s, Q


def chay(d: Path, chu: str) -> dict:
    N = [np.asarray(x, float) for x in doc_json(can(d, "06_thu_tu_net.json")[0])["net"]]; tl = ti_le_viet(chuan(chu), [x[:, :2] for x in N], CO_CHU_MM)
    tat = np.vstack([x[:, :2] for x in N]); tam = (tat.min(0) + tat.max(0)) / 2; ra = []
    for x in N:
        P, _ = bo_moc((x[:, :2] - tam) * tl, x[:, 2]); V, vong = bo_vong(lay_mau_deu(P, LUOI)[1]); Y = duong_tron(V, vong=vong)[1]; so_vong = len(vong)
        for _ in range(4):                                          # còn chỗ nhọn (hai chỗ quay đầu sát nhau): tách tiếp
            if not quay_dau(Y, 100.0):
                break
            V, vong = bo_vong(lay_mau_deu(Y, LUOI)[1], 100.0); Y = duong_tron(V, 0.4, 12.0, vong)[1]; so_vong += len(vong)
        tck, _ = splprep(Y.T, k=min(5, len(Y) - 1), s=len(Y) * 0.03 ** 2)
        n = {"bac": int(tck[2]), "nut": np.round(tck[0], 7).tolist(), "diem_dieu_khien": np.round(np.column_stack(tck[1]), 4).tolist(), "dai_mm": round(float(dai(Y)[-1]), 2), "so_diem_truoc": len(x), "cho_quay_dau_thanh_vong": so_vong}
        from scipy.spatial import cKDTree
        e = cKDTree(lay_mau_deu((x[:, :2] - tam) * tl, 0.1)[1]).query(gia_tri(n, 0.25)[1])[0]
        ra.append({**n, "lech_tim_muc_max_mm": round(float(e.max()), 2), "lech_tim_muc_tb_mm": round(float(e.mean()), 2)})
    ghi_json(d / "07_net_don_gian.json", {"don_vi": "mm ở cỡ viết, gốc ở tâm chữ, X phải, Y lên", "co_chu_mm": CO_CHU_MM, "ti_le": round(tl, 6), "tam_mm": np.round(tam, 3).tolist(), "net": ra})
    return {"diem": f"{sum(n['so_diem_truoc'] for n in ra)} → {sum(len(n['diem_dieu_khien']) for n in ra)}", "lech_max_mm": max(n["lech_tim_muc_max_mm"] for n in ra), "lech_tb_mm": round(float(np.average([n["lech_tim_muc_tb_mm"] for n in ra], weights=[n["dai_mm"] for n in ra])), 2), "vong": sum(n["cho_quay_dau_thanh_vong"] for n in ra)}
