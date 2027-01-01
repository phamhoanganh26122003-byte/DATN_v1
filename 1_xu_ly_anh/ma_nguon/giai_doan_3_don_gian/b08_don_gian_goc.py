"""BƯỚC 8: đơn giản hóa góc xoay bút. Góc bút là hàm của QUÃNG ĐƯỜNG KÉO, đổi chậm và đều: bút không bao giờ phải dừng lại để xoay.

VÀO   05_but_tren_giay.csv, 07_net_don_gian.json
RA    08_goc_but.csv    net, s_mm (quãng đường từ đầu nét), x_mm, y_mm (điểm mực, cỡ viết, gốc tâm chữ)
                        nghieng_do, huong_do                 góc nghiêng cán bút và phía đuôi bút ngả về
                        roll_do, pitch_do, yaw_do            hệ giấy, không xoắn quanh thân bút
                        nghieng_video_do, huong_video_do     góc đo trong video ở đúng chỗ đó, để so (trống nếu khung hình đó không đo được)

  1. Ghép từng khung hình lúc bút chạm giấy với một điểm trên nét, chỉ tiến không lùi (quy hoạch động), để chỗ nét cắt nhau không lấy nhầm góc.
  2. Tìm đường góc trơn nhất gần với góc đo; dao động ngắn hơn BUOC_SONG_MM bị san phẳng, quãng nhấc bút giữa hai nét cũng tính là đường đi.
  3. Không đổi quá XOAY_TOI_DA (chữ E: XOAY_RIENG) độ mỗi mm kéo; nghiêng không quá 45 độ. Bỏ phần tay xoắn bút quanh thân."""
from pathlib import Path
import numpy as np
from scipy.sparse import diags
from scipy.sparse.linalg import splu
from ma_nguon.dung_chung.chung import NGHIENG_TOI_DA_DO, R_sang_rpy, can, doc_csv, doc_json, ghi_csv, phang_sang_R
from ma_nguon.giai_doan_3_don_gian.b07_don_gian_net import gia_tri

XOAY_TOI_DA = 0.5           # độ / mm ở cỡ chữ 40 mm
XOAY_RIENG = {"E": 0.9}     # chữ E: tay xoay nhanh ở đuôi chữ, 0,5 thì góc lệch video trung bình 5,1 độ, 0,9 còn 2,8 (tool cho tới 1,0)
BUOC_SONG_MM = 60.0
KHONG_MM = 12.0             # quãng thêm cho lúc nhấc lên, hạ xuống giữa hai nét
DAU_NHO_MM = 45.0           # cả chữ ngắn hơn chừng này (5 dấu thanh) thì giữ một góc cố định


def phang_tu(ng, hu):
    """Góc nghiêng, hướng đuôi bút ngả (độ) → (nghiêng × hướng) phẳng của trục bút hướng ra mũi."""
    h = np.radians(np.asarray(hu, float)); return -np.column_stack([ng * np.cos(h), ng * np.sin(h)])


def ghep_khung(M: np.ndarray, P: np.ndarray, sigma: float) -> np.ndarray:
    """Khung hình i (điểm mực M) → chỉ số điểm trên nét P, không giảm. `sigma`: sai lệch thường gặp giữa trục bút và nét (cùng đơn vị)."""
    E = np.minimum(((M[:, None] - P[None]) ** 2).sum(2) / sigma ** 2, 25.0); n = len(P); phat = 0.02; j = np.arange(n)
    C = E[0] + 0.02 * j; B = np.zeros(E.shape, int)
    for t in range(1, len(M)):
        x = C - phat * j; m = np.minimum.accumulate(x); B[t] = np.maximum.accumulate(np.where(x <= m, j, 0)); C = m + phat * j + E[t]
    k = np.empty(len(M), int); k[-1] = int((C + 0.02 * (n - 1 - j)).argmin())
    for t in range(len(M) - 1, 0, -1):
        k[t - 1] = B[t][k[t]]
    return k


def duong_goc(s: np.ndarray, u_do: np.ndarray, w: np.ndarray, L: float) -> np.ndarray:
    """Đường góc trơn nhất trên lưới s: Σ w|u − u_đo|² + (L/2π)⁴ Σ|u''|²; chỗ không đo được có w = 0 và được nối trơn."""
    n = len(s); h = s[1] - s[0]; T = diags([1.0, -2.0, 1.0], [0, 1, 2], shape=(n - 2, n)) / h ** 2
    return splu((diags(w + 1e-9) + (L / (2 * np.pi)) ** 4 * (T.T @ T)).tocsc()).solve(w[:, None] * u_do)


def chay(d: Path, chu: str = "") -> dict:
    f1, f2 = can(d, "05_but_tren_giay.csv", "07_net_don_gian.json"); B, N = doc_csv(f1), doc_json(f2)
    c = (B["cham_giay"] > .5) & np.isfinite(B["muc_x_mm"]); net = [gia_tri(n) for n in N["net"]]
    # lưới chung cho cả chữ: các nét nối tiếp, giữa hai nét là quãng nhấc bút
    s0, dau, P = 0.0, [], []; xoay = XOAY_RIENG.get(chu.strip().upper(), XOAY_TOI_DA)
    for i, (s, Q) in enumerate(net):
        if i:
            s0 += KHONG_MM + float(np.linalg.norm(Q[0] - net[i - 1][1][-1]))
        dau.append(s0); P.append(Q); s0 += s[-1]
    P_, s_ = np.vstack(P), np.concatenate([a + s for a, (s, _) in zip(dau, net)]); h = 0.5; g = np.arange(0, s0 + h, h)
    if c.sum() >= 3:
        M = (np.column_stack([B["muc_x_mm"], B["muc_y_mm"]])[c] - N["tam_mm"]) * N["ti_le"]; u = phang_tu(B["nghieng_do"][c], B["huong_do"][c])
        for _ in range(3):                                          # trục bút lệch đều khỏi nét vì lông cong: trừ độ lệch trung vị rồi ghép lại
            k = ghep_khung(M, P_, 6.0 * N["ti_le"]); M = M + np.median(P_[k] - M, axis=0)
        o = np.clip(np.rint(s_[k] / h).astype(int), 0, len(g) - 1); W = np.bincount(o, minlength=len(g)).astype(float); U = np.column_stack([np.bincount(o, u[:, j], len(g)) for j in (0, 1)]) / np.maximum(W, 1)[:, None]
        L = BUOC_SONG_MM if s0 > DAU_NHO_MM else 1e4                   # dấu nhỏ: một góc cố định
        w = np.minimum(W, 3.0)
        for _ in range(30):
            Y = duong_goc(g, U, w, L) if L < 1e4 else np.repeat((W[:, None] * U).sum(0)[None] / W.sum(), len(g), 0)
            if np.linalg.norm(np.diff(Y, axis=0), axis=1).max() <= xoay * h:
                break
            L *= 1.12
    else:
        Y, k = np.zeros((len(g), 2)), np.array([], int)
    th = np.hypot(*Y.T); Y = Y * np.minimum(1.0, NGHIENG_TOI_DA_DO / np.maximum(th, 1e-9))[:, None]
    ra = np.column_stack([np.interp(s_, g, Y[:, j]) for j in (0, 1)]); R = phang_sang_R(ra); rpy = R_sang_rpy(R)
    vd = np.full((len(P_), 2), np.nan); lech = np.zeros(0)
    if len(k):
        for i in np.unique(k):
            v = u[k == i].mean(0); vd[i] = np.hypot(*v), np.degrees(np.arctan2(-v[1], -v[0]))
        a, b = phang_sang_R(u)[:, :, 2], R[k][:, :, 2]; lech = np.degrees(np.arccos(np.clip((a * b).sum(1), -1, 1)))
    ghi_csv(d / "08_goc_but.csv", {"net": np.concatenate([np.full(len(q), i + 1) for i, q in enumerate(P)]), "s_mm": np.concatenate([s for s, _ in net]), "x_mm": P_[:, 0], "y_mm": P_[:, 1], "nghieng_do": np.hypot(*ra.T),
                                    "huong_do": np.degrees(np.arctan2(-ra[:, 1], -ra[:, 0])), "roll_do": rpy[:, 0], "pitch_do": rpy[:, 1], "yaw_do": rpy[:, 2], "nghieng_video_do": vd[:, 0], "huong_video_do": vd[:, 1]})
    ds = np.diff(s_); trong = ds < 1.0; q = np.linalg.norm(np.diff(ra, axis=0), axis=1)[trong]
    return {"nghieng_do": [round(float(x), 1) for x in np.percentile(np.hypot(*ra.T), [0, 50, 100])], "tong_xoay_do": round(float(q.sum())), "xoay_nhanh_nhat_do_mm": round(float((q / ds[trong]).max()), 2),
            "lech_goc_video_trung_vi_do": round(float(np.median(lech)), 1) if len(lech) else None, "lech_95_do": round(float(np.percentile(lech, 95)), 1) if len(lech) else None}
