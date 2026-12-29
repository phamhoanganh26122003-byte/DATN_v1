"""Phần chính của BƯỚC 6: đường nét đi như TAY trong video, và vừa khít vết mực.

Vì sao không lấy thẳng khung xương (đường tim) của vết mực: ở chỗ nét gặp nhau khung xương bị kéo gãy vào ngã ba [1], và ở đầu nét to, nơi tay đi một vòng, nó rút
thành một vạch. Đường bút đo trong video không có hai lỗi đó, nhưng lệch vết mực vài mm vì lông bút trễ sau tay cầm [2]. Nên ghép cả hai:

  1. ghep        nét cũ (đã biết thứ tự, chiều) ↔ thời gian trong video, chỉ tiến không lùi.
  2. dan         đường dẫn: đường điểm mực của bút theo thời gian, trừ phần lông trễ; bút chạm giấy liên tục thì lấy trọn. Chỗ video mất đo mới mượn nét cũ.
  3. co_cho_vua  tay đi rộng hơn vệt mực: co và dời cả nét cho vừa.
     neo         chỗ nét đứng riêng: dời đường dẫn vào đúng giữa vết mực. Gần ngã ba, chỗ hai lượt trùng nhau, đầu nét to: không tin khung xương, độ dời nối trơn qua.
  4. khit        chỉnh lần cuối độ dời (trơn) và bề rộng để nét tô phủ vừa khít vết mực; mỗi bước giữ dáng của đường dẫn. Cùng cách làm với [3], nhưng khởi đầu từ đường
                 tay đo thật chứ không từ khung xương.

[1] Su, Cao, Wang. Interpretation of ambiguous zone to improve thinning results of handwritten Chinese characters. Int. J. Pattern Recognition and Artificial Intelligence 24(2), 303-320,
    2010. doi:10.1142/S0218001410007932
[2] Karimov và cs. Physically Motivated Model of a Painting Brush for Robotic Painting and Calligraphy. Robotics 13(6), 94, 2024. doi:10.3390/robotics13060094
[3] Wang và cs. Robot Calligraphy using Pseudospectral Optimal Control in Conjunction with a Novel Dynamic Brush Model. arXiv:1911.08002

Các hằng số dưới đây là LỰA CHỌN (thử trên 34 chữ), không phải số đo."""
import cv2
import numpy as np
from scipy.interpolate import BSpline
from scipy.linalg import block_diag, solve_triangular
from scipy.ndimage import gaussian_filter1d, map_coordinates
from scipy.optimize import minimize
from scipy.sparse import diags
from scipy.sparse.linalg import splu
from scipy.spatial import cKDTree
from ma_nguon.dung_chung.chung import PPM, anh_sang_giay, dai, giay_sang_anh, lay_mau_deu

Z_XET_MM = 8.0              # chỉ xét khung hình mũi bút thấp hơn mức này
SIGMA_MM = 6.0              # độ lệch thường gặp giữa điểm mực của trục bút và nét
LONG_TRE_MM = (0.0, 3.0, 6.0)   # thử các độ trễ lông, lấy mức khớp vết mực nhất
XA_MUC_MM = 9.0             # điểm bút xa vết mực hơn mức này thì coi là đo hỏng
HO_KHUNG, NHAY_MM = 6, 8.0  # hở quá 6 khung hình hoặc nhảy quá 8 mm: coi là mất đo
NET_NGAN_MM = 25.0          # dấu chấm: giữ nét cũ
BUOC_MM = 1.5               # khoảng cách điểm trên đường dẫn
LUOI_MM = 2.0               # ô lưới khi so nét tô với vết mực
UON = (6.0, 2.0, 0.9)       # độ cứng của độ dời, nới dần
GIU_DANG = 0.6              # hai điểm gần nhau phải dời gần như nhau: nét không bị gập
GIU_DOC, GIU_DAU_MANH = 0.15, 20.0     # giữ điểm không trượt dọc nét; giữ đầu nét mảnh tại chỗ
LAP = 400                   # trần số vòng lặp, thường hội tụ sớm hơn


def _tra(anh, P):
    u = np.round(giay_sang_anh(P)).astype(int); return anh[np.clip(u[:, 1], 0, anh.shape[0] - 1), np.clip(u[:, 0], 0, anh.shape[1] - 1)]


def keo_theo(M, L):
    """Vết lông bị kéo theo tay cầm: vết chỉ nhích về phía tay khi tay cách nó quá L mm."""
    Q = M.copy()
    for i in range(1, len(M)):
        v = M[i] - Q[i - 1]; d = np.hypot(*v); Q[i] = Q[i - 1] + v * max(0.0, 1 - L / max(d, 1e-9))
    return Q


def ghep(A, Q, cham):
    """Điểm trên nét cũ A → khung hình của đường bút Q, không lùi. Bỏ qua khung đang chạm giấy bị phạt nhẹ. Trả (khung, sai lệch²/σ²)."""
    E = np.minimum(((A[:, None] - Q[None]) ** 2).sum(2) / SIGMA_MM ** 2, 16.0); ph = np.cumsum(0.03 * cham); j = np.arange(len(Q)); C = E[0] + ph; B = np.zeros(E.shape, np.int32)
    for i in range(1, len(A)):
        x = C - ph; m = np.minimum.accumulate(x); B[i] = np.maximum.accumulate(np.where(x <= m, j, 0)); C = m + ph + E[i]
    k = np.empty(len(A), int); k[-1] = int((C - ph).argmin())
    for i in range(len(A) - 1, 0, -1):
        k[i - 1] = B[i][k[i]]
    return k, E[np.arange(len(A)), k]


def dan(S, B, tre, xa_muc):
    """Đường dẫn từng nét và phần nét ghép được với video (0..1). S: nét cũ cách đều 1 mm."""
    f = np.flatnonzero(np.isfinite(B["muc_x_mm"]) & (B["z_mm"] < Z_XET_MM)); M = np.column_stack([B["muc_x_mm"], B["muc_y_mm"]])[f]; cham = (B["cham_giay"][f] > .5).astype(float); Q = []
    for m in np.split(M, np.flatnonzero((np.diff(f) > HO_KHUNG) | (np.linalg.norm(np.diff(M, axis=0), axis=1) > 12)) + 1):
        Q.append(keo_theo(gaussian_filter1d(m, 1.5, axis=0, mode="nearest") if len(m) > 3 else m, tre))
    Q = np.vstack(Q); A = np.vstack(S); net = np.concatenate([np.full(len(s), i) for i, s in enumerate(S)]); dich = np.zeros(2)
    for _ in range(3):                                              # trục bút lệch đều khỏi nét: trừ độ lệch trung vị rồi ghép lại
        k, e = ghep(A, Q + dich, cham); g = e < 4
        if g.sum() > 5:
            dich = np.median((A - Q[k])[g], axis=0)
    Q = Q + dich; dut = np.r_[True, (np.diff(f) > HO_KHUNG) | (np.linalg.norm(np.diff(Q, axis=0), axis=1) > NHAY_MM)]; ma = np.cumsum(dut); gan = _tra(xa_muc, Q) < XA_MUC_MM; tot_ = (cham > .5) & gan
    dau, cuoi = [], [0]
    for i in range(len(S)):
        q = np.flatnonzero(net == i); g = q[e[q] < 6.0]; g = g if len(g) else q; dau.append(k[g[0]]); cuoi.append(k[g[-1]] + 1)
    dau.append(len(Q)); ra = []
    for i, s in enumerate(S):
        q = net == i; kk, a, n = k[q], np.flatnonzero(e[q] < 6.0), len(s)
        if len(a) < 0.25 * n:
            ra.append((s, 0.0)); continue
        j0, j1 = kk[a[0]], kk[a[-1]]
        while j0 > cuoi[i] and tot_[j0 - 1] and not dut[j0]:       # lấy trọn quãng bút còn chạm giấy ở hai đầu nét, không lấn sang nét khác
            j0 -= 1
        while j1 < dau[i + 1] - 1 and tot_[j1 + 1] and not dut[j1 + 1]:
            j1 += 1
        c = np.flatnonzero(tot_[j0:j1 + 1]) + j0
        if len(c) < 5:
            ra.append((s, 0.0)); continue
        j0, j1, g = c[0], c[-1], []

        def vt(h):                                                  # khung hình → điểm trên nét cũ: gần nhất, trong quãng đã ghép với khung đó
            x, y = np.searchsorted(kk[a], h, "left"), np.searchsorted(kk[a], h, "right"); u = np.arange(max(0, a[max(x - 1, 0)] - 3), min(n, a[min(y, len(a) - 1)] + 4)); return int(u[np.linalg.norm(s[u] - Q[h], axis=1).argmin()])
        for m in np.unique(ma[j0:j1 + 1]):
            h = np.flatnonzero((ma[j0:j1 + 1] == m) & gan[j0:j1 + 1]) + j0
            if len(h) < 3:
                continue
            if g:                                                   # quãng mất đo: mượn nét cũ, dời cho khớp hai đầu
                u0, u1 = vt(g[-1][1]), vt(h[0]); w = np.linspace(0, 1, max(u1 - u0, 1) + 1)[1:-1, None]
                if len(w):
                    g.append((s[u0 + 1:u1] + (1 - w) * (Q[g[-1][1]] - s[u0]) + w * (Q[h[0]] - s[u1]), h[0]))
            g.append((Q[h], h[-1]))
        if not g:
            ra.append((s, 0.0)); continue
        G = np.vstack([x for x, _ in g]); u0, u1 = vt(j0), vt(g[-1][1])
        if j0 > 0 and u0 > 3 and (dut[j0] or cham[j0 - 1] > .5):    # không thấy lúc đặt bút: mượn đầu nét cũ
            G = np.vstack([s[:u0] + (G[0] - s[u0]) * np.linspace(0, 1, u0)[:, None], G])
        if n - 1 - u1 > 2:                                          # bút nhấc dần, mực còn mảnh: đuôi nét theo vết mực
            G = np.vstack([G, s[u1 + 1:] + (G[-1] - s[u1]) * np.linspace(1, 0, n - 1 - u1)[:, None]])
        else:                                                       # đã hết nét mà bút còn chạm giấy: cắt ở chỗ tới cuối vết mực
            l = dai(G); v = np.flatnonzero(l > l[-1] - 18); G = G[:v[np.linalg.norm(G[v] - s[-1], axis=1).argmin()] + 1]
        G = lay_mau_deu(G[np.r_[True, np.linalg.norm(np.diff(G, axis=0), axis=1) > 1e-6]], 1.0)[1]
        ra.append((lay_mau_deu(gaussian_filter1d(G, 2.0, axis=0, mode="nearest"), BUOC_MM)[1], len(a) / n))
    return ra


def nga_ba(tim):
    """Tâm các ngã ba của khung xương."""
    goc = tim.min(0); ij = np.round((tim - goc) * PPM).astype(int) + 2; a = np.zeros(ij.max(0) + 3, np.uint8); a[ij[:, 0], ij[:, 1]] = 1
    b = ((cv2.filter2D(a, -1, np.ones((3, 3), np.float32)) * a) >= 4).astype(np.uint8); k, l = cv2.connectedComponents(b)
    return np.array([(np.argwhere(l == i).mean(0) - 2) / PPM + goc for i in range(1, k)]).reshape(-1, 2)


def co_cho_vua(G, s, lan=3):
    """Tay đi rộng hơn vệt mực vì lông bút trễ: co (hoặc giãn) theo hai trục và dời cả nét để khớp nét cũ s nhất."""
    from ma_nguon.giai_doan_3_don_gian.b08_don_gian_goc import ghep_khung
    P = G
    for _ in range(lan):
        q = s[ghep_khung(P, s, SIGMA_MM)]; g = np.linalg.norm(q - P, axis=1) < 20; Q = []
        if g.sum() < 10: return G
        for a, b in zip(G.T, q.T):
            m, n = a[g].mean(), b[g].mean(); k = ((a[g] - m) @ (b[g] - n) + 400) / ((a[g] - m) @ (a[g] - m) + 400); Q.append(n + np.clip(k, .7, 1.15) * (a - m))
        P = np.column_stack(Q)
    return P


def neo(G_net, S, tim, sau, L=25.0):
    """Dời đường dẫn vào giữa vết mực ở chỗ tin được khung xương, nối trơn qua chỗ không tin."""
    from ma_nguon.giai_doan_3_don_gian.b08_don_gian_goc import ghep_khung
    S = [lay_mau_deu(s, .5)[1] for s in S]; A = np.vstack(S); vi_tri = np.concatenate([np.arange(len(x)) * .5 + 1e4 * i for i, x in enumerate(S)]); r = _tra(sau, A); tin = np.ones(len(A)); J = nga_ba(tim)
    for c, b in zip(J, np.maximum(_tra(sau, J), 2.0) if len(J) else ()):
        tin *= np.clip((np.linalg.norm(A - c, axis=1) / b - 1.1) / .6, 0, 1)
    for i, o in enumerate(cKDTree(A).query_ball_point(A, 2.5)):
        if np.any(np.abs(vi_tri[o] - vi_tri[i]) > 12):              # hai lượt đi trùng nhau
            tin[i] = 0
    ra, g0 = [], 0
    for G, s in zip(G_net, S):
        G = co_cho_vua(G, s); n, m = len(s), len(G); w, b = tin[g0:g0 + n].copy(), r[g0:g0 + n]; g0 += n; d = np.arange(n) * .5
        if b[0] > 5: w *= np.clip((d - 1.3 * b[0] + 1) / 3, 0, 1)
        if b[-1] > 5: w *= np.clip((d[-1] - d - 1.3 * b[-1] + 1) / 3, 0, 1)
        k = ghep_khung(G, s, SIGMA_MM); T = np.gradient(s, axis=0); T /= np.maximum(np.linalg.norm(T, axis=1), 1e-9)[:, None]
        e = s[k] - G; e = e - .7 * (e * T[k]).sum(1)[:, None] * T[k]; W = w[k] * (np.linalg.norm(e, axis=1) < 20)                 # chủ yếu dời ngang nét
        for j, bj in ((0, b[:24].max()), (-1, b[-24:].max())):      # cả 12 mm đầu nét đều mảnh: trùng đầu vết mực
            if bj < 6 and np.linalg.norm(s[j] - G[j]) < 22:
                e[j] = s[j] - G[j]; W[j] = 12.0
        D = diags([1., -2., 1.], [0, 1, 2], shape=(m - 2, m)) / BUOC_MM ** 2
        ra.append(G + splu((diags(W + 1e-4) + (L / (2 * np.pi)) ** 4 * (D.T @ D)).tocsc()).solve(W[:, None] * e) if W.sum() > 5 else G)
    return ra


def _nen(n, buoc):
    m = max(4, int(round((n - 1) * BUOC_MM / buoc)) + 3); t = np.r_[[0] * 3, np.linspace(0, 1, m - 2), [1] * 3]
    return BSpline.design_matrix(np.clip(np.linspace(0, 1, n), 0, 1 - 1e-12), t, 3).toarray().astype(np.float32)


def khit(G_net, muc):
    """Cực tiểu Σ(nét tô − vết mực)² + uốn của độ dời + đổi bề rộng + phần nét ra khỏi mực. Trả [(P, bán kính)]."""
    b = int(LUOI_MM * PPM); H, W = muc.shape; trong = (muc > 0).astype(np.uint8); m = cv2.resize(trong.astype(np.float32), (W // b, H // b), interpolation=cv2.INTER_AREA)
    xa = cv2.distanceTransform((m < .5).astype(np.uint8), cv2.DIST_L2, 5) * LUOI_MM; v, u = np.nonzero(xa < 14); O = anh_sang_giay(np.column_stack([(u + .5) * b - .5, (v + .5) * b - .5])).astype(np.float32); y = m[v, u]
    mep = cv2.distanceTransform(trong, cv2.DIST_L2, 5) / PPM; r0 = float(np.median(mep[trong > 0])); sau = cv2.GaussianBlur((mep - cv2.distanceTransform(1 - trong, cv2.DIST_L2, 5) / PPM).astype(np.float32), (0, 0), 3); gy, gx = np.gradient(sau); can_sau = max(1.5, .35 * r0)
    Bd, Br = [_nen(len(g), 9.0) for g in G_net], [_nen(len(g), 7.0) for g in G_net]; D, R, G = block_diag(*Bd), block_diag(*Br), np.vstack(G_net).astype(np.float32); K = D.shape[1]
    T = lambda k, b=2: np.diff(np.eye(k), b, axis=0); T1 = block_diag(*[T(x.shape[1], 1) for x in Bd]); Td, Tr = block_diag(*[T(x.shape[1]) for x in Bd]), block_diag(*[T(x.shape[1]) for x in Br]); tau, mem, dt = .7, .8, LUOI_MM ** 2
    tt = np.vstack([np.gradient(g, axis=0) for g in G_net]); tt /= np.maximum(np.linalg.norm(tt, axis=1), 1e-9)[:, None]; giu = np.full(len(G), GIU_DOC); n0 = 0         # hướng nét; mức giữ không cho điểm trượt dọc nét
    for g in G_net:
        for j, q in ((n0, g[:8]), (n0 + len(g) - 1, g[-8:])):
            if _tra(mep, q).max() < 6.0: giu[j] = GIU_DAU_MANH       # đầu nét mảnh đã neo đúng đầu vết mực
        n0 += len(g)

    def f(x, uon):
        d, lr = x[:2 * K].reshape(K, 2), x[2 * K:]; X = G + (D @ d).astype(np.float32); r = np.exp(R @ lr).astype(np.float32)
        dx, dy = O[:, None, 0] - X[None, :, 0], O[:, None, 1] - X[None, :, 1]; q = np.sqrt(dx * dx + dy * dy + 1e-6); s = q - r; mn = s.min(1); w = np.exp((mn[:, None] - s) / tau); Z = w.sum(1); w /= Z[:, None]
        c = 1 / (1 + np.exp(np.clip((mn - tau * np.log(Z / 3.0)) / mem, -40, 40))); e = c - y; gw = (-2 * e * c * (1 - c) / mem * dt)[:, None] * w; gq = gw / q                                       # đạo hàm theo khoảng cách
        uv = giay_sang_anh(X)[:, ::-1].T; h = np.maximum(0, can_sau - map_coordinates(sau, uv, order=1, mode="nearest")); gn = np.column_stack([map_coordinates(gx, uv, order=1, mode="nearest"), -map_coordinates(gy, uv, order=1, mode="nearest")]) * PPM
        gX = -np.column_stack([(gq * dx).sum(0), (gq * dy).sum(0)]).astype(float) - .8 * h[:, None] * gn; ud, u1, ur, X_ = Td @ d, T1 @ d, Tr @ lr, D @ d; doc = (X_ * tt).sum(1)
        E = float((e.astype(float) ** 2).sum()) * dt + .4 * (h ** 2).sum() + uon * (ud ** 2).sum() + GIU_DANG * (u1 ** 2).sum() + .01 * (X_ ** 2).sum() + (giu * doc ** 2).sum() + 300 * (ur ** 2).sum()
        return E, np.r_[(D.T @ (gX + .02 * X_ + 2 * (giu * doc)[:, None] * tt) + 2 * uon * (Td.T @ ud) + 2 * GIU_DANG * (T1.T @ u1)).ravel(), R.T @ (-gw.sum(0) * r).astype(float) + 600 * (Tr.T @ ur)]
    x = np.r_[np.zeros(2 * K), np.full(R.shape[1], np.log(1.3 * r0))]
    vet = lambda M: solve_triangular(np.linalg.cholesky(M), np.eye(len(M)), lower=True).T       # đổi biến theo độ cong ước lượng của hàm mục tiêu: hội tụ hẳn, không dừng giữa chừng
    for uon in UON:
        Cd, Cr = vet(1.3 * D.T @ D + 2 * uon * Td.T @ Td + 2 * GIU_DANG * T1.T @ T1), vet(1.3 * r0 ** 2 * R.T @ R + 600 * Tr.T @ Tr); goc = x

        def ff(u):
            E, g = f(goc + np.r_[(Cd @ u[:2 * K].reshape(K, 2)).ravel(), Cr @ u[2 * K:]], uon); return E, np.r_[(Cd.T @ g[:2 * K].reshape(K, 2)).ravel(), Cr.T @ g[2 * K:]]
        u = minimize(ff, np.zeros(len(x)), jac=True, method="L-BFGS-B", options=dict(maxiter=LAP, maxcor=20, ftol=1e-7 if uon == UON[-1] else 1e-4)).x; x = goc + np.r_[(Cd @ u[:2 * K].reshape(K, 2)).ravel(), Cr @ u[2 * K:]]
    cat = np.cumsum([len(g) for g in G_net])[:-1]; return list(zip(np.split(G + D @ x[:2 * K].reshape(K, 2), cat), np.split(np.exp(R @ x[2 * K:]), cat)))


def duong_tay(S_net, B, tim, muc):
    """Nét cũ, đo bút (bước 5), khung xương, vết mực → [(P cách đều 0,5 mm, bán kính)] và thông tin."""
    S = [lay_mau_deu(s, 1.0)[1] for s in S_net]; A = np.vstack(S); xa = cv2.distanceTransform((muc == 0).astype(np.uint8), cv2.DIST_L2, 5) / PPM; sau = cv2.distanceTransform((muc > 0).astype(np.uint8), cv2.DIST_L2, 5) / PPM; kq = []
    for L in LONG_TRE_MM:
        g = dan(S, B, L, xa); kq.append((float(np.mean([np.minimum(cKDTree(A).query(p)[0], 10).mean() for p, _ in g])), L, g))
    _, L, g = min(kq, key=lambda z: z[0]); theo = [t if dai(s)[-1] >= NET_NGAN_MM else 0.0 for s, (_, t) in zip(S, g)]; G = [p if t > 0 else lay_mau_deu(s, BUOC_MM)[1] for s, (p, _), t in zip(S, g, theo)]
    ra = [None] * len(S); i = [j for j, t in enumerate(theo) if t > 0]
    if i:
        G = neo(G, S, tim, sau); N = khit([lay_mau_deu(x, BUOC_MM)[1] for x in G], muc)
        for j in i:
            P, r = N[j]; s, Q, _ = lay_mau_deu(P, 0.5); ra[j] = (Q, np.maximum(np.interp(s, dai(P), r), .25))
    return ra, {"theo_video_%": [round(100 * t) for t in theo], "long_tre_mm": L}
