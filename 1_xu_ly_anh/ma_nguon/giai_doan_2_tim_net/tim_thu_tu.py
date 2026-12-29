"""Tìm thứ tự và chiều nét của một chữ chưa từng thấy, từ vết mực và chuyển động của bút trong video.

    from ma_nguon.giai_doan_2_tim_net.tim_thu_tu import tim_thu_tu
    net, chac = tim_thu_tu(tim, but, muc)        # net: danh sách mảng (n, 2) mm theo chiều viết; chac = True nếu chương trình tin kết quả của mình
    python cham_thu_tu.py tim_thu_tu             # chấm trên 24 chữ

VÀO  tim: các điểm trên đường tim nét (mm, chưa có thứ tự); but: các cột của 05_but_tren_giay.csv; muc: mặt nạ mực 04_muc.png.
Không nhận tên chữ, không đọc đáp án, không so với nét mẫu của chữ nào.

CÁCH LÀM
1. Chia lần đặt bút: lông bút mềm nên trục bút cao tới 5 mm mà vẫn lướt dọc vết mực thì ngọn lông còn quệt giấy, tính là đang viết; đứt "chạm giấy" ngắn mà bút chưa nhấc cao (dưới 6 mm, dưới 2,5 giây) thì vẫn là một nét.
2. Lông bút mềm nên ngọn bút bị kéo lê sau trục bút. Mực được coi là nằm đâu đó trên đoạn từ ngọn lông (trễ 20 mm) tới trục bút, không phải tại một điểm lệch cố định.
3. Ghép từng mốc 2 mm của đường bút với một điểm trên đường tim bằng Viterbi: gần đoạn đó (chỗ mực rộng thì cho lệch nhiều hơn), đi được quãng tương đương, và đi cùng chiều bút, nên
   ở chỗ nét cắt nhau đường đi thẳng qua thay vì rẽ. Ghép xong thì ước lượng lại độ lệch (đổi chậm dọc nét) rồi ghép lại, 4 vòng.
4. Lúc nhấc, trục bút rời giấy trước khi lông hết quệt mực, nên hai đầu nét được nối tới đầu mút còn trống của vết mực nếu đi tiếp cùng hướng. Chỗ bút quặt lại thì nét đi tới tận nơi trục bút tới rồi mới quay về.
5. Mực đứt giữa nét (bút khô): trước khi làm các bước trên, bắc một đoạn thẳng qua chỗ đứt nếu bút vẫn chạm giấy đi từ bên này sang bên kia. Kết quả loại này luôn báo KHÔNG chắc.
6. Tin hay không: làm lại với 7 bộ tham số khác và 3 lần xê dịch đường bút 4 mm; chỉ báo chắc khi mọi lần ra cùng một thứ tự, đường bút khớp vết mực và không trôi lúc nhiều lúc ít, vết mực được đi hết,
   nét không đi tới đi lui, và không có chỗ nhấc bút mập mờ. Mọi ngưỡng ở CHAC, chọn trên dữ liệu bút bị làm hỏng (hạt 1000-3002), kiểm lại trên hạt khác."""
import cv2
import numpy as np
from scipy.ndimage import gaussian_filter1d, map_coordinates
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components, dijkstra
from scipy.spatial import cKDTree
from ma_nguon.dung_chung.chung import PPM, anh_sang_giay, dai, giay_sang_anh, lay_mau_deu
from ma_nguon.giai_doan_2_tim_net.b06_thu_tu_net import keo_ve_tim

TS = dict(buoc=2.,                                               # mm giữa hai mốc trên đường bút
          z_nha=6., t_nha=2.5, t_mat=1.35,                       # đứt chạm giấy mà bút cao dưới z_nha mm và ngắn hơn t_nha giây: chưa nhấc bút; không đo được độ cao thì chỉ tin tới t_mat giây (nhấc thật trong 28 chữ: cao từ 27 mm, lâu từ 1,1 giây)
          z_long=5., xa_long=14.,                                # trục bút thấp hơn z_long mm và cách vết mực dưới xa_long mm: ngọn lông còn chạm giấy
          le=20., sig=5., beta=.6, tran=9.,                      # độ dài kéo lê (mm); dung sai vị trí (mm) và phần cộng thêm theo nửa bề rộng nét; trần của giá lệch
          tau=2.5, huong=.6, xa=10.,                             # dung sai quãng đi (mm); giá đi ngược chiều bút; quãng đi tối đa mỗi bước (mm)
          vong=4, muot=15., co=.7,                               # số vòng ước lượng lại độ lệch; độ lệch được làm mượt trên bao nhiêu mm; giữ lại bao nhiêu phần
          h_dai=8., dai_toi_da=110., cos_dai=.3,                  # nối đầu nét: hướng lấy trên h_dai mm cuối; nối xa nhất; cos góc lệch nhỏ nhất
          dut_xa=25.)                                            # vết mực đứt (bút khô) dài tới chừng này mm thì nối lại nếu bút vẫn chạm giấy đi qua
KHAC = (dict(le=12.), dict(le=28.), dict(beta=1., sig=6.), dict(beta=.2, sig=5.), dict(huong=.2), dict(huong=1.2, tau=1.6), dict(co=0.))          # các bộ tham số để thử lại
RUNG = 3, 4., 20.                                              # và làm lại 3 lần với đường bút bị xê dịch ngẫu nhiên 4 mm, đổi chậm trên khoảng 20 mốc
CHAC = dict(gia=.35, phu=97., lech_dtw=3., lech_xe=4., mat_giay=.5, z_mo=(3., 15.), ti_le=(.5, 1.35), xa_muc=(12., 10.), xa_but=13., moi=.25, thieu=(16., 28.), noi_dai=80., troi=(6.6, 17.), di_lai=1.36)                            # ngưỡng để báo chắc, xem xet_tin()


def luot_giay(but, muc, ts):
    """Khung hình mà ngọn lông còn quệt giấy dù trục bút đã nhấc: trục thấp, lướt gần vết mực, và liền với một lần chạm giấy thật."""
    co = np.isfinite(but["muc_x_mm"]) & np.isfinite(but["muc_y_mm"]) & np.isfinite(but["z_mm"]); c = (but["cham_giay"] > .5) & np.isfinite(but["muc_x_mm"]); l = np.zeros(len(c), bool)
    if muc is None or not co.any(): return c
    q = giay_sang_anh(np.column_stack([but["muc_x_mm"][co], but["muc_y_mm"][co]]).astype(float)); ngoai = cv2.distanceTransform((muc == 0).astype(np.uint8), cv2.DIST_L2, 5) / PPM; l[co] = (but["z_mm"][co] < ts["z_long"]) & (map_coordinates(ngoai, [q[:, 1], q[:, 0]], order=1, mode="constant", cval=99.) < ts["xa_long"])
    m = np.diff(np.r_[0, (c | l).astype(int), 0]); o = np.zeros(len(c), bool)
    for a, b in zip(np.flatnonzero(m == 1), np.flatnonzero(m == -1)): o[a:b] = c[a:b].any()
    return o


def lan_cham(but, ts, muc=None):
    """Các lần đặt bút (đầu, cuối) theo khung hình, và các chỗ đứt mập mờ (có thể là nhấc bút, có thể không)."""
    c = luot_giay(but, muc, ts); m = np.diff(np.r_[0, c.astype(int), 0]); o, mo = [], []
    for a, b in zip(np.flatnonzero(m == 1), np.flatnonzero(m == -1)):
        if o:
            z = but["z_mm"][o[-1][1]:a]; z = z[np.isfinite(z)]; cao = z.max() if len(z) else 0.; giay = but["t_s"][a] - but["t_s"][o[-1][1] - 1]
            if CHAC["z_mo"][0] < cao < CHAC["z_mo"][1] or (cao >= CHAC["z_mo"][1] and giay < .4) or (cao <= CHAC["z_mo"][0] and giay > .6): mo.append((int(o[-1][1]), int(a), float(cao), float(giay)))
            mat = np.diff(np.flatnonzero(np.r_[True, np.isfinite(but["z_mm"][o[-1][1]:a]), True])).max() * giay / (a - o[-1][1] + 1)                    # quãng dài nhất không đo được độ cao
            if cao < ts["z_nha"] and giay < ts["t_nha"] and mat < ts["t_mat"]: o[-1][1] = b; continue
        o.append([a, b])
    return [(a, b) for a, b in o if b - a >= 4], mo


class DoThi:
    """Đường tim thưa 1 mm; hai điểm cách nhau dưới 2,6 mm thì nối."""
    def __init__(s, tim, muc, xa):
        giu, cay, con = [], cKDTree(tim), np.ones(len(tim), bool)
        for i in range(len(tim)):
            if con[i]: giu.append(i); con[cay.query_ball_point(tim[i], .9)] = False
        s.N = N = tim[giu]; cay = cKDTree(N); s.G, s.truoc = dijkstra(cay.sparse_distance_matrix(cay, 2.6).tocsr(), directed=False, return_predecessors=True)
        mep = cv2.distanceTransform((muc > 0).astype(np.uint8), cv2.DIST_L2, 5) / PPM; q = giay_sang_anh(N); s.r = map_coordinates(mep, [q[:, 1], q[:, 0]], order=1, mode="nearest")                        # nửa bề rộng nét
        k = int((s.G <= xa).sum(1).max()); s.ke = np.argsort(s.G, axis=1)[:, :k]; s.gk = np.take_along_axis(s.G, s.ke, 1); s.vk = N[:, None] - N[s.ke]; s.duoc = s.gk <= xa; s.gk = np.where(s.duoc, s.gk, xa)       # ke[j]: các nút tới được nút j

    def noi(s, x, y):
        """Đường ngắn nhất trên đường tim từ nút x tới nút y."""
        d = [y]
        while d[-1] != x and s.truoc[x, d[-1]] >= 0: d.append(s.truoc[x, d[-1]])
        return d[::-1]

    def duong(s, k):
        o = [k[0]]
        for x, y in zip(k[:-1], k[1:]): o += s.noi(x, y)[1:]
        return s.N[o]


def keo_le(Q, l):
    """Ngọn lông bị kéo lê sau trục bút Q, cách trục không quá l mm."""
    p = Q[0].copy(); o = np.empty_like(Q)
    for i, a in enumerate(Q):
        d = a - p; r = np.hypot(*d)
        if r > l: p = a - d * (l / r)
        o[i] = p
    return o


def noi_muc_dut(tim, muc, but, ts):
    """Bút khô: vết mực đứt một quãng mà bút vẫn chạm giấy đi qua. Bắc một đoạn mực và đường tim thẳng qua chỗ đứt để các bước sau coi như nét liền. Trả (tim, muc, số chỗ đã nối).
    Chỉ nối hai đầu mút hướng vào nhau, đậm gần bằng nhau, giữa chúng đúng một khoảng trắng không quá dut_xa mm, và trong một lần chạm giấy bút đi từ thân nét bên này sang thân nét bên kia mà không vòng xa."""
    M = np.column_stack([but["muc_x_mm"], but["muc_y_mm"]]).astype(float); c = luot_giay(but, muc, ts) & np.isfinite(M).all(1); c1 = np.diff(np.r_[0, c.astype(int), 0]); L = [M[a:b] for a, b in zip(np.flatnonzero(c1 == 1), np.flatnonzero(c1 == -1)) if b - a > 3]
    if len(tim) < 5 or not L: return tim, muc, 0
    g = DoThi(tim, muc, ts["xa"]); N = g.N; H = np.where(np.isfinite(g.G), g.G, -1.); gan = [np.flatnonzero(x <= 12.) for x in g.G]; ra = np.array([N[i] - N[k].mean(0) for i, k in enumerate(gan)]); l = np.linalg.norm(ra, axis=1)
    mut = np.flatnonzero((l > .33 * np.array([H[i, k].max() for i, k in enumerate(gan)])) & (l > .8)); u = ra / (l[:, None] + 1e-9); cap = []
    trong = [k[np.abs(H[i, k] - min(12., H[i, k].max())).argmin()] for i, k in enumerate(gan)]; dam = np.array([g.r[k].max() for k in gan])      # trong[i]: nút nằm sâu 12 mm trong thân nét; dam[i]: nửa bề rộng nét ở gần đầu mút
    for i in mut:
        for j in mut[mut > i]:
            d = np.linalg.norm(N[j] - N[i]); v = (N[j] - N[i]) / (d + 1e-9)
            if not 2.6 < d < ts["dut_xa"] + 25. or g.G[i, j] < max(60., 3 * d) or u[i] @ v < .5 or u[j] @ v > -.5 or min(dam[i], dam[j]) < .3 * max(dam[i], dam[j]): continue
            k = giay_sang_anh(N[i] + np.linspace(0, 1, int(4 * d) + 2)[:, None] * (N[j] - N[i])); e = np.flatnonzero(np.diff(np.r_[0, (map_coordinates(muc, [k[:, 1], k[:, 0]], order=0, mode="constant") == 0).astype(int), 0]))
            if len(e) == 2 and (e[1] - e[0]) / len(k) * d < ts["dut_xa"]: cap.append((d, i, j))
    noi = []
    for d, i, j in sorted(cap):
        if any(min(g.G[i, x], g.G[j, x]) < 15. for y in noi for x in y): continue
        for Q in L:
            s = dai(Q); A = keo_le(Q, ts["le"]); AB = Q - A; a, b = (np.linalg.norm(A + np.clip(((N[trong[x]] - A) * AB).sum(1) / ((AB**2).sum(1) + 1e-9), 0, 1)[:, None] * AB - N[trong[x]], axis=1) - (10. + .6 * dam[x]) for x in (i, j)); D = np.abs(s[:, None] - s[None]); w = np.linalg.norm(N[trong[i]] - N[trong[j]])
            if ((a[:, None] < 0) & (b[None] < 0) & (D < 1.5 * w + 10.) & (D > .3 * w)).any(): noi.append((i, j)); break
    if not noi: return tim, muc, 0
    muc = muc.copy()
    for i, j in noi: tim = np.vstack([tim, lay_mau_deu(N[[i, j]], .5)[1][1:-1]]); q = np.round(giay_sang_anh(N[[i, j]])).astype(int); cv2.line(muc, tuple(int(x) for x in q[0]), tuple(int(x) for x in q[1]), 255, max(3, int(round(2 * min(dam[i], dam[j]) * PPM))))
    return tim, muc, len(noi)


def ghep(g, Q, trong, ts, lech):
    """Viterbi. Q: đường trục bút, cách đều; trong: mốc không đo được (mất dấu). Trả nút của từng mốc, giá lệch trung bình, độ lệch còn lại."""
    n = len(Q); A, B = keo_le(Q, ts["le"]) + lech, Q + lech; AB = B - A; t = np.clip(((g.N[None] - A[:, None]) * AB[:, None]).sum(2) / ((AB**2).sum(1) + 1e-9)[:, None], 0, 1); E = g.N[None] - A[:, None] - t[:, :, None] * AB[:, None]
    e = np.minimum((E**2).sum(2) / (ts["sig"]**2 + (ts["beta"] * g.r)**2), ts["tran"]); e[trong] = 0; h = np.gradient(B, axis=0); h /= np.linalg.norm(h, axis=1)[:, None] + 1e-9; hl = AB / (np.linalg.norm(AB, axis=1)[:, None] + 1e-9); b = ts["buoc"]
    quang = ((np.maximum(0, g.gk - 1.3 * b) + .35 * np.maximum(0, .7 * b - g.gk)) / ts["tau"])**2; C = e[0].copy(); L = np.zeros((n, len(g.N)), int); j = np.arange(len(g.N))
    for i in range(1, n):
        T = C[g.ke] + (.05 * quang if trong[i] else quang + ts["huong"] * (g.gk - np.maximum(g.vk @ h[i], g.vk @ hl[i])) / b); T = np.where(g.duoc, T, np.inf); q = T.argmin(1); L[i] = g.ke[j, q]; C = T[j, q] + e[i]
    k = [int(C.argmin())]
    for i in range(n - 1, 0, -1): k.append(int(L[i][k[-1]]))
    k = np.array(k[::-1]); i = np.arange(n); return k, float(e[i, k].mean()), E[i, k]


def keo_dai(g, K, ts, chieu):
    """Nối hai đầu mỗi nét tới đầu mút còn trống của vết mực, nếu đi tiếp cùng hướng. chieu[q]: bút đi từ đâu tới đâu, dùng khi nét ngắn quá không rõ hướng."""
    for q in range(len(K)):
        for cuoi in (True, False):
            k = K[q] if cuoi else K[q][::-1]; P = g.N[k]; e = k[-1]; i = np.flatnonzero(np.linalg.norm(P - P[-1], axis=1) > ts["h_dai"]); u = P[-1] - P[i[-1] if len(i) else 0]; u = u if np.hypot(*u) > 2 else chieu[q] * (1 if cuoi else -1); f = np.min([g.G[:, x].min(1) for x in K], axis=0); xa, chon = 0., None          # f: nút cách phần đã đi bao xa
            for v in np.flatnonzero((g.G[e] <= ts["dai_toi_da"]) & (f > 2.)):
                D = g.noi(e, v); w = g.N[D[min(len(D) - 1, 8)]] - P[-1]
                if g.G[e, v] > xa and (f[D] > 1.5).sum() > .7 * (len(D) - 1) and w @ u > ts["cos_dai"] * np.linalg.norm(w) * np.linalg.norm(u): xa, chon = g.G[e, v], D
            if chon is not None: k = np.r_[k, chon[1:]]; K[q] = k if cuoi else k[::-1]
    return K


def bo_mau_thua(g, k):
    """Chỗ ấn bút đầu hay cuối nét là một vệt tròn to, đường tim của nó mọc thêm một nhánh cụt ra tận mép mực. Nét bắt đầu ở mút nhánh cụt đó, mà cả nhánh nằm gọn trong vệt tròn, thì bỏ nhánh: vệt tròn đã phủ nó rồi."""
    P = g.N[k]; s = dai(P); m = int(np.searchsorted(s, 1.3 * g.r.max())); m = min(m, len(k) - 1); r = g.r[k[:m + 1]]
    if m < 3 or s[-1] < 50.: return k
    c = np.flatnonzero((r > 4. * max(r[0], .5)) & (np.linalg.norm(P[:m + 1] - P[0], axis=1) < 1.2 * r) & (s[:m + 1] > 4.))
    if not len(c): return k
    q = c[r[c].argmax()]; return k[int(np.flatnonzero(r[:q + 1] >= .9 * r[q])[0]):]


def keo_goc(g, K, duong, ts):
    """Chỗ bút quặt lại, mực kéo tới tận nơi trục bút tới, còn đường ghép thì được dừng sớm hơn (ngọn lông trễ). Thêm đoạn đi tới đó rồi quay về, chỉ trên chỗ mực chưa nét nào đi qua."""
    w = int(round(10. / ts["buoc"])); f = np.min([g.G[:, x].min(1) for x in K], axis=0); ra = []
    for k, B in zip(K, duong):
        n = len(B); chen = {}
        if n > 2 * w:
            a, b = B[w:n - w] - B[:n - 2 * w], B[2 * w:] - B[w:n - w]; a, b = (x / (np.linalg.norm(x, axis=1)[:, None] + 1e-9) for x in (a, b)); c = (a * b).sum(1)
            for i in np.flatnonzero(c < -.2):
                if c[i] > c[max(0, i - w):i + w + 1].min(): continue
                d = a[i] - b[i]; d /= np.linalg.norm(d) + 1e-9; J = np.arange(i, i + 2 * w + 1); X = B[J[(B[J] @ d).argmax()]]; j = J[(g.N[k[J]] @ d).argmax()]; e = k[j]; R = g.N - g.N[e]; tien = R @ d
                v = np.flatnonzero((g.G[e] <= 40.) & (tien > 3.) & (tien > .6 * g.G[e]) & (np.linalg.norm(g.N - X, axis=1) < 8. + .6 * g.r))
                if len(v): v = v[np.linalg.norm(g.N[v] - X, axis=1).argmin()]; D = g.noi(e, v); chen.update({int(j): int(v)} if np.mean(f[D[1:]] > 1.5) > .7 else {})
        ra.append(np.array([y for j, x in enumerate(k) for y in ((x, chen[j], x) if j in chen else (x,))]))
    return ra


def mot_lan(g, duong_but, ts):
    """Các nét với một bộ tham số, giá lệch trung bình, các nét khi chưa nối dài hai đầu (danh sách nút), và đường bút còn trôi bao nhiêu mm so với vết mực ở từng mốc."""
    K, gia, truc, troi = [], [], [], []
    for Q, trong in duong_but:
        lech = np.zeros((len(Q), 2))
        for v in range(ts["vong"]):
            k, c, E = ghep(g, Q, trong, ts, lech)
            if v < ts["vong"] - 1: d = lech + E; giua = np.median(d, 0); lech = .8 * giua + ts["co"] * gaussian_filter1d(d - giua, ts["muot"] / ts["buoc"], axis=0, mode="nearest")
        K.append(k); gia.append((c, len(Q))); truc.append(Q + lech); d = lech + E; troi.append(gaussian_filter1d(d - np.median(d, 0), ts["muot"] / ts["buoc"], axis=0, mode="nearest"))
    D = [np.array(sum([g.noi(x, y)[1:] for x, y in zip(k[:-1], k[1:])], [k[0]])) for k in keo_dai(g, keo_goc(g, K, truc, ts), ts, [Q[-1] - Q[0] for Q, _ in duong_but])]; S = [g.N[bo_mau_thua(g, bo_mau_thua(g, k)[::-1])[::-1]] for k in D]; return [x for x in S if len(x) > 1 and dai(x)[-1] > 1.], float(np.average([c for c, _ in gia], weights=[n for _, n in gia])), K, np.linalg.norm(np.vstack(troi), axis=1)


def lech_thu_tu(A, B, n=150):
    """Lệch trung bình (mm) khi đi lần lượt theo thứ tự hai cách viết (DTW). Khác số nét thì vô cùng."""
    if len(A) != len(B) or not A: return np.inf
    f = lambda S: (lambda X: np.column_stack([np.interp(np.linspace(0, 1, n), np.linspace(0, 1, len(X)), X[:, j]) for j in (0, 1)]))(np.vstack([lay_mau_deu(s, 1.)[1] for s in S])); a, b = f(A), f(B); D = np.linalg.norm(a[:, None] - b[None], axis=2); C = np.full((n + 1, n + 1), np.inf); C[0, 0] = 0
    for s in range(2, 2 * n + 1): i = np.arange(max(1, s - n), min(n, s - 1) + 1); j = s - i; C[i, j] = D[i - 1, j - 1] + np.minimum(np.minimum(C[i - 1, j - 1], C[i - 1, j]), C[i, j - 1])
    return float(C[n, n] / n)


def phu_muc(S, muc):
    """Vết mực đã được đi hết chưa. Trả phần trăm vết mực nằm trong tầm các nét, và phần dài của từng nét đi trên chỗ mực mà các nét khác chưa tới."""
    m = muc > 0; mep = cv2.distanceTransform(m.astype(np.uint8), cv2.DIST_L2, 5) / PPM; v, u = np.nonzero(m); i = np.arange(0, len(u), max(1, len(u) // 20000)); X = anh_sang_giay(np.column_stack([u[i], v[i]]).astype(float)); trong, P, R = [], [], []
    for s in S:
        p = lay_mau_deu(s, 1.)[1]; q = giay_sang_anh(p); r = map_coordinates(mep, [q[:, 1], q[:, 0]], order=1, mode="nearest"); d, k = cKDTree(p).query(X, k=min(8, len(p))); d, k = d.reshape(len(X), -1), k.reshape(len(X), -1); trong.append((d < 1.25 * r[k] + 3).any(1)); P.append(p); R.append(r)
    moi = [float(np.mean(np.min([cKDTree(P[j]).query(P[q])[0] for j in range(len(S)) if j != q], axis=0) > 5)) if len(S) > 1 else 1. for q in range(len(S))]; return 100 * float(np.any(trong, axis=0).mean()), moi


def con_thieu(g, S):
    """Mực bỏ sót và mực đi lại: nhánh đường tim dài nhất chưa nét nào đi tới (mm), không kể phần nằm trong nửa bề rộng của nét mà nó mọc ra; chiều dài cả nhánh; và tổng chiều dài nét gấp mấy lần phần đường tim đã đi. phu_muc() đo theo diện tích nên bỏ sót đuôi nét mảnh."""
    co = cKDTree(np.vstack([lay_mau_deu(s, 1.)[1] for s in S])).query(g.N)[0] < 1.6
    if not co.any(): return np.inf, np.inf, 1.
    G = g.G[:, co]; j = G.argmin(1); d = G[np.arange(len(G)), j]; X = np.flatnonzero(~co); dai_ = 0.
    if len(X):                                                                                # cả nhánh dài nhất: chỗ nối giữa hai phần đã viết mà bỏ sót thì điểm xa nhất chỉ bằng nửa nhánh
        n, nh = connected_components(csr_matrix(np.linalg.norm(g.N[X][:, None] - g.N[X][None], axis=2) < 2.6), directed=False)
        for q in range(n): H = g.G[np.ix_(X[nh == q], X[nh == q])]; dai_ = max(dai_, float(H[np.isfinite(H)].max()))
    return float(np.max(np.where(np.isfinite(d), d - g.r[co][j], 999.))), dai_, sum(dai(s)[-1] for s in S) / float(co.sum())


def xa_but(g, K, duong_but, ts):
    """Nét có đoạn nào đi vào chỗ bút không hề tới. Khoảng cách tới đường bút (trừ 0,6 nửa bề rộng nét), lấy giá trị lớn thứ 8 tính theo mm; phần nối dài hai đầu không tính."""
    o = [0.]
    for k, (Q, trong) in zip(K, duong_but):
        A = keo_le(Q, ts["le"]); X = np.vstack([(A + w * (Q - A))[~trong] if not trong.all() else Q for w in np.linspace(0, 1, 9)]); P = lay_mau_deu(g.duong(k), 1.)[1] if len(set(k.tolist())) > 1 else g.N[k[:1]]; d = np.sort(cKDTree(X).query(P)[0] - .6 * g.r[cKDTree(g.N).query(P)[1]])[::-1]; o.append(float(d[min(len(d) - 1, 8)]))
    return max(o)


def xet_tin(but, S, muc, L, mo, duong_but, gia, khac, mat, ts, xn, thieu, noi, troi, cham=False):
    """Các lý do để KHÔNG tin kết quả. Rỗng là tin."""
    phu, moi = phu_muc(S, muc); tl = sum(dai(s)[-1] for s in S) / sum(dai(q)[-1] for q, _ in duong_but); C = CHAC; o = []; ngoai = cv2.distanceTransform((muc == 0).astype(np.uint8), cv2.DIST_L2, 5) / PPM; xa = 0.
    for Q, trong in duong_but:
        A = keo_le(Q, ts["le"]); d = np.min([map_coordinates(ngoai, giay_sang_anh(A + w * (Q - A))[:, ::-1].T, order=1, mode="nearest") for w in (0., .25, .5, .75, 1.)], axis=0); x = np.flatnonzero(np.diff(np.r_[0, ((d > C["xa_muc"][0]) & ~trong).astype(int), 0])); xa = max([xa] + [(b - a) * ts["buoc"] for a, b in zip(x[::2], x[1::2])])
    cao = max(int((np.nan_to_num(but["z_mm"][a:b]) > 10).sum()) for a, b in L)
    if max(khac[:len(KHAC)]) > C["lech_dtw"]: o.append(f"thử lại với tham số khác thì ra thứ tự khác (lệch {max(khac[:len(KHAC)]):.1f} mm)")
    if max(khac[len(KHAC):]) > C["lech_xe"]: o.append(f"xê dịch đường bút chút ít thì ra thứ tự khác (lệch {max(khac[len(KHAC):]):.1f} mm)")
    if gia > C["gia"]: o.append(f"đường bút không khớp vết mực (giá {gia:.2f})")
    if np.sqrt(np.mean(troi**2)) > C["troi"][0] or troi.max() > C["troi"][1]: o.append(f"đường bút lệch vết mực lúc nhiều lúc ít, tới {troi.max():.0f} mm")
    if xa > C["xa_muc"][1]: o.append(f"có {xa:.0f} mm đường bút chạy ngoài vết mực")
    if xn > C["xa_but"]: o.append(f"có đoạn nét cách đường bút quá xa ({xn:.0f} mm)")
    if phu < C["phu"]: o.append(f"còn {100 - phu:.0f} % vết mực chưa đi qua")
    if max(thieu[0] - C["thieu"][0], thieu[1] - C["thieu"][1]) > 0: o.append(f"còn một nhánh {thieu[1]:.0f} mm chưa nét nào đi tới")
    if thieu[2] > C["di_lai"] and not cham: o.append(f"nét đi tới đi lui trên cùng chỗ mực (dài gấp {thieu[2]:.2f} lần phần mực đi qua)")
    if noi > C["noi_dai"]: o.append(f"phải nối thêm {noi:.0f} mm ở đầu nét, ngoài chỗ đo được bút")
    if min(moi) < C["moi"]: o.append(f"nét {int(np.argmin(moi)) + 1} đi đè lên chỗ các nét khác đã viết")
    if mo: o.append("chưa rõ có nhấc bút hay không ở khung hình " + ", ".join(f"{a}-{b}" for a, b, _, _ in mo))
    if cao > 2: o.append("bút nhấc cao giữa một lần chạm giấy")
    if mat > C["mat_giay"]: o.append(f"mất dấu bút {mat:.1f} giây lúc đang viết")
    if not C["ti_le"][0] < tl < C["ti_le"][1] and not cham: o.append(f"nét tìm được dài bằng {tl:.2f} lần quãng đường bút đã đi, đáng ra phải gần 1")
    return o, dict(phu=phu, moi=moi, xa=xa, xa_but=xn, ti_le=tl, cao=cao)


def chuan_bi(tim, but, muc, ts):
    """Đồ thị đường tim, đường trục bút của từng lần đặt bút (mốc cách đều, kèm cờ mất dấu), các lần chạm, chỗ đứt mập mờ, quãng mất dấu dài nhất (giây)."""
    M = np.column_stack([but["muc_x_mm"], but["muc_y_mm"]]).astype(float); co = np.isfinite(M).all(1); L, mo = lan_cham(but, ts, muc); duong_but, mat = [], 0.
    if len(tim) < 5 or not L: return None, [], L, mo, mat
    i = np.arange(len(M)); M = np.column_stack([np.interp(i, i[co], M[co, k]) for k in (0, 1)])
    for a, b in L:
        P = np.column_stack([gaussian_filter1d(M[a:b, k], 1.5) for k in (0, 1)]); s, Q = lay_mau_deu(P, ts["buoc"])[:2]; s0 = dai(P); do = co[a:b]
        if len(Q) < 2: Q = np.vstack([P[0], P[-1] + [1e-3, 0]]); s = np.r_[0., s0[-1]]
        duong_but.append((Q, ~do[np.clip(np.searchsorted(s0, s), 0, b - a - 1)])); x = np.diff(np.flatnonzero(np.r_[True, do, True])); mat = max(mat, (x.max() - 1) * float(np.median(np.diff(but["t_s"]))))
    return DoThi(np.asarray(tim, float), muc, ts["xa"]), duong_but, L, mo, mat


def tim_net(tim, but, muc, ts=None):
    """Chỉ tìm nét, không xét tin hay không (nhanh gấp mười)."""
    ts = dict(TS, **(ts or {})); tim, muc, _ = noi_muc_dut(np.asarray(tim, float), muc, but, ts); g, duong_but, *_ = chuan_bi(tim, but, muc, ts); S = mot_lan(g, duong_but, ts)[0] if duong_but else []; return [p for p, _ in keo_ve_tim(S, np.asarray(tim, float), muc)]


def tim_thu_tu(tim, but, muc, ts=None, chi_tiet=None):
    """Trả (danh sách nét, chac). chi_tiet: dict rỗng để nhận các số đo dùng khi quyết định tin hay không."""
    ts = dict(TS, **(ts or {})); tim, muc, dut = noi_muc_dut(np.asarray(tim, float), muc, but, ts); g, duong_but, L, mo, mat = chuan_bi(tim, but, muc, ts); S, gia, K, troi = mot_lan(g, duong_but, ts) if duong_but else ([], 0., [], np.zeros(1))
    if not S: return [], False
    khac = [lech_thu_tu(S, mot_lan(g, duong_but, dict(ts, **k))[0]) for k in KHAC]; r = np.random.default_rng(0)
    for _ in range(RUNG[0]):                                                                  # kết quả đúng thì không đổi khi phép đo bút lệch chút ít
        xe = []
        for Q, trong in duong_but: z = gaussian_filter1d(r.standard_normal((len(Q) + 400, 2)), RUNG[2], axis=0)[200:-200]; xe.append((Q + z * RUNG[1] * np.sqrt(2 * np.sqrt(np.pi) * RUNG[2]), trong))
        khac.append(lech_thu_tu(S, mot_lan(g, xe, ts)[0]))
    noi = max(g.G[np.linalg.norm(g.N - s[x], axis=1).argmin(), k[x]] for s, k in zip(S, K) for x in (0, -1)) if len(S) == len(K) else 0.
    ly_do, do = xet_tin(but, S, muc, L, mo, duong_but, gia, khac, mat, ts, xa_but(g, K, duong_but, ts), con_thieu(g, S), noi, troi, len(S) == 1 and float(np.ptp(g.N, axis=0).max()) < g.r.max())      # cả chữ là một chấm mực: đầu bút chỉ xoay tại chỗ nên không so quãng đường
    if dut: ly_do.append(f"vết mực đứt {dut} chỗ, đã nối thẳng qua")
    if chi_tiet is not None: chi_tiet.update(do, dut=dut, troi=(float(np.sqrt(np.mean(troi**2))), float(troi.max())), thieu=con_thieu(g, S), noi=noi, gia=gia, khac=khac, mo=mo, mat=mat, ly_do=ly_do, so_net=len(S))
    return [p for p, _ in keo_ve_tim(S, tim, muc)], not ly_do
