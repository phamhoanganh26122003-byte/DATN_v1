"""Phần LQR của LQG: bù rung tính trước cho cả bài viết, bản đưa vào tool. Chỉ numpy, scipy và tich_hop.lqg có sẵn trong tool; không gcc, không sửa STM32, không dùng IMU.

    from lq_nhin_truoc import tinh_bu, lam_tron_nut
    q2  = q_lenh_do + tinh_bu(t_s, q_lenh_do, q_muon_do)          # bước 1: phần bù trơn, cộng vào quỹ đạo khớp
    pvt = lam_tron_nut(t_s, q2, q_muon_do)                        # bước 2: số xung nguyên từng nút, thay cho tron_nut(); STM32 thêm phần Kalman và khử gợn (chế độ 4)

Hai hàm không bao giờ văng lỗi. Đầu vào lạ hay kết quả vượt giới hạn: phần bù bằng 0, làm tròn như tron_nut(), lý do nằm trong LY_DO và trong cảnh báo của Python.

BƯỚC 1, bài LQ hữu hạn có nhìn trước. Ẩn là phần bù b_k (xung, khớp 1..5) ở mọi nút 20 ms. Sai số đầu bút của robot r: e_r(t) = J(t)·[y_r(t) + T_r b](t), trong đó
  y_r = lệch khớp khi chưa bù (tải trọng lực, quán tính, ma sát; trễ khớp 1; ma sát đổi chiều khớp 2), T_r = đáp ứng của khớp với phần bù. Tìm b làm nhỏ nhất
    trung bình theo r của ∫ w²·( |lọc 5-40 Hz của e_r|² + lam·(e_r vuông góc nét)² + mu·|e_r|² ) dt + rho·Σ|b_k|² + rd·Σ|b_{k+1} − 2b_k + b_{k−1}|²
  sao cho gia tốc động cơ trong giới hạn và không khớp nào đổi chiều thêm. Ma trận Hesse có dạng băng; khử lần lượt từ nút CUỐI về nút đầu chính là đệ quy Riccati ngược,
  thế ngược là bước chạy xuôi. J, M đổi theo thời gian nên lặp thêm vài vòng gradient liên hợp.
BƯỚC 2, bài số nguyên. Ẩn là vị trí nguyên n_k và vận tốc nút r_k (bội của 6,25 xung/s) của 5 khớp. Tiêu chuẩn vẫn là rung 5-40 Hz ở đầu bút, trung bình trên cùng tập robot,
  nhưng tính trên bậc thang xung thật từng 1 ms. Mỗi vòng xét từng nút, thử 18 cách đổi (n_k ±1, r_k tới ±16 bước) ở cả 5 khớp, tính đúng mức tăng giảm của tiêu chuẩn từ đạo hàm
  và nhân đáp ứng cục bộ, rồi nhận cách tốt nhất. Đổi r_k làm xung phát sớm hay muộn vài ms, nhờ đó sai số tròn của các khớp và của các nút lân cận triệt nhau ở đầu bút."""
from __future__ import annotations
import functools, os, warnings
import numpy as np
from scipy import fft as sf
from scipy.interpolate import CubicSpline, PchipInterpolator
from scipy.linalg import cho_solve_banded, cholesky_banded
from scipy.signal import butter, sosfreqz
from tich_hop.d_lqr_lqg import mo_hinh as mh
from tich_hop.d_lqr_lqg.gains import doc_he_so

DQ = np.asarray(doc_he_so()["DQ_STEP"], float); D5 = DQ[:5]; WN0 = mh.wn_v461.copy()
GIA_TOC = np.array([6., 25., 30., 30., 29.]); TOC_DO = 7.8                       # vòng/s², vòng/s: giới hạn an toàn động cơ, không được nới
THAM_SO = dict(khop="lai",             # bộ thông số khớp: "lai" (nửa số robot theo 12 log thật, nửa theo mo_phong_v4), "nhan_dang" (chỉ log thật), "mo_phong" (chỉ mo_phong_v4)
               robot=16, robot_goc=6,                                            # số robot lệch thông số để lấy trung bình; số tổ hợp giữ lại khi rút gọn
               lam=.3, mu=.1, rho=5., rd=500., nhac_but=.1, he_gia_toc=.92, vong=6,  z_giay=0.,       # bước 1: trọng số (mu 0,02 → 0,1 ngày 26/12: rung như cũ, sai số toàn phần của đầu bút từ 228 còn 141 µm, mô phỏng 4 chữ × 4 robot); nhac_but: trọng số lúc nhấc bút; vong: số vòng gradient liên hợp
               tap=None, gon=None,                                               # riêng cho MỘT robot, do chinh_theo_log.py lập từ log: danh sách robot có thể đúng (thay cho robot, khop) và gợn động cơ đã biết
               quan_tinh_tron=False,                                             # bước 2 có kể lực quán tính do phần tròn xung của đường phát không. Cơ học thì CÓ; mo_phong_v4 bỏ qua nên để mặc định False cho khớp bộ chấm (xem BAO_CAO_6.md)
               vong_tron=8, mu_tron=.05,  lech_toi_da=(1.5, 1.5, 1.5, 2., 1.5))   # bước 2: số vòng (bài dài quá 50 s thì bớt, ít nhất 7); trọng số sai số ngoài dải 5-40 Hz; nút tròn lệch tối đa (xung) so với đường chưa tròn
BU_TOI_DA = 120.                                                                 # xung: phần bù lớn hơn mức này là có gì đó sai, bỏ
LY_DO = {"tinh_bu": "", "lam_tron_nut": ""}                                      # lý do của lần gọi gần nhất nếu không bù được; rỗng là đã bù

# ---------------- robot: thông số khớp ----------------
# ĐO THẬT (12 log 24/12, chữ "a", sau khi sửa đồng hồ log trôi 0,73 ms/s; chinh_theo_log.py): khớp 1 driver lọc lệnh bậc hai 80 rad/s, tắt dần 0,75, và cứng hơn mô hình vài lần; đường lệnh tới encoder khớp 2..5
# trễ 0,66; 2,0; 1,55; 0,47 ms (ở đây ghi phần chênh so với 3 ms); ma sát từng khớp; độ cứng khâu khoảng 0,65 lần mô hình (từ encoder và tiên nghiệm, chưa đo trực tiếp). GIẢ ĐỊNH: mọi khoảng dao động dưới đây.
ND = dict(w1=80., z1=.75, wn=(5.2, 1.15, 1.15, 1.5, 1.85, 1.), ks=.65, tre=(0., -2.34, -1., -1.45, -2.53), ma_sat={0: (1.46, 2.), 1: (11.7, 16.), 2: (.95, 2.), 3: (1.3, 2.), 4: (1.75, 2.)})


@functools.lru_cache(8)
def _robot(R, khop, hat=20261224):
    r = np.random.default_rng(hat); o = []
    for i in range(R):
        nd = khop == "nhan_dang" or (khop == "lai" and i % 2 == 1); u = lambda a, b: r.uniform(a, b); mot = i < (2 if khop == "lai" else 1)
        k = dict(nd=nd, wn=np.exp(r.uniform(np.log(.65), np.log(2.), 6)), m=u(.8, 1.25), ks=u(.7, 1.4), tre=int(r.integers(-3, 5)), fr=u(.3, 1.7), lag=int(r.integers(0, 4)), b=u(8, 15), xs=u(10, 25))
        if mot: k.update(wn=np.ones(6), m=1., ks=1., tre=0, fr=1., lag=0, b=11.3, xs=16.)
        k["ms"] = {1: (k["b"], k["xs"])}
        if nd: k["wn"] = np.asarray(ND["wn"]) * (1. if mot else np.r_[u(.75, 1.5), u(.8, 1.25), u(.75, 1.35), u(.75, 1.35), u(.7, 1.4), 1.]); k["ks"] = (ND["ks"] if khop == "nhan_dang" else .8) * (1. if mot else u(.75, 1.35)); k["w1"] = ND["w1"] * (1. if mot else u(.92, 1.08)); k["tre_nd"] = ND["tre"] if khop == "nhan_dang" else (0.,) * 5; k["ms"] = {j: (b * (1. if mot else u(.92, 1.08)), xs) for j, (b, xs) in ND["ma_sat"].items()}
        o.append(k)
    return o


def _tap(ds):
    """Tập robot lập từ log (danh sách dict số thường, đọc được từ JSON) → cùng dạng với _robot()."""
    o = []
    for d in ds:
        k = dict(nd=False, wn=np.ones(6), m=1., ks=1., tre=0., fr=1., lag=0., w1=ND["w1"], ms={}); k.update({a: b for a, b in d.items() if a != "ms"}); k["wn"] = np.asarray(k["wn"], float); k["ms"] = {int(j): [tuple(map(float, z)) for z in v] for j, v in d.get("ms", {}).items()}
        if k["wn"].shape != (6,) or not np.isfinite(np.r_[k["wn"], k["m"], k["ks"], k["tre"], k["fr"], k["lag"], k["w1"]]).all() or not ((k["wn"] > .2) & (k["wn"] < 12)).all() or not .4 < k["m"] < 2.5 or not .3 < k["ks"] < 4: raise ValueError("tham_so['tap'] có robot với thông số không hợp lý")
        o.append(k)
    return o


FMAX = 70.; BF = .1; FG = np.arange(0, FMAX + BF / 2, BF); DT = 4                # lưới tần số (Hz) của đáp ứng, bước thời gian tính toán (ms)
_SOS = butter(4, [5, 40], "bandpass", fs=1000, output="sos"); LUONG = min(4, os.cpu_count() or 1); _bp = lambda f: np.abs(sosfreqz(_SOS, worN=2 * np.pi * np.maximum(f, 1e-9) / 1000)[1])**2          # biên độ của bộ lọc hai chiều 5-40 Hz
NHIP = 20; NF = 8192; F0 = np.fft.rfftfreq(NF, 1e-3)


def _tre(k, f):
    """Lệnh tới động cơ từng khớp, so với cả tay (tới sau lệnh 3 ms)."""
    D = np.ones((len(f), 5), complex); s = 2j * np.pi * f
    if k["nd"]: D[:, 0] = k["w1"]**2 / (s * s + 2 * ND["z1"] * k["w1"] * s + k["w1"]**2) * np.exp(s * .003); D[:, 1:] = np.exp(-s[:, None] * np.asarray(k.get("tre_nd", ND["tre"]), float)[1:] * 1e-3)
    else: D[:, 0] = np.exp(-s * (15 + k["tre"]) * 1e-3)
    return D


@functools.lru_cache(64)
def _mg_nho(q, ham): return ham(np.frombuffer(q))


def _he(k, q, f):
    """Gi[f, khâu, động cơ], Gt[f, khâu, tải]: rad/rad và rad/N·m."""
    goc = mh.mg_v461; mh.wn_v461[:] = WN0 * k["wn"]; mh.mg_v461 = lambda q, *a: tuple(x.copy() for x in _mg_nho(np.asarray(q, float).tobytes(), goc))      # các robot chung một tư thế: khỏi tính lại M, G
    try: A, Bn, Bo, E, _, _ = mh.discrete_v461(q, .00048, k["m"], 1e-3, k_scale=k["ks"])
    finally: mh.wn_v461[:] = WN0; mh.mg_v461 = goc
    z = np.exp(2j * np.pi * f * 1e-3); w, V = np.linalg.eig(A); X = np.linalg.solve(V, np.concatenate([Bn[:, :5], Bo[:, :5], E], 1).astype(complex)); H = (1 / (z[:, None] - w)) @ (V[6:11].T[:, :, None] * X[:, None, :]).reshape(24, -1); H = H.reshape(len(f), 5, 16)
    return H[:, :, :5] + H[:, :, 5:10] / z[:, None, None], H[:, :, 10:]


def _T(k, Gi, Gt, D, M, f, quan_tinh):
    """Xung khâu i trên xung bù khớp a. quan_tinh: kể cả lực do phần bù gây ra (đường trơn); phần tròn xung trong mo_phong_v4 thì không."""
    w = 2j * np.pi * f; t = Gi * (D - 1)[:, None, :]
    if quan_tinh: t = t - np.einsum("fij,fja->fia", Gt, (k["m"] * M[None] * (w**2)[:, None, None] + np.diag(mh.bl_v461 + 4 * k["fr"] * mh.friction_v461)[None] * w[:, None, None]) * np.exp(-w * k["lag"] * 1e-3)[:, None, None])[:, :, :5]
    return t * D5[None, None, :] / D5[None, :, None] + np.eye(5)


def z_ma_sat(p, hanh_trinh):
    """Trạng thái ma sát -1..1 (Dahl): dz/dx = căn(1 - z) / hành trình khi đi tới. Trên mỗi đoạn một chiều có nghiệm kín: căn(1 - z) giảm đều theo quãng đi."""
    z = np.empty(len(p)); d = np.sign(np.diff(p)); i = np.flatnonzero(d); z0 = 0.; z[:] = 0.
    if not len(i): return z
    cat = np.r_[0, i[1:][d[i[1:]] != d[i[:-1]]], len(p) - 1]
    for a, b in zip(cat[:-1], cat[1:]): c = d[i[np.searchsorted(i, a)]]; z[a:b + 1] = c * (1 - np.maximum(0., np.sqrt(max(0., 1 - c * z0)) - c * (p[a:b + 1] - p[a]) / (2 * hanh_trinh))**2); z0 = z[b]
    return z


@functools.lru_cache(2)
def _nhan_nut(kieu):
    """Phổ của đường đi khi một nút lệch 1 xung: spline (đường trơn) hoặc Hermite (nút tròn, vận tốc giữ nguyên)."""
    p = np.zeros(NF)
    if kieu == "spline": k = 24; e = np.zeros(2 * k + 1); e[k] = 1; x = np.arange(-k * NHIP, k * NHIP + 1); p[x % NF] = CubicSpline(np.arange(-k, k + 1) * NHIP, e, bc_type="clamped")(x)
    else: s = np.arange(NHIP) / NHIP; p[:NHIP] = 1 + 2 * s**3 - 3 * s**2; p[NF - NHIP:] = 3 * s**2 - 2 * s**3; p[0] = 1
    return np.fft.rfft(p).real


def _tuong_quan(f, Ts, W, so_nut):
    """R[l, a, i, b, j]: ∫ W·conj(T_ia)·T_jb·e^{-2πi f l·20 ms}, trung bình các robot, nhân cửa sổ tam giác để còn xác định dương."""
    S = 0.
    for T in Ts: X = T.transpose(0, 2, 1).reshape(len(f), 25); S = S + X.conj()[:, :, None] * X[:, None, :] / len(Ts)
    lag = np.arange(so_nut + 1); Q = np.exp(-2j * np.pi * np.outer(lag * NHIP * 1e-3, f)) * W * (2. / NF) * (f[1] - f[0]) / F0[1]; Q[:, 0] *= .5
    return np.einsum("lf,fxy->lxy", Q, S).real.reshape(-1, 5, 5, 5, 5) * (1 - lag / (so_nut + 1.))[:, None, None, None, None]


def _mg(Q):
    """mh.mg_v461 cho nhiều tư thế một lúc: ma trận quán tính M (n×6×6) và mô-men trọng lực G (n×6)."""
    n = len(Q); R, p = np.broadcast_to(np.eye(3), (n, 3, 3)).copy(), np.zeros((n, 3)); goc, truc, M, G = [], [], np.zeros((n, 6, 6)), np.zeros((n, 6)); g = np.array([0., 0., -9.80665])
    for i in range(6):
        goc.append(p); truc.append(R[:, :, 2]); c, s, ca, sa = np.cos(Q[:, i]), np.sin(Q[:, i]), mh.V461_ALPHA_COS[i], mh.V461_ALPHA_SIN[i]; A = np.zeros((n, 3, 3)); A[:, 0, 0], A[:, 0, 1], A[:, 0, 2], A[:, 1, 0], A[:, 1, 1], A[:, 1, 2], A[:, 2, 1], A[:, 2, 2] = c, -s * ca, s * sa, s, c * ca, -c * sa, sa, ca
        p = p + np.einsum("nij,nj->ni", R, np.column_stack([mh.V461_A_M[i] * c, mh.V461_A_M[i] * s, np.full(n, mh.V461_D_M[i])])); R = R @ A; tam = p + R @ mh._V461_COM_LOC[i]; I = R @ mh._V461_I_LOC[i] @ R.transpose(0, 2, 1); jv, jw = np.zeros((n, 3, 6)), np.zeros((n, 3, 6)); m = float(mh.V461_MASSES_KG[i])
        for j in range(i + 1): jv[:, :, j] = np.cross(truc[j], tam - goc[j]); jw[:, :, j] = truc[j]
        T = jv.transpose(0, 2, 1); M += m * T @ jv + jw.transpose(0, 2, 1) @ I @ jw; G -= m * T @ g
    return .5 * (M + M.transpose(0, 2, 1)), G


# ---------------- bước 1: bài toán LQ ----------------
class BaiToan:
    """Dự đoán sai số đầu bút của tập robot quanh một quỹ đạo, và lời giải LQ của phần bù."""
    def __init__(s, t, q, qm, ts, but=None):
        s._AB = None; s.ts = ts; s.t = t; s.m = m = len(t); T = t[-1]; s.n = n = int(round(T * 1000 / DT)) + 600 // DT; s.x = x = np.arange(n) * DT * 1e-3; xc = np.minimum(x, T); tr = (x < T)[:, None]; s.xc, s.tr = xc, tr; s.i = np.clip(np.rint(t * 1000 / DT).astype(int), 0, n - 1)
        s.N = N = sf.next_fast_len((n + 2500 // DT + 1) // 2) * 2; f = np.fft.rfftfreq(N, DT * 1e-3); s.kf = f <= FMAX; s.f = f[s.kf]; s.w = 2j * np.pi * s.f
        s.x0 = np.radians(q) / DQ; sp = CubicSpline(t, s.x0, bc_type="clamped"); s.p = sp(xc); v, a = sp(xc, 1) * tr, sp(xc, 2) * tr; vr = v * DQ
        qr = PchipInterpolator(t, np.radians(qm), axis=0)(xc); c = mh.tcp_batch_v461(qr); qn = np.radians(qm); J = np.empty((m, 3, 5))
        for j in range(5): e = np.zeros(6); e[j] = 1e-5; J[:, :, j] = (mh.tcp_batch_v461(qn + e) - mh.tcp_batch_v461(qn - e)) / 2e-5 * 1e6 * D5[j]
        s.Jn = J; xe = x / (t[1] - t[0]); k = np.minimum(xe.astype(int), m - 2); g = np.clip(xe - k, 0, 1)[:, None, None]; s.J = J[k] * (1 - g) + J[k + 1] * g                      # µm/xung
        viet = c[:, 2] * 1e3 < ts["z_giay"] if but is None else np.interp(xc, t, but) > .5; viet = viet if viet.mean() > .03 else np.ones(n, bool); L = 60 // DT; h = np.hanning(2 * L + 3)[1:-1]; s.w2 = (ts["nhac_but"] + (1 - ts["nhac_but"]) * np.clip(np.convolve(np.pad(viet.astype(float), L, "edge"), h / h.sum(), "valid"), 0, 1))[:, None]
        u = np.gradient(c[:, :2], axis=0); l = np.linalg.norm(u, axis=1); u /= np.maximum(l, 1e-9)[:, None]; s.phap = np.column_stack([u[:, 1], -u[:, 0], np.zeros(n)]) * (l > 1e-8)[:, None]
        i = np.arange(0, n, 60 // DT); i = np.r_[i, n - 1] if i[-1] < n - 1 else i; Mk, gk = _mg(qr[i]); k = np.clip(np.searchsorted(i, np.arange(n), "right") - 1, 0, len(i) - 2); g = ((np.arange(n) - i[k]) / (i[k + 1] - i[k]))[:, None]
        Mq = Mk[k] * (1 - g[:, :, None]) + Mk[k + 1] * g[:, :, None]; G = gk[k] * (1 - g) + gk[k + 1] * g; s.Mq = Mq[:, :, :5] * D5; qt = np.einsum("nij,nj->ni", Mq, a * DQ) + G - G[0]
        s.Dv = mh.bl_v461[:5] * D5; s.Dc = (mh.friction_v461 / np.cosh(np.clip(vr / .02, -30, 30))**2 / .02)[:, :5] * D5; s.R = _tap(ts["tap"]) if ts["tap"] else _robot(ts["robot"], ts["khop"]); s.gon = [(int(j), float(b), float(c), float(d)) for j, b, c, d in ts["gon"] or ()]; s.Gg = []; s.kms = []; s.y_gon = s.y_ms = 0.; theo_bu = ts["khop"] == "nhan_dang" or bool(ts["tap"]); s.giua = np.flatnonzero(viet)[viet.sum() // 2] if viet.any() else n // 2; s.qd = qr[s.giua]; Md = mh.mg_v461(s.qd)[0]
        f1 = F0[F0 <= FMAX][::3]; P = s.ft(s.p[:, :5] * D5); Ts, y0, K, X = [], [], [], []; ms_ = {}; w = 2j * np.pi * FG; f_ = s.ft(-(vr * mh.bl_v461)); q_ = s.ft(-qt); k_ = s.ft(-(mh.friction_v461 * np.tanh(vr / .02)))
        def nt(Y, h): u = h / BF; i = np.minimum(u.astype(int), len(FG) - 2); g = (u - i).astype(Y.real.dtype).reshape((-1,) + (1,) * (Y.ndim - 1)); a = Y[i]; b = Y[i + 1]; b -= a; b *= g; b += a; return b
        nhan = lambda A, x: (A @ x[:, :, None])[:, :, 0]; mau = (np.random.default_rng(1).standard_normal((len(f1), 5)) * _bp(f1)[:, None] * D5).astype(np.complex64); Jm = np.abs(s.J[s.giua]).max(0) / D5 / np.sqrt(len(f1)) * .15; vao = np.concatenate([P, q_, f_[:, :5], k_[:, :5]], 1).astype(np.complex64)
        for r in s.R:
            Gi, Gt = _he(r, s.qd, FG); D = _tre(r, FG); T = _T(r, Gi, Gt, D, Md, FG, True); Ts.append(nt(T, f1)); T5 = _T(dict(r, lag=r["lag"] - .5), Gi, Gt, D, Md, FG, True) if r["nd"] or ts["quan_tinh_tron"] else 0; Gt = Gt * np.exp(-w * r["lag"] * 1e-3)[:, None, None]; KD = Gi * (D - 1)[:, None, :]; tz = np.exp(-w * (15 + r["tre"]) * 1e-3) if not r["nd"] else D[:, 0]
            k = [KD, Gt * r["m"], Gt[:, :, :5], Gt[:, :, :5] * r["fr"], (T5 * D5[None, :, None] / D5[None, None, :] - np.eye(5)) if r["nd"] or ts["quan_tinh_tron"] else KD, Gi * np.stack([tz] + [np.ones(len(FG)) if not r["nd"] else D[:, j] for j in range(1, 5)], 1)[:, None, :]]; k.append(Gt * r["m"] * float(r["nd"] or ts["quan_tinh_tron"]) * np.exp(w * 5e-4)[:, None, None]); ms = np.zeros((n, 5))
            for j, (b, xs) in ((j, v if isinstance(v, tuple) else (v, None)) for j, v in r["ms"].items()):
                for b, xs in [(b, xs)] if xs is not None else b:
                    if (j, xs) not in ms_: ms_[j, xs] = z_ma_sat(s.p[:, j] - s.p[0, j], xs)
                    ms[:, j] -= b * ms_[j, xs]
                    if r["nd"] and theo_bu: s.kms.append((len(y0), j, xs, b))
            y = s.ift(nhan(nt(np.concatenate(k[:4] + [Gi], 2).astype(np.complex64), s.f), np.concatenate([vao, s.ft((ms * D5).astype(np.float32))], 1))) / D5 + s.p[:, :5] - qr[:, :5] / D5; y0.append(y); K.append(np.concatenate([x.reshape(len(FG), -1) for x in k], 1))
            if s.gon or r["nd"] and theo_bu: s.Gg.append((nt(Gi, s.f).astype(np.complex64), nt(D[:, 0], s.f) if r["nd"] else None))
            else: s.Gg.append(None)
            e = s.ift(_bp(s.f)[:, None] * s.ft(np.einsum("nij,nj->ni", s.J, y))) * np.sqrt(s.w2); u = ((mau + nhan(nt((k[0] + k[5]).astype(np.complex64), f1), mau)) * Jm).ravel(); X.append(np.r_[e.ravel() / np.sqrt(n), u.real, u.imag])
        # Rút gọn: tổng bình phương không đổi khi quay trực giao tập robot, nên chỉ giữ vài tổ hợp mang gần hết năng lượng (tổ hợp chính của sai số và của đáp ứng với phần bù)
        N_ = len(s.R); X = np.array(X); g, U = np.linalg.eigh(X @ X.T); U = U[:, ::-1][:, :max(1, min(ts["robot_goc"], N_))].T / np.sqrt(N_); s.giu_nang_luong = float(np.sort(g)[::-1][:len(U)].sum() / g.sum())
        s.u1 = U.sum(1); s.y0 = s.y00 = np.tensordot(U, np.array(y0), 1); s.Ug = U; K = np.tensordot(U, np.array(K), 1); s.K = []
        for k in K: z = nt(k, s.f).astype(np.complex64); s.K.append([z[:, a:b].reshape(len(s.f), 5, -1) for a, b in ((0, 25), (25, 55), (55, 80), (80, 105), (105, 130), (130, 155), (155, 185))])
        s.KT = np.concatenate([np.concatenate(k[:4], 2) for k in s.K], 1); s.KTH = s.KT.conj().transpose(0, 2, 1); s.J4 = s.J.astype(np.float32); s.J4t = s.J4.transpose(0, 2, 1); s.ph4 = s.phap.astype(np.float32); s.Mq4 = s.Mq.astype(np.float32); s.Dc4 = s.Dc.astype(np.float32)
        s.MqR = (s.Mq - Md[:, :5] * D5).astype(np.float32)                                                      # quán tính theo tư thế từng lúc trừ quán tính ở tư thế giữa bài (đã nằm trong đáp ứng của phần tròn xung)
        ph = _nhan_nut("spline")[:3 * len(f1)][::3]; s.phi = np.interp(s.f, F0, _nhan_nut("spline")) / DT; s.R1, s.R2 = (_tuong_quan(f1, Ts, ph**2 * W / DT, 25) for W in (_bp(f1)**2, np.ones(len(f1))))

    def ft(s, y): n, N = s.n, s.N; k = N - n; d = min(k // 2, 1500 // DT); w = np.linspace(1, 0, k - d, dtype=y.dtype)[:, None]; return sf.rfft(np.concatenate([y, np.repeat(y[-1:], d, 0), y[-1:] * w + y[:1] * w[::-1]]), axis=0, workers=LUONG)[s.kf]      # giữ đúng độ chính xác của đầu vào: số thực 32 bit nhanh gần gấp đôi

    def ift(s, Y): X = np.zeros((s.N // 2 + 1, Y.shape[1]), np.complex64 if Y.dtype == np.complex64 else complex); X[s.kf] = Y; return sf.irfft(X, s.N, axis=0, workers=LUONG)[:s.n]

    def them_gon(s, y):
        """Cộng ảnh hưởng của gợn đã biết (s.gon: khớp, bước sóng, cos, sin; xung) khi đường lệnh là y (m×5 xung ở nút). Gợn phụ thuộc vị trí nên tính lại theo đường đã bù."""
        if not s.gon: return
        x = CubicSpline(s.t, y, bc_type="clamped")(s.xc); O = []; nho = {}
        for Gi, F1 in s.Gg:
            if (F1 is None) not in nho:
                g = np.zeros((s.n, 5)); x1 = x if F1 is None else np.column_stack([s.ift(F1[:, None] * s.ft(x[:, :1]))[:, 0], x[:, 1:]])      # driver khớp 1 lọc lệnh thì gợn theo vị trí động cơ thật
                for j, ws, a, b in s.gon: th = 2 * np.pi / ws * x1[:, j]; g[:, j] += a * np.cos(th) + b * np.sin(th)
                nho[F1 is None] = s.ft(g * D5)
            O.append(s.ift((Gi @ nho[F1 is None][:, :, None])[:, :, 0]) / D5)
        s.y_gon = np.tensordot(s.Ug, np.array(O), 1); s.y0 = s.y00 + s.y_gon + s.y_ms

    def them_ma_sat(s, y):
        """Ma sát đảo dấu theo đường ĐÃ bù y (m×5 xung ở nút), không phải theo đường gốc: phần bù làm khớp đổi chiều sớm hơn và chạy hết hành trình ma sát nhanh hơn. Chỉ cho robot kiểu log thật; mo_phong_v4 giữ ma sát theo đường gốc."""
        if not s.kms: return
        x = CubicSpline(s.t, y, bc_type="clamped")(s.xc); K = {}
        for i, j, xs, b in s.kms: K[j, xs] = K.get((j, xs), 0) - b * s.Ug[:, i, None, None] * s.Gg[i][0][None, :, :, j] * D5[j]               # [tổ hợp, tần số, khâu]
        O = 0.
        for (j, xs), k in K.items(): d = s.ft((z_ma_sat(x[:, j] - x[0, j], xs) - z_ma_sat(s.p[:, j] - s.p[0, j], xs))[:, None]); O = O + k * d[None]
        s.y_ms = np.array([s.ift(o) for o in O]) / D5; s.y0 = s.y00 + s.y_gon + s.y_ms

    def _tai(s, b): sp = CubicSpline(s.t, b, bc_type="clamped"); v, a = sp(s.xc, 1) * s.tr, sp(s.xc, 2) * s.tr; return sp(s.xc), np.einsum("nij,nj->ni", s.Mq, a), v * s.Dv, v * s.Dc

    def them(s, b):
        """Lệch khớp thêm vào ở từng tổ hợp robot do bù nút b (m×5 xung): đi thẳng, trễ, và lực quán tính M(q(t))·b'' cùng ma sát khâu."""
        c, A, V, F = (x.astype(np.float32) for x in s._tai(b)); D = D5.astype(np.float32); Y = s.ift((s.KT @ s.ft(np.concatenate([c * D, -A, -V, -F], 1))[:, :, None])[:, :, 0]).reshape(s.n, -1, 5); Y /= D; Y += s.u1.astype(np.float32)[None, :, None] * c[:, None]; return Y.transpose(1, 0, 2)

    def dao_ham(s, Y):
        """Đạo hàm của tiêu chuẩn theo b, từ lệch khớp Y[tổ hợp] (chuyển vị của them). Tính ở số thực 32 bit, đủ cho sai số dừng của gradient liên hợp."""
        n, L, f4 = s.n, len(s.u1), np.float32; W = _bp(s.f)[:, None].astype(f4); D = D5.astype(f4); e = np.ascontiguousarray(Y.transpose(1, 0, 2), f4) @ s.J4t; w = s.w2.astype(f4); ph = s.ph4[:, None]
        d = s.ift(W * s.ft(w * s.ift(W * s.ft(e.reshape(n, -1))))).reshape(n, L, 3); d += w[:, :, None] * (f4(s.ts["lam"]) * (e @ s.ph4[:, :, None]) * ph + f4(s.ts["mu"]) * e); U = s.ft((d @ s.J4).reshape(n, -1)).reshape(-1, L, 5); Z = np.einsum("fli,l->fi", U, s.u1.astype(f4)); X = (s.KTH @ (U / D).reshape(-1, 5 * L, 1))[:, :, 0]
        w = s.w[:, None]; Z = Z + X[:, :5] * D - s.ft(np.einsum("nij,ni->nj", s.Mq4, s.ift(X[:, 5:11]))) * w**2 + s.ft(s.ift(X[:, 11:16]) * s.Dv.astype(f4) + s.ift(X[:, 16:21]) * s.Dc4) * w; return s.ift(Z * s.phi[:, None])[s.i].astype(float)

    def bang_goc(s):
        """Phần không đổi của Hesse dạng băng (chỉ phụ thuộc quỹ đạo và tập robot); dựng một lần, các lần giải sau chỉ thêm ràng buộc."""
        ts, m = s.ts, s.m; w = np.sqrt(s.w2[s.i]); J = s.Jn * w[:, :, None]; P = (J * s.phap[s.i][:, :, None]).sum(1); B = len(s.R1) - 1; AB = np.zeros((5 * B + 5, 5 * m))
        for l in range(B + 1):
            k = np.arange(m - l); g = np.einsum("kxi,kxj->kij", J[:m - l], J[l:]).reshape(m - l, 25); Z = g @ (s.R1[l] + ts["mu"] * s.R2[l]).transpose(1, 3, 0, 2).reshape(25, 25) + ts["lam"] * (P[:m - l, :, None] * P[l:, None]).reshape(m - l, 25) @ s.R2[l].transpose(1, 3, 0, 2).reshape(25, 25)
            for a in range(5):
                for b in range(5):
                    o = 5 * l + a - b                                                       # nút k+l khớp b đứng trước nút k khớp a khi đảo; chỉ số cột = 5(m-1-(k+l)) + b
                    if o >= 0: AB[o, 5 * (m - 1 - k - l) + b] += Z[:, 5 * a + b]
        s.dieu_khien = AB[0].mean(); AB[0] += ts["rho"]; c = np.zeros((m, 5)); c[1:-1] = 6 * ts["rd"]; dc = AB[0].max(); AB[0] += c[::-1].ravel(); AB[5, :-5] -= 4 * ts["rd"]; AB[10, :-10] += ts["rd"]; return AB, dc

    def bang(s, giu, dao, gt):
        """Hesse dạng băng, thứ tự nút ĐẢO NGƯỢC để phép khử đi từ cuối bài về đầu bài (đệ quy Riccati). Trả hàm giải."""
        m = s.m
        if s._AB is None: s._AB = s.bang_goc(); s.big = 300. * s.dieu_khien
        AB, dc = s._AB[0].copy(), s._AB[1]
        def cong(k, j, h, w_): AB[0, 5 * (m - 1 - k) + j] += w_ * h
        if dao.any(): k, j = np.nonzero(dao); h = s.big; cong(k, j, h, 1.); cong(k + 1, j, h, 1.); AB[5, 5 * (m - 2 - k) + j] -= h
        if gt.any(): k, j = np.nonzero(gt); h = s.big; cong(k, j, h, 4.); cong(k - 1, j, h, 1.); cong(k + 1, j, h, 1.); np.subtract.at(AB[5], 5 * (m - 1 - k) + j, 2 * h); np.subtract.at(AB[5], 5 * (m - 2 - k) + j, 2 * h); np.add.at(AB[10], 5 * (m - 2 - k) + j, h)
        AB[0, giu[::-1].ravel()] = dc * 1e6; L = cholesky_banded(AB, lower=True, check_finite=False); return lambda g: cho_solve_banded((L, True), g[::-1].ravel(), check_finite=False).reshape(m, 5)[::-1]

    def giai(s, b=None, dao=None, gt=None, dich=None, vong=None, sai=3e-3):
        """Gradient liên hợp, tiền điều kiện là nghiệm Riccati dạng băng. dao[k,j]: ép nút k và k+1 bằng nhau; gt[k,j]: ép sai phân bậc hai ở nút k bằng dich."""
        ts, m = s.ts, s.m; giu = np.zeros((m, 5), bool); giu[[0, -1]] = True; dao = np.zeros((m - 1, 5), bool) if dao is None else dao; gt = np.zeros((m, 5), bool) if gt is None else gt; s.big = 300. * getattr(s, "dieu_khien", 1e4); K0 = s.bang(giu, dao, gt); K = lambda g: np.where(giu, 0, K0(g))
        d2 = lambda y: np.vstack([y[:1] * 0, 2 * y[1:-1] - y[:-2] - y[2:], y[:1] * 0]); d2t = lambda z: 2 * z - np.vstack([z[1:], z[:1] * 0]) - np.vstack([z[:1] * 0, z[:-1]]); x0 = s.x0[:, :5]
        def phu(b, hang):                                                                    # phạt độ lớn, độ đổi và các ràng buộc đang chạm
            g = ts["rho"] * b + ts["rd"] * d2t(d2(b)); y = b + x0 if hang else b
            if dao.any(): z = s.big * np.where(dao, np.diff(y, axis=0), 0); g[1:] += z; g[:-1] -= z
            if gt.any(): g += s.big * d2t(np.where(gt, d2(y) - (dich if hang else 0), 0))
            return g
        A = lambda d: np.where(giu, 0, s.dao_ham(s.them(d)) + phu(d, False)); b = np.zeros((m, 5)) if b is None else b.copy(); r = -np.where(giu, 0, s.dao_ham(s.y0 + (s.them(b) if b.any() else 0)) + phu(b, True)); z = K(r); d = z.copy(); rz = r0 = (r * z).sum()
        for s.so_vong in range(1, (vong or ts["vong"]) + 1):
            if rz <= 0: break
            Ad = A(d); al = rz / (d * Ad).sum(); b += al * d; r -= al * Ad; z = K(r); rn = (r * z).sum()
            if rn < sai**2 * r0: break
            d = z + rn / rz * d; rz = rn
        return b


# ---------------- an toàn: gia tốc, đổi chiều ----------------
def dong_hoc(t, x):
    """Tốc độ và gia tốc động cơ lớn nhất từng khớp (vòng/s, vòng/s²) của đường qua các nút x (xung), chưa tròn."""
    s = CubicSpline(t, x / 4000, bc_type="clamped"); g = np.arange(0, t[-1], 1e-3); return np.abs(s(g, 1)).max(0), np.abs(s(g, 2)).max(0)


def _don_dieu(y):
    v, w = [], []
    for a in y.tolist():
        v.append(a); w.append(1)
        while len(v) > 1 and v[-2] > v[-1]: b, m = v.pop(), w.pop(); v[-1] = (v[-1] * w[-1] + b * m) / (w[-1] + m); w[-1] += m
    return np.repeat(v, w)


def khong_dao_them(x0, y):
    """Chiếu y về tập các đường chỉ đổi chiều ở những nút mà quỹ đạo gốc x0 đổi chiều: đổi chiều thêm là ma sát lật thêm một lần."""
    y = y.copy()
    for j in range(5):
        d = np.sign(np.round(np.diff(x0[:, j]), 6)); i = np.flatnonzero(d)
        if not len(i): continue
        cat = [0] + [int(b) for a, b in zip(i[:-1], i[1:]) if d[a] != d[b]] + [len(d)]; Z = []
        for a, b in zip(cat[:-1], cat[1:]): c = d[a:b][np.flatnonzero(d[a:b])[0]]; Z.append([a, b, c, c * _don_dieu(c * y[a:b + 1, j])])
        a, b, c, z = Z[0]; Z[0][3] = c * np.maximum(c * z, c * x0[0, j]); a, b, c, z = Z[-1]; Z[-1][3] = c * np.minimum(c * z, c * x0[-1, j])
        for a, b, c, z in Z: y[a + 1:b, j] = z[1:-1]
        y[[0, -1], j] = x0[[0, -1], j]
        for (a, b, c, z), (_, _, _, z2) in zip(Z[:-1], Z[1:]): y[b, j] = c * max(c * z[-1], c * z2[0])
    return y


# ---------------- bước 2: số xung nguyên và vận tốc từng nút ----------------
S41 = np.arange(41) / 20.; TN = NHIP * 1e-3; GT = .98 * GIA_TOC * 4000            # GT: gia tốc cho phép của đường phát thật (xung/s²)
PH0 = np.where(S41 < 1, 3 * S41**2 - 2 * S41**3, 1 - 3 * (S41 - 1)**2 + 2 * (S41 - 1)**3)                      # đường phát từng 1 ms khi nút giữa dời 1 xung
PH1 = TN * np.where(S41 < 1, S41**3 - S41**2, (S41 - 1)**3 - 2 * (S41 - 1)**2 + (S41 - 1))                     # và khi vận tốc nút giữa tăng 1 xung/s
CACH_DOI = [(0, r) for r in (-16, -8, -3, -1, 1, 3, 8, 16)] + [(n, r) for n in (-1, 1) for r in (-16, -6, 0, 6, 16)]       # các cách đổi một nút: (xung, bước 6,25 xung/s)


@functools.lru_cache(1)
def _noi_suy():
    """40 mốc 1 ms (kể từ nút trước) lấy từ 15 điểm trên lưới 4 ms, sai dưới 0,3 % tới 55 Hz."""
    w = 2 * np.pi * np.linspace(0, 55, 56) * DT * 1e-3; A = np.zeros((40, 15)); k = np.arange(-2, 4)
    for i in range(40): E = np.exp(1j * w[:, None] * k); y = np.exp(1j * w * (i % DT) / DT); A[i, i // DT:i // DT + 6] = np.linalg.lstsq(np.vstack([E.real, E.imag]), np.r_[y.real, y.imag], rcond=None)[0]
    return (A / DT).astype(np.float32)


def _gia_toc_nut(D, v0, v1):
    """Gia tốc lớn nhất (xung/s²) của đoạn bậc ba đi D xung trong 20 ms, vận tốc hai đầu v0, v1 (xung/s)."""
    return np.maximum(np.abs(6 * D / TN**2 - (4 * v0 + 2 * v1) / TN), np.abs(-6 * D / TN**2 + (2 * v0 + 4 * v1) / TN))


def _ha_gia_toc(n, r, y, vr, ch, tran, km=1.5, le=8, dv=10):
    """Một khớp: đưa gia tốc của đường phát ĐÃ TRÒN xuống dưới trần (xung/s²), sửa tại chỗ. Trả số đoạn còn vượt. tran là 98 % trần thật.
    n, r: vị trí và vận tốc nút; y, vr: đường chưa tròn và vận tốc của nó (cùng đơn vị r); ch: chiều đi từng đoạn. Chỉ động tới các nút cách chỗ vượt không quá le nút.
    Quy hoạch động: mỗi nút chọn một trong 3 số nguyên gần nhất và một trong 2·dv+1 vận tốc quanh vận tốc của đường chưa tròn, sao cho mọi đoạn dưới trần và lệch ít nhất."""
    m = len(n); g = lambda: _gia_toc_nut(np.diff(n), r[:-1] / .16, r[1:] / .16); vuot = np.flatnonzero(g() > tran)
    if not len(vuot): return 0
    a, b = np.maximum(vuot - le, 0), np.minimum(vuot + 1 + le, m - 1); i = np.r_[True, a[1:] > b[:-1]]
    for a, b in zip(a[i], b[np.r_[i[1:], True]]):                                              # các cửa sổ rời nhau, hai nút đầu cửa sổ giữ nguyên
        for he, no, d_, km_ in ((1., 1, dv, km), (1.0195, 1, dv, km), (1.0195, 2, 2 * dv, 1.99)):      # đoạn dài chạy sát trần có thể không còn cách nào dưới 98 %: khi đó cho tới 99,9 % trần thật, rồi cho chọn rộng hơn
            O, U = (z.ravel().astype(float) for z in np.meshgrid(np.arange(-no, no + 1), np.arange(-d_, d_ + 1), indexing="ij")); k = np.arange(a, b + 1); N = np.floor(y[k] + .5)[:, None] + O; R = np.rint(vr[k])[:, None] + U; phi = .3 * (N - y[k][:, None])**2 + .02 * (R - vr[k][:, None])**2; phi[np.abs(N - y[k][:, None]) > km_] = np.inf
            for e in (0, -1): N[e], R[e], phi[e] = n[k[e]], r[k[e]], np.inf; phi[e, 0] = 0.
            C = phi[0]; L = np.zeros((len(k), len(O)), int)
            for i_ in range(1, len(k)):
                D = N[i_][None] - N[i_ - 1][:, None]; q = _gia_toc_nut(D, R[i_ - 1][:, None] / .16, R[i_][None] / .16) / tran; T = C[:, None] + np.where((q <= he) & (ch[k[i_ - 1]] * D >= 0), 100 * np.maximum(q - .85, 0)**2, np.inf); L[i_] = T.argmin(0); C = T[L[i_], np.arange(len(O))] + phi[i_]
            if np.isfinite(C[0]): break
        if not np.isfinite(C[0]): continue                                                     # không có cách nào: để làm tròn như cũ, bước kiểm cuối sẽ thấy
        j = 0
        for i_ in range(len(k) - 1, 0, -1): n[k[i_]], r[k[i_]] = N[i_, j], R[i_, j]; j = L[i_, j]
    return int((g() > tran).sum())


def _duong_phat(n, r):
    """Đường STM32 phát, từng 1 ms, từ vị trí nút n (xung) và vận tốc nút r (bội 6,25 xung/s)."""
    m = len(n); i = np.arange(20 * (m - 1) + 1); k = np.minimum(i // 20, m - 2); g = ((i - 20 * k) / 20.)[:, None]; v = r / .16
    return n[k] * (2 * g**3 - 3 * g**2 + 1) + n[k + 1] * (3 * g**2 - 2 * g**3) + TN * (v[k] * (g**3 - 2 * g**2 + g) + v[k + 1] * (g**3 - g**2))


def _sua_doi_chieu(n, r, n0, r0, ch):
    """Chỗ đường phát lùi một xung ngược chiều đi (khớp gần như đứng yên, đường nằm sát ranh giới nửa xung): thay vài nút quanh đó bằng nút tròn thường. Sửa tại chỗ, 5 khớp."""
    m = len(n); sai = lambda j, a, b: np.flatnonzero((np.diff(np.floor(_duong_phat(n[a:b + 1, j:j + 1].astype(float), r[a:b + 1, j:j + 1].astype(float))[:, 0] + .5)).reshape(-1, 20) * np.where(ch[a:b, j:j + 1], ch[a:b, j:j + 1], 1) < 0).any(1))
    gt = lambda j, a, b: _gia_toc_nut(np.diff(n[a:b + 1, j]), r[a:b, j] / .16, r[a + 1:b + 1, j] / .16).max()
    for j in range(5):
        for k in sai(j, 0, m - 1):
            for w in range(1, 13):
                a, b = max(k - w + 1, 1), min(k + w + 1, m - 1); u, v = a - 1, min(b + 1, m - 1); cu = n[a:b, j].copy(), r[a:b, j].copy(); tran = max(gt(j, u, v), GT[j])
                n[a:b, j], r[a:b, j] = n0[a:b, j], r0[a:b, j]
                if not len(sai(j, u, v)) and gt(j, u, v) <= tran: break
                n[a:b, j], r[a:b, j] = cu


def _doi_chieu(d): d = d[np.abs(d) > 1e-6]; return int((np.diff(np.sign(d)) != 0).sum())


class TronNguyen:
    def __init__(s, P, y, nl=50, o=.5):
        """P: BaiToan; y: đường lệnh chưa tròn ở các nút (m×5 xung)."""
        s.P, s.y, s.m, s.n1, s.mu = P, y, P.m, 20 * (P.m - 1) + 1, P.ts["mu_tron"]; sp = CubicSpline(P.t, y, bc_type="clamped"); s.y1 = sp(np.arange(s.n1) * 1e-3); s.vy = sp(P.t, 1); d = np.diff(y, axis=0); s.chieu = np.sign(d) * (np.abs(d) > 1e-6)
        f = P.f; s.kb = kb = np.flatnonzero(f <= 60.); s.L = len(P.u1); I = np.eye(5); s.bp = _bp(f[kb])[:, None].astype(np.float32); s.J = P.J.astype(np.float32); s.Jt = s.J.transpose(0, 2, 1); s.w = P.w2[:, 0].astype(np.float32); s.wn = s.w[np.minimum(5 * np.arange(s.m), P.n - 1)]
        A0 = np.stack([u * I + k[4][kb] for u, k in zip(P.u1, P.K)], 1); A1 = np.stack([k[5][kb] for k in P.K], 1); B = np.concatenate([A0 - A1, A1], 3) * np.r_[D5, D5] / D5[:, None]       # đáp ứng khâu theo đường phát p và theo bậc thang xung X: [tần số, tổ hợp robot, khâu, (p, X) x khớp]
        s.e0 = np.stack([P.ift(_bp(f)[:, None] * P.ft(np.einsum("nij,nj->ni", P.J, e))) for e in P.y0 + P.them(y - P.x0[:, :5])], 1).astype(np.float32); s.K = B.reshape(len(kb), 5 * s.L, 10).astype(np.complex64); s.KH = s.K.conj().transpose(0, 2, 1)
        s.KL = (np.stack([k[6][kb] for k in P.K], 1) / D5[:, None]).reshape(len(kb), 5 * s.L, 6).astype(np.complex64); s.KLH = s.KL.conj().transpose(0, 2, 1); s.w2f = np.repeat(P.w[kb][:, None]**2, 5, 1).astype(np.complex64); s.w2f[:, 0] *= _tre(dict(nd=True, w1=ND["w1"]), f[kb])[:, 0]; s.co_tai = bool(np.abs(s.KL).max() > 0)
        # nhân cục bộ: đổi một xung ở mốc này làm đạo hàm ở các mốc quanh nó đổi bao nhiêu; J coi như không đổi trong từng ô 0,5 s
        fg = np.arange(0, 60.01, .4); i = np.unique(np.clip(np.searchsorted(f[kb], fg), 0, len(kb) - 1)); fg = f[kb][i]; Nl = nl + 15; tre = np.arange(-Nl, Nl + 1); df = np.gradient(fg); df[0] *= .5
        D = np.exp(2j * np.pi * np.outer(tre, fg) * DT * 1e-3) * (2 * DT * 1e-3 * df * (_bp(fg)**2 + s.mu)); KL, w2 = s.KL.reshape(len(kb), s.L, 5, 6)[i], s.w2f[i]
        def nhan(Mr):                                                                                           # Mr: phần quán tính khác tư thế giữa bài
            Y = B[i] if Mr is None else np.concatenate([B[i][..., :5] - np.einsum("flij,jk,fk->flik", KL, Mr, w2, optimize=True), B[i][..., 5:]], 3)
            X = Y.transpose(0, 2, 3, 1).reshape(len(fg), 50, s.L); C = (X.conj() @ X.transpose(0, 2, 1)).reshape(len(fg), 2500); return (D.real @ C.real - D.imag @ C.imag).reshape(len(tre), 5, 10, 5, 10)
        s.o = np.minimum((P.t / o).astype(int), int(P.t[-1] / o)); nb = s.o.max() + 1; g = np.clip(((np.arange(nb) + .5) * o * 1000 / DT).astype(int), 0, P.n - 1); JJ = np.einsum("gxi,gxj->gij", P.J[g], P.J[g]); H = np.empty((nb, len(tre), 10, 10))
        nhom = np.array_split(np.argsort(P.MqR[g, 0, 0]), min(3, nb)) if s.co_tai else [np.arange(nb)]                      # các ô có tư thế gần nhau dùng chung một đáp ứng
        for k in nhom: H[k] = np.einsum("niajb,gij->gnab", nhan(P.MqR[g[k]].mean(0) if s.co_tai else None), JJ[k], optimize=True)
        s.lo = np.arange(-nl, nl + 15); b = np.arange(15)[:, None] - np.arange(15) + Nl; s.H = H.astype(np.float32); s.Hq = np.empty((nb, 5, 30, 30), np.float32); s.lech = s.lo[0] + Nl
        for j in range(5): c = [j, j + 5]; s.Hq[:, j] = H[:, b][:, :, :, c][..., c].transpose(0, 3, 1, 4, 2).reshape(nb, 30, 30)

    def anh_huong(s, o, j, vp, vx):
        """Đạo hàm ở các mốc quanh nút đổi bao nhiêu khi khớp j đổi vp (đường phát) và vx (bậc thang xung) ở 15 mốc 4 ms: tích chập với nhân của ô thời gian o."""
        Hp, Hx, n = s.H[o, :, :, j], s.H[o, :, :, j + 5], len(s.lo); G = np.zeros((len(o), n, 10), np.float32)
        for k in range(15): i = s.lech - k; G += Hp[:, i:i + n] * vp[:, k, None, None] + Hx[:, i:i + n] * vx[:, k, None, None]
        return G

    def dao_ham(s, p, X, can=True):
        """Tiêu chuẩn dự đoán s.E (và s.rung, chỉ phần 5-40 Hz) khi phát đường p với bậc thang xung X; trả đạo hàm theo p và X trên lưới 4 ms."""
        P, N, n = s.P, s.P.N, s.P.n; U = np.empty((n * DT, 10), np.float32); a = min(s.n1, n * DT); U[:a, :5] = (p - s.y1)[:a]; U[:a, 5:] = (X - s.y1)[:a]; U[a:] = U[a - 1]; U = sf.rfft(U, N * DT, axis=0, workers=LUONG)[s.kb] / DT; nk = N // 2 + 1; w = s.w[:, None]
        fr = lambda y: sf.rfft(y, N, axis=0, workers=LUONG)[s.kb]
        def ir(Y, d=0): Z = np.zeros((nk, Y.shape[1]), np.complex64); Z[s.kb] = Y; return sf.irfft(Z, N, axis=0, workers=LUONG)[:n + d]
        Y = (s.K @ U[:, :, None])[:, :, 0]
        if s.co_tai: Y -= (s.KL @ fr((P.MqR @ ir(U[:, :5] * s.w2f)[:, :, None])[:, :, 0])[:, :, None])[:, :, 0]
        e = (ir(Y).reshape(n, s.L, 5) @ s.Jt).reshape(n, -1); et = ir(fr(e) * s.bp) + s.e0.reshape(n, -1); s.rung = float((w * et**2).sum()); s.E = s.rung + s.mu * float((w * e**2).sum())
        if not can: return
        z = ir(fr(w * et) * s.bp) + s.mu * w * e; Z = fr((z.reshape(n, s.L, 3) @ s.J).reshape(n, -1))[:, :, None]; g = (s.KH @ Z)[:, :, 0]
        if s.co_tai: g[:, :5] -= fr((ir((s.KLH @ Z)[:, :, 0])[:, None] @ P.MqR)[:, 0]) * s.w2f.conj()
        return ir(g, 100)

    def bat_dau(s, f0=14.5, r=.8):
        """Làm tròn có hồi tiếp sai số ở chỗ bút trên giấy (đẩy sai số khỏi 10-20 Hz), làm tròn thường ở chỗ khác; không tạo thêm chỗ đổi chiều."""
        n = np.floor(s.y + .5); c1, c2 = -2 * r * np.cos(2 * np.pi * f0 * TN), r * r; viet = (s.wn > .3).tolist()
        for j in range(5):
            e1 = e2 = 0.; y, ch, ra = s.y[:, j].tolist(), s.chieu[:, j].tolist(), n[:, j].tolist()
            for k in range(1, s.m - 1):
                z = y[k] - c1 * e1 - c2 * e2 if viet[k] else y[k]; v = np.floor(min(max(z, y[k] - .99), y[k] + .99) + .5); c = ch[k - 1]; v = max(v, ra[k - 1]) if c > 0 else min(v, ra[k - 1]) if c < 0 else ra[k - 1]; ra[k] = v; e1, e2 = (z - v, e1) if viet[k] else (0., 0.)
            n[:, j] = ra
        return n, np.rint(s.vy * .16)

    def giai(s, vong=8, cach=16, hat=0):
        rg = np.random.default_rng(hat); m, y, ch, F = s.m, s.y, s.chieu, np.float32; n, r = s.bat_dau(); km = np.asarray(s.P.ts["lech_toi_da"], float)[:, None]; [_ha_gia_toc(n[:, j], r[:, j], y[:, j], s.vy[:, j] * .16, ch[:, j], GT[j]) for j in range(5)]; DN, DR = np.array(CACH_DOI, float).T; V = DN[:, None] * PH0 + DR[:, None] / .16 * PH1; V4 = V.astype(F); La = _noi_suy(); Vm = V4[:, :40] @ La; C = len(DN); s.lich = []
        HX = s.Hq[:, :, 15:, 15:].copy(); VHX = 2 * Vm @ s.Hq[:, :, :15, 15:]; VHV = ((Vm @ s.Hq[:, :, :15, :15]) * Vm).sum(-1)                                                             # phần bậc hai của tiêu chuẩn, tính sẵn cho từng cách đổi
        a = (_gia_toc_nut(np.diff(n, axis=0), r[:-1] / .16, r[1:] / .16) > GT).any(1); lam = s.wn > .3; lam[1:] |= a; lam[:-1] |= a
        tot = np.inf, n, r
        for lan in range(vong):
            p = _duong_phat(n, r); X = np.floor(p + .5); G = s.dao_ham(p, X); s.lich.append(s.rung); phat = 10. * s.E
            if s.E < tot[0]: tot = s.E, n.copy(), r.copy()
            for c in rg.permutation(cach):                                                      # mỗi lượt xét các nút cách nhau 0,32 s, đủ xa để gần như không ảnh hưởng nhau
                k = np.arange(2 + c, m - 2, cach); k = k[lam[k]]; K = len(k)
                if not K: continue
                i = 20 * (k - 1)[:, None] + np.arange(41); goc = n[k][:, :, None]; Xc = np.floor((p[i].transpose(0, 2, 1) - goc + .5).astype(F)[:, :, None] + V4); dX = Xc - (X[i].transpose(0, 2, 1) - goc).astype(F)[:, :, None]; du = np.stack([ch[k - 1], ch[k]], 2)[:, :, None].astype(F)
                b0, b1 = Xc[..., 1:21] - Xc[..., :20], Xc[..., 21:] - Xc[..., 20:40]; duoc = ((b0 * du[..., :1]).min(-1) >= 0) & ((b1 * du[..., 1:]).min(-1) >= 0)                          # chỉ nhận cách đổi giữ nguyên chiều đi của bậc thang xung
                if (du == 0).any(): duoc &= ((du[..., 0] != 0) | ~b0.any(-1)) & ((du[..., 1] != 0) | ~b1.any(-1))
                rk, v0, v2 = r[k][:, :, None] / .16, r[k - 1][:, :, None] / .16, r[k + 1][:, :, None] / .16; D0, D1 = goc - n[k - 1][:, :, None], n[k + 1][:, :, None] - goc; vk = rk + DR / .16
                g1, g0 = (np.maximum(np.maximum(_gia_toc_nut(D0 + d, v0, v), _gia_toc_nut(D1 - d, v, v2)) / GT[:, None], 1.) for d, v in ((DN, vk), (0., rk)))                                      # phần gia tốc vượt mức cho phép, trước và sau khi đổi
                duoc &= (np.abs(goc + DN - y[k][:, :, None]) <= km) & (g1 <= g0); mX = dX[..., :40] @ La; g = G[5 * (k - 1)[:, None] - 2 + np.arange(15)].transpose(0, 2, 1); o = s.o[k]
                dE = 2 * (g[:, :5] @ Vm.T + (mX @ g[:, 5:, :, None])[..., 0]) + s.wn[k][:, None, None] * (VHV[o] + (mX * (VHX[o] + mX @ HX[o])).sum(-1)) + phat * (g1 - g0); dE = np.where(duoc, dE, 1e30).reshape(K, -1); h = dE.argmin(1); q = np.flatnonzero(dE[np.arange(K), h] < -1e-6 * s.E / m)
                if not len(q): continue
                j, a = np.divmod(h[q], C); kq = k[q]; n[kq, j] += DN[a]; r[kq, j] += DR[a]; dG = s.anh_huong(o[q], j, Vm[a], mX[q, j, a]) * s.wn[kq][:, None, None]
                for u, (k_, j_, a_) in enumerate(zip(kq, j, a)): i0 = 20 * (k_ - 1); p[i0:i0 + 41, j_] += V[a_]; X[i0:i0 + 41, j_] += dX[q[u], j_, a_]; o0 = 5 * (k_ - 1) - 2 + s.lo[0]; u0 = max(0, -o0); u1 = min(len(s.lo), len(G) - o0); G[o0 + u0:o0 + u1] += dG[u, u0:u1]
        p = _duong_phat(n, r); s.dao_ham(p, np.floor(p + .5), False); s.lich.append(s.rung); return (n, r) if s.E <= tot[0] else tot[1:]          # mô hình cục bộ chỉ gần đúng: lấy vòng tốt nhất


# ---------------- gọi từ tool ----------------
_NHO = [None, None]                                                              # bài toán vừa dựng trong tinh_bu, để lam_tron_nut khỏi dựng lại


def _vao(t_s, q_lenh_do, q_muon_do):
    """Kiểm đầu vào. Trả (t, q, qm, lý do không dùng được)."""
    def so(x):
        try: return np.array(x, float)
        except (TypeError, ValueError): return None
    t, q, qm = map(so, (t_s, q_lenh_do, q_muon_do))
    if t is None or q is None or qm is None: n = max([len(x) for x in (t, q, qm) if x is not None and x.ndim] or [0]); return np.full(n, np.nan), np.full((n, 6), np.nan), np.full((n, 6), np.nan), "đầu vào không phải số"
    if t.ndim != 1 or q.shape != (len(t), 6): return t, q, qm, "t_s phải là n mốc và q_lenh_do phải là n×6"
    if qm.shape != q.shape: return t, q, qm, "q_muon_do phải cùng cỡ n×6 với q_lenh_do"
    if not (np.isfinite(t).all() and np.isfinite(q).all() and np.isfinite(qm).all()): return t, q, qm, "đầu vào có NaN hoặc vô cùng"
    if len(t) < 60: return t, q, qm, "bài ngắn hơn 1,2 giây"
    if np.abs(np.diff(t) - TN).max() > 1e-6: return t, q, qm, "các nút không cách đều 20 ms"
    if np.abs(q - qm).max() > 5: return t, q, qm, "q_lenh_do lệch q_muon_do quá 5 độ"
    return t - t[0], q, qm, ""


def _tham_so(tham_so):
    la = set(tham_so or {}) - set(THAM_SO)
    if la: raise ValueError(f"tham số lạ: {sorted(la)}")
    ts = dict(THAM_SO, **(tham_so or {}))
    if ts["khop"] not in ("lai", "nhan_dang", "mo_phong"): raise ValueError(f"khop phải là lai, nhan_dang hoặc mo_phong, nhận {ts['khop']!r}")
    return ts


def _bao(ham, ly_do):
    LY_DO[ham] = ly_do
    if ly_do: warnings.warn(f"{ham}: {ly_do}", RuntimeWarning, stacklevel=3)


def _vuot(t, q):
    """Đường lệnh có vượt giới hạn động cơ không (như kiem_gioi_han)."""
    v, a = dong_hoc(t, np.radians(q) / DQ); g = np.r_[GIA_TOC, 4.]; x = [f"khớp {j + 1}: {a[j]:.2f} vòng/s² (giới hạn {g[j]:g})" for j in range(6) if a[j] > g[j]] + [f"khớp {j + 1}: {v[j]:.2f} vòng/s (giới hạn {TOC_DO:g})" for j in range(6) if v[j] > TOC_DO]; return "; ".join(x)


def tinh_bu(t_s, q_lenh_do, q_muon_do, but_xuong=None, tham_so=None):
    """Phần bù trơn (độ, n×6) để cộng vào q_lenh_do ở cùng các nút 20 ms. Bằng 0 ở hai đầu và ở khớp 6; bằng 0 hết nếu có gì bất thường, lý do ở LY_DO["tinh_bu"].
    q_muon_do: góc muốn cả tay đạt tới. but_xuong: 0/1 từng nút; bỏ trống thì coi bút chạm giấy khi đầu bút ở dưới z_giay (mm)."""
    t, q, qm, ly = _vao(t_s, q_lenh_do, q_muon_do); khong = np.zeros(q.shape if q.ndim == 2 else (len(np.atleast_1d(t)), 6))
    if not ly and _vuot(t, q): ly = "đường lệnh gốc đã vượt giới hạn, " + _vuot(t, q)
    if ly: _bao("tinh_bu", ly); return khong
    try:
        but = None if but_xuong is None else np.asarray(but_xuong, float).ravel()
        if but is not None and (len(but) != len(t) or not np.isfinite(but).all()): raise ValueError("but_xuong phải có đúng một giá trị mỗi nút")
        ts = _tham_so(tham_so); P = BaiToan(t, q, qm, ts, but); y = _bu_lq(P, t); b = np.zeros_like(q); b[:, :5] = np.degrees((y - P.x0[:, :5]) * D5); b[[0, -1]] = 0
        ly = "phần bù ra NaN" if not np.isfinite(b).all() else f"phần bù quá lớn ({np.abs(np.radians(b) / DQ).max():.0f} xung)" if np.abs(np.radians(b) / DQ).max() > BU_TOI_DA else "đường đã bù vượt giới hạn, " + _vuot(t, q + b) if _vuot(t, q + b) else ""
    except Exception as e: ly = f"lỗi khi tính: {type(e).__name__}: {e}"                       # tool vẫn phải chạy tiếp bằng đường lệnh gốc
    if ly: _bao("tinh_bu", ly); return khong
    _NHO[:] = [hash((t.tobytes(), qm.tobytes(), str(sorted(ts.items())))), P]; _bao("tinh_bu", ""); return b


def _bu_lq(P, t):
    """Giải bài LQ kèm ràng buộc gia tốc và cấm đổi chiều thêm. Trả đường lệnh đã bù, chưa tròn (m×5 xung)."""
    x0 = P.x0[:, :5]; ts = P.ts; h2 = TN**2 * 4000; gh = np.maximum(ts["he_gia_toc"] * GIA_TOC, dong_hoc(t, x0)[1] + .05); b = P.giai()
    for _ in range(2 if P.kms else 0): P.them_ma_sat(x0 + b); b = P.giai(b, vong=4)           # ma sát theo đường đã bù: hai lần lặp là đứng yên
    if P.gon: P.them_gon(x0 + b); b = P.giai(b)                                               # gợn đã biết: bù như một nhiễu biết trước; phần bù của nó dưới 1 xung nên không phải lặp thêm
    dao = np.zeros((len(t) - 1, 5), bool); gt = np.zeros((len(t), 5), bool); dich = np.zeros((len(t), 5)); dx0 = np.sign(np.round(np.diff(x0, axis=0), 6))
    for _ in range(2):                                                                        # tập ràng buộc đang chạm: đưa vào lại bài toán
        y = x0 + b; md = (dx0 * np.diff(y, axis=0) < -1e-3) & ~dao; a = np.vstack([y[:1] * 0, 2 * y[1:-1] - y[:-2] - y[2:], y[:1] * 0]); mg = (np.abs(a) > gh * h2) & ~gt
        if not mg.any() and md.sum() < 1: break
        dao |= md; gt |= mg; dich = np.where(mg, np.sign(a) * gh * h2 * .97, dich); b = P.giai(b, dao, gt, dich, vong=3, sai=1e-2)
    y = khong_dao_them(x0, x0 + b)
    for _ in range(12):                                                                       # chốt chặn cuối: còn vượt thì làm mượt phần bù
        if not (dong_hoc(t, y)[1] > gh).any(): break
        b = y - x0; b[1:-1] = .25 * b[:-2] + .5 * b[1:-1] + .25 * b[2:]; y = khong_dao_them(x0, x0 + b)
    if P.gon: P.them_gon(y)
    P.them_ma_sat(y); return y


def _tron_thuong(t, q):
    """Đúng như tron_nut(): nút tròn tới xung gần nhất, vận tốc nút lấy từ spline."""
    x = np.radians(q) / DQ; n = np.floor(x + .5).astype(np.int64); r = np.rint(CubicSpline(t, x, bc_type="clamped")(t, 1) * .16).astype(np.int64); return n, r


def _bang(t, n, r): return dict(dt_slots=np.rint(np.diff(t) * 4e5).astype(np.int64), dp=np.diff(n, axis=0), v0_raw=r[:-1], v1_raw=r[1:])


def lam_tron_nut(t_s, q_lenh_do, q_muon_do, tham_so=None):
    """Bảng nút cho STM32, đúng dạng của tron_nut(): dt_slots, dp, v0_raw, v1_raw. q_lenh_do: đường lệnh SẼ GỬI (đã cộng tinh_bu, nếu có).
    Nút đầu và nút cuối giữ đúng; nút giữa lệch đường chưa tròn không quá 2 xung. Có gì bất thường thì làm tròn như tron_nut(), lý do ở LY_DO["lam_tron_nut"];
    riêng đầu vào có NaN thì trả bảng đứng yên, vì không có đường nào để đi."""
    t, q, qm, ly = _vao(t_s, q_lenh_do, q_muon_do)
    if t.ndim != 1 or q.shape != (len(t), 6) or len(t) < 2 or not (np.isfinite(t).all() and np.isfinite(q).all() and (np.diff(t) > 0).all()):
        k = max(len(t) - 1, 0) if t.ndim == 1 else 0; o = np.zeros((k, 6), np.int64); _bao("lam_tron_nut", (ly or "mốc thời gian không tăng") + "; trả bảng đứng yên"); return dict(dt_slots=np.full(k, int(TN * 4e5), np.int64), dp=o, v0_raw=o.copy(), v1_raw=o.copy())
    n0, r0 = _tron_thuong(t, q); n, r = n0.copy(), r0.copy()
    if not ly:
        try:
            ts = _tham_so(tham_so); kh = hash((t.tobytes(), qm.tobytes(), str(sorted(ts.items())))); y = np.radians(q[:, :5]) / D5; P = _NHO[1] if _NHO[0] == kh else None
            if P is None or np.abs(y - P.x0[:, :5]).max() > BU_TOI_DA: P = BaiToan(t, q, qm, ts); _NHO[:] = [kh, P]
            z = np.radians(q[:, 5]) / DQ[5]; vz = CubicSpline(t, z, bc_type="clamped")(t, 1) * .16; a, b = n[:, 5].astype(float), r[:, 5].astype(float); _ha_gia_toc(a, b, z, vz, np.sign(np.round(np.diff(z), 6)), .98 * 4 * 4000); n[:, 5], r[:, 5] = a, b                  # khớp 6 không bù, chỉ giữ gia tốc
            S = TronNguyen(P, y); a, b = S.giai(max(min(7, ts["vong_tron"]), int(ts["vong_tron"] * min(1., 2500 / P.m)))); _sua_doi_chieu(a, b, n0, r0, S.chieu); n[:, :5], r[:, :5] = a.astype(np.int64), b.astype(np.int64); n[[0, -1]], r[[0, -1]] = n0[[0, -1]], r0[[0, -1]]; ly = _kiem_tron(t, q, n, r, n0, r0)
        except Exception as e: ly = f"lỗi khi tính: {type(e).__name__}: {e}"
        if ly: n, r = n0, r0
    _bao("lam_tron_nut", ly); return _bang(t, n, r)


def _kiem_tron(t, q, n, r, n0, r0):
    """Bảng nút mới có tệ hơn làm tròn thường ở điểm nào không: lệch nút, gia tốc và tốc độ của đường phát thật, số lần đổi chiều. Trả lý do loại, rỗng là đạt."""
    x = np.radians(q) / DQ; gt = np.r_[GIA_TOC, 4.] * 4000
    def do(n, r): v = r / .16; D = np.diff(n, axis=0); p = _duong_phat(n.astype(float), r.astype(float)); return _gia_toc_nut(D, v[:-1], v[1:]).max(0), np.maximum(np.abs(v).max(0), np.abs(1.5 * D / TN - (v[:-1] + v[1:]) / 4).max(0)), [_doi_chieu(d) for d in np.diff(np.floor(p + .5), axis=0).T]
    (a, v, c), (_, _, c0) = do(n, r), do(n0, r0); goc = [_doi_chieu(d) for d in np.diff(x, axis=0).T]
    if np.abs(n - x).max() > 2: return "nút tròn lệch quá 2 xung"
    if (a > gt).any(): return "gia tốc đường phát đã tròn vượt giới hạn, " + ", ".join(f"khớp {j + 1}: {a[j] / 4000:.2f} vòng/s² (giới hạn {gt[j] / 4000:g})" for j in np.flatnonzero(a > gt))
    if (v > TOC_DO * 4000).any(): return "tốc độ đường phát đã tròn vượt giới hạn"
    if any(i > max(j, k) for i, j, k in zip(c, c0, goc)): return "đường phát đổi chiều nhiều hơn đường gốc"
    return ""
