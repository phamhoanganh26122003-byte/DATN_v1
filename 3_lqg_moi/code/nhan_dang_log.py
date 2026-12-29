"""Nhận dạng robot và dựng lại chuyển động của KHÂU từ một log encoder 1 kHz. Dùng chung cho uoc_luong_dau_but.py (việc A1) và chinh_theo_log.py (việc A2).

Encoder chỉ thấy động cơ. Khâu (và đầu bút) nối với động cơ qua lò xo, nên muốn biết đầu bút phải biết robot này cứng, nặng, nhanh cỡ nào. Cách làm:
  1. Mô hình: động cơ bậc hai (tốc độ driver wn) kéo khâu đàn hồi (khối lượng, độ cứng) dưới tải của quỹ đạo, tuyến tính quanh tư thế viết, tính theo tần số 0,6-42 Hz.
  2. Phần đã biết: xung đã gửi, tải trọng lực và quán tính. Phần tuyến tính chưa biết, giải thẳng bằng bình phương tối thiểu có tiên nghiệm: lệch trễ từng khớp, ma sát, gợn động cơ,
     và "có xung bù của chế độ LQR hay không" (luật LQR tính lại được từ đường lệnh). Phần còn lại coi là đầu vào ngẫu nhiên có phổ (lọc Wiener).
  3. Bảy thông số robot (wn khớp 1-5, khối lượng, độ cứng) và năm độ lớn của phần ngẫu nhiên lấy theo hợp lý cực đại có tiên nghiệm.
Khớp 1 có hai cách cấu tạo và log tự chọn: "S" như mo_phong_v4 (trễ thuần 15 ms, vòng kín mềm, gợn theo vị trí lệnh), "R" như 12 log robot thật (driver lọc lệnh 80 rad/s, động cơ cứng,
gợn theo vị trí động cơ). Chỉ numpy, scipy và tich_hop.lqg. Mọi khoảng tiên nghiệm là GIẢ ĐỊNH, lấy theo robot_ngau_nhien trong mo_phong_v4."""
from __future__ import annotations
import numpy as np
from scipy import fft as sf
from scipy.interpolate import CubicSpline
from scipy.signal import butter, sosfiltfilt
import noi_tool  # noqa: F401 - cho Python thấy tool
from tich_hop.d_lqr_lqg import lqg_rung_khau as lk, lqg_toi_uu as tu, mo_hinh as mh
from tich_hop.d_lqr_lqg.gains import doc_he_so
from tich_hop.b_lap_lich.lq_nhin_truoc import DQ, WN0, _mg, z_ma_sat

JM, ZZ, KK, CC, BL, FC = mh.jm_v461, mh.zz_v461, mh.kk_v461, mh.cc_v461, mh.bl_v461, mh.friction_v461
PHAT_SOM = np.array([15, 0, 0, 0, 0, 16]); I6 = np.arange(6); F0, F1, PHO = .6, 42., 6.     # ms khớp 1 và 6 phát sớm; dải tần dùng để so (Hz); tần số gãy của phần ngẫu nhiên
W1R, Z1R = 80., .75                                                              # ĐO THẬT (nhận dạng từ 12 log): driver khớp 1 lọc lệnh bậc hai
GON = ((0, 40., .3), (2, 80., .3), (3, 80., 2.5), (3, 40., .5), (4, 40., .2), (4, 20., .15))  # khớp, bước sóng (xung), độ lệch chuẩn tiên nghiệm (xung)
_LQR = {}


def lui(x, ms):
    """Dãy 1 kHz lùi lại ms mili giây (âm là đưa lên trước), giữ giá trị ở hai đầu."""
    k = np.arange(len(x)) - ms; i = np.arange(len(x)); return np.interp(k, i, x) if x.ndim == 1 else np.column_stack([np.interp(k, i, z) for z in x.T])


def bu_lqr(p, q0):
    """Xung bù chế độ LQR của STM32 sẽ phát trên đường lệnh p (n×6 xung, chưa tròn). Luật chỉ phụ thuộc đường lệnh nên tính lại được, không cần log."""
    n = len(p); N = sf.next_fast_len(n + 3000, real=True); v = np.gradient(p, 1e-3, axis=0) * DQ; a = np.gradient(v, 1e-3, axis=0); f = np.fft.rfftfreq(N, 1e-3); k = np.flatnonzero(f <= 60)
    if not _LQR:
        d = tu.thiet_ke_lqr(doc_he_so()); K, KT = d["K"].copy(), d["KT"].copy(); K[5] = KT[5] = 0; A = d["Aa"] - d["Ba"] @ K; B = d["Ba"] @ KT + d["Ea"]
        _LQR.update(d=d, H=np.array([-K @ np.linalg.solve(z * np.eye(len(A)) - A, B) + KT for z in np.exp(2j * np.pi * np.arange(0, 60.2, .1) * 1e-3)]))
    d, H = _LQR["d"], _LQR["H"]; t = lk.tau_tham_chieu(a, v, p * DQ, d["q_design"], d["he_so_ma_sat"]); w = (.5 + .5 * np.cos(np.pi * np.arange(1, N - n + 1) / (N - n)))[:, None]; T = sf.rfft(np.vstack([t, t[-1:] * w]), axis=0)[k]
    u = f[k] / .1; i = np.minimum(u.astype(int), len(H) - 2); g = (u - i)[:, None, None]; U = np.zeros((len(f), 6), complex); U[k] = ((H[i] * (1 - g) + H[i + 1] * g) @ T[:, :, None])[:, :, 0]; return sf.irfft(U, N, axis=0)[:n] / DQ


class Log:
    """Một lần chạy. Mọi dãy 1 kHz cùng dài n, cùng gốc giờ.
      p (n,6)    đường lệnh đã phát, xung kể từ q0 (rad), chưa kể xung bù của LQR/LQG và khử gợn
      goc (n,6)  đường chữ gốc (rad), giờ lệnh: khớp 2-5 của lệnh KHÔNG trùng nó, khớp 1 và 6 của lệnh sớm hơn PHAT_SOM
      enc (n,6)  encoder trừ lệnh đã làm tròn (xung)
      but (n,)   bút trên giấy
      bu_san     (n,6) xung, phần bù sẵn chưa tròn nếu biết; bỏ trống thì lấy hiệu p - goc lọc 13 Hz
      xung_bu    (n,6) xung bù thật sự đã phát nếu log có ghi; bỏ trống thì cho phép "có thể có LQR" """
    TEN = ["wn1", "wn2", "wn3", "wn4", "wn5", "khoi_luong", "do_cung"]
    TB = np.r_[np.full(5, .13), 0., 0., np.log([.5, 1.5, .8, .8, .5])]; SD = np.r_[np.full(5, .33), .13, .2, np.full(5, .8)]        # logarit; wn ×0,65-2; khối lượng 0,8-1,25; độ cứng 0,7-1,4; độ lớn phần ngẫu nhiên (xung)

    def __init__(s, p, goc, enc, but, q0, khop1="S", bu_san=None, xung_bu=None, ma_sat_khac=None):
        if khop1 == "R": s.TB, s.SD = s.TB.copy(), s.SD.copy(); s.TB[0], s.SD[0] = 0., .15                                  # loại R: động cơ khớp 1 cứng (wn gấp 4 mô hình), log chữ "a" chỉ cho phép ×0,75-1,5
        s.n = n = len(p); s.N = N = sf.next_fast_len(n + 1500, real=True); s.khop1 = khop1; f = np.fft.rfftfreq(N, 1e-3); s.k = np.flatnonzero((f >= F0) & (f <= F1)); s.f = f[s.k]; s.s = 2j * np.pi * s.f; s.nf = len(f)
        w = (.5 + .5 * np.cos(np.pi * np.arange(1, N - n + 1) / (N - n)))[:, None]; F = s.F = lambda z: sf.rfft(np.vstack([z - z[:1], (z[-1:] - z[:1]) * w]), axis=0)[s.k]
        qg = goc[np.flatnonzero(but)[but.sum() // 2]] if but.any() else goc[n // 2]; s.M, G0 = mh.mg_v461(qg); d = 1e-5 * np.eye(6); s.G = np.column_stack([(mh.mg_v461(qg + d[j])[1] - mh.mg_v461(qg - d[j])[1]) / 2e-5 for j in range(6)])
        g = np.column_stack([lui(goc[:, j] / DQ[j], -PHAT_SOM[j]) for j in range(6)]) - q0 / DQ                          # đường lệnh KHÔNG, chưa tròn nút
        if bu_san is not None: g = g + bu_san
        else:
            e = p - g; co = np.sqrt((e**2).mean(0)) > .8                                                                  # lệch hơn 0,8 xung thì không phải do làm tròn: đường đã cộng phần bù
            if co.any(): g = g + np.where(co, sosfiltfilt(butter(4, 13, "lowpass", fs=1000, output="sos"), e, axis=0), 0.)
        s.p_le = g; q = g * DQ + q0; v = np.gradient(q, 1e-3, axis=0); a = np.gradient(v, 1e-3, axis=0); i = np.arange(0, n, 20); Mq, Gq = _mg(q[i]); x = np.arange(n); Gq = np.column_stack([np.interp(x, i, z) for z in Gq.T]); Mq = Mq[np.minimum((x + 10) // 20, len(i) - 1)]
        s.T = [F(-z) for z in (np.einsum("nij,nj->ni", Mq, a) + Gq - Gq[0], v * BL, FC * np.tanh(v / .02))]
        X = np.floor(p + .5); s.Y = F(enc + X - lui(p, 3)); P1, L1 = F(p[:, :1])[:, 0], (W1R**2 / (s.s**2 + 2 * Z1R * W1R * s.s + W1R**2) * np.exp(.003 * s.s) if khop1 == "R" else np.exp(-.015 * s.s))      # lệnh khớp 1 tới động cơ
        s.L1 = L1; U = X - p; U[:, 5] = lui(X[:, 5], 16) - p[:, 5]; s.U = F(U); X1 = X[:, :1].copy(); s.V = F(np.gradient(p, axis=0)); s.sn2 = N / 12.
        if xung_bu is not None: s.U = s.U + F(np.asarray(xung_bu, float)); X1 += np.asarray(xung_bu, float)[:, :1]; s.U[:, 5] = F(U[:, 5:])[:, 0]
        s.U[:, 0] = L1 * F(X1)[:, 0] - P1
        cot, ten, tb, sd = [], [], [], []                                                                                  # cột tuyến tính: kiểu 0 cộng thẳng vào encoder, 1 vào động cơ, 2 mô-men, 3 vào mọi động cơ
        def them(kieu, j, z, t, m, d_): cot.append((kieu, j, z)); ten.append(t); tb.append(m); sd.append(d_)
        them(1, 0, -s.V[:, 0] * L1, "tre1", 0., 3.); [them(0, j, -s.V[:, j], f"tre{j + 1}", 0., 3.) for j in range(1, 5)]; them(2, None, s.T[2], "ma_sat_khau", 1., .4)
        for h in (11., 18., 24.): z = z_ma_sat(s.p_le[:, 1], h); them(1, 1, -F(np.r_[z[3:], np.repeat(z[-1], 3)][:, None])[:, 0], f"ma_sat2_{h:.0f}", 11.3 / 3, 6.)
        if ma_sat_khac or (ma_sat_khac is None and khop1 == "R"):
            for j in (0, 2, 3, 4): them(1, j, -(L1 if j == 0 else np.exp(.003 * s.s)) * F(z_ma_sat(s.p_le[:, j], 2.)[:, None])[:, 0], f"ma_sat{j + 1}", 0., 1.5)
        for j, ws, d_ in GON:
            th = 2 * np.pi * (round(q0[j] / DQ[j]) + (X[:, 0] + enc[:, 0] if j == 0 and khop1 == "R" else p[:, j] + (0. if j == 0 or xung_bu is None else np.asarray(xung_bu, float)[:, j]))) / ws; Z = np.column_stack([np.cos(th), np.sin(th)]); Zf = F(Z); [them(1, j, Zf[:, c], f"gon{j + 1}_{ws:.0f}{'cs'[c]}", 0., d_) for c in (0, 1)]
            if j == 3 and ws == 80: Zf = F(np.gradient(Z, axis=0)); [them(1, j, -Zf[:, c], f"gon4_tre{'cs'[c]}", 0., 3 * d_) for c in (0, 1)]          # gợn khớp 4 lớn nên thấy được nó trễ khác động cơ vài ms: hệ số = biên độ × ms trễ
        if xung_bu is not None and np.abs(xung_bu).max() > 0: z = -F(np.gradient(np.asarray(xung_bu, float), axis=0)); z[:, 0] *= 0.; z[:, 5] = 0; them(3, None, z, "tre_bu", 0., 3.)          # xung bù tới động cơ khớp 2-5 trễ thêm bao nhiêu ms
        if xung_bu is None: z = F(bu_lqr(p, q0)); z[:, 0] *= L1; z[:, 5] = 0; them(3, None, z, "lqr", .5, .7)
        s.cot, s.ten, s.tb, s.sd = cot, ten, np.array(tb), np.array(sd); s.lam = 1 / s.sd**2

    def he(s, wn, mass, ks):
        """Đáp ứng tần số (rad): khâu và động cơ theo đầu vào động cơ và theo mô-men trên khâu."""
        S = s.s[:, None]; w = WN0 * wn; Ks = JM * w**2; Mm = JM * S * S + 2 * JM * ZZ * w * S + Ks + KK * ks + CC * S; Kc = KK * ks + CC * S; A = (s.s**2)[:, None, None] * (s.M * mass) + s.G * mass; A[:, I6, I6] += (CC + BL) * S + KK * ks - Kc**2 / Mm
        HlF = np.linalg.inv(A); Hlw = HlF * (Kc * Ks / Mm)[:, None, :]; r = (Kc / Mm)[:, :, None]; Hmw = r * Hlw; Hmw[:, I6, I6] += Ks / Mm; return Hlw, Hmw, HlF, r * HlF

    def dung(s, th, giu=False):
        """Trừ hai lần log hợp lý (đã khử các cột tuyến tính). giu: giữ lại để dựng chuyển động khâu."""
        wn = np.r_[np.exp(th[:5]), 1.]; wn[0] *= 4. if s.khop1 == "R" else 1.; mass, ks = np.exp(th[5]), np.exp(th[6]); sg = np.exp(np.r_[th[7:12], -3.]); Hlw, Hmw, HlF, HmF = s.he(wn, mass, ks); Hw = Hmw * (DQ[None, :] / DQ[:, None]); HF = HmF / DQ[None, :, None]
        can = sg * np.sqrt(s.N * 500 * 2 / (np.pi * PHO) / (1 + (s.f / PHO)**2))[:, None]; U = (Hw * can[:, None, :])[:, :5]; C = U @ U.conj().transpose(0, 2, 1); C[:, I6[:5], I6[:5]] += s.sn2; L = np.linalg.cholesky(C); ld = 2 * np.log(L[:, I6[:5], I6[:5]].real).sum()
        r0 = s.Y - (HF @ (s.T[0] * mass + s.T[1])[:, :, None])[:, :, 0] - (Hw @ s.U[:, :, None])[:, :, 0]; A = np.zeros((len(s.f), 6, len(s.cot)), complex)
        for c, (k, j, z) in enumerate(s.cot):
            if k == 0: A[:, j, c] = z
            elif k == 1: A[:, :, c] = Hw[:, :, j] * z[:, None]
            else: A[:, :, c] = ((HF if k == 2 else Hw) @ z[:, :, None])[:, :, 0]
        W = np.linalg.solve(L, np.concatenate([r0[:, :5, None], A[:, :5]], 2)); r, B = W[:, :, 0].ravel(), W[:, :, 1:].reshape(-1, len(s.cot)); BB = 2 * (B.conj().T @ B).real; BB[np.diag_indices(len(BB))] += s.lam; be = np.linalg.solve(BB, 2 * (B.conj().T @ r).real + s.lam * s.tb); d = r - B @ be
        J = 2 * ld + 2 * (np.abs(d)**2).sum() + (s.lam * (be - s.tb)**2).sum() + np.linalg.slogdet(BB)[1]
        if giu: s.kq = (Hlw, HlF, U, L, r0[:, :5] - A[:, :5] @ be, be, mass, can, BB, wn, ks)
        return J

    tin = 1.                                                                          # trọng số của log so với tiên nghiệm, xem can_bang()

    def muc(s, z): return .5 * s.tin * s.dung(s.TB + s.SD * z) + .5 * (z**2).sum()

    def tim(s, vong=14, z=None):
        """Thông số hợp lý nhất (tựa Newton, đạo hàm số). Trả vec-tơ như TB; s.J là mức hợp lý (càng nhỏ càng khớp)."""
        d = len(s.TB); z = np.zeros(d) if z is None else z.copy(); J = s.muc(z); g = H = None; e = .04
        for s.vong in range(1, vong + 1):
            a = np.array([s.muc(z + e * u) for u in np.eye(d)])
            if H is None: b = np.array([s.muc(z - e * u) for u in np.eye(d)]); g1 = (a - b) / 2 / e; H = np.diag(np.maximum((a + b - 2 * J) / e**2, 1.))
            else:
                g1 = (a - J) / e - .5 * e * np.diag(H); y = g1 - g; sy = y @ buoc
                if sy > 1e-8: Hs = H @ buoc; H = H - np.outer(Hs, Hs) / (buoc @ Hs) + np.outer(y, y) / sy
            g = g1; buoc = -np.linalg.solve(H, g); buoc *= min(1., 1.2 / np.abs(buoc).max()); t = 1.
            while t > .04 and not (Jm := s.muc(z + t * buoc)) < J + 1e-4 * t * (g @ buoc): t *= .35
            if t <= .04: break
            buoc = t * buoc; z = z + buoc; xong = J - Jm < .15; J = Jm
            if xong: break
        s.z, s.J = z, J; return s.TB + s.SD * z

    def can_bang(s, nguong=14.1):
        """Log thật có những thứ mô hình chưa có mà lần nào cũng lặp lại y hệt, nên hợp lý cực đại kéo thông số ra ngoài mọi khoảng hợp lý (khối lượng còn một nửa...). Khi đó hạ trọng số của log
        tới lúc bảy thông số robot vừa về lại trong khoảng tiên nghiệm 95 % (tổng z² = 14,1); khoảng tin cậy nhờ vậy cũng rộng ra tương ứng. Log mô phỏng thì trọng số giữ nguyên 1."""
        r = lambda: float((s.z[:7]**2).sum()); a, b = 0., 0.                          # log10 của trọng số: b còn vượt, a đã đạt
        if r() <= nguong: return s
        for a in (-1., -2., -3.): 
            s.tin = 10**a; s.tim(8, s.z)
            if r() <= nguong: break
            b = a
        for _ in range(3):
            c = (a + b) / 2; s.tin = 10**c; s.tim(6, s.z)
            if r() <= nguong: a = c
            else: b = c
        s.tin = 10**a; s.tim(8, s.z); return s

    def hesse(s, z=None, e=.08):
        """Ma trận Hesse của muc() quanh z: nghịch đảo của nó là hiệp phương sai (gần đúng) của thông số."""
        z = s.z if z is None else z; d = len(z); I = np.eye(d) * e; J = s.muc(z); a = np.array([s.muc(z + u) for u in I]); b = np.array([s.muc(z - u) for u in I]); H = np.diag((a + b - 2 * J) / e**2)
        for i in range(d):
            for j in range(i): H[i, j] = H[j, i] = (s.muc(z + I[i] + I[j]) - a[i] - a[j] + J) / e**2
        w, V = np.linalg.eigh(H); return (V * np.maximum(w, 1.)) @ V.T                              # tiên nghiệm đã góp 1 nên trị riêng thật không nhỏ hơn 1

    def khau(s, th, ngau_nhien=None):
        """Lệch của KHÂU so với đường lệnh p (n×6 rad). ngau_nhien: np.random.Generator thì trả một mẫu hậu nghiệm thay vì trung bình."""
        s.dung(th, True); Hlw, HlF, U, L, r, be, mass, can, BB, _, _ = s.kq; giai = lambda x: np.linalg.solve(L.conj().transpose(0, 2, 1), np.linalg.solve(L, x[:, :, None])); z = 0.
        if ngau_nhien is not None:                                                                    # mẫu hậu nghiệm: rút một bộ (đầu vào, nhiễu) rồi hiệu chỉnh theo số đo
            c = lambda *k: (ngau_nhien.standard_normal(k) + 1j * ngau_nhien.standard_normal(k)) / np.sqrt(2); db = np.linalg.solve(np.linalg.cholesky(BB).T, ngau_nhien.standard_normal(len(be))); z = c(len(s.f), 6); r = r - (U @ z[:, :, None])[:, :, 0] - c(len(s.f), 5) * np.sqrt(s.sn2); be = be + db
        w = ((U.conj().transpose(0, 2, 1) @ giai(r))[:, :, 0] + z) * can + s.U; T = s.T[0] * mass + s.T[1]
        for b, (k, j, c) in zip(be, s.cot):
            if k == 1: w[:, j] += b * c
            elif k == 2: T = T + b * c
            elif k == 3: w = w + b * c
        X = np.zeros((s.nf, 6), complex); X[s.k] = (Hlw @ (w * DQ)[:, :, None] + HlF @ T[:, :, None])[:, :, 0]; return sf.irfft(X, s.N, axis=0)[:s.n]


def chon_khop1(p, goc, enc, but, q0, **kw):
    """Dựng cả hai cách cấu tạo khớp 1, tìm thông số, trả bản hợp log hơn và mức chênh (dương là bản "S" hợp hơn)."""
    L = {k: Log(p, goc, enc, but, q0, khop1=k, **kw) for k in "SR"}
    for x in L.values():                                                                              # dò thô tốc độ khớp 1, 2 trước để khỏi kẹt ở cực trị phụ
        B = [np.r_[a, b, np.zeros(10)] for a in (-1.2, -.3, .6, 1.5) for b in (-1., .6)]; x.tim(4, B[int(np.argmin([x.muc(z) for z in B]))])
    t = min(L, key=lambda k: L[k].J)
    for k, x in L.items():
        if k == t or x.J < L[t].J + 4000: x.tim(z=x.z)                                                # bản kém quá xa sau 4 vòng thì khỏi tìm tiếp; 300 là quá vội: từng nhận nhầm S thành R
    t = min(L, key=lambda k: L[k].J); cl = L["R"].J - L["S"].J; return L[t].can_bang(), cl
