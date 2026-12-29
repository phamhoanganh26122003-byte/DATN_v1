"""BẢN 4.1 (24/12/2026 tối): mô phỏng robot viết thư pháp 6 bậc, chạy đúng mã C trên STM32, trên đúng số liệu tool gửi xuống.

    python mo_phong_v4.py moc              các mốc phải khớp
    python mo_phong_v4.py bang [a15|c62]   bảng mọi chữ có trong ../lich/, 9 cách điều khiển
    python mo_phong_v4.py chuan            tập DÒ và tập KIỂM (lịch c62), mỗi tập 12 robot lệch thông số ngẫu nhiên (vài phút)
    python mo_phong_v4.py gioi_han         kiểm gia tốc, tốc độ của mọi đường lệnh
    python mo_phong_v4.py log              số đo thật của 12 lần chạy chữ "a" và mô hình ma sát khớp 2 thử trên từng lần

Khác bản 4: đường lệnh đã bù ma sát khớp 2 nay nằm trong giới hạn gia tốc (bản 4 lên 28,5 vòng/s², quá 25); thêm kiem_gioi_han();
chữ "a" và "A" là một lịch nên bỏ "a" khỏi tập KIỂM. Tên module giữ nguyên để mã viết cho bản 4 vẫn chạy.

Khác bản 3: quỹ đạo là lịch ĐÃ LỌC và ĐÃ LÀM TRÒN đúng như gửi STM32 (bản 3 lọc sau khi làm tròn nên không thấy rung do tròn nút);
thêm lỗi 25 Hz có thật, ma sát đổi chiều khớp 2, gợn khớp 1, 3, 5, cách "chỉ khử gợn", và cách giữ phần lẻ của xung.

Dùng trong chương trình khác:
    h = nap("A")                         # một chữ: lịch, đường muốn đi, Jacobian
    r = chay(h, "LQR", loi25=True)       # dict chỉ số và chuỗi
    h2 = doi_lenh(h, q_lenh_moi_do)      # thay đường lệnh (độ, cùng các nút 20 ms) rồi làm tròn lại như tool
"""
import ctypes as ct, functools, os, subprocess, sys, tempfile, zlib
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
from pathlib import Path
import numpy as np
from scipy.interpolate import PchipInterpolator, CubicSpline
from scipy.signal import butter, sosfiltfilt

O = Path(__file__).resolve().parent; sys.path.insert(0, str(O))
import noi_tool  # noqa: F401 - cho Python thấy tool
from tich_hop.d_lqr_lqg import lqg_toi_uu as tu, mo_hinh as mh                 # noqa: E402
from tich_hop.d_lqr_lqg.gains import doc_he_so                                 # noqa: E402

GS = doc_he_so(); DQ = np.asarray(GS["DQ_STEP"], float); WN0 = mh.wn_v461.copy()
TRE = np.array(tu.TRE_LENH_MS, int)                                      # trễ lệnh → encoder từng khớp, đo trên robot (ms)
CHE_DO = {"KHONG": 0, "LQR": 1, "LQG": 2, "CHI_GON": 3, "LQG_NHIN_TRUOC": 4}
SOS = butter(4, [5, 40], "bandpass", fs=1000, output="sos"); LOC = lambda x: sosfiltfilt(SOS, x, axis=0)
HOME = np.radians([0, 90, 0, 0, -90, 0]); X0 = np.round(HOME / DQ)
PHA = np.random.default_rng(1).uniform(0, 1, 6); P = lambda a, t=ct.c_double: a.ctypes.data_as(ct.POINTER(t)); I = ct.c_int
CUOI = 600                                                               # ms đứng yên thêm ở cuối
GON = np.zeros((6, 8))                                                   # gợn đo trên robot 24/12 (xung): cột cos, sin của bước sóng 80, 40, 80/3, 20 xung
GON[3, :4] = 3.35 * np.cos(np.radians(132)), 3.35 * np.sin(np.radians(132)), .38, 0
GON[0, 2], GON[2, 0], GON[4, 2], GON[4, 6] = .25, .32, .24, .13          # pha các khớp này chưa rõ
# Ma sát đổi chiều, nhận dạng từ 5 lần KHÔNG bù: động cơ khớp 2 nằm lệch −11,3·z xung, z đi từ −1 tới 1 trong khoảng 16 xung sau khi đổi chiều.
# {khớp: (biên độ xung, hành trình xung, số mũ)}
MA_SAT = {1: (-11.3, 16.0, 0.5)}


def _lib():
    c = O / "mo_phong_v4.c"; ds = (noi_tool.CORE / "Src" / "lqg_rung_khau_v461.c", noi_tool.CORE / "Inc" / "lqg_rung_khau_v461.h", *(x for x in (noi_tool.CORE / "Inc" / n for n in ("lenh17_config.h", "lqg_phan_lech_v461.h", "lqg_phan_lech_he_so.h")) if x.is_file())); moc = max(int(f.stat().st_mtime) for f in (c, *ds))
    so = Path(tempfile.gettempdir()) / f"mp4_{zlib.crc32(str(O).encode())}_{moc}.so"
    if not so.exists():
        tam = so.with_suffix(f".{os.getpid()}"); subprocess.run([os.environ.get("CC", "gcc"), "-O3", "-march=native", "-w", "-shared", "-fPIC", *(f"-I{x.parent}" for x in ds[:2]), str(c), "-o", str(tam), "-lm"], check=True); os.replace(tam, so)
    return ct.CDLL(str(so))


try: LIB = _lib()
except (OSError, subprocess.CalledProcessError): LIB = None      # máy không có gcc: vẫn đọc được log và lịch, chỉ không mô phỏng được


def tron_nut(t, q_do):
    """Làm tròn đường lệnh (độ, tại các nút) thành bảng PVT như tool: vị trí nút tròn xung, vận tốc nút theo 6,25 xung/s."""
    x = np.radians(q_do) / DQ; n = np.floor(x + .5).astype(np.int64); v = CubicSpline(t, x, bc_type="clamped")(t, 1); raw = np.rint(v * .16).astype(np.int64)
    return dict(dt_slots=np.rint(np.diff(t) * 4e5).astype(np.int64), dp=np.diff(n, axis=0), v0_raw=raw[:-1], v1_raw=raw[1:])


def _phat(d, x):
    """Vị trí (xung kể từ nút đầu), vận tốc, gia tốc tại các thời điểm x (s), đúng đa thức bậc 3 STM32 phát."""
    dt = d["dt_slots"] / 4e5; T = np.r_[0, np.cumsum(dt)]; i = np.clip(np.searchsorted(T, x + 1e-9, "right") - 1, 0, len(dt) - 1); h = dt[i][:, None]; s = np.clip(((x - T[i]) / dt[i])[:, None], 0, 1)
    Q = np.vstack([np.zeros(6), np.cumsum(d["dp"], 0)]).astype(float); p0, p1 = Q[i], Q[i + 1]; v0, v1 = d["v0_raw"][i] / .16, d["v1_raw"][i] / .16
    p = p0 * (2 * s**3 - 3 * s**2 + 1) + h * v0 * (s**3 - 2 * s**2 + s) + p1 * (-2 * s**3 + 3 * s**2) + h * v1 * (s**3 - s**2)
    v = (p0 * (6 * s**2 - 6 * s) + p1 * (-6 * s**2 + 6 * s)) / h + v0 * (3 * s**2 - 4 * s + 1) + v1 * (3 * s**2 - 2 * s)
    a = ((p0 * (12 * s - 6) + p1 * (-12 * s + 6)) / h + v0 * (6 * s - 4) + v1 * (6 * s - 2)) / h
    ngoai = x >= T[-1]; v[ngoai] = 0; a[ngoai] = 0; return p, v, a


def _dung(h):
    """Tính phần phụ thuộc đường lệnh: đường phát, đường không tròn, tải động lực học."""
    x = h["x"]; T = h["t"][-1]; h["p"], h["v"], h["a"] = _phat(h["pvt"], x)
    s = CubicSpline(h["t"], np.radians(h["q_lenh_do"]) / DQ, bc_type="clamped"); xc = np.minimum(x, T); q0 = np.radians(h["q_lenh_do"][0]) / DQ
    h["p_le"] = s(xc) - np.floor(q0 + .5); h["v_le"], h["a_le"] = s(xc, 1) * (x < T)[:, None], s(xc, 2) * (x < T)[:, None]
    q = (h["p_le"] + np.floor(q0 + .5)) * DQ; ii = np.arange(0, len(x), 20); mg = [mh.mg_v461(q[k]) for k in ii]; k = np.arange(len(x)); G = np.array([m[1] for m in mg])
    g = np.column_stack([np.interp(k, ii, G[:, j]) for j in range(6)]); M = np.array([m[0] for m in mg])[np.minimum((k + 10) // 20, len(ii) - 1)]
    h["qt"] = np.einsum("nij,nj->ni", M, h["a_le"] * DQ) + (g - g[0]); vr = h["v_le"] * DQ; h["nhot"] = vr * mh.bl_v461; h["kho"] = mh.friction_v461 * np.tanh(vr / .02); h["q0"] = np.floor(q0 + .5) * DQ
    h["id"] = object(); return h


@functools.lru_cache(80)
def _nap(c, lich):
    d = dict(np.load(O.parent / "lich" / lich / f"{c}.npz")); T = d["t"][-1]; n = int(round(T * 1000)) + CUOI
    h = dict(ten=c, lich=lich, t=d["t"], x=np.arange(n) * 1e-3, q_lenh_do=d["q_lenh_do"], q_muon_do=d["q_muon_do"], pvt={k: d[k] for k in ("dt_slots", "dp", "v0_raw", "v1_raw")}, het=int(T * 1000) - 1)
    muon = PchipInterpolator(d["t"], np.radians(d["q_muon_do"]), axis=0)(np.clip(h["x"] - .003, 0, T))        # cả tay tới sau lệnh 3 ms
    h["q_muon"] = muon; h["but"] = np.interp(h["x"] - .003, d["t"], d["but_xuong"].astype(float)) > .5; J = np.empty((n, 3, 6))
    for j in range(6):
        w = np.zeros(6); w[j] = 1e-5; J[:, :, j] = (mh.tcp_batch_v461(muon + w) - mh.tcp_batch_v461(muon - w)) / 2e-5 * 1e6     # µm/rad
    h["J"] = J; h["dau_but_muon_mm"] = mh.tcp_batch_v461(muon) * 1e3; return _dung(h)


def nap(c, lich="a15"):
    return dict(_nap("A" if c == "a" else c, lich))                      # robot đã chạy chữ "a": cùng lịch với "A"


def doi_lenh(h, q_lenh_do):
    """Cùng chữ, đường lệnh khác (ví dụ đã cộng sẵn phần bù). Đường MUỐN đi giữ nguyên."""
    h = dict(h); h["q_lenh_do"] = np.asarray(q_lenh_do, float); h["pvt"] = tron_nut(h["t"], h["q_lenh_do"]); return _dung(h)


def loi_25hz(h):
    """Các vòng 1 ms đọc trúng lúc bộ phát báo nghỉ: đoạn PVT kết thúc đúng cuối khối DMA 128 slot. Đồng hồ DMA nhanh hơn 0,0728 %."""
    moc = np.cumsum(h["pvt"]["dt_slots"]); khoi = moc[moc % 128 == 0] // 128; return np.isin(np.floor(h["x"] * 1.000728 / .00032).astype(np.int64), khoi).astype(np.int32)


def z_ma_sat(x, hanh_trinh, mu):
    """Trạng thái ma sát −1..1 theo quãng đường x (xung): dz/dx = |1 − sgn·z|^mu / hành trình (mô hình Dahl)."""
    z = np.zeros(len(x)); d = np.diff(x, prepend=x[0]); s = 0.
    for i in range(len(x)):
        c = np.sign(d[i]); u = 1 - c * s; s = max(-1., min(1., s + d[i] / hanh_trinh * abs(u)**mu * np.sign(u))); z[i] = s
    return z


def lech_ma_sat(h, ma_sat=None):
    """Độ lệch động cơ do ma sát (n×6 xung) theo đường MUỐN đi của từng khớp."""
    k = ("ms", str(ma_sat)); ma_sat = MA_SAT if ma_sat is None else ma_sat
    if k not in h:
        o = np.zeros_like(h["p_le"])
        for j, (b, xs, mu) in ma_sat.items(): o[:, j] = b * z_ma_sat(h["p_le"][:, j], xs, mu)
        h[k] = o
    return h[k]


def _he(h, wn, mass, ks, fr, lag):
    mh.wn_v461[:] = WN0 * np.asarray(wn)
    try: A, Bn, Bo, E, _, _ = mh.discrete_v461(h["q_muon"][np.flatnonzero(h["but"])[h["but"].sum() // 2]], .00048, mass, 1e-3, k_scale=ks)
    finally: mh.wn_v461[:] = WN0
    F = -(h["qt"] * mass + h["nhot"] + fr * h["kho"]); F = np.vstack([np.repeat(F[:1], lag, 0), F[:-lag]]) if lag else F
    return np.ascontiguousarray(np.hstack([A, Bn, Bo])), np.ascontiguousarray(F @ E.T)


def chay(h, che_do, *, loi25=False, phan_le=False, gon=GON, ma_sat=None, nhieu=None, wn=1., mass=1., ks=1., fr=1., lag=0, tre=0):
    """Trả dict. Chỉ số chính, đều tính lúc bút trên giấy, µm:
      rung      đầu bút 5–40 Hz so với đường muốn đi (có cả rung do làm tròn)       ← tiêu chí
      rung_enc  5–40 Hz tính từ encoder như đồ thị trong tool (cả quỹ đạo)           ← để so với số đo robot
      lech      sai số đầu bút toàn phần (RMS)
      net       lệch vuông góc với nét trên mặt giấy (RMS)"""
    n = len(h["x"]); Ms, Ef = _he(h, wn, float(mass), float(ks), float(fr), int(lag)); p, v, a = (h["p_le"], h["v_le"], h["a_le"]) if phan_le else (h["p"], h["v"], h["a"])
    te = np.maximum(TRE + np.broadcast_to(tre, 6), 0).astype(np.int32); tt = np.zeros(6, np.int32); tt[[0, 5]] = np.maximum(te[[0, 5]] - 3, 0); te[[0, 5]] = np.minimum(te[[0, 5]], 3)
    lk, ld, en, ur, xb = np.empty((n, 6)), np.empty((n, 6)), np.empty((n, 6)), np.empty((n, 6)), np.empty((n, 6), np.int32); L = loi_25hz(h) if loi25 else np.zeros(n, np.int32)
    c = lambda z: np.ascontiguousarray(z, np.float64); p, v, a, g = c(p), c(v), c(a), c(gon); nh = lech_ma_sat(h, ma_sat).copy(); nh[:-3] = nh[3:]; nh = c(nh if nhieu is None else nh + nhieu)      # tới encoder đúng lúc như robot
    canh = LIB.chay(n, CHE_DO[che_do], int(phan_le), P(Ms), P(Ef), P(p), P(v), P(a), P(L, I), P(te, I), P(tt, I), P(PHA), P(g), P(nh), P(X0.copy()), h["het"], P(lk), P(ld), P(xb, I), P(en), P(ur))
    b = h["but"]; dq_ = h["q0"] + p * DQ + lk - h["q_muon"]; e = np.einsum("nij,nj->ni", h["J"], dq_); r = LOC(e); er = LOC(en * DQ); T = n - CUOI; rm = lambda z: float(np.sqrt((z**2).sum(1).mean()))
    w = np.gradient(h["dau_but_muon_mm"][:, :2], axis=0); w /= np.maximum(np.linalg.norm(w, axis=1), 1e-9)[:, None]; net = e[:, 0] * w[:, 1] - e[:, 1] * w[:, 0]
    return dict(rung=rm(r[b]), rung_enc=rm(np.einsum("nij,nj->ni", h["J"], er)[:T]), lech=rm(e[b]), net=float(np.sqrt((net[b]**2).mean())), rung_khop_um=[rm((h["J"][:, :, j] * er[:, j:j + 1])[:T]) for j in range(5)],
                rung_goc_xung=np.sqrt((LOC(en)[:T]**2).mean(0)).tolist(), u_max=np.abs(xb).max(0).tolist(), canh=int(canh), e_um=e, dq=dq_, enc=en, xung_bu=xb, u=ur)


def bu_vao_quy_dao(h, fc=8.0, som_ms=None, bu_ma_sat=False):
    """Đường lệnh mới = đường lệnh + phần bù LQR tính trước (chạy mã C chế độ LQR, không lỗi), lọc hai chiều fc Hz. Khớp 1 cộng sớm như lệnh của nó.
    bu_ma_sat: trừ thêm độ lệch do ma sát đổi chiều của khớp 2."""
    r = chay(h, "LQR", gon=np.zeros((6, 8)), ma_sat={}); u = r["u"].copy(); u[:, 5] = 0; u = sosfiltfilt(butter(2, fc, "lowpass", fs=1000, output="sos"), u, axis=0) if fc else u; q = h["q_lenh_do"].copy(); som = np.maximum(TRE - 3, 0) if som_ms is None else np.asarray(som_ms)
    for j in range(5): q[:, j] += np.degrees(np.interp(h["t"] + som[j] * 1e-3, h["x"], u[:, j]) * DQ[j])
    if bu_ma_sat:                                                        # tắt dần trong 0,4 s ở hai đầu bài; bản 4 cắt đột ngột ở nút cuối nên khớp 2 vọt lên 28,5 vòng/s²
        T = h["t"][-1]; m = np.clip(np.minimum(h["x"], T - h["x"]) / .4, 0, 1); m = m * m * (3 - 2 * m); q -= np.degrees(np.column_stack([np.interp(h["t"], h["x"], z * m) for z in lech_ma_sat(h).T]) * DQ)
    q[0], q[-1] = h["q_lenh_do"][0], h["q_lenh_do"][-1]; return doi_lenh(h, q)


GH_GIA_TOC, GH_TOC_DO = np.array([6., 25., 30., 30., 29., 4.]), 7.8     # vòng/s², vòng/s ở động cơ


def kiem_gioi_han(h):
    """Đường lệnh có nằm trong giới hạn an toàn không: gia tốc, tốc độ động cơ lớn nhất từng khớp (tính trên đường chưa làm tròn xung)."""
    s = h["x"] < h["t"][-1]; a, v = np.abs(h["a_le"][s]).max(0) / 4000, np.abs(h["v_le"][s]).max(0) / 4000; return dict(gia_toc=a.round(2).tolist(), toc_do=v.round(2).tolist(), dat=bool((a <= GH_GIA_TOC).all() and (v <= GH_TOC_DO).all()))


CACH = [("KHONG bu", "KHONG", {}, 0), ("LQR nay (co loi 25 Hz)", "LQR", {"loi25": True}, 0), ("LQG nay (co loi 25 Hz)", "LQG", {"loi25": True}, 0), ("LQR sua loi", "LQR", {}, 0), ("LQG sua loi", "LQG", {}, 0),
        ("chi khu gon", "CHI_GON", {}, 0), ("bu trong quy dao + khu gon", "CHI_GON", {}, 1), ("nhu tren + bu ma sat khop 2", "CHI_GON", {}, 2), ("nhu tren + giu phan le", "CHI_GON", {"phan_le": True}, 2)]


DO_CHU = ("A", "B", "E", "M", "O", "S", "V", "Ê", "Đ", "DAU_HUYEN")                    # để dò tham số
KIEM_CHU = ("C", "D", "G", "H", "I", "K", "N", "Q", "U", "X", "Y", "Ơ", "DAU_HOI", "HOA", "PHÚC", "THỌ")       # chỉ để nhận hoặc loại


def robot_ngau_nhien(n, seed):
    """n robot lệch thông số: tốc độ driver, khối lượng, độ cứng, trễ, ma sát, pha và biên độ gợn. Robot 0 đúng mô hình."""
    r = np.random.default_rng(seed); O_ = [{}]
    for _ in range(n - 1):
        g = GON.copy(); p = r.uniform(0, 2 * np.pi, 3); g[3, :2] = r.uniform(2.8, 4.0) * np.array([np.cos(p[0]), np.sin(p[0])]); g[0, 2:4] = r.uniform(.1, .4) * np.array([np.cos(p[1]), np.sin(p[1])]); g[2, :2] = r.uniform(.2, .45) * np.array([np.cos(p[2]), np.sin(p[2])])
        O_.append(dict(wn=tuple(np.exp(r.uniform(np.log(.65), np.log(2.), 6))), mass=float(r.uniform(.8, 1.25)), ks=float(r.uniform(.7, 1.4)), tre=r.integers(-3, 5, 6), fr=float(r.uniform(.3, 1.7)), lag=int(r.integers(0, 4)), gon=g, ma_sat={1: (-float(r.uniform(8, 15)), float(r.uniform(10, 25)), .5)}))
    return O_


def giu_ma_sat(h, *hs, ma_sat=None):
    """Ma sát của robot chỉ phụ thuộc đường muốn đi: dùng chung cho các đường lệnh đã cộng bù."""
    z = lech_ma_sat(h, ma_sat)
    for x in hs: x[("ms", str(ma_sat))] = z


def _mot(v):
    c, lich, ds = v; h = nap(c, lich); H = (h, bu_vao_quy_dao(h), bu_vao_quy_dao(h, bu_ma_sat=True)); K = []
    for kw in ds:
        giu_ma_sat(h, *H, ma_sat=kw.get("ma_sat")); K.append([[r[k] for k in ("rung", "rung_enc", "lech", "net")] for _, m, o, b in CACH for r in [chay(H[b], m, **o, **kw)]])
    return K


def cham(chu, robot, lich="a15"):
    """Mảng [chữ][robot][cách][rung, rung_enc, lech, net]."""
    from multiprocessing import Pool
    with Pool() as p: return np.array(p.map(_mot, [(c, lich, robot) for c in chu], 1))


def bang(chu, lich="a15", **kw):
    return cham(chu, [kw], lich)[:, 0]


def moi_chu(lich="a15"):
    return sorted(f.stem for f in (O.parent / "lich" / lich).glob("*.npz"))


def nhieu_that_chu_a():
    """Phần rung động cơ đo trên robot mà gợn và ma sát chưa giải thích được (n×6 xung), và gợn đúng pha của các lần chạy đó."""
    f = O.parent / "nhieu_do_that_chu_a.npz"
    if not f.is_file(): raise FileNotFoundError(f"{f.name} lấy từ log robot thật nên không kèm trong repo; bảng mô phỏng không cần file này: python cham_sat_log.py")
    d = np.load(f); return dict(nhieu=d["nhieu_xung"].astype(float), gon=d["gon"])


def doc_log(chi=None):
    """12 lần chạy thật chữ "a": {tên: (chế độ, encoder − đường lệnh theo giờ của lịch n×6 xung, xung bù n×6)}. Lịch đúng bằng nap("a")."""
    h = nap("a"); O_ = {}
    for f in sorted((O.parent / "log_robot_that").glob("*.npz")):
        d = np.load(f); m = ("KHONG", "LQR", "", "LQG")[int(d["che_do"])]
        if chi and m != chi: continue
        t = d["t_lich"].astype(float); e = d["encoder_tru_lenh"].astype(float); e -= np.median(e[t < 0], axis=0) if (t < 0).any() else 0
        O_[f.stem] = (m, np.column_stack([np.interp(h["x"], t, z) for z in e.T]), np.column_stack([np.interp(h["x"], t, z) for z in d["xung_bu"].astype(float).T]))
    return O_


def in_bang(A, ten):
    print(ten + ". µm: RUNG đầu bút | rung tính từ encoder | sai số toàn phần | lệch nét")
    for i, (t, *_) in enumerate(CACH): print(f"  {t:30s} {A[:, i, 0].mean():6.1f} {A[:, i, 1].mean():6.1f} {A[:, i, 2].mean():6.0f} {A[:, i, 3].mean():6.0f}")


def in_log():
    h = nap("a"); w = slice(100, 17000); z = LOC(lech_ma_sat(h))[w, 1]; R = {}
    for k, (m, e, u) in doc_log().items():
        y = LOC(e)[w]; r = np.sqrt((np.einsum("nij,nj->ni", h["J"][w], y * DQ)**2).sum(1).mean()); R.setdefault(m, []).append(r)
        print(f"  {k:24s} rung tính từ encoder {r:5.1f} µm | từng khớp {y.std(0)[:5].round(2)} xung | J2 sau khi trừ mô hình ma sát {(y[:, 1] - z).std():.2f}")
    print("  trung bình (µm):", {m: round(float(np.mean(v)), 1) for m, v in R.items()})


if __name__ == "__main__":
    v = sys.argv[1] if len(sys.argv) > 1 else "moc"; lich = sys.argv[2] if len(sys.argv) > 2 else "c62" if v == "chuan" else "a15"
    if v in ("moc", "log") and not any((O.parent / "log_robot_that").glob("*.npz")): sys.exit("Lệnh này cần log robot thật (log_robot_that/*.npz, nhieu_do_that_chu_a.npz), không kèm trong bản tải từ GitHub. Bảng mô phỏng: python mo_phong_v4.py bang")
    if v == "moc":
        print("1) Robot thật, 12 lần chạy chữ a"); in_log(); print("2) Mô phỏng"); in_bang(bang(["a"], "a15", **nhieu_that_chu_a()), "chữ a, có nhiễu đo từ robot"); in_bang(bang(["a"], "a15"), "chữ a, chỉ mô hình")
    elif v == "bang": c = moi_chu(lich); in_bang(bang(c, lich), f"{len(c)} chữ, lịch {lich}, chỉ mô hình")
    elif v == "chuan":
        for t, c, sd in (("DÒ", DO_CHU, 1), ("KIỂM", KIEM_CHU, 2)):
            c = [x for x in c if x in moi_chu(lich)]; A = cham(c, robot_ngau_nhien(12, sd), lich); in_bang(A.reshape(-1, *A.shape[2:]), f"tập {t}, lịch {lich}: {len(c)} chữ ({', '.join(c)}) × 12 robot"); print("  robot xấu nhất, RUNG đầu bút:", {x[0]: round(float(q), 1) for x, q in zip(CACH, A[..., 0].mean(0).max(0))})
    elif v == "gioi_han":
        for l in sorted(x.name for x in (O.parent / "lich").iterdir() if x.is_dir()): R = [(c, kiem_gioi_han(f(nap(c, l)))) for c in moi_chu(l) for f in (lambda h: h, bu_vao_quy_dao, lambda h: bu_vao_quy_dao(h, bu_ma_sat=True))]; print(l, "mọi đường lệnh trong giới hạn:", all(r["dat"] for _, r in R), "| gia tốc lớn nhất", np.max([r["gia_toc"] for _, r in R], 0))
    elif v == "log": in_log()
    else: print(__doc__)
