"""Mô phỏng như mo_phong_v4 nhưng SỬA BA CHỖ trái với log robot thật hoặc với cơ học. mo_phong_v4 và bộ chấm giữ nguyên; bản này để dự đoán robot thật và để kiểm lại các kết luận.

  1. Khớp 1. mo_phong_v4: trễ thuần 15 ms rồi vòng kín mềm, gợn 0,25 xung trước vòng kín. Log thật: driver lọc lệnh bậc hai 80 rad/s, động cơ cứng, gợn nằm trên góc động cơ: 0,60 xung chu kỳ 40 và 0,23 xung chu kỳ 20.
  2. Quán tính do tròn nút. mo_phong_v4 tính tải theo đường CHƯA tròn (a_le) trong khi đường phát là đường ĐÃ tròn (p). Ở đây tải tính theo gia tốc của chính đường phát.
  3. Trễ (ĐO THẬT, 12 log, sau khi sửa đồng hồ log trôi 0,73 ms/s và giờ của xung bù trong khung 0x97): đường lệnh tới encoder khớp 2..5 sau 0,66; 2,0; 1,55; 0,47 ms; gợn khớp 4 sau 2,4 ms; xung bù của STM32 sau 2-3 ms, tức cùng lúc với gợn.
  4. Ma sát đổi chiều ở cả 5 khớp và đảo dấu theo đường ĐÃ bù; gợn khớp 3, 4, 5 theo số đo; độ cứng khâu 0,65 lần (nhận dạng từ encoder và tiên nghiệm).
  Kiểm: do_tre() đo cùng một cách trên log thật và trên mô phỏng này:  python mo_phong_sat_log.py tre
Vẫn là GIẢ ĐỊNH: độ cứng, khối lượng, tốc độ driver khớp 3-5 và mọi khoảng dao động. Cần gcc.
    from mo_phong_sat_log import M          # dùng y như mo_phong_v4"""
import ctypes as ct, importlib.util, os, subprocess, sys, tempfile, zlib
from pathlib import Path
import numpy as np
from scipy.signal import bilinear, lfilter
O = Path(__file__).resolve().parent; sys.path.insert(0, str(O))
import noi_tool  # noqa: F401 - cho Python thấy tool
from tich_hop.b_lap_lich.lq_nhin_truoc import ND, z_ma_sat
TRE_BU = (0., 0., 0., 0., 0.)          # ms xung bù ra khỏi STM32 chậm hơn xung đường lệnh. ĐO THẬT (7 log LQR, LQG, giờ đã sửa bằng gio_xung_bu): không thấy chậm hơn (tới encoder sau 2-3 ms, bằng gợn và đường lệnh)

s_ = importlib.util.spec_from_file_location("_mp_sat_log", O / "mo_phong_v4.py"); M = importlib.util.module_from_spec(s_); sys.modules["_mp_sat_log"] = M; s_.loader.exec_module(M)


def _lib():
    """Sửa mo_phong_v4.c trong bộ nhớ rồi biên dịch. Vòng k của STM32 đọc encoder và phát xung ở giờ k; tay tới sau lệnh 3 ms nên cả phần cơ (tải, khâu, động cơ 2-6) ở vòng k ứng với điểm k - 3 của đường."""
    c = (O / "mo_phong_v4.c").read_text(encoding="utf-8")
    def thay(a, b):
        nonlocal c
        assert c.count(a) == 1, "mo_phong_v4.c đã đổi, phải sửa lại chỗ thay"; c = c.replace(a, b)
    thay("UH[k%64][j]=c;in[j]=c;", "UH[k%64][j]=X[j]-pk; UI[k%64][j]=X[j]*0.+(che_do?(phan_le?tron(pk+bu_le[j])-X[j]:inj[j]):0); in[j]=c;"); thay("UH[64][6];", "UH[64][6],UI[64][6];"); thay("memset(UH,0,sizeof UH);", "memset(UH,0,sizeof UH); memset(UI,0,sizeof UI);")
    thay("   if(tre_thuan[j]>0){int q=k-tre_thuan[j];in[j]=(q>=0?UH[q%64][j]+p[6*q+j]:0.)-pk;}\n   double th=6.283185307179586*(x0[j]+pk)/80.,g=0;", """   const int k3=k>=3?k-3:0; const double p3=p[6*k3+j];
   static const double tre_log[6]={0,%s,0}, tre_bu[6]={%s,0};
   #define LAY(B,t) ((t)<=0?B[0][j]:(1-((t)-(int)(t)))*B[(int)(t)%%64][j]+((t)-(int)(t))*B[((int)(t)+((t)>(int)(t)))%%64][j])
   const double tb=k-tre_bu[j]>0?k-tre_bu[j]:0., ui=LAY(UI,tb); double vt=(j&&j<5?p[6*(k+2<n?k+2:n-1)+j]:pk)+ui;
   if(j){double q=k-3-tre_thuan[j]-tre_log[j]; if(q<0)q=0; const int q0_=(int)q,q1_=q0_+(q>q0_); const double w_=q-q0_; in[j]=LAY(UH,q)+ui+(1-w_)*p[6*q0_+j]+w_*p[6*q1_+j]-p3;}
   else{ static double f0,f1; if(k==0){f0=p[0];f1=0;} const double w=80.,z=.75,h=1e-4,uu=X[0]+ui; for(int i=0;i<10;i++){double g_=w*w*(uu-f0)-2*z*w*f1; f1+=h*g_; f0+=h*f1;} vt=f0; in[0]=f0-p3; }
   double th=6.283185307179586*(x0[j]+vt)/80.,g=0;""" % (",".join(map(str, ND["tre"][1:5])), ",".join(str(x) for x in TRE_BU)))
    thay("nhieu?nhieu[6*k+j]:0.", "nhieu?nhieu[6*k3+j]:0."); thay("lech_khau[6*k+j]=x[6+j];lech_dc[6*k+j]=x[j];", "if(k>=3){lech_khau[6*(k-3)+j]=x[6+j];lech_dc[6*(k-3)+j]=x[j];} if(k==n-1)for(int i=n-3;i<n;i++){lech_khau[6*i+j]=x[6+j];lech_dc[6*i+j]=x[j];}")
    thay("double z=Ef[24*k+r];", "double z=Ef[24*(k>=3?k-3:0)+r];")
    ds = (noi_tool.CORE / "Src" / "lqg_rung_khau_v461.c", *(x for x in (noi_tool.CORE / "Inc" / n for n in ("lqg_rung_khau_v461.h", "lenh17_config.h", "lqg_phan_lech_v461.h", "lqg_phan_lech_he_so.h")) if x.is_file())); m = ds[0];      # đổi file nào trong số này thì biên dịch lại
    moc = max(int(f.stat().st_mtime) for f in (O / "mo_phong_v4.c", Path(__file__), *ds)); d = Path(tempfile.gettempdir()); so = d / f"mpsl_{zlib.crc32(str(m.resolve()).encode())}_{moc}.so"
    if not so.exists():
        f = d / f"mpsl_{os.getpid()}.c"; f.write_text(c, encoding="utf-8"); tam = so.with_suffix(f".{os.getpid()}"); subprocess.run([os.environ.get("CC", "gcc"), "-O3", "-march=native", "-w", "-shared", "-fPIC", *(f"-I{x.parent}" for x in ds[:2]), str(f), "-o", str(tam), "-lm"], check=True); os.replace(tam, so); f.unlink()
    return ct.CDLL(str(so))


M.LIB = _lib(); _dung0 = M._dung
MA_SAT = {j: (-b, xs, .5) for j, (b, xs) in ND["ma_sat"].items()}; M.GON = np.zeros((6, 8))
for j_, c_, a_, b_ in ((0, 0, -.08, .01), (0, 2, .461, .389), (0, 6, -.166, -.154), (2, 0, -.291, -.351), (3, 0, -2.931, -2.348), (3, 2, .605, -.138), (3, 6, -.024, -.271), (4, 2, .275, .149), (4, 6, -.295, -.117)): M.GON[j_, c_:c_ + 2] = a_, b_
# ^ ĐO THẬT, trung bình 9 log từ 13 giờ 24/12, các lần lệch nhau dưới 0,1 xung; cột: bước sóng 80, 40, 80/3, 20 xung. Phiên trước đó lệch pha đúng như gốc động cơ dời 19 xung (khớp 4), 4 xung (khớp 5), nên đây là gợn thật.
M.chay.__kwdefaults__["ks"] = ND["ks"]; M.chay.__kwdefaults__["gon"] = M.GON; M.chay.__kwdefaults__["ma_sat"] = MA_SAT; M.chay.__kwdefaults__["wn"] = tuple(ND["wn"]); M.MA_SAT = MA_SAT


def _driver1(x):
    """Khớp 1 đi theo x thế nào sau bộ lọc lệnh của driver, tính theo giờ của tay (sớm hơn 3 ms)."""
    d = 1e-3; w, z = 80., .75; b, a = bilinear([w * w], [1, 2 * z * w, w * w], 1 / d); y = lfilter(b, a, x - x[0]) + x[0]; return np.r_[y[3:], np.repeat(y[-1:], 3)]


def _dung(h):
    """Như mo_phong_v4, thêm lực quán tính do phần tròn xung của đường phát. Khớp 1: động cơ chỉ đi theo phần đã qua bộ lọc của driver, nên phần chưa lọc phải triệt tiêu đúng với phản lực trong mô hình khâu (tư thế giữa bài).
    Bỏ ma sát đã nhớ của đường trước: đường đổi thì chỗ đảo chiều cũng đổi."""
    h = _dung0({k: v for k, v in h.items() if not (isinstance(k, tuple) and k[0] == "ms")}); i = np.arange(0, len(h["x"]), 20); Mq = M.mh; q = (h["p_le"] + np.floor(np.radians(h["q_lenh_do"][0]) / M.DQ + .5)) * M.DQ; x = h["x"] + 5e-4; T = h["t"][-1]      # gia tốc đường phát nhảy ở mỗi nút: lấy giữa từng ms cho đúng với lực liên tục
    da = (M._phat(h["pvt"], x)[2] - M.CubicSpline(h["t"], np.radians(h["q_lenh_do"]) / M.DQ, bc_type="clamped")(np.minimum(x, T), 2) * (x < T)[:, None]) * M.DQ
    m = np.array([Mq.mg_v461(q[k])[0] for k in i])[np.minimum((np.arange(len(q)) + 10) // 20, len(i) - 1)]; b = np.flatnonzero(h["but"]) if "but" in h else np.arange(len(q)); md = Mq.mg_v461(h["q_muon"][b[len(b) // 2]])[0]
    h["qt"] = h["qt"] + np.einsum("nij,nj->ni", m[:, :, 1:], da[:, 1:]) + da[:, :1] * md[:, 0] + (m[:, :, 0] - md[:, 0]) * _driver1(da[:, 0])[:, None]; return h


def lech_ma_sat(h, ma_sat=None):
    k = ("ms", str(ma_sat)); ma_sat = MA_SAT if ma_sat is None else ma_sat
    if k not in h: h[k] = np.column_stack([ma_sat[j][0] * z_ma_sat(h["p_le"][:, j], ma_sat[j][1]) if j in ma_sat else np.zeros(len(h["p_le"])) for j in range(6)])
    return h[k]


def robot_ngau_nhien(n, seed):
    """Robot 0 đúng số đo từ log; các robot khác lệch quanh đó (khoảng: giả định, như _robot trong lq_nhin_truoc)."""
    r = np.random.default_rng(seed); o = [{}]
    for _ in range(n - 1):
        g = M.GON.copy(); p = r.uniform(0, 2 * np.pi, 3); c = lambda a, b, f: r.uniform(a, b) * np.array([np.cos(f), np.sin(f)]); g[3, :2], g[0, 2:4], g[2, :2] = c(3.2, 4.3, p[0]), c(.5, .75, p[1]), c(.3, .6, p[2])
        o.append(dict(wn=tuple(np.asarray(ND["wn"]) * np.r_[r.uniform(.75, 1.5), r.uniform(.85, 1.2), np.exp(r.uniform(np.log(.75), np.log(1.4), 4))]), mass=float(r.uniform(.8, 1.25)), ks=float(ND["ks"] * r.uniform(.8, 1.3)), fr=float(r.uniform(.3, 1.7)), lag=int(r.integers(0, 4)), gon=g, ma_sat={j: (b * float(r.uniform(.9, 1.1)), xs, mu) for j, (b, xs, mu) in MA_SAT.items()}))
    return o


M._dung, M.lech_ma_sat, M.robot_ngau_nhien, M.giu_ma_sat = _dung, lech_ma_sat, robot_ngau_nhien, lambda h, *hs, ma_sat=None: None; M._nap.cache_clear()          # ma sát theo đường ĐÃ bù, vì động cơ đi theo đường đó


def gon_that():
    """ĐO THẬT: biên độ, pha của gợn khớp 1 (40 xung) theo tốc độ, trong 12 log chữ "a"."""
    from scipy.signal import butter, sosfiltfilt
    S = butter(3, [4, 60], "bandpass", fs=1000, output="sos"); h = M.nap("a"); n = len(h["x"]); i = np.arange(n); p = h["p"][:, 0]
    for t in ("KHONG", "LQR", "LQG"):
        E = [sosfiltfilt(S, e[:, 0]) for _, e, _ in M.doc_log(t).values()]; o = []
        for d in range(0, 31, 3):
            x = M.X0[0] + np.interp(i - d, i, p); B = sosfiltfilt(S, np.column_stack([np.cos(2 * np.pi * x / 40), np.sin(2 * np.pi * x / 40)]), axis=0)[300:17000]; o.append((d, round(100 * float(np.mean([1 - np.linalg.lstsq(B, e[300:17000], rcond=None)[1][0] / (e[300:17000]**2).sum() for e in E])), 1)))
        print(t, len(E), "lần; % phương sai khớp 1 giải thích được khi lùi vị trí lệnh d ms:", o); x = M.X0[0] + np.interp(i - 18, i, p); v = np.gradient(np.interp(i - 18, i, p)) * 1000
        print("   biên độ (xung) theo tốc độ:", [(f"{a / 40:.0f}-{b / 40:.0f} Hz", round(float(np.mean([abs(2 * np.mean(e[w] * np.exp(-2j * np.pi * x[w] / 40))) for e in E])), 2)) for a, b in ((150, 250), (250, 350), (350, 450), (450, 600), (600, 900), (900, 1500)) for w in [(np.abs(v) > a) & (np.abs(v) <= b) & (v > 0) & (i > 300) & (i < 17000)]])


def do_tre():
    """Trễ (ms) của đường lệnh, gợn và xung bù tới encoder, khớp 2..5: log thật (ĐO THẬT) và mô phỏng này, cùng một phép đo."""
    from scipy.signal import butter, sosfiltfilt
    from so_sanh_lan_chay import doc
    S = butter(3, [1.5, 60], "bandpass", fs=1000, output="sos"); f = lambda x: sosfiltfilt(S, x, axis=0)[300:17000]; WS = {1: (80, 40), 2: (80, 40), 3: (80, 40), 4: (40, 20)}; h = M.nap("a"); n = len(h["x"]); i = np.arange(n); lui = lambda x, d: np.interp(i - d, i, x)
    that = {p.stem[9:]: doc(p) for p in sorted((O.parent / "log_robot_that").glob("*.npz"))}; mp = {c: M.chay(h, c) for c in ("KHONG", "LQR", "LQG")}
    for ten, e, cu in (("log thật", that["141019_KHONG"]["enc"], [(that[k]["enc"], that[k]["xung_bu"]) for k in ("141111_LQR", "141133_LQG", "141746_LQG")]), ("mô phỏng", mp["KHONG"]["enc"], [(mp[c]["enc"], mp[c]["xung_bu"].astype(float)) for c in ("LQR", "LQG")])):
        for j in (1, 2, 3, 4):
            p = h["p"][:, j]; v = np.gradient(p); y = f(e[:, j]); goc = np.column_stack([v, np.gradient(v), np.sign(np.round(lui(v, 3), 3))])
            rip = lambda d, u=None: np.column_stack([g(2 * np.pi * (M.X0[j] + lui(p, d) + (0 if u is None else lui(u, d))) / w) for w in WS[j] for g in (np.cos, np.sin)])
            o = []
            for d in range(-3, 12): A = f(np.column_stack([goc, rip(d)])); c = np.linalg.lstsq(A, y, rcond=None)[0]; o.append(((y - A @ c).std(), d, c))
            du, d, c = min(o, key=lambda z: z[0]); s = f"{ten:9s} khớp {j + 1}: đường lệnh {-c[0]:.1f} | gợn {d} (biên độ {np.hypot(*c[3:5]):.2f} xung) | phần dư {du:.2f} xung"
            if j in (2, 3):
                q = []
                for e1, u1 in cu: Y = f(e1[:, j] - rip(d, u1[:, j]) @ c[3:] - e[:, j] + rip(d) @ c[3:]); q.append(min(((Y - U * ((U @ Y) / (U @ U))).std(), z) for z in range(20) for U in [f(lui(u1[:, j], z))])[1])
                s += f" | xung bù {q}"
            print(s)


if __name__ == "__main__":
    if "tre" in sys.argv: do_tre()
    elif "gon" in sys.argv: gon_that()
    else: print(__doc__)
