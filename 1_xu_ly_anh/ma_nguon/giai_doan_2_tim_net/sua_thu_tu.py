"""CỬA SỔ SỬA THỨ TỰ NÉT. Mở một thư mục chữ, xem các nét kèm số thứ tự và mũi tên, sửa bằng chuột rồi lưu.

    Mở bằng:  CHAY.cmd rồi gõ  sua K

ĐỌC   04_muc.png, 04_tim_net.csv; 06_thu_tu_mau.json hoặc 06_thu_tu_net.json nếu đã có; không có thì tự tìm từ 05_but_tren_giay.csv
GHI   06_thu_tu_net.json (kèm bề rộng nét) và 06_thu_tu_mau.json, đúng định dạng bước 6 đang dùng; chỉ ghi khi bấm Lưu"""
import json
import os
from pathlib import Path
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import cKDTree
from ma_nguon.giai_doan_2_tim_net.b06_thu_tu_net import keo_ve_tim, khop_be_rong
from ma_nguon.dung_chung.chung import GIAY_MM, PPM, dai, doc_anh, doc_csv, doc_json, giay_sang_anh, lay_mau_deu
from ma_nguon.giai_doan_2_tim_net.tim_thu_tu import DoThi, tim_thu_tu

BUOC = .5                                                        # mm giữa hai điểm của nét đã lưu


def ghi_cung_luc(tep):
    """Ghi vài file chữ sao cho hoặc được hết, hoặc các file cũ còn nguyên. tep: {đường dẫn: nội dung}. Ghi ra file tạm trước rồi mới đổi tên, nên mất điện hay đầy ổ giữa chừng không làm hỏng bản đang có."""
    tam, cu = {p: p.with_name(p.name + ".tam") for p in tep}, {p: p.read_bytes() if p.is_file() else None for p in tep}; xong = []
    try:
        for p, chu in tep.items(): tam[p].write_text(chu, "utf-8")
        for p in tep: os.replace(tam[p], p); xong.append(p)
    except OSError as e:
        for p in xong: p.write_bytes(cu[p]) if cu[p] is not None else p.unlink(missing_ok=True)
        for p in tam.values(): p.unlink(missing_ok=True)
        raise ValueError(f"Không ghi được vào thư mục {next(iter(tep)).parent.name} ({e.strerror or e}). File cũ còn nguyên, các nét vẫn ở trên màn hình. Hãy đóng chương trình đang mở file đó, hoặc kiểm tra ổ đĩa còn chỗ và cho phép ghi, rồi bấm LƯU lại.") from e


class Bai:
    """Các nét của một chữ và các phép sửa. Không dính tới cửa sổ nên kiểm được riêng. Mọi phép sửa đều hoàn tác được."""
    def __init__(s, d):
        s.d = Path(d); thieu = [f for f in ("04_muc.png", "04_tim_net.csv") if not (s.d / f).is_file()]
        con = sorted(x.parent.name for x in s.d.glob("*/04_muc.png")) if thieu and s.d.is_dir() else []
        if thieu: raise ValueError(f"Thư mục {s.d.name} thiếu {', '.join(thieu)}. " + (f"Trong đó có các chữ {', '.join(con[:8])}{'…' if len(con) > 8 else ''}: hãy mở vào thư mục của một chữ." if con else "Hãy chọn đúng thư mục của một chữ."))
        s.muc = doc_anh(s.d / "04_muc.png"); T = doc_csv(s.d / "04_tim_net.csv")
        if not {"x_mm", "y_mm"} <= set(T) or len(T["x_mm"]) < 2: raise ValueError(f"File 04_tim_net.csv của {s.d.name} không có đường tim nét. Hãy chạy lại bước 4 cho chữ này.")
        s.tim = np.column_stack([T["x_mm"], T["y_mm"]]); s.g = DoThi(s.tim, s.muc, 10.); s.cay = cKDTree(s.g.N); s.lui, s.toi = [], []; s.net, s.nguon, s.ghi_chu = [], "", ""
        for f, ten in (("06_thu_tu_mau.json", "bản đã đối chiếu"), ("06_thu_tu_net.json", "kết quả bước 6")):
            if not (s.d / f).is_file(): continue
            try: s.net = [np.asarray(x, float)[:, :2] for x in doc_json(s.d / f)["net"] if len(x) > 1]; s.nguon = ten
            except (ValueError, KeyError, TypeError, IndexError): s.ghi_chu = f"File {f} bị hỏng nên không dùng được."; continue                       # vẫn mở được chữ, dùng bản còn lại hoặc tự tìm
            if s.net and all(np.isfinite(x).all() for x in s.net): break
            s.net, s.nguon = [], ""
        s.da_luu = s._dang()

    # ---- hoàn tác ----
    def _dang(s): return tuple(x.tobytes() for x in s.net)
    def _nho(s): s.lui.append([x.copy() for x in s.net]); s.toi.clear(); del s.lui[:-200]
    def hoan_tac(s):
        if s.lui: s.toi.append(s.net); s.net = s.lui.pop(); return True
        return False
    def lam_lai(s):
        if s.toi: s.lui.append(s.net); s.net = s.toi.pop(); return True
        return False
    @property
    def chua_luu(s): return s._dang() != s.da_luu

    # ---- tìm chỗ bấm ----
    def cho_bam(s, p, uu_tien=None, xa=8.):
        """Nét gần điểm p (mm) nhất: (nét, chỉ số điểm trên nét, khoảng cách). uu_tien: nét đang chọn được ưu tiên khi các nét chồng nhau. Không có nét nào trong tầm thì None."""
        p = np.asarray(p, float); o = []
        for i, x in enumerate(s.net): d = np.linalg.norm(x - p, axis=1); k = int(d.argmin()); o.append((d[k] - (2. if i == uu_tien else 0.), i, k, float(d[k])))
        o = min(o, default=None); return (o[1], o[2], o[3]) if o and o[3] <= xa else None

    def cac_lan_qua(s, i, p, xa=4.):
        """Các chỉ số trên nét i đi qua sát điểm p: nét đi rồi về trên cùng một đoạn thì có nhiều lần."""
        d = np.linalg.norm(s.net[i] - np.asarray(p, float), axis=1); t = min(d.min() + 2., xa); o = []
        for a in np.split(np.flatnonzero(d <= max(t, d.min())), np.flatnonzero(np.diff(np.flatnonzero(d <= max(t, d.min()))) > 10 / BUOC) + 1): o.append(int(a[d[a].argmin()]))
        return o

    # ---- các phép sửa ----
    def dao_chieu(s, i): s._nho(); s.net[i] = s.net[i][::-1].copy()
    def xoa(s, i): s._nho(); del s.net[i]
    def doi_cho(s, i, j):
        """Đưa nét i tới vị trí thứ j."""
        j = min(max(j, 0), len(s.net) - 1)
        if i != j: s._nho(); s.net.insert(j, s.net.pop(i))
    def dat_thu_tu(s, ds):
        """ds: các nét theo thứ tự muốn viết; nét nào không nhắc tới thì giữ thứ tự cũ, xếp sau cùng."""
        ds = list(dict.fromkeys(ds)); moi = ds + [i for i in range(len(s.net)) if i not in ds]
        if moi != list(range(len(s.net))): s._nho(); s.net = [s.net[i] for i in moi]
    def _tuyen(s, diem):
        """Đường đi trên đường tim, qua lần lượt các điểm bấm (mm)."""
        k = [int(s.cay.query(np.asarray(p, float))[1]) for p in diem]; o = [s.g.N[k[0]]]
        for a, b in zip(k[:-1], k[1:]):
            if a != b: o += list(s.g.N[s.g.noi(a, b)][1:]) if np.isfinite(s.g.G[a, b]) else [s.g.N[b]]                                # hai phần mực rời nhau: đi thẳng
        def ngoai(p, n): p = np.asarray(p, float); u = np.rint(giay_sang_anh(p[None])[0]).astype(int); return 1 < np.linalg.norm(p - n) < 8 and 0 <= u[1] < s.muc.shape[0] and 0 <= u[0] < s.muc.shape[1] and s.muc[u[1], u[0]] > 0                      # đường tim không ra tới mép mực: đầu nét lấy đúng chỗ bấm
        return np.array([diem[0]] * int(ngoai(diem[0], o[0])) + o + [diem[-1]] * int(ngoai(diem[-1], o[-1])), float)
    def _ghep(s, *phan):
        """Ghép các đoạn thành một nét, điểm cách đều. Chỉ làm mượt đoạn mới vẽ (mảng từ _tuyen) và 5 mm quanh chỗ nối; phần nét cũ giữ nguyên từng điểm."""
        o, moc = np.zeros((0, 2)), []
        for P, moi in phan:
            P = np.asarray(P, float)
            if not len(P): continue
            if moi and len(P) > 2: P = lay_mau_deu(P, BUOC)[1]; k = np.minimum(np.arange(len(P)), np.arange(len(P))[::-1])[:, None] / 6; P = P + (gaussian_filter1d(P, 4, axis=0, mode="nearest") - P) * np.minimum(k, 1)
            if len(o): moc.append(len(o))
            o = np.vstack([o, P])
        giu = np.r_[True, np.linalg.norm(np.diff(o, axis=0), axis=1) > 1e-6]; l = dai(o); w = np.max([np.clip(1 - np.abs(l - l[j]) / 5, 0, 1) for j in moc], axis=0) if moc else np.zeros(len(o)); w = w[giu]; o = o[giu]
        if moc:                                                                               # chỗ nối: lấp cho đều điểm rồi làm mượt
            t = dai(o); r = [0.]
            for a, b in zip(t[:-1], t[1:]): r += list(np.linspace(a, b, int(np.ceil((b - a) / (1.6 * BUOC))) + 1)[1:])
            r = np.array(r); w = np.interp(r, t, w); o = np.column_stack([np.interp(r, t, o[:, k]) for k in (0, 1)]); w[[0, -1]] = 0; o = o + (gaussian_filter1d(o, 5, axis=0, mode="nearest") - o) * w[:, None]
        return o
    def noi(s, i, j):
        """Viết xong nét i thì không nhấc bút, đi luôn sang nét j."""
        if i == j: raise ValueError("Phải chọn hai nét khác nhau.")
        A, B = s.net[i], s.net[j]; giua = s._tuyen([A[-1], B[0]]) if np.linalg.norm(A[-1] - B[0]) > 2 else []; s._nho(); s.net[i] = s._ghep((A, 0), (giua, 1), (B, 0)); del s.net[j]; return i - (j < i)
    def cat(s, i, k):
        if not 4 <= k <= len(s.net[i]) - 5: raise ValueError("Chỗ cắt sát đầu nét quá. Hãy bấm vào giữa nét.")
        s._nho(); s.net[i:i + 1] = [s.net[i][:k + 1].copy(), s.net[i][k:].copy()]
    def ve_moi(s, diem):
        P = s._tuyen(diem)
        if len(P) < 2 or dai(P)[-1] < 2: P = np.asarray(diem, float).reshape(-1, 2)                                                       # dấu chấm: đường tim chỉ vài điểm, lấy đúng các chỗ bấm
        if len(P) < 2 or dai(P)[-1] < 1: raise ValueError("Nét mới ngắn quá. Hãy bấm ít nhất hai điểm cách xa nhau; dấu chấm thì bấm hai điểm trong chấm mực, theo chiều đặt bút.")
        s._nho(); s.net.append(s._ghep((P, 1))); return len(s.net) - 1
    def ve_lai(s, i, diem, k_dau=None, k_cuoi=None):
        """Thay đoạn của nét i giữa điểm bấm đầu và điểm bấm cuối bằng đường đi trên đường tim qua các điểm bấm. Điểm đầu (cuối) không nằm trên nét thì đó là đầu (cuối) mới của nét."""
        if len(diem) < 2: raise ValueError("Cần ít nhất hai điểm: chỗ bắt đầu và chỗ kết thúc.")
        x = s.net[i]; gan = lambda p: (lambda d: (int(d.argmin()), float(d.min())))(np.linalg.norm(x - np.asarray(p, float), axis=1)); (a, da), (b, db) = gan(diem[0]), gan(diem[-1]); a = a if k_dau is None else k_dau; b = b if k_cuoi is None else k_cuoi; tren = da <= 6. and not (a <= 2 and da > 1.5), db <= 6. and not (b >= len(x) - 3 and db > 1.5)          # bấm quá đầu nét một chút cũng là muốn kéo dài
        if not any(tren): raise ValueError("Điểm đầu hoặc điểm cuối phải nằm trên nét đang sửa.")
        T = s._tuyen(diem)
        if all(tren) and b < a: a, b, T = b, a, T[::-1]
        s._nho(); s.net[i] = s._ghep((x[:a + 1] if tren[0] else [], 0), (T, 1), (x[b:] if tren[1] else [], 0))
    def tu_tim(s):
        """Tìm lại thứ tự từ chuyển động của bút. Trả các lý do không chắc, rỗng là chắc."""
        f = s.d / "05_but_tren_giay.csv"
        if not f.is_file(): raise ValueError("Chữ này không có 05_but_tren_giay.csv nên không tự tìm được. Hãy dùng Vẽ nét mới.")
        ct = {}; net, _ = tim_thu_tu(s.tim, doc_csv(f), s.muc, chi_tiet=ct)
        if not net: raise ValueError("Không tìm được nét nào từ chuyển động của bút.")
        s._nho(); s.net = net; s.nguon = "tự tìm từ chuyển động của bút"; return ct["ly_do"]

    def luu(s):
        """Ghi hai file đúng định dạng của bước 6."""
        if not s.net: raise ValueError("Chưa có nét nào để lưu.")
        net = khop_be_rong(keo_ve_tim(s.net, s.tim, s.muc), s.muc); nguon = "người sửa tay trên cửa sổ sua_thu_tu.py"
        bc = json.dumps({"don_vi": "mm, hệ giấy", "nguon": nguon, "cot": ["x_mm", "y_mm", "be_rong_mm"], "net": [np.round(np.column_stack([P, 2 * r]), 3).tolist() for P, r in net]}, ensure_ascii=False, indent=1)
        dong = ",\n  ".join("[" + ",".join(f"[{x:.2f},{y:.2f}]" for x, y in P) + "]" for P in s.net)                                     # bản mẫu giữ đúng nét đang hiện; bước 6 tự kéo về tim mực khi dùng
        mau = '{\n "don_vi": "mm, hệ giấy (gốc giữa tờ A4, X phải, Y lên)",\n "nguon": "' + nguon + '",\n "net": [' + dong + "]\n}"; ghi_cung_luc({s.d / "06_thu_tu_net.json": bc, s.d / "06_thu_tu_mau.json": mau}); s.da_luu = s._dang(); s.nguon = "bản đã đối chiếu"


# ---------------------------------------------------------------- cửa sổ
MAU = ("#0072B2", "#D55E00", "#009E73", "#CC79A7", "#8A6D00", "#56B4E9", "#7F3C8D", "#444444")
CONG_CU = (("xem", "Chỉ xem", "Bấm vào một nét để tô đậm nó. Muốn sửa thì chọn việc ở cột trái trước, rồi mới bấm lên hình."),
           ("dao", "Đổi chiều nét", "Bấm vào nét cần đổi chiều."),
           ("thu_tu", "Đánh lại thứ tự", "Bấm lần lượt các nét theo đúng thứ tự viết. Nét cuối cùng bấm xong là tự nhận."),
           ("noi", "Nối hai nét", "Bấm nét viết TRƯỚC, rồi bấm nét viết SAU. Hai nét thành một, không nhấc bút."),
           ("cat", "Cắt một nét", "Bấm vào chỗ cần cắt. Nét tách làm hai, phần trước giữ số cũ."),
           ("ve_lai", "Vẽ lại một đoạn", "Bấm chỗ BẮT ĐẦU trên nét, bấm thêm vài điểm bút phải đi qua, rồi bấm chỗ KẾT THÚC và nhấn Enter."),
           ("ve_moi", "Vẽ nét mới", "Bấm lần lượt các điểm bút đi qua, theo chiều viết, rồi nhấn Enter."),
           ("xoa", "Xoá một nét", "Bấm vào nét cần xoá."))


def lech_phai(P, l=1.4):
    """Dời đường vẽ sang phải theo chiều đi, để hai lượt đi và về trên cùng một đoạn không đè lên nhau."""
    t = np.gradient(P, axis=0) if len(P) > 1 else np.zeros_like(P); t = np.column_stack([np.convolve(np.pad(t[:, k], 6, "edge"), np.ones(13) / 13, "valid") for k in (0, 1)]); t /= np.linalg.norm(t, axis=1)[:, None] + 1e-9; return P + l * np.column_stack([t[:, 1], -t[:, 0]])


class CuaSo:
    def __init__(s, goc, d=None):
        import tkinter as tk
        from tkinter import ttk, filedialog, messagebox, simpledialog
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
        s.tk, s.hop, s.chon_tep, s.hoi = tk, messagebox, filedialog, simpledialog; s.goc = goc; s.bai = None; s.cc = "xem"; s.diem, s.day, s.chon, s.chay_id = [], [], None, None
        goc.title("Sửa thứ tự nét"); goc.geometry("1180x820"); goc.minsize(900, 640); goc.protocol("WM_DELETE_WINDOW", s.dong)
        trai = ttk.Frame(goc, padding=10); trai.pack(side="left", fill="y"); phai = ttk.Frame(goc); phai.pack(side="right", fill="both", expand=True)
        nut = lambda cha, chu, lam, **k: (lambda b: (b.pack(fill="x", pady=2), b)[1])(ttk.Button(cha, text=chu, command=lam, **k))
        nut(trai, "Mở thư mục một chữ…", s.mo); s.b_tu = nut(trai, "Tự tìm lại từ chuyển động bút", s.tu_tim); ttk.Label(trai, text="Chọn việc rồi bấm lên hình:", padding=(0, 10, 0, 2)).pack(anchor="w")
        s.v = tk.StringVar(value=s.cc)
        for ma, chu, _ in CONG_CU: ttk.Radiobutton(trai, text=chu, value=ma, variable=s.v, command=s.doi_viec, style="Toolbutton").pack(fill="x", pady=1)
        ttk.Label(trai, text="Các nét, theo thứ tự viết:", padding=(0, 10, 0, 2)).pack(anchor="w"); s.ds = tk.Listbox(trai, height=8, exportselection=False, font=("Segoe UI", 11)); s.ds.pack(fill="x"); s.ds.bind("<<ListboxSelect>>", s.chon_ds)
        h = ttk.Frame(trai); h.pack(fill="x", pady=2); ttk.Button(h, text="▲ Viết sớm hơn", command=lambda: s.day_nut(-1)).pack(side="left", expand=True, fill="x"); ttk.Button(h, text="▼ Viết muộn hơn", command=lambda: s.day_nut(1)).pack(side="left", expand=True, fill="x")
        h = ttk.Frame(trai); h.pack(fill="x", pady=(10, 2)); s.b_lui = ttk.Button(h, text="Hoàn tác", command=s.hoan_tac); s.b_lui.pack(side="left", expand=True, fill="x"); s.b_toi = ttk.Button(h, text="Làm lại", command=s.lam_lai); s.b_toi.pack(side="left", expand=True, fill="x")
        nut(trai, "Xem thử bút chạy", s.xem_thu); s.b_luu = nut(trai, "LƯU", s.luu)
        s.fig = Figure(figsize=(7, 8)); s.ax = s.fig.add_axes([.02, .02, .96, .96]); s.cv = FigureCanvasTkAgg(s.fig, phai); s.tb = type("Thanh", (NavigationToolbar2Tk,), dict(toolitems=[(a, ten, c, d) for a, _, c, d in NavigationToolbar2Tk.toolitems for b, ten in (("Home", "Về cả chữ"), ("Pan", "Kéo hình"), ("Zoom", "Phóng to: kéo một khung quanh chỗ cần xem")) if a == b]))(s.cv, phai, pack_toolbar=False)      # bỏ nút đĩa mềm: nó chụp hình chứ không lưu nét
        s.tb.pack(side="bottom", fill="x")
        s.tt = tk.StringVar(); ttk.Label(phai, textvariable=s.tt, padding=8, font=("Segoe UI", 12), wraplength=860, background="#FFF7D6").pack(side="top", fill="x"); s.cv.get_tk_widget().pack(fill="both", expand=True); s.cv.mpl_connect("button_press_event", s.bam)
        for phim, lam in (("<Control-z>", s.hoan_tac), ("<Control-y>", s.lam_lai), ("<Control-s>", s.luu), ("<Control-Z>", s.hoan_tac), ("<Control-Y>", s.lam_lai), ("<Control-S>", s.luu), ("<Return>", s.xong), ("<KP_Enter>", s.xong), ("<Escape>", s.huy)): goc.bind(phim, lambda e, lam=lam: lam())
        s.noi_(); (s.nap(d) if d else s.ve())

    # ---- trạng thái ----
    def noi_(s, them=""): s.tt.set((them + "  " if them else "") + ("Hãy mở thư mục của một chữ." if s.bai is None else next(h for m, _, h in CONG_CU if m == s.cc) + ("  Đang có thay đổi CHƯA LƯU." if s.bai.chua_luu else "")))
    def loi(s, e): s.hop.showwarning("Chưa làm được", str(e), parent=s.goc)
    def doi_viec(s): s.dung(); s.cc = s.v.get(); s.diem, s.day = [], []; s.noi_(); s.ve()
    def huy(s): s.dung(); s.diem, s.day = [], []; s.noi_("Đã bỏ các điểm vừa bấm."); s.ve()

    def nap(s, d):
        try: b = Bai(d)
        except Exception as e: s.loi(e); return s.ve()
        s.bai = b; s.goc.title(f"Sửa thứ tự nét: {b.d.name}"); s.chon = None; s.lim = None; s.diem, s.day = [], []; ghi = f"Đang mở {b.d.name}: {b.nguon}. {b.ghi_chu}".strip()
        if not b.net:
            try: ly = b.tu_tim(); b.lui.clear(); ghi = f"Đang mở {b.d.name}: {b.ghi_chu + ' ' if b.ghi_chu else ''}vừa tự tìm. " + ("Máy tin kết quả này, bạn vẫn nên xem thử một lần." if not ly else "Máy KHÔNG CHẮC: " + "; ".join(ly) + ". Bấm Xem thử bút chạy, sai chỗ nào sửa chỗ đó.")
            except Exception as e: ghi = str(e)
        s.noi_(ghi); s.ve()

    def mo(s):
        if s.bai and s.bai.chua_luu and not s.hop.askyesno("Chưa lưu", "Chữ đang mở có thay đổi chưa lưu. Bỏ các thay đổi đó?", parent=s.goc): return
        d = s.chon_tep.askdirectory(title="Chọn thư mục của một chữ (có 04_muc.png)", parent=s.goc)
        if d: s.nap(d)

    def lam(s, viec, ghi):
        """Chạy một phép sửa, báo lỗi bằng lời nếu không làm được, rồi vẽ lại."""
        try: r = viec()
        except Exception as e: s.diem, s.day = [], []; s.loi(e); s.noi_(); s.ve(); return None
        s.diem, s.day = [], []; s.noi_(ghi); s.ve(); return r

    def tu_tim(s):
        if s.bai is None: return
        s.dung(); s.tt.set("Đang tìm thứ tự từ chuyển động của bút, chờ vài giây…"); s.goc.update_idletasks(); ly = s.lam(s.bai.tu_tim, "Đã tìm xong.")
        if ly is not None: s.noi_("Đã tìm xong. " + ("Máy tin kết quả này, bạn vẫn nên xem thử một lần." if not ly else "Máy KHÔNG CHẮC: " + "; ".join(ly) + ". Bấm Xem thử bút chạy, sai chỗ nào sửa chỗ đó."))

    def hoan_tac(s): s.dung(); s.bai and s.noi_("Đã hoàn tác." if s.bai.hoan_tac() else "Không còn gì để hoàn tác."); s.chon = None; s.diem, s.day = [], []; s.ve()
    def lam_lai(s): s.dung(); s.bai and s.noi_("Đã làm lại." if s.bai.lam_lai() else "Không còn gì để làm lại."); s.chon = None; s.ve()

    def luu(s):
        if s.bai is None: return
        s.dung(); mau = s.bai.d / "06_thu_tu_mau.json"
        if mau.is_file() and s.bai.chua_luu and not s.hop.askyesno("Ghi đè?", f"Chữ {s.bai.d.name} đã có bản đối chiếu. Thay bằng bản đang hiện trên màn hình?", parent=s.goc): return
        s.tt.set("Đang lưu, chờ vài giây…"); s.goc.update_idletasks(); s.lam(s.bai.luu, f"Đã lưu {len(s.bai.net)} nét vào thư mục {s.bai.d.name}.")

    def dong(s):
        s.dung()
        if s.bai and s.bai.chua_luu:
            r = s.hop.askyesnocancel("Chưa lưu", "Lưu các thay đổi trước khi đóng?", parent=s.goc)
            if r is None: return
            if r:
                s.luu()
                if s.bai.chua_luu: return
        s.goc.destroy()

    # ---- bấm chuột ----
    def chon_ds(s, _=None): c = s.ds.curselection(); s.chon = c[0] if c else None; s.ve()
    def day_nut(s, h):
        if s.bai and s.chon is not None and 0 <= s.chon + h < len(s.bai.net): i = s.chon; s.chon += h; s.lam(lambda: s.bai.doi_cho(i, i + h), "Đã đổi thứ tự.")

    def lan_qua(s, i, p):
        """Nét đi qua chỗ bấm nhiều lần thì hỏi lần nào."""
        k = s.bai.cac_lan_qua(i, p)
        if len(k) < 2: return k[0]
        r = s.hoi.askinteger("Lần thứ mấy?", f"Nét {i + 1} đi qua chỗ này {len(k)} lần. Bạn muốn lần thứ mấy (1 đến {len(k)})?", minvalue=1, maxvalue=len(k), initialvalue=1, parent=s.goc); return None if r is None else k[r - 1]

    def bam(s, e):
        if s.bai is None or e.inaxes is not s.ax or e.button != 1: return
        if s.tb.mode: return s.noi_("Kính lúp (hoặc bàn tay) ở dưới đang bật nên bấm lên hình chưa sửa gì. Bấm lại vào nút đó để tắt.")
        s.dung(); p = np.array([e.xdata, e.ydata])
        if e.dblclick: return s.xong()
        if s.cc in ("ve_lai", "ve_moi"):
            s.diem.append(p)
            if s.cc == "ve_lai" and len(s.diem) == 1:
                c = s.bai.cho_bam(p, s.chon, xa=30.)
                if c: s.chon = c[0]
            s.noi_(f"Đã bấm {len(s.diem)} điểm."); return s.ve()
        c = s.bai.cho_bam(p, s.chon)
        if c is None: return s.noi_("Chỗ vừa bấm không có nét nào. Hãy bấm sát vào nét.")
        i = c[0]
        if s.cc == "xem": s.chon = i; s.noi_(f"Đang tô đậm nét {i + 1}."); s.ve()
        elif s.cc == "dao": s.chon = i; s.lam(lambda: s.bai.dao_chieu(i), f"Đã đổi chiều nét {i + 1}.")
        elif s.cc == "xoa": s.chon = None; s.lam(lambda: s.bai.xoa(i), f"Đã xoá nét {i + 1}.")
        elif s.cc == "cat":
            k = s.lan_qua(i, p)
            if k is not None: s.lam(lambda: s.bai.cat(i, k), f"Đã cắt nét {i + 1} làm hai.")
        elif s.cc == "noi":
            s.day.append(i)
            if len(s.day) == 1: s.chon = i; s.noi_(f"Đã chọn nét {i + 1}. Bấm tiếp nét viết ngay sau nó."); s.ve()
            else: a, b = s.day; s.chon = None; s.lam(lambda: s.bai.noi(a, b), "Đã nối hai nét thành một.")
        elif s.cc == "thu_tu":
            if i not in s.day: s.day.append(i)
            if len(s.day) >= len(s.bai.net) - (len(s.bai.net) > 1): ds = list(s.day); s.chon = None; s.lam(lambda: s.bai.dat_thu_tu(ds), "Đã đánh lại thứ tự.")
            else: s.noi_("Thứ tự mới: " + ", ".join(f"nét {x + 1}" for x in s.day) + "."); s.ve()

    def xong(s):
        if s.bai is None or not s.diem: return
        d = list(s.diem)
        if s.cc == "ve_moi": s.lam(lambda: s.bai.ve_moi(d), "Đã thêm nét mới.")
        elif s.cc == "ve_lai":
            i = s.chon
            if i is None: return s.noi_("Điểm đầu phải nằm trên một nét.")
            a = s.lan_qua(i, d[0]) if np.linalg.norm(s.bai.net[i] - d[0], axis=1).min() <= 6 else None; b = s.lan_qua(i, d[-1]) if len(d) > 1 and np.linalg.norm(s.bai.net[i] - d[-1], axis=1).min() <= 6 else None; s.lam(lambda: s.bai.ve_lai(i, d, a, b), f"Đã vẽ lại một đoạn của nét {i + 1}.")

    # ---- hình ----
    def ve(s):
        a = s.ax; giu = (a.get_xlim(), a.get_ylim()) if s.bai is not None and getattr(s, "lim", None) else None; a.clear(); a.set_axis_off(); s.ds.delete(0, "end")
        for b, x in ((s.b_lui, s.bai and s.bai.lui), (s.b_toi, s.bai and s.bai.toi), (s.b_luu, s.bai), (s.b_tu, s.bai)): b.state(["!disabled" if x else "disabled"])
        if s.bai is None: return s.cv.draw_idle()
        w, h = GIAY_MM; a.imshow(np.where(s.bai.muc > 0, 205, 255).astype(np.uint8), cmap="gray", vmin=0, vmax=255, extent=[-w / 2 - .5 / PPM, w / 2 - .5 / PPM, -h / 2 + .5 / PPM, h / 2 + .5 / PPM], interpolation="nearest"); a.plot(*s.bai.tim.T, ".", ms=1.5, color="#8c8c8c", zorder=2)
        for i, P in enumerate(s.bai.net):
            mau = MAU[i % len(MAU)]; Q = lech_phai(P); a.plot(*Q.T, "-", lw=4 if i == s.chon else 2.4, color=mau, zorder=3, solid_capstyle="round"); l = dai(Q)
            for x in np.arange(12, max(l[-1] - 3, 13), 22): k = int(np.searchsorted(l, x)); k = min(max(k, 3), len(Q) - 4); (k > 2) and a.annotate("", Q[k + 3], Q[k - 3], arrowprops=dict(arrowstyle="-|>", color=mau, lw=0, mutation_scale=19), zorder=4)
            a.plot(*P[-1], "s", ms=7, color=mau, zorder=5); a.text(*P[0], str(i + 1), color="white", fontsize=13, weight="bold", ha="center", va="center", zorder=6, bbox=dict(boxstyle="circle,pad=.25", fc=mau, ec="white")); s.ds.insert("end", f" {i + 1}.  dài {l[-1]:.0f} mm"); s.ds.itemconfig(i, foreground=mau)
        if s.chon is not None and s.chon < len(s.bai.net): s.ds.selection_set(s.chon)
        if s.diem: a.plot(*np.array(s.diem).T, "o--", color="black", ms=7, lw=1, zorder=7)
        if giu: a.set_xlim(giu[0]); a.set_ylim(giu[1])
        else: lo, hi = s.bai.tim.min(0) - 22, s.bai.tim.max(0) + 22; a.set_xlim(lo[0], hi[0]); a.set_ylim(lo[1], hi[1]); s.lim = True; s.tb.update()
        a.set_aspect("equal"); s.cv.draw_idle()

    def xem_thu(s):
        """Chấm đỏ chạy dọc các nét theo thứ tự viết."""
        s.dung()
        if s.bai is None or not s.bai.net: return
        s.duong = [lay_mau_deu(P, 3.)[1] for P in s.bai.net]; s.cham, = s.ax.plot([], [], "o", ms=16, color="#E00000", zorder=9); s.vet, = s.ax.plot([], [], "-", lw=7, color="#E00000", alpha=.35, zorder=8); s._buoc(0, 0)
    def _buoc(s, i, k):
        if i >= len(s.duong): return s.dung()
        P = s.duong[i]; s.cham.set_data(P[k:k + 1, 0], P[k:k + 1, 1]); s.vet.set_data(P[:k + 1, 0], P[:k + 1, 1]); s.tt.set(f"Bút đang viết nét {i + 1}/{len(s.duong)}."); s.cv.draw_idle(); het = k + 1 >= len(P); s.chay_id = s.goc.after(350 if het else 30, lambda: s._buoc(i + het, 0 if het else k + 1))
    def dung(s):
        if s.chay_id is not None: s.goc.after_cancel(s.chay_id); s.chay_id = None; s.cham.remove(); s.vet.remove(); s.noi_(); s.cv.draw_idle()


def mo_cua_so(d=None):
    import tkinter as tk
    goc = tk.Tk(); c = CuaSo(goc, d); return goc, c
