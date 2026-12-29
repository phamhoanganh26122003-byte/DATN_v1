"""So nhiều lần chạy CÙNG MỘT chữ trên robot thật: rung đầu bút ước lượng của KHÔNG / LQR / LQG, kèm khoảng tin cậy. "LQG cũ" là bản trước 26/12 (chế độ 3).

    python so_sanh_lan_chay.py ../log_robot_that/*.npz           12 log thật 24/12, chữ "a"
    python so_sanh_lan_chay.py ket_qua/robot_that/*.jsonl        log của tool, có meta["duong_goc"] (từ 25/12)
    from so_sanh_lan_chay import so_sanh;  bang = so_sanh(files)

Mỗi log cho một ước lượng kèm khoảng 90 % (uoc_luong_dau_but.py). Trong mỗi cách chạy lấy trung bình; khoảng tin cậy gộp ba nguồn: khác nhau giữa các lần chạy, sai số ước lượng từng log,
và thông số robot chưa biết. Nguồn thứ ba chung cho mọi lần chạy của một robot nên khi tính % giảm nó triệt tiêu một phần: % giảm được tính trên TỪNG robot rút ra rồi mới lấy khoảng."""
import json, sys
from pathlib import Path
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.signal import butter, sosfiltfilt
from nhan_dang_log import DQ, PHAT_SOM, Log, chon_khop1, lui
import noi_tool  # noqa: F401 - cho Python thấy tool
from tich_hop.d_lqr_lqg import mo_hinh as mh
from uoc_luong_dau_but import _rung

TEN = {0: "KHÔNG", 1: "LQR", 3: "LQG cũ", 4: "LQG"}


def mo_rong(ds):
    """Tên có dấu * thì tự liệt kê file: cửa sổ lệnh của Windows không làm việc đó."""
    import glob
    ra = []
    for x in ds:
        k = sorted(glob.glob(x)) if any(c in x for c in "*?[") else [x] if Path(x).is_file() else []
        if not k: raise ValueError(f"Không thấy file nào tên {x}")
        ra += k
    return list(dict.fromkeys(ra))


def _duong(nut_ms, goc_do, bu_do=None, them=600, d6_mm=258.0):
    """Đường lệnh theo ms từ các nút: (đường chữ gốc rad theo giờ lệnh khớp 2-5, đường lệnh chưa tròn xung kể từ q0, phần bù xung, bút trên giấy, q0)."""
    q = np.radians(np.asarray(goc_do, float)); t = np.asarray(nut_ms, float) if np.ndim(nut_ms) else np.arange(len(q)) * float(nut_ms);      # tool ghi một số: nhịp nút đều
    n = int(round(t[-1])) + them; x = np.minimum(np.arange(n), t[-1]); s = CubicSpline(t, q / DQ, bc_type="clamped"); q0 = np.floor(q[0] / DQ + .5) * DQ; p = s(x) - q0 / DQ
    goc = np.column_stack([lui(p[:, j], PHAT_SOM[j]) for j in range(6)]) * DQ + q0; b = None if bu_do is None else CubicSpline(t, np.radians(np.asarray(bu_do, float)) / DQ, bc_type="clamped")(x)
    return goc, p if b is None else p + b, b, mh.tcp_batch_v461(goc, d6_mm)[:, 2] < 0, q0


def can_gio(lenh, moc, duong, toi_da=None):
    """Đường (n×6 xung, mỗi ms) bắt đầu ở mốc nào của log (ms)? lenh: xung lệnh đọc được ở các mốc `moc` (ms, thưa và lệch nhịp cũng được). Trả (mốc, sai số RMS xung). Chính xác hơn 1 ms vì khớp 2, 3 đi cả nghìn xung/s."""
    lenh, moc = np.asarray(lenh, float), np.asarray(moc, float); n = len(duong); j = [1, 2, 3]; k = np.flatnonzero(np.abs(np.diff(lenh[:, j], axis=0)).max(1) > 0)
    if not len(k): raise ValueError("log không có lúc nào robot chạy")
    d = lenh[:, j] - lenh[max(k[0] - 1, 0), j]; v = duong[:, j] - duong[0, j]; a, b = moc[k[0]] - 1500, moc[k[0]] + 1500
    def sai(s): i = np.clip(moc - s, 0, n - 1); return float(np.sqrt(np.mean((np.column_stack([np.interp(i, np.arange(n), z) for z in v.T]) - d)**2)))
    for buoc in (50., 10., 2., .5): S = np.arange(a, b + buoc / 2, buoc); E = [sai(s) for s in S]; m = S[int(np.argmin(E))]; a, b = m - buoc, m + buoc
    return m, min(E)


def gio_xung_bu(u, buoc=7, tre=6.5):
    """Khung 0x97 chở 7 mẫu encoder nhưng chỉ MỘT giá trị xung bù, là giá trị lúc gói khung (6,5 ms sau mẫu đầu: ĐO THẬT, so với xung bù LQR tính lại).
    Log chép giá trị đó cho cả 7 mẫu, nên đọc thẳng thì xung bù sớm hơn thật trung bình 3,5 ms. Trả xung bù theo đúng giờ từng mẫu; log ghi đủ từng ms thì trả nguyên."""
    u = np.asarray(u, float); n = len(u); c = np.flatnonzero((np.diff(u, axis=0) != 0).any(1)) + 1
    if len(c) < 20: return u
    h = np.bincount(c % buoc, minlength=buoc); g = int(h.argmax())
    if h[g] < .9 * len(c): return u
    k = np.arange(g, n, buoc); return np.column_stack([np.interp(np.arange(n), k + tre, z) for z in u[k].T])


def dong_ho(e, p, toi_da=14, cua=500):
    """Đồng hồ của log lệch và TRÔI so với lịch (đo thật 24/12: 0,73 ms mỗi giây, cả 12 log). Trả (d0 ms, s): mẫu thứ k của log ứng với lịch ở k - d0 - s·k.
    Cách tìm: e là encoder trừ xung lệnh, nên cộng lại đúng xung lệnh của lúc đó thì các bước nhảy 1 xung phải triệt tiêu hết. Không thấy rõ thì trả (0, 0)."""
    e, p = np.rint(np.asarray(e, float)), np.asarray(p, float); n = min(len(e), len(p)); e, p = e[:n], p[:n]; i = np.arange(n, dtype=float); v = np.abs(np.gradient(p, axis=0)); w = ((v > .02) & (v < 2))[2:, :5]
    if n < 4 * cua: return 0., 0.
    def nhay(x):                                                                      # độ gồ ghề của encoder dựng lại, theo từng ms, khi xung lệnh lấy ở giờ x
        a = np.clip(np.floor(x).astype(int), 0, n - 2); r = np.clip(x - a, 0, 1)[:, None]; X = np.floor(p[a, :5] * (1 - r) + p[a + 1, :5] * r + .5); return (np.abs(np.diff(e[:, :5] + X, 2, axis=0)) * w).sum(1)
    D = np.arange(-toi_da, toi_da + 1); m = n // cua; B = np.array([[z.sum() for z in np.array_split(nhay(i - d), m)] for d in D]); g = (np.arange(m) + .5) * n / m
    tong = lambda a, b: sum(np.interp(y, D, B[:, k]) for k, y in enumerate(a + (b - a) * g / n)); a, b = min(((x, y) for x in D for y in D if abs(y - x) <= 1.5e-3 * n), key=lambda z: tong(*z))
    J = lambda a, b: nhay(i - a - (b - a) * i / n).sum(); tot = J(a, b)
    for h in (.5, .25, .1): (a, b), tot = min((((x, y), J(x, y)) for x in a + h * np.arange(-2, 3) for y in b + h * np.arange(-2, 3)), key=lambda z: z[1])
    return (float(a), float((b - a) / n)) if tot < .95 * J(0., 0.) else (0., 0.)


def doc(file):
    """Một log → dict(p, goc, enc, but, q0, bu_san, xung_bu, che_do, ten, can_ms, can_sai)."""
    f = Path(file)
    if f.suffix == ".npz":                                                            # log 24/12 đã rút gọn: giờ của log là giờ của lịch "a"
        import mo_phong_v4 as M
        d = np.load(f); h = M.nap("a" if str(d["chuoi"]) == "a" else str(d["chuoi"])); x = h["x"]; t = d["t_lich"].astype(float); e = d["encoder_tru_lenh"].astype(float)
        if (t < 0).any(): e -= np.median(e[t < 0], axis=0)
        lay = lambda z, y=x: np.column_stack([np.interp(y, t, c) for c in z.astype(float).T]); d0, tr = dong_ho(lay(e), h["p"]); y = (np.arange(len(x)) + d0) / (1 - tr) * 1e-3 + x[0]; return dict(p=h["p"], goc=lui(h["q_muon"], -3), enc=lay(e, y), but=lui(h["but"].astype(float), -3) > .5, q0=h["q0"], bu_san=None, xung_bu=lay(gio_xung_bu(d["xung_bu"]), y), che_do=int(d["che_do"]), ten=f.stem, can_ms=d0, can_sai=0., troi=1000 * tr)
    meta, T, S = {}, [], []
    for r in map(json.loads, filter(str.strip, f.open(encoding="utf-8"))):
        {"meta": meta.update, "tlm": T.append, "status": S.append}.get(r.get("loai"), lambda r: None)(r)
    g = meta.get("duong_goc")
    if not g: raise ValueError(f"{f.name}: log không có đường chữ gốc (meta duong_goc), tool từ 25/12 mới ghi")
    if not T or len(S) < 20: raise ValueError(f"{f.name}: thiếu khung 0x97 hoặc STATUS")
    dau = [0] + [i for i in range(1, len(T)) if T[i]["tick"] < T[i - 1]["tick"]] + [len(T)]; a, b = max(zip(dau, dau[1:]), key=lambda ab: (sum(r["n"] for r in T[ab[0]:ab[1]] if r["dang_phat"]), ab[1] - ab[0])); T = T[a:b]      # tick về 0 lúc bấm chạy: lấy đoạn có bài viết
    tick = np.concatenate([np.arange(r["tick"], r["tick"] + r["n"]) for r in T]); e = np.concatenate([np.asarray(r["e"], float) for r in T]); lech = min(r["t"] - r["tick"] / 1000 for r in T); up = np.array([s["uptime_ms"] for s in S]) / 1000; ts = (up + min(s["t"] - u for s, u in zip(S, up)) - lech) * 1000
    tb = np.array([r["tick"] for r in T], float) + 6.5; bu = np.array([np.asarray(r["hold"], float) * bool(r["apply"]) for r in T]); cm = np.array([s["commanded"] for s in S], float) - np.column_stack([np.interp(ts, tb, z) for z in bu.T]); ok = np.r_[True, np.diff(ts) > 0] & (ts > tick[0]) & (ts < tick[-1])
    bs = g.get("phan_bu_do_x1e5"); goc, p, b, but, q0 = _duong(g["nut_ms"], np.asarray(g["goc_do_x1e5"], float) / 1e5, None if bs is None else np.asarray(bs, float) / 1e5, d6_mm=float(meta.get("d6_mm", 258.0))); m, sai = can_gio(cm[ok], ts[ok], p)
    lay = lambda z, x: np.column_stack([np.interp(x, tick, c) for c in z.T])
    k = np.arange(len(p)); d0, tr = dong_ho(lay(e, k + m), p); k = (k + d0) / (1 - tr); enc = lay(e, k + m); enc -= np.median(lay(e, np.arange(-200, 0) + m), axis=0); return dict(d6_mm=float(meta.get("d6_mm", 258.0)), p=p, goc=goc, enc=enc, but=but, q0=q0, bu_san=b, xung_bu=np.column_stack([np.interp(k + m, tb, z) for z in bu.T]), che_do=4 if b is not None else int(np.median([r_["mode"] for r_ in T])), ten=f.stem, can_ms=float(m + d0), can_sai=sai, troi=1000 * tr)


def so_sanh(files, mau=30, hat=0):
    """Bảng: mỗi cách chạy một dòng dict(cach, lan, rung, thap, cao, giam, giam_thap, giam_cao)."""
    D = [d if isinstance(d, dict) else doc(d) for d in files]; g = np.random.default_rng(hat); K = []
    for d in D:
        a = (d["p"], d["goc"], d["enc"], d["but"], d["q0"]); L, cl = chon_khop1(*a, bu_san=d["bu_san"], xung_bu=d["xung_bu"]); K.append(dict(d=d, L=L, chenh=cl))
    khop1 = "R" if sum(k["chenh"] for k in K) < 0 else "S"
    for k in K:                                                                       # cả nhóm là MỘT robot: khớp 1 cùng loại, thông số robot lấy chung
        if k["L"].khop1 != khop1: d = k["d"]; k["L"] = Log(d["p"], d["goc"], d["enc"], d["but"], d["q0"], khop1=khop1, bu_san=d["bu_san"], xung_bu=d["xung_bu"]); k["L"].tim(); k["L"].can_bang()
        k["H"] = k["L"].hesse()
    # Phần mô hình chưa giải thích được lặp lại y hệt ở mọi lần chạy, nên mười log không cho biết về robot nhiều gấp mười một log: lấy trung bình (có trọng số), độ chắc chỉ bằng một log
    H = np.mean([k["H"][:7, :7] for k in K], axis=0); z7 = np.linalg.solve(H, np.mean([k["H"][:7, :7] @ k["L"].z[:7] for k in K], axis=0)); C = np.linalg.cholesky(np.linalg.inv(H)); robot = [z7] + [z7 + C @ g.standard_normal(7) for _ in range(mau)]
    for k in K:
        L, d = k["L"], k["d"]; m = lui(d["goc"], 3); k["r"] = []
        for i, z in enumerate(robot): zz = np.r_[z, L.z[7:] + (g.standard_normal(5) / np.sqrt(np.diag(k["H"])[7:]) if i else 0.)]; k["r"].append(_rung(L, L.khau(L.TB + L.SD * zz, g if i else None), d["p"], d["q0"], m, lui(d["but"].astype(float), 3) > .5, d.get("d6_mm", 258.0)))
    nhom = {}; [nhom.setdefault(k["d"]["che_do"], []).append(np.array(k["r"])) for k in K]; R = {c: np.array(v) for c, v in nhom.items()}
    def tb(c, i):                                                                      # trung bình của một cách với robot i; giữa các lần chạy thì bốc lại
        v = R[c][:, i]; return float(v.mean()) if i == 0 else float(v[g.integers(0, len(v), len(v))].mean())
    B = []
    for c in sorted(R):
        x = np.array([[tb(c, i), tb(0, i) if 0 in R else np.nan] for i in range(len(robot)) for _ in range(1 if i == 0 else 20)]); y = 100 * (1 - x[:, 0] / x[:, 1]); q = lambda v: [float(u) for u in np.percentile(v[1:], [5, 95])]
        B.append(dict(cach=TEN.get(c, str(c)), lan=len(R[c]), rung=x[0, 0], khoang=q(x[:, 0]), giam=None if c == 0 or 0 not in R else y[0], khoang_giam=None if c == 0 or 0 not in R else q(y), tung_lan=R[c][:, 0].round(1).tolist()))
    return B, dict(khop1=khop1, thong_so=dict(zip(Log.TEN, np.exp(Log.TB[:7] + Log.SD[:7] * z7).round(2).tolist())), sai=dict(zip(Log.TEN, (np.sqrt(np.diag(np.linalg.inv(H))) * Log.SD[:7]).round(2).tolist())), can=[(k["d"]["ten"], k["d"]["can_ms"], round(k["d"]["can_sai"], 2)) for k in K], K=K)


if __name__ == "__main__":
    if len(sys.argv) < 2 or sys.argv[1] in ("-h", "--help"): print(__doc__); sys.exit(2)
    try: B, I = so_sanh(mo_rong(sys.argv[1:]))
    except ValueError as e: sys.exit(str(e))
    print("Rung đầu bút 5-40 Hz ƯỚC LƯỢNG từ encoder thật (µm), khoảng 90 %. Robot: khớp 1 loại", I["khop1"], I["thong_so"])
    print(f"{'Cách chạy':10s} {'lần':>4s} {'rung':>7s}  khoảng 90 %      giảm so với KHÔNG")
    for b in B: print(f"{b['cach']:10s} {b['lan']:4d} {b['rung']:7.1f}  {b['khoang'][0]:5.1f} - {b['khoang'][1]:5.1f}    " + ("mốc" if b["giam"] is None else f"{b['giam']:.0f} % ({b['khoang_giam'][0]:.0f} đến {b['khoang_giam'][1]:.0f})") + f"    từng lần {b['tung_lan']}")
