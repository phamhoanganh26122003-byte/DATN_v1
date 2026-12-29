"""KIỂM TRA LẠI KẾT QUẢ: tính rung đầu bút từ số liệu gốc của robot, không dùng phần mềm điều khiển.

Cần Python 3.9 trở lên với numpy và scipy:   python -m pip install numpy scipy
Chạy:                                          python kiem_tra.py
Chương trình chỉ đọc file trong thư mục này, không sửa và không ghi gì.
"""
import hashlib
import json
import sys
from pathlib import Path

try:
    import numpy as np
    from scipy.signal import butter, sosfiltfilt
except ImportError:
    sys.exit("Thiếu thư viện. Chạy lệnh này rồi thử lại:  python -m pip install numpy scipy")

GOC = Path(__file__).resolve().parent
I_TRUYEN = np.array([18, 70, 100, 33, 21, 1.0])                    # tỉ số truyền
RAD = 2 * np.pi / (4000 * I_TRUYEN)                                # rad mỗi xung
A, D, ALPHA = (55, 330, 0, 0, 0, 0), (134, 0, 0, 373, 0, 258), np.radians([90, 0, 90, -90, 90, 0])      # bảng DH (mm)


def dau_but(q, d6=258.0):
    """Vị trí đầu bút (mm) từ 6 góc khớp (rad), q có dạng (N, 6). d6: chiều dài đầu bút của lần chạy (mm)."""
    T = np.tile(np.eye(4), (len(q), 1, 1))
    for j in range(6):
        c, s, ca, sa = np.cos(q[:, j]), np.sin(q[:, j]), np.cos(ALPHA[j]), np.sin(ALPHA[j])
        M = np.zeros((len(q), 4, 4))
        M[:, 0] = np.c_[c, -s * ca, s * sa, A[j] * c]
        M[:, 1] = np.c_[s, c * ca, -c * sa, A[j] * s]
        M[:, 2] = [0, sa, ca, D[j] if j < 5 else d6]
        M[:, 3] = [0, 0, 0, 1]
        T = T @ M
    return T[:, :3, 3]


def doc(p):
    """Một file ghi từ robot -> sai lệch encoder (xung), lúc đang chạy, góc mong muốn (rad), 1000 mẫu/giây."""
    L = [json.loads(x) for x in p.read_text(encoding="utf-8").splitlines() if x.strip()]
    S, doan = [r for r in L if r["loai"] == "status"], [[]]
    for r in (r for r in L if r["loai"] == "tlm"):
        if doan[-1] and r["tick"] < doan[-1][-1]["tick"]:           # STM32 đặt lại bộ đếm: sang đoạn mới
            doan.append([])
        doan[-1].append(r)
    T = max(doan, key=lambda d: sum(r["n"] for r in d if r["dang_phat"]))
    t0, n = T[0]["tick"], T[-1]["tick"] + T[-1]["n"] - T[0]["tick"]
    e, chay, co = np.zeros((n, 6)), np.zeros(n, bool), np.zeros(n, bool)
    for r in T:
        k = r["tick"] - t0
        e[k:k + r["n"]], chay[k:k + r["n"]], co[k:k + r["n"]] = r["e"], r["dang_phat"], True
    giu = np.maximum.accumulate(np.where(co, np.arange(n), 0))       # mẫu thiếu: giữ giá trị liền trước
    e, chay = e[giu], chay[giu]
    up = np.array([s["uptime_ms"] for s in S]) / 1e3
    ts = up + min(s["t"] - u for s, u in zip(S, up)) - min(r["t"] - r["tick"] / 1e3 for r in T) - t0 / 1e3
    g = np.r_[True, np.diff(ts) > 0]
    # số xung lệnh STM32 báo về đã gồm xung bù: trừ ra để được quỹ đạo mong muốn
    tb, bu = np.array([r["tick"] - t0 for r in T]) / 1e3, np.array([np.array(r["hold"], float) * bool(r["apply"]) for r in T])
    lenh = (np.array([s["commanded"] for s in S], float) - np.stack([np.interp(ts, tb, bu[:, j]) for j in range(6)], axis=1))[g]
    q = np.stack([np.interp(np.arange(n) / 1e3, ts[g], lenh[:, j]) for j in range(6)], axis=1) * RAD
    return e, chay, q, int((~co).sum())


def loc_butterworth(x):
    return sosfiltfilt(butter(4, [5, 40], "bandpass", fs=1000, output="sos"), x - np.median(x[:200], axis=0), axis=0)


def loc_fft(x):
    """Cách thứ hai, không dùng bộ lọc nào: giữ đúng các tần số 5–40 Hz."""
    n = len(x)
    X = np.fft.rfft(x - x[0] - np.linspace(0, 1, n)[:, None] * (x[-1] - x[0]), axis=0)
    f = np.fft.rfftfreq(n, 1e-3)
    X[(f < 5) | (f > 40)] = 0
    return np.fft.irfft(X, n, axis=0)


def rung(p, loc):
    e, chay, q, _ = doc(p)
    d6 = float(json.loads(p.open(encoding="utf-8").readline()).get("d6_mm", 258.0))      # dòng đầu của file ghi chiều dài bút
    x, h = loc(e * RAD)[chay], 1e-6
    J = np.stack([(dau_but(q[chay] + h * np.eye(6)[j], d6) - dau_but(q[chay] - h * np.eye(6)[j], d6)) / (2 * h) for j in range(6)], axis=2)
    dp = np.einsum("nij,nj->ni", J, x) * 1e3                         # µm
    return float(np.sqrt((dp ** 2).sum(1).mean())), np.sqrt((x ** 2).mean(0))[:5] * 1e3


def main():
    print("1. Kiểm file có bị sửa sau khi xuất không")
    sai = 0
    for dong in (GOC / "SHA256.txt").read_text(encoding="utf-8").splitlines():
        ma, ten = dong.split("  ", 1)
        f = GOC / ten
        if not f.is_file() or hashlib.sha256(f.read_bytes()).hexdigest() != ma:
            print("   KHÁC hoặc THIẾU:", ten)
            sai += 1
    print("   Tất cả file còn nguyên." if not sai else f"   {sai} file không còn nguyên.")

    kq = json.loads((GOC / "thong_so" / "thong_so_va_ket_qua.json").read_text(encoding="utf-8"))
    print("\n2. Tính lại rung đầu bút (µm, 5–40 Hz) từ số liệu gốc")
    print(f"   {'lần chạy':38s} {'báo cáo':>8s} {'tính lại':>9s} {'cách FFT':>9s}")
    nhom, lech = {}, 0
    for r in kq["cac_lan_chay"]:
        p = GOC / "so_lieu" / "goc" / r["file"]
        a, khop = rung(p, loc_butterworth)
        b, _ = rung(p, loc_fft)
        ok = abs(a - r["rung_dau_but_um"]) <= 0.005 * r["rung_dau_but_um"] + 0.01 and np.allclose(khop, r["rung_goc_mrad"][:5], rtol=0.01, atol=1e-4)
        lech += bool(r["dung"] and not ok)
        print(f"   {r['file']:38s} {r['rung_dau_but_um']:8.2f} {a:9.2f} {b:9.2f}  {'khớp' if ok else 'KHÔNG KHỚP'}" + ("" if r["dung"] else "   (không dùng để so sánh)"))
        if r["dung"]:
            nhom.setdefault((r["chu"], r["co_chu_mm"], r["lich"]), {}).setdefault(r["che_do"], []).append((a, b))
    print("\n3. Mức giảm so với KHÔNG bù (trung bình các lần chạy)")
    for (chu, co, _), g in nhom.items():
        if "KHÔNG" not in g:
            continue
        m0 = np.mean(g["KHÔNG"], axis=0)
        for cd in ("LQR", "LQG cũ"):
            if cd in g:
                x = 100 * (1 - np.mean(g[cd], axis=0) / m0)
                print(f"   chữ {chu} {co} mm, {cd}: giảm {x[0]:.1f} % (cách FFT: {x[1]:.1f} %), {len(g['KHÔNG'])} lần KHÔNG, {len(g[cd])} lần {cd}")
    print("\nKẾT LUẬN:", "số trong báo cáo ĐÚNG với số liệu gốc." if not sai and not lech else "CÓ CHỖ KHÔNG KHỚP, xem ở trên.")
    return 0 if not sai and not lech else 1


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.exit(main())
