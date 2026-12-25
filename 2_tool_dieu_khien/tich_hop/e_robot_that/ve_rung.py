"""Đồ thị so sánh rung trên robot thật (C59, 24/12/2026, Claude). Chỉ vẽ số đo encoder: không trừ phần bù, không trộn mô phỏng.

    θ = góc mong muốn + e·Δ            Δ = 2π / (4000·tỉ số truyền), e = đếm encoder − xung mong muốn (1 kHz)
    rung góc     = lọc thông dải 5–40 Hz của e·Δ, lọc xuôi rồi ngược nên không trễ pha
    vận tốc rung = d/dt (rung góc)
    rung đầu bút = J(q) · rung góc     J: Jacobian vị trí đầu bút
    RMS          = căn(trung bình của bình phương) trong lúc STM32 đang phát quỹ đạo
"""
from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

CACH_TINH = """TÍN HIỆU LẤY Ở ĐÂU
STM32 đọc encoder động cơ 1000 lần/giây và gửi về sai lệch:  e = đếm encoder − (xung đã phát − xung bù).
Phần bù được trừ khỏi xung mong muốn, không trừ khỏi số đo, nên ba chế độ được so với cùng một quỹ đạo.

TỪ GÓC TỚI RUNG
1. Góc:           Δ = 2π / (4000 · tỉ số truyền);   θ = θ mong muốn + e·Δ
2. Vận tốc khớp:  (θ[k] − θ[k−n]) / (n·Ts), lấy trên 20 ms
3. Góc rung:      x = lọc 5–40 Hz của e·Δ (Butterworth bậc 4, chạy xuôi rồi ngược nên không trễ pha)
4. Vận tốc rung:  dx/dt. Phải lọc trước: đạo hàm thẳng từ xung encoder thì sai số làm tròn bị khuếch đại [1]
5. Rung đầu bút:  δp = J(q)·x. Mỗi cột của J là chuyển động đầu bút khi riêng một khớp quay [2]
6. Một con số:    RMS = căn của trung bình bình phương, chỉ tính lúc robot đang chạy quỹ đạo
7. Mức giảm:      100·(1 − RMS có bù / RMS không bù) %

ĐỌC KẾT QUẢ
• Khoảng tin cậy 95 %: bốc lại các khối 0,5 giây trong một lần chạy [3]. Khoảng chứa 0 thì chưa kết luận được. Nó chưa gồm khác nhau giữa
  các lần chạy: muốn đưa vào đồ án thì chạy mỗi chế độ ít nhất 3 lần, xen kẽ nhau.
• Nét đứt "nền làm tròn": rung giả do encoder chỉ đếm số nguyên. Mô phỏng thẳng phép làm tròn, vì công thức Δ/√12 không chắc đúng khi rung nhỏ
  hơn 1 xung [4].
• J6 không vẽ: trục J6 trùng trục bút, xoay J6 không làm đầu bút lệch đi.
• Dải 5–40 Hz là lựa chọn của đồ án, không phải tiêu chuẩn. Báo cáo mức giảm phải ghi kèm dải tần.
• Phổ (hình e): phương pháp Welch [5], tính trên tín hiệu chưa lọc.
• Encoder ở động cơ không thấy trực tiếp rung của tay sau hộp số. Muốn khẳng định rung thật ở đầu bút thì cần đo thêm ở đầu tay, như [6] gắn
  gia tốc kế chỉ để kiểm tra kết quả.

NGUỒN
[1] Merry, van de Molengraft, Steinbuch. Velocity and acceleration estimation for optical incremental encoders. Mechatronics, 2010. doi.org/10.1016/j.mechatronics.2009.06.010
[2] Lynch, Park. Modern Robotics, chương 5. modernrobotics.northwestern.edu
[3] Künsch. The jackknife and the bootstrap for general stationary observations. Annals of Statistics, 1989. doi.org/10.1214/aos/1176347265
[4] Widrow, Kollár, Liu. Statistical theory of quantization. IEEE Trans. Instrum. Meas., 1996. doi.org/10.1109/19.492748
[5] Welch. The use of fast Fourier transform for the estimation of power spectra. IEEE Trans. Audio Electroacoust., 1967. doi.org/10.1109/tau.1967.1161901
[6] Oaki. Rigid-joint-model feedforward with elastic-joint-model feedback for motion control of a 6-DOF industrial robot. IFAC, 2020. doi.org/10.1016/j.ifacol.2020.12.1431
"""

MAU = {0: "#5F6368", 1: "#D55E00", 3: "#0072B2"}              # phân biệt được cả khi mù màu đỏ–lục
NET = {0: "-", 1: "--", 3: "-"}
CO = {"font.size": 11, "axes.titlesize": 11, "axes.labelsize": 11, "xtick.labelsize": 10, "ytick.labelsize": 10, "legend.fontsize": 10,
      "axes.titlelocation": "left", "axes.spines.top": False, "axes.spines.right": False, "axes.axisbelow": True}


def _ten(r: Dict[str, Any]) -> str:
    return {0: "KHÔNG bù", 1: "LQR", 3: "LQG"}.get(r["che_do"][0] if r["che_do"] else -1, r["ten_che_do"])


def _mau(r: Dict[str, Any]) -> str:
    return MAU.get(r["che_do"][0] if r["che_do"] else -1, "#7C3AED")


def _nhan(rows: Sequence[Dict[str, Any]]) -> List[str]:
    """Tên chế độ; trùng chế độ thì thêm giờ chạy cho khỏi lẫn."""
    t = [_ten(r) for r in rows]
    gio = [Path(r["file"]).stem.split("_")[2] if Path(r["file"]).stem.count("_") >= 2 else str(k + 1) for k, r in enumerate(rows)]
    return [x if t.count(x) == 1 else f"{x} {g[:2]}:{g[2:4]}:{g[4:]}" if len(g) == 6 else f"{x} {g}" for x, g in zip(t, gio)]


def _khoang_rms(x: np.ndarray, fs: float, lan: int = 2000) -> Tuple[float, float]:
    n = int(0.5 * fs); k = len(x) // n
    if k < 6:
        return (np.nan, np.nan)
    A = (x[:k * n].reshape(k, n, -1) ** 2).sum(axis=(1, 2)) / n
    i = np.random.default_rng(0).integers(0, k, (lan, k))
    return tuple(np.percentile(np.sqrt(A[i].mean(1)), [2.5, 97.5]))


def ket_luan(rows: Sequence[Dict[str, Any]]) -> str:
    """Một câu cho mỗi chế độ, không nói quá điều số liệu cho phép."""
    db = all(r.get("rung_dau_but_um") is not None for r in rows)
    c = []
    for t, r in zip(_nhan(rows), rows):
        g, k = r.get("giam_%"), r.get("giam_ktc")
        if g is None or k is None:
            continue
        s = f"{'giảm' if g >= 0 else 'tăng'} {abs(g):.0f} %"
        c.append(f"{t} {s} (95 %: {k[0]:.0f} đến {k[1]:.0f} %)" + ("" if k[0] > 0 or k[1] < 0 else ", chưa đủ rõ"))
    if not c:
        return "Chưa có lần chạy KHÔNG bù để làm mốc"
    G = np.asarray([[np.nan if x is None else x for x in r["giam_khop_%"][:5]] for r in rows if r.get("che_do") != [0] and r.get("giam_%") is not None], float)
    k = ""
    if len(G):                                                   # chỉ nêu khớp mà mọi lần chạy có bù đều đổi cùng chiều, trên 15 %
        g, t = [f"J{j + 1}" for j in range(5) if (G[:, j] > 15).all()], [f"J{j + 1}" for j in range(5) if (G[:, j] < -15).all()]
        k = "\nTừng khớp: " + "; ".join(([f"giảm ở {', '.join(g)}"] if g else []) + ([f"tăng ở {', '.join(t)}"] if t else [])) if g or t else ""
    return ("Rung đầu bút: " if db else "Rung góc J1–J5: ") + "; ".join(c) + k


def ve_so_sanh(rows: Sequence[Dict[str, Any]], out_png: Optional[Path], dpi: int = 110) -> Any:
    import matplotlib
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from scipy.signal import welch

    with matplotlib.rc_context(CO):
        fig = Figure(figsize=(12, 8.6), layout="constrained"); FigureCanvasAgg(fig); fig.get_layout_engine().set(h_pad=0.03, hspace=0.0)
        n, ten, db = len(rows), _nhan(rows), all(r.get("rung_dau_but_um") is not None for r in rows)
        co_nen = all(r.get("nen_enc_mrad") for r in rows)
        fig.suptitle(ket_luan(rows), x=0.01, ha="left", fontsize=13)
        gs = fig.add_gridspec(2, 1, height_ratios=(1.0, 1.25))
        tren = gs[0].subgridspec(1, 3, width_ratios=(0.8, 1.35, 1.35)); duoi = gs[1].subgridspec(1, 2, width_ratios=(1.9, 1.0))
        J = np.arange(5)
        w = 0.8 / n

        # a) một số cho mỗi chế độ
        ax = fig.add_subplot(tren[0])
        for k, r in enumerate(rows):
            m = np.asarray(r["_chay"], bool)
            x = r["_dp"][m] if db else r["_f"][m][:, :5] * 1e3
            v = r["rung_dau_but_um"] if db else r["rung_enc_tong_mrad"]
            lo, hi = _khoang_rms(x, r["fs"])
            ax.bar(k, v, 0.65, color=_mau(r))
            if np.isfinite(lo):
                ax.errorbar(k, v, [[max(0, v - lo)], [max(0, hi - v)]], color="black", capsize=4, lw=1.2)
            ax.text(k, (hi if np.isfinite(hi) else v) * 1.03, f"{v:.1f}" if db else f"{v:.3f}", ha="center", va="bottom", fontsize=11)
        ax.set_xticks(range(n), [t.replace(" ", "\n", 1) for t in ten])
        ax.margins(y=0.14); ax.set_ylim(bottom=0)
        ax.set_ylabel("µm (RMS)" if db else "mrad (RMS)"); ax.set_title("a  Rung đầu bút" if db else "a  Rung góc J1–J5")

        # b, c) từng khớp
        for o, khoa, td, dv in ((1, "rung_enc_mrad", "b  Góc rung từng khớp", "mrad (RMS)"), (2, "van_toc_rung_mrad_s", "c  Vận tốc rung từng khớp", "mrad/s (RMS)")):
            ax = fig.add_subplot(tren[o])
            for k, r in enumerate(rows):
                ax.bar(J + (k - (n - 1) / 2) * w, np.asarray(r[khoa][:5]), w * 0.92, color=_mau(r), label=ten[k])
            if o == 1 and co_nen:
                nen = np.sqrt(np.mean([np.square(r["nen_enc_mrad"][:5]) for r in rows], axis=0))
                ax.hlines(nen, J - 0.44, J + 0.44, color="black", lw=1.4, ls=(0, (3, 2)), label="nền làm tròn của encoder")
            ax.set_xticks(J, [f"J{j + 1}" for j in J]); ax.set_ylabel(dv); ax.set_title(td); ax.grid(axis="y", alpha=0.3); ax.margins(y=0.1)
            if o == 1:
                ax.legend(frameon=False, loc="upper left")

        # d) theo thời gian, mỗi chế độ một dải, chung thang đo
        dai = duoi[0].subgridspec(n, 1, hspace=0.0); truoc = None
        ds = []
        for r in rows:
            c = np.asarray(r["_chay"], bool); i = np.flatnonzero(c); a, b = i[0], i[-1] + 1
            ds.append((np.arange(b - a) / r["fs"], np.linalg.norm(r["_dp"][a:b], axis=1) if db else np.linalg.norm(r["_f"][a:b, :5], axis=1) * 1e3))
        cao = max(y.max() for _, y in ds) * 1.08
        for k, (r, (t, y)) in enumerate(zip(rows, ds)):
            ax = fig.add_subplot(dai[k], sharex=truoc, sharey=truoc); truoc = truoc or ax
            ax.fill_between(t, y, color=_mau(r), lw=0.4, ec=_mau(r)); ax.set_ylim(0, cao); ax.set_xlim(0, max(tt[-1] for tt, _ in ds)); ax.grid(alpha=0.3)
            ax.text(0.995, 0.93, ten[k], transform=ax.transAxes, ha="right", va="top", color=_mau(r), fontweight="bold")
            if k == 0:
                ax.set_title("d  Độ lớn rung đầu bút theo thời gian" if db else "d  Độ lớn rung góc J1–J5 theo thời gian")
            if k < n - 1:
                ax.tick_params(labelbottom=False)
            if k == (n - 1) // 2:
                ax.set_ylabel("µm" if db else "mrad")
        ax.set_xlabel("thời gian từ lúc robot bắt đầu chạy (s)")

        # e) phổ trước khi lọc: thấy rung nằm ở tần số nào, và dải 5–40 Hz lấy phần nào
        ax = fig.add_subplot(duoi[1])
        for k, r in enumerate(rows):
            x = (r["_dp_tho"] if db else r["_q"][:, :5] * 1e3)[np.asarray(r["_chay"], bool)]
            if len(x) >= 256:
                f, p = welch(x, fs=r["fs"], nperseg=min(2048, len(x)), detrend="linear", axis=0)
                g = (f >= 2) & (f <= min(200.0, 0.45 * r["fs"]))
                ax.loglog(f[g], np.sqrt(p.sum(axis=1))[g], color=_mau(r), ls=NET.get(r["che_do"][0] if r["che_do"] else -1, ":"), lw=1.5, label=ten[k])
        ax.axvspan(5, 40, color="#FDE68A", alpha=0.45, lw=0)
        ax.set_xticks([2, 5, 10, 20, 40, 100, 200], ["2", "5", "10", "20", "40", "100", "200"])
        lo, hi = ax.get_ylim(); y = [m * 10.0 ** k for k in range(-6, 5) for m in (1, 2, 5) if lo <= m * 10.0 ** k <= hi]
        ax.set_yticks(y, [f"{v:g}" for v in y]); ax.minorticks_off(); ax.grid(alpha=0.3)
        ax.set_xlabel("tần số (Hz)"); ax.set_ylabel("µm/√Hz" if db else "mrad/√Hz")
        ax.set_title("e  Phổ trước khi lọc (nền vàng: 5–40 Hz)"); ax.legend(frameon=False, loc="lower left")
        if out_png is None:
            return fig
        out_png = Path(out_png); out_png.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(out_png, dpi=dpi)
        return out_png


def khop_doi_nhieu_nhat(rows: Sequence[Dict[str, Any]]) -> int:
    a = np.asarray([r["dau_but_tung_khop_um"][:5] if r.get("dau_but_tung_khop_um") else r["rung_enc_mrad"][:5] for r in rows])
    return int(np.argmax(np.ptp(a, axis=0)))


def ve_chuoi_tin_hieu(rows: Sequence[Dict[str, Any]], out_png: Optional[Path], khop: Optional[int] = None, dpi: int = 110) -> Any:
    """Cùng một khớp, từ góc encoder tới vận tốc rung, qua từng bước tính. Mỗi cột một chế độ, mỗi hàng chung thang đo."""
    import matplotlib
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    rows = [r for r in rows if r.get("_q_mm") is not None][:3]
    if not rows:
        return None
    j = khop_doi_nhieu_nhat(rows) if khop is None else int(khop)
    hang = (("1  Góc khớp đo được θ", "độ"), ("2  Vận tốc khớp dθ/dt", "độ/s"), ("3  Sai lệch e, chưa lọc", "mrad"),
            ("4  Góc rung, 5–40 Hz", "mrad"), ("5  Vận tốc rung", "mrad/s"))
    with matplotlib.rc_context(CO):
        fig = Figure(figsize=(12, 8.6), layout="constrained"); FigureCanvasAgg(fig)
        ax = fig.subplots(5, len(rows), sharex=True, sharey="row", squeeze=False)
        fig.suptitle(f"Từ góc encoder tới rung, khớp J{j + 1}", x=0.01, ha="left", fontsize=13)
        for c, (r, ten) in enumerate(zip(rows, _nhan(rows))):
            i = np.flatnonzero(np.asarray(r["_chay"], bool)); a, b = i[0], i[-1] + 1; fs = r["fs"]
            t = np.arange(b - a) / fs
            th = np.degrees(r["_q_mm"][a:b, j] + r["_q"][a:b, j])
            n = int(0.02 * fs); tv, vv = t[n // 2:-n // 2][: len(th) - n], (th[n:] - th[:-n]) / (n / fs)      # sai phân trên 20 ms
            for h, (x, y) in enumerate(((t, th), (tv, vv), (t, r["_q"][a:b, j] * 1e3), (t, r["_f"][a:b, j] * 1e3), (t, r["_v"][a:b, j] * 1e3))):
                o = ax[h, c]; o.plot(x, y, color=_mau(r), lw=0.8); o.grid(alpha=0.3)
                if c == 0:
                    o.set_title(hang[h][0]); o.set_ylabel(hang[h][1])
                if h >= 3:
                    v = (r["rung_enc_mrad"] if h == 3 else r["van_toc_rung_mrad_s"])[j]
                    o.set_title(f"RMS {v:.3f} mrad" if h == 3 else f"RMS {v:.2f} mrad/s", loc="right", color=_mau(r))
            ax[0, c].set_title(ten, loc="right", color=_mau(r), fontweight="bold")
            ax[4, c].set_xlabel("thời gian (s)")
        if out_png is None:
            return fig
        out_png = Path(out_png); out_png.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(out_png, dpi=dpi)
        return out_png
