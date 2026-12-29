"""Các hình riêng của hồ sơ kết quả (C60, 24/12/2026). Chỉ vẽ số đo từ log robot thật."""
from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Sequence, Tuple

import numpy as np

from .ve_rung import CO, DO, MAU, NET, _mau, _nhan, _ten


def _hinh(cao: float, rong: float = 12.0) -> Any:
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    f = Figure(figsize=(rong, cao), layout="constrained"); FigureCanvasAgg(f)
    return f


def _doan(r: Dict[str, Any]) -> Tuple[int, int, np.ndarray]:
    i = np.flatnonzero(np.asarray(r["_chay"], bool)); a, b = int(i[0]), int(i[-1]) + 1
    return a, b, np.arange(b - a) / r["fs"]


def _bu(r: Dict[str, Any]) -> np.ndarray:
    """Xung bù tại từng mẫu 1 kHz (STM32 gửi mỗi khung 7 mẫu một giá trị)."""
    k = np.clip(np.searchsorted(r["_t_bu"], r["_t"], side="right") - 1, 0, len(r["_bu"]) - 1)
    return np.asarray(r["_bu"], float)[k]


def ve_lap_lai(nhom: Dict[str, List[Dict[str, Any]]], ra: Path) -> bool:
    """Mỗi chấm là một lần chạy. Chỉ vẽ khi có chế độ chạy từ 2 lần."""
    import matplotlib
    if max((len(v) for v in nhom.values()), default=0) < 2:
        return False
    with matplotlib.rc_context(CO):
        fig = _hinh(4.6); ax = fig.subplots(1, 2, width_ratios=(1, 1.8)); cd = [c for c in ("KHÔNG", "LQR", "LQG cũ") if c in nhom]
        w = 0.8 / len(cd)
        for k, c in enumerate(cd):
            rs = nhom[c]; mau = _mau(rs[0]); y = np.array([r["rung_enc_tong_mrad"] for r in rs]) * DO
            x = k + (np.linspace(-0.16, 0.16, len(y)) if len(y) > 1 else np.zeros(1))
            ax[0].scatter(x, y, s=42, color=mau, zorder=3); ax[0].hlines(y.mean(), k - 0.3, k + 0.3, color="black", lw=1.6, zorder=2)
            ax[0].text(k + 0.33, y.mean(), f"{y.mean():.4f}°", va="center", ha="left")
            for j in range(5):
                v = np.array([r["rung_enc_mrad"][j] for r in rs]) * DO; xj = j + (k - (len(cd) - 1) / 2) * w
                ax[1].bar(xj, v.mean(), w * 0.9, color=mau, alpha=0.45, label=f"{_ten(rs[0])}, {len(rs)} lần" if j == 0 else None)
                ax[1].scatter(xj + np.linspace(-0.25, 0.25, len(v)) * w if len(v) > 1 else [xj], v, s=16, color=mau, edgecolor="black", lw=0.5, zorder=3)
        ax[0].set_xticks(range(len(cd)), [_ten(nhom[c][0]) for c in cd]); ax[0].set_xlim(-0.6, len(cd) - 0.3); ax[0].set_ylim(bottom=0); ax[0].margins(y=0.15)
        ax[0].set_ylim(top=ax[0].get_ylim()[1] * 1.08); ax[0].set_ylabel("độ (RMS)"); ax[0].set_title("a  Rung góc gộp J1–J5, mỗi chấm một lần")
        ax[1].set_xticks(range(5), [f"J{j + 1}" for j in range(5)]); ax[1].set_ylabel("độ (RMS)"); ax[1].set_title("b  Góc rung từng khớp"); ax[1].legend(frameon=False)
        for o in ax:
            o.grid(axis="y", alpha=0.3)
        fig.savefig(ra, dpi=110)
    return True


def ve_bam_goc(rows: Sequence[Dict[str, Any]], ra: Path) -> bool:
    """Góc mong muốn và góc thực tế của 6 khớp, kèm sai lệch."""
    import matplotlib
    rows = [r for r in rows if r.get("_q_mm") is not None]
    if not rows:
        return False
    with matplotlib.rc_context({**CO, "font.size": 10, "axes.titlesize": 10, "axes.labelsize": 10}):
        n = len(rows); fig = _hinh(12.5); ax = fig.subplots(6, 1 + n, sharex=True, squeeze=False)
        for j in range(6):
            r = rows[0]; a, b, t = _doan(r)
            ax[j, 0].plot(t, np.degrees(r["_q_mm"][a:b, j]), color="black", lw=1.6, label="mong muốn")
            ax[j, 0].plot(t, np.degrees(r["_q_mm"][a:b, j] + r["_q"][a:b, j]), color="#E69F00", lw=0.9, ls=(0, (4, 3)), label="thực tế (encoder)")
            ax[j, 0].set_ylabel(f"J{j + 1} (độ)")
            lon = max(np.abs(x["_q"][np.asarray(x["_chay"], bool), j]).max() for x in rows) * 1.05 * 180 / np.pi or 1.0
            for k, (r, ten) in enumerate(zip(rows, _nhan(rows)), 1):
                a, b, t = _doan(r); ax[j, k].plot(t, np.degrees(r["_q"][a:b, j]), color=_mau(r), lw=0.7); ax[j, k].set_ylim(-lon, lon)
                if j == 0:
                    ax[j, k].set_title(f"Sai lệch, {ten} (độ)")
        ax[0, 0].set_title(f"Góc khớp, {_nhan(rows)[0]}"); ax[0, 0].legend(frameon=False, fontsize=9)
        for o in ax.flat:
            o.grid(alpha=0.3)
        for o in ax[-1]:
            o.set_xlabel("thời gian (s)")
        fig.savefig(ra, dpi=110)
    return True


def ve_xung_bu(rows: Sequence[Dict[str, Any]], ra: Path) -> bool:
    import matplotlib
    rows = [r for r in rows if r.get("co_bu") and r.get("_bu") is not None]
    if not rows:
        return False
    with matplotlib.rc_context(CO):
        fig = _hinh(9.0); ax = fig.subplots(5, len(rows), sharex=True, sharey="row", squeeze=False)
        for k, (r, ten) in enumerate(zip(rows, _nhan(rows))):
            a, b, t = _doan(r); u = _bu(r)[a:b] * np.degrees(r["_dq"])
            for j in range(5):
                ax[j, k].step(t, u[:, j], where="post", color=_mau(r), lw=0.8); ax[j, k].grid(alpha=0.3)
                ax[j, k].set_title(f"lớn nhất {np.abs(u[:, j]).max():.3f}°", loc="right", fontsize=10)
                if k == 0:
                    ax[j, k].set_ylabel(f"J{j + 1} (độ)")
            ax[0, k].set_title(ten, color=_mau(r), fontweight="bold"); ax[-1, k].set_xlabel("thời gian (s)")
        fig.savefig(ra, dpi=110)
    return True


def ve_duong_but(rows: Sequence[Dict[str, Any]], ra: Path) -> bool:
    """Nét chữ nhìn từ trên xuống, tô màu theo độ lớn rung góc J1–J5: rung nằm ở đoạn nào của chữ."""
    import matplotlib
    from ..dung_chung.chuan_he_truc import fk_dau_but
    rows = [r for r in rows if r.get("_q_mm") is not None]
    if not rows:
        return False
    with matplotlib.rc_context(CO):
        fig = _hinh(3.9); ax = np.atleast_1d(fig.subplots(1, len(rows), sharex=True, sharey=True)); du = []
        for r in rows:
            m = np.asarray(r["_viet"], bool); k = max(1, int(m.sum() // 4000)); i = np.flatnonzero(m)[::k]
            P = fk_dau_but(r["_q_mm"][i], d_mm=(134.0, 0.0, 0.0, 373.0, 0.0, float(r.get("d6_mm", 258.0))))[1]; d = np.degrees(np.linalg.norm(r["_f"][:, :5], axis=1)); d = np.convolve(d ** 2, np.ones(50) / 50, "same")[i] ** 0.5
            du.append((-P[:, 1], -P[:, 0], d))
        x0, y0 = min(x.min() for x, _, _ in du), min(y.min() for _, y, _ in du); vm = max(np.percentile(d, 99.5) for _, _, d in du)
        for o, r, ten, (x, y, d) in zip(ax, rows, _nhan(rows), du):
            s = o.scatter(x - x0, y - y0, c=d, s=9, cmap="viridis", vmin=0, vmax=vm, lw=0); o.set_aspect("equal"); o.grid(alpha=0.3)
            o.set_title(ten, color=_mau(r), fontweight="bold"); o.set_xlabel("mm"); o.margins(0.06)
        ax[0].set_ylabel("mm"); fig.colorbar(s, ax=list(ax), label="rung góc J1–J5 (độ, RMS trên 50 ms)", shrink=0.75)
        fig.savefig(ra, dpi=110)
    return True


def ve_pho_tung_khop(rows: Sequence[Dict[str, Any]], ra: Path) -> bool:
    import matplotlib
    from scipy.signal import welch
    with matplotlib.rc_context(CO):
        fig = _hinh(7.0); ax = fig.subplots(2, 3)
        for j, o in enumerate(ax.flat[:5]):
            for r, ten in zip(rows, _nhan(rows)):
                x = np.degrees(r["_q"][np.asarray(r["_chay"], bool), j])
                f, p = welch(x, fs=r["fs"], nperseg=min(2048, len(x)), detrend="linear"); g = (f >= 2) & (f <= 200)
                o.loglog(f[g], np.sqrt(np.maximum(p[g], 1e-20)), color=_mau(r), lw=1.3, ls=NET.get(r["che_do"][0] if r["che_do"] else -1, ":"), label=ten)
            o.axvspan(5, 40, color="#FDE68A", alpha=0.45, lw=0); o.set_xticks([2, 5, 10, 20, 40, 100, 200], ["2", "5", "10", "20", "40", "100", "200"]); o.minorticks_off()
            o.set_title(f"J{j + 1}"); o.grid(alpha=0.3); o.set_xlabel("tần số (Hz)")
        ax[0, 0].set_ylabel("độ/√Hz"); ax[1, 0].set_ylabel("độ/√Hz")
        ax[1, 2].axis("off"); ax[1, 2].legend(*ax[0, 0].get_legend_handles_labels(), loc="center left", frameon=False, title="Nền vàng: 5–40 Hz")
        fig.savefig(ra, dpi=110)
    return True


def ve_mot_lan_file(r: Dict[str, Any], ra: Path) -> bool:
    """Một lần chạy: mỗi hàng một khớp, trục dọc riêng (J6 có 1 xung = 0,09° nên không vẽ chung được với khớp khác)."""
    import matplotlib
    with matplotlib.rc_context({**CO, "font.size": 9, "axes.titlesize": 10, "axes.labelsize": 9, "xtick.labelsize": 8, "ytick.labelsize": 8}):
        co = bool(r.get("co_bu")); fig = _hinh(8.4); ax = fig.subplots(6, 2 + co, sharex=True, squeeze=False); a, b, t = _doan(r); mau = _mau(r)
        cot = [("Sai lệch, chưa lọc (độ)", np.degrees(r["_q"][a:b])), ("Góc rung 5–40 Hz (độ)", np.degrees(r["_f"][a:b]))] + ([("Góc bù (độ)", _bu(r)[a:b] * np.degrees(r["_dq"]))] if co else [])
        for k, (ten, x) in enumerate(cot):
            ax[0, k].set_title(ten)
            for j in range(6):
                ax[j, k].plot(t, x[:, j], color=mau, lw=0.6); ax[j, k].grid(alpha=0.3)
                if k == 1:
                    ax[j, k].text(0.995, 0.97, f"RMS {np.sqrt(np.mean(x[:, j] ** 2)):.4f}°", transform=ax[j, k].transAxes, ha="right", va="top", bbox=dict(fc="white", ec="none", alpha=0.8, pad=1))
            ax[-1, k].set_xlabel("thời gian (s)")
        for j in range(6):
            ax[j, 0].set_ylabel(f"J{j + 1}")
        fig.savefig(ra, dpi=100)
    return True
