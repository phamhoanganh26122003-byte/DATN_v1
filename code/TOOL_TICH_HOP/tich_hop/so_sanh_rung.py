"""So sanh rung KHONG / LQR / LQG (LQG = ban toi uu duy nhat, lqg_toi_uu) tren cung mot quy dao. 20-21/12/2026, Claude.

Yeu cau nguoi dung 20/12: rung = rung that thu qua 6 encoder; giam rung chi do LQR/LQG; hien du cac truong
hop (khong LQR/LQG, co LQR, co LQG) de so sanh. Chi mo phong (mo_phong_3_che_do, anh B nhu firmware);
robot thật: Tab 5 phân tích log encoder 1 kHz (du_lieu_robot.py).

Chi so:
- rung dau but > 5 Hz (mm): RMS cua sai so dau but loc thong cao Butterworth bac 4, luc but xuong.
- rung khâu từng khớp (mrad): RMS sai số góc của KHÂU (sau lò xo truyền động), lọc 5-40 Hz. Chỉ có trong mô phỏng.
- rung encoder từng khớp (mrad): cùng cách, đo ở ĐỘNG CƠ như robot thật. LQR/LQG cố ý cho động cơ lệch để giữ khâu đứng yên,
  nên số này có thể tăng ở J2-J5 trong khi khâu và đầu bút êm hơn (C55: không dùng nó để chấm trong mô phỏng nữa).
- sai so dau but RMS / max (mm); an toan: tu ngat, chu ky gioi han, bu du cuoi, v_motor / SAFE.
"""
from __future__ import annotations

import csv
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np
from scipy.signal import butter, sosfiltfilt, welch

# 21/12 (người dùng): tool chỉ giữ MỘT bản tối ưu mới nhất, so sánh 3 trường hợp KHÔNG / LQR / LQG.
# LQR, LQG = bản tối ưu duy nhất (lqg/lqg_toi_uu.py, C28): cùng luật K; LQR dùng trạng thái mô hình, LQG thêm Kalman.
CHE_DO_SO_SANH = ("KHÔNG", "LQR", "LQG")
MAU = {"KHÔNG": "#6b7280", "LQR": "#f59e0b", "LQG": "#16a34a"}


_SOS_HP = butter(4, 5, "hp", fs=1000, output="sos")
_SOS_BP = butter(4, [5, 40], "bandpass", fs=1000, output="sos")


def chi_so_rung(h: Dict[str, Any], chuoi: bool = False) -> Dict[str, Any]:
    """Rung đầu bút, từng khâu và từng encoder của một chế độ mô phỏng. `chuoi`: trả thêm tín hiệu theo thời gian."""
    pd = np.asarray(h["but_xuong"]).astype(bool)
    eh = np.linalg.norm(sosfiltfilt(_SOS_HP, np.asarray(h["tcp_error_mm"], float), axis=0), axis=1)
    qr = np.asarray(h["q_ref"], float)

    def loc(ten: str) -> np.ndarray:
        e = np.asarray(h[ten], float) - qr
        return sosfiltfilt(_SOS_BP, e - e[0], axis=0) * 1e3          # mrad

    enc, khau = loc("q_enc"), loc("q_load_sim")
    rms = lambda x: np.sqrt(np.mean(x ** 2, axis=0))
    o = {"rung_tcp_mm": float(np.sqrt(np.mean(eh[pd] ** 2))) if pd.any() else float("nan"), "rung_tcp_max_mm": float(eh.max()),
         "rung_khau_khop_mrad": rms(khau), "rung_enc_khop_mrad": rms(enc)}
    for k in ("khau", "enc"):
        o[f"rung_{k}_J1_5_mrad"] = float(np.sqrt(np.sum(o[f"rung_{k}_khop_mrad"][:5] ** 2)))
    if chuoi:
        o.update(_eh=eh, _enc=enc, _pd=pd)
    return o


def tinh_so_sanh(q_rad, t_s, gains, lqr_gains, *, but_xuong=None, vi_buoc=None, model="v461",
                 mass_scale: float = 1.0, k_scale: float = 1.0) -> Dict[str, Any]:
    from .lqg.mo_phong import mo_phong_3_che_do
    from .lqg.lqg_toi_uu import kw_mo_phong

    q = np.asarray(q_rad, float); t = np.asarray(t_s, float) - float(np.asarray(t_s)[0])
    kw = dict(gains=gains, lqr_gains=lqr_gains, seed=1, gioi_han_anh_b=True, but_xuong=but_xuong,
              mass_scale=mass_scale, k_scale=k_scale, model=model, luu_lich_su=True)
    if vi_buoc is not None:
        kw["vi_buoc"] = vi_buoc
    # 20/12 19:20: tiet kiem bo nho (may Windows bao "Unable to allocate" voi chuoi 62 s): moi lan mo phong
    # chi giu lich su cua che do can dung, tinh chi so ngay roi bo lich su; chuoi ve do thi rut con <= 20 000 diem.
    import gc
    nguon = {}
    # 21/12 C28: LQR va LQG deu la ban toi uu duy nhat (lqg_toi_uu): cung luat K; LQG them Kalman goc + van toc encoder.
    o = mo_phong_3_che_do(q, t, **kw_mo_phong(gains), **kw)
    nguon["KHÔNG"], nguon["LQR"], nguon["LQG"] = o["KHONG"], o["LQR"], o["LQG"]
    del o; gc.collect()
    kq: Dict[str, Any] = {"che_do": {}, "t_quy_dao_s": float(t[-1])}
    for ten in list(nguon):
        h = nguon.pop(ten)
        tt = np.asarray(h["t_s"], float) - float(h["t_s"][0])
        cs = chi_so_rung(h, chuoi=True)
        pd, rung_enc, eh = cs.pop("_pd"), cs.pop("_enc"), cs.pop("_eh")
        e = np.asarray(h["tcp_error_mm"], float)
        qr = np.asarray(h["q_ref"], float); qe = np.asarray(h["q_enc"], float)
        f, P = welch(rung_enc, fs=1000, nperseg=min(2048, len(rung_enc)), axis=0)
        m = h["metrics"]
        buoc = max(1, int(np.ceil(len(tt) / 20000)))          # chi rut gon chuoi de VE; chi so tinh tren du lieu day du
        kq["che_do"][ten] = {
            "t": tt[::buoc].copy(), "pd": pd[::buoc].copy(),
            "q_vao_rad": qr[::buoc].astype(np.float32), "q_ra_rad": qe[::buoc].astype(np.float32), "e_tcp_mm": np.linalg.norm(e, axis=1)[::buoc].astype(np.float32),
            "rung_tcp_mm_t": eh[::buoc].astype(np.float32),
            "rung_enc_mrad_t": rung_enc[::buoc].astype(np.float32), "pho_f": f, "pho_bien_do_mrad": np.sqrt(P * (f[1] - f[0])),
            **cs,
            "TCP_RMS_mm": float(m["TCP_RMS_mm"]), "TCP_max_mm": float(m["TCP_max_mm"]),
            "tu_ngat": int(m.get("so_lan_tu_ngat", 0)), "chu_ky_gioi_han": bool(m.get("chu_ky_gioi_han", False)),
            "bu_du_cuoi": int(m.get("inj_cuoi_abs_max", 0)), "v_motor_ratio": float(m.get("v_motor_ratio_safe_max", 0.0)),
        }
        del h, e, eh, qr, qe, rung_enc; gc.collect()
    b = kq["che_do"]["KHÔNG"]
    for ten, r in kq["che_do"].items():
        pc = lambda v, v0: 100.0 * (1.0 - v / v0) if v0 > 0 else 0.0
        r["giam_rung_tcp_%"] = pc(r["rung_tcp_mm"], b["rung_tcp_mm"])
        r["giam_rung_khau_%"] = pc(r["rung_khau_J1_5_mrad"], b["rung_khau_J1_5_mrad"])
        r["giam_rung_khau_khop_%"] = [pc(r["rung_khau_khop_mrad"][j], b["rung_khau_khop_mrad"][j]) for j in range(6)]
        r["giam_rung_enc_%"] = pc(r["rung_enc_J1_5_mrad"], b["rung_enc_J1_5_mrad"])
        r["giam_rung_enc_khop_%"] = [pc(r["rung_enc_khop_mrad"][j], b["rung_enc_khop_mrad"][j]) for j in range(6)]
        r["giam_TCP_RMS_%"] = pc(r["TCP_RMS_mm"], b["TCP_RMS_mm"])
        r["giam_TCP_max_%"] = pc(r["TCP_max_mm"], b["TCP_max_mm"])
    return kq


def bang_so_sanh(kq: Dict[str, Any]) -> List[Dict[str, Any]]:
    rows = []
    for ten in CHE_DO_SO_SANH:
        r = kq["che_do"][ten]
        row = {"che_do": ten,
               "rung_dau_but_5Hz_mm": round(r["rung_tcp_mm"], 4), "giam_rung_dau_but_%": round(r["giam_rung_tcp_%"], 1),
               "rung_khau_J1_5_mrad": round(r["rung_khau_J1_5_mrad"], 4), "giam_rung_khau_%": round(r["giam_rung_khau_%"], 1),
               "rung_encoder_J1_5_mrad": round(r["rung_enc_J1_5_mrad"], 4), "giam_rung_encoder_%": round(r["giam_rung_enc_%"], 1)}
        for k, ten_cot in (("khau", "khau"), ("enc", "encoder")):
            for j in range(6):
                row[f"{ten_cot}_J{j + 1}_mrad"] = round(float(r[f"rung_{k}_khop_mrad"][j]), 4)
                row[f"{ten_cot}_J{j + 1}_giam_%"] = round(float(r[f"giam_rung_{k}_khop_%"][j]), 1)
        row.update({"TCP_RMS_mm": round(r["TCP_RMS_mm"], 4), "giam_TCP_RMS_%": round(r["giam_TCP_RMS_%"], 1),
                    "TCP_max_mm": round(r["TCP_max_mm"], 4), "giam_TCP_max_%": round(r["giam_TCP_max_%"], 1),
                    "tu_ngat": r["tu_ngat"], "chu_ky_gioi_han": r["chu_ky_gioi_han"], "bu_du_cuoi": r["bu_du_cuoi"],
                    "v_motor_ratio_safe": round(r["v_motor_ratio"], 3)})
        rows.append(row)
    return rows


def ve_hinh(kq: Dict[str, Any], tieu_de: str = "") -> Dict[str, Any]:
    """2 Figure (matplotlib.figure.Figure): tổng quan KHÔNG / LQR / LQG và tín hiệu VÀO / RA 6 khớp."""
    from matplotlib.figure import Figure
    cd = kq["che_do"]; ds = CHE_DO_SO_SANH
    f1 = Figure(figsize=(13, 7.5), dpi=100)
    gs = f1.add_gridspec(2, 3)
    a_t, a_giam = f1.add_subplot(gs[0, :2]), f1.add_subplot(gs[0, 2])
    a_khau, a_enc, a_sai = (f1.add_subplot(gs[1, k]) for k in range(3))
    for ten in ds:
        day = 1.8 if ten == "LQR" else 0.6                          # LQR vẽ nét dày nằm dưới, để còn thấy khi LQG trùng lên
        a_t.plot(cd[ten]["t"], cd[ten]["rung_tcp_mm_t"], color=MAU[ten], lw=day, label=ten)
        a_sai.plot(cd[ten]["t"], cd[ten]["e_tcp_mm"], color=MAU[ten], lw=day, label=ten)
    a_t.set_title("Rung đầu bút trên 5 Hz theo thời gian"); a_t.set_xlabel("t (s)"); a_t.set_ylabel("mm")
    a_sai.set_title("Sai số đầu bút |ra − vào|"); a_sai.set_xlabel("t (s)"); a_sai.set_ylabel("mm")
    bo = (("giam_rung_tcp_%", "Rung\nđầu bút"), ("giam_rung_khau_%", "Rung khâu\nJ1–J5"), ("giam_TCP_RMS_%", "Sai số\nđầu bút"))
    x = np.arange(len(bo))
    for i, ten in enumerate(("LQR", "LQG")):
        v = [cd[ten][k] for k, _ in bo]
        for bb, vv in zip(a_giam.bar(x + (i - 0.5) * 0.38, v, 0.38, color=MAU[ten], label=ten), v):
            a_giam.annotate(f"{vv:.0f}", (bb.get_x() + bb.get_width() / 2, vv), ha="center", va="bottom" if vv >= 0 else "top", fontsize=9)
    a_giam.axhline(0, color="k", lw=0.6); a_giam.margins(y=0.15)
    a_giam.set_xticks(x); a_giam.set_xticklabels([t for _, t in bo]); a_giam.set_ylabel("% giảm so với KHÔNG"); a_giam.set_title("Mức giảm so với KHÔNG")
    w = 0.8 / len(ds); xj = np.arange(5)
    for ax, k, ten_bd in ((a_khau, "rung_khau_khop_mrad", "Rung tại từng KHÂU (cần giảm)"), (a_enc, "rung_enc_khop_mrad", "Rung tại ĐỘNG CƠ (encoder)")):
        for i, ten in enumerate(ds):
            ax.bar(xj + (i - (len(ds) - 1) / 2) * w, cd[ten][k][:5], w, color=MAU[ten], label=ten)
        ax.set_xticks(xj); ax.set_xticklabels([f"J{j + 1}" for j in range(5)]); ax.set_ylabel("mrad, 5–40 Hz"); ax.set_title(ten_bd)
        j6 = [float(cd[t][k][5]) for t in ds]
        ax.set_xlabel(f"J6 không bù: {j6[0]:.2f} mrad ở cả ba" if max(j6) - min(j6) < 0.01 else "J6 không bù: " + " / ".join(f"{v:.2f}" for v in j6) + " mrad", fontsize=8)
    ymax = max(a_khau.get_ylim()[1], a_enc.get_ylim()[1])
    for ax in (a_khau, a_enc):
        ax.set_ylim(0, ymax)                                       # cùng thang để so được khâu với động cơ
    for ax in (a_t, a_giam, a_khau, a_enc, a_sai):
        for h in ax.legend(fontsize=8).get_lines():
            h.set_linewidth(2.5)
        ax.grid(axis="y" if ax not in (a_t, a_sai) else "both", alpha=.3); ax.set_axisbelow(True)
    f1.suptitle(tieu_de or "So sánh KHÔNG / LQR / LQG (mô phỏng)"); f1.tight_layout()

    # Tín hiệu VÀO (góc khớp lệnh q_ref) và RA (góc đo tại encoder q_enc) của 6 khớp + sai số ra − vào
    f2 = Figure(figsize=(13, 12), dpi=100)
    ax2 = f2.subplots(6, 2, sharex=True)
    t0 = cd[ds[0]]["t"]
    for j in range(6):
        ax2[j, 0].plot(t0, np.degrees(cd[ds[0]]["q_vao_rad"][:, j]), color="k", lw=1.6, label="VÀO (lệnh)")
        for ten in ds:
            r = cd[ten]
            ax2[j, 0].plot(r["t"], np.degrees(r["q_ra_rad"][:, j]), color=MAU[ten], lw=0.7, ls="--", label=f"RA {ten}")
            e = (r["q_ra_rad"][:, j] - r["q_vao_rad"][:, j]) * 1e3
            ax2[j, 1].plot(r["t"], e - e[0], color=MAU[ten], lw=0.6,
                           label=f"{ten}: RMS {np.sqrt(np.mean((e - e[0]) ** 2)):.3f} mrad")
        ax2[j, 0].set_ylabel(f"J{j + 1} (°)"); ax2[j, 0].grid(alpha=.3)
        ax2[j, 1].set_ylabel(f"J{j + 1} ra−vào (mrad)"); ax2[j, 1].grid(alpha=.3)
        ax2[j, 1].legend(fontsize=6, ncol=3, loc="upper right")
    ax2[0, 0].legend(fontsize=7, ncol=4, loc="upper right")
    ax2[0, 0].set_title("Tín hiệu VÀO (góc lệnh) và RA (góc encoder)"); ax2[0, 1].set_title("Sai số RA − VÀO tại encoder")
    ax2[-1, 0].set_xlabel("t (s)"); ax2[-1, 1].set_xlabel("t (s)")
    f2.suptitle("Tín hiệu vào / ra 6 khớp — KHÔNG / LQR / LQG"); f2.tight_layout()
    return {"tong_quan": f1, "vao_ra": f2}


def luu_ket_qua(kq: Dict[str, Any], thu_muc, ten: str = "so_sanh", tieu_de: str = "") -> Dict[str, str]:
    p = Path(thu_muc); p.mkdir(parents=True, exist_ok=True)
    rows = bang_so_sanh(kq)
    pc = p / f"{ten}_bang.csv"
    with pc.open("w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    out = {"csv": str(pc)}
    for k, fig in ve_hinh(kq, tieu_de).items():
        fp = p / f"{ten}_{k}.png"; fig.savefig(fp, dpi=110); out[k] = str(fp)
    return out
