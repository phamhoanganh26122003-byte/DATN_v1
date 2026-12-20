"""So sanh rung KHONG / LQR / LQG (v461) / LQG ghep tren cung mot quy dao. 20/12/2026, Claude.

Yeu cau nguoi dung 20/12: rung = rung that thu qua 6 encoder; giam rung chi do LQR/LQG; hien du cac truong
hop (khong LQR/LQG, co LQR, co LQG) de so sanh. Chi mo phong (mo_phong_3_che_do, anh B nhu firmware);
tren robot that dung tich_hop/do_rung_encoder.py voi log encoder.

Chi so:
- rung dau but > 5 Hz (mm): RMS cua sai so dau but loc thong cao Butterworth bac 4, luc but xuong.
- rung encoder tung khop (mrad): RMS sai so goc encoder loc 5-40 Hz (do_rung_encoder.phan_tich); tong J1-J5.
- sai so dau but RMS / max (mm); an toan: tu ngat, chu ky gioi han, bu du cuoi, v_motor / SAFE.
"""
from __future__ import annotations

import csv
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np
from scipy.signal import butter, sosfiltfilt, welch

CHE_DO_SO_SANH = ("KHÔNG", "LQR v461", "LQG v461", "LQG ghép (mới)")
MAU = {"KHÔNG": "#9ca3af", "LQR v461": "#f59e0b", "LQG v461": "#8b5cf6", "LQG ghép (mới)": "#2563eb"}


def tinh_so_sanh(q_rad, t_s, gains, lqr_gains, *, but_xuong=None, vi_buoc=None, model="v461",
                 mass_scale: float = 1.0, k_scale: float = 1.0) -> Dict[str, Any]:
    from .do_rung_encoder import phan_tich
    from .lqg.lqg_ghep import tao, thiet_ke_ghep
    from .lqg.mo_phong import mo_phong_3_che_do
    from .lqg.xuat_lqg_ghep import Q_THIET_KE_DO

    q = np.asarray(q_rad, float); t = np.asarray(t_s, float) - float(np.asarray(t_s)[0])
    kw = dict(gains=gains, lqr_gains=lqr_gains, seed=1, gioi_han_anh_b=True, but_xuong=but_xuong,
              mass_scale=mass_scale, k_scale=k_scale, model=model, luu_lich_su=True)
    if vi_buoc is not None:
        kw["vi_buoc"] = vi_buoc
    # 20/12 19:20: tiet kiem bo nho (may Windows bao "Unable to allocate" voi chuoi 62 s): moi lan mo phong
    # chi giu lich su cua che do can dung, tinh chi so ngay roi bo lich su; chuoi ve do thi rut con <= 20 000 diem.
    import gc
    d = thiet_ke_ghep(np.radians(Q_THIET_KE_DO), delta_enc=gains["DELTA_ENC"], rw=1.0)
    nguon = {}
    o = mo_phong_3_che_do(q, t, **kw)
    nguon["KHÔNG"], nguon["LQR v461"], nguon["LQG v461"] = o["KHONG"], o["LQR"], o["LQG"]
    del o; gc.collect()
    og = mo_phong_3_che_do(q, t, tau_lqg_tham_chieu=True, lqg_ghep=tao(d, hyst=1.5), **kw)
    nguon["LQG ghép (mới)"] = og["LQG"]
    del og; gc.collect()
    sos_hp = butter(4, 5, "hp", fs=1000, output="sos")
    sos_bp = butter(4, [5, 40], "bandpass", fs=1000, output="sos")
    kq: Dict[str, Any] = {"che_do": {}, "t_quy_dao_s": float(t[-1])}
    for ten in list(nguon):
        h = nguon.pop(ten)
        tt = np.asarray(h["t_s"], float) - float(h["t_s"][0])
        pd = np.asarray(h["but_xuong"]).astype(bool)
        e = np.asarray(h["tcp_error_mm"], float)
        eh = sosfiltfilt(sos_hp, e, axis=0)
        qr = np.asarray(h["q_ref"], float); qe = np.asarray(h["q_enc"], float)
        eq = qe - qr; eq = eq - eq[0]
        rung_enc = sosfiltfilt(sos_bp, eq, axis=0) * 1e3          # mrad
        f, P = welch(rung_enc, fs=1000, nperseg=min(2048, len(rung_enc)), axis=0)
        pa = phan_tich(tt, qe, h["v_enc"], qr, tt)
        m = h["metrics"]
        buoc = max(1, int(np.ceil(len(tt) / 20000)))          # chi rut gon chuoi de VE; chi so tinh tren du lieu day du
        kq["che_do"][ten] = {
            "t": tt[::buoc].copy(), "pd": pd[::buoc].copy(), "e_tcp_mm": np.linalg.norm(e, axis=1)[::buoc].astype(np.float32),
            "rung_tcp_mm_t": np.linalg.norm(eh, axis=1)[::buoc].astype(np.float32),
            "rung_enc_mrad_t": rung_enc[::buoc].astype(np.float32), "pho_f": f, "pho_bien_do_mrad": np.sqrt(P * (f[1] - f[0])),
            "rung_tcp_mm": float(np.sqrt(np.mean(np.sum(eh[pd] ** 2, 1)))) if pd.any() else float("nan"),
            "rung_enc_khop_mrad": np.asarray(pa["rung_q_mrad"], float),
            "rung_enc_J1_5_mrad": float(np.sqrt(np.sum(np.asarray(pa["rung_q_mrad"])[:5] ** 2))),
            "TCP_RMS_mm": float(m["TCP_RMS_mm"]), "TCP_max_mm": float(m["TCP_max_mm"]),
            "tu_ngat": int(m.get("so_lan_tu_ngat", 0)), "chu_ky_gioi_han": bool(m.get("chu_ky_gioi_han", False)),
            "bu_du_cuoi": int(m.get("inj_cuoi_abs_max", 0)), "v_motor_ratio": float(m.get("v_motor_ratio_safe_max", 0.0)),
        }
        del h, e, eh, qr, qe, eq, rung_enc, pa; gc.collect()
    b = kq["che_do"]["KHÔNG"]
    for ten, r in kq["che_do"].items():
        pc = lambda v, v0: 100.0 * (1.0 - v / v0) if v0 > 0 else 0.0
        r["giam_rung_tcp_%"] = pc(r["rung_tcp_mm"], b["rung_tcp_mm"])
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
               "rung_encoder_J1_5_mrad": round(r["rung_enc_J1_5_mrad"], 4), "giam_rung_encoder_%": round(r["giam_rung_enc_%"], 1)}
        for j in range(6):
            row[f"J{j + 1}_mrad"] = round(float(r["rung_enc_khop_mrad"][j]), 4)
            row[f"J{j + 1}_giam_%"] = round(float(r["giam_rung_enc_khop_%"][j]), 1)
        row.update({"TCP_RMS_mm": round(r["TCP_RMS_mm"], 4), "giam_TCP_RMS_%": round(r["giam_TCP_RMS_%"], 1),
                    "TCP_max_mm": round(r["TCP_max_mm"], 4), "giam_TCP_max_%": round(r["giam_TCP_max_%"], 1),
                    "tu_ngat": r["tu_ngat"], "chu_ky_gioi_han": r["chu_ky_gioi_han"], "bu_du_cuoi": r["bu_du_cuoi"],
                    "v_motor_ratio_safe": round(r["v_motor_ratio"], 3)})
        rows.append(row)
    return rows


def ve_hinh(kq: Dict[str, Any], tieu_de: str = "") -> Dict[str, Any]:
    """Tra ve 3 Figure (matplotlib.figure.Figure, khong can pyplot): tong quan, rung tung encoder, pho rung."""
    from matplotlib.figure import Figure
    cd = kq["che_do"]
    f1 = Figure(figsize=(12, 7.5), dpi=100)
    ax = f1.subplots(2, 2)
    for ten in CHE_DO_SO_SANH:
        r = cd[ten]
        ax[0, 0].plot(r["t"], r["rung_tcp_mm_t"], color=MAU[ten], lw=0.6, label=ten)
    ax[0, 0].set_title("Rung đầu bút >5 Hz theo thời gian"); ax[0, 0].set_xlabel("t (s)"); ax[0, 0].set_ylabel("mm")
    ax[0, 0].legend(fontsize=7); ax[0, 0].grid(alpha=.3)
    x = np.arange(len(CHE_DO_SO_SANH))
    v1 = [cd[t]["giam_rung_tcp_%"] for t in CHE_DO_SO_SANH]; v2 = [cd[t]["giam_rung_enc_%"] for t in CHE_DO_SO_SANH]
    v3 = [cd[t]["giam_TCP_RMS_%"] for t in CHE_DO_SO_SANH]
    for k, (v, lab) in enumerate(((v1, "rung đầu bút >5 Hz"), (v2, "rung encoder J1–J5"), (v3, "sai số đầu bút RMS"))):
        bars = ax[0, 1].bar(x + (k - 1) * 0.27, v, 0.27, label=lab)
        for bb, vv in zip(bars, v):
            ax[0, 1].annotate(f"{vv:.0f}", (bb.get_x() + bb.get_width() / 2, vv), ha="center", va="bottom", fontsize=7)
    ax[0, 1].axhline(60, color="r", ls="--", lw=1); ax[0, 1].axhline(0, color="k", lw=0.6)
    ax[0, 1].set_xticks(x); ax[0, 1].set_xticklabels(CHE_DO_SO_SANH, fontsize=8); ax[0, 1].set_ylabel("% giảm so với KHÔNG")
    ax[0, 1].set_title("Mức giảm (đường đỏ = 60 %)"); ax[0, 1].legend(fontsize=7); ax[0, 1].grid(axis="y", alpha=.3)
    w = 0.2; xj = np.arange(6)
    for i, ten in enumerate(CHE_DO_SO_SANH):
        ax[1, 0].bar(xj + (i - 1.5) * w, cd[ten]["rung_enc_khop_mrad"], w, color=MAU[ten], label=ten)
    ax[1, 0].set_xticks(xj); ax[1, 0].set_xticklabels([f"J{j + 1}" for j in range(6)])
    ax[1, 0].set_ylabel("rung encoder 5–40 Hz (mrad)"); ax[1, 0].set_title("Rung tại 6 encoder"); ax[1, 0].legend(fontsize=7)
    ax[1, 0].grid(axis="y", alpha=.3)
    for ten in CHE_DO_SO_SANH:
        ax[1, 1].plot(cd[ten]["t"], cd[ten]["e_tcp_mm"], color=MAU[ten], lw=0.5, label=ten)
    ax[1, 1].set_title("Sai số đầu bút |e| theo thời gian"); ax[1, 1].set_xlabel("t (s)"); ax[1, 1].set_ylabel("mm")
    ax[1, 1].legend(fontsize=7); ax[1, 1].grid(alpha=.3)
    f1.suptitle(tieu_de or "So sánh KHÔNG / LQR / LQG (mô phỏng, ảnh B)"); f1.tight_layout()

    f2 = Figure(figsize=(12, 11), dpi=100)
    ax2 = f2.subplots(6, 1, sharex=True)
    for j in range(6):
        for ten in CHE_DO_SO_SANH:
            r = cd[ten]
            ax2[j].plot(r["t"], r["rung_enc_mrad_t"][:, j], color=MAU[ten], lw=0.5,
                        label=f"{ten}: {r['rung_enc_khop_mrad'][j]:.3f} mrad ({r['giam_rung_enc_khop_%'][j]:+.0f}%)")
        ax2[j].set_ylabel(f"J{j + 1} (mrad)"); ax2[j].grid(alpha=.3); ax2[j].legend(fontsize=6, ncol=4, loc="upper right")
    ax2[-1].set_xlabel("t (s)"); f2.suptitle("Rung tại từng encoder (sai số góc động cơ, lọc 5–40 Hz)"); f2.tight_layout()

    f3 = Figure(figsize=(12, 7), dpi=100)
    ax3 = f3.subplots(2, 3).ravel()
    for j in range(6):
        for ten in CHE_DO_SO_SANH:
            r = cd[ten]; m = (r["pho_f"] >= 5) & (r["pho_f"] <= 40)
            ax3[j].plot(r["pho_f"][m], r["pho_bien_do_mrad"][m, j], color=MAU[ten], lw=1, label=ten)
        ax3[j].set_title(f"Encoder khâu {j + 1}"); ax3[j].set_xlabel("Hz"); ax3[j].set_ylabel("biên độ rung (mrad)"); ax3[j].grid(alpha=.3)
    ax3[0].legend(fontsize=7); f3.suptitle("Phổ rung tại 6 encoder (5–40 Hz)"); f3.tight_layout()
    return {"tong_quan": f1, "rung_tung_encoder": f2, "pho_rung": f3}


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
