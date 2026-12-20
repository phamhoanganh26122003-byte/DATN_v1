"""Do rung THAT cua 6 khau tu log encoder va so sanh KHONG / LQR / LQG. 20/12/2026, Claude.

Muc dich (nguoi dung 20/12 10:43): thu rung that cua cac khau qua 6 encoder, sau do danh gia
LQR/LQG giam rung bao nhieu. Chi dung phan hoi (khong bu truoc).

Dau vao: CSV telemetry nhu `ilc_offline.doc_log_encoder` (t_us | t_ms | t_s, q_enc_1..6 rad,
v_enc_1..6 rad/s; cot tuy chon: mode, page, ap_dung). Moi lan chay = 1 file, cung quy dao, cung toc do.
Quy dao tham chieu (tuy chon nhung nen co): q_ref (n x 6 rad) + t_ref (s) - lay tu Excel/npz cua chu.

Dinh nghia "rung" (thong nhat cho mo phong va robot that):
  - e_q = q_enc - q_ref (neu co tham chieu) hoac chinh q_enc; e_v = v_enc - dq_ref/dt (hoac v_enc).
  - Loc thong dai Butterworth bac 4, 5..40 Hz (bo phan tre bam cham < 5 Hz va nhieu luong tu > 40 Hz).
  - Rung khop j = RMS(e_q loc) [mrad] va RMS(e_v loc) [rad/s]; rung tong = can bac hai tong binh phuong.
  - % giam = 100 * (1 - rung_che_do / rung_KHONG), cung quy dao.
  - Tan so dinh: dinh PSD Welch cua e_v trong 5..40 Hz.
Luu y vat ly: encoder v461 gan phia dong co (truoc hop so), nen do rung phia dong co; rung dau khau
chi suy ra qua mo hinh. Khong mo COM, khong chay robot trong module nay.
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path
from typing import Dict, Optional

import numpy as np
from scipy.signal import butter, sosfiltfilt, welch

F_THAP, F_CAO, FS = 5.0, 40.0, 1000.0


def doc_log(path) -> Dict[str, np.ndarray]:
    """Doc CSV encoder (bat ky che do). Tra t (s, bat dau 0, luoi 1 ms), q_enc, v_enc, mode."""
    with open(path, encoding="utf-8-sig", newline="") as f:
        rd = csv.DictReader(f)
        names = rd.fieldnames or []
        stamp = next((k for k in ("t_us", "t_ms", "t_s") if k in names), None)
        if not stamp:
            raise ValueError("Can cot t_us, t_ms hoac t_s")
        rows, modes = [], []
        for row in rd:
            if int(float(row.get("page", 0) or 0)) != 0:
                continue
            vec = []
            for k in ("q_enc", "v_enc"):
                v = json.loads(row[k]) if k in names else [row.get(f"{k}_{j}", row.get(f"{k}{j}")) for j in range(1, 7)]
                if len(v) != 6 or None in v:
                    raise ValueError("Can q_enc_1..6 (rad) va v_enc_1..6 (rad/s)")
                vec.extend(map(float, v))
            rows.append([float(row[stamp]), *vec])
            modes.append(int(float(row.get("mode", -1) or -1)))
    a = np.asarray(rows, float)
    if len(a) < 50 or not np.isfinite(a).all() or np.any(np.diff(a[:, 0]) <= 0):
        raise ValueError("Log qua ngan, thoi gian khong tang hoac co NaN")
    ts = (a[:, 0] - a[0, 0]) * {"t_us": 1e-6, "t_ms": 1e-3, "t_s": 1.0}[stamp]
    grid = np.arange(0.0, ts[-1] + 1e-9, 1.0 / FS)
    y = np.column_stack([np.interp(grid, ts, c) for c in a[:, 1:].T])
    m = sorted(set(modes))
    return {"t": grid, "q_enc": y[:, :6], "v_enc": y[:, 6:], "mode": m[0] if len(m) == 1 else -1}


def phan_tich(t, q_enc, v_enc, q_ref=None, t_ref=None, *, f_thap=F_THAP, f_cao=F_CAO) -> Dict:
    """Rung tung khop + tong. q_ref/t_ref: quy dao lenh (rad, s) de tru phan chuyen dong mong muon."""
    t = np.asarray(t, float); q = np.asarray(q_enc, float); v = np.asarray(v_enc, float)
    if q_ref is not None:
        tr = np.asarray(t_ref, float) - float(np.asarray(t_ref)[0])
        qr = np.column_stack([np.interp(t, tr, np.asarray(q_ref)[:, j]) for j in range(6)])
        eq = q - qr - (q[0] - qr[0])
        ev = v - np.gradient(qr, t, axis=0)
    else:
        eq, ev = q - q[0], v
    sos = butter(4, [f_thap, f_cao], "bandpass", fs=FS, output="sos")
    eqf, evf = sosfiltfilt(sos, eq, axis=0), sosfiltfilt(sos, ev, axis=0)
    rq = np.sqrt(np.mean(eqf ** 2, axis=0)) * 1e3
    rv = np.sqrt(np.mean(evf ** 2, axis=0))
    f, P = welch(ev, fs=FS, nperseg=min(1024, len(ev)), axis=0)
    band = (f >= f_thap) & (f <= f_cao)
    fpk = f[band][np.argmax(P[band], axis=0)]
    return {"rung_q_mrad": rq, "rung_v_rad_s": rv, "tong_q_mrad": float(np.sqrt(np.sum(rq ** 2))),
            "tong_v_rad_s": float(np.sqrt(np.sum(rv ** 2))), "f_dinh_hz": fpk, "thoi_gian_s": float(t[-1])}


def so_sanh(kq: Dict[str, Dict]) -> Dict[str, Dict]:
    """kq = {'KHONG': phan_tich(...), 'LQR': ..., 'LQG': ...} -> % giam tung khop va tong."""
    b = kq["KHONG"]
    out = {}
    for ten, r in kq.items():
        out[ten] = {
            "giam_q_khop_%": 100 * (1 - r["rung_q_mrad"] / np.maximum(b["rung_q_mrad"], 1e-12)),
            "giam_v_khop_%": 100 * (1 - r["rung_v_rad_s"] / np.maximum(b["rung_v_rad_s"], 1e-12)),
            "giam_q_tong_%": 100 * (1 - r["tong_q_mrad"] / max(b["tong_q_mrad"], 1e-12)),
            "giam_v_tong_%": 100 * (1 - r["tong_v_rad_s"] / max(b["tong_v_rad_s"], 1e-12)),
        }
    return out


def bao_cao(kq: Dict[str, Dict], path_md) -> str:
    ss = so_sanh(kq)
    L = ["# Rung đo từ 6 encoder (dải 5–40 Hz)", "",
         "| Chế độ | J1 | J2 | J3 | J4 | J5 | J6 | Tổng e_q (mrad) | Giảm e_q | Tổng e_v (rad/s) | Giảm e_v |",
         "|---|---|---|---|---|---|---|---|---|---|---|"]
    for ten, r in kq.items():
        s = ss[ten]
        L.append(f"| {ten} | " + " | ".join(f"{x:.3f}" for x in r["rung_q_mrad"]) +
                 f" | {r['tong_q_mrad']:.3f} | {s['giam_q_tong_%']:.1f} % | {r['tong_v_rad_s']:.4f} | {s['giam_v_tong_%']:.1f} % |")
    L += ["", "Ô J1..J6 = RMS e_q đã lọc (mrad). Tần số đỉnh e_v (Hz): " +
          "; ".join(f"{k}: " + ", ".join(f"{x:.1f}" for x in v["f_dinh_hz"]) for k, v in kq.items())]
    txt = "\n".join(L) + "\n"
    Path(path_md).write_text(txt, encoding="utf-8")
    return txt


if __name__ == "__main__":
    # python -m tich_hop.do_rung_encoder ra.md quy_dao.npz(q,t) KHONG=log0.csv LQR=log1.csv LQG=log2.csv
    ra, ref = sys.argv[1], sys.argv[2]
    z = np.load(ref) if ref != "-" else None
    kq = {}
    for a in sys.argv[3:]:
        ten, p = a.split("=", 1)
        d = doc_log(p)
        kq[ten] = phan_tich(d["t"], d["q_enc"], d["v_enc"], None if z is None else z["q"], None if z is None else z["t"])
    print(bao_cao(kq, ra))
