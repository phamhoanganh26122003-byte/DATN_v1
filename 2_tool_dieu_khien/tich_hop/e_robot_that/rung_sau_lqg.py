"""Rung đầu ra sau khi qua LQG, tính trên một log robot thật.

Đầu vào là encoder 1 kHz ghi được khi robot chạy (không phải tín hiệu tự tạo):
    log Chạy thường   lệch encoder chính là lệch khi chưa bù
    log Chạy LQG      tính lại xung bù robot đã phát (cùng phép tính với STM32), trừ đi thì ra lệch khi chưa bù
Đưa lệch đó qua vòng LQG với K, L của bộ số đang thử (cả 6 khớp, đúng từng xung như mã C) rồi đổi ra đầu bút bằng Jacobian:
    rung đầu bút (µm) = J(q) · [lệch encoder so với đường chữ gốc, lọc 5–40 Hz]
    lệch chậm khỏi quỹ đạo (µm) = J(q) · [lệch encoder so với chỗ khớp phải tới, dưới 5 Hz], tính riêng từng khớp
Khớp 1, 5: phần khử gợn có sẵn trong firmware không tính lại ở đây, chỉ tính phần LQG.
Giới hạn: encoder ở động cơ, nên phần rung ở khâu và ở bút mà động cơ không thấy thì không có ở đây. Động cơ coi là làm theo xung bù sau T ms (khớp 1, 6: driver làm mượt lệnh 40 ms; khớp 1 có thêm cánh tay lắc 3,5–6 Hz giật lại).
"""
from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from ..d_lqr_lqg import lqg_phan_lech as G
from . import du_lieu_robot as DL

MAU_KHUNG = 7                                                # khung 0x97: 7 mẫu encoder; xung bù ghi kèm là của mẫu cuối (kiểm trên log 29/12: lệch nhỏ nhất ở đó)
LECH_U_MAX = 1.5                                             # xung RMS: xung bù tính lại lệch xung bù robot báo quá mức này thì log không phải chạy bằng bộ số đó


def _duong(meta: Dict[str, Any], dq: np.ndarray) -> Optional[Tuple[Any, Any, float]]:
    """(đường lệnh, phần u của tool) theo giây, đơn vị xung; None nếu log không ghi lịch."""
    from scipy.interpolate import CubicSpline

    g = meta.get("duong_goc") or meta.get("lich_excel")
    if not g or np.ndim(g.get("nut_ms")) != 0:
        return None
    q = np.asarray(g["goc_do_x1e5"], float) * 1e-5; b = np.asarray(g["phan_bu_do_x1e5"], float) * 1e-5 if g.get("phan_bu_do_x1e5") else np.zeros_like(q)
    t = np.arange(len(q)) * float(g["nut_ms"]) / 1e3; f = lambda x: CubicSpline(t, np.radians(x) / dq, bc_type="clamped"); return f(q + b), f(b), float(t[-1])


def _ti_le_gio(P: Any, cuoi: float, t: np.ndarray, x: np.ndarray) -> float:
    """Lịch chạy bằng đồng hồ phát xung, log ghi bằng đồng hồ 1 ms; hai đồng hồ lệch nhau cỡ 0,07 % (chữ dài 55 s lệch hơn 40 ms). Trả số giây lịch trên một giây log,
    tìm từ xung lệnh trong STATUS x (xung) bằng bình phương nhỏ nhất Gauss–Newton: x(t) = P(a·t − s)."""
    k = slice(0, max(len(t) - 1000, 2), 3); u, y = t[k] - t[0], x[k, 1:5]; a, s, dP = 1.0, 0.0, P.derivative()
    for lan in range(14):
        g = np.clip(a * u - s, 0, cuoi); d, v = y - P(g)[:, 1:5], dP(g)[:, 1:5]
        if lan == 8:                                         # chạy dở dang (bấm STOP) thì đoạn cuối không còn theo lịch: bỏ các mẫu lệch quá xa rồi khớp lại
            tot = np.abs(d).max(1); giu = tot <= 6 * np.median(tot) + 5; u, y, d, v = u[giu], y[giu], d[giu], v[giu]
        vv, vd = (v * v).sum(1), (v * d).sum(1); M = np.array([[(vv * u * u).sum(), -(vv * u).sum()], [-(vv * u).sum(), vv.sum()]])
        da, ds = np.linalg.solve(M + 1e-9 * np.trace(M) * np.eye(2), [(vd * u).sum(), -vd.sum()]); a, s = a + da, s + ds
    return float(a) if abs(a - 1) < 3e-3 else 1.0


def _gio_bat_dau(P: Any, cuoi: float, t: np.ndarray, e4: np.ndarray, a: float) -> float:
    """Giây (tính từ mẫu đầu của t) STM32 bắt đầu phát lịch. Khung log dài 7 ms nên cờ "đang phát" chỉ cho biết tới 7 ms. Lấy chính xác hơn bằng gợn bước khớp 4: gợn chỉ phụ thuộc
    vị trí trục (chu kỳ 80 xung), giờ đúng là giờ làm lệch encoder khớp với gợn nhất. Khớp 4 đi quá ít thì lấy giữa khung."""
    tot, gio = -1.0, -3.5e-3; y = DL._bandpass(e4, DL.FS_TLM)
    for s in np.arange(-7.0, 1.01, 0.5) * 1e-3:
        X = P(np.clip((t - t[0] - s) * a, 0, cuoi))[:, 3]; v = np.abs(np.gradient(X)); w = (v > .03) & (v < 3.2)
        if w.sum() < 2000:
            return gio
        p = 2 * np.pi * (X[w] + e4[w]) / 80; A = np.stack([np.cos(p), np.sin(p), np.cos(2 * p), np.sin(2 * p)], 1); du = y[w] - A @ np.linalg.lstsq(A, y[w], rcond=None)[0]; r = 1 - np.var(du) / max(np.var(y[w]), 1e-12)
        if r > tot:
            tot, gio = r, float(s)
    return gio


def dung_duoc(path: Path) -> str:
    """Lý do không dùng được log này; rỗng là được. Chỉ đọc dòng đầu nên nhanh."""
    import json

    try:
        with Path(path).open(encoding="utf-8") as f:
            m = json.loads(f.readline())
    except (OSError, ValueError) as exc:
        return f"không đọc được: {exc}"
    if "TAY" in str(m.get("nhan", "")).upper() or not (m.get("duong_goc") or m.get("lich_excel")):
        return "log không ghi lịch chạy (chạy tay hoặc bản cũ)"
    return "" if m.get("che_do") in (0, 4) else "log chạy chế độ LQR cũ, hoặc không ghi chế độ"


def _bo_cua_log(m: Dict[str, Any], so_hieu: Optional[int]) -> Dict[str, Tuple[float, ...]]:
    """Bộ số ghi trong log, phần không ghi lấy theo bản firmware đã chạy (số hiệu robot báo về). Log ghi bộ trong mã trên máy: chưa NẠP bộ đó thì tin số hiệu robot báo."""
    ghi = {x: tuple(y) for x, y in (m.get("bo_kl") or {}).items()}
    if m.get("bo_kl_chua_nap") or (so_hieu != DL.SO_HIEU_LQG and ghi and any(so_hieu != h and all(np.allclose(y, b[x]) for x, y in ghi.items()) for h, b in ((DL.SO_HIEU_LQG, G.THAM_SO), (DL.SO_HIEU_C115, G.C115), (DL.SO_HIEU_C114, G.C114)))):
        ghi = {}
    return {**(G.C115 if so_hieu == DL.SO_HIEU_C115 else G.C114 if so_hieu == DL.SO_HIEU_C114 else G.C105 if so_hieu == DL.SO_HIEU_C105 else G.C106 if so_hieu == DL.SO_HIEU_C106 else G.C107 if so_hieu == DL.SO_HIEU_C107 else G.C112 if so_hieu in (DL.SO_HIEU_C113, DL.SO_HIEU_C112) else G.C111 if so_hieu == DL.SO_HIEU_C111 else G.C110 if so_hieu == DL.SO_HIEU_C110 else G.C108 if so_hieu in (DL.SO_HIEU_C108, DL.SO_HIEU_C109) else G.THAM_SO), **ghi}


def lay_log(path: Path) -> Dict[str, Any]:
    """Đọc một log và chuẩn bị số liệu. Log LQG phải biết bộ số lúc chạy: thử bộ ghi trong log, bộ trong file .h, rồi bộ C105; bộ nào tính lại ra đúng xung bù robot báo thì dùng."""
    r = DL.phan_tich_log(Path(path)); m = DL.doc_log(Path(path))["meta"]
    if "_q_mm" not in r or "_viet" not in r:
        raise ValueError("log không đủ khung 1 kHz hoặc STATUS")
    c = np.flatnonzero(r["_chay"]); k = slice(int(c[0]), int(c[-1]) + 1); dq = r["_dq"]; d = _duong(m, dq)
    if d is None:
        raise ValueError("log không ghi lịch chạy")
    P, B, cuoi = d; t = r["_t"][k]; e = r["_e"][k].astype(float); lqg = 4 in r["che_do"]
    if r["_nhay_moc"]:
        raise ValueError("robot lấy lại mốc encoder giữa bài, không dùng được log này")
    a = _ti_le_gio(P, cuoi, t, r["_q_mm"][k] / dq); s = _gio_bat_dau(P, cuoi, t, e[:, 3], a); tt = np.clip((t - t[0] - s) * a, 0, cuoi); X = P(tt); u0 = B(tt)
    z: Dict[str, Any] = {"file": str(path), "ten": str(m.get("chuoi", "")), "luc": str(m.get("bat_dau", "")), "lqg": lqg, "co_u_tool": bool(np.abs(u0).max() > 0), "t": t - t[0], "ti_le_gio": a, "e": e, "X": X, "u0": u0, "dq": dq, "viet": r["_viet"][k],
                         "J": DL._jacobian_dau_but(r["_q_mm"][k], d_mm=(134.0, 0.0, 0.0, 373.0, 0.0, r["d6_mm"])), "ngat": r["ngat"], "da_bu": {}, "lech_u": {}}
    z["d"] = {j: e[:, j] for j in G.KHOP}; z["tam"] = np.linalg.norm(z["J"][:, :2, 0], axis=1)      # tầm với của bút tính từ trục khớp 1, mm: quyết định cánh tay lắc nhanh hay chậm
    if lqg:
        if not r["so_hieu_lqg"]:
            raise ValueError("log LQG này chạy firmware trước C105, không cùng bộ LQG")
        i = np.rint((r["_t_bu"] - t[0]) * DL.FS_TLM).astype(int) + MAU_KHUNG - 1; co = (i >= 0) & (i < len(t)); cu = r["so_hieu_lqg"] == DL.SO_HIEU_C105; thu = [_bo_cua_log(m, r["so_hieu_lqg"])] + ([G.C105] if cu else [G.doc_h(), G.THAM_SO, G.C115, G.C114, G.C112, G.C111, G.C110, G.C108, G.C107])
        z["da_bu"] = {j: G.ma_sat_da_bu(X[:, j], j) for j in ((1,) if cu else range(5))}      # C105 chỉ trừ ma sát ở khớp 2
        tot: Any = (np.inf, None, None, None)
        for ts in thu:                                       # mọi khớp phải cùng một bộ
            ra = {}
            for j in G.KHOP:
                moc = np.full(len(t), np.nan); moc[i[co]] = r["_bu"][co, j]; ra[j] = G.nhieu_ngoai(e[:, j], X[:, j], j, ts, moc, z["da_bu"].get(j), z["tam"])
            le = max(x[2] for x in ra.values())
            if le < tot[0] - 1e-9:
                tot = (le, {j: x[0] for j, x in ra.items()}, ts, {j: x[2] for j, x in ra.items()})
            if le <= LECH_U_MAX:                             # đúng bộ thì thôi, không thử bộ khác
                break
        le, d0, ts, tung = tot
        if le > LECH_U_MAX:
            raise ValueError(f"log này chạy bộ số khác (khớp {max(tung, key=tung.get) + 1}: xung bù tính lại lệch {le:.1f} xung mỗi khung). Dùng log Chạy thường thì không cần biết bộ số")
        z["d"], z["lech_u"], z["bo_chay"] = d0, tung, ts
    return z


def lech_cham(z: Dict[str, Any], e: np.ndarray) -> np.ndarray:
    """Khớp 1..5 lệch chậm khỏi quỹ đạo bao nhiêu lúc viết: µm ở đầu bút, RMS, dưới 5 Hz. Chỗ khớp phải tới = vị trí lệnh sau độ chậm bình thường của driver, bỏ phần tool cố ý đi thêm để bù ma sát.
    Khớp 1: bỏ luôn phần chậm đều theo tốc độ, vì tool đã phát khớp này sớm hơn."""
    from scipy.signal import butter, sosfiltfilt

    sos = butter(4, 5.0, fs=DL.FS_TLM, output="sos"); v = z["viet"]; ra = np.zeros(5)
    for j in range(5):
        X = z["X"][:, j]; q = X - X[0]; q = (G.toi_encoder(q, j, G.THAM_SO) if G.THAM_SO["loc"][j] else G._tre(q, G.THAM_SO["T_d"][j])) + X[0]; b = z["da_bu"].get(j); s = sosfiltfilt(sos, e[:, j] + X - q - (0 if b is None else b))[v]; s = s - s.mean()
        if G.THAM_SO["loc"][j]:
            w = sosfiltfilt(sos, np.gradient(q))[v]; w = w - w.mean(); s = s - w * (w @ s) / max(float(w @ w), 1e-12)
        ra[j] = np.sqrt(np.mean(np.sum((z["J"][v][:, :, j] * (s * z["dq"][j])[:, None]) ** 2, axis=1))) * 1e3
    return ra


def dau_but(z: Dict[str, Any], e: np.ndarray) -> Dict[str, Any]:
    """Rung lúc viết từ lệch encoder e (xung, so với lịch đã gửi): đầu bút (µm, RMS), phần do riêng từng khớp gây ra ở đầu bút (µm), từng khớp (xung, RMS)
    và tín hiệu theo thời gian."""
    x = e + z["u0"]; x = x - np.median(x[:200], axis=0); f = DL._bandpass(x * z["dq"], DL.FS_TLM); p = np.einsum("nij,nj->ni", z["J"], f) * 1e3; v = z["viet"]
    tung = np.sqrt(np.mean(np.sum((z["J"][v] * f[v][:, None, :]) ** 2, axis=1), axis=0)) * 1e3
    return {"um": float(np.sqrt(np.mean(np.sum(p[v] ** 2, axis=1)))), "tung_khop_um": tung, "khop": (np.sqrt(np.mean(f[v] ** 2, axis=0)) / z["dq"]), "p": p, "f": f / z["dq"], "lech_um": lech_cham(z, e)}


def truoc(z: Dict[str, Any]) -> Dict[str, Any]:
    """Khi chưa có K, L ở STM32. Log Chạy thường: đo thật. Log Chạy LQG: đo thật trừ phần xung bù, vẫn còn u của tool."""
    e = z["e"].copy()
    for j, d in z["d"].items():
        e[:, j] = d
    return dau_but(z, e)


def sau(z: Dict[str, Any], ts: Dict[str, Sequence[float]]) -> Dict[str, Any]:
    """Khi chạy bộ số ts."""
    e = z["e"].copy(); ngat: List[int] = []; u = {}
    for j, d in z["d"].items():
        a = G.vong_kin(d, z["X"][:, j], j, ts, z["da_bu"].get(j), tam=z["tam"]); e[:, j] = a["e"]; u[j] = a["u"]
        if a["tu_ngat"]:
            ngat.append(j + 1)
    return {**dau_but(z, e), "u": u, "tu_ngat": ngat}


def do_that(z: Dict[str, Any]) -> Dict[str, Any]:
    """Rung đo được của chính lần chạy đó."""
    return dau_but(z, z["e"])


def doi_bo(ts: Dict[str, Sequence[float]], j: int, khoa: str, gia_tri: float) -> Dict[str, Tuple[float, ...]]:
    ra = {k: tuple(v) for k, v in ts.items()}; v = list(ra[khoa]); v[j] = float(gia_tri); ra[khoa] = tuple(v); return ra


def do_mot_so(zs: Sequence[Dict[str, Any]], ts: Dict[str, Sequence[float]], j: int, khoa: str, he_so: Sequence[float] = (1 / 8, 1 / 4, 1 / 2, 1, 2, 4, 8), bao: Any = None) -> List[Dict[str, Any]]:
    """Đổi một ô quanh giá trị đang có, mỗi giá trị tính lại K, L, dự trữ ổn định và rung đầu bút (RMS chung các log)."""
    ra = []
    for i, h in enumerate(he_so):
        bo = doi_bo(ts, j, khoa, float(f"{ts[khoa][j] * h:.3g}")); ly = G.kiem_bo(bo); a = G.khop(bo, j)
        r = [sau(z, bo) for z in zs] if not ly else []; ra.append({"gia_tri": bo[khoa][j], "K": a["kd"], "L": float(a["Kf"][0]), "du_tru": G.du_tru(a)[0], "ly_do": ly or ("tự ngắt" if any(x["tu_ngat"] for x in r) else ""),
                   "um": float(np.sqrt(np.mean([x["um"] ** 2 for x in r]))) if r else None, "khop": float(np.sqrt(np.mean([x["khop"][j] ** 2 for x in r]))) if r else None})
        if bao:
            bao(i + 1, len(he_so))
    return ra
