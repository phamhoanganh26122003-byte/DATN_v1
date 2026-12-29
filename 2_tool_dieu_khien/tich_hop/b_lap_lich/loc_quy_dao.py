"""C56 (24/12/2026): làm êm lệnh gửi robot, bù lệch pha giữa các khớp.

1. Lọc: tay máy có hai tần số riêng thấp nhất 9,2 và 11,9 Hz, tắt dần rất chậm (0,07–0,12). Mỗi lần quỹ đạo đổi gia tốc, tay rung ở hai tần
   số đó. Lấy trung bình trượt góc khớp trên cửa sổ dài đúng một chu kỳ (109 ms và 84 ms) thì phần kích ở hai tần số này triệt tiêu.
   Cả 6 khớp lọc như nhau nên thứ tự, hướng nét giữ nguyên; góc, tốc độ, gia tốc sau lọc không bao giờ lớn hơn trước lọc.
2. Phát sớm: khớp 1 và 6 đi sau lệnh 18–19 ms, bốn khớp còn lại 3 ms (đo từ log robot 23/12). Phát hai khớp này sớm hơn để cả tay tới cùng lúc.

3. Rút gọn đường tới nét đầu và đường về (chỉ khi bật "cham_doi_chieu", xem duong_lien_mach.py): dùng đều gia tốc cho phép thay cho đường bậc 5, và chồng lên lúc hạ, nhấc bút thay cho đứng yên ở
   điểm chờ. Tay luôn có ít nhất nghi_s giây để hết rung trước khi bút chạm giấy, và chỉ bắt đầu về sau khi bút đã rời giấy, nên nét chữ không đổi.

4. Đoạn đi vào (d1) và về HOME (d3) dài cố định D1_D3_S = 2 giây ở mọi chữ (28/12).

Lọc làm đường dài thêm 0,21 s. Tắt / đổi trong configs/ti_le_chu_viet.json:
    "loc_quy_dao": {"bat": true, "cua_so_ms": [109, 84], "phat_som_ms": [15, 0, 0, 0, 0, 16]}
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Dict, Optional, Sequence, Tuple

import numpy as np

CUA_SO_MS = (109.0, 84.0)
PHAT_SOM_MS = (15.0, 0.0, 0.0, 0.0, 0.0, 16.0)
LECH_NET_MAX_MM = 0.30          # lọc làm nét lệch quá mức này thì không lọc chuỗi đó
TOC_DO_MAX = 7.8                # vòng/s, trần an toàn của động cơ
D1_D3_S = 2.0                   # giây: đoạn đi vào (d1) và về HOME (d3) dài cố định, theo yêu cầu 28/12. Đổi trong ti_le_chu_viet.json, "loc_quy_dao": {"d1_d3_s": 2.0}; null là tự tính như trước
CAU_HINH = Path(__file__).resolve().parents[2] / "configs" / "ti_le_chu_viet.json"


def tuy_chon(ghi_de: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    d: Dict[str, Any] = {"bat": True, "cua_so_ms": list(CUA_SO_MS), "phat_som_ms": list(PHAT_SOM_MS), "chong_pha_s": 0.0, "di_ve_nhanh": False, "nghi_s": 0.6, "d1_d3_s": D1_D3_S}
    try:
        ch = json.loads(CAU_HINH.read_text(encoding="utf-8"))
        lm = ch.get("duong_lien_mach") or {}
        if lm.get("cham_doi_chieu"):
            d.update(chong_pha_s=0.8, di_ve_nhanh=not lm.get("chay_em"))         # chạy êm: giữ đường bậc 5 khi đi và về HOME
        d.update(ch.get("loc_quy_dao") or {})
    except (OSError, ValueError):
        pass
    d.update(ghi_de or {})
    cua, som = [float(x) for x in d["cua_so_ms"]], [float(x) for x in d["phat_som_ms"]]
    if len(cua) > 3 or any(not 0 < x <= 200 for x in cua):
        raise ValueError(f"cua_so_ms phải là tối đa 3 số trong (0, 200] ms, nhận {cua}")
    if len(som) != 6 or any(not 0 <= x <= 25 for x in som):
        raise ValueError(f"phat_som_ms phải là 6 số trong [0, 25] ms, nhận {som}")
    chong = float(d["chong_pha_s"])
    if not 0 <= chong <= 1.0:
        raise ValueError(f"chong_pha_s phải trong [0, 1] giây, nhận {chong}")
    co_dinh = None if d["d1_d3_s"] is None else float(d["d1_d3_s"])
    if co_dinh is not None and not 0.5 <= co_dinh <= 20:
        raise ValueError(f"d1_d3_s phải trong [0,5; 20] giây hoặc null, nhận {co_dinh}")
    return {"bat": bool(d["bat"]), "d1_d3_s": co_dinh, "cua_so_ms": cua, "phat_som_ms": som, "chong_pha_s": chong, "di_ve_nhanh": bool(d["di_ve_nhanh"]), "nghi_s": float(d["nghi_s"])}


def _hinh_thang(D: np.ndarray, T0: float, v_max: np.ndarray, f: float, muc: float) -> np.ndarray:
    """Tiến độ 0 → 1 đứng yên hai đầu, gia tốc không đổi rồi đảo dấu, gia tốc đỉnh bằng `muc` lần của đường bậc 5 dài T0 giây. Bộ lọc phía sau làm tròn các chỗ đổi gia tốc."""
    a = muc * 10.0 / math.sqrt(3.0) / T0 ** 2; v = min(math.sqrt(a), float(np.min(v_max / np.maximum(np.abs(D), 1e-9)))); T = 1.0 / v + v / a; t = np.arange(int(math.ceil(T / f - 1e-9)) + 1) * f; k = v / a
    s = np.where(t < k, 0.5 * a * t ** 2, np.where(t < T - k, v * (t - 0.5 * k), 1.0 - 0.5 * a * np.maximum(T - t, 0.0) ** 2)); s[-1] = 1.0; return s


def rut_gon(t: np.ndarray, q: np.ndarray, pd: np.ndarray, i0: int, i1: int, c: Dict[str, Any], v_max: np.ndarray, nghi_s: Tuple[float, float], muc: float):
    """Rút ngắn chỗ không viết: đường tới nét đầu và đường về dùng hết gia tốc cho phép, và chồng lên lúc hạ, nhấc bút thay cho đứng yên ở điểm chờ.
    Phần chồng luôn kết thúc nghi_s[0] giây trước khi bút chạm giấy (để tay kịp hết rung) và bắt đầu nghi_s[1] giây sau khi bút rời giấy, nên nét chữ không đổi. Trả (t, q, pd, i0, i1) mới, cách đều 2 ms."""
    f = 0.002; from scipy.interpolate import PchipInterpolator
    def deu(a, b): x = np.arange(t[a], t[b] + f / 2, f); y = PchipInterpolator(t[a:b + 1], q[a:b + 1], axis=0)(np.minimum(x, t[b])); y[-1] = q[b]; return y
    q1, q2, q3 = deu(0, i0), deu(i0, i1), deu(i1, len(t) - 1); T1, T3 = t[i0] - t[0], t[-1] - t[i1]
    if c["di_ve_nhanh"]:
        q1 = q[0] + _hinh_thang(q[i0] - q[0], T1, v_max, f, muc)[:, None] * (q[i0] - q[0]); q3 = q[i1] + _hinh_thang(q[-1] - q[i1], T3, v_max, f, muc)[:, None] * (q[-1] - q[i1])
    g = np.interp(np.arange(len(q2)) * f + t[i0], t, pd.astype(float)); k = np.flatnonzero(g > 0); g = g > 0.999; m, m3 = (int(round(x / f)) for x in nghi_s); ch = int(round(c["chong_pha_s"] / f))
    d1 = int(np.clip(min(ch, k[0] - m, len(q1) - 1), 0, None)) if len(k) else 0; d3 = int(np.clip(min(ch, len(q2) - 1 - k[-1] - m3, len(q3) - 1), 0, None)) if len(k) else 0
    n1, n2, n3 = len(q1) - 1, len(q2) - 1, len(q3) - 1; N = n1 + n2 + n3 - d1 - d3; y = np.zeros((N + 1, q.shape[1])); w = np.zeros(N + 1, bool)
    y += np.vstack([q1, np.repeat(q1[-1:], N - n1, 0)]); a = n1 - d1; y[a:] += np.vstack([q2, np.repeat(q2[-1:], N - a - n2, 0)]) - q2[0]; b = a + n2 - d3; y[b:] += q3 - q3[0]; w[a:a + n2 + 1] = g
    return np.arange(N + 1) * f, y, w, a, a + n2


class _DaLoc:
    """Góc khớp sau khi lọc, tính đúng bằng tích phân của spline (không lấy mẫu gần đúng). Đứng yên ở hai đầu."""

    def __init__(self, t: np.ndarray, q: np.ndarray, cua_s: Sequence[float]) -> None:
        from scipy.interpolate import PchipInterpolator, PPoly

        s = PchipInterpolator(t, q - q[0], axis=0)
        n = sum(cua_s) + 1.0                                            # đệm đứng yên hai đầu
        c = np.zeros((s.c.shape[0], s.c.shape[1] + 2, q.shape[1])); c[:, 1:-1] = s.c; c[-1, -1] = q[-1] - q[0]
        g = PPoly(c, np.r_[t[0] - n, t, t[-1] + n])
        self.q0, self.t0, self.t1, self.k = q[0], t[0] - n, t[-1] + n, float(np.prod(cua_s)) if cua_s else 1.0
        for _ in cua_s:
            g = g.antiderivative()
        self.g, self.dau = g, [(1.0, 0.0)]
        for w in cua_s:                                                 # trung bình trượt = hiệu nguyên hàm / độ dài cửa sổ
            self.dau = [(a * d, b + (0.0 if d > 0 else w)) for a, b in self.dau for d in (1.0, -1.0)]

    def __call__(self, t: np.ndarray, j: Optional[int] = None) -> np.ndarray:
        """Giá trị trung bình trên [t − tổng cửa sổ, t]."""
        z = sum(a * self.g(np.clip(np.asarray(t, float) - b, self.t0, self.t1)) for a, b in self.dau) / self.k + self.q0
        return z if j is None else z[:, j]


def _co_dinh_d1_d3(dung_1, chia, t, q, pd, i0, i1, muc_tieu: float, dt_s: float, dat, tu_tinh):
    """Co giãn riêng đoạn đi vào và đoạn về (đường đi, đoạn viết giữ nguyên) để d1, d3 của lịch ĐÃ LỌC dài đúng muc_tieu giây.
    2 giây mà vượt trần tốc độ, gia tốc đang đặt thì đoạn đó dài dần ra tới khi vừa, nhiều nhất bằng mức tự tính (tu_tinh, đã qua cổng). Không vừa cả ở mức đó thì trả None: giữ lịch tự tính."""
    k1, k3 = (t[:i0 + 1] - t[0]) / (t[i0] - t[0]), (t[i1:] - t[i1]) / (t[-1] - t[i1]); giua = t[i0:i1 + 1] - t[i0]

    def giai(can, he):
        """Tìm thời gian trước khi lọc để sau khi lọc d1, d3 đúng can[0], can[1] nút."""
        T = [can[0] * dt_s, can[1] * dt_s]
        for lan in range(60):
            tm = np.r_[k1 * T[0], T[0] + giua[1:], T[0] + giua[-1] + k3[1:] * T[1]]; kq = dung_1(tm, q, pd, i0, i1, he); a, b = chia(kq[6], kq[0], kq[3], kq[4]); lech = (can[0] - a, can[1] - (len(kq[6]) - 1 - b))
            if lech == (0, 0):
                return kq, a, b
            T = [max(0.1, x + (e * dt_s if abs(e) > 1 or lan < 3 else math.copysign(0.004, e) if e else 0.0)) for x, e in zip(T, lech)]      # còn lệch một nút thì nhích 4 ms, không nhảy qua lại
        return None

    dau, cuoi = int(round(muc_tieu / dt_s)), [max(int(round(muc_tieu / dt_s)), int(z)) for z in tu_tinh]; can = [dau, dau]
    for _ in range(40):
        thu = [z for he in (1.0, 0.5, 0.0) for z in (giai(can, he),) if z is not None]; vuot = [dat(kq, a, b) for kq, a, b in thu]
        for (kq, a, b), (x1, x2, x3) in zip(thu, vuot):
            if not (x1 or x2 or x3):
                return kq, {"d1_s": round(can[0] * dt_s, 3), "d3_s": round(can[1] * dt_s, 3), "dai_hon_muc": bool(max(can) > dau)}
        if can == cuoi or not thu:
            break
        x1, x2, x3 = vuot[-1]                                # đoạn nào vượt thì kéo dài đoạn đó, mỗi lần khoảng 6 %
        can = [min(c, max(z + 1, int(math.ceil(z * 1.06)))) if x or not (x1 or x3) else z for z, c, x in zip(can, cuoi, (x1, x3))]
    return None


def keo_doan_noi(arr: np.ndarray, dt_s: float, muc_tieu: Optional[float]) -> np.ndarray:
    """Đoạn đi vào hoặc về HOME (t, 6 góc) của kiểu lịch không lọc: cùng đường đi, kéo dài ra đúng muc_tieu giây. Đoạn vốn đã dài hơn thì giữ, vì đó là nhanh nhất trong trần."""
    T0 = float(arr[-1, 0]); n = int(round((muc_tieu or 0.0) / dt_s))
    if muc_tieu is None or T0 >= n * dt_s - 1e-9:
        return arr
    from scipy.interpolate import CubicSpline

    t = np.arange(n + 1) * dt_s; q = CubicSpline(arr[:, 0], arr[:, 1:7], bc_type="clamped")(t * T0 / t[-1]); q[0], q[-1] = arr[0, 1:7], arr[-1, 1:7]
    return np.column_stack([t, q])


def loc(points: np.ndarray, but_xuong: np.ndarray, phase_points: Tuple[int, int, int], dt_s: float,
        cfg: Optional[Dict[str, Any]] = None, tran: Optional[Tuple[Sequence[float], Sequence[float]]] = None) -> Dict[str, Any]:
    """points (N, 7) = t (s), 6 góc (độ), đứng yên ở hai đầu. Trả points mới cách đều dt_s kèm bút xuống, pha mới;
    `points_but` là đường tay máy thật sự đi (chưa tính phát sớm), dùng để đo lệch nét.
    `tran`: v/s, v/s² từng khớp đang đặt; chỉ siết thêm, không nới mức an toàn."""
    c = tuy_chon(cfg); P = np.asarray(points, float); t, q = P[:, 0] - P[0, 0], P[:, 1:7]; pd_goc = np.asarray(but_xuong, bool); n1, n2, _ = (int(v) for v in phase_points); i0, i1 = max(n1 - 1, 0), min(n1 - 1 + max(n2 - 1, 0), len(t) - 1); dai_cu = float(t[-1])
    cua, som = [x * 1e-3 for x in c["cua_so_ms"]], np.array(c["phat_som_ms"]) * 1e-3
    w, dau = sum(cua), float(som.max())

    def phat(t, q):
        f = _DaLoc(t, q, cua); n = int(math.ceil((t[-1] + w + dau) / dt_s - 1e-9)); x = np.rint(np.arange(n + 1) * dt_s * 1e6) * 1e-6
        q_but = f(x - dau); q_lenh = np.column_stack([f(x - dau + som[j], j) for j in range(6)])
        for z in (q_but, q_lenh):
            z[0], z[-1] = q[0], q[-1]
        return n, x, q_but, q_lenh

    tre = dau + w / 2                                                   # điểm ở lúc t của đường cũ nay nằm ở t + tre
    chia = lambda x, t, i0, i1: (lambda a, n: (a, min(max(int(math.ceil((t[i1] + tre) / dt_s - 1e-9)), a + 1), n - 1)))(min(max(int(math.floor((t[i0] + tre) / dt_s + 1e-9)), 1), len(x) - 3), len(x) - 1)
    from ..dung_chung.nguon_dong_hoc import lay_thong_so_nguon
    from .dieu_khien import SMOOTH_AMAX_RPS2

    sp = lay_thong_so_nguon("v461"); vong = 4000 / np.asarray(sp.scales_step_per_deg, float); v_t, a_t = tran or (np.inf, np.inf)
    tdo = np.minimum(np.minimum(np.asarray(sp.safe_motor_rps, float), TOC_DO_MAX), v_t) * vong; a_an = np.minimum(np.asarray(sp.safe_motor_accel_rps2, float), a_t) * vong; gt0 = np.minimum(a_an, SMOOTH_AMAX_RPS2 * vong)
    gt1 = np.array([0.93, 0.98, 0.98, 0.98, 0.98, 0.98])                 # khớp 1 thấp hơn: 6 vòng/s² = 9,6 xung mỗi nút 20 ms, quá 9 xung (5,63 vòng/s²) kéo dài thì không tròn ra số nguyên được mà vẫn dưới trần
    v_cua, a_cua = lambda z: np.abs(np.diff(z, axis=0)) / dt_s, lambda z: np.abs(np.diff(z, 2, axis=0)) / dt_s ** 2

    def dung_1(t, q, pd_goc, i0, i1, he, muc=1.0):
        """Chồng lúc hạ, nhấc bút theo tỉ lệ he, rồi lọc và phát sớm."""
        y = rut_gon(t, q, pd_goc, i0, i1, {**c, "chong_pha_s": he * c["chong_pha_s"]}, 0.95 * tdo, (max(w, c["nghi_s"]), w), muc); return (*y, *phat(y[0], y[1]))

    kq = (t, q, pd_goc, i0, i1, *phat(t, q)); ghi_them: Dict[str, Any] = {}; a_cu, v_cu = a_cua(kq[8]).max(0), v_cua(kq[8]).max(0)      # lịch chưa rút gọn đã qua cổng ở mức này
    if (c["chong_pha_s"] > 0 or c["di_ve_nhanh"]) and i0 > 2 and i1 < len(t) - 3:
        gt = np.maximum(gt1 * gt0, a_cu)
        for muc, he in ((m_, h_) for h_ in (1.0, 0.5, 0.0) for m_ in (1.0, 0.94, 0.88, 0.8, 0.7)):                              # nhanh nhất mà vẫn trong trần gia tốc; hết cách thì giữ đường cũ
            z = dung_1(t, q, pd_goc, i0, i1, he, muc)
            if z[0][-1] < t[-1] and (a_cua(z[8]).max(0) <= gt).all() and (v_cua(z[8]).max(0) <= 0.99 * tdo).all():
                kq = z; break
    if c["d1_d3_s"] is not None and 2 < i0 < i1 < len(t) - 3:
        g_, v_ = np.maximum(gt1 * a_an, a_cu), np.maximum(0.99 * tdo, v_cu)

        def dat(z, a, b):
            """Đoạn đi vào, đoạn viết, đoạn về có vượt trần không."""
            g, v = (a_cua(z[8]) > g_).any(1), (v_cua(z[8]) > v_).any(1); return tuple(bool(g[lo:hi].any() or v[lo:hi].any()) for lo, hi in ((0, a), (a, b), (b, None)))
        a, b = chia(kq[6], kq[0], kq[3], kq[4]); r = _co_dinh_d1_d3(dung_1, chia, t, q, pd_goc, i0, i1, float(c["d1_d3_s"]), dt_s, dat, (a, len(kq[6]) - 1 - b))
        if r is None:
            ghi_them = {"dai_hon_muc": True}
        else:
            kq, ghi_them = r
    t, q, pd_goc, i0, i1, n, x, q_but, q_lenh = kq
    pd = np.interp(x - tre, t, pd_goc.astype(float)) > 0.999
    a, b = chia(x, t, i0, i1)
    return {"points": np.column_stack([x, q_lenh]), "points_but": np.column_stack([x, q_but]), "but_xuong": pd,
            "phase_points": (a + 1, b - a + 1, n - b + 1), "phase_durations_s": (float(x[a]), float(x[b] - x[a]), float(x[-1] - x[b])),
            "info": {"bat": True, "cua_so_ms": c["cua_so_ms"], "phat_som_ms": c["phat_som_ms"], "dai_them_s": round(float(x[-1] - dai_cu), 3), **ghi_them}}


def do_lech_net(points_cu: np.ndarray, pd_cu: np.ndarray, points_but: np.ndarray, pd_moi: np.ndarray, fk) -> Dict[str, float]:
    """Nét sau lọc lệch nét trước lọc bao nhiêu (mm), đầu bút có ấn sâu hơn không, và tốc độ viết thật (trung vị lúc bút trên giấy, mm/s). fk: rad (N, 6) → mm (N, 3)."""
    from scipy.interpolate import PchipInterpolator
    from scipy.spatial import cKDTree

    t = points_cu[:, 0] - points_cu[0, 0]; x = np.arange(0.0, t[-1], 0.002)
    Y = fk(np.radians(PchipInterpolator(t, points_cu[:, 1:7], axis=0)(x)))[np.interp(x, t, np.asarray(pd_cu, float)) > 0.5]
    tm = points_but[:, 0]; xm = np.arange(0.0, tm[-1], 0.004)
    X = fk(np.radians(PchipInterpolator(tm, points_but[:, 1:7], axis=0)(xm)))[np.interp(xm, tm, np.asarray(pd_moi, float)) > 0.999]
    if len(X) == 0 or len(Y) == 0:
        return {"lech_net_max_mm": 0.0, "lech_net_tb_mm": 0.0, "an_sau_them_mm": 0.0, "v_viet_mm_s": 0.0}
    e = cKDTree(Y).query(X)[0]
    return {"lech_net_max_mm": round(float(e.max()), 3), "lech_net_tb_mm": round(float(e.mean()), 3), "an_sau_them_mm": round(max(0.0, float(Y[:, 2].min() - X[:, 2].min())), 3),
            "v_viet_mm_s": round(float(np.median(np.linalg.norm(np.diff(X, axis=0), axis=1))) / 0.004, 1) if len(X) > 1 else 0.0}
