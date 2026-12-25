"""C56 (24/12/2026): làm êm lệnh gửi robot, bù lệch pha giữa các khớp.

1. Lọc: tay máy có hai tần số riêng thấp nhất 9,2 và 11,9 Hz, tắt dần rất chậm (0,07–0,12). Mỗi lần quỹ đạo đổi gia tốc, tay rung ở hai tần
   số đó. Lấy trung bình trượt góc khớp trên cửa sổ dài đúng một chu kỳ (109 ms và 84 ms) thì phần kích ở hai tần số này triệt tiêu.
   Cả 6 khớp lọc như nhau nên thứ tự, hướng nét giữ nguyên; góc, tốc độ, gia tốc sau lọc không bao giờ lớn hơn trước lọc.
2. Phát sớm: khớp 1 và 6 đi sau lệnh 18–19 ms, bốn khớp còn lại 3 ms (đo từ log robot 23/12). Phát hai khớp này sớm hơn để cả tay tới cùng lúc.

Cả đường dài thêm khoảng 0,21 s. Tắt / đổi trong configs/ti_le_chu_viet.json:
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
CAU_HINH = Path(__file__).resolve().parents[2] / "configs" / "ti_le_chu_viet.json"


def tuy_chon(ghi_de: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    d: Dict[str, Any] = {"bat": True, "cua_so_ms": list(CUA_SO_MS), "phat_som_ms": list(PHAT_SOM_MS)}
    try:
        d.update(json.loads(CAU_HINH.read_text(encoding="utf-8")).get("loc_quy_dao") or {})
    except (OSError, ValueError):
        pass
    d.update(ghi_de or {})
    cua, som = [float(x) for x in d["cua_so_ms"]], [float(x) for x in d["phat_som_ms"]]
    if len(cua) > 3 or any(not 0 < x <= 200 for x in cua):
        raise ValueError(f"cua_so_ms phải là tối đa 3 số trong (0, 200] ms, nhận {cua}")
    if len(som) != 6 or any(not 0 <= x <= 25 for x in som):
        raise ValueError(f"phat_som_ms phải là 6 số trong [0, 25] ms, nhận {som}")
    return {"bat": bool(d["bat"]), "cua_so_ms": cua, "phat_som_ms": som}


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


def loc(points: np.ndarray, but_xuong: np.ndarray, phase_points: Tuple[int, int, int], dt_s: float,
        cfg: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """points (N, 7) = t (s), 6 góc (độ), đứng yên ở hai đầu. Trả points mới cách đều dt_s kèm bút xuống, pha mới;
    `points_but` là đường tay máy thật sự đi (chưa tính phát sớm), dùng để đo lệch nét."""
    c = tuy_chon(cfg); P = np.asarray(points, float); t, q = P[:, 0] - P[0, 0], P[:, 1:7]
    cua, som = [x * 1e-3 for x in c["cua_so_ms"]], np.array(c["phat_som_ms"]) * 1e-3
    f = _DaLoc(t, q, cua); w, dau = sum(cua), float(som.max())
    n = int(math.ceil((t[-1] + w + dau) / dt_s - 1e-9)); x = np.rint(np.arange(n + 1) * dt_s * 1e6) * 1e-6
    q_but = f(x - dau); q_lenh = np.column_stack([f(x - dau + som[j], j) for j in range(6)])
    for z in (q_but, q_lenh):
        z[0], z[-1] = q[0], q[-1]
    tre = dau + w / 2                                                   # điểm ở lúc t của đường cũ nay nằm ở t + tre
    pd = np.interp(x - tre, t, np.asarray(but_xuong, float)) > 0.999
    n1, n2, _ = (int(v) for v in phase_points); i0, i1 = max(n1 - 1, 0), min(n1 - 1 + max(n2 - 1, 0), len(t) - 1)
    a = min(max(int(math.floor((t[i0] + tre) / dt_s + 1e-9)), 1), n - 2); b = min(max(int(math.ceil((t[i1] + tre) / dt_s - 1e-9)), a + 1), n - 1)
    return {"points": np.column_stack([x, q_lenh]), "points_but": np.column_stack([x, q_but]), "but_xuong": pd,
            "phase_points": (a + 1, b - a + 1, n - b + 1), "phase_durations_s": (float(x[a]), float(x[b] - x[a]), float(x[-1] - x[b])),
            "info": {"bat": True, "cua_so_ms": c["cua_so_ms"], "phat_som_ms": c["phat_som_ms"], "dai_them_s": round(float(x[-1] - t[-1]), 3)}}


def do_lech_net(points_cu: np.ndarray, pd_cu: np.ndarray, points_but: np.ndarray, pd_moi: np.ndarray, fk) -> Dict[str, float]:
    """Nét sau lọc lệch nét trước lọc bao nhiêu (mm), và đầu bút có ấn sâu hơn không. fk: rad (N, 6) → mm (N, 3)."""
    from scipy.interpolate import PchipInterpolator
    from scipy.spatial import cKDTree

    t = points_cu[:, 0] - points_cu[0, 0]; x = np.arange(0.0, t[-1], 0.002)
    Y = fk(np.radians(PchipInterpolator(t, points_cu[:, 1:7], axis=0)(x)))[np.interp(x, t, np.asarray(pd_cu, float)) > 0.5]
    tm = points_but[:, 0]; xm = np.arange(0.0, tm[-1], 0.004)
    X = fk(np.radians(PchipInterpolator(tm, points_but[:, 1:7], axis=0)(xm)))[np.interp(xm, tm, np.asarray(pd_moi, float)) > 0.999]
    if len(X) == 0 or len(Y) == 0:
        return {"lech_net_max_mm": 0.0, "lech_net_tb_mm": 0.0, "an_sau_them_mm": 0.0}
    e = cKDTree(Y).query(X)[0]
    return {"lech_net_max_mm": round(float(e.max()), 3), "lech_net_tb_mm": round(float(e.mean()), 3), "an_sau_them_mm": round(max(0.0, float(Y[:, 2].min() - X[:, 2].min())), 3)}
