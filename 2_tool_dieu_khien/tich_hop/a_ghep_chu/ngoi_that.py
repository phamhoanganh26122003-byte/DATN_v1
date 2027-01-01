"""Cây bút lông thật: ấn bao nhiêu thì nét rộng bao nhiêu, và vệt mực chạy sau cán bút bao xa (31/12/2026).

Đo từ ảnh chụp chữ "chúc mừng năm mới" cỡ 40 mm robot viết lúc 15:04, đối chiếu với đường bút dựng lại từ encoder của đúng lần chạy đó:
  bề rộng nét   w = 7,56 · (z + 0,49)^0,49 mm, không hẹp hơn 3,5 mm       (z: độ ấn của tool, mm)
  mực chạy sau  L = 1,03 · √(2 · 34 · (z + 0,49)) mm                        (34 mm: phần lông thò ra khỏi cán)
Hai dòng chữ khớp riêng cho bề rộng lệch nhau tới khoảng ±30 %, hệ số chạy sau thì 1,03 và 1,07. Đổi bút hay đổi giấy thì đo lại, ghi vào "ngoi_that" trong
configs/ti_le_chu_viet.json; đặt "bat": false để dùng lại bảng cũ.

Vì sao chữ nhỏ không dùng chung Z với chữ lớn: bề rộng nét chỉ do Z quyết định, không theo cỡ chữ. Chữ mẫu trên giấy A4 cao cỡ 140 mm, nét rộng 20 mm; thu còn 40 mm mà
giữ Z thì nét vẫn rộng như cũ và bịt lòng chữ. Tool chọn bề rộng theo cỡ chữ rồi mới đổi ngược ra Z.

Bù vệt mực chạy sau (đang tắt, "bu_keo_le": 0; đặt 1 để bù hết): lông bút mềm bị kéo lê, chỗ in mực nằm sau cán một đoạn L theo hướng đang kéo. Vòng nhỏ hơn L thì mực co lại thành cục, nhịp n, m bị cụt.
Muốn mực đi đúng đường Q(s) thì cán bút phải đi Q(s) + L · hướng kéo tại s.
Tắt sẵn vì đường bút dài hơn, có thêm vòng quặt, robot viết chậm hơn 6–14 %. Ấn nhẹ theo cỡ chữ đã làm L ngắn đi gần một nửa mà không đụng tới đường bút."""
from __future__ import annotations

from typing import Any, Dict, Optional, Tuple

import numpy as np

MAC_DINH = {"bat": True, "he_so": 7.56, "mu": 0.49, "bu_z_mm": 0.49, "rong_min_mm": 3.5, "keo_le": 1.03, "long_mm": 34.0, "bu_keo_le": 0.0, "an_min_mm": 0.5}
AN_MAX_MM = 7.95


def thong_so(cfg: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    if cfg is None:
        from .ti_le_chu_viet import doc_cau_hinh_ti_le_chu_viet
        cfg = doc_cau_hinh_ti_le_chu_viet()
    return {**MAC_DINH, **(cfg.get("ngoi_that") or {})}


def rong(an: np.ndarray, t: Dict[str, Any]) -> np.ndarray:
    """Độ ấn (mm, dương là ấn xuống) → bề rộng nét trên giấy (mm); bút không chạm giấy thì 0."""
    an = np.asarray(an, float)
    return np.where(an > 0, np.maximum(t["he_so"] * np.maximum(an + t["bu_z_mm"], 1e-6) ** t["mu"], t["rong_min_mm"]), 0.0)


def bang(t: Dict[str, Any]) -> Tuple[np.ndarray, np.ndarray]:
    """Bảng độ ấn → bề rộng nét, tăng dần, từ độ ấn nhỏ nhất cho phép tới trần an toàn."""
    a = np.linspace(float(t["an_min_mm"]), AN_MAX_MM, 200)
    return a, rong(a, t) + 1e-9 * np.arange(len(a))


def keo_le(an: np.ndarray, t: Dict[str, Any]) -> np.ndarray:
    """Vệt mực nằm sau trục cán bao nhiêu mm."""
    return float(t["keo_le"]) * np.sqrt(np.maximum(2 * float(t["long_mm"]) * (np.asarray(an, float) + t["bu_z_mm"]), 0.0))


def _huong(Q: np.ndarray, s: np.ndarray, sigma: float) -> np.ndarray:
    """Hướng kéo tại từng điểm, làm êm theo quãng đường để chỗ quặt bút xoay dần."""
    from scipy.ndimage import gaussian_filter1d
    g = np.linspace(0.0, s[-1], max(8, int(np.ceil(s[-1] / 0.25)) + 1))
    G = np.column_stack([np.interp(g, s, c) for c in Q.T])
    d = gaussian_filter1d(np.gradient(G, axis=0), sigma / g[1], axis=0, mode="nearest")
    f = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    f = gaussian_filter1d(f, sigma / g[1], mode="nearest")
    return np.interp(s, g, f)


def bu(Q: np.ndarray, an: np.ndarray, u: np.ndarray, t: Dict[str, Any]) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Một nét: đường mực muốn có Q, độ ấn, góc bút dọc nét → (đường cán, độ ấn, góc bút), cùng số điểm và cách đều theo đường cán."""
    n = len(Q); s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(Q, axis=0), axis=1))]
    giu = np.r_[True, np.diff(s) > 1e-9]
    if giu.sum() < 4:
        return Q, an, u
    s0, Q0, an0, u0 = s[giu], Q[giu], an[giu], u[giu]
    g = np.linspace(0.0, s0[-1], max(200, int(np.ceil(s0[-1] / 0.1)) + 1))
    G = np.column_stack([np.interp(g, s0, c) for c in Q0.T]); a = np.interp(g, s0, an0); U = np.column_stack([np.interp(g, s0, c) for c in u0.T])
    f = _huong(G, g, 1.0); L = float(t["bu_keo_le"]) * keo_le(a, t)
    P = G + L[:, None] * np.column_stack([np.cos(f), np.sin(f)])
    m = max(8, int(np.ceil(L[0] / 0.1)))                       # vào nét: đặt bút ở đầu nét, kéo tới hết đoạn L rồi mực mới bắt đầu đi
    dau = Q0[0] + np.linspace(0.0, 1.0, m, endpoint=False)[:, None] * (P[0] - Q0[0])
    P = np.vstack([dau, P]); a = np.r_[np.full(m, a[0]), a]; U = np.vstack([np.repeat(U[:1], m, 0), U])
    q = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))] + 1e-12 * np.arange(len(P)); e = np.linspace(0.0, q[-1], n)
    return np.column_stack([np.interp(e, q, c) for c in P.T]), np.interp(e, q, a), np.column_stack([np.interp(e, q, c) for c in U.T])


def muc_in(P: np.ndarray, an: np.ndarray, t: Dict[str, Any]) -> np.ndarray:
    """Chiều ngược lại: cán bút đi P với độ ấn an thì mực in ở đâu. Chỗ chạm giấy đứng yên cho tới khi bị cán kéo căng."""
    C = np.array(P, float); r = keo_le(an, t); c = C[0].copy(); buoc = 0.25
    for i in range(1, len(C)):
        d0, d1 = np.asarray(P[i - 1], float), np.asarray(P[i], float); k = max(1, int(np.ceil(np.hypot(*(d1 - d0)) / buoc)))
        for j in range(1, k + 1):
            b = d0 + (d1 - d0) * j / k; v = c - b; l = float(np.hypot(*v)); rr = r[i - 1] + (r[i] - r[i - 1]) * j / k
            if l > rr:
                c = b + v * (rr / l)
        C[i] = c
    return C
