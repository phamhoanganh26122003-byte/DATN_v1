r"""V42 - NỐI NÉT + LÀM THẲNG đường đi robot (công tắc `v42_noi_thang`, mặc định False = trùng V41).

Hậu xử lý quỹ đạo 1 chữ (tr của expressive_path_paper):
  1. NỐI NÉT: hai nét liên tiếp được nối bằng đường đi TRONG MỰC (đường ngắn nhất trên mặt nạ mực,
     kéo căng thành đoạn thẳng) thay cho nhấc bút -> giảm số lần hạ bút (mục tiêu <= số nét mẫu, tối đa 2).
  2. LÀM THẲNG: trong mỗi nét, thay chuỗi điểm rung/zigzag bằng dây cung thẳng khi dây cung nằm trong mực
     và lệch khỏi đường cũ <= k * bề rộng vết bút cục bộ -> ít đoạn, quãng đường ngắn hơn.
XYZ/góc: Z (độ ấn) và trục bút A tại mỗi điểm mới lấy từ dữ liệu thời gian thực gốc tại cùng vị trí cung
(ánh xạ theo tỉ lệ cung), tốc độ giữ đúng tốc độ gốc tại vị trí đó -> không bịa độ ấn/góc.
Mỗi bước chỉ được nhận nếu IoU mô phỏng mực không giảm quá `v42_iou_tol`, tâm bút không ra ngoài mực > 0,3 mm,
bước <= 1 mm; nếu không, trả về quỹ đạo trước bước đó.
"""
from __future__ import annotations

import heapq
import math
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

PPM = 4.0
V42_PHIEN_BAN = "V42.4"  # đổi khi đổi thuật toán -> cache chữ tự tính lại
V42_DEFAULTS = dict(
    v42_noi_thang=False,
    v42_max_pd=2,              # tối đa số lần hạ bút mỗi chữ (người dùng: <= 2)
    v42_join_max_mm=60.0,      # đường nối trong mực dài tối đa
    v42_join_ratio=2.5,        # đường nối <= ratio * khoảng cách thẳng + 6 mm
    v42_zz_ratios=(0.6,),  # cắt zigzag khi dây cung <= ratio * cung (thử lần lượt)
    v42_k_list=(),             # làm thẳng tổng quát theo bề rộng (tắt: làm lệch mép vết mực, IoU giảm mạnh)
    v42_tol_max_mm=2.5,
    v42_iou_tol=0.0025,
    v42_step_mm=0.5,
    v42_join_z_slope=0.6,     # |dz/ds| tối đa trên đường nối (mm/mm)
    v42_join_max_retrace_mm=4.0,
    v42_md_iou_relax={"H": 0.002, "D": 0.002},  # V42.4: nới cổng IoU riêng cho bước chuẩn hóa 1 đường (người dùng đồng ý 13/12)
    v42_diem_sach=True,           # V42.4: bỏ điểm trùng / quay đầu vi mô, bỏ vòng nhỏ từng vòng một
    v42_mot_duong=True,           # V42.3: bỏ vòng nhỏ, ria/móc đầu nét, gộp 2 đường song song  # đường nối không được quay ngược > 4 mm (quay đầu 180° làm robot phải hạ bước d1 -> chậm)
)


# ----------------------------------------------------------------------------- tiện ích
def _hit(P: np.ndarray, A: np.ndarray) -> np.ndarray:
    return P[:, :2] - A[:, :2] * (P[:, 2] / np.maximum(A[:, 2], 0.2))[:, None]


def _runs(on: np.ndarray) -> List[np.ndarray]:
    idx = np.flatnonzero(on)
    if not len(idx):
        return []
    return [r for r in np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1) if len(r) >= 2]


def _cum(H: np.ndarray) -> np.ndarray:
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(H, axis=0), axis=1))]


class _Ink:
    def __init__(self, mask: np.ndarray):
        self.b = np.asarray(mask) > 0
        self.h, self.w = self.b.shape
        self.din = cv2.distanceTransform(self.b.astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE) / PPM
        self.dout = cv2.distanceTransform((~self.b).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE) / PPM

    def _uv(self, xy):
        uv = np.round(np.asarray(xy, float) * PPM).astype(int)
        ok = (uv[:, 0] >= 0) & (uv[:, 0] < self.w) & (uv[:, 1] >= 0) & (uv[:, 1] < self.h)
        return uv, ok

    def out_mm(self, xy) -> np.ndarray:
        uv, ok = self._uv(xy)
        d = np.full(len(uv), 99.0)
        d[ok] = self.dout[uv[ok, 1], uv[ok, 0]]
        return d

    def in_mm(self, xy) -> np.ndarray:
        uv, ok = self._uv(xy)
        d = np.zeros(len(uv))
        d[ok] = self.din[uv[ok, 1], uv[ok, 0]]
        return d

    def seg_ok(self, a, b, margin_in: float = 0.0) -> bool:
        L = float(np.linalg.norm(b - a))
        n = max(2, int(L / 0.2) + 1)
        q = a[None, :] + (b - a)[None, :] * np.linspace(0, 1, n)[:, None]
        if margin_in <= 0:
            return bool(np.all(self.out_mm(q) <= 0.0 + 1e-9))
        return bool(np.all(self.in_mm(q) >= margin_in))

    def geodesic(self, a, b, max_len: float) -> Optional[np.ndarray]:
        """Đường ngắn nhất trong mực (ưu tiên giữa nét), lưới 4 px/mm, giới hạn vùng quanh a,b."""
        ua = np.round(np.asarray(a) * PPM).astype(int)
        ub = np.round(np.asarray(b) * PPM).astype(int)
        pad = int(max_len * PPM * 0.6) + 8
        x0 = max(min(ua[0], ub[0]) - pad, 0); x1 = min(max(ua[0], ub[0]) + pad, self.w - 1)
        y0 = max(min(ua[1], ub[1]) - pad, 0); y1 = min(max(ua[1], ub[1]) + pad, self.h - 1)
        sub = self.b[y0:y1 + 1, x0:x1 + 1]
        din = self.din[y0:y1 + 1, x0:x1 + 1]
        H, W = sub.shape
        sa = (ua[1] - y0, ua[0] - x0); sb = (ub[1] - y0, ub[0] - x0)
        for (yy, xx) in (sa, sb):
            if not (0 <= yy < H and 0 <= xx < W) or not sub[yy, xx]:
                return None
        cost_px = 1.0 + 1.5 / (1.0 + din * 2.0)
        dist = np.full((H, W), np.inf)
        prev = -np.ones((H, W), dtype=np.int64)
        dist[sa] = 0.0
        pq = [(0.0, sa[0], sa[1])]
        nb = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]
        lim = max_len * PPM * 2.6
        while pq:
            d, y, x = heapq.heappop(pq)
            if (y, x) == sb:
                break
            if d > dist[y, x] or d > lim:
                continue
            for dy, dx, w in nb:
                yy, xx = y + dy, x + dx
                if 0 <= yy < H and 0 <= xx < W and sub[yy, xx]:
                    nd = d + w * 0.5 * (cost_px[y, x] + cost_px[yy, xx])
                    if nd < dist[yy, xx]:
                        dist[yy, xx] = nd
                        prev[yy, xx] = y * W + x
                        heapq.heappush(pq, (nd, yy, xx))
        if not np.isfinite(dist[sb]):
            return None
        path = []
        cur = sb[0] * W + sb[1]
        start = sa[0] * W + sa[1]
        while cur != start and cur >= 0:
            y, x = divmod(int(cur), W)
            path.append((x + x0, y + y0))
            cur = prev[y, x]
        path.append((sa[1] + x0, sa[0] + y0))
        pts = np.asarray(path[::-1], float) / PPM
        pts[0] = a; pts[-1] = b
        return pts


def _pull(H: np.ndarray, ink: _Ink, tol: np.ndarray, max_win_mm: float = 60.0) -> List[int]:
    """Kéo căng: giữ ít đỉnh nhất sao cho mỗi dây cung nằm trong mực và lệch <= tol (tol theo từng điểm)."""
    n = len(H)
    s = _cum(H)
    keep = [0]
    i = 0
    while i < n - 1:
        best = i + 1
        j = i + 2
        while j < n and s[j] - s[i] <= max_win_mm:
            a, b = H[i], H[j]
            ab = b - a
            L2 = float(ab @ ab)
            if L2 < 1e-12:
                j += 1
                continue
            mid = H[i + 1:j]
            f = np.clip(((mid - a) @ ab) / L2, 0, 1)
            dev = np.linalg.norm(mid - (a + f[:, None] * ab), axis=1)
            if np.all(dev <= tol[i + 1:j]) and ink.seg_ok(a, b):
                best = j
                j += 1
            else:
                # cho phép thử xa hơn một chút (zigzag ngắn) nhưng dừng khi lệch quá xa
                if np.max(dev - tol[i + 1:j]) > 3.0:
                    break
                j += 1
        keep.append(best)
        i = best
    return keep


def _resample_polyline(V: np.ndarray, step: float) -> Tuple[np.ndarray, np.ndarray]:
    """Lấy mẫu đều trên đường gấp khúc, trả về điểm và tham số cung tích lũy."""
    sV = _cum(V)
    if sV[-1] < 1e-9:
        return V[:1].copy(), np.zeros(1)
    m = max(2, int(math.ceil(sV[-1] / step)) + 1)
    sq = np.linspace(0, sV[-1], m)
    return np.c_[np.interp(sq, sV, V[:, 0]), np.interp(sq, sV, V[:, 1])], sq


def _norm(A):
    return A / np.maximum(np.linalg.norm(A, axis=1, keepdims=True), 1e-9)


# ----------------------------------------------------------------------------- dựng lại tr
def _seg_from_run(tr, r):
    P, A, t = tr["P"][r], tr["A"][r], tr["t"][r]
    return dict(H=_hit(P, A), z=P[:, 2].copy(), A=A.copy(), t=t - t[0], src=np.asarray(r))


def _remap(seg, new_H: np.ndarray, u_orig: np.ndarray) -> Dict[str, Any]:
    """Điểm mới new_H ứng với tham số cung gốc u_orig -> lấy z, A, tốc độ từ dữ liệu gốc tại u_orig."""
    s0 = _cum(seg["H"])
    z = np.interp(u_orig, s0, seg["z"])
    A = _norm(np.c_[[np.interp(u_orig, s0, seg["A"][:, k]) for k in range(3)]].T)
    # tốc độ gốc theo cung
    dt0 = np.diff(seg["t"]); ds0 = np.diff(s0)
    v0 = np.where(dt0 > 1e-9, ds0 / np.maximum(dt0, 1e-9), np.nan)
    v0 = np.r_[v0[:1], v0] if len(v0) else np.array([10.0])
    v0 = np.where(np.isfinite(v0) & (v0 > 0.5), v0, np.nanmedian(v0[np.isfinite(v0) & (v0 > 0.5)]) if np.any(np.isfinite(v0) & (v0 > 0.5)) else 10.0)
    v = np.interp(u_orig, s0, v0)
    dsn = np.linalg.norm(np.diff(new_H, axis=0), axis=1)
    tn = np.r_[0.0, np.cumsum(dsn / np.maximum(0.5 * (v[1:] + v[:-1]), 0.5))]
    src = np.asarray(seg["src"])[np.clip(np.searchsorted(s0, u_orig), 0, len(s0) - 1)]
    return dict(H=new_H, z=z, A=A, t=tn, src=src)


def _straighten(seg, ink: _Ink, k: float, tol_max: float, step: float, width_from_press) -> Dict[str, Any]:
    H = seg["H"]
    if len(H) < 4:
        return seg
    w = np.asarray(width_from_press(np.maximum(seg["z"], 0.0)), float)
    tol = np.clip(k * w, 0.2, tol_max)
    keep = _pull(H, ink, tol)
    if len(keep) >= len(H) - 1:
        return seg
    # GIỮ NGUYÊN MỌI MẪU GỐC (z, trục bút, thời gian thực): chỉ chiếu vị trí XY của mẫu lên dây cung
    # theo tỉ lệ cung gốc -> chỗ bút đứng ấn/nhấc tại chỗ vẫn giữ đủ độ ấn và thời gian.
    s0 = _cum(H)
    newH = H.copy()
    for a, b in zip(keep[:-1], keep[1:]):
        La = s0[b] - s0[a]
        idx = np.arange(a, b + 1)
        f = (s0[idx] - s0[a]) / La if La > 1e-9 else np.zeros(len(idx))
        newH[idx] = H[a] + f[:, None] * (H[b] - H[a])
    out = dict(seg)
    out["H"] = newH
    out["n_vertices"] = len(keep)
    return out


def _dezigzag(seg, ink: _Ink, ratio_max: float = 0.6, win_mm: float = 18.0, min_arc: float = 1.5) -> Dict[str, Any]:
    """Cắt đoạn đi-về / zigzag: nếu từ i tới j đường đi dài gấp >= 1/ratio_max dây cung (đi ra rồi quay lại)
    và dây cung nằm trong mực -> chiếu các mẫu i..j lên dây cung (giữ z, trục bút, thời gian của từng mẫu)."""
    H = seg["H"]
    n = len(H)
    if n < 5:
        return seg
    s = _cum(H)
    newH = H.copy()
    i = 0
    cuts = []
    while i < n - 3:
        best = None
        j = i + 3
        while j < n and s[j] - s[i] <= win_mm:
            arc = s[j] - s[i]
            ch = float(np.linalg.norm(H[j] - H[i]))
            if arc >= min_arc and ch <= ratio_max * arc and ink.seg_ok(H[i], H[j]):
                best = j
            j += 1
        if best is not None:
            # mở rộng tới điểm j mà dây cung vẫn đi thẳng được (đường gần thẳng sau zigzag)
            a, b = i, best
            idx = np.arange(a, b + 1)
            f = (s[idx] - s[a]) / max(s[b] - s[a], 1e-9)
            newH[idx] = H[a] + f[:, None] * (H[b] - H[a])
            cuts.append((round(float(s[a]), 1), round(float(s[b] - s[a]), 1), round(float(np.linalg.norm(H[b] - H[a])), 1)))
            i = b
        else:
            i += 1
    if not cuts:
        return seg
    out = dict(seg)
    out["H"] = newH
    out["zigzag_cuts"] = cuts
    return out


def _seg_x(p1, p2, p3, p4):
    """Giao điểm 2 đoạn thẳng (None nếu không cắt)."""
    d1, d2 = p2 - p1, p4 - p3
    den = d1[0] * d2[1] - d1[1] * d2[0]
    if abs(den) < 1e-12:
        return None
    w = p3 - p1
    t = (w[0] * d2[1] - w[1] * d2[0]) / den
    u = (w[0] * d1[1] - w[1] * d1[0]) / den
    if 0 < t < 1 and 0 < u < 1:
        return p1 + t * d1
    return None


def _collapse_loops(seg, max_loop_mm: float = 20.0, count_only: bool = False, only: Optional[int] = None, project: bool = False,
                    min_width: float = 0.15):
    """V42.3: vòng xoắn nhỏ (đường tự cắt, chu vi <= max_loop_mm) -> thu các mẫu của vòng về giao điểm
    (bút đứng tại chỗ, giữ Z/trục/thời gian) => chỉ còn 1 đường."""
    H = seg["H"]; n = len(H)
    if n < 6:
        return seg
    s = _cum(H); newH = H.copy(); cuts = []
    hx = H[:, 0].tolist(); hy = H[:, 1].tolist(); sl = s.tolist()
    n_seg = n - 1
    x0 = [hx[k] if hx[k] < hx[k + 1] else hx[k + 1] for k in range(n_seg)]
    x1 = [hx[k + 1] if hx[k] < hx[k + 1] else hx[k] for k in range(n_seg)]
    y0 = [hy[k] if hy[k] < hy[k + 1] else hy[k + 1] for k in range(n_seg)]
    y1 = [hy[k + 1] if hy[k] < hy[k + 1] else hy[k] for k in range(n_seg)]
    i = 0
    while i < n - 3:
        hit = None
        j = i + 2
        si = sl[i]
        ix0, ix1, iy0, iy1 = x0[i], x1[i], y0[i], y1[i]
        px1, py1, px2, py2 = hx[i], hy[i], hx[i + 1], hy[i + 1]
        d1x, d1y = px2 - px1, py2 - py1
        while j < n_seg and sl[j] - si <= max_loop_mm:
            if not (x1[j] < ix0 or x0[j] > ix1 or y1[j] < iy0 or y0[j] > iy1):
                px3, py3, px4, py4 = hx[j], hy[j], hx[j + 1], hy[j + 1]
                d2x, d2y = px4 - px3, py4 - py3
                den = d1x * d2y - d1y * d2x
                if abs(den) >= 1e-12:
                    wx, wy = px3 - px1, py3 - py1
                    t = (wx * d2y - wy * d2x) / den
                    if 0.0 < t < 1.0:
                        u = (wx * d1y - wy * d1x) / den
                        if 0.0 < u < 1.0:
                            x = H[i] + t * (H[i + 1] - H[i])
                            poly = np.vstack([x, H[i + 1:j + 1], x])
                            area = 0.5 * abs(float(np.dot(poly[:-1, 0], poly[1:, 1]) - np.dot(poly[1:, 0], poly[:-1, 1])))
                            if area >= min_width * max(sl[j] - si, 1e-6):
                                hit = (j, x)
            j += 1
        if hit is not None:
            j, x = hit
            cuts.append((i, j, round(float(s[j] - s[i]), 1), x))
            i = j + 1
        else:
            i += 1
    if count_only:
        return len(cuts)
    if only is not None:
        cuts = cuts[only:only + 1]
    if not cuts:
        return seg
    if project:
        # V42.4: GIỮ các mẫu của vòng (giữ Z/trục/thời gian) nhưng đặt XY lên đường thẳng H[i] -> giao điểm -> H[j+1]
        # theo tỉ lệ cung => hết vòng, không mất vết ấn, không điểm trùng
        newH = H.copy()
        for a, b, _, x in cuts:
            seg_pts = np.vstack([H[a], x, H[b + 1]])
            sl = _cum(seg_pts); su = s[a:b + 2] - s[a]
            f = su / max(su[-1], 1e-9) * sl[-1]
            newH[a:b + 2, 0] = np.interp(f, sl, seg_pts[:, 0]); newH[a:b + 2, 1] = np.interp(f, sl, seg_pts[:, 1])
        out = dict(seg); out.update(H=newH, loop_cuts=[c[2] for c in cuts])
        return out
    # BỎ các mẫu của vòng (i+1..j); thời gian sau vòng dời lên tương ứng => 1 đường, không điểm trùng
    keep = np.ones(n, bool)
    for a, b, _, _x in cuts:
        keep[a + 1:b + 1] = False
    t = np.asarray(seg["t"], float)
    dt = np.diff(t); dt_med = float(np.median(dt)) if len(dt) else 0.0
    t_new = np.zeros(int(keep.sum())); idx = np.flatnonzero(keep)
    for m in range(1, len(idx)):
        t_new[m] = t_new[m - 1] + (dt_med if idx[m] - idx[m - 1] > 1 else t[idx[m]] - t[idx[m - 1]])
    out = dict(seg)
    out.update(H=H[keep], z=np.asarray(seg["z"])[keep], A=np.asarray(seg["A"])[keep], t=t_new,
               src=np.asarray(seg["src"])[keep], loop_cuts=[c[2] for c in cuts])
    return out


def _collapse_hooks(seg, hook_mm: float = 6.0, ang_deg: float = 60.0) -> Dict[str, Any]:
    """V42.3: ria/móc ở 2 đầu nét: nếu đoạn đầu (<= hook_mm) lệch hướng > ang_deg so với hướng chính của nét
    -> thu các mẫu của móc về điểm gốc móc (bút ấn/nhấc tại chỗ, giữ Z/trục/thời gian)."""
    H = seg["H"]; n = len(H)
    if n < 8:
        return seg
    s = _cum(H)
    if s[-1] < 3 * hook_mm:
        return seg
    newH = H.copy(); cuts = []
    for end in (0, 1):
        Hs = H if end == 0 else H[::-1]
        ss = _cum(Hs)
        k = int(np.searchsorted(ss, hook_mm))
        k2 = int(np.searchsorted(ss, 2.5 * hook_mm))
        if k < 2 or k2 >= len(Hs) or k2 <= k:
            continue
        main = Hs[k2] - Hs[k]
        nm = np.linalg.norm(main)
        if nm < 1e-6:
            continue
        # góc lớn nhất giữa từng bước trong móc và hướng chính
        steps = np.diff(Hs[:k + 1], axis=0)
        ln = np.linalg.norm(steps, axis=1)
        okm = ln > 1e-6
        if not okm.any():
            continue
        cosang = (steps[okm] @ (main / nm)) / ln[okm]
        if float(np.degrees(np.arccos(np.clip(cosang.min(), -1, 1)))) > ang_deg:
            # nắn móc thành đoạn thẳng kéo dài theo hướng chính (lùi từ gốc móc), độ dài = cung gốc (tối đa)
            u = -(main / nm)
            chord = float(np.linalg.norm(Hs[0] - Hs[k]))
            scale = chord / max(float(ss[k]), 1e-9)   # giữ khoảng cách gốc móc -> đầu nét (đầu nét gần như không dịch)
            for m in range(k):
                q = Hs[k] + u * (ss[k] - ss[m]) * scale
                gi = m if end == 0 else n - 1 - m
                newH[gi] = q
            cuts.append(("dau" if end == 0 else "cuoi", round(float(ss[k]), 1)))
    if not cuts:
        return seg
    return dict(seg, H=newH, hook_cuts=cuts)


def _merge_parallel(seg, ink: _Ink, width_from_press, max_gap_mm: float = 3.0, min_sep_arc_mm: float = 6.0, ridge: bool = False) -> Dict[str, Any]:
    """V42.3: hai đường song song (đi rồi quay lại cùng một thân nét, lệch nhau <= max_gap_mm)
    -> đưa cả hai về CÙNG một đường giữa (trung điểm), làm mượt mép chuyển; giữ Z/trục/thời gian."""
    from scipy.spatial import cKDTree
    from scipy.ndimage import gaussian_filter1d
    H = seg["H"]; n = len(H)
    if n < 10:
        return seg
    s = _cum(H)
    tg = np.gradient(H, axis=0); tg /= np.maximum(np.linalg.norm(tg, axis=1, keepdims=True), 1e-9)
    tree = cKDTree(H)
    disp = np.zeros_like(H); wsum = np.zeros(n)
    for i in range(n):
        for j in tree.query_ball_point(H[i], max_gap_mm):
            if abs(s[j] - s[i]) < min_sep_arc_mm or j == i:
                continue
            if float(tg[i] @ tg[j]) > -0.6:     # chỉ cặp ngược chiều (đi - về)
                continue
            d = H[j] - H[i]
            if np.linalg.norm(d) < 0.15:
                continue
            disp[i] += 0.5 * d; wsum[i] += 1.0
    has = wsum > 0
    if has.sum() < 4:
        return seg
    disp[has] /= wsum[has, None]
    if ridge:
        # V42.4: đưa đường chung về TRỤC GIỮA vết mực (leo dốc khoảng cách-tới-mép), tối đa 1,5 mm quanh trung điểm
        mid = H[has] + disp[has]; tgt = mid.copy()
        for _ in range(12):
            e = 0.25
            gx = ink.in_mm(tgt + [e, 0]) - ink.in_mm(tgt - [e, 0]); gy = ink.in_mm(tgt + [0, e]) - ink.in_mm(tgt - [0, e])
            g = np.c_[gx, gy]; gn = np.linalg.norm(g, axis=1, keepdims=True)
            tgt = tgt + 0.15 * g / np.maximum(gn, 1e-9) * (gn > 1e-6)
            dv = tgt - mid; dl = np.linalg.norm(dv, axis=1, keepdims=True)
            tgt = mid + dv * np.minimum(1.0, 1.5 / np.maximum(dl, 1e-9))
        disp[has] = tgt - H[has]
    ds = max(float(np.median(np.diff(s))), 1e-3)
    sig = 1.0 / ds
    disp = np.c_[gaussian_filter1d(disp[:, 0], sig, mode="nearest"), gaussian_filter1d(disp[:, 1], sig, mode="nearest")]
    newH = H + disp
    if np.any(ink.out_mm(newH) > 0.0):
        bad = ink.out_mm(newH) > 0.0
        newH[bad] = H[bad]
    out = dict(seg); out["H"] = newH; out["parallel_merged_pts"] = int(has.sum())
    return out


def _join(segA, segB, path: np.ndarray, ink: _Ink, step: float, press_from_width, zmin: float,
          k_slope: float = 0.6) -> Dict[str, Any]:
    """Nối B vào cuối A bằng đường trong mực `path`; Z nội suy giữa 2 đầu nhưng không làm vết rộng hơn hành lang mực."""
    # kéo căng đường nối trong mực (dung sai 0 -> chỉ cần dây cung nằm trong mực)
    keep = [0]
    i = 0
    n = len(path)
    while i < n - 1:
        j = n - 1
        while j > i + 1 and not ink.seg_ok(path[i], path[j], margin_in=0.25):
            j -= 1
        keep.append(j)
        i = j
    C, sq = _resample_polyline(path[keep], step)
    L = sq[-1] if len(sq) else 0.0
    f = sq / max(L, 1e-9)
    zA, zB = float(segA["z"][-1]), float(segB["z"][0])
    z = (1 - f) * zA + f * zB
    half_w = ink.in_mm(C)  # khoảng cách tới mép mực
    z_cap = np.asarray(press_from_width(np.maximum(2.0 * half_w, 0.5)), float)
    # V42.1: trần Z TRƠN (lấy min trong cửa sổ 6 mm rồi làm mượt 2 mm) để spline bậc 5 của v2_2
    # không vọt Z khi xuất bước d1 3 mm (trước đây trần nhảy theo bề rộng mực từng điểm -> B2 phải hạ d1 xuống 2 mm).
    if len(z_cap) >= 3:
        from scipy.ndimage import minimum_filter1d, gaussian_filter1d
        ds = max(float(np.median(np.diff(sq))) if len(sq) > 1 else step, 1e-3)
        w_min = max(3, int(round(6.0 / ds)) | 1)
        cap_s = gaussian_filter1d(minimum_filter1d(z_cap, size=w_min, mode="nearest"), 2.0 / ds, mode="nearest")
        cap_s = np.minimum(cap_s, z_cap)
        z = np.minimum(z, cap_s)
        z = gaussian_filter1d(z, 1.5 / ds, mode="nearest")
        # nối mềm về đúng Z hai đầu (không nhảy bậc tại chỗ gặp nét cũ)
        ramp = np.clip(np.minimum(sq, L - sq) / 4.0, 0.0, 1.0)
        z = (1 - ramp) * ((1 - f) * zA + f * zB) + ramp * np.minimum(z, cap_s)
    else:
        z = np.minimum(z, z_cap)
    # V42.1: giới hạn độ dốc Z trên đường nối (|dz/ds| <= 0,3) để spline bậc 5 ở bước d1 3 mm không vọt Z;
    # ưu tiên độ trơn hơn trần bề rộng ở gần 2 đầu (chỉ lệch rất ngắn, trong mực đã có).
    z = np.maximum.reduce([z, zA - k_slope * sq, zB - k_slope * (L - sq)])
    for i in range(1, len(z)):
        z[i] = min(z[i], z[i - 1] + k_slope * (sq[i] - sq[i - 1]))
    for i in range(len(z) - 2, -1, -1):
        z[i] = min(z[i], z[i + 1] + k_slope * (sq[i + 1] - sq[i]))
    z = np.maximum(z, zmin)
    from .expressive_path import _slerp
    Ac = _norm(np.array([_slerp(segA["A"][-1], segB["A"][0], float(ff)) for ff in f]))
    vA = float(np.linalg.norm(segA["H"][-1] - segA["H"][-2]) / max(segA["t"][-1] - segA["t"][-2], 1e-6)) if len(segA["H"]) > 1 else 10.0
    vB = float(np.linalg.norm(segB["H"][1] - segB["H"][0]) / max(segB["t"][1] - segB["t"][0], 1e-6)) if len(segB["H"]) > 1 else 10.0
    v = float(np.clip(0.5 * (vA + vB), 5.0, 60.0))
    tC = sq / v
    H = np.vstack([segA["H"], C[1:-1], segB["H"]])
    zz = np.r_[segA["z"], z[1:-1], segB["z"]]
    AA = np.vstack([segA["A"], Ac[1:-1], segB["A"]])
    t1 = segA["t"][-1]
    tt = np.r_[segA["t"], t1 + tC[1:-1], t1 + tC[-1] + segB["t"]]
    src = np.r_[segA["src"], np.full(max(len(C) - 2, 0), segA["src"][-1]), segB["src"]]
    return dict(H=H, z=zz, A=AA, t=tt, src=src, joined=True, join_len_mm=float(L))


def _rebuild(tr: Dict[str, Any], segs: List[Dict[str, Any]], runs: List[np.ndarray], groups: List[List[int]]) -> Dict[str, Any]:
    """Ghép lại tr: giữ nguyên đoạn bay gốc giữa các nhóm, thay phần hạ bút bằng seg mới."""
    P0, A0, t0, on0 = tr["P"], tr["A"], tr["t"], tr["on"]
    pieces = []
    cur = 0
    T = 0.0
    last_t_src = 0.0
    out = dict(P=[], A=[], t=[], on=[], src=[])
    for gi, g in enumerate(groups):
        r0, r1 = runs[g[0]], runs[g[-1]]
        # đoạn bay/trước trước nhóm: chỉ số cur .. r0[0]-1
        if r0[0] > cur:
            sl = np.arange(cur, r0[0])
            out["P"].append(P0[sl]); out["A"].append(A0[sl]); out["on"].append(on0[sl]); out["src"].append(sl)
            out["t"].append(T + (t0[sl] - (t0[cur] if cur < len(t0) else 0.0)))
            T = out["t"][-1][-1] + (t0[r0[0]] - t0[r0[0] - 1])
        seg = segs[gi]
        Az = np.maximum(seg["A"][:, 2], 0.2)
        Pxy = seg["H"] + seg["A"][:, :2] * (seg["z"] / Az)[:, None]
        Pn = np.c_[Pxy, seg["z"]]
        out["P"].append(Pn); out["A"].append(seg["A"]); out["on"].append(np.ones(len(Pn), bool)); out["src"].append(np.asarray(seg["src"]))
        out["t"].append(T + seg["t"])
        T = out["t"][-1][-1]
        cur = r1[-1] + 1
        if cur < len(t0):
            T += (t0[cur] - t0[cur - 1])
    if cur < len(t0):
        sl = np.arange(cur, len(t0))
        out["P"].append(P0[sl]); out["A"].append(A0[sl]); out["on"].append(on0[sl]); out["src"].append(sl)
        out["t"].append(T + (t0[sl] - t0[cur]))
    new = dict(tr)
    new["P"] = np.vstack(out["P"]); new["A"] = np.vstack(out["A"]); new["on"] = np.concatenate(out["on"])
    tt = np.concatenate(out["t"])
    # bảo đảm t tăng nghiêm ngặt
    for i in range(1, len(tt)):
        if tt[i] <= tt[i - 1]:
            tt[i] = tt[i - 1] + 1e-3
    new["t"] = tt
    src = np.clip(np.concatenate(out["src"]).astype(int), 0, len(t0) - 1)
    for key in ("ink_xy", "video_idx", "run_idx"):
        if key in tr and hasattr(tr[key], "__len__") and len(tr[key]) == len(t0):
            new[key] = np.asarray(tr[key])[src]
    if "press" in tr and hasattr(tr["press"], "__len__") and len(tr["press"]) == len(t0):
        pr = np.asarray(tr["press"], float)[src].copy()
        pr[new["on"]] = new["P"][new["on"], 2]
        new["press"] = pr
    new["pen_downs_robot"] = len(groups)
    return new


# ----------------------------------------------------------------------------- đo nhanh để tự kiểm
def _quick(tr, D, ink: _Ink, ep) -> Dict[str, float]:
    sim = ep.simulate_ink(tr, D["ink_mask"].shape)
    sc = ep.score_ink(sim, D["ink_mask"])
    H = _hit(tr["P"], tr["A"])
    rs = _runs(tr["on"])
    out = 0.0; step = 0.0; L = 0.0
    for r in rs:
        h = H[r]
        out = max(out, float(ink.out_mm(h).max()))
        d = np.linalg.norm(np.diff(h, axis=0), axis=1)
        if len(d):
            step = max(step, float(d.max())); L += float(d.sum())
    q = dict(iou=float(sc["iou"]), out=out, step=step, pd=len(rs), L=L, T=float(tr["t"][-1]))
    try:
        from .v40e_quality import spur_audit_metrics
        m = spur_audit_metrics(tr, [], D["ink_mask"], ep.width_from_press, ppm=PPM)
        q["bt"] = float(m["unsup_go_return_max_mm"]); q["gai"] = float(m["gai_edge_out_max_mm"])
    except Exception:
        q["bt"] = 0.0; q["gai"] = 0.0
    return q


def _ok(q, q0, iou_tol, iou_floor: float = 0.0, allow_retrace: bool = False) -> bool:
    """Cổng V42: IoU không giảm quá iou_tol và không dưới sàn (cổng V38 - 0,002 của chữ),
    tâm bút không ra ngoài mực, bước <= 1 mm, KHÔNG sinh thêm đi-về/gai so với trước."""
    return (q["iou"] >= max(q0["iou"] - iou_tol, iou_floor) - 1e-9
            and q["out"] <= max(0.3, q0["out"]) + 1e-6 and q["step"] <= 1.0 + 1e-6
            and (allow_retrace or q.get("bt", 0.0) <= max(q0.get("bt", 0.0), 2.0) + 1e-6)
            and q.get("gai", 0.0) <= max(q0.get("gai", 0.0), 1.0) + (0.1 if allow_retrace else 0.0) + 1e-6)


def apply(tr: Dict[str, Any], D: Dict[str, Any], cfg: Dict[str, Any], ref_n: Optional[int] = None,
          iou_floor: float = 0.0, letter: Optional[str] = None) -> Dict[str, Any]:
    from . import expressive_path as ep
    p = dict(V42_DEFAULTS); p.update({k: cfg[k] for k in V42_DEFAULTS if k in cfg})
    import os as _os
    if _os.environ.get("V42_JOIN_Z_SLOPE"):  # chỉ dùng khi thử nghiệm
        p["v42_join_z_slope"] = float(_os.environ["V42_JOIN_Z_SLOPE"])
    if D.get("ink_mask") is None:
        return tr
    ink = _Ink(D["ink_mask"])
    step = float(p["v42_step_mm"])
    q0 = _quick(tr, D, ink, ep)
    rep = dict(before=q0, joins=[], k=None, accepted_join=False, accepted_straight=False)
    runs = _runs(tr["on"])
    if not runs:
        return tr
    zmin = float(cfg.get("min_press_mm", 0.5))
    # ---- 1. nối nét
    target = int(p["v42_max_pd"])
    if ref_n is not None and ref_n >= 1:
        target = min(target, int(ref_n))
    segs = [_seg_from_run(tr, r) for r in runs]
    groups = [[i] for i in range(len(runs))]
    cur_tr = tr
    q_cur = q0
    while len(segs) > target:
        best = None
        for gi in range(len(segs) - 1):
            a, b = segs[gi]["H"][-1], segs[gi + 1]["H"][0]
            dab = float(np.linalg.norm(b - a))
            lim = min(float(p["v42_join_max_mm"]), float(p["v42_join_ratio"]) * dab + 6.0)
            path = ink.geodesic(a, b, lim)
            if path is None:
                continue
            Lg = float(_cum(path)[-1])
            if Lg > lim:
                continue
            if best is None or Lg < best[0]:
                best = (Lg, gi, path)
        if best is None:
            break
        Lg, gi, path = best
        segs_try = list(segs)
        segs_try[gi:gi + 2] = [_join(segs[gi], segs[gi + 1], path, ink, step, ep.press_from_width, zmin, float(p["v42_join_z_slope"]))]
        groups_try = list(groups)
        groups_try[gi:gi + 2] = [groups[gi] + groups[gi + 1]]
        tr_try = _rebuild(tr, segs_try, runs, groups_try)
        q = _quick(tr_try, D, ink, ep)
        if (_ok(q, q0, p["v42_iou_tol"], iou_floor, allow_retrace=True)
                and q.get("bt", 0.0) <= max(q0.get("bt", 0.0), float(p["v42_join_max_retrace_mm"])) + 1e-6):
            segs, groups, cur_tr, q_cur = segs_try, groups_try, tr_try, q
            rep["joins"].append(dict(len_mm=round(Lg, 2), iou=round(q["iou"], 4), retrace_bt_mm=round(q.get("bt", 0.0), 1)))
            rep["accepted_join"] = True
        else:
            rep["joins"].append(dict(len_mm=round(Lg, 2), rejected=True, iou=round(q["iou"], 4), out=round(q["out"], 2),
                                     bt=round(q.get("bt", 0.0), 1), gai=round(q.get("gai", 0.0), 2)))
            break
    # ---- 2. cắt zigzag/đi-về (nhận ratio đầu tiên qua cổng)
    for rm in p["v42_zz_ratios"]:
        segs_z = [_dezigzag(s_, ink, float(rm)) for s_ in segs]
        if not any(s_.get("zigzag_cuts") for s_ in segs_z):
            continue
        tr_z = _rebuild(tr, segs_z, runs, groups)
        q = _quick(tr_z, D, ink, ep)
        if _ok(q, q0, p["v42_iou_tol"], iou_floor):
            segs, cur_tr, q_cur = segs_z, tr_z, q
            rep["zigzag"] = dict(ratio=float(rm), cuts=[s_.get("zigzag_cuts") for s_ in segs_z])
            break
        rep.setdefault("zigzag_rejected", []).append(dict(ratio=float(rm), iou=round(q["iou"], 4)))
    # ---- 2b. V42.3/V42.4 CHUẨN HÓA 1 ĐƯỜNG + ĐIỂM SẠCH
    relax = float((p.get("v42_md_iou_relax") or {}).get(letter or "", 0.0))
    rep["md_iou_relax"] = relax
    if p.get("v42_mot_duong", True):
        rep["mot_duong"] = {}
        from .v42_diem_sach import clean_seg as _clean_seg

        from .v42_diem_sach import tiny_loops_tr as _tl
        _tl0 = [_tl(cur_tr)]
        # V42.4: độ phủ khung xương mực (thay cho p95 so mẫu): không được để hở nhánh khi bỏ vòng/gộp
        from scipy.spatial import cKDTree as _KD
        try:
            from ..tach_net_muc import stroke_reference as _sr
            _g, _ = _sr.build_skeleton(D["ink_mask"], PPM)
            _SK = np.vstack([e_["pts"] / PPM for e_ in _g.edges.values()]) if _g.edges else None
        except Exception:
            _SK = None

        _po = tr.get("path_order") or {}
        _rr = (tr.get("reference_strokes_report") or _po.get("reference") or {}).get("reg_ref_paper")
        _REF = np.vstack([np.asarray(q_, float) for q_ in _rr]) if _rr else None

        def _cov(tr_):
            Hh = _hit(tr_["P"], tr_["A"])[np.asarray(tr_["on"], bool)]
            if _REF is not None:   # đúng như p95 của audit: max(p95 robot->mẫu, p95 mẫu->robot)
                return float(max(np.percentile(_KD(_REF).query(Hh)[0], 95), np.percentile(_KD(Hh).query(_REF)[0], 95)))
            if _SK is None:
                return 0.0
            return float(np.percentile(_KD(Hh).query(_SK)[0], 95))
        _cov0 = _cov(cur_tr); _covc = [_cov0]
        rep["p95_truoc"] = round(_cov0, 2)

        def _gate(segs_old, segs_new, q, tr_new=None):
            """Trả về '' nếu đạt, ngược lại lý do bị loại."""
            n_loop0 = sum(_collapse_loops(s_, count_only=True) for s_ in segs_old)
            n_loop1 = sum(_collapse_loops(s_, count_only=True) for s_ in segs_new)
            end_shift = max(max(float(np.linalg.norm(a_["H"][0] - b_["H"][0])), float(np.linalg.norm(a_["H"][-1] - b_["H"][-1])))
                            for a_, b_ in zip(segs_old, segs_new))
            why = []
            if end_shift > 1.0: why.append("dau_cuoi")
            if n_loop1 > n_loop0: why.append("them_giao")
            if q["iou"] < max(iou_floor - relax, q0["iou"] - 0.004 - relax) - 1e-9: why.append("iou")
            if q["out"] > max(0.3, q0["out"]) + 1e-6: why.append("out")
            if q["step"] > 1.0 + 1e-6: why.append("step")
            if q.get("gai", 0.0) > max(q0.get("gai", 0.0), 1.0) + 0.1 + 1e-6: why.append("gai")
            if not why and tr_new is not None and _tl(tr_new) > _tl0[0]: why.append("vong_nho")
            if not why and tr_new is not None:
                c_ = _cov(tr_new)
                if c_ > _cov0 + 0.5 or (_REF is not None and c_ > min(max(_covc[0], 5.8) + 0.05, max(_covc[0], 5.97))): why.append("p95")
            return ",".join(why)

        from .v42_diem_sach import ria_points as _spk0, DUP_XY_MM as _DXY

        def _dirt(ss):
            n_ = 0
            for s_ in ss:
                H_ = s_["H"]
                n_ += len(_spk0(H_)) + _collapse_loops(s_, count_only=True)
                n_ += int(np.sum((np.linalg.norm(np.diff(H_, axis=0), axis=1) < _DXY) & (np.abs(np.diff(np.asarray(s_["z"]))) < 0.01)))
            return n_

        _tat = set((_os.environ.get("V42_TAT_OP") or "").split(","))  # chỉ dùng khi thử nghiệm

        def _try(name, segs_new):
            nonlocal segs, cur_tr, q_cur
            if all(c is s_ for c, s_ in zip(segs_new, segs)) or name in _tat:
                return None
            if name in ("vong_le", "vong_chieu", "diem_trung", "quay_dau", "quay_dau_le") and _dirt(segs_new) >= _dirt(segs):
                rep["mot_duong"].setdefault(name + "_bi_loai", []).append(dict(ly_do="khong_sach_hon"))
                return False
            tr_c = _rebuild(tr, segs_new, runs, groups)
            q = _quick(tr_c, D, ink, ep)
            why = _gate(segs, segs_new, q, tr_c)
            if not why:
                segs, cur_tr, q_cur = segs_new, tr_c, q
                _tl0[0] = _tl(tr_c); _covc[0] = _cov(tr_c)
                rep["mot_duong"].setdefault(name, []).append(dict(iou=round(q["iou"], 4)))
                return True
            rep["mot_duong"].setdefault(name + "_bi_loai", []).append(dict(ly_do=why, iou=round(q["iou"], 4), out=round(q["out"], 2),
                                                                           step=round(q["step"], 2), gai=round(q.get("gai", 0.0), 2)))
            return False

        ops = [("vong", lambda s_: _collapse_loops(s_, min_width=0.0)),   # như V42.3: cắt mọi giao điểm <= 20 mm
               ("ria", lambda s_: _collapse_hooks(s_)),
               ("song_song", lambda s_: _merge_parallel(s_, ink, ep.width_from_press))]
        for name, fn in ops:
            if _try(name, [fn(s_) for s_ in segs]) is False and len(segs) > 1:
                for si in range(len(segs)):   # thử từng nét
                    segs_new = list(segs); segs_new[si] = fn(segs[si]); _try(name, segs_new)
            if name == "song_song" and "song_song" not in rep["mot_duong"] and not _os.environ.get("V42_TAT_TRUC"):
                def fr(s_):
                    m_ = _merge_parallel(s_, ink, ep.width_from_press, ridge=True)
                    if m_ is s_:
                        return s_
                    # gộp xong 2 đường trùng nhau -> giao điểm số học nhỏ: chiếu lại thành 1 đường (giữ mẫu Z/trục/thời gian)
                    return m_
                if _try("song_song_truc", [fr(s_) for s_ in segs]) is False and len(segs) > 1:
                    for si in range(len(segs)):
                        segs_new = list(segs); segs_new[si] = fr(segs[si]); _try("song_song_truc", segs_new)
        if p.get("v42_diem_sach", True):
            # bỏ từng vòng nhỏ còn lại (vòng nào qua cổng thì bỏ)
            for si in range(len(segs)):
                k = 0
                for _ in range(12):
                    nl = _collapse_loops(segs[si], count_only=True)
                    if k >= nl:
                        break
                    segs_new = list(segs); segs_new[si] = _collapse_loops(segs[si], only=k)
                    if not _try("vong_le", segs_new):
                        segs_new = list(segs); segs_new[si] = _collapse_loops(segs[si], only=k, project=True)
                        if not _try("vong_chieu", segs_new):
                            k += 1
            # điểm trùng + quay đầu vi mô
            _try("diem_trung", [_clean_seg(s_, spikes=False) for s_ in segs])
            if not _try("quay_dau", [_clean_seg(s_, dups=False) for s_ in segs]):
                from .v42_diem_sach import ria_points as _spk
                for si in range(len(segs)):   # nắn từng điểm quay đầu, điểm nào qua cổng thì nhận
                    k = 0
                    for _ in range(30):
                        sp = [x for x in _spk(segs[si]["H"]) if 0 < x < len(segs[si]["H"]) - 1]
                        if k >= len(sp):
                            break
                        segs_new = list(segs); segs_new[si] = _clean_seg(segs[si], dups=False, only_spike=k)
                        if segs_new[si] is segs[si] or not _try("quay_dau_le", segs_new):
                            k += 1
    # ---- 3. làm thẳng tổng quát (tùy chọn)
    for k in p["v42_k_list"]:
        segs_s = [_straighten(s, ink, float(k), float(p["v42_tol_max_mm"]), step, ep.width_from_press) for s in segs]
        tr_s = _rebuild(tr, segs_s, runs, groups)
        q = _quick(tr_s, D, ink, ep)
        if _ok(q, q0, p["v42_iou_tol"], iou_floor):
            cur_tr, q_cur = tr_s, q
            rep["k"] = float(k)
            rep["accepted_straight"] = True
            break
    rep["after"] = q_cur
    cur_tr = dict(cur_tr)
    cur_tr["v42_report"] = rep
    return cur_tr
