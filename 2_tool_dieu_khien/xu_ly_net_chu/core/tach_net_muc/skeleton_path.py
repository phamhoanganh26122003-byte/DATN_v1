"""V38 — MỘT LƯỢT BÚT THEO KHUNG XƯƠNG CHỮ (Medial Axis Transform).

Nguyên lý
---------
Mỗi điểm p trên trục giữa (khung xương) của vết mực có một đường tròn nội tiếp lớn nhất bán kính r(p).
Hợp của mọi đường tròn đó chính là hình chữ (biến đổi trục giữa - MAT). Vết bút lông được mô phỏng là
một hình tròn đường kính w(z) đặt tại chỗ trục bút cắt mặt giấy. Vậy nếu tâm vết bút đi đúng trên khung
xương, với w = 2 r(p), thì robot tái tạo được hình chữ chỉ bằng MỘT lượt cho mỗi nhánh khung xương:
không đi lại, không lượt bù, không tràn ra ngoài (đường tròn nội tiếp luôn nằm trong mực).

Các bước
--------
1. Khung xương 1 px của mặt nạ mực (4 px/mm) + bản đồ khoảng cách (bán kính nội tiếp).
2. Dựng đồ thị: nút = đầu mút / điểm rẽ nhánh, cạnh = chuỗi điểm khung xương có bán kính.
3. Làm sạch đồ thị:
   - tỉa đầu nhánh về TÂM ĐỐM: bỏ dần các điểm cuối có đường tròn nằm trọn trong đường tròn của điểm khác
     (đầu nét tròn/đốm mực -> đầu nhánh dừng đúng ở tâm đốm, đường kính vết = đường kính đốm; đuôi nét nhọn
     không bị cắt vì các đường tròn nhỏ dần không nằm trong nhau);
   - tỉa gai: nhánh cụt có diện tích mực đóng góp riêng < ngưỡng (răng cưa mép mực) bị bỏ;
   - gộp các cạnh rất ngắn giữa hai điểm rẽ (một chỗ giao nét dày bị khung xương tách làm hai nút).
4. Khớp thứ tự viết của video (các lượt bút đã được map-matching trên mực) lên đồ thị: mỗi cạnh được gán cho
   lượt bút phủ nó nhiều nhất, theo thời điểm và chiều bút đi trong video.
5. Lập các nét robot: nối các cạnh liên tiếp chung nút thành một nét liền; MỖI CẠNH CHỈ VẼ MỘT LẦN.
   Cạnh video không đi đủ (đốm sau móc, đầu nét nghịch phong) được nối MỘT CHIỀU vào đầu nét (hạ bút tại
   tâm đốm rồi đi tiếp) hoặc cuối nét (đi tiếp tới tâm đốm rồi nhấc); nếu không nối được thì thành một nét
   ngắn riêng đi từ đầu rộng về đầu hẹp.

Trạng thái: PROVISIONAL - đánh giá bằng mô hình vết bút ấn->rộng của bút người, chưa đo trên robot thật.
"""
from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from scipy.spatial import cKDTree

SKELETON_VERSION = "V38_SKELETON_ONE_PASS_20261208"
_NB = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


# ----------------------------------------------------------------------------- khung xương + khoảng cách
def _thin(mask: np.ndarray) -> np.ndarray:
    import cv2
    m = (np.asarray(mask) > 0).astype(np.uint8) * 255
    try:
        return cv2.ximgproc.thinning(m, thinningType=cv2.ximgproc.THINNING_ZHANGSUEN) > 0
    except Exception:                                    # không có opencv-contrib: bản NumPy trong dự án
        from .ink_stroke_extractor import zhang_suen_thinning
        return zhang_suen_thinning(m > 0) > 0


class _Graph:
    """Đồ thị khung xương. Toạ độ điểm theo pixel (x, y); r = bán kính nội tiếp (pixel)."""

    def __init__(self):
        self.nodes: Dict[int, Dict[str, Any]] = {}
        self.edges: Dict[int, Dict[str, Any]] = {}
        self._nid = 0
        self._eid = 0

    def add_node(self, xy, r) -> int:
        self._nid += 1
        self.nodes[self._nid] = dict(xy=np.asarray(xy, float), r=float(r))
        return self._nid

    def add_edge(self, u: int, v: int, pts: np.ndarray, r: np.ndarray) -> int:
        self._eid += 1
        self.edges[self._eid] = dict(u=u, v=v, pts=np.asarray(pts, float), r=np.asarray(r, float))
        return self._eid

    def incident(self, n: int) -> List[int]:
        return [k for k, e in self.edges.items() if e["u"] == n or e["v"] == n]

    def degree(self, n: int) -> int:
        return sum((e["u"] == n) + (e["v"] == n) for e in self.edges.values())

    @staticmethod
    def length(e) -> float:
        p = e["pts"]
        return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) if len(p) > 1 else 0.0


def _build_graph(mask: np.ndarray, dist: np.ndarray) -> _Graph:
    sk = _thin(mask)
    ys, xs = np.nonzero(sk)
    pix = set(zip(ys.tolist(), xs.tolist()))
    H, W = sk.shape

    def nbrs(p):
        y, x = p
        return [(y + dy, x + dx) for dy, dx in _NB if (y + dy, x + dx) in pix]

    deg = {p: len(nbrs(p)) for p in pix}
    nodepix = {p for p, d in deg.items() if d != 2}
    # cụm điểm nút (điểm rẽ của khung xương 8-liên thông thường là 2-4 pixel sát nhau)
    cluster: Dict[Tuple[int, int], int] = {}
    g = _Graph()
    for p in nodepix:
        if p in cluster:
            continue
        stack, comp = [p], []
        cluster[p] = -1
        while stack:
            q = stack.pop()
            comp.append(q)
            for t in nbrs(q):
                if t in nodepix and t not in cluster:
                    cluster[t] = -1
                    stack.append(t)
        cy = float(np.mean([c[0] for c in comp]))
        cx = float(np.mean([c[1] for c in comp]))
        rr = max(float(dist[c]) for c in comp)
        nid = g.add_node((cx, cy), rr)
        for c in comp:
            cluster[c] = nid
    visited = set()

    def walk(start, first):
        path = [start, first]
        prev, cur = start, first
        while cur not in nodepix:
            visited.add(cur)
            nxt = [t for t in nbrs(cur) if t != prev and t not in path[-3:]]
            if not nxt:
                break
            # ưu tiên đi tiếp thẳng (tránh rẽ vào pixel góc của bậc thang)
            if len(nxt) > 1:
                d = np.array(cur) - np.array(prev)
                nxt.sort(key=lambda t: -float(np.dot(np.array(t) - np.array(cur), d)))
            prev, cur = cur, nxt[0]
            if cur in visited and cur not in nodepix:
                break
            path.append(cur)
        return path

    seen_direct = set()
    for p in nodepix:
        for q in nbrs(p):
            if q in nodepix:
                if cluster[q] != cluster[p]:
                    key = tuple(sorted([p, q]))
                    if key not in seen_direct:
                        seen_direct.add(key)
                        arr = np.array([p, q], float)
                        g.add_edge(cluster[p], cluster[q], arr[:, ::-1], np.array([dist[p], dist[q]], float))
                continue
            if q in visited:
                continue
            path = walk(p, q)
            end = path[-1]
            if end not in nodepix:          # nhánh đứt (hiếm) -> đầu mút mới
                cluster[end] = g.add_node((end[1], end[0]), dist[end])
                nodepix.add(end)
            arr = np.array(path, float)
            g.add_edge(cluster[p], cluster[end], arr[:, ::-1], np.array([dist[c] for c in path], float))
    # vòng kín không có nút (chữ O viết liền): chọn một điểm làm nút
    rest = [p for p in pix if p not in nodepix and p not in visited]
    rest_set = set(rest)
    while rest_set:
        p = next(iter(rest_set))
        nid = g.add_node((p[1], p[0]), dist[p])
        nodepix.add(p)
        cluster[p] = nid
        nb = nbrs(p)
        if not nb:
            rest_set.discard(p)
            continue
        path = walk(p, nb[0])
        if path[-1] != p:
            path.append(p)
        for c in path:
            rest_set.discard(c)
        arr = np.array(path, float)
        g.add_edge(nid, nid, arr[:, ::-1], np.array([dist[c] for c in path], float))
    return g


# ----------------------------------------------------------------------------- làm sạch đồ thị
def _merge_deg2(g: _Graph) -> None:
    changed = True
    while changed:
        changed = False
        for n in list(g.nodes):
            inc = g.incident(n)
            if len(inc) != 2 or g.degree(n) != 2:
                continue
            a, b = (g.edges[inc[0]], g.edges[inc[1]])
            if inc[0] == inc[1]:
                continue
            # hướng: a kết thúc ở n, b bắt đầu ở n
            pa, ra = (a["pts"], a["r"]) if a["v"] == n else (a["pts"][::-1], a["r"][::-1])
            ua = a["u"] if a["v"] == n else a["v"]
            pb, rb = (b["pts"], b["r"]) if b["u"] == n else (b["pts"][::-1], b["r"][::-1])
            vb = b["v"] if b["u"] == n else b["u"]
            del g.edges[inc[0]], g.edges[inc[1]]
            g.add_edge(ua, vb, np.vstack([pa, pb[1:]]), np.r_[ra, rb[1:]])
            del g.nodes[n]
            changed = True
            break


def _trim_contained_end(pts: np.ndarray, r: np.ndarray, eps: float) -> int:
    """Số điểm ở đầu chuỗi có đường tròn nằm trọn trong đường tròn của một điểm phía sau."""
    n = len(pts)
    k = 0
    while k < n - 2:
        d = np.linalg.norm(pts[k + 1:] - pts[k], axis=1)
        if np.any(d + r[k] <= r[k + 1:] + eps):
            k += 1
        else:
            break
    return k


def _trim_leaf_ends(g: _Graph, eps: float) -> int:
    cut = 0
    for k, e in list(g.edges.items()):
        for end in ("u", "v"):
            n = e[end]
            if g.degree(n) != 1:
                continue
            pts, r = (e["pts"], e["r"]) if end == "u" else (e["pts"][::-1], e["r"][::-1])
            m = _trim_contained_end(pts, r, eps)
            if m <= 0:
                continue
            pts, r = pts[m:], r[m:]
            cut += m
            e["pts"], e["r"] = (pts, r) if end == "u" else (pts[::-1], r[::-1])
            g.nodes[n]["xy"], g.nodes[n]["r"] = pts[0].copy(), float(r[0])
    return cut


def _disk_mask(shape, pts: np.ndarray, r: np.ndarray) -> np.ndarray:
    import cv2
    m = np.zeros(shape, np.uint8)
    for (x, y), rr in zip(pts, r):
        cv2.circle(m, (int(round(x)), int(round(y))), max(int(round(rr)), 1), 1, -1)
    return m


def _prune_spurs(g: _Graph, ink: np.ndarray, min_area_px: float, eps: float, max_iter: int = 400) -> int:
    """Bỏ lần lượt nhánh cụt có phần mực đóng góp riêng nhỏ nhất (< min_area_px)."""
    pruned = 0
    shape = ink.shape
    masks = {k: _disk_mask(shape, e["pts"], e["r"]) for k, e in g.edges.items()}
    cnt = np.zeros(shape, np.int16)
    for m in masks.values():
        cnt += m
    for _ in range(max_iter):
        best = None
        for k, e in g.edges.items():
            leaf = [n for n in (e["u"], e["v"]) if g.degree(n) == 1]
            if not leaf or (g.degree(e["u"]) == 1 and g.degree(e["v"]) == 1):
                continue                     # thành phần riêng lẻ (dấu chấm) không phải gai
            own = (masks[k] > 0) & (cnt - masks[k] == 0) & ink
            a = float(own.sum())
            if a < min_area_px and (best is None or a < best[0]):
                best = (a, k)
        if best is None:
            break
        k = best[1]
        e = g.edges.pop(k)
        cnt -= masks.pop(k)
        for n in (e["u"], e["v"]):
            if n in g.nodes and g.degree(n) == 0:
                del g.nodes[n]
        pruned += 1
        _merge_deg2(g)
        _trim_leaf_ends(g, eps)
        masks = {kk: (masks[kk] if kk in masks else _disk_mask(shape, ee["pts"], ee["r"])) for kk, ee in g.edges.items()}
        cnt = np.zeros(shape, np.int16)
        for m in masks.values():
            cnt += m
    return pruned


def _contract_short(g: _Graph, frac: float = 0.8) -> int:
    """Gộp cạnh ngắn giữa hai điểm rẽ (khung xương tách một chỗ giao nét dày thành hai nút)."""
    done = 0
    changed = True
    while changed:
        changed = False
        for k, e in list(g.edges.items()):
            u, v = e["u"], e["v"]
            if u == v or g.degree(u) < 3 or g.degree(v) < 3:
                continue
            L = _Graph.length(e)
            if L > frac * max(g.nodes[u]["r"], g.nodes[v]["r"]):
                continue
            del g.edges[k]
            for e2 in g.edges.values():
                if e2["u"] == v:
                    e2["u"] = u
                    e2["pts"] = np.vstack([g.nodes[u]["xy"][None], e2["pts"]])
                    e2["r"] = np.r_[g.nodes[u]["r"], e2["r"]]
                if e2["v"] == v:
                    e2["v"] = u
                    e2["pts"] = np.vstack([e2["pts"], g.nodes[u]["xy"][None]])
                    e2["r"] = np.r_[e2["r"], g.nodes[u]["r"]]
            g.nodes[u]["r"] = max(g.nodes[u]["r"], g.nodes[v]["r"])
            del g.nodes[v]
            done += 1
            changed = True
            break
    return done


def _drop_tiny_loops(g: _Graph, frac: float = 2.5) -> int:
    """Vòng tự khép ngắn (u == v, dài < frac x bán kính nút) - sinh ra khi gộp hai nút sát nhau: nằm trọn trong
    đường tròn của nút, bỏ đi."""
    n = 0
    for k, e in list(g.edges.items()):
        if e["u"] == e["v"] and _Graph.length(e) < frac * max(g.nodes[e["u"]]["r"], float(np.max(e["r"]))):
            del g.edges[k]
            n += 1
    return n


def build_skeleton(ink_mask: np.ndarray, ppm: float = 4.0, spur_area_mm2: Optional[float] = None,
                   trim_eps_mm: float = 0.2, r_max_mm: Optional[float] = None,
                   hole_fill_mm2: float = 4.0) -> Tuple[_Graph, Dict[str, Any]]:
    import cv2
    m = (np.asarray(ink_mask) > 0).astype(np.uint8)
    # lấp lỗ li ti / răng cưa 1 px ở mép (không đổi hình nét)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    # lấp CHẤM TRẮNG li ti trong lòng nét (< hole_fill_mm2, vệt khô của bút): bút robot ướt mực phủ kín; nếu giữ lại,
    # mỗi chấm tạo một vòng khung xương quanh nó. Lòng chữ thật (kể cả vòng nhỏ của R, Đ, Ư: 20-80 mm²) được giữ.
    d0 = cv2.distanceTransform(m, cv2.DIST_L2, 5)
    rr0 = d0[d0 > 0]
    w_est = 2.0 * float(np.median(rr0[rr0 >= np.percentile(rr0, 50)])) / ppm if len(rr0) else 10.0
    nb, lab, stt, _ = cv2.connectedComponentsWithStats((m == 0).astype(np.uint8), 4)
    H0, W0 = m.shape
    holes_filled = 0
    for i in range(1, nb):
        x, y, w_, h_, a = stt[i]
        if x == 0 or y == 0 or x + w_ >= W0 or y + h_ >= H0:
            continue                                   # nền ngoài chữ
        if a / ppm / ppm < hole_fill_mm2:
            m[lab == i] = 1
            holes_filled += 1
    # khoảng cách tới TÂM pixel nền -> bán kính nội tiếp thật nhỏ hơn nửa pixel (tránh lấn mép 1 px)
    dist = np.maximum(cv2.distanceTransform(m, cv2.DIST_L2, cv2.DIST_MASK_PRECISE) - 0.5, 0.0)
    dist[m == 0] = 0.0
    n_capped = 0
    if r_max_mm:
        # MAT CÓ TRẦN BÁN KÍNH: vết bút lớn nhất có hạn (ấn tối đa). Ở đốm to hơn vết lớn nhất, đường tròn bị chặn
        # nên các điểm khung xương đi xuyên đốm không còn "nằm trọn" trong nhau -> nhánh được giữ lại và bút trượt
        # MỘT chiều qua đốm với vết lớn nhất thay vì đứng ở tâm (không phủ được mép đốm).
        rc = float(r_max_mm) * ppm
        n_capped = int((dist > rc).sum())
        dist = np.minimum(dist, rc)
    g = _build_graph(m, dist)
    n_raw = len(g.edges)
    # góc chữ L 3-4 pixel của khung xương 8-liên thông tạo vòng tam giác giả quanh một nút: bỏ trước mọi bước khác
    for k_, e_ in list(g.edges.items()):
        if e_["u"] == e_["v"] and len(e_["pts"]) <= 5:
            del g.edges[k_]
    eps = trim_eps_mm * ppm
    _merge_deg2(g)
    contracted = _contract_short(g)
    _drop_tiny_loops(g)
    _merge_deg2(g)
    _trim_leaf_ends(g, eps)
    rr = dist[dist > 0]
    w_med = 2.0 * float(np.median(rr[rr >= np.percentile(rr, 50)])) / ppm if len(rr) else 10.0
    if spur_area_mm2 is None:
        spur_area_mm2 = max(2.0, 0.02 * w_med * w_med)
    pruned = _prune_spurs(g, m > 0, spur_area_mm2 * ppm * ppm, eps)
    contracted += _contract_short(g)
    loops_removed = _drop_tiny_loops(g)
    _merge_deg2(g)
    _trim_leaf_ends(g, eps)
    rep = dict(version=SKELETON_VERSION, raw_edges=n_raw, edges=len(g.edges), nodes=len(g.nodes),
               spurs_pruned=pruned, junctions_contracted=contracted, capped_px=n_capped, holes_filled=holes_filled,
               tiny_loops_removed=loops_removed, spur_area_mm2=round(spur_area_mm2, 2),
               stroke_width_median_mm=round(w_med, 2))
    return g, dict(rep, dist=dist, mask=m)


# ----------------------------------------------------------------------------- khớp thứ tự video lên đồ thị
def _resample(P: np.ndarray, step: float) -> np.ndarray:
    P = np.asarray(P, float)
    if len(P) < 2:
        return P
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    if d[-1] < step:
        return P[[0, -1]]
    ss = np.linspace(0, d[-1], int(d[-1] / step) + 1)
    return np.c_[np.interp(ss, d, P[:, 0]), np.interp(ss, d, P[:, 1])]


def _monotone_pieces(seg: np.ndarray, hyst: int = 3) -> List[Tuple[int, int, int]]:
    """Tách dãy chỉ số thành các chặng đơn điệu; chỉ tính là quay đầu khi lùi quá `hyst` điểm."""
    seg = np.asarray(seg, int)
    n = len(seg)
    if n < 2:
        return [(0, 0, 1)]
    out = []
    a, sg = 0, 0
    ext = 0                     # vị trí cực trị hiện tại của chặng
    for b in range(1, n):
        if sg == 0:
            if abs(seg[b] - seg[a]) >= 1:
                sg = 1 if seg[b] > seg[a] else -1
                ext = b
            continue
        if (seg[b] - seg[ext]) * sg > 0:
            ext = b
        elif (seg[ext] - seg[b]) * sg >= hyst:
            out.append((a, ext, sg))
            a, sg = ext, -sg
            ext = b
    out.append((a, ext if sg != 0 else n - 1, sg if sg != 0 else 1))
    return out


def _assign_edges(g: _Graph, runs_mm: List[np.ndarray], ppm: float, tol_mm: float = 1.0,
                  min_cov: float = 0.5) -> Dict[int, Dict[str, Any]]:
    """Mỗi cạnh -> lượt video phủ nó nhiều nhất: (run, thời điểm, chiều)."""
    keys, pts_all, r_all, idx_all = [], [], [], []
    for k, e in g.edges.items():
        n = len(e["pts"])
        keys += [k] * n
        pts_all.append(e["pts"] / ppm)
        r_all.append(e["r"] / ppm)
        idx_all.append(np.arange(n))
    if not keys:
        return {}
    keys = np.array(keys)
    P = np.vstack(pts_all)
    R = np.r_[tuple(r_all)]
    I = np.r_[tuple(idx_all)]
    tree = cKDTree(P)
    best: Dict[int, Dict[str, Any]] = {}
    for ri, run in enumerate(runs_mm):
        q = _resample(run, 0.5)
        if len(q) < 1:
            continue
        d, j = tree.query(q)
        ok = d <= R[j] + tol_mm
        ek = np.where(ok, keys[j], -1)
        ix = I[j]
        # đoạn liên tiếp trên cùng một cạnh
        i = 0
        while i < len(q):
            if ek[i] < 0:
                i += 1
                continue
            k = ek[i]
            j0 = i
            while i + 1 < len(q) and ek[i + 1] == k:
                i += 1
            seg = ix[j0:i + 1]
            n = len(g.edges[k]["pts"])
            # chặng đơn điệu dài nhất trong đoạn (bút đi tới rồi lùi trên cùng nhánh); lùi < hyst px là nhiễu chiếu
            cov, dirn, tmid = 0.0, 1, 0.5 * (j0 + i)
            for a_, b_, sg in _monotone_pieces(seg, hyst=3):
                span = abs(int(seg[b_]) - int(seg[a_])) / max(n - 1, 1)
                if span > cov:
                    cov, dirn, tmid = span, (1 if sg >= 0 else -1), j0 + 0.5 * (a_ + b_)
            cur = best.get(k)
            if cur is None or cov > cur["cov"] + 1e-9:
                best[k] = dict(run=ri, t=float(tmid), cov=float(cov), dir=dirn)
            i += 1
    L = {k: _Graph.length(e) / ppm for k, e in g.edges.items()}
    out = {}
    for k, b in best.items():
        rmax = float(np.max(g.edges[k]["r"])) / ppm
        if b["cov"] >= min_cov or L[k] <= 2.2 * rmax:      # cạnh ngắn (cỡ bề rộng nét): chạm là tính
            out[k] = b
    return out


# ----------------------------------------------------------------------------- lập nét: mỗi cạnh một lần
class _Trail:
    def __init__(self, run: int, t: float):
        self.run, self.t = run, t
        self.items: List[Tuple[int, int]] = []          # (edge, +1 xuôi u->v / -1 ngược)
        self.start = self.end = None

    def nodes_of(self, g, k, d):
        e = g.edges[k]
        return (e["u"], e["v"]) if d > 0 else (e["v"], e["u"])

    def append(self, g, k, d):
        a, b = self.nodes_of(g, k, d)
        if not self.items:
            self.start = a
        self.items.append((k, d))
        self.end = b

    def prepend(self, g, k, d):
        a, b = self.nodes_of(g, k, d)
        if not self.items:
            self.end = b
        self.items.insert(0, (k, d))
        self.start = a


def plan_trails(g: _Graph, assign: Dict[int, Dict[str, Any]], ppm: float) -> Tuple[List[_Trail], Dict[str, Any]]:
    trails: List[_Trail] = []
    by_run: Dict[int, List[Tuple[float, int, int]]] = {}
    for k, a in assign.items():
        by_run.setdefault(a["run"], []).append((a["t"], k, a["dir"]))
    for run in sorted(by_run):
        cur: Optional[_Trail] = None
        for t, k, d in sorted(by_run[run]):
            e = g.edges[k]
            ent, ext = (e["u"], e["v"]) if d > 0 else (e["v"], e["u"])
            if cur is not None and cur.items:
                if ent == cur.end:
                    cur.append(g, k, d)
                    continue
                if ext == cur.end and _Graph.length(e) / ppm <= 2.2 * float(np.max(e["r"])) / ppm:
                    cur.append(g, k, -d)                   # cạnh ngắn chiều chưa rõ: lật cho liền nét
                    continue
                if cur.start in (ent, ext) and len(cur.items) == 1:
                    # nét mới có 1 cạnh mà cạnh kế nối vào ĐẦU của nó: video đi ngược (nghịch phong) rồi xuôi
                    k0, d0 = cur.items[0]
                    a0, b0 = cur.nodes_of(g, k0, d0)
                    cur.items, cur.start, cur.end = [], None, None
                    cur.append(g, k0, -d0)
                    if ent == cur.end:
                        cur.append(g, k, d)
                    else:
                        cur.append(g, k, -d)
                    continue
                trails.append(cur)
            cur = _Trail(run, t)
            cur.append(g, k, d)
        if cur is not None and cur.items:
            trails.append(cur)
    used = {k for tr in trails for k, _ in tr.items}
    left = [k for k in g.edges if k not in used]
    attached_head = attached_tail = 0
    changed = True
    while changed and left:
        changed = False
        for k in sorted(left, key=lambda kk: -_Graph.length(g.edges[kk])):
            e = g.edges[k]
            ru, rv = float(e["r"][0]), float(e["r"][-1])
            best = None
            for tr in trails:
                for node, free_r, d_pre, d_app in ((e["u"], rv, -1, 1), (e["v"], ru, 1, -1)):
                    # node = đầu cạnh chạm vào nét; free_r = bán kính ở đầu tự do
                    if tr.start == node:
                        sc = free_r + 0.5                   # đầu tự do rộng -> hạ bút tại đó (đặt bút/đốm)
                        if best is None or sc > best[0]:
                            best = (sc, tr, "head", d_pre)
                    if tr.end == node:
                        sc = (2.0 * float(np.median(e["r"])) - free_r)   # đầu tự do hẹp -> đi tiếp rồi nhấc (thu bút)
                        if best is None or sc > best[0]:
                            best = (sc, tr, "tail", d_app)
            if best is None:
                continue
            _, tr, where, d = best
            if where == "head":
                tr.prepend(g, k, d)
                attached_head += 1
            else:
                tr.append(g, k, d)
                attached_tail += 1
            left.remove(k)
            changed = True
            break
    standalone = 0
    for k in left:
        e = g.edges[k]
        d = 1 if float(e["r"][0]) >= float(e["r"][-1]) else -1       # từ đầu rộng về đầu hẹp
        # chèn sau nét đã chạm vào một trong hai nút (nếu có), giữ thứ tự viết
        pos = len(trails)
        for i, tr in enumerate(trails):
            nodes = {tr.start, tr.end}
            for kk, dd in tr.items:
                nodes |= {g.edges[kk]["u"], g.edges[kk]["v"]}
            if e["u"] in nodes or e["v"] in nodes:
                pos = i + 1
        nt = _Trail(trails[pos - 1].run if pos > 0 and trails else 0, 0.0)
        nt.append(g, k, d)
        trails.insert(pos, nt)
        standalone += 1
    rep = dict(trails=len(trails), edges_from_video=len(assign), attached_head=attached_head,
               attached_tail=attached_tail, standalone_edges=standalone)
    return trails, rep


def trail_polyline(g: _Graph, tr: _Trail, ppm: float) -> Tuple[np.ndarray, np.ndarray]:
    P, R = [], []
    for k, d in tr.items:
        e = g.edges[k]
        p, r = (e["pts"], e["r"]) if d > 0 else (e["pts"][::-1], e["r"][::-1])
        if P and len(p):
            p, r = p[1:], r[1:]
        P.append(p)
        R.append(r)
    P = np.vstack(P) / ppm if P else np.zeros((0, 2))
    R = np.r_[tuple(R)] / ppm if R else np.zeros(0)
    # bỏ điểm trùng
    keep = np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-6] if len(P) > 1 else np.ones(len(P), bool)
    P, R = P[keep], R[keep]
    if len(P) == 1 or (len(P) >= 2 and np.linalg.norm(P[-1] - P[0]) < 0.6 and
                       np.linalg.norm(np.diff(P, axis=0), axis=1).sum() < 0.8):
        c = P[int(np.argmax(R))]                     # dấu chấm: chấm tại tâm, ấn theo đường kính
        P = np.array([c - [0.4, 0.0], c, c + [0.4, 0.0]])
        R = np.full(3, float(R.max()))
    return P, R


def _disk(rad: int) -> np.ndarray:
    y, x = np.ogrid[-rad:rad + 1, -rad:rad + 1]
    return (x * x + y * y) <= rad * rad


def optimize_widths(polys: List[np.ndarray], radii: List[np.ndarray], ink_mask: np.ndarray, ppm: float,
                    ratio: float = 0.95, lookahead: int = 8, max_expand_mm: float = 5.0, max_expand_frac: float = 0.8,
                    r_max_mm: Optional[float] = None, passes: int = 2) -> Tuple[List[np.ndarray], Dict[str, Any]]:
    """Nới bán kính vết bút tại từng điểm theo biên lợi IoU (MỘT đường bút, chỉ đổi độ ấn).
    Bắt đầu từ đường tròn nội tiếp (không tràn). Thử nới r -> r+k (k = 1..lookahead px); nhận k lớn nhất mà
    phần mực MỚI phủ >= ratio x phần tràn MỚI (ratio = 0,95 ~ điểm hoà vốn của IoU khi IoU ~ 0,95).
    Giới hạn: r <= r0 + min(max_expand_mm, max_expand_frac * r0) và r <= r_max_mm (vết lớn nhất của bút)."""
    ink = np.asarray(ink_mask) > 0
    H, W = ink.shape
    paint = np.zeros((H, W), bool)
    P_px = [np.asarray(p, float) * ppm for p in polys]
    R_px = [np.maximum(np.round(np.asarray(r, float) * ppm).astype(int), 1) for r in radii]
    disks: Dict[int, np.ndarray] = {}

    def D(rad):
        if rad not in disks:
            disks[rad] = _disk(rad)
        return disks[rad]

    def win(cx, cy, rad):
        x0, x1, y0, y1 = cx - rad, cx + rad + 1, cy - rad, cy + rad + 1
        dx0, dy0 = max(0, -x0), max(0, -y0)
        dx1, dy1 = (2 * rad + 1) - max(0, x1 - W), (2 * rad + 1) - max(0, y1 - H)
        return (slice(max(y0, 0), min(y1, H)), slice(max(x0, 0), min(x1, W))), (slice(dy0, dy1), slice(dx0, dx1))

    for P, R in zip(P_px, R_px):
        for (x, y), rr in zip(np.round(P).astype(int), R):
            ws, ds = win(x, y, rr)
            paint[ws] |= D(rr)[ds]
    r0_all = [R.copy() for R in R_px]
    rcap_px = int(round(r_max_mm * ppm)) if r_max_mm else 10 ** 6
    grown = 0
    for _ in range(passes):
        for P, R, R0 in zip(P_px, R_px, r0_all):
            for i, (x, y) in enumerate(np.round(P).astype(int)):
                rr = int(R[i])
                lim = min(int(R0[i] + min(max_expand_mm * ppm, max_expand_frac * R0[i])), rcap_px)
                while rr < lim:                      # nới tới khi hết lợi (tầm nhìn trước `lookahead` px)
                    kmax = min(lookahead, lim - rr)
                    ws, ds = win(x, y, rr + kmax)
                    pw, iw = paint[ws], ink[ws]
                    best_k, best_m, best_net = 0, None, 0.0
                    for k in range(1, kmax + 1):
                        pad = kmax - k
                        m = np.zeros((2 * (rr + kmax) + 1,) * 2, bool)
                        big = D(rr + k)
                        m[pad:pad + big.shape[0], pad:pad + big.shape[1]] = big
                        m = m[ds] & ~pw
                        ni = int((m & iw).sum())
                        no = int((m & ~iw).sum())
                        net = ni - ratio * no
                        if ni > 0 and net >= 0 and (best_m is None or net > best_net):
                            best_k, best_m, best_net = k, m, net
                    if not best_k:
                        break
                    paint[ws] |= best_m
                    rr += best_k
                    grown += 1
                R[i] = rr
    out = [R / ppm for R in R_px]
    inter = float((paint & ink).sum())
    rep = dict(points_grown=grown, model_iou=round(inter / max(float((paint | ink).sum()), 1.0), 4))
    return out, rep


def optimize_widths_knots(polys: List[np.ndarray], radii: List[np.ndarray], ink_mask: np.ndarray, ppm: float,
                          ratio: float = 1.0, knot_mm: float = 1.5, max_step_px: int = 4, max_expand_mm: float = 5.0,
                          max_expand_frac: float = 0.8, r_max_mm: Optional[float] = None,
                          max_iter: int = 40) -> Tuple[List[np.ndarray], Dict[str, Any]]:
    """Tối ưu bề rộng vết trên một biên dạng TRƠN: bán kính đặt tại các nút cách nhau knot_mm dọc nét, giữa các nút
    nội suy tuyến tính (đúng như robot lấy mẫu d1 thưa rồi nội suy). Khởi đầu = bán kính nội tiếp nhỏ nhất quanh nút
    (không tràn). Nới từng nút (+1..max_step_px) khi phần mực MỚI phủ >= ratio x phần tràn MỚI, chọn bước có lợi
    ròng lớn nhất; lặp tới khi không nút nào còn lợi."""
    import cv2
    ink = np.asarray(ink_mask) > 0
    H, W = ink.shape
    paint = np.zeros((H, W), bool)
    rcap = float(r_max_mm) * ppm if r_max_mm else 1e9
    state = []
    for P, R in zip(polys, radii):
        P = np.asarray(P, float) * ppm
        R = np.asarray(R, float) * ppm
        d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))] if len(P) > 1 else np.zeros(1)
        nk = max(int(round(d[-1] / (knot_mm * ppm))), 1)
        kd = np.linspace(0, d[-1], nk + 1) if d[-1] > 0 else np.zeros(1)
        half = 0.5 * knot_mm * ppm
        rk = np.array([float(R[(d >= x - half) & (d <= x + half)].min()) if np.any((d >= x - half) & (d <= x + half))
                       else float(np.interp(x, d, R)) for x in kd])
        rk = np.minimum(rk, rcap)
        r0 = rk.copy()
        state.append(dict(P=P, d=d, kd=kd, rk=rk, r0=r0))

    def radii_of(st, rk=None):
        rk = st["rk"] if rk is None else rk
        if len(st["kd"]) == 1:
            return np.full(len(st["P"]), rk[0])
        return np.interp(st["d"], st["kd"], rk)

    def stamp(m, P, R, sel=None):
        idx = range(len(P)) if sel is None else sel
        for i in idx:
            cv2.circle(m, (int(round(P[i, 0])), int(round(P[i, 1]))), max(int(round(R[i])), 1), 1, -1)

    for st in state:
        m = np.zeros((H, W), np.uint8)
        stamp(m, st["P"], radii_of(st))
        paint |= m > 0
    grown = 0
    for _ in range(max_iter):
        changed = 0
        for st in state:
            P, d, kd = st["P"], st["d"], st["kd"]
            for k in range(len(kd)):
                lim = min(st["r0"][k] + min(max_expand_mm * ppm, max_expand_frac * st["r0"][k]), rcap)
                if st["rk"][k] + 1 > lim:
                    continue
                lo = kd[k - 1] if k > 0 else -1.0
                hi = kd[k + 1] if k + 1 < len(kd) else d[-1] + 1.0
                sel = np.flatnonzero((d > lo) & (d < hi)) if len(kd) > 1 else np.arange(len(P))
                if not len(sel):
                    continue
                x0, x1 = int(P[sel, 0].min() - lim - max_step_px - 2), int(P[sel, 0].max() + lim + max_step_px + 3)
                y0, y1 = int(P[sel, 1].min() - lim - max_step_px - 2), int(P[sel, 1].max() + lim + max_step_px + 3)
                x0, y0, x1, y1 = max(x0, 0), max(y0, 0), min(x1, W), min(y1, H)
                if x1 <= x0 or y1 <= y0:
                    continue
                pw, iw = paint[y0:y1, x0:x1], ink[y0:y1, x0:x1]
                Ploc = P[sel] - [x0, y0]
                best = None
                for st_px in range(1, max_step_px + 1):
                    if st["rk"][k] + st_px > lim:
                        break
                    rk2 = st["rk"].copy()
                    rk2[k] += st_px
                    Rn = radii_of(st, rk2)[sel]
                    m = np.zeros((y1 - y0, x1 - x0), np.uint8)
                    stamp(m, Ploc, Rn)
                    new = (m > 0) & ~pw
                    ni, no = int((new & iw).sum()), int((new & ~iw).sum())
                    net = ni - ratio * no
                    if ni > 0 and net >= 0 and (best is None or net > best[0]):
                        best = (net, st_px, new)
                if best is not None:
                    st["rk"][k] += best[1]
                    paint[y0:y1, x0:x1] |= best[2]
                    grown += 1
                    changed += 1
        if not changed:
            break
    out = [radii_of(st) / ppm for st in state]
    inter = float((paint & ink).sum())
    return out, dict(knots_grown=grown, knot_mm=knot_mm, model_iou=round(inter / max(float((paint | ink).sum()), 1.0), 4))


def extend_ends(polys: List[np.ndarray], radii: List[np.ndarray], ink_mask: np.ndarray, ppm: float,
                ratio: float = 0.95, step_mm: float = 1.0, max_turn_deg: float = 35.0, max_len_mm: float = 15.0,
                min_gain_mm2: float = 0.5, r_max_mm: Optional[float] = None,
                lookahead: int = 3, first_turn_head: float = 110.0,
                first_turn_tail: float = 60.0) -> Tuple[List[np.ndarray], List[np.ndarray], Dict[str, Any]]:
    """Kéo dài MỘT CHIỀU đầu/cuối mỗi nét khi phần mực mới phủ được >= ratio x phần tràn mới.
    - Đầu nét: thêm điểm phía trước (hạ bút sớm hơn, trong đốm đặt bút / đầu nghịch phong rồi đi tiếp).
    - Cuối nét: thêm điểm phía sau (đi tiếp vào đốm dừng bút / đuôi rồi nhấc).
    Mỗi bước 1 mm, đổi hướng <= max_turn_deg so với bước trước (không gấp khúc), điểm mới phải nằm trong mực.
    Chỉ tính mực CHƯA được nét nào phủ -> không bao giờ đi lại trên phần đã viết. Bán kính vết tại điểm mới =
    min(bán kính nội tiếp tại đó + nới tối đa như bước tối ưu, bán kính ở đầu nét, vết lớn nhất)."""
    import cv2
    ink = np.asarray(ink_mask) > 0
    H, W = ink.shape
    dist = cv2.distanceTransform(ink.astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    paint = np.zeros((H, W), bool)
    for P, R in zip(polys, radii):
        _paint_poly(paint, P * ppm, R * ppm)
    rcap = float(r_max_mm) * ppm if r_max_mm else 1e9
    out_P, out_R = [], []
    added = 0
    for P, R in zip(polys, radii):
        P = np.asarray(P, float).copy()
        R = np.asarray(R, float).copy()
        for end in (0, -1):
            Q = P if end == -1 else P[::-1]
            Rq = R if end == -1 else R[::-1]
            k = min(6, len(Q) - 1)
            if k < 1:
                continue
            d0 = Q[-1] - Q[-1 - k]
            if np.linalg.norm(d0) < 1e-6:
                continue
            d0 = d0 / np.linalg.norm(d0)
            cur, cur_r, dirv = Q[-1].copy(), float(Rq[-1]), d0
            newP, newR = [], []
            L = 0.0
            while L < max_len_mm:
                best = None
                # bước đầu: đầu nét (bút hạ từ trên không) cho lệch tới first_turn_head; cuối nét tới first_turn_tail
                lim_deg = (first_turn_head if end == 0 else first_turn_tail) if not newP else max_turn_deg
                for ang in np.radians(np.linspace(-lim_deg, lim_deg, 2 * int(lim_deg // 12) + 1)):
                    c, s_ = math.cos(ang), math.sin(ang)
                    dv = np.array([c * dirv[0] - s_ * dirv[1], s_ * dirv[0] + c * dirv[1]])
                    # nhìn trước vài bước cùng hướng để vượt khe nhỏ
                    gi = go = 0
                    pts, rs = [], []
                    for j in range(1, lookahead + 1):
                        q = cur + dv * step_mm * j
                        u, v = int(round(q[0] * ppm)), int(round(q[1] * ppm))
                        if not (0 <= u < W and 0 <= v < H) or not ink[v, u]:
                            break
                        rq = min(max(float(dist[v, u]) / ppm, 0.6 * cur_r), cur_r, rcap / ppm)
                        m = _disk_at(H, W, q * ppm, rq * ppm) & ~paint
                        for pp, rr in zip(pts, rs):
                            m &= ~_disk_at(H, W, pp * ppm, rr * ppm)
                        gi += int((m & ink).sum())
                        go += int((m & ~ink).sum())
                        pts.append(q)
                        rs.append(rq)
                        if gi >= ratio * go and gi >= min_gain_mm2 * ppm * ppm:
                            sc = gi - ratio * go
                            if best is None or sc > best[0]:
                                best = (sc, dv, pts[:1], rs[:1])
                if best is None:
                    break
                _, dirv, pts, rs = best
                q, rq = pts[0], rs[0]
                paint |= _disk_at(H, W, q * ppm, rq * ppm)
                newP.append(q)
                newR.append(rq)
                cur, cur_r = q, rq
                L += step_mm
            if newP:
                added += len(newP)
                if end == -1:
                    P = np.vstack([P, np.array(newP)])
                    R = np.r_[R, newR]
                else:
                    P = np.vstack([np.array(newP)[::-1], P])
                    R = np.r_[newR[::-1], R]
        out_P.append(P)
        out_R.append(R)
    return out_P, out_R, dict(end_points_added=added)


def _disk_at(H: int, W: int, c_px: np.ndarray, r_px: float) -> np.ndarray:
    import cv2
    m = np.zeros((H, W), np.uint8)
    cv2.circle(m, (int(round(c_px[0])), int(round(c_px[1]))), max(int(round(r_px)), 1), 1, -1)
    return m > 0


def _paint_poly(paint: np.ndarray, P_px: np.ndarray, R_px: np.ndarray) -> None:
    import cv2
    m = np.zeros(paint.shape, np.uint8)
    for (x, y), rr in zip(P_px, R_px):
        cv2.circle(m, (int(round(x)), int(round(y))), max(int(round(rr)), 1), 1, -1)
    paint |= m > 0


def smooth_trail(P: np.ndarray, R: np.ndarray, dist_c: np.ndarray, ppm: float, sigma_mm: float = 1.2,
                 step_mm: float = 0.5) -> Tuple[np.ndarray, np.ndarray]:
    """Làm trơn đường khung xương (bỏ bậc thang pixel 0,25 mm) dọc theo chiều dài, giữ nguyên hai đầu, rồi lấy lại
    bán kính nội tiếp (đã chặn trần) tại đường mới - robot đi đường trơn, vết vẫn nằm trong mực."""
    P = np.asarray(P, float)
    if len(P) < 4:
        return P, R
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    if d[-1] < 2 * step_mm:
        return P, R
    ss = np.linspace(0, d[-1], int(d[-1] / step_mm) + 1)
    Q = np.c_[np.interp(ss, d, P[:, 0]), np.interp(ss, d, P[:, 1])]
    Rq = np.interp(ss, d, R)
    sig = sigma_mm / step_mm
    if len(Q) > 5 and sig > 0:
        from scipy.ndimage import gaussian_filter1d
        # nhân bản phản chiếu qua đầu mút (giữ hướng và vị trí hai đầu)
        n = len(Q)
        k = min(n - 1, int(3 * sig) + 1)
        ext = np.vstack([2 * Q[0] - Q[k:0:-1], Q, 2 * Q[-1] - Q[-2:-k - 2:-1]])
        sm = np.c_[gaussian_filter1d(ext[:, 0], sig), gaussian_filter1d(ext[:, 1], sig)][k:k + n]
        sm[0], sm[-1] = Q[0], Q[-1]
        Q = sm
    H, W = dist_c.shape
    uv = np.clip(np.round(Q * ppm).astype(int), [0, 0], [W - 1, H - 1])
    r_here = dist_c[uv[:, 1], uv[:, 0]] / ppm
    Rn = np.where(r_here > 0, np.minimum(r_here, np.maximum(Rq, r_here)), Rq)
    return Q, Rn


def center_in_section(P: np.ndarray, ink: np.ndarray, ppm: float, max_shift_frac: float = 0.5,
                      smooth_mm: float = 3.0, k_junction: float = 1.7, step_mm: float = 0.25,
                      r_ref: Optional[np.ndarray] = None) -> Tuple[np.ndarray, np.ndarray]:
    """Dời ngang đường về TRUNG ĐIỂM MẶT CẮT của nét (khoảng tới mép mực hai bên theo pháp tuyến bằng nhau).
    Trục giữa (MAT) cách đều mép GẦN NHẤT nên ở nét có chỗ phình một bên nó bám mép kia; vết bút tròn đặt ở trung
    điểm mặt cắt phủ đều hai mép. Không dời ở chỗ giao nét (mặt cắt > k_junction x bề rộng nội tiếp), dời tối đa
    max_shift_frac x bán kính, làm trơn dọc nét, điểm mới phải nằm trong mực."""
    P = np.asarray(P, float)
    n = len(P)
    if n < 5:
        return P, np.zeros(n)
    H, W = ink.shape
    tg = np.gradient(P, axis=0)
    tg /= np.maximum(np.linalg.norm(tg, axis=1, keepdims=True), 1e-9)
    nv = np.c_[-tg[:, 1], tg[:, 0]]
    rr = np.asarray(r_ref, float) if r_ref is not None else np.full(n, 5.0)
    rmax = float(np.max(rr)) * k_junction + 2.0
    st = np.arange(1, int(rmax / step_mm) + 2) * step_mm

    def inside(Q):
        uv = np.round(Q * ppm).astype(int)
        ok = (uv[..., 0] >= 0) & (uv[..., 0] < W) & (uv[..., 1] >= 0) & (uv[..., 1] < H)
        out = np.zeros(Q.shape[:-1], bool)
        out[ok] = ink[uv[ok][:, 1], uv[ok][:, 0]]
        return out

    side = []
    for sg in (1.0, -1.0):
        Q = P[:, None, :] + sg * nv[:, None, :] * st[None, :, None]
        ins = inside(Q)
        side.append(np.where(ins.all(1), np.inf, np.argmin(ins, axis=1) * step_mm))
    dl, dr = side
    with np.errstate(invalid="ignore"):
        sh = (dl - dr) / 2.0
    width = dl + dr
    bad = ~inside(P) | ~np.isfinite(sh) | (width > k_junction * 2.0 * np.maximum(rr, 0.25))
    sh = np.where(bad, 0.0, np.clip(sh, -max_shift_frac * rr, max_shift_frac * rr))
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    from scipy.ndimage import gaussian_filter1d
    sig = smooth_mm / max(float(np.median(np.diff(s))) if n > 1 else 0.5, 1e-3)
    sh = gaussian_filter1d(sh, sig, mode="nearest") if sig > 0 else sh
    sh = np.clip(sh, -max_shift_frac * rr, max_shift_frac * rr)
    sh[0] = sh[-1] = 0.0 if n < 8 else sh[0]
    P2 = P + nv * sh[:, None]
    keep = inside(P2)
    P2[~keep] = P[~keep]
    return P2, np.where(keep, sh, 0.0)


def finish_polylines(polys: List[Dict[str, Any]], ink_mask: np.ndarray, dist_c: np.ndarray, ppm: float,
                     rep: Dict[str, Any], optimize: bool = True, ratio: float = 1.0, r_max_mm: Optional[float] = None,
                     extend: bool = True, smooth_mm: float = 1.2, knot_mm: float = 3.0,
                     center: bool = True) -> List[Dict[str, Any]]:
    """Hoàn thiện các nét (đường khung xương có bán kính, mm): làm trơn, căn giữa mặt cắt, tối ưu bề rộng trên biên
    dạng trơn, kéo dài đầu/cuối một chiều theo biên lợi. Dùng chung cho V38 (thứ tự video) và V39 (đường mẫu)."""
    out = []
    for o in polys:
        P, R = np.asarray(o["xy"], float), np.asarray(o["r"], float)
        if len(P) < 2:
            continue
        P, R = smooth_trail(P, R, dist_c, ppm, sigma_mm=smooth_mm)
        if center:
            P, _sh = center_in_section(P, np.asarray(ink_mask) > 0, ppm, r_ref=R)
            H_, W_ = dist_c.shape
            uv_ = np.clip(np.round(P * ppm).astype(int), [0, 0], [W_ - 1, H_ - 1])
            r_new = dist_c[uv_[:, 1], uv_[:, 0]] / ppm
            R = np.where(r_new > 0, r_new, R)
        out.append(dict(o, xy=P, r=R, r_inscribed=R.copy()))
    if optimize and out:
        Rn, rep3 = optimize_widths_knots([o["xy"] for o in out], [o["r"] for o in out], ink_mask, ppm, ratio=ratio,
                                         r_max_mm=r_max_mm, knot_mm=knot_mm)
        for o, r in zip(out, Rn):
            o["r"] = r
        rep.update(width_opt=rep3)
    if extend and out:
        Pn, Rn, rep4 = extend_ends([o["xy"] for o in out], [o["r"] for o in out], ink_mask, ppm, ratio=ratio,
                                   r_max_mm=r_max_mm)
        for o, p_, r_ in zip(out, Pn, Rn):
            o["xy"], o["r"] = p_, r_
        rep.update(end_extend=rep4)
    return out


def skeleton_runs(ink_mask: np.ndarray, video_runs: List[np.ndarray], spans: List[Any], ppm: float = 4.0,
                  tol_mm: float = 1.0, min_cov: float = 0.5, optimize: bool = True, ratio: float = 0.95,
                  r_max_mm: Optional[float] = None, extend: bool = True, smooth_mm: float = 1.2, knot_mm: float = 1.5,
                  center: bool = True) -> Tuple[List[Dict[str, Any]], Dict[str, Any]]:
    """Trả về các nét robot theo khung xương: [{xy (mm), r (mm), span}], kèm báo cáo."""
    g, rep = build_skeleton(ink_mask, ppm, r_max_mm=r_max_mm)
    dist_c = rep.pop("dist")
    rep.pop("mask")
    assign = _assign_edges(g, [np.asarray(v, float) for v in video_runs], ppm, tol_mm=tol_mm, min_cov=min_cov)
    trails, rep2 = plan_trails(g, assign, ppm)
    polys = []
    for tr in trails:
        P, R = trail_polyline(g, tr, ppm)
        if len(P) < 2:
            continue
        sp = spans[tr.run] if 0 <= tr.run < len(spans) else None
        polys.append(dict(xy=P, r=R, span=sp, run=tr.run, edges=[k for k, _ in tr.items]))
    out = finish_polylines(polys, ink_mask, dist_c, ppm, rep, optimize=optimize, ratio=ratio, r_max_mm=r_max_mm,
                           extend=extend, smooth_mm=smooth_mm, knot_mm=knot_mm, center=center)
    total_len = sum(float(np.linalg.norm(np.diff(o["xy"], axis=0), axis=1).sum()) for o in out)
    rep.update(rep2, strokes=len(out), skeleton_length_mm=round(total_len, 1))
    return out, rep
