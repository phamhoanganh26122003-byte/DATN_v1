"""Đường robot theo ĐÚNG THỨ TỰ bút trong video, nằm trên tâm vết mực.

Map-matching (Viterbi) of the time-ordered brush samples of each pen-down span onto the graph of the ink
centre-line: the robot lands where the brush landed, follows the brush's order and direction (including a
reversed entry 'nghịch phong' or any retrace), and lifts where the brush lifted - while every point stays on the
ink centre-line (exact geometry from the paper). Ink the tracked brush never reached (tracking gaps) is added
afterwards by the shortest walk along the ink, so the letter is complete.
"""
from __future__ import annotations

import math
from typing import Any, Dict, List, Optional

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components, dijkstra
from scipy.spatial import cKDTree


def _resample(P: np.ndarray, step: float) -> np.ndarray:
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    if d[-1] < step:
        return P[[0, -1]] if len(P) > 1 else P
    ss = np.linspace(0, d[-1], int(d[-1] / step) + 1)
    return np.c_[np.interp(ss, d, P[:, 0]), np.interp(ss, d, P[:, 1])]


class _InkGraph:
    def __init__(self, pieces: List[np.ndarray], ink=None, step: float = 1.0, junction_mm: float = 4.0, end_link_mm: float = 10.0):
        nodes, piece_of, edges = [], [], []
        self.ranges = []
        for k, p in enumerate(pieces):
            q = _resample(np.asarray(p, float), step)
            i0 = len(nodes)
            nodes += list(q)
            piece_of += [k] * len(q)
            self.ranges.append((i0, len(nodes) - 1))
            edges += [(i0 + i, i0 + i + 1) for i in range(len(q) - 1)]
        self.xy = np.array(nodes)
        self.piece = np.array(piece_of)
        w = ink.width_at(self.xy) if ink is not None else np.full(len(self.xy), 4.0)
        self.width = np.where(np.isfinite(w), w, 4.0)
        tree = cKDTree(self.xy)
        for i, j in tree.query_pairs(junction_mm):
            if self.piece[i] != self.piece[j]:
                edges.append((i, j))
        ends = [e for a, b in self.ranges for e in (a, b)]
        for e in ends:
            d, idx = tree.query(self.xy[e], k=min(12, len(self.xy)))
            for dd, j in zip(np.atleast_1d(d), np.atleast_1d(idx)):
                if self.piece[j] != self.piece[e] and dd <= end_link_mm:
                    if ink is None or ink.inside(self.xy[e] + (self.xy[j] - self.xy[e]) * np.linspace(0, 1, 8)[:, None]).mean() >= 0.85:
                        edges.append((e, j))
                    break
        n = len(self.xy)
        # bridge separate parts of the centre-line that the ink itself connects (skeleton broken in thick ink)
        from scipy.sparse.csgraph import connected_components
        for _ in range(10):
            if not edges:
                break
            a, b = np.array(edges).T
            G0 = coo_matrix((np.ones(len(a)), (a, b)), shape=(n, n)).tocsr()
            nc, lab = connected_components(G0, directed=False)
            if nc <= 1:
                break
            added = False
            comps = [np.flatnonzero(lab == c) for c in range(nc)]
            for ci in range(nc):
                for cj in range(ci + 1, nc):
                    A_, B_ = comps[ci], comps[cj]
                    d, j = cKDTree(self.xy[B_]).query(self.xy[A_])
                    k = int(np.argmin(d))
                    if d[k] > 25.0:
                        continue
                    i0, j0 = A_[k], B_[j[k]]
                    seg = self.xy[i0] + (self.xy[j0] - self.xy[i0]) * np.linspace(0, 1, max(int(d[k] / 0.5), 4))[:, None]
                    if ink is None or ink.inside(seg).mean() >= 0.85:
                        edges.append((int(i0), int(j0)))
                        added = True
            if not added:
                break
        if edges:
            a, b = np.array(edges).T
            w = np.linalg.norm(self.xy[a] - self.xy[b], axis=1) + 1e-6
            self.G = coo_matrix((np.r_[w, w], (np.r_[a, b], np.r_[b, a])), shape=(n, n)).tocsr()
        else:
            self.G = coo_matrix((n, n)).tocsr()
        self.tree = tree

    def path(self, pred: np.ndarray, src: int, dst: int) -> List[int]:
        out = [dst]
        while out[-1] != src and out[-1] >= 0:
            out.append(int(pred[out[-1]]))
        if out[-1] != src:
            return [src, dst]
        return out[::-1]


def _viterbi(g: _InkGraph, S: np.ndarray, cand_mm: float = 8.0, sigma: float = 2.0,
             valid_nodes: Optional[np.ndarray] = None) -> List[int]:
    if valid_nodes is not None and len(valid_nodes):
        sub_tree = cKDTree(g.xy[valid_nodes])
    else:
        valid_nodes = None
        sub_tree = g.tree
    cands = []
    for p in S:
        k_q = min(8, len(valid_nodes) if valid_nodes is not None else len(g.xy))
        d, i = sub_tree.query(p, k=k_q)
        d, i = np.atleast_1d(d), np.atleast_1d(i)
        if valid_nodes is not None:
            i = valid_nodes[i]
        keep = d <= cand_mm
        if not keep.any():
            keep = d <= d.min() + 1e-9
        cands.append((i[keep], d[keep]))
    cost = cands[0][1] / sigma
    back = []
    for t in range(1, len(S)):
        ci, cd = cands[t]
        pi = cands[t - 1][0]
        ed = float(np.linalg.norm(S[t] - S[t - 1]))
        lim = 3 * ed + 20.0
        D = dijkstra(g.G, indices=pi, limit=lim)
        gd = D[:, ci]                                         # (prev cand, cand)
        trans = np.where(np.isfinite(gd), np.abs(gd - ed) / sigma + 0.02 * gd, 50.0 + ed)
        tot = cost[:, None] + trans
        b = np.argmin(tot, axis=0)
        cost = tot[b, np.arange(len(ci))] + cd / sigma
        back.append(b)
    k = int(np.argmin(cost))
    seq = [int(cands[-1][0][k])]
    for t in range(len(S) - 1, 0, -1):
        k = int(back[t - 1][k])
        seq.append(int(cands[t - 1][0][k]))
    return seq[::-1]


def _expand(g: _InkGraph, seq: List[int]) -> List[int]:
    out = [seq[0]]
    for a, b in zip(seq[:-1], seq[1:]):
        if a == b:
            continue
        D, pred = dijkstra(g.G, indices=a, return_predecessors=True, limit=200.0)
        out += g.path(pred, a, b)[1:] if np.isfinite(D[b]) else [b]
    return out


def _heads_to(trail: Optional[np.ndarray], tip: np.ndarray) -> bool:
    """True when the brush, after its last tracked sample on the ink, moved on towards `tip` (the far end of an
    untracked ink piece): it came within 15 mm of it, or moved >= 20 mm and closed >= 30 % of the distance."""
    if trail is None or len(trail) < 3:
        return False
    d = np.linalg.norm(trail - tip, axis=1)
    moved = float(np.sum(np.linalg.norm(np.diff(trail, axis=0), axis=1)))
    return bool(d.min() <= 15.0 or (moved >= 20.0 and d[-1] <= 0.7 * d[0]))


def _complete(g: _InkGraph, path: List[int], min_nodes: int = 5, pieces_mask: Optional[np.ndarray] = None,
              end_hint: Optional[np.ndarray] = None) -> List[int]:
    """Append ink pieces the tracked brush never reached (shortest walk along the ink to each, then along it)."""
    for _ in range(50):
        covered = np.zeros(len(g.xy), bool)
        pc = g.xy[path]
        d = cKDTree(pc).query(g.xy)[0]
        # covered = already under the brush footprint of the path (about half the stroke width around it)
        covered[d <= np.maximum(2.0, 0.45 * g.width)] = True
        segs = []
        for pk, (a, b) in enumerate(g.ranges):
            if pieces_mask is not None and not pieces_mask[pk]:
                continue
            i = a
            while i <= b:
                if not covered[i] and i not in getattr(g, "skip", set()):
                    j = i
                    while j + 1 <= b and not covered[j + 1] and (j + 1) not in getattr(g, "skip", set()):
                        j += 1
                    if j - i + 1 >= min_nodes:
                        segs.append((i, j))
                    i = j + 1
                else:
                    i += 1
        if not segs:
            break
        # detour from the closest point of the path (graph distance), along the missing piece, and back to that
        # point: the brush still starts and ends where the video says, nothing already drawn is dropped
        Dp, predp = dijkstra(g.G, indices=np.unique(path), return_predecessors=True, min_only=True,
                             return_sources=False) if False else (None, None)
        uniq = np.array(sorted(set(path)))
        Dm = dijkstra(g.G, indices=uniq, limit=400.0)
        best = None
        for i, j in segs:
            for e, other in ((i, j), (j, i)):
                col = Dm[:, e]
                r = int(np.argmin(col))
                c = col[r] if np.isfinite(col[r]) else 1e6 + float(np.min(np.linalg.norm(g.xy[uniq] - g.xy[e], axis=1)))
                if best is None or c < best[0]:
                    best = (c, e, other, int(uniq[r]) if np.isfinite(col[r]) else int(uniq[np.argmin(np.linalg.norm(g.xy[uniq] - g.xy[e], axis=1))]))
        cbest, e, other, node = best
        if cbest >= 1e6:
            # not connected through the ink to this pen-down: drawing it would need a lift that the video does
            # not have -> leave it (normally it is a speck the footprint of a neighbour already covers)
            g.ignored = getattr(g, "ignored", 0) + 1
            covered_extra = set(range(min(e, other), max(e, other) + 1))
            path_set_skip = covered_extra
            g.skip = getattr(g, "skip", set()) | path_set_skip
            if all(i in g.skip for seg_ in segs for i in range(seg_[0], seg_[1] + 1)):
                break
            continue
        k = max(i for i, q in enumerate(path) if q == node)
        D1, pred1 = dijkstra(g.G, indices=node, return_predecessors=True)
        go = g.path(pred1, node, e) if np.isfinite(D1[e]) else [node, e]
        step = 1 if other > e else -1
        seg = list(range(e + step, other + step, step))
        tail = path[k + 1:]
        tail_len = float(np.sum(np.linalg.norm(np.diff(g.xy[[node] + tail], axis=0), axis=1))) if tail else 0.0
        if tail_len <= 10.0 and _heads_to(end_hint, g.xy[other]):
            # the missing piece hangs off the END of the pen-down (within 10 mm of it) and the brush, after
            # leaving the tracked ink, was last seen moving towards its far end (final hook/sweep drawn faster
            # than the footprint tracking): finish on it instead of going out and back over the same ink; the
            # few mm of tracked path after the departure point are dropped only if the new path still covers them
            new = path[:k + 1] + go[1:] + seg
            rad = np.maximum(2.0, 0.45 * g.width)
            if not tail or np.all(cKDTree(g.xy[new]).query(g.xy[tail])[0] <= rad[tail]):
                path = new
                continue
        D2, pred2 = dijkstra(g.G, indices=other, return_predecessors=True)
        # rejoin the path where it is cheapest: going back to the departure point doubles the walk; when the
        # missing piece is a loop the path cut short (the tracked brush 'jumped' across it), rejoin further on and
        # drop the shortcut - but only if everything dropped stays under the brush footprint of what remains
        k2_best, gain_best = k, 0.0
        L_path = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(g.xy[path], axis=0), axis=1))]
        ins = path[:k + 1] + go[1:] + seg
        rad = np.maximum(2.0, 0.45 * g.width)
        for k2 in range(k + 1, len(path) - 1):
            if not np.isfinite(D2[path[k2]]):
                continue
            gain = (L_path[k2] - L_path[k]) - (D2[path[k2]] - D2[node] if np.isfinite(D2[node]) else D2[path[k2]])
            if gain <= gain_best + 1.0:
                continue
            dropped = path[k + 1:k2]
            keep = ins + path[k2:]
            dd = cKDTree(g.xy[keep]).query(g.xy[dropped])[0] if dropped else np.zeros(0)
            if np.all(dd <= rad[dropped]):
                k2_best, gain_best = k2, gain
        if k2_best > k:
            back = g.path(pred2, other, path[k2_best]) if np.isfinite(D2[path[k2_best]]) else [other, path[k2_best]]
            path = ins + back[1:] + path[k2_best + 1:]
        else:
            back = g.path(pred2, other, node) if np.isfinite(D2[node]) else [other, node]
            path = path[:k + 1] + go[1:] + seg + back[1:] + path[k + 1:]
    return path


def short_contact_gap(points, inside, limit_mm=3.0):
    """Conservative longest unpainted interval, only within one VIDEO contact span."""
    longest = streak = 0
    for occupied in inside:
        streak = 0 if occupied else streak + 1
        longest = max(longest, streak)
    step = float(np.linalg.norm(points[-1] - points[0])) / max(len(points) - 1, 1)
    return (longest + 1) * step < limit_mm if longest else True


def video_ordered_runs(ps: Dict[str, np.ndarray], strokes: Dict[int, Dict[str, Any]], ink=None,
                       min_move_mm: float = 1.5, contact_gap_mm: float = 3.0) -> Optional[List[Dict[str, Any]]]:
    """One ink-centre-line path per pen-down span, in the video's order. None if the video cannot order it."""
    if not len(ps.get("t", [])):
        return None
    spans = sorted(set(int(v) for v in ps["span"]) - {0})
    vals = [v for v in strokes.values() if len(v["xy"]) >= 2]
    g = _InkGraph([np.asarray(v["xy"], float) for v in vals], ink)      # the brush may pass over ANY ink
    span_of = np.array([int(v.get("pen_down_span", 0) or 0) for v in vals])
    _, comp_of = connected_components(g.G, directed=False)
    out = []
    for sp in spans:
        m = np.flatnonzero(ps["span"] == sp)
        if len(m) < 3:
            return None
        m = m[np.argsort(ps["t"][m])]
        xy = ps["xy"][m]
        if ink is not None:
            # the written path starts at the first sample on the ink and ends at the last one (before that the
            # brush is approaching / touching without leaving ink)
            onk = ink.inside(xy)
            tail_xy = None
            if onk.sum() >= 3:
                i0, i1 = np.flatnonzero(onk)[[0, -1]]
                tail_xy = xy[i1 + 1:]                 # where the brush went after its last sample on the ink
                m, xy = m[i0:i1 + 1], xy[i0:i1 + 1]
        # pose/footprint outliers jump 15-30 mm for a frame: drop samples far from the running median (7 frames)
        # and samples with no ink centre-line within 8 mm; recover smooth head/tail segments (d_med <= 1.5 mm,
        # d_g <= 16 mm) so wide strokes/blobs whose footprint sits > 8 mm from the 1D skeleton are not truncated
        from scipy.ndimage import median_filter
        if len(xy) >= 7:
            # mode "mirror": with "nearest" the last (first) sample is padded 3 times, so a single lift/landing
            # glitch at the very end (start) becomes its own median and survives (O: 75 mm jump at lift -> the
            # path ran back 140 mm along the ink to reach it)
            med = np.c_[median_filter(xy[:, 0], 7, mode="mirror"), median_filter(xy[:, 1], 7, mode="mirror")]
            d_med = np.linalg.norm(xy - med, axis=1)
            # distance to the ink of THIS pen-down (its connected components): a brush sample over the ink of
            # another pen-down (Ê: the first frames sit on the hat while the brush lands for the body) is not on
            # this stroke and must not decide where it starts
            pref0 = np.flatnonzero(span_of[g.piece] == sp)
            if len(pref0):
                own = np.flatnonzero(np.isin(comp_of, np.unique(comp_of[pref0])))
                d_g = cKDTree(g.xy[own]).query(xy)[0]
            else:
                d_g = g.tree.query(xy)[0]
            good = (d_med <= 6.0) & (d_g <= 8.0)
            gi = np.flatnonzero(good)
            if len(gi):
                idx_all = np.arange(len(xy))
                good |= (idx_all > gi[-1]) & (d_med <= 1.5) & (d_g <= 16.0)
                good |= (idx_all < gi[0]) & (d_med <= 1.5) & (d_g <= 16.0)
            if good.sum() >= 3:
                m, xy = m[good], xy[good]
        keep = [0]
        for i in range(1, len(xy)):
            if np.linalg.norm(xy[i] - xy[keep[-1]]) >= min_move_mm:
                keep.append(i)
        S = xy[keep]
        # Scope Viterbi to connected ink components belonging to this pen-down span so noisy approach/lift samples
        # cannot jump across white paper onto a disconnected stroke from another pen-down span
        pref_nodes = np.flatnonzero(span_of[g.piece] == sp)
        if len(pref_nodes):
            sp_comps = np.unique(comp_of[pref_nodes])
            valid_nodes = np.flatnonzero(np.isin(comp_of, sp_comps))
        else:
            valid_nodes = None
        seq = _viterbi(g, S, valid_nodes=valid_nodes)
        path = _expand(g, seq)
        n_video = len(path)
        path = _complete(g, path, pieces_mask=(span_of == sp), end_hint=tail_xy if ink is not None else None)       # ink of this pen-down not reached by the tracked brush
        P = g.xy[path]
        P = P[np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-6]]
        # Smooth in-ink endpoint anchoring: when the 1D skeleton ends short of a smooth on-ink video start/end,
        # connect straight through the ink so touch-down and lift match the video without extending past ink
        if ink is not None and len(P) >= 2 and len(S) >= 2:
            d0 = float(np.linalg.norm(S[0] - P[0]))
            if 1.0 < d0 <= 14.0 and float(np.linalg.norm(S[1] - S[0])) <= 8.0:
                seg0 = S[0] + (P[0] - S[0]) * np.linspace(0, 1, max(int(d0 / 0.5), 4))[:, None]
                if ink.inside(seg0).mean() >= 0.90:
                    P = np.vstack([seg0[:-1], P])
            d1 = float(np.linalg.norm(S[-1] - P[-1]))
            if 1.0 < d1 <= 14.0 and float(np.linalg.norm(S[-1] - S[-2])) <= 8.0:
                seg1 = P[-1] + (S[-1] - P[-1]) * np.linspace(0, 1, max(int(d1 / 0.5), 4))[:, None]
                if ink.inside(seg1).mean() >= 0.90:
                    P = np.vstack([P, seg1[1:]])
        # a move between ink parts that are not connected by ink cannot be done with the brush down (it would
        # paint the paper): lift there -> split the run.
        # V33(3): within one continuous VIDEO pen-down span, if a short chord (<= 5.0 mm) connects two points
        # inside the EXACT SAME connected ink component with brief white-edge graze (short_contact_gap <= 4.5 mm,
        # e.g. tight top loop of cursive H), keep the pen down instead of inserting a false extra_lift.
        ink_cc_m = None
        if ink is not None and hasattr(ink, "m") and ink.m is not None:
            try:
                import cv2
                _, ink_cc_m = cv2.connectedComponents((ink.m > 0).astype(np.uint8))
            except Exception:
                ink_cc_m = None

        def _same_ink_cc(pa: np.ndarray, pb: np.ndarray) -> bool:
            if ink_cc_m is None:
                return False
            ppm_ = float(getattr(ink, "ppm", 4.0))
            def _cid(pt):
                cx, cy = int(round(float(pt[0]) * ppm_)), int(round(float(pt[1]) * ppm_))
                sub = ink_cc_m[max(0, cy - 8):cy + 9, max(0, cx - 8):cx + 9]
                vals = sub[sub > 0]
                return int(np.bincount(vals).argmax()) if len(vals) else 0
            c1, c2 = _cid(pa), _cid(pb)
            return c1 > 0 and c1 == c2

        cuts = []
        for i in range(1, len(P)):
            L = float(np.linalg.norm(P[i] - P[i - 1]))
            if L > 3.0:
                q = P[i - 1] + (P[i] - P[i - 1]) * np.linspace(0, 1, max(int(L / 0.5), 4))[:, None]
                ins_q = ink.inside(q) if ink is not None else None
                if ink is None:
                    cuts.append(i)
                elif ins_q.mean() < 0.85 and not short_contact_gap(q, ins_q, contact_gap_mm):
                    if L <= 5.0 and _same_ink_cc(P[i - 1], P[i]) and short_contact_gap(q, ins_q, max(contact_gap_mm, 4.5)):
                        continue
                    cuts.append(i)
        parts = np.split(P, cuts) if cuts else [P]
        parts = [q for q in parts if len(q) >= 2 and float(np.sum(np.linalg.norm(np.diff(q, axis=0), axis=1))) >= 4.0] or parts[:1]
        for k, part in enumerate(parts):
            if len(part) < 2:
                continue
            out.append(dict(span=sp, xy=part, t0=float(ps["t"][m[0]]) + 1e-3 * k, video_nodes=n_video,
                            added_nodes=len(path) - n_video, start_video=S[0], end_video=S[-1], piece=k,
                            extra_lift=bool(k > 0)))
    out.sort(key=lambda r: r["t0"])
    return out
