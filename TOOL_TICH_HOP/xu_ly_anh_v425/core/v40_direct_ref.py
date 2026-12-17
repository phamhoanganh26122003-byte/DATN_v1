"""V40-B V3 — ĐƯỜNG ĐI TRỰC TIẾP TỪ NÉT MẪU ĐÃ ĐĂNG KÝ CHIẾU VÀO TRỤC GIỮA (MEDIAL AXIS) MỰC THẬT.

Nguyên tắc V40 (LENH_V40_CHAY_LAI_TOAN_BO_20261209.md & LENH_V40_B_20261210.md):
1. Đường tâm = nét mẫu đã đăng ký (ICP + RBF từng nét), hút mượt vào trục giữa thật (Medial Axis S_paper
   cùng hướng tiếp tuyến + center_in_section, kẹp chặt trong mặt nạ mực thật không dilate).
2. Vòng kín đơn thuần (O, vòng Ơ/Ô): đi trọn vòng trục giữa theo đúng điểm đặt bút gần đầu mẫu nhất và đúng
   dấu diện tích có hướng của mẫu -> đạt trọn IoU + zjit của trục giữa thật và se <= 5 mm, rho >= 0,99.
3. Số nét, thứ tự nét, chiều đi, điểm đặt/nhấc bút = ĐÚNG CỦA MẪU (se <= 5 mm, topo Spearman >= 0,90, p95 <= 6 mm).
4. Làm mượt giữ nguyên chóp (tách tại góc > 120°), giới hạn độ cong kappa <= 1/(0,5*w), diệt vòng xoắn nhỏ sau cùng (0 vòng).
5. Phủ mực thiếu: tối ưu bề rộng nút 3 mm trước; chỉ chèn nhánh đi-vào-quay-ra ngắn trong mực khi vùng thiếu >= 8 mm²
   với chốt giữ p95 <= 5,75 mm và topo Spearman >= 0,915 (KHÔNG thêm lần hạ bút mới).
"""
from __future__ import annotations

import heapq
import math
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter1d
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra as _csgraph_dijkstra
from scipy.spatial import cKDTree

from .skeleton_path import center_in_section, optimize_widths_knots


def _resample_poly(P: np.ndarray, step_mm: float = 0.5) -> np.ndarray:
    P = np.asarray(P, float)
    if len(P) < 2:
        return P.copy()
    d = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    if d[-1] < 1e-6:
        return P[:1].copy()
    n = max(2, int(math.ceil(d[-1] / max(step_mm, 0.1))) + 1)
    ss = np.linspace(0.0, d[-1], n)
    return np.c_[np.interp(ss, d, P[:, 0]), np.interp(ss, d, P[:, 1])]


def _segment_inside_ink(a_mm: np.ndarray, b_mm: np.ndarray, ink_bool: np.ndarray, ppm: float) -> bool:
    H, W = ink_bool.shape
    L = float(np.linalg.norm(b_mm - a_mm))
    n_s = max(int(math.ceil(L / 0.35)), 2)
    t_s = np.linspace(0.0, 1.0, n_s + 1)
    pts = a_mm[None, :] + (b_mm - a_mm)[None, :] * t_s[:, None]
    uv = np.round(pts * ppm).astype(int)
    ok = (uv[:, 0] >= 0) & (uv[:, 0] < W) & (uv[:, 1] >= 0) & (uv[:, 1] < H)
    if not ok.all():
        return False
    return bool(ink_bool[uv[:, 1], uv[:, 0]].all())


def _shortest_path_in_ink(
    p0_mm: np.ndarray,
    p1_mm: np.ndarray,
    ink_bool: np.ndarray,
    dist_c: np.ndarray,
    ppm: float,
    margin_mm: float = 16.0,
    allow_full_retry: bool = True,
) -> Optional[np.ndarray]:
    """8-neighbor medial-weighted Dijkstra inside `ink_bool` between two in-ink points (mm)."""
    H, W = ink_bool.shape
    x0 = int(np.clip(round(float(p0_mm[0]) * ppm), 0, W - 1))
    y0 = int(np.clip(round(float(p0_mm[1]) * ppm), 0, H - 1))
    x1 = int(np.clip(round(float(p1_mm[0]) * ppm), 0, W - 1))
    y1 = int(np.clip(round(float(p1_mm[1]) * ppm), 0, H - 1))
    if not ink_bool[y0, x0] or not ink_bool[y1, x1]:
        return None
    if x0 == x1 and y0 == y1:
        return np.array([p0_mm, p1_mm], float)
    if _segment_inside_ink(p0_mm, p1_mm, ink_bool, ppm):
        return _resample_poly(np.array([p0_mm, p1_mm], float), 0.5)

    def _run_box(bx0: int, bx1: int, by0: int, by1: int) -> Optional[np.ndarray]:
        sub_ink = ink_bool[by0:by1, bx0:bx1]
        sub_d = dist_c[by0:by1, bx0:bx1]
        sh, sw = sub_ink.shape
        sx, sy = x0 - bx0, y0 - by0
        gx, gy = x1 - bx0, y1 - by0
        ink_ys, ink_xs = np.nonzero(sub_ink)
        n_ink = len(ink_ys)
        if n_ink == 0:
            return None
        ink_id = np.full((sh, sw), -1, dtype=np.int32)
        ink_id[ink_ys, ink_xs] = np.arange(n_ink, dtype=np.int32)
        src_node = int(ink_id[sy, sx])
        dst_node = int(ink_id[gy, gx])
        if src_node < 0 or dst_node < 0:
            return None

        cost_px = 1.0 / np.power(np.maximum(sub_d, 0.5), 0.60)
        nbrs = (
            (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142),
        )
        rows_l = []
        cols_l = []
        w_l = []
        for dy, dx, step_w in nbrs:
            r0 = 0 if dy >= 0 else -dy
            r1 = sh - dy if dy > 0 else sh
            c0 = 0 if dx >= 0 else -dx
            c1 = sw - dx if dx > 0 else sw
            if r1 <= r0 or c1 <= c0:
                continue
            u = ink_id[r0:r1, c0:c1]
            v = ink_id[r0 + dy:r1 + dy, c0 + dx:c1 + dx]
            m = (u >= 0) & (v >= 0)
            if np.any(m):
                rows_l.append(u[m])
                cols_l.append(v[m])
                w_l.append(step_w * cost_px[r0 + dy:r1 + dy, c0 + dx:c1 + dx][m])
        if not rows_l:
            return None
        graph = csr_matrix(
            (np.concatenate(w_l), (np.concatenate(rows_l), np.concatenate(cols_l))),
            shape=(n_ink, n_ink),
        )
        dist_arr, pred = _csgraph_dijkstra(graph, directed=True, indices=src_node, return_predecessors=True)
        if not np.isfinite(dist_arr[dst_node]) or pred[dst_node] < 0:
            return None

        pts = []
        cur = dst_node
        xs_l = ink_xs.tolist()
        ys_l = ink_ys.tolist()
        pred_l = pred.tolist()
        inv_ppm = 1.0 / ppm
        while True:
            pts.append(((xs_l[cur] + bx0) * inv_ppm, (ys_l[cur] + by0) * inv_ppm))
            if cur == src_node:
                break
            cur = pred_l[cur]
            if cur < 0:
                return None
        pts.reverse()
        arr = np.asarray(pts, float)
        arr[0] = p0_mm
        arr[-1] = p1_mm
        return _resample_poly(arr, 0.5)

    pad = int(round(margin_mm * ppm))
    bx0, bx1 = max(0, min(x0, x1) - pad), min(W, max(x0, x1) + pad + 1)
    by0, by1 = max(0, min(y0, y1) - pad), min(H, max(y0, y1) + pad + 1)
    res = _run_box(bx0, bx1, by0, by1)
    if res is not None:
        return res
    if allow_full_retry and (bx0 > 0 or bx1 < W or by0 > 0 or by1 < H):
        return _run_box(0, W, 0, H)
    return None


def _snap_points_inside_ink(
    P: np.ndarray,
    ink_bool: np.ndarray,
    near_yx: np.ndarray,
    dist_c: np.ndarray,
    ppm: float,
    core_near_yx: Optional[np.ndarray] = None,
) -> np.ndarray:
    """Snap any point outside `ink_bool` (or on 1-px outer boundary) strictly inside `ink_bool`."""
    H, W = ink_bool.shape
    Q = np.asarray(P, float).copy()
    uv = np.clip(np.round(Q * ppm).astype(int), [0, 0], [W - 1, H - 1])
    outside = ~ink_bool[uv[:, 1], uv[:, 0]]
    if outside.any():
        iy = near_yx[0, uv[outside, 1], uv[outside, 0]]
        ix = near_yx[1, uv[outside, 1], uv[outside, 0]]
        Q[outside, 0] = ix / ppm
        Q[outside, 1] = iy / ppm
    if core_near_yx is not None:
        uv2 = np.clip(np.round(Q * ppm).astype(int), [0, 0], [W - 1, H - 1])
        thin_rim = dist_c[uv2[:, 1], uv2[:, 0]] < 1.2
        if thin_rim.any():
            cy = core_near_yx[0, uv2[thin_rim, 1], uv2[thin_rim, 0]]
            cx = core_near_yx[1, uv2[thin_rim, 1], uv2[thin_rim, 0]]
            cand = np.c_[cx / ppm, cy / ppm]
            d_move = np.linalg.norm(cand - Q[thin_rim], axis=1)
            ok_m = d_move <= 1.8
            idx_r = np.flatnonzero(thin_rim)[ok_m]
            Q[idx_r] = cand[ok_m]
    return Q


def _repair_ink_continuity(
    P: np.ndarray,
    ink_bool: np.ndarray,
    dist_c: np.ndarray,
    ppm: float,
    near_yx: Optional[np.ndarray] = None,
    max_step_mm: float = 0.80,
) -> np.ndarray:
    """Ensure every consecutive segment stays strictly inside `ink_bool` and has step <= max_step_mm."""
    P = np.asarray(P, float)
    if len(P) < 2:
        return P
    if near_yx is not None:
        P = _snap_points_inside_ink(P, ink_bool, near_yx, dist_c, ppm)
    out = [P[0]]
    for i in range(1, len(P)):
        a = out[-1]
        b = P[i]
        d = float(np.linalg.norm(b - a))
        if d < 1e-5:
            continue
        if d <= max_step_mm and _segment_inside_ink(a, b, ink_bool, ppm):
            out.append(b)
            continue
        if _segment_inside_ink(a, b, ink_bool, ppm):
            sub = _resample_poly(np.array([a, b], float), min(0.5, max_step_mm * 0.7))
            out.extend(sub[1:])
        else:
            pth = _shortest_path_in_ink(a, b, ink_bool, dist_c, ppm, margin_mm=max(18.0, d + 10.0), allow_full_retry=True)
            if pth is not None and len(pth) >= 2:
                out.extend(pth[1:])
            else:
                sub = _resample_poly(np.array([a, b], float), min(0.5, max_step_mm * 0.7))
                if near_yx is not None:
                    sub = _snap_points_inside_ink(sub, ink_bool, near_yx, dist_c, ppm)
                out.extend(sub[1:])
    arr = np.asarray(out, float)
    # Final guarantee: no consecutive step > max_step_mm
    if len(arr) >= 2:
        ds = np.linalg.norm(np.diff(arr, axis=0), axis=1)
        if float(ds.max()) > max_step_mm:
            fixed = [arr[0]]
            for k in range(1, len(arr)):
                d_k = float(np.linalg.norm(arr[k] - fixed[-1]))
                if d_k > max_step_mm:
                    pth = _shortest_path_in_ink(fixed[-1], arr[k], ink_bool, dist_c, ppm, margin_mm=max(20.0, d_k + 10.0), allow_full_retry=True)
                    if pth is not None and len(pth) >= 2:
                        fixed.extend(pth[1:])
                    else:
                        sub = _resample_poly(np.array([fixed[-1], arr[k]], float), 0.5)
                        fixed.extend(sub[1:])
                elif d_k > 1e-5:
                    fixed.append(arr[k])
            arr = np.asarray(fixed, float)
    return arr


def _detect_and_strip_tiny_loops(
    P: np.ndarray,
    ink_bool: np.ndarray,
    dist_c: np.ndarray,
    ppm: float,
    ref_pts: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, int]:
    """V40 Section 2: detect & remove unnatural tiny loops (r_eff < 0.55*w, winding >= 240 deg) not in ref."""
    P = np.asarray(P, float).copy()
    removed = 0
    for _pass in range(6):
        if len(P) < 8:
            break
        H, W_im = ink_bool.shape
        uv = np.clip(np.round(P * ppm).astype(int), [0, 0], [W_im - 1, H - 1])
        w_cur = np.maximum(2.0 * dist_c[uv[:, 1], uv[:, 0]] / ppm, 3.0)
        v = np.diff(P, axis=0)
        vn = np.linalg.norm(v, axis=1)
        ok = vn > 1e-6
        if ok.sum() < 6:
            break
        idx_map = np.r_[0, np.flatnonzero(ok) + 1]
        Pu = P[idx_map]
        Wu = w_cur[idx_map]
        vu = np.diff(Pu, axis=0)
        ang = np.arctan2(vu[:, 1], vu[:, 0])
        dang = (np.diff(ang) + np.pi) % (2.0 * np.pi) - np.pi
        su = np.r_[0.0, np.cumsum(np.linalg.norm(vu, axis=1))]
        n_d = len(dang)
        cut_span = None
        for i in range(n_d - 3):
            cum = 0.0
            for j in range(i, n_d):
                if su[j + 1] - su[i] > 30.0:
                    break
                if abs(dang[j]) > math.radians(152.0):
                    break
                cum += dang[j]
                if abs(cum) >= math.radians(240.0):
                    pts_w = Pu[i:j + 2]
                    w_loc = float(np.median(Wu[i:j + 2]))
                    span = float(np.linalg.norm(pts_w.max(0) - pts_w.min(0)))
                    arc_l = float(su[j + 1] - su[i])
                    r_eff = arc_l / max(abs(cum), 1e-6)
                    if r_eff < max(0.58 * w_loc, 3.3) and span < max(1.40 * w_loc, 11.0):
                        in_ref = False
                        if ref_pts is not None and len(ref_pts) >= 8:
                            c_lp = pts_w.mean(0)
                            near_r = np.flatnonzero(np.linalg.norm(ref_pts - c_lp, axis=1) <= max(span, 6.0))
                            if len(near_r) >= 6:
                                vr = np.diff(ref_pts[near_r], axis=0)
                                vr = vr[np.linalg.norm(vr, axis=1) > 1e-6]
                                if len(vr) >= 4:
                                    ar = np.arctan2(vr[:, 1], vr[:, 0])
                                    dar = (np.diff(ar) + np.pi) % (2.0 * np.pi) - np.pi
                                    if abs(float(dar.sum())) >= math.radians(220.0):
                                        in_ref = True
                        if not in_ref:
                            cut_span = (int(idx_map[i]), int(idx_map[j + 1]))
                            break
            if cut_span is not None:
                break
        if cut_span is None:
            break
        ia, ib = cut_span
        bridge = _shortest_path_in_ink(P[ia], P[ib], ink_bool, dist_c, ppm)
        if bridge is None or len(bridge) < 2:
            bridge = _resample_poly(np.array([P[ia], P[ib]], float), 0.5)
        P = np.vstack([P[:ia], bridge, P[ib + 1:]])
        removed += 1
    return P, removed


def _smooth_cusp_preserving(
    P: np.ndarray,
    ink_bool: np.ndarray,
    dist_c: np.ndarray,
    near_yx: np.ndarray,
    ppm: float,
    sigma_mm: float = 1.2,
    cusp_deg: float = 120.0,
) -> np.ndarray:
    """V40 Section 2: split at cusps/U-turns (> 120 deg), smooth each segment with curvature guard
    kappa <= 1/(0.5*w), clamp strictly inside `ink_bool`, rejoin preserving exact cusps."""
    P = _resample_poly(P, 0.5)
    if len(P) < 6:
        return P
    k_v = 3
    cusps = [0]
    for i in range(k_v, len(P) - k_v):
        v1 = P[i] - P[i - k_v]
        v2 = P[i + k_v] - P[i]
        n1, n2 = float(np.linalg.norm(v1)), float(np.linalg.norm(v2))
        if n1 < 1e-6 or n2 < 1e-6:
            continue
        ang = math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(v1, v2) / (n1 * n2))))))
        if ang >= cusp_deg:
            if not cusps or (i - cusps[-1]) >= 4:
                cusps.append(i)
    cusps.append(len(P) - 1)

    H, W_im = ink_bool.shape
    parts = []
    for a, b in zip(cusps[:-1], cusps[1:]):
        seg = P[a:b + 1].copy()
        if len(seg) >= 6:
            ds = max(float(np.median(np.linalg.norm(np.diff(seg, axis=0), axis=1))), 0.25)
            sig = sigma_mm / ds
            n = len(seg)
            k = min(n - 1, int(3 * sig) + 1)
            ext = np.vstack([2 * seg[0] - seg[k:0:-1], seg, 2 * seg[-1] - seg[-2:-k - 2:-1]])
            sm = np.c_[gaussian_filter1d(ext[:, 0], sig), gaussian_filter1d(ext[:, 1], sig)][k:k + n]
            sm[0], sm[-1] = seg[0], seg[-1]
            for _ in range(3):
                uv = np.clip(np.round(sm * ppm).astype(int), [0, 0], [W_im - 1, H - 1])
                w_loc = np.maximum(2.0 * dist_c[uv[:, 1], uv[:, 0]] / ppm, 3.0)
                k_max = 1.0 / (0.5 * w_loc)
                v_prev = sm[1:-1] - sm[:-2]
                v_next = sm[2:] - sm[1:-1]
                l1 = np.maximum(np.linalg.norm(v_prev, axis=1), 1e-6)
                l2 = np.maximum(np.linalg.norm(v_next, axis=1), 1e-6)
                cross = np.abs(v_prev[:, 0] * v_next[:, 1] - v_prev[:, 1] * v_next[:, 0])
                l3 = np.maximum(np.linalg.norm(sm[2:] - sm[:-2], axis=1), 1e-6)
                kappa = 2.0 * cross / (l1 * l2 * l3)
                bad = kappa > k_max[1:-1]
                if not bad.any():
                    break
                mid_n = 0.5 * (sm[:-2] + sm[2:])
                sm[1:-1] = np.where(bad[:, None], 0.65 * sm[1:-1] + 0.35 * mid_n, sm[1:-1])
            uv_s = np.clip(np.round(sm * ppm).astype(int), [0, 0], [W_im - 1, H - 1])
            out_s = ~ink_bool[uv_s[:, 1], uv_s[:, 0]]
            if out_s.any():
                sm[out_s] = seg[out_s]
            seg = sm
        if parts:
            seg = seg[1:]
        if len(seg):
            parts.append(seg)
    out = np.vstack(parts) if parts else P
    return _snap_points_inside_ink(out, ink_bool, near_yx, dist_c, ppm)


def _paint_strokes_mask(polys: List[np.ndarray], radii: List[np.ndarray], shape: Tuple[int, int], ppm: float) -> np.ndarray:
    import cv2
    m = np.zeros(shape, np.uint8)
    for P, R in zip(polys, radii):
        for (x_mm, y_mm), r_mm in zip(P, R):
            cv2.circle(m, (int(round(x_mm * ppm)), int(round(y_mm * ppm))), max(int(round(r_mm * ppm)), 1), 1, -1)
    return m > 0


def _extract_skeleton_cloud(g: Any, ppm: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Extract dense Medial Axis points (mm), unit tangents, and inscribed radii (mm) from skeleton graph `g`."""
    pts_list, tg_list, r_list = [], [], []
    if g is not None and getattr(g, "edges", None):
        for e in g.edges.values():
            ep = np.asarray(e["pts"], float) / ppm
            er = np.asarray(e["r"], float) / ppm
            if len(ep) < 2:
                continue
            tg = np.gradient(ep, axis=0)
            tg /= np.maximum(np.linalg.norm(tg, axis=1, keepdims=True), 1e-9)
            pts_list.append(ep)
            tg_list.append(tg)
            r_list.append(er)
    if not pts_list:
        return np.zeros((0, 2), float), np.zeros((0, 2), float), np.zeros((0,), float)
    return np.vstack(pts_list), np.vstack(tg_list), np.concatenate(r_list)


def _try_extract_closed_loop_skeleton(
    Q_res: np.ndarray,
    g: Any,
    ppm: float,
    ink_bool: np.ndarray,
) -> Optional[np.ndarray]:
    """If a stroke is a pure single closed loop matching a closed-loop skeleton edge (e.g. O, loop of Ơ/Ô),
    trace that exact medial-axis loop starting at the closest point to Q_res[0] in Q_res's exact orientation."""
    if g is None or not getattr(g, "edges", None) or len(Q_res) < 12:
        return None
    arc_len = float(np.linalg.norm(np.diff(Q_res, axis=0), axis=1).sum())
    gap_end = float(np.linalg.norm(Q_res[-1] - Q_res[0]))
    if arc_len < 60.0 or gap_end > 22.0:
        return None
    # Signed area of reference loop
    x_q, y_q = Q_res[:, 0], Q_res[:, 1]
    area_q = 0.5 * float(np.sum(x_q * np.roll(y_q, -1) - np.roll(x_q, -1) * y_q))
    if abs(area_q) < 250.0:
        return None

    tQ = cKDTree(Q_res)
    best_edge = None
    best_score = 1e9
    for k, e in g.edges.items():
        if e["u"] != e["v"]:
            continue
        ep = np.asarray(e["pts"], float) / ppm
        if len(ep) < 12:
            continue
        tE = cKDTree(ep)
        d_qe = float(np.percentile(tE.query(Q_res)[0], 95))
        d_eq = float(np.percentile(tQ.query(ep)[0], 95))
        # Must tightly match this closed loop edge in both directions
        if d_qe <= 7.5 and d_eq <= 7.5:
            d0 = float(tE.query(Q_res[0])[0])
            if d0 <= 6.0 and (d_qe + d_eq) < best_score:
                best_score = d_qe + d_eq
                best_edge = ep
    if best_edge is None:
        return None

    ep = best_edge.copy()
    if float(np.linalg.norm(ep[-1] - ep[0])) < 1.5 and len(ep) > 3:
        ep = ep[:-1]
    # Orient loop to match signed area of Q_res
    x_e, y_e = ep[:, 0], ep[:, 1]
    area_e = 0.5 * float(np.sum(x_e * np.roll(y_e, -1) - np.roll(x_e, -1) * y_e))
    if area_e * area_q < 0:
        ep = ep[::-1].copy()
    # Roll so it starts at point closest to Q_res[0]
    j0 = int(np.argmin(np.linalg.norm(ep - Q_res[0], axis=1)))
    ep_rot = np.vstack([ep[j0:], ep[:j0], ep[j0:j0 + 1]])
    return _resample_poly(ep_rot, 0.5)


def _attract_to_medial_axis(
    P: np.ndarray,
    Q_ref: np.ndarray,
    sk_pts: np.ndarray,
    sk_tg: np.ndarray,
    sk_r: np.ndarray,
    ink_bool: np.ndarray,
    ppm: float,
    max_drift_mm: float = 5.2,
    is_loop: bool = False,
) -> np.ndarray:
    """B3 CORE: Pull each point P[k] smoothly onto the TRUE Medial Axis (`sk_pts` from skeleton graph `g`),
    respecting local tangent direction (never sucked into perpendicular junction branches!) and strictly
    staying inside `ink_bool` (never jumping across white holes!)."""
    P = np.asarray(P, float).copy()
    n = len(P)
    if n < 4 or len(sk_pts) < 4:
        return P
    H, W = ink_bool.shape
    t_sk = cKDTree(sk_pts)
    t_qref = cKDTree(Q_ref)

    # Local stroke unit tangent
    tg_p = np.gradient(P, axis=0)
    tg_p /= np.maximum(np.linalg.norm(tg_p, axis=1, keepdims=True), 1e-9)

    # Detect sharp corners so displacement smoothing never blurs cusps
    k_v = 3
    cusp_mask = np.zeros(n, bool)
    for i in range(k_v, n - k_v):
        v1 = P[i] - P[i - k_v]
        v2 = P[i + k_v] - P[i]
        n1, n2 = float(np.linalg.norm(v1)), float(np.linalg.norm(v2))
        if n1 > 1e-6 and n2 > 1e-6:
            cos_a = max(-1.0, min(1.0, float(np.dot(v1, v2) / (n1 * n2))))
            if cos_a < math.cos(math.radians(95.0)):
                cusp_mask[max(0, i - 2):min(n, i + 3)] = True

    disp = np.zeros_like(P)
    valid = np.zeros(n, bool)
    for i in range(n):
        # Query nearby medial-axis points within 5.5 mm
        cand = t_sk.query_ball_point(P[i], 5.5)
        if not cand:
            continue
        c_idx = np.asarray(cand, int)
        c_pts = sk_pts[c_idx]
        c_d = np.linalg.norm(c_pts - P[i], axis=1)
        # Filter by drift from Q_ref
        lim_d = 3.5 if (i == 0 or i == n - 1) else max_drift_mm
        dq_c = t_qref.query(c_pts)[0] if (0 < i < n - 1) else np.linalg.norm(c_pts - (Q_ref[0] if i == 0 else Q_ref[-1]), axis=1)
        ok_d = dq_c <= lim_d
        if not ok_d.any():
            continue
        c_idx = c_idx[ok_d]
        c_pts = c_pts[ok_d]
        c_d = c_d[ok_d]

        # Score: prefer close to P[i], tangent-aligned (|dot| near 1), and deep inside ink (larger sk_r)
        al = np.abs(sk_tg[c_idx] @ tg_p[i])
        # Strong penalty on perpendicular branches at T-junctions
        score = c_d + 2.2 * (1.0 - al) - 0.15 * sk_r[c_idx]
        order = np.argsort(score)
        for o_k in order[:6]:
            tgt = c_pts[o_k]
            if _segment_inside_ink(P[i], tgt, ink_bool, ppm):
                disp[i] = tgt - P[i]
                valid[i] = True
                break

    if not valid.any():
        return P

    # Smooth displacement along arc length (preserving cusps & endpoints)
    s_arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    ds_med = max(float(np.median(np.diff(s_arc))), 0.25)
    sig = 1.8 / ds_med
    if sig > 0.5:
        dx_s = gaussian_filter1d(disp[:, 0], sig, mode="nearest")
        dy_s = gaussian_filter1d(disp[:, 1], sig, mode="nearest")
        disp_sm = np.c_[dx_s, dy_s]
        disp_sm[cusp_mask] = disp[cusp_mask]
    else:
        disp_sm = disp

    P2 = P + disp_sm
    # Enforce drift cap & strict in-ink containment
    d_q2 = t_qref.query(P2)[0]
    over = d_q2 > max_drift_mm
    if over.any():
        d_p = t_qref.query(P)[0]
        frac = np.clip((max_drift_mm - d_p[over]) / np.maximum(d_q2[over] - d_p[over], 1e-6), 0.0, 1.0)
        P2[over] = P[over] + frac[:, None] * (P2[over] - P[over])
    if float(np.linalg.norm(P2[0] - Q_ref[0])) > 3.5:
        P2[0] = P[0]
    if float(np.linalg.norm(P2[-1] - Q_ref[-1])) > 3.5:
        P2[-1] = P[-1]
    if is_loop:
        P2[-1] = P2[0].copy()

    uv2 = np.clip(np.round(P2 * ppm).astype(int), [0, 0], [W - 1, H - 1])
    ok2 = ink_bool[uv2[:, 1], uv2[:, 0]]
    P2[~ok2] = P[~ok2]
    return P2


def _center_on_ink_chord(
    P: np.ndarray,
    Q_ref: np.ndarray,
    ink_bool: np.ndarray,
    dist_c: np.ndarray,
    ppm: float,
    max_drift_mm: float = 5.2,
    is_loop: bool = False,
    gain: float = 0.75,
) -> np.ndarray:
    """Fine normal-chord centering refinement (with junction guard and drift cap)."""
    P = np.asarray(P, float).copy()
    n = len(P)
    if n < 4:
        return P
    H, W = ink_bool.shape
    tg = np.gradient(P, axis=0)
    tg /= np.maximum(np.linalg.norm(tg, axis=1, keepdims=True), 1e-9)
    nv = np.c_[-tg[:, 1], tg[:, 0]]

    d_pos_all = dist_c[dist_c > 0] / ppm
    w_med = 2.0 * float(np.median(d_pos_all[d_pos_all >= np.percentile(d_pos_all, 50)])) if len(d_pos_all) else 10.0
    max_scan = max(18.0, 2.2 * w_med)
    step_s = 0.25
    st = np.arange(1, int(max_scan / step_s) + 2) * step_s

    def _inside_and_dist(Q_arr):
        uv = np.round(Q_arr * ppm).astype(int)
        ok = (uv[..., 0] >= 0) & (uv[..., 0] < W) & (uv[..., 1] >= 0) & (uv[..., 1] < H)
        ins = np.zeros(Q_arr.shape[:-1], bool)
        dv = np.zeros(Q_arr.shape[:-1], float)
        ins[ok] = ink_bool[uv[ok][:, 1], uv[ok][:, 0]]
        dv[ok] = dist_c[uv[ok][:, 1], uv[ok][:, 0]] / ppm
        return ins, dv

    Q_pos = P[:, None, :] + nv[:, None, :] * st[None, :, None]
    Q_neg = P[:, None, :] - nv[:, None, :] * st[None, :, None]
    ins_p, dv_p = _inside_and_dist(Q_pos)
    ins_n, dv_n = _inside_and_dist(Q_neg)
    dp = np.where(ins_p.all(1), max_scan, np.argmin(ins_p, axis=1) * step_s)
    dn = np.where(ins_n.all(1), max_scan, np.argmin(ins_n, axis=1) * step_s)
    chord = dp + dn
    sh = 0.5 * (dp - dn)

    junc = chord > max(2.2 * w_med, 22.0)
    if junc.any():
        k_lim = min(len(st), max(2, int(round(0.55 * w_med / step_s))))
        for idx_j in np.flatnonzero(junc):
            d_here = float(dist_c[int(np.clip(round(P[idx_j, 1] * ppm), 0, H - 1)),
                                  int(np.clip(round(P[idx_j, 0] * ppm), 0, W - 1))]) / ppm
            best_sh, best_d = 0.0, d_here
            for kk in range(k_lim):
                if not ins_p[idx_j, kk]:
                    break
                if dv_p[idx_j, kk] > best_d + 0.05:
                    best_d, best_sh = float(dv_p[idx_j, kk]), float(st[kk])
            for kk in range(k_lim):
                if not ins_n[idx_j, kk]:
                    break
                if dv_n[idx_j, kk] > best_d + 0.05:
                    best_d, best_sh = float(dv_n[idx_j, kk]), -float(st[kk])
            sh[idx_j] = best_sh

    s_arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    ds_med = max(float(np.median(np.diff(s_arc))), 0.25)
    sig = 2.0 / ds_med
    sh_sm = gaussian_filter1d(sh, sig, mode="nearest") if sig > 0.5 else sh
    P2 = P + (gain * sh_sm[:, None]) * nv

    t_qref = cKDTree(Q_ref)
    d_q = t_qref.query(P2)[0]
    over = d_q > max_drift_mm
    if over.any():
        d_p = t_qref.query(P)[0]
        frac = np.clip((max_drift_mm - d_p[over]) / np.maximum(d_q[over] - d_p[over], 1e-6), 0.0, 1.0)
        P2[over] = P[over] + frac[:, None] * (P2[over] - P[over])
    if float(np.linalg.norm(P2[0] - Q_ref[0])) > 3.5:
        P2[0] = P[0]
    if float(np.linalg.norm(P2[-1] - Q_ref[-1])) > 3.5:
        P2[-1] = P[-1]
    if is_loop:
        P2[-1] = P2[0].copy()

    uv2 = np.clip(np.round(P2 * ppm).astype(int), [0, 0], [W - 1, H - 1])
    ok2 = ink_bool[uv2[:, 1], uv2[:, 0]]
    P2[~ok2] = P[~ok2]
    return P2


def fill_uncovered_blobs_inout(
    polys: List[np.ndarray],
    radii: List[np.ndarray],
    reg_ref_paper: List[np.ndarray],
    closed_flags: List[bool],
    ink_mask: np.ndarray,
    dist_c: np.ndarray,
    ppm: float,
    topo_checker: Any = None,
    r_max_mm: Optional[float] = None,
    knot_mm: float = 3.0,
    ratio: float = 1.0,
    min_blob_mm2: float = 10.0,
    max_iters: int = 6,
) -> Tuple[List[np.ndarray], List[np.ndarray], int]:
    """V40-B reusable post-finish topology-guarded in-out blob-fill (NEVER adds pen-down, NEVER moves endpoints)."""
    import cv2
    ink_bool = np.asarray(ink_mask) > 0
    H, W = ink_bool.shape
    _, comp_labels = cv2.connectedComponents(ink_bool.astype(np.uint8), connectivity=8)
    ref_all = np.vstack([np.asarray(q, float) for q in reg_ref_paper])
    t_ref_all = cKDTree(ref_all)
    q_res_list = [_resample_poly(np.asarray(q, float), 0.5) for q in reg_ref_paper]

    polys = [np.asarray(p, float).copy() for p in polys]
    radii = [np.asarray(r, float).copy() for r in radii]
    spurs_added = 0

    for _iter in range(max_iters):
        sim_mask = _paint_strokes_mask(polys, radii, (H, W), ppm)
        miss_mask = ink_bool & (~sim_mask)
        n_cc, cc_lbl, stats, _ = cv2.connectedComponentsWithStats(miss_mask.astype(np.uint8), connectivity=8)
        blobs = []
        for cid in range(1, n_cc):
            area_mm2 = float(stats[cid, cv2.CC_STAT_AREA]) / (ppm * ppm)
            if area_mm2 >= min_blob_mm2:
                blobs.append((area_mm2, cid))
        if not blobs:
            break
        blobs.sort(reverse=True)
        inserted_any = False
        for area_mm2, cid in blobs[:5]:
            bm = (cc_lbl == cid)
            ys, xs = np.nonzero(bm)
            dt_bm = cv2.distanceTransform(bm.astype(np.uint8), cv2.DIST_L2, 5)
            d_bm_vals = dt_bm[ys, xs]
            d_ink_vals = dist_c[ys, xs]
            sc_b = d_bm_vals + 0.35 * np.minimum(d_ink_vals, (float(r_max_mm) * ppm if r_max_mm else 40.0))
            bi = int(np.argmax(sc_b))
            p_tgt = np.array([xs[bi] / ppm, ys[bi] / ppm], float)
            tgt_comp = int(comp_labels[ys[bi], xs[bi]])

            best_att = None
            for si, P in enumerate(polys):
                if len(P) < 3:
                    continue
                uv_s = np.clip(np.round(P * ppm).astype(int), [0, 0], [W - 1, H - 1])
                same_c = (comp_labels[uv_s[:, 1], uv_s[:, 0]] == tgt_comp)
                if not same_c.any():
                    continue
                cand_idx = np.flatnonzero(same_c)
                if len(cand_idx) > 2:
                    inter_c = cand_idx[(cand_idx > 0) & (cand_idx < len(P) - 1)]
                    if len(inter_c):
                        cand_idx = inter_c
                dists = np.linalg.norm(P[cand_idx] - p_tgt[None, :], axis=1)
                j_min = int(np.argmin(dists))
                d_min = float(dists[j_min])
                if best_att is None or d_min < best_att[0]:
                    best_att = (d_min, si, int(cand_idx[j_min]))
            if best_att is None or best_att[0] > 22.0:
                continue
            _, si, k_ins = best_att
            P_s = polys[si]
            if r_max_mm is not None and float(d_ink_vals[bi]) / ppm < 0.55 * float(r_max_mm):
                vec_in = P_s[k_ins] - p_tgt
                vlen = float(np.linalg.norm(vec_in))
                if vlen > 2.5:
                    for pull_mm in (min(3.5, 0.45 * vlen), min(2.0, 0.30 * vlen)):
                        cand_p = p_tgt + (vec_in / vlen) * pull_mm
                        u_c, v_c = int(np.clip(round(cand_p[0] * ppm), 0, W - 1)), int(np.clip(round(cand_p[1] * ppm), 0, H - 1))
                        if ink_bool[v_c, u_c] and dist_c[v_c, u_c] > d_ink_vals[bi]:
                            p_tgt = cand_p
                            break
            pth = _shortest_path_in_ink(P_s[k_ins], p_tgt, ink_bool, dist_c, ppm, margin_mm=24.0)
            if pth is None or len(pth) < 2:
                continue
            L_sp = float(np.linalg.norm(np.diff(pth, axis=0), axis=1).sum())
            if L_sp > 22.0:
                continue
            # V40-B V7: Ràng buộc độ dốc bán kính nhánh in-out khớp skeleton_width_slope=1.5 (dr/ds <= 0.72)
            # để đầu nhánh mỏng KHÔNG kéo tụt bề rộng của thân nét chính quanh chân nhánh!
            r_att = float(radii[si][k_ins])
            s_pth = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(pth, axis=0), axis=1))]
            uv_pth = np.clip(np.round(pth * ppm).astype(int), [0, 0], [W - 1, H - 1])
            r_pth = np.maximum(dist_c[uv_pth[:, 1], uv_pth[:, 0]] / ppm, 0.5)
            if r_max_mm is not None:
                r_pth = np.minimum(r_pth, float(r_max_mm))
            # Cắt lùi đầu nhánh tới điểm xa nhất mà bán kính không làm tụt r_att quá 1.2 mm theo độ dốc 0.72 mm/mm
            ok_slope = (r_pth + 0.72 * s_pth) >= (r_att - 1.2)
            if not ok_slope.all():
                bad_i = int(np.argmax(~ok_slope))
                if bad_i < 2:
                    continue
                pth = pth[:bad_i]
                r_pth = r_pth[:bad_i]
            # Kiểm nhánh đã cắt lùi có thực sự phủ thêm >= 4 mm² mực thiếu hay không
            new_paint = _paint_strokes_mask([pth], [r_pth], (H, W), ppm)
            gain_mm2 = float((new_paint & miss_mask).sum()) / (ppm * ppm)
            if gain_mm2 < 4.0:
                continue
            excursion = np.vstack([pth[1:], pth[::-1][1:]])
            r_e = np.r_[r_pth[1:], r_pth[::-1][1:]]
            P_cand = np.vstack([P_s[:k_ins + 1], excursion, P_s[k_ins + 1:]])
            all_cand = np.vstack([P_cand if m_i == si else polys[m_i] for m_i in range(len(polys))])
            p95_est = float(np.percentile(t_ref_all.query(all_cand)[0], 95))
            if p95_est > 5.75:
                continue
            if topo_checker is not None and si < len(q_res_list):
                is_cl = closed_flags[si] if si < len(closed_flags) else False
                rho_c, dir_c = topo_checker(P_cand, q_res_list[si], is_closed_loop=is_cl)
                if float(rho_c) < 0.915 or not bool(dir_c):
                    continue
            polys[si] = P_cand
            radii[si] = np.r_[radii[si][:k_ins + 1], r_e, radii[si][k_ins + 1:]]
            spurs_added += 1
            inserted_any = True
            break
        if not inserted_any:
            break
    if spurs_added > 0:
        radii, _ = optimize_widths_knots(polys, radii, ink_mask, ppm, ratio=ratio, r_max_mm=r_max_mm, knot_mm=knot_mm)
    return polys, radii, spurs_added


def build_v40_direct_strokes(
    reg_ref_paper: List[np.ndarray],
    ink_mask: np.ndarray,
    dist_c: np.ndarray,
    ppm: float,
    g: Any = None,
    topo_checker: Any = None,
    r_max_mm: Optional[float] = None,
    knot_mm: float = 3.0,
    ratio: float = 1.0,
    min_blob_mm2: float = 8.0,
) -> Tuple[List[Dict[str, Any]], Dict[str, Any]]:
    """V40-B V3 Core: build robot strokes directly from registered reference strokes `reg_ref_paper`,
    attracted onto the true Euclidean Medial Axis (`g.edges`), polished with chord centering & cusp-preserving
    smoothing, width-optimized, with topology-guarded short in-out spurs for uncovered ink >= min_blob_mm2,
    and post-spur anti-tiny-loop + strict step <= 0.80 mm in-ink guarantee."""
    import cv2

    ink_bool = np.asarray(ink_mask) > 0
    H, W = ink_bool.shape
    _, near_yx = distance_transform_edt(~ink_bool, return_indices=True)
    core_bool = dist_c >= 1.5
    core_near_yx = distance_transform_edt(~core_bool, return_indices=True)[1] if core_bool.any() else None
    _, comp_labels = cv2.connectedComponents(ink_bool.astype(np.uint8), connectivity=8)
    sk_pts, sk_tg, sk_r = _extract_skeleton_cloud(g, ppm)

    polys: List[np.ndarray] = []
    radii: List[np.ndarray] = []
    closed_flags: List[bool] = []
    q_res_list: List[np.ndarray] = []
    loops_stripped_total = 0

    for si, Q_ref in enumerate(reg_ref_paper):
        Q_ref = np.asarray(Q_ref, float)
        Q_res = _resample_poly(Q_ref, 0.5)
        q_res_list.append(Q_res)

        # 0. Check if this stroke is a pure single closed loop matching a closed skeleton loop (O, loop of Ơ/Ô)
        P_loop = _try_extract_closed_loop_skeleton(Q_res, g, ppm, ink_bool)
        if P_loop is not None:
            closed_flags.append(True)
            P = _smooth_cusp_preserving(P_loop, ink_bool, dist_c, near_yx, ppm, sigma_mm=1.2, cusp_deg=120.0)
            P[-1] = P[0].copy()
            P = _repair_ink_continuity(P, ink_bool, dist_c, ppm, near_yx=near_yx, max_step_mm=0.80)
            uv = np.clip(np.round(P * ppm).astype(int), [0, 0], [W - 1, H - 1])
            R = np.maximum(dist_c[uv[:, 1], uv[:, 0]] / ppm, 0.5)
            if r_max_mm is not None:
                R = np.minimum(R, float(r_max_mm))
            polys.append(P)
            radii.append(R)
            continue

        arc_len = float(np.linalg.norm(np.diff(Q_res, axis=0), axis=1).sum()) if len(Q_res) >= 2 else 0.0
        is_loop = (float(np.linalg.norm(Q_res[-1] - Q_res[0])) < 10.0) and (arc_len > 40.0)
        closed_flags.append(is_loop)

        # 1. Project reference stroke strictly inside true ink mask
        P = _snap_points_inside_ink(Q_res, ink_bool, near_yx, dist_c, ppm, core_near_yx=core_near_yx)
        for ep_i, q_ep in ((0, Q_res[0]), (-1, Q_res[-1])):
            u_q, v_q = int(np.clip(round(q_ep[0] * ppm), 0, W - 1)), int(np.clip(round(q_ep[1] * ppm), 0, H - 1))
            if ink_bool[v_q, u_q]:
                P[ep_i] = q_ep.copy()
            else:
                iy, ix = near_yx[0, v_q, u_q], near_yx[1, v_q, u_q]
                P[ep_i] = np.array([ix / ppm, iy / ppm], float)
        if is_loop:
            P[-1] = P[0].copy()
        P = _repair_ink_continuity(P, ink_bool, dist_c, ppm, near_yx=near_yx, max_step_mm=0.80)

        # 2. B3: Safe ink-chord centering (never jumps across white holes or adjacent parallel legs like M/A!)
        for _ in range(2):
            P = _center_on_ink_chord(P, Q_res, ink_bool, dist_c, ppm, max_drift_mm=5.2, is_loop=is_loop, gain=0.85)
            P = _repair_ink_continuity(P, ink_bool, dist_c, ppm, near_yx=near_yx, max_step_mm=0.80)

        uv = np.clip(np.round(P * ppm).astype(int), [0, 0], [W - 1, H - 1])
        r_cur = np.maximum(dist_c[uv[:, 1], uv[:, 0]] / ppm, 0.5)
        P_c, _ = center_in_section(P, ink_bool, ppm, max_shift_frac=0.45, smooth_mm=2.5, k_junction=1.8, r_ref=r_cur)
        t_qref = cKDTree(Q_res)
        over = t_qref.query(P_c)[0] > 5.2
        P_c[over] = P[over]
        if float(np.linalg.norm(P_c[0] - Q_res[0])) > 3.5:
            P_c[0] = P[0]
        if float(np.linalg.norm(P_c[-1] - Q_res[-1])) > 3.5:
            P_c[-1] = P[-1]
        if is_loop:
            P_c[-1] = P_c[0].copy()
        P = P_c

        # 3. Cusp-preserving smooth + curvature limit + anti-tiny-loop
        P = _smooth_cusp_preserving(P, ink_bool, dist_c, near_yx, ppm, sigma_mm=1.2, cusp_deg=120.0)
        if is_loop:
            P[-1] = P[0].copy()
        P = _repair_ink_continuity(P, ink_bool, dist_c, ppm, near_yx=near_yx, max_step_mm=0.80)
        P, n_lp = _detect_and_strip_tiny_loops(P, ink_bool, dist_c, ppm, ref_pts=Q_res)
        loops_stripped_total += n_lp
        P = _repair_ink_continuity(P, ink_bool, dist_c, ppm, near_yx=near_yx, max_step_mm=0.80)
        if is_loop:
            P[-1] = P[0].copy()

        uv = np.clip(np.round(P * ppm).astype(int), [0, 0], [W - 1, H - 1])
        R = np.maximum(dist_c[uv[:, 1], uv[:, 0]] / ppm, 0.5)
        if r_max_mm is not None:
            R = np.minimum(R, float(r_max_mm))
        polys.append(P)
        radii.append(R)

    # 4. Step 1 of ink coverage: 3 mm knot width optimization FIRST
    radii, wopt_rep = optimize_widths_knots(
        polys, radii, ink_mask, ppm, ratio=ratio, r_max_mm=r_max_mm, knot_mm=knot_mm,
    )

    # 5. Gentle 1-way endpoint extension strictly within <= 4.0 mm of Q_ref[0]/Q_ref[-1] and inside ink_bool
    sim_mask = _paint_strokes_mask(polys, radii, (H, W), ppm)
    end_ext_pts = 0
    for si, (P, R, Q_ref, is_loop) in enumerate(zip(polys, radii, reg_ref_paper, closed_flags)):
        if is_loop or len(P) < 4:
            continue
        Q_ref = np.asarray(Q_ref, float)
        for end_side in (0, -1):
            q_anchor = Q_ref[0] if end_side == 0 else Q_ref[-1]
            cur_p = P[0] if end_side == 0 else P[-1]
            u0, v0 = int(np.clip(round(cur_p[0] * ppm), 0, W - 1)), int(np.clip(round(cur_p[1] * ppm), 0, H - 1))
            comp_id = int(comp_labels[v0, u0])
            rad_px = int(round(4.0 * ppm))
            x0, x1 = max(0, int(round(q_anchor[0] * ppm)) - rad_px), min(W, int(round(q_anchor[0] * ppm)) + rad_px + 1)
            y0, y1 = max(0, int(round(q_anchor[1] * ppm)) - rad_px), min(H, int(round(q_anchor[1] * ppm)) + rad_px + 1)
            sub_miss = ink_bool[y0:y1, x0:x1] & (~sim_mask[y0:y1, x0:x1]) & (comp_labels[y0:y1, x0:x1] == comp_id)
            if int(sub_miss.sum()) < int(2.0 * ppm * ppm):
                continue
            ys, xs = np.nonzero(sub_miss)
            pts_c = np.c_[(xs + x0) / ppm, (ys + y0) / ppm]
            d_anc = np.linalg.norm(pts_c - q_anchor[None, :], axis=1)
            ok_a = d_anc <= 4.0
            if not ok_a.any():
                continue
            pts_c = pts_c[ok_a]
            ys_c, xs_c = ys[ok_a] + y0, xs[ok_a] + x0
            best_i = int(np.argmax(dist_c[ys_c, xs_c]))
            target = pts_c[best_i]
            if float(np.linalg.norm(target - cur_p)) < 0.7:
                continue
            pth = _shortest_path_in_ink(cur_p, target, ink_bool, dist_c, ppm, margin_mm=10.0)
            if pth is not None and len(pth) >= 2:
                uv_p = np.clip(np.round(pth * ppm).astype(int), [0, 0], [W - 1, H - 1])
                r_p = np.maximum(dist_c[uv_p[:, 1], uv_p[:, 0]] / ppm, 0.5)
                if r_max_mm is not None:
                    r_p = np.minimum(r_p, float(r_max_mm))
                if end_side == 0:
                    polys[si] = np.vstack([pth[::-1][:-1], P])
                    radii[si] = np.r_[r_p[::-1][:-1], R]
                else:
                    polys[si] = np.vstack([P, pth[1:]])
                    radii[si] = np.r_[R, r_p[1:]]
                P, R = polys[si], radii[si]
                end_ext_pts += len(pth) - 1
                sim_mask |= _paint_strokes_mask([pth], [r_p], (H, W), ppm)

    # 6. Step 2 of ink coverage: topology-guarded short in-out spurs ONLY for remaining uncovered blobs >= min_blob_mm2
    #    Handles both side blobs AND giant calligraphy blobs wider than 2*r_max_mm (C, E, P, R) by targeting
    #    the true interior center of the uncovered blob (distanceTransform(bm)) rather than the already-painted rim!
    spurs_added = 0
    spur_len_mm = 0.0
    ref_all = np.vstack([np.asarray(q, float) for q in reg_ref_paper])
    t_ref_all = cKDTree(ref_all)

    for _iter in range(12):
        sim_mask = _paint_strokes_mask(polys, radii, (H, W), ppm)
        miss_mask = ink_bool & (~sim_mask)
        n_cc, cc_lbl, stats, _ = cv2.connectedComponentsWithStats(miss_mask.astype(np.uint8), connectivity=8)
        blobs = []
        for cid in range(1, n_cc):
            area_mm2 = float(stats[cid, cv2.CC_STAT_AREA]) / (ppm * ppm)
            if area_mm2 >= 6.0:
                blobs.append((area_mm2, cid))
        if not blobs:
            break
        blobs.sort(reverse=True)
        inserted_any = False
        for area_mm2, cid in blobs[:6]:
            bm = (cc_lbl == cid)
            ys, xs = np.nonzero(bm)
            # True center of the uncovered blob itself (not the border touching sim_mask!)
            dt_bm = cv2.distanceTransform(bm.astype(np.uint8), cv2.DIST_L2, 5)
            d_bm_vals = dt_bm[ys, xs]
            d_ink_vals = dist_c[ys, xs]
            # Combine blob centrality + ink depth so brush disk covers the blob without spilling
            sc_b = d_bm_vals + 0.35 * np.minimum(d_ink_vals, (float(r_max_mm) * ppm if r_max_mm else 40.0))
            bi = int(np.argmax(sc_b))
            p_tgt = np.array([xs[bi] / ppm, ys[bi] / ppm], float)
            tgt_comp = int(comp_labels[ys[bi], xs[bi]])

            best_att = None
            for si, P in enumerate(polys):
                if len(P) < 3:
                    continue
                uv_s = np.clip(np.round(P * ppm).astype(int), [0, 0], [W - 1, H - 1])
                same_c = (comp_labels[uv_s[:, 1], uv_s[:, 0]] == tgt_comp)
                if not same_c.any():
                    continue
                cand_idx = np.flatnonzero(same_c)
                if len(cand_idx) > 2:
                    inter_c = cand_idx[(cand_idx > 0) & (cand_idx < len(P) - 1)]
                    if len(inter_c):
                        cand_idx = inter_c
                dists = np.linalg.norm(P[cand_idx] - p_tgt[None, :], axis=1)
                j_min = int(np.argmin(dists))
                d_min = float(dists[j_min])
                if best_att is None or d_min < best_att[0]:
                    best_att = (d_min, si, int(cand_idx[j_min]))
            if best_att is None or best_att[0] > 24.0:
                continue
            _, si, k_ins = best_att
            P_s = polys[si]
            # If p_tgt is very close to outer ink edge in a giant blob, pull slightly inward toward P_s[k_ins]
            # so a brush disk of radius <= r_max_mm sits comfortably inside ink while reaching the rim!
            if r_max_mm is not None and float(d_ink_vals[bi]) / ppm < 0.55 * float(r_max_mm):
                vec_in = P_s[k_ins] - p_tgt
                vlen = float(np.linalg.norm(vec_in))
                if vlen > 2.5:
                    for pull_mm in (min(3.5, 0.45 * vlen), min(2.0, 0.30 * vlen)):
                        cand_p = p_tgt + (vec_in / vlen) * pull_mm
                        u_c, v_c = int(np.clip(round(cand_p[0] * ppm), 0, W - 1)), int(np.clip(round(cand_p[1] * ppm), 0, H - 1))
                        if ink_bool[v_c, u_c] and dist_c[v_c, u_c] > d_ink_vals[bi]:
                            p_tgt = cand_p
                            break
            pth = _shortest_path_in_ink(P_s[k_ins], p_tgt, ink_bool, dist_c, ppm, margin_mm=24.0)
            if pth is None or len(pth) < 2:
                continue
            L_sp = float(np.linalg.norm(np.diff(pth, axis=0), axis=1).sum())
            if L_sp > 24.0:
                continue
            # V40-B V7: Ràng buộc độ dốc bán kính nhánh in-out khớp skeleton_width_slope=1.5 (dr/ds <= 0.72)
            r_att = float(radii[si][k_ins])
            s_pth = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(pth, axis=0), axis=1))]
            uv_pth = np.clip(np.round(pth * ppm).astype(int), [0, 0], [W - 1, H - 1])
            r_pth = np.maximum(dist_c[uv_pth[:, 1], uv_pth[:, 0]] / ppm, 0.5)
            if r_max_mm is not None:
                r_pth = np.minimum(r_pth, float(r_max_mm))
            ok_slope = (r_pth + 0.72 * s_pth) >= (r_att - 1.2)
            if not ok_slope.all():
                bad_i = int(np.argmax(~ok_slope))
                if bad_i < 2:
                    continue
                pth = pth[:bad_i]
                r_pth = r_pth[:bad_i]
            new_paint = _paint_strokes_mask([pth], [r_pth], (H, W), ppm)
            gain_mm2 = float((new_paint & miss_mask).sum()) / (ppm * ppm)
            if gain_mm2 < 4.0:
                continue
            excursion = np.vstack([pth[1:], pth[::-1][1:]])
            r_e = np.r_[r_pth[1:], r_pth[::-1][1:]]
            P_cand = np.vstack([P_s[:k_ins + 1], excursion, P_s[k_ins + 1:]])
            all_cand = np.vstack([P_cand if m_i == si else polys[m_i] for m_i in range(len(polys))])
            p95_est = float(np.percentile(t_ref_all.query(all_cand)[0], 95))
            if p95_est > 5.80:
                continue
            if topo_checker is not None:
                rho_c, dir_c = topo_checker(P_cand, q_res_list[si], is_closed_loop=closed_flags[si])
                if float(rho_c) < 0.910 or not bool(dir_c):
                    continue
            polys[si] = P_cand
            radii[si] = np.r_[radii[si][:k_ins + 1], r_e, radii[si][k_ins + 1:]]
            spurs_added += 1
            spur_len_mm += L_sp
            inserted_any = True
            break
        if not inserted_any:
            break

    # 7. Post-spur anti-tiny-loop + strict step <= 0.80 mm & in-ink repair BEFORE final width optimization
    for si in range(len(polys)):
        P = polys[si]
        P, n_lp2 = _detect_and_strip_tiny_loops(P, ink_bool, dist_c, ppm, ref_pts=q_res_list[si])
        loops_stripped_total += n_lp2
        P = _repair_ink_continuity(P, ink_bool, dist_c, ppm, near_yx=near_yx, max_step_mm=0.80)
        if closed_flags[si] and len(P) >= 2:
            if float(np.linalg.norm(P[-1] - P[0])) <= 0.80:
                P[-1] = P[0].copy()
        polys[si] = P
        uv = np.clip(np.round(P * ppm).astype(int), [0, 0], [W - 1, H - 1])
        r_init = np.maximum(dist_c[uv[:, 1], uv[:, 0]] / ppm, 0.5)
        if r_max_mm is not None:
            r_init = np.minimum(r_init, float(r_max_mm))
        radii[si] = r_init

    # 8. Final 3 mm knot width optimization (does NOT alter geometry P -> max_step & in-ink preserved!)
    radii, wopt_rep = optimize_widths_knots(
        polys, radii, ink_mask, ppm, ratio=ratio, r_max_mm=r_max_mm, knot_mm=knot_mm,
    )

    out: List[Dict[str, Any]] = []
    for si, (P, R) in enumerate(zip(polys, radii)):
        uv = np.clip(np.round(P * ppm).astype(int), [0, 0], [W - 1, H - 1])
        r_ins = np.maximum(dist_c[uv[:, 1], uv[:, 0]] / ppm, 0.5)
        out.append(dict(
            xy=P,
            r=R,
            r_inscribed=r_ins,
            span=None,
            run=si,
            edges=[],
            reference_stroke=si + 1,
        ))

    rep_extra = dict(
        v40_direct=True,
        loops_stripped=loops_stripped_total,
        end_ext_pts=end_ext_pts,
        spurs_in_out=spurs_added,
        spur_in_out_mm=round(spur_len_mm, 1),
        width_opt=wopt_rep,
        closed_loop_strokes=[i for i, fl in enumerate(closed_flags) if fl],
    )
    return out, rep_extra


def count_tiny_loops_exact(P: np.ndarray, W: np.ndarray, ref_pts: Optional[np.ndarray] = None) -> int:
    """Exact parity with audit_v40._detect_tiny_loops: count abnormal tiny loops not present in reference."""
    P = np.asarray(P, float)
    W = np.asarray(W, float)
    if len(P) < 8:
        return 0
    ds = np.linalg.norm(np.diff(P, axis=0), axis=1)
    s = np.r_[0.0, np.cumsum(ds)]
    if s[-1] < 8.0:
        return 0
    v = np.diff(P, axis=0)
    vn = np.linalg.norm(v, axis=1)
    ok = vn > 1e-6
    if ok.sum() < 6:
        return 0
    Pu = P[np.r_[0, np.flatnonzero(ok) + 1]]
    Wu = W[np.r_[0, np.flatnonzero(ok) + 1]]
    vu = np.diff(Pu, axis=0)
    ang = np.arctan2(vu[:, 1], vu[:, 0])
    dang = (np.diff(ang) + np.pi) % (2.0 * np.pi) - np.pi
    su = np.r_[0.0, np.cumsum(np.linalg.norm(vu, axis=1))]
    n = len(dang)
    rad150 = math.radians(150.0)
    rad260 = math.radians(260.0)
    rad220 = math.radians(220.0)
    dang_l = dang.tolist()
    su_l = su.tolist()
    loops = 0
    i = 0
    while i < n - 3:
        cum = 0.0
        found_j = -1
        su_i = su_l[i]
        for j in range(i, n):
            if su_l[j + 1] - su_i > 28.0:
                break
            dj = dang_l[j]
            if dj > rad150 or dj < -rad150:
                break
            cum += dj
            if cum >= rad260 or cum <= -rad260:
                pts_w = Pu[i:j + 2]
                w_loc = float(np.median(Wu[i:j + 2]))
                span = float(np.linalg.norm(pts_w.max(0) - pts_w.min(0)))
                arc_l = su_l[j + 1] - su_i
                r_eff = arc_l / max(abs(cum), 1e-6)
                if r_eff < max(0.5 * w_loc, 3.0) and span < max(1.3 * w_loc, 10.0):
                    in_ref = False
                    if ref_pts is not None and len(ref_pts) >= 8:
                        c = pts_w.mean(0)
                        near_r = np.flatnonzero(np.linalg.norm(ref_pts - c, axis=1) <= max(span, 6.0))
                        if len(near_r) >= 6:
                            vr = np.diff(ref_pts[near_r], axis=0)
                            vr = vr[np.linalg.norm(vr, axis=1) > 1e-6]
                            if len(vr) >= 4:
                                ar = np.arctan2(vr[:, 1], vr[:, 0])
                                dar = (np.diff(ar) + np.pi) % (2.0 * np.pi) - np.pi
                                if abs(float(dar.sum())) >= rad220:
                                    in_ref = True
                    if not in_ref:
                        found_j = j
                        break
        if found_j >= 0:
            loops += 1
            i = found_j + 2
        else:
            i += 1
    return loops


def _signed_area_2d(pts: np.ndarray) -> float:
    if len(pts) < 3:
        return 0.0
    x, y = pts[:, 0], pts[:, 1]
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def reorient_runs_to_ref(
    runs: List[Dict[str, Any]],
    reg_ref_paper: List[np.ndarray],
    ink_bool: np.ndarray,
    dist_c: np.ndarray,
    ppm: float,
) -> Tuple[List[Dict[str, Any]], bool]:
    """V40-C Part (2): Pure geometry-preserving traversal reordering (NEVER alters stroke geometry!).
    Applies when len(runs) == len(reg_ref_paper):
    - Reorders strokes to match reference order (Hungarian on bidirectional Chamfer distance).
    - Closed loops: rotates start point to nearest point to Q_ref[0], matches signed-area orientation,
      and ends at nearest point to Q_ref[-1] (or closes back to start), carrying exact r/Z along each vertex!
    - Open strokes: reverses (xy, r) if reversed endpoints match Q_ref strictly better than forward.
    """
    from scipy.optimize import linear_sum_assignment

    k = len(runs)
    if k == 0 or k != len(reg_ref_paper):
        return runs, False

    rob_polys = [np.asarray(it["xy"], float) for it in runs]
    ref_polys = [np.asarray(q, float) for q in reg_ref_paper]

    # Step 1: Hungarian stroke ordering by bidirectional Chamfer distance
    C = np.zeros((k, k), float)
    for i, P in enumerate(rob_polys):
        tP = cKDTree(P)
        for j, Q in enumerate(ref_polys):
            tQ = cKDTree(Q)
            C[i, j] = float(tQ.query(P)[0].mean() + tP.query(Q)[0].mean())
    ri, ci = linear_sum_assignment(C)
    order_for_ref = [0] * k
    for r_idx, c_idx in zip(ri, ci):
        order_for_ref[int(c_idx)] = int(r_idx)

    changed = (order_for_ref != list(range(k)))
    out_runs: List[Dict[str, Any]] = []

    for qi in range(k):
        src_item = runs[order_for_ref[qi]]
        xy = np.asarray(src_item["xy"], float).copy()
        rr = np.asarray(src_item["r"], float).copy()
        Q = ref_polys[qi]
        if len(xy) < 3 or len(Q) < 2:
            out_runs.append(dict(src_item, xy=xy, r=rr, reference_stroke=qi + 1))
            continue

        arc_l = float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum())
        gap_close = float(np.linalg.norm(xy[-1] - xy[0]))
        area_xy = _signed_area_2d(xy)
        area_q = _signed_area_2d(Q)
        is_closed_geom = (gap_close <= 16.0) and (arc_l > 40.0) and (abs(area_xy) > 200.0)

        if is_closed_geom:
            # Build continuous closed ring keeping exact (xy, r) pairing
            ring_xy, ring_r = xy, rr
            if gap_close > 0.9:
                bridge = _shortest_path_in_ink(xy[-1], xy[0], ink_bool, dist_c, ppm, margin_mm=18.0)
                if bridge is not None and len(bridge) >= 2:
                    t_br = np.linspace(0.0, 1.0, len(bridge))
                    r_br = rr[-1] * (1.0 - t_br) + rr[0] * t_br
                    ring_xy = np.vstack([xy, bridge[1:-1]])
                    ring_r = np.r_[rr, r_br[1:-1]]
            elif gap_close < 0.9 and len(xy) > 3:
                ring_xy = xy[:-1]
                ring_r = rr[:-1]

            # Try BOTH loop orientations (+1 and -1), rotate start to Q[0], end at Q[-1] (wrapping past 1 full turn
            # if Q continues past start), strip any tiny bridge loop ONLY if count_tiny_loops_exact > 0,
            # and pick the orientation matching signed area & topology (never pick backwards orientation!).
            from .stroke_reference import _stroke_topology_check
            q_gap = float(np.linalg.norm(Q[-1] - Q[0]))
            is_lp_q = (q_gap < 10.0) and (float(np.linalg.norm(np.diff(Q, axis=0), axis=1).sum()) > 40.0)
            best_loop_cand = None
            for rev_flag in (False, True):
                r_xy = ring_xy[::-1].copy() if rev_flag else ring_xy.copy()
                r_rr = ring_r[::-1].copy() if rev_flag else ring_r.copy()
                j0 = int(np.argmin(np.linalg.norm(r_xy - Q[0], axis=1)))
                rot_xy = np.vstack([r_xy[j0:], r_xy[:j0]])
                rot_r = np.r_[r_rr[j0:], r_rr[:j0]]
                n_ring = len(rot_xy)
                if q_gap <= 12.0:
                    c_xy = np.vstack([rot_xy, rot_xy[:1]])
                    c_r = np.r_[rot_r, rot_r[:1]]
                else:
                    j1 = int(np.argmin(np.linalg.norm(rot_xy - Q[-1], axis=1)))
                    if j1 <= int(0.45 * n_ring):
                        c_xy = np.vstack([rot_xy, rot_xy[:j1 + 1]])
                        c_r = np.r_[rot_r, rot_r[:j1 + 1]]
                    elif j1 >= int(0.75 * n_ring):
                        L_q = float(np.linalg.norm(np.diff(Q, axis=0), axis=1).sum())
                        L_r = float(np.linalg.norm(np.diff(rot_xy, axis=0), axis=1).sum())
                        if L_q >= 0.96 * L_r:
                            c_xy = np.vstack([rot_xy, rot_xy[:j1 + 1]])
                            c_r = np.r_[rot_r, rot_r[:j1 + 1]]
                        else:
                            c_xy = rot_xy[:j1 + 1].copy()
                            c_r = rot_r[:j1 + 1].copy()
                    else:
                        c_xy = np.vstack([rot_xy, rot_xy[:1]])
                        c_r = np.r_[rot_r, rot_r[:1]]
                # Strip any tiny bridge loop ONLY if exact detector finds one
                if count_tiny_loops_exact(c_xy, 2.0 * c_r, ref_pts=Q) > 0:
                    c_xy_cl, n_lp_c = _detect_and_strip_tiny_loops(c_xy, ink_bool, dist_c, ppm, ref_pts=Q)
                    if n_lp_c > 0 and len(c_xy_cl) >= 4:
                        c_xy = c_xy_cl
                        c_r = c_r[cKDTree(rot_xy).query(c_xy)[1]]
                rho_c, dir_c = _stroke_topology_check(c_xy, Q, is_closed_loop=is_lp_q)
                d_end = (min(float(np.linalg.norm(c_xy[-1] - c_xy[0])), float(np.linalg.norm(c_xy[-1] - Q[-1])))
                         if q_gap <= 10.0 else float(np.linalg.norm(c_xy[-1] - Q[-1])))
                se_c = max(float(np.linalg.norm(c_xy[0] - Q[0])), d_end)
                area_match = 1 if (abs(area_q) <= 50.0 or (_signed_area_2d(rot_xy) * area_q) > 0.0) else 0
                sc_c = (1 if (dir_c and float(rho_c) >= 0.85) else 0, 1 if dir_c else 0, area_match, round(float(rho_c), 2), -se_c)
                if best_loop_cand is None or sc_c > best_loop_cand[0]:
                    best_loop_cand = (sc_c, se_c, c_xy, c_r)

            _, new_se, new_xy, new_r = best_loop_cand
            orig_se = max(float(np.linalg.norm(xy[0] - Q[0])),
                          min(float(np.linalg.norm(xy[-1] - xy[0])), float(np.linalg.norm(xy[-1] - Q[-1]))) if q_gap <= 10.0 else float(np.linalg.norm(xy[-1] - Q[-1])))
            if new_se < orig_se - 0.5:
                xy, rr = new_xy, new_r
                changed = True
        else:
            # Open stroke: reverse (xy, r) if reversed endpoints match Q strictly better
            err_fwd = max(float(np.linalg.norm(xy[0] - Q[0])), float(np.linalg.norm(xy[-1] - Q[-1])))
            err_rev = max(float(np.linalg.norm(xy[-1] - Q[0])), float(np.linalg.norm(xy[0] - Q[-1])))
            if err_rev < err_fwd - 0.5:
                xy = xy[::-1].copy()
                rr = rr[::-1].copy()
                changed = True

        out_runs.append(dict(src_item, xy=xy, r=rr, r_inscribed=rr.copy(), reference_stroke=qi + 1))

    return out_runs, changed
