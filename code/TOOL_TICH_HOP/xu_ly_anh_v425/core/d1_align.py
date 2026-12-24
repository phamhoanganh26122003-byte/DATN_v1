"""THỬ NGHIỆM (05/12/2026) — KHÔNG dùng khi xuất file. Giữ lại để tái lập kết quả trong
reports/NOI_SUY_DIEM_2MM_KET_QUA_20261205_1245.md.

Đặt đỉnh quay đầu nét (cusp) đúng vào một nút d1 của v2_1.

v2_1 chia lại file Excel bằng dây cung 3D dài đúng `step` (2 mm): điểm nút kế tiếp là giao đầu tiên của mặt cầu bán
kính 2 mm (tâm = nút trước) với đường gấp khúc Excel. Ở chỗ nét quay đầu (đi tới rồi quay lại, hoặc chữ V nhọn), phần
đầu nhọn ngắn hơn 2 mm nằm TRONG mặt cầu nên bị bỏ qua: không nút nào nằm ở đỉnh, spline khớp bậc 5 quay đầu sớm và
robot không vẽ tới đỉnh (thiếu tới 2 mm mực ở mỗi đầu nhọn; đo trên chữ C: mất một mảng 51 mm² ở đầu nét nhấn sâu).

Cách sửa (chỉ trên phần bút chạm giấy, theo thứ tự dọc đường): với mỗi đỉnh V, tìm nút cuối q trước V (cách V một
khoảng d < 2 mm) rồi
  * nếu d > 1 mm: kéo dài đỉnh thêm e = 2 - d (< 1 mm) theo hướng đi tới -> đỉnh mới cách q đúng 2 mm, là một nút,
    robot đi tới đỉnh thay vì quay đầu sớm d mm;
  * nếu d <= 1 mm: giữ nguyên (robot quay đầu sớm <= 1 mm; kéo dài sẽ vượt >= 1 mm, cắt đỉnh không đổi nút nào).
Sai khác ở đỉnh vì thế luôn <= 1 mm (thay cho việc thiếu tới 2 mm). Tính lại nút sau mỗi đỉnh vì nút phía sau thay đổi.
Không tạo dòng XYZ trùng nhau. Góc bút / thời gian của điểm mới lấy theo điểm đỉnh cũ.
"""
from __future__ import annotations

from typing import Any, Dict, List, Tuple

import numpy as np


def march_knots(P: np.ndarray, step: float = 2.0) -> Tuple[np.ndarray, np.ndarray]:
    """Same sphere/polyline marching as v2_1 `tao_d1_theo_buoc` (forward pass). Returns knot xyz and their polyline
    parameter (segment index + fraction, as a float: j - 1 + u means on segment (j-1, j))."""
    P = np.asarray(P, float)
    knots, par = [P[0].copy()], [0.0]
    p, j, cpar = P[0], 1, 0.0
    n = len(P)
    while j < n:
        while j < n and np.linalg.norm(P[j] - p) < step:
            j += 1
        if j == n:
            break
        prev_par = j - 1.0
        start = P[j - 1] if prev_par > cpar else p
        spar = prev_par if prev_par > cpar else cpar
        e, f = P[j] - start, start - p
        a, b, c = float(e @ e), float(2 * f @ e), float(f @ f - step * step)
        if a <= 0:
            j += 1
            continue
        u = float(np.clip((-b + np.sqrt(max(b * b - 4 * a * c, 0.0))) / (2 * a), 0.0, 1.0))
        q = start + u * e
        newpar = (j - 1) + (np.linalg.norm(q - P[j - 1]) / max(np.linalg.norm(P[j] - P[j - 1]), 1e-12))
        if newpar <= cpar + 1e-12 and np.linalg.norm(q - p) < 1e-9:
            break
        p, cpar = q, newpar
        knots.append(q.copy())
        par.append(newpar)
    return np.asarray(knots), np.asarray(par)


def find_cusps(P: np.ndarray, contact: np.ndarray, min_turn_deg: float = 100.0, win_mm: float = 1.0,
               min_sep_mm: float = 3.0) -> List[int]:
    """Row indices of sharp turns (direction change > min_turn_deg measured over +-win_mm of arc) on contact rows."""
    P = np.asarray(P, float)[:, :3]
    s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    n = len(P)
    turn = np.zeros(n)
    for i in range(1, n - 1):
        if not contact[i]:
            continue
        a = int(np.searchsorted(s, s[i] - win_mm))
        b = int(np.searchsorted(s, s[i] + win_mm))
        a, b = max(0, min(a, i - 1)), min(n - 1, max(b, i + 1))
        if not (contact[a] and contact[b]):
            continue
        u, v = P[i] - P[a], P[b] - P[i]
        nu, nv = np.linalg.norm(u[:2]), np.linalg.norm(v[:2])
        if nu < 1e-6 or nv < 1e-6:
            continue
        turn[i] = np.degrees(np.arccos(np.clip(u[:2] @ v[:2] / (nu * nv), -1, 1)))
    cand = [i for i in range(1, n - 1) if turn[i] >= min_turn_deg and turn[i] >= turn[i - 1] and turn[i] >= turn[i + 1]]
    out: List[int] = []
    for i in sorted(cand, key=lambda k: -turn[k]):
        if all(abs(s[i] - s[k]) >= min_sep_mm for k in out):
            out.append(i)
    return sorted(out)


def proxy_curve(rows: np.ndarray, step: float = 2.0, n_per_knot: int = 20) -> Tuple[np.ndarray, np.ndarray]:
    """Path the robot follows between d1 knots, without v2_1: quintic spline through the knots, uniform in the knot
    index (v2_1 spaces knots uniformly in time and interpolates joints with k=5; over 2 mm the joint->TCP map is
    near-linear: vs the real IK/FK curve p95 0.003 mm). Returns (knots, dense curve)."""
    from scipy.interpolate import make_interp_spline
    K, _ = march_knots(np.asarray(rows, float)[:, :3], step)
    if len(K) < 6:
        return K, K
    sp = make_interp_spline(np.arange(len(K)), K, k=5)
    u = np.linspace(0, len(K) - 1, (len(K) - 1) * n_per_knot + 1)
    return K, sp(u)


def _local_error(rows: np.ndarray, curve: np.ndarray, V: np.ndarray, paper_z: float, radius: float = 4.0) -> float:
    """max(loss, overshoot) near V: loss = farthest target (contact) point within `radius` of V from the curve;
    overshoot = farthest curve point within `radius` of V from the target polyline (contact part)."""
    from scipy.spatial import cKDTree
    T = np.asarray(rows, float)[:, :3]
    seg = []
    for i in range(len(T) - 1):
        if T[i, 2] < paper_z - 0.05 and T[i + 1, 2] < paper_z - 0.05 and np.linalg.norm(T[i] - V) < radius + 3:
            n = max(int(np.linalg.norm(T[i + 1] - T[i]) / 0.1), 1)
            seg.append(T[i] + (T[i + 1] - T[i]) * np.linspace(0, 1, n, endpoint=False)[:, None])
    if not seg:
        return 0.0
    tgt = np.vstack(seg)
    near_t = tgt[np.linalg.norm(tgt - V, axis=1) < radius]
    near_c = curve[(np.linalg.norm(curve - V, axis=1) < radius) & (curve[:, 2] < paper_z - 0.05)]
    if not len(near_t) or not len(near_c):
        return 0.0
    loss = float(cKDTree(curve).query(near_t)[0].max())
    over = float(cKDTree(tgt).query(near_c)[0].max())
    return max(loss, over)


def align_cusps_to_knots(data: np.ndarray, step: float = 2.0, paper_z: float = 0.0, min_turn_deg: float = 100.0,
                         max_change_mm: float = 1.0, min_press_mm: float = 0.0) -> Tuple[np.ndarray, Dict[str, Any]]:
    """Return rows (x, y, z, rx, ry, rz[, t]) whose sharp contact turns are v2_1 d1 knots. See module doc."""
    a = np.asarray(data, float).copy()
    contact = a[:, 2] < paper_z - 0.05
    cusps = find_cusps(a[:, :3], contact, min_turn_deg)
    log: List[Dict[str, Any]] = []
    for ci in range(len(cusps)):
        # re-locate this cusp in the modified array (rows before it may have been removed / inserted)
        P = a[:, :3]
        contact = a[:, 2] < paper_z - 0.05
        cur = find_cusps(P, contact, min_turn_deg)
        done_pts = [np.asarray(x["new_tip"]) for x in log]
        cur = [i for i in cur if all(np.linalg.norm(P[i] - q) > 0.5 for q in done_pts)]
        if not cur:
            break
        iv = cur[0]
        V = P[iv]
        knots, par = march_knots(P, step)
        before = np.flatnonzero(par < iv - 1e-9)
        if not len(before):
            continue
        kq = before[-1]
        q = knots[kq]
        d = float(np.linalg.norm(V - q))
        if d < 0.05 or d >= step - 0.05:
            log.append(dict(row=int(iv), d_mm=round(d, 3), action="DA_TRUNG_NUT", new_tip=V.tolist()))
            continue
        if d <= max_change_mm or (paper_z - V[2]) < min_press_mm:
            # robot already turns at q (the tip is inside q's 2 mm sphere): loss <= d <= 1 mm, nothing to gain by
            # trimming (the knots would not change); extending would overshoot by 2 - d >= 1 mm -> keep
            log.append(dict(row=int(iv), d_mm=round(d, 3), action="GIU_NGUYEN", change_mm=0.0, new_tip=V.tolist()))
            continue
        e = step - d
        u = V - P[iv - 1]
        nu = np.linalg.norm(u)
        if nu < 1e-9:
            continue
        Vn = V + u / nu * e
        w = Vn - q
        Vn = q + w / max(np.linalg.norm(w), 1e-12) * (step + 1e-5)   # just beyond the sphere: v2_1 takes it
        row = a[iv].copy()
        row[:3] = Vn
        b_ = np.vstack([a[:iv + 1], row[None, :], a[iv:]])  # V -> Vn (tip) -> V (back on the return leg)
        # keep the extension only if the robot path (quintic through the knots) follows the stroke better there
        err0 = _local_error(a, proxy_curve(a, step)[1], V, paper_z)
        err1 = _local_error(a, proxy_curve(b_, step)[1], V, paper_z)
        if err1 < err0 - 0.05:
            a = b_
            log.append(dict(row=int(iv), d_mm=round(d, 3), action="KEO_DAI_DINH", change_mm=round(float(np.linalg.norm(Vn - V)), 3),
                            err_before_mm=round(err0, 3), err_after_mm=round(err1, 3), new_tip=Vn.tolist()))
        else:
            log.append(dict(row=int(iv), d_mm=round(d, 3), action="GIU_NGUYEN", change_mm=0.0,
                            err_before_mm=round(err0, 3), err_ext_mm=round(err1, 3), new_tip=V.tolist()))
    # never leave consecutive duplicate XYZ rows (v2_1 rejects them)
    keep = [0]
    for i in range(1, len(a)):
        if np.linalg.norm(a[i, :3] - a[keep[-1], :3]) > 1e-6:
            keep.append(i)
    a = a[keep]
    if a.shape[1] > 6:
        a[:, 6] = np.maximum.accumulate(a[:, 6])
        for i in range(1, len(a)):
            if a[i, 6] <= a[i - 1, 6]:
                a[i, 6] = a[i - 1, 6] + 1e-3
    info = dict(cusps=len(cusps), aligned=sum(1 for x in log if x["action"] == "KEO_DAI_DINH"),
                max_change_mm=round(max([x.get("change_mm", 0.0) for x in log] or [0.0]), 3), log=log[:60])
    return a, info


def align_run_ends(data: np.ndarray, step: float = 2.0, paper_z: float = 0.0, n_grid: int = 80,
                   tol_mm: float = 0.05) -> Tuple[np.ndarray, Dict[str, Any]]:
    """Make the LAST contact point of every pen-down a v2_1 d1 knot, so the robot lifts exactly where the stroke ends
    (otherwise the last knot before the end lies up to 2 mm earlier and the joint spline leaves the paper early:
    measured on 27 letters, 56 of 119 visible centre-line deviations were at stroke ends).

    Only the AIR part before the pen-down is changed: the straight descent along the pen axis is lengthened by
    delta in [0, step) (its top moves up along the axis; the preceding air travel is ramped up by the same amount),
    which shifts the phase of the knots along the stroke. Contact geometry, orientation and timing are untouched."""
    a = np.asarray(data, float).copy()
    contact = a[:, 2] < paper_z - 0.05
    idx = np.flatnonzero(contact)
    if not len(idx):
        return a, dict(runs=0, aligned=0, log=[])
    runs = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1)
    log: List[Dict[str, Any]] = []
    prev_end = -1
    for r in runs:
        s, e = int(r[0]), int(r[-1])
        P = a[:, :3]
        lo = prev_end + 1
        if s - lo < 2:
            prev_end = e
            continue
        top = lo + int(np.argmax(P[lo:s, 2]))          # highest air row before this pen-down
        P0 = P[s].copy()
        L = float(np.linalg.norm(P[top] - P0))
        if L < 1.0:
            prev_end = e
            continue

        def variant(delta: float) -> np.ndarray:
            b = a.copy()
            if delta > 0:
                f = (L + delta) / L
                b[top:s, :3] = P0 + (a[top:s, :3] - P0) * f          # stretch the descent (top .. s-1) away from P0
                lift = b[top, :3] - a[top, :3]
                if top > lo:                                         # ramp the preceding air travel to the new top
                    seg = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(a[lo:top + 1, :3], axis=0), axis=1))]
                    w = seg / max(seg[-1], 1e-9)
                    b[lo:top, :3] = a[lo:top, :3] + w[:-1, None] * lift
                    if lo > 0 and prev_end < 0:
                        pass
            return b

        def gap(b: np.ndarray) -> float:
            K, _ = march_knots(b[:, :3], step)
            return float(np.min(np.linalg.norm(K - b[e, :3], axis=1)))

        g0 = gap(a)
        best = (g0, 0.0)
        if g0 > tol_mm:
            for delta in np.linspace(0.0, step, n_grid, endpoint=False)[1:]:
                g = gap(variant(float(delta)))
                if g < best[0]:
                    best = (g, float(delta))
                if g <= tol_mm / 2:
                    break
            # refine around the best grid value
            if best[1] > 0 and best[0] > tol_mm / 2:
                lo_d, hi_d = max(best[1] - step / n_grid, 0.0), min(best[1] + step / n_grid, step)
                for delta in np.linspace(lo_d, hi_d, 41):
                    g = gap(variant(float(delta)))
                    if g < best[0]:
                        best = (g, float(delta))
        if best[1] > 0 and best[0] < g0:
            a = variant(best[1])
        log.append(dict(run_end_row=e, gap_before_mm=round(g0, 3), gap_after_mm=round(best[0], 3), air_delta_mm=round(best[1], 3)))
        prev_end = e
    return a, dict(runs=len(runs), aligned=sum(1 for x in log if x["air_delta_mm"] > 0),
                   gap_after_max_mm=max([x["gap_after_mm"] for x in log] or [0.0]), log=log[:60])
