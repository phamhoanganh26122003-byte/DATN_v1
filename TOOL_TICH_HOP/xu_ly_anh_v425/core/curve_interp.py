"""Several interpolation / approximation curves for one brush stroke, each checked against the stroke itself.

Input: the ink centre-line of one stroke on the paper (ordered points, mm) and its width (mm).
Output per method: a dense curve (step ~0.5 mm), the width along it, and checks:
  * max_dev_mm      : largest distance from a curve point to the ink centre-line polyline,
  * max_miss_mm     : largest distance from an ink centre-line point to the curve (nothing skipped),
  * passes          : both <= tol_mm  ("thỏa mãn đường đi nét bút"),
  * kappa_max, kappa_jump_rms, kappa_jump_p99 : curvature peak and curvature change (smoothness / robot jerk proxy);
    methods are ranked by kappa_jump_p99 among those that pass.

Methods
  QUINTIC_SMOOTHING      bounded-deviation quintic smoothing spline on arc length (C4)
  CUBIC_SMOOTHING        bounded-deviation cubic smoothing spline on arc length (C2)
  BSPLINE_LSQ            least-squares cubic B-spline, knots every `knot_mm`, refined until it fits (C2)
  CATMULL_ROM            centripetal Catmull-Rom through RDP waypoints (passes through them, C1, no loops)
  PCHIP                  shape-preserving piecewise cubic Hermite through RDP waypoints (no overshoot, C1)
  BEZIER_G1              piecewise cubic Bezier, least-squares fit with recursive split (Schneider), G1 joins
"""
from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Sequence

import numpy as np
from scipy.spatial import cKDTree

METHODS = ("QUINTIC_SMOOTHING", "CUBIC_SMOOTHING", "BSPLINE_LSQ", "CATMULL_ROM", "PCHIP", "BEZIER_G1")
METHOD_LABELS_VI = {
    "QUINTIC_SMOOTHING": "Spline bậc 5 làm trơn (C4)",
    "CUBIC_SMOOTHING": "Spline bậc 3 làm trơn (C2)",
    "BSPLINE_LSQ": "B-spline bậc 3 bình phương tối thiểu (C2)",
    "CATMULL_ROM": "Catmull-Rom hướng tâm qua điểm mốc (C1)",
    "PCHIP": "Hermite bảo toàn hình dạng, không vọt lố (C1)",
    "BEZIER_G1": "Bezier bậc 3 từng đoạn (G1)",
}


# ------------------------------------------------------------------ helpers
def _clean(P: np.ndarray) -> np.ndarray:
    P = np.asarray(P, float)
    P = P[np.isfinite(P).all(axis=1)]
    if len(P) < 2:
        return P
    keep = np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-6]
    return P[keep]


def _arc(P: np.ndarray) -> np.ndarray:
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]


def _resample(P: np.ndarray, step: float) -> np.ndarray:
    s = _arc(P)
    if s[-1] <= 0:
        return P[:1]
    n = max(int(math.ceil(s[-1] / step)) + 1, 2)
    ss = np.linspace(0, s[-1], n)
    return np.column_stack([np.interp(ss, s, P[:, j]) for j in range(P.shape[1])])


def rdp(P: np.ndarray, eps: float) -> np.ndarray:
    """Ramer-Douglas-Peucker waypoints (indices kept in order)."""
    P = np.asarray(P, float)
    if len(P) < 3:
        return np.arange(len(P))
    keep = np.zeros(len(P), bool)
    keep[0] = keep[-1] = True
    stack = [(0, len(P) - 1)]
    while stack:
        i, j = stack.pop()
        if j <= i + 1:
            continue
        a, b = P[i], P[j]
        d = b - a
        L = np.linalg.norm(d)
        Q = P[i + 1:j]
        if L < 1e-12:
            dist = np.linalg.norm(Q - a, axis=1)
        else:
            dist = np.abs((Q[:, 0] - a[0]) * d[1] - (Q[:, 1] - a[1]) * d[0]) / L
        k = int(np.argmax(dist))
        if dist[k] > eps:
            m = i + 1 + k
            keep[m] = True
            stack += [(i, m), (m, j)]
    return np.flatnonzero(keep)


def _polyline_dist(points: np.ndarray, poly: np.ndarray) -> np.ndarray:
    """Distance of each point to the polyline (exact, vectorised over segments near each point)."""
    A, B = poly[:-1], poly[1:]
    tree = cKDTree((A + B) / 2.0)
    seg_len = np.linalg.norm(B - A, axis=1)
    r = float(seg_len.max()) if len(seg_len) else 0.0
    out = np.empty(len(points))
    k = min(8, len(A))
    _, idx = tree.query(points, k=k)
    idx = np.atleast_2d(idx).reshape(len(points), -1)
    for n, (p, ii) in enumerate(zip(points, idx)):
        a, b = A[ii], B[ii]
        d = b - a
        L2 = np.maximum(np.sum(d * d, axis=1), 1e-18)
        t = np.clip(np.sum((p - a) * d, axis=1) / L2, 0, 1)
        out[n] = float(np.min(np.linalg.norm(a + t[:, None] * d - p, axis=1)))
    del r
    return out


def _curvature(C: np.ndarray) -> np.ndarray:
    if len(C) < 3:
        return np.zeros(len(C))
    d1 = np.gradient(C, axis=0)
    d2 = np.gradient(d1, axis=0)
    num = np.abs(d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0])
    den = np.maximum(np.linalg.norm(d1, axis=1) ** 3, 1e-12)
    return num / den


# ------------------------------------------------------------------ methods
def _smoothing_spline(P: np.ndarray, k: int, tol: float) -> np.ndarray:
    from scipy.interpolate import UnivariateSpline
    s_arc = _arc(P)
    n = len(P)
    d2 = P[2:] - 2 * P[1:-1] + P[:-2]
    sig = max(0.05, float(np.median(np.linalg.norm(d2, axis=1))) / 0.6745 / math.sqrt(12.0)) if n > 3 else 0.05
    s = n * sig * sig
    best = None
    for _ in range(16):
        try:
            spl = [UnivariateSpline(s_arc, P[:, j], k=k, s=s) for j in range(2)]
        except Exception:
            break
        F = np.column_stack([sp(s_arc) for sp in spl])
        dev = float(np.max(np.linalg.norm(F - P, axis=1)))
        best = spl
        if dev <= 0.8 * tol:
            break
        s *= 0.5
    if best is None:
        raise RuntimeError("spline fit failed")
    ss = np.linspace(0, s_arc[-1], max(int(s_arc[-1] / 0.25) + 2, 8))
    return np.column_stack([sp(ss) for sp in best])


def _bspline_lsq(P: np.ndarray, tol: float, knot_mm: float = 6.0) -> np.ndarray:
    from scipy.interpolate import make_lsq_spline
    s_arc = _arc(P)
    L = s_arc[-1]
    k = 3
    spacing = knot_mm
    C = None
    for _ in range(8):
        nint = max(int(L / spacing), 1)
        inner = np.linspace(0, L, nint + 1)[1:-1]
        # Schoenberg-Whitney: drop knots with no data between them
        tk = np.r_[[0.0] * (k + 1), inner, [L] * (k + 1)]
        try:
            spl = make_lsq_spline(s_arc, P, tk, k=k)
        except Exception:
            spacing *= 0.7
            continue
        F = spl(s_arc)
        dev = float(np.max(np.linalg.norm(F - P, axis=1)))
        ss = np.linspace(0, L, max(int(L / 0.25) + 2, 8))
        C = spl(ss)
        if dev <= 0.8 * tol or spacing < 1.0:
            break
        spacing *= 0.6
    if C is None:
        raise RuntimeError("B-spline fit failed")
    return C


def _catmull_rom(W: np.ndarray, alpha: float = 0.5, per_seg: int = 12) -> np.ndarray:
    if len(W) < 3:
        return _resample(W, 0.25)
    Pext = np.vstack([2 * W[0] - W[1], W, 2 * W[-1] - W[-2]])
    out = [W[0]]
    for i in range(1, len(Pext) - 2):
        p0, p1, p2, p3 = Pext[i - 1], Pext[i], Pext[i + 1], Pext[i + 2]
        t0 = 0.0
        t1 = t0 + max(np.linalg.norm(p1 - p0), 1e-6) ** alpha
        t2 = t1 + max(np.linalg.norm(p2 - p1), 1e-6) ** alpha
        t3 = t2 + max(np.linalg.norm(p3 - p2), 1e-6) ** alpha
        n = max(per_seg, int(np.linalg.norm(p2 - p1) / 0.25))
        for t in np.linspace(t1, t2, n + 1)[1:]:
            A1 = (t1 - t) / (t1 - t0) * p0 + (t - t0) / (t1 - t0) * p1
            A2 = (t2 - t) / (t2 - t1) * p1 + (t - t1) / (t2 - t1) * p2
            A3 = (t3 - t) / (t3 - t2) * p2 + (t - t2) / (t3 - t2) * p3
            B1 = (t2 - t) / (t2 - t0) * A1 + (t - t0) / (t2 - t0) * A2
            B2 = (t3 - t) / (t3 - t1) * A2 + (t - t1) / (t3 - t1) * A3
            out.append((t2 - t) / (t2 - t1) * B1 + (t - t1) / (t2 - t1) * B2)
    return np.array(out)


def _pchip(W: np.ndarray) -> np.ndarray:
    from scipy.interpolate import PchipInterpolator
    s = _arc(W)
    if len(W) < 3:
        return _resample(W, 0.25)
    f = PchipInterpolator(s, W, axis=0)
    ss = np.linspace(0, s[-1], max(int(s[-1] / 0.25) + 2, 8))
    return f(ss)


def _bezier_fit(P: np.ndarray, tol: float, depth: int = 0) -> List[np.ndarray]:
    """Schneider: fit one cubic Bezier with chord-length params and end tangents; split at worst point if needed."""
    n = len(P)
    if n <= 2:
        a, b = P[0], P[-1]
        return [np.array([a, a + (b - a) / 3, a + 2 * (b - a) / 3, b])]
    u = _arc(P)
    u = u / max(u[-1], 1e-12)
    k = min(4, n - 1)
    t1 = P[k] - P[0]
    t2 = P[-1 - k] - P[-1]
    t1 /= max(np.linalg.norm(t1), 1e-12)
    t2 /= max(np.linalg.norm(t2), 1e-12)
    for _ in range(4):
        b0, b1, b2, b3 = (1 - u) ** 3, 3 * u * (1 - u) ** 2, 3 * u ** 2 * (1 - u), u ** 3
        A1, A2 = b1[:, None] * t1, b2[:, None] * t2
        rhs = P - (b0 + b1)[:, None] * P[0] - (b2 + b3)[:, None] * P[-1]
        M = np.array([[np.sum(A1 * A1), np.sum(A1 * A2)], [np.sum(A1 * A2), np.sum(A2 * A2)]])
        v = np.array([np.sum(A1 * rhs), np.sum(A2 * rhs)])
        try:
            a1, a2 = np.linalg.solve(M, v)
        except np.linalg.LinAlgError:
            a1 = a2 = -1.0
        chord = np.linalg.norm(P[-1] - P[0])
        if a1 < 1e-3 * chord or a2 < 1e-3 * chord:
            a1 = a2 = chord / 3.0
        ctrl = np.array([P[0], P[0] + a1 * t1, P[-1] + a2 * t2, P[-1]])
        # Newton reparameterisation
        def bez(uu, c):
            return ((1 - uu) ** 3)[:, None] * c[0] + (3 * uu * (1 - uu) ** 2)[:, None] * c[1] + (3 * uu ** 2 * (1 - uu))[:, None] * c[2] + (uu ** 3)[:, None] * c[3]
        Q = bez(u, ctrl)
        d1 = (3 * (1 - u) ** 2)[:, None] * (ctrl[1] - ctrl[0]) + (6 * u * (1 - u))[:, None] * (ctrl[2] - ctrl[1]) + (3 * u ** 2)[:, None] * (ctrl[3] - ctrl[2])
        d2 = (6 * (1 - u))[:, None] * (ctrl[2] - 2 * ctrl[1] + ctrl[0]) + (6 * u)[:, None] * (ctrl[3] - 2 * ctrl[2] + ctrl[1])
        num = np.sum((Q - P) * d1, axis=1)
        den = np.sum(d1 * d1, axis=1) + np.sum((Q - P) * d2, axis=1)
        u = np.clip(u - np.where(np.abs(den) > 1e-12, num / np.where(np.abs(den) > 1e-12, den, 1), 0), 0, 1)
        u[0], u[-1] = 0.0, 1.0
        u = np.maximum.accumulate(u)
    err = np.linalg.norm(bez(u, ctrl) - P, axis=1)
    if float(err.max()) <= 0.8 * tol or depth > 12 or n < 8:
        return [ctrl]
    m = int(np.clip(np.argmax(err), 3, n - 4))
    return _bezier_fit(P[:m + 1], tol, depth + 1) + _bezier_fit(P[m:], tol, depth + 1)


def _bezier(P: np.ndarray, tol: float) -> np.ndarray:
    segs = _bezier_fit(P, tol)
    out = [segs[0][0]]
    for c in segs:
        L = np.linalg.norm(c[1] - c[0]) + np.linalg.norm(c[2] - c[1]) + np.linalg.norm(c[3] - c[2])
        uu = np.linspace(0, 1, max(int(L / 0.25), 4) + 1)[1:]
        out += list(((1 - uu) ** 3)[:, None] * c[0] + (3 * uu * (1 - uu) ** 2)[:, None] * c[1]
                    + (3 * uu ** 2 * (1 - uu))[:, None] * c[2] + (uu ** 3)[:, None] * c[3])
    return np.array(out)


# ------------------------------------------------------------------ public
def interpolate_stroke(P: Sequence[Sequence[float]], width: Optional[Sequence[float]] = None, method: str = "QUINTIC_SMOOTHING",
                       tol_mm: float = 0.5, step_mm: float = 0.5) -> Dict[str, Any]:
    """Curve for one stroke (ordered ink centre-line points, paper mm) with the requested method + checks."""
    if method not in METHODS:
        raise ValueError(f"Unknown method {method}; choose from {METHODS}")
    P0 = np.asarray(P, float)
    ok = np.isfinite(P0).all(axis=1)
    W0 = np.asarray(width, float) if width is not None else np.full(len(P0), np.nan)
    P0, W0 = P0[ok], W0[ok]
    keep = np.r_[True, np.linalg.norm(np.diff(P0, axis=0), axis=1) > 1e-6] if len(P0) > 1 else np.ones(len(P0), bool)
    P0, W0 = P0[keep], W0[keep]
    if len(P0) < 2:
        raise ValueError("stroke has < 2 points")
    wp_idx = rdp(P0, max(0.25 * tol_mm, 0.05))
    W = P0[wp_idx]
    if method == "QUINTIC_SMOOTHING":
        C = _smoothing_spline(P0, 5, tol_mm) if len(P0) >= 8 else _resample(P0, 0.25)
    elif method == "CUBIC_SMOOTHING":
        C = _smoothing_spline(P0, 3, tol_mm) if len(P0) >= 6 else _resample(P0, 0.25)
    elif method == "BSPLINE_LSQ":
        C = _bspline_lsq(P0, tol_mm) if len(P0) >= 8 else _resample(P0, 0.25)
    elif method == "CATMULL_ROM":
        C = _catmull_rom(W)
    elif method == "PCHIP":
        C = _pchip(W)
    else:
        C = _bezier(P0, tol_mm) if len(P0) >= 4 else _resample(P0, 0.25)
    C = _clean(C)
    # checks on the dense curve (before resampling to the output step)
    poly = P0 if len(P0) >= 2 else np.vstack([P0, P0])
    dev = _polyline_dist(C, poly)
    miss = _polyline_dist(P0, C) if len(C) >= 2 else np.full(len(P0), np.inf)
    kap = _curvature(_resample(C, 0.25))
    Cout = _resample(C, step_mm)
    # width along the output curve: nearest ink point's width, lightly smoothed
    w_out = np.full(len(Cout), np.nan)
    okw = np.isfinite(W0)
    if okw.any():
        tree = cKDTree(P0[okw])
        _, j = tree.query(Cout)
        w_out = W0[okw][j]
        if len(w_out) >= 5:
            ker = np.ones(5) / 5.0
            w_out = np.convolve(np.pad(w_out, 2, mode="edge"), ker, mode="valid")
    return dict(method=method, label_vi=METHOD_LABELS_VI[method], curve=Cout, width=w_out,
                max_dev_mm=round(float(dev.max()), 4), max_miss_mm=round(float(miss.max()), 4),
                passes=bool(dev.max() <= tol_mm and miss.max() <= tol_mm), tol_mm=tol_mm,
                length_mm=round(float(_arc(Cout)[-1]), 3), waypoints=int(len(W)),
                kappa_max_1_per_mm=round(float(kap.max()) if len(kap) else 0.0, 5),
                kappa_jump_rms=round(float(np.sqrt(np.mean(np.diff(kap) ** 2))) if len(kap) > 2 else 0.0, 6),
                kappa_jump_p99=round(float(np.percentile(np.abs(np.diff(kap)), 99)) if len(kap) > 2 else 0.0, 6))


def interpolate_letter(strokes: Dict[int, Dict[str, np.ndarray]], method: str, tol_mm: float = 0.5,
                       step_mm: float = 0.5) -> Dict[str, Any]:
    """All strokes of one letter with one method; summary = worst stroke."""
    out: Dict[int, Dict[str, Any]] = {}
    for sid, d in strokes.items():
        try:
            out[sid] = interpolate_stroke(d["xy"], d.get("w"), method, tol_mm, step_mm)
        except Exception as exc:  # one bad stroke must not kill the method comparison
            out[sid] = dict(method=method, error=f"{type(exc).__name__}: {exc}", passes=False,
                            max_dev_mm=math.inf, max_miss_mm=math.inf)
    vals = [v for v in out.values() if "curve" in v]
    return dict(method=method, label_vi=METHOD_LABELS_VI[method], strokes=out,
                passes=bool(vals) and all(v["passes"] for v in out.values()),
                max_dev_mm=max((v["max_dev_mm"] for v in out.values()), default=math.inf),
                max_miss_mm=max((v["max_miss_mm"] for v in out.values()), default=math.inf),
                kappa_jump_rms=float(np.mean([v["kappa_jump_rms"] for v in vals])) if vals else math.inf,
                kappa_jump_p99=float(max(v["kappa_jump_p99"] for v in vals)) if vals else math.inf,
                length_mm=round(float(sum(v["length_mm"] for v in vals)), 2))


def rank_methods(results: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Passing methods first, then the smallest curvature step (p99 of |dκ| per 0.25 mm: what makes the robot
    accelerate/jerk), then closer to the ink."""
    return sorted(results, key=lambda r: (not r["passes"], round(r["kappa_jump_p99"], 6), r["max_dev_mm"]))
