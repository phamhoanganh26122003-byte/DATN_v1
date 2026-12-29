"""Bốn hàm nhỏ dùng khi ghép chữ: đọc CSV, quaternion sang ma trận quay, đường cong bậc 5, làm mảnh Zhang-Suen."""
from __future__ import annotations
import csv
import math
from pathlib import Path
from typing import Any, Dict, List, Optional
import cv2
import numpy as np


def _read_csv(p: Path) -> List[Dict[str, str]]:
    with Path(p).open(encoding="utf-8-sig", newline="") as fh:
        return list(csv.DictReader(fh))


def _quat_to_R(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    q = np.array([qx, qy, qz, qw], dtype=np.float64)
    q /= np.linalg.norm(q)
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def fit_quintic(t: np.ndarray, X: np.ndarray, max_dev_mm: float = 1.0, n_out: Optional[int] = None,
                min_sigma_mm: float = 0.15) -> Optional[Dict[str, Any]]:
    """Quintic (k=5) smoothing spline per coordinate on a strictly increasing parameter.

    Smoothing starts from the measured noise (robust 2nd-difference estimate) and is halved until the maximum
    deviation from the samples is <= max_dev_mm, so corners are not cut beyond that bound."""
    from scipy.interpolate import UnivariateSpline

    t = np.asarray(t, dtype=np.float64)
    X = np.asarray(X, dtype=np.float64).reshape(len(t), -1)
    keep = np.r_[True, np.diff(t) > 1e-9]
    t, X = t[keep], X[keep]
    n = len(t)
    if n < 8:
        return None
    d2 = X[2:] - 2 * X[1:-1] + X[:-2]
    sig = max(min_sigma_mm, float(np.median(np.linalg.norm(d2, axis=1))) / 0.6745 / math.sqrt(6.0 * X.shape[1]))
    s = n * sig * sig
    m = n_out or max(4 * n, 50)
    tt = np.linspace(t[0], t[-1], m)
    # Between samples a near-interpolating quintic can ring (overshoot by metres where samples are close in t).
    # Every candidate is therefore also checked on the dense output against the piecewise-linear samples.
    lin = np.column_stack([np.interp(tt, t, X[:, j]) for j in range(X.shape[1])])
    dense_tol = 4.0 * max_dev_mm + 6.0 * sig
    seg = np.clip(np.searchsorted(t, tt, side="right") - 1, 0, n - 2)
    allowed = dense_tol + 0.5 * np.linalg.norm(X[seg + 1] - X[seg], axis=1)   # a true curve may bow off its chord
    best = None
    for _ in range(14):
        try:
            spl_c = [UnivariateSpline(t, X[:, j], k=5, s=s) for j in range(X.shape[1])]
        except Exception:
            break
        fit = np.column_stack([sp(t) for sp in spl_c])
        dev_c = np.linalg.norm(fit - X, axis=1)
        Xd = np.column_stack([sp(tt) for sp in spl_c])
        dense_ok = bool(np.isfinite(Xd).all() and bool(np.all(np.linalg.norm(Xd - lin, axis=1) <= allowed)))
        if dense_ok and (best is None or float(dev_c.max()) < best[2]):
            best = (spl_c, s, float(dev_c.max()), dev_c, Xd)
        if dense_ok and float(dev_c.max()) <= max_dev_mm:
            break
        s *= 0.5
    if best is None:
        return None
    spl, s, _, dev, Xd = best
    out = dict(t=tt, X=Xd, sigma_mm=sig, max_dev_mm=float(dev.max()),
               rms_dev_mm=float(np.sqrt(np.mean(dev ** 2))), smoothing_s=s, dense_check_tol=dense_tol)
    for k, name in ((1, "d1"), (2, "d2"), (3, "d3")):
        out[name] = np.column_stack([sp.derivative(k)(tt) for sp in spl])
    return out


def zhang_suen_thinning(binary_mask: np.ndarray) -> np.ndarray:
    """Pure-NumPy vectorized Zhang-Suen topological thinning -> 0/255 uint8 1px skeleton."""
    full = (binary_mask > 0).astype(np.uint8)
    nz_y, nz_x = np.nonzero(full)
    if len(nz_y) == 0:
        return np.zeros_like(full, dtype=np.uint8)
    H_full, W_full = full.shape
    r0 = max(0, int(nz_y.min()) - 1)
    r1 = min(H_full, int(nz_y.max()) + 2)
    c0 = max(0, int(nz_x.min()) - 1)
    c1 = min(W_full, int(nz_x.max()) + 2)
    img = full[r0:r1, c0:c1].copy()
    prev = np.zeros_like(img)
    while True:
        changed = False
        for step in (0, 1):
            p = img
            n = np.zeros_like(p); n[1:, :] = p[:-1, :]
            s = np.zeros_like(p); s[:-1, :] = p[1:, :]
            e = np.zeros_like(p); e[:, :-1] = p[:, 1:]
            w = np.zeros_like(p); w[:, 1:] = p[:, :-1]
            ne = np.zeros_like(p); ne[1:, :-1] = p[:-1, 1:]
            se = np.zeros_like(p); se[:-1, :-1] = p[1:, 1:]
            sw = np.zeros_like(p); sw[:-1, 1:] = p[1:, :-1]
            nw = np.zeros_like(p); nw[1:, 1:] = p[:-1, :-1]

            B = n + ne + e + se + s + sw + w + nw
            # Clockwise transitions 0->1: N, NE, E, SE, S, SW, W, NW, N
            A = (
                ((n == 0) & (ne == 1)).astype(np.uint8)
                + ((ne == 0) & (e == 1)).astype(np.uint8)
                + ((e == 0) & (se == 1)).astype(np.uint8)
                + ((se == 0) & (s == 1)).astype(np.uint8)
                + ((s == 0) & (sw == 1)).astype(np.uint8)
                + ((sw == 0) & (w == 1)).astype(np.uint8)
                + ((w == 0) & (nw == 1)).astype(np.uint8)
                + ((nw == 0) & (n == 1)).astype(np.uint8)
            )
            if step == 0:
                cond3 = (n * e * s) == 0
                cond4 = (e * s * w) == 0
            else:
                cond3 = (n * e * w) == 0
                cond4 = (n * s * w) == 0
            rem = (p == 1) & (B >= 2) & (B <= 6) & (A == 1) & cond3 & cond4
            if np.any(rem):
                img = p.copy()
                img[rem] = 0
                changed = True
        if not changed or np.array_equal(img, prev):
            break
        prev = img.copy()

    # Topology-preserving sequential L-staircase cleanup: only remove deg>=3 pixels
    # that form an orthogonal L-corner (e.g. N&E) AND whose 8 neighbors form strictly ONE 8-connected component!
    sk = img.copy()
    h, w = sk.shape
    ys, xs = np.where(sk > 0)
    ring_offs = [(-1, 0), (-1, 1), (0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1)]
    for py, px in zip(ys.tolist(), xs.tolist()):
        if not sk[py, px] or py == 0 or py == h - 1 or px == 0 or px == w - 1:
            continue
        ring = [int(sk[py + dy, px + dx]) for dy, dx in ring_offs]
        if sum(ring) < 3:
            continue
        has_orth_pair = any(ring[i] == 1 and ring[(i + 2) & 7] == 1 for i in (0, 2, 4, 6))
        if not has_orth_pair:
            continue
        # Count 8-connected components on the 3x3 ring (excluding center)
        patch = sk[py - 1 : py + 2, px - 1 : px + 2].copy()
        patch[1, 1] = 0
        n_cc, _ = cv2.connectedComponents(patch, connectivity=8)
        if n_cc == 2:  # 1 foreground component + background
            sk[py, px] = 0
    out_full = np.zeros((H_full, W_full), dtype=np.uint8)
    out_full[r0:r1, c0:c1] = sk * 255
    return out_full
