"""Depth-consistent single-marker pose: MAP fusion of the marker corners with a pose prior.

Problem (measured on MVI_3368): a frame that sees only ONE sticker gets its depth from that 8-11 mm square
(IPPE). Fisher sigma_z is ~6 mm median (p90 ~10 mm) versus ~1.5 mm for multi-face frames, and the switch
between single- and multi-face frames produced median |dZ| jumps of 8-15 mm.

Method: minimise   sum ||proj(T, X_i) - u_i||^2 / sigma_px^2              (measured corners, unchanged)
                 + ((t - t_prior) . ray)^2 / sigma_depth^2                 (depth along the line of sight only)
                 + ||(t - t_prior) x ray||^2 / sigma_lat^2                 (weak lateral prior)
                 + ||log(R_prior^T R)||^2 / sigma_rot^2                     (weak rotation prior, keeps IPPE branch)
* Causal/realtime: prior = constant-velocity prediction from past frames that were multi-face.
* Offline: prior = SE(3) interpolation between the nearest multi-face frames before and after.
The corners still dominate the in-image directions; the prior mostly fixes the poorly observed depth.
The result is labelled (pose_estimator = SINGLE_MARKER_MAP_DEPTH_PRIOR, depth_prior_shift_mm) and never
replaces a frame without a measurement.
"""
from __future__ import annotations

import math
from typing import Any, Dict, Optional, Tuple

import cv2
import numpy as np

ESTIMATOR_LABEL = "SINGLE_MARKER_MAP_DEPTH_PRIOR"


def _rt(T: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    rv, _ = cv2.Rodrigues(np.ascontiguousarray(T[:3, :3]))
    return rv.ravel(), T[:3, 3].astype(np.float64).copy()


def _T(rv: np.ndarray, tv: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(np.asarray(rv, dtype=np.float64).reshape(3, 1))[0]
    T[:3, 3] = np.asarray(tv, dtype=np.float64).ravel()
    return T


def interpolate_se3(T0: np.ndarray, t0: float, T1: np.ndarray, t1: float, t: float) -> np.ndarray:
    a = 0.0 if t1 <= t0 else float(np.clip((t - t0) / (t1 - t0), 0.0, 1.0))
    R0, R1 = T0[:3, :3], T1[:3, :3]
    dR = R0.T @ R1
    w, _ = cv2.Rodrigues(dR)
    Ra = R0 @ cv2.Rodrigues(w * a)[0]
    out = np.eye(4)
    out[:3, :3] = Ra
    out[:3, 3] = (1 - a) * T0[:3, 3] + a * T1[:3, 3]
    return out


def map_refine_with_prior(
    T_init: np.ndarray,
    obj: np.ndarray,
    img: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
    T_prior: np.ndarray,
    sigma_px: float = 1.0,
    sigma_depth_mm: float = 3.0,
    sigma_lat_mm: float = 10.0,
    sigma_rot_deg: float = 12.0,
    max_reproj_px: float = 5.5,
) -> Optional[Dict[str, Any]]:
    """Return {'T', 'reproj_px', 'depth_shift_mm', 'sigma_z_post_mm'} or None if the fused pose is not acceptable."""
    from scipy.optimize import least_squares

    obj = np.asarray(obj, dtype=np.float64).reshape(-1, 3)
    img = np.asarray(img, dtype=np.float64).reshape(-1, 2)
    rv0, tv0 = _rt(T_init)
    tp = T_prior[:3, 3].astype(np.float64)
    ray = tp / max(np.linalg.norm(tp), 1e-9)
    Rp = T_prior[:3, :3]
    srot = math.radians(sigma_rot_deg)

    def fun(x: np.ndarray) -> np.ndarray:
        rv, tv = x[:3], x[3:]
        p, _ = cv2.projectPoints(obj.reshape(-1, 1, 3), rv, tv, K, dist)
        r_img = ((p.reshape(-1, 2) - img) / sigma_px).ravel()
        d = tv - tp
        along = float(np.dot(d, ray))
        lat = d - along * ray
        R = cv2.Rodrigues(rv.reshape(3, 1))[0]
        w, _ = cv2.Rodrigues(Rp.T @ R)
        return np.r_[r_img, along / sigma_depth_mm, lat / sigma_lat_mm, w.ravel() / srot]

    sol = least_squares(fun, np.r_[rv0, tv0], method="lm", max_nfev=200)
    if not sol.success or not np.isfinite(sol.x).all():
        return None
    T = _T(sol.x[:3], sol.x[3:])
    p, _ = cv2.projectPoints(obj.reshape(-1, 1, 3), sol.x[:3], sol.x[3:], K, dist)
    rep = float(np.mean(np.linalg.norm(p.reshape(-1, 2) - img, axis=1)))
    if not math.isfinite(rep) or rep > max_reproj_px or T[2, 3] <= 40.0:
        return None
    # Posterior depth sigma from the Gauss-Newton normal matrix (6x6), projected on the line of sight.
    try:
        J = sol.jac
        cov = np.linalg.inv(J.T @ J + 1e-12 * np.eye(6))
        sz = float(math.sqrt(max(ray @ cov[3:, 3:] @ ray, 0.0)))
    except np.linalg.LinAlgError:
        sz = math.nan
    return {
        "T": T,
        "reproj_px": rep,
        "depth_shift_mm": float(np.dot(T[:3, 3] - T_init[:3, 3], ray)),
        "sigma_z_post_mm": sz,
    }
