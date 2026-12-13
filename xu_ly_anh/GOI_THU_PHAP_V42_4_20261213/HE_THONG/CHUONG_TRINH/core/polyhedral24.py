"""Self-contained 24-Face ArUco Pose Solver, Pattern Validator & Marker-Centric SE(3) Math.

Copied/audited mathematical formulation from MVI_3367 24-face solver without importing legacy
E:/datn runners at runtime. Explicitly separates:
  - DIRECT_MULTI_MARKER
  - DIRECT_SINGLE_MARKER
  - OPTICAL_FLOW_PNP
  - INTERPOLATED_POSE
  - SINGLE_MARKER_AMBIGUOUS
  - TRACKING_LOST
"""
from __future__ import annotations

import hashlib
import itertools
import json
import math
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np


def rt_to_T(rvec: np.ndarray, tvec: np.ndarray) -> np.ndarray:
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64).reshape(3, 1))
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(tvec, dtype=np.float64).reshape(3)
    return T


def T_to_rt(T: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    rvec, _ = cv2.Rodrigues(np.asarray(T[:3, :3], dtype=np.float64))
    tvec = np.asarray(T[:3, 3], dtype=np.float64).reshape(3, 1)
    return rvec, tvec


def project_to_so3(R: np.ndarray) -> np.ndarray:
    U, _, Vt = np.linalg.svd(np.asarray(R, dtype=np.float64))
    R_out = U @ Vt
    if np.linalg.det(R_out) < 0.0:
        U[:, -1] *= -1.0
        R_out = U @ Vt
    return R_out


def check_se3(T: np.ndarray, tol: float = 1e-6) -> Dict[str, Any]:
    R = np.asarray(T[:3, :3], dtype=np.float64)
    ortho = float(np.max(np.abs(R.T @ R - np.eye(3))))
    det = float(np.linalg.det(R))
    bot = float(np.max(np.abs(T[3, :] - np.array([0.0, 0.0, 0.0, 1.0]))))
    return {"valid": bool(ortho < tol and abs(det - 1.0) < tol and bot < tol), "ortho_err": ortho, "det": det}


def geodesic_angle_deg(R1: np.ndarray, R2: np.ndarray) -> float:
    tr = float(np.trace(np.asarray(R1, dtype=np.float64).T @ np.asarray(R2, dtype=np.float64)))
    return float(math.degrees(math.acos(max(-1.0, min(1.0, 0.5 * (tr - 1.0))))))


def rotation_matrix_to_quaternion(R: np.ndarray) -> np.ndarray:
    """Convert 3x3 SO(3) matrix to unit quaternion [qx, qy, qz, qw] (analytic Shepperd's method)."""
    Rm = project_to_so3(R)
    tr = float(np.trace(Rm))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * s
        qx = (Rm[2, 1] - Rm[1, 2]) / s
        qy = (Rm[0, 2] - Rm[2, 0]) / s
        qz = (Rm[1, 0] - Rm[0, 1]) / s
    elif Rm[0, 0] > Rm[1, 1] and Rm[0, 0] > Rm[2, 2]:
        s = math.sqrt(max(1e-12, 1.0 + Rm[0, 0] - Rm[1, 1] - Rm[2, 2])) * 2.0
        qw = (Rm[2, 1] - Rm[1, 2]) / s
        qx = 0.25 * s
        qy = (Rm[0, 1] + Rm[1, 0]) / s
        qz = (Rm[0, 2] + Rm[2, 0]) / s
    elif Rm[1, 1] > Rm[2, 2]:
        s = math.sqrt(max(1e-12, 1.0 + Rm[1, 1] - Rm[0, 0] - Rm[2, 2])) * 2.0
        qw = (Rm[0, 2] - Rm[2, 0]) / s
        qx = (Rm[0, 1] + Rm[1, 0]) / s
        qy = 0.25 * s
        qz = (Rm[1, 2] + Rm[2, 1]) / s
    else:
        s = math.sqrt(max(1e-12, 1.0 + Rm[2, 2] - Rm[0, 0] - Rm[1, 1])) * 2.0
        qw = (Rm[1, 0] - Rm[0, 1]) / s
        qx = (Rm[0, 2] + Rm[2, 0]) / s
        qy = (Rm[1, 2] + Rm[2, 1]) / s
        qz = 0.25 * s
    q = np.array([qx, qy, qz, qw], dtype=np.float64)
    nrm = float(np.linalg.norm(q))
    return q / nrm if nrm > 1e-12 else np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)


def quaternion_to_matrix(q: np.ndarray) -> np.ndarray:
    qn = np.asarray(q, dtype=np.float64)
    qn = qn / max(float(np.linalg.norm(qn)), 1e-12)
    qx, qy, qz, qw = [float(x) for x in qn]
    R = np.array([
        [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
        [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
        [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
    ], dtype=np.float64)
    return project_to_so3(R)


def slerp_quat(q0: np.ndarray, q1: np.ndarray, alpha: float) -> np.ndarray:
    q0 = np.asarray(q0, dtype=np.float64) / max(float(np.linalg.norm(q0)), 1e-12)
    q1 = np.asarray(q1, dtype=np.float64) / max(float(np.linalg.norm(q1)), 1e-12)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    if dot > 0.9995:
        q = (1.0 - alpha) * q0 + alpha * q1
        return q / max(float(np.linalg.norm(q)), 1e-12)
    theta0 = math.acos(min(1.0, max(-1.0, dot)))
    sin0 = math.sin(theta0)
    theta = theta0 * float(alpha)
    s0 = math.cos(theta) - dot * math.sin(theta) / sin0
    s1 = math.sin(theta) / sin0
    q = s0 * q0 + s1 * q1
    return q / max(float(np.linalg.norm(q)), 1e-12)


def rot_to_zyx_euler_deg(R: np.ndarray, prev_rpy_deg: Optional[Tuple[float, float, float]] = None) -> Tuple[float, float, float, bool]:
    sp = max(-1.0, min(1.0, -float(R[2, 0])))
    pitch = math.degrees(math.asin(sp))
    cos_p = math.sqrt(max(0.0, 1.0 - sp * sp))
    gimbal = cos_p < 1e-4
    if not gimbal:
        roll = math.degrees(math.atan2(float(R[2, 1]), float(R[2, 2])))
        yaw = math.degrees(math.atan2(float(R[1, 0]), float(R[0, 0])))
        if prev_rpy_deg is not None:
            c1 = (roll, pitch, yaw)
            c2 = (roll + 180.0, 180.0 - pitch, yaw + 180.0)
            if sum(abs(((c2[i] - prev_rpy_deg[i] + 180.0) % 360.0) - 180.0) for i in range(3)) < sum(
                abs(((c1[i] - prev_rpy_deg[i] + 180.0) % 360.0) - 180.0) for i in range(3)
            ):
                roll, pitch, yaw = c2
    else:
        sign_s = 1.0 if sp > 0 else -1.0
        prev_r = prev_rpy_deg[0] if prev_rpy_deg else 0.0
        roll = prev_r
        if sign_s > 0:
            yaw = roll - math.degrees(math.atan2(float(R[0, 1]), float(R[1, 1])))
        else:
            yaw = math.degrees(math.atan2(-float(R[0, 1]), float(R[1, 1]))) - roll
    return float(roll), float(pitch), float(yaw), gimbal


def zyx_euler_deg_to_rot(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    ar, ap, ay = math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg)
    cr, sr = math.cos(ar), math.sin(ar)
    cp, sp = math.cos(ap), math.sin(ap)
    cy, sy = math.cos(ay), math.sin(ay)
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    Rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return Rz @ Ry @ Rx


def unwrap_angle_deg(cur_deg: float, prev_deg: Optional[float]) -> float:
    if prev_deg is None or not math.isfinite(prev_deg):
        return ((cur_deg + 180.0) % 360.0) - 180.0
    return prev_deg + (((cur_deg - prev_deg + 180.0) % 360.0) - 180.0)


def compute_tilt_azimuth_twist(
    R: np.ndarray,
    prev_azim_deg: Optional[float] = None,
    prev_twist_deg: Optional[float] = None,
) -> Dict[str, float]:
    b = R @ np.array([0.0, 0.0, 1.0], dtype=np.float64)
    bz = max(-1.0, min(1.0, float(b[2])))
    tilt_deg = math.degrees(math.acos(bz))
    if math.hypot(float(b[0]), float(b[1])) > 1e-4:
        azim_deg = unwrap_angle_deg(math.degrees(math.atan2(float(b[1]), float(b[0]))), prev_azim_deg)
    else:
        azim_deg = prev_azim_deg if (prev_azim_deg is not None and math.isfinite(prev_azim_deg)) else 0.0

    if bz > 1.0 - 1e-9:
        R_swing = np.eye(3, dtype=np.float64)
    elif bz < -1.0 + 1e-9:
        R_swing = np.diag([1.0, -1.0, -1.0])
    else:
        vx, vy = -float(b[1]), float(b[0])
        Km = np.array([[0.0, 0.0, vy], [0.0, 0.0, -vx], [-vy, vx, 0.0]], dtype=np.float64)
        R_swing = np.eye(3, dtype=np.float64) + Km + (Km @ Km) * (1.0 / (1.0 + bz))
    R_twist = R_swing.T @ R
    twist_raw = math.degrees(math.atan2(float(R_twist[1, 0]), float(R_twist[0, 0])))
    twist_deg = unwrap_angle_deg(twist_raw, prev_twist_deg)
    return {"Tilt_deg": float(tilt_deg), "Azimuth_deg": float(azim_deg), "Axial_Twist_deg": float(twist_deg)}


class PatternValidator:
    def __init__(self, allowed_ids: set[int]) -> None:
        self.allowed_ids = set(allowed_ids)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.templates = np.stack([
            cv2.aruco.generateImageMarker(dictionary, i, 96)[16:80, 16:80].reshape(4, 16, 4, 16).mean(axis=(1, 3)) > 127
            for i in range(50)
        ])
        self.templates_rot = np.stack([np.rot90(self.templates, k, axes=(1, 2)) for k in range(4)], axis=0).reshape(4, 50, 16)

    def assess(self, gray: np.ndarray, corners: np.ndarray, marker_id: int) -> Dict[str, Any]:
        p = np.asarray(corners, dtype=np.float32).reshape(4, 2)
        h, w = gray.shape[:2]
        edges = np.linalg.norm(np.roll(p, -1, axis=0) - p, axis=1)
        area = float(cv2.contourArea(p, oriented=True))
        convex = bool(cv2.isContourConvex(p))
        in_bounds = bool((p[:, 0] >= 0).all() and (p[:, 0] <= w - 1).all() and (p[:, 1] >= 0).all() and (p[:, 1] <= h - 1).all())
        if (not np.isfinite(p).all()) or (not convex) or area < 16.0 or float(np.min(edges)) < 3.0 or (not in_bounds):
            return {"valid": False, "reason": "INVALID_QUAD", "bit_errors": 16, "border_black_fraction": 0.0, "contrast": 0.0}

        H = cv2.getPerspectiveTransform(p, np.float32([[0, 0], [95, 0], [95, 95], [0, 95]]))
        patch = cv2.warpPerspective(gray, H, (96, 96))
        thr, _ = cv2.threshold(patch, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        # Vectorized median over inner 8x8 block of each 16x16 cell (identical region to [4:12, 4:12])
        blocks = patch.reshape(6, 16, 6, 16)[:, 4:12, :, 4:12].transpose(0, 2, 1, 3).reshape(6, 6, 64)
        cells = np.median(blocks, axis=2)
        bits_flat = (cells[1:5, 1:5] > thr).reshape(1, 1, 16)
        distances = np.sum(self.templates_rot != bits_flat, axis=2)
        best = int(distances.min())
        matches = np.argwhere(distances == best)
        border = np.r_[cells[0], cells[-1], cells[1:-1, 0], cells[1:-1, -1]]
        own = int(distances[0, int(marker_id)]) if 0 <= marker_id < 50 else 16
        border_frac = float(np.mean(border <= thr))
        cdf = np.bincount(patch.ravel(), minlength=256).cumsum()
        n_pix = patch.size
        q10 = float(np.searchsorted(cdf, 0.10 * n_pix, side="right"))
        q90 = float(np.searchsorted(cdf, 0.90 * n_pix, side="right"))
        contrast = float(q90 - q10)
        conflict = bool(best <= 1 and len(matches) == 1 and int(matches[0, 1]) != marker_id and own >= 3)
        ok = (marker_id in self.allowed_ids) and (not conflict) and (own <= 2) and (border_frac >= 0.70) and (contrast >= 18.0)
        return {
            "valid": ok,
            "reason": "ACCEPTED" if ok else "PATTERN_OR_ID_REJECT",
            "bit_errors": own,
            "best_bit_errors": best,
            "border_black_fraction": round(border_frac, 4),
            "contrast": round(contrast, 2),
        }


def detect_multiscale_24face(
    gray: np.ndarray,
    det_subpix: cv2.aruco.ArucoDetector,
    clahe: cv2.CLAHE,
    valid_ids: set[int],
    det_soft: Optional[cv2.aruco.ArucoDetector] = None,
    prior_roi: Optional[Tuple[int, int, int, int]] = None,
) -> Tuple[Dict[int, np.ndarray], Dict[int, int], Dict[int, str], Dict[str, Any]]:
    """Detect 24-face markers across 1.0x native + 1.6x CLAHE ROI upscale using exact pixel-center inverse map."""
    out: Dict[int, np.ndarray] = {}
    id_counts: Dict[int, int] = {}
    src_map: Dict[int, str] = {}
    out_of_scope_ids: List[int] = []
    clahe_counts: Dict[int, int] = {}

    cs0, ids0, rej0 = det_subpix.detectMarkers(gray)
    if ids0 is not None:
        for c, m_arr in zip(cs0, ids0.ravel()):
            mid = int(m_arr)
            if mid in valid_ids:
                id_counts[mid] = id_counts.get(mid, 0) + 1
                out[mid] = np.asarray(c, dtype=np.float64).reshape(4, 2)
                src_map[mid] = "NATIVE_1X"
            else:
                out_of_scope_ids.append(mid)

    h, w = gray.shape[:2]
    if len(out) >= 1:
        pts_all = np.vstack(list(out.values()))
        x0 = max(0, int(np.min(pts_all[:, 0])) - 150)
        x1 = min(w, int(np.max(pts_all[:, 0])) + 150)
        y0 = max(0, int(np.min(pts_all[:, 1])) - 150)
        y1 = min(h, int(np.max(pts_all[:, 1])) + 150)
    else:
        x0, y0, x1, y1 = 0, 0, w, int(h * 0.88)

    crop = clahe.apply(gray[y0:y1, x0:x1])
    ch, cw = crop.shape[:2]
    rej1 = None
    if ch >= 32 and cw >= 32:
        sc = 1.6
        roi_up = cv2.resize(crop, None, fx=sc, fy=sc, interpolation=cv2.INTER_CUBIC)
        rh, rw = roi_up.shape[:2]
        cs1, ids1, rej1 = det_subpix.detectMarkers(roi_up)
        if ids1 is not None:
            sx = float(cw) / float(rw)
            sy = float(ch) / float(rh)
            for c, m_arr in zip(cs1, ids1.ravel()):
                mid = int(m_arr)
                if mid in valid_ids:
                    clahe_counts[mid] = clahe_counts.get(mid, 0) + 1
                    if mid not in out:
                        pts = np.asarray(c, dtype=np.float64).reshape(4, 2)
                        pts[:, 0] = (pts[:, 0] + 0.5) * sx - 0.5 + float(x0)
                        pts[:, 1] = (pts[:, 1] + 0.5) * sy - 0.5 + float(y0)
                        # Subpixel refine directly on native gray pixels
                        pts32 = pts.astype(np.float32).reshape(-1, 1, 2)
                        if np.all(pts[:, 0] >= 5) and np.all(pts[:, 0] <= w - 6) and np.all(pts[:, 1] >= 5) and np.all(pts[:, 1] <= h - 6):
                            cv2.cornerSubPix(
                                gray, pts32, (4, 4), (-1, -1),
                                (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.03),
                            )
                            pts = pts32.reshape(4, 2).astype(np.float64)
                        out[mid] = pts
                        id_counts[mid] = max(id_counts.get(mid, 0), 1)
                        src_map[mid] = "CLAHE_ROI_1.6X"
                else:
                    out_of_scope_ids.append(mid)

    # Secondary gentle sharpened ROI pass strictly when base+CLAHE finds zero valid markers
    rej2 = None
    if len(out) == 0 and det_soft is not None:
        if prior_roi is not None:
            sx0, sy0, sx1, sy1 = prior_roi
        else:
            sx0, sy0, sx1, sy1 = int(w * 0.22), int(h * 0.02), int(w * 0.78), int(h * 0.76)
        sx0, sy0 = max(0, sx0), max(0, sy0)
        sx1, sy1 = min(w, sx1), min(h, sy1)
        sc_h, sc_w = sy1 - sy0, sx1 - sx0
        if sc_h >= 48 and sc_w >= 48:
            c_roi = clahe.apply(gray[sy0:sy1, sx0:sx1])
            g_blur = cv2.GaussianBlur(c_roi, (0, 0), 1.3)
            sharp = cv2.addWeighted(c_roi, 1.85, g_blur, -0.85, 0.0)
            up_s = cv2.resize(sharp, None, fx=1.6, fy=1.6, interpolation=cv2.INTER_CUBIC)
            urh, urw = up_s.shape[:2]
            cs2, ids2, rej2 = det_soft.detectMarkers(up_s)
            if ids2 is not None:
                ssx = float(sc_w) / float(urw)
                ssy = float(sc_h) / float(urh)
                for c2, m2_arr in zip(cs2, ids2.ravel()):
                    mid = int(m2_arr)
                    if mid in valid_ids:
                        clahe_counts[mid] = clahe_counts.get(mid, 0) + 1
                        if mid not in out:
                            pts = np.asarray(c2, dtype=np.float64).reshape(4, 2)
                            pts[:, 0] = (pts[:, 0] + 0.5) * ssx - 0.5 + float(sx0)
                            pts[:, 1] = (pts[:, 1] + 0.5) * ssy - 0.5 + float(sy0)
                            pts32 = pts.astype(np.float32).reshape(-1, 1, 2)
                            if np.all(pts[:, 0] >= 5) and np.all(pts[:, 0] <= w - 6) and np.all(pts[:, 1] >= 5) and np.all(pts[:, 1] <= h - 6):
                                cv2.cornerSubPix(
                                    gray, pts32, (4, 4), (-1, -1),
                                    (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.03),
                                )
                                pts = pts32.reshape(4, 2).astype(np.float64)
                            out[mid] = pts
                            id_counts[mid] = max(id_counts.get(mid, 0), 1)
                            src_map[mid] = "SOFT_ROI_1.6X"
                    else:
                        out_of_scope_ids.append(mid)

    dup_ids = sorted({m for m, c in id_counts.items() if c > 1} | {m for m, c in clahe_counts.items() if c > 1})
    for m in dup_ids:
        id_counts[m] = max(id_counts.get(m, 0), clahe_counts.get(m, 0))
    diag = {
        "detector_rejected_candidates": int(len(rej0 or []) + len(rej1 or []) + len(rej2 or [])),
        "out_of_scope_ids": sorted(set(out_of_scope_ids)),
        "out_of_scope_count": int(len(out_of_scope_ids)),
        "duplicate_ids": dup_ids,
    }
    return out, id_counts, src_map, diag


def detect_24face_profiled(
    gray: np.ndarray,
    det_subpix: cv2.aruco.ArucoDetector,
    clahe: cv2.CLAHE,
    pattern_val: PatternValidator,
    valid_ids: set[int],
    det_soft: Optional[cv2.aruco.ArucoDetector] = None,
    prior_roi: Optional[Tuple[int, int, int, int]] = None,
    detector_mode: str = "baseline",
    frame_id: int = 0,
    full_recheck_interval: int = 15,
    low_latency: bool = False,
    lost_streak: int = 0,
    min_marker_perimeter_px: Optional[float] = None,
) -> Tuple[Dict[int, np.ndarray], Dict[int, int], Dict[int, str], Dict[str, Any]]:
    """Profiled 24-face detection: baseline, c1_dynamic_roi, c2_roi_gated, and sharpness_roi.

    Returns (validated_det2d, id_counts, clean_src_map, diag_with_substage_timings).
    Preserves full PatternValidator checks and exact native 1920x1080 pixel coordinates.

    ``min_marker_perimeter_px`` (native pixels) bounds the candidate size in the upscaled
    CLAHE/sharpened passes. OpenCV's ``minMarkerPerimeterRate`` is relative to the *pass*
    image, so on a small upscaled ROI the legacy rate admitted ~10 px quads and the
    sharpened pass decoded 1,200-2,600 noise candidates per frame (~100-300 ms). The
    smallest real marker in the 24-face videos is ~120 px perimeter; 60 px keeps a 2x
    margin. ``None`` keeps the legacy behaviour (replay of old runs).
    """
    h, w = gray.shape[:2]
    raw_out: Dict[int, np.ndarray] = {}
    valid_out: Dict[int, np.ndarray] = {}
    valid_metrics: Dict[int, Dict[str, Any]] = {}
    min_border_fast = 1.0
    id_counts: Dict[int, int] = {}
    clahe_counts: Dict[int, int] = {}
    src_map: Dict[int, str] = {}
    out_of_scope_ids: List[int] = []
    min_contrast_fast = 999.0

    t_native_full_ms = 0.0
    t_dynamic_roi_ms = 0.0
    t_roi_crop_ms = 0.0
    t_clahe_ms = 0.0
    t_upscale_ms = 0.0
    t_clahe_detect_ms = 0.0
    t_soft_ms = 0.0
    t_pat_ms = 0.0

    act_native_full = 0
    act_dynamic_roi = 0
    act_clahe = 0
    act_upscale = 0
    act_soft = 0
    rej_total = 0

    roi_modes = ("c1_dynamic_roi", "c2_roi_gated", "sharpness_roi")
    gated_modes = ("c2_roi_gated", "sharpness_roi")

    def _validate_and_insert(c_pts: np.ndarray, mid: int, src_label: str, is_first_pass: bool) -> bool:
        nonlocal t_pat_ms, min_contrast_fast, min_border_fast
        tp0 = time.perf_counter()
        pv = pattern_val.assess(gray, c_pts, mid)
        t_pat_ms += (time.perf_counter() - tp0) * 1000.0
        if pv["valid"]:
            valid_out[mid] = c_pts
            valid_metrics[mid] = pv
            src_map[mid] = src_label
            if is_first_pass:
                min_contrast_fast = min(min_contrast_fast, float(pv.get("contrast", 0.0)))
                min_border_fast = min(min_border_fast, float(pv.get("border_black_fraction", 0.0)))
            return True
        return False

    def _run_upscaled_roi_pass(
        roi_img: np.ndarray,
        x0: int,
        y0: int,
        scale_factor: float,
        det_engine: cv2.aruco.ArucoDetector,
        src_label: str,
    ) -> Tuple[int, float]:
        nonlocal rej_total
        rh_src, rw_src = roi_img.shape[:2]
        roi_up = cv2.resize(roi_img, None, fx=scale_factor, fy=scale_factor, interpolation=cv2.INTER_CUBIC)
        urh, urw = roi_up.shape[:2]
        saved_rate = None
        if min_marker_perimeter_px is not None and float(min_marker_perimeter_px) > 0:
            p_cur = det_engine.getDetectorParameters()
            rate = float(min_marker_perimeter_px) * float(scale_factor) / float(max(urh, urw))
            if rate > float(p_cur.minMarkerPerimeterRate):
                saved_rate = float(p_cur.minMarkerPerimeterRate)
                p_cur.minMarkerPerimeterRate = rate
                det_engine.setDetectorParameters(p_cur)
        td0 = time.perf_counter()
        try:
            cs_u, ids_u, rej_u = det_engine.detectMarkers(roi_up)
        finally:
            if saved_rate is not None:
                p_back = det_engine.getDetectorParameters()
                p_back.minMarkerPerimeterRate = saved_rate
                det_engine.setDetectorParameters(p_back)
        det_ms = (time.perf_counter() - td0) * 1000.0
        rej_total += len(rej_u or [])
        hits = 0
        pass_counts: Dict[int, int] = {}
        if ids_u is not None:
            sx = float(rw_src) / float(urw)
            sy = float(rh_src) / float(urh)
            for c_u, m_arr in zip(cs_u, ids_u.ravel()):
                mid = int(m_arr)
                if mid in valid_ids:
                    pass_counts[mid] = pass_counts.get(mid, 0) + 1
                    clahe_counts[mid] = max(clahe_counts.get(mid, 0), pass_counts[mid])
                    if mid not in valid_out:
                        pts = np.asarray(c_u, dtype=np.float64).reshape(4, 2)
                        pts[:, 0] = (pts[:, 0] + 0.5) * sx - 0.5 + float(x0)
                        pts[:, 1] = (pts[:, 1] + 0.5) * sy - 0.5 + float(y0)
                        pts32 = pts.astype(np.float32).reshape(-1, 1, 2)
                        if np.all(pts[:, 0] >= 5) and np.all(pts[:, 0] <= w - 6) and np.all(pts[:, 1] >= 5) and np.all(pts[:, 1] <= h - 6):
                            cv2.cornerSubPix(
                                gray, pts32, (4, 4), (-1, -1),
                                (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.03),
                            )
                            pts = pts32.reshape(4, 2).astype(np.float64)
                        id_counts[mid] = max(id_counts.get(mid, 0), 1)
                        if _validate_and_insert(pts, mid, src_label, False):
                            hits += 1
                else:
                    out_of_scope_ids.append(mid)
        return hits, det_ms

    # Branch 1: Fast native-1x pass (either full frame or dynamic ROI first)
    recheck_n = max(full_recheck_interval, 30) if low_latency else full_recheck_interval
    use_dyn = (
        detector_mode in roi_modes
        and prior_roi is not None
        and (frame_id % recheck_n != 0)
    )
    if use_dyn:
        act_dynamic_roi = 1
        tr0 = time.perf_counter()
        rx0, ry0, rx1, ry1 = prior_roi
        rx0, ry0 = max(0, rx0), max(0, ry0)
        rx1, ry1 = min(w, rx1), min(h, ry1)
        roi_g = gray[ry0:ry1, rx0:rx1]
        t_roi_crop_ms += (time.perf_counter() - tr0) * 1000.0

        td0 = time.perf_counter()
        cs_d, ids_d, rej_d = det_subpix.detectMarkers(roi_g)
        t_dynamic_roi_ms += (time.perf_counter() - td0) * 1000.0
        rej_total += len(rej_d or [])
        if ids_d is not None:
            for c, m_arr in zip(cs_d, ids_d.ravel()):
                mid = int(m_arr)
                if mid in valid_ids:
                    id_counts[mid] = id_counts.get(mid, 0) + 1
                    pts = np.asarray(c, dtype=np.float64).reshape(4, 2)
                    pts[:, 0] += float(rx0)
                    pts[:, 1] += float(ry0)
                    raw_out[mid] = pts
                    _validate_and_insert(pts, mid, "DYNAMIC_ROI_1X", True)
                else:
                    out_of_scope_ids.append(mid)

    # Full-frame native pass if baseline, cold/periodic check, or dynamic ROI yielded 0 valid IDs
    if (not use_dyn) or (len(valid_out) == 0):
        act_native_full = 1
        tf0 = time.perf_counter()
        cs0, ids0, rej0 = det_subpix.detectMarkers(gray)
        t_native_full_ms += (time.perf_counter() - tf0) * 1000.0
        rej_total += len(rej0 or [])
        if ids0 is not None:
            for c, m_arr in zip(cs0, ids0.ravel()):
                mid = int(m_arr)
                if mid in valid_ids:
                    if mid not in raw_out:
                        id_counts[mid] = id_counts.get(mid, 0) + 1
                        pts = np.asarray(c, dtype=np.float64).reshape(4, 2)
                        raw_out[mid] = pts
                        _validate_and_insert(pts, mid, "NATIVE_1X", True)
                else:
                    out_of_scope_ids.append(mid)

    # Quality Gate for ROI-gated modes: skip CLAHE+upscale when fast branch already has sufficient clean markers
    run_clahe = True
    if detector_mode in gated_modes:
        if len(valid_out) >= 3 and min_contrast_fast >= 35.0:
            run_clahe = False

    # Branch 2: CLAHE + Upscale ROI
    if run_clahe:
        tc_r0 = time.perf_counter()
        if len(valid_out) >= 1:
            pts_all = np.vstack(list(valid_out.values()))
            pad = 120 if detector_mode in roi_modes else 150
            x0 = max(0, int(np.min(pts_all[:, 0])) - pad)
            x1 = min(w, int(np.max(pts_all[:, 0])) + pad)
            y0 = max(0, int(np.min(pts_all[:, 1])) - pad)
            y1 = min(h, int(np.max(pts_all[:, 1])) + pad)
        elif prior_roi is not None and detector_mode in roi_modes:
            x0, y0, x1, y1 = max(0, prior_roi[0]), max(0, prior_roi[1]), min(w, prior_roi[2]), min(h, prior_roi[3])
        elif low_latency:
            x0, y0, x1, y1 = int(w * 0.14), int(h * 0.02), int(w * 0.86), int(h * 0.86)
        else:
            x0, y0, x1, y1 = 0, 0, w, int(h * 0.88)
        roi_slice = gray[y0:y1, x0:x1]
        t_roi_crop_ms += (time.perf_counter() - tc_r0) * 1000.0

        ch, cw = roi_slice.shape[:2]
        if ch >= 32 and cw >= 32:
            act_clahe = 1
            tcl0 = time.perf_counter()
            crop = clahe.apply(roi_slice)
            t_clahe_ms += (time.perf_counter() - tcl0) * 1000.0

            act_upscale = 1
            tup0 = time.perf_counter()
            clahe_scale = 1.5 if (low_latency and len(valid_out) == 0 and prior_roi is None) else 1.6
            clahe_lbl = "CLAHE_ROI_1.5X" if clahe_scale != 1.6 else "CLAHE_ROI_1.6X"
            _, det_ms = _run_upscaled_roi_pass(crop, x0, y0, clahe_scale, det_subpix, clahe_lbl)
            t_clahe_detect_ms += det_ms
            t_upscale_ms += max(0.0, (time.perf_counter() - tup0) * 1000.0 - det_ms)

    # Branch 3: Sharpened fallback (always search tight ROI around 1 marker; bound only wide blind lost search in low_latency)
    if low_latency:
        need_sharp = (
            (len(valid_out) == 0 and ((prior_roi is not None and lost_streak <= 2) or (frame_id % 3 == 0)))
            or (detector_mode == "sharpness_roi" and len(valid_out) == 1)
        )
    else:
        need_sharp = (len(valid_out) == 0) or (detector_mode == "sharpness_roi" and len(valid_out) < 2 and (len(valid_out) == 1 or prior_roi is not None))
    if need_sharp and det_soft is not None:
        act_soft = 1
        ts0 = time.perf_counter()
        if len(valid_out) >= 1:
            pts_all = np.vstack(list(valid_out.values()))
            sx0 = max(0, int(np.min(pts_all[:, 0])) - 150)
            sy0 = max(0, int(np.min(pts_all[:, 1])) - 150)
            sx1 = min(w, int(np.max(pts_all[:, 0])) + 150)
            sy1 = min(h, int(np.max(pts_all[:, 1])) + 150)
        elif prior_roi is not None:
            sx0, sy0, sx1, sy1 = prior_roi
        else:
            sx0, sy0, sx1, sy1 = int(w * 0.22), int(h * 0.02), int(w * 0.78), int(h * 0.76)
        sx0, sy0 = max(0, sx0), max(0, sy0)
        sx1, sy1 = min(w, sx1), min(h, sy1)
        sc_h, sc_w = sy1 - sy0, sx1 - sx0
        if sc_h >= 48 and sc_w >= 48:
            c_roi = clahe.apply(gray[sy0:sy1, sx0:sx1])
            if detector_mode == "sharpness_roi":
                g_blur = cv2.GaussianBlur(c_roi, (0, 0), 1.1)
                sharp = cv2.addWeighted(c_roi, 1.75, g_blur, -0.75, 0.0)
                sf_scale = 1.0 if (low_latency and len(valid_out) == 0 and prior_roi is None) else (1.5 if low_latency else 1.8)
                _run_upscaled_roi_pass(sharp, sx0, sy0, sf_scale, det_soft, f"SHARP_ROI_{sf_scale:.1f}X")
            else:
                g_blur = cv2.GaussianBlur(c_roi, (0, 0), 1.3)
                sharp = cv2.addWeighted(c_roi, 1.85, g_blur, -0.85, 0.0)
                _run_upscaled_roi_pass(sharp, sx0, sy0, 1.6, det_soft, "SOFT_ROI_1.6X")
        t_soft_ms += (time.perf_counter() - ts0) * 1000.0

    dup_ids = sorted({m for m, c in id_counts.items() if c > 1} | {m for m, c in clahe_counts.items() if c > 1})
    for m in dup_ids:
        id_counts[m] = max(id_counts.get(m, 0), clahe_counts.get(m, 0))

    diag = {
        "detector_rejected_candidates": int(rej_total),
        "out_of_scope_ids": sorted(set(out_of_scope_ids)),
        "out_of_scope_count": int(len(out_of_scope_ids)),
        "duplicate_ids": dup_ids,
        "timings_ms": {
            "native_full_ms": round(t_native_full_ms, 4),
            "dynamic_roi_ms": round(t_dynamic_roi_ms, 4),
            "roi_crop_ms": round(t_roi_crop_ms, 4),
            "clahe_ms": round(t_clahe_ms, 4),
            "upscale_ms": round(t_upscale_ms, 4),
            "clahe_detect_ms": round(t_clahe_detect_ms, 4),
            "soft_fallback_ms": round(t_soft_ms, 4),
            "pattern_val_ms": round(t_pat_ms, 4),
        },
        "activations": {
            "native_full": act_native_full,
            "dynamic_roi": act_dynamic_roi,
            "clahe": act_clahe,
            "upscale": act_upscale,
            "soft_fallback": act_soft,
        },
        "pattern_metrics": valid_metrics,
    }
    return valid_out, id_counts, src_map, diag


def track_pyrlk_fb(
    gray_prev: np.ndarray,
    gray_next: np.ndarray,
    pts_prev: np.ndarray,
    max_fb_px: float = 1.8,
) -> Optional[Tuple[np.ndarray, float]]:
    p0_full = np.asarray(pts_prev, dtype=np.float32).reshape(-1, 1, 2)
    h, w = gray_prev.shape[:2]
    pad = 128
    x0 = max(0, int(np.floor(float(np.min(p0_full[:, 0, 0])))) - pad)
    y0 = max(0, int(np.floor(float(np.min(p0_full[:, 0, 1])))) - pad)
    x1 = min(w, int(np.ceil(float(np.max(p0_full[:, 0, 0])))) + pad)
    y1 = min(h, int(np.ceil(float(np.max(p0_full[:, 0, 1])))) + pad)
    if (x1 - x0) >= 64 and (y1 - y0) >= 64:
        g0 = np.ascontiguousarray(gray_prev[y0:y1, x0:x1])
        g1 = np.ascontiguousarray(gray_next[y0:y1, x0:x1])
        offset = np.array([[[float(x0), float(y0)]]], dtype=np.float32)
        p0 = p0_full - offset
    else:
        g0, g1 = gray_prev, gray_next
        offset = np.zeros((1, 1, 2), dtype=np.float32)
        p0 = p0_full
    kw = dict(winSize=(21, 21), maxLevel=4, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
    p1, st1, _ = cv2.calcOpticalFlowPyrLK(g0, g1, p0, None, **kw)
    if p1 is None or st1 is None or not np.all(st1.ravel() == 1):
        return None
    p0r, st2, _ = cv2.calcOpticalFlowPyrLK(g1, g0, p1, None, **kw)
    if p0r is None or st2 is None or not np.all(st2.ravel() == 1):
        return None
    fb_max = float(np.max(np.linalg.norm(p0.reshape(-1, 2) - p0r.reshape(-1, 2), axis=1)))
    if fb_max > max_fb_px:
        return None
    return (p1 + offset).reshape(-1, 2).astype(np.float64), fb_max


class PolyhedralPoseSolver:
    def __init__(
        self,
        geom_json: Path,
        max_reproj_px: float = 5.5,
        min_depth_mm: float = 40.0,
        min_facing_cos: float = 0.08,
        ambiguity_ratio_no_prior: float = 0.62,
        ambiguity_ratio_with_prior: float = 0.88,
        max_omega_deg_s: float = 520.0,
        min_quat_dot_step: float = 0.85,
        legacy_single_selector: bool = False,
    ) -> None:
        self.geom = json.loads(Path(geom_json).read_text("utf-8"))
        self.max_reproj_px = float(max_reproj_px)
        self.min_depth_mm = float(min_depth_mm)
        self.min_facing_cos = float(min_facing_cos)
        self.ambiguity_ratio_no_prior = float(ambiguity_ratio_no_prior)
        self.ambiguity_ratio_with_prior = float(ambiguity_ratio_with_prior)
        self.max_omega_deg_s = float(max_omega_deg_s)
        self.min_quat_dot_step = float(min_quat_dot_step)
        self.legacy_single_selector = bool(legacy_single_selector)

        self.markers_by_id: Dict[int, Dict[str, Any]] = {}
        self.corners3d_body: Dict[int, np.ndarray] = {}
        self.T_body_from_mface: Dict[int, np.ndarray] = {}
        for m in self.geom["markers"]:
            mid = int(m["id"])
            self.markers_by_id[mid] = m
            if "corners_3d_list_mm" in m:
                c3 = np.asarray(m["corners_3d_list_mm"], dtype=np.float64)
            else:
                c3 = np.asarray([m["corners_3d_mm"][k] for k in ("TL", "TR", "BR", "BL")], dtype=np.float64)
            self.corners3d_body[mid] = c3
            T_bm = np.eye(4, dtype=np.float64)
            T_bm[:3, 0] = np.asarray(m["right_axis"], dtype=np.float64)
            T_bm[:3, 1] = np.asarray(m["up_axis"], dtype=np.float64)
            T_bm[:3, 2] = np.asarray(m["normal"], dtype=np.float64)
            T_bm[:3, 3] = np.asarray(m["center_mm"], dtype=np.float64)
            self.T_body_from_mface[mid] = T_bm
        self.reset()

    def reset(self) -> None:
        self.prev_valid_T: Optional[np.ndarray] = None
        self.prev_valid_q: Optional[np.ndarray] = None
        self.prev_valid_time_s: Optional[float] = None
        self.last_committed_status: Optional[str] = None
        self.consecutive_missed: int = 0

    def _reproj_details(
        self, mids: List[int], detections_2d: Dict[int, np.ndarray], rv: np.ndarray, tv: np.ndarray, K: np.ndarray, dist: np.ndarray
    ) -> Tuple[float, Dict[int, float]]:
        obj = np.vstack([self.corners3d_body[m] for m in mids]).astype(np.float64)
        img = np.vstack([detections_2d[m] for m in mids]).astype(np.float64)
        proj, _ = cv2.projectPoints(obj.reshape(-1, 1, 3), rv, tv, K, dist)
        diff = np.linalg.norm(proj.reshape(-1, 2) - img, axis=1)
        per_id = {m: float(np.mean(diff[4 * i : 4 * i + 4])) for i, m in enumerate(mids)}
        return float(np.mean(diff)), per_id

    def _rejected(
        self,
        status: str,
        vis_ids: List[int],
        reproj_px: float = math.nan,
        reason: str = "",
        dual_info: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        self.consecutive_missed += 1
        out = {
            "ok": False,
            "pose_status": status,
            "visible_ids": vis_ids,
            "visible_count": len(vis_ids),
            "T_camera_marker": None,
            "reprojection_error_px": round(reproj_px, 4) if math.isfinite(reproj_px) else math.nan,
            "per_id_reproj_px": {},
            "pose_confidence": 0.0,
            "reason": reason,
        }
        if dual_info is not None:
            out["dual_hypotheses"] = dual_info
        return out

    def _commit(
        self,
        T_cb: np.ndarray,
        t_s: float,
        status: str,
        vis_ids: List[int],
        reproj_px: float,
        per_id: Dict[int, float],
        conf: float,
        dual_info: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        q_c = rotation_matrix_to_quaternion(T_cb[:3, :3])
        if self.prev_valid_q is not None and float(np.dot(q_c, self.prev_valid_q)) < 0.0:
            q_c = -q_c
        self.prev_valid_T = T_cb.copy()
        self.prev_valid_q = q_c.copy()
        self.prev_valid_time_s = float(t_s)
        self.last_committed_status = str(status)
        self.consecutive_missed = 0
        out = {
            "ok": True,
            "pose_status": status,
            "visible_ids": vis_ids,
            "visible_count": len(vis_ids),
            "T_camera_marker": T_cb,
            "reprojection_error_px": round(float(reproj_px), 4),
            "per_id_reproj_px": {m: round(v, 4) for m, v in per_id.items()},
            "pose_confidence": round(float(conf), 4),
            "reason": "",
        }
        if dual_info is not None:
            out["dual_hypotheses"] = dual_info
        return out

    def evaluate_single_marker_hypotheses(
        self,
        mid: int,
        corners_2d: np.ndarray,
        K: np.ndarray,
        dist: np.ndarray,
        timestamp_s: float,
        prev_T: Optional[np.ndarray] = None,
        prev_time_s: Optional[float] = None,
        next_T: Optional[np.ndarray] = None,
        next_time_s: Optional[float] = None,
        require_prior_when_twin: bool = True,
    ) -> Dict[str, Any]:
        """Evaluate both IPPE square branches mapped to marker body frame and score with SO(3) + PTS motion."""
        m_info = self.markers_by_id[mid]
        pts2 = np.asarray(corners_2d, dtype=np.float64).reshape(4, 2)
        h = 0.5 * float(m_info["marker_size_mm"])
        lobj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)

        # Verify finite, convex, non-collapsed 2D corner order before PnP
        area = float(cv2.contourArea(pts2.astype(np.float32), oriented=True))
        if (not np.isfinite(pts2).all()) or (not cv2.isContourConvex(pts2.astype(np.float32))) or abs(area) < 16.0:
            return {
                "ok": False, "marker_id": mid, "hypotheses": [], "selected_index": None,
                "score_margin": 0.0, "ambiguous": True, "reason": "INVALID_2D_CORNER_ORDER", "best_reproj_px": math.nan,
            }

        ok_g, rvecs, tvecs, _ = cv2.solvePnPGeneric(lobj, pts2, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok_g or not rvecs:
            return {
                "ok": False, "marker_id": mid, "hypotheses": [], "selected_index": None,
                "score_margin": 0.0, "ambiguous": True, "reason": "IPPE_SOLVER_FAILED", "best_reproj_px": math.nan,
            }

        dt_prev = (float(timestamp_s) - float(prev_time_s)) if (prev_T is not None and prev_time_s is not None) else None
        has_prev = bool(prev_T is not None and dt_prev is not None and 1e-4 <= dt_prev <= 0.25)
        dt_next = (float(next_time_s) - float(timestamp_s)) if (next_T is not None and next_time_s is not None) else None
        has_next = bool(next_T is not None and dt_next is not None and 1e-4 <= dt_next <= 0.25)

        T_inv = np.linalg.inv(self.T_body_from_mface[mid])
        q_prev = rotation_matrix_to_quaternion(prev_T[:3, :3]) if has_prev else None
        q_next = rotation_matrix_to_quaternion(next_T[:3, :3]) if has_next else None

        hyps: List[Dict[str, Any]] = []
        for idx_b, (rv, tv) in enumerate(zip(rvecs[:2], tvecs[:2])):
            T_cm = rt_to_T(rv, tv)
            T_cb = T_cm @ T_inv
            rv_b, tv_b = T_to_rt(T_cb)
            err_px, _ = self._reproj_details([mid], {mid: pts2}, rv_b, tv_b, K, dist)
            ccam = (T_cb[:3, :3] @ self.corners3d_body[mid].T).T + T_cb[:3, 3]
            pos_depth = float(min(T_cm[2, 3], np.min(ccam[:, 2]))) > self.min_depth_mm
            n_cam = T_cb[:3, :3] @ np.asarray(m_info["normal"], dtype=np.float64)
            c_cam = T_cm[:3, 3]
            front = float(np.dot(n_cam, -c_cam / max(np.linalg.norm(c_cam), 1e-9))) >= self.min_facing_cos
            phys_ok = bool(pos_depth and front and (err_px <= self.max_reproj_px))

            q_c = rotation_matrix_to_quaternion(T_cb[:3, :3])
            if has_prev and prev_T is not None and dt_prev is not None and q_prev is not None:
                q_dot_p = abs(float(np.dot(q_c, q_prev)))
                rot_p = geodesic_angle_deg(T_cb[:3, :3], prev_T[:3, :3])
                pos_p = float(np.linalg.norm(T_cb[:3, 3] - prev_T[:3, 3]))
                omg_p = rot_p / dt_prev
                kin_prev_ok = (q_dot_p >= self.min_quat_dot_step) and (omg_p <= self.max_omega_deg_s)
            else:
                rot_p = math.nan; pos_p = math.nan; omg_p = math.nan; kin_prev_ok = True

            if has_next and next_T is not None and dt_next is not None and q_next is not None:
                q_dot_n = abs(float(np.dot(q_c, q_next)))
                rot_n = geodesic_angle_deg(T_cb[:3, :3], next_T[:3, :3])
                pos_n = float(np.linalg.norm(T_cb[:3, 3] - next_T[:3, 3]))
                omg_n = rot_n / dt_next
                kin_next_ok = (q_dot_n >= self.min_quat_dot_step) and (omg_n <= self.max_omega_deg_s)
            else:
                rot_n = math.nan; pos_n = math.nan; omg_n = math.nan; kin_next_ok = True

            # Combined kinematic + image consistency score (lower is better; never averages opposite poses)
            score = float(err_px)
            if has_prev:
                score += 0.12 * rot_p + 0.015 * pos_p
            if has_next:
                score += 0.12 * rot_n + 0.015 * pos_n
            kin_ok = bool(kin_prev_ok and kin_next_ok)
            hyps.append({
                "branch_index": idx_b,
                "T_cb": T_cb,
                "reproj_px": round(float(err_px), 4),
                "z_cam_mm": round(float(T_cb[2, 3]), 3),
                "phys_ok": phys_ok,
                "kin_ok": bool(phys_ok and kin_ok),
                "rot_prev_deg": round(float(rot_p), 3) if math.isfinite(rot_p) else math.nan,
                "pos_prev_mm": round(float(pos_p), 3) if math.isfinite(pos_p) else math.nan,
                "omega_prev_deg_s": round(float(omg_p), 2) if math.isfinite(omg_p) else math.nan,
                "rot_next_deg": round(float(rot_n), 3) if math.isfinite(rot_n) else math.nan,
                "pos_next_mm": round(float(pos_n), 3) if math.isfinite(pos_n) else math.nan,
                "omega_next_deg_s": round(float(omg_n), 2) if math.isfinite(omg_n) else math.nan,
                "score": round(float(score), 4),
            })

        errs = sorted(h_item["reproj_px"] for h_item in hyps)
        amb_ratio = errs[0] / max(errs[1], 1e-6) if len(errs) >= 2 else 0.0
        sep_deg = geodesic_angle_deg(hyps[0]["T_cb"][:3, :3], hyps[1]["T_cb"][:3, :3]) if len(hyps) >= 2 else 0.0
        plausible = [h_item for h_item in hyps if h_item["phys_ok"]]
        if not plausible:
            return {
                "ok": False, "marker_id": mid, "hypotheses": hyps, "selected_index": None,
                "amb_ratio": amb_ratio, "sep_deg": sep_deg, "score_margin": 0.0,
                "ambiguous": True, "reason": "IPPE_PHYS_OR_REPROJ_FAIL", "best_reproj_px": errs[0],
            }

        has_any_anchor = has_prev or has_next
        if not has_any_anchor:
            if self.legacy_single_selector:
                if len(plausible) >= 2 and sep_deg > 12.0 and amb_ratio >= self.ambiguity_ratio_no_prior:
                    margin = abs(plausible[1]["score"] - plausible[0]["score"])
                    return {
                        "ok": False, "marker_id": mid, "hypotheses": hyps, "selected_index": None,
                        "amb_ratio": amb_ratio, "sep_deg": sep_deg, "score_margin": round(margin, 4),
                        "ambiguous": True, "reason": "LEGACY_COLD_AMBIGUITY_RATIO", "best_reproj_px": plausible[0]["reproj_px"],
                    }
                plausible_sorted = sorted(plausible, key=lambda c: c["reproj_px"])
                chosen = plausible_sorted[0]
                margin = (plausible_sorted[1]["reproj_px"] - chosen["reproj_px"]) if len(plausible_sorted) >= 2 else 99.0
                return {
                    "ok": True, "marker_id": mid, "hypotheses": hyps, "selected_index": chosen["branch_index"],
                    "amb_ratio": amb_ratio, "sep_deg": sep_deg, "score_margin": round(margin, 4),
                    "ambiguous": False, "reason": "LEGACY_COLD_REPROJ_SELECTED", "best_reproj_px": chosen["reproj_px"],
                    "chosen": chosen,
                }
            # Cold-start: two well-separated plausible IPPE branches with sub-2.5px error cannot be disambiguated by noise alone
            if len(plausible) >= 2 and sep_deg > 12.0 and (require_prior_when_twin or amb_ratio >= self.ambiguity_ratio_no_prior):
                if errs[1] <= 2.5 or amb_ratio >= self.ambiguity_ratio_no_prior:
                    margin = abs(plausible[1]["score"] - plausible[0]["score"])
                    return {
                        "ok": False, "marker_id": mid, "hypotheses": hyps, "selected_index": None,
                        "amb_ratio": amb_ratio, "sep_deg": sep_deg, "score_margin": round(margin, 4),
                        "ambiguous": True, "reason": "IPPE_COLD_DUAL_AMBIGUOUS", "best_reproj_px": plausible[0]["reproj_px"],
                    }
            plausible_sorted = sorted(plausible, key=lambda c: c["score"])
            chosen = plausible_sorted[0]
            margin = (plausible_sorted[1]["score"] - chosen["score"]) if len(plausible_sorted) >= 2 else 99.0
            return {
                "ok": True, "marker_id": mid, "hypotheses": hyps, "selected_index": chosen["branch_index"],
                "amb_ratio": amb_ratio, "sep_deg": sep_deg, "score_margin": round(margin, 4),
                "ambiguous": False, "reason": "IPPE_COLD_DOMINANT_REPROJ", "best_reproj_px": chosen["reproj_px"],
                "chosen": chosen,
            }

        consistent = [h_item for h_item in plausible if h_item["kin_ok"]]
        if not consistent:
            return {
                "ok": False, "marker_id": mid, "hypotheses": hyps, "selected_index": None,
                "amb_ratio": amb_ratio, "sep_deg": sep_deg, "score_margin": 0.0,
                "ambiguous": True, "reason": "IPPE_KIN_DISCONTINUITY", "best_reproj_px": plausible[0]["reproj_px"],
            }

        consistent.sort(key=lambda c: c["score"])
        chosen = consistent[0]
        others = [h_item for h_item in plausible if h_item["branch_index"] != chosen["branch_index"]]
        runner_up = min(others, key=lambda c: c["score"]) if others else None
        margin = (runner_up["score"] - chosen["score"]) if runner_up is not None else math.nan
        if (not self.legacy_single_selector) and len(consistent) >= 2 and sep_deg > 8.0 and math.isfinite(margin) and margin < 1.2 and amb_ratio >= self.ambiguity_ratio_with_prior:
            return {
                "ok": False, "marker_id": mid, "hypotheses": hyps, "selected_index": None,
                "amb_ratio": amb_ratio, "sep_deg": sep_deg, "score_margin": round(margin, 4),
                "ambiguous": True, "reason": "IPPE_TWIN_LOW_MARGIN_AMBIGUOUS", "best_reproj_px": chosen["reproj_px"],
            }

        sel_reason = "IPPE_DUAL_ANCHOR_SO3_SELECTED" if (has_prev and has_next) else ("IPPE_FUTURE_ANCHOR_SO3_SELECTED" if has_next else "IPPE_PAST_PRIOR_SO3_SELECTED")
        return {
            "ok": True, "marker_id": mid, "hypotheses": hyps, "selected_index": chosen["branch_index"],
            "amb_ratio": amb_ratio, "sep_deg": sep_deg, "score_margin": round(margin, 4) if math.isfinite(margin) else math.nan,
            "ambiguous": False, "reason": sel_reason, "best_reproj_px": chosen["reproj_px"],
            "chosen": chosen,
        }

    def estimate_step(
        self,
        detections_2d: Dict[int, np.ndarray],
        K: np.ndarray,
        dist: np.ndarray,
        timestamp_s: float,
        id_instance_counts: Optional[Dict[int, int]] = None,
    ) -> Dict[str, Any]:
        if id_instance_counts:
            dups = [m for m, c in id_instance_counts.items() if m in self.markers_by_id and c > 1]
            if dups:
                return self._rejected("TRACKING_LOST", sorted(dups), reason=f"DUPLICATE_IDS_{dups}")

        vis_ids = sorted([m for m in detections_2d if m in self.markers_by_id])
        if not vis_ids:
            return self._rejected("TRACKING_LOST", [], reason="NO_MARKERS_DETECTED")

        dt_s = max(1e-3, float(timestamp_s - self.prev_valid_time_s)) if self.prev_valid_time_s is not None else None
        has_prior = (self.prev_valid_T is not None and dt_s is not None and dt_s <= 0.25)

        if len(vis_ids) >= 2:
            obj_all = np.vstack([self.corners3d_body[m] for m in vis_ids]).astype(np.float64)
            img_all = np.vstack([detections_2d[m] for m in vis_ids]).astype(np.float64)
            init_rv, init_tv, use_ext = None, None, False
            if has_prior:
                rv0, tv0 = T_to_rt(self.prev_valid_T)
                e0, _ = self._reproj_details(vis_ids, detections_2d, rv0, tv0, K, dist)
                if e0 < 35.0:
                    init_rv, init_tv, use_ext = rv0, tv0, True

            if not use_ext:
                largest_id = max(vis_ids, key=lambda mid: float(cv2.contourArea(detections_2d[mid].astype(np.float32))))
                h = 0.5 * float(self.markers_by_id[largest_id]["marker_size_mm"])
                lobj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)
                ok_g, rvs, tvs, _ = cv2.solvePnPGeneric(lobj, detections_2d[largest_id], K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if ok_g and rvs:
                    T_inv = np.linalg.inv(self.T_body_from_mface[largest_id])
                    best_e = 1e9
                    for rv, tv in zip(rvs, tvs):
                        Tc = rt_to_T(rv, tv) @ T_inv
                        if Tc[2, 3] <= self.min_depth_mm:
                            continue
                        rvc, tvc = T_to_rt(Tc)
                        ec, _ = self._reproj_details(vis_ids, detections_2d, rvc, tvc, K, dist)
                        if ec < best_e:
                            best_e, init_rv, init_tv, use_ext = ec, rvc, tvc, True

            if not use_ext:
                ok_s, rvs, tvs = cv2.solvePnP(obj_all, img_all, K, dist, flags=cv2.SOLVEPNP_EPNP)
                if not ok_s:
                    return self._rejected("TRACKING_LOST", vis_ids, reason="MULTI_EPNP_FAILED")
                init_rv, init_tv = rvs, tvs

            rv_ref, tv_ref = cv2.solvePnPRefineLM(
                obj_all.reshape(-1, 1, 3), img_all.reshape(-1, 1, 2), K, dist, init_rv.copy(), init_tv.copy()
            )
            err_ref, per_id = self._reproj_details(vis_ids, detections_2d, rv_ref, tv_ref, K, dist)
            T_cb = rt_to_T(rv_ref, tv_ref)
            pts_cam = (T_cb[:3, :3] @ obj_all.T).T + T_cb[:3, 3]
            depth_ok = bool(T_cb[2, 3] > self.min_depth_mm and np.all(pts_cam[:, 2] > 15.0))
            if (not depth_ok) or err_ref > self.max_reproj_px:
                return self._rejected("TRACKING_LOST", vis_ids, err_ref, reason="MULTI_REPROJ_OR_DEPTH_REJECT")
            normals = np.array([self.markers_by_id[m]["normal"] for m in vis_ids], dtype=np.float64)
            non_coplanar = bool(np.min(normals @ normals[0]) < 0.95)
            conf = float(np.clip(math.exp(-err_ref / 3.5) * (0.90 + (0.08 if non_coplanar else 0.03)), 0.10, 0.99))
            return self._commit(T_cb, timestamp_s, "DIRECT_MULTI_MARKER", vis_ids, err_ref, per_id, conf)

        # Single-marker dual-IPPE ambiguity check & hypothesis logging
        mid = vis_ids[0]
        prev_T_use = self.prev_valid_T if has_prior else None
        prev_t_use = self.prev_valid_time_s if has_prior else None
        eval_res = self.evaluate_single_marker_hypotheses(
            mid, detections_2d[mid], K, dist, timestamp_s,
            prev_T=prev_T_use, prev_time_s=prev_t_use,
        )
        if not eval_res["ok"]:
            return self._rejected(
                "SINGLE_MARKER_AMBIGUOUS", vis_ids,
                reproj_px=eval_res.get("best_reproj_px", math.nan),
                reason=str(eval_res.get("reason", "IPPE_AMBIGUOUS")),
                dual_info=eval_res,
            )
        chosen = eval_res["chosen"]
        amb_ratio = float(eval_res.get("amb_ratio", 0.0))
        conf = float(np.clip(math.exp(-chosen["reproj_px"] / 3.5) * (0.78 - 0.18 * amb_ratio), 0.10, 0.88))
        return self._commit(chosen["T_cb"], timestamp_s, "DIRECT_SINGLE_MARKER", vis_ids, chosen["reproj_px"], {mid: chosen["reproj_px"]}, conf, dual_info=eval_res)


def robust_24face_pnp(
    det2d: Dict[int, np.ndarray],
    solver: PolyhedralPoseSolver,
    K: np.ndarray,
    dist: np.ndarray,
    t_s: float,
    id_counts: Optional[Dict[int, int]] = None,
    max_subset_combos: int = 64,
) -> Tuple[Dict[str, Any], List[int]]:
    """Run solver.estimate_step with exact marker-level subset consensus, explicit combo budget, and prior-gated single fallback."""
    saved_T = solver.prev_valid_T.copy() if solver.prev_valid_T is not None else None
    saved_q = solver.prev_valid_q.copy() if solver.prev_valid_q is not None else None
    saved_t = solver.prev_valid_time_s
    saved_status = solver.last_committed_status
    saved_missed = solver.consecutive_missed
    dt_s = max(1e-3, float(t_s - saved_t)) if saved_t is not None else None
    has_prior = (saved_T is not None and dt_s is not None and dt_s <= 0.25)

    def _restore() -> None:
        solver.prev_valid_T = saved_T.copy() if saved_T is not None else None
        solver.prev_valid_q = saved_q.copy() if saved_q is not None else None
        solver.prev_valid_time_s = saved_t
        solver.last_committed_status = saved_status
        solver.consecutive_missed = saved_missed

    def _kin_ok(res_cand: Dict[str, Any], max_omega_override: Optional[float] = None) -> Tuple[bool, float]:
        if not res_cand.get("ok"):
            return False, 1e9
        if not has_prior:
            return True, 0.0
        # A clean multi-marker solve MUST NOT be rejected merely due to prior single-marker branch uncertainty
        if (not solver.legacy_single_selector) and saved_status == "DIRECT_SINGLE_MARKER" and res_cand.get("pose_status") == "DIRECT_MULTI_MARKER":
            return True, geodesic_angle_deg(res_cand["T_camera_marker"][:3, :3], saved_T[:3, :3])
        T_c = res_cand["T_camera_marker"]
        rot_d = geodesic_angle_deg(T_c[:3, :3], saved_T[:3, :3])
        lim = max_omega_override if max_omega_override is not None else solver.max_omega_deg_s
        return (rot_d / dt_s) <= lim, rot_d

    res = solver.estimate_step(det2d, K, dist, t_s, id_instance_counts=id_counts)
    # Multi-marker (>=2) PnP is geometrically strong; allow up to 950 deg/s (~31 deg/frame) to only block catastrophic flips
    res_lim = 950.0 if len(det2d) >= 2 else solver.max_omega_deg_s
    ok_k, _ = _kin_ok(res, max_omega_override=res_lim)
    if ok_k:
        return res, []

    cur_det = {m: c for m, c in det2d.items() if m in solver.corners3d_body}
    pre_dropped: List[int] = []
    # If >7 markers, pre-prune worst RANSAC residuals down to 7 so combinations stay tiny
    while len(cur_det) > 7:
        mids = sorted(cur_det.keys())
        obj = np.vstack([solver.corners3d_body[m] for m in mids])
        img = np.vstack([cur_det[m] for m in mids])
        ok_r, rv, tv, _ = cv2.solvePnPRansac(
            obj, img, K, dist, iterationsCount=150, reprojectionError=4.5, confidence=0.99, flags=cv2.SOLVEPNP_SQPNP
        )
        if not ok_r:
            break
        pr, _ = cv2.projectPoints(obj.reshape(-1, 1, 3), rv, tv, K, dist)
        diff = np.linalg.norm(pr.reshape(-1, 2) - img, axis=1)
        per_e = {m: float(np.mean(diff[4 * i : 4 * i + 4])) for i, m in enumerate(mids)}
        worst = max(per_e, key=per_e.get)
        if per_e[worst] <= 4.5:
            break
        cur_det.pop(worst)
        pre_dropped.append(worst)

    all_mids = sorted(cur_det.keys())
    max_sub_size = len(all_mids) if pre_dropped else max(0, len(all_mids) - 1)
    combos_tried = 0
    budget_exhausted = False
    for sz in range(max_sub_size, 1, -1):
        best_score = 1e18
        best_res: Optional[Dict[str, Any]] = None
        best_comb: Optional[Tuple[int, ...]] = None
        for comb in itertools.combinations(all_mids, sz):
            if combos_tried >= int(max_subset_combos):
                budget_exhausted = True
                break
            combos_tried += 1
            _restore()
            cand = solver.estimate_step({m: cur_det[m] for m in comb}, K, dist, t_s)
            valid_k, rot_d = _kin_ok(cand, max_omega_override=950.0)
            if valid_k:
                sc = float(cand["reprojection_error_px"]) + (0.04 * rot_d if has_prior else 0.0)
                if sc < best_score:
                    best_score = sc
                    best_res = cand
                    best_comb = comb
        if best_res is not None and best_comb is not None:
            _restore()
            committed = solver.estimate_step({m: cur_det[m] for m in best_comb}, K, dist, t_s)
            committed["combos_tried"] = combos_tried
            committed["search_budget_exhausted"] = budget_exhausted
            dropped = sorted(set(pre_dropped) | (set(all_mids) - set(best_comb)))
            return committed, dropped
        if budget_exhausted:
            break

    # If 2+ marker combinations failed (e.g., 2 markers slightly disagree or 1 swapped) and we have a temporal prior,
    # test prior-gated single-marker IPPE fallback only when budget remains.
    if (not budget_exhausted) and has_prior and len(all_mids) >= 2:
        best_score = 1e18
        best_m: Optional[int] = None
        for m in all_mids:
            if combos_tried >= int(max_subset_combos):
                budget_exhausted = True
                break
            combos_tried += 1
            _restore()
            cand = solver.estimate_step({m: cur_det[m]}, K, dist, t_s)
            valid_k, rot_d = _kin_ok(cand)
            if valid_k:
                sc = float(cand["reprojection_error_px"]) + 0.04 * rot_d
                if sc < best_score:
                    best_score = sc
                    best_m = m
        if best_m is not None:
            _restore()
            committed = solver.estimate_step({best_m: cur_det[best_m]}, K, dist, t_s)
            committed["combos_tried"] = combos_tried
            committed["search_budget_exhausted"] = budget_exhausted
            dropped = sorted(set(pre_dropped) | (set(all_mids) - {best_m}))
            return committed, dropped

    _restore()
    if budget_exhausted:
        rej = solver._rejected("TRACKING_LOST", all_mids, res.get("reprojection_error_px", math.nan), reason="SEARCH_BUDGET_EXHAUSTED")
        rej["combos_tried"] = combos_tried
        rej["search_budget_exhausted"] = True
        return rej, pre_dropped
    if not res["ok"]:
        solver.consecutive_missed += 1
        res["combos_tried"] = combos_tried
        res["search_budget_exhausted"] = False
        return res, pre_dropped
    # Primary full-set failed kinematic omega check and no cleaner subset passed
    rej = solver._rejected("TRACKING_LOST", all_mids, res.get("reprojection_error_px", math.nan), reason="KINEMATIC_OMEGA_REJECT")
    rej["combos_tried"] = combos_tried
    rej["search_budget_exhausted"] = False
    return rej, pre_dropped


def interpolate_se3_bounded(
    T_before: np.ndarray,
    t_before: float,
    T_after: np.ndarray,
    t_after: float,
    t_query_list: List[float],
    max_interp_frames: int = 2,
    max_dt_gap_s: float = 0.25,
    max_omega_deg_s: float = 450.0,
    min_quat_dot: float = 0.85,
) -> Optional[List[np.ndarray]]:
    gap_len = len(t_query_list)
    if gap_len < 1 or gap_len > max_interp_frames:
        return None
    dt = float(t_after - t_before)
    if dt <= 1e-5 or dt > max_dt_gap_s:
        return None
    R0, p0 = project_to_so3(T_before[:3, :3]), T_before[:3, 3]
    R1, p1 = project_to_so3(T_after[:3, :3]), T_after[:3, 3]
    q0, q1 = rotation_matrix_to_quaternion(R0), rotation_matrix_to_quaternion(R1)
    if abs(float(np.dot(q0, q1))) < min_quat_dot or (geodesic_angle_deg(R0, R1) / dt) > max_omega_deg_s:
        return None
    out: List[np.ndarray] = []
    for idx, tq in enumerate(t_query_list):
        a = float((tq - t_before) / dt)
        if not (0.0 < a < 1.0):
            a = float(idx + 1) / float(gap_len + 1)
        Ti = np.eye(4, dtype=np.float64)
        Ti[:3, :3] = quaternion_to_matrix(slerp_quat(q0, q1, a))
        Ti[:3, 3] = (1.0 - a) * p0 + a * p1
        out.append(Ti)
    return out
