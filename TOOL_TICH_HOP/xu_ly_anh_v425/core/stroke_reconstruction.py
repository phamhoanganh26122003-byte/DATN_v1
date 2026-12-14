"""Stroke reconstruction on the measured paper plane: pen path, letter path, nib bend, stroke width, Excel.

Measured on video_chu_y / video_chu_v (2026-12-04)
-------------------------------------------------
* The projected pen axis (marker pose + mechanical axis) lies on the real brush handle in the image, so the pose and
  the mechanical axis are right; the bristles bend strongly and lay the ink 10-12 mm beside the axis/paper point.
* The "observed nib tip" of brush_nib_analyzer sits on the OUTER EDGE of the ink stroke (it is the bristle/background
  boundary), not on the letter's centreline, and jumps between edges -> it is kept as a column, not as the path.
* The ink centreline (ink_stroke_extractor) is a good letter path and its reveal frames order it in time.

Layers written (all DERIVED; nothing is snapped onto anything else)
-----------------------------------------------------------------
1. PAPER PLANE: planar PnP of the sheet corners with the declared sheet size (default A4).
2. PEN PATH (measured): per frame the pen TCP pose in the paper frame (x, y, z, tilt, azimuth, roll/pitch/yaw) and the
   point where the pen axis meets the paper (AXIS_ON_PAPER). Fitted with a bounded quintic smoothing spline per
   continuous contact segment (C4 continuous; max deviation bound, real timestamps).
3. LETTER PATH (measured from ink): ink centreline points back-projected onto the plane, ordered per stroke, fitted
   with a quintic smoothing spline in arc length; stroke WIDTH measured on a RECTIFIED (top-down, metric) ink mask, so
   the oblique camera view does not bias it.
4. NIB BEND (measured association): for each contact frame, the ink laid in the following frames (reveal window)
   closest to the axis point gives the bend vector axis->footprint; it is median+Gaussian smoothed in time. The
   footprint centre = axis point + smoothed bend (label INK_FOOTPRINT_CENTER_TIME_ASSOCIATED). The pen path itself
   is never moved.
5. EXCEL: stroke_trajectory.xlsx with PEN_TRAJECTORY, PEN_CURVE_QUINTIC, LETTER_PATH_QUINTIC, INK_CENTERLINE,
   PAPER_PLANE, SUMMARY, METADATA.
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

LABEL = "DERIVED_STROKE_ON_MEASURED_PAPER_PLANE"
CONTACT_PHASE_PREFIX = "CONTACT"
PAPER_CORNER_INLIER_PX = 4.0   # per-corner temporal inlier gate
PAPER_QUAD_RMS_MARGIN_PX = 2.0  # quad kept if its sheet-fit RMS <= 20th percentile + this
PAPER_EDGE_REFIT_ABOVE_PX = 1.5  # corner-fit RMS above this -> robust edge-based pose refit
PAPER_SAME_PX = 3.0            # writing vs ink-frame sheet estimates closer than this -> sheet static, pool them
OBSERVED_NIB_STATUSES = ("NIB_TIP_OBSERVED_ON_CLEAN_BG", "NIB_BEND_MERGED_WITH_INK_CONTACT_EST")
RECTIFY_PX_PER_MM = 4.0


def _f(v: Any) -> float:
    try:
        x = float(v)
        return x if math.isfinite(x) else math.nan
    except (TypeError, ValueError):
        return math.nan


def _r(x: float, n: int = 4) -> Any:
    return round(float(x), n) if math.isfinite(float(x)) else ""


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


def _rpy_deg(R: np.ndarray) -> Tuple[float, float, float]:
    sy = math.hypot(R[0, 0], R[1, 0])
    return (math.degrees(math.atan2(R[2, 1], R[2, 2])), math.degrees(math.atan2(-R[2, 0], sy)),
            math.degrees(math.atan2(R[1, 0], R[0, 0])))


# ------------------------------------------------------------------ 1. paper plane
def detect_sheet_quad(gray: np.ndarray) -> Optional[np.ndarray]:
    """Largest bright convex quadrilateral (the sheet) -> 4x2 corners ordered TL, TR, BR, BL (image)."""
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    _, th = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    th = cv2.morphologyEx(th, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    cnts, _ = cv2.findContours(th, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None
    cnt = max(cnts, key=cv2.contourArea)
    if cv2.contourArea(cnt) < 0.05 * gray.size:
        return None
    hull = cv2.convexHull(cnt)
    for eps in (0.01, 0.015, 0.02, 0.03, 0.04):
        ap = cv2.approxPolyDP(hull, eps * cv2.arcLength(hull, True), True)
        if len(ap) == 4:
            break
    else:
        return None
    pts = ap.reshape(4, 2).astype(np.float64)
    s = pts.sum(1)
    d = pts[:, 0] - pts[:, 1]
    ordered = np.array([pts[np.argmin(s)], pts[np.argmax(d)], pts[np.argmax(s)], pts[np.argmin(d)]])
    if len({tuple(p) for p in ordered.round(1)}) < 4:
        return None
    corners = ordered.astype(np.float32).reshape(-1, 1, 2)
    cv2.cornerSubPix(gray, corners, (7, 7), (-1, -1), (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 40, 0.01))
    return corners.reshape(4, 2).astype(np.float64)


def estimate_paper_plane(quads: Sequence[np.ndarray], K: np.ndarray, dist: np.ndarray,
                         sheet_mm: Tuple[float, float] = (210.0, 297.0)) -> Dict[str, Any]:
    """Planar PnP of the sheet. Paper frame: origin at the corner imaged TL, x along TL->TR, y along TL->BL,
    z = x cross y (into the table when viewed from above). Heights above paper are reported as -z."""
    q = np.median(np.stack(quads), axis=0)
    w, h = sheet_mm
    best = None
    for name, (W, H) in (("TL_TR_is_short_side", (w, h)), ("TL_TR_is_long_side", (h, w))):
        obj = np.array([[0, 0, 0], [W, 0, 0], [W, H, 0], [0, H, 0]], dtype=np.float64)
        ok, rv, tv = cv2.solvePnP(obj, q, K, dist, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            continue
        ok, rv, tv = cv2.solvePnP(obj, q, K, dist, rv, tv, useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE)
        p, _ = cv2.projectPoints(obj, rv, tv, K, dist)
        e = float(np.sqrt(np.mean(np.sum((p.reshape(-1, 2) - q) ** 2, axis=1))))
        if best is None or e < best["reproj_px"]:
            R, _ = cv2.Rodrigues(rv)
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = R, tv.ravel()
            best = dict(T_cam_paper=T, reproj_px=e, orientation=name, sheet_mm=[W, H], corners_px=q.tolist(),
                        quads_used=len(quads),
                        corner_spread_px=float(np.max(np.std(np.stack(quads), axis=0))) if len(quads) > 1 else 0.0)
    if best is None:
        raise RuntimeError("Paper plane PnP failed")
    best["label"] = "PAPER_PLANE_FROM_SHEET_CORNERS_ASSUMED_SIZE"
    best["quality"] = "OK" if best["reproj_px"] <= 2.0 else "INCONSISTENT_WITH_K_OR_SHEET_SIZE"
    return best


def refine_sheet_quad_lines(gray: np.ndarray, q: np.ndarray, band: float = 10.0, margin: float = 0.12,
                            step: float = 2.0, min_grad: float = 20.0) -> Optional[np.ndarray]:
    """Sub-pixel sheet corners as intersections of the four edge lines. Along each side (corner zones excluded,
    where shadows/rounding bias a contour vertex) the strongest dark->bright step towards the sheet inside is found
    on a normal profile, then a robust (Huber) line is fitted. Returns TL, TR, BR, BL or None."""
    g = cv2.GaussianBlur(gray.astype(np.float32), (3, 3), 0)
    gx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
    H, W = gray.shape
    ctr = q.mean(axis=0)
    offs = np.arange(-band, band + 0.01, 0.5)
    lines = []
    for k in range(4):
        a, b = q[k], q[(k + 1) % 4]
        L = float(np.linalg.norm(b - a))
        t = (b - a) / max(L, 1e-9)
        n = np.array([-t[1], t[0]])
        if np.dot(ctr - a, n) < 0:
            n = -n
        ss = np.arange(margin * L, (1 - margin) * L, step)
        P = a[None, None, :] + ss[:, None, None] * t[None, None, :] + offs[None, :, None] * n[None, None, :]
        ok = ((P[..., 0] >= 1) & (P[..., 1] >= 1) & (P[..., 0] <= W - 2) & (P[..., 1] <= H - 2)).all(axis=1)
        if ok.sum() < 10:
            return None
        P = P[ok]
        mx, my = P[..., 0].astype(np.float32), P[..., 1].astype(np.float32)
        gn = cv2.remap(gx, mx, my, cv2.INTER_LINEAR) * n[0] + cv2.remap(gy, mx, my, cv2.INTER_LINEAR) * n[1]
        j = np.argmax(gn, axis=1)
        rows = np.arange(len(j))
        good = (gn[rows, j] >= min_grad) & (j > 0) & (j < len(offs) - 1)
        if good.sum() < 10:
            return None
        rows, j = rows[good], j[good]
        y0, y1, y2 = gn[rows, j - 1], gn[rows, j], gn[rows, j + 1]
        den = y0 - 2 * y1 + y2
        sub = np.where(np.abs(den) > 1e-6, 0.5 * (y0 - y2) / np.where(np.abs(den) > 1e-6, den, 1.0), 0.0)
        edge = P[rows, j] + (np.clip(sub, -1, 1) * 0.5)[:, None] * n[None, :]
        vx, vy, x0, y0_ = cv2.fitLine(edge.astype(np.float32), cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
        lines.append((np.array([x0, y0_], float), np.array([vx, vy], float)))
    out = []
    for k in range(4):
        (p1, d1), (p2, d2) = lines[(k - 1) % 4], lines[k]
        A = np.array([d1, -d2]).T
        if abs(np.linalg.det(A)) < 1e-6:
            return None
        s_ = np.linalg.solve(A, p2 - p1)
        out.append(p1 + s_[0] * d1)
    out = np.array(out)
    if float(np.max(np.linalg.norm(out - q, axis=1))) > 25.0:
        return None
    return out


def sheet_edge_points(gray: np.ndarray, q: np.ndarray, band: float = 10.0, margin: float = 0.06,
                      step: float = 3.0, min_grad: float = 20.0) -> List[np.ndarray]:
    """Sub-pixel dark->bright edge samples along each side of quad q (TL,TR,BR,BL). Returns 4 arrays (side k runs
    from corner k to corner k+1)."""
    g = cv2.GaussianBlur(gray.astype(np.float32), (3, 3), 0)
    gx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
    H, W = gray.shape
    ctr = q.mean(axis=0)
    offs = np.arange(-band, band + 0.01, 0.5)
    sides = []
    for k in range(4):
        a, b = q[k], q[(k + 1) % 4]
        L = float(np.linalg.norm(b - a))
        t = (b - a) / max(L, 1e-9)
        n = np.array([-t[1], t[0]])
        if np.dot(ctr - a, n) < 0:
            n = -n
        ss = np.arange(margin * L, (1 - margin) * L, step)
        P = a[None, None, :] + ss[:, None, None] * t[None, None, :] + offs[None, :, None] * n[None, None, :]
        ok = ((P[..., 0] >= 1) & (P[..., 1] >= 1) & (P[..., 0] <= W - 2) & (P[..., 1] <= H - 2)).all(axis=1)
        P = P[ok]
        if len(P) == 0:
            sides.append(np.zeros((0, 2)))
            continue
        mx, my = P[..., 0].astype(np.float32), P[..., 1].astype(np.float32)
        gn = cv2.remap(gx, mx, my, cv2.INTER_LINEAR) * n[0] + cv2.remap(gy, mx, my, cv2.INTER_LINEAR) * n[1]
        j = np.argmax(gn, axis=1)
        rows = np.arange(len(j))
        good = (gn[rows, j] >= min_grad) & (j > 0) & (j < len(offs) - 1)
        rows, j = rows[good], j[good]
        if len(rows) == 0:
            sides.append(np.zeros((0, 2)))
            continue
        y0, y1, y2 = gn[rows, j - 1], gn[rows, j], gn[rows, j + 1]
        den = y0 - 2 * y1 + y2
        sub = np.where(np.abs(den) > 1e-6, 0.5 * (y0 - y2) / np.where(np.abs(den) > 1e-6, den, 1.0), 0.0)
        sides.append(P[rows, j] + (np.clip(sub, -1, 1) * 0.5)[:, None] * n[None, :])
    return sides


def fit_sheet_pose_edges(edge_sides: Sequence[np.ndarray], K: np.ndarray, dist: np.ndarray, T0: np.ndarray,
                         sheet_wh: Sequence[float], f_scale_px: float = 1.0) -> Optional[Dict[str, Any]]:
    """Sheet pose from its four EDGES (not its corners), robust to a curled corner or a hand over part of an edge.

    Edge samples are undistorted; each must lie on the image line of its model side (W x H rectangle, sides TL->TR,
    TR->BR, BR->BL, BL->TL). Soft-L1 loss with f_scale_px: points off the flat-sheet model (curl, shadow, hand)
    are down-weighted instead of bending the plane."""
    from scipy.optimize import least_squares
    W, H = sheet_wh
    model = np.array([[0, 0, 0], [W, 0, 0], [W, H, 0], [0, H, 0]], float)
    pts, sid = [], []
    for k, e in enumerate(edge_sides):
        if len(e):
            pts.append(cv2.undistortPoints(e.reshape(-1, 1, 2).astype(np.float64), K, dist).reshape(-1, 2))
            sid.append(np.full(len(e), k))
    if not pts:
        return None
    U = np.vstack(pts)
    S = np.concatenate(sid)
    if min(int((S == k).sum()) for k in range(4)) < 8:
        return None
    fx = float(K[0, 0])
    rv0, _ = cv2.Rodrigues(T0[:3, :3])

    def resid(x):
        R, _ = cv2.Rodrigues(x[:3])
        C = model @ R.T + x[3:]
        c = C[:, :2] / C[:, 2:3]
        out = np.empty(len(U))
        for k in range(4):
            a, b = c[k], c[(k + 1) % 4]
            d = (b - a) / max(np.linalg.norm(b - a), 1e-12)
            m = S == k
            v = U[m] - a
            out[m] = (v[:, 0] * d[1] - v[:, 1] * d[0]) * fx
        return out

    x0 = np.r_[rv0.ravel(), T0[:3, 3]]
    r = least_squares(resid, x0, loss="soft_l1", f_scale=f_scale_px, x_scale="jac", max_nfev=200)
    res = resid(r.x)
    inl = np.abs(res) <= 3.0 * f_scale_px
    R, _ = cv2.Rodrigues(r.x[:3])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, r.x[3:]
    return dict(T=T, inlier_rms_px=float(np.sqrt(np.mean(res[inl] ** 2))) if inl.any() else math.inf,
                inlier_frac=float(inl.mean()), n_points=int(len(res)),
                outlier_frac_by_side=[round(float((~inl[S == k]).mean()), 3) for k in range(4)])


def _quad_sheet_rms(q: np.ndarray, K: np.ndarray, dist: np.ndarray, sheet_mm: Sequence[float]) -> float:
    """Best reprojection RMS (px) of a 4-corner quad as the declared sheet (either orientation)."""
    w, h = sheet_mm
    best = math.inf
    for W, H in ((w, h), (h, w)):
        obj = np.array([[0, 0, 0], [W, 0, 0], [W, H, 0], [0, H, 0]], dtype=np.float64)
        ok, rv, tv = cv2.solvePnP(obj, q, K, dist, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            continue
        pr, _ = cv2.projectPoints(obj, rv, tv, K, dist)
        best = min(best, float(np.sqrt(np.mean(np.sum((pr.reshape(-1, 2) - q) ** 2, axis=1)))))
    return best


def robust_sheet_quad(quads: Sequence[np.ndarray], inlier_px: float = 4.0) -> Optional[Dict[str, Any]]:
    """Per-corner temporal estimate. Each corner: start from the median, iterate the median over inliers, then
    average the inliers. A corner hidden by the hand in some frames does not move the estimate."""
    if len(quads) < 3:
        return None
    S = np.stack(quads)
    out_q = np.zeros((4, 2))
    fr = []
    for k in range(4):
        pk = S[:, k, :]
        med = np.median(pk, axis=0)
        for _ in range(4):
            inl = np.linalg.norm(pk - med, axis=1) <= inlier_px
            if not inl.any():
                break
            med = np.median(pk[inl], axis=0)
        inl = np.linalg.norm(pk - med, axis=1) <= inlier_px
        fr.append(float(inl.mean()))
        out_q[k] = pk[inl].mean(axis=0) if inl.any() else med
    return dict(q=out_q, n=len(quads), inlier_frac_min=round(min(fr), 3))


def estimate_sheet_poses(vpath: Path, K: np.ndarray, dist: np.ndarray, sheet_mm: Sequence[float], n_fr: int,
                         contact_fids: Sequence[int], ink_fids: Sequence[int], stride: int = 3) -> Dict[str, Any]:
    """Sheet pose for (a) the writing window and (b) the frames the ink mask was taken from.

    Every `stride`-th frame is scanned. A detected quad is kept only if its corners are off the image border and it
    fits the declared sheet nearly as well as the best quads of this video (hand/brush outlines merged into the
    sheet contour fit badly). Windows: writing = first..last contact frame; before / after writing; ink = picked
    ink frames +-20. Writing pose: writing window, else before-writing, else after-writing. Ink pose: ink window,
    else after-writing, else the writing pose. If the two agree within PAPER_SAME_PX the sheet is static and one
    pooled estimate is used."""
    w0, w1 = (contact_fids[0], contact_fids[-1]) if contact_fids else (0, max(0, n_fr - 1))
    ink_win = set()
    for f in ink_fids or [max(0, n_fr - k) for k in (1, 3, 5)]:
        ink_win.update(range(max(0, f - 20), min(n_fr, f + 21)))
    scan = set(range(0, n_fr, stride)) | ink_win
    det: Dict[int, np.ndarray] = {}
    det_lines: Dict[int, np.ndarray] = {}
    gray_store: Dict[int, np.ndarray] = {}
    ink_img = None
    ink_img_fid = max(ink_fids) if ink_fids else None
    import av
    with av.open(str(vpath)) as c:
        for i, fr in enumerate(c.decode(video=0)):
            if i not in scan:
                continue
            img = fr.to_ndarray(format="bgr24")
            if ink_img_fid is None or i == ink_img_fid:
                ink_img = img
            g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            q = detect_sheet_quad(g)
            if q is None:
                continue
            gray_store[i] = cv2.imencode(".png", g)[1]
            hgt, wid = g.shape
            if (q[:, 0].min() < 5 or q[:, 1].min() < 5 or q[:, 0].max() > wid - 6 or q[:, 1].max() > hgt - 6):
                continue
            det[i] = q
            q2 = refine_sheet_quad_lines(g, q)
            if q2 is not None:
                det_lines[i] = q2
    if not det:
        raise RuntimeError("Sheet corners not found in any frame")
    # corner method per video: contour vertices vs edge-line intersections, whichever fits the declared sheet better
    rms_c = {i: _quad_sheet_rms(q, K, dist, sheet_mm) for i, q in det.items()}
    rms_l = {i: _quad_sheet_rms(q, K, dist, sheet_mm) for i, q in det_lines.items()}
    p20_c = float(np.percentile(list(rms_c.values()), 20))
    p20_l = float(np.percentile(list(rms_l.values()), 20)) if len(rms_l) >= max(3, 0.5 * len(rms_c)) else math.inf
    corner_method = "EDGE_LINE_INTERSECTION" if p20_l < p20_c else "CONTOUR_VERTEX_SUBPIX"
    if corner_method == "EDGE_LINE_INTERSECTION":
        det, rms = det_lines, rms_l
    else:
        rms = rms_c
    floor = min(p20_c, p20_l)
    good = {i: q for i, q in det.items() if rms[i] <= floor + PAPER_QUAD_RMS_MARGIN_PX}

    def est(ids):
        r = robust_sheet_quad([good[i] for i in sorted(ids) if i in good], PAPER_CORNER_INLIER_PX)
        return r if (r is not None and r["inlier_frac_min"] >= 0.4) else None

    wins = dict(WRITING_WINDOW=set(range(w0, w1 + 1)), BEFORE_WRITING=set(range(0, w0)),
                AFTER_WRITING=set(range(w1 + 1, n_fr)), INK_FRAMES=ink_win)
    ests = {k: est(v) for k, v in wins.items()}
    src_w = next((k for k in ("WRITING_WINDOW", "BEFORE_WRITING", "AFTER_WRITING") if ests[k] is not None), None)
    src_i = next((k for k in ("INK_FRAMES", "AFTER_WRITING") if ests[k] is not None), None) or src_w
    if src_w is None:
        src_w = src_i
    if src_w is None:
        r = robust_sheet_quad(list(good.values()), PAPER_CORNER_INLIER_PX)
        if r is None:
            raise RuntimeError("Sheet corners not consistent in any window")
        ests["ALL_FRAMES"] = r
        src_w = src_i = "ALL_FRAMES"
    qw, qi = ests[src_w]["q"], ests[src_i]["q"]
    shift = float(np.max(np.linalg.norm(qw - qi, axis=1)))
    static = shift <= PAPER_SAME_PX
    if static and src_w != src_i:
        pooled = robust_sheet_quad([good[i] for i in sorted(wins.get(src_w, set()) | wins.get(src_i, set())) if i in good],
                                   PAPER_CORNER_INLIER_PX)
        if pooled is not None and pooled["inlier_frac_min"] >= 0.4:
            ests["POOLED"] = pooled
            src_w = src_i = "POOLED"
            qw = qi = pooled["q"]
    plane = estimate_paper_plane([qw], K, dist, sheet_mm)
    plane.update(quad_source=src_w + "_ROBUST", quads_used=ests[src_w]["n"],
                 corner_inlier_frac_min=ests[src_w]["inlier_frac_min"],
                 writing_vs_ink_frames_corner_shift_px=round(shift, 2), early_late_corner_shift_px=round(shift, 2),
                 quads_detected=len(det), quads_valid=len(good), quad_rms_floor_px=round(floor, 3),
                 corner_method=corner_method, quad_rms_p20_contour_px=round(p20_c, 3),
                 quad_rms_p20_edge_lines_px=(round(p20_l, 3) if math.isfinite(p20_l) else None),
                 window_corner_px={k: (None if v is None else np.round(v["q"], 2).tolist()) for k, v in ests.items()})
    plane_ink = None
    if not static:
        plane_ink = estimate_paper_plane([qi], K, dist, sheet_mm)
        plane_ink.update(quad_source=src_i + "_ROBUST", quads_used=ests[src_i]["n"],
                         corner_inlier_frac_min=ests[src_i]["inlier_frac_min"])
    class _G(dict):
        def __missing__(self, i):
            return cv2.imdecode(gray_store[i], cv2.IMREAD_GRAYSCALE)
    gray_by_id = _G()
    # Corner fit poor (curled corner / shadow): re-fit the pose from the sheet EDGES of frames in the same window.
    for pl, src, qref in ((plane, src_w, qw), (plane_ink, src_i, qi)):
        if pl is None or pl["reproj_px"] <= PAPER_EDGE_REFIT_ABOVE_PX:
            continue
        ids = sorted(i for i in wins.get(src, set(good)) if i in good
                     and float(np.max(np.linalg.norm(good[i] - qref, axis=1))) <= PAPER_CORNER_INLIER_PX * 2)
        ids = ids[:: max(1, len(ids) // 12)][:12]
        if not ids:
            continue
        sides: List[List[np.ndarray]] = [[], [], [], []]
        for i in ids:
            for k, e in enumerate(sheet_edge_points(gray_by_id[i], good[i])):
                sides[k].append(e)
        edge_sides = [np.vstack(v) if v else np.zeros((0, 2)) for v in sides]
        fit = fit_sheet_pose_edges(edge_sides, K, dist, pl["T_cam_paper"], pl["sheet_mm"])
        if fit is None or fit["inlier_frac"] < 0.6 or fit["inlier_rms_px"] >= pl["reproj_px"]:
            if fit is not None:
                pl["edge_refit_rejected"] = {k: v for k, v in fit.items() if k != "T"}
            continue
        W, H = pl["sheet_mm"]
        obj = np.array([[0, 0, 0], [W, 0, 0], [W, H, 0], [0, H, 0]], float)
        rv, _ = cv2.Rodrigues(fit["T"][:3, :3])
        cp, _ = cv2.projectPoints(obj, rv, fit["T"][:3, 3], K, dist)
        pl.update(T_cam_paper=fit["T"], corner_reproj_px_before_edge_refit=round(pl["reproj_px"], 3),
                  reproj_px=fit["inlier_rms_px"], edge_refit=dict({k: v for k, v in fit.items() if k != "T"}, frames=len(ids)),
                  corners_px=cp.reshape(-1, 2).tolist(),
                  label="PAPER_PLANE_FROM_SHEET_EDGES_ROBUST_ASSUMED_SIZE",
                  quality="OK" if fit["inlier_rms_px"] <= 2.0 else "INCONSISTENT_WITH_K_OR_SHEET_SIZE")
    return dict(plane=plane, plane_ink=plane_ink, ink_image=ink_img)


def backproject_to_plane(uv: np.ndarray, K: np.ndarray, dist: np.ndarray, T_cam_paper: np.ndarray) -> np.ndarray:
    """Pixels (N,2) -> points on the paper plane in CAMERA coordinates (N,3); NaN when parallel/behind."""
    uv = np.asarray(uv, dtype=np.float64).reshape(-1, 1, 2)
    nrm = cv2.undistortPoints(uv, K, dist).reshape(-1, 2)
    rays = np.c_[nrm, np.ones(len(nrm))]
    n = T_cam_paper[:3, 2]
    p0 = T_cam_paper[:3, 3]
    den = rays @ n
    with np.errstate(divide="ignore", invalid="ignore"):
        s = np.where(np.abs(den) > 1e-9, (p0 @ n) / den, np.nan)
    s = np.where(s > 0, s, np.nan)
    return rays * s[:, None]


def cam_to_paper(Xc: np.ndarray, T_cam_paper: np.ndarray) -> np.ndarray:
    R, t = T_cam_paper[:3, :3], T_cam_paper[:3, 3]
    return (np.asarray(Xc, dtype=np.float64).reshape(-1, 3) - t) @ R


def paper_to_cam(Xp: np.ndarray, T_cam_paper: np.ndarray) -> np.ndarray:
    Xp = np.asarray(Xp, dtype=np.float64).reshape(-1, 3)
    return Xp @ T_cam_paper[:3, :3].T + T_cam_paper[:3, 3]


def rectify_mask(mask: np.ndarray, K: np.ndarray, dist: np.ndarray, T_cam_paper: np.ndarray, sheet_mm: Sequence[float],
                 px_per_mm: float = RECTIFY_PX_PER_MM) -> np.ndarray:
    """Top-down metric view of an image mask on the paper plane (px_per_mm), distortion included."""
    W, H = float(sheet_mm[0]), float(sheet_mm[1])
    nx, ny = int(round(W * px_per_mm)), int(round(H * px_per_mm))
    xs = (np.arange(nx) + 0.5) / px_per_mm
    ys = (np.arange(ny) + 0.5) / px_per_mm
    gx, gy = np.meshgrid(xs, ys)
    P = np.c_[gx.ravel(), gy.ravel(), np.zeros(gx.size)]
    R = T_cam_paper[:3, :3]
    rv, _ = cv2.Rodrigues(R)
    uv, _ = cv2.projectPoints(P, rv, T_cam_paper[:3, 3], K, dist)
    uv = uv.reshape(ny, nx, 2).astype(np.float32)
    return cv2.remap(mask, uv[..., 0], uv[..., 1], cv2.INTER_LINEAR, borderValue=0)


# ------------------------------------------------------------------ high-order curve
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


def _segments(ids: Sequence[int], max_gap: int = 2) -> List[List[int]]:
    segs: List[List[int]] = []
    for i, f in enumerate(ids):
        if segs and f - ids[segs[-1][-1]] <= max_gap:
            segs[-1].append(i)
        else:
            segs.append([i])
    return segs


def _smooth_offsets(off: np.ndarray, seg_idx: List[List[int]], med: int = 9, sigma: float = 3.0) -> np.ndarray:
    from scipy.ndimage import gaussian_filter1d, median_filter

    out = off.copy()
    for seg in seg_idx:
        k = np.array(seg)
        ok = np.isfinite(off[k]).all(1)
        if ok.sum() < 3:
            continue
        kk = k[ok]
        sm = median_filter(off[kk], size=(min(med, len(kk) | 1), 1), mode="nearest")
        out[kk] = gaussian_filter1d(sm, sigma, axis=0, mode="nearest") if len(kk) > 3 else sm
    return out


# ------------------------------------------------------------------ main
def reconstruct_strokes(run_dir: Path | str, video_path: Optional[Path | str] = None,
                        sheet_mm: Tuple[float, float] = (210.0, 297.0), max_curve_dev_mm: float = 1.0,
                        reveal_window: Tuple[int, int] = (-5, 45), write_overlay: bool = True,
                        output_dir: Optional[Path | str] = None) -> Dict[str, Any]:
    import av
    from scipy.spatial import cKDTree

    rd = Path(run_dir).resolve()
    out = Path(output_dir).resolve() if output_dir is not None else rd / "stroke_reconstruction"
    out.mkdir(parents=True, exist_ok=True)
    manifest = json.loads((rd / "manifest.json").read_text("utf-8-sig"))
    vpath = Path(video_path) if video_path else Path(manifest["source"])
    cal = json.loads((rd / "configs" / "calibration_effective.json").read_text("utf-8-sig"))
    K = np.asarray(cal["camera_matrix"], dtype=np.float64)
    dist = np.asarray(cal["dist_coeffs"], dtype=np.float64).ravel()
    mech = json.loads((rd / "configs" / "mechanical_geometry.json").read_text("utf-8-sig"))
    tip_local = np.asarray(mech.get("nominal_tip_offset", [0, 0, -88]), dtype=np.float64)
    tcp_local = np.asarray(mech.get("tcp_rigid_offset", [0, 0, -50]), dtype=np.float64)
    bristle = float(np.linalg.norm(tip_local - tcp_local))  # ferrule end -> free bristle tip

    pose_csv = rd / "se3_refined" / "trajectory_se3_rts.csv"
    pose_src = pose_csv if pose_csv.is_file() else rd / "trajectory_final.csv"
    pose_rows = _read_csv(pose_src)
    ink_dir = rd / "ink_analysis"
    ink_man = json.loads((ink_dir / "ink_analysis_manifest.json").read_text("utf-8"))
    phases = {int(r["frame_id"]): r for r in _read_csv(ink_dir / "writing_phases.csv")}
    ink_rows = _read_csv(ink_dir / "ink_reference_path.csv")
    nib_p = rd / "nib_analysis" / "brush_nib_trajectory.csv"
    nib_rows = {int(r["frame_id"]): r for r in _read_csv(nib_p)} if nib_p.is_file() else {}

    # ---- 1. paper plane, robust over time (see estimate_sheet_poses). Pen poses and everything mapped back to the
    # camera/B0/robot use the sheet pose while writing; ink pixels use the sheet pose in the frames the ink mask came from.
    n_fr = len(pose_rows)
    picked = sorted(set(int(x) for x in (ink_man.get("picked_clean_late_frames") or [])[:9]))
    contact_fids = sorted(int(f) for f, r in phases.items() if str(r.get("phase_label", "")).startswith(CONTACT_PHASE_PREFIX))
    sp = estimate_sheet_poses(vpath, K, dist, sheet_mm, n_fr, contact_fids, picked)
    plane, plane_ink, last_img = sp["plane"], sp["plane_ink"], sp["ink_image"]
    Tcp = plane["T_cam_paper"]
    Tcp_ink = plane_ink["T_cam_paper"] if plane_ink is not None else Tcp
    if plane_ink is not None:
        plane["ink_frames_plane"] = {k: (np.asarray(v).round(9).tolist() if k == "T_cam_paper" else v)
                                     for k, v in plane_ink.items()}
        plane["note_sheet_moved"] = "Sheet moved between writing and the ink frames: ink mapped with ink_frames_plane, pen with T_cam_paper."
    Rcp, tcp_ = Tcp[:3, :3], Tcp[:3, 3]

    # ---- poses + B0
    ref = manifest.get("reference_frame_id")
    poses: Dict[int, np.ndarray] = {}
    times: Dict[int, float] = {}
    for r in pose_rows:
        fid = int(r["frame_id"])
        times[fid] = _f(r["timestamp_s"])
        v = [_f(r.get(k)) for k in ("x_mm", "y_mm", "z_mm", "qx", "qy", "qz", "qw")]
        if all(math.isfinite(x) for x in v):
            T = np.eye(4)
            T[:3, :3] = _quat_to_R(*v[3:])
            T[:3, 3] = v[:3]
            poses[fid] = T
    if ref is None or int(ref) not in poses:
        ref = min(poses) if poses else None
    T_b0_cam = np.linalg.inv(poses[int(ref)]) if ref is not None else np.eye(4)

    def to_b0(Xc: np.ndarray) -> np.ndarray:
        return np.asarray(Xc).reshape(-1, 3) @ T_b0_cam[:3, :3].T + T_b0_cam[:3, 3]

    # ---- 3. letter path: centreline on the plane + width on the rectified mask
    ink_uv = np.array([[_f(r["u_px"]), _f(r["v_px"])] for r in ink_rows]) if ink_rows else np.zeros((0, 2))
    ink_p = cam_to_paper(backproject_to_plane(ink_uv, K, dist, Tcp_ink), Tcp_ink)[:, :2] if len(ink_uv) else np.zeros((0, 2))
    ink_ok = np.isfinite(ink_p).all(1)
    ink_rf = np.array([_f(r.get("reveal_frame_id")) for r in ink_rows])
    ink_sid = np.array([int(r["stroke_id"]) for r in ink_rows]) if ink_rows else np.zeros(0, int)
    width_mm = np.full(len(ink_rows), np.nan)
    width_src = "NONE"
    mask_p = ink_dir / "ink_mask_final.png"
    if mask_p.is_file() and len(ink_rows):
        from .unicode_png import read_gray, write_png
        mask = read_gray(mask_p)
        if mask is not None:
            rect = (rectify_mask(mask, K, dist, Tcp_ink, plane["sheet_mm"]) > 127).astype(np.uint8)
            # distance to the nearest background pixel CENTRE overstates the half-width by half a pixel
            dt = np.maximum(cv2.distanceTransform(rect, cv2.DIST_L2, 5) - 0.5, 0.0) / RECTIFY_PX_PER_MM
            write_png(out / "ink_mask_rectified_4px_per_mm.png", rect * 255)
            for i in np.flatnonzero(ink_ok):
                x, y = ink_p[i] * RECTIFY_PX_PER_MM
                ix, iy = int(round(x)), int(round(y))
                y0, y1, x0, x1 = max(iy - 6, 0), iy + 7, max(ix - 6, 0), ix + 7
                sub = dt[y0:y1, x0:x1]
                if sub.size and sub.max() > 0:
                    width_mm[i] = 2.0 * float(sub.max())
            width_src = "RECTIFIED_TOP_DOWN_MASK_DISTANCE_TRANSFORM"
    ink_tree = cKDTree(ink_p[ink_ok]) if ink_ok.any() else None
    ink_idx = np.flatnonzero(ink_ok)

    letter_rows: List[Dict[str, Any]] = []
    letter_info = []
    for sid in sorted(set(ink_sid.tolist())):
        k = np.flatnonzero((ink_sid == sid) & ink_ok)
        if len(k) < 8:
            continue
        P = ink_p[k]
        arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
        fit = fit_quintic(arc, P, max_dev_mm=0.5, n_out=max(int(arc[-1] * 2), 16))
        if fit is None:
            continue
        wk = width_mm[k]
        wfit = None
        if np.isfinite(wk).sum() >= 8:
            from scipy.interpolate import UnivariateSpline
            okw = np.isfinite(wk)
            wfit = UnivariateSpline(arc[okw], wk[okw], k=3, s=okw.sum() * 0.5 ** 2)
        rft = ink_rf[k]
        okr = np.isfinite(rft)
        for j in range(len(fit["t"])):
            s_arc = fit["t"][j]
            xy = fit["X"][j]
            b0 = to_b0(paper_to_cam([xy[0], xy[1], 0.0], Tcp))[0]
            tan = fit["d1"][j]
            curv = (tan[0] * fit["d2"][j][1] - tan[1] * fit["d2"][j][0]) / max(np.linalg.norm(tan) ** 3, 1e-9)
            rf = float(np.interp(s_arc, arc[okr], rft[okr])) if okr.sum() >= 2 else math.nan
            letter_rows.append(dict(stroke_id=sid, arc_len_mm=_r(s_arc, 3), x_paper_mm=_r(xy[0]), y_paper_mm=_r(xy[1]),
                                    x_B0_mm=_r(b0[0]), y_B0_mm=_r(b0[1]), z_B0_mm=_r(b0[2]),
                                    stroke_width_mm=_r(float(wfit(s_arc)), 3) if wfit is not None else "",
                                    curvature_1_per_mm=_r(curv, 5), reveal_frame_id=_r(rf, 1),
                                    curve_kind="QUINTIC_SMOOTHING_SPLINE_ARC_LENGTH_BOUNDED_0.5MM"))
        letter_info.append(dict(stroke_id=sid, length_mm=round(float(arc[-1]), 2), max_dev_mm=round(fit["max_dev_mm"], 3),
                                width_mm_med=round(float(np.nanmedian(wk)), 3) if np.isfinite(wk).any() else None))

    # ---- 2. pen path per frame
    rows_out: List[Dict[str, Any]] = []
    axis_p: Dict[int, np.ndarray] = {}
    contact_ids: List[int] = []
    for fid in sorted(times):
        T = poses.get(fid)
        ph = phases.get(fid, {}).get("phase_label", "")
        rec: Dict[str, Any] = dict(frame_id=fid, timestamp_s=times[fid], phase_label=ph)
        if T is None:
            rec.update(pen_state="NO_POSE", contact=False)
            rows_out.append(rec)
            continue
        Rp = Rcp.T @ T[:3, :3]                      # pen (marker body) orientation in paper frame
        tp = Rcp.T @ (T[:3, 3] - tcp_)               # marker origin in paper frame
        tcp_p = Rp @ tcp_local + tp
        tip_p = Rp @ tip_local + tp
        axis = tip_p - tcp_p
        axis /= max(np.linalg.norm(axis), 1e-9)
        h_tcp = -float(tcp_p[2])                     # paper z points into the table
        h_tip = -float(tip_p[2])
        tilt = math.degrees(math.acos(min(1.0, abs(axis[2]))))
        az = math.degrees(math.atan2(axis[1], axis[0]))
        hit = tcp_p + axis * (-tcp_p[2] / axis[2]) if abs(axis[2]) > 1e-6 else np.full(3, np.nan)
        in_reach = h_tcp <= bristle + 6.0
        is_contact = bool(ph.startswith(CONTACT_PHASE_PREFIX) and in_reach and np.isfinite(hit).all())
        roll, pitch, yaw = _rpy_deg(Rp)
        rec.update(pen_state="CONTACT" if is_contact else ("NEAR_PAPER" if in_reach else "AIR"), contact=is_contact,
                   tcp_x_paper_mm=_r(tcp_p[0]), tcp_y_paper_mm=_r(tcp_p[1]), tcp_height_mm=_r(h_tcp),
                   nominal_tip_height_mm=_r(h_tip), bristle_compression_mm=_r(max(0.0, bristle - h_tcp), 3),
                   pen_tilt_deg=_r(tilt, 3), pen_azimuth_deg=_r(az, 3),
                   pen_roll_paper_deg=_r(roll, 3), pen_pitch_paper_deg=_r(pitch, 3), pen_yaw_paper_deg=_r(yaw, 3))
        if np.isfinite(hit).all():
            hb0 = to_b0(paper_to_cam(hit, Tcp))[0]
            rec.update(axis_x_paper_mm=_r(hit[0]), axis_y_paper_mm=_r(hit[1]),
                       axis_x_B0_mm=_r(hb0[0]), axis_y_B0_mm=_r(hb0[1]), axis_z_B0_mm=_r(hb0[2]))
            axis_p[fid] = hit[:2]
        nb = nib_rows.get(fid, {})
        ouv = np.array([_f(nb.get("obs_u_px")), _f(nb.get("obs_v_px"))])
        if nb.get("nib_status") in OBSERVED_NIB_STATUSES and np.isfinite(ouv).all():
            op = cam_to_paper(backproject_to_plane(ouv, K, dist, Tcp), Tcp)[0]
            if np.isfinite(op).all():
                rec.update(observed_bristle_edge_x_paper_mm=_r(op[0]), observed_bristle_edge_y_paper_mm=_r(op[1]))
        if is_contact:
            contact_ids.append(fid)
        rows_out.append(rec)
    row_by_fid = {r["frame_id"]: r for r in rows_out}

    # ---- 4. nib bend by time association with the ink laid afterwards
    C = np.array([axis_p[f] for f in contact_ids]) if contact_ids else np.zeros((0, 2))
    off = np.full((len(contact_ids), 2), np.nan)
    wloc = np.full(len(contact_ids), np.nan)
    if ink_tree is not None:
        lo, hi = reveal_window
        for i, f in enumerate(contact_ids):
            k = ink_idx[(ink_rf[ink_idx] >= f + lo) & (ink_rf[ink_idx] <= f + hi)]
            if len(k):
                j = k[np.argmin(np.linalg.norm(ink_p[k] - C[i], axis=1))]
                off[i] = ink_p[j] - C[i]
                wloc[i] = width_mm[j]
    segs = _segments(contact_ids)
    off_s = _smooth_offsets(off, segs)
    foot = C + off_s
    for i, f in enumerate(contact_ids):
        r = row_by_fid[f]
        if np.isfinite(off[i]).all():
            r.update(nib_bend_raw_x_mm=_r(off[i, 0]), nib_bend_raw_y_mm=_r(off[i, 1]))
        if np.isfinite(off_s[i]).all():
            fb0 = to_b0(paper_to_cam([foot[i, 0], foot[i, 1], 0.0], Tcp))[0]
            v = off_s[i]
            r.update(nib_bend_x_mm=_r(v[0]), nib_bend_y_mm=_r(v[1]), nib_bend_mm=_r(float(np.linalg.norm(v))),
                     nib_bend_dir_deg=_r(math.degrees(math.atan2(v[1], v[0])), 2),
                     footprint_x_paper_mm=_r(foot[i, 0]), footprint_y_paper_mm=_r(foot[i, 1]),
                     footprint_x_B0_mm=_r(fb0[0]), footprint_y_B0_mm=_r(fb0[1]), footprint_z_B0_mm=_r(fb0[2]),
                     footprint_source="INK_FOOTPRINT_CENTER_TIME_ASSOCIATED")
        if math.isfinite(wloc[i]):
            r["stroke_width_mm_at_footprint"] = _r(wloc[i], 3)
        if ink_tree is not None:
            r["axis_to_letter_path_mm"] = _r(float(ink_tree.query(C[i])[0]), 3)

    # ---- quintic on the pen path (axis point x,y + TCP height) and on the footprint, per contact segment
    curve_rows: List[Dict[str, Any]] = []
    seg_info = []
    tarr = np.array([times[f] for f in contact_ids]) if contact_ids else np.zeros(0)
    hts = np.array([_f(row_by_fid[f]["tcp_height_mm"]) for f in contact_ids]) if contact_ids else np.zeros(0)
    for si, seg in enumerate(segs, start=1):
        k = np.array(seg)
        info: Dict[str, Any] = dict(segment=si, frames=len(k), t0=float(tarr[k[0]]), t1=float(tarr[k[-1]]))
        fit = fit_quintic(tarr[k], np.c_[C[k], hts[k]], max_dev_mm=max_curve_dev_mm,
                          n_out=max(int((tarr[k[-1]] - tarr[k[0]]) * 120), 4 * len(k)))
        okf = np.isfinite(foot[k]).all(1)
        ffit = fit_quintic(tarr[k][okf], foot[k][okf], max_dev_mm=max_curve_dev_mm) if okf.sum() >= 8 else None
        if fit is None:
            info["fitted"] = False
            seg_info.append(info)
            continue
        fx = fy = None
        if ffit is not None:
            fx = np.interp(fit["t"], ffit["t"], ffit["X"][:, 0], left=np.nan, right=np.nan)
            fy = np.interp(fit["t"], ffit["t"], ffit["X"][:, 1], left=np.nan, right=np.nan)
        for j in range(len(fit["t"])):
            x, y, hgt = fit["X"][j]
            row = dict(segment=si, t_s=_r(fit["t"][j], 6), axis_x_paper_mm=_r(x), axis_y_paper_mm=_r(y), tcp_height_mm=_r(hgt, 3),
                       vx_mm_s=_r(fit["d1"][j][0], 3), vy_mm_s=_r(fit["d1"][j][1], 3), vz_mm_s=_r(-fit["d1"][j][2], 3),
                       speed_mm_s=_r(float(np.linalg.norm(fit["d1"][j][:2])), 3),
                       acc_mm_s2=_r(float(np.linalg.norm(fit["d2"][j][:2])), 3), jerk_mm_s3=_r(float(np.linalg.norm(fit["d3"][j][:2])), 2))
            if fx is not None and math.isfinite(fx[j]):
                row.update(footprint_x_paper_mm=_r(fx[j]), footprint_y_paper_mm=_r(fy[j]))
                if ink_tree is not None:
                    row["footprint_to_letter_path_mm"] = _r(float(ink_tree.query([fx[j], fy[j]])[0]), 3)
            row["curve_kind"] = "QUINTIC_SMOOTHING_SPLINE_TIME_BOUNDED"
            curve_rows.append(row)
        info.update(fitted=True, noise_sigma_mm=round(fit["sigma_mm"], 4), max_dev_mm=round(fit["max_dev_mm"], 4),
                    rms_dev_mm=round(fit["rms_dev_mm"], 4), footprint_fitted=ffit is not None)
        seg_info.append(info)

    # ---- metrics
    # ---- 5. complete ink measured top-down on the sheet (the image-space ink step can miss whole strokes when the
    # hand stays over the sheet at the end); used by the robot letter path when present
    topdown = None
    try:
        from .ink_topdown import extract_ink_topdown
        touch = [(float(r["axis_x_paper_mm"]), float(r["axis_y_paper_mm"])) for r in rows_out
                 if r.get("pen_state") in ("CONTACT", "NEAR_PAPER") and r.get("axis_x_paper_mm") not in ("", None)]
        touch += [(float(r["footprint_x_paper_mm"]), float(r["footprint_y_paper_mm"])) for r in rows_out
                  if r.get("footprint_x_paper_mm") not in ("", None)]
        topdown = extract_ink_topdown(vpath, K, dist, Tcp, Tcp_ink, plane["sheet_mm"], contact_fids, np.array(touch), n_fr,
                                      picked_late_fids=picked)
    except Exception as exc:  # optional branch: never breaks the stroke result
        topdown = dict(error=f"{type(exc).__name__}: {exc}")
    if topdown and "rows" in topdown:
        from .unicode_png import write_png
        write_png(out / "ink_mask_topdown_4px_per_mm.png", topdown["mask"])
        write_png(out / "sheet_final_topdown_4px_per_mm.png", topdown["final"])

    def _st(vals: Sequence[float]) -> Dict[str, Any]:
        a = np.asarray([v for v in vals if isinstance(v, (int, float)) and math.isfinite(v)], dtype=float)
        if not len(a):
            return dict(n=0)
        return dict(n=int(len(a)), med=round(float(np.median(a)), 3), p90=round(float(np.percentile(a, 90)), 3))

    def _cover(pts: np.ndarray, tol: float) -> Any:
        if ink_tree is None or not len(pts):
            return None
        pts = pts[np.isfinite(pts).all(1)]
        if not len(pts):
            return None
        back, _ = cKDTree(pts).query(ink_p[ink_ok])
        return round(100.0 * float((back <= tol).mean()), 2)

    obs_d = []
    if ink_tree is not None:
        for f in contact_ids:
            r = row_by_fid[f]
            if "observed_bristle_edge_x_paper_mm" in r:
                obs_d.append(float(ink_tree.query([r["observed_bristle_edge_x_paper_mm"], r["observed_bristle_edge_y_paper_mm"]])[0]))
    metrics = dict(
        paper_plane_reproj_px=round(plane["reproj_px"], 3), paper_plane_quality=plane["quality"],
        contact_frames=len(contact_ids), contact_segments=len(segs),
        axis_point_to_letter_path_mm=_st([float(ink_tree.query(c)[0]) for c in C] if ink_tree is not None else []),
        observed_bristle_edge_to_letter_path_mm=_st(obs_d),
        nib_bend_mm=_st(list(np.linalg.norm(off_s[np.isfinite(off_s).all(1)], axis=1))),
        nib_bend_raw_minus_smoothed_mm=_st(list(np.linalg.norm((off - off_s)[np.isfinite(off).all(1)], axis=1))),
        footprint_associated_pct=round(100.0 * float(np.isfinite(off).all(1).mean()), 2) if len(off) else 0.0,
        letter_path_covered_by_footprint_3mm_pct=_cover(foot, 3.0),
        letter_path_covered_by_axis_3mm_pct=_cover(C, 3.0),
        stroke_width_mm=_st(list(width_mm[np.isfinite(width_mm)])), stroke_width_source=width_src,
        tcp_height_contact_mm=_st([_f(row_by_fid[f]["tcp_height_mm"]) for f in contact_ids]),
        pen_tilt_contact_deg=_st([_f(row_by_fid[f]["pen_tilt_deg"]) for f in contact_ids]),
        letter_strokes=len(letter_info),
    )

    # ---- files
    def wcsv(p: Path, rows: List[Dict[str, Any]]) -> None:
        keys = list(dict.fromkeys(k for r in rows for k in r)) if rows else ["empty"]
        with p.open("w", encoding="utf-8-sig", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=keys)
            w.writeheader()
            w.writerows(rows)

    ink_out = [dict(stroke_id=r["stroke_id"], sample_idx=r["sample_idx"], reveal_frame_id=r.get("reveal_frame_id", ""),
                    u_px=r["u_px"], v_px=r["v_px"], x_paper_mm=_r(ink_p[i, 0]) if ink_ok[i] else "",
                    y_paper_mm=_r(ink_p[i, 1]) if ink_ok[i] else "", stroke_width_mm=_r(width_mm[i], 3),
                    stroke_width_px_image=r.get("stroke_width_px", ""))
               for i, r in enumerate(ink_rows)]
    wcsv(out / "pen_trajectory_on_paper.csv", rows_out)
    wcsv(out / "pen_curve_quintic.csv", curve_rows)
    wcsv(out / "letter_path_quintic.csv", letter_rows)
    wcsv(out / "ink_centerline_mm.csv", ink_out)
    if topdown and topdown.get("rows"):
        wcsv(out / "ink_centerline_topdown_mm.csv", topdown["rows"])
    plane_json = {k: v for k, v in plane.items() if k != "T_cam_paper"}
    plane_json["T_cam_paper"] = np.asarray(Tcp).round(9).tolist()
    man = dict(label=LABEL, run_dir=str(rd), video=str(vpath), pose_source=pose_src.name,
               sheet_size_mm_assumed=list(sheet_mm), paper_plane=plane_json, reference_frame_id=ref,
               intrinsics_source=cal.get("intrinsics_source", "SHIPPED_CALIBRATION"),
               calibration_status=cal.get("calibration_status", "PROVISIONAL_CALIBRATION"),
               bristle_length_mm_from_mechanics=round(bristle, 3), reveal_window_frames=list(reveal_window),
               segments=seg_info, letter_strokes=letter_info, metrics=metrics, max_curve_dev_mm=max_curve_dev_mm,
               ink_topdown=({k: v for k, v in topdown.items() if k not in ("rows", "mask", "final")} if topdown else None),
               notes=["Pen path = measured pose; never moved onto the ink.",
                      "Footprint = axis point + time-smoothed bend vector associated with ink laid in the reveal window (DERIVED from ink + pose).",
                      "Letter path and width come from the ink only; width measured on a rectified top-down mask.",
                      "Paper plane assumes the declared sheet size."])
    (out / "stroke_manifest.json").write_text(json.dumps(man, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    xlsx = write_stroke_excel(out / "stroke_trajectory.xlsx", rows_out, curve_rows, letter_rows, ink_out, plane_json, man)
    if write_overlay and last_img is not None:
        _overlay(last_img, K, dist, Tcp_ink, C, foot, letter_rows, out / "stroke_overlay.png")
    return dict(out_dir=str(out), xlsx=str(xlsx), metrics=metrics, segments=len(segs), paper_plane_reproj_px=plane["reproj_px"])


def write_stroke_excel(path: Path, rows, curve, letter, ink, plane, man) -> Path:
    from openpyxl import Workbook
    from openpyxl.styles import Font, PatternFill

    wb = Workbook()
    ws = wb.active
    ws.title = "SUMMARY"
    ws.append(["Mục", "Giá trị"])
    for c in ws[1]:
        c.font = Font(bold=True)
    for k, v in man["metrics"].items():
        ws.append([k, json.dumps(v, ensure_ascii=False) if isinstance(v, (dict, list)) else v])
    ws.append([])
    for note in man.get("notes", []):
        ws.append(["note", note])
    ws.column_dimensions["A"].width = 46
    ws.column_dimensions["B"].width = 80
    head_fill = PatternFill("solid", fgColor="DDEBF7")
    for title, data in (("PEN_TRAJECTORY", rows), ("PEN_CURVE_QUINTIC", curve), ("LETTER_PATH_QUINTIC", letter),
                        ("INK_CENTERLINE", ink)):
        ws = wb.create_sheet(title)
        if not data:
            ws.append(["(không có dữ liệu)"])
            continue
        keys = list(dict.fromkeys(k for r in data for k in r))
        ws.append(keys)
        for c in ws[1]:
            c.font = Font(bold=True)
            c.fill = head_fill
        for r in data:
            ws.append([r.get(k, "") for k in keys])
        ws.freeze_panes = "B2"
    ws = wb.create_sheet("PAPER_PLANE")
    for k, v in plane.items():
        ws.append([k, json.dumps(v, ensure_ascii=False, default=float) if isinstance(v, (list, dict)) else v])
    ws = wb.create_sheet("METADATA")
    for k, v in man.items():
        if k in ("paper_plane", "metrics"):
            continue
        ws.append([k, json.dumps(v, ensure_ascii=False, default=float) if isinstance(v, (list, dict)) else v])
    wb.save(path)
    return path


def _overlay(img: np.ndarray, K, dist, Tcp, axis_xy: np.ndarray, foot_xy: np.ndarray, letter, out_png: Path) -> None:
    img = img.copy()
    rv, _ = cv2.Rodrigues(Tcp[:3, :3])

    def proj(xy):
        xy = np.asarray(xy, dtype=np.float64).reshape(-1, 2)
        xy = xy[np.isfinite(xy).all(1)]
        if not len(xy):
            return np.zeros((0, 2), int)
        uv, _ = cv2.projectPoints(np.c_[xy, np.zeros(len(xy))], rv, Tcp[:3, 3], K, dist)
        return uv.reshape(-1, 2).round().astype(int)

    if letter:
        sids = [r["stroke_id"] for r in letter]
        uv = proj([[r["x_paper_mm"], r["y_paper_mm"]] for r in letter])
        for k in range(1, len(uv)):
            if sids[k] == sids[k - 1]:
                cv2.line(img, tuple(uv[k - 1]), tuple(uv[k]), (255, 200, 0), 2)
    for u, v in proj(axis_xy):
        cv2.circle(img, (int(u), int(v)), 2, (0, 0, 255), -1)
    for u, v in proj(foot_xy):
        cv2.circle(img, (int(u), int(v)), 2, (0, 200, 0), -1)
    cv2.putText(img, "cyan: letter path (ink)  red: pen axis on paper  green: footprint (axis+bend)", (20, 40),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 2)
    from .unicode_png import write_png
    write_png(out_png, img)
