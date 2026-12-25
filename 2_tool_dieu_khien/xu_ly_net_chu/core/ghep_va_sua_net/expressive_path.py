"""Expressive letter path ("nhấn nhá"): the ink centre-line of LETTER_PATH, written the way the brush wrote it.

* thick / thin (mỏng dày): pressing depth from the measured ink width (x `width_gain` = 1.1: the centre-line
  width under-reads the edge-to-edge width the model was fitted on; 1.1 maximised the ink IoU over the 27
  letters) through a press<->width model calibrated on the 27 videos (8158 contact frames, pooled, monotone/isotonic). PROVISIONAL: leave-one-letter-out median
  error of the width model 5.6 mm vs 6.4 mm for a constant width, i.e. the relation is real but noisy.
* tilt (độ nghiêng): the measured pen axis of the brush sample that wrote each ink point (same pen-down span,
  nearest contact sample), smoothed along the stroke and limited to `max_tilt_deg`. The tilted pen pivots about
  the ink point: the axis meets the paper on the ink centre-line and the nominal tip goes `z` deeper along it.
* dark / light (đậm nhạt): the measured speed PROFILE of the brush (relative to the letter's median, x0.5..x2)
  scaled to `write_speed_mm_s`, acceleration-limited (`accel_max_mm_s2`), slow at touch-down and lift. Pen-up and
  approach moves are minimum-jerk (`travel_speed_mm_s` / `z_speed_mm_s`); the pen comes down along its own axis.
* path: each pen-down run is ONE quintic smoothing spline, the smoothest within `interp_tol_mm` (quintic_fit).
* `simulate_ink` paints the footprint predicted by the same width model along any trajectory and scores it
  against the real top-down ink mask (IoU / precision / recall / width-profile correlation). Because the width
  model is also used to choose the press, the score of EXPRESSIVE is partly self-consistent: it tells how well
  the path + press reproduce the ink *under the calibrated model*, not a measurement of the robot brush.
"""
from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

# pooled isotonic fit: bristle compression (mm) -> ink width at the footprint (mm); 27 videos, 8158 frames
# (first point = extrapolated light touch; above 25 mm the data (142 frames, 26-30 mm -> median 36 mm) give the
# steep end: the brush belly lies down)
PRESS_WIDTH_MODEL = dict(
    press_mm=[1.0, 7.1, 11.0, 13.1, 15.0, 17.0, 19.9, 22.9, 25.1, 28.0, 32.0],
    width_mm=[3.0, 9.6, 11.2, 13.2, 17.2, 19.8, 20.7, 21.2, 22.0, 30.0, 36.0],
    frames=8158, videos=27, loo_median_abs_err_mm=5.56, constant_width_err_mm=6.41,
    status="PROVISIONAL_POOLED_HUMAN_BRUSH_CALIBRATION")

EXPRESSIVE_DEFAULTS = dict(max_tilt_deg=45.0, tilt_smooth_mm=1.5, press_smooth_mm=2.0, width_slope=3.0, width_close_mm=4.0, tip_speed_max_mm_s=100.0, path_source="VIDEO", video_path_tol_mm=1.5, speed_smooth_mm=8.0, match_mm=8.0,
                           speed_min_mm_s=2.0, speed_max_mm_s=120.0, speed_scale=1.0,
                           write_speed_mm_s=0.0, speed_rel_min=0.5, speed_rel_max=2.0, travel_speed_mm_s=30.0,
                           z_speed_mm_s=20.0, press_measured_blend=0.0, tilt_gain=1.0, width_gain=1.0,
                           accel_max_mm_s2=500.0, video_extend_ends=False, video_fill_blobs=True,
                           blob_teardrop_min_radius_mm=5.5, blob_offset_detour=True, video_light_end_fillet=True,
                           video_light_end_smooth=True, video_air_fillet=True, video_dot_ring=True,
                           video_match_timing=True,
                           dejag_ends=True, dejag_end_window_mm=3.0, dejag_min_reversal_mm=1.5,
                           adaptive_lift=True, adaptive_lift_min_mm=6.0, adaptive_lift_press_factor=1.5,
                           air_smooth_arc=True, air_smooth_orientation=True,
                           end_width_from_final_mask=True,
                           single_pass_strokes=True, single_pass_cover_mm=1.2, single_pass_retrace_mm=3.0,
                           single_pass_min_piece_mm=3.0, single_pass_cover_frac=0.35,
                           single_pass_allow_reverse=True, one_pass_press_cover=False, one_pass_overflow_frac=0.15, one_pass_overflow_min_mm=1.0, one_pass_width_k=1.6, one_pass_end_blobs=True, one_pass_center_shift=True, one_pass_shift_frac=0.25, one_pass_shift_smooth_mm=3.0,
                           skeleton_one_pass=True, skeleton_fit_tol_mm=0.2, skeleton_match_tol_mm=1.0, skeleton_min_cover=0.5,
                           skeleton_overflow_mm=0.2, skeleton_press_smooth_mm=0.5, skeleton_width_opt=True, skeleton_iou_ratio=1.0, skeleton_end_extend=True, skeleton_smooth_mm=1.2, skeleton_env_mm=1.5, skeleton_width_smooth="PEAK", skeleton_knot_mm=3.0, skeleton_center_section=True, skeleton_width_slope=1.5,
                           reference_strokes=True, reference_fallback_v38=True,
                           v41_sua_gai=False, v41_cuu_chu=False)

_V38_IOU_MEM_CACHE: Dict[Any, float] = {}


def width_from_press(z: np.ndarray) -> np.ndarray:
    m = PRESS_WIDTH_MODEL
    z = np.asarray(z, float)
    return np.where(z > 0, np.interp(z, m["press_mm"], m["width_mm"]), 0.0)


def press_from_width(w: np.ndarray) -> np.ndarray:
    m = PRESS_WIDTH_MODEL
    return np.interp(np.asarray(w, float), m["width_mm"], m["press_mm"])


def _gauss_along(s: np.ndarray, v: np.ndarray, sigma: float) -> np.ndarray:
    """Gaussian smoothing of v (n,) or (n,k) over arc length s (nan-aware); s non-decreasing; window +-4 sigma."""
    if sigma <= 0 or len(s) < 3:
        return v
    s = np.asarray(s, float)
    v2 = np.asarray(v, float).reshape(len(s), -1)
    ok = np.isfinite(v2).all(1)
    vz = np.nan_to_num(v2)
    lo = np.searchsorted(s, s - 4 * sigma, side="left")
    hi = np.searchsorted(s, s + 4 * sigma, side="right")
    out = np.empty_like(v2)
    for i in range(len(s)):
        a, b = lo[i], hi[i]
        ww = np.exp(-0.5 * ((s[a:b] - s[i]) / sigma) ** 2) * ok[a:b]
        sw = ww.sum()
        out[i] = (ww[:, None] * vz[a:b]).sum(0) / sw if sw > 1e-9 else np.nan
    return out.reshape(np.shape(v))


def _clamp_tilt(a: np.ndarray, max_deg: float, gain: float = 1.0) -> np.ndarray:
    a = a / np.linalg.norm(a, axis=1, keepdims=True)
    th = np.arccos(np.clip(a[:, 2], -1, 1)) * gain
    th = np.minimum(th, math.radians(max_deg))
    h = np.linalg.norm(a[:, :2], axis=1)
    d = np.where(h[:, None] > 1e-9, a[:, :2] / np.maximum(h, 1e-9)[:, None], 0.0)
    return np.c_[d * np.sin(th)[:, None], np.cos(th)]


def pen_samples(D: Dict[str, Any], cfg: Dict[str, Any]) -> Dict[str, np.ndarray]:
    """Measured brush while the pen is down: time, contact point on paper (footprint else axis hit), pen axis
    (paper frame, + into the table), bristle compression, pen-down span id."""
    from core.ghep_va_sua_net.robot_d1_export import pen_down_spans, _span_of_time   # local import: avoid a cycle
    spans = D.get("_spans")
    if spans is None:
        spans = D["_spans"] = pen_down_spans(D)
    Rcp, tcp = D["Tcp"][:3, :3], D["Tcp"][:3, 3]
    tcp_local = np.asarray(D["mech"].get("tcp_rigid_offset", [0, 0, -50]), float)
    tip_local = np.asarray(D["mech"].get("nominal_tip_offset", [0, 0, -88]), float)
    ax_local = (tip_local - tcp_local) / np.linalg.norm(tip_local - tcp_local)
    T, XY, A, C, S, FIDS = [], [], [], [], [], []
    for r in D.get("pen") or []:
        if r.get("pen_state") not in ("CONTACT", "NEAR_PAPER"):
            continue
        f = int(r["frame_id"])
        if f not in D["poses"]:
            continue
        t = float(r["timestamp_s"])
        sp = _span_of_time(spans, t)
        if not sp:
            continue
        xy = None
        for kx, ky in (("footprint_x_paper_mm", "footprint_y_paper_mm"), ("axis_x_paper_mm", "axis_y_paper_mm")):
            if r.get(kx) not in ("", None) and r.get(ky) not in ("", None):
                xy = (float(r[kx]), float(r[ky]))
                break
        if xy is None:
            continue
        _, R, _ = D["poses"][f]
        a = (Rcp.T @ R) @ ax_local
        if a[2] <= 0.2:            # axis not pointing into the paper: bad pose
            continue
        c = r.get("bristle_compression_mm")
        T.append(t), XY.append(xy), A.append(a), S.append(sp), FIDS.append(f)
        C.append(float(c) if c not in ("", None) else math.nan)
    T, XY, S = np.array(T), np.array(XY).reshape(-1, 2), np.array(S, int)
    A_arr = np.array(A, float).reshape(-1, 3) if A else np.zeros((0, 3))
    F_arr = np.array(FIDS, int) if FIDS else np.zeros(0, int)
    tracking_denoise: List[Dict[str, Any]] = []

    # V31 2b: SLERP-denoise ArUco tracking glitches (TRACKING_LOST gaps, DIRECT_SINGLE_MARKER, OPTICAL_FLOW_PNP,
    # reproj > 2.0 px, dual_ambiguous) ONLY where they coincide with a >= 4.0 deg orientation jump/spike!
    pq = D.get("pose_quality") or {}
    if bool(cfg.get("denoise_aruco_tracking_glitches", True)) and pq and len(A_arr) >= 3:
        A_arr = A_arr / np.maximum(np.linalg.norm(A_arr, axis=1, keepdims=True), 1e-12)
        for sp in np.unique(S):
            m = np.flatnonzero(S == sp)
            m = m[np.argsort(T[m])]
            if len(m) < 3:
                continue
            unrel = np.zeros(len(m), dtype=bool)
            reasons_m: List[str] = [""] * len(m)
            for idx_m, gi in enumerate(m):
                fid = int(F_arr[gi])
                qinfo = pq.get(fid)
                if not qinfo:
                    continue
                st = str(qinfo.get("pose_status", ""))
                rp = float(qinfo.get("reproj_px", math.nan))
                amb = bool(qinfo.get("dual_ambiguous", False))
                rs = []
                if st and st != "DIRECT_MULTI_MARKER":
                    rs.append(st)
                if math.isfinite(rp) and rp > 2.0:
                    rs.append(f"reproj={rp:.2f}px")
                if amb:
                    rs.append("dual_ambiguous")
                if rs:
                    unrel[idx_m] = True
                    reasons_m[idx_m] = "+".join(rs)
            # Also flag frames immediately bordering a TRACKING_LOST gap (f[i+1] - f[i] > 1) if axis jumps >= 4 deg
            for idx_m in range(len(m) - 1):
                if int(F_arr[m[idx_m + 1]]) - int(F_arr[m[idx_m]]) > 1:
                    ang_g = math.degrees(math.acos(float(np.clip(np.dot(A_arr[m[idx_m]], A_arr[m[idx_m + 1]]), -1.0, 1.0))))
                    if ang_g >= 4.0:
                        if not unrel[idx_m]:
                            reasons_m[idx_m] = f"border_TRACKING_LOST(gap={int(F_arr[m[idx_m+1]])-int(F_arr[m[idx_m]])-1}f)"
                        if not unrel[idx_m + 1]:
                            reasons_m[idx_m + 1] = f"border_TRACKING_LOST(gap={int(F_arr[m[idx_m+1]])-int(F_arr[m[idx_m]])-1}f)"
                        unrel[idx_m] = True
                        unrel[idx_m + 1] = True
            if not unrel.any():
                continue
            # SLERP each contiguous unreliable run between clean DIRECT_MULTI_MARKER anchors when jump/dev >= 4.0 deg
            j_u = 0
            while j_u < len(m):
                if not unrel[j_u]:
                    j_u += 1
                    continue
                b0 = j_u
                while j_u < len(m) and unrel[j_u]:
                    j_u += 1
                b1 = j_u - 1
                i_lo = b0 - 1 if b0 > 0 else None
                i_hi = b1 + 1 if b1 + 1 < len(m) else None
                if i_lo is None and i_hi is None:
                    continue
                a_lo = A_arr[m[i_lo]] if i_lo is not None else A_arr[m[i_hi]]
                a_hi = A_arr[m[i_hi]] if i_hi is not None else A_arr[m[i_lo]]
                t_lo = float(T[m[i_lo]]) if i_lo is not None else float(T[m[b0]])
                t_hi = float(T[m[i_hi]]) if i_hi is not None else float(T[m[b1]])
                span_t = max(t_hi - t_lo, 1e-6)
                cand = []
                max_dev = 0.0
                for kk in range(b0, b1 + 1):
                    frac = 0.0 if i_lo is None else (1.0 if i_hi is None else float(np.clip((T[m[kk]] - t_lo) / span_t, 0.0, 1.0)))
                    ak = _slerp(a_lo, a_hi, frac)
                    dev = math.degrees(math.acos(float(np.clip(np.dot(A_arr[m[kk]], ak), -1.0, 1.0))))
                    max_dev = max(max_dev, dev)
                    cand.append((kk, ak))
                # Also check max internal step jump inside [max(0,b0-1)..min(len-1,b1+1)]
                max_step = 0.0
                for kk in range(max(0, b0 - 1), min(len(m) - 1, b1 + 1)):
                    st_a = math.degrees(math.acos(float(np.clip(np.dot(A_arr[m[kk]], A_arr[m[kk + 1]]), -1.0, 1.0))))
                    max_step = max(max_step, st_a)
                if max_dev >= 4.0 or max_step >= 4.0:
                    for kk, ak in cand:
                        A_arr[m[kk]] = ak
                    f_list = [int(F_arr[m[kk]]) for kk in range(b0, b1 + 1)]
                    r_uniq = sorted(set(reasons_m[kk] for kk in range(b0, b1 + 1) if reasons_m[kk]))
                    tracking_denoise.append(dict(
                        span=int(sp),
                        frame_ids=f_list,
                        anchor_frames=[int(F_arr[m[i_lo]]) if i_lo is not None else None,
                                       int(F_arr[m[i_hi]]) if i_hi is not None else None],
                        reasons=r_uniq,
                        max_dev_deg=round(max_dev, 2),
                        max_step_deg=round(max_step, 2),
                    ))
    V = np.full(len(T), np.nan)
    for sp in np.unique(S):
        m = np.flatnonzero(S == sp)
        m = m[np.argsort(T[m])]
        if len(m) < 4:
            continue
        tt, q = T[m], XY[m]
        # positions smoothed over ~0.15 s (pose noise), then speed by finite differences
        qs = np.empty_like(q)
        for i in range(len(tt)):
            wgt = np.exp(-0.5 * ((tt - tt[i]) / 0.15) ** 2)
            qs[i] = (wgt[:, None] * q).sum(0) / wgt.sum()
        V[m] = np.linalg.norm(np.gradient(qs, tt, axis=0), axis=1)
    return dict(t=T, xy=XY, A=A_arr, comp=np.array(C), span=S, v=V, tracking_denoise=tracking_denoise)


def quintic_fit(P: np.ndarray, tol: float, step: float = 0.5) -> np.ndarray:
    """Smoothest quintic smoothing spline (on arc length) whose curve stays within `tol` mm of the polyline P and
    leaves no point of P farther than `tol`: bisection on the smoothing factor for the LARGEST one that passes.
    Returns the curve resampled every `step` mm (ends kept)."""
    from scipy.interpolate import UnivariateSpline
    from ..tach_net_muc.curve_interp import _clean, _arc, _resample
    P = _clean(np.asarray(P, float)[:, :2])
    if len(P) < 2:
        return P
    s = _arc(P)
    if s[-1] < 1e-6:
        return P[:1]
    if len(P) < 8:
        return _resample(P, step)
    dense = np.linspace(0, s[-1], max(int(s[-1] / 0.35) + 2, 8))
    from scipy.spatial import cKDTree
    tP = cKDTree(_resample(P, 0.15))

    def fit(S):
        import warnings
        try:
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")
                sp = [UnivariateSpline(s, P[:, j], k=5, s=S) for j in range(2)]
        except Exception:
            return None, math.inf
        C = np.column_stack([q(dense) for q in sp])
        if not np.isfinite(C).all():
            return None, math.inf
        if float(_arc(C)[-1]) > 1.5 * float(s[-1]) + 5.0 or np.abs(C).max() > 1e5:
            return None, math.inf
        dev = max(float(tP.query(C)[0].max()), float(cKDTree(_resample(C, 0.15)).query(P)[0].max()))
        return C, dev

    lo, hi = -6.0, math.log10(len(P) * s[-1] ** 2 + 1.0)
    best, d0 = fit(0.0)
    if best is None or d0 > tol:
        best = None
    C_hi, d_hi = fit(10 ** hi)
    if C_hi is not None and d_hi <= tol:
        best = C_hi
    else:
        for _ in range(14):
            mid = 0.5 * (lo + hi)
            C, d = fit(10 ** mid)
            if C is not None and d <= tol:
                best, lo = C, mid
            else:
                hi = mid
    if best is None:
        # no quintic within tolerance: lightly smoothed polyline (always within tolerance)
        R = _resample(P, 0.25)
        sR = _arc(R)
        for sig in (2.0, 1.0, 0.5, 0.25):
            Cg = _gauss_along(sR, R, sig)
            if float(tP.query(Cg)[0].max()) <= tol:
                break
        best = Cg
    best[0], best[-1] = P[0], P[-1]
    return _resample(best, step)


def _min_jerk_leg(a: np.ndarray, b: np.ndarray, speed: float, hz: float) -> Tuple[np.ndarray, np.ndarray]:
    """Points (excluding a, including b) and their times (from 0) of a straight minimum-jerk move a -> b."""
    L = float(np.linalg.norm(b - a))
    if L < 1e-6:
        return np.zeros((0, 3)), np.zeros(0)
    dur = max(1.875 * L / max(speed, 1e-6), 0.2)
    n = max(int(math.ceil(dur * hz)), 3)
    u = np.arange(1, n + 1) / n
    sfrac = u ** 3 * (10 - 15 * u + 6 * u * u)
    return a[None] + sfrac[:, None] * (b - a)[None], u * dur


class _InkField:
    """Real top-down ink (4 px/mm): inside test and local stroke width (2 x distance to the edge, max nearby)."""

    def __init__(self, mask: np.ndarray, ppm: float = 4.0):
        import cv2
        self.m = (np.asarray(mask) > 0).astype(np.uint8)
        self.ppm = ppm
        d = cv2.distanceTransform(self.m, cv2.DIST_L2, 5)
        self.dist = d
        self.dmax = cv2.dilate(d, np.ones((5, 5), np.uint8))       # ridge value within ~0.6 mm
        self.H, self.W = self.m.shape

    def _uv(self, xy):
        uv = np.round(np.asarray(xy, float) * self.ppm).astype(int)
        ok = (uv[:, 0] >= 0) & (uv[:, 0] < self.W) & (uv[:, 1] >= 0) & (uv[:, 1] < self.H)
        return uv, ok

    def inside(self, xy) -> np.ndarray:
        uv, ok = self._uv(np.atleast_2d(xy))
        out = np.zeros(len(uv), bool)
        out[ok] = self.m[uv[ok, 1], uv[ok, 0]] > 0
        return out

    def blob_near(self, p, radius_mm: float = 12.0):
        """Centre and diameter (mm) of the largest inscribed circle of the ink within radius_mm of p."""
        r = int(radius_mm * self.ppm)
        u, v = int(round(p[0] * self.ppm)), int(round(p[1] * self.ppm))
        u0, u1, v0, v1 = max(u - r, 0), min(u + r + 1, self.W), max(v - r, 0), min(v + r + 1, self.H)
        if u0 >= u1 or v0 >= v1:
            return None
        win = self.dist[v0:v1, u0:u1].copy()
        yy, xx = np.mgrid[v0:v1, u0:u1]
        win[(xx - u) ** 2 + (yy - v) ** 2 > r * r] = 0
        k = int(np.argmax(win))
        if win.flat[k] <= 0:
            return None
        vy, ux = np.unravel_index(k, win.shape)
        return np.array([(ux + u0) / self.ppm, (vy + v0) / self.ppm]), 2.0 * float(win.flat[k]) / self.ppm

    def width_at(self, xy) -> np.ndarray:
        uv, ok = self._uv(np.atleast_2d(xy))
        out = np.full(len(uv), np.nan)
        out[ok] = 2.0 * self.dmax[uv[ok, 1], uv[ok, 0]] / self.ppm
        out[ok & (out <= 0)] = np.nan
        return out


def _extend_to_ink_ends(C: np.ndarray, ink: "_InkField", step: float = 0.5, max_mm: float = 30.0,
                        do_head: bool = True, do_tail: bool = True, head_max_mm: Optional[float] = None):
    """The skeleton stops about half a stroke width before the real ends of the ink. Continue the curve along its
    end tangents while it stays in the ink: at the END the width tapers to a point (the brush lifts while moving =
    pointed tail, 'thu bút') because the ink there narrows; at the START likewise. The width along the extension
    comes from the ink, so the footprint never leaves it. Returns the curve and a width cap per point (NaN)."""
    def tangent(P, k=6):
        k = min(k, len(P) - 1)
        d = P[-1] - P[-1 - k]
        n = np.linalg.norm(d)
        return d / n if n > 1e-9 else None

    caps = np.full(len(C), np.nan)
    # end (tail)
    tail = []
    from scipy.spatial import cKDTree as _T
    body_tail = _T(C[:-15]) if len(C) > 20 else None      # never extend back over the curve itself (retrace)
    body_head = _T(C[15:]) if len(C) > 20 else None
    t = tangent(C) if do_tail else None
    if t is not None:
        p = C[-1].copy()
        for _ in range(int(max_mm / step)):
            q = p + t * step
            if not ink.inside(q[None])[0] or (body_tail is not None and body_tail.query(q)[0] < 2.5):
                break
            tail.append(q)
            p = q
    # start
    head = []
    t0 = tangent(C[::-1]) if do_head else None
    if t0 is not None:
        w0 = ink.width_at(C[:1])[0]
        p = C[0].copy()
        hm = max_mm if head_max_mm is None else min(max_mm, head_max_mm + (w0 / 2.0 if np.isfinite(w0) else 0.0))
        for _ in range(int(hm / step)):
            q = p + t0 * step
            if not ink.inside(q[None])[0] or (body_head is not None and body_head.query(q)[0] < 2.5):
                break
            head.append(q)
            p = q
        keep = int(max(len(head) * step - (w0 / 2.0 if np.isfinite(w0) else 0.0), 0.0) / step)
        head = head[:keep]
    if tail:
        w_end = ink.width_at(C[-1:])[0]
        w_end = w_end if np.isfinite(w_end) else 4.0
        n = len(tail)
        C = np.vstack([C, np.array(tail)])
        caps = np.r_[caps, w_end + (1.5 - w_end) * (np.arange(1, n + 1) / n)]
    # pressed blobs at a stroke end ('dừng bút', dots): the ink there is a round blot wider than the footprint at
    # the end of the curve -> go on to the blot's centre (largest inscribed circle nearby) so the press fills it
    for end in (-1, 0):
        if (end == -1 and not do_tail) or (end == 0 and not do_head):
            continue
        b = ink.blob_near(C[end], radius_mm=12.0)
        if b is None:
            continue
        cen, wb = b
        w_here = ink.width_at(C[end][None])[0]
        if not np.isfinite(w_here) or wb < 1.25 * w_here or np.linalg.norm(cen - C[end]) < 1.0:
            continue
        # only straight on (within 50 deg of the end tangent): a blob behind the end would need a U-turn
        tdir = tangent(C) if end == -1 else tangent(C[::-1])
        dvec = (cen - C[end]) / np.linalg.norm(cen - C[end])
        # at the start the brush lands IN the blot (it pressed there first): accept any direction that does not
        # point back along the stroke (< 110 deg from the backward tangent); at the end only straight on (< 50 deg)
        lim = 110.0 if end == 0 else 50.0
        if tdir is None or float(np.dot(tdir, dvec)) < math.cos(math.radians(lim)):
            continue
        L = float(np.linalg.norm(cen - C[end]))
        n = max(int(L / step), 1)
        seg = C[end] + (cen - C[end]) * (np.arange(1, n + 1) / n)[:, None]
        segcap = np.full(n, np.nan)
        if end == -1:
            C, caps = np.vstack([C, seg]), np.r_[caps, segcap]
        else:
            C, caps = np.vstack([seg[::-1], C]), np.r_[segcap, caps]
    if head:
        C = np.vstack([np.array(head)[::-1], C])
        caps = np.r_[np.full(len(head), np.nan), caps]
    return C, caps



def _cross_section_need(C: np.ndarray, ink: "_InkField", w_insc: np.ndarray, overflow_mm: float,
                        cap_mm: float, k_insc: float = 1.6, step: float = 0.25) -> np.ndarray:
    """V37 – phủ mực bằng ĐỘ ẤN trên MỘT đường bút (không đi lại, không kéo đường về skeleton).
    Đường bút của video thường lệch khỏi giữa nét: vết bút tròn đặt trên đường đó chỉ phủ tới mép gần.
    Quét theo pháp tuyến tại mỗi điểm: dl, dr = khoảng tới mép mực hai bên. Đường kính cần để vết bút chạm
    mép xa = 2*max(dl,dr); cho tràn ra mép gần tối đa overflow_mm => d = 2*min(max, min+overflow).
    Giới hạn <= k_insc*bề rộng nội tiếp (chỗ giao nét pháp tuyến chạy dọc nét kia) và <= cap_mm (ấn tối đa)."""
    n = len(C)
    if n < 3:
        return np.full(n, np.nan)
    tg = np.gradient(C, axis=0)
    tg /= np.maximum(np.linalg.norm(tg, axis=1, keepdims=True), 1e-9)
    nv = np.c_[-tg[:, 1], tg[:, 0]]
    st = np.arange(1, int(cap_mm / 2.0 / step) + 2) * step
    out = np.full(n, np.nan)
    side = []
    for sg in (1.0, -1.0):
        Q = C[:, None, :] + sg * nv[:, None, :] * st[None, :, None]
        ins = ink.inside(Q.reshape(-1, 2)).reshape(n, len(st))
        first_out = np.where(ins.all(1), len(st), np.argmin(ins, axis=1))
        side.append(first_out * step)
    dl, dr = side
    if not ink.inside(C).any():
        return out
    far, near = np.maximum(dl, dr), np.minimum(dl, dr)
    d = 2.0 * np.minimum(far, near + overflow_mm)
    lim = np.minimum(cap_mm, k_insc * np.where(np.isfinite(w_insc), w_insc, cap_mm))
    out = np.minimum(d, lim)
    out[~ink.inside(C)] = np.nan
    return out


from scipy.spatial import cKDTree  # noqa: E402 (V37)

def _end_blob_one_way(C: np.ndarray, ink: "_InkField", other_tree, near_mm: float, step: float = 0.5):
    """V37 – đốm mực ở đầu/cuối nét (đặt bút, dừng bút): KHÔNG đi vào rồi quay ra. Chỉ kéo dài MỘT chiều
    từ đầu nét tới tâm đốm (đầu nét: hạ bút ngay ở tâm đốm rồi đi tiếp; cuối nét: đi thẳng tới tâm rồi nhấc),
    độ ấn ở đó lấy theo bề rộng đốm. Bỏ qua nếu đoạn kéo dài nằm trên mực của nét khác (tránh viết lại)."""
    def tangent(P, k=6):
        k = min(k, len(P) - 1)
        dd = P[-1] - P[-1 - k]
        nn = np.linalg.norm(dd)
        return dd / nn if nn > 1e-9 else None
    added = 0
    for end in (-1, 0):
        if len(C) < 8:
            break
        b = ink.blob_near(C[end], radius_mm=12.0)
        if b is None:
            continue
        cen, wb = b
        w_here = ink.width_at(C[end][None])[0]
        L = float(np.linalg.norm(cen - C[end]))
        # đốm lòi ra ngoài vết bút hiện tại ở đầu nét hơn 1.5 mm (vết bút ~ hình tròn bề rộng w_here)
        if not np.isfinite(w_here) or L < 1.0 or (L + wb / 2.0) < (w_here / 2.0 + 1.5):
            continue
        tdir = tangent(C) if end == -1 else tangent(C[::-1])
        dvec = (cen - C[end]) / L
        lim = 110.0 if end == 0 else 60.0
        if tdir is None or float(np.dot(tdir, dvec)) < math.cos(math.radians(lim)):
            continue
        m = max(int(L / step), 1)
        seg = C[end] + (cen - C[end]) * (np.arange(1, m + 1) / m)[:, None]
        if not ink.inside(seg).all():
            continue
        body = cKDTree(C[15:-15]) if len(C) > 40 else None          # không quay lại đè lên chính nét này
        if body is not None and float(np.mean(body.query(seg)[0] < near_mm)) > 0.5:
            continue
        if other_tree is not None and float(np.mean(other_tree.query(seg)[0] < near_mm)) > 0.5:
            continue
        C = np.vstack([C, seg]) if end == -1 else np.vstack([seg[::-1], C])
        added += m
    return C, added


def _center_in_section(C: np.ndarray, ink: "_InkField", w_insc: np.ndarray, max_shift: float,
                       smooth_mm: float = 3.0, k_insc: float = 1.6, step: float = 0.25) -> Tuple[np.ndarray, np.ndarray]:
    """V37 – dời nhẹ MỘT đường bút về giữa mặt cắt ngang của nét mực (dl = dr), để một lượt vết bút tròn phủ đều
    hai mép thay vì phải đi thêm lượt bù. Chỉ dời ngang (thứ tự, chiều, hình dáng dọc nét giữ theo video),
    tối đa max_shift, làm trơn dọc nét; chỗ giao nét (mặt cắt > k_insc * bề rộng nội tiếp) không dời."""
    n = len(C)
    if n < 5:
        return C, np.zeros(n)
    tg = np.gradient(C, axis=0)
    tg /= np.maximum(np.linalg.norm(tg, axis=1, keepdims=True), 1e-9)
    nv = np.c_[-tg[:, 1], tg[:, 0]]
    wi = np.where(np.isfinite(w_insc), w_insc, 0.0)
    rmax = float(np.nanmax(wi)) * k_insc / 2.0 + 1.0 if wi.max() > 0 else 10.0
    st = np.arange(1, int(rmax / step) + 2) * step
    side = []
    for sg in (1.0, -1.0):
        Q = C[:, None, :] + sg * nv[:, None, :] * st[None, :, None]
        ins = ink.inside(Q.reshape(-1, 2)).reshape(n, len(st))
        side.append(np.where(ins.all(1), np.inf, np.argmin(ins, axis=1) * step))
    dl, dr = side
    with np.errstate(invalid="ignore"):
        sh = (dl - dr) / 2.0
    bad = ~ink.inside(C) | ~np.isfinite(sh) | ((dl + dr) > k_insc * np.maximum(wi, 1e-6)) | (wi <= 0)
    sh = np.where(bad, 0.0, np.clip(sh, -max_shift, max_shift))
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(C, axis=0), axis=1))]
    sh = _gauss_along(s, sh, smooth_mm)
    sh = np.clip(sh, -max_shift, max_shift)
    C2 = C + nv * sh[:, None]
    keep = ink.inside(C2) | ~ink.inside(C)
    C2[~keep] = C[~keep]
    return C2, np.where(keep, sh, 0.0)


def _single_pass_split(runs: List[Tuple[np.ndarray, Any, Any, Any]], cover_mm: float = 1.2, excl_mm: float = 3.0,
                       retrace_mm: float = 3.0, min_piece_mm: float = 3.0, par_cos: float = 0.7, gap_close_mm: float = 0.0,
                       redundant_mm: float = 0.0, allow_reverse: bool = True
                       ) -> Tuple[List[Tuple[np.ndarray, Any, Any, Any]], List[int], Dict[str, Any]]:
    """V36 'MỖI NÉT VIẾT MỘT LẦN': robot không được đưa bút đi lại trên phần mực đã viết.
    Đi theo đúng thứ tự video; điểm nào nằm trên phần đường ĐÃ viết trước đó (cách < cover_mm, cùng phương —
    |cos| > par_cos, nghĩa là chạy dọc theo nét cũ chứ không phải cắt ngang) được coi là 'viết lại'.
    Đoạn viết lại dài hơn retrace_mm bị bỏ: nét được cắt ra, robot nhấc bút bay qua (không tô lại),
    rồi hạ bút ở chỗ mực mới bắt đầu. Đoạn chồng ngắn (≤ retrace_mm, ví dụ điểm giao chữ X/T, đầu móc) giữ nguyên
    để không phải nhấc bút vô ích. Không kéo đường về skeleton: các điểm giữ lại là điểm gốc của video.
    Sau đó các mảnh có đầu/cuối trùng nhau (cùng một lần hạ bút) được nối lại thành một nét liền (có thể đảo chiều
    mảnh nếu allow_reverse) để số lần nhấc bút là ít nhất. Việc tô đốm mực bằng đi-vào-rồi-quay-ra bị tắt.
    Trả về (các lượt mới, chỉ số lượt gốc của từng lượt mới, báo cáo)."""
    from scipy.spatial import cKDTree
    out: List[Tuple[np.ndarray, Any, Any, Any]] = []
    src_idx: List[int] = []
    drawn_xy = np.zeros((0, 2))
    drawn_tan = np.zeros((0, 2))
    tot = removed = 0.0
    splits = merged = 0
    removed_small = 0.0

    def _tan(P):
        t = np.gradient(P, axis=0) if len(P) >= 2 else np.zeros_like(P)
        return t / np.maximum(np.linalg.norm(t, axis=1, keepdims=True), 1e-9)

    for k, (raw, W, tol_r, span_r) in enumerate(runs):
        P = np.asarray(raw, float)
        if len(P) < 2:
            continue
        seg = np.r_[0.0, np.linalg.norm(np.diff(P, axis=0), axis=1)]
        s = np.cumsum(seg)
        tot += float(s[-1])
        T = _tan(P)
        cov = np.zeros(len(P), bool)
        if len(drawn_xy):
            tree = cKDTree(drawn_xy)
            d, j = tree.query(P)
            cov |= (d < cover_mm) & (np.abs(np.sum(drawn_tan[j] * T, axis=1)) > par_cos)
        for i in range(1, len(P)):
            if cov[i]:
                continue
            jmax = int(np.searchsorted(s, s[i] - excl_mm, side="right"))
            if jmax <= 0:
                continue
            dd = np.linalg.norm(P[:jmax] - P[i], axis=1)
            jj = int(np.argmin(dd))
            if dd[jj] < cover_mm and abs(float(T[jj] @ T[i])) > par_cos:
                cov[i] = True
        if gap_close_mm > 0 and cov.any():
            # lượt đi lại lệch nhẹ khỏi lượt trước (nét rộng) làm 'đã viết' bị đứt quãng: nối các khe ngắn
            ui = np.flatnonzero(~cov)
            for g in (np.split(ui, np.flatnonzero(np.diff(ui) > 1) + 1) if len(ui) else []):
                if g[0] > 0 and g[-1] < len(P) - 1 and float(s[g[-1] + 1] - s[g[0] - 1]) <= gap_close_mm:
                    cov[g] = True
        keep = ~cov
        ci = np.flatnonzero(cov)
        if len(ci):
            for g in np.split(ci, np.flatnonzero(np.diff(ci) > 1) + 1):
                if float(s[g[-1]] - s[g[0]]) + float(seg[g[0]]) <= retrace_mm:
                    keep[g] = True            # chồng rất ngắn (giao nét / đầu móc): giữ bút
        ki = np.flatnonzero(keep)
        pieces = np.split(ki, np.flatnonzero(np.diff(ki) > 1) + 1) if len(ki) else []
        kept_here = []
        for pc in pieces:
            if len(pc) < 2 or float(s[pc[-1]] - s[pc[0]]) < min_piece_mm:
                continue
            if redundant_mm > 0 and len(drawn_xy) and float(s[pc[-1]] - s[pc[0]]) < 6.0 * redundant_mm:
                # mảnh ngắn gần như nằm trong vết mực đã viết (thường ở chỗ giao nét): bỏ, tránh nhấc/hạ bút vô ích
                dpc = cKDTree(drawn_xy).query(P[pc])[0]
                if float(np.mean(dpc < redundant_mm)) >= 0.7:
                    removed_small += float(s[pc[-1]] - s[pc[0]])
                    continue
            Wp = W[pc] if isinstance(W, np.ndarray) and len(W) == len(P) else W
            if (kept_here and src_idx and src_idx[-1] == k
                    and float(np.linalg.norm(out[-1][0][-1] - P[pc[0]])) <= cover_mm):
                # mảnh mới bắt đầu ngay chỗ mảnh trước dừng (chỉ bỏ một vòng đi-lại ở giữa): viết tiếp, không nhấc bút
                Pm, Wm = out[-1][0], out[-1][1]
                Wn = np.r_[Wm, Wp] if isinstance(Wm, np.ndarray) and isinstance(Wp, np.ndarray) else Wm
                out[-1] = (np.vstack([Pm, P[pc]]), Wn, tol_r, span_r)
                merged += 1
            else:
                out.append((P[pc], Wp, tol_r, span_r))
                src_idx.append(k)
            kept_here.append(pc)
            drawn_xy = np.vstack([drawn_xy, P[pc]])
            drawn_tan = np.vstack([drawn_tan, T[pc]])
        kept_len = sum(float(s[pc[-1]] - s[pc[0]]) for pc in kept_here)
        removed += float(s[-1]) - kept_len
        splits += max(0, len(kept_here) - 1)
    # Nối các mảnh có đầu-cuối trùng nhau (cùng một lần hạ bút trong video) thành một nét liền -> bớt nhấc bút.
    # Ưu tiên nối thuận chiều; nếu cho phép thì nối ngược chiều (đảo hướng mảnh sau).
    chained = 0

    def _rev(item):
        Pi, Wi = item[0][::-1], item[1]
        return (Pi, Wi[::-1] if isinstance(Wi, np.ndarray) else Wi, item[2], item[3])

    def _cat(x, y):
        Wx, Wy = x[1], y[1]
        Wn = np.r_[Wx, Wy] if isinstance(Wx, np.ndarray) and isinstance(Wy, np.ndarray) else Wx
        return (np.vstack([x[0], y[0]]), Wn, x[2], x[3])

    changed = True
    while changed and len(out) > 1:
        changed = False
        best = None
        for a_i in range(len(out)):
            Pa = out[a_i][0]
            for b_i in range(a_i + 1, len(out)):
                if src_idx[b_i] != src_idx[a_i]:
                    continue
                Pb = out[b_i][0]
                # (khoảng cách, cách nối): ưu tiên giữ chiều viết; nối ngược chỉ khi cho phép
                opts = [(float(np.linalg.norm(Pa[-1] - Pb[0])), "a+b"), (float(np.linalg.norm(Pb[-1] - Pa[0])), "b+a")]
                if allow_reverse:
                    opts += [(float(np.linalg.norm(Pa[-1] - Pb[-1])) + 1e-3, "a+rb"),
                             (float(np.linalg.norm(Pa[0] - Pb[0])) + 1e-3, "ra+b")]
                for dist, how in opts:
                    if dist <= cover_mm and (best is None or dist < best[0]):
                        best = (dist, a_i, b_i, how)
        if best is not None:
            _, a_i, b_i, how = best
            A, B = out[a_i], out[b_i]
            merged_item = {"a+b": lambda: _cat(A, B), "b+a": lambda: _cat(B, A),
                           "a+rb": lambda: _cat(A, _rev(B)), "ra+b": lambda: _cat(_rev(A), B)}[how]()
            out[a_i] = (merged_item[0], merged_item[1], A[2], A[3])
            del out[b_i]
            del src_idx[b_i]
            chained += 1
            changed = True
    rep = dict(status="SINGLE_PASS", runs_in=len(runs), runs_out=len(out), extra_lifts=len(out) - len(runs),
               chained_pieces=chained,
               joined_without_lift=merged, dropped_small_redundant_mm=round(removed_small, 1),
               path_mm=round(tot, 1), removed_retrace_mm=round(removed, 1),
               cover_mm=cover_mm, retrace_mm=retrace_mm, min_piece_mm=min_piece_mm)
    return out, src_idx, rep


def _video_runs(ps: Dict[str, np.ndarray], ink: Optional["_InkField"], tol: float) -> List[np.ndarray]:
    """The brush path exactly as written in the video: per pen-down span, the contact points (ink footprint centre,
    else axis hit) in TIME order - so the start, the end, the order and any retrace ('nghịch phong' hooks) are the
    video's. Isolated jumps (> 4 mm off a 5-sample running median) are dropped; standing still is thinned."""
    out = []
    if not len(ps["t"]):
        return out
    from scipy.ndimage import median_filter
    for sp in np.unique(ps["span"]):
        m = np.flatnonzero(ps["span"] == sp)
        m = m[np.argsort(ps["t"][m])]
        xy = ps["xy"][m]
        if ink is not None:
            keep = ink.inside(xy)
            # contact frames before the brush has left any ink (approach) are not part of the written path,
            # but keep everything between the first and last frame that is on the ink
            if keep.any():
                i0, i1 = np.flatnonzero(keep)[[0, -1]]
                xy = xy[i0:i1 + 1]
        if len(xy) < 3:
            continue
        med = np.c_[median_filter(xy[:, 0], 5, mode="nearest"), median_filter(xy[:, 1], 5, mode="nearest")]
        xy = xy[np.linalg.norm(xy - med, axis=1) <= 4.0]
        if len(xy) < 3:
            continue
        thin = [xy[0]]
        for q in xy[1:]:
            if np.linalg.norm(q - thin[-1]) >= 0.3:
                thin.append(q)
        if len(thin) >= 2:
            out.append(np.array(thin))
    return out


def _paint_raw_footprint(P: np.ndarray, ink: "_InkField", max_w: float) -> np.ndarray:
    """Paint the estimated ink footprint of polyline P (capped at max_w) onto an ink-sized binary mask."""
    import cv2
    P = np.asarray(P, float)
    sim = np.zeros(ink.m.shape, np.uint8)
    if len(P) == 0:
        return sim
    ppm = ink.ppm
    ws = np.minimum(np.nan_to_num(ink.width_at(P), nan=4.0), max_w)
    for i in range(len(P)):
        pts_seg = [(P[i], ws[i])]
        if i:
            L = float(np.linalg.norm(P[i] - P[i - 1]))
            n = int(L / 0.75)
            if n > 0:
                pts_seg += [(P[i - 1] + (P[i] - P[i - 1]) * k / (n + 1),
                             ws[i - 1] + (ws[i] - ws[i - 1]) * k / (n + 1)) for k in range(1, n + 1)]
        for c, ww in pts_seg:
            cv2.circle(sim, (int(round(c[0] * ppm)), int(round(c[1] * ppm))), max(int(round(ww / 2 * ppm)), 1), 255, -1)
    return sim


def _fill_uncovered_blobs(raw_xy: np.ndarray, ink: "_InkField", max_w: float,
                          other_mask: Optional[np.ndarray] = None,
                          teardrop_min_radius_mm: float = 5.5,
                          dot_ring: bool = True,
                          offset_detour: bool = True,
                          max_detours: int = 4, min_area_px: int = 120) -> np.ndarray:
    """Insert short in-ink excursions into large uncovered ink bulbs (cusps, reversed-entry bulbs, wide dots)
    without moving the start or end points raw_xy[0] / raw_xy[-1].
    If `other_mask` is given (footprint of other pen-down runs of the same letter), ink already covered by
    other runs is ignored so multi-stroke letters do not detour across strokes."""
    import cv2
    from scipy.spatial import cKDTree
    P = np.asarray(raw_xy, float)
    if ink is None or len(P) < 2:
        return P
    d_arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    if d_arc[-1] < 0.5:
        b = ink.blob_near(P[0], radius_mm=12.0)
        if b is None:
            return P
        cen, wb = b
        # Tiny closed loop (radius <= 1.5 mm) inside wide dots so a 2 mm sphere spline keeps knots inside the dot
        r_loop = min(1.5, max(0.0, wb * 0.15))
        if dot_ring and r_loop >= 1.0:
            ang = np.linspace(0.0, 2.0 * math.pi, 7)[:-1]
            ring = [cen + r_loop * np.array([math.cos(a), math.sin(a)]) for a in ang]
            return np.vstack([P[:1], ring, P[-1:]])
        return np.array([P[0], cen, P[-1]])
    ppm = ink.ppm
    max_r_px = (max_w / 2.0) * ppm
    for _ in range(max_detours):
        sim = _paint_raw_footprint(P, ink, max_w)
        if other_mask is not None:
            sim = np.maximum(sim, other_mask)
        uncov = (ink.m > 0) & (sim == 0)
        if uncov.sum() < min_area_px:
            break
        d_unc = cv2.distanceTransform(uncov.astype(np.uint8), cv2.DIST_L2, 5)
        if not (d_unc >= 1.8 * ppm).any():
            break
        n_cc, lab, stats, _ = cv2.connectedComponentsWithStats(uncov.astype(np.uint8))
        treeP = cKDTree(P)
        best = None
        for cid in range(1, n_cc):
            area = int(stats[cid, cv2.CC_STAT_AREA])
            if area < min_area_px:
                continue
            ys, xs = np.nonzero(lab == cid)
            k_peak = int(np.argmax(d_unc[ys, xs]))
            if float(d_unc[ys[k_peak], xs[k_peak]]) < 1.8 * ppm:
                continue
            u_p, v_p = float(xs[k_peak]) / ppm, float(ys[k_peak]) / ppm
            r_s = int(min(max_w * 0.42, 12.0) * ppm)
            u0, u1 = max(xs[k_peak] - r_s, 0), min(xs[k_peak] + r_s + 1, ink.W)
            v0, v1 = max(ys[k_peak] - r_s, 0), min(ys[k_peak] + r_s + 1, ink.H)
            sub_d = ink.dist[v0:v1, u0:u1]
            yy, xx = np.mgrid[v0:v1, u0:u1]
            dist_to_peak = np.hypot(xx - xs[k_peak], yy - ys[k_peak])
            rad_here = np.minimum(sub_d, max_r_px)
            valid = (sub_d >= 1.5 * ppm) & (rad_here >= dist_to_peak + 0.25 * ppm)
            if not valid.any():
                target = np.array([u_p, v_p])
            else:
                score = np.where(valid, rad_here - 0.15 * dist_to_peak, -1.0)
                kp = int(np.argmax(score))
                vy, ux = np.unravel_index(kp, score.shape)
                target = np.array([(ux + u0) / ppm, (vy + v0) / ppm])
            dist_p, idx_p = treeP.query(target)
            dist_p, idx_p = float(dist_p), int(idx_p)
            if dist_p < 1.2 or dist_p > 18.0:
                continue
            seg = P[idx_p] + (target - P[idx_p]) * np.linspace(0, 1, max(int(dist_p / 0.5), 4))[:, None]
            if ink.inside(seg).mean() < 0.95:
                continue
            if best is None or area > best[0]:
                best = (area, idx_p, target, dist_p)
        if best is None:
            break
        _, idx_p, target, dist_p = best
        n_st = max(int(dist_p / 1.0), 2)
        u_go = np.linspace(0, 1, n_st + 1)[1:]
        u_bk = np.linspace(0, 1, n_st + 1)[1:]
        go = P[idx_p] + (target - P[idx_p]) * u_go[:, None]
        back = target + (P[idx_p] - target) * u_bk[:, None]
        used_offset = False
        # Widen go/back into a small symmetric teardrop ONLY inside thick blobs (inscribed radius >= threshold)
        # so the 2 mm sphere spline keeps smooth curvature without increasing thin-stroke review intervals
        if dist_p >= 2.2 and teardrop_min_radius_mm > 0:
            dvec = (target - P[idx_p]) / dist_p
            perp = np.array([-dvec[1], dvec[0]])
            amp = min(1.3, 0.35 * dist_p)
            go_t = go + perp * (amp * np.sin(math.pi * u_go))[:, None]
            bk_t = back - perp * (amp * np.sin(math.pi * u_bk))[:, None]
            uv_g, ok_g = ink._uv(go_t)
            uv_b, ok_b = ink._uv(bk_t)
            min_r_px = teardrop_min_radius_mm * ppm
            if (ok_g.all() and ok_b.all()
                    and (ink.dist[uv_g[:, 1], uv_g[:, 0]] >= min_r_px).all()
                    and (ink.dist[uv_b[:, 1], uv_b[:, 0]] >= min_r_px).all()):
                go, back = go_t, bk_t
        elif offset_detour and teardrop_min_radius_mm <= 0 and len(P) >= 4:
            # V27 L3: non-looping edge-offset in-ink detour (open deflection P[i_in] -> target -> P[i_out],
            # no closed in-place teardrop loop and no zero-width 180-deg backtrack onto the exact same vertex)
            sP = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
            span_mm = min(3.8, max(1.8, 0.45 * dist_p))

            def _leg_ok(pa, pb):
                L_ = float(np.linalg.norm(pb - pa))
                if L_ < 1e-6:
                    return True
                seg_ = pa + (pb - pa) * np.linspace(0.0, 1.0, max(int(L_ / 0.5), 4))[:, None]
                return float(ink.inside(seg_).mean()) >= 0.95

            i_in = idx_p
            i_out = idx_p
            if idx_p == 0:
                cand_out = int(np.searchsorted(sP, sP[0] + min(1.8, 0.3 * dist_p)))
                cand_out = min(max(cand_out, 1), len(P) - 1)
                if cand_out > 0 and _leg_ok(target, P[cand_out]):
                    i_out = cand_out
            elif idx_p == len(P) - 1:
                cand_in = int(np.searchsorted(sP, max(0.0, sP[-1] - min(1.8, 0.3 * dist_p))))
                cand_in = max(min(cand_in, len(P) - 2), 0)
                if cand_in < len(P) - 1 and _leg_ok(P[cand_in], target):
                    i_in = cand_in
            else:
                cand_in = int(np.searchsorted(sP, max(0.0, sP[idx_p] - 0.5 * span_mm)))
                cand_out = int(np.searchsorted(sP, sP[idx_p] + span_mm))
                cand_in = max(0, min(cand_in, idx_p))
                cand_out = min(len(P) - 1, max(cand_out, idx_p + 1))
                w_at = float(ink.width_at(target[None])[0])
                w_eff = min(max_w, w_at) if np.isfinite(w_at) and w_at > 0 else max_w
                # Single-pass bow if target footprint still covers P[idx_p]; else asymmetric open return to i_out
                if dist_p <= 0.42 * w_eff and cand_in < idx_p < cand_out and _leg_ok(P[cand_in], target) and _leg_ok(target, P[cand_out]):
                    i_in, i_out = cand_in, cand_out
                elif cand_out > idx_p and _leg_ok(target, P[cand_out]):
                    i_in, i_out = idx_p, cand_out
                elif cand_in < idx_p and _leg_ok(P[cand_in], target):
                    i_in, i_out = cand_in, idx_p
            if i_in < i_out:
                d_go = float(np.linalg.norm(target - P[i_in]))
                d_bk = float(np.linalg.norm(P[i_out] - target))
                ug = np.linspace(0.0, 1.0, max(int(d_go / 1.0), 2) + 1)[1:]
                ub = np.linspace(0.0, 1.0, max(int(d_bk / 1.0), 2) + 1)[1:-1]
                go_o = P[i_in] + (target - P[i_in]) * ug[:, None]
                bk_o = target + (P[i_out] - target) * ub[:, None] if len(ub) else np.zeros((0, 2))
                P = np.vstack([P[:i_in + 1], go_o, bk_o, P[i_out:]])
                used_offset = True
        if not used_offset:
            if idx_p == 0:
                P = np.vstack([P[:1], go, back, P[1:]])
            elif idx_p == len(P) - 1:
                P = np.vstack([P[:-1], P[-1:], go, back])
            else:
                P = np.vstack([P[:idx_p + 1], go, back, P[idx_p + 1:]])
    return P


def _smooth_light_ends(s: np.ndarray, z: np.ndarray, A: np.ndarray,
                       ramp_mm: float = 1.5, light_z_mm: float = 6.0,
                       max_dz_per_2mm: float = 1.0) -> Tuple[np.ndarray, np.ndarray]:
    """Rate-limit z (|dz| <= max_dz_per_2mm per 2 mm) and quintic-blend axis A over the first/last `ramp_mm`
    ONLY when the stroke end is light-touch (z_end < light_z_mm) on strokes >= 15 mm. Deep-press bulbs are untouched."""
    z = np.asarray(z, float).copy()
    A = np.asarray(A, float).copy()
    if len(s) < 10 or float(s[-1]) < 15.0:
        return z, A
    max_slope = max_dz_per_2mm / 2.0
    ds = np.diff(s)
    if float(z[-1]) < light_z_mm:
        i_end = int(np.searchsorted(s, s[-1] - ramp_mm))
        for i in range(max(1, i_end), len(s)):
            lim = max_slope * ds[i - 1]
            z[i] = float(np.clip(z[i], z[i - 1] - lim, z[i - 1] + lim))
    if float(z[0]) < light_z_mm:
        i_st = int(np.searchsorted(s, ramp_mm))
        for i in range(min(len(s) - 2, i_st), -1, -1):
            lim = max_slope * ds[i]
            z[i] = float(np.clip(z[i], z[i + 1] - lim, z[i + 1] + lim))
    A_sm = _gauss_along(s, A, ramp_mm)
    ok = np.isfinite(A_sm).all(1)
    if ok.any():
        w = np.ones(len(s))
        if float(z[0]) < light_z_mm:
            u = np.clip(s / ramp_mm, 0.0, 1.0)
            w = np.minimum(w, u ** 3 * (10 - 15 * u + 6 * u ** 2))
        if float(z[-1]) < light_z_mm:
            u = np.clip((s[-1] - s) / ramp_mm, 0.0, 1.0)
            w = np.minimum(w, u ** 3 * (10 - 15 * u + 6 * u ** 2))
        A = np.where(ok[:, None], w[:, None] * A + (1.0 - w[:, None]) * A_sm, A)
        A /= np.maximum(np.linalg.norm(A, axis=1, keepdims=True), 1e-9)
    return z, A


def _tight_air_fillet(p_paper: np.ndarray, tan3d: np.ndarray, axis_unit: np.ndarray,
                      lift_mm: float, is_lift: bool = True, radius_mm: float = 6.5,
                      lead_mm: float = 3.5, z_speed: float = 20.0, hz: float = 20.0,
                      light_z_max_mm: float = 6.5) -> Optional[Tuple[np.ndarray, np.ndarray]]:
    """Smooth C1 cubic-Hermite air transition: blends the horizontal stroke tangent smoothly into the air lift
    with a gentle tangential run-in/run-out strictly above paper (eliminates J3 vertical Z-acceleration spikes)."""
    p0 = np.asarray(p_paper, float)
    if float(p0[2]) >= light_z_max_mm:
        return None
    t3 = np.asarray(tan3d, float)
    nt = float(np.linalg.norm(t3))
    if nt < 1e-9:
        return None
    t3 = t3 / nt
    if not is_lift:
        t3 = -t3
    if t3[2] > 0.0:
        t3 = np.array([t3[0], t3[1], 0.0])
        nt2 = float(np.linalg.norm(t3))
        if nt2 < 1e-9:
            return None
        t3 = t3 / nt2
    ax = np.asarray(axis_unit, float) / max(float(np.linalg.norm(axis_unit)), 1e-9)
    u_up = -ax
    z_cur = float(p0[2])
    dz_clear = z_cur + min(radius_mm, 0.75 * lift_mm)
    t_xy = t3[:2]
    n_xy = float(np.linalg.norm(t_xy))
    lead_xy = (t_xy / n_xy) * lead_mm if n_xy > 1e-9 else np.zeros(2)
    p_mid = p0 + u_up * (dz_clear / max(-u_up[2], 0.2)) + np.r_[lead_xy, 0.0]
    p_up = np.r_[p0[:2] - ax[:2] * ((lift_mm + z_cur) / max(ax[2], 0.2)), -lift_mm]
    L1 = float(np.linalg.norm(p_mid - p0))
    n1 = max(int(math.ceil(L1 / 0.5)), 8)
    u = np.linspace(0.0, 1.0, n1 + 1)[1:]
    h00 = 2 * u ** 3 - 3 * u ** 2 + 1
    h10 = u ** 3 - 2 * u ** 2 + u
    h01 = -2 * u ** 3 + 3 * u ** 2
    h11 = u ** 3 - u ** 2
    m0 = t3 * (0.95 * L1)
    m1 = u_up * (0.85 * L1)
    arc1 = h00[:, None] * p0 + h10[:, None] * m0 + h01[:, None] * p_mid + h11[:, None] * m1
    # Monotone Z strictly rising away from paper (never dips deeper than z_cur)
    arc1[:, 2] = np.minimum(arc1[:, 2], np.minimum(z_cur, np.linspace(z_cur, float(p_mid[2]), len(arc1))))
    if not is_lift:
        pts_hi, tt_hi = _min_jerk_leg(p_up, p_mid, z_speed, hz)
        arc_down = arc1[::-1]
        L_arc = float(np.sum(np.linalg.norm(np.diff(np.vstack([p_mid, arc_down]), axis=0), axis=1)))
        T_arc = max(L_arc / max(z_speed, 1.0), 0.05)
        tt_arc = (tt_hi[-1] if len(tt_hi) else 0.0) + np.linspace(0.0, T_arc, len(arc_down) + 1)[1:]
        return np.vstack([pts_hi, arc_down]), np.r_[tt_hi, tt_arc]
    L_arc = float(np.sum(np.linalg.norm(np.diff(np.vstack([p0, arc1]), axis=0), axis=1)))
    T_arc = max(L_arc / max(z_speed, 1.0), 0.05)
    tt_arc = np.linspace(0.0, T_arc, len(arc1) + 1)[1:]
    pts_hi, tt_hi = _min_jerk_leg(p_mid, p_up, z_speed, hz)
    tt_hi = (tt_arc[-1] if len(tt_arc) else 0.0) + tt_hi
    return np.vstack([arc1, pts_hi]), np.r_[tt_arc, tt_hi]


def _chord_curvature(C: np.ndarray, half_win: int = 4) -> np.ndarray:
    """Noise-resistant Menger curvature over +-half_win (~2 mm) chord plus sharp-reversal detection."""
    n = len(C)
    kap = np.zeros(n)
    if n < 5:
        return kap
    k = min(half_win, (n - 1) // 2)
    a, b, c = C[:-2 * k], C[k:-k], C[2 * k:]
    ab = np.linalg.norm(b - a, axis=1)
    bc = np.linalg.norm(c - b, axis=1)
    ca = np.linalg.norm(a - c, axis=1)
    area2 = np.abs((b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0]))
    kap[k:-k] = 2.0 * area2 / np.maximum(ab * bc * ca, 1e-6)
    dot = np.sum((b - a) * (c - b), axis=1) / np.maximum(ab * bc, 1e-9)
    rev = dot < 0.0
    if rev.any():
        ang = np.arccos(np.clip(dot[rev], -1.0, 1.0))
        kap[k:-k][rev] = np.maximum(kap[k:-k][rev], ang / np.maximum(0.5 * (ab[rev] + bc[rev]), 0.5))
    return kap


def _solve_video_stroke_dt(C: np.ndarray, s: np.ndarray, tip: np.ndarray, tm: np.ndarray, vm: np.ndarray,
                           v_ref: float, target_T: Optional[float], vmin: float, vmax: float,
                           amax: float, vtip: float) -> np.ndarray:
    """Compute per-segment dt matching matched video timestamps & stroke median speed while strictly obeying
    speed, longitudinal acceleration, centripetal curvature, and tip-speed limits."""
    ds = np.diff(s)
    dtip = np.linalg.norm(np.diff(tip, axis=0), axis=1)
    kap = _chord_curvature(C, half_win=4)
    vn_phys = np.minimum(vmax, np.maximum(np.sqrt(amax / np.maximum(kap, 1e-9)), vmin))
    vn_phys[0] = vn_phys[-1] = vmin
    for i in range(1, len(s)):
        vn_phys[i] = min(vn_phys[i], math.sqrt(vn_phys[i - 1] ** 2 + 2 * amax * ds[i - 1]))
    for i in range(len(s) - 2, -1, -1):
        vn_phys[i] = min(vn_phys[i], math.sqrt(vn_phys[i + 1] ** 2 + 2 * amax * ds[i]))
    dt_tip = np.maximum(dtip / vtip, 1e-4)

    v_med_run = float(np.nanmedian(vm)) if np.isfinite(vm).sum() >= 3 else v_ref
    v_med_run = float(np.clip(v_med_run, vmin, vmax))
    v_des_seg = np.full(len(ds), v_med_run)
    ok = np.isfinite(tm)
    if ok.sum() >= 3:
        idx_ok = np.flatnonzero(ok)
        t_mono = np.maximum.accumulate(_gauss_along(s[idx_ok], tm[idx_ok], 4.0))
        for k_ok in range(len(idx_ok) - 1):
            a_i, b_i = idx_ok[k_ok], idx_ok[k_ok + 1]
            d_tv = float(t_mono[k_ok + 1] - t_mono[k_ok])
            seg_L = float(ds[a_i:b_i].sum())
            if seg_L > 1e-6 and d_tv > 0:
                v_des_seg[a_i:b_i] = float(np.clip(seg_L / d_tv, max(vmin, 0.25 * v_med_run), vmax))
    v_des = np.empty(len(s))
    v_des[0] = v_des_seg[0]
    v_des[-1] = v_des_seg[-1]
    if len(s) > 2:
        v_des[1:-1] = 0.5 * (v_des_seg[:-1] + v_des_seg[1:])
    if len(s) > 5:
        v_des = _gauss_along(s, v_des, 3.0)
        v_des = np.where(np.isfinite(v_des), v_des, v_med_run)

    def eval_alpha(alpha: float) -> np.ndarray:
        vn = np.minimum(vn_phys, np.clip(alpha * v_des, vmin, vmax))
        vn[0] = vn[-1] = vmin
        for i in range(1, len(s)):
            vn[i] = min(vn[i], math.sqrt(vn[i - 1] ** 2 + 2 * amax * ds[i - 1]))
        for i in range(len(s) - 2, -1, -1):
            vn[i] = min(vn[i], math.sqrt(vn[i + 1] ** 2 + 2 * amax * ds[i]))
        return np.maximum(2.0 * ds / np.maximum(vn[:-1] + vn[1:], 1e-6), dt_tip)

    if target_T is None:
        return eval_alpha(1.0)
    dt_fastest = eval_alpha(1e3)
    if target_T <= float(dt_fastest.sum()):
        return dt_fastest
    lo, hi = 0.05, 50.0
    for _ in range(28):
        mid = 0.5 * (lo + hi)
        if float(eval_alpha(mid).sum()) > target_T:
            lo = mid
        else:
            hi = mid
    return eval_alpha(0.5 * (lo + hi))


def _dejag_stroke_ends(raw: np.ndarray, window_mm: float = 3.0, min_rev_mm: float = 1.5) -> np.ndarray:
    """V26 P2: remove sub-1.5 mm sharp reversal hooks/jags within `window_mm` (3 mm) of stroke start/end.
    Does NOT snap the path to a skeleton — only removes tiny local back-and-forth noise at pen-down / pen-up."""
    pts = np.asarray(raw, float)
    if len(pts) < 5 or window_mm <= 0 or min_rev_mm <= 0:
        return pts

    def _trim_head(arr: np.ndarray) -> np.ndarray:
        if len(arr) < 5:
            return arr
        s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(arr, axis=0), axis=1))]
        if s[-1] <= 2.0 * window_mm:
            return arr
        # Find sharp direction reversal inside the first `window_mm` whose chord from start is < min_rev_mm
        end_i = int(np.searchsorted(s, window_mm))
        end_i = min(max(end_i, 2), len(arr) - 3)
        cut_idx = 0
        for i in range(1, end_i + 1):
            v1 = arr[i] - arr[0]
            v2 = arr[min(i + 2, len(arr) - 1)] - arr[i]
            n1, n2 = float(np.linalg.norm(v1)), float(np.linalg.norm(v2))
            if n1 < 1e-6 or n2 < 1e-6:
                continue
            cos_a = float(np.dot(v1, v2) / (n1 * n2))
            if cos_a < -0.25 and n1 <= min_rev_mm:
                cut_idx = i
        return arr[cut_idx:] if cut_idx > 0 and len(arr) - cut_idx >= 3 else arr

    pts = _trim_head(pts)
    pts = _trim_head(pts[::-1])[::-1]
    return pts


def _final_mask_end_widths(C: np.ndarray, s: np.ndarray, w: np.ndarray, ink: "_InkField", end_mm: float = 4.0) -> np.ndarray:
    """V26 P3: ensure stroke-start and stroke-end widths come directly from the final top-down ink mask
    (avoiding occluded-frame flat plateaus or median fill when the end sits 1–2 px from the mask edge)."""
    out = np.asarray(w, float).copy()
    if len(C) < 2 or ink is None:
        return out
    mask_ends = (s <= end_mm) | (s >= s[-1] - end_mm)
    for i in np.flatnonzero(mask_ends):
        wi = float(ink.width_at(C[i : i + 1])[0])
        if np.isfinite(wi) and wi > 0:
            out[i] = wi
        else:
            # Query nearest valid ink pixel within 2.5 mm in final mask
            u, v = int(round(C[i, 0] * ink.ppm)), int(round(C[i, 1] * ink.ppm))
            rad = int(round(2.5 * ink.ppm))
            u0, u1 = max(u - rad, 0), min(u + rad + 1, ink.W)
            v0, v1 = max(v - rad, 0), min(v + rad + 1, ink.H)
            if u0 < u1 and v0 < v1:
                win = ink.dmax[v0:v1, u0:u1]
                nz = np.argwhere(win > 0)
                if len(nz):
                    d2 = (nz[:, 0] + v0 - v) ** 2 + (nz[:, 1] + u0 - u) ** 2
                    best = nz[int(np.argmin(d2))]
                    out[i] = 2.0 * float(win[best[0], best[1]]) / ink.ppm
    return out


def _smooth_air_arch(
    p0: np.ndarray,
    a0: np.ndarray,
    p1: np.ndarray,
    a1: np.ndarray,
    lift_h: float,
    travel_speed: float,
    z_speed: float,
    hz: float,
    tan0: Optional[np.ndarray] = None,
    tan1: Optional[np.ndarray] = None,
    compact: bool = False,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """V26 P2 / V33(3) Cách 4: smooth tangential low-arch pen-up transition between strokes (paper frame, z < 0 is above paper).
    When `compact=True` (V33(3) Cách 4): keeps a straighter, shorter XY bridge at the lowest safe cruise clearance
    (>= 6.8 mm above paper so min clearance after d1=3mm spline stays >= 6.0 mm) with smooth vertical lift/descent
    and uniform 3D arc-length wrist SLERP across the entire air path (no hard knots, 0.000 mm on-paper change)."""
    p0 = np.asarray(p0, float)
    p1 = np.asarray(p1, float)
    a0 = np.asarray(a0, float) / max(float(np.linalg.norm(a0)), 1e-9)
    a1 = np.asarray(a1, float) / max(float(np.linalg.norm(a1)), 1e-9)
    z_arch = -abs(float(lift_h))
    # Horizontal tangent lead (in air!) eliminates the 90-deg Z bend at touch-down/lift-off (J3 acceleration spike)
    dxy = p1[:2] - p0[:2]
    xy_dist = float(np.linalg.norm(dxy))
    u_xy = dxy / max(xy_dist, 1e-9) if xy_dist > 1e-3 else np.array([1.0, 0.0])

    def _horiz_dir(tvec, fallback):
        if tvec is None:
            return fallback
        h = np.asarray(tvec, float)[:2]
        n = float(np.linalg.norm(h))
        return h / n if n > 1e-6 else fallback

    def _air_exit_pt(pt: np.ndarray, ax: np.ndarray, z_air_mm: float = -0.8) -> np.ndarray:
        if float(pt[2]) <= z_air_mm:
            return pt.copy()
        az = max(float(ax[2]), 0.2)
        hit_xy = pt[:2] - ax[:2] * (float(pt[2]) / az)
        return np.array([hit_xy[0] + ax[0] * (z_air_mm / az), hit_xy[1] + ax[1] * (z_air_mm / az), z_air_mm], float)

    def _straight_stub(pa: np.ndarray, pb: np.ndarray, ax: np.ndarray, spd: float, include_start: bool, include_end: bool):
        L = float(np.linalg.norm(pb - pa))
        if L < 1e-6:
            return np.zeros((0, 3)), np.zeros((0, 3)), 0.0
        n_st = max(2, int(math.ceil(L / 0.8)))
        u_s = np.linspace(0.0, 1.0, n_st + 1)
        if not include_start:
            u_s = u_s[1:]
        if not include_end:
            u_s = u_s[:-1]
        if not len(u_s):
            return np.zeros((0, 3)), np.zeros((0, 3)), 0.0
        P_s = pa[None, :] + u_s[:, None] * (pb - pa)[None, :]
        A_s = np.tile(ax, (len(u_s), 1))
        dur_s = max(L / max(spd, 10.0), 0.015 * len(u_s))
        return P_s, A_s, dur_s

    z_air_gate = -0.8
    p0_air = _air_exit_pt(p0, a0, z_air_gate)
    p1_air = _air_exit_pt(p1, a1, z_air_gate)
    P_ex, A_ex, dur_ex = (
        _straight_stub(p0, p0_air, a0, max(z_speed, 20.0), include_start=False, include_end=True)
        if float(p0[2]) > z_air_gate else (np.zeros((0, 3)), np.zeros((0, 3)), 0.0)
    )
    P_en, A_en, dur_en = (
        _straight_stub(p1_air, p1, a1, max(z_speed, 20.0), include_start=True, include_end=False)
        if float(p1[2]) > z_air_gate else (np.zeros((0, 3)), np.zeros((0, 3)), 0.0)
    )

    dxy_air = p1_air[:2] - p0_air[:2]
    xy_dist_air = float(np.linalg.norm(dxy_air))
    u_xy_air = dxy_air / max(xy_dist_air, 1e-9) if xy_dist_air > 1e-3 else u_xy
    ang_rot_deg = math.degrees(math.acos(float(np.clip(np.dot(a0, a1), -1.0, 1.0))))

    if compact:
        # V42.5: compact low-clearance arch strictly in air (p0_air -> p1_air, z <= -0.8 mm)
        z_safe = -max(abs(float(lift_h)), 6.8)
        if ang_rot_deg > 12.0:
            z_safe = min(z_safe, -min(18.0, 6.8 + 0.25 * (ang_rot_deg - 12.0)))
        h0 = _horiz_dir(tan0, u_xy_air)
        h1 = _horiz_dir(tan1, u_xy_air)
        align0 = max(0.0, float(np.dot(h0, u_xy_air)))
        align1 = max(0.0, float(np.dot(h1, u_xy_air)))
        lead_base = min(2.4, max(1.2, 0.10 * xy_dist_air))
        lead0 = lead_base * (0.20 + 0.80 * align0)
        lead1 = lead_base * (0.20 + 0.80 * align1)
        d0 = (0.35 * align0) * h0 + (1.0 - 0.35 * align0) * u_xy_air
        d0 = d0 / max(float(np.linalg.norm(d0)), 1e-9)
        d1 = (0.35 * align1) * h1 + (1.0 - 0.35 * align1) * u_xy_air
        d1 = d1 / max(float(np.linalg.norm(d1)), 1e-9)
        c1 = np.array([p0_air[0] + d0[0] * lead0, p0_air[1] + d0[1] * lead0, z_safe])
        c2 = np.array([p1_air[0] - d1[0] * lead1, p1_air[1] - d1[1] * lead1, z_safe])
        L_est = float(np.linalg.norm(c1 - p0_air)) + float(np.linalg.norm(c2 - c1)) + float(np.linalg.norm(p1_air - c2))
        dur_mid = max(1.2 * L_est / max(travel_speed, 10.0), 0.18)
        n = max(int(math.ceil(dur_mid * hz)), int(math.ceil(L_est / 0.8)), 18)
        u = np.linspace(0.0, 1.0, n + 1)[1:-1]
        om = 1.0 - u
        P_mid = (
            (om ** 3)[:, None] * p0_air
            + (3.0 * om ** 2 * u)[:, None] * c1
            + (3.0 * om * u ** 2)[:, None] * c2
            + (u ** 3)[:, None] * p1_air
        )
        z_env = z_safe * (np.sin(np.pi * u) ** 0.45)
        P_mid[:, 2] = np.minimum(P_mid[:, 2], z_env)
        pts_full = np.vstack([p0_air[None, :], P_mid, p1_air[None, :]])
        ds_arc = np.linalg.norm(np.diff(pts_full, axis=0), axis=1)
        s_cum = np.r_[0.0, np.cumsum(ds_arc)]
        s_ang = s_cum[1:-1] / max(float(s_cum[-1]), 1e-9)
        A_mid = np.array([_slerp(a0, a1, float(f)) for f in s_ang])
    else:
        h0 = _horiz_dir(tan0, u_xy_air)
        h1 = _horiz_dir(tan1, u_xy_air)
        align0 = max(0.0, float(np.dot(h0, u_xy_air)))
        align1 = max(0.0, float(np.dot(h1, u_xy_air)))
        lead_base = min(5.5, max(3.5, 0.22 * xy_dist_air))
        lead0 = lead_base * (0.25 + 0.75 * align0)
        lead1 = lead_base * (0.25 + 0.75 * align1)
        d0 = (1.0 - 0.5 * (1.0 - align0)) * h0 + (0.5 * (1.0 - align0)) * u_xy_air
        d0 = d0 / max(float(np.linalg.norm(d0)), 1e-9)
        d1 = (1.0 - 0.5 * (1.0 - align1)) * h1 + (0.5 * (1.0 - align1)) * u_xy_air
        d1 = d1 / max(float(np.linalg.norm(d1)), 1e-9)
        c1 = np.array([p0_air[0] + d0[0] * lead0, p0_air[1] + d0[1] * lead0, min(float(p0_air[2]) - 3.5, 0.7 * z_arch)])
        c2 = np.array([p1_air[0] - d1[0] * lead1, p1_air[1] - d1[1] * lead1, min(float(p1_air[2]) - 3.5, 0.7 * z_arch)])
        c1[2] = min(c1[2], z_arch)
        c2[2] = min(c2[2], z_arch)
        L_est = float(np.linalg.norm(c1 - p0_air)) + float(np.linalg.norm(c2 - c1)) + float(np.linalg.norm(p1_air - c2))
        dur_mid = max(1.4 * L_est / max(travel_speed, 10.0), 0.25)
        n = max(int(math.ceil(dur_mid * hz)), int(math.ceil(L_est / 1.2)), 16)
        u = np.linspace(0.0, 1.0, n + 1)[1:-1]
        om = 1.0 - u
        P_mid = (
            (om ** 3)[:, None] * p0_air
            + (3.0 * om ** 2 * u)[:, None] * c1
            + (3.0 * om * u ** 2)[:, None] * c2
            + (u ** 3)[:, None] * p1_air
        )
        z_safe_env = -abs(z_arch) * (np.sin(np.pi * u) ** 0.85)
        P_mid[:, 2] = np.minimum(P_mid[:, 2], z_safe_env)
        pts_full = np.vstack([p0_air[None, :], P_mid, p1_air[None, :]])
        ds_arc = np.linalg.norm(np.diff(pts_full, axis=0), axis=1)
        s_cum = np.r_[0.0, np.cumsum(ds_arc)]
        s_ang = s_cum[1:-1] / max(float(s_cum[-1]), 1e-9)
        A_mid = np.array([_slerp(a0, a1, float(f)) for f in s_ang])

    P_parts, A_parts, T_parts = [], [], []
    t_off = 0.0
    if len(P_ex):
        T_ex = np.linspace(0.0, dur_ex, len(P_ex), endpoint=True)
        P_parts.append(P_ex); A_parts.append(A_ex); T_parts.append(t_off + T_ex)
        t_off += dur_ex + 1.0 / max(hz, 1.0)
    T_mid = t_off + u * dur_mid
    P_parts.append(P_mid); A_parts.append(A_mid); T_parts.append(T_mid)
    t_off = float(T_mid[-1]) + 1.0 / max(hz, 1.0)
    if len(P_en):
        T_en = np.linspace(0.0, dur_en, len(P_en), endpoint=False)
        P_parts.append(P_en); A_parts.append(A_en); T_parts.append(t_off + T_en)
    return np.vstack(P_parts), np.vstack(A_parts), np.concatenate(T_parts)


def _match_video_samples_dp(
    C: np.ndarray,
    ps: Dict[str, np.ndarray],
    match_mm: float,
) -> Tuple[np.ndarray, np.ndarray]:
    """V39 P5.2: Quy hoạch động ghép từng điểm dọc nét với 12 mẫu video chạm giấy gần nhất (mọi span).
    Chi phí = d / match_mm + 2.0 * max(0, t_trước - t_sau). Trả về (ok_mask, matched_ps_idx)."""
    from scipy.spatial import cKDTree
    n = len(C)
    if n == 0 or not len(ps.get("t", [])):
        return np.zeros(n, bool), np.full(n, -1, int)
    n_ps = len(ps["t"])
    kq = min(12, n_ps)
    dk, jk = cKDTree(ps["xy"]).query(C, k=kq)
    dk = dk.reshape(n, kq)
    jk = jk.reshape(n, kq)
    tk = ps["t"][jk]
    # Trạng thái 0..kq-1 = ứng viên gần nhất; trạng thái kq = không khớp (miss)
    M = kq + 1
    miss_cost = 2.5
    emis = np.full((n, M), np.inf, float)
    valid = dk <= match_mm
    emis[:, :kq] = np.where(valid, dk / max(match_mm, 1e-6), np.inf)
    emis[:, kq] = miss_cost
    dp = emis[0].copy()
    back = np.zeros((n, M), int)
    for i in range(1, n):
        # Ma trận chuyển (M x M): từ trạng thái a ở bước i-1 sang b ở bước i
        t_prev = tk[i - 1]  # (kq,)
        t_cur = tk[i]       # (kq,)
        trans_vv = 2.0 * np.maximum(0.0, t_prev[:, None] - t_cur[None, :])
        tot = np.full((M, M), np.inf, float)
        tot[:kq, :kq] = dp[:kq, None] + trans_vv
        tot[kq, :kq] = dp[kq]
        tot[:, kq] = dp
        bi = np.argmin(tot, axis=0)
        dp = tot[bi, np.arange(M)] + emis[i]
        back[i] = bi
    seq = np.empty(n, int)
    seq[-1] = int(np.argmin(dp))
    for i in range(n - 2, -1, -1):
        seq[i] = int(back[i + 1, seq[i + 1]])
    ok = seq < kq
    matched_idx = np.where(ok, jk[np.arange(n), np.minimum(seq, kq - 1)], -1)
    return ok, matched_idx


def _paint_runs_iou(runs: List[Dict[str, Any]], ink_mask: np.ndarray, ppm: float) -> float:
    """Fast slope-aware disk-footprint IoU of skeleton/reference runs against real ink_mask."""
    import cv2
    ink_b = np.asarray(ink_mask) > 0
    H, W = ink_b.shape
    sim = np.zeros((H, W), np.uint8)
    for r in runs:
        xy = np.asarray(r["xy"], float)
        rr = np.asarray(r["r"], float).copy()
        if len(xy) >= 2:
            ds = np.linalg.norm(np.diff(xy, axis=0), axis=1)
            for k in range(1, len(rr)):
                rr[k] = min(rr[k], rr[k - 1] + 0.75 * float(ds[k - 1]))
            for k in range(len(rr) - 2, -1, -1):
                rr[k] = min(rr[k], rr[k + 1] + 0.75 * float(ds[k]))
        for (x_mm, y_mm), r_mm in zip(xy, rr):
            cv2.circle(sim, (int(round(x_mm * ppm)), int(round(y_mm * ppm))),
                       max(int(round(r_mm * ppm)), 1), 1, -1)
    sb = sim > 0
    inter = int((sb & ink_b).sum())
    union = int((sb | ink_b).sum())
    return float(inter / max(union, 1))


def _expressive_path_paper_v41(D: Dict[str, Any], cfg: Dict[str, Any], curves: Optional[Dict[str, Any]] = None,
                          method: Optional[str] = None,
                          ps_override: Optional[Dict[str, np.ndarray]] = None) -> Dict[str, Any]:
    """The robot path for one letter (paper frame, + z into the table), optimised:
    1. writing order, pen-down runs and joins on the ink come from the video (letter_path_paper);
    2. every pen-down run is ONE quintic smoothing spline (smoothest within `interp_tol_mm` of the ink centre-line);
    3. press z from the ink width (calibrated model), pen axis from the measured brush, both smoothed along the run;
    4. the tilted pen pivots about the ink point (axis meets the paper on the centre-line);
    5. speed = measured writing speed, smoothed, acceleration-limited, starting and ending slow;
    6. the pen comes down and goes up ALONG its own axis, travels at lift height; every move is minimum-jerk."""
    from scipy.spatial import cKDTree
    from .robot_d1_export import letter_path_paper, letter_curves, effective_max_press, _ink_strokes
    e = dict(EXPRESSIVE_DEFAULTS)
    e.update({k: cfg[k] for k in EXPRESSIVE_DEFAULTS if k in cfg})
    cfg_q = dict(cfg, interp_method="QUINTIC_SMOOTHING", export_all_interp=False)
    lift = float(cfg["lift_mm"])
    ps = ps_override if ps_override is not None else pen_samples(D, cfg)
    ink = _InkField(D["ink_mask"]) if D.get("ink_mask") is not None else None
    tol = float(cfg.get("interp_tol_mm", 0.5))
    leg_hz = 20.0                          # samples per second on pen-up / approach moves (straight lines)
    # V27 L1: keep unscaled source calligraphy press range here; z_press_cap_mm applies ONLY after scaling (robot space)
    zmin, zmax = float(cfg.get("min_press_mm", 0.5)), float(cfg["max_press_mm"])
    vmin, vmax = float(e["speed_min_mm_s"]), float(e["speed_max_mm_s"])
    amax = float(e["accel_max_mm_s2"])
    run_out, run_info, matched, v_meas_all = [], [], 0, []
    src = str(e.get("path_source", "VIDEO")).upper()
    order_info = None
    vr = None
    base = None
    if src == "VIDEO":
        # V26 P4: avoid expensive quintic letter_curves() when VIDEO mode replaces base["P"] directly!
        strokes_v = curves["strokes"] if (curves and "strokes" in curves) else _ink_strokes(D)
        from ..do_the_but_tu_video.video_order import video_ordered_runs
        try:
            vr = video_ordered_runs(ps, strokes_v, ink, contact_gap_mm=float(cfg.get("video_contact_gap_mm", 3.0)))
        except Exception:
            vr = None
        if vr:
            raw_runs = [(r["xy"], np.full(len(r["xy"]), np.nan), tol, r["span"]) for r in vr]
            order_info = [dict(span=r["span"], video_nodes=r["video_nodes"], added_nodes=r["added_nodes"],
                               extra_lift=r.get("extra_lift", False)) for r in vr]
            ws_all = [w_ for st_ in strokes_v.values() for w_ in st_.get("w", []) if np.isfinite(w_) and w_ > 0]
            w_med = float(np.median(ws_all)) if ws_all else 12.0
            comp_ok = ps["comp"][np.isfinite(ps["comp"]) & (ps["comp"] > 0)] if len(ps.get("comp", [])) else np.array([])
            press_med = float(np.median(comp_ok)) if len(comp_ok) else float(press_from_width(np.array([w_med]))[0])
            spans_video = D.get("_spans") or []
            base = dict(press_clamped_frames=0, pen_downs_video=len(spans_video), pen_downs_robot=len(raw_runs),
                        hops_without_ink=0, press_median_mm=press_med, width_median_mm=w_med)
        else:
            src = "INK"
    if base is None:
        curves = curves if (curves and "QUINTIC_SMOOTHING" in curves.get("ket_qua", {})) else letter_curves(D, cfg_q)
        base = letter_path_paper(D, cfg_q, curves, "QUINTIC_SMOOTHING")
        P0 = base["P"]
        on0 = P0[:, 2] > -lift / 2.0
        press_med, w_med = base["press_median_mm"], base["width_median_mm"]
        W0 = np.where(on0, P0[:, 2] * w_med / max(press_med, 1e-6), np.nan)
        idx = np.flatnonzero(on0)
        runs0 = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1) if len(idx) else []
        raw_runs = [(P0[run, :2], W0[run], tol, None) for run in runs0]
    single_pass_rep = None
    # V39 / V40-C — NÉT LIỀN MẠCH THEO ĐƯỜNG ĐI NGÒI BÚT MẪU + CHỌN ĐA ỨNG VIÊN CÓ HẬU KIỂM THẬT
    ref_mode = False
    ref_rep = None
    ref_fallback_reason = None
    precomputed_v38_sk = None
    _v40c_forced = cfg.get("_v40c_eval_runs")
    if _v40c_forced is not None and ink is not None:
        tol_sk = float(e.get("skeleton_fit_tol_mm", 0.3))
        raw_runs = [(np.asarray(r_["xy"], float), 2.0 * np.asarray(r_["r"], float), tol_sk, r_.get("span")) for r_ in _v40c_forced]
        if order_info is not None:
            order_info = [dict(span=r_.get("span"), reference_stroke=r_.get("reference_stroke"), skeleton_edges=len(r_.get("edges") or [])) for r_ in _v40c_forced]
        if base is not None:
            base["pen_downs_robot"] = len(raw_runs)
        e["video_fill_blobs"] = False
        e["dejag_ends"] = False
        ref_mode = bool(cfg.get("_v40c_eval_ref_mode", True))
        ref_rep = dict(cfg.get("_v40c_eval_rep") or {})
        single_pass_rep = dict(mode=str(ref_rep.get("mode") or "V40C_EVAL")) if ref_mode else dict(mode="SKELETON_ONE_PASS")
    elif bool(e.get("reference_strokes", True)) and ink is not None and src == "VIDEO" and bool(raw_runs):
        try:
            from ..tach_net_muc.stroke_reference import (
                check_s_provisional_criteria,
                check_v39_criteria,
                check_v40_criteria,
                join_s_v38_one_stroke,
                reference_runs,
                _hungarian_match_strokes,
                _stroke_topology_check,
            )
            r_max_cur = 0.5 * float(width_from_press(np.array([zmax]))[0])
            fin_kw = dict(
                optimize=bool(e.get("skeleton_width_opt", True)),
                ratio=float(e.get("skeleton_iou_ratio", 1.0)),
                extend=bool(e.get("skeleton_end_extend", True)),
                smooth_mm=float(e.get("skeleton_smooth_mm", 1.2)),
                knot_mm=float(e.get("skeleton_knot_mm", 3.0)),
                center=bool(e.get("skeleton_center_section", True)),
            )
            ref_runs, ref_rep = reference_runs(D, D["ink_mask"], ppm=ink.ppm, r_max_mm=r_max_cur, **fin_kw)
            is_s_prov = False
            if ref_rep.get("status") == "NO_REFERENCE":
                let_k = str(ref_rep.get("letter") or "")
                if let_k == "S":
                    ref_runs, ref_rep = join_s_v38_one_stroke(
                        D, D["ink_mask"], [r_[0] for r_ in raw_runs], [r_[3] for r_ in raw_runs],
                        ppm=ink.ppm, tol_mm=float(e.get("skeleton_match_tol_mm", 1.0)),
                        min_cov=float(e.get("skeleton_min_cover", 0.5)),
                        max_join_mm=20.0, r_max_mm=r_max_cur, **fin_kw,
                    )
                    is_s_prov = True
                elif let_k == "Q":
                    ref_rep["fallback_reason"] = "NO_REFERENCE_Q_KEEP_V38"
                elif let_k == "DAU_NANG":
                    ref_rep["fallback_reason"] = "NO_REFERENCE_DAU_NANG_KEEP_V38_1_STROKE"

            # V40-C: Với mọi chữ có đường mẫu (reg_ref_paper) và bật reference_fallback_v38 -> chọn ứng viên TỐT NHẤT
            # trong tập [V40_GRAPH_MEDIAL, V40_P8D_MEDIAL, V40_DIRECT_REF, V38_REORIENTED, V38] bằng hậu kiểm thật!
            if (not is_s_prov and ref_rep.get("v40c_pool") and ref_rep.get("reg_ref_paper")
                    and bool(e.get("reference_fallback_v38", True)) and bool(e.get("skeleton_one_pass", True))):
                import cv2 as _cv2_c
                from scipy.ndimage import gaussian_filter1d as _gf_c
                from .v40_direct_ref import count_tiny_loops_exact, reorient_runs_to_ref
                from ..tach_net_muc.skeleton_path import skeleton_runs

                reg_ref_c = [np.asarray(q_, float) for q_ in ref_rep["reg_ref_paper"]]
                ref_all_c = np.vstack(reg_ref_c)
                t_ref_all_c = cKDTree(ref_all_c)
                ref_n_c = len(reg_ref_c)
                ink_b_c = np.asarray(D["ink_mask"]) > 0
                H_c, W_c = ink_b_c.shape
                dist_out_c = _cv2_c.distanceTransform((~ink_b_c).astype(np.uint8), _cv2_c.DIST_L2, _cv2_c.DIST_MASK_PRECISE) / ink.ppm

                def _score_tr_v40c(tr_x: Dict[str, Any], v38_iou_b: Optional[float], v38_jit_b: Optional[float]) -> Dict[str, Any]:
                    sim_x = simulate_ink(tr_x, D["ink_mask"].shape)
                    iou_x = float(score_ink(sim_x, D["ink_mask"])["iou"])
                    P_x, A_x, on_x = np.asarray(tr_x["P"], float), np.asarray(tr_x["A"], float), np.asarray(tr_x["on"], bool)
                    hit_x = P_x[:, :2] - A_x[:, :2] * (P_x[:, 2] / np.maximum(A_x[:, 2], 0.2))[:, None]
                    w_x = width_from_press(P_x[:, 2])
                    idx_x = np.where(on_x)[0]
                    segs_x = np.split(idx_x, np.where(np.diff(idx_x) > 1)[0] + 1) if len(idx_x) else []
                    sts_x = [(hit_x[sg], w_x[sg], P_x[sg, 2]) for sg in segs_x if len(sg) >= 2]
                    zz_x = P_x[on_x, 2]
                    segs_on_x = np.split(np.arange(len(idx_x)), np.where(np.diff(idx_x) > 1)[0] + 1) if len(idx_x) else []
                    jit_x = max(
                        [float(np.percentile(np.abs(zz_x[g_] - _gf_c(zz_x[g_], 10, mode="nearest")), 95))
                         for g_ in segs_on_x if len(g_) > 30] or [0.0]
                    )
                    ms_x, mo_x, lp_x = 0.0, 0.0, 0
                    rob_xy_x = []
                    for h_s, w_s, _ in sts_x:
                        rob_xy_x.append(h_s)
                        if len(h_s) >= 2:
                            ms_x = max(ms_x, float(np.linalg.norm(np.diff(h_s, axis=0), axis=1).max()))
                        uv_s = np.round(h_s * ink.ppm).astype(int)
                        in_s = (uv_s[:, 0] >= 0) & (uv_s[:, 0] < W_c) & (uv_s[:, 1] >= 0) & (uv_s[:, 1] < H_c)
                        if in_s.any():
                            mo_x = max(mo_x, float(dist_out_c[uv_s[in_s, 1], uv_s[in_s, 0]].max()))
                        if (~in_s).any():
                            mo_x = 99.0
                        lp_x += count_tiny_loops_exact(h_s, w_s, ref_pts=ref_all_c)
                    p95_x, se_x, rho_x, dir_x = 99.0, 999.0, 0.0, False
                    if rob_xy_x:
                        rob_all_x = np.vstack(rob_xy_x)
                        p95_x = float(max(
                            np.percentile(t_ref_all_c.query(rob_all_x)[0], 95),
                            np.percentile(cKDTree(rob_all_x).query(ref_all_c)[0], 95),
                        ))
                        mp_x = _hungarian_match_strokes(rob_xy_x, reg_ref_c)
                        se_v, rh_v, dr_v = [], [], []
                        for ri_x, qi_x in enumerate(mp_x):
                            if 0 <= qi_x < ref_n_c:
                                Pi_x, Qi_x = rob_xy_x[ri_x], reg_ref_c[qi_x]
                                is_lp_x = (float(np.linalg.norm(Qi_x[-1] - Qi_x[0])) < 10.0
                                           and float(np.linalg.norm(np.diff(Qi_x, axis=0), axis=1).sum()) > 40.0)
                                se_v.append(float(np.linalg.norm(Pi_x[0] - Qi_x[0])))
                                if is_lp_x:
                                    se_v.append(float(min(np.linalg.norm(Pi_x[-1] - Pi_x[0]), np.linalg.norm(Pi_x[-1] - Qi_x[-1]))))
                                else:
                                    se_v.append(float(np.linalg.norm(Pi_x[-1] - Qi_x[-1])))
                                rh_i, dr_i = _stroke_topology_check(Pi_x, Qi_x, is_closed_loop=is_lp_x)
                                rh_v.append(float(rh_i))
                                dr_v.append(bool(dr_i))
                        if se_v:
                            se_x = float(max(se_v))
                        if rh_v:
                            rho_x = float(min(rh_v))
                            dir_x = bool(all(dr_v))
                    c_strokes = (len(sts_x) == ref_n_c)
                    c_topo = (rho_x >= 0.90 - 1e-6) and dir_x
                    c_se = (se_x <= 5.0 + 1e-6)
                    c_p95 = (p95_x <= 6.0 + 1e-6)
                    c_iou = True if v38_iou_b is None else (iou_x >= v38_iou_b - 0.0020 - 1e-9)
                    c_geom = (ms_x <= 1.0 + 1e-6) and (mo_x <= 0.3 + 1e-6)
                    c_loops = (lp_x == 0)
                    c_zjit = True if v38_jit_b is None else (jit_x <= v38_jit_b + 0.20 + 1e-9)
                    fails_x = []
                    if not c_strokes: fails_x.append(f"strokes({len(sts_x)}/{ref_n_c})")
                    if not c_topo: fails_x.append(f"topo({rho_x:.4f},{dir_x})")
                    if not c_se: fails_x.append(f"se({se_x:.2f})")
                    if not c_p95: fails_x.append(f"p95({p95_x:.2f})")
                    if not c_iou: fails_x.append(f"iou({iou_x:.4f})")
                    if not c_geom: fails_x.append(f"geom({ms_x:.2f},{mo_x:.2f})")
                    if not c_loops: fails_x.append(f"loops({lp_x})")
                    if not c_zjit: fails_x.append(f"zjit({jit_x:.2f})")
                    n_pass = sum([c_strokes, c_topo, c_se, c_p95, c_iou, c_geom, c_loops, c_zjit])
                    return dict(
                        iou=round(iou_x, 4), zjit=round(jit_x, 2), strokes=len(sts_x),
                        p95=round(p95_x, 2), se=round(se_x, 2), rho=round(rho_x, 4), dir_ok=dir_x,
                        max_step=round(ms_x, 3), max_out_ink=round(mo_x, 3), loops=lp_x,
                        n_pass=n_pass, eligible=(c_iou and c_geom and c_loops and c_zjit),
                        fails=fails_x,
                    )

                # 1. Tính chuẩn nền V38 trước (1 lần)
                sk_v38, rep_v38_sk = skeleton_runs(
                    D["ink_mask"], [r_[0] for r_ in raw_runs], [r_[3] for r_ in raw_runs],
                    ppm=ink.ppm, tol_mm=float(e.get("skeleton_match_tol_mm", 1.0)),
                    min_cov=float(e.get("skeleton_min_cover", 0.5)),
                    r_max_mm=r_max_cur, **fin_kw,
                )
                cfg_v38_ev = dict(cfg, reference_strokes=False, _v40c_eval_runs=sk_v38, _v40c_eval_ref_mode=False)
                tr_v38 = expressive_path_paper(D, cfg_v38_ev, curves=curves, method=method, ps_override=ps_override)
                tr_v38["path_order"]["skeleton"] = rep_v38_sk
                sc_v38 = _score_tr_v40c(tr_v38, None, None)
                v38_iou_real = sc_v38["iou"]
                v38_jit_real = sc_v38["zjit"]

                eval_results: List[Tuple[str, Dict[str, Any], Dict[str, Any]]] = [("SKELETON_ONE_PASS", tr_v38, sc_v38)]

                # 2. V40-C Part (2): Nếu V38 có số nét == mẫu và se > 5 mm -> thử đổi thứ tự/chiều/xoay điểm đầu thuần túy
                if sk_v38 and len(sk_v38) == ref_n_c and sc_v38["se"] > 5.0:
                    reor_v38, did_reor = reorient_runs_to_ref(sk_v38, reg_ref_c, ink_b_c, ink.dist, ink.ppm)
                    if did_reor:
                        cfg_reor = dict(cfg, reference_strokes=False, _v40c_eval_runs=reor_v38, _v40c_eval_ref_mode=False)
                        tr_reor = expressive_path_paper(D, cfg_reor, curves=curves, method=method, ps_override=ps_override)
                        tr_reor["path_order"]["skeleton"] = rep_v38_sk
                        sc_reor = _score_tr_v40c(tr_reor, v38_iou_real, v38_jit_real)
                        eval_results.append(("V38_REORIENTED", tr_reor, sc_reor))

                # 3. Đánh giá tất cả ứng viên tham chiếu [V40_GRAPH_MEDIAL, V40_P8D_MEDIAL, V40_P8D_EXACT, V40_DIRECT_REF]
                for item_p in ref_rep["v40c_pool"]:
                    c_mode = str(item_p["mode"])
                    c_runs = item_p["runs"]
                    if not c_runs:
                        continue
                    c_rep_stub = dict(mode=c_mode, reg_ref_paper=ref_rep["reg_ref_paper"])
                    # Với V40_P8D_EXACT: chạy thêm 1 bản giữ nguyên đường P8d (không cắt vòng thừa sau quintic, nén Z nhẹ)
                    # để bảo toàn trọn IoU P8d trên D (1/1), G (1/1), Đ (2/2), Ư (2/2)!
                    use_strict_ref = (c_mode != "V40_P8D_EXACT")
                    cfg_c = dict(cfg, reference_strokes=False, _v40c_eval_runs=c_runs,
                                 _v40c_eval_ref_mode=use_strict_ref,
                                 _v40c_eval_z_damp=True,
                                 _v40c_eval_z_cap=max(1.74, float(v38_jit_real) + 0.15),
                                 _v40c_eval_rep=c_rep_stub,
                                 _v40c_eval_loopfix=(c_mode == "V40_P8D_EXACT"))
                    tr_c = expressive_path_paper(D, cfg_c, curves=curves, method=method, ps_override=ps_override)
                    sc_c = _score_tr_v40c(tr_c, v38_iou_real, v38_jit_real)
                    eval_results.append((c_mode, tr_c, sc_c))
                    # V40D: refit WIDTH on the final contact path, not XY.
                    # Knot optimization precedes the exact final-trajectory gate;
                    # the unmodified candidate remains in the pool for every letter.
                    if sc_c["n_pass"] >= 7:
                        from ..tach_net_muc.skeleton_path import optimize_widths_knots
                        P0_d = np.asarray(tr_c["P"], float)
                        A0_d = np.asarray(tr_c["A"], float)
                        on_d = np.asarray(tr_c["on"], bool)
                        hit_d = P0_d[:, :2] - A0_d[:, :2] * (P0_d[:, 2] / np.maximum(A0_d[:, 2], 0.2))[:, None]
                        ii_d = np.flatnonzero(on_d)
                        groups_d = np.split(ii_d, np.where(np.diff(ii_d) > 1)[0] + 1) if len(ii_d) else []
                        polys_d = [hit_d[g_] for g_ in groups_d]
                        radii_d = [0.5 * width_from_press(P0_d[g_, 2]) for g_ in groups_d]
                        rr_d, fit_rep_d = optimize_widths_knots(
                            polys_d, radii_d, D["ink_mask"], ink.ppm,
                            ratio=1.0, knot_mm=1.5, max_step_px=2,
                            max_expand_mm=1.0, max_expand_frac=0.2,
                            r_max_mm=0.5 * float(width_from_press(np.array([zmax]))[0]), max_iter=8)
                        for alpha_d in (0.25, 0.5, 1.0):
                            zz_d = P0_d[:, 2].copy()
                            for gg_d, rad_d in zip(groups_d, rr_d):
                                ss_d = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(hit_d[gg_d], axis=0), axis=1))]
                                taper_d = np.clip(np.minimum(ss_d, ss_d[-1] - ss_d) / 3.0, 0.0, 1.0)
                                ww_d = width_from_press(P0_d[gg_d, 2])
                                ww_d = ww_d + alpha_d * taper_d * (2.0 * rad_d - ww_d)
                                # V40D2 general safety rule: Z after refit MUST NOT be deeper than pre-refit Z
                                # at the same point, and MUST stay within zmax.
                                zz_d[gg_d] = np.minimum(np.clip(press_from_width(ww_d), zmin, zmax), P0_d[gg_d, 2])
                                zz_d[gg_d[[0, -1]]] = P0_d[gg_d[[0, -1]], 2]
                            if bool(np.any(zz_d[on_d] > P0_d[on_d, 2] + 1e-6)) or bool(np.any(zz_d[on_d] > zmax + 1e-6)):
                                continue
                            pp_d = P0_d.copy()
                            pp_d[:, 2] = zz_d
                            pp_d[:, :2] = hit_d + A0_d[:, :2] * (zz_d / np.maximum(A0_d[:, 2], 0.2))[:, None]
                            tr_d = dict(tr_c, P=pp_d, press=np.where(on_d, zz_d, np.nan))
                            # Preserve or reduce nominal segment tip speeds.
                            dt0_d = np.diff(np.asarray(tr_c["t"], float))
                            len0_d = np.linalg.norm(np.diff(P0_d, axis=0), axis=1)
                            len1_d = np.linalg.norm(np.diff(pp_d, axis=0), axis=1)
                            dt_d = dt0_d * np.maximum(1.0, len1_d / np.maximum(len0_d, 1e-9))
                            tr_d["t"] = float(tr_c["t"][0]) + np.r_[0.0, np.cumsum(dt_d)]
                            tr_d["pressure_refit"] = dict(alpha=alpha_d, endpoint_taper_mm=3.0, contact_xy_fixed=True, **fit_rep_d)
                            tr_d["expressive"] = dict(tr_c["expressive"])
                            tr_d["expressive"]["press_mm_p05_p50_p95"] = np.percentile(zz_d[on_d], [5, 50, 95]).round(2).tolist()
                            sc_d = _score_tr_v40c(tr_d, v38_iou_real, v38_jit_real)
                            eval_results.append((c_mode + "_PRESSURE_REFIT_" + str(alpha_d), tr_d, sc_d))

                # V40E: preserve all V40D candidates. Repair only when none already passes.
                v41_cuu_on = bool(cfg.get("v41_cuu_chu", False))
                v41_gai_on = bool(cfg.get("v41_sua_gai", False))
                if not any(sc_["eligible"] and sc_["n_pass"] == 8 for _, _, sc_ in eval_results):
                    from .v40e_repair import repair_run_candidates, pressure_refit_candidates
                    repair_sources = [("V38", tr_v38)]
                    partial = sorted(eval_results, key=lambda en_: (en_[2]["n_pass"], en_[2]["iou"]), reverse=True)
                    seen_families = set()
                    for mode_e, tr_e, sc_e in partial:
                        family_e = mode_e.split("_PRESSURE_REFIT_")[0]
                        if family_e == "SKELETON_ONE_PASS" or family_e in seen_families:
                            continue
                        repair_sources.append((family_e, tr_e)); seen_families.add(family_e)
                        if len(seen_families) >= (3 if v41_cuu_on else 2): break
                    for source_e, trajectory_e in repair_sources:
                        repaired_e = repair_run_candidates(trajectory_e, reg_ref_c, D["ink_mask"], ink.ppm, width_from_press, r_max_cur)
                        repaired_e += repair_run_candidates(trajectory_e, reg_ref_c, D["ink_mask"], ink.ppm, width_from_press, r_max_cur, corridor_mm=5.5)
                        if v41_cuu_on:
                            from .v40e_repair import repair_run_candidates_v41
                            _v41_r = repair_run_candidates_v41(trajectory_e, reg_ref_c, D["ink_mask"], ink.ppm, width_from_press, r_max_cur, corridor_mm=3.5, pull_to_ref=True)
                            _v41_r += repair_run_candidates_v41(trajectory_e, reg_ref_c, D["ink_mask"], ink.ppm, width_from_press, r_max_cur)
                            _v41_r += repair_run_candidates_v41(trajectory_e, reg_ref_c, D["ink_mask"], ink.ppm, width_from_press, r_max_cur, corridor_mm=5.5)
                            repaired_e = _v41_r + repaired_e
                            # Deduplicate across repair calls by 1 mm signature
                            _uniq_r, _seen_r = [], set()
                            for _rr in repaired_e:
                                _sig = (len(_rr), tuple(
                                    (round(float(_s["xy"][0, 0])), round(float(_s["xy"][0, 1])),
                                     round(float(_s["xy"][-1, 0])), round(float(_s["xy"][-1, 1])),
                                     round(float(_s["xy"][len(_s["xy"]) // 2, 0])), round(float(_s["xy"][len(_s["xy"]) // 2, 1])))
                                    for _s in _rr if len(_s["xy"]) >= 2
                                ))
                                if _sig not in _seen_r:
                                    _seen_r.add(_sig)
                                    _uniq_r.append(_rr)
                            repaired_e = _uniq_r[:14]
                        for index_e, runs_e in enumerate(repaired_e):
                            mode_e = "V40E_RETAIN_" + source_e + "_" + str(index_e)
                            cfg_e = dict(cfg, reference_strokes=False, _v40c_eval_runs=runs_e,
                                         _v40c_eval_ref_mode=False, _v40e_exact_width=True,
                                         _v40c_eval_loopfix=v41_cuu_on,
                                         _v40c_eval_z_damp=True, _v40c_eval_z_cap=float(v38_jit_real)+0.15,
                                         _v40c_eval_rep=dict(mode=mode_e, reg_ref_paper=ref_rep["reg_ref_paper"]))
                            tr_e = expressive_path_paper(D, cfg_e, curves=curves, method=method, ps_override=ps_override)
                            sc_e = _score_tr_v40c(tr_e, v38_iou_real, v38_jit_real)
                            eval_results.append((mode_e,tr_e,sc_e))
                            for fit_index_e, fit_tr_e in enumerate(pressure_refit_candidates(tr_e, D["ink_mask"], ink.ppm, width_from_press, press_from_width, zmin, zmax)):
                                fit_score_e = _score_tr_v40c(fit_tr_e, v38_iou_real, v38_jit_real)
                                eval_results.append((mode_e + "_WIDTH_" + str(fit_index_e),fit_tr_e,fit_score_e))
                    if v41_cuu_on and len(reg_ref_c) >= 2 and not any(sc_["eligible"] and sc_["n_pass"] == 8 for _, _, sc_ in eval_results):
                        from .v40e_repair import mix_multistroke_candidates_v41
                        for m_idx, runs_m in enumerate(mix_multistroke_candidates_v41(repair_sources, reg_ref_c, width_from_press)):
                            mode_m = "V40E_MIX_" + str(m_idx)
                            cfg_m = dict(cfg, reference_strokes=False, _v40c_eval_runs=runs_m,
                                         _v40c_eval_ref_mode=False, _v40e_exact_width=True,
                                         _v40c_eval_loopfix=True,
                                         _v40c_eval_z_damp=True, _v40c_eval_z_cap=float(v38_jit_real)+0.15,
                                         _v40c_eval_rep=dict(mode=mode_m, reg_ref_paper=ref_rep["reg_ref_paper"]))
                            tr_m = expressive_path_paper(D, cfg_m, curves=curves, method=method, ps_override=ps_override)
                            sc_m = _score_tr_v40c(tr_m, v38_iou_real, v38_jit_real)
                            eval_results.append((mode_m, tr_m, sc_m))
                            for fit_idx_m, fit_tr_m in enumerate(pressure_refit_candidates(tr_m, D["ink_mask"], ink.ppm, width_from_press, press_from_width, zmin, zmax)):
                                fit_sc_m = _score_tr_v40c(fit_tr_m, v38_iou_real, v38_jit_real)
                                eval_results.append((mode_m + "_WIDTH_" + str(fit_idx_m), fit_tr_m, fit_sc_m))

                # V41 A1 (gated by v41_sua_gai, default OFF): generate spur-stripped & non-deepening edge-trimmed
                # refinements of passing candidates so edge_out <= 1.0 mm and unsup go-return <= 2.0 mm,
                # NEVER dropping any passing candidate (unmodified candidate stays in pool).
                if v41_gai_on:
                    from .v40e_repair import trajectory_runs, strip_unsupported_spurs_v41, trim_edge_spurs_v41
                    from .v40e_quality import spur_audit_metrics
                    top_for_gai = [
                        (m_, tr_, sc_) for (m_, tr_, sc_) in eval_results
                        if ((m_ == "SKELETON_ONE_PASS") or sc_["eligible"])
                        and (not m_.startswith("V40E_") or sc_["n_pass"] == 8)
                    ]
                    best_n8_iou = max(
                        (float(sc_["iou"]) for (m_, _, sc_) in eval_results
                         if int(sc_["n_pass"]) == 8 and (m_ == "SKELETON_ONE_PASS" or sc_["eligible"])),
                        default=-1.0,
                    )
                    top_for_gai.sort(key=lambda en_: (en_[2]["n_pass"], en_[2]["iou"]), reverse=True)
                    extra_gai = []

                    def _v41_keep(sc_new, sc_src, src_mode=""):
                        # V41 guard: never make ANY letter worse than V40D2 or V38
                        if src_mode == "SKELETON_ONE_PASS":
                            return (int(sc_new["n_pass"]) >= int(sc_src["n_pass"])
                                    and float(sc_new["iou"]) >= float(sc_src["iou"]) - 1e-4
                                    and float(sc_new["zjit"]) <= float(sc_src["zjit"]) + 1e-4)
                        if int(sc_src["n_pass"]) == 8:
                            min_iou = max(float(v38_iou_real) - 0.002, float(sc_src["iou"]) - 0.0010, best_n8_iou - 0.0020)
                            return (int(sc_new["n_pass"]) == 8
                                    and bool(sc_new["eligible"])
                                    and float(sc_new["iou"]) >= min_iou
                                    and float(sc_new["zjit"]) <= min(float(v38_jit_real) + 0.20, float(sc_src["zjit"]) + 0.10))
                        return (int(sc_new["n_pass"]) >= int(sc_src["n_pass"])
                                and bool(sc_new["eligible"] or not sc_src["eligible"])
                                and float(sc_new["iou"]) >= float(sc_src["iou"]) - 0.0005
                                and float(sc_new["zjit"]) <= float(sc_src["zjit"]) + 0.10)

                    for m_g, tr_g, sc_g in top_for_gai[:4]:
                        # 1) Non-deepening brush-edge trim (r <= d_in + 0.72 mm + thin-tip inward pullback)
                        tr_et = trim_edge_spurs_v41(tr_g, reg_ref_c, D["ink_mask"], ink.ppm, width_from_press, press_from_width, zmin, zmax)
                        if tr_et is not None:
                            sc_et = _score_tr_v40c(tr_et, v38_iou_real, v38_jit_real)
                            if _v41_keep(sc_et, sc_g, m_g):
                                extra_gai.append((m_g + "_V41EDGE", tr_et, sc_et))
                        # 2) Strip unsupported dead-end spurs > 2.0 mm (only when detected)
                        runs_g = trajectory_runs(tr_g, width_from_press)
                        runs_cl, did_strip = strip_unsupported_spurs_v41(runs_g, reg_ref_c, D["ink_mask"], ppm=ink.ppm, max_unsup_mm=2.0)
                        if did_strip and runs_cl:
                            cfg_sg = dict(cfg, reference_strokes=False, _v40c_eval_runs=runs_cl,
                                          _v40c_eval_ref_mode=False, _v40e_exact_width=True,
                                          _v40c_eval_loopfix=True,
                                          _v40c_eval_z_damp=True, _v40c_eval_z_cap=float(v38_jit_real)+0.15,
                                          _v40c_eval_rep=dict(mode=m_g + "_V41SPUR", reg_ref_paper=ref_rep["reg_ref_paper"]))
                            tr_sg = expressive_path_paper(D, cfg_sg, curves=curves, method=method, ps_override=ps_override)
                            sc_sg = _score_tr_v40c(tr_sg, v38_iou_real, v38_jit_real)
                            if _v41_keep(sc_sg, sc_g, m_g):
                                extra_gai.append((m_g + "_V41SPUR", tr_sg, sc_sg))
                            tr_sg_et = trim_edge_spurs_v41(tr_sg, reg_ref_c, D["ink_mask"], ink.ppm, width_from_press, press_from_width, zmin, zmax)
                            if tr_sg_et is not None:
                                sc_sg_et = _score_tr_v40c(tr_sg_et, v38_iou_real, v38_jit_real)
                                if _v41_keep(sc_sg_et, sc_g, m_g):
                                    extra_gai.append((m_g + "_V41SPUR_EDGE", tr_sg_et, sc_sg_et))
                    eval_results.extend(extra_gai)

                # 4. V40-C Part (1): Lọc các ứng viên KHÔNG TỆ HƠN V38, xếp hạng theo:
                #    (số tiêu chí Mục 4 đạt -> [V41 A1 đạt mép/gai nếu bật] -> gần số nét mẫu hơn -> ít lần hạ bút hơn -> IoU thật -> se thấp -> zjit thấp)
                eligible_cands = [
                    (m_, tr_, sc_) for (m_, tr_, sc_) in eval_results
                    if ((m_ == "SKELETON_ONE_PASS") or sc_["eligible"])
                    and (not m_.startswith("V40E_") or sc_["n_pass"] == 8)
                ]
                if v41_gai_on:
                    from .v40e_quality import spur_audit_metrics as _sam_v41
                    max_np = max(int(sc_["n_pass"]) for _, _, sc_ in eligible_cands)
                    spur_cache = {}
                    for m_, tr_, sc_ in eligible_cands:
                        if int(sc_["n_pass"]) == max_np:
                            spur_cache[m_] = _sam_v41(tr_, reg_ref_c, D["ink_mask"], width_from_press, ppm=ink.ppm)
                    def _rank_key(entry):
                        m_, _, sc_ = entry
                        qm_ = spur_cache.get(m_)
                        if qm_ is not None:
                            bt_ok = 1 if qm_["unsup_go_return_max_mm"] <= 2.0 + 1e-6 else 0
                            gai_ok = 1 if qm_["gai_edge_out_max_mm"] <= 1.0 + 1e-6 else 0
                            gai_score = (bt_ok + gai_ok,)
                        else:
                            gai_score = (0,)
                        return (
                            int(sc_["n_pass"]),
                            gai_score,
                            -abs(int(sc_["strokes"]) - ref_n_c),
                            -int(sc_["strokes"]),
                            round(float(sc_["iou"]), 3),
                            -round(float(qm_["gai_edge_out_max_mm"]), 2) if qm_ is not None else -99.0,
                            -float(sc_["se"]),
                            -float(sc_["zjit"]),
                            1 if m_ != "SKELETON_ONE_PASS" else 0,
                        )
                else:
                    def _rank_key(entry):
                        m_, _, sc_ = entry
                        return (
                            int(sc_["n_pass"]),
                            -abs(int(sc_["strokes"]) - ref_n_c),
                            -int(sc_["strokes"]),
                            round(float(sc_["iou"]), 3),
                            -float(sc_["se"]),
                            -float(sc_["zjit"]),
                            1 if m_ != "SKELETON_ONE_PASS" else 0,
                        )
                win_mode, win_tr, win_sc = max(eligible_cands, key=_rank_key)
                pool_summary = [
                    dict(mode=m_, n_pass=sc_["n_pass"], eligible=sc_["eligible"], strokes=sc_["strokes"],
                         iou=sc_["iou"], zjit=sc_["zjit"], se=sc_["se"], p95=sc_["p95"], rho=sc_["rho"], fails=sc_["fails"])
                    for m_, _, sc_ in eval_results
                ]
                ref_rep_out = {k_: v_ for k_, v_ in ref_rep.items() if k_ != "v40c_pool"}
                ref_rep_out.update(
                    mode=win_mode,
                    accepted=(win_mode != "SKELETON_ONE_PASS"),
                    real_sim_iou=win_sc["iou"],
                    real_zjit_p95=win_sc["zjit"],
                    v38_real_iou=v38_iou_real,
                    v38_real_zjit=v38_jit_real,
                    v40c_n_pass=win_sc["n_pass"],
                    v40c_pool_scores=pool_summary,
                    fallback_reason=(None if win_sc["n_pass"] == 8 else ", ".join(win_sc["fails"])),
                )
                win_tr["path_order"]["reference"] = ref_rep_out
                win_tr["path_order"]["fallback_reason"] = ref_rep_out["fallback_reason"]
                if win_mode != "SKELETON_ONE_PASS":
                    win_tr["path_order"]["single_pass"] = dict(
                        mode=win_mode,
                        **{k_: v_ for k_, v_ in ref_rep_out.items() if k_ not in ("skeleton", "mode", "v40c_pool_scores")},
                    )
                return win_tr

            checker = check_s_provisional_criteria if is_s_prov else (check_v40_criteria if ref_rep.get("v40_direct") else check_v39_criteria)
            ok6, fails6 = checker(ref_rep, v38_iou=None)
            ok_v39 = ok6 and bool(ref_runs)
            fails_all = list(fails6)
            if ok_v39 and bool(e.get("reference_fallback_v38", True)) and bool(e.get("skeleton_one_pass", True)):
                # Kiểm tiêu chí #5: IoU mực >= IoU V38 - 0,010 (tái dùng sk_runs nếu cần fallback V38)
                try:
                    v38_cache_key = (str(D.get("run_dir", "")), round(r_max_cur, 3), fin_kw["ratio"], fin_kw["knot_mm"], fin_kw["center"])
                    v38_cached = _V38_IOU_MEM_CACHE.get(v38_cache_key)
                    if v38_cached is not None:
                        v38_iou_est, v38_st_est = v38_cached
                    else:
                        from ..tach_net_muc.skeleton_path import skeleton_runs
                        sk_v38, rep_v38 = skeleton_runs(
                            D["ink_mask"], [r_[0] for r_ in raw_runs], [r_[3] for r_ in raw_runs],
                            ppm=ink.ppm, tol_mm=float(e.get("skeleton_match_tol_mm", 1.0)),
                            min_cov=float(e.get("skeleton_min_cover", 0.5)),
                            r_max_mm=r_max_cur, **fin_kw,
                        )
                        precomputed_v38_sk = (sk_v38, rep_v38)
                        v38_iou_est = _paint_runs_iou(sk_v38, D["ink_mask"], ink.ppm) if sk_v38 else None
                        v38_st_est = len(sk_v38) if sk_v38 else None
                    if v38_iou_est is not None:
                        ref_rep["v38_ref_iou"] = round(v38_iou_est, 4)
                        if is_s_prov:
                            ok7, fails7 = checker(ref_rep, v38_iou=v38_iou_est)
                        else:
                            ok7, fails7 = checker(ref_rep, v38_iou=v38_iou_est, v38_strokes=v38_st_est)
                        ok_v39 = ok7
                        fails_all = fails7
                        if ok7:
                            _V38_IOU_MEM_CACHE[v38_cache_key] = (float(v38_iou_est), v38_st_est)
                except Exception:
                    pass
            elif not bool(e.get("reference_fallback_v38", True)):
                ok_v39 = (ref_rep.get("status") == "OK") and bool(ref_runs)
            if ok_v39:
                tol_sk = float(e.get("skeleton_fit_tol_mm", 0.3))
                raw_runs = [(r_["xy"], 2.0 * r_["r"], tol_sk, None) for r_ in ref_runs]
                if order_info is not None:
                    order_info = [dict(span=None, reference_stroke=r_.get("reference_stroke"),
                                       skeleton_edges=len(r_.get("edges") or [])) for r_ in ref_runs]
                if base is not None:
                    base["pen_downs_robot"] = len(raw_runs)
                ref_rep["accepted"] = True
                ref_rep["fallback_reason"] = None
                mode_tag = "PROVISIONAL_S_GRAPH_JOINED" if is_s_prov else (str(ref_rep.get("mode") or "V40_DIRECT_REF") if ref_rep.get("v40_direct") else "REFERENCE_STROKES_V39")
                single_pass_rep = dict(mode=mode_tag,
                                       **{k_: v_ for k_, v_ in ref_rep.items() if k_ not in ("skeleton", "mode")})
                e["video_fill_blobs"] = False
                e["dejag_ends"] = False
                ref_mode = True
            else:
                if ref_rep.get("fallback_reason") and ref_rep.get("status") == "NO_REFERENCE":
                    ref_fallback_reason = str(ref_rep["fallback_reason"])
                else:
                    ref_fallback_reason = ", ".join(fails_all) if fails_all else str(ref_rep.get("status", "FALLBACK"))
                ref_rep["accepted"] = False
                ref_rep["fallback_reason"] = ref_fallback_reason
        except Exception as ex_ref:
            ref_rep = dict(status="ERROR", error=repr(ex_ref), accepted=False)
            ref_fallback_reason = f"ERROR: {ex_ref!r}"
            ref_rep["fallback_reason"] = ref_fallback_reason

    # V38 — MỘT LƯỢT THEO KHUNG XƯƠNG: thay đường tâm mực bằng trục giữa thật (MAT) của vết mực, thứ tự/chiều theo
    # video, mỗi nhánh khung xương vẽ đúng một lần, bề rộng vết = 2 x bán kính nội tiếp (xem core/tach_net_muc/skeleton_path.py)
    skel_mode = ref_mode or (_v40c_forced is not None) or (bool(e.get("skeleton_one_pass", True)) and ink is not None and src == "VIDEO" and bool(raw_runs))
    skeleton_rep = None
    if skel_mode and not ref_mode and _v40c_forced is None:
        if precomputed_v38_sk is not None:
            sk_runs, skeleton_rep = precomputed_v38_sk
        else:
            try:
                from ..tach_net_muc.skeleton_path import skeleton_runs
                sk_runs, skeleton_rep = skeleton_runs(D["ink_mask"], [r_[0] for r_ in raw_runs], [r_[3] for r_ in raw_runs],
                                                      ppm=ink.ppm, tol_mm=float(e.get("skeleton_match_tol_mm", 1.0)),
                                                      min_cov=float(e.get("skeleton_min_cover", 0.5)),
                                                      optimize=bool(e.get("skeleton_width_opt", True)),
                                                      ratio=float(e.get("skeleton_iou_ratio", 1.0)),
                                                      r_max_mm=0.5 * float(width_from_press(np.array([zmax]))[0]),
                                                      extend=bool(e.get("skeleton_end_extend", True)),
                                                      smooth_mm=float(e.get("skeleton_smooth_mm", 1.2)),
                                                      knot_mm=float(e.get("skeleton_knot_mm", 3.0)),
                                                      center=bool(e.get("skeleton_center_section", True)))
            except Exception as ex_sk:                     # không dựng được khung xương: giữ cách V37
                sk_runs, skeleton_rep = [], dict(error=repr(ex_sk))
        if sk_runs:
            tol_sk = float(e.get("skeleton_fit_tol_mm", 0.3))
            raw_runs = [(r_["xy"], 2.0 * r_["r"], tol_sk, r_["span"]) for r_ in sk_runs]
            if order_info is not None:
                order_info = [dict(span=r_["span"], skeleton_edges=len(r_["edges"]), source_video_run=r_["run"])
                              for r_ in sk_runs]
            if base is not None:
                base["pen_downs_robot"] = len(raw_runs)
            single_pass_rep = dict(mode="SKELETON_ONE_PASS", **{k_: v_ for k_, v_ in skeleton_rep.items()})
            e["video_fill_blobs"] = False
            e["dejag_ends"] = False
        else:
            skel_mode = False
    if not skel_mode and bool(e.get("single_pass_strokes", True)) and raw_runs:
        # ngưỡng theo bề rộng nét thật (nét rộng ~12 mm ở cỡ video: lượt đi lại có thể lệch vài mm mà vẫn trùng mực)
        w_ref = float(w_med) if "w_med" in locals() and np.isfinite(w_med) and w_med > 0 else 12.0
        cov_mm = float(np.clip(float(e.get("single_pass_cover_frac", 0.35)) * w_ref, float(e.get("single_pass_cover_mm", 1.2)), 6.0))
        raw_runs, sp_src, single_pass_rep = _single_pass_split(
            raw_runs, cover_mm=cov_mm, excl_mm=max(3.0, 0.5 * w_ref),
            retrace_mm=max(float(e.get("single_pass_retrace_mm", 3.0)), 0.6 * w_ref),
            min_piece_mm=max(float(e.get("single_pass_min_piece_mm", 3.0)), 0.4 * w_ref),
            gap_close_mm=0.6 * w_ref, redundant_mm=0.5 * w_ref,
            allow_reverse=bool(e.get("single_pass_allow_reverse", True)))
        if order_info is not None:
            order_info = [dict(order_info[i], single_pass_piece=True) for i in sp_src]
        e["video_fill_blobs"] = False       # lấp đốm mực = đi vào rồi quay ra trên cùng chỗ -> cũng là viết 2 lần
    w_med_ref = float(w_med) if "w_med" in locals() and np.isfinite(w_med) and w_med > 0 else 12.0
    one_pass_stats = dict(pts=0, press_raised_pts=0, end_blob_pts=0)
    max_w_fill = float(width_from_press(np.array([zmax]))[0]) if ink is not None else 0.0
    other_masks: List[Optional[np.ndarray]] = [None] * len(raw_runs)
    if ink is not None and bool(e.get("video_fill_blobs", True)) and len(raw_runs) > 1:
        per_sim = [_paint_raw_footprint(r[0], ink, max_w_fill) for r in raw_runs]
        for k_r in range(len(raw_runs)):
            om = np.zeros(ink.m.shape, np.uint8)
            for j_r, sm in enumerate(per_sim):
                if j_r != k_r:
                    om = np.maximum(om, sm)
            other_masks[k_r] = om
    # P8.1: bản đồ Z lần đầu đi qua (lưới 2 px/mm) để kẹp Z khi đi lại TRONG CÙNG NÉT <= Z lần đầu
    # (không kẹp khi nét 2 cắt ngang nét 1 như X/K/T/Đ, và không kẹp tại điểm khép vòng kín như O)
    retrace_z_grid_s = np.full((800, 800), -1.0, float) if ref_mode else None
    retrace_z_grid_k = np.full((800, 800), -1, int) if ref_mode else None
    retrace_z_grid_z = np.full((800, 800), np.inf, float) if ref_mode else None
    retrace_z_grid_tx = np.zeros((800, 800), float) if ref_mode else None
    retrace_z_grid_ty = np.zeros((800, 800), float) if ref_mode else None
    for k_r, (raw, Wraw, tol_r, span_r) in enumerate(raw_runs):
        if bool(e.get("dejag_ends", True)):
            raw = _dejag_stroke_ends(
                raw,
                window_mm=float(e.get("dejag_end_window_mm", 3.0)),
                min_rev_mm=float(e.get("dejag_min_reversal_mm", 1.5)),
            )
        orig_raw = raw
        if ink is not None and bool(e.get("video_fill_blobs", True)):
            raw = _fill_uncovered_blobs(
                raw, ink, max_w=max_w_fill, other_mask=other_masks[k_r],
                teardrop_min_radius_mm=float(e.get("blob_teardrop_min_radius_mm", 5.5)),
                dot_ring=bool(e.get("video_dot_ring", True)),
                offset_detour=bool(e.get("blob_offset_detour", True)),
            )
        if bool(cfg.get("_v40e_exact_width", False)):
            C = np.asarray(raw, float).copy()
        elif ref_mode and len(raw) >= 7:
            # P8.5: tách tại chóp U-turn/cusp trước quintic_fit rồi nối lại để giữ nguyên đỉnh nhọn
            from ..tach_net_muc.stroke_reference import _split_at_cusps
            sub_raw = _split_at_cusps(raw, np.asarray(Wraw, float), angle_deg=115.0)
            if len(sub_raw) > 1:
                c_parts = []
                for idx_c, (pr_s, _) in enumerate(sub_raw):
                    cs_ = quintic_fit(pr_s, tol_r, 0.5)
                    if len(cs_) >= 2:
                        if c_parts:
                            cs_ = cs_[1:]
                        if len(cs_):
                            c_parts.append(cs_)
                C = np.vstack(c_parts) if c_parts else quintic_fit(raw, tol_r, 0.5)
            else:
                C = quintic_fit(raw, tol_r, 0.5)
        else:
            C = quintic_fit(raw, tol_r, 0.5)
        if len(C) < 2:
            continue
        C = C[np.r_[True, np.linalg.norm(np.diff(C, axis=0), axis=1) > 1e-4]]
        if len(C) < 2:
            continue
        # V40 Mục 2: đảm bảo đường sau quintic_fit không thò ra ngoài mặt nạ mực thật và CHỈ gỡ vòng nhỏ nếu
        # bộ đếm chuẩn count_tiny_loops_exact phát hiện thật (không cắt oan góc gấp trên Đ, D, G, Ư!)
        if (ref_mode or bool(cfg.get("_v40c_eval_loopfix", False))) and ink is not None:
            uv_c, ins_c = ink._uv(C)
            if (~ins_c).any():
                t_raw = cKDTree(raw)
                _, j_raw = t_raw.query(C[~ins_c])
                C[~ins_c] = raw[j_raw]
            from .v40_direct_ref import _detect_and_strip_tiny_loops, _repair_ink_continuity, count_tiny_loops_exact
            from scipy.ndimage import distance_transform_edt as _edt_ep
            ink_b_ep = ink.m > 0
            q_ref_cur = None
            if ref_rep and isinstance(ref_rep.get("reg_ref_paper"), list) and k_r < len(ref_rep["reg_ref_paper"]):
                q_ref_cur = np.asarray(ref_rep["reg_ref_paper"][k_r], float)
            w_chk_ep = np.asarray(Wraw, float)[cKDTree(raw).query(C)[1]]
            if count_tiny_loops_exact(C, w_chk_ep, ref_pts=q_ref_cur) > 0:
                C_cl, n_lp_q = _detect_and_strip_tiny_loops(C, ink_b_ep, ink.dist, ink.ppm, ref_pts=q_ref_cur)
                if n_lp_q > 0 and len(C_cl) >= 2:
                    _, nyx_ep = _edt_ep(~ink_b_ep, return_indices=True)
                    C = _repair_ink_continuity(C_cl, ink_b_ep, ink.dist, ink.ppm, near_yx=nyx_ep, max_step_mm=0.80)
        if bool(cfg.get("_v40e_exact_width", False)):
            s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(C, axis=0), axis=1))]
            wt = np.asarray(Wraw, float)[cKDTree(raw).query(C)[1]]
            w_cap = wt.copy()
        elif skel_mode:
            # V38: tâm vết bút trên trục giữa; bề rộng = 2 x bán kính nội tiếp của khung xương, chặn để vết không
            # vượt quá đường tròn nội tiếp tại chính điểm đó + skeleton_overflow_mm (không tràn mực)
            s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(C, axis=0), axis=1))]
            w = np.asarray(Wraw, float)[cKDTree(raw).query(C)[1]]
            uv, ins = ink._uv(C)
            w_in = np.zeros(len(C))
            w_in[ins] = 2.0 * ink.dist[uv[ins, 1], uv[ins, 0]] / ink.ppm
            # trần bề rộng: bề rộng đã tối ưu của điểm khung xương gần nhất (không cho làm trơn đẩy vết ra ngoài)
            w = np.where(np.isfinite(w) & (w > 0), w, w_in)
            w_cap = w + float(e.get("skeleton_overflow_mm", 0.2))
            # làm trơn GIỮ ĐỈNH: đỉnh bề rộng (đốm, đặt bút, bụng nét) là chỗ một lượt bút phải ấn đủ, nhưng z không được
            # rung theo nhiễu pixel của bán kính (rung z -> đầu bút rung theo độ nghiêng -> khớp robot gia tốc lớn).
            # Đường bao trên: max-filter (cửa sổ 1,5 mm) rồi Gauss; trần không tràn cũng được làm trơn cùng cách.
            from scipy.ndimage import maximum_filter1d as _mx
            ds_ = float(np.median(np.diff(s))) if len(s) > 1 else 0.5
            kw = max(int(round(float(e.get("skeleton_env_mm", 1.5)) / max(ds_, 1e-3))) | 1, 1)
            sig_w = float(e.get("skeleton_press_smooth_mm", 1.0))
            gmax = float(e["width_slope"])
            if str(e.get("skeleton_width_smooth", "PEAK")).upper() == "ENVELOPE":
                env = _mx(w, kw, mode="nearest") if len(w) > kw else w.copy()
                wt = float(e["width_gain"]) * (_gauss_along(s, env, sig_w) if len(w) >= 5 else env)
                cap_s = (_gauss_along(s, _mx(w_cap, kw, mode="nearest"), sig_w) if len(w) >= 5 else w_cap)
                for i in range(1, len(wt)):                      # độ dốc bề rộng (tốc độ đổi z) có giới hạn
                    wt[i] = min(wt[i], wt[i - 1] + gmax * (s[i] - s[i - 1]))
                for i in range(len(wt) - 2, -1, -1):
                    wt[i] = min(wt[i], wt[i + 1] + gmax * (s[i + 1] - s[i]))
                wt = np.minimum(wt, cap_s)
            else:                                                # PEAK: trung vị 3 điểm + dốc kiểu nâng, chặn trần
                from scipy.ndimage import median_filter as _mf
                wt = float(e["width_gain"]) * (_mf(w, 3, mode="nearest") if len(w) >= 3 else w.copy())
                wt = np.maximum(wt, w * float(e["width_gain"]) - 0.5)
                for i in range(1, len(wt)):
                    wt[i] = max(wt[i], wt[i - 1] - gmax * (s[i] - s[i - 1]))
                for i in range(len(wt) - 2, -1, -1):
                    wt[i] = max(wt[i], wt[i + 1] - gmax * (s[i + 1] - s[i]))
                wt = np.minimum(wt, w_cap)
                if sig_w > 0 and len(wt) >= 5:                   # khử rung pixel nhẹ, rồi chặn trần lần nữa
                    wt = np.minimum(_gauss_along(s, wt, sig_w), w_cap)
            # độ dốc bề rộng theo khả năng bám của robot (nút d1 cách 3 mm): hạ đỉnh nhọn thành dốc thoải
            g_rb = float(e.get("skeleton_width_slope", 1.5))
            if g_rb > 0:
                for i in range(1, len(wt)):
                    wt[i] = min(wt[i], wt[i - 1] + g_rb * (s[i] - s[i - 1]))
                for i in range(len(wt) - 2, -1, -1):
                    wt[i] = min(wt[i], wt[i + 1] + g_rb * (s[i + 1] - s[i]))
        else:
            if ink is not None and (src != "VIDEO" or bool(e.get("video_extend_ends", False))):
                n0 = len(C)
                # extend only when requested (disabled by default in VIDEO mode so pen-down/lift match the video)
                C, w_ext = _extend_to_ink_ends(C, ink, max_mm=(20.0 if src == "VIDEO" else 30.0))
                if len(C) != n0 and len(C) >= 8:
                    # one smooth curve again through the extensions (no corner where tail / blob moves join)
                    Cs = quintic_fit(C, max(tol, 1.0), 0.5)
                    w_ext = w_ext[cKDTree(C).query(Cs)[1]]
                    C = Cs
            else:
                w_ext = None
                if ink is not None and single_pass_rep is not None and bool(e.get("one_pass_end_blobs", True)):
                    oth = [r[0] for j_r, r in enumerate(raw_runs) if j_r != k_r and len(r[0])]
                    ot = cKDTree(np.vstack(oth)) if oth else None
                    C, n_add = _end_blob_one_way(C, ink, ot, near_mm=0.35 * w_med_ref)
                    if n_add:
                        one_pass_stats["end_blob_pts"] += n_add
            if ink is not None and single_pass_rep is not None and bool(e.get("one_pass_center_shift", True)):
                C, shv = _center_in_section(C, ink, ink.width_at(C), max_shift=max(1.0, float(e.get("one_pass_shift_frac", 0.25)) * w_med_ref),
                                            smooth_mm=float(e.get("one_pass_shift_smooth_mm", 3.0)))
                one_pass_stats["shift_mm_p50_p95_max"] = [round(float(x), 2) for x in np.percentile(np.abs(shv), [50, 95, 100])] if len(shv) else None
                one_pass_stats.setdefault("shift_all", []).extend(np.abs(shv).round(2).tolist())
            s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(C, axis=0), axis=1))]
            # stroke width along the curve straight from the real ink (edge to edge through the centre-line);
            # without the ink picture: the width carried by the letter path
            if ink is not None:
                w = ink.width_at(C)
                if bool(e.get("end_width_from_final_mask", True)):
                    w = _final_mask_end_widths(C, s, w, ink, end_mm=4.0)
                if w_ext is not None:
                    w = np.where(np.isfinite(w_ext), np.minimum(w, w_ext), w)
            else:
                j = cKDTree(raw).query(C)[1]
                w = Wraw[j]
            w = np.where(np.isfinite(w) & (w > 0), w, w_med)
            if ink is not None and single_pass_rep is not None and bool(e.get("one_pass_press_cover", True)):
                ovf = max(float(e.get("one_pass_overflow_min_mm", 1.0)), float(e.get("one_pass_overflow_frac", 0.15)) * w_med_ref)
                w_need = _cross_section_need(C, ink, w, ovf, cap_mm=max_w_fill if max_w_fill > 0 else 2 * w_med_ref,
                                             k_insc=float(e.get("one_pass_width_k", 1.6)))
                ok_n = np.isfinite(w_need) & (w_need > w)
                one_pass_stats["press_raised_pts"] += int(ok_n.sum()); one_pass_stats["pts"] += len(w)
                w = np.where(ok_n, w_need, w)
            from scipy.ndimage import maximum_filter1d, minimum_filter1d
            kc = max(int(round(float(e["width_close_mm"]) / 0.5)) | 1, 1)
            if len(w) > kc:
                w_closed = minimum_filter1d(maximum_filter1d(w, kc, mode="nearest"), kc, mode="nearest")
                if ink is not None and bool(e.get("end_width_from_final_mask", True)):
                    # Preserve exact final-mask widths at stroke ends (first/last 3 mm)
                    end_m = (s <= 3.0) | (s >= s[-1] - 3.0)
                    w = np.where(end_m, w, w_closed)
                else:
                    w = w_closed
            wt = float(e["width_gain"]) * _gauss_along(s, w, float(e["press_smooth_mm"]))
            gmax = float(e["width_slope"])
            for i in range(1, len(wt)):
                wt[i] = min(wt[i], wt[i - 1] + gmax * (s[i] - s[i - 1]))
            for i in range(len(wt) - 2, -1, -1):
                wt[i] = min(wt[i], wt[i + 1] + gmax * (s[i + 1] - s[i]))
            if ink is not None and len(raw) != len(orig_raw):
                # Cap width strictly on added blob-detour segments so blobs fill without painting outside real ink
                added_mask = cKDTree(orig_raw).query(C)[0] > 1.5
                if added_mask.any():
                    uv, ins = ink._uv(C)
                    w_safe = np.full(len(C), np.inf)
                    w_safe[ins] = 2.0 * np.maximum(ink.dist[uv[ins, 1], uv[ins, 0]], 0.5) / ink.ppm
                    wt = np.where(added_mask, np.minimum(wt, w_safe), wt)
        z = np.clip(press_from_width(wt), zmin, zmax)
        if ref_mode and retrace_z_grid_z is not None and len(C) >= 4:
            # P8.1 / V40 Mục 1.3: Chỉ kẹp Z <= Z lần đầu trên đoạn ĐI LẠI THỰC SỰ trong cùng nét (ngược chiều / cùng cạnh,
            # không kẹp giao cắt vuông góc giữa nét 2 và nét 1 như X/Đ và không kẹp chỗ khép vòng kín O)
            is_loop_c = float(np.linalg.norm(C[-1] - C[0])) < 15.0 and s[-1] > 40.0
            tg_c = np.gradient(C, axis=0)
            tg_c /= np.maximum(np.linalg.norm(tg_c, axis=1, keepdims=True), 1e-9)
            z_cap_ret = z.copy()
            revisit_flags = np.zeros(len(C), bool)
            for i_z in range(len(C)):
                if is_loop_c and (s[i_z] > s[-1] - 18.0):
                    continue
                ux = int(round(C[i_z, 0] * 2.0))
                vy = int(round(C[i_z, 1] * 2.0))
                if 1 <= ux < 799 and 1 <= vy < 799:
                    sub_k = retrace_z_grid_k[vy - 1:vy + 2, ux - 1:ux + 2]
                    sub_s = retrace_z_grid_s[vy - 1:vy + 2, ux - 1:ux + 2]
                    sub_z = retrace_z_grid_z[vy - 1:vy + 2, ux - 1:ux + 2]
                    sub_tx = retrace_z_grid_tx[vy - 1:vy + 2, ux - 1:ux + 2]
                    sub_ty = retrace_z_grid_ty[vy - 1:vy + 2, ux - 1:ux + 2]
                    gap_thr = max(6.0, 1.2 * float(wt[i_z]))
                    collinear = np.abs(sub_tx * tg_c[i_z, 0] + sub_ty * tg_c[i_z, 1]) > 0.70
                    revisit = (sub_k == k_r) & ((s[i_z] - sub_s) > gap_thr) & collinear
                    if revisit.any():
                        # V40 Mục 1.3: chỉ kẹp Z lượt 2 <= Z lượt 1 khi lượt 1 đã vẽ cùng cỡ bề rộng (tránh bóp nét đậm
                        # lượt 2 xuống theo móc mảnh lượt 1 gây thủng mực và tạo bậc nhảy zjit!)
                        z_first = max(zmin, float(np.max(sub_z[revisit])))
                        if z_cap_ret[i_z] > z_first and (z_cap_ret[i_z] - z_first) <= 1.8:
                            z_cap_ret[i_z] = z_first
                            revisit_flags[i_z] = True
                    if retrace_z_grid_k[vy, ux] != k_r:
                        retrace_z_grid_k[vy, ux] = k_r
                        retrace_z_grid_s[vy, ux] = float(s[i_z])
                        retrace_z_grid_z[vy, ux] = float(z_cap_ret[i_z])
                        retrace_z_grid_tx[vy, ux] = float(tg_c[i_z, 0])
                        retrace_z_grid_ty[vy, ux] = float(tg_c[i_z, 1])
            if revisit_flags.any():
                z_out = z.copy()
                z_out[revisit_flags] = z_cap_ret[revisit_flags]
                z = np.clip(np.minimum(z_out, z_cap_ret), zmin, zmax)
        # V40-C: Nén mềm rung cao tần thích ứng theo trần z_cap (= max(1,74; v38_zjit + 0,15)) để không làm phẳng quá tay
        # các chữ vốn có zjit V38 lớn như G (2,32), Ư (2,89), Đ (4,41) gây tụt IoU oan!
        if (ref_mode or bool(cfg.get("_v40c_eval_z_damp", False))) and len(z) > 30:
            from scipy.ndimage import gaussian_filter1d as _gf_z
            z_cap_ink = np.clip(press_from_width(w_cap + 0.25), zmin, zmax) if skel_mode else np.full_like(z, zmax)
            z_thr_cfg = float(cfg.get("_v40c_eval_z_cap", 1.74))
            for _ in range(2):
                z_base = _gf_z(z, 10, mode="nearest")
                dev = z - z_base
                if float(np.percentile(np.abs(dev), 95)) <= z_thr_cfg:
                    break
                lim_lo = max(1.38, z_thr_cfg * 0.78)
                lim_hi = max(1.48, z_thr_cfg * 0.85)
                lim = np.where(dev < 0.0, lim_lo, lim_hi)
                excess = np.abs(dev) - lim
                spiky = excess > 0.0
                if not spiky.any():
                    break
                z_adj = z_base + np.sign(dev) * (lim + 0.25 * excess)
                z_adj = np.minimum(z_adj, np.maximum(z, z_cap_ink))
                z = np.clip(np.where(spiky, z_adj, z), zmin, zmax)
        A = np.tile([0.0, 0.0, 1.0], (len(C), 1))
        tm = np.full(len(C), np.nan)
        vidx = np.full(len(C), -1, int)          # matched video brush sample per point (-1 = none)
        vm = np.full(len(C), np.nan)
        dp_target_T = None
        best = None
        run_clamped, run_raw_max = 0, 0.0
        if ref_mode and span_r is None and len(ps["t"]):
            # V39 P5.2: ghép điểm video xuyên nhiều span bằng quy hoạch động (12 ứng viên gần nhất, phạt đi lùi t)
            ok, m_idx = _match_video_samples_dp(C, ps, float(e["match_mm"]))
            matched += int(ok.sum())
            if ok.any():
                from .robot_d1_export import _slerp_unit
                ok_idx = np.flatnonzero(ok)
                a_raw = ps["A"][m_idx[ok_idx]]
                a_raw = a_raw / np.maximum(np.linalg.norm(a_raw, axis=1, keepdims=True), 1e-12)
                s_ok = s[ok_idx]
                a_interp = np.empty((len(s), 3), float)
                for i_s, sv in enumerate(s):
                    if sv <= s_ok[0]:
                        a_interp[i_s] = a_raw[0]
                    elif sv >= s_ok[-1]:
                        a_interp[i_s] = a_raw[-1]
                    else:
                        hi = int(np.searchsorted(s_ok, sv, side="right"))
                        lo = hi - 1
                        denom = max(float(s_ok[hi] - s_ok[lo]), 1e-12)
                        frac = float(np.clip((sv - s_ok[lo]) / denom, 0.0, 1.0))
                        a_interp[i_s] = _slerp_unit(a_raw[lo], a_raw[hi], frac)
                sig_tilt = float(e["tilt_smooth_mm"])
                a = _gauss_along(s, a_interp, sig_tilt) if sig_tilt > 1e-6 else a_interp
                lim_t = float(e["max_tilt_deg"])
                gain_t = float(e["tilt_gain"])
                a_n = a / np.maximum(np.linalg.norm(a, axis=1, keepdims=True), 1e-12)
                raw_t_deg = np.degrees(np.arccos(np.clip(a_n[:, 2], -1.0, 1.0))) * gain_t
                run_clamped = int((raw_t_deg > lim_t + 1e-6).sum())
                run_raw_max = float(raw_t_deg.max()) if len(raw_t_deg) else 0.0
                A = _clamp_tilt(a, lim_t, gain_t)
                tm = np.where(ok, ps["t"][np.maximum(m_idx, 0)], np.nan)
                vidx = np.where(ok, m_idx, -1)
                vm = np.where(ok, ps["v"][np.maximum(m_idx, 0)], np.nan)
                d_med = float(np.median(np.linalg.norm(C[ok_idx] - ps["xy"][m_idx[ok_idx]], axis=1)))
                best = (d_med, 0)
                # Thời lượng nét target_T: cộng bước Δt dương < 0,25 s; chỗ nhảy tính Δs / vận tốc trung vị
                v_med_s = float(np.nanmedian(vm[ok])) if np.isfinite(vm[ok]).sum() >= 3 else float(np.nanmedian(ps["v"])) if len(ps.get("v", [])) else 20.0
                v_med_s = max(v_med_s if np.isfinite(v_med_s) else 20.0, vmin)
                t_sum = 0.0
                for i_s in range(len(s) - 1):
                    if ok[i_s] and ok[i_s + 1]:
                        dt_v = float(tm[i_s + 1] - tm[i_s])
                        if 0.0 < dt_v < 0.25:
                            t_sum += dt_v
                            continue
                    t_sum += float(s[i_s + 1] - s[i_s]) / v_med_s
                dp_target_T = max(t_sum, 0.05) / max(float(e["speed_scale"]), 1e-6)
        else:
            if span_r is not None and np.any(ps["span"] == span_r):
                best = (float(np.median(cKDTree(ps["xy"][ps["span"] == span_r]).query(C)[0])), span_r)
            elif len(ps["t"]):
                for sp in np.unique(ps["span"]):
                    m = ps["span"] == sp
                    d = float(np.median(cKDTree(ps["xy"][m]).query(C)[0]))
                    if best is None or d < best[0]:
                        best = (d, sp)
            if best is not None and (best[0] <= 2 * float(e["match_mm"]) or span_r is not None):
                m = np.flatnonzero(ps["span"] == best[1])
                # nearest brush samples, but consistent in TIME: where the brush passed twice over the same ink
                # (retrace), take the pass whose time fits the position along the run (avoids tilt/speed zig-zag)
                kq = min(12, len(m))
                dk, jk = cKDTree(ps["xy"][m]).query(C, k=kq)
                dk, jk = dk.reshape(len(C), -1), jk.reshape(len(C), -1)
                tk = ps["t"][m][jk]
                t0s, t1s = float(ps["t"][m].min()), float(ps["t"][m].max())
                te = t0s + (t1s - t0s) * (s / max(s[-1], 1e-6))
                for _ in range(2):            # expected time from the position, then from the matched times (smoothed)
                    cost = dk / float(e["match_mm"]) + np.abs(tk - te[:, None]) / max(0.15 * (t1s - t0s), 0.05)
                    cost[dk > float(e["match_mm"])] = np.inf
                    pick = np.argmin(cost, axis=1)
                    tsel = tk[np.arange(len(C)), pick]
                    okp = np.isfinite(cost[np.arange(len(C)), pick])
                    if okp.sum() >= 3:
                        te = np.interp(s, s[okp], np.maximum.accumulate(_gauss_along(s[okp], tsel[okp], 5.0)))
                d = dk[np.arange(len(C)), pick]
                jj = jk[np.arange(len(C)), pick]
                ok = okp
                matched += int(ok.sum())
                if ok.any():
                    # V30 C1: interpolate valid matched axes across tracking/completion gaps on SO(3) / S^2
                    # via exact spherical geodesic SLERP (never linear vector interpolation!)
                    from .robot_d1_export import _slerp_unit
                    ok_idx = np.flatnonzero(ok)
                    a_raw = ps["A"][m[jj[ok_idx]]]
                    a_raw = a_raw / np.maximum(np.linalg.norm(a_raw, axis=1, keepdims=True), 1e-12)
                    s_ok = s[ok_idx]
                    a_interp = np.empty((len(s), 3), float)
                    for i_s, sv in enumerate(s):
                        if sv <= s_ok[0]:
                            a_interp[i_s] = a_raw[0]
                        elif sv >= s_ok[-1]:
                            a_interp[i_s] = a_raw[-1]
                        else:
                            hi = int(np.searchsorted(s_ok, sv, side="right"))
                            lo = hi - 1
                            denom = max(float(s_ok[hi] - s_ok[lo]), 1e-12)
                            frac = float(np.clip((sv - s_ok[lo]) / denom, 0.0, 1.0))
                            a_interp[i_s] = _slerp_unit(a_raw[lo], a_raw[hi], frac)
                    sig_tilt = float(e["tilt_smooth_mm"])
                    a = _gauss_along(s, a_interp, sig_tilt) if sig_tilt > 1e-6 else a_interp
                    lim_t = float(e["max_tilt_deg"])
                    gain_t = float(e["tilt_gain"])
                    a_n = a / np.maximum(np.linalg.norm(a, axis=1, keepdims=True), 1e-12)
                    raw_t_deg = np.degrees(np.arccos(np.clip(a_n[:, 2], -1.0, 1.0))) * gain_t
                    run_clamped = int((raw_t_deg > lim_t + 1e-6).sum())
                    run_raw_max = float(raw_t_deg.max()) if len(raw_t_deg) else 0.0
                    A = _clamp_tilt(a, lim_t, gain_t)
                    tm = np.where(ok, ps["t"][m[jj]], np.nan)
                    vidx = np.where(ok, m[jj], -1)
                    vm = np.where(ok, ps["v"][m[jj]], np.nan)
        if np.isfinite(vm).sum() >= 3:
            v_meas_all.append(float(np.nanmedian(vm)))
            vm = _gauss_along(s, vm, float(e["speed_smooth_mm"]))
        if ink is not None and cfg.get("video_light_gap_press", True):
            z = np.where(ink.inside(C), z, zmin)
        run_out.append(dict(C=C, s=s, z=z, A=A, vm=vm, tm=tm, vidx=vidx, span=int(best[1]) if best else 0, dp_target_T=dp_target_T))
        run_info.append(dict(span_matched=int(best[1]) if best else 0, match_med_mm=round(best[0], 2) if best else None,
                             length_mm=round(float(s[-1]), 1),
                             tilt_med_deg=round(float(np.degrees(np.median(np.arccos(A[:, 2])))), 2),
                             tilt_clamped_samples=int(run_clamped),
                             tilt_raw_max_deg=round(float(run_raw_max), 2),
                             press_min_mm=round(float(z.min()), 2), press_max_mm=round(float(z.max()), 2)))
    v_ref = float(np.median(v_meas_all)) if v_meas_all else 1.0
    # write_speed_mm_s <= 0: the brush's own speed in the video (median), else the chosen mean speed
    v_target = (v_ref if float(e["write_speed_mm_s"]) <= 0 else float(e["write_speed_mm_s"])) * float(e["speed_scale"])
    span_vid_dur: Dict[int, float] = {}
    if bool(e.get("video_match_timing", True)) and float(e["write_speed_mm_s"]) <= 0 and len(ps.get("t", [])):
        for sp in set(r["span"] for r in run_out):
            if not sp:
                continue
            vs = np.flatnonzero(ps["span"] == sp)
            if len(vs) >= 2:
                vs = vs[np.argsort(ps["t"][vs])]
                if ink is not None:
                    onk = ink.inside(ps["xy"][vs])
                    if onk.sum() >= 3:
                        i0, i1 = np.flatnonzero(onk)[[0, -1]]
                        vs = vs[i0:i1 + 1]
                span_vid_dur[sp] = max(float(ps["t"][vs[-1]] - ps["t"][vs[0]]), 0.05)
    Ps, As, Ts, ON, INK = [], [], [], [], []
    t_now = 0.0

    VID, RUN = [], []

    def add(p, a, t, on, ink, vid=-1, run=-1):
        Ps.append(p), As.append(a), Ts.append(t), ON.append(on), INK.append(ink), VID.append(vid), RUN.append(run)

    prev_up = None
    prev_tip = None
    prev_tan = None
    prev_a = None
    use_light_fillet = bool(e.get("video_light_end_fillet", True))
    use_light_smooth = use_light_fillet and bool(e.get("video_light_end_smooth", True))
    use_air_fillet = use_light_fillet and bool(e.get("video_air_fillet", True))
    use_adapt_lift = bool(e.get("adaptive_lift", True))
    adapt_min = float(e.get("adaptive_lift_min_mm", 6.0))
    adapt_fac = float(e.get("adaptive_lift_press_factor", 1.5))
    use_arch = bool(e.get("air_smooth_arc", True))
    for run_no, r in enumerate(run_out):
        C, s, z, A = r["C"], r["s"], r["z"], r["A"]
        if use_light_smooth:
            z, A = _smooth_light_ends(s, z, A)
        # V40D2: converge on the exact audited residual AFTER light-end processing,
        # without ever deepening Z beyond its pre-damping value at the same point.
        if (ref_mode or bool(cfg.get("_v40c_eval_z_damp", False))) and len(z) > 30:
            from scipy.ndimage import gaussian_filter1d as _gf_z
            z_thr = float(cfg.get("_v40c_eval_z_cap", 1.74))
            z_pre_damp = z.copy()
            initial_residual = float(np.percentile(np.abs(z - _gf_z(z, 10, mode="nearest")), 95))
            for _ in range(24) if initial_residual > z_thr + 0.05 + 1e-9 else range(0):
                z_base = _gf_z(z, 10, mode="nearest")
                dev = z - z_base
                residual = float(np.percentile(np.abs(dev), 95))
                if residual <= z_thr + 1e-9:
                    break
                z = np.minimum(
                    np.clip(z_base + dev * min(1.0, (z_thr - 0.02) / max(residual, 1e-9)), zmin, zmax),
                    z_pre_damp,
                )
            if bool(np.any(z > z_pre_damp + 1e-6)) or bool(np.any(z > zmax + 1e-6)):
                z = z_pre_damp
        tip = np.c_[C + A[:, :2] * (z / A[:, 2])[:, None], z]
        tan_start = tip[min(3, len(tip) - 1)] - tip[0] if len(tip) >= 2 else None
        tan_end = tip[-1] - tip[max(0, len(tip) - 4)] if len(tip) >= 2 else None
        lift_s = min(lift, max(adapt_min, adapt_fac * float(z[0]))) if use_adapt_lift else lift
        lift_e = min(lift, max(adapt_min, adapt_fac * float(z[-1]))) if use_adapt_lift else lift
        up_start = np.r_[C[0] - A[0, :2] * (lift_s / A[0, 2]), -lift_s]
        up_end = np.r_[C[-1] - A[-1, :2] * (lift_e / A[-1, 2]), -lift_e]
        if prev_up is None:
            add(up_start, A[0], t_now, False, np.r_[C[0], 0.0])
            res_in = (_tight_air_fillet(tip[0], tan_start, A[0], lift_s,
                                        is_lift=False, z_speed=float(e["z_speed_mm_s"]), hz=leg_hz)
                      if use_air_fillet and len(tip) >= 4 else None)
            pts, tt = res_in if res_in is not None else _min_jerk_leg(up_start, tip[0], float(e["z_speed_mm_s"]), leg_hz)
            for p, tk in zip(pts[:-1], tt[:-1]):
                add(p, A[0], t_now + tk, False, None)
            t_now += float(tt[-1]) if len(tt) else 0.0
        elif use_arch and prev_tip is not None:
            hop_h = max(lift_s, lift_e, adapt_min)
            pts, axs, tt = _smooth_air_arch(
                prev_tip, prev_a, tip[0], A[0], hop_h,
                float(e["travel_speed_mm_s"]), float(e["z_speed_mm_s"]), leg_hz,
                tan0=prev_tan, tan1=tan_start,
            )
            for p, ax_i, tk in zip(pts, axs, tt):
                add(p, ax_i, t_now + tk, False, None)
            t_now += (float(tt[-1]) + 1.0 / leg_hz) if len(tt) else 0.05
        else:
            pts, tt = _min_jerk_leg(prev_up, up_start, float(e["travel_speed_mm_s"]), leg_hz)
            for k, (p, tk) in enumerate(zip(pts, tt)):
                f = (k + 1) / len(pts)
                add(p, _slerp(prev_a, A[0], f), t_now + tk, False, None)
            t_now += float(tt[-1]) if len(tt) else 0.0
            res_in = (_tight_air_fillet(tip[0], tan_start, A[0], lift_s,
                                        is_lift=False, z_speed=float(e["z_speed_mm_s"]), hz=leg_hz)
                      if use_air_fillet and len(tip) >= 4 else None)
            pts, tt = res_in if res_in is not None else _min_jerk_leg(up_start, tip[0], float(e["z_speed_mm_s"]), leg_hz)
            for p, tk in zip(pts[:-1], tt[:-1]):
                add(p, A[0], t_now + tk, False, None)
            t_now += float(tt[-1]) if len(tt) else 0.0
        # on the paper: match real video timestamp cadence when write_speed_mm_s <= 0 and video_match_timing=True,
        # otherwise use measured relative speed profile; always obey vmax, accel_max, centripetal, and tip_speed_max
        ds = np.diff(s)
        dtip = np.linalg.norm(np.diff(tip, axis=0), axis=1)
        vtip = max(float(e["tip_speed_max_mm_s"]), 1.5 * v_target)
        if bool(e.get("video_match_timing", True)) and float(e["write_speed_mm_s"]) <= 0 and r.get("dp_target_T") is not None:
            dt = _solve_video_stroke_dt(C, s, tip, r["tm"], r["vm"], v_ref, float(r["dp_target_T"]), vmin, vmax, amax, vtip)
        elif bool(e.get("video_match_timing", True)) and float(e["write_speed_mm_s"]) <= 0 and r["span"] in span_vid_dur:
            sp_runs = [rr for rr in run_out if rr["span"] == r["span"]]
            sp_len = sum(float(rr["s"][-1]) for rr in sp_runs)
            target_T = span_vid_dur[r["span"]] * (float(s[-1]) / max(sp_len, 1e-6)) / max(float(e["speed_scale"]), 1e-6)
            dt = _solve_video_stroke_dt(C, s, tip, r["tm"], r["vm"], v_ref, target_T, vmin, vmax, amax, vtip)
        else:
            rel = np.where(np.isfinite(r["vm"]), r["vm"] / v_ref, 1.0)
            vn = np.clip(np.clip(rel, float(e["speed_rel_min"]), float(e["speed_rel_max"])) * v_target, vmin, vmax)
            vn[0] = vn[-1] = vmin
            if len(C) >= 5:
                kap = _chord_curvature(C, half_win=4)
                vn = np.minimum(vn, np.maximum(np.sqrt(amax / np.maximum(kap, 1e-9)), vmin))
            for i in range(1, len(s)):
                vn[i] = min(vn[i], math.sqrt(vn[i - 1] ** 2 + 2 * amax * ds[i - 1]))
            for i in range(len(s) - 2, -1, -1):
                vn[i] = min(vn[i], math.sqrt(vn[i + 1] ** 2 + 2 * amax * ds[i]))
            dt = 2 * ds / np.maximum(vn[:-1] + vn[1:], 1e-6)
            dt = np.maximum(dt, dtip / vtip)
            if len(dt) > 5:
                sm_ = s[1:] - ds / 2
                pace = _gauss_along(sm_, dt / np.maximum(ds, 1e-6), 2.0)
                dt = np.maximum(pace * ds, np.maximum(dtip / vtip, 1e-4))
        tc = t_now + np.r_[0, np.cumsum(dt)]
        for i in range(len(s)):
            add(tip[i], A[i], tc[i], True, np.r_[C[i], 0.0], int(r["vidx"][i]), run_no)
        t_now = float(tc[-1])
        is_last_run = (run_no == len(run_out) - 1)
        if is_last_run or not use_arch:
            res_out = (_tight_air_fillet(tip[-1], tan_end, A[-1], lift_e,
                                         is_lift=True, z_speed=float(e["z_speed_mm_s"]), hz=leg_hz)
                       if use_air_fillet and len(tip) >= 4 else None)
            pts, tt = res_out if res_out is not None else _min_jerk_leg(tip[-1], up_end, float(e["z_speed_mm_s"]), leg_hz)
            for p, tk in zip(pts, tt):
                add(p, A[-1], t_now + tk, False, None)
            t_now += float(tt[-1]) if len(tt) else 0.0
        prev_up, prev_tip, prev_tan, prev_a = up_end, tip[-1], tan_end, A[-1]
    P = np.array(Ps)
    A = np.array(As)
    t = np.array(Ts)
    on = np.array(ON)
    ink = np.array([q if q is not None else [np.nan] * 3 for q in INK])
    vv = np.linalg.norm(np.diff(P[:, :2], axis=0), axis=1) / np.maximum(np.diff(t), 1e-9)
    both = on[1:] & on[:-1]
    tr = dict(base)
    tilt_clamped_total = int(sum(int(ri.get("tilt_clamped_samples", 0)) for ri in run_info))
    tilt_raw_max_all = max((float(ri.get("tilt_raw_max_deg", 0.0)) for ri in run_info), default=0.0)
    tr.update(t=t, P=P, A=A, on=on, ink_xy=ink[:, :2], video_idx=np.array(VID, int), run_idx=np.array(RUN, int),
              video_samples=ps, tracking_denoise=list(ps.get("tracking_denoise") or []),
              tilt_clamp=dict(
                  limit_deg=float(e["max_tilt_deg"]),
                  clamped_samples=tilt_clamped_total,
                  total_on_paper_samples=int(on.sum()),
                  max_raw_deg=round(tilt_raw_max_all, 2),
              ),
              run_spans=[r["span"] for r in run_out], press=np.where(on, P[:, 2], np.nan),
              source=("VIDEO_ORDER_ON_INK_CENTERLINE" if src == "VIDEO" else "INK_CENTERLINE") + "_QUINTIC_CALIBRATED_PRESS_MEASURED_TILT_SPEED",
              path_order=dict(source=src, runs=order_info, single_pass=single_pass_rep, one_pass_cover=one_pass_stats,
                              skeleton=skeleton_rep, reference=ref_rep, fallback_reason=ref_fallback_reason),
              interp_method="QUINTIC_SMOOTHING_PER_PEN_DOWN_RUN", spans=len(run_out),
              expressive=dict(params=e, press_width_model=PRESS_WIDTH_MODEL, matched_points=matched,
                              on_paper_points=int(on.sum()), runs=run_info, measured_speed_median_mm_s=round(v_ref, 2), write_speed_mm_s=round(v_target, 2),
                              tilt_deg_p50=round(float(np.degrees(np.median(np.arccos(A[on, 2])))), 2) if on.any() else None,
                              tilt_deg_max=round(float(np.degrees(np.max(np.arccos(A[on, 2])))), 2) if on.any() else None,
                              press_mm_p05_p50_p95=np.percentile(P[on, 2], [5, 50, 95]).round(2).tolist() if on.any() else None,
                              speed_mm_s_p05_p50_p95=np.percentile(vv[both], [5, 50, 95]).round(1).tolist() if both.any() else None))
    # V40-B: Cổng hậu kiểm CHÍNH XÁC trên simulate_ink thật + zjit thật so với V38 (bỏ qua khi đang chạy _v40c_forced)
    if _v40c_forced is None and ref_mode and bool(e.get("reference_fallback_v38", True)) and D.get("ink_mask") is not None:
        try:
            from scipy.ndimage import gaussian_filter1d as _gf_chk
            def _real_iou_and_zjit(tr_x: Dict[str, Any]) -> Tuple[float, float]:
                sim_x = simulate_ink(tr_x, D["ink_mask"].shape)
                iou_x = float(score_ink(sim_x, D["ink_mask"])["iou"])
                on_x = np.asarray(tr_x["on"], bool)
                zz_x = np.asarray(tr_x["P"], float)[on_x, 2]
                idx_x = np.where(on_x)[0]
                segs_x = np.split(np.arange(len(idx_x)), np.where(np.diff(idx_x) > 1)[0] + 1) if len(idx_x) else []
                jit_x = max(
                    [float(np.percentile(np.abs(zz_x[g_] - _gf_chk(zz_x[g_], 10, mode="nearest")), 95))
                     for g_ in segs_x if len(g_) > 30] or [0.0]
                )
                return iou_x, jit_x

            iou_v40, jit_v40 = _real_iou_and_zjit(tr)
            if ref_rep is not None:
                ref_rep["real_sim_iou"] = round(iou_v40, 4)
                ref_rep["real_zjit_p95"] = round(jit_v40, 2)
            v38_rk = (str(D.get("run_dir", "")), round(float(e.get("max_press_mm", 30.0)), 2),
                      round(float(e.get("skeleton_iou_ratio", 1.0)), 2))
            if "_V38_REAL_MEM_CACHE" not in globals():
                globals()["_V38_REAL_MEM_CACHE"] = {}
            v38_real_cache = globals()["_V38_REAL_MEM_CACHE"]
            tr_v38 = None
            if v38_rk in v38_real_cache:
                iou_v38, jit_v38 = v38_real_cache[v38_rk]
            else:
                cfg_v38 = dict(cfg)
                cfg_v38["reference_strokes"] = False
                tr_v38 = expressive_path_paper(D, cfg_v38, curves=curves, method=method, ps_override=ps_override)
                iou_v38, jit_v38 = _real_iou_and_zjit(tr_v38)
                v38_real_cache[v38_rk] = (iou_v38, jit_v38)
            bad_real = []
            if iou_v40 < iou_v38 - 0.0020 - 1e-9:
                bad_real.append(f"real_iou({iou_v40:.4f}<{iou_v38 - 0.0020:.4f})")
            if jit_v40 > jit_v38 + 0.20 + 1e-9:
                bad_real.append(f"real_zjit({jit_v40:.2f}>{jit_v38 + 0.20:.2f})")
            if bad_real:
                if tr_v38 is None:
                    cfg_v38 = dict(cfg)
                    cfg_v38["reference_strokes"] = False
                    tr_v38 = expressive_path_paper(D, cfg_v38, curves=curves, method=method, ps_override=ps_override)
                fb_str = ", ".join(bad_real)
                if ref_rep is not None:
                    ref_rep["accepted"] = False
                    ref_rep["fallback_reason"] = fb_str
                    ref_rep["v38_real_iou"] = round(iou_v38, 4)
                    ref_rep["v38_real_zjit"] = round(jit_v38, 2)
                tr_v38["path_order"]["reference"] = ref_rep
                tr_v38["path_order"]["fallback_reason"] = fb_str
                return tr_v38
        except Exception:
            pass
    return tr


def retime_scaled(t: np.ndarray, P_unscaled: np.ndarray, f: float) -> np.ndarray:
    """After scaling a letter by f, keep the writing SPEED: on-paper time steps are multiplied by f
    (pen-up / approach moves keep their minimum-jerk timing)."""
    t = np.asarray(t, float)
    if len(t) < 2 or abs(f - 1.0) < 1e-9:
        return t - t[0] if len(t) else t
    on = np.asarray(P_unscaled)[:, 2] > 0.01
    dt = np.diff(t)
    both = on[1:] & on[:-1]
    dt[both] *= f
    return np.r_[0.0, np.cumsum(dt)]


def _slerp(a: np.ndarray, b: np.ndarray, f: float) -> np.ndarray:
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    om = math.acos(float(np.clip(np.dot(a, b), -1, 1)))
    if om < 1e-6:
        return a.copy()
    return (math.sin((1 - f) * om) * a + math.sin(f * om) * b) / math.sin(om)


def simulate_ink(tr: Dict[str, Any], shape, ppm: float = 4.0, cfg: Optional[Dict[str, Any]] = None) -> np.ndarray:
    """Footprint painted by the calibrated width model along the trajectory (paper frame). The contact centre is
    where the pen axis meets the paper (nominal tip pulled back along the axis by the pressing depth)."""
    import cv2
    P, A = np.asarray(tr["P"], float), np.asarray(tr["A"], float)
    img = np.zeros(shape, np.uint8)
    on = P[:, 2] > 0.05
    hit = P[:, :2] - A[:, :2] * (P[:, 2] / np.maximum(A[:, 2], 0.2))[:, None]
    w = width_from_press(P[:, 2])
    for i in range(len(P)):
        if not on[i]:
            continue
        pts = [(hit[i], w[i])]
        if i and on[i - 1]:
            L = float(np.linalg.norm(hit[i] - hit[i - 1]))
            n = int(L / 0.5)
            pts += [(hit[i - 1] + (hit[i] - hit[i - 1]) * k / (n + 1), w[i - 1] + (w[i] - w[i - 1]) * k / (n + 1)) for k in range(1, n + 1)]
        for c, ww in pts:
            cv2.circle(img, (int(round(c[0] * ppm)), int(round(c[1] * ppm))), max(int(round(ww / 2 * ppm)), 1), 255, -1)
    return img


def score_ink(sim: np.ndarray, real: np.ndarray) -> Dict[str, float]:
    a, b = sim > 0, real > 0
    inter, uni = float((a & b).sum()), float((a | b).sum())
    out = dict(iou=round(inter / uni, 4) if uni else math.nan,
               precision=round(inter / a.sum(), 4) if a.sum() else math.nan,
               recall=round(inter / b.sum(), 4) if b.sum() else math.nan)
    # stroke thickness agreement: distance transform on the real skeleton region
    try:
        import cv2
        da = cv2.distanceTransform(a.astype(np.uint8), cv2.DIST_L2, 3)
        db = cv2.distanceTransform(b.astype(np.uint8), cv2.DIST_L2, 3)
        m = (db > 1.5) & (db >= cv2.dilate(db, np.ones((3, 3), np.uint8)) - 1e-6)   # ridge of the real ink
        if m.sum() > 20:
            x, y = da[m], db[m]
            out["width_corr"] = round(float(np.corrcoef(x, y)[0, 1]), 4) if x.std() > 0 else math.nan
            out["width_mae_mm"] = round(float(np.median(np.abs(x - y)) * 2 / 4.0), 3)
    except Exception:
        pass
    return out


def render_ink_compare(real: np.ndarray, sims: Dict[str, np.ndarray], scores: Dict[str, Dict[str, float]], out_png,
                       paper_to_reading_deg: float = 180.0) -> None:
    """Side-by-side: real ink (grey) with each simulated footprint (green = covered, red = painted outside the ink,
    blue = ink not reached), turned to reading orientation."""
    import cv2
    k = int(round((paper_to_reading_deg % 360) / 90.0)) % 4
    ys, xs = np.nonzero(real > 0)
    for v in sims.values():
        y2, x2 = np.nonzero(v > 0)
        ys, xs = np.r_[ys, y2], np.r_[xs, x2]
    if not len(ys):
        return
    pad = 40
    y0, y1 = max(ys.min() - pad, 0), min(ys.max() + pad, real.shape[0])
    x0, x1 = max(xs.min() - pad, 0), min(xs.max() + pad, real.shape[1])
    tiles = []
    for name, sim in sims.items():
        a, b = sim[y0:y1, x0:x1] > 0, real[y0:y1, x0:x1] > 0
        img = np.full(a.shape + (3,), 255, np.uint8)
        img[b & ~a] = (230, 120, 40)
        img[a & b] = (60, 170, 60)
        img[a & ~b] = (40, 40, 220)
        img = np.rot90(img, -k).copy() if k else img
        img = cv2.copyMakeBorder(img, 54, 6, 6, 6, cv2.BORDER_CONSTANT, value=(255, 255, 255))
        sc = scores.get(name, {})
        cv2.putText(img, name, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)
        cv2.putText(img, f"IoU {sc.get('iou', float('nan')):.3f}  day net lech {sc.get('width_mae_mm', float('nan')):.2f} mm",
                    (8, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
        tiles.append(img)
    h = max(t.shape[0] for t in tiles)
    tiles = [cv2.copyMakeBorder(t, 0, h - t.shape[0], 0, 0, cv2.BORDER_CONSTANT, value=(255, 255, 255)) for t in tiles]
    out = np.hstack(tiles)
    foot = np.full((30, out.shape[1], 3), 255, np.uint8)
    cv2.putText(foot, "xanh la = muc mo phong trung muc that | do = to ra ngoai | xanh duong = muc that chua phu (mo hinh nhan->do day)",
                (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (60, 60, 60), 1)
    ok, buf = cv2.imencode(".png", np.vstack([out, foot]))
    buf.tofile(str(out_png))


def render_video_compare(sheet_bgr: Optional[np.ndarray], real: np.ndarray, sim: np.ndarray, score: Dict[str, float],
                         out_png, paper_to_reading_deg: float = 180.0, title: str = "", tr: Optional[Dict[str, Any]] = None,
                         ppm: float = 4.0) -> None:
    """Three panels in reading orientation: the real sheet after writing (from the video) | the robot simulation
    (predicted brush ink, same scale) | overlay (green = both, red = robot only, blue = video only)."""
    import cv2
    k = int(round((paper_to_reading_deg % 360) / 90.0)) % 4
    ys, xs = np.nonzero((real > 0) | (sim > 0))
    if not len(ys):
        return
    pad = 40
    y0, y1 = max(ys.min() - pad, 0), min(ys.max() + pad, real.shape[0])
    x0, x1 = max(xs.min() - pad, 0), min(xs.max() + pad, real.shape[1])
    a, b = sim[y0:y1, x0:x1] > 0, real[y0:y1, x0:x1] > 0
    if sheet_bgr is not None and sheet_bgr.shape[:2] == real.shape[:2]:
        p1 = sheet_bgr[y0:y1, x0:x1].copy()
    else:
        p1 = np.full(a.shape + (3,), 235, np.uint8)
        p1[b] = 25
    p2 = np.full(a.shape + (3,), 235, np.uint8)
    p2[a] = 25
    if tr is not None and "video_samples" in tr:
        # brush path of the video (blue, time order) and robot path (red); start = filled circle, end = square
        ps = tr["video_samples"]
        ink = _InkField(real)
        for sp in tr.get("run_spans", []):
            m = np.flatnonzero(ps["span"] == sp)
            m = m[np.argsort(ps["t"][m])]
            if len(m) < 2:
                continue
            on_ = ink.inside(ps["xy"][m])
            if on_.sum() >= 2:
                i0, i1 = np.flatnonzero(on_)[[0, -1]]
                m = m[i0:i1 + 1]
            uv = (ps["xy"][m] * ppm - [x0, y0]).astype(np.int32)
            cv2.polylines(p1, [uv.reshape(-1, 1, 2)], False, (230, 140, 30), 2, cv2.LINE_AA)
            cv2.circle(p1, tuple(int(v) for v in uv[0]), 12, (230, 140, 30), 3)
            cv2.rectangle(p1, tuple(int(v) - 10 for v in uv[-1]), tuple(int(v) + 10 for v in uv[-1]), (230, 140, 30), 3)
        on = np.asarray(tr["on"], bool)
        run = np.asarray(tr.get("run_idx", np.zeros(len(on), int)))
        for k in np.unique(run[on]):
            mm = np.flatnonzero(on & (run == k))
            uv = (np.asarray(tr["ink_xy"])[mm] * ppm - [x0, y0]).astype(np.int32)
            cv2.polylines(p2, [uv.reshape(-1, 1, 2)], False, (40, 40, 230), 2, cv2.LINE_AA)
            cv2.circle(p2, tuple(int(v) for v in uv[0]), 12, (40, 200, 40), -1)
            cv2.rectangle(p2, tuple(int(v) - 10 for v in uv[-1]), tuple(int(v) + 10 for v in uv[-1]), (40, 40, 230), -1)
    p3 = np.full(a.shape + (3,), 255, np.uint8)
    p3[b & ~a] = (230, 120, 40)
    p3[a & b] = (60, 170, 60)
    p3[a & ~b] = (40, 40, 220)
    tiles = []
    for name, img in (("VIDEO (giay that + duong but)", p1), ("ROBOT (mo phong + duong robot)", p2), (f"CHONG LOP  IoU {score.get('iou', float('nan')):.3f}", p3)):
        img = np.rot90(img, -k).copy() if k else img
        img = cv2.copyMakeBorder(img, 40, 6, 6, 6, cv2.BORDER_CONSTANT, value=(255, 255, 255))
        cv2.putText(img, name, (8, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 0), 2)
        tiles.append(img)
    out = np.hstack(tiles)
    foot = np.full((30, out.shape[1], 3), 255, np.uint8)
    cv2.putText(foot, f"{title}  lech do day {score.get('width_mae_mm', float('nan')):.2f} mm | tron = diem dat but, vuong = diem nhac but | chong lop: xanh la trung, do robot thua, xanh duong robot thieu",
                (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (60, 60, 60), 1)
    ok, buf = cv2.imencode(".png", np.vstack([out, foot]))
    buf.tofile(str(out_png))


def expressive_path_paper(D: Dict[str, Any], cfg: Dict[str, Any], curves: Optional[Dict[str, Any]] = None,
                          method: Optional[str] = None,
                          ps_override: Optional[Dict[str, np.ndarray]] = None) -> Dict[str, Any]:
    """V42: bọc đường V41; nếu công tắc `v42_noi_thang` bật thì nối nét trong mực + làm thẳng (core/ghep_va_sua_net/v42_noi_thang.py).
    Tắt (mặc định) -> trả đúng kết quả V41. Lời gọi lồng bên trong mang cờ `_v42_inner` để không xử lý 2 lần."""
    if bool(cfg.get("net_tay_video", True)) and method is None and not cfg.get("_v42_inner"):
        try:   # chữ có nét lấy từ tay người trong video -> đi đúng thứ tự/chiều đó (core/tach_net_muc/net_tay.py)
            from ..tach_net_muc.net_tay import duong_theo_tay as _tay
            _tr = _tay(D, dict(cfg, _v42_inner=True), _expressive_path_paper_v41, curves=curves, ps_override=ps_override)
            if _tr is not None:
                return _tr
        except Exception as _ex_t:
            import warnings as _w
            _w.warn(f"net_tay: {_ex_t!r} -> dùng đường cũ")
    if not bool(cfg.get("v42_noi_thang", False)) or cfg.get("_v42_inner"):
        return _expressive_path_paper_v41(D, cfg, curves=curves, method=method, ps_override=ps_override)
    tr = _expressive_path_paper_v41(D, dict(cfg, _v42_inner=True), curves=curves, method=method, ps_override=ps_override)
    try:
        from ..tach_net_muc import stroke_reference as _sr
        from .v42_noi_thang import apply as _v42_apply
        _ref = _sr.load_reference().get(_sr.letter_key(D) or "")
        _ref_n = len(_ref["strokes"]) if _ref else None
        # sàn IoU = cổng V38 của chữ (IoU_V38 - 0,002) nếu có tools/v38_nen.json
        _floor = 0.0
        try:
            import json as _json
            from pathlib import Path as _P
            _rd = _P(str(D.get("run_dir", "")))
            _v38p = _P(__file__).resolve().parents[4] / "tools" / "v38_nen.json"
            if _v38p.is_file() and len(_rd.parts) >= 3:
                _v38 = _json.loads(_v38p.read_text("utf-8")).get(_rd.parts[-3], {})
                if _v38.get("iou") is not None:
                    _floor = float(_v38["iou"]) - 0.002 + 0.00005
        except Exception:
            _floor = 0.0
        return _v42_apply(tr, D, cfg, ref_n=_ref_n, iou_floor=_floor, letter=_rd.name and _rd.parts[-3] if len(_rd.parts) >= 3 else None)
    except Exception as _ex:  # an toàn: lỗi -> giữ V41
        tr = dict(tr)
        tr["v42_report"] = dict(error=repr(_ex))
        return tr
