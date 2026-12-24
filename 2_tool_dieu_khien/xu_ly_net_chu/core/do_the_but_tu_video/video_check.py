"""So sánh đường robot với bút đo được trong video (hệ giấy): điểm đặt/nhấc bút, đường đi, góc trục bút, độ nhấn, thời gian.

Mỗi lần đặt bút của robot được ghép với lần đặt bút tương ứng trong video (pen_down_span).
"""
from __future__ import annotations

import math
from typing import Any, Dict, List

import numpy as np
from scipy.spatial import cKDTree


def _ang(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    a = a / np.linalg.norm(a, axis=1, keepdims=True)
    b = b / np.linalg.norm(b, axis=1, keepdims=True)
    return np.degrees(np.arccos(np.clip(np.sum(a * b, 1), -1, 1)))


def _drop_glitches(xy: np.ndarray, tol_mm: float = 6.0) -> np.ndarray:
    """Video brush samples without single-frame pose glitches: drop samples > tol_mm from the running median
    (7 frames, mirrored at the ends - the same rule video_order uses before ordering the path)."""
    if len(xy) < 7:
        return xy
    from scipy.ndimage import median_filter
    med = np.c_[median_filter(xy[:, 0], 7, mode="mirror"), median_filter(xy[:, 1], 7, mode="mirror")]
    good = np.linalg.norm(xy - med, axis=1) <= tol_mm
    return xy[good] if good.sum() >= 3 else xy


def compare_with_video(tr: Dict[str, Any], ink=None) -> Dict[str, Any]:
    """ink: expressive_path._InkField of the real ink; the video start/end = first/last brush sample ON the ink."""
    ps = tr["video_samples"]
    on = np.asarray(tr["on"], bool)
    run = np.asarray(tr["run_idx"], int)
    vid = np.asarray(tr["video_idx"], int)
    hit = np.asarray(tr["ink_xy"], float)
    A = np.asarray(tr["A"], float)
    P = np.asarray(tr["P"], float)
    t = np.asarray(tr["t"], float)
    out: List[Dict[str, Any]] = []
    allang, alltilt, allaz, allpress = [], [], [], []
    spans_l = list(tr["run_spans"])
    for k, sp in enumerate(spans_l):
        m = np.flatnonzero(on & (run == k))
        if not len(m):
            continue
        first_of_span = spans_l.index(sp) == k
        last_of_span = len(spans_l) - 1 - spans_l[::-1].index(sp) == k
        vs = np.flatnonzero(ps["span"] == sp)
        r: Dict[str, Any] = dict(run=k + 1, video_span=int(sp), robot_points=int(len(m)))
        if len(vs):
            vs = vs[np.argsort(ps["t"][vs])]
            trail = np.zeros((0, 2))
            if ink is not None:
                onk = ink.inside(ps["xy"][vs])
                if onk.sum() >= 3:
                    i0, i1 = np.flatnonzero(onk)[[0, -1]]
                    trail = ps["xy"][vs[i1 + 1:]][-5:]      # last frames after the brush left the tracked ink
                    vs = vs[i0:i1 + 1]
            vxy = ps["xy"][vs]
            vclean = _drop_glitches(vxy)
            # leading/trailing samples over the ink of ANOTHER pen-down (Ê: the brush lands next to the hat) are
            # not on this stroke: trim samples farther than 10 mm from this run's ink path at both ends
            near = cKDTree(hit[m]).query(vclean)[0] <= 10.0
            if near.sum() >= 3:
                j0, j1 = np.flatnonzero(near)[[0, -1]]
                vclean = vclean[j0:j1 + 1]
            if first_of_span:
                r["start_err_mm"] = round(float(np.linalg.norm(hit[m[0]] - vclean[0])), 2)
                r["start_err_raw_mm"] = round(float(np.linalg.norm(hit[m[0]] - vxy[0])), 2)
            if last_of_span:
                e_ink = float(np.linalg.norm(hit[m[-1]] - vclean[-1]))
                # a final hook drawn faster than the footprint tracking: the brush is last seen past the tracked
                # ink, where it lifts -> the end may be there instead (the smaller of the two)
                e_tr = float(np.min(np.linalg.norm(trail - hit[m[-1]], axis=1))) if len(trail) else np.inf
                r["end_err_mm"] = round(min(e_ink, e_tr), 2)
                r["end_at_video_trail"] = bool(e_tr < e_ink)
                r["end_err_raw_mm"] = round(float(np.linalg.norm(hit[m[-1]] - vxy[-1])), 2)
            r["extra_lift"] = not first_of_span
            d1 = cKDTree(vxy).query(hit[m])[0]
            d2 = cKDTree(hit[m]).query(vxy)[0]
            r["path_robot_to_video_mm_p50_p95"] = [round(float(np.percentile(d1, 50)), 2), round(float(np.percentile(d1, 95)), 2)]
            r["path_video_to_robot_mm_p95"] = round(float(np.percentile(d2, 95)), 2)
            r["duration_robot_s"] = round(float(t[m[-1]] - t[m[0]]), 2)
            r["duration_video_s"] = round(float(ps["t"][vs[-1]] - ps["t"][vs[0]]), 2)
        mm = m[vid[m] >= 0]
        if len(mm):
            av = ps["A"][vid[mm]]
            ang = _ang(A[mm], av)
            tilt_r = np.degrees(np.arccos(np.clip(A[mm, 2], -1, 1)))
            tilt_v = np.degrees(np.arccos(np.clip(av[:, 2] / np.linalg.norm(av, axis=1), -1, 1)))
            az_r = np.degrees(np.arctan2(A[mm, 1], A[mm, 0]))
            az_v = np.degrees(np.arctan2(av[:, 1], av[:, 0]))
            daz = (az_r - az_v + 180) % 360 - 180
            big = (tilt_v > 8) & (tilt_r > 8)
            r["axis_angle_err_deg_p50_p95"] = [round(float(np.percentile(ang, 50)), 2), round(float(np.percentile(ang, 95)), 2)]
            r["tilt_err_deg_median"] = round(float(np.median(tilt_r - tilt_v)), 2)
            r["azimuth_err_deg_median_abs"] = round(float(np.median(np.abs(daz[big]))), 2) if big.any() else None
            comp = ps["comp"][vid[mm]]
            okc = np.isfinite(comp)
            if okc.sum() > 5:
                r["press_robot_minus_video_mm_median"] = round(float(np.median(P[mm[okc], 2] - comp[okc])), 2)
                r["press_corr"] = round(float(np.corrcoef(P[mm[okc], 2], comp[okc])[0, 1]), 3) if np.std(comp[okc]) > 0 else None
                allpress += list(P[mm[okc], 2] - comp[okc])
            allang += list(ang)
            alltilt += list(tilt_r - tilt_v)
            allaz += list(np.abs(daz[big]))
            r["matched_frac"] = round(len(mm) / len(m), 3)
        out.append(r)
    summ = dict(
        runs=len(out),
        start_err_mm_max=max((r.get("start_err_mm", 0) for r in out), default=None),
        end_err_mm_max=max((r.get("end_err_mm", 0) for r in out), default=None),
        path_p95_mm_max=max((r.get("path_robot_to_video_mm_p50_p95", [0, 0])[1] for r in out), default=None),
        axis_angle_err_deg_p50=round(float(np.percentile(allang, 50)), 2) if allang else None,
        axis_angle_err_deg_p95=round(float(np.percentile(allang, 95)), 2) if allang else None,
        tilt_err_deg_median=round(float(np.median(alltilt)), 2) if alltilt else None,
        azimuth_err_deg_median=round(float(np.median(allaz)), 2) if allaz else None,
        press_err_mm_median=round(float(np.median(allpress)), 2) if allpress else None,
        press_err_mm_mad=round(float(np.median(np.abs(allpress))), 2) if allpress else None,
        press_err_status="INFORMATIVE_ONLY_UNRELIABLE_VIDEO_COMPRESSION")
    return dict(summary=summ, runs=out)


# ------------------------------------------------------------------ independent / non-circular metrics (Section 3.1)
def estimate_video_axis_noise(ps: Dict[str, np.ndarray], max_dt_s: float = 0.06) -> Dict[str, Any]:
    """Frame-to-frame angular jitter of measured video pen axis while the brush moves slowly."""
    t = np.asarray(ps.get("t", []), float)
    A = np.asarray(ps.get("A", []), float)
    sp = np.asarray(ps.get("span", []), int)
    v = np.asarray(ps.get("v", []), float)
    if len(t) < 4 or A.ndim != 2 or A.shape[1] != 3:
        return dict(p50_deg=None, p95_deg=None, samples=0, status="INSUFFICIENT_SAMPLES")
    diffs = []
    for s_id in np.unique(sp):
        if s_id <= 0:
            continue
        m = np.flatnonzero(sp == s_id)
        if len(m) < 4:
            continue
        m = m[np.argsort(t[m])]
        dt = np.diff(t[m])
        vm = v[m]
        fin_v = vm[np.isfinite(vm)]
        v_thr = max(10.0, float(np.percentile(fin_v, 35))) if len(fin_v) else 15.0
        v_pair = np.where(np.isfinite(vm[:-1]) & np.isfinite(vm[1:]), 0.5 * (vm[:-1] + vm[1:]), 0.0)
        ok = (dt > 1e-4) & (dt <= max_dt_s) & (v_pair <= v_thr)
        if ok.sum() < 2:
            ok = (dt > 1e-4) & (dt <= max_dt_s)
        if ok.any():
            a0 = A[m[:-1][ok]]
            a1 = A[m[1:][ok]]
            diffs.extend(_ang(a0, a1).tolist())
    if not diffs:
        return dict(p50_deg=None, p95_deg=None, samples=0, status="INSUFFICIENT_SAMPLES")
    arr = np.asarray(diffs, float)
    return dict(p50_deg=round(float(np.percentile(arr, 50)), 3),
                p95_deg=round(float(np.percentile(arr, 95)), 3),
                samples=int(len(arr)), status="ESTIMATED_LOW_SPEED_CONSECUTIVE_FRAMES")


def _robust_window_xy(rows: List[Dict[str, Any]], center_idx: int, half_win: int = 3) -> np.ndarray | None:
    """Component-wise median of raw brush xy within +-half_win frames of a CONTACT transition, dropping >6 mm glitches."""
    lo = max(0, center_idx - half_win)
    hi = min(len(rows), center_idx + half_win + 1)
    pts = []
    for r in rows[lo:hi]:
        if r.get("pen_state") not in ("CONTACT", "NEAR_PAPER"):
            continue
        for kx, ky in (("footprint_x_paper_mm", "footprint_y_paper_mm"), ("axis_x_paper_mm", "axis_y_paper_mm")):
            if r.get(kx) not in ("", None) and r.get(ky) not in ("", None):
                pts.append([float(r[kx]), float(r[ky])])
                break
    if not pts:
        return None
    P = np.asarray(pts, float)
    if len(P) >= 3:
        med = np.median(P, axis=0)
        keep = np.linalg.norm(P - med, axis=1) <= 6.0
        if keep.any():
            P = P[keep]
    return np.median(P, axis=0)


def raw_contact_endpoints(D: Dict[str, Any], tr: Dict[str, Any], ink=None) -> Dict[str, Any]:
    """Non-circular touchdown/lift errors against raw pen_state CONTACT <-> AIR transitions (+-3 frames median)."""
    rows = sorted(D.get("pen") or [], key=lambda r: int(r["frame_id"]))
    spans = D.get("_spans") or []
    on = np.asarray(tr["on"], bool)
    run = np.asarray(tr["run_idx"], int)
    hit = np.asarray(tr["ink_xy"], float)
    spans_l = list(tr["run_spans"])
    fid_to_idx = {int(r["frame_id"]): i for i, r in enumerate(rows)}
    span_by_id = {int(sp["span"]): sp for sp in spans}
    per_run = []
    start_errs, end_errs_ink, end_errs_trail = [], [], []
    for k, sp_id in enumerate(spans_l):
        m = np.flatnonzero(on & (run == k))
        if not len(m):
            continue
        first_of_span = spans_l.index(sp_id) == k
        last_of_span = len(spans_l) - 1 - spans_l[::-1].index(sp_id) == k
        sp = span_by_id.get(int(sp_id))
        rec: Dict[str, Any] = dict(run=k + 1, video_span=int(sp_id))
        if sp is not None:
            # Find first and last CONTACT frames inside this span (fallback to span f0/f1)
            span_indices = [fid_to_idx[f] for f in range(sp["f0"], sp["f1"] + 1) if f in fid_to_idx]
            contact_indices = [idx for idx in span_indices if rows[idx].get("pen_state") == "CONTACT"]
            i_start = contact_indices[0] if contact_indices else (span_indices[0] if span_indices else None)
            i_end = contact_indices[-1] if contact_indices else (span_indices[-1] if span_indices else None)
            if first_of_span and i_start is not None:
                p0 = _robust_window_xy(rows, i_start, half_win=3)
                if p0 is not None:
                    e0 = float(np.linalg.norm(hit[m[0]] - p0))
                    rec["start_err_contact_mm"] = round(e0, 2)
                    rec["start_on_ink"] = bool(ink.inside(p0[None])[0]) if ink is not None else None
                    start_errs.append(e0)
            if last_of_span and i_end is not None:
                p1 = _robust_window_xy(rows, i_end, half_win=3)
                if p1 is not None:
                    e1 = float(np.linalg.norm(hit[m[-1]] - p1))
                    on_ink = bool(ink.inside(p1[None])[0]) if ink is not None else True
                    rec["end_err_contact_mm"] = round(e1, 2)
                    rec["end_contact_on_ink"] = on_ink
                    if on_ink:
                        end_errs_ink.append(e1)
                    else:
                        end_errs_trail.append(e1)
        per_run.append(rec)
    all_end = end_errs_ink + end_errs_trail
    return dict(
        start_err_contact_max_mm=round(max(start_errs), 2) if start_errs else None,
        end_err_contact_max_mm=round(max(all_end), 2) if all_end else None,
        end_err_contact_on_ink_max_mm=round(max(end_errs_ink), 2) if end_errs_ink else None,
        end_err_contact_off_ink_max_mm=round(max(end_errs_trail), 2) if end_errs_trail else None,
        off_ink_lift_runs=len(end_errs_trail),
        runs=per_run,
        status="NON_CIRCULAR_PEN_STATE_TRANSITION_MEDIAN_PM3",
    )


def noncircular_ink_iou(tr: Dict[str, Any], ink, cfg: Dict[str, Any] | None = None) -> Dict[str, Any]:
    """Compare semi-circular ink IoU against non-circular video-compression-model IoU and constant-width lower bound."""
    if ink is None:
        return dict(status="NO_INK_MASK")
    from ..ghep_va_sua_net.expressive_path import simulate_ink, score_ink, width_from_press, press_from_width
    real = (ink.m > 0).astype(np.uint8) * 255
    on = np.asarray(tr["on"], bool)
    P = np.asarray(tr["P"], float)
    A = np.asarray(tr["A"], float)
    vid = np.asarray(tr["video_idx"], int)
    ps = tr.get("video_samples") or {}
    # 1. Semi-circular: current robot trajectory (press derived from ink width -> width_from_press)
    sc_semi = score_ink(simulate_ink(tr, real.shape, ppm=ink.ppm, cfg=cfg), real)
    # 2. Constant-width lower bound: median width along on-paper points
    w_on = width_from_press(P[on, 2]) if on.any() else np.array([10.0])
    w_med = float(np.nanmedian(w_on)) if len(w_on) else 10.0
    z_const = float(press_from_width(np.array([w_med]))[0])
    P_const = P.copy()
    hit_all = P[:, :2] - A[:, :2] * (P[:, 2] / np.maximum(A[:, 2], 0.2))[:, None]
    P_const[on, 2] = z_const
    P_const[on, :2] = hit_all[on] + A[on, :2] * (z_const / np.maximum(A[on, 2], 0.2))[:, None]
    sc_const = score_ink(simulate_ink(dict(P=P_const, A=A), real.shape, ppm=ink.ppm, cfg=cfg), real)
    # 3. Non-circular video-compression model: use ONLY video bristle_compression_mm -> PRESS_WIDTH_MODEL
    comp_arr = np.asarray(ps.get("comp", []), float)
    z_vid = np.full(len(P), np.nan)
    ok_m = on & (vid >= 0) & (vid < len(comp_arr))
    if ok_m.any():
        c_m = comp_arr[vid[ok_m]]
        good_c = np.isfinite(c_m) & (c_m > 0)
        idx_ok = np.flatnonzero(ok_m)[good_c]
        if len(idx_ok) >= 3:
            z_vid[on] = np.interp(np.flatnonzero(on), idx_ok, np.clip(c_m[good_c], 0.5, 32.0))
    sc_vcomp = None
    if np.isfinite(z_vid[on]).all() and on.any():
        P_vc = P.copy()
        P_vc[on, 2] = z_vid[on]
        P_vc[on, :2] = hit_all[on] + A[on, :2] * (z_vid[on] / np.maximum(A[on, 2], 0.2))[:, None]
        sc_vcomp = score_ink(simulate_ink(dict(P=P_vc, A=A), real.shape, ppm=ink.ppm, cfg=cfg), real)
    iou_vcomp = sc_vcomp["iou"] if sc_vcomp else None
    iou_const = sc_const["iou"]
    return dict(
        iou_semi_circular_press_from_ink=sc_semi["iou"],
        iou_const_width_lower_bound=iou_const,
        const_width_mm=round(w_med, 2),
        iou_noncircular_video_comp_model=iou_vcomp,
        video_comp_minus_const_iou=round(iou_vcomp - iou_const, 4) if (iou_vcomp is not None and iou_const is not None) else None,
        status="PROVISIONAL_MODEL_VS_CONSTANT_LOWER_BOUND",
    )


def sync_position_error(tr: Dict[str, Any], ink=None) -> Dict[str, Any]:
    """Robot ink point vs video brush point at the same normalised CONTACT time of each video span.

    V19 fixes of the first version: video time = real frame timestamps (not sample index); robot time = on-paper
    time only (air moves between runs of one span are not counted).  Also reports a pacing error
    (pace error: |robot clock - video clock| at the same video sample, % of the run duration).  INFORMATIVE ONLY - the robot follows the
    v2_1 planner's own timing, so a time-synchronous error is not an acceptance criterion."""
    ps = tr["video_samples"]
    on = np.asarray(tr["on"], bool)
    run = np.asarray(tr["run_idx"], int)
    hit = np.asarray(tr["ink_xy"], float)
    vid = np.asarray(tr["video_idx"], int)
    t = np.asarray(tr["t"], float)
    spans_l = list(tr["run_spans"])
    errs, errs_arc = [], []

    from scipy.ndimage import median_filter
    # per pen-down run: its video-backed part [first..last robot sample with a video index] against the video
    # samples between the matching video timestamps (ink-completed ends have no video time; the span also
    # holds approach/trailing samples in the air)
    for k, sp_id in enumerate(spans_l):
        m = np.flatnonzero(on & (run == k))
        if len(m) < 3 or int(sp_id) <= 0:
            continue
        kv = np.flatnonzero((vid[m] >= 0) & (vid[m] < len(ps["t"])))
        if len(kv) < 3:
            continue
        m = m[kv[0]:kv[-1] + 1]
        vm = vid[m][vid[m] >= 0]
        t_lo, t_hi = float(ps["t"][vm].min()), float(ps["t"][vm].max())
        vs = np.flatnonzero((ps["span"] == sp_id) & (ps["t"] >= t_lo) & (ps["t"] <= t_hi))
        if len(vs) < 3 or t_hi - t_lo <= 1e-9:
            continue
        vs = vs[np.argsort(ps["t"][vs])]
        vxy = np.asarray(ps["xy"][vs], float)
        vt = np.asarray(ps["t"][vs], float)
        if len(vxy) >= 7:
            med = np.c_[median_filter(vxy[:, 0], 7, mode="mirror"), median_filter(vxy[:, 1], 7, mode="mirror")]
            good = np.linalg.norm(vxy - med, axis=1) <= 6.0
            if good.sum() >= 3:
                vxy, vt = vxy[good], vt[good]
        # robot clock and shape on the video-backed samples only: time spent in blob detours / ink-completed
        # pieces (no video counterpart) is not counted, so this measures pacing and shape, not the additions
        okv = vid[m] >= 0
        r_dt = np.r_[0.0, np.diff(t[m]) * (okv[1:] & okv[:-1])]
        r_xy = hit[m][okv]
        r_u = np.cumsum(r_dt)[okv]
        r_u = r_u - r_u[0]
        if len(vxy) < 3 or r_u[-1] <= 1e-9 or vt[-1] - vt[0] <= 1e-9:
            continue
        tv = (vt - vt[0]) / (vt[-1] - vt[0])
        ru = r_u / r_u[-1]
        rx = np.interp(tv, ru, r_xy[:, 0])
        ry = np.interp(tv, ru, r_xy[:, 1])
        errs.extend(np.linalg.norm(np.c_[rx, ry] - vxy, axis=1).tolist())
        # pacing: where in its run the robot is (normalised robot clock) vs where the video is at the same sample
        u_vid = (ps["t"][vid[m][okv]] - t_lo) / (t_hi - t_lo)
        errs_arc.extend(np.abs(ru - u_vid).tolist())
    if not errs:
        return dict(p50_mm=None, p95_mm=None, samples=0, status="INFORMATIVE_ONLY_NO_SAMPLES")
    arr, arr_a = np.asarray(errs, float), np.asarray(errs_arc, float)
    return dict(p50_mm=round(float(np.percentile(arr, 50)), 2),
                p95_mm=round(float(np.percentile(arr, 95)), 2),
                pace_err_p50_pct=round(100 * float(np.percentile(arr_a, 50)), 1),
                pace_err_p95_pct=round(100 * float(np.percentile(arr_a, 95)), 1),
                samples=int(len(arr)),
                status="INFORMATIVE_ONLY_NOT_ACCEPTANCE_V19_PER_RUN_VIDEO_BACKED_PART")


def temporal_holdout_eval(D: Dict[str, Any], cfg: Dict[str, Any], curves: Dict[str, Any] | None = None,
                          ink=None) -> Dict[str, Any]:
    """Hold out 20% of video samples per span in 2 contiguous time blocks ([20-30%] and [65-75%]),
    rebuild the robot path from the remaining 80%, and measure spatial + time-aligned distance to held-out samples."""
    from ..ghep_va_sua_net.expressive_path import expressive_path_paper, pen_samples
    ps = pen_samples(D, cfg)
    if not len(ps.get("t", [])):
        return dict(status="NO_VIDEO_SAMPLES", spatial_p50_mm=None, spatial_p95_mm=None, time_p50_mm=None, time_p95_mm=None)
    n = len(ps["t"])
    hold_mask = np.zeros(n, bool)
    for sp_id in sorted(set(int(s) for s in ps["span"] if s > 0)):
        m = np.flatnonzero(ps["span"] == sp_id)
        if len(m) < 15:
            continue
        m = m[np.argsort(ps["t"][m])]
        L = len(m)
        for a, b in ((0.20, 0.30), (0.65, 0.75)):
            i0, i1 = int(round(a * L)), int(round(b * L))
            if i1 > i0:
                hold_mask[m[i0:i1]] = True
    if hold_mask.sum() < 5 or (~hold_mask).sum() < 5:
        return dict(status="INSUFFICIENT_SPAN_SAMPLES", spatial_p50_mm=None, spatial_p95_mm=None, time_p50_mm=None, time_p95_mm=None)
    ps_train = {k: v[~hold_mask] for k, v in ps.items()}
    try:
        tr_train = expressive_path_paper(D, cfg, curves=curves, ps_override=ps_train)
    except Exception as exc:
        return dict(status=f"REBUILD_ERROR: {type(exc).__name__}", spatial_p50_mm=None, spatial_p95_mm=None,
                    time_p50_mm=None, time_p95_mm=None)
    on = np.asarray(tr_train["on"], bool)
    run = np.asarray(tr_train["run_idx"], int)
    hit = np.asarray(tr_train["ink_xy"], float)
    t_r = np.asarray(tr_train["t"], float)
    spans_l = list(tr_train["run_spans"])
    d_spatial, d_time = [], []
    for sp_id in sorted(set(int(s) for s in spans_l if s > 0)):
        ks = [k for k, s in enumerate(spans_l) if s == sp_id]
        m_r = np.concatenate([np.flatnonzero(on & (run == k)) for k in ks])
        if len(m_r) < 3:
            continue
        m_all = np.flatnonzero(ps["span"] == sp_id)
        m_all = m_all[np.argsort(ps["t"][m_all])]
        # Keep only held-out samples that are on-ink and glitch-filtered
        m_h = m_all[hold_mask[m_all]]
        if not len(m_h):
            continue
        xy_h = ps["xy"][m_h]
        t_h = ps["t"][m_h]
        if ink is not None:
            onk = ink.inside(xy_h)
            if onk.sum() >= 2:
                xy_h, t_h = xy_h[onk], t_h[onk]
        if len(xy_h) >= 7:
            from scipy.ndimage import median_filter
            med = np.c_[median_filter(xy_h[:, 0], 7, mode="mirror"), median_filter(xy_h[:, 1], 7, mode="mirror")]
            okg = np.linalg.norm(xy_h - med, axis=1) <= 6.0
            if okg.sum() >= 2:
                xy_h, t_h = xy_h[okg], t_h[okg]
        d_spatial.extend(cKDTree(hit[m_r]).query(xy_h)[0].tolist())
        # Time-aligned evaluation on normalized span time
        t0_sp, t1_sp = float(ps["t"][m_all[0]]), float(ps["t"][m_all[-1]])
        u_h = np.clip((t_h - t0_sp) / max(t1_sp - t0_sp, 1e-6), 0.0, 1.0)
        tr_t = t_r[m_r]
        u_r = (tr_t - tr_t[0]) / max(float(tr_t[-1] - tr_t[0]), 1e-6)
        rx = np.interp(u_h, u_r, hit[m_r, 0])
        ry = np.interp(u_h, u_r, hit[m_r, 1])
        d_time.extend(np.linalg.norm(np.c_[rx, ry] - xy_h, axis=1).tolist())
    if not d_spatial:
        return dict(status="NO_HELD_OUT_ON_INK_SAMPLES", spatial_p50_mm=None, spatial_p95_mm=None, time_p50_mm=None, time_p95_mm=None)
    ds_arr, dt_arr = np.asarray(d_spatial, float), np.asarray(d_time, float)
    return dict(
        status="TEMPORAL_BLOCK_HOLDOUT_20PCT_OK",
        held_out_samples=int(len(ds_arr)),
        holdout_frac=round(float(hold_mask.mean()), 3),
        spatial_p50_mm=round(float(np.percentile(ds_arr, 50)), 2),
        spatial_p95_mm=round(float(np.percentile(ds_arr, 95)), 2),
        time_p50_mm=round(float(np.percentile(dt_arr, 50)), 2),
        time_p95_mm=round(float(np.percentile(dt_arr, 95)), 2),
    )


def independent_metrics(D: Dict[str, Any], tr: Dict[str, Any], cfg: Dict[str, Any],
                        ink=None, curves: Dict[str, Any] | None = None,
                        vc_summary: Dict[str, Any] | None = None) -> Dict[str, Any]:
    """Bundle all Section 3.1 independent, non-circular metrics under new keys (never mutating legacy keys)."""
    ps = tr.get("video_samples") or {}
    noise = estimate_video_axis_noise(ps)
    ax_p50 = (vc_summary or {}).get("axis_angle_err_deg_p50")
    if ax_p50 is not None and noise.get("p50_deg"):
        ratio = round(float(ax_p50) / max(float(noise["p50_deg"]), 1e-6), 2)
        noise["robot_err_vs_noise_ratio"] = ratio
        noise["assessment"] = "WITHIN_VIDEO_MEASUREMENT_NOISE" if ax_p50 <= noise["p50_deg"] else "ABOVE_VIDEO_MEASUREMENT_NOISE"
    on = np.asarray(tr["on"], bool)
    hit = np.asarray(tr["ink_xy"], float)
    run = np.asarray(tr["run_idx"], int)
    path_mm = 0.0
    for k in set(int(r) for r in run[on]):
        m = np.flatnonzero(on & (run == k))
        if len(m) >= 2:
            path_mm += float(np.sum(np.linalg.norm(np.diff(hit[m], axis=0), axis=1)))
    return dict(
        holdout_20pct=temporal_holdout_eval(D, cfg, curves=curves, ink=ink),
        contact_endpoints=raw_contact_endpoints(D, tr, ink=ink),
        noncircular_iou=noncircular_ink_iou(tr, ink, cfg=cfg),
        sync_position=sync_position_error(tr, ink=ink),
        video_axis_noise=noise,
        on_paper_length_mm=round(path_mm, 1),
    )
