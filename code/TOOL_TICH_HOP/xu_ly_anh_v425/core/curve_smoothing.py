"""Derived, parametric continuous C2 curves (Cubic C2 first, Quintic comparison) with SO(3) RotationSpline.

Rules enforced per scope adjustment:
1. Try Cubic C2 spline first on real timestamps; compare Quintic when needed for acceleration/jerk control.
2. Separate EXACT_INTERPOLATION (passes through accepted points; warns on overshoot/ringing) from
   BOUNDED_SMOOTHING (tolerance-bounded roughness/jerk reduction; never claimed exact).
3. Fit across each entire contiguous segment cleanly (never pair-by-pair forcing zero velocity at knots),
   and explicitly check C0/C1/C2 continuity at interior knots.
4. Densely sample the constructed curve for visualization, Excel export, and simulation playback.
5. Preserve real timestamps, stationary pauses, travel direction, and missing-data breaks.
6. Interpolate orientation on SO(3) synchronized with t using RotationSpline + anchored geodesic smoothing.
7. Let the user choose target_point: MARKER_BASE, NOMINAL_TIP, or CONTACT_ESTIMATE (when available).
8. Preserve raw measured trajectory.xlsx completely untouched.
"""
from __future__ import annotations

import csv
import hashlib
import json
import math
import uuid
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
try:
    from .tzvn import TZ_VN as _TZ_VN_SAFE
except ImportError:                     # module loaded outside the core package
    from tzvn import TZ_VN as _TZ_VN_SAFE  # type: ignore

import numpy as np
from scipy.interpolate import BSpline, CubicSpline, PPoly, make_interp_spline
from scipy.linalg import lstsq, solveh_banded
from scipy.spatial.transform import Rotation, RotationSpline, Slerp

from .b0_reference import BRISTLE_LENGTH_MM, TCP_LOCAL_MM, TIP_LOCAL_MM, rpy_zyx_from_R
from .xlsx_export import _write_workbook

CURVE_KIND_BY_MODE = {
    ("exact_interpolation", "cubic_c2"): "DERIVED_EXACT_CUBIC_C2_INTERPOLATION",
    ("exact_interpolation", "quintic"): "DERIVED_EXACT_QUINTIC_INTERPOLATION",
    ("bounded_smoothing", "cubic_c2"): "DERIVED_BOUNDED_SMOOTHED_CUBIC_C2",
    ("bounded_smoothing", "quintic"): "DERIVED_BOUNDED_SMOOTHED_QUINTIC",
}
VALID_SPLINE_MODES = ("cubic_c2", "quintic")
VALID_FIT_MODES = ("exact_interpolation", "bounded_smoothing", "EXACT_INTERPOLATION", "ROBUST_BOUNDED_SMOOTHING")
FIT_MODE_CANONICAL = {
    "exact_interpolation": "EXACT_INTERPOLATION",
    "EXACT_INTERPOLATION": "EXACT_INTERPOLATION",
    "bounded_smoothing": "ROBUST_BOUNDED_SMOOTHING",
    "ROBUST_BOUNDED_SMOOTHING": "ROBUST_BOUNDED_SMOOTHING",
}
FIT_MODE_INTERNAL = {
    "exact_interpolation": "exact_interpolation",
    "EXACT_INTERPOLATION": "exact_interpolation",
    "bounded_smoothing": "bounded_smoothing",
    "ROBUST_BOUNDED_SMOOTHING": "bounded_smoothing",
}
VALID_TARGET_POINTS = ("NOMINAL_TIP", "MARKER_BASE", "CONTACT_ESTIMATE")
TARGET_POINT_LABELS = {
    "NOMINAL_TIP": "Đầu bút danh định (-88 mm)",
    "MARKER_BASE": "Tâm đáy khối marker (B0)",
    "CONTACT_ESTIMATE": "Điểm tiếp xúc ước lượng",
}
ALGORITHM_VERSION = "parametric_cubic_c2_so3_v3"


@dataclass(frozen=True)
class CurveSettings:
    max_deviation_mm: float = 3.0
    max_rot_deviation_deg: float = 5.0
    max_step_mm: float = 20.0
    max_rotation_step_deg: float = 20.0
    subdivisions: int = 5
    max_controls: int = 512
    first_frame: int | None = None
    last_frame: int | None = None
    spline_mode: str = "cubic_c2"          # "cubic_c2" (default) | "quintic"
    fit_mode: str = "bounded_smoothing"    # "exact_interpolation" / "EXACT_INTERPOLATION" | "bounded_smoothing" / "ROBUST_BOUNDED_SMOOTHING"
    target_point: str = "NOMINAL_TIP"      # "NOMINAL_TIP" | "MARKER_BASE" | "CONTACT_ESTIMATE"

    def validate(self) -> None:
        if self.spline_mode not in VALID_SPLINE_MODES:
            raise ValueError(f"spline_mode phải thuộc {VALID_SPLINE_MODES}")
        if self.fit_mode not in VALID_FIT_MODES:
            raise ValueError(f"fit_mode phải thuộc {VALID_FIT_MODES}")
        if self.target_point not in VALID_TARGET_POINTS:
            raise ValueError(f"target_point phải thuộc {VALID_TARGET_POINTS}")
        if not math.isfinite(self.max_deviation_mm) or not 0.0 <= self.max_deviation_mm <= 20.0:
            raise ValueError("Độ lệch tối đa phải từ 0 đến 20 mm.")
        if not math.isfinite(self.max_rot_deviation_deg) or not 0.0 <= self.max_rot_deviation_deg <= 45.0:
            raise ValueError("Độ lệch góc tối đa phải từ 0 đến 45 độ.")
        if self.max_step_mm <= 0.0 or self.max_rotation_step_deg <= 0.0:
            raise ValueError("Ngưỡng tách gián đoạn phải dương.")
        if not 1 <= self.subdivisions <= 20 or self.max_controls < 6:
            raise ValueError("Số mẫu dày (1..20) hoặc số điểm điều khiển (>=6) không hợp lệ.")
        if self.first_frame is not None and self.last_frame is not None and self.first_frame > self.last_frame:
            raise ValueError("Frame bắt đầu phải nhỏ hơn hoặc bằng frame kết thúc.")

    @property
    def fit_mode_internal(self) -> str:
        return FIT_MODE_INTERNAL[self.fit_mode]

    @property
    def fit_mode_canonical(self) -> str:
        return FIT_MODE_CANONICAL[self.fit_mode]


def _geodesic_angle_deg(R1: np.ndarray, R2: np.ndarray) -> float:
    tr = float(np.trace(np.asarray(R1, dtype=np.float64).T @ np.asarray(R2, dtype=np.float64)))
    return float(math.degrees(math.acos(max(-1.0, min(1.0, 0.5 * (tr - 1.0))))))


def _check_spline_continuity(spline_obj: Any, duration: float, degree: int) -> Dict[str, Any]:
    """Verify exact C0/C1/C2 jump gaps at all interior breakpoints of a spline on u in [0, 1]."""
    if isinstance(spline_obj, PPoly):
        pps = [PPoly(spline_obj.c[:, :, dim], spline_obj.x) for dim in range(spline_obj.c.shape[2])] if spline_obj.c.ndim == 3 else [spline_obj]
    else:
        tck_t, tck_c, tck_k = spline_obj.tck
        if tck_c.ndim == 2:
            pps = [PPoly.from_spline((tck_t, tck_c[:, dim], tck_k)) for dim in range(tck_c.shape[1])]
        else:
            pps = [PPoly.from_spline(spline_obj)]

    n_pieces = len(pps[0].x) - 1
    if n_pieces <= 1:
        cont_label = "C2_CONTINUOUS_SINGLE_SPAN" if degree >= 3 else ("C1_ONLY_SINGLE_SPAN" if degree == 2 else "C0_ONLY_2PTS")
        return {
            "continuity_achieved": cont_label,
            "c0_pos_gap_mm": 0.0,
            "c1_vel_gap_mm_s": 0.0,
            "c2_acc_gap_mm_s2": 0.0,
            "is_c2_continuous": degree >= 3,
        }

    # Evaluate left-side piece at dx = x[k]-x[k-1] vs right-side piece at dx = 0 for u-order 0, 1, 2
    max_c0, max_c1, max_c2 = 0.0, 0.0, 0.0
    xs = pps[0].x
    for pp in pps:
        pp_d1 = pp.derivative(1)
        pp_d2 = pp.derivative(2)
        c0_sq, c1_sq, c2_sq = [], [], []
        for k in range(1, n_pieces):
            dx = float(xs[k] - xs[k - 1])
            if dx <= 1e-12 or (xs[k + 1] - xs[k]) <= 1e-12:
                continue
            max_c0 = max(max_c0, abs(float(np.polyval(pp.c[:, k - 1], dx) - pp.c[-1, k])))
            max_c1 = max(max_c1, abs(float(np.polyval(pp_d1.c[:, k - 1], dx) - pp_d1.c[-1, k])) / duration)
            max_c2 = max(max_c2, abs(float(np.polyval(pp_d2.c[:, k - 1], dx) - pp_d2.c[-1, k])) / (duration ** 2))

    if degree >= 3 and max_c0 < 1e-6 and max_c1 < 1e-4 and max_c2 < 1e-2:
        cont_label = "C2_CONTINUOUS"
        is_c2 = True
    elif degree == 2 and max_c0 < 1e-6 and max_c1 < 1e-4:
        cont_label = "C1_ONLY_3PTS"
        is_c2 = False
    elif degree == 1:
        cont_label = "C0_ONLY_2PTS"
        is_c2 = False
    else:
        cont_label = f"C1_WITH_C2_GAP({max_c2:.2e})" if max_c1 < 1e-4 else f"DISCONTINUOUS({max_c0:.2e})"
        is_c2 = False
    return {
        "continuity_achieved": cont_label,
        "c0_pos_gap_mm": max_c0,
        "c1_vel_gap_mm_s": max_c1,
        "c2_acc_gap_mm_s2": max_c2,
        "is_c2_continuous": is_c2,
    }


def _evaluate_spline_metrics(
    spline: Any,
    u: np.ndarray,
    dense_u: np.ndarray,
    points: np.ndarray,
    chord: np.ndarray,
    duration: float,
    degree: int,
    val_u: Optional[np.ndarray] = None,
    val_chord: Optional[np.ndarray] = None,
    check_continuity: bool = True,
) -> Dict[str, Any]:
    fitted_at_u = spline(u)
    dense = spline(dense_u)
    point_diff = fitted_at_u - points
    point_err = np.linalg.norm(point_diff, axis=1)
    deviation = float(np.max(point_err))
    chord_export = float(np.max(np.linalg.norm(dense - chord, axis=1)))
    if val_u is not None and val_chord is not None:
        val_pts = spline(val_u)
        chord_deviation = max(chord_export, float(np.max(np.linalg.norm(val_pts - val_chord, axis=1))))
    else:
        chord_deviation = chord_export

    if not check_continuity:
        return {
            "spline": spline,
            "duration": duration,
            "u": u,
            "dense_u": dense_u,
            "max_source_deviation_mm": deviation,
            "max_chord_deviation_mm": chord_deviation,
        }

    d1 = spline(dense_u, 1) / duration
    d2 = (spline(dense_u, 2) / (duration ** 2)) if degree >= 2 else np.zeros_like(dense)
    d3 = (spline(dense_u, 3) / (duration ** 3)) if degree >= 3 else np.zeros_like(dense)
    max_speed = float(np.max(np.linalg.norm(d1, axis=1)))
    max_acc = float(np.max(np.linalg.norm(d2, axis=1)))
    d3_norm = np.linalg.norm(d3, axis=1)
    jerk_rms = float(np.sqrt(np.trapezoid(np.sum(d3 ** 2, axis=1), dense_u)))
    max_jerk_step = float(np.max(np.abs(np.diff(d3_norm)))) if len(d3_norm) > 1 else 0.0
    cont = _check_spline_continuity(spline, duration, degree)

    # Spurious high-frequency zig-zag vs genuine slow calligraphic hooks/loops:
    # check dense chord overshoot and high-frequency rapid reversals where motion step > 0.5mm.
    diffs = np.diff(points, axis=0)
    step_norms = np.linalg.norm(diffs, axis=1)
    med_step = float(np.median(step_norms)) if len(step_norms) > 0 else 0.0
    reversals = 0
    if len(diffs) >= 3:
        norms_safe = np.maximum(step_norms, 1e-9)[:, None]
        dirs = diffs / norms_safe
        dots = np.sum(dirs[:-1] * dirs[1:], axis=1)
        valid_pairs = (step_norms[:-1] > 0.5) & (step_norms[1:] > 0.5)
        reversals = int(np.sum((dots < -0.35) & valid_pairs))
    oscillation_warning = bool(
        (chord_deviation > max(2.0, 0.75 * med_step + 0.5))
        or (reversals >= max(4, len(diffs) // 3) and chord_deviation > 0.8)
    )

    return {
        "spline": spline,
        "duration": duration,
        "u": u,
        "dense_u": dense_u,
        "tip": dense,
        "fitted_at_u": fitted_at_u,
        "point_diff_mm": point_diff,
        "point_err_norm_mm": point_err,
        "derivatives": [d1, d2, d3],
        "degree": degree,
        "max_source_deviation_mm": deviation,
        "max_chord_deviation_mm": chord_deviation,
        "max_speed_mm_s": max_speed,
        "max_acc_mm_s2": max_acc,
        "fitted_jerk_rms_mm_s3": jerk_rms,
        "max_jerk_step_mm_s3": max_jerk_step,
        "oscillation_warning": oscillation_warning,
        **cont,
    }


def _solve_weighted_bspline_gram(
    M_data: np.ndarray,
    rhs_data: np.ndarray,
    P_gram: np.ndarray,
    a: np.ndarray,
    penalty: np.ndarray,
    knots: np.ndarray,
    degree: int,
    points: np.ndarray,
    weights: np.ndarray,
    s_val: float,
    pin_idx: List[int],
    free_idx: List[int],
) -> BSpline:
    count = a.shape[1]
    fixed = np.zeros((count, 3), dtype=np.float64)
    if pin_idx:
        fixed[0] = points[0] if 0 in pin_idx else 0.0
        if (count - 1) in pin_idx:
            fixed[-1] = points[-1]
    if free_idx:
        H = M_data + s_val * P_gram
        rhs = rhs_data[free_idx] - (H[np.ix_(free_idx, pin_idx)] @ fixed[pin_idx] if pin_idx else 0.0)
        H_ff = H[np.ix_(free_idx, free_idx)]
        m_f = len(free_idx)
        solved = False
        if m_f > degree + 2:
            try:
                ab = np.zeros((degree + 1, m_f), dtype=np.float64)
                for d in range(degree + 1):
                    ab[d, : m_f - d] = np.diagonal(H_ff, offset=-d)
                ab[0] += 1e-11
                fixed[free_idx] = solveh_banded(ab, rhs, lower=True, check_finite=False)
                solved = True
            except np.linalg.LinAlgError:
                solved = False
        if not solved:
            try:
                fixed[free_idx] = np.linalg.solve(H_ff + 1e-11 * np.eye(m_f, dtype=np.float64), rhs)
            except np.linalg.LinAlgError:
                matrix = np.vstack((a * np.sqrt(weights[:, None]), penalty * math.sqrt(s_val)))
                target = np.vstack((points * np.sqrt(weights[:, None]), np.zeros((len(penalty), 3), dtype=np.float64)))
                rhs_fb = target - (matrix[:, pin_idx] @ fixed[pin_idx] if pin_idx else 0.0)
                fixed[free_idx] = lstsq(matrix[:, free_idx], rhs_fb, lapack_driver="gelsy")[0]
    return BSpline(knots, fixed, degree, extrapolate=False)


def _fit_degree_for_count(
    u: np.ndarray,
    duration: float,
    points: np.ndarray,
    weights: np.ndarray,
    degree: int,
    max_deviation_mm: float,
    count: int,
    dense_u: np.ndarray,
    chord: np.ndarray,
    val_u: np.ndarray,
    val_chord: np.ndarray,
) -> Tuple[Optional[Dict[str, Any]], List[Dict[str, Any]], Optional[float]]:
    n = len(u)
    if count >= n:
        count = n
        knots = make_interp_spline(u, points, k=degree).t
    else:
        interior_count = max(1, count - degree - 1)
        count = interior_count + degree + 1
        interior = np.quantile(u, np.linspace(0.0, 1.0, interior_count + 2)[1:-1])
        knots = np.r_[np.zeros(degree + 1), interior, np.ones(degree + 1)]

    basis = BSpline(knots, np.eye(count), degree, extrapolate=False)
    a = basis(u)
    gx, gw = np.polynomial.legendre.leggauss(5)
    pen_order = 2 if degree == 3 else 3
    spans = np.unique(knots)
    lo, hi = spans[:-1], spans[1:]
    nodes = ((hi - lo)[:, None] * (gx + 1.0) / 2.0 + lo[:, None]).ravel()
    quad_w = ((hi - lo)[:, None] * gw / 2.0).ravel()
    penalty = basis(nodes, nu=pen_order) * np.sqrt(quad_w[:, None])
    pnorm = float(np.linalg.norm(penalty))
    if pnorm > 0.0:
        penalty *= float(np.linalg.norm(a)) / pnorm

    # Precompute Gram normal-equation matrices once across all s_val & bisections
    wa = a * weights[:, None]
    M_base = wa.T @ a
    rhs_base = wa.T @ points
    P_gram = penalty.T @ penalty

    # Only hard-pin high-confidence endpoints (>=0.85); allow weighted fit for low-quality endpoints (FLOW/FALLBACK)
    pin_idx: List[int] = []
    if float(weights[0]) >= 0.85:
        pin_idx.append(0)
    if float(weights[-1]) >= 0.85 and count > 1:
        pin_idx.append(count - 1)
    free_idx = [j for j in range(count) if j not in pin_idx]
    huber_k = max(0.35, 0.90 * max_deviation_mm)

    best: Optional[Dict[str, Any]] = None
    source_ok_cands: List[Dict[str, Any]] = []
    baseline_jerk: Optional[float] = None
    method_tag = "CUBIC_C2_ROBUST_BOUNDED_SMOOTH" if degree == 3 else "QUINTIC_JERK_ROBUST_BOUNDED_SMOOTH"

    def _eval_strength(s_val: float, full_eval: bool = False) -> Tuple[Optional[Dict[str, Any]], bool]:
        nonlocal baseline_jerk
        sp = _solve_weighted_bspline_gram(M_base, rhs_base, P_gram, a, penalty, knots, degree, points, weights, s_val, pin_idx, free_idx)
        # 1 Huber IRLS refinement pass only on statistical residual outliers so normal bends don't breach hard bound
        if s_val > 0.0:
            err_n = np.linalg.norm(sp(u) - points, axis=1)
            thresh = max(huber_k, 3.0 * float(np.median(err_n)))
            if float(np.max(err_n)) > thresh:
                w_huber = weights * np.minimum(1.0, thresh / np.maximum(1e-6, err_n))
                wah = a * w_huber[:, None]
                sp = _solve_weighted_bspline_gram(
                    wah.T @ a, wah.T @ points, P_gram, a, penalty, knots, degree, points, w_huber, s_val, pin_idx, free_idx
                )
        ev = _evaluate_spline_metrics(
            sp, u, dense_u, points, chord, duration, degree,
            val_u=val_u, val_chord=val_chord, check_continuity=(full_eval or baseline_jerk is None),
        )
        if baseline_jerk is None:
            baseline_jerk = ev["fitted_jerk_rms_mm_s3"]
        src_ok = ev["max_source_deviation_mm"] <= max_deviation_mm + 1e-7
        chord_ok = ev["max_chord_deviation_mm"] <= max_deviation_mm + 1e-7
        if src_ok:
            cand_doc = dict(
                ev,
                strength=s_val,
                n_controls=count,
                method=method_tag,
                baseline_jerk_rms_mm_s3=baseline_jerk,
                bound_satisfied=chord_ok,
            )
            source_ok_cands.append(cand_doc)
            return cand_doc, chord_ok
        return None, False

    grid_s = (0.0, 1e-4, 1e-3, 1e-2, 0.1, 1.0, 10.0, 100.0, 1000.0, 10000.0, 100000.0)
    last_good_s: Optional[float] = None
    first_bad_s: Optional[float] = None
    for s_val in grid_s:
        cand, both_ok = _eval_strength(s_val, full_eval=False)
        if cand is not None and both_ok:
            best = cand
            last_good_s = s_val
        elif last_good_s is not None and first_bad_s is None and (cand is None or not both_ok):
            first_bad_s = s_val
            break

    if last_good_s is not None and first_bad_s is not None and first_bad_s > max(1e-6, last_good_s):
        lo_s = max(1e-5, last_good_s)
        hi_s = first_bad_s
        for _ in range(10):
            mid_s = math.sqrt(lo_s * hi_s)
            cand_m, both_ok_m = _eval_strength(mid_s, full_eval=False)
            if cand_m is not None and both_ok_m:
                best = cand_m
                lo_s = mid_s
            else:
                hi_s = mid_s

    if best is not None and "is_c2_continuous" not in best:
        best_full = _evaluate_spline_metrics(
            best["spline"], u, dense_u, points, chord, duration, degree,
            val_u=val_u, val_chord=val_chord, check_continuity=True,
        )
        best.update(best_full)
    elif best is None and source_ok_cands:
        chosen_sc = min(source_ok_cands, key=lambda d: (d["max_chord_deviation_mm"], d.get("strength", 0.0)))
        if "is_c2_continuous" not in chosen_sc:
            chosen_sc.update(_evaluate_spline_metrics(
                chosen_sc["spline"], u, dense_u, points, chord, duration, degree,
                val_u=val_u, val_chord=val_chord, check_continuity=True,
            ))

    return best, source_ok_cands, baseline_jerk


def _fit_degree(
    u: np.ndarray,
    duration: float,
    points: np.ndarray,
    weights: np.ndarray,
    target_degree: int,
    fit_mode: str,
    max_deviation_mm: float,
    max_controls: int,
    dense_u: np.ndarray,
    chord: np.ndarray,
    val_u: Optional[np.ndarray] = None,
    val_chord: Optional[np.ndarray] = None,
) -> Dict[str, Any]:
    """Fit an entire contiguous segment using EXACT_INTERPOLATION or ROBUST_BOUNDED_SMOOTHING."""
    n = len(u)
    degree = min(target_degree, n - 1)
    if val_u is None:
        val_u = dense_u
    if val_chord is None:
        val_chord = chord

    fit_internal = FIT_MODE_INTERNAL.get(fit_mode, fit_mode)
    if fit_internal == "exact_interpolation" or n <= 3:
        if degree == 3 and n >= 4:
            sp = CubicSpline(u, points, bc_type="not-a-knot")
            method = "CUBIC_C2_EXACT_INTERP"
        else:
            sp = make_interp_spline(u, points, k=degree)
            method = f"DEG{degree}_EXACT_INTERP"
        res = _evaluate_spline_metrics(sp, u, dense_u, points, chord, duration, degree, val_u=val_u, val_chord=val_chord)
        res.update(strength=0.0, n_controls=n, method=method, baseline_jerk_rms_mm_s3=res["fitted_jerk_rms_mm_s3"], bound_satisfied=True)
        return res

    # Test finite adaptive control-point candidates when n >= 24; score by shape fidelity + smoothness
    full_c = min(n, max_controls)
    cand_counts = [full_c]
    if n >= 24:
        compact_c = max(degree + 3, min(full_c // 2, 160))
        if compact_c < full_c:
            cand_counts.append(compact_c)

    valid_bests: List[Dict[str, Any]] = []
    all_src_cands: List[Dict[str, Any]] = []
    baseline_jerk: Optional[float] = None
    for c_num in cand_counts:
        b_c, src_c, b_jk = _fit_degree_for_count(
            u, duration, points, weights, degree, max_deviation_mm, c_num, dense_u, chord, val_u, val_chord
        )
        if baseline_jerk is None and b_jk is not None:
            baseline_jerk = b_jk
        if b_c is not None:
            valid_bests.append(b_c)
        all_src_cands.extend(src_c)

    if valid_bests:
        inv_dev = 1.0 / max(0.1, max_deviation_mm)
        inv_jk = 1.0 / max(1.0, float(baseline_jerk or valid_bests[0]["fitted_jerk_rms_mm_s3"]))
        return min(
            valid_bests,
            key=lambda d: (
                0.45 * (d["max_chord_deviation_mm"] * inv_dev)
                + 0.30 * (d["max_source_deviation_mm"] * inv_dev)
                + 0.25 * min(2.0, d["fitted_jerk_rms_mm_s3"] * inv_jk)
            ),
        )
    if all_src_cands:
        chosen = min(all_src_cands, key=lambda d: (d["max_chord_deviation_mm"], d.get("fitted_jerk_rms_mm_s3", -d.get("strength", 0.0))))
        if "is_c2_continuous" not in chosen:
            chosen.update(_evaluate_spline_metrics(
                chosen["spline"], u, dense_u, points, chord, duration, degree,
                val_u=val_u, val_chord=val_chord, check_continuity=True,
            ))
        chosen["oscillation_warning"] = True
        chosen["method"] = f"{chosen['method']}_CHORD_OVERSHOOT_WARN"
        return chosen

    # Never clamp knot velocities to 0: fall back strictly to whole-segment exact spline with warning
    sp_fb = CubicSpline(u, points, bc_type="not-a-knot") if (degree == 3 and n >= 4) else make_interp_spline(u, points, k=degree)
    ev_fb = _evaluate_spline_metrics(sp_fb, u, dense_u, points, chord, duration, degree, val_u=val_u, val_chord=val_chord)
    ev_fb.update(
        strength=0.0,
        n_controls=n,
        method=f"DEG{degree}_EXACT_FALLBACK_WARN",
        baseline_jerk_rms_mm_s3=baseline_jerk or ev_fb["fitted_jerk_rms_mm_s3"],
        bound_satisfied=False,
        oscillation_warning=True,
    )
    return ev_fb


def _fit(t: np.ndarray, points: np.ndarray, weights: np.ndarray, settings: CurveSettings) -> Dict[str, Any]:
    """Fit one uninterrupted segment with primary mode (Cubic C2 default) + independent dense validation."""
    n = len(t)
    duration = float(t[-1] - t[0])
    if n < 2 or duration <= 0.0:
        raise ValueError("Segment cần ít nhất 2 điểm với timestamp tăng nghiêm ngặt.")
    u = (t - t[0]) / duration
    dense_u = np.unique(np.r_[u, np.concatenate([np.linspace(u[i], u[i + 1], settings.subdivisions + 1) for i in range(n - 1)])])
    chord = np.column_stack([np.interp(dense_u, u, points[:, j]) for j in range(3)])
    val_subdiv = max(settings.subdivisions * 2, 12)
    val_u = np.unique(np.r_[u, np.concatenate([np.linspace(u[i], u[i + 1], val_subdiv + 1) for i in range(n - 1)])])
    val_chord = np.column_stack([np.interp(val_u, u, points[:, j]) for j in range(3)])

    primary_deg = 3 if settings.spline_mode == "cubic_c2" else 5
    primary = _fit_degree(
        u, duration, points, weights, primary_deg,
        settings.fit_mode, settings.max_deviation_mm, settings.max_controls, dense_u, chord, val_u=val_u, val_chord=val_chord,
    )
    primary["val_u"] = val_u

    # Compute side-by-side comparison (Cubic C2 vs Quintic) when n >= 6
    if n >= 6:
        comp_deg = 5 if primary_deg == 3 else 3
        comp = _fit_degree(
            u, duration, points, weights, comp_deg,
            settings.fit_mode, settings.max_deviation_mm, settings.max_controls, dense_u, chord, val_u=val_u, val_chord=val_chord,
        )
        c_dict = primary if primary_deg == 3 else comp
        q_dict = comp if primary_deg == 3 else primary
        primary["comparison"] = {
            "primary_mode": settings.spline_mode,
            "cubic_c2": {
                "max_source_dev_mm": round(c_dict["max_source_deviation_mm"], 4),
                "max_chord_dev_mm": round(c_dict["max_chord_deviation_mm"], 4),
                "max_acc_mm_s2": round(c_dict["max_acc_mm_s2"], 2),
                "jerk_rms_mm_s3": round(c_dict["fitted_jerk_rms_mm_s3"], 2),
                "c2_continuous": c_dict["is_c2_continuous"],
            },
            "quintic": {
                "max_source_dev_mm": round(q_dict["max_source_deviation_mm"], 4),
                "max_chord_dev_mm": round(q_dict["max_chord_deviation_mm"], 4),
                "max_acc_mm_s2": round(q_dict["max_acc_mm_s2"], 2),
                "jerk_rms_mm_s3": round(q_dict["fitted_jerk_rms_mm_s3"], 2),
                "c2_continuous": q_dict["is_c2_continuous"],
            },
        }
    else:
        primary["comparison"] = {"primary_mode": settings.spline_mode, "note": "n<6_no_quintic_comparison"}
    return primary


def _smooth_so3_anchored(
    R_meas: List[np.ndarray],
    weights: np.ndarray,
    max_rot_dev_deg: float,
) -> List[np.ndarray]:
    """Bounded weighted geodesic tangent-space smoothing on SO(3), anchored at segment endpoints."""
    n = len(R_meas)
    if n <= 2 or max_rot_dev_deg <= 0.0:
        return [np.asarray(r, dtype=np.float64) for r in R_meas]
    cur = [np.asarray(r, dtype=np.float64).copy() for r in R_meas]
    for _ in range(8):
        nxt = [cur[0]]
        for i in range(1, n - 1):
            ri = cur[i]
            wi = float(weights[i])
            w_prev = 0.25 * float(weights[i - 1])
            w_curr = 0.50 * wi
            w_next = 0.25 * float(weights[i + 1])
            w_sum = w_prev + w_curr + w_next
            dv_prev = Rotation.from_matrix(ri.T @ cur[i - 1]).as_rotvec()
            dv_next = Rotation.from_matrix(ri.T @ cur[i + 1]).as_rotvec()
            delta_vec = (w_prev * dv_prev + w_next * dv_next) / max(w_sum, 1e-9)
            cand = ri @ Rotation.from_rotvec(delta_vec).as_matrix()
            if _geodesic_angle_deg(cand, R_meas[i]) <= max_rot_dev_deg:
                nxt.append(cand)
            else:
                nxt.append(ri)
        nxt.append(cur[-1])
        cur = nxt
    return cur


def _extract_point_for_row(row: Dict[str, Any], target_point: str) -> Optional[Tuple[float, float, float]]:
    pose = row["b0"]
    if not pose.get("valid"):
        return None
    if target_point == "NOMINAL_TIP":
        return tuple(float(v) for v in pose["tip"])
    if target_point == "MARKER_BASE":
        return tuple(float(v) for v in pose["xyz"])
    if target_point == "CONTACT_ESTIMATE":
        c = pose.get("contact") or row.get("contact")
        if isinstance(c, dict) and c.get("valid") and c.get("xyz") is not None:
            xyz = tuple(float(v) for v in c["xyz"])
            if all(math.isfinite(v) for v in xyz):
                return xyz
        return None
    return None


def _reconstruct_marker_tip_tcp(point_xyz: np.ndarray, R: np.ndarray, target_point: str) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    if target_point == "MARKER_BASE":
        marker = point_xyz
        tip = marker + R @ TIP_LOCAL_MM
        tcp = marker + R @ TCP_LOCAL_MM
        return marker, tip, tcp
    if target_point == "NOMINAL_TIP":
        tip = point_xyz
        marker = tip - R @ TIP_LOCAL_MM
        tcp = marker + R @ TCP_LOCAL_MM
        return marker, tip, tcp
    # CONTACT_ESTIMATE: marker/tip reconstructed only if caller supplies body pose separately; return contact as target
    return np.full(3, math.nan), np.full(3, math.nan), np.full(3, math.nan)


def build_curve(data: Any, settings: CurveSettings = CurveSettings()) -> Dict[str, Any]:
    """Build parametric C2 curve x(t),y(t),z(t) + SO(3) RotationSpline per valid continuous segment."""
    settings.validate()
    source = data.rows("accepted")
    times = np.array([float(row["timestamp_s"]) for row in source], dtype=np.float64)
    if not np.isfinite(times).all() or np.any(np.diff(times) <= 0.0):
        raise ValueError("Timeline phải hữu hạn và tăng nghiêm ngặt; không tự sắp xếp/sửa thời gian.")

    if settings.target_point == "CONTACT_ESTIMATE":
        has_any_contact = any(_extract_point_for_row(r, "CONTACT_ESTIMATE") is not None for r in source)
        if not has_any_contact:
            raise ValueError(
                "Dữ liệu hiện tại chưa có tọa độ điểm tiếp xúc ước lượng (CONTACT_ESTIMATE); "
                "không tự gán Z=0. Hãy chọn 'Đầu bút danh định (-88 mm)' hoặc 'Tâm đáy marker (B0)'."
            )

    nominal_dt = float(np.median(np.diff(times))) if len(times) > 1 else math.inf
    groups: List[List[int]] = []
    current: List[int] = []
    reasons: Dict[int, str] = {}

    for i, row in enumerate(source):
        fid = int(row["frame_id"])
        pose = row["b0"]
        pt = _extract_point_for_row(row, settings.target_point)
        inside = (settings.first_frame is None or fid >= settings.first_frame) and (settings.last_frame is None or fid <= settings.last_frame)
        if not pose["valid"] or pt is None or not inside:
            if current:
                groups.append(current)
                current = []
            reasons[i] = "SOURCE_MISSING_OR_NOT_ACCEPTED" if (not pose["valid"] or pt is None) else "OUTSIDE_SELECTED_RANGE"
            continue
        if current:
            previous = source[current[-1]]
            prev_pose = previous["b0"]
            prev_pt = _extract_point_for_row(previous, settings.target_point)
            angle = float(np.degrees((Rotation.from_quat(prev_pose["quat"]).inv() * Rotation.from_quat(pose["quat"])).magnitude()))
            reason = ""
            if fid != int(previous["frame_id"]) + 1:
                reason = "FRAME_GAP"
            elif times[i] - times[current[-1]] > 1.5 * nominal_dt:
                reason = "TIMESTAMP_GAP"
            elif (row.get("coordinate_frame"), row.get("reference_frame_id"), row.get("time_base")) != (
                previous.get("coordinate_frame"), previous.get("reference_frame_id"), previous.get("time_base")
            ):
                reason = "REFERENCE_CHANGE"
            elif np.linalg.norm(np.asarray(pt) - np.asarray(prev_pt)) > settings.max_step_mm or angle > settings.max_rotation_step_deg:
                reason = "SOFTWARE_JUMP_GUARD"
            if reason:
                groups.append(current)
                current = []
                reasons[i] = reason
        current.append(i)
    if current:
        groups.append(current)

    original: List[Dict[str, Any]] = [
        {
            "frame_id": int(r["frame_id"]),
            "pts": r["pts"],
            "time_base": r["time_base"],
            "timestamp_s": float(r["timestamp_s"]),
            "segment_id": None,
            "pose": None,
            "reason": reasons.get(i, ""),
            "method": "",
            "source_target_xyz": _extract_point_for_row(r, settings.target_point),
            "dev_xyz_mm": None,
            "dev_norm_mm": None,
            "rot_dev_deg": None,
        }
        for i, r in enumerate(source)
    ]

    samples: List[Dict[str, Any]] = []
    segments: List[Dict[str, Any]] = []
    spline_mid_refs: List[List[Any]] = []
    sample_id_counter = 0

    for segment_id, ids in enumerate(groups, 1):
        seg_first_sample_idx = len(samples)
        t = times[ids]
        pts = np.array([_extract_point_for_row(source[i], settings.target_point) for i in ids], dtype=np.float64)
        if len(ids) < 2:
            for i in ids:
                original[i]["reason"] = original[i]["reason"] or "TOO_SHORT_SINGLE_POINT"
            segments.append({
                "segment_id": segment_id,
                "first_frame": int(source[ids[0]]["frame_id"]),
                "last_frame": int(source[ids[-1]]["frame_id"]),
                "count": len(ids),
                "fitted": False,
                "reason": "TOO_SHORT_SINGLE_POINT",
            })
            continue

        def _pt_status_and_weight(r_row: Dict[str, Any]) -> Tuple[str, str, float]:
            st_s = str(r_row.get("pose_status", ""))
            bw = 0.35 if "FLOW" in st_s else (0.65 if "SINGLE" in st_s else 1.0)
            rep = r_row.get("reprojection_error_px", math.nan)
            sig = r_row.get("fisher_sigma_z_mm", math.nan)
            pen = 1.0
            if isinstance(rep, (int, float)) and math.isfinite(float(rep)) and float(rep) > 1.5:
                pen += 0.15 * ((float(rep) - 1.5) ** 2)
            if isinstance(sig, (int, float)) and math.isfinite(float(sig)) and float(sig) > 0.0:
                pen += (float(sig) / 10.0) ** 2
            w_val = max(0.15, min(1.0, bw / pen))
            q_flag = "FLOW_GAP_FILL" if "FLOW" in st_s else ("SINGLE_MARKER" if "SINGLE" in st_s else "OBSERVED_MULTI_MARKER")
            if settings.target_point == "CONTACT_ESTIMATE":
                c_src = str((r_row.get("b0") or {}).get("contact", {}).get("source", ""))
                c_st = str(r_row.get("contact_status", ""))
                if "FALLBACK" in c_src or "OCCLUDED" in c_st:
                    w_val = min(w_val, 0.25)
                    q_flag = "FALLBACK_OCCLUDED_ASSUMED"
                elif "CLAMPED" in c_src:
                    w_val = min(w_val, 0.45)
                    q_flag = "CLAMPED_MODEL_BOUND"
                else:
                    q_flag = c_src or "DERIVED_CONTACT_OBSERVED"
                src_pt_st = "DERIVED_CONTACT_MODEL"
            elif settings.target_point == "NOMINAL_TIP":
                src_pt_st = f"RIGID_OFFSET_88MM_FROM_{st_s or 'B0'}"
            else:
                src_pt_st = st_s or "B0_ORIGIN"
            return src_pt_st, q_flag, w_val

        pt_meta = [_pt_status_and_weight(source[i]) for i in ids]
        weights = np.array([m[2] for m in pt_meta], dtype=np.float64)
        for loc_i, orig_i in enumerate(ids):
            original[orig_i]["source_point_status"] = pt_meta[loc_i][0]
            original[orig_i]["point_quality_flag"] = pt_meta[loc_i][1]

        if settings.fit_mode_internal == "bounded_smoothing" and len(ids) >= 6:
            # Soft Huber downweight on sharp 1-frame acceleration spikes so isolated glitches don't freeze smoothing
            d2_norm = np.linalg.norm(pts[2:] - 2.0 * pts[1:-1] + pts[:-2], axis=1)
            med_d2 = max(0.8, float(np.median(d2_norm)))
            spike_mask = np.zeros(len(ids), dtype=bool)
            spike_mask[1:-1] = d2_norm > max(6.0, 4.5 * med_d2)
            weights = np.where(spike_mask, np.minimum(weights, 0.30), weights)

        # If targeting CONTACT_ESTIMATE, prepare C2 companion marker body positions so rigid shaft renders smoothly
        b0_pts = np.array([source[i]["b0"]["xyz"] for i in ids], dtype=np.float64)
        fit = _fit(t, pts, weights, settings)
        dense_t = t[0] + fit["dense_u"] * fit["duration"]
        dense_t_clip = np.clip(dense_t, t[0], t[-1])
        val_t_clip = np.clip(t[0] + fit["val_u"] * fit["duration"], t[0], t[-1])
        u_b0 = (t - t[0]) / max(1e-9, fit["duration"])
        if len(ids) >= 4:
            b0_interp_dense = CubicSpline(u_b0, b0_pts, bc_type="not-a-knot")(fit["dense_u"])
        else:
            b0_interp_dense = np.column_stack([np.interp(fit["dense_u"], u_b0, b0_pts[:, d]) for d in range(3)])

        # SO(3) orientation smoothing + RotationSpline synchronized with dense_t + dense inter-knot overshoot check
        R_meas_list = [np.asarray(source[i]["b0"]["R"], dtype=np.float64) for i in ids]
        if settings.fit_mode_internal == "bounded_smoothing":
            R_anchored = _smooth_so3_anchored(R_meas_list, weights, settings.max_rot_deviation_deg)
            ori_method = "SO3_GEODESIC_SMOOTH_ROTATION_SPLINE"
        else:
            R_anchored = R_meas_list
            ori_method = "SO3_EXACT_ROTATION_SPLINE"

        rot_seq = Rotation.from_matrix(np.asarray(R_anchored))
        rot_spline = RotationSpline(t, rot_seq)
        rots_dense = rot_spline(dense_t_clip)
        ang_vel_vec_dense = np.degrees(rot_spline(dense_t_clip, 1))
        ang_acc_vec_dense = np.degrees(rot_spline(dense_t_clip, 2))
        ang_vel_dense = np.linalg.norm(ang_vel_vec_dense, axis=1)
        ang_acc_dense = np.linalg.norm(ang_acc_vec_dense, axis=1)
        rots_at_t = rot_spline(t).as_matrix()
        rot_dev_at_t = [_geodesic_angle_deg(rots_at_t[m], R_meas_list[m]) for m in range(len(ids))]

        # Check orientation overshoot BETWEEN knots on the thicker validation grid against Slerp chord
        slerp_ref = Slerp(t, Rotation.from_matrix(np.asarray(R_meas_list)))
        val_rots_sp = rot_spline(val_t_clip).as_matrix()
        val_rots_sl = slerp_ref(val_t_clip).as_matrix()
        max_rot_chord_dev_deg = max(
            (_geodesic_angle_deg(val_rots_sp[m], val_rots_sl[m]) for m in range(len(val_t_clip))),
            default=0.0,
        )

        quats_raw = rots_dense.as_quat()
        prev_q: Optional[np.ndarray] = None
        prev_rpy_unwrap: Optional[Tuple[float, float, float]] = None
        seg_max_rigid_err_mm = 0.0
        seg_gimbal_lock_count = 0

        for k, ts in enumerate(dense_t):
            sample_id_counter += 1
            near = int(np.argmin(np.abs(t - ts)))
            index = ids[near] if abs(t[near] - ts) < 1e-9 else None
            if index is not None:
                ts = float(times[index])
            left = min(len(t) - 2, max(0, int(np.searchsorted(t, ts, side="right") - 1)))

            R_k = rots_dense[k].as_matrix()
            q_k = np.asarray(quats_raw[k], dtype=np.float64)
            q_k /= max(float(np.linalg.norm(q_k)), 1e-12)
            if prev_q is not None and float(np.dot(q_k, prev_q)) < 0.0:
                q_k = -q_k
            elif prev_q is None and q_k[3] < 0.0:
                q_k = -q_k
            prev_q = q_k
            rpy_k = rpy_zyx_from_R(R_k)
            if prev_rpy_unwrap is None:
                unwrap_rpy_k = (float(rpy_k[0]), float(rpy_k[1]), float(rpy_k[2]))
            else:
                unwrap_rpy_k = tuple(
                    float(prev_rpy_unwrap[idx] + ((float(rpy_k[idx]) - prev_rpy_unwrap[idx] + 180.0) % 360.0 - 180.0))
                    for idx in range(3)
                )
            prev_rpy_unwrap = unwrap_rpy_k
            gimbal_flag = bool(abs(abs(float(rpy_k[1])) - 90.0) <= 5.0)
            seg_gimbal_lock_count += int(gimbal_flag)

            target_xyz = fit["tip"][k]
            if settings.target_point == "CONTACT_ESTIMATE":
                marker_xyz = b0_interp_dense[k]
                tip_xyz = marker_xyz + R_k @ TIP_LOCAL_MM
                tcp_xyz = marker_xyz + R_k @ TCP_LOCAL_MM
            else:
                marker_xyz, tip_xyz, tcp_xyz = _reconstruct_marker_tip_tcp(target_xyz, R_k, settings.target_point)
            e_rigid_mm = float(np.linalg.norm(tip_xyz - (marker_xyz + R_k @ TIP_LOCAL_MM)))
            seg_max_rigid_err_mm = max(seg_max_rigid_err_mm, e_rigid_mm)
            pose = {
                "valid": True,
                "target_xyz": tuple(float(v) for v in target_xyz),
                "xyz": tuple(float(v) for v in marker_xyz),
                "tip": tuple(float(v) for v in tip_xyz),
                "tcp": tuple(float(v) for v in tcp_xyz),
                "quat": tuple(float(v) for v in q_k),
                "rpy": tuple(float(v) for v in rpy_k),
                "unwrap_rpy": unwrap_rpy_k,
                "e_rigid_mm": e_rigid_mm,
                "R": R_k,
            }
            vel_k = fit["derivatives"][0][k]
            acc_k = fit["derivatives"][1][k]
            jrk_k = fit["derivatives"][2][k]
            sample_kind = (
                ("EXACT_KNOT_SOURCE_TIME" if settings.fit_mode_internal == "exact_interpolation" else "SMOOTHED_SOURCE_TIME")
                if index is not None
                else "INTERPOLATED_NOT_MEASURED"
            )
            if index is not None:
                m_src = ids.index(index)
                src_st_k = pt_meta[m_src][0]
                qual_k = pt_meta[m_src][1]
            else:
                src_st_k = f"{settings.target_point}_INTERPOLATED"
                qual_k = "C2_PARAMETRIC_SAMPLE"

            record = {
                "sample_id": sample_id_counter,
                "segment_id": segment_id,
                "timestamp_s": float(ts),
                "frame_id": int(source[index]["frame_id"]) if index is not None else None,
                "pts": source[index]["pts"] if index is not None else None,
                "time_base": source[ids[left]]["time_base"],
                "left_frame_id": int(source[ids[left]]["frame_id"]),
                "right_frame_id": int(source[ids[left + 1]]["frame_id"]),
                "sample_kind": sample_kind,
                "target_point": settings.target_point,
                "source_point_status": src_st_k,
                "point_quality_flag": qual_k,
                "pose": pose,
                "velocity": vel_k,
                "acceleration": acc_k,
                "jerk": jrk_k,
                "speed_mm_s": float(np.linalg.norm(vel_k)),
                "accel_mm_s2": float(np.linalg.norm(acc_k)),
                "jerk_mm_s3": float(np.linalg.norm(jrk_k)),
                "ang_vel_vec_deg_s": ang_vel_vec_dense[k],
                "ang_acc_vec_deg_s2": ang_acc_vec_dense[k],
                "ang_vel_deg_s": float(ang_vel_dense[k]),
                "ang_acc_deg_s2": float(ang_acc_dense[k]),
                "reference_frame": "B0",
                "e_rigid_mm": e_rigid_mm,
                "gimbal_lock_flag": gimbal_flag,
                "unwrap_Roll_deg": unwrap_rpy_k[0],
                "unwrap_Pitch_deg": unwrap_rpy_k[1],
                "unwrap_Yaw_deg": unwrap_rpy_k[2],
                "orientation_method": ori_method,
                "orientation_causality": "OFFLINE_USES_FUTURE_FRAMES",
            }
            samples.append(record)
            if index is not None:
                m_src = ids.index(index)
                original[index].update(
                    segment_id=segment_id,
                    pose=pose,
                    method=fit["method"],
                    dev_xyz_mm=tuple(float(v) for v in fit["point_diff_mm"][m_src]),
                    dev_norm_mm=float(fit["point_err_norm_mm"][m_src]),
                    rot_dev_deg=float(rot_dev_at_t[m_src]),
                )

        if settings.target_point in ("NOMINAL_TIP", "MARKER_BASE") and fit.get("spline") is not None and len(dense_t) >= 2:
            sp_eval = fit["spline"]
            dur_s = max(1e-9, float(fit["duration"]))
            t0_s = float(t[0])
            t1_s = float(t[-1])
            for k_seg in range(len(dense_t) - 1):
                s_left = samples[seg_first_sample_idx + k_seg]
                s_right = samples[seg_first_sample_idx + k_seg + 1]
                q_ref = np.asarray(s_left["pose"]["quat"], dtype=np.float64)
                ta = float(dense_t[k_seg])
                tb = float(dense_t[k_seg + 1])
                for s_f in (0.25, 0.50, 0.75):
                    ts_mid = (1.0 - s_f) * ta + s_f * tb
                    u_mid = float(np.clip((ts_mid - t0_s) / dur_s, 0.0, 1.0))
                    tgt_mid = np.asarray(sp_eval(u_mid), dtype=np.float64)
                    R_mid = rot_spline(float(np.clip(ts_mid, t0_s, t1_s))).as_matrix()
                    m_mid, tip_mid, _ = _reconstruct_marker_tip_tcp(tgt_mid, R_mid, settings.target_point)
                    q_mid = np.asarray(Rotation.from_matrix(R_mid).as_quat(), dtype=np.float64)
                    q_mid /= max(float(np.linalg.norm(q_mid)), 1e-12)
                    if float(np.dot(q_mid, q_ref)) < 0.0:
                        q_mid = -q_mid
                    spline_mid_refs.append([
                        segment_id, int(s_left["sample_id"]), int(s_right["sample_id"]), float(s_f), float(ts_mid),
                        float(m_mid[0]), float(m_mid[1]), float(m_mid[2]),
                        float(tip_mid[0]), float(tip_mid[1]), float(tip_mid[2]),
                        float(q_mid[0]), float(q_mid[1]), float(q_mid[2]), float(q_mid[3]),
                    ])

        max_rot_dev = float(max(rot_dev_at_t)) if rot_dev_at_t else 0.0
        rot_bound_ok = bool(
            (max_rot_dev <= settings.max_rot_deviation_deg + 1e-6)
            and (max_rot_chord_dev_deg <= max(6.0, 1.5 * settings.max_rot_deviation_deg))
        )
        c2_ok = bool(fit["degree"] < 3 or fit["is_c2_continuous"])
        if not fit["bound_satisfied"] or not rot_bound_ok or not c2_ok:
            seg_acc = "NOT_ACCEPTED_FOR_PLANNING"
        elif fit["oscillation_warning"] or settings.fit_mode_internal == "exact_interpolation":
            seg_acc = "REVIEW"
        else:
            seg_acc = "ACCEPTED_FOR_PLANNING"

        seg_doc = {
            "segment_id": segment_id,
            "first_frame": int(source[ids[0]]["frame_id"]),
            "last_frame": int(source[ids[-1]]["frame_id"]),
            "count": len(ids),
            "fitted": True,
            "degree": int(fit["degree"]),
            "n_controls": int(fit.get("n_controls", len(ids))),
            "spline_mode": settings.spline_mode,
            "fit_mode": settings.fit_mode_internal,
            "fit_mode_canonical": settings.fit_mode_canonical,
            "target_point": settings.target_point,
            "strength": fit["strength"],
            "method": fit["method"],
            "orientation_method": ori_method,
            "orientation_causality": "OFFLINE_USES_FUTURE_FRAMES",
            "continuity_achieved": fit["continuity_achieved"],
            "is_c2_continuous": fit["is_c2_continuous"],
            "c0_pos_gap_mm": fit["c0_pos_gap_mm"],
            "c1_vel_gap_mm_s": fit["c1_vel_gap_mm_s"],
            "c2_acc_gap_mm_s2": fit["c2_acc_gap_mm_s2"],
            "max_source_deviation_mm": fit["max_source_deviation_mm"],
            "max_chord_deviation_mm": fit["max_chord_deviation_mm"],
            "max_rot_deviation_deg": max_rot_dev,
            "max_rot_chord_dev_deg": float(max_rot_chord_dev_deg),
            "rot_bound_satisfied": rot_bound_ok,
            "oscillation_warning": fit["oscillation_warning"],
            "bound_satisfied": fit["bound_satisfied"],
            "acceptance_status": seg_acc,
            "max_speed_mm_s": fit["max_speed_mm_s"],
            "max_acc_mm_s2": fit["max_acc_mm_s2"],
            "baseline_jerk_rms_mm_s3": fit["baseline_jerk_rms_mm_s3"],
            "fitted_jerk_rms_mm_s3": fit["fitted_jerk_rms_mm_s3"],
            "max_jerk_step_mm_s3": fit.get("max_jerk_step_mm_s3", 0.0),
            "max_rigid_body_err_mm": float(seg_max_rigid_err_mm),
            "gimbal_lock_count": int(seg_gimbal_lock_count),
            "comparison": fit["comparison"],
        }
        segments.append(seg_doc)

    fitted_segs = [s for s in segments if s.get("fitted")]
    if not fitted_segs or any(s.get("acceptance_status") == "NOT_ACCEPTED_FOR_PLANNING" for s in fitted_segs):
        overall_acc = "NOT_ACCEPTED_FOR_PLANNING"
    elif any(s.get("acceptance_status") == "REVIEW" for s in fitted_segs):
        overall_acc = "REVIEW"
    else:
        overall_acc = "ACCEPTED_FOR_PLANNING"

    traj_kind = CURVE_KIND_BY_MODE.get((settings.fit_mode_internal, settings.spline_mode), "DERIVED_PARAMETRIC_CURVE_NOT_MEASURED")
    return {
        "source": data.path,
        "settings": asdict(settings),
        "original": original,
        "samples": samples,
        "segments": segments,
        "spline_mid_refs": spline_mid_refs,
        "trajectory_kind": traj_kind,
        "fit_mode_canonical": settings.fit_mode_canonical,
        "acceptance_status": overall_acc,
        "target_point": settings.target_point,
        "orientation_method": "SO3_GEODESIC_SMOOTH_ROTATION_SPLINE" if settings.fit_mode_internal == "bounded_smoothing" else "SO3_EXACT_ROTATION_SPLINE",
        "orientation_causality": "OFFLINE_USES_FUTURE_FRAMES",
    }


def curve_arrays(result: Dict[str, Any]) -> Dict[str, np.ndarray]:
    arrays = {k: [] for k in ("bx", "by", "bz", "tx", "ty", "tz", "px", "py", "pz")}
    previous = None
    for row in result["samples"]:
        if previous is not None and row["segment_id"] != previous:
            for a in arrays.values():
                a.append(math.nan)
        previous = row["segment_id"]
        for keys, point in (
            (("bx", "by", "bz"), row["pose"]["xyz"]),
            (("tx", "ty", "tz"), row["pose"]["tip"]),
            (("px", "py", "pz"), row["pose"]["target_xyz"]),
        ):
            for key, value in zip(keys, point):
                arrays[key].append(value)
    return {key: np.asarray(value, dtype=np.float64) for key, value in arrays.items()}


def export_curve(result: Dict[str, Any], output_parent: Path) -> Path:
    """Export typed curve workbook (.xlsx with 4 sheets + CSV + manifest) without modifying source."""
    source = Path(result["source"])
    if not result["samples"]:
        raise ValueError("Chưa có đoạn đủ dữ liệu để xuất đường cong.")
    sha = hashlib.sha256(source.read_bytes()).hexdigest()
    out = Path(output_parent) / (datetime.now(_TZ_VN_SAFE).strftime("curve_%Y%m%d_%H%M%S_") + uuid.uuid4().hex[:6])
    out.mkdir(parents=True, exist_ok=False)

    headers = [
        "sample_id", "segment_id", "timestamp_s", "frame_id", "pts", "time_base",
        "left_frame_id", "right_frame_id", "sample_kind", "target_point",
        "source_point_status", "point_quality_flag",
        "Target_X_mm", "Target_Y_mm", "Target_Z_mm",
        "Marker_X_mm", "Marker_Y_mm", "Marker_Z_mm",
        "Tip_X_mm", "Tip_Y_mm", "Tip_Z_mm",
        "Roll_deg", "Pitch_deg", "Yaw_deg", "qx", "qy", "qz", "qw",
        "vx_mm_s", "vy_mm_s", "vz_mm_s", "speed_mm_s",
        "ax_mm_s2", "ay_mm_s2", "az_mm_s2", "accel_mm_s2",
        "jx_mm_s3", "jy_mm_s3", "jz_mm_s3", "jerk_mm_s3",
        "ang_vx_deg_s", "ang_vy_deg_s", "ang_vz_deg_s", "ang_vel_deg_s",
        "ang_ax_deg_s2", "ang_ay_deg_s2", "ang_az_deg_s2", "ang_acc_deg_s2",
        "reference_frame", "e_rigid_mm", "gimbal_lock_flag",
        "unwrap_Roll_deg", "unwrap_Pitch_deg", "unwrap_Yaw_deg",
        "orientation_method", "orientation_causality",
    ]
    matrix = []
    for idx_s, r in enumerate(result["samples"], start=1):
        p = r["pose"]
        av = r.get("ang_vel_vec_deg_s", (0.0, 0.0, 0.0))
        aa = r.get("ang_acc_vec_deg_s2", (0.0, 0.0, 0.0))
        urpy = r.get("unwrap_rpy") or p.get("unwrap_rpy") or p["rpy"]
        row_v = [
            r.get("sample_id", idx_s), r["segment_id"], r["timestamp_s"], r["frame_id"], r["pts"], r["time_base"],
            r["left_frame_id"], r["right_frame_id"], r["sample_kind"], r.get("target_point", result.get("target_point", "NOMINAL_TIP")),
            r.get("source_point_status", ""), r.get("point_quality_flag", ""),
            *p["target_xyz"], *p["xyz"], *p["tip"], *p["rpy"], *p["quat"],
            *r["velocity"], r.get("speed_mm_s", float(np.linalg.norm(r["velocity"]))),
            *r["acceleration"], r.get("accel_mm_s2", float(np.linalg.norm(r["acceleration"]))),
            *r["jerk"], r.get("jerk_mm_s3", float(np.linalg.norm(r["jerk"]))),
            float(av[0]), float(av[1]), float(av[2]), r.get("ang_vel_deg_s", 0.0),
            float(aa[0]), float(aa[1]), float(aa[2]), r.get("ang_acc_deg_s2", 0.0),
            r.get("reference_frame", "B0"),
            float(r.get("e_rigid_mm", p.get("e_rigid_mm", 0.0))),
            bool(r.get("gimbal_lock_flag", False)),
            float(r.get("unwrap_Roll_deg", urpy[0])),
            float(r.get("unwrap_Pitch_deg", urpy[1])),
            float(r.get("unwrap_Yaw_deg", urpy[2])),
            r.get("orientation_method", result.get("orientation_method", "")),
            r.get("orientation_causality", "OFFLINE_USES_FUTURE_FRAMES"),
        ]
        matrix.append([v.item() if isinstance(v, np.generic) else v for v in row_v])

    master_head = [
        "frame_id", "pts", "time_base", "timestamp_s", "segment_id", "curve_available",
        "reason", "method", "source_point_status", "point_quality_flag",
        "src_X_mm", "src_Y_mm", "src_Z_mm",
        "dev_x_mm", "dev_y_mm", "dev_z_mm", "dev_norm_mm", "rot_dev_deg",
    ]
    master = []
    for r in result["original"]:
        st = r.get("source_target_xyz") or (None, None, None)
        dv = r.get("dev_xyz_mm") or (None, None, None)
        master.append([
            r["frame_id"], r["pts"], r["time_base"], r["timestamp_s"], r["segment_id"],
            r["pose"] is not None, r["reason"], r.get("method", ""),
            r.get("source_point_status", ""), r.get("point_quality_flag", ""),
            st[0], st[1], st[2], dv[0], dv[1], dv[2], r.get("dev_norm_mm"), r.get("rot_dev_deg"),
        ])

    seg_head = [
        "segment_id", "first_frame", "last_frame", "count", "fitted",
        "spline_mode", "fit_mode", "fit_mode_canonical", "target_point", "degree", "n_controls", "method",
        "orientation_method", "orientation_causality",
        "continuity_achieved", "c0_pos_gap_mm", "c1_vel_gap_mm_s", "c2_acc_gap_mm_s2",
        "max_source_deviation_mm", "max_chord_deviation_mm", "max_rot_deviation_deg",
        "max_rot_chord_dev_deg", "rot_bound_satisfied",
        "oscillation_warning", "bound_satisfied", "acceptance_status",
        "max_speed_mm_s", "max_acc_mm_s2",
        "baseline_jerk_rms_mm_s3", "fitted_jerk_rms_mm_s3", "max_jerk_step_mm_s3",
        "max_rigid_body_err_mm", "gimbal_lock_count", "cubic_vs_quintic",
    ]
    seg_rows = []
    for s in result["segments"]:
        seg_rows.append([
            s.get("segment_id"), s.get("first_frame"), s.get("last_frame"), s.get("count"), bool(s.get("fitted")),
            s.get("spline_mode", ""), s.get("fit_mode", ""), s.get("fit_mode_canonical", ""), s.get("target_point", ""),
            s.get("degree"), s.get("n_controls"), s.get("method", ""),
            s.get("orientation_method", ""), s.get("orientation_causality", "OFFLINE_USES_FUTURE_FRAMES"),
            s.get("continuity_achieved", ""), s.get("c0_pos_gap_mm"), s.get("c1_vel_gap_mm_s"), s.get("c2_acc_gap_mm_s2"),
            s.get("max_source_deviation_mm"), s.get("max_chord_deviation_mm"), s.get("max_rot_deviation_deg"),
            s.get("max_rot_chord_dev_deg"), s.get("rot_bound_satisfied"),
            s.get("oscillation_warning"), s.get("bound_satisfied"), s.get("acceptance_status", ""),
            s.get("max_speed_mm_s"), s.get("max_acc_mm_s2"),
            s.get("baseline_jerk_rms_mm_s3"), s.get("fitted_jerk_rms_mm_s3"), s.get("max_jerk_step_mm_s3"),
            s.get("max_rigid_body_err_mm", 0.0), s.get("gimbal_lock_count", 0),
            json.dumps(s.get("comparison", {}), ensure_ascii=False) if s.get("comparison") else "",
        ])

    metadata = {
        "trajectory_kind": result["trajectory_kind"],
        "fit_mode_canonical": result.get("fit_mode_canonical", FIT_MODE_CANONICAL.get(result["settings"].get("fit_mode", ""), "")),
        "acceptance_status": result.get("acceptance_status", "REVIEW"),
        "source": str(source),
        "source_sha256": sha,
        "algorithm_version": ALGORITHM_VERSION,
        "algorithm_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "reference_frame": "B0",
        "max_rigid_body_err_mm": max((float(s.get("max_rigid_body_err_mm", 0.0)) for s in result["segments"] if s.get("fitted")), default=0.0),
        "target_point": result.get("target_point", "NOMINAL_TIP"),
        "orientation_method": result["orientation_method"],
        "orientation_causality": result.get("orientation_causality", "OFFLINE_USES_FUTURE_FRAMES"),
        "settings": result["settings"],
        "segments": result["segments"],
        "derivatives_point": f"{result.get('target_point', 'NOMINAL_TIP')}_B0",
        "calibration_status": "PROVISIONAL_CALIBRATION",
        "robot_input_status": (
            "READY_FOR_EXPLICIT_RIGID_FLANGE_MAPPING"
            if result.get("target_point") in ("NOMINAL_TIP", "MARKER_BASE")
            else "BLOCKED_CONTACT_TO_BODY_INVERSE_MODEL_UNVERIFIED"
        ),
        "preserves_measured_source": True,
        "fills_tracking_gaps": False,
    }
    sheets = [
        ("CURVE_SAMPLES", headers, matrix),
        ("SOURCE_TIMELINE", master_head, master),
        ("SEGMENT_METRICS", seg_head, seg_rows),
        ("METADATA", ["key", "value"], [[k, json.dumps(v, ensure_ascii=False) if isinstance(v, (dict, list)) else v] for k, v in metadata.items()]),
    ]
    mid_refs = result.get("spline_mid_refs") or []
    if mid_refs:
        mid_head = [
            "segment_id", "left_sample_id", "right_sample_id", "s_frac", "timestamp_s",
            "Marker_X_mm", "Marker_Y_mm", "Marker_Z_mm",
            "Tip_X_mm", "Tip_Y_mm", "Tip_Z_mm",
            "qx", "qy", "qz", "qw",
        ]
        sheets.append(("SPLINE_MID_REF", mid_head, mid_refs))
    _write_workbook(out / "curve_trajectory.xlsx", sheets, chart_sheet_idx=None, chart_row_count=0)
    with (out / "curve_samples.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(headers)
        writer.writerows(matrix)
    (out / "manifest.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
    assert hashlib.sha256(source.read_bytes()).hexdigest() == sha
    return out


def read_curve(path: Path | str, data: Any) -> Dict[str, Any]:
    """Reopen the typed curve Excel strictly validating source hash, timeline, SO(3), and offset parity."""
    from openpyxl import load_workbook
    book = load_workbook(Path(path), read_only=True, data_only=True)
    try:
        if not {"CURVE_SAMPLES", "SOURCE_TIMELINE", "METADATA"}.issubset(book.sheetnames):
            raise ValueError("Không phải file đường cong dẫn xuất của tool.")
        def records(name: str) -> List[Dict[str, Any]]:
            rows = iter(book[name].values)
            hdr = next(rows)
            return [dict(zip(hdr, row)) for row in rows]
        metadata = {r["key"]: r["value"] for r in records("METADATA")}
        tkind = str(metadata.get("trajectory_kind", ""))
        if not tkind.startswith("DERIVED_"):
            raise ValueError("Sai loại quỹ đạo (không phải đường cong dẫn xuất).")
        if metadata.get("source_sha256") != hashlib.sha256(data.path.read_bytes()).hexdigest():
            raise ValueError("File đường cong không thuộc mẫu/Excel đo đang mở.")
        master, dense = records("SOURCE_TIMELINE"), records("CURVE_SAMPLES")
    finally:
        book.close()

    source = data.rows("accepted")
    if len(master) != len(source):
        raise ValueError("Số frame gốc không khớp.")

    target_point = str(metadata.get("target_point", "NOMINAL_TIP"))
    original: List[Dict[str, Any]] = []
    by_id: Dict[int, Tuple[Dict[str, Any], Dict[str, Any]]] = {}
    for raw, ref in zip(master, source):
        if (
            int(raw["frame_id"]) != ref["frame_id"]
            or str(raw["pts"]) != str(ref["pts"])
            or raw["time_base"] != ref["time_base"]
            or abs(float(raw["timestamp_s"]) - ref["timestamp_s"]) > 1e-9
        ):
            raise ValueError("Timeline gốc không khớp.")
        item = {
            "frame_id": ref["frame_id"],
            "pts": ref["pts"],
            "time_base": ref["time_base"],
            "timestamp_s": ref["timestamp_s"],
            "segment_id": raw["segment_id"],
            "pose": None,
            "reason": raw.get("reason") or "",
            "method": raw.get("method") or "",
            "dev_norm_mm": float(raw["dev_norm_mm"]) if raw.get("dev_norm_mm") is not None else None,
            "rot_dev_deg": float(raw["rot_dev_deg"]) if raw.get("rot_dev_deg") is not None else None,
        }
        original.append(item)
        by_id[ref["frame_id"]] = (ref, item)

    samples: List[Dict[str, Any]] = []
    previous_time = -math.inf
    for raw in dense:
        ts = float(raw["timestamp_s"])
        if not math.isfinite(ts) or ts <= previous_time:
            raise ValueError("Thời gian đường cong không tăng nghiêm ngặt.")
        previous_time = ts
        left, right = int(raw["left_frame_id"]), int(raw["right_frame_id"])
        if left not in by_id or right not in by_id or right != left + 1:
            raise ValueError("Không được nối qua khoảng mất Frame ID.")
        lref, rref = by_id[left][0], by_id[right][0]
        if not lref["b0"]["valid"] or not rref["b0"]["valid"] or not (lref["timestamp_s"] - 1e-9 <= ts <= rref["timestamp_s"] + 1e-9):
            raise ValueError("Mẫu nội suy vượt khoảng quan sát được chấp nhận.")

        xyz = np.array([raw[f"Marker_{axis}_mm"] for axis in "XYZ"], float)
        tip = np.array([raw[f"Tip_{axis}_mm"] for axis in "XYZ"], float)
        if "Target_X_mm" in raw and raw["Target_X_mm"] is not None:
            tgt = np.array([raw[f"Target_{axis}_mm"] for axis in "XYZ"], float)
        else:
            tgt = xyz if target_point == "MARKER_BASE" else tip
        quat = np.array([raw[k] for k in ("qx", "qy", "qz", "qw")], float)
        rpy = np.array([raw[k] for k in ("Roll_deg", "Pitch_deg", "Yaw_deg")], float)
        if not all(np.isfinite(a).all() for a in (xyz, tip, tgt, quat, rpy)) or abs(np.linalg.norm(quat) - 1.0) > 1e-6:
            raise ValueError("Pose đường cong không hợp lệ.")
        rotation = Rotation.from_quat(quat)
        if (rotation.inv() * Rotation.from_euler("xyz", rpy, degrees=True)).magnitude() > 1e-5:
            raise ValueError("Quaternion và RPY không khớp.")
        R = rotation.as_matrix()
        if not np.allclose(xyz + R @ TIP_LOCAL_MM, tip, atol=1e-5):
            raise ValueError("Offset đầu bút không khớp.")
        pose = {
            "valid": True,
            "target_xyz": tuple(tgt),
            "xyz": tuple(xyz),
            "tip": tuple(tip),
            "quat": tuple(quat),
            "rpy": tuple(rpy),
            "R": R,
            "tcp": tuple(xyz + R @ TCP_LOCAL_MM),
        }
        frame_id = int(raw["frame_id"]) if raw["frame_id"] is not None else None
        if frame_id is not None:
            if frame_id not in by_id or abs(by_id[frame_id][0]["timestamp_s"] - ts) > 1e-9 or str(raw["pts"]) != str(by_id[frame_id][0]["pts"]):
                raise ValueError("Frame ID/PTS tại mẫu gốc không khớp.")
            by_id[frame_id][1]["pose"] = pose
        elif raw["pts"] is not None or raw["sample_kind"] != "INTERPOLATED_NOT_MEASURED":
            raise ValueError("Mẫu nội suy phải được ghi nhãn và không có PTS đo giả.")

        # Read both v2 (vx_mm_s) and v1 (Tip_vx_mm_s) column names seamlessly
        v_pfx = "vx_mm_s" if "vx_mm_s" in raw else "Tip_vx_mm_s"
        vel = np.array([raw[(f"v{ax}_mm_s" if v_pfx == "vx_mm_s" else f"Tip_v{ax}_mm_s")] for ax in "xyz"], float)
        acc = np.array([raw[(f"a{ax}_mm_s2" if v_pfx == "vx_mm_s" else f"Tip_a{ax}_mm_s2")] for ax in "xyz"], float)
        jrk = np.array([raw[(f"j{ax}_mm_s3" if v_pfx == "vx_mm_s" else f"Tip_j{ax}_mm_s3")] for ax in "xyz"], float)
        if not (np.isfinite(vel).all() and np.isfinite(acc).all() and np.isfinite(jrk).all()):
            raise ValueError("Đạo hàm không hữu hạn.")

        record = dict(
            raw,
            pose=pose,
            frame_id=frame_id,
            timestamp_s=ts,
            velocity=vel,
            acceleration=acc,
            jerk=jrk,
            speed_mm_s=float(np.linalg.norm(vel)),
            accel_mm_s2=float(np.linalg.norm(acc)),
            jerk_mm_s3=float(np.linalg.norm(jrk)),
        )
        samples.append(record)

    return {
        "source": data.path,
        "original": original,
        "samples": samples,
        "settings": json.loads(metadata["settings"]),
        "segments": json.loads(metadata["segments"]),
        "trajectory_kind": tkind,
        "target_point": target_point,
        "orientation_method": metadata["orientation_method"],
    }
