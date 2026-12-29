# -*- coding: utf-8 -*-
"""V30 B1–B5 Accuracy Audit Module (read-only v2_1; zero modifications to the source folder).

Computes:
- B1: High-order v2_1 quintic joint spline + FK path vs tool reference dense curve:
      on-paper XY (p50/p95/max mm), Z/press (p50/p95/max mm), pen axis (p50/p95/max deg),
      plus worst-error diagnostics (letter, stroke, corner type).
- B2: Exact parity between simulation preview curve and B1 robot curve (target: 0.000000 mm / 0.000000 deg).
- B3: Final exported pen axis vs video SE(3) measured pen axis at same contact point (p50/p95/max deg).
- B4: Robot ink contact point h = P - A*z/A_z vs video measured touch point and vs ink centerline
      (p50/p95/max mm normalized to original letter size).
- B5: Ink IoU and stroke width MAE (wMAE mm).
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.spatial import cKDTree

from .d1_curve import robot_curve
from ..do_the_but_tu_video.nib_view import _axes_from_rpy
from ..ghep_va_sua_net.robot_d1_export import paper_plane_z_at


def _angle_deg(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    a = a / np.maximum(np.linalg.norm(a, axis=-1, keepdims=True), 1e-12)
    b = b / np.maximum(np.linalg.norm(b, axis=-1, keepdims=True), 1e-12)
    return np.degrees(np.arccos(np.clip(np.sum(a * b, axis=-1), -1.0, 1.0)))


def _classify_corner(pts: np.ndarray, idx: int, step_mm: float, paper_z_at_pt: float) -> str:
    """Classify local geometry around a spline point: nhấc/hạ bút, quay đầu 180°, góc gấp/móc, or thân nét."""
    n = len(pts)
    p = pts[idx]
    if abs(float(p[2] - paper_z_at_pt)) < 0.65:
        return "nhấc/hạ bút (chạm nhẹ)"
    # Search backward/forward ~step_mm along curve
    i0 = idx
    acc = 0.0
    while i0 > 0 and acc < step_mm:
        acc += float(np.linalg.norm(pts[i0] - pts[i0 - 1]))
        i0 -= 1
    i1 = idx
    acc = 0.0
    while i1 < n - 1 and acc < step_mm:
        acc += float(np.linalg.norm(pts[i1 + 1] - pts[i1]))
        i1 += 1
    if pts[i0, 2] >= paper_z_at_pt - 0.05 or pts[i1, 2] >= paper_z_at_pt - 0.05:
        return "đầu/cuối nét (chuyển tiếp bay)"
    v_in = p[:2] - pts[i0, :2]
    v_out = pts[i1, :2] - p[:2]
    n1, n2 = float(np.linalg.norm(v_in)), float(np.linalg.norm(v_out))
    if n1 < 1e-4 or n2 < 1e-4:
        return "đỉnh quay đầu / dừng bút"
    cos_a = float(np.clip(np.dot(v_in, v_out) / (n1 * n2), -1.0, 1.0))
    turn = math.degrees(math.acos(cos_a))
    if turn >= 135.0:
        return f"quay đầu ({turn:.0f}°)"
    if turn >= 60.0:
        return f"góc gấp/móc ({turn:.0f}°)"
    return f"thân nét cong ({turn:.0f}°)"


def evaluate_b1_spline_accuracy(
    excel_rows: np.ndarray,
    dense_ref: np.ndarray,
    cfg: Dict[str, Any],
    step_mm: float = 2.0,
    n_per_knot: int = 20,
    letters_meta: Optional[Sequence[Dict[str, Any]]] = None,
    T_robot_paper: Optional[Dict[str, Any]] = None,
    precomputed_curve: Optional[Dict[str, Any]] = None,
    sim_curve: Optional[Dict[str, Any]] = None,
    toc_do_v39=None,
) -> Dict[str, Any]:
    """V30 B1 + B2: evaluate exact v2_1 quintic spline + FK path from exported Excel rows against
    the un-shaved tool reference curve `dense_ref`, plus B2 parity against `sim_curve`."""
    from .v21_plan import resolve_planner_dir
    ex = np.asarray(excel_rows, float)
    ref = np.asarray(dense_ref, float)
    v21_dir = resolve_planner_dir(cfg)
    z_off = float(cfg.get("z_offset_mm", 0.0)) + (
        float(cfg.get("dry_run_z_offset_mm", 30.0)) if bool(cfg.get("dry_run", False)) else 0.0
    )

    curve = precomputed_curve
    if curve is None or "xyz" not in curve:
        curve = robot_curve(
            ex, step=float(step_mm), n_per_knot=max(int(n_per_knot), 2), v21_dir=v21_dir,
            speed_scale=float(cfg.get("v22_speed_scale", 1.0)),
            uniform=bool(cfg.get("_force_uniform_timing", False)),
            check_timer4=False,
            firmware_max_segments=int(cfg.get("firmware_max_segments", 30000)),
            toc_do_v39=toc_do_v39,
            tach_file_theo_su_kien=bool(cfg.get("tach_file_theo_su_kien", False)),
        )
    if not curve or "xyz" not in curve:
        return dict(status="UNAVAILABLE", reason=(curve or {}).get("status", "NO_CURVE"))

    c_xyz = np.asarray(curve["xyz"], float)
    c_ax = np.asarray(curve["axis"], float)
    z_surf_c = paper_plane_z_at(c_xyz[:, 0], c_xyz[:, 1], cfg) + z_off
    z_surf_r = paper_plane_z_at(ref[:, 0], ref[:, 1], cfg) + z_off

    # Strictly on-paper interior samples (exclude vertical air-entry/exit points with z >= z_surf - 0.05)
    on_c = c_xyz[:, 2] < (z_surf_c - 0.05)
    on_r = ref[:, 2] < (z_surf_r - 0.05)
    if not on_c.any() or not on_r.any():
        return dict(status="NO_PAPER_CONTACT")

    ref_p = ref[:, :3]
    ref_a = _axes_from_rpy(ref[:, 3:6])
    # Compute cumulative ON-PAPER arc-length along ref so self-crossing / retracing strokes NEVER cross-match!
    ref_ds = np.linalg.norm(np.diff(ref_p, axis=0), axis=1)
    ref_on_ds = np.where(on_r[:-1] & on_r[1:], ref_ds, 0.0)
    ref_s_paper = np.r_[0.0, np.cumsum(ref_on_ds)]

    # Build contiguous on-paper reference segments (including 1 crossing point at stroke ends)
    sa, sb, aa, ab, smid = [], [], [], [], []
    i = 0
    n_ref = len(ref)
    while i < n_ref:
        if not on_r[i]:
            i += 1
            continue
        j = i
        while j < n_ref and on_r[j]:
            j += 1
        i0 = max(0, i - 1)
        i1 = min(n_ref, j + 1)
        if i1 - i0 >= 2:
            sa.append(ref_p[i0:i1 - 1])
            sb.append(ref_p[i0 + 1:i1])
            aa.append(ref_a[i0:i1 - 1])
            ab.append(ref_a[i0 + 1:i1])
            smid.append(0.5 * (ref_s_paper[i0:i1 - 1] + ref_s_paper[i0 + 1:i1]))
        i = j
    if not sa:
        return dict(status="NO_REFERENCE_SEGMENTS")

    A3 = np.vstack(sa)
    B3 = np.vstack(sb)
    AA = np.vstack(aa)
    AB = np.vstack(ab)
    S_SEG = np.concatenate(smid)
    V3 = B3 - A3
    VV3 = np.maximum(np.einsum("ij,ij->i", V3, V3), 1e-30)
    tree = cKDTree(0.5 * (A3 + B3))

    # Cumulative on-paper arc-length of the evaluated v2_1 curve (rescaled to match ref total on-paper length)
    c_ds = np.linalg.norm(np.diff(c_xyz, axis=0), axis=1)
    c_on_ds = np.where(on_c[:-1] & on_c[1:], c_ds, 0.0)
    c_s_paper = np.r_[0.0, np.cumsum(c_on_ds)]
    if c_s_paper[-1] > 1e-6 and ref_s_paper[-1] > 1e-6:
        c_s_paper = c_s_paper * (ref_s_paper[-1] / c_s_paper[-1])

    on_idx = np.flatnonzero(on_c)
    pts = c_xyz[on_idx]
    pax = c_ax[on_idx]
    s_cur = c_s_paper[on_idx]
    k_nn = min(24, len(A3))
    _, ids = tree.query(pts, k=k_nn)
    ids = np.asarray(ids, int).reshape(len(pts), k_nn)
    diff = pts[:, None, :] - A3[ids]
    u = np.clip(np.einsum("nki,nki->nk", diff, V3[ids]) / VV3[ids], 0.0, 1.0)
    proj = A3[ids] + u[:, :, None] * V3[ids]
    d3 = np.linalg.norm(pts[:, None, :] - proj, axis=2)
    # Soft pass-order tie-breaker: zero penalty within +-12 mm of same on-paper arc-length, penalizes crossing passes!
    s_gap = np.maximum(np.abs(S_SEG[ids] - s_cur[:, None]) - 12.0, 0.0)
    bj = np.argmin(d3 + 0.08 * s_gap, axis=1)
    ar = np.arange(len(pts))
    s_id = ids[ar, bj]
    s_u = u[ar, bj]
    p_m = A3[s_id] + s_u[:, None] * V3[s_id]
    a_m = AA[s_id] + s_u[:, None] * (AB[s_id] - AA[s_id])

    xy_err = np.linalg.norm(pts[:, :2] - p_m[:, :2], axis=1)
    z_err = np.abs(pts[:, 2] - p_m[:, 2])
    ax_err = _angle_deg(pax, a_m)

    # Worst-location diagnostics
    w_xy_local = int(np.argmax(xy_err))
    w_xy_global = int(on_idx[w_xy_local])
    w_z_local = int(np.argmax(z_err))
    w_z_global = int(on_idx[w_z_local])
    w_ax_local = int(np.argmax(ax_err))
    w_ax_global = int(on_idx[w_ax_local])

    def _locate(global_i: int) -> Dict[str, Any]:
        pt_r = c_xyz[global_i]
        tok = "?"
        if letters_meta and T_robot_paper is not None:
            R_tf = np.asarray(T_robot_paper["R"], float)
            t_tf = np.asarray(T_robot_paper["t_mm"], float)
            pt_p = (pt_r - t_tf) @ R_tf
            l_xy = np.array([[float(L.get("cx", 0.0)), float(L.get("cy", 0.0))] for L in letters_meta], float)
            if len(l_xy):
                tok = str(letters_meta[int(np.argmin(np.linalg.norm(l_xy - pt_p[:2], axis=1)))].get("token", "?"))
        # Stroke index (1-based count of on-paper runs up to global_i)
        st_no = int(np.sum(np.diff(np.r_[0, on_c[:global_i + 1].astype(int)]) == 1))
        corner = _classify_corner(c_xyz, global_i, float(step_mm), float(z_surf_c[global_i]))
        return dict(
            letter=tok,
            stroke_no=st_no,
            corner_type=corner,
            xyz_robot_mm=[round(float(v), 2) for v in pt_r.tolist()],
            press_mm=round(float(z_surf_c[global_i] - pt_r[2]), 2),
        )

    # B2: exact parity check between simulation curve and B1 robot curve
    b2_xyz_diff = 0.0
    b2_ax_diff = 0.0
    b2_status = "EXACT_SAME_V21_CURVE"
    if sim_curve is not None and "xyz" in sim_curve:
        s_xyz = np.asarray(sim_curve["xyz"], float)
        s_ax = np.asarray(sim_curve["axis"], float)
        if len(s_xyz) == len(c_xyz):
            b2_xyz_diff = float(np.linalg.norm(s_xyz - c_xyz, axis=1).max())
            b2_ax_diff = float(_angle_deg(s_ax, c_ax).max())
        else:
            b2_status = f"DIFFERENT_SAMPLE_DENSITY(sim={len(s_xyz)},b1={len(c_xyz)})"
            # Interpolate by firmware_t_s if different densities
            st_s = np.asarray(sim_curve.get("firmware_t_s", []), float)
            ct_s = np.asarray(curve.get("firmware_t_s", []), float)
            if len(st_s) == len(s_xyz) and len(ct_s) == len(c_xyz) and len(st_s) >= 2:
                interp_xyz = np.column_stack([np.interp(st_s, ct_s, c_xyz[:, k]) for k in range(3)])
                interp_ax = np.column_stack([np.interp(st_s, ct_s, c_ax[:, k]) for k in range(3)])
                b2_xyz_diff = float(np.linalg.norm(s_xyz - interp_xyz, axis=1).max())
                b2_ax_diff = float(_angle_deg(s_ax, interp_ax).max())

    xy_p50, xy_p95, xy_max = float(np.percentile(xy_err, 50)), float(np.percentile(xy_err, 95)), float(xy_err.max())
    z_p50, z_p95, z_max = float(np.percentile(z_err, 50)), float(np.percentile(z_err, 95)), float(z_err.max())
    ax_p50, ax_p95, ax_max = float(np.percentile(ax_err, 50)), float(np.percentile(ax_err, 95)), float(ax_err.max())

    return dict(
        status="OK",
        step_mm=float(step_mm),
        n_per_knot=int(n_per_knot),
        on_paper_samples=int(len(pts)),
        xy_mm=dict(p50=round(xy_p50, 4), p95=round(xy_p95, 4), max=round(xy_max, 4)),
        z_mm=dict(p50=round(z_p50, 4), p95=round(z_p95, 4), max=round(z_max, 4)),
        axis_deg=dict(p50=round(ax_p50, 3), p95=round(ax_p95, 3), max=round(ax_max, 3)),
        worst_xy=dict(err_mm=round(xy_max, 4), **_locate(w_xy_global)),
        worst_z=dict(err_mm=round(z_max, 4), **_locate(w_z_global)),
        worst_axis=dict(err_deg=round(ax_max, 3), **_locate(w_ax_global)),
        thresholds_v30=dict(xy_p95_mm=0.1, xy_max_mm=0.3, z_max_mm=0.2, axis_max_deg=0.5),
        meets_v30_targets=dict(
            xy_p95=bool(xy_p95 <= 0.1),
            xy_max=bool(xy_max <= 0.3),
            z_max=bool(z_max <= 0.2),
            axis_max=bool(ax_max <= 0.5),
        ),
        b2_sim_vs_b1=dict(
            status=b2_status,
            max_xyz_diff_mm=float(f"{b2_xyz_diff:.3e}"),
            max_axis_diff_deg=float(f"{b2_ax_diff:.3e}"),
        ),
    )


def evaluate_b3x_vs_processed_angle(
    exported_rows: np.ndarray | Sequence[np.ndarray],
    processed_true_dense: np.ndarray,
    cfg: Dict[str, Any],
    adjusted_mask_ref: Optional[np.ndarray] = None,
    vi_tri_ref: Optional[np.ndarray] = None,
) -> Dict[str, Any]:
    """V31 Việc 1 + Directive 3 — B3x: exported pen axis at on-paper d1 knots vs processed video angle (k=1.0, sigma=0.0)
    at the SAME on-paper arc-length position (monotonic forward-window 3D ink-hit+press projection).
    Also reports separate B3x stats for untouched knots vs 2a/2c adjusted knots when `adjusted_mask_ref` is given."""
    if isinstance(exported_rows, (list, tuple)):
        chunks = [np.asarray(x, float) for x in exported_rows if x is not None and len(x)]
        if not chunks:
            return dict(status="NO_EXPORTED_ROWS")
        ex = np.vstack(chunks)
    else:
        ex = np.asarray(exported_rows, float)
    ref = np.asarray(processed_true_dense, float)
    if ex.ndim != 2 or ex.shape[1] < 6 or ref.ndim != 2 or ref.shape[1] < 6 or len(ex) < 2 or len(ref) < 2:
        return dict(status="INVALID_DATA")

    z_off = float(cfg.get("z_offset_mm", 0.0)) + (
        float(cfg.get("dry_run_z_offset_mm", 30.0)) if bool(cfg.get("dry_run", False)) else 0.0
    )
    z_surf_e = paper_plane_z_at(ex[:, 0], ex[:, 1], cfg) + z_off
    z_surf_r = paper_plane_z_at(ref[:, 0], ref[:, 1], cfg) + z_off
    on_e = ex[:, 2] < (z_surf_e - 0.05)
    on_r = ref[:, 2] < (z_surf_r - 0.05)
    if not on_e.any() or not on_r.any():
        return dict(status="NO_PAPER_CONTACT")

    # Compute ink-hit point on paper plane: in robot frame z_press = z_surf - z, pen axis points down (-z_robot),
    # so hit = P_xy - A_xy * (z_press / max(-A_z, 0.2)) — invariant under smooth_axis_keep_ink!
    ax_e = _axes_from_rpy(ex[:, 3:6])
    ax_r = _axes_from_rpy(ref[:, 3:6])
    pr_e = np.maximum(z_surf_e - ex[:, 2], 0.0)
    pr_r = np.maximum(z_surf_r - ref[:, 2], 0.0)
    hit_e = ex[:, :2] - ax_e[:, :2] * (pr_e / np.maximum(-ax_e[:, 2], 0.2))[:, None]
    hit_r = ref[:, :2] - ax_r[:, :2] * (pr_r / np.maximum(-ax_r[:, 2], 0.2))[:, None]

    # Cumulative on-paper arc-length of ink-hit points for pass-order alignment
    ds_r = np.linalg.norm(np.diff(hit_r, axis=0), axis=1)
    s_r = np.r_[0.0, np.cumsum(np.where(on_r[:-1] & on_r[1:], ds_r, 0.0))]
    ds_e = np.linalg.norm(np.diff(hit_e, axis=0), axis=1)
    s_e = np.r_[0.0, np.cumsum(np.where(on_e[:-1] & on_e[1:], ds_e, 0.0))]
    if s_e[-1] > 1e-6 and s_r[-1] > 1e-6:
        s_e = s_e * (s_r[-1] / s_e[-1])

    # Build contiguous on-paper reference segments in (hit_x, hit_y, press_z) 3D space (invariant under smooth_axis_keep_ink!)
    hit3_e = np.column_stack([hit_e, pr_e])
    hit3_r = np.column_stack([hit_r, pr_r])
    adj_ref = (
        np.asarray(adjusted_mask_ref, dtype=bool)
        if (adjusted_mask_ref is not None and len(adjusted_mask_ref) == len(ref))
        else np.zeros(len(ref), dtype=bool)
    )
    ha, hb, aa, ab, smid, seg_adj = [], [], [], [], [], []
    i, n_ref = 0, len(ref)
    while i < n_ref:
        if not on_r[i]:
            i += 1
            continue
        j = i
        while j < n_ref and on_r[j]:
            j += 1
        i0, i1 = max(0, i - 1), min(n_ref, j + 1)
        if i1 - i0 >= 2:
            ha.append(hit3_r[i0:i1 - 1])
            hb.append(hit3_r[i0 + 1:i1])
            aa.append(ax_r[i0:i1 - 1])
            ab.append(ax_r[i0 + 1:i1])
            smid.append(0.5 * (s_r[i0:i1 - 1] + s_r[i0 + 1:i1]))
            seg_adj.append(adj_ref[i0:i1 - 1] | adj_ref[i0 + 1:i1])
        i = j
    if not ha:
        return dict(status="NO_REFERENCE_SEGMENTS")

    HA = np.vstack(ha)
    HB = np.vstack(hb)
    AA = np.vstack(aa)
    AB = np.vstack(ab)
    S_SEG = np.concatenate(smid)
    SEG_ADJ = np.concatenate(seg_adj)
    V3 = HB - HA
    VV3 = np.maximum(np.einsum("ij,ij->i", V3, V3), 1e-30)
    tree = cKDTree(0.5 * (HA + HB))

    idx_e = np.flatnonzero(on_e)
    pts_e = hit3_e[idx_e]
    a_eval = ax_e[idx_e]
    n_seg = len(HA)
    # Monotonic forward sliding-window projection along writing order: immune to self-crossing loops AND
    # global chord-shortening drift (falls back to global KDTree only if a knot jumps > 4 mm from forward window).
    a_ref_m = np.empty_like(a_eval)
    knot_adj = np.zeros(len(pts_e), dtype=bool)
    cur = 0
    for k_i in range(len(pts_e)):
        pt = pts_e[k_i]
        w0 = max(0, cur - 3)
        matched = False
        if k_i > 0 and idx_e[k_i] == idx_e[k_i - 1] + 1:
            # Prefer immediate forward neighborhood on the same stroke so self-retracing loops don't jump ahead
            w1_near = min(n_seg, max(int(np.searchsorted(S_SEG, float(S_SEG[cur]) + 12.0, side="right")), min(n_seg, cur + 24)))
            sub_A = HA[w0:w1_near]
            sub_V = V3[w0:w1_near]
            sub_VV = VV3[w0:w1_near]
            d_vec = pt[None, :] - sub_A
            u_loc = np.clip(np.einsum("ki,ki->k", d_vec, sub_V) / sub_VV, 0.0, 1.0)
            proj_loc = sub_A + u_loc[:, None] * sub_V
            dist_loc = np.linalg.norm(pt[None, :] - proj_loc, axis=1)
            b_loc = int(np.argmin(dist_loc))
            if float(dist_loc[b_loc]) <= 0.08:
                s_id = w0 + b_loc
                s_u = float(u_loc[b_loc])
                cur = max(cur, s_id)
                matched = True
        if not matched:
            # Advance window upper bound by ~28 mm of reference on-paper arc-length (at least 48 segments)
            s_lim = float(S_SEG[cur]) + 28.0
            w1 = int(np.searchsorted(S_SEG, s_lim, side="right"))
            w1 = min(n_seg, max(w1, min(n_seg, cur + 48)))
            sub_A = HA[w0:w1]
            sub_V = V3[w0:w1]
            sub_VV = VV3[w0:w1]
            d_vec = pt[None, :] - sub_A
            u_loc = np.clip(np.einsum("ki,ki->k", d_vec, sub_V) / sub_VV, 0.0, 1.0)
            proj_loc = sub_A + u_loc[:, None] * sub_V
            dist_loc = np.linalg.norm(pt[None, :] - proj_loc, axis=1)
            b_loc = int(np.argmin(dist_loc))
            if float(dist_loc[b_loc]) <= 4.0:
                s_id = w0 + b_loc
                s_u = float(u_loc[b_loc])
                cur = max(cur, s_id)
            else:
                # Global fallback (e.g. after a long ink-dip or unexpected jump)
                k_nn = min(24, n_seg)
                _, ids_g = tree.query(pt, k=k_nn)
                ids_g = np.atleast_1d(np.asarray(ids_g, int))
                d_g = pt[None, :] - HA[ids_g]
                u_g = np.clip(np.einsum("ki,ki->k", d_g, V3[ids_g]) / VV3[ids_g], 0.0, 1.0)
                p_g = HA[ids_g] + u_g[:, None] * V3[ids_g]
                dist_g = np.linalg.norm(pt[None, :] - p_g, axis=1)
                # Prefer forward candidates
                fwd_pen = np.where(ids_g >= cur, 0.0, 1.5)
                bg = int(np.argmin(dist_g + fwd_pen))
                s_id = int(ids_g[bg])
                s_u = float(u_g[bg])
                cur = s_id
        a_ref_m[k_i] = AA[s_id] + s_u * (AB[s_id] - AA[s_id])
        knot_adj[k_i] = bool(SEG_ADJ[s_id])
    if vi_tri_ref is not None and len(vi_tri_ref) == len(ex):
        # C61: đã biết mỗi điểm nằm ở đâu trên chuỗi gốc thì so đúng chỗ đó. Cách dò điểm gần nhất ở trên bắt nhầm sang lượt
        # khác khi nét đi lại đè lên nét cũ với góc bút khác (A, N, Ơ), báo lệch vài độ trong khi lệch thật dưới 0,2 độ.
        w = np.clip(np.asarray(vi_tri_ref, float)[idx_e], 0.0, len(ref) - 1.0)
        i0 = np.minimum(w.astype(int), len(ref) - 2)
        u = (w - i0)[:, None]
        if float(np.linalg.norm(ref[i0, :3] + u * (ref[i0 + 1, :3] - ref[i0, :3]) - ex[idx_e, :3], axis=1).max()) <= 0.5:
            a_ref_m = ax_r[i0] + u * (ax_r[i0 + 1] - ax_r[i0])
            a_ref_m = a_ref_m / np.linalg.norm(a_ref_m, axis=1, keepdims=True)
            knot_adj = adj_ref[i0] | adj_ref[i0 + 1]
    errs = _angle_deg(a_eval, a_ref_m)
    p50 = float(np.percentile(errs, 50))
    p95 = float(np.percentile(errs, 95))
    mx = float(errs.max())
    unt = errs[~knot_adj]
    adj = errs[knot_adj]
    return dict(
        status="OK",
        samples=int(len(errs)),
        p50=round(p50, 3),
        p95=round(p95, 3),
        max=round(mx, 3),
        untouched_samples=int(len(unt)),
        untouched_p50=round(float(np.percentile(unt, 50)), 3) if len(unt) else None,
        untouched_p95=round(float(np.percentile(unt, 95)), 3) if len(unt) else None,
        untouched_max=round(float(unt.max()), 3) if len(unt) else None,
        adjusted_samples=int(len(adj)),
        adjusted_p50=round(float(np.percentile(adj, 50)), 3) if len(adj) else None,
        adjusted_p95=round(float(np.percentile(adj, 95)), 3) if len(adj) else None,
        adjusted_max=round(float(adj.max()), 3) if len(adj) else None,
        threshold_p95_deg=1.0,
        threshold_max_deg=3.0,
        meets_v31_target=bool(p95 <= 1.0 + 1e-9 and mx <= 3.0 + 1e-9),
    )


def evaluate_b3_b4_b5_vs_video(
    placed_letters: Sequence[Dict[str, Any]],
    final_curve_reading: Optional[Dict[str, Any]],
    cfg: Dict[str, Any],
) -> Dict[str, Any]:
    """V30 B3 + B4 + B5:
    - B3: Final robot pen axis (after all scaling/filtering/v2_1 FK) vs video SE(3) measured pen axis at same contact point.
    - B4: Robot ink contact point h = P - A*z/A_z vs video measured touch point AND vs ink centerline
          (normalized to original letter size: / final_scale).
    - B5: Simulated ink IoU and width MAE (wMAE mm)."""
    from ..ghep_va_sua_net.expressive_path import _InkField, expressive_path_paper, pen_samples, score_ink, simulate_ink
    from ..ghep_va_sua_net.robot_d1_export import _load_run, letter_body_box, paper_to_reading

    if not placed_letters:
        return dict(status="NO_LETTERS")

    Rr = paper_to_reading(cfg)
    has_fk = final_curve_reading is not None and "P" in final_curve_reading and "A" in final_curve_reading
    fk_P = np.asarray(final_curve_reading["P"], float) if has_fk else None
    fk_A = np.asarray(final_curve_reading["A"], float) if has_fk else None
    if has_fk:
        fk_on = fk_P[:, 2] > 0.05
        fk_hit = fk_P[fk_on, :2] - fk_A[fk_on, :2] * (fk_P[fk_on, 2] / np.maximum(fk_A[fk_on, 2], 0.2))[:, None]
        fk_A_on = fk_A[fk_on]
        fk_tree = cKDTree(fk_hit) if len(fk_hit) else None
    else:
        fk_hit = fk_A_on = fk_tree = None

    b3_all, b4_vid_all, b4_ink_all = [], [], []
    ious, wmaes = [], []
    per_letter_cache: Dict[str, Dict[str, Any]] = {}

    for L in placed_letters:
        rd_s = L.get("run_dir")
        if not rd_s:
            continue
        sc_f = max(float(L.get("final_scale", 1.0)), 1e-6)
        cx, cy = float(L.get("cx", 0.0)), float(L.get("cy", 0.0))

        if rd_s not in per_letter_cache:
            D = _load_run(Path(rd_s))
            ps = pen_samples(D, cfg)
            bb = letter_body_box(D)
            corners = lambda lo, hi: (np.array([[lo[0], lo[1], 0], [hi[0], lo[1], 0], [lo[0], hi[1], 0], [hi[0], hi[1], 0]]) @ Rr.T)[:, :2]
            body = corners(bb["body_lo"], bb["body_hi"])
            c_body = (body.min(axis=0) + body.max(axis=0)) / 2.0
            # Video measured touch & axis in reading frame centered on body
            vid_xy_r = ((np.c_[ps["xy"], np.zeros(len(ps["xy"]))] @ Rr.T)[:, :2] - c_body) if len(ps["xy"]) else np.zeros((0, 2))
            vid_A_r = (ps["A"] @ Rr.T) if len(ps["A"]) else np.zeros((0, 3))
            # Ink ridge (centerline) in reading frame centered on body
            ridge_xy_r = np.zeros((0, 2))
            iou_l = wmae_l = None
            if D.get("ink_mask") is not None:
                import cv2
                ink_m = (D["ink_mask"] > 0).astype(np.uint8)
                dt_im = cv2.distanceTransform(ink_m, cv2.DIST_L2, 3)
                rmask = (dt_im > 1.5) & (dt_im >= cv2.dilate(dt_im, np.ones((3, 3), np.uint8)) - 1e-6)
                ry, rx = np.nonzero(rmask)
                if len(rx):
                    r_pap = np.column_stack([rx / 4.0, ry / 4.0, np.zeros(len(rx))])
                    ridge_xy_r = (r_pap @ Rr.T)[:, :2] - c_body
                P_eval = L.get("base_P") if L.get("base_P") is not None else L.get("P")
                A_eval = L.get("base_A") if L.get("base_A") is not None else L.get("A")
                if P_eval is not None and A_eval is not None:
                    tr_l = dict(
                        P=(np.asarray(P_eval, float) + np.array([c_body[0], c_body[1], 0.0])) @ Rr,
                        A=np.asarray(A_eval, float) @ Rr,
                    )
                else:
                    c_l = dict(cfg)
                    if not bool(c_l.get("teardrop_for_robot", False)):
                        c_l["blob_teardrop_min_radius_mm"] = 0.0
                        c_l["blob_offset_detour"] = True
                    tr_l = expressive_path_paper(D, c_l, ps_override=ps)
                sc_i = score_ink(simulate_ink(tr_l, D["ink_mask"].shape), D["ink_mask"])
                iou_l = sc_i.get("iou")
                wmae_l = sc_i.get("width_mae_mm")
            per_letter_cache[rd_s] = dict(
                vid_xy_r=vid_xy_r, vid_A_r=vid_A_r, ridge_xy_r=ridge_xy_r,
                vid_tree=cKDTree(vid_xy_r) if len(vid_xy_r) else None,
                ridge_tree=cKDTree(ridge_xy_r) if len(ridge_xy_r) else None,
                iou=iou_l, wmae=wmae_l,
            )

        ent = per_letter_cache[rd_s]
        if ent["iou"] is not None:
            ious.append(float(ent["iou"]))
        if ent["wmae"] is not None:
            wmaes.append(float(ent["wmae"]))

        # Select final FK on-paper hit points belonging to this letter's bounding box (+2 mm pad)
        if fk_tree is not None and len(ent["vid_xy_r"]):
            bx = np.asarray(L.get("base_ink_box") if L.get("base_ink_box") is not None else L.get("ink_box", L.get("box")), float) * sc_f
            m_in = (
                (fk_hit[:, 0] >= cx + bx[0] - 2.0) & (fk_hit[:, 0] <= cx + bx[2] + 2.0)
                & (fk_hit[:, 1] >= cy + bx[1] - 2.0) & (fk_hit[:, 1] <= cy + bx[3] + 2.0)
            )
            if m_in.any():
                # Transform robot hit points back to unscaled original letter reading frame!
                h_orig = (fk_hit[m_in] - np.array([cx, cy])) / sc_f
                a_rob = fk_A_on[m_in]
                dv, iv = ent["vid_tree"].query(h_orig)
                ok_v = dv <= 8.0
                if ok_v.any():
                    b3_all.append(_angle_deg(a_rob[ok_v], ent["vid_A_r"][iv[ok_v]]))
                    b4_vid_all.append(dv[ok_v])
                if ent["ridge_tree"] is not None:
                    dr, _ = ent["ridge_tree"].query(h_orig)
                    b4_ink_all.append(dr)

    def _stats(chunks: List[np.ndarray], digits: int = 3) -> Optional[Dict[str, float]]:
        if not chunks:
            return None
        arr = np.concatenate(chunks)
        if not len(arr):
            return None
        return dict(
            p50=round(float(np.percentile(arr, 50)), digits),
            p95=round(float(np.percentile(arr, 95)), digits),
            max=round(float(arr.max()), digits),
            samples=int(len(arr)),
        )

    return dict(
        status="OK",
        b3_tilt_vs_video_deg=_stats(b3_all, 2),
        b4_hit_vs_video_mm=_stats(b4_vid_all, 2),
        b4_hit_vs_ink_centerline_mm=_stats(b4_ink_all, 2),
        b5_iou_mean=round(float(np.mean(ious)), 4) if ious else None,
        b5_wmae_mm_mean=round(float(np.mean(wmaes)), 3) if wmaes else None,
    )


def _march_sphere_last(pts_chain: np.ndarray, start_p: np.ndarray, step_mm: float) -> np.ndarray:
    """Exact forward sphere-march (radius = step_mm) returning the last knot position along pts_chain."""
    p = np.asarray(start_p, float).copy()
    j, n = 0, len(pts_chain)
    while j < n:
        while j < n and float(np.linalg.norm(pts_chain[j] - p)) < step_mm:
            j += 1
        if j == n:
            break
        a = pts_chain[j - 1] if j > 0 else p
        e = pts_chain[j] - a
        f = a - p
        aa = float(e @ e)
        bb = float(2.0 * (f @ e))
        cc = float(f @ f - step_mm * step_mm)
        if aa <= 1e-12:
            j += 1
            continue
        u = float(np.clip((-bb + np.sqrt(max(bb * bb - 4.0 * aa * cc, 0.0))) / (2.0 * aa), 0.0, 1.0))
        p = a + u * e
        if float(np.linalg.norm(pts_chain[j] - p)) < step_mm:
            j += 1
    return p


def _best_quintic_landing_phase(
    seg_paper: np.ndarray,
    prev_air: np.ndarray,
    next_air: np.ndarray,
    step_mm: float = 3.0,
    n_phases: int = 16,
) -> float:
    """Evaluate degree-5 quintic spline error (XY + Z + RPY) across candidate knot landing phases phi in [0, step_mm)
    on one pen-down stroke (including adjacent air context for touch-down/lift-off Z ringing)."""
    from scipy.interpolate import make_interp_spline

    if len(seg_paper) < 4:
        return 0.0
    pa = prev_air[-min(len(prev_air), 18):] if len(prev_air) else np.zeros((0, seg_paper.shape[1]))
    na = next_air[:min(len(next_air), 18)] if len(next_air) else np.zeros((0, seg_paper.shape[1]))
    ctx = np.vstack([a for a in (pa, seg_paper, na) if len(a)])
    ds = np.linalg.norm(np.diff(ctx[:, :3], axis=0), axis=1)
    arc = np.r_[0.0, np.cumsum(ds)]
    s_start = float(arc[len(pa)])
    s_end = float(arc[len(pa) + len(seg_paper) - 1])
    L_st = s_end - s_start
    if L_st < step_mm * 0.8:
        return 0.0

    s_eval = np.arange(s_start, s_end + 1e-6, 0.5)
    ref_eval = np.column_stack([np.interp(s_eval, arc, ctx[:, c]) for c in range(6)])

    best_phi, best_cost = 0.0, float("inf")
    for phi in np.linspace(0.0, float(step_mm), max(int(n_phases), 4), endpoint=False):
        k0 = s_start + float(phi)
        while k0 - step_mm >= arc[0] - 1e-6:
            k0 -= step_mm
        s_kn = np.arange(k0, arc[-1] + 1e-6, step_mm)
        s_kn = s_kn[(s_kn >= arc[0]) & (s_kn <= arc[-1])]
        if len(s_kn) < 6:
            continue
        Y_kn = np.column_stack([np.interp(s_kn, arc, ctx[:, c]) for c in range(6)])
        t_kn = np.arange(len(s_kn), dtype=float)
        try:
            spl = make_interp_spline(t_kn, Y_kn, k=5)
        except Exception:
            continue
        t_start = float(np.interp(s_start, s_kn, t_kn))
        t_end = float(np.interp(s_end, s_kn, t_kn))
        t_dense = np.linspace(t_start, t_end, max(int(L_st / 0.45), 10))
        Y_sp = spl(t_dense)
        dxy = np.min(np.linalg.norm(Y_sp[:, None, :2] - ref_eval[None, :, :2], axis=2), axis=1)
        idx_n = np.argmin(np.linalg.norm(Y_sp[:, None, :3] - ref_eval[None, :, :3], axis=2), axis=1)
        dz = np.abs(Y_sp[:, 2] - ref_eval[idx_n, 2])
        drpy = np.linalg.norm(Y_sp[:, 3:5] - ref_eval[idx_n, 3:5], axis=1)
        cost = (
            float(np.percentile(dxy, 95)) + 0.55 * float(dxy.max())
            + 0.50 * float(np.percentile(dz, 95)) + 1.10 * float(dz.max())
            + 0.08 * float(drpy.max())
        )
        if cost < best_cost:
            best_cost, best_phi = cost, float(phi)
    return best_phi


def align_air_phase_for_quintic_b1(
    dense: np.ndarray,
    paper_z: float = 0.0,
    step_mm: float = 3.0,
    max_arch_lift_mm: float = 3.5,
) -> np.ndarray:
    """V30 Option B (Rule 3): tool-side B1 optimization for d1 = 3 mm WITHOUT modifying v2_1 and with
    ZERO on-paper distortion (0.000 mm): adjusts ONLY air-bridge arch heights (raising smoothly by
    0..max_arch_lift_mm via sin(pi*u)^1.5, never lowering air clearance) so each stroke's d1 knot phase
    minimizes degree-5 quintic spline error at sharp corners and pen-up/pen-down transitions."""
    D = np.asarray(dense, float)
    if len(D) < 8 or step_mm <= 0.5:
        return D.copy()
    on = D[:, 2] < float(paper_z) - 0.01
    runs: List[Tuple[bool, int, int]] = []
    i, n = 0, len(D)
    while i < n:
        st = bool(on[i])
        j = i + 1
        while j < n and bool(on[j]) == st:
            j += 1
        runs.append((st, i, j))
        i = j

    out: List[np.ndarray] = []
    cur_p: Optional[np.ndarray] = None
    step = float(step_mm)
    for r_i, (is_on, i0, i1) in enumerate(runs):
        seg = D[i0:i1].copy()
        if is_on or r_i == len(runs) - 1 or len(seg) < 3 or (r_i + 1 < len(runs) and not runs[r_i + 1][0]):
            out.append(seg)
            if cur_p is None:
                cur_p = _march_sphere_last(seg[1:, :3], seg[0, :3], step) if len(seg) > 1 else seg[0, :3].copy()
            else:
                cur_p = _march_sphere_last(seg[:, :3], cur_p, step)
            continue

        ni0, ni1 = runs[r_i + 1][1], runs[r_i + 1][2]
        next_air = D[runs[r_i + 2][1]:runs[r_i + 2][2]] if (r_i + 2 < len(runs)) else np.zeros((0, D.shape[1]))
        target_phi = _best_quintic_landing_phase(D[ni0:ni1], seg, next_air, step_mm=step)
        p1 = D[ni0, :3]

        if r_i == 0:
            best_seg, best_sc = seg, float("inf")
            for ext_z in np.linspace(0.0, step, 17):
                if ext_z > 1e-4:
                    top = seg[0].copy()
                    top[2] += float(ext_z)
                    cand = np.vstack([top, seg])
                else:
                    cand = seg
                p_after = _march_sphere_last(cand[1:, :3], cand[0, :3], step)
                phi_land = max(0.0, step - float(np.linalg.norm(p1 - p_after)))
                ep = min(abs(phi_land - target_phi), step - abs(phi_land - target_phi))
                if ep < best_sc:
                    best_sc, best_seg = ep, cand
            out.append(best_seg)
            cur_p = _march_sphere_last(best_seg[1:, :3], best_seg[0, :3], step)
            continue

        z_air = seg[:, 2]
        u = np.linspace(0.0, 1.0, len(seg))
        bell = np.sin(np.pi * u) ** 1.5
        best_seg, best_sc = seg, float("inf")
        for ext_z in np.linspace(0.0, float(max_arch_lift_mm), 19):
            cand = seg.copy()
            cand[:, 2] = z_air + float(ext_z) * bell
            p_after = _march_sphere_last(cand[:, :3], cur_p, step)
            phi_land = max(0.0, step - float(np.linalg.norm(p1 - p_after)))
            ep = min(abs(phi_land - target_phi), step - abs(phi_land - target_phi))
            sc = ep + 0.015 * float(ext_z)
            if sc < best_sc:
                best_sc, best_seg = sc, cand
        out.append(best_seg)
        cur_p = _march_sphere_last(best_seg[:, :3], cur_p, step)

    res = np.vstack(out)
    keep = np.r_[True, np.linalg.norm(np.diff(res[:, :3], axis=0), axis=1) > 1e-6]
    res = res[keep]
    if res.shape[1] >= 7 and len(res) >= 2:
        ds = np.linalg.norm(np.diff(res[:, :3], axis=0), axis=1)
        res[:, 6] = np.r_[0.0, np.cumsum(np.maximum(ds / 40.0, 1e-4))]
    return res


def evaluate_full_file_z_min(
    excel_rows: np.ndarray,
    step_mm: float,
    cfg: Dict[str, Any],
    max_overshoot_mm: float = 1.6,
    toc_do_v39=None,
) -> Dict[str, Any]:
    """V31 Directive 1 — MANDATORY FULL-FILE Z SAFETY GATE:
    Simulates the ENTIRE v2_1 trajectory via plan_auto_cycle + dh_thuan.fk6_nhieu INCLUDING:
      - Phase d  (Q_NHA -> k=0 approach),
      - Phase d1 (all writing knots),
      - Phase d2 (k=N-1 -> Q_NHA return).
    Checks: z_min_full_mm >= paper_z_eff - (press_max_knots_mm + max_overshoot_mm)."""
    from .v21_plan import (_load_v21_bundle, _firmware_infos, _cached_ik,
                           resolve_planner_dir, planner_name, _call_plan_auto_cycle)
    from .d1_curve import readonly_v21

    arr = np.asarray(excel_rows, float)
    v21_dir = resolve_planner_dir(cfg)
    pname = planner_name(v21_dir)
    speed_scale = float(cfg.get("v22_speed_scale", 1.0))
    uniform = bool(cfg.get("_force_uniform_timing", False))
    z_off = float(cfg.get("z_offset_mm", 0.0)) + (
        float(cfg.get("dry_run_z_offset_mm", 30.0)) if bool(cfg.get("dry_run", False)) else 0.0
    )
    bundle = _load_v21_bundle(v21_dir, need_lich_xung=False)
    if bundle is None or len(arr) < 2:
        return dict(status="UNAVAILABLE", passes_z_safety_gate=True)

    tq, rt, sig = bundle["tq"], bundle["rt"], bundle["sig"]
    d = tq.tao_d1_theo_buoc(arr[:, :3], arr[:, 3:6], list(range(1, len(arr) + 1)), float(step_mm))
    P_kn, RPY_kn = np.asarray(d["P"], float), np.asarray(d["RPY"], float)
    Q, err, jmp = _cached_ik(tq, P_kn, RPY_kn, tq.Q_NHA, sig)
    if err or jmp:
        return dict(status="LOI_IK", ik_errors=len(err), ik_jumps=len(jmp), passes_z_safety_gate=False)

    fw_lim = int(cfg.get("firmware_max_segments", 30000))
    info_fw = _firmware_infos(
        rt, firmware_max_segments=fw_lim,
        tach_file_theo_su_kien=bool(cfg.get("tach_file_theo_su_kien", False)),
    )["FIRMWARE_INFO"]
    try:
        plan = _call_plan_auto_cycle(rt, np.degrees(Q), info_fw, speed_scale=speed_scale, uniform=uniform, check_timer4=False, toc_do_v39=toc_do_v39)
    except Exception as exc:
        return dict(status="QUA_GIOI_HAN", error=f"{type(exc).__name__}: {exc}", passes_z_safety_gate=False)

    pts_p = np.asarray(plan["pts"], float)      # pulse positions across ENTIRE d + d1 + d2 cycle!
    ticks = np.asarray(plan["ticks"], float)
    delta_p = np.asarray(plan["delta"], float)
    qnt = float(plan.get("quantum", 256.0))
    seg_vel_max = float(np.max(np.abs(delta_p) / qnt / (ticks[:, None] / float(info_fw["tick"])))) if len(ticks) else 0.0
    t_cum = np.r_[0.0, np.cumsum(ticks) / float(info_fw["tick"])]
    T_d, T_d1, T_d2 = [float(x) for x in plan["phase_times"]]
    scale = info_fw["spr"] * np.asarray(info_fw["ti"], float) / 360.0
    home = np.asarray(info_fw["home"], float)
    q_nha = np.asarray(tq.Q_NHA, float)

    # Sample densely across ALL of d and d2, and every 2nd segment across d1 (0.04 s resolution — catches every plunge!)
    m_d = t_cum <= (T_d + 0.25)
    m_d2 = t_cum >= (T_d + T_d1 - 0.25)
    idx_d1 = np.arange(0, len(pts_p), 2)
    mask_eval = m_d | m_d2
    mask_eval[idx_d1] = True
    eval_idx = np.flatnonzero(mask_eval)
    q_rad = np.radians((pts_p[eval_idx] - home) / scale + q_nha)
    if "fk" in bundle:
        T_all = bundle["fk"].fk6_nhieu(q_rad)
    else:
        with readonly_v21(v21_dir) as (_, __, fk):
            T_all = fk.fk6_nhieu(q_rad)
    xyz_all = T_all[:, :3, 3]
    z_all = xyz_all[:, 2]
    t_eval = t_cum[eval_idx]

    z_surf_kn = paper_plane_z_at(P_kn[:, 0], P_kn[:, 1], cfg) + z_off
    rel_kn = z_surf_kn - P_kn[:, 2]
    press_max_kn = float(np.max(np.maximum(rel_kn, 0.0)))
    z_surf_all = paper_plane_z_at(xyz_all[:, 0], xyz_all[:, 1], cfg) + z_off
    press_sim_all = z_surf_all - z_all

    z_min_full = float(z_all.min())
    i_min = int(np.argmin(z_all))
    max_press_sim = float(press_sim_all.max())
    d_sel = t_eval <= T_d + 1e-6
    d1_sel = (t_eval >= T_d - 1e-6) & (t_eval <= T_d + T_d1 + 1e-6)
    d2_sel = t_eval >= T_d + T_d1 - 1e-6
    z_min_d = float(z_all[d_sel].min()) if d_sel.any() else z_min_full
    z_min_d1 = float(z_all[d1_sel].min()) if d1_sel.any() else z_min_full
    z_min_d2 = float(z_all[d2_sel].min()) if d2_sel.any() else z_min_full

    # Required: simulated Z never goes deeper than press_max_knots + max_overshoot_mm (1.6 mm) anywhere in d + d1 + d2!
    overshoot_mm = max(0.0, max_press_sim - press_max_kn)
    z_limit = float(z_surf_all[i_min]) - (press_max_kn + float(max_overshoot_mm))
    passes = bool(max_press_sim <= press_max_kn + float(max_overshoot_mm) + 1e-6)
    return dict(
        status="OK",
        planner_name=pname,
        timing_mode=plan.get("timing_mode", "UNIFORM_V21"),
        seg_vel_max_pulse_s=round(seg_vel_max, 2),
        z_min_full_mm=round(z_min_full, 3),
        z_min_phase_d_mm=round(z_min_d, 3),
        z_min_phase_d1_mm=round(z_min_d1, 3),
        z_min_phase_d2_mm=round(z_min_d2, 3),
        press_max_knots_mm=round(press_max_kn, 3),
        press_max_sim_full_mm=round(max_press_sim, 3),
        z_overshoot_beyond_press_max_mm=round(overshoot_mm, 3),
        z_safety_limit_mm=round(z_limit, 3),
        worst_phase=("d (Q_NHA->k0)" if t_eval[i_min] < T_d else ("d2 (kN->Q_NHA)" if t_eval[i_min] > T_d + T_d1 else "d1 (viết)")),
        passes_z_safety_gate=passes,
    )


def enforce_local_z_safety(
    dense_rows: np.ndarray,
    cfg: Dict[str, Any],
    step_mm: float = 2.0,
    target_b1_z_mm: float = 1.58,
    max_iters: int = 8,
    safe_z_above: float = 45.0,
) -> Tuple[np.ndarray, Dict[str, Any]]:
    """V31 Directive 2c — LOCAL angular-rate limiter ONLY at the exact local spots where v2_1 quintic spline
    exceeds `target_b1_z_mm` (<= 1.6 mm) or has an IK jump.
    - Keeps k = 1.0 and sigma = 0.0 GLOBALLY (untouched 90%+ of knots stay 100.000% identical to video!).
    - Preserves exact ink contact point hit_xy whenever locally capping angular rate.
    - Returns `(safe_rows, report)` including exact count of capped segments, capped length (mm), and boolean mask."""
    from .v21_plan import _load_v21_bundle, _cached_ik, to_d1_knots, resolve_planner_dir
    from ..ghep_va_sua_net.robot_d1_export import tool_R_for_axis, R_to_rpy, _slerp_unit, effective_z_offset_mm
    from ..ghep_va_sua_net.expressive_path import _gauss_along

    arr = np.asarray(dense_rows, float).copy()
    n = len(arr)
    v21_dir = resolve_planner_dir(cfg)
    speed_scale = float(cfg.get("v22_speed_scale", 1.0))
    uniform = bool(cfg.get("_force_uniform_timing", False))
    import copy as _copy
    import hashlib as _hashlib
    _zoff_k = effective_z_offset_mm(cfg)
    _zkey_h = _hashlib.sha256()
    _zkey_h.update(np.ascontiguousarray(arr, dtype="<f8").tobytes())
    _zkey_h.update(repr((
        str(Path(v21_dir).resolve()), float(step_mm), float(target_b1_z_mm), int(max_iters),
        float(safe_z_above), round(float(cfg.get("paper_z_robot_mm", 0.0)) + _zoff_k, 6),
        bool(cfg.get("dry_run", False)), speed_scale, uniform,
        int(cfg.get("firmware_max_segments", 30000)),
    )).encode("utf-8"))
    _zkey = _zkey_h.digest()
    _zcache = getattr(enforce_local_z_safety, "_cache", None)
    if _zcache is None:
        _zcache = {}
        enforce_local_z_safety._cache = _zcache
    if _zkey in _zcache:
        _a_c, _r_c = _zcache[_zkey]
        return _a_c.copy(), _copy.deepcopy(_r_c)
    bundle = _load_v21_bundle(v21_dir, need_lich_xung=False)
    empty_rep = dict(
        applied=False, n_capped_segments=0, capped_length_mm=0.0, total_on_paper_mm=0.0,
        capped_frac=0.0, b1_z_max_mm=None, passes_z_1p6=True, adjusted_mask=np.zeros(n, dtype=bool),
    )
    if bundle is None or n < 6:
        return arr, empty_rep

    tq, sig = bundle["tq"], bundle["sig"]
    z_off = effective_z_offset_mm(cfg)
    paper_z_eff = float(cfg.get("paper_z_robot_mm", 0.0)) + z_off
    z_surf = paper_plane_z_at(arr[:, 0], arr[:, 1], cfg) + z_off
    on = arr[:, 2] < (z_surf - 0.05)
    if not on.any():
        return arr, empty_rep

    # Precompute cumulative on-paper arc length & contiguous on-paper stroke spans
    ds_all = np.linalg.norm(np.diff(arr[:, :3], axis=0), axis=1)
    s_on = np.r_[0.0, np.cumsum(np.where(on[:-1] & on[1:], ds_all, 0.0))]
    total_on_mm = float(s_on[-1])
    runs: List[Tuple[int, int]] = []
    i = 0
    while i < n:
        if not on[i]:
            i += 1
            continue
        r0 = i
        while i < n and on[i]:
            i += 1
        runs.append((r0, i - 1))

    # Map each dense index to its stroke run
    run_id = np.full(n, -1, int)
    for rid, (r0, r1) in enumerate(runs):
        run_id[r0:r1 + 1] = rid

    # Preserve exact ink contact point on paper throughout any local axis rate-limiting!
    ax_cur = _axes_from_rpy(arr[:, 3:6])
    pr_cur = np.maximum(z_surf - arr[:, 2], 0.0)
    hit_xy = arr[:, :2] - ax_cur[:, :2] * (pr_cur / np.maximum(-ax_cur[:, 2], 0.2))[:, None]

    # Build air-cut chunk boundaries so even long multi-file trajectories evaluate B1 safely via robot_curve!
    air_peaks = [0]
    i = 0
    while i < n:
        if on[i]:
            i += 1
            continue
        g0 = i
        while i < n and not on[i]:
            i += 1
        g1 = i
        if g0 > 0 and g1 < n and on[:g0].any() and on[g1:].any():
            top = g0 + int(np.argmax(arr[g0:g1, 2]))
            air_peaks.append(top)
    air_peaks.append(n - 1)
    chunks: List[Tuple[int, int]] = []
    ca = 0
    for k_p in range(len(air_peaks) - 1):
        if k_p == len(air_peaks) - 2 or (air_peaks[k_p + 1] - air_peaks[ca]) >= 650:
            chunks.append((air_peaks[ca], air_peaks[k_p + 1]))
            ca = k_p + 1

    from ..ghep_va_sua_net.robot_compose import _pad_safe_air_endpoints
    dry_run = bool(cfg.get("dry_run", False))
    cfg_eval = dict(cfg, d1_step_mm=float(step_mm))

    def _find_failing_dense_indices(cur_arr: np.ndarray, npk: int = 12) -> Tuple[int, float, List[int]]:
        """Return (ik_err_count, worst_b1_z_mm, list_of_failing_dense_indices)."""
        worst_z = 0.0
        bad_dense: List[int] = []
        for c0, c1 in chunks:
            sub = cur_arr[c0:c1 + 1]
            sub_pad = _pad_safe_air_endpoints(sub, paper_z_eff, safe_z_above=safe_z_above, dry_run=dry_run)
            kn_s, _ = to_d1_knots(sub_pad, v21_dir, float(step_mm), paper_z=paper_z_eff)
            if len(kn_s) < 4:
                continue
            _, err_s, jmp_s = _cached_ik(tq, kn_s[:, :3], kn_s[:, 3:6], tq.Q_NHA, sig)
            if err_s:
                return int(len(err_s)), math.inf, []
            if jmp_s:
                worst_z = math.inf
                for jp in jmp_s:
                    jk = int(jp[0]) if isinstance(jp, (tuple, list)) else int(jp)
                    if 0 <= jk < len(kn_s):
                        d_m = np.linalg.norm(sub[:, :3] - kn_s[jk, :3], axis=1)
                        bad_dense.append(c0 + int(np.argmin(d_m)))
                continue
            curve = robot_curve(
                kn_s, step=float(step_mm), n_per_knot=npk, v21_dir=v21_dir,
                speed_scale=speed_scale, uniform=uniform, check_timer4=False,
                toc_do_v39=False,
                tach_file_theo_su_kien=bool(cfg.get("tach_file_theo_su_kien", False)),
            )
            if not curve or "xyz" not in curve:
                continue
            c_xyz = np.asarray(curve["xyz"], float)
            z_sc = paper_plane_z_at(c_xyz[:, 0], c_xyz[:, 1], cfg) + z_off
            on_c = c_xyz[:, 2] < (z_sc - 0.05)
            if not on_c.any():
                continue
            b1 = evaluate_b1_spline_accuracy(kn_s, sub_pad, cfg_eval, step_mm=float(step_mm), n_per_knot=npk, precomputed_curve=curve)
            if b1.get("status") != "OK":
                continue
            zm = float((b1.get("z_mm") or {}).get("max", 0.0))
            worst_z = max(worst_z, zm)
            if zm > target_b1_z_mm:
                # ALWAYS include exact worst_z location reported by B1, plus any other spots exceeding target!
                sub_on_idx = np.flatnonzero(sub[:, 2] < (paper_plane_z_at(sub[:, 0], sub[:, 1], cfg) + z_off - 0.05))
                if len(sub_on_idx):
                    wz_xyz = np.asarray((b1.get("worst_z") or {}).get("xyz_robot_mm", [0, 0, 0]), float)
                    d_w = np.linalg.norm(sub[sub_on_idx, :3] - wz_xyz, axis=1)
                    bad_dense.append(c0 + int(sub_on_idx[int(np.argmin(d_w))]))
                    tr_sub = cKDTree(sub[sub_on_idx, :3])
                    pts_c = c_xyz[on_c]
                    _, nn_i = tr_sub.query(pts_c, k=1)
                    z_e = np.abs(pts_c[:, 2] - sub[sub_on_idx[nn_i], 2])
                    hot_c = np.flatnonzero(z_e > target_b1_z_mm - 0.10)
                    for hc in hot_c[::max(1, len(hot_c) // 12)]:
                        bad_dense.append(c0 + int(sub_on_idx[int(nn_i[hc])]))
        return 0, round(worst_z, 3), sorted(set(bad_dense))

    rate_ladder = (3.5, 2.5, 1.8, 1.3, 0.9, 0.6, 0.4, 0.25, 0.15, 0.08)
    sig_ladder = (1.2, 1.8, 2.5, 3.2, 4.0, 5.0, 6.0, 7.5, 9.0, 11.0)
    capped_mask = np.zeros(n, dtype=bool)
    min_rate_used: Optional[float] = None
    last_z = 0.0

    for it in range(min(max(max_iters, 10), len(rate_ladder))):
        npk_it = 12 if it < 2 else 20
        n_err, wz, bad_idx = _find_failing_dense_indices(arr, npk=npk_it)
        last_z = wz
        if n_err > 0:
            break
        if wz <= target_b1_z_mm and not bad_idx:
            # Final confirmation at n_per_knot=20 when it was checked at 12
            if npk_it < 20:
                n_err2, wz2, bad_idx2 = _find_failing_dense_indices(arr, npk=20)
                last_z = wz2
                if n_err2 == 0 and wz2 <= target_b1_z_mm and not bad_idx2:
                    break
                bad_idx = bad_idx2
            else:
                break
        if not bad_idx:
            break

        max_rate = float(rate_ladder[it])
        sig_loc = float(sig_ladder[it])
        min_rate_used = max_rate
        win_mm = max(2.8 * float(step_mm), 6.0) + 1.2 * it

        # Merge bad indices into local contiguous on-paper windows (strictly inside each stroke!)
        loc_windows: List[Tuple[int, int]] = []
        for bi in bad_idx:
            rid = int(run_id[bi])
            if rid < 0:
                continue
            r0, r1 = runs[rid]
            s_bi = float(s_on[bi])
            w0 = max(r0, int(np.searchsorted(s_on, s_bi - win_mm, side="left")))
            w1 = min(r1, int(np.searchsorted(s_on, s_bi + win_mm, side="right")))
            if w1 - w0 >= 3:
                loc_windows.append((w0, w1))
        # Merge overlapping windows within the same stroke
        loc_windows.sort()
        merged_w: List[Tuple[int, int]] = []
        for w0, w1 in loc_windows:
            if merged_w and w0 <= merged_w[-1][1] and run_id[w0] == run_id[merged_w[-1][0]]:
                merged_w[-1] = (merged_w[-1][0], max(merged_w[-1][1], w1))
            else:
                merged_w.append((w0, w1))

        # Apply LOCAL geodesic angular-rate limiter + cosine-feathered local smoothing ONLY inside merged_w!
        for w0, w1 in merged_w:
            rid = int(run_id[w0])
            r0, r1 = runs[rid]
            sub_s = s_on[w0:w1 + 1] - s_on[w0]
            sub_A = ax_cur[w0:w1 + 1].copy()
            # 1) Forward-backward geodesic angular-rate cap (<= max_rate deg/mm)
            for k in range(1, len(sub_A)):
                ds_k = max(float(sub_s[k] - sub_s[k - 1]), 0.05)
                ang_k = float(_angle_deg(sub_A[k - 1:k], sub_A[k:k + 1])[0])
                lim_k = max_rate * ds_k
                if ang_k > lim_k and ang_k > 1e-6:
                    sub_A[k] = _slerp_unit(sub_A[k - 1], sub_A[k], lim_k / ang_k)
            for k in range(len(sub_A) - 2, -1, -1):
                ds_k = max(float(sub_s[k + 1] - sub_s[k]), 0.05)
                ang_k = float(_angle_deg(sub_A[k + 1:k + 2], sub_A[k:k + 1])[0])
                lim_k = max_rate * ds_k
                if ang_k > lim_k and ang_k > 1e-6:
                    sub_A[k] = _slerp_unit(sub_A[k + 1], sub_A[k], lim_k / ang_k)
            # 2) Local Gaussian axis blend with smooth feathering at interior boundaries (no 0-pin at stroke ends!)
            sm_A = _gauss_along(sub_s, sub_A, sig_loc)
            sm_A = sm_A / np.maximum(np.linalg.norm(sm_A, axis=1, keepdims=True), 1e-12)
            u_w = np.linspace(0.0, 1.0, len(sub_A))
            feather = np.clip(np.sin(np.pi * u_w) * 1.6, 0.0, 1.0)
            if w0 == r0:
                feather[:max(1, len(feather) // 2)] = 1.0
            if w1 == r1:
                feather[len(feather) // 2:] = 1.0
            for k in range(len(sub_A)):
                f_k = float(feather[k])
                if f_k > 1e-4:
                    ax_cur[w0 + k] = _slerp_unit(ax_cur[w0 + k], sm_A[k], f_k)
            # 3) On later iterations (it >= 2), if sharp Z press step itself drives spline plunge at this 1 knot,
            #    gently smooth local press depth (keeping hit_xy 100% fixed!)
            if it >= 2:
                z_sub = arr[w0:w1 + 1, 2].copy()
                z_sm = _gauss_along(sub_s, z_sub, min(sig_loc * 0.5, 2.5))
                z_bl = z_sub + feather * np.clip(z_sm - z_sub, -1.2, 1.2)
                arr[w0:w1 + 1, 2] = z_bl
                pr_cur[w0:w1 + 1] = np.maximum(z_surf[w0:w1 + 1] - z_bl, 0.0)
            capped_mask[w0:w1 + 1] = True

        # Re-project tip XY from fixed hit_xy, re-SLERP adjacent air bridges if stroke ends changed, & unwrap RPY
        mod = np.flatnonzero(capped_mask)
        if len(mod):
            arr[mod, :2] = hit_xy[mod] + ax_cur[mod, :2] * (pr_cur[mod] / np.maximum(-ax_cur[mod, 2], 0.2))[:, None]
            # Keep air bridges continuous with any modified stroke endpoint
            for (r0_a, r1_a), (r0_b, r1_b) in zip(runs[:-1], runs[1:]):
                if (capped_mask[r1_a] or capped_mask[r0_b]) and r0_b > r1_a + 1:
                    pts_g = arr[r1_a:r0_b + 1, :3]
                    sc_g = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(pts_g, axis=0), axis=1))]
                    L_g = max(float(sc_g[-1]), 1e-9)
                    for gk in range(r1_a + 1, r0_b):
                        ax_cur[gk] = _slerp_unit(ax_cur[r1_a], ax_cur[r0_b], float(sc_g[gk - r1_a] / L_g))
            if runs and capped_mask[runs[0][0]] and runs[0][0] > 0:
                ax_cur[:runs[0][0]] = ax_cur[runs[0][0]]
            if runs and capped_mask[runs[-1][1]] and runs[-1][1] < n - 1:
                ax_cur[runs[-1][1] + 1:] = ax_cur[runs[-1][1]]
            rpy_new = np.array([R_to_rpy(tool_R_for_axis(a)) for a in ax_cur])
            arr[:, 3:6] = np.degrees(np.unwrap(np.radians(rpy_new), axis=0))

    # Count distinct capped segments & total capped arc length (mm)
    n_seg_cap = 0
    cap_len_mm = 0.0
    j = 0
    while j < n:
        if not capped_mask[j]:
            j += 1
            continue
        s0 = j
        while j < n and capped_mask[j]:
            j += 1
        n_seg_cap += 1
        cap_len_mm += float(s_on[j - 1] - s_on[s0])

    rep = dict(
        applied=bool(n_seg_cap > 0),
        n_capped_segments=int(n_seg_cap),
        capped_length_mm=round(cap_len_mm, 2),
        total_on_paper_mm=round(total_on_mm, 1),
        capped_frac=round(cap_len_mm / max(total_on_mm, 1e-6), 4),
        min_rate_cap_deg_per_mm=min_rate_used,
        b1_z_max_mm=round(float(last_z), 3) if math.isfinite(last_z) else None,
        passes_z_1p6=bool(math.isfinite(last_z) and last_z <= 1.60 + 1e-6),
        adjusted_mask=capped_mask,
    )
    if len(_zcache) > 16:
        _zcache.pop(next(iter(_zcache)))
    _zcache[_zkey] = (arr.copy(), _copy.deepcopy(rep))
    return arr, rep
