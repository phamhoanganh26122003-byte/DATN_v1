"""Soft-bristle brush nib spine tracking, bend estimation, and contact point extraction.

Strictly separates 4 geometric entities per frame:
1. B0 [0, 0, 0]: Rigid marker block base datum
2. Assumed Bristle Root / Collar [0, 0, -48 mm] & Rigid TCP [0, 0, -50 mm]
3. Nominal Rigid Tip [0, 0, -88 mm]
4. Observed / Estimated Nib Tip & Contact Point (DERIVED_NIB_CONTACT_ESTIMATE)
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

from .b0_reference import BRISTLE_LENGTH_MM, TIP_LOCAL_MM, quat_to_R
from ..tach_net_muc.ink_stroke_extractor import _is_skin_bgr
from .se3_refinement import se3_inv
from ..dung_chung.xlsx_export import VALID_POSE_STATUSES, export_trajectory_excel

ASSUMED_COLLAR_LOCAL_MM = np.array([0.0, 0.0, -(88.0 - BRISTLE_LENGTH_MM)], dtype=np.float64)  # [0, 0, -48 mm]


def _compute_writing_prob(n_frames: int, writing_fids: set[int], half_win: int = 3) -> np.ndarray:
    """Smooth [0, 1] temporal contact weight so plane<->sphere transitions never step-jump."""
    raw = np.zeros(n_frames, dtype=np.float64)
    for f in writing_fids:
        if 0 <= f < n_frames:
            raw[f] = 1.0
    if not writing_fids or half_win <= 0:
        return raw
    k = 2 * half_win + 1
    ker = np.hanning(k + 2)[1:-1]
    ker /= max(1e-9, float(np.sum(ker)))
    return np.clip(np.convolve(raw, ker, mode="same"), 0.0, 1.0)


def _ray_plane_or_sphere_3d(
    uv_px: Tuple[float, float],
    K: np.ndarray,
    dist: np.ndarray,
    T_B0_cam: np.ndarray,
    collar_b0: np.ndarray,
    nom_tip_b0: np.ndarray,
    plane_n_b0: Optional[np.ndarray],
    plane_d_b0: Optional[float],
    write_prob: float,
    prev_contact_b0: Optional[np.ndarray] = None,
    max_reach_mm: float = 44.0,
) -> Tuple[np.ndarray, str]:
    """Lift a 2D nib observation (u, v) into physically bounded 3D B0 coordinates with smooth transition."""
    und = cv2.undistortPoints(np.array([[[uv_px[0], uv_px[1]]]], dtype=np.float64), K, dist)
    ray_cam = np.array([float(und[0, 0, 0]), float(und[0, 0, 1]), 1.0], dtype=np.float64)
    ray_cam /= max(1e-12, float(np.linalg.norm(ray_cam)))

    R_bc = T_B0_cam[:3, :3]
    t_bc = T_B0_cam[:3, 3]
    ray_b0 = R_bc @ ray_cam
    ray_b0 /= max(1e-12, float(np.linalg.norm(ray_b0)))
    cam_origin_b0 = t_bc

    # Candidate 2 first: ray intersection with nominal bristle sphere centered at collar_b0 (r = 40 mm),
    # disambiguating the two roots using temporal continuity prev_contact_b0 when adjacent, else nom_tip_b0.
    anchor_ref = prev_contact_b0 if prev_contact_b0 is not None else nom_tip_b0
    oc = cam_origin_b0 - collar_b0
    b = float(np.dot(oc, ray_b0))
    c = float(np.dot(oc, oc) - BRISTLE_LENGTH_MM * BRISTLE_LENGTH_MM)
    disc = b * b - c
    if disc >= 0.0:
        sq = math.sqrt(disc)
        roots = [lam for lam in (-b - sq, -b + sq) if lam > 50.0]
        if roots:
            cands = [cam_origin_b0 + lam * ray_b0 for lam in roots]
            p_sphere = min(cands, key=lambda p: float(np.linalg.norm(p - anchor_ref)))
            sphere_src = "OBSERVED_RAY_BRISTLE_SPHERE"
        else:
            p_sphere = None
            sphere_src = ""
    else:
        p_sphere = None
        sphere_src = ""

    if p_sphere is None:
        lam_near = max(50.0, float(np.dot(anchor_ref - cam_origin_b0, ray_b0)))
        p_near = cam_origin_b0 + lam_near * ray_b0
        vec = p_near - collar_b0
        nrm = float(np.linalg.norm(vec))
        if nrm > max_reach_mm:
            p_near = collar_b0 + (max_reach_mm / max(1e-9, nrm)) * vec
        p_sphere = p_near
        sphere_src = "OBSERVED_RAY_CLAMPED_SPHERE"

    # Candidate 1: well-conditioned ray intersection with derived writing plane during writing phase.
    # Reject shallow grazing intersections (|cos| < 0.22) or >22mm discrepancy from physical bristle sphere.
    if write_prob > 0.05 and plane_n_b0 is not None and plane_d_b0 is not None:
        denom = float(np.dot(plane_n_b0, ray_b0))
        if abs(denom) >= 0.22:
            lam = -(float(np.dot(plane_n_b0, cam_origin_b0)) + float(plane_d_b0)) / denom
            if 100.0 < lam < 2200.0:
                p_plane = cam_origin_b0 + lam * ray_b0
                if (
                    float(np.linalg.norm(p_plane - collar_b0)) <= max_reach_mm
                    and float(np.linalg.norm(p_plane - p_sphere)) <= 22.0
                ):
                    if write_prob >= 0.90:
                        return p_plane, "OBSERVED_RAY_WRITING_PLANE"
                    p_blend = (1.0 - write_prob) * p_sphere + write_prob * p_plane
                    return p_blend, "OBSERVED_RAY_BLENDED_PLANE"

    return p_sphere, sphere_src


def _filter_contact_deflection_tikhonov_offline(
    out_traj_rows: List[Dict[str, Any]],
    nib_rows: List[Dict[str, Any]],
    K: np.ndarray,
    dist: np.ndarray,
    T_cam_B0: np.ndarray,
    plane_n_b0: Optional[np.ndarray],
    plane_d_b0: Optional[float],
    writing_fids: set[int],
    max_reach_mm: float = 44.0,
) -> None:
    """Whole-segment OFFLINE delta_t-aware Huber + Tikhonov filter on bristle deflection vector.

    Causality: OFFLINE_USES_FUTURE_FRAMES (uses full continuous segment between gaps/phase changes).
    Preserves raw 3D lifting fields (`raw_contact_*`), never crosses POSE_MISSING, timestamp gaps,
    reference-frame transitions, or air<->writing phase transitions, and records filtered 2D
    image reprojection error (`filtered_reproj_err_px`) plus writing-plane residual (`plane_residual_mm`).
    """
    n = len(out_traj_rows)
    if n == 0:
        return

    # Record raw 3D points before filtering and initialize diagnostic residual columns
    for nr, tr in zip(nib_rows, out_traj_rows):
        nr["raw_contact_x_B0_mm"] = nr.get("contact_x_B0_mm")
        nr["raw_contact_y_B0_mm"] = nr.get("contact_y_B0_mm")
        nr["raw_contact_z_B0_mm"] = nr.get("contact_z_B0_mm")
        nr["raw_contact_3d_source"] = nr.get("contact_3d_source")
        nr["filtered_reproj_err_px"] = None
        nr["plane_residual_mm"] = None
        nr["contact_filter_causality"] = "OFFLINE_USES_FUTURE_FRAMES"

    valid_ts = [float(tr["timestamp_s"]) for tr in out_traj_rows if tr.get("timestamp_s") is not None]
    nom_dt = float(np.median(np.diff(valid_ts))) if len(valid_ts) > 1 else (1.0 / 29.97)
    nom_dt = max(1e-4, nom_dt)

    # Build continuous valid pose segments split at missing, frame gap, delta_t gap, ref change, or phase switch
    segs: List[List[int]] = []
    cur: List[int] = []
    for i in range(n):
        tr = out_traj_rows[i]
        acc = bool(tr.get("accepted_intrinsic")) and str(tr.get("pose_status", "")) in VALID_POSE_STATUSES
        if not acc or tr.get("contact_x_B0_mm") is None:
            if cur:
                segs.append(cur)
                cur = []
            continue
        if cur:
            prev_tr = out_traj_rows[cur[-1]]
            dt_step = float(tr["timestamp_s"]) - float(prev_tr["timestamp_s"])
            same_ref = (
                tr.get("coordinate_frame"),
                tr.get("reference_frame_id"),
                tr.get("time_base"),
            ) == (
                prev_tr.get("coordinate_frame"),
                prev_tr.get("reference_frame_id"),
                prev_tr.get("time_base"),
            )
            same_phase = (int(tr["frame_id"]) in writing_fids) == (int(prev_tr["frame_id"]) in writing_fids)
            if (
                int(tr["frame_id"]) != int(prev_tr["frame_id"]) + 1
                or not math.isfinite(dt_step)
                or dt_step <= 0.0
                or dt_step > 1.5 * nom_dt
                or not same_ref
                or not same_phase
            ):
                segs.append(cur)
                cur = []
        cur.append(i)
    if cur:
        segs.append(cur)

    src_conf_map = {
        "OBSERVED_RAY_WRITING_PLANE": 1.0,
        "OBSERVED_RAY_BLENDED_PLANE": 0.90,
        "OBSERVED_RAY_BRISTLE_SPHERE": 0.72,
        "OBSERVED_RAY_CLAMPED_SPHERE": 0.28,
        "FALLBACK_NOMINAL_TIP_WHEN_NIB_OCCLUDED": 0.02,
    }

    for seg in segs:
        m = len(seg)
        if m >= 4:
            collar_arr = np.zeros((m, 3), dtype=np.float64)
            nom_arr = np.zeros((m, 3), dtype=np.float64)
            raw_c_arr = np.zeros((m, 3), dtype=np.float64)
            weights = np.zeros(m, dtype=np.float64)
            t_seg = np.zeros(m, dtype=np.float64)
            for k, idx in enumerate(seg):
                tr = out_traj_rows[idx]
                nr = nib_rows[idx]
                t_seg[k] = float(tr["timestamp_s"])
                R_b0 = quat_to_R(float(tr["qx_rel"]), float(tr["qy_rel"]), float(tr["qz_rel"]), float(tr["qw_rel"]))
                t_b0 = np.array([float(tr["x_rel_mm"]), float(tr["y_rel_mm"]), float(tr["z_rel_mm"])], dtype=np.float64)
                collar_arr[k] = R_b0 @ ASSUMED_COLLAR_LOCAL_MM + t_b0
                nom_arr[k] = R_b0 @ TIP_LOCAL_MM + t_b0
                raw_c_arr[k] = [float(tr["contact_x_B0_mm"]), float(tr["contact_y_B0_mm"]), float(tr["contact_z_B0_mm"])]
                weights[k] = src_conf_map.get(str(nr.get("raw_contact_3d_source", "")), 0.5)

            d_raw = raw_c_arr - nom_arr  # deflection relative to nominal tip (-88mm)

            # Huber outlier gate against local 5-frame median deflection (catches 1-2 frame 15..35mm glitches)
            w_adj = weights.copy()
            for k in range(m):
                if w_adj[k] <= 0.05:
                    continue
                lo, hi = max(0, k - 2), min(m, k + 3)
                nbr_mask = weights[lo:hi] > 0.15
                if int(np.sum(nbr_mask)) >= 3:
                    med_vec = np.median(d_raw[lo:hi][nbr_mask], axis=0)
                    dev = float(np.linalg.norm(d_raw[k] - med_vec))
                    if dev > 8.0:
                        w_adj[k] *= min(0.15, (6.0 / max(1e-6, dev)) ** 2)

            # Build real delta_t-aware derivative operators D1 (m-1 x m) & D2 (m-2 x m)
            dt_arr = np.maximum(1e-4, np.diff(t_seg))
            dt_ref = float(np.median(dt_arr))
            D1 = np.zeros((m - 1, m), dtype=np.float64)
            for k in range(m - 1):
                scale1 = dt_ref / dt_arr[k]
                D1[k, k] = -scale1
                D1[k, k + 1] = scale1

            D2 = np.zeros((m - 2, m), dtype=np.float64)
            for k in range(m - 2):
                dt0 = dt_arr[k]
                dt1 = dt_arr[k + 1]
                denom_s = dt0 + dt1
                scale2 = dt_ref * dt_ref
                D2[k, k] = (2.0 / (dt0 * denom_s)) * scale2
                D2[k, k + 1] = (-2.0 / (dt0 * dt1)) * scale2
                D2[k, k + 2] = (2.0 / (dt1 * denom_s)) * scale2

            W = np.diag(w_adj)
            A = W + 2.5 * (D1.T @ D1) + 14.0 * (D2.T @ D2)
            d_sm = np.linalg.solve(A, w_adj[:, None] * d_raw)

            for k, idx in enumerate(seg):
                c_sm = nom_arr[k] + d_sm[k]
                vec_c = c_sm - collar_arr[k]
                nrm = float(np.linalg.norm(vec_c))
                if nrm > max_reach_mm:
                    c_sm = collar_arr[k] + (max_reach_mm / max(1e-9, nrm)) * vec_c
                vec_d = c_sm - nom_arr[k]
                nrm_d = float(np.linalg.norm(vec_d))
                if nrm_d > max_reach_mm:
                    c_sm = nom_arr[k] + (max_reach_mm / max(1e-9, nrm_d)) * vec_d

                c_defl = float(np.linalg.norm(c_sm - nom_arr[k]))
                nr = nib_rows[idx]
                tr = out_traj_rows[idx]
                nr["contact_x_B0_mm"] = round(float(c_sm[0]), 3)
                nr["contact_y_B0_mm"] = round(float(c_sm[1]), 3)
                nr["contact_z_B0_mm"] = round(float(c_sm[2]), 3)
                nr["contact_3d_deflection_mm"] = round(c_defl, 3)
                raw_src = str(nr.get("raw_contact_3d_source", "UNKNOWN"))
                nr["contact_3d_source"] = f"{raw_src}_TIKHONOV_OFFLINE_DT"
                tr["contact_x_B0_mm"] = float(c_sm[0])
                tr["contact_y_B0_mm"] = float(c_sm[1])
                tr["contact_z_B0_mm"] = float(c_sm[2])
                tr["contact_3d_source"] = f"DERIVED_NIB_{raw_src}_TIKHONOV_OFFLINE_DT"

    # Compute 2D image reprojection residual of final contact_b0 vs observed 2D nib & writing-plane residual
    R_cb0 = T_cam_B0[:3, :3]
    t_cb0 = T_cam_B0[:3, 3]
    for nr, tr in zip(nib_rows, out_traj_rows):
        cx = nr.get("contact_x_B0_mm")
        cy = nr.get("contact_y_B0_mm")
        cz = nr.get("contact_z_B0_mm")
        if cx is None or cy is None or cz is None:
            continue
        c_b0 = np.array([float(cx), float(cy), float(cz)], dtype=np.float64)
        obs_u, obs_v = nr.get("obs_u_px"), nr.get("obs_v_px")
        if obs_u is not None and obs_v is not None:
            p_cam = (R_cb0 @ c_b0 + t_cb0).reshape(1, 1, 3)
            uv_proj, _ = cv2.projectPoints(p_cam, np.zeros(3), np.zeros(3), K, dist)
            du = float(uv_proj[0, 0, 0]) - float(obs_u)
            dv = float(uv_proj[0, 0, 1]) - float(obs_v)
            nr["filtered_reproj_err_px"] = round(math.hypot(du, dv), 3)
        if int(nr["frame_id"]) in writing_fids and plane_n_b0 is not None and plane_d_b0 is not None:
            nr["plane_residual_mm"] = round(float(np.dot(plane_n_b0, c_b0) + float(plane_d_b0)), 3)


def _track_nib_in_frame(
    bgr: np.ndarray,
    gray: np.ndarray,
    bg_gray: np.ndarray,
    ink_mask: Optional[np.ndarray],
    reveal_map: Optional[np.ndarray],
    fid: int,
    p_collar_2d: np.ndarray,
    p_nom_2d: np.ndarray,
    prev_lat_mm: Optional[float] = None,
) -> Dict[str, Any]:
    """Track flexible dark bristle centerline from p_collar_2d down ~40 mm inside bounded ROI."""
    H_img, W_img = gray.shape
    vec_nom = p_nom_2d - p_collar_2d
    L_nom_px = float(np.linalg.norm(vec_nom))
    if not math.isfinite(L_nom_px) or L_nom_px < 12.0 or L_nom_px > 420.0:
        return {"status": "INVALID_PROJECTION", "spine": [], "obs_uv": None, "end_lat_mm": None}

    # Compute local skin mask & blurred darkness ONLY inside compact bounding box around collar..tip (50x faster!)
    pad = int(round(max(60.0, 0.75 * L_nom_px)))
    rx0 = max(0, int(min(p_collar_2d[0], p_nom_2d[0])) - pad)
    rx1 = min(W_img, int(max(p_collar_2d[0], p_nom_2d[0])) + pad)
    ry0 = max(0, int(min(p_collar_2d[1], p_nom_2d[1])) - pad)
    ry1 = min(H_img, int(max(p_collar_2d[1], p_nom_2d[1])) + pad)
    if rx1 <= rx0 or ry1 <= ry0:
        return {"status": "INVALID_PROJECTION", "spine": [], "obs_uv": None, "end_lat_mm": None}

    skin_roi = _is_skin_bgr(bgr[ry0:ry1, rx0:rx1])
    gray_sm = cv2.GaussianBlur(gray[ry0:ry1, rx0:rx1], (5, 5), 1.2).astype(np.float64)
    bg_roi = bg_gray[ry0:ry1, rx0:rx1].astype(np.float64)

    px_per_mm = L_nom_px / BRISTLE_LENGTH_MM
    u_ax = vec_nom / L_nom_px
    v_ax = np.array([-u_ax[1], u_ax[0]], dtype=np.float64)

    s_grid_mm = np.arange(0.0, 45.5, 2.0)
    lat_grid_mm = np.arange(-20.0, 20.5, 1.0)
    max_lat_step_mm = 3.2

    cur_lat_mm = 0.0
    spine_pts: List[Tuple[float, float]] = []
    ink_hits = 0
    misses_consec = 0

    for s_mm in s_grid_mm:
        if s_mm < 1.5:
            spine_pts.append((float(p_collar_2d[0]), float(p_collar_2d[1])))
            continue
        base = p_collar_2d + (s_mm * px_per_mm) * u_ax
        pts_slice = base[None, :] + (lat_grid_mm[:, None] * px_per_mm) * v_ax[None, :]
        xs = np.round(pts_slice[:, 0]).astype(np.int32) - rx0
        ys = np.round(pts_slice[:, 1]).astype(np.int32) - ry0
        inb = (xs >= 0) & (xs < (rx1 - rx0)) & (ys >= 0) & (ys < (ry1 - ry0))
        if np.sum(inb) < 5:
            break

        diff = np.zeros(len(lat_grid_mm), dtype=np.float64)
        valid_idx = np.where(inb)[0]
        vi_y, vi_x = ys[valid_idx], xs[valid_idx]
        d_raw = bg_roi[vi_y, vi_x] - gray_sm[vi_y, vi_x]
        g_raw = gray_sm[vi_y, vi_x]
        sk_raw = skin_roi[vi_y, vi_x]
        # Slightly softer threshold at tapered needle tip s_mm >= 26
        min_d = 17.0 if s_mm >= 26.0 else 26.0
        max_g = 132.0 if s_mm >= 26.0 else 118.0
        diff[valid_idx] = np.where((~sk_raw) & (g_raw <= max_g) & (d_raw >= min_d), d_raw, 0.0)

        win_lat = (5.5 if s_mm <= 8.0 else max_lat_step_mm)
        prior_center = (0.8 * cur_lat_mm + 0.2 * float(prev_lat_mm)) if (prev_lat_mm is not None and s_mm <= 10.0) else cur_lat_mm
        near_mask = np.abs(lat_grid_mm - prior_center) <= win_lat
        cand_scores = np.where(near_mask, diff, 0.0)
        peak = float(np.max(cand_scores))
        if peak < (18.0 if s_mm >= 26.0 else 28.0):
            misses_consec += 1
            # Bridge up to 2 weak specular slices on wet bristles so length does not collapse mid-bristle
            if misses_consec >= 3 and s_mm >= 14.0:
                break
            continue

        misses_consec = 0
        pk_i = int(np.argmax(cand_scores))
        # Sub-pixel parabolic peak refinement + intensity centroid blend
        sub_off = 0.0
        if 0 < pk_i < len(cand_scores) - 1:
            y0, y1, y2 = cand_scores[pk_i - 1], cand_scores[pk_i], cand_scores[pk_i + 1]
            denom_p = 2.0 * (y0 - 2.0 * y1 + y2)
            if abs(denom_p) > 1e-6:
                sub_off = float(np.clip((y0 - y2) / denom_p, -0.5, 0.5))
        ridge_mask = (np.abs(np.arange(len(lat_grid_mm)) - pk_i) <= 4) & (cand_scores >= 0.45 * peak)
        w_sum = float(np.sum(cand_scores[ridge_mask]))
        if w_sum <= 1e-6:
            continue
        cent_lat_mm = float(np.sum(lat_grid_mm[ridge_mask] * cand_scores[ridge_mask]) / w_sum)
        pk_lat_mm = float(lat_grid_mm[pk_i]) + sub_off
        new_lat_mm = 0.65 * cent_lat_mm + 0.35 * pk_lat_mm
        cur_lat_mm = 0.72 * new_lat_mm + 0.28 * cur_lat_mm
        px_pt = base + (cur_lat_mm * px_per_mm) * v_ax
        ix, iy = int(np.clip(round(px_pt[0]), 0, W_img - 1)), int(np.clip(round(px_pt[1]), 0, H_img - 1))

        in_final_ink = bool(ink_mask is not None and ink_mask[iy, ix] > 0)
        is_fresh_ink_now = False
        if in_final_ink and reveal_map is not None:
            rf = int(reveal_map[iy, ix])
            if rf >= 0 and abs(rf - fid) <= 5:
                is_fresh_ink_now = True

        spine_pts.append((float(px_pt[0]), float(px_pt[1])))
        if is_fresh_ink_now:
            ink_hits += 1

        if in_final_ink and not is_fresh_ink_now and s_mm >= 22.0 and ink_hits == 0:
            break

    if len(spine_pts) < 4:
        return {"status": "NIB_NOT_VISIBLE_OR_OCCLUDED", "spine": spine_pts, "obs_uv": None, "end_lat_mm": None}

    # Fuse active fresh ink wavefront cleanly around spine end (tight +-2f window, forward axial gate, Gaussian weights)
    end_uv = np.array(spine_pts[-1], dtype=np.float64)
    obs_uv = end_uv
    status = "NIB_TIP_OBSERVED_ON_CLEAN_BG"
    if ink_mask is not None and reveal_map is not None:
        rad_px = int(round(12.0 * px_per_mm))
        cx, cy = int(round(end_uv[0])), int(round(end_uv[1]))
        x0, x1 = max(0, cx - rad_px), min(W_img, cx + rad_px + 1)
        y0, y1 = max(0, cy - rad_px), min(H_img, cy + rad_px + 1)
        if x1 > x0 and y1 > y0:
            sub_r = reveal_map[y0:y1, x0:x1]
            fresh = (sub_r >= max(0, fid - 2)) & (sub_r <= fid + 2)
            if int(np.sum(fresh)) >= 10:
                fy, fx = np.where(fresh)
                cand_u = (x0 + fx).astype(np.float64)
                cand_v = (y0 + fy).astype(np.float64)
                # Forward axial filter: exclude already-painted ink near the collar/shaft
                axial_dist_px = (cand_u - p_collar_2d[0]) * u_ax[0] + (cand_v - p_collar_2d[1]) * u_ax[1]
                fwd = axial_dist_px >= 0.35 * L_nom_px
                if int(np.sum(fwd)) >= 8:
                    cand_u, cand_v = cand_u[fwd], cand_v[fwd]
                    d2_end = (cand_u - end_uv[0]) ** 2 + (cand_v - end_uv[1]) ** 2
                    sig2 = (7.0 * px_per_mm) ** 2
                    gw = np.exp(-0.5 * d2_end / max(1.0, sig2))
                    w_tot = float(np.sum(gw))
                    if w_tot > 1e-6:
                        fresh_uv = np.array([float(np.sum(gw * cand_u) / w_tot), float(np.sum(gw * cand_v) / w_tot)], dtype=np.float64)
                        if (
                            float(np.linalg.norm(fresh_uv - end_uv)) / max(1e-6, px_per_mm) <= 14.0
                            and float(np.linalg.norm(fresh_uv - p_collar_2d)) / max(1e-6, px_per_mm) <= 45.0
                        ):
                            obs_uv = 0.50 * end_uv + 0.50 * fresh_uv
                            status = "NIB_BEND_MERGED_WITH_INK_CONTACT_EST"

    # Compute visible length, lag wrt nominal tip, and signed bend angle
    diffs = np.linalg.norm(np.diff(np.asarray(spine_pts), axis=0), axis=1)
    vis_len_mm = float(np.sum(diffs) / max(1e-6, px_per_mm))
    tip_lag_mm = float(np.linalg.norm(obs_uv - p_nom_2d) / max(1e-6, px_per_mm))
    v_obs = obs_uv - p_collar_2d
    n_obs = float(np.linalg.norm(v_obs))
    if n_obs > 1e-6:
        cos_a = max(-1.0, min(1.0, float(np.dot(v_obs / n_obs, u_ax))))
        cross_z = float(u_ax[0] * (v_obs[1] / n_obs) - u_ax[1] * (v_obs[0] / n_obs))
        bend_deg = math.degrees(math.acos(cos_a)) * (1.0 if cross_z >= 0 else -1.0)
    else:
        bend_deg = 0.0

    return {
        "status": status,
        "spine": spine_pts,
        "obs_uv": (float(obs_uv[0]), float(obs_uv[1])),
        "vis_len_mm": round(vis_len_mm, 2),
        "tip_lag_mm": round(tip_lag_mm, 2),
        "bend_angle_deg": round(float(bend_deg), 2),
        "end_lat_mm": float(cur_lat_mm),
    }


def analyze_brush_nib_and_contact(
    run_dir: Path | str,
    video_path: Optional[Path | str] = None,
    pose_jsonl_path: Optional[Path | str] = None,
) -> Dict[str, Any]:
    """Track flexible brush nib spine, bend angle, and bounded 3D contact estimate across full video."""
    import av

    rdir = Path(run_dir).resolve()
    manifest = json.loads((rdir / "manifest.json").read_text("utf-8-sig"))
    se3_jsonl = Path(pose_jsonl_path) if pose_jsonl_path else (rdir / "se3_refined" / "trajectory_se3_rts.jsonl")
    if not se3_jsonl.is_file():
        se3_jsonl = rdir / "trajectory_diagnostic.jsonl"
    pose_rows = [json.loads(line) for line in se3_jsonl.open("r", encoding="utf-8") if line.strip()]
    pose_rows.sort(key=lambda r: int(r["frame_id"]))
    n_frames = len(pose_rows)

    vpath = Path(video_path) if video_path else Path(manifest["source"])
    if not vpath.is_file():
        raise FileNotFoundError(f"Video source not found: {vpath}")

    cal = json.loads((rdir / "configs" / "calibration_effective.json").read_text("utf-8-sig"))
    K = np.asarray(cal["camera_matrix"], dtype=np.float64)
    dist = np.asarray(cal["dist_coeffs"], dtype=np.float64)

    # Load existing ink_analysis artifacts if present
    ink_dir = rdir / "ink_analysis"
    ink_mask = None
    reveal_map = None
    plane_n_b0 = None
    plane_d_b0 = None
    writing_fids: set[int] = set()
    if (ink_dir / "ink_analysis_manifest.json").is_file():
        iman = json.loads((ink_dir / "ink_analysis_manifest.json").read_text("utf-8"))
        pl = iman.get("derived_writing_plane_b0") or {}
        if pl.get("normal") is not None and pl.get("d_mm") is not None:
            plane_n_b0 = np.asarray(pl["normal"], dtype=np.float64)
            plane_d_b0 = float(pl["d_mm"])
        if (ink_dir / "ink_mask_final.png").is_file():
            ink_mask = cv2.imdecode(np.fromfile(str(ink_dir / "ink_mask_final.png"), dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
        if (ink_dir / "writing_phases.csv").is_file():
            with (ink_dir / "writing_phases.csv").open("r", encoding="utf-8-sig") as f:
                for pr in csv.DictReader(f):
                    if pr.get("phase_label") in ("CONTACT_WRITING", "STROKE_PAUSE_OR_TRANSFER"):
                        writing_fids.add(int(pr["frame_id"]))

    # Compute clean start paper background (median f0..f19) & fast reveal proxy if needed
    early_bgrs: List[np.ndarray] = []
    c = av.open(str(vpath))
    for idx, frame in enumerate(c.decode(video=0)):
        if idx < min(20, n_frames):
            early_bgrs.append(frame.to_ndarray(format="bgr24"))
        else:
            break
    c.close()
    bg_gray = cv2.cvtColor(np.median(np.stack(early_bgrs, axis=0), axis=0).astype(np.uint8), cv2.COLOR_BGR2GRAY)

    # Reconstruct reveal_map on ink_mask pixels cleanly in one pass if ink_mask exists
    if ink_mask is not None and (ink_dir / "ink_reference_path.csv").is_file():
        ink_ys, ink_xs = np.where(ink_mask > 0)
        bg_vals = bg_gray[ink_ys, ink_xs].astype(np.int16)
        end_ref = max(writing_fids) if writing_fids else min(n_frames - 1, int(0.9 * n_frames))
        is_dark = np.zeros((end_ref + 1, len(ink_ys)), dtype=bool)
        c = av.open(str(vpath))
        for idx, frame in enumerate(c.decode(video=0)):
            if idx > end_ref:
                break
            g = cv2.cvtColor(frame.to_ndarray(format="bgr24"), cv2.COLOR_BGR2GRAY)
            is_dark[idx] = (bg_vals - g[ink_ys, ink_xs].astype(np.int16)) >= 40
        c.close()
        white_sm = ~is_dark
        rev_fids = np.zeros(len(ink_ys), dtype=np.int32)
        for j in range(0, len(ink_ys), 4096):
            sl = slice(j, j + 4096)
            wc = white_sm[:, sl]
            has_w = np.any(wc, axis=0)
            last_w = (wc.shape[0] - 1) - np.argmax(wc[::-1, :], axis=0)
            rev_fids[sl] = np.where(has_w, last_w + 1, 0)
        reveal_map = np.full(bg_gray.shape, -1, dtype=np.int32)
        reveal_map[ink_ys, ink_xs] = rev_fids

    ref_fid = int(manifest.get("reference_frame_id", 0))
    ref_r = pose_rows[ref_fid]
    T_cam_ref = np.eye(4, dtype=np.float64)
    T_cam_ref[:3, :3] = quat_to_R(float(ref_r["qx"]), float(ref_r["qy"]), float(ref_r["qz"]), float(ref_r["qw"]))
    T_cam_ref[:3, 3] = [float(ref_r["x_mm"]), float(ref_r["y_mm"]), float(ref_r["z_mm"])]
    T_B0_cam = se3_inv(T_cam_ref)

    out_dir = rdir / "nib_analysis"
    out_dir.mkdir(parents=True, exist_ok=True)

    write_prob_arr = _compute_writing_prob(n_frames, writing_fids, half_win=3)
    if writing_fids:
        wf_sorted = sorted(writing_fids)
        w0, w1 = wf_sorted[0], wf_sorted[-1]
        probe_list = [
            0 if bool(pose_rows[0].get("accepted_intrinsic")) else min(w0, max(0, w0 - 20)),
            max(0, w0 - 10),
            w0,
            w0 + int(0.25 * (w1 - w0)),
            w0 + int(0.50 * (w1 - w0)),
            w0 + int(0.75 * (w1 - w0)),
            w1,
            min(n_frames - 5, w1 + 15),
        ]
    else:
        probe_list = [int(round(q * (n_frames - 1))) for q in np.linspace(0.05, 0.90, 8)]
    probe_fids = set(f for f in probe_list if 0 <= f < n_frames)
    probe_crops: List[np.ndarray] = []

    nib_rows: List[Dict[str, Any]] = []
    out_traj_rows: List[Dict[str, Any]] = []
    prev_lat_mm: Optional[float] = None
    prev_contact_b0: Optional[np.ndarray] = None
    prev_fid: Optional[int] = None

    c = av.open(str(vpath))
    for idx, frame in enumerate(c.decode(video=0)):
        if idx >= n_frames:
            break
        r = pose_rows[idx]
        fid = int(r["frame_id"])
        acc = bool(r.get("accepted_intrinsic")) and str(r.get("pose_status", "")) in VALID_POSE_STATUSES

        rr_out = dict(r)
        if not acc:
            prev_lat_mm = None
            prev_contact_b0 = None
            prev_fid = None
            nib_rows.append({
                "frame_id": fid, "timestamp_s": r["timestamp_s"], "nib_status": "POSE_MISSING",
                "obs_u_px": None, "obs_v_px": None, "vis_len_mm": None, "tip_lag_mm": None, "bend_angle_deg": None,
                "contact_x_B0_mm": None, "contact_y_B0_mm": None, "contact_z_B0_mm": None,
                "contact_3d_deflection_mm": None, "contact_3d_source": "NONE",
            })
            out_traj_rows.append(rr_out)
            continue

        if prev_fid is not None and fid != prev_fid + 1:
            prev_lat_mm = None
            prev_contact_b0 = None

        bgr = frame.to_ndarray(format="bgr24")
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)

        R_cb = quat_to_R(float(r["qx"]), float(r["qy"]), float(r["qz"]), float(r["qw"]))
        t_cb = np.array([float(r["x_mm"]), float(r["y_mm"]), float(r["z_mm"])], dtype=np.float64)
        p_collar_cam = R_cb @ ASSUMED_COLLAR_LOCAL_MM + t_cb
        p_nom_cam = R_cb @ TIP_LOCAL_MM + t_cb
        uv_pair, _ = cv2.projectPoints(np.vstack([p_collar_cam, p_nom_cam]).reshape(-1, 1, 3), np.zeros(3), np.zeros(3), K, dist)
        uv_pair = uv_pair.reshape(-1, 2)
        p_collar_2d, p_nom_2d = uv_pair[0], uv_pair[1]

        res = _track_nib_in_frame(bgr, gray, bg_gray, ink_mask, reveal_map, fid, p_collar_2d, p_nom_2d, prev_lat_mm=prev_lat_mm)

        R_b0 = quat_to_R(float(r["qx_rel"]), float(r["qy_rel"]), float(r["qz_rel"]), float(r["qw_rel"]))
        t_b0 = np.array([float(r["x_rel_mm"]), float(r["y_rel_mm"]), float(r["z_rel_mm"])], dtype=np.float64)
        collar_b0 = R_b0 @ ASSUMED_COLLAR_LOCAL_MM + t_b0
        nom_tip_b0 = R_b0 @ TIP_LOCAL_MM + t_b0

        w_prob = float(write_prob_arr[idx]) if idx < len(write_prob_arr) else (1.0 if fid in writing_fids else 0.0)
        if res["obs_uv"] is not None:
            contact_b0, c_src = _ray_plane_or_sphere_3d(
                res["obs_uv"], K, dist, T_B0_cam, collar_b0, nom_tip_b0, plane_n_b0, plane_d_b0, w_prob, prev_contact_b0=prev_contact_b0
            )
            obs_u, obs_v = res["obs_uv"]
            prev_lat_mm = res.get("end_lat_mm")
            prev_contact_b0 = contact_b0.copy()
        else:
            contact_b0 = nom_tip_b0.copy()
            c_src = "FALLBACK_NOMINAL_TIP_WHEN_NIB_OCCLUDED"
            obs_u = obs_v = None
            prev_lat_mm = None
            prev_contact_b0 = None
        prev_fid = fid

        c_deflection_mm = float(np.linalg.norm(contact_b0 - nom_tip_b0))
        nib_rows.append({
            "frame_id": fid,
            "timestamp_s": r["timestamp_s"],
            "nib_status": res["status"],
            "obs_u_px": round(obs_u, 2) if obs_u is not None else None,
            "obs_v_px": round(obs_v, 2) if obs_v is not None else None,
            "vis_len_mm": res.get("vis_len_mm"),
            "tip_lag_mm": res.get("tip_lag_mm"),
            "bend_angle_deg": res.get("bend_angle_deg"),
            "contact_x_B0_mm": round(float(contact_b0[0]), 3),
            "contact_y_B0_mm": round(float(contact_b0[1]), 3),
            "contact_z_B0_mm": round(float(contact_b0[2]), 3),
            "contact_3d_deflection_mm": round(c_deflection_mm, 3),
            "contact_3d_source": c_src,
        })
        rr_out["contact_x_B0_mm"] = float(contact_b0[0])
        rr_out["contact_y_B0_mm"] = float(contact_b0[1])
        rr_out["contact_z_B0_mm"] = float(contact_b0[2])
        rr_out["contact_status"] = res["status"]
        rr_out["contact_3d_source"] = f"DERIVED_NIB_{c_src}"
        out_traj_rows.append(rr_out)

        if fid in probe_fids:
            vis = bgr.copy()
            cv2.line(vis, (int(round(p_collar_2d[0])), int(round(p_collar_2d[1]))), (int(round(p_nom_2d[0])), int(round(p_nom_2d[1]))), (0, 255, 0), 2, cv2.LINE_AA)
            cv2.circle(vis, (int(round(p_nom_2d[0])), int(round(p_nom_2d[1]))), 6, (0, 255, 0), -1)
            cv2.circle(vis, (int(round(p_collar_2d[0])), int(round(p_collar_2d[1]))), 6, (255, 255, 0), -1)
            for k_s in range(1, len(res["spine"])):
                sp0 = (int(round(res["spine"][k_s - 1][0])), int(round(res["spine"][k_s - 1][1])))
                sp1 = (int(round(res["spine"][k_s][0])), int(round(res["spine"][k_s][1])))
                cv2.line(vis, sp0, sp1, (0, 165, 255), 3, cv2.LINE_AA)
            if obs_u is not None and obs_v is not None:
                cv2.circle(vis, (int(round(obs_u)), int(round(obs_v))), 7, (0, 0, 255), -1)
            H_i, W_i = vis.shape[:2]
            cx = int(np.clip(0.5 * (p_collar_2d[0] + p_nom_2d[0]), 210, W_i - 210))
            cy = int(np.clip(0.5 * (p_collar_2d[1] + p_nom_2d[1]), 170, H_i - 170))
            crop = vis[cy - 170 : cy + 170, cx - 210 : cx + 210].copy()
            lbl = f"f{fid} | bend={res.get('bend_angle_deg', '?')}deg lag={res.get('tip_lag_mm', '?')}mm"
            cv2.putText(crop, lbl, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 3, cv2.LINE_AA)
            cv2.putText(crop, lbl, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (20, 20, 20), 1, cv2.LINE_AA)
            probe_crops.append(crop)

    c.close()

    # Segment-local OFFLINE delta_t-aware Huber + Tikhonov filter on flexible deflection vector
    _filter_contact_deflection_tikhonov_offline(
        out_traj_rows, nib_rows, K=K, dist=dist, T_cam_B0=T_cam_ref,
        plane_n_b0=plane_n_b0, plane_d_b0=plane_d_b0, writing_fids=writing_fids, max_reach_mm=44.0,
    )

    # Persist CSV, JSONL, XLSX, summary report & visualizations
    nib_cols: List[str] = []
    seen_nk = set()
    for nr in nib_rows:
        for k in nr.keys():
            if k not in seen_nk:
                seen_nk.add(k)
                nib_cols.append(k)
    with (out_dir / "brush_nib_trajectory.csv").open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=nib_cols, extrasaction="ignore")
        w.writeheader()
        w.writerows(nib_rows)

    with (out_dir / "trajectory_with_nib_contact.jsonl").open("w", encoding="utf-8") as f:
        for row_t in out_traj_rows:
            clean = {k: (None if isinstance(v, float) and not math.isfinite(v) else v) for k, v in row_t.items()}
            f.write(json.dumps(clean, ensure_ascii=False) + "\n")

    nib_manifest = dict(manifest)
    nib_manifest.update(
        optimization_stage="DERIVED_SE3_RTS_WITH_NIB_CONTACT_ESTIMATE",
        trajectory_kind="DERIVED_FISHER_SE3_RTS_WITH_FLEXIBLE_NIB_CONTACT",
    )
    export_trajectory_excel(out_dir / "nib_trajectory_with_contact.xlsx", out_traj_rows, nib_manifest)
    # Also write side-by-side CONTACT_ESTIMATE flat CSV easily opened directly by SimulatorData / CurveBuilder
    cols_t: List[str] = []
    seen_c = set()
    for row_t in out_traj_rows:
        for k in row_t.keys():
            if k not in seen_c:
                seen_c.add(k)
                cols_t.append(k)
    with (out_dir / "trajectory_with_nib_contact.csv").open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols_t, extrasaction="ignore")
        w.writeheader()
        w.writerows(out_traj_rows)

    if probe_crops:
        while len(probe_crops) < 8:
            probe_crops.append(np.zeros_like(probe_crops[0]))
        grid = np.vstack([np.hstack(probe_crops[:4]), np.hstack(probe_crops[4:8])])
        cv2.putText(grid, "Green=Nominal(-88mm) | Orange=Observed Bristle Spine | Red=Contact/Nib Tip Est", (14, grid.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.imencode(".png", grid)[1].tofile(str(out_dir / "nib_tracking_montage.png"))

    obs_rows = [r for r in nib_rows if r["nib_status"] in ("NIB_TIP_OBSERVED_ON_CLEAN_BG", "NIB_BEND_MERGED_WITH_INK_CONTACT_EST")]
    lags = [r["tip_lag_mm"] for r in obs_rows if r["tip_lag_mm"] is not None]
    bends = [abs(r["bend_angle_deg"]) for r in obs_rows if r["bend_angle_deg"] is not None]
    defs3 = [r["contact_3d_deflection_mm"] for r in obs_rows if r["contact_3d_deflection_mm"] is not None]

    # Plot deflection time series
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 7), dpi=130, sharex=True)
    fids_p = [r["frame_id"] for r in nib_rows]
    bends_p = [r["bend_angle_deg"] if r["bend_angle_deg"] is not None else math.nan for r in nib_rows]
    lags_p = [r["tip_lag_mm"] if r["tip_lag_mm"] is not None else math.nan for r in nib_rows]
    z_nom_p = [r.get("nominal_tip_z_B0_mm") if r.get("accepted_intrinsic") and r.get("nominal_tip_z_B0_mm") is not None else math.nan for r in out_traj_rows]
    z_con_p = [r.get("contact_z_B0_mm") if r.get("contact_z_B0_mm") is not None else math.nan for r in out_traj_rows]

    ax1.plot(fids_p, bends_p, color="darkorange", lw=1.2, label="Bend Angle (deg)")
    ax1.set_ylabel("Nib Bend (deg)", color="darkorange")
    ax1_r = ax1.twinx()
    ax1_r.plot(fids_p, lags_p, color="crimson", lw=1.1, alpha=0.85, label="2D Tip Lag vs -88mm (mm eq)")
    ax1_r.set_ylabel("Tip Lag (mm eq)", color="crimson")
    ax1.set_title("Brush Soft-Bristle Deflection & Observed Contact Lag vs Rigid Nominal Tip (-88mm)")
    ax1.grid(alpha=0.3)

    ax2.plot(fids_p, z_nom_p, "g-", lw=1.3, label="Rigid Nominal Tip Z_B0 (-88mm)")
    ax2.plot(fids_p, z_con_p, "r--", lw=1.3, label="Contact Estimate Z_B0 (Flex Nib)")
    ax2.set_xlabel("Frame ID"); ax2.set_ylabel("Z_B0 (mm)")
    ax2.grid(alpha=0.3); ax2.legend()
    plt.tight_layout()
    plt.savefig(str(out_dir / "nib_deflection_chart.png"))
    plt.close(fig)

    reprojs_filt = [r["filtered_reproj_err_px"] for r in obs_rows if r.get("filtered_reproj_err_px") is not None]
    plane_res = [r["plane_residual_mm"] for r in obs_rows if r.get("plane_residual_mm") is not None]

    summary = {
        "run_dir": str(rdir),
        "total_frames": n_frames,
        "observed_nib_frames": len(obs_rows),
        "air_or_clean_bg_frames": sum(r["nib_status"] == "NIB_TIP_OBSERVED_ON_CLEAN_BG" for r in nib_rows),
        "ink_merged_contact_est_frames": sum(r["nib_status"] == "NIB_BEND_MERGED_WITH_INK_CONTACT_EST" for r in nib_rows),
        "contact_filter_method": "OFFLINE_WHOLE_SEGMENT_DELTA_T_HUBER_TIKHONOV",
        "contact_filter_causality": "OFFLINE_USES_FUTURE_FRAMES",
        "model_assumptions": "UNCONFIRMED_MODEL_ASSUMPTIONS(collar=-48mm, bristle_sphere=40mm, reach_cap=44mm)",
        "tip_lag_mm_p50": round(float(np.median(lags)), 2) if lags else None,
        "tip_lag_mm_p95": round(float(np.percentile(lags, 95)), 2) if lags else None,
        "abs_bend_deg_p50": round(float(np.median(bends)), 2) if bends else None,
        "abs_bend_deg_p95": round(float(np.percentile(bends, 95)), 2) if bends else None,
        "contact_3d_deflection_p50_mm": round(float(np.median(defs3)), 2) if defs3 else None,
        "contact_3d_deflection_p95_mm": round(float(np.percentile(defs3, 95)), 2) if defs3 else None,
        "filtered_reproj_err_px_p50": round(float(np.median(reprojs_filt)), 3) if reprojs_filt else None,
        "filtered_reproj_err_px_p95": round(float(np.percentile(reprojs_filt, 95)), 3) if reprojs_filt else None,
        "writing_plane_residual_mm_p50": round(float(np.median(np.abs(plane_res))), 3) if plane_res else None,
        "writing_plane_residual_mm_rms": round(float(np.sqrt(np.mean(np.square(plane_res)))), 3) if plane_res else None,
        "files": {
            "brush_nib_trajectory_csv": str(out_dir / "brush_nib_trajectory.csv"),
            "trajectory_with_nib_contact_csv": str(out_dir / "trajectory_with_nib_contact.csv"),
            "nib_tracking_montage_png": str(out_dir / "nib_tracking_montage.png"),
            "nib_deflection_chart_png": str(out_dir / "nib_deflection_chart.png"),
        },
        "note": "DERIVED_NIB_CONTACT_ESTIMATE strictly separate from MEASURED_BODY B0 & rigid TCP -50mm.",
    }
    (out_dir / "brush_nib_report.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    return summary
