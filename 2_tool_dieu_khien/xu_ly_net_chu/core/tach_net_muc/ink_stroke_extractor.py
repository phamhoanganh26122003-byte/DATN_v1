"""Fresh ink segmentation, temporal reveal ordering, skeleton/DT path extraction, and writing-phase analysis.

Maintains strict separation between:
- MEASURED_BODY / DERIVED_SE3_RTS (6DOF rigid marker trajectory)
- INK_REFERENCE_PATH (derived 2D/3D calligraphy path extracted from newly deposited ink)
- INK_AND_WRITING_PHASES (APPROACH / CONTACT_WRITING / LIFT_OR_TRANSFER / INK_IDLE)
Never alters raw trajectory measurements or snaps marker coordinates to the ink skeleton.
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
from scipy.interpolate import CubicSpline

from ..do_the_but_tu_video.b0_reference import TIP_LOCAL_MM
from ..do_the_but_tu_video.se3_refinement import se3_inv


def _is_skin_bgr(bgr: np.ndarray) -> np.ndarray:
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    ycrcb = cv2.cvtColor(bgr, cv2.COLOR_BGR2YCrCb)
    h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    cr, cb = ycrcb[:, :, 1], ycrcb[:, :, 2]
    return (
        ((h <= 25) | (h >= 160))
        & (s >= 35)
        & (v >= 45)
        & (cr >= 133)
        & (cr <= 180)
        & (cb >= 75)
        & (cb <= 135)
    )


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


def _prune_spurs(skel_u8: np.ndarray, dist_map: np.ndarray, max_spur_px: int = 26) -> np.ndarray:
    """Prune short spurious skeleton hair/edge twigs that sit inside thick stroke radius without trimming main ends."""
    sk = (skel_u8 > 0).astype(np.uint8)
    h, w = sk.shape
    offs = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]

    def _nbrs(y: int, x: int) -> List[Tuple[int, int]]:
        out = []
        for dy, dx in offs:
            ny, nx = y + dy, x + dx
            if 0 <= ny < h and 0 <= nx < w and sk[ny, nx]:
                out.append((ny, nx))
        return out

    ys, xs = np.where(sk > 0)
    endpoints = [(int(y), int(x)) for y, x in zip(ys, xs) if len(_nbrs(int(y), int(x))) == 1]
    for ey, ex in endpoints:
        if not sk[ey, ex]:
            continue
        chain = [(ey, ex)]
        cur = (ey, ex)
        prev = None
        hit_junction = False
        while len(chain) <= max_spur_px:
            nbs = [p for p in _nbrs(*cur) if p != prev]
            if len(nbs) == 0:
                break
            if len(nbs) > 1:
                hit_junction = True
                break
            nxt = nbs[0]
            # Check degree of nxt in full skeleton
            if len(_nbrs(*nxt)) >= 3:
                hit_junction = True
                break
            chain.append(nxt)
            prev, cur = cur, nxt
        # Only remove if it connects back to a junction within max_spur_px AND length <= ~1.6 * local stroke radius
        if hit_junction and len(chain) >= 2:
            j_pt = cur
            local_rad = float(dist_map[j_pt[0], j_pt[1]])
            if len(chain) <= max(18.0, 1.65 * local_rad):
                for py, px in chain:
                    sk[py, px] = 0
    return (sk * 255).astype(np.uint8)


def _trace_ordered_skeleton_paths(
    skel_u8: np.ndarray,
    reveal_map: np.ndarray,
    dist_map: np.ndarray,
) -> Tuple[List[List[Tuple[int, int]]], List[Tuple[int, int]], List[Tuple[int, int]]]:
    """Decompose skeleton into chains ordered chronologically by median permanent ink reveal frame."""
    sk = (skel_u8 > 0).astype(np.uint8)
    h, w = sk.shape
    offs = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]

    def _nbrs(y: int, x: int) -> List[Tuple[int, int]]:
        return [(y + dy, x + dx) for dy, dx in offs if 0 <= y + dy < h and 0 <= x + dx < w and sk[y + dy, x + dx]]

    ys, xs = np.where(sk > 0)
    nodes = [(int(y), int(x)) for y, x in zip(ys, xs)]
    deg = {pt: len(_nbrs(*pt)) for pt in nodes}
    endpoints = [pt for pt, d in deg.items() if d == 1]
    junctions = [pt for pt, d in deg.items() if d >= 3]
    special = set(endpoints) | set(junctions)

    visited_edges: set[Tuple[Tuple[int, int], Tuple[int, int]]] = set()
    chains: List[List[Tuple[int, int]]] = []

    def _edge_key(a: Tuple[int, int], b: Tuple[int, int]) -> Tuple[Tuple[int, int], Tuple[int, int]]:
        return (a, b) if a <= b else (b, a)

    # First trace edges starting from endpoints and junctions
    for start in sorted(special):
        for nb in _nbrs(*start):
            ek = _edge_key(start, nb)
            if ek in visited_edges:
                continue
            visited_edges.add(ek)
            chain = [start, nb]
            prev, cur = start, nb
            while cur not in special:
                nxt_cands = [p for p in _nbrs(*cur) if p != prev and _edge_key(cur, p) not in visited_edges]
                if not nxt_cands:
                    break
                nxt = nxt_cands[0]
                visited_edges.add(_edge_key(cur, nxt))
                chain.append(nxt)
                prev, cur = cur, nxt
            chains.append(chain)

    # Trace any remaining pure closed loops
    for pt in nodes:
        for nb in _nbrs(*pt):
            ek = _edge_key(pt, nb)
            if ek in visited_edges:
                continue
            visited_edges.add(ek)
            chain = [pt, nb]
            prev, cur = pt, nb
            while True:
                nxt_cands = [p for p in _nbrs(*cur) if p != prev and _edge_key(cur, p) not in visited_edges]
                if not nxt_cands:
                    break
                nxt = nxt_cands[0]
                visited_edges.add(_edge_key(cur, nxt))
                chain.append(nxt)
                prev, cur = cur, nxt
            chains.append(chain)

    # Orient each chain forward in time using smoothed local reveal frame around start vs end
    def _chain_time_info(ch: List[Tuple[int, int]]) -> Tuple[float, float, float]:
        revs = [float(reveal_map[y, x]) for (y, x) in ch if reveal_map[y, x] >= 0]
        if not revs:
            return (1e9, 1e9, 1e9)
        n_edge = max(1, min(12, len(revs) // 4))
        t_start = float(np.median(revs[:n_edge]))
        t_end = float(np.median(revs[-n_edge:]))
        return (float(np.median(revs)), t_start, t_end)

    oriented_chains: List[Tuple[float, List[Tuple[int, int]]]] = []
    for ch in chains:
        t_med, t_s, t_e = _chain_time_info(ch)
        if t_e < t_s:
            ch = list(reversed(ch))
        oriented_chains.append((t_med, ch))
    oriented_chains.sort(key=lambda item: item[0])

    # First ignore tiny <6 px inter-junction cluster bridges, then stitch any chain endpoints
    # whose cluster node only connects two surviving chains (fake deg>=3 caused by 2x2 junction blob)
    real_chains: List[List[Tuple[int, int]]] = [list(ch) for (_, ch) in oriented_chains if len(ch) >= 6]

    def _dist(a: Tuple[int, int], b: Tuple[int, int]) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1])

    # Merge pairs of chains whose closest endpoints are within <=16 px AND no 3rd chain endpoint sits within <=16 px
    merged = True
    while merged and len(real_chains) > 1:
        merged = False
        for i in range(len(real_chains)):
            ci = real_chains[i]
            for end_i_idx, pt_i in ((0, ci[0]), (-1, ci[-1])):
                matches: List[Tuple[float, int, int]] = []
                for j in range(len(real_chains)):
                    if j == i:
                        continue
                    cj = real_chains[j]
                    for end_j_idx, pt_j in ((0, cj[0]), (-1, cj[-1])):
                        d = _dist(pt_i, pt_j)
                        if d <= 16.0:
                            matches.append((d, j, end_j_idx))
                if len(matches) == 1:
                    _, j, end_j_idx = matches[0]
                    cj = real_chains[j]
                    # Concatenate ci and cj cleanly at (pt_i, pt_j)
                    left = list(reversed(ci)) if end_i_idx == 0 else list(ci)
                    right = list(cj) if end_j_idx == 0 else list(reversed(cj))
                    combined = left + (right[1:] if _dist(left[-1], right[0]) < 2.0 else right)
                    # Orient forward in time again
                    _, ts, te = _chain_time_info(combined)
                    if te < ts:
                        combined = list(reversed(combined))
                    lo, hi = min(i, j), max(i, j)
                    real_chains = [real_chains[k] for k in range(len(real_chains)) if k not in (lo, hi)]
                    real_chains.append(combined)
                    merged = True
                    break
            if merged:
                break

    ordered_with_time = sorted(((_chain_time_info(ch)[0], ch) for ch in real_chains), key=lambda x: x[0])
    ordered_paths = [ch for (_, ch) in ordered_with_time]
    return ordered_paths, endpoints, junctions


def _sample_polyline_uniform(pts_uv: np.ndarray, step_px: float = 3.0) -> np.ndarray:
    if len(pts_uv) < 2:
        return pts_uv.copy()
    diffs = np.linalg.norm(np.diff(pts_uv, axis=0), axis=1)
    s = np.r_[0.0, np.cumsum(diffs)]
    total = float(s[-1])
    if total < 1e-6:
        return pts_uv[:1].copy()
    n_out = max(4, int(round(total / step_px)) + 1)
    s_new = np.linspace(0.0, total, n_out)
    u = np.interp(s_new, s, pts_uv[:, 0])
    v = np.interp(s_new, s, pts_uv[:, 1])
    return np.column_stack([u, v])


def _fit_smooth_2d_cubic_c2(pts_uv: np.ndarray, reg_lambda: float = 12.0, n_samples_out: int = 250) -> np.ndarray:
    """Fit chord-length parameterized smooth Cubic C2 spline through ordered 2D stroke pixels."""
    if len(pts_uv) < 6:
        return pts_uv.copy()
    # First decimate slightly along arc length (~8 px) before fitting penalized/natural spline
    resamp = _sample_polyline_uniform(pts_uv, step_px=7.0)
    if len(resamp) < 6:
        resamp = pts_uv.copy()
    diffs = np.linalg.norm(np.diff(resamp, axis=0), axis=1)
    s = np.r_[0.0, np.cumsum(diffs)]
    total = max(1e-6, float(s[-1]))
    u_norm = s / total
    # Strictly increasing safeguard
    keep = np.r_[True, np.diff(u_norm) > 1e-7]
    u_norm = u_norm[keep]
    resamp = resamp[keep]
    if len(resamp) < 4:
        return resamp

    # Regularized second-difference smoothing (whittaker / discrete cubic penalty) -> natural CubicSpline
    n = len(resamp)
    if n >= 6:
        D2 = np.diff(np.eye(n), n=2, axis=0)
        A = np.eye(n) + reg_lambda * (D2.T @ D2)
        # Anchor start & end points more tightly
        A[0, 0] += 8.0
        A[-1, -1] += 8.0
        rhs_u = resamp[:, 0].copy(); rhs_u[0] += 8.0 * resamp[0, 0]; rhs_u[-1] += 8.0 * resamp[-1, 0]
        rhs_v = resamp[:, 1].copy(); rhs_v[0] += 8.0 * resamp[0, 1]; rhs_v[-1] += 8.0 * resamp[-1, 1]
        u_sm = np.linalg.solve(A, rhs_u)
        v_sm = np.linalg.solve(A, rhs_v)
    else:
        u_sm, v_sm = resamp[:, 0], resamp[:, 1]

    cs_u = CubicSpline(u_norm, u_sm, bc_type="natural")
    cs_v = CubicSpline(u_norm, v_sm, bc_type="natural")
    u_eval = np.linspace(0.0, 1.0, max(n_samples_out, len(resamp) * 3))
    return np.column_stack([cs_u(u_eval), cs_v(u_eval)])


def _fit_writing_plane_b0(pts_b0: np.ndarray) -> Tuple[Optional[np.ndarray], Optional[float], float]:
    """Fit least-squares writing plane n . X + d = 0 in B0 coordinates using SVD; return (normal, d, rms_mm)."""
    if len(pts_b0) < 10:
        return None, None, math.nan
    ctr = np.mean(pts_b0, axis=0)
    centered = pts_b0 - ctr
    _, _, vt = np.linalg.svd(centered, full_matrices=False)
    normal = vt[-1]
    normal = normal / max(1e-12, float(np.linalg.norm(normal)))
    if normal[2] < 0:
        normal = -normal
    d = -float(np.dot(normal, ctr))
    signed = pts_b0 @ normal + d
    # Robust 1-step IRLS trim of outliers > 2.5 * MAD
    mad = max(0.5, float(np.median(np.abs(signed - np.median(signed)))))
    inliers = np.abs(signed) <= 3.0 * mad
    if np.sum(inliers) >= 10:
        ctr = np.mean(pts_b0[inliers], axis=0)
        _, _, vt = np.linalg.svd(pts_b0[inliers] - ctr, full_matrices=False)
        normal = vt[-1] / max(1e-12, float(np.linalg.norm(vt[-1])))
        if normal[2] < 0:
            normal = -normal
        d = -float(np.dot(normal, ctr))
        signed = pts_b0 @ normal + d
    rms = float(np.sqrt(np.mean(signed ** 2)))
    return normal, d, rms


def extract_ink_and_phases(
    run_dir: Path | str,
    video_path: Optional[Path | str] = None,
    pose_jsonl_path: Optional[Path | str] = None,
) -> Dict[str, Any]:
    """Extract fresh ink strokes, reveal timestamps, width, skeleton/C2 INK_REFERENCE_PATH, and writing phases."""
    import av

    rdir = Path(run_dir).resolve()
    manifest = json.loads((rdir / "manifest.json").read_text("utf-8-sig"))
    se3_jsonl = Path(pose_jsonl_path) if pose_jsonl_path else (rdir / "se3_refined" / "trajectory_se3_rts.jsonl")
    if not se3_jsonl.is_file():
        se3_jsonl = rdir / "trajectory_diagnostic.jsonl"
    pose_rows = [json.loads(line) for line in se3_jsonl.open("r", encoding="utf-8") if line.strip()]
    pose_rows.sort(key=lambda r: int(r["frame_id"]))

    vpath = Path(video_path) if video_path else Path(manifest["source"])
    if not vpath.is_file():
        raise FileNotFoundError(f"Video source not found: {vpath}")

    cal_p = rdir / "configs" / "calibration_effective.json"
    cal = json.loads(cal_p.read_text("utf-8-sig"))
    K = np.asarray(cal["camera_matrix"], dtype=np.float64)
    dist = np.asarray(cal["dist_coeffs"], dtype=np.float64)

    n_frames = len(pose_rows)
    ref_fid = int(manifest.get("reference_frame_id", 0))
    ref_row = pose_rows[ref_fid]
    from ..do_the_but_tu_video.b0_reference import quat_to_R

    T_cam_ref = np.eye(4, dtype=np.float64)
    T_cam_ref[:3, :3] = quat_to_R(float(ref_row["qx"]), float(ref_row["qy"]), float(ref_row["qz"]), float(ref_row["qw"]))
    T_cam_ref[:3, 3] = [float(ref_row["x_mm"]), float(ref_row["y_mm"]), float(ref_row["z_mm"])]

    # Step 1: Collect early frames [0..20] and tail window [int(0.84*N)..min(N-5, int(0.95*N))] for clean final paper
    early_ids = set(range(0, min(20, n_frames)))
    tail_start = max(25, int(round(0.84 * n_frames)))
    tail_end = max(tail_start + 5, min(n_frames - 4, int(round(0.95 * n_frames))))
    tail_ids = set(range(tail_start, tail_end + 1))

    early_bgrs: List[np.ndarray] = []
    tail_bgrs: Dict[int, np.ndarray] = {}
    c = av.open(str(vpath))
    for idx, frame in enumerate(c.decode(video=0)):
        if idx in early_ids:
            early_bgrs.append(frame.to_ndarray(format="bgr24"))
        elif idx in tail_ids:
            tail_bgrs[idx] = frame.to_ndarray(format="bgr24")
        if idx > tail_end:
            break
    c.close()

    bg_bgr = np.median(np.stack(early_bgrs, axis=0), axis=0).astype(np.uint8)
    bg_gray = cv2.cvtColor(bg_bgr, cv2.COLOR_BGR2GRAY)
    H_img, W_img = bg_gray.shape

    # Detect white paper polygon (largest bright low-sat region in lower/mid frame).
    # Primary strict threshold (V > 125, S < 55) preserves exact behavior on warm/neutral sessions;
    # fallback relaxes saturation (S < 95, then Otsu + S < 110) for cool-white LED white balance (e.g. S ~ 60-70).
    hsv_bg = cv2.cvtColor(bg_bgr, cv2.COLOR_BGR2HSV)

    def _find_paper_component(mask_u8: np.ndarray) -> Tuple[int, np.ndarray]:
        m_clean = cv2.morphologyEx(mask_u8, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
        m_clean = cv2.morphologyEx(m_clean, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
        n_pl_, pl_lbl_, pl_st_, pl_ctr_ = cv2.connectedComponentsWithStats(m_clean)
        best_id, best_a = -1, 0
        for lid in range(1, n_pl_):
            area = int(pl_st_[lid, cv2.CC_STAT_AREA])
            if area > 50000 and pl_ctr_[lid][1] > 0.30 * H_img and area > best_a:
                best_a = area
                best_id = lid
        return best_id, pl_lbl_

    cand_masks = [
        ((hsv_bg[:, :, 2] > 125) & (hsv_bg[:, :, 1] < 55)).astype(np.uint8) * 255,
        ((hsv_bg[:, :, 2] > 125) & (hsv_bg[:, :, 1] < 95)).astype(np.uint8) * 255,
    ]
    _, otsu_bin = cv2.threshold(cv2.GaussianBlur(bg_gray, (7, 7), 0), 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    cand_masks.append(((otsu_bin > 0) & (hsv_bg[:, :, 1] < 110)).astype(np.uint8) * 255)

    best_pl, pl_lbl = -1, np.zeros((H_img, W_img), dtype=np.int32)
    for cmask in cand_masks:
        best_pl, pl_lbl = _find_paper_component(cmask)
        if best_pl >= 0:
            break
    if best_pl < 0:
        raise RuntimeError("Could not detect white paper sheet region.")
    paper_mask = (pl_lbl == best_pl).astype(np.uint8)
    paper_inner = cv2.erode(paper_mask, np.ones((35, 35), np.uint8), iterations=1) > 0

    # Guard against videos where the writer lifts/removes the A4 sheet before the fixed [0.84*N..0.95*N] tail window:
    # if >= 5 frames in tail_bgrs still show the white sheet (>= 70% bright inside paper_inner), keep tail_bgrs untouched.
    # Otherwise scan backward to find the last clean flat-sheet frames before sheet removal.
    tail_with_sheet = [
        fid for fid, bgr in tail_bgrs.items()
        if float((cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)[paper_inner] > 125).mean()) >= 0.70
    ]
    if len(tail_with_sheet) < 5:
        pm_deep = cv2.erode(paper_inner.astype(np.uint8), np.ones((81, 81), np.uint8), iterations=1) > 0
        paper_border = paper_inner & (~pm_deep)
        if not np.any(paper_border):
            paper_border = paper_inner
        scan_lo = max(25, int(round(0.45 * n_frames)))
        flat_frames: List[Tuple[int, np.ndarray]] = []
        c2 = av.open(str(vpath))
        for idx2, fr2 in enumerate(c2.decode(video=0)):
            if idx2 < scan_lo:
                continue
            if idx2 > tail_end:
                break
            bgr2 = fr2.to_ndarray(format="bgr24")
            g2 = cv2.cvtColor(bgr2, cv2.COLOR_BGR2GRAY)
            bright_f = float((g2[paper_inner] > 125).mean())
            border_m = float((np.abs(g2[paper_border].astype(np.int16) - bg_gray[paper_border].astype(np.int16)) < 25).mean())
            if bright_f >= 0.80 and border_m >= 0.90:
                flat_frames.append((idx2, bgr2))
        c2.close()
        if flat_frames:
            # Take the latest clean flat-sheet window (up to 35 frames right before the sheet was lifted)
            tail_bgrs = {fid: bgr for fid, bgr in flat_frames[-35:]}

    # Pick cleanest late frames where tip is furthest left / highest Z_B0 and minimal brush+skin inside paper center
    # Specifically rank late frames with small tip_in_central_paper or high tip_Z_B0 and low skin
    late_scores = []
    for fid in sorted(tail_bgrs):
        bgr = tail_bgrs[fid]
        r = pose_rows[fid]
        tip_z = float(r.get("nominal_tip_z_B0_mm") or r.get("tip_z_rel_mm") or -999.0) if r.get("accepted_intrinsic") else -999.0
        # Penalize if brush tip or marker sits inside central 60% of paper bbox
        skin_px = int((_is_skin_bgr(bgr) & paper_inner).sum())
        tip_penalty = 0
        if r.get("accepted_intrinsic") and r.get("tip_x_cam_mm") is not None:
            p3 = np.array([[[r["tip_x_cam_mm"], r["tip_y_cam_mm"], r["tip_z_cam_mm"]]]], dtype=np.float64)
            uv, _ = cv2.projectPoints(p3, np.zeros(3), np.zeros(3), K, dist)
            tu, tv = float(uv[0, 0, 0]), float(uv[0, 0, 1])
            if 0 <= int(tv) < H_img and 0 <= int(tu) < W_img and paper_inner[int(tv), int(tu)]:
                tip_penalty = 1
        late_scores.append((tip_penalty, -tip_z, skin_px, fid))
    late_scores.sort()
    # Pick spread clean late frames (e.g. up to 9 best unobscured frames across tail window) and take 85th percentile
    # gray / BGR so any hovering moving brush tip is erased while stationary black calligraphy ink persists cleanly!
    picked_late_fids = [it[3] for it in late_scores[: min(9, len(late_scores))]]
    tail_stack_bgr = np.stack([tail_bgrs[f] for f in picked_late_fids], axis=0)
    final_bgr = np.median(tail_stack_bgr, axis=0).astype(np.uint8)
    # Pixel-wise 85th percentile grayscale keeps paper white wherever ANY clean late frame saw white paper -> erases moving brush!
    tail_stack_gray = np.stack([cv2.cvtColor(tail_bgrs[f], cv2.COLOR_BGR2GRAY) for f in picked_late_fids], axis=0)
    final_gray = np.percentile(tail_stack_gray, 85, axis=0).astype(np.uint8)

    # Dilate skin mask by 45 px so resting finger shadows/nails at paper borders NEVER become false ink!
    skin_late = _is_skin_bgr(final_bgr).astype(np.uint8)
    skin_halo = cv2.dilate(skin_late, np.ones((91, 91), np.uint8)) > 0

    diff_final = bg_gray.astype(np.int16) - final_gray.astype(np.int16)
    # Require strong darkening (diff >= 58) and genuinely dark ink intensity (<= 88) to exclude soft hand shadows
    raw_ink = paper_inner & (~skin_halo) & (diff_final >= 58) & (final_gray <= 88)
    raw_ink = cv2.morphologyEx(raw_ink.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)) > 0

    n_cc, cc_lbl, cc_st, _ = cv2.connectedComponentsWithStats(raw_ink.astype(np.uint8))
    final_ink_mask = np.zeros_like(paper_mask, dtype=np.uint8)
    kept_components = []
    for cid in range(1, n_cc):
        area = int(cc_st[cid, cv2.CC_STAT_AREA])
        # Keep true calligraphy ink strokes (area >= 900 px and genuinely dark median interior <= 90)
        if area >= 900:
            comp = cc_lbl == cid
            med_gray = float(np.median(final_gray[comp]))
            if med_gray <= 90.0:
                final_ink_mask[comp] = 255
                kept_components.append({"component_id": cid, "area_px": area, "median_gray": round(med_gray, 1)})

    # Fill small dry-bristle streak pinholes (<1200 px) inside thick calligraphy strokes while keeping true letter bowls intact
    cnts, hier = cv2.findContours(final_ink_mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    if hier is not None:
        for idx_c, h_row in enumerate(hier[0]):
            if h_row[3] != -1:  # interior hole contour
                h_area = abs(float(cv2.contourArea(cnts[idx_c])))
                if h_area < 1200.0:
                    cv2.drawContours(final_ink_mask, cnts, idx_c, 255, thickness=-1)

    ink_ys, ink_xs = np.where(final_ink_mask > 0)
    n_ink_px = len(ink_ys)
    if n_ink_px == 0:
        raise RuntimeError("No fresh ink pixels extracted inside paper_inner.")
    bg_ink_vals = bg_gray[ink_ys, ink_xs].astype(np.int16)

    # Step 2: Single-pass streaming through full video for permanent ink reveal timing
    end_ref = min(max(picked_late_fids), n_frames - 1)
    is_dark = np.zeros((end_ref + 1, n_ink_px), dtype=bool)
    c = av.open(str(vpath))
    for idx, frame in enumerate(c.decode(video=0)):
        if idx > end_ref:
            break
        g = cv2.cvtColor(frame.to_ndarray(format="bgr24"), cv2.COLOR_BGR2GRAY)
        is_dark[idx] = (bg_ink_vals - g[ink_ys, ink_xs].astype(np.int16)) >= 40
    c.close()

    # Smooth 3-frame temporal majority filter to prevent single-frame specular highlights from pushing reveal later
    if end_ref >= 2:
        d_pad = np.pad(is_dark.astype(np.uint8), ((1, 1), (0, 0)), mode="edge")
        dark_sm = (d_pad[:-2] + d_pad[1:-1] + d_pad[2:]) >= 2
    else:
        dark_sm = is_dark
    white_sm = ~dark_sm

    reveal_fids = np.zeros(n_ink_px, dtype=np.int32)
    for j in range(0, n_ink_px, 4096):
        sl = slice(j, j + 4096)
        wc = white_sm[:, sl]
        has_w = np.any(wc, axis=0)
        last_w = (wc.shape[0] - 1) - np.argmax(wc[::-1, :], axis=0)
        reveal_fids[sl] = np.where(has_w, last_w + 1, 0)

    reveal_map = np.full((H_img, W_img), -1, dtype=np.int32)
    reveal_map[ink_ys, ink_xs] = reveal_fids
    new_ink_per_frame = np.bincount(np.clip(reveal_fids, 0, n_frames - 1), minlength=n_frames)
    cum_ink_per_frame = np.cumsum(new_ink_per_frame)

    # Step 3: Distance Transform + Zhang-Suen Thinning + Pruned Ordered Skeleton + Smooth C2 2D Reference Path
    dist_map = cv2.distanceTransform(final_ink_mask, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    skel_raw = zhang_suen_thinning(final_ink_mask)
    skel_pruned = _prune_spurs(skel_raw, dist_map, max_spur_px=45)
    ordered_paths_yx, endpoints_yx, junctions_yx = _trace_ordered_skeleton_paths(skel_pruned, reveal_map, dist_map)

    # Assemble 2D INK_REFERENCE_PATH samples with local stroke width & reveal timestamp
    ts_arr = np.array([float(r["timestamp_s"]) for r in pose_rows], dtype=np.float64)
    ink_path_2d: List[Dict[str, Any]] = []
    smooth_curves_2d: List[np.ndarray] = []
    for stroke_idx, path_yx in enumerate(ordered_paths_yx):
        uv_raw = np.array([[float(x), float(y)] for (y, x) in path_yx], dtype=np.float64)
        uv_c2 = _fit_smooth_2d_cubic_c2(uv_raw, reg_lambda=12.0, n_samples_out=max(120, len(uv_raw)))
        smooth_curves_2d.append(uv_c2)
        # Map nearest reveal frame & width from final_ink_mask / dist_map along smoothed path
        diffs = np.linalg.norm(np.diff(uv_c2, axis=0), axis=1)
        arc = np.r_[0.0, np.cumsum(diffs)]
        for k, (u_p, v_p) in enumerate(uv_c2):
            iy = int(np.clip(round(v_p), 0, H_img - 1))
            ix = int(np.clip(round(u_p), 0, W_img - 1))
            # Search tiny 5x5 patch if C2 curve slightly leaves skinny boundary
            rf = int(reveal_map[iy, ix])
            w_px = float(2.0 * dist_map[iy, ix])
            if rf < 0:
                y0p, y1p = max(0, iy - 4), min(H_img, iy + 5)
                x0p, x1p = max(0, ix - 4), min(W_img, ix + 5)
                sub_r = reveal_map[y0p:y1p, x0p:x1p]
                vals_r = sub_r[sub_r >= 0]
                if len(vals_r):
                    rf = int(np.median(vals_r))
                sub_d = dist_map[y0p:y1p, x0p:x1p]
                w_px = float(2.0 * np.max(sub_d))
            ink_path_2d.append(
                {
                    "stroke_id": stroke_idx + 1,
                    "sample_idx": k,
                    "arc_len_px": round(float(arc[k]), 3),
                    "u_px": round(float(u_p), 3),
                    "v_px": round(float(v_p), 3),
                    "stroke_width_px": round(w_px, 2),
                    "reveal_frame_id": rf if rf >= 0 else None,
                    "reveal_timestamp_s": round(float(ts_arr[rf]), 6) if 0 <= rf < len(ts_arr) else None,
                    "path_kind": "DERIVED_INK_REFERENCE_PATH_2D",
                }
            )

    # Step 4: Fit derived 3D B0 writing plane from Nominal_Tip_B0 during active ink frames, project 2D path to DERIVED 3D B0
    tip_b0 = np.full((n_frames, 3), math.nan, dtype=np.float64)
    tip_cam = np.full((n_frames, 3), math.nan, dtype=np.float64)
    for i, r in enumerate(pose_rows):
        if r.get("accepted_intrinsic") and r.get("nominal_tip_x_B0_mm") is not None:
            tip_b0[i] = [float(r["nominal_tip_x_B0_mm"]), float(r["nominal_tip_y_B0_mm"]), float(r["nominal_tip_z_B0_mm"])]
            tip_cam[i] = [float(r["tip_x_cam_mm"]), float(r["tip_y_cam_mm"]), float(r["tip_z_cam_mm"])]

    tip_speed = np.full(n_frames, math.nan, dtype=np.float64)
    for i in range(1, n_frames):
        if np.all(np.isfinite(tip_b0[i])) and np.all(np.isfinite(tip_b0[i - 1])):
            dt = ts_arr[i] - ts_arr[i - 1]
            if 0 < dt < 0.1:
                tip_speed[i] = float(np.linalg.norm(tip_b0[i] - tip_b0[i - 1]) / dt)

    # Smooth 5-frame ink rate for clean phase segmentation
    win = np.ones(5, dtype=np.float64) / 5.0
    ink_rate_sm = np.convolve(new_ink_per_frame.astype(np.float64), win, mode="same")
    active_ink_fids = np.where(ink_rate_sm >= 8.0)[0]
    write_start_fid = int(active_ink_fids[0]) if len(active_ink_fids) else 0
    write_end_fid = int(active_ink_fids[-1]) if len(active_ink_fids) else n_frames - 1

    plane_mask = (np.arange(n_frames) >= write_start_fid) & (np.arange(n_frames) <= write_end_fid) & (ink_rate_sm >= 10.0) & np.all(np.isfinite(tip_b0), axis=1)
    plane_n_b0, plane_d_b0, plane_rms_mm = _fit_writing_plane_b0(tip_b0[plane_mask])

    # Convert plane into Camera frame to cast normalized 2D ink pixels rays -> 3D B0!
    T_B0_cam = se3_inv(T_cam_ref)
    if plane_n_b0 is not None and plane_d_b0 is not None:
        # In camera coordinates: n_b0^T (R_bc p_cam + t_bc) + d_b0 = 0 -> n_cam = R_bc^T n_b0, d_cam = n_b0^T t_bc + d_b0
        R_bc = T_B0_cam[:3, :3]
        t_bc = T_B0_cam[:3, 3]
        plane_n_cam = R_bc.T @ plane_n_b0
        plane_d_cam = float(np.dot(plane_n_b0, t_bc) + plane_d_b0)
        for row_2d in ink_path_2d:
            uv_pt = np.array([[[row_2d["u_px"], row_2d["v_px"]]]], dtype=np.float64)
            und = cv2.undistortPoints(uv_pt, K, dist)
            ray_cam = np.array([float(und[0, 0, 0]), float(und[0, 0, 1]), 1.0], dtype=np.float64)
            denom = float(np.dot(plane_n_cam, ray_cam))
            if abs(denom) > 1e-6:
                lam = -plane_d_cam / denom
                if 100.0 < lam < 2000.0:
                    p_cam = lam * ray_cam
                    p_b0 = R_bc @ p_cam + t_bc
                    row_2d["derived_x_B0_mm"] = round(float(p_b0[0]), 3)
                    row_2d["derived_y_B0_mm"] = round(float(p_b0[1]), 3)
                    row_2d["derived_z_B0_mm"] = round(float(p_b0[2]), 3)
                    row_2d["plane_source"] = "DERIVED_TIP_WRITING_PLANE_IN_B0_PROVISIONAL"

    # Build per-frame phase labels
    phase_rows: List[Dict[str, Any]] = []
    # Check brush resting frames after write_end_fid + 5 where tip sits near paper again or stays stationary after gap
    for i, r in enumerate(pose_rows):
        acc = bool(r.get("accepted_intrinsic"))
        new_px = int(new_ink_per_frame[i])
        sm_rate = float(ink_rate_sm[i])
        spd = float(tip_speed[i]) if math.isfinite(tip_speed[i]) else math.nan
        tz = float(tip_b0[i, 2]) if math.isfinite(tip_b0[i, 2]) else math.nan
        if i < write_start_fid:
            phase = "APPROACH_ABOVE_PAPER"
        elif write_start_fid <= i <= write_end_fid:
            phase = "CONTACT_WRITING" if sm_rate >= 5.0 else "STROKE_PAUSE_OR_TRANSFER"
        else:
            if not acc:
                phase = "POST_WRITE_OCCLUDED_OR_LOST"
            elif math.isfinite(tz) and tz > -85.0:
                phase = "LIFT_OFF_PAPER"
            else:
                phase = "BRUSH_SET_DOWN_OR_IDLE"
        phase_rows.append(
            {
                "frame_id": int(r["frame_id"]),
                "pts": r["pts"],
                "time_base": r["time_base"],
                "timestamp_s": float(r["timestamp_s"]),
                "phase_label": phase,
                "new_ink_px": new_px,
                "ink_rate_smoothed_px_f": round(sm_rate, 2),
                "cum_ink_pct": round(100.0 * float(cum_ink_per_frame[i]) / max(1, n_ink_px), 2),
                "se3_accepted": acc,
                "nominal_tip_z_B0_mm": round(tz, 3) if math.isfinite(tz) else None,
                "tip_speed_mm_s": round(spd, 2) if math.isfinite(spd) else None,
            }
        )

    out_dir = rdir / "ink_analysis"
    out_dir.mkdir(parents=True, exist_ok=True)

    # Save CSVs & JSON summary
    with (out_dir / "ink_reference_path.csv").open("w", encoding="utf-8-sig", newline="") as f:
        if ink_path_2d:
            cols = list(ink_path_2d[0].keys())
            w = csv.DictWriter(f, fieldnames=cols)
            w.writeheader()
            w.writerows(ink_path_2d)

    with (out_dir / "writing_phases.csv").open("w", encoding="utf-8-sig", newline="") as f:
        cols = list(phase_rows[0].keys())
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(phase_rows)

    summary = {
        "video_path": str(vpath),
        "run_dir": str(rdir),
        "pose_source": str(se3_jsonl),
        "calibration_status": manifest.get("calibration_status", "PROVISIONAL_CALIBRATION"),
        "picked_clean_late_frames": picked_late_fids,
        "paper_bbox_xyxy": [int(np.where(paper_mask > 0)[1].min()), int(np.where(paper_mask > 0)[0].min()), int(np.where(paper_mask > 0)[1].max()), int(np.where(paper_mask > 0)[0].max())],
        "kept_ink_components": kept_components,
        "total_ink_px": int(n_ink_px),
        "stroke_width_px_p50": round(float(np.median(2.0 * dist_map[final_ink_mask > 0])), 2),
        "stroke_width_px_p95": round(float(np.percentile(2.0 * dist_map[final_ink_mask > 0], 95)), 2),
        "ordered_stroke_count": len(ordered_paths_yx),
        "skeleton_endpoints": len(endpoints_yx),
        "skeleton_junctions": len(junctions_yx),
        "active_writing_frame_range": [write_start_fid, write_end_fid],
        "active_writing_time_s": [round(float(ts_arr[write_start_fid]), 3), round(float(ts_arr[write_end_fid]), 3)],
        "derived_writing_plane_b0": {
            "normal": [round(float(v), 5) for v in plane_n_b0] if plane_n_b0 is not None else None,
            "d_mm": round(float(plane_d_b0), 3) if plane_d_b0 is not None else None,
            "fit_rms_mm": round(float(plane_rms_mm), 3) if math.isfinite(plane_rms_mm) else None,
            "note": "DERIVED_ONLY_FROM_NOMINAL_TIP_DURING_WRITING_NOT_MEASURED_PAPER_SURVEY",
        },
        "files": {
            "ink_reference_path_csv": str(out_dir / "ink_reference_path.csv"),
            "writing_phases_csv": str(out_dir / "writing_phases.csv"),
        },
    }
    (out_dir / "ink_analysis_manifest.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")

    # Save visual overlay + mask assets via imencode (Unicode path safe)
    cv2.imencode(".png", final_ink_mask)[1].tofile(str(out_dir / "ink_mask_final.png"))
    cv2.imencode(".png", skel_pruned)[1].tofile(str(out_dir / "ink_skeleton_pruned.png"))

    overlay = final_bgr.copy()
    # Tint ink faintly cyan, draw ordered C2 reference curves colored start(green)->end(red), mark endpoints & stroke IDs
    overlay[final_ink_mask > 0] = (0.65 * overlay[final_ink_mask > 0] + np.array([90, 90, 20])).astype(np.uint8)
    for si, curve in enumerate(smooth_curves_2d, start=1):
        n_c = len(curve)
        for k in range(1, n_c):
            t_col = k / max(1, n_c - 1)
            col = (0, int(255 * (1.0 - t_col)), int(255 * t_col))
            p0 = (int(round(curve[k - 1, 0])), int(round(curve[k - 1, 1])))
            p1 = (int(round(curve[k, 0])), int(round(curve[k, 1])))
            cv2.line(overlay, p0, p1, col, 3, cv2.LINE_AA)
        cv2.circle(overlay, (int(round(curve[0, 0])), int(round(curve[0, 1]))), 9, (0, 255, 0), -1)
        cv2.circle(overlay, (int(round(curve[-1, 0])), int(round(curve[-1, 1]))), 9, (0, 0, 255), -1)
        mid_pt = curve[n_c // 2]
        cv2.putText(overlay, f"S{si}", (int(round(mid_pt[0])) + 8, int(round(mid_pt[1])) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2, cv2.LINE_AA)
    cv2.imencode(".png", overlay)[1].tofile(str(out_dir / "ink_reference_overlay.png"))

    # Render 8-frame close-up geometric probe (B0 [0], Assumed Root [-48mm], TCP Rigid [-50mm], Nominal Tip [-88mm])
    span_w = max(1, write_end_fid - write_start_fid)
    probe_targets = [
        0,
        max(0, write_start_fid - 10),
        write_start_fid,
        write_start_fid + int(0.25 * span_w),
        write_start_fid + int(0.50 * span_w),
        write_start_fid + int(0.75 * span_w),
        write_end_fid,
        min(n_frames - 5, write_end_fid + 10),
    ]
    probe_targets = sorted(set(f for f in probe_targets if 0 <= f < n_frames))[:8]
    probe_imgs: Dict[int, np.ndarray] = {}
    c = av.open(str(vpath))
    p_set = set(probe_targets)
    max_p = max(p_set) if p_set else 0
    for idx, frame in enumerate(c.decode(video=0)):
        if idx in p_set:
            probe_imgs[idx] = frame.to_ndarray(format="bgr24")
        if idx >= max_p:
            break
    c.close()

    pts_local_probe = np.array([[0.0, 0.0, 0.0], [0.0, 0.0, -48.0], [0.0, 0.0, -50.0], [0.0, 0.0, -88.0]], dtype=np.float64)
    tiles: List[np.ndarray] = []
    for fid in probe_targets:
        img = probe_imgs.get(fid)
        r = pose_rows[fid]
        if img is None:
            continue
        crop_cx, crop_cy = W_img // 2, H_img // 2
        if r.get("accepted_intrinsic") and r.get("qw") is not None:
            R_cb = quat_to_R(float(r["qx"]), float(r["qy"]), float(r["qz"]), float(r["qw"]))
            t_cb = np.array([float(r["x_mm"]), float(r["y_mm"]), float(r["z_mm"])], dtype=np.float64)
            pts_cam = (R_cb @ pts_local_probe.T).T + t_cb
            uv_p, _ = cv2.projectPoints(pts_cam.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), K, dist)
            uv_p = uv_p.reshape(-1, 2)
            p_b0, p_r48, p_tcp, p_tip = [tuple(int(round(v)) for v in row_uv) for row_uv in uv_p]
            crop_cx = int(np.clip(0.5 * (p_b0[0] + p_tip[0]), 220, W_img - 220))
            crop_cy = int(np.clip(0.5 * (p_b0[1] + p_tip[1]), 180, H_img - 180))
            cv2.line(img, p_b0, p_tip, (0, 255, 255), 2, cv2.LINE_AA)
            cv2.circle(img, p_b0, 6, (0, 255, 255), -1)     # Yellow: B0 [0]
            cv2.circle(img, p_r48, 6, (255, 255, 0), -1)    # Cyan: Assumed Bristle Root [-48]
            cv2.drawMarker(img, p_tcp, (255, 0, 255), cv2.MARKER_CROSS, 14, 2)  # Magenta: TCP [-50]
            cv2.circle(img, p_tip, 7, (0, 255, 0), -1)      # Green: Nominal Tip [-88]
        crop = img[crop_cy - 180 : crop_cy + 180, crop_cx - 220 : crop_cx + 220].copy()
        ph = phase_rows[fid]["phase_label"]
        cv2.putText(crop, f"f{fid} | {ph}", (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 3, cv2.LINE_AA)
        cv2.putText(crop, f"f{fid} | {ph}", (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (20, 20, 20), 1, cv2.LINE_AA)
        tiles.append(crop)

    if tiles:
        while len(tiles) < 8:
            tiles.append(np.zeros_like(tiles[0]))
        grid = np.vstack([np.hstack(tiles[:4]), np.hstack(tiles[4:8])])
        cv2.putText(grid, "Yellow=B0(0) | Cyan=AssumedRoot(-48) | Magenta=TCP(-50) | Green=NominalTip(-88)", (16, grid.shape[0] - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.imencode(".png", grid)[1].tofile(str(out_dir / "collar_bristle_probe.png"))

    return summary
