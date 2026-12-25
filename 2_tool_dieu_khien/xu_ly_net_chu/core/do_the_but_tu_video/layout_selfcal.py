"""Session self-calibration of the 24-face marker layout, constrained to the real CAD, cross-validated.

Physical model (CAD: E:/datn/RPY_24_FACE_COMPACT_D9, octagon 35 mm across flats, 3 tiers at -45/0/+45 deg)
--------------------------------------------------------------------------------------------------
* The printed body is rigid: every face PLANE is kept exactly as in the geometry file (the transferred and
  baseline geometries already sit on the CAD planes with 0.000 deg tilt / 0.000 mm plane offset).
* Each sticker may be pasted slightly off: per face an in-plane offset (du, dv) [mm] and in-plane rotation dtheta.
* The effective black-square size may differ from the nominal 11 / 8 mm (print scaling, edge bias of corner
  detection): one scale factor per tier (middle 10-17, bevels 30-37 + 40-47). The scale is applied to the solver's
  marker_size_mm as well, so single-marker IPPE depth stays consistent with multi-face depth.
* Out-of-plane tilt is NOT a free parameter any more. The previous 6-DOF-per-face variant reached 4.2-4.5 px
  held-out error on MVI_3368 by tilting faces 7-8 deg (physically impossible on a rigid print); this model reached
  2.8-3.1 px with fewer parameters (reports/realtime_xyz_angle_20261203/cad_constrained_results.txt).
* Intrinsics are NOT refined (focal free -> 0.997, no gain).

Gate (unchanged): two-fold by time; calibrate on one half, leave-one-face-out holdout on the other, both ways.
Accepted only if both folds improve by >= min_holdout_gain and all parameters are within bounds; otherwise the
input layout stays active and the reason is recorded. Output label SESSION_SELF_CALIBRATED_PROVISIONAL; a new
geometry snapshot is written next to the run, configs/ are never overwritten.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

LAYOUT_LABEL = "SESSION_SELF_CALIBRATED_PROVISIONAL"


# ---------------------------------------------------------------- small SO(3) helpers
def _rodrigues_batch(rv: np.ndarray) -> np.ndarray:
    th = np.linalg.norm(rv, axis=1)
    k = rv / np.maximum(th, 1e-12)[:, None]
    K = np.zeros((rv.shape[0], 3, 3))
    K[:, 0, 1], K[:, 0, 2] = -k[:, 2], k[:, 1]
    K[:, 1, 0], K[:, 1, 2] = k[:, 2], -k[:, 0]
    K[:, 2, 0], K[:, 2, 1] = -k[:, 1], k[:, 0]
    s = np.sin(th)[:, None, None]
    c = (1.0 - np.cos(th))[:, None, None]
    R = np.eye(3)[None] + s * K + c * (K @ K)
    small = th < 1e-9
    if np.any(small):
        R[small] = np.eye(3)
    return R


def _project(Xc: np.ndarray, K: np.ndarray, dist: np.ndarray) -> np.ndarray:
    """OpenCV 5/8-coefficient pinhole projection of camera-frame points (N,3) -> (N,2)."""
    d = np.zeros(8)
    dd = np.asarray(dist, dtype=np.float64).ravel()
    d[: min(8, dd.size)] = dd[:8]
    k1, k2, p1, p2, k3, k4, k5, k6 = d
    z = np.where(np.abs(Xc[:, 2]) < 1e-9, 1e-9, Xc[:, 2])
    x = Xc[:, 0] / z
    y = Xc[:, 1] / z
    r2 = x * x + y * y
    radial = (1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3) / (1 + k4 * r2 + k5 * r2 ** 2 + k6 * r2 ** 3)
    xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    return np.c_[K[0, 0] * xd + K[0, 1] * yd + K[0, 2], K[1, 1] * yd + K[1, 2]]


def _local_square(size_mm: float) -> np.ndarray:
    h = 0.5 * float(size_mm)
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)


# ---------------------------------------------------------------- data preparation
def _frame_pose(solver: Any, det: Dict[int, np.ndarray], K: np.ndarray, dist: np.ndarray,
                corners3d: Dict[int, np.ndarray], face_T: Optional[Dict[int, np.ndarray]] = None,
                sizes: Optional[Dict[int, float]] = None) -> Optional[Tuple[float, np.ndarray, np.ndarray]]:
    """IPPE seed on each face + LM on all faces; returns (mean reproj px, rvec, tvec) of the best seed."""
    mids = sorted(det)
    obj = np.vstack([corners3d[m] for m in mids])
    img = np.vstack([det[m] for m in mids])
    best = None
    # Seed from the two largest faces (both IPPE branches each); seeding every face cost 3x more
    # with no change in the selected pose on MVI_3368/3367.
    seeds = sorted(mids, key=lambda m: -abs(float(cv2.contourArea(det[m].astype(np.float32)))))[:2]
    for seed in seeds:
        lobj = _local_square(sizes[seed] if sizes else solver.markers_by_id[seed]["marker_size_mm"])
        ok, rvs, tvs, _ = cv2.solvePnPGeneric(lobj, det[seed], K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            continue
        T_inv = np.linalg.inv((face_T or solver.T_body_from_mface)[seed])
        for rv, tv in zip(rvs, tvs):
            R, _ = cv2.Rodrigues(rv)
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = R, tv.ravel()
            T = T @ T_inv
            if T[2, 3] <= 40.0:
                continue
            r0, _ = cv2.Rodrigues(T[:3, :3])
            t0 = T[:3, 3].reshape(3, 1)
            r1, t1 = cv2.solvePnPRefineLM(obj.reshape(-1, 1, 3), img.reshape(-1, 1, 2), K, dist, r0.copy(), t0.copy())
            p, _ = cv2.projectPoints(obj.reshape(-1, 1, 3), r1, t1, K, dist)
            e = float(np.linalg.norm(p.reshape(-1, 2) - img, axis=1).mean())
            if best is None or e < best[0]:
                best = (e, r1.ravel().copy(), t1.ravel().copy())
    return best


def frames_from_records(records: Sequence[Dict[str, Any]], valid_ids: Sequence[int]) -> List[Tuple[int, Dict[int, np.ndarray]]]:
    """Accuracy-mode records -> [(frame_id, {id: 4x2 corners})] for DIRECT multi-face frames only."""
    vids = set(int(v) for v in valid_ids)
    out = []
    for r in records:
        obs = r.get("used_obs") or {}
        det = {int(m): np.asarray(o["corners"], dtype=np.float64).reshape(4, 2)
               for m, o in obs.items() if int(m) in vids and bool(o.get("direct", True))}
        if len(det) >= 2:
            out.append((int(r["frame_id"]), det))
    return out


# ---------------------------------------------------------------- CAD-constrained bundle adjustment
def _tier(m: int) -> int:
    return 0 if 10 <= int(m) <= 17 else 1


def _layout_from_params(solver: Any, base_T: Dict[int, np.ndarray], var_ids: List[int], x_face: np.ndarray,
                        scales: Sequence[float]) -> Tuple[Dict[int, np.ndarray], Dict[int, np.ndarray], Dict[int, float]]:
    """(face_T, corners3d, sizes) for in-plane params x_face=(du,dv,dtheta)*len(var_ids) and per-tier scales."""
    vidx = {m: i for i, m in enumerate(var_ids)}
    face_T, corners, sizes = {}, {}, {}
    for m, T in base_T.items():
        size = float(solver.markers_by_id[m]["marker_size_mm"]) * float(scales[_tier(m)])
        Tn = T.copy()
        if m in vidx:
            du, dv, dth = x_face[3 * vidx[m]:3 * vidx[m] + 3]
            c, sn = math.cos(dth), math.sin(dth)
            Rz = np.array([[c, -sn, 0.0], [sn, c, 0.0], [0.0, 0.0, 1.0]])
            dT = np.eye(4)
            dT[:3, :3] = Rz
            dT[:3, 3] = [du, dv, 0.0]
            Tn = T @ dT  # stays in the same face plane (normal unchanged)
        face_T[m] = Tn
        sizes[m] = size
        corners[m] = (Tn[:3, :3] @ _local_square(size).T).T + Tn[:3, 3]
    return face_T, corners, sizes


def _bundle_adjust(solver: Any, K: np.ndarray, dist: np.ndarray, frames: List[Tuple[int, Dict[int, np.ndarray]]],
                   base_T: Dict[int, np.ndarray], var_ids: List[int], prior_mm: float, prior_deg: float,
                   scale_sigma: float, max_nfev: int) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    from scipy.optimize import least_squares
    from scipy.sparse import lil_matrix

    base_corners = {m: solver.corners3d_body[m].copy() for m in base_T}
    poses, keep = [], []
    dropped_faces = 0
    for fid, det in frames:
        b = _frame_pose(solver, det, K, dist, base_corners, base_T)
        if b is not None and len(det) >= 3:
            # Data hygiene: a face far off the others (wrong ID / corner order / blur) is excluded from this frame.
            mids = sorted(det)
            obj = np.vstack([base_corners[m] for m in mids])
            p, _ = cv2.projectPoints(obj.reshape(-1, 1, 3), b[1], b[2], K, dist)
            e = np.linalg.norm(p.reshape(-1, 2) - np.vstack([det[m] for m in mids]), axis=1).reshape(-1, 4).mean(axis=1)
            bad = [m for m, ei in zip(mids, e) if ei > max(12.0, 3.0 * float(np.median(e)))]
            if bad and len(mids) - len(bad) >= 2:
                det = {m: det[m] for m in mids if m not in bad}
                dropped_faces += len(bad)
                b = _frame_pose(solver, det, K, dist, base_corners, base_T)
        if b is None or b[0] > 8.0:
            continue
        poses.append(np.r_[b[1], b[2]])
        keep.append((fid, det))
    if len(keep) < 10:
        raise ValueError(f"Too few usable multi-face frames for layout calibration ({len(keep)})")
    nF, nV = len(keep), len(var_ids)
    nG = 3 * nV + 2
    vidx = {m: i for i, m in enumerate(var_ids)}
    obs_f, obs_m, obs_img = [], [], []
    for fi, (_, det) in enumerate(keep):
        for m in sorted(det):
            obs_f.append(fi)
            obs_m.append(m)
            obs_img.append(det[m])
    obs_f = np.asarray(obs_f)
    img = np.vstack(obs_img)
    nobs = len(obs_m)
    Rb = np.stack([base_T[m][:3, :3] for m in obs_m])
    tb = np.stack([base_T[m][:3, 3] for m in obs_m])
    L1 = np.stack([_local_square(float(solver.markers_by_id[m]["marker_size_mm"])) for m in obs_m])  # unit-scale local
    tier = np.array([_tier(m) for m in obs_m])
    var_of = np.array([vidx.get(int(m), -1) for m in obs_m])
    has = var_of >= 0
    prior = np.r_[[prior_mm, prior_mm, math.radians(prior_deg)] * nV]

    def fun(x: np.ndarray) -> np.ndarray:
        xf = x[:3 * nV].reshape(nV, 3) if nV else np.zeros((0, 3))
        sc = x[3 * nV:nG][tier]
        P = x[nG:].reshape(nF, 6)
        Lm = L1 * sc[:, None, None]
        if np.any(has):
            q = xf[var_of[has]]
            c, sn = np.cos(q[:, 2]), np.sin(q[:, 2])
            Lh = Lm[has]
            xr = c[:, None] * Lh[:, :, 0] - sn[:, None] * Lh[:, :, 1] + q[:, 0][:, None]
            yr = sn[:, None] * Lh[:, :, 0] + c[:, None] * Lh[:, :, 1] + q[:, 1][:, None]
            Lm = Lm.copy()
            Lm[has, :, 0] = xr
            Lm[has, :, 1] = yr
        Xb = np.einsum("nij,nkj->nki", Rb, Lm) + tb[:, None, :]
        Rf = _rodrigues_batch(P[:, :3])[obs_f]
        Xc = np.einsum("nij,nkj->nki", Rf, Xb) + P[obs_f, 3:][:, None, :]
        r = (_project(Xc.reshape(-1, 3), K, dist) - img).ravel()
        return np.r_[r, (x[:3 * nV] / prior) if nV else np.zeros(0), (x[3 * nV:nG] - 1.0) / scale_sigma]

    x0 = np.r_[np.zeros(3 * nV), 1.0, 1.0, np.concatenate(poses)]
    A = lil_matrix((8 * nobs + nG, x0.size), dtype=np.int8)
    for k in range(nobs):
        A[8 * k:8 * k + 8, nG + 6 * obs_f[k]:nG + 6 * obs_f[k] + 6] = 1
        A[8 * k:8 * k + 8, 3 * nV + tier[k]] = 1
        if var_of[k] >= 0:
            A[8 * k:8 * k + 8, 3 * var_of[k]:3 * var_of[k] + 3] = 1
    for i in range(nG):
        A[8 * nobs + i, i] = 1
    r0 = fun(x0)
    sol = least_squares(fun, x0, jac_sparsity=A, loss="huber", f_scale=3.0, x_scale="jac", max_nfev=max_nfev)
    x = sol.x
    scales = (float(x[3 * nV]), float(x[3 * nV + 1]))
    face_T, corners, sizes = _layout_from_params(solver, base_T, var_ids, x[:3 * nV], scales)
    xf = x[:3 * nV].reshape(nV, 3) if nV else np.zeros((0, 3))
    info = dict(
        model="CAD_PLANES_FIXED_INPLANE_DU_DV_DTHETA_PLUS_TIER_SCALE",
        frames_used=nF, observations=nobs, outlier_faces_excluded=dropped_faces,
        rms_px_before=round(float(np.sqrt(np.mean(r0[:8 * nobs] ** 2))), 4),
        rms_px_after=round(float(np.sqrt(np.mean(sol.fun[:8 * nobs] ** 2))), 4),
        nfev=int(sol.nfev), optimizer_status=int(sol.status),
        tier_scale=dict(middle_10_17=round(scales[0], 5), bevels_30_47=round(scales[1], 5)),
        effective_marker_size_mm={f"id_{m}": round(float(solver.markers_by_id[m]["marker_size_mm"]) * scales[_tier(m)], 4)
                                  for m in sorted(base_T) if m in (10, 30, 40)},
        sticker_offsets={int(m): dict(du_mm=round(float(xf[i, 0]), 4), dv_mm=round(float(xf[i, 1]), 4),
                                      dtheta_deg=round(math.degrees(float(xf[i, 2])), 4)) for m, i in vidx.items()},
    )
    return dict(face_T=face_T, corners3d=corners, sizes=sizes, scales=scales, x_face=xf), info


def _holdout_px(solver: Any, K: np.ndarray, dist: np.ndarray, frames: List[Tuple[int, Dict[int, np.ndarray]]],
                corners3d: Dict[int, np.ndarray], face_T: Optional[Dict[int, np.ndarray]] = None,
                sizes: Optional[Dict[int, float]] = None, max_cases: int = 600) -> List[float]:
    """Leave-one-face-out: pose from the remaining faces, reprojection of the held-out face (px)."""
    out: List[float] = []
    cand = [(fid, det) for fid, det in frames if len(det) >= 3]
    step = max(1, len(cand) * 3 // max(1, max_cases))
    for fid, det in cand[::step]:
        mids = sorted(det)
        for ho in mids:
            rest = {m: det[m] for m in mids if m != ho}
            b = _frame_pose(solver, rest, K, dist, corners3d, face_T, sizes)
            if b is None:
                continue
            p, _ = cv2.projectPoints(corners3d[ho].reshape(-1, 1, 3), b[1], b[2], K, dist)
            out.append(float(np.linalg.norm(p.reshape(-1, 2) - det[ho], axis=1).mean()))
    return out


def calibrate_session_layout(
    solver: Any,
    K: np.ndarray,
    dist: np.ndarray,
    frames: List[Tuple[int, Dict[int, np.ndarray]]],
    *,
    min_frames: int = 60,
    min_obs_per_face: int = 15,
    max_frames: int = 220,
    prior_mm: float = 1.0,
    prior_deg: float = 5.0,
    scale_sigma: float = 0.1,
    max_offset_mm: float = 3.0,
    max_dtheta_deg: float = 12.0,
    scale_bounds: Tuple[float, float] = (0.85, 1.08),
    min_holdout_gain: float = 0.10,
    max_nfev: int = 40,
    fold_max_nfev: int = 25,
) -> Dict[str, Any]:
    """Return {'accepted', 'reason', 'face_T', 'corners3d', 'marker_size_mm', 'validation', 'calibration', ...}."""
    t0 = time.perf_counter()
    frames = [(fid, {int(m): np.asarray(c, dtype=np.float64).reshape(4, 2) for m, c in det.items() if int(m) in solver.markers_by_id})
              for fid, det in frames]
    frames = [f for f in frames if len(f[1]) >= 2]
    frames.sort(key=lambda f: f[0])
    result: Dict[str, Any] = dict(label=LAYOUT_LABEL, model="CAD_PLANES_FIXED_INPLANE_DU_DV_DTHETA_PLUS_TIER_SCALE",
                                  accepted=False, reason="", multi_face_frames=len(frames))
    if len(frames) < min_frames:
        result["reason"] = f"NOT_ENOUGH_MULTI_FACE_FRAMES_{len(frames)}_LT_{min_frames}"
        return result
    if len(frames) > max_frames:
        idx = np.linspace(0, len(frames) - 1, max_frames).round().astype(int)
        frames = [frames[i] for i in sorted(set(idx.tolist()))]
    base_T = {m: solver.T_body_from_mface[m].copy() for m in solver.markers_by_id}
    base_corners = {m: solver.corners3d_body[m].copy() for m in solver.markers_by_id}
    counts: Dict[int, int] = {}
    for _, det in frames:
        for m in det:
            counts[m] = counts.get(m, 0) + 1
    var_ids = sorted(m for m, c in counts.items() if c >= min_obs_per_face)
    result.update(adjusted_sticker_ids=var_ids,
                  sticker_ids_kept_at_input_offset=sorted(m for m in solver.markers_by_id if m not in var_ids),
                  face_observation_counts={int(m): int(c) for m, c in sorted(counts.items())})
    half = len(frames) // 2
    folds = [(frames[:half], frames[half:]), (frames[half:], frames[:half])]
    val = []
    try:
        for tr, te in folds:
            ids_tr = [m for m in var_ids if sum(1 for _, d in tr if m in d) >= max(5, min_obs_per_face // 2)]
            lay, _ = _bundle_adjust(solver, K, dist, tr, base_T, ids_tr, prior_mm, prior_deg, scale_sigma, fold_max_nfev)
            h_in = _holdout_px(solver, K, dist, te, base_corners)
            h_new = _holdout_px(solver, K, dist, te, lay["corners3d"], lay["face_T"], lay["sizes"])
            if len(h_in) < 20:
                raise ValueError(f"Too few held-out faces for validation ({len(h_in)})")
            val.append(dict(train_frames=len(tr), test_frames=len(te), holdout_cases=len(h_in),
                            tier_scale=[round(lay["scales"][0], 4), round(lay["scales"][1], 4)],
                            holdout_med_px_input=round(float(np.median(h_in)), 4), holdout_med_px_selfcal=round(float(np.median(h_new)), 4),
                            holdout_p95_px_input=round(float(np.percentile(h_in, 95)), 4), holdout_p95_px_selfcal=round(float(np.percentile(h_new, 95)), 4)))
        lay, info = _bundle_adjust(solver, K, dist, frames, base_T, var_ids, prior_mm, prior_deg, scale_sigma, max_nfev)
    except Exception as exc:  # explicit, recorded; input layout stays active
        result["reason"] = f"CALIBRATION_FAILED: {type(exc).__name__}: {exc}"
        result["validation"] = val
        result["elapsed_s"] = round(time.perf_counter() - t0, 3)
        return result
    result["validation"] = val
    result["calibration"] = info
    gains = [1.0 - v["holdout_med_px_selfcal"] / max(v["holdout_med_px_input"], 1e-9) for v in val]
    result["holdout_gain_per_fold"] = [round(g, 4) for g in gains]
    xf = lay["x_face"]
    worst_off = float(np.abs(xf[:, :2]).max()) if len(xf) else 0.0
    worst_th = float(np.degrees(np.abs(xf[:, 2]).max())) if len(xf) else 0.0
    fold_scales = [s for v in val for s in v["tier_scale"]]
    result["max_correction"] = dict(offset_mm=round(worst_off, 4), dtheta_deg=round(worst_th, 4),
                                    tier_scale=[round(lay["scales"][0], 4), round(lay["scales"][1], 4)],
                                    fold_scale_spread=round(float(max(fold_scales) - min(fold_scales)), 4))
    result["elapsed_s"] = round(time.perf_counter() - t0, 3)
    lo, hi = scale_bounds
    if worst_off > max_offset_mm or worst_th > max_dtheta_deg or not all(lo <= s <= hi for s in list(lay["scales"]) + fold_scales):
        result["reason"] = f"CORRECTION_OUT_OF_BOUNDS_off{worst_off:.2f}mm_dth{worst_th:.2f}deg_scale{[round(s, 3) for s in lay['scales']]}"
        return result
    if min(gains) < min_holdout_gain:
        result["reason"] = f"HOLDOUT_GAIN_BELOW_{min_holdout_gain:.2f}_{[round(g, 3) for g in gains]}"
        return result
    result["accepted"] = True
    result["reason"] = "ACCEPTED_TWO_FOLD_HOLDOUT"
    result["face_T"] = {int(m): lay["face_T"][m] for m in lay["face_T"]}
    result["corners3d"] = {int(m): lay["corners3d"][m] for m in lay["corners3d"]}
    result["marker_size_mm"] = {int(m): float(v) for m, v in lay["sizes"].items()}
    sig = hashlib.sha256(json.dumps({str(m): np.round(result["corners3d"][m], 6).tolist() for m in sorted(result["corners3d"])}).encode()).hexdigest()
    result["layout_id"] = sig[:12]
    return result


def apply_layout(solver: Any, result: Dict[str, Any]) -> None:
    """Switch the solver to an accepted session layout: face frames, corners AND marker sizes (single-marker IPPE)."""
    if not result.get("accepted"):
        raise ValueError("Layout was not accepted")
    for m, T in result["face_T"].items():
        m = int(m)
        solver.T_body_from_mface[m] = np.asarray(T, dtype=np.float64).copy()
        solver.corners3d_body[m] = np.asarray(result["corners3d"][m], dtype=np.float64).copy()
        info = dict(solver.markers_by_id[m])  # copy: never mutate the loaded geometry dict shared elsewhere
        if "marker_size_mm" in result and m in result["marker_size_mm"]:
            info["marker_size_mm"] = float(result["marker_size_mm"][m])
        info["center_mm"] = solver.T_body_from_mface[m][:3, 3].tolist()
        info["right_axis"] = solver.T_body_from_mface[m][:3, 0].tolist()
        info["up_axis"] = solver.T_body_from_mface[m][:3, 1].tolist()
        solver.markers_by_id[m] = info


def summary_for_manifest(result: Dict[str, Any]) -> Dict[str, Any]:
    keep = {k: v for k, v in result.items() if k not in ("face_T", "corners3d")}
    return json.loads(json.dumps(keep, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))


def write_layout_snapshot(base_geometry_path: Path, result: Dict[str, Any], out_path: Path) -> Path:
    """Write a NEW geometry JSON (same schema) carrying the session layout + provenance. Refuses to overwrite."""
    out_path = Path(out_path)
    if out_path.exists():
        raise FileExistsError(out_path)
    base_raw = Path(base_geometry_path).read_bytes()
    g = json.loads(base_raw.decode("utf-8"))
    g2 = copy.deepcopy(g)
    for m in g2["markers"]:
        mid = int(m["id"])
        if mid not in result["face_T"]:
            continue
        T = np.asarray(result["face_T"][mid])
        c3 = np.asarray(result["corners3d"][mid])
        m["right_axis"] = T[:3, 0].round(9).tolist()
        m["up_axis"] = T[:3, 1].round(9).tolist()
        m["normal"] = T[:3, 2].round(9).tolist()
        m["center_mm"] = T[:3, 3].round(6).tolist()
        if "marker_size_mm" in result and mid in result["marker_size_mm"]:
            m["marker_size_mm_nominal"] = m.get("marker_size_mm")
            m["marker_size_mm"] = round(float(result["marker_size_mm"][mid]), 6)
        if "corners_3d_list_mm" in m:
            m["corners_3d_list_mm"] = c3.round(6).tolist()
        if "corners_3d_mm" in m:
            m["corners_3d_mm"] = {k: c3[i].round(6).tolist() for i, k in enumerate(("TL", "TR", "BR", "BL"))}
    g2["layout_status"] = LAYOUT_LABEL
    g2["layout_provenance"] = dict(
        derived_from_sha256=hashlib.sha256(base_raw).hexdigest(),
        derived_from_path=str(base_geometry_path),
        method="SESSION_BA_CAD_PLANES_FIXED_INPLANE_STICKER_OFFSETS_PLUS_TIER_SCALE_INTRINSICS_FIXED",
        not_a_physical_measurement=True,
        **summary_for_manifest(result),
    )
    out_path.write_text(json.dumps(g2, ensure_ascii=False, indent=1), encoding="utf-8")
    return out_path
