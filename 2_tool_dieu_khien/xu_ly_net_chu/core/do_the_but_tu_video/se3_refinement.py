"""Derived SE(3) trajectory refinement: short-gap bidirectional corner flow + Fisher-weighted Lie-Group RTS smoother.

Strictly preserves raw B1 measurements untouched; emits clearly labeled DERIVED artifacts
in `<run_dir>/se3_refined/` without bridging unrecovered gaps or fabricating missing observations.
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from . import polyhedral24 as pm
from .b0_reference import R_to_quat, TCP_LOCAL_MM, TIP_LOCAL_MM, quat_to_R, rpy_zyx_from_R
from ..dung_chung.xlsx_export import VALID_POSE_STATUSES, export_trajectory_excel

MAX_SHORT_GAP_FRAMES = 4


def _skew(v: np.ndarray) -> np.ndarray:
    return np.array(
        [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]],
        dtype=np.float64,
    )


def se3_exp(xi: np.ndarray) -> np.ndarray:
    """Left-trivialized exponential map xi=[rho(3), phi(3)] -> SE(3) matrix."""
    rho = np.asarray(xi[0:3], dtype=np.float64)
    phi = np.asarray(xi[3:6], dtype=np.float64)
    R, _ = cv2.Rodrigues(phi.reshape(3, 1))
    th = float(np.linalg.norm(phi))
    if th < 1e-8:
        V = np.eye(3, dtype=np.float64) + 0.5 * _skew(phi)
    else:
        kx = _skew(phi)
        V = (
            np.eye(3, dtype=np.float64)
            + ((1.0 - math.cos(th)) / (th * th)) * kx
            + ((th - math.sin(th)) / (th ** 3)) * (kx @ kx)
        )
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = pm.project_to_so3(R)
    T[:3, 3] = V @ rho
    return T


def se3_log(T: np.ndarray) -> np.ndarray:
    """Logarithm map SE(3) -> xi=[rho(3), phi(3)]."""
    R = pm.project_to_so3(np.asarray(T[:3, :3], dtype=np.float64))
    t = np.asarray(T[:3, 3], dtype=np.float64)
    rv, _ = cv2.Rodrigues(R)
    phi = rv.reshape(3)
    th = float(np.linalg.norm(phi))
    if th < 1e-8:
        V_inv = np.eye(3, dtype=np.float64) - 0.5 * _skew(phi)
    else:
        kx = _skew(phi)
        half_th = 0.5 * th
        cot_half = math.cos(half_th) / max(math.sin(half_th), 1e-12)
        V_inv = np.eye(3, dtype=np.float64) - 0.5 * kx + (1.0 / (th * th) - (cot_half / (2.0 * th))) * (kx @ kx)
    rho = V_inv @ t
    return np.r_[rho, phi]


def se3_inv(T: np.ndarray) -> np.ndarray:
    R = T[:3, :3]
    t = T[:3, 3]
    out = np.eye(4, dtype=np.float64)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ t
    return out


def se3_slerp(T0: np.ndarray, T1: np.ndarray, alpha: float) -> np.ndarray:
    u = float(max(0.0, min(1.0, alpha)))
    slerp = Slerp([0.0, 1.0], Rotation.from_matrix([T0[:3, :3], T1[:3, :3]]))
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = slerp([u]).as_matrix()[0]
    T[:3, 3] = (1.0 - u) * T0[:3, 3] + u * T1[:3, 3]
    return T


def _row_to_T_cam(row: Dict[str, Any]) -> Optional[np.ndarray]:
    st = str(row.get("pose_status", "TRACKING_LOST"))
    if st not in VALID_POSE_STATUSES:
        return None
    try:
        vals = [float(row[k]) for k in ("x_mm", "y_mm", "z_mm", "qx", "qy", "qz", "qw")]
    except (KeyError, TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in vals):
        return None
    R = quat_to_R(vals[3], vals[4], vals[5], vals[6])
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = pm.project_to_so3(R)
    T[:3, 3] = vals[:3]
    return T


def _load_corners_csv(corners_csv: Path) -> Dict[int, Dict[int, np.ndarray]]:
    out: Dict[int, Dict[int, np.ndarray]] = {}
    if not corners_csv.is_file():
        return out
    with corners_csv.open("r", encoding="utf-8-sig", newline="") as f:
        for r in csv.DictReader(f):
            try:
                fid = int(r["frame_id"])
                mid = int(r["marker_id"])
                ci = int(r["corner_index"])
                x = float(r["x_px"])
                y = float(r["y_px"])
            except (KeyError, TypeError, ValueError):
                continue
            arr = out.setdefault(fid, {}).setdefault(mid, np.full((4, 2), np.nan, dtype=np.float64))
            if 0 <= ci < 4 and math.isfinite(x) and math.isfinite(y):
                arr[ci] = [x, y]
    return out


def corner_jacobian_and_fisher(
    mids: Sequence[int],
    corners_by_id: Dict[int, np.ndarray],
    T_cb: np.ndarray,
    solver: pm.PolyhedralPoseSolver,
    K: np.ndarray,
    dist: np.ndarray,
    sigma_px: float = 1.5,
) -> Tuple[np.ndarray, float, float]:
    """Compute 6x6 left-perturbation Fisher Information Matrix, mean reprojection px, and Fisher Z std (mm)."""
    valid_mids = [int(m) for m in mids if int(m) in corners_by_id and int(m) in solver.corners3d_body and np.isfinite(corners_by_id[int(m)]).all()]
    if not valid_mids:
        Info = np.diag([1e-3, 1e-3, 1e-4, 1e-1, 1e-1, 1e-1])
        return Info, math.nan, math.nan

    obj = np.vstack([solver.corners3d_body[m] for m in valid_mids]).astype(np.float64)
    uv_obs = np.vstack([corners_by_id[m] for m in valid_mids]).astype(np.float64)
    rv0, tv0 = pm.T_to_rt(T_cb)
    uv0, _ = cv2.projectPoints(obj.reshape(-1, 1, 3), rv0, tv0, K, dist)
    uv0 = uv0.reshape(-1, 2)
    err_norms = np.linalg.norm(uv0 - uv_obs, axis=1)
    mean_err = float(np.mean(err_norms))

    n_pts = len(obj)
    J = np.empty((2 * n_pts, 6), dtype=np.float64)
    eps_arr = (1e-4, 1e-4, 1e-4, 1e-5, 1e-5, 1e-5)
    for c_i, eps in enumerate(eps_arr):
        dx = np.zeros(6, dtype=np.float64)
        dx[c_i] = eps
        Tp = se3_exp(dx) @ T_cb
        rv_p, tv_p = pm.T_to_rt(Tp)
        uv_p, _ = cv2.projectPoints(obj.reshape(-1, 1, 3), rv_p, tv_p, K, dist)
        J[:, c_i] = ((uv_p.reshape(-1, 2) - uv0).ravel()) / eps

    huber_w = np.where(err_norms <= 2.5, 1.0, 2.5 / np.maximum(err_norms, 1e-6))
    w_flat = np.repeat(huber_w / (sigma_px ** 2), 2)
    Info = J.T @ (J * w_flat[:, None])
    Info += np.diag([1e-4, 1e-4, 1e-4, 1e-2, 1e-2, 1e-2])
    cov = np.linalg.inv(Info)
    sigma_z = float(math.sqrt(max(0.0, cov[2, 2])))
    return Info, mean_err, sigma_z


def _track_klt_sequence(
    grays: Dict[int, np.ndarray],
    start_fid: int,
    step: int,
    stop_fid: int,
    init_pts: np.ndarray,
    max_fb_err_px: float,
) -> Dict[int, Tuple[np.ndarray, np.ndarray]]:
    """Track Nx2 points step-by-step from start_fid to stop_fid with forward-backward LK validation."""
    lk_kw = dict(winSize=(21, 21), maxLevel=3, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
    res: Dict[int, Tuple[np.ndarray, np.ndarray]] = {}
    cur_pts = init_pts.reshape(-1, 1, 2).astype(np.float32)
    valid = np.ones(len(init_pts), dtype=bool)
    f = start_fid
    while f != stop_fid:
        nf = f + step
        if f not in grays or nf not in grays or not np.any(valid):
            break
        p1, st1, _ = cv2.calcOpticalFlowPyrLK(grays[f], grays[nf], cur_pts, None, **lk_kw)
        p0b, st0, _ = cv2.calcOpticalFlowPyrLK(grays[nf], grays[f], p1, None, **lk_kw)
        fb = np.linalg.norm(p0b.reshape(-1, 2) - cur_pts.reshape(-1, 2), axis=1)
        ok_step = (st1.ravel() == 1) & (st0.ravel() == 1) & (fb <= max_fb_err_px) & valid
        valid = ok_step
        cur_pts = p1
        res[nf] = (cur_pts.reshape(-1, 2).copy(), valid.copy())
        f = nf
    return res


def recover_short_gaps_bidir_flow(
    video_path: Optional[Path],
    rows: List[Dict[str, Any]],
    corners_by_fid: Dict[int, Dict[int, np.ndarray]],
    solver: pm.PolyhedralPoseSolver,
    K: np.ndarray,
    dist: np.ndarray,
    max_gap_frames: int = MAX_SHORT_GAP_FRAMES,
    max_fb_err_px: float = 2.5,
    max_reproj_px: float = 4.2,
) -> Tuple[List[Dict[str, Any]], List[int]]:
    """Recover 1..max_gap_frames missing gaps framed by valid anchors via bidirectional KLT corner flow + PnP."""
    out = [dict(r) for r in rows]
    if video_path is None or not Path(video_path).is_file():
        return out, []

    row_idx_by_fid = {int(r["frame_id"]): i for i, r in enumerate(out)}
    # Identify missing runs strictly inside [first_valid..last_valid]
    miss_runs: List[Tuple[int, int, List[int]]] = []
    cur_miss: List[int] = []
    for i, r in enumerate(out):
        fid = int(r["frame_id"])
        T = _row_to_T_cam(r)
        is_acc = T is not None and bool(r.get("accepted_intrinsic") in (True, "True", "true", "1", 1))
        if not is_acc:
            cur_miss.append(fid)
        else:
            if cur_miss:
                left_fid = cur_miss[0] - 1
                right_fid = fid
                if 1 <= len(cur_miss) <= max_gap_frames and left_fid in row_idx_by_fid and right_fid in row_idx_by_fid:
                    li, ri = row_idx_by_fid[left_fid], row_idx_by_fid[right_fid]
                    TL, TR = _row_to_T_cam(out[li]), _row_to_T_cam(out[ri])
                    dt_span = float(out[ri]["timestamp_s"]) - float(out[li]["timestamp_s"])
                    if TL is not None and TR is not None and 0.0 < dt_span <= 0.30 and (left_fid in corners_by_fid or right_fid in corners_by_fid):
                        miss_runs.append((left_fid, right_fid, list(cur_miss)))
                cur_miss = []

    if not miss_runs:
        return out, []

    needed_fids = set()
    for lf, rf, mf in miss_runs:
        needed_fids.update(range(lf, rf + 1))

    import av

    grays: Dict[int, np.ndarray] = {}
    max_need = max(needed_fids)
    cont = av.open(str(video_path))
    try:
        for idx, frame in enumerate(cont.decode(video=0)):
            if idx in needed_fids:
                grays[idx] = cv2.cvtColor(frame.to_ndarray(format="bgr24"), cv2.COLOR_BGR2GRAY)
            if idx >= max_need:
                break
    finally:
        cont.close()

    recovered_fids: List[int] = []
    for lf, rf, gap_fids in miss_runs:
        li, ri = row_idx_by_fid[lf], row_idx_by_fid[rf]
        TL, TR = _row_to_T_cam(out[li]), _row_to_T_cam(out[ri])
        assert TL is not None and TR is not None
        tL, tR = float(out[li]["timestamp_s"]), float(out[ri]["timestamp_s"])

        cL_map = corners_by_fid.get(lf, {})
        cR_map = corners_by_fid.get(rf, {})

        # Forward track from lf -> rf
        fwd_mids = sorted(m for m, arr in cL_map.items() if m in solver.corners3d_body and np.isfinite(arr).all())
        fwd_res: Dict[int, Tuple[np.ndarray, np.ndarray]] = {}
        if fwd_mids:
            ptsL = np.vstack([cL_map[m] for m in fwd_mids])
            fwd_res = _track_klt_sequence(grays, lf, +1, rf, ptsL, max_fb_err_px)

        # Backward track from rf -> lf
        bwd_mids = sorted(m for m, arr in cR_map.items() if m in solver.corners3d_body and np.isfinite(arr).all())
        bwd_res: Dict[int, Tuple[np.ndarray, np.ndarray]] = {}
        if bwd_mids:
            ptsR = np.vstack([cR_map[m] for m in bwd_mids])
            bwd_res = _track_klt_sequence(grays, rf, -1, lf, ptsR, max_fb_err_px)

        for gf in gap_fids:
            gi = row_idx_by_fid[gf]
            tg = float(out[gi]["timestamp_s"])
            u = (tg - tL) / max(1e-9, tR - tL)

            rec_corners: Dict[int, np.ndarray] = {}
            all_mids = sorted(set(fwd_mids) | set(bwd_mids))
            for mid in all_mids:
                c_f = c_b = None
                ok_f = ok_b = False
                if mid in fwd_mids and gf in fwd_res:
                    k = fwd_mids.index(mid)
                    pts, okv = fwd_res[gf]
                    if np.all(okv[4 * k : 4 * (k + 1)]):
                        c_f = pts[4 * k : 4 * (k + 1)]
                        ok_f = True
                if mid in bwd_mids and gf in bwd_res:
                    k = bwd_mids.index(mid)
                    pts, okv = bwd_res[gf]
                    if np.all(okv[4 * k : 4 * (k + 1)]):
                        c_b = pts[4 * k : 4 * (k + 1)]
                        ok_b = True
                if ok_f and ok_b and c_f is not None and c_b is not None:
                    # Gate large disagreement between forward and backward corner flow
                    if float(np.max(np.linalg.norm(c_f - c_b, axis=1))) <= 4.0:
                        rec_corners[mid] = (1.0 - u) * c_f + u * c_b
                elif ok_f and c_f is not None:
                    rec_corners[mid] = c_f
                elif ok_b and c_b is not None:
                    rec_corners[mid] = c_b

            if len(rec_corners) < 2:
                continue

            mids_use = sorted(rec_corners)
            obj = np.vstack([solver.corners3d_body[m] for m in mids_use]).astype(np.float64)
            img = np.vstack([rec_corners[m] for m in mids_use]).astype(np.float64)
            T_init = se3_slerp(TL, TR, u)
            rv0, tv0 = pm.T_to_rt(T_init)
            ok_pnp, rvec, tvec = cv2.solvePnP(
                obj.reshape(-1, 1, 3),
                img.reshape(-1, 1, 2),
                K,
                dist,
                rv0.copy(),
                tv0.copy(),
                True,
                cv2.SOLVEPNP_ITERATIVE,
            )
            if not ok_pnp:
                continue
            T_sol = pm.rt_to_T(rvec, tvec)
            T_sol[:3, :3] = pm.project_to_so3(T_sol[:3, :3])
            Info, reproj, sig_z = corner_jacobian_and_fisher(mids_use, rec_corners, T_sol, solver, K, dist)
            if not math.isfinite(reproj) or reproj > max_reproj_px or not math.isfinite(sig_z) or sig_z > 18.0:
                continue

            corners_by_fid[gf] = rec_corners
            q = R_to_quat(T_sol[:3, :3])
            rpy = rpy_zyx_from_R(T_sol[:3, :3])
            tcp = T_sol[:3, :3] @ TCP_LOCAL_MM + T_sol[:3, 3]
            tip = T_sol[:3, :3] @ TIP_LOCAL_MM + T_sol[:3, 3]
            out[gi].update(
                pose_status="OPTICAL_FLOW_PNP",
                measurement_source="DERIVED_BIDIR_CORNER_FLOW_PNP",
                used_marker_ids=";".join(str(m) for m in mids_use),
                x_mm=float(T_sol[0, 3]), y_mm=float(T_sol[1, 3]), z_mm=float(T_sol[2, 3]),
                roll_deg=float(rpy[0]), pitch_deg=float(rpy[1]), yaw_deg=float(rpy[2]),
                qx=float(q[0]), qy=float(q[1]), qz=float(q[2]), qw=float(q[3]),
                tcp_x_cam_mm=float(tcp[0]), tcp_y_cam_mm=float(tcp[1]), tcp_z_cam_mm=float(tcp[2]),
                tip_x_cam_mm=float(tip[0]), tip_y_cam_mm=float(tip[1]), tip_z_cam_mm=float(tip[2]),
                reprojection_error_px=float(reproj),
                fisher_sigma_z_mm=round(float(sig_z), 3),
                trust_tier="ACCEPTED_INTRINSIC",
                accepted_intrinsic=True,
                has_numerical_pose=True,
                review_required=False,
                trust_reason="DERIVED_SHORT_GAP_BIDIR_FLOW_PNP",
                review_reason="DERIVED_SHORT_GAP_BIDIR_FLOW_PNP",
                review_status="DERIVED_BIDIR_FLOW",
            )
            recovered_fids.append(gf)

    return out, recovered_fids


def run_fisher_se3_rts_smoother(
    rows: List[Dict[str, Any]],
    corners_by_fid: Dict[int, Dict[int, np.ndarray]],
    solver: pm.PolyhedralPoseSolver,
    K: np.ndarray,
    dist: np.ndarray,
    q_pos_mm2_s3: float = 1.8e5,
    q_rot_rad2_s3: float = 2.0e2,
) -> List[Optional[np.ndarray]]:
    """Run Fisher-weighted Lie-Group SE(3) constant-velocity RTS smoother over contiguous observed segments."""
    n = len(rows)
    T_meas_list: List[Optional[np.ndarray]] = [_row_to_T_cam(r) for r in rows]
    Info_list: List[Optional[np.ndarray]] = [None] * n
    reproj_raw: List[float] = [math.nan] * n

    for i, r in enumerate(rows):
        T = T_meas_list[i]
        if T is None:
            continue
        fid = int(r["frame_id"])
        c_map = corners_by_fid.get(fid, {})
        mids = [int(x) for x in str(r.get("used_marker_ids", "")).split(";") if x.strip().isdigit()]
        if not mids:
            mids = sorted(c_map.keys())
        Info, rep, _ = corner_jacobian_and_fisher(mids, c_map, T, solver, K, dist)
        st = str(r.get("pose_status", ""))
        src = str(r.get("measurement_source", ""))
        if "FLOW" in st or "FLOW" in src:
            Info = Info * 0.25
        elif len([m for m in mids if m in c_map]) <= 1:
            Info = Info * 0.40
        Info_list[i] = Info
        reproj_raw[i] = rep

    segments: List[List[int]] = []
    cur: List[int] = []
    for i, r in enumerate(rows):
        acc = T_meas_list[i] is not None and bool(r.get("accepted_intrinsic") in (True, "True", "true", "1", 1))
        if not acc:
            if cur:
                segments.append(cur)
                cur = []
            continue
        if cur:
            prev = rows[cur[-1]]
            dt = float(r["timestamp_s"]) - float(prev["timestamp_s"])
            if int(r["frame_id"]) != int(prev["frame_id"]) + 1 or dt <= 0.0 or dt > 0.08:
                segments.append(cur)
                cur = []
        cur.append(i)
    if cur:
        segments.append(cur)

    T_out: List[Optional[np.ndarray]] = [T.copy() if (T is not None and bool(r.get("accepted_intrinsic") in (True, "True", "true", "1", 1))) else None for r, T in zip(rows, T_meas_list)]

    q_diag = np.r_[np.full(3, q_pos_mm2_s3), np.full(3, q_rot_rad2_s3)]
    for seg in segments:
        m = len(seg)
        if m < 3:
            continue
        T_filt: List[np.ndarray] = [np.eye(4)] * m
        v_filt: List[np.ndarray] = [np.zeros(6)] * m
        P_filt: List[np.ndarray] = [np.eye(12)] * m
        T_pred_l: List[Optional[np.ndarray]] = [None] * m
        v_pred_l: List[Optional[np.ndarray]] = [None] * m
        P_pred_l: List[Optional[np.ndarray]] = [None] * m
        F_l: List[Optional[np.ndarray]] = [None] * m

        Info0 = Info_list[seg[0]]
        cov0_pose = np.linalg.inv(Info0 + np.diag([0.04, 0.04, 2e-3, 1.0, 1.0, 1.0]))
        cov0_pose = np.clip(cov0_pose, -1e4, 1e4)
        P0 = np.zeros((12, 12), dtype=np.float64)
        P0[:6, :6] = cov0_pose
        P0[6:, 6:] = np.diag([4e4, 4e4, 4e4, 40.0, 40.0, 40.0])

        T_filt[0] = T_meas_list[seg[0]].copy()  # type: ignore[union-attr]
        v_filt[0] = np.zeros(6, dtype=np.float64)
        P_filt[0] = P0

        for k in range(1, m):
            gi_prev = seg[k - 1]
            gi = seg[k]
            dt = float(rows[gi]["timestamp_s"]) - float(rows[gi_prev]["timestamp_s"])
            Tp = se3_exp(v_filt[k - 1] * dt) @ T_filt[k - 1]
            vp = v_filt[k - 1].copy()

            F = np.eye(12, dtype=np.float64)
            F[:6, 6:] = np.eye(6) * dt
            dt2 = dt * dt
            dt3 = dt2 * dt
            Q = np.zeros((12, 12), dtype=np.float64)
            Q[:6, :6] = np.diag(q_diag * (dt3 / 3.0))
            Q[:6, 6:] = np.diag(q_diag * (dt2 / 2.0))
            Q[6:, :6] = np.diag(q_diag * (dt2 / 2.0))
            Q[6:, 6:] = np.diag(q_diag * dt)
            Pp = F @ P_filt[k - 1] @ F.T + Q
            T_pred_l[k], v_pred_l[k], P_pred_l[k], F_l[k] = Tp, vp, Pp, F

            Tm = T_meas_list[gi]
            Info = Info_list[gi].copy()  # type: ignore[union-attr]
            y = se3_log(Tm @ se3_inv(Tp))
            mahal = float(y.T @ np.linalg.solve(Pp[:6, :6] + np.linalg.inv(Info), y))
            if mahal > 25.0:
                Info *= (25.0 / mahal)

            Pp_inv = np.linalg.inv(Pp)
            P_post_inv = Pp_inv.copy()
            P_post_inv[:6, :6] += Info
            P_post = np.linalg.inv(P_post_inv)
            rhs = np.zeros(12, dtype=np.float64)
            rhs[:6] = Info @ y
            dx = P_post @ rhs
            T_filt[k] = se3_exp(dx[:6]) @ Tp
            v_filt[k] = vp + dx[6:]
            P_filt[k] = P_post

        T_sm = [np.eye(4)] * m
        v_sm = [np.zeros(6)] * m
        T_sm[-1] = T_filt[-1]
        v_sm[-1] = v_filt[-1]
        for k in range(m - 2, -1, -1):
            G = P_filt[k] @ F_l[k + 1].T @ np.linalg.inv(P_pred_l[k + 1])  # type: ignore[arg-type, union-attr]
            dx_pose = se3_log(T_sm[k + 1] @ se3_inv(T_pred_l[k + 1]))  # type: ignore[arg-type]
            dx_vel = v_sm[k + 1] - v_pred_l[k + 1]  # type: ignore[operator]
            delta = G @ np.r_[dx_pose, dx_vel]
            T_sm[k] = se3_exp(delta[:6]) @ T_filt[k]
            v_sm[k] = v_filt[k] + delta[6:]

        for k, gi in enumerate(seg):
            T_out[gi] = T_sm[k]

    return T_out


def _compute_step_metrics(
    rows: List[Dict[str, Any]],
    T_cam_list: List[Optional[np.ndarray]],
    T_B0_cam: np.ndarray,
    reproj_list: List[float],
) -> Dict[str, Any]:
    dtips, dxyzs, drots = [], [], []
    spikes = 0
    for i in range(1, len(rows)):
        T0, T1 = T_cam_list[i - 1], T_cam_list[i]
        if T0 is None or T1 is None or int(rows[i]["frame_id"]) != int(rows[i - 1]["frame_id"]) + 1:
            continue
        B0 = T_B0_cam @ T0
        B1 = T_B0_cam @ T1
        dxyz = float(np.linalg.norm(B1[:3, 3] - B0[:3, 3]))
        tip0 = B0[:3, :3] @ TIP_LOCAL_MM + B0[:3, 3]
        tip1 = B1[:3, :3] @ TIP_LOCAL_MM + B1[:3, 3]
        dtip = float(np.linalg.norm(tip1 - tip0))
        drot = pm.geodesic_angle_deg(B0[:3, :3], B1[:3, :3])
        dtips.append(dtip)
        dxyzs.append(dxyz)
        drots.append(drot)
        if dtip > 8.0 or drot > 4.0:
            spikes += 1
    rep_fin = [x for x in reproj_list if math.isfinite(x)]
    return {
        "pair_count": len(dtips),
        "reproj_med_px": round(float(np.median(rep_fin)), 3) if rep_fin else None,
        "reproj_p95_px": round(float(np.percentile(rep_fin, 95)), 3) if rep_fin else None,
        "d_tip_p50_mm": round(float(np.median(dtips)), 3) if dtips else None,
        "d_tip_p95_mm": round(float(np.percentile(dtips, 95)), 3) if dtips else None,
        "d_tip_max_mm": round(float(np.max(dtips)), 3) if dtips else None,
        "d_b0_p50_mm": round(float(np.median(dxyzs)), 3) if dxyzs else None,
        "d_b0_p95_mm": round(float(np.percentile(dxyzs, 95)), 3) if dxyzs else None,
        "d_rot_p50_deg": round(float(np.median(drots)), 3) if drots else None,
        "d_rot_p95_deg": round(float(np.percentile(drots, 95)), 3) if drots else None,
        "d_rot_max_deg": round(float(np.max(drots)), 3) if drots else None,
        "spike_count_gt8mm_or_4deg": int(spikes),
    }


def refine_run_se3_rts(
    run_dir: Path | str,
    video_path: Optional[Path | str] = None,
    max_gap_frames: int = MAX_SHORT_GAP_FRAMES,
    tool_root: Optional[Path | str] = None,
    v41_config: Optional[Dict[str, Any]] = None,
    v41_out_dir: Optional[Path | str] = None,
) -> Dict[str, Any]:
    """Run bidirectional short-gap recovery + Fisher-SE(3) RTS smoothing on a completed run directory."""
    cfg41 = v41_config
    if cfg41 is None:
        cfg_path = (Path(tool_root) if tool_root else Path(__file__).resolve().parents[2]) / "configs" / "tool_config.json"
        cfg41 = json.loads(cfg_path.read_text(encoding="utf-8-sig")) if cfg_path.is_file() else {}
    if cfg41.get("v41_tu_the", False):
        if v41_out_dir is None:
            raise ValueError("v41_tu_the requires a fresh explicit v41_out_dir")
        return refine_run_v41_to_dir(run_dir, v41_out_dir, config=cfg41)
    rdir = Path(run_dir).resolve()
    manifest = json.loads((rdir / "manifest.json").read_text("utf-8-sig"))
    diag_rows = [json.loads(line) for line in (rdir / "trajectory_diagnostic.jsonl").open("r", encoding="utf-8") if line.strip()]
    diag_rows.sort(key=lambda r: int(r["frame_id"]))
    corners_by_fid = _load_corners_csv(rdir / "aruco_corners.csv")

    troot = Path(tool_root).resolve() if tool_root else Path(__file__).resolve().parents[2]
    geom_p = rdir / "configs" / "geometry_session_selfcal.json"  # accepted session layout (layout_selfcal.py)
    if not geom_p.is_file():
        geom_p = rdir / "configs" / "geometry.json"
    if not geom_p.is_file():
        geom_p = troot / "configs" / "marker_geometry_24face_transfer_40_47.json"
    cal_p = rdir / "configs" / "calibration_effective.json"
    if not cal_p.is_file():
        cal_p = troot / "configs" / "camera_calibration.json"

    solver = pm.PolyhedralPoseSolver(geom_p)
    cal = json.loads(cal_p.read_text("utf-8-sig"))
    K = np.asarray(cal["camera_matrix"], dtype=np.float64)
    dist = np.asarray(cal["dist_coeffs"], dtype=np.float64)

    vpath = Path(video_path) if video_path else (Path(manifest["source"]) if manifest.get("source") else None)
    if vpath is not None and not vpath.is_file():
        vpath = None

    ref_fid = int(manifest.get("reference_frame_id", 0))
    row_by_fid = {int(r["frame_id"]): i for i, r in enumerate(diag_rows)}
    T_cam_ref_raw = _row_to_T_cam(diag_rows[row_by_fid[ref_fid]])
    if T_cam_ref_raw is None:
        raise ValueError(f"Reference frame f{ref_fid} has no valid pose.")
    T_B0_cam_raw = se3_inv(T_cam_ref_raw)

    # Metrics before refinement (raw accepted B1)
    T_raw_acc = [
        _row_to_T_cam(r) if bool(r.get("accepted_intrinsic") in (True, "True", "true", "1", 1)) else None
        for r in diag_rows
    ]
    raw_rep = [float(r["reprojection_error_px"]) if T is not None and math.isfinite(float(r.get("reprojection_error_px", math.nan))) else math.nan for r, T in zip(diag_rows, T_raw_acc)]
    before_stats = _compute_step_metrics(diag_rows, T_raw_acc, T_B0_cam_raw, raw_rep)

    # Stage 1: short-gap bidirectional corner flow recovery
    rows_gap, recovered_fids = recover_short_gaps_bidir_flow(
        vpath, diag_rows, corners_by_fid, solver, K, dist, max_gap_frames=max_gap_frames
    )

    # Stage 2: Fisher-weighted SE(3) RTS smoother
    T_smooth = run_fisher_se3_rts_smoother(rows_gap, corners_by_fid, solver, K, dist)

    ref_T = T_smooth[row_by_fid[ref_fid]]
    if ref_T is None:
        ref_T = T_cam_ref_raw
    T_B0_cam = se3_inv(ref_T)

    # Build output rows preserving strict missing-data NaN semantics & DERIVED labeling
    out_rows: List[Dict[str, Any]] = []
    smooth_rep: List[float] = []
    for i, (r, T_c) in enumerate(zip(rows_gap, T_smooth)):
        rr = dict(r)
        fid = int(rr["frame_id"])
        rr["reference_frame_id"] = ref_fid
        rr["optimization_stage"] = "DERIVED_FISHER_SE3_RTS"
        rr["optimization_policy"] = "DERIVED_FISHER_SE3_RTS_WITH_SHORT_GAP_BIDIR_FLOW"
        if T_c is None:
            rr["accepted_intrinsic"] = False
            rr["coordinate_frame"] = "CAMERA_FRAME"
            smooth_rep.append(math.nan)
            out_rows.append(rr)
            continue

        # Recompute reprojection error and Fisher sigma_z under smoothed pose
        c_map = corners_by_fid.get(fid, {})
        mids = [int(x) for x in str(rr.get("used_marker_ids", "")).split(";") if x.strip().isdigit()]
        _, rep, sig_z = corner_jacobian_and_fisher(mids, c_map, T_c, solver, K, dist)
        smooth_rep.append(rep)

        T_rel = T_B0_cam @ T_c
        q_c = R_to_quat(T_c[:3, :3])
        rpy_c = rpy_zyx_from_R(T_c[:3, :3])
        tcp_c = T_c[:3, :3] @ TCP_LOCAL_MM + T_c[:3, 3]
        tip_c = T_c[:3, :3] @ TIP_LOCAL_MM + T_c[:3, 3]

        q_r = R_to_quat(T_rel[:3, :3])
        rpy_r = rpy_zyx_from_R(T_rel[:3, :3])
        tcp_r = T_rel[:3, :3] @ TCP_LOCAL_MM + T_rel[:3, 3]
        tip_r = T_rel[:3, :3] @ TIP_LOCAL_MM + T_rel[:3, 3]

        is_gap = fid in recovered_fids
        src_tag = "DERIVED_BIDIR_FLOW_AND_SE3_RTS" if is_gap else f"DERIVED_SE3_RTS({rr.get('measurement_source', 'MARKER')})"
        rr.update(
            accepted_intrinsic=True,
            has_numerical_pose=True,
            review_required=False,
            coordinate_frame=f"B0_FIXED_REF_f{ref_fid}",
            measurement_source=src_tag,
            trajectory_status="DERIVED_FISHER_SE3_RTS",
            trust_tier="ACCEPTED_INTRINSIC",
            review_reason="DERIVED_BIDIR_FLOW_SE3_RTS" if is_gap else "DERIVED_FISHER_SE3_RTS",
            x_mm=float(T_c[0, 3]), y_mm=float(T_c[1, 3]), z_mm=float(T_c[2, 3]),
            roll_deg=float(rpy_c[0]), pitch_deg=float(rpy_c[1]), yaw_deg=float(rpy_c[2]),
            qx=float(q_c[0]), qy=float(q_c[1]), qz=float(q_c[2]), qw=float(q_c[3]),
            tcp_x_cam_mm=float(tcp_c[0]), tcp_y_cam_mm=float(tcp_c[1]), tcp_z_cam_mm=float(tcp_c[2]),
            tip_x_cam_mm=float(tip_c[0]), tip_y_cam_mm=float(tip_c[1]), tip_z_cam_mm=float(tip_c[2]),
            x_rel_mm=float(T_rel[0, 3]), y_rel_mm=float(T_rel[1, 3]), z_rel_mm=float(T_rel[2, 3]),
            roll_rel_deg=float(rpy_r[0]), pitch_rel_deg=float(rpy_r[1]), yaw_rel_deg=float(rpy_r[2]),
            qx_rel=float(q_r[0]), qy_rel=float(q_r[1]), qz_rel=float(q_r[2]), qw_rel=float(q_r[3]),
            tcp_x_rel_mm=float(tcp_r[0]), tcp_y_rel_mm=float(tcp_r[1]), tcp_z_rel_mm=float(tcp_r[2]),
            tip_x_rel_mm=float(tip_r[0]), tip_y_rel_mm=float(tip_r[1]), tip_z_rel_mm=float(tip_r[2]),
            x_B0_mm=float(T_rel[0, 3]), y_B0_mm=float(T_rel[1, 3]), z_B0_mm=float(T_rel[2, 3]),
            roll_B0_deg=float(rpy_r[0]), pitch_B0_deg=float(rpy_r[1]), yaw_B0_deg=float(rpy_r[2]),
            nominal_tip_x_B0_mm=float(tip_r[0]), nominal_tip_y_B0_mm=float(tip_r[1]), nominal_tip_z_B0_mm=float(tip_r[2]),
            reprojection_error_px=float(rep) if math.isfinite(rep) else math.nan,
            fisher_sigma_z_mm=round(float(sig_z), 3) if math.isfinite(sig_z) else math.nan,
        )
        out_rows.append(rr)

    after_stats = _compute_step_metrics(out_rows, T_smooth, T_B0_cam, smooth_rep)
    out_dir = rdir / "se3_refined"
    out_dir.mkdir(parents=True, exist_ok=True)

    # Save manifest, CSV, JSONL, XLSX
    se3_manifest = dict(manifest)
    se3_manifest.update(
        optimization_stage="DERIVED_FISHER_SE3_RTS",
        trajectory_kind="DERIVED_FISHER_SE3_RTS_WITH_SHORT_GAP_BIDIR_FLOW",
        parent_raw_run_dir=str(rdir),
        recovered_short_gap_frames=recovered_fids,
        accepted_intrinsic_before=int(sum(1 for t in T_raw_acc if t is not None)),
        accepted_intrinsic_after=int(sum(1 for t in T_smooth if t is not None)),
        before_stats=before_stats,
        after_stats=after_stats,
    )
    (out_dir / "manifest.json").write_text(json.dumps(se3_manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    (out_dir / "se3_refinement_report.json").write_text(json.dumps(se3_manifest, ensure_ascii=False, indent=2), encoding="utf-8")

    # CSV (preserve column order while collecting union of optional keys like offline_pose_status)
    csv_cols: List[str] = []
    seen_cols = set()
    for r in out_rows:
        for k in r.keys():
            if k not in seen_cols:
                seen_cols.add(k)
                csv_cols.append(k)
    with (out_dir / "trajectory_se3_rts.csv").open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=csv_cols, extrasaction="ignore")
        w.writeheader()
        w.writerows(out_rows)

    with (out_dir / "trajectory_se3_rts.jsonl").open("w", encoding="utf-8") as f:
        for r in out_rows:
            clean_r = {k: (None if isinstance(v, float) and not math.isfinite(v) else v) for k, v in r.items()}
            f.write(json.dumps(clean_r, ensure_ascii=False) + "\n")

    xlsx_path = out_dir / "trajectory_se3_rts.xlsx"
    export_trajectory_excel(xlsx_path, out_rows, se3_manifest)

    return {
        "se3_dir": str(out_dir),
        "xlsx_path": str(xlsx_path),
        "csv_path": str(out_dir / "trajectory_se3_rts.csv"),
        "recovered_short_gap_frames": recovered_fids,
        "accepted_before": se3_manifest["accepted_intrinsic_before"],
        "accepted_after": se3_manifest["accepted_intrinsic_after"],
        "before_stats": before_stats,
        "after_stats": after_stats,
    }


def _load_obs_dicts_csv(corners_csv: Path) -> Dict[int, Dict[int, Dict[str, Any]]]:
    """Load corners CSV with observation source metadata for coupled SE(3) optimization."""
    out: Dict[int, Dict[int, Dict[str, Any]]] = {}
    if not corners_csv.is_file():
        return out
    with corners_csv.open("r", encoding="utf-8-sig", newline="") as f:
        for r in csv.DictReader(f):
            try:
                fid = int(r["frame_id"])
                mid = int(r["marker_id"])
                ci = int(r["corner_index"])
                x = float(r["x_px"])
                y = float(r["y_px"])
            except (KeyError, TypeError, ValueError):
                continue
            ent = out.setdefault(fid, {}).setdefault(
                mid,
                {
                    "corners": np.full((4, 2), np.nan, dtype=np.float64),
                    "source": str(r.get("source") or "NATIVE_1X"),
                },
            )
            if 0 <= ci < 4 and math.isfinite(x) and math.isfinite(y):
                ent["corners"][ci] = [x, y]
    for fid_map in list(out.keys()):
        for mid in list(out[fid_map].keys()):
            if not np.all(np.isfinite(out[fid_map][mid]["corners"])):
                del out[fid_map][mid]
    return out


def _blend_se3_candidates(cand_list: List[Tuple[np.ndarray, float]]) -> Optional[np.ndarray]:
    """Blend multiple SE(3) estimates cleanly on SO(3) x R^3 using normalized weights."""
    if not cand_list:
        return None
    if len(cand_list) == 1:
        return cand_list[0][0].copy()
    tot_w = sum(max(1e-6, float(w)) for _, w in cand_list)
    if tot_w <= 0.0:
        return cand_list[0][0].copy()
    R_ref = cand_list[0][0][:3, :3]
    rotvec_avg = np.zeros(3, dtype=np.float64)
    t_avg = np.zeros(3, dtype=np.float64)
    for T_i, w_i in cand_list:
        wn = max(1e-6, float(w_i)) / tot_w
        rotvec_avg += wn * Rotation.from_matrix(R_ref.T @ T_i[:3, :3]).as_rotvec()
        t_avg += wn * T_i[:3, 3]
    T_out = np.eye(4, dtype=np.float64)
    T_out[:3, :3] = pm.project_to_so3(R_ref @ Rotation.from_rotvec(rotvec_avg).as_matrix())
    T_out[:3, 3] = t_avg
    return T_out


def _validate_se3_and_depth(
    T: Optional[np.ndarray],
    obs_map: Dict[int, Dict[str, Any]],
    corners3d_body: Dict[int, np.ndarray],
    min_center_z_mm: float = 60.0,
    min_corner_z_mm: float = 50.0,
) -> Tuple[bool, str]:
    """Validate finite 4x4 SE(3) matrix and positive camera depth."""
    if T is None or not isinstance(T, np.ndarray) or T.shape != (4, 4) or not np.all(np.isfinite(T)):
        return False, "NON_FINITE_OR_INVALID_SHAPE"
    if not pm.check_se3(T).get("valid", False):
        return False, "INVALID_SO3_MATRIX"
    if float(T[2, 3]) <= min_center_z_mm:
        return False, f"NON_POSITIVE_OR_SHALLOW_Z({float(T[2, 3]):.2f})"
    for mid, ent in obs_map.items():
        if mid not in corners3d_body:
            continue
        pts_cam = (T[:3, :3] @ corners3d_body[mid].T).T + T[:3, 3]
        if float(np.min(pts_cam[:, 2])) <= min_corner_z_mm:
            return False, f"CORNER_BEHIND_CAMERA(mid={mid})"
    return True, "OK"


def _eval_obs_reproj_mean(
    T: np.ndarray,
    obs_map: Dict[int, Dict[str, Any]],
    corners3d_body: Dict[int, np.ndarray],
    K: np.ndarray,
    dist: np.ndarray,
) -> float:
    """Compute exact 2D corner mean reprojection error (px) over obs_map."""
    mids = [mid for mid in sorted(obs_map.keys()) if mid in corners3d_body]
    if not mids:
        return math.nan
    obj = np.vstack([corners3d_body[m] for m in mids]).astype(np.float64)
    img = np.vstack([obs_map[m]["corners"] for m in mids]).astype(np.float64)
    rv, tv = pm.T_to_rt(T)
    proj, _ = cv2.projectPoints(obj.reshape(-1, 1, 3), rv, tv, K, dist)
    errs = np.linalg.norm(img - proj.reshape(-1, 2), axis=1)
    return float(np.mean(errs)) if len(errs) else math.nan


def _classify_window_result(
    res: Dict[str, Any],
    obs_sub: List[Dict[int, Dict[str, Any]]],
    T_inits: List[np.ndarray],
    corners3d_body: Dict[int, np.ndarray],
    K: np.ndarray,
    dist: np.ndarray,
    max_post_opt_reproj_px: float,
) -> Tuple[str, str, float, float]:
    """Classify window solver result into CONVERGED / IMPROVED_NOT_CONVERGED / REJECTED with explicit metrics."""
    T_win = res.get("T_list")
    if not isinstance(T_win, list) or len(T_win) != len(T_inits):
        return "REJECTED", "INVALID_T_LIST_LENGTH", math.nan, math.nan
    if int(res.get("arithmetic_errors", 0)) > 0:
        return "REJECTED", "ARITHMETIC_ERROR", math.nan, math.nan

    obj_before = (res.get("obj_before") or {}).get("total")
    obj_after = (res.get("obj_after") or {}).get("total")
    if obj_before is not None and obj_after is not None:
        if not (math.isfinite(float(obj_before)) and math.isfinite(float(obj_after))):
            return "REJECTED", "NON_FINITE_OBJECTIVE", math.nan, math.nan
        if float(obj_after) > float(obj_before) + 1e-9:
            return "REJECTED", "OBJECTIVE_INCREASED", math.nan, math.nan

    max_rep_before = 0.0
    max_rep_after = 0.0
    for k, T_k in enumerate(T_win):
        ok_phys, phys_reason = _validate_se3_and_depth(T_k, obs_sub[k], corners3d_body)
        if not ok_phys:
            return "REJECTED", f"FRAME_{k}_{phys_reason}", math.nan, math.nan
        rb = _eval_obs_reproj_mean(T_inits[k], obs_sub[k], corners3d_body, K, dist)
        ra = _eval_obs_reproj_mean(T_k, obs_sub[k], corners3d_body, K, dist)
        if not math.isfinite(ra):
            return "REJECTED", f"FRAME_{k}_NON_FINITE_REPROJ", math.nan, math.nan
        max_rep_before = max(max_rep_before, rb if math.isfinite(rb) else 0.0)
        max_rep_after = max(max_rep_after, ra)

    # Guard against visual degradation beyond tolerated ceiling
    if max_rep_after > max(max_post_opt_reproj_px, max_rep_before + 4.0):
        return "REJECTED", f"POST_OPT_REPROJ_EXPLOSION({max_rep_after:.2f}px)", max_rep_before, max_rep_after

    converged = bool(res.get("converged", False))
    acc_steps = int(res.get("accepted_steps", 0))
    if converged and bool(res.get("opt_success", False)):
        return "CONVERGED", "OK", max_rep_before, max_rep_after
    if acc_steps > 0 and obj_before is not None and obj_after is not None and float(obj_after) < float(obj_before) - 1e-6:
        return "IMPROVED_NOT_CONVERGED", "MAX_ITERS_WITH_IMPROVEMENT", max_rep_before, max_rep_after
    return "REJECTED", str(res.get("status") or "SOLVER_NO_IMPROVEMENT"), max_rep_before, max_rep_after


def run_windowed_coupled_se3_optimization(
    diag_rows: List[Dict[str, Any]],
    obs_dicts_by_fid: Dict[int, Dict[int, Dict[str, Any]]],
    solver: pm.PolyhedralPoseSolver,
    K: np.ndarray,
    dist: np.ndarray,
    *,
    huber_px: float = 2.0,
    weight_scale: float = 1.0,
    win_len: int = 45,
    stride: int = 30,
    max_gap_s: float = 0.08,
    sigma_accel_pos_mm_s2: float = 1200.0,
    sigma_accel_rot_rad_s2: float = 18.0,
    max_iters: int = 10,
    max_post_opt_reproj_px: float = 8.0,
    max_blend_reproj_px: float = 8.0,
    max_blend_reproj_degrade_px: float = 1.5,
    solver_fn: Optional[Any] = None,
) -> Dict[str, Any]:
    """Run coupled 2D-reprojection + real-time SE(3) optimization across contiguous segments with strict acceptance."""
    from .temporal24 import optimize_temporal_se3_segment_audited

    opt_fn = solver_fn or optimize_temporal_se3_segment_audited
    n = len(diag_rows)
    T_raw: List[Optional[np.ndarray]] = [_row_to_T_cam(r) for r in diag_rows]
    # Split into contiguous valid segments where timestamps are close and corners exist
    segments: List[List[int]] = []
    cur: List[int] = []
    for i, r in enumerate(diag_rows):
        fid = int(r["frame_id"])
        T_i = T_raw[i]
        mids = sorted(obs_dicts_by_fid.get(fid, {}).keys())
        has_obs = any(mid in solver.corners3d_body for mid in mids)
        ok_i = T_i is not None and has_obs and bool(r.get("accepted_intrinsic") in (True, "True", "true", "1", 1))
        if not ok_i:
            if cur:
                segments.append(cur)
                cur = []
            continue
        if cur:
            dt = float(r.get("timestamp_s", 0.0)) - float(diag_rows[cur[-1]].get("timestamp_s", 0.0))
            if dt <= 1e-5 or dt > max_gap_s:
                segments.append(cur)
                cur = [i]
                continue
        cur.append(i)
    if cur:
        segments.append(cur)

    # Store (T_cand, blend_weight, win_class, win_idx, is_boundary_in_win)
    cand_by_idx: Dict[int, List[Tuple[np.ndarray, float, str, int, bool]]] = {}
    window_logs: List[Dict[str, Any]] = []
    window_boundaries: set[int] = set()
    status_counts = {"CONVERGED": 0, "IMPROVED_NOT_CONVERGED": 0, "REJECTED": 0}
    win_counter = 0

    for seg in segments:
        m = len(seg)
        if m < 3:
            continue
        starts = list(range(0, max(1, m - win_len + 1), max(1, stride)))
        if starts[-1] + win_len < m:
            starts.append(max(0, m - win_len))
        for st in starts:
            ed = min(m, st + win_len)
            sub_idx = seg[st:ed]
            if len(sub_idx) < 3:
                continue
            win_counter += 1
            window_boundaries.add(sub_idx[0])
            window_boundaries.add(sub_idx[-1])
            seg_recs = [diag_rows[idx] for idx in sub_idx]
            T_inits = [T_raw[idx].copy() for idx in sub_idx]  # type: ignore[union-attr]
            obs_sub = [
                {
                    mid: obs_dicts_by_fid[int(diag_rows[idx]["frame_id"])][mid]
                    for mid in sorted(obs_dicts_by_fid.get(int(diag_rows[idx]["frame_id"]), {}).keys())
                    if mid in solver.corners3d_body
                }
                for idx in sub_idx
            ]
            res = opt_fn(
                seg_recs,
                T_inits,
                obs_sub,
                solver.corners3d_body,
                K,
                dist,
                weight_scale=weight_scale,
                sigma_accel_pos_mm_s2=sigma_accel_pos_mm_s2,
                sigma_accel_rot_rad_s2=sigma_accel_rot_rad_s2,
                huber_px=huber_px,
                huber_motion=2.0,
                max_iters=max_iters,
            )
            win_cls, cls_reason, rep_b_max, rep_a_max = _classify_window_result(
                res, obs_sub, T_inits, solver.corners3d_body, K, dist, max_post_opt_reproj_px
            )
            status_counts[win_cls] += 1

            accepted_into_blend = win_cls in ("CONVERGED", "IMPROVED_NOT_CONVERGED")
            if accepted_into_blend:
                T_win = res["T_list"]
                w_len = len(sub_idx)
                for local_k, global_i in enumerate(sub_idx):
                    u = (local_k + 0.5) / float(w_len)
                    w_blend = max(0.15, 1.0 - abs(2.0 * u - 1.0))
                    is_bnd = local_k in (0, w_len - 1)
                    cand_by_idx.setdefault(global_i, []).append((T_win[local_k], w_blend, win_cls, win_counter, is_bnd))

            window_logs.append(
                {
                    "window_id": win_counter,
                    "frame_range": res.get("frame_range", [int(seg_recs[0]["frame_id"]), int(seg_recs[-1]["frame_id"])]),
                    "solver_status_raw": res.get("status"),
                    "window_classification": win_cls,
                    "classification_reason": cls_reason,
                    "accepted_into_blend": accepted_into_blend,
                    "iterations": int(res.get("iterations", 0)),
                    "accepted_steps": int(res.get("accepted_steps", 0)),
                    "rejected_steps": int(res.get("rejected_steps", 0)),
                    "arithmetic_errors": int(res.get("arithmetic_errors", 0)),
                    "max_reproj_before_px": round(rep_b_max, 4) if math.isfinite(rep_b_max) else None,
                    "max_reproj_after_px": round(rep_a_max, 4) if math.isfinite(rep_a_max) else None,
                    "obj_before": res.get("obj_before"),
                    "obj_after": res.get("obj_after"),
                }
            )

    T_out: List[Optional[np.ndarray]] = []
    frame_opt_meta: List[Dict[str, Any]] = []
    overlap_disagree_pos_mm: List[float] = []
    overlap_disagree_rot_deg: List[float] = []
    overlap_reproj_vals: List[float] = []
    raw_fallback_count = 0
    post_blend_reject_count = 0

    for i in range(n):
        r = diag_rows[i]
        fid = int(r["frame_id"])
        raw_acc = bool(r.get("accepted_intrinsic") in (True, "True", "true", "1", 1))
        obs_i = {
            mid: obs_dicts_by_fid[fid][mid]
            for mid in sorted(obs_dicts_by_fid.get(fid, {}).keys())
            if mid in solver.corners3d_body
        }
        T_r = T_raw[i]
        raw_rep_i = _eval_obs_reproj_mean(T_r, obs_i, solver.corners3d_body, K, dist) if (T_r is not None and obs_i) else math.nan

        if i in cand_by_idx:
            cands = cand_by_idx[i]
            if len(cands) > 1:
                for ci in range(1, len(cands)):
                    T0, Tc = cands[0][0], cands[ci][0]
                    overlap_disagree_pos_mm.append(float(np.linalg.norm(Tc[:3, 3] - T0[:3, 3])))
                    ang_d = float(np.degrees(np.linalg.norm(Rotation.from_matrix(T0[:3, :3].T @ Tc[:3, :3]).as_rotvec())))
                    overlap_disagree_rot_deg.append(ang_d)

            cand_pairs = [(c[0], c[1]) for c in cands]
            T_blend = _blend_se3_candidates(cand_pairs)
            ok_phys, phys_reason = _validate_se3_and_depth(T_blend, obs_i, solver.corners3d_body)
            rep_blend = _eval_obs_reproj_mean(T_blend, obs_i, solver.corners3d_body, K, dist) if ok_phys else math.nan
            cand_reps = [_eval_obs_reproj_mean(c[0], obs_i, solver.corners3d_body, K, dist) for c in cands]
            best_cand_rep = min((rv for rv in cand_reps if math.isfinite(rv)), default=math.nan)
            ref_ceiling = max(
                max_blend_reproj_px,
                min((rv for rv in (raw_rep_i, best_cand_rep) if math.isfinite(rv)), default=max_blend_reproj_px) + max_blend_reproj_degrade_px,
            )

            blend_ok = bool(
                ok_phys
                and math.isfinite(rep_blend)
                and rep_blend <= ref_ceiling
                and (not math.isfinite(best_cand_rep) or rep_blend <= best_cand_rep + max_blend_reproj_degrade_px)
            )
            if blend_ok and T_blend is not None:
                T_out.append(T_blend)
                best_cls = "COUPLED_OPT_CONVERGED" if any(c[2] == "CONVERGED" for c in cands) else "COUPLED_OPT_IMPROVED_NOT_CONVERGED"
                if len(cands) > 1:
                    overlap_reproj_vals.append(rep_blend)
                frame_opt_meta.append({
                    "candidate_status": best_cls,
                    "optimization_valid": True,
                    "is_raw_fallback": False,
                    "raw_fallback_reason": "",
                    "in_overlap": len(cands) > 1,
                    "at_window_boundary": i in window_boundaries,
                    "post_blend_reproj_px": round(rep_blend, 4),
                    "n_window_candidates": len(cands),
                })
            else:
                # Post-blend failed gate: try single highest-weight valid candidate before falling back to Raw
                chosen_single: Optional[Tuple[np.ndarray, float, str, int, bool]] = None
                for c in sorted(cands, key=lambda x: x[1], reverse=True):
                    ok_s, _ = _validate_se3_and_depth(c[0], obs_i, solver.corners3d_body)
                    rs = _eval_obs_reproj_mean(c[0], obs_i, solver.corners3d_body, K, dist) if ok_s else math.nan
                    if ok_s and math.isfinite(rs) and rs <= max_blend_reproj_px:
                        chosen_single = c
                        rep_s = rs
                        break
                if chosen_single is not None:
                    T_out.append(chosen_single[0].copy())
                    if len(cands) > 1:
                        overlap_reproj_vals.append(rep_s)
                    frame_opt_meta.append({
                        "candidate_status": f"COUPLED_OPT_{chosen_single[2]}",
                        "optimization_valid": True,
                        "is_raw_fallback": False,
                        "raw_fallback_reason": "BLEND_DEGRADED_USED_BEST_SINGLE_WINDOW",
                        "in_overlap": len(cands) > 1,
                        "at_window_boundary": i in window_boundaries,
                        "post_blend_reproj_px": round(rep_s, 4),
                        "n_window_candidates": len(cands),
                    })
                else:
                    post_blend_reject_count += 1
                    raw_fallback_count += 1
                    fb_reason = f"POST_BLEND_GATE_FAILED({phys_reason if not ok_phys else f'reproj={rep_blend:.2f}px>{ref_ceiling:.2f}px'})"
                    ok_raw_phys, _ = _validate_se3_and_depth(T_r, obs_i, solver.corners3d_body) if T_r is not None else (False, "NO_RAW")
                    T_out.append(T_r.copy() if (ok_raw_phys and raw_acc and T_r is not None) else None)
                    frame_opt_meta.append({
                        "candidate_status": "RAW_FALLBACK",
                        "optimization_valid": False,
                        "is_raw_fallback": True,
                        "raw_fallback_reason": fb_reason,
                        "in_overlap": len(cands) > 1,
                        "at_window_boundary": i in window_boundaries,
                        "post_blend_reproj_px": round(rep_blend, 4) if math.isfinite(rep_blend) else None,
                        "n_window_candidates": len(cands),
                    })
        elif T_r is not None and raw_acc:
            raw_fallback_count += 1
            reason = "NO_ACCEPTED_WINDOW_SOLVE" if obs_i else "NO_VALID_CORNERS_OR_SEGMENT_TOO_SHORT"
            ok_raw_phys, raw_p_reason = _validate_se3_and_depth(T_r, obs_i, solver.corners3d_body) if obs_i else (pm.check_se3(T_r).get("valid", False) and float(T_r[2, 3]) > 60.0, "CHECK_SE3")
            T_out.append(T_r.copy() if ok_raw_phys else None)
            frame_opt_meta.append({
                "candidate_status": "RAW_FALLBACK" if ok_raw_phys else "NOT_VALID",
                "optimization_valid": False,
                "is_raw_fallback": bool(ok_raw_phys),
                "raw_fallback_reason": reason if ok_raw_phys else f"RAW_INVALID({raw_p_reason})",
                "in_overlap": False,
                "at_window_boundary": i in window_boundaries,
                "post_blend_reproj_px": round(raw_rep_i, 4) if math.isfinite(raw_rep_i) else None,
                "n_window_candidates": 0,
            })
        else:
            T_out.append(None)
            frame_opt_meta.append({
                "candidate_status": "NOT_VALID",
                "optimization_valid": False,
                "is_raw_fallback": False,
                "raw_fallback_reason": "RAW_NOT_ACCEPTED_OR_LOST",
                "in_overlap": False,
                "at_window_boundary": False,
                "post_blend_reproj_px": None,
                "n_window_candidates": 0,
            })

    # Boundary step diagnostics across accepted boundary frames
    bnd_step_tip_mm: List[float] = []
    bnd_step_rot_deg: List[float] = []
    for idx_b in sorted(window_boundaries):
        if idx_b <= 0 or T_out[idx_b] is None or T_out[idx_b - 1] is None:
            continue
        dt = float(diag_rows[idx_b].get("timestamp_s", 0.0)) - float(diag_rows[idx_b - 1].get("timestamp_s", 0.0))
        if int(diag_rows[idx_b]["frame_id"]) == int(diag_rows[idx_b - 1]["frame_id"]) + 1 and 1e-5 < dt <= max_gap_s:
            t0 = T_out[idx_b - 1][:3, :3] @ TIP_LOCAL_MM + T_out[idx_b - 1][:3, 3]
            t1 = T_out[idx_b][:3, :3] @ TIP_LOCAL_MM + T_out[idx_b][:3, 3]
            bnd_step_tip_mm.append(float(np.linalg.norm(t1 - t0)))
            ang = float(np.degrees(np.linalg.norm(Rotation.from_matrix(T_out[idx_b - 1][:3, :3].T @ T_out[idx_b][:3, :3]).as_rotvec())))
            bnd_step_rot_deg.append(ang)

    boundary_overlap_quality = {
        "overlap_frames_count": int(sum(1 for m in frame_opt_meta if m["in_overlap"])),
        "boundary_frames_count": int(len(window_boundaries)),
        "overlap_max_cand_disagreement_mm": round(max(overlap_disagree_pos_mm), 4) if overlap_disagree_pos_mm else 0.0,
        "overlap_max_cand_disagreement_deg": round(max(overlap_disagree_rot_deg), 4) if overlap_disagree_rot_deg else 0.0,
        "overlap_post_blend_reproj_max_px": round(max(overlap_reproj_vals), 4) if overlap_reproj_vals else None,
        "boundary_max_step_tip_mm": round(max(bnd_step_tip_mm), 4) if bnd_step_tip_mm else None,
        "boundary_max_step_rot_deg": round(max(bnd_step_rot_deg), 4) if bnd_step_rot_deg else None,
        "post_blend_reject_count": int(post_blend_reject_count),
        "raw_fallback_count": int(raw_fallback_count),
    }

    return {
        "T_list": T_out,
        "T_raw": T_raw,
        "frame_opt_meta": frame_opt_meta,
        "segments_count": len(segments),
        "windows_count": len(window_logs),
        "window_status_counts": status_counts,
        "boundary_overlap_quality": boundary_overlap_quality,
        "window_logs": window_logs,
        "huber_px": float(huber_px),
        "weight_scale": float(weight_scale),
        "win_len": int(win_len),
        "stride": int(stride),
    }


def refine_run_se3_coupled_to_dir(
    run_dir: Path | str,
    out_dir: Path | str,
    *,
    tool_root: Optional[Path | str] = None,
    huber_px: float = 2.0,
    weight_scale: float = 1.0,
    win_len: int = 45,
    stride: int = 30,
    b0_mode: str = "LOCKED_BASELINE_B0",
    max_accept_reproj_px: float = 6.0,
    max_reject_reproj_px: float = 12.0,
) -> Dict[str, Any]:
    """Run locked coupled windowed SE(3) optimization into a NEW directory with strict acceptance & B0 locking."""
    if b0_mode not in ("LOCKED_BASELINE_B0", "REESTIMATED_B0"):
        raise ValueError(f"Unsupported b0_mode={b0_mode}; expected 'LOCKED_BASELINE_B0' or 'REESTIMATED_B0'.")

    rdir = Path(run_dir).resolve()
    odir = Path(out_dir).resolve()
    odir.mkdir(parents=True, exist_ok=True)

    manifest = json.loads((rdir / "manifest.json").read_text("utf-8-sig"))
    diag_rows = [json.loads(line) for line in (rdir / "trajectory_diagnostic.jsonl").open("r", encoding="utf-8") if line.strip()]
    diag_rows.sort(key=lambda r: int(r["frame_id"]))
    corners_by_fid = _load_corners_csv(rdir / "aruco_corners.csv")
    obs_dicts_by_fid = _load_obs_dicts_csv(rdir / "aruco_corners.csv")

    troot = Path(tool_root).resolve() if tool_root else Path(__file__).resolve().parents[2]
    geom_p = rdir / "configs" / "geometry_session_selfcal.json"  # accepted session layout (layout_selfcal.py)
    if not geom_p.is_file():
        geom_p = rdir / "configs" / "geometry.json"
    if not geom_p.is_file():
        geom_p = troot / "configs" / "marker_geometry_24face_transfer_40_47.json"
    cal_p = rdir / "configs" / "calibration_effective.json"
    if not cal_p.is_file():
        cal_p = troot / "configs" / "camera_calibration.json"

    solver = pm.PolyhedralPoseSolver(geom_p)
    cal = json.loads(cal_p.read_text("utf-8-sig"))
    K = np.asarray(cal["camera_matrix"], dtype=np.float64)
    dist = np.asarray(cal["dist_coeffs"], dtype=np.float64)

    ref_fid = int(manifest.get("reference_frame_id", 0))
    row_by_fid = {int(r["frame_id"]): i for i, r in enumerate(diag_rows)}
    T_cam_ref_raw = _row_to_T_cam(diag_rows[row_by_fid[ref_fid]])
    if T_cam_ref_raw is None:
        raise ValueError(f"Reference frame f{ref_fid} has no valid pose.")
    T_B0locked_cam = se3_inv(T_cam_ref_raw)

    T_raw_acc = [
        _row_to_T_cam(r) if bool(r.get("accepted_intrinsic") in (True, "True", "true", "1", 1)) else None
        for r in diag_rows
    ]
    raw_rep = [
        float(r["reprojection_error_px"])
        if T is not None and math.isfinite(float(r.get("reprojection_error_px", math.nan)))
        else math.nan
        for r, T in zip(diag_rows, T_raw_acc)
    ]
    before_stats = _compute_step_metrics(diag_rows, T_raw_acc, T_B0locked_cam, raw_rep)

    opt_res = run_windowed_coupled_se3_optimization(
        diag_rows,
        obs_dicts_by_fid,
        solver,
        K,
        dist,
        huber_px=huber_px,
        weight_scale=weight_scale,
        win_len=win_len,
        stride=stride,
    )
    T_coupled = opt_res["T_list"]
    frame_meta = opt_res["frame_opt_meta"]

    ref_T_coupled = T_coupled[row_by_fid[ref_fid]]
    if ref_T_coupled is None:
        ref_T_coupled = T_cam_ref_raw
    T_B0reest_cam = se3_inv(ref_T_coupled)
    T_B0locked_B0reest = T_B0locked_cam @ se3_inv(T_B0reest_cam)
    b0_shift_xyz = T_B0locked_B0reest[:3, 3].tolist()
    b0_shift_rpy = list(rpy_zyx_from_R(T_B0locked_B0reest[:3, :3]))
    b0_shift_rot_deg = float(np.degrees(np.linalg.norm(Rotation.from_matrix(T_B0locked_B0reest[:3, :3]).as_rotvec())))

    if b0_mode == "LOCKED_BASELINE_B0":
        T_B0_cam = T_B0locked_cam
        b0_version = "LOCKED_BASELINE_B0_V1"
        coord_frame_label = f"B0_FIXED_LOCKED_BASELINE_f{ref_fid}"
    else:
        T_B0_cam = T_B0reest_cam
        b0_version = "REESTIMATED_B0_COUPLED_V1"
        coord_frame_label = f"B0_REESTIMATED_COUPLED_f{ref_fid}"

    out_rows: List[Dict[str, Any]] = []
    coupled_rep_all_accepted: List[float] = []
    T_downstream: List[Optional[np.ndarray]] = []
    gate_counts = {"ACCEPTED": 0, "REVIEW_REQUIRED": 0, "REJECTED": 0, "LOST": 0}

    for r, T_c, fmeta in zip(diag_rows, T_coupled, frame_meta):
        rr = dict(r)
        fid = int(rr["frame_id"])
        raw_obs_src = str(r.get("observation_source") or r.get("measurement_source") or "NONE")
        raw_pose_st = str(r.get("pose_status", "TRACKING_LOST"))
        rr["reference_frame_id"] = ref_fid
        rr["b0_mode"] = b0_mode
        rr["b0_reference_version"] = b0_version
        rr["observation_source"] = raw_obs_src
        rr["optimization_stage"] = "DERIVED_COUPLED_WINDOWED_SE3_BA"
        rr["optimization_policy"] = f"WINDOWED_COUPLED_SE3_HUBER_{huber_px}_W_{weight_scale}"

        c_map = corners_by_fid.get(fid, {})
        mids_all = [mid for mid in sorted(c_map.keys()) if mid in solver.corners3d_body]
        mids_used = [int(x) for x in str(r.get("used_marker_ids", "")).split(";") if x.strip().isdigit() and int(x) in c_map and int(x) in solver.corners3d_body]
        obs_valid = bool(len(mids_all) >= 1 and raw_pose_st in VALID_POSE_STATUSES)
        num_pose_avail = bool(T_c is not None and np.all(np.isfinite(T_c)) and float(T_c[2, 3]) > 60.0 and pm.check_se3(T_c).get("valid", False))
        opt_valid = bool(fmeta["optimization_valid"])

        rr["observation_valid"] = obs_valid
        rr["numerical_pose_available"] = num_pose_avail
        rr["optimization_valid"] = opt_valid
        rr["in_window_overlap"] = bool(fmeta["in_overlap"])
        rr["at_window_boundary"] = bool(fmeta["at_window_boundary"])

        if not num_pose_avail or T_c is None:
            decision = "LOST" if raw_pose_st == "TRACKING_LOST" else "REJECTED"
            gate_counts[decision] += 1
            est_src = "RAW_FALLBACK_LOST" if fmeta["is_raw_fallback"] else "NONE"
            rr.update(
                accepted_intrinsic=False,
                accepted_for_downstream=False,
                has_numerical_pose=False,
                review_required=(decision == "REJECTED"),
                acceptance_decision=decision,
                coordinate_frame="CAMERA_FRAME",
                estimate_source=est_src,
                measurement_source=raw_obs_src,
                trajectory_status="RAW_FALLBACK" if fmeta["is_raw_fallback"] else raw_pose_st,
                trust_tier="LOST_OR_NOT_PROCESSED" if decision == "LOST" else "REJECTED_INVALID_POSE",
                review_reason=fmeta["raw_fallback_reason"] or "NO_NUMERICAL_POSE",
            )
            coupled_rep_all_accepted.append(math.nan)
            T_downstream.append(None)
            out_rows.append(rr)
            continue

        _, rep_all, sig_z = corner_jacobian_and_fisher(mids_all, c_map, T_c, solver, K, dist)
        _, rep_used, _ = corner_jacobian_and_fisher(mids_used, c_map, T_c, solver, K, dist) if mids_used else (None, math.nan, math.nan)

        reasons: List[str] = []
        if fmeta["is_raw_fallback"]:
            reasons.append(f"RAW_FALLBACK({fmeta['raw_fallback_reason']})")
        if not obs_valid:
            reasons.append("OBSERVATION_NOT_VALID")
        if raw_pose_st == "SINGLE_MARKER_AMBIGUOUS":
            reasons.append("SINGLE_MARKER_AMBIGUOUS")
        if len(mids_all) <= 1 and (not math.isfinite(rep_all) or rep_all > 4.0):
            reasons.append(f"WEAK_SINGLE_MARKER_REPROJ({rep_all:.2f}px)")

        if not math.isfinite(rep_all) or rep_all > max_reject_reproj_px:
            decision = "REJECTED"
            reasons.append(f"HIGH_REPROJ_GT_{max_reject_reproj_px:.1f}PX({rep_all:.2f}px)")
        elif rep_all > max_accept_reproj_px or fmeta["is_raw_fallback"] or reasons:
            decision = "REVIEW_REQUIRED"
            if rep_all > max_accept_reproj_px:
                reasons.append(f"HIGH_REPROJ_GT_{max_accept_reproj_px:.1f}PX({rep_all:.2f}px)")
        else:
            decision = "ACCEPTED"

        gate_counts[decision] += 1
        accepted_down = decision == "ACCEPTED"
        review_req = decision in ("REVIEW_REQUIRED", "REJECTED")

        if fmeta["is_raw_fallback"]:
            est_src = f"RAW_FALLBACK({fmeta['raw_fallback_reason']})"
            traj_st = "RAW_FALLBACK"
            meas_src = raw_obs_src
        else:
            est_src = f"COUPLED_WINDOWED_SE3_BA({fmeta['candidate_status']})"
            traj_st = "DERIVED_COUPLED_WINDOWED_SE3_BA" if accepted_down else f"DERIVED_COUPLED_{decision}"
            meas_src = f"DERIVED_COUPLED_SE3_FROM_{raw_obs_src}"

        trust_tier = (
            "ACCEPTED_INTRINSIC"
            if decision == "ACCEPTED"
            else ("REVIEW_REQUIRED_RAW_FALLBACK" if fmeta["is_raw_fallback"] else f"{decision}_HIGH_RESIDUAL_OR_FLAG")
        )
        review_reason = "; ".join(reasons) if reasons else fmeta["candidate_status"]

        T_rel = T_B0_cam @ T_c
        q_c = R_to_quat(T_c[:3, :3])
        rpy_c = rpy_zyx_from_R(T_c[:3, :3])
        tcp_c = T_c[:3, :3] @ TCP_LOCAL_MM + T_c[:3, 3]
        tip_c = T_c[:3, :3] @ TIP_LOCAL_MM + T_c[:3, 3]

        q_r = R_to_quat(T_rel[:3, :3])
        rpy_r = rpy_zyx_from_R(T_rel[:3, :3])
        tcp_r = T_rel[:3, :3] @ TCP_LOCAL_MM + T_rel[:3, 3]
        tip_r = T_rel[:3, :3] @ TIP_LOCAL_MM + T_rel[:3, 3]

        rr.update(
            accepted_intrinsic=accepted_down,
            accepted_for_downstream=accepted_down,
            has_numerical_pose=True,
            review_required=review_req,
            acceptance_decision=decision,
            coordinate_frame=coord_frame_label,
            estimate_source=est_src,
            measurement_source=meas_src,
            trajectory_status=traj_st,
            trust_tier=trust_tier,
            review_reason=review_reason,
            x_mm=float(T_c[0, 3]), y_mm=float(T_c[1, 3]), z_mm=float(T_c[2, 3]),
            roll_deg=float(rpy_c[0]), pitch_deg=float(rpy_c[1]), yaw_deg=float(rpy_c[2]),
            qx=float(q_c[0]), qy=float(q_c[1]), qz=float(q_c[2]), qw=float(q_c[3]),
            tcp_x_cam_mm=float(tcp_c[0]), tcp_y_cam_mm=float(tcp_c[1]), tcp_z_cam_mm=float(tcp_c[2]),
            tip_x_cam_mm=float(tip_c[0]), tip_y_cam_mm=float(tip_c[1]), tip_z_cam_mm=float(tip_c[2]),
            x_rel_mm=float(T_rel[0, 3]), y_rel_mm=float(T_rel[1, 3]), z_rel_mm=float(T_rel[2, 3]),
            roll_rel_deg=float(rpy_r[0]), pitch_rel_deg=float(rpy_r[1]), yaw_rel_deg=float(rpy_r[2]),
            qx_rel=float(q_r[0]), qy_rel=float(q_r[1]), qz_rel=float(q_r[2]), qw_rel=float(q_r[3]),
            tcp_x_rel_mm=float(tcp_r[0]), tcp_y_rel_mm=float(tcp_r[1]), tcp_z_rel_mm=float(tcp_r[2]),
            tip_x_rel_mm=float(tip_r[0]), tip_y_rel_mm=float(tip_r[1]), tip_z_rel_mm=float(tip_r[2]),
            x_B0_mm=float(T_rel[0, 3]), y_B0_mm=float(T_rel[1, 3]), z_B0_mm=float(T_rel[2, 3]),
            roll_B0_deg=float(rpy_r[0]), pitch_B0_deg=float(rpy_r[1]), yaw_B0_deg=float(rpy_r[2]),
            nominal_tip_x_B0_mm=float(tip_r[0]), nominal_tip_y_B0_mm=float(tip_r[1]), nominal_tip_z_B0_mm=float(tip_r[2]),
            reprojection_error_px=float(rep_all) if math.isfinite(rep_all) else math.nan,
            reprojection_error_used_px=float(rep_used) if math.isfinite(rep_used) else math.nan,
            fisher_sigma_z_mm=round(float(sig_z), 3) if math.isfinite(sig_z) else math.nan,
        )
        out_rows.append(rr)
        if accepted_down:
            coupled_rep_all_accepted.append(rep_all)
            T_downstream.append(T_c)
        else:
            coupled_rep_all_accepted.append(math.nan)
            T_downstream.append(None)

    after_stats = _compute_step_metrics(out_rows, T_downstream, T_B0_cam, coupled_rep_all_accepted)
    se3_manifest = dict(manifest)
    se3_manifest.update(
        optimization_stage="DERIVED_COUPLED_WINDOWED_SE3_BA",
        trajectory_kind="DERIVED_COUPLED_WINDOWED_SE3_BA",
        parent_raw_run_dir=str(rdir),
        huber_px=float(huber_px),
        weight_scale=float(weight_scale),
        win_len=int(win_len),
        stride=int(stride),
        b0_mode=b0_mode,
        b0_reference_version=b0_version,
        T_B0locked_to_B0reestimated={
            "matrix_4x4": np.round(T_B0locked_B0reest, 8).tolist(),
            "delta_xyz_mm": [round(float(v), 5) for v in b0_shift_xyz],
            "delta_rpy_deg": [round(float(v), 5) for v in b0_shift_rpy],
            "delta_rot_deg": round(b0_shift_rot_deg, 5),
        },
        acceptance_thresholds={
            "max_accept_reproj_px": float(max_accept_reproj_px),
            "max_reject_reproj_px": float(max_reject_reproj_px),
        },
        gate_counts=gate_counts,
        window_status_counts=opt_res["window_status_counts"],
        boundary_overlap_quality=opt_res["boundary_overlap_quality"],
        segments_count=opt_res["segments_count"],
        windows_count=opt_res["windows_count"],
        accepted_intrinsic_before=int(sum(1 for t in T_raw_acc if t is not None)),
        accepted_intrinsic_after=int(sum(1 for t in T_downstream if t is not None)),
        before_stats=before_stats,
        after_stats=after_stats,
        window_logs=opt_res["window_logs"],
    )
    (odir / "manifest.json").write_text(json.dumps(se3_manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    (odir / "se3_coupled_report.json").write_text(json.dumps(se3_manifest, ensure_ascii=False, indent=2), encoding="utf-8")

    csv_cols: List[str] = []
    seen_cols = set()
    for r in out_rows:
        for k in r.keys():
            if k not in seen_cols:
                seen_cols.add(k)
                csv_cols.append(k)
    csv_path = odir / "trajectory_se3_coupled.csv"
    with csv_path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=csv_cols, extrasaction="ignore")
        w.writeheader()
        w.writerows(out_rows)

    with (odir / "trajectory_se3_coupled.jsonl").open("w", encoding="utf-8") as f:
        for r in out_rows:
            clean_r = {k: (None if isinstance(v, float) and not math.isfinite(v) else v) for k, v in r.items()}
            f.write(json.dumps(clean_r, ensure_ascii=False) + "\n")

    xlsx_path = odir / "trajectory_se3_coupled.xlsx"
    export_trajectory_excel(xlsx_path, out_rows, se3_manifest)

    return {
        "se3_dir": str(odir),
        "xlsx_path": str(xlsx_path),
        "csv_path": str(csv_path),
        "b0_mode": b0_mode,
        "b0_reference_version": b0_version,
        "T_B0locked_to_B0reestimated": se3_manifest["T_B0locked_to_B0reestimated"],
        "gate_counts": gate_counts,
        "window_status_counts": opt_res["window_status_counts"],
        "boundary_overlap_quality": opt_res["boundary_overlap_quality"],
        "accepted_before": se3_manifest["accepted_intrinsic_before"],
        "accepted_after": se3_manifest["accepted_intrinsic_after"],
        "segments_count": opt_res["segments_count"],
        "windows_count": opt_res["windows_count"],
        "before_stats": before_stats,
        "after_stats": after_stats,
    }


def _v41_rts_tip_segment(indices, rows, transforms):
    """Constant-velocity error-state RTS on position x SO(3), tip-centered SE(3).

    With archived poses only, covariance is an empirical diagnostic estimate,
    not Fisher information from missing image corners.
    """
    from .temporal24 import so3_log, so3_exp
    count = len(indices)
    if count < 3:
        return [transforms[i].copy() for i in indices]
    offsets = TIP_LOCAL_MM
    ts = np.array([float(rows[i]["timestamp_s"]) for i in indices])
    obs = [transforms[i] for i in indices]
    p = np.array([T[:3, :3] @ offsets + T[:3, 3] for T in obs])
    rs = [T[:3, :3] for T in obs]
    # Robust high-frequency residual, estimated inside this video's segment.
    sigma_p = max(float(np.median(np.linalg.norm(np.diff(p, n=2, axis=0), axis=1))) / math.sqrt(6), 1e-6)
    angular = [so3_log(rs[k] @ rs[k-1].T) for k in range(1, count)]
    sigma_r = max(float(np.median(np.linalg.norm(np.diff(angular, axis=0), axis=1))) / math.sqrt(6), 1e-7)
    dt0 = float(np.median(np.diff(ts)))
    Rm = np.diag([sigma_p**2]*3 + [sigma_r**2]*3)
    # Acceleration process estimate from robust first differences of velocity.
    v = np.diff(p, axis=0) / np.diff(ts)[:, None]
    av = np.diff(v, axis=0) / ((np.diff(ts)[1:] + np.diff(ts)[:-1])[:, None] / 2)
    w = np.asarray(angular) / np.diff(ts)[:, None]
    aw = np.diff(w, axis=0) / ((np.diff(ts)[1:] + np.diff(ts)[:-1])[:, None] / 2)
    q = np.r_[np.full(3, max(float(np.median(np.linalg.norm(av, axis=1)))**2 * dt0, 1e-8)),
              np.full(3, max(float(np.median(np.linalg.norm(aw, axis=1)))**2 * dt0, 1e-10))]
    H = np.c_[np.eye(6), np.zeros((6, 6))]
    xf, rf, vf, pf, xp, rp, vp, pp, fs = [], [], [], [], [], [], [], [], []
    x, r, velocity = p[0].copy(), rs[0].copy(), np.zeros(6)
    covariance = np.diag(np.r_[np.diag(Rm), np.diag(Rm) / dt0**2])
    for k in range(count):
        if k:
            delta = ts[k] - ts[k-1]
            F = np.eye(12)
            F[:6, 6:] = np.eye(6) * delta
            Q = np.zeros((12, 12))
            Q[:6, :6] = np.diag(q * delta**3 / 3)
            Q[:6, 6:] = Q[6:, :6] = np.diag(q * delta**2 / 2)
            Q[6:, 6:] = np.diag(q * delta)
            x = x + velocity[:3] * delta
            r = so3_exp(velocity[3:] * delta) @ r
            covariance = F @ covariance @ F.T + Q
        else:
            F = np.eye(12)
        xp.append(x.copy()); rp.append(r.copy()); vp.append(velocity.copy())
        pp.append(covariance.copy()); fs.append(F)
        innovation = np.r_[p[k] - x, so3_log(rs[k] @ r.T)]
        gain = np.linalg.solve(H @ covariance @ H.T + Rm, H @ covariance).T
        correction = gain @ innovation
        x += correction[:3]
        r = so3_exp(correction[3:6]) @ r
        velocity += correction[6:]
        I_KH = np.eye(12) - gain @ H
        covariance = I_KH @ covariance @ I_KH.T + gain @ Rm @ gain.T
        xf.append(x.copy()); rf.append(r.copy()); vf.append(velocity.copy()); pf.append(covariance.copy())
    xs = [x.copy() for x in xf]; rr = [r.copy() for r in rf]; vs = [v.copy() for v in vf]
    for k in range(count-2, -1, -1):
        G = np.linalg.solve(pp[k+1], fs[k+1] @ pf[k]).T
        err = np.r_[xs[k+1]-xp[k+1], so3_log(rr[k+1] @ rp[k+1].T), vs[k+1]-vp[k+1]]
        change = G @ err
        xs[k] = xf[k] + change[:3]
        rr[k] = so3_exp(change[3:6]) @ rf[k]
        vs[k] = vf[k] + change[6:]
    result = []
    for pos, rot in zip(xs, rr):
        T = np.eye(4)
        T[:3, :3] = rot
        T[:3, 3] = pos - rot @ offsets
        result.append(T)
    return result


def run_v41_pose_candidate(rows, *, config=None, corners_by_fid=None,
                           solver=None, K=None, dist=None, contact_constraints=None):
    """Experimental V41 candidate; absent/false flag is a literal no-op on rows.

    Returns separate DERIVED transforms and frame audit. Raw records are never
    rewritten. Missing evidence prevents acceptance; it is not a zero error.
    """
    from .temporal24 import v41_motion_limits, so3_log, so3_exp
    from .b0_reference import v41_constrain_tip_to_contact
    if not (config or {}).get("v41_tu_the", False):
        return dict(enabled=False, rows=rows, status="V40D2_UNCHANGED")
    transforms = [_row_to_T_cam(r) for r in rows]
    source_ids = {str(r.get("source_sha256")) for r in rows if r.get("source_sha256")}
    if len(source_ids) != 1:
        raise ValueError("V41 source identity uncertain: expected one source SHA-256")
    fids = [int(r["frame_id"]) for r in rows]
    times = [float(r["timestamp_s"]) for r in rows]
    if len(set(fids)) != len(fids) or any(b <= a for a, b in zip(fids, fids[1:])) or any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError("V41 non-unique frame IDs or non-monotonic original timestamps")
    # Derive p95 from the video; stored reprojection remains historical unless
    # the exact original corners, calibration and session geometry are supplied.
    reproj = []
    for r, T in zip(rows, transforms):
        try:
            v = float(r.get("reprojection_error_px", math.nan))
        except (ValueError, TypeError):
            v = math.nan
        reproj.append(v if T is not None else math.nan)
    finite = [v for v in reproj if math.isfinite(v)]
    threshold = float(np.percentile(finite, 95)) if finite else math.nan
    meta = []
    for i, (r, T) in enumerate(zip(rows, transforms)):
        reason = "OBSERVED"
        single = len([x for x in str(r.get("used_marker_ids", "")).split(";") if x]) <= 1
        ambiguous = str(r.get("dual_ambiguous", "")).lower() in ("true", "1")
        try:
            twin = int(float(r.get("dual_hyp_count", 0) or 0)) >= 2
            margin = float(r.get("dual_score_margin", math.nan))
        except (ValueError, TypeError):
            twin, margin = False, math.nan
        if T is None:
            reason = "MISSING_OR_AMBIGUOUS_INPUT"
        elif str(r.get("accepted_intrinsic", True)).lower() not in ("true", "1"):
            reason = "UNACCEPTED_INPUT"; transforms[i] = None
        elif not math.isfinite(reproj[i]) or reproj[i] > threshold:
            reason = "REJECTED_REPROJECTION_P95"; transforms[i] = None
        elif single and (ambiguous or (twin and (not math.isfinite(margin) or margin < 1.2))):
            reason = "REJECTED_IPPE_TWIN"; transforms[i] = None
        if int(float(r.get("dropped_frames_before", 0) or 0)) > 0:
            reason = "DECODE_OR_DROPPED_FRAME_BOUNDARY"; transforms[i] = None
        meta.append(dict(frame_id=fids[i], input_status=r.get("pose_status"), status=reason))
    limits = v41_motion_limits(rows, transforms)
    if limits["status"] != "PER_VIDEO_P99_GOOD_PTS":
        return dict(enabled=True, T_list=transforms, frame_meta=meta, limits=limits,
                    status="INSUFFICIENT_GOOD_PTS", accepted=False)
    # Only bracketed, identity-consistent gaps; no endpoint extrapolation.
    i = 0
    while i < len(rows):
        if transforms[i] is not None:
            i += 1; continue
        start = i
        while i < len(rows) and transforms[i] is None:
            i += 1
        right, left = i, start-1
        if left < 0 or right == len(rows):
            continue
        span = times[right]-times[left]
        gap_meta = meta[start:right]
        if span > 0.2 or any(x["status"] == "DECODE_OR_DROPPED_FRAME_BOUNDARY" for x in gap_meta):
            continue
        if fids[right]-fids[left] != right-left:
            continue
        for j in range(start, right):
            u = (times[j]-times[left])/span
            mj = 10*u**3-15*u**4+6*u**5
            transforms[j] = se3_slerp(transforms[left], transforms[right], mj)
            meta[j]["rejection_reason"] = meta[j]["status"]
            meta[j]["status"] = "DERIVED_MINIMUM_JERK_SLERP_NOT_MEASURED"
    segments, seg = [], []
    for i, T in enumerate(transforms):
        if T is None or (seg and (fids[i] != fids[seg[-1]]+1 or times[i]-times[seg[-1]] > 0.2)):
            if seg: segments.append(seg)
            seg = []
        if T is not None: seg.append(i)
    if seg: segments.append(seg)
    smooth = [None] * len(rows)
    for seg in segments:
        for idx, T in zip(seg, _v41_rts_tip_segment(seg, rows, transforms)):
            smooth[idx] = T
    # Project dynamics onto this video's p99 bounds, never bridge gaps.
    violations = []
    for seg in segments:
        prev_v = None
        prev_dt = None
        for k in range(1, len(seg)):
            a, b = seg[k-1], seg[k]
            delta = times[b]-times[a]
            Ta, Tb = smooth[a], smooth[b]
            phi = so3_log(Tb[:3, :3] @ Ta[:3, :3].T)
            norm = float(np.linalg.norm(phi))
            max_phi = limits["angular_velocity_rad_s"] * delta
            tip_b = Tb[:3, :3] @ TIP_LOCAL_MM + Tb[:3, 3]
            if norm > max_phi:
                Tb[:3, :3] = so3_exp(phi * (max_phi/norm)) @ Ta[:3, :3]
                Tb[:3, 3] = tip_b - Tb[:3, :3] @ TIP_LOCAL_MM
            tip_a = Ta[:3, :3] @ TIP_LOCAL_MM + Ta[:3, 3]
            velocity = (tip_b-tip_a)/delta
            if prev_v is not None:
                dv = velocity-prev_v
                radius = limits["tip_acceleration_mm_s2"]*(delta+prev_dt)/2
                if np.linalg.norm(dv) > radius:
                    velocity = prev_v + dv * (radius/np.linalg.norm(dv))
                    tip_b = tip_a + velocity*delta
                    Tb[:3, 3] = tip_b - Tb[:3, :3] @ TIP_LOCAL_MM
            prev_v, prev_dt = velocity, delta
        # Contact is applied last and dynamics are checked again; a constraint
        # that makes the limits infeasible must fail the acceptance gate.
        for idx in seg:
            evidence = (contact_constraints or {}).get(fids[idx])
            smooth[idx], meta[idx]["contact_constraint"] = v41_constrain_tip_to_contact(smooth[idx], evidence)
    recomputed = [math.nan]*len(rows)
    if corners_by_fid and solver is not None and K is not None and dist is not None:
        for i, T in enumerate(smooth):
            if T is not None and corners_by_fid.get(fids[i]):
                c = corners_by_fid[fids[i]]
                recomputed[i] = corner_jacobian_and_fisher(sorted(c), c, T, solver, K, dist)[1]
    status = "EXPERIMENTAL_NOT_ACCEPTED_MISSING_INDEPENDENT_B3_B4"
    return dict(enabled=True, status=status, accepted=False, T_list=smooth,
                frame_meta=meta, limits=limits, stored_reprojection_p95_px=threshold,
                recomputed_reprojection_px=recomputed,
                reprojection_status="RECOMPUTED" if any(math.isfinite(x) for x in recomputed) else "NOT_ASSESSED_MISSING_CORNERS_SESSION_CALIBRATION",
                contact_constraints_applied=sum(str(x.get("contact_constraint","")).startswith("DERIVED_CONSTRAINED") for x in meta),
                limits_note="Per-video p99; verify again after contact projection; no physical speed calibration",
                calibration_status="PROVISIONAL_CALIBRATION")


def refine_run_v41_to_dir(run_dir, out_dir, *, config=None, contact_constraints=None):
    """Write reviewable derived candidate to a fresh directory; never overwrite a run."""
    from .b0_reference import write_csv_dicts
    import hashlib
    cfg = dict(config or {})
    if not cfg.get("v41_tu_the", False):
        return dict(status="V40D2_UNCHANGED", enabled=False, source_run=str(run_dir))
    src, dst = Path(run_dir).resolve(), Path(out_dir).resolve()
    if dst == src or dst.is_relative_to(src):
        raise ValueError("V41 output must be outside the source run")
    manifest = json.loads((src/"manifest.json").read_text(encoding="utf-8-sig"))
    source = Path(manifest["source"])
    expected = manifest.get("source_sha256_before")
    if not expected or not source.is_file():
        raise ValueError("V41 missing source identity/video")
    h = hashlib.sha256()
    with source.open("rb") as f:
        for chunk in iter(lambda: f.read(8*1024*1024), b""): h.update(chunk)
    if h.hexdigest() != expected:
        raise ValueError("V41 source SHA-256 mismatch")
    with (src/"trajectory_final.csv").open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    if any(r.get("source_sha256") and r["source_sha256"] != expected for r in rows):
        raise ValueError("V41 CSV source identity mismatch")
    result = run_v41_pose_candidate(rows, config=cfg, contact_constraints=contact_constraints)
    dst.mkdir(parents=True, exist_ok=False)
    out = []
    for r, T, meta in zip(rows, result["T_list"], result["frame_meta"]):
        rr = dict(r)
        rr["v41_status"] = meta["status"]
        rr["v41_contact_constraint"] = meta.get("contact_constraint", "NO_MEASURED_CONTACT")
        rr["v41_is_measurement"] = False
        rr["v41_acceptance"] = False
        rr["v41_pose_status"] = "DERIVED_V41_CANDIDATE" if T is not None else "MISSING_V41"
        keys = ("x_v41_mm", "y_v41_mm", "z_v41_mm", "qx_v41", "qy_v41", "qz_v41", "qw_v41")
        vals = list(T[:3, 3]) + list(R_to_quat(T[:3, :3])) if T is not None else [math.nan]*7
        rr.update(zip(keys, vals))
        rr["v41_reprojection_px"] = result.get("recomputed_reprojection_px", [math.nan]*len(rows))[len(out)]
        out.append(rr)
    write_csv_dicts(dst/"trajectory_v41_candidate.csv", out, list(out[0]))
    summary = {k:v for k,v in result.items() if k not in ("T_list", "rows")}
    summary.update(source_run=str(src), source_video=str(source), source_sha256=expected,
                   source_csv_sha1=hashlib.sha1((src/"trajectory_final.csv").read_bytes()).hexdigest(),
                   timestamp_policy="Original zero-based frame IDs, PTS, time_base and timestamp_s preserved",
                   no_new_decode=True, physical_validation="NOT_PERFORMED")
    (dst/"manifest.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=True), encoding="utf-8")
    return dict(status=result["status"], out_dir=str(dst), enabled=True)
