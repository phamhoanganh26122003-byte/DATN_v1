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

from ..tu_the_but import tim_tem_giai_pnp as pm
from ..tu_the_but.goc_va_kich_thuoc_but import R_to_quat, TCP_LOCAL_MM, TIP_LOCAL_MM, VALID_POSE_STATUSES, quat_to_R, rpy_zyx_from_R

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
) -> Dict[str, Any]:
    """Run bidirectional short-gap recovery + Fisher-SE(3) RTS smoothing on a completed run directory."""
    rdir = Path(run_dir).resolve()
    manifest = json.loads((rdir / "manifest.json").read_text("utf-8-sig"))
    diag_rows = [json.loads(line) for line in (rdir / "trajectory_diagnostic.jsonl").open("r", encoding="utf-8") if line.strip()]
    diag_rows.sort(key=lambda r: int(r["frame_id"]))
    corners_by_fid = _load_corners_csv(rdir / "aruco_corners.csv")

    geom_p = rdir / "configs" / "geometry_session_selfcal.json"  # accepted session layout (layout_selfcal.py)
    if not geom_p.is_file():
        geom_p = rdir / "configs" / "geometry.json"
    cal_p = rdir / "configs" / "calibration_effective.json"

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

    return {
        "se3_dir": str(out_dir),
        "csv_path": str(out_dir / "trajectory_se3_rts.csv"),
        "recovered_short_gap_frames": recovered_fids,
        "accepted_before": se3_manifest["accepted_intrinsic_before"],
        "accepted_after": se3_manifest["accepted_intrinsic_after"],
        "before_stats": before_stats,
        "after_stats": after_stats,
    }
