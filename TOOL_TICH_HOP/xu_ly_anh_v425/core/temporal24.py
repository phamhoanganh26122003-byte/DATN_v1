"""Audited bounded-window SE(3) optimization. Heuristic weights, provisional physical accuracy."""
from __future__ import annotations
import json, math, time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
import cv2
import numpy as np
from . import polyhedral24 as pm
from .video_loader import sha256_file

def _stat_full(vals: List[float]) -> Dict[str, Optional[float]]:
    clean = [float(x) for x in vals if math.isfinite(float(x))]
    if not clean:
        return {"count": 0, "mean": None, "median": None, "p50": None, "p95": None, "p99": None, "max": None, "min": None}
    arr = np.asarray(clean, dtype=np.float64)
    med = round(float(np.median(arr)), 4)
    return {
        "count": int(len(arr)),
        "mean": round(float(np.mean(arr)), 4),
        "median": med,
        "p50": med,
        "p95": round(float(np.percentile(arr, 95)), 4),
        "p99": round(float(np.percentile(arr, 99)), 4),
        "max": round(float(np.max(arr)), 4),
        "min": round(float(np.min(arr)), 4),
    }


def so3_exp(phi: np.ndarray) -> np.ndarray:
    R, _ = cv2.Rodrigues(np.asarray(phi, dtype=np.float64).reshape(3, 1))
    return pm.project_to_so3(R)


def so3_log(R: np.ndarray) -> np.ndarray:
    rv, _ = cv2.Rodrigues(pm.project_to_so3(np.asarray(R, dtype=np.float64)))
    return rv.reshape(3)


def huber_weight(res_norm: float, delta: float) -> float:
    if res_norm <= delta or res_norm < 1e-12:
        return 1.0
    return float(delta / res_norm)


def huber_scalar(res_norm: float, delta: float) -> float:
    if res_norm <= delta:
        return 0.5 * res_norm * res_norm
    return float(delta * (res_norm - 0.5 * delta))


def marker_quality_weight(obs_meta: Dict[str, Any]) -> float:
    src = str(obs_meta.get("source", "NATIVE_1X"))
    if src == "NATIVE_1X":
        w_src = 1.0
    elif src == "CLAHE_ROI_1.6X":
        w_src = 0.92
    elif src == "SOFT_ROI_1.6X":
        w_src = 0.80
    elif "FLOW" in src:
        fb = float(obs_meta.get("fb_error_px", 1.0))
        fb = fb if math.isfinite(fb) else 1.0
        w_src = 0.65 * math.exp(-fb / 1.5)
    else:
        w_src = 0.85

    tier = str(obs_meta.get("tier", ""))
    w_tier = 1.0 if "middle" in tier else 0.94
    c_val = obs_meta.get("contrast")
    w_con = min(1.0, max(0.65, float(c_val) / 75.0)) if (c_val is not None and math.isfinite(float(c_val))) else 0.85
    bf = obs_meta.get("border_black_fraction")
    w_bf = min(1.0, max(0.70, float(bf))) if (bf is not None and math.isfinite(float(bf))) else 0.90
    return float(max(0.40, min(1.0, w_src * w_tier * w_con * w_bf)))


def project_jacobian_se3_left(
    obj_pts: np.ndarray,
    T_cb: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray]:
    rv, tv = pm.T_to_rt(T_cb)
    proj, jac = cv2.projectPoints(obj_pts.reshape(-1, 1, 3), rv, tv, K, dist)
    uv = proj.reshape(-1, 2)
    J_rt = np.asarray(jac[:, :6], dtype=np.float64)
    R0 = T_cb[:3, :3]
    rv0 = rv.reshape(3)
    eps = 1e-6
    M = np.zeros((3, 3), dtype=np.float64)
    for j in range(3):
        dp = np.zeros(3, dtype=np.float64)
        dp[j] = eps
        Rp = so3_exp(dp) @ R0
        Rm = so3_exp(-dp) @ R0
        rv_p = so3_log(Rp)
        rv_m = so3_log(Rm)
        if float(np.dot(rv_p, rv0)) < 0.0:
            rv_p = -rv_p
        if float(np.dot(rv_m, rv0)) < 0.0:
            rv_m = -rv_m
        M[:, j] = (rv_p - rv_m) / (2.0 * eps)
    J_se3 = np.empty_like(J_rt)
    J_se3[:, :3] = J_rt[:, :3] @ M
    J_se3[:, 3:6] = J_rt[:, 3:6]
    return uv, J_se3


def _check_frame_physical(
    T: Optional[np.ndarray],
    obj_pts: np.ndarray,
    img_pts: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
    max_reproj_px: float = 10.0,
) -> Dict[str, Any]:
    if T is None or not np.all(np.isfinite(T)):
        return {"ok": False, "reason": "NON_FINITE_POSE", "so3_ok": False, "depth_ok": False, "reproj_ok": False}
    se3_chk = pm.check_se3(T)
    z_center = float(T[2, 3])
    pts_cam = (T[:3, :3] @ obj_pts.T).T + T[:3, 3]
    z_min = float(np.min(pts_cam[:, 2])) if len(pts_cam) else math.nan
    depth_ok = bool(z_center > 60.0 and z_min > 15.0)
    rv, tv = pm.T_to_rt(T)
    pr, _ = cv2.projectPoints(obj_pts.reshape(-1, 1, 3), rv, tv, K, dist)
    errs = np.linalg.norm(pr.reshape(-1, 2) - img_pts, axis=1)
    rep_mean = float(np.mean(errs))
    rep_rms = float(np.sqrt(np.mean(errs ** 2)))
    reproj_ok = bool(math.isfinite(rep_mean) and rep_mean <= max_reproj_px)
    ok = bool(se3_chk["valid"] and depth_ok and reproj_ok)
    reasons = []
    if not se3_chk["valid"]:
        reasons.append("INVALID_SO3")
    if not depth_ok:
        reasons.append("INVALID_DEPTH")
    if not reproj_ok:
        reasons.append("EXCESSIVE_REPROJ")
    return {
        "ok": ok,
        "reason": "|".join(reasons) if reasons else "OK",
        "so3_ok": bool(se3_chk["valid"]),
        "depth_ok": depth_ok,
        "reproj_ok": reproj_ok,
        "reproj_mean_px": round(rep_mean, 4),
        "reproj_rms_px": round(rep_rms, 4),
        "z_center_mm": round(z_center, 3),
        "z_min_corner_mm": round(z_min, 3),
    }


def _visual_cost(obj: np.ndarray, img: np.ndarray, w_corners: np.ndarray, T: np.ndarray, K: np.ndarray, dist: np.ndarray, delta: float) -> float:
    rv, tv = pm.T_to_rt(T)
    pr, _ = cv2.projectPoints(obj.reshape(-1, 1, 3), rv, tv, K, dist)
    dists = np.linalg.norm(img - pr.reshape(-1, 2), axis=1)
    return float(sum(float(w_corners[i]) * huber_scalar(float(dists[i]), delta) for i in range(len(dists))))


def refine_single_frame_se3_audited(
    T_init: np.ndarray,
    obs_subset: Dict[int, Dict[str, Any]],
    corners3d_body: Dict[int, np.ndarray],
    K: np.ndarray,
    dist: np.ndarray,
    huber_delta_px: float = 6.0,
    max_iters: int = 12,
    max_valid_reproj_px: float = 10.0,
) -> Dict[str, Any]:
    """Audited weighted Huber LM on SE(3) with explicit step checks, damping log, and Fisher proxy."""
    mids = sorted(obs_subset.keys())
    obj = np.vstack([corners3d_body[m] for m in mids]).astype(np.float64)
    img = np.vstack([obs_subset[m]["corners"] for m in mids]).astype(np.float64)
    w_corners = np.repeat(np.asarray([marker_quality_weight(obs_subset[m]) for m in mids], dtype=np.float64), 4)

    T_cur = T_init.copy()
    T_cur[:3, :3] = pm.project_to_so3(T_cur[:3, :3])
    init_phys = _check_frame_physical(T_cur, obj, img, K, dist, max_reproj_px=999.0)
    if not np.all(np.isfinite(T_cur)) or not init_phys["depth_ok"]:
        return {
            "opt_success": False,
            "status": "INIT_INVALID",
            "fallback_used": False,
            "T_cam": None,
            "obj_before": math.nan,
            "obj_after": math.nan,
            "iterations": 0,
            "accepted_steps": 0,
            "rejected_steps": 0,
            "arithmetic_errors": 0,
            "converged": False,
            "final_damping": math.nan,
            "reproj_mean_px": math.nan,
            "reproj_rms_px": math.nan,
            "fisher_sigma_pos_mm": math.nan,
            "fisher_sigma_rot_deg": math.nan,
            "fisher_sigma_z_mm": math.nan,
            "fisher_cond": math.nan,
            "step_log": [],
        }

    obj_before = _visual_cost(obj, img, w_corners, T_cur, K, dist, huber_delta_px)
    c_cur = obj_before
    lam = 1e-3
    max_lam = 1e-3
    iters = 0
    accepted = 0
    rejected = 0
    arith_err = 0
    converged = False
    step_log: List[Dict[str, Any]] = []

    for it in range(1, max_iters + 1):
        iters = it
        uv, J = project_jacobian_se3_left(obj, T_cur, K, dist)
        res_2d = img - uv
        dists_px = np.linalg.norm(res_2d, axis=1)
        w_tot = np.array([w_corners[i] * huber_weight(float(dists_px[i]), huber_delta_px) for i in range(len(dists_px))], dtype=np.float64)
        w_rep = np.repeat(w_tot, 2)
        H = J.T @ (w_rep[:, None] * J)
        g = J.T @ (w_rep * res_2d.reshape(-1))
        if not (np.all(np.isfinite(H)) and np.all(np.isfinite(g))):
            arith_err += 1
            break

        step_accepted = False
        for _ in range(5):
            max_lam = max(max_lam, lam)
            H_reg = H + lam * np.diag(np.maximum(1e-6, np.diag(H)))
            try:
                dx = np.linalg.solve(H_reg, g)
            except np.linalg.LinAlgError:
                arith_err += 1
                lam = min(1e6, lam * 10.0)
                continue
            if not np.all(np.isfinite(dx)):
                arith_err += 1
                lam = min(1e6, lam * 10.0)
                continue

            dx_norm = float(np.linalg.norm(dx))
            if dx_norm < 1e-6:
                converged = True
                step_accepted = True
                step_log.append({"iter": it, "lam": lam, "obj_before": round(c_cur, 4), "obj_after": round(c_cur, 4), "step_norm": dx_norm, "accepted": True, "reason": "SMALL_STEP"})
                break

            T_try = T_cur.copy()
            T_try[:3, :3] = so3_exp(dx[:3]) @ T_cur[:3, :3]
            T_try[:3, 3] = T_cur[:3, 3] + dx[3:6]
            phys_try = _check_frame_physical(T_try, obj, img, K, dist, max_reproj_px=999.0)
            # Single-marker planar flip guard: reject steps drifting >4.0 deg or >12.0 mm away from IPPE init
            trust_ok = True
            if len(obs_subset) == 1:
                if pm.geodesic_angle_deg(T_try[:3, :3], T_init[:3, :3]) > 4.0 or float(np.linalg.norm(T_try[:3, 3] - T_init[:3, 3])) > 12.0:
                    trust_ok = False
            c_try = _visual_cost(obj, img, w_corners, T_try, K, dist, huber_delta_px) if (phys_try["so3_ok"] and phys_try["depth_ok"] and trust_ok) else float("inf")
            if math.isfinite(c_try) and (c_try <= c_cur) and phys_try["depth_ok"] and phys_try["so3_ok"] and trust_ok:
                rel_imp = (c_cur - c_try) / max(1.0, c_cur)
                step_log.append({"iter": it, "lam": lam, "obj_before": round(c_cur, 4), "obj_after": round(c_try, 4), "step_norm": round(dx_norm, 6), "accepted": True, "reason": "DECREASE"})
                T_cur = T_try
                c_cur = c_try
                accepted += 1
                lam = max(1e-6, lam * 0.4)
                step_accepted = True
                if rel_imp < 1e-7 or dx_norm < 1e-5:
                    converged = True
                break
            else:
                rejected += 1
                step_log.append({"iter": it, "lam": lam, "obj_before": round(c_cur, 4), "obj_after": round(c_try, 4) if math.isfinite(c_try) else "Inf", "step_norm": round(dx_norm, 6), "accepted": False, "reason": "OBJ_OR_PHYS_REJECT"})
                lam = min(1e6, lam * 5.0)

        if converged or (not step_accepted):
            if step_accepted:
                break
            # A stalled line search is not convergence merely because cost is finite.
            converged = float(np.linalg.norm(g, ord=np.inf)) < 1e-5
            break

    obj_after = _visual_cost(obj, img, w_corners, T_cur, K, dist, huber_delta_px)
    phys_fin = _check_frame_physical(T_cur, obj, img, K, dist, max_reproj_px=max(max_valid_reproj_px, init_phys["reproj_mean_px"] + 2.0))

    opt_success = bool(phys_fin["ok"] and obj_after <= obj_before + 1e-9 and arith_err == 0)
    status = "CONVERGED" if (opt_success and converged) else ("STEP_LIMIT_OK" if opt_success else f"FAILED_{phys_fin['reason']}")

    # Fallback explicitly to T_init if B1 failed physical or monotonicity check
    T_out = T_cur if opt_success else (T_init.copy() if init_phys["ok"] else None)
    fallback_used = bool((not opt_success) and (T_out is not None))

    # Local Fisher proxy on active pose
    sig_pos = sig_rot = sig_z = cond_n = math.nan
    rep_mean = phys_fin.get("reproj_mean_px", math.nan)
    rep_rms = phys_fin.get("reproj_rms_px", math.nan)
    if T_out is not None:
        uv_f, J_f = project_jacobian_se3_left(obj, T_out, K, dist)
        d_f = np.linalg.norm(img - uv_f, axis=1)
        w_f = np.array([w_corners[i] * huber_weight(float(d_f[i]), huber_delta_px) for i in range(len(d_f))], dtype=np.float64)
        H_f = J_f.T @ (np.repeat(w_f, 2)[:, None] * J_f)
        try:
            evals = np.linalg.eigvalsh(H_f)
            cond_n = float(np.max(evals) / max(np.min(evals), 1e-12))
            cov_f = np.linalg.inv(H_f + 1e-9 * np.eye(6))
            pix_rms = max(1.0, float(np.sqrt(np.mean(d_f ** 2))))
            sig_rot = math.degrees(float(np.sqrt(max(0.0, np.trace(cov_f[:3, :3]))))) * pix_rms
            sig_pos = float(np.sqrt(max(0.0, np.trace(cov_f[3:6, 3:6])))) * pix_rms
            sig_z = float(math.sqrt(max(0.0, cov_f[5, 5]))) * pix_rms
        except np.linalg.LinAlgError:
            pass

    return {
        "opt_success": opt_success,
        "status": status,
        "fallback_used": fallback_used,
        "T_cam": T_out,
        "obj_before": round(obj_before, 4),
        "obj_after": round(obj_after, 4),
        "iterations": iters,
        "accepted_steps": accepted,
        "rejected_steps": rejected,
        "arithmetic_errors": arith_err,
        "converged": converged,
        "final_damping": max_lam,
        "reproj_mean_px": round(float(rep_mean), 4) if math.isfinite(float(rep_mean)) else math.nan,
        "reproj_rms_px": round(float(rep_rms), 4) if math.isfinite(float(rep_rms)) else math.nan,
        "fisher_sigma_pos_mm": round(sig_pos, 4) if math.isfinite(sig_pos) else math.nan,
        "fisher_sigma_rot_deg": round(sig_rot, 4) if math.isfinite(sig_rot) else math.nan,
        "fisher_sigma_z_mm": round(sig_z, 4) if math.isfinite(sig_z) else math.nan,
        "fisher_cond": round(cond_n, 1) if math.isfinite(cond_n) else math.nan,
        "step_log": step_log,
    }


def _segment_objective(
    Ts: List[np.ndarray],
    frame_data: List[Tuple[np.ndarray, np.ndarray, np.ndarray]],
    ts: List[float],
    K: np.ndarray,
    dist: np.ndarray,
    w_pos: float,
    w_rot: float,
    huber_px: float,
    huber_motion: float,
) -> Tuple[float, float, float, float]:
    vis = 0.0
    for k, (obj, img, wc) in enumerate(frame_data):
        vis += _visual_cost(obj, img, wc, Ts[k], K, dist, huber_px)

    t_pos = 0.0
    t_rot = 0.0
    m = len(Ts)
    for k in range(1, m - 1):
        dt0 = ts[k] - ts[k - 1]
        dt1 = ts[k + 1] - ts[k]
        if dt0 <= 1e-4 or dt1 <= 1e-4 or dt0 > 0.08 or dt1 > 0.08:
            continue
        dt_avg = 0.5 * (dt0 + dt1)
        p0, p1, p2 = Ts[k - 1][:3, 3], Ts[k][:3, 3], Ts[k + 1][:3, 3]
        rp = ((p2 - p1) / dt1 - (p1 - p0) / dt0) / dt_avg
        t_pos += huber_scalar(float(np.linalg.norm(rp)) * math.sqrt(w_pos), huber_motion)
        w0 = so3_log(Ts[k][:3, :3] @ Ts[k - 1][:3, :3].T) / dt0
        w1 = so3_log(Ts[k + 1][:3, :3] @ Ts[k][:3, :3].T) / dt1
        rr = (w1 - w0) / dt_avg
        t_rot += huber_scalar(float(np.linalg.norm(rr)) * math.sqrt(w_rot), huber_motion)

    return float(vis + t_pos + t_rot), float(vis), float(t_pos), float(t_rot)


def optimize_temporal_se3_segment_audited(
    seg_records: List[Dict[str, Any]],
    T_inits: List[np.ndarray],
    obs_dicts: List[Dict[int, Dict[str, Any]]],
    corners3d_body: Dict[int, np.ndarray],
    K: np.ndarray,
    dist: np.ndarray,
    weight_scale: float = 1.0,
    sigma_accel_pos_mm_s2: float = 1200.0,
    sigma_accel_rot_rad_s2: float = 18.0,
    huber_px: float = 6.0,
    huber_motion: float = 2.0,
    max_iters: int = 10,
) -> Dict[str, Any]:
    """Audited SE(3) manifold LM Bundle Adjustment with step acceptance, backtracking, and logging."""
    m = len(seg_records)
    Ts = [T.copy() for T in T_inits]
    if m < 3 or weight_scale <= 0.0:
        return {
            "opt_success": True,
            "status": "SEGMENT_TOO_SHORT_PASSTHROUGH",
            "T_list": Ts,
            "iterations": 0,
            "accepted_steps": 0,
            "rejected_steps": 0,
            "arithmetic_errors": 0,
            "converged": True,
            "obj_before": None,
            "obj_after": None,
            "step_log": [],
        }

    ts = [float(r["timestamp_s"]) for r in seg_records]
    w_pos = float(weight_scale) / (sigma_accel_pos_mm_s2 ** 2)
    w_rot = float(weight_scale) / (sigma_accel_rot_rad_s2 ** 2)

    frame_data = []
    for k in range(m):
        mids = sorted(obs_dicts[k].keys())
        obj = np.vstack([corners3d_body[mid] for mid in mids]).astype(np.float64)
        img = np.vstack([obs_dicts[k][mid]["corners"] for mid in mids]).astype(np.float64)
        wc = np.repeat(np.array([marker_quality_weight(obs_dicts[k][mid]) for mid in mids], dtype=np.float64), 4)
        frame_data.append((obj, img, wc))

    tot0, vis0, tp0, tr0 = _segment_objective(Ts, frame_data, ts, K, dist, w_pos, w_rot, huber_px, huber_motion)
    tot_cur, vis_cur, tp_cur, tr_cur = tot0, vis0, tp0, tr0

    dim = 6 * m
    lam = 1e-4
    iters = 0
    accepted = 0
    rejected = 0
    arith_err = 0
    converged = False
    step_log: List[Dict[str, Any]] = []

    for it in range(1, max_iters + 1):
        iters = it
        H = np.zeros((dim, dim), dtype=np.float64)
        g = np.zeros(dim, dtype=np.float64)

        for k in range(m):
            obj, img, wc = frame_data[k]
            uv, J = project_jacobian_se3_left(obj, Ts[k], K, dist)
            res = img - uv
            d = np.linalg.norm(res, axis=1)
            wt = np.array([wc[i] * huber_weight(float(d[i]), huber_px) for i in range(len(d))], dtype=np.float64)
            wrep = np.repeat(wt, 2)
            s = slice(6 * k, 6 * k + 6)
            H[s, s] += J.T @ (wrep[:, None] * J)
            g[s] += J.T @ (wrep * res.reshape(-1))

        for k in range(1, m - 1):
            dt0 = ts[k] - ts[k - 1]
            dt1 = ts[k + 1] - ts[k]
            if dt0 <= 1e-4 or dt1 <= 1e-4 or dt0 > 0.08 or dt1 > 0.08:
                continue
            dt_avg = 0.5 * (dt0 + dt1)

            p0, p1, p2 = Ts[k - 1][:3, 3], Ts[k][:3, 3], Ts[k + 1][:3, 3]
            rp = ((p2 - p1) / dt1 - (p1 - p0) / dt0) / dt_avg
            wp_rob = w_pos * huber_weight(float(np.linalg.norm(rp)) * math.sqrt(w_pos), huber_motion)
            c0 = 1.0 / (dt0 * dt_avg)
            c1 = -(1.0 / dt0 + 1.0 / dt1) / dt_avg
            c2 = 1.0 / (dt1 * dt_avg)
            idx_p = [(k - 1, c0), (k, c1), (k + 1, c2)]
            for ia, ca in idx_p:
                sa = slice(6 * ia + 3, 6 * ia + 6)
                g[sa] -= wp_rob * ca * rp
                for ib, cb in idx_p:
                    sb = slice(6 * ib + 3, 6 * ib + 6)
                    H[sa, sb] += (wp_rob * ca * cb) * np.eye(3)

            R0, R1, R2 = Ts[k - 1][:3, :3], Ts[k][:3, :3], Ts[k + 1][:3, :3]

            def _rot_err(Xa: np.ndarray, Xb: np.ndarray, Xc: np.ndarray) -> np.ndarray:
                return (so3_log(Xc @ Xb.T) / dt1 - so3_log(Xb @ Xa.T) / dt0) / dt_avg

            rr = _rot_err(R0, R1, R2)
            wr_rob = w_rot * huber_weight(float(np.linalg.norm(rr)) * math.sqrt(w_rot), huber_motion)
            eps = 1e-5
            J_blocks: List[Tuple[int, np.ndarray]] = []
            for idx_node, R_base, pos_in_triple in ((k - 1, R0, 0), (k, R1, 1), (k + 1, R2, 2)):
                Jb = np.zeros((3, 3), dtype=np.float64)
                for j in range(3):
                    dp = np.zeros(3, dtype=np.float64)
                    dp[j] = eps
                    Rp = so3_exp(dp) @ R_base
                    Rm = so3_exp(-dp) @ R_base
                    if pos_in_triple == 0:
                        ep, em = _rot_err(Rp, R1, R2), _rot_err(Rm, R1, R2)
                    elif pos_in_triple == 1:
                        ep, em = _rot_err(R0, Rp, R2), _rot_err(R0, Rm, R2)
                    else:
                        ep, em = _rot_err(R0, R1, Rp), _rot_err(R0, R1, Rm)
                    Jb[:, j] = (ep - em) / (2.0 * eps)
                J_blocks.append((idx_node, Jb))
            for ia, Ja in J_blocks:
                sa = slice(6 * ia, 6 * ia + 3)
                g[sa] -= wr_rob * (Ja.T @ rr)
                for ib, Jb in J_blocks:
                    sb = slice(6 * ib, 6 * ib + 3)
                    H[sa, sb] += wr_rob * (Ja.T @ Jb)

        if not (np.all(np.isfinite(H)) and np.all(np.isfinite(g))):
            arith_err += 1
            break

        step_accepted = False
        diag_H = np.maximum(1e-6, np.diag(H))
        for _ in range(5):
            H_lm = H + lam * np.diag(diag_H)
            try:
                dx = np.linalg.solve(H_lm, g)
            except np.linalg.LinAlgError:
                arith_err += 1
                lam = min(1e6, lam * 10.0)
                continue
            if not np.all(np.isfinite(dx)):
                arith_err += 1
                lam = min(1e6, lam * 10.0)
                continue

            dx_norm = float(np.linalg.norm(dx))
            if dx_norm < 1e-4:
                converged = True
                step_accepted = True
                step_log.append({
                    "iter": it, "lam": lam, "tot_before": round(tot_cur, 4), "tot_after": round(tot_cur, 4),
                    "vis_before": round(vis_cur, 4), "temp_before": round(tp_cur + tr_cur, 4),
                    "step_norm": dx_norm, "accepted": True, "reason": "SMALL_STEP",
                })
                break

            Ts_try = [T.copy() for T in Ts]
            phys_all_ok = True
            for k in range(m):
                d_xi = dx[6 * k : 6 * k + 6]
                Ts_try[k][:3, :3] = so3_exp(d_xi[:3]) @ Ts[k][:3, :3]
                Ts_try[k][:3, 3] = Ts[k][:3, 3] + d_xi[3:6]
                if not np.all(np.isfinite(Ts_try[k])) or float(Ts_try[k][2, 3]) <= 60.0 or (not pm.check_se3(Ts_try[k])["valid"]):
                    phys_all_ok = False
                    break

            if not phys_all_ok:
                rejected += 1
                step_log.append({"iter": it, "lam": lam, "tot_before": round(tot_cur, 4), "tot_after": "PHYS_REJECT", "step_norm": round(dx_norm, 6), "accepted": False, "reason": "PHYS_CHECK_FAIL"})
                lam = min(1e6, lam * 5.0)
                continue

            tot_n, vis_n, tp_n, tr_n = _segment_objective(Ts_try, frame_data, ts, K, dist, w_pos, w_rot, huber_px, huber_motion)
            if math.isfinite(tot_n) and tot_n < tot_cur - 1e-9:
                rel_imp = (tot_cur - tot_n) / max(1.0, tot_cur)
                step_log.append({
                    "iter": it, "lam": lam,
                    "tot_before": round(tot_cur, 4), "tot_after": round(tot_n, 4),
                    "vis_before": round(vis_cur, 4), "vis_after": round(vis_n, 4),
                    "temp_before": round(tp_cur + tr_cur, 4), "temp_after": round(tp_n + tr_n, 4),
                    "step_norm": round(dx_norm, 6), "accepted": True, "reason": "DECREASE",
                })
                Ts = Ts_try
                tot_cur, vis_cur, tp_cur, tr_cur = tot_n, vis_n, tp_n, tr_n
                accepted += 1
                lam = max(1e-6, lam * 0.3)
                step_accepted = True
                if rel_imp < 1e-6:
                    converged = True
                break
            else:
                rejected += 1
                step_log.append({
                    "iter": it, "lam": lam,
                    "tot_before": round(tot_cur, 4), "tot_after": round(tot_n, 4) if math.isfinite(tot_n) else "Inf",
                    "step_norm": round(dx_norm, 6), "accepted": False, "reason": "OBJ_NOT_DECREASED",
                })
                lam = min(1e6, lam * 5.0)

        if converged or (not step_accepted):
            break

    # Final validation
    opt_ok = bool(tot_cur <= tot0 + 1e-9 and arith_err == 0)
    T_out = Ts if opt_ok else [T.copy() for T in T_inits]
    return {
        "opt_success": opt_ok,
        "status": ("CONVERGED" if (opt_ok and converged) else ("STEP_LIMIT_OK" if opt_ok else "SEGMENT_OPTIMIZER_FALLBACK")),
        "T_list": T_out,
        "segment_len": m,
        "frame_range": [int(seg_records[0]["frame_id"]), int(seg_records[-1]["frame_id"])],
        "iterations": iters,
        "accepted_steps": accepted,
        "rejected_steps": rejected,
        "arithmetic_errors": arith_err,
        "converged": converged,
        "obj_before": {"total": round(tot0, 4), "visual": round(vis0, 4), "temp_pos": round(tp0, 4), "temp_rot": round(tr0, 4)},
        "obj_after": {"total": round(tot_cur, 4), "visual": round(vis_cur, 4), "temp_pos": round(tp_cur, 4), "temp_rot": round(tr_cur, 4)},
        "step_log": step_log,
    }


def _split_continuous_segments(records: List[Dict[str, Any]], T_arr: List[Optional[np.ndarray]], max_gap_frames: int = 1, max_dt_s: float = 0.08) -> List[List[int]]:
    segs: List[List[int]] = []
    cur: List[int] = []
    for idx, r in enumerate(records):
        if r["is_raw_observed"] and T_arr[idx] is not None:
            if not cur:
                cur = [idx]
            else:
                prev_idx = cur[-1]
                df = int(r["frame_id"]) - int(records[prev_idx]["frame_id"])
                dt = float(r["timestamp_s"]) - float(records[prev_idx]["timestamp_s"])
                if df <= max_gap_frames and dt <= max_dt_s:
                    cur.append(idx)
                else:
                    segs.append(cur)
                    cur = [idx]
        else:
            if cur:
                segs.append(cur)
                cur = []
    if cur:
        segs.append(cur)
    return segs


def run_audited_stages(
    records: List[Dict[str, Any]],
    solver: pm.PolyhedralPoseSolver,
    K: np.ndarray,
    dist: np.ndarray,
    weight_scale: float = 1.0,
) -> Dict[str, Any]:
    """Run audited B0 (baseline raw) -> B1 (per-frame weighted LM) -> B2 (segmented SE3 BA)."""
    n = len(records)
    T_b0: List[Optional[np.ndarray]] = []
    T_b1: List[Optional[np.ndarray]] = []
    b1_audits: List[Dict[str, Any]] = []
    obs_dicts: List[Dict[int, Dict[str, Any]]] = []

    for r in records:
        used_obs = r["used_obs"]
        obs_dicts.append(used_obs)
        if not r["is_raw_observed"] or r["T_raw_cam"] is None or not used_obs:
            T_b0.append(None)
            T_b1.append(None)
            b1_audits.append({"status": "NO_BASELINE_OBS", "opt_success": False})
            continue
        T0 = r["T_raw_cam"].copy()
        res1 = refine_single_frame_se3_audited(T0, used_obs, solver.corners3d_body, K, dist)
        T_b0.append(T0)
        T_b1.append(res1["T_cam"])
        b1_audits.append({k: v for k, v in res1.items() if k != "T_cam"})

    segs = _split_continuous_segments(records, T_b1)
    T_b2: List[Optional[np.ndarray]] = [t.copy() if t is not None else None for t in T_b1]
    b2_seg_audits: List[Dict[str, Any]] = []
    frame_b2_status: List[str] = [("NO_BASELINE_OBS" if t is None else "B1_FALLBACK_SHORT_SEG") for t in T_b1]
    frame_b2_reason: List[str] = ["" for _ in range(n)]

    for seg in segs:
        if len(seg) < 3:
            for gi in seg:
                frame_b2_status[gi] = "OPTIMIZED_OBSERVED" if b1_audits[gi].get("opt_success") else "BASELINE_FALLBACK"
            continue
        seg_res = optimize_temporal_se3_segment_audited(
            [records[i] for i in seg],
            [T_b1[i] for i in seg],
            [obs_dicts[i] for i in seg],
            solver.corners3d_body,
            K,
            dist,
            weight_scale=weight_scale,
        )
        b2_seg_audits.append({k: v for k, v in seg_res.items() if k != "T_list"})
        for li, gi in enumerate(seg):
            T_cand = seg_res["T_list"][li]
            mids = sorted(obs_dicts[gi].keys())
            obj_k = np.vstack([solver.corners3d_body[m] for m in mids]).astype(np.float64)
            img_k = np.vstack([obs_dicts[gi][m]["corners"] for m in mids]).astype(np.float64)
            phys = _check_frame_physical(T_cand, obj_k, img_k, K, dist, max_reproj_px=10.5)
            if seg_res["opt_success"] and phys["ok"]:
                T_b2[gi] = T_cand
                frame_b2_status[gi] = "OPTIMIZED_OBSERVED"
                frame_b2_reason[gi] = "OK"
            else:
                # Reject failed optimized result; fall back safely to valid B1/B0 or mark LOST
                if T_b1[gi] is not None:
                    T_b2[gi] = T_b1[gi].copy()
                    frame_b2_status[gi] = "BASELINE_FALLBACK"
                    frame_b2_reason[gi] = f"B2_POSTCHECK_{phys['reason']}"
                elif T_b0[gi] is not None:
                    T_b2[gi] = T_b0[gi].copy()
                    frame_b2_status[gi] = "BASELINE_FALLBACK"
                    frame_b2_reason[gi] = f"B2_POSTCHECK_{phys['reason']}"
                else:
                    T_b2[gi] = None
                    frame_b2_status[gi] = "LOST"
                    frame_b2_reason[gi] = f"B2_FAILED_{phys['reason']}"

    # Stage summary stats
    stage_stats = {}
    for st_name, T_arr in (("B0_RAW", T_b0), ("B1_WEIGHTED_FRAME", T_b1), ("B2_TEMPORAL_SE3", T_b2)):
        reprojs, xdiffs, rdiffs, pf_rep = [], [], [], []
        for k in range(n):
            Tk = T_arr[k]
            if Tk is None or not obs_dicts[k]:
                pf_rep.append(math.nan)
                continue
            mids = sorted(obs_dicts[k].keys())
            obj_k = np.vstack([solver.corners3d_body[m] for m in mids])
            img_k = np.vstack([obs_dicts[k][m]["corners"] for m in mids])
            rv, tv = pm.T_to_rt(Tk)
            pr, _ = cv2.projectPoints(obj_k.reshape(-1, 1, 3), rv, tv, K, dist)
            ek = float(np.mean(np.linalg.norm(pr.reshape(-1, 2) - img_k, axis=1)))
            reprojs.append(ek)
            pf_rep.append(round(ek, 4))
            if T_b0[k] is not None:
                xdiffs.append(float(np.linalg.norm(Tk[:3, 3] - T_b0[k][:3, 3])))
                rdiffs.append(pm.geodesic_angle_deg(Tk[:3, :3], T_b0[k][:3, :3]))
        stage_stats[st_name] = {
            "observed_frames": sum(1 for x in T_arr if x is not None),
            "fit_reproj_px": _stat_full(reprojs),
            "xyz_diff_vs_b0_mm": _stat_full(xdiffs),
            "rot_diff_vs_b0_deg": _stat_full(rdiffs),
            "per_frame_reproj": pf_rep,
        }

    return {
        "T_b0": T_b0,
        "T_b1": T_b1,
        "T_b2": T_b2,
        "b1_audits": b1_audits,
        "b2_seg_audits": b2_seg_audits,
        "frame_b2_status": frame_b2_status,
        "frame_b2_reason": frame_b2_reason,
        "stage_stats": stage_stats,
        "segments": segs,
    }


def v41_motion_limits(rows, transforms):
    """Per-video p99 limits, using only adjacent accepted multi-marker PTS samples."""
    vel, acc, omega = [], [], []
    previous = None
    for i in range(1, len(rows)):
        good = all(
            transforms[j] is not None
            and rows[j].get("pose_status") == "DIRECT_MULTI_MARKER"
            and str(rows[j].get("accepted_intrinsic", True)).lower() in ("true", "1")
            for j in (i - 1, i)
        )
        dt = float(rows[i]["timestamp_s"]) - float(rows[i - 1]["timestamp_s"])
        consecutive = int(rows[i]["frame_id"]) == int(rows[i - 1]["frame_id"]) + 1
        if not good or not consecutive or not 0 < dt <= 0.2:
            previous = None
            continue
        T0, T1 = transforms[i - 1], transforms[i]
        tip = np.array([0., 0., -88.])
        v = ((T1[:3, :3] @ tip + T1[:3, 3]) -
             (T0[:3, :3] @ tip + T0[:3, 3])) / dt
        vel.append(float(np.linalg.norm(v)))
        omega.append(float(np.linalg.norm(so3_log(T1[:3, :3] @ T0[:3, :3].T))) / dt)
        if previous is not None and previous[0] == i - 1:
            acc.append(float(np.linalg.norm(2 * (v - previous[1]) / (dt + previous[2]))))
        previous = (i, v, dt)
    p99 = lambda a: float(np.percentile(a, 99)) if len(a) >= 3 else None
    return dict(angular_velocity_rad_s=p99(omega), tip_acceleration_mm_s2=p99(acc),
                tip_velocity_mm_s=p99(vel), n_pairs=len(vel), n_triples=len(acc),
                status="PER_VIDEO_P99_GOOD_PTS" if len(acc) >= 3 else "INSUFFICIENT_GOOD_PTS")
