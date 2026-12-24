"""Robot workspace sizing, anisotropic X/Y/Z character scaling, and external inspection export.

Reads robot DH parameters (RobotModel), placement transforms (T_R_B0, T_F_B), and a source B0/SE3/nib
trajectory to:
1. Measure character bounding box (Width X, Height Y, Depth Z) and probe the robot's reachable IK workspace.
2. Compute safe maximum scale or apply custom (scale_x / target_W, scale_y / target_H, scale_z, z_offset).
3. Emit a clearly tagged DERIVED scaled workbook (scaled_trajectory.xlsx) + 6DOF Robot IK/FK + flat inspection CSV
   ready for both TOOL_THU_PHAP playback and external robot verification software.
"""
from __future__ import annotations

import csv
import hashlib
import json
import math
import uuid
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
try:
    from .tzvn import TZ_VN as _TZ_VN_SAFE
except ImportError:                     # module loaded outside the core package
    from tzvn import TZ_VN as _TZ_VN_SAFE  # type: ignore

import numpy as np

from .b0_reference import R_to_quat, TCP_LOCAL_MM, TIP_LOCAL_MM, quat_to_R, rpy_zyx_from_R
from .robot_export import read_robot_trajectory_xlsx, verify_robot_trajectory_parity
from .robot_kinematics import RobotModel, solve_trajectory_ik
from .robot_simulator import run_or_load_robot_pipeline
from .trajectory_simulator import SimulatorData
from .xlsx_export import VALID_POSE_STATUSES, export_trajectory_excel, read_trajectory_xlsx

TZ_VN = _TZ_VN_SAFE


def _sim_rows_to_ik_dicts(rows: List[Dict[str, Any]], ref_id: str = "0") -> List[Dict[str, Any]]:
    """Convert parsed SimulatorData rows into flat B0 dicts accepted directly by solve_trajectory_ik."""
    out: List[Dict[str, Any]] = []
    for r in rows:
        b0 = r["b0"]
        valid = bool(b0.get("valid"))
        d: Dict[str, Any] = {
            "frame_id": int(r["frame_id"]),
            "pts": r["pts"],
            "time_base": r["time_base"],
            "timestamp_s": r["timestamp_s"],
            "delta_t_s": r.get("delta_t_s"),
            "pose_status": r["pose_status"] if valid else "TRACKING_LOST",
            "accepted_intrinsic": bool(valid),
            "coordinate_frame": r.get("coordinate_frame") or (f"B0_FIXED_REF_f{ref_id}" if valid else "CAMERA_FRAME"),
            "reference_frame_id": r.get("reference_frame_id", ref_id),
        }
        if valid:
            xyz, rpy, q = b0["xyz"], b0["rpy"], b0["quat"]
            d.update(
                X_mm=xyz[0], Y_mm=xyz[1], Z_mm=xyz[2],
                Roll_deg=rpy[0], Pitch_deg=rpy[1], Yaw_deg=rpy[2],
                qx=q[0], qy=q[1], qz=q[2], qw=q[3],
            )
        out.append(d)
    return out


def _extract_target_points(rows: List[Dict[str, Any]], scale_target: str = "NOMINAL_TIP") -> Tuple[np.ndarray, List[int]]:
    pts: List[Tuple[float, float, float]] = []
    valid_idxs: List[int] = []
    for i, r in enumerate(rows):
        b0 = r.get("b0") or {}
        if not b0.get("valid"):
            continue
        if scale_target == "MARKER_BASE":
            p = b0.get("xyz")
        elif scale_target == "CONTACT_ESTIMATE":
            c = b0.get("contact") or {}
            p = c.get("xyz") if c.get("valid") else None
        else:
            p = b0.get("tip")
        if p is not None and all(math.isfinite(float(v)) for v in p):
            pts.append((float(p[0]), float(p[1]), float(p[2])))
            valid_idxs.append(i)
    return (np.asarray(pts, dtype=np.float64) if pts else np.zeros((0, 3), dtype=np.float64)), valid_idxs


def analyze_robot_workspace_and_bbox(
    source_path: Path | str,
    model: RobotModel,
    T_R_B0: np.ndarray,
    T_F_B: np.ndarray,
    scale_target: str = "NOMINAL_TIP",
) -> Dict[str, Any]:
    """Measure character 3D bounding box (mm), IK reachability, and robot workspace limits around placement."""
    sim = SimulatorData(Path(source_path))
    rows = sim.rows("accepted")
    pts_b0, valid_idxs = _extract_target_points(rows, scale_target=scale_target)
    if len(pts_b0) == 0:
        raise ValueError(f"Không có điểm hợp lệ cho target '{scale_target}' trong {source_path}")

    mn = np.min(pts_b0, axis=0)
    mx = np.max(pts_b0, axis=0)
    span = mx - mn
    ctr = np.mean(pts_b0, axis=0)
    # Anchor Z at writing base/mean (or 50th percentile) so Z scaling modulates excursion cleanly
    z_anchor = float(np.median(pts_b0[:, 2]))
    anchor_b0 = np.array([float(ctr[0]), float(ctr[1]), z_anchor], dtype=np.float64)

    # Probe robot reachable box around current anchor_b0 using median valid B0 orientation
    R_valid = [np.asarray(rows[i]["b0"]["R"], dtype=np.float64) for i in valid_idxs]
    # Average orthogonal projection for representative pen orientation
    R_sum = np.sum(R_valid, axis=0)
    u_svd, _, vt_svd = np.linalg.svd(R_sum)
    R_med_b0 = u_svd @ vt_svd
    if np.linalg.det(R_med_b0) < 0:
        u_svd[:, -1] *= -1.0
        R_med_b0 = u_svd @ vt_svd

    T_F_B_inv = np.linalg.inv(T_F_B)
    # Sample a 9x9x5 grid inside [-240..240] x [-240..240] x [-80..80] mm around anchor_b0 (405 quick IK calls ~25ms)
    probe_offsets_x = np.linspace(-240.0, 240.0, 9)
    probe_offsets_y = np.linspace(-240.0, 240.0, 9)
    probe_offsets_z = np.linspace(-80.0, 80.0, 5)
    reach_pts_b0 = []
    # Also compute marker position needed so selected target sits at anchor + offset
    local_off = np.zeros(3, dtype=np.float64) if scale_target == "MARKER_BASE" else TIP_LOCAL_MM
    for dx in probe_offsets_x:
        for dy in probe_offsets_y:
            for dz in probe_offsets_z:
                tgt_pt = anchor_b0 + np.array([dx, dy, dz], dtype=np.float64)
                b_pt = tgt_pt - R_med_b0 @ local_off
                T_B0_B = np.eye(4, dtype=np.float64)
                T_B0_B[:3, :3] = R_med_b0
                T_B0_B[:3, 3] = b_pt
                T_R_F = T_R_B0 @ T_B0_B @ T_F_B_inv
                ik = model.ik_candidates(T_R_F)
                if ik["status"] == "IK_OK":
                    reach_pts_b0.append(tgt_pt)

    reach_arr = np.asarray(reach_pts_b0, dtype=np.float64) if reach_pts_b0 else np.zeros((0, 3), dtype=np.float64)
    if len(reach_arr):
        r_min = np.min(reach_arr, axis=0)
        r_max = np.max(reach_arr, axis=0)
        safe_x_half = float(min(anchor_b0[0] - r_min[0], r_max[0] - anchor_b0[0]))
        safe_y_half = float(min(anchor_b0[1] - r_min[1], r_max[1] - anchor_b0[1]))
        safe_z_span = float(r_max[2] - r_min[2])
        ws_bounds = {
            "x_min_b0_mm": round(float(r_min[0]), 1), "x_max_b0_mm": round(float(r_max[0]), 1),
            "y_min_b0_mm": round(float(r_min[1]), 1), "y_max_b0_mm": round(float(r_max[1]), 1),
            "z_min_b0_mm": round(float(r_min[2]), 1), "z_max_b0_mm": round(float(r_max[2]), 1),
            "reachable_grid_points": f"{len(reach_arr)} / 405",
            "estimated_safe_width_x_mm": round(max(0.0, 2.0 * safe_x_half), 1),
            "estimated_safe_height_y_mm": round(max(0.0, 2.0 * safe_y_half), 1),
            "estimated_safe_z_span_mm": round(safe_z_span, 1),
        }
    else:
        ws_bounds = {
            "reachable_grid_points": "0 / 405",
            "estimated_safe_width_x_mm": 0.0,
            "estimated_safe_height_y_mm": 0.0,
            "estimated_safe_z_span_mm": 0.0,
        }

    # Exact current IK check at scale=(1,1,1)
    ref_id = str(sim.metadata.get("reference_frame_id", "0") or "0")
    ik_cur = solve_trajectory_ik(_sim_rows_to_ik_dicts(rows, ref_id), T_R_B0, T_F_B, model)

    # Robot wrist analytical reach info from DH
    a1, a2 = float(model.a[0]), float(model.a[1])
    d1, d4, d6 = float(model.d[0]), float(model.d[3]), float(model.d[5])
    pts_R = (T_R_B0[:3, :3] @ pts_b0.T).T + T_R_B0[:3, 3]
    rad_R = np.linalg.norm(pts_R[:, :2], axis=1)

    return {
        "source_path": str(Path(source_path).resolve()),
        "scale_target": scale_target,
        "valid_point_count": len(pts_b0),
        "character_bbox_b0_mm": {
            "x_min": round(float(mn[0]), 2), "x_max": round(float(mx[0]), 2), "width_x_mm": round(float(span[0]), 2),
            "y_min": round(float(mn[1]), 2), "y_max": round(float(mx[1]), 2), "height_y_mm": round(float(span[1]), 2),
            "z_min": round(float(mn[2]), 2), "z_max": round(float(mx[2]), 2), "depth_z_mm": round(float(span[2]), 2),
            "anchor_b0_mm": [round(float(v), 2) for v in anchor_b0],
        },
        "target_in_robot_frame_R_mm": {
            "radial_min_mm": round(float(np.min(rad_R)), 1),
            "radial_max_mm": round(float(np.max(rad_R)), 1),
            "z_R_min_mm": round(float(np.min(pts_R[:, 2])), 1),
            "z_R_max_mm": round(float(np.max(pts_R[:, 2])), 1),
        },
        "robot_dh_envelope": {
            "profile_id": model.spec.profile_id,
            "base_height_d1_mm": d1,
            "shoulder_offset_a1_mm": a1,
            "upper_arm_a2_mm": a2,
            "forearm_d4_mm": d4,
            "flange_d6_mm": d6,
            "wrist_reach_max_mm": round(a1 + a2 + d4, 1),
            "q_min_deg": list(model.spec.q_min_deg),
            "q_max_deg": list(model.spec.q_max_deg),
        },
        "probed_workspace_around_anchor_b0": ws_bounds,
        "current_scale_1x_ik_summary": {
            "valid_b0_frames": ik_cur["summary"]["valid_b0_frames"],
            "IK_OK": ik_cur["summary"]["IK_OK"],
            "IK_UNREACHABLE": ik_cur["summary"]["IK_UNREACHABLE"],
            "IK_LIMIT_VIOLATION": ik_cur["summary"]["IK_LIMIT_VIOLATION"],
            "IK_SINGULAR": ik_cur["summary"]["IK_SINGULAR"],
            "branch_jumps": ik_cur["summary"]["branch_jumps"],
            "min_limit_margin_deg": ik_cur["summary"].get("min_limit_margin_deg"),
        },
    }


def _apply_scale_to_sim_rows(
    rows: List[Dict[str, Any]],
    anchor_b0: np.ndarray,
    sx: float,
    sy: float,
    sz: float,
    dz_offset_mm: float,
    scale_target: str,
    dx_offset_mm: float = 0.0,
    dy_offset_mm: float = 0.0,
) -> List[Dict[str, Any]]:
    """Return scaled copies of SimulatorData rows preserving timestamps, gaps, orientations & rigid offsets."""
    diag_mat = np.array([sx, sy, sz], dtype=np.float64)
    offset_vec = np.array([dx_offset_mm, dy_offset_mm, dz_offset_mm], dtype=np.float64)
    out: List[Dict[str, Any]] = []
    local_target = np.zeros(3, dtype=np.float64) if scale_target == "MARKER_BASE" else TIP_LOCAL_MM

    for r in rows:
        rr = dict(r)
        b0 = dict(r["b0"])
        if not b0.get("valid"):
            rr["b0"] = b0
            out.append(rr)
            continue

        R = np.asarray(b0["R"], dtype=np.float64)
        c_old = b0.get("contact")
        if scale_target == "CONTACT_ESTIMATE" and isinstance(c_old, dict) and c_old.get("valid"):
            p_src = np.asarray(c_old["xyz"], dtype=np.float64)
            p_scaled = anchor_b0 + diag_mat * (p_src - anchor_b0) + offset_vec
            # Preserve deflection vector between contact & nominal tip while moving rigid body cleanly
            deflect = p_src - np.asarray(b0["tip"], dtype=np.float64)
            tip_new = p_scaled - deflect
            b0_new = tip_new - R @ TIP_LOCAL_MM
            contact_new = {"valid": True, "xyz": tuple(float(v) for v in p_scaled), "source": c_old.get("source", "")}
        else:
            p_src = np.asarray(b0["xyz"] if scale_target == "MARKER_BASE" else b0["tip"], dtype=np.float64)
            p_scaled = anchor_b0 + diag_mat * (p_src - anchor_b0) + offset_vec
            if scale_target == "MARKER_BASE":
                b0_new = p_scaled
                tip_new = b0_new + R @ TIP_LOCAL_MM
            else:
                tip_new = p_scaled
                b0_new = tip_new - R @ local_target
            if isinstance(c_old, dict) and c_old.get("valid"):
                c_scaled = anchor_b0 + diag_mat * (np.asarray(c_old["xyz"], dtype=np.float64) - anchor_b0) + offset_vec
                contact_new = {"valid": True, "xyz": tuple(float(v) for v in c_scaled), "source": c_old.get("source", "")}
            else:
                contact_new = {"valid": False, "xyz": (math.nan, math.nan, math.nan), "source": ""}

        tcp_new = b0_new + R @ TCP_LOCAL_MM
        b0["xyz"] = tuple(float(v) for v in b0_new)
        b0["tip"] = tuple(float(v) for v in tip_new)
        b0["tcp"] = tuple(float(v) for v in tcp_new)
        b0["contact"] = contact_new
        rr["b0"] = b0
        out.append(rr)
    return out


def compute_max_safe_uniform_scale(
    source_path: Path | str,
    model: RobotModel,
    T_R_B0: np.ndarray,
    T_F_B: np.ndarray,
    scale_target: str = "NOMINAL_TIP",
    min_ik_fraction: float = 0.98,
    min_margin_deg: float = 2.0,
) -> Dict[str, Any]:
    """Binary-search maximum uniform XY scale factor keeping >=98% valid frames IK_OK without branch jumps."""
    info = analyze_robot_workspace_and_bbox(source_path, model, T_R_B0, T_F_B, scale_target=scale_target)
    anchor_b0 = np.asarray(info["character_bbox_b0_mm"]["anchor_b0_mm"], dtype=np.float64)
    sim_obj = SimulatorData(Path(source_path))
    rows = sim_obj.rows("accepted")
    ref_id = str(sim_obj.metadata.get("reference_frame_id", "0") or "0")
    cur_sm = info["current_scale_1x_ik_summary"]
    cur_frac = float(cur_sm["IK_OK"]) / max(1, int(cur_sm["valid_b0_frames"]))
    eff_min_frac = min(min_ik_fraction, max(0.80, cur_frac - 0.005))

    def _check_scale(s_xy: float) -> Tuple[bool, Dict[str, Any]]:
        scaled_rows = _apply_scale_to_sim_rows(rows, anchor_b0, s_xy, s_xy, 1.0, 0.0, scale_target)
        ik_r = solve_trajectory_ik(_sim_rows_to_ik_dicts(scaled_rows, ref_id), T_R_B0, T_F_B, model)
        sm = ik_r["summary"]
        n_val = max(1, int(sm["valid_b0_frames"]))
        frac = float(sm["IK_OK"]) / n_val
        margin = sm.get("min_limit_margin_deg")
        ok = (frac >= eff_min_frac) and (int(sm["branch_jumps"]) == 0) and (margin is None or float(margin) >= min_margin_deg)
        return ok, sm

    # Sweep upward from 0.25 to 4.0 to bracket feasible scale interval cleanly
    s_grid = [0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0]
    best_s = 0.0
    best_sm: Dict[str, Any] = {}
    hi_bad: Optional[float] = None
    for sv in s_grid:
        ok, sm = _check_scale(sv)
        if ok:
            best_s = sv
            best_sm = sm
        elif best_s > 0.0:
            hi_bad = sv
            break

    if best_s > 0.0 and hi_bad is not None:
        lo, hi = best_s, hi_bad
        for _ in range(8):
            mid = 0.5 * (lo + hi)
            ok_m, sm_m = _check_scale(mid)
            if ok_m:
                best_s = mid
                best_sm = sm_m
                lo = mid
            else:
                hi = mid

    bbox = info["character_bbox_b0_mm"]
    return {
        "max_safe_xy_scale": round(float(best_s), 3),
        "max_safe_width_x_mm": round(float(best_s * bbox["width_x_mm"]), 1),
        "max_safe_height_y_mm": round(float(best_s * bbox["height_y_mm"]), 1),
        "base_width_x_mm": bbox["width_x_mm"],
        "base_height_y_mm": bbox["height_y_mm"],
        "ik_summary_at_max": best_sm,
    }


def scale_and_export_for_robot_sim(
    source_path: Path | str,
    output_parent_dir: Path | str,
    model: RobotModel,
    T_R_B0: np.ndarray,
    T_F_B: np.ndarray,
    placement_info: Dict[str, Any],
    scale_x: Optional[float] = None,
    scale_y: Optional[float] = None,
    scale_z: float = 1.0,
    target_width_mm: Optional[float] = None,
    target_height_mm: Optional[float] = None,
    z_offset_mm: float = 0.0,
    scale_target: str = "NOMINAL_TIP",
    x_offset_mm: float = 0.0,
    y_offset_mm: float = 0.0,
) -> Dict[str, Any]:
    """Scale character XYZ trajectory cleanly, export XLSX + Robot 6DOF IK/FK + inspection CSV."""
    src_p = Path(source_path).resolve()
    sim = SimulatorData(src_p)
    rows = sim.rows("accepted")
    pts_b0, _ = _extract_target_points(rows, scale_target=scale_target)
    if len(pts_b0) == 0:
        raise ValueError(f"Không có dữ liệu hợp lệ cho target '{scale_target}'")

    mn = np.min(pts_b0, axis=0)
    mx = np.max(pts_b0, axis=0)
    cur_w = max(1e-3, float(mx[0] - mn[0]))
    cur_h = max(1e-3, float(mx[1] - mn[1]))
    ctr = np.mean(pts_b0, axis=0)
    anchor_b0 = np.array([float(ctr[0]), float(ctr[1]), float(np.median(pts_b0[:, 2]))], dtype=np.float64)

    sx = float(target_width_mm / cur_w) if target_width_mm is not None and target_width_mm > 0.0 else float(scale_x if scale_x is not None else 1.0)
    sy = float(target_height_mm / cur_h) if target_height_mm is not None and target_height_mm > 0.0 else float(scale_y if scale_y is not None else 1.0)
    sz = float(scale_z)
    if sx <= 0.0 or sy <= 0.0 or sz <= 0.0:
        raise ValueError("Hệ số scale X, Y, Z phải > 0.")

    scaled_sim_rows = _apply_scale_to_sim_rows(
        rows, anchor_b0, sx, sy, sz, z_offset_mm, scale_target,
        dx_offset_mm=x_offset_mm, dy_offset_mm=y_offset_mm,
    )

    # Convert scaled rows into official export_trajectory_excel diagnostic rows (explicitly DERIVED!)
    ref_id = str(sim.metadata.get("reference_frame_id", "0") or "0")
    out_rows: List[Dict[str, Any]] = []
    for r in scaled_sim_rows:
        b0 = r["b0"]
        cam = r.get("camera") or {}
        valid = bool(b0.get("valid"))
        drow: Dict[str, Any] = {
            "frame_id": int(r["frame_id"]),
            "pts": r["pts"],
            "time_base": r["time_base"],
            "timestamp_s": r["timestamp_s"],
            "pose_status": r["pose_status"] if valid else "TRACKING_LOST",
            "accepted_intrinsic": bool(valid),
            "coordinate_frame": f"B0_FIXED_REF_f{ref_id}" if valid else "CAMERA_FRAME",
            "reference_frame_id": ref_id,
            "measurement_source": f"DERIVED_SCALED_XYZ({sx:.3f},{sy:.3f},{sz:.3f})",
            "trust_tier": "ACCEPTED_INTRINSIC" if valid else "LOST_OR_NOT_PROCESSED",
            "review_reason": f"DERIVED_SCALED_FOR_ROBOT_SIM(target={scale_target},dz={z_offset_mm:.2f}mm)",
            "reprojection_error_px": r.get("reprojection_error_px"),
            "calibration_status": sim.metadata.get("calibration_status", "PROVISIONAL_CALIBRATION"),
            "geometry_version": sim.metadata.get("geometry_version", ""),
            "mode": sim.metadata.get("mode", "accuracy"),
            "optimization_stage": "DERIVED_SCALED_SIMULATION_TRAJECTORY",
        }
        if valid:
            xyz, rpy, q = b0["xyz"], b0["rpy"], b0["quat"]
            tcp, tip = b0["tcp"], b0["tip"]
            drow.update(
                x_rel_mm=xyz[0], y_rel_mm=xyz[1], z_rel_mm=xyz[2],
                roll_rel_deg=rpy[0], pitch_rel_deg=rpy[1], yaw_rel_deg=rpy[2],
                qx_rel=q[0], qy_rel=q[1], qz_rel=q[2], qw_rel=q[3],
                tcp_x_rel_mm=tcp[0], tcp_y_rel_mm=tcp[1], tcp_z_rel_mm=tcp[2],
                tip_x_rel_mm=tip[0], tip_y_rel_mm=tip[1], tip_z_rel_mm=tip[2],
            )
            if b0.get("contact", {}).get("valid"):
                cxyz = b0["contact"]["xyz"]
                drow.update(contact_x_B0_mm=cxyz[0], contact_y_B0_mm=cxyz[1], contact_z_B0_mm=cxyz[2])
            if cam.get("valid"):
                c_xyz, c_rpy, c_q = cam["xyz"], cam["rpy"], cam["quat"]
                drow.update(
                    x_mm=c_xyz[0], y_mm=c_xyz[1], z_mm=c_xyz[2],
                    roll_deg=c_rpy[0], pitch_deg=c_rpy[1], yaw_deg=c_rpy[2],
                    qx=c_q[0], qy=c_q[1], qz=c_q[2], qw=c_q[3],
                )
        out_rows.append(drow)

    stamp = datetime.now(TZ_VN).strftime("%Y%m%d_%H%M%S")
    tag_dir = Path(output_parent_dir).resolve() / f"scaled_{stamp}_{uuid.uuid4().hex[:6]}"
    tag_dir.mkdir(parents=True, exist_ok=True)
    scaled_xlsx = tag_dir / "scaled_trajectory.xlsx"
    scaled_manifest = {
        "status": "COMPLETE",
        "source": str(src_p),
        "source_sha256": hashlib.sha256(src_p.read_bytes()).hexdigest(),
        "mode": sim.metadata.get("mode", "accuracy"),
        "optimization_stage": "DERIVED_SCALED_SIMULATION_TRAJECTORY",
        "calibration_status": sim.metadata.get("calibration_status", "PROVISIONAL_CALIBRATION"),
        "geometry_version": sim.metadata.get("geometry_version", ""),
        "reference_frame_id": ref_id,
        "source_frames": len(out_rows),
        "scale_params": {
            "scale_target": scale_target,
            "scale_x": round(sx, 4),
            "scale_y": round(sy, 4),
            "scale_z": round(sz, 4),
            "x_offset_mm": round(float(x_offset_mm), 3),
            "y_offset_mm": round(float(y_offset_mm), 3),
            "z_offset_mm": round(float(z_offset_mm), 3),
            "anchor_b0_mm": [round(float(v), 3) for v in anchor_b0],
            "original_width_x_mm": round(cur_w, 2),
            "original_height_y_mm": round(cur_h, 2),
            "scaled_width_x_mm": round(cur_w * sx, 2),
            "scaled_height_y_mm": round(cur_h * sy, 2),
        },
    }
    export_trajectory_excel(scaled_xlsx, out_rows, scaled_manifest)

    # Run full Robot 6DOF IK/FK pipeline on scaled_trajectory.xlsx
    rob_res = run_or_load_robot_pipeline(tag_dir, scaled_xlsx, model, T_R_B0, T_F_B, placement_info, force_recompute=True)
    rob_dir = Path(rob_res["robot_dir"])
    parity = verify_robot_trajectory_parity(rob_dir, model)
    wb_rob = read_robot_trajectory_xlsx(Path(rob_res["robot_xlsx"]))

    # Emit compact flat CSV specifically formatted for external robot/CAD/simulation inspection software
    insp_csv = tag_dir / "scaled_inspection_robot_export.csv"
    pm_rs = wb_rob["POSE_MEASURED"]
    prt_rs = wb_rob["POSE_ROBOT_TARGET"]
    jt_rs = wb_rob["JOINT_TRAJECTORY"]
    fk_rs = wb_rob["FK_VERIFICATION"]
    insp_cols = [
        "frame_id", "timestamp_s", "trajectory_kind", "placement_status",
        "scale_x", "scale_y", "scale_z", "z_offset_mm",
        "B0_X_mm", "B0_Y_mm", "B0_Z_mm", "Tip_B0_X_mm", "Tip_B0_Y_mm", "Tip_B0_Z_mm",
        "Robot_Target_X_mm", "Robot_Target_Y_mm", "Robot_Target_Z_mm",
        "Robot_Target_Roll_deg", "Robot_Target_Pitch_deg", "Robot_Target_Yaw_deg",
        "q1_deg", "q2_deg", "q3_deg", "q4_deg", "q5_deg", "q6_deg",
        "ik_status", "fk_pos_err_mm", "fk_rot_err_deg", "segment_id", "branch_jump",
    ]
    with insp_csv.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=insp_cols)
        w.writeheader()
        for r_orig, pm_r, prt_r, jt_r, fk_r in zip(out_rows, pm_rs, prt_rs, jt_rs, fk_rs):
            w.writerow({
                "frame_id": pm_r["frame_id"],
                "timestamp_s": pm_r["timestamp_s"],
                "trajectory_kind": "DERIVED_SCALED_SIMULATION_TRAJECTORY",
                "placement_status": prt_r["placement_status"],
                "scale_x": round(sx, 4), "scale_y": round(sy, 4), "scale_z": round(sz, 4), "z_offset_mm": round(float(z_offset_mm), 3),
                "B0_X_mm": pm_r["B0_X_mm"], "B0_Y_mm": pm_r["B0_Y_mm"], "B0_Z_mm": pm_r["B0_Z_mm"],
                "Tip_B0_X_mm": r_orig.get("tip_x_rel_mm"), "Tip_B0_Y_mm": r_orig.get("tip_y_rel_mm"), "Tip_B0_Z_mm": r_orig.get("tip_z_rel_mm"),
                "Robot_Target_X_mm": prt_r["target_X_mm"], "Robot_Target_Y_mm": prt_r["target_Y_mm"], "Robot_Target_Z_mm": prt_r["target_Z_mm"],
                "Robot_Target_Roll_deg": prt_r["target_Roll_deg"], "Robot_Target_Pitch_deg": prt_r["target_Pitch_deg"], "Robot_Target_Yaw_deg": prt_r["target_Yaw_deg"],
                "q1_deg": jt_r["q1_deg"], "q2_deg": jt_r["q2_deg"], "q3_deg": jt_r["q3_deg"],
                "q4_deg": jt_r["q4_deg"], "q5_deg": jt_r["q5_deg"], "q6_deg": jt_r["q6_deg"],
                "ik_status": jt_r["ik_status"],
                "fk_pos_err_mm": fk_r["fk_pos_err_mm"],
                "fk_rot_err_deg": fk_r["fk_rot_err_deg"],
                "segment_id": jt_r["segment_id"],
                "branch_jump": jt_r["branch_jump"],
            })

    rob_man = json.loads((rob_dir / "robot_cache_manifest.json").read_text("utf-8"))
    out_summary = {
        "scaled_dir": str(tag_dir),
        "scaled_xlsx": str(scaled_xlsx),
        "robot_xlsx": str(rob_res["robot_xlsx"]),
        "inspection_csv": str(insp_csv),
        "robot_parity_ok": parity.get("ok"),
        "scale_params": scaled_manifest["scale_params"],
        "ik_summary": rob_man["summary"],
    }
    (tag_dir / "scaled_report.json").write_text(json.dumps(out_summary, ensure_ascii=False, indent=2), encoding="utf-8")
    return out_summary
