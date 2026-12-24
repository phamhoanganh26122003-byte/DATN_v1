"""Robot trajectory workbook exporter (robot_trajectory.xlsx), CSV/JSONL, contiguous segments & parity auditor.

Implements LỆNH 07 & LỆNH 10 cleanly using xlsx_export stdlib OOXML helpers.
"""
from __future__ import annotations

import csv
import hashlib
import json
import math
import time
import zipfile
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from .robot_kinematics import (
    FK_POS_VERIFY_TOL_MM,
    FK_ROT_VERIFY_TOL_DEG,
    R_to_rpy_deg,
    RobotModel,
    SOLVER_ALGORITHM_VERSION,
    SOLVER_CAUSALITY,
    geodesic_angle_deg,
    kinematics_code_fingerprint,
    quat_to_R,
    rpy_deg_to_R,
)
from .xlsx_export import _NS_MAIN, _NS_REL, _exact_pts_value, _finite_float, _parse_sheet_rows, _write_workbook


def export_code_fingerprint() -> str:
    """Short SHA-256 of this module for strict derived cache invalidation."""
    return hashlib.sha256(Path(__file__).read_bytes()).hexdigest()[:16]

POSE_MEASURED_COLS = [
    "sample_id", "sample_kind", "frame_id", "left_frame_id", "right_frame_id",
    "pts", "time_base", "timestamp_s", "delta_t_s",
    "b0_pose_status", "b0_accepted",
    "B0_X_mm", "B0_Y_mm", "B0_Z_mm",
    "B0_Roll_deg", "B0_Pitch_deg", "B0_Yaw_deg",
    "B0_qx", "B0_qy", "B0_qz", "B0_qw",
    "calibration_status",
]

POSE_ROBOT_TARGET_COLS = [
    "frame_id", "pts", "time_base", "timestamp_s",
    "target_valid", "placement_status",
    "target_X_mm", "target_Y_mm", "target_Z_mm",
    "target_Roll_deg", "target_Pitch_deg", "target_Yaw_deg",
    "target_qx", "target_qy", "target_qz", "target_qw",
]

JOINT_TRAJECTORY_COLS = [
    "frame_id", "pts", "time_base", "timestamp_s",
    "q1_deg", "q2_deg", "q3_deg", "q4_deg", "q5_deg", "q6_deg",
    "ik_status", "ik_branch", "near_singular", "prior_reset_after_gap", "branch_jump",
    "segment_id", "ik_reason",
    "segment_continuous_ok", "segment_break_reason", "segment_start_policy",
    "min_limit_margin_deg",
    "dq1_deg_s", "dq2_deg_s", "dq3_deg_s", "dq4_deg_s", "dq5_deg_s", "dq6_deg_s",
    "ddq1_deg_s2", "ddq2_deg_s2", "ddq3_deg_s2", "ddq4_deg_s2", "ddq5_deg_s2", "ddq6_deg_s2",
    "diff_method", "diff_dt_s", "step_dt_s",
    "visual_b0_ok", "ik_limit_ok", "fk_reproduce_ok", "motion_continuous_ok",
    "vel_acc_collision_status",
]

FK_VERIFICATION_COLS = [
    "frame_id", "pts", "time_base", "timestamp_s",
    "fk_valid",
    "fk_X_mm", "fk_Y_mm", "fk_Z_mm",
    "fk_Roll_deg", "fk_Pitch_deg", "fk_Yaw_deg",
    "fk_qx", "fk_qy", "fk_qz", "fk_qw",
    "fk_pos_err_mm", "fk_rot_err_deg", "fk_verify_ok",
]

SEGMENT_MOTION_COLS = [
    "segment_id", "frame_start", "frame_end", "sample_count",
    "t_start_s", "t_end_s", "duration_s",
    "continuous_no_jump", "jump_count", "near_singular_count",
    "min_limit_margin_deg", "max_abs_dq_deg_s", "max_abs_ddq_deg_s2",
    "segment_break_reason", "segment_start_policy", "vel_acc_collision_status",
]

FLAT_EXPORT_COLS = [
    "sample_id", "sample_kind", "frame_id", "left_frame_id", "right_frame_id",
    "pts", "time_base", "timestamp_s", "delta_t_s",
    "b0_pose_status", "b0_accepted",
    "B0_X_mm", "B0_Y_mm", "B0_Z_mm", "B0_Roll_deg", "B0_Pitch_deg", "B0_Yaw_deg",
    "B0_qx", "B0_qy", "B0_qz", "B0_qw",
    "target_valid", "placement_status",
    "target_X_mm", "target_Y_mm", "target_Z_mm", "target_Roll_deg", "target_Pitch_deg", "target_Yaw_deg",
    "target_qx", "target_qy", "target_qz", "target_qw",
    "q1_deg", "q2_deg", "q3_deg", "q4_deg", "q5_deg", "q6_deg",
    "ik_status", "ik_branch", "near_singular", "prior_reset_after_gap", "branch_jump", "segment_id", "ik_reason",
    "segment_continuous_ok", "segment_break_reason", "segment_start_policy", "min_limit_margin_deg",
    "dq1_deg_s", "dq2_deg_s", "dq3_deg_s", "dq4_deg_s", "dq5_deg_s", "dq6_deg_s",
    "ddq1_deg_s2", "ddq2_deg_s2", "ddq3_deg_s2", "ddq4_deg_s2", "ddq5_deg_s2", "ddq6_deg_s2",
    "diff_method", "diff_dt_s", "step_dt_s",
    "visual_b0_ok", "ik_limit_ok", "fk_reproduce_ok", "motion_continuous_ok", "vel_acc_collision_status",
    "fk_valid",
    "fk_X_mm", "fk_Y_mm", "fk_Z_mm", "fk_Roll_deg", "fk_Pitch_deg", "fk_Yaw_deg",
    "fk_qx", "fk_qy", "fk_qz", "fk_qw",
    "fk_pos_err_mm", "fk_rot_err_deg", "fk_verify_ok",
]


def _sha256(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def export_robot_trajectory(
    run_dir: Path,
    ik_result: Dict[str, Any],
    model: RobotModel,
    source_xlsx_path: Path,
    placement_info: Dict[str, Any],
    calibration_status: str = "PROVISIONAL_CALIBRATION",
    write_segments: bool = True,
    source_meta: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Export robot_trajectory.xlsx (8 sheets), CSV, JSONL, and contiguous segments cleanly inside run_dir."""
    t0 = time.perf_counter()
    run_dir = Path(run_dir).resolve()
    rows = ik_result["rows"]
    summary = ik_result["summary"]
    placement_status = str(ik_result["placement_status"])

    pm_rows: List[List[Any]] = []
    prt_rows: List[List[Any]] = []
    jt_rows: List[List[Any]] = []
    fk_rows: List[List[Any]] = []
    flat_dicts: List[Dict[str, Any]] = []

    for r in rows:
        fid_raw = r.get("frame_id")
        fid: Optional[int] = int(fid_raw) if fid_raw is not None else None
        sid_raw = r.get("sample_id")
        sid: Optional[int] = int(sid_raw) if sid_raw is not None else None
        skind = str(r.get("sample_kind") or "")
        lfid = r.get("left_frame_id")
        rfid = r.get("right_frame_id")
        pts_cell = _exact_pts_value(r["pts"]) if r.get("pts") is not None else None
        tb = str(r["time_base"])
        ts = r["timestamp_s"]
        dt = r["delta_t_s"]
        bx, by, bz = r["b0_xyz"]
        br, bp, byw = r["b0_rpy"]
        bqx, bqy, bqz, bqw = r["b0_quat"]
        tx, ty, tz = r["target_xyz"]
        tr, tp, tyw = r["target_rpy"]
        tqx, tqy, tqz, tqw = r["target_quat"]
        qs = r["q_deg"]
        dqs = r.get("dq_deg_s", [None] * 6)
        ddqs = r.get("ddq_deg_s2", [None] * 6)
        fx, fy, fz = r["fk_xyz"]
        fr, fp, fyw = r["fk_rpy"]
        fqx, fqy, fqz, fqw = r["fk_quat"]

        pm_rows.append([
            sid, skind, fid, lfid, rfid,
            pts_cell, tb, ts, dt, r["b0_pose_status"], bool(r["b0_accepted"]),
            bx, by, bz, br, bp, byw, bqx, bqy, bqz, bqw, calibration_status,
        ])
        prt_rows.append([
            fid, pts_cell, tb, ts, bool(r["target_valid"]), placement_status,
            tx, ty, tz, tr, tp, tyw, tqx, tqy, tqz, tqw,
        ])
        jt_rows.append([
            fid, pts_cell, tb, ts,
            qs[0], qs[1], qs[2], qs[3], qs[4], qs[5],
            r["ik_status"], r["ik_branch"], bool(r["near_singular"]),
            bool(r["prior_reset_after_gap"]), bool(r["branch_jump"]),
            int(r["segment_id"]), r["ik_reason"],
            bool(r.get("segment_continuous_ok", False)),
            r.get("segment_break_reason", ""),
            r.get("segment_start_policy", ""),
            r.get("min_limit_margin_deg"),
            dqs[0], dqs[1], dqs[2], dqs[3], dqs[4], dqs[5],
            ddqs[0], ddqs[1], ddqs[2], ddqs[3], ddqs[4], ddqs[5],
            r.get("diff_method", "NONE"),
            r.get("diff_dt_s"),
            r.get("step_dt_s"),
            bool(r.get("visual_b0_ok", r["b0_accepted"])),
            bool(r.get("ik_limit_ok", r["ik_status"] == "IK_OK")),
            bool(r.get("fk_reproduce_ok", False)),
            bool(r.get("motion_continuous_ok", False)),
            str(r.get("vel_acc_collision_status", "NOT_ASSESSED")),
        ])
        fk_rows.append([
            fid, pts_cell, tb, ts, bool(r["fk_valid"]),
            fx, fy, fz, fr, fp, fyw, fqx, fqy, fqz, fqw,
            r["fk_pos_err_mm"], r["fk_rot_err_deg"], r["fk_verify_ok"],
        ])

        flat_dicts.append({
            "sample_id": sid, "sample_kind": skind,
            "frame_id": fid, "left_frame_id": lfid, "right_frame_id": rfid,
            "pts": (None if r.get("pts") is None else str(r["pts"])), "time_base": tb, "timestamp_s": ts, "delta_t_s": dt,
            "b0_pose_status": r["b0_pose_status"], "b0_accepted": bool(r["b0_accepted"]),
            "B0_X_mm": bx, "B0_Y_mm": by, "B0_Z_mm": bz, "B0_Roll_deg": br, "B0_Pitch_deg": bp, "B0_Yaw_deg": byw,
            "B0_qx": bqx, "B0_qy": bqy, "B0_qz": bqz, "B0_qw": bqw,
            "target_valid": bool(r["target_valid"]), "placement_status": placement_status,
            "target_X_mm": tx, "target_Y_mm": ty, "target_Z_mm": tz,
            "target_Roll_deg": tr, "target_Pitch_deg": tp, "target_Yaw_deg": tyw,
            "target_qx": tqx, "target_qy": tqy, "target_qz": tqz, "target_qw": tqw,
            "q1_deg": qs[0], "q2_deg": qs[1], "q3_deg": qs[2], "q4_deg": qs[3], "q5_deg": qs[4], "q6_deg": qs[5],
            "ik_status": r["ik_status"], "ik_branch": r["ik_branch"],
            "near_singular": bool(r["near_singular"]), "prior_reset_after_gap": bool(r["prior_reset_after_gap"]),
            "branch_jump": bool(r["branch_jump"]), "segment_id": int(r["segment_id"]), "ik_reason": r["ik_reason"],
            "segment_continuous_ok": bool(r.get("segment_continuous_ok", False)),
            "segment_break_reason": r.get("segment_break_reason", ""),
            "segment_start_policy": r.get("segment_start_policy", ""),
            "min_limit_margin_deg": r.get("min_limit_margin_deg"),
            "dq1_deg_s": dqs[0], "dq2_deg_s": dqs[1], "dq3_deg_s": dqs[2],
            "dq4_deg_s": dqs[3], "dq5_deg_s": dqs[4], "dq6_deg_s": dqs[5],
            "ddq1_deg_s2": ddqs[0], "ddq2_deg_s2": ddqs[1], "ddq3_deg_s2": ddqs[2],
            "ddq4_deg_s2": ddqs[3], "ddq5_deg_s2": ddqs[4], "ddq6_deg_s2": ddqs[5],
            "diff_method": r.get("diff_method", "NONE"),
            "diff_dt_s": r.get("diff_dt_s"),
            "step_dt_s": r.get("step_dt_s"),
            "visual_b0_ok": bool(r.get("visual_b0_ok", r["b0_accepted"])),
            "ik_limit_ok": bool(r.get("ik_limit_ok", r["ik_status"] == "IK_OK")),
            "fk_reproduce_ok": bool(r.get("fk_reproduce_ok", False)),
            "motion_continuous_ok": bool(r.get("motion_continuous_ok", False)),
            "vel_acc_collision_status": str(r.get("vel_acc_collision_status", "NOT_ASSESSED")),
            "fk_valid": bool(r["fk_valid"]),
            "fk_X_mm": fx, "fk_Y_mm": fy, "fk_Z_mm": fz, "fk_Roll_deg": fr, "fk_Pitch_deg": fp, "fk_Yaw_deg": fyw,
            "fk_qx": fqx, "fk_qy": fqy, "fk_qz": fqz, "fk_qw": fqw,
            "fk_pos_err_mm": r["fk_pos_err_mm"], "fk_rot_err_deg": r["fk_rot_err_deg"], "fk_verify_ok": r["fk_verify_ok"],
        })

    T_R_B0 = ik_result["T_R_B0"]
    T_F_B = ik_result["T_F_B"]
    T_B_F = ik_result["T_B_F"]

    tf_rows: List[List[Any]] = [
        ["placement_status", placement_status, "", "", "", "SIMULATION_ONLY_ASSUMED_PLACEMENT chưa phải đo đạc vật lý robot-bàn/cổ tay"],
        ["is_physically_calibrated", bool(placement_info.get("is_physically_calibrated", False)), "", "", "", "Cần đo ngoại tham số robot-bàn (T_R_B0) và gá cứng marker (T_F_B)"],
        ["formula", "T_R_F(t) = T_R_B0 @ T_B0_B(t) @ inv(T_F_B)", "", "", "", "T_A_B biến đổi tọa độ từ B sang A"],
        ["T_R_B0_xyz_mm", json.dumps(placement_info.get("T_R_B0_xyz_mm", [])), "", "", "", placement_status],
        ["T_R_B0_rpy_deg", json.dumps(placement_info.get("T_R_B0_rpy_deg", [])), "", "", "", "R = Rz(Yaw)*Ry(Pitch)*Rx(Roll)"],
        ["T_F_B_xyz_mm", json.dumps(placement_info.get("T_F_B_xyz_mm", [])), "", "", "", placement_status],
        ["T_F_B_rpy_deg", json.dumps(placement_info.get("T_F_B_rpy_deg", [])), "", "", "", "R = Rz(Yaw)*Ry(Pitch)*Rx(Roll)"],
    ]
    for name, mat in (("T_R_B0", T_R_B0), ("T_F_B", T_F_B), ("inv(T_F_B) = T_B_F", T_B_F)):
        for r_i, row_v in enumerate(mat):
            tf_rows.append([f"{name}[row{r_i}]", row_v[0], row_v[1], row_v[2], row_v[3], placement_status])

    smeta = source_meta or {}
    sum_rows: List[List[Any]] = [
        ["placement_status", placement_status],
        ["robot_profile_id", model.spec.profile_id],
        ["solver_algorithm_version", ik_result.get("solver_algorithm_version", SOLVER_ALGORITHM_VERSION)],
        ["solver_causality", ik_result.get("solver_causality", SOLVER_CAUSALITY)],
        ["source_frames", summary["source_frames"]],
        ["valid_b0_frames", summary["valid_b0_frames"]],
        ["IK_OK", summary["IK_OK"]],
        ["IK_UNREACHABLE", summary["IK_UNREACHABLE"]],
        ["IK_SINGULAR", summary["IK_SINGULAR"]],
        ["IK_LIMIT_VIOLATION", summary["IK_LIMIT_VIOLATION"]],
        ["IK_INVALID_INPUT", summary["IK_INVALID_INPUT"]],
        ["INPUT_MISSING", summary["INPUT_MISSING"]],
        ["near_singular_ok", summary["near_singular_ok"]],
        ["branch_jumps", summary["branch_jumps"]],
        ["segments_count", summary["segments_count"]],
        ["segments_continuous_count", summary.get("segments_continuous_count", summary["segments_count"])],
        ["segments_with_jump_count", summary.get("segments_with_jump_count", 0)],
        ["ik_coverage_over_valid_b0_pct", summary["ik_coverage_over_valid_b0_pct"]],
        ["ik_coverage_over_source_pct", summary["ik_coverage_over_source_pct"]],
        ["fk_verify_pass", summary["fk_verify_pass"]],
        ["fk_verify_fail", summary["fk_verify_fail"]],
        ["max_fk_pos_err_mm", summary["max_fk_pos_err_mm"]],
        ["max_fk_rot_err_deg", summary["max_fk_rot_err_deg"]],
        ["max_abs_dq_deg_s", summary.get("max_abs_dq_deg_s", 0.0)],
        ["vel_spike_gt240_deg_s_count", summary.get("vel_spike_gt240_deg_s_count", 0)],
        ["inter_knot_fk_subdiv", summary.get("inter_knot_fk_subdiv", 4)],
        ["inter_knot_max_pos_err_mm", summary.get("inter_knot_max_pos_err_mm", 0.0)],
        ["inter_knot_p95_pos_err_mm", summary.get("inter_knot_p95_pos_err_mm", 0.0)],
        ["inter_knot_max_rot_err_deg", summary.get("inter_knot_max_rot_err_deg", 0.0)],
        ["inter_knot_tip_max_pos_err_mm", summary.get("inter_knot_tip_max_pos_err_mm", 0.0)],
        ["inter_knot_spline_max_pos_err_mm", summary.get("inter_knot_spline_max_pos_err_mm")],
        ["inter_knot_spline_p95_pos_err_mm", summary.get("inter_knot_spline_p95_pos_err_mm")],
        ["inter_knot_spline_max_rot_err_deg", summary.get("inter_knot_spline_max_rot_err_deg")],
        ["inter_knot_spline_tip_max_pos_err_mm", summary.get("inter_knot_spline_tip_max_pos_err_mm")],
        ["planning_export_status", str(smeta.get("planning_export_status", "DIAGNOSTIC_ONLY"))],
        ["visual_measurement_status", "PROVISIONAL_CALIBRATION_UNVERIFIED_PHYSICAL"],
        ["min_limit_margin_deg", summary.get("min_limit_margin_deg")],
        ["visual_b0_ok", summary.get("visual_b0_ok", summary["valid_b0_frames"] > 0)],
        ["ik_all_valid_b0_ok", summary.get("ik_all_valid_b0_ok", False)],
        ["fk_reproduce_all_ok", summary.get("fk_reproduce_all_ok", False)],
        ["motion_continuous_all_ok", summary.get("motion_continuous_all_ok", False)],
        ["vel_acc_collision_status", summary.get("vel_acc_collision_status", "NOT_ASSESSED")],
    ]

    src_sha = _sha256(source_xlsx_path) if Path(source_xlsx_path).is_file() else ""
    meta_rows: List[List[Any]] = [
        ["robot_profile_id", model.spec.profile_id, model.spec.label],
        ["robot_config_hash", model.config_hash, "SHA256-16 of DH + limits"],
        ["solver_algorithm_version", ik_result.get("solver_algorithm_version", SOLVER_ALGORITHM_VERSION), "DP solver & motion metrics version"],
        ["solver_causality", ik_result.get("solver_causality", SOLVER_CAUSALITY), "Bo giai nhin toan doan lien tuc (khong gan nhan nhan qua)"],
        ["kinematics_code_sha256", kinematics_code_fingerprint(), "SHA256-16 of core/robot_kinematics.py"],
        ["export_code_sha256", export_code_fingerprint(), "SHA256-16 of core/robot_export.py"],
        ["dh_convention", model.spec.dh_convention, "Standard DH"],
        ["dh_a_mm", json.dumps(model.a), "mm"],
        ["dh_d_mm", json.dumps(model.d), "mm (d6 = 295.0 mm thuoc mo hinh F = T06)"],
        ["dh_alpha_deg", json.dumps(list(model.spec.alpha_deg)), "deg"],
        ["q_min_deg", json.dumps(list(model.spec.q_min_deg)), "deg"],
        ["q_max_deg", json.dumps(list(model.spec.q_max_deg)), "deg"],
        ["q_home_deg", json.dumps(list(model.spec.q_home_deg)), "deg"],
        ["end_effector_frame_F", model.spec.end_effector_frame_F, "Khong dong nhat tu dong F voi tam marker B hay dau long -88mm"],
        ["b0_origin_definition", "Tam day khoi marker B tai frame goc B0", "Giu co dinh B0 khong doi"],
        ["vel_acc_collision_status", "NOT_ASSESSED", "Chua co gioi han van toc/gia toc khop & mo hinh va cham"],
        ["inter_knot_fk_subdiv", str(summary.get("inter_knot_fk_subdiv", 4)), "subdivisions_per_segment"],
        ["inter_knot_max_pos_err_mm", str(summary.get("inter_knot_max_pos_err_mm", 0.0)), "mm (vs chord/SLERP)"],
        ["inter_knot_spline_max_pos_err_mm", str(summary.get("inter_knot_spline_max_pos_err_mm", "")), "mm (FK giua nut vs spline nguon p(t),R(t))"],
        ["inter_knot_spline_tip_max_pos_err_mm", str(summary.get("inter_knot_spline_tip_max_pos_err_mm", "")), "mm (dau but FK vs spline nguon)"],
        ["planning_export_status", str(smeta.get("planning_export_status", "DIAGNOSTIC_ONLY")), "ALLOWED_ACCEPTED_FOR_PLANNING hoac DIAGNOSTIC_ONLY_BLOCKED_FROM_PLANNING"],
        ["visual_measurement_status", "PROVISIONAL_CALIBRATION_UNVERIFIED_PHYSICAL", "Sai so do thi giac chua duoc hieu chuan vat ly"],
        ["max_abs_dq_deg_s", str(summary.get("max_abs_dq_deg_s", 0.0)), "deg/s"],
        ["euler_convention", "Intrinsic ZYX (= Extrinsic XYZ): R = Rz(Yaw_deg) * Ry(Pitch_deg) * Rx(Roll_deg)", "deg"],
        ["quaternion_convention", "[qx, qy, qz, qw]", "Dung truc tiep cho IK de tranh gimbal lock"],
        ["calibration_status", calibration_status, "PROVISIONAL_CALIBRATION"],
        ["placement_status", placement_status, "SIMULATION_ONLY_ASSUMED_PLACEMENT hoac MEASURED"],
        ["source_trajectory_xlsx", str(Path(source_xlsx_path).resolve()), "Du lieu nguon thuc te duoc dung lam dau vao IK/FK"],
        ["source_trajectory_sha256", src_sha, ""],
        ["source_trajectory_kind", str(smeta.get("source_trajectory_kind", "POSE_TRAJECTORY_XLSX")), "MEASURED_BODY / DERIVED_CURVE / DERIVED_SCALED"],
        ["source_target_point", str(smeta.get("source_target_point", "MARKER_BASE_B0")), "NOMINAL_TIP / MARKER_BASE / CONTACT_ESTIMATE"],
        ["source_provenance_status", str(smeta.get("source_provenance_status", "UNSPECIFIED_XLSX_INPUT")), "MEASURED / DERIVED / ASSUMED"],
        ["source_curve_acceptance_status", str(smeta.get("source_curve_acceptance_status", "N/A")), "ACCEPTED_FOR_PLANNING / REVIEW / NOT_ACCEPTED_FOR_PLANNING"],
        ["source_original_b0_xlsx", str(smeta.get("source_original_b0_xlsx", "")), "File B0/SE3 goc truoc khi dung curve (neu co)"],
        ["source_original_b0_sha256", str(smeta.get("source_original_b0_sha256", "")), ""],
        ["robot_curve_mapping_rule", str(smeta.get("robot_curve_mapping_rule", "DIRECT_B0_TO_FLANGE_VIA_T_R_B0_AND_T_F_B")), "Quy tac chuyen target -> flange F"],
        ["timing_solve_total_ms", ik_result["timings_ms"]["solve_total_ms"], "ms"],
    ]

    seg_motion_rows: List[List[Any]] = [
        [
            int(s["segment_id"]),
            int(s["frame_start"]) if s.get("frame_start") is not None else None,
            int(s["frame_end"]) if s.get("frame_end") is not None else None,
            int(s["sample_count"]),
            s["t_start_s"],
            s["t_end_s"],
            s["duration_s"],
            bool(s["continuous_no_jump"]),
            int(s["jump_count"]),
            int(s["near_singular_count"]),
            s["min_limit_margin_deg"],
            s["max_abs_dq_deg_s"],
            s["max_abs_ddq_deg_s2"],
            str(s["segment_break_reason"]),
            str(s["segment_start_policy"]),
            str(s.get("vel_acc_collision_status", "NOT_ASSESSED")),
        ]
        for s in (ik_result.get("segment_summaries") or [])
    ]

    sheets: List[Tuple[str, Sequence[str], Sequence[Sequence[Any]]]] = [
        ("POSE_MEASURED", POSE_MEASURED_COLS, pm_rows),
        ("POSE_ROBOT_TARGET", POSE_ROBOT_TARGET_COLS, prt_rows),
        ("JOINT_TRAJECTORY", JOINT_TRAJECTORY_COLS, jt_rows),
        ("FK_VERIFICATION", FK_VERIFICATION_COLS, fk_rows),
        ("SEGMENT_MOTION", SEGMENT_MOTION_COLS, seg_motion_rows),
        ("TRANSFORMS", ["key", "col0_or_val", "col1", "col2", "col3", "note"], tf_rows),
        ("SUMMARY", ["metric", "value"], sum_rows),
        ("METADATA", ["key", "value", "note"], meta_rows),
    ]

    out_xlsx = run_dir / "robot_trajectory.xlsx"
    _write_workbook(out_xlsx, sheets, None, 0)

    # Matching CSV & JSONL master timeline
    out_csv = run_dir / "robot_trajectory.csv"
    with out_csv.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FLAT_EXPORT_COLS)
        w.writeheader()
        for d in flat_dicts:
            w.writerow({k: ("" if d.get(k) is None else d.get(k)) for k in FLAT_EXPORT_COLS})

    out_jsonl = run_dir / "robot_trajectory.jsonl"
    with out_jsonl.open("w", encoding="utf-8") as f:
        for d in flat_dicts:
            f.write(json.dumps(d, ensure_ascii=False, allow_nan=False) + "\n")

    # Contiguous segments in tinh_quy_dao legacy format (stored cleanly in workspace run_dir/robot_segments/)
    seg_info: List[Dict[str, Any]] = []
    if write_segments:
        seg_dir = run_dir / "robot_segments"
        seg_dir.mkdir(parents=True, exist_ok=True)
        by_seg: Dict[int, List[Dict[str, Any]]] = {}
        for r in rows:
            sid = int(r["segment_id"])
            if r["ik_status"] == "IK_OK" and sid > 0:
                by_seg.setdefault(sid, []).append(r)
        for sid, srows in sorted(by_seg.items()):
            qd_name = f"seg_{sid:02d}_chuoi_quy_dao.xlsx"
            goc_name = f"seg_{sid:02d}_chuoi_goc.xlsx"
            qd_mat = [
                [r["target_xyz"][0], r["target_xyz"][1], r["target_xyz"][2], r["target_rpy"][0], r["target_rpy"][1], r["target_rpy"][2], r["timestamp_s"]]
                for r in srows
            ]
            goc_mat = [
                [r["q_deg"][0], r["q_deg"][1], r["q_deg"][2], r["q_deg"][3], r["q_deg"][4], r["q_deg"][5], r["timestamp_s"]]
                for r in srows
            ]
            _write_workbook(seg_dir / qd_name, [("chuoi_quy_dao", ["x (mm)", "y (mm)", "z (mm)", "rx (độ)", "ry (độ)", "rz (độ)", "t (s)"], qd_mat)], None, 0)
            _write_workbook(seg_dir / goc_name, [("chuoi_goc", ["q1 (độ)", "q2 (độ)", "q3 (độ)", "q4 (độ)", "q5 (độ)", "q6 (độ)", "t (s)"], goc_mat)], None, 0)
            seg_info.append({
                "segment_id": sid,
                "row_count": len(srows),
                "chuoi_quy_dao_xlsx": qd_name,
                "chuoi_goc_xlsx": goc_name,
                "frame_start": srows[0]["frame_id"],
                "frame_end": srows[-1]["frame_id"],
                "t_start_s": srows[0]["timestamp_s"],
                "t_end_s": srows[-1]["timestamp_s"],
                "frame_map": [
                    {"seg_row_index": i + 1, "frame_id": r["frame_id"], "pts": r["pts"], "time_base": r["time_base"], "timestamp_s": r["timestamp_s"]}
                    for i, r in enumerate(srows)
                ],
            })
        (seg_dir / "segments_manifest.json").write_text(
            json.dumps({
                "placement_status": placement_status,
                "robot_profile_id": model.spec.profile_id,
                "segments": seg_info,
            }, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )

    export_ms = (time.perf_counter() - t0) * 1000.0
    return {
        "robot_xlsx": out_xlsx,
        "robot_csv": out_csv,
        "robot_jsonl": out_jsonl,
        "segments_count": len(seg_info),
        "export_ms": round(export_ms, 3),
    }


def read_robot_trajectory_xlsx(xlsx_path: Path) -> Dict[str, Any]:
    """Read all 7 sheets from robot_trajectory.xlsx into Python dicts cleanly."""
    out: Dict[str, Any] = {}
    with zipfile.ZipFile(str(xlsx_path), "r") as zf:
        shared: List[str] = []
        if "xl/sharedStrings.xml" in zf.namelist():
            ss_root = ET.fromstring(zf.read("xl/sharedStrings.xml"))
            ns_m = f"{{{_NS_MAIN}}}"
            for si in ss_root.findall(f"{ns_m}si"):
                shared.append("".join(t.text or "" for t in si.iter(f"{ns_m}t")))
        wb_xml = ET.fromstring(zf.read("xl/workbook.xml"))
        rels_xml = ET.fromstring(zf.read("xl/_rels/workbook.xml.rels"))
        rid_to_target = {rel.attrib["Id"]: rel.attrib["Target"].lstrip("/") for rel in rels_xml}
        ns_main = f"{{{_NS_MAIN}}}"
        ns_r = f"{{{_NS_REL}}}"

        for sh in wb_xml.findall(f".//{ns_main}sheet"):
            name = sh.attrib["name"]
            rid = sh.attrib[f"{ns_r}id"]
            tgt = rid_to_target[rid]
            if not tgt.startswith("xl/"):
                tgt = f"xl/{tgt}"
            raw = _parse_sheet_rows(zf.read(tgt), shared)
            if not raw:
                out[name] = []
                continue
            hdr = [str(c) for c in raw[0]]
            if name in ("SUMMARY", "METADATA", "TRANSFORMS"):
                out[name] = raw[1:]
            else:
                out[name] = [{hdr[i]: (r[i] if i < len(r) else None) for i in range(len(hdr))} for r in raw[1:]]
    return out


def verify_robot_trajectory_parity(run_dir: Path, model: RobotModel) -> Dict[str, Any]:
    """LỆNH 10 rigorous cross-check across XYZ, 3 Euler, 4 quaternions, 6 joint angles, FK vs Target, and CSV/JSONL parity."""
    run_dir = Path(run_dir).resolve()
    xlsx_p = run_dir / "robot_trajectory.xlsx"
    csv_p = run_dir / "robot_trajectory.csv"
    jsonl_p = run_dir / "robot_trajectory.jsonl"
    if not (xlsx_p.is_file() and csv_p.is_file() and jsonl_p.is_file()):
        return {"ok": False, "error": "Missing robot_trajectory.xlsx / .csv / .jsonl"}

    wb = read_robot_trajectory_xlsx(xlsx_p)
    pm_rows = wb.get("POSE_MEASURED", [])
    prt_rows = wb.get("POSE_ROBOT_TARGET", [])
    jt_rows = wb.get("JOINT_TRAJECTORY", [])
    fk_rows = wb.get("FK_VERIFICATION", [])
    csv_rows = list(csv.DictReader(csv_p.open("r", encoding="utf-8-sig")))
    jsonl_rows = [json.loads(line) for line in jsonl_p.open("r", encoding="utf-8") if line.strip()]

    n = len(pm_rows)
    if not (n == len(prt_rows) == len(jt_rows) == len(fk_rows) == len(csv_rows) == len(jsonl_rows)):
        return {"ok": False, "error": "Row count mismatch across XLSX sheets / CSV / JSONL"}

    value_mismatch = 0
    order_or_dup_error = 0
    missing_blank_violation = 0
    quat_euler_mismatch = 0
    recomputed_fk_fail = 0
    max_fk_pos_diff = 0.0
    max_fk_rot_diff = 0.0
    max_qe_diff_deg = 0.0

    def _opt_int(v: Any) -> Optional[int]:
        if v is None or v == "":
            return None
        return int(v)

    def _opt_str(v: Any) -> str:
        return "" if v is None else str(v)

    seen_seq_ids = set()
    prev_seq_id = -1
    prev_ts: Optional[float] = None
    has_sample_id = bool(pm_rows and pm_rows[0].get("sample_id") is not None)

    for pm_r, prt_r, jt_r, fk_r, c_r, j_r in zip(pm_rows, prt_rows, jt_rows, fk_rows, csv_rows, jsonl_rows):
        fid = _opt_int(pm_r.get("frame_id"))
        seq_id = _opt_int(pm_r.get("sample_id")) if has_sample_id else fid
        if seq_id is None or seq_id in seen_seq_ids or seq_id <= prev_seq_id:
            order_or_dup_error += 1
        if seq_id is not None:
            seen_seq_ids.add(seq_id)
            prev_seq_id = seq_id
        if not (_opt_int(prt_r.get("frame_id")) == _opt_int(jt_r.get("frame_id")) == _opt_int(fk_r.get("frame_id")) == _opt_int(c_r.get("frame_id")) == _opt_int(j_r.get("frame_id")) == fid):
            order_or_dup_error += 1
        pts_pm = _opt_str(pm_r.get("pts"))
        if not (pts_pm == _opt_str(prt_r.get("pts")) == _opt_str(jt_r.get("pts")) == _opt_str(fk_r.get("pts")) == _opt_str(c_r.get("pts")) == _opt_str(j_r.get("pts"))):
            value_mismatch += 1
        if str(pm_r.get("sample_kind", "")) == "INTERPOLATED_NOT_MEASURED":
            if fid is not None or pts_pm != "":
                missing_blank_violation += 1

        ts_x = _finite_float(pm_r["timestamp_s"])
        ts_j = _finite_float(j_r["timestamp_s"])
        ts_c = _finite_float(c_r["timestamp_s"])
        if ts_x is None or ts_j is None or ts_c is None or abs(ts_x - ts_j) > 1e-9 or abs(ts_x - ts_c) > 1e-6:
            value_mismatch += 1
        if prev_ts is not None and ts_x is not None and ts_x < prev_ts - 1e-9:
            order_or_dup_error += 1
        prev_ts = ts_x

        ik_st = str(jt_r["ik_status"])
        # Non-OK rows must NEVER carry fake joint angles, derivatives, or FK values
        if ik_st != "IK_OK":
            for k in (
                "q1_deg", "q2_deg", "q3_deg", "q4_deg", "q5_deg", "q6_deg",
                "dq1_deg_s", "dq2_deg_s", "dq3_deg_s", "dq4_deg_s", "dq5_deg_s", "dq6_deg_s",
                "ddq1_deg_s2", "ddq2_deg_s2", "ddq3_deg_s2", "ddq4_deg_s2", "ddq5_deg_s2", "ddq6_deg_s2",
                "min_limit_margin_deg",
            ):
                if k in jt_r and _finite_float(jt_r[k]) is not None:
                    missing_blank_violation += 1
            if bool(fk_r["fk_valid"]):
                missing_blank_violation += 1
            continue

        # Check ALL Target XYZ, RPY, Quat vs CSV & JSONL + Quat<->Euler agreement
        for k in ("target_X_mm", "target_Y_mm", "target_Z_mm", "target_Roll_deg", "target_Pitch_deg", "target_Yaw_deg", "target_qx", "target_qy", "target_qz", "target_qw"):
            vx, vc, vj = _finite_float(prt_r[k]), _finite_float(c_r[k]), _finite_float(j_r[k])
            if vx is None or vc is None or vj is None or abs(vx - vj) > 1e-7 or abs(vx - vc) > 1e-6:
                value_mismatch += 1

        # Check ALL 6 joint angles + optional derivatives/margins vs CSV & JSONL
        q_vals = []
        for k in ("q1_deg", "q2_deg", "q3_deg", "q4_deg", "q5_deg", "q6_deg"):
            vx, vc, vj = _finite_float(jt_r[k]), _finite_float(c_r[k]), _finite_float(j_r[k])
            if vx is None or vc is None or vj is None or abs(vx - vj) > 1e-7 or abs(vx - vc) > 1e-6:
                value_mismatch += 1
            if vx is not None:
                q_vals.append(vx)
        for k in (
            "min_limit_margin_deg",
            "dq1_deg_s", "dq2_deg_s", "dq3_deg_s", "dq4_deg_s", "dq5_deg_s", "dq6_deg_s",
            "ddq1_deg_s2", "ddq2_deg_s2", "ddq3_deg_s2", "ddq4_deg_s2", "ddq5_deg_s2", "ddq6_deg_s2",
        ):
            if k in jt_r and k in c_r and k in j_r:
                vx, vc, vj = _finite_float(jt_r[k]), _finite_float(c_r[k]), _finite_float(j_r[k])
                if (vx is None) != (vc is None) or (vx is None) != (vj is None):
                    value_mismatch += 1
                elif vx is not None and (abs(vx - vj) > 1e-6 or abs(vx - vc) > 1e-5):
                    value_mismatch += 1

        # Check ALL FK XYZ, RPY, Quat vs CSV & JSONL
        for k in ("fk_X_mm", "fk_Y_mm", "fk_Z_mm", "fk_Roll_deg", "fk_Pitch_deg", "fk_Yaw_deg", "fk_qx", "fk_qy", "fk_qz", "fk_qw"):
            vx, vc, vj = _finite_float(fk_r[k]), _finite_float(c_r[k]), _finite_float(j_r[k])
            if vx is None or vc is None or vj is None or abs(vx - vj) > 1e-7 or abs(vx - vc) > 1e-6:
                value_mismatch += 1

        # Verify Quaternion <-> Euler agreement for Target & FK
        try:
            Rt_q = quat_to_R([float(prt_r[k]) for k in ("target_qx", "target_qy", "target_qz", "target_qw")])
            Rt_e = rpy_deg_to_R(float(prt_r["target_Roll_deg"]), float(prt_r["target_Pitch_deg"]), float(prt_r["target_Yaw_deg"]))
            d_qe = geodesic_angle_deg(Rt_q, Rt_e)
            max_qe_diff_deg = max(max_qe_diff_deg, d_qe)
            if d_qe > 1e-2:
                quat_euler_mismatch += 1

            # Recompute FK directly from exported q1..q6 and compare to BOTH FK sheet AND Target!
            if len(q_vals) == 6:
                T_re = model.fk_all(np.radians(q_vals))[6]
                tgt_p = np.array([float(prt_r[k]) for k in ("target_X_mm", "target_Y_mm", "target_Z_mm")], dtype=np.float64)
                fk_p = np.array([float(fk_r[k]) for k in ("fk_X_mm", "fk_Y_mm", "fk_Z_mm")], dtype=np.float64)
                pe_tgt = float(np.linalg.norm(T_re[:3, 3] - tgt_p))
                pe_fk = float(np.linalg.norm(T_re[:3, 3] - fk_p))
                re_tgt = geodesic_angle_deg(T_re[:3, :3], Rt_q)
                max_fk_pos_diff = max(max_fk_pos_diff, pe_tgt, pe_fk)
                max_fk_rot_diff = max(max_fk_rot_diff, re_tgt)
                if pe_tgt > FK_POS_VERIFY_TOL_MM or pe_fk > FK_POS_VERIFY_TOL_MM or re_tgt > FK_ROT_VERIFY_TOL_DEG:
                    recomputed_fk_fail += 1
        except Exception:
            value_mismatch += 1

    ok = (
        value_mismatch == 0
        and order_or_dup_error == 0
        and missing_blank_violation == 0
        and quat_euler_mismatch == 0
        and recomputed_fk_fail == 0
    )
    return {
        "ok": ok,
        "rows": n,
        "value_mismatch": value_mismatch,
        "order_or_dup_error": order_or_dup_error,
        "missing_blank_violation": missing_blank_violation,
        "quat_euler_mismatch": quat_euler_mismatch,
        "recomputed_fk_fail": recomputed_fk_fail,
        "max_fk_pos_diff_mm": max_fk_pos_diff,
        "max_fk_rot_diff_deg": max_fk_rot_diff,
        "max_quat_euler_diff_deg": max_qe_diff_deg,
        "robot_xlsx": str(xlsx_p),
    }
