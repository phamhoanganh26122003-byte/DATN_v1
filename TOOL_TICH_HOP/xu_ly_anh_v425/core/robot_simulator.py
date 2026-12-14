"""Robot 6DOF Trajectory IK/FK Runner, Cache & Dual-Axis 3D FK Simulator for TOOL_THU_PHAP.

Implements LỆNH 04, LỆNH 08, LỆNH 09 cleanly using persistent 3D Matplotlib artists
(no ax.clear() per frame), config-hash caching, and strict missing/error isolation.
No hardware control. Does not import or write to E:\\datn at runtime.
"""
from __future__ import annotations

import hashlib
import json
import math
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from .robot_export import (
    export_code_fingerprint,
    export_robot_trajectory,
    read_robot_trajectory_xlsx,
    verify_robot_trajectory_parity,
)
from .robot_kinematics import (
    RobotModel,
    SOLVER_ALGORITHM_VERSION,
    SOLVER_CAUSALITY,
    kinematics_code_fingerprint,
    load_default_placement,
    load_robot_specs,
    quat_to_R,
    rpy_deg_to_R,
    se3_from_rpy_xyz,
    solve_trajectory_ik,
    verify_fk_ik_mathematical,
)
from .xlsx_export import _finite_float, read_trajectory_xlsx

TOOL_ROOT = Path(__file__).resolve().parents[1]


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with Path(path).open("rb") as f:
        for blk in iter(lambda: f.read(4 * 1024 * 1024), b""):
            h.update(blk)
    return h.hexdigest()


def compute_robot_cache_key(
    source_xlsx_sha256: str,
    robot_config_hash: str,
    placement_status: str,
    T_R_B0: np.ndarray,
    T_F_B: np.ndarray,
    solver_version: str = SOLVER_ALGORITHM_VERSION,
    kin_sha: Optional[str] = None,
    exp_sha: Optional[str] = None,
) -> str:
    """Compute cache key binding input data, DH/limits, placement, solver version, and solver code hashes."""
    payload = {
        "schema": "robot_ik_v2",
        "solver_algorithm_version": solver_version,
        "kinematics_code_sha256": kin_sha or kinematics_code_fingerprint(),
        "export_code_sha256": exp_sha or export_code_fingerprint(),
        "source_xlsx_sha256": source_xlsx_sha256,
        "robot_config_hash": robot_config_hash,
        "placement_status": placement_status,
        "T_R_B0": np.round(np.asarray(T_R_B0, dtype=np.float64), 8).tolist(),
        "T_F_B": np.round(np.asarray(T_F_B, dtype=np.float64), 8).tolist(),
    }
    return hashlib.sha256(json.dumps(payload, sort_keys=True).encode("utf-8")).hexdigest()[:24]


def is_curve_workbook(xlsx_path: Path) -> bool:
    """Return True if xlsx_path is an exported curve_trajectory.xlsx workbook."""
    import zipfile
    p = Path(xlsx_path)
    if not p.is_file() or p.suffix.lower() != ".xlsx":
        return False
    try:
        with zipfile.ZipFile(str(p), "r") as zf:
            wb_xml = zf.read("xl/workbook.xml").decode("utf-8", errors="ignore")
        return ("CURVE_SAMPLES" in wb_xml) and ("SOURCE_TIMELINE" in wb_xml) and ("METADATA" in wb_xml)
    except Exception:
        return False


def load_curve_workbook_as_robot_input(curve_xlsx_path: Path) -> Tuple[List[Dict[str, Any]], Dict[str, Any]]:
    """Load curve_trajectory.xlsx directly as Robot 6DOF IK/FK input preserving gaps & rejecting unverified contact->flange."""
    from openpyxl import load_workbook
    from .b0_reference import TIP_LOCAL_MM
    from .xlsx_export import _exact_pts_value

    cp = Path(curve_xlsx_path).resolve()
    book = load_workbook(cp, read_only=True, data_only=True)
    try:
        if not {"CURVE_SAMPLES", "SOURCE_TIMELINE", "METADATA"}.issubset(book.sheetnames):
            raise ValueError(f"File {cp.name} không đúng định dạng curve_trajectory.xlsx.")

        def _recs(name: str) -> List[Dict[str, Any]]:
            it = iter(book[name].values)
            hdr = next(it)
            return [dict(zip(hdr, row)) for row in it]

        meta = {str(r["key"]): r["value"] for r in _recs("METADATA")}
        target_point = str(meta.get("target_point", "NOMINAL_TIP"))
        if target_point == "CONTACT_ESTIMATE":
            raise ValueError(
                "BLOCKED_UNVERIFIED_CONTACT_TO_BODY_INVERSE_MODEL: Đường cong target_point='CONTACT_ESTIMATE' "
                "chưa có mô hình nghịch đảo vật lý contact->thân bút/flange được xác nhận; "
                "không gán XYZ tiếp xúc vào vị trí flange và không tự quay về SE3 cũ. "
                "Hãy chọn curve NOMINAL_TIP (-88 mm) hoặc MARKER_BASE (B0)."
            )
        if target_point not in ("NOMINAL_TIP", "MARKER_BASE"):
            raise ValueError(f"Unsupported curve target_point cho robot flange mapping: {target_point}")

        curve_rows = _recs("CURVE_SAMPLES")
        src_timeline = _recs("SOURCE_TIMELINE")
        mid_rows = _recs("SPLINE_MID_REF") if "SPLINE_MID_REF" in book.sheetnames else []
    finally:
        book.close()

    spline_mid_refs_by_pair: Dict[Tuple[int, int], List[Dict[str, Any]]] = {}
    for mr in mid_rows:
        try:
            lsid = int(mr["left_sample_id"])
            rsid = int(mr["right_sample_id"])
            sf = float(mr["s_frac"])
            spline_mid_refs_by_pair.setdefault((lsid, rsid), []).append({
                "s_frac": sf,
                "timestamp_s": float(mr["timestamp_s"]),
                "marker_xyz": (float(mr["Marker_X_mm"]), float(mr["Marker_Y_mm"]), float(mr["Marker_Z_mm"])),
                "tip_xyz": (float(mr["Tip_X_mm"]), float(mr["Tip_Y_mm"]), float(mr["Tip_Z_mm"])),
                "quat": (float(mr["qx"]), float(mr["qy"]), float(mr["qz"]), float(mr["qw"])),
            })
        except (KeyError, TypeError, ValueError):
            continue
    for k_pair in spline_mid_refs_by_pair:
        spline_mid_refs_by_pair[k_pair].sort(key=lambda d: d["s_frac"])

    # Build source coordinate frame lookup & extract missing/gap frames cleanly from SOURCE_TIMELINE
    missing_rows: List[Dict[str, Any]] = []
    for sr in src_timeline:
        avail = bool(sr.get("curve_available"))
        if not avail:
            ts = float(sr["timestamp_s"])
            fid = int(sr["frame_id"])
            pts_val = sr.get("pts")
            missing_rows.append({
                "_sort_ts": ts,
                "_sort_kind": 0,
                "frame_id": fid,
                "pts": None if pts_val is None else str(_exact_pts_value(pts_val)),
                "time_base": str(sr.get("time_base", "")),
                "timestamp_s": ts,
                "delta_t_s": None,
                "pose_status": f"CURVE_GAP_MISSING({sr.get('reason') or 'SOURCE_MISSING'})",
                "accepted_intrinsic": False,
                "coordinate_frame": "CAMERA_FRAME",
                "reference_frame_id": "0",
                "is_curve_sample": False,
                "sample_kind": "CURVE_GAP_MISSING",
                "left_frame_id": fid,
                "right_frame_id": fid,
            })

    valid_rows: List[Dict[str, Any]] = []
    prev_ts: Optional[float] = None
    prev_seg: Optional[int] = None
    for cr in curve_rows:
        ts = float(cr["timestamp_s"])
        seg_id = int(cr["segment_id"])
        fid_raw = cr.get("frame_id")
        fid: Optional[int] = int(fid_raw) if (fid_raw is not None and fid_raw != "") else None
        pts_raw = cr.get("pts")
        if cr.get("sample_kind") == "INTERPOLATED_NOT_MEASURED":
            if fid is not None or (pts_raw is not None and str(pts_raw).strip() != ""):
                raise ValueError("curve_trajectory.xlsx vi phạm: mẫu INTERPOLATED_NOT_MEASURED mang frame_id/PTS giả.")
            pts_str = None
        else:
            pts_str = None if pts_raw is None else str(_exact_pts_value(pts_raw))

        mx, my, mz = float(cr["Marker_X_mm"]), float(cr["Marker_Y_mm"]), float(cr["Marker_Z_mm"])
        tx, ty, tz = float(cr["Tip_X_mm"]), float(cr["Tip_Y_mm"]), float(cr["Tip_Z_mm"])
        qx, qy, qz, qw = float(cr["qx"]), float(cr["qy"]), float(cr["qz"]), float(cr["qw"])
        rl, pt, yw = float(cr["Roll_deg"]), float(cr["Pitch_deg"]), float(cr["Yaw_deg"])

        R_b0 = quat_to_R([qx, qy, qz, qw])
        m_vec = np.array([mx, my, mz], dtype=np.float64)
        t_vec = np.array([tx, ty, tz], dtype=np.float64)
        if not np.allclose(m_vec + R_b0 @ TIP_LOCAL_MM, t_vec, atol=1e-4):
            raise ValueError(f"curve_trajectory.xlsx sai lệch quan hệ cứng Marker->Tip tại sample_id={cr.get('sample_id')}.")
        if "Target_X_mm" in cr and cr["Target_X_mm"] is not None:
            tg_vec = np.array([float(cr["Target_X_mm"]), float(cr["Target_Y_mm"]), float(cr["Target_Z_mm"])], dtype=np.float64)
            ref_vec = m_vec if target_point == "MARKER_BASE" else t_vec
            if not np.allclose(tg_vec, ref_vec, atol=1e-4):
                raise ValueError(f"Target_XYZ không khớp định nghĩa target_point={target_point} tại sample_id={cr.get('sample_id')}.")

        dt_s = (ts - prev_ts) if (prev_ts is not None and prev_seg == seg_id and ts > prev_ts) else None
        prev_ts = ts
        prev_seg = seg_id

        valid_rows.append({
            "_sort_ts": ts,
            "_sort_kind": 1,
            "frame_id": fid,
            "left_frame_id": int(cr["left_frame_id"]),
            "right_frame_id": int(cr["right_frame_id"]),
            "pts": pts_str,
            "time_base": str(cr["time_base"]),
            "timestamp_s": ts,
            "delta_t_s": dt_s,
            "pose_status": f"DERIVED_CURVE_{cr.get('sample_kind', 'SAMPLE')}",
            "accepted_intrinsic": True,
            "coordinate_frame": f"B0_DERIVED_CURVE_SEG_{seg_id}",
            "reference_frame_id": "0",
            "is_curve_sample": True,
            "curve_sample_id": int(cr["sample_id"]) if cr.get("sample_id") is not None else None,
            "source_segment_id": seg_id,
            "sample_kind": str(cr.get("sample_kind", "")),
            "X_mm": mx, "Y_mm": my, "Z_mm": mz,
            "Roll_deg": rl, "Pitch_deg": pt, "Yaw_deg": yw,
            "qx": qx, "qy": qy, "qz": qz, "qw": qw,
        })

    # Combine curve segments + preserved missing/gap source frames in strict monotonic chronological order
    combined = sorted(valid_rows + missing_rows, key=lambda r: (r["_sort_ts"], r["_sort_kind"]))
    for seq_i, item in enumerate(combined, start=1):
        item.pop("_sort_ts", None)
        item.pop("_sort_kind", None)
        item["sample_id"] = seq_i

    source_meta = {
        "source_trajectory_kind": str(meta.get("trajectory_kind", "DERIVED_CURVE")),
        "source_target_point": target_point,
        "source_provenance_status": f"DERIVED_FROM_CURVE({meta.get('trajectory_kind', '')})",
        "source_curve_acceptance_status": str(meta.get("acceptance_status", "REVIEW")),
        "source_original_b0_xlsx": str(meta.get("source", "")),
        "source_original_b0_sha256": str(meta.get("source_sha256", "")),
        "spline_mid_refs_by_pair": spline_mid_refs_by_pair,
        "robot_curve_mapping_rule": (
            f"{target_point} -> Marker_B0_mm (rigid {'' if target_point=='MARKER_BASE' else '-88mm'}) "
            f"& SO(3) quat -> Flange F via T_R_B0 @ T_B0_B @ inv(T_F_B)"
        ),
    }
    return combined, source_meta


def run_or_load_robot_pipeline(
    run_dir: Path,
    source_xlsx_path: Path,
    model: RobotModel,
    T_R_B0: np.ndarray,
    T_F_B: np.ndarray,
    placement_info: Dict[str, Any],
    placement_status: str = "SIMULATION_ONLY_ASSUMED_PLACEMENT",
    calibration_status: str = "PROVISIONAL_CALIBRATION",
    force_recompute: bool = False,
    require_accepted_for_planning: bool = False,
) -> Dict[str, Any]:
    """Solve time-series IK/FK and export derived output into a NEW robot_runs/ subfolder without overwriting baselines."""
    t_all0 = time.perf_counter()
    run_dir = Path(run_dir).resolve()
    source_xlsx_path = Path(source_xlsx_path).resolve()
    src_sha = _sha256_file(source_xlsx_path)
    kin_sha = kinematics_code_fingerprint()
    exp_sha = export_code_fingerprint()
    cache_key = compute_robot_cache_key(
        src_sha, model.config_hash, placement_status, T_R_B0, T_F_B,
        solver_version=SOLVER_ALGORITHM_VERSION, kin_sha=kin_sha, exp_sha=exp_sha,
    )

    runs_root = run_dir / "robot_runs"
    runs_root.mkdir(parents=True, exist_ok=True)
    cache_idx_p = runs_root / "robot_cache_index.json"
    cache_index: Dict[str, Any] = {}
    if cache_idx_p.is_file():
        try:
            cache_index = json.loads(cache_idx_p.read_text("utf-8"))
        except Exception:
            cache_index = {}

    if (not force_recompute) and cache_key in cache_index:
        try:
            entry = cache_index[cache_key]
            cached_dir = (runs_root / entry["rel_dir"]).resolve()
            cm_p = cached_dir / "robot_cache_manifest.json"
            rx_p = cached_dir / "robot_trajectory.xlsx"
            if cm_p.is_file() and rx_p.is_file():
                cm = json.loads(cm_p.read_text("utf-8"))
                if cm.get("cache_key") == cache_key:
                    par = verify_robot_trajectory_parity(cached_dir, model)
                    if par.get("ok"):
                        load_ms = (time.perf_counter() - t_all0) * 1000.0
                        return {
                            "cache_hit": True,
                            "cache_key": cache_key,
                            "robot_dir": cached_dir,
                            "robot_xlsx": rx_p,
                            "parity": par,
                            "timings_ms": {
                                **cm.get("timings_ms", {}),
                                "cache_load_and_verify_ms": round(load_ms, 3),
                            },
                            "summary": cm.get("summary", {}),
                        }
        except Exception:
            pass

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    derived_dir = runs_root / f"robot_{stamp}_{cache_key[:8]}"
    suffix = 1
    while derived_dir.exists():
        derived_dir = runs_root / f"robot_{stamp}_{cache_key[:8]}_{suffix}"
        suffix += 1
    derived_dir.mkdir(parents=True, exist_ok=True)

    t_r0 = time.perf_counter()
    spline_mid_refs_by_pair: Optional[Dict[Tuple[int, int], List[Dict[str, Any]]]] = None
    if is_curve_workbook(source_xlsx_path):
        b0_input_rows, source_meta = load_curve_workbook_as_robot_input(source_xlsx_path)
        spline_mid_refs_by_pair = source_meta.pop("spline_mid_refs_by_pair", None)
        acc_st = str(source_meta.get("source_curve_acceptance_status", "REVIEW"))
        planning_allowed = acc_st == "ACCEPTED_FOR_PLANNING"
        if require_accepted_for_planning and not planning_allowed:
            raise ValueError(
                f"BLOCKED_NON_ACCEPTED_SOURCE_FOR_PLANNING: Đường cong nguồn có acceptance_status='{acc_st}'; "
                "chỉ cho phép xem mô phỏng diagnostic, CHẶN xuất kế hoạch robot."
            )
        source_meta["planning_export_status"] = (
            "ALLOWED_ACCEPTED_FOR_PLANNING" if planning_allowed else f"DIAGNOSTIC_ONLY_BLOCKED_FROM_PLANNING({acc_st})"
        )
    else:
        wb_b0 = read_trajectory_xlsx(source_xlsx_path)
        b0_input_rows = wb_b0["accepted"]
        meta_b0 = wb_b0.get("metadata") or {}
        sum_b0 = wb_b0.get("summary") or {}
        stage = str(meta_b0.get("optimization_stage", "b1")).upper()
        tk = str(meta_b0.get("trajectory_kind") or ("MEASURED_BODY_B1" if stage == "B1" else stage))
        n_acc_src = int(sum_b0.get("accepted_intrinsic_frames", len([r for r in b0_input_rows if r.get("X_mm") is not None])) or 0)
        if require_accepted_for_planning and n_acc_src == 0:
            raise ValueError("BLOCKED_NON_ACCEPTED_SOURCE_FOR_PLANNING: Nguồn B0 không có frame nào được chấp nhận.")
        source_meta = {
            "source_trajectory_kind": tk,
            "source_target_point": "MARKER_BASE_B0",
            "source_provenance_status": "MEASURED_B1" if stage == "B1" else f"DERIVED_{stage}",
            "source_curve_acceptance_status": "ACCEPTED_RAW_FRAMES_ONLY" if n_acc_src > 0 else "REJECTED",
            "planning_export_status": (
                "DIAGNOSTIC_RAW_POSE_ONLY(REQUIRES_CURVE_ACCEPTED_FOR_PLANNING)"
                if not require_accepted_for_planning
                else "BLOCKED_RAW_POSE_WITHOUT_CURVE_PLANNING"
            ),
            "source_original_b0_xlsx": str(meta_b0.get("source", "")),
            "source_original_b0_sha256": str(meta_b0.get("source_sha256", "")),
            "robot_curve_mapping_rule": "DIRECT_B0_POSE_TO_FLANGE_VIA_T_R_B0_AND_INV_T_F_B",
        }
        if require_accepted_for_planning:
            raise ValueError(
                "BLOCKED_NON_ACCEPTED_SOURCE_FOR_PLANNING: Điểm rời rạc B0 chưa qua đường cong ACCEPTED_FOR_PLANNING; "
                "chỉ cho phép xem diagnostic."
            )
    read_ms = (time.perf_counter() - t_r0) * 1000.0

    ik_res = solve_trajectory_ik(
        b0_input_rows,
        T_R_B0,
        T_F_B,
        model,
        placement_status=placement_status,
        spline_mid_refs_by_pair=spline_mid_refs_by_pair,
    )
    exp_res = export_robot_trajectory(
        derived_dir,
        ik_res,
        model,
        source_xlsx_path,
        placement_info,
        calibration_status=calibration_status,
        write_segments=True,
        source_meta=source_meta,
    )
    t_v0 = time.perf_counter()
    par = verify_robot_trajectory_parity(derived_dir, model)
    verify_ms = (time.perf_counter() - t_v0) * 1000.0
    total_ms = (time.perf_counter() - t_all0) * 1000.0

    timings = {
        "read_b0_xlsx_ms": round(read_ms, 3),
        **ik_res["timings_ms"],
        "export_robot_ms": exp_res["export_ms"],
        "verify_parity_ms": round(verify_ms, 3),
        "pipeline_total_ms": round(total_ms, 3),
    }
    cache_doc = {
        "cache_key": cache_key,
        "solver_algorithm_version": SOLVER_ALGORITHM_VERSION,
        "solver_causality": SOLVER_CAUSALITY,
        "kinematics_code_sha256": kin_sha,
        "export_code_sha256": exp_sha,
        "source_xlsx_sha256": src_sha,
        "robot_profile_id": model.spec.profile_id,
        "robot_config_hash": model.config_hash,
        "calibration_status": calibration_status,
        "placement_status": placement_status,
        "source_meta": source_meta,
        "derived_dir": str(derived_dir),
        "summary": ik_res["summary"],
        "timings_ms": timings,
    }
    (derived_dir / "robot_cache_manifest.json").write_text(json.dumps(cache_doc, ensure_ascii=False, indent=2), encoding="utf-8")
    cache_index[cache_key] = {"rel_dir": derived_dir.name, "created_at": stamp, "cache_key": cache_key}
    cache_idx_p.write_text(json.dumps(cache_index, ensure_ascii=False, indent=2), encoding="utf-8")

    return {
        "cache_hit": False,
        "cache_key": cache_key,
        "robot_dir": derived_dir,
        "robot_xlsx": exp_res["robot_xlsx"],
        "parity": par,
        "timings_ms": timings,
        "summary": ik_res["summary"],
    }


class RobotTrajectoryDataset:
    """In-memory indexed dataset loaded directly from an exported robot_trajectory.xlsx (no re-read in playback)."""

    def __init__(self, xlsx_path: Path, model_specs: Dict[str, Any], default_profile_id: str) -> None:
        self.path = Path(xlsx_path).resolve()
        t0 = time.perf_counter()
        wb = read_robot_trajectory_xlsx(self.path)
        self.load_ms = (time.perf_counter() - t0) * 1000.0

        meta_map = {str(r[0]): r[1] for r in wb.get("METADATA", []) if r and r[0] is not None}
        sum_map = {str(r[0]): r[1] for r in wb.get("SUMMARY", []) if r and r[0] is not None}
        tf_map = {str(r[0]): r[1:] for r in wb.get("TRANSFORMS", []) if r and r[0] is not None}

        pid = str(meta_map.get("robot_profile_id") or default_profile_id)
        if pid not in model_specs:
            pid = default_profile_id
        self.model = RobotModel(model_specs[pid])
        self.profile_id = pid
        self.placement_status = str(meta_map.get("placement_status") or sum_map.get("placement_status") or "SIMULATION_ONLY_ASSUMED_PLACEMENT")
        self.calibration_status = str(meta_map.get("calibration_status") or "PROVISIONAL_CALIBRATION")
        self.meta_map = meta_map
        self.summary_map = sum_map
        self.tf_map = tf_map

        pm_rows = wb.get("POSE_MEASURED", [])
        prt_rows = wb.get("POSE_ROBOT_TARGET", [])
        jt_rows = wb.get("JOINT_TRAJECTORY", [])
        fk_rows = wb.get("FK_VERIFICATION", [])
        n = len(jt_rows)
        if not (n == len(pm_rows) == len(prt_rows) == len(fk_rows)) or n == 0:
            raise ValueError(f"Invalid or empty robot_trajectory.xlsx: {self.path}")

        self.rows: List[Dict[str, Any]] = []
        self.target_pts_valid: List[np.ndarray] = []
        self.fk_pts_valid: List[np.ndarray] = []
        self.gap_indices: List[int] = []

        # Collect path arrays inserting NaN breaks at invalid/missing frames (never interpolate across gaps!)
        tgt_x, tgt_y, tgt_z = [], [], []
        fk_x, fk_y, fk_z = [], [], []

        for idx in range(n):
            pm_r, prt_r, jt_r, fk_r = pm_rows[idx], prt_rows[idx], jt_rows[idx], fk_rows[idx]
            ik_st = str(jt_r.get("ik_status", "INPUT_MISSING"))
            ts = _finite_float(jt_r.get("timestamp_s"))
            t_valid = bool(prt_r.get("target_valid")) and _finite_float(prt_r.get("target_X_mm")) is not None
            fk_valid = (ik_st == "IK_OK") and bool(fk_r.get("fk_valid")) and _finite_float(jt_r.get("q1_deg")) is not None

            if t_valid:
                tx, ty, tz = float(prt_r["target_X_mm"]), float(prt_r["target_Y_mm"]), float(prt_r["target_Z_mm"])
                R_tgt = quat_to_R([float(prt_r[k]) for k in ("target_qx", "target_qy", "target_qz", "target_qw")])
                tgt_rpy = [float(prt_r[k]) for k in ("target_Roll_deg", "target_Pitch_deg", "target_Yaw_deg")]
                tgt_x.append(tx); tgt_y.append(ty); tgt_z.append(tz)
                t_xyz = np.array([tx, ty, tz], dtype=np.float64)
            else:
                R_tgt = None
                tgt_rpy = None
                t_xyz = None
                tgt_x.append(math.nan); tgt_y.append(math.nan); tgt_z.append(math.nan)

            if fk_valid:
                q_deg = [float(jt_r[f"q{j}_deg"]) for j in range(1, 7)]
                q_rad = np.radians(q_deg)
                # Precompute exact FK link polyline + 3 grouped joint-frame NaN-separated polylines (3 artists vs 18!)
                pts_links, F_frames = self.model.link_points_for_draw(q_rad)
                p6 = F_frames[6, :3, 3]
                R6 = F_frames[6, :3, :3]
                fk_x.append(float(p6[0])); fk_y.append(float(p6[1])); fk_z.append(float(p6[2]))
                pos_err = _finite_float(fk_r.get("fk_pos_err_mm"))
                rot_err = _finite_float(fk_r.get("fk_rot_err_deg"))
                fk_rpy = [float(fk_r[k]) for k in ("fk_Roll_deg", "fk_Pitch_deg", "fk_Yaw_deg")]
                dq_deg_s = [_finite_float(jt_r.get(f"dq{j}_deg_s")) for j in range(1, 7)]
                ddq_deg_s2 = [_finite_float(jt_r.get(f"ddq{j}_deg_s2")) for j in range(1, 7)]
                min_marg = _finite_float(jt_r.get("min_limit_margin_deg"))

                # Prebuild (3 axes -> 3 x (17, 3) NaN-separated segments for joints 1..6) so set_index only does set_data_3d!
                axis_segs = []
                for ax_j in range(3):
                    pts_ax = []
                    for i_j in range(1, 7):
                        orig = F_frames[i_j, :3, 3]
                        dai = 70.0 if i_j == 6 else 48.0
                        end_p = orig + F_frames[i_j, :3, ax_j] * dai
                        pts_ax.append(orig)
                        pts_ax.append(end_p)
                        pts_ax.append(np.array([math.nan, math.nan, math.nan], dtype=np.float64))
                    axis_segs.append(np.vstack(pts_ax[:-1]).T)

                tgt_triad_segs = None
                if t_valid and R_tgt is not None and t_xyz is not None:
                    tgt_triad_segs = []
                    for ax_j in range(3):
                        end_t = t_xyz + R_tgt[:, ax_j] * 22.0
                        tgt_triad_segs.append(([float(t_xyz[0]), float(end_t[0])], [float(t_xyz[1]), float(end_t[1])], [float(t_xyz[2]), float(end_t[2])]))

                fk_triad_segs = []
                for ax_j in range(3):
                    end_f = p6 + R6[:, ax_j] * 26.0
                    fk_triad_segs.append(([float(p6[0]), float(end_f[0])], [float(p6[1]), float(end_f[1])], [float(p6[2]), float(end_f[2])]))
            else:
                q_deg = None
                q_rad = None
                pts_links = None
                F_frames = None
                p6 = None
                R6 = None
                pos_err = None
                rot_err = None
                fk_rpy = None
                dq_deg_s = [None] * 6
                ddq_deg_s2 = [None] * 6
                min_marg = None
                axis_segs = None
                tgt_triad_segs = None
                fk_triad_segs = None
                if t_valid and R_tgt is not None and t_xyz is not None:
                    tgt_triad_segs = []
                    for ax_j in range(3):
                        end_t = t_xyz + R_tgt[:, ax_j] * 22.0
                        tgt_triad_segs.append(([float(t_xyz[0]), float(end_t[0])], [float(t_xyz[1]), float(end_t[1])], [float(t_xyz[2]), float(end_t[2])]))
                fk_x.append(math.nan); fk_y.append(math.nan); fk_z.append(math.nan)
                self.gap_indices.append(idx)

            fid_raw = jt_r.get("frame_id")
            fid_val = int(fid_raw) if (fid_raw is not None and fid_raw != "") else None
            sid_raw = pm_r.get("sample_id")
            sid_val = int(sid_raw) if (sid_raw is not None and sid_raw != "") else (idx + 1)
            lfid_raw = pm_r.get("left_frame_id")
            rfid_raw = pm_r.get("right_frame_id")
            self.rows.append({
                "idx": idx,
                "sample_id": sid_val,
                "sample_kind": str(pm_r.get("sample_kind") or ""),
                "frame_id": fid_val,
                "left_frame_id": int(lfid_raw) if (lfid_raw is not None and lfid_raw != "") else fid_val,
                "right_frame_id": int(rfid_raw) if (rfid_raw is not None and rfid_raw != "") else fid_val,
                "pts": "" if jt_r.get("pts") is None else str(jt_r.get("pts")),
                "time_base": str(jt_r.get("time_base", "")),
                "timestamp_s": ts if ts is not None else math.nan,
                "b0_status": str(pm_r.get("b0_pose_status", "")),
                "b0_accepted": bool(pm_r.get("b0_accepted")),
                "ik_status": ik_st,
                "ik_branch": str(jt_r.get("ik_branch", "")),
                "near_singular": bool(jt_r.get("near_singular")),
                "branch_jump": bool(jt_r.get("branch_jump")),
                "prior_reset": bool(jt_r.get("prior_reset_after_gap")),
                "segment_id": int(jt_r.get("segment_id") or 0),
                "segment_continuous_ok": bool(jt_r.get("segment_continuous_ok", ik_st == "IK_OK" and not bool(jt_r.get("branch_jump")))),
                "segment_break_reason": str(jt_r.get("segment_break_reason") or ""),
                "segment_start_policy": str(jt_r.get("segment_start_policy") or ""),
                "ik_reason": str(jt_r.get("ik_reason") or ""),
                "target_valid": t_valid,
                "target_xyz": t_xyz,
                "target_R": R_tgt,
                "target_rpy": tgt_rpy,
                "tgt_triad_segs": tgt_triad_segs,
                "fk_valid": fk_valid,
                "q_deg": q_deg,
                "q_rad": q_rad,
                "dq_deg_s": dq_deg_s,
                "ddq_deg_s2": ddq_deg_s2,
                "min_limit_margin_deg": min_marg,
                "vel_acc_collision_status": str(jt_r.get("vel_acc_collision_status") or "NOT_ASSESSED"),
                "pts_links": pts_links,
                "axis_segs": axis_segs,
                "fk_triad_segs": fk_triad_segs,
                "F_frames": F_frames,
                "fk_xyz": p6,
                "fk_R": R6,
                "fk_rpy": fk_rpy,
                "fk_pos_err_mm": pos_err,
                "fk_rot_err_deg": rot_err,
            })

        self.ts_arr = np.asarray([r["timestamp_s"] for r in self.rows], dtype=np.float64)
        self.tgt_path = (np.asarray(tgt_x), np.asarray(tgt_y), np.asarray(tgt_z))
        self.fk_path = (np.asarray(fk_x), np.asarray(fk_y), np.asarray(fk_z))
        self.bounds_robot, self.bounds_ee = self._compute_bounds()

    def _compute_bounds(self) -> Tuple[Tuple[Tuple[float, float], ...], Tuple[Tuple[float, float], ...]]:
        pts = [np.zeros((1, 3), dtype=np.float64)]
        ee_pts = []
        for r in self.rows:
            if r["pts_links"] is not None:
                pts.append(r["pts_links"])
            if r["target_xyz"] is not None:
                pts.append(r["target_xyz"].reshape(1, 3))
                ee_pts.append(r["target_xyz"].reshape(1, 3))
            if r["fk_xyz"] is not None:
                ee_pts.append(r["fk_xyz"].reshape(1, 3))
        all_p = np.vstack(pts)
        lo, hi = all_p.min(0) - 50.0, all_p.max(0) + 50.0
        lo[2] = min(float(lo[2]), -20.0)
        c = (lo + hi) * 0.5
        rad = max(float((hi - lo).max() * 0.5), 100.0)
        b_robot = ((float(c[0] - rad), float(c[0] + rad)), (float(c[1] - rad), float(c[1] + rad)), (float(c[2] - rad), float(c[2] + rad)))

        if ee_pts:
            eep = np.vstack(ee_pts)
            elo, ehi = eep.min(0) - 25.0, eep.max(0) + 25.0
        else:
            elo, ehi = np.array([300.0, -100.0, 0.0]), np.array([500.0, 100.0, 200.0])
        ec = (elo + ehi) * 0.5
        erad = max(float((ehi - elo).max() * 0.5), 40.0)
        b_ee = ((float(ec[0] - erad), float(ec[0] + erad)), (float(ec[1] - erad), float(ec[1] + erad)), (float(ec[2] - erad), float(ec[2] + erad)))
        return b_robot, b_ee


class RobotTrajectoryPanel:
    """Self-contained Tkinter panel for Robot DH Config, Placements (T_R_B0/T_F_B), IK/FK Solver & 3D FK Playback."""

    def __init__(
        self,
        parent: Any,
        source_xlsx_path: Optional[Path] = None,
        run_dir: Optional[Path] = None,
        calibration_status: str = "PROVISIONAL_CALIBRATION",
        config_dir: Optional[Path] = None,
    ) -> None:
        import tkinter as tk
        from tkinter import filedialog, messagebox, ttk
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        from matplotlib.figure import Figure

        self.tk, self.ttk = tk, ttk
        self.filedialog, self.messagebox = filedialog, messagebox
        self.parent = parent
        self.cfg_dir = Path(config_dir) if config_dir else (TOOL_ROOT / "configs")
        self.default_profile_id, self.specs = load_robot_specs(self.cfg_dir / "robot_specs.json")
        self.default_placement = load_default_placement(self.cfg_dir / "placement_assumed_default.json")

        self.source_xlsx_path = Path(source_xlsx_path).resolve() if source_xlsx_path else None
        self.run_dir = Path(run_dir).resolve() if run_dir else (self.source_xlsx_path.parent if self.source_xlsx_path else None)
        self.calibration_status = calibration_status

        self.dataset: Optional[RobotTrajectoryDataset] = None
        self.last_run_info: Optional[Dict[str, Any]] = None
        self.cur_idx = 0
        self.playing = False
        self.show_joint_frames = True
        self._after_id = None
        self._setting_slider = False
        self._render_times_ms: List[float] = []
        self._geom_times_ms: List[float] = []
        self._draw_times_ms: List[float] = []
        self._event_times_ms: List[float] = []
        self._last_draw_start_pc: Optional[float] = None
        self._skipped_draws: int = 0
        self._drawn_frames: int = 0
        self._bg_cache: Any = None
        self._rotating_view: bool = False
        self._dyn_ax1: List[Any] = []
        self._dyn_ax2: List[Any] = []

        # Config UI variables
        self.profile_var = tk.StringVar(value=self.default_profile_id)
        self.placement_status_var = tk.StringVar(value=str(self.default_placement.get("placement_status", "SIMULATION_ONLY_ASSUMED_PLACEMENT")))
        presets = list((self.default_placement.get("presets") or {}).keys())
        self.preset_var = tk.StringVar(value=presets[0] if presets else "")

        t_r_b0 = self.default_placement["T_R_B0"]
        t_f_b = self.default_placement["T_F_B"]
        self.rb0_vars = [tk.StringVar(value=str(v)) for v in (*t_r_b0["xyz_mm"], *t_r_b0["rpy_deg"])]
        self.fb_vars = [tk.StringVar(value=str(v)) for v in (*t_f_b["xyz_mm"], *t_f_b["rpy_deg"])]

        self.banner_var = tk.StringVar()
        self.source_banner_var = tk.StringVar()
        self.attainment_var = tk.StringVar(value="Mức đạt: [1] B0: -- | [2] IK: -- | [3] FK: -- | [4] Liên tục: -- | [5] V/A/Va chạm: NOT_ASSESSED | [6] Placement: --")
        self.telemetry_var = tk.StringVar(value="Bấm 'Tính IK/FK & Xuất file' hoặc 'Chọn curve_trajectory.xlsx…' / 'Mở file robot_trajectory.xlsx…' để mô phỏng Robot 6DOF.")
        self.diag_text_var = tk.StringVar(value="Chưa chạy IK/FK.")
        self.speed_var = tk.StringVar(value="1x")

        # Workspace sizing & X/Y/Z scale controls
        self.scale_x_var = tk.StringVar(value="1.0")
        self.scale_y_var = tk.StringVar(value="1.0")
        self.scale_z_var = tk.StringVar(value="1.0")
        self.z_offset_var = tk.StringVar(value="0.0")
        self.target_w_var = tk.StringVar(value="")
        self.target_h_var = tk.StringVar(value="")
        self.scale_target_var = tk.StringVar(value="NOMINAL_TIP")
        self.workspace_info_var = tk.StringVar(value="Bấm 'Đo kích thước & Vùng làm việc' để kiểm tra tầm với DH và scale X/Y/Z (mô phỏng DẪN XUẤT).")
        self._last_scale_report: Optional[Dict[str, Any]] = None

        # Main sub-tabs: Simulation vs Config & Diagnostics (keeps main 3D clean per LỆNH 04)
        self.banner_lbl = tk.Label(parent, textvariable=self.banner_var, font=("Segoe UI", 9, "bold"), anchor="w", padx=10, pady=4)
        self.banner_lbl.pack(fill="x")
        self.source_lbl = tk.Label(parent, textvariable=self.source_banner_var, font=("Consolas", 8, "bold"), bg="#eef2ff", fg="#312e81", anchor="w", padx=10, pady=2)
        self.source_lbl.pack(fill="x")
        self.attain_lbl = tk.Label(parent, textvariable=self.attainment_var, font=("Consolas", 8, "bold"), bg="#eff6ff", fg="#1e3a8a", anchor="w", padx=10, pady=3)
        self.attain_lbl.pack(fill="x")

        self.nb = ttk.Notebook(parent)
        self.nb.pack(fill="both", expand=True, padx=6, pady=4)
        self.sim_tab = ttk.Frame(self.nb)
        self.cfg_tab = ttk.Frame(self.nb, padding=10)
        self.nb.add(self.sim_tab, text="Mô phỏng Robot 6DOF (FK từ q)")
        self.nb.add(self.cfg_tab, text="Cấu hình Robot, T_R_B0 / T_F_B & Chẩn đoán")

        self._build_sim_tab(Figure, FigureCanvasTkAgg)
        self._build_cfg_tab()
        self._update_banner()

    def _update_banner(self) -> None:
        pst = self.dataset.placement_status if self.dataset else self.placement_status_var.get()
        pid = self.dataset.profile_id if self.dataset else self.profile_var.get()
        cal = self.dataset.calibration_status if self.dataset else self.calibration_status
        is_meas = (pst == "MEASURED")
        bg = "#dcfce7" if is_meas else "#fef3c7"
        fg = "#14532d" if is_meas else "#92400e"
        self.banner_lbl.config(bg=bg, fg=fg)
        self.banner_var.set(
            f"Trạng thái đặt: {pst} | Calibration: {cal} | DH Profile: {pid} "
            f"| Offline Full-Segment DP | Không điều khiển phần cứng thật"
        )
        if self.dataset is not None:
            mm = self.dataset.meta_map
            src_p = str(mm.get("source_trajectory_xlsx") or "(không rõ nguồn)")
            src_sha = str(mm.get("source_trajectory_sha256") or "")[:12]
            src_tp = str(mm.get("source_target_point") or "MARKER_BASE_B0")
            src_kind = str(mm.get("source_trajectory_kind") or "POSE_TRAJECTORY_XLSX")
            self.source_banner_var.set(
                f"Nguồn Robot đang chạy: {Path(src_p).name} (SHA={src_sha}...) | target={src_tp} | kind={src_kind}"
            )
        elif self.source_xlsx_path is not None and self.source_xlsx_path.is_file():
            sha_p = _sha256_file(self.source_xlsx_path)[:12]
            kind_p = "CURVE_XLSX" if is_curve_workbook(self.source_xlsx_path) else "B0_OR_SE3_XLSX"
            self.source_banner_var.set(
                f"Nguồn Robot đã chọn (chưa chạy IK): {self.source_xlsx_path.name} (SHA={sha_p}...) | {kind_p}"
            )
        else:
            self.source_banner_var.set("Nguồn Robot: (chưa chọn file đầu vào)")

    def _build_sim_tab(self, Figure: Any, FigureCanvasTkAgg: Any) -> None:
        ttk = self.ttk
        top_bar = ttk.Frame(self.sim_tab, padding=6)
        top_bar.pack(fill="x")
        self.compute_btn = ttk.Button(top_bar, text="Tính IK/FK & Xuất file", command=lambda: self.compute_and_load(force=False))
        self.compute_btn.pack(side="left", padx=(0, 4))
        ttk.Button(top_bar, text="Chọn curve_trajectory.xlsx…", command=self.ask_open_curve_source).pack(side="left", padx=(0, 4))
        ttk.Button(top_bar, text="Mở file robot_trajectory.xlsx…", command=self.ask_open_robot_xlsx).pack(side="left", padx=(0, 8))

        self.play_btn = ttk.Button(top_bar, text="Phát", command=self.toggle_play, state="disabled")
        self.play_btn.pack(side="left", padx=2)
        ttk.Button(top_bar, text="Về đầu", command=self.reset).pack(side="left", padx=2)
        ttk.Button(top_bar, text="Frame trước", command=lambda: self.step(-1)).pack(side="left", padx=2)
        ttk.Button(top_bar, text="Frame sau", command=lambda: self.step(1)).pack(side="left", padx=2)
        ttk.Button(top_bar, text="Điểm mất/lỗi >>", command=self.jump_next_gap).pack(side="left", padx=4)
        self.he_btn = ttk.Button(top_bar, text="Ẩn hệ trục khớp", command=self.toggle_joint_frames)
        self.he_btn.pack(side="left", padx=4)
        ttk.Button(top_bar, text="Reset góc nhìn", command=self.reset_views).pack(side="left", padx=2)
        ttk.Button(top_bar, text="Lưu ảnh 3D…", command=self.save_snapshot).pack(side="left", padx=2)
        ttk.Combobox(top_bar, textvariable=self.speed_var, values=("0.25x", "0.5x", "1x", "2x"), state="readonly", width=6).pack(side="right")

        self.slider = ttk.Scale(self.sim_tab, from_=0, to=1, command=self._on_slider)
        self.slider.pack(fill="x", padx=10, pady=(0, 4))

        ttk.Label(self.sim_tab, textvariable=self.telemetry_var, font=("Consolas", 9), justify="left", padding=(10, 2)).pack(fill="x")

        self.fig = Figure(figsize=(11.5, 5.4), dpi=88)
        self.ax1 = self.fig.add_subplot(1, 2, 1, projection="3d")
        self.ax2 = self.fig.add_subplot(1, 2, 2, projection="3d")
        self.fig.subplots_adjust(left=0.02, right=0.98, top=0.92, bottom=0.04, wspace=0.06)
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.sim_tab)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        for ax in (self.ax1, self.ax2):
            ax.mouse_init(rotate_btn=1, pan_btn=2, zoom_btn=3)
        self.canvas.mpl_connect("button_press_event", self._on_mouse_press)
        self.canvas.mpl_connect("motion_notify_event", self._sync_views)
        self.canvas.mpl_connect("button_release_event", self._on_mouse_release)
        self.canvas.mpl_connect("resize_event", self._invalidate_bg_cache)
        self.canvas.mpl_connect("draw_event", self._on_mpl_draw_event)
        self._init_static_axes()

    def _invalidate_bg_cache(self, _ev: Any = None) -> None:
        self._bg_cache = None

    def _on_mouse_press(self, ev: Any) -> None:
        if ev.inaxes in (self.ax1, self.ax2):
            self._rotating_view = True
            self._bg_cache = None

    def _on_mouse_release(self, ev: Any) -> None:
        self._rotating_view = False
        self._sync_views(ev)
        self._bg_cache = None

    def _on_mpl_draw_event(self, _ev: Any = None) -> None:
        if self._last_draw_start_pc is not None:
            d_ms = (time.perf_counter() - self._last_draw_start_pc) * 1000.0
            self._last_draw_start_pc = None
            self._draw_times_ms.append(d_ms)
            if len(self._draw_times_ms) > 500:
                self._draw_times_ms = self._draw_times_ms[-500:]

    def _init_static_axes(self) -> None:
        self.ax1.clear()
        self.ax2.clear()
        self.ax1.set_title("3D Robot (DH FK từ q1..q6)")
        self.ax2.set_title("Khâu cuối Target vs FK & Hướng dụng cụ")
        for ax in (self.ax1, self.ax2):
            ax.set_xlabel("X (mm)")
            ax.set_ylabel("Y (mm)")
            ax.set_zlabel("Z (mm)")
            ax.view_init(25.0, -60.0)
        self.l_tgt_bg1 = self.ax1.plot([], [], [], ":", color="#9ca3af", linewidth=1.0, label="Target")[0]
        self.l_fk_bg1 = self.ax1.plot([], [], [], "-", color="#93c5fd", linewidth=1.0, label="FK")[0]
        self.l_body = self.ax1.plot([], [], [], color="#ea580c", linewidth=5.0, solid_capstyle="round")[0]
        self.l_joints = self.ax1.plot([], [], [], "o", color="#111827", markersize=5)[0]
        self.l_tip1 = self.ax1.plot([], [], [], "o", color="#dc2626", markersize=7)[0]
        # 3 NaN-separated Line3D objects for all 6 joint frames (replaces 18 artists -> ~6x lighter mplot3d sorting)
        self.joint_axis_lines = [self.ax1.plot([], [], [], color=c, linewidth=1.4)[0] for c in ("r", "g", "b")]
        self.txt_missing1 = self.ax1.text2D(0.03, 0.90, "", transform=self.ax1.transAxes, color="#b91c1c", fontweight="bold", fontsize=9)

        self.l_tgt_bg2 = self.ax2.plot([], [], [], "--", color="#6b7280", linewidth=1.0, label="Target")[0]
        self.l_fk_bg2 = self.ax2.plot([], [], [], "-", color="#2563eb", linewidth=1.2, label="FK(q)")[0]
        self.l_tgt_cur2 = self.ax2.plot([], [], [], "o", color="#0284c7", markersize=6, label="Mục tiêu hiện tại")[0]
        self.l_fk_cur2 = self.ax2.plot([], [], [], "o", color="#dc2626", markersize=6, label="FK hiện tại")[0]
        self.triad_fk = [self.ax2.plot([], [], [], color=c, linewidth=2.2)[0] for c in ("#dc2626", "#16a34a", "#2563eb")]
        self.triad_tgt = [self.ax2.plot([], [], [], "--", color=c, linewidth=1.3)[0] for c in ("#f97316", "#22c55e", "#38bdf8")]
        self.txt_missing2 = self.ax2.text2D(0.03, 0.90, "", transform=self.ax2.transAxes, color="#b91c1c", fontweight="bold", fontsize=9)
        self.ax2.legend(loc="upper right", fontsize=8)

        # Draw fixed origin frame X0,Y0,Z0 on ax1
        for vec, col, lbl in (([150, 0, 0], "r", "X0"), ([0, 150, 0], "g", "Y0"), ([0, 0, 150], "b", "Z0")):
            self.ax1.plot([0, vec[0]], [0, vec[1]], [0, vec[2]], color=col, linewidth=1.8)
            self.ax1.text(vec[0] * 1.08, vec[1] * 1.08, vec[2] * 1.08, lbl, color=col, fontsize=8, fontweight="bold")
        self._dyn_ax1 = [self.l_body, self.l_joints, self.l_tip1, *self.joint_axis_lines, self.txt_missing1]
        self._dyn_ax2 = [self.l_tgt_cur2, self.l_fk_cur2, *self.triad_fk, *self.triad_tgt, self.txt_missing2]
        self._bg_cache = None
        self.canvas.draw_idle()

    def _build_cfg_tab(self) -> None:
        ttk = self.ttk
        f = self.cfg_tab
        row0 = ttk.Frame(f)
        row0.pack(fill="x", pady=4)
        ttk.Label(row0, text="Cấu hình DH Robot:").pack(side="left")
        ttk.Combobox(row0, textvariable=self.profile_var, values=list(self.specs.keys()), state="readonly", width=28).pack(side="left", padx=6)
        ttk.Label(row0, text="Nhãn phép đặt:").pack(side="left", padx=(12, 2))
        ttk.Combobox(row0, textvariable=self.placement_status_var, values=["SIMULATION_ONLY_ASSUMED_PLACEMENT", "MEASURED"], state="readonly", width=36).pack(side="left", padx=4)

        row1 = ttk.Frame(f)
        row1.pack(fill="x", pady=4)
        ttk.Label(row1, text="Preset đặt thử:").pack(side="left")
        p_cb = ttk.Combobox(row1, textvariable=self.preset_var, values=list((self.default_placement.get("presets") or {}).keys()), state="readonly", width=34)
        p_cb.pack(side="left", padx=6)
        p_cb.bind("<<ComboboxSelected>>", self._apply_preset)
        ttk.Button(row1, text="Kiểm chứng toán học FK/IK (LỆNH 05)", command=self.run_math_verify).pack(side="right")

        grid = ttk.LabelFrame(f, text="Ma trận biến đổi T_R_B0 (B0 -> Robot gốc R) và T_F_B (Marker B -> End-effector F)", padding=8)
        grid.pack(fill="x", pady=6)
        hdrs = ["Biến đổi", "X (mm)", "Y (mm)", "Z (mm)", "Roll (°)", "Pitch (°)", "Yaw (°)"]
        for c, h in enumerate(hdrs):
            ttk.Label(grid, text=h, font=("Segoe UI", 9, "bold")).grid(row=0, column=c, padx=4, pady=2)
        ttk.Label(grid, text="T_R_B0").grid(row=1, column=0, sticky="w", padx=4)
        for c, var in enumerate(self.rb0_vars, start=1):
            ttk.Entry(grid, textvariable=var, width=10).grid(row=1, column=c, padx=4, pady=2)
        ttk.Label(grid, text="T_F_B").grid(row=2, column=0, sticky="w", padx=4)
        for c, var in enumerate(self.fb_vars, start=1):
            ttk.Entry(grid, textvariable=var, width=10).grid(row=2, column=c, padx=4, pady=2)

        btn_row = ttk.Frame(f)
        btn_row.pack(fill="x", pady=4)
        ttk.Button(btn_row, text="Áp dụng & Tính lại IK/FK (bỏ cache cũ)", command=lambda: self.compute_and_load(force=True)).pack(side="left")
        ttk.Label(btn_row, text="Công thức: T_R_F(t) = T_R_B0 · T_B0_B(t) · inv(T_F_B) | Lưu kết quả vào run mới của workspace", foreground="#4b5563").pack(side="left", padx=10)

        scale_box = ttk.LabelFrame(f, text="Kích thước chữ, Vùng làm việc Robot & Scale X / Y / Z (DẪN XUẤT cho phần mềm kiểm tra)", padding=8)
        scale_box.pack(fill="x", pady=4)
        sr1 = ttk.Frame(scale_box)
        sr1.pack(fill="x", pady=2)
        for lbl, var, w in (
            ("Scale X:", self.scale_x_var, 7),
            ("Scale Y:", self.scale_y_var, 7),
            ("Scale Z:", self.scale_z_var, 7),
            ("dZ (mm):", self.z_offset_var, 7),
            ("Hoặc Rộng W (mm):", self.target_w_var, 8),
            ("Cao H (mm):", self.target_h_var, 8),
        ):
            ttk.Label(sr1, text=lbl).pack(side="left", padx=(4, 2))
            ttk.Entry(sr1, textvariable=var, width=w).pack(side="left", padx=(0, 6))
        ttk.Label(sr1, text="Mốc:").pack(side="left", padx=(4, 2))
        ttk.Combobox(sr1, textvariable=self.scale_target_var, values=("NOMINAL_TIP", "MARKER_BASE", "CONTACT_ESTIMATE"), state="readonly", width=17).pack(side="left")

        sr2 = ttk.Frame(scale_box)
        sr2.pack(fill="x", pady=3)
        ttk.Button(sr2, text="Đo kích thước & Vùng làm việc", command=self.inspect_workspace_and_size).pack(side="left", padx=(0, 6))
        ttk.Button(sr2, text="Điền Scale An Toàn Max", command=self.fill_max_safe_scale).pack(side="left", padx=(0, 6))
        ttk.Button(sr2, text="Áp dụng Scale & Chạy lại Robot 6DOF", command=self.apply_scale_and_run_robot).pack(side="left")
        ttk.Label(scale_box, textvariable=self.workspace_info_var, font=("Consolas", 8), foreground="#1e3a8a", justify="left").pack(fill="x", pady=(3, 0))

        diag_box = ttk.LabelFrame(f, text="Chẩn đoán IK/FK, hiệu năng & các số đo vật lý còn thiếu", padding=8)
        diag_box.pack(fill="both", expand=True, pady=6)
        ttk.Label(diag_box, textvariable=self.diag_text_var, font=("Consolas", 9), justify="left", anchor="nw").pack(fill="both", expand=True)

    def _apply_preset(self, _ev: Any = None) -> None:
        key = self.preset_var.get()
        pr = (self.default_placement.get("presets") or {}).get(key)
        if not pr:
            return
        self.placement_status_var.set(pr.get("placement_status", "SIMULATION_ONLY_ASSUMED_PLACEMENT"))
        for v, val in zip(self.rb0_vars, (*pr["T_R_B0_xyz_mm"], *pr["T_R_B0_rpy_deg"])):
            v.set(str(val))
        for v, val in zip(self.fb_vars, (*pr["T_F_B_xyz_mm"], *pr["T_F_B_rpy_deg"])):
            v.set(str(val))

    def _current_transforms(self) -> Tuple[RobotModel, np.ndarray, np.ndarray, Dict[str, Any]]:
        spec = self.specs[self.profile_var.get()]
        model = RobotModel(spec)
        rb0 = [float(v.get()) for v in self.rb0_vars]
        fb = [float(v.get()) for v in self.fb_vars]
        T_R_B0 = se3_from_rpy_xyz(rb0[:3], rb0[3:])
        T_F_B = se3_from_rpy_xyz(fb[:3], fb[3:])
        pst = self.placement_status_var.get()
        info = {
            "is_physically_calibrated": (pst == "MEASURED"),
            "T_R_B0_xyz_mm": rb0[:3],
            "T_R_B0_rpy_deg": rb0[3:],
            "T_F_B_xyz_mm": fb[:3],
            "T_F_B_rpy_deg": fb[3:],
        }
        return model, T_R_B0, T_F_B, info

    def run_math_verify(self) -> Dict[str, Any]:
        model, _, _, _ = self._current_transforms()
        res = verify_fk_ik_mathematical(model)
        msg = (
            f"FK->IK->FK ({model.spec.profile_id}): OK={res['ok']} | {res['tested_interior']} cấu hình ngẫu nhiên | "
            f"max_pos={res['max_pos_err_mm']:.2e} mm | max_rot={res['max_rot_err_deg']:.2e}° | "
            f"biên pos={res['boundary_max_pos_err_mm']:.2e} mm | shoulder_sing={res['shoulder_singularity_status']} | "
            f"wrist_sing={res['wrist_singularity_status']} | near_sing={res['near_singularity_flagged']}"
        )
        self.diag_text_var.set(msg + "\n" + res["note"])
        return res

    def set_source_file(self, xlsx_path: Path, run_dir: Optional[Path] = None) -> None:
        """Bind a trajectory.xlsx, trajectory_se3_rts.xlsx, or curve_trajectory.xlsx explicitly as Robot IK input."""
        self.source_xlsx_path = Path(xlsx_path).resolve()
        self.run_dir = Path(run_dir).resolve() if run_dir else self.source_xlsx_path.parent
        self._update_banner()

    def ask_open_curve_source(self) -> None:
        init_dir = str(self.run_dir / "curve_runs") if (self.run_dir and (self.run_dir / "curve_runs").exists()) else str(TOOL_ROOT / "outputs")
        p = self.filedialog.askopenfilename(
            parent=self.parent,
            title="Chọn file curve_trajectory.xlsx làm đầu vào IK/FK Robot",
            initialdir=init_dir,
            filetypes=[("Derived Curve Excel", "curve_trajectory*.xlsx *.xlsx"), ("Tất cả", "*.*")],
        )
        if p:
            self.set_source_file(Path(p), run_dir=Path(p).resolve().parent)
            self.compute_and_load(force=False)

    def compute_and_load(self, force: bool = False) -> Optional[Dict[str, Any]]:
        if self.source_xlsx_path is None or not self.source_xlsx_path.is_file():
            self.messagebox.showwarning("Thiếu dữ liệu đầu vào", "Chưa có file quỹ đạo hoặc curve_trajectory.xlsx để tính IK/FK.", parent=self.parent)
            return None
        model, T_R_B0, T_F_B, pl_info = self._current_transforms()
        pst = self.placement_status_var.get()
        try:
            out = run_or_load_robot_pipeline(
                self.run_dir or self.source_xlsx_path.parent,
                self.source_xlsx_path,
                model,
                T_R_B0,
                T_F_B,
                pl_info,
                placement_status=pst,
                calibration_status=self.calibration_status,
                force_recompute=force,
            )
        except Exception as exc:
            self.source_banner_var.set(f"BỊ CHẶN / LỖI ĐẦU VÀO ({self.source_xlsx_path.name}): {exc}")
            self.diag_text_var.set(str(exc))
            self.messagebox.showerror("Không thể chạy IK Robot từ nguồn đã chọn", str(exc), parent=self.parent)
            return None
        self.last_run_info = out
        if not out["parity"].get("ok"):
            self.messagebox.showerror("Lỗi đối khớp robot_trajectory.xlsx", json.dumps(out["parity"], ensure_ascii=False, indent=2), parent=self.parent)
            return out
        self.load_robot_xlsx(out["robot_xlsx"], cache_info=out)
        return out

    def inspect_workspace_and_size(self) -> Optional[Dict[str, Any]]:
        if self.source_xlsx_path is None or not self.source_xlsx_path.is_file():
            self.messagebox.showwarning("Thiếu dữ liệu", "Chưa có file quỹ đạo B0 để đo kích thước.", parent=self.parent)
            return None
        from .trajectory_scaler import analyze_robot_workspace_and_bbox, compute_max_safe_uniform_scale

        model, T_R_B0, T_F_B, _ = self._current_transforms()
        tgt = self.scale_target_var.get()
        ws = analyze_robot_workspace_and_bbox(self.source_xlsx_path, model, T_R_B0, T_F_B, scale_target=tgt)
        mx = compute_max_safe_uniform_scale(self.source_xlsx_path, model, T_R_B0, T_F_B, scale_target=tgt)
        bbox = ws["character_bbox_b0_mm"]
        env = ws["robot_dh_envelope"]
        pb = ws["probed_workspace_around_anchor_b0"]
        cur_ik = ws["current_scale_1x_ik_summary"]
        self._last_max_safe_info = mx
        self.workspace_info_var.set(
            f"Chữ gốc ({tgt}): W={bbox['width_x_mm']} x H={bbox['height_y_mm']} x dZ={bbox['depth_z_mm']} mm | "
            f"Robot {env['profile_id']} tầm với cổ tay max={env['wrist_reach_max_mm']} mm\n"
            f"Vùng an toàn quanh tâm: ~{pb.get('estimated_safe_width_x_mm')} x {pb.get('estimated_safe_height_y_mm')} mm (Z={pb.get('estimated_safe_z_span_mm')} mm) | "
            f"IK 1x={cur_ik['IK_OK']}/{cur_ik['valid_b0_frames']} | Max Safe XY Scale={mx['max_safe_xy_scale']}x ({mx['max_safe_width_x_mm']}x{mx['max_safe_height_y_mm']} mm)"
        )
        return {"workspace": ws, "max_safe": mx}

    def fill_max_safe_scale(self) -> None:
        info = getattr(self, "_last_max_safe_info", None)
        if info is None:
            res = self.inspect_workspace_and_size()
            if not res:
                return
            info = res["max_safe"]
        s = str(info["max_safe_xy_scale"])
        self.scale_x_var.set(s)
        self.scale_y_var.set(s)
        self.target_w_var.set("")
        self.target_h_var.set("")

    def apply_scale_and_run_robot(self) -> Optional[Dict[str, Any]]:
        if self.source_xlsx_path is None or not self.source_xlsx_path.is_file():
            self.messagebox.showwarning("Thiếu dữ liệu", "Chưa có file quỹ đạo nguồn để scale.", parent=self.parent)
            return None
        from .trajectory_scaler import scale_and_export_for_robot_sim

        model, T_R_B0, T_F_B, pl_info = self._current_transforms()
        try:
            tw = float(self.target_w_var.get()) if self.target_w_var.get().strip() else None
            th = float(self.target_h_var.get()) if self.target_h_var.get().strip() else None
            sx = float(self.scale_x_var.get()) if self.scale_x_var.get().strip() else 1.0
            sy = float(self.scale_y_var.get()) if self.scale_y_var.get().strip() else 1.0
            sz = float(self.scale_z_var.get()) if self.scale_z_var.get().strip() else 1.0
            dz = float(self.z_offset_var.get()) if self.z_offset_var.get().strip() else 0.0
        except ValueError as exc:
            self.messagebox.showerror("Tham số scale không hợp lệ", str(exc), parent=self.parent)
            return None
        tgt = self.scale_target_var.get()

        try:
            res = scale_and_export_for_robot_sim(
                self.source_xlsx_path,
                (self.run_dir or self.source_xlsx_path.parent) / "scaled_runs",
                model,
                T_R_B0,
                T_F_B,
                pl_info,
                scale_x=sx,
                scale_y=sy,
                scale_z=sz,
                target_width_mm=tw,
                target_height_mm=th,
                z_offset_mm=dz,
                scale_target=tgt,
            )
        except Exception as exc:
            self.messagebox.showerror("Lỗi scale quỹ đạo", str(exc), parent=self.parent)
            return None
        self._last_scale_report = res
        sp = res["scale_params"]
        iks = res["ik_summary"]
        self.workspace_info_var.set(
            f"ĐÃ SCALE ({sp['scale_target']}): Sx={sp['scale_x']}, Sy={sp['scale_y']}, Sz={sp['scale_z']}, dZ={sp['z_offset_mm']}mm -> "
            f"{sp['scaled_width_x_mm']}x{sp['scaled_height_y_mm']} mm | IK_OK={iks['IK_OK']}/{iks['valid_b0_frames']}, jumps={iks['branch_jumps']}\n"
            f"Export kiểm tra ngoài: {res['inspection_csv']}"
        )
        self.load_robot_xlsx(Path(res["robot_xlsx"]))
        self.nb.select(self.sim_tab)
        return res

    def ask_open_robot_xlsx(self) -> None:
        init_dir = str(self.run_dir) if self.run_dir and self.run_dir.exists() else str(TOOL_ROOT / "outputs")
        p = self.filedialog.askopenfilename(
            parent=self.parent,
            title="Chọn file robot_trajectory.xlsx đã xuất",
            initialdir=init_dir,
            filetypes=[("Robot Trajectory Excel", "robot_trajectory*.xlsx *.xlsx"), ("Tất cả", "*.*")],
        )
        if p:
            self.load_robot_xlsx(Path(p))

    def load_robot_xlsx(self, xlsx_path: Path, cache_info: Optional[Dict[str, Any]] = None) -> None:
        self.pause()
        ds = RobotTrajectoryDataset(xlsx_path, self.specs, self.default_profile_id)
        # If CSV/JSONL sit beside this XLSX, verify exact parity before playing
        rdir = Path(xlsx_path).resolve().parent
        par = None
        if (rdir / "robot_trajectory.csv").is_file() and (rdir / "robot_trajectory.jsonl").is_file():
            par = verify_robot_trajectory_parity(rdir, ds.model)
            if not par["ok"]:
                self.messagebox.showerror("Cảnh báo đối khớp dữ liệu robot", f"File {Path(xlsx_path).name} không khớp CSV/JSONL/FK:\n{par}")
                return

        self.dataset = ds
        self._bg_cache = None
        self._render_times_ms.clear()
        self._geom_times_ms.clear()
        self._draw_times_ms.clear()
        self._event_times_ms.clear()
        self._skipped_draws = 0
        self._drawn_frames = 0
        self.play_btn.config(state="normal")
        self.slider.config(from_=0, to=max(1, len(ds.rows) - 1))

        self.l_tgt_bg1.set_data_3d(*ds.tgt_path)
        self.l_fk_bg1.set_data_3d(*ds.fk_path)
        self.l_tgt_bg2.set_data_3d(*ds.tgt_path)
        self.l_fk_bg2.set_data_3d(*ds.fk_path)

        for setter, lim in zip((self.ax1.set_xlim3d, self.ax1.set_ylim3d, self.ax1.set_zlim3d), ds.bounds_robot):
            setter(*lim)
        for setter, lim in zip((self.ax2.set_xlim3d, self.ax2.set_ylim3d, self.ax2.set_zlim3d), ds.bounds_ee):
            setter(*lim)
        self.ax1.set_box_aspect((1, 1, 1))
        self.ax2.set_box_aspect((1, 1, 1))

        self._update_banner()
        sm = ds.summary_map
        tmsg = json.dumps(cache_info["timings_ms"], ensure_ascii=False) if cache_info else f"load_xlsx_ms={ds.load_ms:.1f}"
        cache_tag = f" | cache_hit={cache_info['cache_hit']}" if cache_info else ""
        self.diag_text_var.set(
            f"File Robot: {ds.path}{cache_tag}\n"
            f"Nguồn đầu vào: {ds.meta_map.get('source_trajectory_xlsx', '?')} (SHA={str(ds.meta_map.get('source_trajectory_sha256', ''))[:12]}...)\n"
            f"Target/Loại nguồn: {ds.meta_map.get('source_target_point', '?')} | {ds.meta_map.get('source_trajectory_kind', '?')} | {ds.meta_map.get('source_provenance_status', '?')}\n"
            f"Solver: {sm.get('solver_algorithm_version', ds.meta_map.get('solver_algorithm_version', 'legacy'))} | "
            f"Causality: {sm.get('solver_causality', ds.meta_map.get('solver_causality', 'OFFLINE_FULL_SEGMENT_DP'))}\n"
            f"Profile: {ds.profile_id} | Placement: {ds.placement_status} | Parity OK: {par['ok'] if par else 'N/A (standalone XLSX)'}\n"
            f"[1] B0 hợp lệ={sm.get('valid_b0_frames')}/{sm.get('source_frames')} | "
            f"[2] IK_OK={sm.get('IK_OK')} ({sm.get('ik_coverage_over_valid_b0_pct')}% B0, LIM={sm.get('IK_LIMIT_VIOLATION')}, UNR={sm.get('IK_UNREACHABLE')}, SING={sm.get('IK_SINGULAR')}, MISS={sm.get('INPUT_MISSING')}) | "
            f"[3] FK pass={sm.get('fk_verify_pass')}, fail={sm.get('fk_verify_fail')} (max={sm.get('max_fk_pos_err_mm')}mm, {sm.get('max_fk_rot_err_deg')}°) | "
            f"[4] Đoạn liên tục={sm.get('segments_continuous_count', '?')}/{sm.get('segments_count')} (nhảy={sm.get('branch_jumps')}, min_margin={sm.get('min_limit_margin_deg')}°) | "
            f"[5] Vận tốc/Gia tốc/Va chạm={sm.get('vel_acc_collision_status', 'NOT_ASSESSED')}\n"
            f"Timings: {tmsg}\n"
            "Thiếu đo vật lý để bỏ nhãn SIMULATION_ONLY / NOT_ASSESSED: ngoại tham số T_R_B0, "
            "gá cứng T_F_B, giới hạn vận tốc/gia tốc khớp & mô hình va chạm robot, "
            "hiệu chuẩn checkerboard locked-focus & 24 mặt CMM, pivot tip & độ võng lông bút 40 mm."
        )
        first_ok = next((i for i, r in enumerate(ds.rows) if r["fk_valid"]), 0)
        self.set_index(first_ok)

    def _on_slider(self, val: Any) -> None:
        if not self._setting_slider and self.dataset:
            t_e0 = time.perf_counter()
            self.pause()
            self.set_index(round(float(val)))
            self._event_times_ms.append((time.perf_counter() - t_e0) * 1000.0)

    def step(self, delta: int) -> None:
        if self.dataset:
            t_e0 = time.perf_counter()
            self.pause()
            self.set_index(self.cur_idx + delta)
            self._event_times_ms.append((time.perf_counter() - t_e0) * 1000.0)

    def jump_next_gap(self) -> None:
        if not self.dataset or not self.dataset.gap_indices:
            return
        t_e0 = time.perf_counter()
        self.pause()
        nxt = next((i for i in self.dataset.gap_indices if i > self.cur_idx), self.dataset.gap_indices[0])
        self.set_index(nxt)
        self._event_times_ms.append((time.perf_counter() - t_e0) * 1000.0)

    def set_index(self, index: int) -> None:
        if not self.dataset:
            return
        t_r0 = time.perf_counter()
        n = len(self.dataset.rows)
        self.cur_idx = max(0, min(n - 1, int(index)))
        self._setting_slider = True
        self.slider.set(self.cur_idx)
        self._setting_slider = False

        row = self.dataset.rows[self.cur_idx]
        nan_a = np.array([math.nan], dtype=np.float64)
        nan1 = (nan_a, nan_a, nan_a)

        def _s3(ln: Any, xs: Any, ys: Any, zs: Any) -> None:
            ln.set_data_3d(np.asarray(xs, dtype=np.float64), np.asarray(ys, dtype=np.float64), np.asarray(zs, dtype=np.float64))

        if row["target_valid"] and row["tgt_triad_segs"] is not None:
            tx, ty, tz = row["target_xyz"]
            _s3(self.l_tgt_cur2, [tx], [ty], [tz])
            for ln, seg in zip(self.triad_tgt, row["tgt_triad_segs"]):
                _s3(ln, seg[0], seg[1], seg[2])
        else:
            self.l_tgt_cur2.set_data_3d(*nan1)
            for ln in self.triad_tgt:
                ln.set_data_3d(*nan1)

        if row["fk_valid"]:
            pts = row["pts_links"]
            self.l_body.set_data_3d(*pts.T)
            joints = pts[0::2][:-1]
            self.l_joints.set_data_3d(*joints.T)
            p6 = row["fk_xyz"]
            _s3(self.l_tip1, [float(p6[0])], [float(p6[1])], [float(p6[2])])
            _s3(self.l_fk_cur2, [float(p6[0])], [float(p6[1])], [float(p6[2])])
            for ln, seg_ax in zip(self.joint_axis_lines, row["axis_segs"]):
                ln.set_visible(self.show_joint_frames)
                if self.show_joint_frames:
                    ln.set_data_3d(seg_ax[0], seg_ax[1], seg_ax[2])
            for ln, seg_fk in zip(self.triad_fk, row["fk_triad_segs"]):
                _s3(ln, seg_fk[0], seg_fk[1], seg_fk[2])
            self.txt_missing1.set_text("")
            self.txt_missing2.set_text("")

            q_txt = "  ".join(f"q{j+1}={v:6.1f}°" for j, v in enumerate(row["q_deg"]))
            dq_vals = [abs(v) for v in row.get("dq_deg_s", []) if v is not None]
            dq_txt = f"max|dq|={max(dq_vals):.1f}°/s" if dq_vals else "dq=N/A(biên/1 điểm)"
            fps_now = f"{1000.0 / self._draw_times_ms[-1]:.1f} FPS" if self._draw_times_ms else "-- FPS"
            sing_note = " [NEAR_SING]" if row["near_singular"] else ""
            jump_note = " [BRANCH_JUMP]" if row["branch_jump"] else ""
            cont_lbl = "ĐẠT" if row["segment_continuous_ok"] and not row["branch_jump"] else "CẢNH_BÁO_NHẢY"
            row_id_lbl = f"f{row['frame_id']}" if row.get("frame_id") is not None else f"S{row.get('sample_id', self.cur_idx+1)}(f{row.get('left_frame_id')}..f{row.get('right_frame_id')})"
            pts_lbl = row["pts"] if row.get("pts") else "NO_MEASURED_PTS"
            self.attainment_var.set(
                f"Mức đạt {row_id_lbl}: [1] B0: ĐẠT | [2] IK: ĐẠT (marg={row['min_limit_margin_deg']:.1f}°) | "
                f"[3] FK: ĐẠT ({row['fk_pos_err_mm']:.2e}mm) | [4] Liên tục: {cont_lbl} | "
                f"[5] V/A/Va chạm: {row['vel_acc_collision_status']} ({dq_txt}) | [6] {self.dataset.placement_status}"
                if row["min_limit_margin_deg"] is not None else
                f"Mức đạt {row_id_lbl}: [1] B0: ĐẠT | [2] IK: ĐẠT | [3] FK: ĐẠT | [4] Liên tục: {cont_lbl} | [5] {row['vel_acc_collision_status']} | [6] {self.dataset.placement_status}"
            )
            pe = row["fk_pos_err_mm"] if row["fk_pos_err_mm"] is not None else 0.0
            re_ = row["fk_rot_err_deg"] if row["fk_rot_err_deg"] is not None else 0.0
            msg = (
                f"{row_id_lbl} ({self.cur_idx+1}/{n}) | PTS={pts_lbl} ({row['time_base']}) | t={row['timestamp_s']:.4f}s | "
                f"{row['ik_status']}{sing_note}{jump_note} seg={row['segment_id']} branch={row['ik_branch']} | "
                f"Render: {fps_now} | skipped={self._skipped_draws}\n"
                f"{q_txt} | {dq_txt}\n"
                f"Target=({row['target_xyz'][0]:.1f},{row['target_xyz'][1]:.1f},{row['target_xyz'][2]:.1f})mm | "
                f"FK=({p6[0]:.1f},{p6[1]:.1f},{p6[2]:.1f})mm | err={pe:.2e}mm, {re_:.2e}°"
            )
        else:
            row_id_lbl = f"f{row['frame_id']}" if row.get("frame_id") is not None else f"S{row.get('sample_id', self.cur_idx+1)}(f{row.get('left_frame_id')}..f{row.get('right_frame_id')})"
            pts_lbl = row["pts"] if row.get("pts") else "NO_MEASURED_PTS"
            # Strictly clear moving robot & FK triad — never hold stale q!
            self.l_body.set_data_3d(*nan1)
            self.l_joints.set_data_3d(*nan1)
            self.l_tip1.set_data_3d(*nan1)
            self.l_fk_cur2.set_data_3d(*nan1)
            for ln in self.joint_axis_lines:
                ln.set_data_3d(*nan1)
            for ln in self.triad_fk:
                ln.set_data_3d(*nan1)
            notice = f"KHÔNG CÓ NGHIỆM HỢP LỆ {row_id_lbl} ({row['ik_status']})\nKhông giữ q cũ • Không nội suy"
            self.txt_missing1.set_text(notice)
            self.txt_missing2.set_text(notice)
            b0_lbl = "ĐẠT" if row["b0_accepted"] else f"THIẾU ({row['b0_status']})"
            fps_now = f"{1000.0 / self._draw_times_ms[-1]:.1f} FPS" if self._draw_times_ms else "-- FPS"
            self.attainment_var.set(
                f"Mức đạt {row_id_lbl}: [1] B0: {b0_lbl} | [2] IK: {row['ik_status']} | [3] FK: KHÔNG | "
                f"[4] Liên tục: GIÁN_ĐOẠN | [5] {row['vel_acc_collision_status']} | [6] {self.dataset.placement_status}"
            )
            msg = (
                f"{row_id_lbl} ({self.cur_idx+1}/{n}) | PTS={pts_lbl} ({row['time_base']}) | t={row['timestamp_s']:.4f}s | "
                f"{row['ik_status']} (B0={row['b0_status']}) | Render: {fps_now} | skipped={self._skipped_draws}\n"
                f"Lý do: {row['ik_reason'] or 'Thiếu quan sát B0'} | Không điền q=0, không giữ nghiệm cũ"
            )

        geom_ms = (time.perf_counter() - t_r0) * 1000.0
        self._geom_times_ms.append(geom_ms)
        if len(self._geom_times_ms) > 500:
            self._geom_times_ms = self._geom_times_ms[-500:]
        self._drawn_frames += 1
        self._render_dynamic_frame()
        dt_ms = (time.perf_counter() - t_r0) * 1000.0
        self._render_times_ms.append(dt_ms)
        if len(self._render_times_ms) > 500:
            self._render_times_ms = self._render_times_ms[-500:]
        self.telemetry_var.set(msg)

    def _render_dynamic_frame(self) -> None:
        """Use view-cached background blitting when mapped & static-camera; fallback safely otherwise."""
        try:
            w = self.canvas.get_tk_widget()
            if (
                (not self._rotating_view)
                and self._dyn_ax1
                and int(w.winfo_ismapped()) == 1
                and hasattr(self.canvas, "copy_from_bbox")
            ):
                if self._bg_cache is None:
                    vis_states = []
                    for a in (*self._dyn_ax1, *self._dyn_ax2):
                        vis_states.append((a, a.get_visible()))
                        a.set_visible(False)
                    self.canvas.draw()
                    self._bg_cache = self.canvas.copy_from_bbox(self.fig.bbox)
                    for a, v in vis_states:
                        a.set_visible(v)
                td0 = time.perf_counter()
                self.canvas.restore_region(self._bg_cache)
                for ax, arts in ((self.ax1, self._dyn_ax1), (self.ax2, self._dyn_ax2)):
                    for a in arts:
                        if a.get_visible():
                            ax.draw_artist(a)
                self.canvas.blit(self.fig.bbox)
                d_ms = (time.perf_counter() - td0) * 1000.0
                self._draw_times_ms.append(d_ms)
                if len(self._draw_times_ms) > 500:
                    self._draw_times_ms = self._draw_times_ms[-500:]
                return
        except Exception:
            self._bg_cache = None
        self._last_draw_start_pc = time.perf_counter()
        self.canvas.draw_idle()

    def render_stats_ms(self) -> Dict[str, Any]:
        def _st(arr: List[float]) -> Dict[str, Optional[float]]:
            if not arr:
                return {"count": 0, "p50_ms": None, "p95_ms": None, "p99_ms": None}
            a = np.asarray(arr, dtype=np.float64)
            return {
                "count": int(len(a)),
                "p50_ms": round(float(np.percentile(a, 50)), 3),
                "p95_ms": round(float(np.percentile(a, 95)), 3),
                "p99_ms": round(float(np.percentile(a, 99)), 3),
            }
        draw_st = _st(self._draw_times_ms)
        fps_p50 = round(1000.0 / draw_st["p50_ms"], 2) if (draw_st["p50_ms"] and draw_st["p50_ms"] > 0) else None
        return {
            **_st(self._render_times_ms),
            "geom_update_ms": _st(self._geom_times_ms),
            "canvas_draw_ms": draw_st,
            "event_handle_ms": _st(self._event_times_ms),
            "fps_draw_p50": fps_p50,
            "drawn_frames": self._drawn_frames,
            "skipped_draws": self._skipped_draws,
        }

    def toggle_joint_frames(self) -> None:
        self.show_joint_frames = not self.show_joint_frames
        self.he_btn.config(text="Ẩn hệ trục khớp" if self.show_joint_frames else "Hiện hệ trục khớp")
        if self.dataset:
            self.set_index(self.cur_idx)

    def reset_views(self) -> None:
        if self.dataset:
            for setter, lim in zip((self.ax1.set_xlim3d, self.ax1.set_ylim3d, self.ax1.set_zlim3d), self.dataset.bounds_robot):
                setter(*lim)
            for setter, lim in zip((self.ax2.set_xlim3d, self.ax2.set_ylim3d, self.ax2.set_zlim3d), self.dataset.bounds_ee):
                setter(*lim)
        for ax in (self.ax1, self.ax2):
            ax.view_init(25.0, -60.0)
        self._bg_cache = None
        self._last_draw_start_pc = time.perf_counter()
        self.canvas.draw_idle()

    def _sync_views(self, ev: Any) -> None:
        if ev.inaxes not in (self.ax1, self.ax2) or (ev.name == "motion_notify_event" and ev.button is None):
            return
        dst = self.ax2 if ev.inaxes is self.ax1 else self.ax1
        dst.view_init(elev=ev.inaxes.elev, azim=ev.inaxes.azim, roll=getattr(ev.inaxes, "roll", 0.0))
        self.canvas.draw_idle()

    def save_snapshot(self) -> None:
        init_dir = str(self.run_dir) if self.run_dir and self.run_dir.exists() else str(TOOL_ROOT / "outputs")
        p = self.filedialog.asksaveasfilename(
            parent=self.parent,
            title="Lưu ảnh mô phỏng Robot 3D",
            initialdir=init_dir,
            defaultextension=".png",
            filetypes=[("PNG image", "*.png")],
        )
        if p:
            self.fig.savefig(p, dpi=150)

    def pause(self) -> None:
        self.playing = False
        self.play_btn.config(text="Phát")
        if self._after_id is not None:
            self.parent.after_cancel(self._after_id)
            self._after_id = None

    def reset(self) -> None:
        self.pause()
        if self.dataset:
            self.set_index(0)

    def toggle_play(self) -> None:
        if not self.dataset:
            return
        if self.playing:
            self.pause()
            return
        if self.cur_idx >= len(self.dataset.rows) - 1:
            self.set_index(0)
        self.playing = True
        self.play_btn.config(text="Tạm dừng")
        self._wall_start = time.perf_counter()
        t0 = self.dataset.rows[self.cur_idx]["timestamp_s"]
        self._time_start = t0 if math.isfinite(t0) else 0.0
        self._speed = float(self.speed_var.get().rstrip("x"))
        self._next()

    def _next(self) -> None:
        self._after_id = None
        if not self.playing or not self.dataset or self.cur_idx >= len(self.dataset.rows) - 1:
            self.pause()
            return
        nxt_t = self.dataset.rows[self.cur_idx + 1]["timestamp_s"]
        if not math.isfinite(nxt_t):
            delay = 33
        else:
            due = self._wall_start + (nxt_t - self._time_start) / self._speed
            delay = max(1, round((due - time.perf_counter()) * 1000))
        self._after_id = self.parent.after(delay, self._advance)

    def _advance(self) -> None:
        self._after_id = None
        if not self.playing or not self.dataset:
            return
        t_e0 = time.perf_counter()
        n = len(self.dataset.rows)
        nxt_idx = self.cur_idx + 1
        ts_arr = self.dataset.ts_arr
        if nxt_idx < n and np.isfinite(ts_arr[nxt_idx]):
            target_t = self._time_start + (time.perf_counter() - self._wall_start) * self._speed
            # Real-time visual catch-up: skip intermediate draws ONLY when rendering lags behind wall clock; never drop data rows.
            cand = int(np.searchsorted(ts_arr, target_t, side="right")) - 1
            if cand > nxt_idx:
                nxt_idx = min(n - 1, cand)
                self._skipped_draws += max(0, nxt_idx - (self.cur_idx + 1))
        self.set_index(nxt_idx)
        self._event_times_ms.append((time.perf_counter() - t_e0) * 1000.0)
        if len(self._event_times_ms) > 500:
            self._event_times_ms = self._event_times_ms[-500:]
        self._next()
