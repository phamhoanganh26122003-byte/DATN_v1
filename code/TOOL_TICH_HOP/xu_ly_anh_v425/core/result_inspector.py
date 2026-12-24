"""Interactive Run Result Inspector for VideoPoseXYZ (read-only over run outputs; no re-processing)."""

from __future__ import annotations

import argparse
from collections import OrderedDict
import csv
import datetime as _dt
import json
import math
import os
from pathlib import Path
from typing import Any, Dict, List, Optional

os.environ.setdefault("OPENCV_OPENCL_DEVICE", "disabled")
import av
import cv2
import numpy as np

from .b0_reference import (
    LOST_STATUSES,
    R_to_quat,
    TCP_LOCAL_MM,
    TIP_LOCAL_MM,
    invert_se3,
    is_valid_pose_row,
    load_csv_dicts,
    row_to_T_cam,
    transform_pose_to_B0,
)

cv2.setNumThreads(1)

TOOL_DIR = Path(__file__).resolve().parents[1]
ROOT_DIR = TOOL_DIR


def _classify_run_entry(p: Path, b0_base: Path) -> Optional[Dict[str, Any]]:
    """Inspect a run folder strictly via its manifest.json / reference_frame_manifest.json."""
    man_path = p / "manifest.json"
    ref_path = p / "reference_frame_manifest.json"
    if man_path.exists():
        has_traj = any(
            (p / fn).exists()
            for fn in (
                "trajectory_raw_B0.csv",
                "trajectory_raw.csv",
                "trajectory_optimized_B0.csv",
                "trajectory_final.csv",
                "trajectory_b1.csv",
                "trajectory_b2_experimental.csv",
            )
        )
        if not has_traj:
            return None
        try:
            m = json.loads(man_path.read_text("utf-8"))
        except Exception:
            return None
        status = str(m.get("status", ""))
        if status not in ("COMPLETE", "CANCELED", "INCOMPLETE"):
            return None
        # Keep default quick-picker clean of aborted zero-frame runs unless COMPLETE or partial diagnostic with frames
        if status != "COMPLETE" and int(m.get("processed_frames", 0) or 0) <= 0:
            return None
        ref_m = {}
        if ref_path.exists():
            try:
                ref_m = json.loads(ref_path.read_text("utf-8"))
            except Exception:
                pass
        cand_st = str(ref_m.get("candidate_status") or m.get("candidate_status") or "")
        is_exp = bool(
            cand_st.startswith("EXPERIMENTAL")
            or "_CAND_" in p.name
            or "_TRUST_" in p.name
        ) and (p.resolve() != b0_base.resolve() if b0_base.exists() else True)
        src = Path(str(m.get("source", p.name))).stem
        total = int(m.get("source_frames", 0) or 0)
        valid = int(m.get("valid_pose_frames", 0) or 0)
        cov = (100.0 * valid / total) if total > 0 else 0.0
        det = m.get("detector", "baseline")
        mode = m.get("mode", "accuracy")
        ref = ref_m.get("reference_frame", {}).get("reference_frame_id", m.get("reference_frame_id", "?"))
        tag = "[EXP] " if is_exp else ("[B0] " if (b0_base.exists() and p.resolve() == b0_base.resolve()) else "")
        st_tag = f"[{status}] " if status != "COMPLETE" else ""
        label = f"{tag}{st_tag}{src} | {valid}/{total} ({cov:.1f}%) | ref f{ref} | {mode}/{det} | {p.name}"
        return {
            "path": p, "label": label, "name": src, "experimental": is_exp,
            "mode": str(mode), "status": status, "manifest": m, "ref_manifest": ref_m,
        }
    if (p / "trajectory_optimized_B0.csv").exists() and ref_path.exists():
        try:
            rm = json.loads(ref_path.read_text("utf-8"))
        except Exception:
            rm = {}
        ref = rm.get("reference_frame", {}).get("reference_frame_id", "?")
        cand_st = str(rm.get("candidate_status", ""))
        is_exp = bool(cand_st.startswith("EXPERIMENTAL") or "_CAND_" in p.name or "_TRUST_" in p.name) and (
            p.resolve() != b0_base.resolve() if b0_base.exists() else True
        )
        is_b0 = b0_base.exists() and p.resolve() == b0_base.resolve()
        tag = "[Baseline B0] " if is_b0 else ("[EXP] " if is_exp else "")
        return {
            "path": p, "label": f"{tag}MVI_3369 | ref f{ref} | {p.name}", "name": "MVI_3369",
            "experimental": is_exp, "mode": "accuracy", "status": "COMPLETE", "manifest": {}, "ref_manifest": rm,
        }
    return None


def discover_available_runs(include_experimental: bool = False, search_roots: Optional[List[Path]] = None) -> List[Dict[str, Any]]:
    """Discover VideoPoseXYZ runs via manifests; isolate EXPERIMENTAL runs unless include_experimental=True."""
    entries: List[Dict[str, Any]] = []
    seen: set[Path] = set()
    out_root = TOOL_DIR / "outputs"
    roots = list(search_roots) if search_roots is not None else [out_root]
    candidates: List[Path] = []
    b0_base = out_root / "C" / "mau_001"
    for rdir in roots:
        if not Path(rdir).exists():
            continue
        for mpath in sorted(Path(rdir).rglob("manifest.json"), key=lambda x: x.stat().st_mtime, reverse=True):
            p = mpath.parent
            if p not in candidates:
                candidates.append(p)
        for tpath in sorted(Path(rdir).rglob("trajectory_optimized_B0.csv"), key=lambda x: x.stat().st_mtime, reverse=True):
            p = tpath.parent
            if p not in candidates:
                candidates.append(p)
    for p in candidates:
        rp = p.resolve()
        if rp in seen:
            continue
        entry = _classify_run_entry(p, b0_base)
        if entry is None:
            continue
        seen.add(rp)
        if entry["experimental"] and not include_experimental:
            continue
        if entry["status"] != "COMPLETE":
            continue
        entries.append(entry)
    return entries


def _safe_float(v: Any) -> float:
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


class RunInspectorData:
    """Pure read-only data model indexing frames by actual frame_id & PTS/timestamp_s."""

    def __init__(self, run_dir: Path) -> None:
        self.run_dir = Path(run_dir)
        self.ref_manifest = self._load_json(self.run_dir / "reference_frame_manifest.json")
        self.manifest = self._load_json(self.run_dir / "manifest.json")
        self.cal = self._load_json(self.run_dir / "configs" / "calibration_effective.json")
        self.mech = self._load_json(self.run_dir / "configs" / "mechanical_geometry.json")
        if not self.cal:
            src_run = self.ref_manifest.get("source_accuracy_run")
            if src_run:
                self.cal = self._load_json(Path(src_run) / "configs" / "calibration_effective.json")
                if not self.mech:
                    self.mech = self._load_json(Path(src_run) / "configs" / "mechanical_geometry.json")
        if not self.cal:
            self.cal = self._load_json(TOOL_DIR / "configs" / "camera_calibration.json")
        if not self.mech:
            self.mech = self._load_json(TOOL_DIR / "configs" / "mechanical_geometry.json")

        self.K = np.asarray(self.cal["camera_matrix"], dtype=np.float64) if "camera_matrix" in self.cal else None
        self.dist = np.asarray(self.cal["dist_coeffs"], dtype=np.float64) if "dist_coeffs" in self.cal else np.zeros(5)
        self.tcp_offset = np.asarray(self.mech.get("tcp_rigid_offset", TCP_LOCAL_MM), dtype=np.float64)
        self.tip_offset = np.asarray(self.mech.get("nominal_tip_offset", TIP_LOCAL_MM), dtype=np.float64)
        self.bristle_mm = float(self.mech.get("brush_bristle_length_mm", 40.0))

        self.raw_by_fid = self._load_indexed(self._pick_file(["trajectory_raw_B0.csv", "trajectory_raw.csv"]))
        self.opt_by_fid = self._load_indexed(self._pick_file(["trajectory_optimized_B0.csv", "trajectory_final.csv"]))
        self.cand_by_fid = self._load_indexed(self._pick_file(["trajectory_candidate_B0.csv"]))
        self.optimization_stage = str(
            self.manifest.get("optimization_stage")
            or ("b1" if (self.cand_by_fid and "TRUST" in self.run_dir.name) else ("b2" if self.opt_by_fid else "raw"))
        )
        self.optimization_policy = str(self.manifest.get("optimization_policy") or "")
        self.b1_by_fid = self._load_indexed(self._pick_file(["trajectory_b1.csv"]))
        if not self.b1_by_fid:
            if self.cand_by_fid and "TRUST" in self.run_dir.name:
                self.b1_by_fid = self.cand_by_fid
            elif self.optimization_stage == "b1":
                self.b1_by_fid = self.opt_by_fid
        self.b2_by_fid = self._load_indexed(self._pick_file(["trajectory_b2_experimental.csv"]))
        if not self.b2_by_fid and (self.optimization_stage == "b2" or (self.opt_by_fid and self.opt_by_fid is not self.b1_by_fid)):
            self.b2_by_fid = self.opt_by_fid
        self.has_stage_split = bool(self.b1_by_fid and self.b2_by_fid and (self.b1_by_fid is not self.b2_by_fid))
        self.cmp_by_fid = self._load_indexed(self._pick_file(["before_after_comparison_B0.csv"]))
        self.verdict_by_fid = self._load_verdicts()
        self.dual_by_fid = self._load_dual_hypotheses()

        fids = sorted(set(self.raw_by_fid) | set(self.opt_by_fid) | set(self.cand_by_fid) | set(self.b1_by_fid) | set(self.b2_by_fid))
        if not fids:
            raise ValueError(f"Không tìm thấy CSV quỹ đạo hợp lệ trong {self.run_dir}")
        self.frame_ids: List[int] = fids
        self.fid_to_pos: Dict[int, int] = {fid: i for i, fid in enumerate(fids)}

        # Shared fixed B0 matrix for raw, old optimized, and candidate
        ref_info = self.ref_manifest.get("reference_frame", {})
        self.ref_fid: Optional[int] = ref_info.get("reference_frame_id") or self.manifest.get("reference_frame_id")
        if self.ref_fid is not None:
            self.ref_fid = int(self.ref_fid)
        if "T_C_B0_matrix_4x4" in ref_info:
            self.T_C_B0 = np.asarray(ref_info["T_C_B0_matrix_4x4"], dtype=np.float64)
        elif self.ref_fid is not None and self.ref_fid in self.raw_by_fid:
            self.T_C_B0 = row_to_T_cam(self.raw_by_fid[self.ref_fid])
        else:
            first_multi = next((fid for fid in fids if self.raw_by_fid.get(fid, {}).get("pose_status") == "DIRECT_MULTI_MARKER"), None)
            self.ref_fid = first_multi
            self.T_C_B0 = row_to_T_cam(self.raw_by_fid[first_multi]) if first_multi is not None else None
        self.T_C_B0_inv = invert_se3(self.T_C_B0) if self.T_C_B0 is not None else None

        self.video_path = self._resolve_video_path()
        self.overlay_path = self._pick_file([
            "MVI_3369_B0_TRUST_V2_overlay.mp4",
            "MVI_3369_B0_TRUST_CAND_overlay.mp4",
            "MVI_3369_B0_DUAL_HYP_CAND_overlay.mp4",
            "MVI_3369_B0_TRANSFER_CAND_overlay.mp4",
            "MVI_3369_B0_CANDIDATE_overlay.mp4",
            "MVI_3369_B0_INITIAL_PEN_FRAME_overlay.mp4",
            "pose_overlay.mp4",
        ])
        _gs = self.run_dir / "configs" / "geometry_session_selfcal.json"
        geom_cfg = self._load_json(_gs if _gs.is_file() else (self.run_dir / "configs" / "geometry.json"))
        lt = geom_cfg.get("layout_transfer", {}) if isinstance(geom_cfg, dict) else {}
        self.geometry_version = str(
            self.ref_manifest.get("geometry_version")
            or (next(iter(self.opt_by_fid.values()), {}).get("geometry_version"))
            or (f"TRANSFER_40_47" if lt else "RPY_24_Face_Compact_D9_BASELINE")
        )
        self.geometry_status = str(
            self.ref_manifest.get("geometry_status")
            or lt.get("status")
            or "FROZEN_BASELINE_NOT_REMEASURED"
        )
        self.candidate_status = str(
            self.ref_manifest.get("candidate_status")
            or ("EXPERIMENTAL_PROVISIONAL" if self.cand_by_fid else "BASELINE")
        )
        self.calibration_status = str(
            self.ref_manifest.get("calibration_status")
            or self.cal.get("calibration_status")
            or "PROVISIONAL_CALIBRATION"
        )
        self.review_fids = sorted(fid for fid in fids if self.is_review_frame(fid))
        self.lost_fids = sorted(fid for fid in fids if self.is_lost_frame(fid))
        self.not_processed_fids = sorted(fid for fid in fids if self.is_not_processed_frame(fid))
        self.large_shift_fids = sorted(fid for fid in fids if self.is_large_shift_frame(fid))
        self.focus_fids = sorted(fid for fid in fids if self.is_focus_frame(fid))

    def _load_json(self, path: Path) -> Dict[str, Any]:
        return json.loads(path.read_text("utf-8")) if path.exists() else {}

    def _pick_file(self, names: List[str]) -> Optional[Path]:
        for name in names:
            p = self.run_dir / name
            if p.exists():
                return p
        return None

    def _load_indexed(self, path: Optional[Path]) -> Dict[int, Dict[str, str]]:
        if path is None or not path.exists():
            return {}
        return {int(r["frame_id"]): r for r in load_csv_dicts(path)}

    def _load_dual_hypotheses(self) -> Dict[int, Dict[str, Any]]:
        p = self._pick_file(["dual_hypotheses.csv"])
        if p is None or not p.exists():
            return {}
        by_fid: Dict[int, Dict[str, Any]] = {}
        for r in load_csv_dicts(p):
            fid = int(r["frame_id"])
            cur = by_fid.setdefault(fid, {})
            cur[str(r.get("mode", "UNKNOWN"))] = r
            if str(r.get("mode")) == "OFFLINE_USES_FUTURE_FRAMES" or "active" not in cur:
                cur["active"] = r
        return by_fid

    def _load_verdicts(self) -> Dict[int, Dict[str, str]]:
        p = self._pick_file(["delivery_audit/review_55_forensic_verdict.csv", "review_55_B0_comparison.csv"])
        if p is not None:
            return {int(r["frame_id"]): r for r in load_csv_dicts(p)}
        src_run = self.ref_manifest.get("source_accuracy_run")
        if src_run:
            sp = Path(src_run) / "delivery_audit" / "review_55_forensic_verdict.csv"
            if sp.exists():
                return {int(r["frame_id"]): r for r in load_csv_dicts(sp)}
        return {}

    def _resolve_video_path(self) -> Optional[Path]:
        for src in (self.ref_manifest.get("source_video"), self.manifest.get("source")):
            if src and Path(src).exists():
                return Path(src)
        return None

    def is_review_frame(self, fid: int) -> bool:
        c = self.cand_by_fid.get(fid) or self.opt_by_fid.get(fid) or {}
        vd = self.verdict_by_fid.get(fid, {})
        fv = c.get("forensic_verdict") or vd.get("forensic_verdict") or "NONE"
        rs = str(c.get("review_status", ""))
        tt = str(c.get("trust_tier", ""))
        return (fv not in ("NONE", "", "LOST")) or (rs == "REVIEW_REQUIRED") or (tt == "REVIEW_REQUIRED_OR_AMBIGUOUS") or (fid in self.verdict_by_fid)

    def is_lost_frame(self, fid: int) -> bool:
        c = self.cand_by_fid.get(fid) or self.opt_by_fid.get(fid) or self.raw_by_fid.get(fid) or {}
        st = str(c.get("pose_status", "TRACKING_LOST"))
        return st != "NOT_PROCESSED" and not is_valid_pose_row(c)

    def is_not_processed_frame(self, fid: int) -> bool:
        c = self.cand_by_fid.get(fid) or self.opt_by_fid.get(fid) or self.raw_by_fid.get(fid) or {}
        return str(c.get("pose_status", "")) == "NOT_PROCESSED" or str(c.get("processed", "")).lower() == "false"

    def is_large_shift_frame(self, fid: int) -> bool:
        for src in (self.b2_by_fid, self.cand_by_fid, self.opt_by_fid):
            r = src.get(fid)
            if r:
                dxyz = _safe_float(r.get("delta_xyz_mm"))
                drot = _safe_float(r.get("delta_rotation_deg"))
                if (math.isfinite(dxyz) and dxyz > 10.0) or (math.isfinite(drot) and drot > 5.0):
                    return True
        r1 = self.b1_by_fid.get(fid) or self.raw_by_fid.get(fid)
        r2 = self.b2_by_fid.get(fid)
        if r1 and r2 and is_valid_pose_row(r1) and is_valid_pose_row(r2):
            t1, t2 = row_to_T_cam(r1), row_to_T_cam(r2)
            dxyz = float(np.linalg.norm(t2[:3, 3] - t1[:3, 3]))
            R_rel = t1[:3, :3].T @ t2[:3, :3]
            drot = math.degrees(math.acos(max(-1.0, min(1.0, 0.5 * (float(np.trace(R_rel)) - 1.0)))))
            if dxyz > 10.0 or drot > 5.0:
                return True
        return False

    def is_focus_frame(self, fid: int) -> bool:
        if self.verdict_by_fid:
            if fid == 589:
                return True
            c = self.cand_by_fid.get(fid) or self.opt_by_fid.get(fid) or {}
            vd = self.verdict_by_fid.get(fid, {})
            fv = c.get("forensic_verdict") or vd.get("forensic_verdict") or ""
            ofv = c.get("old_forensic_verdict") or vd.get("forensic_verdict") or ""
            return "UNRESOLVED" in fv or "UNRESOLVED" in ofv or fv == "OPTIMIZED_LIKELY_WRONG"
        return self.is_review_frame(fid)

    def _extract_row_pose(self, row: Optional[Dict[str, str]], frame_mode: str) -> Dict[str, Any]:
        if not row or not is_valid_pose_row(row):
            return {
                "valid": False,
                "T_cam": None,
                "xyz": (math.nan, math.nan, math.nan),
                "rpy": (math.nan, math.nan, math.nan),
                "quat": (math.nan, math.nan, math.nan, math.nan),
                "tcp": (math.nan, math.nan, math.nan),
                "tip": (math.nan, math.nan, math.nan),
                "reproj": _safe_float(row.get("reprojection_error_px")) if row else math.nan,
            }
        T_cam = row_to_T_cam(row)
        if frame_mode == "B0" and self.T_C_B0_inv is not None:
            T_rel = self.T_C_B0_inv @ T_cam
            quat = tuple(float(v) for v in R_to_quat(T_rel[:3, :3]))
            if "x_B0_mm" in row and math.isfinite(_safe_float(row.get("x_B0_mm"))):
                xyz = tuple(_safe_float(row[k]) for k in ("x_B0_mm", "y_B0_mm", "z_B0_mm"))
                rpy = tuple(_safe_float(row[k]) for k in ("roll_B0_deg", "pitch_B0_deg", "yaw_B0_deg"))
                tcp = tuple(_safe_float(row[k]) for k in ("tcp_x_B0_mm", "tcp_y_B0_mm", "tcp_z_B0_mm"))
                tip = tuple(_safe_float(row[k]) for k in ("tip_x_B0_mm", "tip_y_B0_mm", "tip_z_B0_mm"))
            else:
                b0 = transform_pose_to_B0(T_cam, self.T_C_B0_inv, self.tcp_offset, self.tip_offset)
                xyz = tuple(float(v) for v in b0["xyz_B0_mm"])
                rpy = tuple(float(v) for v in b0["rpy_B0_deg"])
                tcp = tuple(float(v) for v in b0["tcp_B0_mm"])
                tip = tuple(float(v) for v in b0["tip_B0_mm"])
        else:
            quat = tuple(_safe_float(row[k]) for k in ("qx", "qy", "qz", "qw"))
            if not all(math.isfinite(v) for v in quat):
                quat = tuple(float(v) for v in R_to_quat(T_cam[:3, :3]))
            xyz = tuple(_safe_float(row[k]) for k in ("x_mm", "y_mm", "z_mm"))
            rpy = tuple(_safe_float(row[k]) for k in ("roll_deg", "pitch_deg", "yaw_deg"))
            if "tcp_x_cam_mm" in row and math.isfinite(_safe_float(row.get("tcp_x_cam_mm"))):
                tcp = tuple(_safe_float(row[k]) for k in ("tcp_x_cam_mm", "tcp_y_cam_mm", "tcp_z_cam_mm"))
                tip = tuple(_safe_float(row[k]) for k in ("tip_x_cam_mm", "tip_y_cam_mm", "tip_z_cam_mm"))
            else:
                p = T_cam[:3, 3]
                R = T_cam[:3, :3]
                tcp = tuple(float(v) for v in (R @ self.tcp_offset + p))
                tip = tuple(float(v) for v in (R @ self.tip_offset + p))
        return {
            "valid": True,
            "T_cam": T_cam,
            "xyz": xyz,
            "rpy": rpy,
            "quat": quat,
            "tcp": tcp,
            "tip": tip,
            "reproj": _safe_float(row.get("reprojection_error_px")),
        }

    def get_frame_state(self, fid: int, frame_mode: str = "B0") -> Dict[str, Any]:
        rr = self.raw_by_fid.get(fid)
        orow = self.opt_by_fid.get(fid)
        crow = self.cand_by_fid.get(fid)
        b1row = self.b1_by_fid.get(fid)
        b2row = self.b2_by_fid.get(fid)
        base = crow or orow or b1row or b2row or rr or {}
        vd = self.verdict_by_fid.get(fid, {})
        cmp_r = self.cmp_by_fid.get(fid, {})
        return {
            "frame_id": fid,
            "pts": base.get("pts", "?"),
            "time_base": str(base.get("time_base", "")),
            "timestamp_s": _safe_float(base.get("timestamp_s")),
            "pose_status": str(base.get("pose_status", "LOST")),
            "measurement_source": str(base.get("measurement_source", "NONE")),
            "used_marker_ids": str(base.get("used_marker_ids", "NONE")),
            "forensic_verdict": str(base.get("forensic_verdict") or vd.get("forensic_verdict") or "NONE"),
            "resolution_status": str(base.get("resolution_status") or vd.get("resolution_status") or "NONE"),
            "old_forensic_verdict": str(base.get("old_forensic_verdict") or vd.get("forensic_verdict") or "NONE"),
            "review_status": str(base.get("review_status", "RAW")),
            "trust_reason": str(base.get("trust_reason", "")),
            "optimization_stage": str(base.get("optimization_stage") or self.optimization_stage),
            "delta_xyz_mm": _safe_float(base.get("delta_xyz_mm")),
            "delta_rotation_deg": _safe_float(base.get("delta_rotation_deg")),
            "fisher_sigma_z_mm": _safe_float(base.get("fisher_sigma_z_mm") or cmp_r.get("fisher_sigma_z_mm")),
            "raw": self._extract_row_pose(rr, frame_mode),
            "old": self._extract_row_pose(orow, frame_mode),
            "cand": self._extract_row_pose(crow, frame_mode),
            "b1": self._extract_row_pose(b1row, frame_mode),
            "b2": self._extract_row_pose(b2row, frame_mode),
            "evidence_note": str(vd.get("forensic_evidence_note", "")),
        }

    def series(self, which: str, frame_mode: str = "B0") -> Dict[str, np.ndarray]:
        ts, xs, ys, zs, rs, ps, yws = [], [], [], [], [], [], []
        txs, tys, tzs = [], [], []
        src = (
            self.b1_by_fid if which == "b1" else
            self.b2_by_fid if which == "b2" else
            self.cand_by_fid if which == "cand" else
            self.opt_by_fid if which == "old" else
            self.raw_by_fid
        )
        prev_fid: Optional[int] = None
        prev_ref_id: Optional[str] = None
        for fid in self.frame_ids:
            row = src.get(fid)
            base = row or self.raw_by_fid.get(fid) or {}
            cur_ref_id = str(base.get("reference_frame_id", ""))
            ref_changed = (
                frame_mode == "B0"
                and prev_ref_id is not None
                and cur_ref_id not in ("", "None", "NONE")
                and prev_ref_id not in ("", "None", "NONE")
                and cur_ref_id != prev_ref_id
            )
            if (prev_fid is not None and fid - prev_fid > 1) or ref_changed:
                # Break matplotlib lines across missing sparse gaps or differing reference frames.
                ts.append(math.nan); xs.append(math.nan); ys.append(math.nan); zs.append(math.nan)
                rs.append(math.nan); ps.append(math.nan); yws.append(math.nan)
                txs.append(math.nan); tys.append(math.nan); tzs.append(math.nan)
            t_val = _safe_float(base.get("timestamp_s"))
            is_gap_row = str(base.get("pose_status", "")) == "NOT_PROCESSED"
            ext = self._extract_row_pose(row, frame_mode) if not is_gap_row else {
                "xyz": (math.nan, math.nan, math.nan), "rpy": (math.nan, math.nan, math.nan), "tip": (math.nan, math.nan, math.nan)
            }
            ts.append(t_val)
            xs.append(ext["xyz"][0]); ys.append(ext["xyz"][1]); zs.append(ext["xyz"][2])
            rs.append(ext["rpy"][0]); ps.append(ext["rpy"][1]); yws.append(ext["rpy"][2])
            txs.append(ext["tip"][0]); tys.append(ext["tip"][1]); tzs.append(ext["tip"][2])
            prev_fid = fid
            if cur_ref_id not in ("", "None", "NONE"):
                prev_ref_id = cur_ref_id
        return {
            "t": np.asarray(ts, dtype=np.float64),
            "x": np.asarray(xs, dtype=np.float64),
            "y": np.asarray(ys, dtype=np.float64),
            "z": np.asarray(zs, dtype=np.float64),
            "roll": np.asarray(rs, dtype=np.float64),
            "pitch": np.asarray(ps, dtype=np.float64),
            "yaw": np.asarray(yws, dtype=np.float64),
            "tip_x": np.asarray(txs, dtype=np.float64),
            "tip_y": np.asarray(tys, dtype=np.float64),
            "tip_z": np.asarray(tzs, dtype=np.float64),
        }

    def nearest_frame_id(self, requested_fid: int) -> int:
        if requested_fid in self.fid_to_pos:
            return requested_fid
        return min(self.frame_ids, key=lambda f: abs(f - requested_fid))

    def _step_fid_list(self, fid_list: List[int], cur_fid: int, direction: int) -> int:
        if not fid_list:
            return cur_fid
        if direction > 0:
            for f in fid_list:
                if f > cur_fid:
                    return f
            return fid_list[0]
        for f in reversed(fid_list):
            if f < cur_fid:
                return f
        return fid_list[-1]

    def next_review_frame(self, cur_fid: int) -> int:
        return self._step_fid_list(self.review_fids, cur_fid, 1)

    def prev_review_frame(self, cur_fid: int) -> int:
        return self._step_fid_list(self.review_fids, cur_fid, -1)

    def next_lost_frame(self, cur_fid: int) -> int:
        return self._step_fid_list(self.lost_fids, cur_fid, 1)

    def prev_lost_frame(self, cur_fid: int) -> int:
        return self._step_fid_list(self.lost_fids, cur_fid, -1)

    def next_not_processed_frame(self, cur_fid: int) -> int:
        return self._step_fid_list(self.not_processed_fids, cur_fid, 1)

    def prev_not_processed_frame(self, cur_fid: int) -> int:
        return self._step_fid_list(self.not_processed_fids, cur_fid, -1)

    def next_large_shift_frame(self, cur_fid: int) -> int:
        return self._step_fid_list(self.large_shift_fids, cur_fid, 1)

    def prev_large_shift_frame(self, cur_fid: int) -> int:
        return self._step_fid_list(self.large_shift_fids, cur_fid, -1)

    def export_clean_trajectory(self, out_dir: Path, frame_mode: str = "B0", include_experimental: bool = False) -> Dict[str, Path]:
        """Export separated Accepted (intrinsic-only) & Diagnostic CSV/JSONL with units, R=Rz*Ry*Rx, and provenance."""
        out_dir = Path(out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        stamp = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        diag_csv = out_dir / f"exported_diagnostic_{self.run_dir.name}_{frame_mode}_{stamp}.csv"
        diag_jsonl = out_dir / f"exported_diagnostic_{self.run_dir.name}_{frame_mode}_{stamp}.jsonl"
        conf_csv = out_dir / f"exported_accepted_intrinsic_{self.run_dir.name}_{frame_mode}_{stamp}.csv"
        conf_jsonl = out_dir / f"exported_accepted_intrinsic_{self.run_dir.name}_{frame_mode}_{stamp}.jsonl"
        coord_name = f"B0_FIXED_REF_f{self.ref_fid}" if (frame_mode == "B0" and self.T_C_B0_inv is not None) else "CAMERA_FRAME"
        num_pose_keys = (
            "x_mm", "y_mm", "z_mm", "roll_deg", "pitch_deg", "yaw_deg",
            "qx", "qy", "qz", "qw", "tcp_x_mm", "tcp_y_mm", "tcp_z_mm",
            "nominal_tip_x_mm", "nominal_tip_y_mm", "nominal_tip_z_mm",
        )
        diag_rows: List[Dict[str, Any]] = []
        conf_rows: List[Dict[str, Any]] = []
        for fid in self.frame_ids:
            st = self.get_frame_state(fid, frame_mode)
            active = st["cand"] if (include_experimental and self.cand_by_fid and st["cand"]["valid"]) else (
                st["b1"] if (self.b1_by_fid and st["b1"]["valid"] and self.optimization_stage != "b2") else (
                    st["old"] if st["old"]["valid"] else st["raw"]
                )
            )
            src_row = (
                self.cand_by_fid.get(fid) if (include_experimental and fid in self.cand_by_fid)
                else (self.b1_by_fid.get(fid) if (fid in self.b1_by_fid and self.optimization_stage != "b2") else (self.opt_by_fid.get(fid) or self.raw_by_fid.get(fid) or {}))
            )
            tier = str(src_row.get("trust_tier", ""))
            acc_int = bool(src_row.get("accepted_intrinsic", "") in (True, "True", "true", "1", 1))
            trust_reason = str(src_row.get("trust_reason", ""))
            if not tier:
                acc_int = bool(active["valid"]) and st["pose_status"] != "SINGLE_MARKER_AMBIGUOUS" and st["review_status"] != "REVIEW_REQUIRED"
                tier = "ACCEPTED_INTRINSIC" if acc_int else ("REVIEW_REQUIRED_OR_AMBIGUOUS" if active["valid"] else "LOST_OR_NOT_PROCESSED")
                if not trust_reason:
                    trust_reason = "ACCEPTED_INTRINSIC" if acc_int else st["pose_status"]
            x, y, z = active["xyz"]; r, p, yw = active["rpy"]
            qx, qy, qz, qw = active["quat"]; tcx, tcy, tcz = active["tcp"]
            tx, ty, tz = active["tip"]
            rec = {
                "frame_id": fid,
                "pts": st["pts"],
                "time_base": st["time_base"],
                "timestamp_s": st["timestamp_s"],
                "pose_status": st["pose_status"],
                "trust_tier": tier,
                "trust_reason": trust_reason,
                "accepted_intrinsic_only": acc_int,
                "physically_verified": False,
                "optimization_stage": st["optimization_stage"],
                "measurement_source": st["measurement_source"],
                "used_marker_ids": st["used_marker_ids"],
                "coordinate_frame": coord_name,
                "reference_frame_id": self.ref_fid,
                "unit_xyz": "mm",
                "unit_rpy": "deg",
                "rotation_convention": "R=Rz(yaw)*Ry(pitch)*Rx(roll)",
                "x_mm": round(x, 4) if math.isfinite(x) else math.nan,
                "y_mm": round(y, 4) if math.isfinite(y) else math.nan,
                "z_mm": round(z, 4) if math.isfinite(z) else math.nan,
                "roll_deg": round(r, 4) if math.isfinite(r) else math.nan,
                "pitch_deg": round(p, 4) if math.isfinite(p) else math.nan,
                "yaw_deg": round(yw, 4) if math.isfinite(yw) else math.nan,
                "qx": round(qx, 6) if math.isfinite(qx) else math.nan,
                "qy": round(qy, 6) if math.isfinite(qy) else math.nan,
                "qz": round(qz, 6) if math.isfinite(qz) else math.nan,
                "qw": round(qw, 6) if math.isfinite(qw) else math.nan,
                "tcp_x_mm": round(tcx, 4) if math.isfinite(tcx) else math.nan,
                "tcp_y_mm": round(tcy, 4) if math.isfinite(tcy) else math.nan,
                "tcp_z_mm": round(tcz, 4) if math.isfinite(tcz) else math.nan,
                "nominal_tip_x_mm": round(tx, 4) if math.isfinite(tx) else math.nan,
                "nominal_tip_y_mm": round(ty, 4) if math.isfinite(ty) else math.nan,
                "nominal_tip_z_mm": round(tz, 4) if math.isfinite(tz) else math.nan,
                "reprojection_error_px": active["reproj"],
                "fisher_sigma_z_mm": st["fisher_sigma_z_mm"],
                "confidence_policy": "UN_CALIBRATED_HEURISTIC_SCORE_NOT_ACCURACY_PROBABILITY",
            }
            diag_rows.append(rec)
            c_rec = dict(rec)
            if not acc_int:
                for nk in num_pose_keys:
                    c_rec[nk] = math.nan
                c_rec["export_mask_status"] = "MASKED_NOT_ACCEPTED_INTRINSIC"
            else:
                c_rec["export_mask_status"] = "ACCEPTED_INTRINSIC_NOT_PHYSICALLY_VERIFIED"
            conf_rows.append(c_rec)

        def _write_pair(cpath: Path, jpath: Path, rows_list: List[Dict[str, Any]], dataset_role: str) -> None:
            fnames = list(rows_list[0].keys()) if rows_list else ["frame_id", "pts", "timestamp_s"]
            with open(cpath, "w", encoding="utf-8-sig", newline="") as f:
                w = csv.DictWriter(f, fieldnames=fnames)
                w.writeheader()
                w.writerows(rows_list)
            meta_hdr = {
                "_record_type": "EXPORT_SCHEMA_HEADER",
                "dataset_role": dataset_role,
                "run_dir": str(self.run_dir),
                "optimization_stage": self.optimization_stage,
                "optimization_policy": self.optimization_policy,
                "coordinate_frame": coord_name,
                "reference_frame_id": self.ref_fid,
                "unit_xyz": "mm",
                "unit_rpy": "deg",
                "rotation_convention": "R=Rz(yaw)*Ry(pitch)*Rx(roll)",
                "calibration_status": self.calibration_status,
                "geometry_version": self.geometry_version,
                "accepted_intrinsic_note": "Đạt tiêu chí nội tại (chưa hiệu chuẩn vật lý)",
            }
            def _clean_json(obj: Any) -> Any:
                if isinstance(obj, dict): return {k: _clean_json(v) for k, v in obj.items()}
                if isinstance(obj, float): return obj if math.isfinite(obj) else None
                return obj
            with open(jpath, "w", encoding="utf-8") as f:
                f.write(json.dumps(meta_hdr, ensure_ascii=False) + "\n")
                for r_it in rows_list:
                    f.write(json.dumps(_clean_json(r_it), ensure_ascii=False, allow_nan=False) + "\n")

        _write_pair(diag_csv, diag_jsonl, diag_rows, "DIAGNOSTIC_FULL_TIMELINE")
        _write_pair(conf_csv, conf_jsonl, conf_rows, "ACCEPTED_INTRINSIC_ONLY_MASKED")
        return {
            "csv": diag_csv, "jsonl": diag_jsonl,
            "diagnostic_csv": diag_csv, "diagnostic_jsonl": diag_jsonl,
            "confirmed_csv": conf_csv, "confirmed_jsonl": conf_jsonl,
        }

    def save_inspection_note(self, fid: int, frame_mode: str, note: str, annotated_bgr: Optional[np.ndarray]) -> Dict[str, Path]:
        """Write inspection snapshot + user note into dedicated user_inspection_notes/ subfolder without touching source CSVs."""
        notes_dir = self.run_dir / "user_inspection_notes"
        notes_dir.mkdir(parents=True, exist_ok=True)
        stamp = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        img_path = notes_dir / f"inspect_f{fid:04d}_{frame_mode}_{stamp}.png"
        if annotated_bgr is not None:
            ok, buf = cv2.imencode(".png", annotated_bgr)
            if ok:
                buf.tofile(str(img_path))
        st = self.get_frame_state(fid, frame_mode)
        rec = {
            "saved_at": _dt.datetime.now(_dt.timezone.utc).isoformat(),
            "frame_id": fid,
            "pts": st["pts"],
            "timestamp_s": st["timestamp_s"],
            "frame_mode": frame_mode,
            "pose_status": st["pose_status"],
            "forensic_verdict": st["forensic_verdict"],
            "user_note": note,
            "snapshot_png": str(img_path),
        }
        csv_path = notes_dir / "inspection_notes.csv"
        write_hdr = not csv_path.exists()
        with open(csv_path, "a", encoding="utf-8", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rec.keys()))
            if write_hdr:
                w.writeheader()
            w.writerow(rec)
        jsonl_path = notes_dir / "inspection_notes.jsonl"
        with open(jsonl_path, "a", encoding="utf-8") as f:
            f.write(json.dumps(rec, ensure_ascii=False) + "\n")
        return {"image": img_path, "csv": csv_path, "jsonl": jsonl_path}


class _FastPyAVVideoReader:
    """Fast sequential + PTS-seeking video reader using PyAV (avoids cv2 MP4 seek stalls)."""

    def __init__(self, video_path: Path, fid_to_pts: Optional[Dict[int, int]] = None) -> None:
        self.video_path = Path(video_path)
        self.fid_to_pts = fid_to_pts or {}
        self.container = av.open(str(self.video_path))
        self.stream = self.container.streams.video[0]
        self.stream.thread_type = "AUTO"
        self.tb = float(self.stream.time_base) if self.stream.time_base else (1.0 / 30000.0)
        self.fps = float(self.stream.average_rate) if self.stream.average_rate else 30000.0 / 1001.0
        self.decoder = self.container.decode(video=0)
        self.last_fid: Optional[int] = None
        self.last_pts: Optional[int] = None

    def _pts_for_fid(self, fid: int) -> int:
        if fid in self.fid_to_pts:
            return int(self.fid_to_pts[fid])
        if self.fid_to_pts:
            first_fid = next(iter(self.fid_to_pts))
            if len(self.fid_to_pts) >= 2:
                keys = sorted(self.fid_to_pts)[:2]
                step = (self.fid_to_pts[keys[1]] - self.fid_to_pts[keys[0]]) / max(1, keys[1] - keys[0])
                return int(round(self.fid_to_pts[first_fid] + (fid - first_fid) * step))
        return int(round((fid / max(1e-6, self.fps)) / max(1e-9, self.tb)))

    def read_frame(self, fid: int) -> Optional[np.ndarray]:
        target_pts = self._pts_for_fid(fid)
        if self.last_fid is None or fid <= self.last_fid or (fid - self.last_fid) > 45:
            try:
                self.container.seek(max(0, target_pts), stream=self.stream, backward=True, any_frame=False)
                self.decoder = self.container.decode(video=0)
                self.last_fid = None
                self.last_pts = None
            except Exception:
                return None
        try:
            for frame in self.decoder:
                f_pts = int(frame.pts) if frame.pts is not None else target_pts
                if f_pts >= target_pts:
                    self.last_fid = fid
                    self.last_pts = f_pts
                    return frame.to_ndarray(format="bgr24")
        except Exception:
            return None
        return None

    def close(self) -> None:
        if self.container is not None:
            try:
                self.container.close()
            except Exception:
                pass
            self.container = None


def render_comparison_image(
    data: RunInspectorData,
    fid: int,
    frame_mode: str,
    view_mode: str,
    src_bgr: Optional[np.ndarray],
    show_experimental: bool = False,
) -> np.ndarray:
    """Render clean original / overlaid RAW(cyan)-OPT(orange)[-CAND(green EXPERIMENTAL)] canvas."""
    st = data.get_frame_state(fid, frame_mode)
    if src_bgr is None:
        base = np.zeros((540, 960, 3), dtype=np.uint8)
        cv2.putText(base, f"Khong doc duoc video nguon tai frame_id={fid}", (40, 270), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (80, 120, 255), 2)
    else:
        base = src_bgr.copy()

    def _draw_overlay(img: np.ndarray) -> np.ndarray:
        out = img.copy()
        if data.K is None:
            return out
        pts3 = np.array([[0.0, 0.0, 0.0], list(data.tcp_offset), list(data.tip_offset)], dtype=np.float64)
        # Fixed B0 triad reference
        if data.T_C_B0 is not None:
            tri = np.array([[0, 0, 0], [22, 0, 0], [0, 22, 0], [0, 0, 22]], dtype=np.float64)
            rv, _ = cv2.Rodrigues(data.T_C_B0[:3, :3])
            p_b0, _ = cv2.projectPoints(tri, rv, data.T_C_B0[:3, 3].reshape(3, 1), data.K, data.dist)
            p_b0 = np.round(p_b0.reshape(-1, 2)).astype(int)
            for idx, c in ((1, (0, 0, 220)), (2, (0, 200, 0)), (3, (220, 140, 0))):
                cv2.line(out, tuple(p_b0[0]), tuple(p_b0[idx]), c, 2, cv2.LINE_AA)
            cv2.putText(out, f"B0(f{data.ref_fid})", (p_b0[0][0] + 6, p_b0[0][1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 240, 255), 1, cv2.LINE_AA)

        if data.has_stage_split:
            layers = [("raw", (255, 255, 0), 2), ("b2", (0, 140, 255), 2), ("b1", (0, 235, 90), 3)]
        else:
            layers = [("raw", (255, 255, 0), 2), ("old", (0, 140, 255), 2)]
            if show_experimental and data.cand_by_fid:
                layers.append(("cand", (0, 235, 90), 3))
        for name, col, lw in layers:
            Tm = st[name]["T_cam"]
            if Tm is None:
                continue
            rv, _ = cv2.Rodrigues(Tm[:3, :3])
            p2, _ = cv2.projectPoints(pts3, rv, Tm[:3, 3].reshape(3, 1), data.K, data.dist)
            p2 = np.round(p2.reshape(-1, 2)).astype(int)
            cv2.line(out, tuple(p2[0]), tuple(p2[2]), col, lw, cv2.LINE_AA)
            cv2.circle(out, tuple(p2[1]), 4, col, -1)
            cv2.circle(out, tuple(p2[2]), 5, col, -1)
        # Render dual IPPE hypotheses (alternate in magenta, especially when AMBIGUOUS)
        if show_experimental:
            dual_entry = data.dual_by_fid.get(fid, {}).get("active")
            if dual_entry:
                sel = str(dual_entry.get("selected_branch", "")).strip()
                is_amb = str(dual_entry.get("ambiguous", "")).lower() == "true"
                for bi in (0, 1):
                    raw_flat = str(dual_entry.get(f"T_{bi}_flat", "")).strip()
                    if not raw_flat or sel == str(bi):
                        continue
                    try:
                        Tm = np.asarray([float(v) for v in raw_flat.split(";")], dtype=np.float64).reshape(4, 4)
                    except ValueError:
                        continue
                    rv, _ = cv2.Rodrigues(Tm[:3, :3])
                    p2, _ = cv2.projectPoints(pts3, rv, Tm[:3, 3].reshape(3, 1), data.K, data.dist)
                    p2 = np.round(p2.reshape(-1, 2)).astype(int)
                    col_alt = (255, 0, 220)
                    cv2.line(out, tuple(p2[0]), tuple(p2[2]), col_alt, 2, cv2.LINE_AA)
                    cv2.circle(out, tuple(p2[2]), 5, col_alt, 2)
                    lbl_b = f"H{bi}[AMB]" if is_amb else f"ALT_H{bi}"
                    cv2.putText(out, lbl_b, (p2[2][0] + 6, p2[2][1]), cv2.FONT_HERSHEY_SIMPLEX, 0.48, col_alt, 1, cv2.LINE_AA)
        return out

    if src_bgr is None:
        return base

    if view_mode == "orig":
        panel = base
    elif view_mode == "overlay":
        panel = _draw_overlay(base)
    else:
        left = cv2.resize(base, (640, 360))
        right = cv2.resize(_draw_overlay(base), (640, 360))
        cv2.putText(left, "ANH GOC", (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 2)
        cap_txt = (
            "OVERLAY (Cyan=RAW | Xanh=B1 | Cam=B2 [EXP])"
            if data.has_stage_split
            else (
                "OVERLAY (Cyan=RAW | Cam=OLD | Xanh=CAND [EXPERIMENTAL])"
                if (show_experimental and data.cand_by_fid)
                else "OVERLAY (Cyan=RAW | Cam=OPT/B1)"
            )
        )
        cv2.putText(right, cap_txt, (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 180), 2)
        panel = np.hstack([left, right])
    return panel


class ResultInspectorApp:
    """Tkinter interactive inspector for pre-processed VideoPoseXYZ runs."""

    def __init__(self, root: Any, initial_run: Optional[Path] = None) -> None:
        import tkinter as tk
        from tkinter import filedialog, ttk, messagebox
        import matplotlib
        matplotlib.use("TkAgg")
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        from PIL import Image, ImageTk

        self.tk = tk
        self.ttk = ttk
        self.filedialog = filedialog
        self.messagebox = messagebox
        self.Image = Image
        self.ImageTk = ImageTk

        self.root = root
        self.root.title("VideoPose XYZ — Trình kiểm tra kết quả (Chỉ đọc, không xử lý lại)")
        self.root.geometry("1460x920")

        self.data: Optional[RunInspectorData] = None
        self.reader: Optional[_FastPyAVVideoReader] = None
        self.frame_cache: "OrderedDict[int, np.ndarray]" = OrderedDict()
        self.playing = False
        self.cur_fid = 0
        self.photo = None
        self.last_canvas_bgr: Optional[np.ndarray] = None

        self.run_var = tk.StringVar()
        self.run_picker_var = tk.StringVar()
        self.available_runs: List[Dict[str, Any]] = []
        self.frame_mode_var = tk.StringVar(value="B0")
        self.view_mode_var = tk.StringVar(value="split")
        self.show_experimental_var = tk.BooleanVar(value=False)
        self.include_exp_picker_var = tk.BooleanVar(value=False)
        self.goto_var = tk.StringVar(value="60")
        self.note_var = tk.StringVar()
        self.focus_label_var = tk.StringVar(value="Bảng các frame cần kiểm tra (nhấp đúp tới Frame):")
        self.status_var = tk.StringVar(value="Mặc định mở Baseline B0 tại f60; ứng viên EXPERIMENTAL chỉ bật khi chọn rõ.")
        self.telemetry_var = tk.StringVar(value="Chưa nạp dữ liệu.")

        # Top bar 1: quick picker across all processed videos/characters
        picker_bar = ttk.Frame(root, padding=(6, 6, 6, 2))
        picker_bar.pack(fill="x")
        ttk.Label(picker_bar, text="Chọn nhanh Run / Chữ đã xử lý:").pack(side="left", padx=(0, 4))
        self.run_combo = ttk.Combobox(picker_bar, textvariable=self.run_picker_var, state="readonly", width=68)
        self.run_combo.pack(side="left", fill="x", expand=True, padx=4)
        self.run_combo.bind("<<ComboboxSelected>>", self.on_pick_run)
        ttk.Checkbutton(picker_bar, text="Hiện [EXP] trong ds", variable=self.include_exp_picker_var, command=self.refresh_run_list).pack(side="left", padx=4)
        ttk.Button(picker_bar, text="< Run trước", command=lambda: self.step_run(-1)).pack(side="left", padx=2)
        ttk.Button(picker_bar, text="Run sau >", command=lambda: self.step_run(1)).pack(side="left", padx=2)
        ttk.Button(picker_bar, text="Làm mới", command=self.refresh_run_list).pack(side="left", padx=(4, 0))

        # Top bar 2: manual open, coordinate frame & image layout
        top = ttk.Frame(root, padding=(6, 2, 6, 6))
        top.pack(fill="x")
        ttk.Button(top, text="Mở Run Baseline…", command=self.choose_run).pack(side="left", padx=3)
        ttk.Button(top, text="Mở EXPERIMENTAL…", command=self.open_experimental_run).pack(side="left", padx=3)
        ttk.Button(top, text="Mở Transfer 40/47 [EXP]", command=self.open_transfer_experimental_run).pack(side="left", padx=3)
        ttk.Button(top, text="Mở Trust+RT [EXP]", command=self.open_trust_experimental_run).pack(side="left", padx=3)
        ttk.Button(top, text="Mở Realtime", command=self.open_latest_realtime_run).pack(side="left", padx=3)
        ttk.Entry(top, textvariable=self.run_var, width=28).pack(side="left", padx=4)
        ttk.Label(top, text="Hệ tọa độ:").pack(side="left", padx=(6, 2))
        ttk.Radiobutton(top, text="B0 (mặc định)", variable=self.frame_mode_var, value="B0", command=self.on_mode_change).pack(side="left")
        ttk.Radiobutton(top, text="Camera", variable=self.frame_mode_var, value="camera", command=self.on_mode_change).pack(side="left", padx=(0, 6))
        ttk.Checkbutton(top, text="Hiện EXPERIMENTAL", variable=self.show_experimental_var, command=self.on_mode_change).pack(side="left", padx=(0, 6))
        ttk.Label(top, text="Ảnh:").pack(side="left")
        for lbl, val in (("Song song", "split"), ("Overlay", "overlay"), ("Ảnh gốc", "orig")):
            ttk.Radiobutton(top, text=lbl, variable=self.view_mode_var, value=val, command=self.refresh_frame_only).pack(side="left")

        # Main split: left (video + controls + telemetry + focus table), right (charts)
        body = ttk.Frame(root, padding=6)
        body.pack(fill="both", expand=True)
        left = ttk.Frame(body)
        left.pack(side="left", fill="both", expand=True)
        right = ttk.Frame(body)
        right.pack(side="right", fill="both", expand=True)

        self.video_lbl = ttk.Label(left, anchor="center")
        self.video_lbl.pack(fill="x", pady=4)
        self.video_lbl.bind("<Destroy>", lambda _e: self.reader.close() if self.reader is not None else None)

        # Navigation & slider
        nav = ttk.Frame(left)
        nav.pack(fill="x", pady=2)
        self.play_btn = ttk.Button(nav, text="Play", command=self.toggle_play)
        self.play_btn.pack(side="left", padx=2)
        ttk.Button(nav, text="< Frame", command=lambda: self.step_pos(-1)).pack(side="left", padx=2)
        ttk.Button(nav, text="Frame >", command=lambda: self.step_pos(1)).pack(side="left", padx=2)
        ttk.Label(nav, text="Frame ID:").pack(side="left", padx=(6, 2))
        ent = ttk.Entry(nav, textvariable=self.goto_var, width=6)
        ent.pack(side="left")
        ent.bind("<Return>", lambda _e: self.goto_frame_id())
        ttk.Button(nav, text="Đi tới", command=self.goto_frame_id).pack(side="left", padx=2)
        ttk.Button(nav, text="<< REVIEW", command=lambda: self.jump_review(-1)).pack(side="left", padx=(6, 1))
        ttk.Button(nav, text="REVIEW >>", command=lambda: self.jump_review(1)).pack(side="left", padx=1)
        ttk.Button(nav, text="<< LOST", command=lambda: self.jump_lost(-1)).pack(side="left", padx=(4, 1))
        ttk.Button(nav, text="LOST >>", command=lambda: self.jump_lost(1)).pack(side="left", padx=1)
        ttk.Button(nav, text="<< NOT_PROC", command=lambda: self.jump_not_processed(-1)).pack(side="left", padx=(4, 1))
        ttk.Button(nav, text="NOT_PROC >>", command=lambda: self.jump_not_processed(1)).pack(side="left", padx=1)
        ttk.Button(nav, text="<< SHIFT", command=lambda: self.jump_large_shift(-1)).pack(side="left", padx=(4, 1))
        ttk.Button(nav, text="SHIFT >>", command=lambda: self.jump_large_shift(1)).pack(side="left", padx=1)

        self.slider_var = tk.IntVar(value=0)
        self.slider = ttk.Scale(left, from_=0, to=10, orient="horizontal", variable=self.slider_var, command=self.on_slider)
        self.slider.pack(fill="x", pady=3)

        ttk.Label(left, textvariable=self.telemetry_var, font=("Consolas", 9), justify="left", wraplength=760).pack(fill="x", pady=3)

        # Focus table (25 UNRESOLVED + f589 or REVIEW_REQUIRED on newer runs)
        ttk.Label(left, textvariable=self.focus_label_var).pack(anchor="w")
        cols = ("fid", "t", "verdict", "ids", "raw_z", "old_z", "cand_z")
        self.tree = ttk.Treeview(left, columns=cols, show="headings", height=7)
        for c, w in zip(cols, (55, 70, 210, 85, 75, 75, 75)):
            self.tree.heading(c, text=c)
            self.tree.column(c, width=w, anchor="center")
        self.tree.pack(fill="x", pady=3)
        self.tree.bind("<Double-1>", self.on_tree_select)

        # Notes & clean export bar
        note_bar = ttk.Frame(left)
        note_bar.pack(fill="x", pady=3)
        ttk.Label(note_bar, text="Ghi chú kiểm tra:").pack(side="left")
        ttk.Entry(note_bar, textvariable=self.note_var, width=40).pack(side="left", padx=4)
        ttk.Button(note_bar, text="Lưu ảnh & ghi chú", command=self.save_note).pack(side="left", padx=3)
        ttk.Button(note_bar, text="Mở ảnh gốc frame", command=self.open_original_frame_popup).pack(side="left", padx=3)
        ttk.Button(note_bar, text="Xuất CSV / JSONL", command=self.export_data).pack(side="left", padx=3)
        ttk.Button(note_bar, text="Mô phỏng 3D (Excel/CSV)", command=self.open_simulator).pack(side="left", padx=3)
        ttk.Label(left, textvariable=self.status_var, foreground="#0b5394", wraplength=760).pack(anchor="w")

        # Right matplotlib charts (XYZ/RPY time series + 3D trajectory)
        self.fig = Figure(figsize=(6.4, 8.2), dpi=100, layout="constrained")
        gs = self.fig.add_gridspec(4, 2, height_ratios=[1, 1, 1, 1.45])
        self.ts_axes = [self.fig.add_subplot(gs[r, c]) for r in range(3) for c in range(2)]
        self.ax3d = self.fig.add_subplot(gs[3, :], projection="3d")
        self.cursor_lines: List[Any] = []
        self.cur_pt3d_base = None
        self.cur_pt3d_tip = None
        self.canvas = FigureCanvasTkAgg(self.fig, master=right)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)

        self.refresh_run_list()
        default_run = initial_run or self._find_default_run()
        if default_run is not None and default_run.exists():
            self.load_run(default_run)
        self._tick_after_id = self.root.after(40, self._tick)
        self.root.bind("<Destroy>", self._on_root_destroy, add="+")

    def _on_root_destroy(self, event: Any) -> None:
        if event.widget is self.root and getattr(self, "_tick_after_id", None) is not None:
            try:
                self.root.after_cancel(self._tick_after_id)
            except Exception:
                pass
            self._tick_after_id = None

    def refresh_run_list(self) -> None:
        inc_exp = bool(self.include_exp_picker_var.get()) if hasattr(self, "include_exp_picker_var") else False
        self.available_runs = discover_available_runs(include_experimental=inc_exp)
        labels = [e["label"] for e in self.available_runs]
        self.run_combo.configure(values=labels)
        if self.data is not None:
            cur_res = self.data.run_dir.resolve()
            match = next((e["label"] for e in self.available_runs if e["path"].resolve() == cur_res), None)
            if match:
                self.run_picker_var.set(match)

    def on_pick_run(self, _event: Any = None) -> None:
        sel_lbl = self.run_picker_var.get()
        for e in self.available_runs:
            if e["label"] == sel_lbl:
                self.show_experimental_var.set(bool(e.get("experimental", False)))
                self.load_run(e["path"])
                return

    def step_run(self, delta: int) -> None:
        if not self.available_runs:
            return
        cur_idx = next((i for i, e in enumerate(self.available_runs) if e["label"] == self.run_picker_var.get()), 0)
        nxt = (cur_idx + delta) % len(self.available_runs)
        self.run_picker_var.set(self.available_runs[nxt]["label"])
        self.on_pick_run()

    def _find_default_run(self) -> Optional[Path]:
        for e in discover_available_runs(include_experimental=False):
            if e.get("path") and e["path"].exists():
                return e["path"]
        return None

    def open_experimental_run(self) -> None:
        exp_runs = [e for e in discover_available_runs(include_experimental=True) if e.get("experimental")]
        exp_dir = exp_runs[0]["path"] if exp_runs else Path("")
        if not exp_dir or not exp_dir.exists():
            folder = self.filedialog.askdirectory(title="Chọn thư mục ứng viên EXPERIMENTAL")
            if not folder:
                return
            exp_dir = Path(folder)
        self.show_experimental_var.set(True)
        self.load_run(exp_dir)

    def open_transfer_experimental_run(self) -> None:
        exp_runs = [
            e for e in discover_available_runs(include_experimental=True)
            if e.get("experimental") and (
                "TRANSFER" in str(e.get("ref_manifest", {}).get("geometry_version", ""))
                or (e["path"] / "dual_hypotheses.csv").exists()
            ) and "TRUST" not in e["path"].name
        ]
        # Prefer dual-hypothesis candidate with dual_hypotheses.csv present
        exp_runs.sort(key=lambda e: (not (e["path"] / "dual_hypotheses.csv").exists(), e["path"].name))
        exp_dir = exp_runs[0]["path"] if exp_runs else Path("")
        if not exp_dir or not exp_dir.exists():
            folder = self.filedialog.askdirectory(title="Chọn thư mục Transfer 40/47 EXPERIMENTAL")
            if not folder:
                return
            exp_dir = Path(folder)
        self.show_experimental_var.set(True)
        self.load_run(exp_dir)

    def open_trust_experimental_run(self) -> None:
        exp_runs = [
            e for e in discover_available_runs(include_experimental=True)
            if e.get("experimental") and (
                e["path"] / "trajectory_confirmed.csv"
            ).exists() or "TRUST" in e["path"].name
        ]
        # Prefer newest TRUST_V2 / manifest-verified trust run
        exp_runs.sort(key=lambda e: ("V2" not in e["path"].name, e["path"].name))
        exp_dir = exp_runs[0]["path"] if exp_runs else Path("")
        if not exp_dir or not exp_dir.exists():
            folder = self.filedialog.askdirectory(title="Chọn thư mục Trust-Separated EXPERIMENTAL")
            if not folder:
                return
            exp_dir = Path(folder)
        self.show_experimental_var.set(True)
        self.load_run(exp_dir)

    def open_latest_realtime_run(self) -> None:
        rt_runs = [e for e in discover_available_runs(include_experimental=False) if e.get("mode") == "realtime"]
        rt_dir = rt_runs[0]["path"] if rt_runs else Path("")
        if not rt_dir or not rt_dir.exists():
            folder = self.filedialog.askdirectory(title="Chọn thư mục run Realtime")
            if not folder:
                return
            rt_dir = Path(folder)
        self.show_experimental_var.set(False)
        self.load_run(rt_dir)

    def choose_run(self) -> None:
        folder = self.filedialog.askdirectory(title="Chọn thư mục run đã xử lý (VideoPoseXYZ)")
        if folder:
            self.load_run(Path(folder))

    def load_run(self, run_dir: Path) -> None:
        self.playing = False
        self.play_btn.config(text="Play")
        if self.reader is not None:
            self.reader.close()
            self.reader = None
        self.frame_cache.clear()
        self.data = RunInspectorData(run_dir)
        self.run_var.set(str(run_dir))
        self.refresh_run_list()
        if self.data.verdict_by_fid:
            self.focus_label_var.set("Bảng 25 trường hợp UNRESOLVED + f589 [CAND EXPERIMENTAL chưa thay baseline] (nhấp đúp tới Frame):")
        else:
            self.focus_label_var.set(f"Bảng {len(self.data.focus_fids)} frame REVIEW_REQUIRED (chênh lệch >10mm hoặc >5° — nhấp đúp tới Frame):")
        if self.data.video_path is not None:
            fid_pts = {}
            for fid in self.data.frame_ids:
                r = self.data.raw_by_fid.get(fid) or self.data.opt_by_fid.get(fid) or {}
                try:
                    if str(r.get("pts", "")).strip() not in ("", "None"):
                        fid_pts[fid] = int(float(r["pts"]))
                except (TypeError, ValueError):
                    pass
            self.reader = _FastPyAVVideoReader(self.data.video_path, fid_to_pts=fid_pts)
        self.slider.configure(from_=0, to=max(0, len(self.data.frame_ids) - 1))
        self._populate_focus_table()
        self._rebuild_charts()
        init_fid = self.data.ref_fid if (self.data.ref_fid in self.data.fid_to_pos) else self.data.frame_ids[0]
        self.set_frame_id(init_fid)
        self.status_var.set(
            f"Đã nạp {len(self.data.frame_ids)} frame từ {run_dir.name} | "
            f"Geom={self.data.geometry_version} ({self.data.geometry_status}) | {self.data.candidate_status} / {self.data.calibration_status} | "
            f"Hệ={self.frame_mode_var.get()} | ref=f{self.data.ref_fid} | Tip 88mm (lông {self.data.bristle_mm:g}mm) | Review={len(self.data.review_fids)}."
        )

    def _populate_focus_table(self) -> None:
        self.tree.delete(*self.tree.get_children())
        if not self.data:
            return
        mode = self.frame_mode_var.get()
        show_exp = bool(self.show_experimental_var.get())
        for fid in self.data.focus_fids:
            st = self.data.get_frame_state(fid, mode)
            rz = f"{st['raw']['xyz'][2]:.1f}" if st["raw"]["valid"] else "nan"
            oz = f"{st['old']['xyz'][2]:.1f}" if st["old"]["valid"] else "nan"
            cz = f"{st['cand']['xyz'][2]:.1f} [EXP]" if (show_exp and st["cand"]["valid"]) else "-"
            v_lbl = st["forensic_verdict"]
            if v_lbl == "NONE":
                dxyz = st.get("delta_xyz_mm", math.nan)
                drot = st.get("delta_rotation_deg", math.nan)
                if math.isfinite(dxyz) and math.isfinite(drot):
                    v_lbl = f"{st.get('review_status', 'REVIEW')} ({dxyz:.1f}mm / {drot:.1f}°)"
                else:
                    v_lbl = st.get("review_status", "REVIEW")
            elif "UNRESOLVED" in st["resolution_status"] and "UNRESOLVED" not in v_lbl:
                v_lbl = f"UNRESOLVED ({v_lbl})"
            self.tree.insert("", "end", iid=str(fid), values=(fid, f"{st['timestamp_s']:.3f}", v_lbl, st["used_marker_ids"], rz, oz, cz))

    def _rebuild_charts(self) -> None:
        if not self.data:
            return
        mode = self.frame_mode_var.get()
        show_exp = bool(self.show_experimental_var.get())
        s_raw = self.data.series("raw", mode)
        s_old = self.data.series("old", mode)
        s_cand = self.data.series("cand", mode) if (show_exp and self.data.cand_by_fid) else None
        s_b1 = self.data.series("b1", mode) if self.data.has_stage_split else None
        s_b2 = self.data.series("b2", mode) if self.data.has_stage_split else None
        keys = [("x", f"X_{mode} (mm)"), ("roll", "Roll (deg)"), ("y", f"Y_{mode} (mm)"), ("pitch", "Pitch (deg)"), ("z", f"Z_{mode} (mm)"), ("yaw", "Yaw (deg)")]
        self.cursor_lines = []
        for ax, (k, yl) in zip(self.ts_axes, keys):
            ax.clear()
            ax.plot(s_raw["t"], s_raw[k], lw=0.7, color="#888888", label="Raw")
            if self.data.has_stage_split and s_b1 is not None and s_b2 is not None:
                ax.plot(s_b1["t"], s_b1[k], lw=1.0, color="#15803d", label="B1 (Default)")
                ax.plot(s_b2["t"], s_b2[k], lw=0.9, color="#d97706", alpha=0.85, label="B2 [EXPERIMENTAL]")
            else:
                ax.plot(s_old["t"], s_old[k], lw=0.9, color="#d97706", alpha=0.85, label="Old Opt" if s_cand else "Optimized")
                if s_cand is not None:
                    ax.plot(s_cand["t"], s_cand[k], lw=1.1, color="#15803d", label="Cand [EXPERIMENTAL]")
            ax.set_ylabel(yl, fontsize=8)
            ax.tick_params(labelsize=7)
            ax.grid(alpha=0.2)
            cur_ln = ax.axvline(0.0, color="#dc2626", lw=1.1, ls="--")
            self.cursor_lines.append(cur_ln)
        self.ts_axes[0].legend(fontsize=6.5, ncol=3, loc="upper right")

        self.ax3d.clear()
        main_s = s_cand if s_cand is not None else (s_b1 if (s_b1 is not None and self.data.optimization_stage != "b2") else s_old)
        self.ax3d.plot(main_s["x"], main_s["y"], main_s["z"], lw=1.1, color="#15803d", label="Base")
        self.ax3d.plot(main_s["tip_x"], main_s["tip_y"], main_s["tip_z"], lw=1.0, color="#dc2626", label="NomTip(-88)")
        self.cur_pt3d_base = self.ax3d.scatter([0], [0], [0], s=55, color="#0ea5e9", marker="o")
        self.cur_pt3d_tip = self.ax3d.scatter([0], [0], [0], s=55, color="#f97316", marker="^")
        self.ax3d.set_xlabel(f"X_{mode}", fontsize=7)
        self.ax3d.set_ylabel(f"Y_{mode}", fontsize=7)
        self.ax3d.set_zlabel(f"Z_{mode}", fontsize=7)
        self.ax3d.set_title(f"Quỹ đạo 3D ({mode}: Base + NomTip {-self.data.tip_offset[2]:g}mm)", fontsize=8)
        self.ax3d.tick_params(labelsize=6.5)
        self.ax3d.legend(fontsize=7, loc="upper left")
        self.canvas.draw_idle()

    def _read_video_frame(self, fid: int) -> Optional[np.ndarray]:
        if fid in self.frame_cache:
            self.frame_cache.move_to_end(fid)
            return self.frame_cache[fid]
        if self.reader is None:
            return None
        img = self.reader.read_frame(fid)
        if img is None:
            return None
        if len(self.frame_cache) >= 96:
            self.frame_cache.popitem(last=False)
        self.frame_cache[fid] = img
        return img

    def on_mode_change(self) -> None:
        if not self.data:
            return
        self._populate_focus_table()
        self._rebuild_charts()
        self.set_frame_id(self.cur_fid)

    def refresh_frame_only(self) -> None:
        if self.data:
            self.set_frame_id(self.cur_fid)

    def on_slider(self, _val: Any) -> None:
        if not self.data:
            return
        pos = max(0, min(len(self.data.frame_ids) - 1, int(round(float(self.slider_var.get())))))
        fid = self.data.frame_ids[pos]
        if fid != self.cur_fid:
            self.set_frame_id(fid, from_slider=True)

    def step_pos(self, delta: int) -> None:
        if not self.data:
            return
        pos = self.data.fid_to_pos.get(self.cur_fid, 0) + delta
        pos = max(0, min(len(self.data.frame_ids) - 1, pos))
        self.set_frame_id(self.data.frame_ids[pos])

    def goto_frame_id(self) -> None:
        if not self.data:
            return
        try:
            req = int(self.goto_var.get().strip())
        except ValueError:
            return
        self.set_frame_id(self.data.nearest_frame_id(req))

    def jump_review(self, direction: int) -> None:
        if not self.data:
            return
        nxt = self.data.next_review_frame(self.cur_fid) if direction > 0 else self.data.prev_review_frame(self.cur_fid)
        if nxt == self.cur_fid and not self.data.review_fids:
            self.status_var.set("Không có frame REVIEW_REQUIRED trong run này.")
            return
        self.set_frame_id(nxt)

    def jump_lost(self, direction: int) -> None:
        if not self.data:
            return
        if not self.data.lost_fids:
            self.status_var.set("Không có frame TRACKING_LOST trong run này.")
            return
        nxt = self.data.next_lost_frame(self.cur_fid) if direction > 0 else self.data.prev_lost_frame(self.cur_fid)
        self.set_frame_id(nxt)

    def jump_not_processed(self, direction: int) -> None:
        if not self.data:
            return
        if not self.data.not_processed_fids:
            self.status_var.set("Run này không có frame NOT_PROCESSED (xử lý đủ mọi frame).")
            return
        nxt = self.data.next_not_processed_frame(self.cur_fid) if direction > 0 else self.data.prev_not_processed_frame(self.cur_fid)
        self.set_frame_id(nxt)

    def jump_large_shift(self, direction: int) -> None:
        if not self.data:
            return
        if not self.data.large_shift_fids:
            self.status_var.set("Run này không có frame chênh lệch lớn (>10mm hoặc >5°).")
            return
        nxt = self.data.next_large_shift_frame(self.cur_fid) if direction > 0 else self.data.prev_large_shift_frame(self.cur_fid)
        self.set_frame_id(nxt)

    def on_tree_select(self, _event: Any) -> None:
        sel = self.tree.selection()
        if sel:
            self.set_frame_id(int(sel[0]))

    def toggle_play(self) -> None:
        self.playing = not self.playing
        self.play_btn.config(text="Pause" if self.playing else "Play")

    def _tick(self) -> None:
        if self.playing and self.data:
            pos = self.data.fid_to_pos.get(self.cur_fid, 0)
            if pos + 1 < len(self.data.frame_ids):
                self.set_frame_id(self.data.frame_ids[pos + 1])
            else:
                self.playing = False
                self.play_btn.config(text="Play")
        try:
            if self.root.winfo_exists():
                self._tick_after_id = self.root.after(40, self._tick)
        except Exception:
            pass

    def set_frame_id(self, fid: int, from_slider: bool = False) -> None:
        if not self.data:
            return
        self.cur_fid = fid
        self.goto_var.set(str(fid))
        if not from_slider:
            self.slider_var.set(self.data.fid_to_pos.get(fid, 0))
        mode = self.frame_mode_var.get()
        st = self.data.get_frame_state(fid, mode)
        src_bgr = self._read_video_frame(fid)
        show_exp = bool(self.show_experimental_var.get())
        canvas_bgr = render_comparison_image(self.data, fid, mode, self.view_mode_var.get(), src_bgr, show_experimental=show_exp)
        self.last_canvas_bgr = canvas_bgr
        rgb = cv2.cvtColor(canvas_bgr, cv2.COLOR_BGR2RGB)
        im = self.Image.fromarray(rgb)
        im.thumbnail((780, 410))
        self.photo = self.ImageTk.PhotoImage(im)
        self.video_lbl.config(image=self.photo)

        # Telemetry text (explicit NaN on missing; never carries previous frame pose)
        def _fmt_pose(label: str, d: Dict[str, Any]) -> str:
            if not d["valid"]:
                return f"{label}: NaN / LOST (chưa có đo đạc; không giữ số frame trước)"
            x, y, z = d["xyz"]; r, p, yw = d["rpy"]; tx, ty, tz = d["tip"]
            return f"{label}: Base=({x:+.1f},{y:+.1f},{z:+.1f})mm RPY=({r:+.1f},{p:+.1f},{yw:+.1f})deg NomTip88=({tx:+.1f},{ty:+.1f},{tz:+.1f}) rep={d['reproj']:.2f}px"

        t_s = st["timestamp_s"]
        is_unres = "UNRESOLVED" in st["forensic_verdict"] or "UNRESOLVED" in st["resolution_status"]
        unres_tag = " [UNRESOLVED]" if is_unres else ""
        src_row = self.data.cand_by_fid.get(fid) or self.data.opt_by_fid.get(fid) or self.data.raw_by_fid.get(fid) or {}
        tier_str = str(src_row.get("trust_tier", ""))
        tr_reason = str(src_row.get("trust_reason", ""))
        reason_part = f" [{tr_reason}]" if tr_reason and tr_reason != tier_str else ""
        if tier_str == "ACCEPTED_INTRINSIC":
            conf_str = f" | Trust=ACCEPTED_INTRINSIC (Đạt tiêu chí nội tại - chưa hiệu chuẩn vật lý){reason_part}"
        elif tier_str == "REVIEW_REQUIRED_OR_AMBIGUOUS":
            conf_str = f" | Trust=REVIEW_REQUIRED_OR_AMBIGUOUS (Chưa đạt tiêu chí nội tại){reason_part}"
        elif tier_str:
            conf_str = f" | Trust={tier_str}{reason_part}"
        else:
            conf_str = ""
        perf = self.data.manifest.get("performance", {})
        if perf:
            fps_act = perf.get("active_loop_fps") or perf.get("processed_fps_wall")
            pw = perf.get("processing_wall_ms", {})
            ws = self.data.manifest.get("writer_stats", perf.get("writer", {}))
            p50 = pw.get("p50", pw.get("median"))
            p95 = pw.get("p95")
            p99 = pw.get("p99")
            lat_str = f" P50/95/99={p50:.1f}/{p95:.1f}/{p99 if p99 is not None else p95:.1f}ms" if (p50 is not None and p95 is not None) else ""
            w_str = f" Writer={ws.get('poses_written','?')}/{ws.get('poses_produced','?')}({self.data.manifest.get('status','?')})" if ws else ""
            rt_str = (
                f" | RT: loop={fps_act:.2f}fps wall={perf.get('processed_fps_wall', 0.0):.2f}fps{lat_str}"
                f" proc={self.data.manifest.get('processed_frames', '?')} skip(NOT_PROCESSED)={self.data.manifest.get('not_processed_frames', len(self.data.manifest.get('dropped_frame_ids', [])))}"
                f" rev={len(self.data.manifest.get('review_required_frames', []))}{w_str}"
            ) if fps_act else ""
        else:
            tc_off = self.data.ref_manifest.get("trust_counts_offline", {})
            rt_str = f" | TrustCounts: acc_int={tc_off.get('accepted_intrinsic','?')} num={tc_off.get('has_numerical_pose','?')} rev={tc_off.get('review_or_ambiguous','?')}" if tc_off else ""
        tc_all = self.data.manifest.get("trust_tier_counts", {})
        tc_off2 = self.data.ref_manifest.get("trust_counts_offline", {})
        src_tot = int(self.data.manifest.get("source_frames", len(self.data.frame_ids)) or len(self.data.frame_ids))
        row_pool = list((self.data.opt_by_fid or self.data.raw_by_fid).values())
        has_acc_col = any("accepted_intrinsic" in r for r in row_pool)
        if tc_all.get("accepted_intrinsic") is not None or tc_off2.get("accepted_intrinsic") is not None or has_acc_col:
            acc_tot = int(tc_all.get("accepted_intrinsic") if tc_all.get("accepted_intrinsic") is not None else (
                tc_off2.get("accepted_intrinsic") if tc_off2.get("accepted_intrinsic") is not None
                else sum(bool(r.get("accepted_intrinsic") in (True, "True", "true", "1", 1)) for r in row_pool)
            ))
            num_tot = int(tc_all.get("has_numerical_pose") if tc_all.get("has_numerical_pose") is not None else (
                tc_off2.get("has_numerical_pose") if tc_off2.get("has_numerical_pose") is not None
                else sum(is_valid_pose_row(r) for r in row_pool)
            ))
            cov_str = f" | Acc: {acc_tot}/{src_tot} nguồn ({100.0*acc_tot/max(1,src_tot):.1f}%), {acc_tot}/{num_tot} có pose ({100.0*acc_tot/max(1,num_tot):.1f}%)"
        else:
            cov_str = ""
        vid_name = Path(str(self.data.manifest.get("source", self.data.run_dir.name))).name
        lines = [
            f"Frame {fid} | Video={vid_name} | PTS={st['pts']} | t={t_s:.4f}s | {st['pose_status']} ({st['measurement_source']}) | IDs={st['used_marker_ids']} | sigZ(px=1.5 only)={st['fisher_sigma_z_mm']:.1f}mm{conf_str}",
            f"OptStage={st['optimization_stage'].upper()} ({self.data.manifest.get('mode','?')}/{self.data.manifest.get('detector','?')}) | Geom={self.data.geometry_version} [{self.data.candidate_status}/{self.data.calibration_status}]{cov_str} | Forensic={st['forensic_verdict']}{unres_tag} | He={mode} | reference_frame_id=f{self.data.ref_fid} | Tip [0,0,-88]mm (nominal, chưa phải mực thực, lông {self.data.bristle_mm:g}mm){rt_str}",
            _fmt_pose("RAW ", st["raw"]),
        ]
        if self.data.has_stage_split:
            lines.append(_fmt_pose("B1  ", st["b1"]))
            lines.append(_fmt_pose("B2 [EXP]", st["b2"]))
        else:
            lines.append(_fmt_pose("BASE" if not show_exp else "OLD ", st["old"]))
            if show_exp and self.data.cand_by_fid:
                lines.append(_fmt_pose("CAND [EXPERIMENTAL]", st["cand"]))
        dual_a = self.data.dual_by_fid.get(fid, {}).get("active")
        if dual_a:
            is_amb = str(dual_a.get("ambiguous", "")).lower() == "true"
            amb_str = " [AMBIGUOUS/REVIEW_REQUIRED]" if is_amb else ""
            sel_str = f"b{dual_a.get('selected_branch')}" if str(dual_a.get("selected_branch", "")).strip() != "" else "NONE"
            lines.append(
                f"IPPE 2-nghiem ID{dual_a.get('marker_id')}{amb_str}: "
                f"b0(rep={dual_a.get('branch_0_reproj_px')}px,z={dual_a.get('branch_0_z_mm')}mm,sc={dual_a.get('branch_0_score')}) | "
                f"b1(rep={dual_a.get('branch_1_reproj_px')}px,z={dual_a.get('branch_1_z_mm')}mm,sc={dual_a.get('branch_1_score')}) | "
                f"sel={sel_str} margin={dual_a.get('score_margin')} ({dual_a.get('reason')})"
            )
        self.telemetry_var.set("\n".join(lines))

        # Update matplotlib cursors cleanly
        for ln in self.cursor_lines:
            ln.set_xdata([t_s, t_s])
        active = st["cand"] if (show_exp and self.data.cand_by_fid and st["cand"]["valid"]) else st["old"]
        if self.cur_pt3d_base is not None and self.cur_pt3d_tip is not None:
            if active["valid"]:
                bx, by, bz = active["xyz"]
                tx, ty, tz = active["tip"]
                self.cur_pt3d_base._offsets3d = (np.array([bx]), np.array([by]), np.array([bz]))
                self.cur_pt3d_tip._offsets3d = (np.array([tx]), np.array([ty]), np.array([tz]))
            else:
                self.cur_pt3d_base._offsets3d = (np.array([math.nan]), np.array([math.nan]), np.array([math.nan]))
                self.cur_pt3d_tip._offsets3d = (np.array([math.nan]), np.array([math.nan]), np.array([math.nan]))
        self.canvas.draw_idle()

    def save_note(self) -> None:
        if not self.data:
            return
        res = self.data.save_inspection_note(self.cur_fid, self.frame_mode_var.get(), self.note_var.get().strip(), self.last_canvas_bgr)
        self.status_var.set(f"Đã lưu ảnh & ghi chú f{self.cur_fid} vào {res['image'].name} và inspection_notes.csv (không sửa dữ liệu gốc).")

    def open_original_frame_popup(self) -> None:
        if not self.data:
            return
        src_bgr = self._read_video_frame(self.cur_fid)
        if src_bgr is None:
            self.status_var.set(f"Không đọc được ảnh gốc frame {self.cur_fid} (kiểm tra đường dẫn video nguồn).")
            return
        notes_dir = self.data.run_dir / "user_inspection_notes"
        notes_dir.mkdir(parents=True, exist_ok=True)
        raw_png = notes_dir / f"original_f{self.cur_fid:04d}.png"
        ok, buf = cv2.imencode(".png", src_bgr)
        if ok:
            buf.tofile(str(raw_png))
        win = self.tk.Toplevel(self.root)
        win.title(f"Ảnh gốc Video nguồn — Frame {self.cur_fid}")
        rgb = cv2.cvtColor(src_bgr, cv2.COLOR_BGR2RGB)
        im = self.Image.fromarray(rgb)
        im.thumbnail((1280, 720))
        ph = self.ImageTk.PhotoImage(im)
        lbl = self.ttk.Label(win, image=ph)
        lbl.image = ph
        lbl.pack(padx=6, pady=6)
        self.ttk.Label(win, text=f"Frame gốc f{self.cur_fid} (đã lưu PNG riêng tại: {raw_png})").pack(pady=(0, 6))
        self.status_var.set(f"Đã mở ảnh gốc f{self.cur_fid} và lưu tại {raw_png.name}.")

    def open_simulator(self) -> None:
        if not self.data:
            return
        from .trajectory_simulator import TrajectorySimulatorApp
        win = self.tk.Toplevel(self.root)
        TrajectorySimulatorApp(win, initial_path=self.data.run_dir)

    def export_to_dir(self, target_dir: Path) -> Dict[str, Path]:
        if not self.data:
            raise RuntimeError("Chưa nạp dữ liệu run để xuất.")
        res = self.data.export_clean_trajectory(
            target_dir,
            frame_mode=self.frame_mode_var.get(),
            include_experimental=bool(self.show_experimental_var.get()),
        )
        self.status_var.set(
            f"Đã xuất riêng Chấp nhận & Chẩn đoán (đạt tiêu chí nội tại - chưa hiệu chuẩn vật lý): "
            f"{res['confirmed_csv'].name}, {res['diagnostic_csv'].name}"
        )
        return res

    def export_data(self) -> None:
        if not self.data:
            self.messagebox.showinfo("Chưa có dữ liệu", "Hãy nạp một run trước khi xuất CSV/JSONL.")
            return
        folder = self.filedialog.askdirectory(
            title="Chọn thư mục xuất CSV / JSONL (không ghi đè file run gốc)",
            initialdir=str(self.data.run_dir),
        )
        if not folder:
            return
        self.export_to_dir(Path(folder))


def main() -> None:
    p = argparse.ArgumentParser(description="VideoPose XYZ Interactive Result Inspector")
    p.add_argument("--run", type=Path, default=None, help="Processed run directory to open")
    p.add_argument("--smoke-test", action="store_true", help="Initialize inspector UI headlessly and verify widgets")
    args = p.parse_args()
    import tkinter as tk
    root = tk.Tk()
    if args.smoke_test:
        root.withdraw()
    app = ResultInspectorApp(root, initial_run=args.run)
    if args.smoke_test:
        root.update_idletasks()
        assert app.data is not None and len(app.data.frame_ids) > 0
        for fid in (60, 201, 589, 735, 743, 744):
            app.set_frame_id(fid)
            root.update_idletasks()
        root.destroy()
        print("INSPECTOR_SMOKE_OK")
        return
    root.mainloop()


if __name__ == "__main__":
    main()
