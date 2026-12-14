"""Fixed Initial Pen Frame (B0) SE(3) transformation, forensic export, and visualization."""

from __future__ import annotations

import csv
import datetime as _dt
import json
import math
import os
from pathlib import Path
from typing import Any, Iterable, Optional

os.environ.setdefault("OPENCV_OPENCL_DEVICE", "disabled")
import cv2
import numpy as np


cv2.setNumThreads(1)

LOST_STATUSES = {"TRACKING_LOST", "SINGLE_MARKER_AMBIGUOUS", "LOST", "NONE", ""}
TCP_LOCAL_MM = np.array([0.0, 0.0, -50.0], dtype=np.float64)
TIP_LOCAL_MM = np.array([0.0, 0.0, -88.0], dtype=np.float64)
BRISTLE_LENGTH_MM = 40.0


def load_csv_dicts(path: Path) -> list[dict[str, str]]:
    with open(path, "r", encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def write_csv_dicts(path: Path, rows: list[dict[str, Any]], fieldnames: list[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for r in rows:
            writer.writerow({k: r.get(k, "") for k in fieldnames})


def normalize_quat(q: Iterable[float]) -> np.ndarray:
    arr = np.asarray(list(q), dtype=np.float64)
    n = float(np.linalg.norm(arr))
    if n <= 1e-12 or not np.all(np.isfinite(arr)):
        raise ValueError("Invalid quaternion for normalization")
    return arr / n


def quat_to_R(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    qx, qy, qz, qw = normalize_quat((qx, qy, qz, qw))
    return np.array(
        [
            [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
            [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
            [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
        ],
        dtype=np.float64,
    )


def R_to_quat(R: np.ndarray, ref_quat: Optional[np.ndarray] = None) -> np.ndarray:
    """Shepperd's method returning [qx, qy, qz, qw] with continuity if ref_quat given."""
    R = np.asarray(R, dtype=np.float64)
    tr = float(np.trace(R))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * s
        qx = (R[2, 1] - R[1, 2]) / s
        qy = (R[0, 2] - R[2, 0]) / s
        qz = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(max(1.0 + R[0, 0] - R[1, 1] - R[2, 2], 1e-15)) * 2.0
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(max(1.0 + R[1, 1] - R[0, 0] - R[2, 2], 1e-15)) * 2.0
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(max(1.0 + R[2, 2] - R[0, 0] - R[1, 1], 1e-15)) * 2.0
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s
    q = normalize_quat((qx, qy, qz, qw))
    if ref_quat is not None and float(np.dot(q, ref_quat)) < 0.0:
        q = -q
    elif ref_quat is None and q[3] < 0.0:
        q = -q
    return q


def rpy_zyx_from_R(R: np.ndarray) -> tuple[float, float, float]:
    """Intrinsic ZYX (extrinsic XYZ: roll=X, pitch=Y, yaw=Z) in degrees."""
    R = np.asarray(R, dtype=np.float64)
    sy = math.hypot(float(R[0, 0]), float(R[1, 0]))
    if sy > 1e-8:
        roll = math.atan2(float(R[2, 1]), float(R[2, 2]))
        pitch = math.atan2(-float(R[2, 0]), sy)
        yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        roll = math.atan2(-float(R[1, 2]), float(R[1, 1]))
        pitch = math.atan2(-float(R[2, 0]), sy)
        yaw = 0.0
    return (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))


def is_valid_pose_row(row: dict[str, Any]) -> bool:
    if str(row.get("pose_status", "")).strip() in LOST_STATUSES:
        return False
    try:
        vals = [float(row[k]) for k in ("x_mm", "y_mm", "z_mm", "qx", "qy", "qz", "qw")]
    except (KeyError, TypeError, ValueError):
        return False
    return all(math.isfinite(v) for v in vals)


def row_to_T_cam(row: dict[str, Any]) -> Optional[np.ndarray]:
    if not is_valid_pose_row(row):
        return None
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = quat_to_R(float(row["qx"]), float(row["qy"]), float(row["qz"]), float(row["qw"]))
    T[:3, 3] = [float(row["x_mm"]), float(row["y_mm"]), float(row["z_mm"])]
    return T


def invert_se3(T: np.ndarray) -> np.ndarray:
    T = np.asarray(T, dtype=np.float64)
    R = T[:3, :3]
    t = T[:3, 3]
    inv = np.eye(4, dtype=np.float64)
    inv[:3, :3] = R.T
    inv[:3, 3] = -R.T @ t
    return inv


def rotation_distance_deg(R1: np.ndarray, R2: np.ndarray) -> float:
    tr = float(np.trace(np.asarray(R1, dtype=np.float64).T @ np.asarray(R2, dtype=np.float64)))
    return math.degrees(math.acos(float(np.clip((tr - 1.0) * 0.5, -1.0, 1.0))))


def transform_pose_to_B0(
    T_C_B: np.ndarray,
    T_C_B0_inv: np.ndarray,
    tcp_local_mm: np.ndarray = TCP_LOCAL_MM,
    tip_local_mm: np.ndarray = TIP_LOCAL_MM,
    ref_quat: Optional[np.ndarray] = None,
) -> dict[str, Any]:
    """Compute T_B0_B(t) = inv(T_C_B0) @ T_C_B(t) and transform marker base, TCP, and nominal tip."""
    T_B0_B = np.asarray(T_C_B0_inv, dtype=np.float64) @ np.asarray(T_C_B, dtype=np.float64)
    R = T_B0_B[:3, :3]
    p = T_B0_B[:3, 3]
    roll_deg, pitch_deg, yaw_deg = rpy_zyx_from_R(R)
    q = R_to_quat(R, ref_quat=ref_quat)
    tcp_B0 = R @ np.asarray(tcp_local_mm, dtype=np.float64) + p
    tip_B0 = R @ np.asarray(tip_local_mm, dtype=np.float64) + p
    return {
        "T_B0_B": T_B0_B,
        "xyz_B0_mm": p,
        "rpy_B0_deg": (roll_deg, pitch_deg, yaw_deg),
        "quat_B0": q,
        "tcp_B0_mm": tcp_B0,
        "tip_B0_mm": tip_B0,
    }


def _marker_geom_lookup(geometry: dict[str, Any]) -> dict[int, dict[str, Any]]:
    lookup: dict[int, dict[str, Any]] = {}
    for m in geometry.get("markers", []):
        n = np.asarray(m["normal"], dtype=np.float64)
        n /= np.linalg.norm(n)
        lookup[int(m["id"])] = {
            "side_mm": float(m["marker_size_mm"]),
            "center_b": np.asarray(m["center_mm"], dtype=np.float64),
            "normal_b": n,
            "tier": str(m.get("tier", "")),
            "face_label": str(m.get("face_label", "")),
        }
    return lookup


def marker_viewing_angles(T_C_B: np.ndarray, used_ids_str: str, marker_lookup: dict[int, dict[str, Any]]) -> dict[str, float]:
    out: dict[str, float] = {}
    R = T_C_B[:3, :3]
    t = T_C_B[:3, 3]
    for tok in str(used_ids_str).split(";"):
        tok = tok.strip()
        if not tok or tok == "NONE":
            continue
        mid = int(tok)
        mg = marker_lookup.get(mid)
        if mg is None:
            continue
        p_c = R @ mg["center_b"] + t
        n_c = R @ mg["normal_b"]
        to_cam = -p_c / np.linalg.norm(p_c)
        cos_a = float(np.clip(abs(float(np.dot(n_c, to_cam))), 0.0, 1.0))
        out[str(mid)] = round(math.degrees(math.acos(cos_a)), 2)
    return out


def measure_background_stationarity(video_path: Path, frame_ids: list[int]) -> list[dict[str, Any]]:
    """Measure pixel drift on static outer corner patches of the table/desk background."""
    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        return []
    targets = sorted(set(frame_ids))
    max_f = max(targets)
    grays: dict[int, np.ndarray] = {}
    for idx in range(max_f + 1):
        ok, img = cap.read()
        if not ok:
            break
        if idx in targets:
            grays[idx] = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    cap.release()
    if not grays:
        return []
    h, w = next(iter(grays.values())).shape
    patches = {
        "bottom_left_corner": (40, h - 260, 360, h - 40),
        "bottom_right_corner": (w - 400, h - 260, w - 40, h - 40),
    }
    base_id = targets[1] if len(targets) > 1 else targets[0]
    results: list[dict[str, Any]] = []
    for ref_id in (targets[0], base_id):
        if ref_id not in grays:
            continue
        g0 = grays[ref_id]
        for cmp_id in targets:
            if cmp_id <= ref_id or cmp_id not in grays:
                continue
            g1 = grays[cmp_id]
            patch_res = {}
            for pname, (x1, y1, x2, y2) in patches.items():
                p0 = g0[y1:y2, x1:x2].astype(np.float32)
                p1 = g1[y1:y2, x1:x2].astype(np.float32)
                win = cv2.createHanningWindow((p0.shape[1], p0.shape[0]), cv2.CV_32F)
                (dx, dy), resp = cv2.phaseCorrelate(p0, p1, win)
                patch_res[pname] = {
                    "dx_px": round(float(dx), 3),
                    "dy_px": round(float(dy), 3),
                    "response": round(float(resp), 3),
                }
            results.append({"ref_frame": ref_id, "cmp_frame": cmp_id, "patches": patch_res})
    return results


def build_b0_rows(
    src_rows: list[dict[str, str]],
    alt_rows_by_fid: dict[int, dict[str, str]],
    verdicts_by_fid: dict[int, dict[str, str]],
    T_C_B0_inv: np.ndarray,
    ref_row: dict[str, str],
    row_kind: str,
    tcp_local_mm: np.ndarray = TCP_LOCAL_MM,
    tip_local_mm: np.ndarray = TIP_LOCAL_MM,
) -> tuple[list[dict[str, Any]], list[str]]:
    """Transform camera-frame rows to fixed initial pen frame B0 while keeping LOST=NaN and all 55 forensic flags."""
    ref_fid = int(ref_row["frame_id"])
    ref_ts = float(ref_row["timestamp_s"])
    ref_src = str(ref_row["pose_status"])

    out_rows: list[dict[str, Any]] = []
    prev_q_b0: Optional[np.ndarray] = None
    for row in src_rows:
        fid = int(row["frame_id"])
        out: dict[str, Any] = dict(row)
        out["reference_frame_id"] = ref_fid
        out["reference_frame_timestamp_s"] = f"{ref_ts:.6f}"
        out["reference_pose_source"] = ref_src

        vd = verdicts_by_fid.get(fid, {})
        verdict = str(vd.get("forensic_verdict", "NONE") or "NONE")
        res_status = str(vd.get("resolution_status", "NONE") or "NONE")
        out["forensic_verdict"] = verdict
        out["resolution_status"] = res_status
        if verdict == "UNRESOLVED_INSUFFICIENT_EVIDENCE":
            out["candidate_retention_policy"] = "UNRESOLVED_REVIEW_REQUIRED_KEEP_BOTH"
        elif verdict == "OPTIMIZED_LIKELY_WRONG":
            out["candidate_retention_policy"] = "OPTIMIZED_FLAGGED_PREFER_RAW_KEEP_BOTH"
        elif verdict == "RAW_LIKELY_WRONG":
            out["candidate_retention_policy"] = "RAW_FLAGGED_PREFER_OPT_KEEP_BOTH"
        else:
            out["candidate_retention_policy"] = "NONE"

        T_C_B = row_to_T_cam(row)
        if T_C_B is None:
            for k in (
                "x_B0_mm", "y_B0_mm", "z_B0_mm",
                "roll_B0_deg", "pitch_B0_deg", "yaw_B0_deg",
                "qx_B0", "qy_B0", "qz_B0", "qw_B0",
                "tcp_x_B0_mm", "tcp_y_B0_mm", "tcp_z_B0_mm",
                "tip_x_B0_mm", "tip_y_B0_mm", "tip_z_B0_mm",
                "x_rel_mm", "y_rel_mm", "z_rel_mm",
                "roll_rel_deg", "pitch_rel_deg", "yaw_rel_deg",
                "qx_rel", "qy_rel", "qz_rel", "qw_rel",
                "tcp_x_rel_mm", "tcp_y_rel_mm", "tcp_z_rel_mm",
                "tip_x_rel_mm", "tip_y_rel_mm", "tip_z_rel_mm",
                "alt_x_B0_mm", "alt_y_B0_mm", "alt_z_B0_mm",
                "alt_roll_B0_deg", "alt_pitch_B0_deg", "alt_yaw_B0_deg",
                "alt_tcp_x_B0_mm", "alt_tcp_y_B0_mm", "alt_tcp_z_B0_mm",
                "alt_tip_x_B0_mm", "alt_tip_y_B0_mm", "alt_tip_z_B0_mm",
            ):
                out[k] = "nan"
            out["alt_candidate_source"] = "NONE"
            out["delta_raw_opt_xyz_mm"] = vd.get("delta_xyz_mm", "nan")
            out["delta_raw_opt_rot_deg"] = vd.get("delta_rot_deg", "nan")
            out_rows.append(out)
            continue

        b0 = transform_pose_to_B0(T_C_B, T_C_B0_inv, tcp_local_mm=tcp_local_mm, tip_local_mm=tip_local_mm, ref_quat=prev_q_b0)
        prev_q_b0 = b0["quat_B0"]
        x, y, z = b0["xyz_B0_mm"]
        r_deg, p_deg, y_deg = b0["rpy_B0_deg"]
        qx, qy, qz, qw = b0["quat_B0"]
        tx, ty, tz = b0["tcp_B0_mm"]
        nx, ny, nz = b0["tip_B0_mm"]

        # Explicit B0 columns + keep *_rel_* synced to locked B0 frame
        out.update(
            {
                "x_B0_mm": f"{x:.6f}",
                "y_B0_mm": f"{y:.6f}",
                "z_B0_mm": f"{z:.6f}",
                "roll_B0_deg": f"{r_deg:.6f}",
                "pitch_B0_deg": f"{p_deg:.6f}",
                "yaw_B0_deg": f"{y_deg:.6f}",
                "qx_B0": f"{qx:.8f}",
                "qy_B0": f"{qy:.8f}",
                "qz_B0": f"{qz:.8f}",
                "qw_B0": f"{qw:.8f}",
                "tcp_x_B0_mm": f"{tx:.6f}",
                "tcp_y_B0_mm": f"{ty:.6f}",
                "tcp_z_B0_mm": f"{tz:.6f}",
                "tip_x_B0_mm": f"{nx:.6f}",
                "tip_y_B0_mm": f"{ny:.6f}",
                "tip_z_B0_mm": f"{nz:.6f}",
                "x_rel_mm": f"{x:.6f}",
                "y_rel_mm": f"{y:.6f}",
                "z_rel_mm": f"{z:.6f}",
                "roll_rel_deg": f"{r_deg:.6f}",
                "pitch_rel_deg": f"{p_deg:.6f}",
                "yaw_rel_deg": f"{y_deg:.6f}",
                "qx_rel": f"{qx:.8f}",
                "qy_rel": f"{qy:.8f}",
                "qz_rel": f"{qz:.8f}",
                "qw_rel": f"{qw:.8f}",
                "tcp_x_rel_mm": f"{tx:.6f}",
                "tcp_y_rel_mm": f"{ty:.6f}",
                "tcp_z_rel_mm": f"{tz:.6f}",
                "tip_x_rel_mm": f"{nx:.6f}",
                "tip_y_rel_mm": f"{ny:.6f}",
                "tip_z_rel_mm": f"{nz:.6f}",
            }
        )

        # Keep alternate candidate explicit on all REVIEW_REQUIRED frames
        alt_row = alt_rows_by_fid.get(fid)
        T_alt = row_to_T_cam(alt_row) if alt_row is not None else None
        if vd and T_alt is not None:
            ab0 = transform_pose_to_B0(T_alt, T_C_B0_inv, tcp_local_mm=tcp_local_mm, tip_local_mm=tip_local_mm, ref_quat=prev_q_b0)
            ax, ay, az = ab0["xyz_B0_mm"]
            ar, ap, ayaw = ab0["rpy_B0_deg"]
            atx, aty, atz = ab0["tcp_B0_mm"]
            anx, any_, anz = ab0["tip_B0_mm"]
            out["alt_candidate_source"] = "optimized" if row_kind == "raw" else "raw"
            out["alt_x_B0_mm"] = f"{ax:.6f}"
            out["alt_y_B0_mm"] = f"{ay:.6f}"
            out["alt_z_B0_mm"] = f"{az:.6f}"
            out["alt_roll_B0_deg"] = f"{ar:.6f}"
            out["alt_pitch_B0_deg"] = f"{ap:.6f}"
            out["alt_yaw_B0_deg"] = f"{ayaw:.6f}"
            out["alt_tcp_x_B0_mm"] = f"{atx:.6f}"
            out["alt_tcp_y_B0_mm"] = f"{aty:.6f}"
            out["alt_tcp_z_B0_mm"] = f"{atz:.6f}"
            out["alt_tip_x_B0_mm"] = f"{anx:.6f}"
            out["alt_tip_y_B0_mm"] = f"{any_:.6f}"
            out["alt_tip_z_B0_mm"] = f"{anz:.6f}"
        else:
            out["alt_candidate_source"] = "NONE"
            for k in (
                "alt_x_B0_mm", "alt_y_B0_mm", "alt_z_B0_mm",
                "alt_roll_B0_deg", "alt_pitch_B0_deg", "alt_yaw_B0_deg",
                "alt_tcp_x_B0_mm", "alt_tcp_y_B0_mm", "alt_tcp_z_B0_mm",
                "alt_tip_x_B0_mm", "alt_tip_y_B0_mm", "alt_tip_z_B0_mm",
            ):
                out[k] = "nan"

        if T_alt is not None:
            out["delta_raw_opt_xyz_mm"] = f"{float(np.linalg.norm(T_C_B[:3, 3] - T_alt[:3, 3])):.6f}"
            out["delta_raw_opt_rot_deg"] = f"{rotation_distance_deg(T_C_B[:3, :3], T_alt[:3, :3]):.6f}"
        else:
            out["delta_raw_opt_xyz_mm"] = "nan"
            out["delta_raw_opt_rot_deg"] = "nan"

        out_rows.append(out)

    base_cols = list(src_rows[0].keys())
    extra_cols = [
        "reference_frame_timestamp_s", "reference_pose_source",
        "x_B0_mm", "y_B0_mm", "z_B0_mm",
        "roll_B0_deg", "pitch_B0_deg", "yaw_B0_deg",
        "qx_B0", "qy_B0", "qz_B0", "qw_B0",
        "tcp_x_B0_mm", "tcp_y_B0_mm", "tcp_z_B0_mm",
        "tip_x_B0_mm", "tip_y_B0_mm", "tip_z_B0_mm",
        "forensic_verdict", "resolution_status", "candidate_retention_policy",
        "alt_candidate_source",
        "alt_x_B0_mm", "alt_y_B0_mm", "alt_z_B0_mm",
        "alt_roll_B0_deg", "alt_pitch_B0_deg", "alt_yaw_B0_deg",
        "alt_tcp_x_B0_mm", "alt_tcp_y_B0_mm", "alt_tcp_z_B0_mm",
        "alt_tip_x_B0_mm", "alt_tip_y_B0_mm", "alt_tip_z_B0_mm",
        "delta_raw_opt_xyz_mm", "delta_raw_opt_rot_deg",
    ]
    fieldnames = base_cols + [c for c in extra_cols if c not in base_cols]
    return out_rows, fieldnames


def plot_b0_timeseries(out_path: Path, raw_rows: list[dict[str, Any]], opt_rows: list[dict[str, Any]], ref_fid: int, ref_ts: float) -> None:
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt

    ts = np.array([float(r["timestamp_s"]) for r in raw_rows], dtype=np.float64)
    fig, axes = plt.subplots(3, 2, figsize=(13.5, 8.8), layout="constrained")
    keys = [
        ("x_B0_mm", "X_B0 (mm)"),
        ("roll_B0_deg", "Roll_B0 ZYX (deg)"),
        ("y_B0_mm", "Y_B0 (mm)"),
        ("pitch_B0_deg", "Pitch_B0 ZYX (deg)"),
        ("z_B0_mm", "Z_B0 (mm)"),
        ("yaw_B0_deg", "Yaw_B0 ZYX (deg)"),
    ]

    unres_mask = np.array([r.get("forensic_verdict") == "UNRESOLVED_INSUFFICIENT_EVIDENCE" for r in opt_rows], dtype=bool)
    f589_mask = np.array([r.get("forensic_verdict") == "OPTIMIZED_LIKELY_WRONG" for r in raw_rows], dtype=bool)
    raw_wrong_mask = np.array([r.get("forensic_verdict") == "RAW_LIKELY_WRONG" for r in opt_rows], dtype=bool)

    for ax, (key, ylabel) in zip(axes.flat, keys):
        raw_v = np.array([float(r[key]) for r in raw_rows], dtype=np.float64)
        opt_v = np.array([float(r[key]) for r in opt_rows], dtype=np.float64)
        # NaN values naturally break lines without bridging LOST gaps
        ax.plot(ts, raw_v, lw=0.85, color="#8a8a8a", alpha=0.85, label="Raw in B0")
        ax.plot(ts, opt_v, lw=1.15, color="#17653d", label="Optimized in B0")
        if np.any(unres_mask):
            ax.scatter(ts[unres_mask], raw_v[unres_mask], s=14, color="#d97706", marker="^", zorder=4, label="UNRESOLVED (raw cand)")
            ax.scatter(ts[unres_mask], opt_v[unres_mask], s=14, color="#b45309", marker="v", zorder=4, label="UNRESOLVED (opt cand)")
        if np.any(f589_mask):
            ax.scatter(ts[f589_mask], raw_v[f589_mask], s=28, color="#2563eb", marker="o", zorder=5, label="f589 OPT_WRONG (raw pref)")
        if np.any(raw_wrong_mask):
            ax.scatter(ts[raw_wrong_mask], raw_v[raw_wrong_mask], s=12, color="#dc2626", marker="x", zorder=4, label="RAW_LIKELY_WRONG (29)")
        ax.axvline(ref_ts, color="#0ea5e9", ls="--", lw=1.0, label=f"B0 Ref f{ref_fid} ({ref_ts:.3f}s)")
        ax.axhline(0.0, color="#0ea5e9", ls=":", lw=0.7, alpha=0.6)
        ax.set(xlabel="Source timestamp (s)", ylabel=ylabel)
        ax.grid(alpha=0.22)

    axes[0, 0].legend(fontsize=7.2, ncol=2, loc="best")
    fig.suptitle(
        f"Marker Base Pose in Fixed Initial Pen Frame B0 (Ref f{ref_fid}, t={ref_ts:.4f}s) | "
        "NaN gaps unbridged | 55 REVIEW_REQUIRED flagged | PROVISIONAL_CALIBRATION",
        fontsize=10.5,
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def plot_b0_3d_paths(out_path: Path, opt_rows: list[dict[str, Any]], raw_rows: list[dict[str, Any]], ref_fid: int) -> None:
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt

    def extract_pts(rows: list[dict[str, Any]], prefix: str) -> np.ndarray:
        return np.array(
            [[float(r[f"{prefix}x_B0_mm"]), float(r[f"{prefix}y_B0_mm"]), float(r[f"{prefix}z_B0_mm"])] for r in rows],
            dtype=np.float64,
        )

    base_opt = extract_pts(opt_rows, "")
    tcp_opt = extract_pts(opt_rows, "tcp_")
    tip_opt = extract_pts(opt_rows, "tip_")
    base_raw = extract_pts(raw_rows, "")
    unres = np.array([r.get("forensic_verdict") == "UNRESOLVED_INSUFFICIENT_EVIDENCE" for r in opt_rows], dtype=bool)
    f589 = np.array([r.get("forensic_verdict") == "OPTIMIZED_LIKELY_WRONG" for r in raw_rows], dtype=bool)

    fig = plt.figure(figsize=(13.5, 6.2), layout="constrained")
    ax1 = fig.add_subplot(121, projection="3d")
    ax1.plot(base_raw[:, 0], base_raw[:, 1], base_raw[:, 2], lw=0.7, color="#999999", alpha=0.65, label="Marker Base Raw (unbridged)")
    ax1.plot(base_opt[:, 0], base_opt[:, 1], base_opt[:, 2], lw=1.3, color="#17653d", label="Marker Base Opt (unbridged)")
    ax1.plot(tcp_opt[:, 0], tcp_opt[:, 1], tcp_opt[:, 2], lw=1.1, color="#2563eb", label="TCP [0,0,-50] Opt")
    ax1.plot(tip_opt[:, 0], tip_opt[:, 1], tip_opt[:, 2], lw=1.3, color="#dc2626", label="Nominal Tip [0,0,-88] Opt (rigid CAD)")
    ax1.scatter([0.0], [0.0], [0.0], color="#0ea5e9", s=70, marker="*", label=f"B0 Origin (f{ref_fid})")
    ax1.scatter([0.0], [0.0], [-88.0], color="#7c3aed", s=45, marker="o", label="Nominal Tip @ B0 (0,0,-88)")
    ax1.set(xlabel="X_B0 (mm)", ylabel="Y_B0 (mm)", zlabel="Z_B0 (mm)", title="3D Paths in Fixed B0 Frame (NaN gaps unbridged)")
    ax1.legend(fontsize=7.5, loc="best")

    ax2 = fig.add_subplot(122)
    ax2.plot(tip_opt[:, 0], tip_opt[:, 1], lw=1.2, color="#dc2626", label="Nominal Tip XY_B0 (Opt, rigid 88mm)")
    ax2.plot(base_opt[:, 0], base_opt[:, 1], lw=1.0, color="#17653d", alpha=0.8, label="Marker Base XY_B0 (Opt)")
    if np.any(unres):
        ax2.scatter(base_opt[unres, 0], base_opt[unres, 1], s=18, color="#d97706", marker="v", label="UNRESOLVED (25)")
    if np.any(f589):
        ax2.scatter(base_raw[f589, 0], base_raw[f589, 1], s=40, color="#2563eb", marker="o", label="f589 Raw pref")
    ax2.scatter([0.0], [0.0], color="#0ea5e9", s=65, marker="*", label="B0 Origin (0,0)")
    ax2.set(xlabel="X_B0 (mm)", ylabel="Y_B0 (mm)", title="B0 XY Plane Projection (+Y Sect0 Front, +X Sect2 Right)")
    ax2.set_aspect("equal", adjustable="datalim")
    ax2.grid(alpha=0.25)
    ax2.legend(fontsize=7.5, loc="best")

    fig.suptitle(
        "MVI_3369 3D Motion in Initial Pen Frame B0 (Nominal tip 88 mm / bristle 40 mm is rigid, NOT flexed ink contact)",
        fontsize=10.5,
    )
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def _draw_triad(img: np.ndarray, T: np.ndarray, K: np.ndarray, dist: np.ndarray, axis_len_mm: float = 28.0, label: str = "", thickness: int = 2) -> None:
    pts_3d = np.array(
        [[0.0, 0.0, 0.0], [axis_len_mm, 0.0, 0.0], [0.0, axis_len_mm, 0.0], [0.0, 0.0, axis_len_mm]],
        dtype=np.float64,
    )
    rvec, _ = cv2.Rodrigues(T[:3, :3])
    tvec = T[:3, 3].reshape(3, 1)
    pts_2d, _ = cv2.projectPoints(pts_3d, rvec, tvec, K, dist)
    pts_2d = np.round(pts_2d.reshape(-1, 2)).astype(int)
    o = tuple(pts_2d[0])
    for idx, col, ax_name in ((1, (0, 0, 255), "X"), (2, (0, 220, 0), "Y"), (3, (255, 160, 0), "Z")):
        p = tuple(pts_2d[idx])
        if all(abs(v) < 6000 for v in (*o, *p)):
            cv2.line(img, o, p, col, thickness, cv2.LINE_AA)
            if label:
                cv2.putText(img, f"{label}{ax_name}", (p[0] + 3, p[1] - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)


def render_b0_overlay(
    video_path: Path,
    out_mp4: Path,
    metadata: dict[str, Any],
    opt_rows: list[dict[str, Any]],
    raw_rows: list[dict[str, Any]],
    T_C_B0: np.ndarray,
    ref_fid: int,
    K: np.ndarray,
    dist: np.ndarray,
    keyframe_sheet_path: Optional[Path] = None,
) -> dict[str, Any]:
    # Numeric transforms and Excel playback must not load the full video/PnP
    # stack (PyAV/SciPy). Load it only when an overlay is actually requested.
    from .video_pose_tool import ExactVideoWriter, verify_overlay
    cap = cv2.VideoCapture(str(video_path))
    writer = ExactVideoWriter(out_mp4, metadata)

    key_targets = {ref_fid, 100, 201, 400, 589, 744}
    saved_tiles: dict[int, np.ndarray] = {}

    fid = 0
    while True:
        ok, frame = cap.read()
        if not ok or fid >= len(opt_rows):
            break
        orow = opt_rows[fid]
        rrow = raw_rows[fid]
        vis = frame.copy()

        # Draw fixed initial pen triad B0 in camera image as reference anchor
        _draw_triad(vis, T_C_B0, K, dist, axis_len_mm=24.0, label="B0_", thickness=2)

        # Select display pose: use raw on f589 since OPTIMIZED_LIKELY_WRONG, else opt (with warning banners)
        verdict = str(orow.get("forensic_verdict", "NONE"))
        disp_row = rrow if verdict == "OPTIMIZED_LIKELY_WRONG" else orow
        T_disp = row_to_T_cam(disp_row)

        if T_disp is not None:
            _draw_triad(vis, T_disp, K, dist, axis_len_mm=30.0, label="B_", thickness=3)
            # Draw shaft O -> TCP (-50) -> Nominal Tip (-88)
            pts_shaft = np.array([[0.0, 0.0, 0.0], [0.0, 0.0, -50.0], [0.0, 0.0, -88.0]], dtype=np.float64)
            rvec, _ = cv2.Rodrigues(T_disp[:3, :3])
            p2d, _ = cv2.projectPoints(pts_shaft, rvec, T_disp[:3, 3].reshape(3, 1), K, dist)
            p2d = np.round(p2d.reshape(-1, 2)).astype(int)
            cv2.line(vis, tuple(p2d[0]), tuple(p2d[1]), (255, 220, 0), 2, cv2.LINE_AA)
            cv2.line(vis, tuple(p2d[1]), tuple(p2d[2]), (0, 200, 255), 2, cv2.LINE_AA)
            cv2.circle(vis, tuple(p2d[1]), 5, (255, 180, 0), -1)
            cv2.circle(vis, tuple(p2d[2]), 5, (0, 80, 255), -1)

        # HUD top bar
        cv2.rectangle(vis, (16, 14), (1180, 124), (15, 18, 22), -1)
        ts = float(orow["timestamp_s"])
        head = f"INITIAL_PEN_FRAME (B0 @ f{ref_fid}, t={float(orow['reference_frame_timestamp_s']):.3f}s) | f{fid:03d} t={ts:.3f}s | {orow['pose_status']} ({orow['used_marker_ids']})"
        cv2.putText(vis, head, (28, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 240, 255), 2, cv2.LINE_AA)

        if T_disp is not None:
            src_tag = "RAW(f589 OPT_WRONG)" if verdict == "OPTIMIZED_LIKELY_WRONG" else "OPT"
            l2 = (
                f"{src_tag} B0 Base XYZ=({float(disp_row['x_B0_mm']):+6.1f},{float(disp_row['y_B0_mm']):+6.1f},{float(disp_row['z_B0_mm']):+6.1f})mm | "
                f"RPY=({float(disp_row['roll_B0_deg']):+6.1f},{float(disp_row['pitch_B0_deg']):+6.1f},{float(disp_row['yaw_B0_deg']):+6.1f})deg"
            )
            l3 = (
                f"TCP(-50)=({float(disp_row['tcp_x_B0_mm']):+6.1f},{float(disp_row['tcp_y_B0_mm']):+6.1f},{float(disp_row['tcp_z_B0_mm']):+6.1f}) | "
                f"NomTip(-88,bristle40)=({float(disp_row['tip_x_B0_mm']):+6.1f},{float(disp_row['tip_y_B0_mm']):+6.1f},{float(disp_row['tip_z_B0_mm']):+6.1f})mm"
            )
            cv2.putText(vis, l2, (28, 72), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (235, 245, 240), 1, cv2.LINE_AA)
            cv2.putText(vis, l3, (28, 100), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (180, 230, 255), 1, cv2.LINE_AA)
        else:
            cv2.putText(vis, "B0 XYZ/RPY = NaN (NO INTERPOLATION ON LOST/AMBIGUOUS FRAME)", (28, 82), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (80, 110, 255), 2, cv2.LINE_AA)

        if verdict != "NONE":
            warn_col = (0, 165, 255) if verdict == "UNRESOLVED_INSUFFICIENT_EVIDENCE" else (0, 90, 255)
            cv2.putText(
                vis,
                f"REVIEW_REQUIRED: {verdict} ({orow['resolution_status']})",
                (28, 146),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.62,
                warn_col,
                2,
                cv2.LINE_AA,
            )

        writer.write(vis, int(orow["pts"]))
        if fid in key_targets:
            saved_tiles[fid] = cv2.resize(vis, (640, 360))
        fid += 1

    cap.release()
    writer.close()

    if keyframe_sheet_path and saved_tiles:
        ordered = [saved_tiles[k] for k in sorted(saved_tiles)]
        while len(ordered) < 6:
            ordered.append(np.zeros((360, 640, 3), dtype=np.uint8))
        grid = np.vstack([np.hstack(ordered[:3]), np.hstack(ordered[3:6])])
        ok_enc, buf = cv2.imencode(".png", grid)
        if ok_enc:
            buf.tofile(str(keyframe_sheet_path))

    return verify_overlay(out_mp4, opt_rows)


def export_b0_bundle(
    src_run_dir: Path,
    out_dir: Path,
    ref_frame_id: int = 60,
    video_path: Optional[Path] = None,
    write_overlay: bool = True,
) -> dict[str, Any]:
    """Reuse validated detections/poses from src_run_dir and export complete fixed B0 trajectory bundle."""
    out_dir.mkdir(parents=True, exist_ok=True)
    raw_rows_in = load_csv_dicts(src_run_dir / "trajectory_raw.csv")
    opt_rows_in = load_csv_dicts(src_run_dir / "trajectory_final.csv")
    src_manifest = json.loads((src_run_dir / "manifest.json").read_text("utf-8"))
    _gp = src_run_dir / "configs" / "geometry_session_selfcal.json"
    geometry = json.loads((_gp if _gp.is_file() else (src_run_dir / "configs" / "geometry.json")).read_text("utf-8"))
    calibration = json.loads((src_run_dir / "configs" / "calibration_effective.json").read_text("utf-8"))
    mech = json.loads((src_run_dir / "configs" / "mechanical_geometry.json").read_text("utf-8"))

    verdict_path = src_run_dir / "delivery_audit" / "review_55_forensic_verdict.csv"
    verdicts_by_fid = {int(r["frame_id"]): r for r in load_csv_dicts(verdict_path)} if verdict_path.exists() else {}

    raw_by_fid = {int(r["frame_id"]): r for r in raw_rows_in}
    opt_by_fid = {int(r["frame_id"]): r for r in opt_rows_in}

    ref_row = raw_by_fid[ref_frame_id]
    if ref_row["pose_status"] != "DIRECT_MULTI_MARKER":
        raise ValueError(f"Reference frame {ref_frame_id} must be DIRECT_MULTI_MARKER, got {ref_row['pose_status']}")
    T_C_B0 = row_to_T_cam(ref_row)
    if T_C_B0 is None:
        raise ValueError(f"Reference frame {ref_frame_id} has invalid pose")
    T_C_B0_inv = invert_se3(T_C_B0)

    tcp_off = np.asarray(mech.get("tcp_rigid_offset", [0.0, 0.0, -50.0]), dtype=np.float64)
    tip_off = np.asarray(mech.get("nominal_tip_offset", [0.0, 0.0, -88.0]), dtype=np.float64)

    raw_b0, raw_cols = build_b0_rows(raw_rows_in, opt_by_fid, verdicts_by_fid, T_C_B0_inv, ref_row, "raw", tcp_off, tip_off)
    opt_b0, opt_cols = build_b0_rows(opt_rows_in, raw_by_fid, verdicts_by_fid, T_C_B0_inv, ref_row, "optimized", tcp_off, tip_off)

    write_csv_dicts(out_dir / "trajectory_raw_B0.csv", raw_b0, raw_cols)
    write_csv_dicts(out_dir / "trajectory_optimized_B0.csv", opt_b0, opt_cols)

    # Focused comparison CSV for the 55 REVIEW_REQUIRED frames
    review_comp: list[dict[str, Any]] = []
    for fid in sorted(verdicts_by_fid):
        rr = raw_b0[fid]
        orow = opt_b0[fid]
        vd = verdicts_by_fid[fid]
        review_comp.append(
            {
                "frame_id": fid,
                "timestamp_s": rr["timestamp_s"],
                "forensic_verdict": rr["forensic_verdict"],
                "resolution_status": rr["resolution_status"],
                "pose_status": rr["pose_status"],
                "used_marker_ids": rr["used_marker_ids"],
                "raw_reproj_px": rr["reprojection_error_px"],
                "opt_reproj_px": orow["reprojection_error_px"],
                "raw_x_B0_mm": rr["x_B0_mm"],
                "raw_y_B0_mm": rr["y_B0_mm"],
                "raw_z_B0_mm": rr["z_B0_mm"],
                "raw_roll_B0_deg": rr["roll_B0_deg"],
                "raw_pitch_B0_deg": rr["pitch_B0_deg"],
                "raw_yaw_B0_deg": rr["yaw_B0_deg"],
                "raw_tip_x_B0_mm": rr["tip_x_B0_mm"],
                "raw_tip_y_B0_mm": rr["tip_y_B0_mm"],
                "raw_tip_z_B0_mm": rr["tip_z_B0_mm"],
                "opt_x_B0_mm": orow["x_B0_mm"],
                "opt_y_B0_mm": orow["y_B0_mm"],
                "opt_z_B0_mm": orow["z_B0_mm"],
                "opt_roll_B0_deg": orow["roll_B0_deg"],
                "opt_pitch_B0_deg": orow["pitch_B0_deg"],
                "opt_yaw_B0_deg": orow["yaw_B0_deg"],
                "opt_tip_x_B0_mm": orow["tip_x_B0_mm"],
                "opt_tip_y_B0_mm": orow["tip_y_B0_mm"],
                "opt_tip_z_B0_mm": orow["tip_z_B0_mm"],
                "delta_raw_opt_xyz_mm": rr["delta_raw_opt_xyz_mm"],
                "delta_raw_opt_rot_deg": rr["delta_raw_opt_rot_deg"],
                "forensic_evidence_note": vd.get("forensic_evidence_note", ""),
            }
        )
    if review_comp:
        write_csv_dicts(out_dir / "review_55_B0_comparison.csv", review_comp, list(review_comp[0].keys()))

    plot_b0_timeseries(out_dir / "trajectory_xyz_rpy_B0.png", raw_b0, opt_b0, ref_frame_id, float(ref_row["timestamp_s"]))
    plot_b0_3d_paths(out_dir / "trajectory_3d_paths_B0.png", opt_b0, raw_b0, ref_frame_id)

    vpath = Path(video_path) if video_path is not None else Path(src_manifest["source"])
    marker_lookup = _marker_geom_lookup(geometry)
    ref_view_angles = marker_viewing_angles(T_C_B0, ref_row["used_marker_ids"], marker_lookup)
    opt_ref_row = opt_by_fid[ref_frame_id]
    T_C_B_opt_ref = row_to_T_cam(opt_ref_row)
    d_rf_mm = float(np.linalg.norm(T_C_B0[:3, 3] - T_C_B_opt_ref[:3, 3])) if T_C_B_opt_ref is not None else math.nan
    d_rf_deg = rotation_distance_deg(T_C_B0[:3, :3], T_C_B_opt_ref[:3, :3]) if T_C_B_opt_ref is not None else math.nan

    stationarity = measure_background_stationarity(vpath, [0, 55, ref_frame_id, 400, 790]) if vpath.exists() else []

    overlay_verify: dict[str, Any] = {}
    if write_overlay and vpath.exists():
        K = np.asarray(calibration["camera_matrix"], dtype=np.float64)
        dist = np.asarray(calibration["dist_coeffs"], dtype=np.float64)
        overlay_verify = render_b0_overlay(
            vpath,
            out_dir / "MVI_3369_B0_INITIAL_PEN_FRAME_overlay.mp4",
            src_manifest["metadata"],
            opt_b0,
            raw_b0,
            T_C_B0,
            ref_frame_id,
            K,
            dist,
            keyframe_sheet_path=out_dir / "overlay_keyframes_check.png",
        )

    neighbors_summary = [
        {
            "frame_id": fid,
            "pose_status": raw_by_fid[fid]["pose_status"],
            "used_marker_ids": raw_by_fid[fid]["used_marker_ids"],
            "raw_reproj_px": float(raw_by_fid[fid]["reprojection_error_px"]),
            "opt_reproj_px": float(opt_by_fid[fid]["reprojection_error_px"]),
        }
        for fid in range(max(0, ref_frame_id - 3), min(len(raw_rows_in), ref_frame_id + 4))
    ]

    ref_manifest = {
        "created_at": _dt.datetime.now(_dt.timezone.utc).isoformat(),
        "source_accuracy_run": str(src_run_dir),
        "source_video": str(vpath),
        "source_sha256": src_manifest.get("source_sha256_before", ""),
        "frame_definition": {
            "B_moving": "Moving pen frame attached to brush/marker block: origin at flat bottom center Z=0 on shaft centerline; +Z upward along shaft into marker block; -Z toward bristles; +Y toward Sector 0 Front; +X toward Sector 2 Right (CAD geometry convention preserved).",
            "B0_fixed": f"Fixed initial pen frame equal to B(t_ref) at frame {ref_frame_id} (raw DIRECT_MULTI_MARKER pose), held stationary for the entire video via T_B0_B(t) = inv(T_C_B0) @ T_C_B(t).",
            "previous_manifest_ref_audit": {
                "previous_reference_frame_id": src_manifest.get("reference_frame_id"),
                "reason_replaced": "Old f47 was an isolated 1-frame island flanked by f0..46 LOST/AMBIGUOUS and f48..53 LOST, clipped near upper frame edge, required CLAHE_ROI_1.6X, reproj=3.0339 px.",
            },
        },
        "reference_frame": {
            "reference_frame_id": ref_frame_id,
            "pts": int(ref_row["pts"]),
            "time_base": str(ref_row["time_base"]),
            "timestamp_s": float(ref_row["timestamp_s"]),
            "pose_source": str(ref_row["pose_status"]),
            "measurement_source": str(ref_row["measurement_source"]),
            "used_marker_ids": str(ref_row["used_marker_ids"]),
            "marker_viewing_angles_deg": ref_view_angles,
            "raw_reprojection_error_px": float(ref_row["reprojection_error_px"]),
            "opt_reprojection_error_px": float(opt_ref_row["reprojection_error_px"]),
            "raw_vs_opt_delta_xyz_mm": round(d_rf_mm, 4),
            "raw_vs_opt_delta_rot_deg": round(d_rf_deg, 4),
            "T_C_B0_matrix_4x4": [[float(v) for v in row] for row in T_C_B0],
            "T_C_B0_inv_matrix_4x4": [[float(v) for v in row] for row in T_C_B0_inv],
            "neighbor_window": neighbors_summary,
        },
        "mechanical_dimensions_mm": {
            "brush_bristle_length_mm": float(mech.get("brush_bristle_length_mm", BRISTLE_LENGTH_MM)),
            "marker_base_to_tip_mm": float(mech.get("marker_base_to_tip_mm", 88.0)),
            "tcp_rigid_offset_mm": [float(x) for x in tcp_off],
            "nominal_tip_offset_mm": [float(x) for x in tip_off],
            "tip_limitation_note": "Nominal tip [0,0,-88] mm is a rigid CAD offset from marker bottom center; it does NOT model flexible bristle bending/splay under paper contact.",
        },
        "calibration_and_assumptions": {
            "calibration_status": calibration.get("calibration_status", "PROVISIONAL_CALIBRATION"),
            "camera_to_robot_calibrated": False,
            "camera_stationary_assumption": "B0 represents world/table motion only if the camera stays stationary after f60.",
            "camera_stationarity_patch_check": stationarity,
        },
        "counts": {
            "total_frames": len(raw_b0),
            "valid_pose_frames": sum(1 for r in raw_b0 if is_valid_pose_row(r)),
            "lost_or_ambiguous_nan_frames": sum(1 for r in raw_b0 if not is_valid_pose_row(r)),
            "review_required_frames": len(verdicts_by_fid),
            "raw_likely_wrong": sum(1 for v in verdicts_by_fid.values() if v.get("forensic_verdict") == "RAW_LIKELY_WRONG"),
            "optimized_likely_wrong": sum(1 for v in verdicts_by_fid.values() if v.get("forensic_verdict") == "OPTIMIZED_LIKELY_WRONG"),
            "unresolved_insufficient_evidence": sum(1 for v in verdicts_by_fid.values() if v.get("forensic_verdict") == "UNRESOLVED_INSUFFICIENT_EVIDENCE"),
        },
        "overlay_verification": overlay_verify,
    }
    (out_dir / "reference_frame_manifest.json").write_text(json.dumps(ref_manifest, indent=2, ensure_ascii=False), encoding="utf-8")
    return ref_manifest


def v41_constrain_tip_to_contact(T_cam, evidence):
    """Optional contact-only constraint; never defines the motion coordinate frame.

    evidence must contain independently measured compression (normal distance in
    mm) and a plane expressed in the camera frame. Pose-derived compression and
    assumed paper transforms cannot be relabeled as measurements.
    """
    out = T_cam.copy()
    if not evidence or evidence.get("contact") is not True:
        return out, "NO_MEASURED_CONTACT"
    if evidence.get("compression_status") != "MEASURED_INDEPENDENT" or not evidence.get("provenance"):
        return out, "SKIPPED_COMPRESSION_NOT_INDEPENDENTLY_MEASURED"
    n = np.asarray(evidence["plane_normal_cam"], dtype=float)
    norm = float(np.linalg.norm(n))
    compression = float(evidence["compression_normal_mm"])
    d = float(evidence["plane_offset_cam_mm"])
    if n.shape != (3,) or not np.isfinite(n).all() or norm <= 1e-12 or not math.isfinite(compression) or compression < 0 or not math.isfinite(d):
        raise ValueError("Invalid measured contact constraint")
    n = n / norm
    d = d / norm
    tip = out[:3, :3] @ TIP_LOCAL_MM + out[:3, 3]
    out[:3, 3] += (-compression - (float(n @ tip) + d)) * n
    return out, "DERIVED_CONSTRAINED_TO_MEASURED_COMPRESSION_PROVISIONAL_PLANE"
