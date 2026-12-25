"""Pose extraction, verified-run reuse, compatibility gate, and Excel/CSV parity verification for TOOL_THU_PHAP."""
from __future__ import annotations

import csv
import hashlib
import json
import math
import uuid
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple
try:
    from ..dung_chung.tzvn import TZ_VN as _TZ_VN_SAFE
except ImportError:                     # module loaded outside the core package
    from tzvn import TZ_VN as _TZ_VN_SAFE  # type: ignore

from ..dung_chung.xlsx_export import (VALID_POSE_STATUSES, XLSX_COLUMNS, POSE_NUMERIC_COLUMNS,
                          _normalize_row, export_run_to_xlsx, read_trajectory_xlsx)

TZ_VN = _TZ_VN_SAFE


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with Path(path).open("rb") as f:
        for blk in iter(lambda: f.read(4 * 1024 * 1024), b""):
            h.update(blk)
    return h.hexdigest()


def _sample_output_base(tool_root: Path, sample: Dict[str, Any]) -> Path:
    cat = sample.get("category", "CAN_XAC_NHAN")
    if cat == "KY_TU":
        sub = Path(sample.get("folder_slug") or "UNKNOWN") / str(sample.get("mau_id") or "mau_001")
    else:
        sub = Path(cat) / str(sample.get("mau_id") or Path(sample["sample_dir"]).name)
    return Path(tool_root).resolve() / "outputs" / sub


_HASH_CACHE: Dict[Tuple[str, int, int, int, int], Dict[str, str]] = {}


def expected_default_hashes(tool_root: Path) -> Dict[str, str]:
    cfg_dir = Path(tool_root).resolve() / "configs"
    tcfg_p = cfg_dir / "tool_config.json"
    tcfg = json.loads(tcfg_p.read_text("utf-8")) if tcfg_p.is_file() else {}
    geom_p = cfg_dir / str(tcfg.get("default_geometry", "marker_geometry_24face_transfer_40_47.json"))
    cal_p = cfg_dir / str(tcfg.get("default_calibration", "camera_calibration.json"))
    g_st = geom_p.stat() if geom_p.is_file() else None
    c_st = cal_p.stat() if cal_p.is_file() else None
    cache_key = (
        str(cfg_dir),
        g_st.st_mtime_ns if g_st else -1,
        g_st.st_size if g_st else -1,
        c_st.st_mtime_ns if c_st else -1,
        c_st.st_size if c_st else -1,
    )
    cached = _HASH_CACHE.get(cache_key)
    if cached is not None:
        return dict(cached)
    out = {
        "geometry_path": str(geom_p),
        "geometry_sha256": _sha256_file(geom_p) if geom_p.is_file() else "",
        "calibration_path": str(cal_p),
        "calibration_sha256": _sha256_file(cal_p) if cal_p.is_file() else "",
    }
    _HASH_CACHE[cache_key] = out
    return dict(out)


def assess_run_compatibility(run_manifest: Dict[str, Any], sample: Dict[str, Any], tool_root: Path) -> Tuple[bool, str]:
    """Check whether an existing run matches sample compatibility and active geometry/calibration."""
    if not bool(sample.get("eligible_for_pose", True)) or sample.get("compatibility_status") == "UNSUPPORTED":
        reason = sample.get("lock_reason") or "Hình học/calibration không tương thích (UNSUPPORTED)."
        return False, f"CHUA_DU_DIEU_KIEN: {reason}"

    src_sha = str(sample.get("sha256") or "")
    run_sha = str(run_manifest.get("source_sha256_before") or "")
    if src_sha and run_sha and run_sha != src_sha:
        return False, "SHA-256 video của run không khớp video nguồn của mẫu."

    exp = expected_default_hashes(tool_root)
    g_sha = str(run_manifest.get("geometry_sha256") or "")
    if exp["geometry_sha256"] and g_sha and g_sha != exp["geometry_sha256"]:
        return False, "Geometry của run khác cấu hình chuyển 40↔47 hiện tại (không nạp nhầm cấu hình)."

    c_sha = str(run_manifest.get("calibration_sha256") or "")
    if exp["calibration_sha256"] and c_sha and c_sha != exp["calibration_sha256"]:
        return False, "Calibration của run khác calibration mặc định hiện tại."

    status = str(run_manifest.get("status", "UNKNOWN"))
    if status == "FAILED":
        return False, f"Run FAILED: {run_manifest.get('error', 'Lỗi xử lý')}"

    return True, ""


def discover_sample_runs(tool_root: Path, sample: Dict[str, Any], repo_root: Optional[Path] = None) -> List[Dict[str, Any]]:
    """Find runs inside tool_root/outputs (plus read-only letter_data_root/outputs when configured), enforcing compatibility gate."""
    del repo_root  # Unused: never reads arbitrary outer repo outputs.
    from ..dung_chung.catalog import readonly_letter_data_root
    tool_root = Path(tool_root).resolve()
    ro_root = readonly_letter_data_root(tool_root)
    src_sha = str(sample.get("sha256") or "")
    candidates: List[Path] = []
    roots = [tool_root] + ([ro_root] if ro_root is not None else [])
    for rt_dir in roots:
        out_base = _sample_output_base(rt_dir, sample)
        if out_base.exists():
            candidates.extend(sorted(out_base.glob("run_*"), key=lambda p: p.stat().st_mtime, reverse=True))
            for p in sorted(out_base.iterdir(), key=lambda p: p.stat().st_mtime, reverse=True):
                if p.is_dir() and p not in candidates and (p / "manifest.json").exists():
                    candidates.append(p)
    for lp in sample.get("linked_runs") or []:
        p = Path(lp)
        try:
            rp = p.resolve()
        except Exception:
            continue
        allowed = rp.is_relative_to(tool_root) or (ro_root is not None and rp.is_relative_to(ro_root))
        if rp.is_dir() and allowed and rp not in candidates:
            candidates.append(rp)

    runs: List[Dict[str, Any]] = []
    seen = set()
    for p in candidates:
        rp = p.resolve()
        if rp in seen or not (rp / "manifest.json").exists():
            continue
        seen.add(rp)
        try:
            m = json.loads((rp / "manifest.json").read_text("utf-8-sig"))
        except Exception:
            continue
        if src_sha and m.get("source_sha256_before") and m.get("source_sha256_before") != src_sha:
            continue
        st = str(m.get("status", "UNKNOWN"))
        if st not in ("COMPLETE", "CANCELED", "INCOMPLETE", "QUARANTINED_INCOMPATIBLE"):
            continue

        compat_ok, compat_reason = assess_run_compatibility(m, sample, tool_root)
        tc = m.get("trust_tier_counts", {})
        src_n = int(m.get("source_frames", 0) or 0)
        acc_n = int(tc.get("accepted_intrinsic", 0) or 0)
        num_n = int(tc.get("has_numerical_pose", 0) or 0)
        pct = (100.0 * acc_n / src_n) if src_n > 0 else 0.0
        opt_st = str(m.get("optimization_stage", "?"))
        has_xlsx = (rp / "trajectory.xlsx").exists()
        exp_flag = "[EXPERIMENTAL] " if opt_st.lower() == "b2" else ""
        lock_flag = "[KHÓA - CHƯA ĐỦ ĐIỀU KIỆN] " if not compat_ok else ""
        label = (
            f"{lock_flag}{exp_flag}{st} | {opt_st.upper()} | Acc {acc_n}/{src_n} ({pct:.1f}%) | "
            f"{acc_n}/{num_n} có pose | xlsx={'CÓ' if has_xlsx else 'CHƯA'} | {rp.name}"
        )
        runs.append({
            "run_dir": rp,
            "label": label,
            "status": st,
            "mode": str(m.get("mode", "")),
            "optimization_stage": opt_st,
            "source_frames": src_n,
            "accepted_intrinsic": acc_n,
            "has_numerical_pose": num_n,
            "accepted_pct": round(pct, 2),
            "has_xlsx": has_xlsx,
            "calibration_status": m.get("calibration_status", "PROVISIONAL_CALIBRATION"),
            "geometry_version": m.get("geometry_version", ""),
            "compatible": compat_ok,
            "incompatibility_reason": compat_reason,
            "manifest": m,
        })
    return runs


def run_sample_pose(
    sample: Dict[str, Any],
    tool_root: Path,
    mode: str = "accuracy",
    opt_stage: str = "b1",
    detector: str = "sharpness_roi",
    render: bool = True,
    geometry_path: Optional[Path] = None,
    calibration_path: Optional[Path] = None,
    progress: Optional[Callable[[Dict[str, Any]], None]] = None,
    cancel: Any = None,
    pause: Any = None,
) -> Path:
    """Execute video pose extraction into TOOL_THU_PHAP/outputs/<char>/<mau>/run_<timestamp>/ with compatibility guard."""
    from .video_pose_tool import run_video
    if not bool(sample.get("eligible_for_pose", True)) or sample.get("compatibility_status") == "UNSUPPORTED":
        reason = sample.get("lock_reason") or "Hình học marker hoặc calibration chưa xác định / không tương thích."
        raise PermissionError(f"CHUA_DU_DIEU_KIEN: {reason}")

    src_video = Path(str(sample.get("source_path") or ""))
    if not src_video.is_file():
        raise FileNotFoundError(f"Không tìm thấy video nguồn: {src_video}. Hãy dùng nút 'Liên kết lại video nguồn…'.")

    tool_root = Path(tool_root).resolve()
    out_base = _sample_output_base(tool_root, sample)
    out_base.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(TZ_VN).strftime("%Y%m%d_%H%M%S")
    run_name = f"run_{stamp}_{uuid.uuid4().hex[:4]}"
    geom = Path(geometry_path) if geometry_path else (tool_root / "configs" / "marker_geometry_24face_transfer_40_47.json")
    cal = Path(calibration_path) if calibration_path else (tool_root / "configs" / "camera_calibration.json")
    return run_video(
        src_video,
        output_root=out_base,
        geometry=geom,
        calibration=cal,
        mode=mode,
        detector=detector,
        render=render,
        progress=progress,
        cancel=cancel,
        pause=pause,
        optimization_stage=opt_stage,
        run_dir_name=run_name,
    )


def ensure_run_excel(run_dir: Path) -> Path:
    """Ensure trajectory.xlsx exists for a run directory (built strictly from persisted CSV/JSONL)."""
    run_dir = Path(run_dir)
    xlsx_p = run_dir / "trajectory.xlsx"
    if not xlsx_p.exists():
        export_run_to_xlsx(run_dir, xlsx_p)
    return xlsx_p


def verify_run_excel_parity(run_dir: Path) -> Dict[str, Any]:
    """Compare trajectory.xlsx against persisted CSV/JSONL for exact counts, IDs, PTS, XYZ, and quaternion parity."""
    run_dir = Path(run_dir)
    xlsx_p = ensure_run_excel(run_dir)
    wb = read_trajectory_xlsx(xlsx_p)
    man = json.loads((run_dir / "manifest.json").read_text("utf-8-sig"))
    diag_csv = list(csv.DictReader((run_dir / "trajectory_diagnostic.csv").open(encoding="utf-8-sig")))
    diag_jsonl = [json.loads(line) for line in (run_dir / "trajectory_diagnostic.jsonl").open(encoding="utf-8") if line.strip()]

    x_acc = wb["accepted"]
    x_diag = wb["diagnostic"]
    count_ok = len(x_acc) == len(x_diag) == len(diag_csv) == len(diag_jsonl)

    max_xyz_diff = 0.0
    max_q_diff = 0.0
    bad_masks = 0
    id_pts_mismatch = 0
    value_mismatch = 0
    prev_json = prev_csv = None

    def same_cell(a: Any, b: Any, key: str) -> bool:
        if a in (None, "") or b in (None, ""):
            return a in (None, "") and b in (None, "")
        if key in ("frame_id", "pts"):
            return str(a) == str(b)
        if isinstance(b, (float, int)):
            try:
                return math.isfinite(float(a)) and abs(float(a) - float(b)) <= (1e-9 if key in ("timestamp_s", "delta_t_s") else 1e-6)
            except (ValueError, TypeError):
                return False
        return str(a) == str(b)

    for xa, xd, dj, dc in zip(x_acc, x_diag, diag_jsonl, diag_csv):
        ej, next_json = _normalize_row(dj, prev_json, man, mask_unaccepted=False)
        ea, _ = _normalize_row(dj, prev_json, man, mask_unaccepted=True)
        ec, next_csv = _normalize_row(dc, prev_csv, man, mask_unaccepted=False)
        prev_json, prev_csv = next_json, next_csv
        expected_diag, expected_acc, expected_csv = (dict(zip(XLSX_COLUMNS, vals)) for vals in (ej, ea, ec))
        for key in XLSX_COLUMNS:
            good = same_cell(xa.get(key), expected_acc[key], key) and same_cell(xd.get(key), expected_diag[key], key) and same_cell(expected_csv[key], expected_diag[key], key)
            if not good:
                value_mismatch += 1
                if key in ("frame_id", "pts", "time_base", "timestamp_s"):
                    id_pts_mismatch += 1
                if key in POSE_NUMERIC_COLUMNS and expected_acc[key] is None and xa.get(key) is not None:
                    bad_masks += 1
            if expected_acc[key] is not None and key in ("X_mm", "Y_mm", "Z_mm", "qx", "qy", "qz", "qw"):
                try:
                    diff = abs(float(xa[key]) - float(expected_acc[key]))
                    if key in ("X_mm", "Y_mm", "Z_mm"):
                        max_xyz_diff = max(max_xyz_diff, diff)
                    else:
                        max_q_diff = max(max_q_diff, diff)
                except (TypeError, ValueError):
                    pass

    return {
        "ok": bool(count_ok and value_mismatch == 0),
        "xlsx_path": str(xlsx_p),
        "run_status": man.get("status"),
        "rows_xlsx": len(x_diag),
        "rows_csv": len(diag_csv),
        "rows_jsonl": len(diag_jsonl),
        "accepted_count": int(wb["summary"].get("accepted_intrinsic_frames", 0)),
        "id_pts_mismatch": id_pts_mismatch,
        "bad_masks": bad_masks,
        "value_mismatch": value_mismatch,
        "max_xyz_diff_mm": max_xyz_diff,
        "max_q_diff": max_q_diff,
    }
