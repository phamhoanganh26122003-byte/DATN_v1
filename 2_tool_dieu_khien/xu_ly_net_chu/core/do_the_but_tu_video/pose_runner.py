"""Pose extraction, verified-run reuse, compatibility gate, and Excel/CSV parity verification for TOOL_THU_PHAP."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
try:
    from ..dung_chung.tzvn import TZ_VN as _TZ_VN_SAFE
except ImportError:                     # module loaded outside the core package
    from tzvn import TZ_VN as _TZ_VN_SAFE  # type: ignore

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
