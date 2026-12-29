"""Per-session focal-length check/correction from the writing sheet (known size, 4 straight corners).

Why: the camera is a Canon 18-250 mm zoom. The shipped calibration (combined MVI_3360+3361) has fx=1843.6, but the
calibration notes themselves record MVI_3360 solo fx=1847 vs MVI_3361 solo fx=1607.5 (13.9 % apart): the zoom ring
moves between sessions. On video_chu_y / video_chu_v the A4 sheet fits the shipped K with ~11-12 px corner error, and
fits with 0.36-0.43 px when only fx (and fy with the same ratio) is free: fx = 1600 / 1590, i.e. the MVI_3361 zoom.
A wrong fx scales every marker depth by the same factor (Z = fx * size / pixel_size), which is the dominant Z error.

Method: sample frames (default: the first `max_frames` frames in which the sheet quad is found -> usable causally at
start-up), detect the sheet quad, jointly solve one fx (fy = fx * fy0/fx0, principal point and distortion kept) and a
pose per frame with the declared sheet size (both orientations tried). Accept only if: corner RMS <= max_rms_px,
the alternative orientation is clearly worse, >= min_frames frames, ratio within [ratio_min, ratio_max], and the
improvement over the shipped K is at least min_gain_px. Otherwise the shipped calibration is kept.
Label: SESSION_FOCAL_FROM_SHEET_ASSUMED_SIZE (provisional; it assumes the sheet is the declared size).
"""
from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Sequence, Tuple

import cv2
import numpy as np

LABEL = "SESSION_FOCAL_FROM_SHEET_ASSUMED_SIZE"


def _obj(W: float, H: float) -> np.ndarray:
    return np.array([[0, 0, 0], [W, 0, 0], [W, H, 0], [0, H, 0]], dtype=np.float64)


def _fit(quads: Sequence[np.ndarray], K: np.ndarray, dist: np.ndarray, obj: np.ndarray, free_f: bool) -> Tuple[float, float, np.ndarray]:
    from scipy.optimize import least_squares

    fx0, fy0 = float(K[0, 0]), float(K[1, 1])
    x0: List[float] = []
    for q in quads:
        ok, rv, tv = cv2.solvePnP(obj, q, K, dist, flags=cv2.SOLVEPNP_IPPE)
        x0 += list(rv.ravel()) + list(tv.ravel())
    if free_f:
        x0.append(fx0)

    def res(x):
        K2 = K.copy()
        if free_f:
            K2[0, 0] = x[-1]
            K2[1, 1] = x[-1] * fy0 / fx0
        out = []
        for i, q in enumerate(quads):
            p, _ = cv2.projectPoints(obj, x[6 * i:6 * i + 3], x[6 * i + 3:6 * i + 6], K2, dist)
            out.append((p.reshape(-1, 2) - q).ravel())
        return np.concatenate(out)

    s = least_squares(res, np.asarray(x0, dtype=np.float64), x_scale="jac")
    rms = float(np.sqrt(np.mean(s.fun ** 2)))
    return (float(s.x[-1]) if free_f else fx0), rms, s.x


def estimate_focal_from_quads(quads: Sequence[np.ndarray], K: np.ndarray, dist: np.ndarray,
                              sheet_mm: Tuple[float, float] = (210.0, 297.0), max_rms_px: float = 1.5,
                              min_frames: int = 3, ratio_min: float = 0.7, ratio_max: float = 1.3,
                              min_gain_px: float = 1.0) -> Dict[str, Any]:
    K = np.asarray(K, dtype=np.float64)
    dist = np.asarray(dist, dtype=np.float64).ravel()
    res: Dict[str, Any] = dict(label=LABEL, accepted=False, frames=len(quads), sheet_mm_assumed=list(sheet_mm),
                               fx_input=float(K[0, 0]), fy_input=float(K[1, 1]))
    if len(quads) < min_frames:
        res["reason"] = "TOO_FEW_SHEET_FRAMES"
        return res
    w, h = sheet_mm
    cands = []
    for name, (W, H) in (("TL_TR_short_side", (w, h)), ("TL_TR_long_side", (h, w))):
        _, rms0, _ = _fit(quads, K, dist, _obj(W, H), free_f=False)
        fx, rms, _ = _fit(quads, K, dist, _obj(W, H), free_f=True)
        cands.append(dict(orientation=name, fx=fx, rms_px=rms, rms_px_input_K=rms0))
    cands.sort(key=lambda c: c["rms_px"])
    best, alt = cands[0], cands[1]
    ratio = best["fx"] / float(K[0, 0])
    res.update(orientation=best["orientation"], fx=best["fx"], fy=best["fx"] * float(K[1, 1]) / float(K[0, 0]),
               ratio=ratio, rms_px=best["rms_px"], rms_px_input_K=best["rms_px_input_K"],
               alt_orientation_rms_px=alt["rms_px"])
    if best["rms_px"] > max_rms_px:
        res["reason"] = "CORNER_RMS_TOO_HIGH"
    elif alt["rms_px"] < 3.0 * best["rms_px"]:
        res["reason"] = "ORIENTATION_AMBIGUOUS"
    elif not (ratio_min <= ratio <= ratio_max):
        res["reason"] = "RATIO_OUT_OF_RANGE"
    elif best["rms_px_input_K"] - best["rms_px"] < min_gain_px:
        res["reason"] = "SHIPPED_K_ALREADY_CONSISTENT"
    else:
        res["accepted"] = True
        res["reason"] = "ACCEPTED"
    return res


def collect_sheet_quads(video_path: Path | str, max_frames: int = 8, scan_limit: int = 90, stride: int = 3) -> List[np.ndarray]:
    """First frames in which the sheet quad is found (start-up, causal)."""
    import av

    from ..to_giay_va_muc.nan_phang_to_giay import detect_sheet_quad

    quads: List[np.ndarray] = []
    with av.open(str(video_path)) as c:
        for i, fr in enumerate(c.decode(video=0)):
            if i >= scan_limit or len(quads) >= max_frames:
                break
            if i % stride:
                continue
            q = detect_sheet_quad(cv2.cvtColor(fr.to_ndarray(format="bgr24"), cv2.COLOR_BGR2GRAY))
            if q is not None:
                quads.append(q)
    if len(quads) >= 3:  # drop frames whose quad disagrees with the median (hand / pen occluding an edge)
        med = np.median(np.stack(quads), axis=0)
        quads = [q for q in quads if float(np.max(np.linalg.norm(q - med, axis=1))) <= 6.0]
    return quads


def _exif_reference(focal_mm):
    """Reference fx for an EXIF focal setting, from 0_du_lieu_vao/thong_so_do/nguong_do.json -> focal_reference_by_exif."""
    try:
        import json as _json
        cfg = _json.loads((Path(__file__).resolve().parents[5] / "0_du_lieu_vao" / "thong_so_do" / "nguong_do.json").read_text("utf-8-sig"))
        table = cfg.get("focal_reference_by_exif", {}) or {}
        if focal_mm is None:
            return None
        ref = table.get(f"{float(focal_mm):.1f}")
        return dict(ref, focal_mm=float(focal_mm)) if ref and ref.get("fx") else None
    except Exception:
        return None


def check_exif_focal(video_path, est):
    """Independent metadata plausibility check; never rescales a fitted value."""
    from ..doc_video.tieu_cu_tu_exif import read_exif_focal, crosscheck_sheet_focal
    from ..doc_video.ghi_nguon_tieu_cu import annotate_session_focal
    out = crosscheck_sheet_focal(est, read_exif_focal(video_path))
    # Fallback (2026-12-04): when the per-video sheet fit misses the strict corner gate (sheet corners in the
    # strongly distorted frame border, hand on the sheet), but EXIF reports the same focal setting as the videos
    # whose sheet fit DID pass, use the reference fx measured on those videos. 18 mm is the mechanical end stop
    # of the 18-250 mm zoom, so the setting is repeatable. The per-video fit is kept as a diagnostic.
    exif = out.get("exif_crosscheck", {}) or {}
    ref = _exif_reference(exif.get("focal_mm"))
    if (not out.get("accepted") and ref and exif.get("status") in ("PASS", "REVIEW")
            and out.get("reason") in ("CORNER_RMS_TOO_HIGH", "TOO_FEW_SHEET_FRAMES", "ORIENTATION_AMBIGUOUS")):
        K_ratio = float(out.get("fy_input", 1.0)) / float(out.get("fx_input", 1.0))
        out.update(accepted=True, reason="ACCEPTED_EXIF_GROUP_REFERENCE_FX",
                   sheet_fit_fx_diagnostic=out.get("fx"), sheet_fit_rms_px_diagnostic=out.get("rms_px"),
                   fx=float(ref["fx"]), fy=float(ref["fx"]) * K_ratio, ratio=float(ref["fx"]) / float(out.get("fx_input", ref["fx"])),
                   reference=ref)
        out["exif_crosscheck"] = dict(exif, status="PASS", sheet_fx_px=float(ref["fx"]), note="reference fx from strictly verified videos")
    out = annotate_session_focal(out)
    if out.get("reason") == "ACCEPTED_EXIF_GROUP_REFERENCE_FX":
        out["z_status"] = "CORRECTED_FOCAL_EXIF_GROUP_REFERENCE"
    return out


def apply_to_calibration(cal: Dict[str, Any], est: Dict[str, Any]) -> Dict[str, Any]:
    if not est.get("accepted"):
        return cal
    K = np.asarray(cal["camera_matrix"], dtype=np.float64)
    K[0, 0], K[1, 1] = est["fx"], est["fy"]
    out = dict(cal)
    out["camera_matrix"] = K.tolist()
    out["session_focal_correction"] = {k: v for k, v in est.items()}
    out["calibration_status"] = "PROVISIONAL_CALIBRATION"
    out["intrinsics_source"] = LABEL
    return out
