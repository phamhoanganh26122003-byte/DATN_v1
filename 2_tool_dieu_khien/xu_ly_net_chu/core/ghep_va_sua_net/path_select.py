"""Per-letter choice between path variants, judged on the curve the robot will actually draw.

Why: the teardrop widening of blob detours (Antigravity C2) raises the mean IoU along the real v2_1 curve
(+0.003, letter I +0.031) but on some letters it adds review intervals (E, R, Ê, X) or 40-70 s of
v2_1 writing time (G, U, Ư).  No single global setting is best for every letter, so each letter is built
both ways and the variant with the best score along the actual 2 mm v2_1 curve is kept:

    score = IoU_d1  - 0.003 * review_intervals  - 0.02 * max(0, T / T_min - 1.15)  - 0.02 * width_MAE

Measured on the 27 letters (2026-12-05): IoU_d1 0.9417 (C2 0.9421, before C2 0.9391),
review intervals 21 (C2 25), writing time 5225 s (C2 5348 s, before C2 5239 s).

The choice only depends on the letter's own run, so it is cached next to the run
(stroke_reconstruction/path_select_cache.json) and the second export of the same letter costs nothing extra.
Status is PROVISIONAL: IoU is against the top-down ink mask with the pooled width model, not a physical test.
If v2_1 is not reachable the configured default is kept (status NO_V21_KEEP_DEFAULT) - nothing is invented.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

SELECT_VERSION = "PATH_SELECT_V1_20261205"
# name -> config override applied on top of the user config
CANDIDATES: Dict[str, Dict[str, Any]] = {
    "TEARDROP": {},                                        # configured default (C2: blob_teardrop_min_radius_mm 5.5)
    "NO_TEARDROP": {"blob_teardrop_min_radius_mm": 0.0},   # straight go/back detours
}
W_REVIEW, W_TIME, TIME_SLACK, W_WIDTH = 0.003, 0.02, 1.15, 0.02


def _key(D: Dict[str, Any], cfg: Dict[str, Any]) -> str:
    from .expressive_path import EXPRESSIVE_DEFAULTS
    keys = sorted(set(EXPRESSIVE_DEFAULTS) | {"d1_step_mm", "max_press_mm", "max_tilt_deg", "lift_mm", "paper_z_robot_mm"})
    sm = D.get("stroke_manifest") or {}
    blob = json.dumps(dict(v=SELECT_VERSION, cfg={k: cfg.get(k) for k in keys},
                           man=hashlib.sha256(json.dumps(sm, sort_keys=True, default=str).encode()).hexdigest()),
                      sort_keys=True, default=str)
    return hashlib.sha256(blob.encode()).hexdigest()[:16]


def _score(m: Dict[str, Any], t_min: float) -> float:
    t = m.get("T") or t_min
    return (m["d1_iou"] - W_REVIEW * (m.get("RI") or 0) - W_TIME * max(0.0, t / max(t_min, 1e-6) - TIME_SLACK)
            - W_WIDTH * (m.get("wmae") or 0.0))


def _measure(tr: Dict[str, Any], D: Dict[str, Any], cfg: Dict[str, Any], center: np.ndarray) -> Optional[Dict[str, Any]]:
    from .expressive_path import simulate_ink, score_ink
    from .robot_d1_export import to_robot_rows
    from ..kiem_quy_dao.d1_preview import preview
    data, info = to_robot_rows(tr, cfg, center)
    c, rep = preview(data, dict(cfg, d1_curve_preview=True))
    if c is None or "xyz" not in c or not str(rep.get("prediction_status", "")).startswith("V21_OFFLINE"):
        return None
    tf = info["T_robot_paper"]
    R, t = np.asarray(tf["R"]), np.asarray(tf["t_mm"])
    shape = D["ink_mask"].shape
    s_robot = score_ink(simulate_ink(dict(P=(c["xyz"] - t) @ R, A=c["axis"] @ R), shape), D["ink_mask"])
    s_excel = score_ink(simulate_ink(tr, shape), D["ink_mask"])
    T = rep.get("writing_time_s")
    if T is None and c.get("phase_times_s") is not None:
        T = float(c["phase_times_s"][1])
    return dict(d1_iou=round(float(s_robot["iou"]), 4), RI=int(rep.get("review_intervals") or 0),
                T=round(float(T), 1) if T is not None else None, wmae=s_excel.get("width_mae_mm"))


def _center(D: Dict[str, Any]) -> np.ndarray:
    rows = [r for r in (D.get("ink") or []) if r.get("x_paper_mm") not in ("", None)] or (D.get("letter") or [])
    lp = np.array([[float(r["x_paper_mm"]), float(r["y_paper_mm"])] for r in rows]) if rows else np.zeros((1, 2))
    return (lp.min(0) + lp.max(0)) / 2.0


def select_expressive_path(D: Dict[str, Any], cfg: Dict[str, Any], run_dir: Optional[Path] = None,
                           center: Optional[np.ndarray] = None) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    """Return (trajectory, selection report).  Same trajectory dict as expressive_path_paper."""
    from .expressive_path import expressive_path_paper
    if not bool(cfg.get("path_auto_select", True)) or D.get("ink_mask") is None:
        tr = expressive_path_paper(D, cfg)
        return tr, dict(status="DISABLED_OR_NO_INK_MASK", chosen="CONFIG")
    if float(cfg.get("blob_teardrop_min_radius_mm", 5.5)) <= 0:
        tr = expressive_path_paper(D, cfg)
        return tr, dict(status="TEARDROP_OFF_IN_CONFIG", chosen="NO_TEARDROP")
    key = _key(D, cfg)
    cache_p = Path(run_dir) / "stroke_reconstruction" / "path_select_cache.json" if run_dir else None
    cache: Dict[str, Any] = {}
    if cache_p is not None and cache_p.exists():
        try:
            cache = json.loads(cache_p.read_text(encoding="utf-8"))
        except Exception:
            cache = {}
    hit = cache.get(key)
    if hit and hit.get("chosen") in CANDIDATES:
        tr = expressive_path_paper(D, dict(cfg, **CANDIDATES[hit["chosen"]]))
        return tr, dict(hit, status="CACHED")
    center = _center(D) if center is None else np.asarray(center, float)
    trs, mets = {}, {}
    for name, ovr in CANDIDATES.items():
        trs[name] = expressive_path_paper(D, dict(cfg, **ovr))
    p0, p1 = (np.asarray(trs[n]["P"]) for n in CANDIDATES)
    if p0.shape == p1.shape and np.allclose(p0, p1):          # no thick blob detour in this letter: nothing to choose
        rep = dict(status="IDENTICAL_VARIANTS", chosen="TEARDROP", version=SELECT_VERSION)
    else:
        try:
            for name in CANDIDATES:
                mets[name] = _measure(trs[name], D, cfg, center)
        except Exception as exc:  # planner/IK problem: keep the configured default, say why
            mets = {}
            err = f"{type(exc).__name__}: {exc}"
        if not mets or any(m is None for m in mets.values()):
            return trs["TEARDROP"], dict(status="NO_V21_KEEP_DEFAULT", chosen="TEARDROP",
                                         error=locals().get("err"), version=SELECT_VERSION)
        t_min = min(m["T"] for m in mets.values() if m.get("T")) if any(m.get("T") for m in mets.values()) else 1.0
        scores = {n: round(_score(m, t_min), 5) for n, m in mets.items()}
        chosen = max(scores, key=lambda n: (scores[n], n == "TEARDROP"))
        rep = dict(status="SELECTED_ON_V21_CURVE", chosen=chosen, scores=scores, metrics=mets,
                   weights=dict(review=W_REVIEW, time=W_TIME, time_slack=TIME_SLACK, width=W_WIDTH),
                   version=SELECT_VERSION, model_status="PROVISIONAL_TOPDOWN_INK_POOLED_WIDTH_MODEL")
    if cache_p is not None:
        try:
            # Never write back into a read-only external letter_data_root
            local_root = Path(__file__).resolve().parents[2]
            if local_root in cache_p.resolve().parents:
                cache[key] = {k: v for k, v in rep.items() if k != "status"}
                cache_p.write_text(json.dumps(cache, ensure_ascii=False, indent=1), encoding="utf-8")
        except Exception:
            pass
    return trs[rep["chosen"]], rep
