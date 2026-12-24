"""Post-pose analysis chain run at the end of an accuracy run: SE(3) RTS -> ink -> nib -> stroke reconstruction.

Each stage is optional and isolated: a failure is recorded and never changes the pose run status or trajectory.xlsx.
Output: <run>/stroke_reconstruction/stroke_trajectory.xlsx (+ CSV, manifest, overlay).
"""
from __future__ import annotations

import time
import traceback
from pathlib import Path
from typing import Any, Callable, Dict, Optional


def run_post_analysis(run_dir: Path, video_path: Path, tool_root: Path,
                      progress: Optional[Callable[[Dict[str, Any]], None]] = None,
                      sheet_mm=(210.0, 297.0)) -> Dict[str, Any]:
    progress = progress or (lambda ev: None)
    from ..do_the_but_tu_video.brush_nib_analyzer import analyze_brush_nib_and_contact
    from .ink_stroke_extractor import extract_ink_and_phases
    from ..do_the_but_tu_video.se3_refinement import refine_run_se3_rts
    from .stroke_reconstruction import reconstruct_strokes
    from ..ghep_va_sua_net.robot_d1_export import export_for_chay_quy_dao
    import json as _json
    try:
        _cfg = _json.loads((Path(tool_root) / "configs" / "tool_config.json").read_text("utf-8-sig")).get("robot_d1_export", {})
    except Exception:
        _cfg = {}

    stages = (
        ("se3_rts", "Làm mượt SE(3) RTS…", lambda: refine_run_se3_rts(run_dir, video_path=video_path, tool_root=tool_root)),
        ("ink", "Tách vết mực và pha viết…", lambda: extract_ink_and_phases(run_dir, video_path=video_path)),
        ("nib", "Phân tích ngòi bút…", lambda: analyze_brush_nib_and_contact(run_dir, video_path=video_path)),
        ("stroke", "Dựng nét trên mặt giấy + Excel nét…", lambda: reconstruct_strokes(run_dir, video_path=video_path, sheet_mm=sheet_mm)),
        ("robot_d1", "Xuất Excel chạy robot (v2_1 chay_quy_dao_chinh_xac)…",
         lambda: export_for_chay_quy_dao(run_dir, config=_cfg) if _cfg.get("enabled", True) else {"files": {}}),
    )
    report: Dict[str, Any] = dict(status="COMPLETE", stages={})
    for name, msg, fn in stages:
        progress(dict(kind="status", message=msg))
        t0 = time.perf_counter()
        try:
            res = fn()
            info: Dict[str, Any] = dict(ok=True, elapsed_s=round(time.perf_counter() - t0, 2))
            if name == "stroke" and isinstance(res, dict):
                info.update(xlsx=res.get("xlsx"), metrics=res.get("metrics"))
            if name == "robot_d1" and isinstance(res, dict):
                info.update(files={k: dict(rows=v.get("rows"), duration_s=v.get("duration_s"),
                                           ik=(v.get("ik_check_v2_1") or {}).get("status")) for k, v in res.get("files", {}).items()},
                            placement_status=res.get("placement_status"))
            report["stages"][name] = info
        except Exception as exc:  # isolated: pose results stay valid
            report["stages"][name] = dict(ok=False, error=f"{type(exc).__name__}: {exc}",
                                          trace=traceback.format_exc(limit=3), elapsed_s=round(time.perf_counter() - t0, 2))
            report["status"] = "PARTIAL"
            break
    if report["status"] == "COMPLETE":
        report["stroke_xlsx"] = report["stages"]["stroke"].get("xlsx")
        report["robot_d1_dir"] = str(Path(run_dir) / "robot_chay_quy_dao")
    return report
