"""Ghép nhiều chữ thành MỘT quỹ đạo robot (Excel cho v2_1 chay_quy_dao_chinh_xac).

Each letter comes from its own processed run (ink centre-line or measured pen) in its own paper frame. Letters are
centred on their ink bounding box, optionally scaled to a target height, laid left->right with a gap (wrapping to a
new line past `max_line_mm`), and joined by pen-up travel moves (minimum-jerk, at `lift_mm` above the paper).
The whole text is then placed in the robot base exactly like a single letter (robot_d1_export.paper_to_robot):
paper surface at `paper_z_robot_mm` (default 0 = table top), text centre at `letter_center_robot_mm`, plus `z_offset_mm`.
"""
from __future__ import annotations

from collections import OrderedDict
import hashlib
import json
import math
import time
import unicodedata
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from .robot_d1_export import (DEFAULTS, _load_run, _slerp_unit, check_ik_with_v21, check_workspace_safety,
                              dry_run_filename, effective_max_press, effective_z_offset_mm, letter_curves,
                              letter_path_paper, paper_to_reading, pen_measured_paper, scale_trajectory,
                              to_robot_rows, write_v21_excel)

_LETTER_CACHE: "OrderedDict[str, Dict[str, Any]]" = OrderedDict()
_LETTER_CACHE_MAX = 64
_RESOLVE_CACHE: Dict[Tuple[str, str, str], Tuple[Optional[Path], str]] = {}
_DISK_CACHE_VERSION = "V42_5_C6_20261215_R2"


def _run_files_sig(rd: Path) -> str:
    """Hash key files of a letter run (mtime + size) so disk cache auto-invalidates on any source change."""
    deps = [
        rd / "stroke_reconstruction" / "stroke_manifest.json",
        rd / "stroke_reconstruction" / "ink_mask_topdown_4px_per_mm.png",
        rd / "stroke_reconstruction" / "pen_trajectory_on_paper.csv",
        rd / "se3_refined" / "trajectory_se3_rts.csv",
        rd / "trajectory_final.csv",
    ]
    parts = [str(rd.resolve())]
    for p in deps:
        if p.is_file():
            st = p.stat()
            parts.append(f"{p.name}:{st.st_mtime_ns}:{st.st_size}")
    return hashlib.sha256("|".join(parts).encode("utf-8")).hexdigest()[:16]


def _disk_cache_paths(tool_root: Path, rd: Path, cfg_sig: str) -> Tuple[Path, Path]:
    key = hashlib.sha256(f"{_DISK_CACHE_VERSION}|{_run_files_sig(rd)}|{cfg_sig}".encode("utf-8")).hexdigest()[:24]
    cdir = Path(tool_root) / "outputs" / "_cache"
    return cdir / f"letter_{key}.npz", cdir / f"letter_{key}.json"


def _load_letter_disk_cache(tool_root: Path, rd: Path, cfg_sig: str) -> Optional[Dict[str, Any]]:
    npz_p, json_p = _disk_cache_paths(tool_root, rd, cfg_sig)
    if not (npz_p.is_file() and json_p.is_file()):
        return None
    try:
        meta = json.loads(json_p.read_text("utf-8"))
        if meta.get("version") != _DISK_CACHE_VERSION:
            return None
        with np.load(npz_p) as z:
            return dict(
                t=np.asarray(z["t"], float),
                P=np.asarray(z["P"], float),
                A=np.asarray(z["A"], float),
                box=np.asarray(z["box"], float),
                ink_box=np.asarray(z["ink_box"], float),
                body_box=np.asarray(z["body_box"], float),
                body_h=float(meta["body_h"]),
                body_w=float(meta["body_w"]),
                interp_method=meta.get("interp_method"),
                interp_check=meta.get("interp_check"),
                path_select=dict(meta.get("path_select") or {}),
                tracking_denoise=list(meta.get("tracking_denoise") or []),
                tilt_clamp=dict(meta.get("tilt_clamp") or {}),
            )
    except Exception:
        return None


def _save_letter_disk_cache(tool_root: Path, rd: Path, cfg_sig: str, entry: Dict[str, Any]) -> None:
    try:
        npz_p, json_p = _disk_cache_paths(tool_root, rd, cfg_sig)
        npz_p.parent.mkdir(parents=True, exist_ok=True)
        np.savez(
            npz_p,
            t=np.asarray(entry["t"], float),
            P=np.asarray(entry["P"], float),
            A=np.asarray(entry["A"], float),
            box=np.asarray(entry["box"], float),
            ink_box=np.asarray(entry["ink_box"], float),
            body_box=np.asarray(entry["body_box"], float),
        )
        meta = dict(
            version=_DISK_CACHE_VERSION,
            run_dir=str(rd.resolve()),
            cfg_sig=cfg_sig,
            body_h=float(entry["body_h"]),
            body_w=float(entry["body_w"]),
            interp_method=entry.get("interp_method"),
            interp_check=entry.get("interp_check"),
            path_select=entry.get("path_select"),
            tracking_denoise=entry.get("tracking_denoise") or [],
            tilt_clamp=entry.get("tilt_clamp") or {},
        )
        json_p.write_text(json.dumps(meta, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    except Exception:
        pass

DESCENDER_LETTERS = {"G", "P", "Y", "Q", "J"}
DESCENDER_BOWL_FRAC = 0.55      # bowl of g/p/y = upper ~55 % of the body (lowercase forms written in the videos)
SHEETS_MM = {"A4": (210.0, 297.0), "A5": (148.0, 210.0), "A3": (297.0, 420.0)}
LAYOUT_DEFAULTS: Dict[str, Any] = dict(
    letter_height_mm=40.0,      # height of the letter BODY (main stroke; hats/horns/dots extra), 0 = written size
    scale_mode="common",        # common: one factor for the whole text (keeps the hand's proportions); each: every body = height
    scale_z=True,               # scale the pressing depth with the letter (smaller letter -> thinner stroke)
    gap_mm=8.0, space_mm=25.0, line_gap_mm=15.0,
    align="baseline",           # baseline: letters sit on one line (descenders g/p/y go below); body: body centres;
                                # bottom: body bottoms; center: whole-ink centres
    sheet="A4", sheet_orientation="landscape", margin_mm=15.0,
    wrap=True,                  # new line when the next letter would leave the printable width of the sheet
    fit_to_sheet=True,          # shrink everything (x, y and press) if the text still does not fit
    max_line_mm=0.0,            # 0 = printable width of the sheet
    direction="LTR",            # left -> right as read; text block centred on the sheet
    travel_speed_mm_s=60.0)


def tokenize(text: str) -> List[str]:
    """Characters of the text as catalog labels (NFC, upper case); ' ' = word space; newline = line break."""
    from ..dung_chung.vietnamese_diacritics import normalize_vietnamese_text
    out = []
    for ch in normalize_vietnamese_text(text):
        if ch == "\n":
            out.append("\n")
        elif ch.isspace():
            out.append(" ")
        else:
            out.append(unicodedata.normalize("NFC", ch.upper()))
    return out


def _resolve_token_runs(
    tool_root: Path,
    tok: str,
    data_root: Optional[Path | str] = None,
    run_dirs: Optional[Dict[str, Path]] = None,
) -> Dict[str, Any]:
    """V33: Resolve a single NFC uppercase token to either:
    - DIRECT recorded sample (A..Z, Ă, Â, Đ, Ê, Ô, Ơ, Ư, H, Q, or explicit DAU_*)
    - TONED Vietnamese character = recorded base_letter + recorded tone_key (DAU_SAC/HUYEN/HOI/NGA/NANG)
    Returns ok=False with exact missing part flags (never silently skips any character)."""
    from ..dung_chung.vietnamese_diacritics import decompose_vietnamese_char

    rd = Path(run_dirs[tok]) if run_dirs and tok in run_dirs else None
    how = "GIVEN"
    if rd is None:
        rd, how = resolve_letter_run(tool_root, tok, data_root=data_root)
    if rd is not None:
        return dict(
            ok=True, kind="DIRECT", token=tok, base_tok=tok,
            base_rd=rd, base_how=how, tone_key=None, tone_rd=None, tone_how=None, dec=None,
        )
    dec = decompose_vietnamese_char(tok)
    if dec.get("tone_key"):
        base_tok = dec["base_letter"]
        tone_key = dec["tone_key"]
        rd_b = Path(run_dirs[base_tok]) if run_dirs and base_tok in run_dirs else None
        how_b = "GIVEN"
        if rd_b is None:
            rd_b, how_b = resolve_letter_run(tool_root, base_tok, data_root=data_root)
        rd_t = Path(run_dirs[tone_key]) if run_dirs and tone_key in run_dirs else None
        how_t = "GIVEN"
        if rd_t is None:
            rd_t, how_t = resolve_letter_run(tool_root, tone_key, data_root=data_root)
        if rd_b is not None and rd_t is not None:
            return dict(
                ok=True, kind="TONED", token=tok, base_tok=base_tok,
                base_rd=rd_b, base_how=how_b, tone_key=tone_key, tone_rd=rd_t, tone_how=how_t, dec=dec,
            )
        return dict(
            ok=False, kind="MISSING", token=tok,
            missing_base=(rd_b is None), missing_tone=(rd_t is None), dec=dec,
        )
    return dict(ok=False, kind="MISSING", token=tok, missing_base=True, missing_tone=False, dec=dec)


def validate_text_characters(
    tool_root: Path | str,
    text: str,
    data_root: Optional[Path | str] = None,
    run_dirs: Optional[Dict[str, Path]] = None,
) -> Dict[str, Any]:
    """V29/V33: normalize Unicode (NFC), map lowercase->uppercase, split Vietnamese tones via NFD,
    and check recorded video availability for EVERY unique character without silently skipping any character."""
    from ..dung_chung.vietnamese_diacritics import describe_missing_char
    toks = tokenize(text)
    seen = set()
    available: List[str] = []
    missing: List[str] = []
    missing_details: List[str] = []
    for tok in toks:
        if tok in (" ", "\n") or tok in seen:
            continue
        seen.add(tok)
        rr = _resolve_token_runs(Path(tool_root), tok, data_root=data_root, run_dirs=run_dirs)
        if rr["ok"]:
            available.append(tok)
        else:
            missing.append(tok)
            missing_details.append(describe_missing_char(
                tok, missing_base=bool(rr.get("missing_base")), missing_tone=bool(rr.get("missing_tone")),
            ))
    return dict(
        ok=(len(missing) == 0),
        tokens=toks,
        available=available,
        missing=missing,
        missing_details=missing_details,
    )


def ket_qua_root(tool_root: Path | str) -> Path:
    """Gói THU_PHAP_ROBOT: file chạy robot ghi vào thư mục FILE_CHAY_ROBOT cạnh CHUONG_TRINH (nếu có)."""
    pkg_out = Path(tool_root).resolve().parent / "FILE_CHAY_ROBOT"
    return pkg_out if pkg_out.is_dir() else Path(tool_root) / "outputs" / "_ghep_chu"


def _run_ready(rd: Path) -> bool:
    return (rd / "stroke_reconstruction" / "stroke_manifest.json").is_file() and (rd / "manifest.json").is_file()


_CATALOG_CACHE: Dict[str, Any] = {}


def _resolve_in_root(root: Path, label: str) -> Tuple[Optional[Path], str]:
    try:
        from ..dung_chung.catalog import CatalogManager, safe_char_slug
        from ..do_the_but_tu_video.pose_runner import discover_sample_runs
        rkey = str(root.resolve())
        cm = _CATALOG_CACHE.get(rkey)
        if cm is None:
            cm = CatalogManager(root)
            _CATALOG_CACHE[rkey] = cm
        res = cm.search_samples_detailed(label, "KY_TU")
        for s in res.get("exact", []):
            if unicodedata.normalize("NFC", s.get("char_label", "")) != label:
                continue
            mau_id = s.get("mau_id")
            if mau_id:
                sdir = root / "outputs" / safe_char_slug(label) / str(mau_id)
                if sdir.is_dir():
                    cands = sorted((p for p in sdir.glob("run_*") if p.is_dir()), key=lambda p: p.name, reverse=True)
                    for rd in cands:
                        if not _run_ready(rd):
                            continue
                        try:
                            m = json.loads((rd / "manifest.json").read_text("utf-8-sig"))
                        except Exception:
                            continue
                        if (m.get("status") == "COMPLETE"
                                and str(m.get("optimization_stage", "")).lower() == "b1"):
                            return rd, f"CATALOG:{mau_id}"
            for r in discover_sample_runs(root, s):
                rd = Path(r["run_dir"])
                if (r.get("compatible") and r.get("status") == "COMPLETE" and str(r.get("optimization_stage", "")).lower() == "b1"
                        and _run_ready(rd)):
                    return rd, f"CATALOG:{s.get('mau_id')}"
    except Exception:
        pass
    try:
        from ..dung_chung.catalog import safe_char_slug
        base = root / "outputs" / safe_char_slug(label)
        runs = sorted((p for p in base.glob("*/run_*") if _run_ready(p)), key=lambda p: p.name, reverse=True)
        for rd in runs:
            m = json.loads((rd / "manifest.json").read_text("utf-8-sig"))
            if m.get("status") == "COMPLETE":
                return rd, "OUTPUTS_FOLDER_LATEST"
    except Exception:
        pass
    return None, "NOT_FOUND"


def resolve_letter_run(tool_root: Path, label: str, data_root: Optional[Path | str] = None) -> Tuple[Optional[Path], str]:
    """Latest COMPLETE, compatible B1 run of the catalog sample for `label` that has a reconstructed stroke.
    V26_AG: checks `tool_root` first, then read-only `data_root` (or `letter_data_root` from tool_config.json)."""
    tool_root = Path(tool_root)
    dr = Path(data_root) if data_root else None
    if dr is None:
        try:
            cfp = tool_root / "configs" / "tool_config.json"
            if cfp.is_file():
                ldr = json.loads(cfp.read_text("utf-8-sig")).get("robot_d1_export", {}).get("letter_data_root")
                if ldr:
                    dr = Path(ldr)
        except Exception:
            dr = None
    ckey = (str(tool_root.resolve()), str(dr.resolve()) if dr is not None else "", str(label))
    if ckey in _RESOLVE_CACHE:
        rd_c, how_c = _RESOLVE_CACHE[ckey]
        if rd_c is None or _run_ready(rd_c):
            return rd_c, how_c
    rd, how = _resolve_in_root(tool_root, label)
    if rd is not None:
        _RESOLVE_CACHE[ckey] = (rd, how)
        return rd, how
    if dr is not None and dr.is_dir() and dr.resolve() != tool_root.resolve():
        rd2, how2 = _resolve_in_root(dr, label)
        if rd2 is not None:
            res = (rd2, f"READONLY_DATA_ROOT:{how2}")
            _RESOLVE_CACHE[ckey] = res
            return res
    return None, "NOT_FOUND"


def _min_jerk(a: np.ndarray, b: np.ndarray, n: int) -> np.ndarray:
    u = np.linspace(0, 1, max(n, 2))[1:-1]
    s = u ** 3 * (10 - 15 * u + 6 * u * u)
    return a[None] + s[:, None] * (b - a)[None]


def _travel(p0: np.ndarray, a0: np.ndarray, p1: np.ndarray, a1: np.ndarray, lift: float, speed: float,
            hz: float, smooth_arc: bool = True) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Pen-up move between letters in paper frame (z < 0 is above paper).
    V26_AG P2: smooth low cubic-Bezier arch with C1 minimum-jerk axis interpolation (eliminates 90-deg corners
    and cuts air knots while keeping safe clearance above paper)."""
    p0 = np.asarray(p0, float)
    p1 = np.asarray(p1, float)
    a0 = np.asarray(a0, float) / max(float(np.linalg.norm(a0)), 1e-9)
    a1 = np.asarray(a1, float) / max(float(np.linalg.norm(a1)), 1e-9)
    safe = -abs(float(lift))
    if smooth_arc:
        def _air_exit_pt(pt: np.ndarray, ax: np.ndarray, z_air_mm: float = -0.8) -> np.ndarray:
            if float(pt[2]) <= z_air_mm:
                return pt.copy()
            az = max(float(ax[2]), 0.2)
            hit_xy = pt[:2] - ax[:2] * (float(pt[2]) / az)
            return np.array([hit_xy[0] + ax[0] * (z_air_mm / az), hit_xy[1] + ax[1] * (z_air_mm / az), z_air_mm], float)

        def _straight_stub(pa: np.ndarray, pb: np.ndarray, ax: np.ndarray, spd: float, include_start: bool, include_end: bool):
            L = float(np.linalg.norm(pb - pa))
            if L < 1e-6:
                return np.zeros((0, 3)), np.zeros((0, 3)), 0.0
            n_st = max(2, int(math.ceil(L / 0.8)))
            u_s = np.linspace(0.0, 1.0, n_st + 1)
            if not include_start:
                u_s = u_s[1:]
            if not include_end:
                u_s = u_s[:-1]
            if not len(u_s):
                return np.zeros((0, 3)), np.zeros((0, 3)), 0.0
            return pa[None, :] + u_s[:, None] * (pb - pa)[None, :], np.tile(ax, (len(u_s), 1)), max(L / max(spd, 10.0), 0.015 * len(u_s))

        z_air_gate = -0.8
        p0_air = _air_exit_pt(p0, a0, z_air_gate)
        p1_air = _air_exit_pt(p1, a1, z_air_gate)
        P_ex, A_ex, dur_ex = (
            _straight_stub(p0, p0_air, a0, max(speed, 20.0), include_start=False, include_end=True)
            if float(p0[2]) > z_air_gate else (np.zeros((0, 3)), np.zeros((0, 3)), 0.0)
        )
        P_en, A_en, dur_en = (
            _straight_stub(p1_air, p1, a1, max(speed, 20.0), include_start=True, include_end=False)
            if float(p1[2]) > z_air_gate else (np.zeros((0, 3)), np.zeros((0, 3)), 0.0)
        )

        z_hi = min(float(p0_air[2]), float(p1_air[2]), safe)
        xy_d = float(np.linalg.norm(p1_air[:2] - p0_air[:2]))
        if xy_d < 1e-6 and abs(float(p1_air[2] - p0_air[2])) < 1e-6 and not len(P_ex) and not len(P_en):
            return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros(0)
        # Control points pull 22% inward horizontally at arch height z_hi for a smooth corner-free bridge
        c1 = np.array([p0_air[0] + 0.22 * (p1_air[0] - p0_air[0]), p0_air[1] + 0.22 * (p1_air[1] - p0_air[1]), z_hi])
        c2 = np.array([p1_air[0] - 0.22 * (p1_air[0] - p0_air[0]), p1_air[1] - 0.22 * (p1_air[1] - p0_air[1]), z_hi])
        L_est = float(np.linalg.norm(c1 - p0_air)) + float(np.linalg.norm(c2 - c1)) + float(np.linalg.norm(p1_air - c2))
        dur = max(1.4 * L_est / max(speed, 10.0), 0.22)
        n = max(int(math.ceil(dur * hz)), int(math.ceil(L_est / 1.5)), 10)
        u = np.linspace(0.0, 1.0, n + 1)[1:-1]
        om = 1.0 - u
        P_mid = (
            (om ** 3)[:, None] * p0_air
            + (3.0 * om ** 2 * u)[:, None] * c1
            + (3.0 * om * u ** 2)[:, None] * c2
            + (u ** 3)[:, None] * p1_air
        )
        z_line = p0_air[2] + u * (p1_air[2] - p0_air[2])
        P_mid[:, 2] = np.minimum(P_mid[:, 2], np.minimum(z_line, -min(abs(float(lift)), 6.0) * np.sin(np.pi * u) ** 0.4))
        pts_full = np.vstack([p0_air[None, :], P_mid, p1_air[None, :]])
        ds_arc = np.linalg.norm(np.diff(pts_full, axis=0), axis=1)
        s_cum = np.r_[0.0, np.cumsum(ds_arc)]
        s_ang = s_cum[1:-1] / max(float(s_cum[-1]), 1e-9)
        A_mid = np.array([_slerp_unit(a0, a1, float(f)) for f in s_ang])

        P_parts, A_parts, T_parts = [], [], []
        t_off = 0.0
        if len(P_ex):
            P_parts.append(P_ex); A_parts.append(A_ex); T_parts.append(t_off + np.linspace(0.0, dur_ex, len(P_ex), endpoint=True))
            t_off += dur_ex + 1.0 / max(hz, 1.0)
        T_mid = t_off + u * dur
        P_parts.append(P_mid); A_parts.append(A_mid); T_parts.append(T_mid)
        t_off = float(T_mid[-1]) + 1.0 / max(hz, 1.0)
        if len(P_en):
            P_parts.append(P_en); A_parts.append(A_en); T_parts.append(t_off + np.linspace(0.0, dur_en, len(P_en), endpoint=False))
        return np.vstack(P_parts), np.vstack(A_parts), np.concatenate(T_parts)

    up0 = np.array([p0[0], p0[1], min(p0[2], safe)])
    up1 = np.array([p1[0], p1[1], min(p1[2], safe)])
    legs = [(p0, up0), (up0, up1), (up1, p1)]
    P, A, T = [], [], []
    t = 0.0
    total = sum(np.linalg.norm(b - a) for a, b in legs)
    done = 0.0
    for a, b in legs:
        L = float(np.linalg.norm(b - a))
        if L < 1e-6:
            continue
        dur = max(L / speed * 1.875, 0.15)
        n = max(int(dur * hz), 2)
        seg = _min_jerk(a, b, n + 1)
        for k, q in enumerate(seg, start=1):
            frac = (done + L * k / (len(seg) + 1)) / max(total, 1e-9)
            P.append(q)
            A.append(_slerp_unit(a0, a1, frac))
            T.append(t + dur * k / (len(seg) + 1))
        P.append(b)
        A.append(_slerp_unit(a0, a1, (done + L) / max(total, 1e-9)))
        t += dur
        T.append(t)
        done += L
    if not P:
        return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros(0)
    return np.array(P[:-1]), np.array(A[:-1]), np.array(T[:-1])


def _load_single_run_entry(
    tool_root: Path,
    rd: Path,
    cfg_letter: Dict[str, Any],
    cfg_sig: str,
    Rr: np.ndarray,
    use_disk_cache: bool = True,
) -> Dict[str, Any]:
    """Load and cache a single recorded letter or tone-mark trajectory in reading coordinates (+x right, +y down)."""
    from .robot_d1_export import letter_body_box
    ckey = f"{rd.resolve()}|{cfg_sig}"
    cached = _LETTER_CACHE.get(ckey)
    if cached is None and use_disk_cache:
        cached = _load_letter_disk_cache(tool_root, rd, cfg_sig)
        if cached is not None:
            _LETTER_CACHE[ckey] = cached
            while len(_LETTER_CACHE) > _LETTER_CACHE_MAX:
                _LETTER_CACHE.popitem(last=False)
    if cached is not None:
        _LETTER_CACHE.move_to_end(ckey)
        return cached
    D = _load_run(rd)
    from .path_select import select_expressive_path
    tr, path_sel = select_expressive_path(D, cfg_letter, rd)
    method = tr.get("interp_method")
    bb = letter_body_box(D)
    corners = lambda lo, hi: (np.array([[lo[0], lo[1], 0], [hi[0], lo[1], 0], [lo[0], hi[1], 0], [hi[0], hi[1], 0]]) @ Rr.T)[:, :2]
    body = corners(bb["body_lo"], bb["body_hi"])
    allc = corners(bb["all_lo"], bb["all_hi"])
    if D.get("ink_mask") is not None and np.any(D["ink_mask"] > 0):
        ys, xs = np.nonzero(D["ink_mask"] > 0)
        ppm = 4.0
        inkc = corners(np.array([xs.min() / ppm, ys.min() / ppm]), np.array([xs.max() / ppm, ys.max() / ppm]))
    else:
        inkc = allc
    b_lo, b_hi = body.min(axis=0), body.max(axis=0)
    a_lo, a_hi = allc.min(axis=0), allc.max(axis=0)
    i_lo, i_hi = inkc.min(axis=0), inkc.max(axis=0)
    c = (b_lo + b_hi) / 2.0
    P = tr["P"] @ Rr.T
    P[:, :2] -= c
    entry = dict(
        t=tr["t"] - tr["t"][0], P=P, A=tr["A"] @ Rr.T,
        body_h=float(b_hi[1] - b_lo[1]), body_w=float(b_hi[0] - b_lo[0]),
        box=np.r_[a_lo - c, a_hi - c], ink_box=np.r_[i_lo - c, i_hi - c], body_box=np.r_[b_lo - c, b_hi - c],
        interp_method=method, interp_check=tr.get("interp_check"),
        path_select={k: path_sel.get(k) for k in ("status", "chosen", "scores")},
        tracking_denoise=list(tr.get("tracking_denoise") or []),
        tilt_clamp=dict(tr.get("tilt_clamp") or {}),
    )
    _LETTER_CACHE[ckey] = entry
    while len(_LETTER_CACHE) > _LETTER_CACHE_MAX:
        _LETTER_CACHE.popitem(last=False)
    if use_disk_cache:
        _save_letter_disk_cache(tool_root, rd, cfg_sig, entry)
    return entry


def _attach_tone_to_letter(
    base_entry: Dict[str, Any],
    tone_entry: Dict[str, Any],
    dec: Dict[str, Any],
    cfg: Dict[str, Any],
    lay: Dict[str, Any],
    hz: float,
    est_letter_scale: float = 0.25,
) -> Dict[str, Any]:
    """V33: Attach a REAL RECORDED tone-mark trajectory (`DAU_SAC/HUYEN/HOI/NGA/NANG`) onto a base letter
    in unscaled reading coordinates (+x right, +y down), preserving true video pen angle (k=1.0),
    scaling proportionally with the base letter, and enforcing vertical clearance >= min_ink_gap_mm."""
    from ..dung_chung.vietnamese_diacritics import compute_tone_placement_box

    b_ink = np.asarray(base_entry["ink_box"], float)
    b_body = np.asarray(base_entry["body_box"], float)
    b_box = np.asarray(base_entry["box"], float)
    t_ink = np.asarray(tone_entry["ink_box"], float)
    tw_t = max(float(t_ink[2] - t_ink[0]), 1.0)
    th_t = max(float(t_ink[3] - t_ink[1]), 1.0)
    tcx = 0.5 * float(t_ink[0] + t_ink[2])
    tcy = 0.5 * float(t_ink[1] + t_ink[3])
    aspect_t = tw_t / th_t

    min_gap_final = float(cfg.get("min_ink_gap_mm", 3.0))
    # Guarantee scaled clearance >= min_ink_gap_mm even for compact letters (e.g. 30-40 mm)
    min_gap_unscaled = min_gap_final / max(float(est_letter_scale), 0.14)

    place = compute_tone_placement_box(
        tuple(b_ink.tolist()),
        tuple(b_body.tolist()),
        dec["tone_key"],
        has_hat_or_horn=bool(dec.get("has_hat_or_horn", False)),
        y_down=True,
        min_gap_mm=min_gap_unscaled,
        tone_aspect_wh=aspect_t,
    )
    target_h = float(place["target_height_mm"])
    cx_t, cy_t = float(place["anchor_xy_mm"][0]), float(place["anchor_xy_mm"][1])
    s_tone = target_h / th_t

    # Pre-scale tone trajectory in unscaled letter coordinates (keeping true video angle k=1.0 untouched!)
    cfg_tone_pre = dict(
        cfg,
        press_scale=1.0,
        adaptive_lift=False,
        small_letter_tuning=False,
        stabilize_touchdown_lift_angles=False,
        lock_true_video_angle=True,
        small_axis_smooth_mm=0.0,
        small_tilt_vertical_bias=0.0,
    )
    sc_t = scale_trajectory(
        dict(P=tone_entry["P"].copy(), A=tone_entry["A"].copy()),
        np.array([tcx, tcy], float),
        s_tone,
        bool(lay.get("scale_z", True)),
        cfg_tone_pre,
    )
    P_t = sc_t["P"].copy()
    A_t = sc_t["A"].copy()
    t_t = tone_entry["t"].copy()
    P_t[:, 0] += cx_t - tcx
    P_t[:, 1] += cy_t - tcy

    # Exact placed tone ink box in unscaled base-letter coordinates
    half_w = 0.5 * tw_t * s_tone
    half_h = 0.5 * th_t * s_tone
    tone_ink_box = np.array([cx_t - half_w, cy_t - half_h, cx_t + half_w, cy_t + half_h], float)
    # Also ensure actual tone on-paper hit points stay inside tone_ink_box and strictly clear base_ink_box
    on_t = np.flatnonzero(P_t[:, 2] > 0.01)
    if len(on_t) > 0:
        hit_t = P_t[on_t, :2] - A_t[on_t, :2] * (P_t[on_t, 2] / np.maximum(A_t[on_t, 2], 0.2))[:, None]
        tone_ink_box = np.array([
            min(float(tone_ink_box[0]), float(hit_t[:, 0].min())),
            min(float(tone_ink_box[1]), float(hit_t[:, 1].min())),
            max(float(tone_ink_box[2]), float(hit_t[:, 0].max())),
            max(float(tone_ink_box[3]), float(hit_t[:, 1].max())),
        ], float)
        # Re-verify strict vertical clearance if stroke tip/bend extended slightly past ink_mask bbox
        if place["zone"] == "ABOVE":
            need_dy = (float(b_ink[1]) - float(place["gap_mm"])) - float(tone_ink_box[3])
            if need_dy < 0.0:
                P_t[:, 1] += need_dy
                tone_ink_box[1] += need_dy
                tone_ink_box[3] += need_dy
                cy_t += need_dy
        else:
            need_dy = (float(b_ink[3]) + float(place["gap_mm"])) - float(tone_ink_box[1])
            if need_dy > 0.0:
                P_t[:, 1] += need_dy
                tone_ink_box[1] += need_dy
                tone_ink_box[3] += need_dy
                cy_t += need_dy

    # Concatenate tone stroke AFTER base letter strokes with a clean pen-up air bridge
    P_b = base_entry["P"].copy()
    A_b = base_entry["A"].copy()
    t_b = base_entry["t"].copy()
    on_b = np.flatnonzero(P_b[:, 2] > 0.01)
    if len(on_b) >= 1:
        i1_b = int(on_b[-1]) + 1
        P_b, A_b, t_b = P_b[:i1_b], A_b[:i1_b], t_b[:i1_b]
    if len(on_t) >= 1:
        i0_t = int(on_t[0])
        P_t, A_t, t_t = P_t[i0_t:], A_t[i0_t:], t_t[i0_t:] - t_t[i0_t]

    lift_bridge = max(float(cfg.get("lift_mm", 25.0)), 14.0)
    Pt_tr, At_tr, Tt_tr = _travel(
        P_b[-1], A_b[-1], P_t[0], A_t[0],
        lift=lift_bridge, speed=float(lay.get("travel_speed_mm_s", 60.0)),
        hz=hz, smooth_arc=True,
    )
    t_off = float(t_b[-1]) if len(t_b) else 0.0
    if len(Pt_tr):
        dt_tr = float(Tt_tr[-1]) + 1.0 / hz
        P_comb = np.vstack([P_b, Pt_tr, P_t])
        A_comb = np.vstack([A_b, At_tr, A_t])
        t_comb = np.concatenate([t_b, t_off + Tt_tr, t_off + dt_tr + t_t])
    else:
        P_comb = np.vstack([P_b, P_t])
        A_comb = np.vstack([A_b, A_t])
        t_comb = np.concatenate([t_b, t_off + 1.0 / hz + t_t])

    comb_ink_box = np.array([
        min(float(b_ink[0]), float(tone_ink_box[0])),
        min(float(b_ink[1]), float(tone_ink_box[1])),
        max(float(b_ink[2]), float(tone_ink_box[2])),
        max(float(b_ink[3]), float(tone_ink_box[3])),
    ], float)
    comb_box = np.array([
        min(float(b_box[0]), float(tone_ink_box[0])),
        min(float(b_box[1]), float(tone_ink_box[1])),
        max(float(b_box[2]), float(tone_ink_box[2])),
        max(float(b_box[3]), float(tone_ink_box[3])),
    ], float)

    gap_unscaled_actual = (
        float(b_ink[1] - tone_ink_box[3]) if place["zone"] == "ABOVE"
        else float(tone_ink_box[1] - b_ink[3])
    )
    tone_meta = dict(
        base_letter=dec["base_letter"],
        tone_key=dec["tone_key"],
        tone_name_vi=dec["tone_name_vi"],
        zone=place["zone"],
        has_hat_or_horn=bool(dec.get("has_hat_or_horn", False)),
        tone_scale_relative=round(float(s_tone), 4),
        anchor_xy_unscaled=[round(cx_t, 2), round(cy_t, 2)],
        base_ink_box_unscaled=[round(float(v), 2) for v in b_ink],
        tone_ink_box_unscaled=[round(float(v), 2) for v in tone_ink_box],
        gap_unscaled_mm=round(gap_unscaled_actual, 3),
        synthetic_strokes_allowed=False,
    )
    return dict(
        t=t_comb, P=P_comb, A=A_comb,
        base_P=base_entry["P"].copy(), base_A=base_entry["A"].copy(),
        body_h=base_entry["body_h"], body_w=base_entry["body_w"],
        box=comb_box, ink_box=comb_ink_box, body_box=b_body.copy(),
        base_ink_box=b_ink.copy(),
        interp_method=base_entry["interp_method"],
        interp_check=base_entry["interp_check"],
        path_select=dict(base_entry["path_select"]),
        tracking_denoise=list(base_entry.get("tracking_denoise") or []) + list(tone_entry.get("tracking_denoise") or []),
        tilt_clamp=dict(
            limit_deg=float((base_entry.get("tilt_clamp") or {}).get("limit_deg", cfg.get("max_tilt_deg", 45.0))),
            clamped_samples=int((base_entry.get("tilt_clamp") or {}).get("clamped_samples", 0)) + int((tone_entry.get("tilt_clamp") or {}).get("clamped_samples", 0)),
            total_on_paper_samples=int((base_entry.get("tilt_clamp") or {}).get("total_on_paper_samples", 0)) + int((tone_entry.get("tilt_clamp") or {}).get("total_on_paper_samples", 0)),
            max_raw_deg=round(max(float((base_entry.get("tilt_clamp") or {}).get("max_raw_deg", 0.0)), float((tone_entry.get("tilt_clamp") or {}).get("max_raw_deg", 0.0))), 2),
        ),
        tone_placement=tone_meta,
    )


def compose_text(tool_root: Path | str, text: str, mode: str = "EXPRESSIVE", config: Optional[Dict[str, Any]] = None,
                 layout: Optional[Dict[str, Any]] = None, out_dir: Optional[Path] = None, check_ik: bool = True,
                 run_dirs: Optional[Dict[str, Path]] = None) -> Dict[str, Any]:
    """Build ONE robot Excel writing `text` (one letter or many) with the optimised path of every letter
    (quintic smoothing per pen-down run, press from the ink width, measured tilt and speed) + a simulation picture.
    `mode` is kept for old callers and ignored."""
    mode = "EXPRESSIVE"
    tool_root = Path(tool_root)
    cfg = dict(DEFAULTS)
    cfg.update(config or {})
    if cfg.get("use_v22_planner", True) is not False:
        sp_cfg = float(cfg.get("v22_speed_scale", 1.0))
        if not (0.3 - 1e-9 <= sp_cfg <= 1.0 + 1e-9):
            raise ValueError(f"Tốc độ chạy (×) phải trong [0,3; 1,0] (nhận {sp_cfg:g})")
        cfg["v22_speed_scale"] = round(sp_cfg, 4)
    lay = dict(LAYOUT_DEFAULTS)
    for k in ("sheet", "sheet_orientation", "margin_mm"):       # sheet set-up saved with the robot placement
        if k in cfg:
            lay[k] = cfg[k]
    if "compose_line_gap_mm" in cfg:
        lay["line_gap_mm"] = float(cfg["compose_line_gap_mm"])
    lay.update(layout or {})
    hz = float(cfg.get("sample_hz", 60.0))
    toks = tokenize(text)
    if not any(t not in (" ", "\n") for t in toks):
        raise ValueError("Chưa nhập chữ nào")

    # 1. per-letter trajectories, turned to the READING frame (x = reading direction, y = down the text) and
    #    centred on the letter body (with in-memory LRU cache so repeated letters are computed once - V26 P4)
    from .robot_d1_export import letter_body_box
    from .expressive_path import EXPRESSIVE_DEFAULTS
    letters: List[Dict[str, Any]] = []
    missing = []
    Rr = paper_to_reading(cfg)
    data_root = cfg.get("letter_data_root")
    # V27 L3: disable in-place TEARDROP loops for real robot export unless explicitly requested,
    # keeping non-looping in-ink edge-offset blob fill (`blob_offset_detour=True`) so IoU never drops > 0.01
    cfg_letter = dict(cfg)
    if not bool(cfg_letter.get("teardrop_for_robot", False)):
        cfg_letter["blob_teardrop_min_radius_mm"] = 0.0
        cfg_letter["blob_offset_detour"] = True
    lcfg_keys = sorted(set(EXPRESSIVE_DEFAULTS) | {"z_press_cap_mm", "max_press_mm", "min_press_mm", "lift_mm",
                                                   "paper_to_reading_deg", "interp_tol_mm", "video_contact_gap_mm",
                                                   "video_light_gap_press", "path_auto_select",
                                                   "denoise_aruco_tracking_glitches"})
    # V42.4: khóa cache chữ phải gồm công tắc/tham số V42 và mã phiên bản thuật toán (trước đây thiếu -> có thể dùng lại kết quả cũ)
    try:
        from .v42_noi_thang import V42_DEFAULTS as _V42D, V42_PHIEN_BAN as _V42V
        cfg_letter.setdefault("_v42_phien_ban", _V42V)
        from ..tach_net_muc.net_tay import ma_phien_ban as _net_tay_ma
        cfg_letter["_net_tay_ma"] = _net_tay_ma()
        lcfg_keys = sorted(set(lcfg_keys) | set(_V42D) | {"_v42_phien_ban", "_net_tay_ma", "net_tay_video"})
    except Exception:
        pass
    cfg_sig = hashlib.sha256(
        json.dumps({k: cfg_letter.get(k) for k in lcfg_keys}, sort_keys=True, default=str).encode()
    ).hexdigest()[:16]

    use_disk_cache = bool(cfg.get("letter_disk_cache", True))
    est_scale_tone = (float(lay["letter_height_mm"]) / 145.0) if float(lay["letter_height_mm"]) > 0 else 0.25
    missing_info: Dict[str, Tuple[bool, bool]] = {}
    for tok in toks:
        if tok in (" ", "\n"):
            letters.append(dict(token=tok))
            continue
        rr_tok = _resolve_token_runs(tool_root, tok, data_root=data_root, run_dirs=run_dirs)
        if not rr_tok["ok"]:
            missing.append(tok)
            missing_info[tok] = (bool(rr_tok.get("missing_base")), bool(rr_tok.get("missing_tone")))
            continue
        base_entry = _load_single_run_entry(tool_root, rr_tok["base_rd"], cfg_letter, cfg_sig, Rr, use_disk_cache)
        if rr_tok["kind"] == "TONED":
            tone_entry = _load_single_run_entry(tool_root, rr_tok["tone_rd"], cfg_letter, cfg_sig, Rr, use_disk_cache)
            comb = _attach_tone_to_letter(base_entry, tone_entry, rr_tok["dec"], cfg, lay, hz, est_letter_scale=est_scale_tone)
            letters.append(dict(
                token=tok, base_token=rr_tok["base_tok"],
                run_dir=str(rr_tok["base_rd"]), resolved_by=f"{rr_tok['base_how']}+{rr_tok['tone_key']}:{rr_tok['tone_how']}",
                tone_run_dir=str(rr_tok["tone_rd"]),
                **comb,
            ))
        else:
            letters.append(dict(
                token=tok, base_token=rr_tok["base_tok"],
                run_dir=str(rr_tok["base_rd"]), resolved_by=rr_tok["base_how"],
                t=base_entry["t"].copy(), P=base_entry["P"].copy(), A=base_entry["A"].copy(),
                body_h=base_entry["body_h"], body_w=base_entry["body_w"],
                box=base_entry["box"].copy(), ink_box=base_entry["ink_box"].copy(), body_box=base_entry["body_box"].copy(),
                interp_method=base_entry["interp_method"], interp_check=base_entry["interp_check"],
                path_select=dict(base_entry["path_select"]),
                tracking_denoise=list(base_entry.get("tracking_denoise") or []),
                tilt_clamp=dict(base_entry.get("tilt_clamp") or {}),
            ))
    if missing:
        from ..dung_chung.vietnamese_diacritics import describe_missing_char
        uniq_miss = list(dict.fromkeys(missing))
        details = "; ".join(
            describe_missing_char(ch, missing_base=missing_info.get(ch, (True, False))[0], missing_tone=missing_info.get(ch, (False, False))[1])
            for ch in uniq_miss
        )
        raise RuntimeError(
            f"Thiếu dữ liệu cho {len(uniq_miss)} ký tự ({', '.join(uniq_miss)}): {details}. "
            "Bộ chữ hiện có: A Ă Â B C D Đ E Ê G H I K L M N O Ô Ơ P Q R S T U Ư V X Y và 5 dấu thanh. Hãy quay thêm chữ mới "
            "hoặc đổi sang chữ đã có trong danh mục."
        )
    real = [L for L in letters if L["token"] not in (" ", "\n")]

    # 2. size: body height -> letter_height_mm (common factor or per letter); x, y and press z scaled together
    fixed_scale = float(lay.get("fixed_scale") or 0.0)
    H_t = float(lay["letter_height_mm"])
    if fixed_scale > 0:
        for L in real:
            L["scale"] = fixed_scale
    elif H_t > 0:
        if lay["scale_mode"] == "each":
            for L in real:
                L["scale"] = H_t / max(L["body_h"], 1e-6)
        else:
            f = H_t / max(float(np.median([L["body_h"] for L in real])), 1e-6)
            for L in real:
                L["scale"] = f
    else:
        for L in real:
            L["scale"] = 1.0
    sheet_wh = SHEETS_MM.get(str(lay["sheet"]).upper(), SHEETS_MM["A4"])
    if lay["sheet_orientation"] == "landscape":
        sheet_wh = (sheet_wh[1], sheet_wh[0])
    Wp = sheet_wh[0] - 2 * float(lay["margin_mm"])
    Hp = sheet_wh[1] - 2 * float(lay["margin_mm"])
    max_line = float(lay["max_line_mm"]) if float(lay["max_line_mm"]) > 0 else Wp
    min_ink_gap = float(cfg.get("min_ink_gap_mm", 3.0))
    lay_eff = dict(lay, min_ink_gap_mm=min_ink_gap, use_ink_box=True)
    lay_pre = dict(lay, min_ink_gap_mm=0.0, use_ink_box=False)
    lim_line = max_line if lay["wrap"] else math.inf

    def _fits_at(sh: float, layout_cfg: Dict[str, Any] = lay_eff, lim_w: float = Wp, lim_h: float = Hp):
        pl, blk = _layout(letters, layout_cfg, sh, lim_line)
        return (blk[2] - blk[0] <= lim_w + 1e-6 and blk[3] - blk[1] <= lim_h + 1e-6), pl, blk

    def _center_placed(pl, blk):
        pl_out = [dict(p_) for p_ in pl]
        off_ = -np.array([(blk[0] + blk[2]) / 2.0, (blk[1] + blk[3]) / 2.0])
        for p_ in pl_out:
            p_["cx"] += off_[0]
            p_["cy"] += off_[1]
            p_["final_body_height_mm"] = round(p_["body_h"] * p_["final_scale"], 2)
        return pl_out

    def _order_placed_letters(pl_in: List[Dict[str, Any]], mode: str) -> Tuple[List[Dict[str, Any]], Dict[str, Any]]:
        """V33(3) Cách 5: Reorder letter/line execution sequence to minimize pen-up air travel WITHOUT
        moving any letter on the sheet and WITHOUT changing stroke order inside any letter."""
        m_ord = str(mode or "LTR").upper()
        n_l = len(pl_in)
        if n_l <= 2 or m_ord in ("LTR", "NONE", "OFF"):
            return pl_in, dict(mode="LTR", reordered=False, air_xy_before_mm=None, air_xy_after_mm=None)

        def _ends_xy(p_item: Dict[str, Any]) -> Tuple[np.ndarray, np.ndarray]:
            Pp = np.asarray(p_item["P"], float)
            on_ = np.flatnonzero(Pp[:, 2] > 0.01)
            i0 = int(on_[0]) if len(on_) else 0
            i1 = int(on_[-1]) if len(on_) else len(Pp) - 1
            sc_ = float(p_item["final_scale"])
            c_xy = np.array([float(p_item["cx"]), float(p_item["cy"])], float)
            return Pp[i0, :2] * sc_ + c_xy, Pp[i1, :2] * sc_ + c_xy

        ends = [_ends_xy(p_) for p_ in pl_in]

        def _air_cost(order_idx: Sequence[int]) -> float:
            return float(sum(np.linalg.norm(ends[order_idx[k + 1]][0] - ends[order_idx[k]][1]) for k in range(len(order_idx) - 1)))

        orig_order = list(range(n_l))
        cost_before = _air_cost(orig_order)

        if m_ord == "BOUSTROPHEDON":
            # Group by line_idx in appearance order; reverse line direction when closer to previous line's end
            by_line: List[List[int]] = []
            last_ln = None
            for idx_k, p_ in enumerate(pl_in):
                ln = p_.get("line_idx", 0)
                if last_ln is None or ln != last_ln:
                    by_line.append([idx_k])
                    last_ln = ln
                else:
                    by_line[-1].append(idx_k)
            order: List[int] = list(by_line[0])
            for ln_grp in by_line[1:]:
                prev_end = ends[order[-1]][1]
                d_fwd = float(np.linalg.norm(ends[ln_grp[0]][0] - prev_end))
                d_rev = float(np.linalg.norm(ends[ln_grp[-1]][0] - prev_end))
                order.extend(ln_grp[::-1] if d_rev + 1e-3 < d_fwd else ln_grp)
        elif m_ord == "SHORTEST_AIR":
            # Greedy nearest-air-jump starting from letter 0, refined by asymmetric 2-opt/or-opt relocations
            unvisited = set(range(1, n_l))
            order = [0]
            while unvisited:
                pe = ends[order[-1]][1]
                nxt = min(unvisited, key=lambda j: float(np.linalg.norm(ends[j][0] - pe)))
                order.append(nxt)
                unvisited.remove(nxt)
            # Local single-letter relocation improvement (preserves start letter 0)
            improved = True
            while improved:
                improved = False
                best_c = _air_cost(order)
                for i in range(1, n_l):
                    node = order[i]
                    rem = order[:i] + order[i + 1:]
                    for pos in range(1, n_l):
                        if pos == i:
                            continue
                        cand = rem[:pos] + [node] + rem[pos:]
                        c_val = _air_cost(cand)
                        if c_val < best_c - 0.5:
                            order = cand
                            best_c = c_val
                            improved = True
                            break
                    if improved:
                        break
        else:
            order = orig_order

        cost_after = _air_cost(order)
        if cost_after >= cost_before - 0.5:
            return pl_in, dict(mode=m_ord, reordered=False, air_xy_before_mm=round(cost_before, 1), air_xy_after_mm=round(cost_before, 1))
        return [pl_in[i] for i in order], dict(
            mode=m_ord, reordered=True,
            order_indices=order,
            air_xy_before_mm=round(cost_before, 1),
            air_xy_after_mm=round(cost_after, 1),
            saved_air_xy_mm=round(cost_before - cost_after, 1),
        )

    def _compact_internal_air_bridges(P_in, A_in, T_in, m2a_in, hop_h, travel_spd, z_spd, hz_v):
        """V33(3) Cách 4: Replace internal pen-up air gaps (between strokes/tones of a scaled letter) with
        compact, straighter low-clearance arches (>= 6.8 mm above paper) + uniform 3D arc-length wrist SLERP.
        On-paper samples (P[:,2] > 0.01) remain 100% BIT-IDENTICAL (0.000 mm / 0.000 deg change!)."""
        from .expressive_path import _smooth_air_arch
        on = P_in[:, 2] > 0.01
        idx_on = np.flatnonzero(on)
        if len(idx_on) < 2:
            return P_in, A_in, T_in, m2a_in
        runs = np.split(idx_on, np.flatnonzero(np.diff(idx_on) > 1) + 1)
        if len(runs) <= 1:
            return P_in, A_in, T_in, m2a_in
        Pc, Ac, Tc, Mc = [], [], [], []
        t_acc = 0.0
        # Preserve any leading air before first run untouched
        r0_start = int(runs[0][0])
        if r0_start > 0:
            Pc.append(P_in[:r0_start])
            Ac.append(A_in[:r0_start])
            dt_lead = T_in[:r0_start] - T_in[0]
            Tc.append(t_acc + dt_lead)
            Mc.append(m2a_in[:r0_start])
            t_acc = float(Tc[-1][-1]) + max(float(T_in[r0_start] - T_in[r0_start - 1]), 1.0 / hz_v)
        for k_r, r in enumerate(runs):
            i0, i1 = int(r[0]), int(r[-1]) + 1
            if k_r > 0:
                p_prev = Pc[-1][-1]
                a_prev = Ac[-1][-1]
                t_prev = (Pc[-1][-1] - Pc[-1][max(0, len(Pc[-1]) - 4)]) if len(Pc[-1]) >= 2 else None
                t_next = (P_in[min(i0 + 3, i1 - 1)] - P_in[i0]) if (i1 - i0) >= 2 else None
                bp, ba, bt = _smooth_air_arch(
                    p_prev, a_prev, P_in[i0], A_in[i0], hop_h, travel_spd, z_spd, hz_v,
                    tan0=t_prev, tan1=t_next, compact=True,
                )
                if len(bp):
                    Pc.append(bp)
                    Ac.append(ba)
                    Tc.append(t_acc + bt)
                    Mc.append(np.zeros(len(bp), dtype=bool))
                    t_acc += float(bt[-1]) + 1.0 / hz_v
            dt_r = T_in[i0:i1] - T_in[i0]
            Pc.append(P_in[i0:i1])
            Ac.append(A_in[i0:i1])
            Tc.append(t_acc + dt_r)
            Mc.append(m2a_in[i0:i1])
            t_acc = float(Tc[-1][-1]) + 1.0 / hz_v
        # Preserve any trailing air after last run untouched
        rl_end = int(runs[-1][-1]) + 1
        if rl_end < len(P_in):
            dt_tail = T_in[rl_end:] - T_in[rl_end]
            Pc.append(P_in[rl_end:])
            Ac.append(A_in[rl_end:])
            Tc.append(t_acc + dt_tail)
            Mc.append(m2a_in[rl_end:])
        return np.vstack(Pc), np.vstack(Ac), np.concatenate(Tc), np.concatenate(Mc)

    def _assemble_trajectory(pl_list, cfg_in):
        from .robot_d1_export import effective_d1_step, small_letter_settings
        from .expressive_path import retime_scaled, _smooth_air_arch
        bf = [p_["body_h"] * p_["final_scale"] for p_ in pl_list]
        cfg_out = dict(cfg_in, d1_step_mm=effective_d1_step(
            float(np.median(bf)) if (bf and float(lay["letter_height_mm"]) > 0) else 0.0, cfg_in))
        sm_info: List[Dict[str, Any]] = []
        fs_ = [p_["final_scale"] for p_ in pl_list]
        lift_tr = float(cfg_out["lift_mm"]) * (small_letter_settings(max(fs_), cfg_out)["lift_ratio"] if fs_ else 1.0)
        if bool(cfg_out.get("adaptive_lift", True)):
            lift_tr = min(
                lift_tr,
                max(float(cfg_out.get("adaptive_lift_min_mm", 6.0)),
                    float(cfg_out.get("adaptive_lift_press_factor", 1.5)) * effective_max_press(cfg_out)),
            )
        u_arch = bool(cfg_out.get("letter_smooth_arc", cfg_out.get("air_smooth_arc", True)))
        compact_air = bool(cfg_out.get("compact_air_bridges", True))
        compact_air_h = max(float(cfg_out.get("compact_air_clearance_mm", 6.8)), 6.5)
        adapt_min_ = float(cfg_out.get("adaptive_lift_min_mm", 6.0))
        adapt_fac_ = float(cfg_out.get("adaptive_lift_press_factor", 1.5))
        Ps_, As_, Ts_, adj2a_ = [], [], [], []
        t_cur = 0.0
        prev_st = None
        st_idx = []
        n_pl = len(pl_list)
        td_events: List[Dict[str, Any]] = []
        td_seen = set()
        for idx_p, p in enumerate(pl_list):
            for ev in (p.get("tracking_denoise") or []):
                ekey = (p.get("token"), ev.get("span"), tuple(ev.get("frame_ids") or ()))
                if ekey not in td_seen:
                    td_seen.add(ekey)
                    td_events.append(dict(token=p.get("token"), **ev))
            sc_ = scale_trajectory(dict(P=p["P"], A=p["A"]), np.zeros(2), p["final_scale"], bool(lay["scale_z"]), cfg_out)
            P = sc_["P"]
            A = sc_["A"]
            m2a = np.asarray(sc_.get("touchdown_lift_adjusted_mask", np.zeros(len(P), dtype=bool)), dtype=bool)
            tt_p = retime_scaled(p["t"], p["P"], p["final_scale"])
            sm_info.append(dict(token=p.get("token"), **sc_.get("small_letter", {})))
            P[:, 0] += p["cx"]
            P[:, 1] += p["cy"]
            # V28 A3: when bridging directly with a smooth arch between consecutive letters, drop redundant
            # interior vertical stubs (keep full vertical approach on first letter and full vertical lift on last)
            if u_arch and n_pl > 1:
                on_idx = np.flatnonzero(P[:, 2] > 0.01)
                if len(on_idx) >= 2:
                    i0 = int(on_idx[0]) if idx_p > 0 else 0
                    i1 = int(on_idx[-1]) + 1 if idx_p < n_pl - 1 else len(P)
                    P, A, tt_p = P[i0:i1], A[i0:i1], tt_p[i0:i1] - tt_p[i0]
                    m2a = m2a[i0:i1]
            # V33(3) Cách 4: compact internal air bridges (strokes + tone marks) to exact safe low arch (>= 6.8 mm)
            if u_arch and compact_air:
                P, A, tt_p, m2a = _compact_internal_air_bridges(
                    P, A, tt_p, m2a, compact_air_h,
                    float(lay["travel_speed_mm_s"]), float(cfg_out.get("z_speed_mm_s", 20.0)), hz,
                )
            tan_s = (P[min(3, len(P) - 1)] - P[0]) if len(P) >= 2 else None
            tan_e = (P[-1] - P[max(0, len(P) - 4)]) if len(P) >= 2 else None
            if prev_st is not None:
                prev_p, prev_a, prev_tan = prev_st
                if u_arch and prev_p[2] > 0.0 and P[0, 2] > 0.0:
                    if compact_air:
                        hop_h = compact_air_h
                    else:
                        hop_h = max(adapt_min_, adapt_fac_ * max(float(prev_p[2]), float(P[0, 2])))
                    tp, ta, tt = _smooth_air_arch(
                        prev_p, prev_a, P[0], A[0], hop_h,
                        float(lay["travel_speed_mm_s"]), float(cfg_out.get("z_speed_mm_s", 20.0)),
                        hz, tan0=prev_tan, tan1=tan_s, compact=compact_air,
                    )
                else:
                    tp, ta, tt = _travel(prev_p, prev_a, P[0], A[0], lift_tr, float(lay["travel_speed_mm_s"]),
                                         hz, smooth_arc=u_arch)
                if len(tp):
                    Ps_.append(tp)
                    As_.append(ta)
                    Ts_.append(t_cur + tt)
                    adj2a_.append(np.zeros(len(tp), dtype=bool))
                    t_cur += float(tt[-1]) + 1.0 / hz
            st_idx.append(int(sum(len(x) for x in Ps_)))
            Ps_.append(P)
            As_.append(A)
            Ts_.append(t_cur + tt_p)
            adj2a_.append(m2a)
            t_cur = float(Ts_[-1][-1]) + 1.0 / hz
            prev_st = (P[-1], A[-1], tan_e)
        tr_out = dict(t=np.concatenate(Ts_), P=np.vstack(Ps_), A=np.vstack(As_))
        adj2a_pre = np.concatenate(adj2a_) if adj2a_ else np.zeros(len(tr_out["P"]), dtype=bool)
        allxy_ = tr_out["P"][:, :2]
        contact_ = tr_out["P"][:, 2] > -1.0
        ref_ = allxy_[contact_] if contact_.any() else allxy_
        dat_out, inf_out = to_robot_rows(tr_out, cfg_out, np.zeros(2), frame="reading")
        dat_out, dip_rep = _insert_ink_dips_robot(dat_out, cfg_out)
        inf_out["ink_dip"] = dip_rep
        inf_out["tracking_denoise"] = td_events
        # Map 2a touchdown/lift mask cleanly onto dat_out rows
        if adj2a_pre.any() and len(dat_out):
            from scipy.spatial import cKDTree
            tf_m = inf_out["T_robot_paper"]
            R_m, t_m = np.asarray(tf_m["R"], float), np.asarray(tf_m["t_mm"], float)
            P_m = tr_out["P"] @ R_m.T + t_m
            P_m[:, 2] += effective_z_offset_mm(cfg_out)
            d_m, idx_m = cKDTree(P_m).query(dat_out[:, :3], k=1)
            inf_out["_adj_mask_2a"] = (d_m <= 0.25) & adj2a_pre[idx_m]
        else:
            inf_out["_adj_mask_2a"] = np.zeros(len(dat_out), dtype=bool)
        if dip_rep.get("dip_count", 0) > 0:
            inf_out["rows"] = int(len(dat_out))
            inf_out["path_length_mm"] = round(float(np.sum(np.linalg.norm(np.diff(dat_out[:, :3], axis=0), axis=1))), 2)
            inf_out["z_robot_mm_min"] = round(float(dat_out[:, 2].min()), 3)
            inf_out["z_robot_mm_max"] = round(float(dat_out[:, 2].max()), 3)
        return tr_out, st_idx, dat_out, inf_out, sm_info, cfg_out, ref_

    def _assemble_with_minimal_angle_filter(pl_list, cfg_in, enable_fallback: bool = True, max_est_s: float = 580.0):
        """V31 Việc 1 + Chỉ đạo 2a/2b/2c — 100% TRUE VIDEO ANGLE LOCKED (k = 1.00, σ = 0.00 mm GLOBALLY):
        - NEVER reduces tilt/rotation (k = 1.00 ALWAYS, vertical_bias = 0.00 ALWAYS).
        - NEVER applies global sigma smoothing across the whole job (σ = 0.00 mm globally!).
        - ALWAYS builds `processed_true_dense` (k = 1.0, σ = 0.0, 2a=OFF) as the immutable reference for B3x.
        - Applies 2a (touchdown/lift rotation moved into air) + 2b (ArUco tracking-glitch SLERP denoise),
          and delegates any remaining spot with B1 Z > 1.6 mm to local 2c (`enforce_local_z_safety`) at the chosen d1."""
        c_true = dict(
            cfg_in,
            lock_true_video_angle=True,
            small_tilt_keep=1.0,
            medium_tilt_keep=1.0,
            small_tilt_vertical_bias=0.0,
            small_axis_smooth_mm=0.0,
        )
        res_raw_ref = _assemble_trajectory(pl_list, dict(c_true, stabilize_touchdown_lift_angles=False))
        processed_true_dense = res_raw_ref[2].copy()
        if bool(cfg_in.get("stabilize_touchdown_lift_angles", True)):
            res_use = _assemble_trajectory(pl_list, dict(c_true, stabilize_touchdown_lift_angles=True))
        else:
            res_use = res_raw_ref
        step0 = float(res_use[5].get("d1_step_mm", 2.0))
        res_use[3]["angle_filter"] = dict(
            level="V31_K100_S0P0",
            tilt_keep=1.0,
            axis_sigma_mm=0.0,
            vertical_bias=0.0,
            d1_chosen_mm=step0,
            touchdown_lift_2a=bool(cfg_in.get("stabilize_touchdown_lift_angles", True)),
            aruco_denoise_2b=bool(cfg_in.get("denoise_aruco_tracking_glitches", True)),
            reason="V31 khóa 100% góc thật video (k=1,0, σ=0,0 mm toàn bài); an toàn Z bằng 2a (hạ/nhấc trên không) + 2b (lọc nhiễu ArUco) + 2c (kẹp cục bộ chỉ tại chỗ vượt 1,6 mm).",
        )
        res_use[3]["_processed_true_dense"] = processed_true_dense
        return res_use

    auto_size_reason = "FIXED_SCALE" if fixed_scale > 0 else "USER_EXACT_HEIGHT_NO_SHRINK"
    auto_size_warning = None
    a4_max_scale = None
    shrink = 1.0
    strict_sheet_bounds = True
    fw_max_segs = int(cfg.get("firmware_max_segments", 30000))
    if fw_max_segs not in (30000, 55000):
        fw_max_segs = 55000 if fw_max_segs >= 55000 else 30000
    cfg["firmware_max_segments"] = fw_max_segs
    # V34: mỗi file <= (giới hạn firmware - 1.000); giữ mặc định 29.000 cho firmware 30k và 54.000 cho firmware 55k
    if config and "max_segments_per_file" in config:
        max_segs_cap = min(int(config["max_segments_per_file"]), fw_max_segs - 1000)
    else:
        max_segs_cap = fw_max_segs - 1000
    cfg["max_segments_per_file"] = max_segs_cap
    if fixed_scale > 0:
        _, placed, block = _fits_at(1.0, lay_eff)
        strict_sheet_bounds = False
    elif H_t > 0:
        if bool(cfg.get("auto_shrink_user_height", False)):
            # Legacy opt-in only (V31 default is False: NEVER auto-shrink user-entered letter_height_mm!)
            if lay["fit_to_sheet"]:
                for _ in range(8):
                    pl_c, blk_c = _layout(letters, lay_pre, shrink, lim_line)
                    bw_c, bh_c = blk_c[2] - blk_c[0], blk_c[3] - blk_c[1]
                    if bw_c <= Wp + 1e-6 and bh_c <= Hp + 1e-6:
                        break
                    shrink *= 0.98 * min(Wp / bw_c, Hp / bh_c, 1.0)
            _, placed, block = _fits_at(shrink, lay_eff)
            auto_size_reason = "LEGACY_AUTO_SHRINK_OPT_IN"
        else:
            # V31 Việc 2: STRICTLY preserve user-chosen letter_height_mm (body_h within +-0.1 mm), NEVER auto-shrink!
            shrink = 1.0
            _, placed, block = _fits_at(1.0, lay_eff)
            bw_u, bh_u = float(block[2] - block[0]), float(block[3] - block[1])
            strict_sheet_bounds = False
            if bw_u > Wp + 1e-6 or bh_u > Hp + 1e-6:
                auto_size_warning = (
                    f"CẢNH BÁO VƯỢT KHỔ {str(lay['sheet']).upper()}: khối chữ {bw_u:.1f}×{bh_u:.1f} mm "
                    f"vượt vùng in {Wp:.0f}×{Hp:.0f} mm (tờ {sheet_wh[0]:.0f}×{sheet_wh[1]:.0f} mm). "
                    f"Giữ nguyên cỡ chữ {H_t:g} mm theo lựa chọn người dùng (không tự co)."
                )
            auto_size_reason = "USER_EXACT_HEIGHT_NO_SHRINK"
    else:
        # V31 Việc 2: Auto-fit A4 (letter_height_mm == 0) — fit A4 printable area AND estimate segments
        # STRICTLY with TRUE VIDEO ANGLE k = 1.0 (NEVER reduced k!)
        ok0, placed, block = _fits_at(1.0, lay_eff)
        if lay["fit_to_sheet"] and not ok0:
            grid = np.linspace(0.02, 1.0, 99)
            best_sh = 0.02
            best_res = _fits_at(best_sh, lay_eff)
            hi_sh = 1.0
            for idx_g, cand_sh in enumerate(grid):
                ok_g, pl_g, blk_g = _fits_at(float(cand_sh), lay_eff)
                if ok_g:
                    best_sh = float(cand_sh)
                    best_res = (ok_g, pl_g, blk_g)
                    hi_sh = float(grid[idx_g + 1]) if idx_g + 1 < len(grid) else 1.0
            lo_b, hi_b = best_sh, hi_sh
            for _ in range(16):
                mid = 0.5 * (lo_b + hi_b)
                ok_m, pl_m, blk_m = _fits_at(mid, lay_eff)
                if ok_m:
                    lo_b = mid
                    best_res = (ok_m, pl_m, blk_m)
                else:
                    hi_b = mid
            shrink = lo_b
            _, placed, block = best_res
        a4_max_scale = round(float(placed[0]["final_scale"]), 4) if placed else 0.0
        auto_size_reason = "AUTO_A4_MAX_FIT_TRUE_ANGLE_K1"
        # Bổ sung V32 (3): Chế độ cỡ 0 = "Tự vừa A4" LUÔN chọn cỡ LỚN NHẤT vừa vùng in A4
        # với góc nghiêng thật k = 1.0, KHÔNG BAO GIỜ co chữ nhỏ lại để ép vừa 1 file.
        # Số file là hệ quả (chia file tại d1 = 3 mm mặc định, lùi 2 mm nếu file nào cần an toàn Z).
        min_nib_h = float(cfg.get("min_recommended_body_height_mm", LAYOUT_DEFAULTS["letter_height_mm"]))
        body_h_auto = float(np.median([p_["body_h"] * p_["final_scale"] for p_ in placed])) if placed else 0.0
        if placed and body_h_auto < min_nib_h - 1e-6:
            auto_size_warning = (
                f"CẢNH BÁO CHỮ NHỎ: cỡ tự vừa {str(lay['sheet']).upper()} là {body_h_auto:.1f} mm "
                f"(< ngưỡng khuyến nghị ngòi bút lông {min_nib_h:g} mm). "
                f"Giữ nguyên cỡ lớn nhất vừa vùng in (không co thêm); cân nhắc giảm số chữ hoặc chọn giấy lớn hơn."
            )

    bw, bh = block[2] - block[0], block[3] - block[1]
    fits = bool(bw <= Wp + 1e-6 and bh <= Hp + 1e-6)
    placed = _center_placed(placed, block)
    layout_check = _check_layout_non_overlap(placed, min_gap_mm=min_ink_gap)
    # V33(3) Cách 5: reorder letter/line travel sequence to shorten pen-up air jumps (positions & internal stroke order untouched!)
    placed, travel_order_info = _order_placed_letters(placed, str(cfg.get("letter_travel_order", "BOUSTROPHEDON")))

    # 3. concatenate with pen-up travel moves (V31 Việc 1 + Chỉ đạo 2a/2b/2c: locked k=1.0, σ=0.0 globally)
    tr, starts, data, info, small_info, cfg, ref = _assemble_with_minimal_angle_filter(
        placed, cfg, enable_fallback=check_ik, max_est_s=max_segs_cap * _SEG_S,
    )
    info["letter_travel_order"] = travel_order_info
    processed_true_dense = info.pop("_processed_true_dense", data.copy())
    adj_mask_2a = info.pop("_adj_mask_2a", np.zeros(len(data), dtype=bool))
    adj_mask_2c = np.zeros(len(data), dtype=bool)
    extra_part_adj_rows = None
    unshaved_dense = data.copy()                          # true un-shaved tool reference curve for B1 audit!
    center = np.zeros(2)                                  # the sheet centre (text block already centred on it)
    body_final = [p_["body_h"] * p_["final_scale"] for p_ in placed]
    body_h_med = round(float(np.median([p_["final_body_height_mm"] for p_ in placed])), 2) if placed else 0.0
    layout_summary = dict(
        final_scale=round(float(placed[0]["final_scale"]), 4) if placed else 0.0,
        body_height_median_mm=body_h_med,
        body_height_min_max_mm=[round(float(min(body_final)), 2), round(float(max(body_final)), 2)] if body_final else [0.0, 0.0],
        size_definition="median(body_h) * final_scale (chiều cao thân chữ, giữ chính xác cỡ nhập V31)",
        a4_max_scale=a4_max_scale,
        auto_size_reason=auto_size_reason,
        auto_size_warning=auto_size_warning,
    )
    control_params = dict(
        letter_height_mm=H_t,
        body_height_median_mm=body_h_med,
        gap_mm=float(lay["gap_mm"]),
        line_gap_mm=float(lay["line_gap_mm"]),
        letter_center_robot_mm=list(cfg["letter_center_robot_mm"]),
        press_scale=float(cfg.get("press_scale", 1.0)),
        z_press_cap_mm=effective_max_press(cfg),
        v22_speed_scale=float(cfg.get("v22_speed_scale", 1.0)),
        dry_run=bool(cfg.get("dry_run", False)),
        size_status=auto_size_warning or ("VỪA KHỔ " + str(lay["sheet"]).upper()),
    )
    info["control_params"] = control_params
    info["v22_speed_scale"] = float(cfg.get("v22_speed_scale", 1.0))
    info["d1_step_mm"] = float(cfg["d1_step_mm"])
    info["small_letter"] = small_info
    info["path_select"] = [dict(token=L["token"], **(L.get("path_select") or {})) for L in real]
    info["layout_check"] = layout_check
    tone_audit = []
    for p_ in placed:
        tp = p_.get("tone_placement")
        if tp:
            sc_f = float(p_["final_scale"])
            gap_mm = round(float(tp["gap_unscaled_mm"]) * sc_f, 2)
            tbox = [round(float(p_["cx"]) + float(tp["tone_ink_box_unscaled"][0]) * sc_f, 2),
                    round(float(p_["cy"]) + float(tp["tone_ink_box_unscaled"][1]) * sc_f, 2),
                    round(float(p_["cx"]) + float(tp["tone_ink_box_unscaled"][2]) * sc_f, 2),
                    round(float(p_["cy"]) + float(tp["tone_ink_box_unscaled"][3]) * sc_f, 2)]
            bbox_s = [round(float(p_["cx"]) + float(tp["base_ink_box_unscaled"][0]) * sc_f, 2),
                      round(float(p_["cy"]) + float(tp["base_ink_box_unscaled"][1]) * sc_f, 2),
                      round(float(p_["cx"]) + float(tp["base_ink_box_unscaled"][2]) * sc_f, 2),
                      round(float(p_["cy"]) + float(tp["base_ink_box_unscaled"][3]) * sc_f, 2)]
            side_ok = (tbox[3] < bbox_s[1] - 1e-3) if tp["zone"] == "ABOVE" else (tbox[1] > bbox_s[3] + 1e-3)
            rec_tp = dict(
                token=p_["token"], base_letter=tp["base_letter"], tone_key=tp["tone_key"],
                zone=tp["zone"], has_hat_or_horn=tp["has_hat_or_horn"],
                gap_final_mm=gap_mm, min_required_gap_mm=float(min_ink_gap),
                passes_clearance=bool(gap_mm >= float(min_ink_gap) - 0.05),
                passes_side=bool(side_ok),
                base_ink_box_mm=bbox_s, tone_ink_box_mm=tbox,
                tone_run_dir=p_.get("tone_run_dir"),
            )
            p_["tone_placement"] = dict(tp, **rec_tp)
            tone_audit.append(rec_tp)
    if tone_audit:
        info["tone_placements"] = dict(
            count=len(tone_audit),
            all_clear=all(x["passes_clearance"] for x in tone_audit),
            all_correct_side=all(x["passes_side"] for x in tone_audit),
            min_gap_mm=round(min(x["gap_final_mm"] for x in tone_audit), 2),
            items=tone_audit,
        )
    stamp = time.strftime("%Y%m%d_%H%M%S")
    from ..dung_chung.catalog import safe_char_slug
    slug = "_".join(safe_char_slug(t) for t in toks if t not in (" ", "\n"))[:80] or "text"
    folder_tag = ""
    if bool(cfg.get("dry_run", False)):
        folder_tag += "_CHAY_KHO"
    if cfg.get("use_v22_planner", True) is not False and float(cfg.get("v22_speed_scale", 1.0)) < 0.999:
        folder_tag += f"_x{float(cfg['v22_speed_scale']):g}"
    out = Path(out_dir) if out_dir else ket_qua_root(tool_root) / f"{slug}{folder_tag}_{stamp}"
    out.mkdir(parents=True, exist_ok=True)
    name = dry_run_filename("chay_quy_dao_robot.xlsx", cfg)
    from ..kiem_quy_dao.v21_plan import v21_ready_rows, resolve_planner_dir, planner_name
    pdir_active = resolve_planner_dir(cfg)
    info["planner_name"] = planner_name(pdir_active)
    info["planner_dir"] = str(pdir_active)
    dense = data                      # tool curve; the Excel gets the d1 knots taken on it
    parts = []
    parts_rows_export: List[np.ndarray] = []
    dense_parts = None
    if check_ik:
        cfg_rt = dict(cfg, max_segments_per_file=max_segs_cap, strict_sheet_bounds=strict_sheet_bounds)
        parts = _realtime_parts(tr, cfg_rt, center, starts, dense, out, info, sheet_wh=sheet_wh)
        if info.get("_force_uniform_used"):
            cfg = dict(cfg, _force_uniform_timing=True)
        dense_parts = info.pop("_dense_parts", None)
        dense = info.pop("_dense_whole", dense)
        m2c_pop = info.pop("_adj_mask_2c", None)
        if m2c_pop is not None:
            adj_mask_2c = np.asarray(m2c_pop, dtype=bool)
        extra_part_adj_rows = info.pop("_extra_part_adj_rows", None)
        unsh_pop = info.pop("_unshaved_dense_safe", None)
        if unsh_pop is not None:
            unshaved_dense = np.asarray(unsh_pop, float)
        if info.get("d1_step_mm") is not None:
            cfg = dict(cfg, d1_step_mm=float(info["d1_step_mm"]))
    if parts:
        name = parts[0]["file"]
        if len(parts) == 1:
            if parts[0].get("step_mm") is not None:
                info["d1_step_mm"] = float(parts[0]["step_mm"])
                cfg = dict(cfg, d1_step_mm=float(parts[0]["step_mm"]))
            if parts[0].get("z_fallback_from_3mm_reason"):
                info["z_fallback_from_3mm_reason"] = parts[0]["z_fallback_from_3mm_reason"]
            info["d1_knots"], info["timer4_v2_1"] = parts[0]["d1_knots"], parts[0]["timer4_v2_1"]
            info["realtime_v2_1"] = parts[0]["realtime_v2_1"]
            info["workspace_safety"] = parts[0].get("workspace_safety")
            info["feasibility"] = parts[0].get("feasibility")
            info["rows"] = parts[0]["rows"]
            data = parts[0].pop("_rows_out", data)
            parts_rows_export = [data]
            info["ik_check_v2_1"] = dict(status="IK_OK") if (parts[0]["realtime_v2_1"] or {}).get("status") == "CHAY_DUOC" else check_ik_with_v21(data, pdir_active)
            parts = []
        else:
            parts_rows_export = [p_.pop("_rows_out") for p_ in parts if "_rows_out" in p_]
            info["whole_text_file"] = "KHONG_GHI (dùng các file 01, 02... chạy lần lượt)"
            ws_over = any((p_.get("workspace_safety") or {}).get("sheet_overflow") for p_ in parts)
            info["workspace_safety"] = dict(
                status="WORKSPACE_SHEET_OVERFLOW" if ws_over else "WORKSPACE_OK",
                sheet_overflow=ws_over,
                z_min_mm=round(min(float((p_.get("workspace_safety") or {}).get("z_min_mm", 0.0)) for p_ in parts), 3),
                parts=[p_.get("workspace_safety") for p_ in parts],
            )
            # Aggregate summary feasibility across all parts (preserving per-part details in `parts`)
            p_feas = [p_.get("feasibility") or {} for p_ in parts]
            all_ok = all((p_.get("realtime_v2_1") or {}).get("status") == "CHAY_DUOC" for p_ in parts)
            agg_warnings: List[str] = []
            if auto_size_warning:
                agg_warnings.append(auto_size_warning)
            for pf in p_feas:
                for w_ in (pf.get("warnings") or []):
                    if w_ not in agg_warnings:
                        agg_warnings.append(w_)
            m_vals = [pf["joint_min_margin_overall_deg"] for pf in p_feas if pf.get("joint_min_margin_overall_deg") is not None]
            q5_vals = [pf["q5_abs_min_deg"] for pf in p_feas if pf.get("q5_abs_min_deg") is not None]
            air_vals = [pf["min_air_clearance_mm"] for pf in p_feas if pf.get("min_air_clearance_mm") is not None]
            pr_vals = [pf["press_max_mm"] for pf in p_feas if pf.get("press_max_mm") is not None]
            zmin_vals = [pf["z_min_mm"] for pf in p_feas if pf.get("z_min_mm") is not None]
            vp10_vals = [pf["tip_speed_p10_mm_s"] for pf in p_feas if pf.get("tip_speed_p10_mm_s") is not None]
            vp50_vals = [pf["tip_speed_p50_mm_s"] for pf in p_feas if pf.get("tip_speed_p50_mm_s") is not None]
            vp90_vals = [pf["tip_speed_p90_mm_s"] for pf in p_feas if pf.get("tip_speed_p90_mm_s") is not None]
            dtmin_vals = [pf["d1_dt_min"] for pf in p_feas if pf.get("d1_dt_min") is not None]
            dtp50_vals = [pf["d1_dt_p50"] for pf in p_feas if pf.get("d1_dt_p50") is not None]
            dtmax_vals = [pf["d1_dt_max"] for pf in p_feas if pf.get("d1_dt_max") is not None]
            worst_j = None
            if m_vals:
                i_m = int(np.argmin(m_vals))
                worst_j = [pf for pf in p_feas if pf.get("joint_min_margin_overall_deg") is not None][i_m].get("joint_min_margin_worst")
            info["feasibility"] = dict(
                status="CHIA_FILE",
                planner_name=info["planner_name"],
                timing_mode=p_feas[0].get("timing_mode") if p_feas else None,
                limiting_joint=p_feas[0].get("limiting_joint") if p_feas else None,
                parts_count=len(parts),
                step_mm=float(cfg.get("d1_step_mm", 3.0)),
                n_d1_knots=int(sum(pf.get("n_d1_knots", 0) for pf in p_feas)),
                ik_failed_count=int(sum((pf.get("ik_failed_count") or 0) for pf in p_feas)),
                ik_jump_count=int(sum((pf.get("ik_jump_count") or 0) for pf in p_feas)),
                joint_min_margin_overall_deg=min(m_vals) if m_vals else None,
                joint_min_margin_worst=worst_j,
                q5_abs_min_deg=min(q5_vals) if q5_vals else None,
                tip_speed_p10_mm_s=round(float(np.median(vp10_vals)), 2) if vp10_vals else None,
                tip_speed_p50_mm_s=round(float(np.median(vp50_vals)), 2) if vp50_vals else None,
                tip_speed_p90_mm_s=round(float(np.median(vp90_vals)), 2) if vp90_vals else None,
                d1_dt_min=round(float(min(dtmin_vals)), 4) if dtmin_vals else None,
                d1_dt_p50=round(float(np.median(dtp50_vals)), 4) if dtp50_vals else None,
                d1_dt_max=round(float(max(dtmax_vals)), 4) if dtmax_vals else None,
                min_air_clearance_mm=min(air_vals) if air_vals else None,
                press_max_mm=max(pr_vals) if pr_vals else None,
                z_min_mm=min(zmin_vals) if zmin_vals else None,
                effective_press_limit_mm=p_feas[0].get("effective_press_limit_mm") if p_feas else effective_max_press(cfg),
                total_ink_length_mm=round(sum(float(pf.get("total_ink_length_mm") or 0.0) for pf in p_feas), 1),
                ink_dip_count=int(sum((pf.get("ink_dip_count") or 0) for pf in p_feas)),
                warning_count=len(agg_warnings),
                warnings=agg_warnings,
                control_params=control_params,
                parts=[dict(file=p_["file"], **(p_.get("feasibility") or {})) for p_ in parts],
            )
            info["ik_check_v2_1"] = dict(status="IK_OK") if all_ok else check_ik_with_v21(data, pdir_active)
    else:
        data, info["d1_knots"], info["timer4_v2_1"] = v21_ready_rows(data, cfg)
        if bool(cfg.get("workspace_check", True)):
            info["workspace_safety"] = check_workspace_safety(
                data, cfg, info["T_robot_paper"], sheet_wh=sheet_wh, strict_sheet_bounds=strict_sheet_bounds,
            )
        info["rows"] = int(len(data))
        parts_rows_export = [data]
        from ..kiem_quy_dao.feasibility import evaluate_feasibility, feasibility_sheet_rows
        feas_rep = evaluate_feasibility(
            data, cfg, step_mm=float(cfg.get("d1_step_mm", 2.0)),
            realtime_v2_1=(info.get("timer4_v2_1") or {}).get("realtime_v2_1"),
            ink_dip_report=info.get("ink_dip"),
        )
        if auto_size_warning:
            feas_rep.setdefault("warnings", []).insert(0, auto_size_warning)
            feas_rep["warning_count"] = len(feas_rep["warnings"])
        feas_rep["control_params"] = control_params
        info["feasibility"] = feas_rep
        write_v21_excel(out / name, data, feasibility_rows=feasibility_sheet_rows(feas_rep, control_params=control_params))
        if check_ik:
            info["ik_check_v2_1"] = check_ik_with_v21(data, pdir_active)
    # V33 (2): Audit tilt clamping against max_tilt_deg (45 deg V13 limit) across dense letters AND exported knots
    from ..do_the_but_tu_video.nib_view import _axes_from_rpy as _axes_rpy_tc
    lim_tilt = float(cfg.get("max_tilt_deg", 45.0))
    clamped_letters = []
    tot_dense_clamped = 0
    max_raw_vid_deg = 0.0
    for p_ in placed:
        tc_ = p_.get("tilt_clamp") or {}
        nc_ = int(tc_.get("clamped_samples", 0))
        mr_ = float(tc_.get("max_raw_deg", 0.0))
        tot_dense_clamped += nc_
        if mr_ > max_raw_vid_deg:
            max_raw_vid_deg = mr_
        if nc_ > 0:
            clamped_letters.append(dict(
                token=p_.get("token"), clamped_dense_samples=nc_,
                total_on_paper_samples=int(tc_.get("total_on_paper_samples", 0)),
                max_raw_video_tilt_deg=round(mr_, 2), limit_deg=lim_tilt,
            ))
    exp_knots_total = 0
    exp_knots_at_limit = 0
    exp_on_paper_at_limit = 0
    exp_max_tilt = 0.0
    pz_eff_tc = float(cfg.get("paper_z_robot_mm", 0.0)) + effective_z_offset_mm(cfg)
    for arr_e in parts_rows_export:
        if arr_e is not None and len(arr_e):
            ax_e = _axes_rpy_tc(arr_e[:, 3:6])
            t_e = np.degrees(np.arccos(np.clip(np.abs(ax_e[:, 2]), 0.0, 1.0)))
            on_e = arr_e[:, 2] <= pz_eff_tc + 0.01
            exp_knots_total += int(len(arr_e))
            exp_knots_at_limit += int((t_e >= lim_tilt - 0.05).sum())
            exp_on_paper_at_limit += int((on_e & (t_e >= lim_tilt - 0.05)).sum())
            exp_max_tilt = max(exp_max_tilt, float(t_e.max()))
    tilt_clamp_report = dict(
        limit_deg=lim_tilt,
        clamped_dense_samples=tot_dense_clamped,
        max_raw_video_tilt_deg=round(max_raw_vid_deg, 2),
        exported_knots_total=exp_knots_total,
        exported_knots_at_limit=exp_knots_at_limit,
        exported_on_paper_knots_at_limit=exp_on_paper_at_limit,
        exported_max_tilt_deg=round(exp_max_tilt, 2),
        clamped_letters=clamped_letters,
    )
    info["tilt_clamp_report"] = tilt_clamp_report
    if tot_dense_clamped > 0 or exp_knots_at_limit > 0:
        w_tc = (
            f"LƯU Ý GÓC NGHIÊNG > {lim_tilt:g}° (giới hạn V13): "
            f"{exp_knots_at_limit}/{exp_knots_total} nút xuất (trên giấy: {exp_on_paper_at_limit}) chạm trần {lim_tilt:g}°; "
            f"góc video gốc max = {max_raw_vid_deg:.2f}° tại {[c['token'] for c in clamped_letters]}."
        )
        if isinstance(info.get("feasibility"), dict):
            ws_f = info["feasibility"].setdefault("warnings", [])
            if w_tc not in ws_f:
                ws_f.append(w_tc)
                info["feasibility"]["warning_count"] = len(ws_f)

    text_size = (ref.max(axis=0) - ref.min(axis=0)).round(2).tolist()
    man = dict(label="ROBOT_GHEP_CHU_FOR_V2_1", text=text, mode=mode, placement_status=cfg.get("placement_status", "PLACEMENT_SPECIFIED_BY_USER_NOT_MEASURED"),
               config=cfg, layout=lay, layout_summary=layout_summary, text_size_mm=text_size, text_center_paper_mm=center.round(3).tolist(),
               sheet=dict(name=str(lay["sheet"]).upper(), orientation=lay["sheet_orientation"], size_mm=list(sheet_wh),
                          margin_mm=float(lay["margin_mm"]), centre_robot_mm=list(cfg["letter_center_robot_mm"]),
                          surface_z_robot_mm=float(cfg["paper_z_robot_mm"]), text_fits=fits,
                          shrink_to_fit=round(shrink, 4), direction="LTR (trái → phải, nhìn từ robot)"),
               letters=[{k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in p.items() if k not in ("t", "P", "A", "base_P", "base_A")}
                        for p in placed],
               file=name, robot=info, parts=parts,
               notes=["Mặt giấy = mặt bàn tại z = paper_z_robot_mm (mặc định 0); z âm = độ nhấn lông bút xuống giấy.",
                      "Nhấc bút giữa các chữ lên lift_mm, di chuyển minimum-jerk.",
                      "Vị trí chữ trong hệ robot là GIẢ ĐỊNH tới khi đo: chỉnh letter_center_robot_mm / paper_yaw_deg."])
    (out / "ghep_chu_manifest.json").write_text(json.dumps(man, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    from ..kiem_quy_dao.d1_preview import composed_preview
    actual_tr, actual_curve, info["d1_curve"] = composed_preview(
        data, parts, cfg, out, info["T_robot_paper"],
        dense_parts=dense_parts, ref_dense=unshaved_dense,
    )
    sim_tr = actual_tr if actual_tr is not None else dict(tr, curve_source="EXCEL_REFERENCE_UNVERIFIED_D1")
    if actual_tr is not None:
        from ..do_the_but_tu_video.nib_view import _axes_from_rpy
        tf=info["T_robot_paper"]; rr=np.asarray(tf["R"]); tt=np.asarray(tf["t_mm"])
        sim_tr["reference_P"]=(data[:,:3]-tt)@rr
        sim_tr["reference_A"]=_axes_from_rpy(data[:,3:6])@rr
        sim_tr["knot_P"]=(actual_curve["knots"]["P"]-tt)@rr
        sim_tr["knot_A"]=_axes_from_rpy(actual_curve["knots"]["RPY"])@rr
        sim_tr["deviation_mm"]=actual_curve.get("deviation_mm")

    # V31: compute full B1–B5 + B3x (whole + separate 2a–2c adjusted vs untouched) + full-file Z gate audit!
    if isinstance(info.get("feasibility"), dict):
        try:
            from ..kiem_quy_dao.accuracy_audit import (
                evaluate_b1_spline_accuracy,
                evaluate_b3_b4_b5_vs_video,
                evaluate_b3x_vs_processed_angle,
                evaluate_full_file_z_min,
            )
            from ..kiem_quy_dao.feasibility import feasibility_sheet_rows
            from scipy.spatial import cKDTree
            b1_parts_ok = [
                p_.get("accuracy_b1_part") for p_ in (parts or [])
                if isinstance(p_.get("accuracy_b1_part"), dict) and p_["accuracy_b1_part"].get("status") == "OK"
            ]
            if parts and actual_curve is None and len(b1_parts_ok) == len(parts):
                b1_rep = max(b1_parts_ok, key=lambda x: float((x.get("z_mm") or {}).get("max", 0.0)))
            else:
                b1_rep = evaluate_b1_spline_accuracy(
                    data, unshaved_dense, cfg, step_mm=float(cfg.get("d1_step_mm", 2.0)),
                    n_per_knot=20, letters_meta=placed, T_robot_paper=info["T_robot_paper"],
                    precomputed_curve=actual_curve, sim_curve=actual_curve,
                )
            # Combine 2a + 2c adjusted masks and map onto processed_true_dense via invariant (hit_x, hit_y, press)!
            adj_comb_ref = None
            n_ref = len(processed_true_dense)
            if n_ref > 0:
                from .robot_d1_export import paper_plane_z_at
                from ..do_the_but_tu_video.nib_view import _axes_from_rpy
                z_off_b = effective_z_offset_mm(cfg)

                def _hit_feat(arr_r: np.ndarray) -> np.ndarray:
                    ax_ = _axes_from_rpy(arr_r[:, 3:6])
                    zs_ = paper_plane_z_at(arr_r[:, 0], arr_r[:, 1], cfg) + z_off_b
                    pr_ = np.maximum(zs_ - arr_r[:, 2], 0.0)
                    hx_ = arr_r[:, :2] - ax_[:, :2] * (pr_ / np.maximum(-ax_[:, 2], 0.2))[:, None]
                    return np.column_stack([hx_, pr_])

                feat_ref = _hit_feat(processed_true_dense)
                tr_ref = cKDTree(feat_ref)
                adj_comb_ref = np.zeros(n_ref, dtype=bool)
                src_m = np.zeros(len(unshaved_dense), dtype=bool)
                if len(adj_mask_2a) == len(unshaved_dense):
                    src_m |= adj_mask_2a
                if len(adj_mask_2c) == len(unshaved_dense):
                    src_m |= adj_mask_2c
                if src_m.any():
                    f_src = _hit_feat(unshaved_dense[src_m])
                    d_s, i_s = tr_ref.query(f_src, k=1)
                    hits = i_s[d_s <= 1.2]
                    if len(hits):
                        adj_comb_ref[hits] = True
                        adj_comb_ref[np.clip(hits - 1, 0, n_ref - 1)] = True
                        adj_comb_ref[np.clip(hits + 1, 0, n_ref - 1)] = True
                if extra_part_adj_rows is not None and len(extra_part_adj_rows):
                    f_ex = _hit_feat(np.asarray(extra_part_adj_rows, float))
                    d_e, i_e = tr_ref.query(f_ex, k=1)
                    hits_e = i_e[d_e <= 1.2]
                    if len(hits_e):
                        adj_comb_ref[hits_e] = True
                        adj_comb_ref[np.clip(hits_e - 1, 0, n_ref - 1)] = True
                        adj_comb_ref[np.clip(hits_e + 1, 0, n_ref - 1)] = True

            b3x_rep = evaluate_b3x_vs_processed_angle(
                parts_rows_export if parts_rows_export else data, processed_true_dense, cfg,
                adjusted_mask_ref=adj_comb_ref,
            )
            b345_rep = evaluate_b3_b4_b5_vs_video(placed, actual_tr if actual_tr is not None else tr, cfg)
            sh_rep = (info.get("one_file") or {}).get("shave")
            af_rep = info.get("angle_filter")
            zcap_rep = info.get("local_z_cap")
            td_rep = info.get("tracking_denoise") or []
            ffz_rep = info.get("full_file_z_min")
            if ffz_rep is None and check_ik and not parts and len(data) >= 2:
                ffz_rep = evaluate_full_file_z_min(data, float(cfg.get("d1_step_mm", 2.0)), cfg, max_overshoot_mm=1.6)
                info["full_file_z_min"] = ffz_rep
            info["feasibility"]["accuracy_b1"] = b1_rep
            info["feasibility"]["accuracy_b3x"] = b3x_rep
            info["feasibility"]["accuracy_b345"] = b345_rep
            info["feasibility"]["angle_filter"] = af_rep
            info["feasibility"]["shave_report"] = sh_rep
            info["feasibility"]["b1_opt_3mm"] = info.get("b1_opt_3mm")
            info["feasibility"]["control_params"] = control_params
            info["feasibility"]["full_file_z_min"] = ffz_rep
            info["feasibility"]["local_z_cap"] = zcap_rep
            info["feasibility"]["tracking_denoise"] = td_rep
            if auto_size_warning and auto_size_warning not in (info["feasibility"].get("warnings") or []):
                info["feasibility"].setdefault("warnings", []).insert(0, auto_size_warning)
                info["feasibility"]["warning_count"] = len(info["feasibility"]["warnings"])
            if isinstance(b1_rep, dict) and b1_rep.get("status") == "OK":
                z_sp_max = float((b1_rep.get("z_mm") or {}).get("max", 0.0))
                if z_sp_max > 1.60 + 1e-6:
                    info["feasibility"]["status"] = "KHONG_DAT"
                    info["feasibility"].setdefault("warnings", []).append(
                        f"NGHIÊM TRỌNG cổng an toàn Z (B1): sai lệch Z max = {z_sp_max:.2f} mm (> 1,60 mm) tại {b1_rep.get('worst_z', {})}."
                    )
                    info["feasibility"]["warning_count"] = len(info["feasibility"]["warnings"])
            if isinstance(ffz_rep, dict) and ffz_rep.get("status") == "OK" and not ffz_rep.get("passes_z_safety_gate", True):
                info["feasibility"]["status"] = "KHONG_DAT"
                info["feasibility"].setdefault("warnings", []).append(
                    f"NGHIÊM TRỌNG cổng an toàn Z toàn file (d+d1+d2): z_min={ffz_rep.get('z_min_full_mm')} mm, "
                    f"vọt lố {ffz_rep.get('z_overshoot_beyond_press_max_mm')} mm (> 1,60 mm) tại {ffz_rep.get('worst_phase')}."
                )
                info["feasibility"]["warning_count"] = len(info["feasibility"]["warnings"])
            if not parts:
                # Rewrite 1-file Excel with complete V31 KHA_THI sheet (sheet 0 chuoi_quy_dao stays byte-identical & active)
                f_notes = _run_notes(
                    name, 1, 1, float(cfg.get("d1_step_mm", 2.0)),
                    dict(realtime_v2_1=info.get("realtime_v2_1"), timer4_v2_1=info.get("timer4_v2_1")),
                    cfg,
                )
                write_v21_excel(
                    out / name, data, notes=f_notes,
                    feasibility_rows=feasibility_sheet_rows(
                        info["feasibility"], accuracy_b1=b1_rep, accuracy_b345=b345_rep,
                        angle_filter_info=af_rep, shave_report=sh_rep,
                        accuracy_b3x=b3x_rep, control_params=control_params,
                        full_file_z_min=ffz_rep, local_z_cap=zcap_rep, tracking_denoise=td_rep,
                    ),
                )
            else:
                # Rewrite EVERY multi-file part Excel with complete V31 KHA_THI (including per-part full_file_z_min!)
                for idx_pt, (pt_meta, pt_rows) in enumerate(zip(parts, parts_rows_export), 1):
                    pf = pt_meta.get("feasibility")
                    if isinstance(pf, dict):
                        ffz_pt = pt_meta.get("full_file_z_min") or ffz_rep
                        pf["accuracy_b1"] = pt_meta.get("accuracy_b1_part") or b1_rep
                        pf["accuracy_b3x"] = b3x_rep
                        pf["accuracy_b345"] = b345_rep
                        pf["angle_filter"] = af_rep
                        pf["control_params"] = control_params
                        pf["full_file_z_min"] = ffz_pt
                        pf["local_z_cap"] = zcap_rep
                        pf["tracking_denoise"] = td_rep
                        if auto_size_warning and auto_size_warning not in (pf.get("warnings") or []):
                            pf.setdefault("warnings", []).insert(0, auto_size_warning)
                            pf["warning_count"] = len(pf["warnings"])
                        f_notes = _run_notes(
                            pt_meta["file"], idx_pt, len(parts),
                            float(pt_meta.get("step_mm", cfg.get("d1_step_mm", 3.0))), pt_meta, cfg,
                        )
                        write_v21_excel(
                            out / pt_meta["file"], pt_rows, notes=f_notes,
                            feasibility_rows=feasibility_sheet_rows(
                                pf, accuracy_b1=pf["accuracy_b1"], accuracy_b345=b345_rep,
                                angle_filter_info=af_rep, shave_report=sh_rep,
                                accuracy_b3x=b3x_rep, control_params=control_params,
                                full_file_z_min=ffz_pt, local_z_cap=zcap_rep, tracking_denoise=td_rep,
                            ),
                        )
        except Exception as exc:
            info["feasibility"]["accuracy_error"] = f"{type(exc).__name__}: {exc}"
    stats = render_simulation(sim_tr, out / "mo_phong.png", sheet_wh=sheet_wh, margin=float(lay["margin_mm"]),
                              ik=(info.get("ik_check_v2_1") or {}).get("status", "CHUA_KIEM"), text=text)
    man["simulation"] = stats
    man["image"] = "mo_phong.png"
    try:
        from ..do_the_but_tu_video.nib_view import render_nib
        man["nib"] = render_nib(data, out / "ngoi_but.png", paper_z=float(cfg["paper_z_robot_mm"]),
                                title=f"'{text}'  ·  IK v2_1: {(info.get('ik_check_v2_1') or {}).get('status', '?')}", sheet=man["sheet"], curve=actual_curve)
        man["nib_image"] = "ngoi_but.png"
    except Exception as exc:
        man["nib"] = f"ERROR {type(exc).__name__}: {exc}"
    (out / "ghep_chu_manifest.json").write_text(json.dumps(man, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    man["out_dir"] = str(out)
    return man


# V23: every file the tool writes is checked with v2_1's own chain and the Arduino limits; a text of any length is
# split (between letters when possible, else between strokes; never inside a stroke without lifting the pen) until
# every file passes.  Constants: v2_1 protocol 30000 segments of 20 ms; estimates are kept under 90 %.
_SEG_S = 0.02
_SEG_MAX = 30000
_EST_FACTOR = 1.30          # real automatic d1 time / plan_auto_cycle start estimate, measured 1.17 .. 1.37 (31 files)
_EST_LIMIT_S = 0.80 * _SEG_MAX * _SEG_S - 10.0


def _cut_points(tr: Dict[str, Any], starts: List[int]) -> List[Dict[str, Any]]:
    """V31 Việc 3: safe air-only cut indices — strictly at the highest pen-up apex (z_paper <= -6 mm, i.e.
    >= 6 mm above paper) of every pen-up gap between 2 letters or between 2 strokes. NEVER cuts on paper!"""
    P = np.asarray(tr["P"], float)
    on = P[:, 2] > 0.01
    n = len(P)
    cuts = [dict(i=0, kind="start", z_paper=float(P[0, 2]) if n else 0.0)]
    letter_starts = [int(x) for x in starts[1:]]
    j = 0
    while j < n:
        if on[j]:
            j += 1
            continue
        g0 = j
        while j < n and not on[j]:
            j += 1
        g1 = j
        # Only gaps strictly between two pen-down runs (pen is flying in air between strokes or letters)
        if g0 > 0 and g1 < n and on[:g0].any() and on[g1:].any():
            top = g0 + int(np.argmin(P[g0:g1, 2]))
            z_top = float(P[top, 2])
            if z_top <= -5.5:
                is_letter = any((g0 - 1) <= ls <= (g1 + 2) for ls in letter_starts)
                cuts.append(dict(i=int(top), kind="letter" if is_letter else "stroke", z_paper=z_top))
    cuts.sort(key=lambda c: c["i"])
    uniq = []
    for c in cuts:
        if not uniq or c["i"] > uniq[-1]["i"]:
            uniq.append(c)
    return uniq


def _lift_split(tr_sub: Dict[str, Any], lift: float) -> List[Dict[str, Any]]:
    """Last resort for one pen-down run too long for one file: cut it in the middle WITH a pen lift on both sides
    (end of part 1: lift straight up along the axis; start of part 2: same point lifted), so no file ever ends or
    starts pressed on the paper."""
    P, A, t = (np.asarray(tr_sub[k], float) for k in ("P", "A", "t"))
    m = len(P) // 2
    up = P[m].copy()
    up[:2] = P[m, :2] - A[m, :2] * ((P[m, 2] + lift) / max(A[m, 2], 0.2))
    up[2] = -lift
    first = dict(P=np.vstack([P[:m + 1], up]), A=np.vstack([A[:m + 1], A[m]]), t=np.r_[t[:m + 1], t[m] + 1.0])
    second = dict(P=np.vstack([up, P[m:]]), A=np.vstack([A[m], A[m:]]), t=np.r_[t[m] - 1.0, t[m:]])
    return [first, second]


def _knots_ok(kn: Optional[Dict[str, Any]], cfg: Dict[str, Any]) -> bool:
    """V26 strict D1_KNOTS gate: when export_d1_knots is enabled and v2_1 is present, require D1_KNOTS."""
    if not bool(cfg.get("export_d1_knots", True)):
        return True
    if kn is None:
        return False
    return kn.get("status") in ("D1_KNOTS", "SKIPPED_V21_NOT_FOUND")


def _pad_safe_air_endpoints(
    rows: np.ndarray,
    paper_z_eff: float,
    safe_z_above: float = 45.0,
    step_ds: float = 1.0,
    dry_run: bool = False,
) -> np.ndarray:
    """V31 safety guard: v2_1's global C2 quintic spline joins Q_NHA -> k=0 -> k=1 (and k=N-1 -> Q_NHA).
    When dt_d1 is large (~1 s), a low start/end point (+8..10 mm) causes the home-approach/return spline
    to overshoot downward past z = 0 into the paper! Vertically padding the start & end in pure air up to
    `paper_z_eff + safe_z_above` (28 mm, 0.000 mm on-paper change!) keeps the approach/return spline safely
    above the paper and makes multi-file handoff at +28 mm even safer."""
    arr = np.asarray(rows, float)
    if len(arr) < 2:
        return arr.copy()
    z_target = float(paper_z_eff) + float(safe_z_above)
    chunks = []
    # Vertical descent from z_target down to rows[0, 2]
    if float(arr[0, 2]) < z_target - 0.5:
        dz = z_target - float(arr[0, 2])
        n_up = max(int(math.ceil(dz / max(step_ds, 0.25))), 2)
        zs = np.linspace(z_target, float(arr[0, 2]), n_up + 1)[:-1]
        pre = np.tile(arr[0], (len(zs), 1))
        pre[:, 2] = zs
        chunks.append(pre)
    chunks.append(arr.copy())
    # Vertical ascent from rows[-1, 2] up to z_target
    if float(arr[-1, 2]) < z_target - 0.5:
        dz = z_target - float(arr[-1, 2])
        n_up = max(int(math.ceil(dz / max(step_ds, 0.25))), 2)
        zs = np.linspace(float(arr[-1, 2]), z_target, n_up + 1)[1:]
        post = np.tile(arr[-1], (len(zs), 1))
        post[:, 2] = zs
        chunks.append(post)
    out = np.vstack(chunks)
    # Keep timestamps strictly increasing
    ds = np.linalg.norm(np.diff(out[:, :3], axis=0), axis=1)
    dt_orig = np.diff(out[:, 6])
    dt_fix = np.where(dt_orig > 1e-4, dt_orig, np.maximum(ds / 20.0, 0.01))
    out[:, 6] = np.r_[0.0, np.cumsum(dt_fix)]
    return out


def _align_part_start_pose(rows: np.ndarray, prev_end_pose: np.ndarray, cfg: Dict[str, Any]) -> np.ndarray:
    """V31 Việc 3: ensure file (m+1) starts at the EXACT SAME pose (X, Y, Z, rx, ry, rz) where file (m) ended,
    unwrapping RPY onto the identical branch so max handoff error is 0.000000 mm / 0.000000 deg."""
    arr = np.asarray(rows, float).copy()
    if len(arr) < 2:
        return arr
    # Unwrap RPY branch of arr to match prev_end_pose[3:6] at row 0
    for c_idx in range(3, 6):
        k_wrap = round((float(prev_end_pose[c_idx]) - float(arr[0, c_idx])) / 360.0)
        if k_wrap != 0:
            arr[:, c_idx] += 360.0 * k_wrap
    dist0 = float(np.linalg.norm(arr[0, :3] - prev_end_pose[:3]))
    min_st = float(cfg.get("min_step_mm", 0.05))
    if dist0 >= min_st:
        # File m's tail was extended slightly upward in safe air -> prepend exact prev_end_pose as row 0
        dt0 = max(dist0 / 20.0, 0.02)
        first = np.r_[prev_end_pose[:6], 0.0]
        arr[:, 6] = arr[:, 6] - arr[0, 6] + dt0
        arr = np.vstack([first[None, :], arr])
    else:
        # Exact same air peak -> pin row 0 verbatim to prev_end_pose
        arr[0, :6] = prev_end_pose[:6]
        arr[:, 6] = arr[:, 6] - arr[0, 6]
    return arr


def _split_for_step(
    tr: Dict[str, Any],
    cfg: Dict[str, Any],
    center: np.ndarray,
    starts: List[int],
    step: float,
    v21: Path,
    sheet_wh: Optional[Tuple[float, float]] = None,
    max_segs: int = 29000,
    max_files_abort: Optional[int] = None,
    data_robot: Optional[np.ndarray] = None,
    T_robot_paper: Optional[Dict[str, Any]] = None,
) -> Optional[Tuple[List[Dict[str, Any]], List[Dict[str, Any]], Dict[str, Any], np.ndarray]]:
    """V31 Việc 3 + Chỉ đạo 1/2c/2d: greedy binary-search forward packing at safe air peaks into the TRUE MINIMUM
    number of files at `step`, each <= `max_segs`, D1_KNOTS + TIMER4_OK + IK 0/0, padded to +45 mm safe home-approach
    height with EXACT 0.000 mm / 0.000 deg handoff continuity, AND strictly enforcing B1 Z <= 1.6 mm & full-file Z gate."""
    from ..kiem_quy_dao.v21_plan import realtime_check, v21_ready_rows, estimate_pieces, _load_v21_bundle, _cached_ik, to_d1_knots
    from ..kiem_quy_dao.accuracy_audit import enforce_local_z_safety, evaluate_b1_spline_accuracy, evaluate_full_file_z_min
    cfg_s = dict(cfg, d1_step_mm=float(step))
    strict_sh = bool(cfg.get("strict_sheet_bounds", True))
    dry_run = bool(cfg.get("dry_run", False))
    paper_z_eff = float(cfg.get("paper_z_robot_mm", 0.0)) + effective_z_offset_mm(cfg)

    if data_robot is None or T_robot_paper is None:
        whole_rows, whole_inf = to_robot_rows(tr, cfg_s, center, frame="reading")
        T_rp = whole_inf["T_robot_paper"]
    else:
        whole_rows = np.asarray(data_robot, float)
        T_rp = T_robot_paper

    # Fast whole-trajectory IK reachability check: if unreachable workspace (err > 0), fail cleanly right away!
    bundle = _load_v21_bundle(v21, need_lich_xung=False)
    if bundle is not None:
        kn_w, _ = to_d1_knots(whole_rows, v21, float(step), paper_z=paper_z_eff)
        if len(kn_w) >= 2:
            _, err_w, _ = _cached_ik(bundle["tq"], kn_w[:, :3], kn_w[:, 3:6], bundle["tq"].Q_NHA, bundle["sig"])
            if err_w:
                raise RuntimeError(
                    f"VƯỢT TẦM VỚI ROBOT (LOI_IK: {len(err_w)} điểm không giải được IK ở d1={step:g} mm) — "
                    "V31 không tự co cỡ chữ do người dùng nhập; hãy giảm cỡ chữ hoặc rút ngắn văn bản."
                )

    # V42.5: preserve 100% original pen axes first (do NOT apply 2c preemptively);
    # only fall back to 2c inside _finalize_range if 3 mm, mixed d1 (0.0), and 2 mm all fail B1 Z <= 1.60 mm!
    safe_data = whole_rows
    zcap_rep = dict(
        applied=False, n_capped_segments=0, capped_length_mm=0.0, total_on_paper_mm=0.0,
        capped_frac=0.0, min_rate_cap_deg_per_mm=None, b1_z_max_mm=None, passes_z_1p6=True,
        adjusted_mask=np.zeros(len(whole_rows), dtype=bool), fallback_2c_used=False,
    )

    P_all = np.asarray(tr["P"], float)
    cuts = _cut_points(tr, starts)
    idx = [c["i"] for c in cuts] + [len(P_all) - 1]
    n = len(cuts)

    # Map air-peak cut indices monotonically onto `safe_data` rows so every part inherits 2c local safety!
    R_rp = np.asarray(T_rp["R"], float)
    t_rp = np.asarray(T_rp["t_mm"], float)
    z_off_e = effective_z_offset_mm(cfg_s)
    r_idx: List[int] = [0]
    n_sd = len(safe_data)
    for k_c in range(1, n):
        p_cut = P_all[idx[k_c]] @ R_rp.T + t_rp
        p_cut[2] += z_off_e
        lo_s = r_idx[-1]
        d_s = np.linalg.norm(safe_data[lo_s:, :3] - p_cut, axis=1)
        best_r = lo_s + int(np.argmin(d_s))
        r_idx.append(min(max(best_r, lo_s), n_sd - 1))
    r_idx.append(n_sd - 1)

    pieces_rows = [safe_data[r_idx[k]:r_idx[k + 1] + 1].copy() for k in range(n)]
    for pr_ in pieces_rows:
        if len(pr_):
            pr_[:, 6] -= pr_[0, 6]
    sp_sc = float(cfg_s.get("v22_speed_scale", 1.0))
    unif_fl = bool(cfg_s.get("_force_uniform_timing", False))
    fw_lim_s = int(cfg_s.get("firmware_max_segments", 30000))
    from ..kiem_quy_dao.v21_plan import planner_name as _pname_sp
    ev_split_s = bool(cfg_s.get("tach_file_theo_su_kien", False)) and _pname_sp(v21) == "v2_2"
    if ev_split_s:
        max_segs = max(int(max_segs), 95000)
    est = estimate_pieces(pieces_rows, v21, float(step), speed_scale=sp_sc, uniform=unif_fl)

    def _build_padded_rows(a: int, b: int, prev_end_pose: Optional[np.ndarray]):
        rows = safe_data[r_idx[a]:r_idx[b + 1] + 1].copy()
        if len(rows):
            rows[:, 6] -= rows[0, 6]
        rows = _pad_safe_air_endpoints(rows, paper_z_eff, safe_z_above=45.0, dry_run=dry_run)
        if prev_end_pose is not None:
            rows = _align_part_start_pose(rows, prev_end_pose, cfg_s)
        return rows, dict(T_robot_paper=T_rp)

    def _try_range_fast(a: int, b: int, prev_end_pose: Optional[np.ndarray]) -> bool:
        """Fast O(0.15s) binary-search feasibility check (no Timer4 compile yet)."""
        rows, _ = _build_padded_rows(a, b, prev_end_pose)
        r_k = realtime_check(rows, v21, float(step), speed_scale=sp_sc, uniform=unif_fl, check_timer4=False, firmware_max_segments=fw_lim_s, toc_do_v39=False, tach_file_theo_su_kien=ev_split_s)
        if r_k.get("status") == "SKIPPED_V21_NOT_FOUND":
            return True
        if r_k.get("status") != "CHAY_DUOC":
            # Raw dense rows at d1=3 mm can hit remainder >= 2 mm which to_d1_knots resolves cleanly via air-tail extension
            rows_kn, kn = to_d1_knots(rows, v21, float(step), paper_z=paper_z_eff)
            if _knots_ok(kn, cfg_s):
                r_k = realtime_check(rows_kn, v21, float(step), speed_scale=sp_sc, uniform=unif_fl, check_timer4=False, firmware_max_segments=fw_lim_s, toc_do_v39=False, tach_file_theo_su_kien=ev_split_s)
        return r_k.get("status") == "CHAY_DUOC" and int(r_k.get("segments") or 0) <= max_segs

    def _finalize_range(a: int, b: int, prev_end_pose: Optional[np.ndarray]):
        """Full v2_1/v2_2 verification (D1_KNOTS + Timer4 + 16-bit + exact 0.000 mm handoff + Directive 1 Z-safety gate).
        V33(3) Cách 2: if step=3.0 fails Z-safety (> 1.6 mm), FIRST try mixed d1 (v2_2 spacing=0: keep 3 mm everywhere
        and locally insert 1.5 mm knots ONLY at the violating Z interval); only fall back to whole-file 2.0 mm if
        mixed d1 is disabled or fails."""
        from ..kiem_quy_dao.v21_plan import planner_name, refine_mixed_d1_for_z_safety, is_v39_toc_do_enabled
        rows_orig, rinfo = _build_padded_rows(a, b, prev_end_pose)
        allow_mixed = bool(cfg_s.get("mixed_d1_z_safety", True)) and planner_name(v21) == "v2_2"
        v39_on = is_v39_toc_do_enabled(v21)

        def _try_step_finalize(
            step_try: float,
            rows_in: np.ndarray,
            reason_fb: Optional[str] = None,
            dense_ref: Optional[np.ndarray] = None,
            mixed_rep: Optional[Dict[str, Any]] = None,
            allow_2c: bool = False,
        ):
            cfg_t = dict(cfg_s, d1_step_mm=float(step_try))
            rows = rows_in
            ref_cur = dense_ref if dense_ref is not None else rows
            part_adj_rows = None
            last_z_fail = None
            max_att = 2 if (allow_2c and float(step_try) > 1e-9) else 1
            for attempt in range(max_att):
                rows_chk = rows
                if float(step_try) > 1e-9:
                    rows_kn_pre, kn_pre = to_d1_knots(rows, v21, float(step_try), paper_z=paper_z_eff)
                    if _knots_ok(kn_pre, cfg_t):
                        rows_chk = rows_kn_pre
                r_k = realtime_check(rows_chk, v21, float(step_try), speed_scale=sp_sc, uniform=unif_fl, check_timer4=False, firmware_max_segments=fw_lim_s, toc_do_v39=False, tach_file_theo_su_kien=ev_split_s)
                kn = t4 = None
                segs_k = int(r_k.get("segments") or 0)
                if r_k.get("status") == "SKIPPED_V21_NOT_FOUND":
                    rows_out, kn, t4 = v21_ready_rows(rows, cfg_t, toc_do_v39=False)
                    ok = True
                elif r_k.get("status") == "CHAY_DUOC" and segs_k <= max_segs:
                    # V39T2 T1: lọc nhanh cổng Z trước khi chạy make_timer4_safe tốn ~10s (dời <=30 um không thể cứu lỗi Z > 1.65 mm)
                    if float(step_try) >= 2.5 and attempt == max_att - 1:
                        b1_pre = evaluate_b1_spline_accuracy(rows_chk, ref_cur, cfg_t, step_mm=float(step_try), n_per_knot=16, toc_do_v39=False)
                        b1_z_pre = float((b1_pre.get("z_mm") or {}).get("max", 0.0)) if b1_pre.get("status") == "OK" else 0.0
                        if b1_pre.get("status") == "OK" and b1_z_pre > 1.65:
                            ff_pre = evaluate_full_file_z_min(rows_chk, float(step_try), cfg_t, max_overshoot_mm=1.6, toc_do_v39=False)
                            last_z_fail = dict(b1_z_max=round(b1_z_pre, 3), ff_ov=ff_pre.get("z_overshoot_beyond_press_max_mm"))
                            return None, last_z_fail
                    rows_out, kn, t4 = v21_ready_rows(rows, cfg_t, toc_do_v39=False)
                    if t4 and t4.get("realtime_v2_1"):
                        r_k = t4["realtime_v2_1"]
                    segs_out = int(((t4 or {}).get("arduino") or {}).get("segments") or r_k.get("segments") or 0)
                    ok = (
                        _knots_ok(kn, cfg_t)
                        and segs_out <= max_segs
                        and ((t4 is None) or t4.get("status") in ("TIMER4_OK", "TIMER4_OK_SHIFTED", "SKIPPED_V21_NOT_FOUND"))
                    )
                    # Enforce EXACT 0.000 mm / 0.000 deg handoff pose continuity (reject any Timer4 XY shift on part >= 2)
                    if ok and prev_end_pose is not None and float(np.max(np.abs(rows_out[0, :6] - prev_end_pose))) > 1e-6:
                        ok = False
                else:
                    return None, last_z_fail
                if not ok:
                    return None, last_z_fail
                # Directive 1 MANDATORY Z-SAFETY GATE on EVERY part file!
                b1_pt = evaluate_b1_spline_accuracy(rows_out, ref_cur, cfg_t, step_mm=float(step_try), n_per_knot=20, toc_do_v39=False)
                ff_pt = evaluate_full_file_z_min(rows_out, float(step_try), cfg_t, max_overshoot_mm=1.6, toc_do_v39=False)
                b1_z_v = float((b1_pt.get("z_mm") or {}).get("max", 0.0)) if b1_pt.get("status") == "OK" else 0.0
                b1_z_ok = (b1_pt.get("status") != "OK") or (b1_z_v <= 1.60 + 1e-6)
                ff_ok = bool(ff_pt.get("passes_z_safety_gate", True))
                if b1_z_ok and ff_ok:
                    ws = (
                        check_workspace_safety(rows_out, cfg_t, rinfo["T_robot_paper"], sheet_wh=sheet_wh, strict_sheet_bounds=strict_sh)
                        if bool(cfg_t.get("workspace_check", True)) else None
                    )
                    return dict(rows=rows_out, dense=ref_cur, step_mm=float(step_try),
                                _src_rows=rows, _cfg_t=cfg_t, _prev_end_pose=prev_end_pose,
                                z_fallback_from_3mm_reason=reason_fb,
                                mixed_d1_report=mixed_rep,
                                realtime_v2_1=r_k, d1_knots=kn, timer4_v2_1=t4,
                                workspace_safety=ws, pieces=[a, b], accuracy_b1_part=b1_pt, full_file_z_min=ff_pt,
                                part_adj_rows=part_adj_rows), None
                last_z_fail = dict(b1_z_max=round(b1_z_v, 3), ff_ov=ff_pt.get("z_overshoot_beyond_press_max_mm"))
                if attempt == 0 and max_att > 1:
                    rows_rep, rep_pt = enforce_local_z_safety(rows, cfg_t, step_mm=float(step_try), target_b1_z_mm=1.58, max_iters=8, safe_z_above=45.0)
                    if rep_pt.get("applied") and np.any(rep_pt.get("adjusted_mask", False)):
                        part_adj_rows = rows_rep[np.asarray(rep_pt["adjusted_mask"], dtype=bool)].copy()
                    if prev_end_pose is not None:
                        rows_rep = _align_part_start_pose(rows_rep, prev_end_pose, cfg_t)
                    rows = rows_rep
                    ref_cur = rows_rep
            return None, last_z_fail

        res_main, z_fail = _try_step_finalize(float(step), rows_orig, allow_2c=False)
        if res_main is not None:
            return res_main
        # V33(3) Cách 2: Mixed d1 (3 mm + local 1.5/1.0 mm ONLY at Z > 1.6 mm spot) BEFORE whole-file 2 mm fallback!
        if float(step) >= 2.5 and allow_mixed and (z_fail is not None or a == b):
            mx_rows, mx_rep = refine_mixed_d1_for_z_safety(rows_orig, cfg_s, v21, base_step_mm=float(step))
            if mx_rep.get("passes"):
                mx_reason = (
                    f"Bước d1 hỗn hợp (v2_2 d1=0): giữ 3 mm chung + chèn cục bộ {mx_rep.get('inserted_knots', 0)} điểm "
                    f"(min {mx_rep.get('chord_min_mm')} mm) tại chỗ vượt Z (3 mm có B1 Z={z_fail['b1_z_max'] if z_fail else '?'} mm) "
                    f"→ đạt B1 Z={mx_rep.get('b1_z_max_mm')} mm, Z_full ov={mx_rep.get('z_full_overshoot_mm')} mm"
                )
                res_mx, _ = _try_step_finalize(0.0, mx_rows, reason_fb=mx_reason, dense_ref=rows_orig, mixed_rep=mx_rep, allow_2c=False)
                if res_mx is not None:
                    return res_mx
        # Per-file Z-safety fallback: ONLY if this file failed Z-safety at 3 mm (and mixed d1), retry THIS file at 2 mm (no 2c)!
        if float(step) >= 2.5 and (z_fail is not None or a == b):
            fb_reason = (
                f"Riêng file này không đạt cổng an toàn Z ≤ 1,6 mm ở d1=3 mm "
                f"(B1 Z={z_fail['b1_z_max']} mm, vọt lố Z_full={z_fail['ff_ov']} mm) → lùi riêng file này về d1=2 mm"
                if z_fail is not None else
                "Riêng chữ này không đạt cổng ở d1=3 mm → lùi riêng file này về d1=2 mm"
            )
            res_2, z_fail_2 = _try_step_finalize(2.0, rows_orig, reason_fb=fb_reason, allow_2c=False)
            if res_2 is not None:
                return res_2
            if z_fail_2 is not None:
                res_2c, _ = _try_step_finalize(2.0, rows_orig, reason_fb=fb_reason + " + bất khả kháng 2c", allow_2c=True)
                if res_2c is not None:
                    zcap_rep["applied"] = True
                    zcap_rep["fallback_2c_used"] = True
                    return res_2c
        elif z_fail is not None:
            res_2c, _ = _try_step_finalize(float(step), rows_orig, reason_fb="Bất khả kháng 2c ở d1=" + f"{step:g} mm", allow_2c=True)
            if res_2c is not None:
                zcap_rep["applied"] = True
                zcap_rep["fallback_2c_used"] = True
                return res_2c
        return None

    def _est_ok(a: int, b: int) -> bool:
        if est is None:
            return True
        e = est[a:b + 1]
        if e and e[0].get("non_uniform"):
            T = sum(float(x.get("est_s", 0.0)) for x in e)
            return math.isfinite(T) and T <= max_segs * _SEG_S * 1.15
        dt = max(x["dt"] for x in e)
        if not math.isfinite(dt):
            return False
        T = _EST_FACTOR * dt * max(sum(x["n"] for x in e) - 1, 1)
        return T <= max_segs * _SEG_S * 1.15

    # Greedy forward packing: binary-search with fast realtime_check, then finalize ONCE with full Timer4 + Z gate!
    files: List[Dict[str, Any]] = []
    cur = 0
    while cur < n:
        if max_files_abort is not None and len(files) >= max_files_abort:
            return None
        prev_pose = files[-1]["rows"][-1, :6] if files else None
        hi = cur
        while hi + 1 < n and _est_ok(cur, hi + 1):
            hi += 1
        hi = min(n - 1, hi + 3)

        best_j = -1
        if hi == n - 1 and _try_range_fast(cur, n - 1, prev_pose):
            best_j = n - 1
        else:
            lo = cur
            if _try_range_fast(cur, hi, prev_pose):
                best_j = hi
                lo = hi + 1
                hi = n - 1
            while lo <= hi:
                mid = (lo + hi) // 2
                if _try_range_fast(cur, mid, prev_pose):
                    best_j = mid
                    lo = mid + 1
                else:
                    hi = mid - 1

        # V33(3): Exact binary-search maximization over [cur .. best_j] (replaces blind halving that fragmented B4 into 6 files).
        # 1) Try best_j first (happy path); 2) if it fails (e.g. a later piece needs d1=2 mm for Z while combined 2 mm > 29,000 segs),
        #    binary-search [cur .. best_j - 1] to pack the MAXIMUM prefix that passes full Timer4 + handoff + Z <= 1.6 mm.
        if best_j < cur:
            best_j = cur
        best_res = _finalize_range(cur, best_j, prev_pose)
        if best_res is None and best_j > cur:
            lo_f, hi_f = cur, best_j - 1
            win_j, win_res = -1, None
            while lo_f <= hi_f:
                mid_f = (lo_f + hi_f) // 2
                cand = _finalize_range(cur, mid_f, prev_pose)
                if cand is not None:
                    win_j, win_res = mid_f, cand
                    lo_f = mid_f + 1
                else:
                    hi_f = mid_f - 1
            if win_res is not None:
                best_j, best_res = win_j, win_res

        if best_res is not None:
            # V39T2 T1: chỉ chạy V39 MỘT lần trên mảnh CUỐI CÙNG đã chọn sau tìm nhị phân, kiểm lại đủ cổng;
            # nếu V39 trượt cổng thì giữ nguyên bản V38 đã kiểm cho file này.
            from ..kiem_quy_dao.v21_plan import is_v39_toc_do_enabled
            src_r = best_res.pop("_src_rows", None)
            cfg_p = best_res.pop("_cfg_t", None)
            pp_p = best_res.pop("_prev_end_pose", None)
            if is_v39_toc_do_enabled(v21) and src_r is not None and cfg_p is not None:
                st_p = float(best_res["step_mm"])
                ro_39, kn_39, t4_39 = v21_ready_rows(src_r, cfg_p, toc_do_v39=None)
                rk_39 = (t4_39 or {}).get("realtime_v2_1") or best_res["realtime_v2_1"]
                segs_39 = int(((t4_39 or {}).get("arduino") or {}).get("segments") or rk_39.get("segments") or 0)
                ok_39 = (
                    _knots_ok(kn_39, cfg_p)
                    and segs_39 <= max_segs
                    and ((t4_39 is None) or t4_39.get("status") in ("TIMER4_OK", "TIMER4_OK_SHIFTED", "SKIPPED_V21_NOT_FOUND"))
                    and (pp_p is None or float(np.max(np.abs(ro_39[0, :6] - pp_p))) <= 1e-6)
                )
                if ok_39:
                    b1_39 = evaluate_b1_spline_accuracy(ro_39, best_res["dense"], cfg_p, step_mm=st_p, n_per_knot=20, toc_do_v39=None)
                    ff_39 = evaluate_full_file_z_min(ro_39, st_p, cfg_p, max_overshoot_mm=1.6, toc_do_v39=None)
                    b1_z_39 = float((b1_39.get("z_mm") or {}).get("max", 0.0)) if b1_39.get("status") == "OK" else 0.0
                    if ((b1_39.get("status") != "OK") or (b1_z_39 <= 1.60 + 1e-6)) and bool(ff_39.get("passes_z_safety_gate", True)):
                        best_res["rows"] = ro_39
                        best_res["d1_knots"] = kn_39
                        best_res["timer4_v2_1"] = t4_39
                        best_res["realtime_v2_1"] = rk_39
                        best_res["accuracy_b1_part"] = b1_39
                        best_res["full_file_z_min"] = ff_39
            files.append(best_res)
            cur = best_j + 1
        else:
            # Single piece [cur, cur] exceeded max_segs -> lift-split that single piece cleanly
            lift = float(cfg["lift_mm"])
            tr_one = dict(
                t=tr["t"][idx[cur]:idx[cur + 1] + 1],
                P=tr["P"][idx[cur]:idx[cur + 1] + 1],
                A=tr["A"][idx[cur]:idx[cur + 1] + 1],
            )
            sub_q = [(tr_one, 0)]
            while sub_q:
                if max_files_abort is not None and len(files) >= max_files_abort:
                    return None
                tr_s, dep = sub_q.pop(0)
                pp = files[-1]["rows"][-1, :6] if files else None
                rows, rinfo = to_robot_rows(tr_s, cfg_s, center, frame="reading")
                rows, _ = enforce_local_z_safety(rows, cfg_s, step_mm=float(step), target_b1_z_mm=1.45, max_iters=6, safe_z_above=45.0)
                rows = _pad_safe_air_endpoints(rows, paper_z_eff, safe_z_above=45.0, dry_run=dry_run)
                if pp is not None:
                    rows = _align_part_start_pose(rows, pp, cfg_s)
                rows_chk_ls = rows
                if float(step) > 1e-9:
                    r_kn_ls, kn_ls = to_d1_knots(rows, v21, float(step), paper_z=paper_z_eff)
                    if _knots_ok(kn_ls, cfg_s):
                        rows_chk_ls = r_kn_ls
                r_k = realtime_check(rows_chk_ls, v21, float(step), speed_scale=sp_sc, uniform=unif_fl, check_timer4=False, firmware_max_segments=fw_lim_s, toc_do_v39=False, tach_file_theo_su_kien=ev_split_s)
                segs_k = int(r_k.get("segments") or 0)
                ok = (r_k.get("status") == "CHAY_DUOC" and segs_k <= max_segs)
                kn = t4 = None
                b1_pt = ff_pt = None
                if ok:
                    rows_out, kn, t4 = v21_ready_rows(rows, cfg_s, toc_do_v39=False)
                    if t4 and t4.get("realtime_v2_1"):
                        r_k = t4["realtime_v2_1"]
                    segs_out = int(((t4 or {}).get("arduino") or {}).get("segments") or r_k.get("segments") or 0)
                    b1_pt = evaluate_b1_spline_accuracy(rows_out, rows, cfg_s, step_mm=float(step), n_per_knot=20, toc_do_v39=False)
                    ff_pt = evaluate_full_file_z_min(rows_out, float(step), cfg_s, max_overshoot_mm=1.6, toc_do_v39=False)
                    b1_z_ok = (b1_pt.get("status") != "OK") or (float((b1_pt.get("z_mm") or {}).get("max", 0.0)) <= 1.60 + 1e-6)
                    ok = (
                        _knots_ok(kn, cfg_s)
                        and segs_out <= max_segs
                        and ((t4 is None) or t4.get("status") in ("TIMER4_OK", "TIMER4_OK_SHIFTED", "SKIPPED_V21_NOT_FOUND"))
                        and (pp is None or float(np.max(np.abs(rows_out[0, :6] - pp))) <= 1e-6)
                        and b1_z_ok
                        and bool(ff_pt.get("passes_z_safety_gate", True))
                    )
                if ok:
                    from ..kiem_quy_dao.v21_plan import is_v39_toc_do_enabled
                    if is_v39_toc_do_enabled(v21):
                        ro_39, kn_39, t4_39 = v21_ready_rows(rows, cfg_s, toc_do_v39=None)
                        rk_39 = (t4_39 or {}).get("realtime_v2_1") or r_k
                        segs_39 = int(((t4_39 or {}).get("arduino") or {}).get("segments") or rk_39.get("segments") or 0)
                        if (
                            _knots_ok(kn_39, cfg_s)
                            and segs_39 <= max_segs
                            and ((t4_39 is None) or t4_39.get("status") in ("TIMER4_OK", "TIMER4_OK_SHIFTED", "SKIPPED_V21_NOT_FOUND"))
                            and (pp is None or float(np.max(np.abs(ro_39[0, :6] - pp))) <= 1e-6)
                        ):
                            b1_39 = evaluate_b1_spline_accuracy(ro_39, rows, cfg_s, step_mm=float(step), n_per_knot=20, toc_do_v39=None)
                            ff_39 = evaluate_full_file_z_min(ro_39, float(step), cfg_s, max_overshoot_mm=1.6, toc_do_v39=None)
                            if ((b1_39.get("status") != "OK") or (float((b1_39.get("z_mm") or {}).get("max", 0.0)) <= 1.60 + 1e-6)) and bool(ff_39.get("passes_z_safety_gate", True)):
                                rows_out, kn, t4, r_k, b1_pt, ff_pt = ro_39, kn_39, t4_39, rk_39, b1_39, ff_39
                    ws = (
                        check_workspace_safety(rows_out, cfg_s, rinfo["T_robot_paper"], sheet_wh=sheet_wh, strict_sheet_bounds=strict_sh)
                        if bool(cfg_s.get("workspace_check", True)) else None
                    )
                    files.append(dict(rows=rows_out, dense=rows, realtime_v2_1=r_k, d1_knots=kn, timer4_v2_1=t4,
                                      workspace_safety=ws, pieces=[cur, cur], accuracy_b1_part=b1_pt, full_file_z_min=ff_pt))
                elif dep < 10 and len(tr_s["P"]) > 8:
                    halves = _lift_split(tr_s, lift)
                    sub_q[0:0] = [(h, dep + 1) for h in halves]
                else:
                    return None
            cur += 1
    # V33(3): Post-merge pass — coalesce any adjacent files whose combined segments fit <= max_segs
    # and pass ALL protocol + handoff + Z <= 1.6 mm gates (keeping file count minimal without loosening Z).
    merged_any = True
    while merged_any and len(files) >= 2:
        merged_any = False
        k = 0
        while k + 1 < len(files):
            fa, fb = files[k], files[k + 1]
            pa, pb = fa.get("pieces"), fb.get("pieces")
            sa = int((fa.get("realtime_v2_1") or {}).get("segments") or 0)
            sb = int((fb.get("realtime_v2_1") or {}).get("segments") or 0)
            if pa and pb and pa[1] + 1 == pb[0] and (sa + sb) <= max_segs:
                prev_k = files[k - 1]["rows"][-1, :6] if k > 0 else None
                cand_m = _finalize_range(pa[0], pb[1], prev_k)
                if cand_m is not None:
                    # Verify exact handoff to files[k+2] if present; if tail_ext shifted the +45 mm air apex,
                    # re-finalize files[k+2..] aligned to the new handoff pose instead of discarding a valid merge!
                    ok_next = True
                    realigned_tail = None
                    if k + 2 < len(files):
                        end_m = cand_m["rows"][-1, :6]
                        start_nxt = files[k + 2]["rows"][0, :6]
                        if float(np.max(np.abs(end_m - start_nxt))) > 1e-6:
                            realigned_tail = []
                            cur_prev = end_m
                            for ft in files[k + 2:]:
                                pt = ft.get("pieces")
                                if not pt:
                                    ok_next = False
                                    break
                                cand_t = _finalize_range(pt[0], pt[1], cur_prev)
                                if cand_t is None:
                                    ok_next = False
                                    break
                                realigned_tail.append(cand_t)
                                cur_prev = cand_t["rows"][-1, :6]
                    if ok_next:
                        if realigned_tail is not None:
                            files[k:] = [cand_m] + realigned_tail
                        else:
                            files[k:k + 2] = [cand_m]
                        merged_any = True
                        continue
            k += 1
    return files, cuts, zcap_rep, safe_data


def _realtime_parts(tr: Dict[str, Any], cfg: Dict[str, Any], center: np.ndarray, starts: List[int],
                    data: np.ndarray, out: Path, info: Dict[str, Any],
                    sheet_wh: Optional[Tuple[float, float]] = None) -> List[Dict[str, Any]]:
    """V31/V32 Việc 3+4 priority order (NO angle reduction, NO auto-shrink, NEVER d1=4 mm,
    HARD Z-safety gate B1 Z <= 1.6 mm & full-file z_min <= press_max + 1.6 mm on EVERY file):
    (i)   d1 = 2 mm, 1 file if <= 29,000 segs AND passes Z-safety;
    (ii)  d1 = 3 mm, 1 file if <= 29,000 segs AND passes Z-safety;
    (iii) multi-file split: prefer d1 = 3 mm if it uses fewer files than d1 = 2 mm AND passes Z-safety (2d);
          otherwise use d1 = 2 mm! Air-only cuts, each file <= 29,000 segs, exact handoff, named 01, 02...
    V32 Việc 4: if v2_2 non-uniform timing fails any Z-safety / accuracy / protocol gate, automatically
    falls back to uniform timing (`_force_uniform_timing=True`) and logs the reason."""
    from ..kiem_quy_dao.v21_plan import resolve_planner_dir, planner_name
    v21 = resolve_planner_dir(cfg)
    pname = planner_name(v21)
    if pname == "v2_2" and not bool(cfg.get("_force_uniform_timing", False)):
        try:
            return _realtime_parts_impl(tr, cfg, center, starts, data, out, info, v21, sheet_wh=sheet_wh)
        except Exception as exc:
            # Automatic fallback to uniform timing (never swallow unreachable IK errors!)
            if "VƯỢT TẦM VỚI ROBOT" in str(exc):
                raise
            info["v32_timing_fallback"] = dict(
                applied=True,
                reason=f"Tự lùi về chia đều (uniform) vì chia theo điểm không đạt cổng V32: {type(exc).__name__}: {exc}",
            )
            info["_force_uniform_used"] = True
            cfg_u = dict(cfg, _force_uniform_timing=True)
            return _realtime_parts_impl(tr, cfg_u, center, starts, data, out, info, v21, sheet_wh=sheet_wh)
    return _realtime_parts_impl(tr, cfg, center, starts, data, out, info, v21, sheet_wh=sheet_wh)


def _realtime_parts_impl(tr: Dict[str, Any], cfg: Dict[str, Any], center: np.ndarray, starts: List[int],
                         data: np.ndarray, out: Path, info: Dict[str, Any], v21: Path,
                         sheet_wh: Optional[Tuple[float, float]] = None) -> List[Dict[str, Any]]:
    """V32 bổ sung (bước d1 mặc định 3 mm):
    - Default `d1_step_mm = 3.0`: try 1 file at 3 mm directly (NEVER try 2 mm first; NEVER use 4 mm);
      if > max_segs, split at 3 mm; if any single file fails Z-safety (> 1.6 mm) at 3 mm, ONLY THAT FILE
      falls back to 2 mm with an explicit reason!
    - If user explicitly selected `d1_step_mm = 2.0`: run 1-file or multi-file at 2.0 mm."""
    from ..kiem_quy_dao.v21_plan import planner_name as _pname_impl
    step0 = min(float(cfg.get("d1_step_mm", cfg.get("v21_step_mm", 3.0))), 3.0)
    ev_split = bool(cfg.get("tach_file_theo_su_kien", False)) and _pname_impl(v21) == "v2_2"
    max_segs = max(int(cfg.get("max_segments_per_file", 29000)), 95000) if ev_split else int(cfg.get("max_segments_per_file", 29000))
    if bool(cfg.get("one_file", True)):
        one = _one_file(tr, cfg, center, data, out, info, step0, v21, sheet_wh=sheet_wh)
        if one is not None:
            return one

    # Multi-file split at user's chosen step (default 3.0 mm, with per-file 2.0 mm Z-fallback inside _split_for_step)
    res_main = _split_for_step(
        tr, cfg, center, starts, step0, v21, sheet_wh=sheet_wh, max_segs=max_segs,
        data_robot=data, T_robot_paper=info.get("T_robot_paper"),
    )
    if res_main is not None:
        files_chosen, cuts, zcap_chosen, safe_chosen = res_main
        step_chosen = step0
    elif step0 >= 2.5:
        res2 = _split_for_step(
            tr, cfg, center, starts, 2.0, v21, sheet_wh=sheet_wh,
            max_segs=max_segs, max_files_abort=None,
            data_robot=data, T_robot_paper=info.get("T_robot_paper"),
        )
        if res2 is None:
            raise RuntimeError(
                "KHÔNG ĐẠT CỔNG AN TOÀN Z (B1 Z > 1,6 mm hoặc z_min toàn file vượt ngưỡng) ở cả d1=3 mm và d1=2 mm."
            )
        files_chosen, cuts, zcap_chosen, safe_chosen = res2
        step_chosen = 2.0
    else:
        raise RuntimeError(
            f"KHÔNG ĐẠT CỔNG AN TOÀN Z / CHIA FILE tại d1={step0:g} mm."
        )

    info["local_z_cap"] = {k: v for k, v in zcap_chosen.items() if k != "adjusted_mask"}
    adj_m_2c = np.asarray(zcap_chosen.get("adjusted_mask", np.zeros(len(safe_chosen), dtype=bool)), dtype=bool).copy()
    extra_part_adj = [f["part_adj_rows"] for f in files_chosen if f.get("part_adj_rows") is not None and len(f["part_adj_rows"])]
    if extra_part_adj:
        info["_extra_part_adj_rows"] = np.vstack(extra_part_adj)
    info["_adj_mask_2c"] = adj_m_2c
    info["_unshaved_dense_safe"] = safe_chosen

    # Aggregate worst full_file_z_min across all parts
    ff_list = [f.get("full_file_z_min") for f in files_chosen if isinstance(f.get("full_file_z_min"), dict) and f["full_file_z_min"].get("status") == "OK"]
    if ff_list:
        worst_ff = max(ff_list, key=lambda x: float(x.get("z_overshoot_beyond_press_max_mm", 0.0)))
        info["full_file_z_min"] = dict(
            status="OK",
            z_min_full_mm=round(min(float(x["z_min_full_mm"]) for x in ff_list), 3),
            z_min_phase_d_mm=round(min(float(x["z_min_phase_d_mm"]) for x in ff_list), 3),
            z_min_phase_d1_mm=round(min(float(x["z_min_phase_d1_mm"]) for x in ff_list), 3),
            z_min_phase_d2_mm=round(min(float(x["z_min_phase_d2_mm"]) for x in ff_list), 3),
            press_max_knots_mm=round(max(float(x["press_max_knots_mm"]) for x in ff_list), 3),
            press_max_sim_full_mm=round(max(float(x["press_max_sim_full_mm"]) for x in ff_list), 3),
            z_overshoot_beyond_press_max_mm=round(max(float(x["z_overshoot_beyond_press_max_mm"]) for x in ff_list), 3),
            z_safety_limit_mm=worst_ff.get("z_safety_limit_mm"),
            worst_phase=worst_ff.get("worst_phase"),
            passes_z_safety_gate=all(bool(x.get("passes_z_safety_gate", False)) for x in ff_list),
        )

    single = len(files_chosen) == 1
    step_effective = float(files_chosen[0].get("step_mm", step_chosen)) if single else step_chosen
    cfg_out = dict(cfg, d1_step_mm=step_effective)
    info["d1_step_mm"] = step_effective
    out_files = []
    from ..kiem_quy_dao.feasibility import evaluate_feasibility, feasibility_sheet_rows
    for k, f in enumerate(files_chosen, 1):
        base_nm = "chay_quy_dao_robot.xlsx" if single else f"chay_quy_dao_robot_{k:02d}.xlsx"
        nm = dry_run_filename(base_nm, cfg_out)
        step_f = float(f.get("step_mm", step_chosen))
        cfg_f = dict(cfg_out, d1_step_mm=step_f)
        feas_k = evaluate_feasibility(
            f["rows"], cfg_f, step_mm=step_f, realtime_v2_1=f.get("realtime_v2_1"),
            ink_dip_report=info.get("ink_dip"),
        )
        feas_k["full_file_z_min"] = f.get("full_file_z_min")
        if f.get("z_fallback_from_3mm_reason"):
            feas_k["z_fallback_from_3mm_reason"] = f["z_fallback_from_3mm_reason"]
        write_v21_excel(
            out / nm, f["rows"],
            notes=_run_notes(nm, k, len(files_chosen), step_f, f, cfg_f),
            feasibility_rows=feasibility_sheet_rows(feas_k, full_file_z_min=f.get("full_file_z_min")),
        )
        if not single:
            info.setdefault("_dense_parts", {})[nm] = f["dense"]
        out_files.append(dict(file=nm, rows=int(len(f["rows"])), step_mm=step_f,
                              z_fallback_from_3mm_reason=f.get("z_fallback_from_3mm_reason"),
                              realtime_v2_1=f["realtime_v2_1"],
                              d1_knots=f["d1_knots"], timer4_v2_1=f["timer4_v2_1"],
                              workspace_safety=f.get("workspace_safety"),
                              feasibility=feas_k,
                              accuracy_b1_part=f.get("accuracy_b1_part"),
                              full_file_z_min=f.get("full_file_z_min"),
                              _rows_out=f["rows"], pieces=f["pieces"]))

    # Verify exact air handoff continuity across all consecutive part boundaries
    paper_z_eff = float(cfg_out.get("paper_z_robot_mm", 0.0)) + effective_z_offset_mm(cfg_out)
    handoffs = []
    for k in range(len(files_chosen) - 1):
        p_end = files_chosen[k]["rows"][-1, :6]
        p_nxt = files_chosen[k + 1]["rows"][0, :6]
        d_xyz = float(np.linalg.norm(p_end[:3] - p_nxt[:3]))
        d_rpy = float(np.max(np.abs(p_end[3:6] - p_nxt[3:6])))
        z_air = float(min(p_end[2], p_nxt[2]) - paper_z_eff)
        handoffs.append(dict(
            between=[out_files[k]["file"], out_files[k + 1]["file"]],
            pose_xyz_mm=[round(float(v), 3) for v in p_end[:3]],
            pose_rpy_deg=[round(float(v), 3) for v in p_end[3:6]],
            air_height_mm=round(z_air, 2),
            xyz_diff_mm=float(f"{d_xyz:.3e}"),
            rpy_diff_deg=float(f"{d_rpy:.3e}"),
            exact=bool(d_xyz <= 1e-6 and d_rpy <= 1e-6 and z_air >= 5.5),
        ))

    tot = sum(float(f_["realtime_v2_1"].get("t_den_s", 0)) + float(f_["realtime_v2_1"].get("t_viet_s", 0))
              + float(f_["realtime_v2_1"].get("t_ve_s", 0)) for f_ in out_files)
    info["split_plan"] = dict(
        status="MOT_FILE" if single else "CHIA_FILE",
        files=len(out_files),
        step_mm=step_effective,
        max_segments_per_file=max_segs,
        total_s=round(tot, 1),
        cut_points=len(cuts),
        stroke_cuts=sum(1 for f_ in out_files if f_["pieces"][0] < len(cuts) and cuts[f_["pieces"][0]]["kind"] == "stroke"),
        handoffs=handoffs,
        handoff_all_exact=all(h["exact"] for h in handoffs),
        estimate="V31 air-only split (<=29000 segs/file, exact air handoff pose, verified with real v2_1 chain)",
    )
    _write_run_guide(out, out_files, step_effective, cfg_out, handoffs=handoffs)
    return out_files


def _insert_ink_dips_robot(data: np.ndarray, cfg: Dict[str, Any]) -> Tuple[np.ndarray, Dict[str, Any]]:
    """V29 V3 (R2): when ink_dip_enabled is True, insert smooth go -> dip -> return segments to the ink well
    at the nearest pen-up apex (stroke/letter boundary) whenever cumulative on-paper stroke length exceeds
    `ink_max_stroke_mm_per_dip`. All ink-well coordinates are PROVISIONAL until measured by the operator."""
    from .robot_d1_export import effective_z_offset_mm, paper_plane_z_at
    if not bool(cfg.get("ink_dip_enabled", False)):
        return data, dict(enabled=False, dip_count=0, status="DISABLED_DEFAULT")
    arr = np.asarray(data, float)
    if len(arr) < 4:
        return arr, dict(enabled=True, dip_count=0, status="TOO_SHORT")
    well_xy = cfg.get("ink_well_xy_mm", [300.0, -170.0])
    wx, wy = float(well_xy[0]), float(well_xy[1])
    z_off = effective_z_offset_mm(cfg)
    wz = float(cfg.get("ink_well_z_mm", cfg.get("paper_z_robot_mm", 0.0))) + z_off
    dip_depth = max(float(cfg.get("ink_dip_depth_mm", 4.0)), 0.5)
    z_dip = wz - dip_depth
    z_clear_rel = max(float(cfg.get("ink_dip_clear_z_mm", 25.0)), 10.0)
    z_surf = paper_plane_z_at(arr[:, 0], arr[:, 1], cfg) + z_off
    z_clear = max(float(z_surf.max()), wz) + z_clear_rel
    max_stroke_mm = max(float(cfg.get("ink_max_stroke_mm_per_dip", 500.0)), 20.0)
    on = arr[:, 2] < (z_surf - 0.01)

    # Identify all pen-up gaps between pen-down runs (apex index = highest z in each gap)
    gap_apexes: Dict[int, int] = {}
    i = 0
    n_p = len(arr)
    while i < n_p:
        if on[i]:
            i += 1
            continue
        g0 = i
        while i < n_p and not on[i]:
            i += 1
        g1 = i
        if g0 > 0 and g1 < n_p:
            ap = g0 + int(np.argmax(arr[g0:g1, 2]))
            gap_apexes[ap] = ap

    def _leg(p_a, r_a, p_b, r_b, ds=1.0):
        L = float(np.linalg.norm(p_b - p_a))
        n = max(int(math.ceil(L / max(ds, 0.25))), 4)
        u = np.linspace(0.0, 1.0, n + 1)[1:]
        s_mj = u ** 3 * (10.0 - 15.0 * u + 6.0 * u * u)
        P_ = p_a[None, :] + s_mj[:, None] * (p_b - p_a)[None, :]
        R_ = r_a[None, :] + s_mj[:, None] * (r_b - r_a)[None, :]
        return P_, R_

    def _build_dip_detour(anchor_row: np.ndarray) -> np.ndarray:
        p0 = anchor_row[:3].copy()
        r0 = anchor_row[3:6].copy()
        # Choose vertical RPY on the same unwrap branch as r0[0] to prevent 360-deg wrist jump
        rx_v = -180.0 if r0[0] < 0 else 180.0
        r_vert = np.array([rx_v, 0.0, 0.0], float)
        p_up = np.array([p0[0], p0[1], max(float(p0[2]), z_clear)], float)
        p_w_hi = np.array([wx, wy, z_clear], float)
        p_w_lo = np.array([wx, wy, z_dip], float)
        # Smooth corner-free cubic Bezier travel to/from well at z_clear, vertical dip down & up at well
        segs = [
            _leg(p0, r0, p_up, r_vert, ds=1.0),
            _leg(p_up, r_vert, p_w_hi, r_vert, ds=1.5),
            _leg(p_w_hi, r_vert, p_w_lo, r_vert, ds=0.8),
            _leg(p_w_lo, r_vert, p_w_hi, r_vert, ds=0.8),
            _leg(p_w_hi, r_vert, p_up, r_vert, ds=1.5),
            _leg(p_up, r_vert, p0, r0, ds=1.0),
        ]
        Ps = np.vstack([x[0] for x in segs])
        Rs = np.vstack([x[1] for x in segs])
        Ts = np.zeros(len(Ps), float)
        return np.c_[Ps, Rs, Ts]

    chunks = []
    prev = 0
    cum_ink = 0.0
    dip_at_mm: List[float] = []
    total_ink_seen = 0.0
    for k in range(1, n_p):
        if on[k - 1] and on[k]:
            dl = float(np.linalg.norm(arr[k, :3] - arr[k - 1, :3]))
            cum_ink += dl
            total_ink_seen += dl
        if k in gap_apexes and cum_ink >= max_stroke_mm:
            chunks.append(arr[prev:k + 1])
            chunks.append(_build_dip_detour(arr[k]))
            prev = k + 1
            dip_at_mm.append(round(total_ink_seen, 1))
            cum_ink = 0.0
    chunks.append(arr[prev:])
    out = np.vstack(chunks)
    # Enforce strictly increasing timestamps t
    t_col = out[:, 6].copy()
    if len(t_col) >= 2:
        ds = np.linalg.norm(np.diff(out[:, :3], axis=0), axis=1)
        out[:, 6] = np.r_[0.0, np.cumsum(np.maximum(ds / 40.0, 1e-4))]
    rep = dict(
        enabled=True,
        status=cfg.get("ink_dip_status", "PROVISIONAL_INK_WELL_NOT_MEASURED"),
        ink_well_xy_mm=[wx, wy],
        ink_well_z_mm=round(wz - z_off, 3),
        ink_dip_depth_mm=dip_depth,
        ink_max_stroke_mm_per_dip=max_stroke_mm,
        dip_count=len(dip_at_mm),
        dip_after_stroke_mm=dip_at_mm,
    )
    return out, rep


def _one_file(tr, cfg, center, data, out, info, step, v21, sheet_wh=None):
    """V31 Việc 3 + Chỉ đạo 1/2c: try ONE file at d1 = 2 mm (<= 29,000 segs), then d1 = 3 mm (<= 29,000 segs).
    - NEVER uses d1 = 4 mm!
    - NEVER reduces pen tilt/rotation or shaves on-paper points (only air-only shave if strictly needed).
    - Strictly enforces HARD Z-SAFETY GATE: B1 Z max <= 1.6 mm AND full-file simulated z_min (d+d1+d2) <= press_max + 1.6 mm!
    - Requires D1_KNOTS, TIMER4_OK, IK = 0/0, and segments <= max_segments_per_file (default 29,000)."""
    from ..kiem_quy_dao.v21_plan import realtime_check, v21_ready_rows, shave_for_one_file, estimate_step_feasibility, planner_name, refine_mixed_d1_for_z_safety, to_d1_knots
    from ..kiem_quy_dao.accuracy_audit import enforce_local_z_safety, evaluate_b1_spline_accuracy, evaluate_full_file_z_min
    paper_z_eff = float(cfg.get("paper_z_robot_mm", 0.0)) + effective_z_offset_mm(cfg)
    raw_in = np.asarray(data, float)
    dry_run = bool(cfg.get("dry_run", False))
    rows0_fast = _pad_safe_air_endpoints(raw_in, paper_z_eff, safe_z_above=45.0, dry_run=dry_run)
    step_clamped = min(float(step), 3.0)
    allow_mixed_one = bool(cfg.get("mixed_d1_z_safety", True)) and planner_name(v21) == "v2_2"
    # V33(3) Cách 2: try 3 mm directly; if 3 mm fails Z-safety (> 1.6 mm), FIRST try mixed d1 (step=0.0,
    # keeping 3 mm everywhere and inserting 1.5 mm ONLY at violating spot); fall back to 2 mm only if needed!
    steps: List[Tuple[float, bool]] = [(step_clamped, False)]
    ev_split_one = bool(cfg.get("tach_file_theo_su_kien", False)) and planner_name(v21) == "v2_2"
    max_segs = max(int(cfg.get("max_segments_per_file", 29000)), 95000) if ev_split_one else int(cfg.get("max_segments_per_file", 29000))
    strict_sh = bool(cfg.get("strict_sheet_bounds", True))
    sp_sc = float(cfg.get("v22_speed_scale", 1.0))
    unif_fl = bool(cfg.get("_force_uniform_timing", False))
    fw_lim_one = int(cfg.get("firmware_max_segments", 30000))
    tried = []
    chosen = None
    z_fb_reason = None
    mixed_rep_one = None
    idx_s = 0
    while idx_s < len(steps):
        st, allow_2c_here = steps[idx_s]
        idx_s += 1
        if abs(st) <= 1e-12:
            # V33(3) Cách 2: mixed d1 (exact Excel knots via v2_2 spacing=0)
            cfg_s = dict(cfg, d1_step_mm=0.0)
            mx_rows, mx_rep = refine_mixed_d1_for_z_safety(rows0_fast, cfg, v21, base_step_mm=step_clamped)
            if not mx_rep.get("passes"):
                tried.append(dict(step_mm=0.0, status="MIXED_D1_Z_FAILED", detail=mx_rep))
                if (2.0, False) not in steps:
                    steps.append((2.0, False))
                continue
            safe_raw = raw_in
            zcap_rep = dict(
                applied=False, n_capped_segments=0, capped_length_mm=0.0, total_on_paper_mm=0.0,
                capped_frac=0.0, min_rate_cap_deg_per_mm=None, b1_z_max_mm=mx_rep.get("b1_z_max_mm"),
                passes_z_1p6=True, adjusted_mask=np.zeros(len(raw_in), dtype=bool),
                fallback_2c_used=False, mixed_d1=mx_rep,
            )
            rows0 = rows0_fast
            rows = mx_rows
            shave_rep = None
            mixed_rep_one = mx_rep
            z_fb_reason = (
                f"Bước d1 hỗn hợp (v2_2 d1=0): giữ 3 mm chung + chèn cục bộ {mx_rep.get('inserted_knots', 0)} điểm "
                f"(min {mx_rep.get('chord_min_mm')} mm) tại chỗ cần an toàn Z → B1 Z={mx_rep.get('b1_z_max_mm')} mm, "
                f"Z_full ov={mx_rep.get('z_full_overshoot_mm')} mm"
            )
        else:
            feas = estimate_step_feasibility(rows0_fast, v21, st, paper_z=paper_z_eff, speed_scale=sp_sc, uniform=unif_fl)
            if feas is not None:
                if feas.get("status") == "LOI_IK":
                    tried.append(dict(step_mm=st, status="LOI_IK"))
                    continue
                if float(feas.get("est_p90_s", 0.0)) > max_segs * _SEG_S * 1.15:
                    tried.append(dict(step_mm=st, status="FAST_SKIP_EST_OVER_LIMIT", est_p90_s=feas["est_p90_s"]))
                    continue

            cfg_s = dict(cfg, d1_step_mm=st)
            if allow_2c_here:
                safe_raw, zcap_rep = enforce_local_z_safety(
                    raw_in, cfg_s, step_mm=st, target_b1_z_mm=1.58, max_iters=10, safe_z_above=45.0,
                )
                zcap_rep["fallback_2c_used"] = bool(zcap_rep.get("applied", False))
                if not zcap_rep.get("passes_z_1p6", False):
                    tried.append(dict(step_mm=st, status="B1_Z_OVER_1P6", b1_z_max_mm=zcap_rep.get("b1_z_max_mm")))
                    continue
            else:
                safe_raw = raw_in
                zcap_rep = dict(
                    applied=False, n_capped_segments=0, capped_length_mm=0.0, total_on_paper_mm=0.0,
                    capped_frac=0.0, min_rate_cap_deg_per_mm=None, b1_z_max_mm=None, passes_z_1p6=True,
                    adjusted_mask=np.zeros(len(raw_in), dtype=bool), fallback_2c_used=False,
                )

            rows0 = _pad_safe_air_endpoints(safe_raw, paper_z_eff, safe_z_above=45.0, dry_run=dry_run)
            rows = rows0
            shave_rep = None

            # Fast B1 Z pre-check at d1 >= 2.5 mm before slow Timer4 when mixed_d1 is available
            if st >= 2.5 and allow_mixed_one:
                kn_fast, kn_frep = to_d1_knots(rows0, v21, float(st), paper_z=paper_z_eff)
                if _knots_ok(kn_frep, cfg_s):
                    b1_fast = evaluate_b1_spline_accuracy(kn_fast, rows0, cfg_s, step_mm=float(st), n_per_knot=16, toc_do_v39=False)
                    b1_zf = float((b1_fast.get("z_mm") or {}).get("max", 0.0)) if b1_fast.get("status") == "OK" else 0.0
                    if b1_fast.get("status") == "OK" and b1_zf > 1.65:
                        tried.append(dict(step_mm=st, status="FAST_B1_Z_OVER_1P65", b1_z_max_mm=round(b1_zf, 3)))
                        if (0.0, False) not in steps:
                            steps.append((0.0, False))
                        continue

        def _build_step_candidate(src_rows: np.ndarray, toc_do_v39=False):
            r_in = src_rows
            sh_r = None
            ro, kn_o, t4_o = v21_ready_rows(r_in, cfg_s, toc_do_v39=toc_do_v39)
            t4_s = (t4_o or {}).get("status")
            segs_o = int(((t4_o or {}).get("arduino") or {}).get("segments")
                         or ((t4_o or {}).get("realtime_v2_1") or {}).get("segments") or 0)
            # V31: ONLY strict AIR-ONLY shave (0.0 mm on-paper distortion!) when > max_segs or QUA_GIOI_HAN
            if t4_s == "QUA_GIOI_HAN" or (segs_o > max_segs):
                cand_a, sh_a = shave_for_one_file(
                    r_in, v21, st, target_s=min(max_segs * _SEG_S * 0.94, 1800.0 if ev_split_one else 540.0),
                    paper_z=paper_z_eff, max_paper_dev_mm=0.0,
                    max_press_dev_mm=0.0, max_iter=14, proactive=False,
                )
                ro_a, kn_a, t4_a = v21_ready_rows(cand_a, cfg_s, toc_do_v39=toc_do_v39)
                segs_a = int(((t4_a or {}).get("arduino") or {}).get("segments")
                             or ((t4_a or {}).get("realtime_v2_1") or {}).get("segments") or 0)
                if ((t4_a or {}).get("status") in ("TIMER4_OK", "TIMER4_OK_SHIFTED", "SKIPPED_V21_NOT_FOUND")
                        and _knots_ok(kn_a, cfg_s) and segs_a <= max_segs):
                    r_in, ro, kn_o, t4_o, sh_r = cand_a, ro_a, kn_a, t4_a, sh_a
                    t4_s = (t4_o or {}).get("status")
            return r_in, ro, kn_o, t4_o, t4_s, sh_r

        rows, rows_out, kn, t4, t4_st, sh_add = _build_step_candidate(rows, toc_do_v39=False)
        if sh_add is not None:
            shave_rep = sh_add

        if not _knots_ok(kn, cfg_s):
            tried.append(dict(step_mm=st, status=(kn or {}).get("status", "D1_KNOTS_FAILED"),
                              error=str((kn or {}).get("error", ""))[:160]))
            continue
        if t4 is not None and t4_st not in ("TIMER4_OK", "TIMER4_OK_SHIFTED", "SKIPPED_V21_NOT_FOUND"):
            tried.append(dict(step_mm=st, status=t4_st, error=str(t4.get("error", ""))[:160]))
            continue

        r0 = (t4 or {}).get("realtime_v2_1")
        if r0 is None:
            r0 = realtime_check(rows_out, v21, st, speed_scale=sp_sc, uniform=unif_fl, firmware_max_segments=fw_lim_one, toc_do_v39=False, tach_file_theo_su_kien=ev_split_one)
        if r0.get("status") not in ("CHAY_DUOC", "SKIPPED_V21_NOT_FOUND"):
            tried.append(dict(step_mm=st, status=r0.get("status"), error=str(r0.get("error", ""))[:160]))
            continue

        segs_used = int(((t4 or {}).get("arduino") or {}).get("segments") or r0.get("segments") or 0)
        if segs_used > max_segs:
            tried.append(dict(step_mm=st, status="OVER_MAX_SEGMENTS_PER_FILE", segments=segs_used, max_segments=max_segs))
            continue

        # Directive 1 MANDATORY Z-SAFETY GATE on the exact exported rows_out (B1 Z <= 1.6 & full-file d+d1+d2 z_min)!
        b1_chk = evaluate_b1_spline_accuracy(rows_out, rows0, cfg_s, step_mm=st, n_per_knot=20, toc_do_v39=False)
        ff_chk = evaluate_full_file_z_min(rows_out, st, cfg_s, max_overshoot_mm=1.6, toc_do_v39=False)
        b1_z_v = float((b1_chk.get("z_mm") or {}).get("max", 0.0)) if b1_chk.get("status") == "OK" else 0.0
        if b1_z_v > 1.60 + 1e-6 or not bool(ff_chk.get("passes_z_safety_gate", True)):
            tried.append(dict(step_mm=st, status="Z_SAFETY_GATE_FAILED",
                              b1_z_max_mm=round(b1_z_v, 3), full_file_z_min=ff_chk))
            if st >= 2.5 and allow_mixed_one and (0.0, False) not in steps:
                steps.append((0.0, False))
            elif (st >= 2.5 or abs(st) <= 1e-12) and (2.0, False) not in steps:
                z_fb_reason = (
                    f"Không đạt cổng an toàn Z ≤ 1,6 mm ở d1={st:g} mm "
                    f"(B1 Z={b1_z_v:.2f} mm, Z_full ov={ff_chk.get('z_overshoot_beyond_press_max_mm')} mm) → lùi file này về d1=2 mm"
                )
                steps.append((2.0, False))
            elif not allow_2c_here and (st, True) not in steps:
                z_fb_reason = (
                    f"Cả d1=3mm, mixed d1, d1=2mm (không đổi góc) đều vượt Z ≤ 1,6 mm "
                    f"(B1 Z={b1_z_v:.2f} mm) → bất khả kháng dùng kẹp cục bộ 2c"
                )
                steps.append((st, True))
            continue

        # Tool-side B1 optimization at d1 >= 2.5 mm via quintic-aware air-bridge phase alignment (0.000 mm paper dev)
        _alt_v39_cand = None
        if st >= 2.5 and bool(cfg.get("b1_quintic_phase_align", True)):
            try:
                from ..kiem_quy_dao.accuracy_audit import align_air_phase_for_quintic_b1
                b1_before = b1_chk
                rows_pa_src = align_air_phase_for_quintic_b1(rows, paper_z=paper_z_eff, step_mm=st, max_arch_lift_mm=5.0)
                rows_pa, ro_pa, kn_pa, t4_pa, t4s_pa, sh_pa = _build_step_candidate(rows_pa_src, toc_do_v39=False)
                if (_knots_ok(kn_pa, cfg_s)
                        and (t4_pa is None or t4s_pa in ("TIMER4_OK", "TIMER4_OK_SHIFTED", "SKIPPED_V21_NOT_FOUND"))):
                    r0_pa = (t4_pa or {}).get("realtime_v2_1") or realtime_check(ro_pa, v21, st, speed_scale=sp_sc, uniform=unif_fl, firmware_max_segments=fw_lim_one, toc_do_v39=False, tach_file_theo_su_kien=ev_split_one)
                    segs_pa = int(((t4_pa or {}).get("arduino") or {}).get("segments") or r0_pa.get("segments") or 0)
                    if r0_pa.get("status") in ("CHAY_DUOC", "SKIPPED_V21_NOT_FOUND") and segs_pa <= max_segs:
                        b1_after = evaluate_b1_spline_accuracy(ro_pa, rows0, cfg_s, step_mm=st, n_per_knot=20, toc_do_v39=False)
                        ff_after = evaluate_full_file_z_min(ro_pa, st, cfg_s, max_overshoot_mm=1.6, toc_do_v39=False)
                        def _b1_sc(b):
                            if not b or b.get("status") != "OK":
                                return 1e9
                            return (
                                float(b["xy_mm"]["p95"]) + 0.55 * float(b["xy_mm"]["max"])
                                + 0.45 * float(b["z_mm"]["p95"]) + 0.70 * float(b["z_mm"]["max"])
                                + 0.04 * float(b["axis_deg"]["max"])
                            )
                        sc_b, sc_a = _b1_sc(b1_before), _b1_sc(b1_after)
                        no_spike = (
                            b1_after.get("status") == "OK"
                            and float(b1_after["xy_mm"]["max"]) <= float(b1_before["xy_mm"]["max"]) + 0.03
                            and float(b1_after["z_mm"]["max"]) <= min(float(b1_before["z_mm"]["max"]) + 0.05, 1.60)
                            and bool(ff_after.get("passes_z_safety_gate", True))
                        )
                        adopted = bool(sc_a < sc_b - 1e-4 and no_spike)
                        info["b1_opt_3mm"] = dict(
                            method="QUINTIC_AIR_PHASE_ALIGN_0MM_PAPER_DEV",
                            adopted=adopted,
                            segs_before=segs_used,
                            segs_after=segs_pa,
                            b1_before=dict(xy=b1_before.get("xy_mm"), z=b1_before.get("z_mm"), ax=b1_before.get("axis_deg")),
                            b1_after=dict(xy=b1_after.get("xy_mm"), z=b1_after.get("z_mm"), ax=b1_after.get("axis_deg")),
                            score_before=round(sc_b, 4),
                            score_after=round(sc_a, 4),
                        )
                        if adopted:
                            _alt_v39_cand = (rows, shave_rep)
                            rows, rows_out, kn, t4, r0, ff_chk = rows_pa, ro_pa, kn_pa, t4_pa, r0_pa, ff_after
                            if sh_pa is not None:
                                shave_rep = sh_pa
                        elif no_spike:
                            _alt_v39_cand = (rows_pa, sh_pa if sh_pa is not None else shave_rep)
            except Exception:
                pass

        # V39T2 T1 (+kiểm 16:30): chạy V39 trên tối đa 2 phương án tốt nhất của vòng tìm kiếm (trước & sau phase-align nếu có),
        # kiểm lại đủ cổng (Timer4, đoạn, B1, Z, COM) và chọn phương án nhanh hơn; nếu trượt cổng -> giữ bản V38 đã kiểm.
        from ..kiem_quy_dao.v21_plan import is_v39_toc_do_enabled
        if is_v39_toc_do_enabled(v21):
            cands_v39 = [(rows, shave_rep)]
            if bool(cfg_s.get("v39_thu_2_phuong_an", False)) and "_alt_v39_cand" in locals() and _alt_v39_cand is not None:
                cands_v39.append(_alt_v39_cand)
            best_v39 = None
            for cand_rows, cand_sh in cands_v39:
                ro_39, kn_39, t4_39 = v21_ready_rows(cand_rows, cfg_s, toc_do_v39=None)
                t4s_39 = (t4_39 or {}).get("status")
                r0_39 = (t4_39 or {}).get("realtime_v2_1")
                if r0_39 is None and _knots_ok(kn_39, cfg_s):
                    r0_39 = realtime_check(ro_39, v21, st, speed_scale=sp_sc, uniform=unif_fl, firmware_max_segments=fw_lim_one, toc_do_v39=None, tach_file_theo_su_kien=ev_split_one)
                segs_39 = int(((t4_39 or {}).get("arduino") or {}).get("segments") or (r0_39 or {}).get("segments") or 0)
                ok_39 = (
                    _knots_ok(kn_39, cfg_s)
                    and (t4_39 is None or t4s_39 in ("TIMER4_OK", "TIMER4_OK_SHIFTED", "SKIPPED_V21_NOT_FOUND"))
                    and (r0_39 is not None and r0_39.get("status") in ("CHAY_DUOC", "SKIPPED_V21_NOT_FOUND"))
                    and segs_39 <= max_segs
                )
                if ok_39:
                    b1_39 = evaluate_b1_spline_accuracy(ro_39, rows0, cfg_s, step_mm=st, n_per_knot=20, toc_do_v39=None)
                    ff_39 = evaluate_full_file_z_min(ro_39, st, cfg_s, max_overshoot_mm=1.6, toc_do_v39=None)
                    b1_z_39 = float((b1_39.get("z_mm") or {}).get("max", 0.0)) if b1_39.get("status") == "OK" else 0.0
                    if ((b1_39.get("status") != "OK") or (b1_z_39 <= 1.60 + 1e-6)) and bool(ff_39.get("passes_z_safety_gate", True)):
                        tv_39 = float(r0_39.get("t_viet_s") or 1e9)
                        if best_v39 is None or tv_39 < best_v39[0] - 1e-6:
                            best_v39 = (tv_39, cand_rows, ro_39, kn_39, t4_39, r0_39, ff_39, cand_sh)
            if best_v39 is not None:
                _, rows, rows_out, kn, t4, r0, ff_chk, shave_rep = best_v39

        chosen = (st, rows, rows_out, kn, t4, r0, shave_rep, cfg_s, zcap_rep, safe_raw, ff_chk)
        break

    if chosen is not None:
        st, rows, rows_out, kn, t4, r0, shave_rep, cfg_s, zcap_rep, safe_raw, ff_chk = chosen
        info["local_z_cap"] = {k: v for k, v in zcap_rep.items() if k != "adjusted_mask"}
        info["_adj_mask_2c"] = zcap_rep.get("adjusted_mask")
        info["_unshaved_dense_safe"] = safe_raw
        info["full_file_z_min"] = ff_chk
        ws = (
            check_workspace_safety(rows_out, cfg_s, info["T_robot_paper"], sheet_wh=sheet_wh, strict_sheet_bounds=strict_sh)
            if bool(cfg.get("workspace_check", True)) else None
        )
        nm = dry_run_filename("chay_quy_dao_robot.xlsx", cfg_s)
        f = dict(rows=rows_out, step_mm=st, z_fallback_from_3mm_reason=z_fb_reason,
                 realtime_v2_1=r0, timer4_v2_1=t4, d1_knots=kn, workspace_safety=ws)
        from ..kiem_quy_dao.feasibility import evaluate_feasibility, feasibility_sheet_rows
        feas_rep = evaluate_feasibility(
            rows_out, cfg_s, step_mm=st, realtime_v2_1=r0, ink_dip_report=info.get("ink_dip"),
        )
        feas_rep["full_file_z_min"] = ff_chk
        if z_fb_reason:
            info["z_fallback_from_3mm_reason"] = z_fb_reason
            feas_rep["z_fallback_from_3mm_reason"] = z_fb_reason
        write_v21_excel(
            out / nm, rows_out,
            notes=_run_notes(nm, 1, 1, st, f, cfg_s),
            feasibility_rows=feasibility_sheet_rows(feas_rep, full_file_z_min=ff_chk),
        )
        tot = sum(float(r0.get(k, 0) or 0) for k in ("t_den_s", "t_viet_s", "t_ve_s"))
        info["one_file"] = dict(status="MOT_FILE", step_mm=st, z_fallback_from_3mm_reason=z_fb_reason,
                                shave=shave_rep, tried=tried)
        info["d1_step_mm"] = st
        dense_prev = rows0 if abs(st) <= 1e-12 else rows
        ext_up = float((kn or {}).get("tail_extension_up_mm") or 0.0)
        if ext_up > 0.0 and len(dense_prev) >= 2:
            end_up = dense_prev[-1].copy()
            end_up[2] += ext_up
            if end_up.shape[0] > 6:
                end_up[6] += ext_up / 20.0
            dense_prev = np.vstack([dense_prev, end_up])
        info["_dense_whole"] = dense_prev
        info["split_plan"] = dict(status="MOT_FILE", files=1, step_mm=st, max_segments_per_file=max_segs,
                                  total_s=round(tot, 1),
                                  estimate="whole text verified with the real planner chain (V32 <=29000 segs, Z-safe)")
        out_files = [dict(file=nm, rows=int(len(rows_out)), step_mm=st,
                          z_fallback_from_3mm_reason=z_fb_reason,
                          realtime_v2_1=r0, d1_knots=kn, timer4_v2_1=t4,
                          workspace_safety=ws, feasibility=feas_rep, full_file_z_min=ff_chk,
                          _rows_out=rows_out, pieces=[0, 0])]
        _write_run_guide(out, out_files, st, cfg_s)
        return out_files
    info["one_file"] = dict(status="KHONG_VUA_1_FILE", tried=tried,
                            reason=(tried[-1].get("error") or tried[-1].get("status")) if tried else "")
    return None


def _run_notes(name: str, k: int, n: int, step: float, f: Dict[str, Any], cfg: Optional[Dict[str, Any]] = None) -> List[str]:
    from ..kiem_quy_dao.v21_plan import resolve_planner_dir, planner_name
    cfg = cfg or {}
    pname = planner_name(resolve_planner_dir(cfg))
    mt = ((f.get("timer4_v2_1") or {}).get("manual_T") or {})
    rt = f.get("realtime_v2_1") or {}
    dry = bool(cfg.get("dry_run", False))
    sp = float(cfg.get("v22_speed_scale", 1.0)) if pname == "v2_2" else 1.0
    sp_txt = f"{sp:g}".replace(".", ",")
    cap = effective_max_press(cfg)
    max_segs = int(cfg.get("max_segments_per_file", 29000))
    tmode = rt.get("timing_mode", "NON_UNIFORM_V22" if pname == "v2_2" else "UNIFORM_V21")
    segs_v = ((f.get("timer4_v2_1") or {}).get("arduino") or {}).get("segments") or rt.get("segments")
    if pname == "v2_2":
        speed_rule = (
            f"Hệ số tốc độ ĐÃ KIỂM cho bộ file này: Tốc độ (×) = {sp_txt} — chỉ được chạy trong v2_2 Realtime ở hệ số TỪ {sp_txt} ĐẾN 1,0 "
            f"(KHÔNG đặt thấp hơn {sp_txt} vì số đoạn sẽ tăng và có thể vượt giới hạn 30.000 đoạn của Arduino)."
        )
        if sp <= 0.5 + 1e-6 and dry:
            safety_line = (
                f"BỘ FILE CHẠY KHÔ AN TOÀN (+30 mm, _CHAY_KHO_x{sp:g}): đã kiểm đủ bằng v2_2 ở hệ số {sp_txt} "
                f"(≤ {max_segs} đoạn, ≤ 4.200 xung/s, TIMER4_OK, an toàn Z). Đặt Tốc độ (×) = {sp_txt} khi chạy khô lần đầu."
            )
        else:
            safety_line = (
                f"LƯU Ý AN TOÀN: v2_2 CHƯA chạy trên robot thật. Muốn chạy thử khô +30 mm ở tốc độ 0,5 hãy xuất bộ file riêng "
                f"'_CHAY_KHO_x0.5' bằng nút 'Xuất bộ chạy khô +30 mm ở tốc độ 0,5' (KHÔNG nạp bộ file ×{sp_txt} này ở tốc độ thấp hơn {sp_txt})."
            )
    else:
        speed_rule = "Thời gian: chọn 'T tự động' (khuyên dùng)."
        safety_line = "Quy trình thử robot an toàn 3 bước: (1) Chạy khô +30 mm -> (2) Chạm nhẹ 1 chữ (ấn ≤ 3 mm) -> (3) Bài ghép."
    fw_max_n = int(cfg.get("firmware_max_segments", 30000))
    ev_split_n = bool(cfg.get("tach_file_theo_su_kien", False)) and pname == "v2_2"
    if ev_split_n:
        ev_cnts = ((f.get("timer4_v2_1") or {}).get("arduino") or {}).get("events_per_axis") or []
        ev_max_ax = max(ev_cnts) if ev_cnts else 0
        fw_req_line = (
            f"Chế độ tách file theo sự kiện (V/L/R eventstream=1): giới hạn min(1900 s, 1.900.000 sự kiện/trục) — "
            f"file có {segs_v} đoạn, max {ev_max_ax:,} sự kiện/trục (chạy được trên mọi firmware hỗ trợ eventstream=1)."
        )
    else:
        fw_req_line = (
            f"⚠ BẮT BUỘC firmware 55k (chay_quy_dao_chinh_xac_55k.ino, maxdoan=55000) — file có {segs_v} đoạn (> 30.000), firmware 30k cũ sẽ TỪ CHỐI!"
            if (segs_v is not None and int(segs_v) > 30000) else
            f"Firmware yêu cầu: {'55k (chay_quy_dao_chinh_xac_55k.ino) hoặc 30k cũ (đều nhận vì ≤ 30.000 đoạn)' if fw_max_n > 30000 else '30k (mặc định) hoặc 55k'}"
        )
    step_label = "0 (GIỮ NGUYÊN ĐIỂM EXCEL — bước hỗn hợp 3 mm + chèn cục bộ 1,5 mm)" if abs(float(step)) <= 1e-12 else f"{step:g} mm"
    lines = [
        f"File {k}/{n}: {name}  (nạp bằng {pname} Realtime và chạy LẦN LƯỢT đúng thứ tự 01 → {n:02d})"
        + (f"  [CHẠY KHÔ +30 mm · Tốc độ ×{sp_txt}]" if dry else f"  [Tốc độ đã kiểm ×{sp_txt}]"),
        fw_req_line,
        f"{pname} Realtime: 'Khoảng cách hai điểm d1' = {step_label} | Khóa góc thật video k = 1,0 | Chế độ thời gian: {tmode} | Giới hạn ấn: {cap:g} mm (PROVISIONAL)",
        speed_rule,
        f"Thời gian viết d1 dự kiến (ở ×{sp_txt}): {rt.get('t_viet_s')} s · số đoạn: {segs_v}/{max_segs} · Δt nút min/p50/max: {rt.get('d1_dt_min')}/{rt.get('d1_dt_p50')}/{rt.get('d1_dt_max')} s",
        f"Đã kiểm bằng {pname} ở hệ số {sp_txt}: IK 0/0, D1_KNOTS, kế hoạch ≤ {max_segs} đoạn, Timer4 (khoảng xung ≥ 20 µs), gói 16 bit (≤ 32000), mọi đoạn ≤ 4200 xung/s",
        safety_line,
    ]
    if mt.get("status") == "OK":
        lines.append(f"Nếu chọn 'Nhập T từng đoạn': T d = {mt['T_d_s']:g}  T d1 = {mt['T_d1_s']:g}  T d2 = {mt['T_d2_s']:g} (s) "
                     f"— T nhỏ hơn sẽ bị {pname} báo vượt V/A hoặc 16 bit")
    return lines


def _write_run_guide(
    out: Path,
    files: List[Dict[str, Any]],
    step: float,
    cfg: Optional[Dict[str, Any]] = None,
    handoffs: Optional[List[Dict[str, Any]]] = None,
) -> None:
    from ..kiem_quy_dao.v21_plan import resolve_planner_dir, planner_name
    cfg = cfg or {}
    pname = planner_name(resolve_planner_dir(cfg))
    dry = bool(cfg.get("dry_run", False))
    sp = float(cfg.get("v22_speed_scale", 1.0)) if pname == "v2_2" else 1.0
    sp_txt = f"{sp:g}".replace(".", ",")
    cap = effective_max_press(cfg)
    max_segs = int(cfg.get("max_segments_per_file", 29000))
    ver_tag = f"V32 — CHIA THỜI GIAN THEO TỪNG ĐIỂM (ĐÃ KIỂM Ở TỐC ĐỘ ×{sp_txt}) + GÓC THẬT 100%, k = 1,0" if pname == "v2_2" else "V31 — GÓC THẬT 100%, k = 1,0"
    has_mixed_d1 = any(abs(float(f.get("step_mm", step))) <= 1e-12 for f in files)
    step_head = (
        "0 (GIỮ NGUYÊN ĐIỂM EXCEL — bước hỗn hợp 3 mm + chèn cục bộ 1,5 mm tại chỗ cần an toàn Z)"
        if abs(float(step)) <= 1e-12 else (
            f"{step:g} mm (riêng file có ghi 'd1 = 0' thì đặt ô 'Khoảng cách hai điểm d1' = 0 để giữ nguyên điểm Excel hỗn hợp)"
            if has_mixed_d1 else f"{step:g} mm"
        )
    )
    fw_max_g = int(cfg.get("firmware_max_segments", 30000))
    ev_split_g = bool(cfg.get("tach_file_theo_su_kien", False)) and pname == "v2_2"
    any_over_30k = any(
        int(((f.get("timer4_v2_1") or {}).get("arduino") or {}).get("segments")
            or (f.get("realtime_v2_1") or {}).get("segments") or 0) > 30000
        for f in files
    )
    if ev_split_g:
        fw_banner = (
            "CHẾ ĐỘ TÁCH FILE THEO SỰ KIỆN (tach_file_theo_su_kien=True, V/L/R eventstream=1): "
            "giới hạn min(1900 s, 1.900.000 sự kiện/trục) — tương thích firmware hỗ trợ eventstream=1 (khuyên dùng v39t2)."
        )
    else:
        fw_banner = (
            "⚠ BẮT BUỘC FIRMWARE 55k (FIRMWARE_ARDUINO\\chay_quy_dao_chinh_xac_55k\\chay_quy_dao_chinh_xac_55k.ino, maxdoan=55000): "
            "bộ file có lượt > 30.000 đoạn; firmware 30k cũ sẽ TỪ CHỐI nạp!"
            if any_over_30k else
            f"FIRMWARE YÊU CẦU: tương thích cả firmware 30k cũ lẫn firmware 55k mới (mọi file ≤ 30.000 đoạn; giới hạn đã đặt = {fw_max_g})."
        )
    L = [
        f"HƯỚNG DẪN NẠP FILE VÀO {pname.upper()} REALTIME ({ver_tag})",
        "",
        fw_banner,
        f"PHẦN MỀM NẠP FILE: nạp bằng {pname} Realtime"
        + (" (ROBOT_V2_2\\MO_ROBOT_V2_2.cmd — bản chia thời gian theo từng điểm d1 + hỗ trợ d1=0 giữ nguyên điểm Excel + chạy chuỗi file)." if pname == "v2_2" else " (v2_1)."),
        f"Chế độ: {'CHẠY KHÔ (nhấc cao +' + str(cfg.get('dry_run_z_offset_mm', 30.0)) + ' mm trên mặt giấy)' if dry else 'VIẾT THẬT (giới hạn độ ấn ' + str(cap) + ' mm PROVISIONAL)'}",
        f"HỆ SỐ TỐC ĐỘ ĐÃ KIỂM: Tốc độ (×) = {sp_txt}" + (
            f"  |  KHOẢNG ĐƯỢC PHÉP CHẠY CHO BỘ FILE NÀY: từ {sp_txt} đến 1,0 (mỗi file đều ≤ {max_segs}/{fw_max_g} đoạn tại ×{sp_txt}; KHÔNG đặt thấp hơn {sp_txt} vì có thể vượt giới hạn {fw_max_g} đoạn của Arduino!)."
            if pname == "v2_2" else ""
        ),
        f"1. Mở {pname} Realtime và đặt 'Khoảng cách hai điểm d1' = {step_head}.",
        (f"2. Chọn 'T tự động' và đặt ô 'Tốc độ (×)' = {sp_txt} (chỉ được tăng trong khoảng [{sp_txt}; 1,0] nếu muốn chạy nhanh hơn; tuyệt đối KHÔNG giảm xuống dưới {sp_txt} trên bộ file này)."
         if pname == "v2_2" else "2. Chọn 'T tự động' (khuyên dùng)."),
        f"3. Nạp và chạy LẦN LƯỢT {len(files)} file sau (KHÔNG đảo thứ tự, KHÔNG xê dịch tờ giấy giữa các file"
        + ("; có thể dùng nút 'Nạp chuỗi file...' → 'Chạy chuỗi file' trong v2_2 để chạy nối tiếp không về nhà giữa file" if len(files) > 1 and pname == "v2_2" else "")
        + "):",
        "",
    ]
    for k, f in enumerate(files, 1):
        rt = f.get("realtime_v2_1") or {}
        mt = ((f.get("timer4_v2_1") or {}).get("manual_T") or {})
        segs = ((f.get("timer4_v2_1") or {}).get("arduino") or {}).get("segments") or rt.get("segments")
        st_f = float(f.get("step_mm", step))
        st_f_txt = "0 (giữ nguyên điểm Excel hỗn hợp 3/1,5 mm)" if abs(st_f) <= 1e-12 else f"{st_f:g} mm"
        fw_tag = "  [⚠ BẮT BUỘC firmware 55k]" if (segs is not None and int(segs) > 30000) else ""
        fb_txt = f"  [⚠ {f['z_fallback_from_3mm_reason']} — đặt d1 = {0 if abs(st_f) <= 1e-12 else f'{st_f:g}'} trong {pname}]" if f.get("z_fallback_from_3mm_reason") else ""
        dt_str = (
            f" · Δt={rt.get('d1_dt_min')}/{rt.get('d1_dt_p50')}/{rt.get('d1_dt_max')} s ({rt.get('limiting_joint')})"
            if rt.get("d1_dt_min") is not None else ""
        )
        L.append(
            f"  {k:02d}. {f['file']}  —  d1 = {st_f_txt}, {f['rows']} điểm d1, {segs}/{max_segs} đoạn (ở ×{sp_txt}), viết ≈ {rt.get('t_viet_s')} s{dt_str}{fw_tag}{fb_txt}"
            + (f"  (nếu nhập T tay: {mt['T_d_s']:g} / {mt['T_d1_s']:g} / {mt['T_d2_s']:g} s)" if mt.get("status") == "OK" else "")
        )
    if handoffs:
        L += ["", "ĐIỂM NỐI TRÊN KHÔNG GIỮA CÁC FILE (file sau bắt đầu ĐÚNG tư thế file trước kết thúc):"]
        for h in handoffs:
            L.append(
                f"  • {h['between'][0]} -> {h['between'][1]}: XYZ={h['pose_xyz_mm']} mm, RPY={h['pose_rpy_deg']}° "
                f"(cao trên mặt giấy {h['air_height_mm']} mm, sai lệch nối XYZ={h['xyz_diff_mm']} mm / RPY={h['rpy_diff_deg']}°)"
            )
    if pname == "v2_2" and sp > 0.5 + 1e-6:
        dry_step_line = (
            f"  Bước 1 — Chạy khô trên không (+30 mm) ở tốc độ 0,5: BẤM NÚT 'Xuất bộ chạy khô +30 mm ở tốc độ 0,5' trên tool để tạo bộ file RIÊNG '_CHAY_KHO_x0.5' "
            f"(tool tự chia số file phù hợp để mỗi file ≤ {max_segs} đoạn tại ×0,5). KHÔNG dùng bộ file ×{sp_txt} này để chạy ở tốc độ thấp hơn {sp_txt}."
        )
    elif pname == "v2_2":
        dry_step_line = (
            f"  Bước 1 — Chạy khô trên không (+30 mm): bộ file hiện tại ĐÃ được xuất và kiểm riêng cho tốc độ ×{sp_txt} (mọi file ≤ {max_segs} đoạn); "
            f"đặt 'Tốc độ (×)' = {sp_txt} trong v2_2 Realtime để chạy kiểm quỹ đạo & va chạm trên không."
        )
    else:
        dry_step_line = "  Bước 1 — Chạy khô 1 chữ: bật 'Chạy khô (+30 mm)' để xuất file _CHAY_KHO, chạy kiểm quỹ đạo & va chạm trên không."
    L += [
        "",
        "QUY TRÌNH THỬ ROBOT AN TOÀN 3 BƯỚC (bắt buộc trước khi bấm 'Bắt đầu'):",
        ("  LƯU Ý QUAN TRỌNG: v2_2 CHƯA chạy trên robot thật; lần đầu thử PHẢI chạy khô +30 mm bằng bộ file '_CHAY_KHO_x0.5' riêng (được chia & kiểm ở đúng tốc độ 0,5)."
         if pname == "v2_2" else "  Luôn chạy khô trước khi chạm giấy."),
        dry_step_line,
        "  Bước 2 — Chạm nhẹ 1 chữ: đo mốc chạm giấy thực tế (tools\\do_moc_giay.py), đặt giới hạn độ ấn 3 mm, chạy thử 1 chữ (xuất đúng hệ số tốc độ mong muốn).",
        "  Bước 3 — Bài ghép: khi nét chạm nhẹ đạt yêu cầu, đặt giới hạn độ ấn phù hợp (mặc định ≤ 8 mm) rồi chạy bài ghép đúng hệ số tốc độ đã kiểm.",
        "",
        f"Mọi file trên đã được kiểm bằng đúng mã {pname} ở hệ số tốc độ ×{sp_txt}: IK 0/0, D1_KNOTS, ≤ {max_segs} đoạn, Timer4, gói 16 bit, tốc độ mọi đoạn ≤ 4200 xung/s và ≤ 10 kHz, an toàn Z ≤ press_max + 1,6 mm.",
    ]
    (out / "HUONG_DAN_NAP_FILE.txt").write_text("\n".join(L), encoding="utf-8")


def forecast_compose(
    tool_root: Path | str,
    text: str,
    config: Optional[Dict[str, Any]] = None,
    layout: Optional[Dict[str, Any]] = None,
    run_dirs: Optional[Dict[str, Path]] = None,
) -> Dict[str, Any]:
    """V31 Việc 2: fast pre-export forecast (segments, number of files, d1 step, writing time,
    A4 overflow warning, and IK reachability check) using TRUE VIDEO ANGLE k = 1.0."""
    from .robot_d1_export import letter_body_box
    from .expressive_path import EXPRESSIVE_DEFAULTS, retime_scaled, _smooth_air_arch
    from ..kiem_quy_dao.v21_plan import estimate_step_feasibility, _load_v21_bundle, _cached_ik, to_d1_knots

    tool_root = Path(tool_root)
    cfg = dict(DEFAULTS)
    cfg.update(config or {})
    cfg.update(
        lock_true_video_angle=True,
        small_tilt_keep=1.0,
        medium_tilt_keep=1.0,
        small_tilt_vertical_bias=0.0,
        small_axis_smooth_mm=0.0,
    )
    lay = dict(LAYOUT_DEFAULTS)
    for k in ("sheet", "sheet_orientation", "margin_mm"):
        if k in cfg:
            lay[k] = cfg[k]
    if "compose_line_gap_mm" in cfg:
        lay["line_gap_mm"] = float(cfg["compose_line_gap_mm"])
    lay.update(layout or {})

    val = validate_text_characters(tool_root, text, data_root=cfg.get("letter_data_root"), run_dirs=run_dirs)
    if not val["ok"]:
        return dict(ok=False, error=f"Thiếu dữ liệu cho ký tự: {', '.join(val['missing'])}", missing=val["missing"])
    toks = val["tokens"]
    if not any(t not in (" ", "\n") for t in toks):
        return dict(ok=False, error="Chưa nhập chữ nào")

    Rr = paper_to_reading(cfg)
    data_root = cfg.get("letter_data_root")
    cfg_letter = dict(cfg)
    if not bool(cfg_letter.get("teardrop_for_robot", False)):
        cfg_letter["blob_teardrop_min_radius_mm"] = 0.0
        cfg_letter["blob_offset_detour"] = True
    lcfg_keys = sorted(set(EXPRESSIVE_DEFAULTS) | {"z_press_cap_mm", "max_press_mm", "min_press_mm", "lift_mm",
                                                   "paper_to_reading_deg", "interp_tol_mm", "video_contact_gap_mm",
                                                   "video_light_gap_press", "path_auto_select",
                                                   "denoise_aruco_tracking_glitches"})
    # V42.4: khóa cache chữ phải gồm công tắc/tham số V42 và mã phiên bản thuật toán (trước đây thiếu -> có thể dùng lại kết quả cũ)
    try:
        from .v42_noi_thang import V42_DEFAULTS as _V42D, V42_PHIEN_BAN as _V42V
        cfg_letter.setdefault("_v42_phien_ban", _V42V)
        from ..tach_net_muc.net_tay import ma_phien_ban as _net_tay_ma
        cfg_letter["_net_tay_ma"] = _net_tay_ma()
        lcfg_keys = sorted(set(lcfg_keys) | set(_V42D) | {"_v42_phien_ban", "_net_tay_ma", "net_tay_video"})
    except Exception:
        pass
    cfg_sig = hashlib.sha256(
        json.dumps({k: cfg_letter.get(k) for k in lcfg_keys}, sort_keys=True, default=str).encode()
    ).hexdigest()[:16]

    letters = []
    use_disk_cache_fc = bool(cfg.get("letter_disk_cache", True))
    hz_fc = float(cfg.get("sample_hz", 60.0))
    est_scale_fc = (float(lay["letter_height_mm"]) / 145.0) if float(lay["letter_height_mm"]) > 0 else 0.25
    for tok in toks:
        if tok in (" ", "\n"):
            letters.append(dict(token=tok))
            continue
        rr_tok = _resolve_token_runs(tool_root, tok, data_root=data_root, run_dirs=run_dirs)
        base_entry = _load_single_run_entry(tool_root, rr_tok["base_rd"], cfg_letter, cfg_sig, Rr, use_disk_cache_fc)
        if rr_tok["kind"] == "TONED":
            tone_entry = _load_single_run_entry(tool_root, rr_tok["tone_rd"], cfg_letter, cfg_sig, Rr, use_disk_cache_fc)
            comb = _attach_tone_to_letter(base_entry, tone_entry, rr_tok["dec"], cfg, lay, hz_fc, est_letter_scale=est_scale_fc)
            letters.append(dict(
                token=tok, base_token=rr_tok["base_tok"],
                t=comb["t"].copy(), P=comb["P"].copy(), A=comb["A"].copy(),
                body_h=comb["body_h"], body_w=comb["body_w"],
                box=comb["box"].copy(), ink_box=comb["ink_box"].copy(), body_box=comb["body_box"].copy(),
            ))
        else:
            letters.append(dict(
                token=tok, base_token=rr_tok["base_tok"],
                t=base_entry["t"].copy(), P=base_entry["P"].copy(), A=base_entry["A"].copy(),
                body_h=base_entry["body_h"], body_w=base_entry["body_w"],
                box=base_entry["box"].copy(), ink_box=base_entry["ink_box"].copy(), body_box=base_entry["body_box"].copy(),
            ))

    real = [L for L in letters if L["token"] not in (" ", "\n")]
    H_t = float(lay["letter_height_mm"])
    if H_t > 0:
        f_sc = H_t / max(float(np.median([L["body_h"] for L in real])), 1e-6)
        for L in real:
            L["scale"] = (H_t / max(L["body_h"], 1e-6)) if lay["scale_mode"] == "each" else f_sc
    else:
        for L in real:
            L["scale"] = 1.0

    sheet_wh = SHEETS_MM.get(str(lay["sheet"]).upper(), SHEETS_MM["A4"])
    if lay["sheet_orientation"] == "landscape":
        sheet_wh = (sheet_wh[1], sheet_wh[0])
    Wp, Hp = sheet_wh[0] - 2 * float(lay["margin_mm"]), sheet_wh[1] - 2 * float(lay["margin_mm"])
    max_line = float(lay["max_line_mm"]) if float(lay["max_line_mm"]) > 0 else Wp
    lim_line = max_line if lay["wrap"] else math.inf
    lay_eff = dict(lay, min_ink_gap_mm=float(cfg.get("min_ink_gap_mm", 3.0)), use_ink_box=True)

    shrink = 1.0
    placed, block = _layout(letters, lay_eff, shrink, lim_line)
    if H_t <= 0 and (block[2] - block[0] > Wp + 1e-6 or block[3] - block[1] > Hp + 1e-6):
        grid = np.linspace(0.02, 1.0, 99)
        best_sh = 0.02
        best_pl, best_blk = _layout(letters, lay_eff, best_sh, lim_line)
        hi_sh = 1.0
        for idx_g, cand_sh in enumerate(grid):
            pl_g, blk_g = _layout(letters, lay_eff, float(cand_sh), lim_line)
            if blk_g[2] - blk_g[0] <= Wp + 1e-6 and blk_g[3] - blk_g[1] <= Hp + 1e-6:
                best_sh = float(cand_sh)
                best_pl, best_blk = pl_g, blk_g
                hi_sh = float(grid[idx_g + 1]) if idx_g + 1 < len(grid) else 1.0
        lo_b, hi_b = best_sh, hi_sh
        placed, block = best_pl, best_blk
        for _ in range(16):
            mid = 0.5 * (lo_b + hi_b)
            pl_m, blk_m = _layout(letters, lay_eff, mid, lim_line)
            if blk_m[2] - blk_m[0] <= Wp + 1e-6 and blk_m[3] - blk_m[1] <= Hp + 1e-6:
                lo_b, placed, block = mid, pl_m, blk_m
            else:
                hi_b = mid
        shrink = lo_b

    bw, bh = float(block[2] - block[0]), float(block[3] - block[1])
    fits_print = bool(bw <= Wp + 1e-6 and bh <= Hp + 1e-6)
    fits_sheet = bool(bw <= sheet_wh[0] + 1e-6 and bh <= sheet_wh[1] + 1e-6)
    a4_warn = None
    if not fits_print:
        a4_warn = (
            f"CẢNH BÁO VƯỢT KHỔ {str(lay['sheet']).upper()}: khối chữ {bw:.1f}×{bh:.1f} mm "
            f"(vùng in {Wp:.0f}×{Hp:.0f} mm, tờ {sheet_wh[0]:.0f}×{sheet_wh[1]:.0f} mm)."
        )

    off_ = -np.array([(block[0] + block[2]) / 2.0, (block[1] + block[3]) / 2.0])
    for p_ in placed:
        p_["cx"] += off_[0]
        p_["cy"] += off_[1]
    body_h_est = round(float(np.median([p_["body_h"] * p_["final_scale"] for p_ in placed])), 2) if placed else 0.0
    min_nib_h = float(cfg.get("min_recommended_body_height_mm", LAYOUT_DEFAULTS["letter_height_mm"]))
    if H_t <= 0 and placed and body_h_est < min_nib_h - 1e-6 and a4_warn is None:
        a4_warn = (
            f"CẢNH BÁO CHỮ NHỎ: cỡ tự vừa {str(lay['sheet']).upper()} là {body_h_est:.1f} mm "
            f"(< ngưỡng khuyến nghị ngòi bút lông {min_nib_h:g} mm). "
            f"Giữ nguyên cỡ lớn nhất vừa vùng in (không co thêm)."
        )

    # Assemble fast trajectory with k=1.0 to estimate segments / files / d1 / IK reachability
    hz = float(cfg.get("sample_hz", 60.0))
    u_arch = bool(cfg.get("letter_smooth_arc", cfg.get("air_smooth_arc", True)))
    adapt_min_ = float(cfg.get("adaptive_lift_min_mm", 8.5))
    adapt_fac_ = float(cfg.get("adaptive_lift_press_factor", 1.5))
    Ps_, As_, Ts_ = [], [], []
    t_cur = 0.0
    prev_st = None
    for idx_p, p in enumerate(placed):
        sc_ = scale_trajectory(dict(P=p["P"], A=p["A"]), np.zeros(2), p["final_scale"], bool(lay["scale_z"]), cfg)
        P, A = sc_["P"], sc_["A"]
        tt_p = retime_scaled(p["t"], p["P"], p["final_scale"])
        P[:, 0] += p["cx"]
        P[:, 1] += p["cy"]
        if u_arch and len(placed) > 1:
            on_i = np.flatnonzero(P[:, 2] > 0.01)
            if len(on_i) >= 2:
                i0 = int(on_i[0]) if idx_p > 0 else 0
                i1 = int(on_i[-1]) + 1 if idx_p < len(placed) - 1 else len(P)
                P, A, tt_p = P[i0:i1], A[i0:i1], tt_p[i0:i1] - tt_p[i0]
        tan_s = (P[min(3, len(P) - 1)] - P[0]) if len(P) >= 2 else None
        tan_e = (P[-1] - P[max(0, len(P) - 4)]) if len(P) >= 2 else None
        if prev_st is not None:
            tp, ta, tt = _smooth_air_arch(
                prev_st[0], prev_st[1], P[0], A[0],
                max(adapt_min_, adapt_fac_ * max(float(prev_st[0][2]), float(P[0, 2]))),
                float(lay["travel_speed_mm_s"]), float(cfg.get("z_speed_mm_s", 20.0)),
                hz, tan0=prev_st[2], tan1=tan_s,
            ) if (u_arch and prev_st[0][2] > 0.0 and P[0, 2] > 0.0) else _travel(
                prev_st[0], prev_st[1], P[0], A[0], float(cfg["lift_mm"]),
                float(lay["travel_speed_mm_s"]), hz, smooth_arc=u_arch,
            )
            if len(tp):
                Ps_.append(tp); As_.append(ta); Ts_.append(t_cur + tt); t_cur += float(tt[-1]) + 1.0 / hz
        Ps_.append(P); As_.append(A); Ts_.append(t_cur + tt_p); t_cur = float(Ts_[-1][-1]) + 1.0 / hz
        prev_st = (P[-1], A[-1], tan_e)
    tr_f = dict(t=np.concatenate(Ts_), P=np.vstack(Ps_), A=np.vstack(As_))
    dat_f, _ = to_robot_rows(tr_f, cfg, np.zeros(2), frame="reading")

    from ..kiem_quy_dao.v21_plan import resolve_planner_dir, planner_name
    v21 = resolve_planner_dir(cfg)
    pname_f = planner_name(v21)
    sp_sc = float(cfg.get("v22_speed_scale", 1.0))
    unif_fl = bool(cfg.get("_force_uniform_timing", False))
    fw_lim_one = int(cfg.get("firmware_max_segments", 30000))
    paper_z_e = float(cfg.get("paper_z_robot_mm", 0.0)) + effective_z_offset_mm(cfg)
    max_segs = int(cfg.get("max_segments_per_file", 29000))
    fe2 = estimate_step_feasibility(dat_f, v21, 2.0, paper_z=paper_z_e, speed_scale=sp_sc, uniform=unif_fl)
    fe3 = estimate_step_feasibility(dat_f, v21, 3.0, paper_z=paper_z_e, speed_scale=sp_sc, uniform=unif_fl)

    ik_ok = True
    ik_errors = 0
    ik_jumps = 0
    ik_warn = None
    bundle = _load_v21_bundle(v21, need_lich_xung=False)
    if bundle is not None:
        kn3, _ = to_d1_knots(dat_f, v21, 3.0, paper_z=paper_z_e)
        _, err3, jmp3 = _cached_ik(bundle["tq"], kn3[:, :3], kn3[:, 3:6], bundle["tq"].Q_NHA, bundle["sig"])
        ik_errors, ik_jumps = int(len(err3)), int(len(jmp3))
        if ik_errors > 0:
            ik_ok = False
            ik_warn = f"NGHIÊM TRỌNG: vượt tầm với robot ({ik_errors} điểm IK lỗi ở d1=3 mm) — hãy giảm cỡ chữ hoặc rút ngắn văn bản."

    def _est_segs(fe):
        if not fe or fe.get("status") != "OK":
            return None, None
        s_t = float(fe.get("est_max_s", 0.0))
        return int(round(s_t / _SEG_S)), round(s_t, 1)

    seg2, t2 = _est_segs(fe2)
    seg3, t3 = _est_segs(fe3)
    pref_st = min(float(cfg.get("d1_step_mm", 3.0)), 3.0)
    if pref_st < 2.5 and seg2 is not None:
        n2 = 1 if seg2 <= max_segs else max(2, int(math.ceil(seg2 / (max_segs * 0.85))))
        est_d1, est_files, est_segs, est_t = 2.0, n2, seg2, t2
    elif seg3 is not None:
        n3 = 1 if seg3 <= max_segs else max(2, int(math.ceil(seg3 / (max_segs * 0.85))))
        est_d1, est_files, est_segs, est_t = 3.0, n3, seg3, t3
    elif seg2 is not None:
        n2 = 1 if seg2 <= max_segs else max(2, int(math.ceil(seg2 / (max_segs * 0.85))))
        est_d1, est_files, est_segs, est_t = 2.0, n2, seg2, t2
    else:
        est_d1, est_files, est_segs, est_t = pref_st, 0, None, None

    est_per_file = int(round(est_segs / max(est_files, 1))) if (est_segs and est_files) else None
    path_len_f = float(np.sum(np.linalg.norm(np.diff(dat_f[:, :3], axis=0), axis=1))) if len(dat_f) >= 2 else 0.0
    est_tip_speed = round(path_len_f / float(est_t), 2) if (est_t and float(est_t) > 0.0) else None
    lines_s = [
        f"Dự báo (góc thật k=1,0): thân chữ ≈ {body_h_est} mm · khối {bw:.1f}×{bh:.1f} mm",
        f"Bước d1 dự kiến: {est_d1:g} mm · số file: {est_files} · tổng đoạn ≈ {est_segs} (~{est_per_file}/file) · viết ≈ {est_t} s"
        + (f" · ngòi ≈ {est_tip_speed} mm/s" if est_tip_speed is not None else ""),
    ]
    if a4_warn:
        lines_s.append("⚠ " + a4_warn)
    if ik_warn:
        lines_s.append("⛔ " + ik_warn)
    return dict(
        ok=True,
        planner_name=pname_f,
        body_h_mm=body_h_est,
        final_scale=round(float(placed[0]["final_scale"]), 4) if placed else 0.0,
        text_box_mm=[round(bw, 1), round(bh, 1)],
        sheet_size_mm=list(sheet_wh),
        printable_mm=[round(Wp, 1), round(Hp, 1)],
        fits_printable=fits_print,
        fits_sheet=fits_sheet,
        a4_warning=a4_warn,
        est_d1_mm=est_d1,
        est_files=est_files,
        est_segments_total=est_segs,
        est_segments_per_file=est_per_file,
        est_write_time_s=est_t,
        est_tip_speed_mm_s=est_tip_speed,
        ik_ok=ik_ok,
        ik_errors=ik_errors,
        ik_jumps=ik_jumps,
        ik_warning=ik_warn,
        summary_text="\n".join(lines_s),
    )


def _check_layout_non_overlap(placed: Sequence[Dict[str, Any]], min_gap_mm: float = 3.0) -> Dict[str, Any]:
    """V26/V27 P5: check pairwise ink-box overlap and minimum horizontal gap between adjacent letters on the same line."""
    overlaps = 0
    min_hgap = math.inf
    boxes = []
    for p in placed:
        s = float(p["final_scale"])
        bx = p.get("ink_box", p["box"])
        boxes.append((
            float(p["cx"]) + float(bx[0]) * s,
            float(p["cy"]) + float(bx[1]) * s,
            float(p["cx"]) + float(bx[2]) * s,
            float(p["cy"]) + float(bx[3]) * s,
            p.get("token", "?"),
        ))
    for i in range(len(boxes)):
        x0a, y0a, x1a, y1a, _ = boxes[i]
        for j in range(i + 1, len(boxes)):
            x0b, y0b, x1b, y1b, _ = boxes[j]
            # Check vertical overlap (same line)
            if min(y1a, y1b) > max(y0a, y0b) + 1e-3:
                hgap = max(x0b - x1a, x0a - x1b)
                if hgap < min_hgap:
                    min_hgap = hgap
                if hgap < -1e-3:
                    overlaps += 1
    return dict(
        overlap_count=int(overlaps),
        min_horizontal_gap_mm=round(float(min_hgap), 2) if math.isfinite(min_hgap) else None,
        min_required_gap_mm=float(min_gap_mm),
        passes_non_overlap=bool(overlaps == 0),
    )


def _layout(letters: Sequence[Dict[str, Any]], lay: Dict[str, Any], shrink: float, max_line: float):
    """Left->right lines, each line centred, lines stacked down; returns placed letters and the block box.
    V27 L2: preserves centerline-box letter-size definition while enforcing pairwise ink-box clearance >= min_ink_gap_mm."""
    min_ink_gap = float(lay.get("min_ink_gap_mm", 3.0))
    gap = float(lay["gap_mm"]) * shrink
    space, lgap = (float(lay[k]) * shrink for k in ("space_mm", "line_gap_mm"))
    lgap = max(lgap, min_ink_gap)
    lines: List[List[Any]] = [[]]
    widths = [0.0]
    words: List[Any] = []
    cur: List[Any] = []
    for L in letters:
        if L["token"] in (" ", "\n"):
            if cur:
                words.append(cur)
                cur = []
            if L["token"] == "\n":
                words.append("NL")
        else:
            cur.append(L)
    if cur:
        words.append(cur)

    use_ink_box = bool(lay.get("use_ink_box", True))

    def _ibox(L):
        return L.get("ink_box", L["box"]) if use_ink_box else L["box"]

    def _pair_gap(prev_L, cur_L):
        if not use_ink_box or min_ink_gap <= 0:
            return gap
        sp = prev_L["scale"] * shrink
        sc = cur_L["scale"] * shrink
        ib_p, ib_c = _ibox(prev_L), _ibox(cur_L)
        ink_pad = float(ib_p[2] - prev_L["box"][2]) * sp + float(cur_L["box"][0] - ib_c[0]) * sc
        return max(gap, ink_pad + min_ink_gap)

    def _space_gap(prev_L, cur_L):
        if not use_ink_box or min_ink_gap <= 0:
            return space
        sp = prev_L["scale"] * shrink
        sc = cur_L["scale"] * shrink
        ib_p, ib_c = _ibox(prev_L), _ibox(cur_L)
        ink_pad = float(ib_p[2] - prev_L["box"][2]) * sp + float(cur_L["box"][0] - ib_c[0]) * sc
        return max(space, ink_pad + min_ink_gap * 2.0)

    def wlen(L):
        return float(L["box"][2] - L["box"][0]) * L["scale"] * shrink

    def _word_w(wd):
        if not wd:
            return 0.0
        tot = wlen(wd[0])
        for a_, b_ in zip(wd[:-1], wd[1:]):
            tot += _pair_gap(a_, b_) + wlen(b_)
        return tot

    for wd in words:
        if wd == "NL":
            lines.append([])
            widths.append(0.0)
            continue
        ww = _word_w(wd)
        prev_let = next((it[1] for it in reversed(lines[-1]) if it[0] == "letter"), None)
        sp_w = _space_gap(prev_let, wd[0]) if prev_let is not None else space
        if lines[-1] and widths[-1] + sp_w + ww > max_line:
            lines.append([])
            widths.append(0.0)
            prev_let = None
        if lines[-1]:
            lines[-1].append(("space", sp_w))
            widths[-1] += sp_w
        for L in wd:
            w = wlen(L)
            pre = _pair_gap(lines[-1][-1][1], L) if (lines[-1] and lines[-1][-1][0] == "letter") else 0.0
            if lines[-1] and widths[-1] + pre + w > max_line:
                lines.append([])
                widths.append(0.0)
                pre = 0.0
            lines[-1].append(("letter", L, L["scale"] * shrink, pre))
            widths[-1] += pre + w
    placed = []
    y = 0.0
    lo_all = np.array([math.inf, math.inf])
    hi_all = -lo_all
    for line_no, (line, width) in enumerate(zip(lines, widths)):
        items = [it for it in line]
        while items and items[-1][0] == "space":
            width -= items.pop()[1]
        if not any(it[0] == "letter" for it in items):
            y += lgap
            continue
        let = [it for it in items if it[0] == "letter"]

        def rel_cy(L, s):
            if lay["align"] == "baseline":
                top, bot = float(L["body_box"][1]), float(L["body_box"][3])
                btok = L.get("base_token", L["token"])
                base = top + DESCENDER_BOWL_FRAC * (bot - top) if btok in DESCENDER_LETTERS else bot
                return -base * s
            if lay["align"] == "bottom":
                return -float(L["body_box"][3]) * s
            if lay["align"] == "center":
                return -(float(L["box"][1]) + float(L["box"][3])) / 2.0 * s
            return 0.0
        line_top = min(rel_cy(it[1], it[2]) + float(_ibox(it[1])[1]) * it[2] for it in let)
        shift = y - line_top
        x = -width / 2.0
        line_lo, line_hi = math.inf, -math.inf
        for it in items:
            if it[0] == "space":
                x += it[1]
                continue
            _, L, s, pre = it
            x += pre
            cx = x - float(L["box"][0]) * s
            cy = shift + rel_cy(L, s)
            placed.append(dict(L, cx=cx, cy=cy, final_scale=s, line_idx=int(line_no)))
            x += float(L["box"][2] - L["box"][0]) * s
            ib = _ibox(L)
            lo = np.array([cx + float(ib[0]) * s, cy + float(ib[1]) * s])
            hi = np.array([cx + float(ib[2]) * s, cy + float(ib[3]) * s])
            lo_all, hi_all = np.minimum(lo_all, lo), np.maximum(hi_all, hi)
            line_lo, line_hi = min(line_lo, lo[1]), max(line_hi, hi[1])
        y = line_hi + lgap
    return placed, np.r_[lo_all, hi_all]


def _preview(P: np.ndarray, placed: Sequence[Dict[str, Any]], path: Path, px_per_mm: float = 3.0,
             sheet_wh=(210.0, 297.0), margin: float = 15.0) -> None:
    """Top view as read from the robot base: the sheet (outline + margins), the text path (dark = brush down,
    light = moves in the air) and an arrow for the writing direction."""
    import cv2
    W, H = sheet_wh
    k = px_per_mm
    img = np.full((int(H * k) + 1, int(W * k) + 1, 3), 255, np.uint8)
    to_px = lambda xy: np.round((np.asarray(xy) + [W / 2, H / 2]) * k).astype(np.int32)
    cv2.rectangle(img, (0, 0), (img.shape[1] - 1, img.shape[0] - 1), (60, 60, 60), 2)
    cv2.rectangle(img, tuple(to_px([-W / 2 + margin, -H / 2 + margin])), tuple(to_px([W / 2 - margin, H / 2 - margin])),
                  (200, 200, 200), 1)
    uv = to_px(P[:, :2])
    on = P[:, 2] > -1.0
    for i in range(1, len(uv)):
        if on[i] and on[i - 1]:
            cv2.line(img, tuple(uv[i - 1]), tuple(uv[i]), (20, 20, 20), 2, cv2.LINE_AA)
        else:
            cv2.line(img, tuple(uv[i - 1]), tuple(uv[i]), (200, 160, 60), 1, cv2.LINE_AA)
    a = to_px([-W / 2 + margin, H / 2 - margin / 2])
    cv2.arrowedLine(img, tuple(a), tuple(a + np.array([int(40 * k), 0])), (0, 0, 200), 2, tipLength=0.2)
    cv2.putText(img, "trai -> phai", tuple(a + np.array([int(44 * k), 6])), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 200), 1)
    cv2.drawMarker(img, tuple(to_px([0, 0])), (0, 0, 200), cv2.MARKER_CROSS, 14, 1)
    bc = to_px([0, H / 2])
    cv2.putText(img, "phia robot (goc robot)", (int(bc[0]) - 90, int(bc[1]) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (90, 90, 90), 1)
    from ..dung_chung.unicode_png import write_png
    write_png(path, img)


def render_simulation(tr: Dict[str, Any], path: Path, sheet_wh=(297.0, 210.0), margin: float = 15.0, px_per_mm: float = 3.0,
                      ik: str = "", text: str = "") -> Dict[str, Any]:
    """Simulated writing as seen from the robot base: the sheet, the predicted brush ink (width from the press through
    the calibrated model, darker where the brush moves slower), pen-up moves (light blue), stroke starts (green), and
    below it the press z, tilt and speed along the time."""
    import cv2
    from .expressive_path import width_from_press
    P, A, t = np.asarray(tr["P"], float), np.asarray(tr["A"], float), np.asarray(tr["t"], float)
    on = P[:, 2] > 0.01
    breaks=set(int(i) for i in tr.get("break_indices",[]))
    W, H = sheet_wh
    k = px_per_mm
    top = np.full((int(H * k) + 1, int(W * k) + 1, 3), 255, np.uint8)
    to_px = lambda xy: np.round((np.asarray(xy, float) + [W / 2, H / 2]) * k).astype(np.int32)
    cv2.rectangle(top, (0, 0), (top.shape[1] - 1, top.shape[0] - 1), (60, 60, 60), 2)
    cv2.rectangle(top, tuple(to_px([-W / 2 + margin, -H / 2 + margin])), tuple(to_px([W / 2 - margin, H / 2 - margin])),
                  (215, 215, 215), 1)
    hit = P[:, :2] - A[:, :2] * (P[:, 2] / np.maximum(A[:, 2], 0.2))[:, None]
    dt = np.diff(t)
    v = np.r_[0.0, np.linalg.norm(np.diff(hit, axis=0), axis=1) / np.maximum(dt, 1e-6)]
    v[1:][~(on[1:] & on[:-1])] = np.nan          # speed on the paper only (not the touch-down step)
    if breaks:v[list(breaks)]=np.nan
    uv_air = to_px(P[:, :2])
    for i in range(1, len(P)):
        if i not in breaks and not (on[i] and on[i - 1]):
            cv2.line(top, tuple(uv_air[i - 1]), tuple(uv_air[i]), (230, 190, 120), 1, cv2.LINE_AA)
    ink = np.full(top.shape[:2], 255, np.uint8)
    vv = v[on & np.r_[False, on[:-1]] & np.isfinite(v)]
    v_lo, v_hi = (np.percentile(vv, 5), np.percentile(vv, 95)) if len(vv) else (0, 1)
    w = width_from_press(P[:, 2])
    for i in np.flatnonzero(on):
        g = 18                                   # brush ink is solid black on the paper (as in the videos)
        prev = i - 1 if i and on[i - 1] and i not in breaks else i
        n = max(int(np.linalg.norm(hit[i] - hit[prev]) / 0.3), 1)
        for f in np.linspace(0, 1, n + 1)[1:] if prev != i else [1.0]:
            c = to_px(hit[prev] + (hit[i] - hit[prev]) * f)
            r = max(int(round((w[prev] + (w[i] - w[prev]) * f) / 2 * k)), 1)
            cv2.circle(ink, (int(c[0]), int(c[1])), r, g, -1)
    m = ink < 255
    top[m] = np.minimum(top[m], np.repeat(ink[m][:, None], 3, axis=1))
    # Actual continuous curve, original dense target and fixed-step nodes.
    if tr.get("curve_source", "").startswith(("FK_","FALLBACK_")):
        uv=to_px(hit)
        for i in range(1,len(P)):
            if i not in breaks and on[i] and on[i-1]:cv2.line(top,tuple(uv[i-1]),tuple(uv[i]),(220,100,20),1,cv2.LINE_AA)
        if "reference_P" in tr:
            rp,ra=tr["reference_P"],tr["reference_A"]
            rh=rp[:,:2]-ra[:,:2]*(rp[:,2]/np.maximum(ra[:,2],.2))[:,None]
            ru=to_px(rh);ro=rp[:,2]>.01
            for i in range(1,len(rp)):
                if ro[i] and ro[i-1] and (i//3)%2==0:cv2.line(top,tuple(ru[i-1]),tuple(ru[i]),(70,180,70),1,cv2.LINE_AA)
        if "knot_P" in tr:
            kp,ka=tr["knot_P"],tr["knot_A"]
            kh=kp[:,:2]-ka[:,:2]*(kp[:,2]/np.maximum(ka[:,2],.2))[:,None]
            for q_ in to_px(kh[kp[:,2]>.01]):cv2.circle(top,tuple(q_),2,(30,150,235),-1)
        if tr.get("deviation_mm") is not None:
            bad=on&(np.asarray(tr["deviation_mm"])>.3)
            for q_ in uv[bad]:cv2.circle(top,tuple(q_),2,(40,40,220),-1)
    starts_mask=on & ~np.r_[False,on[:-1]]
    for k_ in breaks:starts_mask[k_]=on[k_]
    starts = np.flatnonzero(starts_mask)
    for n_, i in enumerate(starts, 1):
        c = to_px(hit[i])
        cv2.circle(top, (int(c[0]), int(c[1])), 4, (40, 170, 40), -1)
    a = to_px([-W / 2 + margin, H / 2 - margin / 2])
    cv2.arrowedLine(top, tuple(a), tuple(a + np.array([int(40 * k), 0])), (0, 0, 200), 2, tipLength=0.2)
    cv2.putText(top, "trai -> phai", tuple(a + np.array([int(44 * k), 6])), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 200), 1)
    bc = to_px([0, H / 2])
    cv2.putText(top, "phia robot (goc robot)", (int(bc[0]) - 90, int(bc[1]) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (90, 90, 90), 1)
    # strips: press z (mm), tilt (deg), speed (mm/s) against time
    Wd = top.shape[1]
    tilt = np.degrees(np.arccos(np.clip(A[:, 2], -1, 1)))
    rows = [("nhan z (mm)", np.where(on, P[:, 2], np.nan), (30, 30, 30)),
            ("nghieng (do)", np.where(on, tilt, np.nan), (160, 60, 20)),
            ("toc do (mm/s)", np.where(on, v, np.nan), (20, 120, 200))]
    strips = []
    T = max(float(t[-1] - t[0]), 1e-6)
    for name, y, col in rows:
        y=np.asarray(y,float).copy()
        if breaks:y[list(breaks)]=np.nan
        img = np.full((90, Wd, 3), 255, np.uint8)
        cv2.rectangle(img, (60, 5), (Wd - 10, 80), (200, 200, 200), 1)
        fin = y[np.isfinite(y)]
        hi = float(np.percentile(fin, 99)) if len(fin) else 1.0
        hi = max(hi, 1e-3)
        xs = (60 + (t - t[0]) / T * (Wd - 70)).astype(int)
        ys = (80 - np.clip(np.nan_to_num(y, nan=0.0) / hi, 0, 1) * 72).astype(int)
        for i in range(1, len(t)):
            if np.isfinite(y[i]) and np.isfinite(y[i - 1]):
                cv2.line(img, (xs[i - 1], ys[i - 1]), (xs[i], ys[i]), col, 1, cv2.LINE_AA)
        cv2.putText(img, name, (64, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)
        cv2.putText(img, f"{hi:.1f}", (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (90, 90, 90), 1)
        cv2.putText(img, "0", (40, 82), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (90, 90, 90), 1)
        strips.append(img)
    foot = np.full((30, Wd, 3), 255, np.uint8)
    cv2.putText(foot, f"{tr.get('curve_source', 'EXCEL_REFERENCE')} | 0 - {T:.1f} s | IK v2_1: {ik}   |   muc den = vet long but du doan; cham xanh = dat but; xanh nhat = nhac but",
                (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (60, 60, 60), 1)
    from ..dung_chung.unicode_png import write_png
    write_png(path, np.vstack([top] + strips + [foot]))
    con = on
    return dict(curve_source=tr.get("curve_source", "EXCEL_REFERENCE_UNVERIFIED_D1"), duration_s=round(T, 1), pen_downs=int(len(starts)),
                press_mm_min_max=[round(float(P[con, 2].min()), 2), round(float(P[con, 2].max()), 2)] if con.any() else None,
                press_mm_p95=round(float(np.percentile(P[con, 2], 95)), 2) if con.any() else None,
                press_deep_frac=round(float(np.mean(P[con, 2] >= 25.0)), 3) if con.any() else None,
                tilt_deg_max=round(float(tilt[con].max()), 1) if con.any() else None,
                speed_mm_s_p50=round(float(np.median(vv)), 1) if len(vv) else None,
                ink_width_mm_min_max=[round(float(w[con].min()), 1), round(float(w[con].max()), 1)] if con.any() else None,
                text_box_mm=(np.ptp(hit[con], axis=0).round(1).tolist() if con.any() else None))
