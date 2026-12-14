"""Chẩn đoán & kiểm chứng C6: tách 2a/2c/không-chỉnh cho 34 ký tự, kiểm IoU và 12 bài chuẩn.

Chạy (đơn tiến trình, tránh chạm giới hạn paging file Windows):
    python TOOL_TICH_HOP/scripts/kiem_34_c6.py --mode diag_v424
    python TOOL_TICH_HOP/scripts/kiem_34_c6.py --mode verify_v425
    python TOOL_TICH_HOP/scripts/kiem_34_c6.py --mode bai12_v425
"""
from __future__ import annotations

import argparse
import csv
import gc
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from scipy.spatial import cKDTree

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
sys.dont_write_bytecode = True

SCRIPT_PATH = Path(__file__).resolve()
TOOL_ROOT = SCRIPT_PATH.parents[1]
REPO_ROOT = TOOL_ROOT.parent
V424_ROOT = REPO_ROOT / "xu_ly_anh" / "GOI_THU_PHAP_V42_4_20261213" / "HE_THONG" / "CHUONG_TRINH"
V425_ROOT = TOOL_ROOT / "xu_ly_anh_v425"
ROBOT_V22_DIR = REPO_ROOT / "xu_ly_anh" / "GOI_THU_PHAP_V42_4_20261213" / "HE_THONG" / "ROBOT_V2_2"
TOOL_CACHE_DIR = TOOL_ROOT / ".cache_chu"
K34_CSV = TOOL_ROOT / "ket_qua" / "K34_goc_V424.csv"

if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

BAI_CHUAN_12: List[Tuple[str, str, float]] = [
    ("B1", "ABCDE GYIKL MNOPR", 40.0),
    ("B2", "ĐÔ VUI AN CƠM XIN", 32.0),
    ("B3", "C UB Ă XODT ĐNÔĐƯ", 40.0),
    ("B4", "MAÔS KVĂĐ P TD Ư", 60.0),
    ("B5", "ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ", 0.0),
    ("B6", "ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ", 25.0),
    ("B7", "ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ", 40.0),
    ("B8", "QUÊ HƯƠNG", 40.0),
    ("B9", "HỌC HỎI", 40.0),
    ("B10", "TIẾNG VIỆT", 35.0),
    ("B11", "ĐẸP NGÃ VÀ", 40.0),
    ("B12", "HOA QUẢ", 40.0),
]


def _load_core_from(root: Path):
    root_str = str(root)
    for k in [name for name in list(sys.modules) if name == "core" or name.startswith("core.")]:
        sys.modules.pop(k, None)
    for p_str in [str(V424_ROOT), str(V425_ROOT)]:
        while p_str in sys.path:
            sys.path.remove(p_str)
    sys.path.insert(0, root_str)

    import core.accuracy_audit as aa  # type: ignore
    import core.d1_preview as d1p  # type: ignore
    import core.expressive_path as ep  # type: ignore
    import core.feasibility as fea_mod  # type: ignore
    import core.nib_view as nv  # type: ignore
    import core.robot_compose as rc  # type: ignore
    import core.robot_d1_export as rde  # type: ignore
    import core.v21_plan as vp  # type: ignore

    d1p.composed_preview = lambda *a, **kw: (None, None, {})
    rc.render_simulation = lambda *a, **kw: {}
    nv.render_nib = lambda *a, **kw: {}

    def _tool_cache_paths(tool_root: Path, rd: Path, cfg_sig: str) -> Tuple[Path, Path]:
        key = hashlib.sha256(
            f"{rc._DISK_CACHE_VERSION}|{rc._run_files_sig(rd)}|{cfg_sig}".encode("utf-8")
        ).hexdigest()[:24]
        return TOOL_CACHE_DIR / f"letter_{key}.npz", TOOL_CACHE_DIR / f"letter_{key}.json"

    rc._disk_cache_paths = _tool_cache_paths
    return dict(rc=rc, rde=rde, aa=aa, vp=vp, d1p=d1p, ep=ep, fea=fea_mod)


def _load_cfg(mods: Dict[str, Any], root: Path, use_tool_config: bool = True) -> Dict[str, Any]:
    rde = mods["rde"]
    cfg = dict(rde.DEFAULTS)
    if use_tool_config:
        raw_cfg = json.loads((root / "configs" / "tool_config.json").read_text("utf-8"))["robot_d1_export"]
        cfg.update(raw_cfg)
    cfg.update(
        v21_dir=str(ROBOT_V22_DIR),
        planner_dir=str(ROBOT_V22_DIR),
        letter_data_root=str(V424_ROOT),
        letter_disk_cache=True,
    )
    return cfg


def _extract_iou(rob: Dict[str, Any]) -> Optional[float]:
    fea = rob.get("feasibility") or {}
    b345 = fea.get("accuracy_b345") or {}
    if b345.get("b5_iou_mean") is not None:
        return round(float(b345["b5_iou_mean"]), 4)
    ps_list = rob.get("path_select") or []
    vals = []
    for ps in ps_list:
        sc = ps.get("scores") or {}
        ch_key = ps.get("chosen")
        if ch_key and ch_key in sc and sc[ch_key].get("iou") is not None:
            vals.append(float(sc[ch_key]["iou"]))
    if vals:
        return round(float(min(vals)), 4)
    return None


def _measure_iou_and_chords(
    mods: Dict[str, Any],
    man: Dict[str, Any],
    ex: np.ndarray,
    cfg: Dict[str, Any],
) -> Dict[str, Any]:
    rde, d1p, ep = mods["rde"], mods["d1p"], mods["ep"]
    rob = man["robot"]
    fea = rob["feasibility"]
    cfg_used = dict(man.get("config") or cfg)
    t_rp = rob["T_robot_paper"]

    curve, _ = d1p.preview(ex, cfg_used, None, n_per_knot=20)
    tr = d1p.reading_trajectory(curve, t_rp, float(cfg_used.get("z_offset_mm", 0.0)))

    L = man["letters"][0]
    D = rde._load_run(Path(L["run_dir"]))
    Rr = rde.paper_to_reading(cfg_used)
    bb = rde.letter_body_box(D)
    corners = np.array(
        [
            [bb["body_lo"][0], bb["body_lo"][1], 0.0],
            [bb["body_hi"][0], bb["body_lo"][1], 0.0],
            [bb["body_lo"][0], bb["body_hi"][1], 0.0],
            [bb["body_hi"][0], bb["body_hi"][1], 0.0],
        ]
    )
    body = (corners @ Rr.T)[:, :2]
    c_body = 0.5 * (body.min(axis=0) + body.max(axis=0))
    sc_f = max(float(L["final_scale"]), 1e-6)
    cx, cy = float(L["cx"]), float(L["cy"])
    P_fk = np.asarray(tr["P"], dtype=np.float64)
    A_fk = np.asarray(tr["A"], dtype=np.float64)
    P_orig_r = np.column_stack(
        [
            (P_fk[:, 0] - cx) / sc_f + c_body[0],
            (P_fk[:, 1] - cy) / sc_f + c_body[1],
            P_fk[:, 2] / sc_f,
        ]
    )
    sc_robot = ep.score_ink(
        ep.simulate_ink({"P": P_orig_r @ Rr, "A": A_fk @ Rr}, D["ink_mask"].shape),
        D["ink_mask"],
    )

    z_surf = rde.paper_plane_z_at(ex[:, 0], ex[:, 1], cfg_used) + rde.effective_z_offset_mm(cfg_used)
    on_e = ex[:, 2] < (z_surf - 0.05)
    both_on = on_e[:-1] & on_e[1:]
    chords = np.linalg.norm(np.diff(ex[:, :3], axis=0), axis=1)[both_on]
    b_min = round(float(np.min(chords)), 3) if len(chords) else 0.0
    b_p50 = round(float(np.percentile(chords, 50)), 3) if len(chords) else 0.0
    b_max = round(float(np.max(chords)), 3) if len(chords) else 0.0

    zc = fea.get("local_z_cap") or {}
    mixed = zc.get("mixed_d1") or {}
    return {
        "iou_b5": _extract_iou(rob),
        "iou_fk": round(float(sc_robot["iou"]), 4),
        "mixed_d1_used": bool(mixed) or abs(float(rob.get("d1_step_mm", 0.0))) <= 1e-9,
        "inserted_knots": int(mixed.get("inserted_knots", 0) or 0),
        "buoc_thuc_min_mm": b_min,
        "buoc_thuc_p50_mm": b_p50,
        "buoc_thuc_max_mm": b_max,
    }


def _analyze_knots_with_split_masks(
    aa: Any,
    exported_rows: np.ndarray,
    processed_true_dense: np.ndarray,
    cfg: Dict[str, Any],
    unshaved_dense: np.ndarray,
    mask_2a_dense: np.ndarray,
    mask_2c_dense: np.ndarray,
    extra_2c_rows: Optional[np.ndarray],
) -> Dict[str, Any]:
    """Đo B3x từng nút on-paper và tách riêng nguyên nhân 2a vs 2c vs không chỉnh, kèm vị trí."""
    ex = np.asarray(exported_rows, float)
    ref = np.asarray(processed_true_dense, float)
    z_off = float(cfg.get("z_offset_mm", 0.0)) + (
        float(cfg.get("dry_run_z_offset_mm", 30.0)) if bool(cfg.get("dry_run", False)) else 0.0
    )
    z_surf_e = aa.paper_plane_z_at(ex[:, 0], ex[:, 1], cfg) + z_off
    z_surf_r = aa.paper_plane_z_at(ref[:, 0], ref[:, 1], cfg) + z_off
    on_e = ex[:, 2] < (z_surf_e - 0.05)
    on_r = ref[:, 2] < (z_surf_r - 0.05)

    def _hit_feat(arr_r: np.ndarray) -> np.ndarray:
        ax_ = aa._axes_from_rpy(arr_r[:, 3:6])
        zs_ = aa.paper_plane_z_at(arr_r[:, 0], arr_r[:, 1], cfg) + z_off
        pr_ = np.maximum(zs_ - arr_r[:, 2], 0.0)
        hx_ = arr_r[:, :2] - ax_[:, :2] * (pr_ / np.maximum(-ax_[:, 2], 0.2))[:, None]
        return np.column_stack([hx_, pr_])

    n_ref = len(ref)
    tr_ref = cKDTree(_hit_feat(ref))

    def _map_mask_to_ref(src_mask: np.ndarray, extra_rows: Optional[np.ndarray] = None) -> np.ndarray:
        out = np.zeros(n_ref, dtype=bool)
        if src_mask is not None and len(src_mask) == len(unshaved_dense) and np.any(src_mask):
            d_s, i_s = tr_ref.query(_hit_feat(unshaved_dense[src_mask]), k=1)
            hits = i_s[d_s <= 1.2]
            if len(hits):
                out[hits] = True
                out[np.clip(hits - 1, 0, n_ref - 1)] = True
                out[np.clip(hits + 1, 0, n_ref - 1)] = True
        if extra_rows is not None and len(extra_rows):
            d_e, i_e = tr_ref.query(_hit_feat(np.asarray(extra_rows, float)), k=1)
            hits_e = i_e[d_e <= 1.2]
            if len(hits_e):
                out[hits_e] = True
                out[np.clip(hits_e - 1, 0, n_ref - 1)] = True
                out[np.clip(hits_e + 1, 0, n_ref - 1)] = True
        return out

    m2a_ref = _map_mask_to_ref(mask_2a_dense)
    m2c_ref = _map_mask_to_ref(mask_2c_dense, extra_2c_rows)

    ax_e = aa._axes_from_rpy(ex[:, 3:6])
    ax_r = aa._axes_from_rpy(ref[:, 3:6])
    pr_e = np.maximum(z_surf_e - ex[:, 2], 0.0)
    pr_r = np.maximum(z_surf_r - ref[:, 2], 0.0)
    hit_e = ex[:, :2] - ax_e[:, :2] * (pr_e / np.maximum(-ax_e[:, 2], 0.2))[:, None]
    hit_r = ref[:, :2] - ax_r[:, :2] * (pr_r / np.maximum(-ax_r[:, 2], 0.2))[:, None]

    idx_e = np.flatnonzero(on_e)
    dist_end_e = np.zeros(len(idx_e), float)
    s_all_e = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(hit_e, axis=0), axis=1))]
    pos_map = {int(row_i): k for k, row_i in enumerate(idx_e)}
    i = 0
    while i < len(ex):
        if not on_e[i]:
            i += 1
            continue
        j = i
        while j < len(ex) and on_e[j]:
            j += 1
        s0, s1 = s_all_e[i], s_all_e[j - 1]
        for row_i in range(i, j):
            dist_end_e[pos_map[row_i]] = min(float(s_all_e[row_i] - s0), float(s1 - s_all_e[row_i]))
        i = j

    ds_r = np.linalg.norm(np.diff(hit_r, axis=0), axis=1)
    s_r = np.r_[0.0, np.cumsum(np.where(on_r[:-1] & on_r[1:], ds_r, 0.0))]
    hit3_e = np.column_stack([hit_e, pr_e])
    hit3_r = np.column_stack([hit_r, pr_r])

    ha, hb, aa_, ab_, smid, seg_2a, seg_2c = [], [], [], [], [], [], []
    i = 0
    while i < n_ref:
        if not on_r[i]:
            i += 1
            continue
        j = i
        while j < n_ref and on_r[j]:
            j += 1
        i0, i1 = max(0, i - 1), min(n_ref, j + 1)
        if i1 - i0 >= 2:
            ha.append(hit3_r[i0:i1 - 1])
            hb.append(hit3_r[i0 + 1:i1])
            aa_.append(ax_r[i0:i1 - 1])
            ab_.append(ax_r[i0 + 1:i1])
            smid.append(0.5 * (s_r[i0:i1 - 1] + s_r[i0 + 1:i1]))
            seg_2a.append(m2a_ref[i0:i1 - 1] | m2a_ref[i0 + 1:i1])
            seg_2c.append(m2c_ref[i0:i1 - 1] | m2c_ref[i0 + 1:i1])
        i = j

    HA, HB = np.vstack(ha), np.vstack(hb)
    AA, AB = np.vstack(aa_), np.vstack(ab_)
    S_SEG = np.concatenate(smid)
    S2A = np.concatenate(seg_2a)
    S2C = np.concatenate(seg_2c)
    V3 = HB - HA
    VV3 = np.maximum(np.einsum("ij,ij->i", V3, V3), 1e-30)
    tree = cKDTree(0.5 * (HA + HB))

    pts_e = hit3_e[idx_e]
    a_eval = ax_e[idx_e]
    n_seg = len(HA)
    a_ref_m = np.empty_like(a_eval)
    k_2a = np.zeros(len(pts_e), dtype=bool)
    k_2c = np.zeros(len(pts_e), dtype=bool)
    cur = 0
    for k_i in range(len(pts_e)):
        pt = pts_e[k_i]
        w0 = max(0, cur - 3)
        w1 = min(n_seg, max(int(np.searchsorted(S_SEG, float(S_SEG[cur]) + 28.0, side="right")), min(n_seg, cur + 48)))
        d_vec = pt[None, :] - HA[w0:w1]
        u_loc = np.clip(np.einsum("ki,ki->k", d_vec, V3[w0:w1]) / VV3[w0:w1], 0.0, 1.0)
        dist_loc = np.linalg.norm(pt[None, :] - (HA[w0:w1] + u_loc[:, None] * V3[w0:w1]), axis=1)
        b_loc = int(np.argmin(dist_loc))
        if float(dist_loc[b_loc]) <= 4.0:
            s_id = w0 + b_loc
            s_u = float(u_loc[b_loc])
            cur = max(cur, s_id)
        else:
            _, ids_g = tree.query(pt, k=min(24, n_seg))
            ids_g = np.atleast_1d(np.asarray(ids_g, int))
            u_g = np.clip(np.einsum("ki,ki->k", pt[None, :] - HA[ids_g], V3[ids_g]) / VV3[ids_g], 0.0, 1.0)
            dist_g = np.linalg.norm(pt[None, :] - (HA[ids_g] + u_g[:, None] * V3[ids_g]), axis=1)
            bg = int(np.argmin(dist_g + np.where(ids_g >= cur, 0.0, 1.5)))
            s_id = int(ids_g[bg])
            s_u = float(u_g[bg])
            cur = s_id
        a_ref_m[k_i] = AA[s_id] + s_u * (AB[s_id] - AA[s_id])
        k_2a[k_i] = bool(S2A[s_id])
        k_2c[k_i] = bool(S2C[s_id])

    errs = aa._angle_deg(a_eval, a_ref_m)
    err_mask = errs > 0.10
    only_2a = k_2a & (~k_2c)
    has_2c = k_2c
    unt = (~k_2a) & (~k_2c)

    def _loc_str(mask_loc: np.ndarray) -> str:
        ids = np.flatnonzero(mask_loc & err_mask)
        if not len(ids):
            return ""
        parts = []
        for idx_k in ids[:8]:
            row_i = int(idx_e[idx_k])
            parts.append(f"d={dist_end_e[idx_k]:.1f}mm/Z={ex[row_i,2]:.2f}/{errs[idx_k]:.2f}deg")
        if len(ids) > 8:
            parts.append(f"+{len(ids)-8}")
        return "; ".join(parts)

    return dict(
        n_on=int(len(errs)),
        b3x_p95=round(float(np.percentile(errs, 95)), 3),
        b3x_max=round(float(errs.max()), 3),
        n_err_gt_01=int(err_mask.sum()),
        n_2a_adj=int(only_2a.sum()),
        n_2a_err=int((only_2a & err_mask).sum()),
        max_2a_deg=round(float(errs[only_2a].max()), 3) if only_2a.any() else 0.0,
        loc_2a=_loc_str(only_2a),
        n_2c_adj=int(has_2c.sum()),
        n_2c_err=int((has_2c & err_mask).sum()),
        max_2c_deg=round(float(errs[has_2c].max()), 3) if has_2c.any() else 0.0,
        loc_2c=_loc_str(has_2c),
        n_unt_err=int((unt & err_mask).sum()),
        max_unt_deg=round(float(errs[unt].max()), 3) if unt.any() else 0.0,
        loc_unt=_loc_str(unt),
    )


def run_diag_v424() -> int:
    mods = _load_core_from(V424_ROOT)
    rc, rde, aa, vp = mods["rc"], mods["rde"], mods["aa"], mods["vp"]
    cfg_tc = _load_cfg(mods, V424_ROOT, use_tool_config=True)
    rows_csv = list(csv.DictReader(K34_CSV.open("r", encoding="utf-8")))

    out_path = TOOL_ROOT / "ket_qua" / "C6_tach_2a_2c_V424.csv"
    fields = [
        "ky_tu", "csv_B3x_max_deg", "d1_step_mm", "so_nut_d1",
        "b3x_p95_deg", "b3x_max_deg", "n_lech_gt01",
        "n_2a_adj", "n_2a_lech", "max_2a_deg", "vi_tri_2a",
        "n_2c_adj", "n_2c_lech", "max_2c_deg", "vi_tri_2c",
        "n_khong_chinh_lech", "max_khong_chinh_deg", "vi_tri_khong_chinh",
        "b1_z_raw3mm", "b1_z_sau_2c", "iou_v424",
    ]
    out_rows = []
    t0 = time.perf_counter()
    orig_2c = aa.enforce_local_z_safety
    orig_eval = aa.evaluate_b3x_vs_processed_angle
    orig_write = rc.write_v21_excel
    cap: Dict[str, Any] = {}

    def _hook_write(path, data, notes=None, feasibility_rows=None):
        cap["exported"] = np.asarray(data, float).copy()
        return Path(path)

    def _hook_2c(dense_rows, cfg, step_mm=2.0, **kw):
        arr, rep = orig_2c(dense_rows, cfg, step_mm=step_mm, **kw)
        cap["2c_dense"] = np.asarray(dense_rows, float).copy()
        cap["2c_mask"] = np.asarray(rep.get("adjusted_mask", np.zeros(len(arr), dtype=bool)), dtype=bool).copy()
        return arr, rep

    def _hook_b3x(exported_rows, processed_true_dense, cfg_b, adjusted_mask_ref=None):
        cap["processed_true_dense"] = np.asarray(processed_true_dense, float).copy()
        cap["adj_comb_ref"] = np.asarray(adjusted_mask_ref, bool).copy() if adjusted_mask_ref is not None else None
        return orig_eval(exported_rows, processed_true_dense, cfg_b, adjusted_mask_ref=adjusted_mask_ref)

    for idx_r, r in enumerate(rows_csv, 1):
        ch = r["ky_tu"]
        vp._PLAN_CACHE.clear()
        vp._IK_CACHE.clear()
        cap.clear()

        def _raw_probe(dense_rows, cfg, step_mm=2.0, **kw):
            arr = np.asarray(dense_rows, float)
            pz = float(cfg.get("paper_z_robot_mm", 0.0)) + rde.effective_z_offset_mm(cfg)
            sp = rc._pad_safe_air_endpoints(arr, pz, safe_z_above=45.0, dry_run=bool(cfg.get("dry_run", False)))
            kn, _ = vp.to_d1_knots(sp, vp.resolve_planner_dir(cfg), float(step_mm), paper_z=pz)
            b1 = aa.evaluate_b1_spline_accuracy(kn, sp, dict(cfg, d1_step_mm=float(step_mm)), step_mm=float(step_mm), n_per_knot=20)
            zm = float((b1.get("z_mm") or {}).get("max", 0.0)) if b1.get("status") == "OK" else 0.0
            if abs(float(step_mm) - 3.0) < 0.1 and "raw_z3" not in cap:
                cap["raw_z3"] = round(zm, 3)
            return arr.copy(), dict(applied=False, n_capped_segments=0, capped_length_mm=0.0, total_on_paper_mm=0.0,
                                    capped_frac=0.0, min_rate_cap_deg_per_mm=None, b1_z_max_mm=round(zm, 3),
                                    passes_z_1p6=bool(zm <= 1.60 + 1e-6), adjusted_mask=np.zeros(len(arr), dtype=bool))

        rc.write_v21_excel = _hook_write
        aa.enforce_local_z_safety = _raw_probe
        with tempfile.TemporaryDirectory() as td:
            rc.compose_text(V424_ROOT, ch, config=dict(cfg_tc, stabilize_touchdown_lift_angles=False),
                            layout={"letter_height_mm": 40.0, "sheet": "A4", "sheet_orientation": "landscape"},
                            check_ik=True, out_dir=Path(td))
        raw_z3 = cap.get("raw_z3", -1.0)

        cap.clear()
        aa.enforce_local_z_safety = _hook_2c
        aa.evaluate_b3x_vs_processed_angle = _hook_b3x
        try:
            with tempfile.TemporaryDirectory() as td:
                man = rc.compose_text(V424_ROOT, ch, config=cfg_tc,
                                      layout={"letter_height_mm": 40.0, "sheet": "A4", "sheet_orientation": "landscape"},
                                      check_ik=True, out_dir=Path(td))
        finally:
            aa.enforce_local_z_safety = orig_2c
            aa.evaluate_b3x_vs_processed_angle = orig_eval
            rc.write_v21_excel = orig_write

        rob = man["robot"]
        fea = rob["feasibility"]
        b1z = float((fea["accuracy_b1"].get("z_mm") or {}).get("max", -1.0))
        iou_val = _extract_iou(rob)

        ex_rows = cap["exported"]
        ref_dense = cap["processed_true_dense"]
        c2_dense = cap.get("2c_dense")
        c2_mask = cap.get("2c_mask")
        z_off_b = rde.effective_z_offset_mm(cfg_tc)

        def _hf(arr_r):
            ax_ = aa._axes_from_rpy(arr_r[:, 3:6])
            zs_ = aa.paper_plane_z_at(arr_r[:, 0], arr_r[:, 1], cfg_tc) + z_off_b
            pr_ = np.maximum(zs_ - arr_r[:, 2], 0.0)
            hx_ = arr_r[:, :2] - ax_[:, :2] * (pr_ / np.maximum(-ax_[:, 2], 0.2))[:, None]
            return np.column_stack([hx_, pr_])

        tr_r = cKDTree(_hf(ref_dense))
        m2c_ref = np.zeros(len(ref_dense), dtype=bool)
        if c2_dense is not None and c2_mask is not None and c2_mask.any():
            ds, idx_s = tr_r.query(_hf(c2_dense[c2_mask]), k=1)
            hits = idx_s[ds <= 1.2]
            if len(hits):
                m2c_ref[hits] = True
                m2c_ref[np.clip(hits - 1, 0, len(ref_dense) - 1)] = True
                m2c_ref[np.clip(hits + 1, 0, len(ref_dense) - 1)] = True
        adj_comb = cap.get("adj_comb_ref")
        if adj_comb is None:
            adj_comb = np.zeros(len(ref_dense), dtype=bool)
        m2a_ref_approx = adj_comb & (~m2c_ref)

        st = _analyze_knots_with_split_masks(
            aa, ex_rows, ref_dense, cfg_tc,
            unshaved_dense=ref_dense,
            mask_2a_dense=m2a_ref_approx,
            mask_2c_dense=m2c_ref,
            extra_2c_rows=None,
        )
        rec = dict(
            ky_tu=ch,
            csv_B3x_max_deg=float(r["B3x_max_deg"]),
            d1_step_mm=rob.get("d1_step_mm"),
            so_nut_d1=st["n_on"],
            b3x_p95_deg=st["b3x_p95"],
            b3x_max_deg=st["b3x_max"],
            n_lech_gt01=st["n_err_gt_01"],
            n_2a_adj=st["n_2a_adj"],
            n_2a_lech=st["n_2a_err"],
            max_2a_deg=st["max_2a_deg"],
            vi_tri_2a=st["loc_2a"],
            n_2c_adj=st["n_2c_adj"],
            n_2c_lech=st["n_2c_err"],
            max_2c_deg=st["max_2c_deg"],
            vi_tri_2c=st["loc_2c"],
            n_khong_chinh_lech=st["n_unt_err"],
            max_khong_chinh_deg=st["max_unt_deg"],
            vi_tri_khong_chinh=st["loc_unt"],
            b1_z_raw3mm=raw_z3,
            b1_z_sau_2c=round(b1z, 3),
            iou_v424=iou_val,
        )
        out_rows.append(rec)
        print(
            f"[{idx_r:02d}/34] {ch:2s} | csv={rec['csv_B3x_max_deg']:6.2f} v424={rec['b3x_max_deg']:6.2f} | "
            f"2a={rec['n_2a_lech']:2d}({rec['max_2a_deg']:5.2f}°) 2c={rec['n_2c_lech']:2d}({rec['max_2c_deg']:5.2f}°) "
            f"unt={rec['n_khong_chinh_lech']:2d}({rec['max_khong_chinh_deg']:5.2f}°) | "
            f"Zraw3={raw_z3:5.3f} Zsau={rec['b1_z_sau_2c']:5.3f} | d1={rec['d1_step_mm']}",
            flush=True,
        )
        gc.collect()

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(out_rows)
    print(f"Saved {out_path} in {time.perf_counter()-t0:.1f}s")
    return 0


def run_verify_v425() -> int:
    from tich_hop import ghep_chu as gc_mod
    from tich_hop.ghep_chu import tao_quy_dao

    rows_csv = list(csv.DictReader(K34_CSV.open("r", encoding="utf-8")))
    diag_csv_path = TOOL_ROOT / "ket_qua" / "C6_tach_2a_2c_V424.csv"
    diag_map: Dict[str, Dict[str, Any]] = {}
    if diag_csv_path.is_file():
        for r in csv.DictReader(diag_csv_path.open("r", encoding="utf-8-sig")):
            diag_map[r["ky_tu"]] = r

    t0 = time.perf_counter()
    # 1) Pha V42.4: đo IoU thật (b5_iou_mean + robot_FK trên D["ink_mask"]) cho đủ 34 ký tự
    print("[1/2] Đo IoU V42.4 cho 34 ký tự...", flush=True)
    mods4 = _load_core_from(V424_ROOT)
    rc4, vp4 = mods4["rc"], mods4["vp"]
    cfg4 = _load_cfg(mods4, V424_ROOT, use_tool_config=True)
    v424_iou: Dict[str, Dict[str, Any]] = {}
    cap4: Dict[str, Any] = {}

    def _hook4(path, data, notes=None, feasibility_rows=None):
        cap4["ex"] = np.asarray(data, dtype=np.float64).copy()
        return Path(path)

    orig_w4 = rc4.write_v21_excel
    rc4.write_v21_excel = _hook4
    try:
        for idx_r, r in enumerate(rows_csv, 1):
            ch = r["ky_tu"]
            vp4._PLAN_CACHE.clear()
            vp4._IK_CACHE.clear()
            cap4.clear()
            with tempfile.TemporaryDirectory() as td:
                m4 = rc4.compose_text(
                    V424_ROOT,
                    ch,
                    config=cfg4,
                    layout={"letter_height_mm": 40.0, "sheet": "A4", "sheet_orientation": "landscape"},
                    check_ik=True,
                    out_dir=Path(td),
                )
            meas4 = _measure_iou_and_chords(mods4, m4, cap4["ex"], cfg4)
            v424_iou[ch] = meas4
            print(
                f"  V42.4 [{idx_r:02d}/34] {ch:2s} | IoU_B5={meas4['iou_b5']} | IoU_FK={meas4['iou_fk']}",
                flush=True,
            )
            gc.collect()
    finally:
        rc4.write_v21_excel = orig_w4

    # 2) Pha V42.5: dùng trực tiếp module dict từ ghep_chu để vừa compose vừa kiểm gd_ik không bị reload giữa chừng
    print("[2/2] Kiểm chứng V42.5 đủ 34 ký tự...", flush=True)
    mods_gc = gc_mod._load_xu_ly_anh_modules("V42.5")
    import core.d1_preview as d1p5  # type: ignore
    import core.expressive_path as ep5  # type: ignore
    import core.nib_view as nv5  # type: ignore

    rc5 = mods_gc["robot_compose"]
    rde5 = mods_gc["robot_d1_export"]
    vp5 = mods_gc["v21_plan"]
    mods5 = dict(rc=rc5, rde=rde5, d1p=d1p5, ep=ep5, vp=vp5)

    def _tool_cache_paths(tool_root: Path, rd: Path, cfg_sig: str) -> Tuple[Path, Path]:
        key = hashlib.sha256(
            f"{rc5._DISK_CACHE_VERSION}|{rc5._run_files_sig(rd)}|{cfg_sig}".encode("utf-8")
        ).hexdigest()[:24]
        return TOOL_CACHE_DIR / f"letter_{key}.npz", TOOL_CACHE_DIR / f"letter_{key}.json"

    cfg5_tc = _load_cfg(mods5, V425_ROOT, use_tool_config=True)
    cfg5_kiem = _load_cfg(mods5, V425_ROOT, use_tool_config=False)

    out_path = TOOL_ROOT / "ket_qua" / "C6_K34_truoc_sau.csv"
    fields = [
        "ky_tu", "token",
        "V424_csv_B3x_p95_deg", "V424_csv_B3x_max_deg", "V424_csv_untouched_max_deg",
        "V424_tool_B3x_max_deg", "V424_2a_max_deg", "V424_2c_max_deg", "V424_unt_max_deg",
        "V425_d1_step_mm", "V425_mixed_d1_used", "V425_so_nut_chen_cuc_bo",
        "V425_buoc_thuc_min_mm", "V425_buoc_thuc_p50_mm", "V425_buoc_thuc_max_mm",
        "V425_so_nut_d1", "V425_B3x_p95_deg", "V425_B3x_max_deg",
        "V425_kiem34_B3x_max_deg", "V425_B1_z_max_mm", "V425_Z_full_passes",
        "V425_dung_2c", "V425_segs", "V425_timer4", "V425_v22_ik", "V425_gd_ik",
        "IoU_V424", "IoU_V425", "delta_IoU",
        "IoU_V424_robot_FK", "IoU_V425_robot_FK", "delta_IoU_robot_FK",
        "dat_muc_tieu_C6",
    ]

    results = []
    all_ok = True
    orig_cp = d1p5.composed_preview
    orig_rs = rc5.render_simulation
    orig_rn = nv5.render_nib
    orig_dcp = rc5._disk_cache_paths
    d1p5.composed_preview = lambda *a, **kw: (None, None, {})
    rc5.render_simulation = lambda *a, **kw: {}
    nv5.render_nib = lambda *a, **kw: {}
    rc5._disk_cache_paths = _tool_cache_paths
    try:
        for idx_r, r in enumerate(rows_csv, 1):
            ch = r["ky_tu"]
            vp5._PLAN_CACHE.clear()
            vp5._IK_CACHE.clear()

            cap5: Dict[str, Any] = {}
            orig_w5 = rc5.write_v21_excel

            def _hook5(path, data, notes=None, feasibility_rows=None):
                cap5["ex"] = np.asarray(data, dtype=np.float64).copy()
                return Path(path)

            rc5.write_v21_excel = _hook5
            try:
                with tempfile.TemporaryDirectory() as td:
                    m5 = rc5.compose_text(
                        V425_ROOT,
                        ch,
                        config=cfg5_tc,
                        layout={"letter_height_mm": 40.0, "sheet": "A4", "sheet_orientation": "landscape"},
                        check_ik=True,
                        out_dir=Path(td),
                    )
            finally:
                rc5.write_v21_excel = orig_w5

            rob5 = m5["robot"]
            fea5 = rob5["feasibility"]
            b3x5 = fea5["accuracy_b3x"]
            b1_5 = fea5["accuracy_b1"]
            ffz5 = fea5.get("full_file_z_min") or {}
            zc5 = rob5.get("local_z_cap") or {}
            t4_st = (rob5.get("timer4_v2_1") or {}).get("status")
            segs = int(((rob5.get("timer4_v2_1") or {}).get("arduino") or {}).get("segments") or (rob5.get("realtime_v2_1") or {}).get("segments") or 0)
            v22_ik = (rob5.get("ik_check_v2_1") or {}).get("status")
            meas5 = _measure_iou_and_chords(mods5, m5, cap5["ex"], cfg5_tc)

            # Kiểm cấu hình kiem34.py (không tool_config)
            vp5._PLAN_CACHE.clear()
            with tempfile.TemporaryDirectory() as td:
                m5k = rc5.compose_text(
                    V425_ROOT,
                    ch,
                    config=cfg5_kiem,
                    layout={"letter_height_mm": 40.0, "sheet": "A4", "sheet_orientation": "landscape"},
                    check_ik=True,
                    out_dir=Path(td),
                )
            b3x5k = m5k["robot"]["feasibility"]["accuracy_b3x"]

            # Kiểm giao_dien dh_nghich qua tao_quy_dao
            qd = tao_quy_dao(ch, co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.5"})
            gd_ik = qd.meta["ik"]["status"]
            gd_ik_ok = bool(qd.meta["ik"]["ok"] and qd.meta["ik"]["jump_count"] == 0)

            b3x_p95 = float(b3x5.get("p95", 999.0))
            b3x_max = float(b3x5.get("max", 999.0))
            b3x_k_max = float(b3x5k.get("max", 999.0))
            b1_z_max = float((b1_5.get("z_mm") or {}).get("max", 999.0))
            ff_ok = bool(ffz5.get("passes_z_safety_gate", True))

            iou4_b5 = v424_iou[ch]["iou_b5"]
            iou5_b5 = meas5["iou_b5"]
            d_iou = round(iou5_b5 - iou4_b5, 4) if (iou4_b5 is not None and iou5_b5 is not None) else 0.0
            iou4_fk = v424_iou[ch]["iou_fk"]
            iou5_fk = meas5["iou_fk"]
            d_iou_fk = round(iou5_fk - iou4_fk, 4)

            ok_char = (
                b3x_max <= 1.0 + 1e-6
                and b3x_k_max <= 1.0 + 1e-6
                and b1_z_max <= 1.60 + 1e-6
                and ff_ok
                and segs <= 29000
                and t4_st in ("TIMER4_OK", "TIMER4_OK_SHIFTED")
                and v22_ik == "IK_OK"
                and gd_ik_ok
                and iou4_b5 is not None
                and iou5_b5 is not None
                and d_iou >= -1e-4
            )
            if not ok_char:
                all_ok = False

            dr = diag_map.get(ch, {})
            rec = dict(
                ky_tu=ch,
                token=r["token"],
                V424_csv_B3x_p95_deg=float(r["B3x_p95_deg"]),
                V424_csv_B3x_max_deg=float(r["B3x_max_deg"]),
                V424_csv_untouched_max_deg=float(r["B3x_max_nut_khong_chinh_deg"]),
                V424_tool_B3x_max_deg=dr.get("b3x_max_deg", ""),
                V424_2a_max_deg=dr.get("max_2a_deg", ""),
                V424_2c_max_deg=dr.get("max_2c_deg", ""),
                V424_unt_max_deg=dr.get("max_khong_chinh_deg", ""),
                V425_d1_step_mm=rob5.get("d1_step_mm"),
                V425_mixed_d1_used=meas5["mixed_d1_used"],
                V425_so_nut_chen_cuc_bo=meas5["inserted_knots"],
                V425_buoc_thuc_min_mm=meas5["buoc_thuc_min_mm"],
                V425_buoc_thuc_p50_mm=meas5["buoc_thuc_p50_mm"],
                V425_buoc_thuc_max_mm=meas5["buoc_thuc_max_mm"],
                V425_so_nut_d1=b3x5.get("samples"),
                V425_B3x_p95_deg=b3x_p95,
                V425_B3x_max_deg=b3x_max,
                V425_kiem34_B3x_max_deg=b3x_k_max,
                V425_B1_z_max_mm=round(b1_z_max, 4),
                V425_Z_full_passes=ff_ok,
                V425_dung_2c=bool(zc5.get("applied", False)),
                V425_segs=segs,
                V425_timer4=t4_st,
                V425_v22_ik=v22_ik,
                V425_gd_ik=gd_ik,
                IoU_V424=iou4_b5,
                IoU_V425=iou5_b5,
                delta_IoU=d_iou,
                IoU_V424_robot_FK=iou4_fk,
                IoU_V425_robot_FK=iou5_fk,
                delta_IoU_robot_FK=d_iou_fk,
                dat_muc_tieu_C6=ok_char,
            )
            results.append(rec)
            print(
                f"[{idx_r:02d}/34] {ch:2s} | CSV={rec['V424_csv_B3x_max_deg']:6.2f}° -> V425={b3x_max:5.3f}° "
                f"(p95={b3x_p95:5.3f}°, k34={b3x_k_max:5.3f}°) | B1Z={b1_z_max:5.3f} | "
                f"d1={rec['V425_d1_step_mm']}(+{meas5['inserted_knots']}, {meas5['buoc_thuc_min_mm']}..{meas5['buoc_thuc_max_mm']}) | "
                f"IoU_B5={iou4_b5:.4f}->{iou5_b5:.4f} | IoU_FK={iou4_fk:.4f}->{iou5_fk:.4f} ({d_iou_fk:+.4f}) | OK={ok_char}",
                flush=True,
            )
            del qd
            gc.collect()
    finally:
        d1p5.composed_preview = orig_cp
        rc5.render_simulation = orig_rs
        nv5.render_nib = orig_rn
        rc5._disk_cache_paths = orig_dcp

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(results)
    n_ok = sum(1 for x in results if x["dat_muc_tieu_C6"])
    n_2c = sum(1 for x in results if x["V425_dung_2c"])
    print(f"=== TONG KET 34 KY TU V42.5: DAT={n_ok}/34 | dung_2c={n_2c}/34 | time={time.perf_counter()-t0:.1f}s ===", flush=True)
    return 0 if all_ok else 2


def _lap_lich_gd_bai(dk_mod: Any, qd: Any) -> Tuple[Any, float]:
    """Lập lịch đúng chuẩn A3 (fit_timing V=50 rps, A=50 rps², tự nâng dt nếu bài rất dài chạm ngưỡng 100k mẫu)."""
    last_kh = None
    last_dt = 0.05
    for dt_s in (0.02, 0.03, 0.04, 0.05):
        kh = dk_mod.kiem_tra_quy_dao(
            qd,
            v_max_rps=50.0,
            a_max_rps2=50.0,
            dt_s=float(dt_s),
            che_do_lap_lich="fit_timing",
            bu_truoc=False,
        )
        last_kh = kh
        last_dt = float(dt_s)
        if kh.ok:
            return kh, float(dt_s)
    return last_kh, last_dt


def _lay_t_viet_v22(rob: Dict[str, Any], parts: Sequence[Dict[str, Any]]) -> float:
    if parts:
        vals = [float((p.get("realtime_v2_1") or {}).get("t_viet_s") or 0.0) for p in parts]
        if any(v > 0.0 for v in vals):
            return round(float(sum(vals)), 2)
    fea = rob.get("feasibility") or {}
    if fea.get("t_viet_s") is not None:
        return round(float(fea["t_viet_s"]), 2)
    rt = rob.get("realtime_v2_1") or {}
    return round(float(rt.get("t_viet_s") or 0.0), 2)


def run_bai12_v425(only_ids: Optional[List[str]] = None) -> int:
    from tich_hop import dieu_khien as dk_mod
    from tich_hop import ghep_chu as gc_mod
    from tich_hop.ghep_chu import tao_quy_dao

    mods_gc = gc_mod._load_xu_ly_anh_modules("V42.5")
    import core.feasibility as fea5_mod  # type: ignore

    rc5 = mods_gc["robot_compose"]
    rde5 = mods_gc["robot_d1_export"]
    vp5 = mods_gc["v21_plan"]
    d1p5 = mods_gc["d1_preview"]
    nv5 = mods_gc["nib_view"]
    _, ts_gd = gc_mod._load_giao_dien_ik()
    q_min_gd = np.asarray(ts_gd.Q_MIN_DO, dtype=np.float64)
    q_max_gd = np.asarray(ts_gd.Q_MAX_DO, dtype=np.float64)

    def _tool_cache_paths(tool_root: Path, rd: Path, cfg_sig: str) -> Tuple[Path, Path]:
        key = hashlib.sha256(
            f"{rc5._DISK_CACHE_VERSION}|{rc5._run_files_sig(rd)}|{cfg_sig}".encode("utf-8")
        ).hexdigest()[:24]
        return TOOL_CACHE_DIR / f"letter_{key}.npz", TOOL_CACHE_DIR / f"letter_{key}.json"

    cfg5 = _load_cfg({"rde": rde5}, V425_ROOT, use_tool_config=True)

    out_path = TOOL_ROOT / "ket_qua" / "C6_kiem_12_bai_V425.csv"
    fields = [
        "id", "chuoi", "co_chu_mm", "so_phan", "so_phan_V424", "d1_step_mm",
        "max_segs_phan", "timer4_all_ok", "d1_knots_all_ok",
        "b1_z_max_mm", "ff_z_all_ok", "max_tilt_deg", "joint_min_margin_deg", "gioi_han_v_a_ok",
        "b3x_p95_deg", "b3x_max_deg", "dung_2c",
        "v22_ik_all_ok", "gd_ik_status", "gd_ik_loi", "gd_ik_nhay",
        "khop_excel_max_xyz_mm", "khop_excel_max_rpy_deg",
        "t_viet_v22_V424_s", "t_viet_v22_V425_s", "delta_t_v22_pct",
        "dt_gd_s", "t_viet_gd_V424_s", "t_viet_gd_V425_s", "delta_t_gd_pct",
        "dat_moi_cong",
    ]
    existing_map: Dict[str, Dict[str, Any]] = {}
    if only_ids and out_path.is_file():
        for er in csv.DictReader(out_path.open("r", encoding="utf-8-sig")):
            existing_map[er["id"]] = er
    only_set = {x.upper() for x in only_ids} if only_ids else None
    rows_by_id: Dict[str, Dict[str, Any]] = {}
    target_items: List[Tuple[str, str, float]] = []
    t0 = time.perf_counter()

    print("[1/2] Chạy 12 bài với V42.5 + kiểm mọi cổng...", flush=True)
    for bid, text, h_mm in BAI_CHUAN_12:
        if only_set is not None and bid not in only_set:
            if bid in existing_map:
                rows_by_id[bid] = existing_map[bid]
            continue
        target_items.append((bid, text, h_mm))
        vp5._PLAN_CACHE.clear()
        vp5._IK_CACHE.clear()
        captured_parts: List[Tuple[str, np.ndarray]] = []

        def _cap_w(path, data, notes=None, feasibility_rows=None):
            captured_parts.append((Path(path).name, np.asarray(data, dtype=np.float64).copy()))
            return Path(path)

        orig_write = rc5.write_v21_excel
        orig_dcp = rc5._disk_cache_paths
        orig_cp = d1p5.composed_preview
        orig_rs = rc5.render_simulation
        orig_rn = nv5.render_nib
        rc5.write_v21_excel = _cap_w
        rc5._disk_cache_paths = _tool_cache_paths
        d1p5.composed_preview = lambda *a, **kw: (None, None, {})
        rc5.render_simulation = lambda *a, **kw: {}
        nv5.render_nib = lambda *a, **kw: {}
        try:
            with tempfile.TemporaryDirectory() as td:
                man = rc5.compose_text(
                    V425_ROOT,
                    text,
                    config=cfg5,
                    layout={"letter_height_mm": float(h_mm), "gap_mm": 8.0, "line_gap_mm": 15.0},
                    check_ik=True,
                    out_dir=Path(td),
                )
        finally:
            rc5.write_v21_excel = orig_write
            rc5._disk_cache_paths = orig_dcp
            d1p5.composed_preview = orig_cp
            rc5.render_simulation = orig_rs
            nv5.render_nib = orig_rn

        rob = man["robot"]
        fea = rob["feasibility"]
        parts = man.get("parts") or []
        if parts:
            part_map = {name: arr for name, arr in captured_parts}
            arrays_rc = [part_map[p["file"]] for p in parts]
            max_segs = max(
                int(((p.get("timer4_v2_1") or {}).get("arduino") or {}).get("segments")
                    or (p.get("realtime_v2_1") or {}).get("segments") or 0)
                for p in parts
            )
            t4_ok = all((p.get("timer4_v2_1") or {}).get("status") in ("TIMER4_OK", "TIMER4_OK_SHIFTED") for p in parts)
            kn_ok = all((p.get("d1_knots") or {}).get("status") == "D1_KNOTS" for p in parts)
            v22_ik_ok = all((p.get("realtime_v2_1") or {}).get("status") == "CHAY_DUOC" for p in parts)
            b1_z_max = max(float(((p.get("accuracy_b1_part") or {}).get("z_mm") or {}).get("max", 0.0)) for p in parts)
            ff_ok = all(bool((p.get("full_file_z_min") or {}).get("passes_z_safety_gate", True)) for p in parts)
        else:
            arrays_rc = [captured_parts[-1][1]]
            max_segs = int(((rob.get("timer4_v2_1") or {}).get("arduino") or {}).get("segments")
                           or (rob.get("realtime_v2_1") or {}).get("segments") or 0)
            t4_ok = (rob.get("timer4_v2_1") or {}).get("status") in ("TIMER4_OK", "TIMER4_OK_SHIFTED")
            kn_ok = (rob.get("d1_knots") or {}).get("status") == "D1_KNOTS"
            v22_ik_ok = (rob.get("realtime_v2_1") or {}).get("status") == "CHAY_DUOC"
            b1_z_max = float(((fea.get("accuracy_b1") or {}).get("z_mm") or {}).get("max", 0.0))
            ff_ok = bool((fea.get("full_file_z_min") or {}).get("passes_z_safety_gate", True))

        t_v22_5 = _lay_t_viet_v22(rob, parts)
        b3x = fea.get("accuracy_b3x") or {}
        zc = rob.get("local_z_cap") or {}

        qd = tao_quy_dao(text, co_chu_mm=float(h_mm), khoang_chu=8.0, khoang_dong=15.0, cfg={"phien_ban_xu_ly_anh": "V42.5"})
        qd.validate(check_consecutive_xyz=True, check_joint_limits=(qd.q_deg is not None))
        arrays_qd = qd.tach_cac_phan()
        if len(arrays_rc) == len(arrays_qd) and all(a.shape == b.shape for a, b in zip(arrays_rc, arrays_qd)):
            err_xyz = max(float(np.max(np.abs(a[:, :3] - b[:, :3]))) for a, b in zip(arrays_rc, arrays_qd))
            err_rpy = max(float(np.max(np.abs(a[:, 3:6] - b[:, 3:6]))) for a, b in zip(arrays_rc, arrays_qd))
        else:
            err_xyz, err_rpy = float("inf"), float("inf")

        on_b = np.asarray(qd.but_xuong, dtype=bool)
        tilts = fea5_mod._tilt_deg_from_rpy(qd.rpy_deg[on_b] if on_b.any() else qd.rpy_deg)
        max_tilt = round(float(np.max(tilts)), 2)
        if qd.q_deg is not None:
            j_margin = round(float(np.min(np.minimum(qd.q_deg - q_min_gd[None, :], q_max_gd[None, :] - qd.q_deg))), 2)
        else:
            j_margin = -999.0

        kh5, dt_gd = _lap_lich_gd_bai(dk_mod, qd)
        ik = qd.meta["ik"]

        rows_by_id[bid] = dict(
            id=bid,
            chuoi=text,
            co_chu_mm=h_mm,
            so_phan=len(arrays_qd),
            so_phan_V424="",
            d1_step_mm=rob.get("d1_step_mm"),
            max_segs_phan=max_segs,
            timer4_all_ok=t4_ok,
            d1_knots_all_ok=kn_ok,
            b1_z_max_mm=round(b1_z_max, 4),
            ff_z_all_ok=ff_ok,
            max_tilt_deg=max_tilt,
            joint_min_margin_deg=j_margin,
            gioi_han_v_a_ok=bool(kh5.ok),
            b3x_p95_deg=b3x.get("p95"),
            b3x_max_deg=b3x.get("max"),
            dung_2c=bool(zc.get("applied", False)),
            v22_ik_all_ok=v22_ik_ok,
            gd_ik_status=ik["status"],
            gd_ik_loi=ik["failed_count"],
            gd_ik_nhay=ik["jump_count"],
            khop_excel_max_xyz_mm=f"{err_xyz:.2e}",
            khop_excel_max_rpy_deg=f"{err_rpy:.2e}",
            t_viet_v22_V424_s="",
            t_viet_v22_V425_s=t_v22_5,
            delta_t_v22_pct="",
            dt_gd_s=dt_gd,
            t_viet_gd_V424_s="",
            t_viet_gd_V425_s=round(float(kh5.thoi_gian_viet_s), 2),
            delta_t_gd_pct="",
            _ik_ok=bool(ik["ok"]),
            _err_xyz=err_xyz,
            _err_rpy=err_rpy,
        )
        print(
            f"  V42.5 {bid:3s} | phan={len(arrays_qd)} seg={max_segs:5d} | B1Z={b1_z_max:5.3f} | "
            f"tilt={max_tilt:5.2f}° margin={j_margin:5.2f}° va={kh5.ok}(dt={dt_gd}) | B3x={b3x.get('max')}° | "
            f"t_v22={t_v22_5:.1f}s t_gd={kh5.thoi_gian_viet_s:.2f}s",
            flush=True,
        )
        del qd, kh5
        gc.collect()

    print("[2/2] Đo thời gian viết V42.4 đối chiếu (v2_2 + fit_timing A3 50/50)...", flush=True)
    mods_gc4 = gc_mod._load_xu_ly_anh_modules("V42.4")
    rc4 = mods_gc4["robot_compose"]
    rde4 = mods_gc4["robot_d1_export"]
    vp4 = mods_gc4["v21_plan"]
    d1p4 = mods_gc4["d1_preview"]
    nv4 = mods_gc4["nib_view"]
    orig_write4 = rc4.write_v21_excel
    orig_cp4 = d1p4.composed_preview
    orig_rs4 = rc4.render_simulation
    orig_rn4 = nv4.render_nib
    orig_dcp4 = rc4._disk_cache_paths

    def _tool_cache_paths4(tool_root: Path, rd: Path, cfg_sig: str) -> Tuple[Path, Path]:
        key = hashlib.sha256(
            f"{rc4._DISK_CACHE_VERSION}|{rc4._run_files_sig(rd)}|{cfg_sig}".encode("utf-8")
        ).hexdigest()[:24]
        return TOOL_CACHE_DIR / f"letter_{key}.npz", TOOL_CACHE_DIR / f"letter_{key}.json"

    cfg4 = _load_cfg({"rde": rde4}, V424_ROOT, use_tool_config=True)
    rc4.write_v21_excel = lambda path, data, notes=None, feasibility_rows=None: Path(path)
    d1p4.composed_preview = lambda *a, **kw: (None, None, {})
    rc4.render_simulation = lambda *a, **kw: {}
    nv4.render_nib = lambda *a, **kw: {}
    rc4._disk_cache_paths = _tool_cache_paths4
    try:
        for bid, text, h_mm in target_items:
            vp4._PLAN_CACHE.clear()
            vp4._IK_CACHE.clear()
            with tempfile.TemporaryDirectory() as td:
                man4 = rc4.compose_text(
                    V424_ROOT,
                    text,
                    config=cfg4,
                    layout={"letter_height_mm": float(h_mm), "gap_mm": 8.0, "line_gap_mm": 15.0},
                    check_ik=True,
                    out_dir=Path(td),
                )
            t_v22_4 = _lay_t_viet_v22(man4["robot"], man4.get("parts") or [])

            qd4 = tao_quy_dao(text, co_chu_mm=float(h_mm), khoang_chu=8.0, khoang_dong=15.0, cfg={"phien_ban_xu_ly_anh": "V42.4"})
            kh4, _ = _lap_lich_gd_bai(dk_mod, qd4)
            rec = rows_by_id[bid]
            t_v22_5 = float(rec["t_viet_v22_V425_s"])
            t_gd_4 = round(float(kh4.thoi_gian_viet_s), 2)
            t_gd_5 = float(rec["t_viet_gd_V425_s"])
            rec["so_phan_V424"] = len(qd4.tach_cac_phan())
            rec["t_viet_v22_V424_s"] = t_v22_4
            rec["delta_t_v22_pct"] = round(100.0 * (t_v22_5 - t_v22_4) / max(t_v22_4, 1e-6), 2)
            rec["t_viet_gd_V424_s"] = t_gd_4
            rec["delta_t_gd_pct"] = round(100.0 * (t_gd_5 - t_gd_4) / max(t_gd_4, 1e-6), 2)

            err_xyz = rec.pop("_err_xyz")
            err_rpy = rec.pop("_err_rpy")
            ik_ok = rec.pop("_ik_ok")
            ok_b = (
                int(rec["max_segs_phan"]) <= 29000
                and bool(rec["timer4_all_ok"])
                and bool(rec["d1_knots_all_ok"])
                and bool(rec["v22_ik_all_ok"])
                and float(rec["b1_z_max_mm"]) <= 1.60 + 1e-6
                and bool(rec["ff_z_all_ok"])
                and float(rec["max_tilt_deg"]) <= 45.05
                and float(rec["joint_min_margin_deg"]) > 0.0
                and bool(rec["gioi_han_v_a_ok"])
                and ik_ok
                and int(rec["gd_ik_nhay"]) == 0
                and err_xyz <= 1e-6
                and err_rpy <= 1e-6
                and float(rec["b3x_max_deg"]) <= 1.0 + 1e-6
            )
            rec["dat_moi_cong"] = ok_b
            print(
                f"  Đối chiếu {bid:3s} | v22: {t_v22_4:6.1f}s -> {t_v22_5:6.1f}s ({rec['delta_t_v22_pct']:+.2f}%) | "
                f"gd({rec['dt_gd_s']}s): {t_gd_4:6.1f}s -> {t_gd_5:6.1f}s ({rec['delta_t_gd_pct']:+.2f}%) | DAT={ok_b}",
                flush=True,
            )
            del qd4, kh4, man4
            gc.collect()
    finally:
        rc4.write_v21_excel = orig_write4
        d1p4.composed_preview = orig_cp4
        rc4.render_simulation = orig_rs4
        nv4.render_nib = orig_rn4
        rc4._disk_cache_paths = orig_dcp4

    ordered_rows = []
    all_ok = True
    for bid, _, _ in BAI_CHUAN_12:
        if bid in rows_by_id:
            r_out = rows_by_id[bid]
            ordered_rows.append(r_out)
            if str(r_out.get("dat_moi_cong", "")).lower() != "true":
                all_ok = False

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(ordered_rows)
    n_ok = sum(1 for r in ordered_rows if str(r["dat_moi_cong"]).lower() == "true")
    print(f"=== TONG KET 12 BAI V42.5: DAT={n_ok}/12 | time={time.perf_counter()-t0:.1f}s ===", flush=True)
    return 0 if all_ok else 2


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["diag_v424", "verify_v425", "bai12_v425"], required=True)
    ap.add_argument("--only", nargs="*", help="Chi chay lai cac bai chi dinh trong bai12_v425")
    args = ap.parse_args()
    if args.mode == "diag_v424":
        return run_diag_v424()
    if args.mode == "verify_v425":
        return run_verify_v425()
    if args.mode == "bai12_v425":
        return run_bai12_v425(only_ids=args.only)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
