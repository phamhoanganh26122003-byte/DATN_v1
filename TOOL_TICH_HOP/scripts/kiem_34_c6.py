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
    return dict(rc=rc, rde=rde, aa=aa, vp=vp)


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
    from tich_hop.ghep_chu import tao_quy_dao

    rows_csv = list(csv.DictReader(K34_CSV.open("r", encoding="utf-8")))
    diag_csv_path = TOOL_ROOT / "ket_qua" / "C6_tach_2a_2c_V424.csv"
    diag_map: Dict[str, Dict[str, Any]] = {}
    if diag_csv_path.is_file():
        for r in csv.DictReader(diag_csv_path.open("r", encoding="utf-8-sig")):
            diag_map[r["ky_tu"]] = r

    # 1) Lấy IoU V42.4 (hoặc từ diag_map)
    iou_v424_map: Dict[str, Optional[float]] = {k: (float(v["iou_v424"]) if v.get("iou_v424") else None) for k, v in diag_map.items()}
    if len(iou_v424_map) < len(rows_csv):
        mods4 = _load_core_from(V424_ROOT)
        rc4, vp4 = mods4["rc"], mods4["vp"]
        cfg4 = _load_cfg(mods4, V424_ROOT, use_tool_config=True)
        for r in rows_csv:
            ch = r["ky_tu"]
            if ch in iou_v424_map and iou_v424_map[ch] is not None:
                continue
            vp4._PLAN_CACHE.clear()
            with tempfile.TemporaryDirectory() as td:
                m4 = rc4.compose_text(V424_ROOT, ch, config=cfg4, layout={"letter_height_mm": 40.0, "sheet": "A4", "sheet_orientation": "landscape"}, check_ik=True, out_dir=Path(td))
            iou_v424_map[ch] = _extract_iou(m4["robot"])
            gc.collect()

    # 2) Chạy V42.5 đủ 34 ký tự (cả cấu hình tool_config + kiem34 không tool_config)
    mods5 = _load_core_from(V425_ROOT)
    rc5, vp5 = mods5["rc"], mods5["vp"]
    cfg5_tc = _load_cfg(mods5, V425_ROOT, use_tool_config=True)
    cfg5_kiem = _load_cfg(mods5, V425_ROOT, use_tool_config=False)

    out_path = TOOL_ROOT / "ket_qua" / "C6_K34_truoc_sau.csv"
    fields = [
        "ky_tu", "token",
        "V424_csv_B3x_p95_deg", "V424_csv_B3x_max_deg", "V424_csv_untouched_max_deg",
        "V424_tool_B3x_max_deg", "V424_2a_max_deg", "V424_2c_max_deg", "V424_unt_max_deg",
        "V425_d1_step_mm", "V425_so_nut_d1", "V425_B3x_p95_deg", "V425_B3x_max_deg",
        "V425_kiem34_B3x_max_deg", "V425_B1_z_max_mm", "V425_Z_full_passes",
        "V425_dung_2c", "V425_segs", "V425_timer4", "V425_v22_ik", "V425_gd_ik",
        "IoU_V424", "IoU_V425", "delta_IoU", "dat_muc_tieu_C6",
    ]

    results = []
    all_ok = True
    t0 = time.perf_counter()
    for idx_r, r in enumerate(rows_csv, 1):
        ch = r["ky_tu"]
        vp5._PLAN_CACHE.clear()
        vp5._IK_CACHE.clear()

        with tempfile.TemporaryDirectory() as td:
            m5 = rc5.compose_text(V425_ROOT, ch, config=cfg5_tc, layout={"letter_height_mm": 40.0, "sheet": "A4", "sheet_orientation": "landscape"}, check_ik=True, out_dir=Path(td))
        rob5 = m5["robot"]
        fea5 = rob5["feasibility"]
        b3x5 = fea5["accuracy_b3x"]
        b1_5 = fea5["accuracy_b1"]
        ffz5 = fea5.get("full_file_z_min") or {}
        zc5 = rob5.get("local_z_cap") or {}
        t4_st = (rob5.get("timer4_v2_1") or {}).get("status")
        segs = int(((rob5.get("timer4_v2_1") or {}).get("arduino") or {}).get("segments") or (rob5.get("realtime_v2_1") or {}).get("segments") or 0)
        v22_ik = (rob5.get("ik_check_v2_1") or {}).get("status")

        # Kiểm cấu hình kiem34.py (không tool_config)
        vp5._PLAN_CACHE.clear()
        with tempfile.TemporaryDirectory() as td:
            m5k = rc5.compose_text(V425_ROOT, ch, config=cfg5_kiem, layout={"letter_height_mm": 40.0, "sheet": "A4", "sheet_orientation": "landscape"}, check_ik=True, out_dir=Path(td))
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
        iou4 = iou_v424_map.get(ch)
        iou5 = _extract_iou(rob5)
        d_iou = round(iou5 - iou4, 4) if (iou4 is not None and iou5 is not None) else 0.0

        ok_char = (
            b3x_max <= 1.0 + 1e-6
            and b3x_k_max <= 1.0 + 1e-6
            and b1_z_max <= 1.60 + 1e-6
            and ff_ok
            and segs <= 29000
            and t4_st in ("TIMER4_OK", "TIMER4_OK_SHIFTED")
            and v22_ik == "IK_OK"
            and gd_ik_ok
            and d_iou >= -1e-6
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
            IoU_V424=iou4,
            IoU_V425=iou5,
            delta_IoU=d_iou,
            dat_muc_tieu_C6=ok_char,
        )
        results.append(rec)
        print(
            f"[{idx_r:02d}/34] {ch:2s} | CSV={rec['V424_csv_B3x_max_deg']:6.2f}° -> V425={b3x_max:5.3f}° "
            f"(p95={b3x_p95:5.3f}°, k34={b3x_k_max:5.3f}°) | B1Z={b1_z_max:5.3f} | 2c={rec['V425_dung_2c']} | "
            f"d1={rec['V425_d1_step_mm']} | dIoU={d_iou:+.4f} | OK={ok_char}",
            flush=True,
        )
        gc.collect()

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(results)
    n_ok = sum(1 for x in results if x["dat_muc_tieu_C6"])
    n_2c = sum(1 for x in results if x["V425_dung_2c"])
    print(f"=== TONG KET 34 KY TU V42.5: DAT={n_ok}/34 | dung_2c={n_2c}/34 | time={time.perf_counter()-t0:.1f}s ===", flush=True)
    return 0 if all_ok else 2


def run_bai12_v425() -> int:
    from tich_hop import ghep_chu as gc_mod
    from tich_hop.ghep_chu import tao_quy_dao

    mods_gc = gc_mod._load_xu_ly_anh_modules("V42.5")
    rc5 = mods_gc["robot_compose"]
    rde5 = mods_gc["robot_d1_export"]
    vp5 = mods_gc["v21_plan"]
    d1p5 = mods_gc["d1_preview"]
    nv5 = mods_gc["nib_view"]

    def _tool_cache_paths(tool_root: Path, rd: Path, cfg_sig: str) -> Tuple[Path, Path]:
        key = hashlib.sha256(
            f"{rc5._DISK_CACHE_VERSION}|{rc5._run_files_sig(rd)}|{cfg_sig}".encode("utf-8")
        ).hexdigest()[:24]
        return TOOL_CACHE_DIR / f"letter_{key}.npz", TOOL_CACHE_DIR / f"letter_{key}.json"

    cfg5 = _load_cfg({"rde": rde5}, V425_ROOT, use_tool_config=True)

    out_path = TOOL_ROOT / "ket_qua" / "C6_kiem_12_bai_V425.csv"
    fields = [
        "id", "chuoi", "co_chu_mm", "so_phan", "d1_step_mm",
        "max_segs_phan", "timer4_all_ok", "d1_knots_all_ok",
        "b1_z_max_mm", "ff_z_all_ok", "b3x_p95_deg", "b3x_max_deg",
        "dung_2c", "v22_ik_all_ok", "gd_ik_status", "gd_ik_loi", "gd_ik_nhay",
        "khop_excel_max_xyz_mm", "khop_excel_max_rpy_deg", "dat_moi_cong",
    ]
    rows = []
    all_ok = True
    t0 = time.perf_counter()

    for bid, text, h_mm in BAI_CHUAN_12:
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

        ik = qd.meta["ik"]
        ok_b = (
            max_segs <= 29000
            and t4_ok
            and kn_ok
            and v22_ik_ok
            and b1_z_max <= 1.60 + 1e-6
            and ff_ok
            and ik["ok"]
            and ik["jump_count"] == 0
            and err_xyz <= 1e-6
            and err_rpy <= 1e-6
            and float(b3x.get("max", 999.0)) <= 1.0 + 1e-6
        )
        if not ok_b:
            all_ok = False

        rec = dict(
            id=bid,
            chuoi=text,
            co_chu_mm=h_mm,
            so_phan=len(arrays_qd),
            d1_step_mm=rob.get("d1_step_mm"),
            max_segs_phan=max_segs,
            timer4_all_ok=t4_ok,
            d1_knots_all_ok=kn_ok,
            b1_z_max_mm=round(b1_z_max, 4),
            ff_z_all_ok=ff_ok,
            b3x_p95_deg=b3x.get("p95"),
            b3x_max_deg=b3x.get("max"),
            dung_2c=bool(zc.get("applied", False)),
            v22_ik_all_ok=v22_ik_ok,
            gd_ik_status=ik["status"],
            gd_ik_loi=ik["failed_count"],
            gd_ik_nhay=ik["jump_count"],
            khop_excel_max_xyz_mm=f"{err_xyz:.2e}",
            khop_excel_max_rpy_deg=f"{err_rpy:.2e}",
            dat_moi_cong=ok_b,
        )
        rows.append(rec)
        print(
            f"  {bid:3s} | phan={rec['so_phan']} seg_max={max_segs:5d} | T4={t4_ok} KN={kn_ok} | "
            f"B1Z={b1_z_max:5.3f} ff={ff_ok} | B3x={b3x.get('p95')}/{b3x.get('max')}° | "
            f"2c={rec['dung_2c']} | IK={ik['status']} | khop={err_xyz:.1e}/{err_rpy:.1e} | DAT={ok_b}",
            flush=True,
        )
        gc.collect()

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)
    n_ok = sum(1 for r in rows if r["dat_moi_cong"])
    print(f"=== TONG KET 12 BAI V42.5: DAT={n_ok}/12 | time={time.perf_counter()-t0:.1f}s ===", flush=True)
    return 0 if all_ok else 2


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["diag_v424", "verify_v425", "bai12_v425"], required=True)
    args = ap.parse_args()
    if args.mode == "diag_v424":
        return run_diag_v424()
    if args.mode == "verify_v425":
        return run_verify_v425()
    if args.mode == "bai12_v425":
        return run_bai12_v425()
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
