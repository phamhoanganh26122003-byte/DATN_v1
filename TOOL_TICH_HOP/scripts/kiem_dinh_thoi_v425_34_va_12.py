r"""Quét 34 ký tự + kiểm cổng C6 + 12 bài chuẩn cho định thời lại V42.5 (`dinh_thoi_v425.py`).

Chạy:
    set OPENBLAS_NUM_THREADS=1
    set OMP_NUM_THREADS=1
    set MKL_NUM_THREADS=1
    set MPLBACKEND=Agg
    set PYTHONDONTWRITEBYTECODE=1
    set PYTHONPATH=TOOL_TICH_HOP\results\host_build\deps
    E:\datn\.venv\Scripts\python.exe TOOL_TICH_HOP/scripts/kiem_dinh_thoi_v425_34_va_12.py --mode all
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
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
sys.dont_write_bytecode = True

SCRIPT_PATH = Path(__file__).resolve()
TOOL_ROOT = SCRIPT_PATH.parents[1]
REPO_ROOT = TOOL_ROOT.parent
V425_ROOT = TOOL_ROOT / "xu_ly_anh_v425"
ROBOT_V22_DIR = REPO_ROOT / "xu_ly_anh" / "GOI_THU_PHAP_V42_4_20261213" / "HE_THONG" / "ROBOT_V2_2"
TOOL_CACHE_DIR = TOOL_ROOT / ".cache_chu"

if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop import dieu_khien as dk_mod  # noqa: E402
from tich_hop import ghep_chu as gc_mod  # noqa: E402
from tich_hop.dinh_thoi_v425 import (  # noqa: E402
    CHE_DO_UNG_VIEN,
    ap_dung_dinh_thoi_quydao,
    sha256_hinh_hoc,
)
from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402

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

K34_CSV = TOOL_ROOT / "ket_qua" / "C6_K34_truoc_sau.csv"
OUT_34_CSV = TOOL_ROOT / "results" / "A2_thoi_gian_34_ky_tu_V425_dinh_thoi_lai.csv"
OUT_12_CSV = TOOL_ROOT / "ket_qua" / "C6_kiem_12_bai_V425_dinh_thoi_lai.csv"
OUT_SUMMARY_JSON = TOOL_ROOT / "results" / "a2_time_34_20261215" / "dinh_thoi_lai_summary.json"


def _clear_xla_caches() -> None:
    for mods in (gc_mod._XLA_CACHE or {}).values():
        vp = mods.get("v21_plan")
        if vp is not None:
            getattr(vp, "_PLAN_CACHE", {}).clear()
            getattr(vp, "_IK_CACHE", {}).clear()
        rc = mods.get("robot_compose")
        if rc is not None:
            getattr(rc, "_LETTER_CACHE", {}).clear()
    gc.collect()


def _compose_v425_gate_metrics(
    text: str,
    h_mm: float,
    gap_mm: float = 8.0,
    line_gap_mm: float = 15.0,
) -> Tuple[Dict[str, Any], List[Tuple[str, np.ndarray]]]:
    """Chạy robot_compose.compose_text V42.5 trong RAM để lấy đầy đủ cổng C6 (B3x, 2c, B1 Z, timer4, v22_ik)."""
    mods5 = gc_mod._load_xu_ly_anh_modules("V42.5")
    rc5 = mods5["robot_compose"]
    rde5 = mods5["robot_d1_export"]
    vp5 = mods5["v21_plan"]
    d1p5 = mods5["d1_preview"]
    nv5 = mods5["nib_view"]
    vp5._PLAN_CACHE.clear()
    vp5._IK_CACHE.clear()

    cfg5 = dict(rde5.DEFAULTS)
    cfg5.update(gc_mod._doc_tool_config_v424("V42.5"))
    cfg5.update(
        v21_dir=str(ROBOT_V22_DIR),
        planner_dir=str(ROBOT_V22_DIR),
        letter_data_root=str(gc_mod.XU_LY_ANH_V424_ROOT),
        letter_disk_cache=True,
        lock_true_video_angle=True,
        small_tilt_keep=1.0,
        medium_tilt_keep=1.0,
        small_tilt_vertical_bias=0.0,
        small_axis_smooth_mm=0.0,
    )

    def _tool_cache(tool_root: Path, rd: Path, cfg_sig: str) -> Tuple[Path, Path]:
        key = hashlib.sha256(
            f"{rc5._DISK_CACHE_VERSION}|{rc5._run_files_sig(rd)}|{cfg_sig}".encode("utf-8")
        ).hexdigest()[:24]
        return TOOL_CACHE_DIR / f"letter_{key}.npz", TOOL_CACHE_DIR / f"letter_{key}.json"

    captured: List[Tuple[str, np.ndarray]] = []

    def _cap_w(path, data, notes=None, feasibility_rows=None):
        captured.append((Path(path).name, np.asarray(data, dtype=np.float64).copy()))
        return Path(path)

    orig_w = rc5.write_v21_excel
    orig_g = rc5._write_run_guide
    orig_dcp = rc5._disk_cache_paths
    orig_cp = d1p5.composed_preview
    orig_rs = rc5.render_simulation
    orig_rn = nv5.render_nib
    rc5.write_v21_excel = _cap_w
    rc5._write_run_guide = lambda *a, **kw: None
    rc5._disk_cache_paths = _tool_cache
    d1p5.composed_preview = lambda *a, **kw: (None, None, {})
    rc5.render_simulation = lambda *a, **kw: {}
    nv5.render_nib = lambda *a, **kw: {}
    try:
        with tempfile.TemporaryDirectory(prefix="ag_dtl_") as td:
            man = rc5.compose_text(
                tool_root=V425_ROOT,
                text=text,
                mode="EXPRESSIVE",
                config=cfg5,
                layout={"letter_height_mm": float(h_mm), "gap_mm": float(gap_mm), "line_gap_mm": float(line_gap_mm)},
                out_dir=Path(td),
                check_ik=True,
            )
    finally:
        rc5.write_v21_excel = orig_w
        rc5._write_run_guide = orig_g
        rc5._disk_cache_paths = orig_dcp
        d1p5.composed_preview = orig_cp
        rc5.render_simulation = orig_rs
        nv5.render_nib = orig_rn

    rob = man["robot"]
    fea = rob["feasibility"]
    parts = man.get("parts") or []
    if parts:
        part_map = {n: a for n, a in captured}
        arrays_rc = [part_map[p["file"]] for p in parts]
        max_segs = max(
            int(((p.get("timer4_v2_1") or {}).get("arduino") or {}).get("segments")
                or (p.get("realtime_v2_1") or {}).get("segments") or 0)
            for p in parts
        )
        t4_statuses = [str((p.get("timer4_v2_1") or {}).get("status") or "") for p in parts]
        t4_ok = all(s in ("TIMER4_OK", "TIMER4_OK_SHIFTED") for s in t4_statuses)
        t4_str = ",".join(sorted(set(t4_statuses)))
        kn_ok = all((p.get("d1_knots") or {}).get("status") == "D1_KNOTS" for p in parts)
        v22_ik_ok = all((p.get("realtime_v2_1") or {}).get("status") == "CHAY_DUOC" for p in parts)
        b1_z_max = max(float(((p.get("accuracy_b1_part") or {}).get("z_mm") or {}).get("max", 0.0)) for p in parts)
        ff_ok = all(bool((p.get("full_file_z_min") or {}).get("passes_z_safety_gate", True)) for p in parts)
        t_v22 = round(sum(float((p.get("realtime_v2_1") or {}).get("t_viet_s") or 0.0) for p in parts), 2)
    else:
        arrays_rc = [captured[-1][1]]
        max_segs = int(((rob.get("timer4_v2_1") or {}).get("arduino") or {}).get("segments")
                       or (rob.get("realtime_v2_1") or {}).get("segments") or 0)
        t4_str = str((rob.get("timer4_v2_1") or {}).get("status") or "")
        t4_ok = t4_str in ("TIMER4_OK", "TIMER4_OK_SHIFTED")
        kn_ok = (rob.get("d1_knots") or {}).get("status") == "D1_KNOTS"
        v22_ik_ok = (rob.get("realtime_v2_1") or {}).get("status") == "CHAY_DUOC"
        b1_z_max = float(((fea.get("accuracy_b1") or {}).get("z_mm") or {}).get("max", 0.0))
        ff_ok = bool((fea.get("full_file_z_min") or {}).get("passes_z_safety_gate", True))
        t_v22 = round(float((rob.get("realtime_v2_1") or {}).get("t_viet_s") or 0.0), 2)

    b3x = fea.get("accuracy_b3x") or {}
    zc = rob.get("local_z_cap") or {}
    metrics = {
        "d1_step_mm": rob.get("d1_step_mm"),
        "max_segs": max_segs,
        "timer4_status": t4_str,
        "timer4_ok": t4_ok,
        "d1_knots_ok": kn_ok,
        "v22_ik_ok": v22_ik_ok,
        "b1_z_max_mm": round(b1_z_max, 4),
        "ff_z_ok": ff_ok,
        "b3x_p95_deg": b3x.get("p95"),
        "b3x_max_deg": b3x.get("max"),
        "dung_2c": bool(zc.get("applied", False)),
        "t_viet_v22_s": t_v22,
    }
    return metrics, [(f"part_{i}", arr) for i, arr in enumerate(arrays_rc)]


def _geometry_tilt_and_joint_margin(qd) -> Tuple[float, float]:
    gc_mod._load_xu_ly_anh_modules("V42.5")
    import core.feasibility as fea5_mod  # type: ignore

    _, ts_gd = gc_mod._load_giao_dien_ik()
    q_min = np.asarray(ts_gd.Q_MIN_DO, dtype=np.float64)
    q_max = np.asarray(ts_gd.Q_MAX_DO, dtype=np.float64)
    on_b = np.asarray(qd.but_xuong, dtype=bool)
    tilts = fea5_mod._tilt_deg_from_rpy(qd.rpy_deg[on_b] if on_b.any() else qd.rpy_deg)
    max_tilt = round(float(np.max(tilts)), 2)
    if qd.q_deg is None:
        return max_tilt, -999.0
    margin = round(float(np.min(np.minimum(qd.q_deg - q_min[None, :], q_max[None, :] - qd.q_deg))), 2)
    return max_tilt, margin


def _fit_timing_metrics(qd, v_rps: float, a_rps2: float, dt_s: float) -> Dict[str, Any]:
    tr = dk_mod._load_giao_dien_modules()["trajectory"]
    sc = np.asarray(dk_mod.SCALES_STEP_PER_DEG, dtype=np.float64)
    src = np.column_stack([qd.t_s - qd.t_s[0], qd.q_deg])
    rates, accels = tr.motor_limits_to_steps(float(v_rps), float(a_rps2))
    out: Dict[str, Any] = {"d2_s": None, "n_segments": None, "status": "ERROR", "error": ""}
    try:
        pp, segs = tr.fit_timing(
            src,
            sc,
            interval_us=int(round(float(dt_s) * 1_000_000)),
            max_rate=rates,
            max_accel=accels,
        )
        pp_arr = np.asarray(pp, dtype=np.float64)
        pf = tr.preflight_check_batch(pp_arr, sc, max_rate=rates, max_accel=accels)
        out.update(
            {
                "d2_s": round(float(pp_arr[-1, 0]), 4),
                "n_segments": int(len(segs)),
                "status": "OK" if pf.get("is_valid") else "PREFLIGHT_FAILED",
                "error": "",
            }
        )
    except Exception as exc:  # ghi trung thuc loi (vd H o V42.4)
        out["error"] = f"{type(exc).__name__}: {exc}"
    return out


def _lap_lich_gd_bai(qd) -> Tuple[Any, float]:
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


def run_34() -> Dict[str, Any]:
    chars = [r["ky_tu"] for r in csv.DictReader(K34_CSV.open("r", encoding="utf-8-sig"))]
    assert len(chars) == 34

    fields: List[str] = [
        "ky_tu", "A_rps2", "V_rps", "dt_s",
        "d2_V424_s", "status_V424", "err_V424",
        "d2_V425_goc_s", "status_V425_goc", "err_V425_goc",
    ]
    for mode in CHE_DO_UNG_VIEN:
        fields.extend([
            f"d2_{mode}_s",
            f"n_segments_{mode}",
            f"preflight_{mode}",
            f"error_{mode}",
            f"ratio_{mode}_vs_V424",
            f"ratio_{mode}_vs_V425",
            f"sha_sau_{mode}",
            f"hinh_hoc_trung_{mode}",
        ])
    fields.extend([
        "sha_hinh_hoc_truoc",
        "B3x_p95_deg", "B3x_max_deg", "dung_2c",
        "B1_Z_max_mm", "ff_z_ok", "max_tilt_deg", "joint_min_margin_deg",
        "timer4_status", "v22_segs", "gd_ik_status", "cong_c6_dat",
    ])

    rows: List[Dict[str, Any]] = []
    t0 = time.perf_counter()
    for idx, ch in enumerate(chars, 1):
        _clear_xla_caches()
        qd4 = tao_quy_dao(ch, co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.4", "che_do_dinh_thoi_v425": "tat"})
        qd5 = tao_quy_dao(ch, co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.5", "che_do_dinh_thoi_v425": "tat"})
        sha_truoc = sha256_hinh_hoc(qd5.xyz_mm, qd5.rpy_deg, qd5.q_deg, qd5.but_xuong)
        max_tilt, j_margin = _geometry_tilt_and_joint_margin(qd5)
        gate, _ = _compose_v425_gate_metrics(ch, 40.0, gap_mm=8.0, line_gap_mm=15.0)
        b3x_max = gate["b3x_max_deg"]
        cong_c6_dat = bool(
            b3x_max is not None
            and float(b3x_max) <= 1.0 + 1e-9
            and not gate["dung_2c"]
            and float(gate["b1_z_max_mm"]) <= 1.60 + 1e-9
            and gate["ff_z_ok"]
            and max_tilt <= 45.0 + 1e-9
            and j_margin > 0.0
            and gate["timer4_ok"]
            and int(gate["max_segs"]) <= 29000
            and gate["v22_ik_ok"]
            and qd5.meta["ik"]["ok"]
            and int(qd5.meta["ik"]["jump_count"]) == 0
        )

        qd_cands = {}
        sha_cands = {}
        for mode in CHE_DO_UNG_VIEN:
            qd_m = ap_dung_dinh_thoi_quydao(
                qd5,
                che_do=mode,
                ref_qd=(qd4 if mode == "mapped_V424_time_by_arc" else None),
            )
            sha_m = sha256_hinh_hoc(qd_m.xyz_mm, qd_m.rpy_deg, qd_m.q_deg, qd_m.but_xuong)
            assert sha_m == sha_truoc, f"Lech SHA hinh hoc o {ch}/{mode}"
            qd_cands[mode] = qd_m
            sha_cands[mode] = sha_m

        # Doi chieu ngau nhien qua API tao_quy_dao cho chu A va H voi mapped_V424_time_by_arc
        if ch in ("A", "H"):
            qd_api = tao_quy_dao(
                ch,
                co_chu_mm=40.0,
                cfg={"phien_ban_xu_ly_anh": "V42.5", "che_do_dinh_thoi_v425": "mapped_V424_time_by_arc"},
            )
            assert np.allclose(qd_api.t_s, qd_cands["mapped_V424_time_by_arc"].t_s, atol=1e-12)
            assert sha256_hinh_hoc(qd_api.xyz_mm, qd_api.rpy_deg, qd_api.q_deg, qd_api.but_xuong) == sha_truoc

        for accel in (50.0, 10.0):
            r4 = _fit_timing_metrics(qd4, 50.0, accel, 0.02)
            r5 = _fit_timing_metrics(qd5, 50.0, accel, 0.02)
            row: Dict[str, Any] = {
                "ky_tu": ch,
                "A_rps2": accel,
                "V_rps": 50.0,
                "dt_s": 0.02,
                "d2_V424_s": r4["d2_s"],
                "status_V424": r4["status"],
                "err_V424": r4["error"],
                "d2_V425_goc_s": r5["d2_s"],
                "status_V425_goc": r5["status"],
                "err_V425_goc": r5["error"],
                "sha_hinh_hoc_truoc": sha_truoc,
                "B3x_p95_deg": gate["b3x_p95_deg"],
                "B3x_max_deg": gate["b3x_max_deg"],
                "dung_2c": gate["dung_2c"],
                "B1_Z_max_mm": gate["b1_z_max_mm"],
                "ff_z_ok": gate["ff_z_ok"],
                "max_tilt_deg": max_tilt,
                "joint_min_margin_deg": j_margin,
                "timer4_status": gate["timer4_status"],
                "v22_segs": gate["max_segs"],
                "gd_ik_status": qd5.meta["ik"]["status"],
                "cong_c6_dat": cong_c6_dat,
            }
            for mode in CHE_DO_UNG_VIEN:
                rm = _fit_timing_metrics(qd_cands[mode], 50.0, accel, 0.02)
                d2_m = rm["d2_s"]
                d2_4 = r4["d2_s"]
                d2_5 = r5["d2_s"]
                row[f"d2_{mode}_s"] = d2_m
                row[f"n_segments_{mode}"] = rm["n_segments"]
                row[f"preflight_{mode}"] = rm["status"]
                row[f"error_{mode}"] = rm["error"]
                row[f"ratio_{mode}_vs_V424"] = round(d2_m / d2_4, 4) if (d2_m and d2_4) else None
                row[f"ratio_{mode}_vs_V425"] = round(d2_m / d2_5, 4) if (d2_m and d2_5) else None
                row[f"sha_sau_{mode}"] = sha_cands[mode]
                row[f"hinh_hoc_trung_{mode}"] = sha_cands[mode] == sha_truoc
            rows.append(row)

        r50 = rows[-2]
        print(
            f"[34] {idx:2d}/34 {ch} | C6={cong_c6_dat} B3x={gate['b3x_max_deg']} | "
            f"50/50 d2: V424={r50['d2_V424_s']} V425={r50['d2_V425_goc_s']} "
            f"map={r50['d2_mapped_V424_time_by_arc_s']}({r50['preflight_mapped_V424_time_by_arc']}) "
            f"uni={r50['d2_uniform_knots_s']} xyz={r50['d2_XYZ_arc_s']} jinf={r50['d2_joint_Linf_STEP_s']}",
            flush=True,
        )

    OUT_34_CSV.parent.mkdir(parents=True, exist_ok=True)
    with OUT_34_CSV.open("w", encoding="utf-8-sig", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)

    summary = _summarize_34(rows)
    summary["wall_s"] = round(time.perf_counter() - t0, 2)
    OUT_SUMMARY_JSON.parent.mkdir(parents=True, exist_ok=True)
    OUT_SUMMARY_JSON.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"[34] Hoan tat 68 dong -> {OUT_34_CSV} ({summary['wall_s']}s)", flush=True)
    return summary


def _summarize_34(rows: List[Dict[str, Any]]) -> Dict[str, Any]:
    out: Dict[str, Any] = {"c6_passed": sum(1 for r in rows if r["A_rps2"] == 50.0 and r["cong_c6_dat"]), "by_accel": {}}
    for accel in (50.0, 10.0):
        sub = [r for r in rows if float(r["A_rps2"]) == accel]
        acc_key = f"50/{int(accel)}"
        stats: Dict[str, Any] = {}
        configs = [
            ("V424", "d2_V424_s", "status_V424"),
            ("V425_goc", "d2_V425_goc_s", "status_V425_goc"),
        ] + [(m, f"d2_{m}_s", f"preflight_{m}") for m in CHE_DO_UNG_VIEN]
        for label, d2_k, st_k in configs:
            ok_rows = [r for r in sub if r[st_k] == "OK" and r[d2_k] is not None]
            bad_chars = [r["ky_tu"] for r in sub if r[st_k] != "OK"]
            # Tong chung tren 33 ky tu co V424 hop le (loai H de so cong bang) va tren tap OK rieng
            ok_no_h = [r for r in ok_rows if r["ky_tu"] != "H"]
            stats[label] = {
                "ok_count": len(ok_rows),
                "bad_chars": bad_chars,
                "sum_d2_ok_s": round(sum(float(r[d2_k]) for r in ok_rows), 2),
                "sum_d2_33_noH_s": round(sum(float(r[d2_k]) for r in ok_no_h), 2),
            }
        out["by_accel"][acc_key] = stats
    return out


def run_12(
    candidates: Sequence[str],
    only_ids: Optional[Sequence[str]] = None,
    resume: bool = False,
) -> List[Dict[str, Any]]:
    fields = [
        "che_do_dinh_thoi", "hybrid_w_ref_step_per_s", "id", "chuoi", "co_chu_mm", "so_phan", "d1_step_mm",
        "max_segs_phan", "timer4_all_ok", "d1_knots_all_ok",
        "b1_z_max_mm", "ff_z_all_ok", "max_tilt_deg", "joint_min_margin_deg",
        "b3x_p95_deg", "b3x_max_deg", "dung_2c",
        "v22_ik_all_ok", "gd_ik_status", "gd_ik_loi", "gd_ik_nhay",
        "khop_excel_max_xyz_mm", "khop_excel_max_rpy_deg",
        "sha_hinh_hoc_truoc", "sha_hinh_hoc_sau", "hinh_hoc_trung", "pearson_nhip_viet",
        "t_viet_v22_V425_s", "dt_gd_s",
        "t_viet_gd_V424_s", "t_viet_gd_V425_goc_s", "t_viet_gd_V425_dtl_s",
        "delta_t_dtl_vs_V424_pct", "delta_t_dtl_vs_V425_pct",
        "gioi_han_v_a_ok", "err_lap_lich", "dat_moi_cong",
    ]
    ref_12_csv = TOOL_ROOT / "ket_qua" / "C6_kiem_12_bai_V425.csv"
    ref_map: Dict[str, Dict[str, str]] = {}
    if ref_12_csv.is_file():
        for rr in csv.DictReader(ref_12_csv.open("r", encoding="utf-8-sig")):
            ref_map[rr["id"]] = rr

    all_rows: List[Dict[str, Any]] = []
    t0 = time.perf_counter()
    need_v424 = any(c == "mapped_V424_time_by_arc" for c in candidates)
    only_set = {str(x).strip().upper() for x in only_ids} if only_ids else None
    existing_keys: set[Tuple[str, str]] = set()
    file_exists_nonempty = resume and OUT_12_CSV.is_file() and OUT_12_CSV.stat().st_size > 0
    if file_exists_nonempty:
        for er in csv.DictReader(OUT_12_CSV.open("r", encoding="utf-8-sig")):
            existing_keys.add((er["che_do_dinh_thoi"], er["id"]))

    OUT_12_CSV.parent.mkdir(parents=True, exist_ok=True)
    open_mode = "a" if file_exists_nonempty else "w"
    with OUT_12_CSV.open(open_mode, encoding="utf-8-sig", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fields)
        if not file_exists_nonempty:
            writer.writeheader()
            fh.flush()

        for bid, text, h_mm in BAI_CHUAN_12:
            if only_set is not None and bid.upper() not in only_set:
                continue
            pending_cands = [c for c in candidates if (c, bid) not in existing_keys]
            if not pending_cands:
                continue
            _clear_xla_caches()
            rr = ref_map.get(bid)
            qd5 = tao_quy_dao(
                text,
                co_chu_mm=float(h_mm),
                khoang_chu=8.0,
                khoang_dong=15.0,
                cfg={"phien_ban_xu_ly_anh": "V42.5", "che_do_dinh_thoi_v425": "tat"},
            )
            if rr and rr.get("b3x_max_deg"):
                gate = {
                    "d1_step_mm": float(rr["d1_step_mm"]),
                    "max_segs": int(rr["max_segs_phan"]),
                    "timer4_ok": rr["timer4_all_ok"] == "True",
                    "d1_knots_ok": rr["d1_knots_all_ok"] == "True",
                    "b1_z_max_mm": float(rr["b1_z_max_mm"]),
                    "ff_z_ok": rr["ff_z_all_ok"] == "True",
                    "b3x_p95_deg": float(rr["b3x_p95_deg"]),
                    "b3x_max_deg": float(rr["b3x_max_deg"]),
                    "dung_2c": rr["dung_2c"] == "True",
                    "v22_ik_ok": rr["v22_ik_all_ok"] == "True",
                    "t_viet_v22_s": float(rr["t_viet_v22_V425_s"]),
                }
                err_xyz = float(rr["khop_excel_max_xyz_mm"])
                err_rpy = float(rr["khop_excel_max_rpy_deg"])
            else:
                gate, arrays_rc = _compose_v425_gate_metrics(text, h_mm, gap_mm=8.0, line_gap_mm=15.0)
                arrays_qd5 = qd5.tach_cac_phan()
                if len(arrays_rc) == len(arrays_qd5) and all(a.shape == b.shape for (_, a), b in zip(arrays_rc, arrays_qd5)):
                    err_xyz = max(float(np.max(np.abs(a[:, :3] - b[:, :3]))) for (_, a), b in zip(arrays_rc, arrays_qd5))
                    err_rpy = max(float(np.max(np.abs(a[:, 3:6] - b[:, 3:6]))) for (_, a), b in zip(arrays_rc, arrays_qd5))
                else:
                    err_xyz, err_rpy = float("inf"), float("inf")
                del arrays_rc, arrays_qd5

            qd4 = (
                tao_quy_dao(
                    text,
                    co_chu_mm=float(h_mm),
                    khoang_chu=8.0,
                    khoang_dong=15.0,
                    cfg={"phien_ban_xu_ly_anh": "V42.4", "che_do_dinh_thoi_v425": "tat"},
                )
                if need_v424
                else None
            )

            max_tilt, j_margin = _geometry_tilt_and_joint_margin(qd5)
            sha_truoc = sha256_hinh_hoc(qd5.xyz_mm, qd5.rpy_deg, qd5.q_deg, qd5.but_xuong)
            so_phan = len(qd5.meta.get("parts") or []) or 1
            if rr and rr.get("t_viet_gd_V424_s"):
                t4 = round(float(rr["t_viet_gd_V424_s"]), 2)
                t5 = round(float(rr["t_viet_gd_V425_s"]), 2)
            else:
                qd4_tmp = qd4 or tao_quy_dao(
                    text, co_chu_mm=float(h_mm), khoang_chu=8.0, khoang_dong=15.0,
                    cfg={"phien_ban_xu_ly_anh": "V42.4", "che_do_dinh_thoi_v425": "tat"},
                )
                kh4, _ = _lap_lich_gd_bai(qd4_tmp)
                kh5, _ = _lap_lich_gd_bai(qd5)
                t4 = round(float(kh4.thoi_gian_viet_s), 2) if kh4.ok else None
                t5 = round(float(kh5.thoi_gian_viet_s), 2) if kh5.ok else None
                del kh4, kh5, qd4_tmp

            for cand in pending_cands:
                qd_dtl = ap_dung_dinh_thoi_quydao(
                    qd5,
                    che_do=cand,
                    ref_qd=(qd4 if cand == "mapped_V424_time_by_arc" else None),
                )
                if bid == "B12":
                    qd_api = tao_quy_dao(
                        text,
                        co_chu_mm=float(h_mm),
                        khoang_chu=8.0,
                        khoang_dong=15.0,
                        cfg={"phien_ban_xu_ly_anh": "V42.5", "che_do_dinh_thoi_v425": cand},
                    )
                    assert np.allclose(qd_api.t_s, qd_dtl.t_s, atol=1e-12)
                    del qd_api

                sha_sau = sha256_hinh_hoc(qd_dtl.xyz_mm, qd_dtl.rpy_deg, qd_dtl.q_deg, qd_dtl.but_xuong)
                hinh_hoc_trung = (sha_sau == sha_truoc)
                kh_dtl, dt_gd = _lap_lich_gd_bai(qd_dtl)
                t_dtl = round(float(kh_dtl.thoi_gian_viet_s), 2) if kh_dtl.ok else None
                ik = qd_dtl.meta["ik"]
                b3x_max = gate["b3x_max_deg"]
                dat_moi = bool(
                    hinh_hoc_trung
                    and gate["timer4_ok"]
                    and gate["d1_knots_ok"]
                    and int(gate["max_segs"]) <= 29000
                    and float(gate["b1_z_max_mm"]) <= 1.60 + 1e-9
                    and gate["ff_z_ok"]
                    and max_tilt <= 45.0 + 1e-9
                    and j_margin > 0.0
                    and kh_dtl.ok
                    and b3x_max is not None
                    and float(b3x_max) <= 1.0 + 1e-9
                    and not gate["dung_2c"]
                    and gate["v22_ik_ok"]
                    and ik["ok"]
                    and int(ik["jump_count"]) == 0
                    and err_xyz <= 1e-6
                    and err_rpy <= 1e-6
                )
                dt_info = qd_dtl.meta.get("dinh_thoi_v425") or {}
                pr_val = dt_info.get("pearson_nhip_viet")
                row = {
                    "che_do_dinh_thoi": cand,
                    "hybrid_w_ref_step_per_s": dt_info.get("hybrid_w_ref_step_per_s"),
                    "id": bid,
                    "chuoi": text,
                    "co_chu_mm": h_mm,
                    "so_phan": so_phan,
                    "d1_step_mm": gate["d1_step_mm"],
                    "max_segs_phan": gate["max_segs"],
                    "timer4_all_ok": gate["timer4_ok"],
                    "d1_knots_all_ok": gate["d1_knots_ok"],
                    "b1_z_max_mm": gate["b1_z_max_mm"],
                    "ff_z_all_ok": gate["ff_z_ok"],
                    "max_tilt_deg": max_tilt,
                    "joint_min_margin_deg": j_margin,
                    "b3x_p95_deg": gate["b3x_p95_deg"],
                    "b3x_max_deg": gate["b3x_max_deg"],
                    "dung_2c": gate["dung_2c"],
                    "v22_ik_all_ok": gate["v22_ik_ok"],
                    "gd_ik_status": ik["status"],
                    "gd_ik_loi": ik["failed_count"],
                    "gd_ik_nhay": ik["jump_count"],
                    "khop_excel_max_xyz_mm": f"{err_xyz:.2e}",
                    "khop_excel_max_rpy_deg": f"{err_rpy:.2e}",
                    "sha_hinh_hoc_truoc": sha_truoc,
                    "sha_hinh_hoc_sau": sha_sau,
                    "hinh_hoc_trung": hinh_hoc_trung,
                    "pearson_nhip_viet": round(float(pr_val), 4) if pr_val is not None else None,
                    "t_viet_v22_V425_s": gate["t_viet_v22_s"],
                    "dt_gd_s": dt_gd if kh_dtl.ok else None,
                    "t_viet_gd_V424_s": t4,
                    "t_viet_gd_V425_goc_s": t5,
                    "t_viet_gd_V425_dtl_s": t_dtl,
                    "delta_t_dtl_vs_V424_pct": round((t_dtl - t4) / t4 * 100.0, 2) if (t_dtl is not None and t4) else None,
                    "delta_t_dtl_vs_V425_pct": round((t_dtl - t5) / t5 * 100.0, 2) if (t_dtl is not None and t5) else None,
                    "gioi_han_v_a_ok": bool(kh_dtl.ok),
                    "err_lap_lich": "; ".join(kh_dtl.issues) if not kh_dtl.ok else "",
                    "dat_moi_cong": dat_moi,
                }
                all_rows.append(row)
                writer.writerow(row)
                fh.flush()
                print(
                    f"[12-{cand:22s}] {bid:3s} | dat={dat_moi} va={kh_dtl.ok}(dt={row['dt_gd_s']}) "
                    f"t4={t4} t5={t5} dtl={t_dtl} ({row['delta_t_dtl_vs_V425_pct']}% vs V425)",
                    flush=True,
                )
                del qd_dtl, kh_dtl
                gc.collect()

            del qd5, qd4
            _clear_xla_caches()
            gc.collect()

    print(f"[12] Hoan tat {len(all_rows)} dong -> {OUT_12_CSV} ({time.perf_counter() - t0:.2f}s)", flush=True)
    return all_rows


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=["34", "12", "all"], default="all")
    parser.add_argument("--candidates12", nargs="+", default=["uniform_knots", "hybrid"])
    parser.add_argument("--only-ids", nargs="*", default=None)
    parser.add_argument("--resume", action="store_true")
    args = parser.parse_args()

    if args.mode in ("34", "all"):
        run_34()
    if args.mode in ("12", "all"):
        run_12(args.candidates12, only_ids=args.only_ids, resume=args.resume)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
