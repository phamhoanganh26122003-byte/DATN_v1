"""Kiểm tra chéo C6 (AG): đo IoU thật cho 34 ký tự (V42.4 vs V42.5) và giải nghĩa V425_d1_step_mm=0.

Chạy:
    python E:/GitHub/DATN_v1/TOOL_TICH_HOP/scripts/kiem_cheo_c6_iou_ag.py
Xuất:
    E:/GitHub/DATN_v1/TOOL_TICH_HOP/ket_qua/C6_kiem_cheo_AG.csv
"""
from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"

import sys

sys.dont_write_bytecode = True

import argparse
import csv
import gc
import hashlib
import json
from pathlib import Path
import tempfile
import time
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

SCRIPT_PATH = Path(__file__).resolve()
TOOL_ROOT = SCRIPT_PATH.parents[1]
REPO_ROOT = TOOL_ROOT.parent
V424_ROOT = REPO_ROOT / "xu_ly_anh" / "GOI_THU_PHAP_V42_4_20261213" / "HE_THONG" / "CHUONG_TRINH"
V425_ROOT = TOOL_ROOT / "xu_ly_anh_v425"
ROBOT_V22_DIR = REPO_ROOT / "xu_ly_anh" / "GOI_THU_PHAP_V42_4_20261213" / "HE_THONG" / "ROBOT_V2_2"
TOOL_CACHE_DIR = TOOL_ROOT / ".cache_chu"
C6_CSV = TOOL_ROOT / "ket_qua" / "C6_K34_truoc_sau.csv"
OUT_CSV = TOOL_ROOT / "ket_qua" / "C6_kiem_cheo_AG.csv"


def _load_core(root: Path) -> Dict[str, Any]:
    for k in [name for name in list(sys.modules) if name == "core" or name.startswith("core.")]:
        sys.modules.pop(k, None)
    for p in (V424_ROOT, V425_ROOT):
        ps = str(p)
        while ps in sys.path:
            sys.path.remove(ps)
    sys.path.insert(0, str(root))

    import core.accuracy_audit as aa  # type: ignore
    import core.d1_preview as d1p  # type: ignore
    import core.expressive_path as ep  # type: ignore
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
    return dict(rc=rc, rde=rde, d1p=d1p, ep=ep, aa=aa, vp=vp)


def _load_cfg(mods: Dict[str, Any], root: Path) -> Dict[str, Any]:
    cfg = dict(mods["rde"].DEFAULTS)
    raw_cfg = json.loads((root / "configs" / "tool_config.json").read_text("utf-8"))["robot_d1_export"]
    cfg.update(raw_cfg)
    cfg.update(
        v21_dir=str(ROBOT_V22_DIR),
        planner_dir=str(ROBOT_V22_DIR),
        letter_data_root=str(V424_ROOT),
        letter_disk_cache=True,
    )
    return cfg


def _measure_single(
    mods: Dict[str, Any],
    root: Path,
    cfg: Dict[str, Any],
    ch: str,
) -> Dict[str, Any]:
    rc, rde, d1p, ep, vp = mods["rc"], mods["rde"], mods["d1p"], mods["ep"], mods["vp"]
    vp._PLAN_CACHE.clear()
    vp._IK_CACHE.clear()

    cap: Dict[str, Any] = {}
    orig_write = rc.write_v21_excel

    def _hook_write(path, data, notes=None, feasibility_rows=None):
        cap["exported"] = np.asarray(data, dtype=np.float64).copy()
        return Path(path)

    rc.write_v21_excel = _hook_write
    try:
        with tempfile.TemporaryDirectory() as td:
            man = rc.compose_text(
                root,
                ch,
                config=cfg,
                layout={"letter_height_mm": 40.0, "sheet": "A4", "sheet_orientation": "landscape"},
                check_ik=True,
                out_dir=Path(td),
            )
    finally:
        rc.write_v21_excel = orig_write

    rob = man["robot"]
    fea = rob["feasibility"]
    ex = cap["exported"]
    cfg_used = dict(man.get("config") or cfg)
    t_rp = rob["T_robot_paper"]

    # Chạy d1_preview để lấy đường robot FK thực tế sau spline v2_1 + tính IoU thật trên D["ink_mask"]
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

    # Đo bước dây cung thực tế giữa các nút chạm giấy liên tiếp trong exported_rows
    z_surf = rde.paper_plane_z_at(ex[:, 0], ex[:, 1], cfg_used) + rde.effective_z_offset_mm(cfg_used)
    on_e = ex[:, 2] < (z_surf - 0.05)
    both_on = on_e[:-1] & on_e[1:]
    chords = np.linalg.norm(np.diff(ex[:, :3], axis=0), axis=1)[both_on]
    b_min = round(float(np.min(chords)), 3) if len(chords) else 0.0
    b_p50 = round(float(np.percentile(chords, 50)), 3) if len(chords) else 0.0
    b_max = round(float(np.max(chords)), 3) if len(chords) else 0.0

    zc = fea.get("local_z_cap") or {}
    mixed = zc.get("mixed_d1") or {}
    b345 = fea.get("accuracy_b345") or {}
    b3x = fea.get("accuracy_b3x") or {}
    b1 = fea.get("accuracy_b1") or {}

    return {
        "d1_step_cfg_mm": float(rob.get("d1_step_mm", 0.0)),
        "so_nut_d1": int(len(ex)),
        "mixed_d1_used": bool(mixed) or abs(float(rob.get("d1_step_mm", 0.0))) <= 1e-9,
        "inserted_knots": int(mixed.get("inserted_knots", 0) or 0),
        "buoc_thuc_min_mm": b_min,
        "buoc_thuc_p50_mm": b_p50,
        "buoc_thuc_max_mm": b_max,
        "b3x_p95_deg": b3x.get("p95"),
        "b3x_max_deg": b3x.get("max"),
        "b1_z_max_mm": (b1.get("z_mm") or {}).get("max"),
        "iou_robot_fk": float(sc_robot["iou"]),
        "wmae_robot_mm": float(sc_robot.get("width_mae_mm", np.nan)),
        "iou_b5_tham_chieu": b345.get("b5_iou_mean"),
    }


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--resume", action="store_true", help="Bỏ qua các ký tự đã có trong OUT_CSV")
    args = parser.parse_args(argv)

    rows_in = list(csv.DictReader(C6_CSV.open("r", encoding="utf-8-sig")))
    done_chars = set()
    existing_rows: List[Dict[str, Any]] = []
    if args.resume and OUT_CSV.is_file():
        existing_rows = list(csv.DictReader(OUT_CSV.open("r", encoding="utf-8-sig")))
        done_chars = {r["ky_tu"] for r in existing_rows}

    fields = [
        "ky_tu",
        "token",
        "B3x_max_V424_deg",
        "B3x_max_V425_deg",
        "B1_z_max_V425_mm",
        "IoU_V424_robot_FK",
        "IoU_V425_robot_FK",
        "delta_IoU_robot",
        "IoU_V424_b5_ref",
        "IoU_V425_b5_ref",
        "V425_d1_step_mm",
        "V425_mixed_d1_used",
        "V425_so_nut_chen_cuc_bo",
        "V425_buoc_thuc_min_mm",
        "V425_buoc_thuc_p50_mm",
        "V425_buoc_thuc_max_mm",
        "giai_nghia_V425_d1_step_mm",
    ]

    OUT_CSV.parent.mkdir(parents=True, exist_ok=True)
    mode_open = "a" if (args.resume and existing_rows) else "w"
    t0 = time.perf_counter()

    # Tách làm 2 pha (toàn bộ V42.4 rồi toàn bộ V42.5) để không bị import đụng namespace sys.modules['core']
    pending = [r for r in rows_in if r["ky_tu"] not in done_chars]
    if not pending:
        print(f"Đã đủ {len(existing_rows)}/34 ký tự trong {OUT_CSV}")
        return 0

    print(f"[1/2] Đo V42.4 cho {len(pending)} ký tự...", flush=True)
    mods4 = _load_core(V424_ROOT)
    cfg4 = _load_cfg(mods4, V424_ROOT)
    res4_map: Dict[str, Dict[str, Any]] = {}
    for idx, r in enumerate(pending, 1):
        ch = r["ky_tu"]
        res4_map[ch] = _measure_single(mods4, V424_ROOT, cfg4, ch)
        print(
            f"  V42.4 [{idx:02d}/{len(pending)}] {ch}: B3x_max={res4_map[ch]['b3x_max_deg']}° | "
            f"IoU_FK={res4_map[ch]['iou_robot_fk']:.4f} | IoU_B5={res4_map[ch]['iou_b5_tham_chieu']}",
            flush=True,
        )
        gc.collect()

    print(f"[2/2] Đo V42.5 cho {len(pending)} ký tự...", flush=True)
    mods5 = _load_core(V425_ROOT)
    cfg5 = _load_cfg(mods5, V425_ROOT)

    with OUT_CSV.open(mode_open, encoding="utf-8-sig", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fields)
        if mode_open == "w":
            writer.writeheader()
        for idx, r in enumerate(pending, 1):
            ch = r["ky_tu"]
            m4 = res4_map[ch]
            m5 = _measure_single(mods5, V425_ROOT, cfg5, ch)
            if m5["mixed_d1_used"]:
                note = (
                    f"d1_step_mm=0.0 là cờ bước hỗn hợp mixed_d1 (robot_compose.py L2554): "
                    f"giữ nền 3.0 mm và chèn cục bộ {m5['inserted_knots']} nút ở vùng cần an toàn Z "
                    f"(bước thực min={m5['buoc_thuc_min_mm']} / p50={m5['buoc_thuc_p50_mm']} / max={m5['buoc_thuc_max_mm']} mm)."
                )
            else:
                note = (
                    f"Bước đều chuẩn {m5['d1_step_cfg_mm']} mm, không cần chèn cục bộ "
                    f"(bước thực p50={m5['buoc_thuc_p50_mm']} mm)."
                )

            row_out = {
                "ky_tu": ch,
                "token": r["token"],
                "B3x_max_V424_deg": m4["b3x_max_deg"],
                "B3x_max_V425_deg": m5["b3x_max_deg"],
                "B1_z_max_V425_mm": m5["b1_z_max_mm"],
                "IoU_V424_robot_FK": round(m4["iou_robot_fk"], 4),
                "IoU_V425_robot_FK": round(m5["iou_robot_fk"], 4),
                "delta_IoU_robot": round(m5["iou_robot_fk"] - m4["iou_robot_fk"], 4),
                "IoU_V424_b5_ref": m4["iou_b5_tham_chieu"],
                "IoU_V425_b5_ref": m5["iou_b5_tham_chieu"],
                "V425_d1_step_mm": m5["d1_step_cfg_mm"],
                "V425_mixed_d1_used": m5["mixed_d1_used"],
                "V425_so_nut_chen_cuc_bo": m5["inserted_knots"],
                "V425_buoc_thuc_min_mm": m5["buoc_thuc_min_mm"],
                "V425_buoc_thuc_p50_mm": m5["buoc_thuc_p50_mm"],
                "V425_buoc_thuc_max_mm": m5["buoc_thuc_max_mm"],
                "giai_nghia_V425_d1_step_mm": note,
            }
            writer.writerow(row_out)
            fh.flush()
            print(
                f"  V42.5 [{idx:02d}/{len(pending)}] {ch}: B3x={m5['b3x_max_deg']}° Z={m5['b1_z_max_mm']} | "
                f"IoU_FK={row_out['IoU_V424_robot_FK']:.4f}->{row_out['IoU_V425_robot_FK']:.4f} "
                f"(d={row_out['delta_IoU_robot']:+.4f}) | d1={m5['d1_step_cfg_mm']} chen={m5['inserted_knots']} "
                f"({m5['buoc_thuc_min_mm']}..{m5['buoc_thuc_max_mm']} mm)",
                flush=True,
            )
            gc.collect()

    print(f"Hoàn tất {OUT_CSV} trong {time.perf_counter() - t0:.1f}s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
