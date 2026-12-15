"""Xuất và kiểm chứng bộ Excel 34 ký tự cỡ chữ thường a = 60 mm theo tỉ lệ QĐ 31/2002.

Đọc cấu trúc & danh sách từ `E:\\file_excel_bang_chu.zip` (CHỈ ĐỌC, KHÔNG sửa file mẫu),
kiểm tra đủ mọi cổng (C6, đồng dạng, IK, tầm với, tilt, chiều cao, khe hở >= 0.3u,
đọc ngược <= 1e-6 mm) trước khi xuất file `.xlsx`, ảnh xem trước lưới ô li PNG,
`BAO_CAO_KIEM.csv` và đóng gói `.zip`.
"""
from __future__ import annotations

import argparse
import csv
import gc
import hashlib
import io
import os
from pathlib import Path
import shutil
import sys
import tempfile
import zipfile
from typing import Any, Dict, List, Optional, Tuple

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")
sys.dont_write_bytecode = True

import matplotlib.pyplot as plt
import numpy as np
import openpyxl
from openpyxl.styles import Font, PatternFill

TOOL_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = TOOL_ROOT.parent
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop import ghep_chu as gc_mod  # noqa: E402
from tich_hop.quy_dao import EXCEL_HEADER, QuyDao  # noqa: E402
from tich_hop.ti_le_chu_viet import (  # noqa: E402
    _robot_to_reading_canon,
    bo_cuc_va_ghep_ti_le,
    doc_cau_hinh_ti_le_chu_viet,
    lay_dau_thanh_chuan,
    lay_he_so_chu_cao_u,
    lay_ky_tu_chuan,
    tao_quy_dao_dau_thanh_doc_lap,
    tao_quy_dao_ti_le_chu_viet,
)

SAMPLE_ZIP_DEFAULT = Path(r"E:\file_excel_bang_chu.zip")
EXPECTED_V424_SHA1 = {
    "core/v42_noi_thang.py": "4a0f708c",
    "core/v42_diem_sach.py": "7466cf47",
    "core/expressive_path.py": "88a9910b",
    "core/robot_compose.py": "7c91eb67",
    "configs/tool_config.json": "482371e9",
}


def _verify_v424_sha1() -> None:
    root = gc_mod.XU_LY_ANH_V424_ROOT
    for rel, prefix in EXPECTED_V424_SHA1.items():
        p = root / rel
        digest = hashlib.sha1(p.read_bytes()).hexdigest()
        if not digest.startswith(prefix):
            raise RuntimeError(f"SHA-1 gói gốc V42.4 thay đổi ở {rel}: {digest} != {prefix}...")


def _read_sample_zip_spec(sample_zip: Path) -> Dict[str, Any]:
    if not sample_zip.is_file():
        raise FileNotFoundError(f"Không tìm thấy zip mẫu: {sample_zip}")
    entries: List[str] = []
    sheet_name = "QUY_DAO"
    header = list(EXCEL_HEADER)
    num_fmt = "0.000000"
    col_widths: Dict[str, float] = {}
    with zipfile.ZipFile(sample_zip, "r") as zf:
        for name in zf.namelist():
            if name.lower().endswith(".xlsx"):
                entries.append(name)
        if not entries:
            raise RuntimeError("Zip mẫu không có file .xlsx nào")
        wb = openpyxl.load_workbook(io.BytesIO(zf.read(entries[0])), data_only=False)
        sheet_name = wb.sheetnames[0]
        ws = wb[sheet_name]
        header = [ws.cell(1, c).value for c in range(1, 8)]
        num_fmt = str(ws.cell(2, 1).number_format or "0.000000")
        for k, dim in ws.column_dimensions.items():
            if dim.width is not None:
                col_widths[str(k)] = float(dim.width)
        wb.close()

    tokens = [Path(e).stem for e in entries]
    return {
        "entries": entries,
        "tokens": tokens,
        "sheet_name": sheet_name,
        "header": header,
        "number_format": num_fmt,
        "col_widths": col_widths or {c: 16.0 for c in "ABCDEFG"},
    }


def _procrustes_no_rot_err_mm(xy_new: np.ndarray, xy_canon: np.ndarray, scale: float) -> float:
    pts_scaled_back = (xy_new - np.mean(xy_new, axis=0)) / float(scale)
    pts_ref = xy_canon - np.mean(xy_canon, axis=0)
    return float(np.max(np.linalg.norm(pts_scaled_back - pts_ref, axis=1)))


def _measure_c6_raw_glyph(tok: str, phien_ban: str) -> Dict[str, Any]:
    """Chạy compose_text đơn ký tự trên `phien_ban` ở 40 mm để lấy chỉ số C6 gốc (B3x, 2c, B1 Z)."""
    mods = gc_mod._load_xu_ly_anh_modules(phien_ban)
    rc = mods["robot_compose"]
    rde = mods["robot_d1_export"]
    d1p = mods["d1_preview"]
    nv = mods["nib_view"]
    vp = mods["v21_plan"]
    xla_root = gc_mod._root_cho_phien_ban(phien_ban)

    def _tool_cache(tool_root: Path, rd: Path, cfg_sig: str) -> Tuple[Path, Path]:
        key = hashlib.sha256(
            f"{rc._DISK_CACHE_VERSION}|{rc._run_files_sig(rd)}|{cfg_sig}".encode("utf-8")
        ).hexdigest()[:24]
        return gc_mod.TOOL_CACHE_DIR / f"letter_{key}.npz", gc_mod.TOOL_CACHE_DIR / f"letter_{key}.json"

    out_res: Dict[str, Any] = {}
    for attempt in range(2):
        cfg = dict(rde.DEFAULTS)
        cfg.update(gc_mod._doc_tool_config_v424(phien_ban))
        cfg.update(
            v21_dir=str(gc_mod.ROBOT_V22_DIR),
            planner_dir=str(gc_mod.ROBOT_V22_DIR),
            letter_data_root=str(gc_mod.XU_LY_ANH_V424_ROOT),
            letter_disk_cache=(attempt == 0),
        )
        with gc_mod._COMPOSE_LOCK:
            old_cp = d1p.composed_preview
            old_rs = rc.render_simulation
            old_rn = nv.render_nib
            old_dcp = rc._disk_cache_paths
            d1p.composed_preview = lambda *a, **kw: (None, None, {})
            rc.render_simulation = lambda *a, **kw: {}
            nv.render_nib = lambda *a, **kw: {}
            rc._disk_cache_paths = _tool_cache
            vp._PLAN_CACHE.clear()
            gc.collect()
            try:
                with tempfile.TemporaryDirectory(prefix="ag_c6_60_") as td:
                    man = rc.compose_text(
                        xla_root,
                        tok,
                        mode="EXPRESSIVE",
                        config=cfg,
                        layout={"letter_height_mm": 40.0, "sheet": "A4", "sheet_orientation": "landscape"},
                        check_ik=True,
                        out_dir=Path(td),
                    )
            finally:
                d1p.composed_preview = old_cp
                rc.render_simulation = old_rs
                nv.render_nib = old_rn
                rc._disk_cache_paths = old_dcp

        rob = man.get("robot") or {}
        fea = rob.get("feasibility") or {}
        b3x = fea.get("accuracy_b3x") or {}
        b1 = fea.get("accuracy_b1") or {}
        local_z_cap = rob.get("local_z_cap") or {}
        out_res = {
            "b3x_p95_deg": float(b3x.get("p95", 999.0)),
            "b3x_max_deg": float(b3x.get("max", 999.0)),
            "dung_2c": bool(local_z_cap.get("applied", False)),
            "b1_z_raw_max_mm": float(((b1.get("z_mm") or {}).get("max")) or 999.0),
            "v22_ik": str((rob.get("ik_check_v2_1") or {}).get("status") or ""),
            "d1_step_mm": float(rob.get("d1_step_mm", 3.0)),
        }
        if out_res["b3x_max_deg"] < 900.0 and out_res["b1_z_raw_max_mm"] < 900.0:
            break
    return out_res


def _measure_scaled_b1(
    qd: QuyDao,
    phien_ban: str,
    dense_ref: Optional[np.ndarray] = None,
    d1_step_mm: float = 3.0,
) -> Dict[str, Any]:
    mods = gc_mod._load_xu_ly_anh_modules(phien_ban)
    rde = mods["robot_d1_export"]
    d1p = mods["d1_preview"]
    aa = mods["accuracy_audit"]
    cfg = dict(rde.DEFAULTS)
    cfg.update(gc_mod._doc_tool_config_v424(phien_ban))
    cfg.update(
        v21_dir=str(gc_mod.ROBOT_V22_DIR),
        planner_dir=str(gc_mod.ROBOT_V22_DIR),
        letter_data_root=str(gc_mod.XU_LY_ANH_V424_ROOT),
    )
    data = np.column_stack([qd.xyz_mm, qd.rpy_deg, qd.t_s - qd.t_s[0]])
    ref = data if dense_ref is None else dense_ref
    step_used = float(d1_step_mm)
    try:
        try:
            curve, _ = d1p.preview(data, {**cfg, "d1_step_mm": step_used}, None, n_per_knot=12)
        except Exception:
            step_used = 0.0
            curve, _ = d1p.preview(data, {**cfg, "d1_step_mm": 0.0}, None, n_per_knot=12)
        b1 = aa.evaluate_b1_spline_accuracy(data, ref, cfg, step_mm=step_used, precomputed_curve=curve)
        b3x = aa.evaluate_b3x_vs_processed_angle(data, ref, cfg)
        return {
            "status": str(b1.get("status", "")),
            "b1_z_max_mm": float(((b1.get("z_mm") or {}).get("max")) or 999.0),
            "b1_xy_max_mm": float(((b1.get("xy_mm") or {}).get("max")) or 999.0),
            "b3x_max_deg": float(b3x.get("max", 0.0)) if b3x.get("max") is not None else 0.0,
        }
    except Exception as exc:
        return {"status": f"ERR:{exc}", "b1_z_max_mm": 999.0, "b1_xy_max_mm": 999.0, "b3x_max_deg": 999.0}


def _write_xlsx_exact(qd: QuyDao, dest: Path, spec: Dict[str, Any]) -> None:
    dest.parent.mkdir(parents=True, exist_ok=True)
    wb = openpyxl.Workbook()
    ws = wb.active
    ws.title = spec["sheet_name"]
    ws.freeze_panes = "A2"

    hdr_font = Font(name="Helvetica Neue", size=10, bold=True)
    hdr_fill = PatternFill(fill_type="solid", fgColor="FFF2F2F2")
    body_font = Font(name="Helvetica Neue", size=10, bold=False)
    num_fmt = spec["number_format"]

    for c_idx, title in enumerate(spec["header"], start=1):
        cell = ws.cell(row=1, column=c_idx, value=title)
        cell.font = hdr_font
        cell.fill = hdr_fill

    rows = qd.to_excel_rows(include_header=False)
    for r_idx, row_vals in enumerate(rows, start=2):
        for c_idx, val in enumerate(row_vals, start=1):
            cell = ws.cell(row=r_idx, column=c_idx, value=float(val))
            cell.font = body_font
            cell.number_format = num_fmt

    for col_letter, width in spec["col_widths"].items():
        ws.column_dimensions[col_letter].width = float(width)

    wb.save(dest)
    wb.close()


def _verify_xlsx_roundtrip(qd: QuyDao, xlsx_path: Path, spec: Dict[str, Any]) -> Dict[str, Any]:
    wb = openpyxl.load_workbook(xlsx_path, data_only=True)
    try:
        if wb.sheetnames != [spec["sheet_name"]]:
            return {"ok": False, "reason": f"Sheet {wb.sheetnames} != {[spec['sheet_name']]}"}
        ws = wb[spec["sheet_name"]]
        hdr = [ws.cell(1, c).value for c in range(1, 8)]
        if hdr != spec["header"]:
            return {"ok": False, "reason": f"Header {hdr} != {spec['header']}"}
        rows = []
        for r in range(2, ws.max_row + 1):
            v0 = ws.cell(r, 1).value
            if v0 is None:
                continue
            rows.append([float(ws.cell(r, c).value) for c in range(1, 8)])
        arr = np.asarray(rows, dtype=np.float64)
    finally:
        wb.close()

    if len(arr) != len(qd):
        return {"ok": False, "reason": f"Số dòng {len(arr)} != {len(qd)}"}
    max_xyz = float(np.max(np.abs(arr[:, :3] - qd.xyz_mm)))
    max_rpy = float(np.max(np.abs(arr[:, 3:6] - qd.rpy_deg)))
    max_t = float(np.max(np.abs(arr[:, 6] - qd.t_s)))
    ok = (max_xyz <= 1e-6) and (max_rpy <= 1e-6) and (max_t <= 1e-6)
    return {
        "ok": ok,
        "rows": int(len(arr)),
        "max_xyz_mm": max_xyz,
        "max_rpy_deg": max_rpy,
        "max_t_s": max_t,
        "reason": "" if ok else f"Lệch đọc ngược xyz={max_xyz:.2e}, rpy={max_rpy:.2e}, t={max_t:.2e}",
    }


def _render_preview_png(qd: QuyDao, tok: str, dest: Path, *, is_tone: bool, u_mm: float, he_so_cao_u: float) -> None:
    dest.parent.mkdir(parents=True, exist_ok=True)
    tl = (qd.meta or {}).get("ti_le_chu_viet") or {}
    xy_read, _ = _robot_to_reading_canon(qd.xyz_mm, (400.0, 0.0), 0.0)
    pd = np.asarray(qd.but_xuong, dtype=bool)

    fig, ax = plt.subplots(figsize=(5.6, 5.6), dpi=130)
    o_li = 0.5 * float(u_mm)

    if is_tone:
        # Khung ô dấu thanh 0,5u x 0,5u
        half_box = 0.25 * float(u_mm)
        for v in (-half_box, 0.0, half_box):
            ax.axvline(v, color="#93C5FD", linewidth=0.8, zorder=0)
            ax.axhline(v, color="#93C5FD", linewidth=0.8, zorder=0)
        x0, x1 = -0.5 * u_mm, 0.5 * u_mm
        y_top, y_bot = -0.5 * u_mm, 0.5 * u_mm
    else:
        ys_base = tl.get("baselines_read_y_mm") or [0.0]
        y_base = float(ys_base[0])
        blk = tl.get("block_box_read_mm") or [float(xy_read[:, 0].min()), float(xy_read[:, 1].min()), float(xy_read[:, 0].max()), float(xy_read[:, 1].max())]
        x0 = float(blk[0]) - 0.5 * u_mm
        x1 = float(blk[2]) + 0.75 * u_mm
        for xv in np.arange(np.floor(x0 / o_li) * o_li, x1 + 0.5 * o_li, o_li):
            ax.axvline(float(xv), color="#CBD5E1", linewidth=0.65, zorder=0)
        grid_u = sorted(set([-1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.25, 1.5, 2.0, 2.5, round(1.0 - he_so_cao_u, 4), round(he_so_cao_u, 4)]))
        for lv in grid_u:
            y_lv = y_base - float(lv) * u_mm
            is_b = abs(lv) < 1e-9
            is_1 = abs(lv - 1.0) < 1e-9
            is_top = abs(lv - he_so_cao_u) < 1e-9
            col = "#1D4ED8" if is_b else ("#2563EB" if is_1 else ("#059669" if is_top else "#93C5FD"))
            lw = 1.6 if is_b else (1.15 if (is_1 or is_top) else 0.7)
            ax.axhline(y_lv, color=col, linewidth=lw, linestyle="--" if abs(lv - 1.25) < 1e-6 else "-", zorder=0)
            if abs(lv) < 1e-9 or abs(lv - 1.0) < 1e-9 or abs(lv - he_so_cao_u) < 1e-9 or abs(lv + 1.0) < 1e-9 or abs(lv - (1.0 - he_so_cao_u)) < 1e-9:
                lbl = "0 (chân)" if is_b else f"{lv:g}u"
                ax.text(x1, y_lv, f" {lbl}", fontsize=7, color=col, va="center", ha="left")
        y_top = y_base - max(he_so_cao_u, 2.5) * u_mm - 0.3 * u_mm
        y_bot = y_base + max(he_so_cao_u - 1.0, 1.5) * u_mm + 0.3 * u_mm

    # Vẽ nét bút xuống và nhấc bút
    n = len(xy_read)
    i = 0
    while i < n:
        st = bool(pd[i])
        j = i + 1
        while j < n and bool(pd[j]) == st:
            j += 1
        s0 = max(0, i - 1) if not st else i
        e0 = min(n, j + 1) if not st else j
        if e0 - s0 >= 2:
            if st:
                ax.plot(xy_read[s0:e0, 0], xy_read[s0:e0, 1], color="#0B5394", linewidth=2.6, zorder=3)
            else:
                ax.plot(xy_read[s0:e0, 0], xy_read[s0:e0, 1], color="#E69138", linewidth=0.9, linestyle="--", alpha=0.8, zorder=2)
        i = j
    ax.scatter(xy_read[pd, 0], xy_read[pd, 1], s=10, color="#1D4ED8", zorder=4)

    ax.set_xlim(x0 - 0.2 * u_mm, x1 + 0.9 * u_mm)
    ax.set_ylim(y_bot, y_top)  # Đảo chiều Y trực tiếp (nhỏ ở trên, lớn ở dưới)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("X đọc trên giấy (mm)")
    ax.set_ylabel("Y đọc trên giấy (mm)")
    h_info = (tl.get("h_mm") if is_tone else ((tl.get("char_records") or [{}])[0].get("thuc_te_cao_mm"))) or 0.0
    ax.set_title(f"{tok} — 1u={u_mm:g}mm (ô li {o_li:g}mm) | cao={float(h_info):.1f}mm", fontsize=10)
    fig.tight_layout()
    fig.savefig(dest, dpi=130)
    plt.close(fig)


def run_export(
    *,
    sample_zip: Path,
    out_dir: Path,
    zip_path: Optional[Path],
    copy_to: Optional[Path],
    phien_ban: str,
    co_chu_mm: float = 60.0,
    he_so_rong: float = 1.0,
) -> Dict[str, Any]:
    _verify_v424_sha1()
    spec = _read_sample_zip_spec(sample_zip)
    cfg_tbl = doc_cau_hinh_ti_le_chu_viet()
    he_so_cao_u = lay_he_so_chu_cao_u(cfg_tbl)
    ik_mod, _ = gc_mod._load_giao_dien_ik()

    excel_root = out_dir / "file_excel_bang_chu"
    png_root = out_dir / "preview_png"
    excel_root.mkdir(parents=True, exist_ok=True)
    png_root.mkdir(parents=True, exist_ok=True)

    rows_report: List[Dict[str, Any]] = []
    exported_files: List[Path] = []

    for tok in spec["tokens"]:
        is_tone = tok.startswith("DAU_")
        ly_do: List[str] = []
        if is_tone:
            qd, raw_info = tao_quy_dao_dau_thanh_doc_lap(tok, co_chu_mm=co_chu_mm, phien_ban=phien_ban, he_so_rong=he_so_rong)
            tl = qd.meta["ti_le_chu_viet"]
            xy_r = raw_info["xy_read"]
            err_proc = _procrustes_no_rot_err_mm(xy_r, raw_info["xy_canon"], raw_info["s_tone"])
            dz = float(np.max(np.abs(_robot_to_reading_canon(qd.xyz_mm, (400.0, 0.0), 0.0)[1] - raw_info["z_canon"])))
            drpy = float(np.max(np.abs(qd.rpy_deg - raw_info["rpy_canon"])))
            dense_ref = np.column_stack([raw_info["dense_xyz"], raw_info["dense_rpy"], raw_info["dense_t"]])
            b1_scaled = _measure_scaled_b1(qd, phien_ban, dense_ref=dense_ref, d1_step_mm=0.0)
            b3x_max = float(b1_scaled["b3x_max_deg"])
            dung_2c = False
            b1_z_raw = float(b1_scaled["b1_z_max_mm"])
            b1_z_scaled = float(b1_scaled["b1_z_max_mm"])

            w_out = float(tl["w_mm"])
            h_out = float(tl["h_mm"])
            target_h = 0.22 * co_chu_mm if tok == "DAU_NANG" else 0.5 * co_chu_mm
            # Với dấu thanh: kích thước tối đa phải khớp 0,5u (hoặc <=0,22u cho dấu nặng)
            side_max = max(w_out, h_out)
            sai_so_h = abs(side_max - target_h)
            chieu_cao_ok = sai_so_h <= 0.05 * co_chu_mm
            khe_ho_min_mm = float("nan")
            khe_ho_min_u = float("nan")
            khe_ho_ok = True
        else:
            c6_raw = _measure_c6_raw_glyph(tok, phien_ban)
            b3x_max = float(c6_raw["b3x_max_deg"])
            dung_2c = bool(c6_raw["dung_2c"])
            b1_z_raw = float(c6_raw["b1_z_raw_max_mm"])

            qd = tao_quy_dao_ti_le_chu_viet(
                tok,
                co_chu_mm=co_chu_mm,
                vi_tri_giay={"kho_giay": "FREE"},
                cfg={"phien_ban_xu_ly_anh": phien_ban, "he_so_rong": he_so_rong},
            )
            tl = qd.meta["ti_le_chu_viet"]
            rec = tl["char_records"][0]
            g_base = lay_ky_tu_chuan(rec["base_tok"], phien_ban)
            xy_r, z_r = _robot_to_reading_canon(qd.xyz_mm, (400.0, 0.0), 0.0)
            i0, i1 = rec["base_idx_range"]
            err_proc = _procrustes_no_rot_err_mm(xy_r[i0:i1], g_base["xy_read"], rec["scale_factor"])
            dz = float(np.max(np.abs(z_r[i0:i1] - g_base["z_abs"])))
            drpy = float(np.max(np.abs(qd.rpy_deg[i0:i1] - g_base["rpy_deg"])))
            b1_scaled = _measure_scaled_b1(qd, phien_ban, d1_step_mm=float(c6_raw.get("d1_step_mm", 3.0)))
            b1_z_scaled = float(b1_scaled["b1_z_max_mm"])

            target_h = float(rec["muc_tieu_cao_u"]) * co_chu_mm
            h_out = float(rec["thuc_te_cao_mm"])
            sai_so_h = abs(h_out - target_h)
            chieu_cao_ok = sai_so_h <= 0.05 * co_chu_mm

            # Kiểm khe hở khi ghép với chữ 'A' (trước và sau) ở cùng cỡ 60 mm
            bc_a1 = bo_cuc_va_ghep_ti_le(f"{tok}A", co_chu_mm, phien_ban, he_so_rong=he_so_rong, tu_xuong_dong=False)
            bc_a2 = bo_cuc_va_ghep_ti_le(f"A{tok}", co_chu_mm, phien_ban, he_so_rong=he_so_rong, tu_xuong_dong=False)
            kh1 = bc_a1["khe_ho_than_chu"]
            kh2 = bc_a2["khe_ho_than_chu"]
            khe_ho_min_mm = min(float(kh1["khe_ho_nho_nhat_mm"]), float(kh2["khe_ho_nho_nhat_mm"]))
            khe_ho_min_u = min(float(kh1["khe_ho_nho_nhat_u"]), float(kh2["khe_ho_nho_nhat_u"]))
            khe_ho_ok = bool(kh1["dat_tat_ca_03u"] and kh2["dat_tat_ca_03u"])

        Rs = ik_mod.rpy_sang_R_nhieu(np.radians(qd.rpy_deg))
        max_tilt = float(np.max(np.degrees(np.arccos(np.clip(np.abs(Rs[:, 2, 2]), -1.0, 1.0)))))
        ik_ok = bool(qd.meta["ik"]["ok"]) and int(qd.meta["ik"]["jump_count"]) == 0
        reach_ok = bool(qd.meta["tam_voi_robot"]["trong_tam_voi_hinh_hoc"])
        z_min = float(np.min(qd.xyz_mm[:, 2]))

        c6_ok = (b3x_max <= 1.0 + 1e-9) and (not dung_2c) and (b1_z_raw <= 1.60 + 1e-9) and (b1_z_scaled <= 1.60 + 1e-9)
        dong_dang_ok = (err_proc <= 0.01) and (dz <= 1e-6) and (drpy <= 1e-6)
        an_toan_ok = ik_ok and reach_ok and (max_tilt <= 45.0 + 1e-6) and (z_min >= -8.0 - 1e-6)

        if b3x_max > 1.0 + 1e-9:
            ly_do.append(f"C6 B3x={b3x_max:.3f}°>1.0°")
        if dung_2c:
            ly_do.append("C6 dung_2c=True")
        if max(b1_z_raw, b1_z_scaled) > 1.60 + 1e-9:
            ly_do.append(f"C6 B1_Z={max(b1_z_raw, b1_z_scaled):.3f}mm>1.60mm")
        if not dong_dang_ok:
            ly_do.append(f"Dong_dang err={err_proc:.4f}, dZ={dz:.2e}, dRPY={drpy:.2e}")
        if not ik_ok:
            ly_do.append(f"IK={qd.meta['ik']['status']}")
        if not reach_ok:
            ly_do.append("Vuot_tam_voi")
        if max_tilt > 45.0 + 1e-6:
            ly_do.append(f"Tilt={max_tilt:.2f}°>45°")
        if z_min < -8.0 - 1e-6:
            ly_do.append(f"z_min={z_min:.2f}<-8mm")
        if not chieu_cao_ok:
            ly_do.append(f"Sai_cao={sai_so_h:.2f}mm")
        if not khe_ho_ok:
            ly_do.append(f"Khe_ho={khe_ho_min_u:.3f}u<0.3u")

        dat_tat_ca = len(ly_do) == 0
        doc_nguoc_ok = False
        doc_nguoc_xyz = float("nan")
        xlsx_name = f"{tok}.xlsx"
        xlsx_path = excel_root / xlsx_name

        if dat_tat_ca:
            _write_xlsx_exact(qd, xlsx_path, spec)
            rt = _verify_xlsx_roundtrip(qd, xlsx_path, spec)
            doc_nguoc_ok = bool(rt["ok"])
            doc_nguoc_xyz = float(rt.get("max_xyz_mm", float("nan")))
            if not doc_nguoc_ok:
                dat_tat_ca = False
                ly_do.append(str(rt.get("reason", "Loi doc nguoc")))
                if xlsx_path.exists():
                    xlsx_path.unlink()
            else:
                exported_files.append(xlsx_path)

        png_path = png_root / f"{tok}.png"
        _render_preview_png(qd, tok, png_path, is_tone=is_tone, u_mm=co_chu_mm, he_so_cao_u=he_so_cao_u)

        rows_report.append(
            {
                "ky_tu": tok,
                "loai": "DAU_THANH" if is_tone else "CHU_CAI",
                "phien_ban": phien_ban,
                "u_mm": co_chu_mm,
                "so_diem": len(qd),
                "muc_tieu_cao_mm": round(target_h, 3),
                "thuc_te_cao_mm": round(h_out, 3),
                "sai_so_cao_mm": round(sai_so_h, 4),
                "chieu_cao_ok": chieu_cao_ok,
                "B3x_max_deg": round(b3x_max, 4),
                "dung_2c": dung_2c,
                "B1_Z_raw_max_mm": round(b1_z_raw, 4),
                "B1_Z_scaled_max_mm": round(b1_z_scaled, 4),
                "C6_ok": c6_ok,
                "Procrustes_err_mm": round(err_proc, 6),
                "dZ_max_mm": f"{dz:.2e}",
                "dRPY_max_deg": f"{drpy:.2e}",
                "dong_dang_ok": dong_dang_ok,
                "IK_status": qd.meta["ik"]["status"],
                "tam_voi_ok": reach_ok,
                "max_tilt_deg": round(max_tilt, 3),
                "z_min_mm": round(z_min, 3),
                "khe_ho_min_mm": "" if np.isnan(khe_ho_min_mm) else round(khe_ho_min_mm, 3),
                "khe_ho_min_u": "" if np.isnan(khe_ho_min_u) else round(khe_ho_min_u, 4),
                "khe_ho_ok": khe_ho_ok,
                "doc_nguoc_ok": doc_nguoc_ok,
                "doc_nguoc_max_xyz_mm": "" if np.isnan(doc_nguoc_xyz) else f"{doc_nguoc_xyz:.2e}",
                "da_xuat_xlsx": dat_tat_ca,
                "dat_tat_ca": dat_tat_ca,
                "ly_do_truot": "; ".join(ly_do),
            }
        )
        gc.collect()

    csv_path = out_dir / "BAO_CAO_KIEM.csv"
    with csv_path.open("w", encoding="utf-8-sig", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(rows_report[0].keys()))
        writer.writeheader()
        writer.writerows(rows_report)

    passed = sum(1 for r in rows_report if r["dat_tat_ca"])
    total = len(rows_report)

    if zip_path is not None and exported_files:
        zip_path.parent.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zout:
            zout.writestr("file_excel_bang_chu/", b"")
            for p in sorted(exported_files, key=lambda x: x.name):
                zout.write(p, arcname=f"file_excel_bang_chu/{p.name}")

    if copy_to is not None and zip_path is not None and zip_path.is_file() and passed == total:
        copy_to.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(zip_path, copy_to)

    return {
        "phien_ban": phien_ban,
        "total": total,
        "passed": passed,
        "failed": total - passed,
        "out_dir": str(out_dir),
        "csv_path": str(csv_path),
        "zip_path": str(zip_path) if (zip_path is not None and zip_path.is_file()) else None,
        "copied_to": str(copy_to) if (copy_to is not None and copy_to.is_file() and passed == total) else None,
        "failed_tokens": [(r["ky_tu"], r["ly_do_truot"]) for r in rows_report if not r["dat_tat_ca"]],
    }


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Xuất & kiểm bộ Excel 34 ký tự cỡ a=60mm")
    parser.add_argument("--sample-zip", type=Path, default=SAMPLE_ZIP_DEFAULT)
    parser.add_argument("--out-dir", type=Path, default=TOOL_ROOT / "ket_qua" / "bang_chu_excel_co60")
    parser.add_argument("--zip-path", type=Path, default=None)
    parser.add_argument("--copy-to", type=Path, default=None)
    parser.add_argument("--phien-ban", default="V42.4")
    parser.add_argument("--co-chu-mm", type=float, default=60.0)
    parser.add_argument("--he-so-rong", type=float, default=1.0)
    args = parser.parse_args(argv)

    res = run_export(
        sample_zip=args.sample_zip,
        out_dir=args.out_dir,
        zip_path=args.zip_path,
        copy_to=args.copy_to,
        phien_ban=args.phien_ban,
        co_chu_mm=args.co_chu_mm,
        he_so_rong=args.he_so_rong,
    )
    print(f"PHIEN_BAN={res['phien_ban']} DAT={res['passed']}/{res['total']} TRUOT={res['failed']}")
    print(f"CSV={res['csv_path']}")
    if res["zip_path"]:
        print(f"ZIP={res['zip_path']}")
    if res["copied_to"]:
        print(f"COPIED={res['copied_to']}")
    for tok, reason in res["failed_tokens"]:
        print(f"  TRUOT {tok}: {reason}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
