"""Xuất quỹ đạo và bộ Excel 34 ký tự tổng quát theo cỡ chữ nhập trên GUI (cấu trúc QUY_DAO 7 cột).

Tổng quát hóa từ `scripts/xuat_bo_excel_bang_chu_co60.py` (không đọc/sửa file mẫu
`E:\\file_excel_bang_chu.zip` ngoài việc đọc tham chiếu cấu trúc khi có sẵn).
Dùng lazy-import `openpyxl` bên trong các hàm xuất để không ảnh hưởng luồng RAM.
"""
from __future__ import annotations

import csv
import gc
import hashlib
import io
import os
from pathlib import Path
import tempfile
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple
import zipfile

import numpy as np

from .quy_dao import EXCEL_HEADER, QuyDao
from .ti_le_chu_viet import (
    _robot_to_reading_canon,
    bo_cuc_va_ghep_ti_le,
    doc_cau_hinh_ti_le_chu_viet,
    lay_he_so_chu_cao_u,
    lay_ky_tu_chuan,
    tao_quy_dao_dau_thanh_doc_lap,
    tao_quy_dao_ti_le_chu_viet,
)

SAMPLE_ZIP_DEFAULT = Path(r"E:\file_excel_bang_chu.zip")

DANH_SACH_34_KY_TU_CHUAN: Tuple[str, ...] = (
    "A",
    "B",
    "C",
    "D",
    "DAU_HOI",
    "DAU_HUYEN",
    "DAU_NANG",
    "DAU_NGA",
    "DAU_SAC",
    "E",
    "G",
    "H",
    "I",
    "K",
    "L",
    "M",
    "N",
    "O",
    "P",
    "Q",
    "R",
    "S",
    "T",
    "U",
    "V",
    "X",
    "Y",
    "Â",
    "Ê",
    "Ô",
    "Ă",
    "Đ",
    "Ơ",
    "Ư",
)


def _mac_dinh_cau_truc_excel() -> Dict[str, Any]:
    return {
        "entries": [f"file_excel_bang_chu/{tok}.xlsx" for tok in DANH_SACH_34_KY_TU_CHUAN],
        "tokens": list(DANH_SACH_34_KY_TU_CHUAN),
        "sheet_name": "QUY_DAO",
        "header": list(EXCEL_HEADER),
        "number_format": "0.000000",
        "col_widths": {c: 16.0 for c in "ABCDEFG"},
    }


def doc_cau_truc_mau_excel(sample_zip: Optional[Path] = SAMPLE_ZIP_DEFAULT) -> Dict[str, Any]:
    """Đọc cấu trúc mẫu (sheet QUY_DAO, 7 cột, format 0.000000, 34 token). Chỉ đọc khi file tồn tại."""
    spec = _mac_dinh_cau_truc_excel()
    if sample_zip is None or not Path(sample_zip).is_file():
        return spec

    import openpyxl

    entries: List[str] = []
    with zipfile.ZipFile(sample_zip, "r") as zf:
        for name in zf.namelist():
            if name.lower().endswith(".xlsx"):
                entries.append(name)
        if not entries:
            return spec
        wb = openpyxl.load_workbook(io.BytesIO(zf.read(entries[0])), data_only=False)
        try:
            sheet_name = wb.sheetnames[0]
            ws = wb[sheet_name]
            header = [ws.cell(1, c).value for c in range(1, 8)]
            num_fmt = str(ws.cell(2, 1).number_format or "0.000000")
            col_widths: Dict[str, float] = {}
            for k, dim in ws.column_dimensions.items():
                if dim.width is not None:
                    col_widths[str(k)] = float(dim.width)
        finally:
            wb.close()

    return {
        "entries": entries,
        "tokens": [Path(e).stem for e in entries],
        "sheet_name": sheet_name,
        "header": header,
        "number_format": num_fmt,
        "col_widths": col_widths or {c: 16.0 for c in "ABCDEFG"},
    }


def _ghi_xlsx_quydao(qd: QuyDao, dest: Path, spec: Dict[str, Any]) -> None:
    import openpyxl
    from openpyxl.styles import Font, PatternFill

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


def kiem_tra_doc_nguoc_xlsx(qd: QuyDao, xlsx_path: Path, spec: Dict[str, Any]) -> Dict[str, Any]:
    """Đọc ngược file .xlsx vừa ghi và đối chiếu với QuyDao trong RAM (ngưỡng <= 1e-6)."""
    import openpyxl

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


def gan_cot_t_theo_lap_lich(
    qd: QuyDao,
    che_do_lap_lich: str,
    *,
    v_max_rps: Optional[float] = None,
    a_max_rps2: Optional[float] = None,
    nguon_datn: Optional[str] = None,
) -> Tuple[QuyDao, Dict[str, Any]]:
    """Cập nhật cột thời gian `t` của `QuyDao` theo bộ lập lịch đã chọn, giữ nguyên XYZ/RPY/q_deg."""
    from .dieu_khien import kiem_tra_quy_dao
    from .nguon_dong_hoc import chuan_hoa_nguon_datn

    nguon_eff = chuan_hoa_nguon_datn(nguon_datn if nguon_datn is not None else (qd.meta or {}).get("nguon_datn"))
    qd.validate(check_consecutive_xyz=False, check_joint_limits=False)
    kh = kiem_tra_quy_dao(
        qd,
        v_max_rps=v_max_rps,
        a_max_rps2=a_max_rps2,
        bu_truoc=False,
        che_do_lap_lich=str(che_do_lap_lich),
        tinh_so_sanh_em=False,
        nguon_datn=nguon_eff,
    )
    if not kh.ok:
        raise RuntimeError(
            f"Bộ lập lịch '{che_do_lap_lich}' không đạt khả thi khi xuất cột t Excel: {'; '.join(kh.issues)}"
        )

    n1, n2, _ = kh.phase_points
    i0 = max(0, int(n1) - 1) if int(n2) > 0 else 0
    pts_d2 = np.asarray(kh.points_goc[i0 : i0 + int(n2)], dtype=np.float64)
    if len(pts_d2) < 2:
        pts_d2 = np.asarray(kh.points_goc, dtype=np.float64)

    t_d2 = pts_d2[:, 0] - float(pts_d2[0, 0])
    if qd.q_deg is not None and pts_d2.shape[1] >= 7 and len(qd) >= 2:
        s_qd = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(np.asarray(qd.q_deg, dtype=np.float64), axis=0), axis=1))]
        s_d2 = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(pts_d2[:, 1:7], axis=0), axis=1))]
        if float(s_qd[-1]) > 1e-9 and float(s_d2[-1]) > 1e-9:
            t_mapped = np.interp(s_qd * (float(s_d2[-1]) / float(s_qd[-1])), s_d2, t_d2)
        else:
            s_xyz = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(qd.xyz_mm, axis=0), axis=1))]
            frac = s_xyz / max(float(s_xyz[-1]), 1e-9)
            t_mapped = frac * float(t_d2[-1])
    else:
        t_raw = np.asarray(qd.t_s, dtype=np.float64) - float(qd.t_s[0])
        frac = t_raw / max(float(t_raw[-1]), 1e-9)
        t_mapped = frac * float(t_d2[-1])

    t_mapped = np.asarray(t_mapped, dtype=np.float64).copy()
    t_mapped[0] = 0.0
    for k in range(1, len(t_mapped)):
        if t_mapped[k] <= t_mapped[k - 1] + 1e-6:
            t_mapped[k] = t_mapped[k - 1] + 1e-6

    fw_rep = (kh.info or {}).get("fw_move_check") or {}
    pc_rep = (kh.info or {}).get("kiem_2a_pc") or {}
    oracle_rep = (kh.info or {}).get("oracle_c") or {}
    fw_err_cnt = (
        int(fw_rep.get("so_loi", 0))
        + int(pc_rep.get("fw_py_loi", 0))
        + int(pc_rep.get("pc_rate_loi", 0))
        + int(pc_rep.get("pc_accel_loi", 0))
        + int(oracle_rep.get("so_loi", 0))
    )
    meta_cot_t = {
        "nguon_datn": str(kh.nguon_datn),
        "kieu_lenh": str(kh.kieu_lenh),
        "che_do_lap_lich": str(che_do_lap_lich),
        "d2_s": round(float(kh.phase_durations_s[1]), 6),
        "tong_thoi_gian_s": round(float(kh.duration_s), 6),
        "thoi_gian_cot_t_s": round(float(t_mapped[-1]), 6),
        "n_segments": int(kh.n_segments),
        "dt_us": int(kh.dt_us_thuc_te),
        "fw_move_ok": bool(kh.ok and fw_err_cnt == 0),
        "fw_move_loi": int(fw_err_cnt),
        "max_dz_s_mm": float((kh.info or {}).get("max_dz_s_mm", 0.0) or 0.0),
        "max_dxy_s_mm": float((kh.info or {}).get("max_dxy_s_mm", 0.0) or 0.0),
        "dat_cung_s": bool((kh.info or {}).get("dat_cung_s", True)),
    }
    new_meta = dict(qd.meta)
    new_meta["excel_cot_t_lap_lich"] = meta_cot_t
    qd_out = QuyDao(
        xyz_mm=qd.xyz_mm.copy(),
        rpy_deg=qd.rpy_deg.copy(),
        t_s=t_mapped,
        but_xuong=qd.but_xuong.copy(),
        q_deg=None if qd.q_deg is None else qd.q_deg.copy(),
        meta=new_meta,
    )
    return qd_out, meta_cot_t


def xuat_quydao_ra_xlsx(
    qd: QuyDao,
    dest_path: Path,
    *,
    sample_zip: Optional[Path] = SAMPLE_ZIP_DEFAULT,
    che_do_lap_lich_cot_t: Optional[str] = None,
    v_max_rps: Optional[float] = None,
    a_max_rps2: Optional[float] = None,
    nguon_datn: Optional[str] = None,
    thoi_gian_thuc_10ms: bool = False,
) -> Dict[str, Any]:
    """Xuất 1 đối tượng `QuyDao` ra file `.xlsx` cấu trúc mẫu 7 cột (`QUY_DAO`) và kiểm đọc ngược.

    thoi_gian_thuc_10ms=True (20/12): ghi chuỗi tư thế đầu bút lấy mẫu 10 ms (FK v461 của khớp nội suy như MOVE),
    kèm sheet KHOP; kiểm IK→FK trùng tư thế từng điểm gốc và đọc ngược chuỗi 10 ms."""
    qd.validate(check_consecutive_xyz=False, check_joint_limits=False)
    lap_meta: Optional[Dict[str, Any]] = None
    qd_use = qd
    if che_do_lap_lich_cot_t is not None and str(che_do_lap_lich_cot_t).strip():
        qd_use, lap_meta = gan_cot_t_theo_lap_lich(
            qd,
            str(che_do_lap_lich_cot_t).strip(),
            v_max_rps=v_max_rps,
            a_max_rps2=a_max_rps2,
            nguon_datn=nguon_datn,
        )
    spec = doc_cau_truc_mau_excel(sample_zip)
    dest = Path(dest_path)
    _ghi_xlsx_quydao(qd_use, dest, spec)
    rt = kiem_tra_doc_nguoc_xlsx(qd_use, dest, spec)
    if not rt["ok"]:
        raise RuntimeError(f"Kiểm đọc ngược Excel thất bại: {rt['reason']}")
    tgt_meta: Dict[str, Any] = {}
    if thoi_gian_thuc_10ms:
        from .nguon_dong_hoc import nap_modules_nguon
        from .thoi_gian_thuc import (doc_nguoc_thoi_gian_thuc, ghi_xlsx_thoi_gian_thuc,
                                     kiem_tu_the_dau_but, tao_chuoi_thoi_gian_thuc)
        if qd_use.q_deg is None:
            raise RuntimeError("Xuất thời gian thực cần góc khớp q_deg của quỹ đạo")
        fk_mod = nap_modules_nguon(nguon_datn)["dh_thuan"]
        gt = _giay_thuc(qd_use)
        _pl = gt["paper_plane"] or {}
        if _pl.get("enabled"):
            _zg = (float(_pl.get("a", 0.0)) * qd_use.xyz_mm[:, 0] + float(_pl.get("b", 0.0)) * qd_use.xyz_mm[:, 1]
                   + float(_pl.get("c", 0.0)))
        else:
            _zg = np.full(len(qd_use.xyz_mm), float(gt["paper_z_robot_mm"]))
        kt = kiem_tu_the_dau_but(qd_use.xyz_mm, qd_use.rpy_deg, qd_use.q_deg, fk_mod,
                                 giay_z_mm=_zg + float(gt["z_offset_mm"]))
        if not kt["dat"]:
            raise RuntimeError(f"Kiểm tư thế đầu bút trượt: {kt}")
        ch = tao_chuoi_thoi_gian_thuc(qd_use.q_deg, qd_use.t_s, fk_mod, rpy_dau_deg=qd_use.rpy_deg[0])
        ghi_xlsx_thoi_gian_thuc(dest, ch, spec["header"], spec["sheet_name"], spec.get("number_format"))
        rt2 = doc_nguoc_thoi_gian_thuc(dest, ch, spec["sheet_name"])
        if not rt2["ok"]:
            raise RuntimeError(f"Đọc ngược chuỗi 10 ms thất bại: {rt2}")
        rt = dict(rt, rows=rt2["rows"])
        tgt_meta = {"thoi_gian_thuc_10ms": True, "kiem_dau_but": kt, "so_dong_10ms": rt2["rows"]}
    # 20/12 Claude: CỔNG BẮT BUỘC — đọc lại chính file vừa ghi, kiểm roll/pitch/yaw = hướng đầu bút (FK chuẩn độc lập).
    from .kiem_rpy_dau_but import danh_dau_file_loi, kiem_file_excel, tom_tat
    krpy = kiem_file_excel(dest, q_deg=None if thoi_gian_thuc_10ms else qd_use.q_deg,
                           sheet_name=spec["sheet_name"], nguon_datn=nguon_datn)
    if not krpy["dat"]:
        moi = danh_dau_file_loi(dest)
        raise RuntimeError(f"Kiểm roll/pitch/yaw đầu bút KHÔNG ĐẠT, file đổi tên thành {moi.name}: {tom_tat(krpy)}")
    tgt_meta["kiem_rpy_dau_but"] = krpy
    return {
        **tgt_meta,
        "ok": True,
        "path": str(dest),
        "rows": rt["rows"],
        "sheet_name": spec["sheet_name"],
        "header": list(spec["header"]),
        "max_xyz_mm": rt["max_xyz_mm"],
        "max_rpy_deg": rt["max_rpy_deg"],
        "max_t_s": rt["max_t_s"],
        "che_do_lap_lich_cot_t": (lap_meta or {}).get("che_do_lap_lich"),
        "cot_t_lap_lich": lap_meta,
    }


def _kiem_rpy_hoac_loi(xlsx_path: Path, q_deg, spec: Dict[str, Any], nguon_datn: str, meta: Dict[str, Any]) -> None:
    """20/12 Claude: kiểm roll/pitch/yaw đầu bút trên file vừa ghi; trượt thì đổi tên *_LOI_RPY và báo lỗi."""
    from .kiem_rpy_dau_but import danh_dau_file_loi, kiem_file_excel, tom_tat
    kq = kiem_file_excel(xlsx_path, q_deg=q_deg, sheet_name=spec["sheet_name"], nguon_datn=nguon_datn)
    meta["rpy_dau_but_ok"] = bool(kq["dat"])
    if "lech_huong_deg" in kq:
        meta["rpy_lech_huong_deg"] = kq["lech_huong_deg"]
        meta["rpy_lech_vi_tri_mm"] = kq["lech_vi_tri_mm"]
    if not kq["dat"]:
        moi = danh_dau_file_loi(xlsx_path)
        raise RuntimeError(f"roll/pitch/yaw đầu bút KHÔNG ĐẠT ({moi.name}): {tom_tat(kq)}")


def _procrustes_no_rot_err_mm(xy_new: np.ndarray, xy_canon: np.ndarray, scale: float) -> float:
    pts_scaled_back = (xy_new - np.mean(xy_new, axis=0)) / float(scale)
    pts_ref = xy_canon - np.mean(xy_canon, axis=0)
    return float(np.max(np.linalg.norm(pts_scaled_back - pts_ref, axis=1)))


def _measure_c6_raw_glyph(tok: str, phien_ban: str) -> Dict[str, Any]:
    from . import ghep_chu as gc_mod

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
                with tempfile.TemporaryDirectory(prefix="ag_xuat_c6_") as td:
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


def _giay_thuc(qd: QuyDao) -> Dict[str, Any]:
    """Chỉ lấy thông số đặt giấy, ưu tiên vị trí đã áp dụng cho quỹ đạo."""
    meta = qd.meta or {}
    cfg = dict(meta.get("cfg") or {})
    cfg.update({k: v for k, v in (meta.get("vi_tri_giay") or {}).items() if v is not None})
    return {
        "letter_center_robot_mm": cfg.get("letter_center_robot_mm", (400., 0.)),
        "paper_z_robot_mm": float(cfg.get("paper_z_robot_mm", 0.)),
        "paper_yaw_deg": float(cfg.get("paper_yaw_deg", 0.)),
        "paper_plane": cfg.get("paper_plane") or {},
        "z_offset_mm": float(cfg.get("z_offset_mm", 0.)),
    }


def _ve_giay_chuan(qd, cfg, rpy_dau):
    """Đảo phép đặt giấy chỉ trên dữ liệu dùng để kiểm đồng dạng."""
    from .he_truc import giay_sang_base, rpy_deg_sang_R, R_sang_rpy_deg_lien_tuc

    R, tam = giay_sang_base(cfg)
    tam[2] += cfg["z_offset_mm"]  # dịch theo Z base sau khi đặt giấy
    if np.array_equal(R, np.eye(3)):
        xy, z = _robot_to_reading_canon(qd.xyz_mm, tam[:2], tam[2])
        return xy, z, qd.rpy_deg
    local = (qd.xyz_mm - tam) @ R
    xy, z = _robot_to_reading_canon(local, (0., 0.), 0.)
    rpy = R_sang_rpy_deg_lien_tuc(R.T @ rpy_deg_sang_R(qd.rpy_deg), rpy_dau)
    return xy, z, rpy


def _measure_scaled_b1(
    qd: QuyDao,
    phien_ban: str,
    dense_ref: Optional[np.ndarray] = None,
    d1_step_mm: float = 3.0,
) -> Dict[str, Any]:
    from . import ghep_chu as gc_mod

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
        firmware_max_segments=300000,
    )
    cfg.update(_giay_thuc(qd), dry_run=False)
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


def xuat_bo_excel_theo_co_chu(
    *,
    out_dir: Path,
    co_chu_mm: float = 60.0,
    he_so_rong: float = 1.0,
    phien_ban: Optional[str] = None,
    nguon_datn: Optional[str] = None,
    sample_zip: Optional[Path] = SAMPLE_ZIP_DEFAULT,
    tokens: Optional[Sequence[str]] = None,
    tao_zip: bool = True,
    zip_path: Optional[Path] = None,
    kiem_c6_day_du: bool = True,
    che_do_lap_lich_cot_t: Optional[str] = None,
    v_max_rps: Optional[float] = None,
    a_max_rps2: Optional[float] = None,
    progress_cb: Optional[Callable[[int, int, str], None]] = None,
    thoi_gian_thuc_10ms: bool = False,
) -> Dict[str, Any]:
    """Xuất bộ Excel 34 ký tự (hoặc danh sách `tokens` chỉ định) theo `co_chu_mm` nhập từ người dùng.

    Giữ nguyên cấu trúc mẫu `QUY_DAO` 7 cột (`x, y, z, rx, ry, rz, t`), kiểm tra đủ các cổng
    trước khi xuất và ghi rõ lý do trong `BAO_CAO_KIEM.csv` nếu ký tự nào trượt.
    """
    from . import ghep_chu as gc_mod
    from .nguon_dong_hoc import chuan_hoa_nguon_datn, lay_thong_so_nguon

    ver = gc_mod._chuan_hoa_phien_ban(phien_ban)
    nguon_eff = chuan_hoa_nguon_datn(nguon_datn)
    spec_nguon = lay_thong_so_nguon(nguon_eff)
    paper_xy = (float(spec_nguon.default_paper_center_xyz[0]), float(spec_nguon.default_paper_center_xyz[1]))
    u_mm = float(co_chu_mm)
    w_scale = float(he_so_rong)
    if u_mm <= 0.0 or u_mm > 150.0:
        raise ValueError(f"Chiều cao chữ (a/o) phải trong (0, 150] mm, nhận {co_chu_mm}")
    if w_scale <= 0.0 or w_scale > 3.0:
        raise ValueError(f"Chiều rộng chữ (hệ số) phải trong (0, 3.0], nhận {he_so_rong}")

    spec = doc_cau_truc_mau_excel(sample_zip)
    tok_list = [str(t) for t in tokens] if tokens is not None else list(spec["tokens"])
    cfg_tbl = doc_cau_hinh_ti_le_chu_viet()
    lay_he_so_chu_cao_u(cfg_tbl)
    ik_mod, _ = gc_mod._load_giao_dien_ik(nguon_eff)
    fk_mod = None
    if thoi_gian_thuc_10ms:
        # 20/12 Claude: xuat chuoi tu the dau but theo thoi gian thuc 10 ms (FK v461 cua khop noi suy nhu MOVE)
        from .nguon_dong_hoc import nap_modules_nguon
        fk_mod = nap_modules_nguon(nguon_eff)["dh_thuan"]

    out_root = Path(out_dir)
    excel_root = out_root / "file_excel_bang_chu"
    excel_root.mkdir(parents=True, exist_ok=True)

    rows_report: List[Dict[str, Any]] = []
    exported_files: List[Path] = []
    dong_dang_check = abs(w_scale - 1.0) <= 1e-6

    total_n = len(tok_list)
    for idx_tok, tok in enumerate(tok_list, start=1):
        if progress_cb is not None:
            progress_cb(idx_tok, total_n, tok)
        is_tone = tok.startswith("DAU_")
        ly_do: List[str] = []

        if is_tone:
            qd, raw_info = tao_quy_dao_dau_thanh_doc_lap(
                tok,
                co_chu_mm=u_mm,
                phien_ban=ver,
                he_so_rong=w_scale,
                nguon_datn=nguon_eff,
            )
            tl = qd.meta["ti_le_chu_viet"]
            xy_r = raw_info["xy_read"]
            err_proc = _procrustes_no_rot_err_mm(xy_r, raw_info["xy_canon"], raw_info["s_tone"]) if dong_dang_check else 0.0
            dz = float(np.max(np.abs(_robot_to_reading_canon(qd.xyz_mm, paper_xy, 0.0)[1] - raw_info["z_canon"])))
            drpy = float(np.max(np.abs(qd.rpy_deg - raw_info["rpy_canon"])))
            if kiem_c6_day_du:
                dense_ref = np.column_stack([raw_info["dense_xyz"], raw_info["dense_rpy"], raw_info["dense_t"]])
                b1_scaled = _measure_scaled_b1(qd, ver, dense_ref=dense_ref, d1_step_mm=0.0)
                b3x_max = float(b1_scaled["b3x_max_deg"])
                b1_z_raw = float(b1_scaled["b1_z_max_mm"])
                b1_z_scaled = float(b1_scaled["b1_z_max_mm"])
            else:
                b3x_max, b1_z_raw, b1_z_scaled = 0.0, 0.0, 0.0
            dung_2c = False

            w_out = float(tl["w_mm"])
            h_out = float(tl["h_mm"])
            target_h = 0.22 * u_mm if tok == "DAU_NANG" else 0.5 * u_mm
            sai_so_h = abs(max(w_out, h_out) - target_h)
            chieu_cao_ok = sai_so_h <= 0.05 * u_mm
            khe_ho_min_mm = float("nan")
            khe_ho_min_u = float("nan")
            khe_ho_ok = True
        else:
            qd = tao_quy_dao_ti_le_chu_viet(
                tok,
                co_chu_mm=u_mm,
                vi_tri_giay={"kho_giay": "FREE"},
                cfg={"phien_ban_xu_ly_anh": ver, "he_so_rong": w_scale, "nguon_datn": nguon_eff},
            )
            tl = qd.meta["ti_le_chu_viet"]
            rec = tl["char_records"][0]
            g_base = lay_ky_tu_chuan(rec["base_tok"], ver)
            xy_r, z_r, rpy_r = _ve_giay_chuan(qd, _giay_thuc(qd), g_base["rpy_deg"][0])
            i0, i1 = rec["base_idx_range"]
            err_proc = _procrustes_no_rot_err_mm(xy_r[i0:i1], g_base["xy_read"], rec["scale_factor"]) if dong_dang_check else 0.0
            dz = float(np.max(np.abs(z_r[i0:i1] - g_base["z_abs"])))
            drpy = float(np.max(np.abs(rpy_r[i0:i1] - g_base["rpy_deg"])))

            if kiem_c6_day_du:
                c6_raw = _measure_c6_raw_glyph(tok, ver)
                b3x_max = float(c6_raw["b3x_max_deg"])
                dung_2c = bool(c6_raw["dung_2c"])
                b1_z_raw = float(c6_raw["b1_z_raw_max_mm"])
                b1_scaled = _measure_scaled_b1(
                    qd,
                    ver,
                    d1_step_mm=0.0 if ver == "V42.5" else float(c6_raw.get("d1_step_mm", 3.0)),
                )
                b1_z_scaled = float(b1_scaled["b1_z_max_mm"])
            else:
                b3x_max, dung_2c, b1_z_raw, b1_z_scaled = 0.0, False, 0.0, 0.0

            target_h = float(rec["muc_tieu_cao_u"]) * u_mm
            h_out = float(rec["thuc_te_cao_mm"])
            sai_so_h = abs(h_out - target_h)
            chieu_cao_ok = sai_so_h <= 0.05 * u_mm

            bc_a1 = bo_cuc_va_ghep_ti_le(f"{tok}A", u_mm, ver, he_so_rong=w_scale, tu_xuong_dong=False)
            bc_a2 = bo_cuc_va_ghep_ti_le(f"A{tok}", u_mm, ver, he_so_rong=w_scale, tu_xuong_dong=False)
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
        # 19/12 (Claude): do an but tinh theo MAT GIAY that (paper_z / paper_plane + z_offset), khong theo z = 0.
        # 19/12 09:35: vi tri giay that nam o meta["vi_tri_giay"] (ti_le_chu_viet/ghep_chu); meta["cfg"] chi la du phong.
        _cfg = _giay_thuc(qd)
        _pl = _cfg.get("paper_plane") or {}
        if _pl.get("enabled"):
            _z_mat = (float(_pl.get("a", 0.0)) * qd.xyz_mm[:, 0] + float(_pl.get("b", 0.0)) * qd.xyz_mm[:, 1]
                      + float(_pl.get("c", 0.0)))
        else:
            _z_mat = np.full(len(qd.xyz_mm), float(_cfg.get("paper_z_robot_mm", 0.0)))
        _z_mat = _z_mat + float(_cfg.get("z_offset_mm", 0.0))
        do_an_but_max = float(np.max(_z_mat - qd.xyz_mm[:, 2]))

        c6_ok = (b3x_max <= 1.0 + 1e-9) and (not dung_2c) and (b1_z_raw <= 1.60 + 1e-9) and (b1_z_scaled <= 1.60 + 1e-9)
        dong_dang_ok = (err_proc <= 0.01) and (dz <= 1e-6) and (drpy <= 1e-6)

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
        if do_an_but_max > 8.0 + 1e-6:
            ly_do.append(f"an_but={do_an_but_max:.2f}mm>8mm duoi mat giay (z_min={z_min:.2f})")
        if not chieu_cao_ok:
            ly_do.append(f"Sai_cao={sai_so_h:.2f}mm")
        if not khe_ho_ok:
            ly_do.append(f"Khe_ho={khe_ho_min_u:.3f}u<0.3u")

        dat_tat_ca = len(ly_do) == 0
        doc_nguoc_ok = False
        doc_nguoc_xyz = float("nan")
        doc_nguoc_t = float("nan")
        cot_t_meta: Dict[str, Any] = {}
        qd_export = qd
        if dat_tat_ca and che_do_lap_lich_cot_t is not None and str(che_do_lap_lich_cot_t).strip():
            try:
                qd_export, cot_t_meta = gan_cot_t_theo_lap_lich(
                    qd,
                    str(che_do_lap_lich_cot_t).strip(),
                    v_max_rps=v_max_rps,
                    a_max_rps2=a_max_rps2,
                    nguon_datn=nguon_eff,
                )
            except Exception as exc_t:
                dat_tat_ca = False
                ly_do.append(f"Cot_t_lap_lich: {exc_t}")

        xlsx_path = excel_root / f"{tok}.xlsx"
        if dat_tat_ca:
            _ghi_xlsx_quydao(qd_export, xlsx_path, spec)
            rt = kiem_tra_doc_nguoc_xlsx(qd_export, xlsx_path, spec)
            doc_nguoc_ok = bool(rt["ok"])
            doc_nguoc_xyz = float(rt.get("max_xyz_mm", float("nan")))
            doc_nguoc_t = float(rt.get("max_t_s", float("nan")))
            if not doc_nguoc_ok:
                dat_tat_ca = False
                ly_do.append(str(rt.get("reason", "Loi doc nguoc")))
                if xlsx_path.exists():
                    xlsx_path.unlink()
            elif fk_mod is not None:
                from .thoi_gian_thuc import (doc_nguoc_thoi_gian_thuc, ghi_xlsx_thoi_gian_thuc,
                                             kiem_tu_the_dau_but, tao_chuoi_thoi_gian_thuc)
                try:
                    if qd_export.q_deg is None:
                        raise RuntimeError("thieu q_deg")
                    giay_z = _z_mat if len(_z_mat) == len(qd_export.xyz_mm) else float(np.median(_z_mat))
                    kt = kiem_tu_the_dau_but(qd_export.xyz_mm, qd_export.rpy_deg, qd_export.q_deg, fk_mod, giay_z_mm=giay_z)
                    ch = tao_chuoi_thoi_gian_thuc(qd_export.q_deg, qd_export.t_s, fk_mod, rpy_dau_deg=qd_export.rpy_deg[0])
                    ghi_xlsx_thoi_gian_thuc(xlsx_path, ch, spec["header"], spec["sheet_name"], spec.get("number_format"))
                    rt2 = doc_nguoc_thoi_gian_thuc(xlsx_path, ch, spec["sheet_name"])
                    tg_ok = bool(kt["dat"] and rt2["ok"])
                    cot_t_meta = dict(cot_t_meta, thoi_gian_thuc_10ms=True, so_dong_10ms=rt2["rows"],
                                      dau_but_lech_mm=kt["lech_vi_tri_mm"], dau_but_lech_deg=kt["lech_huong_deg"],
                                      truc_but_xuong=kt["truc_but_huong_xuong"])
                    if not tg_ok:
                        raise RuntimeError(f"kiem dau but/doc nguoc 10 ms truot: {kt} {rt2}")
                    doc_nguoc_xyz = float(rt2["max_lech"])
                    _kiem_rpy_hoac_loi(xlsx_path, None, spec, nguon_eff, cot_t_meta)
                    exported_files.append(xlsx_path)
                except Exception as exc_tg:
                    dat_tat_ca = False
                    doc_nguoc_ok = False
                    ly_do.append(f"Thoi_gian_thuc_10ms: {exc_tg}")
                    if xlsx_path.exists():
                        xlsx_path.unlink()
            else:
                try:
                    _kiem_rpy_hoac_loi(xlsx_path, qd_export.q_deg, spec, nguon_eff, cot_t_meta)
                    exported_files.append(xlsx_path)
                except Exception as exc_rpy:
                    dat_tat_ca = False
                    doc_nguoc_ok = False
                    ly_do.append(f"RPY_dau_but: {exc_rpy}")

        rows_report.append(
            {
                "ky_tu": tok,
                "loai": "DAU_THANH" if is_tone else "CHU_CAI",
                "phien_ban": ver,
                "nguon_datn": nguon_eff,
                "kieu_lenh": cot_t_meta.get("kieu_lenh", ""),
                "u_mm": u_mm,
                "he_so_rong": w_scale,
                "so_diem": len(qd_export),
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
                "che_do_lap_lich_cot_t": cot_t_meta.get("che_do_lap_lich", ""),
                "thoi_gian_cot_t_s": cot_t_meta.get("thoi_gian_cot_t_s", round(float(qd_export.t_s[-1] - qd_export.t_s[0]), 6)),
                "so_move_fw": cot_t_meta.get("n_segments", ""),
                "fw_move_ok": cot_t_meta.get("fw_move_ok", ""),
                "dz_s_mm": "" if "max_dz_s_mm" not in cot_t_meta else round(float(cot_t_meta["max_dz_s_mm"]), 6),
                "dxy_s_mm": "" if "max_dxy_s_mm" not in cot_t_meta else round(float(cot_t_meta["max_dxy_s_mm"]), 6),
                "doc_nguoc_ok": doc_nguoc_ok,
                "thoi_gian_thuc_10ms": bool(cot_t_meta.get("thoi_gian_thuc_10ms", False)),
                "so_dong_10ms": cot_t_meta.get("so_dong_10ms", ""),
                "dau_but_lech_mm": "" if "dau_but_lech_mm" not in cot_t_meta else f"{cot_t_meta['dau_but_lech_mm']:.2e}",
                "dau_but_lech_deg": "" if "dau_but_lech_deg" not in cot_t_meta else f"{cot_t_meta['dau_but_lech_deg']:.2e}",
                "doc_nguoc_max_xyz_mm": "" if np.isnan(doc_nguoc_xyz) else f"{doc_nguoc_xyz:.2e}",
                "doc_nguoc_max_t_s": "" if np.isnan(doc_nguoc_t) else f"{doc_nguoc_t:.2e}",
                "rpy_dau_but_ok": cot_t_meta.get("rpy_dau_but_ok", ""),
                "rpy_lech_huong_deg": "" if "rpy_lech_huong_deg" not in cot_t_meta else f"{cot_t_meta['rpy_lech_huong_deg']:.2e}",
                "rpy_lech_vi_tri_mm": "" if "rpy_lech_vi_tri_mm" not in cot_t_meta else f"{cot_t_meta['rpy_lech_vi_tri_mm']:.2e}",
                "da_xuat_xlsx": dat_tat_ca,
                "dat_tat_ca": dat_tat_ca,
                "ly_do_truot": "; ".join(ly_do),
            }
        )
        gc.collect()

    csv_path = out_root / "BAO_CAO_KIEM.csv"
    with csv_path.open("w", encoding="utf-8-sig", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(rows_report[0].keys()))
        writer.writeheader()
        writer.writerows(rows_report)

    passed = sum(1 for r in rows_report if r["dat_tat_ca"])
    total = len(rows_report)

    zip_out: Optional[Path] = None
    if tao_zip and exported_files:
        _hau_to = "_thoi_gian_thuc_10ms" if thoi_gian_thuc_10ms else ""
        zip_out = Path(zip_path) if zip_path is not None else (out_root / f"file_excel_bang_chu_co{u_mm:g}{_hau_to}.zip")
        zip_out.parent.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(zip_out, "w", compression=zipfile.ZIP_DEFLATED) as zout:
            zout.writestr("file_excel_bang_chu/", b"")
            for p in sorted(exported_files, key=lambda x: x.name):
                zout.write(p, arcname=f"file_excel_bang_chu/{p.name}")
            zout.write(csv_path, arcname="BAO_CAO_KIEM.csv")

    return {
        "ok": passed == total,
        "phien_ban": ver,
        "nguon_datn": nguon_eff,
        "co_chu_mm": u_mm,
        "he_so_rong": w_scale,
        "che_do_lap_lich_cot_t": che_do_lap_lich_cot_t,
        "thoi_gian_thuc_10ms": bool(thoi_gian_thuc_10ms),
        "total": total,
        "passed": passed,
        "failed": total - passed,
        "out_dir": str(out_root),
        "excel_dir": str(excel_root),
        "csv_path": str(csv_path),
        "zip_path": str(zip_out) if zip_out is not None and zip_out.is_file() else None,
        "files": [str(p) for p in exported_files],
        "failed_tokens": [(r["ky_tu"], r["ly_do_truot"]) for r in rows_report if not r["dat_tat_ca"]],
        "rows_report": rows_report,
    }


__all__ = [
    "DANH_SACH_34_KY_TU_CHUAN",
    "SAMPLE_ZIP_DEFAULT",
    "doc_cau_truc_mau_excel",
    "gan_cot_t_theo_lap_lich",
    "kiem_tra_doc_nguoc_xlsx",
    "xuat_bo_excel_theo_co_chu",
    "xuat_quydao_ra_xlsx",
]
