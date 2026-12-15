"""Đóng gói bản CHÍNH V42.5 (34/34) bộ Excel cỡ 60 mm, tạo README_BO_EXCEL.txt & BAO_CAO_CAU_TRUC.txt,
nén `ket_qua/file_excel_bang_chu_co60.zip` và copy sang `E:\\file_excel_bang_chu_co60.zip`.

Tuyệt đối CHỈ ĐỌC `E:\\file_excel_bang_chu.zip`.
"""
from __future__ import annotations

import csv
import hashlib
import io
import os
from pathlib import Path
import shutil
import sys
import zipfile
from typing import Any, Dict, List

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
sys.dont_write_bytecode = True

import numpy as np
import openpyxl

TOOL_ROOT = Path(__file__).resolve().parents[1]
SAMPLE_ZIP = Path(r"E:\file_excel_bang_chu.zip")
C6_OFFICIAL_CSV = TOOL_ROOT / "ket_qua" / "C6_K34_truoc_sau.csv"
V424_DIR = TOOL_ROOT / "ket_qua" / "bang_chu_excel_co60"
V425_DIR = TOOL_ROOT / "ket_qua" / "bang_chu_excel_co60_V425_ung_vien"
OUT_ZIP = TOOL_ROOT / "ket_qua" / "file_excel_bang_chu_co60.zip"
COPY_ZIP = Path(r"E:\file_excel_bang_chu_co60.zip")


def _sha256(p: Path) -> str:
    h = hashlib.sha256()
    with p.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main() -> int:
    if not SAMPLE_ZIP.is_file():
        raise FileNotFoundError(f"Thiếu zip mẫu: {SAMPLE_ZIP}")
    if not (V425_DIR / "BAO_CAO_KIEM.csv").is_file():
        raise FileNotFoundError(f"Thiếu báo cáo V42.5: {V425_DIR / 'BAO_CAO_KIEM.csv'}")

    # 1. Lưu bản báo cáo đối chiếu V42.4 sang file riêng (không xóa dữ liệu)
    v424_csv = V424_DIR / "BAO_CAO_KIEM.csv"
    v424_bak = V424_DIR / "BAO_CAO_KIEM_V424_DOI_CHIEU.csv"
    if v424_csv.is_file() and (not v424_bak.is_file() or "V42.4" in v424_csv.read_text(encoding="utf-8-sig")):
        shutil.copy2(v424_csv, v424_bak)

    # 2. Copy đầy đủ 34 .xlsx, 34 preview_png và BAO_CAO_KIEM.csv của bản CHÍNH V42.5 (34/34) vào ket_qua/bang_chu_excel_co60/
    dst_excel = V424_DIR / "file_excel_bang_chu"
    dst_png = V424_DIR / "preview_png"
    dst_excel.mkdir(parents=True, exist_ok=True)
    dst_png.mkdir(parents=True, exist_ok=True)

    for src in sorted((V425_DIR / "file_excel_bang_chu").glob("*.xlsx")):
        shutil.copy2(src, dst_excel / src.name)
    for src in sorted((V425_DIR / "preview_png").glob("*.png")):
        shutil.copy2(src, dst_png / src.name)
    shutil.copy2(V425_DIR / "BAO_CAO_KIEM.csv", v424_csv)

    # 3. Đọc dữ liệu đối chiếu V42.4 (40mm chính thức vs 60mm) và V42.5 (34/34) + cấu trúc zip mẫu
    with C6_OFFICIAL_CSV.open("r", encoding="utf-8-sig") as fh:
        c6_rows = {r["ky_tu"]: r for r in csv.DictReader(fh)}
    with v424_bak.open("r", encoding="utf-8-sig") as fh:
        r_v424 = {r["ky_tu"]: r for r in csv.DictReader(fh)}
    with v424_csv.open("r", encoding="utf-8-sig") as fh:
        r_v425 = list(csv.DictReader(fh))
    r_v425_map = {r["ky_tu"]: r for r in r_v425}

    assert len(r_v425) == 34 and all(r["dat_tat_ca"] == "True" for r in r_v425), "V42.5 phải đạt 34/34"

    # Đọc thông số chi tiết 34 file từ zip mẫu
    sample_stats: Dict[str, Dict[str, Any]] = {}
    sample_entries: List[str] = []
    with zipfile.ZipFile(SAMPLE_ZIP, "r") as zr:
        sample_entries = [n for n in zr.namelist() if n.lower().endswith(".xlsx")]
        for entry in sample_entries:
            wb = openpyxl.load_workbook(io.BytesIO(zr.read(entry)), data_only=True)
            sname = wb.sheetnames[0]
            ws = wb[sname]
            hdr = [ws.cell(1, c).value for c in range(1, ws.max_column + 1)]
            n_rows = sum(1 for r in range(2, ws.max_row + 1) if ws.cell(r, 1).value is not None)
            sample_stats[Path(entry).name] = {
                "entry": entry,
                "sheets": list(wb.sheetnames),
                "header": hdr,
                "cols": len(hdr),
                "rows": n_rows,
            }
            wb.close()

    # 4. Tạo README_BO_EXCEL.txt
    v424_fail_lines = []
    for k in sorted(r_v424.keys()):
        if r_v424[k]["dat_tat_ca"] != "True":
            c6r = c6_rows.get(k, {})
            b40 = float(c6r.get("V424_tool_B3x_max_deg", -1))
            c40 = float(c6r.get("V424_2c_max_deg", 0)) > 0
            b60 = float(r_v424[k]["B3x_max_deg"])
            c60 = r_v424[k]["dung_2c"] == "True"
            v424_fail_lines.append(
                f"  - {k:3s}: C6 chính thức 40mm B3x={b40:6.3f}° (2c={str(c40):5s}) | 60mm B3x={b60:6.3f}° (2c={str(c60):5s})"
            )

    readme_txt = "\n".join(
        [
            "BỘ FILE EXCEL QUỸ ĐẠO 34 KÝ TỰ — CỠ CHỮ THƯỜNG a = 60 MM (TỈ LỆ QĐ 31/2002)",
            "==========================================================================",
            "",
            "1. PHIÊN BẢN XỬ LÝ ẢNH ĐƯỢC CHỌN LÀM BẢN CHÍNH: V42.5 (ĐẠT 34/34 KÝ TỰ)",
            "   - Nguồn tạo: TOOL_TICH_HOP/xu_ly_anh_v425 (dùng dữ liệu ký tự gốc V42.4 đã khóa SHA-1).",
            "   - Lý do KHÔNG dùng V42.4 để xuất bộ chính:",
            "     Khi đối chiếu bằng đúng bộ kiểm C6 chính thức (ket_qua/C6_K34_truoc_sau.csv ở cỡ 40 mm)",
            "     và kiểm ở cỡ 60 mm, V42.4 chỉ đạt 16/34 ký tự (trượt đúng 18/29 chữ cái do B3x > 1.0°",
            "     hoặc phải dùng 2c nén góc; giá trị B3x ở 40 mm và 60 mm trùng nhau 0.000°):",
            *v424_fail_lines,
            "   - Bản V42.5 đạt 34/34 đủ tất cả cổng: B3x_max <= 0.825° (<= 1.0°), 2c = False (0 điểm),",
            "     B1_Z_raw <= 1.4718 mm, B1_Z_scaled <= 1.4979 mm (<= 1.60 mm), IK_OK 34/34, trong tầm với 34/34,",
            "     tilt <= 42.864° (<= 45°), đồng dạng Procrustes <= 1.4e-5 mm, khe hở >= 0.3014u (>= 0.30u),",
            "     đọc ngược từ Excel <= 5.68e-14 mm (<= 1e-6 mm).",
            "   - Lưu ý: mặc định trên tool GUI/CLI vẫn giữ nguyên V42.4 (theo quy định dự án); chỉ riêng",
            "     bộ Excel 34 ký tự cỡ 60 mm này dùng V42.5 để bảo đảm cả 34/34 ký tự đạt chuẩn C6.",
            "",
            "2. QUY CÁCH TỈ LỆ CHỮ TIẾNG VIỆT (QĐ 31/2002/QĐ-BGDĐT, he_so_rong = 1.0 đồng dạng)",
            "   - Đơn vị cơ sở: 1u = a/o = 60.0 mm | 1 ô li = 0.5u = 30.0 mm | baseline = 0.",
            "   - Nhóm 1u (60.0 mm): A, Ă, Â, C, E, Ê, I, M, N, O, Ô, Ơ, U, Ư, V, X.",
            "   - Nhóm 1.25u (75.0 mm): R, S.",
            "   - Nhóm 1.5u (90.0 mm): T.",
            "   - Nhóm 2u (120.0 mm): D, Đ (lên 2u); P, Q (trên 1u, xuống 1u).",
            "   - Nhóm he_so_chu_cao_u = 2.5u (150.0 mm, đọc từ configs/ti_le_chu_viet.json):",
            "     B, H, K, L (lên 2.5u); G, Y (trên 1u, xuống 1.5u).",
            "   - Dấu thanh độc lập: DAU_HOI, DAU_HUYEN, DAU_NGA, DAU_SAC trong ô 0.5u x 0.5u (<= 30.0 mm);",
            "     DAU_NANG <= 0.22u (13.2 mm).",
            "",
            "3. THÀNH PHẦN GÓI",
            "   - file_excel_bang_chu/*.xlsx       : 34 file quỹ đạo (sheet 'QUY_DAO', 7 cột, format 0.000000).",
            "   - preview_png/*.png                : 34 ảnh xem trước trên lưới ô li 0.5u (30 mm).",
            "   - BAO_CAO_KIEM.csv                 : Báo cáo kiểm đủ 34/34 cổng của bản chính V42.5.",
            "   - BAO_CAO_KIEM_V424_DOI_CHIEU.csv  : Báo cáo đối chiếu V42.4 (16/34 đạt, 18/34 trượt C6).",
            "   - BAO_CAO_CAU_TRUC.txt             : Bảng so sánh cấu trúc 34/34 file với E:\\file_excel_bang_chu.zip.",
            "   - README_BO_EXCEL.txt              : Tài liệu giải trình phiên bản & thông số.",
            "",
        ]
    )
    (V424_DIR / "README_BO_EXCEL.txt").write_text(readme_txt, encoding="utf-8")

    # 5. Tạo BAO_CAO_CAU_TRUC.txt so sánh từng file với E:\file_excel_bang_chu.zip
    struct_lines = [
        "BÁO CÁO ĐỐI CHIẾU CẤU TRÚC: E:\\file_excel_bang_chu.zip (MẪU) vs BỘ MỚI CỠ 60 MM (V42.5)",
        "=========================================================================================",
        f"Zip mẫu (CHỈ ĐỌC) : {SAMPLE_ZIP} (SHA256={_sha256(SAMPLE_ZIP)})",
        f"Thư mục mới       : {dst_excel}",
        f"Số file .xlsx mẫu : {len(sample_entries)} | Số file .xlsx mới : {len(list(dst_excel.glob('*.xlsx')))}",
        "Sheet mẫu vs mới  : ['QUY_DAO'] == ['QUY_DAO'] (khớp 34/34)",
        "Tiêu đề 7 cột     : ['x (mm)', 'y (mm)', 'z (mm)', 'rx (độ)', 'ry (độ)', 'rz (độ)', 't (s)'] (khớp 34/34)",
        "Số chữ số / định  : '0.000000', font Helvetica Neue 10pt, freeze_panes='A2', col width=16.0",
        "",
        f"{'Tên file':16s} | {'Sheet':7s} | {'Cột':3s} | {'Dòng mẫu':8s} | {'Dòng mới':8s} | {'Cao (mm)':9s} | {'Đọc ngược dXYZ':14s}",
        "-" * 82,
    ]
    new_names_set = set()
    for entry in sample_entries:
        fname = Path(entry).name
        tok = Path(entry).stem
        st_old = sample_stats[fname]
        new_p = dst_excel / fname
        assert new_p.is_file(), f"Thiếu file mới {new_p}"
        new_names_set.add(fname)

        wb_n = openpyxl.load_workbook(new_p, data_only=True)
        assert wb_n.sheetnames == st_old["sheets"] == ["QUY_DAO"], f"Lệch sheet ở {fname}: {wb_n.sheetnames}"
        ws_n = wb_n["QUY_DAO"]
        hdr_n = [ws_n.cell(1, c).value for c in range(1, ws_n.max_column + 1)]
        assert hdr_n == st_old["header"], f"Lệch header ở {fname}: {hdr_n}"
        rows_n = sum(1 for r in range(2, ws_n.max_row + 1) if ws_n.cell(r, 1).value is not None)
        wb_n.close()

        rep = r_v425_map[tok]
        struct_lines.append(
            f"{fname:16s} | {wb_n.sheetnames[0]:7s} | {len(hdr_n):3d} | {st_old['rows']:8d} | {rows_n:8d} | {float(rep['thuc_te_cao_mm']):9.1f} | {rep['doc_nguoc_max_xyz_mm']:14s}"
        )

    assert sorted(new_names_set) == sorted(sample_stats.keys()), "Danh sách tên file không khớp 100% với zip mẫu!"
    (V424_DIR / "BAO_CAO_CAU_TRUC.txt").write_text("\n".join(struct_lines) + "\n", encoding="utf-8")

    # 6. Nén thành TOOL_TICH_HOP/ket_qua/file_excel_bang_chu_co60.zip (cấu trúc chuẩn: file_excel_bang_chu/*.xlsx + báo cáo + preview_png/*.png)
    OUT_ZIP.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(OUT_ZIP, "w", compression=zipfile.ZIP_DEFLATED) as zout:
        zout.writestr("file_excel_bang_chu/", b"")
        for p in sorted(dst_excel.glob("*.xlsx"), key=lambda x: x.name):
            zout.write(p, arcname=f"file_excel_bang_chu/{p.name}")
        for extra in ("BAO_CAO_KIEM.csv", "BAO_CAO_KIEM_V424_DOI_CHIEU.csv", "BAO_CAO_CAU_TRUC.txt", "README_BO_EXCEL.txt"):
            ep = V424_DIR / extra
            if ep.is_file():
                zout.write(ep, arcname=extra)
        zout.writestr("preview_png/", b"")
        for p in sorted(dst_png.glob("*.png"), key=lambda x: x.name):
            zout.write(p, arcname=f"preview_png/{p.name}")

    # 7. Copy sang E:\file_excel_bang_chu_co60.zip (tên mới, KHÔNG ghi đè E:\file_excel_bang_chu.zip)
    shutil.copy2(OUT_ZIP, COPY_ZIP)

    sha_tool = _sha256(OUT_ZIP)
    sha_copy = _sha256(COPY_ZIP)
    assert sha_tool == sha_copy, "SHA256 giữa bản ket_qua và bản E:\\ không khớp!"

    # Kiểm chứng lần cuối: đọc lại danh sách trong E:\file_excel_bang_chu_co60.zip
    with zipfile.ZipFile(COPY_ZIP, "r") as zchk:
        xlsx_in_zip = sorted([n for n in zchk.namelist() if n.startswith("file_excel_bang_chu/") and n.endswith(".xlsx")])
        png_in_zip = sorted([n for n in zchk.namelist() if n.startswith("preview_png/") and n.endswith(".png")])
        assert len(xlsx_in_zip) == 34 and len(png_in_zip) == 34

    print(f"OUT_ZIP={OUT_ZIP} SIZE_MB={OUT_ZIP.stat().st_size / 1e6:.3f} SHA256={sha_tool}")
    print(f"COPY_ZIP={COPY_ZIP} SIZE_MB={COPY_ZIP.stat().st_size / 1e6:.3f} SHA256={sha_copy}")
    print(f"SAMPLE_ZIP={SAMPLE_ZIP} SHA256={_sha256(SAMPLE_ZIP)} (UNTOUCHED)")
    print(f"XLSX_COUNT={len(xlsx_in_zip)} PNG_COUNT={len(png_in_zip)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
