"""Xuất bộ Excel 34 ký tự cỡ 60 mm phiên bản `_nhanh` (cột t theo `viet_nhanh_nhat` TOPP).

Không ghi đè `bang_chu_excel_co60/`, `file_excel_bang_chu_co60.zip`, `E:\\file_excel_bang_chu.zip`
hoặc `E:\\file_excel_bang_chu_co60.zip`. Chỉ đọc zip mẫu để kiểm tra khớp 100% cấu trúc 7 cột QUY_DAO.
"""
from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")

import csv
import hashlib
import io
from pathlib import Path
import shutil
import sys
import zipfile

import openpyxl

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.xuat_excel import (  # noqa: E402
    DANH_SACH_34_KY_TU_CHUAN,
    SAMPLE_ZIP_DEFAULT,
    doc_cau_truc_mau_excel,
    xuat_bo_excel_theo_co_chu,
)


def _sha256_file(p: Path) -> str:
    h = hashlib.sha256()
    with p.open("rb") as fh:
        while True:
            blk = fh.read(1 << 20)
            if not blk:
                break
            h.update(blk)
    return h.hexdigest()


def main() -> int:
    out_dir = TOOL_ROOT / "ket_qua" / "bang_chu_excel_co60_nhanh"
    zip_out = TOOL_ROOT / "ket_qua" / "file_excel_bang_chu_co60_nhanh.zip"
    zip_copy = Path(r"E:\file_excel_bang_chu_co60_nhanh.zip")
    sample_zip = SAMPLE_ZIP_DEFAULT

    res = xuat_bo_excel_theo_co_chu(
        out_dir=out_dir,
        co_chu_mm=60.0,
        he_so_rong=1.0,
        phien_ban="V42.5",
        sample_zip=sample_zip,
        tokens=DANH_SACH_34_KY_TU_CHUAN,
        tao_zip=True,
        zip_path=zip_out,
        kiem_c6_day_du=True,
        che_do_lap_lich_cot_t="viet_nhanh_nhat",
    )

    spec_sample = doc_cau_truc_mau_excel(sample_zip)
    sample_names = [Path(e).name for e in spec_sample["entries"]]

    # Kiểm tra từng .xlsx trong zip mới so với zip mẫu + tính tổng thời gian cũ vs mới
    struct_lines = [
        f"Mau tham chieu: {sample_zip}",
        f"Bo moi (_nhanh): {zip_out}",
        f"Tong ky tu: {res['passed']}/{res['total']} dat | che_do_cot_t={res.get('che_do_lap_lich_cot_t')}",
        "",
        "tok\tsheet_ok\theader_ok\tn_cols\tdong_mau\tdong_moi\tt_cu_s\tt_nhanh_s\ttang_toc_x\tfmt_A2",
    ]
    sample_info = {}
    if sample_zip.is_file():
        with zipfile.ZipFile(sample_zip, "r") as zf:
            for e in spec_sample["entries"]:
                wb = openpyxl.load_workbook(io.BytesIO(zf.read(e)), data_only=True)
                ws = wb[wb.sheetnames[0]]
                rows_s = [r for r in ws.iter_rows(min_row=2, max_col=7, values_only=True) if r[0] is not None]
                t_old = float(rows_s[-1][6]) - float(rows_s[0][6]) if rows_s else 0.0
                sample_info[Path(e).stem] = (len(rows_s), t_old)
                wb.close()

    tot_old_t = 0.0
    tot_new_t = 0.0
    old_co60_dir = TOOL_ROOT / "ket_qua" / "bang_chu_excel_co60" / "file_excel_bang_chu"
    all_struct_ok = True
    with zipfile.ZipFile(zip_out, "r") as znew:
        new_xlsx = sorted(n for n in znew.namelist() if n.lower().endswith(".xlsx"))
        new_names = [Path(e).name for e in new_xlsx]
        names_match = sorted(new_names) == sorted(sample_names)
        if not names_match:
            all_struct_ok = False
        for e in new_xlsx:
            tok = Path(e).stem
            wb = openpyxl.load_workbook(io.BytesIO(znew.read(e)), data_only=False)
            ws = wb[wb.sheetnames[0]]
            hdr = [ws.cell(1, c).value for c in range(1, 8)]
            fmt_a2 = str(ws.cell(2, 1).number_format or "")
            rows_n = [r for r in ws.iter_rows(min_row=2, max_col=7, values_only=True) if r[0] is not None]
            t_new = float(rows_n[-1][6]) - float(rows_n[0][6]) if rows_n else 0.0
            sheet_ok = wb.sheetnames == [spec_sample["sheet_name"]]
            hdr_ok = hdr == spec_sample["header"]
            wb.close()

            t_old = float("nan")
            n_old = -1
            old_xlsx = old_co60_dir / f"{tok}.xlsx"
            if old_xlsx.is_file():
                wbo = openpyxl.load_workbook(old_xlsx, data_only=True)
                wso = wbo[wbo.sheetnames[0]]
                ro = [r for r in wso.iter_rows(min_row=2, max_col=7, values_only=True) if r[0] is not None]
                t_old = float(ro[-1][6]) - float(ro[0][6]) if ro else 0.0
                n_old = len(ro)
                wbo.close()
            elif tok in sample_info:
                n_old, t_old = sample_info[tok]

            if not (sheet_ok and hdr_ok and ws.max_column == 7):
                all_struct_ok = False
            speedup = (t_old / t_new) if (t_new > 0 and t_old == t_old) else float("nan")
            if t_old == t_old:
                tot_old_t += t_old
            tot_new_t += t_new
            struct_lines.append(
                f"{tok}\t{sheet_ok}\t{hdr_ok}\t{ws.max_column}\t{n_old}\t{len(rows_n)}\t{t_old:.4f}\t{t_new:.4f}\t{speedup:.2f}\t{fmt_a2}"
            )

    struct_lines.append("")
    struct_lines.append(f"names_match_sample={names_match}")
    struct_lines.append(f"all_struct_ok={all_struct_ok}")
    struct_lines.append(f"tong_thoi_gian_co60_cu_s={tot_old_t:.4f}")
    struct_lines.append(f"tong_thoi_gian_co60_nhanh_s={tot_new_t:.4f}")
    struct_lines.append(f"he_so_nhanh_tong={(tot_old_t / max(tot_new_t, 1e-6)):.2f}x")

    (out_dir / "BAO_CAO_CAU_TRUC.txt").write_text("\n".join(struct_lines) + "\n", encoding="utf-8")
    readme_txt = (
        "BO EXCEL CHU VIET CO 60 mm - PHIEN BAN _NHANH (TOPP viet_nhanh_nhat, V42.5)\n"
        f"- So ky tu dat tat ca cong (C6, B1 Z<=1.60, dong dang, IK, tam voi, khe ho>=0.3u, MOVE=0 loi, doc nguoc<=1e-6): {res['passed']}/{res['total']}\n"
        f"- Cot t (cot 7) gan theo bo lap lich mac dinh 'viet_nhanh_nhat' (TOPP 125 rps / 50 rps^2, dt=10 ms).\n"
        f"- Tong thoi gian 34 file: {tot_new_t:.2f} s (so voi ban co60 cu: {tot_old_t:.2f} s, nhanh hon {(tot_old_t / max(tot_new_t, 1e-6)):.2f}x).\n"
        f"- Cau truc khop mau E:\\file_excel_bang_chu.zip: names_match={names_match}, all_struct_ok={all_struct_ok}.\n"
    )
    (out_dir / "README_BO_EXCEL_NHANH.txt").write_text(readme_txt, encoding="utf-8")

    # Đóng gói lại zip gồm BAO_CAO_KIEM.csv, BAO_CAO_CAU_TRUC.txt, README_BO_EXCEL_NHANH.txt + 34 .xlsx
    with zipfile.ZipFile(zip_out, "w", compression=zipfile.ZIP_DEFLATED) as zout:
        zout.writestr("file_excel_bang_chu/", b"")
        for p in sorted((out_dir / "file_excel_bang_chu").glob("*.xlsx"), key=lambda x: x.name):
            zout.write(p, arcname=f"file_excel_bang_chu/{p.name}")
        zout.write(out_dir / "BAO_CAO_KIEM.csv", arcname="BAO_CAO_KIEM.csv")
        zout.write(out_dir / "BAO_CAO_CAU_TRUC.txt", arcname="BAO_CAO_CAU_TRUC.txt")
        zout.write(out_dir / "README_BO_EXCEL_NHANH.txt", arcname="README_BO_EXCEL_NHANH.txt")

    shutil.copy2(zip_out, zip_copy)
    sha_local = _sha256_file(zip_out)
    sha_copy = _sha256_file(zip_copy)
    assert sha_local == sha_copy, f"SHA mismatch: {sha_local} != {sha_copy}"
    print(f"OK {res['passed']}/{res['total']} | tot_old={tot_old_t:.2f}s -> tot_nhanh={tot_new_t:.2f}s ({tot_old_t/max(tot_new_t,1e-6):.2f}x)")
    print(f"ZIP_LOCAL={zip_out} SHA256={sha_local}")
    print(f"ZIP_COPY={zip_copy} SHA256={sha_copy}")
    return 0 if (res["ok"] and all_struct_ok) else 1


if __name__ == "__main__":
    raise SystemExit(main())
