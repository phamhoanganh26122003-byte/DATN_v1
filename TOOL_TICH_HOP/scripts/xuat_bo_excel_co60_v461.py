"""Xuất bộ Excel 34 ký tự cỡ 60 mm phiên bản `_v461` (động học v461, 4000 xung/vòng, cột t theo PVT Q46 an toàn).

Không ghi đè `E:\\file_excel_bang_chu.zip`, `E:\\file_excel_bang_chu_co60.zip` hoặc
`E:\\file_excel_bang_chu_co60_nhanh.zip`. Chỉ đọc `E:\\file_excel_bang_chu.zip` để kiểm khớp
cấu trúc 7 cột QUY_DAO và kiểm đọc ngược <= 1e-6 mm.
"""
from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")

import hashlib
import io
from pathlib import Path
import shutil
import sys
import zipfile

import matplotlib.pyplot as plt
import numpy as np
import openpyxl

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402
from tich_hop.ti_le_chu_viet import _robot_to_reading_canon  # noqa: E402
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


def _ve_preview_png(tok: str, out_png: Path, u_mm: float = 60.0) -> None:
    if tok.startswith("DAU_"):
        from tich_hop.ti_le_chu_viet import tao_quy_dao_dau_thanh_doc_lap

        qd, _ = tao_quy_dao_dau_thanh_doc_lap(tok, co_chu_mm=u_mm, phien_ban="V42.5", nguon_datn="v461")
    else:
        qd = tao_quy_dao(
            tok,
            co_chu_mm=u_mm,
            vi_tri_giay={"kho_giay": "FREE"},
            cfg={"phien_ban_xu_ly_anh": "V42.5", "nguon_datn": "v461"},
        )
    xy_r, _ = _robot_to_reading_canon(qd.xyz_mm, (400.0, 0.0), 0.0)
    pd = np.asarray(qd.but_xuong, dtype=bool)
    fig, ax = plt.subplots(figsize=(3.2, 3.6), dpi=110)
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, which="both", linestyle=":", linewidth=0.5, alpha=0.6)
    ax.axhline(0.0, color="#64748B", linewidth=0.8, linestyle="--")
    ax.axhline(u_mm, color="#94A3B8", linewidth=0.7, linestyle="--")
    ax.axhline(2.5 * u_mm, color="#94A3B8", linewidth=0.7, linestyle="--")
    for idx in range(len(xy_r) - 1):
        if pd[idx] and pd[idx + 1]:
            ax.plot(xy_r[idx : idx + 2, 0], xy_r[idx : idx + 2, 1], color="#1D4ED8", linewidth=1.8)
    ax.set_title(f"{tok} (a={u_mm:g}mm, v461)", fontsize=9)
    fig.tight_layout()
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png)
    plt.close(fig)


def main() -> int:
    out_dir = TOOL_ROOT / "ket_qua" / "bang_chu_excel_co60_v461"
    zip_out = TOOL_ROOT / "ket_qua" / "file_excel_bang_chu_co60_v461.zip"
    zip_copy = Path(r"E:\file_excel_bang_chu_co60_v461.zip")
    sample_zip = SAMPLE_ZIP_DEFAULT

    res = xuat_bo_excel_theo_co_chu(
        out_dir=out_dir,
        co_chu_mm=60.0,
        he_so_rong=1.0,
        phien_ban="V42.5",
        nguon_datn="v461",
        sample_zip=sample_zip,
        tokens=DANH_SACH_34_KY_TU_CHUAN,
        tao_zip=True,
        zip_path=zip_out,
        kiem_c6_day_du=True,
        che_do_lap_lich_cot_t="viet_nhanh_nhat",
    )

    preview_dir = out_dir / "preview_png"
    for tok in DANH_SACH_34_KY_TU_CHUAN:
        _ve_preview_png(tok, preview_dir / f"{tok}.png", u_mm=60.0)

    spec_sample = doc_cau_truc_mau_excel(sample_zip)
    sample_names = [Path(e).name for e in spec_sample["entries"]]

    struct_lines = [
        f"Mau tham chieu: {sample_zip}",
        f"Bo moi (_v461): {zip_out}",
        f"Tong ky tu: {res['passed']}/{res['total']} dat | nguon=v461 | che_do_cot_t={res.get('che_do_lap_lich_cot_t')}",
        "",
        "tok\tsheet_ok\theader_ok\tn_cols\tdong_mau\tdong_moi\tt_v461_pvt_s\tfmt_A2",
    ]
    sample_info = {}
    if sample_zip.is_file():
        with zipfile.ZipFile(sample_zip, "r") as zf:
            for e in spec_sample["entries"]:
                wb = openpyxl.load_workbook(io.BytesIO(zf.read(e)), data_only=True)
                ws = wb[wb.sheetnames[0]]
                rows_s = [r for r in ws.iter_rows(min_row=2, max_col=7, values_only=True) if r[0] is not None]
                sample_info[Path(e).stem] = len(rows_s)
                wb.close()

    tot_v461_t = 0.0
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
            n_col = ws.max_column
            wb.close()
            if not (sheet_ok and hdr_ok and n_col == 7):
                all_struct_ok = False
            n_old = sample_info.get(tok, -1)
            tot_v461_t += t_new
            struct_lines.append(
                f"{tok}\t{sheet_ok}\t{hdr_ok}\t{n_col}\t{n_old}\t{len(rows_n)}\t{t_new:.4f}\t{fmt_a2}"
            )

    struct_lines.append("")
    struct_lines.append(f"names_match_sample={names_match}")
    struct_lines.append(f"all_struct_ok={all_struct_ok}")
    struct_lines.append(f"tong_thoi_gian_co60_v461_pvt_s={tot_v461_t:.4f}")
    (out_dir / "BAO_CAO_CAU_TRUC.txt").write_text("\n".join(struct_lines) + "\n", encoding="utf-8")

    readme_txt = (
        "BO EXCEL CHU VIET CO 60 mm - PHIEN BAN _V461 (DH v461, 4000 xung/vong, PVT Q46 an toan)\n"
        f"- Nguon dong hoc: v461 (a2=330, d1=134, d4=373, d6=258 mm; q2 in [30, 130] deg; 4000 ppr; NEMA23 45V).\n"
        f"- Tam giay mac dinh: (400, 0, 0) mm; xu ly anh V42.5 + ti le chu viet QD 31/2002.\n"
        f"- So ky tu dat toan bo cong (C6, B1 Z<=1.60, dong dang, IK v461, tam voi, khe ho>=0.3u, PVT Q46 + oracle C = 0 loi, doc nguoc<=1e-6): {res['passed']}/{res['total']}\n"
        f"- Cot t (cot 7) gan theo bo lap lich mac dinh 'viet_nhanh_nhat' (PVT Q46 gioi han NEMA23 45V, dt=10 ms).\n"
        f"- Tong thoi gian cot t 34 file (d2 PVT Q46): {tot_v461_t:.2f} s.\n"
        f"- Cau truc khop mau E:\\file_excel_bang_chu.zip: names_match={names_match}, all_struct_ok={all_struct_ok}.\n"
    )
    (out_dir / "README_BO_EXCEL.txt").write_text(readme_txt, encoding="utf-8")

    with zipfile.ZipFile(zip_out, "w", compression=zipfile.ZIP_DEFLATED) as zout:
        zout.writestr("file_excel_bang_chu/", b"")
        for p in sorted((out_dir / "file_excel_bang_chu").glob("*.xlsx"), key=lambda x: x.name):
            zout.write(p, arcname=f"file_excel_bang_chu/{p.name}")
        zout.writestr("preview_png/", b"")
        for p in sorted(preview_dir.glob("*.png"), key=lambda x: x.name):
            zout.write(p, arcname=f"preview_png/{p.name}")
        zout.write(out_dir / "BAO_CAO_KIEM.csv", arcname="BAO_CAO_KIEM.csv")
        zout.write(out_dir / "BAO_CAO_CAU_TRUC.txt", arcname="BAO_CAO_CAU_TRUC.txt")
        zout.write(out_dir / "README_BO_EXCEL.txt", arcname="README_BO_EXCEL.txt")

    shutil.copy2(zip_out, zip_copy)
    sha_local = _sha256_file(zip_out)
    sha_copy = _sha256_file(zip_copy)
    assert sha_local == sha_copy, f"SHA mismatch: {sha_local} != {sha_copy}"
    print(f"OK {res['passed']}/{res['total']} | tot_d2_pvt_s={tot_v461_t:.2f}s | struct={all_struct_ok}")
    print(f"ZIP_LOCAL={zip_out} ({zip_out.stat().st_size} B) SHA256={sha_local}")
    print(f"ZIP_COPY={zip_copy} ({zip_copy.stat().st_size} B) SHA256={sha_copy}")
    return 0 if (res["ok"] and all_struct_ok) else 1


if __name__ == "__main__":
    raise SystemExit(main())
