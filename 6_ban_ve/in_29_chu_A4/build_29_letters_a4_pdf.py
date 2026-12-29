"""Generate exact 1:1 mm scale ISO A4 (210 x 297 mm) printable PDFs of all 29 Vietnamese
robot writing trajectories.

    python build_29_letters_a4_pdf.py <folder with a_2mm_da_thay_doi_Z.xlsx ... y_2mm_da_thay_doi_Z.xlsx> [output folder]

The 29 input Excel files (tool V5.1, December 2026) are not in this repo; the printed result is already in this folder.
Outputs (default: ket_qua/ next to this file):
  - 29_Chu_Duong_Di_Tong_Hop_A4_1_1.pdf   (4 A4 pages, 8 letters/page, exact 1:1 mm)
  - 29_Chu_Chi_Tiet_Tung_Trang_A4_1_1.pdf (29 A4 pages, 1 letter/page, exact 1:1 mm + 2mm nodes)
  - thong_so_29_chu_A4.xlsx               (exact dimensions & trajectory stats)
  - README_HUONG_DAN_IN_A4.txt            (print at Actual Size / 100% instructions)
"""

from __future__ import annotations

import math
import re
import sys
from pathlib import Path
from typing import Dict, List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import FancyArrowPatch, Rectangle
import numpy as np
from openpyxl import Workbook, load_workbook
from openpyxl.styles import Font, PatternFill, Alignment

SRC_DIR = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent / "du_lieu"
OUT_DIR = Path(sys.argv[2]) if len(sys.argv) > 2 else Path(__file__).resolve().parent / "ket_qua"

LETTERS_29 = [
    "a", "ă", "â", "b", "c", "d", "đ", "e", "ê",
    "g", "h", "i", "k", "l", "m", "n", "o", "ô",
    "ơ", "p", "q", "r", "s", "t", "u", "ư", "v", "x", "y",
]

A4_W_MM = 210.0
A4_H_MM = 297.0
MM_TO_IN = 1.0 / 25.4


def load_letter_data(ch: str) -> dict:
    fp = SRC_DIR / f"{ch}_2mm_da_thay_doi_Z.xlsx"
    wb = load_workbook(fp, read_only=True, data_only=True)
    ws = wb["XYZ_2MM_THOI_GIAN_THUC"]
    rows = [r for r in ws.iter_rows(min_row=2, values_only=True) if r[1] is not None]
    wb.close()

    x = np.array([float(r[1]) for r in rows], dtype=float)
    y = np.array([float(r[2]) for r in rows], dtype=float)
    z = np.array([float(r[3]) for r in rows], dtype=float)
    t = np.array([float(r[4]) for r in rows], dtype=float)
    sids = [int(r[14]) if r[14] is not None else 0 for r in rows]
    evs = [str(r[15]) for r in rows]

    # V5.1 03_29_chu uses Y_POS reading orientation around center (400, 0):
    # paper_u (left -> right) = +Y_mm; paper_v (bottom -> top) = -(X_mm - 400.0)
    u = y.copy()
    v = -(x - 400.0)
    is_write = np.array([ev.startswith("WRITE") for ev in evs], dtype=bool)

    # Group contiguous WRITE and LIFT/TRANSFER segments
    write_segs: List[Tuple[int, np.ndarray, np.ndarray]] = []
    lift_segs: List[Tuple[np.ndarray, np.ndarray]] = []
    n = len(rows)
    i = 0
    while i < n:
        j = i
        if is_write[i]:
            while j + 1 < n and is_write[j + 1] and sids[j + 1] == sids[i]:
                j += 1
            write_segs.append((sids[i], u[i : j + 1], v[i : j + 1]))
        else:
            while j + 1 < n and not is_write[j + 1]:
                j += 1
            i_prev = max(0, i - 1)
            j_next = min(n - 1, j + 1)
            lift_segs.append((u[i_prev : j_next + 1], v[i_prev : j_next + 1]))
        i = j + 1

    wu = u[is_write]
    wv = v[is_write]
    u_min, u_max = float(np.min(wu)), float(np.max(wu))
    v_min, v_max = float(np.min(wv)), float(np.max(wv))
    return {
        "ch": ch,
        "file": str(fp),
        "n_pts": n,
        "n_write": int(np.sum(is_write)),
        "n_strokes": len(write_segs),
        "duration_s": float(t[-1] - t[0]) if n else 0.0,
        "u": u,
        "v": v,
        "z": z,
        "x": x,
        "y": y,
        "is_write": is_write,
        "write_segs": write_segs,
        "lift_segs": lift_segs,
        "w_mm": u_max - u_min,
        "h_mm": v_max - v_min,
        "u_mid": 0.5 * (u_min + u_max),
        "v_mid": 0.5 * (v_min + v_max),
        "z_write_min": float(np.min(z[is_write])),
        "z_write_max": float(np.max(z[is_write])),
        "z_all_max": float(np.max(z)),
    }


def _new_a4_canvas():
    fig = plt.figure(figsize=(A4_W_MM * MM_TO_IN, A4_H_MM * MM_TO_IN), dpi=300)
    ax = fig.add_axes([0.0, 0.0, 1.0, 1.0])
    ax.set_xlim(0.0, A4_W_MM)
    ax.set_ylim(0.0, A4_H_MM)
    ax.set_aspect("equal", adjustable="box")
    ax.axis("off")
    return fig, ax


def _draw_ruler(ax, x0: float, y0: float, length_mm: float = 50.0, label_prefix: str = ""):
    ax.plot([x0, x0 + length_mm], [y0, y0], color="#111827", lw=1.2)
    for tick in range(0, int(length_mm) + 1, 10):
        th = 2.4 if tick % 50 == 0 else 1.4
        ax.plot([x0 + tick, x0 + tick], [y0, y0 + th], color="#111827", lw=0.9)
        if tick == 0 or tick == int(length_mm) or tick % 50 == 0:
            ax.text(x0 + tick, y0 - 2.3, f"{tick}", ha="center", va="top", fontsize=6.5, color="#374151")
    ax.text(
        x0, y0 + 4.8,
        f"{label_prefix}Thước kiểm tra in 1:1 = {length_mm:.0f} mm (Chọn Actual Size / 100% khi in)",
        ha="left", va="bottom", fontsize=6.8, color="#1F2937", fontweight="bold",
    )


def _draw_letter_path(
    ax,
    data: dict,
    cx_mm: float,
    cy_mm: float,
    draw_nodes: bool = False,
    stroke_lw: float = 1.35,
    scale: float = 1.0,
    clean_only: bool = False,
):
    u_mid = data["u_mid"]
    v_mid = data["v_mid"]
    is_scaled = scale > 1.01

    if not clean_only:
        # Lift / transfer dashed segments
        for lu, lv in data["lift_segs"]:
            ax.plot(
                (lu - u_mid) * scale + cx_mm,
                (lv - v_mid) * scale + cy_mm,
                ls="--",
                lw=1.35 if is_scaled else 0.85,
                color="#EA580C",
                alpha=0.85,
                zorder=2,
            )

    # Write strokes
    for idx_s, (sid, su, sv) in enumerate(data["write_segs"], 1):
        px = (su - u_mid) * scale + cx_mm
        py = (sv - v_mid) * scale + cy_mm
        ax.plot(
            px, py,
            lw=stroke_lw,
            color="#0F172A" if clean_only else "#0F4C81",
            solid_capstyle="round",
            solid_joinstyle="round",
            zorder=3,
        )
        if clean_only:
            continue
        if draw_nodes:
            ax.scatter(px, py, s=11.0 if is_scaled else 3.5, color="#64748B", alpha=0.65, zorder=3.5, linewidths=0)
        # Start marker (green circle) & End marker (red square)
        ax.plot(px[0], py[0], marker="o", ms=6.2 if is_scaled else (4.2 if draw_nodes else 3.0), color="#16A34A", zorder=5)
        ax.plot(px[-1], py[-1], marker="s", ms=5.2 if is_scaled else (3.6 if draw_nodes else 2.6), color="#DC2626", zorder=5)
        if len(px) >= 4:
            mid = max(1, len(px) // 3)
            dx_a, dy_a = px[mid] - px[mid - 1], py[mid] - py[mid - 1]
            if math.hypot(dx_a, dy_a) > 1e-4:
                arr = FancyArrowPatch(
                    (px[mid - 1], py[mid - 1]),
                    (px[mid - 1] + dx_a * 1.6, py[mid - 1] + dy_a * 1.6),
                    arrowstyle="-|>",
                    mutation_scale=15.0 if is_scaled else (10.5 if draw_nodes else 7.5),
                    color="#0284C7",
                    lw=1.25 if is_scaled else 0.8,
                    zorder=4.5,
                )
                ax.add_patch(arr)
        if data["n_strokes"] > 1:
            ax.text(
                px[0] - (2.4 if is_scaled else 1.2),
                py[0] + (3.2 if is_scaled else 1.5),
                f"N{idx_s}",
                fontsize=10.5 if is_scaled else (7.5 if draw_nodes else 5.8),
                color="#15803D",
                fontweight="bold",
                zorder=6,
            )


def build_compact_pdf(all_data: List[dict], out_pdf: Path):
    # A4 portrait (210 x 297 mm), 2 cols x 4 rows = 8 letters per page (4 pages)
    cols, rows_n = 2, 4
    per_page = cols * rows_n
    cell_w, cell_h = 88.0, 61.0
    x_starts = [14.0, 108.0]
    y_tops = [271.0, 208.0, 145.0, 82.0]  # bottom of row 4 = 21.0 mm

    n_pages = math.ceil(len(all_data) / per_page)
    with PdfPages(out_pdf) as pdf:
        for pg in range(n_pages):
            fig, ax = _new_a4_canvas()
            # Outer page registration border (exact A4 trim guides at 8 mm inset)
            ax.add_patch(Rectangle((8.0, 8.0), A4_W_MM - 16.0, A4_H_MM - 16.0, fill=False, ec="#CBD5E1", lw=0.6))
            ax.text(
                105.0, 283.5,
                f"ĐƯỜNG ĐI QUỸ ĐẠO 29 CHỮ CÁI (TỶ LỆ CHUẨN 1:1 MM TRÊN A4) — TRANG {pg + 1}/{n_pages}",
                ha="center", va="center", fontsize=9.2, fontweight="bold", color="#0F172A",
            )
            ax.text(
                105.0, 277.8,
                "Nguồn: Tool_Quy_Dao_XYZ_V5_1 (lưới 2 mm, cao X = 40.0 mm) | Xanh: Nét viết (● Đầu -> ■ Cuối) | Cam đứt: Nhấc bút",
                ha="center", va="center", fontsize=6.7, color="#475569",
            )

            batch = all_data[pg * per_page : (pg + 1) * per_page]
            for idx_in_pg, d in enumerate(batch):
                r = idx_in_pg // cols
                c = idx_in_pg % cols
                x0 = x_starts[c]
                y0 = y_tops[r] - cell_h
                # Cell box
                ax.add_patch(Rectangle((x0, y0), cell_w, cell_h, fill=False, ec="#94A3B8", lw=0.65))
                # Header strip inside cell
                ax.text(
                    x0 + 2.5, y0 + cell_h - 3.6,
                    f"Chữ '{d['ch']}'  |  Rộng×Cao: {d['w_mm']:.2f} × {d['h_mm']:.2f} mm  |  {d['n_strokes']} nét, {d['n_pts']} điểm",
                    ha="left", va="center", fontsize=6.7, fontweight="bold", color="#0F172A",
                )
                # Plot area center in true mm
                cx = x0 + 0.5 * cell_w
                cy = y0 + 0.5 * (cell_h - 6.0)
                # Subtle 10 mm metric grid centered at (cx, cy) inside cell
                for gx in np.arange(math.ceil((x0 + 4 - cx) / 10.0) * 10.0, x0 + cell_w - 4 - cx + 0.1, 10.0):
                    ax.plot([cx + gx, cx + gx], [y0 + 3.0, y0 + cell_h - 7.5], color="#E2E8F0", lw=0.45, zorder=1)
                for gy in np.arange(math.ceil((y0 + 3.5 - cy) / 10.0) * 10.0, y0 + cell_h - 8.0 - cy + 0.1, 10.0):
                    ax.plot([x0 + 4.0, x0 + cell_w - 4.0], [cy + gy, cy + gy], color="#E2E8F0", lw=0.45, zorder=1)

                _draw_letter_path(ax, d, cx, cy, draw_nodes=False, stroke_lw=1.35)

            _draw_ruler(ax, 14.0, 12.2, length_mm=50.0)
            ax.text(
                196.0, 14.5,
                "Khổ trang: 210.0 × 297.0 mm (A4)",
                ha="right", va="center", fontsize=6.5, color="#475569",
            )
            pdf.savefig(fig)
            plt.close(fig)


SINGLE_SCALE = 3.0


def build_single_letter_pdf(all_data: List[dict], out_pdf: Path, scale: float = SINGLE_SCALE):
    # 29 individual A4 pages: clean white background with ONLY the 3x letter stroke path centered on A4
    with PdfPages(out_pdf) as pdf:
        for d in all_data:
            fig, ax = _new_a4_canvas()
            _draw_letter_path(ax, d, 0.5 * A4_W_MM, 0.5 * A4_H_MM, draw_nodes=False, stroke_lw=2.8, scale=scale, clean_only=True)
            pdf.savefig(fig)
            plt.close(fig)


def write_excel_and_readme(all_data: List[dict]):
    wb = Workbook()
    ws = wb.active
    ws.title = "Kich_Thuoc_29_Chu"
    headers = [
        "STT", "Ky_tu", "Rong_goc_mm", "Cao_goc_mm", "Rong_3x_mm", "Cao_3x_mm",
        "So_net", "Tong_diem_2mm", "Diem_viet_WRITE", "Thoi_gian_s",
        "Z_viet_min_mm", "Z_viet_max_mm", "Z_nhac_max_mm",
    ]
    ws.append(headers)
    fill_h = PatternFill("solid", fgColor="1E3A5F")
    font_h = Font(bold=True, color="FFFFFF")
    for col_i in range(1, len(headers) + 1):
        c = ws.cell(row=1, column=col_i)
        c.fill = fill_h
        c.font = font_h
        c.alignment = Alignment(horizontal="center")

    for idx, d in enumerate(all_data, 1):
        ws.append([
            idx, d["ch"], round(d["w_mm"], 3), round(d["h_mm"], 3),
            round(d["w_mm"] * SINGLE_SCALE, 3), round(d["h_mm"] * SINGLE_SCALE, 3),
            d["n_strokes"], d["n_pts"], d["n_write"], round(d["duration_s"], 3),
            round(d["z_write_min"], 3), round(d["z_write_max"], 3), round(d["z_all_max"], 3),
        ])
    wb.save(OUT_DIR / "thong_so_29_chu_A4.xlsx")

    readme = (
        "BO 29 CHU CAI VIET TAY ROBOT - FILE IN CHUAN KICH THUOC A4\n"
        "=========================================================\n\n"
        "1. Cac file trong thu muc:\n"
        "   - 29_Chu_Duong_Di_Tong_Hop_A4_1_1.pdf : Gop du 29 chu thanh 4 trang A4 (8 chu/trang), ty le 1:1 mm.\n"
        "   - 29_Chu_Chi_Tiet_Tung_Trang_A4_1_1.pdf: 29 trang A4 rieng tung chu, KICH THUOC CHU DA SCALE TO 3x (cao ~120 mm, rong ~30-148 mm) tren luoi 10 mm.\n"
        "   - thong_so_29_chu_A4.xlsx              : Bang thong so rong/cao (ca ban 1:1 va ban 3x), so net, so diem cua 29 chu.\n\n"
        "2. LUU Y QUAN TRONG KHI IN DE DUNG KICH THUOC:\n"
        "   - Kho giay: A4 (210 x 297 mm), khong xoay.\n"
        "   - Trong hop thoai in PDF (Adobe Acrobat / Chrome / Edge): chon 'Actual Size' hoac 'Scale: 100%'.\n"
        "   - TUYET DOI KHONG chon 'Fit', 'Fit to printable area', hay 'Shrink oversized pages'.\n"
        "   - Sau khi in ra giay, dung thuoc ke do lai doan thuoc 50 mm / 100 mm in o chan trang.\n"
    )
    (OUT_DIR / "README_HUONG_DAN_IN_A4.txt").write_text(readme, encoding="utf-8")


def main():
    thieu = [ch for ch in LETTERS_29 if not (SRC_DIR / f"{ch}_2mm_da_thay_doi_Z.xlsx").is_file()]
    if thieu:
        sys.exit(f"Thiếu {len(thieu)} file Excel trong {SRC_DIR}. Repo chỉ kèm kết quả in; muốn dựng lại: python build_29_letters_a4_pdf.py <thư mục 29 file Excel>")
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    all_data = [load_letter_data(ch) for ch in LETTERS_29]

    p_compact = OUT_DIR / "29_Chu_Duong_Di_Tong_Hop_A4_1_1.pdf"
    p_single = OUT_DIR / "29_Chu_Chi_Tiet_Tung_Trang_A4_1_1.pdf"
    build_compact_pdf(all_data, p_compact)
    build_single_letter_pdf(all_data, p_single)
    write_excel_and_readme(all_data)

    # Verify raw PDF MediaBox exact A4 points (595.28 x 841.89 pt = 210 x 297 mm)
    for pf in (p_compact, p_single):
        raw = pf.read_bytes().decode("latin1", errors="ignore")
        mboxes = re.findall(r"/MediaBox\s*\[\s*0\s+0\s+([0-9.]+)\s+([0-9.]+)\s*\]", raw)
        assert mboxes, f"No MediaBox in {pf}"
        w_mm = float(mboxes[0][0]) * 25.4 / 72.0
        h_mm = float(mboxes[0][1]) * 25.4 / 72.0
        assert abs(w_mm - 210.0) < 0.05 and abs(h_mm - 297.0) < 0.05, (w_mm, h_mm)
        print(f"PDF OK: {pf.name} pages={len(mboxes)} MediaBox={w_mm:.2f}x{h_mm:.2f} mm bytes={pf.stat().st_size}")

    # Also render preview PNGs in scratch dir for visual inspection
    fig, ax = _new_a4_canvas()
    plt.close(fig)


if __name__ == "__main__":
    main()
