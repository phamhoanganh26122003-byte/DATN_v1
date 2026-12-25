# -*- coding: utf-8 -*-
"""Đọc Bang_Can_Khoi_Luong_Chi_Tiet_Robot.xlsx và xuất mass_manifest.tsv cho apply_mass_to_solidworks.exe."""

from __future__ import annotations

import os
from collections import OrderedDict
import openpyxl

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROBOT_DIR = os.path.dirname(SCRIPT_DIR)
XLSX_PATH = os.path.join(ROBOT_DIR, "Bang_Can_Khoi_Luong_Chi_Tiet_Robot.xlsx")
MANIFEST_PATH = os.path.join(SCRIPT_DIR, "mass_manifest.tsv")

SKIP_DIRS = {"IN_BAMBU_TOOL_GA_BUT", "KIEM_TRA_TOOL_GA_BUT_10MM", "ban_ve_2D", "cap_nhat_khoi_luong_solidworks", "__pycache__"}


def find_sldprt_files(root: str) -> dict[str, str]:
    part_map: dict[str, str] = {}
    for dp, dns, fns in os.walk(root):
        dns[:] = [d for d in dns if d not in SKIP_DIRS and not d.startswith("backup_")]
        for f in sorted(fns):
            if f.lower().endswith(".sldprt"):
                base = os.path.splitext(f)[0]
                if base in part_map:
                    raise RuntimeError(f"Trùng tên CAD base '{base}': {part_map[base]} và {os.path.join(dp, f)}")
                part_map[base] = os.path.join(dp, f)
    return part_map


def main() -> None:
    if not os.path.isfile(XLSX_PATH):
        raise FileNotFoundError(f"Không tìm thấy Excel: {XLSX_PATH}")

    part_map = find_sldprt_files(ROBOT_DIR)
    wb = openpyxl.load_workbook(XLSX_PATH, data_only=True)
    ws = wb["Can_Khoi_Luong_Robot"]

    groups: OrderedDict[str, list[tuple[int, float | None, float]]] = OrderedDict()
    for r in range(4, 33):
        stt = ws.cell(r, 1).value
        base = ws.cell(r, 3).value
        sl = ws.cell(r, 5).value
        meas_g = ws.cell(r, 6).value
        cad_g = ws.cell(r, 9).value
        if base is None:
            continue
        base_s = str(base).strip()
        qty = int(sl) if sl is not None else 1
        m_val = float(meas_g) if (meas_g is not None and str(meas_g).strip() != "") else None
        c_val = float(cad_g) if cad_g is not None else 0.0
        groups.setdefault(base_s, []).append((qty, m_val, c_val))
        _ = stt

    lines: list[str] = ["cad_base\tcount\ttarget_g\tabs_sldprt_path\tnote"]
    apply_cnt = 0
    skip_cnt = 0
    total_expected_g = 0.0

    for base, entries in groups.items():
        if base not in part_map:
            raise FileNotFoundError(f"Không tìm thấy file .SLDPRT cho '{base}' trong {ROBOT_DIR}")
        abs_path = part_map[base]
        tot_qty = sum(q for q, _, _ in entries)
        weighed = [(q, m) for q, m, _ in entries if m is not None]
        cad_sum = sum(q * c for q, _, c in entries)

        if len(weighed) == 0:
            skip_cnt += 1
            total_expected_g += cad_sum
            lines.append(f"{base}\t{tot_qty}\t-1\t{abs_path}\tSKIP (chua can, giu CAD {cad_sum:.1f}g)")
        elif len(weighed) == tot_qty and all(q == 1 for q, _ in weighed):
            sum_g = sum(m for _, m in weighed)
            avg_g = sum_g / tot_qty
            apply_cnt += 1
            total_expected_g += sum_g
            if tot_qty == 1:
                note = "APPLY"
            else:
                vals_s = "/".join(f"{m:g}" for _, m in weighed)
                note = f"APPLY_AVG ({tot_qty} chiec: [{vals_s}] -> TB {avg_g:.4f}g, tong {sum_g:g}g)"
            lines.append(f"{base}\t{tot_qty}\t{avg_g:.6f}\t{abs_path}\t{note}")
        else:
            # Handle qty>1 or partial weighed rows safely
            sum_g = sum(q * (m if m is not None else c) for q, m, c in entries)
            avg_g = sum_g / tot_qty
            apply_cnt += 1
            total_expected_g += sum_g
            note = f"APPLY_PARTIAL_AVG ({tot_qty} chiec -> TB {avg_g:.4f}g)"
            lines.append(f"{base}\t{tot_qty}\t{avg_g:.6f}\t{abs_path}\t{note}")

    with open(MANIFEST_PATH, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")

    print(f"MANIFEST_OK: {MANIFEST_PATH}")
    print(f"UNIQUE_PARTS={len(groups)} | APPLY={apply_cnt} | SKIP={skip_cnt} | EXPECTED_TOTAL_KG={total_expected_g/1000.0:.4f}")


if __name__ == "__main__":
    main()
