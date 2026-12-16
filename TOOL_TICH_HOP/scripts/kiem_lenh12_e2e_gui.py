"""Kiểm đầu-cuối (E2E) trên giao diện AppTichHop thật:
Mở tool sạch ở chế độ mặc định ('Viết nhanh nhất'), bấm 'Chạy kiểm tra đầy đủ' cho 15 bài + các ca lỗi,
ghi kết quả từng bước vào `TOOL_TICH_HOP/results/A3_lenh12_e2e_gui.csv`.
"""
from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")
os.environ.setdefault("TCL_LIBRARY", r"C:\Users\ADMIN\AppData\Local\Programs\Python\Python314\tcl\tcl8.6")
os.environ.setdefault("TK_LIBRARY", r"C:\Users\ADMIN\AppData\Local\Programs\Python\Python314\tcl\tk8.6")

import csv
import gc
from pathlib import Path
import sys
import time
import tkinter as tk
from typing import Any, Dict, List

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from app import AppTichHop  # noqa: E402
from scripts.kiem_lenh09c_cung_s_va_b1 import CASES  # noqa: E402


def _reset_ui_defaults(ui: AppTichHop) -> None:
    ui.var_chuoi.set("HOA")
    ui.var_co_chu.set("40")
    ui.var_he_so_rong.set("")
    ui.var_kc_chu.set("")
    ui.var_kc_tu.set("")
    ui.var_kc_dong.set("")
    ui.var_giay_x.set("")
    ui.var_giay_y.set("")
    ui.var_giay_z.set("")
    ui.var_plan_mode.set(ui.PLAN_FAST_LABEL)
    ui.var_xla_version.set(ui.XLA_V425_LABEL)
    ui.var_bu_truoc.set(False)
    ui.var_excel_theo_lap_lich.set(True)


def main() -> int:
    rows: List[Dict[str, Any]] = []
    root = tk.Tk()
    root.withdraw()
    try:
        ui = AppTichHop(root, raise_errors=False)

        # 1) 15 ca ĐẠT (A, HOA, HOA_QUA, B1..B12)
        for idx, (cid, txt, u) in enumerate(CASES, start=1):
            _reset_ui_defaults(ui)
            ui.var_chuoi.set(txt)
            ui.var_co_chu.set(f"{u:g}")
            t0 = time.perf_counter()
            kl = ui.on_chay_kiem_tra_day_du()
            dt = time.perf_counter() - t0
            ht = ui.hien_thi or {}
            b1 = ht.get("b1") or {}
            kh = ui.ke_hoach
            ok_4_steps = bool(kl.get("ok")) and all(ui.step_states[s] == "ok" for s in (1, 2, 3, 4))
            rows.append(
                {
                    "ca_id": cid,
                    "loai_kiem": "DAT_CHUAN",
                    "chuoi": txt,
                    "u_mm": u,
                    "giay_x_mm": "",
                    "bo_lap_lich": ui.var_plan_mode.get(),
                    "step1": ui.step_states[1],
                    "step2": ui.step_states[2],
                    "step3": ui.step_states[3],
                    "step4": ui.step_states[4],
                    "step5": ui.step_states[5],
                    "ok": bool(kl.get("ok")),
                    "failed_step": kl.get("failed_step") or "",
                    "tong_thoi_gian_s": round(float(kh.duration_s), 3) if kh else "",
                    "so_move": int(kh.n_segments) if kh else "",
                    "b1_z_max_mm": round(float(((b1.get("z_mm") or {}).get("max")) or 0.0), 4),
                    "dat_c6_v31": ht.get("dat_c6_v31"),
                    "tcp_rms_khong_mm": round(float(kl["tcp_rms_khong_mm"]), 4) if kl.get("tcp_rms_khong_mm") is not None else "",
                    "tcp_rms_lqg_mm": round(float(kl["tcp_rms_lqg_mm"]), 4) if kl.get("tcp_rms_lqg_mm") is not None else "",
                    "co_ly_do": True,
                    "co_cach_sua": True,
                    "thong_bao_ket_luan": str(ui.var_ket_luan.get()).replace("\n", " | "),
                    "dat_mong_doi": ok_4_steps,
                    "elapsed_gui_s": round(dt, 2),
                }
            )
            print(f"[E2E {idx:02d}/15] {cid:7s} steps=({ui.step_states[1]},{ui.step_states[2]},{ui.step_states[3]},{ui.step_states[4]}) B1_Z={rows[-1]['b1_z_max_mm']} t={rows[-1]['tong_thoi_gian_s']}s gui={dt:.1f}s ok={ok_4_steps}", flush=True)
            gc.collect()

        # 2) Ca báo ĐỎ bắt buộc có lý do + "Cách sửa:"
        err_cases = [
            ("ERR_RONG", "", "40", "", 1, "Chuỗi rỗng -> Bước 1 đỏ"),
            ("ERR_KY_TU_LA", "A@1", "40", "", 1, "Ký tự ngoài bộ chữ -> Bước 1 đỏ"),
            ("ERR_TAM_VOI", "HOA QUẢ", "120", "620", 2, "Vượt tầm với robot -> Bước 2 đỏ"),
        ]
        for cid, txt, u_str, gx_str, exp_fail_step, desc in err_cases:
            _reset_ui_defaults(ui)
            ui.var_chuoi.set(txt)
            ui.var_co_chu.set(u_str)
            ui.var_giay_x.set(gx_str)
            t0 = time.perf_counter()
            kl = ui.on_chay_kiem_tra_day_du()
            dt = time.perf_counter() - t0
            msg = str(ui.var_ket_luan.get())
            has_reason = ("KHÔNG ĐẠT" in msg) and bool(kl.get("reasons"))
            has_remedy = ("Cách sửa:" in msg) and bool(kl.get("remedies"))
            ok_exp = (not kl.get("ok")) and (kl.get("failed_step") == exp_fail_step) and (ui.step_states[exp_fail_step] == "fail") and has_reason and has_remedy
            rows.append(
                {
                    "ca_id": cid,
                    "loai_kiem": "BAO_DO_CHU_DONG",
                    "chuoi": txt,
                    "u_mm": u_str,
                    "giay_x_mm": gx_str,
                    "bo_lap_lich": ui.var_plan_mode.get(),
                    "step1": ui.step_states[1],
                    "step2": ui.step_states[2],
                    "step3": ui.step_states[3],
                    "step4": ui.step_states[4],
                    "step5": ui.step_states[5],
                    "ok": bool(kl.get("ok")),
                    "failed_step": kl.get("failed_step") or "",
                    "tong_thoi_gian_s": "",
                    "so_move": "",
                    "b1_z_max_mm": "",
                    "dat_c6_v31": "",
                    "tcp_rms_khong_mm": "",
                    "tcp_rms_lqg_mm": "",
                    "co_ly_do": has_reason,
                    "co_cach_sua": has_remedy,
                    "thong_bao_ket_luan": msg.replace("\n", " | "),
                    "dat_mong_doi": ok_exp,
                    "elapsed_gui_s": round(dt, 2),
                }
            )
            print(f"[E2E ERR] {cid:14s} fail_step={kl.get('failed_step')} reason={has_reason} remedy={has_remedy} ok={ok_exp}", flush=True)
    finally:
        root.destroy()

    out_csv = TOOL_ROOT / "results" / "A3_lenh12_e2e_gui.csv"
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with out_csv.open("w", encoding="utf-8-sig", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    n_ok = sum(1 for r in rows if r["dat_mong_doi"])
    print(f"E2E SUMMARY: {n_ok}/{len(rows)} ca dat mong doi -> {out_csv}")
    return 0 if n_ok == len(rows) else 1


if __name__ == "__main__":
    raise SystemExit(main())
