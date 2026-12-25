"""Phân tích và vẽ rung của MỘT lần robot chạy, trong tiến trình riêng (C42, 23/12/2026, Claude).

Vì sao tách riêng: log 23/12 11:22 cho thấy tool khựng 1,1 s khi robot đang chạy; STM32 mất liên lạc quá 200 ms nên tự dừng.
Nạp scipy/matplotlib và vẽ đồ thị giữ khóa Python, chặn luôn luồng nói chuyện với STM32.

    python -m tich_hop.e_robot_that.xem_rung <file.jsonl> [--khong-ve]
Dòng đầu tiên in ra stdout là JSON kết quả (ASCII) để tool đọc; sau đó mở cửa sổ đồ thị. Không ghi file nào.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any, Dict


def tom_tat(r: Dict[str, Any]) -> Dict[str, Any]:
    return {k: v for k, v in r.items() if not k.startswith("_")}


def tao_cua_so(w: Any, r: Dict[str, Any]) -> Any:
    """Dựng đồ thị trong cửa sổ Tk `w` (Tk hoặc Toplevel)."""
    import tkinter as tk
    from tkinter import ttk

    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
    from matplotlib.figure import Figure

    from .du_lieu_robot import ve_mot_lan

    w.title(f"Rung đo bằng encoder: {Path(r['file']).name}")
    w.geometry("1150x720")
    h = ttk.Frame(w, padding=6)
    h.pack(fill=tk.X)
    ttk.Label(h, text="Khớp:").pack(side=tk.LEFT)
    v = tk.StringVar(master=w, value="Tất cả")
    cb = ttk.Combobox(h, textvariable=v, state="readonly", width=8, values=["Tất cả"] + [f"J{j + 1}" for j in range(6)])
    cb.pack(side=tk.LEFT, padx=(4, 12))
    ttk.Label(h, text=f"Chế độ {r['ten_che_do']} · {r['nguon']} · mất {r['mat_mau']} mẫu · "
                      + (f"rung đầu bút {r['rung_dau_but_um']:.1f} µm (tính từ encoder động cơ)." if r.get("rung_dau_but_um") is not None else
                         f"rung góc J1–J5 {r['rung_enc_tong_mrad']:.3f} mrad (encoder động cơ).")).pack(side=tk.LEFT)
    if r.get("khop_hong"):
        tk.Label(w, bg="#B91C1C", fg="white", pady=4, font=("TkDefaultFont", 10, "bold"),
                 text="Encoder " + ", ".join(f"K{j}" for j in r["khop_hong"]) + " không theo lệnh: KHÔNG dùng số rung lần này để so sánh.").pack(fill=tk.X)
    fig = Figure(figsize=(11, 6.2), dpi=100)
    cv = FigureCanvasTkAgg(fig, master=w)
    NavigationToolbar2Tk(cv, w).update()
    cv.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    def _ve(_e: Any = None) -> None:
        ve_mot_lan(fig, r, None if v.get() == "Tất cả" else int(v.get()[1:]) - 1)
        cv.draw_idle()

    cb.bind("<<ComboboxSelected>>", _ve)
    _ve()
    w._fig, w._chon, w._ve = fig, v, _ve
    return w


def main(argv: Any = None) -> int:
    a = list(sys.argv[1:] if argv is None else argv)
    p = Path(next(x for x in a if not x.startswith("--")))
    try:
        from .du_lieu_robot import phan_tich_log
        r = phan_tich_log(p)
    except Exception as exc:
        print(json.dumps({"loi": str(exc)}), flush=True)
        return 1
    print(json.dumps(tom_tat(r)), flush=True)
    if "--khong-ve" in a:
        return 0
    import tkinter as tk
    tao_cua_so(tk.Tk(), r).mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
