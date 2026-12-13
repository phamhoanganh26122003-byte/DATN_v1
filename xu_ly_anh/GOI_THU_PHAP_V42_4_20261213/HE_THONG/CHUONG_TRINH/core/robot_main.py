"""Cửa sổ chính đơn giản: mở thẳng màn hình ghép chữ → mô phỏng → xuất quỹ đạo Excel cho robot.

Chế độ xử lý là cố định (đường tối ưu theo video, đã xử lý sẵn cho 27 chữ), nên không còn bước chọn mẫu / chọn chế độ.
Giao diện cũ (tra cứu mẫu, xử lý video) vẫn mở được bằng:  python tool.py --giao-dien-cu
"""
from __future__ import annotations

import json
from pathlib import Path
from types import SimpleNamespace


def main() -> None:
    import tkinter as tk
    from tkinter import messagebox, ttk

    tool_root = Path(__file__).resolve().parents[1]
    try:
        cfg = json.loads((tool_root / "configs" / "tool_config.json").read_text("utf-8-sig"))
    except Exception:
        cfg = {}
    root = tk.Tk()
    root.withdraw()
    style = ttk.Style(root)
    try:
        style.theme_use("vista")
    except Exception:
        pass
    style.configure("Action.TButton", font=("Segoe UI", 11, "bold"), padding=8)
    app = SimpleNamespace(tk=tk, ttk=ttk, messagebox=messagebox, root=root,
                          catalog=SimpleNamespace(tool_root=str(tool_root)), tool_cfg=cfg, current_sample=None)
    from .robot_panel import open_robot_panel
    win = open_robot_panel(app)
    win.protocol("WM_DELETE_WINDOW", root.destroy)
    root.mainloop()


if __name__ == "__main__":
    main()
