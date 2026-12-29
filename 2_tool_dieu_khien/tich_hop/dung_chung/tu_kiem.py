"""Tự kiểm nhanh sau khi cài trên máy mới (C33, 21/12/2026). Không mở COM, không cần robot.

    .venv\\Scripts\\python -m tich_hop.dung_chung.tu_kiem

Kiểm: thư viện, dữ liệu chữ đi kèm, ghép chữ 'HOA' + kiểm khả thi, bộ K, L và mã hệ số trong firmware (4_stm32).
"""
from __future__ import annotations

import sys
import time
from pathlib import Path

TOOL = Path(__file__).resolve().parents[2]


def main() -> int:
    t0 = time.time()
    loi = []
    import numpy, scipy, matplotlib, openpyxl, PIL, cv2, serial  # noqa: F401
    print("[1] Thư viện: OK")
    for p in (TOOL / "du_lieu_chu" / "data" / "danh_muc_ky_tu.json",
              TOOL / "xu_ly_net_chu" / "data" / "net_but_mau.json",
              TOOL / "tich_hop" / "d_lqr_lqg" / "he_so" / "physics_M2026.mat"):
        if not p.is_file():
            loi.append(f"thiếu {p}")
    print("[2] Dữ liệu đi kèm:", "OK" if not loi else loi)
    from tich_hop.dung_chung.nguon_dong_hoc import dang_dung_nguon_mo
    if dang_dung_nguon_mo():
        print("    Không có nguon_v461: dùng động học tự viết. Tab Ghép chữ chạy đủ; tab Điều khiển robot cần phần mềm của robot, xem README.")
    from tich_hop.a_ghep_chu.ghep_chu import tao_quy_dao
    from tich_hop.b_lap_lich.dieu_khien import kiem_tra_quy_dao
    qd = tao_quy_dao("HOA", 40.0)
    kh = kiem_tra_quy_dao(qd)
    print(f"[3] Ghép 'HOA' 40 mm: {len(qd.t_s)} điểm, khả thi = {kh.ok}")
    if not kh.ok:
        loi.append("kiểm khả thi 'HOA' không đạt")
    from tich_hop.d_lqr_lqg import lqg_phan_lech as G
    try:
        bo = G.doc_h(); ly = G.kiem_bo(bo); print("[4] K (LQR), L (Kalman) trong mã STM32:", "OK" if not ly else ly); print("    " + G.bang_chu(bo).replace("\n", "\n    "))
        if ly:
            loi.append(ly)
    except ValueError as exc:
        print("[4] K, L trong mã STM32: LỖI", exc); loi.append(str(exc))
    from tich_hop.e_robot_that.du_lieu_robot import ma_thiet_ke_tool
    mt = ma_thiet_ke_tool()
    print("[5] Mã hệ số firmware:", f"0x{mt['ma']:08X}" if mt.get("ok") else f"(bỏ qua: {mt['ly_do']})")
    try:                                 # mở thử một cửa sổ ẩn: import tkinter được chưa chắc đã mở được giao diện
        import tkinter as tk
        r = tk.Tk(); r.withdraw(); r.destroy()
        print("[6] Cửa sổ giao diện (Tcl/Tk): OK")
    except Exception as e:
        print("[6] Cửa sổ giao diện (Tcl/Tk): LỖI", str(e).strip().splitlines()[0])
        if sys.platform == "win32":
            loi.append("không mở được cửa sổ giao diện")
    print(f"KẾT QUẢ: {'ĐẠT' if not loi else 'LỖI: ' + '; '.join(loi)} ({time.time() - t0:.0f} s)")
    return 0 if not loi else 1


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    raise SystemExit(main())
