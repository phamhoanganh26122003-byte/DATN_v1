"""Mô phỏng KHÔNG / LQR / LQG cho 34 chữ và dấu, 40 mm, với bộ hệ số đang dùng (khoảng 3 phút).
.venv\\Scripts\\python -m tich_hop.d_lqr_lqg.mo_phong_34_chu [A M ...]   ->  ket_qua/mo_phong_34_chu.csv"""
import csv
import sys
from pathlib import Path

import numpy as np

TOOL = Path(__file__).resolve().parents[2]
from tich_hop.a_ghep_chu import ghep_chu, ti_le_chu_viet  # noqa: E402
from tich_hop.b_lap_lich.dieu_khien import kiem_tra_quy_dao  # noqa: E402
from tich_hop.d_lqr_lqg import gains as G  # noqa: E402
from tich_hop.d_lqr_lqg.so_sanh_rung import tinh_so_sanh  # noqa: E402

CHU = list("ABCDEGHIKLMNOPQRSTUVXYĂÂĐÊÔƠƯ") + ["DAU_SAC", "DAU_HUYEN", "DAU_HOI", "DAU_NGA", "DAU_NANG"]


def main(chon):
    g, l = G.doc_he_so(G.DEFAULT_LQG_V461_HEADER), G.doc_he_so_lqr(G.DEFAULT_LQR_V461_HEADER)
    D = []
    for c in chon or CHU:
        q = ti_le_chu_viet.tao_quy_dao_dau_thanh_doc_lap(c)[0] if c.startswith("DAU") else ghep_chu.tao_quy_dao(c, 40.0)
        k = kiem_tra_quy_dao(q, nguon_datn="v461")
        p, m3 = k.points_goc, ("KHÔNG", "LQR", "LQG")                  # C55: trọn đường HOME → viết → HOME như robot chạy
        r = tinh_so_sanh(np.radians(p[:, 1:7]), p[:, 0] - p[0, 0], g, l, but_xuong=np.asarray(k.but_xuong_planned, bool))["che_do"]
        D.append([c] + [round(r[m]["rung_tcp_mm"], 4) for m in m3] + [round(r[m]["giam_rung_tcp_%"], 1) for m in m3[1:]] + [r[m]["tu_ngat"] for m in m3[1:]]
                 + [round(r[m]["rung_khau_J1_5_mrad"], 4) for m in m3] + [round(r[m]["TCP_RMS_mm"], 3) for m in m3] + [round(r[m]["rung_tcp_max_mm"], 3) for m in m3]
                 + [round(float(p[-1, 0]), 1)])
        print(*D[-1], flush=True)
    a = np.array([d[4:6] for d in D], float)
    print("Giảm rung TB / thấp nhất: LQR %.1f / %.1f %%, LQG %.1f / %.1f %%" % (a[:, 0].mean(), a[:, 0].min(), a[:, 1].mean(), a[:, 1].min()))
    (TOOL / "ket_qua").mkdir(exist_ok=True)
    with open(TOOL / "ket_qua" / "mo_phong_34_chu.csv", "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f); w.writerow(["chu", "KHONG_mm", "LQR_mm", "LQG_mm", "LQR_giam_%", "LQG_giam_%", "LQR_tu_ngat", "LQG_tu_ngat", "KHONG_rung_khau_mrad", "LQR_rung_khau_mrad", "LQG_rung_khau_mrad",
                                      "KHONG_sai_so_mm", "LQR_sai_so_mm", "LQG_sai_so_mm", "KHONG_dinh_mm", "LQR_dinh_mm", "LQG_dinh_mm", "thoi_gian_s"]); w.writerows(D)


if __name__ == "__main__":
    main(sys.argv[1:])
