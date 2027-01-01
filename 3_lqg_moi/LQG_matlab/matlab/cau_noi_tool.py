"""MATLAB (tron_nut.m) gọi file này để dùng ĐÚNG mã chọn xung của tool (lq_nhin_truoc.lam_tron_nut), không giữ bản sao.
    python cau_noi_tool.py <thư mục 2_tool_dieu_khien> <vào.csv: t, q 6 cột, q_muốn 6 cột (độ)> <ra.csv: vị trí nút 6 cột (xung), vận tốc nút 6 cột (bội 6,25 xung/s)>"""
import json, sys, types
from pathlib import Path
import numpy as np

tool, vao, ra = Path(sys.argv[1]), sys.argv[2], sys.argv[3]
g = types.ModuleType("tich_hop"); g.__path__ = [str(tool / "tich_hop")]; sys.modules["tich_hop"] = g; sys.dont_write_bytecode = True      # chỉ nạp phần LQG, khỏi mở cả tool
from tich_hop.b_lap_lich import lq_nhin_truoc as L  # noqa: E402

f = tool / "configs" / "bu_san_robot.json"; ts = json.loads(f.read_text(encoding="utf-8-sig")) if f.is_file() else {}; ts.pop("tay", None)      # bù cánh tay lắc là phần riêng của bu_san.py, không thuộc bước tròn xung
X = np.loadtxt(vao, delimiter=","); t, q, qm = X[:, 0], X[:, 1:7], X[:, 7:13]; t = np.round(t, 9)
d = L.lam_tron_nut(t, q, qm, ts)
if L.LY_DO["lam_tron_nut"]:
    sys.exit("tool: " + L.LY_DO["lam_tron_nut"].encode("ascii", "replace").decode())
n = np.floor(np.radians(q[0]) / L.DQ + .5) + np.vstack([np.zeros((1, 6)), np.cumsum(d["dp"], 0)]); v = np.vstack([d["v0_raw"], d["v1_raw"][-1:]])
np.savetxt(ra, np.hstack([n, v]), delimiter=",", fmt="%d")
