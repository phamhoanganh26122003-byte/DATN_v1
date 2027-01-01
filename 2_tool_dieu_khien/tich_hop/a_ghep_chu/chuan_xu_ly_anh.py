"""Số đo gốc của từng chữ lúc xử lý ảnh, và cách tool suy ra cỡ chữ, bề rộng nét, độ ấn từ số đo đó (31/12/2026).

Bước 1, ghi chuẩn:  `ghi()` đọc kết quả 1_xu_ly_anh (07_net_don_gian.json, 09_luc_an.csv), đổi về mm thật trên tờ giấy trong video, lưu vào
                    xu_ly_net_chu/data/chuan_xu_ly_anh.json: chiều cao, bề ngang đường nét, bề rộng mực trung bình của từng chữ. Không sửa, không nhân hệ số nào.
Bước 2, cỡ chữ:     k = chiều cao robot viết / chiều cao trong video; đường nét X, Y và góc bút của xử lý ảnh phóng đồng dạng theo k. Robot viết cao mấy u là theo QĐ 31/2002.
                    Riêng chữ m: hai nhịp phải cao bằng chữ n, phần cong xuống nằm dưới dòng chân, nên đáy nhịp đo được trong video đặt đúng dòng chân.
Bước 3, bề rộng:    R = bề rộng mực / chiều cao chữ, lấy trung vị của các chữ cao 1u trong video. Cả chuỗi viết nét rộng R × u, như cùng một cây bút: trong video chữ nào cũng viết
                    gần kín tờ A4 nên chữ l (2,5u) và chữ a (1u) cao gần bằng nhau, phóng bề rộng theo từng chữ thì l sẽ đậm gấp mấy lần a.
                    Chỗ thanh chỗ đậm dọc nét giữ đúng tỉ lệ của bước 9 xử lý ảnh.
Bước 4, độ ấn:      đổi bề rộng ra Z bằng số đo của bút đang lắp (ngoi_that.py). Bút không viết hẹp được tới mức đó thì lấy mức hẹp nhất và báo ở khung Thông tin chữ.

Bấm NAP ở 1_xu_ly_anh thì tool tự ghi lại. Ghi tay:  python -m tich_hop.a_ghep_chu.chuan_xu_ly_anh"""
from __future__ import annotations

import csv
import json
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np

GOC = Path(__file__).resolve().parents[2]
FILE = GOC / "xu_ly_net_chu" / "data" / "chuan_xu_ly_anh.json"
KET_QUA = GOC.parent / "1_xu_ly_anh" / "ket_qua"
TEN = {"Ă": "A_TRANG", "Â": "A_MU", "Đ": "D_GACH", "Ê": "E_MU", "Ô": "O_MU", "Ơ": "O_MOC", "Ư": "U_MOC"}
_NHO: Dict[str, Any] = {}


def doc() -> Dict[str, Any]:
    """{chữ: số đo}; file đổi thì đọc lại."""
    d = FILE.stat().st_mtime_ns if FILE.is_file() else 0
    if _NHO.get("dau") != d:
        _NHO.clear(); _NHO.update(dau=d, chu=json.loads(FILE.read_text("utf-8"))["chu"] if d else {})
    return _NHO["chu"]


def _duong(n: Dict[str, Any]) -> np.ndarray:
    from scipy.interpolate import BSpline
    return BSpline(np.asarray(n["nut"], float), np.asarray(n["diem_dieu_khien"], float), int(n["bac"]))(np.linspace(0.0, 1.0, 2001))


def _day_nhip(Y: np.ndarray) -> Optional[float]:
    """Chữ m: đáy nhịp thấp nhất trước nét cong xuống, tính theo phần chiều cao từ đáy lên."""
    y = (Y - Y.min()) / np.ptp(Y); d = np.sign(np.diff(y)); i = np.flatnonzero((d[:-1] < 0) & (d[1:] > 0)) + 1
    i = i[y[i] > 0.05]
    return float(y[i].min()) if len(i) else None


def do_mot_chu(thu_muc: Path, ten: str, than: Optional[List[int]] = None) -> Dict[str, Any]:
    N = json.loads((thu_muc / "07_net_don_gian.json").read_text("utf-8")); tl = float(N["ti_le"])        # mm cỡ viết / mm trong video
    with (thu_muc / "09_luc_an.csv").open(encoding="utf-8-sig") as f:
        b = [(int(float(r["net"])), float(r["s_mm"]) / tl, float(r["be_rong_muc_mm"]) / tl) for r in csv.DictReader(f)]
    P = [_duong(n) / tl for n in N["net"]]; T = np.vstack([P[i] for i in than] if than else P); A = np.vstack(P); w = np.array([x[2] for x in b])      # các điểm cách đều nên trung bình thường là trung bình theo chiều dài
    cao, canh, tb = float(np.ptp(T[:, 1])), float(np.ptp(A, axis=0).max()), float(w.mean())
    r = {"cao_mm": round(cao, 2), "ngang_mm": round(float(np.ptp(T[:, 0])), 2), "canh_mm": round(canh, 2), "rong_tb_mm": round(tb, 2), "rong_chia_cao": round(tb / cao, 4) if than else None}
    if ten == "M":
        r["chan_than"] = round(_day_nhip(P[0][:, 1]), 4)
    return r


def ghi(ket_qua: Path = KET_QUA) -> Path:
    from . import chu_hoan_thien as c
    ra = dict(doc())
    for ten in c.CHU + c.DAU:                                 # chữ nào chưa có kết quả xử lý ảnh trên máy thì giữ số đo đang có
        d = Path(ket_qua) / TEN.get(ten, ten)
        if (d / "07_net_don_gian.json").is_file() and (d / "09_luc_an.csv").is_file():
            ra[ten] = do_mot_chu(d, ten, None if ten in c.DAU else c.lay(ten, "V42.5", False).get("body_runs"))
    FILE.write_text(json.dumps({"nguon": "1_xu_ly_anh/ket_qua, bước 7 và bước 9", "don_vi": "mm trên tờ giấy trong video", "chu": ra}, ensure_ascii=False, indent=1), "utf-8")
    return FILE


def rong_theo_u() -> Optional[float]:
    """R: bề rộng nét theo u, trung vị của các chữ cao 1u trong video. None nếu chưa có file chuẩn."""
    if "R" not in _NHO:
        from . import ti_le_chu_viet as tl
        nhom = tl.doc_cau_hinh_ti_le_chu_viet().get("nhom_ky_tu") or {}
        v = [r["rong_chia_cao"] for t, r in doc().items() if (nhom.get(t) or {}).get("nhom") == "1u" and r.get("rong_chia_cao")]
        _NHO["R"] = float(np.median(v)) if v else None
    doc(); return _NHO.get("R")


def cao_chu_co_duoi(ten: str) -> Optional[Dict[str, float]]:
    """Chữ có nét cong xuống dưới dòng chân (m): thân từ đáy nhịp tới đỉnh cao 1u, suy ra đáy và tổng chiều cao."""
    c = (doc().get(str(ten).upper()) or {}).get("chan_than")
    return {"y_bot_u": -c / (1.0 - c), "y_top_u": 1.0, "tong_cao_u": 1.0 / (1.0 - c)} if c else None


if __name__ == "__main__":
    print(ghi())
