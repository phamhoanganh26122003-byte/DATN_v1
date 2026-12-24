"""Phần dùng chung: đường dẫn dữ liệu, đọc/ghi ảnh có tên tiếng Việt. Ảnh giấy đã nắn phẳng, 4 điểm ảnh = 1 mm."""
from __future__ import annotations
import csv
import json
import sys
import unicodedata
from pathlib import Path
import cv2
import numpy as np

PPM = 4.0                                   # điểm ảnh / mm của ảnh giấy nắn phẳng
GIAY_MM = np.array([210.0, 297.0])          # khổ A4 đứng
DAY = Path(__file__).resolve().parent
GOC = DAY.parent                            # thư mục 1_xu_ly_anh
DU_LIEU = GOC / "du_lieu"
KET_QUA = GOC / "ket_qua"
_chinh = Path(getattr(sys.modules.get("__main__"), "__file__", None) or "").name
if _chinh.startswith("b") and (DAY / _chinh).is_file():         # người dùng bấm Run thẳng một file bước
    sys.exit(f"{_chinh} chỉ là một bước. Hãy chạy cả chuỗi: bấm đúp CHAY_XU_LY_ANH.cmd, hoặc  python chay_tat_ca.py A")
THU_MUC = {"Ă": "A_TRANG", "Â": "A_MU", "Đ": "D_GACH", "Ê": "E_MU", "Ô": "O_MU", "Ơ": "O_MOC", "Ư": "U_MOC"}      # tên thư mục không dấu cho dễ giải nén
DAU = {"SẮC": "DAU_SAC", "HUYỀN": "DAU_HUYEN", "HỎI": "DAU_HOI", "NGÃ": "DAU_NGA", "NẶNG": "DAU_NANG"}
CHU = list("ABCDEGHIKLMNOPQRSTUVXY") + list("ĂÂĐÊÔƠƯ") + list(DAU)





def thu_muc_chu(chu: str) -> Path:
    """Thư mục dữ liệu của một chữ: anh_giay.png, but_trong_video.csv, thu_tu_net.json."""
    d = DU_LIEU / "34_chu" / ten_tep(chu)
    if d.is_dir():
        return d
    raise FileNotFoundError(f"Chưa có dữ liệu chữ {chu!r}")


def ten_tep(chu: str) -> str:
    chu = unicodedata.normalize("NFC", chu).upper()
    return DAU.get(chu) or THU_MUC.get(chu, chu)


def doc_anh(p: Path, co=cv2.IMREAD_GRAYSCALE) -> np.ndarray:
    a = cv2.imdecode(np.fromfile(str(p), np.uint8), co)
    if a is None:
        raise ValueError(f"Không đọc được ảnh {p}")
    return a


def ghi_anh(p: Path, a: np.ndarray) -> None:
    p.parent.mkdir(parents=True, exist_ok=True)
    cv2.imencode(p.suffix, a)[1].tofile(str(p))


def doc_csv(p: Path) -> list[dict]:
    with open(p, encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def doc_json(p: Path):
    return json.loads(p.read_text("utf-8"))


def xoay_giay(P) -> np.ndarray:
    """Máy quay đặt đối diện người viết nên ảnh giấy bị ngược. Xoay tọa độ (mm) 180° để chữ đứng đúng chiều đọc, như tool."""
    return GIAY_MM - 1 / PPM - np.asarray(P, float)


def lay_mau_deu(P: np.ndarray, buoc: float, *kem):
    """Lấy mẫu lại đường gấp khúc theo bước dài đều (mm). Trả (P_moi, [các cột kèm theo đã nội suy])."""
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    giu = np.r_[True, np.diff(s) > 1e-9]
    s, P, kem = s[giu], P[giu], [np.asarray(k)[giu] for k in kem]
    if s[-1] < 1e-6:
        return P[:1], [k[:1] for k in kem]
    t = np.linspace(0, s[-1], max(2, int(np.ceil(s[-1] / buoc)) + 1))
    ns = lambda y: np.column_stack([np.interp(t, s, c) for c in np.atleast_2d(np.asarray(y, float).T)])
    return ns(P), [ns(k) if np.ndim(k) > 1 else ns(k)[:, 0] for k in kem]
