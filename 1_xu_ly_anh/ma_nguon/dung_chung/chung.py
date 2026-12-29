"""Phần dùng chung của 12 bước: hệ tọa độ, tên file đầu vào và đầu ra, đọc ghi, nối với tool.

HỆ TỌA ĐỘ (thống nhất từ bước 3 trở đi)
    Hệ giấy     nhìn tờ giấy khi đọc chữ đúng chiều: X sang phải, Y lên trên, Z lên khỏi giấy, đơn vị mm, gốc ở giữa tờ A4.
    Hệ robot    hệ gốc tay máy trong tool: tờ giấy đặt trước robot, X robot = Y giấy + 400, Y robot = -X giấy, Z robot = Z giấy.
                Tức là xoay hệ giấy -90 độ quanh Z rồi dời tới giữa giấy.
GÓC BÚT         R = Rz(Yaw)·Ry(Pitch)·Rx(Roll), độ. Trục Z của bút chạy dọc cán, hướng RA MŨI. Bút đứng thẳng: Roll 180, Pitch 0, Yaw 0.
TÂM XOAY        mũi bút (X, Y, Z trong mọi file là tọa độ mũi bút). Khi đổi góc trên giấy, bút quay quanh ĐIỂM MỰC: chỗ trục bút cắt mặt giấy.
"""
from __future__ import annotations
import csv
import importlib
import json
import sys
import unicodedata
from pathlib import Path
import cv2
import numpy as np

PPM = 4.0                                   # điểm ảnh / mm của ảnh giấy đã nắn phẳng
GIAY_MM = np.array([210.0, 297.0])          # khổ A4 đứng
CO_CHU_MM = 40.0                            # cỡ viết chuẩn: chiều cao chữ a, o. Tool phóng to thu nhỏ từ cỡ này
AN_TOI_DA_MM = 7.9                          # trần an toàn của tool là 8 mm
NGHIENG_TOI_DA_DO = 45.0
Q_ROBOT_GIAY = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])      # vectơ hệ giấy → hệ robot
GOC = Path(__file__).resolve().parents[2]   # thư mục 1_xu_ly_anh
KET_QUA = GOC / "ket_qua"                   # mỗi chữ một thư mục
DU_LIEU = GOC.parent / "0_du_lieu_vao"      # video, thông số đo, thứ tự nét đã đối chiếu bằng mắt
THONG_SO = DU_LIEU / "thong_so_do"
TOOL = GOC.parent / "2_tool_dieu_khien"

# Đầu ra của từng bước: mỗi chữ một thư mục ket_qua/<chữ>/ gồm đúng các file này
RA = {1: ["01_khung_hinh.csv"], 2: ["02_tu_the_but.csv", "02_thong_so.json"], 3: ["03_giay.png", "03_giay.json"], 4: ["04_muc.png", "04_tim_net.csv"], 5: ["05_but_tren_giay.csv"],
      6: ["06_thu_tu_net.json"], 7: ["07_net_don_gian.json"], 8: ["08_goc_but.csv"], 9: ["09_luc_an.csv"], 10: ["10_du_lieu_tool.npz", "10_du_lieu_tool.json"],
      11: ["11_quy_dao_robot.csv", "11_quy_dao_robot.xlsx"], 12: ["12_kiem_tra.json", "12_kiem_tra.png", "12_chu_robot_viet.png"]}

THU_MUC = {"Ă": "A_TRANG", "Â": "A_MU", "Đ": "D_GACH", "Ê": "E_MU", "Ô": "O_MU", "Ơ": "O_MOC", "Ư": "U_MOC"}
DAU = {"SẮC": "DAU_SAC", "HUYỀN": "DAU_HUYEN", "HỎI": "DAU_HOI", "NGÃ": "DAU_NGA", "NẶNG": "DAU_NANG"}
CHU = list("ABCDEGHIKLMNOPQRSTUVXY") + list("ĂÂĐÊÔƠƯ") + list(DAU)


# ---------------------------------------------------------------- tên chữ, thư mục
def chuan(chu: str) -> str:
    c = unicodedata.normalize("NFC", chu).upper()
    nguoc = {v: k for k, v in {**DAU, **THU_MUC}.items()}
    return nguoc.get(c, c)


def ten_tep(chu: str) -> str:
    c = chuan(chu)
    return DAU.get(c) or THU_MUC.get(c, c)


def file_thu_tu(chu: str) -> Path:
    """Thứ tự nét của tờ giấy gốc, đã đối chiếu bằng mắt với video."""
    return DU_LIEU / "thu_tu_net" / f"{ten_tep(chu)}.json"


def thu_muc_ra(chu: str, goc: Path | None = None) -> Path:
    d = (goc or KET_QUA) / ten_tep(chu)
    d.mkdir(parents=True, exist_ok=True)
    return d


def bang_ti_le() -> dict:
    """Bảng tỉ lệ chữ Việt của tool (chiều cao từng nhóm chữ, độ đậm nét)."""
    return doc_json(TOOL / "configs" / "ti_le_chu_viet.json")


def can(d: Path, *ten: str) -> list[Path]:
    """Các file đầu vào một bước cần; thiếu thì báo rõ phải chạy bước nào trước."""
    p = [d / t for t in ten]
    for x in p:
        if not x.is_file():
            raise FileNotFoundError(f"Thiếu {x.name} trong {d}. Hãy chạy bước {int(x.name[:2])} trước.")
    return p


# ---------------------------------------------------------------- đọc, ghi
def doc_anh(p: Path, co=cv2.IMREAD_GRAYSCALE) -> np.ndarray:
    a = cv2.imdecode(np.fromfile(str(p), np.uint8), co)
    if a is None:
        raise ValueError(f"Không đọc được ảnh {p}")
    return a


def ghi_anh(p: Path, a: np.ndarray, *them) -> None:
    p.parent.mkdir(parents=True, exist_ok=True)
    cv2.imencode(p.suffix, a, *them)[1].tofile(str(p))


def doc_csv(p: Path) -> dict[str, np.ndarray]:
    """CSV → {tên cột: mảng}. Cột toàn số thì thành số, ô trống thành NaN."""
    with open(p, encoding="utf-8-sig", newline="") as f:
        h = list(csv.reader(f))
    o = {}
    for k, ten in enumerate(h[0]):
        cot = [r[k] for r in h[1:]]
        try:
            o[ten] = np.array([float(x) if x != "" else np.nan for x in cot])
        except ValueError:
            o[ten] = np.array(cot, object)
    return o


def ghi_csv(p: Path, cot: dict, so_le: int = 4) -> None:
    def o(x):
        if isinstance(x, (str, np.str_)):
            return x
        if isinstance(x, (bool, np.bool_, int, np.integer)):
            return int(x)
        return "" if not np.isfinite(x) else f"{float(x):.{so_le}f}".rstrip("0").rstrip(".") or "0"
    p.parent.mkdir(parents=True, exist_ok=True)
    with open(p, "w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(cot)
        w.writerows([[o(x) for x in r] for r in zip(*cot.values())])


def doc_json(p: Path):
    return json.loads(Path(p).read_text("utf-8-sig"))


def ghi_json(p: Path, d) -> None:
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(d, ensure_ascii=False, indent=1, default=lambda x: x.tolist() if hasattr(x, "tolist") else str(x)), "utf-8")


# ---------------------------------------------------------------- hình học
def anh_sang_giay(uv) -> np.ndarray:
    """Điểm ảnh (cột, hàng) của ảnh giấy đứng đúng chiều → mm trong hệ giấy."""
    uv = np.asarray(uv, float)
    return np.column_stack([uv[:, 0] / PPM - GIAY_MM[0] / 2, GIAY_MM[1] / 2 - uv[:, 1] / PPM])


def giay_sang_anh(xy) -> np.ndarray:
    xy = np.asarray(xy, float)
    return np.column_stack([(xy[:, 0] + GIAY_MM[0] / 2) * PPM, (GIAY_MM[1] / 2 - xy[:, 1]) * PPM])


def dai(P) -> np.ndarray:
    """Chiều dài cộng dồn dọc đường gấp khúc."""
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(np.asarray(P, float), axis=0), axis=1))]


def lay_mau_deu(P, buoc: float, *kem):
    """Lấy mẫu lại theo bước dài đều. Trả (s, P_mới, [các cột kèm đã nội suy])."""
    P = np.asarray(P, float); s = dai(P)
    giu = np.r_[True, np.diff(s) > 1e-9]
    s, P, kem = s[giu], P[giu], [np.asarray(k, float)[giu] for k in kem]
    t = np.linspace(0, s[-1], max(8, int(np.ceil(s[-1] / buoc))) + 1)
    ns = lambda y: np.column_stack([np.interp(t, s, c) for c in y.T]) if y.ndim > 1 else np.interp(t, s, y)
    return t, ns(P), [ns(k) for k in kem]


def truc_sang_phang(a: np.ndarray) -> np.ndarray:
    """Trục bút (vectơ đơn vị hướng ra mũi) → (nghiêng × hướng) phẳng, độ. Bút đứng thẳng là (0, 0)."""
    h = np.hypot(a[:, 0], a[:, 1])
    return a[:, :2] * (np.degrees(np.arctan2(h, -a[:, 2])) / np.maximum(h, 1e-12))[:, None]


def phang_sang_R(u: np.ndarray) -> np.ndarray:
    """(nghiêng × hướng) phẳng → ma trận quay của bút: ngả ngắn nhất từ thẳng đứng, không xoắn quanh thân bút."""
    th = np.radians(np.hypot(u[:, 0], u[:, 1])); k = np.sin(th) / np.maximum(np.degrees(th), 1e-12)
    a = np.column_stack([u * k[:, None], -np.cos(th)])
    v = np.cross(np.broadcast_to([0.0, 0.0, -1.0], a.shape), a); K = np.zeros((len(a), 3, 3))
    K[:, 0, 1], K[:, 0, 2], K[:, 1, 0], K[:, 1, 2], K[:, 2, 0], K[:, 2, 1] = -v[:, 2], v[:, 1], v[:, 2], -v[:, 0], -v[:, 1], v[:, 0]
    S = np.eye(3) + K + K @ K / (1.0 - a[:, 2])[:, None, None]
    return S @ np.diag([1.0, -1.0, -1.0])


def R_sang_rpy(R: np.ndarray, truoc=(180.0, 0.0, 0.0)) -> np.ndarray:
    """Ma trận quay → Roll, Pitch, Yaw (độ) liên tục, bằng đúng hàm của tool."""
    return tool("dung_chung.he_truc").R_sang_rpy_deg_lien_tuc(R, truoc)


# ---------------------------------------------------------------- nối với tool
def tool(ten: str):
    """Nạp một module của tool, ví dụ tool("a_ghep_chu.ghep_chu"). Bước 5 tới 12 dùng chung với tool phần góc quay, động học và lập lịch."""
    if not (TOOL / "tich_hop").is_dir():
        raise FileNotFoundError("Không thấy thư mục 2_tool_dieu_khien cạnh 1_xu_ly_anh. Hãy giữ nguyên cả thư mục DATN_v1.")
    if str(TOOL) not in sys.path:
        sys.path.insert(0, str(TOOL))
    return importlib.import_module(f"tich_hop.{ten}")


def tam_viec(d: Path) -> Path:
    """Chỗ để kết quả trung gian lớn của bước 2 và 3 (khoảng 40 MB mỗi video). Xóa được sau khi xong bước 5."""
    return d / "_tam"
