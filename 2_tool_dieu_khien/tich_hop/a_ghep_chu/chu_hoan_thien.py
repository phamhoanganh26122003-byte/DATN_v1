"""Dữ liệu 34 chữ/dấu ĐÃ HOÀN THIỆN, đóng gói sẵn trong tool (C47, 23/12/2026).

C62 (24/12/2026): dữ liệu nay do chuỗi 12 bước trong 1_xu_ly_anh tạo ra (nét, góc, độ ấn đã đơn giản hóa), nạp vào bằng
    1_xu_ly_anh/CHAY.cmd, gõ  nap              (gọi hàm thay_du_lieu bên dưới)
Phần dưới đây mô tả cách tính cũ, chỉ còn dùng khi thiếu file dữ liệu.

`xu_ly_net_chu/data/chu_hoan_thien.npz` + `.json`: với mỗi chữ là đúng quỹ đạo tool dùng để ghép (x, y, z, góc bút, t, bút xuống).
So với quỹ đạo tính thẳng từ video (`lay_ky_tu_tho`):
  1. Góc bút chỉ đổi trong lúc kéo nét, đứng yên thì không xoay (goc_but.py), tính ở cỡ chữ 40 mm.
  2. Đường MỰC phóng đúng tỉ lệ. Trước đây chỉ tọa độ ngòi được phóng, còn độ lệch ngòi–mực do nghiêng bút thì không,
     nên mực méo ở các chữ phóng to nhiều (G lệch tới khoảng 8 mm).
Repo chỉ kèm gói này; số đo gốc từng khung hình của 29 chữ cái không kèm vì tool không cần tới.
"""
from __future__ import annotations

import copy
import hashlib
import json
import threading
from pathlib import Path
from typing import Any, Callable, Dict, Optional, Tuple

import numpy as np

from . import goc_but
from ..dung_chung.he_truc import R_sang_rpy_deg_lien_tuc, rpy_deg_sang_R

THU_MUC = Path(__file__).resolve().parents[2] / "xu_ly_net_chu" / "data"
FILE_NPZ, FILE_JSON = THU_MUC / "chu_hoan_thien.npz", THU_MUC / "chu_hoan_thien.json"
CO_CHU_MM = 40.0
NGUON_12_BUOC = "xu_ly_anh/chay_chuoi.py"
CHU = list("ABCDEGHIKLMNOPQRSTUVXY") + list("ĂÂĐÊÔƠƯ")
DAU = ["DAU_SAC", "DAU_HUYEN", "DAU_HOI", "DAU_NGA", "DAU_NANG"]
MANG = ("xy_read", "z_abs", "rpy_deg", "t_s", "but_xuong", "body_mask", "diac_mask")
_KHOA = threading.RLock()
_NHO: Dict[Any, Dict[str, Any]] = {}
_GOI: Dict[str, Any] = {}


def ma_nguon() -> str:
    """Phiên bản dữ liệu gốc + luật góc bút. Khác với mã trong file đóng gói thì không dùng file đó."""
    from . import ti_le_chu_viet as tl
    # bỏ qua khác biệt xuống dòng CRLF/LF, vì git trên Windows có thể đổi
    net = (THU_MUC / "net_tay_video.json").read_bytes().replace(b"\r\n", b"\n")
    s = f"{tl._GLYPH_CACHE_VERSION.rsplit('_', 1)[0]}|{hashlib.sha256(net).hexdigest()}|C47|{goc_but.K_GIAY}|{goc_but.K_KHONG}|{goc_but.SIGMA_MM}|{goc_but.NGHIENG_MAX}|{CO_CHU_MM}"
    return hashlib.sha256(s.encode("utf-8")).hexdigest()[:16]


def dau_file() -> Tuple[int, ...]:
    """Dấu của hai file dữ liệu chữ. Đổi khi xử lý ảnh vừa nạp chữ mới (1_xu_ly_anh, lệnh nap), kể cả lúc tool đang mở."""
    return tuple(f.stat().st_mtime_ns if f.is_file() else 0 for f in (FILE_NPZ, FILE_JSON))


def _nap_goi() -> Dict[str, Any]:
    if "chu" not in _GOI:
        _GOI["chu"] = {}
        try:
            meta = json.loads(FILE_JSON.read_text("utf-8"))
            if meta.get("nguon") == NGUON_12_BUOC and meta.get("sha256_npz") == hashlib.sha256(FILE_NPZ.read_bytes()).hexdigest() or meta.get("ma_nguon") == ma_nguon():
                with np.load(FILE_NPZ) as z:
                    for i, ten in enumerate(meta["thu_tu"]):
                        _GOI["chu"][ten] = {**meta["chu"][ten], **{k: z[f"{i:02d}_{k}"] for k in MANG if f"{i:02d}_{k}" in z.files}}
        except Exception:
            _GOI["chu"] = {}
    return _GOI["chu"]


def _ti_le_40(e: Dict[str, Any], la_dau: bool) -> float:
    """Hệ số phóng của chữ ở cỡ 40 mm, đúng cách bo_cuc_va_ghep_ti_le tính."""
    from . import ti_le_chu_viet as tl
    if la_dau:
        cfg = tl.doc_cau_hinh_ti_le_chu_viet(); d = cfg["dau_thanh"]
        canh = max(e["tone_w"], e["tone_h"])
        k = float(d["o_vuong_u"])
        return CO_CHU_MM * (min(tl.canh_dau_nang_u(cfg)[0], k) if e["tone_key"] == "DAU_NANG" else k) / canh
    return CO_CHU_MM * (float(e["spec"]["y_top_u"]) - float(e["spec"]["y_bot_u"])) / float(e["body_h"])


def _hop(xy: np.ndarray, pd: np.ndarray, e: Dict[str, Any], la_dau: bool) -> Dict[str, Any]:
    from . import ti_le_chu_viet as tl
    if la_dau:
        a, b = xy[pd].min(axis=0), xy[pd].max(axis=0)
        return {"tone_box": [float(a[0]), float(a[1]), float(b[0]), float(b[1])], "tone_w": float(max(b[0] - a[0], 1e-6)),
                "tone_h": float(max(b[1] - a[1], 1e-6)), "center_raw": [float(0.5 * (a[0] + b[0])), float(0.5 * (a[1] + b[1]))]}
    s = tl.tach_than_va_dau_phu(xy, pd, e["token"], spec=e["spec"])
    return {k: s[k] for k in ("body_mask", "diac_mask", "body_box", "all_box", "upper_x_span", "body_w", "body_h", "baseline_y_raw",
                              "anchor_raw", "so_net", "body_runs", "diacritic_runs", "tu_dong_tach_duoc")}


def hoan_thien(e: Dict[str, Any], la_dau: bool) -> Dict[str, Any]:
    """Quỹ đạo thô của một chữ → quỹ đạo hoàn thiện (cùng số điểm, cùng Z, cùng thời gian)."""
    e = copy.deepcopy(e)
    xy, z, pd = e["xy_read"], e["z_abs"], np.asarray(e["but_xuong"], bool)
    p = np.column_stack([-xy[:, 1], -xy[:, 0], z])                  # hệ đọc → hệ giấy (như chuyen_sang_he_robot_cung)
    muc, truc = goc_but._tach(p, rpy_deg_sang_R(e["rpy_deg"]))
    s = _ti_le_40(e, la_dau)
    for _ in range(4):                                              # hộp chữ đổi nhẹ theo ngòi mới → tính lại tỉ lệ
        p2, R2 = goc_but.sua_goc(muc * s, z, truc, pd)
        moi = np.column_stack([-p2[:, 1], -p2[:, 0]]) / s
        hop = _hop(moi, pd, e, la_dau)
        s2 = _ti_le_40({**e, **hop}, la_dau)
        if abs(s2 / s - 1.0) < 1e-5:
            break
        s = s2
    lech = np.degrees(np.arccos(np.clip(np.einsum("ij,ij->i", truc, R2[:, :, 2]), -1.0, 1.0)))[pd]
    e["goc_sua_do"] = [round(float(lech.mean()), 2), round(float(lech.max()), 2)] if len(lech) else [0.0, 0.0]   # C55: góc bút lệch khỏi góc đo trong video
    e.update(hop, xy_read=moi, rpy_deg=R_sang_rpy_deg_lien_tuc(R2, e["rpy_deg"][0]))
    return e


def goc_sua(ten: str) -> Optional[Tuple[float, float]]:
    """(TB, lớn nhất) độ góc bút của chữ đã chỉnh so với góc đo trong video, lúc bút chạm giấy."""
    g = (_nap_goi().get(ten.strip().upper()) or {}).get("goc_sua_do")
    return (float(g[0]), float(g[1])) if g else None


def _doc_lai_neu_doi() -> None:
    """File trên đĩa đã đổi: bỏ bản trong bộ nhớ, đọc lại."""
    d = dau_file()
    if _GOI.get("dau") != d:
        _GOI.clear(); _NHO.clear(); _GOI["dau"] = d


def lay(ten: str, ver: str, la_dau: bool, tao_quy_dao_fn: Optional[Callable[..., Any]] = None) -> Dict[str, Any]:
    from . import ti_le_chu_viet as tl
    with _KHOA:
        _doc_lai_neu_doi()
        if (ver, ten) not in _NHO:
            e = _nap_goi().get(ten) if ver == "V42.5" else None
            if e is None:
                if ten in CHU:                                  # repo chỉ kèm bản đã hoàn thiện, không kèm số đo thô của từng khung hình
                    raise RuntimeError(f"Thiếu dữ liệu chữ {ten}: hai file chu_hoan_thien trong xu_ly_net_chu/data bị thiếu hoặc không cùng bản. Hãy tải lại repo.")
                e = hoan_thien(tl.lay_dau_thanh_tho(ten, ver) if la_dau else tl.lay_ky_tu_tho(ten, ver, tao_quy_dao_fn=tao_quy_dao_fn), la_dau)
            _NHO[(ver, ten)] = e
        return copy.deepcopy(_NHO[(ver, ten)])


def thay_du_lieu(moi: Dict[str, Dict[str, Any]]) -> Path:
    """Nạp dữ liệu chữ do chuỗi 12 bước xử lý ảnh tạo ra. `moi`: {tên: dữ liệu một chữ}; chữ không có tên giữ nguyên bản đang dùng."""
    chu = {ten: (moi[ten] if ten in moi else lay(ten, "V42.5", ten in DAU)) for ten in CHU + DAU}
    mang = {f"{i:02d}_{k}": np.asarray(chu[ten][k]) for i, ten in enumerate(CHU + DAU) for k in MANG if k in chu[ten]}
    np.savez_compressed(FILE_NPZ, **mang)
    FILE_JSON.write_text(json.dumps({"nguon": NGUON_12_BUOC, "sha256_npz": hashlib.sha256(FILE_NPZ.read_bytes()).hexdigest(), "thu_tu": CHU + DAU,
                                     "chu": {t: {k: v for k, v in e.items() if k not in MANG} for t, e in chu.items()}}, ensure_ascii=False, indent=1), "utf-8")
    _GOI.clear()
    _NHO.clear()
    from . import chuan_xu_ly_anh
    chuan_xu_ly_anh.ghi()                                       # chữ mới thì số đo gốc (cao, rộng, độ đậm trong video) cũng ghi lại
    return FILE_NPZ


def dung_tam(ten: str, e: Optional[Dict[str, Any]]) -> None:
    """Dùng tạm dữ liệu `e` cho một chữ trong RAM (xem thử trước khi nạp vào file). e = None: bỏ, dùng lại file."""
    with _KHOA:
        _doc_lai_neu_doi()                                      # làm trước, để lần gọi `lay` đầu tiên không xóa mất dữ liệu tạm
        if e is None:
            _NHO.pop(("V42.5", ten), None)
        else:
            _NHO[("V42.5", ten)] = copy.deepcopy(e)
