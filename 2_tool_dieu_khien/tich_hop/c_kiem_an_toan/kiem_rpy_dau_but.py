"""CỔNG KIỂM ROLL/PITCH/YAW ĐẦU BÚT KHI XUẤT EXCEL (20/12/2026, theo yêu cầu người dùng).

Mỗi file Excel tool xuất ra phải ghi đúng tư thế đầu bút, tính theo chuẩn `tich_hop/dung_chung/chuan_he_truc.py`:
  - Đầu bút = khung 6 (T_6_BUT = I), mũi bút theo +Z6, d6 = 258 mm.
  - x, y, z (mm) trong base {0} (Z lên); rx, ry, rz (độ) với R = Rz(rz)·Ry(ry)·Rx(rx)
    (cùng quy ước `dh_nghich.rpy_sang_R` mà IK của robot dùng khi đọc file).

Phép kiểm ĐỘC LẬP với code đã sinh ra file: FK lấy từ `chuan_he_truc.fk_dau_but` (bảng DH chuẩn,
viết riêng), KHÔNG dùng `dh_thuan.fk_tcp_batch` của nguồn v461 đã tạo quỹ đạo. Đọc lại chính file
đã ghi (sheet QUY_DAO + KHOP), không đọc mảng trong bộ nhớ.

Các điều kiện ĐẠT (không nới):
  1. Vị trí: |FK(q) − (x,y,z)| ≤ 1e-6 mm mọi dòng.
  2. Hướng: góc giữa FK(q) và Rz·Ry·Rx(rx,ry,rz) ≤ 1e-6° mọi dòng.
  3. Trục bút +Z6 hướng xuống giấy mọi dòng.
  4. Nghiêng bút so với phương thẳng đứng ≤ 45° (ràng buộc dự án).
  5. rx/ry/rz liên tục: bước giữa hai dòng ≤ 30° (không nhảy ±180°/360°).
  6. Cột t của QUY_DAO trùng cột t của KHOP.
  7. Robot đọc đúng: `dh_nghich.rpy_sang_R` (IK robot) cho cùng ma trận (≤ 1e-9°), nếu nạp được nguồn.
Ngoài ra báo (không chặn) độ lệch nếu đọc nhầm quy ước Rx·Ry·Rz, để thấy phép kiểm phân biệt được.
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Dict, Optional

import numpy as np

from ..dung_chung import chuan_he_truc as cht
from ..dung_chung.chuan_he_truc import A_MM, fk_dau_but, goc_lech_do
from ..dung_chung.he_truc import rpy_deg_sang_R

DUNG_SAI_VI_TRI_MM = 1e-6
DUNG_SAI_HUONG_DO = 1e-6
NGHIENG_TOI_DA_DO = 45.0
BUOC_RPY_TOI_DA_DO = 30.0
DUNG_SAI_T_S = 1e-9


def _R_xyz_nham(rpy_deg: np.ndarray) -> np.ndarray:
    """Quy ước SAI Rx·Ry·Rz, chỉ để chứng minh phép kiểm phân biệt được quy ước."""
    out = []
    for rx, ry, rz in np.radians(np.asarray(rpy_deg, float)):
        cx, sx, cy, sy, cz, sz = math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry), math.cos(rz), math.sin(rz)
        Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
        Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
        Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
        out.append(Rx @ Ry @ Rz)
    return np.array(out)


def _kiem_quy_uoc_ik_robot(rpy_deg: np.ndarray, nguon_datn: str) -> Optional[float]:
    """Độ lệch (độ) giữa quy ước RPY của IK robot (dh_nghich.rpy_sang_R) và chuẩn; None nếu không nạp được."""
    try:
        from ..dung_chung.nguon_dong_hoc import nap_modules_nguon
        ik = nap_modules_nguon(nguon_datn)["dh_nghich"]
        fn = getattr(ik, "rpy_sang_R")
    except Exception:
        return None
    idx = np.unique(np.linspace(0, len(rpy_deg) - 1, min(len(rpy_deg), 200)).astype(int))
    r = np.radians(np.asarray(rpy_deg, float)[idx])
    Rik = np.array([np.asarray(fn(a, b, c), float) for a, b, c in r])
    return float(np.max(goc_lech_do(Rik, rpy_deg_sang_R(np.asarray(rpy_deg, float)[idx]))))


def _chieu_dai_nguon(nguon_datn: str):
    """v461 -> bộ chuẩn chuan_he_truc (134/373/258). Nguồn cũ datn_v1 -> bảng số của chính nguồn đó."""
    try:
        from ..dung_chung.nguon_dong_hoc import chuan_hoa_nguon_datn
        nguon_datn = chuan_hoa_nguon_datn(nguon_datn)
    except Exception:
        nguon_datn = "v461" if nguon_datn is None else nguon_datn
    if str(nguon_datn) == "v461":
        return A_MM, cht.D_MM, "chuan_he_truc (v461)"
    from ..dung_chung.nguon_dong_hoc import nap_modules_nguon
    ts = nap_modules_nguon(nguon_datn)["thong_so_robot"]
    return tuple(float(v) for v in ts.A_MM), tuple(float(v) for v in ts.D_MM), f"thong_so_robot ({nguon_datn})"


def kiem_mang(xyz_mm, rpy_deg, q_deg, *, t_quy_dao=None, t_khop=None, nguon_datn: str = "v461") -> Dict[str, Any]:
    """Kiểm một chuỗi (x,y,z,rx,ry,rz) so với tư thế đầu bút FK chuẩn của q (độ)."""
    xyz = np.asarray(xyz_mm, float); rpy = np.asarray(rpy_deg, float); q = np.asarray(q_deg, float)
    if xyz.ndim != 2 or xyz.shape[1] != 3 or rpy.shape != xyz.shape or q.shape != (len(xyz), 6):
        raise ValueError(f"Kích thước không khớp: xyz {xyz.shape}, rpy {rpy.shape}, q {q.shape}")
    a_mm, d_mm, nguon_dh = _chieu_dai_nguon(nguon_datn)
    R, P = fk_dau_but(np.radians(q), a_mm, d_mm)
    z6 = R[:, :, 2]
    nghieng = np.degrees(np.arccos(np.clip(-z6[:, 2], -1.0, 1.0)))
    lech_p = np.linalg.norm(P - xyz, axis=1)
    lech_h = goc_lech_do(R, rpy_deg_sang_R(rpy))
    buoc = np.abs(np.diff(rpy, axis=0)).max(axis=0) if len(rpy) > 1 else np.zeros(3)
    kq: Dict[str, Any] = {
        "so_dong": int(len(xyz)),
        "lech_vi_tri_mm": float(lech_p.max()),
        "lech_huong_deg": float(lech_h.max()),
        "dong_lech_huong_max": int(np.argmax(lech_h)),
        "truc_but_huong_xuong": bool(np.all(z6[:, 2] < 0.0)),
        "nghieng_min_deg": float(nghieng.min()),
        "nghieng_max_deg": float(nghieng.max()),
        "buoc_rpy_max_deg": [float(v) for v in buoc],
        "rx_khoang_deg": [float(rpy[:, 0].min()), float(rpy[:, 0].max())],
        "ry_khoang_deg": [float(rpy[:, 1].min()), float(rpy[:, 1].max())],
        "rz_khoang_deg": [float(rpy[:, 2].min()), float(rpy[:, 2].max())],
        "lech_neu_doc_nham_RxRyRz_deg": float(np.max(goc_lech_do(R, _R_xyz_nham(rpy)))),
        "quy_uoc": "R = Rz(rz)·Ry(ry)·Rx(rx), base {0} Z lên, đầu bút = khung 6 (+Z6 = trục bút)",
        "bang_dh": nguon_dh, "d_mm": list(d_mm),
    }
    if t_quy_dao is not None and t_khop is not None:
        tq, tk = np.asarray(t_quy_dao, float), np.asarray(t_khop, float)
        kq["lech_t_s"] = float(np.max(np.abs(tq - tk))) if tq.shape == tk.shape else float("inf")
    ik = _kiem_quy_uoc_ik_robot(rpy, nguon_datn)
    kq["lech_quy_uoc_ik_robot_deg"] = ik

    ly_do = []
    if kq["lech_vi_tri_mm"] > DUNG_SAI_VI_TRI_MM:
        ly_do.append(f"vị trí lệch {kq['lech_vi_tri_mm']:.3e} mm")
    if kq["lech_huong_deg"] > DUNG_SAI_HUONG_DO:
        ly_do.append(f"roll/pitch/yaw lệch hướng đầu bút {kq['lech_huong_deg']:.3e}° (dòng {kq['dong_lech_huong_max'] + 2})")
    if not kq["truc_but_huong_xuong"]:
        ly_do.append("trục bút +Z6 không hướng xuống giấy")
    if kq["nghieng_max_deg"] > NGHIENG_TOI_DA_DO + 1e-9:
        ly_do.append(f"bút nghiêng {kq['nghieng_max_deg']:.2f}° > {NGHIENG_TOI_DA_DO:g}°")
    if max(kq["buoc_rpy_max_deg"]) > BUOC_RPY_TOI_DA_DO:
        ly_do.append(f"roll/pitch/yaw nhảy {max(kq['buoc_rpy_max_deg']):.1f}° giữa hai dòng")
    if kq.get("lech_t_s", 0.0) > DUNG_SAI_T_S:
        ly_do.append(f"cột t QUY_DAO và KHOP lệch {kq['lech_t_s']:.3e} s")
    if ik is not None and ik > 1e-9:
        ly_do.append(f"IK robot dùng quy ước RPY khác chuẩn ({ik:.3e}°)")
    kq["ly_do"] = ly_do
    kq["dat"] = not ly_do
    return kq


def doc_file_excel(path, sheet_name: str = "QUY_DAO") -> Dict[str, np.ndarray]:
    """Đọc QUY_DAO (x y z rx ry rz t) và KHOP (t q1..q6) nếu có, từ chính file trên đĩa."""
    import openpyxl
    wb = openpyxl.load_workbook(path, read_only=True, data_only=True)
    try:
        if sheet_name not in wb.sheetnames:
            raise ValueError(f"Không có sheet {sheet_name} trong {path}")
        a = np.array([r[:7] for r in wb[sheet_name].iter_rows(min_row=2, values_only=True) if r and r[0] is not None], float)
        out = {"quy_dao": a}
        if "KHOP" in wb.sheetnames:
            out["khop"] = np.array([r[:7] for r in wb["KHOP"].iter_rows(min_row=2, values_only=True)
                                    if r and r[0] is not None], float)
    finally:
        wb.close()
    return out


def kiem_file_excel(path, *, q_deg=None, sheet_name: str = "QUY_DAO", nguon_datn: str = "v461") -> Dict[str, Any]:
    """Kiểm file Excel đã xuất. Dùng sheet KHOP của file; nếu file không có KHOP thì cần q_deg (độ) đúng số dòng."""
    d = doc_file_excel(path, sheet_name)
    a = d["quy_dao"]
    if "khop" in d:
        k = d["khop"]
        if len(k) != len(a):
            return {"dat": False, "ly_do": [f"QUY_DAO {len(a)} dòng nhưng KHOP {len(k)} dòng"], "file": str(path)}
        kq = kiem_mang(a[:, 0:3], a[:, 3:6], k[:, 1:7], t_quy_dao=a[:, 6], t_khop=k[:, 0], nguon_datn=nguon_datn)
        kq["nguon_q"] = "sheet KHOP"
    else:
        if q_deg is None:
            return {"dat": False, "ly_do": ["file không có sheet KHOP và không có góc khớp để kiểm"], "file": str(path)}
        q = np.asarray(q_deg, float)
        if q.shape != (len(a), 6):
            return {"dat": False, "ly_do": [f"q_deg {q.shape} không khớp {len(a)} dòng QUY_DAO"], "file": str(path)}
        kq = kiem_mang(a[:, 0:3], a[:, 3:6], q, nguon_datn=nguon_datn)
        kq["nguon_q"] = "góc khớp của quỹ đạo (file không có KHOP)"
    kq["file"] = str(path)
    return kq


def tom_tat(kq: Dict[str, Any]) -> str:
    """Một dòng tiếng Việt cho nhật ký / hộp thoại."""
    if "lech_huong_deg" not in kq:
        return ("ĐẠT" if kq.get("dat") else "KHÔNG ĐẠT") + " — " + "; ".join(kq.get("ly_do", []))
    s = (f"{'ĐẠT' if kq['dat'] else 'KHÔNG ĐẠT'} RPY đầu bút ({kq['so_dong']} dòng): "
         f"lệch vị trí {kq['lech_vi_tri_mm']:.1e} mm, lệch hướng {kq['lech_huong_deg']:.1e}°, "
         f"+Z6 xuống={'có' if kq['truc_but_huong_xuong'] else 'KHÔNG'}, nghiêng {kq['nghieng_min_deg']:.1f}–{kq['nghieng_max_deg']:.1f}°, "
         f"bước RPY max {max(kq['buoc_rpy_max_deg']):.2f}°")
    if kq.get("ly_do"):
        s += " | " + "; ".join(kq["ly_do"])
    return s


def danh_dau_file_loi(path) -> Path:
    """Không xóa: đổi tên file trượt thành *_LOI_RPY.xlsx để không ai dùng nhầm."""
    p = Path(path)
    moi = p.with_name(p.stem + "_LOI_RPY" + p.suffix)
    k = 1
    while moi.exists():
        moi = p.with_name(f"{p.stem}_LOI_RPY_{k}{p.suffix}"); k += 1
    p.rename(moi)
    return moi
