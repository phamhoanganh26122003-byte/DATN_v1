"""Chuoi toa do dau but THEO THOI GIAN THUC (luoi 10 ms) + kiem tu the khau cuoi. 20/12/2026, Claude.

Yeu cau nguoi dung 20/12 09:59: toa do XYZ + roll/pitch/yaw khi xu ly phai trung toa do va chieu huong khau cuoi
dau but; xuat bo Excel 34 chu theo thoi gian thuc lam du lieu thay du lieu cu.

- Dau but: TCP = goc DH6, but dong truc +Z6, d6 = 258 mm (he_truc.T_6_BUT = I).
- Moi dong 10 ms = FK v461 cua quy dao khop noi suy tuyen tinh giua cac diem goc (dung cach firmware chay MOVE),
  tuc la tu the that cua khau cuoi tai thoi diem t. roll/pitch/yaw: R = Rz(rz) Ry(ry) Rx(rx) (he_truc).
- Kiem: IK->FK tra lai dung XYZ/huong tung dong; truc but +Z6 huong xuong giay; an but <= 8 mm.
"""
from __future__ import annotations

import math
from typing import Any, Dict, Optional

import numpy as np

from ..dung_chung.he_truc import R_sang_rpy_deg_lien_tuc, rpy_deg_sang_R

DT_MAC_DINH = 0.010
AN_BUT_TOI_DA_MM = 8.0       # tran an but long (z_press_cap); khong noi
DUNG_SAI_SO_HOC_MM = 1e-6    # dung sai so hoc nhu phep doc nguoc Excel


def goc_lech_deg(Ra, Rb) -> np.ndarray:
    """Goc xoay tuong doi (do) - dang arcsin, chinh xac khi goc rat nho."""
    f = np.linalg.norm(np.asarray(Ra) - np.asarray(Rb), axis=(1, 2))
    return np.degrees(2.0 * np.arcsin(np.clip(f / (2.0 * math.sqrt(2.0)), 0.0, 1.0)))


def kiem_tu_the_dau_but(xyz_mm, rpy_deg, q_deg, fk_mod, *, giay_z_mm=0.0) -> Dict[str, Any]:
    """FK(q) phai trung (xyz, rpy) tung dong; truc but +Z6 huong xuong; tra ve chi so kiem."""
    xyz = np.asarray(xyz_mm, float); R = rpy_deg_sang_R(np.asarray(rpy_deg, float))
    Rf, Pf = fk_mod.fk_tcp_batch(np.radians(np.asarray(q_deg, float)), return_rot=True)
    Rf, Pf = np.asarray(Rf), np.asarray(Pf)
    z6 = Rf[:, :, 2]
    nghieng = np.degrees(np.arccos(np.clip(-z6[:, 2], -1.0, 1.0)))
    an = float(np.max(np.asarray(giay_z_mm, float) - xyz[:, 2]))  # giay_z_mm: so hoac mang theo tung diem
    kq = {"lech_vi_tri_mm": float(np.max(np.linalg.norm(Pf - xyz, axis=1))),
          "lech_huong_deg": float(np.max(goc_lech_deg(Rf, R))),
          "truc_but_huong_xuong": bool(np.all(z6[:, 2] < 0.0)),
          "nghieng_min_deg": float(nghieng.min()), "nghieng_max_deg": float(nghieng.max()),
          "an_but_max_mm": an}
    kq["dat"] = bool(kq["lech_vi_tri_mm"] < 1e-6 and kq["lech_huong_deg"] < 1e-6 and kq["truc_but_huong_xuong"]
                     and an <= AN_BUT_TOI_DA_MM + DUNG_SAI_SO_HOC_MM)
    return kq


def tao_chuoi_thoi_gian_thuc(q_deg, t_s, fk_mod, *, dt: float = DT_MAC_DINH, rpy_dau_deg=None) -> Dict[str, np.ndarray]:
    """Lay mau deu dt: khop noi suy tuyen tinh -> FK -> xyz (mm), rpy (do, lien tuc), q (do)."""
    t = np.asarray(t_s, float) - float(np.asarray(t_s)[0])
    Q = np.radians(np.asarray(q_deg, float))
    tg = np.arange(0.0, t[-1] + 1e-12, dt)
    if tg[-1] < t[-1] - 1e-12:
        tg = np.append(tg, t[-1])
    Qg = np.column_stack([np.interp(tg, t, Q[:, j]) for j in range(6)])
    Rg, Pg = fk_mod.fk_tcp_batch(Qg, return_rot=True)
    Rg, Pg = np.asarray(Rg), np.asarray(Pg)
    rpy = R_sang_rpy_deg_lien_tuc(Rg, truoc=rpy_dau_deg)
    if float(np.max(goc_lech_deg(rpy_deg_sang_R(rpy), Rg))) > 1e-6:
        raise RuntimeError("roll/pitch/yaw ghi ra khong tai tao dung huong khau cuoi")
    return {"t_s": tg, "xyz_mm": Pg, "rpy_deg": rpy, "q_deg": np.degrees(Qg)}


def ghi_xlsx_thoi_gian_thuc(dest, chuoi: Dict[str, np.ndarray], header, sheet_name: str = "QUY_DAO",
                            number_format: Optional[str] = None) -> None:
    """Sheet QUY_DAO 7 cot nhu mau (x y z rx ry rz t) + sheet KHOP (t, q1..q6 do)."""
    import openpyxl
    wb = openpyxl.Workbook(); ws = wb.active; ws.title = sheet_name; ws.freeze_panes = "A2"
    ws.append(list(header))
    P, r, t = chuoi["xyz_mm"], chuoi["rpy_deg"], chuoi["t_s"]
    for k in range(len(t)):
        ws.append([float(P[k, 0]), float(P[k, 1]), float(P[k, 2]), float(r[k, 0]), float(r[k, 1]), float(r[k, 2]), float(t[k])])
    if number_format:
        for row in ws.iter_rows(min_row=2):
            for c in row:
                c.number_format = number_format
    wk = wb.create_sheet("KHOP")
    wk.append(["t (s)"] + [f"q{j + 1} (độ)" for j in range(6)])
    for k in range(len(t)):
        wk.append([float(t[k])] + [float(v) for v in chuoi["q_deg"][k]])
    wb.save(dest); wb.close()


def doc_nguoc_thoi_gian_thuc(path, chuoi, sheet_name: str = "QUY_DAO") -> Dict[str, Any]:
    import openpyxl
    wb = openpyxl.load_workbook(path, read_only=True, data_only=True)
    a = np.array(list(wb[sheet_name].iter_rows(values_only=True))[1:], float); wb.close()
    ref = np.column_stack([chuoi["xyz_mm"], chuoi["rpy_deg"], chuoi["t_s"]])
    ok = a.shape == ref.shape
    e = float(np.max(np.abs(a - ref))) if ok else float("inf")
    return {"ok": bool(ok and e <= 1e-6), "max_lech": e, "rows": int(a.shape[0])}
