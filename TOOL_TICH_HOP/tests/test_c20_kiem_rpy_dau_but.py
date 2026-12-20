"""Test 20/12 (Claude): cổng kiểm roll/pitch/yaw đầu bút khi xuất Excel.

Yêu cầu người dùng 20/12: góc roll/pitch/yaw khi xuất ra phải đúng với đầu bút, tích hợp vào tool.
Chuẩn: tich_hop/chuan_he_truc.py (đầu bút = khung 6, +Z6 = trục bút, R = Rz(rz)·Ry(ry)·Rx(rx)).
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
NPZ = ROOT / "results" / "ung_vien_1912" / "quy_dao_HOA_v461.npz"


def _chuoi_H():
    from tich_hop.chuan_he_truc import fk_dau_but
    from tich_hop.he_truc import R_sang_rpy_deg_lien_tuc
    z = np.load(NPZ)
    q, t = z["H_q"][::20], (z["H_t"] - z["H_t"][0])[::20]
    R, P = fk_dau_but(q)
    return P, R_sang_rpy_deg_lien_tuc(R), np.degrees(q), t


def _ghi(path, xyz, rpy, q_deg, t, t_khop=None):
    import openpyxl
    wb = openpyxl.Workbook(); ws = wb.active; ws.title = "QUY_DAO"
    ws.append(["x (mm)", "y (mm)", "z (mm)", "rx (độ)", "ry (độ)", "rz (độ)", "t (s)"])
    for k in range(len(t)):
        ws.append([*map(float, xyz[k]), *map(float, rpy[k]), float(t[k])])
    wk = wb.create_sheet("KHOP"); wk.append(["t (s)"] + [f"q{j + 1} (độ)" for j in range(6)])
    tk = t if t_khop is None else t_khop
    for k in range(len(t)):
        wk.append([float(tk[k])] + [float(v) for v in q_deg[k]])
    wb.save(path); wb.close()


def test_file_dung_dat(tmp_path):
    from tich_hop.kiem_rpy_dau_but import kiem_file_excel
    xyz, rpy, q, t = _chuoi_H()
    f = tmp_path / "dung.xlsx"; _ghi(f, xyz, rpy, q, t)
    kq = kiem_file_excel(f)
    assert kq["dat"], kq["ly_do"]
    assert kq["lech_huong_deg"] < 1e-9 and kq["lech_vi_tri_mm"] < 1e-9 and kq["truc_but_huong_xuong"]
    assert kq["lech_neu_doc_nham_RxRyRz_deg"] > 1.0          # phép kiểm phân biệt được quy ước
    assert kq["lech_quy_uoc_ik_robot_deg"] in (None, 0.0) or kq["lech_quy_uoc_ik_robot_deg"] < 1e-9


@pytest.mark.parametrize("loi", ["lech_roll", "quy_uoc_nham", "nhay_360", "doi_dau_yaw", "lech_t", "lech_xyz"])
def test_file_sai_bi_chan(tmp_path, loi):
    from tich_hop.kiem_rpy_dau_but import kiem_file_excel
    from tich_hop.chuan_he_truc import fk_dau_but
    xyz, rpy, q, t = _chuoi_H()
    xyz, rpy, tk = xyz.copy(), rpy.copy(), None
    if loi == "lech_roll":
        rpy[len(rpy) // 2, 0] += 0.01
    elif loi == "quy_uoc_nham":       # ghi rpy theo Rx·Ry·Rz thay vì Rz·Ry·Rx
        from scipy.spatial.transform import Rotation
        R, _ = fk_dau_but(np.radians(q))
        rpy = Rotation.from_matrix(R).as_euler("XYZ", degrees=True)
        rpy = np.degrees(np.unwrap(np.radians(rpy), axis=0))
    elif loi == "nhay_360":
        rpy[len(rpy) // 2:, 0] += 360.0
    elif loi == "doi_dau_yaw":
        rpy[:, 2] = -rpy[:, 2]
    elif loi == "lech_t":
        tk = t + 0.01
    elif loi == "lech_xyz":
        xyz[3, 2] += 0.001
    f = tmp_path / f"{loi}.xlsx"; _ghi(f, xyz, rpy, q, t, tk)
    kq = kiem_file_excel(f)
    assert not kq["dat"] and kq["ly_do"]


def test_danh_dau_file_loi_khong_xoa(tmp_path):
    from tich_hop.kiem_rpy_dau_but import danh_dau_file_loi
    f = tmp_path / "a.xlsx"; f.write_bytes(b"x")
    moi = danh_dau_file_loi(f)
    assert not f.exists() and moi.exists() and moi.name == "a_LOI_RPY.xlsx"


def test_xuat_excel_co_cong_rpy(tmp_path):
    """Xuất qua tool (10 ms) thì kết quả mang theo kiem_rpy_dau_but ĐẠT đọc từ chính file."""
    from tich_hop.nguon_dong_hoc import nap_modules_nguon
    from tich_hop.quy_dao import QuyDao
    from tich_hop.he_truc import R_sang_rpy_deg_lien_tuc
    from tich_hop import xuat_excel
    fk = nap_modules_nguon("v461")["dh_thuan"]
    z = np.load(NPZ)
    q, t = z["H_q"], z["H_t"] - z["H_t"][0]
    R, P = fk.fk_tcp_batch(q, return_rot=True)
    qd = QuyDao(t_s=t, xyz_mm=np.asarray(P), rpy_deg=R_sang_rpy_deg_lien_tuc(np.asarray(R)),
                but_xuong=np.ones(len(t), bool), q_deg=np.degrees(q), meta={"chuoi": "H"})
    for tgt in (True, False):
        dest = tmp_path / f"H_{int(tgt)}.xlsx"
        try:
            res = xuat_excel.xuat_quydao_ra_xlsx(qd, dest, sample_zip=None, nguon_datn="v461", thoi_gian_thuc_10ms=tgt)
        except RuntimeError as exc:
            # quỹ đạo tổng hợp không có mặt giấy thật: chỉ chấp nhận trượt ở phép ấn bút, không phải RPY
            assert "an_but" in str(exc) and "roll/pitch/yaw" not in str(exc)
            continue
        assert res["kiem_rpy_dau_but"]["dat"] and res["kiem_rpy_dau_but"]["lech_huong_deg"] < 1e-6


def test_xuat_excel_rpy_sai_bi_chan_va_doi_ten(tmp_path):
    """Quỹ đạo ghi roll/pitch/yaw sai (đổi dấu yaw) thì tool KHÔNG xuất: báo lỗi, file đổi tên *_LOI_RPY."""
    from tich_hop.nguon_dong_hoc import nap_modules_nguon
    from tich_hop.quy_dao import QuyDao
    from tich_hop.he_truc import R_sang_rpy_deg_lien_tuc
    from tich_hop import xuat_excel
    fk = nap_modules_nguon("v461")["dh_thuan"]
    z = np.load(NPZ)
    q, t = z["H_q"], z["H_t"] - z["H_t"][0]
    R, P = fk.fk_tcp_batch(q, return_rot=True)
    rpy = R_sang_rpy_deg_lien_tuc(np.asarray(R)); rpy[:, 2] = -rpy[:, 2]
    qd = QuyDao(t_s=t, xyz_mm=np.asarray(P), rpy_deg=rpy, but_xuong=np.ones(len(t), bool),
                q_deg=np.degrees(q), meta={"chuoi": "H"})
    dest = tmp_path / "H.xlsx"
    with pytest.raises(RuntimeError, match="roll/pitch/yaw"):
        xuat_excel.xuat_quydao_ra_xlsx(qd, dest, sample_zip=None, nguon_datn="v461", thoi_gian_thuc_10ms=False)
    assert not dest.exists() and (tmp_path / "H_LOI_RPY.xlsx").exists()
