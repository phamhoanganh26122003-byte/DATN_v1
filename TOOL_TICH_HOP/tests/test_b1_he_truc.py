"""Đối chiếu độc lập bằng DH v461 và các phép xoay cứng của giấy."""
import importlib

import numpy as np
import openpyxl
import pytest

from scripts.kiem_lenh13_dong_bo_v461 import CHARS_34, CASES_15
from tich_hop.ghep_chu import tao_quy_dao, _load_xu_ly_anh_modules
from tich_hop.he_truc import rpy_deg_sang_R as rot, R_sang_rpy_deg_lien_tuc as angles
from tich_hop.nguon_dong_hoc import nap_modules_nguon
from tich_hop.quy_dao import QuyDao
from tich_hop.xuat_excel import _ghi_xlsx_quydao, _mac_dinh_cau_truc_excel

CFG = dict(phien_ban_xu_ly_anh="V42.5", nguon_datn="v461")
CASES = [(c, c, 60) for c in CHARS_34] + CASES_15


def check_rot(a, b):
    cosine = ((a*b).sum(axis=(-2, -1)) - 1) / 2
    assert np.max(np.arccos(np.clip(cosine, -1, 1))) <= 1e-6


def test_home():
    m = nap_modules_nguon("v461")
    T = m["dh_thuan"].fk_all(m["thong_so_robot"].Q_HOME_RAD)[6]
    np.testing.assert_allclose(T[:3, 3], [428, 0, 206], atol=1e-9, rtol=0)
    check_rot(T[:3, :3], rot([180, 0, 0]))
    assert len(CHARS_34) == 34 and len(CASES_15) == 15


@pytest.mark.parametrize("name,text,size", CASES)
def test_ik_fk(name, text, size):
    path = tao_quy_dao(text, size, cfg=CFG.copy())
    m = nap_modules_nguon("v461")
    ik = m["dh_nghich"]
    R = rot(path.rpy_deg)
    assert np.max(abs(R - ik.rpy_sang_R_nhieu(np.radians(path.rpy_deg)))) <= 1e-15
    q, err, _ = ik.ik_lien_tuc(R, path.xyz_mm, np.radians(list(map(float, ik.Q0_MAC_DINH.split(",")))))
    assert not err, (name, err)
    U, p = m["dh_thuan"].fk_tcp_batch(q, return_rot=True)
    assert np.max(abs(p-path.xyz_mm)) <= 1e-6
    check_rot(R, U)
    check_rot(R, rot(angles(U)))
    plot = importlib.import_module(ik.__package__ + ".plot_data")
    check_rot(R, rot(plot.extract_tcp_rpy_deg_from_joints(np.degrees(q))))
    check_rot(R, rot(np.asarray(path.to_excel_rows())[:, 3:6]))


@pytest.mark.parametrize("sign", [-1, 1])
def test_gimbal_excel_display(sign, tmp_path):
    a = np.array([[21, sign*p, z] for p, z in zip(
        [85, 89.9, 90, 90.1, 95], [178, 179, 180, -179, -178])])
    R = rot(a)
    m = nap_modules_nguon("v461")["dh_nghich"]
    assert np.max(abs(R-m.rpy_sang_R_nhieu(np.radians(a)))) <= 1e-15
    plot = importlib.import_module(m.__package__ + ".plot_data")
    check_rot(R, rot(plot._R_batch_to_unwrapped_rpy_deg(R)))
    mods = _load_xu_ly_anh_modules("V42.5")
    d = mods["robot_d1_export"]
    check_rot(R, rot([d.R_to_rpy(r) for r in R]))
    t = np.arange(len(R), dtype=float)
    xyz = np.column_stack([t, t, t])
    rows = mods["d1_preview"].curve_data(dict(status="V21_OFFLINE", R=R, xyz=xyz, firmware_t_s=t))
    rpy = rows[:, 3:6]
    assert np.max(abs(np.diff(rpy, axis=0))) < 6
    check_rot(R, rot(rpy))
    qd = QuyDao(t, xyz, rpy, np.ones(len(R), bool))
    f = tmp_path / "B1.xlsx"
    _ghi_xlsx_quydao(qd, f, _mac_dinh_cau_truc_excel())
    wb = openpyxl.load_workbook(f, data_only=True)
    try:
        check_rot(R, rot(np.array(list(wb.active.values)[1:])[:, 3:6]))
    finally:
        wb.close()


@pytest.mark.parametrize("yaw", [0, 15, -30])
@pytest.mark.parametrize("tilt", [0, 2])
def test_paper(yaw, tilt):
    d = _load_xu_ly_anh_modules("V42.5")["robot_d1_export"]
    center = np.array([400., 0., 0.])
    slope = np.tan(np.radians(tilt))
    plane = dict(enabled=bool(tilt), a=slope, b=0, c=-400*slope)
    cfg = dict(letter_center_robot_mm=center[:2], paper_z_robot_mm=0, paper_yaw_deg=0)
    moved = dict(cfg, paper_yaw_deg=yaw, paper_plane=plane)
    # Đối chứng độc lập, dốc lên theo X ứng với Ry(-tilt).
    from scipy.spatial.transform import Rotation
    P = Rotation.from_euler("zy", [yaw, -tilt], degrees=True).as_matrix()
    def verify(x, a, y, b):
        assert np.max(abs((y-center) @ P - (x-center))) <= 1e-6
        check_rot(P @ rot(a), rot(b))
        np.testing.assert_allclose(rot(b)[:, :, 2] @ P[:, 2], rot(a)[:, 2, 2], atol=1e-12, rtol=0)
    old, new = [tao_quy_dao("A", 60, vi_tri_giay=c, cfg=CFG.copy()) for c in (cfg, moved)]
    verify(old.xyz_mm, old.rpy_deg, new.xyz_mm, new.rpy_deg)
    from tich_hop.dieu_khien import chuyen_sang_huong_doc
    def reading(q):
        return chuyen_sang_huong_doc(q.xyz_mm, q.meta["ti_le_chu_viet"]["T_robot_paper"])
    np.testing.assert_allclose(reading(old), reading(new), rtol=0, atol=1e-6)
    tr = dict(P=np.array([[0.,0.,0.],[20.,5.,-2.],[0.,8.,0.]]),
              A=rot([[0,0,0],[10,5,0],[0,12,0]])[:, :, 2], t=np.arange(3.))
    x, y = [d.to_robot_rows(tr, dict(d.DEFAULTS, **c), np.zeros(2))[0] for c in (cfg, moved)]
    verify(x[:, :3], x[:, 3:6], y[:, :3], y[:, 3:6])
