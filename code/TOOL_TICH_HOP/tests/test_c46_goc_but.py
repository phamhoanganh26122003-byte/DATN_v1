"""C46 (23/12): bút không xoay tại chỗ; góc bút chỉ đổi trong lúc kéo nét; nét mực và độ ấn Z giữ nguyên."""
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tich_hop import chu_hoan_thien as ch, goc_but as gb, ti_le_chu_viet as tl  # noqa: E402
from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402
from tich_hop.he_truc import rpy_deg_sang_R  # noqa: E402


def _muc(q):
    a = rpy_deg_sang_R(q.rpy_deg)[:, :, 2]
    return (q.xyz_mm - a * (q.xyz_mm[:, 2] / a[:, 2])[:, None])[:, :2]


def _goc(q):
    R = rpy_deg_sang_R(q.rpy_deg)
    return np.degrees(np.arccos(np.clip(0.5 * (np.einsum("nij,nij->n", R[:-1], R[1:]) - 1), -1, 1)))


@pytest.mark.parametrize("chu", ["X", "Ô", "G"])
def test_du_lieu_dong_goi_khong_xoay_tai_cho_va_giu_net(chu):
    tho = tl.lay_ky_tu_tho(chu, "V42.5")
    p = np.column_stack([-tho["xy_read"][:, 1], -tho["xy_read"][:, 0], tho["z_abs"]])
    muc = gb._tach(p, rpy_deg_sang_R(tho["rpy_deg"]))[0]
    pd = np.asarray(tho["but_xuong"], bool)
    if chu != "G":                                                                    # G chỉ kiểm phần méo mực
        assert gb.do_xoay_tai_cho(p, tho["rpy_deg"], pd)["xoay_tai_cho_do"] > 10.0      # góc đo gốc: lỗi người dùng thấy
    q = tao_quy_dao(chu, 40.0, cfg={"do_dam_net": {"bat": False}})                    # C55: độ đậm nét kiểm riêng ở test_c55
    info = q.meta["goc_but"]
    assert info["xoay_tai_cho_do"] == 0.0 and "truoc" not in info                    # dữ liệu tự nó đã đạt, không phải sửa lúc chạy
    ds = np.linalg.norm(np.diff(_muc(q), axis=0), axis=1)
    on = q.but_xuong[1:] & q.but_xuong[:-1]
    assert np.all(_goc(q)[on] <= gb.K_GIAY * ds[on] + 0.02)
    muc = muc * q.meta["ti_le_chu_viet"]["char_records"][0]["scale_factor"]
    m = _muc(q)
    assert np.abs((m - m[pd].mean(0)) - (muc - muc[pd].mean(0))).max() < 1e-2        # mực phóng đúng tỉ lệ, không méo
    assert np.abs(q.xyz_mm[:, 2] - tho["z_abs"]).max() < 1e-6
    assert q.meta["ik"]["status"] == "IK_OK"
    assert np.degrees(np.arccos(-rpy_deg_sang_R(q.rpy_deg)[:, 2, 2])).max() <= 45.0


def test_file_dong_goi_du_34_va_dung_ban():
    goi = ch._nap_goi()
    assert set(goi) == set(ch.CHU + ch.DAU) and len(goi) == 34


@pytest.mark.parametrize("co_chu", [20.0, 60.0])
def test_tu_co_dau_o_co_chu_khac(co_chu):
    q = tao_quy_dao("QUẢ", co_chu)
    assert q.meta["goc_but"]["xoay_tai_cho_do"] == 0.0 and q.meta["ik"]["status"] == "IK_OK"


def test_dung_yen_va_nhan_but_thi_goc_khong_doi():
    # bút hạ thẳng, đứng 5 mẫu trong lúc góc đo quay 40°, rồi kéo 60 mm
    n = 40
    xyz = np.zeros((n, 3))
    xyz[:, 0] = 400.0
    xyz[:5, 2], xyz[5:, 2] = np.linspace(10, 0, 5), -3.0
    xyz[10:, 1] = np.linspace(0, 60, n - 10)
    rpy = np.tile([180.0, 0.0, 0.0], (n, 1))
    rpy[5:10, 1] = np.linspace(0, 40, 5)
    rpy[10:, 1] = 40.0
    cfg = {"letter_center_robot_mm": [400.0, 0.0], "paper_z_robot_mm": 0.0}
    x2, r2, info = gb.ap_dung(xyz, rpy, xyz[:, 2] < -0.01, cfg)
    assert info["xoay_tai_cho_do"] == 0.0
    assert np.abs(np.diff(x2[:, 2]) - np.diff(xyz[:, 2])).max() < 1e-9
