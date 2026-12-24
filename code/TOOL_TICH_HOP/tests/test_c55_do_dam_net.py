"""C55 (23/12/2026): cả chuỗi chữ đậm như nhau; điểm mực và góc bút không đổi; bề rộng nét đổi theo cỡ chữ."""
import numpy as np
import pytest

from tich_hop import do_dam_net as dd
from tich_hop.ghep_chu import tao_quy_dao
from tich_hop.he_truc import rpy_deg_sang_R

TAT = {"do_dam_net": {"bat": False}}


def _muc(q):
    a = rpy_deg_sang_R(q.rpy_deg)[:, :, 2]
    return (q.xyz_mm - a * (q.xyz_mm[:, 2] / a[:, 2])[:, None])[:, :2]


def _rong_tb(q, i0, i1):
    an, rong = dd._bang_ngoi(); z = q.xyz_mm[i0:i1, 2]; on = z < 0; m = _muc(q)[i0:i1]
    ds = np.r_[np.linalg.norm(np.diff(m, axis=0), axis=1) * (on[1:] & on[:-1]), 0]
    return float((np.interp(-z, an, rong) * ds)[on].sum() / ds[on].sum())


@pytest.mark.parametrize("chu,u", [("BÌNH", 40.0), ("PHÚC", 40.0), ("HOẠ MỸ", 40.0), ("NGÃ", 30.0)])
def test_moi_chu_moi_dau_dam_nhu_nhau(chu, u):
    cu, q = tao_quy_dao(chu, u, cfg=TAT), tao_quy_dao(chu, u)
    assert len(cu) == len(q) and np.array_equal(cu.rpy_deg, q.rpy_deg) and np.array_equal(cu.but_xuong, q.but_xuong)
    assert np.abs(_muc(q) - _muc(cu)).max() < 1e-6                             # nét trên giấy ở nguyên chỗ cũ
    assert q.xyz_mm[:, 2].min() >= -8.0 - 1e-9
    assert np.array_equal(q.xyz_mm[cu.xyz_mm[:, 2] >= 0], cu.xyz_mm[cu.xyz_mm[:, 2] >= 0])
    xuong = np.asarray(cu.but_xuong, bool)
    assert (q.xyz_mm[xuong, 2] < 0).all() == (cu.xyz_mm[xuong, 2] < 0).all()
    dich = dd.BE_RONG_U * u; rong = []
    for r in q.meta["ti_le_chu_viet"]["char_records"]:
        for k in ("base_idx_range", "tone_idx_range"):
            if r.get(k):
                rong.append(_rong_tb(q, *r[k]))
    assert max(rong) <= 1.12 * dich and min(rong) >= 0.88 * dich, rong
    assert q.meta["ik"]["status"] == "IK_OK"


def test_net_nho_theo_co_chu_va_tat_duoc():
    r = {u: _rong_tb(tao_quy_dao("A", u), 0, 10**6) for u in (25.0, 40.0, 60.0)}
    assert r[25.0] < 0.75 * r[40.0] and r[60.0] > 1.2 * r[40.0]
    assert tao_quy_dao("A", 25.0, cfg=TAT).meta["do_dam_net"] == {"bat": False}


def test_doi_an_lien_tuc_tang_dan():
    an, rong = dd._bang_ngoi(); p = np.linspace(0, 8, 4001)
    for k in (0.3, 0.55, 1.0, 1.7):
        y = dd._doi_an(p, k, an, rong)
        assert y[0] == 0 and (np.diff(y) >= -1e-9).all() and np.abs(np.diff(y)).max() < 0.02 and y.max() <= 8.0 + 1e-9
    assert np.abs(dd._doi_an(p, 1.0, an, rong) - p).max() < 0.02
