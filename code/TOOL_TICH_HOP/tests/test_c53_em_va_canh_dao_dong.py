"""C53 (23/12): chuỗi tọa độ êm là mặc định; LQG tự về LQR khi encoder dao động."""
import numpy as np
import pytest

from tich_hop.dieu_khien import SMOOTH_AMAX_RPS2, kiem_tra_quy_dao
from tich_hop.ghep_chu import tao_quy_dao
from tich_hop.lam_tron_net import lam_tron_net
from tich_hop.lqg import lqg_toi_uu as tu
from tich_hop.lqg.gains import DEFAULT_LQG_V461_HEADER, doc_he_so

BUOC_DO = np.array([18, 70, 100, 33, 21, 1]) * 4000 / 360


def test_lich_mac_dinh_em_khong_giat():
    qd = tao_quy_dao("O", 40.0)
    em, nhanh = kiem_tra_quy_dao(qd), kiem_tra_quy_dao(qd, che_do_lap_lich="viet_nhanh_nhat", tinh_so_sanh_em=False)
    assert em.ok and nhanh.ok and em.che_do_lap_lich == "em_hon"

    def gia_toc(k):
        n1, n2, _ = k.phase_points
        p = k.points_goc[n1:n1 + n2 - 1]
        v = np.diff(p[:, 1:7] * BUOC_DO, axis=0) / np.diff(p[:, 0])[:, None]
        return np.diff(v, axis=0) / np.diff(p[:, 0])[1:, None], np.diff(p[:, 0]).mean()

    (a, dt), (b, dtb) = gia_toc(em), gia_toc(nhanh)
    assert np.abs(a).max() <= 1.05 * SMOOTH_AMAX_RPS2 * 4000
    giat = lambda x, d: np.sqrt(np.mean((np.diff(x, axis=0) / d) ** 2, axis=0))[:5].sum()      # độ giật RMS
    assert giat(a, dt) < 0.2 * giat(b, dtb)


def test_lam_tron_giu_dau_net_va_khong_an_sau_hon():
    qd = tao_quy_dao("S", 40.0)
    moi, info = lam_tron_net(qd)
    assert info["bat"] and info["lech_net_max_mm"] < 0.35
    assert moi.xyz_mm[:, 2].min() >= qd.xyz_mm[:, 2].min() - 1e-9
    assert np.allclose(moi.xyz_mm[[0, -1]], qd.xyz_mm[[0, -1]]) and (np.diff(moi.t_s) > 0).all()
    dau = lambda q: q.xyz_mm[np.flatnonzero(np.diff(np.r_[0, q.but_xuong.astype(int)]) == 1)]
    assert np.allclose(dau(moi), dau(qd), atol=0.7)


@pytest.mark.parametrize("bien_do,mong", [(2.0, False), (60.0, True)])
def test_canh_dao_dong(bien_do, mong):
    g = doc_he_so(DEFAULT_LQG_V461_HEADER)
    o = tu.tao_bo_dieu_khien(None, tu.thiet_ke(g))(g)
    dq = np.asarray(g["DQ_STEP"], float)
    for k in range(1000):
        y = np.zeros(6); y[2] = bien_do * np.sin(2 * np.pi * 16 * k * 1e-3) * dq[2]      # K3 rung 16 Hz như log 23/12
        o._step_fast_inplace(y, None, apply=1, tau=np.zeros(6))
    assert o.da_tat_hc is mong and o.w_hc == (0.0 if mong else 1.0)
