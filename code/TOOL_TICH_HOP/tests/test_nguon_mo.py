"""Động học và lệnh PVT tự viết: tự nhất quán, và trùng bản v461 khi máy có nguon_v461."""
import numpy as np
import pytest

from tich_hop.chuan_he_truc import fk_dau_but
from tich_hop.nguon_dong_hoc import V461_MOD_DIR, nap_modules_nguon
from tich_hop.nguon_mo import dh_nghich as nguoc, dh_thuan as thuan, thong_so_robot as ts, trajectory as tr

RNG = np.random.default_rng(3)
Q = np.radians(RNG.uniform(ts.Q_MIN_DO, ts.Q_MAX_DO, (500, 6)))


def test_dong_hoc_thuan_nghich_khop_nhau():
    R, p = thuan.fk_tcp_batch(Q, return_rot=True); R2, p2 = fk_dau_but(Q)
    assert np.abs(R - R2).max() < 1e-12 and np.abs(p - p2).max() < 1e-9
    N = nguoc.nghiem(R, p); ok = np.isfinite(N).all(2)
    for k in range(8):
        R3, p3 = thuan.fk_tcp_batch(N[ok[:, k], k], return_rot=True)
        assert np.abs(p3 - p[ok[:, k]]).max() < 1e-6 and np.abs(R3 - R[ok[:, k]]).max() < 1e-8
    assert ok.any(axis=1).all()


def test_doi_nhanh_va_ngoai_tam_voi_bi_bao():
    q = np.radians([[0, 80, 0, 0, -80, 0], [0, 80, 0, 0, -80, 0], [0, 80, 0, 45, -80, 0]]); R, p = thuan.fk_tcp_batch(q, return_rot=True)
    _, loi, nhay = nguoc.ik_lien_tuc(R, p, q[0]); assert not loi and [n[:2] for n in nhay] == [(2, 3)]
    assert len(nguoc.ik_lien_tuc(R, p + [0, 0, 2000], q[0])[1]) == 3


def test_lenh_pvt_khong_mat_xung():
    d1, _ = tr._quintic_transition(ts.Q_HOME_DO, (5, 80, -5, 3, -80, 10), np.array(ts.GEAR_RATIOS) * 4000 / 360, np.array(ts.SAFE_MOTOR_RPS_45V) * 4000,
                                   np.array(ts.SAFE_MOTOR_ACCEL_RPS2_45V) * 4000, 20000)
    k = np.array(ts.GEAR_RATIOS) * 4000 / 360; d = tr.precompute_q46_segments(tr.to_pvt_segments(d1, k)); n = d["dt_slots"][:, None]
    tong = n * d["vel_q46"] + n * (n - 1) // 2 * d["acc_q46"] + n * (n - 1) * (n - 2) // 6 * d["jrk_q46"]
    assert np.abs(tong - d["dp"] * (1 << 46)).max() <= n.max()                                  # STM32 cộng dồn ra đúng số xung
    assert (d["dp"].sum(0) == np.rint(np.array(d1[-1][1:]) * k) - np.rint(np.array(ts.Q_HOME_DO) * k)).all() and d["fits_q46_wire"].all()


@pytest.mark.skipif(not V461_MOD_DIR.is_dir(), reason="không có nguon_v461 để so")
def test_trung_ban_v461():
    m = nap_modules_nguon("v461"); R, p = thuan.fk_tcp_batch(Q, return_rot=True); R1, p1 = m["dh_thuan"].fk_tcp_batch(Q, return_rot=True)
    assert np.abs(np.asarray(p1) - p).max() < 1e-6 and np.abs(np.asarray(R1) - R).max() < 1e-9
    for t in ("A_MM", "D_MM", "ALPHA_DO", "Q_MIN_DO", "Q_MAX_DO", "Q_HOME_DO", "R_TCP_MAX_MM", "Z_TCP_MIN_MM", "Z_TCP_MAX_MM", "SAFE_MOTOR_RPS_45V", "SAFE_MOTOR_ACCEL_RPS2_45V"):
        assert np.allclose(getattr(ts, t), getattr(m["thong_so_robot"], t)), t
