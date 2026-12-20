"""Nghiem thu bu truoc hoc (ILC) - chi mo phong. 20/12 Claude. Chay ~3-5 phut."""
from pathlib import Path
import numpy as np
import pytest

from tich_hop.lqg import mo_phong as mp
from tich_hop.lqg.bu_truoc_hoc import hoc_bu_truoc, nhan_dang_tu_encoder, _lenh_roi_rac
from tich_hop.lqg.gains import doc_he_so, doc_he_so_lqr

NPZ = Path(__file__).resolve().parents[1] / "results" / "ung_vien_1912" / "quy_dao_HOA_v461.npz"


@pytest.fixture(scope="module")
def du_lieu():
    if not NPZ.exists():
        pytest.skip("thieu quy_dao_HOA_v461.npz")
    z = np.load(NPZ)
    from tich_hop.lqg.gains import DEFAULT_LQG_V461_HEADER, DEFAULT_LQR_V461_HEADER
    return z, doc_he_so(DEFAULT_LQG_V461_HEADER), doc_he_so_lqr(DEFAULT_LQR_V461_HEADER)


def _rms(q, t, g, r, d=None, **kw):
    o = mp.mo_phong_3_che_do(q, t, gains=g, lqr_gains=r, seed=1, luu_lich_su=False,
                             gioi_han_anh_b=True, motor_disturb_rad=d, **kw)
    return {m: float(o[m]["metrics"]["TCP_RMS_mm"]) for m in ("KHONG", "LQR")}


@pytest.mark.parametrize("chu", ["H", "O", "A", "DAU_NGA"])
def test_giam_toi_thieu(du_lieu, chu):
    z, g, r = du_lieu
    if chu == "DAU_NGA":
        from tich_hop.xuat_excel import tao_quy_dao_dau_thanh_doc_lap
        from tich_hop.dieu_khien import kiem_tra_quy_dao
        qd, _ = tao_quy_dao_dau_thanh_doc_lap(chu, co_chu_mm=60., phien_ban="V42.5",
                                                he_so_rong=1., nguon_datn="v461")
        kh = kiem_tra_quy_dao(qd, nguon_datn="v461", tinh_so_sanh_em=False)
        assert kh.ok, kh.issues
        n1, n2, _ = kh.phase_points
        pts = kh.points_goc[max(n1-1, 0):max(n1-1, 0)+n2]
        q, t = np.radians(pts[:, 1:7]), pts[:, 0]-pts[0, 0]
    else:
        q, t = z[chu + "_q"], z[chu + "_t"]
    d, info = hoc_bu_truoc(q, t, g, r)
    assert info["dt_lenh_s"] == 0.01
    for kw, nguong in [({}, 80.0), ({"mass_scale": 1.2}, 70.0), ({"mass_scale": 0.8}, 70.0),
                       ({"k_scale": 0.8}, 70.0), ({"k_scale": 1.2}, 70.0), ({"k_scale": 1.25}, 70.0)]:
        b0 = _rms(q, t, g, r, None, **kw)["KHONG"]
        rr = _rms(q, t, g, r, d, **kw)
        for m in ("KHONG", "LQR"):
            assert 100 * (1 - rr[m] / b0) >= nguong, (chu, kw, m, rr[m], b0)


def test_lenh_10ms_la_tuyen_tinh_tung_doan():
    d = np.sin(np.linspace(0, 20, 1001))[:, None] * np.ones((1, 6))
    dl = _lenh_roi_rac(d, 0.0, 0.01)
    # tai cac moc 10 ms gia tri giu nguyen, o giua la noi suy tuyen tinh
    assert np.allclose(dl[::10], d[::10])
    assert np.allclose(dl[5], 0.5 * (d[0] + d[10]))


def test_nhan_dang_tu_encoder(du_lieu):
    z, g, r = du_lieu
    q, t = z["O_q"], z["O_t"]
    o = mp.mo_phong_3_che_do(q, t, gains=g, lqr_gains=r, seed=1, luu_lich_su=True, gioi_han_anh_b=True,
                             mass_scale=0.8, k_scale=1.0)
    kq = nhan_dang_tu_encoder(q, t, g, r, o["KHONG"]["q_enc"], o["KHONG"]["v_enc"], luoi=(0.8, 1.0, 1.2))
    assert (kq["mass_scale"], kq["k_scale"]) == (0.8, 1.0)


def test_log_1ms_va_chieu_lenh(tmp_path):
    from tich_hop.lqg.ilc_offline import doc_log_encoder, luoi_lenh
    p = tmp_path / "encoder.csv"
    header = "t_us," + ",".join(f"{k}_{j}" for k in ("q_enc","v_enc") for j in range(1,7))
    np.savetxt(p, np.column_stack(([100,2100], np.vstack((np.zeros(12), np.arange(12))))),
               delimiter=",", header=header, comments="")
    q, v = doc_log_encoder(p, [0, .002])
    np.testing.assert_allclose(np.column_stack((q,v))[1], np.arange(12)/2)
    with pytest.raises(ValueError):
        doc_log_encoder(p, [0, .01])
    pts = np.column_stack(([0, .025], np.zeros((2,6))))
    d = np.full((26,6),.002)
    ref, cmd = luoi_lenh(pts, d)
    np.testing.assert_allclose(ref[:,0], [0,.01,.02,.025])
    np.testing.assert_allclose(cmd[:,1:], np.degrees(.002))


def test_cache_phan_biet_tham_so(tmp_path, monkeypatch):
    from tich_hop.lqg import ilc_offline as h
    monkeypatch.setattr(h, "CACHE", tmp_path)
    monkeypatch.setattr(h, "hoc_bu_truoc", lambda *a, **kw: (np.zeros((21,6)), {}))
    q = np.zeros((3,6))
    def hit(**kw):
        return h.hoc_cache(q, np.array([0,.01,.02]), {"a":np.array([1])}, {}, **kw)[1]["cache_hit"]
    assert not hit() and hit()
    assert not hit(mass_scale=.8) and not hit(k_scale=1.2)
    q[1,2] = .1
    assert not hit()
