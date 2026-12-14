import numpy as np
import pytest
from tich_hop.lqg.gains import DEFAULT_LQG_V2_HEADER, doc_he_so, doc_he_so_lqr
from tich_hop.lqg.kiem_tra import kiem_tra_72, kiem_tra_72_lqr
from tich_hop.lqg.mo_hinh import p
from tich_hop.lqg.mo_phong import mo_phong_3_che_do

ORIG_SHA256 = "4c275d2a43a3bb8be8bbd27009b795f05e3c1b77982e069cc333e917756b879a"


def test_headers_v2_and_orig_unchanged():
 g0 = doc_he_so()
 assert g0["sha256"] == ORIG_SHA256
 lqr = doc_he_so_lqr()
 assert lqr["K"].shape == (6, 3) and np.isfinite(lqr["K"]).all()
 assert float(lqr["DEADZONE_STEPS"]) >= 1.0
 g2 = doc_he_so(DEFAULT_LQG_V2_HEADER)
 assert int(g2["FF_ON"]) == 0 and g2["HAS_TAU_INPUT"] == 1
 assert g2["E"] is not None and g2["E"].shape == (6, 6) and np.isfinite(g2["E"]).all()


@pytest.mark.parametrize("k_scale", [0.7, 1.0, 1.3])
def test_audit_72_lqr_and_lqg_v2_robust_stiffness(k_scale):
 lqr = doc_he_so_lqr()
 g2 = doc_he_so(DEFAULT_LQG_V2_HEADER)
 r_lqr = kiem_tra_72_lqr(lqr, k_scale=k_scale)
 r_lqg = kiem_tra_72(gains=g2, k_scale=k_scale)
 assert r_lqr["stable_count"] == 72 and r_lqr["max_rho"] < 1.0
 assert r_lqg["stable_count"] == 72 and r_lqg["max_rho"] < 1.0


def test_mo_phong_schema2_encoder_psd_and_bu_truoc_non_degrading():
 t = np.arange(120) * 0.001
 q = np.tile(np.asarray(p["q_dh_cad0_rad"]), (len(t), 1)).astype(float)
 q[:, 1] += 0.015 * np.sin(2.0 * np.pi * 1.5 * t)
 pd = np.ones(len(t), dtype=bool)
 g2 = doc_he_so(DEFAULT_LQG_V2_HEADER)
 lqr = doc_he_so_lqr()
 res = mo_phong_3_che_do(q, t, gains=g2, lqr_gains=lqr, but_xuong=pd, bu_truoc=True, seed=7)
 for name, r in res.items():
  assert "acc_proxy_m_s2" not in r
  assert "v_ref" in r and "e_q" in r and "e_v" in r
  m = r["metrics"]
  assert len(m["e_v_psd_peak_hz"]) == 6 and len(m["e_v_psd_band_rms"]) == 6
  assert np.isfinite(m["e_v_psd_band_rms"]).all()
 base = res["KHONG"]["metrics"]["TCP_RMS_mm"]
 assert res["LQR"]["metrics"]["TCP_RMS_mm"] <= base + 1e-3
 assert res["LQG"]["metrics"]["TCP_RMS_mm"] <= base + 1e-3
