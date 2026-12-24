"""C40 (23/12): driver HBS57 làm trục đi sau lệnh 19 ms (đo robot thật, K1). LQG phải canh trễ, nếu không sẽ làm rung tăng."""
import re
import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.signal import butter, sosfiltfilt

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tich_hop.duong_dan import FIRMWARE  # noqa: E402
from tich_hop.lqg import lqg_toi_uu as tu  # noqa: E402
from tich_hop.lqg.gains import DEFAULT_LQG_V461_HEADER, DEFAULT_LQR_V461_HEADER, doc_he_so, doc_he_so_lqr  # noqa: E402
from tich_hop.lqg.lqg_rung_khau import thiet_ke_rung_khau, tre_mau  # noqa: E402
from tich_hop.lqg.mo_phong import mo_phong_3_che_do  # noqa: E402
from tich_hop.lqg.lqg_rung_khau import Q_THIET_KE_DO  # noqa: E402

G = doc_he_so(DEFAULT_LQG_V461_HEADER)
NPZ = ROOT / "results" / "ung_vien_1912" / "quy_dao_HOA_v461.npz"


def _giam(d, tre):
    z = np.load(NPZ)
    kw = tu.kw_mo_phong(G, d)
    kw["tre_driver_ms"] = tre
    o = mo_phong_3_che_do(z["H_q"], z["H_t"], gains=G, lqr_gains=doc_he_so_lqr(DEFAULT_LQR_V461_HEADER), seed=1,
                          gioi_han_anh_b=True, **kw)

    def rung(h):
        pd = np.asarray(h["but_xuong"]).astype(bool)
        e = sosfiltfilt(butter(4, 5, "hp", fs=1000, output="sos"), np.asarray(h["tcp_error_mm"]), axis=0)
        return float(np.sqrt(np.mean(np.sum(e[pd] ** 2, 1))))
    goc = rung(o["KHONG"])
    return [100 * (1 - rung(o[m]) / goc) for m in ("LQR", "LQG")], o["LQG"]["metrics"]


def _cu():
    p = tu.tham_so()
    p.update(tre_lenh_ms=0.0, he_so_hc=1.0, loc_cham_hz=0.0)
    return thiet_ke_rung_khau(np.radians(Q_THIET_KE_DO), delta_enc=G["DELTA_ENC"], **p)


@pytest.mark.parametrize("lech_ms", [-5.0, 0.0, 5.0])
def test_lqg_moi_ben_khi_driver_tre(lech_ms):
    (lqr, lqg), m = _giam(tu.thiet_ke(G), np.maximum(np.asarray(tu.TRE_LENH_MS) + lech_ms, 1.0))
    assert m["so_lan_tu_ngat"] == 0 and m["inj_cuoi_abs_max"] == 0
    assert lqg > 40.0 and lqg > lqr - 8.0, (lqr, lqg)


@pytest.fixture
def tat_canh(monkeypatch):
    """C53 thêm canh dao động nên bộ hệ số hỏng cũng không còn làm rung tăng; tắt đi để kiểm riêng hệ số."""
    from tich_hop.lqg import lqg_rung_khau as rk
    monkeypatch.setattr(rk, "CANH_BUOC", (1e6,) * 6)


def test_lqg_cu_hong_khi_driver_tre(tat_canh):
    """Lý do phải làm C40: bản cũ tốt khi driver không trễ, nhưng làm rung TĂNG khi trễ 19 ms."""
    d = _cu()
    assert _giam(d, 0.0)[0][1] > 50.0
    assert _giam(d, 19.0)[0][1] < 0.0


def test_header_firmware_dung_tre_trong_tool():
    h = (FIRMWARE / "Core" / "Inc" / "lqg_rung_khau_v461.h").read_text("utf-8")
    d_ref, d_m = tre_mau(tu.TRE_LENH_MS)
    for ten, v in (("LQGRK_D_REF", d_ref), ("LQGRK_D_M", d_m)):
        assert [int(x) for x in re.search(ten + r"\[6\] = \{([^}]*)\}", h).group(1).split(",")] == list(v)
    m = (FIRMWARE / "Core" / "Src" / "main.c").read_text("utf-8")
    assert m.index("lqgrk_dat_tham_chieu(&lqgrk_st, lqgg_dq);") < m.index("lqgrk_capnhat(&lqgrk_st, yq, yw, lqgg_tau, h3);")


def test_c50_khai_19ms_ca_6_khop_lam_rung_tang(tat_canh):
    """C50: robot thật K2–K5 chỉ trễ 3 ms. Bản khai 19 ms cho cả 6 khớp (C40) làm rung TĂNG; bản hiện tại giảm."""
    p = tu.tham_so()
    p.update(tre_lenh_ms=19.0, he_so_hc=0.3, w_luc=0.03)
    d = thiet_ke_rung_khau(np.radians(Q_THIET_KE_DO), delta_enc=G["DELTA_ENC"], **p)
    assert _giam(d, tu.TRE_LENH_MS)[0][1] < _giam(tu.thiet_ke(G), tu.TRE_LENH_MS)[0][1] - 20.0


def test_c53_canh_dao_dong_cuu_he_so_hong():
    """Cùng hệ số hỏng đó, có canh dao động: LQG tự về LQR nên vẫn giảm rung."""
    p = tu.tham_so()
    p.update(tre_lenh_ms=19.0, he_so_hc=0.3, w_luc=0.03)
    d = thiet_ke_rung_khau(np.radians(Q_THIET_KE_DO), delta_enc=G["DELTA_ENC"], **p)
    assert _giam(d, tu.TRE_LENH_MS)[0][1] > 40.0


def test_c50_u_khong_nhanh_hon_bo_phat_xung():
    from tich_hop.lqg.lqg_rung_khau import gioi_han_u
    from tich_hop.lqg.mo_phong import ANH_B_CAP_BUOC_MS, ANH_B_TOTAL_MAX_BUOC
    dq = np.asarray(G["DQ_STEP"], float)
    v, a = gioi_han_u(G)
    assert np.all(v / dq <= np.asarray(ANH_B_CAP_BUOC_MS) + 1e-3)
    assert np.all(a / dq <= np.asarray(ANH_B_TOTAL_MAX_BUOC) + 1e-3)
