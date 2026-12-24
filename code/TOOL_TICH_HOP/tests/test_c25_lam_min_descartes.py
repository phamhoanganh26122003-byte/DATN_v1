"""C25 (20/12/2026, Claude): làm mịn Descartes trước lập lịch + đo lệch vị trí/hướng đầu bút dọc quỹ đạo.
Chỉ dùng FK/IK chuẩn v461 (chuan_he_truc), không cần ghép chữ, không mở COM."""
import numpy as np

from tich_hop.chuan_he_truc import fk_dau_but, goc_lech_do
from tich_hop.he_truc import R_sang_rpy_deg_lien_tuc, rpy_deg_sang_R
from tich_hop.kiem_duong_dau_but import do_lech_duong
from tich_hop.lam_min_quy_dao import _exp_so3, ik_newton, lam_min_quy_dao
from tich_hop.quy_dao import QuyDao


def _quy_dao_tron(n=40):
    q = np.radians([-4.28, 72.48, -15.82, 7.35, -72.24, -7.57])
    c = np.array([450.0, 0.0, -8.0]); qs, xs, Rs = [], [], []
    for i in range(n):
        a = 1.6 * np.pi * i / n
        p = c + [15 * np.cos(a), 15 * np.sin(a), 0.0]
        R = np.diag([1.0, -1.0, -1.0]) @ _exp_so3(np.array([0.3 * np.sin(a), 0.2, 0.6 * a]))
        q, ok = ik_newton(p, R, q); assert ok
        qs.append(q.copy()); xs.append(p); Rs.append(R)
    return QuyDao(t_s=np.arange(n) * 0.1, xyz_mm=np.array(xs), rpy_deg=R_sang_rpy_deg_lien_tuc(np.array(Rs)),
                  but_xuong=np.ones(n, bool), q_deg=np.degrees(qs))


def _noi_suy_khop(qd, k=8):
    q = np.asarray(qd.q_deg); f = np.arange(k) / k
    Q = (q[:-1, None] + f[None, :, None] * (q[1:] - q[:-1])[:, None]).reshape(-1, 6)
    return np.vstack([Q, q[-1:]])


def test_ik_newton_dung_tu_the():
    qd = _quy_dao_tron(10)
    R, p = fk_dau_but(np.radians(qd.q_deg))
    assert np.abs(p - qd.xyz_mm).max() < 1e-6
    assert goc_lech_do(R, rpy_deg_sang_R(qd.rpy_deg)).max() < 1e-6


def test_lam_min_giu_diem_goc_va_giam_lech():
    qd = _quy_dao_tron()
    qd2, info = lam_min_quy_dao(qd)
    qd2.validate()
    assert info["so_ik_loi"] == 0 and info["so_diem_sau"] > len(qd)
    # điểm gốc giữ nguyên (thứ tự, XYZ, RPY, q)
    goc = np.isin(qd2.t_s, qd.t_s)
    assert goc.sum() == len(qd)
    assert np.array_equal(qd2.xyz_mm[goc], qd.xyz_mm) and np.array_equal(qd2.q_deg[goc], qd.q_deg)
    # mọi điểm (cả điểm chèn) đúng tư thế: FK(q) = (xyz, rpy)
    assert info["lech_tai_diem_mm"] < 1e-6 and info["lech_tai_diem_do"] < 1e-6
    # giữa hai điểm: đúng đoạn thẳng XYZ + slerp RPY
    assert info["lech_giua_diem_sau"]["vi_tri_mm"] <= 0.002 + 1e-9
    assert info["lech_giua_diem_sau"]["huong_do"] <= 0.02 + 1e-9
    # đo độc lập dọc quỹ đạo nội suy khớp: tốt hơn rõ, không ấn sâu hơn thiết kế quá 1 µm
    a = do_lech_duong(_noi_suy_khop(qd), np.ones(len(_noi_suy_khop(qd)), bool), qd)
    b = do_lech_duong(_noi_suy_khop(qd2), np.ones(len(_noi_suy_khop(qd2)), bool), qd)
    assert b["lech_vi_tri_max_mm"] < 0.25 * a["lech_vi_tri_max_mm"]
    assert b["lech_vi_tri_max_mm"] < 0.003 and b["lech_huong_max_do"] < 0.02
    assert b["an_but_max_mm"] <= 8.001 < a["an_but_max_mm"]
    assert b["truc_but_xuong"]


def test_lqg_toi_uu_duy_nhat_on_dinh():
    from tich_hop.lqg import lqg_toi_uu
    from tich_hop.lqg.gains import DEFAULT_LQG_V461_HEADER, doc_he_so
    from tich_hop.so_sanh_rung import CHE_DO_SO_SANH
    assert CHE_DO_SO_SANH == ("KHÔNG", "LQR", "LQG")
    d = lqg_toi_uu.thiet_ke(doc_he_so(DEFAULT_LQG_V461_HEADER))
    assert d["rho_vong_kin"] < 1.0 and d["rho_kalman"] < 1.0


def test_lqr_va_lqg_toi_uu_chung_K():
    """C28: LQR = cùng K, trạng thái mô hình (L = 0); LQG = thêm Kalman. Cả hai cùng cấp cho mo_phong."""
    from tich_hop.lqg import lqg_toi_uu
    from tich_hop.lqg.gains import DEFAULT_LQG_V461_HEADER, doc_he_so
    g = doc_he_so(DEFAULT_LQG_V461_HEADER)
    d = lqg_toi_uu.thiet_ke(g)
    dr = lqg_toi_uu.thiet_ke_lqr(None, d)
    assert np.array_equal(dr["K"], d["K"]) and not np.any(dr["L"]) and np.any(d["L"])
    kw = lqg_toi_uu.kw_mo_phong(None, d)
    assert set(kw) == {"lqg_ghep", "lqr_ghep", "tau_lqg_tham_chieu", "tre_driver_ms"}
