"""Kiểm ngoại tuyến ràng buộc ILC 10 ms bằng Oracle C v461."""
import numpy as np
import pytest
from tich_hop.lqg.bu_truoc_hoc import hoc_bu_truoc, ap_vao_quy_dao
from tich_hop.lqg.gains import (doc_he_so, doc_he_so_lqr, DEFAULT_LQG_V461_HEADER,
                                DEFAULT_LQR_V461_HEADER)


def test_tu_choi_nhip_sai_va_buoc_nhay():
    q = np.zeros((10,6))
    with pytest.raises(ValueError, match="10 ms"):
        hoc_bu_truoc(q, np.arange(10)*.02, None, None, kiem_move_10ms=True)
    q[1:,2] = .01
    with pytest.raises(ValueError, match="vượt MOVE"):
        hoc_bu_truoc(q, np.arange(10)*.01, None, None, kiem_move_10ms=True)


def test_dinh_thoi_va_kiem_tra_lenh_that():
    t = np.linspace(0, .6, 31)
    q = np.zeros((len(t),6))
    q[:,1] = 1.25
    q[:,2] = -.25 + .02*np.sin(t*10)
    q[:,4] = -1.
    orig = q.copy()
    d, m = hoc_bu_truoc(q, t, doc_he_so(DEFAULT_LQG_V461_HEADER),
                        doc_he_so_lqr(DEFAULT_LQR_V461_HEADER), dinh_thoi_move=True,
                        so_vong=2, but_xuong=t>.01)
    assert m['oracle_c']['available'] and m['oracle_c']['so_loi']==0
    assert m['bang_thong']['ok']
    np.testing.assert_array_equal(q, orig)
    np.testing.assert_allclose(np.diff(m['t_move_s']),.01)
    np.testing.assert_allclose(m['q_move_rad'][[0,-1]], q[[0,-1]], atol=1e-12)
    np.testing.assert_allclose(m['points_move_deg'][:,1:],
        np.degrees(ap_vao_quy_dao(m['q_move_rad'],m['t_move_s'],d)))
