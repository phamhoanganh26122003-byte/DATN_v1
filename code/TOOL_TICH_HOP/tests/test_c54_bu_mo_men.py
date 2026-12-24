"""C54 (23/12): bù trực tiếp mô-men quỹ đạo (K_τ), trọng lực dây cung HOME → vùng viết, mã C = Python; làm tròn nét khi góc bút qua ±180°."""
import ctypes as ct
import re
import shutil
import subprocess

import numpy as np
import pytest

from tich_hop.duong_dan import FIRMWARE
from tich_hop.lqg import gains as G, lqg_rung_khau as rk, lqg_toi_uu as tu, mo_hinh as mh
from tich_hop.lqg.lqg_rung_khau import Q_THIET_KE_DO

GS = G.doc_he_so(G.DEFAULT_LQG_V461_HEADER)
HOME = np.radians([0, 90, 0, 0, -90, 0])
VIET = np.radians([[-4.28, 72.48, -15.82, 7.35, -72.24, -7.57], [0, 84.27, -12.27, 0, -72.0, 0], [0.18, 80.48, -15.68, 3.07, -72.03, -0.95]])


def test_trong_luc_day_cung_dung_hon_dao_ham_mot_tu_the():
    g = lambda q: mh.mg_v461(q)[1]
    qd = np.radians(Q_THIET_KE_DO)
    G0 = np.column_stack([(g(qd + e) - g(qd - e)) / 2e-5 for e in np.eye(6) * 1e-5])
    that = np.array([g(q) - g(HOME) for q in VIET])
    moi, cu = (np.abs(that - (VIET - HOME) @ M.T).max(0) for M in (rk.G_TRONG_LUC, G0))
    assert (moi[1:3] < 0.5).all() and (cu[1:3] > 1.2).all(), (moi, cu)


def test_k_tau_giu_khau_dung_cho_khi_mo_men_khong_doi():
    p = tu.tham_so() | {"he_so_tau": 1.0}
    d = rk.thiet_ke_rung_khau(np.radians(Q_THIET_KE_DO), delta_enc=GS["DELTA_ENC"], **p)
    tau = np.array([0.0, 7.0, 1.0, 0.3, 0.2, 0.0])
    x = np.zeros(36)
    for _ in range(4000):
        x = d["Aa"] @ x + d["Ba"] @ (-d["K"] @ x + d["KT"] @ tau) + d["Ea"] @ tau
    assert np.abs(x[6:11]).max() < 1e-7                                # khâu không lệch
    assert abs(x[1]) > 3e-4                                            # vì động cơ đã bù phần lò xo truyền động võng


@pytest.mark.skipif(shutil.which("gcc") is None, reason="không có gcc")
@pytest.mark.parametrize("lqg", (0, 1))
def test_ma_c_giong_python_khi_co_mo_men(tmp_path, lqg):
    c = FIRMWARE / "Core" / "Src" / "lqg_rung_khau_v461.c"
    h = (FIRMWARE / "Core" / "Inc" / "lqg_rung_khau_v461.h").read_text("utf-8")
    assert float(re.search(r"LQGRK_HYST = ([\d.]+)f", h).group(1)) == tu.HYST
    (tmp_path / "p.c").write_text("""#include "lqg_rung_khau_v461.h"
static const int L[6]={2,4,5,4,4,1};
void chay(int n,int lqg,const double*Q,const double*V,const double*A,const double*Y,int*U){lqgrk_state_t s;lqgrk_reset(&s);lqgrk_hieu_chinh=lqg;int inj[6]={0};
for(int k=0;k<n;k++){float d[6],y[6],yw[6]={0},v[6],a[6],t[6];int32_t h[6],in[6];
for(int j=0;j<6;j++){int i=6*k+j;d[j]=Q[i];v[j]=V[i];a[j]=A[i];y[j]=Y[i];}
lqgrk_tau_ref(a,v,d,t);lqgrk_dat_tham_chieu(&s,d);lqgrk_capnhat(&s,y,yw,t,h);
for(int j=0;j<6;j++){int e=h[j]-inj[j];if(e>L[j])e=L[j];if(e<-L[j])e=-L[j];inj[j]+=e;in[j]=inj[j];U[6*k+j]=inj[j];}
lqgrk_du_doan(&s,in,t,1);}}""")
    subprocess.check_call(["gcc", "-O2", "-Wall", "-shared", "-fPIC", "-o", str(tmp_path / "p.so"), str(tmp_path / "p.c"), str(c), f"-I{c.parents[1] / 'Inc'}", "-lm"])
    t = np.arange(3000) * 1e-3; T = 3.0; x = t / T
    di = (VIET[1] - HOME)[None, :]
    Q = di * (x**3 * (10 - 15 * x + 6 * x**2))[:, None]; V = np.gradient(Q, 1e-3, axis=0); A = np.gradient(V, 1e-3, axis=0)
    Y = np.zeros_like(Q)
    for j, tre in enumerate(tu.TRE_LENH_MS):
        Y[int(tre):, j] = Q[:-int(tre), j] - Q[int(tre):, j]           # encoder đi sau lệnh, đúng độ trễ đã khai
    U = np.zeros((len(t), 6), np.int32); tr = lambda a, k: np.ascontiguousarray(a).ctypes.data_as(ct.POINTER(k))
    ct.CDLL(str(tmp_path / "p.so")).chay(len(t), lqg, tr(Q, ct.c_double), tr(V, ct.c_double), tr(A, ct.c_double), tr(Y, ct.c_double), U.ctypes.data_as(ct.POINTER(ct.c_int)))
    d = tu.thiet_ke(GS)
    o = (tu.tao_bo_dieu_khien(GS, d) if lqg else tu.tao_lqr(GS, tu.thiet_ke_lqr(GS, d)))(GS)
    tau = rk.tau_tham_chieu(A, V, Q, np.radians(Q_THIET_KE_DO), tu.HE_SO_MA_SAT)
    W = np.zeros_like(U)
    for k in range(len(t)):
        o.dat_tham_chieu(Q[k]); o._step_fast_inplace(Y[k], None, apply=1, tau=tau[k]); W[k] = o.inj
    assert np.abs(U - W).max() <= 1 and np.abs(W[:, 1]).max() > 5, np.abs(W).max(0)


def test_lam_tron_net_khi_goc_but_qua_180_do():
    from tich_hop import ghep_chu
    from tich_hop.lam_tron_net import lam_tron_net
    from tich_hop.quy_dao import QuyDao

    q = ghep_chu.tao_quy_dao("I", 40.0)
    a, i0 = lam_tron_net(q)
    A = np.array(q.rpy_deg, float); A[::2, 0] -= 360.0                 # cùng một hướng bút, viết theo hai cách
    b, i1 = lam_tron_net(QuyDao(t_s=q.t_s, xyz_mm=q.xyz_mm, rpy_deg=A, but_xuong=q.but_xuong, q_deg=q.q_deg, meta=dict(q.meta)))
    assert i0["bat"] and i1["bat"] and np.allclose(a.q_deg, b.q_deg, atol=1e-6)
