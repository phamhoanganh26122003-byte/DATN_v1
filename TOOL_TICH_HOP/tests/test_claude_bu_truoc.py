import numpy as np
from tich_hop.lqg.bu_truoc import bu_truoc_bien_dang
from tich_hop.lqg.mo_hinh import kk

def test_dung_yen_khong_bu():
    t=np.linspace(0,1,101);q=np.tile([0.1,0.5,-0.3,0.,0.2,0.],(101,1))
    qc,du=bu_truoc_bien_dang(q,t);assert np.allclose(du,0,atol=1e-12) and np.allclose(qc,q)

def test_bu_ty_le_tai():
    t=np.linspace(0,2,401);q=np.zeros((401,6));q[:,1]=0.4+0.2*np.sin(2*np.pi*0.5*t)
    _,du1=bu_truoc_bien_dang(q,t);_,du2=bu_truoc_bien_dang(q,t,he_so=0.5)
    assert np.allclose(du2,0.5*du1) and np.abs(du1[:,1]).max()>0 and np.isfinite(du1).all()
