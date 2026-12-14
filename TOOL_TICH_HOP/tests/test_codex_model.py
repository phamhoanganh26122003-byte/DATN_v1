import numpy as np
from tich_hop.lqg.mo_phong import mo_phong_3_che_do
from tich_hop.lqg.gains import doc_he_so
from tich_hop.lqg.mo_hinh import p

def test_offline_three_modes():
 t=np.arange(51)*.001;q=np.tile(np.asarray(p['q_dh_cad0_rad']), (len(t),1)).astype(float);q[:,0]+=.0001*np.sin(20*t)
 result=mo_phong_3_che_do(q,t,seed=9);assert set(result)=={'KHONG','LQR','LQG'}
 for name,r in result.items():
  assert r['u'].shape==q.shape and np.isfinite(r['u']).all();assert np.isfinite(r['tcp_error_mm']).all()
  assert np.all(abs(r['u'])<=doc_he_so()['UMAX']+1e-8)
 assert not result['KHONG']['u'].any() and not result['KHONG']['xung_bu'].any()
