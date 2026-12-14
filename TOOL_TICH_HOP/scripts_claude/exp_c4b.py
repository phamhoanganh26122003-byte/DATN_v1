import numpy as np, sys
sys.path.insert(0,'.')
from tich_hop.lqg.gains import doc_he_so
from tich_hop.lqg import mo_phong as mp, bo_dieu_khien as bd
d=np.load('results/codex_chu_c_reference.npz');q,t,pd=d['q_ref'],d['t'],d['but_xuong']
g0=doc_he_so();g=dict(g0);g['DQ_STEP']=(g0['DQ_STEP']/256).astype(np.float32)
orig=bd.BoDieuKhien.step
def per_joint(r):
  for k,v in r.items():
    e=v['sai_lech'][v['but_xuong']];print(' ',k,'TCP',round(v['metrics']['TCP_RMS_mm'],4),'load err RMS urad',np.round(np.sqrt((e**2).mean(0))*1e6,1).tolist())
print('== chuan'); per_joint(mp.mo_phong_3_che_do(q,t,gains=g,but_xuong=pd))
def neg(self,*a,**k):
  o=orig(self,*a,**k); o['xung_bu']=-o['xung_bu']; return o
mp.BoDieuKhien.step=neg
print('== dao dau lenh bu'); per_joint(mp.mo_phong_3_che_do(q,t,gains=g,but_xuong=pd))
