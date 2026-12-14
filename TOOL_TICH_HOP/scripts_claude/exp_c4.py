import numpy as np, json, time, sys
sys.path.insert(0,'.')
from tich_hop.lqg.gains import doc_he_so
from tich_hop.lqg.mo_phong import mo_phong_3_che_do
from tich_hop.lqg import mo_hinh
d=np.load('results/codex_chu_c_reference.npz');q,t,pd=d['q_ref'],d['t'],d['but_xuong']
g0=doc_he_so()
# step quantum in TCP mm at mid pose
qm=q[len(q)//2];_,_,_,_,J=mo_hinh.geo(qm)
print('buoc xung khop (mrad):',np.round(g0['DQ_STEP']*1e3,3).tolist())
print('1 xung -> TCP (mm):',np.round(np.linalg.norm(J,axis=0)*g0['DQ_STEP']*1e3,3).tolist())
res={}
for m in [1,16,256]:
  g=dict(g0);g['DQ_STEP']=(g0['DQ_STEP']/m).astype(np.float32)
  t0=time.time();r=mo_phong_3_che_do(q,t,gains=g,but_xuong=pd)
  res[m]={k:(round(v['metrics']['TCP_RMS_mm'],4),round(v['metrics']['TCP_max_mm'],4),round(sum(v['metrics']['extra_STEP_per_s'])/m,1)) for k,v in r.items()}
  print('vi buoc x',m,res[m],round(time.time()-t0,1),'s',flush=True)
