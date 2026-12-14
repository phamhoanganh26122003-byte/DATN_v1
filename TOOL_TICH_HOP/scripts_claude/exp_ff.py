import numpy as np, sys
sys.path.insert(0,'.')
from tich_hop.lqg.gains import doc_he_so
from tich_hop.lqg import mo_hinh
from tich_hop.lqg.mo_hinh import discrete,tcp,bl,kk
d=np.load('results/codex_chu_c_reference.npz');q,t,pd=d['q_ref'],d['t'],d['but_xuong']
g=doc_he_so();ts=.001
grid=t[0]+np.arange(int(np.floor((t[-1]-t[0])/ts+1e-7))+1)*ts
qr=np.column_stack([np.interp(grid,t,q[:,j]) for j in range(6)]);vr=np.gradient(qr,ts,axis=0);ar=np.gradient(vr,ts,axis=0)
A,Bn,Bo,E,M,G=discrete(qr[len(qr)//2],.00048,1.,ts);rel=qr-qr[0]
forcing=-(ar@M.T+vr*np.asarray(bl)+rel@G.T)
pdg=np.interp(grid,t,pd.astype(float))>.5;pref=np.array([tcp(v) for v in qr])
def run(u_seq,name):
  x=np.zeros(24);up=np.zeros(6);load=np.zeros_like(qr)
  for k in range(len(grid)):
    u=u_seq[k];load[k]=qr[k]+x[6:12];x=A@x+Bn@u+Bo@up+E@forcing[k];up=u
  err=np.linalg.norm(1000*(np.array([tcp(v) for v in load])-pref),axis=1)[pdg]
  e=(load-qr)[pdg];print(name,'TCP RMS',round(float(np.sqrt((err**2).mean())),4),'max',round(float(err.max()),4),'load err urad',np.round(np.sqrt((e**2).mean(0))*1e6,1).tolist(),flush=True)
run(np.zeros_like(qr),'KHONG')
# FF: static deflection compensation u = K^-1 * (-forcing) ; shift by lead
uff=-(forcing)/np.asarray(kk)
for lead in [0,2]:
  us=np.roll(uff,-lead,axis=0); run(us,f'FF lien tuc lead{lead}ms')
  st=g['DQ_STEP'].astype(float); hold=np.zeros(6); uq=np.zeros_like(us)
  for k in range(len(us)):
    tgt=us[k]/st; ch=np.abs(tgt-hold)>0.75; hold[ch]=np.round(tgt[ch]); uq[k]=hold*st
  run(uq,f'FF luong tu xung that lead{lead}ms')
