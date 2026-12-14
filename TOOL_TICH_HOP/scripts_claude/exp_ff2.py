import numpy as np, sys
sys.path.insert(0,'.')
from tich_hop.lqg.bu_truoc import bu_truoc_bien_dang
from tich_hop.lqg.mo_hinh import discrete,tcp,bl
from tich_hop.lqg.gains import doc_he_so
d=np.load('results/codex_chu_c_reference.npz');q,t,pd=d['q_ref'],d['t'],d['but_xuong']
g=doc_he_so();ts=.001
grid=t[0]+np.arange(int(np.floor((t[-1]-t[0])/ts+1e-7))+1)*ts
qr=np.column_stack([np.interp(grid,t,q[:,j]) for j in range(6)]);vr=np.gradient(qr,ts,axis=0);ar=np.gradient(vr,ts,axis=0)
A,Bn,Bo,E,M,G=discrete(qr[len(qr)//2],.00048,1.,ts);rel=qr-qr[0];forcing=-(ar@M.T+vr*np.asarray(bl)+rel@G.T)
pdg=np.interp(grid,t,pd.astype(float))>.5;pref=np.array([tcp(v) for v in qr])
_,du=bu_truoc_bien_dang(qr,grid)
lin=-forcing/np.asarray(__import__('tich_hop.lqg.mo_hinh',fromlist=['kk']).kk)
print('khac biet du (phi tuyen theo tu the) so voi tuyen tinh: max urad',np.round(np.abs(du-lin).max(0)*1e6,2).tolist())
st=g['DQ_STEP'].astype(float);hold=np.zeros(6);uq=np.zeros_like(du)
for k in range(len(du)):
  tgt=du[k]/st;ch=np.abs(tgt-hold)>.75;hold[ch]=np.round(tgt[ch]);uq[k]=hold*st
x=np.zeros(24);up=np.zeros(6);load=np.zeros_like(qr)
for k in range(len(grid)):
  u=uq[k];load[k]=qr[k]+x[6:12];x=A@x+Bn@u+Bo@up+E@forcing[k];up=u
err=np.linalg.norm(1000*(np.array([tcp(v) for v in load])-pref),axis=1)[pdg]
print('bu_truoc (M,g theo tu the) + luong tu xung that: TCP RMS',round(float(np.sqrt((err**2).mean())),4),'max',round(float(err.max()),4))
