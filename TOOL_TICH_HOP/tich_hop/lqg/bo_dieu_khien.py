"""Float32 scalar operations mirror ctrl_runtime.h; no COM imports."""
import numpy as np
import math
from .gains import doc_he_so
CHE_DO={0:'KHONG',1:'LQR',2:'LQG'}
f=np.float32
class BoDieuKhien:
 def __init__(self,mode=0,ap_dung=0,gains=None):
  self.g=gains or doc_he_so();self.reset();self.set_mode(mode,ap_dung)
 def reset(self):
  self.x=np.zeros((6,6),np.float32);self.u=np.zeros(6,np.float32);self.u_kf=self.u.copy();self.yq_d=self.u.copy();self.yw_d=self.u.copy();self.e_q=self.u.copy();self.hold=np.zeros(6,np.int32)
 def set_mode(self,mode,ap_dung=0,*,dang_chay=False):
  if dang_chay:raise ValueError('BUSY: cannot change control mode during trajectory')
  if mode not in CHE_DO or ap_dung not in (0,1):raise ValueError('Invalid control mode/apply')
  self.mode=int(mode);self.ap_dung=int(bool(ap_dung and mode));self.reset()
 def step(self,yq,yw,dqref=None,*,apply=None):
  yq=np.asarray(yq,dtype=np.float32);yw=np.asarray(yw,dtype=np.float32);dqref=np.zeros(6,np.float32) if dqref is None else np.asarray(dqref,dtype=np.float32)
  if any(a.shape!=(6,) or not np.isfinite(a).all() for a in [yq,yw,dqref]):raise ValueError('Expected 6 finite encoder/reference values')
  g=self.g;apply=self.ap_dung if apply is None else int(bool(apply))
  for j in range(6):
   xn=np.zeros(6,np.float32)
   if self.mode==2:
    v0=f(0);v1=f(0)
    for c in range(6):v0=f(v0+f(g['C'][j,0,c]*self.x[j,c]));v1=f(v1+f(g['C'][j,1,c]*self.x[j,c]))
    e0=f(self.yq_d[j]-v0);e1=f(self.yw_d[j]-v1);self.e_q[j]=e0;xp=np.zeros(6,np.float32)
    for a in range(6):xp[a]=f(f(self.x[j,a]+f(g['L'][j,a,0]*e0))+f(g['L'][j,a,1]*e1))
    for a in range(6):
     z=f(g['B'][j,a]*self.u_kf[j])
     for c in range(6):z=f(z+f(g['A'][j,a,c]*xp[c]))
     xn[a]=z
   elif self.mode==1:
    xn[:]=[self.yq_d[j],self.yq_d[j],self.yw_d[j],self.yw_d[j],0,self.u_kf[j]];self.e_q[j]=0
   self.x[j]=xn
   uff=f(g['FF'][j]*f(math.tanh(float(f(dqref[j]/g['FF_EPS']))))) if g['FF_ON'] else f(0);xs=np.array([uff,uff,0,0,0,uff],np.float32);v=uff
   for c in range(6):v=f(v-f(g['K'][j,c]*f(xn[c]-xs[c])))
   up=self.u[j];st=f(g['RATE'][j]*g['TS']);du=f(np.clip(f(v-up),-st,st));un=f(np.clip(f(up+du),-g['UMAX'][j],g['UMAX'][j]))
   if self.mode==0:un=f(0)
   self.u[j]=un;self.u_kf[j]=un if self.mode and apply else f(0)
   target=f(un/g['DQ_STEP'][j])
   if abs(f(target-f(self.hold[j])))>g['HYST']:self.hold[j]=int(np.floor(float(target)+.5) if target>=0 else np.ceil(float(target)-.5))
   if self.mode==0:self.hold[j]=0
   self.yq_d[j]=yq[j];self.yw_d[j]=yw[j]
  return {'u':self.u.copy(),'x_hat':self.x.copy(),'innovation_q':self.e_q.copy(),'xung_bu':self.hold.copy(),'mode':self.mode,'ap_dung':apply}
