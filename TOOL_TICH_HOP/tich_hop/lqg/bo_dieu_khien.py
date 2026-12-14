"""Float32 scalar operations mirror ctrl_runtime.h; no COM imports."""
import math
import numpy as np
from .gains import DEFAULT_LQR_HEADER, doc_he_so, doc_he_so_lqr
CHE_DO={0:'KHONG',1:'LQR',2:'LQG'}
f=np.float32
class BoDieuKhien:
 def __init__(self,mode=0,ap_dung=0,gains=None,lqr_gains=None):
  self.g=gains or doc_he_so()
  if lqr_gains is False:self.lqr_g=None
  elif lqr_gains is not None:self.lqr_g=lqr_gains
  elif DEFAULT_LQR_HEADER.exists():self.lqr_g=doc_he_so_lqr()
  else:self.lqr_g=None
  self.reset();self.set_mode(mode,ap_dung)
 def reset(self):
  self.x=np.zeros((6,6),np.float32);self.u=np.zeros(6,np.float32);self.u_kf=self.u.copy();self.yq_d=self.u.copy();self.yw_d=self.u.copy();self.e_q=self.u.copy();self.hold=np.zeros(6,np.int32)
 def set_mode(self,mode,ap_dung=0,*,dang_chay=False):
  if dang_chay:raise ValueError('BUSY: cannot change control mode during trajectory')
  if mode not in CHE_DO or ap_dung not in (0,1):raise ValueError('Invalid control mode/apply')
  self.mode=int(mode);self.ap_dung=int(bool(ap_dung and mode));self.reset()
 def step(self,yq,yw,dqref=None,*,apply=None,tau=None):
  yq=np.asarray(yq,dtype=np.float32);yw=np.asarray(yw,dtype=np.float32);dqref=np.zeros(6,np.float32) if dqref is None else np.asarray(dqref,dtype=np.float32)
  if any(a.shape!=(6,) or not np.isfinite(a).all() for a in [yq,yw,dqref]):raise ValueError('Expected 6 finite encoder/reference values')
  if tau is not None:
   tau_arr=np.asarray(tau,dtype=np.float32)
   if tau_arr.shape!=(6,) or not np.isfinite(tau_arr).all():raise ValueError('Expected 6 finite tau values')
  else:
   tau_arr=None
  g=self.g;lg=self.lqr_g;apply=self.ap_dung if apply is None else int(bool(apply))
  has_tau=bool(g.get('HAS_TAU_INPUT') and g.get('E') is not None and tau_arr is not None)
  for j in range(6):
   xn=np.zeros(6,np.float32);v=f(0)
   if self.mode==2:
    v0=f(0);v1=f(0)
    for c in range(6):v0=f(v0+f(g['C'][j,0,c]*self.x[j,c]));v1=f(v1+f(g['C'][j,1,c]*self.x[j,c]))
    e0=f(self.yq_d[j]-v0);e1=f(self.yw_d[j]-v1);self.e_q[j]=e0;xp=np.zeros(6,np.float32)
    for a in range(6):xp[a]=f(f(self.x[j,a]+f(g['L'][j,a,0]*e0))+f(g['L'][j,a,1]*e1))
    for a in range(6):
     z=f(g['B'][j,a]*self.u_kf[j])
     for c in range(6):z=f(z+f(g['A'][j,a,c]*xp[c]))
     if has_tau:z=f(z+f(g['E'][j,a]*tau_arr[j]))
     xn[a]=z
    uff=f(g['FF'][j]*f(math.tanh(float(f(dqref[j]/g['FF_EPS']))))) if g['FF_ON'] else f(0)
    xs=np.array([uff,uff,0,0,0,uff],np.float32);v=uff
    for c in range(6):v=f(v-f(g['K'][j,c]*f(xn[c]-xs[c])))
   elif self.mode==1:
    if lg is not None:
     xn[0]=self.yq_d[j];xn[2]=self.yw_d[j];xn[5]=self.u_kf[j];self.e_q[j]=0
     dz=f(lg['DEADZONE_STEPS']*g['DQ_STEP'][j]);eq=self.yq_d[j]
     if abs(eq)<dz and self.hold[j]==0:v=f(0)
     else:
      eq_eff=f(0)
      if eq>dz:eq_eff=f(eq-dz)
      elif eq<f(-dz):eq_eff=f(eq+dz)
      v=f(-f(f(f(lg['K'][j,0]*eq_eff)+f(lg['K'][j,1]*self.yw_d[j]))+f(lg['K'][j,2]*self.u_kf[j])))
    else:
     xn[:]=[self.yq_d[j],self.yq_d[j],self.yw_d[j],self.yw_d[j],0,self.u_kf[j]];self.e_q[j]=0
     for c in range(6):v=f(v-f(g['K'][j,c]*xn[c]))
   self.x[j]=xn
   up=self.u[j];st=f(g['RATE'][j]*g['TS']);du=f(np.clip(f(v-up),-st,st));un=f(np.clip(f(up+du),-g['UMAX'][j],g['UMAX'][j]))
   if self.mode==0:un=f(0)
   self.u[j]=un;self.u_kf[j]=un if self.mode and apply else f(0)
   target=f(un/g['DQ_STEP'][j])
   hyst=lg['HYST'] if (self.mode==1 and lg is not None) else g['HYST']
   if abs(f(target-f(self.hold[j])))>hyst:self.hold[j]=int(np.floor(float(target)+.5) if target>=0 else np.ceil(float(target)-.5))
   if self.mode==0:self.hold[j]=0
   self.yq_d[j]=yq[j];self.yw_d[j]=yw[j]
  return {'u':self.u.copy(),'x_hat':self.x.copy(),'innovation_q':self.e_q.copy(),'xung_bu':self.hold.copy(),'mode':self.mode,'ap_dung':apply}
