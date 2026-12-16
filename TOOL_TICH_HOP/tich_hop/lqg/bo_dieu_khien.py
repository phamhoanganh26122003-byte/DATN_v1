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
  g=self.g
  self._step_lim=(g['RATE']*g['TS']).astype(np.float32)
  self._umax=g['UMAX'].astype(np.float32)
  self._dqstep=g['DQ_STEP'].astype(np.float32)
  self._A=g['A'].astype(np.float32)
  self._B=g['B'].astype(np.float32)
  self._C=g['C'].astype(np.float32)
  self._K=g['K'].astype(np.float32)
  self._L=g['L'].astype(np.float32)
  self._E=g['E'].astype(np.float32) if g.get('E') is not None else None
  self._has_tau=bool(g.get('HAS_TAU_INPUT') and self._E is not None)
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
  has_tau=bool(self._has_tau and tau_arr is not None)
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
    dz_lqg=f(float(g.get('DEADZONE_STEPS',0.0))*float(g['DQ_STEP'][j]))
    if dz_lqg>f(0) and not g['FF_ON'] and abs(self.yq_d[j])<dz_lqg and self.hold[j]==0 and abs(xn[4])<dz_lqg:v=f(0)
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

 def step_fast(self,yq,yw,dqref=None,*,apply=None,tau=None):
  """Vectorized float32 controller step for fast long-trajectory simulation."""
  self._step_fast_inplace(yq,yw,dqref,apply=apply,tau=tau)
  return {'u':self.u.copy(),'x_hat':self.x.copy(),'innovation_q':self.e_q.copy(),'xung_bu':self.hold.copy(),'mode':self.mode,'ap_dung':self.ap_dung if apply is None else int(bool(apply))}

 def _step_fast_inplace(self,yq,yw,dqref=None,*,apply=None,tau=None):
  yq=np.asarray(yq,dtype=np.float32);yw=np.asarray(yw,dtype=np.float32)
  g=self.g;lg=self.lqr_g;apply=self.ap_dung if apply is None else int(bool(apply))
  if self.mode==0:
   self.x.fill(0);self.u.fill(0);self.u_kf.fill(0);self.e_q.fill(0);self.hold.fill(0)
   self.yq_d[:]=yq;self.yw_d[:]=yw
   return
  if self.mode==2:
   v0=(self._C[:,0,:]*self.x).sum(axis=1,dtype=np.float32)
   v1=(self._C[:,1,:]*self.x).sum(axis=1,dtype=np.float32)
   e0=(self.yq_d-v0).astype(np.float32);e1=(self.yw_d-v1).astype(np.float32)
   self.e_q[:]=e0
   xp=(self.x+self._L[:,:,0]*e0[:,None]+self._L[:,:,1]*e1[:,None]).astype(np.float32)
   xn=(self._B*self.u_kf[:,None]+np.matmul(self._A,xp[:,:,None])[:,:,0]).astype(np.float32)
   if self._has_tau and tau is not None:
    xn=(xn+self._E*np.asarray(tau,dtype=np.float32)[:,None]).astype(np.float32)
   self.x[:]=xn
   if g['FF_ON']:
    dqr=np.zeros(6,np.float32) if dqref is None else np.asarray(dqref,dtype=np.float32)
    uff=(g['FF']*np.tanh(dqr/g['FF_EPS'])).astype(np.float32)
    xs=np.zeros((6,6),np.float32);xs[:,0]=uff;xs[:,1]=uff;xs[:,5]=uff
    v=(uff-(self._K*(xn-xs).astype(np.float32)).sum(axis=1,dtype=np.float32)).astype(np.float32)
   else:
    v=(-(self._K*xn).sum(axis=1,dtype=np.float32)).astype(np.float32)
    dz_steps=float(g.get('DEADZONE_STEPS',0.0))
    if dz_steps>0.0:
     dz_lqg=(np.float32(dz_steps)*self._dqstep).astype(np.float32)
     inactive=(np.abs(self.yq_d)<dz_lqg)&(self.hold==0)&(np.abs(xn[:,4])<dz_lqg)
     v=np.where(inactive,np.float32(0.0),v).astype(np.float32)
  else:
   self.x.fill(0);self.e_q.fill(0)
   if lg is not None:
    self.x[:,0]=self.yq_d;self.x[:,2]=self.yw_d;self.x[:,5]=self.u_kf
    dz=(lg['DEADZONE_STEPS']*self._dqstep).astype(np.float32)
    eq=self.yq_d
    inactive=(np.abs(eq)<dz)&(self.hold==0)
    eq_eff=np.where(eq>dz,eq-dz,np.where(eq<-dz,eq+dz,np.float32(0.0))).astype(np.float32)
    v=np.where(inactive,np.float32(0.0),-(lg['K'][:,0]*eq_eff+lg['K'][:,1]*self.yw_d+lg['K'][:,2]*self.u_kf)).astype(np.float32)
   else:
    self.x[:,0]=self.yq_d;self.x[:,1]=self.yq_d;self.x[:,2]=self.yw_d;self.x[:,3]=self.yw_d;self.x[:,5]=self.u_kf
    v=(-(self._K*self.x).sum(axis=1,dtype=np.float32)).astype(np.float32)
  du=np.clip((v-self.u).astype(np.float32),-self._step_lim,self._step_lim).astype(np.float32)
  un=np.clip((self.u+du).astype(np.float32),-self._umax,self._umax).astype(np.float32)
  self.u[:]=un;self.u_kf[:]=un if apply else np.float32(0.0)
  target=(un/self._dqstep).astype(np.float32)
  hyst=lg['HYST'] if (self.mode==1 and lg is not None) else g['HYST']
  ch=np.abs(target-self.hold.astype(np.float32))>hyst
  if ch.any():
   tc=target[ch].astype(np.float64)
   self.hold[ch]=np.where(tc>=0.0,np.floor(tc+0.5),np.ceil(tc-0.5)).astype(np.int32)
  self.yq_d[:]=yq;self.yw_d[:]=yw
