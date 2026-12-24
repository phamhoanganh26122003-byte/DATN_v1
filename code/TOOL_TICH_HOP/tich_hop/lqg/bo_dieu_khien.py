"""Float32 scalar operations mirror ctrl_runtime.h; no COM imports."""
import math
import numpy as np
from .gains import DEFAULT_LQR_V461_HEADER, doc_he_so, doc_he_so_lqr
CHE_DO={0:'KHONG',1:'LQR',2:'LQG'}
f=np.float32
class BoDieuKhien:
 def __init__(self,mode=0,ap_dung=0,gains=None,lqr_gains=None):
  self.g=gains or doc_he_so()
  if lqr_gains is False:self.lqr_g=None
  elif lqr_gains is not None:self.lqr_g=lqr_gains
  elif DEFAULT_LQR_V461_HEADER.exists():self.lqr_g=doc_he_so_lqr()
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
  self._ff_on=bool(g.get('FF_ON'))
  self._ff=g['FF'].astype(np.float32) if self._ff_on else None
  self._ff_eps=np.float32(g.get('FF_EPS',1.0))
  self._dz_steps_lqg=float(g.get('DEADZONE_STEPS',0.0))
  self._dz_lqg=(np.float32(self._dz_steps_lqg)*self._dqstep).astype(np.float32) if self._dz_steps_lqg>0.0 else None
  if self.lqr_g is not None:
   self._lqr_K=self.lqr_g['K'].astype(np.float32)
   self._lqr_dz=(np.float32(self.lqr_g['DEADZONE_STEPS'])*self._dqstep).astype(np.float32)
   self._lqr_hyst=float(self.lqr_g['HYST'])
  else:
   self._lqr_K=None;self._lqr_dz=None;self._lqr_hyst=float(g['HYST'])
  self._lqg_hyst=float(g['HYST'])
  self._zero_f32=np.float32(0.0)
  self.reset();self.set_mode(mode,ap_dung)
 def reset(self):
  self.x=np.zeros((6,6),np.float32);self.u=np.zeros(6,np.float32);self.u_kf=self.u.copy();self.yq_d=self.u.copy();self.yw_d=self.u.copy();self.e_q=self.u.copy();self.hold=np.zeros(6,np.int32)
 def set_mode(self,mode,ap_dung=0,*,dang_chay=False):
  if dang_chay:raise ValueError('BUSY: cannot change control mode during trajectory')
  if mode not in CHE_DO or ap_dung not in (0,1):raise ValueError('Invalid control mode/apply')
  self.mode=int(mode);self.ap_dung=int(bool(ap_dung and mode));self.reset()
 def step(self,yq,yw,dqref=None,*,apply=None,tau=None):
  yq_a=np.asarray(yq,dtype=np.float32);yw_a=np.asarray(yw,dtype=np.float32)
  if yq_a.shape!=(6,) or yw_a.shape!=(6,) or not (np.isfinite(yq_a).all() and np.isfinite(yw_a).all()):
   raise ValueError('Expected 6 finite encoder/reference values')
  if dqref is not None:
   dqr_a=np.asarray(dqref,dtype=np.float32)
   if dqr_a.shape!=(6,) or not np.isfinite(dqr_a).all():raise ValueError('Expected 6 finite encoder/reference values')
  else:
   dqr_a=None
  if tau is not None:
   tau_a=np.asarray(tau,dtype=np.float32)
   if tau_a.shape!=(6,) or not np.isfinite(tau_a).all():raise ValueError('Expected 6 finite tau values')
  else:
   tau_a=None
  self._step_fast_inplace(yq_a,yw_a,dqr_a,apply=apply,tau=tau_a)
  ap_val=self.ap_dung if apply is None else int(bool(apply))
  return {'u':self.u.copy(),'x_hat':self.x.copy(),'innovation_q':self.e_q.copy(),'xung_bu':self.hold.copy(),'mode':self.mode,'ap_dung':ap_val}

 def step_fast(self,yq,yw,dqref=None,*,apply=None,tau=None):
  """Vectorized float32 controller step for fast long-trajectory simulation."""
  self._step_fast_inplace(yq,yw,dqref,apply=apply,tau=tau)
  return {'u':self.u.copy(),'x_hat':self.x.copy(),'innovation_q':self.e_q.copy(),'xung_bu':self.hold.copy(),'mode':self.mode,'ap_dung':self.ap_dung if apply is None else int(bool(apply))}

 def _step_fast_inplace(self,yq,yw,dqref=None,*,apply=None,tau=None):
  yq=np.asarray(yq,dtype=np.float32);yw=np.asarray(yw,dtype=np.float32)
  apply=self.ap_dung if apply is None else int(bool(apply))
  if self.mode==0:
   self.x.fill(0);self.u.fill(0);self.u_kf.fill(0);self.e_q.fill(0);self.hold.fill(0)
   self.yq_d[:]=yq;self.yw_d[:]=yw
   return
  if self.mode==2:
   C,L,A,B,K=self._C,self._L,self._A,self._B,self._K
   x=self.x
   v0=C[:,0,0]*x[:,0]+C[:,0,1]*x[:,1]+C[:,0,2]*x[:,2]+C[:,0,3]*x[:,3]+C[:,0,4]*x[:,4]+C[:,0,5]*x[:,5]
   v1=C[:,1,0]*x[:,0]+C[:,1,1]*x[:,1]+C[:,1,2]*x[:,2]+C[:,1,3]*x[:,3]+C[:,1,4]*x[:,4]+C[:,1,5]*x[:,5]
   e0=self.yq_d-v0;e1=self.yw_d-v1
   self.e_q[:]=e0
   xp=x+L[:,:,0]*e0[:,None]+L[:,:,1]*e1[:,None]
   xn=B*self.u_kf[:,None]
   for c in range(6):
    xn=xn+A[:,:,c]*xp[:,c:c+1]
   if self._has_tau and tau is not None:
    xn=xn+self._E*np.asarray(tau,dtype=np.float32)[:,None]
   self.x[:]=xn
   if self._ff_on:
    dqr=np.zeros(6,np.float32) if dqref is None else np.asarray(dqref,dtype=np.float32)
    uff=(self._ff*np.tanh((dqr/self._ff_eps).astype(np.float64)).astype(np.float32))
    xs=np.zeros((6,6),np.float32);xs[:,0]=uff;xs[:,1]=uff;xs[:,5]=uff
    dx=xn-xs
    v=uff
    for c in range(6):
     v=v-K[:,c]*dx[:,c]
   else:
    v=-(K[:,0]*xn[:,0]+K[:,1]*xn[:,1]+K[:,2]*xn[:,2]+K[:,3]*xn[:,3]+K[:,4]*xn[:,4]+K[:,5]*xn[:,5])
    if self._dz_lqg is not None:
     dz_lqg=self._dz_lqg
     inactive=(np.abs(self.yq_d)<dz_lqg)&(self.hold==0)&(np.abs(xn[:,4])<dz_lqg)
     v=np.where(inactive,self._zero_f32,v)
   hyst=self._lqg_hyst
  else:
   self.x.fill(0);self.e_q.fill(0)
   if self._lqr_K is not None:
    lk=self._lqr_K;dz=self._lqr_dz
    self.x[:,0]=self.yq_d;self.x[:,2]=self.yw_d;self.x[:,5]=self.u_kf
    eq=self.yq_d
    inactive=(np.abs(eq)<dz)&(self.hold==0)
    eq_eff=np.where(eq>dz,eq-dz,np.where(eq<-dz,eq+dz,np.float32(0.0))).astype(np.float32)
    v=np.where(inactive,np.float32(0.0),-(lk[:,0]*eq_eff+lk[:,1]*self.yw_d+lk[:,2]*self.u_kf)).astype(np.float32)
    hyst=self._lqr_hyst
   else:
    self.x[:,0]=self.yq_d;self.x[:,1]=self.yq_d;self.x[:,2]=self.yw_d;self.x[:,3]=self.yw_d;self.x[:,5]=self.u_kf
    v=(-(self._K*self.x).sum(axis=1,dtype=np.float32)).astype(np.float32)
    hyst=self._lqg_hyst
  du=np.clip((v-self.u).astype(np.float32),-self._step_lim,self._step_lim).astype(np.float32)
  un=np.clip((self.u+du).astype(np.float32),-self._umax,self._umax).astype(np.float32)
  self.u[:]=un;self.u_kf[:]=un if apply else np.float32(0.0)
  target=(un/self._dqstep).astype(np.float32)
  ch=np.abs(target-self.hold.astype(np.float32))>hyst
  if ch.any():
   tc=target[ch].astype(np.float64)
   self.hold[ch]=np.where(tc>=0.0,np.floor(tc+0.5),np.ceil(tc-0.5)).astype(np.int32)
  self.yq_d[:]=yq;self.yw_d[:]=yw
