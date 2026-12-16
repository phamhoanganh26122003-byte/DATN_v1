"""Reproducible 72-case frozen-gain linear audit. Not hardware/Simscape."""
import json
from pathlib import Path
import numpy as np
from scipy.linalg import expm
from .gains import doc_he_so
from .mo_hinh import V461_WORKSPACE_POSES_DEG, continuous, continuous_v461, p

def _closed_loop_matrices(q, mass, k_scale, ts=0.001, model='m2026'):
 cont_fn = continuous_v461 if str(model).lower() == 'v461' else continuous
 a,b,_,_,_=cont_fn(q,mass,k_scale=k_scale)
 z=expm(np.block([[a,b],[np.zeros((6,30))]])*ts)
 ap=np.zeros((30,30));ap[:24]=z[:24];bp=np.vstack([np.zeros((24,6)),np.eye(6)]);cp=np.zeros((12,30))
 for j in range(6):cp[2*j,j]=1;cp[2*j+1,12+j]=1
 return ap,bp,cp

def kiem_tra_72(output=None, gains=None, k_scale=1.0, model='m2026', poses_deg=None):
 g=gains if gains is not None else doc_he_so()
 model_eff = str(model or ('v461' if g.get('MODEL_V461') else 'm2026')).lower()
 poses = np.deg2rad(poses_deg if poses_deg is not None else (V461_WORKSPACE_POSES_DEG if model_eff == 'v461' else p['workspace_poses_deg']))
 ac=np.zeros((36,36));bc=np.zeros((36,6));cc=np.zeros((12,36));kc=np.zeros((6,36));lc=np.zeros((36,12))
 for j in range(6):
  i=slice(6*j,6*j+6);o=slice(2*j,2*j+2);ac[i,i]=g['A'][j];bc[i,j]=g['B'][j];cc[o,i]=g['C'][j];kc[j,i]=g['K'][j];lc[i,o]=g['L'][j]
 rows=[]
 for pose,q in enumerate(poses):
  for mass in [.8,1.,1.2]:
   ap,bp,cp=_closed_loop_matrices(q,mass,k_scale,model=model_eff)
   for delay in range(4):
    nh=max(delay,1)*12;n=72+nh;ym=np.zeros((12,n))
    if delay==0:ym[:,:30]=cp
    else:ym[:,72+(delay-1)*12:72+delay*12]=np.eye(12)
    H=np.zeros((36,n));H[:,30:66]=ac@(np.eye(36)-lc@cc);H[:,66:72]=bc;H+=ac@lc@ym;u=-kc@H
    F=np.zeros((n,n));F[:30,:30]=ap;F[:30]+=bp@u;F[30:66]=H;F[66:72]=u;F[72:84,:30]=cp
    if nh>12:F[84:,72:-12]=np.eye(nh-12)
    rho=float(max(abs(np.linalg.eigvals(F))));rows.append({'pose':pose+1,'mass_scale':mass,'k_scale':float(k_scale),'sensor_delay_ms':delay,'rho':rho,'stable':rho<1})
 result={'gains_sha256':g['sha256'],'model':model_eff,'k_scale':float(k_scale),'stable_count':sum(v['stable'] for v in rows),'cases':rows,'max_rho':max(v['rho'] for v in rows),'note':'Frozen float32 gains; eigenanalysis float64. Linear total sensor delay 0..3ms and actuator1ms match MATLAB audit. Simulator separately uses actuator0.48ms. Saturation/quantization/nonlinear losses not in eigenanalysis.'}
 if output:Path(output).write_text(json.dumps(result,indent=2),encoding='utf-8')
 return result

def kiem_tra_72_lqr(lqr_gains, k_scale=1.0, output=None, model='m2026', poses_deg=None):
 """72-case linear stability audit (worst-case zero-deadzone linear region) for motor-side LQR."""
 K_m=np.asarray(lqr_gains['K'],dtype=np.float64)
 model_eff = str(model).lower()
 poses = np.deg2rad(poses_deg if poses_deg is not None else (V461_WORKSPACE_POSES_DEG if model_eff == 'v461' else p['workspace_poses_deg']))
 rows=[]
 for pose,q in enumerate(poses):
  for mass in [.8,1.,1.2]:
   ap,bp,cp=_closed_loop_matrices(q,mass,k_scale,model=model_eff)
   for delay in range(4):
    nh=max(delay,1)*12;n=36+nh;ym=np.zeros((12,n))
    if delay==0:ym[:,:30]=cp
    else:ym[:,36+(delay-1)*12:36+delay*12]=np.eye(12)
    u_mat=np.zeros((6,n))
    for j in range(6):u_mat[j]=-K_m[j,0]*ym[2*j]-K_m[j,1]*ym[2*j+1]
    u_mat[:,30:36]-=np.diag(K_m[:,2])
    F=np.zeros((n,n));F[:30,:30]=ap;F[:30]+=bp@u_mat;F[30:36]=u_mat;F[36:48,:30]=cp
    if nh>12:F[48:,36:-12]=np.eye(nh-12)
    rho=float(max(abs(np.linalg.eigvals(F))));rows.append({'pose':pose+1,'mass_scale':mass,'k_scale':float(k_scale),'sensor_delay_ms':delay,'rho':rho,'stable':rho<1})
 result={'lqr_sha256':lqr_gains.get('sha256',''),'k_scale':float(k_scale),'stable_count':sum(v['stable'] for v in rows),'cases':rows,'max_rho':max(v['rho'] for v in rows),'note':'Motor-side LQR [e_qm, e_wm, u_prev] linear region (without deadzone, worst-case gain); eigenanalysis float64 with float32 gains.'}
 if output:Path(output).write_text(json.dumps(result,indent=2),encoding='utf-8')
 return result
if __name__=='__main__':
 import sys
 r=kiem_tra_72(sys.argv[1] if len(sys.argv)>1 else None);print(json.dumps({k:v for k,v in r.items() if k!='cases'},indent=2))
