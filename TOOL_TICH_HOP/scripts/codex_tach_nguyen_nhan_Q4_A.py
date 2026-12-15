from pathlib import Path
import os,sys,subprocess,json,csv,hashlib
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'results'/'a2_time_34_20261215';OUT.mkdir(parents=True,exist_ok=True)
if '--worker' not in sys.argv:
 env=os.environ.copy();env.update(PYTHONHOME='E:/Moved_from_C/Programs/Python/Python314',PYTHONPATH=str(ROOT/'results'/'host_build'/'deps'),PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',PYTHONUTF8='1',MPLBACKEND='Agg')
 with (OUT/'Q4_A.log').open('w',encoding='utf8') as f:
  p=subprocess.run(['E:/datn/.venv/Scripts/python.exe',str(Path(__file__).resolve()),'--worker'],env=env,cwd=ROOT.parent,stdout=f,stderr=subprocess.STDOUT)
  f.write('\nEXIT_CODE='+str(p.returncode)+'\n')
 sys.exit(p.returncode)
sys.path.insert(0,str(ROOT));sys.dont_write_bytecode=True
import numpy as np
from scipy.spatial.transform import Rotation
from tich_hop.ghep_chu import _load_giao_dien_ik
from tich_hop.dieu_khien import _load_giao_dien_modules,SCALES_STEP_PER_DEG
tr=_load_giao_dien_modules()['trajectory'];sc=np.array(SCALES_STEP_PER_DEG)
a=np.load(ROOT/'results/a2_diag_20261215/V42.5_qd.npz');b=np.load(ROOT/'results/a2_diag_20261215/V42.4_qd.npz')
t=a['t']-a['t'][0];q=a['q_deg'];P=a['xyz'];rpy=a['rpy'];T=t[-1];center=21
ik,unused=_load_giao_dien_ik();sl=slice(center-1,center+2);R=ik.rpy_sang_R_nhieu(np.radians(rpy[sl]));PP=P[sl];seed=np.radians(q[center-1]);dt=np.diff(t[sl])
local=[]
for tag,RR,XX in [('actual',R,PP),('orientation_fixed_at_center',np.repeat(R[1][None,:,:],3,axis=0),PP),('position_fixed_at_center',R,np.repeat(PP[1][None,:],3,axis=0)),('both_fixed',np.repeat(R[1][None,:,:],3,axis=0),np.repeat(PP[1][None,:],3,axis=0))]:
 Q,err,jump=ik.ik_lien_tuc(RR,XX,seed)
 rec=dict(case=tag,ik_errors=err,branch_jumps=jump,diagnostic_only_not_candidate=True)
 if not err:
  deg=np.degrees(Q);v=np.diff(deg[:,3])*sc[3]/dt
  veq=np.diff(deg[:,3])*sc[3]/np.mean(dt)
  rec.update(q4_deg=deg[:,3].tolist(),q5_deg=deg[:,4].tolist(),dt_source_s=dt.tolist(),q4_vel_step_per_source_s=v.tolist(),q4_slope_jump_step_per_source_s=float(v[1]-v[0]),q4_jump_equal_local_dt=float(veq[1]-veq[0]),q4_normalized_jump=float((v[1]-v[0])*T))
  if tag=='actual':rec['recovered_original_max_abs_deg']=float(np.abs(deg-q[sl]).max())
 local.append(rec)
# Registered diagnostic timing choices. Never modify or export XYZ/RPY/Q.
chords=np.linalg.norm(np.diff(P,axis=0),axis=1);dsq=np.diff(q*sc,axis=0)
weights={'original':np.diff(t),'uniform_knots':np.ones(len(t)-1),'XYZ_arc':chords,'joint_Linf_STEP':np.max(np.abs(dsq),axis=1),'joint_L2_STEP':np.linalg.norm(dsq,axis=1)}
s4=np.r_[0,np.cumsum(np.linalg.norm(np.diff(b['xyz'],axis=0),axis=1))];s5=np.r_[0,np.cumsum(chords)]
mapold=np.interp(s5/s5[-1],s4/s4[-1],(b['t']-b['t'][0])/(b['t'][-1]-b['t'][0]));weights['mapped_V424_time_by_arc']=np.diff(mapold)
rows=[]
for tag,w in weights.items():
 w=np.asarray(w).copy();w=np.maximum(w,max(1e-12,float(np.max(w))*1e-9));tt=np.r_[0,np.cumsum(w)];tt=tt/tt[-1]*T
 for accel in (50.,10.):
  rates,accels=tr.motor_limits_to_steps(50,accel);row=dict(profile=tag,A_rps2=accel,V_rps=50,dt_s=.02,n_source_knots=len(q),source_duration_s=T,d2_s=None,status='ERROR',error='',same_XYZ_RPY_Q=True)
  try:
   pts,segs=tr.fit_timing(np.c_[tt,q],sc,interval_us=20000,max_rate=rates,max_accel=accels)
   pf=tr.preflight_check_batch(pts,sc,max_rate=rates,max_accel=accels)
   row.update(d2_s=float(pts[-1][0]),n_segments=len(segs),status='OK' if pf['is_valid'] else 'PREFLIGHT_FAILED')
  except Exception as e:row['error']=repr(e)
  rows.append(row);print(row,flush=True)
 with (OUT/'A_retiming_sensitivity.csv').open('w',encoding='utf-8-sig',newline='') as f:
  fields=list(dict.fromkeys(k for r in rows for k in r));wr=csv.DictWriter(f,fieldnames=fields);wr.writeheader();wr.writerows(rows)
rotation_steps=[float(np.linalg.norm(Rotation.from_matrix(R[k].T@R[k+1]).as_rotvec())*180/np.pi) for k in (0,1)]
res=dict(center_node_zero=center,source_t_s=t[sl].tolist(),XYZ=PP.tolist(),RPY_deg=rpy[sl].tolist(),q_original_deg=q[sl].tolist(),orientation_step_geodesic_deg=rotation_steps,local_experiments=local,timing_experiments=rows,source_npz_sha256=hashlib.sha256((ROOT/'results/a2_diag_20261215/V42.5_qd.npz').read_bytes()).hexdigest())
(OUT/'A_Q4_local_decomposition.json').write_text(json.dumps(res,ensure_ascii=False,indent=2,default=lambda x:x.item() if isinstance(x,np.generic) else str(x)),encoding='utf8')
print(json.dumps(local,ensure_ascii=False,indent=2),flush=True)
