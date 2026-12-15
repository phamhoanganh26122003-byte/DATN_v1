from pathlib import Path
import os,sys,subprocess,json,csv,hashlib
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'results'/'a2_diag_20261215'
if '--worker' not in sys.argv:
 env=os.environ.copy();env.update(PYTHONHOME='E:/Moved_from_C/Programs/Python/Python314',PYTHONPATH=str(ROOT/'results'/'host_build'/'deps'),PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',PYTHONUTF8='1')
 sys.exit(subprocess.run(['E:/datn/.venv/Scripts/python.exe',str(Path(__file__).resolve()),'--worker'],env=env,cwd=ROOT.parent).returncode)
sys.path.insert(0,str(ROOT));sys.dont_write_bytecode=True
import numpy as np
from tich_hop.lqg import mo_hinh as mh
from tich_hop.dieu_khien import SCALES_STEP_PER_DEG
from tich_hop.quy_dao import QuyDao
from tich_hop.lqg.danh_gia_c4 import _lap_lich_giao_dien
sc=np.asarray(SCALES_STEP_PER_DEG)
def conv(o):
 if isinstance(o,np.ndarray):return o.tolist()
 if isinstance(o,np.generic):return o.item()
 if isinstance(o,Path):return str(o)
 raise TypeError(type(o).__name__)
def dump(path,o):path.write_text(json.dumps(o,indent=2,ensure_ascii=False,default=conv),encoding='utf8')
def writecsv(path,rows):
 with path.open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
critical=[]
for ver in ('V42.4','V42.5'):
 d=np.load(OUT/(ver+'_qd.npz'));t=d['t'];q=d['q_deg'];xyz=d['xyz'];rpy=d['rpy'];pd=d['pd'];T=t[-1]-t[0]
 cols=np.c_[t,xyz,rpy,q,pd]
 headers=['t_s','x_mm','y_mm','z_mm','rx_deg','ry_deg','rz_deg']+[f'q{j+1}_deg' for j in range(6)]+['pen_down']
 rows=[dict(node_index_zero=k,**dict(zip(headers,row))) for k,row in enumerate(cols)]
 writecsv(OUT/(ver+'_nodes.csv'),rows)
 vel=np.diff(q*sc,axis=0)/np.diff(t)[:,None]
 jumps=np.diff(vel,axis=0)
 k,j=np.unravel_index(np.argmax(np.abs(jumps)),jumps.shape);node=k+1
 detail=dict(version=ver,source_max_slope_jump_node_zero=int(node),joint=int(j+1),source_t_s=float(t[node]),pd=bool(pd[node]),xyz=xyz[node],rpy=rpy[node],left_vel_step_per_source_s=float(vel[k,j]),right_vel_step_per_source_s=float(vel[k+1,j]),velocity_jump_step_per_source_s=float(jumps[k,j]),normalized_u_jump_step=float(jumps[k,j]*T),normalized_kink_estimate_T_for450_step_per_s=float(abs(jumps[k,j])*T/450),max_xyz_chord_mm=float(np.linalg.norm(np.diff(xyz,axis=0),axis=1).max()),max_raw_dt_s=float(np.diff(t).max()))
 critical.append(detail)
 writecsv(OUT/(ver+'_critical_nodes.csv'),rows[max(0,node-2):min(len(rows),node+3)])
 meta=json.loads((OUT/(ver+'_C4_meta.json')).read_text('utf8'))
 physics=dict(jm=mh.jm,stiffness_k_nom=mh.kk,c_nom=mh.cc,b_load=mh.bl,driver_wn=mh.wn,driver_zeta=mh.zz,ratios=mh.p['ratios'],links=mh.p['links'],joint_points_cad0=mh.p['joint_points_cad0'],joint_axes_cad0=mh.p['joint_axes_cad0'],p_tcp_cad0=mh.p['p_tcp_cad0'],q_dh_cad0_rad=mh.q0,g_world=mh.p['g_world'])
 meta['physics_snapshot']=physics
 meta['params'].setdefault('TS_header_float32',float(meta['params']['TS']));meta['params']['TS']=round(float(meta['params']['TS']),9)
 qd=QuyDao(t_s=t,xyz_mm=xyz,rpy_deg=rpy,but_xuong=pd,q_deg=q,meta=json.loads((OUT/(ver+'_qd_meta.json')).read_text('utf8')))
 qsched,tsched,pdsched,unused=_lap_lich_giao_dien(qd,50,50,20000)
 scopes_data={'full_d2':(tsched,qsched,pdsched)}
 if 'gui_120s' in meta['scopes']:
  ix=max(0,int(np.flatnonzero(pdsched)[0])-20);ttt=tsched[ix:]-tsched[ix];sel=ttt<=120
  scopes_data['gui_120s']=(ttt[sel],qsched[ix:][sel],pdsched[ix:][sel])
 for tag,(ttt,qqq,ppp) in scopes_data.items():
  aa=np.ascontiguousarray(np.c_[ttt,qqq,ppp]);hh=hashlib.sha256();hh.update(str((aa.shape,aa.dtype.str)).encode());hh.update(aa.tobytes())
  assert hh.hexdigest()==meta['scopes'][tag]['input_sha256'],(ver,tag,'baseline input hash mismatch')
  step=meta['params']['TS'];grid=ttt[0]+np.arange(int(np.floor((ttt[-1]-ttt[0])/step+1e-7))+1)*step
  meta['scopes'][tag]['n_sim']=len(grid)
  meta['scopes'][tag]['linearization_q_mid_rad']=[float(np.interp(grid[len(grid)//2],ttt,qqq[:,j])) for j in range(6)]
  np.savez_compressed(OUT/(ver+'_'+tag+'_C4_input.npz'),t=ttt,q_rad=qqq,pd=ppp)
 plan=np.load(OUT/(ver+'_plan_A50.npz'));summ=json.loads((OUT/(ver+'_summary.json')).read_text('utf8'));c4plan=summ['plans'][1]
 start=int(np.argmin(np.abs(plan['points'][:,0]-c4plan['phase_d1_s'])));pd2=plan['pd'][start:start+len(plan['d2'])]
 for scope,sm in meta['scopes'].items():
  ix=0 if scope=='full_d2' else max(0,int(np.flatnonzero(pd2)[0])-20)
  sm['source_d2_start_index']=ix;sm['source_d2_start_s']=float(plan['d2'][ix,0]);sm['source_d2_end_s']=float(plan['d2'][ix,0])+sm['duration_s']
 for scope,sm in meta['scopes'].items():
  qmid=np.asarray(sm['linearization_q_mid_rad']);a,b,e,M,G=mh.continuous(qmid,1,1)
  sm['linearization']={'M_kgm2':M,'gravity_jacobian_Nm_per_rad':G,'A_cont_sha256':hashlib.sha256(np.ascontiguousarray(a).tobytes()).hexdigest()}
 paths=[ROOT/'tich_hop/lqg/mo_hinh.py',ROOT/'tich_hop/lqg/mo_phong.py',ROOT/'tich_hop/lqg/bu_truoc.py',ROOT/'tich_hop/lqg/danh_gia_c4.py',ROOT/'app.py',ROOT/'tich_hop/dieu_khien.py',ROOT.parent/'giao_dien_dieu_khien_stm32/modules/trajectory.py',ROOT.parent/'LQR_LQG_Robot_6DOF_v2/cad/physics_M2026.mat',ROOT/'results/host_build/sim_fast_v2.dll']
 meta['implementation_sha256']={str(p.relative_to(ROOT.parent)):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
 meta['metrics_definition']='sqrt(mean(||FK(q_load)-FK(q_ref)||^2)) in mm on pen-down samples of the specified scope only; model initialized anew per scope, frozen at its midpoint'
 dump(OUT/(ver+'_C4_meta.json'),meta)
 if ver=='V42.5':dump(ROOT/'results'/'C4_meta_V425.json',meta)
dump(OUT/'critical_slope_jumps.json',critical)
# Compare newly computed V42.4 rows to the immutable C4 reference, using existing rounding tolerance.
old=list(csv.DictReader((ROOT/'results'/'C4_so_sanh.csv').open(encoding='utf-8-sig')))
new=json.loads((OUT/'V42.4_C4_metrics.json').read_text('utf8'));matched=[]
for row in new:
 cand=[r for r in old if all(str(r[k])==str(row[k]) for k in ('bai_test','kich_ban','mode'))]
 if cand:
  r=cand[0];matched.append(dict(mode=row['mode'],old_rms=float(r['TCP_RMS_mm']),new_rms=row['TCP_RMS_mm'],abs_diff=abs(float(r['TCP_RMS_mm'])-row['TCP_RMS_mm'])))
dump(OUT/'C4_V424_regression.json',matched)
print(json.dumps(critical,indent=2,ensure_ascii=False,default=conv));print('C4 V424 matching rows',matched)
