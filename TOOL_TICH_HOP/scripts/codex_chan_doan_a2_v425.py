"""Read-only product diagnostics for A2, no tests/default/baselines overwritten."""
from pathlib import Path
import os,sys,subprocess,json,csv,hashlib,time
ROOT=Path(__file__).resolve().parents[1]; OUT=ROOT/'results'/'a2_diag_20261215'
OUT.mkdir(parents=True,exist_ok=True)
if '--worker' not in sys.argv:
 env=os.environ.copy()
 env.update(PYTHONHOME='E:/Moved_from_C/Programs/Python/Python314',PYTHONPATH=str(ROOT/'results'/'host_build'/'deps'),PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',MPLBACKEND='Agg',PYTHONUTF8='1')
 for ver in ('V42.4','V42.5'):
  env['TOOL_TICH_HOP_XLA_VERSION']=ver
  with (OUT/('run_'+ver+'.log')).open('w',encoding='utf8') as f:
   p=subprocess.run(['E:/datn/.venv/Scripts/python.exe',str(Path(__file__).resolve()),'--worker',ver],cwd=ROOT.parent,env=env,stdout=f,stderr=subprocess.STDOUT)
   f.write('\nEXIT_CODE='+str(p.returncode)+'\n')
  print(ver,'EXIT_CODE',p.returncode,flush=True)
  if p.returncode:sys.exit(p.returncode)
 rows=[]
 for ver in ('V42.4','V42.5'): rows+=json.loads((OUT/(ver+'_summary.json')).read_text('utf8'))['plans']
 with (ROOT/'results'/'A2_chan_doan_chu_A_V424_vs_V425.csv').open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 print('DIAGNOSTICS COMPLETE',flush=True);sys.exit(0)
ver=sys.argv[-1]
sys.dont_write_bytecode=True
sys.path.insert(0,str(ROOT))
import numpy as np
from tich_hop.ghep_chu import tao_quy_dao,_load_xu_ly_anh_modules
from tich_hop.dieu_khien import tao_quy_dao_kem_hien_thi,kiem_tra_quy_dao,chuyen_sang_huong_doc,_load_giao_dien_modules,SCALES_STEP_PER_DEG
from tich_hop.lqg.gains import DEFAULT_LQG_V2_HEADER,DEFAULT_LQR_HEADER,doc_he_so,doc_he_so_lqr
from tich_hop.lqg.mo_phong import mo_phong_3_che_do
from tich_hop.lqg.danh_gia_c4 import _lap_lich_giao_dien,_row

def default(o):
 if isinstance(o,np.ndarray):return o.tolist()
 if isinstance(o,np.generic):return o.item()
 if isinstance(o,Path):return str(o)
 raise TypeError(str(type(o)))
def save(name,data): (OUT/name).write_text(json.dumps(data,ensure_ascii=False,indent=2,default=default),encoding='utf8')
def sha(a):
 a=np.ascontiguousarray(a);h=hashlib.sha256();h.update(str((a.shape,a.dtype.str)).encode());h.update(a.tobytes());return h.hexdigest()
def csvout(path,rows):
 with path.open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
mods=_load_xu_ly_anh_modules(ver);rc=mods['robot_compose'];orig=rc.compose_text;man={}
def capture(*a,**kw):
 m=orig(*a,**kw);man.update(m);return m
rc.compose_text=capture
try: qd,ht=tao_quy_dao_kem_hien_thi('A',co_chu_mm=40,cfg={'phien_ban_xu_ly_anh':ver})
finally:rc.compose_text=orig
print(ver,'composed',len(qd),qd.t_s[-1],flush=True)
np.savez_compressed(OUT/(ver+'_qd.npz'),t=qd.t_s,xyz=qd.xyz_mm,rpy=qd.rpy_deg,q_deg=qd.q_deg,pd=qd.but_xuong,processed=ht['processed_true_dense'])
save(ver+'_qd_meta.json',qd.meta)
save(ver+'_compose_robot.json',man['robot'])
tr=_load_giao_dien_modules()['trajectory'];sc=np.asarray(SCALES_STEP_PER_DEG)
source=np.column_stack([qd.t_s-qd.t_s[0],qd.q_deg])
rawdt=np.diff(source[:,0]); qd_sha=sha(np.c_[qd.t_s,qd.xyz_mm,qd.rpy_deg,qd.q_deg,qd.but_xuong])

def candidate(T,rates,accels):
 n=int(round(T/.02));tt=np.arange(n+1)*.02;ot=tt*source[-1,0]/tt[-1]
 q=np.column_stack([np.interp(ot,source[:,0],source[:,j]) for j in range(1,7)])
 cont=np.diff(q*sc,axis=0)/.02;target=np.rint(q*sc);vr=np.diff(target,axis=0)/.02
 allowance=np.asarray(accels)*.02+50
 cr=np.vstack([cont[0],np.diff(cont,axis=0),-cont[-1]])/allowance
 qr=np.vstack([vr[0],np.diff(vr,axis=0),-vr[-1]])/allowance
 maxrate=np.abs(vr)/np.asarray(rates)
 idx,j=np.unravel_index(np.argmax(np.abs(cr)),cr.shape)
 iq,jq=np.unravel_index(np.argmax(np.abs(qr)),qr.shape)
 isrc=int(np.clip(np.searchsorted(source[:,0],min(ot[min(idx,len(ot)-1)],source[-1,0])),0,len(source)-1))
 return dict(duration_s=T,n_segments=n,continuous_ratechange_ratio=float(np.abs(cr).max()),quant_ratechange_ratio=float(np.abs(qr).max()),rate_ratio=float(maxrate.max()),critical_cont_joint=int(j+1),critical_cont_row=int(idx),critical_cont_source_node=isrc,critical_cont_source_t=float(source[isrc,0]),critical_cont_xyz=qd.xyz_mm[isrc],critical_cont_pen_down=bool(qd.but_xuong[isrc]),critical_quant_joint=int(jq+1),critical_quant_row=int(iq),passes=bool(np.abs(cr).max()<=1+1e-9 and np.abs(qr).max()<=1+1e-9 and maxrate.max()<=1+1e-9))
plans=[];details={};plan50=None
for a in (10.,50.):
 kh=kiem_tra_quy_dao(qd,v_max_rps=50,a_max_rps2=a,dt_s=.02,bu_truoc=False)
 assert kh.ok,kh.issues
 if a==50:plan50=kh
 n1,n2,n3=kh.phase_points;pts=kh.points_goc[n1-1:n1-1+n2].copy();pts[:,0]-=pts[0,0]
 est=tr.estimate_phase_bottleneck_bounds_fast(source,sc,max_rate=kh.max_rate,max_accel=kh.max_accel,interval_us=20000,safety_factor=.75)
 mix=(man['robot'].get('feasibility') or {}).get('local_z_cap',{}).get('mixed_d1',{})
 d2=kh.phase_durations_s[1]
 row=dict(version=ver,V_rps=50,A_rps2=a,dt_s=.02,n_source_knots=len(qd),source_intervals=len(qd)-1,d1_step_mm=qd.meta['d1_step_mm'],mixed_inserted=mix.get('inserted_knots',0),raw_duration_s=float(source[-1,0]),raw_dt_min_s=float(rawdt.min()),raw_dt_max_s=float(rawdt.max()),n_planned_points=kh.n_points,n_planned_segments=kh.n_segments,phase_d1_s=kh.phase_durations_s[0],phase_d2_s=d2,phase_d3_s=kh.phase_durations_s[2],phase_d2_segments=n2-1,pen_down_s=kh.thoi_gian_viet_s,pen_up_d2_s=kh.thoi_gian_nhac_but_s,total_s=kh.duration_s,uniform_stretch=d2/source[-1,0],bottleneck_joint_est=est['bottleneck_joint'],bottleneck_type_est=est['bottleneck_type'],lower_bound_est_s=est['t_lower_bound_s'],max_rate_step_s=max(kh.max_rate),max_accel_step_s2=max(kh.max_accel),preflight=kh.ok,qd_sha256=qd_sha)
 plans.append(row)
 candidates=[candidate(T,kh.max_rate,kh.max_accel) for T in sorted(set([111.12,244.74,round(d2-.02,2),round(d2,2)]))]
 details[str(a)]={'analytic_bound':est,'candidates':candidates,'preflight':kh.preflight,'warnings':kh.warnings}
 np.savez_compressed(OUT/(ver+'_plan_A'+str(int(a))+'.npz'),points=kh.points_goc,pd=kh.but_xuong_planned,d2=pts)
 intervals=[]
 for k,dt in enumerate(rawdt):
  intervals.append(dict(version=ver,A_rps2=a,source_i0=k,source_i1=k+1,t0_s=source[k,0],t1_s=source[k+1,0],dt_source_s=dt,dt_after_uniform_stretch_s=dt*d2/source[-1,0],on_paper_pair=bool(qd.but_xuong[k] and qd.but_xuong[k+1]),chord_xyz_mm=float(np.linalg.norm(qd.xyz_mm[k+1]-qd.xyz_mm[k])),max_dq_deg=float(np.abs(np.diff(qd.q_deg[k:k+2],axis=0)).max())))
 csvout(OUT/(ver+'_source_intervals_A'+str(int(a))+'.csv'),intervals)
 save(ver+'_summary.json',dict(plans=plans,details=details))
 print(ver,'plan',a,'D2',d2,'n',n2,flush=True)
# Execute the existing test_06 assertions after line 291 without editing that test.
import unittest
check=unittest.TestCase();checks={}
def assertion(name,fn):
 try:fn();checks[name]={'pass':True}
 except Exception as e:checks[name]={'pass':False,'error':repr(e)}
b1,b3=ht['b1'],ht['b3x'];rd=chuyen_sang_huong_doc(ht['processed_true_dense'][:,:3],ht['T_robot_paper'])
assertion('line295_b1_status',lambda:check.assertEqual(b1.get('status'),'OK'))
assertion('line296_b3x_status',lambda:check.assertEqual(b3.get('status'),'OK'))
assertion('line297_b3x_p95_le_0p1',lambda:check.assertLessEqual(float(b3['p95']),.1))
assertion('line298_meets_v31',lambda:check.assertTrue(bool(b3['meets_v31_target'])))
assertion('line301_reading_width_gt30',lambda:check.assertGreater(float(np.ptp(rd[:,0])),30))
assertion('line302_reading_height_gt30',lambda:check.assertGreater(float(np.ptp(rd[:,1])),30))
# Also evaluate the C6 max gate; do not replace it by the looser V31 flag.
assertion('C6_b3x_max_le1',lambda:check.assertLessEqual(float(b3['max']),1.))
assertion('C6_B1_Z_le1p6',lambda:check.assertLessEqual(float(b1['z_mm']['max']),1.6))
ui_data={}
if ver=='V42.5':
 import tkinter as tk
 from app import AppTichHop
 rt=tk.Tk();rt.withdraw()
 try:
  ui=AppTichHop(rt,raise_errors=True);ui.quy_dao=qd;ui.hien_thi=ht
  ui._populate_b1_b3x_table();ui._draw_ghep_chu_plot();rt.update_idletasks()
  table=[ui.tree_b1_b3x.item(i,'values') for i in ui.tree_b1_b3x.get_children()]
  ui_data={'table':table,'path_legend':ui.ax_ghep_path.get_legend_handles_labels()[1]}
  assert len(table)==1 and int(table[0][6])==0 and table[0][7]=='ĐẠT'
  ui.fig_ghep.savefig(OUT/'V425_empty_mask_display.png',dpi=120)
 finally:rt.destroy()
rde=mods['robot_d1_export'];syntheticP=np.c_[np.arange(12.),np.zeros(12),np.array([-3,-1,1,2,2,-2,-2,1.5,2,1.5,-1,-3])]
syntheticA=np.c_[np.linspace(-.2,.3,12),np.zeros(12),np.ones(12)];syntheticA/=np.linalg.norm(syntheticA,axis=1)[:,None]
testtr=rde.stabilize_touchdown_lift_angles({'t':np.linspace(0,1,12),'P':syntheticP.copy(),'A':syntheticA.copy()},{})
maskcheck=dict(node_mask_sum=int(np.sum(ht['adj_mask_nodes'])),ref_mask_sum=int(np.sum(ht['adj_mask_ref'])),b1=b1,b3x=b3,checks=checks,ui=ui_data,stabilizer_P_on_delta_max=float(np.abs(testtr['P'][syntheticP[:,2]>.01]-syntheticP[syntheticP[:,2]>.01]).max()),stabilizer_A_on_delta_max=float(np.abs(testtr['A'][syntheticP[:,2]>.01]-syntheticA[syntheticP[:,2]>.01]).max()),stabilizer_adjusted_count=int(np.sum(testtr['touchdown_lift_adjusted_mask'])))
save(ver+'_display_checks.json',maskcheck)
print(ver,'display checks',checks,flush=True)
# Independent C4 scheduling (no app/UI metric call); verify identical to adapter d2.
q,t,pd,stat=_lap_lich_giao_dien(qd,v_rps=50,a_rps2=50,dt_us=20000)
n1,n2,_=plan50.phase_points;adapter=plan50.points_goc[n1-1:n1-1+n2];adapter_t=adapter[:,0]-adapter[0,0]
assert np.max(np.abs(q-np.radians(adapter[:,1:7])))<1e-10
assert np.max(np.abs(t-adapter_t))<1e-10
assert np.array_equal(pd,plan50.but_xuong_planned[n1-1:n1-1+n2])
g=doc_he_so(DEFAULT_LQG_V2_HEADER);lqr=doc_he_so_lqr(DEFAULT_LQR_HEADER)
meta=dict(version=ver,qd_sha256=qd_sha,qd_sha1_sources=qd.meta['sha1_xu_ly_anh'],schedule_sha256=sha(np.c_[t,q,pd]),gains_lqg_sha256=g['sha256'],gains_lqr_sha256=lqr['sha256'],params=dict(TS=round(float(g['TS']),9),TS_header_float32=float(g['TS']),delay_s=.00048,mass_scale=1.,k_scale=1.,quantize=True,use_tau_lqg=False,seed=None,encoder_phase=[.13,.57,.29,.81,.44,.66],V_rps=50,A_rps2=50,dt_s=.02,model_note='linear coupled flexible joint; assumed stiffness/mass; no IMU'),scopes={},schedule_independent_equal_adapter=True)
rows=[]
scopes=[('full_d2',t,q,pd)]
if t[-1]>150:
 m0=max(0,int(np.flatnonzero(pd)[0])-20);tt=t[m0:]-t[m0];keep=tt<=120
 scopes.append(('gui_120s',tt[keep],q[m0:][keep],pd[m0:][keep]))
for scope,ts,qs,ps in scopes:
 ts_sim=round(float(g['TS']),9)
 grid=ts[0]+np.arange(int(np.floor((ts[-1]-ts[0])/ts_sim+1e-7))+1)*ts_sim
 mid=np.array([np.interp(grid[len(grid)//2],ts,qs[:,j]) for j in range(6)])
 meta['scopes'][scope]=dict(duration_s=float(ts[-1]-ts[0]),n_input=len(ts),n_sim=len(grid),n_pd_input=int(ps.sum()),input_sha256=sha(np.c_[ts,qs,ps]),linearization_q_mid_rad=mid,initial_q_rad=qs[0])
 for bt in (False,True):
  result=mo_phong_3_che_do(qs,ts,gains=g,lqr_gains=lqr,but_xuong=ps,bu_truoc=bt,use_tau_lqg=False,quantize=True,delay_s=.00048,mass_scale=1,k_scale=1,luu_lich_su=False)
  for key in ('KHONG','LQR','LQG'):
   mode={'KHONG':'KHONG','LQR':'LQR','LQG':'LQG_v2_fw(tau=0)'}[key]+('+BT' if bt else '')
   row=_row('chuoi_A','sau_lap_lich_gd_xung_that' if bt else 'sau_lap_lich_gd_khong_bt',bt,True,1,1,.00048,mode,result[key])
   row.update(version=ver,scope=scope,duration_s=float(ts[-1]),qd_sha256=qd_sha,input_sha256=meta['scopes'][scope]['input_sha256'],gains_lqg_sha256=g['sha256'],gains_lqr_sha256=lqr['sha256'])
   rows.append(row)
  save(ver+'_C4_metrics.json',rows);save(ver+'_C4_meta.json',meta)
  if ver=='V42.5':
   csvout(ROOT/'results'/'C4_so_sanh_V425.csv',rows)
   (ROOT/'results'/'C4_meta_V425.json').write_text(json.dumps(meta,indent=2,ensure_ascii=False,default=default),encoding='utf8')
  print(ver,scope,'BT',bt,'KHONG',result['KHONG']['metrics']['TCP_RMS_mm'],flush=True)
  del result
print(ver,'DONE',flush=True)
