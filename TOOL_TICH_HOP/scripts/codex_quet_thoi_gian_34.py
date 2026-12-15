from pathlib import Path
import os,sys,subprocess,csv,json,time
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'results'/'a2_time_34_20261215';OUT.mkdir(parents=True,exist_ok=True)
if '--worker' not in sys.argv:
 env=os.environ.copy();env.update(PYTHONHOME='E:/Moved_from_C/Programs/Python/Python314',PYTHONPATH=str(ROOT/'results'/'host_build'/'deps'),PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',PYTHONUTF8='1',MPLBACKEND='Agg')
 for ver in ('V42.4','V42.5'):
  env['TOOL_TICH_HOP_XLA_VERSION']=ver
  with (OUT/(ver+'.log')).open('w',encoding='utf8') as f:
   p=subprocess.run(['E:/datn/.venv/Scripts/python.exe',str(Path(__file__).resolve()),'--worker',ver],cwd=ROOT.parent,env=env,stdout=f,stderr=subprocess.STDOUT)
   f.write('\nEXIT_CODE='+str(p.returncode)+'\n')
  print(ver,p.returncode,flush=True)
  if p.returncode:sys.exit(p.returncode)
 rows=[]
 old=json.loads((OUT/'V42.4.json').read_text('utf8'));new=json.loads((OUT/'V42.5.json').read_text('utf8'))
 fields=['character','A_rps2','V_rps','dt_s','n_knots','n_intervals','raw_duration_s','raw_dt_min_s','raw_dt_max_s','mixed_inserted','largest_slope_joint','largest_slope_node_zero','largest_slope_source_t','largest_slope_pd','largest_slope_jump_normalized','d2_s','n_segments','status','error','analytic_bound_s','analytic_joint','sampled_cont_ratio','sampled_quant_ratio','sampled_rate_ratio','sampled_joint','sampled_source_node_zero']
 for a,b in zip(old,new):
  assert a['character']==b['character'] and a['A_rps2']==b['A_rps2']
  row={'character':a['character'],'A_rps2':a['A_rps2'],'V_rps':50,'dt_s':.02}
  for key in fields[4:]:
   row['V424_'+key]=a[key];row['V425_'+key]=b[key]
  row['d2_ratio_V425_V424']=b['d2_s']/a['d2_s'] if a['d2_s'] and b['d2_s'] else None
  row['d2_increase_pct']=(row['d2_ratio_V425_V424']-1)*100 if row['d2_ratio_V425_V424'] else None
  rows.append(row)
 with (ROOT/'results'/'A2_thoi_gian_34_ky_tu_V424_vs_V425.csv').open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 print('COMPLETE',len(rows),'paired cases',flush=True);sys.exit(0)
ver=sys.argv[-1];sys.path.insert(0,str(ROOT));sys.dont_write_bytecode=True
import numpy as np
from tich_hop.ghep_chu import tao_quy_dao,_load_xu_ly_anh_modules
from tich_hop.dieu_khien import _load_giao_dien_modules,SCALES_STEP_PER_DEG
from tich_hop.quy_dao import QuyDao
tr=_load_giao_dien_modules()['trajectory'];sc=np.array(SCALES_STEP_PER_DEG)
chars=[r['ky_tu'] for r in csv.DictReader((ROOT/'ket_qua'/'C6_K34_truoc_sau.csv').open(encoding='utf-8-sig'))]
assert len(chars)==len(set(chars))==34
rows=[]
for i,ch in enumerate(chars):
 try:
  qd=tao_quy_dao(ch,co_chu_mm=40,cfg={'phien_ban_xu_ly_anh':ver});assert qd.q_deg is not None
  src=np.c_[qd.t_s-qd.t_s[0],qd.q_deg];dt=np.diff(src[:,0]);T=src[-1,0]
  vel=np.diff(src[:,1:]*sc,axis=0)/dt[:,None];jumps=np.diff(vel,axis=0)*T
  ni,j=np.unravel_index(np.argmax(np.abs(jumps)),jumps.shape);ni+=1
  np.savez_compressed(OUT/(ver+'_'+str(ord(ch[0]))+'.npz'),t=src[:,0],q=src[:,1:],xyz=qd.xyz_mm,rpy=qd.rpy_deg,pd=qd.but_xuong)
  for accel in (50.,10.):
   row=dict(character=ch,A_rps2=accel,V_rps=50,dt_s=.02,n_knots=len(qd),n_intervals=len(qd)-1,raw_duration_s=T,raw_dt_min_s=float(dt.min()),raw_dt_max_s=float(dt.max()),mixed_inserted=None,largest_slope_joint=int(j+1),largest_slope_node_zero=int(ni),largest_slope_source_t=float(src[ni,0]),largest_slope_pd=bool(qd.but_xuong[ni]),largest_slope_jump_normalized=float(jumps[ni-1,j]),d2_s=None,n_segments=None,status='ERROR',error='',analytic_bound_s=None,analytic_joint=None,sampled_cont_ratio=None,sampled_quant_ratio=None,sampled_rate_ratio=None,sampled_joint=None,sampled_source_node_zero=None)
   # Derive inserted nodes from original manifest if available only; not guessed from count.
   row['mixed_inserted']=0 if qd.meta['d1_step_mm']!=0 else 'MIXED_SEE_C6_TABLE'
   rates,accels=tr.motor_limits_to_steps(50,accel)
   try:
    bd=tr.estimate_phase_bottleneck_bounds_fast(src,sc,max_rate=rates,max_accel=accels,interval_us=20000,safety_factor=.75)
    row.update(analytic_bound_s=float(bd['t_lower_bound_s']),analytic_joint=bd['bottleneck_joint'])
    pp,segs=tr.fit_timing(src,sc,interval_us=20000,max_rate=rates,max_accel=accels)
    pp=np.asarray(pp);pf=tr.preflight_check_batch(pp,sc,max_rate=rates,max_accel=accels)
    v=np.diff(pp[:,1:]*sc,axis=0)/.02;vq=np.diff(np.rint(pp[:,1:]*sc),axis=0)/.02;al=np.asarray(accels)*.02+50
    dc=np.vstack([v[0],np.diff(v,axis=0),-v[-1]])/al
    dq=np.vstack([vq[0],np.diff(vq,axis=0),-vq[-1]])/al
    rk,jk=np.unravel_index(np.argmax(np.abs(dc)),dc.shape)
    ot=pp[min(rk,len(pp)-1),0]*T/pp[-1,0]
    row.update(d2_s=float(pp[-1,0]),n_segments=len(segs),status='OK' if pf['is_valid'] else 'PREFLIGHT_FAILED',sampled_cont_ratio=float(np.abs(dc).max()),sampled_quant_ratio=float(np.abs(dq).max()),sampled_rate_ratio=float((np.abs(vq)/np.asarray(rates)).max()),sampled_joint=int(jk+1),sampled_source_node_zero=int(np.clip(np.searchsorted(src[:,0],ot),0,len(src)-1)))
    del pp,segs
   except Exception as e:row['error']=repr(e)
   rows.append(row)
   (OUT/(ver+'.json')).write_text(json.dumps(rows,ensure_ascii=False,indent=2,default=lambda x:x.item() if isinstance(x,np.generic) else str(x)),encoding='utf8')
   print(f'{ver} {i+1}/34 {ch} A={accel} d2={row["d2_s"]} {row["status"]} {row["error"]}',flush=True)
 except Exception as e:
  print(ch,'COMPOSE ERROR',repr(e),flush=True);raise
