"""Offline comparison. python -m tich_hop.lqg.benchmark_chu_c --reference NPZ
Optional --mat-result reads only existing MATLAB v7.3 result (h5py required).
"""
import argparse,json,csv,hashlib,time
from pathlib import Path
import numpy as np
from .mo_phong import mo_phong_3_che_do

def main():
 a=argparse.ArgumentParser();a.add_argument('--mat-result',type=Path);a.add_argument('--reference',type=Path);a.add_argument('--out',type=Path,required=True);opt=a.parse_args();opt.out.mkdir(parents=True,exist_ok=True)
 if opt.mat_result:
  import h5py
  with h5py.File(opt.mat_result,'r') as f:q=np.asarray(f['q/q_ref']).T;t=np.asarray(f['t']).ravel();pd=np.asarray(f['pd']).ravel().astype(bool)
  source={'path':str(opt.mat_result),'sha256':hashlib.sha256(opt.mat_result.read_bytes()).hexdigest()}
  np.savez_compressed(opt.out/'codex_chu_c_reference.npz',q_ref=q,t=t,but_xuong=pd)
 elif opt.reference:
  f=np.load(opt.reference);q=f['q_ref'];t=f['t'];pd=f['but_xuong'];source={'path':str(opt.reference),'sha256':hashlib.sha256(opt.reference.read_bytes()).hexdigest()}
 else:raise SystemExit('Need --reference or --mat-result')
 start=time.perf_counter();r=mo_phong_3_che_do(q,t,but_xuong=pd);elapsed=time.perf_counter()-start;rows=[]
 for name,v in r.items():
  m=v['metrics'];rows.append({'mode':name,'TCP_RMS_mm_pen_down':m['TCP_RMS_mm'],'TCP_max_mm_pen_down':m['TCP_max_mm'],'u_max_rad':float(np.max(abs(v['u']))),'extra_STEP_per_s':sum(m['extra_STEP_per_s'])})
 with (opt.out/'codex_chu_c_summary.csv').open('w',newline='',encoding='utf-8') as f:w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 (opt.out/'codex_chu_c_meta.json').write_text(json.dumps({'source':source,'elapsed_s':elapsed,'samples':len(t),'gains_sha256':r['LQG']['meta']['gains_sha256'],'MATLAB_reference_TCP_RMS_mm':{'KHONG':.39420987116734,'LQG':.434466572653426},'comparison_note':'Same q_ref/pen-down from MATLAB saved result. Python: fixed linear error plant, split ZOH actuator0.48ms, firmware hold hysteresis and legacy FF. MATLAB saved case: nonlinear LOSS nom, backlash/friction, integration and different pulse quantization/FF mode. Absolute TCP RMS and mode ranking need not agree; do not tune to force agreement. acc_proxy is NOT measured/simulated ICM20602.'},indent=2),encoding='utf-8')
 import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
 fig,ax=plt.subplots(1,2,figsize=(11,4));ax[0].plot(r['KHONG']['tcp_ref_mm'][pd,0],-r['KHONG']['tcp_ref_mm'][pd,2],'k--',label='ref')
 for name,v in r.items():ax[0].plot(v['tcp_mm'][pd,0],-v['tcp_mm'][pd,2],label=name);ax[1].plot(v['t_s'],np.linalg.norm(v['tcp_error_mm'],axis=1),label=name)
 ax[0].axis('equal');ax[0].set(xlabel='DH X mm',ylabel='DH Y mm');ax[1].set(xlabel='t s',ylabel='TCP error mm')
 for a in ax:a.grid(True);a.legend()
 fig.tight_layout();fig.savefig(opt.out/'codex_chu_c_comparison.png',dpi=140);plt.close(fig)
 for j in range(6):
  fig,ax=plt.subplots(3,1,figsize=(9,7),sharex=True)
  for name,v in r.items():ax[0].plot(v['t_s'],v['q_enc'][:,j]-v['q_ref'][:,j],label=name);ax[1].plot(v['t_s'],v['u'][:,j]);ax[2].plot(v['t_s'],v['sai_lech'][:,j])
  ax[0].set_ylabel('encoder-ref rad');ax[1].set_ylabel('u rad');ax[2].set(ylabel='load-ref rad',xlabel='t s');ax[0].legend()
  for a in ax:a.grid(True)
  fig.tight_layout();fig.savefig(opt.out/f'codex_vao_ra_J{j+1}.png',dpi=120);plt.close(fig)
 print(json.dumps(rows,indent=2));print('elapsed',elapsed)
if __name__=='__main__':main()
