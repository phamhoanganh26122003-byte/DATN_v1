from pathlib import Path
import os,sys,json,csv,hashlib
ROOT=Path(__file__).resolve().parents[1]
for k in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'): os.environ[k]='1'
os.environ['MPLBACKEND']='Agg'
sys.dont_write_bytecode=True
sys.path[:0]=[str(ROOT.parent/'xu_ly_anh'/'GOI_THU_PHAP_V42_4_20261213'/'HE_THONG'/'CHUONG_TRINH'/'.venv'/'Lib'/'site-packages'),str(ROOT),str(ROOT/'scripts')]
import numpy as np
import kiem_34_c6 as helper
mods=helper._load_core_from(helper.V425_ROOT)
import core.stroke_reference as sr
sr._save_disk_cache=lambda *a,**kw:None  # audit must not write source-run caches
cfg=helper._load_cfg(mods,helper.V425_ROOT)
legacy='--legacy-cache' in sys.argv
cfg['letter_disk_cache']=legacy
if legacy: rc_legacy=mods['rc'];rc_legacy._DISK_CACHE_VERSION='V41_A2_20261212'
rc,aa,vp,rde=[mods[k] for k in ('rc','aa','vp','rde')]
rc._save_letter_disk_cache=lambda *a,**kw:None
out=ROOT/'results'/('codex_C6_legacy' if legacy else 'codex_C6');out.mkdir(parents=True,exist_ok=True)
orig=aa.evaluate_b3x_vs_processed_angle
cap={}
def hook(ex,ref,c,adjusted_mask_ref=None):
 cap.update(ex=np.asarray(ex).copy(),ref=np.asarray(ref).copy(),cfg=dict(c))
 return orig(ex,ref,c,adjusted_mask_ref=adjusted_mask_ref)
aa.evaluate_b3x_vs_processed_angle=hook
def writer(path,data,**kw):
 cap['exported']=np.asarray(data).copy()
 return Path(path)
rc.write_v21_excel=writer
records=[]
for ch in ['D','Ê','Ơ','S','U','X']:
 cap.clear();vp._PLAN_CACHE.clear();vp._IK_CACHE.clear()
 man=rc.compose_text(helper.V425_ROOT,ch,config=cfg,layout={'letter_height_mm':40.0,'sheet':'A4','sheet_orientation':'landscape'},check_ik=True,out_dir=out/str(ord(ch)))
 ex,ref,c=cap['exported'],cap['ref'],cap['cfg']
 zs=rde.paper_plane_z_at(ex[:,0],ex[:,1],c)+rde.effective_z_offset_mm(c)
 on=ex[:,2]<zs-.05
 chords=np.linalg.norm(np.diff(ex[:,:3],axis=0),axis=1)[on[:-1]&on[1:]]
 actual=orig(ex,ref,c)
 diag=helper._analyze_knots_with_split_masks(aa,ex,ref,c,ref,np.zeros(len(ref),bool),np.zeros(len(ref),bool),None)
 rec=dict(character=ch,configured_step=man['robot'].get('d1_step_mm'),knots=len(ex),on_knots=int(on.sum()),pairs=len(chords),min_mm=float(chords.min()),median_mm=float(np.median(chords)),max_mm=float(chords.max()),zero_pairs=int((chords<=1e-9).sum()),tool_b3x=actual,wide_window_b3x=diag,mixed=man['robot']['feasibility'].get('local_z_cap',{}).get('mixed_d1',{}))
 if ch=='Ơ':
  cfgk=helper._load_cfg(mods,helper.V425_ROOT,use_tool_config=False);cfgk['letter_disk_cache']=False
  diffs={k:[cfg.get(k),cfgk.get(k)] for k in sorted(set(cfg)|set(cfgk)) if cfg.get(k)!=cfgk.get(k)}
  (out/'config_diff.json').write_text(json.dumps(diffs,ensure_ascii=False,indent=2),encoding='utf8')
  vp._PLAN_CACHE.clear();vp._IK_CACHE.clear()
  mk=rc.compose_text(helper.V425_ROOT,ch,config=cfgk,layout={'letter_height_mm':40.0,'sheet':'A4','sheet_orientation':'landscape'},check_ik=True,out_dir=out/'kiem34_Ohorn')
  rec['kiem34_same_evaluator']=mk['robot']['feasibility']['accuracy_b3x']
  rec['tool_manifest_b3x']=man['robot']['feasibility']['accuracy_b3x']
 records.append(rec)
 np.savez(out/(str(ord(ch))+'.npz'),ex=ex,ref=ref)
 (out/'measurements.json').write_text(json.dumps(records,ensure_ascii=False,indent=2,default=lambda x:x.tolist() if hasattr(x,'tolist') else str(x)),encoding='utf8')
 print(ch,rec['min_mm'],rec['max_mm'],actual,diag['b3x_max'],flush=True)
with (ROOT/'ket_qua'/('C6_buoc_thuc_cache_cu_codex.csv' if legacy else 'C6_buoc_thuc_codex.csv')).open('w',encoding='utf-8-sig',newline='') as f:
 fields=['character','configured_step','knots','on_knots','pairs','min_mm','median_mm','max_mm','zero_pairs'];w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');w.writeheader();w.writerows(records)
