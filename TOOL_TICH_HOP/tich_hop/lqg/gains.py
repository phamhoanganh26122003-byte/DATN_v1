"""Read generated C gain headers without eval or hand-edited coefficients."""
from pathlib import Path
import ast,re,hashlib
import numpy as np
INC_DIR=Path(__file__).resolve().parents[2]/'firmware/ENCODER/Core/Inc'
RESULTS_DIR=Path(__file__).resolve().parents[2]/'results'
DEFAULT_HEADER=INC_DIR/'lqg_gains.h'
DEFAULT_LQG_V2_HEADER=INC_DIR/'lqg_gains_v2.h'
DEFAULT_LQR_HEADER=INC_DIR/'lqr_gains.h'
DEFAULT_LQG_V461_HEADER=RESULTS_DIR/'lqg_gains_v461.h'
DEFAULT_LQR_V461_HEADER=RESULTS_DIR/'lqr_gains_v461.h'
def doc_he_so(path=None):
 p=Path(path or DEFAULT_HEADER);s=p.read_text(encoding='utf-8-sig');out={}
 for name in ['A','B','C','K','L','UMAX','RATE','DQ_STEP','DELTA_ENC','FF','ENC_SIGN']:
  m=re.search(r'\bLQG_'+name+r'\s*(?:\[\d+\])+\s*=\s*(\{.*?\})\s*;',s,re.S)
  if m is None:raise ValueError('Missing gain '+name)
  out[name]=np.asarray(ast.literal_eval(m.group(1).replace('{','[').replace('}',']')),dtype=np.float32)
 m_e=re.search(r'\bLQG_E\s*(?:\[\d+\])+\s*=\s*(\{.*?\})\s*;',s,re.S)
 if m_e is not None:
  out['E']=np.asarray(ast.literal_eval(m_e.group(1).replace('{','[').replace('}',']')),dtype=np.float32)
  if out['E'].shape!=(6,6) or not np.isfinite(out['E']).all():raise ValueError('Invalid E')
 else:
  out['E']=None
 for name in ['TS','HYST','FF_EPS','FF_ON']:
  m=re.search(r'^#define\s+LQG_'+name+r'\s+([0-9.eE+\-]+)',s,re.M)
  if not m:raise ValueError('Missing constant '+name)
  out[name]=np.float32(m.group(1))
 m_tau=re.search(r'^#define\s+LQG_HAS_TAU_INPUT\s+([0-9]+)',s,re.M)
 out['HAS_TAU_INPUT']=int(m_tau.group(1)) if m_tau else 0
 m_ppr=re.search(r'^#define\s+LQG_PPR\s+([0-9.eE+\-]+)',s,re.M)
 out['PPR']=int(round(float(m_ppr.group(1)))) if m_ppr else 400
 m_dz=re.search(r'^#define\s+LQG_DEADZONE_STEPS\s+([0-9.eE+\-]+)',s,re.M)
 out['DEADZONE_STEPS']=np.float32(m_dz.group(1)) if m_dz else np.float32(0.0)
 m_v461=re.search(r'^#define\s+LQG_MODEL_V461\s+([0-9]+)',s,re.M)
 out['MODEL_V461']=int(m_v461.group(1)) if m_v461 else (1 if out['PPR']==4000 else 0)
 out['N']=np.rint(2*np.pi/(float(out['PPR'])*out['DQ_STEP'].astype(np.float64))).astype(int)
 out['sha256']=hashlib.sha256(p.read_bytes()).hexdigest();out['path']=str(p)
 shapes={'A':(6,6,6),'B':(6,6),'C':(6,2,6),'K':(6,6),'L':(6,6,2)}
 for key,shape in shapes.items():
  if out[key].shape!=shape or not np.isfinite(out[key]).all():raise ValueError('Invalid '+key)
 return out
def doc_he_so_lqr(path=None):
 p=Path(path or DEFAULT_LQR_HEADER);s=p.read_text(encoding='utf-8-sig');out={}
 m=re.search(r'\bLQR_K\s*(?:\[\d+\])+\s*=\s*(\{.*?\})\s*;',s,re.S)
 if m is None:raise ValueError('Missing LQR_K')
 out['K']=np.asarray(ast.literal_eval(m.group(1).replace('{','[').replace('}',']')),dtype=np.float32)
 if out['K'].shape!=(6,3) or not np.isfinite(out['K']).all():raise ValueError('Invalid LQR_K')
 for name in ['TS','HYST','DEADZONE_STEPS']:
  m=re.search(r'^#define\s+LQR_'+name+r'\s+([0-9.eE+\-]+)',s,re.M)
  if not m:raise ValueError('Missing constant LQR_'+name)
  out[name]=np.float32(m.group(1))
 m_ppr=re.search(r'^#define\s+LQR_PPR\s+([0-9.eE+\-]+)',s,re.M)
 out['PPR']=int(round(float(m_ppr.group(1)))) if m_ppr else 400
 m_v461=re.search(r'^#define\s+LQR_MODEL_V461\s+([0-9]+)',s,re.M)
 out['MODEL_V461']=int(m_v461.group(1)) if m_v461 else (1 if out['PPR']==4000 else 0)
 out['sha256']=hashlib.sha256(p.read_bytes()).hexdigest();out['path']=str(p)
 return out
