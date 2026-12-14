"""Read MATLAB-generated header without eval or hand-edited coefficients."""
from pathlib import Path
import ast,re,hashlib
import numpy as np
DEFAULT_HEADER=Path(__file__).resolve().parents[2]/'firmware/ENCODER/Core/Inc/lqg_gains.h'
def doc_he_so(path=None):
 p=Path(path or DEFAULT_HEADER);s=p.read_text(encoding='utf-8-sig');out={}
 for name in ['A','B','C','K','L','UMAX','RATE','DQ_STEP','DELTA_ENC','FF','ENC_SIGN']:
  m=re.search(r'\bLQG_'+name+r'\s*(?:\[\d+\])+\s*=\s*(\{.*?\})\s*;',s,re.S)
  if m is None:raise ValueError('Missing gain '+name)
  out[name]=np.asarray(ast.literal_eval(m.group(1).replace('{','[').replace('}',']')),dtype=np.float32)
 for name in ['TS','HYST','FF_EPS','FF_ON']:
  m=re.search(r'^#define\s+LQG_'+name+r'\s+([0-9.eE+\-]+)',s,re.M)
  if not m:raise ValueError('Missing constant '+name)
  out[name]=np.float32(m.group(1))
 out['N']=np.rint(2*np.pi/(400*out['DQ_STEP'].astype(np.float64))).astype(int)
 out['sha256']=hashlib.sha256(p.read_bytes()).hexdigest();out['path']=str(p)
 shapes={'A':(6,6,6),'B':(6,6),'C':(6,2,6),'K':(6,6),'L':(6,6,2)}
 for key,shape in shapes.items():
  if out[key].shape!=shape or not np.isfinite(out[key]).all():raise ValueError('Invalid '+key)
 return out
