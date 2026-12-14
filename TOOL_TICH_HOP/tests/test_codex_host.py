import ctypes,json
from pathlib import Path
import numpy as np
import pytest
from tich_hop.lqg.bo_dieu_khien import BoDieuKhien
from tich_hop.lqg.gains import DEFAULT_LQG_V2_HEADER, doc_he_so
from tich_hop.stm32_link import decode_telem21
PARITY={}
HOST_DIR=Path(__file__).resolve().parents[1]/'results/host_build'
DLL=HOST_DIR/'ctrl_host.dll'
DLL_V2=HOST_DIR/'ctrl_host_v2.dll'

def _load_dll(path):
 if not path.exists():pytest.skip(f'Build {path.name} from codex_host_wrapper.c first')
 d=ctypes.CDLL(str(path));fp=ctypes.POINTER(ctypes.c_float)
 d.host_step.argtypes=[fp,fp,fp,ctypes.c_int,ctypes.c_int,fp]
 d.host_step_tau.argtypes=[fp,fp,fp,fp,ctypes.c_int,ctypes.c_int,fp]
 d.host_reset.argtypes=[];d.host_mode.argtypes=[ctypes.c_int]*3
 d.host_packet.argtypes=[ctypes.c_uint,ctypes.POINTER(ctypes.c_uint8)];d.host_packet.restype=ctypes.c_uint
 return d

@pytest.fixture
def dll():
 return _load_dll(DLL)

@pytest.fixture
def dll_v2():
 return _load_dll(DLL_V2)

@pytest.mark.parametrize('mode',[0,1,2])
@pytest.mark.parametrize('apply',[0,1])
def test_float32_vector_equals_C(dll,mode,apply):
 dll.host_reset();c=BoDieuKhien(mode,apply);rng=np.random.default_rng(71);ptr=lambda a:a.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
 worst=0.
 for k in range(160):
  scale=2e-3 if (mode==1 and k>=80) else 1e-5
  w_scale=.005 if mode==1 else .001
  q=rng.normal(0,scale,6).astype('f');w=rng.normal(0,w_scale,6).astype('f');v=rng.normal(0,.03,6).astype('f')
  co=np.zeros(48,'f');dll.host_step(ptr(q),ptr(w),ptr(v),mode,apply,ptr(co));p=c.step(q,w,v,apply=apply)
  po=np.r_[p['u'],p['x_hat'].ravel(),p['xung_bu']].astype('f');worst=max(worst,float(np.max(abs(co-po))))
 PARITY[f'v1_{mode}_{apply}']=worst
 (HOST_DIR.parent/'codex_c_python_parity.json').write_text(json.dumps(PARITY,indent=2))
 assert worst<=1e-5,worst

@pytest.mark.parametrize('mode',[0,1,2])
@pytest.mark.parametrize('apply',[0,1])
def test_float32_vector_equals_C_v2(dll_v2,mode,apply):
 dll_v2.host_reset();c=BoDieuKhien(mode,apply,gains=doc_he_so(DEFAULT_LQG_V2_HEADER))
 rng=np.random.default_rng(93);ptr=lambda a:a.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
 worst=0.
 for k in range(160):
  scale=2e-3 if (mode==1 and k>=80) else 1e-5
  w_scale=.005 if mode==1 else .001
  q=rng.normal(0,scale,6).astype('f');w=rng.normal(0,w_scale,6).astype('f');v=rng.normal(0,.03,6).astype('f');tau=rng.normal(0,1.5,6).astype('f')
  co=np.zeros(48,'f');dll_v2.host_step_tau(ptr(q),ptr(w),ptr(v),ptr(tau),mode,apply,ptr(co));p=c.step(q,w,v,apply=apply,tau=tau)
  po=np.r_[p['u'],p['x_hat'].ravel(),p['xung_bu']].astype('f');worst=max(worst,float(np.max(abs(co-po))))
 PARITY[f'v2_{mode}_{apply}']=worst
 (HOST_DIR.parent/'codex_c_python_parity.json').write_text(json.dumps(PARITY,indent=2))
 assert worst<=1e-5,worst

def test_C_busy_and_payload(dll):
 assert dll.host_mode(2,1,1)==2;assert dll.host_mode(3,0,0)==1;assert dll.host_mode(2,0,0)==0
 for page,size in [(0,116),(1,92)]:
  buf=(ctypes.c_uint8*116)();assert dll.host_packet(page,buf)==size;r=decode_telem21(bytes(buf[:size]));assert r['seq']==65534 and r['mode']==2 and r['schema']==2
  if page==0:
   assert 'acc_raw' not in r and 'imu_ok' not in r
   assert np.allclose(r['v_ref'],[j*0.02-0.03 for j in range(6)],atol=1e-3)
   assert len(r['e_q'])==6 and len(r['e_v'])==6
