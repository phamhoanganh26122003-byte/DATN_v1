import ctypes,json
from pathlib import Path
import numpy as np
import pytest
from tich_hop.lqg.bo_dieu_khien import BoDieuKhien
from tich_hop.stm32_link import decode_telem21
PARITY={}
DLL=Path(__file__).resolve().parents[1]/'results/host_build/ctrl_host.dll'
@pytest.fixture
def dll():
 if not DLL.exists():pytest.skip('Build codex_host_wrapper.c shared library first')
 d=ctypes.CDLL(str(DLL));fp=ctypes.POINTER(ctypes.c_float)
 d.host_step.argtypes=[fp,fp,fp,ctypes.c_int,ctypes.c_int,fp];d.host_reset.argtypes=[];d.host_mode.argtypes=[ctypes.c_int]*3;d.host_packet.argtypes=[ctypes.c_uint,ctypes.POINTER(ctypes.c_uint8)];d.host_packet.restype=ctypes.c_uint
 return d
@pytest.mark.parametrize('mode',[0,1,2])
@pytest.mark.parametrize('apply',[0,1])
def test_float32_vector_equals_C(dll,mode,apply):
 dll.host_reset();c=BoDieuKhien(mode,apply);rng=np.random.default_rng(71);ptr=lambda a:a.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
 worst=0.
 for k in range(160):
  q=rng.normal(0,1e-5,6).astype('f');w=rng.normal(0,.001,6).astype('f');v=rng.normal(0,.03,6).astype('f')
  co=np.zeros(48,'f');dll.host_step(ptr(q),ptr(w),ptr(v),mode,apply,ptr(co));p=c.step(q,w,v,apply=apply)
  po=np.r_[p['u'],p['x_hat'].ravel(),p['xung_bu']].astype('f');worst=max(worst,float(np.max(abs(co-po))))
 PARITY[f'{mode}_{apply}']=worst
 (DLL.parents[1]/'codex_c_python_parity.json').write_text(json.dumps(PARITY,indent=2))
 assert worst<=1e-5,worst

def test_C_busy_and_payload(dll):
 assert dll.host_mode(2,1,1)==2;assert dll.host_mode(3,0,0)==1;assert dll.host_mode(2,0,0)==0
 for page,size in [(0,116),(1,92)]:
  buf=(ctypes.c_uint8*116)();assert dll.host_packet(page,buf)==size;r=decode_telem21(bytes(buf[:size]));assert r['seq']==65534 and r['mode']==2 and r['schema']==2
  if page==0:
   assert 'acc_raw' not in r and 'imu_ok' not in r
   assert np.allclose(r['v_ref'],[j*0.02-0.03 for j in range(6)],atol=1e-3)
   assert len(r['e_q'])==6 and len(r['e_v'])==6
