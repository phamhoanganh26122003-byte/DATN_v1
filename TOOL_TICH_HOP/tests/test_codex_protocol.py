import struct
import numpy as np
import pytest
from tich_hop.stm32_link import TelemetryDecoder,TelemetryLog,decode_telem21,set_ctrl_mode_frame,protocol
from tich_hop.lqg.gains import doc_he_so
from tich_hop.lqg.bo_dieu_khien import BoDieuKhien

def packet(page=0):
 n=116 if page==0 else 92;p=bytearray(n);struct.pack_into('<BBHIBBBBII',p,0,page,1,7,123000,2,0,1,0,122000,1000);return p

def test_gains_and_defaults():
 g=doc_he_so();assert g['N'].tolist()==[18,70,100,33,21,1]
 c=BoDieuKhien();result=c.step(np.ones(6),np.ones(6));assert not result['u'].any() and not result['xung_bu'].any()
 c.set_mode(2,0);c.step(np.zeros(6),np.zeros(6));assert not c.u_kf.any()
 before=c.x.copy()
 with pytest.raises(ValueError):c.set_mode(1,1,dang_chay=True)
 np.testing.assert_array_equal(c.x,before)
 c.set_mode(1,1);assert not c.x.any()

def test_frame_crc_fragments_and_log(tmp_path):
 b=set_ctrl_mode_frame(2,0,13);assert protocol.Decoder().feed(b)==[(22,13,b'\x02\x00')]
 p=packet();struct.pack_into('<h',p,104,16384);raw=protocol.frame(21,1,p)
 d=TelemetryDecoder();assert not d.feed(raw[:7]);out=d.feed(raw[7:]);assert out[0]['acc_raw'][0]==16384
 log=TelemetryLog(tmp_path/'run_mock.jsonl');assert log.feed(raw);assert (tmp_path/'run_mock.jsonl').read_text().count('\n')==1
 corrupt=bytearray(raw);corrupt[-1]^=1;d=TelemetryDecoder();assert not d.feed(corrupt);assert d.decoder.crc_errors==1
 assert d.feed(raw)

def test_legacy_and_bad_page():
 p=struct.pack('<IHBB24f6h',100,1,1,0,*([0.0]*24),*([0]*6));out=TelemetryDecoder().feed(protocol.frame(20,1,p));assert out[0]['type']==20 and out[0]['legacy_mode']==1
 p=packet();p[0]=1
 with pytest.raises(ValueError):decode_telem21(p)
 with pytest.raises(ValueError):set_ctrl_mode_frame(3,0)

def test_limits_and_observe():
 g=doc_he_so();c=BoDieuKhien(2,0);up=np.zeros(6)
 for k in range(30):
  o=c.step(np.full(6,1e-4),np.full(6,.01),np.full(6,.1));assert np.all(abs(o['u'])<=g['UMAX']+1e-8);assert np.all(abs(o['u']-up)<=g['RATE']*g['TS']+1e-8);assert not c.u_kf.any();up=o['u']

def test_schema2_no_imu():
 p=packet();p[1]=2;struct.pack_into('<6h',p,104,*[1000,-500,0,0,0,7]);raw=protocol.frame(21,1,p)
 out=TelemetryDecoder().feed(raw)[0];assert out['schema']==2 and 'acc_raw' not in out and 'imu_ok' not in out
 assert out['v_ref'][0]==1.0 and out['v_ref'][1]==-0.5 and len(out['e_q'])==6 and len(out['e_v'])==6
