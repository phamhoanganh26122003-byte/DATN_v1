"""Pure protocol extension. Does not import serial or open a port."""
from pathlib import Path
import importlib.util,json,struct
_PROTO=Path(__file__).resolve().parents[2]/'giao_dien_dieu_khien_stm32/modules/protocol.py'
spec=importlib.util.spec_from_file_location('_datn_protocol_readonly',_PROTO);protocol=importlib.util.module_from_spec(spec);spec.loader.exec_module(protocol)
SET_CTRL_MODE=22;TELEM_CTRL=21;APP_VERSION_MIN=462
CHE_DO={0:'KHONG',1:'LQR',2:'LQG'}
def set_ctrl_mode_frame(mode=0,ap_dung=0,seq=0):
 if mode not in CHE_DO or ap_dung not in (0,1):raise ValueError('Invalid mode/apply')
 return protocol.frame(SET_CTRL_MODE,seq,bytes([mode,ap_dung]))
def decode_telem21(payload,gains=None):
 if len(payload) not in (92,116):raise ValueError('Invalid type21 payload length')
 page,schema,seq,t_us,mode,apply,imu_ok,flags,imu_t_us,isr_cycles=struct.unpack_from('<BBHIBBBBII',payload)
 if schema not in (1,2) or page not in (0,1) or mode not in CHE_DO or apply not in (0,1):raise ValueError('Unsupported telemetry schema')
 if (page==0 and len(payload)!=116) or (page==1 and len(payload)!=92):raise ValueError('Page/length mismatch')
 out={'type':21,'schema':schema,'page':page,'seq':seq,'t_us':t_us,'mode':mode,'ap_dung':apply,'isr_max_cycles':isr_cycles,'flags':flags,'quantization_saturated':bool(flags&1),'sample_dropped':bool(flags&2)}
 if page==0:
  if gains is None:
   from .lqg.gains import doc_he_so
   gains=doc_he_so()
  ref=struct.unpack_from('<6i',payload,20);enc=struct.unpack_from('<6i',payload,44)
  out.update(q_ref_steps=list(ref),q_enc_counts=list(enc),q_ref=[v*float(gains['DQ_STEP'][j]) for j,v in enumerate(ref)],q_enc=[v*float(gains['DELTA_ENC'][j])*int(gains['ENC_SIGN'][j]) for j,v in enumerate(enc)],v_enc=[v*.001 for v in struct.unpack_from('<6h',payload,68)],u=[v*.000001 for v in struct.unpack_from('<6h',payload,80)],xung_bu=list(struct.unpack_from('<6h',payload,92)))
  if schema==2:out['v_ref']=[v*.001 for v in struct.unpack_from('<6h',payload,104)]
  else:out.update(imu_ok=bool(imu_ok),imu_t_us=imu_t_us,acc_raw=list(struct.unpack_from('<3h',payload,104)),gyro_raw=list(struct.unpack_from('<3h',payload,110)),acc_g_per_lsb=1/16384,gyro_dps_per_lsb=1/131)
  if 'v_ref' in out:out['e_q']=[a-b for a,b in zip(out['q_ref'],out['q_enc'])];out['e_v']=[a-b for a,b in zip(out['v_ref'],out['v_enc'])]
 else:
  vals=struct.unpack_from('<36h',payload,20);scales=[1e-5,1e-5,1e-3,1e-3,.1,1e-6];out['x_hat']=[[vals[j*6+a]*scales[a] for a in range(6)] for j in range(6)]
 return out
def decode_telem20(payload):
 if len(payload)!=116:raise ValueError('Invalid legacy payload')
 t,tick,legacy_mode,drop=struct.unpack_from('<IHBB',payload);values=struct.unpack_from('<24f6h',payload,8)
 return {'type':20,'t_ms':t,'tick':tick,'legacy_mode':legacy_mode,'drop':drop,'yq':list(values[:6]),'xq':list(values[6:12]),'yw':list(values[12:18]),'u':list(values[18:24]),'xung_bu':list(values[24:])}
class TelemetryDecoder:
 def __init__(self,gains=None):self.decoder=protocol.Decoder();self.gains=gains
 def feed(self,data):
  out=[]
  for kind,seq,payload in self.decoder.feed(data):
   if kind==21:item=decode_telem21(payload,self.gains)
   elif kind==20:item=decode_telem20(payload)
   else:item={'type':kind,'wire_seq':seq,'payload_hex':payload.hex()}
   item['wire_seq']=seq;item['raw_payload_hex']=payload.hex();out.append(item)
  return out
class TelemetryLog:
 def __init__(self,path,gains=None):self.path=Path(path);self.decoder=TelemetryDecoder(gains)
 def feed(self,data):
  records=self.decoder.feed(data)
  with self.path.open('a',encoding='utf-8') as f:
   for record in records:f.write(json.dumps(record,ensure_ascii=False,allow_nan=False)+'\n')
  return records
