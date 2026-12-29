"""Pure protocol extension. Does not import serial or open a port."""
from pathlib import Path
import importlib.util,json,struct
# C33 (21/12/2026): khung UART tu chua (SOF A5 5A | loai | seq | do dai u16 | du lieu | CRC16-CCITT), giong firmware
# 4_stm32 va nguon_v461/python/modules/protocol.py; khong con nap giao_dien_dieu_khien_stm32 (ban v460 cu).
class _GiaoThuc:
 SOF=b'\xa5\x5a'
 @staticmethod
 def crc16(d):
  c=0xFFFF
  for b in d:
   c^=b<<8
   for _ in range(8):c=((c<<1)^0x1021)&0xFFFF if c&0x8000 else (c<<1)&0xFFFF
  return c
 @staticmethod
 def frame(kind,seq,payload=b''):
  body=bytes([kind&0xFF,seq&0xFF,len(payload)&0xFF,(len(payload)>>8)&0xFF])+bytes(payload);c=_GiaoThuc.crc16(body)
  return _GiaoThuc.SOF+body+bytes([c&0xFF,c>>8])
 class Decoder:
  def __init__(self):self.buf=bytearray();self.crc_errors=0;self.bad=0
  def feed(self,chunk,*,final=False):
   b=self.buf;b.extend(chunk);out=[];i=0;n=len(b)
   while True:
    p=b.find(_GiaoThuc.SOF,i)
    if p<0:
     k=n-1 if n and b[n-1]==0xA5 else n;self.bad+=k-i;i=k;break
    self.bad+=p-i;i=p
    if n-p<6:break
    sz=b[p+4]|(b[p+5]<<8)
    if sz>4096:self.bad+=1;i=p+1;continue
    if n-p<8+sz:break
    fr=bytes(b[p:p+8+sz])
    if _GiaoThuc.crc16(fr[2:6+sz])!=(fr[6+sz]|(fr[7+sz]<<8)):self.crc_errors+=1;i=p+1;continue
    out.append((fr[2],fr[3],fr[6:6+sz]));i=p+8+sz
   del b[:i]
   if final and b:self.bad+=len(b);b.clear()
   return out
protocol=_GiaoThuc
SET_CTRL_MODE=22;TELEM_CTRL=21;APP_VERSION_MIN=462
ROBOT_CTRL_MODE=0x30
ROBOT_CTRL_STATUS=0x31
ROBOT_CTRL_STATUS_REPLY=0x96
ROBOT_CTRL_STATUS_LEN=70
ROBOT_CTRL_STATUS_LEN_V17=86
ROBOT_CTRL_STATUS_LENS=(ROBOT_CTRL_STATUS_LEN,ROBOT_CTRL_STATUS_LEN_V17)
CTRL_STATUS_V461_STRUCT=struct.Struct('<BBII6f6h6f')
CTRL_STATUS_V461_EXT_STRUCT=struct.Struct('<BB6hBB')
CTRL_FLAG_COMMLOSS_DECEL_ACTIVE=0x01
CTRL_FLAG_CLOSED_LOOP_TRIPPED=0x02
CTRL_FLAG_RESIDUAL_COMP=0x04
CTRL_FLAG_IWDG_ENABLED=0x08
CTRL_FLAG_IMAGE_B=0x10
CTRL_FLAG_ALARM_STOP_ENABLED=0x20
CTRL_FLAG_COMMLOSS_DECEL_ENABLED=0x40
CTRL_DWT_MHZ=550.0
CHE_DO={0:'KHONG',1:'LQR',2:'LQG',3:'LQG_GHEP',4:'LQG_NHIN_TRUOC'}  # 3: LQG ghep 6 khop (firmware LQGG, 20/12)
def set_ctrl_mode_frame(mode=0,ap_dung=0,seq=0):
 if mode not in CHE_DO or ap_dung not in (0,1):raise ValueError('Invalid mode/apply')
 return protocol.frame(SET_CTRL_MODE,seq,bytes([mode,ap_dung]))
def ctrl_mode_v461_frame(mode=0,ap_dung=0,seq=0,*,cho_phep_ap_dung=False):
 if mode not in CHE_DO or ap_dung not in (0,1):raise ValueError('Invalid mode/apply')
 if int(ap_dung)!=0:
  if not cho_phep_ap_dung:
   raise ValueError('Firmware chi cho phep che do quan sat (apply=0); apply=1 bi chan cho den khi firmware bao anh B')
  if int(mode)==0:
   raise ValueError('Khong the bat apply=1 voi mode=0 (KHONG)')
 return protocol.frame(ROBOT_CTRL_MODE,int(seq)&0xFF,bytes([int(mode),int(ap_dung)]))
def ctrl_status_v461_frame(seq=0):
 return protocol.frame(ROBOT_CTRL_STATUS,int(seq)&0xFF,b'')
def encode_ctrl_status_v461_payload(mode,ap_dung,tick,max_cycles,u,hold,e_q,*,alarm_trip_mask=None,flags=None,bu_da_phat=None,commloss_events=None,ext86=False):
 if mode not in CHE_DO or ap_dung not in (0,1):raise ValueError('Invalid mode/apply')
 u_f=[float(x) for x in u];h_i=[max(-32768,min(32767,int(x))) for x in hold];e_f=[float(x) for x in e_q]
 if len(u_f)!=6 or len(h_i)!=6 or len(e_f)!=6:raise ValueError('u/hold/e_q phai du 6 phan tu')
 base=CTRL_STATUS_V461_STRUCT.pack(int(mode),int(ap_dung),int(tick)&0xFFFFFFFF,int(max_cycles)&0xFFFFFFFF,*u_f,*h_i,*e_f)
 if not ext86 and alarm_trip_mask is None and flags is None and bu_da_phat is None and commloss_events is None:
  return base
 taken=[0]*6 if bu_da_phat is None else [max(-32768,min(32767,int(x))) for x in bu_da_phat]
 if len(taken)!=6:raise ValueError('bu_da_phat phai du 6 phan tu')
 atm=0 if alarm_trip_mask is None else (int(alarm_trip_mask)&0xFF)
 flg=0 if flags is None else (int(flags)&0xFF)
 cle=0 if commloss_events is None else (int(commloss_events)&0xFF)
 return base+CTRL_STATUS_V461_EXT_STRUCT.pack(atm,flg,*taken,cle,0)
def ctrl_status_reply_v461_frame(mode,ap_dung,tick,max_cycles,u,hold,e_q,seq=0,*,alarm_trip_mask=None,flags=None,bu_da_phat=None,commloss_events=None,ext86=False):
 return protocol.frame(ROBOT_CTRL_STATUS_REPLY,int(seq)&0xFF,encode_ctrl_status_v461_payload(mode,ap_dung,tick,max_cycles,u,hold,e_q,alarm_trip_mask=alarm_trip_mask,flags=flags,bu_da_phat=bu_da_phat,commloss_events=commloss_events,ext86=ext86))
def decode_ctrl_status_v461(payload):
 plen=len(payload)
 if plen not in ROBOT_CTRL_STATUS_LENS:raise ValueError('Invalid 0x96 payload length')
 vals=CTRL_STATUS_V461_STRUCT.unpack_from(payload,0)
 mode,apply,tick,max_cycles=int(vals[0]),int(vals[1]),int(vals[2]),int(vals[3])
 if mode not in CHE_DO or apply not in (0,1):raise ValueError('Unsupported 0x96 mode/apply')
 u=list(vals[4:10]);hold=list(vals[10:16]);e_q=list(vals[16:22])
 has_ext=plen==ROBOT_CTRL_STATUS_LEN_V17
 if has_ext:
  ev=CTRL_STATUS_V461_EXT_STRUCT.unpack_from(payload,ROBOT_CTRL_STATUS_LEN)
  alarm_trip_mask=int(ev[0]);flags=int(ev[1]);bu_da_phat=list(ev[2:8]);commloss_events=int(ev[8])
 else:
  alarm_trip_mask=0;flags=0;bu_da_phat=[0]*6;commloss_events=0
 return {
  'type':ROBOT_CTRL_STATUS_REPLY,'payload_len':plen,'has_safety_ext':has_ext,
  'mode':mode,'mode_name':CHE_DO[mode],'apply':apply,'ap_dung':apply,
  'tick':tick,'max_cycles':max_cycles,'max_us':float(max_cycles)/CTRL_DWT_MHZ,
  'u':u,'hold':hold,'e_q':e_q,
  'alarm_trip_mask':alarm_trip_mask,'flags':flags,'bu_da_phat':bu_da_phat,'commloss_events':commloss_events,
  'commloss_decel_active':bool(flags&CTRL_FLAG_COMMLOSS_DECEL_ACTIVE),
  'closed_loop_tripped':bool(flags&CTRL_FLAG_CLOSED_LOOP_TRIPPED),
  'residual_comp':bool(flags&CTRL_FLAG_RESIDUAL_COMP),
  'iwdg_enabled':bool(flags&CTRL_FLAG_IWDG_ENABLED),
  'image_b':bool(flags&CTRL_FLAG_IMAGE_B),
  'alarm_stop_enabled':bool(flags&CTRL_FLAG_ALARM_STOP_ENABLED),
  'commloss_decel_enabled':bool(flags&CTRL_FLAG_COMMLOSS_DECEL_ENABLED),
  'lqr_bo_qua_encoder':bool(has_ext and int(ev[9])&1),  # C49: firmware khong ngat LQR theo encoder
  'co_c78':bool(has_ext and int(ev[9])&2),  # C78: da sua loi giat 25 Hz
  'co_c83':bool(has_ext and int(ev[9])&4),  # C83: che do 4 la LQG (LQR nhin truoc trong quy dao + Kalman tren STM32)
 }
def decode_ctrl_status_v461_frame(raw):
 dec=protocol.Decoder();frames=dec.feed(raw,final=True)
 if dec.crc_errors!=0 or len(frames)!=1 or frames[0][0]!=ROBOT_CTRL_STATUS_REPLY:
  raise ValueError('Khong giai ma duoc khung 0x96 hop le')
 kind,seq,payload=frames[0];out=decode_ctrl_status_v461(payload);out['wire_seq']=seq;return out
def decode_telem21(payload,gains=None):
 if len(payload) not in (92,116):raise ValueError('Invalid type21 payload length')
 page,schema,seq,t_us,mode,apply,imu_ok,flags,imu_t_us,isr_cycles=struct.unpack_from('<BBHIBBBBII',payload)
 if schema not in (1,2) or page not in (0,1) or mode not in CHE_DO or apply not in (0,1):raise ValueError('Unsupported telemetry schema')
 if (page==0 and len(payload)!=116) or (page==1 and len(payload)!=92):raise ValueError('Page/length mismatch')
 out={'type':21,'schema':schema,'page':page,'seq':seq,'t_us':t_us,'mode':mode,'ap_dung':apply,'isr_max_cycles':isr_cycles,'flags':flags,'quantization_saturated':bool(flags&1),'sample_dropped':bool(flags&2)}
 if page==0:
  if gains is None:
   from ..d_lqr_lqg.gains import doc_he_so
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
   elif kind==ROBOT_CTRL_STATUS_REPLY:item=decode_ctrl_status_v461(payload)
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
