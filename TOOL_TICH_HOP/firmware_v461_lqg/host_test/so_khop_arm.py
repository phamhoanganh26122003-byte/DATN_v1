"""So khop ban bien dich ARM (qemu-arm, FPU VFP hard-float, khong FMA) voi ban x86 cua cung ctrl_runtime_v461.h.
Ban x86 da khop Python bo_dieu_khien.py (ket_qua_so_khop.json) -> ARM khop bac cau."""
import subprocess, json, sys, numpy as np
from pathlib import Path
H = Path(__file__).parent
dq = np.array([8.726646259971647e-05,2.243994752564138e-05,1.5707963267948964e-05,4.759988869075444e-05,7.479982508547126e-05,0.0015707963267948967])
rng = np.random.default_rng(15); N = 50000; out = []
for mode in (0,1,2):
  for amp in (0.5, 3.0, 20.0, 200.0):
    t = np.arange(N)*1e-3
    yq = amp*dq*np.sin(2*np.pi*np.array([1.3,2.1,0.7,3.3,5.0,0.9])*t[:,None]) + rng.normal(0,0.3,(N,6))*dq
    yq = (np.round(yq/dq)*dq).astype(np.float32)
    yw = np.gradient(yq.astype(np.float64),1e-3,axis=0).astype(np.float32)
    buf = np.concatenate([yq,yw],axis=1).astype(np.float32).tobytes()
    r = {}
    for tag, cmd in (('x86',[str(H/'ctrl_host')]),('arm',['qemu-arm',str(H/'ctrl_host_arm')])):
      r[tag] = subprocess.run(cmd+[str(N),str(mode),'0'], input=buf, capture_output=True, check=True).stdout
    a = np.frombuffer(r['x86'],np.uint8).reshape(N,48); b = np.frombuffer(r['arm'],np.uint8).reshape(N,48)
    out.append(dict(mode=mode, amp_steps=amp, bit_exact=bool((a==b).all()),
      max_du=float(np.abs(a[:,:24].copy().view(np.float32)-b[:,:24].copy().view(np.float32)).max()),
      hold_mismatch=int((a[:,24:].copy().view(np.int32)!=b[:,24:].copy().view(np.int32)).sum())))
    print(out[-1], flush=True)
ok = all(o['max_du']<=1e-5 and o['hold_mismatch']==0 for o in out)
json.dump(dict(ok=ok,N=N,ca=out), open(H/'ket_qua_so_khop_arm.json','w'), indent=1); print('OK' if ok else 'FAIL')
