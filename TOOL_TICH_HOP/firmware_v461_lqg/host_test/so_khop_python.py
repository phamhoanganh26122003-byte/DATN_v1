"""So khop ctrl_runtime_v461.h (C, host) voi tich_hop/lqg/bo_dieu_khien.py (Python float32)."""
import sys, subprocess, json, numpy as np
from pathlib import Path
ROOT = Path(sys.argv[1]); sys.path.insert(0, str(ROOT))
from tich_hop.lqg.gains import doc_he_so, doc_he_so_lqr
from tich_hop.lqg.bo_dieu_khien import BoDieuKhien
g = doc_he_so(ROOT/'results/lqg_gains_v461.h'); lg = doc_he_so_lqr(ROOT/'results/lqr_gains_v461.h')
exe = Path(__file__).with_name('ctrl_host')
rng = np.random.default_rng(461); out = []
N = 20000
for mode in (0, 1, 2):
    for apply in (0, 1):
        for amp_steps in (0.5, 3.0, 20.0):
            dq = g['DQ_STEP'].astype(np.float64)
            t = np.arange(N) * 1e-3
            yq = (amp_steps*dq*np.sin(2*np.pi*np.array([1.3,2.1,0.7,3.3,5.0,0.9])*t[:,None])
                  + rng.normal(0, 0.3, (N,6))*dq).astype(np.float32)
            yq = (np.round(yq/dq)*dq).astype(np.float32)  # luong tu encoder
            yw = (np.gradient(yq.astype(np.float64), 1e-3, axis=0)).astype(np.float32)
            c = BoDieuKhien(mode=mode, ap_dung=apply, gains=g, lqr_gains=lg)
            up = np.zeros((N,6), np.float32); hp = np.zeros((N,6), np.int32)
            for k in range(N):
                r = c.step(yq[k], yw[k]); up[k] = r['u']; hp[k] = r['xung_bu']
            buf = np.concatenate([yq, yw], axis=1).astype(np.float32).tobytes()
            res = subprocess.run([str(exe), str(N), str(mode), str(apply)], input=buf, capture_output=True, check=True).stdout
            arr = np.frombuffer(res, dtype=np.uint8).reshape(N, 48)
            uc = arr[:, :24].copy().view(np.float32); hc = arr[:, 24:].copy().view(np.int32)
            out.append(dict(mode=mode, apply=apply, amp_steps=amp_steps, max_du=float(np.abs(uc-up).max()),
                            hold_mismatch=int((hc != hp).sum()), xung_bu_tong=int(np.abs(np.diff(hc, axis=0)).sum())))
            print(out[-1], flush=True)
ok = all(r['max_du'] <= 1e-5 and r['hold_mismatch'] == 0 for r in out)
json.dump(dict(ok=ok, N=N, ca=out), open(Path(__file__).with_name('ket_qua_so_khop.json'), 'w'), indent=1)
print('OK' if ok else 'FAIL')
