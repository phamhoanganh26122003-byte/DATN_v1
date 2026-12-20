"""Bù trước v461 ngoại tuyến. Góc rad, vận tốc rad/s, thời gian s."""
import csv
import hashlib
import json
from pathlib import Path
from uuid import uuid4

import numpy as np

from .bu_truoc_hoc import hoc_bu_truoc, ap_vao_quy_dao

CACHE = Path(__file__).resolve().parents[2] / ".cache_chu" / "ilc"


def doc_log_encoder(path, t):
    """CSV telemetry trang 0, t_us/t_ms/t_s, q_enc_1..6, v_enc_1..6."""
    with open(path, encoding="utf-8-sig", newline="") as f:
        rows = csv.DictReader(f)
        names = rows.fieldnames or []
        stamp = next((k for k in ("t_us", "t_ms", "t_s") if k in names), None)
        if not stamp:
            raise ValueError("Cần t_us, t_ms hoặc t_s")
        data = []
        for row in rows:
            if int(row.get("page", 0)) != 0:
                continue
            if int(row.get("mode", 0)) or int(row.get("ap_dung", 0)):
                raise ValueError("Cần log KHÔNG bù, mode=0, ap_dung=0")
            vec = []
            for k in ("q_enc", "v_enc"):
                if k in names:
                    v = json.loads(row[k])
                else:
                    v = [row.get(f"{k}_{j}", row.get(f"{k}{j}")) for j in range(1, 7)]
                if len(v) != 6 or None in v:
                    raise ValueError("Cần q_enc_1..6 (rad), v_enc_1..6 (rad/s)")
                vec.extend(map(float, v))
            data.append([float(row[stamp]), *vec])
    a = np.asarray(data)
    if len(a)<2 or not np.isfinite(a).all() or np.any(np.diff(a[:,0])<=0):
        raise ValueError("Log thiếu mẫu, thời gian không tăng hoặc có NaN/Inf")
    ts = (a[:,0]-a[0,0])*{"t_us":1e-6,"t_ms":1e-3,"t_s":1}[stamp]
    grid = np.arange(int(np.floor((t[-1]-t[0])*1000+1e-7))+1)*.001
    if ts[-1]+1e-9 < grid[-1]:
        raise ValueError("Log ngắn hơn quỹ đạo. Cắt log từ đầu pha viết.")
    y = np.column_stack([np.interp(grid, ts, col) for col in a[:,1:].T])
    return y[:,:6], y[:,6:]


def hoc_cache(q, t, gains, lqr, *, mass_scale=1., k_scale=1., **kw):
    params = dict(kw, mass_scale=mass_scale, k_scale=k_scale, dt_lenh=.01)
    sha = hashlib.sha256(b"v461-ilc-10ms-v1")
    def update(x):
        if isinstance(x, dict):
            for k in sorted(x):
                update(k)
                update(x[k])
        elif isinstance(x, (np.ndarray, tuple, list)):
            arr = np.ascontiguousarray(x)
            sha.update(str((arr.shape, arr.dtype)).encode())
            sha.update(arr.tobytes())
        else:
            sha.update(repr(x).encode()+b"\0")
    for value in (q,t,gains,lqr,params):
        update(value)
    for name in ("mo_phong.py", "bu_truoc_hoc.py"):
        sha.update(Path(__file__).with_name(name).read_bytes())
    key = sha.hexdigest()
    CACHE.mkdir(parents=True,exist_ok=True)
    path = CACHE / (key+".npz")
    if path.exists():
        with np.load(path,allow_pickle=False) as f:
            d, info = f["d"], json.loads(str(f["info"]))
            if (info["sha"] != key or d.ndim != 2 or d.shape[1]!=6 or
                    not np.isfinite(d).all() or info["d_sha"]!=hashlib.sha256(d.tobytes()).hexdigest()):
                raise ValueError("Cache ILC sai dữ liệu")
            return d, dict(info, cache_hit=True)
    d,info = hoc_bu_truoc(q,t,gains,lqr,**params)
    if not np.isfinite(d).all():
        raise ValueError("Bù ILC không hữu hạn")
    info.update(sha=key, d_sha=hashlib.sha256(d.tobytes()).hexdigest(),
                mass_scale=mass_scale, k_scale=k_scale, cache_hit=False)
    tmp = CACHE / (uuid4().hex+".npz")
    np.savez(tmp,d=d,info=json.dumps(info))
    tmp.replace(path)
    return d,info


def luoi_lenh(points, d):
    """Giữ mốc cuối kể cả khi đoạn cuối ngắn hơn 10 ms."""
    t = points[:,0]
    tc = t[0]+np.arange(int(np.floor((t[-1]-t[0])/.01+1e-8))+1)*.01
    if t[-1]-tc[-1]>1e-10:
        tc = np.append(tc,t[-1])
    tc[-1] = t[-1]
    ref = np.column_stack([tc]+[np.interp(tc,t,col) for col in points[:,1:7].T])
    cmd = ref.copy()
    cmd[:,1:] = np.degrees(ap_vao_quy_dao(np.radians(ref[:,1:]),tc,d))
    return ref,cmd


def rung_15(h):
    """RMS vectơ sai số TCP >15 Hz, FFT trên toàn pha, chỉ tính RMS lúc viết."""
    e = h["tcp_error_mm"]
    spec = np.fft.rfft(e,axis=0)
    spec[np.fft.rfftfreq(len(e),.001)<=15] = 0
    high = np.fft.irfft(spec,n=len(e),axis=0)
    pd = np.asarray(h["but_xuong"],bool)
    return float(np.sqrt(np.mean(np.sum(high[pd]**2,axis=1)))) if pd.any() else None
