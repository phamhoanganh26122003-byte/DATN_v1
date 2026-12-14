"""Offline linear-error plant; no serial/hardware; same fixed gains for all modes.
Reference in joint rad. Encoder is derived from counts, never Gaussian by default.
Actuator 0.48ms is exact split-ZOH; this is NOT the nonlinear Simscape LOSS model.
Sensor model: encoder-only (no IMU). Vibration metric uses PSD of e_v in 1-100 Hz.
"""
import numpy as np
from scipy.signal import welch
from .gains import doc_he_so
from .bo_dieu_khien import BoDieuKhien, CHE_DO
from .bu_truoc import bu_truoc_bien_dang
from .mo_hinh import discrete, tcp, bl, kk


def _quantize_hyst(u_cont: np.ndarray, dqstep: np.ndarray, hyst: float = 0.75) -> np.ndarray:
 hold = np.zeros(6, dtype=np.int32)
 uq = np.zeros_like(u_cont, dtype=float)
 for k in range(len(u_cont)):
  tgt = u_cont[k] / dqstep
  ch = np.abs(tgt - hold) > hyst
  if ch.any():
   hold[ch] = np.where(tgt[ch] >= 0.0, np.floor(tgt[ch] + 0.5), np.ceil(tgt[ch] - 0.5)).astype(np.int32)
  uq[k] = hold * dqstep
 return uq


def _psd_ev_metrics(e_v_pd: np.ndarray, fs: float = 1000.0):
 if len(e_v_pd) < 16:
  return np.zeros(6).tolist(), np.zeros(6).tolist()
 nperseg = min(512, len(e_v_pd))
 peaks = np.zeros(6, dtype=float)
 band_rms = np.zeros(6, dtype=float)
 for j in range(6):
  freqs, pxx = welch(e_v_pd[:, j], fs=fs, nperseg=nperseg, detrend='constant')
  mask = (freqs >= 1.0) & (freqs <= 100.0)
  if mask.any():
   fm = freqs[mask]
   pm = pxx[mask]
   peaks[j] = float(fm[int(np.argmax(pm))])
   df = float(freqs[1] - freqs[0]) if len(freqs) > 1 else 1.0
   band_rms[j] = float(np.sqrt(np.sum(pm) * df))
 return peaks.tolist(), band_rms.tolist()


def mo_phong_3_che_do(
 q_ref_t,
 t,
 *,
 gains=None,
 lqr_gains=None,
 seed=None,
 delay_s=.00048,
 mass_scale=1.,
 k_scale=1.,
 but_xuong=None,
 bu_truoc=False,
 use_tau_lqg=True,
 quantize=True,
 motor_disturb_rad=None,
):
 g = gains or doc_he_so()
 q = np.asarray(q_ref_t, float)
 tt = np.asarray(t, float)
 if tt.ndim != 1 or len(tt) < 3 or q.shape != (len(tt), 6) or not np.isfinite(q).all() or not np.isfinite(tt).all() or not (np.diff(tt) > 0).all():
  raise ValueError('q_ref_t must be Nx6 finite joint radians; t strictly increasing seconds')
 ts = round(float(g['TS']), 9)
 grid = tt[0] + np.arange(int(np.floor((tt[-1] - tt[0]) / ts + 1e-7)) + 1) * ts
 qr = np.column_stack([np.interp(grid, tt, q[:, j]) for j in range(6)])
 vr = np.gradient(qr, ts, axis=0)
 ar = np.gradient(vr, ts, axis=0)
 A, Bnew, Bold, E, M, G = discrete(qr[len(qr) // 2], delay_s, mass_scale, ts, k_scale=k_scale)
 n = len(grid)
 qinit = qr[0]
 rel = qr - qinit
 phase = np.array([.13, .57, .29, .81, .44, .66]) if seed is None else np.random.default_rng(seed).uniform(0, 1, 6)
 delta = g['DELTA_ENC'].astype(float)
 dqstep = g['DQ_STEP'].astype(float)
 sg = g['ENC_SIGN'].astype(float)

 if bu_truoc:
  _, du_ff = bu_truoc_bien_dang(qr, grid)
  u_ff_q = _quantize_hyst(du_ff, dqstep, float(g['HYST'])) if quantize else du_ff.copy()
  v_ff = np.gradient(du_ff, ts, axis=0)
  tau_ff = du_ff * np.asarray(kk, dtype=float)
 else:
  du_ff = np.zeros_like(qr)
  u_ff_q = np.zeros_like(qr)
  v_ff = np.zeros_like(qr)
  tau_ff = np.zeros_like(qr)

 if motor_disturb_rad is not None:
  dist = np.asarray(motor_disturb_rad, dtype=float)
  if dist.shape == (6,):
   dist = np.tile(dist, (n, 1))
  elif dist.shape == (len(tt), 6):
   dist = np.column_stack([np.interp(grid, tt, dist[:, j]) for j in range(6)])
  elif dist.shape != (n, 6):
   raise ValueError('motor_disturb_rad must be (6,) or match grid/t length')
 else:
  dist = np.zeros_like(qr)

 forcing = -(ar @ M.T + vr * np.asarray(bl) + rel @ G.T)
 pref = np.array([tcp(v) for v in qr])
 pd = np.ones(n, bool) if but_xuong is None else np.interp(grid, tt, np.asarray(but_xuong, float)) > .5
 out = {}

 for mode, name in CHE_DO.items():
  c = BoDieuKhien(mode, 1 if mode else 0, g, lqr_gains=lqr_gains)
  x = np.zeros(24)
  up = np.zeros(6)
  prev = np.floor(phase)
  counts0 = prev.copy()
  enc = np.zeros((n, 6))
  vel = enc.copy()
  U = enc.copy()
  holds = np.zeros((n, 6), np.int32)
  load = enc.copy()
  X = np.zeros((n, 6, 6), np.float32)
  q_plan = qr + u_ff_q
  v_plan = vr + v_ff
  for k in range(n):
   counts = np.floor((rel[k] + x[:6]) / (delta * sg) + phase)
   yq = (counts - counts0) * delta * sg
   yw = (counts - prev) * delta / ts * sg
   prev = counts
   eq_in = (yq - rel[k]) - u_ff_q[k]
   ew_in = (yw - vr[k]) - v_ff[k]
   tau_k = tau_ff[k] if (use_tau_lqg and bu_truoc) else None
   signal = c.step(eq_in, ew_in, v_plan[k], tau=tau_k)
   u_fb = (signal['xung_bu'] * dqstep if quantize else signal['u'].astype(float)) if mode else np.zeros(6)
   u_tot = u_ff_q[k] + u_fb + dist[k]
   enc[k] = yq + qinit
   vel[k] = yw
   U[k] = signal['u']
   holds[k] = signal['xung_bu']
   load[k] = qr[k] + x[6:12]
   X[k] = signal['x_hat']
   x = A @ x + Bnew @ u_tot + Bold @ up + E @ forcing[k]
   up = u_tot
  actual = np.array([tcp(v) for v in load])
  err_mm = 1000.0 * (actual - pref)
  en = np.linalg.norm(err_mm, axis=1)
  e_q = q_plan - enc
  e_v = v_plan - vel
  if pd.any():
   psd_peak, psd_rms = _psd_ev_metrics(e_v[pd], fs=1.0 / ts)
   metrics = {
    'TCP_RMS_mm': float(np.sqrt(np.mean(en[pd] ** 2))),
    'TCP_max_mm': float(en[pd].max()),
    'e_q_RMS_rad': np.sqrt(np.mean(e_q[pd] ** 2, axis=0)).tolist(),
    'e_q_max_rad': np.max(np.abs(e_q[pd]), axis=0).tolist(),
    'e_v_RMS_rad_s': np.sqrt(np.mean(e_v[pd] ** 2, axis=0)).tolist(),
    'e_v_max_rad_s': np.max(np.abs(e_v[pd]), axis=0).tolist(),
    'e_v_psd_peak_hz': psd_peak,
    'e_v_psd_band_rms': psd_rms,
    'u_RMS_rad': np.sqrt(np.mean(U ** 2, axis=0)).tolist(),
    'extra_STEP_per_s': (np.sum(abs(np.diff(holds, axis=0)), axis=0) / (grid[-1] - grid[0])).tolist(),
   }
  else:
   metrics = {
    'TCP_RMS_mm': None,
    'TCP_max_mm': None,
    'e_q_RMS_rad': None,
    'e_q_max_rad': None,
    'e_v_RMS_rad_s': None,
    'e_v_max_rad_s': None,
    'e_v_psd_peak_hz': None,
    'e_v_psd_band_rms': None,
    'u_RMS_rad': np.sqrt(np.mean(U ** 2, axis=0)).tolist(),
    'extra_STEP_per_s': (np.sum(abs(np.diff(holds, axis=0)), axis=0) / (grid[-1] - grid[0])).tolist(),
   }
  out[name] = {
   't_s': grid.copy(),
   'q_ref': qr.copy(),
   'v_ref': vr.copy(),
   'q_plan': q_plan,
   'v_plan': v_plan,
   'q_enc': enc,
   'v_enc': vel,
   'e_q': e_q,
   'e_v': e_v,
   'q_load_sim': load,
   'x_hat': X,
   'u': U,
   'xung_bu': holds,
   'sai_lech': load - qr,
   'tcp_ref_mm': pref * 1000.0,
   'tcp_mm': actual * 1000.0,
   'tcp_error_mm': err_mm,
   'but_xuong': pd.copy(),
   'mode': mode,
   'ap_dung': int(bool(mode)),
   'metrics': metrics,
   'meta': {
    'model': 'fixed coupled linear-error plant; no backlash/friction/3D contacts; held-correction approximation, not DMA slot scheduler',
    'cam_bien': 'chi_encoder_khong_IMU; rung uoc luong tu PSD(e_v) 1-100 Hz',
    'encoder': '4000 effective x4 count/rev; count-difference noise only',
    'delay_s': delay_s,
    'mass_scale': mass_scale,
    'k_scale': k_scale,
    'bu_truoc': bool(bu_truoc),
    'quantize': bool(quantize),
    'gains_sha256': g['sha256'],
    'lqr_sha256': c.lqr_g['sha256'] if c.lqr_g is not None else None,
   },
  }
 return out
