"""Offline linear-error plant; no serial/hardware; same fixed gains for all modes.
Reference in joint rad. Encoder is derived from counts, never Gaussian by default.
Actuator 0.48ms is exact split-ZOH; this is NOT the nonlinear Simscape LOSS model.
Sensor model: encoder-only (no IMU). Vibration metric uses PSD of e_v in 1-100 Hz.
"""
import ctypes
import hashlib
import math
from pathlib import Path
import numpy as np
from scipy.signal import welch
from .gains import (
 DEFAULT_LQG_V461_HEADER,
 DEFAULT_LQR_V461_HEADER,
 doc_he_so,
)
from .bo_dieu_khien import BoDieuKhien, CHE_DO
from .mo_hinh import (
 bl,
 bl_v461,
 discrete,
 discrete_v461,
 friction_v461,
 kk,
 kk_v461,
 mg_v461,
 tcp_batch,
 tcp_batch_v461,
)

_HOST_DIR = Path(__file__).resolve().parents[2] / 'ket_qua' / 'host_build'
_SRC_C_PATH = Path(__file__).resolve().with_name('_sim_fast.c')
_SIM_DLL_CACHE = {}

ANH_B_CAP_BUOC_MS = (2, 4, 5, 4, 4, 1)
ANH_B_ERR_TRIP_BUOC = (325, 941, 1323, 554, 371, 65)
ANH_B_TOTAL_MAX_BUOC = (140, 448, 640, 255, 163, 10)
ANH_B_DWELL_CUOI_S = 0.3
V461_SAFE_MOTOR_RPS_45V = (4.5, 11.7, 13.9, 11.9, 11.7, 1.5)


def _llround_c(val: float) -> int:
 if val >= 0.0:
  return int(np.floor(val + 0.5))
 return int(np.ceil(val - 0.5))


def _get_sim_dll(g: dict, lqr_gains):
 if lqr_gains is False:
  return None
 src_mtime = _SRC_C_PATH.stat().st_mtime if _SRC_C_PATH.exists() else 0.0
 v461_sha = hashlib.sha256(DEFAULT_LQG_V461_HEADER.read_bytes()).hexdigest() if DEFAULT_LQG_V461_HEADER.exists() else None
 if v461_sha is None or g.get('sha256') != v461_sha or not DEFAULT_LQR_V461_HEADER.exists():
  return None
 if lqr_gains is not None and lqr_gains.get('sha256') != hashlib.sha256(DEFAULT_LQR_V461_HEADER.read_bytes()).hexdigest():
  return None
 dll_path = _HOST_DIR / 'sim_fast_v461.dll'
 hdr_mtime = max(src_mtime, DEFAULT_LQG_V461_HEADER.stat().st_mtime, DEFAULT_LQR_V461_HEADER.stat().st_mtime)
 if not dll_path.exists() or dll_path.stat().st_mtime < hdr_mtime:
  return None
 key = (str(dll_path), dll_path.stat().st_mtime)
 if key not in _SIM_DLL_CACHE:
  try:
   d = ctypes.CDLL(str(dll_path))
  except OSError:   # C31: may khac (khong phai Windows x64) -> dung duong Python
   return None
  ci, cd, cp = ctypes.c_int, ctypes.c_double, ctypes.c_void_p
  d.sim_run_mode.argtypes = [
   ci, ci, ci, ci, ci, ci, ci, ci, cd,
   cp, cp, cp, cp, cp, cp, cp, cp, cp, cp, cp, cp, cp,
   cp, cp, cp, cp, cp,
   cp, cp, cp, cp, cp, cp,
   cp, cp, cp, cp, cp, cp, cp, cp,
  ]
  d.sim_run_mode.restype = None
  if hasattr(d, 'sim_run_mode_vibuoc'):
   d.sim_run_mode_vibuoc.argtypes = d.sim_run_mode.argtypes + [cp]
   d.sim_run_mode_vibuoc.restype = None
  if hasattr(d, 'sim_run_mode_anh_b'):
   d.sim_run_mode_anh_b.argtypes = d.sim_run_mode.argtypes + [
    cp, ci, cd, cp, cp, cp, cp, cp, cp, cp, cp, cp,
   ]
   d.sim_run_mode_anh_b.restype = None
  _SIM_DLL_CACHE[key] = d
 return _SIM_DLL_CACHE[key]


def _quantize_hyst(u_cont: np.ndarray, dqstep: np.ndarray, hyst: float = 0.75) -> np.ndarray:
 dq_l = np.asarray(dqstep, dtype=np.float64).tolist()
 tgts = (np.asarray(u_cont, dtype=np.float64) / np.asarray(dqstep, dtype=np.float64)[None, :]).tolist()
 h0 = h1 = h2 = h3 = h4 = h5 = 0
 d0, d1, d2, d3, d4, d5 = dq_l
 fl, ce = math.floor, math.ceil
 out = []
 for t0, t1, t2, t3, t4, t5 in tgts:
  if abs(t0 - h0) > hyst: h0 = int(fl(t0 + 0.5) if t0 >= 0.0 else ce(t0 - 0.5))
  if abs(t1 - h1) > hyst: h1 = int(fl(t1 + 0.5) if t1 >= 0.0 else ce(t1 - 0.5))
  if abs(t2 - h2) > hyst: h2 = int(fl(t2 + 0.5) if t2 >= 0.0 else ce(t2 - 0.5))
  if abs(t3 - h3) > hyst: h3 = int(fl(t3 + 0.5) if t3 >= 0.0 else ce(t3 - 0.5))
  if abs(t4 - h4) > hyst: h4 = int(fl(t4 + 0.5) if t4 >= 0.0 else ce(t4 - 0.5))
  if abs(t5 - h5) > hyst: h5 = int(fl(t5 + 0.5) if t5 >= 0.0 else ce(t5 - 0.5))
  out.append((h0 * d0, h1 * d1, h2 * d2, h3 * d3, h4 * d4, h5 * d5))
 return np.asarray(out, dtype=np.float64)


def _psd_ev_metrics(e_v_pd: np.ndarray, fs: float = 1000.0):
 if len(e_v_pd) < 16:
  return np.zeros(6).tolist(), np.zeros(6).tolist()
 nperseg = min(512, len(e_v_pd))
 freqs, pxx = welch(e_v_pd, fs=fs, nperseg=nperseg, detrend='constant', axis=0)
 mask = (freqs >= 1.0) & (freqs <= 100.0)
 if not mask.any():
  return np.zeros(6).tolist(), np.zeros(6).tolist()
 fm = freqs[mask]
 pm = pxx[mask, :]
 df = float(freqs[1] - freqs[0]) if len(freqs) > 1 else 1.0
 peaks = fm[np.argmax(pm, axis=0)].astype(float)
 band_rms = np.sqrt(np.sum(pm, axis=0) * df).astype(float)
 return peaks.tolist(), band_rms.tolist()


def _tcp_err_norm_chunked(load: np.ndarray, qr: np.ndarray, pd: np.ndarray, chunk: int = 16384, tcp_fn=tcp_batch) -> np.ndarray:
 """Compute ||tcp(load) - tcp(qr)||_mm on pen-down indices in bounded memory."""
 idx = np.flatnonzero(pd)
 out = np.empty(len(idx), dtype=float)
 for s in range(0, len(idx), chunk):
  sl = idx[s:s + chunk]
  diff = 1000.0 * (tcp_fn(load[sl]) - tcp_fn(qr[sl]))
  out[s:s + len(sl)] = np.linalg.norm(diff, axis=1)
 return out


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
 use_tau_lqg=True,
 quantize=True,
 motor_disturb_rad=None,
 tau_lqg_tham_chieu=False,
 lqg_ghep=None,
 lqr_ghep=None,
 luu_lich_su=True,
 use_c_fast=True,
 vi_buoc=None,
 model='auto',
 gioi_han_anh_b=False,
 cap_bu_buoc_ms=None,
 dwell_cuoi_s=ANH_B_DWELL_CUOI_S,
 err_trip_buoc=None,
 total_max_buoc=None,
 tre_driver_ms=None,
):
 g = gains or doc_he_so()
 base_vb = float(g.get('PPR', 400)) / 200.0
 if vi_buoc is None:
  vi_buoc_i = int(round(base_vb))
 else:
  if isinstance(vi_buoc, bool):
   raise ValueError('vi_buoc phai la 1, 2, 4, 8, 16 hoac 20')
  vi_buoc_i = int(vi_buoc)
  if vi_buoc_i not in (1, 2, 4, 8, 16, 20) or float(vi_buoc) != float(vi_buoc_i):
   raise ValueError('vi_buoc phai la 1, 2, 4, 8, 16 hoac 20')
 model_str = str(model or 'auto').lower()
 use_v461 = (model_str == 'v461') or (model_str == 'auto' and (int(g.get('MODEL_V461', 0)) == 1 or int(g.get('PPR', 400)) == 4000))
 discrete_fn = discrete_v461 if use_v461 else discrete
 tcp_batch_fn = tcp_batch_v461 if use_v461 else tcp_batch
 bl_vec = bl_v461 if use_v461 else bl
 kk_vec = kk_v461 if use_v461 else kk
 fric_vec = np.asarray(friction_v461, dtype=np.float64) if use_v461 else None

 dqstep = np.ascontiguousarray(np.asarray(g['DQ_STEP'], dtype=np.float64) * (base_vb / float(vi_buoc_i)), dtype=np.float64)
 if abs(float(vi_buoc_i) - base_vb) < 1e-9:
  g_ctrl = g
 else:
  g_ctrl = dict(g)
  g_ctrl['DQ_STEP'] = dqstep.astype(g['DQ_STEP'].dtype)
 q = np.asarray(q_ref_t, float)
 tt = np.asarray(t, float)
 if tt.ndim != 1 or len(tt) < 3 or q.shape != (len(tt), 6) or not np.isfinite(q).all() or not np.isfinite(tt).all() or not (np.diff(tt) > 0).all():
  raise ValueError('q_ref_t must be Nx6 finite joint radians; t strictly increasing seconds')
 ts = round(float(g['TS']), 9)
 grid = tt[0] + np.arange(int(np.floor((tt[-1] - tt[0]) / ts + 1e-7)) + 1) * ts
 if use_v461 and len(tt) >= 4 and float(np.max(np.diff(tt))) > 1.5 * ts:
  # C54: STM32 nội suy bậc 3 giữa hai điểm lệnh (PVT). Nối bằng đoạn thẳng làm vận tốc nhảy bậc mỗi 20 ms, rung mô phỏng cao giả tạo.
  from scipy.interpolate import CubicSpline
  _cs = CubicSpline(tt, q, axis=0)
  qr = np.ascontiguousarray(_cs(np.minimum(grid, tt[-1])), dtype=np.float64)
  vr = np.ascontiguousarray(_cs(np.minimum(grid, tt[-1]), 1), dtype=np.float64)
  ar = np.ascontiguousarray(_cs(np.minimum(grid, tt[-1]), 2), dtype=np.float64)
 else:
  qr = np.ascontiguousarray(np.column_stack([np.interp(grid, tt, q[:, j]) for j in range(6)]), dtype=np.float64)
  vr = np.ascontiguousarray(np.gradient(qr, ts, axis=0), dtype=np.float64)
  ar = np.gradient(vr, ts, axis=0)
 A, Bnew, Bold, E, M, G = discrete_fn(qr[len(qr) // 2], delay_s, mass_scale, ts, k_scale=k_scale)
 pd = np.ones(len(grid), bool) if but_xuong is None else np.interp(grid, tt, np.asarray(but_xuong, float)) > .5

 anh_b_on = bool(gioi_han_anh_b)
 fade_start_k = len(grid)
 dwell_s_eff = float(dwell_cuoi_s) if anh_b_on else 0.0
 cap_arr = np.ascontiguousarray(ANH_B_CAP_BUOC_MS if cap_bu_buoc_ms is None else cap_bu_buoc_ms, dtype=np.int32)
 err_trip_arr = np.ascontiguousarray(ANH_B_ERR_TRIP_BUOC if err_trip_buoc is None else err_trip_buoc, dtype=np.int32)
 total_max_arr = np.ascontiguousarray(ANH_B_TOTAL_MAX_BUOC if total_max_buoc is None else total_max_buoc, dtype=np.int32)
 if cap_arr.shape != (6,) or err_trip_arr.shape != (6,) or total_max_arr.shape != (6,):
  raise ValueError('cap_bu_buoc_ms, err_trip_buoc, total_max_buoc phai co 6 phan tu')
 ppr_eff = float(200 * vi_buoc_i)
 n_dwell = 0
 if anh_b_on and dwell_s_eff > 0.0:
  n_dwell = max(0, int(round(dwell_s_eff / ts)))
  if n_dwell > 0:
   grid = np.concatenate([grid, grid[-1] + np.arange(1, n_dwell + 1) * ts])
   qr = np.ascontiguousarray(np.vstack([qr, np.repeat(qr[-1:], n_dwell, axis=0)]), dtype=np.float64)
   vr = np.ascontiguousarray(np.vstack([vr, np.zeros((n_dwell, 6), dtype=np.float64)]), dtype=np.float64)
   ar = np.vstack([ar, np.zeros((n_dwell, 6), dtype=np.float64)])
   pd = np.concatenate([pd, np.zeros(n_dwell, dtype=bool)])

 n = len(grid)
 qinit = np.ascontiguousarray(qr[0], dtype=np.float64)
 rel = np.ascontiguousarray(qr - qinit, dtype=np.float64)
 phase = np.ascontiguousarray(np.array([.13, .57, .29, .81, .44, .66]) if seed is None else np.random.default_rng(seed).uniform(0, 1, 6), dtype=np.float64)
 delta = np.ascontiguousarray(g['DELTA_ENC'], dtype=np.float64)
 sg = np.ascontiguousarray(g['ENC_SIGN'], dtype=np.float64)

 u_ff_q = v_ff = tau_ff = None

 if motor_disturb_rad is not None:
  dist = np.asarray(motor_disturb_rad, dtype=float)
  if dist.shape == (6,):
   dist = np.tile(dist, (n, 1))
  elif dist.shape == (len(tt), 6):
   dist_orig = np.column_stack([np.interp(grid[:fade_start_k], tt, dist[:, j]) for j in range(6)])
   if n > fade_start_k:
    dist = np.vstack([dist_orig, np.repeat(dist_orig[-1:], n - fade_start_k, axis=0)])
   else:
    dist = dist_orig
  elif dist.shape == (fade_start_k, 6) and n > fade_start_k:
   dist = np.vstack([dist, np.repeat(dist[-1:], n - fade_start_k, axis=0)])
  elif dist.shape != (n, 6):
   raise ValueError('motor_disturb_rad must be (6,) or match grid/t length')
  dist = np.ascontiguousarray(dist, dtype=np.float64)
 else:
  dist = None

 # Mô-men thật tác dụng lên khâu theo quỹ đạo: −[M(q)·a + g(q) − g(q0) + B·v + ma sát].
 # C55: tính M(q), g(q) đúng tại tư thế đang đi (mỗi 20 ms, nội suy giữa). Trước đây dùng đạo hàm trọng lực tại MỘT tư thế giữa bài rồi nhân
 # với cả quãng đi từ HOME, nên võng tĩnh K3 trong mô phỏng bị lệch và sai số đầu bút của LQR/LQG hiện sai (HOA chạy trọn đường: 0,36 mm, đúng là 0,07 mm).
 _bl_arr = np.asarray(bl_vec, dtype=np.float64)
 forcing = np.empty((n, 6), dtype=np.float64)
 if use_v461:
  _nut = np.unique(np.r_[np.arange(0, n, 20), n - 1])
  _mg = [mg_v461(qr[k]) for k in _nut]
  _Mn = np.stack([m for m, _ in _mg]); _gn = np.stack([v for _, v in _mg]); _gn = _gn - _gn[0]
  del _mg
 for _s0 in range(0, n, 65536):
  _s1 = min(_s0 + 65536, n)
  if use_v461:
   _k = np.arange(_s0, _s1)
   _gan = np.minimum(np.searchsorted(_nut, _k - 10), len(_nut) - 1)
   f_part = mass_scale * (np.einsum('nij,nj->ni', _Mn[_gan], ar[_s0:_s1]) + np.column_stack([np.interp(_k, _nut, _gn[:, j]) for j in range(6)]))
   f_part = f_part + vr[_s0:_s1] * _bl_arr
  else:
   f_part = ar[_s0:_s1] @ M.T + vr[_s0:_s1] * _bl_arr + rel[_s0:_s1] @ G.T
  if fric_vec is not None:
   f_part = f_part + fric_vec * np.tanh(vr[_s0:_s1] / 0.02)
  forcing[_s0:_s1] = -f_part
 # 20/12 Claude: LQG biet mo-men do quy dao tham chieu (M*a_ref + b*v_ref + G*dq_ref + ma sat) cho buoc du doan
 # Kalman qua kenh E (LQG_HAS_TAU_INPUT). Chi vao bo uoc luong, KHONG cong vao lenh dong co.
 # C54: robot mô phỏng dùng khối lượng/độ cứng thật (mass_scale, k_scale), còn bộ điều khiển chỉ biết mô hình danh định như firmware.
 # Trước đây đưa thẳng `forcing` nên phép kiểm "nặng +25 %" vô tình cho bộ điều khiển biết trước khối lượng thật.
 if tau_lqg_tham_chieu:
  if use_v461:
   from .lqg_rung_khau import Q_THIET_KE_DO, tau_tham_chieu
   from .lqg_toi_uu import HE_SO_MA_SAT
   tau_ff = np.ascontiguousarray(tau_tham_chieu(ar, vr, rel, np.radians(Q_THIET_KE_DO), HE_SO_MA_SAT), dtype=np.float64)
  else:
   tau_ff = np.ascontiguousarray(forcing, dtype=np.float64)
 pd_u8 = np.ascontiguousarray(pd, dtype=np.uint8)
 pd_count = int(pd.sum())
 pref = tcp_batch_fn(qr) if luu_lich_su else None
 sim_dll = _get_sim_dll(g, lqr_gains) if use_c_fast else None

 A_c = np.ascontiguousarray(A, dtype=np.float64)
 Bn_c = np.ascontiguousarray(Bnew, dtype=np.float64)
 Bo_c = np.ascontiguousarray(Bold, dtype=np.float64)
 E_c = np.ascontiguousarray(E, dtype=np.float64)
 M_sys = np.ascontiguousarray(np.hstack([A, Bnew, Bold]))
 ds = delta * sg
 inv_ds = 1.0 / ds
 vel_scale = ds / ts
 out = {}
 zero6 = np.zeros(6, dtype=float)
 chunk_ef = 8192
 null_p = ctypes.c_void_p(0)
 max_win_lc = max(1, int(round(0.025 / ts)))
 safe_rps_arr = np.asarray(V461_SAFE_MOTOR_RPS_45V, dtype=np.float64)

 # C40 (23/12): driver lam truc di sau lenh (do that 19 ms) -> encoder bo dieu khien doc duoc la cua qua khu.
 # Tre chung cho quy dao va xung bu nen TCP so voi duong viet khong doi; chi tin hieu do (va nguong ERR_TRIP) bi tre.
 co_tre = tre_driver_ms is not None and float(np.max(tre_driver_ms)) > 0.0
 if co_tre:
  from .lqg_rung_khau import tre_mau
  d_ref, d_m = tre_mau(tre_driver_ms, ts)
  j6 = np.arange(6)
 for mode, name in CHE_DO.items():
  if mode == 2 and lqg_ghep is not None:
   # 20/12: LQG ghep 6 khop (lqg_rung_khau.py), chay duong Python cung luong tu/anh B nhu firmware
   c = lqg_ghep(g_ctrl)
  elif mode == 1 and lqr_ghep is not None:
   # 21/12 C28: LQR toi uu (trang thai du bao tu mo hinh, khong Kalman) - lqg_toi_uu.tao_lqr
   c = lqr_ghep(g_ctrl)
  else:
   c = BoDieuKhien(mode, 1 if mode else 0, g_ctrl, lqr_gains=lqr_gains)
  use_tau = bool(use_tau_lqg and tau_lqg_tham_chieu and tau_ff is not None)
  hyst_mode = float(c.lqr_g['HYST']) if (mode == 1 and c.lqr_g is not None) else float(g['HYST'])
  thr_mode = hyst_mode * dqstep
  u_over_thr_sum = np.zeros(6, dtype=np.int64)
  trip_count_arr = np.zeros(1, dtype=np.int32)
  inj_end_arr = np.zeros(6, dtype=np.int32)
  cap_clamp_ticks = np.zeros(6, dtype=np.int64)
  cap_clamp_any = np.zeros(1, dtype=np.int64)
  v_motor_max_rps = np.zeros(6, dtype=np.float64)
  lc_flips = np.zeros(6, dtype=np.int64)

  if luu_lich_su:
   enc = np.zeros((n, 6), dtype=np.float64)
   vel = np.zeros((n, 6), dtype=np.float64)
   U = np.zeros((n, 6), dtype=np.float64)
   holds = np.zeros((n, 6), dtype=np.int32)
   load = np.zeros((n, 6), dtype=np.float64)
   X = np.zeros((n, 6, 6), dtype=np.float32)
  else:
   load_pd = np.empty((pd_count, 6), dtype=np.float64)
   ev_pd = np.empty((pd_count, 6), dtype=np.float64)
   eq_sq_sum = np.zeros(6, dtype=np.float64)
   eq_max = np.zeros(6, dtype=np.float64)
   ev_sq_sum = np.zeros(6, dtype=np.float64)
   ev_max = np.zeros(6, dtype=np.float64)
   u_sq_sum = np.zeros(6, dtype=np.float64)
   extra_step_sum = np.zeros(6, dtype=np.int64)

  if anh_b_on:
   use_dll_here = (sim_dll is not None) and hasattr(sim_dll, 'sim_run_mode_anh_b')
  else:
   use_dll_here = (sim_dll is not None) and (hasattr(sim_dll, 'sim_run_mode_vibuoc') or vi_buoc_i == 2)
  if (mode == 2 and lqg_ghep is not None) or (mode == 1 and lqr_ghep is not None):
   use_dll_here = False
  if use_dll_here:
   common_args = (
    int(n), int(mode), 1 if mode else 0, 1 if quantize else 0, 1 if use_tau else 0,
    1 if u_ff_q is not None else 0, 1 if dist is not None else 0, 1 if luu_lich_su else 0, float(ts),
    A_c.ctypes.data, Bn_c.ctypes.data, Bo_c.ctypes.data, E_c.ctypes.data,
    forcing.ctypes.data, rel.ctypes.data, qr.ctypes.data, vr.ctypes.data,
    u_ff_q.ctypes.data if u_ff_q is not None else null_p,
    v_ff.ctypes.data if v_ff is not None else null_p,
    tau_ff.ctypes.data if tau_ff is not None else null_p,
    dist.ctypes.data if dist is not None else null_p,
    pd_u8.ctypes.data, phase.ctypes.data, delta.ctypes.data, dqstep.ctypes.data, sg.ctypes.data, qinit.ctypes.data,
    enc.ctypes.data if luu_lich_su else null_p,
    vel.ctypes.data if luu_lich_su else null_p,
    U.ctypes.data if luu_lich_su else null_p,
    holds.ctypes.data if luu_lich_su else null_p,
    load.ctypes.data if luu_lich_su else null_p,
    X.ctypes.data if luu_lich_su else null_p,
    load_pd.ctypes.data if not luu_lich_su else null_p,
    ev_pd.ctypes.data if not luu_lich_su else null_p,
    eq_sq_sum.ctypes.data if not luu_lich_su else null_p,
    eq_max.ctypes.data if not luu_lich_su else null_p,
    ev_sq_sum.ctypes.data if not luu_lich_su else null_p,
    ev_max.ctypes.data if not luu_lich_su else null_p,
    u_sq_sum.ctypes.data if not luu_lich_su else null_p,
    extra_step_sum.ctypes.data if not luu_lich_su else null_p,
   )
   if anh_b_on:
    sim_dll.sim_run_mode_anh_b(
     *common_args,
     u_over_thr_sum.ctypes.data,
     int(fade_start_k),
     float(ppr_eff),
     cap_arr.ctypes.data,
     err_trip_arr.ctypes.data,
     total_max_arr.ctypes.data,
     trip_count_arr.ctypes.data,
     inj_end_arr.ctypes.data,
     cap_clamp_ticks.ctypes.data,
     cap_clamp_any.ctypes.data,
     v_motor_max_rps.ctypes.data,
     lc_flips.ctypes.data,
    )
   elif hasattr(sim_dll, 'sim_run_mode_vibuoc'):
    sim_dll.sim_run_mode_vibuoc(*common_args, u_over_thr_sum.ctypes.data)
   else:
    sim_dll.sim_run_mode(*common_args)
    if luu_lich_su and mode != 0:
     u_over_thr_sum = np.sum(np.abs(U) > thr_mode[None, :], axis=0, dtype=np.int64)
  else:
   xup = np.zeros(36, dtype=float)
   x = xup[:24]
   u_tot_view = xup[24:30]
   up_view = xup[30:36]
   prev = np.floor(phase)
   counts0 = prev.copy()
   x_cu = np.zeros((32, 6)); prev_tre = prev.copy()
   hold_zero = np.zeros(6, dtype=np.int32)
   hold_prev = np.zeros(6, dtype=np.int32)
   inj = np.zeros(6, dtype=np.int32)
   tripped = False
   has_nz = [False] * 6
   last_nz_k = [0] * 6
   last_nz_d = [0] * 6
   pd_i = 0

   for s0 in range(0, n, chunk_ef):
    s1 = min(n, s0 + chunk_ef)
    ef_chunk = forcing[s0:s1] @ E.T
    for idx_c, k in enumerate(range(s0, s1)):
     uf = u_ff_q[k] if u_ff_q is not None else zero6
     vf = v_ff[k] if v_ff is not None else zero6
     dk = dist[k] if dist is not None else zero6

     counts = np.floor((rel[k] + x[:6]) * inv_ds + phase)
     yq = (counts - counts0) * ds
     yw = (counts - prev) * vel_scale
     prev = counts

     if mode == 0:
      u_fb = zero6
      u_sig = zero6
      hold_k = hold_zero
      d_step_k = hold_zero
     else:
      eq_in = (yq - rel[k]) - uf
      ew_in = (yw - vr[k]) - vf
      if co_tre:
       x_cu[k % 32] = x[:6]
       x_tre = np.where(k >= d_m, x_cu[(k - d_m) % 32, j6], 0.0)
       ct = np.floor((rel[np.maximum(k - d_ref, 0), j6] + x_tre) * inv_ds + phase)
       eq_in = ((ct - counts0) * ds - rel[k]) - uf
       ew_in = ((ct - prev_tre) * vel_scale - vr[k]) - vf
       prev_tre = ct
      if hasattr(c, 'dat_tham_chieu'):
       c.dat_tham_chieu(rel[k] + uf)
      tau_k = tau_ff[k] if use_tau else None
      apply_eff = 1 if (not anh_b_on or not tripped) else 0
      c._step_fast_inplace(eq_in, ew_in, vr[k] + vf, apply=apply_eff, tau=tau_k)
      u_sig = c.u
      if anh_b_on:
       for j in range(6):
        err_st = _llround_c(float(eq_in[j] / dqstep[j]))
        if (mode != 1 and abs(err_st) > int(err_trip_arr[j])) or abs(int(inj[j])) > int(total_max_arr[j]):
         if not tripped:
          tripped = True
          trip_count_arr[0] = 1
       if tripped:
        c.u_kf.fill(0.0)
       fade = (k >= fade_start_k) or tripped
       any_c = False
       d_step_k = np.zeros(6, dtype=np.int32)
       for j in range(6):
        tgt = 0 if fade else int(c.hold[j])
        d_val = tgt - int(inj[j])
        cap_j = int(cap_arr[j])
        if d_val > cap_j:
         d_val = cap_j
         cap_clamp_ticks[j] += 1
         any_c = True
        elif d_val < -cap_j:
         d_val = -cap_j
         cap_clamp_ticks[j] += 1
         any_c = True
        inj[j] += d_val
        d_step_k[j] = d_val
        if d_val != 0:
         if has_nz[j] and (k - last_nz_k[j]) <= max_win_lc and abs(d_val) == 1 and abs(last_nz_d[j]) == 1 and d_val == -last_nz_d[j]:
          lc_flips[j] += 1
         has_nz[j] = True
         last_nz_k[j] = k
         last_nz_d[j] = d_val
       if any_c:
        cap_clamp_any[0] += 1
       hold_k = inj
       u_fb = inj * dqstep if quantize else u_sig.astype(float)
      else:
       hold_k = c.hold
       d_step_k = hold_zero
       u_fb = hold_k * dqstep if quantize else u_sig.astype(float)
      u_over_thr_sum += (np.abs(u_sig.astype(float)) > thr_mode).astype(np.int64)

     u_tot_view[:] = uf + u_fb + dk
     if anh_b_on:
      v_comp = (d_step_k * dqstep / ts) if mode != 0 else zero6
      v_rps = np.abs(vr[k] + v_comp) / (dqstep * ppr_eff)
      v_motor_max_rps = np.maximum(v_motor_max_rps, v_rps)
     load_k = qr[k] + x[6:12]

     if luu_lich_su:
      enc[k] = yq + qinit
      vel[k] = yw
      U[k] = u_sig
      holds[k] = hold_k
      load[k] = load_k
      if mode != 0:
       X[k] = c.x
     else:
      if mode != 0:
       u_sq_sum += u_sig.astype(float) ** 2
       if anh_b_on:
        extra_step_sum += np.abs(d_step_k)
       else:
        if k > 0:
         extra_step_sum += np.abs(hold_k - hold_prev)
        hold_prev[:] = hold_k
      if pd[k]:
       eq_k = (rel[k] + uf) - yq
       ev_k = (vr[k] + vf) - yw
       load_pd[pd_i] = load_k
       ev_pd[pd_i] = ev_k
       eq_sq_sum += eq_k ** 2
       eq_max = np.maximum(eq_max, np.abs(eq_k))
       ev_sq_sum += ev_k ** 2
       ev_max = np.maximum(ev_max, np.abs(ev_k))
       pd_i += 1

     x_next = M_sys @ xup + ef_chunk[idx_c]
     up_view[:] = u_tot_view
     x[:] = x_next
   if anh_b_on:
    inj_end_arr[:] = inj

  dur = float(grid[-1] - grid[0])
  if luu_lich_su:
   actual = tcp_batch_fn(load)
   err_mm = 1000.0 * (actual - pref)
   en = np.linalg.norm(err_mm, axis=1)
   q_plan = qr + (u_ff_q if u_ff_q is not None else 0.0)
   v_plan = vr + (v_ff if v_ff is not None else 0.0)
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
     'extra_STEP_per_s': (np.sum(abs(np.diff(holds, axis=0)), axis=0) / dur).tolist(),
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
     'extra_STEP_per_s': (np.sum(abs(np.diff(holds, axis=0)), axis=0) / dur).tolist(),
    }
   entry = {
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
   }
  else:
   if pd_count > 0:
    en_pd = _tcp_err_norm_chunked(load_pd, qr[pd], np.ones(pd_count, dtype=bool), tcp_fn=tcp_batch_fn)
    psd_peak, psd_rms = _psd_ev_metrics(ev_pd, fs=1.0 / ts)
    metrics = {
     'TCP_RMS_mm': float(np.sqrt(np.mean(en_pd ** 2))),
     'TCP_max_mm': float(en_pd.max()),
     'e_q_RMS_rad': np.sqrt(eq_sq_sum / pd_count).tolist(),
     'e_q_max_rad': eq_max.tolist(),
     'e_v_RMS_rad_s': np.sqrt(ev_sq_sum / pd_count).tolist(),
     'e_v_max_rad_s': ev_max.tolist(),
     'e_v_psd_peak_hz': psd_peak,
     'e_v_psd_band_rms': psd_rms,
     'u_RMS_rad': np.sqrt(u_sq_sum / n).tolist(),
     'extra_STEP_per_s': (extra_step_sum / dur).tolist(),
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
     'u_RMS_rad': np.sqrt(u_sq_sum / n).tolist(),
     'extra_STEP_per_s': (extra_step_sum / dur).tolist(),
    }
   entry = {}

  metrics['u_over_thr_pct'] = (100.0 * u_over_thr_sum / max(1, n)).tolist()
  if anh_b_on:
   osc_rate_anh_b = float(np.sum(lc_flips)) / max(dur, 1e-6)
   v_ratio = v_motor_max_rps / safe_rps_arr
   metrics['so_lan_tu_ngat'] = int(trip_count_arr[0])
   metrics['inj_cuoi'] = [int(x) for x in inj_end_arr]
   metrics['inj_cuoi_abs_max'] = int(np.max(np.abs(inj_end_arr))) if len(inj_end_arr) else 0
   metrics['pct_bi_kep_cap'] = float(100.0 * float(cap_clamp_any[0]) / max(1, n))
   metrics['pct_bi_kep_cap_khop'] = (100.0 * cap_clamp_ticks / max(1, n)).tolist()
   metrics['v_motor_max_rps'] = v_motor_max_rps.tolist()
   metrics['v_motor_ratio_safe'] = v_ratio.tolist()
   metrics['v_motor_ratio_safe_max'] = float(np.max(v_ratio))
   metrics['v_motor_khop_max'] = int(np.argmax(v_ratio)) + 1
   metrics['osc_flip_s'] = osc_rate_anh_b
   metrics['chu_ky_gioi_han'] = bool(osc_rate_anh_b > 5.0)
  entry.update({
   'mode': mode,
   'ap_dung': int(bool(mode)),
   'metrics': metrics,
   'meta': {
    'model': 'fixed coupled linear-error plant; no backlash/friction/3D contacts; held-correction approximation, not DMA slot scheduler',
    'model_variant': 'v461' if use_v461 else 'm2026',
    'cam_bien': 'chi_encoder_khong_IMU; rung uoc luong tu PSD(e_v) 1-100 Hz',
    'encoder': '4000 effective x4 count/rev; count-difference noise only',
    'delay_s': delay_s,
    'mass_scale': mass_scale,
    'k_scale': k_scale,
    'quantize': bool(quantize),
    'vi_buoc': vi_buoc_i,
    'step_per_rev_sim': 200 * vi_buoc_i,
    'gioi_han_anh_b': anh_b_on,
    'cap_bu_buoc_ms': [int(x) for x in cap_arr] if anh_b_on else None,
    'dwell_cuoi_s': dwell_s_eff if anh_b_on else 0.0,
    'err_trip_buoc': [int(x) for x in err_trip_arr] if anh_b_on else None,
    'total_max_buoc': [int(x) for x in total_max_arr] if anh_b_on else None,
    'c_fast_used': bool(use_dll_here),
    'gains_sha256': g['sha256'],
    'lqr_sha256': c.lqr_g['sha256'] if c.lqr_g is not None else None,
   },
  })
  out[name] = entry
 return out
