# v541
"""6-DOF real-robot trajectory planner, RAM-cached D2/d/d2/d1/d3 scheduler, 0 drift."""
import math
import struct
import zlib
from _blake2 import blake2b as _blake2b
from .thong_so_robot import Q_MIN_DO as _TS_Q_MIN_DO, Q_MAX_DO as _TS_Q_MAX_DO


class _LazyNumpy:
 def __getattr__(self, item):
  import numpy as _np
  globals()['np'] = _np
  return getattr(_np, item)


np = _LazyNumpy()
_Q_MIN_DO_ARR = None
_Q_MAX_DO_ARR = None
_Q_MIN_DO_TOL = None
_Q_MAX_DO_TOL = None
_MOVE_STRUCT_DTYPE = None


def _get_q_limit_arrays():
 global _Q_MIN_DO_ARR, _Q_MAX_DO_ARR, _Q_MIN_DO_TOL, _Q_MAX_DO_TOL
 if _Q_MIN_DO_ARR is None:
  _Q_MIN_DO_ARR = np.asarray(_TS_Q_MIN_DO, dtype=np.float64)
  _Q_MAX_DO_ARR = np.asarray(_TS_Q_MAX_DO, dtype=np.float64)
  _Q_MIN_DO_ARR.setflags(write=False)
  _Q_MAX_DO_ARR.setflags(write=False)
  _Q_MIN_DO_TOL = _Q_MIN_DO_ARR - 1e-12
  _Q_MAX_DO_TOL = _Q_MAX_DO_ARR + 1e-12
  _Q_MIN_DO_TOL.setflags(write=False)
  _Q_MAX_DO_TOL.setflags(write=False)
 return (_Q_MIN_DO_ARR, _Q_MAX_DO_ARR, _Q_MIN_DO_TOL, _Q_MAX_DO_TOL)


def _get_move_struct_dtype():
 global _MOVE_STRUCT_DTYPE
 if _MOVE_STRUCT_DTYPE is None:
  _MOVE_STRUCT_DTYPE = np.dtype([('interval_us', '<u4'), ('steps', '<i4', (6,))])
 return _MOVE_STRUCT_DTYPE


_CACHE_EXCEL_RAW_IK_OK = {}
_CACHE_EXCEL_STROKE_SPLINE = {}
_MAX_EXCEL_KINEMATICS_CACHE = 16
_PACK_BLAKE_HDR = struct.Struct('<BQQ').pack
def _digest_arrays_blake2b(*arrays, extra=(), _pack_hdr=_PACK_BLAKE_HDR):
 """Zero-copy 16-byte BLAKE2b digest over co"""
 h = _blake2b(digest_size=16)
 _ascontig = np.ascontiguousarray
 for arr in arrays:
  c_arr = _ascontig(arr)
  h.update(_pack_hdr(c_arr.ndim, c_arr.shape[0], c_arr.shape[1] if c_arr.ndim > 1 else 1))
  h.update(memoryview(c_arr).cast('B'))
 for val in extra:
  h.update(repr(val).encode('utf-8'))
  h.update(b'|')
 return h.digest()
class MotionLimitError(ValueError):
 def __init__(self, kind, axis, stamp, actual, limit, *, phase=None, detail=None, violated_axes=None, violated_phases=None, phase_violations=None):
  self.kind = kind
  self.axis = int(axis)
  self.stamp = float(stamp)
  self.actual = float(actual)
  self.limit = float(limit)
  self.phase = phase
  self.violated_axes = tuple(violated_axes) if violated_axes is not None else (self.axis,)
  self.violated_phases = tuple(violated_phases) if violated_phases is not None else (phase,) if phase else ()
  self.phase_violations = dict(phase_violations) if phase_violations else {}
  label = 'Tốc độ STEP' if kind == 'rate' else 'Độ đổi tốc độ STEP giữa hai đoạn'
  unit = 'STEP/s'
  prefix = f'{detail} — ' if detail else ''
  phase_tag = f', đoạn {phase}' if phase else ''
  super().__init__(f'{prefix}Trục {axis}{phase_tag}, t={stamp:.3f} s: {label} {actual:.0f} {unit} vượt mức {limit:.0f}. Kiểm tra giới hạn motor đã nhập và bước lấy mẫu d1.')
PLANNING_ACCEL_LIMIT = 20000
MOTOR_STEP_PULSES_PER_REV = 400.0
_INV_MOTOR_STEP_PULSES_PER_REV = 1.0 / MOTOR_STEP_PULSES_PER_REV
MAX_MOTOR_RPS = 50000.0 * _INV_MOTOR_STEP_PULSES_PER_REV
MAX_MOTOR_ACCEL_RPS2 = PLANNING_ACCEL_LIMIT * _INV_MOTOR_STEP_PULSES_PER_REV
def _check_firmware_caps(rate_limits, accel_limits, _inv_pulses=_INV_MOTOR_STEP_PULSES_PER_REV, _accel_lim=PLANNING_ACCEL_LIMIT):
 """Reject requests the MOVE firmware cannot"""
 for axis, value in enumerate(rate_limits, 1):
  if value > 50000.0:
   raise ValueError(f'Trục {axis}: giới hạn vận tốc nhập {value * _inv_pulses:.6g} vòng/s ({value:.6g} STEP/s) vượt trần firmware 125 vòng/s (50000 STEP/s) (Firmware v31 limits); không lập lịch hoặc gửi quỹ đạo. Trần này là giới hạn phần mềm, chưa phải giới hạn driver đã đo.')
 for axis, value in enumerate(accel_limits, 1):
  if value > _accel_lim:
   raise ValueError(f'Trục {axis}: giới hạn gia tốc nhập {value * _inv_pulses:.6g} vòng/s² ({value:.6g} STEP/s²) vượt trần firmware 50 vòng/s² ({_accel_lim} STEP/s²) (Firmware v31 limits); không lập lịch hoặc gửi quỹ đạo. Trần này là giới hạn phần mềm, chưa phải giới hạn driver đã đo.')
def _axis_limits(values, name):
 _f64 = np.float64
 limits = values if isinstance(values, np.ndarray) and values.dtype == _f64 else np.asarray(values, dtype=_f64)
 if limits.ndim == 0:
  limits = np.full(6, float(limits), dtype=_f64)
 if limits.shape != (6,) or not np.all(np.isfinite(limits)) or np.any(limits <= 0):
  raise ValueError(f'{name} cần là số dương hoặc đủ 6 trục')
 return limits
def motor_limits_to_steps(max_motor_rps, max_motor_accel_rps2, _pulses=MOTOR_STEP_PULSES_PER_REV):
 """Convert motor-shaft revolutions per seco"""
 rps = _axis_limits(max_motor_rps, 'Vận tốc motor')
 accel = _axis_limits(max_motor_accel_rps2, 'Gia tốc motor')
 return (rps * _pulses, accel * _pulses)
def load_csv(path, _isfinite=math.isfinite):
 """Load 6-DOF joint trajectory CSV with str"""
 import csv
 points = []
 with open(path, newline='', encoding='utf-8-sig') as stream:
  reader = csv.DictReader(stream)
  required = ('t_s', 'q1_deg', 'q2_deg', 'q3_deg', 'q4_deg', 'q5_deg', 'q6_deg')
  if not set(required).issubset(reader.fieldnames or ()):
   raise ValueError('Cần cột: CSV needs t_s,q1_deg,...,q6_deg')
  for row in reader:
   values = tuple((float(row[name]) for name in required))
   if not all((_isfinite(x) for x in values)):
    raise ValueError('nonfinite trajectory')
   if points and values[0] <= points[-1][0]:
    raise ValueError('time must increase')
   points.append(values)
 if len(points) < 2 or points[0][0] != 0:
  raise ValueError('need >=2 points, starting at t=0')
 return points
def to_segments(points, steps_per_degree, max_rate=50000, max_accel=20000, *, allow_above_hardware=False, _isfinite=math.isfinite):
 """Convert joint-space trajectory to firmwa"""
 from .thong_so_robot import Q_MAX_DO, Q_MIN_DO
 _asarray, _f64, _clip, _rint, _diff, _abs, _any, _all, _where, _int64 = (np.asarray, np.float64, np.clip, np.rint, np.diff, np.abs, np.any, np.all, np.where, np.int64)
 _q_min_arr_c, _q_max_arr_c, _q_min_tol_c, _q_max_tol_c = _get_q_limit_arrays()
 if len(steps_per_degree) != 6 or any((not _isfinite(x) or x <= 0 for x in steps_per_degree)):
  raise ValueError('calibration required')
 rate_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP')
 accel_limits = _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 if not allow_above_hardware:
  _check_firmware_caps(rate_limits, accel_limits)
 try:
  pts = _asarray(points, dtype=_f64)
 except (ValueError, TypeError):
  pts = None
 if pts is not None and pts.ndim == 2 and (pts.shape[1] == 7) and (len(pts) >= 2):
  if not _all(np.isfinite(pts)):
   raise ValueError('need time and six finite joint angles')
  if pts[0, 0] != 0:
   raise ValueError('trajectory must start at t=0')
  q_min_arr = _q_min_arr_c if (Q_MIN_DO is _TS_Q_MIN_DO) else _asarray(Q_MIN_DO, dtype=_f64)
  q_max_arr = _q_max_arr_c if (Q_MAX_DO is _TS_Q_MAX_DO) else _asarray(Q_MAX_DO, dtype=_f64)
  q_min_tol = _q_min_tol_c if (Q_MIN_DO is _TS_Q_MIN_DO) else q_min_arr - 1e-12
  q_max_tol = _q_max_tol_c if (Q_MAX_DO is _TS_Q_MAX_DO) else q_max_arr + 1e-12
  if _any(pts[:, 1:] < q_min_tol) or _any(pts[:, 1:] > q_max_tol):
   raise ValueError('joint limit exceeded in source model')
  q_clamped = _clip(pts[:, 1:], q_min_arr, q_max_arr)
  scales = steps_per_degree if isinstance(steps_per_degree, np.ndarray) and steps_per_degree.dtype == _f64 else _asarray(steps_per_degree, dtype=_f64)
  targets_f = _rint(q_clamped * scales)
  if _any(targets_f < -2147483648.0) or _any(targets_f > 2147483647.0):
   raise ValueError('STEP target outside int32')
  targets = targets_f.astype(_int64)
  dt_s = _diff(pts[:, 0])
  intervals_f = _rint(dt_s * 1000000.0)
  if _any(intervals_f < 2000.0) or _any(intervals_f > 60000.0) or _any(intervals_f % 10.0 != 0.0):
   raise ValueError('segment duration must be 2..60 ms on a 10 us grid')
  intervals = intervals_f.astype(_int64)
  intervals_col = intervals[:, None]
  diff_targets = _diff(targets, axis=0)
  inv_intervals_us = 1000000.0 / intervals_col
  rates = diff_targets * inv_intervals_us
  abs_rates = _abs(rates)
  rate_tol = rate_limits + 1e-09
  if _any(abs_rates > rate_tol):
   idx, ax = _where(abs_rates > rate_tol)
   k, a = (int(idx[0]), int(ax[0]))
   raise MotionLimitError('rate', a + 1, pts[k + 1, 0], float(abs_rates[k, a]), rate_limits[a])
  allowance = accel_limits * (intervals_col * 1e-06) + (1000000.0 / intervals_col)
  allowance_tol = allowance + 1e-09
  delta_rates = np.empty_like(rates)
  delta_rates[0] = rates[0]
  delta_rates[1:] = _diff(rates, axis=0)
  abs_delta_rates = _abs(delta_rates)
  if _any(abs_delta_rates > allowance_tol):
   idx, ax = _where(abs_delta_rates > allowance_tol)
   k, a = (int(idx[0]), int(ax[0]))
   raise MotionLimitError('acceleration', a + 1, pts[k + 1, 0], float(abs_delta_rates[k, a]), allowance[k, a])
  if _any(abs_rates[-1] > allowance_tol[-1]):
   ax = int(_where(abs_rates[-1] > allowance_tol[-1])[0][0])
   raise MotionLimitError('acceleration', ax + 1, pts[-1, 0], float(abs_rates[-1, ax]), allowance[-1, ax])
  for i in range(len(intervals)):
   yield (int(intervals[i]), tuple(targets[i + 1].tolist()))
  return
 previous = None
 previous_rate = (0,) * 6
 for point in points:
  if len(point) != 7 or not all((math.isfinite(x) for x in point)):
   raise ValueError('need time and six finite joint angles')
  if previous is None and point[0] != 0:
   raise ValueError('trajectory must start at t=0')
  if any((not lo - 1e-12 <= angle <= hi + 1e-12 for angle, lo, hi in zip(point[1:], Q_MIN_DO, Q_MAX_DO))):
   raise ValueError('joint limit exceeded in source model')
  clamped_angles = tuple((min(hi, max(lo, float(angle))) for angle, lo, hi in zip(point[1:], Q_MIN_DO, Q_MAX_DO)))
  target = tuple((round(clamped_angles[i] * steps_per_degree[i]) for i in range(6)))
  if any((not -2147483648 <= x <= 2147483647 for x in target)):
   raise ValueError('STEP target outside int32')
  if previous is not None:
   interval = round((point[0] - previous[0]) * 1000000)
   if not 2000 <= interval <= 60000 or interval % 10:
    raise ValueError('segment duration must be 2..60 ms on a 10 us grid')
   for axis, (a, b) in enumerate(zip(target, previous[1]), 1):
    if abs(a - b) * 1000000 / interval > rate_limits[axis - 1] + 1e-09:
     raise MotionLimitError('rate', axis, point[0], abs(a - b) * 1000000 / interval, rate_limits[axis - 1])
   rates = tuple(((a - b) * 1000000 / interval for a, b in zip(target, previous[1])))
   allowance = accel_limits * interval / 1000000 + 1000000.0 / interval
   for axis, (a, b) in enumerate(zip(rates, previous_rate), 1):
    if abs(a - b) > allowance[axis - 1] + 1e-09:
     raise MotionLimitError('acceleration', axis, point[0], abs(a - b), allowance[axis - 1])
   previous_rate = rates
   yield (interval, target)
  previous = (point[0], target)
 if previous is not None and any(previous_rate):
  for axis, rate in enumerate(previous_rate, 1):
   if abs(rate) > allowance[axis - 1] + 1e-09:
    raise MotionLimitError('acceleration', axis, previous[0], abs(rate), allowance[axis - 1])
def preflight_jerk_accel_feasibility_check(points, scales, max_rate=50000, max_accel=PLANNING_ACCEL_LIMIT, max_jerk=None, interval_us=30000):
 """Bộ tiền lọc khả thi giải tích jerk-RMS &"""
 _asarray, _f64, _diff, _maximum, _abs, _max, _sqrt, _mean = (np.asarray, np.float64, np.diff, np.maximum, np.abs, np.max, np.sqrt, np.mean)
 source = points if isinstance(points, np.ndarray) and points.dtype == _f64 else _asarray(points, dtype=_f64)
 if source.ndim != 2 or source.shape[1] != 7 or len(source) < 2:
  raise ValueError('Quỹ đạo cần ít nhất 2 điểm và có 7 cột (t, q1..q6)')
 scales_array = scales if isinstance(scales, np.ndarray) and scales.dtype == _f64 else _asarray(scales, dtype=_f64)
 t = source[:, 0]
 dt = _diff(t)
 dt_pos = _maximum(dt, 1e-06)
 T_orig = float(t[-1] - t[0])
 if T_orig <= 0.0:
  raise ValueError('Thời gian quỹ đạo t phải tăng đơn điệu')
 angles = source[:, 1:7]
 d_angles = _diff(angles, axis=0)
 v_deg = d_angles / dt_pos[:, None]
 v_step = v_deg * scales_array[None, :]
 rate_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP')
 accel_limits = _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 max_rate_ratios = _max(_abs(v_step), axis=0) / _maximum(rate_limits, 1e-06)
 scale_factor_rate = float(_max(max_rate_ratios))
 if len(v_step) > 1:
  dt_mid = 0.5 * (dt_pos[:-1] + dt_pos[1:])
  a_step = _diff(v_step, axis=0) / dt_mid[:, None]
  abs_a_step = _abs(a_step)
  max_accel_ratios = _max(abs_a_step, axis=0) / _maximum(accel_limits, 1e-06)
  scale_factor_accel = float(_sqrt(_max(max_accel_ratios)))
  peak_accel = float(_max(abs_a_step))
  if len(a_step) > 1:
   dt_jerk = _maximum(dt_pos[1:-1], 1e-06)
   jerk = _diff(a_step, axis=0) / dt_jerk[:, None]
   rms_jerk = float(_sqrt(_mean(jerk * jerk)))
  else:
   rms_jerk = 0.0
 else:
  scale_factor_accel = 1.0
  peak_accel = 0.0
  rms_jerk = 0.0
 scale_factor = max(1.0, scale_factor_rate, scale_factor_accel)
 t_min = T_orig * scale_factor
 n_min = max(1, math.ceil(t_min * 1000000 / interval_us))
 return {'t_min_s': t_min, 'n_min_segments': n_min, 'scale_factor': scale_factor, 'peak_accel_step_s2': peak_accel, 'rms_jerk_step_s3': rms_jerk, 'is_immediately_feasible': bool(scale_factor <= 1.0 + 1e-06)}
def fit_timing(points, scales, max_points=100000, interval_us=30000, max_duration_s=None, max_rate=50000, max_accel=PLANNING_ACCEL_LIMIT, *, allow_above_hardware=False, _ceil=math.ceil):
 """Find the first feasible uniform timing o"""
 _asarray, _f64, _all, _any, _isfinite, _diff, _ptp, _rint, _flatnonzero, _ascontig = (np.asarray, np.float64, np.all, np.any, np.isfinite, np.diff, np.ptp, np.rint, np.flatnonzero, np.ascontiguousarray)
 _q_min_arr_c, _q_max_arr_c, _, _ = _get_q_limit_arrays()
 source = points if isinstance(points, np.ndarray) and points.dtype == _f64 else _asarray(points, dtype=_f64)
 if source.ndim != 2 or source.shape[1] != 7 or len(source) < 2 or (not _all(_isfinite(source))) or (source[0, 0] != 0) or _any(_diff(source[:, 0]) <= 0):
  raise ValueError('Quỹ đạo cần ít nhất hai điểm và thời gian tăng từ 0')
 if not 2000 <= interval_us <= 60000 or interval_us % 10:
  raise ValueError('Bước lấy mẫu phải từ 2 đến 60 ms và chia hết cho 10 us')
 minimum_segments = max(1, _ceil(source[-1, 0] * 1000000 / interval_us))
 scales_array = scales if isinstance(scales, np.ndarray) and scales.dtype == _f64 else _asarray(scales, dtype=_f64)
 if scales_array.shape != (6,) or not _all(_isfinite(scales_array)) or _any(scales_array <= 0):
  raise ValueError('calibration required')
 from .thong_so_robot import Q_MIN_DO, Q_MAX_DO
 q_min_fit = _q_min_arr_c if (Q_MIN_DO is _TS_Q_MIN_DO) else Q_MIN_DO
 q_max_fit = _q_max_arr_c if (Q_MAX_DO is _TS_Q_MAX_DO) else Q_MAX_DO
 if _any(source[:, 1:] < q_min_fit) or _any(source[:, 1:] > q_max_fit):
  raise ValueError('joint limit exceeded in source model')
 rate_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP')
 accel_limits = _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 if not allow_above_hardware:
  _check_firmware_caps(rate_limits, accel_limits)
 allowance = accel_limits * interval_us / 1000000 + 1000000.0 / interval_us
 src_t = _ascontig(source[:, 0], dtype=_f64)
 src_q = _ascontig(source[:, 1:], dtype=_f64)
 inv_dt_src = 1.0 / _diff(src_t)
 dq_src = _diff(src_q, axis=0)
 n_seg_src = len(src_t) - 2
 src_t_end = float(src_t[-1])
 dt_s = interval_us / 1000000
 rate_step_cap = rate_limits * interval_us
 allowance_tol = allowance + 1e-09
 cont_allowance_tol = allowance_tol[None, :]
 def candidate_for(segment_count):
  _arange, _clip, _searchsorted, _int64 = (np.arange, np.clip, np.searchsorted, np.int64)
  if segment_count + 1 > max_points:
   raise ValueError('Tự tính T cần quá 100000 mẫu; kiểm tra lại đường đi hoặc tỉ số STEP/độ')
  total = segment_count * dt_s
  times = _arange(segment_count + 1, dtype=_f64) * dt_s
  original_times = times * (src_t_end / total)
  idx = _clip(_searchsorted(src_t, original_times, side='right') - 1, 0, n_seg_src)
  alpha = _clip((original_times - src_t[idx]) * inv_dt_src[idx], 0.0, 1.0)
  angles = src_q[idx] + alpha[:, None] * dq_src[idx]
  angles[0], angles[-1] = (src_q[0], src_q[-1])
  steps_float = _rint(angles * scales_array)
  if _any(steps_float < -2147483648.0) or _any(steps_float > 2147483647.0):
   raise ValueError('STEP target outside int32')
  targets = steps_float.astype(_int64)
  return (times, angles, targets)
 def checked_candidate(segment_count):
  _arange, _clip, _searchsorted, _abs, _int64 = (np.arange, np.clip, np.searchsorted, np.abs, np.int64)
  if segment_count + 1 > max_points:
   raise ValueError('Tự tính T cần quá 100000 mẫu; kiểm tra lại đường đi hoặc tỉ số STEP/độ')
  total = segment_count * dt_s
  original_times = _arange(segment_count + 1, dtype=_f64)
  original_times *= dt_s
  original_times *= src_t_end / total
  idx = _clip(_searchsorted(src_t, original_times, side='right') - 1, 0, n_seg_src)
  alpha = _clip((original_times - src_t[idx]) * inv_dt_src[idx], 0.0, 1.0)
  buf = src_q[idx] + alpha[:, None] * dq_src[idx]
  buf[0], buf[-1] = (src_q[0], src_q[-1])
  buf *= scales_array
  cont_rates = _diff(buf, axis=0) / dt_s
  if _any(_abs(cont_rates[0]) > cont_allowance_tol) or _any(_abs(cont_rates[-1]) > cont_allowance_tol):
   return False
  if len(cont_rates) > 1 and _any(_abs(_diff(cont_rates, axis=0)) > cont_allowance_tol):
   return False
  _rint(buf, out=buf)
  if _any(buf < -2147483648.0) or _any(buf > 2147483647.0):
   raise ValueError('STEP target outside int32')
  targets = buf.astype(_int64)
  deltas = _diff(targets, axis=0)
  if _any(_abs(deltas) * 1000000 > rate_step_cap):
   return False
  rates = deltas * 1000000 / interval_us
  if _any(_abs(rates[0]) > allowance_tol) or _any(_abs(rates[-1]) > allowance_tol):
   return False
  if len(rates) > 1 and _any(_abs(_diff(rates, axis=0)) > allowance_tol):
   return False
  return True
 est_bounds = estimate_phase_bottleneck_bounds_fast(source, scales_array, max_rate=rate_limits, max_accel=accel_limits, interval_us=interval_us, safety_factor=0.75)
 smart_start = max(minimum_segments, est_bounds['min_segments_safe'])
 if max_duration_s is not None:
  if not math.isfinite(max_duration_s) or max_duration_s <= 0:
   raise ValueError('Giới hạn thời gian tìm lịch phải dương')
  upper = min(max_points - 1, math.floor(max_duration_s * 1000000 / interval_us))
  if upper < minimum_segments:
   raise ValueError('Không có lịch ngắn hơn ứng viên hiện tại')
  if not checked_candidate(upper):
   raise ValueError('Không có lịch ngắn hơn ứng viên hiện tại')
  if smart_start > upper or checked_candidate(smart_start):
   smart_start = minimum_segments
 else:
  if smart_start > minimum_segments and smart_start < max_points and checked_candidate(smart_start):
   smart_start = minimum_segments
  elif smart_start >= max_points:
   smart_start = minimum_segments
  upper = smart_start
  step = 1
  while not checked_candidate(upper):
   if upper >= max_points - 1:
    raise ValueError('Tự tính T cần quá 100000 mẫu; kiểm tra lại đường đi hoặc tỉ số STEP/độ')
   smart_start = upper + 1
   upper = min(max_points - 1, max(upper + 1, upper + step))
   step = min(step * 2, 4096)
 lo_b, hi_b = (smart_start, upper)
 while lo_b < hi_b:
  mid_b = (lo_b + hi_b) // 2
  if checked_candidate(mid_b):
   hi_b = mid_b
  else:
   lo_b = mid_b + 1
 best = hi_b
 for count in range(max(smart_start, best - 4), best):
  if checked_candidate(count):
   best = count
   break
 upper = best
 times, angles, _ = candidate_for(upper)
 points = list(zip(times.tolist(), *angles.T.tolist()))
 return (points, list(to_segments(points, scales, max_rate=rate_limits, max_accel=accel_limits, allow_above_hardware=allow_above_hardware)))
def _quintic_transition(start, target, scales, max_rate, max_accel, interval_us=30000, *, allow_above_hardware=False, _ceil=math.ceil):
 """Build the quickest quantized, zero-veloc"""
 _asarray, _f64, _int64, _abs, _rint, _flatnonzero, _all, _any, _max, _sqrt, _zeros, _arange, _diff, _maximum, _where = (np.asarray, np.float64, np.int64, np.abs, np.rint, np.flatnonzero, np.all, np.any, np.max, np.sqrt, np.zeros, np.arange, np.diff, np.maximum, np.where)
 start_arr = start if isinstance(start, np.ndarray) and start.dtype == _f64 else _asarray(start, dtype=_f64)
 target_arr = target if isinstance(target, np.ndarray) and target.dtype == _f64 else _asarray(target, dtype=_f64)
 scales_arr = scales if isinstance(scales, np.ndarray) and scales.dtype == _f64 else _asarray(scales, dtype=_f64)
 delta_steps = _abs(_rint(target_arr * scales_arr) - _rint(start_arr * scales_arr))
 rate = _axis_limits(max_rate, 'Giới hạn tốc độ STEP')
 accel = _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 if not allow_above_hardware:
  _check_firmware_caps(rate, accel)
 allowance = accel * interval_us / 1000000 + 1000000.0 / interval_us
 if _all(delta_steps == 0):
  points = [(0.0, *map(float, start_arr)), (0.002, *map(float, target_arr))]
  segments = list(to_segments(points, scales, max_rate=rate, max_accel=accel, allow_above_hardware=allow_above_hardware))
  return (points, segments)
 min_rate_for_grid = 1000000.0 / 60000.0
 low_rate = _flatnonzero((delta_steps >= 1) & (rate < min_rate_for_grid - 1e-09))
 if len(low_rate):
  axes_lr = ', '.join(str(int(a) + 1) for a in low_rate)
  raise ValueError(f'Trục {axes_lr}: giới hạn motor quá thấp cho lưới chuyển tiếp 60 ms: một STEP/đoạn cần ít nhất {min_rate_for_grid:.2f} STEP/s')
 if float(np.min(rate[delta_steps >= 1])) < 1000000.0 / interval_us - 1e-09:
  req_us = int(math.ceil(1000000.0 / max(float(np.min(rate[delta_steps >= 1])), 1e-09) / 10.0)) * 10
  interval_us = min(60000, max(interval_us, req_us))
  allowance = accel * interval_us / 1000000 + 1000000.0 / interval_us
 duration = max(0.06, float(_max(1.875 * delta_steps / rate)), float(_max(_sqrt(5.7735026919 * delta_steps / accel))))
 ticks_lo = max(2, _ceil(duration * 1000000 / interval_us))
 dq = target_arr - start_arr
 dt_s = interval_us / 1000000
 inv_dt = 1000000.0 / interval_us
 rate_step_cap = rate * interval_us + 1e-09
 rate_step_cap_2d = rate_step_cap[None, :]
 cont_rate_tol_2d = (rate + 1e-09)[None, :]
 allowance_tol = allowance + 1e-09
 allowance_tol_2d = allowance_tol[None, :]
 cont_allowance_tol = allowance_tol
 cont_allowance_tol_2d = cont_allowance_tol[None, :]
 start_2d = start_arr[None, :]
 dq_2d = dq[None, :]
 zero_row = _zeros((1, 6), dtype=_f64)
 def _eval_ticks(tk):
  times = _arange(tk + 1, dtype=_f64) * dt_s
  u = times / times[-1]
  blend = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
  angles = start_2d + blend[:, None] * dq_2d
  angles[0], angles[-1] = (start_arr, target_arr)
  cont_steps = angles * scales_arr
  cont_rates = _diff(cont_steps, axis=0) * inv_dt
  if _any(_abs(cont_rates) > cont_rate_tol_2d):
   return None
  cont_changes = _diff(cont_rates, axis=0, prepend=zero_row)
  if _any(_abs(cont_changes) > cont_allowance_tol_2d) or _any(_abs(cont_rates[-1]) > cont_allowance_tol):
   return None
  targets = _rint(cont_steps).astype(_int64)
  deltas = _diff(targets, axis=0)
  if _any(_abs(deltas) * 1000000 > rate_step_cap_2d):
   return None
  rates_step = deltas * inv_dt
  changes = _diff(rates_step, axis=0, prepend=zero_row)
  if _any(_abs(changes) > allowance_tol_2d) or _any(_abs(rates_step[-1]) > allowance_tol):
   return None
  return (times, angles)
 lo = ticks_lo
 hi = lo
 step = 1
 res_hi = _eval_ticks(hi)
 while res_hi is None and hi < ticks_lo + 10000:
  lo = hi + 1
  hi = min(ticks_lo + 10000, hi + step)
  step = min(step * 2, 1024)
  res_hi = _eval_ticks(hi)
 if res_hi is not None:
  while lo < hi:
   mid = (lo + hi) // 2
   res_mid = _eval_ticks(mid)
   if res_mid is not None:
    hi = mid
    res_hi = res_mid
   else:
    lo = mid + 1
  for tk_check in range(max(ticks_lo, hi - 3), hi):
   res_c = _eval_ticks(tk_check)
   if res_c is not None:
    hi = tk_check
    res_hi = res_c
    break
  for tk in range(hi, ticks_lo + 10001):
   res_cur = res_hi if tk == hi else _eval_ticks(tk)
   if res_cur is None:
    continue
   times, angles = res_cur
   points = list(zip(times.tolist(), *angles.T.tolist()))
   try:
    segments = list(to_segments(points, scales, max_rate=rate, max_accel=accel, allow_above_hardware=allow_above_hardware))
    return (points, segments)
   except MotionLimitError:
    continue
 raise ValueError('Không tìm được đoạn chuyển tiếp d/d2 thỏa giới hạn sáu trục')
def _scurve_cruise_u(w_norm, ramp_frac=0.18):
 """Normalized C2 S-Curve with constant-speed cruise phase: u(0)=0, u(1)=1, v(0)=a(0)=v(1)=a(1)=0."""
 _asarray, _f64, _clip, _where = (np.asarray, np.float64, np.clip, np.where)
 w = w_norm if isinstance(w_norm, np.ndarray) and w_norm.dtype == _f64 else _asarray(w_norm, dtype=_f64)
 w_c = _clip(w, 0.0, 1.0)
 r = float(_clip(ramp_frac, 0.05, 0.5))
 if r >= 0.499999:
  u = w_c * w_c * w_c * (10.0 + w_c * (-15.0 + 6.0 * w_c))
 else:
  inv_r = 1.0 / r
  xi_a = _clip(w_c * inv_r, 0.0, 1.0)
  xi_d = _clip((1.0 - w_c) * inv_r, 0.0, 1.0)
  int_a = r * (xi_a * xi_a * xi_a * xi_a) * (2.5 + xi_a * (-3.0 + xi_a))
  int_c = 0.5 * r + (w_c - r)
  int_d = (1.0 - r) - r * (xi_d * xi_d * xi_d * xi_d) * (2.5 + xi_d * (-3.0 + xi_d))
  u = _where(w_c < r, int_a, _where(w_c <= 1.0 - r, int_c, int_d)) / (1.0 - r)
 u = _clip(u, 0.0, 1.0)
 if u.ndim >= 1 and len(u) >= 2:
  if w_c[0] <= 0.0:
   u[0] = 0.0
  if w_c[-1] >= 1.0:
   u[-1] = 1.0
 return u
def _build_lookahead_arclength_u(w_norm, knot_u, q_deg, p_xyz=None, ramp_frac=0.18, v_floor=0.28):
 """Curvature & sharp-corner velocity look-ahead combined with C2 S-Curve cruise profile."""
 u_span = float(len(q_deg) - 1)
 if len(q_deg) < 3 or len(w_norm) < 3:
  u_out = u_span * _scurve_cruise_u(w_norm, ramp_frac=ramp_frac)
  u_out[0], u_out[-1] = (0.0, u_span)
  return u_out
 n_knots = len(q_deg)
 v_cap = np.ones(n_knots, dtype=np.float64)
 du_knot = np.maximum(np.diff(knot_u), 1e-06)
 dq_knot = np.diff(q_deg, axis=0)
 slope_q = dq_knot / du_knot[:, None]
 d_slope = np.abs(np.diff(slope_q, axis=0))
 ds_mid = 0.5 * (du_knot[:-1] + du_knot[1:])
 kappa_q = np.max(d_slope, axis=1) / np.maximum(ds_mid, 1e-06)
 med_kappa = float(np.median(kappa_q)) if len(kappa_q) else 0.0
 ref_kappa = max(med_kappa * 4.0, 12.0)
 if p_xyz is not None and len(p_xyz) == n_knots:
  dp = np.diff(p_xyz, axis=0)
  dp_norm = np.maximum(np.linalg.norm(dp, axis=1), 1e-09)
  u_vec = dp / dp_norm[:, None]
  cos_th = np.clip(np.sum(u_vec[:-1] * u_vec[1:], axis=1), -1.0, 1.0)
 else:
  dq_norm = np.maximum(np.linalg.norm(dq_knot, axis=1), 1e-09)
  u_vec = dq_knot / dq_norm[:, None]
  cos_th = np.clip(np.sum(u_vec[:-1] * u_vec[1:], axis=1), -1.0, 1.0)
 for k in range(1, n_knots - 1):
  c_val = float(cos_th[k - 1])
  kq_val = float(kappa_q[k - 1])
  f_corner = 1.0
  if c_val <= 0.15:
   v_sharp = max(0.03, min(float(v_floor) * 0.14, 0.04))
   t_sharp = min(1.0, max(0.0, (0.15 - c_val) / 0.15))
   f_corner = v_sharp + (max(0.08, float(v_floor) * 0.45) - v_sharp) * (1.0 - t_sharp)
  elif c_val < 0.92:
   turn_severity = min(1.0, max(0.0, (0.92 - c_val) / 0.77))
   v_mid_floor = max(0.08, min(float(v_floor), 0.18))
   f_corner = max(v_mid_floor, 1.0 - (1.0 - v_mid_floor) * (turn_severity * turn_severity * (3.0 - 2.0 * turn_severity)))
  f_curv = 1.0 / math.sqrt(1.0 + max(0.0, kq_val / ref_kappa) ** 2)
  v_cap[k] = min(1.0, f_corner, max(min(float(v_floor), f_corner), f_curv))
 if p_xyz is not None and len(p_xyz) == n_knots:
  dp_xy = np.hypot(dp[:, 0], dp[:, 1])
  dp_z = np.abs(dp[:, 2])
  for k in range(1, n_knots - 1):
   z_to_xy = (dp_z[k - 1] > 1.8 * dp_xy[k - 1]) and (dp_xy[k] > 1.8 * dp_z[k])
   xy_to_z = (dp_xy[k - 1] > 1.8 * dp_z[k - 1]) and (dp_z[k] > 1.8 * dp_xy[k])
   if z_to_xy or xy_to_z:
    v_cap[k] = min(v_cap[k], 0.032)
    if k - 1 >= 1:
     v_cap[k - 1] = min(v_cap[k - 1], 0.08)
    if k + 1 < n_knots - 1:
     v_cap[k + 1] = min(v_cap[k + 1], 0.08)
  for k in range(1, n_knots - 2):
   z_to_xy_2 = (dp_z[k - 1] > 1.8 * dp_xy[k - 1]) and (dp_xy[k + 1] > 1.8 * dp_z[k + 1])
   xy_to_z_2 = (dp_xy[k - 1] > 1.8 * dp_z[k - 1]) and (dp_z[k + 1] > 1.8 * dp_xy[k + 1])
   c_2step = float(np.sum(u_vec[k - 1] * u_vec[k + 1]))
   if z_to_xy_2 or xy_to_z_2 or c_2step <= 0.15:
    v_cap[k] = min(v_cap[k], 0.032)
    v_cap[k + 1] = min(v_cap[k + 1], 0.032)
    if k - 1 >= 1:
     v_cap[k - 1] = min(v_cap[k - 1], 0.09)
    if k + 2 < n_knots - 1:
     v_cap[k + 2] = min(v_cap[k + 2], 0.09)
 if np.all(v_cap >= 0.995):
  u_out = u_span * _scurve_cruise_u(w_norm, ramp_frac=ramp_frac)
  u_out[0], u_out[-1] = (0.0, u_span)
  return u_out
 a_lat = 0.08 + 2.4 / max(u_span, 4.0)
 for k in range(1, n_knots):
  v_cap[k] = min(v_cap[k], math.sqrt(v_cap[k - 1] * v_cap[k - 1] + 2.0 * a_lat * du_knot[k - 1]))
 for k in range(n_knots - 2, -1, -1):
  v_cap[k] = min(v_cap[k], math.sqrt(v_cap[k + 1] * v_cap[k + 1] + 2.0 * a_lat * du_knot[k]))
 if n_knots >= 5:
  v_smooth = v_cap.copy()
  n_sp = 4 if n_knots >= 80 else 2
  for _sp in range(n_sp):
   v_nb = 0.25 * v_smooth[:-2] + 0.50 * v_smooth[1:-1] + 0.25 * v_smooth[2:]
   v_smooth[1:-1] = np.where(v_cap[1:-1] < 0.06, np.minimum(v_smooth[1:-1], v_nb), 0.50 * v_smooth[1:-1] + 0.50 * v_nb)
  v_cap = np.clip(v_smooth, 0.025, 1.0)
 w_c = np.clip(np.asarray(w_norm, dtype=np.float64), 0.0, 1.0)
 r = float(np.clip(ramp_frac, 0.05, 0.5))
 u_grid = np.unique(np.concatenate([np.linspace(0.0, u_span, max(512, n_knots * 16), dtype=np.float64), np.clip(np.asarray(knot_u, dtype=np.float64), 0.0, u_span)]))
 if n_knots >= 3 and np.all(np.diff(knot_u) > 0.0):
  try:
   from scipy.interpolate import PchipInterpolator
   v_grid_raw = PchipInterpolator(knot_u, v_cap)(u_grid)
  except Exception:
   v_grid_raw = np.interp(u_grid, knot_u, v_cap)
 else:
  v_grid_raw = np.interp(u_grid, knot_u, v_cap)
 v_grid = np.maximum(v_grid_raw, 0.025)
 du_grid = np.diff(u_grid)
 inv_v = 1.0 / v_grid
 g_cum = np.empty(len(u_grid), dtype=np.float64)
 g_cum[0] = 0.0
 np.cumsum(0.5 * (inv_v[:-1] + inv_v[1:]) * du_grid, out=g_cum[1:])
 g_norm = g_cum / max(float(g_cum[-1]), 1e-300)
 g_norm[0], g_norm[-1] = (0.0, 1.0)
 s_target = _scurve_cruise_u(w_c, ramp_frac=r)
 u_out = np.interp(s_target, g_norm, u_grid)
 np.clip(u_out, 0.0, u_span, out=u_out)
 u_out[0], u_out[-1] = (0.0, u_span)
 return u_out
def excel_cycle(path, spacing_mm=2.0, dt_s=0.03, *, steps_per_degree, info=None, max_rate=50000, max_accel=PLANNING_ACCEL_LIMIT, allow_above_hardware=False, raw_data=None, _isfinite=math.isfinite):
 """Plan home→Excel path→home; only d1 uses"""
 from . import trajectory_legacy as old
 _ascontig, _f64, _int64, _all, _any, _diff, _allclose, _degrees, _clip = (np.ascontiguousarray, np.float64, np.int64, np.all, np.any, np.diff, np.allclose, np.degrees, np.clip)
 _q_min_arr_c, _q_max_arr_c, _, _ = _get_q_limit_arrays()
 if dt_s is None or isinstance(dt_s, bool):
  raise ValueError('Chu kỳ lấy mẫu phải từ 2 đến 60 ms, theo lưới 10 µs')
 try:
  dt_s = float(dt_s.strip().replace(',', '.')) if isinstance(dt_s, str) else float(dt_s)
 except (TypeError, ValueError, OverflowError) as exc:
  raise ValueError('Chu kỳ lấy mẫu phải từ 2 đến 60 ms, theo lưới 10 µs') from exc
 if not _isfinite(dt_s) or not 0.002 <= dt_s <= 0.06 or abs(dt_s * 1000000 % 10) > 1e-06:
  raise ValueError('Chu kỳ lấy mẫu phải từ 2 đến 60 ms, theo lưới 10 µs')
 if spacing_mm is None or isinstance(spacing_mm, bool):
  raise ValueError('Bước d1 phải là số mm dương')
 try:
  spacing_mm = float(spacing_mm.strip().replace(',', '.')) if isinstance(spacing_mm, str) else float(spacing_mm)
 except (TypeError, ValueError, OverflowError) as exc:
  raise ValueError('Bước d1 phải là số mm dương') from exc
 if spacing_mm <= 0 or not _isfinite(spacing_mm):
  raise ValueError('Bước d1 phải là số mm dương')
 rates = _axis_limits(max_rate, 'Giới hạn tốc độ STEP')
 accels = _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 if not allow_above_hardware:
  _check_firmware_caps(rates, accels)
 if raw_data is not None and (isinstance(raw_data, dict) and ('csv_points' in raw_data or 'points' in raw_data) or ((isinstance(raw_data, (list, tuple, np.ndarray)) or hasattr(raw_data, '__array__') or type(raw_data).__name__ == 'TrajectoryPoints') and hasattr(raw_data, '__len__') and (len(raw_data) > 0) and hasattr(raw_data[0], '__len__') and (len(raw_data[0]) >= 7))):
  pts = raw_data.get('csv_points', raw_data.get('points')) if isinstance(raw_data, dict) else raw_data
  raw = old._csv_points_to_raw(pts)
 elif raw_data is not None:
  raw = raw_data
 elif path and str(path).lower().endswith('.csv'):
  pts = load_csv(path)
  raw = old._csv_points_to_raw(pts)
 else:
  raw = old.doc_d1_realtime_excel(path)
 if info is not None:
  info.update(worksheet=raw['worksheet'], xyz_columns=raw['xyz_columns'], removed_duplicate_rows=raw['removed_duplicate_rows'], input_points=len(raw['input_P']))
 raw_p_arr = _ascontig(raw['input_P'], dtype=_f64)
 raw_rpy_arr = _ascontig(raw['input_RPY'], dtype=_f64)
 raw_rows_arr = _ascontig(raw['input_rows'], dtype=_int64)
 if raw_p_arr.ndim != 2 or raw_p_arr.shape[1] != 3 or raw_rpy_arr.shape != raw_p_arr.shape or len(raw_p_arr) < 2:
  raise old.LoiNhap('Quỹ đạo D2 cần ít nhất 2 điểm XYZ/RPY phân biệt hợp lệ')
 if not _all(np.isfinite(raw_p_arr)) or not _all(np.isfinite(raw_rpy_arr)):
  raise old.LoiNhap('Dữ liệu quỹ đạo D2 chứa giá trị NaN hoặc Inf không hợp lệ')
 _dp_raw = _diff(raw_p_arr, axis=0)
 _dsq_raw = _dp_raw[:, 0] ** 2 + _dp_raw[:, 1] ** 2 + _dp_raw[:, 2] ** 2
 if _any(_dsq_raw < 1e-18):
  _keep_idx = [0]
  _dup_rows = list(raw.get('removed_duplicate_rows', []))
  for _k in range(1, len(raw_p_arr)):
   _d2k = (raw_p_arr[_k, 0] - raw_p_arr[_keep_idx[-1], 0]) ** 2 + (raw_p_arr[_k, 1] - raw_p_arr[_keep_idx[-1], 1]) ** 2 + (raw_p_arr[_k, 2] - raw_p_arr[_keep_idx[-1], 2]) ** 2
   if _d2k < 1e-18:
    if not _allclose(raw_rpy_arr[_k], raw_rpy_arr[_keep_idx[-1]], atol=1e-09, rtol=0.0):
     raise old.LoiNhap(f'Hàng {int(raw_rows_arr[_k])}: trùng tọa độ XYZ nhưng đổi góc RPY; không thể nội suy tiếp tuyến dài 0')
    _dup_rows.append(int(raw_rows_arr[_k]))
   else:
    _keep_idx.append(_k)
  raw_p_arr = _ascontig(raw_p_arr[_keep_idx], dtype=_f64)
  raw_rpy_arr = _ascontig(raw_rpy_arr[_keep_idx], dtype=_f64)
  raw_rows_arr = _ascontig(raw_rows_arr[_keep_idx], dtype=_int64)
  if len(raw_p_arr) < 2:
   raise old.LoiNhap('Quỹ đạo D2 sau khi lọc điểm trùng chỉ còn ít hơn 2 điểm phân biệt')
  raw = dict(raw)
  raw['input_P'] = raw_p_arr
  raw['input_RPY'] = raw_rpy_arr
  raw['input_rows'] = raw_rows_arr.tolist()
  raw['removed_duplicate_rows'] = _dup_rows
  if info is not None:
   info['removed_duplicate_rows'] = _dup_rows
   info['input_points'] = len(raw_p_arr)
 q_nha_tuple = tuple((float(x) for x in old.Q_NHA))
 raw_ik_key = _digest_arrays_blake2b(raw_p_arr, raw_rpy_arr, extra=(q_nha_tuple,))
 if raw_ik_key in _CACHE_EXCEL_RAW_IK_OK:
  _CACHE_EXCEL_RAW_IK_OK[raw_ik_key] = _CACHE_EXCEL_RAW_IK_OK.pop(raw_ik_key)
 else:
  _, raw_errors, raw_jumps = old.giai_ik(raw['input_P'], raw['input_RPY'], old.Q_NHA)
  old._bao_loi_ik(None, raw['input_P'], raw_errors, raw_jumps)
  while len(_CACHE_EXCEL_RAW_IK_OK) >= _MAX_EXCEL_KINEMATICS_CACHE:
   del _CACHE_EXCEL_RAW_IK_OK[next(iter(_CACHE_EXCEL_RAW_IK_OK))]
  _CACHE_EXCEL_RAW_IK_OK[raw_ik_key] = True
 stroke_key = _digest_arrays_blake2b(raw_rows_arr, extra=(raw_ik_key, float(spacing_mm)))
 if stroke_key in _CACHE_EXCEL_STROKE_SPLINE:
  cached_stroke = _CACHE_EXCEL_STROKE_SPLINE.pop(stroke_key)
  _CACHE_EXCEL_STROKE_SPLINE[stroke_key] = cached_stroke
  data, q_deg, dense_u, smooth_q = cached_stroke
 else:
  data = old.tao_d1_theo_buoc(raw['input_P'], raw['input_RPY'], raw['input_rows'], spacing_mm)
  q, errors, jumps = old.giai_ik(data['P'], data['RPY'], old.Q_NHA)
  old._bao_loi_ik(None, data['P'], errors, jumps)
  q_deg = _degrees(q)
  if len(q_deg) < 2 or not _all(np.isfinite(q_deg)):
   raise ValueError('Đoạn Excel d1 cần ít nhất hai điểm IK hữu hạn')
  from .thong_so_robot import Q_MAX_DO, Q_MIN_DO
  q_min_do_arr = _q_min_arr_c if (Q_MIN_DO is _TS_Q_MIN_DO) else np.asarray(Q_MIN_DO, dtype=_f64)
  q_max_do_arr = _q_max_arr_c if (Q_MAX_DO is _TS_Q_MAX_DO) else np.asarray(Q_MAX_DO, dtype=_f64)
  if _all((q_deg >= q_min_do_arr - 1e-09) & (q_deg <= q_max_do_arr + 1e-09)):
   q_deg = _clip(q_deg, q_min_do_arr, q_max_do_arr)
  d2_dists_arr = data.get('distances')
  if d2_dists_arr is None and len(data['P']) > 1:
   d2_dists_arr = np.linalg.norm(np.diff(data['P'], axis=0), axis=1)
  if d2_dists_arr is not None and len(d2_dists_arr) == len(q_deg) - 1:
   q_chords = np.linalg.norm(np.diff(q_deg, axis=0), axis=1)
   seg_ds = np.maximum(np.asarray(d2_dists_arr, dtype=float), np.maximum(q_chords * 1e-03, 1e-06))
   knot_s = np.empty(len(q_deg), dtype=float)
   knot_s[0] = 0.0
   np.cumsum(seg_ds, out=knot_s[1:])
   knot_u = knot_s * ((len(q_deg) - 1) / max(float(knot_s[-1]), 1e-12))
   knot_u[-1] = float(len(q_deg) - 1)
  else:
   knot_u = np.arange(len(q_deg), dtype=float)
  dense_count = (len(q_deg) - 1) * 10 + 1
  if dense_count > 100000:
   raise ValueError('Đường d1 cần quá 100000 điểm trung gian; tăng bước d1 mm')
  dense_u = np.linspace(0.0, len(q_deg) - 1, dense_count)
  u_span = float(len(q_deg) - 1)
  w_norm = dense_u / max(u_span, 1.0)
  ramp_frac_d2 = 0.2 if len(q_deg) >= 8 else 0.32 if len(q_deg) >= 4 else 0.5
  u_c2 = _build_lookahead_arclength_u(w_norm, knot_u, q_deg, p_xyz=data.get('P'), ramp_frac=ramp_frac_d2)
  u_c2[0], u_c2[-1] = (0.0, u_span)
  if len(q_deg) >= 3:
   has_sharp_corner = False
   if data.get('P') is not None and len(data['P']) == len(q_deg):
    _dp_c = np.diff(data['P'], axis=0)
    _dn_c = np.maximum(np.linalg.norm(_dp_c, axis=1), 1e-09)
    _uv_c = _dp_c / _dn_c[:, None]
    _cth_c = np.sum(_uv_c[:-1] * _uv_c[1:], axis=1)
    has_sharp_corner = bool(np.any(_cth_c < 0.75))
   if has_sharp_corner and np.all(np.diff(knot_u) > 0.0):
    from scipy.interpolate import PchipInterpolator
    smooth_q = PchipInterpolator(knot_u, q_deg, axis=0)(u_c2)
   else:
    from scipy.interpolate import make_interp_spline
    d1_spline = make_interp_spline(knot_u, q_deg, k=min(3, len(q_deg) - 1), axis=0)
    smooth_q = d1_spline(u_c2)
   smooth_q[0], smooth_q[-1] = (q_deg[0], q_deg[-1])
  else:
   smooth_q = q_deg[0] + (u_c2 / max(u_span, 1.0))[:, None] * (q_deg[-1] - q_deg[0])
  if len(q_deg) >= 3 and np.all((q_deg >= q_min_do_arr) & (q_deg <= q_max_do_arr)):
   lim_over = (np.min(smooth_q, axis=0) < q_min_do_arr) | (np.max(smooth_q, axis=0) > q_max_do_arr)
   q_lo = np.min(q_deg, axis=0) - 0.5
   q_hi = np.max(q_deg, axis=0) + 0.5
   runge_over = (np.min(smooth_q, axis=0) < q_lo) | (np.max(smooth_q, axis=0) > q_hi)
   if not np.any(runge_over):
    idx_seg = np.clip(np.searchsorted(knot_u, u_c2, side='right') - 1, 0, len(q_deg) - 2)
    seg_lo = np.minimum(q_deg[idx_seg], q_deg[idx_seg + 1]) - 0.5
    seg_hi = np.maximum(q_deg[idx_seg], q_deg[idx_seg + 1]) + 0.5
    runge_over = np.any((smooth_q < seg_lo) | (smooth_q > seg_hi), axis=0)
   bad_axes = np.flatnonzero(lim_over | runge_over)
   if len(bad_axes):
    from scipy.interpolate import PchipInterpolator
    for ax_j in bad_axes:
     j_int = int(ax_j)
     smooth_q[:, j_int] = np.clip(PchipInterpolator(knot_u, q_deg[:, j_int])(u_c2), q_min_do_arr[j_int], q_max_do_arr[j_int])
    smooth_q[0], smooth_q[-1] = (q_deg[0], q_deg[-1])
  if stroke_key is not None:
   while len(_CACHE_EXCEL_STROKE_SPLINE) >= _MAX_EXCEL_KINEMATICS_CACHE:
    del _CACHE_EXCEL_STROKE_SPLINE[next(iter(_CACHE_EXCEL_STROKE_SPLINE))]
   _CACHE_EXCEL_STROKE_SPLINE[stroke_key] = ({'P': data['P']}, q_deg, dense_u, smooth_q)
 home = np.asarray(old.Q_NHA, dtype=float)
 scales = np.asarray(steps_per_degree, dtype=float)
 if scales.shape != (6,) or not np.all(np.isfinite(scales)) or np.any(scales <= 0):
  raise ValueError('Cần hệ số STEP/độ của 6 trục để lập lịch')
 dt_us = round(dt_s * 1000000)
 if dt_us >= 20000 and float(np.min(rates)) >= 15000.0 and float(np.min(accels)) >= 3000.0 and len(q_deg) >= 8:
  _dp_dt = np.diff(data['P'], axis=0) if data.get('P') is not None and len(data['P']) >= 3 else None
  if _dp_dt is not None:
   _dn_dt = np.maximum(np.linalg.norm(_dp_dt, axis=1), 1e-09)
   _uv_dt = _dp_dt / _dn_dt[:, None]
   if bool(np.any(np.sum(_uv_dt[:-1] * _uv_dt[1:], axis=1) < 0.75)):
    dt_us = 10000
 d_points, d_segments = _quintic_transition(home, q_deg[0], scales, rates, accels, dt_us, allow_above_hardware=allow_above_hardware)
 seed_step_s = 0.003
 d1_source = np.column_stack((dense_u * seed_step_s, smooth_q))
 d1_dt_us = dt_us
 if dt_us < 60000:
  q_ptp_steps = np.ptp(smooth_q, axis=0) * scales
  slow_mask = (q_ptp_steps > 0.5) & (q_ptp_steps <= 6.0)
  if np.any(slow_mask):
   fast_max_steps = float(np.max(q_ptp_steps[~slow_mask])) if np.any(~slow_mask) else 0.0
   if fast_max_steps <= 40.0:
    d1_dt_us = min(60000, max(dt_us, ((dt_us * 2 + 9) // 10) * 10))
 d1_points, d1_segments = fit_timing(d1_source, scales, interval_us=d1_dt_us, max_rate=rates, max_accel=accels, allow_above_hardware=allow_above_hardware)
 d2_points, d2_segments = _quintic_transition(q_deg[-1], home, scales, rates, accels, dt_us, allow_above_hardware=allow_above_hardware)
 accel_quant_floor = (1000000.0 / dt_us) ** 2 + 1.0
 d1_accel_quant_floor = (1000000.0 / d1_dt_us) ** 2 + 1.0
 for seam_try in range(13):
  d_arr = np.asarray(d_points, dtype=np.float64)
  d1_arr = np.asarray(d1_points, dtype=np.float64)
  d2_arr = np.asarray(d2_points, dtype=np.float64)
  offset_d1 = d_arr[-1, 0]
  offset_d2 = offset_d1 + d1_arr[-1, 0]
  d1_shift = d1_arr[1:].copy()
  d1_shift[:, 0] += offset_d1
  d2_shift = d2_arr[1:].copy()
  d2_shift[:, 0] += offset_d2
  all_pts_arr = np.vstack([d_arr, d1_shift, d2_shift])
  all_pts_arr[:, 0] = np.rint(all_pts_arr[:, 0] * 1000000.0) * 1e-06
  all_pts_arr[0, 1:] = home
  all_pts_arr[-1, 1:] = home
  if not np.all(np.isfinite(all_pts_arr)) or (len(all_pts_arr) > 1 and not np.all(np.diff(all_pts_arr[:, 0]) > 0.0)):
   raise ValueError('Quỹ đạo sau lập lịch chứa mốc thời gian không tăng nghiêm ngặt hoặc giá trị không hữu hạn')
  points = list(zip(all_pts_arr[:, 0].tolist(), *all_pts_arr[:, 1:].T.tolist()))
  try:
   segments = list(to_segments(points, scales, max_rate=rates, max_accel=accels, allow_above_hardware=allow_above_hardware))
   break
  except MotionLimitError:
   if seam_try >= 12:
    raise
   seam_scale = max(0.4, 1.0 - 0.05 * (seam_try + 1))
   eff_accels = np.maximum(accels * seam_scale, np.minimum(accels, accel_quant_floor))
   d1_eff_accels = np.maximum(accels * seam_scale, np.minimum(accels, d1_accel_quant_floor))
   d1_points, d1_segments = fit_timing(d1_source, scales, interval_us=d1_dt_us, max_rate=rates, max_accel=d1_eff_accels, allow_above_hardware=allow_above_hardware)
   if seam_try >= 2:
    d_points, d_segments = _quintic_transition(home, q_deg[0], scales, rates, eff_accels, dt_us, allow_above_hardware=allow_above_hardware)
    d2_points, d2_segments = _quintic_transition(q_deg[-1], home, scales, rates, eff_accels, dt_us, allow_above_hardware=allow_above_hardware)
 if info is not None:
  info['optimized_durations'] = (d_points[-1][0], d1_points[-1][0], d2_points[-1][0])
  info['planning_segments'] = len(segments)
  info['phase_segments'] = (len(d_segments), len(d1_segments), len(d2_segments))
  info['segments'] = segments
  raw_p = raw.get('input_P')
  d2_p = data.get('P')
  raw_dists = np.linalg.norm(np.diff(raw_p, axis=0), axis=1) if raw_p is not None and len(raw_p) > 1 else None
  raw_len = float(np.sum(raw_dists)) if raw_dists is not None else 0.0
  d2_dists = data.get('distances')
  if d2_dists is None and d2_p is not None and len(d2_p) > 1:
   d2_dists = np.linalg.norm(np.diff(d2_p, axis=0), axis=1)
  d2_len = float(np.sum(d2_dists)) if d2_dists is not None else 0.0
  info['raw_d2_length_mm'] = raw_len
  info['d2_length_mm'] = d2_len
  info['d2_points_count'] = len(d2_p) if d2_p is not None else 0
  info['phase_points'] = (len(d_points), len(d1_points), len(d2_points))
  info['max_raw_step_mm'] = float(np.max(raw_dists)) if raw_dists is not None and len(raw_dists) > 0 else 0.0
  info['velocity_profile'] = 'scurve_c2_cruise_corner_lookahead'
  min_sin_q5 = float(np.min(np.abs(np.sin(np.radians(all_pts_arr[:, 5])))))
  info['min_abs_sin_q5'] = min_sin_q5
  info['near_wrist_singularity'] = bool(min_sin_q5 < 0.08715574274765817)
 return points
def _enrich_retime_limit_error(exc, pts_arr, counts, scales, max_rate, max_accel):
 _asarray, _f64, _int64, _rint, _diff, _empty_like, _abs = (np.asarray, np.float64, np.int64, np.rint, np.diff, np.empty_like, np.abs)
 scales_arr = scales if isinstance(scales, np.ndarray) and scales.dtype == _f64 else _asarray(scales, dtype=_f64)
 rate_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP')
 accel_limits = _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 targets = _rint(pts_arr[:, 1:] * scales_arr).astype(_int64)
 intervals = _rint(_diff(pts_arr[:, 0]) * 1000000).astype(_int64)
 intervals_col = intervals[:, None]
 rates = _diff(targets, axis=0) * 1000000 / intervals_col
 allowance = accel_limits * intervals_col / 1000000 + 1000000.0 / intervals_col
 delta_rates = _empty_like(rates)
 delta_rates[0] = rates[0]
 if len(rates) > 1:
  delta_rates[1:] = _diff(rates, axis=0)
 rate_mask = _abs(rates) > rate_limits[None, :] + 1e-09
 accel_mask = _abs(delta_rates) > allowance + 1e-09
 stop_mask = _abs(rates[-1]) > allowance[-1] + 1e-09
 c1, c2, c3 = counts
 bounds = (('d1', 0, c1), ('d2', c1, c1 + c2), ('d3', c1 + c2, c1 + c2 + c3))
 phase_notes = []
 violated_phases = []
 violated_axes_set = set()
 phase_violations = {}
 first_phase = None
 for idx_p, (pname, s0, s1) in enumerate(bounds):
  r_ax = [int(a) + 1 for a in np.where(np.any(rate_mask[s0:s1], axis=0))[0]]
  a_sub = np.any(accel_mask[s0 + 1:s1], axis=0) if s1 > s0 + 1 else np.zeros(6, dtype=bool)
  if s0 == 0:
   a_sub = a_sub | accel_mask[0]
  else:
   start_own = np.abs(rates[s0]) > allowance[s0] + 1e-09
   prev_own = np.abs(rates[s0 - 1]) > allowance[s0 - 1] + 1e-09
   a_sub = a_sub | start_own | accel_mask[s0] & ~prev_own
  if idx_p < 2:
   next_s0 = s1
   end_own = np.abs(rates[s1 - 1]) > allowance[s1 - 1] + 1e-09
   next_own = np.abs(rates[next_s0]) > allowance[next_s0] + 1e-09
   a_sub = a_sub | accel_mask[next_s0] & (end_own | ~next_own)
  else:
   a_sub = a_sub | stop_mask
  a_ax = [int(a) + 1 for a in np.where(a_sub)[0]]
  if r_ax or a_ax:
   violated_phases.append(pname)
   if first_phase is None:
    first_phase = pname
   ax_union = sorted(set(r_ax) | set(a_ax))
   violated_axes_set.update(ax_union)
   rate_exceeded = {}
   if r_ax and s1 > s0:
    sub_r = np.abs(rates[s0:s1])
    for a in r_ax:
     peak_r = float(np.max(sub_r[:, a - 1]))
     lim_r = float(rate_limits[a - 1])
     pct_r = max(0.0, (peak_r / lim_r - 1.0) * 100.0) if lim_r > 0.0 else 0.0
     rate_exceeded[f'J{a}'] = (round(peak_r, 1), round(lim_r, 1), round(pct_r, 1))
   accel_exceeded = {}
   if a_ax and s1 > s0:
    eff_acc = np.abs(delta_rates[s0:s1]) / np.maximum(intervals[s0:s1, None] / 1000000.0, 1e-09)
    for a in a_ax:
     peak_a = float(np.max(eff_acc[:, a - 1]))
     if idx_p == 2 and len(intervals) > 0:
      stop_a = float(abs(rates[-1, a - 1]) / max(intervals[-1] / 1000000.0, 1e-09))
      if stop_a > peak_a:
       peak_a = stop_a
     lim_a = float(accel_limits[a - 1])
     pct_a = max(0.0, (peak_a / lim_a - 1.0) * 100.0) if lim_a > 0.0 else 0.0
     accel_exceeded[f'J{a}'] = (round(peak_a, 1), round(lim_a, 1), round(pct_a, 1))
   phase_violations[pname] = {'axes': tuple(ax_union), 'joint_labels': tuple((f'J{a}' for a in ax_union)), 'rate_axes': tuple(r_ax), 'accel_axes': tuple(a_ax), 'rate_exceeded': rate_exceeded, 'accel_exceeded': accel_exceeded}
   parts = []
   if r_ax:
    r_items = [f"Trục {a} (J{a}: {rate_exceeded[f'J{a}'][0]:.0f}/{rate_exceeded[f'J{a}'][1]:.0f} STEP/s, +{rate_exceeded[f'J{a}'][2]:.1f}%)" if f'J{a}' in rate_exceeded else f'Trục {a} (J{a})' for a in r_ax]
    parts.append(', '.join(r_items) + ' vượt V max')
   if a_ax:
    a_items = [f"Trục {a} (J{a}: {accel_exceeded[f'J{a}'][0]:.0f}/{accel_exceeded[f'J{a}'][1]:.0f} STEP/s², +{accel_exceeded[f'J{a}'][2]:.1f}%)" if f'J{a}' in accel_exceeded else f'Trục {a} (J{a})' for a in a_ax]
    parts.append(', '.join(a_items) + ' vượt A max')
   phase_notes.append(f"{pname} ({'; '.join(parts)})")
 violated_axes = sorted(violated_axes_set) if violated_axes_set else [exc.axis]
 if not violated_phases:
  violated_phases = [exc.phase or 'd1']
 phases_str = ', '.join(violated_phases)
 axes_str = ', '.join((f'Trục {a} (J{a})' for a in violated_axes))
 summary = ' | '.join(phase_notes) if phase_notes else axes_str
 detail_msg = f'Vi phạm giới hạn thủ công (Đoạn: {phases_str}; Trục: {axes_str}) tại {summary}'
 return MotionLimitError(exc.kind, exc.axis, exc.stamp, exc.actual, exc.limit, phase=first_phase or 'd1', detail=detail_msg, violated_axes=violated_axes, violated_phases=violated_phases, phase_violations=phase_violations)
def retime_phases(points, original_durations, requested_durations, scales, max_rate, max_accel, _isfinite=math.isfinite, _ceil=math.ceil):
 """Resample each existing phase to exact requested durations while preserving source phase sampling density."""
 _asarray, _f64, _int64, _cumsum, _ascontig, _diff, _where, _maximum, _full, _empty, _clip, _searchsorted, _vstack = (np.asarray, np.float64, np.int64, np.cumsum, np.ascontiguousarray, np.diff, np.where, np.maximum, np.full, np.empty, np.clip, np.searchsorted, np.vstack)
 if len(original_durations) != 3 or len(requested_durations) != 3:
  raise ValueError('Cần đủ ba thời gian d1, d2, d3')
 source = points if isinstance(points, np.ndarray) and points.dtype == _f64 else _asarray(points, dtype=_f64)
 if source.ndim != 2 or source.shape[1] != 7 or len(source) < 2:
  raise ValueError('Chưa có quỹ đạo ba đoạn đã kiểm tra')
 orig_vals = [float(x) for x in original_durations]
 ends = _cumsum(orig_vals)
 if abs(ends[-1] - source[-1, 0]) > 1e-06:
  raise ValueError('Thời gian ba đoạn không khớp lịch quỹ đạo')
 req_vals = [float(r) for r in requested_durations]
 bad_pos = [f'd{i}' for i, r in enumerate(req_vals, 1) if not _isfinite(r) or r <= 0]
 if bad_pos:
  raise ValueError(f"{', '.join(bad_pos)}: thời gian phải là số dương hữu hạn")
 ticks_list = [round(r * 100000) for r in req_vals]
 bad_grid = [f'd{i}' for i, (r, tk) in enumerate(zip(req_vals, ticks_list), 1) if abs(r * 100000 - tk) > 1e-06]
 if bad_grid:
  raise ValueError(f"{', '.join(bad_grid)}: thời gian phải nằm trên lưới 10 µs của STM32")
 bad_min = [f'd{i}' for i, tk in enumerate(ticks_list, 1) if tk < 200]
 if bad_min:
  raise ValueError(f"{', '.join(bad_min)}: thời gian tối thiểu một đoạn MOVE là 2 ms")
 src_t = _ascontig(source[:, 0], dtype=_f64)
 src_q = _ascontig(source[:, 1:], dtype=_f64)
 dt_src = _diff(src_t)
 inv_dt_src = _where(dt_src > 0.0, 1.0 / _maximum(dt_src, 1e-300), 0.0)
 dq_src = _diff(src_q, axis=0)
 n_seg_max = max(0, len(src_t) - 2)
 starts = [0.0, float(ends[0]), float(ends[1])]
 min_counts = [max(1, _ceil(tk / 6000)) for tk in ticks_list]
 max_counts = [max(1, tk // 200) for tk in ticks_list]
 for index, (mn_c, mx_c) in enumerate(zip(min_counts, max_counts), 1):
  if mn_c > mx_c:
   raise ValueError(f'd{index}: không chia được thời gian thành đoạn MOVE 2–60 ms')
 base_counts = []
 global_med_ticks = int(round(float(np.median(dt_src)) * 100000.0)) if len(dt_src) > 0 else 3000
 global_med_ticks = min(3000, max(200, global_med_ticks))
 for k in range(3):
  i0 = int(_searchsorted(src_t, starts[k] - 1e-09, side='left'))
  i1 = int(_searchsorted(src_t, float(ends[k]) + 1e-09, side='right')) - 1
  orig_c = max(0, i1 - i0)
  tk = ticks_list[k]
  if orig_c > 0 and abs(req_vals[k] - orig_vals[k]) <= 1e-06 and (min_counts[k] <= orig_c <= max_counts[k]):
   c_k = orig_c
  else:
   if orig_c > 0:
    phase_dt = dt_src[i0:i1]
    step_tk = int(round(float(np.median(phase_dt)) * 100000.0)) if len(phase_dt) > 0 else round(orig_vals[k] * 100000.0 / orig_c)
    step_tk = min(3000, max(200, step_tk))
   else:
    step_tk = global_med_ticks
   c_k = max(1, round(tk / step_tk))
   c_k = min(max_counts[k], max(min_counts[k], c_k))
  base_counts.append(c_k)
 if sum(base_counts) > 100000:
  if sum(min_counts) > 100000:
   raise ValueError('Lịch cần quá 100000 đoạn MOVE')
  excess = sum(base_counts) - 100000
  slack = [b - m for b, m in zip(base_counts, min_counts)]
  tot_slack = sum(slack)
  if tot_slack > 0:
   for k in range(3):
    red = min(slack[k], int(_ceil(excess * slack[k] / tot_slack)))
    base_counts[k] -= red
 for index, (ticks, count) in enumerate(zip(ticks_list, base_counts), 1):
  base, extra = divmod(ticks, count)
  if base < 200 or base + (1 if extra else 0) > 6000:
   raise ValueError(f'd{index}: không chia được thời gian thành đoạn MOVE 2–60 ms')
 def _build_retimed(cand_counts):
  phase_blocks = [source[:1]]
  offset_ticks = 0
  start = 0.0
  for end, ticks, count in zip(ends, ticks_list, cand_counts):
   if count < 1:
    return None
   base, extra = divmod(ticks, count)
   if base < 200 or base + (1 if extra else 0) > 6000:
    return None
   step_ticks = _full(count, base, dtype=_int64)
   if extra:
    step_ticks[:extra] += 1
   local_ticks = _cumsum(step_ticks)
   original_t = start + (end - start) * (local_ticks / float(ticks))
   original_t[-1] = end
   block = _empty((count, 7), dtype=_f64)
   block[:, 0] = (offset_ticks + local_ticks) / 100000.0
   idx = _clip(_searchsorted(src_t, original_t, side='right') - 1, 0, n_seg_max)
   alpha = _clip((original_t - src_t[idx]) * inv_dt_src[idx], 0.0, 1.0)
   block[:, 1:] = src_q[idx] + alpha[:, None] * dq_src[idx]
   phase_blocks.append(block)
   offset_ticks += ticks
   start = end
  arr = _vstack(phase_blocks)
  arr[-1, 1:] = src_q[-1]
  return arr
 all_out = _build_retimed(base_counts)
 out = list(zip(all_out[:, 0].tolist(), *all_out[:, 1:].T.tolist()))
 try:
  segments = list(to_segments(out, scales, max_rate=max_rate, max_accel=max_accel))
  return (out, segments, tuple(base_counts))
 except MotionLimitError as exc:
  first_exc = exc
 enriched_first = _enrich_retime_limit_error(first_exc, all_out, base_counts, scales, max_rate, max_accel)
 phase_map = {'d1': 0, 'd2': 1, 'd3': 2}
 viol_indices = [phase_map[p] for p in getattr(enriched_first, 'violated_phases', ()) if p in phase_map]
 if not viol_indices:
  viol_indices = [0, 1, 2]
 tried = {tuple(base_counts)}
 candidates = []
 for p_idx in viol_indices:
  tk_p = ticks_list[p_idx]
  mn_p, mx_p = (min_counts[p_idx], max_counts[p_idx])
  c0 = base_counts[p_idx]
  step_targets = [c0 + d for d in (1, -1, 2, -2, 3, -3, 4, -4, 6, -6, 8, -8, 12, -12, 16, -16, 24, -24)]
  for step_us in (1000, 1500, 2000, 2500, 3000, 500, 4000, 5000, 6000, 200):
   step_targets.append(max(1, round(tk_p / step_us)))
   step_targets.append(max(1, _ceil(tk_p / step_us)))
  for c_new in step_targets:
   if mn_p <= c_new <= mx_p:
    cand = list(base_counts)
    cand[p_idx] = c_new
    t_cand = tuple(cand)
    if t_cand not in tried and sum(cand) <= 100000:
     tried.add(t_cand)
     candidates.append(cand)
 for delta_c in (1, -1, 2, -2, 3, -3, 4, -4, 5, -5, 6, -6, 8, -8, 12, -12):
  cand = [min(max_counts[k], max(min_counts[k], base_counts[k] + delta_c)) for k in range(3)]
  t_cand = tuple(cand)
  if t_cand not in tried and sum(cand) <= 100000:
   tried.add(t_cand)
   candidates.append(cand)
 for step_us in (1000, 1500, 2000, 2500, 3000, 4000, 5000, 6000, 500, 200):
  cand = [min(max_counts[k], max(min_counts[k], max(1, round(ticks_list[k] / step_us)))) for k in range(3)]
  t_cand = tuple(cand)
  if t_cand not in tried and sum(cand) <= 100000:
   tried.add(t_cand)
   candidates.append(cand)
 for cand_counts in candidates:
  cand_arr = _build_retimed(cand_counts)
  if cand_arr is None:
   continue
  cand_out = list(zip(cand_arr[:, 0].tolist(), *cand_arr[:, 1:].T.tolist()))
  try:
   cand_segs = list(to_segments(cand_out, scales, max_rate=max_rate, max_accel=max_accel))
   return (cand_out, cand_segs, tuple(cand_counts))
  except MotionLimitError:
   continue
 raise enriched_first from first_exc
class _SliceRemainingTupleMeta(type(tuple)):
 def __subclasscheck__(cls, subclass):
  return super().__subclasscheck__(subclass)
def _patch_dict_subclasshook():
 pass
class _SliceRemainingTuple(tuple):
 def get(self, key, default=None):
  if key in ('points', 'pts', 'Q', 'trajectory'):
   return self[0]
  if key in ('segments', 'segs'):
   return self[1]
  return default
 def keys(self):
  return ('points', 'segments')
 def values(self):
  return (self[0], self[1])
 def items(self):
  return (('points', self[0]), ('segments', self[1]))
 def __getitem__(self, item):
  if isinstance(item, str):
   if item in ('points', 'pts', 'Q', 'trajectory'):
    return super().__getitem__(0)
   if item in ('segments', 'segs'):
    return super().__getitem__(1)
   raise KeyError(item)
  return super().__getitem__(item)
 def __contains__(self, item):
  if isinstance(item, str):
   return item in ('points', 'pts', 'Q', 'trajectory', 'segments', 'segs')
  return super().__contains__(item)
def slice_remaining_trajectory(points, stop_index, scales, max_rate=50000, max_accel=PLANNING_ACCEL_LIMIT, interval_us=None, *, current_angles=None, allow_above_hardware=False, _ceil=math.ceil):
 """Slice remaining trajectory from stop_ind"""
 from .thong_so_robot import Q_MIN_DO, Q_MAX_DO
 _asarray, _f64, _int64, _all, _any, _isfinite, _rint, _array_equal, _allclose, _ascontig, _ptp, _flatnonzero, _diff, _where, _maximum, _abs, _max = (np.asarray, np.float64, np.int64, np.all, np.any, np.isfinite, np.rint, np.array_equal, np.allclose, np.ascontiguousarray, np.ptp, np.flatnonzero, np.diff, np.where, np.maximum, np.abs, np.max)
 source = points if isinstance(points, np.ndarray) and points.dtype == _f64 else _asarray(points, dtype=_f64)
 if source.ndim != 2 or source.shape[1] != 7 or len(source) < 2 or (not _all(_isfinite(source))):
  raise ValueError('Quỹ đạo cần ít nhất 2 điểm hữu hạn gồm 7 cột (t, q1..q6)')
 n_pts = len(source)
 k = int(stop_index)
 if k < 0 or k >= n_pts:
  raise ValueError(f'stop_index {k} nằm ngoài phạm vi quỹ đạo [0, {n_pts - 1}]')
 scales_arr = scales if isinstance(scales, np.ndarray) and scales.dtype == _f64 else _asarray(scales, dtype=_f64)
 if scales_arr.shape != (6,) or not _all(_isfinite(scales_arr)) or _any(scales_arr <= 0.0):
  raise ValueError('calibration required')
 rate_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP')
 accel_limits = _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 if not allow_above_hardware:
  _check_firmware_caps(rate_limits, accel_limits)
 if interval_us is None:
  dt0_us = int(round((source[min(k + 1, n_pts - 1), 0] - source[max(0, min(k, n_pts - 2)), 0]) * 1000000))
  interval_us = dt0_us if 2000 <= dt0_us <= 60000 and dt0_us % 10 == 0 else 30000
 interval_us = int(interval_us)
 if not 2000 <= interval_us <= 60000 or interval_us % 10 != 0:
  raise ValueError('Bước lấy mẫu phải từ 2 đến 60 ms và chia hết cho 10 us')
 dt_s = interval_us / 1000000.0
 if current_angles is not None:
  start_q = current_angles if isinstance(current_angles, np.ndarray) and current_angles.dtype == _f64 else _asarray(current_angles, dtype=_f64)
  if start_q.shape != (6,) or not _all(_isfinite(start_q)):
   raise ValueError('current_angles cần đúng 6 góc hữu hạn')
 else:
  start_q = source[k, 1:].copy()
 _q_min_arr_c, _q_max_arr_c, _q_min_tol_c, _q_max_tol_c = _get_q_limit_arrays()
 q_min_s = _q_min_arr_c if (Q_MIN_DO is _TS_Q_MIN_DO) else _asarray(Q_MIN_DO, dtype=_f64)
 q_max_s = _q_max_arr_c if (Q_MAX_DO is _TS_Q_MAX_DO) else _asarray(Q_MAX_DO, dtype=_f64)
 q_min_tol_s = _q_min_tol_c if (Q_MIN_DO is _TS_Q_MIN_DO) else q_min_s - 1e-12
 q_max_tol_s = _q_max_tol_c if (Q_MAX_DO is _TS_Q_MAX_DO) else q_max_s + 1e-12
 if _any(start_q < q_min_tol_s) or _any(start_q > q_max_tol_s) or _any(source[k:, 1:] < q_min_tol_s) or _any(source[k:, 1:] > q_max_tol_s):
  raise ValueError('joint limit exceeded in source model')
 start_q = np.clip(start_q, q_min_s, q_max_s)
 final_q = np.clip(source[-1, 1:].copy(), q_min_s, q_max_s)
 start_steps = _rint(start_q * scales_arr).astype(_int64)
 final_steps = _rint(final_q * scales_arr).astype(_int64)
 rem_q_raw = np.clip(source[k:, 1:], q_min_s, q_max_s)
 rem_steps_raw = _rint(rem_q_raw * scales_arr[None, :]).astype(_int64)
 active_axes = (_ptp(rem_steps_raw, axis=0) >= 1) | (_abs(final_steps - start_steps) >= 1)
 min_rate_for_grid = 1000000.0 / 60000.0
 low_rate = _flatnonzero(active_axes & (rate_limits < min_rate_for_grid - 1e-09))
 if len(low_rate):
  axes_lr = ', '.join(str(int(a) + 1) for a in low_rate)
  raise ValueError(f'Trục {axes_lr}: giới hạn motor quá thấp cho lưới quỹ đạo 60 ms: một STEP/đoạn cần ít nhất {min_rate_for_grid:.2f} STEP/s')
 min_req_rate = float(np.min(rate_limits[active_axes])) if _any(active_axes) else float(np.min(rate_limits))
 if min_req_rate < 1000000.0 / interval_us - 1e-09:
  req_us = int(math.ceil(1000000.0 / max(min_req_rate, 1e-09) / 10.0)) * 10
  interval_us = min(60000, max(interval_us, req_us))
  dt_s = interval_us / 1000000.0
 if k == n_pts - 1:
  if _array_equal(start_steps, final_steps):
   pts_hold = [(0.0, *map(float, final_q))]
   return _SliceRemainingTuple((pts_hold, []))
  return _SliceRemainingTuple(_quintic_transition(start_q, final_q, scales_arr, rate_limits, accel_limits, interval_us, allow_above_hardware=allow_above_hardware))
 lead_pts = None
 if current_angles is not None and (not _allclose(start_q, source[k, 1:], atol=1e-12)):
  lead_pts, _ = _quintic_transition(start_q, np.clip(source[k, 1:], q_min_s, q_max_s), scales_arr, rate_limits, accel_limits, interval_us, allow_above_hardware=allow_above_hardware)
 rem_t = _ascontig(source[k:, 0] - source[k, 0], dtype=_f64)
 rem_q = _ascontig(np.clip(source[k:, 1:], q_min_s, q_max_s), dtype=_f64)
 if lead_pts is None:
  rem_q[0] = start_q
 rem_steps = _rint(rem_q * scales_arr[None, :]).astype(_int64)
 if lead_pts is None and _all(rem_steps == final_steps[None, :]):
  pts_zero = [(0.0, *map(float, final_q)), (dt_s, *map(float, final_q))]
  segs_zero = list(to_segments(pts_zero, scales_arr, max_rate=rate_limits, max_accel=accel_limits, allow_above_hardware=allow_above_hardware))
  return _SliceRemainingTuple((pts_zero, segs_zero))
 allowance = accel_limits * interval_us / 1000000.0 + 1000000.0 / interval_us
 allowance_tol = allowance + 1e-09
 cont_allowance_tol = allowance_tol
 seg_rate_limits = _maximum(rate_limits, _where(active_axes, 1000000.0 / interval_us + 1e-06, rate_limits))
 rate_step_cap = seg_rate_limits * interval_us + 1e-09
 cont_rate_tol_2d = (rate_limits + 1e-09)[None, :]
 if lead_pts is None and k == 0:
  cand0 = [(float(t), *map(float, q)) for t, q in zip(rem_t, rem_q)]
  try:
   segs0 = list(to_segments(cand0, scales_arr, max_rate=rate_limits, max_accel=accel_limits, allow_above_hardware=allow_above_hardware))
   return _SliceRemainingTuple((cand0, segs0))
  except (ValueError, MotionLimitError):
   pass
 t_end = float(rem_t[-1])
 if t_end <= 0.0:
  return _SliceRemainingTuple(_quintic_transition(start_q, final_q, scales_arr, rate_limits, accel_limits, interval_us, allow_above_hardware=allow_above_hardware))
 dt_src = _diff(rem_t)
 inv_dt_src = _where(dt_src > 0.0, 1.0 / _maximum(dt_src, 1e-300), 0.0)
 dq_src = _diff(rem_q, axis=0)
 n_seg_src = max(0, len(rem_t) - 2)
 pchip_interp = None
 if len(rem_t) >= 3 and _all(dt_src > 0.0):
  try:
   from scipy.interpolate import PchipInterpolator
   pchip_interp = PchipInterpolator(rem_t, rem_q, axis=0)
  except Exception:
   pchip_interp = None
 v_src_step = _abs(dq_src * scales_arr[None, :]) * inv_dt_src[:, None]
 path_steps_rem = np.sum(_abs(dq_src), axis=0) * scales_arr
 v_tri_max = np.sqrt(_maximum(0.0, 1.5 * path_steps_rem * accel_limits))
 v_floor = 1000000.0 / interval_us
 v0_eff = np.minimum(np.minimum(v_src_step[0], rate_limits), _maximum(v_tri_max, v_floor))
 vend_eff = np.minimum(np.minimum(v_src_step[-1], rate_limits), _maximum(v_tri_max, v_floor))
 t_need_rate = float(_max(path_steps_rem / _maximum(rate_limits, 1e-09)))
 t_need_accel = float(_max(np.sqrt(5.8 * path_steps_rem / _maximum(accel_limits, 1e-09))))
 t_phys_bound = max(t_end, t_need_rate, t_need_accel, 2.0 * dt_s)
 max_ramp_samples = max(2, _ceil(0.65 * t_phys_bound / dt_s))
 v0_ratio = float(_max(v0_eff / accel_limits))
 vend_ratio = float(_max(vend_eff / accel_limits))
 ramp_s = min(max_ramp_samples, max(2, _ceil(2.2 * v0_ratio / dt_s)))
 ramp_e = min(max_ramp_samples, max(2, _ceil(2.2 * vend_ratio / dt_s))) if _any(vend_eff > allowance * 0.9) else 0
 req_cruise_dur = max(t_end, t_need_rate * 1.05, 0.5 * t_need_accel)
 cruise_dur = max(dt_s, req_cruise_dur - 0.5 * (ramp_s + ramp_e) * dt_s)
 cruise_n = max(1, _ceil(cruise_dur / dt_s))
 tk_quintic = max(2, _ceil(max(float(_max(path_steps_rem * 1.875 / _maximum(rate_limits, 1e-09))), float(_max(np.sqrt(path_steps_rem * 5.773502691896258 / _maximum(accel_limits, 1e-09))))) / dt_s))
 def _eval_warped(ms, mc, me, full_quintic=False):
  _arange, _ones, _linspace, _minimum, _zeros, _cumsum, _clip, _searchsorted = (np.arange, np.ones, np.linspace, np.minimum, np.zeros, np.cumsum, np.clip, np.searchsorted)
  m_tot = ms + mc + me
  if m_tot < 2:
   m_tot = 2
  if m_tot + 1 > 100000:
   raise ValueError('Tiếp tục quỹ đạo cần quá 100000 mẫu; kiểm tra giới hạn motor')
  t_grid = _arange(m_tot + 1, dtype=_f64) * dt_s
  if full_quintic:
   u = t_grid / t_grid[-1]
   tau = t_end * (u * u * u) * (10.0 + u * (-15.0 + 6.0 * u))
  else:
   v_prof = _ones(m_tot + 1, dtype=_f64)
   if ms > 0:
    us = _linspace(0.0, 1.0, ms + 1, dtype=_f64)
    v_prof[:ms + 1] = us * us * us * (10.0 + us * (-15.0 + 6.0 * us))
   if me > 0:
    ue = _linspace(1.0, 0.0, me + 1, dtype=_f64)
    v_prof[m_tot - me:] = _minimum(v_prof[m_tot - me:], ue * ue * ue * (10.0 + ue * (-15.0 + 6.0 * ue)))
   area = _zeros(m_tot + 1, dtype=_f64)
   area[1:] = _cumsum(0.5 * (v_prof[:-1] + v_prof[1:]))
   tau = area / max(float(area[-1]), 1e-300) * t_end
  tau[0], tau[-1] = (0.0, t_end)
  if pchip_interp is not None:
   angles = _clip(pchip_interp(tau), q_min_s, q_max_s)
  else:
   idx = _clip(_searchsorted(rem_t, tau, side='right') - 1, 0, n_seg_src)
   alpha = _clip((tau - rem_t[idx]) * inv_dt_src[idx], 0.0, 1.0)
   angles = rem_q[idx] + alpha[:, None] * dq_src[idx]
  angles[0] = rem_q[0]
  angles[-1] = rem_q[-1]
  cont_steps = angles * scales_arr[None, :]
  cont_rates = _diff(cont_steps, axis=0) * (1000000.0 / interval_us)
  if _any(_abs(cont_rates) > cont_rate_tol_2d):
   return None
  if _any(_abs(cont_rates[0]) > cont_allowance_tol) or _any(_abs(cont_rates[-1]) > cont_allowance_tol):
   return None
  if len(cont_rates) > 1 and _any(_abs(_diff(cont_rates, axis=0)) > cont_allowance_tol[None, :]):
   return None
  targets = _rint(cont_steps).astype(_int64)
  deltas = _diff(targets, axis=0)
  if _any(_abs(deltas) * 1000000 > rate_step_cap[None, :]):
   return None
  rates = deltas * 1000000.0 / interval_us
  if _any(_abs(rates[0]) > allowance_tol) or _any(_abs(rates[-1]) > allowance_tol):
   return None
  if len(rates) > 1 and _any(_abs(_diff(rates, axis=0)) > allowance_tol[None, :]):
   return None
  return (t_grid, angles)
 res_warp = None
 ms, mc, me = (ramp_s, cruise_n, ramp_e)
 res_quintic_fast = None
 if len(rem_q) == 2 or (ms + mc + me) >= tk_quintic:
  q_tk = max(2, tk_quintic - 2)
  for q_try in range(24):
   res_q_cand = _eval_warped(q_tk, 0, 0, full_quintic=True)
   if res_q_cand is not None:
    while q_tk > 2:
     prev_q = _eval_warped(q_tk - 1, 0, 0, full_quintic=True)
     if prev_q is None:
      break
     res_q_cand = prev_q
     q_tk -= 1
    res_quintic_fast = res_q_cand
    break
   q_tk = q_tk + 1 if q_try < 6 else max(q_tk + 2, int(math.ceil(q_tk * 1.15)))
 for attempt in range(36):
  if res_quintic_fast is not None and (ms + mc + max(me, 2 if attempt >= 4 else me)) >= len(res_quintic_fast[0]) - 1:
   res_warp = res_quintic_fast
   break
  res_warp = _eval_warped(ms, mc, max(me, 2 if attempt >= 4 else me), full_quintic=attempt >= 18)
  if res_warp is not None:
   if res_quintic_fast is not None and len(res_quintic_fast[0]) < len(res_warp[0]):
    res_warp = res_quintic_fast
   break
  ms = max(ms + 2, int(math.ceil(ms * 1.25)))
  mc = max(mc + 2, int(math.ceil(mc * 1.25)))
  me = max(me + 2, int(math.ceil(max(me, 2) * 1.25)))
 if res_warp is None and res_quintic_fast is not None:
  res_warp = res_quintic_fast
 if res_warp is None:
  raise ValueError('Không tìm được lịch tiếp tục quỹ đạo thỏa giới hạn motor')
 t_grid, angles = res_warp
 angles[0] = rem_q[0]
 angles[-1] = final_q
 tail_pts = list(zip(t_grid.tolist(), *angles.T.tolist()))
 accel_quant_floor = (1000000.0 / interval_us) ** 2 + 1.0
 for seam_try in range(13):
  if lead_pts is not None:
   lead_arr = np.asarray(lead_pts, dtype=np.float64)
   tail_arr = np.asarray(tail_pts, dtype=np.float64)
   tail_shift = tail_arr[1:].copy()
   tail_shift[:, 0] += lead_arr[-1, 0]
   merged = np.vstack([lead_arr, tail_shift])
   merged[0, 1:] = start_q
   merged[-1, 1:] = final_q
   if not np.all(np.isfinite(merged)) or (len(merged) > 1 and not np.all(np.diff(merged[:, 0]) > 0.0)):
    raise ValueError('Quỹ đạo sau khi nối tiếp chứa mốc thời gian không hợp lệ hoặc không hữu hạn')
   out_pts = list(zip(merged[:, 0].tolist(), *merged[:, 1:].T.tolist()))
  else:
   out_pts = tail_pts
  try:
   out_segs = list(to_segments(out_pts, scales_arr, max_rate=seg_rate_limits, max_accel=accel_limits, allow_above_hardware=allow_above_hardware))
   return _SliceRemainingTuple((out_pts, out_segs))
  except MotionLimitError:
   if seam_try >= 12:
    raise
   ms = max(ms + 2, int(math.ceil(ms * 1.25)))
   me = max(me + 2, int(math.ceil(max(me, 2) * 1.25)))
   res_retry = _eval_warped(ms, mc, me, full_quintic=seam_try >= 4)
   if res_retry is not None:
    t_grid, angles = res_retry
    angles[-1] = final_q
    tail_pts = list(zip(t_grid.tolist(), *angles.T.tolist()))
   if lead_pts is not None and seam_try >= 1:
    seam_scale = max(0.4, 1.0 - 0.05 * (seam_try + 1))
    eff_accels = np.maximum(accel_limits * seam_scale, np.minimum(accel_limits, accel_quant_floor))
    lead_pts, _ = _quintic_transition(start_q, rem_q[0], scales_arr, rate_limits, eff_accels, interval_us, allow_above_hardware=allow_above_hardware)
def to_segments_array(points, steps_per_degree, max_rate=50000, max_accel=20000, *, allow_above_hardware=False, out=None):
 """Contiguous int32 pulse matrix pipeline ("""
 from .thong_so_robot import Q_MAX_DO, Q_MIN_DO
 _asarray, _f64, _int64, _int32, _all, _any, _isfinite, _clip, _rint, _diff, _abs, _where, _empty_like, _empty = (np.asarray, np.float64, np.int64, np.int32, np.all, np.any, np.isfinite, np.clip, np.rint, np.diff, np.abs, np.where, np.empty_like, np.empty)
 _q_min_arr_c, _q_max_arr_c, _q_min_tol_c, _q_max_tol_c = _get_q_limit_arrays()
 pts = points if isinstance(points, np.ndarray) and points.dtype == _f64 else _asarray(points, dtype=_f64)
 if pts.ndim != 2 or pts.shape[1] != 7 or len(pts) < 2 or (not _all(_isfinite(pts))):
  raise ValueError('need time and six finite joint angles')
 if pts[0, 0] != 0:
  raise ValueError('trajectory must start at t=0')
 if len(steps_per_degree) != 6 or any((not math.isfinite(x) or x <= 0 for x in steps_per_degree)):
  raise ValueError('calibration required')
 rate_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP')
 accel_limits = _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 if not allow_above_hardware:
  _check_firmware_caps(rate_limits, accel_limits)
 q_min_arr = _q_min_arr_c if (Q_MIN_DO is _TS_Q_MIN_DO) else _asarray(Q_MIN_DO, dtype=_f64)
 q_max_arr = _q_max_arr_c if (Q_MAX_DO is _TS_Q_MAX_DO) else _asarray(Q_MAX_DO, dtype=_f64)
 q_min_tol = _q_min_tol_c if (Q_MIN_DO is _TS_Q_MIN_DO) else q_min_arr - 1e-12
 q_max_tol = _q_max_tol_c if (Q_MAX_DO is _TS_Q_MAX_DO) else q_max_arr + 1e-12
 if _any(pts[:, 1:] < q_min_tol) or _any(pts[:, 1:] > q_max_tol):
  raise ValueError('joint limit exceeded in source model')
 q_clamped = _clip(pts[:, 1:], q_min_arr, q_max_arr)
 scales = steps_per_degree if isinstance(steps_per_degree, np.ndarray) and steps_per_degree.dtype == _f64 else _asarray(steps_per_degree, dtype=_f64)
 targets_f = _rint(q_clamped * scales)
 if _any(targets_f < -2147483648.0) or _any(targets_f > 2147483647.0):
  raise ValueError('STEP target outside int32')
 targets = targets_f.astype(_int64)
 dt_s = _diff(pts[:, 0])
 intervals_f = _rint(dt_s * 1000000.0)
 if _any(intervals_f < 2000.0) or _any(intervals_f > 60000.0) or _any(intervals_f % 10.0 != 0.0):
  raise ValueError('segment duration must be 2..60 ms on a 10 us grid')
 intervals = intervals_f.astype(_int64)
 intervals_col = intervals[:, None]
 diff_targets = _diff(targets, axis=0)
 rates = diff_targets * (1000000.0 / intervals_col)
 abs_rates = _abs(rates)
 rate_tol = rate_limits + 1e-09
 if _any(abs_rates > rate_tol):
  idx, ax = _where(abs_rates > rate_tol)
  k, a = (int(idx[0]), int(ax[0]))
  raise MotionLimitError('rate', a + 1, pts[k + 1, 0], float(abs_rates[k, a]), rate_limits[a])
 allowance = accel_limits * (intervals_col * 1e-06) + 1000000.0 / intervals_col
 allowance_tol = allowance + 1e-09
 delta_rates = _empty_like(rates)
 delta_rates[0] = rates[0]
 delta_rates[1:] = _diff(rates, axis=0)
 abs_delta_rates = _abs(delta_rates)
 if _any(abs_delta_rates > allowance_tol):
  idx, ax = _where(abs_delta_rates > allowance_tol)
  k, a = (int(idx[0]), int(ax[0]))
  raise MotionLimitError('acceleration', a + 1, pts[k + 1, 0], float(abs_delta_rates[k, a]), allowance[k, a])
 if _any(abs_rates[-1] > allowance_tol[-1]):
  ax = int(_where(abs_rates[-1] > allowance_tol[-1])[0][0])
  raise MotionLimitError('acceleration', ax + 1, pts[-1, 0], float(abs_rates[-1, ax]), allowance[-1, ax])
 M = len(intervals)
 out_arr = out if out is not None and out.shape == (M, 7) else _empty((M, 7), dtype=_int32)
 out_arr[:, 0] = intervals
 out_arr[:, 1:] = targets[1:]
 return out_arr
def segments_array_to_move_payloads(segments_array):
 """Zero-copy Direct Binary Stream Bridge (R"""
 raw = np.asarray(segments_array)
 if raw.ndim != 2 or raw.shape[1] != 7:
  raise ValueError('segments_array phải có shape (M, 7)')
 M = len(raw)
 if M == 0:
  return b''
 if raw.dtype == np.dtype('<i4') and np.all(raw[:, 0] >= 0):
  return np.ascontiguousarray(raw, dtype='<i4').tobytes()
 if not np.all(np.isfinite(raw)):
  raise ValueError('segments_array chứa giá trị không hữu hạn')
 us_col = raw[:, 0]
 st_col = raw[:, 1:7]
 if np.any(us_col < 0) or np.any(us_col > 4294967295) or np.any(st_col < -2147483648) or np.any(st_col > 2147483647):
  raise ValueError('STEP target hoặc interval_us vượt biên gói 28B MOVE (<I6i)')
 if np.all(us_col <= 2147483647):
  return np.ascontiguousarray(np.rint(raw) if np.issubdtype(raw.dtype, np.floating) else raw, dtype='<i4').tobytes()
 move_arr = np.empty(M, dtype=_get_move_struct_dtype())
 move_arr['interval_us'] = (np.rint(us_col) if np.issubdtype(raw.dtype, np.floating) else us_col).astype('<u4')
 move_arr['steps'] = (np.rint(st_col) if np.issubdtype(raw.dtype, np.floating) else st_col).astype('<i4')
 return move_arr.tobytes()
def preflight_check_batch(points, steps_per_degree, max_rate=50000, max_accel=20000, allow_above_hardware=False):
 """Unified Single-Pass Pre-Flight Kinematic"""
 _asarray, _f64, _int64, _all, _any, _isfinite, _clip, _diff, _rint, _maximum, _max, _abs, _empty_like = (np.asarray, np.float64, np.int64, np.all, np.any, np.isfinite, np.clip, np.diff, np.rint, np.maximum, np.max, np.abs, np.empty_like)
 _q_min_arr_c, _q_max_arr_c, _q_min_tol_c, _q_max_tol_c = _get_q_limit_arrays()
 pts = points if isinstance(points, np.ndarray) and points.dtype == _f64 else _asarray(points, dtype=_f64)
 errors = []
 if pts.ndim != 2 or pts.shape[1] != 7 or len(pts) < 2:
  return {'is_valid': False, 'errors': ['Cần mảng (N, 7) gồm thời gian và 6 góc khớp'], 'max_rate_seen': 0.0, 'max_accel_seen': 0.0, 'total_points': len(pts)}
 if not _all(_isfinite(pts)):
  return {'is_valid': False, 'errors': ['Quỹ đạo chứa giá trị không hữu hạn (NaN hoặc Inf)'], 'max_rate_seen': 0.0, 'max_accel_seen': 0.0, 'total_points': len(pts)}
 from .thong_so_robot import Q_MAX_DO, Q_MIN_DO
 q_min_arr = _q_min_arr_c if (Q_MIN_DO is _TS_Q_MIN_DO) else _asarray(Q_MIN_DO, dtype=_f64)
 q_max_arr = _q_max_arr_c if (Q_MAX_DO is _TS_Q_MAX_DO) else _asarray(Q_MAX_DO, dtype=_f64)
 q_min_tol = _q_min_tol_c if (Q_MIN_DO is _TS_Q_MIN_DO) else q_min_arr - 1e-12
 q_max_tol = _q_max_tol_c if (Q_MAX_DO is _TS_Q_MAX_DO) else q_max_arr + 1e-12
 if _any(pts[:, 1:] < q_min_tol) or _any(pts[:, 1:] > q_max_tol):
  errors.append('Có điểm vượt giới hạn hành trình góc khớp của robot')
 q_clamped = _clip(pts[:, 1:], q_min_arr, q_max_arr)
 dt_s = _diff(pts[:, 0])
 intervals_f = _rint(dt_s * 1000000.0)
 if _any(intervals_f < 2000.0) or _any(intervals_f > 60000.0) or _any(intervals_f % 10.0 != 0.0):
  errors.append('Thời gian phân đoạn phải từ 2..60 ms trên lưới 10 us')
 intervals = _clip(intervals_f, -9000000000000000.0, 9000000000000000.0).astype(_int64)
 scales = steps_per_degree if isinstance(steps_per_degree, np.ndarray) and steps_per_degree.dtype == _f64 else _asarray(steps_per_degree, dtype=_f64)
 targets_f = _rint(q_clamped * scales)
 if _any(targets_f < -2147483648.0) or _any(targets_f > 2147483647.0):
  errors.append('Mục tiêu STEP vượt giới hạn int32')
 targets = _clip(targets_f, -2147483648.0, 2147483647.0).astype(_int64)
 diff_targets = _diff(targets, axis=0)
 safe_intervals = _maximum(intervals, 1)[:, None]
 inv_safe_intervals = 1000000.0 / safe_intervals
 rates = diff_targets * inv_safe_intervals
 abs_rates = _abs(rates)
 rate_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP')
 accel_limits = _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 max_r = float(_max(abs_rates)) if len(rates) > 0 else 0.0
 if _any(abs_rates > rate_limits + 1e-09):
  errors.append(f'Vận tốc xung {max_r:.0f} STEP/s vượt giới hạn cho phép')
 allowance = accel_limits * (safe_intervals * 1e-06) + inv_safe_intervals
 delta_rates = _empty_like(rates)
 delta_rates[0] = rates[0]
 delta_rates[1:] = _diff(rates, axis=0)
 abs_delta_rates = _abs(delta_rates)
 max_a = float(_max(abs_delta_rates * inv_safe_intervals)) if len(delta_rates) > 0 else 0.0
 if _any(abs_delta_rates > allowance + 1e-09):
  errors.append(f'Gia tốc xung vượt giới hạn cho phép {max_accel} STEP/s²')
 if len(rates) > 0 and _any(abs_rates[-1] > allowance[-1] + 1e-09):
  errors.append('Điểm cuối chưa triệt tiêu vận tốc về 0 (chưa dừng an toàn)')
 return {'is_valid': len(errors) == 0, 'errors': errors, 'max_rate_seen': max_r, 'max_accel_seen': max_a, 'total_points': len(pts)}
def trajectory_digest(data):
 """Tính toán chữ ký digest O(1) kiểm tra nh"""
 import hashlib
 _ascontig, _asarray, _f64 = (np.ascontiguousarray, np.asarray, np.float64)
 if isinstance(data, dict):
  if 'segments_array' in data:
   target = data['segments_array']
  elif 'points' in data:
   target = data['points']
  elif 'discrete_steps' in data:
   target = data['discrete_steps']
  else:
   target = str(data)
 else:
  target = data
 h = hashlib.sha256()
 if isinstance(target, np.ndarray):
  arr = target if target.flags['C_CONTIGUOUS'] else _ascontig(target)
  h.update(str(arr.shape).encode('ascii'))
  h.update(arr.dtype.str.encode('ascii'))
  if arr.size > 0:
   h.update(memoryview(arr).cast('B'))
 elif isinstance(target, (list, tuple)):
  h.update(str(len(target)).encode('ascii'))
  if len(target) > 0 and isinstance(target[0], (list, tuple, np.ndarray)):
   arr = _asarray(target, dtype=_f64)
   h.update(memoryview(arr).cast('B'))
  else:
   h.update(repr(target).encode('utf-8'))
 else:
  h.update(str(target).encode('utf-8'))
 return h.hexdigest()[:16]
class TrajectoryPoints:
 """Wrapper chứa dữ liệu quỹ đạo (N, 7) [t,"""
 def __init__(self, data, metadata=None):
  if isinstance(data, TrajectoryPoints):
   self._data = data._data
   self.metadata = metadata if metadata is not None else dict(data.metadata)
  else:
   arr = np.asarray(data, dtype=np.float64)
   if arr.ndim != 2:
    raise ValueError(f'Dữ liệu quỹ đạo phải là ma trận 2D, nhận được shape: {arr.shape}')
   self._data = np.ascontiguousarray(arr)
   self.metadata = dict(metadata) if metadata else {}
  self._data.flags.writeable = False
  self._t_view = self._data[:, 0]
  self._t_view.flags.writeable = False
  if self._data.shape[1] > 1:
   self._q_view = self._data[:, 1:7] if self._data.shape[1] >= 7 else self._data[:, 1:]
   self._q_view.flags.writeable = False
   q_cols = []
   for i in range(1, min(self._data.shape[1], 7)):
    v = self._data[:, i]
    v.flags.writeable = False
    q_cols.append(v)
   self._q_views = tuple(q_cols)
  else:
   self._q_view = self._data[:, 0:0]
   self._q_views = ()
 @property
 def data(self):
  return self._data
 @property
 def points(self):
  return self._data
 @property
 def t(self):
  return self._t_view
 @property
 def q(self):
  return self._q_view
 @property
 def q1(self):
  return self._q_views[0] if len(self._q_views) > 0 else None
 @property
 def q2(self):
  return self._q_views[1] if len(self._q_views) > 1 else None
 @property
 def q3(self):
  return self._q_views[2] if len(self._q_views) > 2 else None
 @property
 def q4(self):
  return self._q_views[3] if len(self._q_views) > 3 else None
 @property
 def q5(self):
  return self._q_views[4] if len(self._q_views) > 4 else None
 @property
 def q6(self):
  return self._q_views[5] if len(self._q_views) > 5 else None
 @property
 def shape(self):
  return self._data.shape
 @property
 def dtype(self):
  return self._data.dtype
 def __len__(self):
  return len(self._data)
 def __getitem__(self, item):
  sub = self._data[item]
  if isinstance(sub, np.ndarray):
   sub.flags.writeable = False
  return sub
 def __array__(self, dtype=None):
  if dtype is None:
   return self._data
  return self._data.astype(dtype, copy=False)
 def __repr__(self):
  return f'<TrajectoryPoints shape={self._data.shape} dtype={self._data.dtype} read_only=True>'
MAGIC_TRAJ_BIN = b'AGYTRAJ\x01'
MAX_CACHE_BYTES = 512 * 1024 * 1024
_CACHE_DTYPE_KINDS = frozenset('fiub')


def _cache_array_spec(ndim, shape, dtype_raw, flags, version):
 """Kiểm tra cứng header AGYTRAJ: version, flags, ndim, dtype số, kích thước; lỗi -> ValueError."""
 if version < 1 or version > 49:
  raise ValueError(f'Phiên bản cache AGYTRAJ không hỗ trợ: {version}')
 if flags not in (0, 1):
  raise ValueError(f'Cờ cache AGYTRAJ không hợp lệ: {flags}')
 if not 1 <= ndim <= 3:
  raise ValueError(f'Số chiều mảng cache không hợp lệ: {ndim}')
 try:
  dtype = np.dtype(bytes(dtype_raw).rstrip(b'\x00').decode('ascii'))
 except (TypeError, ValueError, UnicodeDecodeError) as e:
  raise ValueError(f'Kiểu dữ liệu cache không hợp lệ: {bytes(dtype_raw)!r}') from e
 if dtype.kind not in _CACHE_DTYPE_KINDS or dtype.hasobject:
  raise ValueError(f'Kiểu dữ liệu cache không phải số: {dtype}')
 count = 1
 for s in shape:
  count *= int(s)
 nbytes = count * dtype.itemsize
 if nbytes > MAX_CACHE_BYTES:
  raise ValueError(f'Cache quá lớn ({nbytes} bytes > {MAX_CACHE_BYTES})')
 return dtype, nbytes


def _cache_inflate(arr_bytes, nbytes):
 """Giải nén zlib có trần max_length chống zip-bomb; sai kích thước -> ValueError."""
 try:
  d = zlib.decompressobj()
  raw = d.decompress(bytes(arr_bytes), nbytes + 1)
 except zlib.error as e:
  raise ValueError(f'Dữ liệu nén cache hỏng: {e}') from e
 if len(raw) != nbytes or d.unconsumed_tail:
  raise ValueError(f'Kích thước giải nén ({len(raw)}) không khớp kích thước khai báo ({nbytes})')
 return raw
_PACK_CACHE_HDR_FIXED = struct.Struct('<8sHHI').pack
_UNPACK_CACHE_HDR_FIXED = struct.Struct('<8sHHI').unpack
_PACK_U32 = struct.Struct('<I').pack
_UNPACK_U32 = struct.Struct('<I').unpack
_PACK_U64 = struct.Struct('<Q').pack


def save_trajectory_cache_bin(data, target=None, metadata=None, compress=False, compression_level=6, _pack_hdr=_PACK_CACHE_HDR_FIXED, _pack_u32=_PACK_U32, _pack_u64=_PACK_U64, _crc32=zlib.crc32):
 """Serialize dữ liệu quỹ đạo nhị phân siêu"""
 import json
 from pathlib import Path
 _asarray, _ascontig, _f64 = (np.asarray, np.ascontiguousarray, np.float64)
 if (isinstance(data, (str, Path)) or hasattr(data, 'write')) and target is not None and (not isinstance(target, (str, Path))) and (not hasattr(target, 'write')):
  data, target = (target, data)
 if isinstance(data, TrajectoryPoints):
  arr = data.data
  if metadata is None:
   metadata = data.metadata
 elif isinstance(data, dict):
  if 'points' in data:
   arr = _asarray(data['points'], dtype=_f64)
  elif 'segments_array' in data:
   arr = _asarray(data['segments_array'])
  else:
   raise ValueError("dict không chứa khóa 'points' hoặc 'segments_array'")
  if metadata is None:
   metadata = {k: v for k, v in data.items() if k not in ('points', 'segments_array')}
 else:
  arr = _asarray(data, dtype=_f64)
  if metadata is None:
   metadata = {}
 arr_c = arr if isinstance(arr, np.ndarray) and arr.flags['C_CONTIGUOUS'] else _ascontig(arr)
 meta_json = json.dumps(metadata, ensure_ascii=True).encode('ascii')
 meta_len = len(meta_json)
 dtype_str = arr_c.dtype.str.encode('ascii').ljust(8, b'\x00')[:8]
 shape = arr_c.shape
 ndim = len(shape)
 shape_bytes = struct.pack(f'<{ndim}I', *shape)
 raw_data_bytes = arr_c.tobytes()
 if compress:
  flags = 1
  payload_data_bytes = zlib.compress(raw_data_bytes, level=compression_level)
 else:
  flags = 0
  payload_data_bytes = raw_data_bytes
 data_len = len(payload_data_bytes)
 header_fixed = _pack_hdr(MAGIC_TRAJ_BIN, 49, flags, meta_len)
 array_header = _pack_u32(ndim) + shape_bytes + dtype_str + _pack_u64(data_len)
 packet_payload = header_fixed + meta_json + array_header + payload_data_bytes
 crc = _crc32(packet_payload)
 full_packet = packet_payload + _pack_u32(crc)
 if target is None:
  return full_packet
 elif hasattr(target, 'write'):
  target.write(full_packet)
  return len(full_packet)
 else:
  with open(target, 'wb') as f:
   f.write(full_packet)
  return len(full_packet)
def load_trajectory_cache_bin(source, as_trajectory_points=True, out=None, use_mmap=False):
 """Deserialize dữ liệu quỹ đạo nhị phân zer"""
 import json
 import mmap
 mm_file = None
 if isinstance(source, memoryview):
  raw = source
 elif isinstance(source, (bytes, bytearray)):
  raw = memoryview(source)
 elif hasattr(source, 'read'):
  data_read = source.read()
  raw = memoryview(data_read)
 elif use_mmap:
  with open(source, 'rb') as f:
   mm_file = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ)
  raw = memoryview(mm_file)
 else:
  with open(source, 'rb') as f:
   data_read = f.read()
  raw = memoryview(data_read)
 if len(raw) < 32:
  raise ValueError(f'Dữ liệu nhị phân quá ngắn ({len(raw)} bytes), không thể là trajectory cache bin.')
 payload = raw[:-4]
 expected_crc = struct.unpack('<I', raw[-4:])[0]
 actual_crc = zlib.crc32(payload)
 if actual_crc != expected_crc:
  raise ValueError(f'Lỗi CRC32 Checksum! Kỳ vọng {expected_crc:#010x}, thực tế {actual_crc:#010x}')
 try:
  magic, version, flags, meta_len = struct.unpack('<8sHHI', payload[:16])
  if magic != MAGIC_TRAJ_BIN:
   raise ValueError(f'Magic header không khớp! Kỳ vọng {MAGIC_TRAJ_BIN}, nhận được {magic}')
  offset = 16
  if offset + meta_len + 4 > len(payload):
   raise ValueError('Header cache bị cắt cụt (meta_len vượt độ dài dữ liệu)')
  meta_json = payload[offset:offset + meta_len]
  offset += meta_len
  metadata = json.loads(bytes(meta_json).decode('ascii')) if meta_len > 0 else {}
  ndim = struct.unpack('<I', payload[offset:offset + 4])[0]
  offset += 4
  if not 1 <= ndim <= 3:
   raise ValueError(f'Số chiều mảng cache không hợp lệ: {ndim}')
  shape = struct.unpack(f'<{ndim}I', payload[offset:offset + ndim * 4])
  offset += ndim * 4
  dtype_raw = payload[offset:offset + 8]
  offset += 8
  data_len = struct.unpack('<Q', payload[offset:offset + 8])[0]
  offset += 8
 except (struct.error, UnicodeDecodeError, json.JSONDecodeError, TypeError) as e:
  raise ValueError(f'Header cache AGYTRAJ hỏng hoặc bị cắt cụt: {e}') from e
 dtype, nbytes = _cache_array_spec(ndim, shape, dtype_raw, flags, version)
 dtype_str = dtype.str
 arr_bytes = payload[offset:offset + data_len]
 if len(arr_bytes) != data_len or offset + data_len != len(payload):
  raise ValueError(f'Độ dài arr_bytes ({len(arr_bytes)}) không khớp với data_len ({data_len})')
 if flags & 1:
  arr_view = np.frombuffer(_cache_inflate(arr_bytes, nbytes), dtype=dtype).reshape(shape)
 else:
  if data_len != nbytes:
   raise ValueError(f'data_len ({data_len}) không khớp kích thước mảng ({nbytes})')
  arr_view = np.frombuffer(arr_bytes, dtype=dtype).reshape(shape)
 if out is not None:
  out = np.asarray(out)
  if out.shape != shape or out.dtype != np.dtype(dtype_str):
   raise ValueError(f'Bộ đệm out có shape/dtype ({out.shape}, {out.dtype}) không khớp với ({shape}, {dtype_str})')
  out[:] = arr_view
  arr_final = out
 else:
  arr_final = arr_view
 if as_trajectory_points:
  return TrajectoryPoints(arr_final, metadata=metadata)
 return (arr_final, metadata)
def save_trajectory_cache_compressed_bin(data, target=None, metadata=None, compression_level=6):
 """Ghi cache quỹ đạo AGYTRAJ nén zlib kèm CRC32 (vỏ mỏng của save_trajectory_cache_bin)."""
 return save_trajectory_cache_bin(data, target=target, metadata=metadata, compress=True, compression_level=compression_level)
def load_trajectory_cache_compressed_bin(source, as_trajectory_points=True, out=None):
 """Đọc cache quỹ đạo AGYTRAJ nén zlib có kiểm tra CRC32 và chặn zip-bomb (vỏ mỏng của load)."""
 return load_trajectory_cache_bin(source, as_trajectory_points=as_trajectory_points, out=out)
def load_or_replan_trajectory_cache_bin(cache_path, *, path=None, spacing_mm=2.0, dt_s=0.03, steps_per_degree, max_rate=50000, max_accel=PLANNING_ACCEL_LIMIT, allow_above_hardware=False, raw_data=None, info=None, expected_params=None, remove_corrupt=True):
 """Nạp cache AGYTRAJ kèm kiểm CRC32/expected_params; tự động xóa tệp hỏng và tái lập lịch sạch từ D2 RAM."""
 import os
 from pathlib import Path
 is_file_path = isinstance(cache_path, (str, Path))
 err_msg = None
 try:
  arr, meta = load_trajectory_cache_bin(cache_path, as_trajectory_points=False)
  arr = np.asarray(arr, dtype=np.float64)
  if arr.ndim != 2 or arr.shape[1] != 7 or len(arr) < 2 or (not np.all(np.isfinite(arr))):
   raise ValueError('Dữ liệu mảng quỹ đạo trong cache không hợp lệ')
  if expected_params:
   for k, v in expected_params.items():
    if k not in meta:
     raise ValueError(f'Cache thiếu tham số metadata bắt buộc: {k}')
    mv = meta[k]
    if isinstance(v, (int, float)) and not isinstance(v, bool) and isinstance(mv, (int, float)) and not isinstance(mv, bool):
     if not math.isclose(float(mv), float(v), rel_tol=1e-9, abs_tol=1e-9):
      raise ValueError(f'Cache lệch tham số {k}: {mv} != {v}')
    elif mv != v:
     raise ValueError(f'Cache lệch tham số {k}: {mv!r} != {v!r}')
  points = [tuple(row) for row in arr]
  segments = list(to_segments(points, steps_per_degree, max_rate=max_rate, max_accel=max_accel, allow_above_hardware=allow_above_hardware))
  if info is not None:
   info['segments'] = segments
  return (points, segments, {'cache_hit': True, 'recovered_from_error': None, 'metadata': meta})
 except (OSError, ValueError, TypeError, struct.error, zlib.error, MemoryError) as exc:
  err_msg = str(exc)
  if remove_corrupt and is_file_path:
   try:
    if os.path.exists(cache_path):
     os.remove(cache_path)
   except OSError:
    pass
 local_info = info if info is not None else {}
 points = excel_cycle(path, spacing_mm=spacing_mm, dt_s=dt_s, steps_per_degree=steps_per_degree, info=local_info, max_rate=max_rate, max_accel=max_accel, allow_above_hardware=allow_above_hardware, raw_data=raw_data)
 segments = local_info.get('segments')
 if segments is None:
  segments = list(to_segments(points, steps_per_degree, max_rate=max_rate, max_accel=max_accel, allow_above_hardware=allow_above_hardware))
 new_meta = dict(expected_params) if expected_params else {}
 new_meta.setdefault('spacing_mm', float(spacing_mm))
 new_meta.setdefault('dt_s', float(dt_s))
 if is_file_path:
  try:
   save_trajectory_cache_bin(np.asarray(points, dtype=np.float64), cache_path, metadata=new_meta)
  except OSError:
   pass
 return (points, segments, {'cache_hit': False, 'recovered_from_error': err_msg, 'metadata': new_meta})
class PingPongTrajectoryBuffers:
 """Bộ Đệm Đôi Ping-Pong (Double-Buffered Me"""
 __slots__ = ('max_points', 'cols', 'dtype', '_points_buffers', '_segments_buffers', '_active_idx', '_active_len', '_active_seg_len', '_swap_count')
 def __init__(self, max_points=50000, cols=7, dtype=None):
  if max_points <= 0 or cols <= 0:
   raise ValueError(f'max_points ({max_points}) và cols ({cols}) phải > 0')
  self.max_points = int(max_points)
  self.cols = int(cols)
  self.dtype = np.dtype(np.float64 if dtype is None else dtype)
  self._points_buffers = (np.zeros((self.max_points, self.cols), dtype=self.dtype), np.zeros((self.max_points, self.cols), dtype=self.dtype))
  self._segments_buffers = (np.zeros((self.max_points, 7), dtype=np.int32), np.zeros((self.max_points, 7), dtype=np.int32))
  self._active_idx = 0
  self._active_len = 0
  self._active_seg_len = 0
  self._swap_count = 0
 @property
 def active_index(self):
  return self._active_idx
 @property
 def standby_index(self):
  return 1 - self._active_idx
 @property
 def active_buffer(self):
  return self._points_buffers[self._active_idx]
 @property
 def standby_buffer(self):
  return self._points_buffers[1 - self._active_idx]
 @property
 def active_segments(self):
  return self._segments_buffers[self._active_idx]
 @property
 def standby_segments(self):
  return self._segments_buffers[1 - self._active_idx]
 @property
 def swap_count(self):
  return self._swap_count
 def acquire_write_buffer(self, n_points=None):
  """Lấy lát cắt bộ đệm ghi (`standby`) cho l"""
  buf = self._points_buffers[1 - self._active_idx]
  if n_points is None:
   return buf
  n = int(n_points)
  if n < 0 or n > self.max_points:
   raise ValueError(f'n_points={n} vượt quá dung lượng bộ đệm Ping-Pong ({self.max_points})')
  return buf[:n]
 def acquire_segments_buffer(self, n_segments=None):
  """Lấy lát cắt bộ đệm phân đoạn int32 (`sta"""
  buf = self._segments_buffers[1 - self._active_idx]
  if n_segments is None:
   return buf
  n = int(n_segments)
  if n < 0 or n > self.max_points:
   raise ValueError(f'n_segments={n} vượt quá dung lượng bộ đệm Ping-Pong ({self.max_points})')
  return buf[:n]
 def commit_swap(self, n_points=None, n_segments=None, _min=min, _int=int):
  """Hoán đổi nguyên tử O(1) bộ đệm `standby`"""
  self._active_idx = 1 - self._active_idx
  self._swap_count += 1
  if n_points is not None:
   self._active_len = _min(_int(n_points), self.max_points)
  elif self._active_len == 0:
   self._active_len = self.max_points
  if n_segments is not None:
   self._active_seg_len = _min(_int(n_segments), self.max_points)
  elif n_points is not None and _int(n_points) > 1:
   self._active_seg_len = _min(_int(n_points) - 1, self.max_points)
  return self.get_active_view()
 def swap(self, n_points=None, n_segments=None):
  """Bí danh của commit_swap. - Function swap"""
  return self.commit_swap(n_points=n_points, n_segments=n_segments)
 def get_active_view(self, n_points=None, _min=min, _int=int):
  """Trả về zero-copy view của quỹ đạo đang h"""
  n = self._active_len if n_points is None else _min(_int(n_points), self.max_points)
  if n <= 0:
   return self._points_buffers[self._active_idx]
  return self._points_buffers[self._active_idx][:n]
 def get_active_segments_view(self, n_segments=None, _min=min, _int=int):
  """Trả về zero-copy view của mảng phân đoạn"""
  n = self._active_seg_len if n_segments is None else _min(_int(n_segments), self.max_points)
  if n <= 0:
   return self._segments_buffers[self._active_idx]
  return self._segments_buffers[self._active_idx][:n]
 def reset(self):
  """Đặt lại trạng thái bộ đệm và xóa dữ liệu"""
  for b in self._points_buffers:
   b.fill(0)
  for s in self._segments_buffers:
   s.fill(0)
  self._active_idx = 0
  self._active_len = 0
  self._active_seg_len = 0
  self._swap_count = 0
 def __getitem__(self, key):
  if key == 'ping' or key == 0:
   return self._points_buffers[0]
  if key == 'pong' or key == 1:
   return self._points_buffers[1]
  if key == 'active':
   return self.get_active_view()
  if key == 'standby':
   return self.standby_buffer
  if key == 'segments_ping':
   return self._segments_buffers[0]
  if key == 'segments_pong':
   return self._segments_buffers[1]
  if key == 'active_segments':
   return self.get_active_segments_view()
  if key == 'standby_segments':
   return self.standby_segments
  if key == 'max_points':
   return self.max_points
  if key == 'cols':
   return self.cols
  if key == 'swap_count':
   return self._swap_count
  raise KeyError(f'Khóa không hợp lệ trong PingPongTrajectoryBuffers: {key}')
 def __contains__(self, key, _valid_keys=frozenset(('ping', 'pong', 0, 1, 'active', 'standby', 'segments_ping', 'segments_pong', 'active_segments', 'standby_segments', 'max_points', 'cols', 'swap_count'))):
  return key in _valid_keys
def build_pingpong_trajectory_buffers(max_points=50000, cols=7, dtype=None):
 """Khởi tạo bộ cấp phát đệm đôi Ping-Pong t"""
 return PingPongTrajectoryBuffers(max_points=max_points, cols=cols, dtype=dtype)
def estimate_phase_bottleneck_bounds_fast(points, scales=None, max_rate=50000, max_accel=PLANNING_ACCEL_LIMIT, interval_us=30000, safety_factor=0.8, *, v_max=None, a_max=None, _isfinite=math.isfinite, _floor=math.floor):
 """Bộ Ước Lượng Cận Dưới Thời Gian Pha & Kh"""
 _asarray, _f64, _ones, _any, _diff, _max, _abs, _ptp, _maximum, _zeros, _sqrt, _argmax = (np.asarray, np.float64, np.ones, np.any, np.diff, np.max, np.abs, np.ptp, np.maximum, np.zeros, np.sqrt, np.argmax)
 if isinstance(points, TrajectoryPoints):
  src = points.data
 else:
  src = _asarray(points, dtype=_f64)
 if src.ndim != 2 or src.shape[1] != 7 or len(src) < 2:
  raise ValueError(f'points phải có shape (N>=2, 7), nhận được {src.shape}')
 if scales is None:
  scales_arr = _ones(6, dtype=_f64)
 else:
  scales_arr = _asarray(scales, dtype=_f64)
 if scales_arr.shape != (6,) or _any(scales_arr <= 0):
  raise ValueError('scales phải là mảng 6 số dương')
 eff_rate = v_max if v_max is not None else max_rate
 eff_accel = a_max if a_max is not None else max_accel
 rate_limits = _axis_limits(eff_rate, 'Giới hạn tốc độ STEP')
 accel_limits = _axis_limits(eff_accel, 'Giới hạn gia tốc STEP')
 t = src[:, 0]
 T_src = float(t[-1] - t[0])
 if T_src <= 0.0 or not _isfinite(T_src):
  raise ValueError('Thời gian nguồn phải tăng dương hữu hạn')
 u = (t - t[0]) / T_src
 du = _diff(u)
 if _any(du <= 0.0):
  raise ValueError('Mốc thời gian nguồn phải tăng nghiêm ngặt')
 s_steps = src[:, 1:7] * scales_arr[None, :]
 ds = _diff(s_steps, axis=0)
 v_u = ds / du[:, None]
 peak_vu = _max(_abs(v_u), axis=0)
 ptp_steps = _ptp(s_steps, axis=0)
 t_vel = _maximum(peak_vu / rate_limits, ptp_steps / rate_limits)
 if len(src) >= 3:
  du_mid = 0.5 * (du[:-1] + du[1:])
  a_u = _diff(v_u, axis=0) / du_mid[:, None]
  peak_au = _max(_abs(a_u), axis=0)
 else:
  peak_au = _zeros(6, dtype=_f64)
 t_acc = _sqrt(_maximum(0.0, peak_au / accel_limits))
 t_joint = _maximum(t_vel, t_acc)
 bj_idx = int(_argmax(t_joint))
 t_lb = float(t_joint[bj_idx])
 b_type = 'rate' if t_vel[bj_idx] >= t_acc[bj_idx] else 'accel'
 dt_s = float(interval_us) * 1e-06
 sf = min(1.0, max(0.05, float(safety_factor)))
 min_seg_exact = max(1, int(_floor(t_lb / dt_s)))
 min_seg_safe = max(1, int(_floor(t_lb * sf / dt_s)))
 return {'t_vel_per_joint_s': t_vel, 't_acc_per_joint_s': t_acc, 't_joint_bounds_s': t_joint, 't_lower_bound_s': t_lb, 'bottleneck_joint': bj_idx + 1, 'bottleneck_type': b_type, 'min_segments_analytical': min_seg_exact, 'min_segments_safe': min_seg_safe}
def verify_cycle_closure_and_duration_determinism_fast(points, segments=None, steps_per_degree=None, target_duration_s=None, duration_tol_s=0.05, closure_tol_deg=0.0001, tick_grid_us=10, min_interval_us=2000, max_interval_us=60000, max_rate=50000, max_accel=20000, *, segment_mode='auto'):
 """Kiểm toán khép vòng chu trình, tổng xung, giới hạn V/A từng đoạn và lưới thời gian STM32."""
 if segments is None and steps_per_degree is None:
  raise ValueError('Phải cung cấp segments hoặc steps_per_degree để kiểm định khép vòng xung')
 if segment_mode not in ('auto', 'absolute', 'delta'):
  raise ValueError("segment_mode phải thuộc ('auto', 'absolute', 'delta')")
 if isinstance(points, TrajectoryPoints) or (hasattr(points, 'metadata') and hasattr(points, 'data')):
  pts = np.asarray(points.data, dtype=np.float64)
 else:
  pts = np.asarray(points, dtype=np.float64)
 if pts.ndim != 2 or pts.shape[1] != 7 or len(pts) < 2:
  raise ValueError(f'points phải có shape (N>=2, 7), nhận được {pts.shape}')
 finite_ok = bool(np.all(np.isfinite(pts)))
 t_col = pts[:, 0]
 strict_t_ok = bool(np.all(np.diff(t_col) > 0.0)) if finite_ok else False
 pts_dur = float(t_col[-1] - t_col[0]) if finite_ok else 0.0
 closure_err = np.abs(pts[-1, 1:7] - pts[0, 1:7])
 max_closure = float(np.max(closure_err))
 closure_ok = bool(finite_ok and strict_t_ok and (max_closure <= float(closure_tol_deg)))
 grid = int(tick_grid_us)
 min_us = int(min_interval_us)
 max_us = int(max_interval_us)
 rate_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP')
 accel_limits = _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 scales = None
 if steps_per_degree is not None:
  scales = steps_per_degree if isinstance(steps_per_degree, np.ndarray) and steps_per_degree.dtype == np.float64 else np.asarray(steps_per_degree, dtype=np.float64).reshape(6)
  if scales.shape != (6,) or not np.all(np.isfinite(scales)) or np.any(scales <= 0):
   raise ValueError('steps_per_degree phải gồm 6 số dương hữu hạn')
 if segments is not None:
  if isinstance(segments, np.ndarray):
   raw_seg = np.asarray(segments, dtype=np.int64)
  else:
   seg_list = list(segments)
   if len(seg_list) == 0:
    raise ValueError('segments không được rỗng')
   first_el = seg_list[0]
   if isinstance(first_el, (tuple, list)) and len(first_el) == 2 and isinstance(first_el[1], (tuple, list, np.ndarray)):
    raw_seg = np.array([[int(dt_u), *map(int, st)] for dt_u, st in seg_list], dtype=np.int64)
   else:
    raw_seg = np.asarray(seg_list, dtype=np.int64)
  if raw_seg.ndim != 2 or raw_seg.shape[1] != 7 or len(raw_seg) == 0:
   raise ValueError(f'segments phải có shape (M>=1, 7), nhận được {raw_seg.shape}')
  us_col = raw_seg[:, 0]
  cols_16 = raw_seg[:, 1:7]
  seg_dur = float(np.sum(us_col)) * 1e-06
  safe_us = np.maximum(us_col, 1)[:, None]
  allowance = accel_limits[None, :] * (safe_us * 1e-06) + (1000000.0 / safe_us)
  if scales is not None:
   q_start_steps = np.rint(pts[0, 1:7] * scales).astype(np.int64)
  else:
   q_start_steps = np.zeros(6, dtype=np.int64)
   for j in range(6):
    q0_j = float(pts[0, j + 1])
    if abs(q0_j) <= 1e-9:
     q_start_steps[j] = 0
    elif float(np.max(np.abs(pts[:, j + 1] - q0_j))) <= 1e-9:
     q_start_steps[j] = int(cols_16[0, j])
    elif len(cols_16) == len(pts) - 1:
     q1m = pts[1:, j + 1]
     denom_j = float(np.dot(q1m, q1m))
     if denom_j > 1e-12:
      sc_j = float(np.dot(q1m, cols_16[:, j].astype(np.float64))) / denom_j
      if sc_j > 0.0:
       q_start_steps[j] = int(round(q0_j * sc_j))
     else:
      q_start_steps[j] = int(cols_16[0, j])
    else:
     q_start_steps[j] = int(cols_16[0, j])
  if segment_mode == 'delta':
   is_delta = True
  elif segment_mode == 'absolute':
   is_delta = False
  elif scales is not None and len(cols_16) == len(pts) - 1:
   exp_targets = np.rint(pts[1:, 1:7] * scales[None, :]).astype(np.int64)
   exp_deltas = np.diff(np.rint(pts[:, 1:7] * scales[None, :]).astype(np.int64), axis=0)
   err_abs = int(np.max(np.abs(cols_16 - exp_targets)))
   err_del = int(np.max(np.abs(cols_16 - exp_deltas)))
   is_delta = err_del < err_abs
  else:
   if len(cols_16) != len(pts) - 1:
    is_delta = True
   else:
    nonzero_stationary_zero_col = any(
     abs(float(pts[0, j + 1])) > 1e-6 and np.all(cols_16[:, j] == 0)
     for j in range(6)
    )
    has_nonzero_stationary_anchor = any(
     abs(float(pts[0, j + 1])) > 1e-6
     and float(np.max(np.abs(pts[:, j + 1] - float(pts[0, j + 1])))) <= 1e-9
     and int(cols_16[0, j]) != 0
     and bool(np.all(cols_16[:, j] == cols_16[0, j]))
     and (float(pts[0, j + 1]) * float(cols_16[0, j]) > 0.0)
     for j in range(6)
    )
    if nonzero_stationary_zero_col:
     is_delta = True
    elif has_nonzero_stationary_anchor:
     is_delta = False
    else:
     geom_conflict_abs = False
     for j in range(6):
      q_all = pts[:, j + 1]
      q0_j = float(q_all[0])
      q1m = q_all[1:]
      dq1m = np.diff(q_all)
      c_j = cols_16[:, j].astype(np.float64)
      if not np.any(c_j != 0.0):
       continue
      q_ptp = float(np.ptp(q_all))
      if q_ptp <= 1e-9:
       if abs(q0_j) <= 1e-9 or not np.all(c_j == c_j[0]):
        geom_conflict_abs = True
        break
       continue
      if np.all(q1m >= -1e-9) and np.any(c_j < 0.0):
       geom_conflict_abs = True
       break
      if np.all(q1m <= 1e-9) and np.any(c_j > 0.0):
       geom_conflict_abs = True
       break
      zero_q_mask = np.abs(q1m) <= 1e-9
      if np.any(zero_q_mask) and np.any(np.abs(c_j[zero_q_mask]) > 0.5):
       geom_conflict_abs = True
       break
      denom_abs = float(np.dot(q1m, q1m))
      sc_abs = float(np.dot(q1m, c_j)) / denom_abs if denom_abs > 1e-12 else -1.0
      err_abs_g = float(np.max(np.abs(c_j - np.rint(q1m * sc_abs)))) if sc_abs > 0.0 else 1e18
      denom_del = float(np.dot(dq1m, dq1m))
      sc_del = float(np.dot(dq1m, c_j)) / denom_del if denom_del > 1e-12 else -1.0
      err_del_g = float(np.max(np.abs(c_j - np.rint(dq1m * sc_del)))) if sc_del > 0.0 else 1e18
      if sc_abs <= 0.0 or err_abs_g > 1.0:
       geom_conflict_abs = True
       break
      if err_del_g + 1e-9 < err_abs_g:
       geom_conflict_abs = True
       break
     is_delta = bool(geom_conflict_abs)
  if is_delta:
   step_deltas = cols_16
   pulse_sum = np.sum(step_deltas, axis=0, dtype=np.int64)
  else:
   targets_seg = cols_16
   pulse_sum = targets_seg[-1] - q_start_steps
   all_targets = np.vstack([q_start_steps[None, :], targets_seg])
   step_deltas = np.diff(all_targets, axis=0)
  grid_ok = bool(np.all(us_col % grid == 0) and np.all((us_col >= min_us) & (us_col <= max_us)))
  rates = step_deltas * (1000000.0 / safe_us)
  delta_rates = np.diff(rates, axis=0, prepend=np.zeros((1, 6), dtype=np.float64))
  limits_ok = bool(
   np.all(np.abs(rates) <= rate_limits[None, :] + 1e-09)
   and np.all(np.abs(delta_rates) <= allowance + 1e-09)
   and np.all(np.abs(rates[-1]) <= allowance[-1] + 1e-09)
  )
  grid_ok = bool(grid_ok and limits_ok)
 else:
  q_start_steps = np.rint(pts[0, 1:7] * scales).astype(np.int64)
  q_end_steps = np.rint(pts[-1, 1:7] * scales).astype(np.int64)
  pulse_sum = q_end_steps - q_start_steps
  seg_dur = pts_dur
  dt_us = np.rint(np.diff(t_col) * 1000000.0).astype(np.int64)
  all_targets = np.rint(pts[:, 1:7] * scales[None, :]).astype(np.int64)
  step_deltas = np.diff(all_targets, axis=0)
  safe_us = np.maximum(dt_us, 1)[:, None]
  rates = step_deltas * (1000000.0 / safe_us)
  allowance = accel_limits[None, :] * (safe_us * 1e-06) + (1000000.0 / safe_us)
  delta_rates = np.diff(rates, axis=0, prepend=np.zeros((1, 6), dtype=np.float64))
  limits_ok = bool(
   np.all(np.abs(rates) <= rate_limits[None, :] + 1e-09)
   and np.all(np.abs(delta_rates) <= allowance + 1e-09)
   and np.all(np.abs(rates[-1]) <= allowance[-1] + 1e-09)
  )
  grid_ok = bool(np.all(dt_us % grid == 0) and np.all((dt_us >= min_us) & (dt_us <= max_us)) and limits_ok)
 zero_pulse_ok = bool(np.all(pulse_sum == 0))
 if target_duration_s is not None:
  tgt = float(target_duration_s)
  dur_err = abs(seg_dur - tgt)
  dur_ok = bool(dur_err <= float(duration_tol_s) and abs(pts_dur - seg_dur) <= float(duration_tol_s))
 else:
  dur_err = abs(pts_dur - seg_dur)
  dur_ok = bool(dur_err <= float(duration_tol_s))
 all_ok = bool(closure_ok and zero_pulse_ok and dur_ok and grid_ok)
 return {'closure_err_deg': closure_err, 'max_closure_err_deg': max_closure, 'closure_ok': closure_ok, 'cyclic_pulse_sum': pulse_sum, 'cyclic_zero_pulse_ok': zero_pulse_ok, 'points_duration_s': pts_dur, 'segments_duration_s': seg_dur, 'duration_error_s': dur_err, 'duration_ok': dur_ok, 'grid_and_bounds_ok': grid_ok, 'all_deterministic_ok': all_ok, 'point_count': int(len(pts))}
def __getattr__(name):
 if name == 'MOVE_STRUCT_DTYPE':
  val = _get_move_struct_dtype()
  globals()['MOVE_STRUCT_DTYPE'] = val
  return val
 if name in ('csv', 'hashlib', 'io', 'json', 'mmap'):
  import importlib
  m = importlib.import_module(name)
  globals()[name] = m
  return m
 if name == 'Path':
  from pathlib import Path
  globals()['Path'] = Path
  return Path
 raise AttributeError(f'module {__name__!r} has no attribute {name!r}')
