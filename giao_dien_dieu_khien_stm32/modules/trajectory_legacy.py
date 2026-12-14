# v480
"""Excel D2 trajectory parser, spatial resampler, and zero-drift step quantizer."""
import hashlib
import math
import os
import re
import struct
from pathlib import Path
import numpy as np
from . import dh_nghich as nghich
from .thong_so_robot import Q_HOME_DO, Q_HOME_RAD as _TS_Q_HOME_RAD, DEG_TO_RAD, RAD_TO_DEG
Q_HOME_DEFAULT = np.asarray(Q_HOME_DO, dtype=np.float64)
Q_NHA = Q_HOME_DEFAULT
Q_HOME_RAD = np.asarray(_TS_Q_HOME_RAD, dtype=np.float64)
RPY_DEFAULT = np.array([180.0, 0.0, 0.0])
R_DEFAULT_3X3 = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])
Q_HOME_DEFAULT.setflags(write=False)
Q_HOME_RAD.setflags(write=False)
RPY_DEFAULT.setflags(write=False)
R_DEFAULT_3X3.setflags(write=False)
COS_ALPHA = (0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
SIN_ALPHA = (1.0, 0.0, 1.0, -1.0, 1.0, 0.0)
A_MM_CONST = (55.0, 320.0, 0.0, 0.0, 0.0, 0.0)
D_MM_CONST = (130.0, 0.0, 0.0, 360.0, 0.0, 136.0)
_CACHE_D2_RAW = {}
_CACHE_D2_RESAMPLED = {}
_CACHE_EXCEL_WORKBOOK_PARSER = {}
_MAX_LRU_CACHE_ENTRIES = 16
_RE_COL_MAP = {'x': re.compile('^x(?:\\s*\\(mm\\)|\\s*\\[mm\\]|_mm)?$', re.IGNORECASE), 'y': re.compile('^y(?:\\s*\\(mm\\)|\\s*\\[mm\\]|_mm)?$', re.IGNORECASE), 'z': re.compile('^z(?:\\s*\\(mm\\)|\\s*\\[mm\\]|_mm)?$', re.IGNORECASE), 'rx': re.compile('^rx(?:\\s*\\(deg\\)|\\s*\\[deg\\]|_deg)?$', re.IGNORECASE), 'ry': re.compile('^ry(?:\\s*\\(deg\\)|\\s*\\[deg\\]|_deg)?$', re.IGNORECASE), 'rz': re.compile('^rz(?:\\s*\\(deg\\)|\\s*\\[deg\\]|_deg)?$', re.IGNORECASE)}
def cumulative_arc_length(points, out=None, _asarray=np.asarray, _f64=np.float64, _sqrt=np.sqrt, _cumsum=np.cumsum, _empty=np.empty, _zeros=np.zeros, _diff=np.diff, _abs=np.abs):
 """Tính độ dài cung tích lũy cho chuỗi điểm (0.0 chính xác khi đứng yên)."""
 pts = points if isinstance(points, np.ndarray) and points.dtype == _f64 else _asarray(points, dtype=_f64)
 N = len(pts)
 if N < 2:
  res = out if out is not None else _zeros(N, dtype=_f64)
  if out is not None and N == 1:
   res[0] = 0.0
  return res
 if pts.ndim == 2 and pts.shape[1] == 3:
  dx = pts[1:, 0] - pts[:-1, 0]
  dy = pts[1:, 1] - pts[:-1, 1]
  dz = pts[1:, 2] - pts[:-1, 2]
  ds = _sqrt(dx * dx + dy * dy + dz * dz)
 elif pts.ndim > 1:
  ds = np.linalg.norm(_diff(pts, axis=0), axis=1)
 else:
  ds = _abs(_diff(pts))
 res = out if out is not None else _empty(N, dtype=_f64)
 res[0] = 0.0
 _cumsum(ds, out=res[1:])
 return res
class LoiNhap(ValueError):
 """Lỗi do thông số nhập: hiện lên ô lỗi của"""
class PointArray(np.ndarray):
 """NumPy array with safe truth-value evalua"""
 def __new__(cls, arr):
  return np.asarray(arr).view(cls)
 def __bool__(self):
  if self.ndim == 0:
   return bool(self.item())
  return len(self) > 0
def _clone_cached_dict(d, _array=np.array, _ndarray=np.ndarray, _point_arr=PointArray):
 out = {}
 for k, v in d.items():
  if isinstance(v, _point_arr):
   out[k] = _point_arr(_array(v, copy=True))
  elif isinstance(v, _ndarray):
   out[k] = v.copy()
  elif isinstance(v, list):
   out[k] = list(v)
  elif isinstance(v, dict):
   out[k] = _clone_cached_dict(v)
  else:
   out[k] = v
 return out
def _lru_get(cache, key):
 val = cache.pop(key, None)
 if val is not None:
  cache[key] = val
 return val
def _lru_put(cache, key, val, max_entries=_MAX_LRU_CACHE_ENTRIES):
 cache.pop(key, None)
 while len(cache) >= max_entries:
  del cache[next(iter(cache))]
 cache[key] = val
def _parse_spacing_mm(val, label='Khoảng cách bước d', _isfinite=math.isfinite):
 if val is None or isinstance(val, bool):
  raise LoiNhap(f'{label} phải là số dương (mm)')
 try:
  s = float(val.strip().replace(',', '.')) if isinstance(val, str) else float(val)
 except (TypeError, ValueError, OverflowError) as exc:
  raise LoiNhap(f'{label} phải là số dương (mm)') from exc
 if not _isfinite(s) or s <= 0.0:
  raise LoiNhap(f'{label} phải là số dương (mm)')
 return s
def _resolve_excel_path(duong_dan, _fspath=os.fspath, _isdir=os.path.isdir, _exists=os.path.exists):
 if duong_dan is None or isinstance(duong_dan, bool) or (not isinstance(duong_dan, (str, os.PathLike))):
  raise LoiNhap('Đường dẫn tệp Excel không hợp lệ hoặc để trống')
 s_raw = _fspath(duong_dan)
 if isinstance(s_raw, bytes):
  s_raw = s_raw.decode('utf-8', errors='replace')
 if not s_raw.strip():
  raise LoiNhap('Đường dẫn tệp Excel không được để trống')
 try:
  abs_p = str(Path(s_raw).resolve())
 except (TypeError, ValueError, OSError) as exc:
  raise LoiNhap(f'Đường dẫn tệp Excel không hợp lệ: {exc}') from exc
 if _isdir(abs_p):
  raise LoiNhap(f'Đường dẫn là thư mục, cần chọn tệp Excel (.xlsx): {duong_dan}')
 if not _exists(abs_p):
  raise LoiNhap(f'Không mở được Excel: không tìm thấy tệp {duong_dan}')
 return abs_p
def hinh_thang(t, T, ta, td, _where=np.where, _clip=np.clip):
 """Tỉ lệ quãng đường s(t) trong [0, 1]: tăn"""
 t = _clip(t, 0.0, T)
 vm = 1.0 / (T - 0.5 * (ta + td))
 half_vm_inv_ta = (0.5 * vm) / max(float(ta), 1e-300)
 half_vm_inv_td = (0.5 * vm) / max(float(td), 1e-300)
 dt_dec = T - t
 with np.errstate(all='ignore'):
  s = _where(t < ta, half_vm_inv_ta * (t * t), _where(t <= T - td, vm * (t - 0.5 * ta), 1.0 - half_vm_inv_td * (dt_dec * dt_dec)))
 return _clip(s, 0.0, 1.0)
def _cung_tich_luy(Pd, _cum_arc=cumulative_arc_length):
 """Độ dài cộng dồn dọc đường gấp khúc Pd (N"""
 return _cum_arc(Pd)
def _slerp_rpy_degrees(c, arc, RPY_input, _asarray=np.asarray, _f64=np.float64, _allclose=np.allclose, _broadcast_to=np.broadcast_to):
 """SO(3) Geodesic shortest-path Quaternion SLERP for variable RPY (extrinsic XYZ roll-pitch-yaw), with O(1) constant fast-path."""
 rpy_in = RPY_input if isinstance(RPY_input, np.ndarray) and RPY_input.dtype == _f64 else _asarray(RPY_input, dtype=_f64)
 c_arr = c if isinstance(c, np.ndarray) and c.dtype == _f64 else _asarray(c, dtype=_f64)
 m_out = len(c_arr)
 if m_out == 0:
  return np.zeros((0, 3), dtype=_f64)
 if _allclose(rpy_in, rpy_in[0], atol=1e-12, rtol=0.0):
  return _broadcast_to(_asarray(rpy_in[0], dtype=_f64), (m_out, 3)).copy()
 half_rad = np.radians(rpy_in) * 0.5
 rx_h, ry_h, rz_h = (half_rad[:, 0], half_rad[:, 1], half_rad[:, 2])
 cx, sx = (np.cos(rx_h), np.sin(rx_h))
 cy, sy = (np.cos(ry_h), np.sin(ry_h))
 cz, sz = (np.cos(rz_h), np.sin(rz_h))
 q_knots = np.empty((len(rpy_in), 4), dtype=_f64)
 q_knots[:, 0] = cz * cy * cx + sz * sy * sx
 q_knots[:, 1] = cz * cy * sx - sz * sy * cx
 q_knots[:, 2] = cz * sy * cx + sz * cy * sx
 q_knots[:, 3] = sz * cy * cx - cz * sy * sx
 q_norms = np.maximum(np.linalg.norm(q_knots, axis=1), 1e-15)
 q_knots /= q_norms[:, None]
 for k in range(1, len(q_knots)):
  if float(np.dot(q_knots[k - 1], q_knots[k])) < 0.0:
   q_knots[k] = -q_knots[k]
 arc_arr = arc if isinstance(arc, np.ndarray) and arc.dtype == _f64 else _asarray(arc, dtype=_f64)
 n_seg = max(0, len(arc_arr) - 2)
 idx = np.clip(np.searchsorted(arc_arr, c_arr, side='right') - 1, 0, n_seg)
 d_arc = np.maximum(arc_arr[idx + 1] - arc_arr[idx], 1e-15)
 tau = np.clip((c_arr - arc_arr[idx]) / d_arc, 0.0, 1.0)
 q0 = q_knots[idx]
 q1 = q_knots[idx + 1].copy()
 dots = np.sum(q0 * q1, axis=1)
 neg_mask = dots < 0.0
 if np.any(neg_mask):
  q1[neg_mask] = -q1[neg_mask]
  dots[neg_mask] = -dots[neg_mask]
 dots_c = np.clip(dots, -1.0, 1.0)
 omega = np.arccos(dots_c)
 sin_omega = np.sin(omega)
 small = sin_omega < 1e-07
 sin_safe = np.where(small, 1.0, sin_omega)
 w0 = np.where(small, 1.0 - tau, np.sin((1.0 - tau) * omega) / sin_safe)
 w1 = np.where(small, tau, np.sin(tau * omega) / sin_safe)
 q_interp = w0[:, None] * q0 + w1[:, None] * q1
 q_interp /= np.maximum(np.linalg.norm(q_interp, axis=1), 1e-15)[:, None]
 qw, qx, qy, qz = (q_interp[:, 0], q_interp[:, 1], q_interp[:, 2], q_interp[:, 3])
 r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
 r10 = 2.0 * (qx * qy + qw * qz)
 r20 = 2.0 * (qx * qz - qw * qy)
 r21 = 2.0 * (qy * qz + qw * qx)
 r22 = 1.0 - 2.0 * (qx * qx + qy * qy)
 r01 = 2.0 * (qx * qy - qw * qz)
 r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
 sy_v = np.clip(-r20, -1.0, 1.0)
 pitch_c = np.arcsin(sy_v)
 cy_v = np.hypot(r00, r10)
 sing_p = cy_v < 1e-07
 roll_c = np.arctan2(r21, r22)
 yaw_c = np.arctan2(r10, r00)
 roll_a = np.arctan2(-r21, -r22)
 pitch_a = np.where(pitch_c >= 0.0, math.pi - pitch_c, -math.pi - pitch_c)
 yaw_a = np.arctan2(-r10, -r00)
 rpy_in_rad = np.unwrap(np.radians(rpy_in), axis=0)
 yaw_ref = rpy_in_rad[idx, 2] + tau * (rpy_in_rad[idx + 1, 2] - rpy_in_rad[idx, 2])
 delta_sing = np.arctan2(np.where(sy_v >= 0.0, r01, -r01), r11)
 roll_sing = np.where(sy_v >= 0.0, yaw_ref + delta_sing, delta_sing - yaw_ref)
 rpy_rad = np.empty((m_out, 3), dtype=_f64)
 prev = rpy_in_rad[0].copy()
 two_pi = 2.0 * math.pi
 for k in range(m_out):
  if sing_p[k]:
   p_k = prev[1] + ((float(pitch_c[k]) - prev[1] + math.pi) % two_pi - math.pi)
   y_k = prev[2] + ((float(yaw_ref[k]) - prev[2] + math.pi) % two_pi - math.pi)
   r_raw = (y_k + float(delta_sing[k])) if sy_v[k] >= 0.0 else (float(delta_sing[k]) - y_k)
   r_k = prev[0] + ((r_raw - prev[0] + math.pi) % two_pi - math.pi)
   cur = np.array([r_k, p_k, y_k], dtype=_f64)
  else:
   c1 = np.array([
    prev[0] + ((float(roll_c[k]) - prev[0] + math.pi) % two_pi - math.pi),
    prev[1] + ((float(pitch_c[k]) - prev[1] + math.pi) % two_pi - math.pi),
    prev[2] + ((float(yaw_c[k]) - prev[2] + math.pi) % two_pi - math.pi),
   ], dtype=_f64)
   c2 = np.array([
    prev[0] + ((float(roll_a[k]) - prev[0] + math.pi) % two_pi - math.pi),
    prev[1] + ((float(pitch_a[k]) - prev[1] + math.pi) % two_pi - math.pi),
    prev[2] + ((float(yaw_a[k]) - prev[2] + math.pi) % two_pi - math.pi),
   ], dtype=_f64)
   cur = c1 if float(np.sum((c1 - prev) ** 2)) <= float(np.sum((c2 - prev) ** 2)) else c2
  rpy_rad[k] = cur
  prev = cur
 rpy_deg = np.degrees(rpy_rad)
 rpy_deg[0] = rpy_in[0]
 rpy_deg[-1] = rpy_in[-1] + 360.0 * np.rint((rpy_deg[-1] - rpy_in[-1]) / 360.0)
 return rpy_deg
def giai_ik(P, RPY, q0_do=None, _asarray=np.asarray, _f64=np.float64, _deg_to_rad=DEG_TO_RAD, _all=np.all, _abs=np.abs):
 """IK cả quỹ đạo, chuỗi nghiệm liên tục (dh"""
 q0_rad = Q_HOME_RAD if q0_do is None else np.radians(q0_do)
 rpy_arr = RPY if isinstance(RPY, np.ndarray) and RPY.dtype == _f64 else _asarray(RPY, dtype=_f64)
 if rpy_arr.ndim == 2 and len(rpy_arr) > 0 and _all(_abs(rpy_arr - RPY_DEFAULT) < 1e-06):
  Rs = [R_DEFAULT_3X3] * len(rpy_arr)
 else:
  Rs = nghich.rpy_sang_R_nhieu(rpy_arr * _deg_to_rad).tolist()
 p_arr = P if isinstance(P, np.ndarray) and P.dtype == _f64 else _asarray(P, dtype=_f64)
 return nghich.ik_lien_tuc(Rs, p_arr, q0_rad)
def _bao_loi_ik(t, P, loi, nhay):
 """Lỗi IK -> LoiNhap: điểm ngoài vùng hoạt"""
 if loi:
  dong = [f'{len(loi)}/{len(P)} điểm ngoài vùng hoạt động của robot:']
  dong += [f'  điểm {k + 1} (' + (f't = {t[k]:.3f} s, ' if t is not None else '') + f'x y z = {P[k, 0]:.1f} {P[k, 1]:.1f} {P[k, 2]:.1f} mm): {ly}' for k, ly in loi[:8]]
  if len(loi) > 8:
   dong.append(f'  ... và {len(loi) - 8} điểm khác')
  raise LoiNhap('\n'.join(dong))
 if nhay:
  raise LoiNhap('\n'.join(['Không có nghiệm IK liên tục: dù chọn nhánh nào, robot cũng phải nhảy tư thế đột ngột:'] + nghich.mo_ta_nhay(nhay, t) + ['Quỹ đạo buộc khớp vượt giới hạn hoặc đi qua điểm kỳ dị: dời quỹ đạo, đổi góc quay khâu cuối.']))
def tao_d1_di_qua_diem(P_input, RPY_input, source_rows, sample_count=None):
 """Chèn điểm trên từng cạnh Excel và giữ ng"""
 import heapq
 if P_input is None or RPY_input is None or source_rows is None:
  raise LoiNhap('Quỹ đạo d1 cần ít nhất 2 điểm XYZ/RPY hợp lệ')
 try:
  P_input = P_input if isinstance(P_input, np.ndarray) and P_input.dtype == np.float64 else np.asarray(P_input, dtype=np.float64)
  RPY_input = RPY_input if isinstance(RPY_input, np.ndarray) and RPY_input.dtype == np.float64 else np.asarray(RPY_input, dtype=np.float64)
  n_rows = len(source_rows)
 except (TypeError, ValueError) as exc:
  raise LoiNhap('Quỹ đạo d1 cần ít nhất 2 điểm XYZ/RPY hợp lệ') from exc
 if P_input.ndim != 2 or P_input.shape[1] != 3 or len(P_input) < 2 or (RPY_input.shape != P_input.shape) or (n_rows != len(P_input)):
  raise LoiNhap('Quỹ đạo d1 cần ít nhất 2 điểm XYZ/RPY hợp lệ')
 if len(P_input) > 30001:
  raise LoiNhap('Excel d1 có quá 30001 điểm; vượt giới hạn 30000 đoạn truyền một lượt')
 if not np.all(np.isfinite(P_input)) or not np.all(np.isfinite(RPY_input)):
  raise LoiNhap('Điểm d1 có tọa độ hoặc góc không hữu hạn')
 lengths = np.linalg.norm(np.diff(P_input, axis=0), axis=1)
 repeated = np.flatnonzero(lengths < 1e-09)
 if len(repeated):
  k = int(repeated[0])
  raise LoiNhap(f'Excel hàng {source_rows[k]} và {source_rows[k + 1]} trùng XYZ; không thể chia khoảng cách 3D đều khi có bước dài 0')
 def allocate(count):
  divisions = [1] * len(lengths)
  heap = [(-float(L * L / 2), i) for i, L in enumerate(lengths)]
  heapq.heapify(heap)
  for _ in range(count - len(P_input)):
   _, i = heapq.heappop(heap)
   divisions[i] += 1
   k = divisions[i]
   heapq.heappush(heap, (-float(lengths[i] ** 2 / (k * (k + 1))), i))
  step_lengths = lengths / divisions
  spread = float(np.ptp(step_lengths) / np.mean(np.repeat(step_lengths, divisions)))
  return (divisions, spread)
 if sample_count is None:
  first = max(200, len(P_input))
  options = [(allocate(count)[1], count) for count in range(first, min(first + 5, 30002))]
  sample_count = next((count for spread, count in options if spread <= 0.01), min(options)[1])
 else:
  try:
   if isinstance(sample_count, bool) or int(sample_count) != sample_count:
    raise ValueError
  except (TypeError, ValueError, OverflowError) as e:
   raise LoiNhap('Số điểm d1 phải là số nguyên') from e
 sample_count = int(sample_count)
 if not len(P_input) <= sample_count <= 30001:
  raise LoiNhap(f'Số điểm d1 phải từ {len(P_input)} đến 30001 (gồm điểm Excel)')
 divisions, _ = allocate(sample_count)
 P = [P_input[0].copy()]
 labels, waypoint_indices = ([str(source_rows[0])], [0])
 for i, count in enumerate(divisions):
  for j in range(1, count + 1):
   if j == count:
    P.append(P_input[i + 1].copy())
    labels.append(str(source_rows[i + 1]))
    waypoint_indices.append(len(P) - 1)
   else:
    f = j / count
    P.append(P_input[i] + f * (P_input[i + 1] - P_input[i]))
    labels.append(f'{source_rows[i]}–{source_rows[i + 1]}')
 P = np.asarray(P, dtype=np.float64)
 RPY = _slerp_rpy_degrees(_cung_tich_luy(P), _cung_tich_luy(P_input), RPY_input)
 for idx_wp, k_src in zip(waypoint_indices, range(len(RPY_input))):
  RPY[idx_wp] = RPY_input[k_src] + 360.0 * np.rint((RPY[idx_wp] - RPY_input[k_src]) / 360.0)
 distances = np.linalg.norm(np.diff(P, axis=0), axis=1)
 return {'t': np.linspace(0.0, 1.0, sample_count), 'P': P, 'RPY': RPY, 'labels': labels, 'waypoint_indices': waypoint_indices, 'input_P': PointArray(P_input), 'input_RPY': PointArray(RPY_input), 'input_rows': list(source_rows), 'distances': distances}
def tao_d1_theo_buoc(P_input, RPY_input, source_rows, spacing, _asarray=np.asarray, _f64=np.float64, _all=np.all, _any=np.any, _isfinite=np.isfinite, _diff=np.diff, _allclose=np.allclose, _ascontig=np.ascontiguousarray, _int64=np.int64):
 """Lấy mẫu bước XYZ cố định; giữ đầu/cuối,"""
 spacing = _parse_spacing_mm(spacing, 'Khoảng cách điểm d1')
 if P_input is None or RPY_input is None or source_rows is None:
  raise LoiNhap('Quỹ đạo d1 cần ít nhất 2 điểm XYZ/RPY hợp lệ')
 try:
  P_input = P_input if isinstance(P_input, np.ndarray) and P_input.dtype == _f64 else _asarray(P_input, dtype=_f64)
  RPY_input = RPY_input if isinstance(RPY_input, np.ndarray) and RPY_input.dtype == _f64 else _asarray(RPY_input, dtype=_f64)
  n_rows = len(source_rows)
 except (TypeError, ValueError) as exc:
  raise LoiNhap('Quỹ đạo d1 cần ít nhất 2 điểm XYZ/RPY hợp lệ') from exc
 if P_input.ndim != 2 or P_input.shape[1] != 3 or len(P_input) < 2 or (RPY_input.shape != P_input.shape) or (n_rows != len(P_input)):
  raise LoiNhap('Quỹ đạo d1 cần ít nhất 2 điểm XYZ/RPY hợp lệ')
 if len(P_input) > 30001:
  raise LoiNhap('Excel d1 có quá 30001 điểm; vượt giới hạn 30000 đoạn truyền một lượt')
 if not _all(_isfinite(P_input)) or not _all(_isfinite(RPY_input)):
  raise LoiNhap('Điểm d1 có tọa độ hoặc góc không hữu hạn')
 diff_p = _diff(P_input, axis=0)
 dist_sq = diff_p[:, 0] * diff_p[:, 0] + diff_p[:, 1] * diff_p[:, 1] + diff_p[:, 2] * diff_p[:, 2]
 if _any(dist_sq < 1e-18):
  keep = [0]
  for k in range(1, len(P_input)):
   d_sq_k = (P_input[k, 0] - P_input[keep[-1], 0]) ** 2 + (P_input[k, 1] - P_input[keep[-1], 1]) ** 2 + (P_input[k, 2] - P_input[keep[-1], 2]) ** 2
   if d_sq_k < 1e-18:
    if not _allclose(RPY_input[k], RPY_input[keep[-1]], atol=1e-09, rtol=0):
     raise LoiNhap(f'Hàng {source_rows[k]}: cùng XYZ nhưng đổi RPY; cần lịch quay riêng cho đoạn dài 0')
   else:
    keep.append(k)
  P_input, RPY_input = (P_input[keep], RPY_input[keep])
  source_rows = [source_rows[k] for k in keep]
  if len(P_input) < 2:
   raise LoiNhap('Quỹ đạo d1 cần ít nhất 2 điểm XYZ/RPY hợp lệ')
 tol = max(1e-08, spacing * 1e-08)
 cache_key = None
 try:
  p_c = P_input if (isinstance(P_input, np.ndarray) and P_input.dtype == _f64 and P_input.flags['C_CONTIGUOUS']) else _ascontig(P_input, dtype=_f64)
  rpy_c = RPY_input if (isinstance(RPY_input, np.ndarray) and RPY_input.dtype == _f64 and RPY_input.flags['C_CONTIGUOUS']) else _ascontig(RPY_input, dtype=_f64)
  rows_c = _ascontig(source_rows, dtype=_int64)
  h_d2 = hashlib.blake2b(digest_size=16)
  h_d2.update(struct.pack('<QQd', len(p_c), len(rows_c), float(spacing)))
  h_d2.update(memoryview(p_c).cast('B'))
  h_d2.update(memoryview(rpy_c).cast('B'))
  h_d2.update(memoryview(rows_c).cast('B'))
  cache_key = h_d2.digest()
  cached = _lru_get(_CACHE_D2_RESAMPLED, cache_key)
  if isinstance(cached, dict):
   res_hit = _clone_cached_dict(cached)
   res_hit['input_P'] = PointArray(P_input)
   res_hit['input_RPY'] = PointArray(RPY_input)
   res_hit['input_rows'] = list(source_rows)
   return res_hit
 except Exception:
  cache_key = None
 arc = _cung_tich_luy(P_input)
 def march(path, path_arc, _sqrt=math.sqrt, _len=len, _max=max, _int=int, _range=range, _clip=np.clip, _searchsorted=np.searchsorted):
  pts_l = path.tolist()
  arc_l = path_arc.tolist()
  n_pts = _len(pts_l)
  end_arc = float(arc_l[-1])
  px, py, pz = pts_l[0]
  positions = [0.0]
  samples = [[px, py, pz]]
  c = 0.0
  j = 1
  d_sq = spacing * spacing
  on_seg = True
  while j < n_pts:
   bx, by, bz = pts_l[j]
   dx = bx - px
   dy = by - py
   dz = bz - pz
   dist_sq = dx * dx + dy * dy + dz * dz
   if on_seg and dist_sq >= d_sq:
    dist_b = _sqrt(dist_sq)
    seg_rem_arc = arc_l[j] - c
    m = _max(1, _int((dist_b - 1e-12) // spacing))
    if _len(samples) + m > 30001:
     raise LoiNhap('Quỹ đạo chia lại vượt 30001 điểm; tăng bước mm')
    inv_dist = spacing / dist_b
    sx = dx * inv_dist
    sy = dy * inv_dist
    sz = dz * inv_dist
    arc_step = spacing * (seg_rem_arc / dist_b)
    done_early = False
    for k in _range(1, m + 1):
     ck = c + k * arc_step
     positions.append(ck)
     samples.append([px + k * sx, py + k * sy, pz + k * sz])
     if end_arc - ck <= tol:
      c = ck
      px, py, pz = samples[-1]
      done_early = True
      break
    if done_early:
     break
    c += m * arc_step
    px += m * sx
    py += m * sy
    pz += m * sz
    if end_arc - c <= tol:
     break
    continue
   sharp_apex = None
   while j < n_pts:
    bx, by, bz = pts_l[j]
    dx = bx - px
    dy = by - py
    dz = bz - pz
    d2_cur = dx * dx + dy * dy + dz * dz
    if d2_cur >= d_sq:
     break
    if sharp_apex is None and 0 < j < n_pts - 1 and (arc_l[j] > c + tol) and (d2_cur > 1e-18):
     ax0, ay0, az0 = pts_l[j - 1]
     nx0, ny0, nz0 = pts_l[j + 1]
     e1x, e1y, e1z = (bx - ax0, by - ay0, bz - az0)
     e2x, e2y, e2z = (nx0 - bx, ny0 - by, nz0 - bz)
     n1_sq = e1x * e1x + e1y * e1y + e1z * e1z
     n2_sq = e2x * e2x + e2y * e2y + e2z * e2z
     if n1_sq > 1e-18 and n2_sq > 1e-18:
      dot12 = e1x * e2x + e1y * e2y + e1z * e2z
      if dot12 < 0.0 and dot12 * dot12 > 0.25 * n1_sq * n2_sq:
       sharp_apex = j
    j += 1
    on_seg = False
   if sharp_apex is not None and (j >= n_pts or arc_l[j] - c > 1.5 * spacing):
    c = arc_l[sharp_apex]
    px, py, pz = pts_l[sharp_apex]
    j = sharp_apex + 1
    on_seg = True
    positions.append(c)
    samples.append([px, py, pz])
    if _len(samples) > 30001:
     raise LoiNhap('Quỹ đạo chia lại vượt 30001 điểm; tăng bước mm')
    if end_arc - c <= tol:
     break
    continue
   if j >= n_pts:
    if end_arc - c > spacing + tol:
     cn_arc = c + spacing
     k_seg = _int(_clip(_searchsorted(path_arc, cn_arc, side='right') - 1, 0, n_pts - 2))
     seg_len = arc_l[k_seg + 1] - arc_l[k_seg]
     u_arc = (cn_arc - arc_l[k_seg]) / seg_len if seg_len > 1e-18 else 0.0
     ax_s, ay_s, az_s = pts_l[k_seg]
     bx_s, by_s, bz_s = pts_l[k_seg + 1]
     nx_p = ax_s + u_arc * (bx_s - ax_s)
     ny_p = ay_s + u_arc * (by_s - ay_s)
     nz_p = az_s + u_arc * (bz_s - az_s)
     if (nx_p - px) ** 2 + (ny_p - py) ** 2 + (nz_p - pz) ** 2 > 1e-18:
      c = cn_arc
      px, py, pz = (nx_p, ny_p, nz_p)
      j = k_seg + 1
      on_seg = True
      positions.append(c)
      samples.append([px, py, pz])
      if _len(samples) > 30001:
       raise LoiNhap('Quỹ đạo chia lại vượt 30001 điểm; tăng bước mm')
      if end_arc - c <= tol:
       break
      continue
    break
   if j > 0 and arc_l[j - 1] > c:
    ax, ay, az = pts_l[j - 1]
    ca = arc_l[j - 1]
   else:
    ax, ay, az = (px, py, pz)
    ca = c
   ex = bx - ax
   ey = by - ay
   ez = bz - az
   A_q = ex * ex + ey * ey + ez * ez
   if A_q <= 0.0:
    j += 1
    on_seg = False
    continue
   fx = ax - px
   fy = ay - py
   fz = az - pz
   B_q = 2.0 * (fx * ex + fy * ey + fz * ez)
   C_q = fx * fx + fy * fy + fz * fz - d_sq
   disc = B_q * B_q - 4.0 * A_q * C_q
   u = (-B_q + _sqrt(disc if disc > 0.0 else 0.0)) / (2.0 * A_q)
   if u < 0.0:
    u = 0.0
   elif u > 1.0:
    u = 1.0
   cn = ca + u * (arc_l[j] - ca)
   if cn <= c + 1e-12:
    break
   c = cn
   px = ax + u * ex
   py = ay + u * ey
   pz = az + u * ez
   on_seg = True
   positions.append(c)
   samples.append([px, py, pz])
   if len(samples) > 30001:
    raise LoiNhap('Quỹ đạo chia lại vượt 30001 điểm; tăng bước mm')
   if end_arc - c <= tol:
    break
  lx, ly, lz = pts_l[-1]
  sx_last, sy_last, sz_last = samples[-1]
  residual = _sqrt((lx - sx_last) ** 2 + (ly - sy_last) ** 2 + (lz - sz_last) ** 2)
  if residual > tol:
   positions.append(end_arc)
   samples.append([lx, ly, lz])
  else:
   positions[-1] = end_arc
   samples[-1] = [lx, ly, lz]
  valid = len(samples) >= 2 and (residual <= tol or residual <= spacing + tol)
  return (np.asarray(positions, dtype=np.float64), np.asarray(samples, dtype=np.float64), residual, valid)
 c, points, residual, valid = march(P_input, arc)
 remainder_end = 'cuối'
 if not valid:
  rev_path = P_input[::-1]
  cr, pr, rr, reverse_valid = march(rev_path, _cung_tich_luy(rev_path))
  if not reverse_valid:
   if spacing > float(arc[-1]) + tol:
    raise LoiNhap(f'Bước lấy mẫu d ({spacing:g} mm) lớn hơn tổng chiều dài quỹ đạo D2 khép kín ({arc[-1]:.3f} mm); cần giảm bước d.')
   raise LoiNhap(f'Không tìm được bước {spacing:g} mm trên toàn d1 với một bước dư <2 mm: dò từ đầu dư {residual:.6f} mm, dò từ cuối dư {rr:.6f} mm. Cần đổi bước hoặc đường đi; ví dụ đường thẳng 25 mm, bước 10 mm luôn dư 5 mm.')
  total = arc[-1]
  c, points, residual = (total - cr[::-1], pr[::-1].copy(), rr)
  remainder_end = 'đầu'
 if len(points) > 30001:
  raise LoiNhap('Quỹ đạo chia lại vượt 30001 điểm; tăng bước mm')
 rpy = _slerp_rpy_degrees(c, arc, RPY_input)
 rpy[0] = RPY_input[0]
 rpy[-1] = RPY_input[-1] + 360.0 * np.rint((rpy[-1] - RPY_input[-1]) / 360.0)
 arc_idx = np.clip(np.searchsorted(arc, c, side='right') - 1, 0, len(arc) - 2)
 labels = [f'{source_rows[i]}–{source_rows[i + 1]}' for i in arc_idx]
 labels[0], labels[-1] = (str(source_rows[0]), str(source_rows[-1]))
 source_slots = np.clip(np.searchsorted(c, arc), 0, len(c) - 1)
 k0 = np.maximum(0, source_slots - 1)
 k1 = source_slots
 m0 = np.abs(c[k0] - arc) <= tol
 m1 = np.abs(c[k1] - arc) <= tol
 indices = sorted(set(k0[m0].tolist() + k1[m1].tolist()))
 res_dict = dict(t=c / max(float(c[-1]), 1e-12), s_mm=c.copy(), P=points, RPY=rpy, labels=labels, waypoint_indices=indices, input_P=PointArray(P_input), input_RPY=PointArray(RPY_input), input_rows=list(source_rows), distances=np.linalg.norm(np.diff(points, axis=0), axis=1), remainder=residual, remainder_end=remainder_end)
 if cache_key is not None:
  _lru_put(_CACHE_D2_RESAMPLED, cache_key, dict(t=res_dict['t'].copy(), s_mm=res_dict['s_mm'].copy(), P=points.copy(), RPY=rpy.copy(), labels=list(labels), waypoint_indices=list(indices), distances=res_dict['distances'].copy(), remainder=residual, remainder_end=remainder_end))
 return res_dict
def doc_d1_realtime_excel(duong_dan, sample_count=None):
 """Đọc các điểm d1 XYZ, góc RPY tùy chọn; t"""
 abs_p = _resolve_excel_path(duong_dan)
 cache_key = None
 try:
  st = os.stat(abs_p)
  cache_key = (abs_p, st.st_mtime, st.st_size, sample_count)
  cached_data = _lru_get(_CACHE_EXCEL_WORKBOOK_PARSER, cache_key)
  if cached_data is not None:
   return _clone_cached_dict(cached_data)
 except Exception:
  cache_key = None
 try:
  from openpyxl import load_workbook
  wb = load_workbook(abs_p, read_only=True, data_only=True)
 except Exception as e:
  raise LoiNhap(f'Không mở được Excel: {e}') from e
 points, angles, source_rows = ([], [], [])
 duplicate_rows = []
 defaults = (180.0, 0.0, 0.0)
 orientation_columns = (3, 4, 5)
 position_columns = (0, 1, 2)
 try:
  def _is_blank_cell(v):
   return v is None or (isinstance(v, str) and (not v.strip()))
  def coordinate_columns(row, axes):
   names = [str(value).strip().lower() if value is not None else '' for value in row]
   columns = []
   for axis in axes:
    pattern = _RE_COL_MAP.get(axis)
    if pattern:
     matches = [i for i, name in enumerate(names) if pattern.match(name)]
    else:
     suffix = '(?:\\s*\\(deg\\)|\\s*\\[deg\\]|_deg)?' if axis.startswith('r') else '(?:\\s*\\(mm\\)|\\s*\\[mm\\]|_mm)?'
     matches = [i for i, name in enumerate(names) if re.fullmatch(re.escape(axis) + suffix, name)]
    if len(matches) > 1:
     raise LoiNhap(f'Tiêu đề Excel có nhiều cột {axis.upper()}, không thể chọn chắc chắn')
    columns.append(matches[0] if matches else None)
   return tuple(columns)
  candidates = []
  sheets = [wb['POINTS_XYZ_MM']] if 'POINTS_XYZ_MM' in wb.sheetnames else [wb['XYZ_SPLINE']] if 'XYZ_SPLINE' in wb.sheetnames else list(wb)
  for sheet in sheets:
   if not hasattr(sheet, 'iter_rows'):
    continue
   first = next((row for row in sheet.iter_rows(values_only=True) if any((not _is_blank_cell(v) for v in row))), ())
   if None not in coordinate_columns(first, ('x', 'y', 'z')):
    candidates.append(sheet)
  if len(candidates) != 1:
   raise LoiNhap('Excel cần đúng một sheet tọa độ với tiêu đề X/Y/Z (mm); thiếu, mơ hồ hoặc đơn vị khác mm. Không tự đoán cột/sheet.')
  worksheet = candidates[0]
  header_seen = False
  for row_number, row in enumerate(worksheet.iter_rows(values_only=True), 1):
   if all((_is_blank_cell(v) for v in row)):
    continue
   if not header_seen:
    position_columns = coordinate_columns(row, ('x', 'y', 'z'))
    orientation_columns = coordinate_columns(row, ('rx', 'ry', 'rz'))
    header_seen = True
    continue
   indices = position_columns + orientation_columns
   if all((_is_blank_cell(row[idx] if idx is not None and idx < len(row) else None) for idx in indices)):
    continue
   values = []
   for column, index in enumerate(indices):
    value = row[index] if index is not None and index < len(row) else None
    if _is_blank_cell(value):
     if column < 3:
      raise LoiNhap(f"Excel hàng {row_number}: thiếu tọa độ {'xyz'[column]}")
     values.append(defaults[column - 3])
     continue
    try:
     if isinstance(value, bool):
      raise ValueError
     number = float(value.strip().replace(',', '.')) if isinstance(value, str) else float(value)
    except (TypeError, ValueError, OverflowError) as e:
     raise LoiNhap(f'Excel hàng {row_number}: cột {index + 1} phải là số') from e
    if not math.isfinite(number):
     raise LoiNhap(f'Excel hàng {row_number}: cột {index + 1} không hữu hạn')
    values.append(number)
   if points:
    lp = points[-1]
    la = angles[-1]
    if abs(lp[0] - values[0]) <= 1e-09 and abs(lp[1] - values[1]) <= 1e-09 and (abs(lp[2] - values[2]) <= 1e-09) and (abs(la[0] - values[3]) <= 1e-09) and (abs(la[1] - values[4]) <= 1e-09) and (abs(la[2] - values[5]) <= 1e-09):
     duplicate_rows.append(row_number)
     continue
   points.append(values[:3])
   angles.append(values[3:])
   source_rows.append(row_number)
 finally:
  try:
   wb.close()
  except Exception:
   pass
 if len(points) < 2:
  raise LoiNhap('Excel d1 cần ít nhất 2 điểm XYZ')
 result = tao_d1_di_qua_diem(points, angles, source_rows, sample_count)
 result['removed_duplicate_rows'] = duplicate_rows
 result['worksheet'] = worksheet.title
 result['xyz_columns'] = position_columns
 result['units'] = 'mm (explicit header or application XYZ import convention)'
 result['orientation_policy'] = 'RPY degrees; missing components inherit (180,0,0), R=Rz*Ry*Rx; model assumption'
 if cache_key is not None:
  _lru_put(_CACHE_EXCEL_WORKBOOK_PARSER, cache_key, _clone_cached_dict(result))
 return result
def fk_batch(Q_rad, return_full=False, out=None):
 """Tính toán động học thuận TCP đồng thời c"""
 from .dh_thuan import fk_batch as dh_fk_batch
 return dh_fk_batch(Q_rad, return_full=return_full, out=out)
def tinh_jacobian(q_rad, _asarray=np.asarray, _zeros=np.zeros, _cross=np.cross, _f64=np.float64):
 """Tính toán ma trận Jacobian hình học (Geo"""
 from . import dh_thuan
 q = _asarray(q_rad, dtype=_f64).flatten()
 if len(q) != 6:
  raise ValueError('Cần vector 6 góc khớp (radian) để tính ma trận Jacobian')
 F = dh_thuan.fk_all(q)
 pe = F[6, :3, 3]
 J = _zeros((6, 6), dtype=_f64)
 for i in range(6):
  z_prev = F[i, :3, 2]
  p_prev = F[i, :3, 3]
  J[:3, i] = _cross(z_prev, pe - p_prev)
  J[3:, i] = z_prev
 return J
def _csv_points_to_raw(pts, _asarray=np.asarray, _array=np.array, _f64=np.float64, _radians=np.radians, _sqrt=np.sqrt, _maximum=np.maximum, _where=np.where, _arctan2=np.arctan2, _degrees=np.degrees, _column_stack=np.column_stack, _diff=np.diff, _max=np.max, _abs=np.abs, _any=np.any, _flatnonzero=np.flatnonzero, _concatenate=np.concatenate):
 """Ánh xạ dữ liệu quỹ đạo CSV sang cấu trúc"""
 if hasattr(pts, 'data') and isinstance(pts.data, np.ndarray):
  pts = pts.data
 if isinstance(pts, np.ndarray):
  q_deg = _asarray(pts[:, 1:7], dtype=_f64)
 else:
  q_deg = _array([pt[1:7] for pt in pts], dtype=_f64)
 q_rad = _radians(q_deg)
 T = fk_batch(q_rad, return_full=True)
 all_P = T[:, :3, 3]
 R = T[:, :3, :3]
 sy = -R[:, 2, 0]
 cy = _sqrt(_maximum(0.0, 1.0 - sy * sy))
 sing = cy <= 1e-06
 rx = _where(sing, _arctan2(-R[:, 1, 2], R[:, 1, 1]), _arctan2(R[:, 2, 1], R[:, 2, 2]))
 ry = _where(sing, _arctan2(sy, 0.0), _arctan2(sy, cy))
 rz = _where(sing, 0.0, _arctan2(R[:, 1, 0], R[:, 0, 0]))
 all_RPY = _degrees(_column_stack([rx, ry, rz]))
 if len(all_P) > 1:
  diff_p = np.linalg.norm(_diff(all_P, axis=0), axis=1)
  diff_rpy = _max(_abs(_diff(all_RPY, axis=0)), axis=1)
  dup_mask = (diff_p < 1e-06) & (diff_rpy < 0.0001)
  if _any(dup_mask):
   removed_duplicate_rows = (_flatnonzero(dup_mask) + 2).tolist()
   keep_mask = _concatenate([[True], ~dup_mask])
   input_P = all_P[keep_mask]
   input_RPY = all_RPY[keep_mask]
   input_rows = (_flatnonzero(keep_mask) + 1).tolist()
  else:
   removed_duplicate_rows = []
   input_P = all_P
   input_RPY = all_RPY
   input_rows = list(range(1, len(all_P) + 1))
 else:
  removed_duplicate_rows = []
  input_P = all_P
  input_RPY = all_RPY
  input_rows = [1]
 return {'worksheet': 'CSV', 'xyz_columns': (1, 2, 3), 'removed_duplicate_rows': removed_duplicate_rows, 'input_P': input_P, 'input_RPY': input_RPY, 'input_rows': input_rows, 'units': 'mm', 'csv_points': pts}
DIR_SETUP_TIME_US = 10
def trajectory_digest(data):
 """Tính toán chữ ký digest O(1) kiểm tra nh"""
 from . import trajectory as traj
 return traj.trajectory_digest(data)
def smooth_corner_transitions_quintic_batch(t_arr, v_arr, transition_width_s=0.5, out=None):
 """Vectorized Quintic Corner Transition Vel"""
 t = np.asarray(t_arr, dtype=np.float64)
 v = np.asarray(v_arr, dtype=np.float64)
 N = len(v)
 if N < 4:
  return np.copy(v) if out is None else out
 v_out = np.copy(v) if out is None else out
 if out is not None:
  v_out[:] = v
 dt = np.diff(t)
 dt_pos = np.maximum(dt, 1e-06)
 a = np.diff(v) / dt_pos
 da = np.diff(a)
 corner_indices = np.flatnonzero(np.abs(da) > 0.01) + 1
 if len(corner_indices) == 0:
  return v_out
 cluster_centers = []
 if len(corner_indices) > 0:
  curr_cluster = [corner_indices[0]]
  for idx in corner_indices[1:]:
   if idx - curr_cluster[-1] <= 5:
    curr_cluster.append(idx)
   else:
    cluster_centers.append(int(np.median(curr_cluster)))
    curr_cluster = [idx]
  cluster_centers.append(int(np.median(curr_cluster)))
 half_w = float(transition_width_s) / 2.0
 for idx in cluster_centers:
  t_corner = t[idx]
  t_start = t_corner - half_w
  t_end = t_corner + half_w
  i_s = np.searchsorted(t, t_start)
  i_e = np.searchsorted(t, t_end)
  if i_e - i_s < 4 or i_s <= 0 or i_e >= N:
   continue
  h = t[i_e - 1] - t[i_s]
  if h <= 1e-06:
   continue
  u = (t[i_s:i_e] - t[i_s]) / h
  v_s = v[i_s]
  v_e = v[i_e - 1]
  dv = v_e - v_s
  a1 = a[max(0, i_s - 1)]
  a2 = a[min(len(a) - 1, i_e)]
  H1 = 10.0 * u ** 3 - 15.0 * u ** 4 + 6.0 * u ** 5
  H2 = u - 6.0 * u ** 3 + 8.0 * u ** 4 - 3.0 * u ** 5
  H3 = -4.0 * u ** 3 + 7.0 * u ** 4 - 3.0 * u ** 5
  v_cand = v_s + dv * H1 + a1 * h * H2 + a2 * h * H3
  B = u ** 3 * (1.0 - u) ** 3
  d_sub = dt_pos[i_s:i_e]
  area_orig = np.sum(v[i_s:i_e] * d_sub)
  area_cand = np.sum(v_cand * d_sub)
  sum_B = np.sum(B * d_sub)
  corr = (area_orig - area_cand) / max(sum_B, 1e-09)
  v_out[i_s:i_e] = v_cand + corr * B
 return v_out
def save_trajectory_cache_bin(data, target=None, metadata=None):
 """Lưu cache quỹ đạo nhị phân siêu tốc kèm"""
 from . import trajectory as traj
 return traj.save_trajectory_cache_bin(data, target=target, metadata=metadata)
def load_trajectory_cache_bin(source, as_trajectory_points=True, out=None, use_mmap=False):
 """Nạp cache quỹ đạo nhị phân zero-copy kèm"""
 from . import trajectory as traj
 return traj.load_trajectory_cache_bin(source, as_trajectory_points=as_trajectory_points, out=out, use_mmap=use_mmap)
def stream_segments_in_chunks(segments_or_points, chunk_size=256, chunk_buffer=None, yield_bytes=False, steps_per_degree=None, initial_steps=None, _asarray=np.asarray, _int32=np.int32, _empty_like=np.empty_like, _empty=np.empty, _clip=np.clip):
 """Bộ mã hóa phát phân đoạn theo khối kích"""
 from . import trajectory as traj
 if hasattr(segments_or_points, 'metadata') and hasattr(segments_or_points, 'data'):
  raw_input = _asarray(segments_or_points.data)
 else:
  raw_input = _asarray(segments_or_points)
 is_already_delta = False
 if raw_input.dtype == _int32 and raw_input.ndim == 2 and (raw_input.shape[1] == 7) and (steps_per_degree is None):
  segments_arr = raw_input
  is_already_delta = True
 elif steps_per_degree is not None:
  segments_arr = traj.to_segments_array(raw_input, steps_per_degree)
 else:
  segments_arr = _asarray(raw_input, dtype=_int32)
 M = len(segments_arr)
 if M == 0:
  return
 intervals = segments_arr[:, 0]
 targets = segments_arr[:, 1:7]
 if is_already_delta:
  deltas = targets
 else:
  deltas = _empty_like(targets)
  if initial_steps is not None:
   init_s = _asarray(initial_steps, dtype=_int32)
   deltas[0] = targets[0] - init_s
  else:
   deltas[0] = targets[0]
  if M > 1:
   deltas[1:] = targets[1:] - targets[:-1]
 c_size = int(chunk_size)
 if c_size <= 0:
  raise ValueError(f'chunk_size phải > 0, nhận được {chunk_size}')
 buf = chunk_buffer if chunk_buffer is not None and chunk_buffer.shape == (c_size, 7) and (chunk_buffer.dtype == _int32) else _empty((c_size, 7), dtype=_int32)
 num_chunks = (M + c_size - 1) // c_size
 for c in range(num_chunks):
  i_s = c * c_size
  i_e = min(M, (c + 1) * c_size)
  cnt = i_e - i_s
  buf[:cnt, 0] = _clip(intervals[i_s:i_e], 2000, 60000)
  buf[:cnt, 1:7] = deltas[i_s:i_e]
  chunk_view = buf[:cnt]
  if yield_bytes:
   yield chunk_view.tobytes()
  else:
   yield chunk_view
def quantize_steps_packed_into(points_or_segments, out, steps_per_degree=None, initial_steps=None, _asarray=np.asarray, _int32=np.int32, _int64=np.int64, _f64=np.float64, _clip=np.clip, _zeros=np.zeros, _ones=np.ones, _diff=np.diff, _rint=np.rint):
 """Bộ Lượng Tử Hóa Delta Xung Tại Chỗ Không"""
 if out is None or not isinstance(out, np.ndarray) or out.dtype != _int32 or (out.ndim != 2) or (out.shape[1] != 7):
  raise ValueError('out phải là mảng NumPy contiguous int32 với shape (M, 7)')
 if hasattr(points_or_segments, 'metadata') and hasattr(points_or_segments, 'data'):
  raw_input = _asarray(points_or_segments.data)
 else:
  raw_input = _asarray(points_or_segments)
 if raw_input.ndim != 2 or raw_input.shape[1] != 7:
  raise ValueError(f'points_or_segments phải có shape (N, 7), nhận được {raw_input.shape}')
 M_out = out.shape[0]
 if raw_input.shape[0] == M_out and raw_input.dtype == _int32:
  intervals = raw_input[:, 0]
  targets = raw_input[:, 1:7]
  out[:, 0] = _clip(intervals, 2000, 60000)
  if initial_steps is not None:
   init_s = _asarray(initial_steps, dtype=_int32)
  else:
   init_s = _zeros(6, dtype=_int32)
  out[0, 1:7] = targets[0] - init_s
  if M_out > 1:
   out[1:, 1:7] = targets[1:] - targets[:-1]
  return out
 N = len(raw_input)
 if N - 1 != M_out and N != M_out:
  raise ValueError(f'Số lượng dòng out ({M_out}) không khớp với dữ liệu vào (N={N}, kỳ vọng N-1={N - 1} hoặc N={N})')
 if N - 1 == M_out:
  t = raw_input[:, 0]
  q = raw_input[:, 1:7]
  dt_s = _diff(t)
  out[:, 0] = _clip(_rint(dt_s * 1000000.0), 2000.0, 60000.0).astype(_int32)
  if steps_per_degree is not None:
   scales = _asarray(steps_per_degree, dtype=_f64)
  else:
   scales = _ones(6, dtype=_f64)
  ideal_pulses = q * scales[None, :]
  if initial_steps is not None:
   s0 = _asarray(initial_steps, dtype=_int64)
  else:
   s0 = _rint(ideal_pulses[0]).astype(_int64)
  ideal_target = ideal_pulses[1:] - ideal_pulses[0] + s0
  target_discrete = _rint(ideal_target).astype(_int64)
  out[0, 1:7] = target_discrete[0] - s0
  if M_out > 1:
   out[1:, 1:7] = target_discrete[1:] - target_discrete[:-1]
  return out
 else:
  intervals = raw_input[:, 0]
  out[:, 0] = _clip(_rint(intervals), 2000.0, 60000.0).astype(_int32)
  if steps_per_degree is not None:
   scales = _asarray(steps_per_degree, dtype=_f64)
   ideal_pulses = raw_input[:, 1:7] * scales[None, :]
  else:
   ideal_pulses = raw_input[:, 1:7]
  if initial_steps is not None:
   s0 = _asarray(initial_steps, dtype=_int64)
  else:
   s0 = _zeros(6, dtype=_int64)
  target_discrete = _rint(ideal_pulses + s0).astype(_int64)
  out[0, 1:7] = target_discrete[0] - s0
  if M_out > 1:
   out[1:, 1:7] = target_discrete[1:] - target_discrete[:-1]
  return out
def synchronize_6axis_step_intervals_batch(points_or_segments, steps_per_degree=None, initial_steps=None, tick_grid_us=10, min_interval_us=2000, max_interval_us=60000, out=None, _asarray=np.asarray, _int32=np.int32, _int64=np.int64, _f64=np.float64, _empty=np.empty, _rint=np.rint, _clip=np.clip, _ones=np.ones, _zeros=np.zeros):
 """Bộ Đồng Bộ Hóa Chu Kỳ Bước Đa Trục Theo"""
 if hasattr(points_or_segments, 'metadata') and hasattr(points_or_segments, 'data'):
  raw_input = _asarray(points_or_segments.data)
 else:
  raw_input = _asarray(points_or_segments)
 if raw_input.ndim != 2 or raw_input.shape[1] != 7:
  raise ValueError(f'points_or_segments phải có shape (N, 7), nhận được {raw_input.shape}')
 N = len(raw_input)
 is_points = N > 1 and raw_input.dtype != _int32
 M = N - 1 if is_points else N
 if out is not None:
  if not isinstance(out, np.ndarray) or out.dtype != _int32 or out.shape != (M, 7):
   raise ValueError(f"out phải là mảng NumPy int32 shape ({M}, 7), nhận được ({getattr(out, 'shape', None)}, {getattr(out, 'dtype', None)})")
  res_out = out
 else:
  res_out = _empty((M, 7), dtype=_int32)
 grid = int(tick_grid_us)
 if is_points:
  t = raw_input[:, 0]
  t_accum_us = (t[1:] - t[0]) * 1000000.0
  t_grid = _rint(t_accum_us / grid).astype(_int64) * grid
  intervals = _empty(M, dtype=_int64)
  intervals[0] = int(t_grid[0])
  if M > 1:
   intervals[1:] = t_grid[1:] - t_grid[:-1]
  res_out[:, 0] = _clip(intervals, int(min_interval_us), int(max_interval_us)).astype(_int32)
 else:
  raw_intervals = raw_input[:, 0]
  intervals_grid = _rint(raw_intervals / grid).astype(_int64) * grid
  res_out[:, 0] = _clip(intervals_grid, int(min_interval_us), int(max_interval_us)).astype(_int32)
 res_out[:, 0] = res_out[:, 0] // grid * grid
 if steps_per_degree is not None:
  scales = _asarray(steps_per_degree, dtype=_f64)
 else:
  scales = _ones(6, dtype=_f64)
 if is_points:
  q = raw_input[:, 1:7]
  ideal_pulses = q * scales[None, :]
  if initial_steps is not None:
   s0 = _asarray(initial_steps, dtype=_int64)
  else:
   s0 = _rint(ideal_pulses[0]).astype(_int64)
  target_discrete = _rint(ideal_pulses[1:] - ideal_pulses[0] + s0).astype(_int64)
  res_out[0, 1:7] = target_discrete[0] - s0
  if M > 1:
   res_out[1:, 1:7] = target_discrete[1:] - target_discrete[:-1]
 elif raw_input.dtype == _int32 and steps_per_degree is None:
  res_out[:, 1:7] = raw_input[:, 1:7]
 else:
  ideal_pulses = raw_input[:, 1:7] * scales[None, :]
  if initial_steps is not None:
   s0 = _asarray(initial_steps, dtype=_int64)
  else:
   s0 = _zeros(6, dtype=_int64)
  target_discrete = _rint(ideal_pulses + s0).astype(_int64)
  res_out[0, 1:7] = target_discrete[0] - s0
  if M > 1:
   res_out[1:, 1:7] = target_discrete[1:] - target_discrete[:-1]
 return res_out
def stabilize_cruise_step_intervals_batch(segments, jitter_tol_us=30, min_run_len=4, tick_grid_us=10, min_interval_us=2000, max_interval_us=60000, out=None, _asarray=np.asarray, _int32=np.int32, _int64=np.int64, _intp=np.intp, _f64=np.float64, _rint=np.rint, _clip=np.clip, _mean=np.mean, _abs=np.abs, _diff=np.diff, _flatnonzero=np.flatnonzero, _empty=np.empty, _sum=np.sum):
 """Bộ ổn định chu kỳ hành trình đều kiểu Kl"""
 raw = segments if isinstance(segments, np.ndarray) and segments.dtype == _int32 else _asarray(segments, dtype=_int32)
 if raw.ndim != 2 or raw.shape[1] != 7 or len(raw) == 0:
  raise ValueError(f'segments phải có shape (M>=1, 7), nhận được {raw.shape}')
 M = raw.shape[0]
 grid = int(tick_grid_us)
 min_us = int(min_interval_us)
 max_us = int(max_interval_us)
 tol = int(jitter_tol_us)
 min_len = max(2, int(min_run_len))
 dt_in = _rint(raw[:, 0].astype(_f64) / float(grid)).astype(_int64) * grid
 _clip(dt_in, min_us, max_us, out=dt_in)
 dt_out = dt_in.copy()
 jitter_before = float(_mean(_abs(_diff(dt_in)))) if M > 1 else 0.0
 stabilized_runs = 0
 stabilized_segs = 0
 if M >= min_len:
  is_break = _abs(_diff(dt_in)) > tol
  break_idx = _flatnonzero(is_break) + 1
  starts = _empty(len(break_idx) + 1, dtype=_intp)
  ends = _empty(len(break_idx) + 1, dtype=_intp)
  starts[0] = 0
  starts[1:] = break_idx
  ends[:-1] = break_idx
  ends[-1] = M
  lengths = ends - starts
  qual = _flatnonzero(lengths >= min_len)
  if qual.size > 0:
   ticks_in = dt_in // grid
   run_sums = np.add.reduceat(ticks_in, starts)
   for idx_r in qual:
    s0 = int(starts[idx_r])
    e0 = int(ends[idx_r])
    L = e0 - s0
    tot_ticks = int(run_sums[idx_r])
    base_t = tot_ticks // L
    rem_t = tot_ticks - base_t * L
    base_us = base_t * grid
    if base_us < min_us or base_us + (grid if rem_t > 0 else 0) > max_us:
     continue
    dt_out[s0:e0] = base_us
    if rem_t > 0:
     dt_out[s0:s0 + rem_t] += grid
    stabilized_runs += 1
    stabilized_segs += L
 jitter_after = float(_mean(_abs(_diff(dt_out)))) if M > 1 else 0.0
 time_diff_us = int(_sum(dt_out) - _sum(dt_in))
 if out is not None:
  if out.shape != (M, 7) or out.dtype != _int32:
   raise ValueError(f'out phải có shape ({M}, 7) int32')
  res = out
 else:
  res = _empty((M, 7), dtype=_int32)
 res[:, 0] = dt_out.astype(_int32)
 res[:, 1:7] = raw[:, 1:7]
 drift = (_sum(res[:, 1:7], axis=0, dtype=_int64) - _sum(raw[:, 1:7], axis=0, dtype=_int64)).astype(_int32)
 return {'segments': res, 'stabilized_runs': stabilized_runs, 'stabilized_segments': stabilized_segs, 'jitter_before_us': jitter_before, 'jitter_after_us': jitter_after, 'total_time_diff_us': time_diff_us, 'pulse_drift': drift}
def verify_and_repair_step_schedule_invariants_batch(segments, max_rate_step_s=50000.0, tick_grid_us=10, min_interval_us=2000, max_interval_us=60000, out=None, _asarray=np.asarray, _int32=np.int32, _int64=np.int64, _f64=np.float64, _full=np.full, _any=np.any, _all=np.all, _abs=np.abs, _ceil=np.ceil, _max=np.max, _count_nonzero=np.count_nonzero, _maximum=np.maximum, _clip=np.clip, _empty=np.empty, _sum=np.sum):
 """Bộ kiểm toán & tự động sửa lỗi bất biến"""
 raw = segments if isinstance(segments, np.ndarray) and segments.dtype == _int32 else _asarray(segments, dtype=_int32)
 if raw.ndim != 2 or raw.shape[1] != 7 or len(raw) == 0:
  raise ValueError(f'segments phải có shape (M>=1, 7), nhận được {raw.shape}')
 M = raw.shape[0]
 grid = int(tick_grid_us)
 min_us = int(min_interval_us)
 max_us = int(max_interval_us)
 rate_lim = _asarray(max_rate_step_s, dtype=_f64)
 rate_arr = _full(6, float(rate_lim), dtype=_f64) if rate_lim.ndim == 0 else rate_lim.reshape(6)
 if _any(rate_arr <= 0.0):
  raise ValueError('max_rate_step_s phải > 0')
 us_in = raw[:, 0].astype(_int64)
 steps = raw[:, 1:7]
 abs_steps = _abs(steps).astype(_f64)
 req_us_rate = _ceil(_max(abs_steps / rate_arr[None, :], axis=1) * 1000000.0).astype(_int64)
 bad_before = (us_in < min_us) | (us_in > max_us) | (us_in % grid != 0) | (us_in < req_us_rate)
 violations_before = int(_count_nonzero(bad_before))
 us_rep = _maximum(us_in, req_us_rate)
 us_rep = (us_rep + grid - 1) // grid * grid
 _clip(us_rep, min_us, max_us, out=us_rep)
 bad_after = (us_rep < min_us) | (us_rep > max_us) | (us_rep % grid != 0)
 violations_after = int(_count_nonzero(bad_after))
 repaired_count = int(_count_nonzero(us_rep != us_in))
 if out is not None:
  if out.shape != (M, 7) or out.dtype != _int32:
   raise ValueError(f'out phải có shape ({M}, 7) int32')
  res = out
 else:
  res = _empty((M, 7), dtype=_int32)
 res[:, 0] = us_rep.astype(_int32)
 res[:, 1:7] = steps
 drift = (_sum(res[:, 1:7], axis=0, dtype=_int64) - _sum(steps, axis=0, dtype=_int64)).astype(_int32)
 return {'segments': res, 'violations_before': violations_before, 'violations_after': violations_after, 'repaired_count': repaired_count, 'all_valid': bool(violations_after == 0 and _all(drift == 0)), 'pulse_drift': drift, 'total_time_s': float(_sum(us_rep)) * 1e-06}
def analyze_and_cap_step_frequency_headroom_batch(segments, max_axis_hz=50000.0, max_aggregate_hz=180000.0, tick_grid_us=10, min_interval_us=2000, max_interval_us=60000, out=None, _asarray=np.asarray, _int32=np.int32, _int64=np.int64, _f64=np.float64, _full=np.full, _any=np.any, _abs=np.abs, _ceil=np.ceil, _max=np.max, _sum=np.sum, _maximum=np.maximum, _clip=np.clip, _count_nonzero=np.count_nonzero, _empty=np.empty):
 """Phân tích dự trữ tần số xung từng trục &"""
 raw = segments if isinstance(segments, np.ndarray) and segments.dtype == _int32 else _asarray(segments, dtype=_int32)
 if raw.ndim != 2 or raw.shape[1] != 7 or len(raw) == 0:
  raise ValueError(f'segments phải có shape (M>=1, 7), nhận được {raw.shape}')
 M = raw.shape[0]
 grid = int(tick_grid_us)
 min_us = int(min_interval_us)
 max_us = int(max_interval_us)
 agg_lim = float(max_aggregate_hz)
 if agg_lim <= 0.0:
  raise ValueError('max_aggregate_hz phải > 0')
 ax_lim_in = _asarray(max_axis_hz, dtype=_f64)
 ax_lim = _full(6, float(ax_lim_in), dtype=_f64) if ax_lim_in.ndim == 0 else ax_lim_in.reshape(6)
 if _any(ax_lim <= 0.0):
  raise ValueError('max_axis_hz phải > 0')
 us_in = raw[:, 0].astype(_int64)
 steps = raw[:, 1:7]
 abs_steps = _abs(steps).astype(_f64)
 req_axis_us = _ceil(_max(abs_steps / ax_lim[None, :], axis=1) * 1000000.0).astype(_int64)
 req_agg_us = _ceil(_sum(abs_steps, axis=1) / agg_lim * 1000000.0).astype(_int64)
 req_us = _maximum(us_in, _maximum(req_axis_us, req_agg_us))
 us_out = (req_us + grid - 1) // grid * grid
 _clip(us_out, min_us, max_us, out=us_out)
 capped_count = int(_count_nonzero(us_out != us_in))
 dt_s = us_out.astype(_f64) * 1e-06
 freq_axes = abs_steps / dt_s[:, None]
 peak_axis = _max(freq_axes, axis=0)
 peak_agg = float(_max(_sum(freq_axes, axis=1)))
 ax_headroom = _maximum(0.0, (1.0 - peak_axis / ax_lim) * 100.0)
 agg_headroom = max(0.0, (1.0 - peak_agg / agg_lim) * 100.0)
 if out is not None:
  if out.shape != (M, 7) or out.dtype != _int32:
   raise ValueError(f'out phải có shape ({M}, 7) int32')
  res = out
 else:
  res = _empty((M, 7), dtype=_int32)
 res[:, 0] = us_out.astype(_int32)
 res[:, 1:7] = steps
 drift = (_sum(res[:, 1:7], axis=0, dtype=_int64) - _sum(steps, axis=0, dtype=_int64)).astype(_int32)
 return {'segments': res, 'peak_axis_hz': peak_axis, 'peak_aggregate_hz': peak_agg, 'axis_headroom_pct': ax_headroom, 'aggregate_headroom_pct': agg_headroom, 'capped_segments': capped_count, 'pulse_drift': drift, 'total_time_s': float(_sum(us_out)) * 1e-06}
def detect_and_smooth_direction_reversals_batch(segments, min_reversal_interval_us=12000, tick_grid_us=10, min_interval_us=2000, max_interval_us=60000, out=None, _asarray=np.asarray, _int32=np.int32, _int64=np.int64, _int8=np.int8, _intp=np.intp, _clip=np.clip, _sign=np.sign, _arange=np.arange, _where=np.where, _sum=np.sum, _any=np.any, _zeros=np.zeros, _maximum=np.maximum, _count_nonzero=np.count_nonzero, _empty=np.empty):
 """Phát hiện đảo chiều DIR đa trục & làm đệ"""
 raw = segments if isinstance(segments, np.ndarray) and segments.dtype == _int32 else _asarray(segments, dtype=_int32)
 if raw.ndim != 2 or raw.shape[1] != 7 or len(raw) == 0:
  raise ValueError(f'segments phải có shape (M>=1, 7), nhận được {raw.shape}')
 M = raw.shape[0]
 grid = int(tick_grid_us)
 min_us = int(min_interval_us)
 max_us = int(max_interval_us)
 rev_floor = max(min_us, min(max_us, (int(min_reversal_interval_us) + grid - 1) // grid * grid))
 us_in = raw[:, 0].astype(_int64)
 us_out = (us_in + grid - 1) // grid * grid
 _clip(us_out, min_us, max_us, out=us_out)
 steps = raw[:, 1:7]
 if M >= 2:
  sgn = _sign(steps).astype(_int8)
  nz = sgn != 0
  row_idx = _arange(M, dtype=_intp)[:, None]
  last_nz_idx = _maximum.accumulate(_where(nz, row_idx, 0), axis=0)
  prev_sgn = sgn[last_nz_idx, _arange(6)[None, :]]
  flip_mat = (sgn[1:] != 0) & (prev_sgn[:-1] != 0) & (sgn[1:] != prev_sgn[:-1])
  rev_per_axis = _sum(flip_mat, axis=0, dtype=_int32)
  any_flip = _any(flip_mat, axis=1)
  cush_mask = _zeros(M, dtype=bool)
  cush_mask[:-1] |= any_flip
  cush_mask[1:] |= any_flip
  us_out = _where(cush_mask, _maximum(us_out, rev_floor), us_out)
  cushioned = int(_count_nonzero(us_out != us_in))
 else:
  rev_per_axis = _zeros(6, dtype=_int32)
  cushioned = 0
 if out is not None:
  if out.shape != (M, 7) or out.dtype != _int32:
   raise ValueError(f'out phải có shape ({M}, 7) int32')
  res = out
 else:
  res = _empty((M, 7), dtype=_int32)
 res[:, 0] = us_out.astype(_int32)
 res[:, 1:7] = steps
 drift = (_sum(res[:, 1:7], axis=0, dtype=_int64) - _sum(steps, axis=0, dtype=_int64)).astype(_int32)
 return {'segments': res, 'reversals_per_axis': rev_per_axis, 'total_reversals': int(_sum(rev_per_axis)), 'cushioned_segments': cushioned, 'pulse_drift': drift, 'total_time_s': float(_sum(us_out)) * 1e-06}
def coalesce_micro_step_jitter_bursts_batch(segments, tick_grid_us=10, min_interval_us=2000, max_interval_us=60000, balance_pulses=True, smooth_intervals=True, out=None):
 """Bộ gom xung vi bước & cân bằng dao động"""
 raw = np.asarray(segments, dtype=np.int32)
 if raw.ndim != 2 or raw.shape[1] != 7 or len(raw) == 0:
  raise ValueError(f'segments phải có shape (M>=1, 7), nhận được {raw.shape}')
 M = raw.shape[0]
 grid = int(tick_grid_us)
 min_us = int(min_interval_us)
 max_us = int(max_interval_us)
 us_in = raw[:, 0].astype(np.int64)
 us_out = (us_in + grid - 1) // grid * grid
 np.clip(us_out, min_us, max_us, out=us_out)
 steps_in = raw[:, 1:7]
 steps_out = steps_in.copy()
 if M >= 2:
  dt_before = np.maximum(us_in.astype(np.float64) * 1e-06, 1e-06)[:, None]
  rates_before = steps_in.astype(np.float64) / dt_before
  jitter_before = float(np.sqrt(np.mean(np.diff(rates_before, axis=0) ** 2)))
 else:
  jitter_before = 0.0
 balanced_per_axis = np.zeros(6, dtype=np.int32)
 total_bursts = 0
 if M >= 2:
  n_pairs = M // 2
  idx_a = np.arange(0, 2 * n_pairs, 2, dtype=np.intp)
  idx_b = idx_a + 1
  if smooth_intervals:
   ua = us_out[idx_a]
   ub = us_out[idx_b]
   diff_ticks = (ua - ub) // (2 * grid)
   delta_u = diff_ticks * grid
   ua_new = ua - delta_u
   ub_new = ub + delta_u
   valid_u = (ua_new >= min_us) & (ua_new <= max_us) & (ub_new >= min_us) & (ub_new <= max_us)
   us_out[idx_a] = np.where(valid_u, ua_new, ua)
   us_out[idx_b] = np.where(valid_u, ub_new, ub)
  if balance_pulses:
   sa = steps_out[idx_a]
   sb = steps_out[idx_b]
   same_dir = sa * sb >= 0
   diff_s = sa - sb
   burst_mask = same_dir & (np.abs(diff_s) >= 2)
   delta_s = np.where(burst_mask, np.trunc(diff_s / 2.0).astype(np.int32), 0)
   steps_out[idx_a] = sa - delta_s
   steps_out[idx_b] = sb + delta_s
   balanced_per_axis += np.sum(delta_s != 0, axis=0, dtype=np.int32)
   if M >= 3:
    n_pairs_odd = (M - 1) // 2
    idx_oa = np.arange(1, 1 + 2 * n_pairs_odd, 2, dtype=np.intp)
    idx_ob = idx_oa + 1
    soa = steps_out[idx_oa]
    sob = steps_out[idx_ob]
    same_dir_o = soa * sob >= 0
    diff_so = soa - sob
    burst_mask_o = same_dir_o & (np.abs(diff_so) >= 2)
    delta_so = np.where(burst_mask_o, np.trunc(diff_so / 2.0).astype(np.int32), 0)
    steps_out[idx_oa] = soa - delta_so
    steps_out[idx_ob] = sob + delta_so
    balanced_per_axis += np.sum(delta_so != 0, axis=0, dtype=np.int32)
   total_bursts = int(np.sum(balanced_per_axis))
 if M >= 2:
  dt_after = np.maximum(us_out.astype(np.float64) * 1e-06, 1e-06)[:, None]
  rates_after = steps_out.astype(np.float64) / dt_after
  jitter_after = float(np.sqrt(np.mean(np.diff(rates_after, axis=0) ** 2)))
 else:
  jitter_after = 0.0
 red_ratio = jitter_before / max(jitter_after, 1e-12) if jitter_before > 0.0 else 1.0
 if out is not None:
  if out.shape != (M, 7) or out.dtype != np.int32:
   raise ValueError(f'out phải có shape ({M}, 7) int32')
  res = out
 else:
  res = np.empty((M, 7), dtype=np.int32)
 res[:, 0] = us_out.astype(np.int32)
 res[:, 1:7] = steps_out
 drift = (np.sum(res[:, 1:7], axis=0, dtype=np.int64) - np.sum(steps_in, axis=0, dtype=np.int64)).astype(np.int32)
 return {'segments': res, 'coalesced_bursts': total_bursts, 'balanced_axes_count': balanced_per_axis, 'jitter_rms_before_hz': jitter_before, 'jitter_rms_after_hz': jitter_after, 'jitter_reduction_ratio': float(red_ratio), 'pulse_drift': drift, 'total_time_s': float(np.sum(us_out)) * 1e-06}
def avoid_stepper_resonance_frequency_band_batch(segments, f_min_hz=600.0, f_max_hz=900.0, tick_grid_us=10, min_interval_us=2000, max_interval_us=60000, out=None, _asarray=np.asarray, _i32=np.int32, _i64=np.int64, _f64=np.float64, _clip=np.clip, _abs=np.abs, _any=np.any, _count_nonzero=np.count_nonzero, _where=np.where, _min=np.min, _max=np.max, _floor=np.floor, _ceil=np.ceil, _empty=np.empty, _sum=np.sum):
 """Bộ né dải tần cộng hưởng cơ khí trung tầ"""
 raw = _asarray(segments, dtype=_i32)
 if raw.ndim != 2 or raw.shape[1] != 7 or len(raw) == 0:
  raise ValueError(f'segments phải có shape (M>=1, 7), nhận được {raw.shape}')
 f_lo = float(f_min_hz)
 f_hi = float(f_max_hz)
 if f_lo <= 0.0 or f_hi <= f_lo:
  raise ValueError(f'Yêu cầu 0 < f_min_hz < f_max_hz, nhận được [{f_lo}, {f_hi}]')
 M = raw.shape[0]
 grid = int(tick_grid_us)
 min_us = int(min_interval_us)
 max_us = int(max_interval_us)
 us_in = raw[:, 0].astype(_i64)
 us_out = (us_in + grid - 1) // grid * grid
 _clip(us_out, min_us, max_us, out=us_out)
 steps = raw[:, 1:7]
 abs_s = _abs(steps).astype(_f64)
 def _in_band_mask(u_vec):
  f_mat = abs_s * 1000000.0 / u_vec[:, None].astype(_f64)
  return (abs_s > 0.0) & (f_mat >= f_lo) & (f_mat <= f_hi)
 res_mat_before = _in_band_mask(us_out)
 any_res_before = _any(res_mat_before, axis=1)
 count_before = int(_count_nonzero(any_res_before))
 if count_before > 0:
  sentinel_hi = float(max_us * 4)
  u_low_mat = _where(res_mat_before, abs_s * 1000000.0 / f_hi, sentinel_hi)
  u_high_mat = _where(res_mat_before, abs_s * 1000000.0 / f_lo, 0.0)
  u_low = _min(u_low_mat, axis=1)
  u_high = _max(u_high_mat, axis=1)
  u_fast = _floor((u_low - 1e-06) / grid).astype(_i64) * grid
  u_slow = _ceil((u_high + 1e-06) / grid).astype(_i64) * grid
  fast_valid = (u_fast >= min_us) & (u_fast <= max_us)
  slow_valid = (u_slow >= min_us) & (u_slow <= max_us)
  u_fast_clipped = _clip(u_fast, min_us, max_us)
  u_slow_clipped = _clip(u_slow, min_us, max_us)
  fast_clean = fast_valid & ~_any(_in_band_mask(u_fast_clipped), axis=1)
  slow_clean = slow_valid & ~_any(_in_band_mask(u_slow_clipped), axis=1)
  dist_fast = _where(fast_clean, _abs(us_out - u_fast_clipped), np.iinfo(_i64).max)
  dist_slow = _where(slow_clean, _abs(u_slow_clipped - us_out), np.iinfo(_i64).max)
  choose_fast = fast_clean & (dist_fast < dist_slow)
  u_candidate = _where(choose_fast, u_fast_clipped, _where(slow_clean, u_slow_clipped, _where(slow_valid, u_slow_clipped, us_out)))
  us_out = _where(any_res_before, u_candidate, us_out)
 any_res_after = _any(_in_band_mask(us_out), axis=1)
 count_after = int(_count_nonzero(any_res_after))
 shifted = int(_count_nonzero(us_out != us_in))
 if out is not None:
  if out.shape != (M, 7) or out.dtype != _i32:
   raise ValueError(f'out phải có shape ({M}, 7) int32')
  res = out
 else:
  res = _empty((M, 7), dtype=_i32)
 res[:, 0] = us_out.astype(_i32)
 res[:, 1:7] = steps
 drift = (_sum(res[:, 1:7], axis=0, dtype=_i64) - _sum(steps, axis=0, dtype=_i64)).astype(_i32)
 return {'segments': res, 'resonant_segments_before': count_before, 'resonant_segments_after': count_after, 'shifted_segments': shifted, 'f_min_hz': f_lo, 'f_max_hz': f_hi, 'pulse_drift': drift, 'total_time_s': float(_sum(us_out)) * 1e-06}
def _boxcar_fir_edge_o_m(arr, window, _f64=np.float64, _pad=np.pad, _empty=np.empty, _cumsum=np.cumsum, _max=max, _int=int, _float=float):
 """Bộ lọc trung bình trượt hộp đối xứng O(M"""
 w = _max(1, _int(window))
 if w <= 1 or arr.shape[0] <= 1:
  return arr.astype(_f64, copy=True)
 if w & 1 == 0:
  w += 1
 half = w // 2
 pad_spec = ((half, half),) + ((0, 0),) * (arr.ndim - 1)
 padded = _pad(arr.astype(_f64), pad_spec, mode='edge')
 cs = _empty((padded.shape[0] + 1,) + arr.shape[1:], dtype=_f64)
 cs[0] = 0.0
 _cumsum(padded, axis=0, out=cs[1:])
 return (cs[w:] - cs[:arr.shape[0]]) / _float(w)
def apply_two_stage_fir_step_rate_smoother_batch(segments, stage1_window=5, stage2_window=5, tick_grid_us=10, min_interval_us=2000, max_interval_us=60000, preserve_total_time=True, out=None, _asarray=np.asarray, _i32=np.int32, _i64=np.int64, _f64=np.float64, _sum=np.sum, _maximum=np.maximum, _diff=np.diff, _max=np.max, _abs=np.abs, _rint=np.rint, _clip=np.clip, _flatnonzero=np.flatnonzero, _minimum=np.minimum, _where=np.where, _empty=np.empty, _cumsum=np.cumsum, _all=np.all):
 """Bộ làm mượt S-curve FIR trung bình trượt"""
 raw = _asarray(segments, dtype=_i32)
 if raw.ndim != 2 or raw.shape[1] != 7 or len(raw) == 0:
  raise ValueError(f'segments phải có shape (M>=1, 7), nhận được {raw.shape}')
 M = raw.shape[0]
 w1 = int(stage1_window)
 w2 = int(stage2_window)
 if w1 < 1 or w2 < 1:
  raise ValueError('stage1_window và stage2_window phải >= 1')
 grid = int(tick_grid_us)
 min_us = int(min_interval_us)
 max_us = int(max_interval_us)
 if grid <= 0 or min_us > max_us:
  raise ValueError('Tham số lưới thời gian phần cứng không hợp lệ')
 us_in = raw[:, 0].astype(_i64)
 steps_in = raw[:, 1:7].astype(_i64)
 sum_in = _sum(steps_in, axis=0, dtype=_i64)
 dt_before = _maximum(us_in.astype(_f64) * 1e-06, 1e-06)
 rates_before = steps_in.astype(_f64) / dt_before[:, None]
 if M >= 2:
  dt_mid_b = 0.5 * (dt_before[:-1] + dt_before[1:])[:, None]
  acc_b = _diff(rates_before, axis=0) / dt_mid_b
  peak_acc_before = float(_max(_abs(acc_b)))
  if M >= 3:
   dt_j_b = 0.5 * (dt_mid_b[:-1] + dt_mid_b[1:])
   peak_jerk_before = float(_max(_abs(_diff(acc_b, axis=0) / dt_j_b)))
  else:
   peak_jerk_before = 0.0
 else:
  peak_acc_before = 0.0
  peak_jerk_before = 0.0
 us_s1 = _boxcar_fir_edge_o_m(us_in, w1)
 us_s2 = _boxcar_fir_edge_o_m(us_s1, w2)
 us_out = _rint(us_s2 / grid).astype(_i64) * grid
 _clip(us_out, min_us, max_us, out=us_out)
 if preserve_total_time and M >= 2:
  target_sum_us = (int(_sum(us_in)) + grid // 2) // grid * grid
  diff_ticks = int((target_sum_us - int(_sum(us_out))) // grid)
  if diff_ticks != 0:
   if diff_ticks > 0:
    slack = (max_us - us_out) // grid
   else:
    slack = (us_out - min_us) // grid
   sign_t = 1 if diff_ticks > 0 else -1
   need = abs(diff_ticks)
   avail = int(_sum(slack))
   if avail > 0:
    give = min(need, avail)
    elig = _flatnonzero(slack > 0)
    if len(elig) > 0:
     base_add = _minimum(slack[elig], give // len(elig))
     us_out[elig] += sign_t * base_add * grid
     rem = give - int(_sum(base_add))
     if rem > 0:
      slack_rem = slack[elig] - base_add
      elig2 = elig[slack_rem > 0][:rem]
      us_out[elig2] += sign_t * grid
 st_s1 = _boxcar_fir_edge_o_m(steps_in, w1)
 st_s2 = _boxcar_fir_edge_o_m(st_s1, w2)
 sum_s2 = _sum(st_s2, axis=0)
 res_s = sum_in.astype(_f64) - sum_s2
 abs_w = _abs(st_s2)
 tot_w = _sum(abs_w, axis=0)
 safe_tot = _where(tot_w > 1e-12, tot_w, 1.0)
 st_bal = st_s2 + abs_w / safe_tot[None, :] * res_s[None, :]
 cs = _empty((M + 1, 6), dtype=_i64)
 cs[0] = 0
 _rint(_cumsum(st_bal, axis=0), out=st_s1)
 cs[1:] = st_s1.astype(_i64)
 cs[M] = sum_in
 steps_out = _diff(cs, axis=0).astype(_i32)
 dt_after = _maximum(us_out.astype(_f64) * 1e-06, 1e-06)
 rates_after = steps_out.astype(_f64) / dt_after[:, None]
 if M >= 2:
  dt_mid_a = 0.5 * (dt_after[:-1] + dt_after[1:])[:, None]
  acc_a = _diff(rates_after, axis=0) / dt_mid_a
  peak_acc_after = float(_max(_abs(acc_a)))
  if M >= 3:
   dt_j_a = 0.5 * (dt_mid_a[:-1] + dt_mid_a[1:])
   peak_jerk_after = float(_max(_abs(_diff(acc_a, axis=0) / dt_j_a)))
  else:
   peak_jerk_after = 0.0
 else:
  peak_acc_after = 0.0
  peak_jerk_after = 0.0
 if out is not None:
  if out.shape != (M, 7) or out.dtype != _i32:
   raise ValueError(f'out phải có shape ({M}, 7) int32')
  res = out
 else:
  res = _empty((M, 7), dtype=_i32)
 res[:, 0] = us_out.astype(_i32)
 res[:, 1:7] = steps_out
 drift = (_sum(res[:, 1:7], axis=0, dtype=_i64) - sum_in).astype(_i32)
 t_before_s = float(_sum(us_in)) * 1e-06
 t_after_s = float(_sum(us_out)) * 1e-06
 return {'segments': res, 'pulse_drift': drift, 'peak_accel_before_hz_s': peak_acc_before, 'peak_accel_after_hz_s': peak_acc_after, 'accel_reduction_ratio': peak_acc_before / max(peak_acc_after, 1e-12) if peak_acc_before > 0.0 else 1.0, 'peak_jerk_before': peak_jerk_before, 'peak_jerk_after': peak_jerk_after, 'jerk_reduction_ratio': peak_jerk_before / max(peak_jerk_after, 1e-12) if peak_jerk_before > 0.0 else 1.0, 'total_time_before_s': t_before_s, 'total_time_s': t_after_s, 'time_diff_s': abs(t_after_s - t_before_s), 'all_grid_aligned': bool(_all(res[:, 0] % grid == 0)), 'all_bounds_valid': bool(_all((res[:, 0] >= min_us) & (res[:, 0] <= max_us)))}
def coalesce_collinear_constant_rate_segments_batch(segments, tick_grid_us=10, min_interval_us=2000, max_interval_us=60000, _asarray=np.asarray, _i32=np.int32, _i64=np.int64, _f64=np.float64, _intp=np.intp, _any=np.any, _rint=np.rint, _clip=np.clip, _sum=np.sum, _empty=np.empty, _zeros=np.zeros, _all=np.all, _flatnonzero=np.flatnonzero, _where=np.where, _cumsum=np.cumsum, _full=np.full):
 """Bộ gộp hàng đợi DMA các phân đoạn thẳng"""
 raw = _asarray(segments, dtype=_i32)
 if raw.ndim != 2 or raw.shape[1] != 7 or len(raw) == 0:
  raise ValueError(f'segments phải có shape (M>=1, 7), nhận được {raw.shape}')
 M = raw.shape[0]
 grid = int(tick_grid_us)
 min_us = int(min_interval_us)
 max_us = int(max_interval_us)
 if grid <= 0 or min_us <= 0 or max_us < 2 * min_us:
  raise ValueError('Tham số lưới/biên thời gian không hợp lệ')
 u_in = raw[:, 0].astype(_i64)
 if _any(u_in % grid != 0) or _any(u_in < min_us) or _any(u_in > max_us):
  u_in = _rint(u_in.astype(_f64) / grid).astype(_i64) * grid
  _clip(u_in, min_us, max_us, out=u_in)
 steps_in = raw[:, 1:7].astype(_i64)
 sum_steps_in = _sum(steps_in, axis=0, dtype=_i64)
 sum_u_in = int(_sum(u_in))
 if M == 1:
  res = _empty((1, 7), dtype=_i32)
  res[0, 0] = int(u_in[0])
  res[0, 1:7] = steps_in[0].astype(_i32)
  return {'segments': res, 'segments_before': 1, 'segments_after': 1, 'coalesced_runs': 1, 'compression_ratio': 1.0, 'pulse_drift': _zeros(6, dtype=_i32), 'duration_diff_us': 0, 'total_time_s': float(sum_u_in) * 1e-06, 'all_grid_aligned': True, 'all_bounds_valid': True}
 same_rate = _all(steps_in[:-1] * u_in[1:, None] == steps_in[1:] * u_in[:-1, None], axis=1)
 breaks = _flatnonzero(~same_rate) + 1
 starts = _empty(len(breaks) + 1, dtype=_intp)
 starts[0] = 0
 starts[1:] = breaks
 u_runs = np.add.reduceat(u_in, starts)
 s_runs = np.add.reduceat(steps_in, starts, axis=0)
 R = len(starts)
 if _all(u_runs <= max_us):
  res = _empty((R, 7), dtype=_i32)
  res[:, 0] = u_runs.astype(_i32)
  res[:, 1:7] = s_runs.astype(_i32)
 else:
  counts = _where(u_runs <= max_us, 1, (u_runs + max_us - 1) // max_us)
  M_out = int(_sum(counts))
  res = _empty((M_out, 7), dtype=_i32)
  out_offsets = _empty(R, dtype=_intp)
  out_offsets[0] = 0
  if R > 1:
   _cumsum(counts[:-1], out=out_offsets[1:])
  single_mask = counts == 1
  if _any(single_mask):
   idx_single = out_offsets[single_mask]
   res[idx_single, 0] = u_runs[single_mask].astype(_i32)
   res[idx_single, 1:7] = s_runs[single_mask].astype(_i32)
  multi_indices = _flatnonzero(~single_mask)
  for r in multi_indices:
   K = int(counts[r])
   U_r = int(u_runs[r])
   S_r = s_runs[r]
   pos = int(out_offsets[r])
   ticks_tot = U_r // grid
   base_t = ticks_tot // K
   rem_t = ticks_tot % K
   u_chunks = _full(K, base_t * grid, dtype=_i64)
   if rem_t > 0:
    u_chunks[:rem_t] += grid
   cum_frac = _cumsum(u_chunks).astype(_f64) / float(U_r)
   cum_s = _rint(cum_frac[:, None] * S_r[None, :].astype(_f64)).astype(_i64)
   cum_s[-1] = S_r
   res[pos:pos + K, 0] = u_chunks.astype(_i32)
   res[pos, 1:7] = cum_s[0].astype(_i32)
   if K > 1:
    res[pos + 1:pos + K, 1:7] = (cum_s[1:] - cum_s[:-1]).astype(_i32)
 drift = (_sum(res[:, 1:7], axis=0, dtype=_i64) - sum_steps_in).astype(_i32)
 sum_u_out = int(_sum(res[:, 0], dtype=_i64))
 M_out_final = len(res)
 return {'segments': res, 'segments_before': int(M), 'segments_after': int(M_out_final), 'coalesced_runs': int(R), 'compression_ratio': float(M) / float(max(M_out_final, 1)), 'pulse_drift': drift, 'duration_diff_us': abs(sum_u_out - sum_u_in), 'total_time_s': float(sum_u_out) * 1e-06, 'all_grid_aligned': bool(_all(res[:, 0] % grid == 0)), 'all_bounds_valid': bool(_all((res[:, 0] >= min_us) & (res[:, 0] <= max_us)))}
def balance_multi_axis_simultaneous_step_edges_batch(segments, min_simultaneous_axes=5, max_step_transfer=4, tick_grid_us=10, min_interval_us=2000, max_interval_us=60000, out=None):
 """Bộ phân tán & cân bằng xung đồng thời 6"""
 raw = np.asarray(segments, dtype=np.int32)
 if raw.ndim != 2 or raw.shape[1] != 7 or len(raw) == 0:
  raise ValueError(f'segments phải có shape (M>=1, 7), nhận được {raw.shape}')
 M = raw.shape[0]
 grid = int(tick_grid_us)
 min_us = int(min_interval_us)
 max_us = int(max_interval_us)
 min_ax = int(min_simultaneous_axes)
 cap_xfer = max(1, int(max_step_transfer))
 us_out = raw[:, 0].astype(np.int64)
 if np.any(us_out % grid != 0) or np.any(us_out < min_us) or np.any(us_out > max_us):
  us_out = np.rint(us_out.astype(np.float64) / grid).astype(np.int64) * grid
  np.clip(us_out, min_us, max_us, out=us_out)
 steps_in = raw[:, 1:7].astype(np.int32)
 steps_out = steps_in.copy()
 abs_before = np.abs(steps_in)
 load_before = np.sum(abs_before, axis=1, dtype=np.int64)
 act_before = np.count_nonzero(steps_in != 0, axis=1)
 peak_load_before = int(np.max(load_before))
 hi_thresh = max(min_ax, int(0.75 * peak_load_before))
 all6_before = int(np.count_nonzero((act_before >= min_ax) & (load_before >= hi_thresh)))
 balanced_pairs = 0
 if M >= 2:
  even_cols = np.array([0, 2, 4], dtype=np.intp)
  odd_cols = np.array([1, 3, 5], dtype=np.intp)
  for start_idx in (0, 1):
   n_pairs = (M - start_idx) // 2
   if n_pairs <= 0:
    continue
   ia = np.arange(start_idx, start_idx + 2 * n_pairs, 2, dtype=np.intp)
   ib = ia + 1
   sa = steps_out[ia]
   sb = steps_out[ib]
   la = np.sum(np.abs(sa), axis=1, dtype=np.int64)
   lb = np.sum(np.abs(sb), axis=1, dtype=np.int64)
   aa = np.count_nonzero(sa != 0, axis=1)
   ab = np.count_nonzero(sb != 0, axis=1)
   same_sign = sa * sb >= 0
   a_gt_b = ((aa >= min_ax) & (la > lb + 4))[:, None] & same_sign & (np.abs(sa) > np.abs(sb) + 1)
   b_gt_a = ((ab >= min_ax) & (lb > la + 4))[:, None] & same_sign & (np.abs(sb) > np.abs(sa) + 1)
   delta_ab = np.minimum(cap_xfer, np.abs(sa - sb) // 2)
   sgn_a = np.sign(sa).astype(np.int32)
   sgn_b = np.sign(sb).astype(np.int32)
   shift_a2b = np.where(a_gt_b, sgn_a * delta_ab, 0)
   shift_b2a = np.where(b_gt_a, sgn_b * delta_ab, 0)
   net_shift = shift_a2b - shift_b2a
   steps_out[ia] = sa - net_shift
   steps_out[ib] = sb + net_shift
   sa2 = steps_out[ia]
   sb2 = steps_out[ib]
   la2 = np.sum(np.abs(sa2), axis=1, dtype=np.int64)
   lb2 = np.sum(np.abs(sb2), axis=1, dtype=np.int64)
   both_peak = (np.count_nonzero(sa2 != 0, axis=1) >= min_ax) & (np.count_nonzero(sb2 != 0, axis=1) >= min_ax) & (la2 >= hi_thresh) & (lb2 >= hi_thresh)
   if np.any(both_peak):
    idx_p = np.flatnonzero(both_peak)
    sap = sa2[idx_p]
    sbp = sb2[idx_p]
    same_p = sap * sbp > 0
    d_even = np.where(same_p[:, even_cols] & (np.abs(sap[:, even_cols]) >= 2), np.sign(sap[:, even_cols]).astype(np.int32) * np.minimum(cap_xfer, np.abs(sap[:, even_cols]) // 2), 0)
    d_odd = np.where(same_p[:, odd_cols] & (np.abs(sbp[:, odd_cols]) >= 2), np.sign(sbp[:, odd_cols]).astype(np.int32) * np.minimum(cap_xfer, np.abs(sbp[:, odd_cols]) // 2), 0)
    sap[:, even_cols] -= d_even
    sbp[:, even_cols] += d_even
    sbp[:, odd_cols] -= d_odd
    sap[:, odd_cols] += d_odd
    steps_out[ia[idx_p]] = sap
    steps_out[ib[idx_p]] = sbp
   balanced_pairs += int(np.count_nonzero(np.any(net_shift != 0, axis=1)) + np.count_nonzero(both_peak))
 abs_after = np.abs(steps_out)
 load_after = np.sum(abs_after, axis=1, dtype=np.int64)
 act_after = np.count_nonzero(steps_out != 0, axis=1)
 peak_load_after = int(np.max(load_after))
 all6_after = int(np.count_nonzero((act_after >= min_ax) & (load_after >= hi_thresh)))
 if out is not None:
  if out.shape != (M, 7) or out.dtype != np.int32:
   raise ValueError(f'out phải có shape ({M}, 7) int32')
  res = out
 else:
  res = np.empty((M, 7), dtype=np.int32)
 res[:, 0] = us_out.astype(np.int32)
 res[:, 1:7] = steps_out
 drift = (np.sum(res[:, 1:7], axis=0, dtype=np.int64) - np.sum(steps_in, axis=0, dtype=np.int64)).astype(np.int32)
 t_before = float(np.sum(raw[:, 0], dtype=np.int64)) * 1e-06
 t_after = float(np.sum(res[:, 0], dtype=np.int64)) * 1e-06
 return {'segments': res, 'peak_step_load_before': peak_load_before, 'peak_step_load_after': peak_load_after, 'load_reduction_ratio': float(peak_load_before) / float(max(peak_load_after, 1)), 'all_6_peak_segments_before': all6_before, 'all_6_peak_segments_after': all6_after, 'balanced_pairs': balanced_pairs, 'pulse_drift': drift, 'time_diff_s': abs(t_after - t_before), 'all_grid_aligned': bool(np.all(res[:, 0] % grid == 0)), 'all_bounds_valid': bool(np.all((res[:, 0] >= min_us) & (res[:, 0] <= max_us)))}
def enforce_dir_setup_hold_reversal_guard_batch(points_or_segments, min_dir_setup_hold_us=20, tick_grid_us=10, min_interval_us=2000, max_interval_us=60000, steps_per_degree=None, initial_steps=None, compensate_time_drift=True, out=None):
 """Bộ Bảo Vệ Thời Gian Thiết Lập Chân Hướng"""
 raw = np.asarray(points_or_segments)
 if raw.ndim != 2 or raw.shape[1] != 7 or len(raw) == 0:
  raise ValueError(f'points_or_segments phải có shape (M>=1, 7), nhận được {raw.shape}')
 grid = int(tick_grid_us)
 min_us = int(min_interval_us)
 max_us = int(max_interval_us)
 hold_add = int(min_dir_setup_hold_us)
 if raw.dtype != np.int32:
  seg_base = synchronize_6axis_step_intervals_batch(raw, steps_per_degree=steps_per_degree, initial_steps=initial_steps, tick_grid_us=grid, min_interval_us=min_us, max_interval_us=max_us)
 else:
  seg_base = raw.copy()
 M = seg_base.shape[0]
 if out is not None:
  if out.shape != (M, 7) or out.dtype != np.int32:
   raise ValueError(f'out phải có shape ({M}, 7) int32')
  res = out
  res[:] = seg_base
 else:
  res = seg_base.copy()
 us_arr = res[:, 0].astype(np.int64)
 steps = res[:, 1:7]
 reversals_per_axis = np.zeros(6, dtype=np.int32)
 is_reversal = np.zeros(M, dtype=bool)
 if M >= 2:
  for j in range(6):
   sj = steps[:, j]
   sgn = np.sign(sj)
   nz = np.where(sgn != 0)[0]
   if len(nz) >= 2:
    rev_mask = sgn[nz[1:]] != sgn[nz[:-1]]
    rev_idx = nz[1:][rev_mask]
    reversals_per_axis[j] = len(rev_idx)
    is_reversal[rev_idx] = True
 total_reversals = int(np.sum(reversals_per_axis))
 guarded_idx = np.where(is_reversal)[0]
 guarded_count = len(guarded_idx)
 t_initial_us = int(np.sum(us_arr))
 accum_added_us = 0
 if guarded_count > 0:
  for k in guarded_idx:
   cur_us = us_arr[k]
   needed = cur_us + hold_add
   aligned = (needed + grid - 1) // grid * grid
   clipped = min(max_us, max(min_us, aligned))
   diff = clipped - cur_us
   if diff > 0:
    us_arr[k] = clipped
    accum_added_us += diff
  if compensate_time_drift and accum_added_us > 0:
   safe_to_reduce = np.where(~is_reversal & (us_arr > min_us + grid))[0]
   if len(safe_to_reduce) > 0:
    n_safe = len(safe_to_reduce)
    reduce_per_step = accum_added_us // (n_safe * grid) * grid
    remainder = accum_added_us - reduce_per_step * n_safe
    if reduce_per_step > 0:
     reducible = us_arr[safe_to_reduce] - min_us
     act_red = np.minimum(reduce_per_step, reducible // grid * grid)
     us_arr[safe_to_reduce] -= act_red
     accum_added_us -= int(np.sum(act_red))
    for idx_s in safe_to_reduce:
     if accum_added_us <= 0:
      break
     can_reduce = int(us_arr[idx_s] - min_us)
     if can_reduce >= grid:
      sub = min(can_reduce, (accum_added_us + grid - 1) // grid * grid)
      sub = min(sub, grid)
      us_arr[idx_s] -= sub
      accum_added_us -= sub
 us_arr = (us_arr + grid - 1) // grid * grid
 np.clip(us_arr, min_us, max_us, out=us_arr)
 res[:, 0] = us_arr.astype(np.int32)
 t_final_us = int(np.sum(res[:, 0], dtype=np.int64))
 drift = np.sum(res[:, 1:7], axis=0) - np.sum(seg_base[:, 1:7], axis=0)
 return {'segments': res, 'reversals_detected': total_reversals, 'reversals_per_axis': reversals_per_axis, 'guarded_steps_count': guarded_count, 'pulse_drift': drift, 'time_diff_us': abs(t_final_us - t_initial_us), 'all_grid_aligned': bool(np.all(res[:, 0] % grid == 0)), 'all_bounds_valid': bool(np.all((res[:, 0] >= min_us) & (res[:, 0] <= max_us)))}
def optimize_step_train_harmonic_dither_spread_batch(points_or_segments, dither_strength=0.06, dither_period=64, min_run_length=16, tick_grid_us=10, min_interval_us=2000, max_interval_us=60000, steps_per_degree=None, initial_steps=None, out=None):
 """Bộ trải phổ dither điều hòa chu kỳ xung"""
 raw = np.asarray(points_or_segments)
 if raw.ndim != 2:
  raise ValueError(f'points_or_segments phải có 2 chiều, nhận được {raw.shape}')
 grid = max(1, int(tick_grid_us))
 min_us = (int(min_interval_us) + grid - 1) // grid * grid
 max_us = int(max_interval_us) // grid * grid
 strength = max(0.0, min(0.25, float(dither_strength)))
 period = max(4, int(dither_period))
 min_len = max(4, int(min_run_length))
 if raw.shape[1] == 6:
  if len(raw) < 2:
   raise ValueError('points_or_segments (N, 6) cần ít nhất 2 điểm')
  dt_nom = max(min_us, min(20000, max_us))
  pts7 = np.column_stack((np.arange(len(raw), dtype=np.float64) * (dt_nom * 1e-06), raw.astype(np.float64)))
  spd = steps_per_degree if steps_per_degree is not None else np.ones(6, dtype=np.float64)
  seg_tmp = np.empty((len(raw) - 1, 7), dtype=np.int32)
  quantize_steps_packed_into(pts7, seg_tmp, steps_per_degree=spd, initial_steps=initial_steps)
  seg_base = verify_and_repair_step_schedule_invariants_batch(seg_tmp, tick_grid_us=grid, min_interval_us=min_us, max_interval_us=max_us)['segments']
 elif raw.shape[1] == 7 and raw.dtype != np.int32:
  seg_base = verify_and_repair_step_schedule_invariants_batch(raw, tick_grid_us=grid, min_interval_us=min_us, max_interval_us=max_us)['segments']
 else:
  seg_base = raw.copy()
 M = seg_base.shape[0]
 if out is not None:
  if out.shape != (M, 7) or out.dtype != np.int32:
   raise ValueError(f'out phải có shape ({M}, 7) int32')
  res = out
  res[:] = seg_base
 else:
  res = seg_base.copy()
 res[:, 1:7] = seg_base[:, 1:7]
 us_arr = res[:, 0].astype(np.int64)
 t_initial_us = int(np.sum(us_arr))
 dither_steps_count = 0
 if M >= min_len and strength > 0.0001:
  rel_diff = np.abs(np.diff(us_arr)) / np.maximum(us_arr[:-1], 1)
  is_steady = np.concatenate(([True], rel_diff < 0.08))
  run_starts = []
  run_ends = []
  in_run = False
  start_idx = 0
  for i in range(M):
   if is_steady[i]:
    if not in_run:
     in_run = True
     start_idx = i
   elif in_run:
    in_run = False
    if i - start_idx >= min_len:
     run_starts.append(start_idx)
     run_ends.append(i)
  if in_run and M - start_idx >= min_len:
   run_starts.append(start_idx)
   run_ends.append(M)
  for s_idx, e_idx in zip(run_starts, run_ends):
   block_len = e_idx - s_idx
   k_indices = np.arange(block_len, dtype=np.float64)
   sin_wave = np.sin(2.0 * math.pi * k_indices / float(period))
   sub_us = us_arr[s_idx:e_idx].copy()
   t_block_orig = int(np.sum(sub_us))
   dither_raw = strength * sub_us.astype(np.float64) * sin_wave
   dither_grid = (np.round(dither_raw / float(grid)) * grid).astype(np.int64)
   sub_new = sub_us + dither_grid
   np.clip(sub_new, min_us, max_us, out=sub_new)
   sub_new = (sub_new + grid - 1) // grid * grid
   diff_sum = int(np.sum(sub_new) - t_block_orig)
   if diff_sum != 0:
    if diff_sum > 0:
     can_reduce = np.where(sub_new > min_us)[0]
     if len(can_reduce) > 0:
      per_step = diff_sum // (len(can_reduce) * grid) * grid
      if per_step > 0:
       red = np.minimum(per_step, sub_new[can_reduce] - min_us)
       sub_new[can_reduce] -= red
       diff_sum -= int(np.sum(red))
      for idx_c in can_reduce:
       if diff_sum <= 0:
        break
       if sub_new[idx_c] - grid >= min_us:
        sub_new[idx_c] -= grid
        diff_sum -= grid
    else:
     needed_add = -diff_sum
     can_increase = np.where(sub_new < max_us)[0]
     if len(can_increase) > 0:
      per_step = needed_add // (len(can_increase) * grid) * grid
      if per_step > 0:
       inc = np.minimum(per_step, max_us - sub_new[can_increase])
       sub_new[can_increase] += inc
       needed_add -= int(np.sum(inc))
      for idx_c in can_increase:
       if needed_add <= 0:
        break
       if sub_new[idx_c] + grid <= max_us:
        sub_new[idx_c] += grid
        needed_add -= grid
   us_arr[s_idx:e_idx] = sub_new
   dither_steps_count += block_len
 us_arr = (us_arr + grid - 1) // grid * grid
 np.clip(us_arr, min_us, max_us, out=us_arr)
 res[:, 0] = us_arr.astype(np.int32)
 t_final_us = int(np.sum(res[:, 0], dtype=np.int64))
 drift = np.sum(res[:, 1:7], axis=0) - np.sum(seg_base[:, 1:7], axis=0)
 var_orig = float(np.var(seg_base[:, 0])) if M > 1 else 0.0
 var_dither = float(np.var(res[:, 0])) if M > 1 else 0.0
 spread_ratio = float((var_dither + 1.0) / (var_orig + 1.0))
 return {'segments': res, 'pulse_drift': drift, 'time_diff_us': abs(t_final_us - t_initial_us), 'dither_applied_steps': int(dither_steps_count), 'harmonic_spread_ratio': spread_ratio, 'all_grid_aligned': bool(np.all(res[:, 0] % grid == 0)), 'all_bounds_valid': bool(np.all((res[:, 0] >= min_us) & (res[:, 0] <= max_us)))}
def smooth_multi_axis_phase_lead_lag_alignment_batch(points_or_segments, lookahead_window=5, phase_damping=0.5, tick_grid_us=10, min_interval_us=2000, max_interval_us=60000, steps_per_degree=None, initial_steps=None, out=None):
 """Bộ đồng bộ pha đa trục triệt tiêu sai lệ"""
 raw = np.asarray(points_or_segments)
 if raw.ndim != 2:
  raise ValueError(f'points_or_segments phải có 2 chiều, nhận được {raw.shape}')
 grid = max(1, int(tick_grid_us))
 min_us = (int(min_interval_us) + grid - 1) // grid * grid
 max_us = int(max_interval_us) // grid * grid
 w_len = max(3, int(lookahead_window))
 damping = max(0.01, min(1.0, float(phase_damping)))
 if raw.shape[1] == 6:
  if len(raw) < 2:
   raise ValueError('points_or_segments (N, 6) cần ít nhất 2 điểm')
  dt_nom = max(min_us, min(20000, max_us))
  pts7 = np.column_stack((np.arange(len(raw), dtype=np.float64) * (dt_nom * 1e-06), raw.astype(np.float64)))
  spd = steps_per_degree if steps_per_degree is not None else np.ones(6, dtype=np.float64)
  seg_tmp = np.empty((len(raw) - 1, 7), dtype=np.int32)
  quantize_steps_packed_into(pts7, seg_tmp, steps_per_degree=spd, initial_steps=initial_steps)
  seg_base = verify_and_repair_step_schedule_invariants_batch(seg_tmp, tick_grid_us=grid, min_interval_us=min_us, max_interval_us=max_us)['segments']
 elif raw.shape[1] == 7 and raw.dtype != np.int32:
  seg_base = verify_and_repair_step_schedule_invariants_batch(raw, tick_grid_us=grid, min_interval_us=min_us, max_interval_us=max_us)['segments']
 else:
  seg_base = raw.copy()
 M = seg_base.shape[0]
 if out is not None:
  if out.shape != (M, 7) or out.dtype != np.int32:
   raise ValueError(f'out phải có shape ({M}, 7) int32')
  res = out
  res[:] = seg_base
 else:
  res = seg_base.copy()
 res[:, 1:7] = seg_base[:, 1:7]
 us_arr = res[:, 0].astype(np.int64)
 steps = res[:, 1:7].astype(np.float64)
 t_initial_us = int(np.sum(us_arr))
 aligned_count = 0
 max_skew_deg = 0.0
 if M >= w_len * 2:
  abs_steps = np.abs(steps)
  tot_steps = np.sum(abs_steps, axis=0)
  dom_axis = int(np.argmax(tot_steps))
  if tot_steps[dom_axis] > 10:
   cum_steps = np.cumsum(abs_steps, axis=0)
   progress = cum_steps / np.maximum(tot_steps[None, :], 1.0)
   dom_prog = progress[:, dom_axis:dom_axis + 1]
   phase_skew = progress - dom_prog
   max_skew_deg = float(np.max(np.abs(phase_skew)))
   skew_norm = np.linalg.norm(phase_skew, axis=1)
   high_skew = np.where(skew_norm > 0.02)[0]
   if len(high_skew) > 0:
    kernel = np.ones(w_len, dtype=np.float64) / float(w_len)
    us_smooth = np.convolve(us_arr, kernel, mode='same')
    delta_us = damping * (us_smooth - us_arr)
    delta_grid = (np.round(delta_us / float(grid)) * grid).astype(np.int64)
    us_new = us_arr + delta_grid
    np.clip(us_new, min_us, max_us, out=us_new)
    us_new = (us_new + grid - 1) // grid * grid
    diff_sum = int(np.sum(us_new) - t_initial_us)
    if diff_sum != 0:
     if diff_sum > 0:
      can_red = np.where(us_new > min_us)[0]
      if len(can_red) > 0:
       p_step = diff_sum // (len(can_red) * grid) * grid
       if p_step > 0:
        r = np.minimum(p_step, us_new[can_red] - min_us)
        us_new[can_red] -= r
        diff_sum -= int(np.sum(r))
       for idx_c in can_red:
        if diff_sum <= 0:
         break
        if us_new[idx_c] - grid >= min_us:
         us_new[idx_c] -= grid
         diff_sum -= grid
     else:
      needed = -diff_sum
      can_inc = np.where(us_new < max_us)[0]
      if len(can_inc) > 0:
       p_step = needed // (len(can_inc) * grid) * grid
       if p_step > 0:
        inc = np.minimum(p_step, max_us - us_new[can_inc])
        us_new[can_inc] += inc
        needed -= int(np.sum(inc))
       for idx_c in can_inc:
        if needed <= 0:
         break
        if us_new[idx_c] + grid <= max_us:
         us_new[idx_c] += grid
         needed -= grid
    us_arr[:] = us_new
    aligned_count = len(high_skew)
 us_arr = (us_arr + grid - 1) // grid * grid
 np.clip(us_arr, min_us, max_us, out=us_arr)
 res[:, 0] = us_arr.astype(np.int32)
 t_final_us = int(np.sum(res[:, 0], dtype=np.int64))
 drift = np.sum(res[:, 1:7], axis=0) - np.sum(seg_base[:, 1:7], axis=0)
 return {'segments': res, 'pulse_drift': drift, 'time_diff_us': abs(t_final_us - t_initial_us), 'max_phase_skew_deg': max_skew_deg, 'aligned_steps_count': int(aligned_count), 'all_grid_aligned': bool(np.all(res[:, 0] % grid == 0)), 'all_bounds_valid': bool(np.all((res[:, 0] >= min_us) & (res[:, 0] <= max_us)))}
def slice_remaining_trajectory(points, stop_index, scales, max_rate=50000, max_accel=20000, interval_us=None, *, current_angles=None, allow_above_hardware=False):
 """Delegate remaining trajectory soft-start"""
 from .trajectory import slice_remaining_trajectory as _slice_rem
 return _slice_rem(points, stop_index, scales, max_rate=max_rate, max_accel=max_accel, interval_us=interval_us, current_angles=current_angles, allow_above_hardware=allow_above_hardware)
_LAZY_NAMES = frozenset(('_buoc_tiep', 'ik_batch_analytical', 'giai_ik_dls_quy_dao', 'doc_d2_excel', 'do_do_linh_hoat_manipulability', 'jacobian_batch_analytical', 'tinh_manipulability_batch', 'ik_viterbi_continuous_batch', 'lay_mau_d2', 'lay_mau_d2_sai_so_day_cung', '_quintic_joint_blend', 'tinh_d1_tiep_can', 'tinh_d3_ve_goc', 'kiem_tra_quy_dao', 'tinh_thoi_gian_quy_dao', 'chuyen_doi_xung_khong_tich_luy', 'kiem_tra_ky_di_khop', 'kiem_tra_ky_di_quy_dao', 'chon_nghiem_ik_vector', 'lay_mau_d2_thich_ung_do_cong', 'uoc_luong_mo_men_khop_tinh', 'tinh_jacobian_dls_pinv', 'blend_corners_vectorized', 'multi_waypoint_quintic_time_scaling', 'lookahead_corner_velocity_clamp', 'generate_scurve_lookahead_profile_batch', 'resample_segments_to_fixed_tick_grid_batch', 'smooth_step_intervals_lookahead_batch', 'quantize_step_intervals_error_diffusion_batch'))
_LAZY_EXT_SRC = 'def _buoc_tiep(Pd, cung, c0, p0, j, d):\n """Từ điểm p0 (vị trí c0, đỉnh kế tiếp j) đ"""\n N, a, ca = (len(Pd), p0, c0)\n d_sq = d * d\n p0x, p0y, p0z = (float(p0[0]), float(p0[1]), float(p0[2]))\n while j < N:\n  cua_so = Pd[j:j + 256]\n  dx = cua_so[:, 0] - p0x\n  dy = cua_so[:, 1] - p0y\n  dz = cua_so[:, 2] - p0z\n  vuot = dx * dx + dy * dy + dz * dz >= d_sq\n  if vuot.any():\n   j += int(np.argmax(vuot))\n   if j > 0 and cung[j - 1] > ca:\n    a, ca = (Pd[j - 1], cung[j - 1])\n   e, f = (Pd[j] - a, a - p0)\n   A, B, C = (float(e @ e), 2.0 * float(f @ e), float(f @ f) - d_sq)\n   if A <= 0.0:\n    j += 1\n    continue\n   disc = max(B * B - 4.0 * A * C, 0.0)\n   u = min(max((-B + math.sqrt(disc)) / (2.0 * A), 0.0), 1.0)\n   return (ca + u * (cung[j] - ca), a + u * e, j)\n  j += len(cua_so)\n return None\ndef ik_batch_analytical(Rs, Ps):\n """Giải bài toán động học nghịch IK 6-DOF g"""\n R_in = np.asarray(Rs, dtype=np.float64)\n P_in = np.asarray(Ps, dtype=np.float64)\n is_single = False\n if P_in.ndim == 1:\n  P_in = P_in[None, :]\n  is_single = True\n N = len(P_in)\n if R_in.ndim == 2:\n  r00, r01, r02 = (float(R_in[0, 0]), float(R_in[0, 1]), float(R_in[0, 2]))\n  r10, r11, r12 = (float(R_in[1, 0]), float(R_in[1, 1]), float(R_in[1, 2]))\n  r20, r21, r22 = (float(R_in[2, 0]), float(R_in[2, 1]), float(R_in[2, 2]))\n else:\n  r00, r01, r02 = (R_in[:, 0, 0], R_in[:, 0, 1], R_in[:, 0, 2])\n  r10, r11, r12 = (R_in[:, 1, 0], R_in[:, 1, 1], R_in[:, 1, 2])\n  r20, r21, r22 = (R_in[:, 2, 0], R_in[:, 2, 1], R_in[:, 2, 2])\n d6 = D_MM_CONST[5]\n a1, a2, d1 = (A_MM_CONST[0], A_MM_CONST[1], D_MM_CONST[0])\n e_vai = nghich.E_VAI\n l3 = nghich.L3\n phi = nghich.PHI\n two_pi = 2.0 * math.pi\n a2_l3_sum = a2 * a2 + l3 * l3\n inv_2a2l3 = 1.0 / (2.0 * a2 * l3)\n xc = P_in[:, 0] - d6 * r02\n yc = P_in[:, 1] - d6 * r12\n zc = P_in[:, 2] - d6 * r22\n rho2 = xc * xc + yc * yc\n sing_shoulder = rho2 < 1e-24\n inv_rho2 = 1.0 / np.where(sing_shoulder, 1.0, rho2)\n h2 = rho2 - e_vai * e_vai\n valid_h = h2 >= -1e-12\n h = np.sqrt(np.maximum(h2, 0.0))\n v = zc - d1\n sols = np.empty((N, 8, 6), dtype=np.float64)\n branch_idx = 0\n for sg in (1.0, -1.0):\n  sgh = sg * h\n  c1_reg = (xc * sgh - yc * e_vai) * inv_rho2\n  s1_reg = (yc * sgh + xc * e_vai) * inv_rho2\n  c1 = np.where(sing_shoulder, 1.0 if sg > 0.0 else -1.0, c1_reg)\n  s1 = np.where(sing_shoulder, 0.0, s1_reg)\n  th1 = np.where(sing_shoulder, 0.0 if sg > 0.0 else math.pi, np.arctan2(s1_reg, c1_reg))\n  u = xc * c1 + yc * s1 - a1\n  cb = (u * u + v * v - a2_l3_sum) * inv_2a2l3\n  valid_branch = valid_h & (np.abs(cb) <= 1.0 + 1e-12)\n  all_valid = bool(np.all(valid_branch))\n  cb_clamped = np.where(cb >= 1.0 - 3e-15, 1.0, np.where(cb <= -1.0 + 3e-15, -1.0, np.clip(cb, -1.0, 1.0)))\n  sb_abs = np.sqrt(np.maximum(1.0 - cb_clamped * cb_clamped, 0.0))\n  K = a2 + l3 * cb_clamped\n  uk_base = u * K\n  vk_base = v * K\n  w21 = s1 * r00 - c1 * r10\n  w22 = s1 * r01 - c1 * r11\n  w23 = s1 * r02 - c1 * r12\n  c1_r00_s1_r10 = c1 * r00 + s1 * r10\n  c1_r01_s1_r11 = c1 * r01 + s1 * r11\n  c1_r02_s1_r12 = c1 * r02 + s1 * r12\n  for sb in (sb_abs, -sb_abs):\n   th3_raw = np.arctan2(sb, cb_clamped) + phi\n   th3 = np.where(th3_raw > math.pi, th3_raw - two_pi, np.where(th3_raw <= -math.pi, th3_raw + two_pi, th3_raw))\n   Ls = l3 * sb\n   th2 = np.arctan2(vk_base - u * Ls, uk_base + v * Ls)\n   q23 = th3_raw + th2\n   c23 = np.cos(q23)\n   s23 = np.sin(q23)\n   w11 = c23 * c1_r00_s1_r10 + s23 * r20\n   w12 = c23 * c1_r01_s1_r11 + s23 * r21\n   w13 = c23 * c1_r02_s1_r12 + s23 * r22\n   w33 = s23 * c1_r02_s1_r12 - c23 * r22\n   s5 = np.hypot(w13, w23)\n   sing_mask = s5 < 1e-13\n   inv_s5 = 1.0 / np.where(sing_mask, 1.0, s5)\n   c4_pos = np.where(sing_mask, 1.0, w13 * inv_s5)\n   s4_pos = np.where(sing_mask, 0.0, w23 * inv_s5)\n   for sw in (1.0, -1.0):\n    if sw > 0.0:\n     c4, s4 = (c4_pos, s4_pos)\n     th4 = np.where(sing_mask, 0.0, np.arctan2(s4, c4))\n    else:\n     c4, s4 = (-c4_pos, -s4_pos)\n     th4 = np.where(sing_mask, math.pi, np.arctan2(s4, c4))\n    th5 = np.arctan2(c4 * w13 + s4 * w23, w33)\n    th6 = np.arctan2(-s4 * w11 + c4 * w21, -s4 * w12 + c4 * w22)\n    sols[:, branch_idx, 0] = th1\n    sols[:, branch_idx, 1] = th2\n    sols[:, branch_idx, 2] = th3\n    sols[:, branch_idx, 3] = th4\n    sols[:, branch_idx, 4] = th5\n    sols[:, branch_idx, 5] = th6\n    if not all_valid:\n     sols[~valid_branch, branch_idx, :] = np.nan\n    branch_idx += 1\n if is_single:\n  return sols[0]\n return sols\ndef giai_ik_dls_quy_dao(P, RPY, q0_do=None, lambda0=0.05, sigma_threshold=0.1):\n """Giải IK kết hợp kiểm soát suy biến bằng"""\n Q_rad, errors, jumps = giai_ik(P, RPY, q0_do)\n _bao_loi_ik(None, np.asarray(P), errors, jumps)\n canh_bao = []\n max_lam2 = 0.0\n for idx, q_pt in enumerate(Q_rad):\n  if abs(q_pt[4]) < 0.05:\n   dls = tinh_jacobian_dls_pinv(q_pt, lambda0=lambda0, sigma_threshold=sigma_threshold)\n   if dls[\'is_damped\']:\n    max_lam2 = max(max_lam2, dls[\'damping_lambda2\'])\n    canh_bao.append({\'idx\': idx, \'sigma_min\': dls[\'sigma_min\'], \'lambda2\': dls[\'damping_lambda2\']})\n return {\'Q_rad\': Q_rad, \'Q_deg\': np.degrees(Q_rad), \'canh_bao_ky_di\': canh_bao, \'max_damping_lambda2\': max_lam2, \'is_damped\': max_lam2 > 0.0}\ndef doc_d2_excel(duong_dan, use_cache=True):\n """Đọc dữ liệu quỹ đạo gốc D2 từ file Excel"""\n p_str = _resolve_excel_path(duong_dan)\n if use_cache:\n  cached_entry = _lru_get(_CACHE_D2_RAW, p_str)\n  if cached_entry is not None:\n   try:\n    mtime = os.path.getmtime(p_str)\n    cached_mtime, cached_res = cached_entry\n    if mtime == cached_mtime:\n     return _clone_cached_dict(cached_res)\n   except OSError:\n    pass\n raw = doc_d1_realtime_excel(p_str)\n points = np.asarray(raw[\'input_P\'], dtype=float)\n arc = float(np.sum(np.linalg.norm(np.diff(points, axis=0), axis=1))) if len(points) > 1 else 0.0\n raw[\'so_diem\'] = len(points)\n raw[\'chieu_dai_mm\'] = arc\n if use_cache:\n  try:\n   mtime = os.path.getmtime(p_str)\n   _lru_put(_CACHE_D2_RAW, p_str, (mtime, _clone_cached_dict(raw)))\n  except OSError:\n   pass\n return raw\ndef do_do_linh_hoat_manipulability(q_rad):\n """Tính chỉ số linh hoạt Yoshikawa Manipula"""\n J = tinh_jacobian(q_rad)\n Jv = J[:3, :]\n val = float(np.linalg.det(Jv @ Jv.T))\n return math.sqrt(max(0.0, val))\ndef jacobian_batch_analytical(Q_rad):\n """Tính toán ma trận Jacobian 6x6 giải tích"""\n Q = np.asarray(Q_rad, dtype=float)\n is_single = False\n if Q.ndim == 1:\n  Q = Q[None, :]\n  is_single = True\n N = len(Q)\n zs = np.empty((6, N, 3), dtype=np.float64)\n ps = np.empty((6, N, 3), dtype=np.float64)\n zs[0, :, 0] = 0.0\n zs[0, :, 1] = 0.0\n zs[0, :, 2] = 1.0\n ps[0, :, 0] = 0.0\n ps[0, :, 1] = 0.0\n ps[0, :, 2] = 0.0\n R = np.empty((N, 3, 3), dtype=np.float64)\n p = np.empty((N, 3), dtype=np.float64)\n c = np.cos(Q[:, 0])\n s = np.sin(Q[:, 0])\n R[:, 0, 0] = c\n R[:, 0, 1] = 0.0\n R[:, 0, 2] = s\n R[:, 1, 0] = s\n R[:, 1, 1] = 0.0\n R[:, 1, 2] = -c\n R[:, 2, 0] = 0.0\n R[:, 2, 1] = 1.0\n R[:, 2, 2] = 0.0\n p[:, 0] = A_MM_CONST[0] * c\n p[:, 1] = A_MM_CONST[0] * s\n p[:, 2] = D_MM_CONST[0]\n zs[1] = R[:, :, 2]\n ps[1] = p.copy()\n Ri = np.empty((N, 3, 3), dtype=np.float64)\n Ri[:, 2, 0] = 0.0\n pi = np.empty((N, 3), dtype=np.float64)\n for i in range(1, 6):\n  c = np.cos(Q[:, i])\n  s = np.sin(Q[:, i])\n  ca = COS_ALPHA[i]\n  sa = SIN_ALPHA[i]\n  a_val = A_MM_CONST[i]\n  d_val = D_MM_CONST[i]\n  Ri[:, 0, 0] = c\n  Ri[:, 0, 1] = -s * ca\n  Ri[:, 0, 2] = s * sa\n  Ri[:, 1, 0] = s\n  Ri[:, 1, 1] = c * ca\n  Ri[:, 1, 2] = -c * sa\n  Ri[:, 2, 1] = sa\n  Ri[:, 2, 2] = ca\n  pi[:, 0] = a_val * c\n  pi[:, 1] = a_val * s\n  pi[:, 2] = d_val\n  p += np.einsum(\'nij,nj->ni\', R, pi)\n  R = np.matmul(R, Ri)\n  if i < 5:\n   zs[i + 1] = R[:, :, 2]\n   ps[i + 1] = p.copy()\n pe = p\n J = np.empty((N, 6, 6), dtype=np.float64)\n for i in range(6):\n  z_i = zs[i]\n  p_i = ps[i]\n  rx = pe[:, 0] - p_i[:, 0]\n  ry = pe[:, 1] - p_i[:, 1]\n  rz = pe[:, 2] - p_i[:, 2]\n  J[:, 0, i] = z_i[:, 1] * rz - z_i[:, 2] * ry\n  J[:, 1, i] = z_i[:, 2] * rx - z_i[:, 0] * rz\n  J[:, 2, i] = z_i[:, 0] * ry - z_i[:, 1] * rx\n  J[:, 3, i] = z_i[:, 0]\n  J[:, 4, i] = z_i[:, 1]\n  J[:, 5, i] = z_i[:, 2]\n if is_single:\n  return J[0]\n return J\ndef tinh_manipulability_batch(Q_rad, J_batch=None):\n """Tính chỉ số linh hoạt Yoshikawa Manipula"""\n if J_batch is None:\n  J = jacobian_batch_analytical(Q_rad)\n else:\n  J = np.asarray(J_batch, dtype=float)\n is_single = False\n if J.ndim == 2:\n  J = J[None, :, :]\n  is_single = True\n N = len(J)\n Jv = J[:, :3, :]\n A = np.matmul(Jv, np.swapaxes(Jv, 1, 2))\n det_A = np.linalg.det(A)\n manip = np.sqrt(np.maximum(det_A, 0.0))\n s = np.linalg.svd(J, compute_uv=False)\n cond = s[:, 0] / np.maximum(s[:, -1], 1e-12)\n res = {\'manipulability\': manip[0] if is_single else manip, \'min_manipulability\': float(np.min(manip)), \'mean_manipulability\': float(np.mean(manip)), \'cond_numbers\': cond[0] if is_single else cond, \'singular_values\': s[0] if is_single else s}\n return res\ndef ik_viterbi_continuous_batch(Rs, Ps, q0_rad=None, weights=None, jump_thresh_rad=None):\n """Chọn chuỗi nghiệm IK liên tục không nhảy"""\n if q0_rad is None:\n  q0 = Q_HOME_RAD\n else:\n  q0 = np.asarray(q0_rad, dtype=float)\n if weights is None:\n  W = np.array([2.0, 2.0, 1.5, 1.0, 1.0, 0.5], dtype=float)\n else:\n  W = np.asarray(weights, dtype=float)\n jump_thresh = math.radians(30.0) if jump_thresh_rad is None else float(jump_thresh_rad)\n two_pi = 2.0 * math.pi\n sols = ik_batch_analytical(Rs, Ps)\n N = len(sols)\n if N == 0:\n  return (np.empty((0, 6)), np.empty(0, dtype=int), 0.0)\n dp = np.empty((N, 8), dtype=np.float64)\n backpointers = np.zeros((N, 8), dtype=np.int32)\n diff0 = sols[0] - q0[None, :]\n diff0 = (diff0 + math.pi) % two_pi - math.pi\n nan_mask0 = np.isnan(sols[0]).any(axis=1)\n cost0 = np.sum(diff0 * diff0 * W[None, :], axis=1)\n cost0[nan_mask0] = 1000000000000.0\n dp[0] = cost0\n for k in range(1, N):\n  prev_sols = sols[k - 1]\n  curr_sols = sols[k]\n  diff = curr_sols[None, :, :] - prev_sols[:, None, :]\n  diff = (diff + math.pi) % two_pi - math.pi\n  step_cost = np.einsum(\'ijk,k->ij\', diff * diff, W)\n  jumps = np.max(np.abs(diff), axis=2) > jump_thresh\n  step_cost += np.where(jumps, 1000000.0, 0.0)\n  nan_curr = np.isnan(curr_sols).any(axis=1)\n  step_cost[:, nan_curr] += 1000000000000.0\n  total_costs = dp[k - 1, :, None] + step_cost\n  dp[k] = np.min(total_costs, axis=0)\n  backpointers[k] = np.argmin(total_costs, axis=0)\n best_last = int(np.argmin(dp[-1]))\n branch_indices = np.empty(N, dtype=np.int32)\n branch_indices[-1] = best_last\n for k in range(N - 1, 0, -1):\n  branch_indices[k - 1] = backpointers[k, branch_indices[k]]\n Q_continuous = sols[np.arange(N), branch_indices, :]\n max_jump = float(np.max(np.abs(np.diff(Q_continuous, axis=0)))) if N > 1 else 0.0\n return (Q_continuous, branch_indices, max_jump)\ndef lay_mau_d2(D2_data, d_spacing, use_cache=True):\n """Lấy mẫu d2 từ dữ liệu D2 dựa trên khoảng"""\n d_spacing = _parse_spacing_mm(d_spacing, \'Khoảng cách bước d\')\n cache_key = None\n if use_cache and isinstance(D2_data, (str, Path)):\n  s_in = str(D2_data)\n  if not s_in.strip():\n   raise LoiNhap(\'Đường dẫn tệp quỹ đạo không được để trống\')\n  cache_key = (str(Path(s_in).resolve()), round(d_spacing, 6))\n  cached_entry = _lru_get(_CACHE_D2_RESAMPLED, cache_key)\n  if isinstance(cached_entry, tuple) and len(cached_entry) == 2:\n   try:\n    mtime = os.path.getmtime(cache_key[0])\n    cached_mtime, cached_res = cached_entry\n    if mtime == cached_mtime:\n     return _clone_cached_dict(cached_res)\n   except OSError:\n    pass\n if isinstance(D2_data, (str, Path)):\n  s_path = str(D2_data)\n  if s_path.lower().endswith(\'.csv\'):\n   from .trajectory import load_csv\n   raw_csv = _csv_points_to_raw(load_csv(s_path))\n   P_raw = raw_csv[\'input_P\']\n   RPY_raw = raw_csv[\'input_RPY\']\n   rows = raw_csv[\'input_rows\']\n  else:\n   d2_dict = doc_d2_excel(s_path)\n   P_raw = d2_dict.get(\'input_P\', d2_dict.get(\'P\'))\n   RPY_raw = d2_dict.get(\'input_RPY\', d2_dict.get(\'RPY\'))\n   rows = d2_dict.get(\'input_rows\', list(range(1, len(P_raw) + 1)))\n elif isinstance(D2_data, dict):\n  if \'csv_points\' in D2_data or \'points\' in D2_data:\n   pts = D2_data.get(\'csv_points\', D2_data.get(\'points\'))\n   if pts is not None and hasattr(pts, \'__len__\') and (len(pts) > 0) and hasattr(pts[0], \'__len__\') and (len(pts[0]) >= 7):\n    raw_csv = _csv_points_to_raw(pts)\n    P_raw = raw_csv[\'input_P\']\n    RPY_raw = raw_csv[\'input_RPY\']\n    rows = raw_csv[\'input_rows\']\n   else:\n    P_raw = D2_data.get(\'input_P\', D2_data.get(\'P\'))\n    RPY_raw = D2_data.get(\'input_RPY\', D2_data.get(\'RPY\'))\n    rows = D2_data.get(\'input_rows\', list(range(1, (len(P_raw) if P_raw is not None else 0) + 1)))\n  else:\n   P_raw = D2_data.get(\'input_P\', D2_data.get(\'P\'))\n   RPY_raw = D2_data.get(\'input_RPY\', D2_data.get(\'RPY\'))\n   rows = D2_data.get(\'input_rows\', list(range(1, (len(P_raw) if P_raw is not None else 0) + 1)))\n elif (isinstance(D2_data, (list, tuple, np.ndarray)) or hasattr(D2_data, \'__len__\')) and len(D2_data) > 0 and hasattr(D2_data[0], \'__len__\') and (len(D2_data[0]) >= 7):\n  raw_csv = _csv_points_to_raw(D2_data)\n  P_raw = raw_csv[\'input_P\']\n  RPY_raw = raw_csv[\'input_RPY\']\n  rows = raw_csv[\'input_rows\']\n else:\n  if D2_data is None or isinstance(D2_data, bool):\n   raise LoiNhap(\'Dữ liệu quỹ đạo D2 không hợp lệ hoặc để trống\')\n  try:\n   P_raw = np.asarray(D2_data, dtype=float)\n  except (TypeError, ValueError) as exc:\n   raise LoiNhap(\'Dữ liệu quỹ đạo D2 phải là mảng tọa độ số hợp lệ\') from exc\n  if P_raw.ndim < 1:\n   raise LoiNhap(\'Quỹ đạo D2 cần ít nhất 2 điểm XYZ\')\n  RPY_raw = np.full((len(P_raw), 3), [180.0, 0.0, 0.0])\n  rows = list(range(1, len(P_raw) + 1))\n resampled = tao_d1_theo_buoc(P_raw, RPY_raw, rows, d_spacing)\n points = resampled[\'P\']\n total_len = float(np.sum(np.linalg.norm(np.diff(points, axis=0), axis=1))) if len(points) > 1 else 0.0\n ret = {\'P\': points, \'RPY\': resampled[\'RPY\'], \'distances\': resampled[\'distances\'], \'remainder\': resampled[\'remainder\'], \'remainder_end\': resampled.get(\'remainder_end\', \'cuối\'), \'d\': d_spacing, \'so_diem\': len(points), \'chieu_dai_mm\': total_len, \'t\': resampled[\'t\'], \'labels\': resampled.get(\'labels\', [])}\n if cache_key is not None:\n  try:\n   mtime = os.path.getmtime(cache_key[0])\n   _lru_put(_CACHE_D2_RESAMPLED, cache_key, (mtime, _clone_cached_dict(ret)))\n  except OSError:\n   pass\n return ret\ndef lay_mau_d2_sai_so_day_cung(D2_data, buoc_danh_dinh_mm=2.0, max_chord_error_mm=0.05):\n """Lấy mẫu quỹ đạo thích ứng khống chế sai"""\n if isinstance(D2_data, dict):\n  P_raw = np.asarray(D2_data.get(\'input_P\', D2_data.get(\'P\')), dtype=np.float64)\n  RPY_raw = np.asarray(D2_data.get(\'input_RPY\', D2_data.get(\'RPY\')), dtype=np.float64)\n elif isinstance(D2_data, (str, Path)):\n  res = lay_mau_d2(D2_data, buoc_danh_dinh_mm)\n  P_raw = res[\'P\']\n  RPY_raw = res[\'RPY\']\n else:\n  P_raw = np.asarray(D2_data, dtype=np.float64)\n  RPY_raw = np.full((len(P_raw), 3), [180.0, 0.0, 0.0], dtype=np.float64)\n N = len(P_raw)\n if N <= 2:\n  return {\'P\': P_raw, \'RPY\': RPY_raw, \'so_diem\': N, \'so_diem_goc\': N, \'ty_le_nen_pct\': 0.0, \'max_chord_error\': 0.0, \'chieu_dai_mm\': float(np.sum(np.linalg.norm(np.diff(P_raw, axis=0), axis=1))) if N > 1 else 0.0}\n diffs = np.diff(P_raw, axis=0)\n seg_lens = np.linalg.norm(diffs, axis=1)\n s_arc = np.concatenate([[0.0], np.cumsum(seg_lens)])\n total_len = float(s_arc[-1])\n step = float(buoc_danh_dinh_mm)\n num_nominal = max(2, int(math.ceil(total_len / step)) + 1)\n s_targets = np.linspace(0.0, total_len, num_nominal)\n idx_targets = np.searchsorted(s_arc, s_targets)\n idx_targets = np.clip(idx_targets, 0, N - 1)\n chosen_indices = set(idx_targets.tolist())\n chosen_indices.add(0)\n chosen_indices.add(N - 1)\n tol = float(max_chord_error_mm)\n added_indices = set(chosen_indices)\n def _subdivide(ia, ib):\n  if ib - ia <= 1:\n   return\n  p_a = P_raw[ia]\n  p_b = P_raw[ib]\n  vec_ab = p_b - p_a\n  len_ab = np.linalg.norm(vec_ab)\n  if len_ab < 1e-09:\n   return\n  mid_pts = P_raw[ia + 1:ib]\n  vec_ap = mid_pts - p_a\n  cross_prod = np.cross(vec_ap, vec_ab)\n  dists = np.linalg.norm(cross_prod, axis=1) / len_ab\n  if len(dists) == 0:\n   return\n  idx_rel_max = int(np.argmax(dists))\n  max_d = float(dists[idx_rel_max])\n  if max_d > tol:\n   split_idx = ia + 1 + idx_rel_max\n   added_indices.add(split_idx)\n   _subdivide(ia, split_idx)\n   _subdivide(split_idx, ib)\n sorted_targets = sorted(list(chosen_indices))\n for i in range(len(sorted_targets) - 1):\n  _subdivide(sorted_targets[i], sorted_targets[i + 1])\n final_unique_idx = sorted(list(added_indices))\n actual_max_error = 0.0\n for i in range(len(final_unique_idx) - 1):\n  ia = final_unique_idx[i]\n  ib = final_unique_idx[i + 1]\n  if ib - ia > 1:\n   p_a = P_raw[ia]\n   p_b = P_raw[ib]\n   vec_ab = p_b - p_a\n   len_ab = np.linalg.norm(vec_ab)\n   if len_ab >= 1e-09:\n    mid_pts = P_raw[ia + 1:ib]\n    vec_ap = mid_pts - p_a\n    cross_prod = np.cross(vec_ap, vec_ab)\n    dists = np.linalg.norm(cross_prod, axis=1) / len_ab\n    if len(dists) > 0:\n     actual_max_error = max(actual_max_error, float(np.max(dists)))\n P_sampled = P_raw[final_unique_idx]\n RPY_sampled = RPY_raw[final_unique_idx]\n M = len(P_sampled)\n compression_pct = float((1.0 - M / N) * 100.0) if N > 0 else 0.0\n return {\'P\': P_sampled, \'RPY\': RPY_sampled, \'so_diem\': M, \'so_diem_goc\': N, \'ty_le_nen_pct\': max(0.0, compression_pct), \'max_chord_error\': actual_max_error, \'chieu_dai_mm\': total_len}\ndef _quintic_joint_blend(q_start, q_end, v_max, a_max, dt_s=0.03, duration=None, v_start=None, a_start=None, v_end=None, a_end=None):\n """Nội suy đa thức bậc 5 (quintic) tổng quá"""\n q_s = np.asarray(q_start, dtype=float)\n q_e = np.asarray(q_end, dtype=float)\n v_s = np.zeros(6) if v_start is None else np.asarray(v_start, dtype=float)\n a_s = np.zeros(6) if a_start is None else np.asarray(a_start, dtype=float)\n v_e = np.zeros(6) if v_end is None else np.asarray(v_end, dtype=float)\n a_e = np.zeros(6) if a_end is None else np.asarray(a_end, dtype=float)\n v_caps = np.asarray(v_max, dtype=float)\n if v_caps.ndim == 0:\n  v_caps = np.full(6, float(v_caps))\n a_caps = np.asarray(a_max, dtype=float)\n if a_caps.ndim == 0:\n  a_caps = np.full(6, float(a_caps))\n if duration is not None:\n  T = float(duration)\n  if T <= 0:\n   raise LoiNhap(\'Thời gian quỹ đạo phải là số dương (> 0)\')\n  steps = max(2, int(round(T / dt_s)))\n else:\n  dq = q_e - q_s\n  Tv = np.max(1.875 * np.abs(dq) / np.maximum(v_caps, 1e-06))\n  Ta = np.max(np.sqrt(5.77350269 * np.abs(dq) / np.maximum(a_caps, 1e-06)))\n  if np.any(np.abs(v_s) > 0) or np.any(np.abs(v_e) > 0):\n   Tv = max(Tv, np.max(1.5 * np.maximum(np.abs(v_s), np.abs(v_e)) / np.maximum(v_caps, 1e-06)))\n   Ta = max(Ta, np.max(np.sqrt(8.0 * np.abs(dq) / np.maximum(a_caps, 1e-06))))\n  T_min = max(float(Tv), float(Ta), 0.1)\n  steps = max(2, math.ceil(T_min / dt_s))\n  T = steps * dt_s\n  def _check_steps(s):\n   T_val = s * dt_s\n   inv_T = 1.0 / T_val\n   inv_T2 = inv_T * inv_T\n   tau_sub = np.linspace(0.0, 1.0, s + 1)[:, None]\n   dq_e = (q_e - q_s - v_s * T_val - 0.5 * a_s * T_val ** 2)[None, :]\n   dv_e = ((v_e - v_s) * T_val - a_s * T_val ** 2)[None, :]\n   da_e = ((a_e - a_s) * T_val ** 2)[None, :]\n   c1_s = (v_s * T_val)[None, :]\n   c2_s = (0.5 * a_s * T_val ** 2)[None, :]\n   c3_s = 10.0 * dq_e - 4.0 * dv_e + 0.5 * da_e\n   c4_s = -15.0 * dq_e + 7.0 * dv_e - 1.0 * da_e\n   c5_s = 6.0 * dq_e - 3.0 * dv_e + 0.5 * da_e\n   v_s_arr = (c1_s + tau_sub * (2.0 * c2_s + tau_sub * (3.0 * c3_s + tau_sub * (4.0 * c4_s + tau_sub * (5.0 * c5_s))))) * inv_T\n   a_s_arr = (2.0 * c2_s + tau_sub * (6.0 * c3_s + tau_sub * (12.0 * c4_s + tau_sub * (20.0 * c5_s)))) * inv_T2\n   return bool(np.all(np.max(np.abs(v_s_arr), axis=0) <= v_caps + 0.001) and np.all(np.max(np.abs(a_s_arr), axis=0) <= a_caps + 0.001))\n  if not _check_steps(steps):\n   s_hi = max(steps * 2, 4)\n   while not _check_steps(s_hi):\n    s_hi *= 2\n   s_lo = steps\n   while s_lo < s_hi:\n    mid = (s_lo + s_hi) // 2\n    if _check_steps(mid):\n     s_hi = mid\n    else:\n     s_lo = mid + 1\n   steps = s_lo\n  else:\n   while steps > 2 and _check_steps(steps - 1):\n    steps -= 1\n  T = steps * dt_s\n dt_us = dt_s * 1000000\n if dt_us < DIR_SETUP_TIME_US:\n  raise LoiNhap(f\'Chu kỳ lấy mẫu dt={dt_us:.1f}us nhỏ hơn thời gian thiết lập chiều DIR ({DIR_SETUP_TIME_US}us)\')\n num_pts = steps + 1\n t = np.arange(num_pts, dtype=float) * (T / steps)\n tau = (np.arange(num_pts, dtype=float) / steps)[:, None]\n inv_T = 1.0 / max(T, 1e-09)\n inv_T2 = inv_T * inv_T\n dq_eff = (q_e - q_s - v_s * T - 0.5 * a_s * T ** 2)[None, :]\n dv_eff = ((v_e - v_s) * T - a_s * T ** 2)[None, :]\n da_eff = ((a_e - a_s) * T ** 2)[None, :]\n c0 = q_s[None, :]\n c1 = (v_s * T)[None, :]\n c2 = (0.5 * a_s * T ** 2)[None, :]\n c3 = 10.0 * dq_eff - 4.0 * dv_eff + 0.5 * da_eff\n c4 = -15.0 * dq_eff + 7.0 * dv_eff - 1.0 * da_eff\n c5 = 6.0 * dq_eff - 3.0 * dv_eff + 0.5 * da_eff\n v_deg_s = (c1 + tau * (2.0 * c2 + tau * (3.0 * c3 + tau * (4.0 * c4 + tau * (5.0 * c5))))) * inv_T\n a_deg_s2 = (2.0 * c2 + tau * (6.0 * c3 + tau * (12.0 * c4 + tau * (20.0 * c5)))) * inv_T2\n q_deg = c0 + tau * (c1 + tau * (c2 + tau * (c3 + tau * (c4 + tau * c5))))\n inv_T3 = inv_T2 * inv_T\n jerk_deg_s3 = (6.0 * c3 + tau * (24.0 * c4 + tau * (60.0 * c5))) * inv_T3\n q_rad = q_deg * DEG_TO_RAD\n xyz = fk_batch(q_rad)\n return {\'t\': t, \'q_deg\': q_deg, \'q_rad\': q_rad, \'v_deg_s\': v_deg_s, \'a_deg_s2\': a_deg_s2, \'jerk_deg_s3\': jerk_deg_s3, \'duration\': T, \'so_diem\': len(t), \'xyz\': xyz, \'dir_setup_lead_us\': DIR_SETUP_TIME_US, \'dir_setup_ok\': True}\ndef tinh_d1_tiep_can(p_dau_d2, rpy_dau_d2=None, q_home=None, dt_s=0.03, v_max=50.0, a_max=10.0, t_d1=None, v_target=None, a_target=None):\n """Tính toán quỹ đạo tiếp cận d1 từ Home đế"""\n if q_home is None:\n  q_home = Q_HOME_DEFAULT\n else:\n  q_home = np.asarray(q_home, dtype=float)\n p_dau = np.asarray(p_dau_d2, dtype=float).flatten()[:3]\n if rpy_dau_d2 is None:\n  rpy_dau = RPY_DEFAULT\n else:\n  rpy_dau = np.asarray(rpy_dau_d2, dtype=float).flatten()[:3]\n q_sols, errors, jumps = giai_ik([p_dau], [rpy_dau], q_home)\n _bao_loi_ik([0.0], np.array([p_dau]), errors, jumps)\n q_start_deg = q_sols[0] * RAD_TO_DEG\n res = _quintic_joint_blend(q_home, q_start_deg, v_max, a_max, dt_s, duration=t_d1, v_start=None, a_start=None, v_end=v_target, a_end=a_target)\n res[\'q_home\'] = q_home\n res[\'q_target\'] = q_start_deg\n return res\ndef tinh_d3_ve_goc(p_cuoi_d2, rpy_cuoi_d2=None, q_home=None, dt_s=0.03, v_max=50.0, a_max=10.0, t_d3=None, v_start=None, a_start=None):\n """Tính toán quỹ đạo về gốc d3 từ điểm cuối"""\n if q_home is None:\n  q_home = Q_HOME_DEFAULT\n else:\n  q_home = np.asarray(q_home, dtype=float)\n p_cuoi = np.asarray(p_cuoi_d2, dtype=float).flatten()[:3]\n if rpy_cuoi_d2 is None:\n  rpy_cuoi = RPY_DEFAULT\n else:\n  rpy_cuoi = np.asarray(rpy_cuoi_d2, dtype=float).flatten()[:3]\n q_sols, errors, jumps = giai_ik([p_cuoi], [rpy_cuoi], q_home)\n _bao_loi_ik([0.0], np.array([p_cuoi]), errors, jumps)\n q_end_deg = q_sols[0] * RAD_TO_DEG\n res = _quintic_joint_blend(q_end_deg, q_home, v_max, a_max, dt_s, duration=t_d3, v_start=v_start, a_start=a_start, v_end=None, a_end=None)\n res[\'q_start\'] = q_end_deg\n res[\'q_target\'] = q_home\n return res\ndef kiem_tra_quy_dao(D2_data, d, v_max, a_max, steps_per_degree=None, dt_s=0.03, q_home=None, t_d1=None, t_d2=None, t_d3=None, continuous_spline=True):\n """Giải bài toán FK/IK 6-DOF và kiểm tra to"""\n if q_home is None:\n  q_home = np.array([float(s) for s in nghich.Q0_MAC_DINH.split(\',\')])\n else:\n  q_home = np.asarray(q_home, dtype=float)\n d2 = lay_mau_d2(D2_data, d)\n q_rad_d2, errors, jumps = giai_ik(d2[\'P\'], d2[\'RPY\'], q_home)\n _bao_loi_ik(None, d2[\'P\'], errors, jumps)\n q_deg_d2 = np.degrees(q_rad_d2)\n from .thong_so_robot import Q_MIN_DO, Q_MAX_DO\n for axis in range(6):\n  lo, hi = (Q_MIN_DO[axis], Q_MAX_DO[axis])\n  if np.any(q_deg_d2[:, axis] < lo - 0.0001) or np.any(q_deg_d2[:, axis] > hi + 0.0001):\n   val_min, val_max = (float(np.min(q_deg_d2[:, axis])), float(np.max(q_deg_d2[:, axis])))\n   raise LoiNhap(f\'Trục {axis + 1} vượt giới hạn góc [{lo}, {hi}]° (thực tế: {val_min:.1f}° đến {val_max:.1f}°)\')\n v_caps = np.asarray(v_max, dtype=float)\n if v_caps.ndim == 0:\n  v_caps = np.full(6, float(v_caps))\n a_caps = np.asarray(a_max, dtype=float)\n if a_caps.ndim == 0:\n  a_caps = np.full(6, float(a_caps))\n n_steps = len(q_deg_d2) - 1\n dq_d2 = np.diff(q_deg_d2, axis=0)\n d2q_d2 = np.diff(dq_d2, axis=0) if len(dq_d2) > 1 else np.zeros_like(dq_d2)\n if t_d2 is not None:\n  dt_step = float(t_d2) / max(n_steps, 1)\n  if dt_step <= 0:\n   raise LoiNhap(\'Thời gian t_d2 phải lớn hơn 0\')\n else:\n  dt_v = np.max(np.abs(dq_d2) / np.maximum(v_caps, 1e-06))\n  dt_a = np.sqrt(np.max(np.abs(d2q_d2) / np.maximum(a_caps, 1e-06))) if len(d2q_d2) else 0.0\n  dt_step = max(float(dt_v), float(dt_a), dt_s)\n  dt_step = max(dt_s, math.ceil(dt_step / dt_s) * dt_s)\n t_d2_total = dt_step * n_steps\n t_d2_arr = np.linspace(0.0, t_d2_total, len(q_deg_d2))\n v_d2 = np.zeros_like(q_deg_d2)\n v_d2[:-1] = dq_d2 / max(dt_step, 1e-09)\n v_d2[-1] = v_d2[-2] if len(v_d2) > 1 else 0.0\n a_d2 = np.zeros_like(q_deg_d2)\n if len(v_d2) > 1:\n  a_d2[:-1] = np.diff(v_d2, axis=0) / max(dt_step, 1e-09)\n  a_d2[-1] = a_d2[-2]\n if continuous_spline and len(v_d2) > 0:\n  v_entry, a_entry = (v_d2[0], a_d2[0])\n  v_exit, a_exit = (v_d2[-1], a_d2[-1])\n else:\n  v_entry, a_entry = (None, None)\n  v_exit, a_exit = (None, None)\n d1 = tinh_d1_tiep_can(d2[\'P\'][0], d2[\'RPY\'][0], q_home, dt_s, v_caps, a_caps, t_d1=t_d1, v_target=v_entry, a_target=a_entry)\n d3 = tinh_d3_ve_goc(d2[\'P\'][-1], d2[\'RPY\'][-1], q_home, dt_s, v_caps, a_caps, t_d3=t_d3, v_start=v_exit, a_start=a_exit)\n excess_v_d2 = np.abs(v_d2) - (v_caps[None, :] + 0.001)\n if np.any(excess_v_d2 > 0):\n  viol_idx, viol_axis = np.where(excess_v_d2 > 0)\n  k, a = (int(viol_idx[0]), int(viol_axis[0]))\n  peak_v = float(np.abs(v_d2[k, a]))\n  t_viol = float(t_d2_arr[k])\n  raise LoiNhap(f\'Trục {a + 1}: Vận tốc {peak_v:.2f}°/s vượt giới hạn V max {v_caps[a]:.2f}°/s trên đoạn d2 (t={t_viol:.3f}s)\')\n excess_a_d2 = np.abs(a_d2) - (a_caps[None, :] + 0.001)\n if np.any(excess_a_d2 > 0):\n  viol_idx, viol_axis = np.where(excess_a_d2 > 0)\n  k, a = (int(viol_idx[0]), int(viol_axis[0]))\n  peak_a = float(np.abs(a_d2[k, a]))\n  t_viol = float(t_d2_arr[k])\n  raise LoiNhap(f\'Trục {a + 1}: Gia tốc {peak_a:.2f}°/s² vượt giới hạn A max {a_caps[a]:.2f}°/s² trên đoạn d2 (t={t_viol:.3f}s)\')\n for seg_name, seg in ((\'d1 tiếp cận\', d1), (\'d3 về gốc\', d3)):\n  excess_v = np.abs(seg[\'v_deg_s\']) - (v_caps[None, :] + 0.001)\n  if np.any(excess_v > 0):\n   viol_idx, viol_axis = np.where(excess_v > 0)\n   k, a = (int(viol_idx[0]), int(viol_axis[0]))\n   peak_v = float(np.abs(seg[\'v_deg_s\'][k, a]))\n   t_viol = float(seg[\'t\'][k])\n   raise LoiNhap(f\'Trục {a + 1}: Vận tốc {peak_v:.2f}°/s vượt giới hạn V max {v_caps[a]:.2f}°/s trên đoạn {seg_name} (t={t_viol:.3f}s)\')\n  excess_a = np.abs(seg[\'a_deg_s2\']) - (a_caps[None, :] + 0.001)\n  if np.any(excess_a > 0):\n   viol_idx, viol_axis = np.where(excess_a > 0)\n   k, a = (int(viol_idx[0]), int(viol_axis[0]))\n   peak_a = float(np.abs(seg[\'a_deg_s2\'][k, a]))\n   t_viol = float(seg[\'t\'][k])\n   raise LoiNhap(f\'Trục {a + 1}: Gia tốc {peak_a:.2f}°/s² vượt giới hạn A max {a_caps[a]:.2f}°/s² trên đoạn {seg_name} (t={t_viol:.3f}s)\')\n t1_end = d1[\'duration\']\n t2_end = t1_end + t_d2_total\n t3_end = t2_end + d3[\'duration\']\n t_full = np.concatenate([d1[\'t\'], t1_end + t_d2_arr[1:], t2_end + d3[\'t\'][1:]])\n q_full = np.vstack([d1[\'q_deg\'], q_deg_d2[1:], d3[\'q_deg\'][1:]])\n v_full = np.vstack([d1[\'v_deg_s\'], v_d2[1:], d3[\'v_deg_s\'][1:]])\n a_full = np.vstack([d1[\'a_deg_s2\'], a_d2[1:], d3[\'a_deg_s2\'][1:]])\n dinh_v_khop = [float(np.max(np.abs(v_full[:, i]))) for i in range(6)]\n dinh_a_khop = [float(np.max(np.abs(a_full[:, i]))) for i in range(6)]\n res_out = {\'hop_le\': True, \'chi_tiet\': f"Quỹ đạo hợp lệ (Quintic Spline C2 continuous). Tổng thời gian T={t3_end:.2f}s (d1={t1_end:.2f}s, d2={t_d2_total:.2f}s, d3={d3[\'duration\']:.2f}s)", \'d1\': d1, \'d2\': {\'P\': d2[\'P\'], \'RPY\': d2[\'RPY\'], \'q_deg\': q_deg_d2, \'t\': t_d2_arr, \'duration\': t_d2_total, \'dt_step\': dt_step, \'v_deg_s\': v_d2, \'a_deg_s2\': a_d2, \'so_diem\': len(q_deg_d2)}, \'d3\': d3, \'t_d1\': t1_end, \'t_d2\': t_d2_total, \'t_d3\': d3[\'duration\'], \'tong_thoi_gian\': t3_end, \'tong_diem\': len(t_full), \'dinh_v_khop\': dinh_v_khop, \'dinh_a_khop\': dinh_a_khop, \'tat_ca_diem_q_deg\': q_full, \'tat_ca_t\': t_full, \'continuous_spline\': continuous_spline, \'dir_setup_lead_us\': DIR_SETUP_TIME_US, \'dir_setup_ok\': True}\n canh_bao_ky_di = []\n max_dls_lambda2 = 0.0\n q_rad_full = np.radians(q_full)\n for idx_pt in range(len(q_full)):\n  q_pt = q_rad_full[idx_pt]\n  if abs(q_pt[4]) < 0.05:\n   dls_info = tinh_jacobian_dls_pinv(q_pt, lambda0=0.05, sigma_threshold=0.1)\n   if dls_info[\'is_damped\']:\n    max_dls_lambda2 = max(max_dls_lambda2, dls_info[\'damping_lambda2\'])\n    canh_bao_ky_di.append({\'chi_so\': idx_pt, \'t\': float(t_full[idx_pt]), \'loai\': \'ky_di_co_tay\', \'th5_deg\': float(q_full[idx_pt, 4]), \'sigma_min\': dls_info[\'sigma_min\'], \'damping_lambda2\': dls_info[\'damping_lambda2\']})\n res_out[\'canh_bao_ky_di\'] = canh_bao_ky_di\n res_out[\'co_ky_di\'] = len(canh_bao_ky_di) > 0\n res_out[\'max_damping_lambda2\'] = max_dls_lambda2\n res_out[\'dls_damping_applied\'] = max_dls_lambda2 > 0.0\n manip_info = tinh_manipulability_batch(q_rad_full)\n res_out[\'manipulability\'] = manip_info[\'manipulability\']\n res_out[\'min_manipulability\'] = manip_info[\'min_manipulability\']\n res_out[\'cond_numbers\'] = manip_info[\'cond_numbers\']\n if steps_per_degree is not None:\n  scales = np.asarray(steps_per_degree, dtype=float)\n  v_motor = v_full * scales / 400.0\n  a_motor = a_full * scales / 400.0\n  res_out[\'dinh_v_motor\'] = [float(np.max(np.abs(v_motor[:, i]))) for i in range(6)]\n  res_out[\'dinh_a_motor\'] = [float(np.max(np.abs(a_motor[:, i]))) for i in range(6)]\n return res_out\ndef tinh_thoi_gian_quy_dao(D2_data, d, v_max, a_max, steps_per_degree=None, che_do=\'auto\', t_d1=None, t_d2=None, t_d3=None, dt_s=0.03):\n """Tính toán thời gian chạy quỹ đạo theo ch"""\n if che_do == \'auto\':\n  try:\n   res = kiem_tra_quy_dao(D2_data, d, v_max, a_max, steps_per_degree=steps_per_degree, dt_s=dt_s, t_d1=None, t_d2=None, t_d3=None)\n   return {\'thanh_cong\': True, \'che_do\': \'auto\', \'t_d1\': res[\'t_d1\'], \'t_d2\': res[\'t_d2\'], \'t_d3\': res[\'t_d3\'], \'tong_thoi_gian\': res[\'tong_thoi_gian\'], \'thong_bao\': f"Tính thời gian tối ưu THÀNH CÔNG: t_d1={res[\'t_d1\']:.2f}s, t_d2={res[\'t_d2\']:.2f}s, t_d3={res[\'t_d3\']:.2f}s | Tổng T={res[\'tong_thoi_gian\']:.2f}s", \'chi_tiet\': res}\n  except Exception as e:\n   return {\'thanh_cong\': False, \'che_do\': \'auto\', \'loi\': str(e), \'thong_bao\': f\'Lỗi tối ưu hóa thời gian: {e}\'}\n elif che_do == \'manual\':\n  if t_d1 is None or t_d2 is None or t_d3 is None or (t_d1 <= 0) or (t_d2 <= 0) or (t_d3 <= 0):\n   return {\'thanh_cong\': False, \'che_do\': \'manual\', \'loi\': \'Thời gian t_d1, t_d2, t_d3 phải được nhập đầy đủ và là số dương (> 0)\', \'thong_bao\': \'Lỗi: Thời gian thủ công không hợp lệ\'}\n  try:\n   res = kiem_tra_quy_dao(D2_data, d, v_max, a_max, steps_per_degree=steps_per_degree, dt_s=dt_s, t_d1=t_d1, t_d2=t_d2, t_d3=t_d3)\n   return {\'thanh_cong\': True, \'che_do\': \'manual\', \'t_d1\': float(t_d1), \'t_d2\': float(t_d2), \'t_d3\': float(t_d3), \'tong_thoi_gian\': float(t_d1 + t_d2 + t_d3), \'thong_bao\': f\'Kiểm tra thời gian thủ công: ĐẠT HỢP LỆ! Tổng thời gian {t_d1 + t_d2 + t_d3:.2f}s. Các trục đều ổn định trong giới hạn Vmax, Amax.\', \'chi_tiet\': res}\n  except LoiNhap as e:\n   import re\n   m = re.search(\'Trục\\\\s+(\\\\d+)\', str(e))\n   truc_vi_pham = int(m.group(1)) if m else None\n   return {\'thanh_cong\': False, \'che_do\': \'manual\', \'loi\': str(e), \'truc_vi_pham\': truc_vi_pham, \'thong_bao\': f\'Kiểm tra thời gian thủ công: LỖI KHÔNG ĐẠT! {e}\'}\n  except Exception as e:\n   return {\'thanh_cong\': False, \'che_do\': \'manual\', \'loi\': str(e), \'thong_bao\': f\'Lỗi kiểm tra thời gian thủ công: {e}\'}\n else:\n  raise ValueError(f"Chế độ không hợp lệ: {che_do}. Chỉ chấp nhận \'auto\' hoặc \'manual\'.")\ndef chuyen_doi_xung_khong_tich_luy(q_deg_array, steps_per_degree, out_target=None):\n """Chuyển đổi góc khớp sang xung STEP tuyệt"""\n scales = np.asarray(steps_per_degree, dtype=float)\n q_arr = np.asarray(q_deg_array, dtype=float)\n target_steps = np.rint(q_arr * scales, out=out_target).astype(np.int64, copy=False)\n delta_steps = np.diff(target_steps, axis=0)\n drift = np.sum(delta_steps, axis=0) - (target_steps[-1] - target_steps[0])\n return {\'target_steps\': target_steps, \'delta_steps\': delta_steps, \'tich_luy_sai_so\': drift}\ndef kiem_tra_ky_di_khop(q_khop, is_deg=False, eps_wrist=0.001, eps_manip=0.001):\n """Kiểm tra điểm kỳ dị cho một bộ góc khớp"""\n q = np.asarray(q_khop, dtype=float).flatten()\n if len(q) != 6:\n  raise ValueError(f\'Cần vector 6 góc khớp để kiểm tra kỳ dị, nhận: {len(q)}\')\n q_rad = np.radians(q) if is_deg else q\n sin_th5 = abs(math.sin(q_rad[4]))\n ky_di_co_tay = bool(sin_th5 < eps_wrist)\n w = do_do_linh_hoat_manipulability(q_rad)\n ky_di_bien = bool(w < eps_manip)\n return {\'la_ky_di\': bool(ky_di_co_tay or ky_di_bien), \'ky_di_co_tay\': ky_di_co_tay, \'ky_di_bien\': ky_di_bien, \'manipulability\': float(w), \'sin_theta5\': float(sin_th5)}\ndef kiem_tra_ky_di_quy_dao(q_trajectory, is_deg=False, eps_wrist=0.001, eps_manip=0.001):\n """Kiểm tra điểm kỳ dị trên toàn bộ chuỗi q"""\n Q = np.asarray(q_trajectory, dtype=float)\n if Q.size == 0:\n  return {\'co_ky_di\': False, \'so_diem_ky_di\': 0, \'ty_le_ky_di\': 0.0, \'diem_ky_di_co_tay\': [], \'diem_ky_di_bien\': [], \'cac_diem_ky_di\': [], \'min_manipulability\': 0.0}\n if Q.ndim == 1:\n  if len(Q) != 6:\n   raise ValueError(f\'Cần 6 góc khớp cho 1 điểm quỹ đạo, nhận: {len(Q)}\')\n  Q = Q.reshape(1, 6)\n elif Q.ndim == 2 and Q.shape[1] != 6:\n  raise ValueError(f\'Quỹ đạo cần có kích thước (N, 6), nhận: {Q.shape}\')\n N = len(Q)\n Q_rad = np.radians(Q) if is_deg else Q\n sin_th5 = np.abs(np.sin(Q_rad[:, 4]))\n wrist_mask = sin_th5 < eps_wrist\n diem_co_tay = np.where(wrist_mask)[0].tolist()\n manip_vals = np.zeros(N)\n for i in range(N):\n  manip_vals[i] = do_do_linh_hoat_manipulability(Q_rad[i])\n bien_mask = manip_vals < eps_manip\n diem_bien = np.where(bien_mask)[0].tolist()\n all_sing_indices = sorted(list(set(diem_co_tay) | set(diem_bien)))\n min_manip = float(np.min(manip_vals)) if N > 0 else 0.0\n return {\'co_ky_di\': len(all_sing_indices) > 0, \'so_diem_ky_di\': len(all_sing_indices), \'ty_le_ky_di\': float(len(all_sing_indices) / N), \'diem_ky_di_co_tay\': diem_co_tay, \'diem_ky_di_bien\': diem_bien, \'cac_diem_ky_di\': all_sing_indices, \'min_manipulability\': min_manip}\ndef chon_nghiem_ik_vector(cac_nghiem_8, q_tham_chieu, trong_so=None, gioi_han_khop=None):\n """Vector hóa thuật toán chọn nghiệm IK tối"""\n sols = np.asarray(cac_nghiem_8, dtype=float)\n is_single = False\n if sols.ndim == 2:\n  if sols.shape != (8, 6):\n   raise ValueError(f\'cac_nghiem_8 kích thước 2D phải là (8, 6), nhận: {sols.shape}\')\n  sols = sols.reshape(1, 8, 6)\n  is_single = True\n elif sols.ndim == 3:\n  if sols.shape[1:] != (8, 6):\n   raise ValueError(f\'cac_nghiem_8 kích thước 3D phải là (N, 8, 6), nhận: {sols.shape}\')\n else:\n  raise ValueError(\'cac_nghiem_8 phải có kích thước (8, 6) hoặc (N, 8, 6)\')\n N = sols.shape[0]\n q_ref = np.asarray(q_tham_chieu, dtype=float)\n if q_ref.ndim == 1:\n  if len(q_ref) != 6:\n   raise ValueError(f\'q_tham_chieu vector 1D phải có 6 phần tử, nhận: {len(q_ref)}\')\n  q_ref = q_ref.reshape(1, 1, 6)\n elif q_ref.ndim == 2:\n  if q_ref.shape == (N, 6):\n   q_ref = q_ref.reshape(N, 1, 6)\n  elif q_ref.shape == (1, 6):\n   q_ref = q_ref.reshape(1, 1, 6)\n  else:\n   raise ValueError(f\'q_tham_chieu 2D phải là ({N}, 6) hoặc (1, 6), nhận: {q_ref.shape}\')\n else:\n  raise ValueError(\'q_tham_chieu phải có kích thước (6,) hoặc (N, 6)\')\n if trong_so is None:\n  W = np.ones(6, dtype=float)\n else:\n  W = np.asarray(trong_so, dtype=float).flatten()\n  if len(W) != 6:\n   raise ValueError(\'trong_so phải có 6 phần tử\')\n diff = sols - q_ref\n two_pi = 2.0 * math.pi\n mask_high = diff > math.pi\n diff[mask_high] -= two_pi\n mask_low = diff < -math.pi\n diff[mask_low] += two_pi\n nan_mask = np.isnan(sols).any(axis=-1)\n diff = np.nan_to_num(diff, nan=1000000.0)\n cost = np.dot(diff * diff, W)\n if nan_mask.any():\n  cost[nan_mask] = 1000000000000.0\n if gioi_han_khop is not None:\n  limits = np.asarray(gioi_han_khop, dtype=float)\n  if limits.shape == (6, 2):\n   q_min = limits[:, 0]\n   q_max = limits[:, 1]\n   violate = np.any((sols < q_min) | (sols > q_max), axis=-1)\n   cost = np.where(violate, cost + 1000000000.0, cost)\n best_idx = np.argmin(cost, axis=-1)\n chosen = sols[np.arange(N), best_idx, :]\n if is_single:\n  return (chosen[0], int(best_idx[0]))\n return (chosen, best_idx)\ndef lay_mau_d2_thich_ung_do_cong(D2_data, d_base=2.0, d_min=0.5, alpha_curvature=2.0, a_max_tangential=None):\n """Lấy mẫu quỹ đạo d2 thích ứng độ cong (Cu"""\n if isinstance(D2_data, (str, Path)):\n  s_path = str(D2_data)\n  if s_path.lower().endswith(\'.csv\'):\n   from .trajectory import load_csv\n   raw_csv = _csv_points_to_raw(load_csv(s_path))\n   P_raw = raw_csv[\'input_P\']\n   RPY_raw = raw_csv[\'input_RPY\']\n  else:\n   d2_dict = doc_d2_excel(s_path)\n   P_raw = d2_dict.get(\'input_P\', d2_dict.get(\'P\'))\n   RPY_raw = d2_dict.get(\'input_RPY\', d2_dict.get(\'RPY\'))\n elif isinstance(D2_data, dict):\n  if \'csv_points\' in D2_data or \'points\' in D2_data:\n   pts = D2_data.get(\'csv_points\', D2_data.get(\'points\'))\n   if isinstance(pts, (list, tuple, np.ndarray)) and len(pts) > 0 and hasattr(pts[0], \'__len__\') and (len(pts[0]) >= 7):\n    raw_csv = _csv_points_to_raw(pts)\n    P_raw = raw_csv[\'input_P\']\n    RPY_raw = raw_csv[\'input_RPY\']\n   else:\n    P_raw = D2_data.get(\'input_P\', D2_data.get(\'P\'))\n    RPY_raw = D2_data.get(\'input_RPY\', D2_data.get(\'RPY\'))\n  else:\n   P_raw = D2_data.get(\'input_P\', D2_data.get(\'P\'))\n   RPY_raw = D2_data.get(\'input_RPY\', D2_data.get(\'RPY\'))\n elif isinstance(D2_data, (list, tuple, np.ndarray)) and len(D2_data) > 0 and hasattr(D2_data[0], \'__len__\') and (len(D2_data[0]) >= 7):\n  raw_csv = _csv_points_to_raw(D2_data)\n  P_raw = raw_csv[\'input_P\']\n  RPY_raw = raw_csv[\'input_RPY\']\n else:\n  P_raw = np.asarray(D2_data, dtype=float)\n  RPY_raw = np.full((len(P_raw), 3), [180.0, 0.0, 0.0])\n P = np.asarray(P_raw, dtype=float)\n RPY = np.asarray(RPY_raw, dtype=float)\n M = len(P)\n if M < 2:\n  return {\'P\': P, \'RPY\': RPY, \'so_diem\': M, \'chieu_dai_mm\': 0.0, \'distances\': np.array([]), \'curvatures\': np.zeros(M), \'d_base\': float(d_base), \'d_min\': float(d_min), \'t\': np.zeros(M)}\n diffs = np.diff(P, axis=0)\n seg_lens = np.linalg.norm(diffs, axis=1)\n curvatures = np.zeros(M, dtype=float)\n if M > 2:\n  v1 = diffs[:-1]\n  v2 = diffs[1:]\n  l1 = seg_lens[:-1]\n  l2 = seg_lens[1:]\n  denom = l1 * l2\n  valid = denom > 1e-12\n  dot_v = np.sum(v1 * v2, axis=1)\n  cos_th = np.ones(M - 2, dtype=float)\n  cos_th[valid] = np.clip(dot_v[valid] / denom[valid], -1.0, 1.0)\n  theta = np.arccos(cos_th)\n  avg_l = 0.5 * (l1 + l2)\n  curvatures[1:-1] = np.where(valid, theta / np.maximum(avg_l, 1e-09), 0.0)\n kappa_seg = np.maximum(curvatures[:-1], curvatures[1:])\n d_eff = np.maximum(d_min, d_base / (1.0 + alpha_curvature * kappa_seg))\n if a_max_tangential is not None and a_max_tangential > 0:\n  d_eff = np.minimum(d_eff, np.maximum(d_min, np.sqrt(a_max_tangential / np.maximum(kappa_seg, 1e-06)) * 0.03))\n valid_segs = seg_lens >= 1e-09\n counts = np.ones(M - 1, dtype=int)\n counts[valid_segs] = np.maximum(1, np.ceil(seg_lens[valid_segs] / d_eff[valid_segs])).astype(int)\n if np.all(counts[valid_segs] == 1):\n  dists = seg_lens[valid_segs]\n  tot_len = float(np.sum(dists)) if len(dists) > 0 else 0.0\n  return {\'P\': P, \'RPY\': RPY, \'curvatures\': curvatures, \'distances\': seg_lens, \'so_diem\': M, \'chieu_dai_mm\': tot_len, \'d_base\': float(d_base), \'d_min\': float(d_min), \'t\': np.linspace(0.0, 1.0, M)}\n unwrapped_rpy = np.unwrap(np.radians(RPY), axis=0)\n total_pts = 1 + int(np.sum(counts[valid_segs]))\n P_out = np.empty((total_pts, 3), dtype=float)\n RPY_out = np.empty((total_pts, 3), dtype=float)\n curv_out = np.empty(total_pts, dtype=float)\n P_out[0] = P[0]\n RPY_out[0] = RPY[0]\n curv_out[0] = curvatures[0]\n write_idx = 1\n for i in range(M - 1):\n  cnt = counts[i]\n  if not valid_segs[i]:\n   continue\n  if cnt == 1:\n   P_out[write_idx] = P[i + 1]\n   RPY_out[write_idx] = RPY[i + 1]\n   curv_out[write_idx] = curvatures[i + 1]\n   write_idx += 1\n  else:\n   fracs = np.linspace(0.0, 1.0, cnt + 1)[1:, None]\n   P_out[write_idx:write_idx + cnt] = P[i] + fracs * diffs[i]\n   rpy_interp = np.degrees(unwrapped_rpy[i] + fracs * (unwrapped_rpy[i + 1] - unwrapped_rpy[i]))\n   RPY_out[write_idx:write_idx + cnt] = rpy_interp\n   curv_out[write_idx:write_idx + cnt] = (1.0 - fracs.ravel()) * curvatures[i] + fracs.ravel() * curvatures[i + 1]\n   write_idx += cnt\n dists = np.linalg.norm(np.diff(P_out, axis=0), axis=1)\n tot_len = float(np.sum(dists)) if len(dists) > 0 else 0.0\n return {\'P\': P_out, \'RPY\': RPY_out, \'curvatures\': curv_out, \'distances\': dists, \'so_diem\': len(P_out), \'chieu_dai_mm\': tot_len, \'d_base\': float(d_base), \'d_min\': float(d_min), \'t\': np.linspace(0.0, 1.0, len(P_out))}\ndef uoc_luong_mo_men_khop_tinh(q_khop, f_tool, is_deg=False, in_nm=True):\n """Ước lượng vector mô-men xoắn tĩnh tại 6"""\n q_arr = np.asarray(q_khop, dtype=float)\n is_single = q_arr.ndim == 1\n if is_single:\n  if len(q_arr) != 6:\n   raise ValueError(f\'Cần 6 góc khớp cho 1 điểm, nhận: {len(q_arr)}\')\n  q_arr = q_arr.reshape(1, 6)\n elif q_arr.ndim == 2:\n  if q_arr.shape[1] != 6:\n   raise ValueError(f\'Quỹ đạo khớp cần có kích thước (N, 6), nhận: {q_arr.shape}\')\n else:\n  raise ValueError(\'q_khop phải là vector (6,) hoặc mảng (N, 6)\')\n if is_deg:\n  q_arr = np.radians(q_arr)\n N = len(q_arr)\n f_in = np.asarray(f_tool, dtype=float)\n if f_in.ndim == 1:\n  if len(f_in) == 3:\n   f6 = np.zeros(6)\n   f6[:3] = f_in\n  elif len(f_in) == 6:\n   f6 = f_in\n  else:\n   raise ValueError(f\'f_tool phải có 3 hoặc 6 phần tử, nhận: {len(f_in)}\')\n  F_mat = np.tile(f6, (N, 1))\n elif f_in.ndim == 2:\n  if f_in.shape == (N, 3):\n   F_mat = np.zeros((N, 6))\n   F_mat[:, :3] = f_in\n  elif f_in.shape == (N, 6):\n   F_mat = f_in\n  else:\n   raise ValueError(f\'f_tool 2D phải có kích thước ({N}, 3) hoặc ({N}, 6), nhận: {f_in.shape}\')\n else:\n  raise ValueError(\'f_tool phải là vector 1D hoặc mảng 2D\')\n tau_arr = np.zeros((N, 6))\n for i in range(N):\n  J = tinh_jacobian(q_arr[i])\n  Jv = J[:3, :]\n  Jw = J[3:, :]\n  f = F_mat[i, :3]\n  m = F_mat[i, 3:]\n  if in_nm:\n   tau = Jv.T @ f * 0.001 + Jw.T @ m\n  else:\n   tau = Jv.T @ f + Jw.T @ m * 1000.0\n  tau_arr[i] = tau\n if is_single:\n  return tau_arr[0]\n return tau_arr\ndef tinh_jacobian_dls_pinv(q_rad, lambda0=0.05, sigma_threshold=0.1, is_deg=False, task_type=\'full\'):\n """Nghịch đảo giả giảm chấn Moore-Penrose D"""\n q = np.asarray(q_rad, dtype=float).flatten()\n if is_deg:\n  q = np.radians(q)\n J = tinh_jacobian(q)\n if task_type == \'pos\':\n  J = J[:3, :]\n elif task_type == \'rot\':\n  J = J[3:, :]\n U, s, Vt = np.linalg.svd(J, full_matrices=False)\n sigma_min = float(s[-1])\n if sigma_min >= sigma_threshold:\n  lam2 = 0.0\n else:\n  ratio = sigma_min / max(sigma_threshold, 1e-09)\n  lam2 = lambda0 ** 2 * (1.0 - ratio ** 2)\n s_dls = s / (s ** 2 + lam2)\n J_pinv = Vt.T @ np.diag(s_dls) @ U.T\n cond = float(s[0] / max(s[-1], 1e-12))\n return {\'J_pinv\': J_pinv, \'sigma_min\': sigma_min, \'sigma_max\': float(s[0]), \'condition_number\': cond, \'damping_lambda2\': float(lam2), \'is_damped\': bool(lam2 > 0.0), \'singular_values\': s}\ndef blend_corners_vectorized(points, tol_mm=0.05, num_blend_pts=5):\n """Vectorized Corner Fillet / Parabolic Ble"""\n P = np.asarray(points, dtype=np.float64)\n N = len(P)\n if N < 3:\n  return {\'P\': P, \'max_deviation_mm\': 0.0, \'corner_count\': 0, \'original_count\': N, \'blended_count\': N}\n v_in = P[1:-1] - P[:-2]\n v_out = P[2:] - P[1:-1]\n len_in = np.linalg.norm(v_in, axis=1, keepdims=True)\n len_out = np.linalg.norm(v_out, axis=1, keepdims=True)\n safe_in = np.maximum(len_in, 1e-09)\n safe_out = np.maximum(len_out, 1e-09)\n u_in = v_in / safe_in\n u_out = v_out / safe_out\n cos_theta = np.sum(u_in * u_out, axis=1)\n cos_theta = np.clip(cos_theta, -1.0, 1.0)\n corner_mask = (cos_theta < 0.999) & (len_in[:, 0] > 1e-06) & (len_out[:, 0] > 1e-06)\n corner_indices = np.where(corner_mask)[0] + 1\n if len(corner_indices) == 0:\n  return {\'P\': P, \'max_deviation_mm\': 0.0, \'corner_count\': 0, \'original_count\': N, \'blended_count\': N}\n half_angles = 0.5 * np.arccos(np.clip(cos_theta[corner_mask], -1.0, 1.0))\n sin_half = np.maximum(np.sin(half_angles), 0.001)\n tan_half = np.maximum(np.tan(half_angles), 0.001)\n d_max_tol = float(tol_mm) / tan_half\n max_allow_in = len_in[corner_mask, 0] * 0.45\n max_allow_out = len_out[corner_mask, 0] * 0.45\n d_blend = np.minimum(d_max_tol, np.minimum(max_allow_in, max_allow_out))\n out_points = []\n out_points.append(P[0])\n curr_idx = 1\n actual_max_dev = 0.0\n u_in_corners = u_in[corner_mask]\n u_out_corners = u_out[corner_mask]\n for k, idx in enumerate(corner_indices):\n  while curr_idx < idx:\n   out_points.append(P[curr_idx])\n   curr_idx += 1\n  p_corner = P[idx]\n  d_b = d_blend[k]\n  p_start = p_corner - d_b * u_in_corners[k]\n  p_end = p_corner + d_b * u_out_corners[k]\n  dev = float(np.linalg.norm(0.5 * (p_start + p_end) - p_corner))\n  actual_max_dev = max(actual_max_dev, dev)\n  u_steps = np.linspace(0.0, 1.0, max(3, num_blend_pts))\n  for u in u_steps:\n   pt = (1.0 - u) ** 2 * p_start + 2.0 * (1.0 - u) * u * p_corner + u ** 2 * p_end\n   out_points.append(pt)\n  curr_idx = idx + 1\n while curr_idx < N:\n  out_points.append(P[curr_idx])\n  curr_idx += 1\n P_res = np.array(out_points, dtype=np.float64)\n return {\'P\': P_res, \'max_deviation_mm\': actual_max_dev, \'corner_count\': len(corner_indices), \'original_count\': N, \'blended_count\': len(P_res)}\ndef multi_waypoint_quintic_time_scaling(waypoints, v_max, a_max, j_max=None, dt_sample=0.03):\n """Vectorized Minimum-Jerk Multi-Waypoint T"""\n pts = np.asarray(waypoints, dtype=np.float64)\n if pts.ndim != 2 or len(pts) < 2:\n  raise ValueError(\'waypoints phải có shape (K, D) với K >= 2\')\n K, D = pts.shape\n vm = np.full(D, float(v_max)) if np.isscalar(v_max) else np.asarray(v_max, dtype=np.float64)\n am = np.full(D, float(a_max)) if np.isscalar(a_max) else np.asarray(a_max, dtype=np.float64)\n if vm.shape != (D,) or am.shape != (D,) or np.any(vm <= 0) or np.any(am <= 0):\n  raise ValueError(\'v_max và a_max phải là các số dương\')\n delta = np.abs(np.diff(pts, axis=0))\n T_v = 1.875 * delta / vm[None, :]\n T_a = np.sqrt(5.773502691896258 * delta / am[None, :])\n T_axes = np.maximum(T_v, T_a)\n critical_axes = np.argmax(T_axes, axis=1)\n T_seg = np.max(T_axes, axis=1)\n T_seg = np.maximum(T_seg, dt_sample)\n ticks = np.ceil(T_seg / dt_sample)\n quantized_durations = ticks * dt_sample\n cum_times = np.empty(K, dtype=np.float64)\n cum_times[0] = 0.0\n np.cumsum(quantized_durations, out=cum_times[1:])\n return {\'durations\': quantized_durations, \'cumulative_times\': cum_times, \'total_time_s\': float(cum_times[-1]), \'critical_axes\': critical_axes}\ndef lookahead_corner_velocity_clamp(points, v_nominal, a_lat_max, a_long_max=None, out=None, workspace=None):\n """Giới hạn vận tốc cua theo độ cong và quy"""\n pts = np.asarray(points, dtype=np.float64)\n N = len(pts)\n if N == 0:\n  return np.empty(0, dtype=np.float64) if out is None else out\n v_nom = float(v_nominal)\n a_lat = float(a_lat_max)\n if a_lat <= 0.0:\n  raise ValueError(f\'a_lat_max phải > 0, nhận được: {a_lat_max}\')\n a_long = float(a_lat) if a_long_max is None or a_long_max <= 0.0 else float(a_long_max)\n if out is None:\n  out = np.full(N, v_nom, dtype=np.float64)\n else:\n  out = np.asarray(out, dtype=np.float64)\n  if len(out) != N:\n   raise ValueError(f\'Độ dài out ({len(out)}) không khớp với points ({N})\')\n  out.fill(v_nom)\n if N <= 2:\n  return out\n coords = pts[:, :3] if pts.shape[1] >= 3 else np.column_stack([pts[:, :2], np.zeros(N)])\n diffs = np.diff(coords, axis=0)\n ds = np.linalg.norm(diffs, axis=1)\n chords = coords[2:] - coords[:-2]\n ds_chord = np.linalg.norm(chords, axis=1)\n v1 = diffs[:-1]\n v2 = diffs[1:]\n ds1 = ds[:-1]\n ds2 = ds[1:]\n cross_prod = np.cross(v1, v2)\n cross_norm = np.linalg.norm(cross_prod, axis=1)\n denom = ds1 * ds2 * ds_chord\n valid_mask = denom > 1e-12\n kappa = np.zeros(N - 2, dtype=np.float64)\n np.divide(2.0 * cross_norm, denom, out=kappa, where=valid_mask)\n curv_mask = kappa > 1e-09\n v_curv = np.full(N - 2, v_nom, dtype=np.float64)\n v_curv[curv_mask] = np.sqrt(a_lat / kappa[curv_mask])\n out[1:-1] = np.minimum(v_nom, v_curv)\n two_a_long = 2.0 * a_long\n for i in range(N - 2, -1, -1):\n  v_limit = math.sqrt(out[i + 1] ** 2 + two_a_long * max(ds[i], 1e-09))\n  if out[i] > v_limit:\n   out[i] = v_limit\n for i in range(N - 1):\n  v_limit = math.sqrt(out[i] ** 2 + two_a_long * max(ds[i], 1e-09))\n  if out[i + 1] > v_limit:\n   out[i + 1] = v_limit\n return out\ndef generate_scurve_lookahead_profile_batch(points, v_max, a_max, j_max, a_lat_max=None, v_start=0.0, v_end=0.0, steps_per_degree=None, out=None):\n """Bộ Sinh Biên Dạng Vận Tốc S-Curve Giới H"""\n pts_raw = np.asarray(points, dtype=np.float64)\n if pts_raw.ndim != 2 or len(pts_raw) < 2:\n  raise ValueError(f\'points phải là mảng 2D có ít nhất 2 điểm, nhận được shape {pts_raw.shape}\')\n if v_max <= 0 or a_max <= 0 or j_max <= 0:\n  raise ValueError(\'v_max, a_max, j_max phải dương (> 0)\')\n N, cols = pts_raw.shape\n if cols == 7:\n  coords = pts_raw[:, 1:7]\n elif cols in (2, 3, 6):\n  coords = pts_raw\n else:\n  coords = pts_raw\n v_max_f = float(v_max)\n a_max_f = float(a_max)\n j_max_f = float(j_max)\n a_lat_f = float(a_max if a_lat_max is None else a_lat_max)\n if a_lat_f <= 0:\n  raise ValueError(\'a_lat_max phải dương (> 0)\')\n diffs = np.diff(coords, axis=0)\n ds = np.linalg.norm(diffs, axis=1)\n s = np.empty(N, dtype=np.float64)\n s[0] = 0.0\n np.cumsum(ds, out=s[1:])\n curvature = np.zeros(N, dtype=np.float64)\n if N >= 3:\n  d1 = ds[:-1]\n  d2 = ds[1:]\n  v1 = diffs[:-1]\n  v2 = diffs[1:]\n  chord_vec = v1 + v2\n  d3 = np.linalg.norm(chord_vec, axis=1)\n  denom = np.maximum(d1 * d2, 1e-18)\n  cos_turn = np.clip(np.sum(v1 * v2, axis=1) / denom, -1.0, 1.0)\n  sin_turn = np.sqrt(np.maximum(0.0, 1.0 - cos_turn * cos_turn))\n  valid_corner = (d1 > 1e-12) & (d2 > 1e-12) & (d3 > 1e-12)\n  curvature[1:-1] = np.where(valid_corner, 2.0 * sin_turn / np.maximum(d3, 1e-12), 0.0)\n v_limit = np.full(N, v_max_f, dtype=np.float64)\n if N >= 3:\n  k_in = curvature[1:-1]\n  ds_corner = 0.5 * (ds[:-1] + ds[1:])\n  has_curve = k_in > 1e-12\n  k_safe = np.where(has_curve, k_in, 1.0)\n  v_lat = np.where(has_curve, np.sqrt(a_lat_f / k_safe), v_max_f)\n  v_jrk = np.where(has_curve, np.cbrt(j_max_f * np.maximum(ds_corner, 1e-12) / k_safe), v_max_f)\n  v_limit[1:-1] = np.minimum(v_max_f, np.minimum(v_lat, v_jrk))\n v_limit[0] = min(v_max_f, max(0.0, float(v_start)))\n v_limit[-1] = min(v_max_f, max(0.0, float(v_end)))\n a_eff = np.minimum(a_max_f, np.cbrt(j_max_f * j_max_f * np.maximum(ds, 1e-18)))\n dC = 2.0 * a_eff * ds\n C = np.empty(N, dtype=np.float64)\n C[0] = 0.0\n np.cumsum(dC, out=C[1:])\n E_lim = v_limit * v_limit\n E_fwd = C + np.minimum.accumulate(E_lim - C)\n E_bwd = -C + np.minimum.accumulate((E_fwd + C)[::-1])[::-1]\n np.maximum(E_bwd, 0.0, out=E_bwd)\n if out is not None:\n  out_arr = np.asarray(out)\n  if out_arr.shape != (N,) or out_arr.dtype != np.float64:\n   raise ValueError(f\'out phải là mảng float64 shape ({N},), nhận được ({out_arr.shape}, {out_arr.dtype})\')\n  np.sqrt(E_bwd, out=out_arr)\n  v = out_arr\n else:\n  v = np.sqrt(E_bwd)\n v_avg = 0.5 * (v[:-1] + v[1:])\n dt = np.where(ds <= 1e-15, 0.0, np.where(v_avg > 1e-09, ds / np.maximum(v_avg, 1e-09), np.sqrt(2.0 * ds / np.maximum(a_eff, 1e-09))))\n t = np.empty(N, dtype=np.float64)\n t[0] = 0.0\n np.cumsum(dt, out=t[1:])\n a = np.where(ds > 1e-15, (v[1:] * v[1:] - v[:-1] * v[:-1]) / (2.0 * np.maximum(ds, 1e-15)), 0.0)\n if N >= 3:\n  dt_mid = 0.5 * (dt[:-1] + dt[1:])\n  j = np.where(dt_mid > 1e-12, np.diff(a) / np.maximum(dt_mid, 1e-12), 0.0)\n else:\n  j = np.empty(0, dtype=np.float64)\n pulse_drift = None\n if steps_per_degree is not None and coords.shape[1] == 6:\n  scales = np.asarray(steps_per_degree, dtype=np.float64)\n  s0 = np.rint(coords[0] * scales).astype(np.int32)\n  s_target = np.rint(coords[1:] * scales[None, :]).astype(np.int32)\n  deltas = np.empty((N - 1, 6), dtype=np.int32)\n  deltas[0] = s_target[0] - s0\n  if N > 2:\n   deltas[1:] = s_target[1:] - s_target[:-1]\n  expected_total = np.rint(coords[-1] * scales).astype(np.int64) - s0.astype(np.int64)\n  pulse_drift = (np.sum(deltas, axis=0, dtype=np.int64) - expected_total).astype(np.int32)\n return {\'s\': s, \'v\': v, \'v_limit\': v_limit, \'t\': t, \'a\': a, \'j\': j, \'curvature\': curvature, \'total_time_s\': float(t[-1]), \'peak_v\': float(np.max(v)), \'peak_a\': float(np.max(np.abs(a))) if len(a) > 0 else 0.0, \'peak_j\': float(np.max(np.abs(j))) if len(j) > 0 else 0.0, \'pulse_drift\': pulse_drift}\ndef resample_segments_to_fixed_tick_grid_batch(segments_or_points, target_interval_us=10000, tick_grid_us=10, steps_per_degree=None, min_interval_us=2000, max_interval_us=60000, out=None):\n """Bộ lấy mẫu lại phân đoạn xung 6 trục lên"""\n raw = np.asarray(segments_or_points)\n if raw.ndim != 2 or raw.shape[1] != 7 or len(raw) == 0:\n  raise ValueError(f\'segments_or_points phải có shape (M>=1, 7), nhận được {raw.shape}\')\n grid = int(tick_grid_us)\n if grid <= 0:\n  raise ValueError(\'tick_grid_us phải > 0\')\n min_us = int(min_interval_us)\n max_us = int(max_interval_us)\n dt_us = int(round(int(target_interval_us) / grid)) * grid\n dt_us = max(min_us, min(max_us, dt_us))\n if steps_per_degree is not None and np.issubdtype(raw.dtype, np.floating):\n  if len(raw) < 2:\n   raise ValueError(\'Quỹ đạo float64 cần ít nhất 2 điểm\')\n  scales = np.asarray(steps_per_degree, dtype=np.float64).reshape(6)\n  t_src_us = (raw[:, 0] - raw[0, 0]) * 1000000.0\n  q_steps = np.rint(raw[:, 1:7] * scales[None, :]).astype(np.int64)\n  cum_src = (q_steps - q_steps[0:1, :]).astype(np.float64)\n  total_steps_exact = q_steps[-1] - q_steps[0]\n  total_us = float(t_src_us[-1])\n else:\n  seg_i = np.asarray(raw, dtype=np.int64)\n  if np.any(seg_i[:, 0] <= 0):\n   raise ValueError(\'interval_us của phân đoạn nguồn phải > 0\')\n  M = len(seg_i)\n  t_src_us = np.empty(M + 1, dtype=np.float64)\n  t_src_us[0] = 0.0\n  np.cumsum(seg_i[:, 0], out=t_src_us[1:])\n  cum_src = np.empty((M + 1, 6), dtype=np.float64)\n  cum_src[0] = 0.0\n  cum_i64 = np.cumsum(seg_i[:, 1:7], axis=0, dtype=np.int64)\n  cum_src[1:] = cum_i64\n  total_steps_exact = cum_i64[-1]\n  total_us = float(t_src_us[-1])\n if total_us <= 0.0:\n  raise ValueError(\'Tổng thời lượng nguồn phải > 0\')\n total_us_int = max(min_us, int(round(total_us / grid)) * grid)\n if total_us_int <= max_us and total_us_int <= dt_us:\n  K = 1\n  intervals = np.array([total_us_int], dtype=np.int32)\n else:\n  K = max(1, int(math.ceil(total_us_int / dt_us)))\n  base_ticks = total_us_int // grid // K\n  rem_ticks = total_us_int // grid - base_ticks * K\n  while base_ticks * grid < min_us and K > 1:\n   K -= 1\n   base_ticks = total_us_int // grid // K\n   rem_ticks = total_us_int // grid - base_ticks * K\n  while (base_ticks + (1 if rem_ticks > 0 else 0)) * grid > max_us:\n   K += 1\n   base_ticks = total_us_int // grid // K\n   rem_ticks = total_us_int // grid - base_ticks * K\n  intervals = np.full(K, base_ticks * grid, dtype=np.int32)\n  if rem_ticks > 0:\n   intervals[:rem_ticks] += grid\n t_dst = np.empty(K + 1, dtype=np.float64)\n t_dst[0] = 0.0\n np.cumsum(intervals, out=t_dst[1:])\n scale_t = total_us / t_dst[-1] if t_dst[-1] > 0 else 1.0\n t_query = t_dst[1:] * scale_t\n t_query[-1] = total_us\n idx = np.searchsorted(t_src_us, t_query, side=\'right\') - 1\n np.clip(idx, 0, len(t_src_us) - 2, out=idx)\n t0 = t_src_us[idx]\n t1 = t_src_us[idx + 1]\n span = np.maximum(t1 - t0, 1e-12)\n alpha = np.clip((t_query - t0) / span, 0.0, 1.0)\n cum_interp = cum_src[idx] + alpha[:, None] * (cum_src[idx + 1] - cum_src[idx])\n cum_q = np.rint(cum_interp).astype(np.int64)\n cum_q[-1] = total_steps_exact\n if out is not None:\n  if out.shape != (K, 7) or out.dtype != np.int32:\n   raise ValueError(f\'out phải có shape ({K}, 7) int32, nhận được ({out.shape}, {out.dtype})\')\n  res = out\n else:\n  res = np.empty((K, 7), dtype=np.int32)\n res[:, 0] = intervals\n res[0, 1:7] = cum_q[0].astype(np.int32)\n if K > 1:\n  res[1:, 1:7] = (cum_q[1:] - cum_q[:-1]).astype(np.int32)\n return res\ndef smooth_step_intervals_lookahead_batch(segments, max_rate_step_s=50000.0, max_interval_slew_us=2000, tick_grid_us=10, min_interval_us=2000, max_interval_us=60000, out=None):\n """Bộ giới hạn tốc độ biến thiên chu kỳ xun"""\n raw = np.asarray(segments, dtype=np.int32)\n if raw.ndim != 2 or raw.shape[1] != 7 or len(raw) == 0:\n  raise ValueError(f\'segments phải có shape (M>=1, 7), nhận được {raw.shape}\')\n M = raw.shape[0]\n grid = int(tick_grid_us)\n if grid <= 0:\n  raise ValueError(\'tick_grid_us phải > 0\')\n min_us = int(min_interval_us)\n max_us = int(max_interval_us)\n slew_us = max(grid, int(round(int(max_interval_slew_us) / grid)) * grid)\n rate_lim = np.asarray(max_rate_step_s, dtype=np.float64)\n if rate_lim.ndim == 0:\n  rate_arr = np.full(6, float(rate_lim), dtype=np.float64)\n else:\n  rate_arr = rate_lim.reshape(6)\n if np.any(rate_arr <= 0.0):\n  raise ValueError(\'max_rate_step_s phải > 0\')\n steps = raw[:, 1:7]\n abs_steps = np.abs(steps).astype(np.float64)\n req_us_rate = np.ceil(np.max(abs_steps / rate_arr[None, :], axis=1) * 1000000.0)\n dt_base = np.maximum(raw[:, 0].astype(np.float64), req_us_rate)\n dt_base = np.clip(dt_base, float(min_us), float(max_us))\n idx = np.arange(M, dtype=np.float64)\n ramp = idx * float(slew_us)\n dt_fwd = np.maximum.accumulate(dt_base + ramp) - ramp\n dt_smooth = np.maximum.accumulate((dt_fwd - ramp)[::-1])[::-1] + ramp\n dt_grid = np.ceil(dt_smooth / float(grid)).astype(np.int64) * grid\n np.clip(dt_grid, min_us, max_us, out=dt_grid)\n dt_i32 = dt_grid.astype(np.int32)\n if out is not None:\n  if out.shape != (M, 7) or out.dtype != np.int32:\n   raise ValueError(f\'out phải có shape ({M}, 7) int32, nhận được ({out.shape}, {out.dtype})\')\n  res = out\n else:\n  res = np.empty((M, 7), dtype=np.int32)\n res[:, 0] = dt_i32\n res[:, 1:7] = steps\n drift = (np.sum(res[:, 1:7], axis=0, dtype=np.int64) - np.sum(steps, axis=0, dtype=np.int64)).astype(np.int32)\n max_slew_actual = int(np.max(np.abs(np.diff(dt_i32)))) if M > 1 else 0\n peak_rate = float(np.max(abs_steps / (dt_i32[:, None].astype(np.float64) * 1e-06))) if M > 0 else 0.0\n return {\'segments\': res, \'total_time_s\': float(np.sum(dt_i32, dtype=np.int64)) * 1e-06, \'max_interval_slew_actual_us\': max_slew_actual, \'pulse_drift\': drift, \'peak_rate_step_s\': peak_rate}\ndef quantize_step_intervals_error_diffusion_batch(segments, grid=10, min_us=2000, max_us=60000, out=None):\n """Deterministic error-diffusion step inter"""\n if isinstance(grid, (list, tuple, np.ndarray)):\n  grid = 10\n seg_arr = np.asarray(segments, dtype=np.int32)\n if seg_arr.ndim != 2:\n  raise ValueError(\'segments phải có dạng 2D\')\n if seg_arr.shape[1] == 6:\n  M = seg_arr.shape[0]\n  padded = np.zeros((M, 7), dtype=np.int32)\n  padded[:, 0] = 2000\n  padded[:, 1:7] = seg_arr\n  seg_arr = padded\n elif seg_arr.shape[1] < 7:\n  raise ValueError(\'segments phải có dạng (M, >=6)\')\n M = seg_arr.shape[0]\n res = seg_arr.copy()\n if out is not None:\n  if out.shape != res.shape or out.dtype != np.int32:\n   raise ValueError(f\'out buffer phải có shape {res.shape} int32\')\n  out[:] = res\n  res = out\n us_arr = res[:, 0].astype(np.float64)\n error_accum = 0.0\n for i in range(M):\n  desired = us_arr[i] + error_accum\n  rounded = round(desired / grid) * grid\n  quantized = max(min_us, min(max_us, int(rounded)))\n  error_accum = desired - quantized\n  us_arr[i] = quantized\n res[:, 0] = us_arr.astype(np.int32)\n t_initial_us = int(np.sum(seg_arr[:, 0], dtype=np.int64))\n t_final_us = int(np.sum(res[:, 0], dtype=np.int64))\n drift = np.sum(res[:, 1:7], axis=0) - np.sum(seg_arr[:, 1:7], axis=0)\n return {\'segments\': res, \'pulse_drift\': drift, \'time_diff_us\': abs(t_final_us - t_initial_us), \'all_grid_aligned\': bool(np.all(res[:, 0] % grid == 0)), \'zero_pulse_drift\': bool(np.all(drift == 0))}\n'
_LAZY_LOADED = False
def __getattr__(name):
 global _LAZY_LOADED
 if name in _LAZY_NAMES and not _LAZY_LOADED:
  _LAZY_LOADED = True
  exec(compile(_LAZY_EXT_SRC, __file__, 'exec'), globals())
  return globals()[name]
 if _LAZY_LOADED and name in globals():
  return globals()[name]
 raise AttributeError(f'module {__name__!r} has no attribute {name!r}')
def __dir__():
 return sorted(set(globals()) | _LAZY_NAMES)
