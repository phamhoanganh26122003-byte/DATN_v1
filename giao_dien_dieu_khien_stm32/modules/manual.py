# v359
"""Bounded manual-motion planning, called by a worker without Tk access."""
from itertools import repeat as _repeat
from .thong_so_robot import (
    Q_MIN_DO,
    Q_MAX_DO,
    Q_HOME_DO,
    MICRO_JOG_MIN_DO,
    MANUAL_GRID_DT_S,
    MANUAL_GRID_US,
    FIRMWARE_MAX_STEP_HZ,
    FIRMWARE_MAX_ACCEL_HZ_S,
    MOTOR_PULSES_PER_REV,
)


class _LazyNumpy:
    def __getattr__(self, item):
        import numpy as _np
        globals()["np"] = _np
        return getattr(_np, item)


np = _LazyNumpy()
_Q_MIN_ARR = None
_Q_MAX_ARR = None
_Q_MIN_TOL_ARR = None
_Q_MAX_TOL_ARR = None
_DT_GRID_S = float(MANUAL_GRID_DT_S)
_INTERVAL_US = int(MANUAL_GRID_US)
_INV_DT_GRID = 1000000.0 / _INTERVAL_US
_ALLOWANCE_SCALE = _INTERVAL_US / 1000000.0
_INV_PULSES_PER_REV = 1.0 / float(MOTOR_PULSES_PER_REV)
_RAW_REJECT_TYPES = (bool, str, bytes)
_SIX_TUPLE = (6,)
_INV_09 = 1.0 / 0.9
_INV_009 = 1.0 / 0.09
_INV_089 = 1.0 / 0.89
_INV_0088 = 1.0 / 0.088


def _get_manual_limit_arrays():
    global _Q_MIN_ARR, _Q_MAX_ARR, _Q_MIN_TOL_ARR, _Q_MAX_TOL_ARR
    if _Q_MIN_ARR is None:
        _Q_MIN_ARR = np.asarray(Q_MIN_DO, dtype=np.float64)
        _Q_MAX_ARR = np.asarray(Q_MAX_DO, dtype=np.float64)
        _Q_MIN_ARR.setflags(write=False)
        _Q_MAX_ARR.setflags(write=False)
        _Q_MIN_TOL_ARR = _Q_MIN_ARR - 1e-12
        _Q_MAX_TOL_ARR = _Q_MAX_ARR + 1e-12
        _Q_MIN_TOL_ARR.setflags(write=False)
        _Q_MAX_TOL_ARR.setflags(write=False)
    return _Q_MIN_ARR, _Q_MAX_ARR, _Q_MIN_TOL_ARR, _Q_MAX_TOL_ARR


def __getattr__(name):
    if name in ("_Q_MIN_ARR", "_Q_MAX_ARR", "_Q_MIN_TOL_ARR", "_Q_MAX_TOL_ARR"):
        _get_manual_limit_arrays()
        return globals()[name]
    if name == "to_segments":
        from .trajectory import to_segments
        return to_segments
    if name == "hinh_thang":
        from .trajectory_legacy import hinh_thang
        return hinh_thang
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def _scurve_cruise_ratio_fast(t, duration, ta, td=None, _max=max, _min=min, _float=float, _len=len, _isinstance=isinstance):
    """Normalized C2 S-Curve cruise s(t) in [0, 1] with exact synchronized endpoints s(0)=0, s(T)=1 and v(0)=a(0)=v(T)=a(T)=0."""
    _asarray, _f64, _where, _clip, _ones_like = np.asarray, np.float64, np.where, np.clip, np.ones_like
    dur = _float(duration)
    t_arr = t if _isinstance(t, np.ndarray) and t.dtype == _f64 else _asarray(t, dtype=_f64)
    if dur <= 0.0:
        s = _ones_like(t_arr, dtype=_f64)
        if s.ndim >= 1 and _len(s) >= 2:
            s[0] = 0.0
        return s
    t_clip = _clip(t_arr, 0.0, dur)
    ta_in = _float(ta)
    td_in = ta_in if td is None else _float(td)
    ta_c = _max(0.0, _min(ta_in, 0.5 * dur))
    td_c = _max(0.0, _min(td_in, 0.5 * dur))
    denom = _max(dur - 0.5 * (ta_c + td_c), 1e-300)
    vm = 1.0 / denom
    inv_ta = 1.0 / _max(ta_c, 1e-300)
    inv_td = 1.0 / _max(td_c, 1e-300)
    xi_a = _clip(t_clip * inv_ta, 0.0, 1.0)
    xi_d = _clip((dur - t_clip) * inv_td, 0.0, 1.0)
    s_acc = (vm * ta_c) * (xi_a * xi_a * xi_a * xi_a) * (2.5 + xi_a * (-3.0 + xi_a))
    s_cru = vm * (t_clip - 0.5 * ta_c)
    s_dec = 1.0 - (vm * td_c) * (xi_d * xi_d * xi_d * xi_d) * (2.5 + xi_d * (-3.0 + xi_d))
    s = _where(
        t_clip < ta_c,
        s_acc,
        _where(
            t_clip <= dur - td_c,
            s_cru,
            s_dec,
        ),
    )
    _clip(s, 0.0, 1.0, out=s)
    if s.ndim >= 1 and _len(s) >= 2:
        if t_clip[0] <= 0.0:
            s[0] = 0.0
        if t_clip[-1] >= dur:
            s[-1] = 1.0
    return s


_trapezoid_ratio_fast = _scurve_cruise_ratio_fast


def plan_manual(current, target, scales, vmax, amax, *, motor_rate_steps=50000, motor_accel_steps=20000, _trap_ratio=_scurve_cruise_ratio_fast, _len=len, _int=int, _float=float, _max=max, _min=min, _round=round, _tuple=tuple, _list=list, _zip=zip, _any_py=any, _isinstance=isinstance, _bool=bool, _range=range, _reject_types=_RAW_REJECT_TYPES, _six_tup=_SIX_TUPLE, _inv_09=_INV_09, _inv_009=_INV_009, _inv_089=_INV_089, _inv_0088=_INV_0088):
    """Plan bounded 6-axis manual motion on a 20 ms grid with micro-jog safety and 0 pulse drift."""
    _asarray, _f64, _isfinite, _flatnonzero, _broadcast_to, _clip, _abs, _rint, _int64, _maximum, _floor, _where, _sqrt, _sign, _any, _arange, _array_equal, _diff, _multiply, _sum = (
        np.asarray, np.float64, np.isfinite, np.flatnonzero, np.broadcast_to, np.clip, np.abs, np.rint, np.int64, np.maximum, np.floor, np.where, np.sqrt, np.sign, np.any, np.arange, np.array_equal, np.diff, np.multiply, np.sum
    )
    _q_min_arr, _q_max_arr, _q_min_tol, _q_max_tol = _get_manual_limit_arrays()
    raw_inputs = (current, target, scales, vmax, amax)
    if _any_py(v is None or _isinstance(v, _reject_types) for v in raw_inputs):
        raise ValueError('Chạy tay cần 6 giá trị hữu hạn cho mỗi tham số')
    try:
        arrays = [v if _isinstance(v, np.ndarray) and v.dtype == _f64 else _asarray(v, dtype=_f64) for v in raw_inputs]
    except (TypeError, ValueError) as exc:
        raise ValueError('Chạy tay cần 6 giá trị hữu hạn cho mỗi tham số') from exc
    if _any_py(v.shape != _six_tup or not _isfinite(v).all() for v in arrays):
        raise ValueError('Chạy tay cần 6 giá trị hữu hạn cho mỗi tham số')
    current, target, scales, vmax, amax = arrays
    if _any(scales <= 0.0):
        raise ValueError('Tỉ số STEP/độ chạy tay phải dương cho cả 6 trục')
    bad_va = _flatnonzero((vmax <= 0.0) | (vmax > 360.0) | (amax <= 0.0) | (amax > 1000.0))
    if _len(bad_va):
        axes_va = ', '.join(str(_int(a) + 1) for a in bad_va)
        raise ValueError(f'V/A chạy tay ngoài giới hạn (Trục {axes_va})')
    bad_q = _flatnonzero((target < _q_min_tol) | (target > _q_max_tol) | (current < _q_min_tol) | (current > _q_max_tol))
    if _len(bad_q):
        axes_q = ', '.join(str(_int(a) + 1) for a in bad_q)
        raise ValueError(f'Vị trí chạy tay vượt giới hạn mô hình kế thừa (Trục {axes_q})')
    current = _clip(current, _q_min_arr, _q_max_arr)
    target = _clip(target, _q_min_arr, _q_max_arr)
    delta_vec = target - current
    delta = _abs(delta_vec)
    max_delta = _float(delta.max())
    start_steps = _rint(current * scales).astype(_int64)
    end_steps = _rint(target * scales).astype(_int64)
    expected_total_steps = end_steps - start_steps
    abs_step_span = _abs(expected_total_steps)
    if 0.0 < max_delta < MICRO_JOG_MIN_DO and _int(abs_step_span.max()) == 0:
        raise ValueError('Đích quá gần')
    if motor_rate_steps is None or motor_accel_steps is None or _isinstance(motor_rate_steps, _bool) or _isinstance(motor_accel_steps, _bool):
        raise ValueError('Giới hạn motor chạy tay phải là số dương hữu hạn')
    try:
        r_arr = motor_rate_steps if _isinstance(motor_rate_steps, np.ndarray) and motor_rate_steps.dtype == _f64 else _asarray(motor_rate_steps, dtype=_f64)
        a_arr = motor_accel_steps if _isinstance(motor_accel_steps, np.ndarray) and motor_accel_steps.dtype == _f64 else _asarray(motor_accel_steps, dtype=_f64)
        rate_limits = r_arr if r_arr.shape == _six_tup else _broadcast_to(r_arr, _six_tup)
        accel_limits = a_arr if a_arr.shape == _six_tup else _broadcast_to(a_arr, _six_tup)
    except (TypeError, ValueError) as exc:
        raise ValueError('Giới hạn motor chạy tay phải là số dương hữu hạn') from exc
    if not (_isfinite(rate_limits).all() and _isfinite(accel_limits).all()) or _any(rate_limits <= 0.0) or _any(accel_limits <= 0.0):
        raise ValueError('Giới hạn motor chạy tay phải hữu hạn')
    bad_rate_cap = _flatnonzero(rate_limits > FIRMWARE_MAX_STEP_HZ)
    if _len(bad_rate_cap):
        ax_r = _int(bad_rate_cap[0])
        val_r = _float(rate_limits[ax_r])
        raise ValueError(f'Trục {ax_r + 1}: giới hạn vận tốc nhập {val_r * _INV_PULSES_PER_REV:.6g} vòng/s ({val_r:.6g} STEP/s) vượt trần firmware 125 vòng/s (50000 STEP/s) (Firmware v31 limits); không lập lịch hoặc gửi quỹ đạo. Trần này là giới hạn phần mềm, chưa phải giới hạn driver đã đo.')
    bad_acc_cap = _flatnonzero(accel_limits > FIRMWARE_MAX_ACCEL_HZ_S)
    if _len(bad_acc_cap):
        ax_a = _int(bad_acc_cap[0])
        val_a = _float(accel_limits[ax_a])
        raise ValueError(f'Trục {ax_a + 1}: giới hạn gia tốc nhập {val_a * _INV_PULSES_PER_REV:.6g} vòng/s² ({val_a:.6g} STEP/s²) vượt trần firmware 50 vòng/s² (20000 STEP/s²) (Firmware v31 limits); không lập lịch hoặc gửi quỹ đạo. Trần này là giới hạn phần mềm, chưa phải giới hạn driver đã đo.')
    q_start_quant = _clip(start_steps.astype(_f64) / scales, _q_min_arr, _q_max_arr)
    q_end_quant = _clip(end_steps.astype(_f64) / scales, _q_min_arr, _q_max_arr)
    if max_delta == 0.0 or _int(abs_step_span.max()) == 0:
        cur_t = _tuple(q_end_quant.tolist())
        end_s = _tuple(end_steps.tolist())
        return ([(0.0, *cur_t), (_DT_GRID_S, *cur_t)], [(_INTERVAL_US, end_s)])
    d_steps_scaled = delta * scales
    step_active_mask = abs_step_span >= 1
    peak_req_rate = _float(_where(step_active_mask, scales * vmax, 0.0).max())
    active_rate_mask = step_active_mask
    min_active_rate_lim = _float(rate_limits[active_rate_mask].min()) if _any(active_rate_mask) else 50000.0
    if peak_req_rate <= 45.0 and _int(abs_step_span.max()) >= 1:
        dt_grid = 0.06
        interval_us = 60000
    else:
        dt_grid = _DT_GRID_S
        interval_us = _INTERVAL_US
    inv_dt = 1000000.0 / interval_us
    allowance_scale = interval_us / 1000000.0
    min_rate_for_grid = 1000000.0 / 60000.0
    low_rate = _flatnonzero(active_rate_mask & (rate_limits < min_rate_for_grid - 1e-9))
    if _len(low_rate):
        axes_lr = ', '.join(str(_int(a) + 1) for a in low_rate)
        raise ValueError(f'Trục {axes_lr}: giới hạn motor quá thấp cho lưới chạy tay 60 ms: một STEP/đoạn cần ít nhất {min_rate_for_grid:.0f} STEP/s')

    allowance = accel_limits * allowance_scale + inv_dt
    allowance_tol = allowance + 1e-9
    rate_tol = rate_limits + 1e-9
    vmax_tol = vmax + 0.001
    amax_tol = amax + 0.1
    min_dur = 2.0 * dt_grid
    d_steps_cont = _maximum(d_steps_scaled, abs_step_span.astype(_f64))
    max_d1_steps = _floor(rate_limits * dt_grid + 1e-9)
    max_d2_steps = _floor(allowance + 1e-9)
    eff_d1 = _maximum(0.25, max_d1_steps - 0.02)
    eff_d2 = _maximum(0.18, max_d2_steps - 1.02)
    active_axes = abs_step_span > 0
    t_step_rate = _float(_where(active_axes, (d_steps_cont * (dt_grid * _inv_09)) / eff_d1, 0.0).max())
    t_step_accel = _float(_where(active_axes, dt_grid * _sqrt((d_steps_cont * _inv_009) / eff_d2), 0.0).max())
    duration = _max(
        min_dur,
        _float(((delta * _inv_089) / vmax).max()),
        _float(_sqrt((delta * _inv_0088) / amax).max()),
        t_step_rate,
        t_step_accel,
    )
    mid_q = 0.5 * (q_start_quant + q_end_quant)
    mid_q_2d = mid_q[None, :]
    half_delta = 0.5 * (q_end_quant - q_start_quant)
    half_delta_2d = half_delta[None, :]
    stationary_mask = expected_total_steps == 0
    expected_signs = _sign(expected_total_steps)
    expected_signs_2d = expected_signs[None, :]
    scales_2d = scales[None, :]
    rate_tol_2d = rate_tol[None, :]
    allowance_tol_2d = allowance_tol[None, :]
    has_stationary = _bool(_any(stationary_mask))
    for attempt in _range(36):
        steps = _max(2, _round(duration * inv_dt))
        if steps > 100000:
            raise ValueError('Kế hoạch chạy tay vượt 100000 mẫu; chia thành hành trình nhỏ hơn')
        duration = steps * dt_grid
        t = _arange(steps + 1, dtype=_f64) * dt_grid
        ta_td = duration * 0.18
        ratio = _trap_ratio(t, duration, ta_td, ta_td)
        bipolar = ratio - ratio[::-1]
        q = _multiply(bipolar[:, None], half_delta_2d)
        q += mid_q_2d
        _clip(q, _q_min_arr, _q_max_arr, out=q)
        if has_stationary:
            q[:, stationary_mask] = q_start_quant[stationary_mask]
        q[0], q[-1] = q_start_quant, q_end_quant
        speed = _diff(q, axis=0) * inv_dt
        grow = 1.15 if attempt < 4 else 1.25
        if _any(_abs(speed) > vmax_tol) or _any(_abs(_diff(speed, axis=0) * inv_dt) > amax_tol):
            duration = _max((steps + 1) * dt_grid, duration * grow)
            continue
        targets_f = _rint(q * scales_2d)
        if _any(targets_f < -2147483648.0) or _any(targets_f > 2147483647.0):
            raise ValueError('STEP target outside int32')
        targets = targets_f.astype(_int64)
        targets[0], targets[-1] = start_steps, end_steps
        step_deltas = _diff(targets, axis=0)
        step_rates = step_deltas * inv_dt
        abs_step_rates = _abs(step_rates)
        if _any(step_deltas * expected_signs_2d < 0) or not _array_equal(_sum(step_deltas, axis=0), expected_total_steps):
            duration = _max((steps + 1) * dt_grid, duration * grow)
            continue
        need_sub50_coalesce = _bool(min_active_rate_lim < inv_dt - 1e-9 and steps > 2 and interval_us < 60000)
        if not need_sub50_coalesce:
            if _any(abs_step_rates > rate_tol_2d):
                duration = _max((steps + 1) * dt_grid, duration * grow)
                continue
            if (
                _any(abs_step_rates[0] > allowance_tol)
                or _any(abs_step_rates[-1] > allowance_tol)
                or (_len(step_rates) > 1 and _any(_abs(_diff(step_rates, axis=0)) > allowance_tol_2d))
            ):
                duration = _max((steps + 1) * dt_grid, duration * grow)
                continue
        else:
            fast_mask = rate_limits >= inv_dt - 1e-9
            if _any(fast_mask):
                sr_fast = step_rates[:, fast_mask]
                asr_fast = abs_step_rates[:, fast_mask]
                rt_fast = rate_tol_2d[:, fast_mask]
                al_fast = allowance_tol[fast_mask]
                al2_fast = allowance_tol_2d[:, fast_mask]
                if (
                    _any(asr_fast > rt_fast)
                    or _any(asr_fast[0] > al_fast)
                    or _any(asr_fast[-1] > al_fast)
                    or (_len(sr_fast) > 1 and _any(_abs(_diff(sr_fast, axis=0)) > al2_fast))
                ):
                    duration = _max((steps + 1) * dt_grid, duration * grow)
                    continue
        if steps > 2 and interval_us < 60000 and (_int(_abs(step_deltas).max()) <= 1 or need_sub50_coalesce):
            sub50_axes = _flatnonzero(active_rate_mask & (rate_limits < inv_dt - 1e-9))
            keep = [0]
            acc_us = 0
            last_t = targets[0]
            for idx_s in _range(1, steps + 1):
                dt_cand = acc_us + interval_us
                d_cand = _abs(targets[idx_s] - last_t)
                if need_sub50_coalesce and _len(sub50_axes):
                    if idx_s < steps and dt_cand < 60000:
                        if _any(d_cand[sub50_axes] * (1000000.0 / dt_cand) > rate_tol[sub50_axes]):
                            acc_us = dt_cand
                            continue
                        if _len(keep) >= 2 and acc_us == 0:
                            next_d = _abs(targets[_min(steps, idx_s + 1)] - targets[idx_s])
                            if _any(next_d[sub50_axes] * inv_dt > rate_tol[sub50_axes]):
                                acc_us = dt_cand
                                continue
                elif idx_s < steps and dt_cand <= 60000 and _int(d_cand.max()) <= 1:
                    if dt_cand < 60000 and _int(d_cand.max()) == 0:
                        acc_us = dt_cand
                        continue
                keep.append(idx_s)
                acc_us = 0
                last_t = targets[idx_s]
            if _len(keep) >= 3 and _len(keep) < steps + 1:
                t_m = t[keep].copy()
                q_m = q[keep]
                targ_m = targets[keep]
                us_m = _rint(_diff(t_m) * 1000000.0).astype(_int64)
                if _len(us_m) >= 3 and not need_sub50_coalesce:
                    us_smooth = us_m.copy()
                    for _sm_it in _range(12):
                        changed_us = False
                        for _k_u in _range(1, _len(us_smooth)):
                            u_a = _int(us_smooth[_k_u - 1])
                            u_b = _int(us_smooth[_k_u])
                            if _max(u_a, u_b) > 1.35 * _min(u_a, u_b):
                                u_sum = u_a + u_b
                                u_half1 = ((u_sum // 2) // 10) * 10
                                u_half2 = u_sum - u_half1
                                if 2000 <= u_half1 <= 60000 and 2000 <= u_half2 <= 60000:
                                    if u_a < u_b:
                                        us_smooth[_k_u - 1] = _min(u_half1, u_half2)
                                        us_smooth[_k_u] = _max(u_half1, u_half2)
                                    else:
                                        us_smooth[_k_u - 1] = _max(u_half1, u_half2)
                                        us_smooth[_k_u] = _min(u_half1, u_half2)
                                    changed_us = True
                        if not changed_us:
                            break
                    inv_us_sm = 1000000.0 / us_smooth[:, None]
                    r_sm = _diff(targ_m, axis=0) * inv_us_sm
                    al_sm = accel_limits[None, :] * (us_smooth[:, None] * 1e-6) + inv_us_sm + 1e-9
                    dr_sm = _diff(r_sm, axis=0) if _len(r_sm) > 1 else r_sm[:0]
                    if (
                        not _any(_abs(r_sm) > rate_tol_2d)
                        and not _any(_abs(r_sm[0]) > al_sm[0])
                        and not _any(_abs(r_sm[-1]) > al_sm[-1])
                        and (_len(dr_sm) == 0 or not _any(_abs(dr_sm) > al_sm[1:]))
                    ):
                        us_m = us_smooth
                        t_m[1:] = t_m[0] + np.cumsum(us_m, dtype=_f64) * 1e-6
                if _bool((us_m >= 2000).all() and (us_m <= 60000).all() and (us_m % 10 == 0).all()):
                    inv_us_m = 1000000.0 / us_m[:, None]
                    r_m = _diff(targ_m, axis=0) * inv_us_m
                    al_m = accel_limits[None, :] * (us_m[:, None] * 1e-6) + inv_us_m + 1e-9
                    dr_m = _diff(r_m, axis=0) if _len(r_m) > 1 else r_m[:0]
                    if (
                        not _any(_abs(r_m) > rate_tol_2d)
                        and not _any(_abs(r_m[0]) > al_m[0])
                        and not _any(_abs(r_m[-1]) > al_m[-1])
                        and (_len(dr_m) == 0 or not _any(_abs(dr_m) > al_m[1:]))
                    ):
                        q0_l, q1_l, q2_l, q3_l, q4_l, q5_l = q_m.T.tolist()
                        points = _list(_zip(t_m.tolist(), q0_l, q1_l, q2_l, q3_l, q4_l, q5_l))
                        s0_l, s1_l, s2_l, s3_l, s4_l, s5_l = targ_m[1:].T.tolist()
                        segments = _list(_zip((_int(u) for u in us_m.tolist()), _zip(s0_l, s1_l, s2_l, s3_l, s4_l, s5_l)))
                        return points, segments
        if need_sub50_coalesce:
            duration = _max((steps + 1) * dt_grid, duration * grow)
            continue
        q0_l, q1_l, q2_l, q3_l, q4_l, q5_l = q.T.tolist()
        points = _list(_zip(t.tolist(), q0_l, q1_l, q2_l, q3_l, q4_l, q5_l))
        s0_l, s1_l, s2_l, s3_l, s4_l, s5_l = targets[1:].T.tolist()
        segments = _list(_zip(_repeat(interval_us, steps), _zip(s0_l, s1_l, s2_l, s3_l, s4_l, s5_l)))
        return points, segments
    raise ValueError('Không tìm được lịch chạy tay trong giới hạn')
