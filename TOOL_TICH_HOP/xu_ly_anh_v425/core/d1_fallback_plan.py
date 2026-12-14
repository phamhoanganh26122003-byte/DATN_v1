"""Audited math-only v2_1 reference fallback (2026-12-05).

Selected scalar planner/profile formulas; no GUI, COM, serial or legacy import.
This is a frozen offline reference, not physical robot calibration.
"""
import bisect
import math
import numpy as np
LoiNhap = ValueError
Q_NHA = np.array([0.,90.,0.,0.,-90.,0.])
def offline_firmware_info():
    """Thông số tham chiếu từ sketch trong dự án; COM sẽ xác nhận lại trước khi chạy."""
    return {"spr": 400.0, "ti": np.array([18, 70, 100, 33, 21, 1], dtype=float),
            "vmax": 4000.0, "amax": 1200.0, "fmax": 10000.0, "synth_pps": 300.0, "eventstream": True,
            "maxseg": 64.0, "tick": 20000.0, "home": np.zeros(6, dtype=np.int64),
            "stream": True, "timing": True, "moveplan": True, "linkstop": True, "subpulse":256, "homed": False}

def travel_minimum(delta, vmax, amax):
    d = abs(float(delta))
    if d == 0:
        return 0.0
    if d <= vmax * vmax / amax:
        return 2 * math.sqrt(d / amax)
    return d / vmax + vmax / amax

class D1Profile:
    """The unrounded LSPB pieces in firmware datManh(), with lech_ms=0 and NQ=1."""
    def __init__(self, points, ticks, blend, tick_hz):
        self.starts, self.pieces = [], []
        self.initial = [float(x) for x in points[0]]
        self.final = [float(x) for x in points[-1]]
        n = len(ticks)
        velocity = [[(points[i+1][j]-points[i][j])*tick_hz/ticks[i] for j in range(6)] for i in range(n)]
        clock = 0.0

        def add(duration_ticks, origin, initial_velocity, acceleration):
            nonlocal clock
            if duration_ticks <= 0:
                return
            duration = duration_ticks/tick_hz
            self.starts.append(clock)
            self.pieces.append((duration, list(origin), list(initial_velocity), list(acceleration)))
            clock += duration

        w0 = blend[0]/tick_hz
        if blend[0]:
            add(blend[0], self.initial, [0.0]*6, [v/(2*w0) for v in velocity[0]])
        for i, segment_ticks in enumerate(ticks):
            base = [float(x) for x in points[i]]
            v = velocity[i]
            previous = velocity[i-1] if i else [0.0]*6
            following = velocity[i+1] if i+1 < n else [0.0]*6
            w_left, w_right = blend[i]/tick_hz, blend[i+1]/tick_hz
            if blend[i]:
                enter = [base[j] + blend[i]*(v[j]-previous[j])/(4*tick_hz) for j in range(6)]
                add(blend[i], enter, [(previous[j]+v[j])/2 for j in range(6)],
                    [(v[j]-previous[j])/(2*w_left) for j in range(6)])
            constant = [base[j] + v[j]*w_left for j in range(6)]
            add(segment_ticks-blend[i]-blend[i+1], constant, v, [0.0]*6)
            if blend[i+1]:
                exit_origin = [base[j] + v[j]*(segment_ticks/tick_hz-w_right) for j in range(6)]
                add(blend[i+1], exit_origin, v, [(following[j]-v[j])/(2*w_right) for j in range(6)])
        if blend[-1]:
            last_v = velocity[-1]
            w_last = blend[-1]/tick_hz
            tail_origin = [self.final[j] - w_last*last_v[j]/4 for j in range(6)]
            add(blend[-1], tail_origin, [v/2 for v in last_v], [-v/(2*w_last) for v in last_v])
        self.duration = clock

    def sample(self, elapsed):
        if elapsed <= 0 or not self.pieces:
            return self.initial[:], [0.0]*6, [0.0]*6
        if elapsed >= self.duration:
            return self.final[:], [0.0]*6, [0.0]*6
        index = bisect.bisect_right(self.starts, elapsed)-1
        duration, origin, velocity, acceleration = self.pieces[index]
        tau = min(duration, elapsed-self.starts[index])
        return ([origin[j]+velocity[j]*tau+.5*acceleration[j]*tau*tau for j in range(6)],
                [velocity[j]+acceleration[j]*tau for j in range(6)], acceleration[:])

def plan_auto_cycle(q_d1, info, start=None, durations=None):
    """C2 spline through control knots; stream a subpulse LSPB approximation.

    d/d2 have two control points. Internal samples are pulse scheduling data,
    independent of the number of Cartesian input points. d1 knots are uniform
    in time. Limits are checked on the actual quantized firmware profile.
    """
    try:
        from scipy.interpolate import make_interp_spline
    except ImportError as e:
        raise LoiNhap('Cần cài scipy vào Python đang chạy chương trình: python -m pip install scipy') from e
    q = np.asarray(q_d1, dtype=float)
    initial = np.asarray(Q_NHA if start is None else start, dtype=float)
    home = np.asarray(Q_NHA, dtype=float)
    scale = info['spr']*np.asarray(info['ti'])/360
    knots = np.vstack((initial, q, home))
    pulse_knots = (knots-Q_NHA)*scale+info['home']
    vp, ap = min(info['vmax'], info['fmax']), info['amax']
    n1 = len(q)-1
    minimum = np.array([.05, max(1,n1)*.01, .05])
    if durations is None:
        d = np.abs(np.diff(pulse_knots, axis=0))
        td = max(travel_minimum(x,vp,ap) for x in d[0])
        t2 = max(travel_minimum(x,vp,ap) for x in d[-1])
        dt = max(.01, float(np.max(d[1:-1]/vp)) if n1 else .01)
        if n1 > 1:
            dt = max(dt, math.sqrt(float(np.max(np.abs(np.diff(pulse_knots[1:-1],n=2,axis=0))))/ap))
        times = np.maximum(minimum, [td,dt*max(1,n1),t2])
    else:
        times = np.array([float(durations[k]) for k in ('d','d1','d2')])
        if not np.all(np.isfinite(times)) or np.any(times < minimum):
            raise LoiNhap('T nhập quá ngắn hoặc không hữu hạn; tăng T hoặc chọn tự động')

    def build(T, enforce_cpu=True):
        # Fill each segment completely with its two acceleration halves.
        # Leaving even a 1-tick cruise gap creates artificial thin zero-A spikes.
        block_ticks = max(2, round(.02*info['tick']))
        total_target = round(T.sum()*info['tick'])
        count = max(2, total_target//block_ticks)
        last_ticks = round((total_target-(count-1)*block_ticks)/2)
        if last_ticks <= block_ticks//2 and count > 2:
            count -= 1
            last_ticks = round((total_target-(count-1)*block_ticks)/2)
        if count > 30000 or total_target > 39000000:
            raise LoiNhap(f"Time-scaled plan requires {count} segments / {total_target/info['tick']:.3f}s; protocol limit is 30000 segments / {39000000/info['tick']:.0f}s. CPU budget={info.get('synth_pps', math.inf)} pulses/s.")
        ticks = np.full(count,block_ticks,dtype=np.int64); ticks[-1] = last_ticks
        blend = np.empty(count+1,dtype=np.int64); blend[0] = block_ticks//2
        for j in range(count):
            blend[j+1] = ticks[j]-blend[j]
        if blend.min() < 0:
            raise LoiNhap('T quá ngắn cho vùng nối')
        content = T.copy()
        content[0] -= blend[0]/info['tick']
        content[2] -= blend[-1]/info['tick']
        knot_times = np.r_[0., content[0]+np.linspace(0,content[1],len(q)), content.sum()]
        # A one-point return-home path has no d1 interval.
        if not n1:
            knot_times = np.array([0.,content.sum()])
        spline_points = pulse_knots if n1 else np.vstack((pulse_knots[0],pulse_knots[-1]))
        boundary = [(1,np.zeros(6)),(2,np.zeros(6))]
        total_ticks = int(ticks.sum())
        if count > 30000 or total_ticks > 39000000:
            raise LoiNhap('Kế hoạch vượt giới hạn truyền; tăng bước d1 hoặc giảm phạm vi đường')
        clock = np.r_[0,np.cumsum(ticks)]
        knot_times *= (total_ticks/info['tick'])/content.sum()
        spline = make_interp_spline(knot_times, spline_points, k=5, axis=0, bc_type=(boundary,boundary))
        if ticks.min() < 1 or ticks.max() > 65535:
            raise LoiNhap('Khoảng tick kế hoạch không hợp lệ')
        quantum = 256
        units = np.rint(spline(clock/info['tick'])*quantum).astype(np.int64)
        units[0] = np.rint(pulse_knots[0]).astype(np.int64)*quantum
        units[-1] = np.rint(pulse_knots[-1]).astype(np.int64)*quantum
        delta = np.diff(units,axis=0)
        if np.max(np.abs(delta)) > 32000:
            raise LoiNhap('Độ dời gói vượt giới hạn 16 bit')
        velocity = delta/quantum/(ticks[:,None]/info['tick'])
        changes = np.abs(np.diff(np.vstack((np.zeros(6),velocity,np.zeros(6))),axis=0))
        acc = changes/np.maximum(2*blend[:,None]/info['tick'],1e-12)
        ratios = np.ones(3)
        limits = [0.,content[0],content[0]+content[1],content.sum()+.0001]
        ct = clock/info['tick']
        for j in range(3):
            vm = (ct[:-1] >= limits[j]-.021)&(ct[:-1] <= limits[j+1]+.021)
            am = (ct >= limits[j]-.021)&(ct <= limits[j+1]+.021)
            ratios[j] = max(np.max(np.abs(velocity[vm]))/vp if vm.any() else 0,
                            math.sqrt(np.max(acc[am])/ap) if am.any() else 0)
        # CPU budget is separate from driver V/A and electrical pulse limits.
        # Blend velocity is a convex interpolation, so segment endpoint sums
        # bound the sum of absolute axis speeds throughout each blend.
        synthesis_limit = (math.inf if info.get('eventstream') else float(info.get('synth_pps', math.inf)))
        if synthesis_limit <= 0 or math.isnan(synthesis_limit):
            raise LoiNhap('Invalid aggregate pulse-generation limit')
        aggregate = np.sum(np.abs(velocity), axis=1)
        for j in range(3):
            vm = (ct[:-1] >= limits[j]-.021)&(ct[:-1] <= limits[j+1]+.021)
            if enforce_cpu and vm.any():
                ratios[j] = max(ratios[j], float(np.max(aggregate[vm]))/synthesis_limit)
        phase_times = [content[0]+blend[0]/info['tick'],content[1],content[2]+blend[-1]/info['tick']]
        plan = dict(pts=units/quantum,ticks=ticks,delta=delta,blend=blend,q=knots,
                    counts=(2,len(q),2),phase_times=phase_times,d1_dt=content[1]/max(1,n1),
                    duration=(sum(ticks)+blend[0]+blend[-1])/info['tick'],
                    vmax=np.max(np.abs(velocity),axis=0),amax=np.max(acc,axis=0),quantum=quantum,eventstream=bool(info.get('eventstream')),synth_pps_peak=float(np.max(aggregate)),synth_pps_limit=synthesis_limit,
                    interpolation='quintic spline, zero endpoint V/A; firmware subpulse LSPB approximation')
        return plan, ratios

    for _ in range(60):
        plan, ratios = build(times, enforce_cpu=durations is not None)
        if ratios.max() <= 1+1e-9:
            break
        if durations is not None:
            raise LoiNhap('T nhập vượt V/A sau lượng tử xung; tăng T hoặc chọn tự động')
        times *= np.where(ratios > 1, ratios*1.04, 1.)
    else:
        raise LoiNhap('Chưa tìm được nhịp V/A khả thi cho đường này')
    if durations is None:
        # Coordinate search changes each phase separately; a difficult d1 must
        # not stretch the entire approach/return by the same factor.
        for j in range(3):
            lo, hi = minimum[j], times[j]
            for _ in range(9):
                trial = times.copy(); trial[j] = (lo+hi)/2
                candidate, ratios = build(trial, enforce_cpu=False)
                if ratios.max() <= 1+1e-9:
                    hi = trial[j]; plan = candidate; times = trial
                else:
                    lo = trial[j]
    if durations is None:
        # CPU limits must not independently stretch spline phases: changing
        # their relative durations can amplify boundary overshoot indefinitely.
        # Uniform dilation preserves the continuous spline shape and reduces
        # all pulse velocities by the same factor (A scales quadratically).
        plan, ratios = build(times)
        for _ in range(12):
            factor = float(ratios.max())
            if factor <= 1 + 1e-9:
                break
            times *= factor * 1.04
            plan, ratios = build(times)
        else:
            raise LoiNhap('Cannot converge within the pulse-generation budget')
    return plan
