"""Đoạn chuyển HOME ↔ chữ và đổi quỹ đạo khớp sang lệnh PVT Q46.

Một đoạn PVT là đa thức bậc 3 theo thời gian, khớp vị trí và vận tốc ở hai đầu. STM32 cộng dồn sai phân mỗi slot 2,5 µs:
vel, acc, jrk là sai phân tiến bậc 1, 2, 3 của đa thức đó, dạng số nguyên nhân 2^46."""
import math

import numpy as np

from .thong_so_robot import Q_MAX_DO, Q_MIN_DO

MOTOR_STEP_PULSES_PER_REV = 4000.0
PLANNING_ACCEL_LIMIT = 20000
_CAN_V461 = "Bộ lập lịch này cần thư mục nguon_v461 (không kèm repo). Hãy chọn bộ lập lịch 'Êm, chống giật'."


def _quintic_transition(start, target, scales, max_rate, max_accel, interval_us=20000, **_):
    """Đường s = 10u³ − 15u⁴ + 6u⁵: đứng yên ở hai đầu, tốc độ đỉnh 1,875·D/T, gia tốc đỉnh 5,774·D/T²."""
    a, b = np.asarray(start, float), np.asarray(target, float); D = np.abs(b - a) * np.asarray(scales, float); h = interval_us * 1e-6
    v, g = np.broadcast_to(np.asarray(max_rate, float), 6), np.broadcast_to(np.asarray(max_accel, float), 6)
    T = max(float(np.max(1.875 * D / v)), float(np.max(np.sqrt(10 / math.sqrt(3) * D / g))), 2 * h); n = int(math.ceil(T / h - 1e-9))
    u = np.arange(n + 1) / n; s = u ** 3 * (10 - 15 * u + 6 * u * u); q = a + s[:, None] * (b - a); q[-1] = b
    P = np.column_stack([np.arange(n + 1) * h, q])
    return [tuple(r) for r in P], to_segments(P, scales)


def to_segments(points, steps_per_degree, max_rate=None, max_accel=None, **_):
    P = np.asarray(points, float); buoc = np.diff(np.rint(P[:, 1:7] * np.asarray(steps_per_degree, float)), axis=0).astype(int)
    return [(int(round(dt * 1e6)), tuple(int(v) for v in d)) for dt, d in zip(np.diff(P[:, 0]), buoc)]


def _check_firmware_caps(rate_limits, accel_limits, **_):
    if np.max(rate_limits) > 50000 or np.max(accel_limits) > PLANNING_ACCEL_LIMIT:
        raise ValueError("Lệnh MOVE của firmware chỉ nhận tới 50 000 xung/s và 20 000 xung/s²")


def preflight_check_batch(points, steps_per_degree, max_rate=50000, max_accel=20000, **_):
    """Kiểm thời gian tăng dần, giới hạn khớp, tốc độ, gia tốc trước khi đổi sang lệnh."""
    P = np.asarray(points, float); q = P[:, 1:7]; dt = np.diff(P[:, 0]); loi = []
    if not np.isfinite(P).all() or (dt <= 0).any():
        return {"is_valid": False, "errors": ["Quỹ đạo có số không hợp lệ hoặc thời gian không tăng"], "max_rate_seen": 0.0, "max_accel_seen": 0.0, "total_points": len(P)}
    for j in range(6):
        if q[:, j].min() < Q_MIN_DO[j] - 1e-6 or q[:, j].max() > Q_MAX_DO[j] + 1e-6:
            loi.append(f"J{j + 1} vượt giới hạn [{Q_MIN_DO[j]:g}, {Q_MAX_DO[j]:g}]°")
    v = np.diff(q * np.asarray(steps_per_degree, float), axis=0) / dt[:, None]; vd = np.vstack([np.zeros(6), v, np.zeros(6)])
    td = np.concatenate([dt[:1], (dt[1:] + dt[:-1]) / 2, dt[-1:]]); a = np.diff(vd, axis=0) / td[:, None]
    for ten, x, gh in (("tốc độ", v, max_rate), ("gia tốc", a, max_accel)):
        for j in np.flatnonzero(np.abs(x).max(axis=0) > np.broadcast_to(np.asarray(gh, float), 6) * 1.01 + 1):
            loi.append(f"J{j + 1} vượt giới hạn {ten}: {np.abs(x[:, j]).max():.0f}")
    return {"is_valid": not loi, "errors": loi, "max_rate_seen": float(np.abs(v).max()), "max_accel_seen": float(np.abs(a).max()), "total_points": len(P)}


class _DoanPvt(list):
    """Danh sách (slot, dp, v0, v1); `_pvt_raw` giữ cùng dữ liệu dạng mảng."""


def to_pvt_segments(points, steps_per_degree, *, dt_s=None, max_rate=200000.0, slot_us=2.5, vel_scale=0.16, rest_endpoints=True, **_):
    """Mỗi điểm quỹ đạo là một nút. Vận tốc nút = sai phân trung tâm, chặn để đoạn cong không vượt ra ngoài hai nút."""
    P = np.asarray(points, float); x = P[:, 1:7] * np.asarray(steps_per_degree, float); moc = np.rint((P[:, 0] - P[0, 0]) * 1e6 / slot_us).astype(np.int64)
    dt = np.diff(moc); h = dt[:, None] * slot_us * 1e-6; d = np.diff(x, axis=0) / h; dp = np.diff(np.rint(x).astype(np.int64), axis=0)
    v = np.zeros_like(x); v[1:-1] = (x[2:] - x[:-2]) / (h[1:] + h[:-1])
    chan = 3 * np.minimum(np.abs(d[1:]), np.abs(d[:-1])) * (d[1:] * d[:-1] > 0)
    v[1:-1] = np.clip(v[1:-1], -chan, chan)
    if not rest_endpoints:
        v[0], v[-1] = d[0], d[-1]
    v = np.clip(v, -np.asarray(max_rate, float), np.asarray(max_rate, float)); r = np.clip(np.rint(v * vel_scale), -32000, 32000).astype(np.int64)
    dung = dp == 0; v0, v1 = np.where(dung, 0, r[:-1]), np.where(dung, 0, r[1:])
    ra = _DoanPvt((int(a), tuple(map(int, b)), tuple(map(int, c)), tuple(map(int, e))) for a, b, c, e in zip(dt, dp, v0, v1))
    ra._pvt_raw = (dt, dp, v0, v1, vel_scale)
    return ra


def precompute_q46_segments(doan, *, as_arrays=True, max_rate=None, max_accel=None, slot_us=2.5, vel_scale=0.16):
    """Đổi (slot, dp, v0, v1) sang sai phân Q46. Nhận danh sách từ `to_pvt_segments`, hoặc mảng 19 cột (v0, v1 tính bằng xung/s)."""
    if isinstance(doan, np.ndarray):
        M = doan.astype(float); n, dp = np.rint(M[:, 0]).astype(np.int64), np.rint(M[:, 1:7]).astype(np.int64)
        v0r, v1r = (np.rint(M[:, k:k + 6] * vel_scale).astype(np.int64) for k in (7, 13))
    else:
        n, dp, v0r, v1r = (np.array(c, dtype=np.int64) for c in zip(*[(s[0], s[1], s[2], s[3]) for s in doan]))
    slot_hz = 1e6 / slot_us; N = n[:, None]; Nf = N.astype(float); h = Nf / slot_hz; mot = float(1 << 46)
    v0, v1 = v0r / vel_scale, v1r / vel_scale; tb = dp / h
    b, c = (3 * tb - 2 * v0 - v1) / slot_hz / Nf, (v0 + v1 - 2 * tb) / slot_hz / Nf ** 2     # x(t) = v0·t + b·t² + c·t³, t tính bằng slot
    jrk, acc = np.rint(6 * c * mot).astype(np.int64), np.rint((2 * b + 6 * c) * mot).astype(np.int64)
    c2, c3 = N * (N - 1) // 2, N * (N - 1) * (N - 2) // 6
    with np.errstate(over="ignore"):
        con = dp * (1 << 46) - c2 * acc - c3 * jrk                                             # vel nhận phần còn lại: tổng xung luôn đúng dp
    vel = np.floor_divide(con + N // 2, N)
    a0, a1 = (6 * tb - 4 * v0 - 2 * v1) / h, (-6 * tb + 2 * v0 + 4 * v1) / h
    with np.errstate(divide="ignore", invalid="ignore"):
        u = np.where(np.abs(a1 - a0) > 1e-9, -a0 / (a1 - a0), -1.0)
    giua = np.where((u > 0) & (u < 1), v0 + h * (a0 * u + (a1 - a0) * u * u / 2), 0.0); dinh = np.maximum.reduce([np.abs(v0), np.abs(v1), np.abs(giua)])
    nhanh = np.full(len(n), 65535.0)
    if max_rate is not None and max_accel is not None:                                          # chạy nhanh thêm bao nhiêu phần nghìn vẫn trong giới hạn
        with np.errstate(divide="ignore"):
            nhanh = 1000 * np.minimum((np.asarray(max_rate, float) / dinh).min(axis=1), np.sqrt((np.asarray(max_accel, float) / np.maximum(np.abs(a0), np.abs(a1))).min(axis=1)))
    tach = lambda z: ((z & 0xFFFFFFFF).astype(np.uint32), (z >> 32).astype(np.int16))
    vua = (np.abs(dp) <= 32767) & (np.abs(vel) < 1 << 47) & (np.abs(acc) < 1 << 47) & (np.abs(jrk) < 1 << 31)
    (vl, vh), (al, ah) = tach(vel), tach(acc)
    return {"count": len(n), "dt_slots": n, "safe_feed_permille": np.clip(np.floor(nhanh), 0, 65535).astype(np.uint16), "dp": dp, "v0_raw": v0r, "v1_raw": v1r,
            "vel_q46": vel, "acc_q46": acc, "jrk_q46": jrk, "vel_lo": vl, "vel_hi": vh, "acc_lo": al, "acc_hi": ah, "peak_hz": dinh, "fits_q46_wire": vua.all(axis=1)}


def fit_timing(*_, **__):
    raise NotImplementedError(_CAN_V461)


excel_cycle = fit_timing
