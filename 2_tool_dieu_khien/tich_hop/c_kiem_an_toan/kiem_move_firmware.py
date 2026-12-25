"""Bộ kiểm tra chuỗi lệnh MOVE giả lập đúng luật firmware STM32.

Áp dụng chính xác logic trong `2_tool_dieu_khien/firmware/ENCODER/Core/Src/main.c`
(dòng 517-521 và dòng 2166-2205) dùng phép chia nguyên:
- dt_us phải nằm trong [2000, 60000] µs và là bội số của TICK_US = 10 µs -> reason = 3
- max_d = (STEP_LIMIT_HZ * us) // 1_000_000; nếu |target - prev_target| > max_d -> reason = 5
- rate_mag = (d * 1_000_000) // us (0 nếu d == 0), gắn dấu của (target - prev_target)
- allowance = (ACCEL_LIMIT_HZ_S * us) // 1_000_000 + (1_000_000 // us)
- |new_rate - prev_rate| > allowance -> reason = 7 (với prev_rate = 0 ở đầu chuỗi)
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

AXES: int = 6
TICK_US: int = 10
DT_MIN_US: int = 2000
DT_MAX_US: int = 60000
STEP_LIMIT_HZ: int = 50000
ACCEL_LIMIT_HZ_S: int = 20000
INT32_MIN: int = -(1 << 31)
INT32_MAX: int = (1 << 31) - 1

REASON_PAYLOAD: int = 1
REASON_BAD_DT: int = 3
REASON_STEP_RATE: int = 5
REASON_ACCEL_JUMP: int = 7


@dataclass(frozen=True)
class LoiMove:
    """Một lỗi phát hiện khi kiểm tra chuỗi MOVE theo luật firmware."""

    index: int
    reason: int
    axis: Optional[int]
    us: int
    chi_tiet: str


@dataclass
class KetQuaKiemMove:
    """Kết quả kiểm tra toàn bộ chuỗi MOVE."""

    ok: bool
    so_doan: int
    so_loi: int
    loi_dau_tien: Optional[LoiMove] = None
    cac_loi: List[LoiMove] = field(default_factory=list)
    tong_thoi_gian_s: float = 0.0
    max_rate_hz: int = 0
    max_rate_ratio: float = 0.0
    max_delta_rate_ratio: float = 0.0
    max_rate_truc: int = 0
    max_rate_truc_hz: Tuple[int, ...] = (0, 0, 0, 0, 0, 0)
    max_delta_rate_truc_ratio: Tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    final_rates_hz: Tuple[int, ...] = (0, 0, 0, 0, 0, 0)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "ok": bool(self.ok),
            "so_doan": int(self.so_doan),
            "so_loi": int(self.so_loi),
            "loi_dau_tien": None
            if self.loi_dau_tien is None
            else {
                "index": int(self.loi_dau_tien.index),
                "reason": int(self.loi_dau_tien.reason),
                "axis": self.loi_dau_tien.axis,
                "us": int(self.loi_dau_tien.us),
                "chi_tiet": self.loi_dau_tien.chi_tiet,
            },
            "tong_thoi_gian_s": float(self.tong_thoi_gian_s),
            "max_rate_hz": int(self.max_rate_hz),
            "max_rate_ratio": float(self.max_rate_ratio),
            "max_delta_rate_ratio": float(self.max_delta_rate_ratio),
            "max_rate_truc": int(self.max_rate_truc),
            "max_rate_truc_hz": [int(x) for x in self.max_rate_truc_hz],
            "final_rates_hz": [int(x) for x in self.final_rates_hz],
        }


def _chuan_hoa_gioi_han_6_truc(val: int | Sequence[int], ten: str) -> Tuple[int, ...]:
    if isinstance(val, (int, np.integer)):
        iv = int(val)
        if iv <= 0:
            raise ValueError(f"{ten} phải > 0, nhận {iv}")
        return (iv,) * AXES
    seq = [int(x) for x in val]
    if len(seq) != AXES or any(x <= 0 for x in seq):
        raise ValueError(f"{ten} phải gồm đúng 6 số nguyên > 0, nhận {seq}")
    return tuple(seq)


def kiem_tra_chuoi_move(
    segments: Iterable[Tuple[int, Sequence[int]]],
    *,
    target_ban_dau: Sequence[int] = (0, 0, 0, 0, 0, 0),
    step_limit_hz: int | Sequence[int] = STEP_LIMIT_HZ,
    accel_limit_hz_s: int | Sequence[int] = ACCEL_LIMIT_HZ_S,
    kiem_tra_dung_cuoi: bool = False,
    gioi_han_so_loi: int = 50,
) -> KetQuaKiemMove:
    """Kiểm tra chuỗi MOVE `(dt_us, target_6_truc)` theo đúng luật `main.c` dòng 2166-2205.

    Tham số:
    - `segments`: iterable các phần tử `(us, target)` với `us` là số nguyên µs và `target` là 6 int32 STEP.
    - `target_ban_dau`: vị trí STEP ban đầu trước đoạn 0 (mặc định gốc 0; với quỹ đạo points thì là `targets[0]`).
    - `step_limit_hz`: mặc định `50000` (STEP_LIMIT_HZ của firmware); có thể truyền 6 giá trị để kiểm thêm mức PC.
    - `accel_limit_hz_s`: mặc định `20000` (ACCEL_LIMIT_HZ_S của firmware); có thể truyền 6 giá trị để kiểm thêm mức PC.
    - `kiem_tra_dung_cuoi`: nếu True, kiểm thêm bước dừng cuối `|rate_cuoi| <= allowance_cuoi` (giống PC `to_segments`).
    - `gioi_han_so_loi`: số lỗi tối đa lưu trong `cac_loi` (vẫn đếm đủ `so_loi`).
    """
    step_lim = _chuan_hoa_gioi_han_6_truc(step_limit_hz, "step_limit_hz")
    acc_lim = _chuan_hoa_gioi_han_6_truc(accel_limit_hz_s, "accel_limit_hz_s")

    init_t = [int(x) for x in target_ban_dau]
    if len(init_t) != AXES:
        raise ValueError(f"target_ban_dau phải có 6 trục, nhận {len(init_t)}")
    for i, v in enumerate(init_t):
        if v < INT32_MIN or v > INT32_MAX:
            raise ValueError(f"target_ban_dau trục J{i + 1} ngoài int32: {v}")

    prev_target = list(init_t)
    planned_rate = [0] * AXES

    cac_loi: List[LoiMove] = []
    so_loi = 0
    so_doan = 0
    tong_us = 0
    last_us = DT_MIN_US

    max_rate_truc_hz = [0] * AXES
    max_rate_ratio = 0.0
    max_delta_rate_ratio = 0.0
    max_delta_rate_truc_ratio = [0.0] * AXES

    def _ghi_loi(idx: int, reason: int, axis: Optional[int], us_val: int, msg: str) -> None:
        nonlocal so_loi
        so_loi += 1
        if len(cac_loi) < gioi_han_so_loi:
            cac_loi.append(LoiMove(index=idx, reason=reason, axis=axis, us=us_val, chi_tiet=msg))

    seg_list = list(segments) if not isinstance(segments, (list, tuple)) else segments
    if len(seg_list) >= 32:
        try:
            us_arr = np.array([int(s[0]) for s in seg_list], dtype=np.int64)
            tgts_arr = np.array([s[1] for s in seg_list], dtype=np.int64)
            if (
                tgts_arr.ndim == 2
                and tgts_arr.shape == (len(seg_list), AXES)
                and np.all((us_arr >= DT_MIN_US) & (us_arr <= DT_MAX_US) & ((us_arr % TICK_US) == 0))
                and np.all((tgts_arr >= INT32_MIN) & (tgts_arr <= INT32_MAX))
            ):
                all_tgts = np.vstack([np.asarray(init_t, dtype=np.int64)[None, :], tgts_arr])
                signed_d = np.diff(all_tgts, axis=0)
                d = np.abs(signed_d)
                us_col = us_arr[:, None]
                step_a = np.asarray(step_lim, dtype=np.int64)[None, :]
                acc_a = np.asarray(acc_lim, dtype=np.int64)[None, :]
                max_d = (step_a * us_col) // 1_000_000
                if not np.any(d > max_d):
                    allowance = (acc_a * us_col) // 1_000_000 + (1_000_000 // us_col)
                    rate_mag = (d * 1_000_000) // us_col
                    new_rate = np.where(signed_d < 0, -rate_mag, rate_mag)
                    prev_rate = np.vstack([np.zeros((1, AXES), dtype=np.int64), new_rate[:-1]])
                    change = np.abs(new_rate - prev_rate)
                    if not np.any(change > allowance):
                        end_ok = True
                        if kiem_tra_dung_cuoi:
                            last_us_v = int(us_arr[-1])
                            allow_end = (acc_a[0] * last_us_v) // 1_000_000 + (1_000_000 // last_us_v)
                            end_ok = not np.any(np.abs(new_rate[-1]) > allow_end)
                        if end_ok:
                            max_rate_truc_hz_np = np.max(rate_mag, axis=0)
                            r_ratios = rate_mag / step_a.astype(np.float64)
                            dr_ratios = change / np.maximum(allowance, 1).astype(np.float64)
                            max_rate_truc_hz_l = [int(x) for x in max_rate_truc_hz_np.tolist()]
                            max_rate_hz_v = max(max_rate_truc_hz_l)
                            max_rate_truc_v = (max_rate_truc_hz_l.index(max_rate_hz_v) + 1) if max_rate_hz_v > 0 else 0
                            return KetQuaKiemMove(
                                ok=True,
                                so_doan=len(seg_list),
                                so_loi=0,
                                loi_dau_tien=None,
                                cac_loi=[],
                                tong_thoi_gian_s=int(us_arr.sum()) * 1e-6,
                                max_rate_hz=max_rate_hz_v,
                                max_rate_ratio=float(np.max(r_ratios)),
                                max_delta_rate_ratio=float(np.max(dr_ratios)),
                                max_rate_truc=max_rate_truc_v,
                                max_rate_truc_hz=tuple(max_rate_truc_hz_l),
                                max_delta_rate_truc_ratio=tuple(float(x) for x in np.max(dr_ratios, axis=0).tolist()),
                                final_rates_hz=tuple(int(x) for x in new_rate[-1].tolist()),
                            )
        except (TypeError, ValueError):
            pass

    for idx, seg in enumerate(seg_list):
        so_doan += 1
        us_raw, tgt_raw = seg
        us = int(us_raw)

        # main.c:2167 -> reason = 3
        if us < DT_MIN_US or us > DT_MAX_US or (us % TICK_US) != 0:
            _ghi_loi(
                idx,
                REASON_BAD_DT,
                None,
                us,
                f"dt_us={us} ngoài [{DT_MIN_US}, {DT_MAX_US}] hoặc không là bội {TICK_US} µs",
            )
            continue

        if len(tgt_raw) != AXES:
            _ghi_loi(idx, REASON_PAYLOAD, None, us, f"target phải có {AXES} trục, nhận {len(tgt_raw)}")
            continue

        tgt = [int(x) for x in tgt_raw]
        ngoai_int32 = False
        for i, v in enumerate(tgt):
            if v < INT32_MIN or v > INT32_MAX:
                _ghi_loi(idx, REASON_PAYLOAD, i + 1, us, f"J{i + 1} target={v} ngoài phạm vi int32")
                ngoai_int32 = True
                break
        if ngoai_int32:
            continue

        last_us = us
        tong_us += us
        new_rate = [0] * AXES
        doan_loi = False

        # main.c:2169-2205 (chia nguyên hệt uint64_t/uint32_t trên STM32)
        for i in range(AXES):
            max_d = (step_lim[i] * us) // 1_000_000
            allowance = (acc_lim[i] * us) // 1_000_000 + (1_000_000 // us)

            signed_d = tgt[i] - prev_target[i]
            d = -signed_d if signed_d < 0 else signed_d

            if d > max_d:
                _ghi_loi(
                    idx,
                    REASON_STEP_RATE,
                    i + 1,
                    us,
                    f"J{i + 1}: |Δstep|={d} > max_d={max_d} (step_limit={step_lim[i]} Hz, dt={us} µs)",
                )
                doan_loi = True
                break

            rate_mag = (d * 1_000_000) // us if d > 0 else 0
            new_rate[i] = -rate_mag if signed_d < 0 else rate_mag

            change = new_rate[i] - planned_rate[i]
            if change < 0:
                change = -change

            if rate_mag > max_rate_truc_hz[i]:
                max_rate_truc_hz[i] = rate_mag
            r_ratio = rate_mag / float(step_lim[i])
            if r_ratio > max_rate_ratio:
                max_rate_ratio = r_ratio
            dr_ratio = change / float(max(allowance, 1))
            if dr_ratio > max_delta_rate_truc_ratio[i]:
                max_delta_rate_truc_ratio[i] = dr_ratio
            if dr_ratio > max_delta_rate_ratio:
                max_delta_rate_ratio = dr_ratio

            if change > allowance:
                _ghi_loi(
                    idx,
                    REASON_ACCEL_JUMP,
                    i + 1,
                    us,
                    f"J{i + 1}: |Δrate|={change} > allowance={allowance} "
                    f"(prev={planned_rate[i]}, new={new_rate[i]}, acc={acc_lim[i]} Hz/s, dt={us} µs)",
                )
                doan_loi = True
                break

        # Theo main.c:2206-2222: chỉ cập nhật target/planned_rate khi MOVE được chấp nhận
        if not doan_loi:
            prev_target = tgt
            planned_rate = new_rate

    if kiem_tra_dung_cuoi and so_doan > 0:
        for i in range(AXES):
            allowance_end = (acc_lim[i] * last_us) // 1_000_000 + (1_000_000 // last_us)
            end_mag = abs(planned_rate[i])
            if end_mag > allowance_end:
                _ghi_loi(
                    so_doan - 1,
                    REASON_ACCEL_JUMP,
                    i + 1,
                    last_us,
                    f"J{i + 1}: tốc độ dừng cuối |rate|={end_mag} > allowance={allowance_end} (dt={last_us} µs)",
                )

    max_rate_hz = max(max_rate_truc_hz) if max_rate_truc_hz else 0
    max_rate_truc = (max_rate_truc_hz.index(max_rate_hz) + 1) if max_rate_hz > 0 else 0

    return KetQuaKiemMove(
        ok=(so_loi == 0),
        so_doan=so_doan,
        so_loi=so_loi,
        loi_dau_tien=cac_loi[0] if cac_loi else None,
        cac_loi=cac_loi,
        tong_thoi_gian_s=tong_us * 1e-6,
        max_rate_hz=max_rate_hz,
        max_rate_ratio=max_rate_ratio,
        max_delta_rate_ratio=max_delta_rate_ratio,
        max_rate_truc=max_rate_truc,
        max_rate_truc_hz=tuple(max_rate_truc_hz),
        max_delta_rate_truc_ratio=tuple(max_delta_rate_truc_ratio),
        final_rates_hz=tuple(planned_rate),
    )


def chuyen_points_sang_move(
    points: np.ndarray,
    scales: Sequence[float],
    *,
    q_min_deg: Optional[Sequence[float]] = None,
    q_max_deg: Optional[Sequence[float]] = None,
) -> Tuple[Tuple[int, ...], List[Tuple[int, Tuple[int, ...]]]]:
    """Chuyển mảng points (N, 7) gồm [t_s, q1..q6_deg] sang `(target_ban_dau, segments)` như PC `to_segments`."""
    pts = np.asarray(points, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 7 or len(pts) < 2:
        raise ValueError(f"points phải có dạng (N>=2, 7), nhận {pts.shape}")
    if not np.all(np.isfinite(pts)):
        raise ValueError("points chứa giá trị NaN hoặc Inf")

    q = pts[:, 1:7]
    if q_min_deg is not None and q_max_deg is not None:
        q = np.clip(q, np.asarray(q_min_deg, dtype=np.float64), np.asarray(q_max_deg, dtype=np.float64))

    sc = np.asarray(scales, dtype=np.float64)
    if sc.shape != (AXES,):
        raise ValueError(f"scales phải có 6 phần tử, nhận {sc.shape}")

    targets_f = np.rint(q * sc[None, :])
    targets = targets_f.astype(np.int64)
    intervals = np.rint(np.diff(pts[:, 0]) * 1_000_000.0).astype(np.int64)

    target_ban_dau = tuple(targets[0].tolist())
    segments: List[Tuple[int, Tuple[int, ...]]] = [
        (us_v, tuple(row)) for us_v, row in zip(intervals.tolist(), targets[1:].tolist())
    ]
    return target_ban_dau, segments


def kiem_tra_points_firmware(
    points: np.ndarray,
    scales: Sequence[float],
    *,
    q_min_deg: Optional[Sequence[float]] = None,
    q_max_deg: Optional[Sequence[float]] = None,
    step_limit_hz: int | Sequence[int] = STEP_LIMIT_HZ,
    accel_limit_hz_s: int | Sequence[int] = ACCEL_LIMIT_HZ_S,
    kiem_tra_dung_cuoi: bool = False,
    gioi_han_so_loi: int = 50,
) -> KetQuaKiemMove:
    """Chuyển `points` (N, 7) sang MOVE và kiểm tra trực tiếp theo luật firmware."""
    t0, segs = chuyen_points_sang_move(points, scales, q_min_deg=q_min_deg, q_max_deg=q_max_deg)
    return kiem_tra_chuoi_move(
        segs,
        target_ban_dau=t0,
        step_limit_hz=step_limit_hz,
        accel_limit_hz_s=accel_limit_hz_s,
        kiem_tra_dung_cuoi=kiem_tra_dung_cuoi,
        gioi_han_so_loi=gioi_han_so_loi,
    )


def kiem_tra_move_oracle_c(
    points: np.ndarray,
    segments: Sequence[Tuple[int, Sequence[int]]],
    *,
    scales: Sequence[float],
    nguon_datn: str = "v461",
) -> Dict[str, Any]:
    """Kiểm chuỗi MOVE qua oracle C (`v461_oracle.dll` cho v461 hoặc `move_oracle.dll` cho datn_v1)."""
    import ctypes
    from ..b_lap_lich.pvt_q46 import _get_v461_oracle_dll

    if len(points) == 0 or len(segments) == 0:
        return {"available": False, "so_loi": 0, "loi_dau_tien_idx": None, "first_reason": 0, "ok": True}

    sc = np.asarray(scales, dtype=np.float64)
    init_t = np.rint(points[0, 1:7] * sc).astype(np.int32)
    us_arr = np.array([int(us) for us, _ in segments], dtype=np.uint32)
    tgt_arr = np.array([list(tgt) for _, tgt in segments], dtype=np.int32)

    if str(nguon_datn).strip().lower() == "v461":
        dll = _get_v461_oracle_dll()
        if dll is None:
            return {"available": False, "so_loi": 0, "loi_dau_tien_idx": None, "first_reason": 0, "ok": True}
        first_idx = ctypes.c_int32(-1)
        first_reason = ctypes.c_int32(0)
        errs = int(
            dll.v461_move_oracle_batch(
                int(len(segments)),
                us_arr.ctypes.data_as(ctypes.POINTER(ctypes.c_uint32)),
                init_t.ctypes.data_as(ctypes.POINTER(ctypes.c_int32)),
                tgt_arr.ctypes.data_as(ctypes.POINTER(ctypes.c_int32)),
                ctypes.byref(first_idx),
                ctypes.byref(first_reason),
            )
        )
        return {
            "available": True,
            "oracle": "v461_oracle.dll",
            "so_loi": int(errs),
            "loi_dau_tien_idx": None if first_idx.value < 0 else int(first_idx.value),
            "first_reason": int(first_reason.value),
            "ok": bool(errs == 0),
        }

    # Nguồn cũ datn_v1 -> move_oracle.dll
    from pathlib import Path
    legacy_dll = Path(__file__).resolve().parents[2] / "ket_qua" / "codex_tang_toc_20261215" / "move_oracle.dll"
    if not legacy_dll.is_file():
        return {"available": False, "so_loi": 0, "loi_dau_tien_idx": None, "first_reason": 0, "ok": True}
    try:
        dll_leg = ctypes.CDLL(str(legacy_dll))
    except OSError:  # C31: máy khác hệ điều hành / kiến trúc
        return {"available": False, "so_loi": 0, "loi_dau_tien_idx": None, "first_reason": 0, "ok": True}
    ptr = ctypes.POINTER(ctypes.c_int32)
    dll_leg.move_oracle.argtypes = [ctypes.c_uint32, ptr, ptr, ptr, ctypes.c_int, ptr]
    dll_leg.move_oracle.restype = ctypes.c_int
    base = init_t.copy()
    rates = np.zeros(6, dtype=np.int32)
    out = np.zeros(6, dtype=np.int32)
    errs = 0
    first_bad: Optional[int] = None
    first_reason_leg = 0
    for idx in range(len(segments)):
        r = int(
            dll_leg.move_oracle(
                int(us_arr[idx]),
                base.ctypes.data_as(ptr),
                rates.ctypes.data_as(ptr),
                tgt_arr[idx].ctypes.data_as(ptr),
                1 if idx > 0 else 0,
                out.ctypes.data_as(ptr),
            )
        )
        if r != 0:
            errs += 1
            if first_bad is None:
                first_bad = int(idx)
                first_reason_leg = r
        base = tgt_arr[idx]
        rates[:] = out
    return {
        "available": True,
        "oracle": "move_oracle.dll",
        "so_loi": int(errs),
        "loi_dau_tien_idx": first_bad,
        "first_reason": int(first_reason_leg),
        "ok": bool(errs == 0),
    }
