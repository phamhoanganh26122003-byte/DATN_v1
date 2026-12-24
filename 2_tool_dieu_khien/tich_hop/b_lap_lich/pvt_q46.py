"""Bộ lập lịch, đóng gói & kiểm chứng PVT Q46 (0x2A) theo firmware v461.

Tuân thủ chính xác `2_tool_dieu_khien/nguon_v461/`:
- `python/modules/trajectory.py`: `to_pvt_segments`, `precompute_q46_segments`
- `python/modules/protocol.py`: `pack_pvt_q46_frames` (124 B payload + 8 B framing = 132 B)
- `firmware/Core/Src/main.c` dòng 4160-4276: `pvt_prepare_q46_segment`
- Kiểm tra thêm KẸP GIA TỐC AN TOÀN Ở PC (vì firmware KHÔNG tự kiểm gia tốc PVT!),
  kiểm 0 trôi xung, hàng đợi QUEUE_CAP=64, băng thông UART và oracle C `v461_oracle.dll`.
"""
from __future__ import annotations

import ctypes
from pathlib import Path
import threading
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from ..dung_chung.nguon_dong_hoc import (
    TOOL_ROOT,
    V461_PVT_FW_CAP_HZ,
    lay_thong_so_nguon,
    nap_modules_nguon,
)

PVT_SLOT_US: float = 2.5
PVT_SLOT_HZ: float = 400000.0
PVT_VEL_SCALE: float = 0.16
PVT_Q46_ONE: float = float(1 << 46)
PVT_Q46_FRAME_BYTES: int = 8 + 124  # 132 B
V461_ORACLE_DLL_PATH: Path = TOOL_ROOT / "ket_qua" / "host_build" / "v461_oracle.dll"

_V461_ORACLE_LOCK = threading.RLock()
_V461_ORACLE_DLL: Optional[Any] = None


def _get_v461_oracle_dll() -> Optional[Any]:
    """Nạp lười `v461_oracle.dll` (cả MOVE 4000 xung/vòng lẫn PVT Q46)."""
    global _V461_ORACLE_DLL
    if _V461_ORACLE_DLL is not None:
        return _V461_ORACLE_DLL
    with _V461_ORACLE_LOCK:
        if _V461_ORACLE_DLL is not None:
            return _V461_ORACLE_DLL
        if not V461_ORACLE_DLL_PATH.is_file():
            return None
        try:
            dll = ctypes.CDLL(str(V461_ORACLE_DLL_PATH))
        except OSError:  # C31: máy khác hệ điều hành / kiến trúc -> không dùng oracle C
            return None
        p_i32 = ctypes.POINTER(ctypes.c_int32)
        p_u32 = ctypes.POINTER(ctypes.c_uint32)
        p_u8 = ctypes.POINTER(ctypes.c_uint8)

        dll.v461_move_oracle.argtypes = [ctypes.c_uint32, p_i32, p_i32, p_i32, ctypes.c_int, p_i32]
        dll.v461_move_oracle.restype = ctypes.c_int

        dll.v461_move_oracle_batch.argtypes = [ctypes.c_int, p_u32, p_i32, p_i32, p_i32, p_i32]
        dll.v461_move_oracle_batch.restype = ctypes.c_int

        dll.v461_pvt_prepare_q46_segment.argtypes = [p_u8, p_u32, p_u32, p_i32, p_i32]
        dll.v461_pvt_prepare_q46_segment.restype = ctypes.c_int

        dll.v461_pvt_q46_oracle_batch.argtypes = [ctypes.c_int, p_u8, p_i32, p_i32, p_u32]
        dll.v461_pvt_q46_oracle_batch.restype = ctypes.c_int

        _V461_ORACLE_DLL = dll
        return _V461_ORACLE_DLL


def kiem_tra_pvt_q46_bang_python(
    q46_dict: Dict[str, Any],
    *,
    safe_step_rate_hz: Sequence[float],
    safe_step_accel_hz_s: Sequence[float],
    pvt_fw_cap_hz: Sequence[float] = V461_PVT_FW_CAP_HZ,
) -> Dict[str, Any]:
    """Kiểm toàn bộ điều kiện `pvt_prepare_q46_segment` (main.c:4160-4276) + kẹp tốc độ/gia tốc an toàn PC."""
    m = int(q46_dict.get("count", 0))
    if m <= 0:
        return {
            "ok": False,
            "fw_py_loi": 1,
            "fw_first_reason": 3,
            "pc_rate_loi": 0,
            "pc_accel_loi": 0,
            "max_rate_ratio": 0.0,
            "max_accel_ratio": 0.0,
            "issues": ["Chuỗi PVT Q46 rỗng (0 đoạn)."],
        }

    dt_slots = np.asarray(q46_dict["dt_slots"], dtype=np.int64)
    dp = np.asarray(q46_dict["dp"], dtype=np.int64)
    v0_raw = np.asarray(q46_dict["v0_raw"], dtype=np.int64)
    v1_raw = np.asarray(q46_dict["v1_raw"], dtype=np.int64)
    vel_q46 = np.asarray(q46_dict["vel_q46"], dtype=np.int64)
    acc_q46 = np.asarray(q46_dict["acc_q46"], dtype=np.int64)
    jrk_q46 = np.asarray(q46_dict["jrk_q46"], dtype=np.int64)
    fits_wire = np.asarray(q46_dict["fits_q46_wire"], dtype=bool)
    peak_hz = np.asarray(q46_dict["peak_hz"], dtype=np.float64)

    issues: List[str] = []
    fw_err_cnt = 0
    first_bad_idx: Optional[int] = None
    first_bad_reason: int = 0

    def _mark_fw_err(idx_mask: np.ndarray, reason: int, msg: str) -> None:
        nonlocal fw_err_cnt, first_bad_idx, first_bad_reason
        bad_idx = np.flatnonzero(idx_mask)
        if len(bad_idx) > 0:
            fw_err_cnt += int(len(bad_idx))
            k0 = int(bad_idx[0])
            if first_bad_idx is None or k0 < first_bad_idx:
                first_bad_idx = k0
                first_bad_reason = int(reason)
            issues.append(f"{msg} (đầu tiên tại đoạn #{k0}, mã={reason})")

    # 1. Kiểm dt_slots trong [800, 24000]
    _mark_fw_err((dt_slots < 800) | (dt_slots > 24000), 3, "dt_slots ngoài [800, 24000]")

    # 2. Kiểm giới hạn dây Q46 (int16 dp, int48 vel/acc, int32 jrk)
    _mark_fw_err(~fits_wire, 5, "Dữ liệu PVT vượt phạm vi mã hóa dây Q46")

    # 3. Kiểm main.c:4205-4223 (abs_dp, v1_raw, abs_acc, sigma_err)
    fw_caps = np.asarray(pvt_fw_cap_hz, dtype=np.float64).reshape(1, 6)
    max_v1_raw = np.array([[32160, 32160, 32160, 8040, 8040, 8040]], dtype=np.int64)
    zero_seg = (dp == 0) & (v1_raw == 0) & (vel_q46 == 0) & (acc_q46 == 0) & (jrk_q46 == 0)

    bad_dp_rate = (~zero_seg) & ((np.abs(dp) * 400000) > (fw_caps.astype(np.int64) * dt_slots[:, None]))
    bad_v1_raw = (~zero_seg) & (np.abs(v1_raw) > max_v1_raw)
    bad_acc_44 = (~zero_seg) & (np.abs(acc_q46) > (1 << 44))

    n_u64 = dt_slots[:, None].astype(np.uint64)
    c2_sig = (n_u64 * (n_u64 - np.uint64(1))) >> np.uint64(1)
    c3_sig = (n_u64 * (n_u64 - np.uint64(1)) * (n_u64 - np.uint64(2))) // np.uint64(6)
    sig_u = n_u64 * vel_q46.view(np.uint64) + c2_sig * acc_q46.view(np.uint64) + c3_sig * jrk_q46.view(np.uint64)
    sig_err = (sig_u - (dp.view(np.uint64) << np.uint64(46))).view(np.int64)
    bad_sig = (~zero_seg) & (np.abs(sig_err) > dt_slots[:, None])

    _mark_fw_err(
        np.any(bad_dp_rate | bad_v1_raw | bad_acc_44 | bad_sig, axis=1),
        5,
        "Vi phạm kiểm tra dp / v1_raw / acc_q46 / sai phân sigma của pvt_prepare_q46_segment",
    )

    # 4. Kiểm 9 điểm octile (main.c:4226-4234) & đạo hàm biên phải (main.c:4236-4240)
    max_vq46_axis = np.array(
        [[((1 << 46) * 201) // 400] * 3 + [((1 << 46) * 202) // 1600] * 3],
        dtype=np.uint64,
    )
    vk_end = np.zeros_like(vel_q46)
    bad_oct = np.zeros_like(zero_seg)
    for oct_idx in range(9):
        if oct_idx == 8:
            ks = (dt_slots - 1)[:, None].astype(np.uint64)
        else:
            ks = ((dt_slots[:, None].astype(np.uint64) * np.uint64(oct_idx)) >> np.uint64(3))
        c2k = (ks * np.where(ks >= 1, ks - np.uint64(1), np.uint64(0))) >> np.uint64(1)
        vk = (vel_q46.view(np.uint64) + ks * acc_q46.view(np.uint64) + c2k * jrk_q46.view(np.uint64)).view(np.int64)
        avk = np.abs(vk).astype(np.uint64)
        bad_oct |= (~zero_seg) & (avk > max_vq46_axis)
        if oct_idx == 8:
            vk_end = vk
    _mark_fw_err(np.any(bad_oct, axis=1), 5, "Vận tốc octile vượt ngưỡng max_vq46_axis")

    m1_u64 = (dt_slots - 1)[:, None].astype(np.uint64)
    end_corr = ((acc_q46.view(np.uint64) + m1_u64 * jrk_q46.view(np.uint64)).view(np.int64)) >> 1
    v1_est = vk_end + end_corr
    # Kiểm với Python big-int ở vài mẫu hoặc int64 chia bớt 2^1 để tránh tràn 64-bit:
    # 125 * v1_est <= 125 * 0.51 * 2^46 < 64 * 2^46 = 2^52 << 2^62 (không tràn int64)
    v1_err_scaled = 125 * v1_est - (v1_raw << 37)
    bad_v1_est = (~zero_seg) & (np.abs(v1_err_scaled) > (250 << 37))
    _mark_fw_err(np.any(bad_v1_est, axis=1), 5, "Đạo hàm biên phải v1_est lệch > 2 raw LSB")

    # 5. KẸP AN TOÀN PHÍA PC (bắt buộc vì FW không kiểm gia tốc PVT và không biết giới hạn từng khớp 45V)
    safe_v_eff = np.minimum(
        np.asarray(safe_step_rate_hz, dtype=np.float64),
        np.asarray(pvt_fw_cap_hz, dtype=np.float64),
    ).reshape(1, 6)
    safe_a_eff = np.asarray(safe_step_accel_hz_s, dtype=np.float64).reshape(1, 6)

    v_axis_peak = np.max(peak_hz, axis=0)
    rate_ratios = v_axis_peak / np.maximum(safe_v_eff.ravel(), 1e-9)
    max_rate_ratio = float(np.max(rate_ratios))
    bad_pc_rate = peak_hz > (safe_v_eff * 1.002 + 1.0)
    pc_rate_loi = int(np.sum(np.any(bad_pc_rate, axis=1)))
    if pc_rate_loi > 0:
        issues.append(f"Tốc độ PVT đỉnh vượt giới hạn an toàn từng khớp ở {pc_rate_loi} đoạn (ratio={max_rate_ratio:.4f})")

    # Gia tốc tức thời thực của DMA Q17.46 (bậc tuyến tính trên [0, N-1]):
    # a_slots[0] = acc_q46 / 2^46, a_slots[N-1] = (acc_q46 + (N-1)*jrk_q46) / 2^46
    scale_acc_q46_to_hz_s = (PVT_SLOT_HZ * PVT_SLOT_HZ) / PVT_Q46_ONE
    a0_hz_s = acc_q46.astype(np.float64) * scale_acc_q46_to_hz_s
    a1_hz_s = (acc_q46 + (dt_slots - 1)[:, None] * jrk_q46).astype(np.float64) * scale_acc_q46_to_hz_s

    # Gia tốc Hermite liên tục (kiểm chéo)
    dt_s_arr = (dt_slots.astype(np.float64) / PVT_SLOT_HZ)[:, None]
    v0_hz = v0_raw.astype(np.float64) / PVT_VEL_SCALE
    v1_hz = v1_raw.astype(np.float64) / PVT_VEL_SCALE
    v_avg = dp.astype(np.float64) / np.maximum(dt_s_arr, 1e-9)
    a_c0 = (6.0 * v_avg - 4.0 * v0_hz - 2.0 * v1_hz) / np.maximum(dt_s_arr, 1e-9)
    a_c1 = (-6.0 * v_avg + 2.0 * v0_hz + 4.0 * v1_hz) / np.maximum(dt_s_arr, 1e-9)

    a_seg_peak = np.maximum.reduce([np.abs(a0_hz_s), np.abs(a1_hz_s), np.abs(a_c0), np.abs(a_c1)])
    accel_axis_peak = np.max(a_seg_peak, axis=0)
    accel_ratios = accel_axis_peak / np.maximum(safe_a_eff.ravel(), 1e-9)
    max_accel_ratio = float(np.max(accel_ratios))

    # Dung sai lượng tử bước 1/dt^2 chỉ cho tối đa 0.5% + 100 step/s2, không nới ngưỡng an toàn thực
    bad_pc_accel = a_seg_peak > (safe_a_eff * 1.005 + 100.0)
    pc_accel_loi = int(np.sum(np.any(bad_pc_accel, axis=1)))
    if pc_accel_loi > 0:
        bad_ax = int(np.argmax(accel_ratios)) + 1
        issues.append(
            f"Gia tốc PVT vượt giới hạn an toàn PC tại {pc_accel_loi} đoạn "
            f"(đỉnh J{bad_ax}={accel_axis_peak[bad_ax-1]:.0f} > {safe_a_eff[0, bad_ax-1]:.0f} step/s², "
            f"tỷ lệ={max_accel_ratio:.4f})"
        )

    return {
        "ok": bool(fw_err_cnt == 0 and pc_rate_loi == 0 and pc_accel_loi == 0),
        "fw_py_loi": int(fw_err_cnt),
        "fw_first_bad_idx": first_bad_idx,
        "fw_first_reason": int(first_bad_reason),
        "pc_rate_loi": int(pc_rate_loi),
        "pc_accel_loi": int(pc_accel_loi),
        "max_rate_ratio": round(max_rate_ratio, 4),
        "max_accel_ratio": round(max_accel_ratio, 4),
        "peak_rate_hz_truc": [round(float(x), 1) for x in v_axis_peak],
        "peak_accel_hz_s_truc": [round(float(x), 1) for x in accel_axis_peak],
        "issues": issues,
    }


def kiem_tra_pvt_q46_oracle_c(frames: Sequence[bytes]) -> Dict[str, Any]:
    """Chạy `v461_oracle.dll:v461_pvt_q46_oracle_batch` lên payload 124 B trích từ các khung 0x2A."""
    dll = _get_v461_oracle_dll()
    n = len(frames)
    if dll is None or n == 0:
        return {"available": False, "so_loi": 0, "first_bad_idx": -1, "first_reason": 0, "min_safe_feed_permille": 1000, "ok": True}
    payload_buf = np.empty((n, 124), dtype=np.uint8)
    for k, fr in enumerate(frames):
        if len(fr) != PVT_Q46_FRAME_BYTES:
            return {
                "available": True,
                "so_loi": 1,
                "first_bad_idx": int(k),
                "first_reason": 1,
                "min_safe_feed_permille": 0,
                "ok": False,
            }
        payload_buf[k] = np.frombuffer(fr, dtype=np.uint8, count=124, offset=6)
    first_idx = ctypes.c_int32(-1)
    first_reason = ctypes.c_int32(0)
    min_sf_q24 = ctypes.c_uint32(0)
    err_cnt = int(
        dll.v461_pvt_q46_oracle_batch(
            int(n),
            payload_buf.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8)),
            ctypes.byref(first_idx),
            ctypes.byref(first_reason),
            ctypes.byref(min_sf_q24),
        )
    )
    min_sf_pm = round(float(min_sf_q24.value) * 1000.0 / float(1 << 24), 1) if min_sf_q24.value > 0 else 0.0
    return {
        "available": True,
        "so_loi": int(err_cnt),
        "first_bad_idx": int(first_idx.value),
        "first_reason": int(first_reason.value),
        "min_safe_feed_permille": float(min_sf_pm),
        "ok": bool(err_cnt == 0),
    }


def _kiem_hinh_hoc_cung_s_pvt_q46(
    points_planned: np.ndarray,
    q46_dict: Dict[str, Any],
    *,
    scales: np.ndarray,
    fk_fn: Any,
    orig_xyz_mm: Optional[np.ndarray],
    orig_but_xuong: Optional[np.ndarray],
    but_xuong_planned: Optional[np.ndarray] = None,
    phase_points: Tuple[int, int, int],
    n_sub: int = 3,
    tol_dz_mm: float = 0.020,
    tol_dxy_mm: float = 0.050,
) -> Dict[str, Any]:
    """Đánh giá sai lệch |dZ| và |dXY| trên chính đa thức Hermite Q17.46 các đoạn bút xuống pha viết d2."""
    if orig_xyz_mm is None or orig_but_xuong is None or len(orig_xyz_mm) < 2:
        return {"available": False, "ok": True, "max_dz_s_mm": 0.0, "max_dxy_s_mm": 0.0}

    n1, n2, _ = (int(phase_points[0]), int(phase_points[1]), int(phase_points[2]))
    m = int(q46_dict.get("count", 0))
    if n2 < 2 or m <= 0:
        return {"available": False, "ok": True, "max_dz_s_mm": 0.0, "max_dxy_s_mm": 0.0}

    dt_slots = np.asarray(q46_dict["dt_slots"], dtype=np.float64)
    dt_s = dt_slots / PVT_SLOT_HZ
    dp = np.asarray(q46_dict["dp"], dtype=np.float64)
    v0_hz = np.asarray(q46_dict["v0_raw"], dtype=np.float64) / PVT_VEL_SCALE
    v1_hz = np.asarray(q46_dict["v1_raw"], dtype=np.float64) / PVT_VEL_SCALE

    p0_steps = np.rint(points_planned[0, 1:7] * scales).astype(np.float64)
    knots_steps = np.vstack([p0_steps[None, :], p0_steps[None, :] + np.cumsum(dp, axis=0)])

    i_start = max(0, n1 - 1)
    i_end_seg = min(m, n1 + n2 - 2)
    if i_end_seg <= i_start:
        return {"available": False, "ok": True, "max_dz_s_mm": 0.0, "max_dxy_s_mm": 0.0}

    idx_segs = np.arange(i_start, i_end_seg, dtype=np.int64)
    pd_plan_arr = None
    if but_xuong_planned is not None and len(but_xuong_planned) == len(points_planned) and len(but_xuong_planned) > i_end_seg:
        pd_plan_arr = np.asarray(but_xuong_planned, dtype=bool)
        seg_mask = pd_plan_arr[idx_segs] & pd_plan_arr[idx_segs + 1]
        if not np.any(seg_mask):
            return {"available": True, "ok": True, "max_dz_s_mm": 0.0, "max_dxy_s_mm": 0.0}
        idx_segs_eval = idx_segs[seg_mask]
    else:
        idx_segs_eval = idx_segs

    # Vector hóa đánh giá mẫu Hermite tại u = 0, 1/n_sub, ..., 1 trên các đoạn chọn lọc
    us = np.linspace(0.0, 1.0, int(n_sub) + 1, dtype=np.float64)
    h01 = (-2.0 * (us**3) + 3.0 * (us**2))[None, :, None]
    h10 = ((us**3) - 2.0 * (us**2) + us)[None, :, None]
    h11 = ((us**3) - (us**2))[None, :, None]
    pk0 = knots_steps[idx_segs_eval][:, None, :]
    dpk = dp[idx_segs_eval][:, None, :]
    hk = dt_s[idx_segs_eval][:, None, None]
    vk0 = v0_hz[idx_segs_eval][:, None, :]
    vk1 = v1_hz[idx_segs_eval][:, None, :]
    pts_steps = (pk0 + h01 * dpk + (h10 * vk0 + h11 * vk1) * hk).reshape(-1, 6)
    q_eval_deg = pts_steps / scales[None, :]

    n_eval = len(q_eval_deg)
    xyz_plan = np.empty((n_eval, 3), dtype=np.float64)
    for st in range(0, n_eval, 8192):
        en = min(n_eval, st + 8192)
        xyz_plan[st:en] = fk_fn(np.radians(q_eval_deg[st:en]))

    bad_seg_indices: List[int] = []
    if pd_plan_arr is not None:
        # Đối chiếu trực tiếp đa thức Hermite Q17.46 (đã lượng tử xung/vận tốc) với dây cung khớp
        # tuyến tính của `points_planned` trên cùng các đoạn bút xuống (tránh phình chiều dài bậc thang).
        qk0 = points_planned[idx_segs_eval, 1:7][:, None, :]
        qk1 = points_planned[idx_segs_eval + 1, 1:7][:, None, :]
        u_lin = us[None, :, None]
        q_chord_deg = ((1.0 - u_lin) * qk0 + u_lin * qk1).reshape(-1, 6)
        xyz_chord = np.empty((n_eval, 3), dtype=np.float64)
        for st in range(0, n_eval, 8192):
            en = min(n_eval, st + 8192)
            xyz_chord[st:en] = fk_fn(np.radians(q_chord_deg[st:en]))
        diff = xyz_plan - xyz_chord
        diff_seg = diff.reshape(len(idx_segs_eval), len(us), 3)
        dz_seg = np.max(np.abs(diff_seg[:, :, 2]), axis=1)
        dxy_seg = np.max(np.hypot(diff_seg[:, :, 0], diff_seg[:, :, 1]), axis=1)
        bad_mask = (dz_seg > tol_dz_mm + 1e-9) | (dxy_seg > tol_dxy_mm + 1e-9)
        if np.any(bad_mask):
            bad_seg_indices = [int(x) for x in idx_segs_eval[bad_mask]]
        max_dz = float(np.max(dz_seg)) if len(dz_seg) else 0.0
        max_dxy = float(np.max(dxy_seg)) if len(dxy_seg) else 0.0
    else:
        d_orig = np.linalg.norm(np.diff(orig_xyz_mm, axis=0), axis=1)
        s_orig = np.concatenate(([0.0], np.cumsum(d_orig)))
        s_total_orig = float(s_orig[-1])
        d_plan = np.linalg.norm(np.diff(xyz_plan, axis=0), axis=1)
        s_plan = np.concatenate(([0.0], np.cumsum(d_plan)))
        s_total_plan = float(s_plan[-1])
        if s_total_orig <= 1e-9 or s_total_plan <= 1e-9:
            return {"available": False, "ok": True, "max_dz_s_mm": 0.0, "max_dxy_s_mm": 0.0}
        u_orig = s_orig / s_total_orig
        u_plan = s_plan / s_total_plan
        u_grid = np.linspace(0.0, 1.0, max(len(orig_xyz_mm), len(xyz_plan), 256))
        ref_interp = np.column_stack([np.interp(u_grid, u_orig, orig_xyz_mm[:, j]) for j in range(3)])
        plan_interp = np.column_stack([np.interp(u_grid, u_plan, xyz_plan[:, j]) for j in range(3)])
        pd_grid = np.interp(u_grid, u_orig, np.asarray(orig_but_xuong, dtype=np.float64)) > 0.999
        if not np.any(pd_grid):
            return {"available": True, "ok": True, "max_dz_s_mm": 0.0, "max_dxy_s_mm": 0.0}
        diff_xyz = plan_interp[pd_grid] - ref_interp[pd_grid]
        max_dz = float(np.max(np.abs(diff_xyz[:, 2])))
        max_dxy = float(np.max(np.hypot(diff_xyz[:, 0], diff_xyz[:, 1])))

    return {
        "available": True,
        "ok": bool((max_dz <= tol_dz_mm + 1e-9) and (max_dxy <= tol_dxy_mm + 1e-9)),
        "max_dz_s_mm": round(max_dz, 6),
        "max_dxy_s_mm": round(max_dxy, 6),
        "bad_seg_indices": bad_seg_indices,
    }


def chuyen_doi_va_kiem_pvt_q46(
    points: np.ndarray,
    *,
    scales_step_per_deg: Sequence[float],
    safe_step_rate_hz: Sequence[float],
    safe_step_accel_hz_s: Sequence[float],
    fk_fn: Any,
    orig_xyz_mm: Optional[np.ndarray] = None,
    orig_but_xuong: Optional[np.ndarray] = None,
    but_xuong_planned: Optional[np.ndarray] = None,
    phase_points: Optional[Tuple[int, int, int]] = None,
    nguon_datn: str = "v461",
    baudrate: int = 460800,
    pvt_fw_cap_hz: Sequence[float] = V461_PVT_FW_CAP_HZ,
    queue_cap: int = 64,
    dt_target_s: Optional[float] = None,
) -> Dict[str, Any]:
    """Chuyển `points (t, q1..q6)` sang PVT Q46 (0x2A), đóng gói khung và kiểm toàn bộ cổng."""
    mods = nap_modules_nguon(nguon_datn)
    traj = mods["trajectory"]
    proto = mods["protocol"]
    scales = np.asarray(scales_step_per_deg, dtype=np.float64).reshape(6)
    pts = np.asarray(points, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 7 or len(pts) < 2:
        raise ValueError(f"points phải có shape (N>=2, 7), nhận {pts.shape}")

    if dt_target_s is not None:
        dt_grid_s = float(dt_target_s)
    else:
        dts = np.diff(pts[:, 0])
        dt_med = float(np.median(dts))
        # Chuẩn hóa về bội 2.5 µs (tối thiểu 2 ms, tối đa 60 ms)
        slots_med = max(800, min(24000, int(round(dt_med * 1_000_000.0 / PVT_SLOT_US))))
        dt_grid_s = slots_med * (PVT_SLOT_US * 1e-6)

    eff_max_rate = np.minimum(
        np.asarray(safe_step_rate_hz, dtype=np.float64),
        np.asarray(pvt_fw_cap_hz, dtype=np.float64),
    )

    pvt_segs = traj.to_pvt_segments(
        pts,
        scales,
        dt_s=dt_grid_s,
        max_rate=eff_max_rate,
        slot_us=PVT_SLOT_US,
        vel_scale=PVT_VEL_SCALE,
        rest_endpoints=True,
    )

    # Kẹp vận tốc nút (v0_raw, v1_raw) theo từng đoạn về gần v_avg nếu độ cong Hermite
    # làm đỉnh gia tốc đoạn a(0)/a(1) vượt safe_step_accel_hz_s (giữ nguyên dp -> 0 trôi xung).
    safe_a_eff = np.asarray(safe_step_accel_hz_s, dtype=np.float64).reshape(1, 6)
    raw_p = getattr(pvt_segs, "_pvt_raw", None)
    if raw_p is not None:
        dt_s0, dp0, v0r0, v1r0, _ = raw_p
        dt_arr_c = np.asarray(dt_s0, dtype=np.int64).copy()
        dp_c = np.asarray(dp0, dtype=np.int64).copy()
        v0_c = np.asarray(v0r0, dtype=np.int64).copy()
        v1_c = np.asarray(v1r0, dtype=np.int64).copy()
        h_seg_s = (dt_arr_c.astype(np.float64) / PVT_SLOT_HZ)[:, None]
        v_avg_c = dp_c.astype(np.float64) / np.maximum(h_seg_s, 1e-9)
        clamped_any = False
        # Lặp tối đa 6 vòng để bảo đảm sau khi lượng tử hóa int(v * 0.16) vẫn không vượt safe_a_eff
        for _clamp_pass in range(6):
            v0_hz_c = v0_c.astype(np.float64) / PVT_VEL_SCALE
            v1_hz_c = v1_c.astype(np.float64) / PVT_VEL_SCALE
            d0_c = v0_hz_c - v_avg_c
            d1_c = v1_hz_c - v_avg_c
            a0_c = (-4.0 * d0_c - 2.0 * d1_c) / np.maximum(h_seg_s, 1e-9)
            a1_c = (2.0 * d0_c + 4.0 * d1_c) / np.maximum(h_seg_s, 1e-9)
            a_pk_c = np.maximum(np.abs(a0_c), np.abs(a1_c))
            over_a = a_pk_c > safe_a_eff
            if not np.any(over_a):
                break
            clamped_any = True
            target_scale = 0.90 if _clamp_pass == 0 else 0.78
            gamma_a = np.where(over_a, np.clip((safe_a_eff * target_scale) / np.maximum(a_pk_c, 1e-9), 0.0, 1.0), 1.0)
            if _clamp_pass >= 4:
                gamma_a = np.where(over_a, 0.0, 1.0)
            v0_new = v_avg_c + gamma_a * d0_c
            v1_new = v_avg_c + gamma_a * d1_c
            v0_c = np.where(dp_c == 0, 0, np.rint(v0_new * PVT_VEL_SCALE).astype(np.int64))
            v1_c = np.where(dp_c == 0, 0, np.rint(v1_new * PVT_VEL_SCALE).astype(np.int64))
            v0_c = np.clip(v0_c, -32000, 32000)
            v1_c = np.clip(v1_c, -32000, 32000)

        if clamped_any:
            # Nạp trực tiếp mảng 19 cột (dt_slots, dp6, v0_phys6, v1_phys6) để precompute_q46_segments tính chuẩn Q17.46
            mat19 = np.empty((len(dt_arr_c), 19), dtype=np.float64)
            mat19[:, 0] = dt_arr_c
            mat19[:, 1:7] = dp_c
            mat19[:, 7:13] = v0_c.astype(np.float64) / PVT_VEL_SCALE
            mat19[:, 13:19] = v1_c.astype(np.float64) / PVT_VEL_SCALE
            pvt_in_for_q46: Any = mat19
        else:
            pvt_in_for_q46 = pvt_segs
    else:
        pvt_in_for_q46 = pvt_segs

    q46_dict = traj.precompute_q46_segments(
        pvt_in_for_q46,
        as_arrays=True,
        max_rate=eff_max_rate,
        max_accel=np.asarray(safe_step_accel_hz_s, dtype=np.float64),
        slot_us=PVT_SLOT_US,
        vel_scale=PVT_VEL_SCALE,
    )
    frames = list(proto.pack_pvt_q46_frames(q46_dict, start_seq=0, as_bytes=False))

    # Kiểm 0 trôi xung
    p0_int = np.rint(pts[0, 1:7] * scales).astype(np.int64)
    pend_int = np.rint(pts[-1, 1:7] * scales).astype(np.int64)
    dp_arr = np.asarray(q46_dict["dp"], dtype=np.int64)
    drift_steps = (p0_int + np.sum(dp_arr, axis=0)) - pend_int
    max_drift = int(np.max(np.abs(drift_steps))) if len(dp_arr) else 0

    py_chk = kiem_tra_pvt_q46_bang_python(
        q46_dict,
        safe_step_rate_hz=safe_step_rate_hz,
        safe_step_accel_hz_s=safe_step_accel_hz_s,
        pvt_fw_cap_hz=pvt_fw_cap_hz,
    )
    orc_chk = kiem_tra_pvt_q46_oracle_c(frames)

    # Băng thông & hàng đợi 64
    dt_slots_arr = np.asarray(q46_dict["dt_slots"], dtype=np.int64)
    min_dt_us = int(round(float(dt_slots_arr.min()) * PVT_SLOT_US)) if len(dt_slots_arr) else 0
    max_hz_seg = 1_000_000.0 / float(max(1, min_dt_us))
    wire_bps = float(baudrate) / 10.0
    tx_bps = max_hz_seg * float(PVT_Q46_FRAME_BYTES)
    rx_bg = 250.0 * 124.0 + 20.0 * 65.0  # telemetry21 + status nền
    rx_bps = max_hz_seg * 8.0 + rx_bg
    tx_pct = 100.0 * tx_bps / wire_bps
    rx_pct = 100.0 * rx_bps / wire_bps

    n_seg = len(frames)
    q_cap = int(queue_cap)
    # Pacing hàng đợi 64 (gửi đến high_watermark = q_cap - 1)
    q_mcu = min(n_seg, max(1, q_cap - 2))
    sent = q_mcu
    underrun = 0
    overflow = 0
    while sent < n_seg:
        q_mcu -= 1
        if q_mcu <= 0 and sent < n_seg:
            underrun += 1
        if q_mcu <= q_cap - 8:
            nb = min(n_seg - sent, (q_cap - 2) - q_mcu)
            q_mcu += nb
            sent += nb
        if q_mcu > q_cap:
            overflow += 1
    bt_ok = bool((min_dt_us >= 2000) and (tx_pct <= 90.0) and (rx_pct <= 90.0) and (underrun == 0) and (overflow == 0))
    bt_info = {
        "ok": bt_ok,
        "baudrate": int(baudrate),
        "queue_cap": int(q_cap),
        "frame_bytes": int(PVT_Q46_FRAME_BYTES),
        "min_dt_us": int(min_dt_us),
        "tx_util_pct": round(tx_pct, 2),
        "rx_util_pct_mode2": round(rx_pct, 2),
        "q64_underrun": int(underrun),
        "q64_overflow": int(overflow),
    }

    # Tính tổng thời gian pha từ dt_slots
    total_s = float(np.sum(dt_slots_arr)) * (PVT_SLOT_US * 1e-6)
    if phase_points is not None:
        pp = (int(phase_points[0]), int(phase_points[1]), int(phase_points[2]))
    else:
        pp = (0, len(pts), 0)

    cung_s_chk = _kiem_hinh_hoc_cung_s_pvt_q46(
        pts,
        q46_dict,
        scales=scales,
        fk_fn=fk_fn,
        orig_xyz_mm=orig_xyz_mm,
        orig_but_xuong=orig_but_xuong,
        but_xuong_planned=but_xuong_planned,
        phase_points=pp,
    )

    # Nếu một vài đoạn Hermite bút xuống vẫn vồng quá |dZ| <= 0,020 / |dXY| <= 0,050 mm,
    # thu hẹp vận tốc biên (v0, v1) của riêng các đoạn vi phạm về gần v_avg (giữ nguyên dp = 0 trôi xung).
    if (not cung_s_chk.get("ok", True)) and cung_s_chk.get("bad_seg_indices"):
        dt_g = np.asarray(q46_dict["dt_slots"], dtype=np.int64).copy()
        dp_g = np.asarray(q46_dict["dp"], dtype=np.int64).copy()
        v0_g = np.asarray(q46_dict["v0_raw"], dtype=np.int64).copy()
        v1_g = np.asarray(q46_dict["v1_raw"], dtype=np.int64).copy()
        h_g = (dt_g.astype(np.float64) / PVT_SLOT_HZ)[:, None]
        v_avg_g = dp_g.astype(np.float64) / np.maximum(h_g, 1e-9)
        for gamma_geom in (0.40, 0.15, 0.0):
            bad_idxs = [int(i) for i in (cung_s_chk.get("bad_seg_indices") or []) if 0 <= int(i) < len(dt_g)]
            if not bad_idxs:
                break
            b_arr = np.asarray(bad_idxs, dtype=np.int64)
            v0_hz_b = v0_g[b_arr].astype(np.float64) / PVT_VEL_SCALE
            v1_hz_b = v1_g[b_arr].astype(np.float64) / PVT_VEL_SCALE
            v0_new_b = v_avg_g[b_arr] + gamma_geom * (v0_hz_b - v_avg_g[b_arr])
            v1_new_b = v_avg_g[b_arr] + gamma_geom * (v1_hz_b - v_avg_g[b_arr])
            v0_g[b_arr] = np.where(dp_g[b_arr] == 0, 0, np.rint(v0_new_b * PVT_VEL_SCALE).astype(np.int64))
            v1_g[b_arr] = np.where(dp_g[b_arr] == 0, 0, np.rint(v1_new_b * PVT_VEL_SCALE).astype(np.int64))
            v0_g[b_arr] = np.clip(v0_g[b_arr], -32000, 32000)
            v1_g[b_arr] = np.clip(v1_g[b_arr], -32000, 32000)

            mat19_g = np.empty((len(dt_g), 19), dtype=np.float64)
            mat19_g[:, 0] = dt_g
            mat19_g[:, 1:7] = dp_g
            mat19_g[:, 7:13] = v0_g.astype(np.float64) / PVT_VEL_SCALE
            mat19_g[:, 13:19] = v1_g.astype(np.float64) / PVT_VEL_SCALE
            q46_dict = traj.precompute_q46_segments(
                mat19_g,
                as_arrays=True,
                max_rate=eff_max_rate,
                max_accel=np.asarray(safe_step_accel_hz_s, dtype=np.float64),
                slot_us=PVT_SLOT_US,
                vel_scale=PVT_VEL_SCALE,
            )
            frames = list(proto.pack_pvt_q46_frames(q46_dict, start_seq=0, as_bytes=False))
            dp_arr = np.asarray(q46_dict["dp"], dtype=np.int64)
            drift_steps = (p0_int + np.sum(dp_arr, axis=0)) - pend_int
            max_drift = int(np.max(np.abs(drift_steps))) if len(dp_arr) else 0
            py_chk = kiem_tra_pvt_q46_bang_python(
                q46_dict,
                safe_step_rate_hz=safe_step_rate_hz,
                safe_step_accel_hz_s=safe_step_accel_hz_s,
                pvt_fw_cap_hz=pvt_fw_cap_hz,
            )
            orc_chk = kiem_tra_pvt_q46_oracle_c(frames)
            cung_s_chk = _kiem_hinh_hoc_cung_s_pvt_q46(
                pts,
                q46_dict,
                scales=scales,
                fk_fn=fk_fn,
                orig_xyz_mm=orig_xyz_mm,
                orig_but_xuong=orig_but_xuong,
                but_xuong_planned=but_xuong_planned,
                phase_points=pp,
            )
            if cung_s_chk.get("ok", True):
                break

    issues: List[str] = list(py_chk.get("issues") or [])
    if not orc_chk.get("ok"):
        issues.append(
            f"Oracle C v461_pvt_q46_oracle_batch phát hiện {orc_chk.get('so_loi')} lỗi "
            f"(đoạn #{orc_chk.get('first_bad_idx')}, mã={orc_chk.get('first_reason')})"
        )
    if max_drift > 0:
        issues.append(f"Trôi xung PVT Q46: max_drift={max_drift} bước (!= 0)")
    if not bt_ok:
        issues.append(
            f"Vượt băng thông/hàng đợi PVT Q46: min_dt={min_dt_us}µs, TX={tx_pct:.1f}%, RX={rx_pct:.1f}%"
        )
    if not cung_s_chk.get("ok", True):
        issues.append(
            f"Sai lệch hình học PVT Q46 theo cung s: |dZ|={cung_s_chk.get('max_dz_s_mm')} mm, "
            f"|dXY|={cung_s_chk.get('max_dxy_s_mm')} mm"
        )

    ok = bool(py_chk.get("ok") and orc_chk.get("ok") and (max_drift == 0) and bt_ok and cung_s_chk.get("ok", True))
    return {
        "ok": ok,
        "kieu_lenh": "PVT_Q46",
        "nguon_datn": nguon_datn,
        "so_doan": int(q46_dict.get("count", 0)),
        "dt_grid_s": float(dt_grid_s),
        "dt_us": int(min_dt_us),
        "tong_thoi_gian_s": float(total_s),
        "max_drift_steps": int(max_drift),
        "q46_dict": q46_dict,
        "frames": frames,
        "kiem_python": py_chk,
        "oracle_c": orc_chk,
        "bang_thong": bt_info,
        "cung_s": cung_s_chk,
        "issues": issues,
    }


__all__ = [
    "PVT_Q46_FRAME_BYTES",
    "PVT_SLOT_HZ",
    "PVT_SLOT_US",
    "PVT_VEL_SCALE",
    "V461_ORACLE_DLL_PATH",
    "chuyen_doi_va_kiem_pvt_q46",
    "kiem_tra_pvt_q46_bang_python",
    "kiem_tra_pvt_q46_oracle_c",
]
