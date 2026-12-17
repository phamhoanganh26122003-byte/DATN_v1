"""Bộ lập lịch KHÔNG giãn đều (TOPP-RA theo cung đường khớp) — Mốc 2b LENH_ANTIGRAVITY_07.

Đặc tính:
- Nằm sau cờ cấu hình `CHO_PHEP_LAP_LICH_KHONG_DEU = False` (mặc định TẮT).
- KHÔNG sửa `giao_dien_dieu_khien_stm32`, KHÔNG sửa `dieu_khien.py` / `app.py` / firmware.
- Giữ NGUYÊN đường đi khớp `Q` (cùng điểm nút, cùng nội suy tuyến tính không gian khớp),
  chỉ thay đổi phân bố thời gian `s(t)` để tăng tốc tối đa trên đoạn thẳng/chuyển tiếp
  và tự động hãm tại các góc cua gấp.
- Mọi kế hoạch xuất ra đều qua:
  (1) Bộ kiểm firmware giả lập 2a (`tich_hop.kiem_move_firmware`) với 0 lỗi (cả 50k/20k lẫn PC limits);
  (2) `trajectory.to_segments` và `trajectory.preflight_check_batch`;
  (3) Giới hạn `<= 100 000` mẫu và `timer4 <= 29 000` đoạn/file (tự nâng `dt_us` khi cần).
"""
from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from .dieu_khien import (
    DEFAULT_AMAX_RPS2,
    DEFAULT_DT_S,
    DEFAULT_SPACING_MM,
    DEFAULT_VMAX_RPS,
    KeHoachChay,
    LIMITS_SOURCE,
    MOTOR_STEP_PULSES_PER_REV,
    SCALES_STEP_PER_DEG,
    _kiem_tra_an_toan_nang_cao,
    _load_giao_dien_modules,
    _normalize_axis_limits,
    _tao_ke_hoach_loi,
)
from .kiem_move_firmware import (
    ACCEL_LIMIT_HZ_S as FW_ACCEL_LIMIT_HZ_S,
    STEP_LIMIT_HZ as FW_STEP_LIMIT_HZ,
    kiem_tra_move_oracle_c,
    kiem_tra_points_firmware,
)
from .nguon_dong_hoc import chuan_hoa_nguon_datn, lay_thong_so_nguon, nap_modules_nguon
from .pvt_q46 import chuyen_doi_va_kiem_pvt_q46
from .quy_dao import QuyDao

# Cờ cấu hình mặc định TẮT theo đúng ràng buộc LENH_ANTIGRAVITY_07
CHO_PHEP_LAP_LICH_KHONG_DEU: bool = False
# Cờ di sản giới hạn 29 000 đoạn (Timer4 cũ) — mặc định TẮT theo LENH_ANTIGRAVITY_10
# vì firmware STM32H723 dùng hàng đợi vòng QUEUE_CAP=16 truyền dạng dòng chảy.
GIOI_HAN_DOAN_CU: bool = False

MAX_POINTS_LIMIT: int = 100_000
MAX_SEGMENTS_TIMER4: int = 29_000
CHORD_CUT_TOL_MM: float = 0.005
PEN_DOWN_DZ_TOL_MM: float = 0.020
PEN_DOWN_DXY_TOL_MM: float = 0.050


def cho_phep_lap_lich_khong_deu(bat_co: Optional[bool] = None) -> bool:
    """Kiểm tra cờ bật lập lịch không giãn đều (mặc định TẮT)."""
    if bat_co is None:
        return bool(CHO_PHEP_LAP_LICH_KHONG_DEU)
    return bool(bat_co)


def _loc_nut_trung(
    q_deg: np.ndarray,
    but_xuong: np.ndarray,
    scales: np.ndarray,
    tol_step: float = 1e-9,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Loại các nút trùng liên tiếp trong không gian step, giữ nguyên hình học đường gấp khúc Q."""
    n = len(q_deg)
    kept_idx: List[int] = [0]
    p_all = q_deg * scales[None, :]
    for i in range(1, n):
        if float(np.max(np.abs(p_all[i] - p_all[kept_idx[-1]]))) > tol_step:
            kept_idx.append(i)
    if kept_idx[-1] != n - 1:
        # Nếu đoạn cuối trùng hẳn với nút giữ trước đó, cập nhật nhãn nút cuối để không sót đầu cuối
        if len(kept_idx) >= 2 and float(np.max(np.abs(p_all[n - 1] - p_all[kept_idx[-1]]))) <= tol_step:
            kept_idx[-1] = n - 1
        elif len(kept_idx) == 1 and float(np.max(np.abs(p_all[n - 1] - p_all[0]))) > tol_step:
            kept_idx.append(n - 1)

    idx_arr = np.asarray(kept_idx, dtype=np.int64)
    q_u = np.ascontiguousarray(q_deg[idx_arr], dtype=np.float64)
    pd_knot = np.ascontiguousarray(but_xuong[idx_arr], dtype=bool)
    if len(q_u) < 2:
        return q_u, pd_knot, np.zeros((0,), dtype=bool), np.zeros((0,), dtype=np.float64), np.zeros((0, 6), dtype=np.float64)

    p_u = q_u * scales[None, :]
    dp = np.diff(p_u, axis=0)
    ds = np.max(np.abs(dp), axis=1)
    # Bảo vệ đề phòng đoạn rất nhỏ sát biên
    valid_seg = ds > 0.0
    if not np.all(valid_seg):
        ds = np.maximum(ds, 1e-12)
    u = dp / ds[:, None]

    # Xác định mặt nạ bút xuống cho từng đoạn giữa 2 nút liên tiếp được giữ
    seg_pd = np.zeros(len(q_u) - 1, dtype=bool)
    for k in range(len(q_u) - 1):
        i0, i1 = int(idx_arr[k]), int(idx_arr[k + 1])
        seg_pd[k] = bool(np.all(but_xuong[i0 : i1 + 1]))

    return q_u, pd_knot, seg_pd, ds, u


def _tinh_tran_nut_va_doan(
    q_u: np.ndarray,
    ds: np.ndarray,
    u: np.ndarray,
    rates: np.ndarray,
    accels: np.ndarray,
    dt_s: float,
    fk_fn: Any,
    *,
    seg_pd: Optional[np.ndarray] = None,
    v_giay_max_mm_s: Optional[float] = None,
    safety_v: float = 0.95,
    safety_a: float = 0.85,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Tính trần vận tốc theo đoạn, gia tốc tiếp tuyến theo đoạn và trần nút (cua + đường cong + dây cung)."""
    m = len(q_u)
    v_eff = safety_v * rates
    a_eff = safety_a * accels

    abs_u = np.maximum(np.abs(u), 1e-12)
    v_seg = np.min(v_eff[None, :] / abs_u, axis=1)
    a_seg = np.min(a_eff[None, :] / abs_u, axis=1)

    xyz = fk_fn(np.radians(q_u))
    d_xyz = np.diff(xyz, axis=0)
    len_xyz = np.linalg.norm(d_xyz, axis=1)
    mm_per_step = len_xyz / np.maximum(ds, 1e-12)

    if v_giay_max_mm_s is not None and float(v_giay_max_mm_s) > 0.0:
        v_paper_lim = 0.94 * float(v_giay_max_mm_s)
        q_mid = 0.5 * (q_u[:-1] + q_u[1:])
        xyz_mid = fk_fn(np.radians(q_mid))
        len_h1 = np.linalg.norm(xyz_mid - xyz[:-1], axis=1)
        len_h2 = np.linalg.norm(xyz[1:] - xyz_mid, axis=1)
        eff_len_xyz = np.maximum.reduce([len_xyz, 2.0 * len_h1, 2.0 * len_h2])
        eff_mm_per_step = eff_len_xyz / np.maximum(ds, 1e-12)
        mask_cap = (eff_mm_per_step > 1e-9) if seg_pd is None else (np.asarray(seg_pd, dtype=bool) & (eff_mm_per_step > 1e-9))
        if np.any(mask_cap):
            v_seg_paper = v_paper_lim / eff_mm_per_step[mask_cap]
            v_seg[mask_cap] = np.minimum(v_seg[mask_cap], v_seg_paper)

    v_knot = np.full(m, np.inf, dtype=np.float64)
    v_knot[0] = 0.0
    v_knot[-1] = 0.0
    if m > 2:
        # Trần tốc độ nút từ hai đoạn kề nhau (đã gồm trần giấy nếu bật)
        v_adj = np.minimum(v_seg[:-1], v_seg[1:])
        v_knot[1:-1] = np.minimum(v_knot[1:-1], v_adj)

        # Trần góc cua tại nút k (đổi hướng vector đơn vị u[k-1] -> u[k] trong 1 tick dt_s)
        du = np.abs(u[1:] - u[:-1])
        du_safe = np.maximum(du, 1e-12)
        has_turn = np.max(du, axis=1) > 1e-9
        v_corner = np.full(m - 2, np.inf, dtype=np.float64)
        if np.any(has_turn):
            v_c_all = np.min((a_eff[None, :] * dt_s) / du_safe, axis=1)
            v_corner[has_turn] = v_c_all[has_turn]

        # Trần độ cong liên tục khi nhiều nút gần nhau (tránh gộp nhiều nút vào 1 tick)
        ds_avg = 0.5 * (ds[:-1] + ds[1:])
        v_curve = np.full(m - 2, np.inf, dtype=np.float64)
        if np.any(has_turn):
            v_curv_all = np.sqrt(np.min((a_eff[None, :] * ds_avg[:, None]) / du_safe, axis=1))
            v_curve[has_turn] = v_curv_all[has_turn]

        # Trần bảo toàn dây cung hình học TCP (không cắt góc quá CHORD_CUT_TOL_MM)
        t_xyz = np.zeros_like(d_xyz)
        valid_t = len_xyz > 1e-9
        t_xyz[valid_t] = d_xyz[valid_t] / len_xyz[valid_t, None]

        v_geom = np.full(m - 2, np.inf, dtype=np.float64)
        both_valid = valid_t[:-1] & valid_t[1:]
        if np.any(both_valid):
            cos_th = np.clip(np.sum(t_xyz[:-1] * t_xyz[1:], axis=1), -1.0, 1.0)
            sin_half = np.sqrt(np.maximum(0.0, 0.5 * (1.0 - cos_th)))
            mm_step_loc = np.maximum(mm_per_step[:-1], mm_per_step[1:])
            need_geom = both_valid & (sin_half > 1e-4) & (mm_step_loc > 1e-9)
            if np.any(need_geom):
                denom = np.maximum(dt_s * mm_step_loc[need_geom] * sin_half[need_geom], 1e-12)
                v_geom[need_geom] = (2.0 * CHORD_CUT_TOL_MM) / denom

        # Trần riêng bảo toàn cao độ Z khi bút xuống (tránh cắt góc Z > 0,02 mm)
        dz_per_step = d_xyz[:, 2] / np.maximum(ds, 1e-12)
        dz_turn = np.abs(dz_per_step[1:] - dz_per_step[:-1])
        v_z_geom = np.full(m - 2, np.inf, dtype=np.float64)
        need_z = dz_turn > 1e-7
        if np.any(need_z):
            v_z_geom[need_z] = (4.0 * 0.004) / np.maximum(dt_s * dz_turn[need_z], 1e-12)

        v_knot[1:-1] = np.minimum.reduce([v_knot[1:-1], v_corner, v_curve, v_geom, v_z_geom])

        # Dừng êm về 0 tại mọi điểm chuyển trạng thái hạ bút <-> nhấc bút để không cắt góc chuyển bút
        if seg_pd is not None and len(seg_pd) == m - 1:
            trans = np.asarray(seg_pd[:-1], dtype=bool) != np.asarray(seg_pd[1:], dtype=bool)
            if np.any(trans):
                v_knot[1:-1][trans] = 0.0

    return v_seg, a_seg, v_knot


def _giai_hinh_thang_topp(
    ds: np.ndarray,
    v_seg_cap: np.ndarray,
    a_seg_cap: np.ndarray,
    v_knot_cap: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Quét tiến-lùi tìm vận tốc nút và tham số biên dạng hình thang từng đoạn."""
    m = len(v_knot_cap)
    n_seg = m - 1

    v_l = v_knot_cap.astype(np.float64).tolist()
    ds_l = ds.astype(np.float64).tolist()
    a_l = a_seg_cap.astype(np.float64).tolist()
    v_l[0] = 0.0
    v_l[-1] = 0.0
    sqrt = math.sqrt
    for k in range(n_seg):
        val = v_l[k] * v_l[k] + 2.0 * a_l[k] * ds_l[k]
        v_reach = sqrt(val) if val > 0.0 else 0.0
        if v_reach < v_l[k + 1]:
            v_l[k + 1] = v_reach
    for k in range(n_seg - 1, -1, -1):
        val = v_l[k + 1] * v_l[k + 1] + 2.0 * a_l[k] * ds_l[k]
        v_reach = sqrt(val) if val > 0.0 else 0.0
        if v_reach < v_l[k]:
            v_l[k] = v_reach
    v = np.asarray(v_l, dtype=np.float64)

    a = np.maximum(a_seg_cap, 1e-6)
    vmax = np.maximum(v_seg_cap, 1e-6)
    v0 = v[:-1]
    v1 = v[1:]
    v_tri = np.sqrt(np.maximum(0.0, 0.5 * (v0 * v0 + v1 * v1) + a * ds))
    vp = np.maximum(np.minimum(vmax, v_tri), np.maximum(np.maximum(v0, v1), 1e-6))

    la = np.maximum(0.0, (vp * vp - v0 * v0) / (2.0 * a))
    ld = np.maximum(0.0, (vp * vp - v1 * v1) / (2.0 * a))
    la_ld = la + ld
    over = (la_ld > ds) & (la_ld > 0.0)
    if np.any(over):
        ratio = np.where(over, ds / np.where(over, la_ld, 1.0), 1.0)
        la = np.where(over, la * ratio, la)
        ld = np.where(over, ld * ratio, ld)
        vp = np.where(over, v_tri, vp)
        l_flat = np.where(over, 0.0, np.maximum(0.0, ds - la - ld))
    else:
        l_flat = np.maximum(0.0, ds - la - ld)

    t_acc = np.maximum(0.0, (vp - v0) / a)
    t_dec = np.maximum(0.0, (vp - v1) / a)
    t_flat = np.where(vp > 1e-9, l_flat / np.where(vp > 1e-9, vp, 1.0), 0.0)
    t_seg = t_acc + t_flat + t_dec

    bad_dt = t_seg <= 0.0
    if np.any(bad_dt):
        v_mid = np.maximum(0.5 * (v0 + v1), 1e-6)
        dt_fix = ds / v_mid
        t_seg = np.where(bad_dt, dt_fix, t_seg)
        t_acc = np.where(bad_dt, 0.0, t_acc)
        t_dec = np.where(bad_dt, 0.0, t_dec)
        t_flat = np.where(bad_dt, dt_fix, t_flat)
        la = np.where(bad_dt, 0.0, la)
        l_flat = np.where(bad_dt, ds, l_flat)
        vp = np.where(bad_dt, v_mid, vp)

    v_peak = vp
    l_acc = la
    t_knots = np.concatenate(([0.0], np.cumsum(t_seg)))
    s_knots = np.concatenate(([0.0], np.cumsum(ds)))
    return t_knots, s_knots, v, v_peak, l_acc, l_flat, t_acc, t_flat, t_dec


def _danh_gia_s_tai_t(
    t_eval: np.ndarray,
    t_knots: np.ndarray,
    s_knots: np.ndarray,
    ds: np.ndarray,
    v: np.ndarray,
    v_peak: np.ndarray,
    a_seg_cap: np.ndarray,
    l_acc: np.ndarray,
    l_flat: np.ndarray,
    t_acc: np.ndarray,
    t_flat: np.ndarray,
    t_dec: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Đánh giá `(s_eval, seg_idx, alpha)` trên lưới thời gian `t_eval` từ tham số hình thang."""
    n_seg = len(ds)
    seg_idx = np.clip(np.searchsorted(t_knots, t_eval, side="right") - 1, 0, n_seg - 1)
    tau = np.maximum(0.0, t_eval - t_knots[seg_idx])

    ta_i = t_acc[seg_idx]
    tf_i = t_flat[seg_idx]
    td_i = t_dec[seg_idx]
    la_i = l_acc[seg_idx]
    lf_i = l_flat[seg_idx]
    vp_i = v_peak[seg_idx]
    a_i = a_seg_cap[seg_idx]
    v0_i = v[seg_idx]
    ds_i = ds[seg_idx]

    s_loc = np.empty_like(tau)
    m_acc = tau <= ta_i
    m_flat = (~m_acc) & (tau <= ta_i + tf_i)
    m_dec = ~(m_acc | m_flat)

    if np.any(m_acc):
        t_a = tau[m_acc]
        s_loc[m_acc] = v0_i[m_acc] * t_a + 0.5 * a_i[m_acc] * t_a * t_a
    if np.any(m_flat):
        t_f = tau[m_flat] - ta_i[m_flat]
        s_loc[m_flat] = la_i[m_flat] + vp_i[m_flat] * t_f
    if np.any(m_dec):
        t_d = np.minimum(tau[m_dec] - ta_i[m_dec] - tf_i[m_dec], td_i[m_dec])
        s_loc[m_dec] = (
            la_i[m_dec]
            + lf_i[m_dec]
            + vp_i[m_dec] * t_d
            - 0.5 * a_i[m_dec] * t_d * t_d
        )

    s_loc = np.clip(s_loc, 0.0, ds_i)
    s_loc[0] = 0.0
    s_loc[-1] = ds_i[-1]
    alpha = np.clip(s_loc / np.maximum(ds_i, 1e-12), 0.0, 1.0)
    alpha[0] = 0.0
    alpha[-1] = 1.0
    s_eval = s_knots[seg_idx] + s_loc
    s_eval[0] = 0.0
    s_eval[-1] = s_knots[-1]
    return s_eval, seg_idx, alpha


def _quet_tien_lui_va_tich_phan(
    ds: np.ndarray,
    v_seg_cap: np.ndarray,
    a_seg_cap: np.ndarray,
    v_knot_cap: np.ndarray,
    dt_us: int,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Quét tiến-lùi tìm biên dạng vận tốc TOPP-RA rồi tích phân giải tích từng đoạn và lấy mẫu đều `dt_us`."""
    t_knots, s_knots, v, v_peak, l_acc, l_flat, t_acc, t_flat, t_dec = _giai_hinh_thang_topp(
        ds, v_seg_cap, a_seg_cap, v_knot_cap
    )
    t_total = float(t_knots[-1])
    dt_s = float(dt_us) * 1e-6
    n_out_segs = max(1, int(math.ceil(t_total / dt_s)))
    times = np.arange(n_out_segs + 1, dtype=np.float64) * dt_s
    t_grid_total = float(times[-1])
    # Co đều nhẹ (< 1 bước dt) để điểm cuối khớp đúng tổng thời gian và đúng bội dt_us
    t_eval = times * (t_total / max(t_grid_total, 1e-12))
    t_eval[0] = 0.0
    t_eval[-1] = t_total

    s_eval, seg_idx, alpha = _danh_gia_s_tai_t(
        t_eval, t_knots, s_knots, ds, v, v_peak, a_seg_cap, l_acc, l_flat, t_acc, t_flat, t_dec
    )
    return times, s_eval, seg_idx, alpha, s_knots


def _quet_tien_lui_va_tich_phan_scurve(
    ds: np.ndarray,
    v_seg_cap: np.ndarray,
    a_seg_cap: np.ndarray,
    v_knot_cap: np.ndarray,
    seg_pd: np.ndarray,
    dt_us: int,
    t_giat_s: float,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Biến thể S-curve giới hạn độ giật (tổng chập cửa sổ `t_giat_s`) theo từng pha giữa các lần hạ/nhấc bút."""
    n_seg = len(ds)
    s_knots = np.concatenate(([0.0], np.cumsum(ds)))
    split_knots: List[int] = [0]
    if len(seg_pd) == n_seg:
        for k in range(1, n_seg):
            if bool(seg_pd[k - 1]) != bool(seg_pd[k]):
                split_knots.append(k)
    split_knots.append(n_seg)

    t_parts: List[np.ndarray] = [np.array([0.0], dtype=np.float64)]
    s_parts: List[np.ndarray] = [np.array([0.0], dtype=np.float64)]
    t_offset = 0.0
    s_offset = 0.0
    dt_fine = 0.002

    for i_p in range(len(split_knots) - 1):
        k0, k1 = split_knots[i_p], split_knots[i_p + 1]
        if k1 <= k0:
            continue
        ds_sub = ds[k0:k1]
        vk_sub = v_knot_cap[k0 : k1 + 1].copy()
        vk_sub[0] = 0.0
        vk_sub[-1] = 0.0
        t_k_sub, s_k_sub, v_sub, vp_sub, la_sub, lf_sub, ta_sub, tf_sub, td_sub = _giai_hinh_thang_topp(
            ds_sub, v_seg_cap[k0:k1], a_seg_cap[k0:k1], vk_sub
        )
        t_sub = float(t_k_sub[-1])
        s_sub_tot = float(s_k_sub[-1])
        if t_sub <= 0.0 or s_sub_tot <= 0.0:
            continue

        n_f = max(2, int(math.ceil(t_sub / dt_fine)))
        dt_f = t_sub / float(n_f)
        t_f = np.arange(n_f + 1, dtype=np.float64) * dt_f
        t_f[-1] = t_sub
        s_trap, _, _ = _danh_gia_s_tai_t(
            t_f, t_k_sub, s_k_sub, ds_sub, v_sub, vp_sub, a_seg_cap[k0:k1], la_sub, lf_sub, ta_sub, tf_sub, td_sub
        )
        v_trap = np.diff(s_trap) / dt_f
        m_win = max(1, int(round(float(t_giat_s) / dt_f)))
        if m_win > 1:
            win = np.ones(m_win, dtype=np.float64) / float(m_win)
            v_sc = np.convolve(v_trap, win, mode="full")
        else:
            v_sc = v_trap

        s_sc = np.concatenate(([0.0], np.cumsum(v_sc) * dt_f))
        if s_sc[-1] > 0.0:
            s_sc *= s_sub_tot / float(s_sc[-1])
        s_sc[-1] = s_sub_tot
        t_sc = np.arange(len(s_sc), dtype=np.float64) * dt_f

        t_parts.append(t_offset + t_sc[1:])
        s_parts.append(s_offset + s_sc[1:])
        t_offset += float(t_sc[-1])
        s_offset += s_sub_tot

    t_all = np.concatenate(t_parts)
    s_all = np.concatenate(s_parts)
    s_all[-1] = s_knots[-1]
    t_total = float(t_all[-1])

    dt_s = float(dt_us) * 1e-6
    n_out_segs = max(1, int(math.ceil(t_total / dt_s)))
    times = np.arange(n_out_segs + 1, dtype=np.float64) * dt_s
    t_eval = times * (t_total / max(float(times[-1]), 1e-12))
    t_eval[0] = 0.0
    t_eval[-1] = t_total

    s_eval = np.interp(t_eval, t_all, s_all)
    s_eval[0] = 0.0
    s_eval[-1] = s_knots[-1]
    seg_idx = np.clip(np.searchsorted(s_knots, s_eval, side="right") - 1, 0, n_seg - 1)
    ds_i = ds[seg_idx]
    alpha = np.clip((s_eval - s_knots[seg_idx]) / np.maximum(ds_i, 1e-12), 0.0, 1.0)
    alpha[0] = 0.0
    alpha[-1] = 1.0
    return times, s_eval, seg_idx, alpha, s_knots


def _khoi_tao_diem_tach_goc(
    q_u: np.ndarray,
    seg_pd: np.ndarray,
    u: np.ndarray,
    dh_thuan: Any,
    *,
    corner_cos: float = 0.80,
    du_thr: float = 0.40,
) -> List[int]:
    """Khởi tạo các nút tách pha: chuyển trạng thái hạ/nhấc bút và góc cua gắt."""
    n_seg = len(seg_pd)
    xyz_u = dh_thuan.fk_batch(np.radians(q_u))
    d_xyz = np.diff(xyz_u, axis=0)
    l_xyz = np.linalg.norm(d_xyz, axis=1)
    t_xyz = np.zeros_like(d_xyz)
    valid = l_xyz > 1e-9
    t_xyz[valid] = d_xyz[valid] / l_xyz[valid, None]

    splits: List[int] = [0]
    for k in range(1, n_seg):
        is_pd_tr = bool(seg_pd[k - 1]) != bool(seg_pd[k])
        cos_a = float(np.dot(t_xyz[k - 1], t_xyz[k])) if (valid[k - 1] and valid[k]) else 1.0
        du_inf = float(np.max(np.abs(u[k] - u[k - 1])))
        if is_pd_tr or cos_a < float(corner_cos) or du_inf > float(du_thr):
            splits.append(k)
    if splits[-1] != n_seg:
        splits.append(n_seg)
    return splits


def _quet_tien_lui_va_tich_phan_dinh_hinh(
    ds: np.ndarray,
    v_seg_cap: np.ndarray,
    a_seg_cap: np.ndarray,
    v_knot_cap: np.ndarray,
    split_knots: Sequence[int],
    dt_us: int,
    impulses: Sequence[Tuple[float, float]],
    t_giat_s: float = 0.0,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Định hình đầu vào (ZV/ZVD/EI + tùy chọn S-curve) đồng bộ theo `s(t)` giữ nguyên 100% đường đi `Q(s)`."""
    from .dinh_hinh_dau_vao import tao_nhan_roi_rac

    n_seg = len(ds)
    s_knots = np.concatenate(([0.0], np.cumsum(ds)))
    sk_list = sorted(set(int(k) for k in split_knots if 0 <= int(k) <= n_seg))
    if not sk_list or sk_list[0] != 0:
        sk_list.insert(0, 0)
    if sk_list[-1] != n_seg:
        sk_list.append(n_seg)

    t_parts: List[np.ndarray] = [np.array([0.0], dtype=np.float64)]
    s_parts: List[np.ndarray] = [np.array([0.0], dtype=np.float64)]
    t_offset = 0.0
    s_offset = 0.0
    dt_fine = 0.002

    for i_p in range(len(sk_list) - 1):
        k0, k1 = sk_list[i_p], sk_list[i_p + 1]
        if k1 <= k0:
            continue
        ds_sub = ds[k0:k1]
        vk_sub = v_knot_cap[k0 : k1 + 1].copy()
        vk_sub[0] = 0.0
        vk_sub[-1] = 0.0
        t_k_sub, s_k_sub, v_sub, vp_sub, la_sub, lf_sub, ta_sub, tf_sub, td_sub = _giai_hinh_thang_topp(
            ds_sub, v_seg_cap[k0:k1], a_seg_cap[k0:k1], vk_sub
        )
        t_sub = float(t_k_sub[-1])
        s_sub_tot = float(s_k_sub[-1])
        if t_sub <= 0.0 or s_sub_tot <= 0.0:
            continue

        n_f = max(2, int(math.ceil(t_sub / dt_fine)))
        dt_f = t_sub / float(n_f)
        t_f = np.arange(n_f + 1, dtype=np.float64) * dt_f
        t_f[-1] = t_sub
        s_trap, _, _ = _danh_gia_s_tai_t(
            t_f, t_k_sub, s_k_sub, ds_sub, v_sub, vp_sub, a_seg_cap[k0:k1], la_sub, lf_sub, ta_sub, tf_sub, td_sub
        )
        v_trap = np.diff(s_trap) / dt_f
        kern = tao_nhan_roi_rac(impulses, dt_f, t_giat_s=float(t_giat_s))
        v_sh = np.convolve(v_trap, kern, mode="full") if len(kern) > 1 else v_trap

        s_sh = np.concatenate(([0.0], np.cumsum(v_sh) * dt_f))
        if s_sh[-1] > 0.0:
            s_sh *= s_sub_tot / float(s_sh[-1])
        s_sh[-1] = s_sub_tot
        t_sh = np.arange(len(s_sh), dtype=np.float64) * dt_f

        t_parts.append(t_offset + t_sh[1:])
        s_parts.append(s_offset + s_sh[1:])
        t_offset += float(t_sh[-1])
        s_offset += s_sub_tot

    t_all = np.concatenate(t_parts)
    s_all = np.concatenate(s_parts)
    s_all[-1] = s_knots[-1]
    t_total = float(t_all[-1])

    dt_s = float(dt_us) * 1e-6
    n_out_segs = max(1, int(math.ceil(t_total / dt_s)))
    times = np.arange(n_out_segs + 1, dtype=np.float64) * dt_s
    t_eval = times * (t_total / max(float(times[-1]), 1e-12))
    t_eval[0] = 0.0
    t_eval[-1] = t_total

    s_eval = np.interp(t_eval, t_all, s_all)
    s_eval[0] = 0.0
    s_eval[-1] = s_knots[-1]
    seg_idx = np.clip(np.searchsorted(s_knots, s_eval, side="right") - 1, 0, n_seg - 1)
    ds_i = ds[seg_idx]
    alpha = np.clip((s_eval - s_knots[seg_idx]) / np.maximum(ds_i, 1e-12), 0.0, 1.0)
    alpha[0] = 0.0
    alpha[-1] = 1.0
    return times, s_eval, seg_idx, alpha, s_knots


def _tim_tick_vi_pham_doc_lap(
    pts_d2: np.ndarray,
    scales: np.ndarray,
    rates_i: Tuple[int, ...],
    accels_i: Tuple[int, ...],
    q_min: np.ndarray,
    q_max: np.ndarray,
    *,
    pvt_mode: bool = False,
) -> List[int]:
    """Tìm chính xác các tick lỗi ĐỘC LẬP (không lan dây chuyền) theo cả luật chia nguyên STM32 & float PC."""
    q_clamped = np.clip(pts_d2[:, 1:7], q_min, q_max)
    targets = np.rint(q_clamped * scales[None, :]).astype(np.int64)
    us_arr = np.rint(np.diff(pts_d2[:, 0]) * 1_000_000.0).astype(np.int64)
    k_seg = len(us_arr)
    if k_seg == 0:
        return []

    signed_d = np.diff(targets, axis=0)
    d = np.abs(signed_d)
    us_col = us_arr[:, None]
    bad_mask = (us_arr < 2000) | (us_arr > 60000) | ((us_arr % 10) != 0)

    fw_r = np.asarray((FW_STEP_LIMIT_HZ,) * 6, dtype=np.int64)[None, :]
    fw_a = np.asarray((FW_ACCEL_LIMIT_HZ_S,) * 6, dtype=np.int64)[None, :]
    pc_r = np.asarray(rates_i, dtype=np.int64)[None, :]
    pc_a = np.asarray(accels_i, dtype=np.int64)[None, :]

    # Chế độ PVT Q46 không bị kẹp bởi trần MOVE 50 kHz / 20 kHz/s mà dùng giới hạn từng khớp PC + trần PVT FW
    lim_pairs = ((pc_r, pc_a),) if pvt_mode else ((fw_r, fw_a), (pc_r, pc_a))
    for r_lim, a_lim in lim_pairs:
        max_d = (r_lim * us_col) // 1_000_000
        bad_mask |= np.any(d > max_d, axis=1)

        rate_mag = (d * 1_000_000) // us_col
        new_rate = np.where(signed_d < 0, -rate_mag, rate_mag)
        prev_rate = np.vstack([np.zeros((1, 6), dtype=np.int64), new_rate[:-1]])
        allowance = (a_lim * us_col) // 1_000_000 + (1_000_000 // us_col)
        bad_mask |= np.any(np.abs(new_rate - prev_rate) > allowance, axis=1)
        if np.any(np.abs(new_rate[-1]) > allowance[-1]):
            bad_mask[-1] = True

    # Kiểm thêm dung sai float của PC to_segments
    rates_f = signed_d * (1_000_000.0 / us_col)
    pc_rf = np.asarray(rates_i, dtype=np.float64)[None, :]
    pc_af = np.asarray(accels_i, dtype=np.float64)[None, :]
    bad_mask |= np.any(np.abs(rates_f) > pc_rf + 1e-9, axis=1)
    allowance_f = pc_af * (us_col * 1e-6) + (1_000_000.0 / us_col) + 1e-9
    prev_rf = np.vstack([np.zeros((1, 6), dtype=np.float64), rates_f[:-1]])
    bad_mask |= np.any(np.abs(rates_f - prev_rf) > allowance_f, axis=1)
    if np.any(np.abs(rates_f[-1]) > allowance_f[-1]):
        bad_mask[-1] = True

    return [int(i) for i in np.flatnonzero(bad_mask)]


def _kiem_tra_d2_va_tim_vi_pham(
    pts_d2: np.ndarray,
    scales: np.ndarray,
    rates_i: Tuple[int, ...],
    accels_i: Tuple[int, ...],
    q_min: np.ndarray,
    q_max: np.ndarray,
    traj_mod: Any,
    *,
    pvt_mode: bool = False,
) -> Tuple[bool, List[int]]:
    """Kiểm đồng thời 2a (firmware + PC), to_segments và preflight_check_batch cho pha d2; trả về các index seg lỗi."""
    bad_indices = _tim_tick_vi_pham_doc_lap(
        pts_d2, scales, rates_i, accels_i, q_min, q_max, pvt_mode=pvt_mode
    )
    if bad_indices:
        return False, bad_indices

    fw_ok = True
    if not pvt_mode:
        res_fw = kiem_tra_points_firmware(
            pts_d2,
            scales,
            q_min_deg=q_min,
            q_max_deg=q_max,
            step_limit_hz=FW_STEP_LIMIT_HZ,
            accel_limit_hz_s=FW_ACCEL_LIMIT_HZ_S,
            kiem_tra_dung_cuoi=True,
            gioi_han_so_loi=30,
        )
        fw_ok = res_fw.ok
        if not fw_ok:
            bad_indices.extend(err.index for err in res_fw.cac_loi)

    res_pc = kiem_tra_points_firmware(
        pts_d2,
        scales,
        q_min_deg=q_min,
        q_max_deg=q_max,
        step_limit_hz=rates_i,
        accel_limit_hz_s=accels_i,
        kiem_tra_dung_cuoi=True,
        gioi_han_so_loi=30,
    )
    if not res_pc.ok:
        bad_indices.extend(err.index for err in res_pc.cac_loi)

    try:
        kwargs_seg = {"allow_above_hardware": True} if pvt_mode else {}
        for _ in traj_mod.to_segments(pts_d2, scales, max_rate=rates_i, max_accel=accels_i, **kwargs_seg):
            pass
    except Exception:
        if not bad_indices:
            bad_indices.extend([0, max(0, len(pts_d2) - 2)])

    kwargs_pf = {"allow_above_hardware": True} if pvt_mode else {}
    pf = traj_mod.preflight_check_batch(pts_d2, scales, max_rate=rates_i, max_accel=accels_i, **kwargs_pf)
    if not bool(pf.get("is_valid", False)) and not bad_indices:
        p_step = np.rint(np.clip(pts_d2[:, 1:7], q_min, q_max) * scales[None, :]).astype(np.float64)
        dt_arr = np.maximum(np.diff(pts_d2[:, 0]), 1e-6)
        r_arr = np.diff(p_step, axis=0) / dt_arr[:, None]
        if len(r_arr) > 1:
            dr = np.max(np.abs(np.diff(r_arr, axis=0)), axis=1)
            bad_indices.append(int(np.argmax(dr)) + 1)
        else:
            bad_indices.append(0)

    return (len(bad_indices) == 0) and fw_ok and res_pc.ok and bool(pf.get("is_valid", False)), sorted(set(bad_indices))


def _tao_luoi_s_but_xuong(seg_pd: np.ndarray, s_knots: np.ndarray, n_sub: int = 10) -> np.ndarray:
    """Tạo lưới tham số cung s phủ tất cả các đoạn bút xuống (gồm mọi nút và n_sub điểm trong đoạn)."""
    pd_segs = np.flatnonzero(seg_pd)
    if len(pd_segs) == 0:
        return np.zeros((0,), dtype=np.float64)
    fracs = np.linspace(0.0, 1.0, n_sub + 1, dtype=np.float64)
    s0 = s_knots[pd_segs][:, None]
    ds_pd = (s_knots[pd_segs + 1] - s_knots[pd_segs])[:, None]
    s_mat = s0 + ds_pd * fracs[None, :]
    return np.unique(s_mat.ravel())


def _kiem_sai_so_but_xuong_noi_bo(
    q_u: np.ndarray,
    seg_pd: np.ndarray,
    s_knots: np.ndarray,
    s_eval: np.ndarray,
    q_out: np.ndarray,
    dh_thuan: Any,
    *,
    dz_lim_mm: float = 0.017,
    dxy_lim_mm: float = 0.044,
) -> Tuple[bool, List[int], float, float]:
    """Kiểm sai số |dZ| và |dXY| trên chỉ các đoạn bút xuống tại cùng tọa độ s; trả (ok, bad_knots, max_dz, max_dxy)."""
    s_grid = _tao_luoi_s_but_xuong(seg_pd, s_knots, n_sub=10)
    if len(s_grid) == 0:
        return True, [], 0.0, 0.0

    q_exact = np.column_stack([np.interp(s_grid, s_knots, q_u[:, j]) for j in range(6)])
    q_topp = np.column_stack([np.interp(s_grid, s_eval, q_out[:, j]) for j in range(6)])

    # Chia khối nhẹ RAM khi lưới rất lớn
    n_g = len(s_grid)
    xyz_e = np.empty((n_g, 3), dtype=np.float64)
    xyz_t = np.empty((n_g, 3), dtype=np.float64)
    for st in range(0, n_g, 4096):
        en = min(n_g, st + 4096)
        xyz_e[st:en] = dh_thuan.fk_batch(np.radians(q_exact[st:en]))
        xyz_t[st:en] = dh_thuan.fk_batch(np.radians(q_topp[st:en]))

    dz = np.abs(xyz_t[:, 2] - xyz_e[:, 2])
    dxy = np.linalg.norm(xyz_t[:, :2] - xyz_e[:, :2], axis=1)
    max_dz = float(np.max(dz))
    max_dxy = float(np.max(dxy))

    bad_grid = np.flatnonzero((dz > dz_lim_mm) | (dxy > dxy_lim_mm))
    if len(bad_grid) == 0:
        return True, [], max_dz, max_dxy

    # Ánh xạ mọi điểm lưới vượt ngưỡng về các nút gần nhất để giảm tốc cục bộ
    s_bad = s_grid[bad_grid]
    pos = np.searchsorted(s_knots, s_bad)
    pos_lo = np.clip(pos - 1, 0, len(s_knots) - 1)
    pos_hi = np.clip(pos, 0, len(s_knots) - 1)
    bad_knots = sorted(set(pos_lo.tolist() + pos_hi.tolist()))
    return False, bad_knots, max_dz, max_dxy


def lap_lich_d2_khong_deu(
    q_d2_deg: np.ndarray,
    but_xuong: np.ndarray,
    scales: Sequence[float],
    max_rate: Sequence[int],
    max_accel: Sequence[int],
    *,
    interval_us: int = 20000,
    max_points: int = MAX_POINTS_LIMIT,
    v_giay_max_mm_s: Optional[float] = None,
    t_giat_s: Optional[float] = None,
    bo_dinh_hinh: Optional[Dict[str, Any]] = None,
    max_vong_cuc_bo: int = 35,
    max_vong_toan_cuc: int = 8,
    mods: Optional[Dict[str, Any]] = None,
    pvt_mode: bool = False,
) -> Tuple[np.ndarray, np.ndarray, Dict[str, Any]]:
    """Lập lịch KHÔNG giãn đều cho pha viết `d2`, giữ nguyên đường đi khớp `q_d2_deg`.

    Trả về `(pts_d2 [N, 7], but_xuong_d2 [N], thong_tin_lap_lich)`.
    """
    m_dict = mods if mods is not None else _load_giao_dien_modules()
    traj_mod = m_dict["trajectory"]
    dh_thuan = m_dict["dh_thuan"]
    ts_mod = m_dict["thong_so_robot"]

    q_arr = np.asarray(q_d2_deg, dtype=np.float64)
    pd_arr = np.asarray(but_xuong, dtype=bool)
    sc = np.asarray(scales, dtype=np.float64)
    rates_i = tuple(int(x) for x in max_rate)
    accels_i = tuple(int(x) for x in max_accel)
    rates_f = np.asarray(rates_i, dtype=np.float64)
    accels_f = np.asarray(accels_i, dtype=np.float64)
    q_min = np.asarray(ts_mod.Q_MIN_DO, dtype=np.float64)
    q_max = np.asarray(ts_mod.Q_MAX_DO, dtype=np.float64)

    if q_arr.ndim != 2 or q_arr.shape[1] != 6 or len(q_arr) < 2:
        raise ValueError(f"q_d2_deg phải có dạng (N>=2, 6), nhận {q_arr.shape}")
    if len(pd_arr) != len(q_arr):
        raise ValueError("Chiều dài but_xuong không khớp q_d2_deg")
    if interval_us < 2000 or interval_us > 60000 or (interval_us % 10) != 0:
        raise ValueError(f"interval_us={interval_us} không hợp lệ")

    q_u, pd_knot, seg_pd, ds, u = _loc_nut_trung(q_arr, pd_arr, sc)
    # Trường hợp quỹ đạo đứng yên tại 1 điểm
    if len(q_u) < 2 or len(ds) == 0:
        dt_s = float(interval_us) * 1e-6
        pts_d2 = np.column_stack([np.array([0.0, dt_s], dtype=np.float64), np.vstack([q_arr[0], q_arr[-1]])])
        pd_d2 = np.array([bool(pd_arr[0]), bool(pd_arr[-1])], dtype=bool)
        return pts_d2, pd_d2, {"so_nut_nen": 1, "so_vong_sua_cuc_bo": 0, "dt_us": int(interval_us)}

    dt_s = float(interval_us) * 1e-6
    v_seg_base, a_seg_base, v_knot_base = _tinh_tran_nut_va_doan(
        q_u,
        ds,
        u,
        rates_f,
        accels_f,
        dt_s,
        dh_thuan.fk_batch,
        seg_pd=seg_pd,
        v_giay_max_mm_s=v_giay_max_mm_s,
    )

    m_knots = len(q_u)
    dq_u = np.diff(q_u, axis=0)
    so_vong_cuc_bo = 0
    so_vong_toan_cuc = 0
    best_pts: Optional[np.ndarray] = None
    best_pd: Optional[np.ndarray] = None
    ok_cuoi = False
    last_dz_pd = 0.0
    last_dxy_pd = 0.0

    shaper_active = bo_dinh_hinh is not None and str(bo_dinh_hinh.get("loai", "khong")).lower() not in ("", "khong", "none")
    shaper_imps: List[Tuple[float, float]] = [(1.0, 0.0)]
    shaper_tj = float(t_giat_s or 0.0)
    split_knots_cur: List[int] = [0, len(ds)]
    if shaper_active and bo_dinh_hinh is not None:
        raw_imps = bo_dinh_hinh.get("impulses") or [(1.0, 0.0)]
        shaper_imps = [(float(a), float(t)) for a, t in raw_imps]
        shaper_tj = max(shaper_tj, float(bo_dinh_hinh.get("t_giat_s", 0.0) or 0.0))
        split_knots_cur = _khoi_tao_diem_tach_goc(
            q_u,
            seg_pd,
            u,
            dh_thuan,
            corner_cos=float(bo_dinh_hinh.get("corner_cos_init", 0.65)),
            du_thr=float(bo_dinh_hinh.get("du_init", 0.55)),
        )
    split_set = set(split_knots_cur)

    for g_iter in range(max_vong_toan_cuc):
        g_scale = 0.88**g_iter
        v_seg_cur = v_seg_base * (0.94**g_iter)
        a_seg_cur = a_seg_base * g_scale
        v_knot_cur = v_knot_base * g_scale
        v_knot_cur[0] = 0.0
        v_knot_cur[-1] = 0.0

        for l_iter in range(max_vong_cuc_bo):
            if shaper_active:
                split_knots_cur = sorted(split_set)
                times, s_eval, seg_idx, alpha, s_knots = _quet_tien_lui_va_tich_phan_dinh_hinh(
                    ds, v_seg_cur, a_seg_cur, v_knot_cur, split_knots_cur, interval_us, shaper_imps, shaper_tj
                )
            elif t_giat_s is not None and float(t_giat_s) > 0.0:
                times, s_eval, seg_idx, alpha, s_knots = _quet_tien_lui_va_tich_phan_scurve(
                    ds, v_seg_cur, a_seg_cur, v_knot_cur, seg_pd, interval_us, float(t_giat_s)
                )
            else:
                times, s_eval, seg_idx, alpha, s_knots = _quet_tien_lui_va_tich_phan(
                    ds, v_seg_cur, a_seg_cur, v_knot_cur, interval_us
                )
            if len(times) > max_points:
                raise ValueError(f"Số mẫu d2 ({len(times)}) vượt giới hạn {max_points} ở dt_us={interval_us}")

            q_out = q_u[seg_idx] + alpha[:, None] * dq_u[seg_idx]
            q_out[0] = q_u[0]
            q_out[-1] = q_u[-1]
            pts_d2 = np.column_stack([times, q_out])

            # Ánh xạ chính xác mặt nạ bút xuống trên đoạn & nút gốc
            pd_out = seg_pd[seg_idx].copy()
            at_start = alpha <= 1e-6
            at_end = alpha >= 1.0 - 1e-6
            if np.any(at_start):
                pd_out[at_start] = pd_knot[seg_idx[at_start]]
            if np.any(at_end):
                pd_out[at_end] = pd_knot[seg_idx[at_end] + 1]
            pd_out[0] = bool(pd_arr[0])
            pd_out[-1] = bool(pd_arr[-1])

            ok_check, bad_idxs = _kiem_tra_d2_va_tim_vi_pham(
                pts_d2, sc, rates_i, accels_i, q_min, q_max, traj_mod, pvt_mode=pvt_mode
            )
            best_pts = pts_d2
            best_pd = pd_out
            if ok_check:
                ok_geom, bad_geom_knots, last_dz_pd, last_dxy_pd = _kiem_sai_so_but_xuong_noi_bo(
                    q_u, seg_pd, s_knots, s_eval, q_out, dh_thuan
                )
                if ok_geom:
                    ok_cuoi = True
                    break
                # Chưa đạt |dZ| <= 0,02 hoặc |dXY| <= 0,05 trên đoạn bút xuống -> hãm cục bộ & tách góc thích nghi
                so_vong_cuc_bo += 1
                for kh in bad_geom_knots:
                    if 0 < kh < m_knots - 1:
                        v_knot_cur[kh] *= 0.55
                        if shaper_active:
                            split_set.add(int(kh))
                        # Nếu nút đã gần về 0 mà vẫn cắt góc qua 1 tick dt_s -> hạ gia tốc đoạn kề
                        if kh - 1 >= 0 and kh < len(a_seg_cur):
                            if v_knot_cur[kh] < 0.25 * max(a_seg_cur[kh - 1], a_seg_cur[kh]) * dt_s:
                                a_seg_cur[kh - 1] *= 0.72
                                a_seg_cur[kh] *= 0.72
                                v_seg_cur[kh - 1] *= 0.88
                                v_seg_cur[kh] *= 0.88
                    if kh - 1 > 0:
                        v_knot_cur[kh - 1] *= 0.78
                    if kh + 1 < m_knots - 1:
                        v_knot_cur[kh + 1] *= 0.78
                continue

            so_vong_cuc_bo += 1
            # Giảm cục bộ trần nút/đoạn tại đúng các tick lỗi lượng tử hóa
            n_t = len(times)
            for idx_bad in bad_idxs:
                i_lo = max(0, idx_bad - 2)
                i_hi = min(n_t - 1, idx_bad + 3)
                s_lo = float(s_eval[i_lo]) - 1e-6
                s_hi = float(s_eval[i_hi]) + 1e-6

                # Tìm các nút nằm trong vùng tick lỗi
                k_hits = np.flatnonzero((s_knots >= s_lo) & (s_knots <= s_hi))
                if len(k_hits) == 0:
                    k_near = int(np.clip(seg_idx[min(idx_bad, n_t - 1)], 0, m_knots - 2))
                    k_hits = np.array([k_near, min(m_knots - 1, k_near + 1)], dtype=np.int64)

                for kh in k_hits:
                    if 0 < kh < m_knots - 1:
                        v_knot_cur[kh] *= 0.72
                        if shaper_active and (l_iter >= 1):
                            split_set.add(int(kh))
                    if kh - 1 > 0:
                        v_knot_cur[kh - 1] *= 0.86
                    if kh + 1 < m_knots - 1:
                        v_knot_cur[kh + 1] *= 0.86

                # Nếu tick lỗi rơi vào cuối hoặc đầu, giảm gia tốc đoạn sát biên đó
                s_seg_lo = int(seg_idx[i_lo])
                s_seg_hi = int(seg_idx[i_hi])
                for sk in range(s_seg_lo, min(len(ds), s_seg_hi + 1)):
                    a_seg_cur[sk] *= 0.82
                    v_seg_cur[sk] *= 0.90

        if ok_cuoi:
            break
        so_vong_toan_cuc += 1

    if not ok_cuoi or best_pts is None or best_pd is None:
        raise RuntimeError(
            f"Không hội tụ 0 lỗi 2a & hình học bút xuống ở dt_us={interval_us} "
            f"(cuối: dZ={last_dz_pd:.4f}mm, dXY={last_dxy_pd:.4f}mm)"
        )

    return best_pts, best_pd, {
        "so_nut_goc": int(len(q_arr)),
        "so_nut_nen": int(m_knots),
        "so_vong_sua_cuc_bo": int(so_vong_cuc_bo),
        "so_vong_sua_toan_cuc": int(so_vong_toan_cuc),
        "dt_us": int(interval_us),
        "v_giay_max_mm_s": None if v_giay_max_mm_s is None else float(v_giay_max_mm_s),
        "t_giat_s": None if shaper_tj <= 0.0 else float(shaper_tj),
        "bo_dinh_hinh": str(bo_dinh_hinh.get("loai")) if shaper_active and bo_dinh_hinh is not None else None,
        "so_phan_tach_goc": int(max(1, len(split_knots_cur) - 1)) if shaper_active else None,
        "tre_shaper_ms": float(bo_dinh_hinh.get("tre_tong_ms", 0.0)) if shaper_active and bo_dinh_hinh is not None else 0.0,
        "max_dz_but_xuong_mm": float(last_dz_pd),
        "max_dxy_but_xuong_mm": float(last_dxy_pd),
    }


def lap_ke_hoach_khong_deu(
    qd: QuyDao,
    *,
    bat_co: Optional[bool] = None,
    spacing_mm: float = DEFAULT_SPACING_MM,
    dt_s: float = DEFAULT_DT_S,
    v_max_rps: Optional[float] = None,
    a_max_rps2: Optional[float] = None,
    max_rate: Optional[int | Sequence[int]] = None,
    max_accel: Optional[int | Sequence[int]] = None,
    bu_truoc: bool = False,
    part_index: Optional[int] = None,
    auto_nang_dt: bool = True,
    max_segments_file: Optional[int] = None,
    v_giay_max_mm_s: Optional[float] = None,
    t_giat_s: Optional[float] = None,
    bo_dinh_hinh: Optional[Dict[str, Any]] = None,
    nguon_datn: Optional[str] = None,
    che_do_xuat: Optional[str] = None,
) -> KeHoachChay:
    """Lập lịch KHÔNG giãn đều hoàn chỉnh (`d1 + d2_khong_deu + d3`), trả về `KeHoachChay`.

    - Hỗ trợ `nguon_datn` (`'v461'` mặc định hoặc `'datn_v1'`) và `che_do_xuat` (`'pvt_q46'` hoặc `'move'`).
    - Dùng giới hạn an toàn từng khớp NEMA23 @ 45V khi không truyền override; kiểm đủ Python + Oracle C.
    """
    if not cho_phep_lap_lich_khong_deu(bat_co):
        raise RuntimeError(
            "Lập lịch không giãn đều đang TẮT mặc định theo LENH_ANTIGRAVITY_07; "
            "truyền bat_co=True để chạy thử nghiệm."
        )

    qd.validate()
    qd_use = qd.tach_cac_phan()[int(part_index)] if part_index is not None else qd
    qd_use.validate()
    if qd_use.q_deg is None:
        raise ValueError("QuyDao chưa có góc khớp q_deg từ IK")

    nguon_eff = chuan_hoa_nguon_datn(
        nguon_datn if nguon_datn is not None else (qd_use.meta.get("nguon_datn") if isinstance(qd_use.meta, dict) else None)
    )
    spec_nguon = lay_thong_so_nguon(nguon_eff)
    mods = nap_modules_nguon(nguon_eff)
    traj = mods["trajectory"]
    proto = mods["protocol"]
    ts_mod = mods["thong_so_robot"]
    dh_thuan = mods["dh_thuan"]

    scales_eff = tuple(float(x) for x in spec_nguon.scales_step_per_deg)
    pulses_eff = float(spec_nguon.pulses_per_rev)

    if che_do_xuat is None:
        xuat_eff = "pvt_q46" if spec_nguon.ho_tro_pvt_q46 else "move"
    else:
        xuat_eff = str(che_do_xuat).strip().lower()
        if xuat_eff not in ("pvt_q46", "move"):
            raise ValueError(f"che_do_xuat phải là 'pvt_q46' hoặc 'move', nhận {che_do_xuat!r}")
        if xuat_eff == "pvt_q46" and not spec_nguon.ho_tro_pvt_q46:
            xuat_eff = "move"
    pvt_mode = xuat_eff == "pvt_q46"

    if pvt_mode:
        def_rate_vec = tuple(min(int(r), int(c)) for r, c in zip(spec_nguon.safe_step_rate_hz, spec_nguon.pvt_fw_cap_hz))
        def_acc_vec = tuple(int(a) for a in spec_nguon.safe_step_accel_hz_s)
    else:
        def_rate_vec = tuple(int(r) for r in spec_nguon.move_step_rate_hz)
        def_acc_vec = tuple(int(a) for a in spec_nguon.move_step_accel_hz_s)

    over_req_issues: List[str] = []
    if max_rate is None:
        if v_max_rps is not None:
            v_req_f = float(v_max_rps)
            if nguon_eff == "v461" and v_req_f > float(max(spec_nguon.safe_motor_rps)) + 1e-6:
                over_req_issues.append(
                    f"V max={v_req_f:g} vòng/s vượt giới hạn an toàn NEMA23 45V tối đa {max(spec_nguon.safe_motor_rps):g} vòng/s."
                )
            v_req_hz = tuple(int(round(v_req_f * pulses_eff)) for _ in range(6))
            rates = tuple(min(v_req_hz[j], def_rate_vec[j]) for j in range(6)) if nguon_eff == "v461" else v_req_hz
        else:
            rates = def_rate_vec
    else:
        rates = _normalize_axis_limits(max_rate, "V max STEP/s")
    v_rps_eff = float(max(rates)) / pulses_eff

    if max_accel is None:
        if a_max_rps2 is not None:
            a_req_f = float(a_max_rps2)
            if nguon_eff == "v461" and a_req_f > float(max(spec_nguon.safe_motor_accel_rps2)) + 1e-6:
                over_req_issues.append(
                    f"A max={a_req_f:g} vòng/s² vượt giới hạn an toàn NEMA23 45V tối đa {max(spec_nguon.safe_motor_accel_rps2):g} vòng/s²."
                )
            a_req_hz_s = tuple(int(round(a_req_f * pulses_eff)) for _ in range(6))
            accels = tuple(min(a_req_hz_s[j], def_acc_vec[j]) for j in range(6)) if nguon_eff == "v461" else a_req_hz_s
        else:
            accels = def_acc_vec
    else:
        accels = _normalize_axis_limits(max_accel, "A max STEP/s²")
    a_rps2_eff = float(max(accels)) / pulses_eff

    dt_us_req = int(round(float(dt_s) * 1_000_000.0))
    max_seg_eff = (
        (MAX_SEGMENTS_TIMER4 if GIOI_HAN_DOAN_CU else 0)
        if max_segments_file is None
        else int(max_segments_file)
    )
    info: Dict[str, Any] = {
        "che_do_lap_lich": "lap_lich_khong_deu",
        "nguon_datn": nguon_eff,
        "kieu_lenh": "PVT_Q46" if pvt_mode else "MOVE",
        "limits_source": LIMITS_SOURCE,
        "gioi_han_doan_cu": bool(GIOI_HAN_DOAN_CU),
    }
    issues: List[str] = list(over_req_issues)
    warnings: List[str] = []
    if issues:
        return _tao_ke_hoach_loi(
            issues=issues,
            warnings=warnings,
            info=info,
            bu_truoc=bool(bu_truoc),
            spacing_mm=float(spacing_mm),
            dt_s=float(dt_s),
            dt_us_thuc_te=dt_us_req,
            che_do_lap_lich="lap_lich_khong_deu",
            v_max_rps=v_rps_eff,
            a_max_rps2=a_rps2_eff,
            rates=rates,
            accels=accels,
            nguon_datn=nguon_eff,
            kieu_lenh="PVT_Q46" if pvt_mode else "MOVE",
        )

    if not pvt_mode:
        try:
            traj._check_firmware_caps(rates, accels)
        except Exception as exc:
            issues.append(str(exc))
            return _tao_ke_hoach_loi(
                issues=issues,
                warnings=warnings,
                info=info,
                bu_truoc=bool(bu_truoc),
                spacing_mm=float(spacing_mm),
                dt_s=float(dt_s),
                dt_us_thuc_te=dt_us_req,
                che_do_lap_lich="lap_lich_khong_deu",
                v_max_rps=v_rps_eff,
                a_max_rps2=a_rps2_eff,
                rates=rates,
                accels=accels,
                nguon_datn=nguon_eff,
                kieu_lenh="MOVE",
            )
    else:
        for ax in range(6):
            if rates[ax] > spec_nguon.pvt_fw_cap_hz[ax]:
                issues.append(
                    f"Trục J{ax+1}: V={rates[ax]} step/s vượt trần PVT FW {spec_nguon.pvt_fw_cap_hz[ax]} Hz"
                )
            if nguon_eff == "v461" and (rates[ax] > spec_nguon.safe_step_rate_hz[ax] or accels[ax] > spec_nguon.safe_step_accel_hz_s[ax]):
                issues.append(
                    f"Trục J{ax+1}: vượt giới hạn an toàn NEMA23 45V (V<={spec_nguon.safe_step_rate_hz[ax]}, A<={spec_nguon.safe_step_accel_hz_s[ax]})"
                )
        if issues:
            return _tao_ke_hoach_loi(
                issues=issues,
                warnings=warnings,
                info=info,
                bu_truoc=bool(bu_truoc),
                spacing_mm=float(spacing_mm),
                dt_s=float(dt_s),
                dt_us_thuc_te=dt_us_req,
                che_do_lap_lich="lap_lich_khong_deu",
                v_max_rps=v_rps_eff,
                a_max_rps2=a_rps2_eff,
                rates=rates,
                accels=accels,
                nguon_datn=nguon_eff,
                kieu_lenh="PVT_Q46",
            )

    ik_meta = qd_use.meta.get("ik") if isinstance(qd_use.meta, dict) else None
    if isinstance(ik_meta, dict) and int(ik_meta.get("failed_count", ik_meta.get("n_failed", 0)) or 0) > 0:
        issues.append(f"Quỹ đạo có {ik_meta.get('failed_count', ik_meta.get('n_failed'))} điểm lỗi IK ngoài tầm với.")

    home = np.asarray(ts_mod.Q_HOME_DO, dtype=np.float64)
    q_d2 = np.asarray(qd_use.q_deg, dtype=np.float64)
    pd_raw = np.asarray(qd_use.but_xuong, dtype=bool)
    sc_arr = np.asarray(scales_eff, dtype=np.float64)

    cand_dt_us = [dt_us_req]
    if auto_nang_dt:
        for alt in (20000, 30000, 40000, 50000, 60000):
            if alt >= dt_us_req and alt not in cand_dt_us:
                cand_dt_us.append(alt)

    checked_raw: Optional[np.ndarray] = None
    but_xuong_planned: Optional[np.ndarray] = None
    phase_durations_s: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    phase_points: Tuple[int, int, int] = (0, 0, 0)
    dt_us_used = dt_us_req
    last_err: Optional[Exception] = None
    kwargs_qt = {"allow_above_hardware": True} if pvt_mode else {}

    for dt_try in cand_dt_us:
        try:
            d1_pts, _ = traj._quintic_transition(home, q_d2[0], scales_eff, rates, accels, dt_try, **kwargs_qt)
            max_pts_d2 = MAX_POINTS_LIMIT - len(d1_pts) - 50
            if auto_nang_dt and max_seg_eff > 0 and dt_try != cand_dt_us[-1]:
                max_pts_d2 = min(max_pts_d2, max(100, max_seg_eff - len(d1_pts) - 40))
            d2_pts, pd_d2, d2_info = lap_lich_d2_khong_deu(
                q_d2,
                pd_raw,
                sc_arr,
                rates,
                accels,
                interval_us=dt_try,
                max_points=max_pts_d2,
                v_giay_max_mm_s=v_giay_max_mm_s,
                t_giat_s=t_giat_s,
                bo_dinh_hinh=bo_dinh_hinh,
                mods=mods,
                pvt_mode=pvt_mode,
            )
            d3_pts, _ = traj._quintic_transition(q_d2[-1], home, scales_eff, rates, accels, dt_try, **kwargs_qt)

            d1_arr = np.asarray(d1_pts, dtype=np.float64)
            d3_arr = np.asarray(d3_pts, dtype=np.float64)
            off1 = float(d1_arr[-1, 0])
            off2 = off1 + float(d2_pts[-1, 0])
            d2_shift = d2_pts[1:].copy()
            d2_shift[:, 0] += off1
            d3_shift = d3_arr[1:].copy()
            d3_shift[:, 0] += off2
            cand_pts = np.vstack([d1_arr, d2_shift, d3_shift])
            cand_pts[:, 0] = np.rint(cand_pts[:, 0] * 1_000_000.0) * 1e-6

            n_segs_total = len(cand_pts) - 1
            if auto_nang_dt and dt_try != cand_dt_us[-1]:
                if len(cand_pts) > MAX_POINTS_LIMIT or (max_seg_eff > 0 and n_segs_total > max_seg_eff):
                    continue

            checked_raw = cand_pts
            dt_us_used = dt_try
            phase_durations_s = (float(d1_arr[-1, 0]), float(d2_pts[-1, 0]), float(d3_arr[-1, 0]))
            phase_points = (int(len(d1_arr)), int(len(d2_pts)), int(len(d3_arr)))

            but_xuong_planned = np.zeros(len(cand_pts), dtype=bool)
            i_d2_start = len(d1_arr) - 1
            but_xuong_planned[i_d2_start : i_d2_start + len(d2_pts)] = pd_d2
            info["non_uniform"] = d2_info
            info["optimized_durations"] = phase_durations_s
            info["phase_points"] = phase_points
            break
        except Exception as exc:
            last_err = exc
            continue

    if checked_raw is None or but_xuong_planned is None:
        issues.append(f"Lỗi lập lịch không giãn đều: {last_err}")
        return _tao_ke_hoach_loi(
            issues=issues,
            warnings=warnings,
            info=info,
            bu_truoc=bool(bu_truoc),
            spacing_mm=float(spacing_mm),
            dt_s=float(dt_s),
            dt_us_thuc_te=dt_us_used,
            che_do_lap_lich="lap_lich_khong_deu",
            v_max_rps=v_rps_eff,
            a_max_rps2=a_rps2_eff,
            rates=rates,
            accels=accels,
            nguon_datn=nguon_eff,
            kieu_lenh="PVT_Q46" if pvt_mode else "MOVE",
        )

    points_goc = np.ascontiguousarray(checked_raw, dtype=np.float64)
    dt_arr = np.diff(points_goc[:, 0])
    dt_us_thuc_te = int(round(float(np.median(dt_arr)) * 1_000_000.0)) if len(dt_arr) else dt_us_used

    du_rad: Optional[np.ndarray] = None
    if bu_truoc:
        from .lqg.bu_truoc import bu_truoc_bien_dang

        t_arr = points_goc[:, 0]
        q_rad = np.radians(points_goc[:, 1:7])
        buoc_mau = max(0.01, float(t_arr[-1] - t_arr[0]) / 4000.0)
        q_cmd_rad, du_rad = bu_truoc_bien_dang(q_rad, t_arr, buoc_mau_s=buoc_mau)
        points = points_goc.copy()
        points[:, 1:7] = np.degrees(q_cmd_rad)

        kq_bt_pc = kiem_tra_points_firmware(
            points,
            scales_eff,
            step_limit_hz=rates,
            accel_limit_hz_s=accels,
            kiem_tra_dung_cuoi=True,
        )
        kwargs_pf_bt = {"allow_above_hardware": True} if pvt_mode else {}
        pf_bt = traj.preflight_check_batch(points, scales_eff, max_rate=rates, max_accel=accels, **kwargs_pf_bt)
        if (not kq_bt_pc.ok) or (not bool(pf_bt.get("is_valid", False))):
            pts_fit, _ = traj.fit_timing(
                points, scales_eff, interval_us=max(20000, dt_us_thuc_te), max_rate=rates, max_accel=accels, **kwargs_pf_bt
            )
            points = np.asarray(pts_fit, dtype=np.float64)
            t_new = points[:, 0]
            t_scale = float(t_arr[-1]) / max(float(t_new[-1]), 1e-9)
            points_goc = np.column_stack(
                [t_new] + [np.interp(t_new * t_scale, t_arr, points_goc[:, j]) for j in range(1, 7)]
            )
            if but_xuong_planned is not None and len(but_xuong_planned) == len(t_arr):
                but_xuong_planned = (
                    np.interp(t_new * t_scale, t_arr, but_xuong_planned.astype(np.float64)) > 0.5
                )
            r_len = len(t_new) / max(len(t_arr), 1)
            n1_n = max(1, int(round(phase_points[0] * r_len)))
            n3_n = max(1, int(round(phase_points[2] * r_len)))
            n2_n = max(1, len(t_new) + 2 - n1_n - n3_n)
            phase_points = (n1_n, n2_n, n3_n)
            phase_durations_s = tuple(float(x) / max(t_scale, 1e-9) for x in phase_durations_s)  # type: ignore[assignment]
            dt_arr_new = np.diff(points[:, 0])
            if len(dt_arr_new):
                dt_us_used = int(round(float(np.median(dt_arr_new)) * 1_000_000.0))
                dt_us_thuc_te = dt_us_used
            du_rad = np.radians(points[:, 1:7] - points_goc[:, 1:7])
            warnings.append(
                f"Đã giãn nhẹ thời gian sau bù trước ({float(t_arr[-1]):.1f}s -> {float(t_new[-1]):.1f}s) để thỏa giới hạn bước."
            )
        q_min_chk = np.asarray(ts_mod.Q_MIN_DO, dtype=np.float64)
        q_max_chk = np.asarray(ts_mod.Q_MAX_DO, dtype=np.float64)
        if np.any(points[:, 1:7] < q_min_chk - 1e-6) or np.any(points[:, 1:7] > q_max_chk + 1e-6):
            issues.append("Góc sau bù trước biến dạng vượt giới hạn hành trình khớp")
    else:
        points = points_goc.copy()

    q_min = np.asarray(ts_mod.Q_MIN_DO, dtype=np.float64)
    q_max = np.asarray(ts_mod.Q_MAX_DO, dtype=np.float64)
    nu_meta = info.get("non_uniform") or {}
    dz_s = float(nu_meta.get("max_dz_but_xuong_mm", 0.0) or 0.0)
    dxy_s = float(nu_meta.get("max_dxy_but_xuong_mm", 0.0) or 0.0)
    info["so_phan"] = 1
    info["max_dz_s_mm"] = dz_s
    info["max_dxy_s_mm"] = dxy_s
    info["dat_cung_s"] = bool(dz_s <= PEN_DOWN_DZ_TOL_MM and dxy_s <= PEN_DOWN_DXY_TOL_MM)

    pvt_q46_info: Optional[Dict[str, Any]] = None
    if pvt_mode:
        segments = []
        preflight = traj.preflight_check_batch(
            points, scales_eff, max_rate=rates, max_accel=accels, allow_above_hardware=True
        )
        if not bool(preflight.get("is_valid", False)):
            for err in preflight.get("errors", []):
                issues.append(str(err))
        pvt_res = chuyen_doi_va_kiem_pvt_q46(
            points,
            scales_step_per_deg=scales_eff,
            safe_step_rate_hz=spec_nguon.safe_step_rate_hz,
            safe_step_accel_hz_s=spec_nguon.safe_step_accel_hz_s,
            fk_fn=dh_thuan.fk_batch,
            orig_xyz_mm=np.asarray(qd_use.xyz_mm, dtype=np.float64),
            orig_but_xuong=np.asarray(qd_use.but_xuong, dtype=bool),
            but_xuong_planned=np.asarray(but_xuong_planned, dtype=bool),
            phase_points=phase_points,
            nguon_datn=nguon_eff,
            baudrate=spec_nguon.default_baudrate,
            pvt_fw_cap_hz=spec_nguon.pvt_fw_cap_hz,
            queue_cap=spec_nguon.queue_cap,
            dt_target_s=float(dt_us_used) * 1e-6,
        )
        prepacked = list(pvt_res["frames"])
        issues.extend(pvt_res.get("issues") or [])
        pvt_dz_s = float((pvt_res.get("cung_s") or {}).get("max_dz_s_mm", 0.0) or 0.0)
        pvt_dxy_s = float((pvt_res.get("cung_s") or {}).get("max_dxy_s_mm", 0.0) or 0.0)
        info["max_dz_s_mm"] = max(dz_s, pvt_dz_s)
        info["max_dxy_s_mm"] = max(dxy_s, pvt_dxy_s)
        info["dat_cung_s"] = bool(
            info["max_dz_s_mm"] <= PEN_DOWN_DZ_TOL_MM
            and info["max_dxy_s_mm"] <= PEN_DOWN_DXY_TOL_MM
            and (pvt_res.get("cung_s") or {}).get("ok", True)
        )
        info["kiem_2a_fw"] = pvt_res["kiem_python"]
        info["kiem_2a_pc"] = pvt_res["kiem_python"]
        info["oracle_c"] = pvt_res["oracle_c"]
        info["bang_thong"] = pvt_res["bang_thong"]
        info["max_segments_phan"] = int(pvt_res["so_doan"])
        info["timer4_ok"] = True
        info["vuot_timer4"] = False
        info["max_segments_timer4"] = 0
        pvt_q46_info = {
            "so_doan": pvt_res["so_doan"],
            "dt_us": pvt_res["dt_us"],
            "tong_thoi_gian_s": pvt_res["tong_thoi_gian_s"],
            "max_drift_steps": pvt_res["max_drift_steps"],
            "kiem_python": pvt_res["kiem_python"],
            "oracle_c": pvt_res["oracle_c"],
            "bang_thong": pvt_res["bang_thong"],
            "cung_s": pvt_res["cung_s"],
            "q46_dict": pvt_res["q46_dict"],
        }
        gate_ok = bool(pvt_res.get("ok", False)) and (len(prepacked) > 0)
    else:
        try:
            segments = list(traj.to_segments(points, scales_eff, max_rate=rates, max_accel=accels))
        except Exception as exc:
            issues.append(f"Lỗi chuyển đổi segments: {exc}")
            segments = []

        prepacked = proto.segments_array_to_move_payloads(segments, as_list=True) if segments else []
        preflight = traj.preflight_check_batch(points, scales_eff, max_rate=rates, max_accel=accels)
        if not bool(preflight.get("is_valid", False)):
            for err in preflight.get("errors", []):
                issues.append(str(err))

        kq_2a_fw = kiem_tra_points_firmware(
            points,
            scales_eff,
            q_min_deg=q_min,
            q_max_deg=q_max,
            step_limit_hz=FW_STEP_LIMIT_HZ,
            accel_limit_hz_s=FW_ACCEL_LIMIT_HZ_S,
            kiem_tra_dung_cuoi=True,
        )
        kq_2a_pc = kiem_tra_points_firmware(
            points,
            scales_eff,
            q_min_deg=q_min,
            q_max_deg=q_max,
            step_limit_hz=rates,
            accel_limit_hz_s=accels,
            kiem_tra_dung_cuoi=True,
        )
        orc_mv = kiem_tra_move_oracle_c(points, segments, scales=scales_eff, nguon_datn=nguon_eff)
        info["kiem_2a_fw"] = kq_2a_fw.to_dict()
        info["kiem_2a_pc"] = kq_2a_pc.to_dict()
        info["oracle_c"] = orc_mv
        info["max_segments_phan"] = int(len(segments))
        if GIOI_HAN_DOAN_CU:
            info["timer4_ok"] = len(segments) <= MAX_SEGMENTS_TIMER4
            info["vuot_timer4"] = len(segments) > MAX_SEGMENTS_TIMER4
            info["max_segments_timer4"] = int(MAX_SEGMENTS_TIMER4)
        else:
            info["timer4_ok"] = True
            info["vuot_timer4"] = False
            info["max_segments_timer4"] = 0

        if not kq_2a_fw.ok:
            issues.append(f"Lỗi 2a firmware ({kq_2a_fw.so_loi} lỗi): {kq_2a_fw.loi_dau_tien}")
        if not kq_2a_pc.ok:
            issues.append(f"Lỗi 2a PC ({kq_2a_pc.so_loi} lỗi): {kq_2a_pc.loi_dau_tien}")
        if not orc_mv.get("ok"):
            issues.append(f"Oracle C MOVE phát hiện {orc_mv.get('so_loi')} lỗi (idx={orc_mv.get('loi_dau_tien_idx')}, reason={orc_mv.get('first_reason')})")
        gate_ok = kq_2a_fw.ok and kq_2a_pc.ok and bool(orc_mv.get("ok", True)) and (len(segments) > 0)

    adv_issues, adv_warnings = _kiem_tra_an_toan_nang_cao(
        mods, points, scales_eff, rates, accels, interval_us=dt_us_thuc_te
    )
    issues.extend(adv_issues)
    warnings.extend(adv_warnings)

    dt_use_arr = np.diff(points[:, 0])
    thoi_gian_noi_home_s = float(phase_durations_s[0] + phase_durations_s[2])
    thoi_gian_viet_s = (
        float(np.sum(dt_use_arr[but_xuong_planned[:-1]])) if len(dt_use_arr) == len(points) - 1 else 0.0
    )
    thoi_gian_nhac_but_s = max(0.0, float(phase_durations_s[1]) - thoi_gian_viet_s)
    thoi_gian_di_chuyen_s = thoi_gian_nhac_but_s + thoi_gian_noi_home_s
    ok = bool(preflight.get("is_valid", False)) and gate_ok and (len(issues) == 0)

    return KeHoachChay(
        ok=ok,
        points=points,
        points_goc=points_goc,
        but_xuong_planned=but_xuong_planned,
        segments=segments,
        prepacked_payloads=prepacked,
        phase_durations_s=phase_durations_s,
        phase_points=phase_points,
        preflight=dict(preflight),
        issues=issues,
        warnings=warnings,
        info=info,
        bu_truoc=bool(bu_truoc),
        du_bu_truoc_rad=du_rad,
        scales=scales_eff,
        spacing_mm=float(spacing_mm),
        dt_s=float(dt_us_used) * 1e-6,
        dt_us_thuc_te=int(dt_us_used),
        che_do_lap_lich="lap_lich_khong_deu",
        v_max_rps=v_rps_eff,
        a_max_rps2=a_rps2_eff,
        max_rate=rates,
        max_accel=accels,
        thoi_gian_viet_s=thoi_gian_viet_s,
        thoi_gian_nhac_but_s=thoi_gian_nhac_but_s,
        thoi_gian_noi_home_s=thoi_gian_noi_home_s,
        thoi_gian_di_chuyen_s=thoi_gian_di_chuyen_s,
        nguon_datn=nguon_eff,
        kieu_lenh="PVT_Q46" if pvt_mode else "MOVE",
        pvt_q46_info=pvt_q46_info,
    )


def _max_khoang_cach_diem_toi_polyline(pts: np.ndarray, poly: np.ndarray, chunk_p: int = 512, chunk_s: int = 512) -> float:
    """Tính max_{p in pts} min_{q in polyline(poly)} ||p - q||_2 trong không gian D chiều (tăng tốc cKDTree cho chuỗi dài)."""
    if len(pts) == 0 or len(poly) < 2:
        return 0.0
    a_all = poly[:-1]  # (S, D)
    ab_all = poly[1:] - a_all  # (S, D)
    ab2_all = np.sum(ab_all * ab_all, axis=1)
    n_seg = len(a_all)

    # Nhanh bằng cKDTree khi cặp điểm × đoạn lớn (hợp nhất chia nhỏ đoạn dài để không sót ứng viên)
    if len(pts) * n_seg > 2_000_000:
        from scipy.spatial import cKDTree  # type: ignore

        seg_lens = np.sqrt(ab2_all)
        max_sub_len = 1.0
        short_mask = seg_lens <= max_sub_len
        if np.all(short_mask):
            mid_arr = np.ascontiguousarray(a_all + 0.5 * ab_all, dtype=np.float64)
            seg_map = np.arange(n_seg, dtype=np.int64)
        else:
            short_idx = np.flatnonzero(short_mask)
            mids_parts: List[np.ndarray] = []
            idx_parts: List[np.ndarray] = []
            if len(short_idx):
                mids_parts.append(a_all[short_idx] + 0.5 * ab_all[short_idx])
                idx_parts.append(short_idx)
            for s_idx in np.flatnonzero(~short_mask):
                slen = float(seg_lens[s_idx])
                n_sub = max(2, min(64, int(math.ceil(slen / max_sub_len))))
                fracs = (np.arange(n_sub, dtype=np.float64) + 0.5) / float(n_sub)
                mids_parts.append(a_all[s_idx][None, :] + fracs[:, None] * ab_all[s_idx][None, :])
                idx_parts.append(np.full(n_sub, s_idx, dtype=np.int64))
            mid_arr = np.ascontiguousarray(np.vstack(mids_parts), dtype=np.float64)
            seg_map = np.concatenate(idx_parts)
        tree = cKDTree(mid_arr)
        k_nn = min(32, len(mid_arr))

        max_d2 = 0.0
        for start_p in range(0, len(pts), 2048):
            p = pts[start_p : start_p + 2048]
            _, nn_idx = tree.query(p, k=k_nn)
            if k_nn == 1:
                nn_idx = nn_idx[:, None]
            cand_segs = seg_map[nn_idx]  # (Bp, k_nn)
            a = a_all[cand_segs]  # (Bp, k_nn, D)
            ab = ab_all[cand_segs]
            ab2 = ab2_all[cand_segs]
            ab2_safe = np.where(ab2 > 1e-18, ab2, 1.0)
            ap = p[:, None, :] - a
            t = np.sum(ap * ab, axis=2) / ab2_safe
            t = np.clip(t, 0.0, 1.0)
            t = np.where(ab2 > 1e-18, t, 0.0)
            closest = a + t[:, :, None] * ab
            d2 = np.sum((p[:, None, :] - closest) ** 2, axis=2)
            m = float(np.max(np.min(d2, axis=1)))
            if m > max_d2:
                max_d2 = m
        return math.sqrt(max_d2)

    max_d2 = 0.0
    for start_p in range(0, len(pts), chunk_p):
        p = pts[start_p : start_p + chunk_p]  # (Bp, D)
        best_d2 = np.full(len(p), np.inf, dtype=np.float64)
        for start_s in range(0, n_seg, chunk_s):
            a = a_all[start_s : start_s + chunk_s]  # (Bs, D)
            ab = ab_all[start_s : start_s + chunk_s]
            ab2 = ab2_all[start_s : start_s + chunk_s]
            ab2_safe = np.where(ab2 > 1e-18, ab2, 1.0)

            ap = p[:, None, :] - a[None, :, :]  # (Bp, Bs, D)
            t = np.sum(ap * ab[None, :, :], axis=2) / ab2_safe[None, :]
            t = np.clip(t, 0.0, 1.0)
            t = np.where(ab2[None, :] > 1e-18, t, 0.0)
            closest = a[None, :, :] + t[:, :, None] * ab[None, :, :]
            d2 = np.sum((p[:, None, :] - closest) ** 2, axis=2)
            best_d2 = np.minimum(best_d2, np.min(d2, axis=1))
        m = float(np.max(best_d2))
        if m > max_d2:
            max_d2 = m
    return math.sqrt(max_d2)


def _fk_va_nghieng(q_deg: np.ndarray, dh_thuan: Any, chunk: int = 4096) -> Tuple[np.ndarray, np.ndarray]:
    """Tính tọa độ TCP (mm) và góc nghiêng trục bút so với -Z (độ) theo khối tiết kiệm RAM."""
    n = len(q_deg)
    xyz = np.empty((n, 3), dtype=np.float64)
    tilt_deg = np.empty(n, dtype=np.float64)
    for start in range(0, n, chunk):
        end = min(n, start + chunk)
        q_rad = np.radians(q_deg[start:end])
        t_mats = dh_thuan.fk_batch(q_rad, return_full=True)
        xyz[start:end] = t_mats[:, :3, 3]
        cos_t = np.clip(-t_mats[:, 2, 2], -1.0, 1.0)
        tilt_deg[start:end] = np.degrees(np.arccos(cos_t))
    return xyz, tilt_deg


def do_sai_so_hinh_hoc_quy_dao(
    q_goc_deg: np.ndarray,
    q_moi_deg: np.ndarray,
    *,
    but_xuong_goc: Optional[np.ndarray] = None,
    but_xuong_moi: Optional[np.ndarray] = None,
    dh_thuan: Any = None,
    nguon_datn: Optional[str] = None,
) -> Dict[str, float]:
    """Đo sai số hình học giữa đường đi Q cũ và Q sau lập lịch không giãn đều (XYZ mm, Q độ, Z mm, nghiêng độ)."""
    if dh_thuan is None:
        dh_thuan = nap_modules_nguon(nguon_datn)["dh_thuan"]
    q_old = np.asarray(q_goc_deg, dtype=np.float64)
    q_new = np.asarray(q_moi_deg, dtype=np.float64)

    q_new_to_old = _max_khoang_cach_diem_toi_polyline(q_new, q_old)
    q_old_to_new = _max_khoang_cach_diem_toi_polyline(q_old, q_new)
    max_err_q_deg = max(q_new_to_old, q_old_to_new)

    xyz_old, tilt_old = _fk_va_nghieng(q_old, dh_thuan)
    xyz_new, tilt_new = _fk_va_nghieng(q_new, dh_thuan)

    d_new_to_old = _max_khoang_cach_diem_toi_polyline(xyz_new, xyz_old)
    d_old_to_new = _max_khoang_cach_diem_toi_polyline(xyz_old, xyz_new)
    max_err_all = max(d_new_to_old, d_old_to_new)

    pd_old = np.asarray(but_xuong_goc, dtype=bool) if but_xuong_goc is not None else np.ones(len(q_old), dtype=bool)
    pd_new = np.asarray(but_xuong_moi, dtype=bool) if but_xuong_moi is not None else np.ones(len(q_new), dtype=bool)

    if np.any(pd_old) and np.any(pd_new):
        xyz_old_pd = xyz_old[pd_old]
        xyz_new_pd = xyz_new[pd_new]
        d_pd_1 = _max_khoang_cach_diem_toi_polyline(xyz_new_pd, xyz_old_pd)
        d_pd_2 = _max_khoang_cach_diem_toi_polyline(xyz_old_pd, xyz_new_pd)
        max_err_pd = max(d_pd_1, d_pd_2)

        z_old_max = float(np.max(xyz_old_pd[:, 2]))
        z_new_max = float(np.max(xyz_new_pd[:, 2]))
        z_old_min = float(np.min(xyz_old_pd[:, 2]))
        z_new_min = float(np.min(xyz_new_pd[:, 2]))
        z_lech = max(abs(z_new_max - z_old_max), abs(z_new_min - z_old_min))
    else:
        max_err_pd = 0.0
        z_old_max = 0.0
        z_new_max = 0.0
        z_lech = 0.0

    tilt_old_max = float(np.max(tilt_old))
    tilt_new_max = float(np.max(tilt_new))

    return {
        "max_err_q_deg": float(max_err_q_deg),
        "max_new_to_old_mm": float(d_new_to_old),
        "max_old_to_new_mm": float(d_old_to_new),
        "max_err_xyz_mm": float(max_err_all),
        "max_err_xyz_but_xuong_mm": float(max_err_pd),
        "z_but_xuong_cu_max_mm": float(z_old_max),
        "z_but_xuong_moi_max_mm": float(z_new_max),
        "z_but_xuong_lech_mm": float(z_lech),
        "tilt_cu_max_deg": float(tilt_old_max),
        "tilt_moi_max_deg": float(tilt_new_max),
        "tilt_lech_deg": float(abs(tilt_new_max - tilt_old_max)),
    }


def do_toc_do_dau_but_tren_giay(
    points_d2: np.ndarray,
    but_xuong_d2: np.ndarray,
    *,
    z_max_giay_mm: Optional[float] = None,
    dh_thuan: Any = None,
    chunk: int = 4096,
) -> Dict[str, float]:
    """Đo tốc độ đầu bút TRÊN GIẤY khi bút xuống (max, p95, TB theo thời gian, mm/s).

    - `points_d2`: mảng (N, 7) [t_s, q1..q6_deg] của pha viết `d2`.
    - `but_xuong_d2`: mặt nạ bool (N,) tương ứng `points_d2`.
    - `z_max_giay_mm`: nếu truyền (ví dụ max(Z_qd[but_xuong]) + 1,0 mm), lọc bỏ mọi điểm chuyển tiếp
      cao hơn mặt giấy (giúp so công bằng `fit_timing` khi `np.interp` bị lem nhãn bút xuống).
    """
    pts = np.asarray(points_d2, dtype=np.float64)
    pd = np.asarray(but_xuong_d2, dtype=bool)
    if pts.ndim != 2 or pts.shape[1] != 7 or len(pts) < 2 or len(pd) != len(pts):
        return {
            "v_giay_max_mm_s": 0.0,
            "v_giay_p95_mm_s": 0.0,
            "v_giay_tb_mm_s": 0.0,
            "so_doan_but_xuong": 0,
            "tong_chieu_dai_giay_mm": 0.0,
            "tong_thoi_gian_but_xuong_s": 0.0,
        }

    dh = dh_thuan if dh_thuan is not None else nap_modules_nguon(None)["dh_thuan"]
    n = len(pts)
    xyz = np.empty((n, 3), dtype=np.float64)
    for start in range(0, n, chunk):
        end = min(n, start + chunk)
        xyz[start:end] = dh.fk_batch(np.radians(pts[start:end, 1:7]))

    dt = np.diff(pts[:, 0])
    dist = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
    mask = pd[:-1] & pd[1:] & (dt > 1e-9)
    if z_max_giay_mm is not None:
        z_lim = float(z_max_giay_mm)
        mask &= (xyz[:-1, 2] <= z_lim) & (xyz[1:, 2] <= z_lim)

    if not np.any(mask):
        return {
            "v_giay_max_mm_s": 0.0,
            "v_giay_p95_mm_s": 0.0,
            "v_giay_tb_mm_s": 0.0,
            "so_doan_but_xuong": 0,
            "tong_chieu_dai_giay_mm": 0.0,
            "tong_thoi_gian_but_xuong_s": 0.0,
        }

    dt_pd = dt[mask]
    dist_pd = dist[mask]
    v_pd = dist_pd / dt_pd
    tot_t = float(np.sum(dt_pd))
    tot_l = float(np.sum(dist_pd))

    return {
        "v_giay_max_mm_s": float(np.max(v_pd)),
        "v_giay_p95_mm_s": float(np.percentile(v_pd, 95.0)),
        "v_giay_tb_mm_s": float(tot_l / max(tot_t, 1e-12)),
        "so_doan_but_xuong": int(len(v_pd)),
        "tong_chieu_dai_giay_mm": tot_l,
        "tong_thoi_gian_but_xuong_s": tot_t,
    }


def do_toc_do_video_nguon(qd: QuyDao) -> Dict[str, float]:
    """Đo tốc độ viết thật từ thời gian video nguồn (`qd.t_s`, `qd.xyz_mm`) khi bút xuống (p50, p95, TB, max mm/s)."""
    dt = np.diff(np.asarray(qd.t_s, dtype=np.float64))
    xyz = np.asarray(qd.xyz_mm, dtype=np.float64)
    pd = np.asarray(qd.but_xuong, dtype=bool)
    dist = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
    # Lọc bỏ đoạn trùng/nhiễu dt <= 1e-4 s (ví dụ dt=5e-6s trong nguồn V42.4)
    mask = pd[:-1] & pd[1:] & (dt > 1e-4)
    if not np.any(mask):
        return {
            "v_video_p50_mm_s": 0.0,
            "v_video_p95_mm_s": 0.0,
            "v_video_tb_mm_s": 0.0,
            "v_video_max_mm_s": 0.0,
            "so_doan_video_but_xuong": 0,
        }
    dt_pd = dt[mask]
    dist_pd = dist[mask]
    v_pd = dist_pd / dt_pd
    return {
        "v_video_p50_mm_s": float(np.percentile(v_pd, 50.0)),
        "v_video_p95_mm_s": float(np.percentile(v_pd, 95.0)),
        "v_video_tb_mm_s": float(np.sum(dist_pd) / max(float(np.sum(dt_pd)), 1e-12)),
        "v_video_max_mm_s": float(np.max(v_pd)),
        "so_doan_video_but_xuong": int(len(v_pd)),
    }


def do_sai_so_but_xuong_theo_s(
    qd: QuyDao,
    points_d2: np.ndarray,
    *,
    scales: Sequence[float] = SCALES_STEP_PER_DEG,
    dh_thuan: Any = None,
) -> Dict[str, float]:
    """Đo chính xác max |dZ| và max |dXY| CHỈ trong đoạn bút xuống tại CÙNG tham số cung khớp `s`.

    So sánh đường gấp khúc khớp nguồn chính xác `exact_Q(s)` với đường gấp khúc sau lập lịch `Q_moi(s)`
    (cả trước lẫn sau lượng tử hóa STEP nguyên STM32).
    """
    if qd.q_deg is None:
        raise ValueError("QuyDao chưa có q_deg")
    dh = dh_thuan if dh_thuan is not None else nap_modules_nguon(None)["dh_thuan"]
    sc = np.asarray(scales, dtype=np.float64)
    q_u, _, seg_pd, ds, _ = _loc_nut_trung(np.asarray(qd.q_deg, dtype=np.float64), np.asarray(qd.but_xuong, dtype=bool), sc)
    if len(q_u) < 2 or len(ds) == 0 or not np.any(seg_pd):
        return {
            "max_dz_but_xuong_mm": 0.0,
            "max_dxy_but_xuong_mm": 0.0,
            "max_dxyz_but_xuong_mm": 0.0,
            "max_dz_step_quant_mm": 0.0,
            "max_dxy_step_quant_mm": 0.0,
            "z_exact_min_mm": 0.0,
            "z_exact_max_mm": 0.0,
            "z_moi_min_mm": 0.0,
            "z_moi_max_mm": 0.0,
        }

    s_knots = np.concatenate([[0.0], np.cumsum(ds)])
    pts_arr = np.asarray(points_d2, dtype=np.float64)
    q_m = pts_arr[:, 1:7]

    # Chiếu từng mẫu q_m lên các đoạn gần nhất của q_u để khôi phục s_eval đơn điệu
    p_u = q_u * sc[None, :]
    dp = np.diff(p_u, axis=0)
    dp2 = np.sum(dp * dp, axis=1)
    s_eval = np.zeros(len(q_m), dtype=np.float64)
    k_cur = 0
    n_seg = len(ds)
    for m in range(1, len(q_m)):
        pm = q_m[m] * sc
        best_k = k_cur
        best_a = 0.0
        best_e = float("inf")
        k_hi = min(n_seg, k_cur + 24)
        for k in range(k_cur, k_hi):
            denom = float(dp2[k])
            a = float(np.clip(np.dot(pm - p_u[k], dp[k]) / denom, 0.0, 1.0)) if denom > 1e-18 else 0.0
            diff = pm - (p_u[k] + a * dp[k])
            err = float(np.dot(diff, diff))
            if err < best_e:
                best_e = err
                best_k = k
                best_a = a
                if err < 1e-8:
                    break
        k_cur = best_k
        s_eval[m] = s_knots[best_k] + best_a * ds[best_k]
    s_eval = np.maximum.accumulate(s_eval)

    s_grid = _tao_luoi_s_but_xuong(seg_pd, s_knots, n_sub=10)
    q_exact = np.column_stack([np.interp(s_grid, s_knots, q_u[:, j]) for j in range(6)])
    q_moi_at_s = np.column_stack([np.interp(s_grid, s_eval, q_m[:, j]) for j in range(6)])
    q_quant = np.rint(q_m * sc[None, :]) / sc[None, :]
    q_quant_at_s = np.column_stack([np.interp(s_grid, s_eval, q_quant[:, j]) for j in range(6)])

    n_g = len(s_grid)
    xyz_e = np.empty((n_g, 3), dtype=np.float64)
    xyz_t = np.empty((n_g, 3), dtype=np.float64)
    xyz_q = np.empty((n_g, 3), dtype=np.float64)
    for st in range(0, n_g, 4096):
        en = min(n_g, st + 4096)
        xyz_e[st:en] = dh.fk_batch(np.radians(q_exact[st:en]))
        xyz_t[st:en] = dh.fk_batch(np.radians(q_moi_at_s[st:en]))
        xyz_q[st:en] = dh.fk_batch(np.radians(q_quant_at_s[st:en]))

    dz = np.abs(xyz_t[:, 2] - xyz_e[:, 2])
    dxy = np.linalg.norm(xyz_t[:, :2] - xyz_e[:, :2], axis=1)
    dxyz = np.linalg.norm(xyz_t - xyz_e, axis=1)
    dz_q = np.abs(xyz_q[:, 2] - xyz_e[:, 2])
    dxy_q = np.linalg.norm(xyz_q[:, :2] - xyz_e[:, :2], axis=1)

    return {
        "max_dz_but_xuong_mm": float(np.max(dz)),
        "max_dxy_but_xuong_mm": float(np.max(dxy)),
        "max_dxyz_but_xuong_mm": float(np.max(dxyz)),
        "max_dz_step_quant_mm": float(np.max(dz_q)),
        "max_dxy_step_quant_mm": float(np.max(dxy_q)),
        "z_exact_min_mm": float(np.min(xyz_e[:, 2])),
        "z_exact_max_mm": float(np.max(xyz_e[:, 2])),
        "z_moi_min_mm": float(np.min(xyz_t[:, 2])),
        "z_moi_max_mm": float(np.max(xyz_t[:, 2])),
    }
