"""Lớp điều khiển không giao diện (headless) cho TOOL_TICH_HOP.

Chức năng:
- Nạp chỉ-đọc các module từ giao_dien_dieu_khien_stm32/modules/ dưới namespace cô lập.
- Kiểm tra khả thi và lập lịch quỹ đạo trực tiếp từ QuyDao trong RAM (KHÔNG qua Excel).
- Hỗ trợ tùy chọn bù trước biến dạng đàn hồi (tich_hop.lqg.bu_truoc, mặc định TẮT).
- Đóng gói khung ARM / MOVE / SET_CTRL_MODE (=22) qua tich_hop/stm32_link.py và protocol.py.
- Hỗ trợ chế độ GIẢ LẬP (không mở cổng COM) lẫn chế độ COM thật (nếu pyserial có sẵn và người dùng mở).
- Đọc và so sánh nhiều file log thực nghiệm run_*.jsonl chỉ dùng tín hiệu encoder (KHÔNG IMU; PSD e_v 1-100 Hz).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import ctypes
import importlib.util
import json
from pathlib import Path
import re
import struct
import sys
import threading
import time
import types
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

from .nguon_dong_hoc import (
    DEFAULT_PAPER_CENTER_V461_MM,
    NGUON_DATN_MAC_DINH,
    V461_PVT_FW_CAP_HZ,
    V461_SAFE_MOTOR_ACCEL_RPS2_45V,
    V461_SAFE_MOTOR_RPS_45V,
    chuan_hoa_nguon_datn,
    lay_thong_so_nguon,
    nap_modules_nguon,
)
from .quy_dao import QuyDao
from .stm32_link import (
    CHE_DO,
    CTRL_FLAG_IMAGE_B,
    ROBOT_CTRL_MODE,
    ROBOT_CTRL_STATUS,
    ROBOT_CTRL_STATUS_LEN,
    ROBOT_CTRL_STATUS_LEN_V17,
    ROBOT_CTRL_STATUS_REPLY,
    SET_CTRL_MODE,
    TELEM_CTRL,
    TelemetryDecoder,
    TelemetryLog,
    ctrl_mode_v461_frame,
    ctrl_status_reply_v461_frame,
    ctrl_status_v461_frame,
    decode_ctrl_status_v461,
    decode_ctrl_status_v461_frame,
    decode_telem20,
    decode_telem21,
    encode_ctrl_status_v461_payload,
    set_ctrl_mode_frame,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
TOOL_ROOT = Path(__file__).resolve().parents[1]
GIAO_DIEN_ROOT = REPO_ROOT / "giao_dien_dieu_khien_stm32"

RATIOS: Tuple[int, ...] = (18, 70, 100, 33, 21, 1)
DEFAULT_SPACING_MM: float = 2.0
DEFAULT_DT_S: float = 0.02
FAST_DEFAULT_DT_S: float = 0.01


def LAM_MIN_DESCARTES_BAT() -> bool:
    """C25: làm mịn Descartes trước lập lịch, mặc định BẬT; đặt TOOL_TICH_HOP_LAM_MIN=0 để tắt (so sánh)."""
    import os
    return os.environ.get("TOOL_TICH_HOP_LAM_MIN", "1").strip() not in ("0", "false", "False", "")
SMOOTH_DEFAULT_DT_S: float = 0.02
SMOOTH_DEFAULT_TJ_S: float = 0.1
DEFAULT_EXCEL_CYCLE_DT_S: float = 0.03
MAX_SEGMENTS_TIMER4_PER_PART: int = 28500
FIT_TIMING_DT_CANDIDATES_US: Tuple[int, ...] = (20000, 22000, 25000, 28000, 30000, 35000, 40000, 45000, 50000, 60000)
PEN_DOWN_S_DZ_MAX_MM: float = 0.020
PEN_DOWN_S_DXY_MAX_MM: float = 0.050

UART_FRAME_OVERHEAD_BYTES: int = 8  # SOF(2) + kind(1) + seq(1) + len(2) + CRC16(2)
MOVE_FRAME_BYTES: int = UART_FRAME_OVERHEAD_BYTES + 28  # 36 B
ACK_FRAME_BYTES: int = UART_FRAME_OVERHEAD_BYTES  # 8 B
TELEM21_FRAME_BYTES: int = UART_FRAME_OVERHEAD_BYTES + 116  # 124 B
STATUS_FRAME_BYTES: int = UART_FRAME_OVERHEAD_BYTES + 57  # 65 B
ORACLE_DLL_PATH: Path = TOOL_ROOT / "results" / "codex_tang_toc_20261215" / "move_oracle.dll"

_GD_LOCK = threading.RLock()
_GD_MODS: Optional[Dict[str, Any]] = None


def _load_giao_dien_modules(nguon_datn: Optional[str] = None) -> Dict[str, Any]:
    """Nạp chỉ-đọc các module lõi theo nguồn DATN (`'v461'` mặc định hoặc `'datn_v1'`) không ghi `__pycache__`."""
    return nap_modules_nguon(nguon_datn)


_V461_SPEC_DEF = lay_thong_so_nguon("v461")
MOTOR_STEP_PULSES_PER_REV: float = float(_V461_SPEC_DEF.pulses_per_rev)
SCALES_STEP_PER_DEG: Tuple[float, ...] = tuple(_V461_SPEC_DEF.scales_step_per_deg)
SAFE_MOTOR_RPS_45V: Tuple[float, ...] = tuple(_V461_SPEC_DEF.safe_motor_rps)
SAFE_MOTOR_ACCEL_RPS2_45V: Tuple[float, ...] = tuple(_V461_SPEC_DEF.safe_motor_accel_rps2)
SAFE_STEP_RATE_HZ_45V: Tuple[int, ...] = tuple(_V461_SPEC_DEF.safe_step_rate_hz)
SAFE_STEP_ACCEL_HZ_S_45V: Tuple[int, ...] = tuple(_V461_SPEC_DEF.safe_step_accel_hz_s)
DEFAULT_BAUDRATE: int = int(_V461_SPEC_DEF.default_baudrate)
BAUDRATE_CHOICES: Tuple[str, ...] = tuple(_V461_SPEC_DEF.baudrate_choices)
SERIAL_FORMAT: str = "8N1"
QUEUE_CAP_MAC_DINH: int = int(_V461_SPEC_DEF.queue_cap)

# Giá trị đại diện K1 & trần max NEMA23 @ 45V (không còn dùng 125/50 không an toàn!)
DEFAULT_VMAX_RPS: float = float(SAFE_MOTOR_RPS_45V[0])
DEFAULT_AMAX_RPS2: float = float(SAFE_MOTOR_ACCEL_RPS2_45V[0])
CAP_VMAX_RPS: float = float(max(SAFE_MOTOR_RPS_45V))
CAP_AMAX_RPS2: float = float(max(SAFE_MOTOR_ACCEL_RPS2_45V))
DEFAULT_MAX_RATE: int = int(SAFE_STEP_RATE_HZ_45V[0])
DEFAULT_MAX_ACCEL: int = int(SAFE_STEP_ACCEL_HZ_S_45V[0])
CAP_MAX_RATE: int = int(max(SAFE_STEP_RATE_HZ_45V))
CAP_MAX_ACCEL: int = int(max(SAFE_STEP_ACCEL_HZ_S_45V))
BAUDRATE_SOURCE: str = (
    f"TOOL_TICH_HOP/nguon_v461/python/modules/protocol.py & firmware/main.c "
    f"(mặc định {DEFAULT_BAUDRATE} {SERIAL_FORMAT}, hỗ trợ {', '.join(BAUDRATE_CHOICES)}, queue={QUEUE_CAP_MAC_DINH})"
)
LIMITS_SOURCE: str = (
    f"Nguồn v461 (4000 xung/vòng, NEMA23 @ 45V an toàn từng khớp): "
    f"v={list(SAFE_MOTOR_RPS_45V)} v/s, a={list(SAFE_MOTOR_ACCEL_RPS2_45V)} v/s²; "
    f"PVT Q46 trần FW J1-3 200kHz / J4-6 50kHz; MOVE trần FW 50kHz / 20k step/s² (=5 v/s²)"
)


def _normalize_axis_limits(val: int | Sequence[int], label: str) -> Tuple[int, ...]:
    if isinstance(val, (int, float, np.integer, np.floating)):
        v = int(round(float(val)))
        return (v,) * 6
    seq = list(val)
    if len(seq) != 6:
        raise ValueError(f"{label} phải có đúng 6 phần tử, nhận {len(seq)}")
    return tuple(int(round(float(x))) for x in seq)


@dataclass
class KeHoachChay:
    """Kết quả kiểm tra khả thi & lập lịch quỹ đạo trong RAM (không qua Excel)."""

    ok: bool
    points: np.ndarray
    points_goc: np.ndarray
    but_xuong_planned: np.ndarray
    segments: List[Tuple[int, Tuple[int, int, int, int, int, int]]]
    prepacked_payloads: List[bytes]
    phase_durations_s: Tuple[float, float, float]
    phase_points: Tuple[int, int, int]
    preflight: Dict[str, Any]
    issues: List[str] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)
    info: Dict[str, Any] = field(default_factory=dict)
    bu_truoc: bool = False
    du_bu_truoc_rad: Optional[np.ndarray] = None
    scales: Tuple[float, ...] = SCALES_STEP_PER_DEG
    spacing_mm: float = DEFAULT_SPACING_MM
    dt_s: float = DEFAULT_DT_S
    dt_us_thuc_te: int = 20000
    che_do_lap_lich: str = "fit_timing"
    v_max_rps: float = DEFAULT_VMAX_RPS
    a_max_rps2: float = DEFAULT_AMAX_RPS2
    max_rate: Tuple[int, ...] = (DEFAULT_MAX_RATE,) * 6
    max_accel: Tuple[int, ...] = (DEFAULT_MAX_ACCEL,) * 6
    thoi_gian_viet_s: float = 0.0
    thoi_gian_nhac_but_s: float = 0.0
    thoi_gian_noi_home_s: float = 0.0
    thoi_gian_di_chuyen_s: float = 0.0
    nguon_datn: str = NGUON_DATN_MAC_DINH
    kieu_lenh: str = "MOVE"
    pvt_q46_info: Optional[Dict[str, Any]] = None

    @property
    def duration_s(self) -> float:
        if self.points is None or len(self.points) == 0:
            return 0.0
        return float(self.points[-1, 0])

    @property
    def n_points(self) -> int:
        return 0 if self.points is None else int(len(self.points))

    @property
    def n_segments(self) -> int:
        if self.kieu_lenh == "PVT_Q46" and self.prepacked_payloads:
            return len(self.prepacked_payloads)
        return len(self.segments)


def _kiem_tra_an_toan_nang_cao(
    mods: Dict[str, Any],
    checked: np.ndarray,
    scales: Tuple[float, ...],
    rates: Tuple[int, ...],
    accels: Tuple[int, ...],
    interval_us: int = 20000,
) -> Tuple[List[str], List[str]]:
    """Chạy 5 bước kiểm tra an toàn nâng cao khớp realtime.py L6435-6518."""
    issues: List[str] = []
    warnings: List[str] = []
    traj = mods["trajectory"]
    dh_thuan = mods["dh_thuan"]
    dh_nghich = mods["dh_nghich"]

    try:
        jerk_res = traj.preflight_jerk_accel_feasibility_check(
            checked, scales, max_rate=rates, max_accel=accels, interval_us=int(interval_us)
        )
        if not jerk_res.get("feasible", True):
            raw_issues = jerk_res.get("issues", [])
            if raw_issues:
                warnings.append("Khả thi jerk: " + "; ".join(str(w) for w in raw_issues[:2]))
    except Exception as exc:
        warnings.append(f"Bỏ qua kiểm tra jerk: {exc}")

    try:
        q_rad = np.radians(checked[:, 1:7])
        ws_res = dh_thuan.check_workspace_and_self_collision_batch(q_rad)
        if not ws_res.get("all_in_workspace", True):
            warnings.append("Điểm quỹ đạo tiếp cận biên vùng làm việc")
        if not ws_res.get("all_no_self_collision", True):
            warnings.append("Cấu hình góc khớp gần khoảng cách tối thiểu liên đốt")
    except Exception as exc:
        warnings.append(f"Bỏ qua kiểm tra vùng làm việc: {exc}")

    if hasattr(traj, "couple_axis_time_scaling_envelope"):
        try:
            couple_res = traj.couple_axis_time_scaling_envelope(
                checked,
                steps_per_degree=scales,
                max_rate=max(rates) if rates else DEFAULT_MAX_RATE,
                max_accel=max(accels) if accels else DEFAULT_MAX_ACCEL,
            )
            s_t = float(couple_res.get("scale_factor", 1.0))
            if s_t > 1.001:
                b_axis = couple_res.get("bottleneck_axis", 1)
                l_factor = couple_res.get("limiting_factor", "velocity")
                warnings.append(f"Khuyến nghị co giãn đa trục: s_t={s_t:.2f}x (trục J{b_axis} nghẽn {l_factor})")
        except Exception as exc:
            warnings.append(f"Bỏ qua kiểm tra co giãn đa trục: {exc}")

    try:
        step = max(1, len(checked) // 50)
        q_rad_sub = np.radians(checked[::step, 1:7])
        null_res = dh_nghich.nullspace_joint_limit_avoidance_batch(q_rad_sub, k_limit=1.0, k_sing=0.5)
        is_feasible = null_res.get("is_feasible", True)
        if hasattr(is_feasible, "all") and not is_feasible.all():
            warnings.append("Góc khớp đạt lân cận giới hạn hành trình")
    except Exception as exc:
        warnings.append(f"Bỏ qua kiểm tra không gian rỗng: {exc}")

    try:
        step = max(1, len(checked) // 20)
        q_sub_rad = np.radians(checked[::step, 1:7])
        dq_res = dh_thuan.fk_dual_quaternion_batch(q_sub_rad)
        feas_res = dh_nghich.ik_branch_feasibility_and_dwell_margin_batch(dq_res["rot"], dq_res["pos"])
        if np.any(feas_res.get("is_wrist_singular", False)):
            warnings.append("Cảnh báo lề kỳ dị cổ tay |sin(q5)| thấp")
        if np.any(feas_res.get("is_elbow_singular", False)):
            warnings.append("Cảnh báo lề kỳ dị khuỷu tay |sin(q3)| thấp")
        if np.any(feas_res.get("is_shoulder_singular", False)):
            warnings.append("Cảnh báo lề kỳ dị vai")
        tau_sub = dh_thuan.jacobian_transpose_wrench_batch(
            q_sub_rad, np.array([0.0, 0.0, -10.0, 0.0, 0.0, 0.0])
        )
        if np.max(np.abs(tau_sub)) > 50000.0:
            warnings.append(f"Tải mô-men tĩnh khớp cao ({float(np.max(np.abs(tau_sub))):.0f} N·mm)")
    except Exception as exc:
        warnings.append(f"Bỏ qua kiểm tra kỳ dị/mô-men: {exc}")

    return issues, warnings


def _uoc_luong_but_xuong_planned(
    mods: Dict[str, Any],
    points: np.ndarray,
    qd: QuyDao,
    phase_points: Tuple[int, int, int],
) -> np.ndarray:
    """Xác định mặt nạ bool but_xuong trên quỹ đạo đã lập lịch dựa theo pha d2 và cao độ TCP."""
    n = len(points)
    mask = np.zeros(n, dtype=bool)
    n1, n2, _ = phase_points
    if n2 <= 0:
        return mask
    start_d2 = max(0, min(n, int(n1) - 1 if n1 > 0 else 0))
    end_d2 = max(start_d2, min(n, start_d2 + int(n2)))
    z_pen_down = float(np.median(qd.xyz_mm[qd.but_xuong, 2])) if np.any(qd.but_xuong) else float(np.min(qd.xyz_mm[:, 2]))
    z_pen_up = float(np.median(qd.xyz_mm[~qd.but_xuong, 2])) if np.any(~qd.but_xuong) else z_pen_down + 10.0
    z_thresh = 0.5 * (z_pen_down + z_pen_up) if z_pen_up > z_pen_down + 0.5 else z_pen_down + 1.5
    tcp_d2 = mods["dh_thuan"].fk_batch(np.radians(points[start_d2:end_d2, 1:7]))
    mask[start_d2:end_d2] = tcp_d2[:, 2] <= z_thresh
    return mask


def _tao_ke_hoach_loi(
    *,
    issues: List[str],
    warnings: List[str],
    info: Dict[str, Any],
    bu_truoc: bool,
    spacing_mm: float,
    dt_s: float,
    dt_us_thuc_te: int,
    che_do_lap_lich: str,
    v_max_rps: float,
    a_max_rps2: float,
    rates: Tuple[int, ...],
    accels: Tuple[int, ...],
    nguon_datn: str = NGUON_DATN_MAC_DINH,
    kieu_lenh: str = "MOVE",
    scales: Tuple[float, ...] = SCALES_STEP_PER_DEG,
) -> KeHoachChay:
    return KeHoachChay(
        ok=False,
        points=np.empty((0, 7), dtype=np.float64),
        points_goc=np.empty((0, 7), dtype=np.float64),
        but_xuong_planned=np.empty((0,), dtype=bool),
        segments=[],
        prepacked_payloads=[],
        phase_durations_s=(0.0, 0.0, 0.0),
        phase_points=(0, 0, 0),
        preflight={"is_valid": False, "errors": list(issues)},
        issues=issues,
        warnings=warnings,
        info=info,
        bu_truoc=bool(bu_truoc),
        scales=scales,
        spacing_mm=float(spacing_mm),
        dt_s=float(dt_s),
        dt_us_thuc_te=int(dt_us_thuc_te),
        che_do_lap_lich=str(che_do_lap_lich),
        v_max_rps=float(v_max_rps),
        a_max_rps2=float(a_max_rps2),
        max_rate=rates,
        max_accel=accels,
        nguon_datn=str(nguon_datn),
        kieu_lenh=str(kieu_lenh),
    )


def _lap_lich_fit_timing_da_phan(
    *,
    mods: Dict[str, Any],
    qd_use: QuyDao,
    rates: Tuple[int, ...],
    accels: Tuple[int, ...],
    dt_us_cfg: int,
    scales: Tuple[float, ...] = SCALES_STEP_PER_DEG,
    max_seg_part: int = MAX_SEGMENTS_TIMER4_PER_PART,
) -> Tuple[np.ndarray, Tuple[float, float, float], Tuple[int, int, int], np.ndarray, Dict[str, Any], List[str]]:
    """Lập lịch `fit_timing`: khi `GIOI_HAN_DOAN_CU=False` (mặc định), không chia phần chỉ vì 29 000 đoạn;
    chỉ chia nhiều phần khi chạm ngưỡng mảng nội bộ PC (100 000 mẫu) hoặc cổng cung `s` bút xuống (`|dZ| <= 0,020 mm`, `|dXY| <= 0,050 mm`).
    """
    from .kiem_move_firmware import kiem_tra_points_firmware
    from .lap_lich_khong_deu import GIOI_HAN_DOAN_CU, MAX_SEGMENTS_TIMER4, do_sai_so_but_xuong_theo_s

    if qd_use.q_deg is None:
        raise ValueError("QuyDao chưa có góc khớp q_deg từ IK để lập lịch fit_timing")

    traj = mods["trajectory"]
    ts_mod = mods["thong_so_robot"]
    dh_thuan = mods["dh_thuan"]
    home = np.asarray(ts_mod.Q_HOME_DO, dtype=np.float64)
    t_raw = np.asarray(qd_use.t_s, dtype=np.float64) - float(qd_use.t_s[0])
    q_d2 = np.asarray(qd_use.q_deg, dtype=np.float64)
    bt_raw = np.asarray(qd_use.but_xuong, dtype=bool)
    n_pts = len(q_d2)
    pts_d2 = np.column_stack([t_raw, q_d2])

    d1_pts, _ = traj._quintic_transition(home, q_d2[0], scales, rates, accels, dt_us_cfg)
    d3_pts, _ = traj._quintic_transition(q_d2[-1], home, scales, rates, accels, dt_us_cfg)
    d1_arr = np.asarray(d1_pts, dtype=np.float64)
    d3_arr = np.asarray(d3_pts, dtype=np.float64)
    n_d1 = max(0, len(d1_arr) - 1)
    n_d3 = max(0, len(d3_arr) - 1)

    def _assemble_single(d2_arr_in: np.ndarray) -> Tuple[np.ndarray, np.ndarray, Tuple[float, float, float], Tuple[int, int, int]]:
        off1 = float(d1_arr[-1, 0])
        off2 = off1 + float(d2_arr_in[-1, 0])
        d2_shift = d2_arr_in[1:].copy()
        d2_shift[:, 0] += off1
        d3_shift = d3_arr[1:].copy()
        d3_shift[:, 0] += off2
        checked_s = np.vstack([d1_arr, d2_shift, d3_shift])
        checked_s[:, 0] = np.rint(checked_s[:, 0] * 1_000_000.0) * 1e-6

        dur_s = (float(d1_arr[-1, 0]), float(d2_arr_in[-1, 0]), float(d3_arr[-1, 0]))
        pts_cnt = (int(len(d1_arr)), int(len(d2_arr_in)), int(len(d3_arr)))
        t_d2 = d2_arr_in[:, 0]
        pd_d2 = np.interp(
            t_d2 * (t_raw[-1] / max(float(t_d2[-1]), 1e-9)),
            t_raw,
            bt_raw.astype(np.float64),
        ) > 0.5
        bt_s = np.zeros(len(checked_s), dtype=bool)
        i_d2_s = len(d1_arr) - 1
        bt_s[i_d2_s : i_d2_s + len(d2_arr_in)] = pd_d2
        return checked_s, bt_s, dur_s, pts_cnt

    # 1) Thử 1 phần đúng dt_us_cfg (khi GIOI_HAN_DOAN_CU=False thì không giới hạn 29 000 đoạn)
    budget_single = (
        max(2, min(int(MAX_SEGMENTS_TIMER4) - n_d1 - n_d3, 99990))
        if GIOI_HAN_DOAN_CU
        else max(2, 99990 - n_d1 - n_d3)
    )
    try:
        d2_pts, _ = traj.fit_timing(
            pts_d2,
            scales,
            max_points=budget_single + 1,
            interval_us=dt_us_cfg,
            max_rate=rates,
            max_accel=accels,
        )
        d2_arr = np.asarray(d2_pts, dtype=np.float64)
        checked_s, bt_s, dur_s, pts_cnt = _assemble_single(d2_arr)
        n_seg_total = len(checked_s) - 1
        if (not GIOI_HAN_DOAN_CU) or (n_seg_total <= MAX_SEGMENTS_TIMER4):
            fw_s = kiem_tra_points_firmware(
                checked_s, scales, step_limit_hz=rates, accel_limit_hz_s=accels
            )
            if fw_s.ok:
                m_1p = do_sai_so_but_xuong_theo_s(qd_use, d2_arr, scales=scales, dh_thuan=dh_thuan)
                if (
                    m_1p["max_dz_but_xuong_mm"] <= PEN_DOWN_S_DZ_MAX_MM
                    and m_1p["max_dxy_but_xuong_mm"] <= PEN_DOWN_S_DXY_MAX_MM
                ):
                    meta_1 = [
                        {
                            "phan": 1,
                            "i_start": 0,
                            "i_end": n_pts - 1,
                            "dt_us": int(dt_us_cfg),
                            "so_move": int(n_seg_total),
                            "thoi_gian_s": round(float(checked_s[-1, 0]), 4),
                            "fw_move_errors": 0,
                            "timer4_ok": True if not GIOI_HAN_DOAN_CU else (n_seg_total <= MAX_SEGMENTS_TIMER4),
                        }
                    ]
                    split_info = {
                        "chia_phan_tu_dong": False,
                        "so_phan": 1,
                        "cac_phan": meta_1,
                        "max_segments_phan": int(n_seg_total),
                        "cac_dt_us": [int(dt_us_cfg)],
                        "so_diem_cat_trong_net": 0,
                        "max_dz_s_mm": float(m_1p["max_dz_but_xuong_mm"]),
                        "max_dxy_s_mm": float(m_1p["max_dxy_but_xuong_mm"]),
                        "max_dz_step_quant_mm": float(m_1p["max_dz_step_quant_mm"]),
                        "max_dxy_step_quant_mm": float(m_1p["max_dxy_step_quant_mm"]),
                        "dat_cung_s": True,
                        "gioi_han_doan_cu": bool(GIOI_HAN_DOAN_CU),
                    }
                    return checked_s, dur_s, pts_cnt, bt_s, split_info, []
    except Exception:
        pass

    # 2) Chia nhiều phần ưu tiên dt nhỏ nhất (20 ms trước), khóa cổng cung s (|dZ|<=0.02, |dXY|<=0.05)
    dt_escalation: List[int] = [int(dt_us_cfg)]
    for cand in FIT_TIMING_DT_CANDIDATES_US:
        if cand > dt_us_cfg and cand not in dt_escalation:
            dt_escalation.append(int(cand))

    def _plan_slice_one_dt(
        i0: int,
        i1: int,
        dt_c: int,
        seg_cap: int,
    ) -> Optional[Tuple[int, np.ndarray, int]]:
        t_sub = t_raw[i0 : i1 + 1] - t_raw[i0]
        q_sub = q_d2[i0 : i1 + 1]
        bt_sub = bt_raw[i0 : i1 + 1]
        pts_in = np.column_stack([t_sub, q_sub])
        cap_eff = max(2, min(int(seg_cap), 99990))
        try:
            pts_fit_raw, _ = traj.fit_timing(
                pts_in,
                scales,
                max_points=cap_eff + 1,
                interval_us=int(dt_c),
                max_rate=rates,
                max_accel=accels,
            )
        except Exception:
            return None
        pts_fit = np.asarray(pts_fit_raw, dtype=np.float64)
        n_seg = len(pts_fit) - 1
        if n_seg > cap_eff or n_seg <= 0:
            return None
        fw = kiem_tra_points_firmware(
            pts_fit, scales, step_limit_hz=rates, accel_limit_hz_s=accels
        )
        if not fw.ok:
            return None
        if np.any(bt_sub[:-1] & bt_sub[1:]):
            qd_slice = types.SimpleNamespace(q_deg=q_sub, but_xuong=bt_sub)
            m_slice = do_sai_so_but_xuong_theo_s(qd_slice, pts_fit, scales=scales, dh_thuan=dh_thuan)  # type: ignore[arg-type]
            if (
                m_slice["max_dz_but_xuong_mm"] > PEN_DOWN_S_DZ_MAX_MM
                or m_slice["max_dxy_but_xuong_mm"] > PEN_DOWN_S_DXY_MAX_MM
            ):
                return None
        return int(dt_c), pts_fit, int(n_seg)

    # Chọn điểm cắt ưu tiên giữa các nét/chữ khi bút đã nhấc khỏi giấy (bỏ qua cầu nối rỗng đầu/cuối)
    gaps: List[int] = []
    idx = 1
    while idx < n_pts - 1:
        if not bt_raw[idx]:
            j = idx
            while j < n_pts - 1 and not bt_raw[j]:
                j += 1
            g_mid = (idx + j - 1) // 2
            if np.any(bt_raw[:g_mid]) and np.any(bt_raw[g_mid:]):
                gaps.append(int(g_mid))
            idx = j
        else:
            idx += 1

    raw_parts: List[Tuple[int, int, int, np.ndarray, int]] = []
    start = 0
    cuts_in_stroke = 0
    # Dự phòng tối đa cho d1/d3 + 1 đoạn giữ đứng yên giữa các phần (chỉ ép <=29k khi GIOI_HAN_DOAN_CU=True)
    reserve_io = max(n_d1, n_d3) + 10
    cap_per_part = (
        max(1000, min(int(max_seg_part), int(MAX_SEGMENTS_TIMER4) - reserve_io))
        if GIOI_HAN_DOAN_CU
        else max(1000, 99990 - reserve_io)
    )
    while start < n_pts - 1:
        cand_ends = [g for g in gaps if g > start] + [n_pts - 1]
        best_res: Optional[Tuple[int, np.ndarray, int]] = None
        best_end: Optional[int] = None

        # Duyệt từng dt_c từ nhỏ nhất (ưu tiên 20 ms) và tìm nhị phân điểm cắt xa nhất tại dt_c cố định đó
        for dt_c in dt_escalation:
            r_min = _plan_slice_one_dt(start, cand_ends[0], dt_c, cap_per_part)
            if r_min is None:
                continue
            best_res = r_min
            best_end = cand_ends[0]
            lo, hi = 1, len(cand_ends) - 1
            while lo <= hi:
                mid = (lo + hi) // 2
                e = cand_ends[mid]
                r = _plan_slice_one_dt(start, e, dt_c, cap_per_part)
                if r is not None:
                    best_res = r
                    best_end = e
                    lo = mid + 1
                else:
                    hi = mid - 1
            break

        # Nếu 1 nét dài/cong gắt không đạt <= 0.020/0.050 ở mọi dt_c -> chẻ đôi ngay trong nét (ưu tiên 20 ms)
        if best_res is None:
            e_try = cand_ends[0]
            while best_res is None and e_try - start >= 2:
                e_mid = (start + e_try) // 2
                if e_mid <= start:
                    break
                for dt_c in dt_escalation:
                    r_sub = _plan_slice_one_dt(start, e_mid, dt_c, cap_per_part)
                    if r_sub is not None:
                        best_res = r_sub
                        best_end = e_mid
                        cuts_in_stroke += 1
                        break
                e_try = e_mid

        if best_res is None or best_end is None:
            lim_txt = f"{MAX_SEGMENTS_TIMER4} MOVE / phần" if GIOI_HAN_DOAN_CU else "99 990 mẫu nội bộ PC"
            raise ValueError(
                f"Không thể chia phần quỹ đạo từ nút {start}..{n_pts - 1} trong giới hạn "
                f"{lim_txt} và cung s (<=0.02/0.05 mm)."
            )
        dt_p, pts_p, n_seg_p = best_res
        raw_parts.append((start, best_end, dt_p, pts_p, n_seg_p))
        start = best_end

    # Ghép các phần nối tiếp nhau với 1 đoạn giữ đứng yên (t + dt_p, q_split) tại mỗi điểm cắt chuyển phần
    d2_chunks: List[np.ndarray] = []
    bt_d2_chunks: List[np.ndarray] = []
    parts_meta: List[Dict[str, Any]] = []
    t_cur = 0.0
    n_parts = len(raw_parts)
    for p_idx, (i0, i1, dt_p, pts_p, n_seg_p) in enumerate(raw_parts):
        t_local = pts_p[:, 0]
        t_src_span = max(float(t_raw[i1] - t_raw[i0]), 1e-9)
        t_src_mapped = t_raw[i0] + t_local * (t_src_span / max(float(t_local[-1]), 1e-9))
        pd_local = np.interp(t_src_mapped, t_raw, bt_raw.astype(np.float64)) > 0.5

        pts_shifted = pts_p.copy()
        if p_idx == 0:
            pts_shifted[:, 0] += t_cur
            d2_chunks.append(pts_shifted)
            bt_d2_chunks.append(pd_local)
        else:
            pts_add = pts_shifted[1:].copy()
            pts_add[:, 0] += t_cur
            d2_chunks.append(pts_add)
            bt_d2_chunks.append(pd_local[1:])
        t_cur = float(d2_chunks[-1][-1, 0])

        extra_hold = 0
        if p_idx < n_parts - 1:
            t_hold = t_cur + (float(dt_p) * 1e-6)
            hold_row = d2_chunks[-1][-1:].copy()
            hold_row[0, 0] = t_hold
            d2_chunks.append(hold_row)
            bt_d2_chunks.append(np.array([bool(bt_raw[i1])], dtype=bool))
            t_cur = t_hold
            extra_hold = 1

        seg_part_eff = n_seg_p + extra_hold + (n_d1 if p_idx == 0 else 0) + (n_d3 if p_idx == n_parts - 1 else 0)
        parts_meta.append(
            {
                "phan": p_idx + 1,
                "i_start": int(i0),
                "i_end": int(i1),
                "dt_us": int(dt_p),
                "so_move": int(seg_part_eff),
                "so_move_d2": int(n_seg_p),
                "thoi_gian_s": round(float(pts_p[-1, 0]), 4),
                "fw_move_errors": 0,
                "timer4_ok": True if not GIOI_HAN_DOAN_CU else bool(seg_part_eff <= MAX_SEGMENTS_TIMER4),
            }
        )

    d2_all = np.vstack(d2_chunks)
    bt_d2_all = np.concatenate(bt_d2_chunks)
    m_all = do_sai_so_but_xuong_theo_s(qd_use, d2_all, scales=scales, dh_thuan=dh_thuan)

    off1 = float(d1_arr[-1, 0])
    off2 = off1 + float(d2_all[-1, 0])
    d2_shift = d2_all[1:].copy()
    d2_shift[:, 0] += off1
    d3_shift = d3_arr[1:].copy()
    d3_shift[:, 0] += off2
    checked_raw = np.vstack([d1_arr, d2_shift, d3_shift])
    checked_raw[:, 0] = np.rint(checked_raw[:, 0] * 1_000_000.0) * 1e-6

    phase_durations_s = (float(d1_arr[-1, 0]), float(d2_all[-1, 0]), float(d3_arr[-1, 0]))
    phase_points = (int(len(d1_arr)), int(len(d2_all)), int(len(d3_arr)))
    but_xuong_planned = np.zeros(len(checked_raw), dtype=bool)
    i_d2_start = len(d1_arr) - 1
    but_xuong_planned[i_d2_start : i_d2_start + len(d2_all)] = bt_d2_all

    max_mv_part = max(p["so_move"] for p in parts_meta)
    dts_used = sorted(set(int(p["dt_us"]) for p in parts_meta))
    dts_txt = "/".join(f"{d / 1000.0:g}" for d in dts_used)
    dat_s = bool(
        m_all["max_dz_but_xuong_mm"] <= PEN_DOWN_S_DZ_MAX_MM
        and m_all["max_dxy_but_xuong_mm"] <= PEN_DOWN_S_DXY_MAX_MM
    )
    gioi_han_txt = (
        f" và mỗi phần <= {MAX_SEGMENTS_TIMER4} MOVE"
        if GIOI_HAN_DOAN_CU
        else " và trần mảng 99 990 mẫu PC (firmware dùng hàng đợi 16 ô)"
    )
    split_info = {
        "chia_phan_tu_dong": True,
        "so_phan": int(len(parts_meta)),
        "cac_phan": parts_meta,
        "max_segments_phan": int(max_mv_part),
        "cac_dt_us": dts_used,
        "so_diem_cat_trong_net": int(cuts_in_stroke),
        "max_dz_s_mm": float(m_all["max_dz_but_xuong_mm"]),
        "max_dxy_s_mm": float(m_all["max_dxy_but_xuong_mm"]),
        "max_dz_step_quant_mm": float(m_all["max_dz_step_quant_mm"]),
        "max_dxy_step_quant_mm": float(m_all["max_dxy_step_quant_mm"]),
        "dat_cung_s": dat_s,
        "gioi_han_doan_cu": bool(GIOI_HAN_DOAN_CU),
        "ly_do_chia_phan": (
            f"Ưu tiên chia ở dt nhỏ để giữ sai số cung s bút xuống <= {PEN_DOWN_S_DZ_MAX_MM:g}/{PEN_DOWN_S_DXY_MAX_MM:g} mm"
            f"{gioi_han_txt}: {len(parts_meta)} phần, max {max_mv_part} MOVE/phần, "
            f"dt={dts_txt} ms, max|dZ|_s={m_all['max_dz_but_xuong_mm']:.4f} mm, "
            f"max|dXY|_s={m_all['max_dxy_but_xuong_mm']:.4f} mm, 0 lỗi MOVE."
        ),
    }
    split_warnings = [
        f"Đã chia quỹ đạo thành {len(parts_meta)} phần để giữ sai số cung s "
        f"(max {max_mv_part} MOVE/phần; dt={dts_txt} ms; "
        f"cung s: |dZ|={m_all['max_dz_but_xuong_mm']:.4f} mm, |dXY|={m_all['max_dxy_but_xuong_mm']:.4f} mm; 0 lỗi MOVE)."
    ]
    return checked_raw, phase_durations_s, phase_points, but_xuong_planned, split_info, split_warnings


_ORACLE_LOCK = threading.RLock()
_ORACLE_DLL: Optional[Any] = None
_ORACLE_PTR: Any = None


def _get_move_oracle() -> Tuple[Optional[Any], Any]:
    """Nạp lười move_oracle.dll (nếu tồn tại) để kiểm từng MOVE đúng logic firmware STM32."""
    global _ORACLE_DLL, _ORACLE_PTR
    if _ORACLE_DLL is not None:
        return _ORACLE_DLL, _ORACLE_PTR
    with _ORACLE_LOCK:
        if _ORACLE_DLL is not None:
            return _ORACLE_DLL, _ORACLE_PTR
        if not ORACLE_DLL_PATH.is_file():
            return None, None
        dll = ctypes.CDLL(str(ORACLE_DLL_PATH))
        ptr = ctypes.POINTER(ctypes.c_int32)
        dll.move_oracle.argtypes = [ctypes.c_uint32, ptr, ptr, ptr, ctypes.c_int, ptr]
        dll.move_oracle.restype = ctypes.c_int
        _ORACLE_DLL = dll
        _ORACLE_PTR = ptr
        return _ORACLE_DLL, _ORACLE_PTR


def _kiem_tra_oracle_c_move(
    points: np.ndarray,
    segments: Sequence[Tuple[int, Sequence[int]]],
    *,
    scales: Sequence[float] = SCALES_STEP_PER_DEG,
    nguon_datn: str = NGUON_DATN_MAC_DINH,
) -> Dict[str, Any]:
    """Kiểm chuỗi MOVE qua oracle C (`v461_oracle.dll` cho v461 hoặc `move_oracle.dll` cho datn_v1)."""
    from .kiem_move_firmware import kiem_tra_move_oracle_c

    return kiem_tra_move_oracle_c(points, segments, scales=scales, nguon_datn=nguon_datn)


def kiem_tra_bang_thong_va_hang_doi_16(
    segments: Sequence[Tuple[int, Sequence[int]]],
    *,
    baudrate: int = DEFAULT_BAUDRATE,
    queue_cap: Optional[int] = None,
    nguon_datn: Optional[str] = None,
) -> Dict[str, Any]:
    """Kiểm băng thông UART (460 800..2 000 000 baud 8N1) và mô phỏng hàng đợi MCU (16 ô datn_v1 / 64 ô v461)."""
    mods = _load_giao_dien_modules(nguon_datn)
    proto = mods["protocol"]
    n_seg = len(segments)
    wire_bps = float(baudrate) / 10.0
    safe_cap_bps = 0.80 * wire_bps
    rx_bg_bps = 250.0 * float(TELEM21_FRAME_BYTES) + 20.0 * float(STATUS_FRAME_BYTES)
    dt_min_full_duplex_us = max(2000, int(np.ceil(1_000_000.0 * MOVE_FRAME_BYTES / max(safe_cap_bps, 1.0))))
    rem_shared = max(1.0, safe_cap_bps - rx_bg_bps)
    dt_min_shared_us = max(2000, int(np.ceil(1_000_000.0 * (MOVE_FRAME_BYTES + ACK_FRAME_BYTES) / rem_shared)))
    dt_min_an_toan_us = int(np.ceil(dt_min_shared_us / 1000.0) * 1000)

    if n_seg == 0:
        return {
            "baudrate": int(baudrate),
            "wire_bytes_per_s": wire_bps,
            "move_frame_bytes": MOVE_FRAME_BYTES,
            "min_dt_us": 0,
            "dt_min_full_duplex_us": dt_min_full_duplex_us,
            "dt_min_an_toan_us": dt_min_an_toan_us,
            "move_rate_max_hz": 0.0,
            "tx_bps_peak": 0.0,
            "tx_util_pct": 0.0,
            "rx_bps_mode2_peak": round(rx_bg_bps, 1),
            "rx_util_pct_mode2": round(100.0 * rx_bg_bps / wire_bps, 2),
            "q16_underrun": 0,
            "q16_overflow": 0,
            "ok": False,
        }

    min_dt_us = min(int(us) for us, _ in segments)
    max_move_hz = 1_000_000.0 / float(max(1, min_dt_us))
    tx_bps = max_move_hz * float(MOVE_FRAME_BYTES)
    rx_bps_mode2 = max_move_hz * float(ACK_FRAME_BYTES) + rx_bg_bps
    tx_pct = 100.0 * tx_bps / wire_bps
    rx_pct = 100.0 * rx_bps_mode2 / wire_bps

    q_cap = int(queue_cap if queue_cap is not None else proto.QUEUE_CAP)
    q_mcu = 0
    sent = 0
    underrun = 0
    overflow = 0
    b0 = int(proto.compute_lookahead_queue_pacing_batch(q_mcu, 0, n_seg - sent, queue_cap=q_cap))
    q_mcu += b0
    sent += b0
    if q_mcu > q_cap:
        overflow += 1
    while sent < n_seg:
        q_mcu -= 1
        if q_mcu <= 0 and sent < n_seg:
            underrun += 1
        nb = int(proto.compute_lookahead_queue_pacing_batch(q_mcu, 0, n_seg - sent, queue_cap=q_cap))
        if nb > 0:
            q_mcu += nb
            sent += nb
        if q_mcu > q_cap:
            overflow += 1

    ok = (min_dt_us >= 2000) and (tx_pct <= 90.0) and (rx_pct <= 90.0) and (underrun == 0) and (overflow == 0)
    return {
        "baudrate": int(baudrate),
        "queue_cap": int(q_cap),
        "wire_bytes_per_s": wire_bps,
        "move_frame_bytes": MOVE_FRAME_BYTES,
        "min_dt_us": int(min_dt_us),
        "dt_min_full_duplex_us": int(dt_min_full_duplex_us),
        "dt_min_an_toan_us": int(dt_min_an_toan_us),
        "move_rate_max_hz": round(max_move_hz, 2),
        "tx_bps_peak": round(tx_bps, 1),
        "tx_util_pct": round(tx_pct, 2),
        "rx_bps_mode2_peak": round(rx_bps_mode2, 1),
        "rx_util_pct_mode2": round(rx_pct, 2),
        "q16_underrun": int(underrun),
        "q16_overflow": int(overflow),
        "ok": bool(ok),
    }


def _ke_hoach_ilc(base: KeHoachChay) -> KeHoachChay:
    """Đóng gói lại MOVE 10 ms từ lịch đã kiểm, không kéo giãn thời gian sau học."""
    from dataclasses import replace
    from .lqg.gains import doc_he_so, doc_he_so_lqr, DEFAULT_LQG_V461_HEADER, DEFAULT_LQR_V461_HEADER
    from .lqg.ilc_offline import hoc_cache, luoi_lenh

    src = base.points_goc
    t = src[:, 0]
    d, meta = hoc_cache(np.radians(src[:, 1:7]), t, doc_he_so(DEFAULT_LQG_V461_HEADER),
                        doc_he_so_lqr(DEFAULT_LQR_V461_HEADER))
    ref, cmd = luoi_lenh(src, d)
    spec = lay_thong_so_nguon("v461")
    mods = _load_giao_dien_modules("v461")
    traj, limits = mods["trajectory"], mods["thong_so_robot"]
    scales = base.scales
    rates = tuple(map(min, base.max_rate, spec.move_step_rate_hz))
    accels = tuple(map(min, base.max_accel, spec.move_step_accel_hz_s))
    errors = list(base.issues)
    if (not np.isfinite(cmd).all() or np.any(cmd[:,1:] < np.asarray(limits.Q_MIN_DO)-1e-6)
            or np.any(cmd[:,1:] > np.asarray(limits.Q_MAX_DO)+1e-6)):
        errors.append("ILC vượt giới hạn góc khớp")
    pf = traj.preflight_check_batch(cmd, scales, max_rate=rates, max_accel=accels)
    if not pf.get("is_valid"):
        errors.append(f"ILC 10 ms vượt giới hạn MOVE: {pf.get('errors')}")
    adv, warn = _kiem_tra_an_toan_nang_cao(mods, cmd, scales, rates, accels, interval_us=10000)
    errors.extend(adv)
    try:
        seg = list(traj.to_segments(cmd, scales, max_rate=rates, max_accel=accels))
    except Exception as exc:
        # Chỉ dựng danh sách chẩn đoán để vẫn kiểm được C/UART, tuyệt đối không đóng gói.
        from .kiem_move_firmware import chuyen_points_sang_move
        errors.append(f"Không lập được MOVE ILC 10 ms: {exc}")
        _, seg = chuyen_points_sang_move(cmd, scales)
    if not seg:
        raise ValueError("Không có MOVE ILC")
    oracle = _kiem_tra_oracle_c_move(cmd, seg, scales=scales, nguon_datn="v461")
    bw = kiem_tra_bang_thong_va_hang_doi_16(seg, baudrate=spec.default_baudrate,
                                           queue_cap=spec.queue_cap, nguon_datn="v461")
    if not oracle.get("ok"):
        errors.append(f"ILC 10 ms bị oracle C MOVE từ chối: {oracle}")
    if not bw.get("ok"):
        errors.append(f"ILC 10 ms vượt UART hoặc queue_cap={spec.queue_cap}: {bw}")
    pd = np.interp(ref[:,0], t, base.but_xuong_planned.astype(float)) > .5
    cuts = np.searchsorted(ref[:,0], t[0]+np.cumsum(base.phase_durations_s[:2]))
    i, j = np.minimum(cuts, len(ref)-1)
    written = float(np.diff(ref[:,0])[pd[:-1]].sum())
    info = dict(bu_truoc_hoc=meta, oracle_c=oracle, bang_thong=bw, kieu_lenh="MOVE",
                nguon_datn="v461", che_do_lap_lich=base.che_do_lap_lich, lich_goc=base.kieu_lenh)
    payloads = [] if errors else mods["protocol"].segments_array_to_move_payloads(seg, as_list=True)
    return replace(base, ok=not errors, points=cmd, points_goc=ref, issues=errors,
                   warnings=base.warnings+warn+["ILC dùng MOVE 10 ms, giữ mốc cuối."],
                   info=info, preflight=pf, segments=[] if errors else seg, prepacked_payloads=payloads,
                   but_xuong_planned=pd, phase_points=(int(i+1),int(j-i+1),int(len(ref)-j)),
                   du_bu_truoc_rad=np.radians(cmd[:,1:]-ref[:,1:]), dt_s=.01, dt_us_thuc_te=10000,
                   max_rate=rates, max_accel=accels, kieu_lenh="MOVE", pvt_q46_info=None,
                   thoi_gian_viet_s=written, thoi_gian_di_chuyen_s=float(t[-1]-t[0])-written,
                   thoi_gian_nhac_but_s=max(0.,base.phase_durations_s[1]-written))


def kiem_tra_quy_dao(
    qd: QuyDao,
    *,
    spacing_mm: float = DEFAULT_SPACING_MM,
    dt_s: Optional[float] = None,
    v_max_rps: Optional[float] = None,
    a_max_rps2: Optional[float] = None,
    max_rate: Optional[int | Sequence[int]] = None,
    max_accel: Optional[int | Sequence[int]] = None,
    bu_truoc: bool = False,
    che_do_lap_lich: str = "viet_nhanh_nhat",
    part_index: Optional[int] = None,
    tinh_so_sanh_em: bool = True,
    nguon_datn: Optional[str] = None,
    bu_truoc_hoc: bool = False,
) -> KeHoachChay:
    """Chạy kiểm tra khả thi và lập lịch của bảng điều khiển trực tiếp từ QuyDao trong RAM.

    Hỗ trợ các bộ lập lịch:
    - 'viet_nhanh_nhat' (mặc định): TOPP + PVT Q46 (trên v461) theo giới hạn an toàn từng khớp NEMA23 45V
      (v = [4,5; 11,7; 13,9; 11,9; 11,7; 1,5] v/s, a = [6; 25; 30; 30; 29; 4] v/s², 4000 xung/vòng).
    - 'em_hon': TOPP + S-curve (T_J=0,1 s) theo giới hạn an toàn từng khớp (xuất PVT Q46 trên v461).
    - 'move_an_toan': TOPP + MOVE (50 kHz / 20 000 step/s² = 5 v/s² ở 4000 xung/vòng), kiểm Python + oracle C.
    - 'fit_timing' (dt_s=0.02 s): MOVE chuẩn hóa đều, kẹp trong giới hạn an toàn.
    - 'excel_cycle' (dt_s=0.03 s): chu trình spline C2 MOVE.
    - 'topp_thu_nghiem': lập lịch TOPP+vid95 (thử nghiệm).
    """
    from .lap_lich_khong_deu import (
        GIOI_HAN_DOAN_CU,
        MAX_SEGMENTS_TIMER4,
        do_toc_do_video_nguon,
        lap_ke_hoach_khong_deu,
    )

    qd.validate()
    if part_index is not None:
        parts = qd.tach_cac_phan()
        qd_use = parts[int(part_index)]
        qd_use.validate()
    else:
        qd_use = qd

    valid_modes = ("viet_nhanh_nhat", "em_hon", "move_an_toan", "fit_timing", "excel_cycle", "topp_thu_nghiem")
    if che_do_lap_lich not in valid_modes:
        raise ValueError(
            f"che_do_lap_lich phải thuộc {valid_modes}, nhận '{che_do_lap_lich}'"
        )

    nguon_eff = chuan_hoa_nguon_datn(
        nguon_datn if nguon_datn is not None else (qd_use.meta.get("nguon_datn") if isinstance(qd_use.meta, dict) else None)
    )
    if bu_truoc_hoc:
        if bu_truoc or nguon_eff != "v461":
            raise ValueError("ILC chỉ dùng v461 và không bật cùng bù trước cũ.")
        # Lấy lịch gốc kể cả TOPP. Không dùng lại payload PVT sau khi đổi lệnh.
        base = kiem_tra_quy_dao(
            qd, spacing_mm=spacing_mm, dt_s=dt_s, v_max_rps=v_max_rps,
            a_max_rps2=a_max_rps2, max_rate=max_rate, max_accel=max_accel,
            che_do_lap_lich=che_do_lap_lich, part_index=part_index,
            tinh_so_sanh_em=tinh_so_sanh_em, nguon_datn=nguon_eff)
        return _ke_hoach_ilc(base) if base.ok else base
    spec_nguon = lay_thong_so_nguon(nguon_eff)
    mods = _load_giao_dien_modules(nguon_eff)
    traj = mods["trajectory"]
    proto = mods["protocol"]
    ts_mod = mods["thong_so_robot"]
    scales_eff = tuple(float(x) for x in spec_nguon.scales_step_per_deg)
    pulses_eff = float(spec_nguon.pulses_per_rev)

    is_pvt_mode = (che_do_lap_lich in ("viet_nhanh_nhat", "em_hon", "topp_thu_nghiem")) and spec_nguon.ho_tro_pvt_q46
    xuat_eff = "pvt_q46" if is_pvt_mode else "move"

    if is_pvt_mode:
        def_rates = tuple(min(int(r), int(c)) for r, c in zip(spec_nguon.safe_step_rate_hz, spec_nguon.pvt_fw_cap_hz))
        def_accels = tuple(int(a) for a in spec_nguon.safe_step_accel_hz_s)
    else:
        def_rates = tuple(int(r) for r in spec_nguon.move_step_rate_hz)
        def_accels = tuple(int(a) for a in spec_nguon.move_step_accel_hz_s)

    issues: List[str] = []
    warnings: List[str] = []
    info: Dict[str, Any] = {
        "che_do_lap_lich": che_do_lap_lich,
        "nguon_datn": nguon_eff,
        "kieu_lenh": "PVT_Q46" if is_pvt_mode else "MOVE",
        "limits_source": LIMITS_SOURCE if nguon_eff == "v461" else "datn_v1 (400 xung/vòng)",
        "gioi_han_doan_cu": bool(GIOI_HAN_DOAN_CU),
    }

    if max_rate is None:
        if v_max_rps is not None:
            v_req_f = float(v_max_rps)
            if nguon_eff == "v461" and v_req_f > float(max(spec_nguon.safe_motor_rps)) + 1e-6:
                issues.append(
                    f"V max={v_req_f:g} vòng/s vượt giới hạn an toàn NEMA23 45V tối đa {max(spec_nguon.safe_motor_rps):g} vòng/s."
                )
            v_req = tuple(int(round(v_req_f * pulses_eff)) for _ in range(6))
            rates = tuple(min(v_req[j], def_rates[j]) for j in range(6)) if nguon_eff == "v461" else v_req
        else:
            rates = def_rates
    else:
        rates = _normalize_axis_limits(max_rate, "V max STEP/s")
    v_rps_eff = float(max(rates)) / pulses_eff

    if max_accel is None:
        if a_max_rps2 is not None:
            a_req_f = float(a_max_rps2)
            if nguon_eff == "v461" and a_req_f > float(max(spec_nguon.safe_motor_accel_rps2)) + 1e-6:
                issues.append(
                    f"A max={a_req_f:g} vòng/s² vượt giới hạn an toàn NEMA23 45V tối đa {max(spec_nguon.safe_motor_accel_rps2):g} vòng/s²."
                )
            a_req = tuple(int(round(a_req_f * pulses_eff)) for _ in range(6))
            accels = tuple(min(a_req[j], def_accels[j]) for j in range(6)) if nguon_eff == "v461" else a_req
        else:
            accels = def_accels
    else:
        accels = _normalize_axis_limits(max_accel, "A max STEP/s²")
    a_rps2_eff = float(max(accels)) / pulses_eff

    if dt_s is not None:
        dt_use_s = float(dt_s)
    elif che_do_lap_lich == "viet_nhanh_nhat":
        dt_use_s = FAST_DEFAULT_DT_S
    elif che_do_lap_lich == "em_hon":
        dt_use_s = SMOOTH_DEFAULT_DT_S
    elif che_do_lap_lich == "move_an_toan":
        dt_use_s = FAST_DEFAULT_DT_S
    elif che_do_lap_lich == "excel_cycle":
        dt_use_s = DEFAULT_EXCEL_CYCLE_DT_S
    else:
        dt_use_s = DEFAULT_DT_S
    dt_us_cfg = int(round(dt_use_s * 1_000_000.0))

    if issues:
        return _tao_ke_hoach_loi(
            issues=issues,
            warnings=warnings,
            info=info,
            bu_truoc=bool(bu_truoc),
            spacing_mm=float(spacing_mm),
            dt_s=dt_use_s,
            dt_us_thuc_te=dt_us_cfg,
            che_do_lap_lich=che_do_lap_lich,
            v_max_rps=v_rps_eff,
            a_max_rps2=a_rps2_eff,
            rates=rates,
            accels=accels,
            nguon_datn=nguon_eff,
            kieu_lenh="PVT_Q46" if is_pvt_mode else "MOVE",
            scales=scales_eff,
        )

    ik_meta = qd_use.meta.get("ik") if isinstance(qd_use.meta, dict) else None
    n_ik_fail = int(ik_meta.get("failed_count", ik_meta.get("n_failed", 0)) or 0) if isinstance(ik_meta, dict) else 0
    if n_ik_fail > 0:
        issues.append(f"Quỹ đạo có {n_ik_fail} điểm lỗi IK ngoài tầm với.")

    # C25 (20/12/2026): làm mịn Descartes trước lập lịch → giữa hai điểm, đầu bút vẫn đúng đoạn thẳng XYZ và
    # phép quay đều RPY (lệch ≤ 0,002 mm / 0,02° khi bút xuống). Tắt: TOOL_TICH_HOP_LAM_MIN=0.
    if (n_ik_fail == 0 and qd_use.q_deg is not None and LAM_MIN_DESCARTES_BAT()
            and che_do_lap_lich in ("viet_nhanh_nhat", "em_hon", "move_an_toan", "topp_thu_nghiem")):
        try:
            from .lam_min_quy_dao import lam_min_quy_dao

            qd_min, lm_info = lam_min_quy_dao(qd_use, q_min_do=ts_mod.Q_MIN_DO, q_max_do=ts_mod.Q_MAX_DO)
            qd_min.validate()
            qd_use = qd_min
            info["lam_min_descartes"] = lm_info
            if lm_info.get("so_ik_loi", 0):
                warnings.append(f"Làm mịn Descartes: {lm_info['so_ik_loi']} đoạn không chèn được điểm (giữ nội suy khớp).")
        except Exception as exc:  # không chặn lập lịch: giữ QuyDao gốc
            info["lam_min_descartes"] = {"bat": False, "loi": f"{type(exc).__name__}: {exc}"}
            warnings.append(f"Làm mịn Descartes lỗi, dùng QuyDao gốc: {exc}")

    tl_meta = qd_use.meta.get("ti_le_chu_viet") if isinstance(qd_use.meta, dict) else None
    cb_giay = tl_meta.get("canh_bao_kho_giay") if isinstance(tl_meta, dict) else None
    if isinstance(cb_giay, dict) and cb_giay.get("vua_giay") is False:
        issues.append(str(cb_giay.get("thong_bao") or f"Khối chữ không vừa khổ giấy {cb_giay.get('kho_giay')}."))
        info["canh_bao_kho_giay"] = cb_giay

    if che_do_lap_lich in ("viet_nhanh_nhat", "em_hon", "move_an_toan", "topp_thu_nghiem"):
        if not is_pvt_mode:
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
                    dt_s=dt_use_s,
                    dt_us_thuc_te=dt_us_cfg,
                    che_do_lap_lich=che_do_lap_lich,
                    v_max_rps=v_rps_eff,
                    a_max_rps2=a_rps2_eff,
                    rates=rates,
                    accels=accels,
                    nguon_datn=nguon_eff,
                    kieu_lenh="MOVE",
                    scales=scales_eff,
                )

        v_cap: Optional[float] = None
        t_giat_eff: Optional[float] = None
        if che_do_lap_lich == "topp_thu_nghiem":
            vv = do_toc_do_video_nguon(qd_use)
            v_vid_p95 = float(vv.get("v_video_p95_mm_s", 0.0) or 0.0)
            v_cap = v_vid_p95 if (np.isfinite(v_vid_p95) and v_vid_p95 > 1e-6) else None
        elif che_do_lap_lich == "em_hon":
            t_giat_eff = SMOOTH_DEFAULT_TJ_S

        max_seg_lim = MAX_SEGMENTS_TIMER4 if GIOI_HAN_DOAN_CU else 0
        kh_topp = lap_ke_hoach_khong_deu(
            qd_use,
            bat_co=True,
            spacing_mm=float(spacing_mm),
            dt_s=dt_use_s,
            max_rate=rates,
            max_accel=accels,
            bu_truoc=bool(bu_truoc),
            auto_nang_dt=True,
            max_segments_file=max_seg_lim,
            v_giay_max_mm_s=v_cap,
            t_giat_s=t_giat_eff,
            nguon_datn=nguon_eff,
            che_do_xuat=xuat_eff,
        )
        kh_topp.che_do_lap_lich = che_do_lap_lich
        kh_topp.info["che_do_lap_lich"] = che_do_lap_lich
        kh_topp.info["t_giat_s"] = t_giat_eff
        if che_do_lap_lich == "topp_thu_nghiem":
            kh_topp.warnings.insert(0, "Đang dùng TOPP+vid95 (thử nghiệm, rung cao hơn fit_timing).")
            kh_topp.info["v_video_p95_mm_s"] = v_cap

        if isinstance(cb_giay, dict) and cb_giay.get("vua_giay") is False:
            kh_topp.info["canh_bao_kho_giay"] = cb_giay

        if not is_pvt_mode:
            bt_info = kiem_tra_bang_thong_va_hang_doi_16(
                kh_topp.segments,
                baudrate=spec_nguon.default_baudrate,
                queue_cap=spec_nguon.queue_cap,
                nguon_datn=nguon_eff,
            )
            oracle_info = _kiem_tra_oracle_c_move(
                kh_topp.points, kh_topp.segments, scales=scales_eff, nguon_datn=nguon_eff
            )
            kh_topp.info["bang_thong"] = bt_info
            kh_topp.info["oracle_c"] = oracle_info
            if not bt_info.get("ok"):
                issues.append(
                    f"Vượt băng thông UART hoặc nghẽn hàng đợi {spec_nguon.queue_cap}: min_dt={bt_info.get('min_dt_us')}µs, "
                    f"TX={bt_info.get('tx_util_pct')}%, RX={bt_info.get('rx_util_pct_mode2')}%, "
                    f"underrun={bt_info.get('q16_underrun')}, overflow={bt_info.get('q16_overflow')}"
                )
            if not oracle_info.get("ok"):
                issues.append(
                    f"Oracle C MOVE phát hiện {oracle_info.get('so_loi')} lỗi MOVE "
                    f"(đầu tiên tại #{oracle_info.get('loi_dau_tien_idx')})"
                )

        if issues:
            kh_topp.issues = list(issues) + list(kh_topp.issues)
            kh_topp.ok = False

        if che_do_lap_lich == "viet_nhanh_nhat" and tinh_so_sanh_em and kh_topp.ok:
            try:
                kh_em = lap_ke_hoach_khong_deu(
                    qd_use,
                    bat_co=True,
                    spacing_mm=float(spacing_mm),
                    dt_s=SMOOTH_DEFAULT_DT_S,
                    max_rate=rates,
                    max_accel=accels,
                    bu_truoc=bool(bu_truoc),
                    auto_nang_dt=True,
                    max_segments_file=max_seg_lim,
                    t_giat_s=SMOOTH_DEFAULT_TJ_S,
                    nguon_datn=nguon_eff,
                    che_do_xuat=xuat_eff,
                )
                if kh_em.ok and kh_em.duration_s > 0.0 and kh_topp.duration_s > 0.0:
                    kh_topp.info["thoi_gian_che_do_em_s"] = round(float(kh_em.duration_s), 2)
                    kh_topp.info["thoi_gian_d2_che_do_em_s"] = round(float(kh_em.phase_durations_s[1]), 2)
                    kh_topp.info["he_so_nhanh_vs_em"] = round(
                        float(kh_em.duration_s) / max(float(kh_topp.duration_s), 1e-6), 2
                    )
            except Exception:
                pass
        return kh_topp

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
            dt_s=dt_use_s,
            dt_us_thuc_te=dt_us_cfg,
            che_do_lap_lich=che_do_lap_lich,
            v_max_rps=v_rps_eff,
            a_max_rps2=a_rps2_eff,
            rates=rates,
            accels=accels,
            nguon_datn=nguon_eff,
            kieu_lenh="MOVE",
            scales=scales_eff,
        )

    but_xuong_planned: Optional[np.ndarray] = None
    try:
        if che_do_lap_lich == "fit_timing":
            (
                checked_raw,
                phase_durations_s,
                phase_points,
                but_xuong_planned,
                split_info,
                split_warnings,
            ) = _lap_lich_fit_timing_da_phan(
                mods=mods,
                qd_use=qd_use,
                rates=rates,
                accels=accels,
                dt_us_cfg=dt_us_cfg,
                scales=scales_eff,
                max_seg_part=MAX_SEGMENTS_TIMER4_PER_PART,
            )
            info["optimized_durations"] = phase_durations_s
            info["phase_points"] = phase_points
            info.update(split_info)
            warnings.extend(split_warnings)
        else:
            if all(r >= 15000 for r in rates) and any(3000 <= a < 10000 for a in accels):
                warnings.append(
                    "excel_cycle tự hạ dt_us=10000 khi rates>=15000, 3000<=accel<10000 có thể vượt giới hạn 100000 mẫu."
                )
            raw_d2 = qd_use.to_raw_d2()
            checked_raw = traj.excel_cycle(
                None,
                spacing_mm=float(spacing_mm),
                dt_s=dt_use_s,
                steps_per_degree=scales_eff,
                info=info,
                max_rate=rates,
                max_accel=accels,
                raw_data=raw_d2,
            )
            phase_dur_raw = info.get("optimized_durations", (0.0, float(checked_raw[-1][0]) if len(checked_raw) else 0.0, 0.0))
            phase_pts_raw = info.get("phase_points", (0, len(checked_raw), 0))
            phase_durations_s = tuple(float(x) for x in phase_dur_raw[:3])  # type: ignore[assignment]
            phase_points = tuple(int(x) for x in phase_pts_raw[:3])  # type: ignore[assignment]
    except Exception as exc:
        msg_exc = str(exc)
        if any(tok in msg_exc.lower() for tok in ("100000", "timer4", "quá nhiều", "max_points", "segment")):
            if GIOI_HAN_DOAN_CU:
                info["vuot_timer4"] = True
            info["goi_y_topp"] = True
            issues.append(
                f"Lỗi lập lịch ({che_do_lap_lich}): {msg_exc} — Gợi ý: chọn bộ lập lịch 'Viết nhanh nhất (TOPP — mặc định)'."
            )
        else:
            issues.append(f"Lỗi lập lịch ({che_do_lap_lich}): {msg_exc}")
        return _tao_ke_hoach_loi(
            issues=issues,
            warnings=warnings,
            info=info,
            bu_truoc=bool(bu_truoc),
            spacing_mm=float(spacing_mm),
            dt_s=dt_use_s,
            dt_us_thuc_te=dt_us_cfg,
            che_do_lap_lich=che_do_lap_lich,
            v_max_rps=v_rps_eff,
            a_max_rps2=a_rps2_eff,
            rates=rates,
            accels=accels,
        )

    points_goc = np.ascontiguousarray(checked_raw, dtype=np.float64)
    dt_arr = np.diff(points_goc[:, 0])
    cac_dt_us = info.get("cac_dt_us")
    if isinstance(cac_dt_us, (list, tuple)) and len(cac_dt_us) > 0:
        dt_us_thuc_te = int(max(int(x) for x in cac_dt_us))
    else:
        dt_us_thuc_te = int(round(float(np.median(dt_arr)) * 1_000_000.0)) if len(dt_arr) else dt_us_cfg
    if che_do_lap_lich == "excel_cycle" and dt_us_thuc_te < dt_us_cfg:
        msg_dt = (
            f"excel_cycle tự hạ dt_us={dt_us_thuc_te} µs (trajectory.py L768-774 do góc nhọn & rates>=15000) "
            f"nên pha d2 kéo dài thành {phase_durations_s[1]:.2f} s; dùng fit_timing dt=20ms sẽ gọn hơn."
        )
        info["ly_do_chenh_lech"] = msg_dt
        warnings.append(msg_dt)

    du_rad: Optional[np.ndarray] = None
    if bu_truoc:
        from .lqg.bu_truoc import bu_truoc_bien_dang

        t_arr = points_goc[:, 0]
        q_rad = np.radians(points_goc[:, 1:7])
        buoc_mau = max(0.01, float(t_arr[-1] - t_arr[0]) / 4000.0)
        # 19/12 (Claude): bu theo dung mo hinh cua nguon dang dung (v461 -> M, G, k, b cua v461).
        q_cmd_rad, du_rad = bu_truoc_bien_dang(q_rad, t_arr, buoc_mau_s=buoc_mau, model=('v461' if str(nguon_eff) == 'v461' else 'm2026'))
        points = points_goc.copy()
        points[:, 1:7] = np.degrees(q_cmd_rad)

        # Nếu bù trước làm bước gia tốc vượt giới hạn A_max hiện tại (ví dụ A=10 rps² = 4000 step/s²),
        # dùng fit_timing giãn nhẹ thời gian của points để động cơ không vượt trần tốc độ/gia tốc.
        pf_bt = traj.preflight_check_batch(points, scales_eff, max_rate=rates, max_accel=accels)
        if not bool(pf_bt.get("is_valid", False)):
            dt_fit_us = max(10000, dt_us_thuc_te)
            cac_phan_cur = info.get("cac_phan") or []
            if len(cac_phan_cur) > 1 or len(points) > 90000 or (GIOI_HAN_DOAN_CU and len(points) > MAX_SEGMENTS_TIMER4):
                # Giãn từng phần độc lập để không chạm ngưỡng nội bộ 100000 mẫu
                t_rel = t_arr - t_arr[0]
                max_pts_bt = max(2, int(round(float(t_rel[-1]) * 1_000_000.0 / dt_fit_us)) * 2 + 5000)
                if max_pts_bt <= 95000:
                    pts_fit, _ = traj.fit_timing(
                        np.column_stack([t_rel, points[:, 1:7]]),
                        scales_eff,
                        max_points=max_pts_bt,
                        interval_us=dt_fit_us,
                        max_rate=rates,
                        max_accel=accels,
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
                    du_rad = np.radians(points[:, 1:7] - points_goc[:, 1:7])
                    warnings.append(
                        f"Đã giãn nhẹ thời gian qua fit_timing sau bù trước ({float(t_arr[-1]):.1f}s -> {float(t_new[-1]):.1f}s) để thỏa giới hạn bước."
                    )
                else:
                    scale_bt = 1.25
                    t_scaled = t_arr * scale_bt
                    points[:, 0] = t_scaled
                    points_goc[:, 0] = t_scaled
                    phase_durations_s = tuple(float(x) * scale_bt for x in phase_durations_s)  # type: ignore[assignment]
                    warnings.append(
                        f"Đã giãn thời gian {scale_bt:.2f}x sau bù trước ({float(t_arr[-1]):.1f}s -> {float(t_scaled[-1]):.1f}s) để thỏa giới hạn bước."
                    )
            else:
                pts_fit, _ = traj.fit_timing(
                    points, scales_eff, interval_us=dt_fit_us, max_rate=rates, max_accel=accels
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
                du_rad = np.radians(points[:, 1:7] - points_goc[:, 1:7])
                warnings.append(
                    f"Đã giãn nhẹ thời gian qua fit_timing sau bù trước ({float(t_arr[-1]):.1f}s -> {float(t_new[-1]):.1f}s) để thỏa giới hạn bước."
                )

        q_min = np.asarray(ts_mod.Q_MIN_DO, dtype=np.float64)
        q_max = np.asarray(ts_mod.Q_MAX_DO, dtype=np.float64)
        if np.any(points[:, 1:7] < q_min - 1e-6) or np.any(points[:, 1:7] > q_max + 1e-6):
            issues.append("Góc sau bù trước biến dạng vượt giới hạn hành trình khớp")
    else:
        points = points_goc.copy()

    try:
        segments = list(
            traj.to_segments(points, scales_eff, max_rate=rates, max_accel=accels)
        )
    except Exception as exc:
        issues.append(f"Lỗi chuyển đổi segments: {exc}")
        segments = []

    prepacked = proto.segments_array_to_move_payloads(segments, as_list=True) if segments else []
    preflight = traj.preflight_check_batch(
        points, scales_eff, max_rate=rates, max_accel=accels
    )
    if not bool(preflight.get("is_valid", False)):
        for err in preflight.get("errors", []):
            issues.append(str(err))

    adv_issues, adv_warnings = _kiem_tra_an_toan_nang_cao(
        mods, points, scales_eff, rates, accels, interval_us=dt_us_thuc_te
    )
    issues.extend(adv_issues)
    warnings.extend(adv_warnings)

    max_seg_check = int(info.get("max_segments_phan", len(segments)))
    if GIOI_HAN_DOAN_CU:
        info["max_segments_timer4"] = int(MAX_SEGMENTS_TIMER4)
        if max_seg_check > MAX_SEGMENTS_TIMER4:
            info["vuot_timer4"] = True
            info["goi_y_topp"] = True
            msg_t4 = (
                f"Vượt giới hạn di sản {MAX_SEGMENTS_TIMER4} đoạn MOVE ({max_seg_check} > {MAX_SEGMENTS_TIMER4}). "
                f"Gợi ý: chọn bộ lập lịch 'Viết nhanh nhất (TOPP — mặc định)'."
            )
            warnings.append(msg_t4)
        else:
            info["vuot_timer4"] = False
    else:
        info["max_segments_timer4"] = 0
        info["vuot_timer4"] = False

    bt_info = kiem_tra_bang_thong_va_hang_doi_16(
        segments,
        baudrate=spec_nguon.default_baudrate,
        queue_cap=spec_nguon.queue_cap,
        nguon_datn=nguon_eff,
    )
    oracle_info = _kiem_tra_oracle_c_move(points, segments, scales=scales_eff, nguon_datn=nguon_eff)
    info["bang_thong"] = bt_info
    info["oracle_c"] = oracle_info
    if segments and not bt_info.get("ok"):
        issues.append(
            f"Vượt băng thông UART hoặc nghẽn hàng đợi {spec_nguon.queue_cap}: min_dt={bt_info.get('min_dt_us')}µs, "
            f"TX={bt_info.get('tx_util_pct')}%, RX={bt_info.get('rx_util_pct_mode2')}%"
        )
    if segments and not oracle_info.get("ok"):
        issues.append(
            f"Oracle C MOVE phát hiện {oracle_info.get('so_loi')} lỗi MOVE "
            f"(đầu tiên tại #{oracle_info.get('loi_dau_tien_idx')})"
        )

    if but_xuong_planned is None or len(but_xuong_planned) != len(points):
        but_xuong_planned = _uoc_luong_but_xuong_planned(mods, points_goc, qd_use, phase_points)

    dt_arr_eff = np.diff(points[:, 0])
    thoi_gian_noi_home_s = float(phase_durations_s[0] + phase_durations_s[2])
    thoi_gian_viet_s = float(np.sum(dt_arr_eff[but_xuong_planned[:-1]])) if len(dt_arr_eff) else 0.0
    thoi_gian_nhac_but_s = max(0.0, float(phase_durations_s[1]) - thoi_gian_viet_s)
    thoi_gian_di_chuyen_s = thoi_gian_nhac_but_s + thoi_gian_noi_home_s
    ok = bool(preflight.get("is_valid", False)) and (len(issues) == 0) and (len(segments) > 0)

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
        info={k: v for k, v in info.items() if k != "segments"},
        bu_truoc=bool(bu_truoc),
        du_bu_truoc_rad=du_rad,
        scales=scales_eff,
        spacing_mm=float(spacing_mm),
        dt_s=dt_use_s,
        dt_us_thuc_te=dt_us_thuc_te,
        che_do_lap_lich=che_do_lap_lich,
        v_max_rps=v_rps_eff,
        a_max_rps2=a_rps2_eff,
        max_rate=rates,
        max_accel=accels,
        thoi_gian_viet_s=thoi_gian_viet_s,
        thoi_gian_nhac_but_s=thoi_gian_nhac_but_s,
        thoi_gian_noi_home_s=thoi_gian_noi_home_s,
        thoi_gian_di_chuyen_s=thoi_gian_di_chuyen_s,
        nguon_datn=nguon_eff,
        kieu_lenh="MOVE",
    )


def tao_khung_dung_yen_pvt_q46(
    nguon_datn: str = "v461",
    dwell_ms: int = 300,
    *,
    start_seq: int = 0,
) -> List[bytes]:
    """Tạo chuỗi khung PVT_Q46 đứng yên (dp=0, v=0) tổng thời gian dwell_ms để firmware kéo bù về 0."""
    ms_i = int(dwell_ms)
    if ms_i <= 0:
        return []
    mods = _load_giao_dien_modules(nguon_datn)
    proto = mods["protocol"]
    total_slots = int(round(float(ms_i) * 400.0))  # 1 ms = 400 slot (2.5 us/slot)
    segs: List[Tuple[int, Tuple[int, ...], Tuple[int, ...], Tuple[int, ...]]] = []
    zero6 = (0, 0, 0, 0, 0, 0)
    while total_slots > 0:
        chunk = min(24000, total_slots)
        if chunk < 800:
            chunk = 800
        segs.append((chunk, zero6, zero6, zero6))
        total_slots -= chunk
    if hasattr(proto, "pack_pvt_q46_frames"):
        return list(proto.pack_pvt_q46_frames(segs, start_seq=int(start_seq) & 0xFF, as_bytes=False))
    # Fallback nếu nguồn không có pack_pvt_q46_frames
    frames: List[bytes] = []
    seq = int(start_seq) & 0xFF
    for chunk, *_ in segs:
        dt_us = max(2000, int(round(chunk * 2.5)))
        frames.append(proto.frame(proto.MOVE, seq, struct.pack("<I6i", dt_us, 0, 0, 0, 0, 0, 0)))
        seq = (seq + 1) & 0xFF
    return frames


def dong_goi_khung_move(
    ke_hoach: KeHoachChay,
    *,
    start_seq: int = 0,
    them_dung_yen_cuoi_ms: int = 0,
) -> List[bytes]:
    """Đóng gói toàn bộ chuỗi lệnh thành khung UART hoàn chỉnh (MOVE 36 B hoặc PVT Q46 132 B)."""
    mods = _load_giao_dien_modules(getattr(ke_hoach, "nguon_datn", None))
    proto = mods["protocol"]
    frames: List[bytes] = []
    seq = int(start_seq) & 0xFF
    if getattr(ke_hoach, "kieu_lenh", "MOVE") == "PVT_Q46":
        cmd_id = int(getattr(proto, "PVT_Q46", 0x2A))
        for raw in ke_hoach.prepacked_payloads:
            payload124 = raw[6:130] if len(raw) == 132 else raw
            frames.append(proto.frame(cmd_id, seq, payload124))
            seq = (seq + 1) & 0xFF
        if int(them_dung_yen_cuoi_ms) > 0:
            frames.extend(
                tao_khung_dung_yen_pvt_q46(
                    getattr(ke_hoach, "nguon_datn", "v461"),
                    int(them_dung_yen_cuoi_ms),
                    start_seq=seq,
                )
            )
        return frames
    for payload in ke_hoach.prepacked_payloads:
        frames.append(proto.frame(proto.MOVE, seq, payload))
        seq = (seq + 1) & 0xFF
    if int(them_dung_yen_cuoi_ms) > 0:
        rem_us = int(them_dung_yen_cuoi_ms) * 1000
        while rem_us > 0:
            dt_us = min(60000, rem_us)
            if dt_us < 2000:
                dt_us = 2000
            frames.append(proto.frame(proto.MOVE, seq, struct.pack("<I6i", dt_us, 0, 0, 0, 0, 0, 0)))
            seq = (seq + 1) & 0xFF
            rem_us -= dt_us
    return frames


def liet_ke_cong_com() -> List[str]:
    """Liệt kê cổng COM hiện có (trả [] nếu thiếu pyserial)."""
    try:
        from serial.tools import list_ports  # type: ignore
    except ImportError:
        return []
    return [str(p.device) for p in list_ports.comports()]


def _pack_telem21_schema2_page0(
    *,
    seq: int,
    t_us: int,
    mode: int,
    ap_dung: int,
    q_ref_rad: np.ndarray,
    q_enc_rad: np.ndarray,
    v_enc_rad_s: np.ndarray,
    u_rad: np.ndarray,
    xung_bu: np.ndarray,
    v_ref_rad_s: np.ndarray,
    gains: Dict[str, Any],
    flags: int = 0,
    isr_cycles: int = 420,
) -> bytes:
    """Đóng gói 116 byte payload telemetry type 21 schema 2 (chỉ encoder, không IMU)."""
    payload = bytearray(116)
    struct.pack_into(
        "<BBHIBBBBII",
        payload,
        0,
        0,
        2,
        seq & 0xFFFF,
        int(t_us) & 0xFFFFFFFF,
        int(mode) & 0xFF,
        int(ap_dung) & 0xFF,
        0,
        int(flags) & 0xFF,
        0,
        int(isr_cycles) & 0xFFFFFFFF,
    )
    dq_step = np.asarray(gains["DQ_STEP"], dtype=np.float64)
    d_enc = np.asarray(gains["DELTA_ENC"], dtype=np.float64)
    sgn = np.asarray(gains["ENC_SIGN"], dtype=np.float64)

    ref_steps = [int(round(float(q_ref_rad[j] / dq_step[j]))) for j in range(6)]
    enc_counts = [int(round(float(q_enc_rad[j] / (d_enc[j] * sgn[j])))) for j in range(6)]
    v_enc_mr = [int(np.clip(round(float(v_enc_rad_s[j] * 1000.0)), -32768, 32767)) for j in range(6)]
    u_urad = [int(np.clip(round(float(u_rad[j] * 1_000_000.0)), -32768, 32767)) for j in range(6)]
    xb_i16 = [int(np.clip(int(xung_bu[j]), -32768, 32767)) for j in range(6)]
    v_ref_mr = [int(np.clip(round(float(v_ref_rad_s[j] * 1000.0)), -32768, 32767)) for j in range(6)]

    struct.pack_into("<6i", payload, 20, *ref_steps)
    struct.pack_into("<6i", payload, 44, *enc_counts)
    struct.pack_into("<6h", payload, 68, *v_enc_mr)
    struct.pack_into("<6h", payload, 80, *u_urad)
    struct.pack_into("<6h", payload, 92, *xb_i16)
    struct.pack_into("<6h", payload, 104, *v_ref_mr)
    return bytes(payload)


class DieuKhienSTM32:
    """Bộ điều khiển giao thức STM32 hỗ trợ chế độ Giả lập (không COM) và COM thật."""

    def __init__(self, *, gia_lap: bool = True, nguon_datn: Optional[str] = None) -> None:
        self.nguon_datn: str = chuan_hoa_nguon_datn(nguon_datn)
        spec_n = lay_thong_so_nguon(self.nguon_datn)
        self._mods = _load_giao_dien_modules(self.nguon_datn)
        ts = self._mods["thong_so_robot"]
        self.q_home_deg = np.asarray(ts.Q_HOME_DO, dtype=np.float64)
        self.scales = np.asarray(spec_n.scales_step_per_deg, dtype=np.float64)

        self.gia_lap: bool = bool(gia_lap)
        self.connected: bool = False
        self.port_name: Optional[str] = None
        self._serial: Any = None

        self.on: bool = False
        self.homed: bool = False
        self.running: bool = False
        self.paused: bool = False
        self.firmware_moving: bool = False
        self.faults: int = 0
        self.queue_estimate: int = 0
        self.ctrl_mode: int = 0
        self.ctrl_ap_dung: int = 0
        self.last_ctrl_status_v461: Optional[Dict[str, Any]] = None
        self.fw_cho_phep_ap_dung: bool = False
        self.fw_app_version: Optional[int] = None

        self.q_enc_deg: np.ndarray = self.q_home_deg.copy()
        self.commanded_steps: np.ndarray = np.rint(self.q_home_deg * self.scales).astype(np.int64)
        self._seq: int = 0
        self.sent_frames: List[bytes] = []
        self.sent_frame_count: int = 0
        self.logs: List[str] = []

    def _next_seq(self) -> int:
        s = self._seq & 0xFF
        self._seq = (self._seq + 1) & 0xFF
        return s

    def _ghi_log(self, msg: str) -> None:
        stamp = time.strftime("%H:%M:%S")
        self.logs.append(f"[{stamp}] {msg}")

    def _gui_khung(self, raw_frame: bytes) -> None:
        self.sent_frame_count += 1
        self.sent_frames.append(raw_frame)
        if len(self.sent_frames) > 2048:
            del self.sent_frames[: len(self.sent_frames) - 2048]
        if not self.gia_lap and self._serial is not None:
            self._serial.write(raw_frame)

    def co_dang_chay(self) -> bool:
        return bool(self.running or self.firmware_moving or self.queue_estimate > 0)

    def ket_noi_gia_lap(self) -> None:
        if self._serial is not None:
            self.ngat_ket_noi()
        self.gia_lap = True
        self.connected = True
        self.port_name = "GIA_LAP"
        self.faults = 0
        self.queue_estimate = 0
        self._ghi_log("Đã kết nối chế độ GIẢ LẬP (không mở cổng COM)")

    def ket_noi_com(self, port: str, baudrate: int = DEFAULT_BAUDRATE) -> None:
        if self.gia_lap:
            raise RuntimeError("Đang bật chế độ GIẢ LẬP — tắt GIẢ LẬP trước khi mở cổng COM thật")
        if not port:
            raise ValueError("Chưa chọn tên cổng COM")
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise RuntimeError("Thiếu thư viện pyserial trong môi trường hiện tại") from exc
        self._serial = serial.Serial(
            port, int(baudrate), bytesize=8, parity="N", stopbits=1, timeout=0.05
        )
        self.connected = True
        self.port_name = str(port)
        self.fw_app_version = None
        self._ghi_log(f"Đã mở cổng COM {port} @ {baudrate} {SERIAL_FORMAT}")
        try:
            self.hoi_phien_ban_com()
        except Exception as exc:  # không chặn kết nối; chỉ báo trong nhật ký
            self._ghi_log(f"Không hỏi được phiên bản firmware: {exc}")

    def hoi_phien_ban_com(self, cho_s: float = 0.6) -> Optional[int]:
        """19/12 (Claude): gửi APP_VERSION_QUERY (12) qua COM thật, chờ APP_VERSION_REPLY (13) và ghi nhật ký.

        Chỉ là lệnh đọc. Trả về số phiên bản (vd 461) hoặc None; nhật ký ghi rõ trường hợp lỗi
        (không có byte / có byte nhưng không ra khung = sai baud / có khung khác).
        """
        if self.gia_lap or self._serial is None:
            return None
        proto = self._mods["protocol"]
        q_kind = int(getattr(proto, "APP_VERSION_QUERY", 12))
        r_kind = int(getattr(proto, "APP_VERSION_REPLY", 13))
        try:
            self._serial.reset_input_buffer()
        except Exception:
            pass
        self._gui_khung(proto.frame(q_kind, self._next_seq(), b""))
        dec = proto.Decoder()
        n_byte = 0
        kinds: List[int] = []
        t_end = time.monotonic() + float(cho_s)
        while time.monotonic() < t_end:
            n_wait = int(getattr(self._serial, "in_waiting", 0) or 0)
            chunk = self._serial.read(max(1, n_wait))
            if not chunk:
                continue
            n_byte += len(chunk)
            for kind, _seq, payload in dec.feed(chunk):
                kinds.append(int(kind))
                if int(kind) == r_kind and len(payload) == 2:
                    ver = int(struct.unpack("<H", payload)[0])
                    self.fw_app_version = ver
                    self._ghi_log(f"Firmware trả lời: phiên bản {ver}")
                    return ver
        if n_byte == 0:
            self._ghi_log("Firmware KHÔNG trả lời (0 byte): board chưa chạy/chưa RESET, hoặc dây PA9 -> RXD CP2102 / GND chưa đúng")
        elif not kinds:
            self._ghi_log(f"Nhận {n_byte} byte nhưng không ra khung (rác {getattr(dec, 'bad', '?')}): sai baud — kiểm thạch anh board (firmware giả định 25 MHz)")
        else:
            self._ghi_log(f"Nhận khung {sorted(set(kinds))} nhưng không có trả lời phiên bản")
        return None

    def ngat_ket_noi(self) -> None:
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None
        self.connected = False
        self.running = False
        self.paused = False
        self.on = False
        self.ctrl_ap_dung = 0
        self.last_ctrl_status_v461 = None
        self.fw_cho_phep_ap_dung = False
        self._ghi_log(f"Đã ngắt kết nối ({self.port_name or '-'})")
        self.port_name = None

    def bat_dong_co(self, enable: bool = True) -> bytes:
        if not self.connected:
            raise RuntimeError("Chưa kết nối điều khiển (hãy bật GIẢ LẬP hoặc mở COM)")
        proto = self._mods["protocol"]
        frame = proto.frame(proto.ENABLE, self._next_seq(), b"\x01" if enable else b"\x00")
        self._gui_khung(frame)
        self.on = bool(enable)
        if not enable:
            self.running = False
            self.paused = False
        self._ghi_log(f"ENABLE = {1 if enable else 0}")
        return frame

    def ve_home(self) -> bytes:
        if not self.connected:
            raise RuntimeError("Chưa kết nối điều khiển")
        if not self.on:
            raise RuntimeError("Chưa bật động cơ (ON) trước khi HOME")
        if self.co_dang_chay():
            raise RuntimeError("Không thể HOME khi robot đang chạy")
        proto = self._mods["protocol"]
        frame = proto.frame(proto.HOME, self._next_seq(), b"")
        self._gui_khung(frame)
        if self.gia_lap:
            self.q_enc_deg = self.q_home_deg.copy()
            self.commanded_steps = np.rint(self.q_home_deg * self.scales).astype(np.int64)
            self.homed = True
        self._ghi_log("Đã gửi HOME -> q = Q_HOME_DO")
        return frame

    def tam_dung(self) -> bytes:
        if not self.connected:
            raise RuntimeError("Chưa kết nối điều khiển")
        proto = self._mods["protocol"]
        frame = proto.pack_pause(self._next_seq())
        self._gui_khung(frame)
        self.paused = True
        self._ghi_log("Đã gửi PAUSE")
        return frame

    def tiep_tuc(self) -> bytes:
        if not self.connected:
            raise RuntimeError("Chưa kết nối điều khiển")
        proto = self._mods["protocol"]
        frame = proto.pack_resume(self._next_seq())
        self._gui_khung(frame)
        self.paused = False
        self._ghi_log("Đã gửi RESUME")
        return frame

    def dung_khan_cap(self) -> bytes:
        if not self.connected:
            raise RuntimeError("Chưa kết nối điều khiển")
        proto = self._mods["protocol"]
        frame = proto.frame(proto.STOP, self._next_seq(), b"")
        self._gui_khung(frame)
        self.running = False
        self.paused = False
        self.firmware_moving = False
        self.queue_estimate = 0
        self._ghi_log("STOP khẩn cấp!")
        return frame

    def dat_che_do_dieu_khien(self, mode: int, ap_dung: int = 0) -> bytes:
        """Gửi SET_CTRL_MODE (=22) qua tich_hop/stm32_link.py — CHẶN nếu robot đang chạy."""
        if self.co_dang_chay():
            raise RuntimeError(
                "Không được đổi chế độ LQR/LQG khi robot đang chạy hoặc còn lệnh trong hàng đợi"
            )
        frame = set_ctrl_mode_frame(int(mode), int(ap_dung), seq=self._next_seq())
        if self.connected:
            self._gui_khung(frame)
        self.ctrl_mode = int(mode)
        self.ctrl_ap_dung = int(ap_dung)
        ten_che_do = CHE_DO.get(self.ctrl_mode, str(self.ctrl_mode))
        nhan_ad = "Áp dụng" if self.ctrl_ap_dung else "Quan sát"
        self._ghi_log(f"SET_CTRL_MODE(=22): {self.ctrl_mode} {ten_che_do} | {nhan_ad}")
        return frame

    def dat_che_do_dieu_khien_v461(
        self,
        mode: int,
        ap_dung: int = 0,
        *,
        cho_phep_ap_dung: Optional[bool] = None,
    ) -> bytes:
        """Gửi ROBOT_CTRL_MODE (0x30): mặc định chỉ quan sát; chỉ cho apply=1 khi firmware báo Ảnh B."""
        if self.co_dang_chay():
            raise RuntimeError(
                "Không được đổi chế độ LQR/LQG khi robot đang chạy hoặc còn lệnh trong hàng đợi"
            )
        mode_i = int(mode)
        ap_i = int(ap_dung)
        allow_b = self.fw_cho_phep_ap_dung if cho_phep_ap_dung is None else bool(cho_phep_ap_dung)
        if ap_i != 0:
            if not allow_b:
                raise ValueError(
                    "Firmware chưa báo Ảnh B (0x96[71] bit 4 = 0); apply=1 bị chặn để an toàn"
                )
            if mode_i == 0:
                raise ValueError("Không thể bật apply=1 với mode=0 (KHÔNG)")
        frame = ctrl_mode_v461_frame(mode_i, ap_i, seq=self._next_seq(), cho_phep_ap_dung=allow_b)
        if self.connected:
            self._gui_khung(frame)
        self.ctrl_mode = mode_i
        self.ctrl_ap_dung = ap_i if allow_b else 0
        ten_che_do = CHE_DO.get(self.ctrl_mode, str(self.ctrl_mode))
        nhan_ad = "Vòng kín Ảnh B (apply=1)" if self.ctrl_ap_dung else "Chỉ quan sát (apply=0)"
        self._ghi_log(f"ROBOT_CTRL_MODE(0x30): {self.ctrl_mode} {ten_che_do} | {nhan_ad}")
        return frame

    def doc_trang_thai_lqg_v461(
        self,
        *,
        sim_plot_results: Optional[Dict[str, Any]] = None,
        sim_metrics: Optional[Dict[str, Any]] = None,
        gia_lap_anh_b: bool = False,
    ) -> Dict[str, Any]:
        """Gửi ROBOT_CTRL_STATUS (0x31) và giải mã khung 0x96 (70 B hoặc 86 B LE); GIẢ LẬP dùng dữ liệu mô phỏng."""
        req_seq = self._next_seq()
        req = ctrl_status_v461_frame(seq=req_seq)
        if not self.gia_lap and self.connected and self._serial is not None:
            # 19/12 (Claude): bo byte cu con trong bo dem truoc khi hoi, de dem byte nhan cho dung.
            try:
                self._serial.reset_input_buffer()
            except Exception:
                pass
        if self.connected:
            self._gui_khung(req)

        if not self.gia_lap:
            if not self.connected or self._serial is None:
                raise RuntimeError("Chưa kết nối cổng COM thật")
            dec = TelemetryDecoder()
            n_byte = 0
            kinds_seen: List[int] = []
            t_deadline = time.monotonic() + 1.0  # 19/12: 0,35 s -> 1,0 s
            while time.monotonic() < t_deadline:
                n_wait = int(getattr(self._serial, "in_waiting", 0) or 0)
                chunk = self._serial.read(max(1, n_wait))
                if chunk:
                    n_byte += len(chunk)
                    for item in dec.feed(chunk):
                        if len(kinds_seen) < 16:
                            kinds_seen.append(int(item.get("type", -1)))
                        if item.get("type") == ROBOT_CTRL_STATUS_REPLY:
                            item["gia_lap"] = False
                            item["nguon_du_lieu"] = f"com:{self.port_name}"
                            item["req_frame_hex"] = req.hex()
                            self.last_ctrl_status_v461 = item
                            self.fw_cho_phep_ap_dung = bool(item.get("image_b", False))
                            self._ghi_log(
                                f"ROBOT_CTRL_STATUS(0x31)->0x96({item.get('payload_len', 70)}B): "
                                f"mode={item['mode']} tick={item['tick']} max_cyc={item['max_cycles']} "
                                f"imgB={int(self.fw_cho_phep_ap_dung)}"
                            )
                            return item
            bad = int(getattr(dec.decoder, "bad", 0)); crc = int(getattr(dec.decoder, "crc_errors", 0))
            if n_byte == 0:
                goi_y = ("không nhận được byte nào: board chưa chạy (chưa RESET sau khi nạp) hoặc dây TX của board (PA9) "
                         "chưa tới RXD của CP2102 / thiếu GND chung")
            elif not kinds_seen:
                goi_y = (f"nhận {n_byte} byte nhưng không ra khung nào (rác {bad}, lỗi CRC {crc}): sai tốc độ baud — "
                         "thường do thạch anh board khác 25 MHz; chạy scripts_claude/chan_doan_com.py để dò")
            else:
                goi_y = (f"nhận khung loại {sorted(set(kinds_seen))} nhưng không có 0x96: firmware trên board không phải "
                         "bản LENH17 (thiếu lệnh 0x31)")
            self._ghi_log(f"0x31 hết giờ: {goi_y}")
            raise RuntimeError(f"Hết thời gian chờ khung 0x96 qua COM — {goi_y}")

        mode_i = int(self.ctrl_mode) if int(self.ctrl_mode) in CHE_DO else 0
        mode_name = CHE_DO.get(mode_i, "KHONG")
        if sim_plot_results and mode_name in sim_plot_results:
            ent = sim_plot_results[mode_name]
            t_arr = np.asarray(ent.get("t_s", []), dtype=np.float64)
            u_arr = np.asarray(ent.get("u", []), dtype=np.float32)
            xb_arr = np.asarray(ent.get("xung_bu", []), dtype=np.int32)
            eq_arr = np.asarray(ent.get("e_q", []), dtype=np.float32)
            tick = int(len(t_arr))
            u_vec = u_arr[-1] if len(u_arr) else np.zeros(6, dtype=np.float32)
            hold_vec = xb_arr[-1] if len(xb_arr) else np.zeros(6, dtype=np.int32)
            eq_vec = eq_arr[-1] if len(eq_arr) else np.zeros(6, dtype=np.float32)
            max_cycles = 0 if mode_i == 0 else 420
            nguon_du_lieu = "mo_phong_tab3"
        else:
            from .lqg.bo_dieu_khien import BoDieuKhien
            from .lqg.gains import (
                DEFAULT_LQG_V2_HEADER,
                DEFAULT_LQG_V461_HEADER,
                DEFAULT_LQR_HEADER,
                DEFAULT_LQR_V461_HEADER,
                doc_he_so,
                doc_he_so_lqr,
            )

            g_path = DEFAULT_LQG_V461_HEADER if DEFAULT_LQG_V461_HEADER.is_file() else DEFAULT_LQG_V2_HEADER
            lqr_path = DEFAULT_LQR_V461_HEADER if DEFAULT_LQR_V461_HEADER.is_file() else DEFAULT_LQR_HEADER
            g_sel = doc_he_so(g_path)
            lqr_sel = doc_he_so_lqr(lqr_path) if lqr_path.is_file() else None
            ctrl_sim = BoDieuKhien(mode=mode_i, ap_dung=0, gains=g_sel, lqr_gains=lqr_sel)
            yq = np.full(6, 1.5e-3, dtype=np.float32)
            yw = np.full(6, 1.5e-2, dtype=np.float32)
            res_step: Dict[str, Any] = {}
            n_steps = 20
            for _ in range(n_steps):
                res_step = ctrl_sim.step(yq, yw, apply=0)
            tick = 0 if mode_i == 0 else n_steps
            max_cycles = 0 if mode_i == 0 else 420
            u_vec = np.asarray(res_step.get("u", np.zeros(6)), dtype=np.float32)
            hold_vec = np.asarray(res_step.get("xung_bu", np.zeros(6)), dtype=np.int32)
            eq_vec = np.asarray(res_step.get("innovation_q", np.zeros(6)), dtype=np.float32)
            nguon_du_lieu = "bo_dieu_khien_v461_mo_phong"

        flags_sim = 0x08 | 0x20 | 0x40 | (CTRL_FLAG_IMAGE_B if gia_lap_anh_b else 0)
        ap_sim = int(self.ctrl_ap_dung) if (gia_lap_anh_b and mode_i != 0) else 0
        reply_wire = ctrl_status_reply_v461_frame(
            mode_i,
            ap_sim,
            tick,
            max_cycles,
            u_vec.tolist(),
            hold_vec.tolist(),
            eq_vec.tolist(),
            seq=req_seq,
            alarm_trip_mask=0,
            flags=flags_sim,
            bu_da_phat=[0] * 6,
            commloss_events=0,
            ext86=True,
        )
        decoded = decode_ctrl_status_v461_frame(reply_wire)
        decoded["gia_lap"] = True
        decoded["nguon_du_lieu"] = nguon_du_lieu
        decoded["req_frame_hex"] = req.hex()
        decoded["reply_frame_hex"] = reply_wire.hex()
        if sim_metrics and mode_name in sim_metrics:
            decoded["tcp_rms_mm"] = sim_metrics[mode_name].get("metrics", {}).get("TCP_RMS_mm")
        self.last_ctrl_status_v461 = decoded
        self.fw_cho_phep_ap_dung = bool(decoded.get("image_b", False))
        self._ghi_log(
            f"GIẢ LẬP 0x31->0x96(86B): mode={decoded['mode']} ({decoded['mode_name']}) apply={decoded['apply']} "
            f"tick={decoded['tick']} max|u|={max(abs(x) for x in decoded['u']) * 1000.0:.3f}mrad "
            f"imgB={int(self.fw_cho_phep_ap_dung)}"
        )
        return decoded

    def _chuan_hoa_nguon_theo_ke_hoach(self, ke_hoach: KeHoachChay) -> None:
        kh_nguon = chuan_hoa_nguon_datn(getattr(ke_hoach, "nguon_datn", None))
        if kh_nguon != self.nguon_datn:
            spec_n = lay_thong_so_nguon(kh_nguon)
            self.nguon_datn = kh_nguon
            self._mods = _load_giao_dien_modules(kh_nguon)
            ts = self._mods["thong_so_robot"]
            self.q_home_deg = np.asarray(ts.Q_HOME_DO, dtype=np.float64)
            self.scales = np.asarray(spec_n.scales_step_per_deg, dtype=np.float64)
            self.commanded_steps = np.rint(self.q_enc_deg * self.scales).astype(np.int64)

    def _kiem_tra_dieu_kien_chay(self, ke_hoach: KeHoachChay, require_homed: bool) -> None:
        if not ke_hoach.ok or ke_hoach.n_segments <= 0:
            raise ValueError("Kế hoạch chạy chưa đạt kiểm tra khả thi")
        if not self.connected:
            raise RuntimeError("Chưa kết nối (bật GIẢ LẬP hoặc kết nối COM)")
        if self.co_dang_chay():
            raise RuntimeError("Robot đang chạy hoặc hàng đợi MCU chưa rỗng")
        if not self.on:
            raise RuntimeError("Chưa bật động cơ (ON)")
        if require_homed and not self.homed:
            raise RuntimeError("Robot chưa HOME")
        if self.faults != 0:
            raise RuntimeError(f"Đang có lỗi phần cứng faults={self.faults}")
        self._chuan_hoa_nguon_theo_ke_hoach(ke_hoach)
        p0_steps = np.rint(ke_hoach.points[0, 1:7] * self.scales).astype(np.int64)
        diff = np.abs(p0_steps - self.commanded_steps)
        if np.any(diff > 1):
            raise RuntimeError(
                f"Điểm đầu quỹ đạo {p0_steps.tolist()} lệch vị trí hiện tại {self.commanded_steps.tolist()} (>1 step)"
            )

    def gui_va_chay(
        self,
        ke_hoach: KeHoachChay,
        *,
        log_path: Optional[Path] = None,
        require_homed: bool = True,
        on_progress: Optional[Callable[[int, int], None]] = None,
    ) -> Dict[str, Any]:
        """Thực hiện trình tự ARM -> stream gói MOVE (36 B) hoặc PVT Q46 (132 B).

        Ở chế độ gia_lap=True: đóng gói thật, kiểm chứng toàn bộ khung qua protocol.Decoder,
        mô phỏng pacing hàng đợi QUEUE_CAP (64 ô v461 / 16 ô datn_v1) và tùy chọn ghi file run_*.jsonl schema 2.
        """
        self._kiem_tra_dieu_kien_chay(ke_hoach, require_homed=require_homed)
        proto = self._mods["protocol"]
        kieu_lenh = str(getattr(ke_hoach, "kieu_lenh", "MOVE") or "MOVE")
        expected_cmd = int(getattr(proto, "PVT_Q46", 0x2A)) if kieu_lenh == "PVT_Q46" else int(proto.MOVE)

        arm_frame = proto.frame(proto.ARM, self._next_seq(), b"\x01")
        dwell_cuoi_ms = 300 if int(self.ctrl_ap_dung) == 1 else 0
        n_traj_frames = int(ke_hoach.n_segments)
        motion_frames = dong_goi_khung_move(
            ke_hoach,
            start_seq=self._seq,
            them_dung_yen_cuoi_ms=dwell_cuoi_ms,
        )
        n_dwell_frames = max(0, len(motion_frames) - n_traj_frames)
        self._seq = (self._seq + len(motion_frames)) & 0xFF

        if not self.gia_lap:
            # 19/12 (Claude): tool CHƯA có luồng đọc ACK/NACK/STATUS khi stream, nên không biết hàng đợi firmware
            # còn bao nhiêu ô, không phát hiện NACK/FAULT. Stream mù lên robot thật là không an toàn -> chặn hẳn.
            raise RuntimeError(
                "Chạy robot thật qua TOOL TÍCH HỢP đang bị khóa: tool chưa đọc ACK/STATUS khi stream nên không "
                "kiểm soát được hàng đợi và lỗi. Dùng phần mềm v461 (E:\\STM32\\STM32\\python\\realtime.py) để chạy "
                "robot; tool chỉ dùng cho GIẢ LẬP, đọc trạng thái 0x96 và chọn chế độ 0x30."
            )
            self._gui_khung(arm_frame)
            total_moves = len(motion_frames)
            sent_idx = 0
            q_mcu = 0
            dt_nom_s = max(0.002, float(ke_hoach.dt_us_thuc_te or 20000) * 1e-6)
            while sent_idx < total_moves:
                n_batch = int(
                    proto.compute_lookahead_queue_pacing_batch(
                        q_mcu, 0, total_moves - sent_idx, queue_cap=proto.QUEUE_CAP
                    )
                )
                if n_batch <= 0:
                    time.sleep(min(0.05, 2.0 * dt_nom_s))
                    q_mcu = max(0, q_mcu - 2)
                    continue
                for _ in range(n_batch):
                    self._gui_khung(motion_frames[sent_idx])
                    sent_idx += 1
                q_mcu = max(0, q_mcu + n_batch - 1)
                if on_progress is not None:
                    on_progress(sent_idx, total_moves)
            self.running = True
            self._ghi_log(
                f"Đã stream ARM + {total_moves} khung {kieu_lenh} qua cửa sổ QUEUE_CAP={proto.QUEUE_CAP} ra COM thật"
                + (f" (gồm {n_dwell_frames} khung đứng yên {dwell_cuoi_ms} ms cuối để về bù 0)" if n_dwell_frames else "")
            )
            return {
                "ok": True,
                "gia_lap": False,
                "kieu_lenh": kieu_lenh,
                "nguon_datn": self.nguon_datn,
                "n_move_frames": total_moves,
                "n_dwell_frames": n_dwell_frames,
                "dwell_cuoi_ms": dwell_cuoi_ms,
                "n_total_frames": 1 + total_moves,
                "total_bytes": len(arm_frame) + sum(len(f) for f in motion_frames),
                "arm_frame_hex": arm_frame.hex(),
                "log_path": str(log_path) if log_path else None,
                "mode": self.ctrl_mode,
                "ap_dung": self.ctrl_ap_dung,
                "bu_truoc": ke_hoach.bu_truoc,
            }

        # Chế độ GIẢ LẬP: kiểm chứng tròn gói ARM + motion_frames qua protocol.Decoder
        self.running = True
        self._gui_khung(arm_frame)
        dec = proto.Decoder()
        arm_decoded = dec.feed(arm_frame)
        if len(arm_decoded) != 1 or arm_decoded[0][0] != proto.ARM or dec.crc_errors != 0:
            self.running = False
            raise AssertionError("Giải mã khung ARM thất bại trong chế độ giả lập")

        total_moves = len(motion_frames)
        sent_idx = 0
        q_mcu = 0
        total_bytes = len(arm_frame)

        while sent_idx < total_moves:
            n_batch = proto.compute_lookahead_queue_pacing_batch(
                q_mcu, 0, total_moves - sent_idx, queue_cap=proto.QUEUE_CAP
            )
            if n_batch <= 0:
                q_mcu = max(0, q_mcu - 4)
                continue
            for _ in range(n_batch):
                mf = motion_frames[sent_idx]
                self.sent_frame_count += 1
                self.sent_frames.append(mf)
                if len(self.sent_frames) > 2048:
                    del self.sent_frames[: len(self.sent_frames) - 2048]
                total_bytes += len(mf)
                decoded = dec.feed(mf)
                if len(decoded) != 1 or decoded[0][0] != expected_cmd or dec.crc_errors != 0:
                    self.running = False
                    raise AssertionError(f"Giải mã khung {kieu_lenh} #{sent_idx} thất bại")
                sent_idx += 1
            q_mcu = max(0, q_mcu + n_batch - 2)
            if on_progress is not None:
                on_progress(sent_idx, total_moves)

        self.q_enc_deg = np.asarray(ke_hoach.points[-1, 1:7], dtype=np.float64).copy()
        self.commanded_steps = np.rint(self.q_enc_deg * self.scales).astype(np.int64)
        self.running = False
        self.firmware_moving = False
        self.queue_estimate = 0

        saved_log: Optional[str] = None
        if log_path is not None:
            saved_log = str(self._ghi_log_gia_lap_schema2(ke_hoach, Path(log_path)))

        n_phan = int((ke_hoach.info or {}).get("so_phan", 1) or 1)
        part_note = (
            f" ({n_phan} phần, max {(ke_hoach.info or {}).get('max_segments_phan', total_moves)} {kieu_lenh}/phần)"
            if n_phan > 1
            else ""
        )
        self._ghi_log(
            f"GIẢ LẬP hoàn tất: ARM + {total_moves} khung {kieu_lenh}{part_note} ({total_bytes} B), 0 lỗi CRC"
            + (f" (+{n_dwell_frames} đứng yên {dwell_cuoi_ms} ms)" if n_dwell_frames else "")
            + (f", log: {Path(saved_log).name}" if saved_log else "")
        )
        return {
            "ok": True,
            "gia_lap": True,
            "kieu_lenh": kieu_lenh,
            "nguon_datn": self.nguon_datn,
            "n_move_frames": total_moves,
            "n_dwell_frames": n_dwell_frames,
            "dwell_cuoi_ms": dwell_cuoi_ms,
            "n_total_frames": 1 + total_moves,
            "total_bytes": total_bytes,
            "arm_frame_hex": arm_frame.hex(),
            "log_path": saved_log,
            "mode": self.ctrl_mode,
            "ap_dung": self.ctrl_ap_dung,
            "bu_truoc": ke_hoach.bu_truoc,
        }

    def _ghi_log_gia_lap_schema2(self, ke_hoach: KeHoachChay, out_path: Path) -> Path:
        """Xuất file run_*.jsonl chuẩn telemetry type 21 schema 2 (chỉ encoder, không IMU)."""
        from .lqg.gains import doc_he_so
        from .lqg.mo_hinh import kk

        out_path.parent.mkdir(parents=True, exist_ok=True)
        if out_path.exists():
            out_path.unlink()

        gains = doc_he_so()
        t_src = ke_hoach.points_goc[:, 0]
        q_ref_src = np.radians(ke_hoach.points_goc[:, 1:7])
        # Lấy đoạn 4.0 s bắt đầu từ pha bút xuống để log giả lập thể hiện rõ nét chữ & phổ PSD 1-100 Hz
        bt_idx = np.flatnonzero(ke_hoach.but_xuong_planned)
        if len(bt_idx):
            i0 = max(0, int(bt_idx[0]) - 20)
            i1 = len(t_src)
        else:
            n1, n2, _ = ke_hoach.phase_points
            i0 = max(0, int(n1) - 1) if n2 > 0 else 0
            i1 = min(len(t_src), i0 + int(n2)) if n2 > 0 else len(t_src)
        t_start = float(t_src[i0])
        t_end = min(float(t_src[i1 - 1]), t_start + 4.0)
        if t_end <= t_start + 0.1:
            t_start = float(t_src[0])
            t_end = min(float(t_src[-1]), t_start + 4.0)
        n_out = max(120, min(1000, int(round((t_end - t_start) * 250.0)) + 1))
        t_grid = np.linspace(t_start, t_end, n_out)
        q_ref = np.column_stack([np.interp(t_grid, t_src, q_ref_src[:, j]) for j in range(6)])
        v_ref = np.gradient(q_ref, t_grid, axis=0)
        a_ref = np.gradient(v_ref, t_grid, axis=0)

        # Tạo dao động đàn hồi mô phỏng nhỏ tỷ lệ theo mode (0 > 1 >= 2)
        mode_scale = {0: 1.0, 1: 0.58, 2: 0.42}.get(self.ctrl_mode, 0.7)
        if not self.ctrl_ap_dung:
            mode_scale = 1.0
        bu_scale = 0.45 if ke_hoach.bu_truoc else 1.0
        k_arr = np.asarray(kk, dtype=np.float64)
        torsion = mode_scale * bu_scale * (0.35 * a_ref / k_arr[None, :])
        ripple = mode_scale * 2.4e-4 * (
            np.sin(2.0 * np.pi * 14.0 * t_grid) + 0.5 * np.sin(2.0 * np.pi * 32.0 * t_grid)
        )[:, None]
        q_enc = q_ref - torsion + ripple * np.array([[0.8, 1.0, 0.9, 0.4, 0.5, 0.2]])
        v_enc = np.gradient(q_enc, t_grid, axis=0)
        e_q = q_ref - q_enc
        e_v = v_ref - v_enc

        if self.ctrl_mode == 0:
            u_cmd = np.zeros_like(q_ref)
        else:
            u_cmd = np.clip(0.35 * e_q + 0.012 * e_v, -0.025, 0.025)
        dq_step = np.asarray(gains["DQ_STEP"], dtype=np.float64)
        xung_bu = np.rint(u_cmd / dq_step[None, :]).astype(np.int32)

        meta_header = {
            "metadata": {
                "source": "TOOL_TICH_HOP_GIA_LAP",
                "schema": 2,
                "imu_enabled": False,
                "ctrl_mode": int(self.ctrl_mode),
                "ctrl_mode_name": CHE_DO.get(self.ctrl_mode, str(self.ctrl_mode)),
                "ap_dung": int(self.ctrl_ap_dung),
                "bu_truoc": bool(ke_hoach.bu_truoc),
                "created_unix": time.time(),
            }
        }
        with out_path.open("w", encoding="utf-8") as fh:
            fh.write(json.dumps(meta_header, ensure_ascii=False) + "\n")

        tlog = TelemetryLog(out_path, gains=gains)
        proto = self._mods["protocol"]
        buf = bytearray()
        for k in range(n_out):
            payload = _pack_telem21_schema2_page0(
                seq=k,
                t_us=int(round(float(t_grid[k]) * 1_000_000.0)),
                mode=self.ctrl_mode,
                ap_dung=self.ctrl_ap_dung,
                q_ref_rad=q_ref[k],
                q_enc_rad=q_enc[k],
                v_enc_rad_s=v_enc[k],
                u_rad=u_cmd[k],
                xung_bu=xung_bu[k],
                v_ref_rad_s=v_ref[k],
                gains=gains,
            )
            buf.extend(proto.frame(TELEM_CTRL, k & 0xFF, payload))
        tlog.feed(bytes(buf))
        return out_path


def tinh_psd_ev_1_100hz(e_v: np.ndarray, fs: float) -> Tuple[List[float], List[float]]:
    """Ước lượng độ rung từ PSD của sai lệch vận tốc encoder e_v trong dải 1-100 Hz (thay IMU)."""
    arr = np.asarray(e_v, dtype=np.float64)
    if arr.ndim != 2 or arr.shape[1] != 6 or len(arr) < 16 or not np.isfinite(fs) or fs <= 2.0:
        return [0.0] * 6, [0.0] * 6
    from scipy.signal import welch

    nperseg = min(512, len(arr))
    peaks = np.zeros(6, dtype=np.float64)
    band_rms = np.zeros(6, dtype=np.float64)
    f_hi = min(100.0, 0.49 * float(fs))
    for j in range(6):
        freqs, pxx = welch(arr[:, j], fs=float(fs), nperseg=nperseg, detrend="constant")
        mask = (freqs >= 1.0) & (freqs <= f_hi)
        if np.any(mask):
            fm = freqs[mask]
            pm = pxx[mask]
            peaks[j] = float(fm[int(np.argmax(pm))])
            df = float(freqs[1] - freqs[0]) if len(freqs) > 1 else 1.0
            band_rms[j] = float(np.sqrt(np.sum(pm) * df))
    return peaks.tolist(), band_rms.tolist()


def _parse_telem_row(row: Dict[str, Any], gains: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    """Chuẩn hóa một dòng trong run_*.jsonl (hỗ trợ type 21 schema 1/2 và type 20 cũ, bỏ qua IMU)."""
    if "metadata" in row or row.get("end") is True:
        return None
    if row.get("type") == 21 and int(row.get("page", 0)) == 0 and "q_ref" in row and "q_enc" in row:
        return row
    if row.get("type") == 20 and "yq" in row and "xq" in row:
        return row
    raw_hex = row.get("raw_payload_hex") or row.get("payload_hex") or row.get("payload")
    kind = row.get("type", row.get("kind"))
    if isinstance(raw_hex, str) and kind in (20, 21, "TELEM_CTRL", "TELEM"):
        raw_bytes = bytes.fromhex(raw_hex)
        if kind == 20:
            return decode_telem20(raw_bytes)
        return decode_telem21(raw_bytes, gains=gains)
    return None


def doc_log_thuc_nghiem(
    path: str | Path,
    *,
    label: Optional[str] = None,
    nguon_datn: Optional[str] = None,
) -> Dict[str, Any]:
    """Đọc file telemetry run_*.jsonl và tính các chỉ số so sánh chỉ dùng encoder (KHÔNG IMU)."""
    from .lqg.gains import doc_he_so

    file_path = Path(path)
    if not file_path.is_file():
        raise FileNotFoundError(f"Không tìm thấy file log thực nghiệm: {file_path}")

    gains = doc_he_so()
    metadata: Dict[str, Any] = {}
    records: List[Dict[str, Any]] = []
    malformed = 0

    with file_path.open("r", encoding="utf-8", errors="replace") as fh:
        for raw_line in fh:
            s = raw_line.strip()
            if not s:
                continue
            try:
                row = json.loads(s)
            except (json.JSONDecodeError, ValueError):
                malformed += 1
                continue
            if not isinstance(row, dict):
                malformed += 1
                continue
            if "metadata" in row and not metadata:
                md = row.get("metadata")
                if isinstance(md, dict):
                    metadata = md
                continue
            try:
                parsed = _parse_telem_row(row, gains)
            except Exception:
                malformed += 1
                continue
            if parsed is not None:
                records.append(parsed)

    if not records:
        raise ValueError(f"File log {file_path.name} không có bản ghi telemetry type 20/21 hợp lệ")

    first_type = int(records[0].get("type", 21))
    t_list: List[float] = []
    q_ref_list: List[List[float]] = []
    v_ref_list: List[List[float]] = []
    q_enc_list: List[List[float]] = []
    v_enc_list: List[List[float]] = []
    u_list: List[List[float]] = []
    xb_list: List[List[int]] = []
    modes: List[int] = []
    ap_dungs: List[int] = []
    schemas: List[int] = []

    for rec in records:
        rtype = int(rec.get("type", first_type))
        if rtype == 21:
            if int(rec.get("page", 0)) != 0:
                continue
            t_list.append(float(rec["t_us"]) * 1e-6)
            q_ref_list.append([float(x) for x in rec["q_ref"]])
            q_enc_list.append([float(x) for x in rec["q_enc"]])
            v_enc_list.append([float(x) for x in rec["v_enc"]])
            if "v_ref" in rec:
                v_ref_list.append([float(x) for x in rec["v_ref"]])
            else:
                v_ref_list.append([float("nan")] * 6)
            u_list.append([float(x) for x in rec["u"]])
            xb_list.append([int(x) for x in rec["xung_bu"]])
            modes.append(int(rec.get("mode", 0)))
            ap_dungs.append(int(rec.get("ap_dung", 0)))
            schemas.append(int(rec.get("schema", 1)))
        elif rtype == 20:
            t_list.append(float(rec["t_ms"]) * 1e-3)
            q_ref_list.append([float(x) for x in rec["xq"]])
            q_enc_list.append([float(x) for x in rec["yq"]])
            v_enc_list.append([float(x) for x in rec["yw"]])
            v_ref_list.append([float("nan")] * 6)
            u_list.append([float(x) for x in rec["u"]])
            xb_list.append([int(x) for x in rec["xung_bu"]])
            modes.append(int(rec.get("legacy_mode", 0)))
            ap_dungs.append(1 if int(rec.get("legacy_mode", 0)) else 0)
            schemas.append(0)

    t_s = np.asarray(t_list, dtype=np.float64)
    # Bảo đảm thời gian tăng không âm nếu bị ghi lặp hoặc reset
    order = np.argsort(t_s, kind="mergesort")
    t_s = t_s[order]
    q_ref = np.asarray(q_ref_list, dtype=np.float64)[order]
    q_enc = np.asarray(q_enc_list, dtype=np.float64)[order]
    v_enc = np.asarray(v_enc_list, dtype=np.float64)[order]
    v_ref = np.asarray(v_ref_list, dtype=np.float64)[order]
    u_arr = np.asarray(u_list, dtype=np.float64)[order]
    xb_arr = np.asarray(xb_list, dtype=np.int64)[order]

    # Với type 20 hoặc type 21 schema 1 cũ thiếu v_ref: lấy đạo hàm số từ q_ref theo t_s
    if not np.all(np.isfinite(v_ref)):
        if len(t_s) >= 2 and np.all(np.diff(t_s) > 0):
            v_ref = np.gradient(q_ref, t_s, axis=0)
        else:
            v_ref = np.zeros_like(q_ref)

    e_q = q_ref - q_enc
    e_v = v_ref - v_enc

    nguon_eff = chuan_hoa_nguon_datn(nguon_datn if nguon_datn is not None else metadata.get("nguon_datn"))
    mods = _load_giao_dien_modules(nguon_eff)
    dh_thuan = mods["dh_thuan"]
    tcp_ref_mm = dh_thuan.fk_batch(q_ref)
    tcp_enc_mm = dh_thuan.fk_batch(q_enc)
    tcp_err = np.linalg.norm(tcp_enc_mm - tcp_ref_mm, axis=1)

    dt_pos = np.diff(t_s)
    dt_pos = dt_pos[dt_pos > 1e-9]
    fs = 1.0 / float(np.median(dt_pos)) if len(dt_pos) else 100.0
    psd_peak, psd_rms = tinh_psd_ev_1_100hz(e_v, fs=fs)

    dur = max(1e-6, float(t_s[-1] - t_s[0]))
    mode_val = int(np.median(modes)) if modes else 0
    ad_val = int(np.median(ap_dungs)) if ap_dungs else 0
    schema_val = int(np.median(schemas)) if schemas else 2

    metrics = {
        "TCP_RMS_mm": float(np.sqrt(np.mean(tcp_err ** 2))),
        "TCP_max_mm": float(np.max(tcp_err)),
        "e_q_RMS_rad": np.sqrt(np.mean(e_q ** 2, axis=0)).tolist(),
        "e_q_max_rad": np.max(np.abs(e_q), axis=0).tolist(),
        "e_v_RMS_rad_s": np.sqrt(np.mean(e_v ** 2, axis=0)).tolist(),
        "e_v_max_rad_s": np.max(np.abs(e_v), axis=0).tolist(),
        "e_v_psd_peak_hz": psd_peak,
        "e_v_psd_band_rms": psd_rms,
        "u_RMS_rad": np.sqrt(np.mean(u_arr ** 2, axis=0)).tolist(),
        "extra_STEP_per_s": (np.sum(np.abs(np.diff(xb_arr, axis=0)), axis=0) / dur).tolist()
        if len(xb_arr) >= 2
        else [0.0] * 6,
    }

    mode_name = CHE_DO.get(mode_val, f"MODE_{mode_val}")
    return {
        "label": label or f"{file_path.stem} ({mode_name})",
        "path": str(file_path),
        "mode": mode_val,
        "mode_name": mode_name,
        "ap_dung": ad_val,
        "schema": schema_val,
        "cam_bien": "chi_encoder_khong_IMU",
        "fs_hz": float(fs),
        "n_samples": int(len(t_s)),
        "malformed_lines": int(malformed),
        "duration_s": float(t_s[-1] - t_s[0]),
        "nguon_datn": nguon_eff,
        "metadata": metadata,
        "t_s": t_s,
        "q_ref": q_ref,
        "v_ref": v_ref,
        "q_enc": q_enc,
        "v_enc": v_enc,
        "e_q": e_q,
        "e_v": e_v,
        "u": u_arr,
        "xung_bu": xb_arr,
        "tcp_ref_mm": tcp_ref_mm,
        "tcp_enc_mm": tcp_enc_mm,
        "tcp_error_norm_mm": tcp_err,
        "metrics": metrics,
    }


def so_sanh_nhieu_log(
    entries: Iterable[str | Path | Dict[str, Any]],
    *,
    nguon_datn: Optional[str] = None,
) -> List[Dict[str, Any]]:
    """Tạo bảng tóm tắt so sánh nhiều lần chạy thực nghiệm (chỉ từ encoder)."""
    rows: List[Dict[str, Any]] = []
    for item in entries:
        data = doc_log_thuc_nghiem(item, nguon_datn=nguon_datn) if isinstance(item, (str, Path)) else item
        m = data["metrics"]
        rows.append(
            {
                "label": data["label"],
                "mode": data["mode"],
                "mode_name": data["mode_name"],
                "ap_dung": data["ap_dung"],
                "schema": data["schema"],
                "n_samples": data["n_samples"],
                "duration_s": data["duration_s"],
                "TCP_RMS_mm": m["TCP_RMS_mm"],
                "TCP_max_mm": m["TCP_max_mm"],
                "e_q_RMS_mrad_max": float(np.max(m["e_q_RMS_rad"]) * 1000.0),
                "e_v_RMS_max": float(np.max(m["e_v_RMS_rad_s"])),
                "psd_ev_rms_max": float(np.max(m["e_v_psd_band_rms"])),
                "psd_ev_peak_hz": float(np.max(m["e_v_psd_peak_hz"])),
                "u_RMS_mrad_max": float(np.max(m["u_RMS_rad"]) * 1000.0),
                "extra_STEP_per_s_sum": float(np.sum(m["extra_STEP_per_s"])),
            }
        )
    return rows


_B3X_SINGLE_CACHE: Dict[Tuple[str, str], Dict[str, Any]] = {}


def _lay_b3x_ky_tu_don_cached(
    token_raw: str,
    base_tok: str,
    phien_ban: str,
    gc_mod: Any,
) -> Optional[Dict[str, Any]]:
    """Lấy (hoặc tính & lưu cache) kiểm toán B3x đơn ký tự ở trạng thái k=1.0 chuẩn (RPY bất biến)."""
    tok_use = str(token_raw or base_tok or "").strip().upper()
    if not tok_use:
        return None
    key = (phien_ban, tok_use)
    with _GD_LOCK:
        if key in _B3X_SINGLE_CACHE:
            return dict(_B3X_SINGLE_CACHE[key])

    slug = "_".join(f"{ord(c):04X}" for c in tok_use)
    cache_dir = Path(getattr(gc_mod, "TOOL_CACHE_DIR", TOOL_ROOT / ".cache_chu"))
    cache_dir.mkdir(parents=True, exist_ok=True)
    cache_path = cache_dir / f"b3x_v1_{phien_ban}_{slug}.json"
    if cache_path.is_file():
        try:
            cached = json.loads(cache_path.read_text(encoding="utf-8"))
            if isinstance(cached, dict) and cached.get("status") == "OK":
                with _GD_LOCK:
                    _B3X_SINGLE_CACHE[key] = dict(cached)
                return dict(cached)
        except Exception:
            pass

    cand_tokens = [tok_use]
    if base_tok and str(base_tok).strip().upper() != tok_use:
        cand_tokens.append(str(base_tok).strip().upper())

    for cand in cand_tokens:
        try:
            _, ht_one = tao_quy_dao_kem_hien_thi(
                cand,
                co_chu_mm=40.0,
                cfg={"ti_le_chu_viet": False, "phien_ban_xu_ly_anh": phien_ban},
            )
            b3x_one = ht_one.get("b3x") or {}
            if b3x_one.get("status") == "OK":
                out = {
                    "status": "OK",
                    "token": tok_use,
                    "samples": int(b3x_one.get("samples", 0) or 0),
                    "p50": float(b3x_one.get("p50", 0.0) or 0.0),
                    "p95": float(b3x_one.get("p95", 0.0) or 0.0),
                    "max": float(b3x_one.get("max", 0.0) or 0.0),
                    "untouched_max": (
                        float(b3x_one["untouched_max"])
                        if b3x_one.get("untouched_max") is not None
                        else float(b3x_one.get("max", 0.0) or 0.0)
                    ),
                    "adjusted_samples": int(b3x_one.get("adjusted_samples", 0) or 0),
                    "meets_v31_target": bool(b3x_one.get("meets_v31_target", False)),
                }
                with _GD_LOCK:
                    _B3X_SINGLE_CACHE[key] = dict(out)
                try:
                    cache_path.write_text(json.dumps(out, ensure_ascii=False), encoding="utf-8")
                except Exception:
                    pass
                return out
        except Exception:
            continue
    return None


def _tong_hop_b3x_theo_chuoi(
    tl_meta: Dict[str, Any],
    phien_ban: str,
    gc_mod: Any,
) -> Dict[str, Any]:
    """Tổng hợp chỉ số B3x thật theo từng ký tự của chuỗi (RPY bảo toàn dưới đồng dạng phẳng)."""
    recs = tl_meta.get("char_records") or []
    if not recs:
        return {}
    per_char: List[Dict[str, Any]] = []
    for r in recs:
        tok = str(r.get("token") or r.get("raw_char") or "").strip().upper()
        btok = str(r.get("base_tok") or tok).strip().upper()
        if not tok:
            continue
        b3_c = _lay_b3x_ky_tu_don_cached(tok, btok, phien_ban, gc_mod)
        if b3_c and b3_c.get("status") == "OK":
            per_char.append(b3_c)
    if not per_char:
        return {}

    p50_v = float(max(c["p50"] for c in per_char))
    p95_v = float(max(c["p95"] for c in per_char))
    max_v = float(max(c["max"] for c in per_char))
    unt_v = float(max(c["untouched_max"] for c in per_char))
    adj_sum = int(sum(int(c.get("adjusted_samples", 0) or 0) for c in per_char))
    samp_sum = int(sum(int(c.get("samples", 0) or 0) for c in per_char))
    meets = all(bool(c.get("meets_v31_target")) for c in per_char) and (
        p95_v <= 1.0 + 1e-9 and max_v <= 3.0 + 1e-9
    )
    return {
        "status": "OK",
        "samples": samp_sum,
        "p50": round(p50_v, 3),
        "p95": round(p95_v, 3),
        "max": round(max_v, 3),
        "untouched_max": round(unt_v, 3),
        "adjusted_samples": adj_sum,
        "threshold_p95_deg": 1.0,
        "threshold_max_deg": 3.0,
        "meets_v31_target": bool(meets),
        "source": "tong_hop_ky_tu_chuan_RPY_bat_bien",
    }


def chuyen_sang_huong_doc(
    xyz_mm: np.ndarray,
    t_robot_paper: Optional[Dict[str, Any]] = None,
) -> np.ndarray:
    """Chuyển tọa độ robot (mm) sang hệ hướng đọc trên giấy (X: trái->phải, Y: trên->xuống)."""
    pts = np.asarray(xyz_mm, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] < 2 or len(pts) == 0:
        return np.empty((0, 3), dtype=np.float64)
    pts3 = pts[:, :3] if pts.shape[1] >= 3 else np.column_stack([pts[:, :2], np.zeros(len(pts))])
    if isinstance(t_robot_paper, dict) and "R" in t_robot_paper and "t_mm" in t_robot_paper:
        rr = np.asarray(t_robot_paper["R"], dtype=np.float64)
        tt = np.asarray(t_robot_paper["t_mm"], dtype=np.float64)
        return (pts3 - tt) @ rr
    # Mặc định theo quy ước robot_d1_export: hướng đọc = -Y robot, xuống dòng = -X robot
    rw = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]], dtype=np.float64)
    center = np.array([float(np.mean(pts3[:, 0])), float(np.mean(pts3[:, 1])), 0.0], dtype=np.float64)
    return (pts3 - center) @ rw


def tao_quy_dao_kem_hien_thi(
    chuoi: str,
    co_chu_mm: float = 40.0,
    khoang_chu: float = 8.0,
    khoang_dong: float = 15.0,
    vi_tri_giay: Optional[Any] = None,
    cfg: Optional[Dict[str, Any]] = None,
) -> Tuple[QuyDao, Dict[str, Any]]:
    """Tạo QuyDao trong bộ nhớ kèm dữ liệu hiển thị hướng đọc, đường đã xử lý dày,
    đường robot spline, độ rộng nét mực, mặt nạ nút chỉnh 2a/2c và báo cáo B1/B3x."""
    from scipy.spatial import cKDTree

    from . import ghep_chu as gc_mod

    phien_ban = gc_mod._chuan_hoa_phien_ban((cfg or {}).get("phien_ban_xu_ly_anh"))
    xla_root = gc_mod._root_cho_phien_ban(phien_ban)
    mods = gc_mod._load_xu_ly_anh_modules(phien_ban)
    rc = mods["robot_compose"]
    rde = mods["robot_d1_export"]
    d1p = mods["d1_preview"]
    aa = mods["accuracy_audit"]

    old_dwb = sys.dont_write_bytecode
    sys.dont_write_bytecode = True
    try:
        if str(xla_root) not in sys.path:
            sys.path.insert(0, str(xla_root))
        import core.expressive_path as ep  # type: ignore
    finally:
        sys.dont_write_bytecode = old_dwb

    captured: Dict[str, Any] = {}
    with gc_mod._COMPOSE_LOCK:
        orig_compose_text = rc.compose_text
        real_preview = d1p.preview
        real_reading_traj = d1p.reading_trajectory
        real_curve_data = d1p.curve_data
        real_b1 = aa.evaluate_b1_spline_accuracy
        real_b3x = aa.evaluate_b3x_vs_processed_angle

        def _wrap_composed_preview(data, parts, cfg_arg, folder, transform, dense_parts=None, ref_dense=None):
            captured["T_robot_paper"] = dict(transform) if isinstance(transform, dict) else None
            # Chạy preview hoàn toàn trong RAM (folder=None), không đọc/ghi Excel
            curve, report = real_preview(data, cfg_arg, None, n_per_knot=20, ref_dense=ref_dense)
            captured["actual_curve"] = curve
            captured["d1_curve_report"] = report
            if real_curve_data(curve) is not None:
                tr = real_reading_traj(curve, transform, float(cfg_arg.get("z_offset_mm", 0.0)))
                return tr, curve, report
            return None, curve, report

        def _wrap_b1(*args, **kwargs):
            res = real_b1(*args, **kwargs)
            captured["b1"] = dict(res) if isinstance(res, dict) else res
            return res

        def _wrap_b3x(ex_rows, ptd, cfg_arg, adjusted_mask_ref=None, **kwargs):
            res = real_b3x(ex_rows, ptd, cfg_arg, adjusted_mask_ref=adjusted_mask_ref, **kwargs)
            captured["processed_true_dense"] = np.asarray(ptd, dtype=np.float64).copy()
            captured["exported_rows"] = np.asarray(ex_rows, dtype=np.float64).copy()
            captured["adj_comb_ref"] = (
                np.asarray(adjusted_mask_ref, dtype=bool).copy()
                if adjusted_mask_ref is not None
                else None
            )
            captured["b3x"] = dict(res) if isinstance(res, dict) else res
            return res

        def _wrap_compose_text(*args, **kwargs):
            # Khôi phục hàm preview & audit thật ngay lúc compose_text chạy (bên trong tao_quy_dao)
            prev_cp = d1p.composed_preview
            prev_b1 = aa.evaluate_b1_spline_accuracy
            prev_b3x = aa.evaluate_b3x_vs_processed_angle
            d1p.composed_preview = _wrap_composed_preview
            aa.evaluate_b1_spline_accuracy = _wrap_b1
            aa.evaluate_b3x_vs_processed_angle = _wrap_b3x
            try:
                return orig_compose_text(*args, **kwargs)
            finally:
                d1p.composed_preview = prev_cp
                aa.evaluate_b1_spline_accuracy = prev_b1
                aa.evaluate_b3x_vs_processed_angle = prev_b3x

        rc.compose_text = _wrap_compose_text
        try:
            qd = gc_mod.tao_quy_dao(
                chuoi,
                co_chu_mm=co_chu_mm,
                khoang_chu=khoang_chu,
                khoang_dong=khoang_dong,
                vi_tri_giay=vi_tri_giay,
                cfg=cfg,
            )
        finally:
            rc.compose_text = orig_compose_text

    cfg_used = dict((qd.meta or {}).get("cfg") or {})
    tl_meta = (qd.meta or {}).get("ti_le_chu_viet") or {}
    dung_ti_le = bool(tl_meta.get("bat"))
    if dung_ti_le:
        # Khi bật tỉ lệ chữ tiếng Việt QĐ 31/2002, bỏ qua toàn bộ captured đơn ký tự chưa co giãn
        t_rp = tl_meta.get("T_robot_paper")
        cfg_used.update(qd.meta.get("vi_tri_giay") or {})
        ptd = np.column_stack([qd.xyz_mm, qd.rpy_deg, qd.t_s])
    else:
        t_rp = captured.get("T_robot_paper") or tl_meta.get("T_robot_paper")
        ptd = captured.get("processed_true_dense")
        if ptd is None or len(ptd) < 2:
            ptd = np.column_stack([qd.xyz_mm, qd.rpy_deg, qd.t_s])

    z_surf_ref = rde.paper_plane_z_at(ptd[:, 0], ptd[:, 1], cfg_used) + rde.effective_z_offset_mm(cfg_used)
    depth = z_surf_ref - ptd[:, 2]
    plane = cfg_used.get("paper_plane") or {}
    if plane.get("enabled"):
        depth /= np.hypot(1.0, np.hypot(float(plane.get("a", 0)), float(plane.get("b", 0))))
    press_ref = np.maximum(depth, 0.0)
    but_xuong_ref = depth > 0.01
    width_mm_ref = np.where(but_xuong_ref, np.asarray(ep.width_from_press(press_ref), dtype=np.float64), 0.0)

    if dung_ti_le:
        adj_mask_ref = np.zeros(len(ptd), dtype=bool)
    else:
        adj_mask_ref = captured.get("adj_comb_ref")
        if adj_mask_ref is None or len(adj_mask_ref) != len(ptd):
            adj_mask_ref = np.zeros(len(ptd), dtype=bool)

    s_ref_mm = np.concatenate(
        [[0.0], np.cumsum(np.linalg.norm(np.diff(ptd[:, :3], axis=0), axis=1))]
    )

    # Ánh xạ s_nodes_mm và mặt nạ nút chỉnh 2a/2c lên các nút d1 xuất (qd.xyz_mm)
    idx_on_ref = np.flatnonzero(but_xuong_ref)
    adj_mask_nodes = np.zeros(len(qd), dtype=bool)
    if (not dung_ti_le) and len(idx_on_ref):
        tree_on = cKDTree(ptd[idx_on_ref, :3])
        d_on, near_sub = tree_on.query(qd.xyz_mm, k=1)
        idx_near = idx_on_ref[near_sub]
        adj_mask_nodes = np.asarray(qd.but_xuong, dtype=bool) & (d_on <= 1.8) & adj_mask_ref[idx_near]

    if dung_ti_le:
        s_nodes_mm = s_ref_mm.copy()
        robot_curve_xyz = qd.xyz_mm.copy()
        robot_curve_rpy_deg = qd.rpy_deg.copy()
        b1_z_max = (qd.meta.get("compose_summary") or {}).get("b1_z_max_mm")
        b1_out: Dict[str, Any] = (
            {
                "status": "OK",
                "z_mm": {"p95": float(b1_z_max), "max": float(b1_z_max)},
                "compose_z_max_mm": float(b1_z_max),
                "spline_assessed": False,
                "passes_z_1p6": None,
                "threshold_z_max_mm": 1.60,
            }
            if b1_z_max is not None
            else {"spline_assessed": False, "passes_z_1p6": None, "threshold_z_max_mm": 1.60}
        )
        d1_rep_out: Dict[str, Any] = {}

        ik_ok_cur = bool((qd.meta.get("ik") or {}).get("ok", True))
        if ik_ok_cur and len(qd) >= 2:
            try:
                ex_rows = np.column_stack([qd.xyz_mm, qd.rpy_deg, qd.t_s])
                cfg_b1 = dict(cfg_used)
                if phien_ban == "V42.5":
                    cfg_b1["d1_step_mm"] = 0.0
                    cfg_b1["firmware_max_segments"] = 300000
                curve_tl, rep_tl = real_preview(ex_rows, cfg_b1, None, n_per_knot=10, ref_dense=ex_rows)
                b1_real = real_b1(
                    ex_rows,
                    ex_rows,
                    cfg_b1,
                    step_mm=float(cfg_b1.get("d1_step_mm", 2.0)),
                    precomputed_curve=curve_tl,
                )
                if isinstance(b1_real, dict) and b1_real.get("status") == "OK":
                    b1_out = dict(b1_real)
                    z_max_val = float((b1_out.get("z_mm") or {}).get("max", 999.0))
                    b1_out["spline_assessed"] = True
                    b1_out["passes_z_1p6"] = bool(z_max_val <= 1.60 + 1e-6)
                    b1_out["threshold_z_max_mm"] = 1.60
                    if b1_z_max is not None:
                        b1_out["compose_z_max_mm"] = float(b1_z_max)
                else:
                    b1_out["note"] = f"B1 spline không đánh giá được ({(b1_real or {}).get('status', 'UNAVAILABLE')})"
                if isinstance(rep_tl, dict):
                    d1_rep_out = rep_tl
                c_data = real_curve_data(curve_tl) if curve_tl else None
                if c_data is not None and len(c_data) >= 2:
                    robot_curve_xyz = np.asarray(c_data[:, :3], dtype=np.float64)
                    robot_curve_rpy_deg = np.asarray(c_data[:, 3:6], dtype=np.float64)
                elif isinstance(curve_tl, dict) and curve_tl.get("xyz") is not None and len(curve_tl["xyz"]) >= 2:
                    robot_curve_xyz = np.asarray(curve_tl["xyz"], dtype=np.float64)
            except Exception as exc_b1:
                b1_out["note"] = f"Fallback B1 Z ({exc_b1})"
        elif not ik_ok_cur:
            b1_out["note"] = "Ngoài tầm với IK — chưa tính spline B1 xy/trục"

        b3x_out = _tong_hop_b3x_theo_chuoi(tl_meta, phien_ban, gc_mod)
    else:
        tree_all = cKDTree(ptd[:, :3])
        _, near_all = tree_all.query(qd.xyz_mm, k=1)
        s_nodes_mm = s_ref_mm[near_all]

        actual_curve = captured.get("actual_curve") or {}
        robot_xyz = actual_curve.get("xyz")
        robot_curve_data = real_curve_data(actual_curve) if actual_curve else None
        if robot_curve_data is not None and len(robot_curve_data) >= 2:
            robot_curve_xyz = np.asarray(robot_curve_data[:, :3], dtype=np.float64)
            robot_curve_rpy_deg = np.asarray(robot_curve_data[:, 3:6], dtype=np.float64)
        elif robot_xyz is not None and len(robot_xyz) >= 2:
            robot_curve_xyz = np.asarray(robot_xyz, dtype=np.float64)
            robot_curve_rpy_deg = None
        else:
            robot_curve_xyz = qd.xyz_mm.copy()
            robot_curve_rpy_deg = qd.rpy_deg.copy()
        b1_out = dict(captured.get("b1") or {})
        if b1_out.get("status") == "OK" and isinstance(b1_out.get("z_mm"), dict):
            b1_out.setdefault("spline_assessed", True)
            b1_out.setdefault("passes_z_1p6", bool(float(b1_out["z_mm"].get("max", 999.0)) <= 1.60 + 1e-6))
            b1_out.setdefault("threshold_z_max_mm", 1.60)
        b3x_out = captured.get("b3x") or {}
        d1_rep_out = captured.get("d1_curve_report") or {}

    b3x_ok_gate = b3x_out.get("meets_v31_target")
    b1_z_ok_gate = b1_out.get("passes_z_1p6")
    ly_do_c6: List[str] = []
    if b1_z_ok_gate is False:
        z_mx = float((b1_out.get("z_mm") or {}).get("max", 0.0))
        ly_do_c6.append(f"B1 Z max = {z_mx:.3f} mm > 1,60 mm")
    if b3x_ok_gate is False:
        ly_do_c6.append("B3x vượt ngưỡng p95 <= 1,0° / max <= 3,0°")
    if b1_z_ok_gate is False or b3x_ok_gate is False:
        dat_c6_v31: Optional[bool] = False
    elif b1_z_ok_gate is True and b3x_ok_gate is True:
        dat_c6_v31 = True
    else:
        dat_c6_v31 = None
        if b1_out.get("note"):
            ly_do_c6.append(str(b1_out["note"]))

    hien_thi = {
        "T_robot_paper": t_rp,
        "processed_true_dense": ptd,
        "but_xuong_ref": but_xuong_ref,
        "width_mm_ref": width_mm_ref,
        "adj_mask_ref": adj_mask_ref,
        "adj_mask_nodes": adj_mask_nodes,
        "s_ref_mm": s_ref_mm,
        "s_nodes_mm": s_nodes_mm,
        "robot_curve_xyz": robot_curve_xyz,
        "robot_curve_rpy_deg": robot_curve_rpy_deg,
        "b1": b1_out,
        "b3x": b3x_out,
        "dat_c6_v31": dat_c6_v31,
        "ly_do_c6_v31": ly_do_c6,
        "d1_curve_report": d1_rep_out,
    }
    return qd, hien_thi
