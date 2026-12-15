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

from .quy_dao import QuyDao
from .stm32_link import (
    CHE_DO,
    SET_CTRL_MODE,
    TELEM_CTRL,
    TelemetryDecoder,
    TelemetryLog,
    decode_telem20,
    decode_telem21,
    set_ctrl_mode_frame,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
TOOL_ROOT = Path(__file__).resolve().parents[1]
GIAO_DIEN_ROOT = REPO_ROOT / "giao_dien_dieu_khien_stm32"

RATIOS: Tuple[int, ...] = (18, 70, 100, 33, 21, 1)
DEFAULT_SPACING_MM: float = 2.0
DEFAULT_DT_S: float = 0.02
DEFAULT_EXCEL_CYCLE_DT_S: float = 0.03

_GD_LOCK = threading.RLock()
_GD_MODS: Optional[Dict[str, Any]] = None


def _load_giao_dien_modules() -> Dict[str, Any]:
    """Nạp chỉ-đọc các module lõi của giao_dien_dieu_khien_stm32 không ghi __pycache__."""
    global _GD_MODS
    if _GD_MODS is not None:
        return _GD_MODS
    with _GD_LOCK:
        if _GD_MODS is not None:
            return _GD_MODS
        mod_dir = GIAO_DIEN_ROOT / "modules"
        if not mod_dir.is_dir():
            raise FileNotFoundError(f"Không tìm thấy thư mục modules: {mod_dir}")
        old_dwb = sys.dont_write_bytecode
        sys.dont_write_bytecode = True
        try:
            pkg_name = "_ag_giao_dien_modules"
            if pkg_name not in sys.modules:
                pkg = types.ModuleType(pkg_name)
                pkg.__path__ = [str(mod_dir)]
                sys.modules[pkg_name] = pkg
            names = (
                "thong_so_robot",
                "dh_thuan",
                "dh_nghich",
                "protocol",
                "telemetry_capture",
                "trajectory_legacy",
                "trajectory",
            )
            loaded: Dict[str, Any] = {}
            for name in names:
                full_name = f"{pkg_name}.{name}"
                mod = sys.modules.get(full_name)
                if mod is None:
                    spec = importlib.util.spec_from_file_location(full_name, str(mod_dir / f"{name}.py"))
                    if spec is None or spec.loader is None:
                        raise ImportError(f"Không tạo được spec cho {mod_dir / f'{name}.py'}")
                    mod = importlib.util.module_from_spec(spec)
                    sys.modules[full_name] = mod
                    spec.loader.exec_module(mod)
                loaded[name] = mod

            ts = loaded["thong_so_robot"]
            if tuple(float(x) for x in ts.D_MM) != (130.0, 0.0, 0.0, 360.0, 0.0, 136.0):
                raise AssertionError(f"Sai tham số D_MM của giao_dien: {ts.D_MM}")
            _GD_MODS = loaded
            return _GD_MODS
        finally:
            sys.dont_write_bytecode = old_dwb


def _doc_mac_dinh_giao_dien() -> Dict[str, Any]:
    """Đọc baudrate, tỷ lệ step và mặc định/trần Vmax, Amax trực tiếp từ giao_dien_dieu_khien_stm32."""
    rt_path = GIAO_DIEN_ROOT / "realtime.py"
    if not rt_path.is_file():
        raise FileNotFoundError(f"Không tìm thấy realtime.py: {rt_path}")
    rt_text = rt_path.read_text(encoding="utf-8", errors="replace")

    m_baud = re.search(r'self\.baud_rate\s*=\s*tk\.StringVar\([^)]*value="(\d+)"', rt_text)
    if not m_baud:
        m_baud = re.search(r"def open\(self,\s*name,\s*baud=(\d+)\)", rt_text)
    if not m_baud:
        raise ValueError("Không đọc được baud mặc định từ giao_dien_dieu_khien_stm32/realtime.py")
    default_baud = int(m_baud.group(1))

    m_choices = re.search(r"baud_selector\s*=.*?values=\(([^)]+)\)", rt_text, re.S)
    if m_choices:
        baud_choices = tuple(re.findall(r'"(\d+)"', m_choices.group(1)))
    else:
        baud_choices = ("115200", "230400", "460800", "921600")

    m_vmax = re.search(r"DEFAULT_TRAJ_VMAX_RPS\s*=\s*\(([^)]+)\)", rt_text)
    m_amax = re.search(r"DEFAULT_TRAJ_AMAX_RPS2\s*=\s*\(([^)]+)\)", rt_text)
    if not m_vmax or not m_amax:
        raise ValueError("Không đọc được DEFAULT_TRAJ_VMAX_RPS / AMAX_RPS2 từ realtime.py")
    default_vmax_rps = float(m_vmax.group(1).split(",")[0].strip())
    default_amax_rps2 = float(m_amax.group(1).split(",")[0].strip())

    traj = _load_giao_dien_modules()["trajectory"]
    pulses_per_rev = float(traj.MOTOR_STEP_PULSES_PER_REV)
    cap_vmax_rps = float(traj.MAX_MOTOR_RPS)
    cap_amax_rps2 = float(traj.MAX_MOTOR_ACCEL_RPS2)
    cap_max_rate = int(round(cap_vmax_rps * pulses_per_rev))
    cap_max_accel = int(round(float(traj.PLANNING_ACCEL_LIMIT)))
    default_max_rate = int(round(default_vmax_rps * pulses_per_rev))
    default_max_accel = int(round(default_amax_rps2 * pulses_per_rev))

    return {
        "baudrate": default_baud,
        "baud_choices": baud_choices,
        "serial_format": "8N1",
        "pulses_per_rev": pulses_per_rev,
        "default_vmax_rps": default_vmax_rps,
        "default_amax_rps2": default_amax_rps2,
        "default_max_rate": default_max_rate,
        "default_max_accel": default_max_accel,
        "cap_vmax_rps": cap_vmax_rps,
        "cap_amax_rps2": cap_amax_rps2,
        "cap_max_rate": cap_max_rate,
        "cap_max_accel": cap_max_accel,
    }


_GD_DEFAULTS = _doc_mac_dinh_giao_dien()
MOTOR_STEP_PULSES_PER_REV: float = float(_GD_DEFAULTS["pulses_per_rev"])
SCALES_STEP_PER_DEG: Tuple[float, ...] = tuple(
    MOTOR_STEP_PULSES_PER_REV * float(r) / 360.0 for r in RATIOS
)
DEFAULT_BAUDRATE: int = int(_GD_DEFAULTS["baudrate"])
BAUDRATE_CHOICES: Tuple[str, ...] = tuple(_GD_DEFAULTS["baud_choices"])
SERIAL_FORMAT: str = str(_GD_DEFAULTS["serial_format"])
DEFAULT_VMAX_RPS: float = float(_GD_DEFAULTS["default_vmax_rps"])
DEFAULT_AMAX_RPS2: float = float(_GD_DEFAULTS["default_amax_rps2"])
DEFAULT_MAX_RATE: int = int(_GD_DEFAULTS["default_max_rate"])
DEFAULT_MAX_ACCEL: int = int(_GD_DEFAULTS["default_max_accel"])
CAP_VMAX_RPS: float = float(_GD_DEFAULTS["cap_vmax_rps"])
CAP_AMAX_RPS2: float = float(_GD_DEFAULTS["cap_amax_rps2"])
CAP_MAX_RATE: int = int(_GD_DEFAULTS["cap_max_rate"])
CAP_MAX_ACCEL: int = int(_GD_DEFAULTS["cap_max_accel"])
BAUDRATE_SOURCE: str = (
    f"giao_dien_dieu_khien_stm32/realtime.py (L926, L1812) & firmware STM32 ({DEFAULT_BAUDRATE} {SERIAL_FORMAT})"
)
LIMITS_SOURCE: str = (
    f"Mặc định: giao_dien/realtime.py L426-427 ({DEFAULT_VMAX_RPS:g} vòng/s = {DEFAULT_MAX_RATE} step/s, "
    f"{DEFAULT_AMAX_RPS2:g} vòng/s² = {DEFAULT_MAX_ACCEL} step/s²); "
    f"Trần: giao_dien/modules/trajectory.py L78-83 Firmware v31 ({CAP_VMAX_RPS:g} vòng/s = {CAP_MAX_RATE} step/s, "
    f"{CAP_AMAX_RPS2:g} vòng/s² = {CAP_MAX_ACCEL} step/s²)"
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
        spacing_mm=float(spacing_mm),
        dt_s=float(dt_s),
        dt_us_thuc_te=int(dt_us_thuc_te),
        che_do_lap_lich=str(che_do_lap_lich),
        v_max_rps=float(v_max_rps),
        a_max_rps2=float(a_max_rps2),
        max_rate=rates,
        max_accel=accels,
    )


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
    che_do_lap_lich: str = "fit_timing",
    part_index: Optional[int] = None,
) -> KeHoachChay:
    """Chạy kiểm tra khả thi và lập lịch của bảng điều khiển trực tiếp từ QuyDao trong RAM.

    Hỗ trợ các bộ lập lịch:
    - 'fit_timing' (mặc định, dt_s=0.02 s): nối Home (d1) + fit_timing trực tiếp trên q_deg (d2) + về Home (d3).
      Khớp số liệu đánh giá C4 và tách rành mạch thời gian viết vs di chuyển.
    - 'excel_cycle' (dt_s=0.03 s): chu trình spline C2 chia bước spacing_mm + tự hạ dt_us=10ms khi góc nhọn.
    - 'topp_thu_nghiem': lập lịch TOPP+vid95 (thử nghiệm, rung cao hơn fit_timing), chỉ chạy khi chọn tường minh.
    """
    from .lap_lich_khong_deu import (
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

    if che_do_lap_lich not in ("fit_timing", "excel_cycle", "topp_thu_nghiem"):
        raise ValueError(
            f"che_do_lap_lich phải là 'fit_timing', 'excel_cycle' hoặc 'topp_thu_nghiem', nhận '{che_do_lap_lich}'"
        )

    mods = _load_giao_dien_modules()
    traj = mods["trajectory"]
    proto = mods["protocol"]
    ts_mod = mods["thong_so_robot"]

    if max_rate is None:
        v_rps_eff = float(v_max_rps) if v_max_rps is not None else DEFAULT_VMAX_RPS
        r_raw, _ = traj.motor_limits_to_steps(v_rps_eff, DEFAULT_AMAX_RPS2)
        rates = _normalize_axis_limits(r_raw, "V max STEP/s")
    else:
        rates = _normalize_axis_limits(max_rate, "V max STEP/s")
        v_rps_eff = float(max(rates)) / MOTOR_STEP_PULSES_PER_REV

    if max_accel is None:
        a_rps2_eff = float(a_max_rps2) if a_max_rps2 is not None else DEFAULT_AMAX_RPS2
        _, a_raw = traj.motor_limits_to_steps(DEFAULT_VMAX_RPS, a_rps2_eff)
        accels = _normalize_axis_limits(a_raw, "A max STEP/s²")
    else:
        accels = _normalize_axis_limits(max_accel, "A max STEP/s²")
        a_rps2_eff = float(max(accels)) / MOTOR_STEP_PULSES_PER_REV

    dt_use_s = float(dt_s) if dt_s is not None else (
        DEFAULT_EXCEL_CYCLE_DT_S if che_do_lap_lich == "excel_cycle" else DEFAULT_DT_S
    )
    dt_us_cfg = int(round(dt_use_s * 1_000_000.0))

    issues: List[str] = []
    warnings: List[str] = []
    info: Dict[str, Any] = {"che_do_lap_lich": che_do_lap_lich, "limits_source": LIMITS_SOURCE}

    ik_meta = qd_use.meta.get("ik") if isinstance(qd_use.meta, dict) else None
    n_ik_fail = int(ik_meta.get("failed_count", ik_meta.get("n_failed", 0)) or 0) if isinstance(ik_meta, dict) else 0
    if n_ik_fail > 0:
        issues.append(f"Quỹ đạo có {n_ik_fail} điểm lỗi IK ngoài tầm với.")

    tl_meta = qd_use.meta.get("ti_le_chu_viet") if isinstance(qd_use.meta, dict) else None
    cb_giay = tl_meta.get("canh_bao_kho_giay") if isinstance(tl_meta, dict) else None
    if isinstance(cb_giay, dict) and cb_giay.get("vua_giay") is False:
        issues.append(str(cb_giay.get("thong_bao") or f"Khối chữ không vừa khổ giấy {cb_giay.get('kho_giay')}."))
        info["canh_bao_kho_giay"] = cb_giay

    if che_do_lap_lich == "topp_thu_nghiem":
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
            )
        vv = do_toc_do_video_nguon(qd_use)
        v_vid_p95 = float(vv.get("v_video_p95_mm_s", 0.0) or 0.0)
        v_cap = v_vid_p95 if (np.isfinite(v_vid_p95) and v_vid_p95 > 1e-6) else None
        kh_topp = lap_ke_hoach_khong_deu(
            qd_use,
            bat_co=True,
            spacing_mm=float(spacing_mm),
            dt_s=dt_use_s,
            max_rate=rates,
            max_accel=accels,
            bu_truoc=bool(bu_truoc),
            auto_nang_dt=True,
            max_segments_file=MAX_SEGMENTS_TIMER4,
            v_giay_max_mm_s=v_cap,
        )
        kh_topp.warnings.insert(0, "Đang dùng TOPP+vid95 (thử nghiệm, rung cao hơn fit_timing).")
        kh_topp.info["v_video_p95_mm_s"] = v_cap
        if isinstance(cb_giay, dict) and cb_giay.get("vua_giay") is False:
            kh_topp.info["canh_bao_kho_giay"] = cb_giay
        if issues:
            kh_topp.issues = list(issues) + list(kh_topp.issues)
            kh_topp.ok = False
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
        )

    but_xuong_planned: Optional[np.ndarray] = None
    try:
        if che_do_lap_lich == "fit_timing":
            if qd_use.q_deg is None:
                raise ValueError("QuyDao chưa có góc khớp q_deg từ IK để lập lịch fit_timing")
            home = np.asarray(ts_mod.Q_HOME_DO, dtype=np.float64)
            t_raw = np.asarray(qd_use.t_s, dtype=np.float64) - float(qd_use.t_s[0])
            q_d2 = np.asarray(qd_use.q_deg, dtype=np.float64)
            pts_d2 = np.column_stack([t_raw, q_d2])

            d1_pts, _ = traj._quintic_transition(home, q_d2[0], SCALES_STEP_PER_DEG, rates, accels, dt_us_cfg)
            d2_pts, _ = traj.fit_timing(
                pts_d2, SCALES_STEP_PER_DEG, interval_us=dt_us_cfg, max_rate=rates, max_accel=accels
            )
            d3_pts, _ = traj._quintic_transition(q_d2[-1], home, SCALES_STEP_PER_DEG, rates, accels, dt_us_cfg)

            d1_arr = np.asarray(d1_pts, dtype=np.float64)
            d2_arr = np.asarray(d2_pts, dtype=np.float64)
            d3_arr = np.asarray(d3_pts, dtype=np.float64)
            off1 = float(d1_arr[-1, 0])
            off2 = off1 + float(d2_arr[-1, 0])
            d2_shift = d2_arr[1:].copy()
            d2_shift[:, 0] += off1
            d3_shift = d3_arr[1:].copy()
            d3_shift[:, 0] += off2
            checked_raw = np.vstack([d1_arr, d2_shift, d3_shift])
            checked_raw[:, 0] = np.rint(checked_raw[:, 0] * 1_000_000.0) * 1e-6

            phase_durations_s = (float(d1_arr[-1, 0]), float(d2_arr[-1, 0]), float(d3_arr[-1, 0]))
            phase_points = (int(len(d1_arr)), int(len(d2_arr)), int(len(d3_arr)))
            info["optimized_durations"] = phase_durations_s
            info["phase_points"] = phase_points

            # Ánh xạ mặt nạ but_xuong đúng theo công thức C4 (danh_gia_c4.py L91) trên pha d2
            t_d2 = d2_arr[:, 0]
            pd_d2 = np.interp(
                t_d2 * (t_raw[-1] / max(float(t_d2[-1]), 1e-9)),
                t_raw,
                np.asarray(qd_use.but_xuong, dtype=np.float64),
            ) > 0.5
            but_xuong_planned = np.zeros(len(checked_raw), dtype=bool)
            i_d2_start = len(d1_arr) - 1
            but_xuong_planned[i_d2_start : i_d2_start + len(d2_arr)] = pd_d2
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
                steps_per_degree=SCALES_STEP_PER_DEG,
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
            info["vuot_timer4"] = True
            info["goi_y_topp"] = True
            issues.append(
                f"Lỗi lập lịch ({che_do_lap_lich}): {msg_exc} — Gợi ý: chọn bộ lập lịch 'TOPP (thử nghiệm, rung cao hơn)'."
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
        q_cmd_rad, du_rad = bu_truoc_bien_dang(q_rad, t_arr, buoc_mau_s=buoc_mau)
        points = points_goc.copy()
        points[:, 1:7] = np.degrees(q_cmd_rad)

        # Nếu bù trước làm bước gia tốc vượt giới hạn A_max hiện tại (ví dụ A=10 rps² = 4000 step/s²),
        # dùng fit_timing giãn nhẹ thời gian của points để động cơ không vượt trần tốc độ/gia tốc.
        pf_bt = traj.preflight_check_batch(points, SCALES_STEP_PER_DEG, max_rate=rates, max_accel=accels)
        if not bool(pf_bt.get("is_valid", False)):
            dt_fit_us = max(10000, dt_us_thuc_te)
            pts_fit, _ = traj.fit_timing(
                points, SCALES_STEP_PER_DEG, interval_us=dt_fit_us, max_rate=rates, max_accel=accels
            )
            points = np.asarray(pts_fit, dtype=np.float64)
            t_new = points[:, 0]
            t_scale = float(t_arr[-1]) / max(float(t_new[-1]), 1e-9)
            points_goc = np.column_stack(
                [t_new] + [np.interp(t_new * t_scale, t_arr, points_goc[:, j]) for j in range(1, 7)]
            )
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
            traj.to_segments(points, SCALES_STEP_PER_DEG, max_rate=rates, max_accel=accels)
        )
    except Exception as exc:
        issues.append(f"Lỗi chuyển đổi segments: {exc}")
        segments = []

    prepacked = proto.segments_array_to_move_payloads(segments, as_list=True) if segments else []
    preflight = traj.preflight_check_batch(
        points, SCALES_STEP_PER_DEG, max_rate=rates, max_accel=accels
    )
    if not bool(preflight.get("is_valid", False)):
        for err in preflight.get("errors", []):
            issues.append(str(err))

    adv_issues, adv_warnings = _kiem_tra_an_toan_nang_cao(
        mods, points, SCALES_STEP_PER_DEG, rates, accels, interval_us=dt_us_thuc_te
    )
    issues.extend(adv_issues)
    warnings.extend(adv_warnings)

    info["max_segments_timer4"] = int(MAX_SEGMENTS_TIMER4)
    if len(segments) > MAX_SEGMENTS_TIMER4:
        info["vuot_timer4"] = True
        info["goi_y_topp"] = True
        msg_t4 = (
            f"Vượt giới hạn Timer4 STM32 ({len(segments)} > {MAX_SEGMENTS_TIMER4} đoạn MOVE). "
            f"Gợi ý: chọn bộ lập lịch 'TOPP (thử nghiệm, rung cao hơn)'."
        )
        warnings.append(msg_t4)

    if but_xuong_planned is None:
        but_xuong_planned = _uoc_luong_but_xuong_planned(mods, points_goc, qd_use, phase_points)

    thoi_gian_noi_home_s = float(phase_durations_s[0] + phase_durations_s[2])
    thoi_gian_viet_s = float(np.sum(dt_arr[but_xuong_planned[:-1]])) if len(dt_arr) else 0.0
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
        scales=SCALES_STEP_PER_DEG,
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
    )


def dong_goi_khung_move(ke_hoach: KeHoachChay, *, start_seq: int = 0) -> List[bytes]:
    """Đóng gói toàn bộ payload 28 byte thành khung UART MOVE hoàn chỉnh kèm SOF + CRC16."""
    mods = _load_giao_dien_modules()
    proto = mods["protocol"]
    frames: List[bytes] = []
    seq = int(start_seq) & 0xFF
    for payload in ke_hoach.prepacked_payloads:
        frames.append(proto.frame(proto.MOVE, seq, payload))
        seq = (seq + 1) & 0xFF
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

    def __init__(self, *, gia_lap: bool = True) -> None:
        self._mods = _load_giao_dien_modules()
        ts = self._mods["thong_so_robot"]
        self.q_home_deg = np.asarray(ts.Q_HOME_DO, dtype=np.float64)
        self.scales = np.asarray(SCALES_STEP_PER_DEG, dtype=np.float64)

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
        self._ghi_log(f"Đã mở cổng COM {port} @ {baudrate} {SERIAL_FORMAT}")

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
        """Thực hiện trình tự ARM -> stream gói MOVE (28B/đoạn).

        Ở chế độ gia_lap=True: đóng gói thật, kiểm chứng toàn bộ khung qua protocol.Decoder,
        mô phỏng pacing hàng đợi QUEUE_CAP=16 và tùy chọn ghi file run_*.jsonl schema 2.
        """
        self._kiem_tra_dieu_kien_chay(ke_hoach, require_homed=require_homed)
        proto = self._mods["protocol"]

        arm_frame = proto.frame(proto.ARM, self._next_seq(), b"\x01")
        move_frames = dong_goi_khung_move(ke_hoach, start_seq=self._seq)
        self._seq = (self._seq + len(move_frames)) & 0xFF

        if not self.gia_lap:
            self._gui_khung(arm_frame)
            for mf in move_frames:
                self._gui_khung(mf)
            self.running = True
            self._ghi_log(f"Đã gửi ARM + {len(move_frames)} khung MOVE ra COM thật")
            return {
                "ok": True,
                "gia_lap": False,
                "n_move_frames": len(move_frames),
                "n_total_frames": 1 + len(move_frames),
                "total_bytes": len(arm_frame) + sum(len(f) for f in move_frames),
                "arm_frame_hex": arm_frame.hex(),
                "log_path": str(log_path) if log_path else None,
                "mode": self.ctrl_mode,
                "ap_dung": self.ctrl_ap_dung,
                "bu_truoc": ke_hoach.bu_truoc,
            }

        # Chế độ GIẢ LẬP: kiểm chứng tròn gói ARM + MOVE qua protocol.Decoder
        self.running = True
        self._gui_khung(arm_frame)
        dec = proto.Decoder()
        arm_decoded = dec.feed(arm_frame)
        if len(arm_decoded) != 1 or arm_decoded[0][0] != proto.ARM or dec.crc_errors != 0:
            self.running = False
            raise AssertionError("Giải mã khung ARM thất bại trong chế độ giả lập")

        total_moves = len(move_frames)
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
                mf = move_frames[sent_idx]
                self.sent_frame_count += 1
                self.sent_frames.append(mf)
                if len(self.sent_frames) > 2048:
                    del self.sent_frames[: len(self.sent_frames) - 2048]
                total_bytes += len(mf)
                decoded = dec.feed(mf)
                if len(decoded) != 1 or decoded[0][0] != proto.MOVE or dec.crc_errors != 0:
                    self.running = False
                    raise AssertionError(f"Giải mã khung MOVE #{sent_idx} thất bại")
                sent_idx += 1
            q_mcu = max(0, q_mcu + n_batch - 2)
            if on_progress is not None:
                on_progress(sent_idx, total_moves)

        # Kết thúc chu trình d1->d2->d3, vị trí lệnh cuối trùng ke_hoach.points[-1, 1:7] (Q_HOME_DO)
        self.q_enc_deg = np.asarray(ke_hoach.points[-1, 1:7], dtype=np.float64).copy()
        self.commanded_steps = np.rint(self.q_enc_deg * self.scales).astype(np.int64)
        self.running = False
        self.firmware_moving = False
        self.queue_estimate = 0

        saved_log: Optional[str] = None
        if log_path is not None:
            saved_log = str(self._ghi_log_gia_lap_schema2(ke_hoach, Path(log_path)))

        self._ghi_log(
            f"GIẢ LẬP hoàn tất: ARM + {total_moves} khung MOVE ({total_bytes} B), 0 lỗi CRC"
            + (f", log: {Path(saved_log).name}" if saved_log else "")
        )
        return {
            "ok": True,
            "gia_lap": True,
            "n_move_frames": total_moves,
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


def doc_log_thuc_nghiem(path: str | Path, *, label: Optional[str] = None) -> Dict[str, Any]:
    """Đọc file telemetry run_*.jsonl và tính các chỉ số so sánh chỉ dùng encoder (KHÔNG IMU)."""
    from .lqg.gains import doc_he_so

    file_path = Path(path)
    if not file_path.is_file():
        raise FileNotFoundError(f"Không tìm thấy file log thực nghiệm: {file_path}")

    gains = doc_he_so()
    mods = _load_giao_dien_modules()
    dh_thuan = mods["dh_thuan"]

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


def so_sanh_nhieu_log(entries: Iterable[str | Path | Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Tạo bảng tóm tắt so sánh nhiều lần chạy thực nghiệm (chỉ từ encoder)."""
    rows: List[Dict[str, Any]] = []
    for item in entries:
        data = doc_log_thuc_nghiem(item) if isinstance(item, (str, Path)) else item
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
        ptd = np.column_stack([qd.xyz_mm, qd.rpy_deg, qd.t_s])
    else:
        t_rp = captured.get("T_robot_paper") or tl_meta.get("T_robot_paper")
        ptd = captured.get("processed_true_dense")
        if ptd is None or len(ptd) < 2:
            ptd = np.column_stack([qd.xyz_mm, qd.rpy_deg, qd.t_s])

    z_surf_ref = rde.paper_plane_z_at(ptd[:, 0], ptd[:, 1], cfg_used) + rde.effective_z_offset_mm(cfg_used)
    press_ref = np.maximum(z_surf_ref - ptd[:, 2], 0.0)
    but_xuong_ref = ptd[:, 2] < (z_surf_ref - 0.01)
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
        b1_out = {"status": "OK", "z_mm": {"p95": float(b1_z_max), "max": float(b1_z_max)}} if b1_z_max is not None else {}
        b3x_out: Dict[str, Any] = {}
        d1_rep_out: Dict[str, Any] = {}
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
        b1_out = captured.get("b1") or {}
        b3x_out = captured.get("b3x") or {}
        d1_rep_out = captured.get("d1_curve_report") or {}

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
        "d1_curve_report": d1_rep_out,
    }
    return qd, hien_thi
