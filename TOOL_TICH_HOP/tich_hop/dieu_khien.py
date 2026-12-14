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
MOTOR_STEP_PULSES_PER_REV: float = 400.0
SCALES_STEP_PER_DEG: Tuple[float, ...] = tuple(
    MOTOR_STEP_PULSES_PER_REV * float(r) / 360.0 for r in RATIOS
)
DEFAULT_SPACING_MM: float = 2.0
DEFAULT_DT_S: float = 0.03
DEFAULT_MAX_RATE: int = 50000
DEFAULT_MAX_ACCEL: int = 20000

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
    max_rate: Tuple[int, ...] = (DEFAULT_MAX_RATE,) * 6
    max_accel: Tuple[int, ...] = (DEFAULT_MAX_ACCEL,) * 6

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
) -> Tuple[List[str], List[str]]:
    """Chạy 5 bước kiểm tra an toàn nâng cao khớp realtime.py L6435-6518."""
    issues: List[str] = []
    warnings: List[str] = []
    traj = mods["trajectory"]
    dh_thuan = mods["dh_thuan"]
    dh_nghich = mods["dh_nghich"]

    try:
        jerk_res = traj.preflight_jerk_accel_feasibility_check(
            checked, scales, max_rate=rates, max_accel=accels, interval_us=30000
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


def kiem_tra_quy_dao(
    qd: QuyDao,
    *,
    spacing_mm: float = DEFAULT_SPACING_MM,
    dt_s: float = DEFAULT_DT_S,
    max_rate: int | Sequence[int] = DEFAULT_MAX_RATE,
    max_accel: int | Sequence[int] = DEFAULT_MAX_ACCEL,
    bu_truoc: bool = False,
    part_index: Optional[int] = None,
) -> KeHoachChay:
    """Chạy kiểm tra khả thi và lập lịch của bảng điều khiển trực tiếp từ QuyDao trong RAM.

    Hoàn toàn KHÔNG đọc/ghi Excel.
    """
    qd.validate()
    if part_index is not None:
        parts = qd.tach_cac_phan()
        qd_use = parts[int(part_index)]
        qd_use.validate()
    else:
        qd_use = qd

    mods = _load_giao_dien_modules()
    traj = mods["trajectory"]
    proto = mods["protocol"]
    ts_mod = mods["thong_so_robot"]

    rates = _normalize_axis_limits(max_rate, "V max STEP/s")
    accels = _normalize_axis_limits(max_accel, "A max STEP/s²")
    issues: List[str] = []
    warnings: List[str] = []

    if all(r >= 15000 for r in rates) and any(3000 <= a < 10000 for a in accels):
        warnings.append(
            "Lưu ý sàn lượng tử dt_us=10000: rates>=15000 kèm 3000<=accel<10000 có thể vượt giới hạn 100000 mẫu."
        )

    ik_meta = qd_use.meta.get("ik") if isinstance(qd_use.meta, dict) else None
    if isinstance(ik_meta, dict) and int(ik_meta.get("n_failed", 0) or 0) > 0:
        issues.append(f"Quỹ đạo có {ik_meta['n_failed']} điểm lỗi IK ngoài tầm với.")

    raw_d2 = qd_use.to_raw_d2()
    info: Dict[str, Any] = {}
    try:
        checked_raw = traj.excel_cycle(
            None,
            spacing_mm=float(spacing_mm),
            dt_s=float(dt_s),
            steps_per_degree=SCALES_STEP_PER_DEG,
            info=info,
            max_rate=rates,
            max_accel=accels,
            raw_data=raw_d2,
        )
    except Exception as exc:
        issues.append(f"Lỗi lập lịch excel_cycle: {exc}")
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
            max_rate=rates,
            max_accel=accels,
        )

    points_goc = np.ascontiguousarray(checked_raw, dtype=np.float64)
    du_rad: Optional[np.ndarray] = None
    if bu_truoc:
        from .lqg.bu_truoc import bu_truoc_bien_dang

        t_arr = points_goc[:, 0]
        q_rad = np.radians(points_goc[:, 1:7])
        buoc_mau = max(0.01, float(t_arr[-1] - t_arr[0]) / 4000.0)
        q_cmd_rad, du_rad = bu_truoc_bien_dang(q_rad, t_arr, buoc_mau_s=buoc_mau)
        points = points_goc.copy()
        points[:, 1:7] = np.degrees(q_cmd_rad)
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
        mods, points, SCALES_STEP_PER_DEG, rates, accels
    )
    issues.extend(adv_issues)
    warnings.extend(adv_warnings)

    phase_dur_raw = info.get("optimized_durations", (0.0, float(points[-1, 0]) if len(points) else 0.0, 0.0))
    phase_pts_raw = info.get("phase_points", (0, len(points), 0))
    phase_durations_s = tuple(float(x) for x in phase_dur_raw[:3])  # type: ignore[assignment]
    phase_points = tuple(int(x) for x in phase_pts_raw[:3])  # type: ignore[assignment]

    but_xuong_planned = _uoc_luong_but_xuong_planned(mods, points_goc, qd_use, phase_points)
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
        dt_s=float(dt_s),
        max_rate=rates,
        max_accel=accels,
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
        self.logs: List[str] = []

    def _next_seq(self) -> int:
        s = self._seq & 0xFF
        self._seq = (self._seq + 1) & 0xFF
        return s

    def _ghi_log(self, msg: str) -> None:
        stamp = time.strftime("%H:%M:%S")
        self.logs.append(f"[{stamp}] {msg}")

    def _gui_khung(self, raw_frame: bytes) -> None:
        self.sent_frames.append(raw_frame)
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

    def ket_noi_com(self, port: str, baudrate: int = 115200) -> None:
        if self.gia_lap:
            raise RuntimeError("Đang bật chế độ GIẢ LẬP — tắt GIẢ LẬP trước khi mở cổng COM thật")
        if not port:
            raise ValueError("Chưa chọn tên cổng COM")
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise RuntimeError("Thiếu thư viện pyserial trong môi trường hiện tại") from exc
        self._serial = serial.Serial(port, int(baudrate), timeout=0.05)
        self.connected = True
        self.port_name = str(port)
        self._ghi_log(f"Đã mở cổng COM {port} @ {baudrate} baud")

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
                self.sent_frames.append(mf)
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
