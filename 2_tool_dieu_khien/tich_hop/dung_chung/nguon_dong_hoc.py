"""Lớp chọn và nạp cô lập nguồn động học + giao thức DATN (`v461` mới nhất hoặc `datn_v1` cũ).

Nguyên tắc:
- Tuyệt đối CHỈ ĐỌC `2_tool_dieu_khien/nguon_v461/python/modules` và `giao_dien_dieu_khien_stm32/modules`.
- Luôn bọc `sys.dont_write_bytecode = True` và đặt dưới namespace riêng (`_ag_v461_modules` /
  `_ag_giao_dien_modules`) để không ghi `__pycache__` vào thư mục nguồn và không đè `sys.modules`.
- Kiểm chặt DH, giới hạn khớp, số xung/vòng, giới hạn an toàn động cơ và `FK(Q_HOME) == HOME_TCP_POS_MM`.
"""
from __future__ import annotations

from dataclasses import dataclass
import importlib
import importlib.util
import os
from pathlib import Path
import sys
import threading
import types
from typing import Any, Dict, Optional, Tuple

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
TOOL_ROOT = Path(__file__).resolve().parents[2]

from .duong_dan import NGUON_V461  # noqa: E402

V461_MOD_DIR = NGUON_V461 / "python" / "modules"
NGUON_MO_DIR = Path(__file__).resolve().parent / "nguon_mo"      # bản tự viết, dùng khi repo tải về không có nguon_v461
DATN_V1_ROOT = REPO_ROOT / "giao_dien_dieu_khien_stm32"
DATN_V1_MOD_DIR = DATN_V1_ROOT / "modules"

NGUON_DATN_MAC_DINH: str = "v461"
NGUON_HOP_LE: Tuple[str, ...] = ("v461", "datn_v1")

# Giá trị thực tế trong nguon_v461/python/modules/thong_so_robot.py (khớp 100% với tệp nguồn)
V461_A_MM: Tuple[float, ...] = (55.0, 330.0, 0.0, 0.0, 0.0, 0.0)
V461_D_MM: Tuple[float, ...] = (134.0, 0.0, 0.0, 373.0, 0.0, 258.0)
V461_Q_MIN_DO: Tuple[float, ...] = (-170.0, 30.0, -60.0, -180.0, -120.0, -360.0)
V461_Q_MAX_DO: Tuple[float, ...] = (170.0, 130.0, 90.0, 180.0, 120.0, 360.0)
V461_Q_HOME_DO: Tuple[float, ...] = (0.0, 90.0, 0.0, 0.0, -90.0, 0.0)
V461_RATIOS: Tuple[float, ...] = (18.0, 70.0, 100.0, 33.0, 21.0, 1.0)
V461_PULSES_PER_REV: float = 4000.0
V461_SAFE_MOTOR_RPS_45V: Tuple[float, ...] = (4.5, 11.7, 13.9, 11.9, 11.7, 1.5)
V461_SAFE_MOTOR_ACCEL_RPS2_45V: Tuple[float, ...] = (6.0, 25.0, 30.0, 30.0, 29.0, 4.0)
V461_PVT_FW_CAP_HZ: Tuple[int, ...] = (200000, 200000, 200000, 50000, 50000, 50000)

# Tọa độ mặc định cho v461 qua khảo sát tầm với (d6=258, q2 in [30,130]°):
# (400, 0, 0) đạt 34/34 ký tự 60 mm, 15/15 bài, q2=[41.7, 90.3]°, min|sin(q5)|=0.7013, u_max(HOA QUẢ)=101.3 mm
DEFAULT_PAPER_CENTER_V461_MM: Tuple[float, float, float] = (400.0, 0.0, 0.0)
DEFAULT_PAPER_CENTER_DATN_V1_MM: Tuple[float, float, float] = (400.0, 0.0, 0.0)

_LOAD_LOCK = threading.RLock()
_MOD_CACHE: Dict[str, Dict[str, Any]] = {}
_SPEC_CACHE: Dict[str, "ThongSoNguon"] = {}


@dataclass(frozen=True)
class ThongSoNguon:
    """Thông số động học, tỷ lệ step và giới hạn an toàn cho một nguồn DATN."""

    nguon: str
    ten_hien_thi: str
    mod_dir: Path
    a_mm: Tuple[float, ...]
    d_mm: Tuple[float, ...]
    alpha_deg: Tuple[float, ...]
    q_min_deg: Tuple[float, ...]
    q_max_deg: Tuple[float, ...]
    q_home_deg: Tuple[float, ...]
    ratios: Tuple[float, ...]
    pulses_per_rev: float
    encoder_counts_per_rev: float
    scales_step_per_deg: Tuple[float, ...]
    safe_motor_rps: Tuple[float, ...]
    safe_motor_accel_rps2: Tuple[float, ...]
    safe_step_rate_hz: Tuple[int, ...]
    safe_step_accel_hz_s: Tuple[int, ...]
    move_step_rate_hz: Tuple[int, ...]
    move_step_accel_hz_s: Tuple[int, ...]
    move_fw_step_limit_hz: int
    move_fw_accel_limit_hz_s: int
    pvt_fw_cap_hz: Tuple[int, ...]
    queue_cap: int
    default_baudrate: int
    baudrate_choices: Tuple[str, ...]
    home_tcp_pos_mm: Tuple[float, float, float]
    fk_home_err_mm: float
    default_paper_center_xyz: Tuple[float, float, float]
    ho_tro_pvt_q46: bool
    canh_bao_lech_nhan_dh: Optional[str] = None


def chuan_hoa_nguon_datn(nguon: Optional[str] = None) -> str:
    """Chuẩn hóa tên nguồn động học (`'v461'` hoặc `'datn_v1'`)."""
    raw = str(nguon or os.environ.get("TOOL_TICH_HOP_NGUON_DATN") or NGUON_DATN_MAC_DINH).strip().lower()
    if raw in ("v461", "461", "stm32_v461", "moi", "new"):
        return "v461"
    if raw in ("datn_v1", "v460", "460", "cu", "legacy", "old", "giao_dien"):
        return "datn_v1"
    raise ValueError(f"Nguồn DATN không hợp lệ: {nguon!r}; chỉ hỗ trợ {NGUON_HOP_LE}")


def dang_dung_nguon_mo() -> bool:
    """True: không có nguon_v461, tool đang chạy bằng `nguon_mo`. Khi đó chỉ ghép chữ và mô phỏng, không nối robot thật."""
    return not V461_MOD_DIR.is_dir()


def lay_nguon_datn_mac_dinh() -> str:
    """Trả về nguồn DATN mặc định hiện hành (mặc định `'v461'`)."""
    return chuan_hoa_nguon_datn(None)


def nap_modules_nguon(nguon: Optional[str] = None) -> Dict[str, Any]:
    """Nạp chỉ-đọc các module cốt lõi từ `nguon_v461/python/modules` hoặc `giao_dien_dieu_khien_stm32/modules`."""
    key = chuan_hoa_nguon_datn(nguon)
    if key in _MOD_CACHE:
        return _MOD_CACHE[key]
    with _LOAD_LOCK:
        if key in _MOD_CACHE:
            return _MOD_CACHE[key]
        if key == "v461" and dang_dung_nguon_mo():
            _MOD_CACHE[key] = {n: importlib.import_module(f".nguon_mo.{n}", __package__) for n in ("thong_so_robot", "dh_thuan", "dh_nghich", "protocol", "trajectory")}
            return _MOD_CACHE[key]
        mod_dir = V461_MOD_DIR if key == "v461" else DATN_V1_MOD_DIR
        if not mod_dir.is_dir():
            raise FileNotFoundError(f"Không tìm thấy thư mục modules cho nguồn {key!r}: {mod_dir}")
        pkg_name = "_ag_v461_modules" if key == "v461" else "_ag_giao_dien_modules"
        old_dwb = sys.dont_write_bytecode
        sys.dont_write_bytecode = True
        try:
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
                    fpath = mod_dir / f"{name}.py"
                    spec = importlib.util.spec_from_file_location(full_name, str(fpath))
                    if spec is None or spec.loader is None:
                        raise ImportError(f"Không tạo được spec cho {fpath}")
                    mod = importlib.util.module_from_spec(spec)
                    sys.modules[full_name] = mod
                    spec.loader.exec_module(mod)
                loaded[name] = mod

            ts = loaded["thong_so_robot"]
            if key == "v461":
                assert tuple(float(x) for x in ts.A_MM) == V461_A_MM, f"Sai A_MM v461: {ts.A_MM}"
                assert tuple(float(x) for x in ts.D_MM) == V461_D_MM, f"Sai D_MM v461: {ts.D_MM}"
                assert tuple(float(x) for x in ts.Q_MIN_DO) == V461_Q_MIN_DO, f"Sai Q_MIN_DO v461: {ts.Q_MIN_DO}"
                assert tuple(float(x) for x in ts.Q_MAX_DO) == V461_Q_MAX_DO, f"Sai Q_MAX_DO v461: {ts.Q_MAX_DO}"
                assert float(ts.MOTOR_PULSES_PER_REV) == V461_PULSES_PER_REV, f"Sai xung/vòng v461: {ts.MOTOR_PULSES_PER_REV}"
                assert tuple(float(x) for x in ts.SAFE_MOTOR_RPS_45V) == V461_SAFE_MOTOR_RPS_45V
                assert tuple(float(x) for x in ts.SAFE_MOTOR_ACCEL_RPS2_45V) == V461_SAFE_MOTOR_ACCEL_RPS2_45V
            else:
                assert tuple(float(x) for x in ts.D_MM) == (130.0, 0.0, 0.0, 360.0, 0.0, 136.0), (
                    f"Sai tham số D_MM của datn_v1: {ts.D_MM}"
                )

            _MOD_CACHE[key] = loaded
            return loaded
        finally:
            sys.dont_write_bytecode = old_dwb


def kiem_tra_fk_home(nguon: Optional[str] = None) -> Dict[str, Any]:
    """Kiểm `dh_thuan.fk_all(Q_HOME_RAD)` khớp `HOME_TCP_POS_MM` trong sai số `<= 1e-9 mm`."""
    key = chuan_hoa_nguon_datn(nguon)
    mods = nap_modules_nguon(key)
    ts = mods["thong_so_robot"]
    dht = mods["dh_thuan"]
    T_all = dht.fk_all(ts.Q_HOME_RAD)
    p_fk = tuple(float(x) for x in T_all[-1, :3, 3])
    p_ref = tuple(float(x) for x in ts.HOME_TCP_POS_MM)
    err_vec = tuple(abs(a - b) for a, b in zip(p_fk, p_ref))
    max_err = float(max(err_vec))
    return {
        "nguon": key,
        "fk_tcp_mm": p_fk,
        "home_tcp_pos_mm": p_ref,
        "err_xyz_mm": err_vec,
        "max_abs_err_mm": max_err,
        "ok": bool(max_err <= 1e-9),
    }


# Người dùng CHỐT 17/12/2026 21:02: DH v461 lấy đúng theo GIÁ TRỊ SỐ trong code
# (A_MM=(55,330,0,0,0,0), D_MM=(134,0,0,373,0,258)); chuỗi nhãn cũ 'd1=131, d4=365, d6=258.6148'
# trong nguon_v461/thong_so_robot.py là nhãn lỗi thời, bỏ qua (không sửa bản vendored chỉ-đọc).
DH_V461_CHOT_A_MM: Tuple[float, ...] = (55.0, 330.0, 0.0, 0.0, 0.0, 0.0)
DH_V461_CHOT_D_MM: Tuple[float, ...] = (134.0, 0.0, 0.0, 373.0, 0.0, 258.0)


def _lay_ten_lech_nhan_dh(ts: Any) -> Optional[str]:
    """Không còn cảnh báo nhãn (đã chốt theo số). Chỉ báo lỗi nếu GIÁ TRỊ SỐ nguồn khác bộ đã chốt."""
    a_mm = tuple(float(x) for x in ts.A_MM)
    d_mm = tuple(float(x) for x in ts.D_MM)
    if len(d_mm) == 6 and abs(d_mm[5] - 258.0) < 1e-6:  # chỉ áp cho hồ sơ v461
        if any(abs(x - y) > 1e-6 for x, y in zip(a_mm, DH_V461_CHOT_A_MM)) or any(
            abs(x - y) > 1e-6 for x, y in zip(d_mm, DH_V461_CHOT_D_MM)
        ):
            return (
                f"DH nguồn v461 khác bộ đã chốt 17/12: A_MM={a_mm}, D_MM={d_mm}; "
                f"chốt A_MM={DH_V461_CHOT_A_MM}, D_MM={DH_V461_CHOT_D_MM}."
            )
    return None


def lay_thong_so_nguon(nguon: Optional[str] = None) -> ThongSoNguon:
    """Trả về `ThongSoNguon` đã xác thực cho `'v461'` hoặc `'datn_v1'`."""
    key = chuan_hoa_nguon_datn(nguon)
    if key in _SPEC_CACHE:
        return _SPEC_CACHE[key]
    with _LOAD_LOCK:
        if key in _SPEC_CACHE:
            return _SPEC_CACHE[key]
        mods = nap_modules_nguon(key)
        ts = mods["thong_so_robot"]
        proto = mods["protocol"]
        traj = mods["trajectory"]

        fk_chk = kiem_tra_fk_home(key)
        if key == "v461" and not fk_chk["ok"]:
            raise AssertionError(f"FK tại Q_HOME của nguồn {key!r} không khớp HOME_TCP_POS_MM: {fk_chk}")

        ratios = tuple(float(x) for x in getattr(ts, "GEAR_RATIOS", V461_RATIOS))
        pulses = float(getattr(ts, "MOTOR_PULSES_PER_REV", traj.MOTOR_STEP_PULSES_PER_REV))
        enc_counts = float(getattr(ts, "ENCODER_COUNTS_PER_REV", pulses))
        scales = tuple(r * pulses / 360.0 for r in ratios)

        fw_move_rate = int(round(float(getattr(ts, "FIRMWARE_MAX_STEP_HZ", 50000.0))))
        fw_move_acc = int(round(float(getattr(ts, "FIRMWARE_MAX_ACCEL_HZ_S", getattr(traj, "PLANNING_ACCEL_LIMIT", 20000)))))

        if key == "v461":
            safe_rps = tuple(float(x) for x in ts.SAFE_MOTOR_RPS_45V)
            safe_acc = tuple(float(x) for x in ts.SAFE_MOTOR_ACCEL_RPS2_45V)
            safe_rate_hz = tuple(int(round(v * pulses)) for v in safe_rps)
            safe_acc_hz_s = tuple(int(round(a * pulses)) for a in safe_acc)
            # Đường MOVE vẫn phải tuân thủ đồng thời giới hạn an toàn từng khớp VÀ trần FW MOVE 50k/20k
            move_rate_hz = tuple(min(v_hz, fw_move_rate) for v_hz in safe_rate_hz)
            move_acc_hz_s = tuple(min(a_hz, fw_move_acc) for a_hz in safe_acc_hz_s)
            pvt_caps = V461_PVT_FW_CAP_HZ
            q_cap = int(getattr(proto, "QUEUE_CAP", getattr(ts, "MCU_QUEUE_CAP", 64)))
            def_baud = int(getattr(proto, "DEFAULT_BAUDRATE", 460800))
            baud_choices = tuple(str(int(b)) for b in getattr(proto, "SUPPORTED_BAUDS", (460800, 921600, 2000000)))
            def_paper = DEFAULT_PAPER_CENTER_V461_MM
            ten = "DATN v461 mới nhất (d6=258, 4000 xung/vòng, PVT 200/50kHz)"
            if dang_dung_nguon_mo():
                ten = "Robot v461, động học tự viết (chỉ ghép chữ và mô phỏng)"
            ho_tro_pvt = True
            lech_nhan = _lay_ten_lech_nhan_dh(ts)
            mod_dir = NGUON_MO_DIR if dang_dung_nguon_mo() else V461_MOD_DIR
        else:
            # Trên datn_v1 giữ tham số cũ để đối chiếu: 400 xung/vòng, trần 50k/20k, queue 16
            safe_rps = (float(fw_move_rate) / pulses,) * 6
            safe_acc = (float(fw_move_acc) / pulses,) * 6
            safe_rate_hz = (fw_move_rate,) * 6
            safe_acc_hz_s = (fw_move_acc,) * 6
            move_rate_hz = safe_rate_hz
            move_acc_hz_s = safe_acc_hz_s
            pvt_caps = (fw_move_rate,) * 6
            q_cap = int(getattr(proto, "QUEUE_CAP", 16))
            def_baud = 460800
            baud_choices = ("115200", "230400", "460800", "921600")
            def_paper = DEFAULT_PAPER_CENTER_DATN_V1_MM
            ten = "DATN_v1 cũ (d6=136, 400 xung/vòng, MOVE 50kHz)"
            ho_tro_pvt = False
            lech_nhan = None
            mod_dir = DATN_V1_MOD_DIR

        spec = ThongSoNguon(
            nguon=key,
            ten_hien_thi=ten,
            mod_dir=mod_dir,
            a_mm=tuple(float(x) for x in ts.A_MM),
            d_mm=tuple(float(x) for x in ts.D_MM),
            alpha_deg=tuple(float(x) for x in ts.ALPHA_DO),
            q_min_deg=tuple(float(x) for x in ts.Q_MIN_DO),
            q_max_deg=tuple(float(x) for x in ts.Q_MAX_DO),
            q_home_deg=tuple(float(x) for x in ts.Q_HOME_DO),
            ratios=ratios,
            pulses_per_rev=pulses,
            encoder_counts_per_rev=enc_counts,
            scales_step_per_deg=scales,
            safe_motor_rps=safe_rps,
            safe_motor_accel_rps2=safe_acc,
            safe_step_rate_hz=safe_rate_hz,
            safe_step_accel_hz_s=safe_acc_hz_s,
            move_step_rate_hz=move_rate_hz,
            move_step_accel_hz_s=move_acc_hz_s,
            move_fw_step_limit_hz=fw_move_rate,
            move_fw_accel_limit_hz_s=fw_move_acc,
            pvt_fw_cap_hz=pvt_caps,
            queue_cap=q_cap,
            default_baudrate=def_baud,
            baudrate_choices=baud_choices,
            home_tcp_pos_mm=(fk_chk["home_tcp_pos_mm"] if key == "v461" else fk_chk["fk_tcp_mm"]),
            fk_home_err_mm=fk_chk["max_abs_err_mm"],
            default_paper_center_xyz=def_paper,
            ho_tro_pvt_q46=ho_tro_pvt,
            canh_bao_lech_nhan_dh=lech_nhan,
        )
        _SPEC_CACHE[key] = spec
        return spec


def dau_but_mm() -> float:
    """Chiều dài đầu bút d6 (mm) mà tool đang dùng để tính góc khớp và kiểm lịch."""
    return float(nap_modules_nguon("v461")["thong_so_robot"].D_MM[5])


def dat_dau_but(d6_mm: float) -> bool:
    """Đổi d6 ở mọi chỗ tool tính động học (IK, FK, các cổng kiểm), để lịch của tool đúng với ô "Đầu bút d6" của bảng.
    Trả True khi số vừa đổi: quỹ đạo và lịch tính với d6 cũ không còn dùng được. Chỉ đổi trong bộ nhớ, mở lại tool thì về 258 mm.
    Gồm cả mô hình của phần tính bù LQR/LQG (mo_hinh.dat_d6)."""
    d6 = float(d6_mm)
    if not (0.0 < d6 <= 600.0):                              # cùng khoảng bảng STM32 cho nhập; NaN cũng rơi vào đây
        raise ValueError(f"Đầu bút d6 phải trong khoảng 0 đến 600 mm, đang là {d6_mm!r}")
    with _LOAD_LOCK:
        mods = nap_modules_nguon("v461"); ts = mods["thong_so_robot"]
        if abs(float(ts.D_MM[5]) - d6) < 1e-9:
            return False
        from . import chuan_he_truc as cht
        from .nguon_mo import dh_nghich as mo_n, dh_thuan as mo_t, thong_so_robot as mo_ts

        if hasattr(ts, "set_base_pad_and_d6_mm"):
            ts.set_base_pad_and_d6_mm(0.0, d6)               # hàm có sẵn của v461: đổi luôn hằng số và bộ nhớ đệm của FK, IK, lập lịch
        from ..d_lqr_lqg import mo_hinh

        mo_hinh.dat_d6(d6)
        cht.D_MM = (*cht.D_MM[:5], d6)
        for m in (mo_ts, mo_t, mo_n):                        # bản động học tự viết, phần kiểm nét chữ dùng
            m.D_MM = (*m.D_MM[:5], d6)
        mo_ts.HOME_TCP_POS_MM = (mo_ts.A_MM[0] + mo_ts.D_MM[3], 0.0, mo_ts.D_MM[0] + mo_ts.A_MM[1] - d6)
        tay = mo_ts.A_MM[1] + mo_ts.D_MM[3] + d6
        mo_ts.R_TCP_MAX_MM, mo_ts.Z_TCP_MIN_MM, mo_ts.Z_TCP_MAX_MM = mo_ts.A_MM[0] + tay, mo_ts.D_MM[0] - tay, mo_ts.D_MM[0] + tay
        _SPEC_CACHE.pop("v461", None)
        lay_thong_so_nguon("v461")                           # kiểm lại FK tại HOME với chiều dài mới
        return True


def cap_nhat_vi_tri_giay_mac_dinh_v461(center_xyz: Tuple[float, float, float]) -> None:
    """Cập nhật tọa độ tâm giấy mặc định cho `v461` (dùng trong khởi tạo hoặc kiểm thử)."""
    global DEFAULT_PAPER_CENTER_V461_MM
    DEFAULT_PAPER_CENTER_V461_MM = (float(center_xyz[0]), float(center_xyz[1]), float(center_xyz[2]))
    _SPEC_CACHE.pop("v461", None)


__all__ = [
    "DEFAULT_PAPER_CENTER_DATN_V1_MM",
    "DEFAULT_PAPER_CENTER_V461_MM",
    "NGUON_DATN_MAC_DINH",
    "NGUON_HOP_LE",
    "ThongSoNguon",
    "V461_A_MM",
    "V461_D_MM",
    "V461_PULSES_PER_REV",
    "V461_PVT_FW_CAP_HZ",
    "V461_Q_HOME_DO",
    "V461_Q_MAX_DO",
    "V461_Q_MIN_DO",
    "V461_RATIOS",
    "V461_SAFE_MOTOR_ACCEL_RPS2_45V",
    "V461_SAFE_MOTOR_RPS_45V",
    "cap_nhat_vi_tri_giay_mac_dinh_v461",
    "chuan_hoa_nguon_datn",
    "dang_dung_nguon_mo",
    "dat_dau_but",
    "dau_but_mm",
    "kiem_tra_fk_home",
    "lay_nguon_datn_mac_dinh",
    "lay_thong_so_nguon",
    "nap_modules_nguon",
]
