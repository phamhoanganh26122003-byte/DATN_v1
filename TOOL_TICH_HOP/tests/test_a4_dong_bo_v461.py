"""Kiểm thử toàn diện LỆNH 13 — đồng bộ động học v461, 4000 ppr, NEMA23 45V, PVT Q46 & Oracle C."""
from __future__ import annotations

import os
from pathlib import Path
import struct
import sys

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

import numpy as np
import pytest

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.dieu_khien import (  # noqa: E402
    BAUDRATE_CHOICES,
    DEFAULT_BAUDRATE,
    DieuKhienSTM32,
    MOTOR_STEP_PULSES_PER_REV,
    QUEUE_CAP_MAC_DINH,
    doc_log_thuc_nghiem,
    dong_goi_khung_move,
    kiem_tra_quy_dao,
    tao_quy_dao_kem_hien_thi,
)
from tich_hop.kiem_move_firmware import kiem_tra_move_oracle_c  # noqa: E402
from tich_hop.nguon_dong_hoc import (  # noqa: E402
    NGUON_DATN_MAC_DINH,
    kiem_tra_fk_home,
    lay_thong_so_nguon,
    nap_modules_nguon,
)
from tich_hop.pvt_q46 import V461_ORACLE_DLL_PATH, kiem_tra_pvt_q46_oracle_c  # noqa: E402
from tich_hop.xuat_excel import xuat_bo_excel_theo_co_chu, xuat_quydao_ra_xlsx  # noqa: E402


def test_01_nguon_dong_hoc_v461_va_datn_v1_cach_ly() -> None:
    assert NGUON_DATN_MAC_DINH == "v461"
    spec = lay_thong_so_nguon("v461")
    assert spec.a_mm == (55.0, 330.0, 0.0, 0.0, 0.0, 0.0)
    assert spec.d_mm == (134.0, 0.0, 0.0, 373.0, 0.0, 258.0)
    assert spec.q_min_deg[1] == pytest.approx(30.0)
    assert spec.q_max_deg[1] == pytest.approx(130.0)
    assert spec.pulses_per_rev == pytest.approx(4000.0)
    assert spec.encoder_counts_per_rev == pytest.approx(4000.0)
    assert spec.safe_motor_rps == pytest.approx((4.5, 11.7, 13.9, 11.9, 11.7, 1.5))
    assert spec.safe_motor_accel_rps2 == pytest.approx((6.0, 25.0, 30.0, 30.0, 29.0, 4.0))
    assert spec.queue_cap == 64
    assert spec.default_baudrate == 460800
    assert set(spec.baudrate_choices) == {"460800", "921600", "2000000"}
    assert spec.default_paper_center_xyz == (400.0, 0.0, 0.0)
    assert spec.ho_tro_pvt_q46 is True
    # 17/12 21:02 người dùng chốt DH theo GIÁ TRỊ SỐ trong code -> không còn cảnh báo nhãn 131/365.
    assert spec.canh_bao_lech_nhan_dh is None
    from tich_hop.nguon_dong_hoc import DH_V461_CHOT_A_MM, DH_V461_CHOT_D_MM
    assert spec.a_mm == DH_V461_CHOT_A_MM and spec.d_mm == DH_V461_CHOT_D_MM

    fk_v461 = kiem_tra_fk_home("v461")
    assert fk_v461["ok"] is True
    assert fk_v461["home_tcp_pos_mm"] == (428.0, 0.0, 206.0)
    assert fk_v461["max_abs_err_mm"] <= 1e-9

    # Kiểm tra đối chiếu di sản datn_v1: vẫn giữ đọc được, phát hiện sai lệch HOME cũ 496 mm
    spec_old = lay_thong_so_nguon("datn_v1")
    assert spec_old.d_mm[5] == pytest.approx(136.0)
    assert spec_old.pulses_per_rev == pytest.approx(400.0)
    assert spec_old.queue_cap == 16
    assert spec_old.ho_tro_pvt_q46 is False
    fk_old = kiem_tra_fk_home("datn_v1")
    assert fk_old["max_abs_err_mm"] > 400.0

    # Module cấp dưới đã đồng bộ mặc định theo v461
    assert MOTOR_STEP_PULSES_PER_REV == pytest.approx(4000.0)
    assert QUEUE_CAP_MAC_DINH == 64
    assert DEFAULT_BAUDRATE == 460800
    assert tuple(BAUDRATE_CHOICES) == ("460800", "921600", "2000000")


def test_02_oracle_c_v461_move_va_pvt_q46() -> None:
    assert V461_ORACLE_DLL_PATH.is_file(), f"Thiếu {V461_ORACLE_DLL_PATH}"
    import ctypes

    dll = ctypes.CDLL(str(V461_ORACLE_DLL_PATH))
    dll.v461_pvt_prepare_q46_segment.argtypes = [
        ctypes.POINTER(ctypes.c_uint8),
        ctypes.POINTER(ctypes.c_uint32),
        ctypes.POINTER(ctypes.c_uint32),
        ctypes.POINTER(ctypes.c_int32),
        ctypes.POINTER(ctypes.c_int32),
    ]
    dll.v461_pvt_prepare_q46_segment.restype = ctypes.c_int

    def _run_q46(dt_slots: int, dp_j4: int = 0, v1_j4: int = 0, acc_j4: int = 0) -> int:
        buf = (ctypes.c_uint8 * 124)()
        struct.pack_into("<HH", buf, 0, dt_slots, 1000)
        dp_arr = [0] * 6
        v1_arr = [0] * 6
        dp_arr[3] = dp_j4
        v1_arr[3] = v1_j4
        struct.pack_into("<6h6h", buf, 4, *dp_arr, *v1_arr)
        acc = [0] * 6
        acc[3] = acc_j4
        for idx in range(6):
            struct.pack_into("<I", buf, 64 + 4 * idx, acc[idx] & 0xFFFFFFFF)
            struct.pack_into("<h", buf, 88 + 2 * idx, (acc[idx] >> 32) & 0xFFFF)
        dt_out = ctypes.c_uint32(0)
        sf_out = ctypes.c_uint32(0)
        dp6 = (ctypes.c_int32 * 6)()
        er6 = (ctypes.c_int32 * 6)()
        return int(dll.v461_pvt_prepare_q46_segment(buf, ctypes.byref(dt_out), ctypes.byref(sf_out), dp6, er6))

    # Hợp lệ (đứng yên) -> 0, lỗi dt_slots < 800 -> 3, lỗi J4 v1_raw > 8040 -> 5 (main.c:4160-4276)
    assert _run_q46(4000) == 0
    assert _run_q46(799) == 3
    assert _run_q46(4000, v1_j4=8041) == 5

    # Kiểm MOVE oracle v461 (4000 ppr): hợp lệ và lỗi vượt step_rate 50 kHz / accel 20 kHz/s
    pts_dummy = np.zeros((2, 7), dtype=np.float64)
    sc_v461 = lay_thong_so_nguon("v461").scales_step_per_deg
    res_ok = kiem_tra_move_oracle_c(pts_dummy, [(10000, (2, -2, 0, 0, 0, 0)), (10000, (4, -4, 0, 0, 0, 0))], scales=sc_v461, nguon_datn="v461")
    assert res_ok["available"] is True and res_ok["ok"] is True
    res_bad = kiem_tra_move_oracle_c(pts_dummy, [(10000, (500, 0, 0, 0, 0, 0))], scales=sc_v461, nguon_datn="v461")
    assert res_bad["available"] is True and res_bad["ok"] is False and res_bad["so_loi"] == 1


def test_03_lap_lich_pvt_q46_nhanh_hon_move_va_gui_gia_lap(tmp_path: Path) -> None:
    qd, ht = tao_quy_dao_kem_hien_thi("A", 40.0, cfg={"phien_ban_xu_ly_anh": "V42.5", "nguon_datn": "v461"})
    assert qd.meta["nguon_datn"] == "v461"
    assert qd.meta["ik"]["ok"] is True
    assert ht["dat_c6_v31"] is True

    kh_pvt = kiem_tra_quy_dao(qd, che_do_lap_lich="viet_nhanh_nhat", tinh_so_sanh_em=False, nguon_datn="v461")
    kh_mv = kiem_tra_quy_dao(qd, che_do_lap_lich="move_an_toan", tinh_so_sanh_em=False, nguon_datn="v461")
    assert kh_pvt.ok is True and kh_pvt.kieu_lenh == "PVT_Q46"
    assert kh_mv.ok is True and kh_mv.kieu_lenh == "MOVE"
    assert kh_pvt.duration_s < kh_mv.duration_s  # PVT (NEMA23 45V) nhanh hơn rõ rệt so với MOVE bị kẹp 5 rps²
    assert kh_pvt.info["oracle_c"]["ok"] is True
    assert kh_pvt.info["kiem_2a_pc"]["pc_accel_loi"] == 0
    assert kh_pvt.pvt_q46_info is not None and kh_pvt.pvt_q46_info["max_drift_steps"] == 0
    assert kh_pvt.info["max_dz_s_mm"] <= 0.020
    assert kh_pvt.info["max_dxy_s_mm"] <= 0.050

    frames = dong_goi_khung_move(kh_pvt)
    assert len(frames) == kh_pvt.n_segments
    assert len(frames[0]) == 132
    orc = kiem_tra_pvt_q46_oracle_c(frames)
    assert orc["ok"] is True and orc["so_loi"] == 0

    ctl = DieuKhienSTM32(gia_lap=True, nguon_datn="v461")
    ctl.ket_noi_gia_lap()
    ctl.bat_dong_co(True)
    ctl.ve_home()
    log_p = tmp_path / "run_pvt_v461.jsonl"
    rep = ctl.gui_va_chay(kh_pvt, log_path=log_p)
    assert rep["ok"] is True and rep["kieu_lenh"] == "PVT_Q46"
    assert kh_pvt.info["bang_thong"]["queue_cap"] == 64

    log_data = doc_log_thuc_nghiem(log_p, nguon_datn="v461")
    assert log_data["nguon_datn"] == "v461"
    assert log_data["metrics"]["TCP_RMS_mm"] >= 0.0


def test_04_xuat_excel_v461(tmp_path: Path) -> None:
    qd, _ = tao_quy_dao_kem_hien_thi("HOA", 40.0, cfg={"phien_ban_xu_ly_anh": "V42.5", "nguon_datn": "v461"})
    out_xlsx = tmp_path / "HOA_v461.xlsx"
    res = xuat_quydao_ra_xlsx(
        qd,
        out_xlsx,
        che_do_lap_lich_cot_t="viet_nhanh_nhat",
        nguon_datn="v461",
    )
    assert res["ok"] is True
    assert res["cot_t_lap_lich"]["nguon_datn"] == "v461"
    assert res["cot_t_lap_lich"]["kieu_lenh"] == "PVT_Q46"
    assert res["max_xyz_mm"] <= 1e-6

    sub_res = xuat_bo_excel_theo_co_chu(
        out_dir=tmp_path / "bo_sub",
        co_chu_mm=60.0,
        phien_ban="V42.5",
        nguon_datn="v461",
        tokens=("A", "DAU_HOI", "Ả"),
        tao_zip=False,
        kiem_c6_day_du=True,
        che_do_lap_lich_cot_t="viet_nhanh_nhat",
    )
    assert sub_res["ok"] is True and sub_res["passed"] == 3


def test_05_app_mac_dinh_v461_va_luong_1_nut() -> None:
    import tkinter as tk
    from app import AppTichHop

    root = tk.Tk()
    root.withdraw()
    try:
        app = AppTichHop(root, raise_errors=True)
        assert app._selected_nguon_datn() == "v461"
        assert app._selected_plan_mode_code() == "viet_nhanh_nhat"
        assert "125/50" not in app.var_limits_hint.get()
        assert "4000 step/vòng" in app.var_limits_hint.get()
        assert "2000000" in tuple(app.cmb_baud["values"])
        app.var_chuoi.set("HOA")
        app.var_co_chu.set("40")
        kl = app.on_chay_kiem_tra_day_du()
        assert kl["ok"] is True
        assert app.ke_hoach is not None and app.ke_hoach.kieu_lenh == "PVT_Q46"
        assert app.ke_hoach.nguon_datn == "v461"
    finally:
        root.destroy()
