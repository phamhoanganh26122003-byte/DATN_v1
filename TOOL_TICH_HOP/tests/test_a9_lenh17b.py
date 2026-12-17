"""Kiểm thử LỆNH 17b: mô phỏng vòng kín giới hạn Ảnh B, giải mã 0x96 70/86 B, khóa/mở apply=1 GUI, 300 ms cuối & script 0x31."""
from __future__ import annotations

import builtins
import csv
import importlib
import io
import os
from pathlib import Path
import struct
import subprocess
import sys
import tkinter as tk
from unittest.mock import patch

os.environ.setdefault("MPLBACKEND", "Agg")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
sys.dont_write_bytecode = True

import numpy as np
import pytest

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.dieu_khien import (  # noqa: E402
    DieuKhienSTM32,
    dong_goi_khung_move,
    kiem_tra_quy_dao,
    tao_khung_dung_yen_pvt_q46,
)
from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402
from tich_hop.lqg.gains import (  # noqa: E402
    DEFAULT_LQG_V461_HEADER,
    DEFAULT_LQR_V461_HEADER,
    doc_he_so,
    doc_he_so_lqr,
)
from tich_hop.lqg.mo_phong import (  # noqa: E402
    ANH_B_CAP_BUOC_MS,
    mo_phong_3_che_do,
)
from tich_hop.nguon_dong_hoc import lay_thong_so_nguon  # noqa: E402
from tich_hop.stm32_link import (  # noqa: E402
    CTRL_FLAG_ALARM_STOP_ENABLED,
    CTRL_FLAG_CLOSED_LOOP_TRIPPED,
    CTRL_FLAG_COMMLOSS_DECEL_ACTIVE,
    CTRL_FLAG_COMMLOSS_DECEL_ENABLED,
    CTRL_FLAG_IMAGE_B,
    CTRL_FLAG_IWDG_ENABLED,
    CTRL_FLAG_RESIDUAL_COMP,
    ROBOT_CTRL_STATUS,
    ROBOT_CTRL_STATUS_LEN,
    ROBOT_CTRL_STATUS_LEN_V17,
    ROBOT_CTRL_STATUS_REPLY,
    ctrl_mode_v461_frame,
    ctrl_status_reply_v461_frame,
    ctrl_status_v461_frame,
    decode_ctrl_status_v461,
    decode_ctrl_status_v461_frame,
    encode_ctrl_status_v461_payload,
    protocol,
)


def _sample_traj_v461(dur_s: float = 1.8) -> tuple[np.ndarray, np.ndarray]:
    t = np.linspace(0.0, dur_s, int(round(dur_s * 100)) + 1)
    q0 = np.radians([0.0, 90.0, 0.0, 0.0, -90.0, 0.0])
    amp = np.array([0.07, 0.04, 0.03, 0.05, 0.04, 0.08], dtype=float)
    q = q0[None, :] + np.sin(2.0 * np.pi * 0.5 * t)[:, None] * amp[None, :]
    return q, t


def test_01_mo_phong_anh_b_mac_dinh_tat_va_python_c_parity() -> None:
    g = doc_he_so(DEFAULT_LQG_V461_HEADER)
    lg = doc_he_so_lqr(DEFAULT_LQR_V461_HEADER)
    q, t = _sample_traj_v461(1.5)
    dist = np.full(6, 0.002)

    r_off_c = mo_phong_3_che_do(q, t, gains=g, lqr_gains=lg, motor_disturb_rad=dist, use_c_fast=True, model="v461")
    r_off_p = mo_phong_3_che_do(q, t, gains=g, lqr_gains=lg, motor_disturb_rad=dist, use_c_fast=False, model="v461")
    assert r_off_c["LQG"]["meta"]["gioi_han_anh_b"] is False
    assert "so_lan_tu_ngat" not in r_off_c["LQG"]["metrics"]
    for m in ("KHONG", "LQR", "LQG"):
        assert abs(r_off_c[m]["metrics"]["TCP_RMS_mm"] - r_off_p[m]["metrics"]["TCP_RMS_mm"]) <= 1e-6

    rc = mo_phong_3_che_do(
        q, t, gains=g, lqr_gains=lg, motor_disturb_rad=dist, luu_lich_su=True, use_c_fast=True, model="v461", gioi_han_anh_b=True
    )
    rp = mo_phong_3_che_do(
        q, t, gains=g, lqr_gains=lg, motor_disturb_rad=dist, luu_lich_su=True, use_c_fast=False, model="v461", gioi_han_anh_b=True
    )
    rc_fast = mo_phong_3_che_do(
        q, t, gains=g, lqr_gains=lg, motor_disturb_rad=dist, luu_lich_su=False, use_c_fast=True, model="v461", gioi_han_anh_b=True
    )
    for m in ("KHONG", "LQR", "LQG"):
        mc, mp, mf = rc[m]["metrics"], rp[m]["metrics"], rc_fast[m]["metrics"]
        assert rc[m]["meta"]["c_fast_used"] is True
        assert abs(mc["TCP_RMS_mm"] - mp["TCP_RMS_mm"]) <= 1e-5
        assert abs(mc["TCP_RMS_mm"] - mf["TCP_RMS_mm"]) <= 1e-9
        assert mc["inj_cuoi"] == mp["inj_cuoi"] == mf["inj_cuoi"]
        assert mc["so_lan_tu_ngat"] == mp["so_lan_tu_ngat"] == mf["so_lan_tu_ngat"]
        assert abs(mc["pct_bi_kep_cap"] - mp["pct_bi_kep_cap"]) <= 1e-9
        assert np.allclose(mc["v_motor_max_rps"], mp["v_motor_max_rps"], atol=1e-9)


def test_02_mo_phong_anh_b_cap_dwell_va_tu_ngat() -> None:
    g = doc_he_so(DEFAULT_LQG_V461_HEADER)
    lg = doc_he_so_lqr(DEFAULT_LQR_V461_HEADER)
    q, t = _sample_traj_v461(1.5)

    r_ok = mo_phong_3_che_do(
        q, t, gains=g, lqr_gains=lg, motor_disturb_rad=np.full(6, 0.002), luu_lich_su=True, use_c_fast=True, model="v461", gioi_han_anh_b=True
    )
    holds = r_ok["LQG"]["xung_bu"]
    diffs = np.abs(np.diff(holds, axis=0))
    for j, cap_j in enumerate(ANH_B_CAP_BUOC_MS):
        assert int(np.max(diffs[:, j])) <= cap_j
    assert r_ok["LQG"]["metrics"]["so_lan_tu_ngat"] == 0
    assert r_ok["LQG"]["metrics"]["inj_cuoi_abs_max"] == 0
    assert r_ok["LQG"]["metrics"]["chu_ky_gioi_han"] is False
    assert r_ok["LQG"]["metrics"]["v_motor_ratio_safe_max"] <= 1.15

    # Nhiễu rất lớn -> tự ngắt, u_kf dừng giả định apply=1 và kéo inj về 0
    r_trip = mo_phong_3_che_do(
        q, t, gains=g, lqr_gains=lg, motor_disturb_rad=np.full(6, 0.25), luu_lich_su=False, use_c_fast=True, model="v461", gioi_han_anh_b=True
    )
    assert r_trip["LQR"]["metrics"]["so_lan_tu_ngat"] == 1
    assert r_trip["LQG"]["metrics"]["so_lan_tu_ngat"] == 1
    assert r_trip["LQG"]["metrics"]["inj_cuoi_abs_max"] == 0


def test_03_giai_ma_0x96_70b_va_86b() -> None:
    u_in = [0.001, -0.002, 0.003, 0.0, -0.004, 0.0005]
    hold_in = [10, -20, 5, 0, 3, -1]
    eq_in = [-0.001, 0.0002, -0.0005, 0.0001, 0.0, 0.0008]

    p70 = encode_ctrl_status_v461_payload(2, 0, 100, 5500, u_in, hold_in, eq_in)
    assert len(p70) == ROBOT_CTRL_STATUS_LEN == 70
    d70 = decode_ctrl_status_v461(p70)
    assert d70["payload_len"] == 70
    assert d70["has_safety_ext"] is False
    assert d70["image_b"] is False
    assert d70["max_us"] == pytest.approx(10.0)

    flags_b = (
        CTRL_FLAG_COMMLOSS_DECEL_ACTIVE
        | CTRL_FLAG_CLOSED_LOOP_TRIPPED
        | CTRL_FLAG_RESIDUAL_COMP
        | CTRL_FLAG_IWDG_ENABLED
        | CTRL_FLAG_IMAGE_B
        | CTRL_FLAG_ALARM_STOP_ENABLED
        | CTRL_FLAG_COMMLOSS_DECEL_ENABLED
    )
    taken_in = [4, -7, 12, -3, 1, 0]
    w86 = ctrl_status_reply_v461_frame(
        2, 1, 999, 44000, u_in, hold_in, eq_in,
        seq=9,
        alarm_trip_mask=0x15,
        flags=flags_b,
        bu_da_phat=taken_in,
        commloss_events=3,
        ext86=True,
    )
    assert len(w86) == ROBOT_CTRL_STATUS_LEN_V17 + 8 == 94
    d86 = decode_ctrl_status_v461_frame(w86)
    assert d86["payload_len"] == 86
    assert d86["has_safety_ext"] is True
    assert d86["apply"] == 1
    assert d86["max_us"] == pytest.approx(80.0)
    assert d86["alarm_trip_mask"] == 0x15
    assert d86["flags"] == flags_b
    assert d86["bu_da_phat"] == taken_in
    assert d86["commloss_events"] == 3
    assert d86["commloss_decel_active"] is True
    assert d86["closed_loop_tripped"] is True
    assert d86["residual_comp"] is True
    assert d86["iwdg_enabled"] is True
    assert d86["image_b"] is True
    assert d86["alarm_stop_enabled"] is True
    assert d86["commloss_decel_enabled"] is True

    for bad_len in (69, 71, 85, 87):
        with pytest.raises(ValueError):
            decode_ctrl_status_v461(b"\x00" * bad_len)


def test_04_gui_tab3_mo_khoa_apply1_chi_khi_anh_b_va_xac_nhan() -> None:
    from app import AppTichHop

    root = tk.Tk()
    root.withdraw()
    try:
        ui = AppTichHop(root, raise_errors=False)
        assert str(ui.rb_ctrl_ap_dung_1.cget("state")) == "disabled"
        assert ui.var_ctrl_ap_dung.get() == 0

        # Ảnh A (mặc định giả lập): đọc 0x96 -> vẫn khóa apply=1
        ui._gia_lap_anh_b = False
        st_a = ui.on_doc_trang_thai_lqg()
        assert st_a is not None
        assert st_a["image_b"] is False
        assert str(ui.rb_ctrl_ap_dung_1.cget("state")) == "disabled"
        assert "Ảnh A" in ui.var_lqg_safety_status.get()

        # Thử ép apply=1 ở Ảnh A -> phải bị chặn cứng
        ui.var_ctrl_mode.set(2)
        ui.var_ctrl_ap_dung.set(1)
        with patch("app.messagebox.showerror") as m_err:
            assert ui.on_gui_ctrl_mode() is None
            assert m_err.call_count == 1
        assert ui.var_ctrl_ap_dung.get() == 0

        # Firmware báo Ảnh B -> mở khóa nút, hiển thị đủ thông số an toàn, vẫn cần hộp thoại xác nhận
        ui._gia_lap_anh_b = True
        st_b = ui.on_doc_trang_thai_lqg()
        assert st_b is not None
        assert st_b["image_b"] is True
        assert str(ui.rb_ctrl_ap_dung_1.cget("state")) == "normal"
        safety_txt = ui.var_lqg_safety_status.get()
        assert all(tok in safety_txt for tok in ("ALARM=0x00", "IWDG=BẬT", "Giảm tốc mất LL=BẬT", "Ảnh B", "Tự ngắt=KHÔNG", "Dư bù=0", "Mất LL=0"))

        # Người dùng bấm Cancel trong hộp thoại -> không gửi khung, reset apply=0
        ui.var_ctrl_mode.set(2)
        ui.var_ctrl_ap_dung.set(1)
        n_before = ui.ctl.sent_frame_count
        with patch("app.messagebox.askyesno", return_value=False) as m_ask:
            assert ui.on_gui_ctrl_mode() is None
            assert m_ask.call_count == 1
        assert ui.var_ctrl_ap_dung.get() == 0
        assert ui.ctl.sent_frame_count == n_before

        # Người dùng đồng ý -> gửi 0x30 [2, 1]
        ui.var_ctrl_mode.set(2)
        ui.var_ctrl_ap_dung.set(1)
        with patch("app.messagebox.askyesno", return_value=True) as m_ask:
            fr = ui.on_gui_ctrl_mode()
            assert m_ask.call_count == 1
        assert fr is not None
        assert protocol.Decoder().feed(fr, final=True)[0][2] == b"\x02\x01"
        assert ui.ctl.ctrl_ap_dung == 1

        # Ngắt kết nối -> tự khóa lại apply=1
        ui.on_ngat_ket_noi()
        assert str(ui.rb_ctrl_ap_dung_1.cget("state")) == "disabled"
        assert ui.var_ctrl_ap_dung.get() == 0
        assert ui.ctl.ctrl_ap_dung == 0
    finally:
        root.destroy()


def test_05_them_doan_dung_yen_300ms_khi_apply1(tmp_path: Path) -> None:
    spec = lay_thong_so_nguon("v461")
    qd = tao_quy_dao("A", co_chu_mm=40.0, vi_tri_giay=spec.default_paper_center_xyz, cfg={"phien_ban_xu_ly_anh": "V42.5"})
    kh = kiem_tra_quy_dao(qd, che_do_lap_lich="em_hon", bu_truoc=False)
    assert kh.ok and kh.kieu_lenh == "PVT_Q46"

    dwell_frames = tao_khung_dung_yen_pvt_q46("v461", 300, start_seq=0)
    assert len(dwell_frames) == 5  # 5 x 24000 slots = 300 ms
    total_slots = 0
    for df in dwell_frames:
        kind, _sq, pay = protocol.Decoder().feed(df, final=True)[0]
        assert kind == 0x2A and len(pay) == 124
        dt_slots = struct.unpack_from("<H", pay, 0)[0]
        dp = struct.unpack_from("<6h", pay, 4)
        assert dt_slots == 24000 and dp == (0, 0, 0, 0, 0, 0)
        total_slots += dt_slots
    assert total_slots == 120000

    ctl = DieuKhienSTM32(gia_lap=True, nguon_datn="v461")
    ctl.ket_noi_gia_lap()
    ctl.bat_dong_co(True)
    ctl.ve_home()

    # apply=0 -> không thêm đoạn đứng yên
    ctl.dat_che_do_dieu_khien_v461(2, 0)
    r0 = ctl.gui_va_chay(kh, log_path=tmp_path / "run_apply0.jsonl")
    assert r0["dwell_cuoi_ms"] == 0
    assert r0["n_dwell_frames"] == 0
    assert r0["n_move_frames"] == kh.n_segments

    # apply=1 (khi Ảnh B) -> tự động nối 5 khung đứng yên 300 ms ở cuối
    ctl.ve_home()
    ctl.doc_trang_thai_lqg_v461(gia_lap_anh_b=True)
    ctl.dat_che_do_dieu_khien_v461(2, 1)
    r1 = ctl.gui_va_chay(kh, log_path=tmp_path / "run_apply1.jsonl")
    assert r1["dwell_cuoi_ms"] == 300
    assert r1["n_dwell_frames"] == 5
    assert r1["n_move_frames"] == kh.n_segments + 5


def test_06_script_doc_trang_thai_lqg_mock_va_khong_mo_com(tmp_path: Path) -> None:
    # Không truyền --cong phải thoát khác 0
    proc = subprocess.run(
        [sys.executable, str(TOOL_ROOT / "scripts" / "doc_trang_thai_lqg.py")],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode != 0

    import scripts.doc_trang_thai_lqg as poller  # noqa: E402

    importlib.reload(poller)

    class _MockSerial:
        def __init__(self, replies: list[bytes]) -> None:
            self._replies = list(replies)
            self._buf = bytearray()
            self.writes: list[bytes] = []

        @property
        def in_waiting(self) -> int:
            return len(self._buf)

        def write(self, data: bytes) -> int:
            self.writes.append(data)
            kind, seq, _ = protocol.Decoder().feed(data, final=True)[0]
            assert kind == ROBOT_CTRL_STATUS
            if self._replies:
                self._buf.extend(self._replies.pop(0))
            return len(data)

        def read(self, n: int) -> bytes:
            out = bytes(self._buf[:n])
            del self._buf[:n]
            return out

    u = [0.001, -0.001, 0.0, 0.0, 0.0, 0.0]
    h = [1, -1, 0, 0, 0, 0]
    eq = [0.0002] * 6

    # Trường hợp ĐẠT: 44000 cycles / 550 = 80.0 us <= 100 us
    f_ok = ctrl_status_reply_v461_frame(2, 1, 10, 44000, u, h, eq, ext86=True, flags=CTRL_FLAG_IMAGE_B | CTRL_FLAG_IWDG_ENABLED)
    csv_ok = tmp_path / "ok.csv"
    res_ok = poller.poll_trang_thai_lqg_tren_kenh(_MockSerial([f_ok, f_ok]), csv_ok, so_mau=2, sleep_fn=lambda _: None)
    assert res_ok["ok"] is True
    assert res_ok["verdict"] == "ĐẠT"
    assert res_ok["max_us_peak"] == pytest.approx(80.0)
    with csv_ok.open("r", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 2 and rows[0]["dat_100us"] == "1"

    # Trường hợp KHÔNG ĐẠT: 60500 cycles / 550 = 110.0 us > 100 us
    f_bad = ctrl_status_reply_v461_frame(2, 1, 11, 60500, u, h, eq, ext86=True, flags=CTRL_FLAG_IMAGE_B)
    csv_bad = tmp_path / "bad.csv"
    res_bad = poller.poll_trang_thai_lqg_tren_kenh(_MockSerial([f_bad]), csv_bad, so_mau=1, sleep_fn=lambda _: None)
    assert res_bad["ok"] is False
    assert res_bad["verdict"] == "KHÔNG ĐẠT"
    assert res_bad["max_us_peak"] == pytest.approx(110.0)
