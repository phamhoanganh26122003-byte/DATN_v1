"""Kiểm thử LỆNH 15b: giao thức 0x30/0x31/0x96 trên host, GUI chỉ quan sát, chặn apply=1 và so khớp C host."""
from __future__ import annotations

import os
from pathlib import Path
import shutil
import subprocess
import sys
import tkinter as tk
from unittest.mock import patch

os.environ.setdefault("MPLBACKEND", "Agg")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
sys.dont_write_bytecode = True

import pytest

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.dieu_khien import DieuKhienSTM32  # noqa: E402
from tich_hop.stm32_link import (  # noqa: E402
    ROBOT_CTRL_MODE,
    ROBOT_CTRL_STATUS,
    ROBOT_CTRL_STATUS_LEN,
    ROBOT_CTRL_STATUS_REPLY,
    TelemetryDecoder,
    ctrl_mode_v461_frame,
    ctrl_status_reply_v461_frame,
    ctrl_status_v461_frame,
    decode_ctrl_status_v461,
    decode_ctrl_status_v461_frame,
    encode_ctrl_status_v461_payload,
    protocol,
)


def _tim_gcc_host() -> Path | None:
    for cand in ("gcc", "x86_64-w64-mingw32-gcc"):
        p = shutil.which(cand)
        if p:
            return Path(p)
    for root in (Path(r"C:\msys64"), Path(r"C:\mingw64"), Path(r"C:\ST")):
        if root.exists():
            hits = sorted(root.rglob("*gcc*.exe"))
            for hit in hits:
                if "arm-none-eabi" not in hit.name.lower():
                    return hit
    return None


def test_01_dong_goi_lenh_0x30_va_0x31() -> None:
    for seq, mode in enumerate((0, 1, 2), start=5):
        raw = ctrl_mode_v461_frame(mode=mode, ap_dung=0, seq=seq)
        decoded = protocol.Decoder().feed(raw, final=True)
        assert len(decoded) == 1
        kind, got_seq, payload = decoded[0]
        assert kind == ROBOT_CTRL_MODE == 0x30
        assert got_seq == seq
        assert payload == bytes([mode, 0])

    with pytest.raises(ValueError):
        ctrl_mode_v461_frame(mode=2, ap_dung=1)
    with pytest.raises(ValueError):
        ctrl_mode_v461_frame(mode=3, ap_dung=0)

    req = ctrl_status_v461_frame(seq=17)
    assert len(req) == 8
    dec_req = protocol.Decoder().feed(req, final=True)
    assert dec_req == [(ROBOT_CTRL_STATUS, 17, b"")]


def test_02_giai_ma_khu_hoi_khung_0x96_70_byte() -> None:
    u_in = [0.00125, -0.0045, 0.012, 0.0, -0.00875, 0.0005]
    hold_in = [15, -32, 40000, -40000, 0, -7]  # kẹp biên int16 -> 32767 / -32768
    eq_in = [-0.0021, 0.0003, -0.0011, 0.0004, 0.0, 0.0019]

    payload = encode_ctrl_status_v461_payload(
        mode=2,
        ap_dung=0,
        tick=123456,
        max_cycles=487,
        u=u_in,
        hold=hold_in,
        e_q=eq_in,
    )
    assert len(payload) == ROBOT_CTRL_STATUS_LEN == 70

    dec_pay = decode_ctrl_status_v461(payload)
    assert dec_pay["type"] == ROBOT_CTRL_STATUS_REPLY == 0x96
    assert dec_pay["mode"] == 2
    assert dec_pay["mode_name"] == "LQG"
    assert dec_pay["apply"] == 0
    assert dec_pay["tick"] == 123456
    assert dec_pay["max_cycles"] == 487
    assert dec_pay["hold"] == [15, -32, 32767, -32768, 0, -7]
    assert dec_pay["u"] == pytest.approx(u_in, rel=0.0, abs=1e-6)
    assert dec_pay["e_q"] == pytest.approx(eq_in, rel=0.0, abs=1e-6)

    wire = ctrl_status_reply_v461_frame(2, 0, 123456, 487, u_in, hold_in, eq_in, seq=42)
    assert len(wire) == 78
    dec_wire = decode_ctrl_status_v461_frame(wire)
    assert dec_wire["wire_seq"] == 42
    assert dec_wire["tick"] == 123456
    assert dec_wire["hold"] == [15, -32, 32767, -32768, 0, -7]

    # Kiểm giải mã phân mảnh qua TelemetryDecoder
    td = TelemetryDecoder()
    assert td.feed(wire[:19]) == []
    items = td.feed(wire[19:])
    assert len(items) == 1
    assert items[0]["type"] == 0x96
    assert items[0]["max_cycles"] == 487

    # Kiểm báo lỗi với khung hỏng CRC / sai độ dài / mode-apply không hợp lệ
    bad_crc = bytearray(wire)
    bad_crc[-1] ^= 0x01
    with pytest.raises(ValueError):
        decode_ctrl_status_v461_frame(bytes(bad_crc))
    with pytest.raises(ValueError):
        decode_ctrl_status_v461(payload[:-1])
    bad_mode = bytearray(payload)
    bad_mode[0] = 3
    with pytest.raises(ValueError):
        decode_ctrl_status_v461(bytes(bad_mode))
    bad_apply = bytearray(payload)
    bad_apply[1] = 2
    with pytest.raises(ValueError):
        decode_ctrl_status_v461(bytes(bad_apply))


def test_03_dieu_khien_v461_gia_lap_khong_com() -> None:
    ctl = DieuKhienSTM32(gia_lap=True, nguon_datn="v461")
    ctl.ket_noi_gia_lap()

    with pytest.raises(ValueError):
        ctl.dat_che_do_dieu_khien_v461(2, 1)

    f_mode = ctl.dat_che_do_dieu_khien_v461(2, 0)
    assert protocol.Decoder().feed(f_mode, final=True)[0][0] == 0x30
    assert ctl.ctrl_mode == 2
    assert ctl.ctrl_ap_dung == 0

    ctl.running = True
    with pytest.raises(RuntimeError):
        ctl.dat_che_do_dieu_khien_v461(1, 0)
    ctl.running = False

    st = ctl.doc_trang_thai_lqg_v461()
    assert st["type"] == 0x96
    assert st["gia_lap"] is True
    assert st["mode"] == 2
    assert st["apply"] == 0
    assert st["tick"] == 20
    assert len(st["u"]) == 6
    assert len(st["hold"]) == 6
    assert len(st["e_q"]) == 6
    assert any(abs(v) > 0.0 for v in st["u"])
    assert protocol.Decoder().feed(bytes.fromhex(st["req_frame_hex"]), final=True)[0][0] == 0x31
    assert decode_ctrl_status_v461_frame(bytes.fromhex(st["reply_frame_hex"]))["mode"] == 2


def test_04_gui_chan_apply1_nhan_chi_quan_sat_va_nut_doc_trang_thai() -> None:
    from app import AppTichHop

    root = tk.Tk()
    root.withdraw()
    try:
        ui = AppTichHop(root, raise_errors=False)
        assert ui.lbl_fw_lenh15_mode.cget("text") == "Firmware v461+LENH15: chỉ quan sát"
        assert ui.btn_doc_trang_thai_lqg.cget("text") == "Đọc trạng thái LQG"
        assert str(ui.rb_ctrl_ap_dung_1.cget("state")) == "disabled"

        # Ép var_ctrl_ap_dung=1 -> GUI chặn cứng ở cả raise_errors=False và True
        n_before = ui.ctl.sent_frame_count
        ui.var_ctrl_mode.set(2)
        ui.var_ctrl_ap_dung.set(1)
        with patch("app.messagebox.showerror") as m_err:
            res_block = ui.on_gui_ctrl_mode()
            assert res_block is None
            assert m_err.call_count == 1
        assert ui.var_ctrl_ap_dung.get() == 0
        assert ui.ctl.ctrl_ap_dung == 0
        assert ui.ctl.sent_frame_count == n_before

        ui._raise_errors = True
        ui.var_ctrl_ap_dung.set(1)
        with pytest.raises(ValueError):
            ui.on_gui_ctrl_mode()
        assert ui.var_ctrl_ap_dung.get() == 0
        ui._raise_errors = False

        # Chọn mode 2 (LQG) + apply=0 -> gửi 0x30 [2, 0] và đọc trạng thái 0x31/0x96 giả lập
        ui.var_ctrl_mode.set(2)
        ui.var_ctrl_ap_dung.set(0)
        f_ok = ui.on_gui_ctrl_mode()
        assert f_ok is not None
        assert protocol.Decoder().feed(f_ok, final=True)[0][0] == 0x30
        assert protocol.Decoder().feed(f_ok, final=True)[0][2] == b"\x02\x00"

        st = ui.on_doc_trang_thai_lqg()
        assert st is not None
        assert st["type"] == 0x96
        assert st["gia_lap"] is True
        assert st["mode"] == 2
        assert st["apply"] == 0
        assert len(st["u"]) == 6 and len(st["hold"]) == 6 and len(st["e_q"]) == 6
        assert "0x96 [GIẢ LẬP]" in ui.var_lqg_fw_status.get()
        assert "LQG" in ui.var_lqg_fw_status.get()
    finally:
        root.destroy()


def test_05_so_khop_python_c_host_windows() -> None:
    gcc_path = _tim_gcc_host()
    if gcc_path is None:
        pytest.skip("bỏ qua: không tìm thấy gcc của MSYS hoặc STM32CubeIDE trên Windows")
    host_dir = TOOL_ROOT / "firmware_v461_lqg" / "host_test"
    inc_dir = TOOL_ROOT / "firmware_v461_lqg" / "Core" / "Inc"
    exe_path = host_dir / "ctrl_host.exe"
    subprocess.run(
        [
            str(gcc_path),
            "-O2",
            "-ffp-contract=off",
            f"-I{inc_dir}",
            str(host_dir / "ctrl_host.c"),
            "-lm",
            "-o",
            str(exe_path),
        ],
        check=True,
    )
    proc = subprocess.run(
        [sys.executable, str(host_dir / "so_khop_python.py"), str(TOOL_ROOT)],
        capture_output=True,
        text=True,
        check=True,
    )
    assert "OK" in proc.stdout
