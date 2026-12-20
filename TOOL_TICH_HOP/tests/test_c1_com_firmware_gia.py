"""C1 (Claude 19/12/2026) — kiểm đường COM THẬT của DieuKhienSTM32 bằng một firmware GIẢ trong bộ nhớ.

Không mở cổng COM nào: module `serial` được thay bằng lớp giả, lớp này trả lời giống firmware v461+LENH17:
  APP_VERSION_QUERY (12) -> APP_VERSION_REPLY (13, 461)
  ROBOT_CTRL_MODE (0x30) -> ACK
  ROBOT_CTRL_STATUS (0x31) -> khung 0x96 (86 B)
Kiểm:
  1. Kết nối COM -> nhật ký ghi phiên bản 461.
  2. Gửi 0x30 rồi đọc 0x31 -> đọc đúng mode/tick, Ảnh A, IWDG bật.
  3. Board im lặng -> lỗi báo "0 byte"; board sai baud -> lỗi báo "sai baud"; firmware cũ -> "không phải LENH17".
  4. Stream chạy robot qua COM thật bị CHẶN (tool chưa đọc ACK/STATUS).
"""
from __future__ import annotations

import sys
import types

import pytest

from tich_hop.dieu_khien import DieuKhienSTM32, KeHoachChay  # noqa: F401
from tich_hop.stm32_link import (
    CTRL_FLAG_IWDG_ENABLED,
    ROBOT_CTRL_MODE,
    ROBOT_CTRL_STATUS,
    ctrl_status_reply_v461_frame,
    protocol,
)


class _FirmwareGia:
    """Mô phỏng phía STM32 ở mức khung UART."""

    def __init__(self, kieu: str = "ok") -> None:
        self.kieu = kieu
        self.mode = 0
        self.tick = 100
        self.nhan: list[int] = []

    def tra_loi(self, data: bytes) -> bytes:
        out = bytearray()
        for kind, seq, payload in protocol.Decoder().feed(bytes(data), final=True):
            self.nhan.append(int(kind))
            if self.kieu == "im_lang":
                continue
            if self.kieu == "sai_baud":
                out += b"\x13\xff\x00\x7e" * 4
                continue
            if kind == 12:
                if self.kieu != "khong_tra_phien_ban":
                    out += protocol.frame(13, seq, (461).to_bytes(2, "little"))
            elif kind == ROBOT_CTRL_MODE:
                self.mode = payload[0]
                out += protocol.frame(int(protocol.ACK), seq, bytes([ROBOT_CTRL_MODE]))
            elif kind == ROBOT_CTRL_STATUS:
                if self.kieu == "firmware_cu":
                    out += protocol.frame(int(protocol.NACK), seq, bytes([ROBOT_CTRL_STATUS, 1]))
                else:
                    self.tick += 50
                    out += ctrl_status_reply_v461_frame(
                        self.mode, 0, self.tick, 44000, [0.0] * 6, [0] * 6, [0.0] * 6, seq,
                        ext86=True, flags=CTRL_FLAG_IWDG_ENABLED | 0x60,
                    )
        return bytes(out)


def _cai_serial_gia(monkeypatch: pytest.MonkeyPatch, fw: _FirmwareGia) -> dict:
    mo = {}

    class Serial:
        def __init__(self, port, baud, **kw):
            mo["port"], mo["baud"] = port, baud
            self._buf = bytearray()
            self.closed = False

        @property
        def in_waiting(self):
            return len(self._buf)

        def reset_input_buffer(self):
            self._buf.clear()

        def write(self, data):
            self._buf += fw.tra_loi(data)
            return len(data)

        def read(self, n):
            o = bytes(self._buf[: max(0, n)])
            del self._buf[: max(0, n)]
            return o

        def close(self):
            self.closed = True

    mod = types.ModuleType("serial")
    mod.Serial = Serial
    monkeypatch.setitem(sys.modules, "serial", mod)
    return mo


def _ctl_com(monkeypatch, kieu="ok"):
    fw = _FirmwareGia(kieu)
    mo = _cai_serial_gia(monkeypatch, fw)
    ctl = DieuKhienSTM32(gia_lap=False, nguon_datn="v461")
    ctl.ket_noi_com("COM10", 460800)
    return ctl, fw, mo


def test_01_ket_noi_hoi_phien_ban(monkeypatch):
    ctl, fw, mo = _ctl_com(monkeypatch)
    assert mo == {"port": "COM10", "baud": 460800}
    assert ctl.fw_app_version == 461
    assert any("phiên bản 461" in s for s in ctl.logs)
    assert fw.nhan[0] == 12


def test_02_gui_0x30_doc_0x31(monkeypatch):
    ctl, fw, _ = _ctl_com(monkeypatch)
    ctl.dat_che_do_dieu_khien_v461(2, 0)
    st1 = ctl.doc_trang_thai_lqg_v461()
    st2 = ctl.doc_trang_thai_lqg_v461()
    assert fw.mode == 2 and st1["mode"] == 2 and st1["apply"] == 0
    assert st2["tick"] > st1["tick"]
    assert st1["iwdg_enabled"] is True and st1["image_b"] is False
    assert ctl.fw_cho_phep_ap_dung is False
    with pytest.raises(ValueError):
        ctl.dat_che_do_dieu_khien_v461(2, 1)  # Ảnh A -> apply=1 bị chặn ở tool


@pytest.mark.parametrize(
    "kieu,mau",
    [("im_lang", "không nhận được byte nào"), ("sai_baud", "sai tốc độ baud"), ("firmware_cu", "không phải bản LENH17")],
)
def test_03_loi_duoc_chan_doan_ro(monkeypatch, kieu, mau):
    ctl, _, _ = _ctl_com(monkeypatch, kieu)
    with pytest.raises(RuntimeError) as ei:
        ctl.doc_trang_thai_lqg_v461()
    assert mau in str(ei.value)


def test_04_ket_noi_van_mo_khi_board_im_lang(monkeypatch):
    ctl, _, _ = _ctl_com(monkeypatch, "im_lang")
    assert ctl.connected is True and ctl.fw_app_version is None
    assert any("KHÔNG trả lời (0 byte)" in s for s in ctl.logs)


def test_05_stream_robot_that_bi_chan(monkeypatch):
    ctl, fw, _ = _ctl_com(monkeypatch)
    ctl.homed = True
    ctl.on = True

    class _KH:  # vượt qua _kiem_tra_dieu_kien_chay bằng cách gọi thẳng nhánh stream
        pass

    monkeypatch.setattr(ctl, "_kiem_tra_dieu_kien_chay", lambda *a, **k: None)
    import tich_hop.dieu_khien as dk

    monkeypatch.setattr(dk, "dong_goi_khung_move", lambda *a, **k: [protocol.frame(int(protocol.MOVE), 0, b"\x00" * 28)])
    kh = types.SimpleNamespace(kieu_lenh="MOVE", n_segments=1, dt_us_thuc_te=20000, bu_truoc=False, info={})
    n_truoc = len(fw.nhan)
    with pytest.raises(RuntimeError, match="đang bị khóa"):
        ctl.gui_va_chay(kh)
    assert len(fw.nhan) == n_truoc  # không gửi ARM / MOVE nào ra COM
