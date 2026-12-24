"""C51 (23/12): tool mở được giao diện gọn mới nhất `realtime_gon.py` (nạp tại chỗ), LQR/LQG chạy qua nó. STM32 là đồ giả, không mở COM."""
import os
import struct
import sys
import threading
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests"))
from test_c29_du_lieu_robot import _tk_root  # noqa: E402
from tich_hop import bang_stm32_day_du as bsd, du_lieu_robot as D  # noqa: E402

GON = Path(os.environ.get("GIAO_DIEN_GON") or bsd.GIAO_DIEN_GON_MAY)


class _Stm32Gia:
    """Cổng COM giả: trả ACK mọi lệnh, gửi STATUS 100 Hz, giữ cờ ON / gốc / phanh / driver."""

    def __init__(self, port=None, baudrate=0, **_):
        self.port, self.baudrate, self.is_open, self.dtr, self.rts = port, baudrate, True, False, False
        self.vao, self.ra, self.khoa, self.nhan = bytearray(), bytearray(), threading.Lock(), []
        self.co, self.phanh, self.drv, self.buoc, self.t, self.t_xung = 0, 0, 0, (0,) * 6, 0.0, 0.0

    def write(self, b):
        with self.khoa:
            self.vao += b
            while len(self.vao) >= 8:
                n = struct.unpack_from("<H", self.vao, 4)[0]
                if len(self.vao) < 8 + n:
                    break
                kind, seq, p = self.vao[2], self.vao[3], bytes(self.vao[6:6 + n])
                del self.vao[:8 + n]
                self._xu_ly(kind, seq, p)
        return len(b)

    def _xu_ly(self, kind, seq, p):
        if kind != 1:
            self.nhan.append((kind, p))
        if kind == 12:
            self.ra += D.dong_khung(13, seq, struct.pack("<H", 461)); return
        if kind == 0x31:
            from tich_hop.stm32_link import encode_ctrl_status_v461_payload
            self.ra += D.dong_khung(0x96, seq, encode_ctrl_status_v461_payload(3, 0, 100, 5000, [0.0] * 6, [0] * 6, [0.0] * 6, flags=0x10, ext86=True)); return
        if kind == 2:
            self.co = (self.co & ~1) | (p[0] & 1)
        elif kind == 3:
            self.buoc, self.co = struct.unpack("<6i", p), self.co | 2
        elif kind == 11:
            self.drv = p[0]
        elif kind == self.BRAKE:
            self.phanh = p[0]
        elif kind in (0x26, 0x29, 0x2A):
            self.t_xung = time.monotonic()
        self.ra += D.dong_khung(7, seq)

    @property
    def in_waiting(self):
        return len(self.ra)

    def read(self, n=1):
        time.sleep(0.002)
        with self.khoa:
            now = time.monotonic()
            if now - self.t > 0.01:
                self.t = now
                q = (0x8000 if self.phanh else 0) | ((self.drv & 7) << 5) | ((self.drv & 0x38) << 8)
                co = self.co | (8 if now - self.t_xung < 0.05 else 0)
                self.ra += D.dong_khung(6, 0, struct.pack("<IBB6i6iHB", int(now * 1e3) & 0xFFFFFFFF, co, 0, *([0] * 6), *self.buoc, q, 10))
            r = bytes(self.ra[:n]); del self.ra[:n]
        return r

    def close(self):
        self.is_open = False


def _doi(root, dk, s=8.0):
    het = time.monotonic() + s
    while not dk():
        root.update(); time.sleep(0.005)
        assert time.monotonic() < het, "quá hạn"


@pytest.mark.skipif(not GON.is_file(), reason="không có DATN_code_goc trên máy này")
def test_giao_dien_gon_chay_lqg_qua_bang(tmp_path, monkeypatch):
    root = _tk_root()
    monkeypatch.setattr(bsd, "THU_MUC_TAM", tmp_path)
    monkeypatch.setenv(bsd.ENV_REALTIME, str(GON))
    import app as app_mod
    from tich_hop import ghep_chu
    truoc = {p: p.stat().st_mtime_ns for p in GON.parent.rglob("*")}
    loi = []
    monkeypatch.setattr(app_mod.messagebox, "askyesno", lambda *a, **k: True)
    monkeypatch.setattr(root._root(), "report_callback_exception", lambda *a: loi.append(a), raising=False)
    try:
        ui = app_mod.AppTichHop(root, raise_errors=True)
        ui.quy_dao = ghep_chu.tao_quy_dao("I", 40.0)
        b = ui.on_mo_bang_stm32()
        assert b.la_gon() and b.nguon.cho_phep_com and b.kenh is not None
        goi = []                                                               # C52: nút nạp của bảng gọi việc nạp LQR/LQG mới nhất
        monkeypatch.setattr(ui, "on_nap", lambda: goi.append(1))
        b._doi_nut_nap(ui.on_nap)
        b.app.btn_flash_fw.invoke()
        _doi(root, lambda: goi == [1])
        assert not b.app._flash_in_progress and "LQR" in b.app.flash_fw_btn_var.get()
        may = []
        b.app.link._serial_factory = lambda **k: may.append(_Stm32Gia(**k)) or may[-1]
        _Stm32Gia.BRAKE = b.mod.BRAKE
        res = ui.on_dua_quy_dao_sang_bang()
        assert res["so_diem_bang"] > 10 and b.app.pvt_segments
        b.app.port_var.set("COM_GIA")
        assert b.app.connect(query_disconnect_pose=False) and b.dang_ket_noi()
        _doi(root, lambda: b.app.firmware_version == 10)
        with pytest.raises(RuntimeError, match="PHANH|Phanh"):                # chưa nhả phanh: bảng chặn, tool báo đúng lý do
            ui.on_rt_chay(0)
        assert b.app.toggle_brake(); _doi(root, lambda: b.app.brake_pending is None)
        assert b.app.toggle_on(); _doi(root, lambda: b.app.on_pending is None and b.app.on)
        assert b.dat_lai_goc([0, 90, 0, 0, -90, 0]); _doi(root, lambda: b.app.homed)
        may[0].nhan.clear()
        assert ui.on_rt_chay(3)
        assert (0x30, b"\x03\x01\x01") in may[0].nhan                         # LQG, bù thật, dữ liệu 1 kHz
        _doi(root, lambda: any(k in (0x26, 0x29, 0x2A) for k, _ in may[0].nhan))
        assert b.dang_chay() and not b.dang_chay_tay()
        ui.on_rt_stop()
        assert any(k == b.mod.STOP for k, _ in may[0].nhan)
        n = sum(k in (0x26, 0x29, 0x2A) for k, _ in may[0].nhan)
        _doi(root, lambda: not b.dang_chay())
        assert sum(k in (0x26, 0x29, 0x2A) for k, _ in may[0].nhan) == n        # sau STOP không gửi thêm đoạn nào
        b.dong()
        assert not may[0].is_open and not loi, loi
        assert {p: p.stat().st_mtime_ns for p in GON.parent.rglob("*")} == truoc   # không ghi gì vào DATN_code_goc
    finally:
        root.destroy()


def test_tu_dung_giao_dien_datn_code_goc(tmp_path, monkeypatch):
    """C54: có DATN_code_goc cạnh repo thì dùng luôn, không phải chọn; file lạ thì khóa COM."""
    f = tmp_path / "realtime_gon.py"; f.write_text("", "utf-8")
    monkeypatch.delenv(bsd.ENV_REALTIME, raising=False)
    monkeypatch.setattr(bsd, "GIAO_DIEN_GON_MAY", f)
    n = bsd.tim_realtime()
    assert n.path == f and n.nguon_chon == "goc" and not n.cho_phep_com
    monkeypatch.setattr(bsd, "GIAO_DIEN_GON_MAY", tmp_path / "khong_co.py")
    assert bsd.tim_realtime().nguon_chon != "goc"
