"""C36 (21/12/2026, Claude): nút 'Chạy bình thường / có LQR / có LQG' ở Tab 5 gửi đúng chế độ rồi gọi run_qd của bảng.
Không mở COM: firmware và bảng là đồ giả."""
from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests"))
from test_c29_du_lieu_robot import _FwGia, _tk_root  # noqa: E402
from tich_hop import bang_stm32_day_du as bsd, du_lieu_robot as D  # noqa: E402


class _AppBangGia:
    def __init__(self):
        self.raw_d2_points = [1, 2, 3]
        self.so_lan_chay = 0
        self.so_lan_stop = 0

    def _run_trajectory_command(self):
        self.so_lan_chay += 1

    def _stop_motion_command(self):
        self.so_lan_stop += 1


class _BangGia:
    def __init__(self, kenh):
        self.kenh, self.da_dong, self.chay, self.app = kenh, False, False, _AppBangGia()

    la_gon = bsd.BangStm32DayDu.la_gon
    so_diem = bsd.BangStm32DayDu.so_diem
    chay_quy_dao = bsd.BangStm32DayDu.chay_quy_dao
    dung = bsd.BangStm32DayDu.dung

    def dang_ket_noi(self):
        return True

    def dang_chay(self):
        return self.chay

    def dong(self):
        self.da_dong = True


def test_nut_chay_that(monkeypatch):
    root = _tk_root()
    import app as app_mod
    from app import AppTichHop
    try:
        ui = AppTichHop(root, raise_errors=True)
        fw = _FwGia()
        k = D.KenhLqg(fw.gui)
        fw.kenh = k
        ui.bang_stm32 = _BangGia(k)
        monkeypatch.setattr(app_mod.messagebox, "askyesno", lambda *a, **kw: True)
        assert ui.on_rt_chay(0)
        assert fw.nhan[-1] == (0x30, b"\x00\x00\x01") and ui.bang_stm32.app.so_lan_chay == 1
        for mode in (1, 3):
            assert ui.on_rt_chay(mode)
            assert fw.nhan[-1] == (0x30, bytes([mode, 1, 1]))       # vòng kín (bù thật) + dữ liệu 1 kHz
        assert ui.bang_stm32.app.so_lan_chay == 3
        # người dùng không xác nhận -> không gửi apply=1, không chạy
        monkeypatch.setattr(app_mod.messagebox, "askyesno", lambda *a, **kw: False)
        dat = lambda: [x for x in fw.nhan if x[0] == 0x30]          # C49: trước khi hỏi, tool chỉ ĐỌC trạng thái (0x31)
        n = len(dat())
        assert not ui.on_rt_chay(3)
        assert len(dat()) == n and ui.bang_stm32.app.so_lan_chay == 3
        # đang chạy -> từ chối
        monkeypatch.setattr(app_mod.messagebox, "askyesno", lambda *a, **kw: True)
        ui.bang_stm32.chay = True
        with pytest.raises(Exception):
            ui.on_rt_chay(1)
        ui.bang_stm32.chay = False
        # chưa có quỹ đạo -> từ chối
        ui.bang_stm32.app.raw_d2_points = []
        with pytest.raises(Exception):
            ui.on_rt_chay(0)
        assert ui.bang_stm32.app.so_lan_chay == 3
        ui.on_rt_stop()
        assert ui.bang_stm32.app.so_lan_stop == 1
    finally:
        root.destroy()
