"""C39 (23/12): tool vẫn tự ghi sau khi bảng realtime.py bấm Kết nối; đồ thị rung cho một lần chạy bất kỳ."""
import sys
import time
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "tests")]
from tich_hop import du_lieu_robot as D  # noqa: E402
from tich_hop.bang_stm32_day_du import REALTIME_V461_KEM  # noqa: E402


def _root():
    from test_c29_du_lieu_robot import _tk_root
    return _tk_root()


@pytest.mark.skipif(not REALTIME_V461_KEM.is_file(), reason="không có realtime.py v461 đi kèm")
def test_ket_noi_khong_huy_vong_tu_ghi_cua_tool(monkeypatch):
    root = _root()
    from app import AppTichHop
    import tich_hop.bang_stm32_day_du as B
    monkeypatch.setattr(B, "tim_realtime", lambda uu_tien=None: B.NguonRealtime(REALTIME_V461_KEM, "v461", "test", True, "", []))
    try:
        ui = AppTichHop(root, raise_errors=True)
        b = ui.on_mo_bang_stm32()
        rieng = b.win.after(60000, lambda: None)
        b.app._cancel_all_pending_callbacks()                     # việc đầu tiên khi bấm Kết nối
        b.app._cancel_all_after_batch()
        con = {str(x) for x in root.tk.call("after", "info")}
        assert {ui._hen_ma["rt_tick"], ui._hen_ma["nap_bom"]} <= con
        assert str(rieng) not in con                              # hẹn giờ của chính bảng vẫn hủy được
        ui.on_dong_bang_stm32()
        assert {ui._hen_ma["rt_tick"], ui._hen_ma["nap_bom"]} <= {str(x) for x in root.tk.call("after", "info")}
    finally:
        root.destroy()


def _khung(k, i0, n, bien_do, co, mode=0):
    t = np.arange(i0 * 7, (i0 + n) * 7) / 1000.0
    e = np.zeros((len(t), 6))
    e[:, 0] = np.round(bien_do * np.sin(2 * np.pi * 16 * t))
    for i in range(n):
        k._nhan(0x97, i & 0xFF, D.dong_goi_0x97((i0 + i) * 7, mode, 0, e[i * 7:(i + 1) * 7], co=co, ma=k.ma_tool["ma"] or 0))


def test_chay_tay_mot_khau_xem_duoc_do_thi(tmp_path, monkeypatch):
    from test_c29_du_lieu_robot import _BangGia, _FwGia
    root = _root()
    from app import AppTichHop
    try:
        monkeypatch.setattr(D, "THU_MUC_LOG", tmp_path)
        ui = AppTichHop(root, raise_errors=True)
        fw = _FwGia()
        k = fw.kenh = D.KenhLqg(fw.gui)
        ui.bang_stm32 = b = _BangGia(k)
        b.dang_chay_tay = lambda: True
        ui._rt_tick()
        ui._rt_noi_tu -= 5.0
        ui._rt_tick()                                             # tự gửi KHÔNG bù để có dữ liệu 1 kHz
        assert fw.nhan[-1][1][:2] == bytes([0, 0]) and ui._rt_mode_da_gui == 0
        _khung(k, 0, 40, 5.0, 2)                                  # robot đã chạy nhưng tool chưa kịp thấy
        b.chay = True
        ui._rt_tick()
        assert k.dang_ghi
        _khung(k, 40, 200, 5.0, 2)
        b.chay = False
        ui._rt_tick()
        ui._rt_dung_tu -= 2.0
        ui._rt_tick()
        p = ui._rt_logs[-1]
        r = D.phan_tich_log(p)
        assert "TAY" in p.name and r["kieu"] == "chay_tay" and r["so_mau"] == 240 * 7 and r["dut_quang"] == 0
        assert str(ui.btn_rt_1lan.cget("state")) == "normal"
        # C42: phân tích + đồ thị ở tiến trình riêng, đồ thị tự bật
        assert ui._rt_do_thi is not None
        han = time.monotonic() + 60
        while "Xong" not in ui.var_rt_info.get() and time.monotonic() < han:
            ui._rt_nhan_tien_trinh()
            time.sleep(0.05)
        assert "rung J1–J5" in ui.var_rt_info.get(), ui.var_rt_info.get()
        assert not ui._rt_kq                                      # không lẫn vào bảng so sánh 3 chế độ
        time.sleep(3.0)
        assert ui._rt_do_thi.poll() is None                       # cửa sổ vẫn mở
        tt = ui._rt_do_thi
        ui._rt_dong_do_thi()
        assert tt.wait(10) is not None
        import tkinter as tk
        from tich_hop.xem_rung import tao_cua_so
        w = tao_cua_so(tk.Toplevel(root), r)
        assert len(w._fig.axes) == 4 and w._fig.axes[1].get_lines()
        w._chon.set("J2")
        w._ve()
        assert len(w._fig.axes[0].get_lines()) == 1
        f = w._fig.axes[2].get_lines()
        assert f and list(tmp_path.glob("*.png")) == []
    finally:
        root.destroy()


def test_dat_goc_lam_lech_moc_thi_tool_lay_lai(monkeypatch):
    """C41 (log thật 23/12 11:13): gửi chế độ trước khi Đặt gốc → K2 báo lệch −32768 bước dù robot đứng yên."""
    from test_c29_du_lieu_robot import _BangGia, _FwGia
    root = _root()
    from app import AppTichHop
    try:
        ui = AppTichHop(root, raise_errors=True)
        fw = _FwGia()
        k = fw.kenh = D.KenhLqg(fw.gui)
        ui.bang_stm32 = _BangGia(k)
        ui._rt_mode_da_gui = 3
        lech = np.tile([25, -32768, 152, 10, 21004, -2], (7, 1))
        for ap, so_lan in ((0, 1), (1, 0)):
            ui._rt_moc_tu = -100.0
            fw.nhan.clear()
            k._nhan(0x97, 0, D.dong_goi_0x97(0, 3, ap, lech, co=0, ma=0))
            ui._rt_tick()
            ui._rt_tick()
            assert [x[1][:2] for x in fw.nhan] == [bytes([3, 0])] * so_lan   # giữ chế độ, không bao giờ tự bật bù
        fw.nhan.clear()
        ui._rt_moc_tu = -100.0
        k._nhan(0x97, 1, D.dong_goi_0x97(7, 3, 0, np.full((7, 6), 25), co=0, ma=0))
        ui._rt_tick()
        assert not fw.nhan
    finally:
        root.destroy()


def test_lay_lai_moc_giua_file_khong_tinh_la_rung():
    e = np.zeros((3000, 6))
    e[:, 0] = np.round(20 * np.sin(2 * np.pi * 16 * np.arange(3000) / 1000))
    goc = D._bo_nhay_moc(e, np.ones(6))
    e[:1800, 1] = -32768
    e[:1800, 4] = 21004
    x = D._bo_nhay_moc(e, np.ones(6))
    assert np.ptp(x[:, 1:]) == 0 and np.abs(x[:, 0] - goc[:, 0]).max() <= 3


def test_encoder_hong_thi_khong_bao_phan_tram(tmp_path):
    """C43 (chữ A thật 23/12 11:39–11:43): encoder trôi hàng nghìn bước → không được đưa ra % giảm rung."""
    ds = []
    for mode, troi in ((0, 0), (3, 0), (3, 8000)):
        k = D.KenhLqg(lambda *a: None)
        p = k.bat_dau_ghi(tmp_path / f"{mode}_{troi}.jsonl", nhan="x", meta={"kieu": "quy_dao"})
        t = np.arange(300 * 7) / 1000.0
        e = np.zeros((len(t), 6))
        e[:, 0] = np.round((6 if mode == 0 else 3) * np.sin(2 * np.pi * 15 * t) + troi * t / t[-1])
        for i in range(300):
            k._nhan(0x97, i & 0xFF, D.dong_goi_0x97(i * 7, mode, 0, e[i * 7:(i + 1) * 7], co=2, ma=1))
        k.dung_ghi()
        ds.append(p)
    r = D.so_sanh_log(ds)
    assert r[1]["khop_hong"] == [] and r[1]["giam_%"] > 40
    assert r[2]["khop_hong"] == [1] and r[2]["giam_%"] is None
    k = D.KenhLqg(lambda *a: None)
    p = k.bat_dau_ghi(tmp_path / "bh.jsonl", nhan="x", meta={"kieu": "quy_dao"})
    e = np.zeros((7, 6))
    e[:, 1] = -32768
    for i in range(300):
        k._nhan(0x97, i & 0xFF, D.dong_goi_0x97(i * 7, 0, 0, e, co=2, ma=1))
    k.dung_ghi()
    assert D.phan_tich_log(p)["khop_hong"] == [2]              # C45: K2 thật 12:19 báo rung 0,000 vì bão hòa


def test_khoa_viec_nang_khi_robot_chay():
    """C42 (log thật 23/12 11:22): tool khựng 1,1 s lúc robot chạy → STM32 mất liên lạc quá 200 ms, tự dừng giữa đường."""
    from test_c29_du_lieu_robot import _BangGia, _FwGia
    root = _root()
    from app import AppTichHop
    try:
        ui = AppTichHop(root, raise_errors=True)
        k = D.KenhLqg(_FwGia().gui)
        ui.bang_stm32 = b = _BangGia(k)
        for chay, tt in ((True, "disabled"), (False, "normal")):
            b.chay = chay
            ui._rt_cap_nhat_den()
            assert {str(ui.notebook.tab(o, "state")) for o in (ui.tab_ghep, ui.tab_lqr)} == {tt}
        b.chay = True
        with pytest.raises(Exception, match="đang chạy"):
            ui.on_rt_so_sanh([Path("a.jsonl"), Path("b.jsonl")])
        src = (ROOT / "tich_hop" / "tab_robot_that.py").read_text("utf-8")
        assert "phan_tich_log" not in src                         # không phân tích trong tiến trình giữ COM
    finally:
        root.destroy()
