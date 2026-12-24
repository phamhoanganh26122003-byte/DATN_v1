"""C54 (23/12): giao diện DATN_code_goc nằm ngay trong Tab 5 và robot nhận ĐÚNG lịch êm của tool (từng khung PVT). STM32 là đồ giả, không mở COM."""

import numpy as np
import pytest

from test_c51_giao_dien_gon import GON, _doi, _Stm32Gia
from test_c29_du_lieu_robot import _tk_root
from tich_hop import bang_nhung as bn, bang_stm32_day_du as bsd


def test_doi_ten_step_encoder():
    d = bn.doi_ten
    assert (d("STEP"), d("ENCODER"), d("ENC (°)")) == ("Góc mong muốn", "Góc thực tế", "Góc thực tế (°)")
    assert d("Sai số STEP − ENC") == "Sai số mong muốn − thực tế"
    for giu in ("200 STEP/s²", "STEP/° = (1)", "ENCODER.bin", "ko_encoder · v10", "", None, 5):      # đơn vị và tên file giữ nguyên
        assert d(giu) == giu


def _mo(tmp_path, monkeypatch):
    import app as app_mod
    root = _tk_root()
    monkeypatch.setattr(bsd, "THU_MUC_TAM", tmp_path)
    monkeypatch.setenv(bsd.ENV_REALTIME, str(GON))
    monkeypatch.setattr(app_mod.messagebox, "askyesno", lambda *a, **k: True)
    ui = app_mod.AppTichHop(root, raise_errors=True)
    ui.notebook.select(ui.tab_bang_stm32)
    _doi(root, ui._bang_stm32_dang_mo)
    return root, ui


@pytest.mark.skipif(not GON.is_file(), reason="không có DATN_code_goc trên máy này")
def test_robot_nhan_dung_lich_em_cua_tool(tmp_path, monkeypatch):
    root, ui = _mo(tmp_path, monkeypatch)
    try:
        b = ui.bang_stm32
        assert b.nhung and b.win.winfo_toplevel() is root.winfo_toplevel()                 # nằm trong tab, không có cửa sổ riêng
        chu = [str(w.cget("text")) for w in _moi_widget(b.win) if "text" in w.keys()]
        assert "Góc mong muốn" in chu and "Góc thực tế" in chu and "STEP" not in chu and "ENCODER" not in chu
        may = []
        b.app.link._serial_factory = lambda **k: may.append(_Stm32Gia(**k)) or may[-1]
        _Stm32Gia.BRAKE = b.mod.BRAKE
        ui.var_chuoi.set("I")
        assert ui.on_tao_va_xem() is not None
        res = ui.on_dua_quy_dao_sang_bang()
        assert res["lich"] == "lịch của tool", res["lich"]
        L = b._lich_tool
        assert max(np.abs(L["v0"]).max(), np.abs(L["v1"]).max()) < 32000                    # không chạm mức bảng cắt vận tốc
        assert len(b.app.pvt_segments) == len(L["dt_slots"]) and b.app.compute_trajectory()   # bấm TÍNH lại vẫn là lịch của tool
        assert b.lich_dang_dung == "lịch của tool"
        ui._rt_cap_nhat_den()
        assert "KẾT NỐI" in ui.var_rt_lan_chay.get() and str(ui.btn_rt_chay_3.cget("state")) == "disabled"
        b.app.port_var.set("COM_GIA")
        assert b.app.connect(query_disconnect_pose=False)
        _doi(root, lambda: b.app.firmware_version == 10)
        assert b.app.toggle_brake(); _doi(root, lambda: b.app.brake_pending is None)
        b.app.driver_states = [True] * 6
        assert b.app.toggle_on(); _doi(root, lambda: b.app.on_pending is None and b.app.on)
        assert b.dat_lai_goc([0, 90, 0, 0, -90, 0]); _doi(root, lambda: b.app.homed)
        ui._rt_cap_nhat_den()
        assert str(ui.btn_rt_chay_3.cget("state")) == "normal"                             # trước C54 nút này luôn bị khóa với giao diện gọn
        may[0].nhan.clear()
        ui.btn_rt_chay_1.invoke()
        _doi(root, lambda: b.dang_chay())
        n = len(L["dt_slots"])
        _doi(root, lambda: sum(k == 0x2A for k, _ in may[0].nhan) >= n, L["points"][-1][0] + 20)
        gui = [p for k, p in may[0].nhan if k == 0x2A]
        q = ui.ke_hoach.pvt_q46_info["q46_dict"]
        assert len(gui) == n and {len(p) for p in gui} == {124}
        g = np.frombuffer(b"".join(gui), dtype=[("dt", "<u2"), ("f", "<u2"), ("dp", "<i2", 6), ("v1", "<i2", 6), ("vl", "<u4", 6), ("vh", "<i2", 6),
                                                ("al", "<u4", 6), ("ah", "<i2", 6), ("j", "<i4", 6)])
        assert (g["dt"] == q["dt_slots"]).all() and (g["dp"] == q["dp"]).all()              # đúng từng xung, đúng từng mốc thời gian
        v = ((g["vh"].astype(np.int64) << 32) | g["vl"]) / 2.0 ** 46 * 4e5                  # vận tốc đầu đoạn STM32 sẽ phát, bước/s
        assert np.abs(v - np.asarray(q["vel_q46"], np.int64) / 2.0 ** 46 * 4e5).max() < 8.0
        b.dung(); _doi(root, lambda: not b.dang_chay())
    finally:
        ui.on_dong_bang_stm32()
        root.destroy()


def _moi_widget(w):
    for c in w.winfo_children():
        yield c
        yield from _moi_widget(c)
