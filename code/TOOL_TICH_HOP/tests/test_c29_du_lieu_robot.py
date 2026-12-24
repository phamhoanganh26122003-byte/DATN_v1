"""C29 (21/12/2026, Claude): kênh LQR/LQG trên cổng COM của Bảng STM32 + khung 0x97 + phân tích dữ liệu robot thật.
Không mở cổng COM: firmware được giả bằng hàm trả khung."""
from __future__ import annotations

import importlib.util
import json
import random
import struct
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]

from tich_hop import du_lieu_robot as D  # noqa: E402

PROTO_V461 = ROOT / "nguon_v461" / "python" / "modules" / "protocol.py"


def _proto():
    spec = importlib.util.spec_from_file_location("_c29_proto_v461", PROTO_V461)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def test_crc_va_khung_trung_protocol_v461():
    P = _proto()
    for kind, pl in ((6, bytes(57)), (0x30, b"\x03\x00\x01"), (0x97, bytes(range(120)))):
        assert D.dong_khung(kind, 5, pl) == P.frame(kind, 5, pl)


def test_dong_goi_giai_ma_0x97():
    e = np.arange(42).reshape(7, 6) - 20
    p = D.dong_goi_0x97(1234, 3, 0, e, hold=[1, -2, 3, 0, 0, 0], rung_urad=[100, -50, 7, 0, 0, 0], co=0x03, ma=0xD3649D06)
    d = D.giai_ma_0x97(p)
    assert d["tick"] == 1234 and d["mode"] == 3 and d["mat_mau"] and d["dang_phat"] and not d["da_ngat"]
    assert d["ma_thiet_ke"] == 0xD3649D06 and np.array_equal(np.asarray(d["e"]), e)
    assert d["hold"][:3] == [1, -2, 3] and d["rung_urad"][:3] == [100, -50, 7]


def test_ma_thiet_ke_header_firmware_khop():
    r = D.ma_thiet_ke_tool()
    assert r["ok"], r["ly_do"]
    h = D.HEADER_LQG.read_text("utf-8")
    assert f"#define LQGRK_DESIGN_ID 0x{r['ma']:08X}u" in h
    # firmware gửi đúng hằng này trong khung 0x97
    main_c = (D.HEADER_LQG.parents[2] / "Core" / "Src" / "main.c").read_text("utf-8")
    assert "put32(p + 8u, (uint32_t)LQGRK_DESIGN_ID)" in main_c
    assert "if(type == ROBOT_CTRL_MODE) return (size == 2u || size == 3u);" in main_c


def test_bo_cham_giu_khung_tool_va_chuyen_nguyen_ven_khung_khac():
    P = _proto()
    nhan = []
    bc = D.BoCham(lambda k, s, p: nhan.append((k, s, p)), lambda k, s: s == 77)
    st = P.frame(6, 1, bytes(57))
    ack_bang, ack_tool = P.frame(7, 9, b""), P.frame(7, 77, b"")
    t97 = D.dong_khung(0x97, 2, D.dong_goi_0x97(10, 1, 0, np.zeros((7, 6))))
    t96 = D.dong_khung(0x96, 3, bytes(86))
    rac = b"\x00\x11\xA5\x22"
    luong = rac + st + t97 + ack_bang + t96 + ack_tool + st + t97
    rng = random.Random(1)
    out = bytearray()
    i = 0
    while i < len(luong):
        k = rng.randint(1, 40)
        out += bc.feed(luong[i:i + k])
        i += k
    out += bc.feed(b"")
    assert bytes(out) == rac + st + ack_bang + st      # bảng nhận đúng thứ tự, không khung lạ
    kinds = [k for k, _, _ in nhan]
    assert kinds == [6, 0x97, 0x96, 7, 6, 0x97]
    # bộ giải mã v461 của bảng: 0 lỗi
    dec = P.Decoder()
    fr = dec.feed(bytes(out))
    assert [f[0] for f in fr] == [6, 7, 6] and dec.bad_length == 0 and dec.crc_errors == 0


def test_lop_bo_giai_ma_co_cham_thay_streamunpacker():
    P = _proto()
    nhan = []
    bc = D.BoCham(lambda k, s, p: nhan.append(k), lambda k, s: False)
    Cls = D.tao_lop_bo_giai_ma(P.StreamUnpacker, lambda: bc)
    dec = Cls()
    t97 = D.dong_khung(0x97, 2, D.dong_goi_0x97(10, 1, 0, np.zeros((7, 6))))
    fr = dec.feed(t97 + P.frame(6, 1, bytes(57)) + t97)
    assert [f[0] for f in fr] == [6] and nhan.count(0x97) == 2 and dec.bad == 0
    dec.reconnect_reset()


class _FwGia:
    """Giả firmware: nhận khung tool gửi, trả ACK/NACK/0x96 vào bộ chạm (như luồng đọc của bảng)."""

    def __init__(self, ho_tro_byte3=True):
        self.ho_tro_byte3 = ho_tro_byte3
        self.kenh = None
        self.seq = 0
        self.nhan = []

    def gui(self, kind, payload):
        self.seq = (self.seq + 1) & 0xFF
        s = self.seq
        self.nhan.append((kind, bytes(payload)))

        def tra():
            time.sleep(0.01)
            if kind == 0x30:
                ok = len(payload) == 2 or (len(payload) == 3 and self.ho_tro_byte3)
                fr = D.dong_khung(7 if ok else 8, s, b"" if ok else b"\x02")
            else:
                from tich_hop.stm32_link import encode_ctrl_status_v461_payload
                fr = D.dong_khung(0x96, s, encode_ctrl_status_v461_payload(3, 0, 100, 5000, [0.0] * 6, [0] * 6, [0.0] * 6,
                                                                           flags=0x10, ext86=True))
            self.kenh.bo_cham.feed(fr)
        threading.Thread(target=tra, daemon=True).start()
        return s


def test_kenh_gui_che_do_va_doc_trang_thai():
    fw = _FwGia()
    k = D.KenhLqg(fw.gui)
    fw.kenh = k
    r = k.gui_che_do(3, 0)
    assert r["kq"] == "ack" and r["du_lieu_1khz"] and fw.nhan[-1] == (0x30, b"\x03\x00\x01")
    st = k.doc_trang_thai()
    assert st is not None and st["mode"] == 3 and st["image_b"]
    with pytest.raises(ValueError):
        k.gui_che_do(1, 1)                      # apply=1 cần cho_phep_ap_dung (Ảnh B)
    with pytest.raises(ValueError):
        k.gui_che_do(2, 0)                      # chỉ 0/1/3


def test_kenh_firmware_cu_tu_gui_lai_2_byte():
    fw = _FwGia(ho_tro_byte3=False)
    k = D.KenhLqg(fw.gui)
    fw.kenh = k
    r = k.gui_che_do(1, 0)
    assert r["kq"] == "ack" and not r["du_lieu_1khz"] and k.co_tlm is False
    assert [p for _, p in fw.nhan] == [b"\x01\x00\x01", b"\x01\x00"]


def _log_gia(path: Path, mode: int, bien_do_buoc: float, n_khung=600, ma=0xD3649D06):
    rng = np.random.default_rng(mode)
    k = D.KenhLqg(lambda *_: None)
    k.ma_tool = {"ok": True, "ma": ma}
    k.bat_dau_ghi(path, nhan=f"m{mode}")
    t = np.arange(n_khung * 7) / 1000.0
    e = np.zeros((len(t), 6))
    for j in range(5):
        e[:, j] = np.round(bien_do_buoc * (j + 1) * np.sin(2 * np.pi * (12 + 3 * j) * t) + rng.normal(0, 0.3, len(t)))
    for i in range(n_khung):
        k._nhan(0x97, i & 0xFF, D.dong_goi_0x97(i * 7, mode, 0, e[i * 7:(i + 1) * 7], co=0x02, ma=ma))
    k.dung_ghi()


def test_phan_tich_va_so_sanh_log_robot(tmp_path):
    p0, p1, p3 = tmp_path / "k.jsonl", tmp_path / "r.jsonl", tmp_path / "g.jsonl"
    _log_gia(p0, 0, 6.0)
    _log_gia(p1, 1, 2.0)
    _log_gia(p3, 3, 1.5)
    rows = D.so_sanh_log([p0, p1, p3])
    assert [r["che_do"] for r in rows] == [[0], [1], [3]]
    assert rows[0]["giam_%"] == 0.0 and 55 < rows[1]["giam_%"] < 75 and rows[2]["giam_%"] > rows[1]["giam_%"]
    assert all(r["khop_ma"] for r in rows) and rows[0]["so_mau_chay"] == 4200 and rows[0]["dut_quang"] == 0
    png = D.ve_so_sanh(rows, tmp_path / "ss.png")
    assert png.is_file() and "| Lần chạy |" in D.bang_chu(rows)
    first = json.loads(p0.read_text("utf-8").splitlines()[0])
    assert first["loai"] == "meta" and first["ma_tool"] == 0xD3649D06


# ---------------------------------------------------------------- tích hợp với Bảng STM32 v461 + giao diện tool
def _tk_root():
    tk = pytest.importorskip("tkinter")
    try:
        r = tk.Tk()
    except tk.TclError as exc:  # máy không có màn hình
        pytest.skip(f"không có Tk: {exc}")
    r.withdraw()
    return r


def test_bang_v461_gan_bo_cham_vao_streamunpacker():
    import os
    from unittest.mock import patch
    from tich_hop import bang_stm32_day_du as bsd
    if not bsd.REALTIME_V461_KEM.exists():
        pytest.skip("thiếu nguon_v461/python/realtime.py")
    root = _tk_root()
    try:
        with patch.dict(os.environ, {bsd.ENV_REALTIME: str(bsd.REALTIME_V461_KEM)}):
            b = bsd.BangStm32DayDu(root, bsd.tim_realtime())
        try:
            assert b.nguon.cho_phep_com and b.kenh is not None
            pm = sys.modules["modules.protocol"]
            assert pm.StreamUnpacker is not pm._tool_goc_StreamUnpacker
            dec = pm.StreamUnpacker()     # đúng lớp mà Link._reader của bảng tạo khi kết nối
            t97 = D.dong_khung(0x97, 2, D.dong_goi_0x97(70, 3, 0, np.ones((7, 6)), ma=0x1234))
            fr = dec.feed(t97 + pm.frame(6, 1, bytes(57)))
            assert [f[0] for f in fr] == [6] and dec.bad == 0
            assert b.kenh.so_khung_tlm == 1 and b.kenh.ma_fw == 0x1234
            assert b._gui_lenh(0x31, b"") is None      # chưa kết nối COM: không gửi
        finally:
            b.dong()
        assert pm.StreamUnpacker is pm._tool_goc_StreamUnpacker
    finally:
        root.destroy()


class _BangGia:
    def __init__(self, kenh):
        self.kenh, self.da_dong, self.chay = kenh, False, False

    def dang_ket_noi(self):
        return True

    def dang_chay(self):
        return self.chay

    def so_diem(self):
        return 0

    def viec_tiep_theo(self):
        return ""

    def dong(self):
        self.da_dong = True


def test_giao_dien_gui_che_do_tu_ghi_va_so_sanh(tmp_path, monkeypatch):
    root = _tk_root()
    from app import AppTichHop
    try:
        monkeypatch.setattr(D, "THU_MUC_LOG", tmp_path)
        ui = AppTichHop(root, raise_errors=True)
        fw = _FwGia()
        k = D.KenhLqg(fw.gui)
        fw.kenh = k
        ui.bang_stm32 = _BangGia(k)
        logs = []
        for mode, bien_do in ((0, 6.0), (1, 2.0), (3, 1.5)):
            ui.var_rt_mode.set(mode)
            r = ui.on_rt_gui_che_do()
            assert r is not None and r["kq"] == "ack" and fw.nhan[-1][1][:2] == bytes([mode, 0])
            ui.bang_stm32.chay = True
            ui._rt_tick()
            assert k.dang_ghi
            t = np.arange(350 * 7) / 1000.0
            e = np.zeros((len(t), 6))
            e[:, 0] = np.round(bien_do * np.sin(2 * np.pi * 15 * t))
            for i in range(350):
                k._nhan(0x97, i & 0xFF, D.dong_goi_0x97(i * 7, mode, 0, e[i * 7:(i + 1) * 7], co=2, ma=k.ma_tool["ma"] or 0))
            ui.bang_stm32.chay = False
            ui._rt_tick()
            ui._rt_dung_tu -= 2.0
            ui._rt_tick()
            assert not k.dang_ghi
            logs.append(ui._rt_logs[-1])
        assert [p.name.split("_")[-1] for p in logs] == ["KHONG.jsonl", "LQR.jsonl", "LQG.jsonl"]
        rows = ui.on_rt_so_sanh(logs)
        assert rows is not None and rows[1]["giam_%"] > 50 and rows[2]["giam_%"] > rows[1]["giam_%"]
        import app as app_mod
        monkeypatch.setattr(app_mod.messagebox, "askyesno", lambda *a, **kw: False)
        n_truoc = len(fw.nhan)
        ui.var_rt_apply.set(True)
        assert ui.on_rt_gui_che_do() is None          # Ảnh B nhưng người dùng không xác nhận → không gửi apply=1
        assert all(p[1] == 0 for kd, p in fw.nhan[n_truoc:] if kd == 0x30)
    finally:
        root.destroy()
