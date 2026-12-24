"""C48 (23/12): áp dụng code mới GitHub ko_encoder: đồ thị mới cho bảng STM32, lấy lại góc sau khi mất kết nối."""
import hashlib
import os
import shutil
import struct
import sys
import tkinter as tk
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tich_hop import bang_stm32_day_du as bsd, du_lieu_robot as D  # noqa: E402


def _thu_muc_may(tmp_path, noi_dung):
    d = tmp_path / "python"
    shutil.copytree(bsd.REALTIME_V461_KEM.parent, d, ignore=shutil.ignore_patterns("__pycache__"))
    for t, s in noi_dung.items():
        (d / "modules" / f"{t}.py").write_text(s, encoding="utf-8")
    return d


def _go():
    bsd._MOD_CACHE.clear()
    for n in [n for n in sys.modules if n == "modules" or n.startswith("modules.")]:
        del sys.modules[n]
    sys.meta_path[:] = [m for m in sys.meta_path if not isinstance(m, bsd._DoThiMoi)]
    sys.path[:] = [p for p in sys.path if "pytest-" not in p]


@pytest.mark.parametrize("cu", [True, False])
def test_chi_thay_dung_ban_do_thi_cu(tmp_path, monkeypatch, cu):
    cu_txt = {"plot_data": "BAN = 'cu'\n", "views": "BAN = 'cu'\n"}
    d = _thu_muc_may(tmp_path, cu_txt)
    if cu:
        sha = {t: hashlib.sha256((d / "modules" / f"{t}.py").read_bytes()).hexdigest()[:16] for t in cu_txt}
        monkeypatch.setattr(bsd, "DO_THI_CU", sha)
    _go()
    try:
        bsd.nap_realtime(d / "realtime.py")
        import importlib
        pd, vw, pm = (importlib.import_module(f"modules.{t}") for t in ("plot_data", "views", "protocol"))
        kem = bsd.REALTIME_V461_KEM.parent / "modules"
        if cu:
            assert Path(pd.__file__) == kem / "plot_data.py" and hasattr(pd, "_fig_font_scale") and Path(vw.__file__) == kem / "views.py"
        else:                                                                         # người dùng tự sửa file: giữ của họ
            assert pd.BAN == vw.BAN == "cu"
        assert Path(pm.__file__) == d / "modules" / "protocol.py"                    # phần điều khiển luôn của người dùng
    finally:
        _go()


class _Bang(bsd.BangStm32DayDu):
    """Bảng giả: chỉ có kênh + App tối thiểu, STM32 giả trả lời ngay."""

    def __init__(self, hop_le=1, flags=0, lenh=None):
        self.buoc = (1000, 70000, -500, 0, -21000, 11)
        self.hop_le, self.co, self.lenh, self.da_dat, self.gui = hop_le, flags, lenh or self.buoc, None, []
        self.nguon = None
        bang = self

        class App:
            step_entry = None

            def _scales(self, _):
                return tuple(r * 4000 / 360 for r in (18, 70, 100, 33, 21, 1))

            def _set_current_pose_as_origin(self, q):
                bang.da_dat = q
                return True

        self.app = App()
        self.kenh = D.KenhLqg(self._gui, parse_status=lambda p: {"flags": p[0], "commanded": bang.lenh})

    def _gui(self, kind, payload):
        self.gui.append(kind)
        import threading
        seq = 7

        def tra():
            f = D.dong_khung(0x95, seq, struct.pack("<B6i6i", self.hop_le, *self.buoc, *([0] * 6)))
            assert self.kenh.bo_cham.feed(f) == b""                                   # khung của tool không lọt sang bảng
            for _ in range(30):
                self.kenh.bo_cham.feed(D.dong_khung(6, 1, bytes([self.co]) + bytes(56)))
                __import__("time").sleep(0.01)
        threading.Timer(0.02, tra).start()
        return seq

    def dang_ket_noi(self):
        return True

    def dang_chay(self):
        return False


def test_lay_lai_goc_dung_buoc_va_chi_doc():
    b = _Bang()
    q = b.goc_truoc_khi_mat_ket_noi()
    s = b.app._scales(None)
    assert tuple(round(q[i] * s[i]) for i in range(6)) == b.buoc and abs(q[1] - 90) < 1e-9
    assert b.gui == [0x2D] and b.da_dat is None                                       # đọc thôi, chưa đặt gì


@pytest.mark.parametrize("kw,loi", [(dict(hop_le=0), "không có góc"), (dict(flags=2), "đang có gốc"),
                                    (dict(lenh=(0, 70000, 0, 0, -21000, 0)), "lần mất kết nối cũ")])
def test_tu_choi_goc_khong_con_dung(kw, loi):
    with pytest.raises(RuntimeError, match=loi):
        _Bang(**kw).goc_truoc_khi_mat_ket_noi()


def test_nut_tren_giao_dien_hoi_truoc_khi_dat(monkeypatch):
    try:
        root = tk.Tk()
    except tk.TclError as exc:
        pytest.skip(str(exc))
    root.withdraw()
    try:
        import app as A
        ui = A.AppTichHop(root, raise_errors=True)
        b = _Bang()
        b.da_dong = False
        ui.bang_stm32 = b
        monkeypatch.setattr(A.messagebox, "askyesno", lambda *a, **k: False)
        assert ui.on_rt_lay_lai_goc() is False and b.da_dat is None
        monkeypatch.setattr(A.messagebox, "askyesno", lambda *a, **k: True)
        assert ui.on_rt_lay_lai_goc() is True and abs(b.da_dat[1] - 90) < 1e-9
        b.da_dong = True
    finally:
        root.destroy()
