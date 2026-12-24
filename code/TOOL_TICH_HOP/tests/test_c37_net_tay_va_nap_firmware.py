"""C37 (23/12/2026): (1) robot đi nét theo đúng tay người trong video; (2) nạp firmware từ tool bằng CLI giả, không đụng phần cứng."""
from __future__ import annotations

import os
import struct
import sys
import time
from pathlib import Path

import numpy as np
import pytest

from tich_hop import nap_firmware as nf

CLI_GIA = r'''
import os, sys
a = sys.argv[1:]; loi = os.environ.get("CLI_GIA_LOI", ""); chip = os.environ["CLI_GIA_CHIP"]
open(chip + ".lenh", "a").write(" ".join(a) + "\n")
if loi == "stlink": print("Error: No debug probe detected."); sys.exit(1)
if loi == "ur" and "mode=UR" in a: print("Error: Unable to get core ID"); sys.exit(1)
print("ST-LINK SN  : 36FF\nVoltage     : 3.24V\nDevice ID   : " + ("0x413" if loi == "chip" else "0x483") + "\nDevice name : STM32H72x/STM32H73x")
if "-r" in a:
    i = a.index("-r"); b = open(chip, "rb").read(); open(a[i + 3], "wb").write(b.ljust(int(a[i + 2], 16), b"\xff"))
    print("Data read successfully")
if "-w" in a:
    i = a.index("-w"); print("Memory Programming ...\nErasing internal memory sector 0"); sys.stdout.write("\r[==  ] 50%\r[====] 100%\n")
    if loi == "verify": print("Error: Data mismatch found"); sys.exit(1)
    open(chip, "wb").write(open(a[i + 1], "rb").read()); print("Download verified successfully")
'''


def _anh(ma: int = 0xD3649D06, dem: int = 4096) -> bytes:
    return struct.pack("<2I", 0x20020000, 0x080084F9) + bytes(range(256)) * (dem // 256) + struct.pack("<I", ma)


@pytest.fixture
def gia(tmp_path, monkeypatch):
    py = tmp_path / "cli.py"
    py.write_text(CLI_GIA, encoding="utf-8")
    if sys.platform.startswith("win"):
        cli = tmp_path / "STM32_Programmer_CLI.cmd"
        cli.write_text(f'@"{sys.executable}" "{py}" %*\n')
    else:
        cli = tmp_path / "STM32_Programmer_CLI"
        cli.write_text(f'#!/bin/sh\nexec "{sys.executable}" "{py}" "$@"\n')
        cli.chmod(0o755)
    chip = tmp_path / "chip.bin"
    chip.write_bytes(_anh(1))
    monkeypatch.setenv("CLI_GIA_CHIP", str(chip))
    monkeypatch.delenv("CLI_GIA_LOI", raising=False)
    monkeypatch.setattr(nf, "THU_MUC_SAO_LUU", tmp_path / "sao_luu")
    f = tmp_path / "moi.bin"
    f.write_bytes(_anh())
    return cli, f, chip


def _da_ghi(chip: Path) -> bool:
    p = Path(str(chip) + ".lenh")
    return p.exists() and " -w " in p.read_text()


def test_kiem_file(tmp_path):
    f = tmp_path / "a.bin"
    f.write_bytes(_anh())
    r = nf.kiem_file(f, 0xD3649D06)
    assert r["ok"] and r["khop_ma"] is True and r["khop_sha"] is None
    assert nf.kiem_file(f, 0x11111111)["khop_ma"] is False
    (tmp_path / "SHA256.txt").write_text("0" * 64 + "  a.bin\n")
    assert not nf.kiem_file(f)["ok"]                                  # file bị sửa
    f.write_bytes(b"\x00" * 4096)
    assert "vector" in nf.kiem_file(f)["loi"]


@pytest.mark.skipif(not nf.BIN_MAC_DINH.is_file(), reason="thiếu ảnh nạp")
def test_firmware_di_kem_khop_tool():
    from tich_hop.du_lieu_robot import ma_thiet_ke_tool
    r = nf.kiem_file(nf.BIN_MAC_DINH, ma_thiet_ke_tool()["ma"])
    assert r["ok"] and r["khop_sha"] and r["khop_ma"]


def test_nap_dat_va_sao_luu(gia):
    cli, f, chip = gia
    cu = nf.doc_flash(cli)
    assert cu == _anh(1) and not nf.nhan_dien_anh(cu, f, 0xD3649D06)["trung"]
    p = nf.luu_sao_luu(cu)
    assert p.read_bytes() == cu and nf.luu_sao_luu(cu) == p             # không ghi trùng
    assert nf.nap(cli, f, nf.kiem_file(f)["sha256"])["ok"]
    assert nf.nhan_dien_anh(nf.doc_flash(cli), f, 0xD3649D06)["trung"]


@pytest.mark.parametrize("loi,chu,ghi", [("stlink", "ST-LINK", False), ("chip", "không phải STM32H723", False), ("verify", "dở dang", True)])
def test_nap_loi_bao_ro(gia, monkeypatch, loi, chu, ghi):
    cli, f, chip = gia
    monkeypatch.setenv("CLI_GIA_LOI", loi)
    with pytest.raises(nf.LoiNap, match=chu):
        nf.nap(cli, f, nf.kiem_file(f)["sha256"])
    assert _da_ghi(chip) is ghi


def test_nap_khong_noi_nrst_va_file_doi(gia, monkeypatch):
    cli, f, chip = gia
    sha = nf.kiem_file(f)["sha256"]
    monkeypatch.setenv("CLI_GIA_LOI", "ur")
    assert nf.nap(cli, f, sha)["ok"]                                   # tự thử lại kiểu thường
    f.write_bytes(_anh(2))
    with pytest.raises(nf.LoiNap, match="đã đổi"):
        nf.nap(cli, f, sha)


def test_nut_nap_trong_tool(gia, monkeypatch):
    from test_c29_du_lieu_robot import _tk_root
    root = _tk_root()
    import tich_hop.tab_robot_that as tab
    from app import AppTichHop
    cli, f, chip = gia
    try:
        ui = AppTichHop(root)
        loi = []
        ui._show_error = lambda t, e: loi.append(str(e))
        ui._nap_cli, ui._nap_file = cli, f
        ui._nap_kiem_file()
        hoi = {"tl": False, "n": 0}

        def _hoi(*a, **k):
            hoi["n"] += 1
            hoi["chu"] = a[1]
            return hoi["tl"]
        monkeypatch.setattr(tab.messagebox, "askyesno", _hoi)
        monkeypatch.setattr(ui, "on_mo_bang_stm32", lambda: hoi.__setitem__("mo", hoi.get("mo", 0) + 1))
        assert not ui.on_nap() and hoi["n"] == 1 and not _da_ghi(chip)   # C52: chỉ một hộp xác nhận; bấm Không thì không ghi gì
        assert "nguồn động lực" in hoi["chu"].lower()

        class _B:
            da_dong, kenh, app, chay, gon, giu = False, None, None, False, False, True
            def dang_ket_noi(self): return True
            def dang_chay(self): return self.chay
            def dang_giu_robot(self): return self.giu
            def dong(self): self.da_dong = True
        b = ui.bang_stm32 = _B()
        hoi["tl"] = True
        assert not ui.on_nap() and "COM" in loi[-1] and not _da_ghi(chip)
        b.gon = True
        assert not ui.on_nap() and "PHANH" in loi[-1] and not _da_ghi(chip)   # đang ON / nhả phanh: không cho nạp
        b.chay = True
        assert not ui.on_nap() and "đang chạy" in loi[-1]
        b.chay = b.giu = False

        def _doi():
            t0 = time.time()
            while (ui._nap_ban or not ui._nap_xong_lan_cuoi) and time.time() - t0 < 30:
                root.update()
                time.sleep(0.01)
            for _ in range(40):
                root.update()
                time.sleep(0.01)
        kq = ui.on_nap()
        assert kq, loi[-1]
        assert b.da_dong                                  # tự ngắt COM của bảng
        _doi()
        assert ui._nap_xong_lan_cuoi == "nap" and chip.read_bytes() == f.read_bytes() and hoi["mo"] == 1
        assert ui._nap_file == nf.BIN_MAC_DINH                            # lần sau lại là bản mới nhất
        assert len(list(nf.THU_MUC_SAO_LUU.glob("*.bin"))) == 1
        # chip đã có đúng bản này: không ghi lại
        lenh = Path(str(chip) + ".lenh")
        n = lenh.read_text().count(" -w ")
        ui._nap_cli, ui._nap_file, ui.bang_stm32 = cli, f, None
        assert ui.on_nap(), loi
        _doi()
        assert lenh.read_text().count(" -w ") == n and "không cần ghi lại" in ui.var_nap_tt.get()
    finally:
        root.destroy()


# ---------------------------------------------------------------- nét theo tay
CHU_TAY = "AĂÂBĐGIMNƠQRUƯ"
SO_NET = {"Ă": 2, "Â": 2, "Đ": 2, "I": 2, "Ơ": 2, "Ư": 2}


def _net(ch):
    from tich_hop.ghep_chu import tao_quy_dao
    q = tao_quy_dao(ch, 40.0)
    on = np.flatnonzero(q.but_xuong)
    return q, [q.xyz_mm[g, :2] for g in np.split(on, np.flatnonzero(np.diff(on) > 1) + 1)]


@pytest.mark.parametrize("ch", list(CHU_TAY))
def test_so_net_va_an_toan(ch):
    q, n = _net(ch)
    assert len(n) == SO_NET.get(ch, 1)
    assert q.q_deg is not None and np.isfinite(q.q_deg).all()


def test_chieu_di_theo_video():
    """Chiều đi trong hệ chữ đọc xuôi (x sang phải, y xuống dưới), đối chiếu video gốc."""
    from tich_hop.ti_le_chu_viet import _robot_to_reading_canon

    def doc(ch):
        q, _ = _net(ch)
        xy, z = _robot_to_reading_canon(q.xyz_mm)
        on = np.flatnonzero(q.but_xuong)
        return [xy[g] for g in np.split(on, np.flatnonzero(np.diff(on) > 1) + 1)]

    g = doc("G")[0]
    assert g[0, 1] < np.percentile(g[:, 1], 30) and g[-1, 1] > np.median(g[:, 1])      # đầu trên → cuối dưới
    o = doc("Ơ")[1]
    assert o[0, 0] < o[:, 0].max() - 0.3 * np.ptp(o[:, 0]) and o[0, 1] < o[-1, 1]              # móc: trái → phải → xuống thân
    d = doc("Đ")[1]
    assert d[0, 0] < d[-1, 0]                                                                   # gạch ngang: trái → phải, liền
    u = doc("U")[0]
    assert u[0, 0] < u[:, 0].mean() < u[-1, 0]                                                  # U: kết thúc ở đuôi phải
    i = doc("I")
    assert i[0][0, 1] < i[0][-1, 1] and i[1][:, 1].max() < i[0][:, 1].min() + 1.0              # I: sổ trước, chấm sau


def test_vet_muc_khac_thi_khong_dung_net_tay():
    from tich_hop.ghep_chu import _load_xu_ly_anh_modules
    _load_xu_ly_anh_modules()
    from core import net_tay
    m = np.zeros((50, 50), np.uint8)
    m[10:20, 10:20] = 1
    assert net_tay.lay_net({"run_dir": "/x/outputs/G/mau_001/run_1", "ink_mask": m}) is None


# ---------------------------------------------------------------- C38: B1 cho từ dài, NaN trong firmware, Tcl trong .venv
def test_b1_cham_duoc_tu_dai():
    """Từ C33 bước chấm B1 rơi về bộ lập lịch dự phòng (tối đa 30 000 đoạn) nên từ dài không có kết quả."""
    from tich_hop.dieu_khien import tao_quy_dao_kem_hien_thi
    _, h = tao_quy_dao_kem_hien_thi("GIANG", co_chu_mm=40, khoang_chu=12, khoang_dong=200, vi_tri_giay={}, cfg={})
    assert h["dat_c6_v31"] is True, h.get("ly_do_c6_v31")


def test_firmware_ngat_bu_khi_nan():
    m = (nf.BIN_MAC_DINH.parents[1] / "Core" / "Src" / "main.c").read_text("utf-8")
    i = m.index("lqgrk_capnhat(&lqgrk_st, yq, yw, lqgg_tau, h3);")
    khoi = m[i:m.index("ctrl_v461.hold[i] = h3[i]", i)]
    for c in ("isfinite(lqgrk_st.xh[r])", "lqgrk_reset(&lqgrk_st)", "ctrl_inj_trip = 1u"):
        assert c in khoi


def test_chi_duong_tcl_cho_venv_windows(tmp_path, monkeypatch):
    import tich_hop
    for n, f in (("dde1.4", "x"), ("tcl8", "x"), ("tcl8.6", "init.tcl"), ("tk8.6", "tk.tcl")):
        (tmp_path / "tcl" / n).mkdir(parents=True)
        (tmp_path / "tcl" / n / f).write_text("")
    for b in ("TCL_LIBRARY", "TK_LIBRARY"):
        monkeypatch.setenv(b, "")
    monkeypatch.setattr(sys, "platform", "win32")
    monkeypatch.setattr(sys, "base_prefix", str(tmp_path))
    tich_hop._chi_duong_tcl()
    assert os.environ["TCL_LIBRARY"].endswith("tcl8.6") and os.environ["TK_LIBRARY"].endswith("tk8.6")


def test_nguon_doi_thi_bien_dich_lai(tmp_path, monkeypatch):
    """C52: mã C đổi sau lần biên dịch trước → nút Nạp phải biên dịch lại; lỗi biên dịch thì giữ nguyên bản cũ."""
    import shutil
    if not (nf.FIRMWARE / "Drivers").is_dir():
        pytest.skip("thiếu dự án firmware")
    assert nf.ma_nguon() and not nf.nguon_da_doi(), "build/ phải được biên dịch từ đúng mã C đi kèm"
    fw = tmp_path / "fw"
    shutil.copytree(nf.FIRMWARE, fw, ignore=shutil.ignore_patterns("Debug", "out*"))
    c = fw / "Core" / "Src" / "lqg_rung_khau_v461.c"
    goc = c.read_bytes()
    c.write_bytes(goc.replace(b"\r\n", b"\n").replace(b"\n", b"\r\n"))
    assert not nf.nguon_da_doi(fw)                                        # git đổi kiểu xuống dòng thì không tính là đổi mã
    c.write_bytes(goc + b"\nint loi_co_y(void) { return }\n")
    assert nf.nguon_da_doi(fw)
    gcc = nf.tim_gcc()
    if gcc is None:
        pytest.skip("máy này không có arm-none-eabi-gcc")
    cu = (fw / "build" / nf.BIN_MAC_DINH.name).read_bytes()
    with pytest.raises(nf.LoiNap, match="Mã C có lỗi"):
        nf.bien_dich(gcc, None, fw)
    assert (fw / "build" / nf.BIN_MAC_DINH.name).read_bytes() == cu
    c.write_bytes(goc + b"\nconst int them_c52 = 52;\n")
    d = nf.bien_dich(gcc, None, fw)
    assert not nf.nguon_da_doi(fw) and nf.kiem_file(d)["khop_sha"]
