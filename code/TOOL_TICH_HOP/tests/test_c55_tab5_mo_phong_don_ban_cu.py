"""C55 (23/12): Tab 5 lấy chữ từ Tab 1, mô phỏng đi trọn đường với trọng lực đúng, đồ thị tách rung khâu và rung động cơ, bỏ bản cũ."""
import os
import sys
import time
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests"))
from test_c29_du_lieu_robot import _tk_root  # noqa: E402
from test_c51_giao_dien_gon import GON, _doi  # noqa: E402
from tich_hop import bang_stm32_day_du as bsd, don_ban_cu as dbc  # noqa: E402


@pytest.fixture(scope="module")
def ke_hoach():
    from tich_hop.dieu_khien import kiem_tra_quy_dao
    from tich_hop.ghep_chu import tao_quy_dao
    kh = kiem_tra_quy_dao(tao_quy_dao("I", 40.0), nguon_datn="v461")
    assert kh.ok
    return kh


@pytest.mark.skipif(not GON.is_file(), reason="không có DATN_code_goc trên máy này")
def test_tab5_lay_chu_tu_tab1(tmp_path, monkeypatch):
    import app as app_mod
    root = _tk_root()
    monkeypatch.setattr(bsd, "THU_MUC_TAM", tmp_path)
    monkeypatch.setenv(bsd.ENV_REALTIME, str(GON))
    try:
        ui = app_mod.AppTichHop(root, raise_errors=True)

        def con(w):
            for c in w.winfo_children():
                yield c
                yield from con(c)
        dai = [w for w in con(ui.tab_bang_stm32) if not str(w).startswith(str(ui.khung_bang))]
        assert not [w for w in dai if w.winfo_class() == "TEntry" and str(w.cget("textvariable")) == str(ui.var_chuoi)]   # không còn ô gõ chữ ở Tab 5
        ui.notebook.select(ui.tab_ghep)
        ui.var_chuoi.set("I"); ui.var_co_chu.set("40")
        assert ui.on_tao_va_xem() is not None
        ui.notebook.select(ui.tab_bang_stm32)
        _doi(root, lambda: ui._qd_da_dua is not None and ui._qd_da_dua is ui.quy_dao, 60)
        assert ui.quy_dao.meta["chuoi"] == "I" and ui.bang_stm32.so_diem() > 10
        ui.notebook.select(ui.tab_ghep); root.update()
        ui.var_chuoi.set("L")                                                  # gõ chữ mới, quên bấm tạo
        ui.notebook.select(ui.tab_bang_stm32)
        _doi(root, lambda: ui._qd_da_dua is ui.quy_dao and ui.quy_dao.meta["chuoi"] == "L", 60)
        assert [p.name for p in tmp_path.glob("*.xlsx")] == ["quydao_L.xlsx"]    # file tạm của chữ cũ đã bỏ
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        import tkinter as tk
        f = Figure(); t = f.suptitle("Rung tại ĐỘNG CƠ (encoder)")                # đồ thị của tool giữ nguyên chữ, không bị đổi thành 'góc thực tế'
        FigureCanvasTkAgg(f, master=tk.Toplevel(root)).draw()
        assert t.get_text() == "Rung tại ĐỘNG CƠ (encoder)"
        ui.on_dong_bang_stm32()
    finally:
        root.destroy()


def test_mo_phong_tron_duong_va_rung_khau(ke_hoach):
    """Đi trọn HOME → viết → HOME: không còn cú vọt giả ở cuối; khâu êm hơn động cơ; bù trọng lực kéo sai số đầu bút xuống."""
    from tich_hop.lqg.gains import doc_he_so, doc_he_so_lqr
    from tich_hop.so_sanh_rung import bang_so_sanh, tinh_so_sanh, ve_hinh
    p = ke_hoach.points_goc
    kq = tinh_so_sanh(np.radians(p[:, 1:7]), p[:, 0] - p[0, 0], doc_he_so(), doc_he_so_lqr(), but_xuong=np.asarray(ke_hoach.but_xuong_planned, bool))
    c = kq["che_do"]
    for m in ("LQR", "LQG"):
        r = c[m]
        assert r["giam_rung_tcp_%"] > 40 and r["giam_rung_khau_%"] > 40 and r["giam_TCP_RMS_%"] > 30, (m, r["giam_rung_tcp_%"], r["giam_rung_khau_%"], r["giam_TCP_RMS_%"])
        assert r["rung_tcp_max_mm"] < c["KHÔNG"]["rung_tcp_max_mm"] and r["tu_ngat"] == 0 and r["bu_du_cuoi"] <= 1
    assert len(bang_so_sanh(kq)) == 3 and set(ve_hinh(kq)) == {"tong_quan", "vao_ra"}


def test_trong_luc_trong_mo_phong_dung_tai_tung_tu_the(ke_hoach):
    """Võng tĩnh khi dừng ở tư thế viết phải bằng (g(q) − g(HOME)) / độ cứng, không phải đạo hàm tại một tư thế nhân cả quãng đi."""
    from tich_hop.lqg.gains import doc_he_so, doc_he_so_lqr
    from tich_hop.lqg.mo_hinh import kk_v461, mg_v461
    from tich_hop.lqg.mo_phong import mo_phong_3_che_do
    q0, q1 = np.radians([0, 90, 0, 0, -90, 0]), np.radians([-4, 72, -16, 7, -72, -7])
    t = np.arange(0, 6.001, 0.02); x = np.clip((t - 0.5) / 2.0, 0, 1); s = x ** 3 * (10 - 15 * x + 6 * x ** 2)
    o = mo_phong_3_che_do(q0 + s[:, None] * (q1 - q0), t, gains=doc_he_so(), lqr_gains=doc_he_so_lqr(), seed=1, model="v461", quantize=False)["KHONG"]
    vong = np.asarray(o["q_load_sim"])[-200:].mean(0) - np.asarray(o["q_enc"])[-200:].mean(0)
    dung = -(mg_v461(q1)[1] - mg_v461(q0)[1]) / np.asarray(kk_v461)
    assert np.abs(vong[1:5] - dung[1:5]).max() < 0.06e-3, (vong * 1e3, dung * 1e3)


def test_don_ban_cu_chi_bo_file_cua_tool(tmp_path):
    from tich_hop.ti_le_chu_viet import _GLYPH_CACHE_VERSION as V
    d = tmp_path / ".cache_chu"; (d / "ilc").mkdir(parents=True)
    r = tmp_path / "results"
    for x in ("sao_luu_firmware", "_tam_bang_stm32", "robot_that", "so_sanh_rung"):
        (r / x).mkdir(parents=True)
    bo = [d / "letter_0123456789abcdef01234567.npz", d / "b3x_v1_V42.5_0041.json", d / "TL31_V2_V42.4_DAU_NGA.npz", d / "ilc" / f"{'ab' * 32}.npz",
          r / "_tam_bang_stm32" / "quydao_A_20261223_113907.xlsx", r / "sao_luu_firmware" / "stm32_20261223_100635_21abeb08.bin",
          r / "so_sanh_rung" / "HOA_20261223_223130_bang.csv", r / "so_sanh_rung" / "HOA_20261223_223130_tong_quan.png"]
    giu = [r / "_tam_bang_stm32" / "quydao_HOA.xlsx", r / "sao_luu_firmware" / "stm32_20261223_222222_56b5afd4.bin", d / f"{V}_V42.5_0041.npz",
           d / "ghi_chu_cua_toi.txt", r / "sao_luu_firmware" / "ban_goc_cua_toi.bin", r / "robot_that" / "robot_20261223_111302_TAY_LQG.jsonl",
           r / "so_sanh_rung" / "HOA_bang.csv", r / "so_sanh_rung" / "anh_cua_toi.png"]
    for i, f in enumerate(bo + giu):
        f.write_bytes(b"x"); os.utime(f, (1000 + i, 1000 + i))
    assert set(dbc.can_bo(tmp_path)) == set(bo)
    assert dbc.don(dbc.can_bo(tmp_path))[0] == len(bo) and all(f.is_file() for f in giu) and not any(f.exists() for f in bo)


def test_goc_but_do_theo_chinh_chuoi_chu():
    """B3x lấy từ đường robot của chuỗi đang xem, không lấy số lưu sẵn; có số góc đã chỉnh so với video."""
    from tich_hop.dieu_khien import tao_quy_dao_kem_hien_thi
    _, h = tao_quy_dao_kem_hien_thi("Ê", 40.0, cfg={"ti_le_chu_viet": True})
    assert h["b3x"]["status"] == "OK" and h["b3x"]["max"] <= 3.0 and h["dat_c6_v31"] is True
    tb, lon = h["goc_sua_video"]
    assert 0.0 < tb < 5.0 and tb <= lon < 20.0
