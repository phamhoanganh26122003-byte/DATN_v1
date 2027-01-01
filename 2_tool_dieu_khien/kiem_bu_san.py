"""Kiểm phần LQR của LQG: mọi đường đi có thể cho robot chạy lịch sai dưới tên LQG phải thành câu báo. Không nối robot.

    python -m pytest -q kiem_bu_san.py        khoảng nửa phút
"""
import dataclasses
import re
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent)); sys.dont_write_bytecode = True
from tich_hop.b_lap_lich import bu_san as B, lq_nhin_truoc as L          # noqa: E402


@pytest.fixture(autouse=True)
def _khong_tu_dong():
    """Phép thử nào mở app thì app bật tự chọn tốc độ; tắt lại để các phép thử sau lập đúng lịch 15 mm/s."""
    from tich_hop.b_lap_lich import thoi_gian_chu as TG

    TG.TU_DONG[0] = False; TG.MUC_CHON[0] = "em"
    yield
    TG.TU_DONG[0] = False; TG.MUC_CHON[0] = "em"


@pytest.fixture(scope="module")
def ca():
    """Một lịch thật của tool (chữ I, 20 mm) và kết quả tính bù đúng của nó."""
    from tich_hop.a_ghep_chu.ghep_chu import tao_quy_dao
    from tich_hop.b_lap_lich.dieu_khien import kiem_tra_quy_dao

    kh = kiem_tra_quy_dao(tao_quy_dao("I", 20.0)); assert kh.ok, kh.issues
    P = kh.points_goc; r = B.tinh(P[:, 0] - P[0, 0], P[:, 1:7], kh.points_but[:, 1:7], np.asarray(kh.but_xuong_planned, float))
    return kh, r


def _bi_tu_choi(kh, r, chu=""):
    with pytest.raises(RuntimeError) as e: B.lap_ke_hoach(kh, r)
    assert chu in str(e.value), str(e.value)
    return str(e.value)


def test_lich_dung_thi_chay_duoc(ca):
    kh, r = ca; k2 = B.lap_ke_hoach(kh, r); tt = k2.info["bu_san"]
    assert tt["bat"] and max(tt["bu_max_xung"]) > 1 and "bu_san" not in kh.info and len(k2.prepacked_payloads) == len(kh.prepacked_payloads) and k2.prepacked_payloads != kh.prepacked_payloads


def test_khong_bu_hai_lan(ca):
    kh, r = ca; k2 = B.lap_ke_hoach(kh, r)
    assert "bù hai lần" in B.dung_duoc(k2)
    _bi_tu_choi(k2, r)


def test_ket_qua_cua_chu_khac_cung_so_nut(ca):
    """Người dùng đổi chữ trong lúc tính: kết quả cũ cùng số nút, cùng về chỗ cũ (ở đây là chính chữ đó nhỏ hơn 3 %)."""
    kh, r = ca; P = kh.points_goc; q = P[0, 1:7] + .97 * (P[:, 1:7] - P[0, 1:7]); d = L._bang(P[:, 0] - P[0, 0], *L._tron_thuong(P[:, 0] - P[0, 0], q))
    _bi_tu_choi(kh, dict(b=r["b"], **d), "không phải của lịch này")


def test_lich_chua_bu_khong_duoc_mang_ten_da_bu(ca):
    kh, r = ca; g = kh.pvt_q46_info["q46_dict"]; goc = {k: np.asarray(g[k]) for k in B.KHOA}
    _bi_tu_choi(kh, dict(b=np.zeros_like(r["b"]), **goc), "chưa được bù")
    _bi_tu_choi(kh, dict(b=r["b"], **goc))                    # phần bù đúng nhưng bảng nút là bảng gốc


def test_phan_bu_lech_ca_duong(ca):
    kh, r = ca; b = r["b"].copy(); b[:, 0] += .01             # bảng nút là số tương đối nên không tự lộ ra
    _bi_tu_choi(kh, dict(r, b=b), "hai đầu")


def test_toc_do_nhay_giua_hai_doan(ca):
    kh, r = ca; v = r["v1_raw"].copy(); k = len(v) // 2; v[k, 5] += 3
    _bi_tu_choi(kh, dict(r, v1_raw=v), "tốc độ")


def test_mat_dau_but_cham_giay(ca):
    """Không có dấu bút chạm giấy thì phép so lệch 1 mm ở đầu bút không còn gì để so, trước đây coi như đạt."""
    kh, r = ca; _bi_tu_choi(dataclasses.replace(kh, but_xuong_planned=np.zeros(len(kh.points_goc), bool)), r)


@pytest.mark.parametrize("sua", [lambda r: {k: v for k, v in r.items() if k != "dp"}, lambda r: dict(r, dp=r["dp"] + .4), lambda r: dict(r, v0_raw=r["v0_raw"][:, :5]), lambda r: dict(r, b=r["b"] * np.nan)])
def test_ket_qua_thieu_hoac_sai_kieu(ca, sua):
    kh, r = ca; _bi_tu_choi(kh, sua(r))


def test_vuot_7_8_vong_moi_giay_thi_bao(ca):
    """Khớp 3 lên 9 vòng/s: vượt trần 7,8 mà vẫn dưới safe_motor_rps của nguồn v461 (13,9)."""
    kh, _ = ca; t = np.arange(111) * .02; u = np.clip((t - .1) / 2., 0, 1); q = np.tile(kh.points_goc[0, 1:7], (111, 1)); gh = np.array([-3., 3.]) + q[0, 2]; d = 9 * 2 / 1.875 * 4000 * np.degrees(L.DQ[2]); q[:, 2] += (d if gh[1] < 0 else -d) * (10 * u**3 - 15 * u**4 + 6 * u**5)
    b = np.zeros((111, 6)); b[30:80, 0] = 6 * np.degrees(L.DQ[0]) * np.sin(np.pi * np.arange(50) / 50)**2; P = np.column_stack([t, q]); x = np.zeros(111, bool); x[40:70] = True
    k2 = dataclasses.replace(kh, points_goc=P, points_but=P, but_xuong_planned=x, pvt_q46_info={"q46_dict": L._bang(t, *L._tron_thuong(t, q))})
    try: B.lap_ke_hoach(k2, dict(b=b, **L._bang(t, *L._tron_thuong(t, q + b))))
    except RuntimeError as e: assert "vượt giới hạn động cơ" in str(e) and "góc khớp" not in str(e), str(e)
    else: pytest.fail("lịch 9 vòng/s được nhận")


@pytest.mark.parametrize("du_lieu", [b"", b"chu in lan vao", b"PK\x03\x04cut"])
def test_npz_hong_thanh_cau_bao(du_lieu):
    with pytest.raises(RuntimeError): B.doc_ket_qua(du_lieu)


def test_qua_gio_thanh_cau_bao(ca):
    with pytest.raises(RuntimeError, match="giây"): B.chay_rieng(B.dau_vao(ca[0]), cho_s=.01)


def test_ke_hoach_khong_dung_duoc_thanh_cau_bao(ca):
    kh = ca[0]
    for x in (None, dataclasses.replace(kh, points_but=None), dataclasses.replace(kh, points_goc=kh.points_goc[:1]), dataclasses.replace(kh, points_but=kh.points_but[:-1]), dataclasses.replace(kh, pvt_q46_info=None)):
        assert B.dung_duoc(x)
        with pytest.raises(RuntimeError): B.dau_vao(x)


def test_loi_trong_tien_trinh_rieng_khong_thanh_lich(ca):
    """Tiến trình tính gặp số lạ thì trả lý do, không trả bảng chưa bù."""
    import io

    with np.load(io.BytesIO(B.dau_vao(ca[0]))) as z: d = {k: z[k].copy() for k in z.files}
    d["q"][300, 2] += 1.                                        # giật một nút: vượt gia tốc
    f = io.BytesIO(); np.savez(f, **d)
    with pytest.raises(RuntimeError, match="vượt giới hạn"): B.chay_rieng(f.getvalue())


def test_cong_cuoi_truoc_khi_gui(ca):
    kh, r = ca; k2 = B.lap_ke_hoach(kh, r); g = B.kiem_truoc_khi_gui
    assert g(k2, 4) == "" and g(kh, 0, False) == "" and "bù hai lần" in g(k2, 1) and "chưa cộng phần LQR" in g(kh, 4) and g(k2, 0, False) and g(None, 4)
    assert "khác bảng nút" in g(dataclasses.replace(k2, prepacked_payloads=kh.prepacked_payloads), 4)


@pytest.fixture(scope="module")
def tool():
    """Cửa sổ tool thật; máy không có màn hình hay tkinter thì bỏ qua."""
    tk = pytest.importorskip("tkinter"); import app as A
    try: goc = tk.Tk()
    except tk.TclError: pytest.skip("không có màn hình")
    w = _lop_cua_so(A)(goc); w._raise_errors = True; goc.update(); yield w
    try: goc.destroy()
    except tk.TclError: pass


def _lop_cua_so(A): return next(v for v in vars(A).values() if isinstance(v, type) and hasattr(v, "on_sang_robot_that"))


def test_go_chu_khac_roi_xuat_thi_khong_dung_chu_cu(tool, tmp_path):
    w = tool; w.var_chuoi.set("I"); w.var_co_chu.set("20"); w.on_tao_va_xem(); assert w.quy_dao.meta["chuoi"] == "I"
    w.var_chuoi.set("L"); w.xuat_excel_chuoi_hien_tai(tmp_path / "b.xlsx"); assert w.quy_dao.meta["chuoi"] == "L"


def test_doi_cho_dat_giay_hay_co_chu_roi_xuat_excel_thi_theo_o_moi(tool, tmp_path):
    w = tool; w.var_chuoi.set("I"); w.var_co_chu.set("20"); w.on_tao_va_xem(); x0 = w.quy_dao.xyz_mm[:, 1].mean(); w.var_giay_y.set("60")
    try: w.xuat_excel_chuoi_hien_tai(tmp_path / "a.xlsx"); assert abs(w.quy_dao.xyz_mm[:, 1].mean() - x0) > 30
    finally: w.var_giay_y.set("")


@pytest.fixture
def an_kieu_cu(monkeypatch):
    """Hai phép thử phần lập lịch và bù tay lắc so tỉ lệ với đường bút ấn sâu ngày 30/12: giữ đúng đường đó làm ca thử, không đổi mức so."""
    from tich_hop.a_ghep_chu import ngoi_that as nt

    monkeypatch.setattr(nt, "thong_so", lambda cfg=None: {**nt.MAC_DINH, "bat": False})


def _lap(chu, co, **k):
    from tich_hop.a_ghep_chu.ghep_chu import tao_quy_dao
    from tich_hop.b_lap_lich.dieu_khien import kiem_tra_quy_dao
    return kiem_tra_quy_dao(tao_quy_dao(chu, co, **k))


def test_chu_nho_khong_bi_ham_toi_gan_dung_yen():
    """Mức hãm của các nút sát nhau từng bị nhân dồn: PHƯỢNG cỡ 10 mm viết mất 732 giây, cỡ 60 mm chỉ 125 giây."""
    k = _lap("PHƯỢNG", 10.); assert k.ok and k.duration_s < 90, k.duration_s


def test_chu_ngoai_tam_voi_thi_tra_ly_do():
    k = _lap("AN", 40., vi_tri_giay=dict(tam_xy_mm=[600, 0], paper_z_robot_mm=0, paper_yaw_deg=0)); assert not k.ok and any("tầm với" in str(x) for x in k.issues), k.issues


def test_bu_theo_robot_trong_file_cau_hinh(ca, tmp_path, monkeypatch):
    """configs/bu_san_robot.json chọn bù cho robot nào; tên bộ đi theo kế hoạch. File hỏng thì thành câu báo, không lặng lẽ dùng bộ khác."""
    f = tmp_path / "bu_san_robot.json"; monkeypatch.setattr(B, "CAU_HINH_ROBOT", f); assert B.tham_so_robot() == {}
    f.write_text('{"khop": "nhan_dang"}', "utf-8-sig"); kh, r0 = ca; r = B.chay_rieng(B.dau_vao(kh)); k2 = B.lap_ke_hoach(kh, r); assert "24/12" in k2.info["bu_san"]["bo_thong_so"] and np.abs(r["b"] - r0["b"]).max() > 0
    for x in ('{"khop": ', '["nhan_dang"]', '{"kop": "nhan_dang"}'):
        f.write_text(x, "utf-8")
        with pytest.raises(RuntimeError, match="bu_san_robot"): B.dau_vao(kh)
    f.write_text('{"khop": "sai"}', "utf-8")
    with pytest.raises(RuntimeError): B.chay_rieng(B.dau_vao(kh))


# ---------------- A4: đi chậm qua chỗ khớp đổi chiều ----------------
def _duong_but(k):
    """Đường mũi bút từng 4 ms (mm), lúc nào chạm giấy, và lúc chạm giấy nới thêm 0,2 s hai đầu."""
    from scipy.interpolate import CubicSpline
    from scipy.ndimage import binary_dilation
    from tich_hop.dung_chung.chuan_he_truc import fk_dau_but
    B = np.asarray(k.points_but, float); t = B[:, 0] - B[0, 0]; x = np.arange(0, t[-1], .004); c = np.interp(x, t, np.asarray(k.but_xuong_planned, float)) > .999
    return fk_dau_but(np.radians(CubicSpline(t, B[:, 1:7], bc_type="clamped")(x)))[1], c, binary_dilation(c, iterations=50)


@pytest.mark.parametrize("chu", ["S", "M", "ĐẸP"])
def test_cham_cho_doi_chieu_ma_net_giu_nguyen(chu, monkeypatch, an_kieu_cu):
    """So lịch mới với lịch cũ: nét lệch không quá 0,1 mm, bút không chậm hơn 5 mm/s giữa nét, và khớp 2 đảo chiều êm hơn hẳn."""
    from tich_hop.b_lap_lich import duong_lien_mach as D, loc_quy_dao as F
    from scipy.spatial import cKDTree
    moi = _lap(chu, 40.); cu_d, cu_f = D.tuy_chon, F.tuy_chon
    monkeypatch.setattr(D, "tuy_chon", lambda g=None: cu_d({**(g or {}), "cham_doi_chieu": False})); monkeypatch.setattr(F, "tuy_chon", lambda g=None: cu_f({**(g or {}), "chong_pha_s": 0., "di_ve_nhanh": False})); cu = _lap(chu, 40.); assert moi.ok and cu.ok
    (A, a, ar), (P, p, pr) = _duong_but(cu), _duong_but(moi)
    for X, Y in ((P[p], A[ar]), (A[a], P[pr])):
        i = cKDTree(Y).query(X)[1]; d = np.full(len(X), 9.)
        for u, v in ((-1, 0), (0, 1)):                                       # khoảng cách tới đường gấp khúc, không phải tới từng điểm
            S, E = Y[np.clip(i + u, 0, len(Y) - 1)], Y[np.clip(i + v, 0, len(Y) - 1)]; n = ((E - S)**2).sum(1); g = np.clip(((X - S) * (E - S)).sum(1) / np.maximum(n, 1e-12), 0, 1); d = np.minimum(d, np.linalg.norm(S + g[:, None] * (E - S) - X, axis=1))
        assert d.max() < .1, d.max()
    v = np.linalg.norm(np.gradient(P, axis=0), axis=1) / .004; m = np.diff(np.r_[0, p.astype(int), 0]); assert min(v[i + 75:j - 75].min() for i, j in zip(np.flatnonzero(m == 1), np.flatnonzero(m == -1)) if j - i > 170) > 5.

    def dao(k):                                                              # gia tốc khớp 2 lúc đảo chiều trên giấy, vòng/s²
        B = np.asarray(k.points_but, float); q = np.radians(B[:, 2]) / B2; a = np.gradient(np.gradient(q, .02), .02); s = np.flatnonzero(np.diff(np.sign(np.diff(q))) != 0) + 1; return np.abs(a[[i for i in s if np.asarray(k.but_xuong_planned)[i]]]) / 4000
    B2 = 2 * np.pi / 4000 / B.TI_SO[1]; assert dao(moi).mean() < .5 * dao(cu).mean(), (dao(moi).mean(), dao(cu).mean())


def test_nut_lech_dung_hai_xung_van_nhan(ca):
    """Luật cho nút lệch tối đa 2 xung; hệ số đổi độ sang xung ở hai nơi lệch nhau chút xíu nên lệch đúng 2 xung từng bị báo nhầm là lịch của chữ khác (PHẸ, VẢNH cỡ 20 mm)."""
    kh, r = ca; P = kh.points_goc; b = r["b"].copy(); x = np.radians(P[:, 1:7] + b) * np.asarray(B.TI_SO, float) * 4000 / (2 * np.pi); n = np.vstack([np.zeros((1, 6)), np.cumsum(r["dp"], 0)]) + np.floor(x[0] + .5)
    k = len(P) // 2; bang = [np.asarray(r[z], np.int64) for z in B.KHOA]; lech = lambda d: np.degrees((n[k, 3] + d - x[k, 3]) * 2 * np.pi / 4000 / B.TI_SO[3])
    for d, dat in ((2.00003, True), (2.2, False)): c = b.copy(); c[k, 3] += lech(d); assert (B._khac_lich(P, c, bang, kh.pvt_q46_info["q46_dict"], np.asarray(kh.but_xuong_planned, bool)) == "") == dat


@pytest.mark.parametrize("chu", ["AN KHANG THỊNH VƯỢNG", "DUỐNG BON QUÁI KHỰ"])
def test_cum_chu_dai_khong_vuot_gia_toc_khop_1(chu):
    """Bút bay một đoạn dài, khớp 1 chạy sát trần gần 1 giây; bản cũ làm tròn ra 6,56-6,72 vòng/s² và tool từ chối."""
    import thu_tool
    r = thu_tool.mot(chu, 20., True); assert r["tt"] == "DAT", r.get("vi")


# ---- cửa sổ K, u
@pytest.fixture
def cau_hinh(tmp_path, monkeypatch):
    from tich_hop.d_lqr_lqg import he_so_lqr as H

    monkeypatch.setattr(H, "CAU_HINH", tmp_path / "he_so.json"); return H


def test_u_moi_chi_dung_khi_da_chon(ca, cau_hinh):
    """Mặc định chữ ghép giữ cách tính cũ; chọn 'u mới' thì lịch vẫn phải qua đủ các cổng của tool."""
    H = cau_hinh; kh, r = ca; assert not H.dang_dung()
    hs = H.mac_dinh(); hs["chu"] = "moi"; H.luu(hs); assert H.dang_dung()
    P = kh.points_goc; r2 = B.tinh(P[:, 0] - P[0, 0], P[:, 1:7], kh.points_but[:, 1:7], np.asarray(kh.but_xuong_planned, float))
    assert np.abs(r2["b"] - r["b"]).max() > 1e-3 and B.lap_ke_hoach(kh, r2).info["bu_san"]["bo_thong_so"].startswith("log 28/12/2026")


def test_bo_so_hong_thi_bao_loi(cau_hinh):
    H = cau_hinh; hs = H.mac_dinh(); hs["do_cung"] = [800, 2900, 3050, 4000, -1]
    with pytest.raises(ValueError): H.luu(hs)
    H.CAU_HINH.write_text("{hỏng", encoding="utf-8")
    with pytest.raises(RuntimeError): H.doc()


def test_mat_buoc():
    """Đang bám tốt rồi văng ra thì báo đúng khớp; khớp lệch sẵn từ đầu bài thì không xét."""
    from tich_hop.e_robot_that.noi_u_excel import _mat_buoc

    ok = [False] * 5; assert _mat_buoc([[9000, 3, 3, 3, 3, 0]] * 7, ok, 1500.) is None
    assert _mat_buoc([[9000, 1400, 3, 3, 3, 0]] * 7, ok, 1500.) is None and _mat_buoc([[9000, 1700, 3, 3, 3, 0]] * 7, ok, 1500.) == 1


@pytest.mark.parametrize("lech", [[1, 0, 0, 0, 0, 0], [900, -300, 150, 40, -77, 12], [0, -20000, 0, 0, 0, 0], [40000, 9000, -30000, 5000, 7000, 3000]])
def test_chay_tay_co_bu(lech, cau_hinh):
    """Chạy tay có bù phải tới đúng từng xung, đứng yên đủ lâu ở cuối để STM32 trả phần bù về 0, và nằm trong trần tốc độ, gia tốc."""
    from tich_hop.d_lqr_lqg import he_so_lqr as H
    from tich_hop.e_robot_that import chay_tay_co_bu as T

    n0 = np.rint(np.radians([0, 90, 0, 0, -90, 0]) / H.DQ).astype(np.int64); n1 = n0 + np.array(lech)
    r = T.lap_lich(T.duong_em(n0, n1, np.full(6, T.TOC_DO_TAY * 4000), T.HE_GIA_TOC * np.minimum(H.GIA_TOC_TRAN * 4000, 20000)), H.mac_dinh())
    m = round(T.YEN_THU_BU_S / T.NUT_S)
    assert (r["dp"].sum(0) == n1 - n0).all() and not r["dp"][-m:].any() and not r["v0"][0].any() and not r["v1"][-1].any() and (r["v0"][1:] == r["v1"][:-1]).all()
    assert r["v_rps"].max() <= H.TOC_DO_TRAN + .15 and (r["a_rps2"] <= 1.5 * H.GIA_TOC_TRAN).all()
    x = H.duong_tu_bang(r["dt_slots"], r["dp"], r["v0"], r["v1"]) + n0; k = len(r["c"]); assert np.abs(x[:k] - r["c"]).max() < 2.0


@pytest.mark.parametrize("ten,co", [("B", 40.0), ("Ơ", 40.0), ("HOA", 20.0), ("D", 70.0)])
def test_d1_d3_co_dinh_2_giay(ten, co):
    """Đoạn đi vào và về HOME luôn đúng 2 giây; đoạn viết không đổi so với khi để tự tính."""
    from tich_hop.a_ghep_chu.ghep_chu import tao_quy_dao
    from tich_hop.b_lap_lich import loc_quy_dao as L
    from tich_hop.b_lap_lich.dieu_khien import kiem_tra_quy_dao

    k = kiem_tra_quy_dao(tao_quy_dao(ten, co)); d = k.phase_durations_s
    assert k.ok and abs(d[0] - L.D1_D3_S) < 1e-9 and abs(d[2] - L.D1_D3_S) < 1e-9
    n1, n2, n3 = k.phase_points; P = np.asarray(k.points_goc)
    assert abs(P[n1 - 1, 0] - P[0, 0] - 2.0) < 1e-6 and abs(P[-1, 0] - P[-n3, 0] - 2.0) < 1e-6 and not np.asarray(k.but_xuong_planned)[:n1].any() and not np.asarray(k.but_xuong_planned)[-n3:].any()


def test_d1_d3_khong_noi_tran_khi_dat_cham():
    """Đặt v/s thấp thì đoạn đi vào dài hơn 2 giây kèm ghi chú, không vượt v/s đang đặt."""
    from tich_hop.a_ghep_chu.ghep_chu import tao_quy_dao
    from tich_hop.b_lap_lich.dieu_khien import kiem_tra_quy_dao

    v = (4.5, 3.0, 3.0, 11.9, 11.7, 1.5); k = kiem_tra_quy_dao(tao_quy_dao("A", 40.0), v_max_rps=v)
    d = k.pvt_q46_info["q46_dict"]; tb = np.abs(np.asarray(d["dp"]) / (np.asarray(d["dt_slots"])[:, None] / 4e5)).max(0) / 4000
    assert k.ok and k.phase_durations_s[0] > 2.0 and (tb <= np.array(v) + 0.02).all() and any("Đi vào" in w for w in k.warnings)


AN_TOAN_V, AN_TOAN_A = (4.5, 11.7, 13.9, 11.9, 11.7, 1.5), (6.0, 25.0, 30.0, 30.0, 29.0, 4.0)


@pytest.mark.parametrize("ten", ["B", "Ơ"])
def test_doi_v_a_thi_lap_lai_dung_va_net_khong_lech(ten):
    """Đổi v/s, v/s² như các preset của bảng rồi tính: tốc độ viết đổi theo, không vượt v/s, nét vẫn sát đường chữ, không mất bước lọc êm, trả số cũ thì ra lại lịch cũ."""
    from scipy.spatial import cKDTree
    from tich_hop.a_ghep_chu.ghep_chu import tao_quy_dao
    from tich_hop.b_lap_lich import duong_lien_mach as D
    from tich_hop.b_lap_lich.dieu_khien import kiem_tra_quy_dao

    qd = tao_quy_dao(ten, 40.0); m, _ = D.dung_lai(qd); X = np.asarray(m.xyz_mm); X = X[np.asarray(m.but_xuong, bool)]      # đường mực gốc của chữ, chưa lập lịch
    def lap(v, a):
        v, a = (tuple(np.minimum(x, y).tolist()) for x, y in ((v, AN_TOAN_V), (a, AN_TOAN_A))); k = kiem_tra_quy_dao(qd, v_max_rps=v, a_max_rps2=a); assert k.ok, k.issues
        loc = k.info["loc_quy_dao"]; assert k.points_but is not None and "loi" not in loc, loc
        d = k.pvt_q46_info["q46_dict"]; assert (np.abs(np.asarray(d["dp"]) / (np.asarray(d["dt_slots"])[:, None] / 4e5)).max(0) / 4000 <= np.array(v) + 0.02).all()
        Y, _, tren = _duong_but(k); e = cKDTree(X).query(Y[np.convolve(~np.asarray(_duong_but(k)[1], bool), np.ones(31), "same") == 0])[0]      # bỏ 60 ms quanh lúc đặt, nhấc bút; X cách nhau 0,4 mm nên cộng thêm tối đa 0,2 mm dọc nét
        assert np.sqrt(np.maximum(e ** 2 - 0.2 ** 2, 0)).max() < 0.13, e.max()
        assert loc["lech_net_max_mm"] < 0.12, loc
        return k, loc["v_viet_mm_s"]
    k0, v0 = lap(AN_TOAN_V, AN_TOAN_A); toc = [v0] + [lap([v] * 6, [a] * 6)[1] for v, a in ((50, 5), (25, 2.85), (1, 1))]
    assert toc == sorted(toc, reverse=True) and toc[-1] < 0.75 * toc[0] and toc[0] <= 15.5, toc
    k1, _ = lap(AN_TOAN_V, AN_TOAN_A); assert np.array_equal(k0.pvt_q46_info["q46_dict"]["dp"], k1.pvt_q46_info["q46_dict"]["dp"])


def test_excel_khong_ngan_hon_muc_bang_tinh_duoc():
    """Bảng tự tính d1 = 3,6 giây thì tool không được ép xuống 2 giây (bảng không báo khi vượt gia tốc); tính được 1,4 giây thì kéo lên đúng 2 giây."""
    from tich_hop.e_robot_that import noi_u_excel as C

    for tu, muon in (((3.6, 40.0, 1.4), (3.61, 40.0, 2.0)), ((1.4, 40.0, 1.1), (2.0, 40.0, 2.0))):
        def bang(_, manual_timing=False, phase_durations=None, **kw):
            d = tuple(tu[i] if not manual_timing or phase_durations[i] is None else phase_durations[i] for i in range(3)); return {"durations": d, "auto_durations": tu, "info": {}}
        assert np.allclose(C._lap_d1_d3(bang, None, {"v_max_rps": 1}, None)["durations"], muon)


def test_excel_doi_v_a_ma_quen_tinh():
    """File tự NHẬP: đổi v/s, v/s² (hoặc để ô trống) sau lần TÍNH thì tool biết lịch đã cũ; chữ của tool và lúc không đổi gì thì không báo."""
    from types import SimpleNamespace as N
    from tich_hop.e_robot_that.bang_stm32_day_du import BangStm32DayDu as T

    bien = lambda x: N(get=lambda: x); so = {"v": (4.5,) * 6}
    def doc():
        if so["v"] is None: raise ValueError("ô trống")
        return so["v"], (6.0,) * 6, (), ()
    a = N(raw_d2=[1], manual_time_var=bien(False), seg_times_var=bien(""), _read_motor_limits_steps=doc, _read_step_mm=lambda: 1.0, get_advanced_ui_config=lambda: {"ppr": 4000}); b = T.__new__(T); b.app, b.gon, b._du_lieu_tool = a, True, None
    assert b.excel_da_doi()                                  # chưa TÍNH lần nào
    b._o_da_tinh = b._o_tinh(); assert not b.excel_da_doi()
    so["v"] = (2.0,) * 6; assert b.excel_da_doi()
    so["v"] = None; assert b.excel_da_doi()
    b._du_lieu_tool = a.raw_d2; assert not b.excel_da_doi()


def test_lich_em_theo_dau_but_d6():
    """Đổi d6 thì lịch êm phải tính theo bút mới: ngòi vẫn chạm đúng chỗ, và trả d6 về thì lịch trùng hẳn bản đầu."""
    from tich_hop.dung_chung import chuan_he_truc as cht, nguon_dong_hoc as ndh
    try:
        k0 = _lap("B", 40.0); assert ndh.dat_dau_but(249.5) and not ndh.dat_dau_but(249.5) and ndh.dau_but_mm() == 249.5 == cht.D_MM[5]
        k1 = _lap("B", 40.0); assert k0.ok and k1.ok, k1.issues
        q0, q1 = (np.radians(np.asarray(k.points_goc, float)[:, 1:7]) for k in (k0, k1)); D = (134.0, 0, 0, 373.0, 0)
        z = [cht.fk_dau_but(q, d_mm=(*D, d))[1][np.asarray(k.but_xuong_planned, bool)][:, 2].min() for q, k, d in ((q0, k0, 258.0), (q1, k1, 249.5), (q0, k0, 249.5))]
        assert abs(z[0] - z[1]) < 0.01 and z[2] - z[0] > 5.0, z            # chạy góc của bút 258 với bút 249,5 thì ngòi hở giấy
        with pytest.raises(ValueError):
            ndh.dat_dau_but(float("nan"))
    finally:
        ndh.dat_dau_but(258.0)
    assert np.array_equal(np.asarray(_lap("B", 40.0).points_goc), np.asarray(k0.points_goc))


@pytest.mark.parametrize("chu", ["S", "HOA"])
def test_toc_do_viet(chu):
    """Chọn viết nhanh hơn: ngắn thời gian, nét vẫn sát đường chữ, vẫn dưới trần động cơ; bỏ chọn thì trùng hẳn lịch mặc định."""
    from tich_hop.b_lap_lich import duong_lien_mach as D
    from tich_hop.dung_chung.nguon_dong_hoc import lay_thong_so_nguon
    from tich_hop.d_lqr_lqg import he_so_lqr as H
    sp = lay_thong_so_nguon("v461"); k0 = _lap(chu, 40.0); truoc = k0.duration_s
    try:
        for v in (20, 25, 30, 40):
            D.chon_toc_do(v); k = _lap(chu, 40.0); assert k.ok, k.issues
            assert k.duration_s < truoc and k.info["loc_quy_dao"]["lech_net_max_mm"] < 0.2; truoc = k.duration_s
            d = k.pvt_q46_info["q46_dict"]; toc, gia, _ = H.dinh_bang(d["dt_slots"], d["dp"], np.asarray(d["v0_raw"]) / .16, np.asarray(d["v1_raw"]) / .16)
            assert (toc <= np.minimum(sp.safe_motor_rps, 7.8) + 1e-6).all() and (gia <= np.asarray(sp.safe_motor_accel_rps2) + 1e-6).all()
    finally:
        D.chon_toc_do(None)
    assert np.array_equal(np.asarray(_lap(chu, 40.0).points_goc), np.asarray(k0.points_goc))


@pytest.mark.parametrize("chu,co", [("I", 10.0), ("Đ", 40.0), ("n", 70.0), ("K", 100.0), ("HOA", 40.0)])
def test_moi_chu_viet_10_toi_15_giay(chu, co):
    """Tự chọn tốc độ: ở mọi cỡ mỗi chữ viết trong 10–15 giây, nét vẫn sát đường chữ, đường vẫn được lọc, dưới trần động cơ, thông số chọn tay không bị đổi."""
    from tich_hop.b_lap_lich import duong_lien_mach as D, thoi_gian_chu as TG
    from tich_hop.b_lap_lich.loc_quy_dao import LECH_NET_MAX_MM
    from tich_hop.dung_chung.nguon_dong_hoc import lay_thong_so_nguon
    from tich_hop.d_lqr_lqg import he_so_lqr as H
    sp = lay_thong_so_nguon("v461"); truoc = dict(D._DANG_CHON)
    try:
        TG.TU_DONG[0] = True; k = _lap(chu, co)
    finally:
        TG.TU_DONG[0] = False
    assert k.ok, k.issues
    n = len(chu); d = k.phase_durations_s; assert 10.0 * n <= d[1] <= 15.0 * n, d
    m = k.info["loc_quy_dao"]; assert m.get("bat") is not False and m["lech_net_max_mm"] <= LECH_NET_MAX_MM
    g = k.pvt_q46_info["q46_dict"]; toc, gia, _ = H.dinh_bang(g["dt_slots"], g["dp"], np.asarray(g["v0_raw"]) / .16, np.asarray(g["v1_raw"]) / .16)
    assert (toc <= np.asarray(sp.safe_motor_rps) + 1e-6).all() and (gia <= np.asarray(sp.safe_motor_accel_rps2) + 1e-6).all()
    assert (np.asarray(g["dp"]).sum(0) == 0).all() and D._DANG_CHON == truoc


def test_muc_nhanh_theo_v_a_trong_bang():
    """Mức nhanh: mỗi chữ 5–8 giây; hạ v/s² hoặc v/s trong bảng thì chữ viết chậm lại và lịch không vượt trần mới; nét vẫn sát đường chữ; thông số chọn tay không bị đổi."""
    from tich_hop.a_ghep_chu.ghep_chu import tao_quy_dao
    from tich_hop.b_lap_lich import duong_lien_mach as D, thoi_gian_chu as TG
    from tich_hop.b_lap_lich.dieu_khien import kiem_tra_quy_dao
    from tich_hop.b_lap_lich.loc_quy_dao import LECH_NET_MAX_MM
    from tich_hop.dung_chung.nguon_dong_hoc import lay_thong_so_nguon
    from tich_hop.d_lqr_lqg import he_so_lqr as H
    sp = lay_thong_so_nguon("v461"); V, A = np.asarray(sp.safe_motor_rps, float), np.asarray(sp.safe_motor_accel_rps2, float); truoc = dict(D._DANG_CHON); TG.TU_DONG[0] = True; TG.MUC_CHON[0] = "nhanh"
    for chu in ("A", "S"):
        ra = []
        for rv, ra_ in ((1.0, 1.0), (1.0, 0.5), (0.2, 1.0)):
            k = kiem_tra_quy_dao(tao_quy_dao(chu, 40.0), v_max_rps=tuple(rv * V), a_max_rps2=tuple(ra_ * A)); assert k.ok, k.issues
            i = k.info["thoi_gian_chu"]; ra.append(i["viet_moi_chu_s"]); assert i["dat"] and 5.0 <= i["viet_moi_chu_s"] <= 8.0 and k.info["loc_quy_dao"]["lech_net_max_mm"] <= LECH_NET_MAX_MM
            g = k.pvt_q46_info["q46_dict"]; toc, gia, _ = H.dinh_bang(g["dt_slots"], g["dp"], np.asarray(g["v0_raw"]) / .16, np.asarray(g["v1_raw"]) / .16)
            assert (np.asarray(toc) <= V + 1e-6).all() and (np.asarray(gia) <= A + 1e-6).all(), (chu, rv, ra_, toc, gia)      # đường phát (đã tròn xung) dưới trần an toàn
            P = np.asarray(k.points_goc, float); q = P[:, 1:7] * np.array([18.0, 70, 100, 33, 21, 1]) / 360; w = np.gradient(q, P[:, 0], axis=0)      # đường trơn dưới đúng trần đặt trong bảng
            assert (np.abs(w).max(0) <= rv * V + 0.01).all() and (np.abs(np.gradient(w, P[:, 0], axis=0)).max(0) <= ra_ * A + 0.1).all(), (chu, rv, ra_, np.abs(w).max(0))
        assert ra[1] > ra[0] + 0.3 and ra[2] > ra[0] + 0.3, ra
    assert D._DANG_CHON == truoc


def test_phan_bu_lqg_theo_dau_but_d6():
    """Đổi d6 thì phần bù LQG tính theo đúng bút đó, kể cả ở tiến trình riêng; M, G không đổi nên hệ số trong STM32 vẫn đúng."""
    from tich_hop.d_lqr_lqg import mo_hinh as mh
    from tich_hop.dung_chung import chuan_he_truc as cht, nguon_dong_hoc as ndh
    q = np.radians([[0, 90, 0, 0, -90, 0], [10, 60, -20, 5, -70, 8.0]]); M0 = [mh.mg_v461(z) for z in q]
    try:
        ndh.dat_dau_but(249.5); assert np.abs(mh.tcp_batch_v461(q) * 1e3 - cht.fk_dau_but(q)[1]).max() < 1e-9
        assert all(np.abs(a - b).max() < 1e-12 for z, m in zip(q, M0) for a, b in zip(mh.mg_v461(z), m))
        k = _lap("B", 40.0); r = B.chay_rieng(B.dau_vao(k)); assert float(r["d6_mm"]) == 249.5; assert B.lap_ke_hoach(k, r).info["bu_san"]["d6_mm"] == 249.5
        P = np.asarray(k.points_goc, float); a = (P[:, 0] - P[0, 0], P[:, 1:7], np.asarray(k.points_but, float)[:, 1:7], np.asarray(k.but_xuong_planned, float)); assert np.array_equal(B.tinh(*a, B.tham_so_robot())["b"], r["b"])
        mh.dat_d6(258.0); sai = B.tinh(*a, B.tham_so_robot()); assert not np.array_equal(sai["b"], r["b"])
        with pytest.raises(RuntimeError, match="d6"):          # phần bù của bút khác thì không nhận
            B.lap_ke_hoach(k, sai)
    finally:
        mh.dat_d6(258.0); ndh.dat_dau_but(258.0)


# ---------------- K, L và rung sau LQG ----------------
def test_k_l_trung_file_h_va_ghi_doc_lai(tmp_path):
    """Bộ gốc (C116) phải sinh lại đúng từng byte phần mã của file .h đang nạp; ghi bộ khác rồi đọc lại phải ra đúng bộ đó; bộ kém ổn định thì không cho ghi."""
    from tich_hop.d_lqr_lqg import lqg_phan_lech as G
    from tich_hop.e_robot_that.rung_sau_lqg import doi_bo

    f = tmp_path / "lqg_phan_lech_he_so.h"; assert G.ghi_h(G.THAM_SO, f) and not G.ghi_h(G.THAM_SO, f) and G.doc_h(f) == {k: tuple(map(type(v[0]), v)) for k, v in G.THAM_SO.items()}
    b = doi_bo(G.THAM_SO, 1, "R", 60); assert G.ghi_h(b, f) and G.doc_h(f)["R"][1] == 60 and G.doc_h(f)["R"][3] == 1000
    s = f.read_text("utf-8"); x = re.search(r"0\.\d{6,}f", s.split("LQGL_HS[6]")[1]).group(); f.write_text(s.replace(x, "0.5" + x[2:], 1), encoding="utf-8")
    with pytest.raises(ValueError, match="sửa tay"): G.doc_h(f)
    with pytest.raises(ValueError, match="dự trữ"): G.ghi_h(doi_bo(G.THAM_SO, 1, "R", 0.2), f)
    with pytest.raises(ValueError, match="khoảng"): G.ghi_h(doi_bo(G.THAM_SO, 3, "V", 0), f)
    assert G.THAM_SO["bat"] == (1,) * 6 and G.kiem_bo(G.THAM_SO) == "" and G.du_tru(G.khop(G.THAM_SO, 2))[0] >= 4      # cả 6 khớp đều chạy LQG; khớp 3 chừa dự trữ lớn vì từng tự rung
    if G.FILE_H.is_file(): assert G.kiem_bo(G.doc_h()) == ""


def test_bu_tay_lac(an_kieu_cu):
    """Khớp 1 đi thêm cho cánh tay lắc: hai đầu bằng 0, vẫn qua mọi cổng tốc độ và gia tốc, cùng thời gian; tay lắc theo mô hình đo được thì đầu bút lệch ít hơn hẳn."""
    from tich_hop.d_lqr_lqg import lqg_phan_lech as G

    kh = _lap("I", 20.0); assert kh.ok, kh.issues
    P = np.asarray(kh.points_goc, float); t = P[:, 0] - P[0, 0]; but = np.asarray(kh.but_xuong_planned, float); r = [B.tinh(t, P[:, 1:7], kh.points_but[:, 1:7], but, {"khop": "nhan_dang", "tay": x}) for x in (0.0, 1.0)]
    k2 = B.lap_ke_hoach(kh, r[1]); assert k2.info["bu_san"]["tay_lac"] > 0 and k2.duration_s == kh.duration_s and np.abs(r[1]["b"][[0, -1]]).max() == 0
    x = np.arange(0, t[-1], 1e-3); v = np.interp(x, t, but) > .99; tam = np.interp(x, t, np.linalg.norm(L.mh.tcp_batch_v461(np.radians(P[:, 1:7]))[:, :2], axis=1) * 1e3); lech = []
    for y in r:                                              # tay đi theo động cơ, tần số 1975 / tầm với, tắt dần 0,045
        d = np.interp(x, t, P[:, 1] + y["b"][:, 0]); w = 2 * np.pi * G.TAY_F / tam; p = 0.0; q = d[0]; e = np.empty(len(x)); dv = np.gradient(d) * 1e3
        for i in range(len(x)):
            p += 1e-3 * (-2 * .045 * w[i] * (p - dv[i]) - w[i] ** 2 * (q - d[i])); q += 1e-3 * p; e[i] = q
        e = np.radians(e - np.interp(x, t, P[:, 1])) * tam; e = e - np.convolve(e, np.ones(500) / 500, "same"); lech.append(e[v].std())
    assert lech[1] < .7 * lech[0], lech


def test_khop_1_khong_tu_lac():
    """31/12 13:03: C114 làm cánh tay tự lắc 4,4 Hz. Tính cả tay lắc thì C114 phải lộ ra là mất ổn định và bị chặn ghi; bộ đang dùng phải tắt dần ở mọi tầm với."""
    from tich_hop.d_lqr_lqg import lqg_phan_lech as G

    assert "dự trữ" in G.kiem_bo(G.C114) and G.du_tru(G.khop(G.C114, 0))[0] < 1 and G.du_tru(G.khop(G.THAM_SO, 0))[0] > 4
    n = 16000; d = np.zeros(n); d[500:620] = 15.0; X = np.zeros(n); cuoi = lambda ts, r: np.ptp(G.vong_kin(d, X, 0, ts, tam=np.full(n, float(r)))["e"][-1000:])
    assert cuoi(G.C114, 600) > 20 and all(cuoi(b, r) < 1 for b in (G.THAM_SO, G.C115) for r in (330, 450, 600))


def test_vong_kin_giam_lech_va_dung_lai_duoc():
    """Lệch chậm và gợn 80 xung phải giảm; từ encoder sau khi bù và xung bù ghi 7 ms một lần phải dựng lại được lệch ban đầu."""
    from tich_hop.d_lqr_lqg import lqg_phan_lech as G

    n = 12000; t = np.arange(n) / 1e3; X = np.rint(1.1 * np.arange(n)); d2 = 12 * np.sin(2 * np.pi * .9 * t); d4 = 3 * np.cos(2 * np.pi * X / 80)
    for j, d in ((0, d2), (1, d2), (2, d2), (3, d4), (4, d2)):
        X = X * 0 if j == 0 else np.rint(1.1 * np.arange(n))       # khớp 1: d không gồm độ chậm của driver nên cho lệnh đứng yên
        a = G.vong_kin(d, X, j, G.THAM_SO); assert not a["tu_ngat"] and np.std(a["e"][3000:]) < (.5 if j in (1, 3) else 1.0) * np.std(d[3000:]), j
        m = np.full(n, np.nan); m[6::7] = a["u"][6::7]; d0, u, s = G.nhieu_ngoai(a["e"], X, j, G.THAM_SO, m); assert s < 0.7 and np.sqrt(np.mean((d0 - d)[3000:] ** 2)) < 0.7, (j, s)


def test_do_rung_tren_log_that():
    """Có log thật trên máy thì tính lại với đúng bộ robot đã chạy phải ra gần số đo (dưới 10 %)."""
    from tich_hop.e_robot_that import cua_so_he_so as C, rung_sau_lqg as R

    for ten, f in C.cac_log():
        try:
            z = R.lay_log(f)
        except ValueError:
            continue
        if z["lqg"] and len(z["t"]) < 60000:
            bo = z["bo_chay"]; do, tinh = R.do_that(z)["um"], R.sau(z, bo)["um"]; assert abs(tinh / do - 1) < 0.10, (ten, do, tinh); return
    pytest.skip("chưa có log LQG dùng được")


def test_vung_viet_tu_xuong_dong():
    """30/12: 'bách khoa' 60 mm một dòng thì đầu bút ra tới 635 mm. Phải tự thành hai dòng và mọi điểm nằm trong vùng viết; chuỗi vừa thì giữ một dòng."""
    from tich_hop.a_ghep_chu import vung_viet as v
    from tich_hop.b_lap_lich.dieu_khien import tao_quy_dao_kem_hien_thi as tao
    def lam(c, u):
        qd = tao(chuoi=c, co_chu_mm=u, khoang_chu=0.3 * u, khoang_dong=5 * u, vi_tri_giay={"kho_giay": "FREE", "vung_viet": True},
                 cfg={"ti_le_chu_viet": True, "he_so_rong": 1.0, "phien_ban_xu_ly_anh": "V42.5", "nguon_datn": "v461"})[0]
        return qd, qd.meta["ti_le_chu_viet"]["vung_viet_robot"]
    qd, k = lam("bách khoa", 60.0)
    r = np.hypot(qd.xyz_mm[:, 0], qd.xyz_mm[:, 1])
    assert k["dat"] and k["dong"] == ["bách", "khoa"] and v.R_TRONG <= r.min() and r.max() <= v.R_NGOAI and k["du_khop_do"] >= v.DU_KHOP
    assert qd.meta["chuoi"] == "bách khoa"
    a, b = [np.array([c["baseline_y_mm"] for c in qd.meta["ti_le_chu_viet"]["char_records"] if c["line_idx"] == i]) for i in (0, 1)]
    assert np.ptp(a) == 0 and np.ptp(b) == 0 and b[0] - a[0] >= 2.8 * 60 - 1e-6          # chữ 2,5u ở dòng dưới không chạm dòng trên
    for c, u in (("bách khoa", 60.0), ("chúc mừng năm mới", 40.0)):      # 31/12: dòng nào cũng nằm giữa, kể cả dòng ngắn; đường viết trước robot cân quanh trục X (y = 0)
        qd, k = lam(c, u); assert len(k["dong"]) == 2 and k["dat"]
        for i in (0, 1):
            w = np.concatenate([qd.xyz_mm[s[0]:s[1], 1] for r in qd.meta["ti_le_chu_viet"]["char_records"] if r["line_idx"] == i for s in (r["base_idx_range"], r["tone_idx_range"]) if s])
            assert abs(w.max() + w.min()) / 2 < 2.0, (c, i, w.min(), w.max())
    assert lam("hello", 60.0)[1]["dong"] == ["hello"]
    k = lam("nguyễn", 80.0)[1]
    assert not k["dat"] and lam("nguyễn", k["co_lon_nhat_mm"])[1]["dat"]


def test_do_an_theo_co_chu_va_bu_keo_le():
    """Z không dùng chung cho mọi cỡ: chữ nhỏ ấn nhẹ hơn; cán bút dời đi thì mực mô phỏng nằm đúng nét, vòng nhỏ không bị co lại."""
    from tich_hop.a_ghep_chu import ngoi_that as nt
    from tich_hop.a_ghep_chu.ghep_chu import tao_quy_dao
    t = {**nt.MAC_DINH, "bu_keo_le": 1.0}
    an = [tao_quy_dao("o", u).meta["do_dam_net"]["ngoi_that"]["an_tb_mm"] for u in (40.0, 70.0, 100.0)]
    assert an[0] < an[1] < an[2] and an[0] >= t["an_min_mm"] - 0.01 and an[2] < 8.0
    f = np.linspace(0, 2 * np.pi, 240); Q = 12.0 * np.column_stack([np.cos(f), np.sin(f)]); a = np.full(240, 1.0); u = np.zeros((240, 2))
    P, b, _ = nt.bu(Q, a, u, t); C, C0 = nt.muc_in(P, b, t), nt.muc_in(Q, a, t); r, r0 = np.hypot(*C[60:].T), np.hypot(*C0[120:].T)
    assert len(P) == 240 and abs(np.median(r) - 12.0) < 0.6 and np.median(r0) < 8.0        # không bù thì vòng 12 mm co còn dưới 8 mm


def test_co_chu_suy_tu_so_do_xu_ly_anh():
    """Nét chữ là bản phóng đồng dạng của xử lý ảnh; bề rộng nét và chân chữ m suy từ số đo gốc, không ghi tay."""
    from tich_hop.a_ghep_chu import chu_hoan_thien as c, chuan_xu_ly_anh as x, ti_le_chu_viet as t
    d = x.doc(); assert set(d) == set(c.CHU + c.DAU) and abs(x.rong_theo_u() - np.median([d[k]["rong_tb_mm"] / d[k]["cao_mm"] for k in d if t._spec_ky_tu(k)["nhom"] == "1u" and k in c.CHU])) < 1e-3
    for k, u in (("M", 50.0), ("N", 50.0), ("E", 50.0), ("O", 50.0)):
        g = c.lay(k, "V42.5", False); i = g["body_mask"]; b = t.bo_cuc_va_ghep_ti_le(k.lower(), u, "V42.5", tu_xuong_dong=False); r = b["char_records"][0]["base_idx_range"]
        p = b["xy_read"][r[0]:r[1]]; q = g["xy_read"]; h = np.ptp(p[i], axis=0) / np.ptp(q[i], axis=0)
        assert abs(h[0] / h[1] - 1.0) < 1e-6 and abs(np.ptp(p[i][:, 1]) - u * t._spec_ky_tu(k)["tong_cao_u"]) < 1e-6
    m = d["M"]["chan_than"]; assert abs(t._spec_ky_tu("M")["y_bot_u"] + m / (1 - m)) < 1e-9
