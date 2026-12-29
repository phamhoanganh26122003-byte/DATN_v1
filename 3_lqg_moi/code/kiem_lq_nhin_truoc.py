"""Kiểm lq_nhin_truoc.py. Chạy trong thư mục có file này:   python -m pytest kiem_lq_nhin_truoc.py -q
Chạy ngay trong thư mục này (cần tich_hop/ và ../lich/c62/). Không cần gcc, không nối robot."""
import os, sys, time, warnings
from pathlib import Path
import numpy as np
import pytest
from scipy.interpolate import CubicSpline

DAY = Path(__file__).resolve().parent
GOI = next(p for p in [Path(os.environ.get("A_BU_RUNG", "?")), DAY / "A_bu_rung", DAY, DAY.parent / "A_bu_rung", DAY.parent] if (p / "lich" / "c62").is_dir())
sys.path[:0] = [str(DAY), str(GOI)]
import noi_tool  # noqa: F401 - cho Python thấy tool
from tich_hop.b_lap_lich import lq_nhin_truoc as L

CHU = sorted(f.stem for f in (GOI / "lich" / "c62").glob("*.npz")); GIO = {}


def nap(c):
    d = np.load(GOI / "lich" / "c62" / f"{c}.npz"); return d["t"], d["q_lenh_do"], d["q_muon_do"], d


def nut(q, d): x = np.radians(q[0]) / L.DQ; return np.floor(x + .5) + np.vstack([np.zeros(6), np.cumsum(d["dp"], 0)]), np.vstack([d["v0_raw"], d["v1_raw"][-1:]]) / .16


def gioi_han(t, q):
    s = CubicSpline(t, np.radians(q) / L.DQ / 4000, bc_type="clamped"); g = np.arange(0, t[-1], 1e-3); return np.abs(s(g, 1)).max(0), np.abs(s(g, 2)).max(0)


def test_du_chu(): assert len(CHU) >= 13


@pytest.mark.parametrize("c", CHU)
def test_mot_chu(c):
    t, q, qm, goc = nap(c); t0 = time.perf_counter()
    with warnings.catch_warnings(): warnings.simplefilter("error"); b = L.tinh_bu(t, q, qm); d = L.lam_tron_nut(t, q + b, qm)
    GIO[c] = time.perf_counter() - t0
    assert L.LY_DO == {"tinh_bu": "", "lam_tron_nut": ""}
    # phần bù
    assert b.shape == q.shape and np.isfinite(b).all() and np.abs(b).max() > 0 and not b[[0, -1]].any() and not b[:, 5].any()
    v, a = gioi_han(t, q + b); assert (v <= 7.8).all() and (a <= np.array([6, 25, 30, 30, 29, 4.])).all()
    x0, x = np.radians(q) / L.DQ, np.radians(q + b) / L.DQ; chieu = lambda z: [L._doi_chieu(e) for e in np.diff(z, axis=0).T]
    assert (np.array(chieu(x)) <= np.array(chieu(x0))).all()
    # bảng nút: đúng dạng, hai đầu giữ đúng, lệch không quá 2 xung, gia tốc của đường phát thật trong giới hạn, không đổi chiều thêm
    assert set(d) == {"dt_slots", "dp", "v0_raw", "v1_raw"} and all(d[k].shape == goc[k].shape and d[k].dtype == np.int64 for k in d) and (d["dt_slots"] == goc["dt_slots"]).all()
    n, w = nut(q + b, d); assert (d["v0_raw"][1:] == d["v1_raw"][:-1]).all() and np.abs(n - x).max() <= 2 and (n[[0, -1]] == np.floor(x[[0, -1]] + .5)).all()
    D = d["dp"]; T = .02; a = np.maximum(np.abs(6 * D / T**2 - (4 * w[:-1] + 2 * w[1:]) / T), np.abs(-6 * D / T**2 + (2 * w[:-1] + 4 * w[1:]) / T)).max(0) / 4000; assert (a <= np.array([6, 25, 30, 30, 29, 4.])).all()
    assert (np.array(chieu(np.floor(L._duong_phat(n, w * .16) + .5))) <= np.array(chieu(x0))).all()


def test_thoi_gian():
    """Máy 2 nhân: trung vị ≤ 3 giây một chữ, ≤ 15 giây cho từ NGUYỄN."""
    if len(GIO) < len(CHU): pytest.skip("chạy cả file thì mới đủ số đo thời gian")
    print(f"\ntrung vị {np.median(list(GIO.values())):.2f} s; NGUYỄN {GIO['NGUYỄN']:.1f} s"); assert np.median(list(GIO.values())) <= 3 and GIO["NGUYỄN"] <= 15


def tron_nut(t, q_do):
    """tron_nut() của mo_phong_v4.py, viết lại ở đây để khỏi cần gcc."""
    x = np.radians(q_do) / L.DQ; n = np.floor(x + .5).astype(np.int64); raw = np.rint(CubicSpline(t, x, bc_type="clamped")(t, 1) * .16).astype(np.int64); return dict(dt_slots=np.rint(np.diff(t) * 4e5).astype(np.int64), dp=np.diff(n, axis=0), v0_raw=raw[:-1], v1_raw=raw[1:])


def test_cach_du_phong_dung_nhu_tron_nut():
    for c in ("A", "K", "PHÚC"): t, q, _, _ = nap(c); d, e = L._bang(t, *L._tron_thuong(t, q)), tron_nut(t, q); assert set(d) == set(e) and all((d[k] == e[k]).all() for k in d)


def test_du_doan_rung_giam():
    t, q, qm, _ = nap("O"); y = np.radians(q + L.tinh_bu(t, q, qm))[:, :5] / L.D5; S = L.TronNguyen(L._NHO[1], y); S.giai(10); n = np.floor(y + .5); p = L._duong_phat(n, np.rint(S.vy * .16)); tot = S.rung; S.dao_ham(p, np.floor(p + .5), False); assert tot < .45 * S.rung


def test_goi_hai_lan_ra_nhu_nhau():
    t, q, qm, _ = nap("I"); b = L.tinh_bu(t, q, qm); d = L.lam_tron_nut(t, q + b, qm); L._NHO[:] = [None, None]; assert (L.tinh_bu(t, q, qm) == b).all(); e = L.lam_tron_nut(t, q + b, qm); assert all((d[k] == e[k]).all() for k in d)


def test_bang_so_tay():
    """Đường phát tính ở đây phải trùng công thức bậc ba của STM32 ở các mốc nút và giữa nút."""
    n = np.array([[0.], [1], [3], [3]]); r = np.array([[0.], [8], [8], [0]]); p = L._duong_phat(n, r); assert np.allclose(p[::20, 0], n[:, 0]); assert np.isclose(p[30, 0], 2 + .02 * (50 - 50) / 8) and np.isclose(p[10, 0], .5 - .02 * 50 / 8)


def _sai(ten):
    t, q, qm, _ = nap("I"); t, q, qm = t.copy(), q.copy(), qm.copy(); k = len(t) // 2
    if ten == "NaN trong t_s": t[k] = np.nan
    if ten == "NaN trong q_lenh_do": q[k, 2] = np.nan
    if ten == "vô cùng trong q_muon_do": qm[k, 1] = np.inf
    if ten == "bài quá ngắn": t, q, qm = t[:40], q[:40], qm[:40]
    if ten == "nút không đều": t[k:] += .004
    if ten == "thiếu cột": q = q[:, :5]
    if ten == "lệch số nút": qm = qm[:-1]
    if ten == "không phải số": t = ["a"] * len(t)
    if ten == "rỗng": t, q, qm = [], np.zeros((0, 6)), np.zeros((0, 6))
    if ten == "hai đường quá khác nhau": qm[:, 1] += 9
    return t, q, qm


SAI = ("NaN trong t_s", "NaN trong q_lenh_do", "vô cùng trong q_muon_do", "bài quá ngắn", "nút không đều", "thiếu cột", "lệch số nút", "không phải số", "rỗng", "hai đường quá khác nhau")


@pytest.mark.parametrize("ten", SAI)
def test_dau_vao_la(ten):
    t, q, qm = _sai(ten)
    with pytest.warns(RuntimeWarning): b = L.tinh_bu(t, q, qm)
    assert not b.any() and np.isfinite(b).all() and L.LY_DO["tinh_bu"]
    if np.ndim(q) == 2 and np.shape(q)[1] == 6: assert b.shape == np.shape(q)
    with pytest.warns(RuntimeWarning): d = L.lam_tron_nut(t, q, qm)
    assert L.LY_DO["lam_tron_nut"] and set(d) == {"dt_slots", "dp", "v0_raw", "v1_raw"}
    if ten in ("vô cùng trong q_muon_do", "bài quá ngắn", "nút không đều", "lệch số nút", "hai đường quá khác nhau"):               # đường lệnh vẫn đi được: làm tròn như tool vẫn làm
        e = tron_nut(np.asarray(t, float), q); assert all((d[k] == e[k]).all() for k in d)
    else: assert not d["dp"].any() and not d["v0_raw"].any() and not d["v1_raw"].any()                                              # không có đường để đi: đứng yên


def test_duong_goc_vuot_gioi_han():
    t, q, qm, _ = nap("I"); q = q.copy(); q[len(t) // 2, 1] += 1.
    with pytest.warns(RuntimeWarning): b = L.tinh_bu(t, q, qm)
    assert not b.any() and "vượt giới hạn" in L.LY_DO["tinh_bu"]


def test_tham_so_la_va_but_xuong_sai():
    t, q, qm, _ = nap("I")
    for k in (dict(tham_so=dict(khong_co=1)), dict(but_xuong=np.ones(3)), dict(but_xuong=np.full(len(t), np.nan))):
        with pytest.warns(RuntimeWarning): b = L.tinh_bu(t, q, qm, **k)
        assert not b.any() and L.LY_DO["tinh_bu"]


def test_loi_ben_trong_khong_vang_ra(monkeypatch):
    t, q, qm, _ = nap("I"); L._NHO[:] = [None, None]
    def hong(*a, **k): raise MemoryError("thử")
    monkeypatch.setattr(L, "BaiToan", hong)
    with pytest.warns(RuntimeWarning): assert not L.tinh_bu(t, q, qm).any()
    with pytest.warns(RuntimeWarning): d = L.lam_tron_nut(t, q, qm)
    e = tron_nut(t, q); assert all((d[k] == e[k]).all() for k in d)


def test_ket_qua_vuot_gioi_han_thi_bo(monkeypatch):
    t, q, qm, _ = nap("I"); goc = L._bu_lq
    def qua_tay(P, t): y = goc(P, t); y[len(t) // 2, 0] += 40; return y
    monkeypatch.setattr(L, "_bu_lq", qua_tay)
    with pytest.warns(RuntimeWarning): b = L.tinh_bu(t, q, qm)
    assert not b.any() and "vượt giới hạn" in L.LY_DO["tinh_bu"]


def test_but_xuong_cho_ket_qua_gan_nhu_nhau():
    t, q, qm, d = nap("I"); a, b = L.tinh_bu(t, q, qm), L.tinh_bu(t, q, qm, d["but_xuong"]); assert np.abs(np.radians(a - b) / L.DQ).max() < 6 and b.any()
