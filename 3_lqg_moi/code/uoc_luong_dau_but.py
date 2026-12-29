"""Ước lượng rung đầu bút 5-40 Hz (µm) từ log encoder 1 kHz của MỘT lần chạy, có khoảng tin cậy. Không cần đo thêm gì trên robot.

    from uoc_luong_dau_but import uoc_luong, uoc_luong_khoang
    um = uoc_luong(lenh_rad, muon_rad, lech_xung, but)            # một số, µm
    kq = uoc_luong_khoang(lenh_rad, muon_rad, lech_xung, but)     # dict: rung, thap, cao (90 %), khop1, thong_so, phan khớp

Đầu vào, đều theo giờ của encoder, mỗi dòng 1 ms:
    lenh_rad (n,6)   góc lệnh STM32 đã phát, lùi 3 ms (đường PVT đã làm tròn, KHÔNG gồm xung bù của LQR/LQG)
    muon_rad (n,6)   góc của đường chữ gốc, lùi 3 ms, chưa cộng phần bù sẵn
    lech_xung (n,6)  encoder trừ lệnh, xung (4000 xung/vòng động cơ), đã gồm mọi thứ động cơ thật sự làm
    but (n,) bool    bút trên giấy
Bản nền coi tay cứng nên chỉ thấy động cơ. Bản này nhận dạng robot từ chính log đó rồi dựng lại chuyển động của khâu (nhan_dang_log.py).
Phần phụ thuộc điều CHƯA ĐO: độ cứng khâu; tiên nghiệm ×0,7-1,4 là giả định. Khoảng tin cậy đã gồm phần này."""
import numpy as np
from scipy.signal import butter, sosfiltfilt
import noi_tool  # noqa: F401 - cho Python thấy tool
from tich_hop.d_lqr_lqg import mo_hinh as mh
from nhan_dang_log import DQ, Log, chon_khop1, lui

SOS = butter(4, [5, 40], "bandpass", fs=1000, output="sos"); LOC = lambda x: sosfiltfilt(SOS, x, axis=0); _J = [None, None]


def jac(q, d6_mm=258.0):
    """Jacobian đầu bút theo 6 góc khớp, µm/rad. d6_mm: chiều dài đầu bút của lần chạy."""
    k = hash((np.asarray(q).tobytes(), float(d6_mm)))
    if _J[0] != k:
        J = np.empty((len(q), 3, 6))
        for j in range(6):
            w = np.zeros(6); w[j] = 1e-5; J[:, :, j] = (mh.tcp_batch_v461(q + w, d6_mm) - mh.tcp_batch_v461(q - w, d6_mm)) / 2e-5 * 1e6
        _J[:] = [k, J]
    return _J[1]


def _vao(lenh_rad, muon_rad, lech_xung, but):
    q, m, e, b = np.asarray(lenh_rad, float), np.asarray(muon_rad, float), np.asarray(lech_xung, float), np.asarray(but, bool)
    if not (q.ndim == 2 and q.shape == m.shape == e.shape and q.shape[1] == 6 and b.shape == (len(q),) and len(q) > 1500): raise ValueError("bốn dãy phải cùng dài (hơn 1,5 s), 6 khớp")
    if not all(np.isfinite(x).all() for x in (q, m, e)): raise ValueError("log có giá trị không hợp lệ (NaN)")
    if not b.any(): raise ValueError("log không có đoạn nào bút trên giấy")
    q0 = np.floor(q[0] / DQ + .5) * DQ; return lui((q - q0) / DQ, -3), lui(m, -3), e, b, q0, m


def _rung(L, xl, p, q0, m, b, d6_mm=258.0): r = LOC(np.einsum("nij,nj->ni", jac(m, d6_mm), q0 + p * DQ + xl - m)); return float(np.sqrt((r[b]**2).sum(1).mean()))


def uoc_luong(lenh_rad, muon_rad, lech_xung, but):
    p, goc, e, b, q0, m = _vao(lenh_rad, muon_rad, lech_xung, but); L, _ = chon_khop1(p, goc, e, b, q0); return _rung(L, L.khau(L.TB + L.SD * L.z), p, q0, m, b)


def uoc_luong_khoang(lenh_rad, muon_rad, lech_xung, but, *, bu_san=None, xung_bu=None, mau=40, hat=0, khop1=None):
    """Như uoc_luong, kèm khoảng 90 %: rút robot từ phân bố hậu nghiệm của thông số, dựng lại đầu bút cho từng robot. bu_san, xung_bu: xem nhan_dang_log.Log."""
    p, goc, e, b, q0, m = _vao(lenh_rad, muon_rad, lech_xung, but); kw = dict(bu_san=bu_san, xung_bu=xung_bu)
    if khop1: L = Log(p, goc, e, b, q0, khop1=khop1, **kw); L.tim(); cl = 0.
    else: L, cl = chon_khop1(p, goc, e, b, q0, **kw)
    th = L.TB + L.SD * L.z; r = _rung(L, L.khau(th), p, q0, m, b); kq = dict(zip(L.ten, L.kq[5])); g = np.random.default_rng(hat); C = np.linalg.cholesky(np.linalg.inv(L.hesse())); R = [_rung(L, L.khau(th + L.SD * (C @ g.standard_normal(len(th))), g), p, q0, m, b) for _ in range(mau)]
    return dict(rung=r, thap=float(np.percentile(R, 5)), cao=float(np.percentile(R, 95)), khop1=L.khop1, chenh=float(cl), thong_so=dict(zip(L.TEN, np.exp(th[:7]).round(3).tolist())), tuyen_tinh={k: round(float(v), 3) for k, v in kq.items()}, mau=R, _log=L)
