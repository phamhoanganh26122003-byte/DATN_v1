"""Bu truoc hoc (ILC) dung cung LQR/LQG theo dung cach firmware nhan lenh. 20/12 Claude.

Firmware v461 nhan q_lenh = q_ref + d va so encoder voi q_lenh. Vi vay d phai di vao mo phong
qua kenh tham chieu (mo_phong_3_che_do(lenh_lech_rad=d)), KHONG qua motor_disturb_rad
(kenh nay coi d la nhieu an nen LQG keo nguoc -> ket luan cu "LQG keo nguoc phan bu" la do mo hinh).
Ham o day hoc d truc tiep o che do muc tieu (KHONG/LQR/LQG). Chi mo phong; khong COM, khong robot.
Khong sua bu_truoc_hoc.py (Codex dang them rang buoc kha thi o do).
"""
from __future__ import annotations

from typing import Any, Dict, Optional, Tuple

import numpy as np

from . import bu_truoc_hoc as _b
from .mo_phong import mo_phong_3_che_do

TS = _b.TS


def chay_lenh(q, t, d, gains, lqr_gains, mode="LQG", **kw):
    kw.setdefault("gioi_han_anh_b", True)
    kw.pop("bu_truoc", None)
    o = mo_phong_3_che_do(q, t, gains=gains, lqr_gains=lqr_gains, seed=1, luu_lich_su=True,
                          lenh_lech_rad=d, **kw)
    h = o[mode]
    e = np.asarray(h["q_load_sim"]) - np.asarray(h["q_ref"])
    pd = np.asarray(h["but_xuong"]).astype(bool)
    en = np.linalg.norm(np.asarray(h["tcp_error_mm"]), axis=1)
    rms = float(np.sqrt(np.mean(en[pd] ** 2))) if pd.any() else float(np.sqrt(np.mean(en ** 2)))
    return e, rms, o


def hoc_bu_truoc_che_do(q_ref_t, t, gains, lqr_gains, *, mode="LQG", so_vong: int = 8, gam: float = 0.5,
                        fc: float = 30.0, f_max: float = 60.0, rcond: float = 1e-3,
                        dt_lenh: Optional[float] = 0.01, dem_s: float = 0.3, d0=None,
                        **kw) -> Tuple[np.ndarray, Dict[str, Any]]:
    """Hoc d o che do `mode` voi d nam trong lenh. FRF nhan dang o KHONG (nghich dao xap xi);
    vong hoc dung sai so that cua che do muc tieu. d0: diem xuat phat (vd d da hoc o KHONG)."""
    kw.setdefault("gioi_han_anh_b", True)
    kw.setdefault("bu_truoc", False)
    t = np.asarray(t, float)
    P, n = _b.nhan_dang_frf(q_ref_t, t, gains, lqr_gains, f_max=f_max, **kw)
    npad = int(round(dem_s / TS))
    N = n + 2 * npad
    f = np.fft.rfftfreq(N, TS)
    fP = np.fft.rfftfreq(n, TS)
    Pr = np.zeros((len(f), 6, 6), complex)
    for a in range(6):
        for b in range(6):
            Pr[:, a, b] = np.interp(f, fP, P[:, a, b].real) + 1j * np.interp(f, fP, P[:, a, b].imag)
    Pi = np.zeros_like(Pr)
    m = f <= f_max
    Pi[m] = np.linalg.pinv(np.nan_to_num(Pr[m]), rcond=rcond)
    qf = 1.0 / (1.0 + (f / fc) ** 8)

    def _buoc(e):
        ep = np.vstack([np.zeros((npad, 6)), e, np.zeros((npad, 6))])
        U = np.einsum("fab,fb->fa", Pi, np.fft.rfft(ep, axis=0)) * qf[:, None]
        return np.fft.irfft(U, N, axis=0)[npad:npad + n]

    kw2 = {k: v for k, v in kw.items() if k != "bu_truoc"}
    _, rms0, _ = chay_lenh(q_ref_t, t, None, gains, lqr_gains, mode=mode, **kw2)
    best_d = np.zeros((n, 6)) if d0 is None else np.asarray(d0, float)
    best_e, best, _ = chay_lenh(q_ref_t, t, best_d if d0 is not None else None, gains, lqr_gains, mode=mode, **kw2)
    lich_su = [rms0, best]
    g_now = gam
    for _i in range(so_vong):
        d_try = _b._lenh_roi_rac(best_d - g_now * _buoc(best_e), t[0], dt_lenh)
        e, rms, _ = chay_lenh(q_ref_t, t, d_try, gains, lqr_gains, mode=mode, **kw2)
        lich_su.append(rms)
        if rms < best:
            best, best_d, best_e = rms, d_try, e
        else:
            g_now *= 0.5
    info = {"mode": mode, "tcp_rms_mm_goc": rms0, "tcp_rms_mm_tung_vong": lich_su, "tcp_rms_mm_tot_nhat": best,
            "giam_phan_tram": 100.0 * (1.0 - best / rms0) if rms0 > 0 else 0.0, "kenh": "lenh_lech_rad"}
    return best_d, info
