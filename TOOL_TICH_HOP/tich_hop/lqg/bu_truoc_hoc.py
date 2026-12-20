"""Bu truoc nghich dao mo hinh / hoc lap (ILC mien tan so) cho robot 6DOF v461.

19/12 (Claude). Y tuong:
  - Sai so dau but chu yeu do dong co + khop dan hoi tre pha quanh 8-12 Hz (72 % nang luong),
    phan hoi LQR/LQG qua xung bu khong keo duoc (da quet he so: toi da -10 %).
  - Vi quy dao chu duoc biet truoc, ta tinh SAN mot do lech lenh d(t) (rad, theo tung khop)
    de cong vao quy dao gui xuong STM32: q_lenh = q_ref + d. Khong can sua firmware.
  - d duoc tinh bang nghich dao ma tran dap ung tan so 6x6 P(f) cua nha may mo phong v461
    (nhan dang bang 6 lan kich nhieu nho), roi sua 1-2 vong (hoc lap), loc Q < fc.

Chi dung mo phong (mo_phong_3_che_do, tham so motor_disturb_rad). Khong mo COM, khong chay robot.
Ket qua do tren mo phong; robot that can thong so co hoc dung + thu tren giay voi nguoi giam sat.
"""
from __future__ import annotations

from typing import Any, Dict, Optional, Tuple

import numpy as np

from .mo_phong import mo_phong_3_che_do

TS = 1e-3


def _chay(q, t, d, gains, lqr_gains, mode="KHONG", **kw):
    o = mo_phong_3_che_do(q, t, gains=gains, lqr_gains=lqr_gains, seed=1, luu_lich_su=True,
                          motor_disturb_rad=d, **kw)
    h = o[mode]
    e = np.asarray(h["q_load_sim"]) - np.asarray(h["q_ref"])
    pd = np.asarray(h["but_xuong"]).astype(bool)
    en = np.linalg.norm(np.asarray(h["tcp_error_mm"]), axis=1)
    rms = float(np.sqrt(np.mean(en[pd] ** 2))) if pd.any() else float(np.sqrt(np.mean(en ** 2)))
    return e, rms, o


def nhan_dang_frf(q, t, gains, lqr_gains, *, bien_do_rad=2e-4, f_max=60.0, seed=0, lam=15, **kw):
    """Ma tran dap ung tan so P[f, khop_ra, khop_vao] tu do lech lenh d -> sai so khop tai."""
    e0, _, _ = _chay(q, t, None, gains, lqr_gains, **kw)
    n = len(e0)
    f = np.fft.rfftfreq(n, TS)
    E0 = np.fft.rfft(e0, axis=0)
    P = np.zeros((len(f), 6, 6), complex)
    rng = np.random.default_rng(seed)
    for j in range(6):
        X = np.fft.rfft(rng.standard_normal(n))
        X[f > f_max] = 0
        x = np.fft.irfft(X, n)
        x *= bien_do_rad / x.std()
        d = np.zeros((n, 6))
        d[:, j] = x
        e, _, _ = _chay(q, t, d, gains, lqr_gains, **kw)
        Xf = np.fft.rfft(x)
        ok = np.abs(Xf) > 1e-9 * np.abs(Xf).max()
        P[ok, :, j] = (np.fft.rfft(e, axis=0)[ok] - E0[ok]) / Xf[ok][:, None]
    k = np.ones(lam) / lam
    for a in range(6):
        for b in range(6):
            P[:, a, b] = np.convolve(P[:, a, b], k, "same")
    return P, n


def _lenh_roi_rac(d: np.ndarray, t0: float, dt_lenh: Optional[float]) -> np.ndarray:
    """Chieu d len luoi lenh dt_lenh (noi suy tuyen tinh nhu firmware chay giua 2 diem)."""
    if not dt_lenh or dt_lenh <= TS:
        return d
    grid = t0 + np.arange(len(d)) * TS
    tc = np.arange(t0, grid[-1] + 1e-9, dt_lenh)
    if tc[-1] < grid[-1]:
        tc = np.append(tc, grid[-1])
    return np.column_stack([np.interp(grid, tc, np.interp(tc, grid, d[:, j])) for j in range(6)])


def hoc_bu_truoc(q_ref_t, t, gains, lqr_gains, *, so_vong: int = 8, gam: float = 0.5,
                 fc: float = 30.0, f_max: float = 60.0, rcond: float = 1e-3, dt_lenh: Optional[float] = 0.01,
                 dem_s: float = 0.3, mode_hoc: str = "KHONG",
                 **kw) -> Tuple[np.ndarray, Dict[str, Any]]:
    """Tra ve d (n x 6, rad, tren luoi 1 ms cua mo phong, DA chieu len luoi lenh dt_lenh) va lich su.

    - dem_s: dem 0 hai dau truoc FFT (tranh loi quan vong o chu ngan, vd dau nga).
    - dt_lenh: hoc truc tiep tren lenh roi rac (10 ms) de ket qua dung voi lenh that gui STM32.
    - Neu mot vong xau di: quay lai vong tot nhat va giam gam mot nua (toi da so_vong lan thu).
    kiem_move_10ms=True: chiếu lệnh và kiểm lịch đều có sẵn. dinh_thoi_move=True:
    tạo lại lịch trước khi học. Khi đó chỉ dùng d với info["t_move_s"], info["q_move_rad"],
    hoặc lấy trực tiếp info["points_move_deg"] (s, độ). Không ghép lại vào t ban đầu.
    kw truyen tiep vao mo_phong_3_che_do (vd gioi_han_anh_b=True, bu_truoc=False, mass_scale...).
    """
    kw.setdefault("gioi_han_anh_b", True)
    kw.setdefault("bu_truoc", False)
    t = np.asarray(t, float)
    # MOVE v461: chỉ bật trên lịch đã định thời, không tự thay đổi t của người gọi.
    dinh_thoi_move = kw.pop("dinh_thoi_move", False)
    feasible = kw.pop("kiem_move_10ms", False) or dinh_thoi_move
    budget = kw.pop("budget_move", .55)
    if dinh_thoi_move:
        if not 0 < budget <= .55:
            raise ValueError("Tỷ lệ gia tốc MOVE phải trong (0, 0.55]")
        original = (q_ref_t, t, dict(kw))
    if feasible:
        from ..nguon_dong_hoc import lay_thong_so_nguon
        from ..kiem_move_firmware import kiem_tra_move_oracle_c
        from ..dieu_khien import _load_giao_dien_modules
        spec = lay_thong_so_nguon("v461")
        sc = np.asarray(spec.scales_step_per_deg)
        scale = np.degrees(1.) * sc
        steps = np.asarray(spec.move_step_rate_hz) // 100
        cap = np.minimum(3, np.asarray(spec.move_step_accel_hz_s) // 10000 + 1)
        if dinh_thoi_move:
            # Giữ các nút IK làm điểm nội suy. Không dùng mốc cũ để phát d đã học.
            from scipy.interpolate import CubicSpline
            from scipy.ndimage import maximum_filter1d
            x = np.asarray(q_ref_t, float) * scale
            if (len(t) < 3 or x.shape != (len(t), 6) or not np.isfinite(x).all()
                    or not np.isfinite(t).all() or not (np.diff(t)>0).all()):
                raise ValueError("Cần ít nhất 3 nút hữu hạn, thời gian tăng nghiêm ngặt")
            rates = np.asarray(spec.move_step_rate_hz)
            accels = np.asarray(spec.move_step_accel_hz_s)
            dt = np.maximum(np.diff(t), np.max(abs(np.diff(x, axis=0))/(.68*rates), axis=1))
            dt = np.maximum(dt, .01)
            for _ in range(25):
                u = np.r_[0., dt.cumsum()]
                spl = CubicSpline(u, x, bc_type="clamped")
                # Gia tốc spline bậc ba tuyến tính trên từng khoảng.
                a = np.max(abs(spl(u, 2))/(accels*budget), axis=1)
                if a.max() <= 1:
                    break
                ratio = maximum_filter1d(np.maximum(a[1:], a[:-1]), 5)
                dt *= np.maximum(1., 1.02*np.sqrt(ratio))
            else:
                raise ValueError("Định thời MOVE không hội tụ")
            t = np.arange(int(np.ceil(u[-1]*100))+1)*.01
            sample = t*u[-1]/t[-1]
            q_ref_t = spl(sample)/scale
            if kw.get("but_xuong") is not None:
                kw["but_xuong"] = np.interp(sample, u, np.asarray(kw["but_xuong"], float)) > .5
        if dt_lenh != .01 or not np.allclose(np.diff(t), .01, atol=1e-10, rtol=0):
            raise ValueError("ILC MOVE cần lịch tham chiếu đều 10 ms, kể cả đoạn cuối")
        target = np.asarray(q_ref_t) * scale

        def bad(x):
            v = np.diff(np.rint(x), axis=0)
            a = np.diff(v, axis=0, prepend=np.zeros((1, 6)), append=np.zeros((1, 6)))
            return (np.abs(a)>cap) | np.vstack((np.abs(v)>steps, np.zeros((1,6),bool)))

        if bad(target).any():
            raise ValueError("Lịch gốc đã vượt MOVE trước khi bù. Cần định thời lại.")

        def project(delta):
            # Làm trơn cục bộ trên q+d, rồi thử thu phần bù từng trục về lịch khả thi.
            x = target + delta[:10*len(t):10]*scale
            for _ in range(32):
                mask = bad(x)
                if not mask.any():
                    break
                pad = np.pad(x, ((1,1),(0,0)), mode="edge")
                x[mask] = ((pad[:-2]+pad[2:])*.5)[mask]
            for _ in range(12):
                invalid = bad(x).any(axis=0)
                if not invalid.any():
                    break
                x[:,invalid] = (x[:,invalid]+target[:,invalid])*.5
            invalid = bad(x).any(axis=0)
            x[:,invalid] = target[:,invalid]
            out = delta.copy()
            out[:10*len(t):10] = (x-target)/scale
            return _lenh_roi_rac(out, t[0], .01)
    P, n = nhan_dang_frf(q_ref_t, t, gains, lqr_gains, f_max=f_max, **kw)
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

    e, rms, _ = _chay(q_ref_t, t, None, gains, lqr_gains, mode=mode_hoc, **kw)
    lich_su = [rms]
    best_d, best, best_e = np.zeros((n, 6)), rms, e
    g_now = gam
    for i in range(so_vong):
        d_try = _lenh_roi_rac(best_d - g_now * _buoc(best_e), t[0], dt_lenh)
        if feasible:
            d_try = project(d_try)
        e, rms, _ = _chay(q_ref_t, t, d_try, gains, lqr_gains, mode=mode_hoc, **kw)
        lich_su.append(rms)
        if rms < best:
            best, best_d, best_e = rms, d_try, e
        else:
            g_now *= 0.5
    info = {"tcp_rms_mm_tung_vong": lich_su, "tcp_rms_mm_tot_nhat": best,
            "giam_phan_tram": 100.0 * (1.0 - best / lich_su[0]) if lich_su[0] > 0 else 0.0,
            "fc_hz": fc, "gam": gam, "so_vong": so_vong, "dt_lenh_s": dt_lenh}
    if feasible:
        points = np.column_stack((t, np.degrees(ap_vao_quy_dao(q_ref_t,t,best_d))))
        traj = _load_giao_dien_modules("v461")["trajectory"]
        segments = list(traj.to_segments(points, spec.scales_step_per_deg,
                        max_rate=spec.move_step_rate_hz, max_accel=spec.move_step_accel_hz_s))
        oracle = kiem_tra_move_oracle_c(points, segments, scales=sc, nguon_datn="v461")
        if not oracle.get("available") or not oracle["ok"]:
            raise ValueError(f"ILC MOVE chưa đạt Oracle C: {oracle}")
        from ..dieu_khien import kiem_tra_bang_thong_va_hang_doi_16
        bw = kiem_tra_bang_thong_va_hang_doi_16(
            segments, baudrate=spec.default_baudrate, queue_cap=spec.queue_cap, nguon_datn="v461")
        if not bw["ok"]:
            raise ValueError(f"ILC MOVE 10 ms vượt UART hoặc queue: {bw}")
        info.update(oracle_c=oracle, bang_thong=bw, t_move_s=t, q_move_rad=q_ref_t,
                    but_xuong_move=kw.get("but_xuong"), points_move_deg=points)
        if dinh_thoi_move:
            info["budget_move"] = budget
            if budget == .55 and info["giam_phan_tram"] < 80.:
                # Một lần thử chậm hơn, không thay đổi giới hạn phần cứng.
                q0, t0, opts = original
                del _, P, Pr, Pi
                alt, other = hoc_bu_truoc(
                    q0, t0, gains, lqr_gains, so_vong=so_vong, gam=gam, fc=fc,
                    f_max=f_max, rcond=rcond, dt_lenh=dt_lenh, dem_s=dem_s,
                    mode_hoc=mode_hoc, dinh_thoi_move=True, budget_move=.38, **opts)
                if other["giam_phan_tram"] > info["giam_phan_tram"]:
                    other["giam_lan_dau"] = info["giam_phan_tram"]
                    return alt, other
    return best_d, info


def ap_vao_quy_dao(q_ref_t: np.ndarray, t: np.ndarray, d: np.ndarray) -> np.ndarray:
    """q_lenh tai cac moc thoi gian goc t (noi suy d tu luoi 1 ms). Dung de xuat quy dao gui STM32."""
    t = np.asarray(t, float)
    grid = t[0] + np.arange(len(d)) * TS
    return np.asarray(q_ref_t, float) + np.column_stack([np.interp(t, grid, d[:, j]) for j in range(6)])


def nhan_dang_tu_encoder(q_ref_t, t, gains, lqr_gains, q_enc_do, v_enc_do, *,
                         luoi=(0.7, 0.8, 0.9, 1.0, 1.1, 1.2, 1.3), **kw) -> Dict[str, float]:
    """Nhan dang he so khoi luong / do cung tu GOC va VAN TOC encoder do duoc (chi encoder, khong IMU).

    q_enc_do, v_enc_do: (n x 6) tren luoi 1 ms cua mo phong (chay quy dao KHONG bu, che do KHONG/quan sat).
    Tra ve {'mass_scale', 'k_scale', 'J'}; dung lai cho hoc_bu_truoc(..., mass_scale=, k_scale=).
    """
    kw.setdefault("gioi_han_anh_b", True)
    q_m = np.asarray(q_enc_do, float)
    v_m = np.asarray(v_enc_do, float)
    vq = float(np.var(q_m - q_m.mean(0))) or 1.0
    vv = float(np.var(v_m)) or 1.0
    best = None
    for ms in luoi:
        for ks in luoi:
            o = mo_phong_3_che_do(q_ref_t, t, gains=gains, lqr_gains=lqr_gains, seed=1, luu_lich_su=True,
                                  mass_scale=ms, k_scale=ks, **kw)
            h = o["KHONG"]
            n = min(len(q_m), len(h["q_enc"]))
            J = (float(np.mean((np.asarray(h["q_enc"])[:n] - q_m[:n]) ** 2)) / vq
                 + float(np.mean((np.asarray(h["v_enc"])[:n] - v_m[:n]) ** 2)) / vv)
            if best is None or J < best["J"]:
                best = {"mass_scale": ms, "k_scale": ks, "J": J}
    return best
