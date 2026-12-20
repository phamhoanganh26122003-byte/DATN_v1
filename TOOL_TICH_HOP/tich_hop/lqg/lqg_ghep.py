"""LQG ghep 6 khop cho robot v461 - giam RUNG khau chi bang phan hoi encoder (20/12/2026, Claude).

Yeu cau nguoi dung 20/12: rung la rung that thu qua 6 encoder; phan giam rung phai do LQR/LQG.
- Mo hinh: discrete_v461 (24 trang thai: goc dong co, goc khau, van toc dong co, van toc khau, ca 6 khop, co
  ghep quan tinh/trong luc giua cac khop) + u_prev (tre 0,48 ms) = 30 trang thai, tai mot tu the thiet ke.
- Do: CHI 6 encoder dong co (sai so goc yq, luong tu DELTA_ENC), giong firmware (e = encoder - xung da phat).
- Kalman co the nhan tau_ref (mo-men do quy dao tham chieu) cho buoc du doan; tau KHONG cong vao lenh dong co.
- Luat dieu khien u = -K x_hat, sau do giong firmware: gioi han RATE*TS moi chu ky, |u| <= UMAX, xung giu
  voi tre HYST (hold), anh B (CAP/ERR_TRIP/TOTAL_MAX) do mo_phong ap dung. Khong noi nguong nao.
Giao dien giong BoDieuKhien (u, u_kf, hold, x, e_q, _step_fast_inplace) de mo_phong_3_che_do dung truc tiep.
Chi mo phong; chua co ban C cho firmware.
"""
from __future__ import annotations

import numpy as np
from scipy.linalg import solve_discrete_are

from .mo_hinh import discrete_v461


def thiet_ke_ghep(q_design, *, ts=1e-3, rw=0.3, q_load=1.0, q_vload=1e-4, q_motor=1e-3, w_luc=1.0,
                  mass_scale=1.0, k_scale=1.0, delta_enc=None):
    A, Bn, Bo, E, M, G = discrete_v461(np.asarray(q_design, float), mass=mass_scale, ts=ts, k_scale=k_scale)
    Aa = np.zeros((30, 30)); Aa[:24, :24] = A; Aa[:24, 24:] = Bo
    Ba = np.zeros((30, 6)); Ba[:24] = Bn; Ba[24:] = np.eye(6)
    Ea = np.zeros((30, 6)); Ea[:24] = E
    Q = np.zeros((30, 30))
    Q[6:12, 6:12] = np.eye(6) * q_load
    Q[18:24, 18:24] = np.eye(6) * q_load * q_vload
    Q[:6, :6] = np.eye(6) * q_motor
    R = np.eye(6) * rw
    P = solve_discrete_are(Aa, Ba, Q, R)
    K = np.linalg.solve(R + Ba.T @ P @ Ba, Ba.T @ P @ Aa)
    C = np.zeros((6, 30)); C[:, :6] = np.eye(6)
    de = np.asarray(delta_enc, float) if delta_enc is not None else np.full(6, 1e-4)
    W = Ea @ np.diag(np.full(6, w_luc)) @ Ea.T + np.eye(30) * 1e-14
    V = np.diag(de ** 2 / 12.0)
    S = solve_discrete_are(Aa.T, C.T, W, V)
    Lk = S @ C.T @ np.linalg.inv(C @ S @ C.T + V)
    return {"Aa": Aa, "Ba": Ba, "Ea": Ea, "K": K, "L": Lk, "C": C, "q_design": np.asarray(q_design, float),
            "rw": rw, "q_load": q_load, "w_luc": w_luc}


class LQGGhep:
    """Bo dieu khien LQG ghep; doi tuong moi cho moi lan mo phong."""

    def __init__(self, g, thiet_ke: dict, *, hyst=None, khop_tat=(5,), vung_chet_buoc=0.0):
        self.d = thiet_ke
        self.mode = 2; self.ap_dung = 1
        self._step_lim = (np.asarray(g["RATE"], float) * float(g["TS"]))
        self._umax = np.asarray(g["UMAX"], float)
        self._dq = np.asarray(g["DQ_STEP"], float)
        self._hyst = float(g["HYST"]) if hyst is None else float(hyst)
        self._tat = np.zeros(6, bool); self._tat[list(khop_tat)] = True  # J6: 1 buoc = 1,57 mrad, khong bu (nhu v461)
        self._dz = float(vung_chet_buoc)
        self.lqr_g = None
        from .mo_phong import ANH_B_CAP_BUOC_MS
        self._cap = np.asarray(ANH_B_CAP_BUOC_MS, int)  # giong anh B: so xung bu doi toi da moi ms
        self.reset()

    def reset(self):
        self.xh = np.zeros(30)
        self.u = np.zeros(6, np.float32); self.u_kf = self.u.copy(); self.e_q = self.u.copy()
        self.hold = np.zeros(6, np.int32)
        self.inj = np.zeros(6, int)   # xung bu thuc da phat (firmware biet qua ctrl_inj_taken)
        self.x = np.zeros((6, 6), np.float32)

    def _step_fast_inplace(self, yq, yw, dqref=None, *, apply=None, tau=None):
        d = self.d
        y = np.asarray(yq, float)
        inn = y - d["C"] @ self.xh
        self.e_q[:] = inn
        self.xh = self.xh + d["L"] @ inn
        v = -(d["K"] @ self.xh)
        v[self._tat] = 0.0
        if self._dz > 0:
            v = np.where(np.abs(v) < self._dz * self._dq, 0.0, v)
        du = np.clip(v - self.u, -self._step_lim, self._step_lim)
        un = np.clip(self.u + du, -self._umax, self._umax)
        self.u[:] = un
        ap = 1 if apply is None else int(bool(apply))
        self.u_kf[:] = un if ap else 0.0
        tg = un / self._dq
        ch = np.abs(tg - self.hold) > self._hyst
        if ch.any():
            self.hold[ch] = np.where(tg[ch] >= 0, np.floor(tg[ch] + 0.5), np.ceil(tg[ch] - 0.5)).astype(np.int32)
        if ap:
            self.inj = self.inj + np.clip(self.hold - self.inj, -self._cap, self._cap)
        else:
            self.inj = np.zeros(6, int)
        u_ap = self.inj * self._dq
        xn = np.zeros(30)
        xn[:24] = d["Aa"][:24] @ self.xh + d["Ba"][:24] @ u_ap
        if tau is not None:
            xn[:24] += d["Ea"][:24] @ np.asarray(tau, float)
        xn[24:] = u_ap
        self.xh = xn


def tao(thiet_ke: dict, **kw):
    """Factory cho mo_phong_3_che_do(lqg_ghep=...)."""
    return lambda g: LQGGhep(g, thiet_ke, **kw)
