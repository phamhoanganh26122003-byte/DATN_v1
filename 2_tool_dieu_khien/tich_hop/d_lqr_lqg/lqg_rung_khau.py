"""LQG giảm rung khâu — đầu vào GÓC + VẬN TỐC encoder (C26, 20/12/2026).

Yêu cầu người dùng 20/12 23:xx: "ở LQR/LQG tín hiệu vào là góc và vận tốc, từ đó tính ra rung của từng khâu,
sau đó áp dụng LQR/LQG để giảm rung; code nhúng được vào STM32".

Luồng tín hiệu mỗi chu kỳ 1 ms (giống hệt bản C `firmware_v462_lqg_ghep/Core/Src/lqg_rung_khau.c`):

  encoder 6 động cơ ──► yq = sai số góc (rad)      = (encoder − xung tham chiếu) · DQ_STEP
                    └─► yw = sai số vận tốc (rad/s) = (e_k − e_{k−1}) · DQ_STEP / Ts   (firmware đã tính sẵn)
        │
        ▼  Kalman 36 trạng thái (mô hình discrete_v461: động cơ – lò xo truyền động – khâu, ghép 6 khớp)
  x̂ = [q_đc(6), q_khâu(6), ω_đc(6), ω_khâu(6), u_trễ(6), q_đc_trước(6)]
        │   đo: yq = q_đc ;  yw = (q_đc − q_đc_trước)/Ts     (mô hình đúng của vận tốc sai phân encoder)
        ▼
  RUNG TỪNG KHÂU (ước lượng, không có cảm biến khâu, không IMU):
        r_j  = q̂_khâu_j               (lệch góc khâu j so với tham chiếu, rad) — cái làm đầu bút rung
        ṙ_j  = ω̂_khâu_j               (tốc độ rung khâu j, rad/s)
        δ_j  = q̂_khâu_j − q̂_đc_j      (phần xoắn của truyền động đàn hồi khâu j, rad)
        │
        ▼  LQR trên x̂, hàm giá J = Σ q_load·r² + q_motor·q_đc² + rw·u²  (+ tuỳ chọn q_xoan·δ², q_vxoan·δ̇²)
  u = −K x̂  → giới hạn RATE·Ts, |u| ≤ UMAX, xung giữ (HYST) → ảnh B (CAP/TRIP/TOTAL) như firmware cũ.

C40 (23/12, đo robot thật: driver HBS57 làm trục đi SAU lệnh 19 ms, K1): encoder phản ánh lệnh của 19 ms trước, nên
  so nó với lệnh hiện tại sẽ khuếch đại rung. Tách x̂ = x_m + x_e:
    x_m : dự báo từ mô hình (chính là LQR, không dùng đo);
    x_e : Kalman trên PHẦN DƯ ĐÃ CANH TRỄ  r(k) = encoder(k) − q_ref(k−d_ref) − q_m(k−d_m)  (bỏ phần trôi chậm),
    u = −K·x_m − K₂·x_e,  K₂ = g·K·A^d  (hàng j dự báo tiến d_j ms, hệ số tin cậy g < 1 để bền khi trễ thật lệch số khai).
  Trễ khai = 0, g = 1, loc_cham = 0 thì trùng Kalman cũ.

C54 (23/12): thêm phần BÙ TRỰC TIẾP mô-men của quỹ đạo:  u = −K·x_m − K₂·x_e + K_τ·τ.
  τ đã biết trước (quỹ đạo do tool gửi), nên bù thẳng thay vì đợi mô hình lệch rồi mới kéo lại: u đổi từ từ theo mô-men,
  đầu bút êm hơn và hết phần võng tĩnh. K_τ = he_so_tau·(N + K·X), X, N là trạng thái và lệnh bù cân bằng với q_khâu = 0.
  τ trọng lực dùng ma trận dây cung HOME → vùng viết (G_TRONG_LUC) thay cho đạo hàm tại một tư thế, vì cánh tay đi hơn 20° từ HOME.

Không nới ngưỡng nào; J6 không bù (1 bước = 1,57 mrad) như v461. Chỉ mô phỏng / SIL; chưa nạp.
"""
from __future__ import annotations

import numpy as np
from scipy.linalg import solve_discrete_are

from .mo_hinh import bl_v461, discrete_v461, friction_v461, mg_v461, wn_v461, zz_v461

NX = 36
NY = 12
Q_THIET_KE_DO = (-4.28, 72.48, -15.82, 7.35, -72.24, -7.57)   # tư thế thiết kế: trung bình góc khớp khi viết 34 chữ (20/12)


# Cấu hình chọn (C26, quét 6 chữ khó + kiểm bền vững, xem ket_qua/C26_lqg_rung_khau/):
MAC_DINH = dict(rw=0.3, q_load=1.0, q_vload=0.0, q_motor=1e-3, q_xoan=0.0, q_vxoan=0.0, w_luc=0.1,
                tre_lenh_ms=0.0, he_so_hc=1.0, loc_cham_hz=0.0)
# C50 (23/12): u phải là thứ bộ phát xung làm được. Trước đây RATE cho tới 24 bước/ms trong khi bộ phát chỉ nhận 4–5
# → lệnh bù chạy xa xung thực phát (bão hoà tốc độ) và dao động. Nay tốc độ đổi u = đúng giới hạn bộ phát xung bù;
# biên độ u ≈ 3 lần mức lớn nhất cần khi viết 34 chữ. Cả hai chỉ SIẾT lại, không nới ngưỡng cũ.
U_TOC_DO_BUOC_MS = (2, 4, 5, 4, 4, 1)
U_MAX_BUOC = (40, 120, 160, 30, 30, 5)


def gioi_han_u(g):
    """(tốc độ, biên độ) của u theo rad/ms và rad."""
    dq = np.asarray(g["DQ_STEP"], float)
    return (np.minimum(np.asarray(g["RATE"], float) * float(g["TS"]), np.asarray(U_TOC_DO_BUOC_MS, float) * dq),
            np.minimum(np.asarray(g["UMAX"], float), np.asarray(U_MAX_BUOC, float) * dq))


# C53 (23/12): CANH DAO ĐỘNG của LQG. Khi phần hiệu chỉnh theo encoder đánh nhau với vòng kín của driver, phần dư encoder
# dao động mạnh ở > 6 Hz. RMS trượt (80 ms) của phần dư vượt ngưỡng ở bất kỳ khớp nào → tắt dần phần −K₂·x_e trong 50 ms và
# giữ tắt tới lần đặt chế độ sau: LQG tự về LQR (chỉ dùng mô hình, không thể cộng hưởng với encoder).
# Ngưỡng (bước): mô phỏng đúng mô hình ≤ 3, lệch trễ 5 ms ≤ 12; LQG C40 gây rung trên robot thật: K2 24, K3 43 bước RMS.
CANH_BUOC = (12.0, 15.0, 20.0, 12.0, 10.0, 1e6)
CANH_LOC_HZ, CANH_TAU_S, CANH_TAT_S = 6.0, 0.080, 0.050


def canh_he_so(ts=1e-3):
    return 1.0 - float(np.exp(-2.0 * np.pi * CANH_LOC_HZ * ts)), ts / CANH_TAU_S, ts / CANH_TAT_S


N_VONG = 32          # độ dài bộ đệm trễ (firmware LQGRK_N_VONG); trễ tối đa 31 ms


# C54: g(q) − g(HOME) ≈ G_TRONG_LUC·(q − HOME) (Nm, rad), khớp bình phương tối thiểu trên đường đi HOME → viết → HOME của 17 chữ/từ
# (phần viết trọng số 3), theo mg_v461. Đạo hàm tại tư thế thiết kế (dùng tới C53) lệch 2,1 Nm ở K2 và 1,8 Nm ở K3 khi viết,
# tức bù sai K3 cỡ 0,46 mrad; ma trận này lệch 0,08 và 0,05 Nm. Trọng lực không phụ thuộc K1, K6.
G_TRONG_LUC = np.array([[0, 0, 0, 0, 0, 0],
                        [0, -25.2634, 2.1372, 0.0724, 1.5425, 0],
                        [0, 1.6699, 2.4561, 0.0966, 1.3655, 0],
                        [0, 0.2001, 0.2694, -0.8842, -0.0333, 0],
                        [0, 0.7607, 0.7733, -0.0968, 0.7913, 0],
                        [0, 0, 0, 0, 0, 0]], float)


def tau_tham_chieu(a_ref, v_ref, dq_ref, q_design, he_so_ma_sat=1.0):
    """Mô-men tham chiếu bộ điều khiển biết (N×6), đúng như lqgrk_tau_ref trong firmware: M tại tư thế thiết kế, khối lượng danh định."""
    M0, _ = mg_v461(np.asarray(q_design, float))
    a, v, d = (np.asarray(x, float) for x in (a_ref, v_ref, dq_ref))
    return -(a @ M0.T + v * np.asarray(bl_v461) + d @ G_TRONG_LUC.T + he_so_ma_sat * np.asarray(friction_v461) * np.tanh(v / 0.02))


def tre_mau(tre_lenh_ms, ts=1e-3):
    """(d_ref, d_m) số mẫu trễ từng khớp: toàn phần, và phần còn lại sau khi trừ trễ 2ζ/ω đã có trong mô hình."""
    tt = np.broadcast_to(np.asarray(tre_lenh_ms, float), 6)
    d_ref = np.round(tt * 1e-3 / ts).astype(int)
    d_m = np.maximum(0, np.round((tt * 1e-3 - 2.0 * zz_v461 / wn_v461) / ts)).astype(int)
    if (d_ref < 0).any() or d_ref.max() >= N_VONG:
        raise ValueError(f"tre_lenh_ms phải trong 0..{N_VONG - 1} ms")
    return d_ref, d_m


def thiet_ke_rung_khau(q_design, *, ts=1e-3, rw=0.3, q_xoan=0.0, q_vxoan=0.0, q_load=1.0, q_vload=0.0,
                       q_motor=1e-3, w_luc=0.1, delta_enc=None, he_so_nhieu_v=1.0, mass_scale=1.0, k_scale=1.0,
                       tre_lenh_ms=0.0, he_so_hc=1.0, loc_cham_hz=0.0, he_so_tau=0.0, he_so_ma_sat=1.0):
    """Thiết kế Kalman (đo góc + vận tốc) và LQR (phạt rung khâu δ, δ̇).

    q_load, q_vload: phạt lệch góc / vận tốc khâu (rung khâu); q_xoan, q_vxoan: (tuỳ chọn) phạt xoắn δ, δ̇;
    q_motor: phạt nhỏ góc động cơ; rw: phạt lệnh bù (một số hoặc 6 số theo khớp); w_luc: cường độ nhiễu lực (Kalman).
    he_so_tau: phần bù trực tiếp mô-men tham chiếu (0 = không, 1 = triệt hết lệch tĩnh; một số hoặc 6 số); he_so_ma_sat: phần ma sát khô trong τ.
    Ghi chú quét C26: phạt δ/δ̇ hoặc q_vload > 0 làm rung đầu bút TĂNG; phạt q_khâu là đúng mục tiêu.
    """
    A, Bn, Bo, E, M, G = discrete_v461(np.asarray(q_design, float), mass=mass_scale, ts=ts, k_scale=k_scale)
    I6 = np.eye(6)
    Aa = np.zeros((NX, NX)); Aa[:24, :24] = A; Aa[:24, 24:30] = Bo; Aa[30:36, 0:6] = I6
    Ba = np.zeros((NX, 6)); Ba[:24] = Bn; Ba[24:30] = I6
    Ea = np.zeros((NX, 6)); Ea[:24] = E
    # toạ độ rung khâu
    Dq = np.zeros((6, NX)); Dq[:, 0:6] = -I6; Dq[:, 6:12] = I6          # δ  = q_khâu − q_đc
    Dv = np.zeros((6, NX)); Dv[:, 12:18] = -I6; Dv[:, 18:24] = I6      # δ̇ = ω_khâu − ω_đc
    Q = q_xoan * Dq.T @ Dq + q_vxoan * Dv.T @ Dv
    Q[0:6, 0:6] += I6 * q_motor
    Q[6:12, 6:12] += I6 * q_load
    Q[18:24, 18:24] += I6 * q_vload
    R = np.diag(np.broadcast_to(np.asarray(rw, float), 6))
    P = solve_discrete_are(Aa, Ba, Q, R)
    K = np.linalg.solve(R + Ba.T @ P @ Ba, Ba.T @ P @ Aa)
    # đo: góc + vận tốc sai phân
    C = np.zeros((NY, NX)); C[0:6, 0:6] = I6; C[6:12, 0:6] = I6 / ts; C[6:12, 30:36] = -I6 / ts
    de = np.asarray(delta_enc, float) if delta_enc is not None else np.full(6, 1e-4)
    s2 = de ** 2 / 12.0                                  # nhiễu lượng tử góc
    V = np.zeros((NY, NY))
    V[0:6, 0:6] = np.diag(s2)
    V[6:12, 6:12] = np.diag(2.0 * s2 / ts ** 2) * he_so_nhieu_v   # vận tốc sai phân: (n_k − n_{k−1})/Ts
    V[0:6, 6:12] = V[6:12, 0:6] = np.diag(s2 / ts) * np.sqrt(he_so_nhieu_v)
    W = Ea @ np.diag(np.full(6, w_luc)) @ Ea.T + np.eye(NX) * 1e-14
    S = solve_discrete_are(Aa.T, C.T, W, V)
    Lk = S @ C.T @ np.linalg.inv(C @ S @ C.T + V)
    vong_kin = np.max(np.abs(np.linalg.eigvals(Aa - Ba @ K)))
    kalman = np.max(np.abs(np.linalg.eigvals(Aa - Aa @ Lk @ C)))
    d_ref, d_m = tre_mau(tre_lenh_ms, ts)
    # C50: dự báo tiến theo trễ RIÊNG của từng khớp (hàng j dùng A^d_m[j]); trước đây lấy trung bình chung 6 khớp.
    K2 = float(he_so_hc) * np.vstack([K[j] @ np.linalg.matrix_power(Aa, int(d_m[j])) for j in range(6)])
    loc = 1.0 - float(np.exp(-2.0 * np.pi * float(loc_cham_hz) * ts))
    # C54: cân bằng với τ không đổi và q_khâu = 0:  x = A x + B u + E τ  →  x = X τ, u = N τ;  K_τ = N + K X
    Ck = np.zeros((6, NX)); Ck[:, 6:12] = I6
    XN = np.linalg.solve(np.block([[np.eye(NX) - Aa, -Ba], [Ck, np.zeros((6, 6))]]), np.vstack([Ea, np.zeros((6, 6))]))
    KT = np.broadcast_to(np.asarray(he_so_tau, float), 6)[:, None] * (XN[NX:] + K @ XN[:NX])
    return {"KT": KT, "he_so_tau": he_so_tau, "he_so_ma_sat": float(he_so_ma_sat), "K2": K2, "d_ref": d_ref, "d_m": d_m, "loc": loc, "tre_lenh_ms": tre_lenh_ms, "he_so_hc": he_so_hc,
            "Aa": Aa, "Ba": Ba, "Ea": Ea, "K": K, "L": Lk, "C": C, "Dq": Dq, "Dv": Dv,
            "q_design": np.asarray(q_design, float), "ts": ts, "rw": rw, "q_xoan": q_xoan, "q_vxoan": q_vxoan,
            "q_load": q_load, "q_motor": q_motor, "w_luc": w_luc,
            "rho_vong_kin": float(vong_kin), "rho_kalman": float(kalman)}


class LQGRungKhau:
    """Bộ điều khiển giảm rung khâu; một đối tượng mới cho mỗi lần mô phỏng (giao diện như LQGGhep)."""

    def __init__(self, g, thiet_ke: dict, *, hyst=None, khop_tat=(5,), vw_tu_encoder=True):
        self.d = thiet_ke
        self.mode = 2; self.ap_dung = 1
        self._ts = float(thiet_ke["ts"])
        self._step_lim, self._umax = gioi_han_u(g)
        self._dq = np.asarray(g["DQ_STEP"], float)
        self._hyst = float(g["HYST"]) if hyst is None else float(hyst)
        self._tat = np.zeros(6, bool); self._tat[list(khop_tat)] = True
        self._vw_enc = bool(vw_tu_encoder)   # True: yw = (e_k − e_{k−1})/Ts đúng như firmware tính
        self.lqr_g = None
        self._cap = np.array((2, 4, 5, 4, 4, 1), int)      # xung bù đổi tối đa mỗi ms: CTRL_INJ_CAP_PER_MS trong main.c
        self.reset()

    def reset(self):
        self.xh = np.zeros(NX)              # x_m: dự báo mô hình
        self.xe = np.zeros(NX)              # x_e: sai lệch ước lượng từ phần dư encoder đã canh trễ
        self._q_ref = np.zeros(6); self._k = 0
        self._v_ref = np.zeros((N_VONG, 6)); self._v_m = np.zeros((N_VONG, 6))
        self._cham = np.zeros(6); self._r_truoc = np.zeros(6)
        self._canh_loc = np.zeros(6); self._canh_nl = np.zeros(6); self.w_hc = 1.0; self.da_tat_hc = False
        self.u = np.zeros(6, np.float32); self.u_kf = self.u.copy(); self.e_q = self.u.copy()
        self.e_w = np.zeros(6)
        self.hold = np.zeros(6, np.int32)
        self.inj = np.zeros(6, int)
        self.x = np.zeros((6, 6), np.float32)
        self._yq_truoc = np.zeros(6)
        self.rung_khau = np.zeros(6)       # q̂_khâu: lệch góc khâu (rad)
        self.toc_do_rung = np.zeros(6)     # ω̂_khâu (rad/s)
        self.xoan = np.zeros(6)            # δ̂ = q̂_khâu − q̂_đc (rad)

    def dat_tham_chieu(self, q_ref):
        """Góc tham chiếu hiện tại so với lúc bật (rad) — firmware: lqgg_dq."""
        self._q_ref = np.asarray(q_ref, float).copy()

    # --- bước 1: cập nhật đo (góc + vận tốc) → rung khâu → LQR
    def cap_nhat(self, yq, yw, tau=None):
        d = self.d
        j6 = np.arange(6); i = self._k % N_VONG; self._k += 1
        self._v_ref[i] = self._q_ref; self._v_m[i] = self.xh[:6]
        r = np.asarray(yq, float) + (self._q_ref - self._v_ref[(i - d["d_ref"]) % N_VONG, j6]) \
            - self._v_m[(i - d["d_m"]) % N_VONG, j6]
        self._cham += d["loc"] * (r - self._cham); r = r - self._cham
        rv = (r - self._r_truoc) / self._ts; self._r_truoc = r
        self._hieu_chinh(r, rv)
        xt = self.xh + self.xe
        self.rung_khau[:] = xt[6:12]
        self.toc_do_rung[:] = xt[18:24]
        self.xoan[:] = d["Dq"] @ xt
        a_loc, a_nl, a_tat = canh_he_so(self._ts)       # C53: canh dao động
        self._canh_loc += a_loc * (r - self._canh_loc); b = (r - self._canh_loc) / self._dq
        self._canh_nl += a_nl * (b * b - self._canh_nl)
        if (self._canh_nl > np.square(CANH_BUOC)).any():
            self.da_tat_hc = True
        if self.da_tat_hc:
            self.w_hc = max(0.0, self.w_hc - a_tat)
        v = self._luat(tau)
        v[self._tat] = 0.0
        du = np.clip(v - self.u, -self._step_lim, self._step_lim)
        self.u[:] = np.clip(self.u + du, -self._umax, self._umax)
        tg = self.u / self._dq
        ch = np.abs(tg - self.hold) > self._hyst
        if ch.any():
            self.hold[ch] = np.where(tg[ch] >= 0, np.floor(tg[ch] + 0.5), np.ceil(tg[ch] - 0.5)).astype(np.int32)
        return self.hold

    def _hieu_chinh(self, r, rv):
        """Kalman 36 trạng thái trên phần dư encoder."""
        inn = np.concatenate([r, rv]) - self.d["C"] @ self.xe
        self.e_q[:] = inn[:6]; self.e_w[:] = inn[6:]
        self.xe = self.xe + self.d["L"] @ inn

    def _luat(self, tau):
        v = -(self.d["K"] @ self.xh) - self.w_hc * (self.d["K2"] @ self.xe)
        return v if tau is None else v + self.d["KT"] @ np.asarray(tau, float)         # C54: bù trực tiếp mô-men tham chiếu

    # --- bước 2: dự đoán với xung bù đã thật sự đưa vào bộ phát + mô-men tham chiếu
    def du_doan(self, u_ap, tau=None):
        d = self.d
        xn = np.empty(NX)
        xn[:24] = d["Aa"][:24] @ self.xh + d["Ba"][:24] @ u_ap
        if tau is not None:
            xn[:24] += d["Ea"][:24] @ np.asarray(tau, float)
        xn[24:30] = u_ap
        xn[30:36] = self.xh[0:6]
        self.xh = xn
        self.xe = d["Aa"] @ self.xe

    def _step_fast_inplace(self, yq, yw, dqref=None, *, apply=None, tau=None):
        yq = np.asarray(yq, float)
        if self._vw_enc or yw is None:
            yw = (yq - self._yq_truoc) / self._ts
        self._yq_truoc = yq.copy()
        self.cap_nhat(yq, yw, tau)
        ap = 1 if apply is None else int(bool(apply))
        self.u_kf[:] = self.u if ap else 0.0
        if ap:
            self.inj = self.inj + np.clip(self.hold - self.inj, -self._cap, self._cap)
        else:
            self.inj = np.zeros(6, int)
        self.du_doan(self.inj * self._dq, tau)


def tao(thiet_ke: dict, **kw):
    """Factory cho mo_phong_3_che_do(lqg_ghep=...)."""
    return lambda g: LQGRungKhau(g, thiet_ke, **kw)
