/* LQG giam rung khau 6 khop v461 cho STM32H723 (C26, 20/12/2026 Claude). Phan chieu tich_hop/lqg/lqg_rung_khau.py.
 *
 * DAU VAO moi 1 ms (chi encoder dong co, khong IMU):
 *   yq[j] = sai so goc  (rad)   = (encoder - xung tham chieu) * DQ_STEP          (main.c: yq)
 *   yw[j] = sai so van toc (rad/s) = (e_k - e_{k-1}) * DQ_STEP / Ts               (main.c: yw)
 * BUOC 1 lqgrk_capnhat():  Kalman do [yq; yw] -> x_hat -> RUNG TUNG KHAU (rung_khau, toc_do_rung, xoan)
 *                          -> LQR u = -K x_hat -> gioi han RATE*Ts, |u| <= UMAX -> xung giu (HYST) -> hold_out[]
 * BUOC 2 lqgrk_du_doan():  sau khi main cap nhat tong xung bu da yeu cau (anh B: CAP/TRIP/TOTAL nhu cu).
 * C40 (23/12): driver HBS57 lam truc di sau lenh 19 ms (do that, K1). x = xh (mo hinh) + xe (Kalman tren phan du
 *   encoder da canh tre); u = -K*xh - K2*xe. yw khong dung truc tiep: van toc sai phan duoc tinh tu phan du da canh tre.
 * C54 (23/12): + KT*tau: bu truc tiep mo-men cua quy dao (tau tu lqgrk_tau_ref cung nhip), khong doi mo hinh lech roi moi keo lai.
 * Phep tinh/chu ky (LQG): ~ 36*12 + 6*60 + 24*(60+12) = 2520 nhan-cong float.
 * Ban truoc C40: ~ 36*12 + 6*30 + 24*(30+12) = 1620 nhan-cong float (FPU) -> vai chuc us @550 MHz. */
#include "lqg_rung_khau_v461.h"
#include <math.h>
#include <string.h>

/* C28 (21/12): 1 = LQG (Kalman hieu chinh, che do 3); 0 = LQR (x du bao tu mo hinh + tau_ref + xung bu, che do 1).
 * Cung luat u = -K x cho ca hai; main.c dat bien nay truoc moi lan goi lqgrk_capnhat(). */
uint8_t lqgrk_hieu_chinh = 1u;

void lqgrk_reset(lqgrk_state_t *s) { memset(s, 0, sizeof(*s)); }

void lqgrk_dat_tham_chieu(lqgrk_state_t *s, const float dq_ref[6])
{
    for (int i = 0; i < 6; i++) s->q_ref[i] = dq_ref[i];
}

void lqgrk_capnhat(lqgrk_state_t *s, const float yq[6], const float yw[6], const float tau[6], int32_t hold_out[6])
{
    float inn[LQGRK_NY];
    const uint32_t v = s->vong % LQGRK_N_VONG;
    (void)yw;
    s->vong++;
    for (int i = 0; i < 6; i++) {
        s->v_ref[v][i] = s->q_ref[i]; s->v_m[v][i] = s->xh[i];
        /* encoder(k) - q_ref(k - D_REF) - q_m(k - D_M); yq = encoder(k) - q_ref(k) */
        float r = yq[i] + (s->q_ref[i] - s->v_ref[(v + LQGRK_N_VONG - LQGRK_D_REF[i]) % LQGRK_N_VONG][i])
                  - s->v_m[(v + LQGRK_N_VONG - LQGRK_D_M[i]) % LQGRK_N_VONG][i];
        s->cham[i] += LQGRK_LOC * (r - s->cham[i]);
        r -= s->cham[i];
        inn[i] = r - s->xe[i];                                                                  /* goc */
        inn[6 + i] = ((r - s->r_truoc[i]) - (s->xe[i] - s->xe[30 + i])) * (1.0f / LQGRK_TS);   /* van toc sai phan */
        s->r_truoc[i] = r;
        if (lqgrk_hieu_chinh) {               /* C53: canh dao dong - encoder va vong kin driver danh nhau */
            s->canh_loc[i] += LQGRK_CANH_HS[0] * (r - s->canh_loc[i]);
            const float b = (r - s->canh_loc[i]) / LQGRK_DQ_STEP[i];
            s->canh_nl[i] += LQGRK_CANH_HS[1] * (b * b - s->canh_nl[i]);
            if (!(s->canh_nl[i] <= LQGRK_CANH[i] * LQGRK_CANH[i])) s->da_tat_hc = 1u;   /* ke ca NaN */
        }
        s->e_q[i] = inn[i]; s->e_w[i] = inn[6 + i];
    }
    if (lqgrk_hieu_chinh) {                   /* LQG: Kalman; LQR: bo qua, xe = 0 */
        for (int r = 0; r < LQGRK_NX; r++) {
            float a = 0.f;
            for (int i = 0; i < LQGRK_NY; i++) a += LQGRK_L[r][i] * inn[i];
            s->xe[r] += a;
        }
    }
    for (int j = 0; j < 6; j++) {             /* rung tung khau (uoc luong) */
        s->rung_khau[j] = s->xh[6 + j] + s->xe[6 + j];
        s->toc_do_rung[j] = s->xh[18 + j] + s->xe[18 + j];
        s->xoan[j] = s->rung_khau[j] - s->xh[j] - s->xe[j];
    }
    if (s->da_tat_hc && s->tat_hc < 1.f) { s->tat_hc += LQGRK_CANH_HS[2]; if (s->tat_hc > 1.f) s->tat_hc = 1.f; }
    const float w_hc = 1.f - s->tat_hc;       /* 1 = LQG day du, 0 = chi con LQR */
    for (int j = 0; j < 6; j++) {             /* LQR */
        float a = 0.f;
        float b = 0.f;
        for (int c = 0; c < LQGRK_NA; c++) { a -= LQGRK_K[j][c] * s->xh[c]; b += LQGRK_K2[j][c] * s->xe[c]; }
        a -= w_hc * b;
        for (int c = 0; c < 6; c++) a += LQGRK_KT[j][c] * tau[c];
        if (LQGRK_KHOP_TAT[j]) a = 0.f;
        float du = a - s->u[j];
        const float lim = LQGRK_RATE[j] * LQGRK_TS;
        if (du > lim) du = lim; else if (du < -lim) du = -lim;
        float un = s->u[j] + du;
        if (un > LQGRK_UMAX[j]) un = LQGRK_UMAX[j]; else if (un < -LQGRK_UMAX[j]) un = -LQGRK_UMAX[j];
        if (!(un == un)) un = 0.f;            /* NaN -> 0 (an toan) */
        s->u[j] = un;
        const float tg = un / LQGRK_DQ_STEP[j];
        if (fabsf(tg - (float)s->hold[j]) > LQGRK_HYST) s->hold[j] = (int32_t)lroundf(tg);
        hold_out[j] = s->hold[j];
    }
}

void lqgrk_du_doan(lqgrk_state_t *s, const int32_t inj_applied[6], const float tau[6], uint8_t apply)
{
    float uap[6], xn[LQGRK_NX];
    for (int j = 0; j < 6; j++) uap[j] = apply ? (float)inj_applied[j] * LQGRK_DQ_STEP[j] : 0.f;
    for (int r = 0; r < 24; r++) {
        float a = 0.f;
        for (int c = 0; c < LQGRK_NA; c++) a += LQGRK_AA[r][c] * s->xh[c];
        for (int i = 0; i < 6; i++) a += LQGRK_BA[r][i] * uap[i] + LQGRK_EA[r][i] * tau[i];
        xn[r] = a;
    }
    for (int i = 0; i < 6; i++) { xn[24 + i] = uap[i]; xn[30 + i] = s->xh[i]; }
    memcpy(s->xh, xn, sizeof(xn));
    if (lqgrk_hieu_chinh) {                   /* xe(k+1) = A xe(k): khong co dau vao; hang 24..29 = 0 */
        for (int r = 0; r < 24; r++) {
            float a = 0.f;
            for (int c = 0; c < LQGRK_NA; c++) a += LQGRK_AA[r][c] * s->xe[c];
            xn[r] = a;
        }
        for (int i = 0; i < 6; i++) { xn[24 + i] = 0.f; xn[30 + i] = s->xe[i]; }
        memcpy(s->xe, xn, sizeof(xn));
    }
}

void lqgrk_tau_ref(const float a_ref[6], const float v_ref[6], const float dq_ref[6], float tau[6])
{
    for (int j = 0; j < 6; j++) {
        float m = 0.f, gq = 0.f;
        for (int c = 0; c < 6; c++) { m += LQGRK_M0[j][c] * a_ref[c]; gq += LQGRK_G0[j][c] * dq_ref[c]; }
        tau[j] = -(m + LQGRK_B[j] * v_ref[j] + gq + LQGRK_FC[j] * tanhf(v_ref[j] / 0.02f));
    }
}
