/* LQG ghep 6 khop v461 cho STM32H723 (20/12/2026 Claude). Phan chieu tich_hop/lqg/lqg_ghep.py (LQGGhep).
 * Che do 3 cua lenh 0x30. Chi phan hoi 6 encoder dong co; mo-men tham chieu tau chi vao buoc du doan Kalman.
 * Goi moi 1 ms: lqg_ghep_capnhat() -> hold[] (muc tieu xung bu, anh B ap CAP/TRIP/TOTAL nhu cu),
 *               sau khi main cap nhat tong xung bu da yeu cau: lqg_ghep_du_doan(). */
#include "lqg_ghep_v461.h"
#include <math.h>
#include <string.h>

void lqg_ghep_reset(lqg_ghep_state_t *s) { memset(s, 0, sizeof(*s)); }

void lqg_ghep_capnhat(lqg_ghep_state_t *s, const float yq[6], int32_t hold_out[6])
{
    float inn[6];
    for (int i = 0; i < 6; i++) { inn[i] = yq[i] - s->xh[i]; s->e_q[i] = inn[i]; }
    for (int r = 0; r < LQGG_NX; r++) {
        float a = 0.f;
        for (int i = 0; i < 6; i++) a += LQGG_L[r][i] * inn[i];
        s->xh[r] += a;
    }
    for (int j = 0; j < 6; j++) {
        float a = 0.f;
        for (int c = 0; c < LQGG_NX; c++) a -= LQGG_K[j][c] * s->xh[c];
        if (LQGG_KHOP_TAT[j]) a = 0.f;
        float du = a - s->u[j];
        const float lim = LQGG_RATE[j] * LQGG_TS;
        if (du > lim) du = lim; else if (du < -lim) du = -lim;
        float un = s->u[j] + du;
        if (un > LQGG_UMAX[j]) un = LQGG_UMAX[j]; else if (un < -LQGG_UMAX[j]) un = -LQGG_UMAX[j];
        s->u[j] = un;
        const float tg = un / LQGG_DQ_STEP[j];
        if (fabsf(tg - (float)s->hold[j]) > LQGG_HYST) s->hold[j] = (int32_t)lroundf(tg);
        hold_out[j] = s->hold[j];
    }
}

void lqg_ghep_du_doan(lqg_ghep_state_t *s, const int32_t inj_applied[6], const float tau[6], uint8_t apply)
{
    float uap[6], xn[LQGG_NX];
    for (int j = 0; j < 6; j++) uap[j] = apply ? (float)inj_applied[j] * LQGG_DQ_STEP[j] : 0.f;
    for (int r = 0; r < 24; r++) {
        float a = 0.f;
        for (int c = 0; c < LQGG_NX; c++) a += LQGG_AA[r][c] * s->xh[c];
        for (int i = 0; i < 6; i++) a += LQGG_BA[r][i] * uap[i] + LQGG_EA[r][i] * tau[i];
        xn[r] = a;
    }
    for (int i = 0; i < 6; i++) xn[24 + i] = uap[i];
    memcpy(s->xh, xn, sizeof(xn));
}

void lqg_ghep_step(lqg_ghep_state_t *s, const float yq[6], const float tau[6], const int32_t inj_applied[6],
                   uint8_t apply, int32_t hold_out[6])
{
    lqg_ghep_capnhat(s, yq, hold_out);
    lqg_ghep_du_doan(s, inj_applied, tau, apply);
}

void lqg_ghep_tau_ref(const float a_ref[6], const float v_ref[6], const float dq_ref[6], float tau[6])
{
    for (int j = 0; j < 6; j++) {
        float m = 0.f, gq = 0.f;
        for (int c = 0; c < 6; c++) { m += LQGG_M0[j][c] * a_ref[c]; gq += LQGG_G0[j][c] * dq_ref[c]; }
        tau[j] = -(m + LQGG_B[j] * v_ref[j] + gq + LQGG_FC[j] * tanhf(v_ref[j] / 0.02f));
    }
}
