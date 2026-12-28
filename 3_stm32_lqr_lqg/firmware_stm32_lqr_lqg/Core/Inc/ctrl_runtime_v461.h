/* ctrl_runtime_v461.h - Bo dieu khien LQR/LQG 1 kHz cho firmware v461 (4000 xung/vong).
 * TRICH NGUYEN VAN ham ctrl_step_tau_dqstep tu TOOL_TICH_HOP/tich_hop/lqg/_sim_fast.c (nhanh CTRL_USE_V461),
 * la ban da doi chieu voi mo phong Python tich_hop/lqg/bo_dieu_khien.py (float32, max|du| <= 1.4e-9).
 * He so: lqg_gains_v461.h / lqr_gains_v461.h do `python -m tich_hop.lqg.thiet_ke_v461` sinh - KHONG sua tay.
 * BIEN DICH BAT BUOC: -ffp-contract=off (cam gop FMA) de khop bit voi mo phong; float32; khong cap phat dong.
 * mode: 0 = KHONG (chi quan sat, hold = 0), 1 = LQR, 2 = LQG. apply = 0: chi tinh (quan sat), khong dua u vao vong kin.
 * Claude tao 16/12/2026 - chua nap, chua chay tren robot. */
#ifndef CTRL_RUNTIME_V461_H
#define CTRL_RUNTIME_V461_H
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "lqg_gains_v461.h"
#include "lqr_gains_v461.h"
/* Cam gop FMA chi trong bo dieu khien (khong anh huong phan con lai cua firmware). */
#pragma GCC push_options
#pragma GCC optimize ("fp-contract=off")
#if !defined(LQG_PPR) || LQG_PPR != 4000 || !defined(LQR_PPR) || LQR_PPR != 4000
#error "ctrl_runtime_v461.h can he so v461 (4000 xung/vong)"
#endif
#ifndef CTRL_USE_LQR_V2
#define CTRL_USE_LQR_V2 1
#endif
typedef struct {
    float x[6][6], u[6], u_kf[6], yq_d[6], yw_d[6], e_q[6];
    int32_t hold[6];
} ctrl_state_t;
static inline void ctrl_reset(ctrl_state_t *s) { memset(s, 0, sizeof(*s)); }
/* Doi che do: tu choi khi dang chay quy dao (busy) - giong ctrl_runtime.h FW 11. */
static inline uint8_t ctrl_mode_request(ctrl_state_t *s, uint8_t *mode, uint8_t *apply,
                                        uint8_t requested, uint8_t enable, uint8_t busy) {
    /* C32 (21/12 Claude): chi con 0 KHONG, 1 LQR, 3 LQG (lqg_rung_khau_v461.c); che do 2 (LQG v461 cu) bi tu choi */
    if (requested > 3u || requested == 2u || enable > 1u) return 1u;
    if (busy) return 2u;
    ctrl_reset(s); *mode = requested; *apply = (uint8_t)(enable && requested); return 0u;
}
static inline void ctrl_step_tau_dqstep(
    ctrl_state_t *s,
    const float yq[6],
    const float yw[6],
    const float dqref[6],
    const float tau[6],
    const double dqstep[6],
    uint8_t mode,
    uint8_t apply
) {
    for (unsigned j = 0; j < 6; j++) {
        float xn[6] = {0}, xp[6], v = 0.0f;
        if (mode == 2) {
            float v0 = 0.0f, v1 = 0.0f;
            for (unsigned c = 0; c < 6; c++) {
                v0 += (float)LQG_C[j][0][c] * s->x[j][c];
                v1 += (float)LQG_C[j][1][c] * s->x[j][c];
            }
            float e0 = s->yq_d[j] - v0, e1 = s->yw_d[j] - v1;
            s->e_q[j] = e0;
            for (unsigned a = 0; a < 6; a++) {
                xp[a] = (s->x[j][a] + (float)LQG_L[j][a][0] * e0) + (float)LQG_L[j][a][1] * e1;
            }
            for (unsigned a = 0; a < 6; a++) {
                float z = (float)LQG_B[j][a] * s->u_kf[j];
                for (unsigned c = 0; c < 6; c++) z += (float)LQG_A[j][a][c] * xp[c];
#if defined(LQG_HAS_TAU_INPUT) && LQG_HAS_TAU_INPUT
                if (tau) z += (float)LQG_E[j][a] * tau[j];
#else
                (void)tau;
#endif
                xn[a] = z;
            }
            float uff = LQG_FF_ON ? (float)LQG_FF[j] * tanhf(dqref[j] / (float)LQG_FF_EPS) : 0.0f;
            float xs[6] = {uff, uff, 0, 0, 0, uff};
            v = uff;
            for (unsigned c = 0; c < 6; c++) v -= (float)LQG_K[j][c] * (xn[c] - xs[c]);
#if defined(LQG_DEADZONE_STEPS)
            if ((float)LQG_DEADZONE_STEPS > 0.0f && !LQG_FF_ON) {
                float dz_lqg = (float)LQG_DEADZONE_STEPS * (float)dqstep[j];
                if (fabsf(s->yq_d[j]) < dz_lqg && s->hold[j] == 0 && fabsf(xn[4]) < dz_lqg) {
                    v = 0.0f;
                }
            }
#endif
        } else if (mode == 1) {
#if CTRL_USE_LQR_V2
            xn[0] = s->yq_d[j];
            xn[2] = s->yw_d[j];
            xn[5] = s->u_kf[j];
            s->e_q[j] = 0;
            float dz = (float)LQR_DEADZONE_STEPS * (float)dqstep[j], eq = s->yq_d[j];
            if (fabsf(eq) < dz && s->hold[j] == 0) {
                v = 0.0f;
            } else {
                float eq_eff = 0.0f;
                if (eq > dz) eq_eff = eq - dz;
                else if (eq < -dz) eq_eff = eq + dz;
                v = -(((float)LQR_K[j][0] * eq_eff + (float)LQR_K[j][1] * s->yw_d[j]) + (float)LQR_K[j][2] * s->u_kf[j]);
            }
#else
            xn[0] = s->yq_d[j];
            xn[1] = xn[0];
            xn[2] = s->yw_d[j];
            xn[3] = xn[2];
            xn[5] = s->u_kf[j];
            s->e_q[j] = 0;
            v = 0.0f;
            for (unsigned c = 0; c < 6; c++) v -= (float)LQG_K[j][c] * xn[c];
#endif
        }
        memcpy(s->x[j], xn, sizeof xn);
        float up = s->u[j], step = (float)LQG_RATE[j] * (float)LQG_TS, du = v - up;
        if (du > step) du = step;
        else if (du < -step) du = -step;
        float un = up + du, umax = (float)LQG_UMAX[j];
        if (un > umax) un = umax;
        else if (un < -umax) un = -umax;
        if (mode == 0) un = 0.0f;
        if (!isfinite(un)) {
            un = 0;
            memset(s->x[j], 0, sizeof s->x[j]);
        }
        s->u[j] = un;
        s->u_kf[j] = (mode && apply) ? un : 0.0f;
        float target = un / (float)dqstep[j];
        float hyst = (mode == 1 && CTRL_USE_LQR_V2) ? (float)LQR_HYST : (float)LQG_HYST;
        if (fabsf(target - (float)s->hold[j]) > hyst) s->hold[j] = (int32_t)lroundf(target);
        if (mode == 0) s->hold[j] = 0;
        s->yq_d[j] = yq[j];
        s->yw_d[j] = yw[j];
    }
}

static inline void ctrl_step(ctrl_state_t *s, const float yq[6], const float yw[6], const float dqref[6],
                             uint8_t mode, uint8_t apply) {
    ctrl_step_tau_dqstep(s, yq, yw, dqref, NULL, LQG_DQ_STEP, mode, apply);
}
#pragma GCC pop_options
#endif
