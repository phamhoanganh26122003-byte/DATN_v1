#include <math.h>
#include <stdint.h>
#include <string.h>
#ifdef CTRL_USE_V461
#include "lqg_gains_v461.h"
#include "lqr_gains_v461.h"
#ifndef CTRL_USE_LQR_V2
#define CTRL_USE_LQR_V2 1
#endif
typedef struct {
    float x[6][6], u[6], u_kf[6], yq_d[6], yw_d[6], e_q[6];
    int32_t hold[6];
} ctrl_state_t;
static inline void ctrl_reset(ctrl_state_t *s) { memset(s, 0, sizeof(*s)); }
static inline void ctrl_step_tau_dqstep(
    ctrl_state_t *s, const float yq[6], const float yw[6], const float dqref[6],
    const float tau[6], const double dqstep[6], uint8_t mode, uint8_t apply);
static inline void ctrl_step_tau(
    ctrl_state_t *s, const float yq[6], const float yw[6], const float dqref[6],
    const float tau[6], uint8_t mode, uint8_t apply) {
    ctrl_step_tau_dqstep(s, yq, yw, dqref, tau, LQG_DQ_STEP, mode, apply);
}
#else
#include "ctrl_runtime.h"
#endif

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

API void sim_run_mode(
    int n,
    int mode,
    int apply,
    int quantize,
    int use_tau,
    int has_bt,
    int has_dist,
    int luu_lich_su,
    double ts,
    const double *A,
    const double *Bnew,
    const double *Bold,
    const double *E,
    const double *forcing,
    const double *rel,
    const double *qr,
    const double *vr,
    const double *u_ff,
    const double *v_ff,
    const double *tau_ff,
    const double *dist,
    const uint8_t *pd,
    const double *phase,
    const double *delta,
    const double *dqstep,
    const double *sg,
    const double *qinit,
    /* outputs when luu_lich_su=1 */
    double *out_enc,
    double *out_vel,
    double *out_u,
    int32_t *out_holds,
    double *out_load,
    float *out_xh,
    /* outputs when luu_lich_su=0 */
    double *out_load_pd,
    double *out_ev_pd,
    double *out_eq_sq,
    double *out_eq_max,
    double *out_ev_sq,
    double *out_ev_max,
    double *out_u_sq,
    int64_t *out_extra_steps
) {
    ctrl_state_t s;
    ctrl_reset(&s);

    double x[24] = {0};
    double x_next[24];
    double up[6] = {0};
    double u_tot[6];
    double prev[6], counts0[6], ds[6], inv_ds[6], vel_scale[6];
    for (int j = 0; j < 6; j++) {
        prev[j] = floor(phase[j]);
        counts0[j] = prev[j];
        ds[j] = delta[j] * sg[j];
        inv_ds[j] = 1.0 / ds[j];
        vel_scale[j] = ds[j] / ts;
    }

    int32_t hold_prev[6] = {0};
    int pd_i = 0;

    if (!luu_lich_su) {
        memset(out_eq_sq, 0, 6 * sizeof(double));
        memset(out_eq_max, 0, 6 * sizeof(double));
        memset(out_ev_sq, 0, 6 * sizeof(double));
        memset(out_ev_max, 0, 6 * sizeof(double));
        memset(out_u_sq, 0, 6 * sizeof(double));
        memset(out_extra_steps, 0, 6 * sizeof(int64_t));
    }

    for (int k = 0; k < n; k++) {
        const double *rel_k = rel + k * 6;
        const double *qr_k = qr + k * 6;
        const double *vr_k = vr + k * 6;
        const double *uf = has_bt ? (u_ff + k * 6) : NULL;
        const double *vf = has_bt ? (v_ff + k * 6) : NULL;
        const double *dk = has_dist ? (dist + k * 6) : NULL;

        double yq[6], yw[6];
        for (int j = 0; j < 6; j++) {
            double c = floor((rel_k[j] + x[j]) * inv_ds[j] + phase[j]);
            yq[j] = (c - counts0[j]) * ds[j];
            yw[j] = (c - prev[j]) * vel_scale[j];
            prev[j] = c;
        }

        if (mode != 0) {
            float eq_in[6], ew_in[6], dqr[6], tau_k[6];
            for (int j = 0; j < 6; j++) {
                double ufj = uf ? uf[j] : 0.0;
                double vfj = vf ? vf[j] : 0.0;
                eq_in[j] = (float)((yq[j] - rel_k[j]) - ufj);
                ew_in[j] = (float)((yw[j] - vr_k[j]) - vfj);
                dqr[j] = (float)(vr_k[j] + vfj);
                if (use_tau && tau_ff) tau_k[j] = (float)tau_ff[k * 6 + j];
            }
            ctrl_step_tau(&s, eq_in, ew_in, dqr, (use_tau && tau_ff) ? tau_k : NULL, (uint8_t)mode, (uint8_t)apply);
        }

        for (int j = 0; j < 6; j++) {
            double ufj = uf ? uf[j] : 0.0;
            double dkj = dk ? dk[j] : 0.0;
            double ufb = 0.0;
            if (mode != 0) {
                ufb = quantize ? ((double)s.hold[j] * dqstep[j]) : (double)s.u[j];
            }
            u_tot[j] = ufj + ufb + dkj;
        }

        if (luu_lich_su) {
            for (int j = 0; j < 6; j++) {
                out_enc[k * 6 + j] = yq[j] + qinit[j];
                out_vel[k * 6 + j] = yw[j];
                out_u[k * 6 + j] = (mode != 0) ? (double)s.u[j] : 0.0;
                out_holds[k * 6 + j] = (mode != 0) ? s.hold[j] : 0;
                out_load[k * 6 + j] = qr_k[j] + x[6 + j];
            }
            if (mode != 0) {
                memcpy(out_xh + (size_t)k * 36, s.x, 36 * sizeof(float));
            }
        } else {
            if (mode != 0) {
                for (int j = 0; j < 6; j++) {
                    double uj = (double)s.u[j];
                    out_u_sq[j] += uj * uj;
                    if (k > 0) {
                        int64_t dh = (int64_t)s.hold[j] - (int64_t)hold_prev[j];
                        out_extra_steps[j] += (dh >= 0) ? dh : -dh;
                    }
                    hold_prev[j] = s.hold[j];
                }
            }
            if (pd[k]) {
                for (int j = 0; j < 6; j++) {
                    double ufj = uf ? uf[j] : 0.0;
                    double vfj = vf ? vf[j] : 0.0;
                    double eqk = (rel_k[j] + ufj) - yq[j];
                    double evk = (vr_k[j] + vfj) - yw[j];
                    double aeq = fabs(eqk), aev = fabs(evk);
                    out_load_pd[pd_i * 6 + j] = qr_k[j] + x[6 + j];
                    out_ev_pd[pd_i * 6 + j] = evk;
                    out_eq_sq[j] += eqk * eqk;
                    if (aeq > out_eq_max[j]) out_eq_max[j] = aeq;
                    out_ev_sq[j] += evk * evk;
                    if (aev > out_ev_max[j]) out_ev_max[j] = aev;
                }
                pd_i++;
            }
        }

        const double *fk = forcing + k * 6;
        for (int i = 0; i < 24; i++) {
            const double *Ai = A + i * 24;
            const double *Bi = Bnew + i * 6;
            const double *Boi = Bold + i * 6;
            const double *Ei = E + i * 6;
            double sum = 0.0;
            for (int c = 0; c < 24; c++) sum += Ai[c] * x[c];
            for (int c = 0; c < 6; c++) {
                sum += Bi[c] * u_tot[c] + Boi[c] * up[c] + Ei[c] * fk[c];
            }
            x_next[i] = sum;
        }
        memcpy(x, x_next, 24 * sizeof(double));
        memcpy(up, u_tot, 6 * sizeof(double));
    }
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

API void sim_run_mode_vibuoc(
    int n,
    int mode,
    int apply,
    int quantize,
    int use_tau,
    int has_bt,
    int has_dist,
    int luu_lich_su,
    double ts,
    const double *A,
    const double *Bnew,
    const double *Bold,
    const double *E,
    const double *forcing,
    const double *rel,
    const double *qr,
    const double *vr,
    const double *u_ff,
    const double *v_ff,
    const double *tau_ff,
    const double *dist,
    const uint8_t *pd,
    const double *phase,
    const double *delta,
    const double *dqstep,
    const double *sg,
    const double *qinit,
    /* outputs when luu_lich_su=1 */
    double *out_enc,
    double *out_vel,
    double *out_u,
    int32_t *out_holds,
    double *out_load,
    float *out_xh,
    /* outputs when luu_lich_su=0 */
    double *out_load_pd,
    double *out_ev_pd,
    double *out_eq_sq,
    double *out_eq_max,
    double *out_ev_sq,
    double *out_ev_max,
    double *out_u_sq,
    int64_t *out_extra_steps,
    int64_t *out_u_over_thr
) {
    ctrl_state_t s;
    ctrl_reset(&s);

    double x[24] = {0};
    double x_next[24];
    double up[6] = {0};
    double u_tot[6];
    double prev[6], counts0[6], ds[6], inv_ds[6], vel_scale[6];
    for (int j = 0; j < 6; j++) {
        prev[j] = floor(phase[j]);
        counts0[j] = prev[j];
        ds[j] = delta[j] * sg[j];
        inv_ds[j] = 1.0 / ds[j];
        vel_scale[j] = ds[j] / ts;
    }

    int32_t hold_prev[6] = {0};
    int pd_i = 0;
    const double hyst_mode = (mode == 1 && CTRL_USE_LQR_V2) ? (double)LQR_HYST : (double)LQG_HYST;

    if (!luu_lich_su) {
        memset(out_eq_sq, 0, 6 * sizeof(double));
        memset(out_eq_max, 0, 6 * sizeof(double));
        memset(out_ev_sq, 0, 6 * sizeof(double));
        memset(out_ev_max, 0, 6 * sizeof(double));
        memset(out_u_sq, 0, 6 * sizeof(double));
        memset(out_extra_steps, 0, 6 * sizeof(int64_t));
    }
    if (out_u_over_thr) {
        memset(out_u_over_thr, 0, 6 * sizeof(int64_t));
    }

    for (int k = 0; k < n; k++) {
        const double *rel_k = rel + k * 6;
        const double *qr_k = qr + k * 6;
        const double *vr_k = vr + k * 6;
        const double *uf = has_bt ? (u_ff + k * 6) : NULL;
        const double *vf = has_bt ? (v_ff + k * 6) : NULL;
        const double *dk = has_dist ? (dist + k * 6) : NULL;

        double yq[6], yw[6];
        for (int j = 0; j < 6; j++) {
            double c = floor((rel_k[j] + x[j]) * inv_ds[j] + phase[j]);
            yq[j] = (c - counts0[j]) * ds[j];
            yw[j] = (c - prev[j]) * vel_scale[j];
            prev[j] = c;
        }

        if (mode != 0) {
            float eq_in[6], ew_in[6], dqr[6], tau_k[6];
            for (int j = 0; j < 6; j++) {
                double ufj = uf ? uf[j] : 0.0;
                double vfj = vf ? vf[j] : 0.0;
                eq_in[j] = (float)((yq[j] - rel_k[j]) - ufj);
                ew_in[j] = (float)((yw[j] - vr_k[j]) - vfj);
                dqr[j] = (float)(vr_k[j] + vfj);
                if (use_tau && tau_ff) tau_k[j] = (float)tau_ff[k * 6 + j];
            }
            ctrl_step_tau_dqstep(&s, eq_in, ew_in, dqr, (use_tau && tau_ff) ? tau_k : NULL, dqstep, (uint8_t)mode, (uint8_t)apply);
            if (out_u_over_thr) {
                for (int j = 0; j < 6; j++) {
                    if (fabs((double)s.u[j]) > hyst_mode * dqstep[j]) {
                        out_u_over_thr[j]++;
                    }
                }
            }
        }

        for (int j = 0; j < 6; j++) {
            double ufj = uf ? uf[j] : 0.0;
            double dkj = dk ? dk[j] : 0.0;
            double ufb = 0.0;
            if (mode != 0) {
                ufb = quantize ? ((double)s.hold[j] * dqstep[j]) : (double)s.u[j];
            }
            u_tot[j] = ufj + ufb + dkj;
        }

        if (luu_lich_su) {
            for (int j = 0; j < 6; j++) {
                out_enc[k * 6 + j] = yq[j] + qinit[j];
                out_vel[k * 6 + j] = yw[j];
                out_u[k * 6 + j] = (mode != 0) ? (double)s.u[j] : 0.0;
                out_holds[k * 6 + j] = (mode != 0) ? s.hold[j] : 0;
                out_load[k * 6 + j] = qr_k[j] + x[6 + j];
            }
            if (mode != 0) {
                memcpy(out_xh + (size_t)k * 36, s.x, 36 * sizeof(float));
            }
        } else {
            if (mode != 0) {
                for (int j = 0; j < 6; j++) {
                    double uj = (double)s.u[j];
                    out_u_sq[j] += uj * uj;
                    if (k > 0) {
                        int64_t dh = (int64_t)s.hold[j] - (int64_t)hold_prev[j];
                        out_extra_steps[j] += (dh >= 0) ? dh : -dh;
                    }
                    hold_prev[j] = s.hold[j];
                }
            }
            if (pd[k]) {
                for (int j = 0; j < 6; j++) {
                    double ufj = uf ? uf[j] : 0.0;
                    double vfj = vf ? vf[j] : 0.0;
                    double eqk = (rel_k[j] + ufj) - yq[j];
                    double evk = (vr_k[j] + vfj) - yw[j];
                    double aeq = fabs(eqk), aev = fabs(evk);
                    out_load_pd[pd_i * 6 + j] = qr_k[j] + x[6 + j];
                    out_ev_pd[pd_i * 6 + j] = evk;
                    out_eq_sq[j] += eqk * eqk;
                    if (aeq > out_eq_max[j]) out_eq_max[j] = aeq;
                    out_ev_sq[j] += evk * evk;
                    if (aev > out_ev_max[j]) out_ev_max[j] = aev;
                }
                pd_i++;
            }
        }

        const double *fk = forcing + k * 6;
        for (int i = 0; i < 24; i++) {
            const double *Ai = A + i * 24;
            const double *Bi = Bnew + i * 6;
            const double *Boi = Bold + i * 6;
            const double *Ei = E + i * 6;
            double sum = 0.0;
            for (int c = 0; c < 24; c++) sum += Ai[c] * x[c];
            for (int c = 0; c < 6; c++) {
                sum += Bi[c] * u_tot[c] + Boi[c] * up[c] + Ei[c] * fk[c];
            }
            x_next[i] = sum;
        }
        memcpy(x, x_next, 24 * sizeof(double));
        memcpy(up, u_tot, 6 * sizeof(double));
    }
}
