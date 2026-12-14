#include <math.h>
#include <stdint.h>
#include <string.h>
#include "ctrl_runtime.h"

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
