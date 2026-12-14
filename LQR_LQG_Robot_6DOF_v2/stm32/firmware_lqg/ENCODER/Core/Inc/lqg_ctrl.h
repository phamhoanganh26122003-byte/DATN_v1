/* lqg_ctrl.h - LQG 1 kHz cho 6 khop, chi dung encoder dong co (goc + van toc hieu so dem).
 * Thuat toan GIONG HET controller/Kalman_1kHz.m + LQR_1kHz.m (ban mo phong matlab_lqg_v2):
 *   x[k] = A ( x[k-1] + L ( y[k-1] - C x[k-1] ) ) + B u[k-1]      (do do tre cam bien 1 chu ky)
 *   v    = -K x[k];  u[k] = sat_umax( u[k-1] + sat_rate( v - u[k-1] ) )
 *   giu xung: hold = round(u/dq_step) chi khi |u/dq_step - hold| > LQG_HYST
 *   bu theo chieu (LQG_FF_ON): u_ff = LQG_FF*tanh(dq_ref/LQG_FF_EPS); LQR quanh quy dao da dich u_ff:
 *   v = -K (x - xs) + u_ff, xs = [u_ff u_ff 0 0 0 u_ff] (giong LQR_1kHz.m mode 2)
 * y = [goc encoder - goc dat ; van toc encoder - van toc dat] (rad, rad/s quy ve khop).
 * Header-only de chi can bien dich main.c (khong sua makefile CubeIDE).
 * He so trong lqg_gains.h do MATLAB sinh ra (stm32/xuat_lqg_stm32_v2.m) - KHONG sua tay. */
#ifndef LQG_CTRL_H
#define LQG_CTRL_H
#include <stdint.h>
#include <string.h>
#include <math.h>
#include "lqg_gains.h"
#ifndef LQG_FF_ON   /* lqg_gains.h cu chua co bu theo chieu: tat */
#define LQG_FF_ON 0
#define LQG_FF_EPS 0.002
static const double LQG_FF[6] = {0, 0, 0, 0, 0, 0};
#endif

typedef struct {
    double x[LQG_AXES][6];     /* uoc luong Kalman (tuong doi so voi quy dao dat) */
    double u[LQG_AXES];        /* lenh bu LQR da tinh (rad khop) */
    double u_kf[LQG_AXES];     /* u dua vao Kalman: = u khi ap dung, = 0 khi chi quan sat */
    double yq_d[LQG_AXES];     /* do tre 1 chu ky: goc do - goc dat */
    double yw_d[LQG_AXES];     /* do tre 1 chu ky: van toc do - van toc dat */
    double e_q[LQG_AXES];      /* innovation goc (sau Kalman) */
    int32_t hold[LQG_AXES];    /* so xung bu dang giu */
} lqg_state_t;

static inline void lqg_reset(lqg_state_t *s) { memset(s, 0, sizeof *s); }

/* Mot buoc 1 kHz. yq, yw: do luong HIEN TAI (se duoc dung o buoc sau, dung tre nhu mo phong).
 * apply != 0: u duoc dua vao Kalman (vong kin); apply == 0: chi quan sat. */
static inline void lqg_step(lqg_state_t *s, const double yq[LQG_AXES], const double yw[LQG_AXES], const double dqref[LQG_AXES], int apply)
{
    for (unsigned j = 0; j < LQG_AXES; j++) {
        double *x = s->x[j];
        const double e0 = s->yq_d[j] - (LQG_C[j][0][0]*x[0] + LQG_C[j][0][1]*x[1] + LQG_C[j][0][2]*x[2] +
                                        LQG_C[j][0][3]*x[3] + LQG_C[j][0][4]*x[4] + LQG_C[j][0][5]*x[5]);
        const double e1 = s->yw_d[j] - (LQG_C[j][1][0]*x[0] + LQG_C[j][1][1]*x[1] + LQG_C[j][1][2]*x[2] +
                                        LQG_C[j][1][3]*x[3] + LQG_C[j][1][4]*x[4] + LQG_C[j][1][5]*x[5]);
        double xp[6], xn[6];
        for (unsigned r = 0; r < 6; r++) xp[r] = x[r] + LQG_L[j][r][0]*e0 + LQG_L[j][r][1]*e1;
        for (unsigned r = 0; r < 6; r++) {
            double acc = LQG_B[j][r] * s->u_kf[j];
            for (unsigned c = 0; c < 6; c++) acc += LQG_A[j][r][c] * xp[c];
            xn[r] = acc;
        }
        for (unsigned r = 0; r < 6; r++) x[r] = xn[r];
        s->e_q[j] = e0;
        /* LQR + gioi han toc do doi lenh + gioi han bien do */
        const double uff = LQG_FF_ON ? LQG_FF[j] * tanh(dqref[j] / LQG_FF_EPS) : 0.0;
        const double xs[6] = {uff, uff, 0.0, 0.0, 0.0, uff};
        double v = uff;
        for (unsigned c = 0; c < 6; c++) v -= LQG_K[j][c] * (x[c] - xs[c]);
        const double up = s->u[j], step = LQG_RATE[j] * LQG_TS;
        double du = v - up;
        if (du > step) du = step; else if (du < -step) du = -step;
        double un = up + du;
        if (un > LQG_UMAX[j]) un = LQG_UMAX[j]; else if (un < -LQG_UMAX[j]) un = -LQG_UMAX[j];
        s->u[j] = un;
        s->u_kf[j] = apply ? un : 0.0;
        /* giu xung co tre (hysteresis) de khong phat xung thua */
        const double target = un / LQG_DQ_STEP[j];
        if (fabs(target - (double)s->hold[j]) > LQG_HYST) s->hold[j] = (int32_t)lround(target);
        s->yq_d[j] = yq[j];
        s->yw_d[j] = yw[j];
    }
}
#endif
