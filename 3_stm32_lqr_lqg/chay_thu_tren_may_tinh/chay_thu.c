/* Chạy thử bộ LQR/LQG ngay trên máy tính, không cần mạch và robot. Mở cửa sổ lệnh tại thư mục 3_stm32_lqr_lqg:
 *   gcc -ICore/Inc chay_thu_tren_may_tinh/chay_thu.c Core/Src/lqr_lqg_ghep.c Core/Src/lqg_rung_khau_v461.c -lm -o chay_thu
 *   chay_thu            (Linux, macOS: ./chay_thu)
 * Giả lập: driver bám lệnh với độ trễ thật (K1 18, K2–K5 3, K6 19 ms), encoder lượng tử 1 đếm, bộ phát xung trễ 1 ms. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "lqr_lqg_ghep.h"
static const int TRE[6] = {18, 3, 3, 3, 3, 19}, CAP[6] = {2, 4, 5, 4, 4, 1};
static int loi = 0;
#define DUNG(dk, ten) do { int ok_ = (dk); printf("%s  %s\n", ok_ ? "DAT " : "LOI ", ten); loi += !ok_; } while (0)
static double s_curve(double t, double T) { double x = t < 0 ? 0 : (t > T ? 1 : t / T); return x*x*x*(10 - 15*x + 6*x*x); }
static void chay(int enc_on, int enc_hong, double *u_max, double *u_cuoi, double *v_max)
{
    static double h[64][6]; double acc[6] = {0}, tr_cu[6] = {0}; const double D[6] = {500, 3000, 4000, 900, 700, 20};
    const double DQ[6] = {8.726646e-5, 2.243995e-5, 1.570796e-5, 4.759989e-5, 7.479983e-5, 1.570796e-3};
    *u_max = *u_cuoi = *v_max = 0; ghep_reset();
    for (int k = 0; k < 2000; k++) {
        const double T = 1.0, t = k * 1e-3; int32_t nom[6], cons[6]; int64_t e[6], q[6]; float v[6], a[6];
        for (int i = 0; i < 6; i++) {
            const double p = D[i]*s_curve(t, T), p1 = D[i]*s_curve(t + 1e-3, T), p0 = D[i]*s_curve(t - 1e-3, T);
            nom[i] = (int32_t)lround(p); v[i] = (float)((p1 - p0)*500*DQ[i]); a[i] = (float)((p1 - 2*p + p0)*1e6*DQ[i]);
            cons[i] = (int32_t)lround(acc[i]); h[k & 63][i] = p + acc[i];
            e[i] = (int64_t)floor(k >= TRE[i] ? h[(k - TRE[i]) & 63][i] : 0.0);
            if (enc_hong && i == 1 && k > 300) e[i] += 50 * (k - 300);          /* nhieu mot chieu tren K2 */
        }
        ghep_step_1khz(nom, e, cons, v, a, k < 1000, 1, (uint8_t)enc_on, 1, q);
        for (int i = 0; i < 6; i++) {
            const double d = (double)q[i]*400.0/70368744177664.0; acc[i] += tr_cu[i]; tr_cu[i] = d;
            if (fabs(d) > CAP[i] + 1e-3) *v_max = 99; if (fabs(acc[i]) > *u_max) *u_max = fabs(acc[i]);
        }
    }
    for (int i = 0; i < 6; i++) if (fabs(acc[i]) > *u_cuoi) *u_cuoi = fabs(acc[i]);
}
int main(void)
{
    double u, c, v; ghep_diag_t d;
    chay(0, 0, &u, &c, &v); printf("LQR: u max %.1f buoc\n", u); DUNG(u > 1 && u < 160, "LQR co bu, trong gioi han"); DUNG(c < 0.6, "LQR: het quy dao u ve 0"); DUNG(v == 0, "LQR: toc do bu <= gioi han");
    chay(1, 0, &u, &c, &v); printf("LQG: u max %.1f buoc\n", u); DUNG(u > 1 && u < 160, "LQG co bu, trong gioi han"); DUNG(c < 0.6, "LQG: het quy dao u ve 0"); DUNG(v == 0, "LQG: toc do bu <= gioi han");
    chay(1, 1, &u, &c, &v); ghep_get_diag(&d); DUNG((d.ngat & 2) != 0 && c < 0.6 && u < 160, "LQG mat encoder K2: tu bo phan encoder, van bu nhu LQR");
    printf(loi ? "CO %d LOI\n" : "TAT CA DAT\n", loi); return loi != 0;
}
