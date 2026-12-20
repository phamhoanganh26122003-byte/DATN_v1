/* Kiem tren host cho firmware v462 che do 3 (LQG ghep). 20/12/2026 Claude.
 * gcc -O2 -Wall -Wextra -I../Core/Inc -I../../firmware_v461_lqg/Core/Inc test_lqg_ghep_host.c ../Core/Src/lqg_ghep_v461.c -lm -o t  (20/12: 14 kiem tra, 0 loi tren host Linux) */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include "ctrl_runtime_v461.h"
#include "lqg_ghep_v461.h"
static int fails = 0, checks = 0;
#define CHECK(c, msg) do { checks++; if(!(c)) { fails++; if(fails < 20) printf("FAIL: %s (dong %d)\n", msg, __LINE__); } } while(0)
static unsigned rs = 12345u;
static int rnd(int a) { rs = rs * 1103515245u + 12345u; return (int)((rs >> 16) % (unsigned)(2 * a + 1)) - a; }

int main(void) {
    /* 1. Lenh doi che do 0x30 */
    ctrl_state_t cs; uint8_t md = 9, ap = 9;
    CHECK(ctrl_mode_request(&cs, &md, &ap, 3, 0, 0) == 0 && md == 3 && ap == 0, "mode 3 quan sat duoc nhan");
    CHECK(ctrl_mode_request(&cs, &md, &ap, 3, 1, 0) == 0 && md == 3 && ap == 1, "mode 3 apply=1 duoc nhan (anh A van khong ap)");
    CHECK(ctrl_mode_request(&cs, &md, &ap, 4, 0, 0) == 1, "mode 4 bi tu choi");
    CHECK(ctrl_mode_request(&cs, &md, &ap, 3, 2, 0) == 1, "enable 2 bi tu choi");
    CHECK(ctrl_mode_request(&cs, &md, &ap, 3, 1, 1) == 2, "dang chay quy dao: tu choi doi che do");
    CHECK(ctrl_mode_request(&cs, &md, &ap, 0, 1, 0) == 0 && ap == 0, "mode 0 khong bao gio apply");

    /* 2. Dau vao 0 -> dau ra 0 */
    lqg_ghep_state_t s; lqg_ghep_reset(&s);
    float z[6] = {0}, tau[6] = {0}; int32_t h[6], inj[6] = {0};
    for (int k = 0; k < 5000; k++) lqg_ghep_step(&s, z, tau, inj, 0, h);
    int allz = 1; for (int i = 0; i < 6; i++) if (h[i] != 0 || s.u[i] != 0.f) allz = 0;
    for (int r = 0; r < LQGG_NX; r++) if (s.xh[r] != 0.f) allz = 0;
    CHECK(allz, "dau vao 0 giu trang thai 0");

    /* 3. Anh A (apply=0): nhieu luong tu encoder +-2 dem trong 120 s, uoc luong phai bi chan, gioi han u, toc do u */
    double xmax = 0, xmax1 = 0, xmax2 = 0; int bad_rate = 0, bad_umax = 0, nanv = 0, bad_hold = 0, khop6 = 0;
    lqg_ghep_reset(&s);
    for (int k = 0; k < 120000; k++) {
        float yq[6], up[6];
        for (int i = 0; i < 6; i++) yq[i] = (float)rnd(2) * LQGG_DQ_STEP[i] + 3e-4f * sinf(2.f * 3.14159f * 10.f * k * 1e-3f) * (i < 3);
        for (int i = 0; i < 6; i++) up[i] = s.u[i];
        for (int i = 0; i < 6; i++) tau[i] = 0.5f * sinf(k * 1e-3f * (1.f + i));
        lqg_ghep_step(&s, yq, tau, inj, 0, h);
        for (int i = 0; i < 6; i++) {
            if (!isfinite(s.u[i])) nanv++;
            if (fabsf(s.u[i] - up[i]) > LQGG_RATE[i] * LQGG_TS * 1.0001f + 1e-9f) bad_rate++;
            if (fabsf(s.u[i]) > LQGG_UMAX[i] * 1.0001f) bad_umax++;
            if (abs(h[i]) > (int)lroundf(LQGG_UMAX[i] / LQGG_DQ_STEP[i]) + 2) bad_hold++;
            if (LQGG_KHOP_TAT[i] && (s.u[i] != 0.f || h[i] != 0)) khop6++;
        }
        for (int r = 0; r < LQGG_NX; r++) { double a = fabs(s.xh[r]); if (!isfinite(s.xh[r])) nanv++; if (a > xmax) xmax = a; if (k < 60000) { if (a > xmax1) xmax1 = a; } else if (a > xmax2) xmax2 = a; }
    }
    printf("max|xh| 0-60 s = %.3e, 60-120 s = %.3e\n", xmax1, xmax2);
    CHECK(nanv == 0, "khong NaN/Inf");
    CHECK(xmax < 100.0 && xmax2 < 3.0 * xmax1 + 1.0, "uoc luong bi chan, khong tang dan (|eig| bo quan sat max 0.886)");
    CHECK(bad_rate == 0, "toc do doi u <= RATE*TS");
    CHECK(bad_umax == 0, "|u| <= UMAX");
    CHECK(bad_hold == 0, "|hold| <= UMAX/DQ_STEP");
    CHECK(khop6 == 0, "khop tat (J6) khong bu");

    /* 4. Buoc lon tren encoder (vd. va cham): u bao hoa dung gioi han, khong dao dong vo han */
    lqg_ghep_reset(&s);
    for (int k = 0; k < 20000; k++) { float yq[6]; for (int i = 0; i < 6; i++) yq[i] = (k > 100 ? 0.05f : 0.f); lqg_ghep_step(&s, yq, z, inj, 0, h); }
    int ok = 1; for (int i = 0; i < 6; i++) if (!isfinite(s.u[i]) || fabsf(s.u[i]) > LQGG_UMAX[i] * 1.0001f) ok = 0;
    CHECK(ok, "buoc 0.05 rad: u huu han va trong gioi han");

    /* 5. Uoc so phep tinh moi chu ky 1 kHz */
    int mac = LQGG_NX * 6 + 6 * LQGG_NX + 24 * (LQGG_NX + 12) + 6 * 12;
    printf("~%d phep nhan-cong/chu ky (~%.1f us neu 1 MAC = 2 chu ky @550 MHz, gioi han 100 us)\n", mac, mac * 2.0 / 550.0);
    printf("%d kiem tra, %d loi\n", checks, fails);
    return fails ? 1 : 0;
}
