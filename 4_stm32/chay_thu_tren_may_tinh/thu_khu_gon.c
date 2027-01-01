/* Chạy thử phần STM32 của LQG (chế độ 4: LQG phần lệch đủ 6 khớp và khử gợn khớp 1, 5; với LQG_PHAN_LECH_BAT 0 là bản C104: Kalman khớp 2, khử gợn khớp 1, 4, 5) ngay trên máy tính, không cần mạch và robot. Mở cửa sổ lệnh tại thư mục 4_stm32:
 *   gcc -Ifirmware_stm32_khu_gon/Core/Inc chay_thu_tren_may_tinh/thu_khu_gon.c firmware_stm32_khu_gon/Core/Src/lqg_rung_khau_v461.c -lm -o chay_thu
 *   chay_thu            (Linux, macOS: ./chay_thu)
 * Giả lập: gợn và ma sát đảo chiều đúng độ lớn đo từ 12 log robot ngày 24/12; driver khớp 1 làm mượt lệnh bằng trung bình trượt 40 ms, các khớp khác trễ 2 ms; encoder lượng tử 1 đếm;
 * thêm một lệch lạ 1,5 xung ở 8 Hz tại khớp 2, 3 (giả định, để thử Kalman). Ma sát đã nằm trong phần LQR của quỹ đạo nên không tính là lệch. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "lqg_rung_khau_v461.h"
#include "lenh17_config.h"
#if LQG_PHAN_LECH_BAT
#include "lqg_phan_lech_v461.h"
#endif
static const int CAP[6] = {2, 4, 5, 4, 4, 1};
static int loi = 0;
#define DUNG(dk, ten) do { int ok_ = (dk); printf("%s  %s\n", ok_ ? "DAT " : "LOI ", ten); loi += !ok_; } while (0)
static double gon(int j, double x)          /* gợn (xung) theo vị trí động cơ (xung) */
{
    const double w = 6.283185307179586;
    if (j == 0) return .461*cos(w*x/40) + .389*sin(w*x/40) - .166*cos(w*x/20) - .154*sin(w*x/20);
    if (j == 3) return -2.931*cos(w*x/80) - 2.348*sin(w*x/80) + .605*cos(w*x/40) - .138*sin(w*x/40);
    if (j == 4) return .275*cos(w*x/40) + .149*sin(w*x/40) - .295*cos(w*x/20) - .117*sin(w*x/20);
    return 0;
}
typedef struct { double du[6]; int u_max[6], buoc_max[6]; int khop_khac, canh; } kq_t;
static double lech_la(int j, double t) { return j == 1 || j == 2 ? 1.5*sin(50.265*t + j) : 0; }
/* 40 s: mỗi khớp đi tới đi lui, tốc độ đổi liên tục trong khoảng gợn rơi vào 2..25 Hz. bat = 0: không bù. hong = 1: encoder khớp 4 hỏng sau 20 s; 2: khớp 2. */
static kq_t chay(int bat, int hong)
{
    static lqgrk_state_t s; static double lich_su[6][8]; kq_t r = {{0}}; double f0 = 0, tb[6] = {0}, tb2[6] = {0}, loc[6][3] = {{0}}; int inj[6] = {0}, cu[6] = {0}, n = 0;
    lqgrk_gon_quen(); lqgrk_reset(&s); lqgrk_bu_gon = lqgrk_hieu_chinh = lqgrk_duong_da_bu = (uint8_t)bat; double z[6] = {0}; double do_[6]; int32_t X0[6] = {0}, goc0[6] = {0};
    for (int j = 0; j < 6; j++) { for (int i = 0; i < 8; i++) lich_su[j][i] = 0; }
    for (int k = 0; k < 40000; k++) {
        const double t = k*1e-3, bien[6] = {260, 900, 900, 900, 330, 0}; float yq[6], yw[6] = {0}, qr[6], tau[6] = {0}; int32_t X[6], h[6]; double phan_du[6];
        for (int j = 0; j < 6; j++) {
            const double p = 7000 + bien[j]*(sin(.9*t + j) + .35*sin(2.3*t)); double dc; X[j] = (int32_t)floor(p + .5);
            if (j == 0) {                                  /* driver làm mượt lệnh 40 ms (đo trên log 30/12); gợn nằm trên góc động cơ thật */
                static double w1[40], wp[40]; if (k == 0) for (int i = 0; i < 40; i++) { w1[i] = X[0]; wp[i] = p; }
                f0 = 0; for (int i = 0; i < 40; i++) f0 += w1[i]/40; w1[k % 40] = X[0] + inj[0];      /* làm mượt lệnh 40 ms */
                double g0 = 0; for (int i = 0; i < 40; i++) g0 += wp[i]/40; wp[k % 40] = p; dc = f0 + gon(0, f0);
                phan_du[0] = dc - g0;
            } else {
                const double lenh = X[j] + inj[j]; dc = k < 2 ? lenh : lich_su[j][(k - 2) & 7]; lich_su[j][k & 7] = lenh; dc += gon(j, dc) + lech_la(j, t);
                const double tr = t - 2e-3; phan_du[j] = dc - (7000 + bien[j]*(sin(.9*tr + j) + .35*sin(2.3*tr)));
            }
            if (j < 5) {                                   /* ma sát đảo chiều (Dahl), như log: động cơ nằm lệch ngược chiều đi; encoder thấy sau trễ của driver */
                static const double B[5] = {1.46, 11.7, .95, 1.3, 1.75}, XS[5] = {2, 16, 2, 2, 2}; static double zc[5][32]; static const int TRE_MS[5] = {18, 3, 3, 3, 3};
                const int d = k ? X[j] - X0[j] : 0, c = d > 0 ? 1 : -1; for (int i = 0; i < abs(d); i++) z[j] += c*sqrt(fmax(0, 1 - c*z[j]))/XS[j];
                if (!k) memset(zc[j], 0, sizeof zc[j]);
                X0[j] = X[j]; zc[j][k & 31] = z[j]; dc -= B[j]*zc[j][(k - TRE_MS[j]) & 31];
            }
            double e = floor(dc) - X[j]; if (hong == 1 && j == 3 && t > 20) e = (k & 1) ? NAN : 1e7;
            if (hong == 2 && j == 1 && t > 20) e = (k/40 & 1) ? 400 : -400;
            do_[j] = e; yq[j] = (float)(e*LQGRK_DQ_STEP[j]); if (!k) goc0[j] = X[j]; qr[j] = (float)((X[j] - goc0[j])*LQGRK_DQ_STEP[j]);   /* như main.c: tính từ lúc bật */
        }
        lqgrk_dat_tham_chieu(&s, qr); lqgrk_dat_vi_tri(X); lqgrk_capnhat(&s, yq, yw, tau, h);
#if LQG_PHAN_LECH_BAT                                  /* như main.c; encoder trên STM32 là số nguyên nên không có NaN: thay bằng số cực lớn */
        if (!k) lqgl_tick = 1000000000u;
        if (bat) for (int j = 0; j < 6; j++) h[j] = lqg_phan_lech((unsigned)j, h[j], inj[j], (int32_t)(do_[j] == do_[j] ? do_[j] : -1e7) - lqgrk_da_bu_san(&s, (unsigned)j), X[j], 4u, (uint32_t)k);
#endif
        for (int j = 0; j < 6; j++) {
            int d = h[j] - inj[j]; if (d > CAP[j]) d = CAP[j]; else if (d < -CAP[j]) d = -CAP[j]; inj[j] += d;
            if (abs(inj[j]) > r.u_max[j]) r.u_max[j] = abs(inj[j]);
            if (abs(inj[j] - cu[j]) > r.buoc_max[j]) r.buoc_max[j] = abs(inj[j] - cu[j]);
            cu[j] = inj[j];
            /* chỉ tính phần 3..20 Hz, dải làm rung tay; nhiễu tròn xung ở tần số cao không kể */
            loc[j][0] += .1181*(phan_du[j] - loc[j][0]); loc[j][1] += .1181*(loc[j][0] - loc[j][1]); loc[j][2] += .0187*(loc[j][1] - loc[j][2]); phan_du[j] = loc[j][1] - loc[j][2];
            if (j == 5 && inj[j]) r.khop_khac = 1;
            if (t > 15) { tb[j] += phan_du[j]; tb2[j] += phan_du[j]*phan_du[j]; }
        }
        if (t > 15) n++;
        lqgrk_du_doan(&s, inj, tau, (uint8_t)bat);
    }
    r.canh = s.da_tat_hc;
#if LQG_PHAN_LECH_BAT
    if (bat) r.canh |= lqgl_da_cat;
#endif
    for (int j = 0; j < 6; j++) r.du[j] = sqrt(tb2[j]/n - tb[j]/n*(tb[j]/n));
    return r;
}
#if LQG_PHAN_LECH_BAT
/* Khớp 1..6 khi động cơ có rung riêng f0 (Hz), tắt dần ze, và lệch chậm 8 xung (khớp 6: 2 xung). tre (ms): trễ thuần, 0 là lấy theo TT.
 * cu = 1: thay bằng luật C103 của khớp 3 (u = -0,5*(lệch + 3 ms*vận tốc lệch), kêu trên robot thật) để biết bài thử có bắt được tiếng kêu không.
 * hf: RMS trên 60 Hz của xung bù (xung), 10 s cuối; cham: lệch chậm còn lại / lúc không bù. */
typedef struct { double hf, cham; int canh; } keu_t;
static keu_t thu_keu(int j, double f0, double ze, double tre, int cu)
{
    static const double TT[6] = {1.05, 2.8, 3.1, 2.4, 1.6, 1.05}; const double w = 6.283185307179586*f0, h = 1e-4, T = tre > 0 ? tre : TT[j] - 2*ze/w*1e3, bien = j == 5 ? 2 : 8;
    double p = 0, pv = 0, g0 = 0, g1 = 0, y1 = 0, y2 = 0, hp1 = 0, hp2 = 0, nl = 0, s1 = 0, s0 = 0, xq = 0, xv = 0; static double lenh[1024]; int inj = 0; unsigned sd = 12345u; keu_t r = {0, 0, 0}; int n = 0;
    for (int i = 0; i < 1024; i++) lenh[i] = 0;
    lqgl_tick = 1000000000u;
    for (int k = 0; k < 30000; k++) {
        const double t = k*1e-3, d = bien*sin(2*t);
        for (int i = 0; i < 10; i++) {                     /* 0,1 ms: đường phát trễ, rồi động cơ cộng hưởng (khớp 1, 6: sau bộ lọc lệnh của driver) */
            lenh[(10*k + i) & 1023] = inj; double u = lenh[(10*k + i - (int)(10*T)) & 1023];
            if (j == 0 || j == 5) { g1 += h*(6400*(u - g0) - 120*g1); g0 += h*g1; u = g0; }
            pv += h*(w*w*(u - p) - 2*ze*w*pv); p += h*pv;
        }
        sd = sd*1103515245u + 12345u; const double nhieu = ((sd >> 16 & 1023) - 511.5)/1023., y = d + p + nhieu; const int e = (int)floor(y + .5); int32_t m = 0;
        if (cu) { const double q = xq + 1e-3*xv, v = e - q; xq = q + .4998914*v; xv += 171.4829*v; static double hc; if (!k) hc = 0; const double a = -.5*(xq + .003*xv); if (fabs(a - hc) > .55) hc = lround(a); m = (int32_t)hc; }
        else for (int i = 0; i <= j; i++) { const int32_t o = lqg_phan_lech((unsigned)i, 0, i == j ? inj : 0, i == j ? e : 0, 7000, 4u, (uint32_t)k); if (i == j) m = o; }
        int b = m - inj; if (b > CAP[j]) b = CAP[j]; else if (b < -CAP[j]) b = -CAP[j]; inj += b;
        const double o = LQGL_CR_B0*inj + hp1; hp1 = -2*LQGL_CR_B0*inj - LQGL_CR_A1*o + hp2; hp2 = LQGL_CR_B0*inj - LQGL_CR_A2*o;
        y1 += .03*(d + p - y1); y2 += .03*(y1 - y2);
        if (k >= 20000) { nl += o*o; s1 += y2*y2; s0 += d*d; n++; }
    }
    r.hf = sqrt(nl/n); r.cham = sqrt(s1/s0); r.canh = !cu && lqgl_da_cat; return r;
}
static void thu_keu_het(void)
{
    keu_t x = {0, 0, 0}; double cu_min = 1e9;
    /* động cơ khớp 3 khi quay nhanh hơn 3 vòng/s, dò cho khớp 4 log LQG ngày 28/12 (rung đo được 10-15 xung RMS, đỉnh khoảng 109 Hz): {f0, tắt dần, trễ ms} */
    static const double NHANH[3][3] = {{125, .25, 1.3}, {140, .15, 1.8}, {115, .25, .8}}; double moi_max = 0;
    for (int i = 0; i < 3; i++) { const double *q = NHANH[i], v = thu_keu(2, q[0], q[1], q[2], 1).hf, m = thu_keu(2, q[0], q[1], q[2], 0).hf; if (v < cu_min) cu_min = v; if (m > moi_max) moi_max = m; }
    printf("khop 3 quay nhanh, LQG: dao dong tren 60 Hz nhieu nhat %.2f xung RMS\n", moi_max); DUNG(moi_max < .35, "Khop 3 quay nhanh: LQG khong keu");
    printf("khop 3, luat C103: xung bu dao dong tren 60 Hz it nhat %.2f xung RMS\n", cu_min); DUNG(cu_min > 1.0, "Bai thu nay bat duoc tieng keu khop 3 cua luat C103");
    for (int j = 0; j < 6; j++) {
        x.hf = x.cham = 0; x.canh = 0;
        for (int f = 85; f <= 135; f += 5) for (int z = 0; z < 2; z++) { const keu_t v = thu_keu(j, f, z ? .3 : .2, 0, 0); if (v.hf > x.hf) x.hf = v.hf; if (v.cham > x.cham) x.cham = v.cham; x.canh |= v.canh; }
        char s[120]; printf("khop %d, LQG, dong co rung rieng 85-135 Hz: dao dong tren 60 Hz nhieu nhat %.2f xung RMS, lech cham con %.0f %%\n", j + 1, x.hf, 100*x.cham);
        snprintf(s, sizeof s, "Khop %d: LQG khong tu dao dong, giam lech cham", j + 1); DUNG(x.hf < (j == 1 ? .6 : .35) && !x.canh && x.cham < (j == 0 || j == 5 ? .95 : .5), s);
    }
}
#endif
int main(void)
{
    const kq_t a = chay(0, 0), b = chay(1, 0), c = chay(1, 1), h = chay(1, 2); const int K[5] = {0, 3, 4, 1, 2}; const double tran[5] = {.55, .25, .75, .75, .75};
    for (int i = 0; i < 5; i++) printf("khop %d: lech dong co 3-20 Hz khong bu %.2f xung, co bu %.2f xung (RMS, sau 15 s hoc)\n", K[i] + 1, a.du[K[i]], b.du[K[i]]);
    printf("xung bu lon nhat: khop 1 %d, khop 2 %d, khop 3 %d, khop 4 %d, khop 5 %d\n", b.u_max[0], b.u_max[1], b.u_max[2], b.u_max[3], b.u_max[4]);
    DUNG(a.u_max[0] + a.u_max[1] + a.u_max[2] + a.u_max[3] + a.u_max[4] + a.u_max[5] == 0, "Che do KHONG: khong phat xung bu nao");
    for (int i = 0; i < 3; i++) { char s[80]; snprintf(s, sizeof s, "Khop %d: khu duoc gon", K[i] + 1); DUNG(b.du[K[i]] < tran[i]*a.du[K[i]], s); }
    DUNG(b.du[1] < tran[3]*a.du[1], "Khop 2: Kalman giam duoc lech la");
    DUNG(b.du[2] < 1.05*a.du[2], "Khop 3: khong them rung");
    DUNG(!b.khop_khac && !b.canh, "Khop 6 khong bi bu gi, canh dao dong khong bao nham");
    DUNG(h.canh && h.u_max[1] <= 120, "Encoder khop 2 nhay loan: canh dao dong tu tat phan Kalman, xung bu bi chan");
    DUNG(b.u_max[0] <= 3 && b.u_max[3] <= 14 && b.u_max[4] <= 3, "Xung bu nho: khop 1, 5 toi da 3; khop 4 toi da 14 (luc dang hoc)");
    DUNG(c.u_max[0] <= 3 && c.u_max[3] <= 14 && c.u_max[4] <= 3, "Encoder khop 4 hong giua chung: xung bu van bi chan, khop khac khong bi keo theo");
#if LQG_PHAN_LECH_BAT
    thu_keu_het();
#endif
    printf(loi ? "CO %d LOI\n" : "TAT CA DAT\n", loi); return loi != 0;
}
