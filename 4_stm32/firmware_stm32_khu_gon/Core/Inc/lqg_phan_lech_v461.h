/* lqg_phan_lech_v461.h - C116: LQG trên phần lệch động cơ, đủ 6 khớp, chạy trong STM32 mỗi 1 ms (chế độ 4: lịch đã cộng sẵn u của tool).
 *
 * Từng khớp, đơn vị xung động cơ:
 *     y(k) = d(k) + g(k) + n(k) + [đáp ứng của u] + nhiễu đọc       y = encoder - vị trí driver đáng lẽ tới (không kể phần bù)
 *     d: lệch chậm (ma sát, võng tải), v: tốc độ của nó              d+ = d + v,  v+ = a v
 *     g: gợn bước động cơ theo vị trí trục (khớp có cờ gon)      g = tổng a_h cos hp + b_h sin hp, p = 2 pi vị trí / 80
 *        gon = 1: chu kỳ 80 và 40 xung (C105..C109);             gon = 2: thêm chu kỳ 20 xung và bỏ dần từng chu kỳ theo tốc độ (C110 .. C116)
 *     n: rung riêng của động cơ quanh 110 Hz                         ước lượng riêng để KHÔNG đưa vào u
 *
 * Hai kiểu driver:
 *     tre  (khớp 2..5)  xung bù tới encoder sau T ms, không méo
 *     loc  (khớp 1, 6)  driver lọc lệnh bậc hai 80 rad/s, tắt dần 0,75: chậm khoảng 19 ms. Độ chậm này là bình thường, tool đã phát sớm để bù,
 *                       nên phải trừ ra khỏi y; không trừ thì LQG tưởng là lỗi và làm sai quỹ đạo.
 *
 *     Kalman:  x^ += K_f (y - C x^ - đáp ứng u)
 *     LQR:     u(k) = u(k-1) - K [d^, v^, trạng thái driver, u cũ]   làm nhỏ tổng Q (d + đáp ứng u)^2 + R (u(k) - u(k-1))^2
 *
 * Khớp 1 (từ C115): u qua bộ chặn dải LQGL_CHAN1 rồi mới phát. Cả cánh tay lắc quanh trục đế 3,5..6 Hz (tầm với càng xa càng chậm) và giật lại động cơ;
 * C114 tăng độ lợi mà không tính chỗ này nên vòng kín tự lắc 4,4 Hz, ±18 xung (log 31/12 13:03). Thêm canh lắc: xung bù khớp 1 dao động quanh 4,4 Hz quá
 * LQGL_LAC_MAX liền 0,3 s thì tự ngắt LQG của khớp đó tới bài sau.
 *
 * K của n^ bằng 0 nên bộ điều khiển không đuổi theo rung 110 Hz, chỗ đã làm khớp 3 tự dao động (C103: đuổi theo với độ lợi 0,5).
 * K, K_f, W, V, R do tool tính (tich_hop/d_lqr_lqg/lqg_phan_lech.py), nằm ở lqg_phan_lech_he_so.h. */
#ifndef LQG_PHAN_LECH_V461_H
#define LQG_PHAN_LECH_V461_H
#include <math.h>
#include <stdint.h>
#include "lqg_phan_lech_he_so.h"

/* canh lắc khớp 1: lọc dải 4,4 Hz (Q = 1), trung bình bình phương 0,3 s. 25 lần chạy tốt cao nhất 1,0 (C105..C111) và 2,35 (C113); lần tự lắc lên 15 */
#define LQGL_LAC_B0 0.01363282f
#define LQGL_LAC_A1 (-1.97198052f)
#define LQGL_LAC_A2 0.97273435f
#define LQGL_LAC_LOC 0.00333333f
#define LQGL_LAC_MAX 3.0f              /* xung RMS */
#define LQGL_LAC_CHO 300u              /* ms */

#define LQGL_NX 9                     /* d, 6 hệ số gợn (cos, sin của chu kỳ 80, 40, 20 xung), n, n' */
#define LQGL_N1 7                     /* chỗ của n */
typedef struct {
    float x[LQGL_NX];                 /* x^ */
    float vd;                         /* v^: tốc độ của lệch chậm, xung mỗi ms */
    float lx[2], lu[2];               /* driver lọc lệnh: (đang ở - lệnh, tốc độ) theo đường lệnh; (vị trí, tốc độ) theo u của LQG */
    int32_t X0;                       /* vị trí lệnh nhịp trước */
    float u[LQGL_NHO];                /* u[i]: xung bù của riêng LQG thật sự đã phát ở i + 1 nhịp trước (cho Kalman) */
    float uo[LQGL_NHO];               /* uo[i]: u_d chưa làm tròn ở i + 1 nhịp trước (cho LQR) */
    int32_t cu[LQGL_NHO];             /* các vị trí lệnh gần nhất */
    float g;                          /* gợn ước lượng tại vị trí trục hiện tại */
    float nl, hp1, hp2, tran, buoc;   /* canh xung bù dao động trên 60 Hz */
    int32_t h, vao;                   /* xung LQG đang giữ; phần bù khác của nhịp trước */
    float cx1, cx2;                   /* bộ chặn dải khớp 1 */
    float lz1, lz2, lac;              /* canh lắc khớp 1 */
    uint16_t dem, dem_lac;
    uint8_t dau;
} lqgl_khop_t;

static lqgl_khop_t lqgl[6];
static float lqgl_P6[6][LQGL_NX][LQGL_NX]; /* hiệp phương sai của Kalman, riêng từng khớp có gợn */
static uint32_t lqgl_tick;
static volatile uint8_t lqgl_da_cat;  /* bit j: khớp j + 1 đã tự ngắt LQG vì xung bù dao động nhanh */

static inline float lqgl_kep(float x, float g) { return x > g ? g : (x < -g ? -g : (x == x ? x : 0.0f)); }

/* cos, sin của vị trí trục ở ba chu kỳ 80, 40, 20 xung; so = 1: chỉ hai chu kỳ đầu */
static inline void lqgl_cs(float vi_tri, uint8_t so, float *o)
{
    const float p = LQGL_2PI_80 * vi_tri, c = cosf(p), s = sinf(p), c2 = c * c - s * s, s2 = 2.0f * c * s;
    o[0] = c; o[1] = s; o[2] = c2; o[3] = s2;
    o[4] = so > 1u ? c2 * c2 - s2 * s2 : 0.0f; o[5] = so > 1u ? 2.0f * c2 * s2 : 0.0f;
}

/* Kalman có gợn: C đổi theo vị trí trục nên K_f tính lại mỗi nhịp từ P */
static inline void lqgl_kalman_gon(unsigned j, lqgl_khop_t *k, const lqgl_hs_t *c, float yu, float vi_tri, uint8_t hoc)
{
    float (*P)[LQGL_NX] = lqgl_P6[j], C[LQGL_NX], Pc[LQGL_NX], nu = yu, S = c->vv;
    C[0] = 1.0f; C[LQGL_N1] = 1.0f; C[LQGL_N1 + 1] = 0.0f;
    lqgl_cs(fmodf(vi_tri, 80.0f), c->gon, C + 1);
    for (int i = 0; i < LQGL_NX; i++) nu -= C[i] * k->x[i];
    float C0[LQGL_N1];
    for (int i = 1; i < LQGL_N1; i++) { C0[i] = C[i]; if (!hoc) C[i] = 0.0f; }
    for (int i = 0; i < LQGL_NX; i++) {
        float s = 0.0f;
        for (int l = 0; l <= LQGL_N1; l++) s += P[i][l] * C[l];
        Pc[i] = s;
    }
    for (int i = 0; i <= LQGL_N1; i++) S += C[i] * Pc[i];
    for (int i = 0; i < LQGL_NX; i++) k->x[i] += Pc[i] / S * nu;
    k->g = 0.0f;
    for (int i = 1; i < LQGL_N1; i++) k->g += C0[i] * k->x[i];
    for (int i = 0; i < LQGL_NX; i++)
        for (int l = 0; l <= i; l++) P[i][l] = P[l][i] = P[i][l] - Pc[i] * Pc[l] / S;
    /* P <- A P A' + W; A chỉ khác 1 ở hai trạng thái n, n' */
    const int n = LQGL_N1, m = LQGL_N1 + 1;
    for (int l = 0; l < n; l++) {
        const float a = P[n][l], b = P[m][l];
        P[n][l] = P[l][n] = LQGL_AN[0] * a + LQGL_AN[1] * b;
        P[m][l] = P[l][m] = LQGL_AN[2] * a + LQGL_AN[3] * b;
    }
    const float r = P[n][n], s = P[m][n], t = P[m][m];
    P[n][n] = LQGL_AN[0] * LQGL_AN[0] * r + 2.0f * LQGL_AN[0] * LQGL_AN[1] * s + LQGL_AN[1] * LQGL_AN[1] * t;
    P[m][n] = P[n][m] = LQGL_AN[0] * LQGL_AN[2] * r + (LQGL_AN[0] * LQGL_AN[3] + LQGL_AN[1] * LQGL_AN[2]) * s + LQGL_AN[1] * LQGL_AN[3] * t;
    P[m][m] = LQGL_AN[2] * LQGL_AN[2] * r + 2.0f * LQGL_AN[2] * LQGL_AN[3] * s + LQGL_AN[3] * LQGL_AN[3] * t + c->w2[2];
    P[0][0] += c->w2[0];
    for (int i = 1; i < n; i++) {
        P[i][i] += c->w2[1];
        if (P[i][i] > 4.0f) P[i][i] = 4.0f;
    }
}

/* gon = 2: chu kỳ 80, 40, 20 xung thôi bù khi khớp quay tới 3,2; 1,7; 0,9 xung mỗi ms, tức gợn tới khoảng 40 Hz: trên đó driver đáp ứng không đúng nhịp nữa, bù chỉ thêm rung */
static const float LQGL_GON_HET[3] = {3.2f, 1.7f, 0.9f}, LQGL_GON_DOC[3] = {1.6f, 2.5f, 5.0f};
/* gợn cần bù ở vị trí vi_tri; bỏ dần khi khớp quay nhanh (av: xung mỗi ms) */
static inline float lqgl_bu_gon(const lqgl_khop_t *k, uint8_t so, float vi_tri, float av)
{
    float C[6], g = 0.0f;
    lqgl_cs(vi_tri, so, C);
    for (unsigned h = 0; h < 3u; h++) {
        const unsigned q = so > 1u ? h : 0u;
        float m = (LQGL_GON_HET[q] - av) * LQGL_GON_DOC[q];
        m = m > 1.0f ? 1.0f : (m < 0.0f ? 0.0f : m);
        g += m * (k->x[1 + 2 * h] * C[2 * h] + k->x[2 + 2 * h] * C[2 * h + 1]);
    }
    return lqgl_kep(g, 8.0f);
}

/* Gọi mỗi 1 ms cho từng khớp j = 0..5, đúng thứ tự, ngay trước khi xung bù được đưa vào bộ phát.
 * vao: xung bù firmware định đưa vào; yc: tổng xung bù đã yêu cầu tới nhịp trước; e: encoder - xung lệnh, lệnh không kể phần bù (xung);
 * X: vị trí lệnh không kể phần bù (xung). Trả tổng xung bù mới. */
static inline int32_t lqg_phan_lech(unsigned j, int32_t vao, int32_t yc, int32_t e, int32_t X, uint8_t che_do, uint32_t tick)
{
    lqgl_khop_t *k = &lqgl[j];
    const lqgl_hs_t *c = &LQGL_HS[j];
    if (j == 0u) {
        if (tick < lqgl_tick || tick - lqgl_tick > 50u) { /* bài mới: bắt đầu lại */
            for (unsigned i = 0u; i < 6u; i++) lqgl[i] = (lqgl_khop_t){0};
            for (int q = 0; q < 6; q++)
                for (int i = 0; i < LQGL_NX; i++)
                    for (int l = 0; l < LQGL_NX; l++) lqgl_P6[q][i][l] = i != l ? 0.0f : (i == 0 ? 1.0f : (i < LQGL_N1 ? 4.0f : 0.1f));
            lqgl_da_cat = 0u;
        }
        lqgl_tick = tick;
    }
    if (che_do != 4u) return vao;
    if (!c->giu_vao) vao = 0; /* bỏ luật cũ của khớp này */
    if (!c->bat) return vao;

    const float ye = (float)(e > 20000 ? 20000 : (e < -20000 ? -20000 : e));
    if (!k->dau) {
        k->dau = 1u;
        k->x[0] = ye;
        k->vao = vao;
        k->X0 = X;
        for (unsigned i = 0u; i < LQGL_NHO; i++) k->cu[i] = X;
        return vao;
    }
    for (unsigned i = LQGL_NHO - 1u; i > 0u; i--) k->cu[i] = k->cu[i - 1u];
    k->cu[0] = X;
    float y;
    if (c->loc) { /* driver lọc lệnh: đi tiếp 1 ms theo lệnh nhịp này */
        const float a = k->lx[0] - (float)(X - k->X0), b = k->lx[1];
        k->lx[0] = LQGL_FL[0] * a + LQGL_FL[1] * b;
        k->lx[1] = LQGL_FL[2] * a + LQGL_FL[3] * b;
        y = ye - k->lx[0];
    } else {
        y = ye + (float)(X - k->cu[c->dc]) * (1.0f - c->dl) + (float)(X - k->cu[c->dc + 1u]) * c->dl;
    }
    k->X0 = X;
    const float v = 0.25f * (float)(X - k->cu[4]), av = v < 0.0f ? -v : v; /* xung mỗi ms */
    /* u thật sự đã phát của riêng LQG = tổng đã yêu cầu trừ phần bù khác */
    for (unsigned i = LQGL_NHO - 1u; i > 0u; i--) k->u[i] = k->u[i - 1u];
    k->u[0] = (float)(yc - k->vao);
    k->vao = vao;
    float uT;
    if (c->loc) {
        const float a = k->lu[0] - k->u[0], b = k->lu[1];
        k->lu[0] = k->u[0] + LQGL_FL[0] * a + LQGL_FL[1] * b;
        k->lu[1] = LQGL_FL[2] * a + LQGL_FL[3] * b;
        uT = k->lu[0];
    } else {
        uT = k->u[c->tre - 1u] * (1.0f - c->le) + k->u[c->tre] * c->le;
    }

    /* Kalman */
    if (c->gon) {
        lqgl_kalman_gon(j, k, c, y - uT, (float)(X % 80) + ye, (uint8_t)(av > 0.03f && av < 3.2f));
    } else {
        const float nu = y - uT - k->x[0] - k->x[LQGL_N1];
        k->x[0] += c->kf[0] * nu;
        k->vd += c->kf[1] * nu;
        k->x[LQGL_N1] += c->kf[2] * nu;
        k->x[LQGL_N1 + 1] += c->kf[3] * nu;
    }

    /* LQR cho d, vào là mức đổi u mỗi nhịp */
    float du = -c->kd * k->x[0] - c->kv * k->vd;
    if (c->loc) du -= c->ku[0] * k->uo[0] + c->kp[0] * k->lu[0] + c->kp[1] * k->lu[1];
    else for (unsigned i = 0u; i <= c->tre; i++) du -= c->ku[i] * k->uo[i];
    const float ud = lqgl_kep(k->uo[0] + lqgl_kep(du, c->v_max), c->u_max);
    for (unsigned i = LQGL_NHO - 1u; i > 0u; i--) k->uo[i] = k->uo[i - 1u];
    k->uo[0] = ud;
    float ut = ud;
    if (j == 0u) { /* chặn dải cánh tay lắc */
        ut = LQGL_CHAN1[0] * ud + k->cx1;
        k->cx1 = LQGL_CHAN1[1] * ud - LQGL_CHAN1[3] * ut + k->cx2;
        k->cx2 = LQGL_CHAN1[2] * ud - LQGL_CHAN1[4] * ut;
    }
    if (c->gon) { /* bù gợn dự báo ở vị trí trục lúc xung bù tới nơi */
        ut -= lqgl_bu_gon(k, c->gon, (float)(X % 80) + LQGL_T_ONG * v, av);
    }

    /* dự báo nhịp sau */
    const float n1 = LQGL_AN[0] * k->x[LQGL_N1] + LQGL_AN[1] * k->x[LQGL_N1 + 1], n2 = LQGL_AN[2] * k->x[LQGL_N1] + LQGL_AN[3] * k->x[LQGL_N1 + 1];
    k->x[LQGL_N1] = n1;
    k->x[LQGL_N1 + 1] = n2;
    k->x[0] += k->vd;
    k->vd *= LQGL_AV;
    float tong = k->vd + k->lx[0] + k->lx[1] + k->lu[0] + k->lu[1];
    for (int i = 0; i < LQGL_NX; i++) tong += k->x[i];
    if (!(tong == tong) || !(ut == ut) || !(k->cx1 == k->cx1)) { /* số hỏng: ngắt LQG của khớp này */
        k->cx1 = k->cx2 = 0.0f;
        for (int i = 0; i < LQGL_NX; i++) k->x[i] = 0.0f;
        k->vd = 0.0f;
        for (int i = 0; i < 2; i++) k->lx[i] = k->lu[i] = 0.0f;
        ut = 0.0f;
        lqgl_da_cat |= (uint8_t)(1u << j);
    }

    /* làm tròn có vùng chết */
    const float t = ut - (float)k->h;
    if (t > c->chet || t < -c->chet) k->h = (int32_t)(ut >= 0.0f ? ut + 0.5f : ut - 0.5f);

    /* canh chính xung bù của LQG: nếu nó dao động trên 60 Hz quá ngưỡng liền 60 ms (vòng kín mất ổn định) thì rút về 0 trong 50 ms và khóa tới bài sau.
     * Không canh theo encoder vì khớp 4 có lúc tự rung 100 Hz cả khi không bù gì. */
    const float hs = (float)k->h, o = LQGL_CR_B0 * hs + k->hp1;
    k->hp1 = -2.0f * LQGL_CR_B0 * hs - LQGL_CR_A1 * o + k->hp2;
    k->hp2 = LQGL_CR_B0 * hs - LQGL_CR_A2 * o;
    k->nl += LQGL_CR_LOC * (o * o - k->nl);
    const uint8_t bit = (uint8_t)(1u << j);
    if (k->nl <= c->nguong * c->nguong) k->dem = 0u;
    else if (k->dem < LQGL_CR_CHO) k->dem++;
    else if (!(lqgl_da_cat & bit)) {
        lqgl_da_cat |= bit;
        k->tran = (float)(k->h < 0 ? -k->h : k->h);
        k->buoc = k->tran / 50.0f;
    }
    if (j == 0u) { /* canh lắc: cánh tay và vòng kín kéo nhau dao động 3..7 Hz */
        const float q = LQGL_LAC_B0 * hs + k->lz1;
        k->lz1 = -LQGL_LAC_A1 * q + k->lz2;
        k->lz2 = -LQGL_LAC_B0 * hs - LQGL_LAC_A2 * q;
        k->lac += LQGL_LAC_LOC * (q * q - k->lac);
        if (k->lac <= LQGL_LAC_MAX * LQGL_LAC_MAX) k->dem_lac = 0u;
        else if (k->dem_lac < LQGL_LAC_CHO) k->dem_lac++;
        else if (!(lqgl_da_cat & bit)) {
            lqgl_da_cat |= bit;
            k->tran = (float)(k->h < 0 ? -k->h : k->h);
            k->buoc = k->tran / 50.0f;
        }
    }
    int32_t h = k->h;
    if (lqgl_da_cat & bit) {
        k->tran = k->tran > k->buoc ? k->tran - k->buoc : 0.0f;
        const int32_t m = (int32_t)(k->tran + 0.5f);
        h = h > m ? m : (h < -m ? -m : h);
    }
    return vao + h;
}

/* Báo về tool qua ô rung_urad của khung 0x97 (chế độ 4 vốn để trống): khớp chạy LQG là nhiễu Kalman ước lượng d^ + gợn, đơn vị 0,01 xung;
 * khớp 6 là số hiệu bản LQG này, để biết chắc robot đang chạy bản nào. */
#define LQGL_SO_HIEU 3028
static inline float lqgl_bao(unsigned j, float cu, uint8_t che_do)
{
    if (che_do != 4u) return cu;
    if (j == 5u) return 1.0e-6f * (float)LQGL_SO_HIEU;
    if (!LQGL_HS[j].bat) return 0.0f;
    return 1.0e-4f * lqgl_kep(lqgl[j].x[0] + lqgl[j].g, 300.0f);
}
#endif
