/* lqg_phan_lech_v461.h - LQG trên phần lệch động cơ, chạy trong STM32 mỗi 1 ms (chế độ 4: lịch đã cộng sẵn u của tool).
 *
 * Mô hình từng khớp, tính bằng xung động cơ (T: từ lúc yêu cầu xung bù tới lúc encoder thấy):
 *     y(k) = d(k) + g(k) + n(k) + u(k - T) + nhiễu đọc        y = encoder - xung lệnh lúc k - T_d (driver chậm T_d là bình thường, tool đã tính
 *                                                             trước, không phải lỗi nên không bù)
 *     d: nhiễu làm trục đi lệch chậm (ma sát, võng tải)       d(k+1) = d(k) + w
 *     g: gợn bước động cơ, chu kỳ 80 xung (khớp 4)            g = a1 cos p + b1 sin p + a2 cos 2p + b2 sin 2p,  p theo vị trí trục
 *     n: rung riêng của động cơ quanh 110 Hz                  ước lượng riêng để KHÔNG đưa vào u
 *
 *     Kalman:  x^ += K_f (y - C x^ - u(k-T)),   x^ = [d a1 b1 a2 b2 n n']
 *     LQR:     u = u_d - m g^,   u_d(k) = u_d(k-1) - K [d^, u_d(k-1), ...]      làm nhỏ tổng Q (d + u(k-T))^2 + R (u(k) - u(k-1))^2
 *
 * K, K_f, W, V, R do thiet_ke_lqg.py tính ra. Khớp 2: d. Khớp 4: d và gợn. K của n^ bằng 0 nên bộ điều khiển không đuổi theo rung 110 Hz,
 * chỗ đã làm khớp 3 tự dao động. */
#ifndef LQG_PHAN_LECH_V461_H
#define LQG_PHAN_LECH_V461_H
#include <math.h>
#include <stdint.h>
#include "lqg_phan_lech_he_so.h"

#define LQGL_NX 7
typedef struct {
    float x[LQGL_NX];                 /* x^ */
    float u[LQGL_NHO];                /* u[i]: xung bù của riêng LQG thật sự đã phát ở i + 1 nhịp trước (cho Kalman) */
    float uo[LQGL_NHO];               /* uo[i]: u_d chưa làm tròn ở i + 1 nhịp trước (cho LQR) */
    int32_t cu[LQGL_NHO];             /* các vị trí lệnh gần nhất */
    float g;                          /* gợn ước lượng tại vị trí trục hiện tại */
    float nl, hp1, hp2, tran, buoc;   /* canh xung bù dao động trên 60 Hz */
    int32_t h, vao;                   /* xung LQG đang giữ; phần bù khác của nhịp trước */
    uint16_t dem;
    uint8_t dau;
} lqgl_khop_t;

static lqgl_khop_t lqgl[6];
static float lqgl_P[LQGL_NX][LQGL_NX]; /* hiệp phương sai của Kalman khớp có gợn */
static uint32_t lqgl_tick;
static volatile uint8_t lqgl_da_cat;  /* bit j: khớp j + 1 đã tự ngắt LQG vì xung bù dao động nhanh */

static inline float lqgl_kep(float x, float g) { return x > g ? g : (x < -g ? -g : (x == x ? x : 0.0f)); }

/* Kalman có gợn: C đổi theo vị trí trục nên K_f tính lại mỗi nhịp từ P */
static inline void lqgl_kalman_gon(lqgl_khop_t *k, const lqgl_hs_t *c, float yu, float vi_tri, uint8_t hoc)
{
    const float p = LQGL_2PI_80 * fmodf(vi_tri, 80.0f), co = cosf(p), si = sinf(p);
    const float C[LQGL_NX] = {1.0f, co, si, co * co - si * si, 2.0f * co * si, 1.0f, 0.0f};
    float Pc[LQGL_NX], nu = yu, S = c->vv;
    for (int i = 0; i < LQGL_NX; i++) nu -= C[i] * k->x[i];
    for (int i = 0; i < LQGL_NX; i++) {
        float s = 0.0f;
        for (int l = 0; l < LQGL_NX; l++)
            if (hoc || l == 0 || l > 4) s += lqgl_P[i][l] * C[l];
        Pc[i] = s;
    }
    for (int i = 0; i < LQGL_NX; i++)
        if (hoc || i == 0 || i > 4) S += C[i] * Pc[i];
    for (int i = 0; i < LQGL_NX; i++) k->x[i] += Pc[i] / S * nu;
    k->g = C[1] * k->x[1] + C[2] * k->x[2] + C[3] * k->x[3] + C[4] * k->x[4];
    for (int i = 0; i < LQGL_NX; i++)
        for (int l = 0; l <= i; l++) lqgl_P[i][l] = lqgl_P[l][i] = lqgl_P[i][l] - Pc[i] * Pc[l] / S;
    /* P <- A P A' + W; A chỉ khác 1 ở hai trạng thái n, n' */
    for (int l = 0; l < 5; l++) {
        const float a = lqgl_P[5][l], b = lqgl_P[6][l];
        lqgl_P[5][l] = lqgl_P[l][5] = LQGL_AN[0] * a + LQGL_AN[1] * b;
        lqgl_P[6][l] = lqgl_P[l][6] = LQGL_AN[2] * a + LQGL_AN[3] * b;
    }
    const float r = lqgl_P[5][5], s = lqgl_P[6][5], t = lqgl_P[6][6];
    lqgl_P[5][5] = LQGL_AN[0] * LQGL_AN[0] * r + 2.0f * LQGL_AN[0] * LQGL_AN[1] * s + LQGL_AN[1] * LQGL_AN[1] * t;
    lqgl_P[6][5] = lqgl_P[5][6] = LQGL_AN[0] * LQGL_AN[2] * r + (LQGL_AN[0] * LQGL_AN[3] + LQGL_AN[1] * LQGL_AN[2]) * s + LQGL_AN[1] * LQGL_AN[3] * t;
    lqgl_P[6][6] = LQGL_AN[2] * LQGL_AN[2] * r + 2.0f * LQGL_AN[2] * LQGL_AN[3] * s + LQGL_AN[3] * LQGL_AN[3] * t + c->w2[2];
    lqgl_P[0][0] += c->w2[0];
    for (int i = 1; i < 5; i++) {
        lqgl_P[i][i] += c->w2[1];
        if (lqgl_P[i][i] > 4.0f) lqgl_P[i][i] = 4.0f;
    }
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
            for (int i = 0; i < LQGL_NX; i++)
                for (int l = 0; l < LQGL_NX; l++) lqgl_P[i][l] = i != l ? 0.0f : (i == 0 ? 1.0f : (i < 5 ? 4.0f : 0.1f));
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
        for (unsigned i = 0u; i < LQGL_NHO; i++) k->cu[i] = X;
        return vao;
    }
    for (unsigned i = LQGL_NHO - 1u; i > 0u; i--) k->cu[i] = k->cu[i - 1u];
    k->cu[0] = X;
    const float y = ye + (float)(X - k->cu[c->dc]) * (1.0f - c->dl) + (float)(X - k->cu[c->dc + 1u]) * c->dl;
    const float v = 0.25f * (float)(X - k->cu[4]), av = v < 0.0f ? -v : v; /* xung mỗi ms */
    /* u thật sự đã phát của riêng LQG = tổng đã yêu cầu trừ phần bù khác */
    for (unsigned i = LQGL_NHO - 1u; i > 0u; i--) k->u[i] = k->u[i - 1u];
    k->u[0] = (float)(yc - k->vao);
    k->vao = vao;
    const float uT = k->u[c->tre - 1u] * (1.0f - c->le) + k->u[c->tre] * c->le;

    /* Kalman */
    if (c->gon) {
        lqgl_kalman_gon(k, c, y - uT, (float)(X % 80) + ye, (uint8_t)(av > 0.03f && av < 3.2f));
    } else {
        const float nu = y - uT - k->x[0] - k->x[5];
        k->x[0] += c->kf[0] * nu;
        k->x[5] += c->kf[1] * nu;
        k->x[6] += c->kf[2] * nu;
    }

    /* LQR cho d, vào là mức đổi u mỗi nhịp */
    float du = -c->kd * k->x[0];
    for (unsigned i = 0u; i <= c->tre; i++) du -= c->ku[i] * k->uo[i];
    const float ud = lqgl_kep(k->uo[0] + lqgl_kep(du, c->v_max), c->u_max);
    for (unsigned i = LQGL_NHO - 1u; i > 0u; i--) k->uo[i] = k->uo[i - 1u];
    k->uo[0] = ud;
    float ut = ud;
    if (c->gon) { /* bù gợn dự báo ở vị trí trục lúc xung bù tới nơi */
        float m = (3.2f - av) * 1.6f;
        m = m > 1.0f ? 1.0f : (m < 0.0f ? 0.0f : m);
        const float p = LQGL_2PI_80 * ((float)(X % 80) + LQGL_T_ONG * v), co = cosf(p), si = sinf(p);
        ut -= m * lqgl_kep(k->x[1] * co + k->x[2] * si + k->x[3] * (co * co - si * si) + k->x[4] * 2.0f * co * si, 8.0f);
    }

    /* dự báo nhịp sau */
    const float n1 = LQGL_AN[0] * k->x[5] + LQGL_AN[1] * k->x[6], n2 = LQGL_AN[2] * k->x[5] + LQGL_AN[3] * k->x[6];
    k->x[5] = n1;
    k->x[6] = n2;
    float tong = 0.0f;
    for (int i = 0; i < LQGL_NX; i++) tong += k->x[i];
    if (!(tong == tong) || !(ut == ut)) { /* số hỏng: ngắt LQG của khớp này */
        for (int i = 0; i < LQGL_NX; i++) k->x[i] = 0.0f;
        ut = 0.0f;
        lqgl_da_cat |= (uint8_t)(1u << j);
    }

    /* làm tròn có vùng chết */
    const float t = ut - (float)k->h;
    if (t > LQGL_CHET || t < -LQGL_CHET) k->h = (int32_t)(ut >= 0.0f ? ut + 0.5f : ut - 0.5f);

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
#define LQGL_SO_HIEU 2912
static inline float lqgl_bao(unsigned j, float cu, uint8_t che_do)
{
    if (che_do != 4u) return cu;
    if (j == 5u) return 1.0e-6f * (float)LQGL_SO_HIEU;
    if (!LQGL_HS[j].bat) return 0.0f;
    return 1.0e-4f * lqgl_kep(lqgl[j].x[0] + lqgl[j].g, 300.0f);
}
#endif
