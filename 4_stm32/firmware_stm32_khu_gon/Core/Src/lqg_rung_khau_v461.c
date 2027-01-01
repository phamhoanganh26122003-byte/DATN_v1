/* LQG giam rung khau 6 khop v461 cho STM32H723 (C26, 20/12/2026). Phan chieu tich_hop/lqg/lqg_rung_khau.py.
 *
 * DAU VAO moi 1 ms (chi encoder dong co, khong IMU):
 *   yq[j] = sai so goc  (rad)   = (encoder - xung tham chieu) * DQ_STEP          (main.c: yq)
 *   yw[j] = sai so van toc (rad/s) = (e_k - e_{k-1}) * DQ_STEP / Ts               (main.c: yw)
 * BUOC 1 lqgrk_capnhat():  Kalman do [yq; yw] -> x_hat -> RUNG TUNG KHAU (rung_khau, toc_do_rung, xoan)
 *                          -> LQR u = -K x_hat -> gioi han RATE*Ts, |u| <= UMAX -> xung giu (HYST) -> hold_out[]
 * BUOC 2 lqgrk_du_doan():  sau khi main cap nhat tong xung bu da yeu cau (anh B: CAP/TRIP/TOTAL nhu cu).
 * C40 (23/12): driver HBS57 lam truc di sau lenh 19 ms (do that, K1). x = xh (mo hinh) + xe (Kalman tren phan du
 *   encoder da canh tre); u = -K*xh - K2*xe. yw khong dung truc tiep: van toc sai phan duoc tinh tu phan du da canh tre.
 * C54 (23/12): + KT*tau: bu truc tiep mo-men cua quy dao (tau tu lqgrk_tau_ref cung nhip), khong doi mo hinh lech roi moi keo lai.
 * Phep tinh/chu ky (LQG): ~ 36*12 + 6*60 + 24*(60+12) = 2520 nhan-cong float.
 * Ban truoc C40: ~ 36*12 + 6*30 + 24*(30+12) = 1620 nhan-cong float (FPU) -> vai chuc us @550 MHz. */
#include "lqg_rung_khau_v461.h"
#include <math.h>
#include <string.h>

/* C28 (21/12): 1 = co Kalman hieu chinh (che do 3 va 4); 0 = LQR (x du bao tu mo hinh + tau_ref + xung bu, che do 1).
 * Cung luat u = -K x cho ca hai; main.c dat bien nay truoc moi lan goi lqgrk_capnhat(). */
uint8_t lqgrk_hieu_chinh = 1u;

/* ===== C83 (26/12): LQG = LQR nhin truoc ca bai (may tinh, nam san trong duong lenh) + Kalman tu encoder (o day) =====
 * Kalman tung khop: trang thai [lech goc, van toc lech] cua dong co so voi duong lenh, do bang encoder 1 kHz. Truoc khi loc da tru:
 *   tre lenh -> encoder, do vong dong co theo mo-men (mo hinh), ma sat dao chieu (da bu trong duong lenh), phan troi cham duoi 1 Hz.
 * LQR tung khop: gia (lech + u)^2 + rho*u^2 -> u = -lech/(1 + rho); rho = 1 -> G = 0,5. Doan truoc KL_TRE giay cho du tre vong kin.
 * Chi khop 2: khop 1 (driver cham 18 ms), 4, 5 thi khong, da co khu gon.
 * C104 (29/12): KHOP 3 TAT (KL_G[2] 0,5 -> 0). Vong phan hoi encoder khop 3 tu dao dong 118-121 Hz tren robot that. Chu abc, c, n 70 mm sang 29/12, rung encoder
 *   khop 3 tren 60 Hz (RMS): 5 log LQG 9,4-10,1 xung, 4 log KHONG 0,6-0,7 xung. Khong dat lai khac 0 neu chua do lai vong nay tren robot.
 * KL_L1, KL_L2: Kalman xac lap, nhieu do = luong tu encoder 1/can(12) xung, nhieu gia toc 7,0e4 xung/s^2 (tich_hop/d_lqr_lqg/lqg_nhin_truoc.py: kalman_lech). */
uint8_t lqgrk_duong_da_bu = 0u;
static const float KL_L1 = 0.4998914f, KL_L2 = 171.4829f, KL_TRE = 0.003f, KL_G[6] = {0.f, 0.5f, 0.f, 0.f, 0.f, 0.f};
/* Ma sat dao chieu (Dahl): bien do, hanh trinh (xung). DO THAT, 12 log 24/12; cung bo so voi phan LQR tren may tinh (ND trong lq_nhin_truoc.py). */
static const float KL_MS_B[6] = {1.46f, 11.7f, 0.95f, 1.3f, 1.75f, 0.f}, KL_MS_XS[6] = {2.f, 16.f, 2.f, 2.f, 2.f, 1.f};

/* C57 (24/12): khu gon dong co (khop 4, chu ky 80 xung). Gon = phan encoder lech khoi mo hinh, lap lai theo VI TRI dong co. */
uint8_t lqgrk_bu_gon = 0u;                    /* main.c bat; phep thu tren may tinh de 0 de so voi thiet ke C54 */
uint8_t lqgrk_gon_khop1 = 1u;                 /* 1 = khu ca gon khop 1 va 5 khi lqgrk_bu_gon = 1 (tru che do 3, LQG truoc 26/12); 0 = tat, dung khi duong lenh da bu san gon khop 1 (chinh_theo_log.py) */
lqgrk_gon_t lqgrk_gon;

/* ===== Goi 6 (25/12): khu gon KHOP 1, buoc song 40 xung, bien do duoi 1 xung. Chi dung encoder. =====
 * Gon nho nhung chay dung tan so rieng cua tay (toc do 200..600 xung/s = 5..15 Hz) nen dau but rung gap 5 lan.
 * 1) Uoc luong: G1_N mo hinh khop 1 chay song song (driver nhanh cham khac nhau, quan tinh khac nhau). Moi mo hinh doan encoder tu xung DA GUI,
 *    phan con lai hoi quy theo cos, sin cua vi tri va do lech tre (binh phuong toi thieu, quen cham). Dung mo hinh co phan du nho nhat.
 *    Loai 0: gon nam truoc vong kin driver, vi tri tinh theo lenh som 15 ms (mo_phong_v4). Loai 1: driver loc lenh 80 rad/s, dong co cung,
 *    gon nam tren goc dong co theo vi tri THAT (dung voi log robot 23-24/12). Encoder tu chon loai, khong phai khai.
 * 2) Bu nho hon 1 xung: cho xung cua duong lenh phat som hay muon vai ms, khong them xung nguoc chieu. */
#define G1_N 16
#define G1_DAU (G1_N - 1)               /* mo hinh dung khi chua hoc gi */
#define G1_LV 32                       /* bo dem tre, ms */
#define G1_TRE 15                      /* tre thuan lenh -> dong co khop 1, ms */
static const float G1_HP[3] = {0.9845702f, -1.968902f, 0.9693785f};                 /* thong cao 3,5 Hz bac 2: b0, a1, a2 */
static const float G1_LAM[3] = {1.44f, 1.44f, 0.0056f};  /* (nhieu 0,3 xung / do lon truoc: 0,25 xung, 4 ms)^2 */
static const float G1_KEP = 0.8f, G1_QUEN = 0.99998f, G1_V0 = 0.1f, G1_V1 = 0.16f, G1_VMAX = 1.6f, G1_KA = 1.0f, G1_TROI = 0.03f, G1_LEN1 = 0.95f, G1_BO1 = 1.0f, G1_KDMAX = 5.0f;
static const uint8_t G1_LOAI[G1_N] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1};
static const float G1_A[G1_N][16] = {
 {0.6296101f, 0.3221611f, 0.4952207f, 0.2910174f, 0.00926916f, 0.9903871f, 0.007003818f, 0.9902923f, -0.5602685f, 0.4868645f, 0.07522433f, 0.5783995f, 0.01574446f, -0.0167826f, 0.01392015f, 0.9790869f},
 {0.6291283f, 0.3226551f, 0.4948851f, 0.2914641f, 0.006963514f, 0.9927784f, 0.005260927f, 0.9927085f, -0.5616222f, 0.4882679f, 0.07420339f, 0.5798129f, 0.0118426f, -0.0126224f, 0.01046562f, 0.98428f},
 {0.6287528f, 0.3230402f, 0.4946236f, 0.2918123f, 0.005164881f, 0.9946438f, 0.003901638f, 0.9945927f, -0.5626782f, 0.4893626f, 0.07340718f, 0.580915f, 0.008792085f, -0.009370406f, 0.007767049f, 0.9883353f},
 {0.6153244f, 0.3015243f, 0.4454707f, 0.2743009f, 0.009112038f, 0.9902833f, 0.006601507f, 0.9902163f, -0.5592698f, 0.4376535f, 0.02123735f, 0.5318315f, 0.01537972f, -0.01718197f, 0.01279941f, 0.9787725f},
 {0.6148712f, 0.3019983f, 0.4451646f, 0.2747301f, 0.006845579f, 0.9927004f, 0.004958878f, 0.9926514f, -0.560519f, 0.4389863f, 0.02033034f, 0.5331773f, 0.01156878f, -0.01292258f, 0.00962385f, 0.9840437f},
 {0.6145181f, 0.3023678f, 0.444926f, 0.2750646f, 0.005077467f, 0.9945859f, 0.003677715f, 0.9945504f, -0.5614936f, 0.440026f, 0.01962291f, 0.5342268f, 0.008589105f, -0.009593144f, 0.00714281f, 0.98816f},
 {0.5887507f, 0.278336f, 0.3909739f, 0.2554281f, 0.008844692f, 0.9901648f, 0.006147302f, 0.9901294f, -0.5685568f, 0.3837606f, -0.03310903f, 0.4802463f, 0.01472727f, -0.01763283f, 0.01155793f, 0.9784163f},
 {0.5883328f, 0.278787f, 0.3906999f, 0.2558371f, 0.006644882f, 0.9926114f, 0.00461786f, 0.9925861f, -0.5696793f, 0.3850126f, -0.03389401f, 0.4815148f, 0.01107882f, -0.01326148f, 0.008691343f, 0.983776f},
 {0.588007f, 0.2791386f, 0.3904864f, 0.2561559f, 0.004928695f, 0.9945199f, 0.003424899f, 0.9945019f, -0.5705552f, 0.3859893f, -0.03450633f, 0.4825041f, 0.008225814f, -0.009844614f, 0.006451259f, 0.9879613f},
 {0.5483717f, 0.2533599f, 0.3341667f, 0.2349777f, 0.008444048f, 0.9900346f, 0.00565513f, 0.9900336f, -0.5863802f, 0.3276015f, -0.08327307f, 0.4256811f, 0.01374201f, -0.01812134f, 0.01024473f, 0.9780284f},
 {0.5479949f, 0.2537854f, 0.3339264f, 0.2353644f, 0.006344088f, 0.9925135f, 0.004248327f, 0.9925141f, -0.5873574f, 0.3287648f, -0.08393399f, 0.4268647f, 0.01033879f, -0.0136287f, 0.007704908f, 0.9834845f},
 {0.5477012f, 0.254117f, 0.3337391f, 0.2356657f, 0.004705705f, 0.9944473f, 0.003150937f, 0.9944485f, -0.58812f, 0.3296724f, -0.08444962f, 0.4277878f, 0.007677019f, -0.0101171f, 0.005719682f, 0.987745f},
 {0.4944764f, 0.2273987f, 0.2775149f, 0.2135622f, 0.007895904f, 0.9898958f, 0.005139729f, 0.9899312f, -0.6074138f, 0.2716207f, -0.1250946f, 0.3702273f, 0.01241378f, -0.01863286f, 0.008910136f, 0.97762f},
 {0.4941456f, 0.2277966f, 0.2773084f, 0.2139247f, 0.005932524f, 0.9924093f, 0.003861341f, 0.9924372f, -0.6082328f, 0.2726896f, -0.1256351f, 0.3713204f, 0.009341004f, -0.01401323f, 0.006702333f, 0.9831774f},
 {0.4938878f, 0.2281068f, 0.2771474f, 0.2142072f, 0.00440058f, 0.99437f, 0.00286403f, 0.9943915f, -0.608872f, 0.2735236f, -0.1260569f, 0.372173f, 0.006936981f, -0.01040246f, 0.004976091f, 0.9875171f},
 {0.9969259f, 0.f, 0.9413251f, 0.f, 0.f, 0.9512294f, 0.f, 0.f, -0.006024481f, 0.f, 0.8839669f, 0.f, 0.f, 0.f, 0.f, 1.f}};
static const float G1_B[G1_N][4] = {
 {0.04822876f, 0.000343779f, 0.07340409f, 0.001038141f},
 {0.04821653f, 0.0002581214f, 0.07335435f, 0.000779801f},
 {0.048207f, 0.0001913668f, 0.07331558f, 0.0005783203f},
 {0.08315135f, 0.0006046773f, 0.1216163f, 0.001802253f},
 {0.08313047f, 0.0004540193f, 0.1215327f, 0.001353805f},
 {0.08311419f, 0.0003366057f, 0.1214676f, 0.001004039f},
 {0.1329132f, 0.0009905207f, 0.1847962f, 0.002905561f},
 {0.1328802f, 0.0007437406f, 0.1846668f, 0.00218266f},
 {0.1328545f, 0.0005514094f, 0.1845659f, 0.0016188f},
 {0.1982683f, 0.00152139f, 0.2587787f, 0.004379333f},
 {0.1982197f, 0.001142371f, 0.2585926f, 0.003289904f},
 {0.1981818f, 0.000846967f, 0.2584476f, 0.002440086f},
 {0.278125f, 0.002208256f, 0.3357931f, 0.006219073f},
 {0.2780577f, 0.001658158f, 0.3355432f, 0.004672222f},
 {0.2780054f, 0.0012294f, 0.3353484f, 0.003465476f},
 {0.003074123f, 0.f, 0.006024481f, 0.f}};
static struct {
    float z[G1_N][3][4], hp[G1_N][4][2], R[G1_N][6], r[G1_N][3], yy[G1_N], J[G1_N];
    float a, b, tre, le, v, g, du;         /* gon (xung), lech tre (ms); phan le, van toc, gia toc cua duong lenh (xung, ms) */
    float R5[15], r5[5], hp5[2][2], a2, b2;       /* loai 1, giai chung ca hai chu ky 20 xung (1 buoc nguyen cua dong co): 0,23 xung, cung pha o ca 12 log 24/12 */
    int32_t w[G1_LV], x[G1_LV]; uint32_t k; int32_t hold, nen, h; uint8_t mh, da_dung;
} g1;


/* Khop 5: gon chu ky 40 va 20 xung, moi thu 0,3 xung (do that, 12 log). Hoc nhu khop 4, phat nhu khop 1 (cho xung cua duong lenh som hay muon). */
static struct {
    float hp[6][2], R[15], r[5], t[4], le, v, g, du, u[32]; int32_t x[32]; uint32_t k; int32_t h, nen;
} g5;


void lqgrk_dat_vi_tri(const int32_t xung[6]) { for (int i = 0; i < 6; i++) lqgrk_gon.x[i] = xung[i]; }

static void gon_cs(int32_t x, float *c, float *n)
{
    int32_t m = x % (int32_t)LQGRK_GON_CHU_KY;
    if (m < 0) m += (int32_t)LQGRK_GON_CHU_KY;
    const float t = 6.28318530718f * (float)m / LQGRK_GON_CHU_KY;
    *c = cosf(t); *n = sinf(t);
}

static float gon_kep(float v) { const float g = LQGRK_GON_HS[4]; return v > g ? g : (v < -g ? -g : (v == v ? v : 0.f)); }

/* Giai (R + diag(lam)) t = r, n an (n <= 5), R luu nua duoi theo hang (Cholesky). Tra 0 neu ra NaN. */
static int giai_n(int n, const float *R, const float *r, const float *lam, float *t)
{
    float L[15], y[5]; int c = 0, ok = 1;
    for (int i = 0; i < n; i++) {
        const int hi = i * (i + 1) / 2; float b = r[i];
        for (int j = 0; j <= i; j++, c++) { const int hj = j * (j + 1) / 2; float a = R[c] + (i == j ? lam[i] : 0.f); for (int l = 0; l < j; l++) a -= L[hi + l] * L[hj + l]; L[c] = i == j ? sqrtf(a) : a / L[hj + j]; }
        for (int l = 0; l < i; l++) b -= L[hi + l] * y[l];
        y[i] = b / L[hi + i];
    }
    for (int i = n - 1; i >= 0; i--) { float b = y[i]; for (int l = i + 1; l < n; l++) b -= L[l * (l + 1) / 2 + i] * t[l]; t[i] = b / L[i * (i + 1) / 2 + i]; if (!(t[i] == t[i])) ok = 0; }
    return ok;
}
static const float G1_LAM5[5] = {1.44f, 1.44f, 0.0056f, 4.f, 4.f};

/* d_enc = encoder - mo hinh (xung, con ca dap ung cua phan khu gon da phat). Tra u_gon (xung); *sach = phan lech ma khu gon da lo. */
static float gon_buoc(int j, float d_enc, float *sach)
{
    lqgrk_gon_t *g = &lqgrk_gon;
    const uint32_t v = g->vong % LQGRK_N_VONG, vt = (v + LQGRK_N_VONG - LQGRK_D_REF[j]) % LQGRK_N_VONG;
    float c, n, d;
    g->v_x[v][j] = g->x[j]; g->v_ud[v][j] = g->uap[j];
    d = d_enc - g->v_ud[vt][j];
    g->hp[j] += LQGRK_GON_HS[1] * (d - g->hp[j]);
    d -= g->hp[j];
    gon_cs(g->v_x[vt][j], &c, &n);
    const float c2 = c * c - n * n, n2 = 2.f * c * n;
    const float e = d - (g->a[j][0] * c + g->b[j][0] * n + g->a[j][1] * c2 + g->b[j][1] * n2);
    const float vtb = fabsf((float)(g->x[j] - g->v_x[(v + 1u) % LQGRK_N_VONG][j])) * (1.0f / (float)(LQGRK_N_VONG - 1));   /* xung/ms */
    if (g->vong >= LQGRK_N_VONG && vtb > LQGRK_GON_HS[2] && vtb < LQGRK_GON_HS[3]) {
        const float m = 2.f * LQGRK_GON_HS[0] * e;
        g->a[j][0] = gon_kep(g->a[j][0] + m * c);  g->b[j][0] = gon_kep(g->b[j][0] + m * n);
        g->a[j][1] = gon_kep(g->a[j][1] + m * c2); g->b[j][1] = gon_kep(g->b[j][1] + m * n2);
    }
    gon_cs(g->x[j], &c, &n);
    const float u = -(g->a[j][0] * c + g->b[j][0] * n + g->a[j][1] * (c * c - n * n) + g->b[j][1] * 2.f * c * n);
    *sach = g->v_ud[vt][j] - u;
    return u;
}

/* Bat dau mot lan chay: xoa trang thai dong, giu dieu da hoc (R, r, a, b). */
static void g1_chay_moi(void)
{
    memset(g1.z, 0, sizeof(g1.z)); memset(g1.hp, 0, sizeof(g1.hp)); memset(g1.hp5, 0, sizeof(g1.hp5)); memset(g5.hp, 0, sizeof(g5.hp)); g5.k = 0u; g5.le = g5.v = g5.g = g5.du = 0.f; g5.h = g5.nen = 0; g1.k = 0u; g1.le = g1.v = g1.g = g1.du = 0.f; g1.hold = g1.nen = g1.h = 0;
}

static void g1_cs(float x, float *c, float *n) { const float t = 6.28318530718f * x / 40.0f; *c = cosf(t); *n = sinf(t); }

/* Phan le cua duong lenh: xung doi o dau thi duong vua qua nua xung o do. */
static void phan_le(float *le, float *v, float *g, int32_t dx)
{
    (*le) += (*v) + 0.5f * (*g) - (float)dx; (*v) += (*g);
    float e = 0.f; const float av = fabsf((*v));
    if (dx) { const float d = dx > 0 ? 1.f : -1.f; e = (av < 1.f && (dx == 1 || dx == -1) ? d * (0.5f * av - 0.5f) : 0.f) - (*le); }
    else if ((*le) > 0.5f) e = 0.5f - (*le);
    else if ((*le) < -0.5f) e = -0.5f - (*le);
    if (e != 0.f) { const float t = av > 0.02f ? av : 0.02f, q = t > 1.f ? 1.f : t; (*le) += 0.45f * e; (*v) += 0.18f * e * q; (*g) += 0.02f * e * q * q; }
    if ((*le) > 0.6f) (*le) = 0.6f; else if ((*le) < -0.6f) (*le) = -0.6f;
    if (!((*le) == (*le) && (*v) == (*v) && (*g) == (*g))) (*le) = (*v) = (*g) = 0.f;
}

/* Bu u nho hon 1 xung: khong them xung rieng ma cho xung cua duong lenh phat SOM hay MUON vai ms, bang cach tron (duong chua tron + u) mot lan:
 * h = +-1 trong vai ms quanh luc xung goc toi. du = tong (u - h) theo ms, hoi tiep nhe de sai so doan phan le khong don lai trong dai rung. */
static void som_muon(int32_t dx, float le, float v, float u, int32_t *h, float *du)
{
    const float av = fabsf(v); const int d = dx > 0 || (dx == 0 && v > 0.f) ? 1 : -1, bot = dx > 0 ? dx : -dx; const float ka = av < 0.5f ? G1_KA * av : 0.5f * G1_KA, y = le + u + ka * *du - (float)*h;
    int dh = y > 0.5f + G1_TROI ? 1 : (y < -0.5f - G1_TROI ? -1 : 0);
    if (dh * d < -bot) dh = 0;                           /* bot xung chi khi duong lenh dang phat xung: tong khong di nguoc */
    *h += dh; *du += u - (float)*h; if (*du > 8.f) *du = 8.f; else if (*du < -8.f) *du = -8.f;
}

/* Hoc: goi moi ms voi vi tri lenh X va encoder - X (xung). */
static void g1_hoc(int32_t X, float e)
{
    const uint32_t k = g1.k;
    float ct, st, cd, sd; g1_cs((float)(X % 40), &ct, &st); g1_cs((float)(X % 40) + e, &cd, &sd);
    for (int i = 0; i < G1_N; i++) {
        const int loai = G1_LOAI[i]; const uint32_t tr = loai ? 1u : (uint32_t)G1_TRE + 1u;      /* xung gui o vong k - 1 (hay k - 16) nay moi vao toi */
        const int32_t w1 = g1.w[(k + G1_LV - tr) % G1_LV], w2 = g1.w[(k + G1_LV - tr - 1u) % G1_LV];
        const float *A = G1_A[i], *B = G1_B[i], vt = g1.z[i][0][0], dw = (float)(w1 - w2);
        for (int m = 0; m < (loai ? 1 : 3); m++) {
            float *z = g1.z[i][m], n[4]; const float u = m == 0 ? 0.f : (m == 1 ? ct : st);
            for (int r = 0; r < 4; r++) n[r] = A[4 * r] * z[0] + A[4 * r + 1] * z[1] + A[4 * r + 2] * z[2] + A[4 * r + 3] * z[3] + B[r] * u;
            if (m == 0) { n[0] += B[0] * dw - dw; n[1] += loai ? 0.f : B[1] * dw - dw; n[2] += B[2] * dw; n[3] += B[3] * dw; }      /* toa do tinh tu w1 */
            for (int r = 0; r < 4; r++) z[r] = n[r];
        }
        const float y = g1.z[i][0][0];                       /* dong co - w1 */
        float s[4]; s[0] = (float)(X - w1) + e - y + (loai ? 0.f : 3.f * g1.v); s[1] = loai ? cd : g1.z[i][1][0]; s[2] = loai ? sd : g1.z[i][2][0]; s[3] = y - vt + dw;
        for (int m = 0; m < 4; m++) {                        /* thong cao, dang chuyen vi */
            float *h = g1.hp[i][m]; const float x = s[m], o = G1_HP[0] * x + h[0];
            h[0] = -2.f * G1_HP[0] * x - G1_HP[1] * o + h[1]; h[1] = G1_HP[0] * x - G1_HP[2] * o; s[m] = o;
        }
        float q5[5];
        if (loai) {
            q5[0] = s[1]; q5[1] = s[2]; q5[2] = s[3];
            for (int m = 0; m < 2; m++) { float *h = g1.hp5[m]; const float x = m ? 2.f * cd * sd : cd * cd - sd * sd, o = G1_HP[0] * x + h[0]; h[0] = -2.f * G1_HP[0] * x - G1_HP[1] * o + h[1]; h[1] = G1_HP[0] * x - G1_HP[2] * o; q5[3 + m] = o; }
        }
        if (k < 300u) continue;
        if (loai) { int c = 0; for (int m = 0; m < 5; m++) { for (int l = 0; l <= m; l++, c++) g1.R5[c] = G1_QUEN * g1.R5[c] + q5[m] * q5[l]; g1.r5[m] = G1_QUEN * g1.r5[m] + q5[m] * s[0]; } }
        float *R = g1.R[i], *r = g1.r[i]; const float q = G1_QUEN;
        R[0] = q * R[0] + s[1] * s[1]; R[1] = q * R[1] + s[1] * s[2]; R[2] = q * R[2] + s[2] * s[2]; R[3] = q * R[3] + s[1] * s[3]; R[4] = q * R[4] + s[2] * s[3]; R[5] = q * R[5] + s[3] * s[3];
        r[0] = q * r[0] + s[1] * s[0]; r[1] = q * r[1] + s[2] * s[0]; r[2] = q * r[2] + s[3] * s[0]; g1.yy[i] = q * g1.yy[i] + s[0] * s[0];
    }
}

/* Giai 3 an cho mot mo hinh (Cholesky), tra phan du. */
static float g1_giai(int i, float t[3])
{
    const float *R = g1.R[i], *r = g1.r[i];
    const float l0 = sqrtf(R[0] + G1_LAM[0]), l1 = R[1] / l0, l2 = sqrtf(R[2] + G1_LAM[1] - l1 * l1), l3 = R[3] / l0, l4 = (R[4] - l1 * l3) / l2, l5 = sqrtf(R[5] + G1_LAM[2] - l3 * l3 - l4 * l4);
    const float y0 = r[0] / l0, y1 = (r[1] - l1 * y0) / l2, y2 = (r[2] - l3 * y0 - l4 * y1) / l5;
    t[2] = y2 / l5; t[1] = (y1 - l4 * t[2]) / l2; t[0] = (y0 - l1 * t[1] - l3 * t[2]) / l0;
    return g1.yy[i] - y0 * y0 - y1 * y1 - y2 * y2;
}

/* ===== C109 (30/12/2026): khu gon KHOP 1 theo dung driver cua robot that =====
 * Log robot 28-30/12 (chay nhanh, xung bu lon) cho thay driver khop 1 lam muot lenh bang TRUNG BINH TRUOT 40 ms, khong phai bo loc bac hai 80 rad/s nhu g1 o tren gia dinh.
 * Hai mo hinh giong nhau o duoi 10 Hz, nen log viet cham truoc day khong phan biet duoc. Trung binh truot co H(f) = sinc(40 ms * f): cham deu 20 ms moi tan so, va H = 0 o 25 Hz.
 *   Hoc: encoder tru (trung binh 40 xung lenh gan nhat, ke ca xung bu), hoi quy theo gon chu ky 40, 20, 80 xung tai goc that cua dong co.
 *   Bu:  u = -gon/H(f), f = toc do / chu ky. Khong phai doan truoc: goc dong co sau 20 ms nua chinh la vi tri lenh bay gio.
 *   Tren 18 Hz giam dan, tren 23 Hz thoi bu: driver khong cho xung bu di qua, co bu chi them rung.
 * Dat G1_DRIVER_40MS 0 roi bien dich lai la ve cach cu. */
#ifndef G1_DRIVER_40MS
#define G1_DRIVER_40MS 1
#endif
#define M1_L 40u                        /* ms */
#define M1_LV 64u
#define M1_N 7                          /* cos, sin 40; van toc; cos, sin 20; cos, sin 80 */
static const float M1_LAM[M1_N] = {1.44f, 1.44f, .0056f, 4.f, 4.f, 4.f, 4.f}, M1_TRAN[M1_N] = {1.4f, 1.4f, 5.f, .6f, .6f, .3f, .3f};       /* bien do lon nhat duoc hoc (xung) */
static const float M1_F0 = 18.f, M1_F1 = 23.f, M1_HOC = .012f, M1_QUEN = .99998f, M1_UMAX = 6.f;
static struct { float hp[M1_N + 1][2], R[28], r[M1_N], t[M1_N], le, v, g, du, y0; int32_t w[M1_LV], x[M1_LV], h, nen; uint32_t k; } m1;

static int giai7(const float *R, const float *r, float *t)      /* nhu giai_n, 7 an */
{
    float L[28], y[M1_N]; int c = 0, ok = 1;
    for (int i = 0; i < M1_N; i++) {
        const int hi = i * (i + 1) / 2; float b = r[i];
        for (int j = 0; j <= i; j++, c++) { const int hj = j * (j + 1) / 2; float a = R[c] + (i == j ? M1_LAM[i] : 0.f); for (int l = 0; l < j; l++) a -= L[hi + l] * L[hj + l]; L[c] = i == j ? sqrtf(a) : a / L[hj + j]; }
        for (int l = 0; l < i; l++) b -= L[hi + l] * y[l];
        y[i] = b / L[hi + i];
    }
    for (int i = M1_N - 1; i >= 0; i--) { float b = y[i]; for (int l = i + 1; l < M1_N; l++) b -= L[l * (l + 1) / 2 + i] * t[l]; t[i] = b / L[i * (i + 1) / 2 + i]; if (!(t[i] == t[i])) ok = 0; }
    return ok;
}

/* C114 (31/12): H = sinc(40 ms * f) doi dau sau 25 Hz va bang -0,10 .. -0,22 o 28 .. 45 Hz, nen o do van bu duoc: phai phat nguoc dau va lon hon.
 * C115: TAT (hang so cuoi = 0). Log C114 13:03 dai 28..45 Hz khong giam (0,40 xung so voi 0,25..0,36 khi tat).
 * Chi bu 60 % vi cua so 40 ms do sai 2-3 ms la H lech nhieu; lon nhat 6 lan. Hang so 5 = 0 la bo, ve nhu C113. */
static const float M1_CAO[6] = {28.f, 31.f, 40.f, 45.f, .6f, 0.f};      /* Hz: bat dau, du, het du, thoi; phan bu; do phong lon nhat */
/* 1/H o tan so f (Hz), giam ve 0 tu M1_F0 toi M1_F1; bu lai mot phan trong khoang M1_CAO */
static float m1_nghich(float f)
{
    if (f >= M1_F1) {
        if (f <= M1_CAO[0] || f >= M1_CAO[3]) return 0.f;
        const float q = 3.14159265f * f * 1e-3f * (float)M1_L, n = f < M1_CAO[1] ? (f - M1_CAO[0]) / (M1_CAO[1] - M1_CAO[0]) : (f > M1_CAO[2] ? (M1_CAO[3] - f) / (M1_CAO[3] - M1_CAO[2]) : 1.f), z = M1_CAO[4] * n * q / sinf(q);
        return z < -M1_CAO[5] ? -M1_CAO[5] : z;
    }
    const float p = 3.14159265f * f * 1e-3f * (float)M1_L, m = f <= M1_F0 ? 1.f : (M1_F1 - f) / (M1_F1 - M1_F0);
    return p < 0.01f ? m : m * p / sinf(p);
}

static int32_t m1_buoc(const lqgrk_state_t *st, float e)
{
    const int32_t X = lqgrk_gon.x[0]; const uint32_t k = m1.k; int32_t S = 0; float c, s, c2, s2;
    if (k == 0u) { for (uint32_t i = 0; i < M1_LV; i++) m1.w[i] = m1.x[i] = X; memset(m1.hp, 0, sizeof(m1.hp)); m1.y0 = m1.le = m1.v = m1.g = m1.du = 0.f; m1.h = m1.nen = 0; }
    const int32_t dx = X - m1.x[(k + M1_LV - 1u) % M1_LV]; m1.x[k % M1_LV] = X;
    phan_le(&m1.le, &m1.v, &m1.g, dx);
    for (uint32_t i = 1u; i <= M1_L; i++) S += m1.w[(k + M1_LV - i) % M1_LV] - X;
    const float y = (float)S / (float)M1_L, th = (float)(X % 80) + e;                               /* y: goc dong co theo mo hinh, tinh tu X */
    if (e == e && fabsf(e) < 2000.f) {                                                             /* hoc */
        g1_cs(th, &c, &s); g1_cs(.5f * th, &c2, &s2);
        float q[M1_N + 1] = {c, s, y + (float)dx - m1.y0, c * c - s * s, 2.f * c * s, c2, s2, e - y}; int tot = 1;
        for (int m = 0; m <= M1_N; m++) { float *h = m1.hp[m]; const float x = q[m], o = G1_HP[0] * x + h[0]; h[0] = -2.f * G1_HP[0] * x - G1_HP[1] * o + h[1]; h[1] = G1_HP[0] * x - G1_HP[2] * o; q[m] = o; if (!(o == o)) tot = 0; }
        if (!tot) memset(m1.hp, 0, sizeof(m1.hp));
        else if (k > 300u && fabsf(q[M1_N]) < 20.f) {
            int l = 0; for (int a = 0; a < M1_N; a++) { for (int b = 0; b <= a; b++, l++) m1.R[l] = M1_QUEN * m1.R[l] + q[a] * q[b]; m1.r[a] = M1_QUEN * m1.r[a] + q[a] * q[M1_N]; }
            if (k % 4u == 0u) {
                float z[M1_N];
                if (giai7(m1.R, m1.r, z)) for (int a = 0; a < M1_N; a++) { float d = z[a] - m1.t[a]; d = d > M1_HOC ? M1_HOC : (d < -M1_HOC ? -M1_HOC : d); m1.t[a] += d; if (m1.t[a] > M1_TRAN[a]) m1.t[a] = M1_TRAN[a]; else if (m1.t[a] < -M1_TRAN[a]) m1.t[a] = -M1_TRAN[a]; }
                else { memset(m1.R, 0, sizeof(m1.R)); memset(m1.r, 0, sizeof(m1.r)); }
            }
        }
    }
    m1.y0 = y;
    const float av = fabsf(m1.v), gt = m1.g > .05f ? .05f : (m1.g < -.05f ? -.05f : m1.g), ph = (float)(X % 80) + m1.le + (float)(M1_L * M1_L) / 24.f * gt;      /* them phan cong cua duong trong 40 ms */
    g1_cs(ph, &c, &s); g1_cs(.5f * ph, &c2, &s2);
    float u = -(m1_nghich(av * 25.f) * (m1.t[0] * c + m1.t[1] * s) + m1_nghich(av * 50.f) * (m1.t[3] * (c * c - s * s) + m1.t[4] * 2.f * c * s) + m1_nghich(av * 12.5f) * (m1.t[5] * c2 + m1.t[6] * s2));
    u = u > M1_UMAX ? M1_UMAX : (u < -M1_UMAX ? -M1_UMAX : (u == u ? u : 0.f));
    float nen = st->u[0] / LQGRK_DQ_STEP[0]; if (!(nen == nen)) nen = 0.f;
    if (fabsf(nen - (float)m1.nen) > LQGRK_HYST) m1.nen = (int32_t)lroundf(nen);                    /* phan LQR (che do 1) tron nhu cu */
    if (av < .02f) { m1.h = 0; m1.du = 0.f; } else som_muon(dx, m1.le, m1.v, u, &m1.h, &m1.du);
    const int32_t gh = (int32_t)floorf(LQGRK_UMAX[0] / LQGRK_DQ_STEP[0]), tg = m1.nen + m1.h;
    return tg > gh ? gh : (tg < -gh ? -gh : tg);
}

void lqgrk_gon_quen(void) { memset(&lqgrk_gon, 0, sizeof(lqgrk_gon)); memset(&g1, 0, sizeof(g1)); memset(&m1, 0, sizeof(m1)); memset(&g5, 0, sizeof(g5)); }

static int32_t g1_buoc(const lqgrk_state_t *st, float e)
{
    if (!g1.da_dung) { g1.da_dung = 1u; g1.mh = G1_DAU; }                       /* chua hoc gi: tin loai 1, dung voi 12 log robot that */
    const int32_t X = lqgrk_gon.x[0]; const uint32_t k = g1.k; float t[3];
    if (k == 0u) for (int i = 0; i < G1_LV; i++) g1.w[i] = g1.x[i] = X;
    const int32_t dx = X - g1.x[(k + G1_LV - 1u) % G1_LV]; g1.x[k % G1_LV] = X;
    phan_le(&g1.le, &g1.v, &g1.g, dx); if (e == e && fabsf(e) < 2000.f) g1_hoc(X, e);
    const int i = (int)(k % G1_N); const float J = g1_giai(i, t);              /* moi ms giai mot mo hinh */
    if (J == J) g1.J[i] = J; else { memset(g1.R[i], 0, sizeof(g1.R[i])); memset(g1.r[i], 0, sizeof(g1.r[i])); g1.yy[i] = 0.f; memset(g1.z[i], 0, sizeof(g1.z[i])); memset(g1.hp[i], 0, sizeof(g1.hp[i])); }
    if (k % 64u == 63u) {                                                        /* chon mo hinh: tot nhat trong loai 0, roi so loai 1 voi no */
        int m = -1, r = -1;
        for (int c = 0; c < G1_N; c++) { if (G1_LOAI[c]) { if (r < 0 || g1.J[c] < g1.J[r]) r = c; } else if (m < 0 || g1.J[c] < g1.J[m]) m = c; }
        const float ti = g1.J[r] / (g1.J[m] + 1.f);
        if (G1_LOAI[g1.mh] ? ti < G1_BO1 : ti < G1_LEN1) m = r;
        if (G1_LOAI[m] != G1_LOAI[g1.mh] || g1.J[m] < 0.98f * g1.J[g1.mh] - 0.5f) g1.mh = (uint8_t)m;
    }
    g1_giai(g1.mh, t);
    float t2[2] = {0.f, 0.f};
    if (G1_LOAI[g1.mh]) { float t5[5]; if (giai_n(5, g1.R5, g1.r5, G1_LAM5, t5)) { t[0] = t5[0]; t[1] = t5[1]; t[2] = t5[2]; t2[0] = t5[3]; t2[1] = t5[4]; } else { memset(g1.R5, 0, sizeof(g1.R5)); memset(g1.r5, 0, sizeof(g1.r5)); memset(g1.hp5, 0, sizeof(g1.hp5)); } }
    for (int c = 0; c < 2; c++) { float *a = c ? &g1.b2 : &g1.a2, d = t2[c] - *a; if (!(d == d)) d = -*a; d = d > 0.001f ? 0.001f : (d < -0.001f ? -0.001f : d); *a += d; if (*a > 0.4f) *a = 0.4f; else if (*a < -0.4f) *a = -0.4f; }
    for (int c = 0; c < 2; c++) { float *a = c ? &g1.b : &g1.a, d = t[c] - *a; if (!(d == d)) d = -*a; d = d > 0.002f ? 0.002f : (d < -0.002f ? -0.002f : d); *a += d; }
    const float bd = sqrtf(g1.a * g1.a + g1.b * g1.b); if (bd > G1_KEP) { g1.a *= G1_KEP / bd; g1.b *= G1_KEP / bd; }
    g1.tre = t[2] == t[2] ? (t[2] > 5.f ? 5.f : (t[2] < -5.f ? -5.f : t[2])) : 0.f;
    /* bu: loai 0 nhin truoc 15 ms, loai 1 nhan them do hut cua bo loc lenh 80 rad/s */
    const int loai = G1_LOAI[g1.mh]; const float T = loai ? 0.f : (float)G1_TRE, av = fabsf(g1.v); float c, n, kd = 1.f;
    float px = 0.f;
    if (loai) {                                          /* bo loc lenh 1/(1 + 1,5 p s + s^2): bu ca do hut lan phan lech pha so voi tre 18,75 ms cua duong */
        const float p = 6.28318530718f * av / 40.0f * (1000.f / 80.f), h = 1.f - p * p; kd = sqrtf(h * h + 2.25f * p * p); if (kd > G1_KDMAX) kd = G1_KDMAX;
        px = (atan2f(1.5f * p, h) - 1.5f * p) * (40.0f / 6.28318530718f); if (g1.v < 0.f) px = -px;
    }
    g1_cs((float)(X % 40) + g1.le + T * (g1.v + 0.5f * T * g1.g) + px, &c, &n);
    float m = (av - G1_V0) / (G1_V1 - G1_V0); m = m < 0.f ? 0.f : (m > 1.f ? 1.f : m); if (av > G1_VMAX) m = 0.f;
    float u2 = 0.f, m2 = 0.f;
    if (loai) {                                          /* gon 20 xung: tan so gap doi, chi bu trong khoang 4..28 Hz */
        const float p = 6.28318530718f * av / 20.0f * (1000.f / 80.f), h = 1.f - p * p; float k2 = sqrtf(h * h + 2.25f * p * p), c2, n2, px2 = (atan2f(1.5f * p, h) - 1.5f * p) * (20.0f / 6.28318530718f);
        if (g1.v < 0.f) px2 = -px2;
        if (k2 > G1_KDMAX) k2 = G1_KDMAX;
        m2 = (av - 0.05f) / 0.03f; if (m2 > 1.f) m2 = 1.f;
        if (av > 0.45f) m2 = (0.55f - av) / 0.1f;
        if (m2 < 0.f) m2 = 0.f;
        g1_cs(2.f * ((float)(X % 20) + g1.le + T * g1.v + px2), &c2, &n2); u2 = -m2 * k2 * (g1.a2 * c2 + g1.b2 * n2);
    }
    const float gh = LQGRK_UMAX[0] / LQGRK_DQ_STEP[0]; float u = -m * kd * (g1.a * c + g1.b * n) + u2, nen = st->u[0] / LQGRK_DQ_STEP[0];
    if (!(u == u)) u = 0.f;
    if (!(nen == nen)) nen = 0.f;
    if (fabsf(nen - (float)g1.nen) > LQGRK_HYST) g1.nen = (int32_t)lroundf(nen);      /* phan LQR (che do 1) tron nhu cu */
    if (m <= 0.f && m2 <= 0.f) { g1.h = 0; g1.du = 0.f; }                                          /* di cham hoac dung: khong bu gon khop 1 */
    else som_muon(dx, g1.le, g1.v, u, &g1.h, &g1.du);
    float tg = (float)(g1.nen + g1.h); if (tg > gh) tg = floorf(gh); else if (tg < -gh) tg = -floorf(gh);
    g1.hold = (int32_t)tg;
    return g1.hold;
}

/* Goi sau khi biet xung bu da that su dua vao bo phat. */
static void g1_da_phat(int32_t inj) { g1.w[g1.k % G1_LV] = m1.w[m1.k % M1_LV] = lqgrk_gon.x[0] + inj; g1.k++; m1.k++; }

#define G5_TRE 2                        /* ms: gon thay o encoder sau vi tri lenh */
static const float G5_LAM[5] = {1.f, 1.f, 1.f, 1.f, .02f};

static int32_t g5_buoc(const lqgrk_state_t *st, float e)
{
    const int32_t X = lqgrk_gon.x[4]; const uint32_t k = g5.k; const float *t = g5.t;
    if (k == 0u) for (int i = 0; i < 32; i++) { g5.x[i] = X; g5.u[i] = 0.f; }
    const int32_t dx = X - g5.x[(k + 31u) % 32u]; g5.x[k % 32u] = X;
    phan_le(&g5.le, &g5.v, &g5.g, dx);
    const float vb = (float)(X - g5.x[(k + 28u) % 32u]) / 4.f;
    float c, n; g1_cs((float)(g5.x[(k + 32u - G5_TRE) % 32u] % 40), &c, &n); const float c2 = c * c - n * n, n2 = 2.f * c * n;
    float q[6] = {c, n, c2, n2, vb, e - g5.u[(k + 32u - G5_TRE) % 32u]};      /* cot cuoi: encoder tru phan bu da phat */
    int tot = 1;
    for (int m = 0; m < 6; m++) { float *h = g5.hp[m]; const float x = q[m], o = G1_HP[0] * x + h[0]; h[0] = -2.f * G1_HP[0] * x - G1_HP[1] * o + h[1]; h[1] = G1_HP[0] * x - G1_HP[2] * o; q[m] = o; if (!(o == o)) tot = 0; }
    if (!tot) memset(g5.hp, 0, sizeof(g5.hp));
    else if (k > 300u && fabsf(vb) < 3.f && fabsf(q[5]) < 20.f) {
        int l = 0; for (int a = 0; a < 5; a++) { for (int b = 0; b <= a; b++, l++) g5.R[l] = 0.9999f * g5.R[l] + q[a] * q[b]; g5.r[a] = 0.9999f * g5.r[a] + q[a] * q[5]; }
        if (k % 4u == 0u) {
            float z[5];
            if (giai_n(5, g5.R, g5.r, G5_LAM, z)) for (int a = 0; a < 4; a++) { float d = z[a] - g5.t[a]; d = d > .006f ? .006f : (d < -.006f ? -.006f : d); g5.t[a] += d; if (g5.t[a] > .6f) g5.t[a] = .6f; else if (g5.t[a] < -.6f) g5.t[a] = -.6f; }
            else { memset(g5.R, 0, sizeof(g5.R)); memset(g5.r, 0, sizeof(g5.r)); }
        }
    }
    const float av = fabsf(g5.v); float m = (av - .07f) / .04f; m = m < 0.f ? 0.f : (m > 1.f ? 1.f : m); if (av > 1.1f) m = (1.3f - av) / .2f; if (!(m > 0.f)) m = 0.f;
    g1_cs((float)(X % 40) + g5.le, &c, &n); float u = -m * (t[0] * c + t[1] * n + t[2] * (c * c - n * n) + t[3] * 2.f * c * n), nen = st->u[4] / LQGRK_DQ_STEP[4];
    if (!(u == u)) u = 0.f;
    if (!(nen == nen)) nen = 0.f;
    if (fabsf(nen - (float)g5.nen) > LQGRK_HYST) g5.nen = (int32_t)lroundf(nen);
    if (m <= 0.f) { g5.h = 0; g5.du = 0.f; } else som_muon(dx, g5.le, g5.v, u, &g5.h, &g5.du);
    const float gh = floorf(LQGRK_UMAX[4] / LQGRK_DQ_STEP[4]); float tg = (float)(g5.nen + g5.h); if (tg > gh) tg = gh; else if (tg < -gh) tg = -gh;
    return (int32_t)tg;
}

/* Do lech dong co do ma sat (xung, dau am) luc vong nay encoder thay duoc: dz/dx = can(1 - z)/hanh trinh, nghiem kin theo tung buoc xung lenh. */
static float kl_ma_sat(lqgrk_state_t *s, int i, uint32_t v)
{
    const int32_t x = lqgrk_gon.x[i], dx = s->vong == 1u ? 0 : x - s->ms_x[i];
    s->ms_x[i] = x;
    if (dx) {
        const float c = dx > 0 ? 1.f : -1.f, h = 1.f - c * s->ms_z[i];
        float a = sqrtf(h > 0.f ? h : 0.f) - (float)(dx > 0 ? dx : -dx) / (2.f * KL_MS_XS[i]);
        if (a < 0.f) a = 0.f;
        s->ms_z[i] = c * (1.f - a * a);
    }
    s->ms_v[v][i] = s->ms_z[i];
    return -KL_MS_B[i] * s->ms_v[(v + LQGRK_N_VONG - LQGRK_D_REF[i]) % LQGRK_N_VONG][i];
}

/* C106: phan lech (xung) do ma sat dao chieu khop 1..5 ma duong lenh che do 4 DA bu san (C105 chi khop 2). LQG phan lech phai tru phan nay, khong thi bu hai lan. Goi sau lqgrk_capnhat. */
int32_t lqgrk_da_bu_san(const lqgrk_state_t *s, unsigned i)
{
    if (i >= 5u || !lqgrk_duong_da_bu || s->vong == 0u) return 0;
    const float x = -KL_MS_B[i] * s->ms_v[(s->vong - 1u + LQGRK_N_VONG - LQGRK_D_REF[i]) % LQGRK_N_VONG][i];
    return (int32_t)(x < 0.f ? x - 0.5f : x + 0.5f);
}

void lqgrk_reset(lqgrk_state_t *s)
{
    memset(s, 0, sizeof(*s));
    memset(lqgrk_gon.hp, 0, sizeof(lqgrk_gon.hp)); memset(lqgrk_gon.v_ud, 0, sizeof(lqgrk_gon.v_ud));   /* a, b da hoc thi giu */
    memset(lqgrk_gon.uap, 0, sizeof(lqgrk_gon.uap)); lqgrk_gon.vong = 0u;
    g1_chay_moi(); m1.k = 0u;             /* m1: R, r, t da hoc thi giu */
}

void lqgrk_dat_tham_chieu(lqgrk_state_t *s, const float dq_ref[6])
{
    for (int i = 0; i < 6; i++) s->q_ref[i] = dq_ref[i];
}

void lqgrk_capnhat(lqgrk_state_t *s, const float yq[6], const float yw[6], const float tau[6], int32_t hold_out[6])
{
    float inn[LQGRK_NY];
    const uint32_t v = s->vong % LQGRK_N_VONG;
    float u_gon[6] = {0};
    (void)yw;
    s->vong++;
    for (int i = 0; i < 6; i++) {
        s->v_ref[v][i] = s->q_ref[i]; s->v_m[v][i] = s->xh[i];
        /* encoder(k) - q_ref(k - D_REF) - q_m(k - D_M); yq = encoder(k) - q_ref(k) */
        float r = yq[i] + (s->q_ref[i] - s->v_ref[(v + LQGRK_N_VONG - LQGRK_D_REF[i]) % LQGRK_N_VONG][i])
                  - s->v_m[(v + LQGRK_N_VONG - LQGRK_D_M[i]) % LQGRK_N_VONG][i];
        if (lqgrk_bu_gon && LQGRK_GON_KHOP[i]) {     /* C57: Kalman chi nhin phan lech con lai */
            float sach;
            u_gon[i] = gon_buoc(i, r / LQGRK_DQ_STEP[i], &sach);
            r -= sach * LQGRK_DQ_STEP[i];
        }
        if (lqgrk_duong_da_bu) r -= kl_ma_sat(s, i, v) * LQGRK_DQ_STEP[i];   /* C83: ma sat da biet va da bu, khong phai lech la */
        s->cham[i] += LQGRK_LOC * (r - s->cham[i]);
        r -= s->cham[i];
        inn[i] = r - s->xe[i];                                                                  /* goc */
        inn[6 + i] = ((r - s->r_truoc[i]) - (s->xe[i] - s->xe[30 + i])) * (1.0f / LQGRK_TS);   /* van toc sai phan */
        s->r_truoc[i] = r;
        if (lqgrk_hieu_chinh) {               /* C53: canh dao dong - encoder va vong kin driver danh nhau */
            s->canh_loc[i] += LQGRK_CANH_HS[0] * (r - s->canh_loc[i]);
            const float b = (r - s->canh_loc[i]) / LQGRK_DQ_STEP[i];
            s->canh_nl[i] += LQGRK_CANH_HS[1] * (b * b - s->canh_nl[i]);
            if (!(s->canh_nl[i] <= LQGRK_CANH[i] * LQGRK_CANH[i])) s->da_tat_hc = 1u;   /* ke ca NaN */
        }
        s->e_q[i] = inn[i]; s->e_w[i] = inn[6 + i];
    }
    if (lqgrk_duong_da_bu) {                  /* C83: Kalman lech dong co, van toc deu; inn = phan do tru du doan */
        for (int i = 0; i < 6; i++) {
            const float q = s->xe[i] + LQGRK_TS * s->xe[12 + i], e = inn[i] + s->xe[i] - q;
            s->xe[i] = s->xe[6 + i] = q + KL_L1 * e; s->xe[12 + i] += KL_L2 * e; s->xe[18 + i] = s->xe[12 + i];
        }
    } else if (lqgrk_hieu_chinh) {            /* LQG truoc 26/12: Kalman 36 trang thai; LQR: bo qua, xe = 0 */
        for (int r = 0; r < LQGRK_NX; r++) {
            float a = 0.f;
            for (int i = 0; i < LQGRK_NY; i++) a += LQGRK_L[r][i] * inn[i];
            s->xe[r] += a;
        }
    }
    for (int j = 0; j < 6; j++) {             /* rung tung khau (uoc luong) */
        s->rung_khau[j] = s->xh[6 + j] + s->xe[6 + j];
        s->toc_do_rung[j] = s->xh[18 + j] + s->xe[18 + j];
        s->xoan[j] = s->rung_khau[j] - s->xh[j] - s->xe[j];
    }
    if (s->da_tat_hc && s->tat_hc < 1.f) { s->tat_hc += LQGRK_CANH_HS[2]; if (s->tat_hc > 1.f) s->tat_hc = 1.f; }
    const float w_hc = 1.f - s->tat_hc;       /* 1 = LQG day du, 0 = chi con LQR */
    for (int j = 0; j < 6; j++) {             /* LQR */
        float a = 0.f;
        float b = 0.f;
        for (int c = 0; c < LQGRK_NA; c++) { a -= LQGRK_K[j][c] * s->xh[c]; b += LQGRK_K2[j][c] * s->xe[c]; }
        a -= w_hc * b;
        for (int c = 0; c < 6; c++) a += LQGRK_KT[j][c] * tau[c];
        if (lqgrk_duong_da_bu) a = -w_hc * KL_G[j] * (s->xe[j] + KL_TRE * s->xe[12 + j]);     /* C83: phan LQR da nam trong duong lenh */
        if (LQGRK_KHOP_TAT[j]) a = 0.f;
        float du = a - s->u[j];
        const float lim = LQGRK_RATE[j] * LQGRK_TS;
        if (du > lim) du = lim; else if (du < -lim) du = -lim;
        float un = s->u[j] + du;
        if (un > LQGRK_UMAX[j]) un = LQGRK_UMAX[j]; else if (un < -LQGRK_UMAX[j]) un = -LQGRK_UMAX[j];
        if (!(un == un)) un = 0.f;            /* NaN -> 0 (an toan) */
        s->u[j] = un;
        float tg = un / LQGRK_DQ_STEP[j] + u_gon[j];
        const float gh = LQGRK_UMAX[j] / LQGRK_DQ_STEP[j];                       /* tong van trong gioi han cu */
        if (tg > gh) tg = gh; else if (tg < -gh) tg = -gh;
        if (fabsf(tg - (float)s->hold[j]) > LQGRK_HYST) s->hold[j] = (int32_t)lroundf(tg);
        hold_out[j] = s->hold[j];
    }
    if (lqgrk_bu_gon && lqgrk_gon_khop1 && (!lqgrk_hieu_chinh || lqgrk_duong_da_bu)) { hold_out[0] = G1_DRIVER_40MS ? m1_buoc(s, yq[0] / LQGRK_DQ_STEP[0]) : g1_buoc(s, yq[0] / LQGRK_DQ_STEP[0]); hold_out[4] = g5_buoc(s, yq[4] / LQGRK_DQ_STEP[4]); }
    lqgrk_gon.vong++;
}

void lqgrk_du_doan(lqgrk_state_t *s, const int32_t inj_applied[6], const float tau[6], uint8_t apply)
{
    float uap[6], xn[LQGRK_NX];
    for (int j = 0; j < 6; j++) {
        uap[j] = apply ? (float)inj_applied[j] * LQGRK_DQ_STEP[j] : 0.f;
        if (lqgrk_bu_gon && LQGRK_GON_KHOP[j]) {     /* C57: phan khu gon chi lam dong co dung yen dung cho, khong dua vao mo hinh khau */
            const float lq = apply ? s->u[j] : 0.f;
            lqgrk_gon.uap[j] = (uap[j] - lq) / LQGRK_DQ_STEP[j];
            uap[j] = lq;
        }
    }
    if (lqgrk_bu_gon && lqgrk_gon_khop1 && (!lqgrk_hieu_chinh || lqgrk_duong_da_bu)) {         /* phan khu gon khop 1, 5 khong dua vao mo hinh khau */
        g1_da_phat(apply ? inj_applied[0] : 0);
        uap[0] = apply ? s->u[0] : 0.f;
        g5.u[g5.k % 32u] = apply ? (float)(inj_applied[4] - g5.nen) : 0.f; g5.k++; uap[4] = apply ? s->u[4] : 0.f;
    }
    for (int r = 0; r < 24; r++) {
        float a = 0.f;
        for (int c = 0; c < LQGRK_NA; c++) a += LQGRK_AA[r][c] * s->xh[c];
        for (int i = 0; i < 6; i++) a += LQGRK_BA[r][i] * uap[i] + LQGRK_EA[r][i] * tau[i];
        xn[r] = a;
    }
    for (int i = 0; i < 6; i++) { xn[24 + i] = uap[i]; xn[30 + i] = s->xh[i]; }
    memcpy(s->xh, xn, sizeof(xn));
    if (lqgrk_hieu_chinh && !lqgrk_duong_da_bu) {   /* xe(k+1) = A xe(k): khong co dau vao; hang 24..29 = 0 */
        for (int r = 0; r < 24; r++) {
            float a = 0.f;
            for (int c = 0; c < LQGRK_NA; c++) a += LQGRK_AA[r][c] * s->xe[c];
            xn[r] = a;
        }
        for (int i = 0; i < 6; i++) { xn[24 + i] = 0.f; xn[30 + i] = s->xe[i]; }
        memcpy(s->xe, xn, sizeof(xn));
    }
}

void lqgrk_tau_ref(const float a_ref[6], const float v_ref[6], const float dq_ref[6], float tau[6])
{
    for (int j = 0; j < 6; j++) {
        float m = 0.f, gq = 0.f;
        for (int c = 0; c < 6; c++) { m += LQGRK_M0[j][c] * a_ref[c]; gq += LQGRK_G0[j][c] * dq_ref[c]; }
        tau[j] = -(m + LQGRK_B[j] * v_ref[j] + gq + LQGRK_FC[j] * tanhf(v_ref[j] / 0.02f));
    }
}
