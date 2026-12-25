/* Xem lqr_lqg_ghep.h. Loi tinh K, K2, Kalman: lqg_rung_khau_v461.c/.h (he so sinh tu dong tu Python/MATLAB). */
#include "../Inc/lqr_lqg_ghep.h"
#include "../Inc/lqg_rung_khau_v461.h"
#include <math.h>
#include <string.h>

/* Giong anh B cua tool: toc do phat xung bu toi da (buoc/ms), nguong tu ngat. KHONG noi rong. */
static const float   GHEP_CAP_MS[GHEP_AXES]   = {2.f, 4.f, 5.f, 4.f, 4.f, 1.f};
static const int32_t GHEP_ERR_TRIP[GHEP_AXES] = {325, 941, 1323, 554, 371, 65};
static const int32_t GHEP_U_TRIP[GHEP_AXES]   = {140, 448, 640, 255, 163, 10};
#define GHEP_BAM_CONSUMED 0.10f     /* keo vi tri bu noi bo ve so xung thuc phat */
#define GHEP_VUNG_CHET    0.25f     /* buoc: khong phat trim nho hon */
#define GHEP_Q46_MOI_MS   175921860444.16f /* 2^46 / 400 slot : 1 buoc/ms */

static lqgrk_state_t g_st;
static int32_t g_ref0[GHEP_AXES], g_nom_truoc[GHEP_AXES];
static int64_t g_e0[GHEP_AXES], g_enc_truoc[GHEP_AXES];
static float   g_p[GHEP_AXES], g_p_truoc[GHEP_AXES], g_d[GHEP_AXES], g_tau[GHEP_AXES];
static uint8_t g_moc, g_ngat, g_enc_mat;

static float kep(float v, float lim) { return (v > lim) ? lim : ((v < -lim) ? -lim : v); }

void ghep_reset(void)
{
    lqgrk_reset(&g_st);
    memset(g_p, 0, sizeof g_p); memset(g_p_truoc, 0, sizeof g_p_truoc); memset(g_d, 0, sizeof g_d);
    memset(g_tau, 0, sizeof g_tau);
    g_moc = 0u; g_ngat = 0u; g_enc_mat = 0u;
}

uint8_t ghep_con_du(void)
{
    for (unsigned i = 0u; i < GHEP_AXES; i++) if (fabsf(g_p[i]) > 0.5f || g_d[i] != 0.f) return 1u;
    return 0u;
}

void ghep_step_1khz(const int32_t nom[GHEP_AXES], const int64_t enc_rel[GHEP_AXES], const int32_t consumed[GHEP_AXES],
                    const float v_ref[GHEP_AXES], const float a_ref[GHEP_AXES], uint8_t phat, uint8_t cho_phep,
                    uint8_t dung_enc, uint8_t dt_ticks, int64_t trim_q46[GHEP_AXES])
{
    const float n_dt = (float)((dt_ticks < 1u) ? 1u : ((dt_ticks > 8u) ? 8u : dt_ticks));
    /* Vi tri bu noi bo bam theo xung thuc phat (tre ~1 ms) -> khong troi khi vong chinh bi tre. */
    for (unsigned i = 0u; i < GHEP_AXES; i++) g_p[i] += GHEP_BAM_CONSUMED * ((float)consumed[i] - g_p_truoc[i]);

    if (!cho_phep) {                    /* mach an toan khoa: khong phat gi, lan chay sau lay lai moc */
        for (unsigned i = 0u; i < GHEP_AXES; i++) { trim_q46[i] = 0; g_d[i] = 0.f; g_p[i] = g_p_truoc[i] = (float)consumed[i]; }
        g_moc = 0u;
        return;
    }
    if (phat && !g_moc) {               /* bat dau quy dao: lay moc sai so (bo lech tinh cua encoder va driver) */
        lqgrk_reset(&g_st);
        g_ngat = 0u; g_enc_mat = 0u; g_moc = 1u;
        for (unsigned i = 0u; i < GHEP_AXES; i++) {
            g_ref0[i] = g_nom_truoc[i] = nom[i];
            g_enc_truoc[i] = enc_rel[i];
            g_e0[i] = enc_rel[i] - (int64_t)nom[i];
        }
    }
    float dich[GHEP_AXES] = {0.f};
    if (phat && g_moc) {
        const unsigned nk = (unsigned)n_dt;
        for (unsigned k = 1u; k <= nk; k++) {      /* vong chinh tre dt ms: chay bu du dt buoc, noi suy tuyen tinh */
            const float f = (float)k / n_dt;
            float dq[GHEP_AXES], yq[GHEP_AXES], yw[GHEP_AXES] = {0.f};
            int32_t hold[GHEP_AXES], bu[GHEP_AXES];
            for (unsigned i = 0u; i < GHEP_AXES; i++) {
                const float rel = (float)(g_nom_truoc[i] - g_ref0[i]) + f * (float)(nom[i] - g_nom_truoc[i]);
                const float er  = (float)(g_enc_truoc[i] - g_e0[i] - (int64_t)g_ref0[i]) + f * (float)(enc_rel[i] - g_enc_truoc[i]) - rel;
                if (fabsf(er) > (float)GHEP_ERR_TRIP[i]) g_enc_mat = 1u;   /* encoder/robot lech qua lon: bo phan encoder */
                dq[i] = rel * LQGRK_DQ_STEP[i];
                yq[i] = er * LQGRK_DQ_STEP[i];
                bu[i] = (int32_t)lroundf(g_p[i]);
            }
            lqgrk_hieu_chinh = (uint8_t)(dung_enc && !g_enc_mat);
            if (!lqgrk_hieu_chinh) memset(g_st.xe, 0, sizeof g_st.xe);     /* LQR, hoac LQG mat encoder -> con LQR */
            lqgrk_tau_ref(a_ref, v_ref, dq, g_tau);
            lqgrk_dat_tham_chieu(&g_st, dq);
            lqgrk_capnhat(&g_st, yq, yw, g_tau, hold);
            lqgrk_du_doan(&g_st, bu, g_tau, 1u);
            for (unsigned i = 0u; i < GHEP_AXES; i++) dich[i] = (float)hold[i];
        }
        for (unsigned r = 0u; r < LQGRK_NX; r++) if (!isfinite(g_st.xh[r]) || !isfinite(g_st.xe[r])) { g_ngat = 1u; }
        for (unsigned i = 0u; i < GHEP_AXES; i++) if (fabsf(g_p[i]) > (float)GHEP_U_TRIP[i]) g_ngat = 1u;
        if (g_ngat) { lqgrk_reset(&g_st); memset(dich, 0, sizeof dich); }
    } else {
        g_moc = 0u;                     /* het quy dao: dich = 0 -> thao bu ve 0 */
    }
    for (unsigned i = 0u; i < GHEP_AXES; i++) {
        float d = kep(dich[i] - g_p[i], GHEP_CAP_MS[i]);
        if (fabsf(d) < GHEP_VUNG_CHET) d = 0.f;
        g_d[i] = d;
        g_p_truoc[i] = g_p[i];
        g_p[i] += d;
        trim_q46[i] = (int64_t)(d * GHEP_Q46_MOI_MS);
        g_nom_truoc[i] = nom[i]; g_enc_truoc[i] = enc_rel[i];
    }
}

void ghep_get_diag(ghep_diag_t *d)
{
    for (unsigned i = 0u; i < GHEP_AXES; i++) {
        d->u_buoc[i] = g_p[i];
        d->v_bu_do_s[i] = g_d[i] * 1000.f * LQGRK_DQ_STEP[i] * 57.29577951f;
        d->rung_do[i] = g_st.rung_khau[i] * 57.29577951f;
        d->tau_nm[i] = g_tau[i];
    }
    d->ngat = (uint8_t)(g_ngat | (uint8_t)(g_enc_mat << 1));
    d->ma = LQGRK_DESIGN_ID;
}
