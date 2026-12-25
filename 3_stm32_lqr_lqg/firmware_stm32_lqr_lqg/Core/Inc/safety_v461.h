/* safety_v461.h - Logic an toan thuan (khong dung phan cung) cho firmware v461 + LENH 17.
 * Claude 17/12/2026. Kiem tren host: host_test/test_safety.c. Don vi thoi gian: nua mili-giay (0.5 ms),
 * giong bo dem E-STOP cua v461 (TIM6 chay 2 kHz khi dang chay, 1 kHz khi nghi -> dt = 1 hoac 2).
 *
 * 1) alarm_guard : driver bao ALARM lien tuc >= ALARM_TRIP_HALF_MS khi truc dang bat (sau khi on dinh
 *                  ALARM_ENA_SETTLE_HALF_MS) -> chot loi + yeu cau dung. Chi xoa chot khi chan ALARM da sach.
 * 2) commloss    : mat lien lac khi dang chay -> yeu cau giam toc (dung co che PAUSE co san) roi moi stop_now;
 *                  qua COMMLOSS_DECEL_MAX_HALF_MS ma chua dung -> stop_now ngay.
 * 3) ctrl_inj    : xung bu vong kin: gioi han toc do bu moi ms, ep ve 0 khi het hang doi (thao bu), tu ngat
 *                  khi sai so lon bat thuong.
 */
#ifndef SAFETY_V461_H
#define SAFETY_V461_H
#include <stdint.h>

#ifndef ALARM_ENA_SETTLE_HALF_MS
#define ALARM_ENA_SETTLE_HALF_MS 600u   /* 300 ms sau khi bat driver moi xet ALARM */
#endif
#ifndef ALARM_TRIP_HALF_MS
#define ALARM_TRIP_HALF_MS 6u           /* ALARM lien tuc 3 ms -> dung */
#endif
#ifndef COMMLOSS_DECEL_MAX_PVT_HALF_MS
#define COMMLOSS_DECEL_MAX_PVT_HALF_MS 4000u  /* PVT: 2.0 s (J1 0.75 s x pi/2 = 1.18 s, FEED_OVERRIDE 150 % -> 1.77 s) */
#endif
#ifndef COMMLOSS_DECEL_MAX_MOVE_HALF_MS
#define COMMLOSS_DECEL_MAX_MOVE_HALF_MS 8400u /* MOVE: 4.2 s (50 kHz / 20 000 Hz/s x pi/2 = 3.93 s) */
#endif
#define COMMLOSS_DECEL_MAX_HALF_MS COMMLOSS_DECEL_MAX_PVT_HALF_MS

/* ---------------- 1) ALARM driver ---------------- */
typedef struct {
    uint16_t on_half_ms;      /* thoi gian on dinh NHO NHAT trong cac truc dang bat (chi de theo doi) */
    uint16_t on_ax[6];        /* 19/12 (Codex R18#8): thoi gian on dinh RIENG tung truc */
    uint8_t cnt[6];           /* thoi gian ALARM lien tuc moi truc */
    uint8_t trip_mask;        /* truc da chot loi ALARM */
    uint8_t prev_drv;         /* truc da bat o lan goi truoc */
} alarm_guard_t;

/* Tra ve mask truc MOI bi chot trong lan goi nay (0 neu khong). */
static inline uint8_t alarm_guard_step(alarm_guard_t *g, uint8_t alarm_mask, uint8_t drv_mask,
                                       uint8_t drivers_on, uint8_t dt_half_ms, uint8_t stop_mask) {
    if(!drivers_on) {
        g->on_half_ms = 0u; g->prev_drv = 0u;
        for(unsigned i = 0u; i < 6u; i++) { g->cnt[i] = 0u; g->on_ax[i] = 0u; }
        return 0u;
    }
    /* 19/12: moi truc dem on dinh rieng. Bat them J2 chi reset dong ho cua J2, J1 van duoc giam sat. */
    uint16_t on_min = 0xFFFFu;
    uint8_t settled = 0u;
    for(unsigned i = 0u; i < 6u; i++) {
        const uint8_t b = (uint8_t)(1u << i);
        if(!(drv_mask & b)) { g->on_ax[i] = 0u; continue; }
        if(!(g->prev_drv & b)) g->on_ax[i] = 0u;               /* truc vua bat */
        uint32_t on = (uint32_t)g->on_ax[i] + dt_half_ms;
        g->on_ax[i] = (uint16_t)(on > 0xFFFFu ? 0xFFFFu : on);
        if(g->on_ax[i] >= ALARM_ENA_SETTLE_HALF_MS) settled |= b;
        if(g->on_ax[i] < on_min) on_min = g->on_ax[i];
    }
    g->prev_drv = drv_mask;
    g->on_half_ms = (on_min == 0xFFFFu) ? 0u : on_min;
    const uint8_t watch = (uint8_t)(alarm_mask & drv_mask & stop_mask & settled & 0x3Fu);
    uint8_t fresh = 0u;
    for(unsigned i = 0u; i < 6u; i++) {
        const uint8_t b = (uint8_t)(1u << i);
        if(watch & b) {
            uint16_t c = (uint16_t)(g->cnt[i] + dt_half_ms);
            g->cnt[i] = (uint8_t)(c > 255u ? 255u : c);
            if(g->cnt[i] >= ALARM_TRIP_HALF_MS && !(g->trip_mask & b)) fresh |= b;
        } else {
            g->cnt[i] = 0u;
        }
    }
    g->trip_mask |= fresh;
    return fresh;
}
/* Xoa chot chi khi tat ca truc da chot nay hien KHONG con bao ALARM. Tra ve 1 neu da xoa (hoac khong co chot). */
static inline uint8_t alarm_guard_try_clear(alarm_guard_t *g, uint8_t alarm_mask_now) {
    if(g->trip_mask == 0u) return 1u;
    if((alarm_mask_now & g->trip_mask) != 0u) return 0u;
    g->trip_mask = 0u;
    for(unsigned i = 0u; i < 6u; i++) g->cnt[i] = 0u;
    return 1u;
}

/* ---------------- 2) Mat lien lac ---------------- */
enum { COMMLOSS_IDLE = 0u, COMMLOSS_DECEL = 1u, COMMLOSS_DONE = 2u };
enum { COMMLOSS_ACT_NONE = 0u, COMMLOSS_ACT_START_DECEL = 1u, COMMLOSS_ACT_STOP = 2u };
typedef struct { uint8_t state; uint16_t t_half_ms; uint8_t events; } commloss_t;

/* wd_disconnect : dieu kien mat lien lac goc cua v461 (wd_expired && dang co trang thai song).
 * can_decel     : dang chay that (armed && permitted && moving && !paused && !pause_requested).
 * motion_ended  : !moving || paused (da dung han).
 * Tra ve hanh dong cho ISR. Neu khong the giam toc -> STOP ngay nhu v461 goc. */
static inline uint8_t commloss_step(commloss_t *c, uint8_t wd_disconnect, uint8_t can_decel,
                                    uint8_t motion_ended, uint8_t dt_half_ms, uint8_t decel_enabled,
                                    uint16_t max_half_ms) {
    if(!wd_disconnect) {
        if(c->state != COMMLOSS_DECEL) c->state = COMMLOSS_IDLE;
        /* Dang giam toc ma lien lac tro lai: van hoan tat giam toc -> dung (an toan, host phai chay lai). */
        if(c->state != COMMLOSS_DECEL) return COMMLOSS_ACT_NONE;
    }
    switch(c->state) {
    case COMMLOSS_IDLE:
        if(decel_enabled && can_decel) {
            c->state = COMMLOSS_DECEL; c->t_half_ms = 0u;
            if(c->events < 255u) c->events++;
            return COMMLOSS_ACT_START_DECEL;
        }
        c->state = COMMLOSS_DONE;
        return COMMLOSS_ACT_STOP;
    case COMMLOSS_DECEL: {
        uint32_t t = (uint32_t)c->t_half_ms + dt_half_ms;
        c->t_half_ms = (uint16_t)(t > 0xFFFFu ? 0xFFFFu : t);
        if(motion_ended || c->t_half_ms >= max_half_ms) {
            c->state = COMMLOSS_DONE;
            return COMMLOSS_ACT_STOP;
        }
        return COMMLOSS_ACT_NONE;
    }
    default:
        return COMMLOSS_ACT_STOP;  /* giu hanh vi goc: con mat lien lac -> stop_now moi chu ky */
    }
}

/* ---------------- 3) Xung bu vong kin ---------------- */
/* hold: muc bu tuyet doi (buoc) bo dieu khien muon; req_total: tong da yeu cau phat;
 * cap: so buoc toi da moi ms; fade: 1 = het hang doi -> keo bu ve 0. Tra ve so buoc can them lan nay. */
static inline int32_t ctrl_inj_delta(int32_t hold, int32_t req_total, int32_t cap, uint8_t fade) {
    const int32_t target = fade ? 0 : hold;
    int32_t d = target - req_total;
    if(d > cap) d = cap;
    else if(d < -cap) d = -cap;
    return d;
}
/* Ngat vong kin khi sai so bam vuot nguong hoac tong bu vuot tran (khong bao gio xay ra neu dung). */
/* C49 (23/12, nguoi dung yeu cau): che do 1 (LQR) tinh bu tu mo hinh, khong dung encoder -> KHONG ngat bu theo sai so encoder.
 * Che do khac (3 = LQG) giu nguyen. Nguong tong bu, gioi han buoc/ms, ALARM, E-STOP, mat lien lac van ap dung cho moi che do. */
static inline int32_t ctrl_inj_err_giam_sat(uint8_t mode, int32_t err_steps) { return (mode == 1u) ? 0 : err_steps; }
static inline uint8_t ctrl_inj_should_trip(int32_t err_steps, int32_t req_total, int32_t err_trip, int32_t total_max) {
    const int32_t ae = err_steps < 0 ? -err_steps : err_steps;
    const int32_t at = req_total < 0 ? -req_total : req_total;
    return (uint8_t)(ae > err_trip || at > total_max);
}
#endif
