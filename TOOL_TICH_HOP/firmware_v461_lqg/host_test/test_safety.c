/* Kiem logic safety_v461.h tren host. gcc -O2 -Wall -Wextra -I../Core/Inc test_safety.c -o test_safety */
#include <stdio.h>
#include <string.h>
#include "safety_v461.h"
static int fails = 0, checks = 0;
#define CHECK(c, msg) do { checks++; if(!(c)) { fails++; printf("FAIL: %s (dong %d)\n", msg, __LINE__); } } while(0)

static void test_alarm(void) {
    alarm_guard_t g; memset(&g, 0, sizeof g);
    /* Driver tat: ALARM khong lam gi */
    for(int k = 0; k < 2000; k++) CHECK(alarm_guard_step(&g, 0x3F, 0x3F, 0, 1, 0x3F) == 0, "tat driver khong chot");
    /* Bat driver, ALARM trong 300 ms on dinh: khong chot */
    for(int k = 0; k < 599; k++) CHECK(alarm_guard_step(&g, 0x01, 0x3F, 1, 1, 0x3F) == 0, "trong thoi gian on dinh");
    /* Sau on dinh: xung nhieu 2.5 ms (5 nua-ms) roi het -> khong chot */
    memset(&g, 0, sizeof g);
    for(int k = 0; k < 700; k++) alarm_guard_step(&g, 0, 0x3F, 1, 1, 0x3F);
    for(int k = 0; k < 5; k++) CHECK(alarm_guard_step(&g, 0x04, 0x3F, 1, 1, 0x3F) == 0, "nhieu 2.5 ms khong chot");
    CHECK(alarm_guard_step(&g, 0, 0x3F, 1, 1, 0x3F) == 0 && g.cnt[2] == 0, "het nhieu thi dem ve 0");
    /* ALARM truc 3 lien tuc 3 ms -> chot dung lan thu 6 */
    uint8_t got = 0; int at = -1;
    for(int k = 0; k < 10; k++) { uint8_t r = alarm_guard_step(&g, 0x04, 0x3F, 1, 1, 0x3F); if(r && at < 0) { at = k; got = r; } }
    CHECK(got == 0x04 && at == 5, "chot truc 3 sau 3 ms");
    CHECK(alarm_guard_step(&g, 0x04, 0x3F, 1, 1, 0x3F) == 0, "khong bao lai truc da chot");
    CHECK(g.trip_mask == 0x04, "mask chot");
    /* Chay o 1 kHz (dt=2): 3 lan = 3 ms */
    alarm_guard_t h; memset(&h, 0, sizeof h);
    for(int k = 0; k < 400; k++) alarm_guard_step(&h, 0, 0x3F, 1, 2, 0x3F);
    CHECK(alarm_guard_step(&h, 0x10, 0x3F, 1, 2, 0x3F) == 0, "dt2 lan1");
    CHECK(alarm_guard_step(&h, 0x10, 0x3F, 1, 2, 0x3F) == 0, "dt2 lan2");
    CHECK(alarm_guard_step(&h, 0x10, 0x3F, 1, 2, 0x3F) == 0x10, "dt2 lan3 chot");
    /* Truc khong bat (drv_mask) hoac ngoai stop_mask -> bo qua */
    alarm_guard_t m; memset(&m, 0, sizeof m);
    for(int k = 0; k < 700; k++) alarm_guard_step(&m, 0, 0x3F, 1, 1, 0x3F);
    for(int k = 0; k < 50; k++) CHECK(alarm_guard_step(&m, 0x20, 0x1F, 1, 1, 0x3F) == 0, "truc 6 khong bat");
    for(int k = 0; k < 50; k++) CHECK(alarm_guard_step(&m, 0x02, 0x3F, 1, 1, 0x3D) == 0, "truc 2 ngoai stop_mask");
    /* Xoa chot: con ALARM -> khong xoa; het -> xoa */
    CHECK(alarm_guard_try_clear(&g, 0x04) == 0 && g.trip_mask == 0x04, "khong xoa khi con ALARM");
    CHECK(alarm_guard_try_clear(&g, 0x00) == 1 && g.trip_mask == 0, "xoa khi sach");
    /* Tat driver khong xoa chot */
    alarm_guard_t t; memset(&t, 0, sizeof t);
    for(int k = 0; k < 700; k++) alarm_guard_step(&t, 0, 0x3F, 1, 1, 0x3F);
    for(int k = 0; k < 6; k++) alarm_guard_step(&t, 0x01, 0x3F, 1, 1, 0x3F);
    alarm_guard_step(&t, 0x01, 0x3F, 0, 1, 0x3F);
    CHECK(t.trip_mask == 0x01, "tat driver van giu chot");
}

static void test_alarm_new_axis(void) {
    /* R18#8: truc moi bat sau 1 s van duoc 300 ms on dinh */
    alarm_guard_t g; memset(&g, 0, sizeof g);
    for(int k = 0; k < 2000; k++) CHECK(alarm_guard_step(&g, 0, 0x01, 1, 1, 0x3F) == 0, "J1 bat 1 s");
    for(int k = 0; k < 599; k++) CHECK(alarm_guard_step(&g, 0x02, 0x03, 1, 1, 0x3F) == 0, "J2 moi bat: dang on dinh");
    uint8_t got = 0; for(int k = 0; k < 10; k++) got |= alarm_guard_step(&g, 0x02, 0x03, 1, 1, 0x3F);
    CHECK(got == 0x02, "J2 chot sau khi het on dinh");
    /* 19/12 (Codex R18#8): J1 da on dinh van duoc giam sat trong luc J2 dang on dinh */
    alarm_guard_t q; memset(&q, 0, sizeof q);
    for(int k = 0; k < 2000; k++) alarm_guard_step(&q, 0, 0x01, 1, 1, 0x3F);
    for(int k = 0; k < 100; k++) CHECK(alarm_guard_step(&q, 0, 0x03, 1, 1, 0x3F) == 0, "J2 vua bat");
    int at1 = -1; for(int k = 0; k < 20; k++) { if(alarm_guard_step(&q, 0x01, 0x03, 1, 1, 0x3F) == 0x01 && at1 < 0) at1 = k; }
    CHECK(at1 == 5, "J1 ALARM 3 ms trong luc J2 on dinh -> chot dung 3 ms");
    CHECK(q.on_ax[0] >= 2100 && q.on_ax[1] < 600, "dong ho on dinh rieng tung truc");
    /* Tat bot truc khong reset */
    alarm_guard_t h; memset(&h, 0, sizeof h);
    for(int k = 0; k < 700; k++) alarm_guard_step(&h, 0, 0x03, 1, 1, 0x3F);
    alarm_guard_step(&h, 0, 0x01, 1, 1, 0x3F);
    CHECK(h.on_half_ms >= 600, "tat bot truc khong reset on dinh");
}

static void test_commloss_timeouts(void) {
    commloss_t c; memset(&c, 0, sizeof c);
    commloss_step(&c, 1, 1, 0, 1, 1, COMMLOSS_DECEL_MAX_MOVE_HALF_MS);
    int to = -1; for(int k = 0; k < 20000; k++) if(commloss_step(&c, 1, 0, 0, 1, 1, COMMLOSS_DECEL_MAX_MOVE_HALF_MS) == COMMLOSS_ACT_STOP) { to = k; break; }
    CHECK(to == COMMLOSS_DECEL_MAX_MOVE_HALF_MS - 1, "MOVE timeout 4.2 s");
    CHECK(COMMLOSS_DECEL_MAX_PVT_HALF_MS >= 3600u, "PVT timeout >= 1.8 s (FEED 150 %)");
}

static void test_commloss(void) {
    commloss_t c; memset(&c, 0, sizeof c);
    CHECK(commloss_step(&c, 0, 1, 0, 2, 1, COMMLOSS_DECEL_MAX_HALF_MS) == COMMLOSS_ACT_NONE, "binh thuong");
    /* Mat lien lac khi dang chay -> giam toc */
    CHECK(commloss_step(&c, 1, 1, 0, 1, 1, COMMLOSS_DECEL_MAX_HALF_MS) == COMMLOSS_ACT_START_DECEL, "bat dau giam toc");
    int stop_at = -1;
    for(int k = 0; k < 3000; k++) { uint8_t a = commloss_step(&c, 1, 0, k == 800, 1, 1, COMMLOSS_DECEL_MAX_HALF_MS); if(a == COMMLOSS_ACT_STOP) { stop_at = k; break; } CHECK(a == COMMLOSS_ACT_NONE, "dang giam toc khong lam gi"); }
    CHECK(stop_at == 800, "dung khi da dung han");
    CHECK(commloss_step(&c, 1, 0, 1, 1, 1, COMMLOSS_DECEL_MAX_HALF_MS) == COMMLOSS_ACT_STOP, "sau khi xong: giu stop nhu goc");
    CHECK(commloss_step(&c, 0, 0, 1, 1, 1, COMMLOSS_DECEL_MAX_HALF_MS) == COMMLOSS_ACT_NONE && c.state == COMMLOSS_IDLE, "lien lac tro lai");
    /* Qua thoi gian toi da */
    commloss_t d; memset(&d, 0, sizeof d);
    commloss_step(&d, 1, 1, 0, 1, 1, COMMLOSS_DECEL_MAX_HALF_MS);
    int to = -1;
    for(int k = 0; k < 5000; k++) if(commloss_step(&d, 1, 0, 0, 1, 1, COMMLOSS_DECEL_MAX_HALF_MS) == COMMLOSS_ACT_STOP) { to = k; break; }
    CHECK(to == COMMLOSS_DECEL_MAX_HALF_MS - 1, "het 1.2 s thi stop");
    /* Khong dang chay (dung yen co dien) -> stop ngay nhu goc */
    commloss_t e; memset(&e, 0, sizeof e);
    CHECK(commloss_step(&e, 1, 0, 1, 2, 1, COMMLOSS_DECEL_MAX_HALF_MS) == COMMLOSS_ACT_STOP, "khong chay -> stop ngay");
    /* Tat tinh nang -> stop ngay nhu goc */
    commloss_t f; memset(&f, 0, sizeof f);
    CHECK(commloss_step(&f, 1, 1, 0, 2, 0, COMMLOSS_DECEL_MAX_HALF_MS) == COMMLOSS_ACT_STOP, "tat giam toc -> stop ngay");
    /* Lien lac tro lai giua chung giam toc: van hoan tat roi dung */
    commloss_t g; memset(&g, 0, sizeof g);
    commloss_step(&g, 1, 1, 0, 1, 1, COMMLOSS_DECEL_MAX_HALF_MS);
    CHECK(commloss_step(&g, 0, 1, 0, 1, 1, COMMLOSS_DECEL_MAX_HALF_MS) == COMMLOSS_ACT_NONE, "lien lac lai: van giam toc");
    CHECK(commloss_step(&g, 0, 0, 1, 1, 1, COMMLOSS_DECEL_MAX_HALF_MS) == COMMLOSS_ACT_STOP, "roi dung");
}

static void test_inj(void) {
    CHECK(ctrl_inj_delta(10, 0, 4, 0) == 4, "gioi han +");
    CHECK(ctrl_inj_delta(-10, 0, 4, 0) == -4, "gioi han -");
    CHECK(ctrl_inj_delta(3, 1, 4, 0) == 2, "phan con lai");
    CHECK(ctrl_inj_delta(50, 30, 4, 1) == -4, "thao bu ve 0");
    CHECK(ctrl_inj_delta(50, 2, 4, 1) == -2, "thao het");
    /* Mo phong: hold nhay 100, cap 4 -> 25 ms dat; fade -> 25 ms ve 0 */
    int32_t tot = 0; int k;
    for(k = 0; k < 100 && tot != 100; k++) tot += ctrl_inj_delta(100, tot, 4, 0);
    CHECK(tot == 100 && k == 25, "dat 100 sau 25 ms");
    for(k = 0; k < 100 && tot != 0; k++) tot += ctrl_inj_delta(100, tot, 4, 1);
    CHECK(tot == 0 && k == 25, "ve 0 sau 25 ms");
    CHECK(ctrl_inj_should_trip(501, 0, 500, 1000) == 1, "trip sai so");
    CHECK(ctrl_inj_should_trip(-501, 0, 500, 1000) == 1, "trip sai so am");
    CHECK(ctrl_inj_should_trip(10, 1001, 500, 1000) == 1, "trip tong");
    CHECK(ctrl_inj_should_trip(500, 1000, 500, 1000) == 0, "bien khong trip");
}

int main(void) {
    test_alarm(); test_alarm_new_axis(); test_commloss(); test_commloss_timeouts(); test_inj();
    printf("%d kiem tra, %d loi\n", checks, fails);
    return fails ? 1 : 0;
}
