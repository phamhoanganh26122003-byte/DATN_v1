/* LQR / LQG ghep 6 khop cho firmware LQR-ENC (v523) - 23/12/2026.
 *
 * Mot bo bu duy nhat:  u = -K*x_m - K2*x_e + KT*tau   (buoc xung, cong vao STEP qua duong trim co san cua firmware)
 *   LQR_MODE_GHEP_LQR (5): x_m du bao tu mo hinh + quy dao, KHONG dung encoder (x_e = 0).
 *   LQR_MODE_GHEP_LQG (6): them x_e = Kalman tren phan du GOC + VAN TOC encoder da canh tre driver. Khong IMU.
 *
 * Chong chong tin hieu (xem README muc "Chong chong tin hieu"):
 *   - Khi mode 5/6: Deep-LQR, DOB, notch, shaper va res-guard cua lqr_enc_vib deu TAT -> chi con mot nguon trim.
 *   - Driver HBS57 tu khep vong vi tri; bo bu KHONG keo sai so vi tri tinh (bo phan < 1 Hz cua phan du) nen hai vong
 *     khong gianh nhau; phan du duoc canh dung tre lenh -> encoder tung khop.
 *   - Toc do doi u = dung toc do phat xung bu; mo hinh dung xung THUC PHAT (khong dung xung yeu cau).
 *   - Het quy dao: keo u ve 0, vi tri cuoi dung bang vi tri lenh goc. */
#ifndef LQR_LQG_GHEP_H
#define LQR_LQG_GHEP_H
#include <stdint.h>
#define GHEP_AXES 6u
#define GHEP_PPR  4000u          /* he so K tinh cho 4000 xung/vong va 4000 dem/vong */
typedef struct {
    float    u_buoc[GHEP_AXES];      /* xung bu dang phat (buoc) */
    float    v_bu_do_s[GHEP_AXES];   /* toc do bu (do/s, truc khau) */
    float    rung_do[GHEP_AXES];     /* lech goc khau uoc luong (do) */
    float    tau_nm[GHEP_AXES];      /* mo-men tham chieu cua mo hinh */
    uint8_t  ngat;                   /* 1: tu ngat (sai so qua lon / NaN) -> u ve 0 toi lan chay sau */
    uint32_t ma;                     /* LQGRK_DESIGN_ID */
} ghep_diag_t;
void ghep_reset(void);
/* Goi 1 kHz. nom: xung quy dao goc (khong gom bu); enc_rel: dem encoder tu HOME; consumed: xung bu da phat that;
 * v_ref/a_ref (rad/s, rad/s2): quy dao dang phat; phat: 1 khi con quy dao; cho_phep: 1 khi mach an toan OK;
 * dung_enc: 1 = LQG, 0 = LQR. trim_q46: toc do trim ra (Q46 buoc / 2,5 us). */
void ghep_step_1khz(const int32_t nom[GHEP_AXES], const int64_t enc_rel[GHEP_AXES], const int32_t consumed[GHEP_AXES],
                    const float v_ref[GHEP_AXES], const float a_ref[GHEP_AXES], uint8_t phat, uint8_t cho_phep,
                    uint8_t dung_enc, uint8_t dt_ticks, int64_t trim_q46[GHEP_AXES]);
uint8_t ghep_con_du(void);           /* 1: con xung bu chua thao ve 0 */
void ghep_get_diag(ghep_diag_t *d);
#endif
