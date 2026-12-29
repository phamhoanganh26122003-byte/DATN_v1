/* canh_rung_v461.h - chặn tự dao động do phần bù theo encoder (29/12/2026).
 *
 * Mọi xung bù, dù tính theo luật nào, đều phải qua ctrl_inj_delta() trong main.c mới tới động cơ. Hàm canh_rung_v461() đặt ngay trước chỗ đó:
 *
 *   1. Khớp 3, chế độ 4 (nút LQG chạy lịch bù sẵn): xung bù = 0. Khớp 3 không còn vòng phản hồi encoder, giống lúc chạy KHÔNG.
 *      Lý do (đo trên robot): 28/12, cùng chữ b, lúc J3 quay trên 3,4 vòng/s thì LQG rung khoảng 18 xung, KHÔNG khoảng 2 xung;
 *      29/12 LQG rung khoảng 17 xung cả khi J3 quay chậm.
 *
 *   2. Khớp 2 và 3, chế độ 3 và 4: canh rung trên 60 Hz của sai lệch encoder. Vượt CR_NGUONG xung (RMS trượt 50 ms) liền CR_CHO ms thì kéo phần bù
 *      của khớp đó về 0 trong CR_VE ms và giữ tắt tới lần đặt chế độ sau. Chế độ 1 (LQR) không dùng encoder nên không canh.
 *
 * Xem bằng debugger: cr_da_cat (bit 1 = khớp 2, bit 2 = khớp 3), cr_tt[j].nl (bình phương RMS, xung). */
#ifndef CANH_RUNG_V461_H
#define CANH_RUNG_V461_H
#include <stdint.h>

#ifndef CR_BU_KHOP3_CHE_DO_4
#define CR_BU_KHOP3_CHE_DO_4 0 /* 0 = tắt phần bù khớp 3 ở chế độ 4. Chỉ đặt 1 khi đã hạ độ lợi bù khớp 3 và thử lại */
#endif

static const float CR_NGUONG = 6.0f;  /* xung RMS. 18 lần chạy lịch của tool ngày 24 và 28/12: khớp 2 cao nhất 3,4; khớp 3 lúc không tự dao động cao nhất 2,5; lúc tự dao động 14-16 */
static const uint16_t CR_CHO = 60u;   /* ms */
static const float CR_VE = 50.0f;     /* ms */
static const float CR_LOC = 0.0198f;  /* trung bình trượt 50 ms, chu kỳ 1 ms */
/* Thông cao Butterworth bậc 2, 60 Hz, chu kỳ 1 ms */
static const float CR_B0 = 0.76560000f, CR_A1 = -1.47548044f, CR_A2 = 0.58691951f;

typedef struct {
    float z1, z2, nl; /* trạng thái lọc, bình phương RMS */
    float tran, buoc; /* sau khi cắt: trần |bù| còn cho phép và mức giảm mỗi ms */
    uint16_t dem;
    uint8_t dau;
} cr_khop_t;

static cr_khop_t cr_tt[6];
static uint32_t cr_tick;
static volatile uint8_t cr_da_cat;

/* Gọi mỗi 1 ms cho từng khớp j = 0..5, đúng thứ tự. bu: xung bù đang định đưa vào; e: encoder - xung lệnh (xung). Trả xung bù được phép dùng. */
static inline int32_t canh_rung_v461(unsigned j, int32_t bu, int32_t e, uint8_t che_do, uint32_t tick)
{
    cr_khop_t *k = &cr_tt[j];
    if (j == 0u) {
        if (tick < cr_tick || tick - cr_tick > 200u) { /* đặt lại chế độ hoặc bài mới: canh lại từ đầu */
            for (unsigned i = 0u; i < 6u; i++) cr_tt[i] = (cr_khop_t){0};
            cr_da_cat = 0u;
        }
        cr_tick = tick;
    }
#if !CR_BU_KHOP3_CHE_DO_4
    if (j == 2u && che_do == 4u) return 0;
#endif
    if ((j != 1u && j != 2u) || (che_do != 3u && che_do != 4u)) return bu;

    const float x = (float)e;
    if (!k->dau) { /* bắt đầu ở trạng thái đứng yên tại x để không có xung giả lúc khởi động */
        k->dau = 1u;
        k->z1 = -CR_B0 * x;
        k->z2 = CR_B0 * x;
    }
    const float y = CR_B0 * x + k->z1;
    k->z1 = -2.0f * CR_B0 * x - CR_A1 * y + k->z2;
    k->z2 = CR_B0 * x - CR_A2 * y;
    k->nl += CR_LOC * (y * y - k->nl);

    const uint8_t bit = (uint8_t)(1u << j);
    if (k->nl <= CR_NGUONG * CR_NGUONG) k->dem = 0u; /* NaN không thoả nên cũng bị đếm rồi cắt */
    else if (k->dem < CR_CHO) k->dem++;
    else if (!(cr_da_cat & bit)) {
        cr_da_cat |= bit;
        k->tran = (float)(bu < 0 ? -bu : bu);
        k->buoc = k->tran / CR_VE;
    }
    if (cr_da_cat & bit) {
        k->tran = k->tran > k->buoc ? k->tran - k->buoc : 0.0f;
        const int32_t t = (int32_t)(k->tran + 0.5f);
        return bu > t ? t : (bu < -t ? -t : bu);
    }
    return bu;
}
#endif
