/*
 * main.c - Chương trình điều khiển robot viết thư pháp 6 bậc tự do, STM32H723ZG
 *
 * Tác giả bản này : Phạm Hoàng Anh, đồ án tốt nghiệp.
 * Nguồn gốc       : viết tiếp trên firmware robot v461 của Nvtalibaba (github.com/Nvtalibaba/DATN), được tác giả cho phép dùng.
 *   Phần nền v461 : bộ phát xung TIM8 + DMA, quỹ đạo PVT, giao thức UART, HOME / PAUSE / STOP, dừng khẩn, phanh.
 *   Phần đồ án    : giảm rung LQR/LQG 1 kHz có vòng kín bù xung; dừng khi driver báo ALARM; mất liên lạc thì giảm tốc êm rồi
 *                   mới dừng; watchdog 2 s; các khung 0x30, 0x31, 0x96, 0x97.
 *   Cuối chú thích mỗi hàm có ghi [v461: tên hàm gốc], [v461: tên hàm gốc, đồ án sửa] hoặc [đồ án].
 *
 * ---------------------------------------------------------------------------------------------------------------------------
 * CÁCH HOẠT ĐỘNG
 *
 *   máy tính --UART--> khung_tach --> xu_ly_lenh --> hàng đợi 64 đoạn --> nap_nua_dem(_pvt) --DMA--> chân STEP/DIR --> driver
 *                                                                              ^
 *   encoder 6 trục --TIM6 1 kHz--> dieu_khien_1khz (LQR / LQG) --xung bù-------+
 *
 *   Ngắt (ưu tiên 0 chạy trước)            Chu kỳ            Việc
 *   0  EXTI0_IRQHandler                    khi nhấn nút      cắt xung ngay khi dừng khẩn
 *   0  DMA1_Stream4_IRQHandler             320 µs            tính trước nửa bộ đệm xung
 *   1  TIM6_DAC_IRQHandler                 0,5 hoặc 1 ms     giám sát an toàn, đọc encoder, LQR/LQG
 *   2  USART1, DMA2 Stream0/1              theo dữ liệu      thu phát UART
 *   -  main()                              liên tục          tách khung, xử lý lệnh, gửi STATUS
 *
 * ---------------------------------------------------------------------------------------------------------------------------
 * SƠ ĐỒ CHÂN
 *
 *   Trục   STEP   DIR   ENA (thấp = bật)   ALM (thấp = lỗi)   Encoder A / B     Bộ đếm
 *   1      PE9    PD0   PE2                PF2                PA8  / PE11       TIM1  (16 bit)
 *   2      PB4    PD1   PE6                PF3                PA15 / PB3        TIM2  (32 bit)
 *   3      PD12   PD3   PE7                PF4                PA6  / PA7        TIM3  (16 bit)
 *   4      PA0    PD4   PE8                PF5                PB6  / PB7        TIM4  (16 bit)
 *   5      PC6    PD5   PE10               PE13               PF0  / PF1        TIM23 (32 bit)
 *   6      PE5    PD6   PE12               PE14               PF11 / PF12       TIM24 (32 bit)
 *
 *   Phanh PB14 (cao = nhả)    Dừng khẩn PC0 (cao = bình thường, thấp = nhấn hoặc đứt dây)    UART PA9 phát, PA10 thu
 *   Động cơ 4000 xung/vòng, encoder 1000 vạch × 4 = 4000 đếm/vòng: 1 đếm = 1 xung.
 *
 * ---------------------------------------------------------------------------------------------------------------------------
 * GIAO THỨC UART 460800 8N1, số nhiều byte đều little-endian
 *
 *   Khung: A5 5A | loại | seq | độ dài u16 | dữ liệu 0..128 byte | CRC16-CCITT (đầu 0xFFFF, tính từ byte loại)
 *
 *   Mã    Lệnh                   Dữ liệu (byte)                                     Việc
 *   1     PING                   0                                                  báo còn liên lạc
 *   2     ARM                    1: 1 bật, 0 dừng                                   nút ON
 *   3     HOME                   0 hoặc 24: 6 × i32 xung                            lấy vị trí hiện tại làm gốc
 *   4     MOVE                   28: u32 µs, 6 × i32 đích; 16: 6 × i16 dời, u32 µs  chạy đoạn thẳng đều
 *   5     STOP                   0                                                  dừng ngay, xóa chốt nếu hết lỗi
 *   9     DMA_TEST               0                                                  kiểm đường phát xung (robot đang tắt)
 *   10    DIAGNOSTIC             0                                                  hỏi khung chẩn đoán
 *   11    ENABLE                 1: mặt nạ 6 bit                                    bật driver từng trục
 *   12    APP_VERSION_QUERY      0                                                  hỏi phiên bản (trả khung 13)
 *   14    BENCH                  1: 0, 1, 2                                         thử trên bàn khi chưa nghiệm thu
 *   15    PAUSE                  24: 6 × u32 xung/s²                                giảm tốc êm rồi dừng giữa đường
 *   16    RESUME                 0                                                  chạy tiếp
 *   17    CLEAR_HELD             0                                                  bỏ phần đường còn lại khi đang tạm dừng
 *   18    BRAKE                  1: 1 nhả, 0 đóng                                   phanh
 *   19    BYPASS                 1: 1 bỏ qua, 0 xét lại                             nút dừng khẩn (chỉ dùng khi thử)
 *   0x26  PVT                    52: u32 slot, 6 × i32 Δp, 6 × i16 v0, 6 × i16 v1   một đoạn quỹ đạo bậc 3
 *   0x27  SET_BAUD               4: 460800, 921600 hoặc 2000000                     đổi tốc độ UART
 *   0x28  FEED_OVERRIDE          2: 50..1500 phần nghìn                             tốc độ chạy
 *   0x29  PVT_BATCH              40 × (1..3)                                        nhiều đoạn PVT trong một khung
 *   0x2A  PVT_Q46                124: hệ số tính sẵn                                đoạn PVT, STM32 chỉ kiểm lại
 *   0x2B  STREAM_SEQ_LOCK        0..2                                               bật kiểm thứ tự khung chuyển động
 *   0x2D  GET_DISCONNECT_POSE    0                                                  vị trí lúc mất kết nối (trả khung 0x95)
 *   0x2E  CLEAR_DISCONNECT_POSE  0                                                  xóa vị trí đó
 *   0x30  CTRL_MODE              2-3: chế độ, vòng kín, gửi 0x97                    0 không bù, 1 LQR, 3 LQG
 *   0x31  CTRL_STATUS            0                                                  trạng thái bộ điều khiển (trả khung 0x96)
 *
 *   STM32 gửi về: 6 STATUS (57 byte, mỗi 10-20 ms), 7 ACK, 8 NACK (1 byte lý do), 10 chẩn đoán (mỗi giây), 13 phiên bản,
 *   0x95 vị trí lúc mất kết nối, 0x96 trạng thái LQR/LQG, 0x97 số liệu 1 kHz.
 *
 * ---------------------------------------------------------------------------------------------------------------------------
 * KHI NÀO ROBOT TỰ DỪNG
 *
 *   Dừng khẩn (PC0)              cắt xung và ENA ngay, chốt lại; nhả nút rồi gửi STOP để xóa chốt
 *   Driver báo ALARM 3 ms        dừng ngay, chốt trục lỗi; hết lỗi thì gửi STOP để xóa chốt (xét từ 300 ms sau khi bật driver)
 *   Mất liên lạc quá 200 ms      đang chạy thì giảm tốc êm rồi dừng, đứng yên thì dừng ngay; vị trí được lưu lại
 *   DMA lỗi hoặc đứng 2 ms       dừng ngay
 *   Encoder lệch quá 2^31 đếm    dừng ngay
 *   Vòng lặp chính treo 2 s      watchdog khởi động lại chip
 *
 *   Mọi lần dừng: phanh đóng ngay, ENA giữ thêm 25 ms cho phanh kẹp (riêng dừng khẩn cắt luôn). Muốn chạy lại phải nhả phanh,
 *   ARM và HOME lại từ đầu.
 *
 * ---------------------------------------------------------------------------------------------------------------------------
 * MỤC LỤC (tìm "MỤC n.")
 *
 *    1. CẤU HÌNH, MÃ LỆNH, LÝ DO NACK
 *    2. HÀM NỀN: KHÓA NGẮT, THAO TÁC BỘ NHỚ TRONG ITCM
 *    3. KHUNG TRUYỀN UART: CRC16, ĐÓNG GÓI, TÁCH KHUNG
 *    4. TOÁN QUỸ ĐẠO PVT, SỐ NGUYÊN Q17.46
 *    5. KHỐI TĂNG TỐC TRONG CHIP: CRC, CORDIC, FMAC, ADC3
 *    6. HẰNG SỐ CHUYỂN ĐỘNG, SƠ ĐỒ CHÂN, BIẾN TRẠNG THÁI
 *    7. AN TOÀN: ALARM, DỪNG KHẨN, ĐIỀU KIỆN CHẠY, ENA
 *    8. DỪNG BỘ PHÁT XUNG, DỪNG NGAY
 *    9. KHỞI ĐỘNG: XUNG NHỊP, BỘ NHỚ, CACHE, NGOẠI VI
 *   10. THU PHÁT UART BẰNG DMA, NGẮT DỪNG KHẨN
 *   11. ĐIỀU KHIỂN GIẢM RUNG LQR / LQG 1 kHz (phần của đồ án)
 *   12. NGẮT GIÁM SÁT AN TOÀN TIM6
 *   13. HÀNG GỬI UART
 *   14. TỐC ĐỘ CHẠY (FEED): TĂNG GIẢM TỐC THEO ĐƯỜNG CONG S
 *   15. TRẢ LỜI, ENCODER, TIM8, WATCHDOG, STATUS
 *   16. PHÁT XUNG STEP/DIR: PVT VÀ MOVE
 *   17. NHẬN ĐOẠN PVT VÀO HÀNG ĐỢI
 *   18. XỬ LÝ LỆNH TỪ MÁY TÍNH
 *   19. SỐ LIỆU GỬI ĐỊNH KỲ: 1 kHz VÀ CHẨN ĐOÁN
 *   20. KHỞI ĐỘNG VÀ VÒNG LẶP CHÍNH
 *
 * Biên dịch: bash build/build_arm_gcc.sh out, hoặc Import dự án vào STM32CubeIDE rồi Build.
 * Đừng bấm Generate Code trong ENCODER.ioc: CubeMX sẽ ghi đè file này.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "stm32h7xx_hal.h"
#include "robot_app_version.h" /* số phiên bản, sửa ở một chỗ duy nhất */
#include "lenh17_config.h"     /* công tắc vòng kín LQR/LQG */
#include "safety_v461.h"       /* logic ALARM, mất liên lạc, giới hạn xung bù */

/* ===========================================================================================================================
 * MỤC 1. CẤU HÌNH, MÃ LỆNH, LÝ DO NACK
 * ========================================================================================================================== */
#define ROBOT_MAX_PAYLOAD 128u
#define ROBOT_FRAME_MAX   136u /* 6 byte đầu + 128 byte dữ liệu + 2 byte CRC */
#define ROBOT_FW_VERSION  10u  /* byte cuối của STATUS, máy tính dùng để kiểm giao thức */
#ifndef BENCH_LOOPBACK_SELF_TEST
#define BENCH_LOOPBACK_SELF_TEST 1 /* 1 = đo sai lệch chu kỳ ngắt phát xung, xem bằng debugger */
#endif
#ifndef ROBOT_COMMISSIONED
#define ROBOT_COMMISSIONED 1 /* 1 = mạch đã nghiệm thu điện và cơ; 0 = mọi chân điều khiển để ở chế độ vào */
#endif
#ifndef ROBOT_PIN_BENCH_ALLOWED
#define ROBOT_PIN_BENCH_ALLOWED 1 /* khi chưa nghiệm thu: cho xuất STEP/DIR ra chân để đo, ENA vẫn tắt */
#endif

enum robot_type {
    ROBOT_PING = 1,
    ROBOT_ARM = 2,
    ROBOT_HOME = 3,
    ROBOT_MOVE = 4,
    ROBOT_STOP = 5,
    ROBOT_STATUS = 6,
    ROBOT_ACK = 7,
    ROBOT_NACK = 8,
    ROBOT_DMA_TEST = 9,
    ROBOT_DIAGNOSTIC = 10,
    ROBOT_ENABLE = 11,
    ROBOT_APP_VERSION_QUERY = 12,
    ROBOT_APP_VERSION_REPLY = 13,
    ROBOT_BENCH = 14,
    ROBOT_PAUSE = 15,
    ROBOT_RESUME = 16,
    ROBOT_CLEAR_HELD = 17,
    ROBOT_BRAKE = 18,
    ROBOT_BYPASS = 19,
    ROBOT_PVT = 0x26,
    ROBOT_SET_BAUD = 0x27,
    ROBOT_FEED_OVERRIDE = 0x28,
    ROBOT_PVT_BATCH = 0x29,
    ROBOT_PVT_Q46 = 0x2A,
    ROBOT_STREAM_SEQ_LOCK = 0x2B,
    ROBOT_GET_DISCONNECT_POSE = 0x2D,
    ROBOT_CLEAR_DISCONNECT_POSE = 0x2E,
    ROBOT_CTRL_MODE = 0x30,
    ROBOT_CTRL_STATUS = 0x31,
    ROBOT_DISCONNECT_POSE = 0x95,
    ROBOT_CTRL_STATUS_REPLY = 0x96,
    ROBOT_CTRL_TLM = 0x97
};

#define ROBOT_CTRL_STATUS_LEN 86u /* độ dài dữ liệu khung 0x96 */

/* Lý do trong khung NACK; bảng chữ tương ứng nằm ở modules/protocol.py của giao diện. */
enum ma_nack {
    NACK_SAI_KHUNG = 1,       /* sai độ dài hoặc giá trị */
    NACK_SAI_TRANG_THAI = 2,  /* chưa ARM, phanh chưa nhả, đang chạy, driver trục đó chưa bật... */
    NACK_SAI_THOI_GIAN = 3,   /* thời gian đoạn ngoài khoảng cho phép; 0x30: chế độ 0 không có vòng kín */
    NACK_HANG_DOI_DAY = 4,    /* hàng đợi đầy; 0x30: robot đang chạy, chưa đổi chế độ được */
    NACK_QUA_TOC_DO = 5,      /* vượt tốc độ hoặc hệ số PVT không khớp */
    NACK_LENH_LA = 6,         /* không có lệnh này */
    NACK_QUA_GIA_TOC = 7,     /* MOVE: tốc độ nhảy quá nhiều so với đoạn trước */
    NACK_LOI_DMA = 8,         /* bộ phát xung không khởi động được */
    NACK_CHUA_NGHIEM_THU = 9, /* ROBOT_COMMISSIONED = 0 */
    NACK_SAI_THU_TU = 10      /* mất khung ở giữa khi đang bật STREAM_SEQ_LOCK */
};

/* Công tắc an toàn, mặc định đều bật. Muốn tắt thì đặt ở lenh17_config.h. */
#ifndef ROBOT_CTRL_ALLOW_APPLY
#define ROBOT_CTRL_ALLOW_APPLY 1 /* 1 = cho phép vòng kín; dù vậy lúc khởi động luôn ở chế độ 0, không bù */
#endif
#ifndef ROBOT_SAFETY_ALARM_STOP
#define ROBOT_SAFETY_ALARM_STOP 1 /* driver báo ALARM liên tục 3 ms khi đang bật thì chốt lỗi và dừng */
#endif
#ifndef ROBOT_ALARM_STOP_MASK
#define ROBOT_ALARM_STOP_MASK 0x3Fu /* trục nào được xét ALARM; bỏ bit của trục chưa nối dây ALM */
#endif
#ifndef ROBOT_SAFETY_COMMLOSS_DECEL
#define ROBOT_SAFETY_COMMLOSS_DECEL 1 /* mất liên lạc khi đang chạy thì giảm tốc êm rồi mới dừng */
#endif

/* Gia tốc giảm tốc khi mất liên lạc, xung/s² từng trục = gia tốc an toàn của động cơ (vòng/s²) × 4000 xung/vòng. */
static const uint32_t commloss_gia_toc_hz_s[6] = {24000u, 100000u, 120000u, 120000u, 116000u, 16000u};
static alarm_guard_t alarm_canh;
static commloss_t commloss;
static volatile uint8_t dk_vua_bi_dung = 0u; /* dung_ngay() bật; bộ LQR/LQG thấy thì xóa bù và tắt vòng kín */

typedef struct {
    uint8_t type, seq;
    uint16_t len;
    uint8_t payload[ROBOT_MAX_PAYLOAD];
} khung_t;

typedef struct {
    uint8_t data[ROBOT_FRAME_MAX]; /* phần khung chưa nhận đủ */
    uint16_t len;                  /* số byte đang giữ trong data */
    uint32_t bad;                  /* số lần gặp byte rác, độ dài sai hoặc CRC sai */
} giai_khung_t;

typedef bool (*khi_co_khung_t)(const khung_t *frame, void *ctx);
uint16_t crc16_tinh(const uint8_t *data, size_t n);
size_t khung_dong_goi(uint8_t type, uint8_t seq, const uint8_t *payload, size_t n, uint8_t *out, size_t capacity);
void khung_tach(giai_khung_t *d, const uint8_t *data, size_t n, khi_co_khung_t callback, void *ctx);

/* ===========================================================================================================================
 * MỤC 2. HÀM NỀN: KHÓA NGẮT, THAO TÁC BỘ NHỚ TRONG ITCM
 * ========================================================================================================================== */
#define ROBOT_LIKELY(x)    __builtin_expect(!!(x), 1)
#define ROBOT_UNLIKELY(x)  __builtin_expect(!!(x), 0)
#define ROBOT_MAYBE_UNUSED __attribute__((unused))
/* Hàm đặt trong ITCM: CPU đọc lệnh không phải chờ Flash. Bản NOLOOP cấm GCC tự đổi vòng lặp thành memset/memcpy ở Flash. */
#define ROBOT_ITCM_FUNC   __attribute__((section(".itcm_text"), optimize("O3")))
#define ROBOT_ITCM_NOLOOP __attribute__((section(".itcm_text"), optimize("O3", "no-tree-loop-distribute-patterns")))
typedef uint32_t __attribute__((__may_alias__)) u32_alias_t;
typedef uint64_t __attribute__((__may_alias__)) u64_alias_t;
#define ROBOT_COMPILER_BARRIER() __asm__ volatile("" ::: "memory")

/* Số u16 little-endian nằm ở byte thứ k của p. */
#define U16_LE(p, k) ((uint16_t)(p)[k] | ((uint16_t)(p)[(k) + 1u] << 8u))
/* Đợi một luồng DMA tắt hẳn, có giới hạn số vòng để không treo. */
#define DMA_DOI_TAT(luong)                                                  \
    for (uint32_t n = 0u; n < 20000u && ((luong)->CR & DMA_SxCR_EN); n++) { \
        __NOP();                                                            \
    }

/* Khóa toàn bộ ngắt và trả về PRIMASK cũ. Luôn đi cặp với mo_ngat() bằng đúng giá trị đó, nên lồng nhau được:
 * hàm con mở khóa không làm mất vùng khóa của hàm gọi. [đồ án] */
static inline __attribute__((always_inline)) uint32_t khoa_ngat(void) {
    const uint32_t luu = __get_PRIMASK();
    __disable_irq();
    return luu;
}

/* Trả PRIMASK về trạng thái trước khi khóa. [đồ án] */
static inline __attribute__((always_inline)) void mo_ngat(uint32_t luu) { __set_PRIMASK(luu); }

/* Các hàm itcm_* thay cho memset/memcpy của thư viện C: nằm trong ITCM (đọc lệnh không phải chờ) và không gọi ra Flash,
 * nên ngắt phát xung có thời gian chạy ổn định. Hàm này xóa `n` byte về 0, tự căn 8 byte. [v461: itcm_zero_bytes] */
ROBOT_MAYBE_UNUSED ROBOT_ITCM_NOLOOP static inline void itcm_xoa(void *dst, size_t n) {
    ROBOT_COMPILER_BARRIER();
    uintptr_t addr = (uintptr_t)dst;
    uint8_t *p = (uint8_t *)dst;
    while (n > 0u && (addr & 7u) != 0u) {
        *p++ = 0u;
        addr++;
        n--;
    }
    u64_alias_t *w64 = (u64_alias_t *)(void *)p;
    while (n >= 8u) {
        *w64++ = 0ULL;
        n -= 8u;
    }
    p = (uint8_t *)w64;
    while (n > 0u) {
        *p++ = 0u;
        n--;
    }
    ROBOT_COMPILER_BARRIER();
}

/* Điền `words` từ 32 bit bằng `val`, mỗi lần ghi 64 bit. `dst` phải căn 8 byte. [v461: itcm_fill_u32_64] */
ROBOT_MAYBE_UNUSED ROBOT_ITCM_NOLOOP static inline void itcm_dien_u32(uint32_t *dst, uint32_t val, unsigned words) {
    ROBOT_COMPILER_BARRIER();
    const uint64_t pair = ((uint64_t)val << 32u) | (uint64_t)val;
    u64_alias_t *d64 = (u64_alias_t *)(void *)dst;
    unsigned pairs = words >> 1u;
    for (unsigned k = 0u; k < pairs; k++) {
        d64[k] = pair;
    }
    if (words & 1u) {
        dst[words - 1u] = val;
    }
    ROBOT_COMPILER_BARRIER();
}

/* Chép `bytes` byte (bội số của 4), hai vùng không chồng nhau. [v461: itcm_copy_u32] */
ROBOT_MAYBE_UNUSED ROBOT_ITCM_NOLOOP static inline void itcm_chep_u32(void *dst, const void *src, size_t bytes) {
    ROBOT_COMPILER_BARRIER();
    u32_alias_t *d = (u32_alias_t *)dst;
    const u32_alias_t *s = (const u32_alias_t *)src;
    size_t words = bytes >> 2u;
    for (size_t i = 0u; i < words; i++) {
        d[i] = s[i];
    }
    ROBOT_COMPILER_BARRIER();
}

/* Chép từng byte, dùng cho dữ liệu khung không căn địa chỉ. [v461: itcm_copy_u8] */
ROBOT_ITCM_NOLOOP static __attribute__((noinline)) void itcm_chep_u8(uint8_t *dst, const uint8_t *src, size_t n) {
    for (size_t i = 0u; i < n; i++) {
        dst[i] = src[i];
    }
}

/* Dời khối byte trong cùng một bộ đệm, hai vùng được phép chồng nhau. [v461: itcm_move_u8] */
ROBOT_ITCM_NOLOOP static __attribute__((noinline)) void itcm_doi_cho_u8(uint8_t *dst, const uint8_t *src, size_t n) {
    if (dst == src || n == 0u) return;
    if ((uintptr_t)dst < (uintptr_t)src) {
        for (size_t i = 0u; i < n; i++) dst[i] = src[i];
    } else {
        for (size_t i = n; i > 0u; i--) dst[i - 1u] = src[i - 1u];
    }
}

/* Tìm byte `val`; trả con trỏ tới nó, hoặc NULL nếu không có. [v461: itcm_find_u8] */
ROBOT_ITCM_NOLOOP static __attribute__((noinline)) const uint8_t *itcm_tim_u8(const uint8_t *src, uint8_t val, size_t n) {
    for (size_t i = 0u; i < n; i++) {
        if (src[i] == val) return src + i;
    }
    return (const uint8_t *)0;
}

/* Chia 64 bit không gọi thư viện (Cortex-M7 không có lệnh chia 64 bit). Số nhỏ hơn 2^32 thì chia bằng lệnh UDIV,
 * còn lại dịch bit. `rem` nhận số dư nếu khác NULL; chia cho 0 trả 0. [v461: itcm_udivmod64] */
ROBOT_MAYBE_UNUSED ROBOT_ITCM_FUNC static uint64_t itcm_chia_u64(uint64_t n, uint64_t d, uint64_t *rem) {
    if (d == 0ULL) {
        if (rem) *rem = 0ULL;
        return 0ULL;
    }
    if (n < d) {
        if (rem) *rem = n;
        return 0ULL;
    }
    if ((n | d) <= 0xFFFFFFFFULL) {
        uint32_t n32 = (uint32_t)n;
        uint32_t d32 = (uint32_t)d;
        uint32_t q32 = n32 / d32;
        if (rem) *rem = (uint64_t)(n32 - q32 * d32);
        return (uint64_t)q32;
    }
    uint64_t q = 0ULL;
    uint64_t r = 0ULL;
    for (int bit = 63 - __builtin_clzll(n); bit >= 0; bit--) {
        r = (r << 1u) | ((n >> bit) & 1ULL);
        if (r >= d) {
            r -= d;
            q |= (1ULL << bit);
        }
    }
    if (rem) *rem = r;
    return q;
}

/* ===========================================================================================================================
 * MỤC 3. KHUNG TRUYỀN UART: CRC16, ĐÓNG GÓI, TÁCH KHUNG
 * ========================================================================================================================== */
static const uint16_t crc16_bang[256] __attribute__((unused)) = {
    0x0000u, 0x1021u, 0x2042u, 0x3063u, 0x4084u, 0x50a5u, 0x60c6u, 0x70e7u, 0x8108u, 0x9129u, 0xa14au, 0xb16bu, 0xc18cu,
    0xd1adu, 0xe1ceu, 0xf1efu, 0x1231u, 0x0210u, 0x3273u, 0x2252u, 0x52b5u, 0x4294u, 0x72f7u, 0x62d6u, 0x9339u, 0x8318u,
    0xb37bu, 0xa35au, 0xd3bdu, 0xc39cu, 0xf3ffu, 0xe3deu, 0x2462u, 0x3443u, 0x0420u, 0x1401u, 0x64e6u, 0x74c7u, 0x44a4u,
    0x5485u, 0xa56au, 0xb54bu, 0x8528u, 0x9509u, 0xe5eeu, 0xf5cfu, 0xc5acu, 0xd58du, 0x3653u, 0x2672u, 0x1611u, 0x0630u,
    0x76d7u, 0x66f6u, 0x5695u, 0x46b4u, 0xb75bu, 0xa77au, 0x9719u, 0x8738u, 0xf7dfu, 0xe7feu, 0xd79du, 0xc7bcu, 0x48c4u,
    0x58e5u, 0x6886u, 0x78a7u, 0x0840u, 0x1861u, 0x2802u, 0x3823u, 0xc9ccu, 0xd9edu, 0xe98eu, 0xf9afu, 0x8948u, 0x9969u,
    0xa90au, 0xb92bu, 0x5af5u, 0x4ad4u, 0x7ab7u, 0x6a96u, 0x1a71u, 0x0a50u, 0x3a33u, 0x2a12u, 0xdbfdu, 0xcbdcu, 0xfbbfu,
    0xeb9eu, 0x9b79u, 0x8b58u, 0xbb3bu, 0xab1au, 0x6ca6u, 0x7c87u, 0x4ce4u, 0x5cc5u, 0x2c22u, 0x3c03u, 0x0c60u, 0x1c41u,
    0xedaeu, 0xfd8fu, 0xcdecu, 0xddcdu, 0xad2au, 0xbd0bu, 0x8d68u, 0x9d49u, 0x7e97u, 0x6eb6u, 0x5ed5u, 0x4ef4u, 0x3e13u,
    0x2e32u, 0x1e51u, 0x0e70u, 0xff9fu, 0xefbeu, 0xdfddu, 0xcffcu, 0xbf1bu, 0xaf3au, 0x9f59u, 0x8f78u, 0x9188u, 0x81a9u,
    0xb1cau, 0xa1ebu, 0xd10cu, 0xc12du, 0xf14eu, 0xe16fu, 0x1080u, 0x00a1u, 0x30c2u, 0x20e3u, 0x5004u, 0x4025u, 0x7046u,
    0x6067u, 0x83b9u, 0x9398u, 0xa3fbu, 0xb3dau, 0xc33du, 0xd31cu, 0xe37fu, 0xf35eu, 0x02b1u, 0x1290u, 0x22f3u, 0x32d2u,
    0x4235u, 0x5214u, 0x6277u, 0x7256u, 0xb5eau, 0xa5cbu, 0x95a8u, 0x8589u, 0xf56eu, 0xe54fu, 0xd52cu, 0xc50du, 0x34e2u,
    0x24c3u, 0x14a0u, 0x0481u, 0x7466u, 0x6447u, 0x5424u, 0x4405u, 0xa7dbu, 0xb7fau, 0x8799u, 0x97b8u, 0xe75fu, 0xf77eu,
    0xc71du, 0xd73cu, 0x26d3u, 0x36f2u, 0x0691u, 0x16b0u, 0x6657u, 0x7676u, 0x4615u, 0x5634u, 0xd94cu, 0xc96du, 0xf90eu,
    0xe92fu, 0x99c8u, 0x89e9u, 0xb98au, 0xa9abu, 0x5844u, 0x4865u, 0x7806u, 0x6827u, 0x18c0u, 0x08e1u, 0x3882u, 0x28a3u,
    0xcb7du, 0xdb5cu, 0xeb3fu, 0xfb1eu, 0x8bf9u, 0x9bd8u, 0xabbbu, 0xbb9au, 0x4a75u, 0x5a54u, 0x6a37u, 0x7a16u, 0x0af1u,
    0x1ad0u, 0x2ab3u, 0x3a92u, 0xfd2eu, 0xed0fu, 0xdd6cu, 0xcd4du, 0xbdaau, 0xad8bu, 0x9de8u, 0x8dc9u, 0x7c26u, 0x6c07u,
    0x5c64u, 0x4c45u, 0x3ca2u, 0x2c83u, 0x1ce0u, 0x0cc1u, 0xef1fu, 0xff3eu, 0xcf5du, 0xdf7cu, 0xaf9bu, 0xbfbau, 0x8fd9u,
    0x9ff8u, 0x6e17u, 0x7e36u, 0x4e55u, 0x5e74u, 0x2e93u, 0x3eb2u, 0x0ed1u, 0x1ef0u};

ROBOT_ITCM_FUNC uint16_t crc16_tinh_hw(const uint8_t *data, size_t n);

/* CRC16-CCITT (đa thức 0x1021, giá trị đầu 0xFFFF) của khung truyền. [v461: robot_crc16] */
uint16_t crc16_tinh(const uint8_t *data, size_t n) { return crc16_tinh_hw(data, n); }

/* Đóng gói một khung: A5 5A | loại | seq | độ dài (u16 LE) | dữ liệu | CRC16 (u16 LE).
 * CRC tính từ byte `loại` tới hết dữ liệu. Trả số byte đã ghi, 0 nếu dữ liệu quá dài hoặc `out` không đủ chỗ.
 * [v461: robot_pack] */
size_t khung_dong_goi(uint8_t type, uint8_t seq, const uint8_t *payload, size_t n, uint8_t *out, size_t cap) {
    if (__builtin_expect(n > ROBOT_MAX_PAYLOAD || cap < n + 8 || (n && !payload), 0)) return 0;
    out[0] = 0xa5;
    out[1] = 0x5a;
    out[2] = type;
    out[3] = seq;
    out[4] = (uint8_t)n;
    out[5] = (uint8_t)(n >> 8);
    if (__builtin_expect(n > 0, 1)) memcpy(out + 6, payload, n);
    uint16_t crc = crc16_tinh(out + 2, n + 4);
    out[n + 6] = (uint8_t)crc;
    out[n + 7] = (uint8_t)(crc >> 8);
    return n + 8;
}

/* Lọc sớm: mỗi loại khung chỉ có vài độ dài hợp lệ, sai là bỏ ngay mà không phải đợi đủ byte để tính CRC.
 * Thêm lệnh mới thì phải khai độ dài ở đây, nếu không khung sẽ bị vứt (đồ án thêm 0x30 và 0x31).
 * [v461: robot_frame_len_plausible, đồ án sửa] */
static inline bool khung_do_dai_hop_le(uint8_t type, uint16_t size) {
    if (type == ROBOT_PVT) return (size == 52u);
    if (type == ROBOT_SET_BAUD) return (size == 4u);
    if (type == ROBOT_FEED_OVERRIDE) return (size <= ROBOT_MAX_PAYLOAD);
    if (type == ROBOT_PVT_BATCH) return (size <= ROBOT_MAX_PAYLOAD);
    if (type == ROBOT_PVT_Q46) return (size <= ROBOT_MAX_PAYLOAD);
    if (type == ROBOT_STREAM_SEQ_LOCK) return (size <= 2u);
    if (type == ROBOT_GET_DISCONNECT_POSE || type == ROBOT_CLEAR_DISCONNECT_POSE) return (size == 0u);
    if (type == ROBOT_DISCONNECT_POSE) return (size == 49u);
    if (type == ROBOT_DIAGNOSTIC) return (size == 0u || size == 120u);
    if (type == ROBOT_CTRL_MODE) return (size == 2u || size == 3u); /* byte thứ 3 = bật khung 0x97 */
    if (type == ROBOT_CTRL_STATUS) return (size == 0u);
    if (size > ROBOT_MAX_PAYLOAD || type == 0u || type > 19u) return false;
    if (type == ROBOT_STATUS) return (size == 56u || size == 57u);
    if (type == ROBOT_MOVE) return (size == 16u || size == 28u);
    if (type == ROBOT_HOME || type == ROBOT_PAUSE) return (size == 0u || size == 24u);
    if (type == ROBOT_APP_VERSION_REPLY) return size == 2u;
    if (type == ROBOT_NACK) return size <= 1u;
    return size
           == ((type == ROBOT_ARM || type == ROBOT_ENABLE || type == ROBOT_BENCH || type == ROBOT_BRAKE || type == ROBOT_BYPASS)
                   ? 1u
                   : 0u);
}

/* Tách các khung đúng từ luồng byte vừa nhận rồi gọi `cb` cho từng khung. Chạy trong vòng lặp chính.
 * - Khung nằm trọn trong `data`: xử lý tại chỗ, không chép.
 * - Khung bị cắt giữa hai lần gọi: ghép trong `d->data`.
 * - Byte rác, độ dài sai hoặc CRC sai: bỏ 1 byte rồi dò tiếp, đếm vào `d->bad`. [v461: robot_feed] */
ROBOT_ITCM_FUNC __attribute__((noinline, noclone)) void khung_tach(giai_khung_t *d, const uint8_t *data, size_t n,
                                                                   khi_co_khung_t cb, void *ctx) {
    size_t off = 0;
    if (ROBOT_LIKELY(d->len == 0u)) {
        /* Đường nhanh: khung nằm trọn trong vùng vừa nhận. */
        while (d->len == 0u && (n - off) >= 8u) {
            const uint8_t *q = data + off;
            const size_t rem = n - off;
            if (ROBOT_UNLIKELY(q[0] != 0xa5u || q[1] != 0x5au)) {
                const size_t scan_len = (rem > sizeof d->data) ? sizeof d->data : rem;
                const uint8_t *next = itcm_tim_u8(q + 1u, 0xa5u, scan_len - 1u);
                off += next ? (size_t)(next - q) : scan_len;
                continue;
            }
            const uint16_t sz = U16_LE(q, 4);
            if (ROBOT_UNLIKELY(!khung_do_dai_hop_le(q[2], sz))) {
                off += 1u;
                d->bad++;
                continue;
            }
            const size_t tot = (size_t)sz + 8u;
            if (rem < tot) {
                break;
            }
            const uint16_t crc = U16_LE(q, sz + 6u);
            if (ROBOT_LIKELY(crc == crc16_tinh(q + 2u, (size_t)sz + 4u))) {
                khung_t frame;
                frame.type = q[2];
                frame.seq = q[3];
                frame.len = sz;
                if (ROBOT_LIKELY(sz > 0u)) itcm_chep_u8(frame.payload, q + 6u, sz);
                cb(&frame, ctx);
                off += tot;
            } else {
                off += 1u;
                d->bad++;
            }
        }
    }
    /* Phần còn lại: ghép với đoạn dở của lần trước rồi dò khung trong d->data. */
    while (off < n) {
        if (ROBOT_UNLIKELY(d->len >= sizeof d->data)) {
            const uint8_t *next = itcm_tim_u8(d->data + 1, 0xa5u, d->len - 1u);
            size_t skip = next ? (size_t)(next - d->data) : 1u;
            d->bad += (uint32_t)skip;
            d->len -= (uint16_t)skip;
            if (d->len > 0) itcm_doi_cho_u8(d->data, d->data + skip, d->len);
        }
        size_t avail = sizeof d->data - d->len;
        size_t chunk = n - off;
        if (chunk > avail) chunk = avail;
        itcm_chep_u8(d->data + d->len, data + off, chunk);
        d->len += (uint16_t)chunk;
        off += chunk;

        uint16_t pos = 0;
        while ((uint16_t)(d->len - pos) >= 8u) {
            const uint8_t *p = d->data + pos;
            if (ROBOT_UNLIKELY(p[0] != 0xa5u || p[1] != 0x5au)) {
                uint16_t rem = (uint16_t)(d->len - pos);
                const uint8_t *next = itcm_tim_u8(p + 1, 0xa5u, rem - 1u);
                pos += next ? (uint16_t)(next - p) : rem;
                continue;
            }
            uint16_t size = (uint16_t)p[4] | ((uint16_t)p[5] << 8);
            if (ROBOT_UNLIKELY(!khung_do_dai_hop_le(p[2], size))) {
                pos++;
                d->bad++;
                continue;
            }
            if ((uint16_t)(d->len - pos) < (uint16_t)(size + 8u)) break;
            uint16_t crc = (uint16_t)p[size + 6u] | ((uint16_t)p[size + 7u] << 8);
            if (ROBOT_LIKELY(crc == crc16_tinh(p + 2, size + 4u))) {
                khung_t frame;
                frame.type = p[2];
                frame.seq = p[3];
                frame.len = size;
                if (ROBOT_LIKELY(size > 0u)) itcm_chep_u8(frame.payload, p + 6, size);
                cb(&frame, ctx);
                pos += (uint16_t)(size + 8u);
            } else {
                pos++;
                d->bad++;
            }
        }
        if (pos > 0u) {
            d->len -= pos;
            if (d->len > 0u) itcm_doi_cho_u8(d->data, d->data + pos, d->len);
        }
    }
}

/* ===========================================================================================================================
 * MỤC 4. TOÁN QUỸ ĐẠO PVT, SỐ NGUYÊN Q17.46
 * ========================================================================================================================== */
#define PVT_SLOTS_PER_SEC 400000.0
#define PVT_VEL_SCALE     0.16 /* tốc độ trong khung = xung/s × 0,16 */
#define PVT_Q46_ONE       ((int64_t)(1ULL << 46))
#define PVT_Q46_HALF      ((int64_t)(1ULL << 45))
/* Ngưỡng tốc độ (bước/slot, Q46) để đổi kiểu xung, lên và xuống lệch nhau 4 %. */
#define PVT_HYST_100K_UP   (PVT_Q46_ONE / 4LL)             /* lên trên 100 kHz */
#define PVT_HYST_100K_DOWN ((PVT_Q46_ONE / 400LL) * 96LL)  /* xuống dưới 96 kHz */
#define PVT_HYST_133K_UP   (PVT_Q46_ONE / 3LL)             /* lên trên 133,3 kHz */
#define PVT_HYST_133K_DOWN ((PVT_Q46_ONE / 400LL) * 128LL) /* xuống dưới 128 kHz */

/* Làm tròn double về int64 gần nhất, không gọi thư viện (tách hai nửa 32 bit). [v461: pvt_round_i64] */
ROBOT_MAYBE_UNUSED ROBOT_ITCM_FUNC static inline int64_t lam_tron_i64(double x) {
    const double two32 = 4294967296.0;
    const double inv_two32 = 1.0 / 4294967296.0;
    if (x >= 0.0) {
        const double r = x + 0.5;
        const uint32_t hi = (uint32_t)(r * inv_two32);
        const uint32_t lo = (uint32_t)(r - (double)hi * two32);
        return (int64_t)(((uint64_t)hi << 32u) | (uint64_t)lo);
    } else {
        const double r = (-x) + 0.5;
        const uint32_t hi = (uint32_t)(r * inv_two32);
        const uint32_t lo = (uint32_t)(r - (double)hi * two32);
        const uint64_t mag = ((uint64_t)hi << 32u) | (uint64_t)lo;
        return (mag == 0ULL) ? 0LL : -(int64_t)mag;
    }
}

typedef struct {
    int64_t hi;
    uint64_t lo;
} i128_t;

/* Số nguyên 128 bit tối thiểu cho PVT: cộng hai số có dấu. [v461: pvt_add128] */
ROBOT_MAYBE_UNUSED ROBOT_ITCM_FUNC static inline i128_t i128_cong(i128_t a, i128_t b) {
    i128_t r;
    r.lo = a.lo + b.lo;
    r.hi = a.hi + b.hi + (int64_t)(r.lo < a.lo ? 1 : 0);
    return r;
}

/* Đổi dấu số 128 bit (bù 2). [v461: pvt_neg128] */
ROBOT_MAYBE_UNUSED ROBOT_ITCM_FUNC static inline i128_t i128_doi_dau(i128_t a) {
    i128_t r;
    r.lo = ~a.lo + 1ULL;
    r.hi = ~a.hi + (int64_t)(r.lo == 0ULL ? 1 : 0);
    return r;
}

/* Nhân 64 × 64 bit không dấu ra 128 bit. [v461: pvt_mul_u64_u64] */
ROBOT_MAYBE_UNUSED ROBOT_ITCM_FUNC static inline i128_t i128_nhan_uu(uint64_t x, uint64_t y) {
    const uint64_t x0 = x & 0xFFFFFFFFULL;
    const uint64_t x1 = x >> 32u;
    const uint64_t y0 = y & 0xFFFFFFFFULL;
    const uint64_t y1 = y >> 32u;
    const uint64_t p00 = x0 * y0;
    const uint64_t p01 = x0 * y1;
    const uint64_t p10 = x1 * y0;
    const uint64_t p11 = x1 * y1;
    const uint64_t mid = (p00 >> 32u) + (p01 & 0xFFFFFFFFULL) + (p10 & 0xFFFFFFFFULL);
    i128_t r;
    r.lo = (p00 & 0xFFFFFFFFULL) | (mid << 32u);
    r.hi = (int64_t)(p11 + (p01 >> 32u) + (p10 >> 32u) + (mid >> 32u));
    return r;
}

/* Nhân số không dấu với số có dấu ra 128 bit. [v461: pvt_mul_u64_i64] */
ROBOT_MAYBE_UNUSED ROBOT_ITCM_FUNC static inline i128_t i128_nhan_ui(uint64_t u, int64_t s) {
    if (s >= 0) {
        return i128_nhan_uu(u, (uint64_t)s);
    }
    const uint64_t mag = (uint64_t)(~(uint64_t)s) + 1ULL;
    return i128_doi_dau(i128_nhan_uu(u, mag));
}

/* Chia số 128 bit cho số 32 bit, làm tròn tới số nguyên gần nhất. [v461: pvt_div_round_i128_u32] */
ROBOT_MAYBE_UNUSED ROBOT_ITCM_FUNC static inline int64_t i128_chia_tron_u32(i128_t num, uint32_t den) {
    if (den == 0u) return 0LL;
    const int neg = (num.hi < 0);
    const i128_t mag = neg ? i128_doi_dau(num) : num;
    if (mag.hi == 0 && mag.lo <= (0xFFFFFFFFFFFFFFFFULL - (uint64_t)den)) {
        const uint64_t q_fast = itcm_chia_u64(mag.lo + (uint64_t)(den >> 1u), (uint64_t)den, (uint64_t *)0);
        return neg ? -(int64_t)q_fast : (int64_t)q_fast;
    }
    uint64_t r0 = 0ULL;
    uint64_t r1 = 0ULL;
    uint64_t r2 = 0ULL;
    (void)itcm_chia_u64((uint64_t)mag.hi, (uint64_t)den, &r0);
    const uint64_t q_mid = itcm_chia_u64((r0 << 32u) | (mag.lo >> 32u), (uint64_t)den, &r1);
    const uint64_t q_bot = itcm_chia_u64((r1 << 32u) | (mag.lo & 0xFFFFFFFFULL), (uint64_t)den, &r2);
    uint64_t q_abs = (q_mid << 32u) + q_bot;
    if (r2 * 2ULL >= (uint64_t)den) q_abs += 1ULL;
    return neg ? -(int64_t)q_abs : (int64_t)q_abs;
}

/* |x| của số thực, không gọi thư viện toán. [v461: pvt_abs_d] */
ROBOT_MAYBE_UNUSED static inline double tri_tuyet_doi(double x) { return (x < 0.0) ? -x : x; }

/* Kiểm đoạn PVT bậc 3 (Hermite) trước khi nhận: trả 1 nếu |v| không vượt `max_peak_hz` ở mọi thời điểm và trục không
 * đổi chiều giữa đoạn. v0_q, v1_q là tốc độ hai đầu nhân 0,16; dt_slots tính bằng slot 2,5 µs.
 * Đỉnh tốc độ nằm ở hai đầu, hoặc tại u* = −c2 / (3·c3) nếu điểm này rơi vào trong đoạn. [v461: pvt_hermite_peak_ok] */
ROBOT_MAYBE_UNUSED ROBOT_ITCM_FUNC static inline int pvt_dinh_toc_do_dat(int32_t dp, int16_t v0_q, int16_t v1_q,
                                                                         uint32_t dt_slots, double max_peak_hz) {
    if (dp == 0 && (v0_q != 0 || v1_q != 0)) return 0;
    if (dp > 0 && (v0_q < 0 || v1_q < 0)) return 0;
    if (dp < 0 && (v0_q > 0 || v1_q > 0)) return 0;
    const double dt_s = (double)((dt_slots > 0u) ? dt_slots : 1u) / PVT_SLOTS_PER_SEC;
    const double v0 = (double)v0_q / PVT_VEL_SCALE;
    const double v1 = (double)v1_q / PVT_VEL_SCALE;
    const double v_avg = (double)dp / dt_s;
    const double c1 = v0;
    const double c2 = 3.0 * v_avg - 2.0 * v0 - v1;
    const double c3 = v0 + v1 - 2.0 * v_avg;
    if (tri_tuyet_doi(v0) > max_peak_hz || tri_tuyet_doi(v1) > max_peak_hz || tri_tuyet_doi(v_avg) > max_peak_hz) return 0;
    if (tri_tuyet_doi(c3) > 1e-9) {
        const double u_star = -c2 / (3.0 * c3);
        if (u_star > 0.0 && u_star < 1.0) {
            const double v_ext = c1 - (c2 * c2) / (3.0 * c3);
            if (tri_tuyet_doi(v_ext) > max_peak_hz) return 0;
            if ((dp > 0 && v_ext < -1e-6) || (dp < 0 && v_ext > 1e-6)) return 0;
        }
    }
    return 1;
}

/* Tốc độ lớn nhất của đoạn PVT (xung/s), dùng để tính mức feed cao nhất mà trục còn chịu được. [v461: pvt_hermite_peak_hz] */
ROBOT_MAYBE_UNUSED static inline double pvt_dinh_toc_do_hz(int32_t dp, int16_t v0_q, int16_t v1_q, uint32_t dt_slots) {
    const double dt_s = (double)((dt_slots > 0u) ? dt_slots : 1u) / PVT_SLOTS_PER_SEC;
    const double v0 = (double)v0_q / PVT_VEL_SCALE;
    const double v1 = (double)v1_q / PVT_VEL_SCALE;
    const double v_avg = (double)dp / dt_s;
    double peak = tri_tuyet_doi(v0);
    const double a_v1 = tri_tuyet_doi(v1);
    const double a_avg = tri_tuyet_doi(v_avg);
    if (a_v1 > peak) peak = a_v1;
    if (a_avg > peak) peak = a_avg;
    const double c2 = 3.0 * v_avg - 2.0 * v0 - v1;
    const double c3 = v0 + v1 - 2.0 * v_avg;
    if (tri_tuyet_doi(c3) > 1e-9) {
        const double u_star = -c2 / (3.0 * c3);
        if (u_star > 0.0 && u_star < 1.0) {
            const double v_ext = tri_tuyet_doi(v0 - (c2 * c2) / (3.0 * c3));
            if (v_ext > peak) peak = v_ext;
        }
    }
    return peak;
}

/* Đổi đoạn PVT (Δp xung, v0, v1, số slot) thành ba hệ số sai phân tiến Q17.46 để ngắt chỉ còn phép cộng:
 *     vị trí += vận tốc;  vận tốc += gia tốc;  gia tốc += giật      (mỗi slot 2,5 µs một lần)
 * Phần dư do làm tròn được tính bằng số nguyên 128 bit rồi chia đều vào vận tốc đầu, nên tổng sau N slot đúng bằng Δp:
 * nối bao nhiêu đoạn cũng không trôi xung. [v461: pvt_compute_cubic_q46] */
ROBOT_MAYBE_UNUSED ROBOT_ITCM_FUNC static inline void pvt_tinh_he_so_q46(int32_t dp, int16_t v0_q, int16_t v1_q,
                                                                         uint32_t dt_slots, int64_t *vel_q46, int64_t *acc_q46,
                                                                         int64_t *jrk_q46) {
    const uint32_t n_slots = (dt_slots > 0u) ? dt_slots : 1u;
    const double inv_rate = 1.0 / (PVT_VEL_SCALE * PVT_SLOTS_PER_SEC);
    const double v0s = (double)v0_q * inv_rate;
    const double v1s = (double)v1_q * inv_rate;
    const double d_dp = (double)dp;
    const double inv_t = 1.0 / (double)n_slots;
    const double inv_t2 = inv_t * inv_t;
    const double inv_t3 = inv_t2 * inv_t;
    /* Đa thức bậc 3: p(n) = a·n³ + b·n² + c·n, n = 0..N slot. */
    const double a = (v0s + v1s) * inv_t2 - 2.0 * d_dp * inv_t3;
    const double b = 3.0 * d_dp * inv_t2 - (2.0 * v0s + v1s) * inv_t;
    const double c = v0s;
    const double q_scale = (double)PVT_Q46_ONE;
    int64_t v0_i64 = lam_tron_i64((a + b + c) * q_scale);
    const int64_t a0_i64 = lam_tron_i64((6.0 * a + 2.0 * b) * q_scale);
    const int64_t j0_i64 = lam_tron_i64((6.0 * a) * q_scale);

    /* Tổng sau N slot = N·v0 + C(N,2)·a0 + C(N,3)·j0; chia cho 2 và 3 trước khi nhân để không tràn. */
    const uint64_t c1_u = (uint64_t)n_slots;
    const uint64_t c2_u = (n_slots >= 2u) ? (((n_slots & 1u) == 0u) ? ((uint64_t)(n_slots >> 1u) * (uint64_t)(n_slots - 1u))
                                                                    : ((uint64_t)n_slots * (uint64_t)((n_slots - 1u) >> 1u)))
                                          : 0ULL;
    uint64_t c3_u = 0ULL;
    if (n_slots >= 3u) {
        uint32_t m0 = n_slots;
        uint32_t m1 = n_slots - 1u;
        uint32_t m2 = n_slots - 2u;
        if ((m0 & 1u) == 0u)
            m0 >>= 1u;
        else
            m1 >>= 1u;
        if ((m0 % 3u) == 0u)
            m0 /= 3u;
        else if ((m1 % 3u) == 0u)
            m1 /= 3u;
        else
            m2 /= 3u;
        c3_u = ((uint64_t)m0 * (uint64_t)m1) * (uint64_t)m2;
    }
    const i128_t t1 = i128_nhan_ui(c1_u, v0_i64);
    const i128_t t2 = i128_nhan_ui(c2_u, a0_i64);
    const i128_t t3 = i128_nhan_ui(c3_u, j0_i64);
    const i128_t sigma = i128_cong(i128_cong(t1, t2), t3);
    i128_t target;
    if (dp >= 0) {
        const uint64_t u_dp = (uint64_t)(uint32_t)dp;
        target.lo = u_dp << 46u;
        target.hi = (int64_t)(u_dp >> 18u);
    } else {
        const uint64_t u_dp = (uint64_t)(~(uint32_t)dp) + 1ULL;
        i128_t pos_t;
        pos_t.lo = u_dp << 46u;
        pos_t.hi = (int64_t)(u_dp >> 18u);
        target = i128_doi_dau(pos_t);
    }
    /* Chênh so với Δp do làm tròn: chia đều vào vận tốc đầu. */
    const i128_t err = i128_cong(target, i128_doi_dau(sigma));
    v0_i64 += i128_chia_tron_u32(err, n_slots);

    *vel_q46 = v0_i64;
    *acc_q46 = a0_i64;
    *jrk_q46 = j0_i64;
}

/* ===========================================================================================================================
 * MỤC 5. KHỐI TĂNG TỐC TRONG CHIP: CRC, CORDIC, FMAC, ADC3
 * ========================================================================================================================== */
static uint16_t crc16_bang_dtcm[256] __attribute__((section(".dtcm.hot"), aligned(8)));

/* CRC16 của khung. Khung ngắn (≤ 12 byte: PING, ACK, NACK, STOP…) tra bảng trong DTCM; khung dài dùng khối CRC phần cứng.
 * Khối CRC dùng chung nên chỉ gọi từ vòng lặp chính. [v461: robot_crc16_hw] */
ROBOT_ITCM_FUNC uint16_t crc16_tinh_hw(const uint8_t *data, size_t n) {
    if (ROBOT_UNLIKELY(n == 0u || !data)) return 0xFFFFu;
    /* Khung ngắn: tra bảng trong DTCM nhanh hơn cài lại khối CRC. */
    if (n <= 12u && ROBOT_LIKELY(crc16_bang_dtcm[1] == 0x1021u)) {
        uint16_t crc = 0xFFFFu;
        for (size_t k = 0u; k < n; k++) {
            crc = (uint16_t)((crc << 8u) ^ crc16_bang_dtcm[((crc >> 8u) ^ data[k]) & 0xFFu]);
        }
        return crc;
    }
    if (ROBOT_UNLIKELY(!(RCC->AHB4ENR & RCC_AHB4ENR_CRCEN))) {
        RCC->AHB4ENR |= RCC_AHB4ENR_CRCEN;
        (void)RCC->AHB4ENR;
        __DSB();
    }
    CRC->CR = CRC_CR_POLYSIZE_0;
    CRC->INIT = 0xFFFFu;
    CRC->POL = 0x1021u;
    CRC->CR = CRC_CR_RESET | CRC_CR_POLYSIZE_0;
    __DSB();
    size_t i = 0u;
    while (i + 4u <= n) {
        uint32_t w = *(const u32_alias_t *)(const void *)(data + i);
        *(__IO uint32_t *)(&CRC->DR) = __REV(w);
        i += 4u;
    }
    while (i < n) {
        *(__IO uint8_t *)(&CRC->DR) = data[i];
        i++;
    }
    __DSB();
    return (uint16_t)(CRC->DR & 0xFFFFu);
}

/* Biến ngắt dùng, đặt trong DTCM. */
#define ROBOT_ISR_DTCM __attribute__((section(".dtcm.hot"), aligned(4)))
static volatile uint8_t cordic_dat ROBOT_ISR_DTCM;

/* Tự kiểm khối CORDIC lúc khởi động: tính cos và sin của 30° rồi so với giá trị đúng (sai dưới 1e-6).
 * Không đạt thì đường cong tăng/giảm tốc chuyển sang công thức số nguyên. [v461: cordic_hw_selftest] */
static uint8_t cordic_tu_kiem(void) {
    if (ROBOT_UNLIKELY(!(RCC->AHB2ENR & RCC_AHB2ENR_CORDICEN))) {
        RCC->AHB2ENR |= RCC_AHB2ENR_CORDICEN;
        (void)RCC->AHB2ENR;
        __DSB();
    }
    RCC->AHB2RSTR |= RCC_AHB2RSTR_CORDICRST;
    RCC->AHB2RSTR &= ~RCC_AHB2RSTR_CORDICRST;
    __DSB();
    /* Góc 30° = π/6 → 0x15555555 dạng Q1.31; độ chính xác 24 vòng lặp. */
    CORDIC->CSR =
        (0u << CORDIC_CSR_FUNC_Pos) | (6u << CORDIC_CSR_PRECISION_Pos) | (0u << CORDIC_CSR_SCALE_Pos) | CORDIC_CSR_NRES;
    CORDIC->WDATA = 0x15555555u;
    for (uint32_t t = 0u; t < 1000u && !(CORDIC->CSR & CORDIC_CSR_RRDY); t++) {}
    if (!(CORDIC->CSR & CORDIC_CSR_RRDY)) return 0u;
    const int32_t cos_q31 = (int32_t)CORDIC->RDATA;
    const int32_t sin_q31 = (int32_t)CORDIC->RDATA;
    const double cos_val = (double)cos_q31 / 2147483648.0;
    const double sin_val = (double)sin_q31 / 2147483648.0;
    const double err_cos = tri_tuyet_doi(cos_val - 0.8660254037844386);
    const double err_sin = tri_tuyet_doi(sin_val - 0.5);
    return (err_cos < 1e-6 && err_sin < 1e-6) ? 1u : 0u;
}

/* Địa chỉ hằng số hiệu chuẩn nhà sản xuất ghi trong chip. */
#define VREFINT_CAL_ADDR     0x1FF1E860UL
#define TEMPSENSOR_CAL1_ADDR 0x1FF1E820UL /* ở 30 °C */
#define TEMPSENSOR_CAL2_ADDR 0x1FF1E840UL /* ở 110 °C */
static volatile uint8_t fmac_dat = 0u;    /* kết quả tự kiểm từng khối: 1 = dùng được */
static volatile uint8_t mdma_dat = 0u;
static volatile uint8_t mdma_song_dat ROBOT_ISR_DTCM; /* 1 = giao việc chép bảng sóng cho MDMA */
static volatile uint32_t mdma_so_lan_chep ROBOT_ISR_DTCM;
static volatile uint32_t fmac_so_mau = 0u;
static uint16_t adc3_mau_gan_day[2][4]; /* 4 mẫu gần nhất của [VREFINT, nhiệt độ] */
static uint8_t adc3_da_du_mau[2] = {0u, 0u};
static uint8_t adc3_vi_tri_mau[2] = {0u, 0u};
static volatile uint8_t io_comp_dat = 0u;
static volatile uint8_t adc3_san_sang = 0u;
static volatile uint8_t ma_nhiet_do = 0u; /* °C + 40 */
static volatile uint8_t ma_vdda = 0u;     /* (mV - 2750) / 50 */
static volatile int16_t nhiet_do_chip_c = 25;
static volatile uint16_t vdda_mv = 3300u;
static uint16_t hc_vrefint = 24670u; /* hằng số hiệu chuẩn đọc được */
static uint16_t hc_nhiet_1 = 0u;
static uint16_t hc_nhiet_2 = 0u;
static uint8_t adc3_dang_do_nhiet = 0u;
static uint8_t adc3_dang_do = 0u;
static uint32_t adc3_lan_cuoi_ms = 0u;

/* Đọc hằng số hiệu chuẩn 16 bit nhà sản xuất ghi ở 0x1FF1E8xx. Ô chưa ghi có thể gây lỗi ECC, nên tạm chặn BusFault trong
 * lúc đọc; đọc lỗi hoặc ô trống thì trả `fallback`. Phải gọi khi D-Cache còn tắt. [v461: safe_read_sysflash_u16] */
static __attribute__((noinline)) uint16_t doc_flash_he_thong_u16(uint32_t addr, uint16_t fallback) {
    uint32_t prev_fm = __get_FAULTMASK();
    uint32_t prev_ccr = SCB->CCR;
    __disable_fault_irq();
    SCB->CCR = prev_ccr | SCB_CCR_BFHFNMIGN_Msk;
    __DSB();
    __ISB();
    FLASH->CCR1 = 0x0FEF0000u;
    SCB->CFSR = SCB->CFSR;
    __DSB();
    uint16_t val = *(const volatile uint16_t *)(uintptr_t)addr;
    __DSB();
    __ISB();
    uint32_t faulted = (SCB->CFSR & 0x0000FF00u) | (FLASH->SR1 & 0x06000000u);
    FLASH->CCR1 = 0x0FEF0000u;
    if (faulted) {
        SCB->CFSR = 0x0000FF00u;
        val = fallback;
    }
    __DSB();
    SCB->CCR = prev_ccr;
    __DSB();
    __ISB();
    if (!prev_fm) __enable_fault_irq();
    return (val == 0u || val == 0xFFFFu) ? fallback : val;
}

/* Bật FPU, cho số quá nhỏ về 0 (FZ) và dùng NaN mặc định (DN) để thời gian tính không phụ thuộc dữ liệu.
 * [v461: cortex_m7_enable_fpu_fz_dn] */
static inline void fpu_bat_fz_dn(void) {
    SCB->CPACR |= ((3UL << (10U * 2U)) | (3UL << (11U * 2U)));
    __DSB();
    __ISB();
    uint32_t fpscr = __get_FPSCR();
    fpscr |= (1UL << 24U) | (1UL << 25U); /* FZ: số quá nhỏ về 0; DN: NaN mặc định */
    __set_FPSCR(fpscr);
    __ISB();
}

/* Bật ô bù I/O để sườn xung ở chân tốc độ cao ổn định theo nhiệt độ và điện áp. Trả 1 khi ô bù sẵn sàng.
 * [v461: syscfg_io_comp_init] */
static uint8_t io_comp_khoi_tao(void) {
    RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
    (void)RCC->APB4ENR;
    RCC->CR |= RCC_CR_CSION;
    for (uint32_t w = 0u; w < 200000u && !(RCC->CR & RCC_CR_CSIRDY); w++) {
        __NOP();
    }
    if (!(RCC->CR & RCC_CR_CSIRDY)) return 0u;
    SYSCFG->CCCSR = (SYSCFG->CCCSR & ~SYSCFG_CCCSR_CS) | SYSCFG_CCCSR_EN;
    __DSB();
    for (uint32_t w = 0u; w < 200000u && !(SYSCFG->CCCSR & SYSCFG_CCCSR_READY); w++) {
        __NOP();
    }
    return (SYSCFG->CCCSR & SYSCFG_CCCSR_READY) ? 1u : 0u;
}

/* Tự kiểm khối lọc FMAC: lọc trung bình 4 mẫu bằng nhau 0,5 phải ra 0,5 (sai ≤ 2 LSB). [v461: fmac_hw_selftest] */
static uint8_t fmac_tu_kiem(void) {
    RCC->AHB2ENR |= RCC_AHB2ENR_FMACEN;
    (void)RCC->AHB2ENR;
    __DSB();
    FMAC->CR = FMAC_CR_RESET;
    for (uint32_t w = 0u; w < 10000u && (FMAC->CR & FMAC_CR_RESET); w++) {
        __NOP();
    }
    if (FMAC->CR & FMAC_CR_RESET) return 0u;
    FMAC->CR = FMAC_CR_CLIPEN;
    FMAC->X2BUFCFG = (0u << FMAC_X2BUFCFG_X2_BASE_Pos) | (4u << FMAC_X2BUFCFG_X2_BUF_SIZE_Pos);
    FMAC->X1BUFCFG = (4u << FMAC_X1BUFCFG_X1_BASE_Pos) | (8u << FMAC_X1BUFCFG_X1_BUF_SIZE_Pos);
    FMAC->YBUFCFG = (12u << FMAC_YBUFCFG_Y_BASE_Pos) | (4u << FMAC_YBUFCFG_Y_BUF_SIZE_Pos);
    /* Nạp 4 hệ số 0,25 dạng Q1.15 (0x2000). */
    FMAC->PARAM = (4u << FMAC_PARAM_P_Pos) | (2u << FMAC_PARAM_FUNC_Pos) | FMAC_PARAM_START;
    for (unsigned k = 0u; k < 4u; k++) FMAC->WDATA = 0x2000u;
    for (uint32_t w = 0u; w < 10000u && (FMAC->PARAM & FMAC_PARAM_START); w++) {
        __NOP();
    }
    if (FMAC->PARAM & FMAC_PARAM_START) {
        FMAC->PARAM = 0u;
        return 0u;
    }
    /* Nạp trước 3 mẫu 0,5 (0x4000). */
    FMAC->PARAM = (3u << FMAC_PARAM_P_Pos) | (1u << FMAC_PARAM_FUNC_Pos) | FMAC_PARAM_START;
    for (unsigned k = 0u; k < 3u; k++) FMAC->WDATA = 0x4000u;
    for (uint32_t w = 0u; w < 10000u && (FMAC->PARAM & FMAC_PARAM_START); w++) {
        __NOP();
    }
    if (FMAC->PARAM & FMAC_PARAM_START) {
        FMAC->PARAM = 0u;
        return 0u;
    }
    /* Chạy bộ lọc FIR với mẫu thứ tư 0,5: kết quả phải là 0,5. */
    FMAC->PARAM = (4u << FMAC_PARAM_P_Pos) | (0u << FMAC_PARAM_R_Pos) | (8u << FMAC_PARAM_FUNC_Pos) | FMAC_PARAM_START;
    FMAC->WDATA = 0x4000u;
    for (uint32_t w = 0u; w < 10000u && (FMAC->SR & FMAC_SR_YEMPTY); w++) {
        __NOP();
    }
    if (FMAC->SR & FMAC_SR_YEMPTY) {
        FMAC->PARAM = 0u;
        return 0u;
    }
    const int16_t y_q15 = (int16_t)(FMAC->RDATA & 0xFFFFu);
    FMAC->PARAM = 0u;
    int32_t diff = (int32_t)y_q15 - 0x4000;
    if (diff < 0) diff = -diff;
    return (diff <= 2) ? 1u : 0u;
}

/* Trung bình trượt 4 mẫu cho kênh `ch_idx` (0 = VREFINT, 1 = nhiệt độ). Dùng FMAC, không được thì cộng thường.
 * [v461: adc3_fmac_filter_raw12] */
static uint32_t adc3_loc_fmac(uint8_t ch_idx, uint32_t raw12) {
    const uint8_t c = (ch_idx != 0u) ? 1u : 0u;
    const uint16_t q15_new = (uint16_t)((raw12 & 0x0FFFu) << 3u); /* đổi 12 bit sang Q1.15 dương, 0..32760 */
    if (!adc3_da_du_mau[c]) {
        for (unsigned k = 0u; k < 4u; k++) adc3_mau_gan_day[c][k] = q15_new;
        adc3_da_du_mau[c] = 1u;
        adc3_vi_tri_mau[c] = 0u;
    } else {
        const uint8_t wr = (uint8_t)((adc3_vi_tri_mau[c] + 1u) & 3u);
        adc3_mau_gan_day[c][wr] = q15_new;
        adc3_vi_tri_mau[c] = wr;
    }
    const uint8_t cur = adc3_vi_tri_mau[c];
    const uint16_t s0 = adc3_mau_gan_day[c][(cur + 1u) & 3u];
    const uint16_t s1 = adc3_mau_gan_day[c][(cur + 2u) & 3u];
    const uint16_t s2 = adc3_mau_gan_day[c][(cur + 3u) & 3u];
    const uint16_t s3 = adc3_mau_gan_day[c][cur];
    if (fmac_dat) {
        FMAC->CR = FMAC_CR_RESET;
        for (uint32_t w = 0u; w < 2000u && (FMAC->CR & FMAC_CR_RESET); w++) {
            __NOP();
        }
        if (!(FMAC->CR & FMAC_CR_RESET)) {
            FMAC->CR = FMAC_CR_CLIPEN;
            FMAC->X2BUFCFG = (0u << FMAC_X2BUFCFG_X2_BASE_Pos) | (4u << FMAC_X2BUFCFG_X2_BUF_SIZE_Pos);
            FMAC->X1BUFCFG = (4u << FMAC_X1BUFCFG_X1_BASE_Pos) | (8u << FMAC_X1BUFCFG_X1_BUF_SIZE_Pos);
            FMAC->YBUFCFG = (12u << FMAC_YBUFCFG_Y_BASE_Pos) | (4u << FMAC_YBUFCFG_Y_BUF_SIZE_Pos);
            FMAC->PARAM = (4u << FMAC_PARAM_P_Pos) | (2u << FMAC_PARAM_FUNC_Pos) | FMAC_PARAM_START;
            for (unsigned k = 0u; k < 4u; k++) FMAC->WDATA = 0x2000u;
            for (uint32_t w = 0u; w < 2000u && (FMAC->PARAM & FMAC_PARAM_START); w++) {
                __NOP();
            }
            if (!(FMAC->PARAM & FMAC_PARAM_START)) {
                FMAC->PARAM = (3u << FMAC_PARAM_P_Pos) | (1u << FMAC_PARAM_FUNC_Pos) | FMAC_PARAM_START;
                FMAC->WDATA = (uint32_t)s0;
                FMAC->WDATA = (uint32_t)s1;
                FMAC->WDATA = (uint32_t)s2;
                for (uint32_t w = 0u; w < 2000u && (FMAC->PARAM & FMAC_PARAM_START); w++) {
                    __NOP();
                }
                if (!(FMAC->PARAM & FMAC_PARAM_START)) {
                    FMAC->PARAM =
                        (4u << FMAC_PARAM_P_Pos) | (0u << FMAC_PARAM_R_Pos) | (8u << FMAC_PARAM_FUNC_Pos) | FMAC_PARAM_START;
                    FMAC->WDATA = (uint32_t)s3;
                    for (uint32_t w = 0u; w < 2000u && (FMAC->SR & FMAC_SR_YEMPTY); w++) {
                        __NOP();
                    }
                    if (!(FMAC->SR & FMAC_SR_YEMPTY)) {
                        const uint32_t y_q15 = (uint32_t)(FMAC->RDATA & 0x7FFFu);
                        FMAC->PARAM = 0u;
                        fmac_so_mau++;
                        return (y_q15 + 4u) >> 3u;
                    }
                }
            }
            FMAC->PARAM = 0u;
        }
    }
    return ((uint32_t)s0 + (uint32_t)s1 + (uint32_t)s2 + (uint32_t)s3 + 16u) >> 5u;
}

/* Đổi mẫu ADC thành điện áp VDDA (mV) hoặc nhiệt độ chip (°C) theo hằng số hiệu chuẩn của ST, rồi nén thành mã 1 byte
 * để gửi trong khung chẩn đoán: ma_vdda = (mV − 2750) / 50, ma_nhiet_do = °C + 40. [v461: adc3_process_raw12_sample] */
static void adc3_xu_ly_mau(uint8_t is_vsense, uint32_t raw12) {
    if (raw12 < 16u || raw12 > 4090u) return;
    raw12 = adc3_loc_fmac(is_vsense, raw12);
    if (raw12 < 16u)
        raw12 = 16u;
    else if (raw12 > 4090u)
        raw12 = 4090u;
    const uint32_t raw16 = (raw12 * 65535u + 2047u) / 4095u;
    if (!is_vsense) {
        uint16_t vref_cal = hc_vrefint;
        if (vref_cal == 0u || vref_cal == 0xFFFFu)
            vref_cal = 24670u;
        else if (vref_cal < 4096u)
            vref_cal = (uint16_t)(((uint32_t)vref_cal * 65535u + 2047u) / 4095u);
        uint32_t mv = (3300u * (uint32_t)vref_cal + (raw16 >> 1u)) / raw16;
        if (mv < 2000u)
            mv = 2000u;
        else if (mv > 4500u)
            mv = 4500u;
        vdda_mv = (uint16_t)mv;
        int32_t vc = ((int32_t)mv - 2750 + 25) / 50;
        if (vc < 1)
            vc = 1;
        else if (vc > 15)
            vc = 15;
        ma_vdda = (uint8_t)vc;
    } else {
        uint16_t ts_cal1 = hc_nhiet_1;
        uint16_t ts_cal2 = hc_nhiet_2;
        if (ts_cal1 != 0u && ts_cal2 != 0u && ts_cal2 < 4096u && ts_cal2 > ts_cal1) {
            ts_cal1 = (uint16_t)(((uint32_t)ts_cal1 * 65535u + 2047u) / 4095u);
            ts_cal2 = (uint16_t)(((uint32_t)ts_cal2 * 65535u + 2047u) / 4095u);
        }
        const uint32_t vdda_ref = (vdda_mv >= 2000u) ? (uint32_t)vdda_mv : 3300u;
        const uint32_t vs16_3v3 = (raw16 * vdda_ref + 1650u) / 3300u;
        int32_t tc;
        if (ts_cal1 != 0u && ts_cal1 != 0xFFFFu && ts_cal2 != 0u && ts_cal2 != 0xFFFFu && ts_cal2 > ts_cal1) {
            const int32_t num = ((int32_t)vs16_3v3 - (int32_t)ts_cal1) * 80;
            const int32_t den = (int32_t)ts_cal2 - (int32_t)ts_cal1;
            tc = 30 + ((num >= 0) ? ((num + (den >> 1)) / den) : ((num - (den >> 1)) / den));
        } else {
            const int32_t vs_mv = (int32_t)((vs16_3v3 * 3300u + 32767u) / 65535u);
            tc = 30 + (vs_mv - 620) / 2;
        }
        nhiet_do_chip_c = (int16_t)tc;
        int32_t tcode = tc + 40;
        if (tcode < 1)
            tcode = 1;
        else if (tcode > 200)
            tcode = 200;
        ma_nhiet_do = (uint8_t)tcode;
    }
}

/* Khởi tạo ADC3 đo hai kênh trong chip: VREFINT (kênh 18) và cảm biến nhiệt (kênh 17); không chiếm chân nào.
 * Lỗi ở bước nào thì thoát ở bước đó, robot vẫn chạy, chỉ không có số đo nhiệt độ và điện áp.
 * [v461: adc3_internal_sensors_init] */
static void adc3_khoi_tao(void) {
    /* Nguồn nhịp ADC3: thạch anh 25 MHz / 2 = 12,5 MHz; thạch anh hỏng thì dao động trong 64 MHz / 4 = 16 MHz. */
    const uint32_t use_hse = (RCC->CR & RCC_CR_HSERDY) ? 1u : 0u;
    if (use_hse) {
        RCC->D1CCIPR = (RCC->D1CCIPR & ~RCC_D1CCIPR_CKPERSEL) | RCC_D1CCIPR_CKPERSEL_1;
    } else {
        RCC->D1CCIPR = (RCC->D1CCIPR & ~RCC_D1CCIPR_CKPERSEL);
    }
    RCC->D3CCIPR = (RCC->D3CCIPR & ~RCC_D3CCIPR_ADCSEL) | RCC_D3CCIPR_ADCSEL_1;
    RCC->AHB4ENR |= RCC_AHB4ENR_ADC3EN;
    (void)RCC->AHB4ENR;
    __DSB();
    if (ADC3->CR & ADC_CR_ADEN) {
        if (ADC3->CR & ADC_CR_ADSTART) {
            ADC3->CR |= ADC_CR_ADSTP;
            for (uint32_t w = 0u; w < 50000u && (ADC3->CR & ADC_CR_ADSTP); w++) {
                __NOP();
            }
        }
        ADC3->CR |= ADC_CR_ADDIS;
        for (uint32_t w = 0u; w < 50000u && (ADC3->CR & ADC_CR_ADEN); w++) {
            __NOP();
        }
    }
    /* RM0468 §27.4.6: thoát ngủ sâu trước, bật bộ ổn áp ở lần ghi sau rồi đợi ít nhất 20 µs. */
    ADC3->CR &= ~ADC_CR_DEEPPWD;
    (void)ADC3->CR;
    __DSB();
    ADC3->CR |= ADC_CR_ADVREGEN;
    (void)ADC3->CR;
    __DSB();
    for (volatile uint32_t w = 0u; w < 25000u; w++) {
        __NOP();
    }
    const uint32_t presc_bits = use_hse ? ADC_CCR_PRESC_0 : ADC_CCR_PRESC_1;
    ADC3_COMMON->CCR = (ADC3_COMMON->CCR & ~(ADC_CCR_CKMODE | ADC_CCR_PRESC)) | presc_bits | ADC_CCR_TSEN | ADC_CCR_VREFEN;
    __DSB();
    /* Đợi khoảng 145 µs cho cảm biến nhiệt và VREFINT ổn định rồi mới hiệu chuẩn. */
    for (volatile uint32_t w = 0u; w < 80000u; w++) {
        __NOP();
    }
    ADC3->CR &= ~ADC_CR_ADCALDIF;
    ADC3->CR |= ADC_CR_ADCAL;
    for (uint32_t w = 0u; w < 250000u && (ADC3->CR & ADC_CR_ADCAL); w++) {
        __NOP();
    }
    if (ADC3->CR & ADC_CR_ADCAL) return;
    /* RM0468 §27.4.8: sau khi hiệu chuẩn phải đợi ít nhất 4 nhịp ADC mới được bật ADEN. */
    for (volatile uint32_t w = 0u; w < 2000u; w++) {
        __NOP();
    }
    ADC3->CFGR = ADC_CFGR_OVRMOD;
    /* Kênh 17 = cảm biến nhiệt, kênh 18 = VREFINT; lấy mẫu 640,5 nhịp (≈ 51 µs, yêu cầu ≥ 10 µs). */
    ADC3->SMPR2 = (ADC3->SMPR2 & ~((7u << 21u) | (7u << 24u) | (7u << 27u))) | (7u << 21u) | (7u << 24u) | (7u << 27u);
    ADC3->ISR = ADC_ISR_ADRDY | ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
    for (uint32_t en_try = 0u; en_try < 4u && !(ADC3->ISR & ADC_ISR_ADRDY); en_try++) {
        ADC3->CR |= ADC_CR_ADEN;
        for (uint32_t w = 0u; w < 25000u && !(ADC3->ISR & ADC_ISR_ADRDY); w++) {
            __NOP();
        }
    }
    if (!(ADC3->ISR & ADC_ISR_ADRDY)) return;
    adc3_san_sang = 1u;
    adc3_dang_do_nhiet = 0u;
    adc3_dang_do = 0u;
    /* Đo mỗi kênh một lần để có số ngay khi khởi động. */
    for (uint8_t ph = 0u; ph < 2u; ph++) {
        const uint32_t ch = ph ? 17u : 18u;
        ADC3->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
        ADC3->SQR1 = (ch << 6u);
        __DSB();
        ADC3->CR |= ADC_CR_ADSTART;
        for (uint32_t w = 0u; w < 100000u && !(ADC3->ISR & ADC_ISR_EOC); w++) {
            __NOP();
        }
        if (ADC3->ISR & ADC_ISR_EOC) {
            adc3_xu_ly_mau(ph, ADC3->DR & 0x0FFFu);
        }
    }
}

/* Vòng lặp chính gọi liên tục: mỗi 500 ms bắt đầu đo một kênh, lần sau quay lại lấy kết quả, không đứng chờ ADC.
 * Hai kênh đo xen kẽ nên mỗi kênh có số mới sau 1 giây. [v461: adc3_poll_internal_sensors_1hz] */
static void adc3_do_1hz(uint32_t now_ms) {
    if (!adc3_san_sang) return;
    if (adc3_dang_do) {
        if (ADC3->ISR & ADC_ISR_EOC) {
            const uint32_t raw12 = ADC3->DR & 0x0FFFu;
            adc3_dang_do = 0u;
            adc3_xu_ly_mau(adc3_dang_do_nhiet, raw12);
            adc3_dang_do_nhiet ^= 1u;
        } else if ((uint32_t)(now_ms - adc3_lan_cuoi_ms) > 50u) {
            ADC3->CR |= ADC_CR_ADSTP;
            adc3_dang_do = 0u;
        }
        return;
    }
    if ((uint32_t)(now_ms - adc3_lan_cuoi_ms) >= 500u) {
        const uint32_t ch = adc3_dang_do_nhiet ? 17u : 18u;
        ADC3->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
        ADC3->SQR1 = (ch << 6u);
        __DSB();
        ADC3->CR |= ADC_CR_ADSTART;
        adc3_lan_cuoi_ms = now_ms;
        adc3_dang_do = 1u;
    }
}

/* ===========================================================================================================================
 * MỤC 6. HẰNG SỐ CHUYỂN ĐỘNG, SƠ ĐỒ CHÂN, BIẾN TRẠNG THÁI
 * ========================================================================================================================== */
#define AXES      6u
#define QUEUE_CAP 64u /* số đoạn tối đa trong hàng đợi, phải là lũy thừa của 2 */

/* Chế độ MOVE: mỗi tick 10 µs có tối đa 1 xung. */
#define TICK_US           10u
#define STEP_LIMIT_HZ     50000u /* xung/s */
#define ACCEL_LIMIT_HZ_S  20000u /* xung/s² */
#define DMA_BSRR_SLOT_US  5u     /* một slot DMA */
#define TIM8_DMA_SLOT_ARR 1374u  /* 5 µs ở 275 MHz */

/* Chế độ PVT: slot 2,5 µs, tức 400 000 slot mỗi giây. */
#define TIM8_PVT_SLOT_ARR     686u    /* 2,5 µs ở 275 MHz */
#define PVT_MAX_STEP_HZ       200000u /* trục 1-3 */
#define PVT_WRIST_MAX_STEP_HZ 50000u  /* trục 4-6 */
#define MIN_STEP_GAP          2u      /* khoảng cách tối thiểu giữa hai xung, tính bằng slot */
#define PVT_MAX_ACCEL_HZ_S    200000u
#define PVT_PEAK_STEP_HZ      201000.0 /* đỉnh tốc độ cho phép, dư 0,5 % cho sai số làm tròn */
#define PVT_DT_SLOTS_MIN      800u     /* đoạn ngắn nhất 2 ms */
#define PVT_DT_SLOTS_MAX      24000u   /* đoạn dài nhất 60 ms */

#define WATCHDOG_MS 200u /* máy tính im quá thời gian này coi là mất liên lạc */
#ifndef ROBOT_ENABLE_IWDG
#define ROBOT_ENABLE_IWDG 1 /* 1 = bật watchdog phần cứng (tự bỏ qua khi đang gắn debugger) */
#endif
#ifndef IWDG_TIMEOUT_MS
#define IWDG_TIMEOUT_MS 2000u /* vòng lặp chính treo quá thời gian này thì chip khởi động lại */
#endif
#define SUPERVISOR_HZ        1000u /* nhịp TIM6 khi robot nghỉ */
#define SUPERVISOR_ACTIVE_HZ 2000u /* nhịp TIM6 khi robot đang bật */
#define USART_BAUD           460800u

typedef struct {
    GPIO_TypeDef *port;
    uint8_t pin;
} chan_t;

typedef struct {
    TIM_TypeDef *tim;
    chan_t a, b;
    uint8_t afa, afb, bits, invert; /* chức năng chân A, B; số bit bộ đếm; 1 = đảo chiều đếm */
} enc_cfg_t;

/* Một đoạn chuyển động trong hàng đợi (232 byte). */
typedef struct {
    int32_t dich[AXES];    /* vị trí lệnh cuối đoạn, tuyệt đối (xung) */
    int32_t dp[AXES];      /* số xung phải phát trong đoạn (PVT) */
    int64_t vel_q46[AXES]; /* hệ số sai phân tiến Q17.46: vận tốc, gia tốc, giật mỗi slot */
    int64_t acc_q46[AXES];
    int64_t jrk_q46[AXES];
    uint32_t toc_do_tb_hz[AXES]; /* tốc độ trung bình, dùng khi tính đổi feed */
    uint32_t so_slot;            /* độ dài đoạn PVT, slot 2,5 µs */
    uint32_t feed_max_q24;       /* feed cao nhất đoạn này chịu được */
    uint16_t so_tick;            /* độ dài đoạn MOVE, tick 10 µs */
    uint8_t seq;
    uint8_t la_pvt;
} doan_t;

_Static_assert((sizeof(doan_t) % 4u) == 0u, "doan_t phai la boi so cua 4 byte");

/* Bộ phát xung của một trục ở chế độ PVT. */
typedef struct {
    int64_t pos_q46; /* phần lẻ vị trí, bước Q17.46 */
    int64_t vel_q46;
    int64_t acc_q46;
    int64_t jrk_q46;
    int32_t da_phat;     /* số xung quỹ đạo đã tính ra trong đoạn */
    int32_t can_phat;    /* số xung phải đủ khi hết đoạn */
    int32_t xung_no;     /* số xung chờ phát (dấu là chiều), gồm cả xung bù LQR/LQG */
    int8_t chieu;        /* chiều DIR hiện tại */
    uint8_t giu_muc_cao; /* số slot còn phải giữ STEP ở mức cao */
    uint8_t nghi;        /* số slot còn phải nghỉ trước xung sau */
    uint8_t cho_dir;     /* số slot còn phải chờ sau khi đổi DIR */
    uint8_t kieu_xung;   /* 0: cao 2 nghỉ 2; 1: cao 2 nghỉ 1; 2: cao 1 nghỉ 1 */
} truc_pvt_t;

/* Chân của từng trục; chỉ số 0..5 = trục 1..6. */
static const chan_t chan_step[AXES] = {{GPIOE, 9}, {GPIOB, 4}, {GPIOD, 12}, {GPIOA, 0}, {GPIOC, 6}, {GPIOE, 5}};
static const chan_t chan_dir[AXES] = {{GPIOD, 0}, {GPIOD, 1}, {GPIOD, 3}, {GPIOD, 4}, {GPIOD, 5}, {GPIOD, 6}};
static const uint8_t step_cong[AXES] = {4u, 1u, 3u, 0u, 2u, 4u}; /* chân STEP thuộc cổng nào: 0 = A ... 4 = E */
/* Bit SET và RESET của chân STEP trong BSRR: XOR vào giá trị "hạ STEP" thì thành "nâng STEP". */
static const uint32_t step_bsrr[AXES] = {(1u << 9) | (1u << 25), (1u << 4) | (1u << 20), (1u << 12) | (1u << 28),
                                         (1u << 0) | (1u << 16), (1u << 6) | (1u << 22), (1u << 5) | (1u << 21)};
static const uint32_t dir_bit[AXES] = {1u << 0, 1u << 1, 1u << 3, 1u << 4, 1u << 5, 1u << 6}; /* trên cổng D */
static const chan_t chan_ena[AXES] = {{GPIOE, 2}, {GPIOE, 6}, {GPIOE, 7}, {GPIOE, 8}, {GPIOE, 10}, {GPIOE, 12}};
static const chan_t chan_alm[AXES] = {{GPIOF, 2}, {GPIOF, 3}, {GPIOF, 4}, {GPIOF, 5}, {GPIOE, 13}, {GPIOE, 14}};
static const chan_t chan_phanh = {GPIOB, 14};
static const chan_t chan_estop = {GPIOC, 0};

/* --- Phanh, dừng khẩn, driver. Các bộ đếm thời gian tính bằng nửa mili-giây. --- */
static volatile uint8_t phanh_da_nha;    /* 1 = đang cấp điện nhả phanh */
#define ESTOP_DEBOUNCE_TICKS      10u    /* mức thấp liền 5 ms mới coi là nhấn */
#define ESTOP_BOOT_SETTLE_HALF_MS 10u    /* bỏ qua 5 ms đầu sau khi khởi động */
#define ESTOP_RELEASE_HALF_MS     40u    /* mức cao liền 20 ms mới coi là đã nhả */
#define BRAKE_HOLD_ENA_HALF_MS    50u    /* giữ ENA thêm 25 ms cho phanh kẹp */
static volatile uint8_t estop_ngat = 0u; /* 1 = dừng khẩn đang tác động */
static volatile uint8_t estop_chot = 0u; /* 1 = đã nhấn lúc robot đang bật, phải xóa bằng lệnh */
static uint8_t estop_cho_on_dinh = 0u;
static uint8_t estop_dem_cao = 0u;
static uint8_t estop_dem_thap = 0u;
static volatile uint16_t ena_giu_them = 0u; /* thời gian còn giữ ENA sau khi dừng */
static volatile uint8_t bo_qua_estop;       /* 1 = bỏ qua nút dừng khẩn (lệnh BYPASS), tự về 0 khi mất liên lạc */

/* --- Số liệu tự theo dõi, xem bằng debugger. --- */
static volatile uint32_t dma_ma_loi; /* mọi cờ lỗi DMA từng gặp */
static volatile uint32_t dma_so_lan_kiem;
static volatile uint8_t dma_kiem_dat = 1;
static volatile uint32_t phanh_dap_ung_us; /* thời gian thực hiện lệnh nhả phanh; quá 500 µs là không đạt */
static volatile uint8_t phanh_dap_ung_dat = 1;

static const enc_cfg_t enc_cau_hinh[AXES] = {
    {TIM1, {GPIOA, 8}, {GPIOE, 11}, 1, 1, 16, 1u},   {TIM2, {GPIOA, 15}, {GPIOB, 3}, 1, 1, 32, 1u},
    {TIM3, {GPIOA, 6}, {GPIOA, 7}, 2, 2, 16, 0u},    {TIM4, {GPIOB, 6}, {GPIOB, 7}, 2, 2, 16, 0u},
    {TIM23, {GPIOF, 0}, {GPIOF, 1}, 13, 13, 32, 1u}, {TIM24, {GPIOF, 11}, {GPIOF, 12}, 14, 14, 32, 1u},
};

/* --- Vùng nhớ. SRAM1/SRAM2 miền D2: DMA đọc được, không cache. DTCM: CPU truy cập không chờ, DMA1/DMA2 không đọc được.
 * DTCM không được mã khởi động xóa, nên giá trị đầu của các biến ROBOT_SEC_DTCM đặt trong khoi_tao_bien_dtcm(). */
#define ROBOT_DMA_USED_ALIGN32 __attribute__((used, section(".d2_sram1"), aligned(32)))
#define ROBOT_SEC_D2_SRAM1     __attribute__((section(".d2_sram1"), aligned(32)))
#define ROBOT_SEC_D2_SRAM2     __attribute__((section(".d2_sram2"), aligned(32)))
#define ROBOT_SEC_DTCM         __attribute__((section(".dtcm.hot"), aligned(8)))

/* --- Hàng đợi chuyển động: vòng lặp chính ghi ở hd_head, ngắt phát xung lấy ở hd_tail. --- */
static doan_t hang_doi[QUEUE_CAP] ROBOT_SEC_DTCM;
static doan_t doan_chay ROBOT_SEC_DTCM; /* đoạn đang phát */
static truc_pvt_t truc_pvt[AXES] ROBOT_SEC_DTCM;
static volatile uint8_t hd_head ROBOT_SEC_DTCM;
static volatile uint8_t hd_tail ROBOT_SEC_DTCM;
static volatile uint8_t hd_so_doan ROBOT_SEC_DTCM;       /* số đoạn đang chờ */
static volatile uint8_t dang_chuyen_dong ROBOT_SEC_DTCM; /* 1 = đang phát xung */
static volatile uint8_t da_home ROBOT_SEC_DTCM;          /* đã lấy gốc */
static volatile uint8_t da_arm ROBOT_SEC_DTCM;           /* nút ON đã bật bằng lệnh ARM */
static volatile uint8_t step_dang_cao ROBOT_SEC_DTCM;    /* không còn dùng, giữ chỗ để ảnh nạp không đổi */
static volatile uint8_t hd_chot_day ROBOT_SEC_DTCM;      /* hàng đợi vừa đầy, đợi vơi bớt mới nhận tiếp */
static volatile uint8_t thu_tu_bat ROBOT_SEC_DTCM;       /* 1 = đang kiểm thứ tự khung chuyển động */
static volatile uint8_t thu_tu_cho ROBOT_SEC_DTCM;       /* seq của khung đang chờ */
static volatile uint8_t thu_tu_da_nhan ROBOT_SEC_DTCM;   /* số khung đã nhận gần đây, tối đa 64 */

/* Tắt kiểm thứ tự khung chuyển động (gọi trong vùng khóa ngắt). [v461: strict_seq_reset_locked] */
static inline void thu_tu_dat_lai(void) {
    thu_tu_bat = 0u;
    thu_tu_cho = 0u;
    thu_tu_da_nhan = 0u;
}

static volatile uint16_t move_da_qua_cu ROBOT_SEC_DTCM;   /* không còn dùng, giữ chỗ để ảnh nạp không đổi */
static volatile int32_t vi_tri_lenh[AXES] ROBOT_SEC_DTCM; /* số xung đã thật sự ra chân, tính từ gốc */
static uint32_t dda_so_xung[AXES] ROBOT_SEC_DTCM;         /* MOVE: số xung mỗi trục trong đoạn */
static uint32_t dda_tich_luy[AXES] ROBOT_SEC_DTCM;        /* MOVE: bộ tích lũy chia xung */
static int8_t dda_chieu[AXES] ROBOT_SEC_DTCM;
static int32_t toc_do_cuoi_hz[AXES] ROBOT_SEC_DTCM; /* tốc độ cuối của đoạn mới nhận gần nhất */

/* --- Encoder. --- */
static uint32_t enc_tho_truoc[AXES];
static int64_t enc_dem[AXES], enc_goc[AXES]; /* số đếm cộng dồn và giá trị tại gốc */
static volatile uint8_t enc_tran;            /* lệch quá khoảng int32 so với gốc */
static volatile uint8_t on_dang_bat ROBOT_SEC_DTCM;

/* --- Vị trí lúc mất kết nối, máy tính đọc lại bằng lệnh 0x2D. --- */
static volatile uint8_t mkn_co_luu;
static volatile int32_t mkn_buoc[AXES];
static volatile int32_t mkn_enc[AXES];

/* --- Hệ số tốc độ chạy (feed), dạng Q24: 2^24 = 100 %. Feed chỉ kéo giãn thời gian, không đổi đường đi và độ rộng xung. --- */
#define FEED_ONE              (1u << 24)
#define FEED_ONE_Q24          FEED_ONE
#define FEED_MIN_PERMILLE     50u
#define FEED_MAX_PERMILLE     1500u
#define FEED_DEFAULT_PERMILLE 1000u
#define FEED_MIN_Q24          ((uint32_t)(((uint64_t)FEED_MIN_PERMILLE * (uint64_t)FEED_ONE_Q24 + 500ULL) / 1000ULL))
#define FEED_MAX_Q24          ((uint32_t)(((uint64_t)FEED_MAX_PERMILLE * (uint64_t)FEED_ONE_Q24 + 500ULL) / 1000ULL))
#define FEED_RAMP_HZ_S        ACCEL_LIMIT_HZ_S
static volatile uint8_t yc_tam_dung ROBOT_SEC_DTCM;   /* đã yêu cầu PAUSE, đang giảm tốc */
static volatile uint8_t dang_tam_dung ROBOT_SEC_DTCM; /* đã đứng yên giữa đường */
static volatile uint32_t feed_dat_q24 ROBOT_SEC_DTCM; /* mức người dùng đặt */
static volatile uint16_t feed_dat_phan_nghin ROBOT_SEC_DTCM;
static uint32_t feed_q24 ROBOT_SEC_DTCM;     /* mức đang áp dụng */
static uint32_t feed_pha_q24 ROBOT_SEC_DTCM; /* feed_q24 chặn ở 100 %, không còn nơi đọc */
static uint32_t feed_don_q24 ROBOT_SEC_DTCM; /* phần slot cộng dồn; đủ 2^24 thì tính thêm một slot quỹ đạo */
static uint32_t feed_dau_q24 ROBOT_SEC_DTCM; /* đường cong S: mức đầu, mức đích, tiến trình u */
static uint32_t feed_dich_q24 ROBOT_SEC_DTCM;
static uint32_t feed_u_q24 ROBOT_SEC_DTCM;
static uint32_t feed_truoc_q24 ROBOT_SEC_DTCM; /* mức của nửa bộ đệm trước, để nội suy từng slot */
static uint8_t feed_noi_suy ROBOT_SEC_DTCM;
static int16_t move_xung_no[AXES] ROBOT_SEC_DTCM;      /* MOVE: xung chờ phát */
static uint32_t tam_dung_gia_toc[AXES] ROBOT_SEC_DTCM; /* gia tốc giảm tốc khi PAUSE, xung/s² */
static uint64_t feed_so_du ROBOT_SEC_DTCM;
static unsigned feed_truc_chan ROBOT_SEC_DTCM; /* trục đang quyết định tốc độ đổi feed */

/* --- Thử trên bàn: chạy bộ phát thật nhưng ghi vào bench_dich thay vì chân GPIO (chỉ khi ROBOT_COMMISSIONED = 0). --- */
static uint8_t bench_che_do;
static volatile uint32_t bench_dich[8] ROBOT_DMA_USED_ALIGN32;
_Static_assert((sizeof(bench_dich) % 32u) == 0u, "bench_dich phai tron dong cache 32 byte");
#if BENCH_LOOPBACK_SELF_TEST
/* Sai lệch chu kỳ ngắt phát xung, xem bằng debugger. */
static volatile uint32_t ngat_dma_lan_truoc;
static volatile uint32_t ngat_dma_so_lan;
static volatile uint32_t ngat_dma_min = 0xFFFFFFFFu;
static volatile uint32_t ngat_dma_max;
static volatile uint32_t ngat_dma_lech_ns;
static volatile uint8_t ngat_dma_lech_dat = 1;
#endif
static uint32_t cpu_mhz = 550u;
static uint32_t ngat_dma_chuan = 550u * 320u; /* chu kỳ đúng, tính bằng nhịp CPU */
static uint32_t ngat_dma_lech_max = 11u;      /* sai lệch cho phép: 20 ns */
static uint8_t driver_dang_bat;               /* mặt nạ driver đang bật ENA */

/* --- UART. Mọi vòng đệm: head = chỗ ghi tiếp, tail = chỗ lấy tiếp, bằng nhau là rỗng. --- */
static volatile uint32_t rx_lan_cuoi_ms; /* lần cuối nhận được lệnh hợp lệ */
#define UART_RX_RING_SIZE 8192u
#define UART_RX_RING_MASK (UART_RX_RING_SIZE - 1u)
#define UART_TX_RING_SIZE 2048u
#define UART_TX_RING_MASK (UART_TX_RING_SIZE - 1u)
static uint8_t rx_ring[8192] ROBOT_SEC_D2_SRAM2; /* DMA2 Stream0 ghi vòng tròn */
static volatile uint16_t rx_head, rx_tail;
static volatile uint32_t rx_dma_epoch = 0u; /* tăng mỗi lần phải khởi động lại DMA thu */
static volatile uint8_t rx_overflow;
static volatile uint8_t rx_overflow_latched = 0u; /* giữ tới khi đã báo trong STATUS */
static uint8_t tx_ring[2048] ROBOT_SEC_D2_SRAM2;
_Static_assert(sizeof(tx_ring) == UART_TX_RING_SIZE, "tx_ring sai kich thuoc");
static uint8_t uart_tx_dma_buf[UART_TX_RING_SIZE] ROBOT_SEC_D2_SRAM2 __attribute__((used)); /* địa chỉ ban đầu của DMA phát */
_Static_assert(sizeof(uart_tx_dma_buf) == UART_TX_RING_SIZE, "uart_tx_dma_buf sai kich thuoc");
_Static_assert(sizeof(rx_ring) == UART_RX_RING_SIZE, "rx_ring sai kich thuoc");
_Static_assert((UART_RX_RING_SIZE & UART_RX_RING_MASK) == 0u, "UART_RX_RING_SIZE phai la luy thua cua 2");
_Static_assert((UART_TX_RING_SIZE & UART_TX_RING_MASK) == 0u, "UART_TX_RING_SIZE phai la luy thua cua 2");
static volatile uint16_t tx_head, tx_tail;
static volatile uint16_t tx_dma_len; /* số byte DMA đang gửi */
static volatile uint8_t tx_dma_busy;
static volatile uint32_t uart_rx_parity;
static volatile uint32_t baud_brr_cu = 0u; /* đổi baud mà 500 ms không có lệnh nào thì quay về tốc độ cũ */
static volatile uint32_t baud_luc_doi_ms = 0u;
static volatile uint8_t baud_cho_xac_nhan = 0u;
#define CTRL_TX_EXT_SIZE 2048u
#define CTRL_TX_EXT_MASK 2047u
static uint8_t ctrl_tx_ring[256] ROBOT_SEC_D2_SRAM2; /* vòng ưu tiên cho ACK, NACK và vòng phụ khi vòng này đầy */
static uint8_t ctrl_tx_ext_ring[CTRL_TX_EXT_SIZE] ROBOT_SEC_D2_SRAM2;
static volatile uint16_t ctrl_tx_head, ctrl_tx_tail;
static volatile uint16_t ctrl_tx_ext_head, ctrl_tx_ext_tail;

/* Còn khung ưu tiên chưa đẩy sang vòng TX chính không. [v461: ctrl_tx_has_pending] */
static inline int utx_con_cho(void) { return (ctrl_tx_tail != ctrl_tx_head) || (ctrl_tx_ext_tail != ctrl_tx_ext_head); }

static volatile uint32_t uart_tx_dropped; /* số khung phải bỏ vì đường phát đầy */
static giai_khung_t giai_khung;
static volatile uint32_t uart_rx_total, uart_rx_framing, uart_rx_noise, uart_rx_overrun;
static volatile uint8_t status_alarm;
static uint32_t dma_duong_truyen_kq; /* kết quả tự kiểm lúc khởi động: 1 đạt, 2 hỏng */
static uint32_t dma_chay_thu_kq;

/* --- Bảng sóng: mỗi cổng A-E một dòng, mỗi slot một từ BSRR. DMA1 đọc song_dma theo vòng, CPU tính trước từng nửa
 * vào song_tam (DTCM) rồi MDMA chép sang. MOVE dùng 128 slot 5 µs, PVT dùng 256 slot 2,5 µs. --- */
#define STEP_DMA_PORTS 5u
#define STEP_DMA_SLOTS 128u
#define STEP_DMA_HALF  64u
#define PVT_DMA_SLOTS  256u
#define PVT_DMA_HALF   128u
static uint32_t song_dma[STEP_DMA_PORTS][PVT_DMA_SLOTS] ROBOT_SEC_D2_SRAM1;
_Static_assert((sizeof(song_dma) % 32u) == 0u, "song_dma phai tron dong cache 32 byte");
static uint32_t song_tam[STEP_DMA_PORTS][PVT_DMA_HALF] ROBOT_SEC_DTCM __attribute__((aligned(32), used));
static uint32_t song_nghi[STEP_DMA_PORTS][PVT_DMA_HALF] ROBOT_SEC_DTCM
__attribute__((aligned(32), used));                                                         /* STEP thấp cả nửa */
static uint32_t song_khong[PVT_DMA_HALF] ROBOT_SEC_DTCM __attribute__((aligned(32), used)); /* không còn dùng, giữ chỗ */
static uint8_t song_nghi_san_sang ROBOT_SEC_DTCM;
static volatile uint8_t mdma_dang_chep ROBOT_SEC_DTCM;
static const uint32_t (*mdma_nguon)[PVT_DMA_HALF] ROBOT_SEC_DTCM; /* việc MDMA đang làm, để chép lại nếu lỗi */
static uint16_t mdma_slot ROBOT_SEC_DTCM;
static uint16_t mdma_so_slot ROBOT_SEC_DTCM;
/* Từ BSRR hạ mọi chân STEP của từng cổng A-E (bản gốc ở Flash, bản cho DMA ở SRAM1, bản cho CPU ở DTCM). */
static const uint32_t step_ha_goc[8] = {1u << 16, 1u << 20, 1u << 22, 1u << 28, (1u << 25) | (1u << 21), 0u, 0u, 0u};
static uint32_t step_ha_sram[8] ROBOT_SEC_D2_SRAM1;
static int32_t vi_tri_nap[AXES] ROBOT_SEC_DTCM;             /* vị trí tính tới slot vừa nạp, đi trước vi_tri_lenh */
static int32_t nua_delta[2][AXES] ROBOT_SEC_DTCM;           /* số xung trong từng nửa bộ đệm */
static uint16_t slot_delta[2][PVT_DMA_HALF] ROBOT_SEC_DTCM; /* xung từng slot, 2 bit mỗi trục; dùng khi dừng giữa chừng */
static uint16_t nua_co_xung[2] ROBOT_SEC_DTCM;              /* số slot có việc trong từng nửa; 0 = nửa trống */
static volatile uint16_t dma_so_slot ROBOT_SEC_DTCM;
static volatile uint16_t dma_nua_slot ROBOT_SEC_DTCM;
static volatile uint8_t dang_pvt ROBOT_SEC_DTCM; /* 1 = bộ phát đang ở chế độ PVT, 0 = MOVE */
static uint32_t pvt_slot_con ROBOT_SEC_DTCM;     /* số slot còn lại của đoạn PVT */
static uint16_t move_tick_da_qua ROBOT_SEC_DTCM;
static uint8_t dang_sinh_xung ROBOT_SEC_DTCM; /* 1 = đang tính dở một đoạn */
static uint8_t move_pha ROBOT_SEC_DTCM;       /* MOVE: 0 = slot nâng STEP, 1 = slot hạ STEP */
static uint8_t move_tick_co_xung ROBOT_SEC_DTCM;
static volatile uint8_t dma_dang_chay ROBOT_SEC_DTCM;
static volatile uint8_t dma_nua_dang_phat ROBOT_SEC_DTCM;
static volatile uint8_t dma_loi ROBOT_SEC_DTCM;
static uint32_t step_ha_dtcm[8] ROBOT_SEC_DTCM;
static uint8_t step_cong_dtcm[AXES] ROBOT_SEC_DTCM;
static uint32_t step_bsrr_dtcm[AXES] ROBOT_SEC_DTCM;
static uint32_t dir_bit_dtcm[AXES] ROBOT_SEC_DTCM;
static volatile uint32_t dma1_chu_ky_chen ROBOT_SEC_DTCM; /* nhịp CPU ngắt DMA1 đã dùng, để trừ khi đo TIM6 */

/* Đặt feed về một mức và coi như đã ổn định ở mức đó. Đối số được đọc nhiều lần; gọi trong vùng khóa ngắt. */
#define FEED_DAT_LAI(toc_do)                                            \
    feed_q24 = (toc_do);                                                \
    feed_pha_q24 = ((toc_do) > FEED_ONE_Q24) ? FEED_ONE_Q24 : (toc_do); \
    feed_don_q24 = 0u;                                                  \
    feed_dau_q24 = (toc_do);                                            \
    feed_dich_q24 = (toc_do);                                           \
    feed_u_q24 = FEED_ONE_Q24;                                          \
    feed_truoc_q24 = (toc_do);                                          \
    feed_noi_suy = 0u;                                                  \
    feed_truc_chan = AXES;                                              \
    feed_so_du = 0ULL

/* DTCM không được mã khởi động xóa hay nạp giá trị đầu, nên mọi biến ROBOT_SEC_DTCM phải gán ở đây trước khi dùng.
 * Đồng thời chép bảng chân STEP/DIR và bảng CRC từ Flash sang DTCM cho ngắt phát xung đọc. [v461: Motion_Init_DTCM_Defaults] */
static __attribute__((unused)) void khoi_tao_bien_dtcm(void) {
    hd_head = 0u;
    hd_tail = 0u;
    hd_so_doan = 0u;
    dang_chuyen_dong = 0u;
    da_home = 0u;
    da_arm = 0u;
    step_dang_cao = 0u;
    hd_chot_day = 0u;
    thu_tu_dat_lai();
    move_da_qua_cu = 0u;
    on_dang_bat = 0u;
    yc_tam_dung = 0u;
    dang_tam_dung = 0u;
    feed_dat_q24 = FEED_ONE_Q24;
    feed_dat_phan_nghin = FEED_DEFAULT_PERMILLE;
    feed_q24 = FEED_ONE_Q24;
    feed_pha_q24 = FEED_ONE_Q24;
    feed_don_q24 = 0u;
    feed_dau_q24 = FEED_ONE_Q24;
    feed_dich_q24 = FEED_ONE_Q24;
    feed_u_q24 = FEED_ONE_Q24;
    feed_truoc_q24 = FEED_ONE_Q24;
    feed_noi_suy = 0u;
    feed_so_du = 0ULL;
    feed_truc_chan = AXES;
    memset(move_xung_no, 0, sizeof(move_xung_no));
    for (unsigned i = 0u; i < AXES; i++) {
        tam_dung_gia_toc[i] = ACCEL_LIMIT_HZ_S;
        step_cong_dtcm[i] = step_cong[i];
        step_bsrr_dtcm[i] = step_bsrr[i];
        dir_bit_dtcm[i] = dir_bit[i];
    }
    for (unsigned r = 0u; r < 8u; r++) {
        step_ha_dtcm[r] = step_ha_sram[r];
    }
    dma1_chu_ky_chen = 0u;
    nua_co_xung[0] = 0u;
    nua_co_xung[1] = 0u;
    memset(slot_delta, 0, sizeof(slot_delta));
    dma_so_slot = STEP_DMA_SLOTS;
    dma_nua_slot = STEP_DMA_HALF;
    dang_pvt = 0u;
    pvt_slot_con = 0u;
    move_tick_da_qua = 0u;
    dang_sinh_xung = 0u;
    move_pha = 0u;
    move_tick_co_xung = 0u;
    dma_dang_chay = 0u;
    dma_nua_dang_phat = 0u;
    dma_loi = 0u;
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {
        const uint32_t rst = step_ha_sram[p];
        for (unsigned k = 0u; k < PVT_DMA_HALF; k++) {
            song_nghi[p][k] = rst;
            song_tam[p][k] = rst;
        }
    }
    memset(song_khong, 0, sizeof(song_khong));
    song_nghi_san_sang = 1u;
    mdma_dang_chep = 0u;
    mdma_nguon = NULL;
    mdma_slot = 0u;
    mdma_so_slot = PVT_DMA_HALF;
    for (unsigned c = 0u; c < 256u; c++) {
        crc16_bang_dtcm[c] = crc16_bang[c];
    }
    cordic_dat = 0u;
    mdma_song_dat = 0u;
    mdma_so_lan_chep = 0u;
}

/* Số liệu của lần chạy gần nhất, gửi trong khung chẩn đoán. */
static volatile uint32_t dot_chay;        /* số thứ tự lần chạy */
static volatile uint32_t dot_bat_dau_ms;  /* lúc nhận đoạn đầu tiên */
static volatile uint32_t dot_het_doan_ms; /* lúc phát xong */
static volatile uint32_t dot_so_doan;     /* số đoạn đã nhận */
static volatile uint32_t dot_so_lan_can;  /* 1 = chạy liền một mạch; UINT32_MAX = bị dừng giữa chừng */
static uint8_t status_seq;
static uint8_t dma_canh_tick, dma_dung_yen_ms; /* TIM6 theo dõi DMA phát xung có đứng yên không */
static uint16_t dma_ndtr_truoc;
static void feed_cap_nhat(unsigned logical_ticks);
ROBOT_ITCM_FUNC static void enc_doc(void);
/* Thời gian chạy của ngắt giám sát và của phần tính trước xung (nhịp CPU). */
static volatile uint32_t giam_sat_so_ngat, giam_sat_chu_ky, giam_sat_chu_ky_max, nap_chu_ky_max;
static uint32_t giam_sat_hz = SUPERVISOR_HZ;
static volatile uint32_t giam_sat_hz_max = SUPERVISOR_HZ; /* nhịp TIM6 lúc đo được giá trị lớn nhất */
/* Năm luồng DMA1, mỗi luồng ghi BSRR của một cổng A-E, cùng nhịp TIM8. */
static DMA_Stream_TypeDef *const dma_luong[STEP_DMA_PORTS] = {DMA1_Stream0, DMA1_Stream1, DMA1_Stream2, DMA1_Stream3,
                                                              DMA1_Stream4};
static DMAMUX_Channel_TypeDef *const dma_mux[STEP_DMA_PORTS] = {DMAMUX1_Channel0, DMAMUX1_Channel1, DMAMUX1_Channel2,
                                                                DMAMUX1_Channel3, DMAMUX1_Channel4};
static GPIO_TypeDef *const dma_cong[STEP_DMA_PORTS] = {GPIOA, GPIOB, GPIOC, GPIOD, GPIOE};
static const uint32_t dma_yeu_cau[STEP_DMA_PORTS] = {DMA_REQUEST_TIM8_UP, DMA_REQUEST_TIM8_CH1, DMA_REQUEST_TIM8_CH2,
                                                     DMA_REQUEST_TIM8_CH3, DMA_REQUEST_TIM8_CH4};

/* ===========================================================================================================================
 * MỤC 7. AN TOÀN: ALARM, DỪNG KHẨN, ĐIỀU KIỆN CHẠY, ENA
 * ========================================================================================================================== */

/* Đặt một chân lên mức cao (`high` ≠ 0) hoặc thấp bằng một lệnh ghi BSRR. [v461: write_pin] */
static void ghi_chan(chan_t p, int high) { p.port->BSRR = 1u << (p.pin + (high ? 0u : 16u)); }

/* Đọc 6 chân ALM của driver, trả mặt nạ bit (1 = driver đang báo lỗi). ALM tích cực mức thấp:
 * PF2…PF5 là trục 1–4, PE13–PE14 là trục 5–6. [v461: read_alarm_raw_once] */
static inline uint8_t alarm_doc_tho(void) {
    uint32_t pf = (GPIOF->IDR >> 2u) & 0x0Fu;
    uint32_t pe = (GPIOE->IDR >> 13u) & 0x03u;
    return (uint8_t)((~(pf | (pe << 4u))) & 0x3Fu);
}

/* Đọc ALM ba lần liền, lấy kết quả theo đa số để bỏ nhiễu nhọn; cập nhật `status_alarm`. [v461: read_alarm_majority3] */
ROBOT_ITCM_FUNC static uint8_t alarm_doc_2_tren_3(void) {
    uint8_t s0 = alarm_doc_tho();
    __asm volatile("" ::: "memory");
    uint8_t s1 = alarm_doc_tho();
    __asm volatile("" ::: "memory");
    uint8_t s2 = alarm_doc_tho();
    uint8_t voted = (uint8_t)(((s0 & s1) | (s1 & s2) | (s0 & s2)) & 0x3Fu);
    status_alarm = voted;
    return voted;
}

/* Đọc nút dừng khẩn ở PC0, lấy 2 trên 3 lần đọc. Trả 1 khi chân ở mức cao = nút đang nhả và dây còn tốt;
 * mức thấp = đã nhấn hoặc đứt dây. [v461: read_estop_raw_high] */
static uint8_t estop_chan_dang_ho(void) {
    uint8_t s0 = (uint8_t)((GPIOC->IDR >> 0u) & 1u);
    __asm volatile("" ::: "memory");
    uint8_t s1 = (uint8_t)((GPIOC->IDR >> 0u) & 1u);
    __asm volatile("" ::: "memory");
    uint8_t s2 = (uint8_t)((GPIOC->IDR >> 0u) & 1u);
    return (uint8_t)((s0 & s1) | (s1 & s2) | (s0 & s2));
}

/* Lọc nhiễu nút dừng khẩn, TIM6 gọi mỗi 0,5 hoặc 1 ms. Bộ đếm tính bằng nửa mili-giây:
 * - mức thấp liền 5 ms → ngắt; nếu lúc đó robot đang bật thì chốt luôn;
 * - mức cao liền 20 ms và không bị chốt → hết ngắt.
 * Trả 1 khi E-STOP đang tác động. [v461: update_estop_debounce] */
ROBOT_ITCM_FUNC static uint8_t estop_loc_nhieu(void) {
    uint8_t dt = (giam_sat_hz >= SUPERVISOR_ACTIVE_HZ) ? 1u : 2u;
    if (estop_cho_on_dinh < ESTOP_BOOT_SETTLE_HALF_MS) {
        uint16_t nb = (uint16_t)estop_cho_on_dinh + dt;
        estop_cho_on_dinh = (nb >= ESTOP_BOOT_SETTLE_HALF_MS) ? ESTOP_BOOT_SETTLE_HALF_MS : (uint8_t)nb;
    }
    uint8_t raw_high = estop_chan_dang_ho();
    if (raw_high != 0u) {
        estop_dem_thap = 0u;
        if (estop_dem_cao < ESTOP_RELEASE_HALF_MS) {
            uint16_t nh = (uint16_t)estop_dem_cao + dt;
            estop_dem_cao = (nh >= ESTOP_RELEASE_HALF_MS) ? ESTOP_RELEASE_HALF_MS : (uint8_t)nh;
        }
        if (estop_dem_cao >= ESTOP_RELEASE_HALF_MS && !estop_chot) {
            estop_ngat = 0u;
        }
    } else {
        estop_dem_cao = 0u;
        if (estop_cho_on_dinh >= ESTOP_BOOT_SETTLE_HALF_MS) {
            if (estop_dem_thap < ESTOP_DEBOUNCE_TICKS) {
                uint16_t nl = (uint16_t)estop_dem_thap + dt;
                estop_dem_thap = (nl >= ESTOP_DEBOUNCE_TICKS) ? ESTOP_DEBOUNCE_TICKS : (uint8_t)nl;
            }
            if (estop_dem_thap >= ESTOP_DEBOUNCE_TICKS) {
                if (on_dang_bat || da_arm || phanh_da_nha) estop_chot = 1u;
                estop_ngat = 1u;
            }
        }
    }
    return estop_ngat;
}

/* Xóa chốt E-STOP khi nút đã nhả đủ 20 ms (lệnh STOP, ARM, CLEAR_HELD gọi); `force_bypass` xóa ngay.
 * [v461: estop_try_clear_latch] */
static inline void estop_thu_xoa_chot(uint8_t force_bypass) {
    if (force_bypass) {
        estop_chot = 0u;
        return;
    }
    if (estop_chot && estop_dem_cao >= ESTOP_RELEASE_HALF_MS && estop_chan_dang_ho()) {
        estop_chot = 0u;
        estop_ngat = 0u;
    }
}

/* 1 khi E-STOP đang tác động (đã lọc nhiễu). [v461: is_estop_tripped] */
static inline uint8_t estop_dang_tac_dong(void) { return estop_ngat; }

/* Byte lỗi trong STATUS: bit 0–5 = ALARM của trục 1–6, bit 6 = E-STOP. [v461: faults] */
static uint8_t ma_loi(void) {
    return (uint8_t)(alarm_doc_2_tren_3() | ((!bo_qua_estop && !bench_che_do && estop_dang_tac_dong()) ? 0x40u : 0u));
}

/* Nút ON trên giao diện (lệnh ARM) còn hiệu lực không. [v461: on_valid] */
static int on_hop_le(void) { return on_dang_bat; }

/* Điều kiện chung để nhận và phát chuyển động: phanh đã nhả, ON đang bật, encoder không tràn, E-STOP không tác động.
 * ALARM của driver không xét ở đây: ngắt TIM6 theo dõi riêng và tự dừng robot. [v461: permitted] */
static int duoc_phep_chay(void) {
    return phanh_da_nha && on_hop_le() && (bench_che_do || (!enc_tran && (bo_qua_estop || !estop_dang_tac_dong())));
}

/* Đọc lại chốt xuất của PB14: phanh có thật đang được cấp điện nhả ra không. */
#define PHANH_NHA_THAT() ((!ROBOT_COMMISSIONED) || ((GPIOB->ODR & GPIO_PIN_14) != 0U))

#define ENA_GPIOE_MASK ((1u << 2) | (1u << 6) | (1u << 7) | (1u << 8) | (1u << 10) | (1u << 12))
_Static_assert((ENA_GPIOE_MASK & ((1u << 5) | (1u << 9) | (1u << 11) | (1u << 13) | (1u << 14))) == 0u,
               "mat na ENA khong duoc trung chan STEP1, STEP6, ENC1_B, ALM5, ALM6");

/* Bật (`enable` = 1) hoặc tắt ENA của các driver trong `driver_dang_bat`. ENA tích cực mức thấp. Cả 6 chân cùng cổng E
 * nên đổi trong một lệnh ghi, không trục nào trễ hơn trục nào. [v461: enable_drivers] */
ROBOT_ITCM_FUNC static void driver_dat_ena(int enable) {
    /* Ghép 3 nhóm bit driver vào đúng vị trí PE2, PE6–PE8, PE10, PE12. */
    uint32_t m = enable ? (uint32_t)(driver_dang_bat & 0x3Fu) : 0u;
    uint32_t low_bits = ((m & 1u) << 2u) | ((m & 0x0Eu) << 5u) | ((m & 0x10u) << 6u) | ((m & 0x20u) << 7u);
    GPIOE->BSRR = (ENA_GPIOE_MASK ^ low_bits) | (low_bits << 16u);
    __DSB();
}

/* ===========================================================================================================================
 * MỤC 8. DỪNG BỘ PHÁT XUNG, DỪNG NGAY
 * ========================================================================================================================== */
/* Lấy bước của một trục trong một slot từ dạng nén 2 bit: 0 = không, 1 = +1, 2 = −1. [v461: unpack_slot_delta_2b] */
static inline int32_t slot_delta_giai(uint16_t packed, unsigned axis) {
    const uint32_t code = ((uint32_t)packed >> (2u * axis)) & 3u;
    return (code == 1u) ? 1 : ((code == 2u) ? -1 : 0);
}

/* Dự phòng khi MDMA lỗi: CPU tự chép 5 dòng sóng từ DTCM sang SRAM1. [v461: mdma_cpu_copy_2d_fallback] */
ROBOT_MAYBE_UNUSED ROBOT_ITCM_NOLOOP static inline void mdma_chep_bang_cpu(
    const uint32_t src_5x128[STEP_DMA_PORTS][PVT_DMA_HALF], unsigned first, unsigned words_per_half) {
    if (ROBOT_UNLIKELY(src_5x128 == NULL)) return;
    ROBOT_COMPILER_BARRIER();
    const unsigned n64 = words_per_half >> 1u;
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {
        u64_alias_t *dst64 = (u64_alias_t *)(void *)&song_dma[p][first];
        const u64_alias_t *src64 = (const u64_alias_t *)(const void *)src_5x128[p];
        for (unsigned k64 = 0u; k64 < n64; k64++) {
            dst64[k64] = src64[k64];
        }
    }
    ROBOT_COMPILER_BARRIER();
}

/* Đợi lần chép MDMA trước xong. Nếu MDMA báo lỗi thì chép lại bằng CPU và không dùng MDMA nữa.
 * [v461: mdma_sync_drain_pending] */
ROBOT_MAYBE_UNUSED ROBOT_ITCM_NOLOOP static inline void mdma_cho_xong(void) {
    if (ROBOT_LIKELY(!mdma_dang_chep)) return;
    if (ROBOT_UNLIKELY(!(MDMA_Channel0->CISR & (MDMA_CISR_CTCIF | MDMA_CISR_TEIF)))) {
        for (uint32_t w = 0u; w < 4096u && !(MDMA_Channel0->CISR & (MDMA_CISR_CTCIF | MDMA_CISR_TEIF)); w++) {
            __NOP();
        }
    }
    const uint32_t cisr = MDMA_Channel0->CISR;
    const uint32_t cesr = MDMA_Channel0->CESR;
    MDMA_Channel0->CCR &= ~MDMA_CCR_EN;
    MDMA_Channel0->CIFCR = MDMA_CIFCR_CTEIF | MDMA_CIFCR_CCTCIF | MDMA_CIFCR_CBRTIF | MDMA_CIFCR_CBTIF | MDMA_CIFCR_CLTCIF;
    const uint32_t (*saved_src)[PVT_DMA_HALF] = mdma_nguon;
    const unsigned saved_first = (unsigned)mdma_slot;
    const unsigned saved_words = (unsigned)mdma_so_slot;
    mdma_dang_chep = 0u;
    __DSB();
    if (ROBOT_LIKELY((cisr & MDMA_CISR_CTCIF) && !(cisr & MDMA_CISR_TEIF) && (cesr == 0u))) {
        mdma_so_lan_chep++;
        return;
    }
    mdma_song_dat = 0u;
    mdma_chep_bang_cpu(saved_src, saved_first, saved_words);
}

/* Dừng giữa chừng mà không mất vị trí: tắt TIM8 và 5 luồng DMA, đọc số slot còn lại (NDTR) của từng luồng rồi cộng đúng
 * những xung đã ra chân vào `vi_tri_lenh`. [v461: dma_account_partial] */
ROBOT_ITCM_FUNC static void dma_chot_vi_tri_do_dang(void) {
    if (!dma_dang_chay) return;
    mdma_cho_xong();
    TIM8->DIER = 0;
    TIM8->CR1 = 0;
    for (unsigned p = 0; p < STEP_DMA_PORTS; p++) {
        dma_luong[p]->CR &= ~DMA_SxCR_EN;
        DMA_DOI_TAT(dma_luong[p]);
    }
    const uint16_t cur_slots = dma_so_slot;
    const uint16_t cur_half = dma_nua_slot;
    /* Mỗi luồng DMA dừng ở một chỗ khác nhau nên phải đọc NDTR của đúng luồng phát STEP cho từng trục. */
    for (unsigned i = 0; i < AXES; i++) {
        uint16_t remaining = (uint16_t)dma_luong[step_cong[i]]->NDTR;
        unsigned half = remaining > cur_half ? 0u : 1u;
        unsigned consumed = remaining > cur_half ? (unsigned)(cur_slots - remaining) : (unsigned)(cur_half - remaining);
        /* Ngắt báo xong nửa trước chưa kịp chạy: cộng luôn nửa đó. */
        if (half != dma_nua_dang_phat) vi_tri_lenh[i] += nua_delta[dma_nua_dang_phat][i];
        if (half < 2u && consumed <= cur_half) {
            for (unsigned slot = 0; slot < consumed; slot++) vi_tri_lenh[i] += slot_delta_giai(slot_delta[half][slot], i);
        }
    }
}

/* Tắt hẳn bộ phát xung: TIM8, 5 luồng DMA, DMAMUX; kéo mọi chân STEP về thấp và xóa trạng thái phát. [v461: dma_quiesce] */
ROBOT_ITCM_FUNC static void dma_dung_han(void) {
    mdma_cho_xong();
    TIM8->DIER = 0;
    TIM8->CR1 = 0;
    NVIC_DisableIRQ(DMA1_Stream4_IRQn);
    for (unsigned p = 0; p < STEP_DMA_PORTS; p++) {
        dma_luong[p]->CR &= ~DMA_SxCR_EN;
        DMA_DOI_TAT(dma_luong[p]);
        dma_mux[p]->CCR = 0;
        dma_cong[p]->BSRR = step_ha_sram[p];
    }
    DMA1->LIFCR = 0x0f7d0f7du;
    DMA1->HIFCR = 0x0000003du;
    dma_dang_chay = 0;
    dang_sinh_xung = 0;
    move_pha = 0;
    move_tick_co_xung = 0;
    dma_nua_dang_phat = 0;
    dma_canh_tick = 0;
    dma_dung_yen_ms = 0;
    dma_loi = 0;
    dang_pvt = 0u;
    dma_so_slot = STEP_DMA_SLOTS;
    dma_nua_slot = STEP_DMA_HALF;
    pvt_slot_con = 0u;
    itcm_xoa(truc_pvt, sizeof truc_pvt);
    itcm_xoa(move_xung_no, sizeof move_xung_no);
    itcm_xoa(nua_delta, sizeof nua_delta);
    itcm_xoa(slot_delta, sizeof slot_delta);
    nua_co_xung[0] = nua_co_xung[1] = 0;
}

/* Chọn nhịp ngắt giám sát TIM6: 2 kHz khi robot đang bật, 1 kHz khi nghỉ. [v461: supervisor_active] */
ROBOT_ITCM_FUNC static void giam_sat_dat_nhip(int active) {
    const uint32_t target_hz = active ? SUPERVISOR_ACTIVE_HZ : SUPERVISOR_HZ;
    const uint32_t target_arr = 1000000u / target_hz - 1u;
    if (giam_sat_hz == target_hz && TIM6->ARR == target_arr) return;
    giam_sat_hz = target_hz;
    const uint32_t saved_dier = TIM6->DIER;
    TIM6->DIER = 0u;
    TIM6->ARR = target_arr;
    TIM6->CNT = 0u;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0u;
    (void)TIM6->SR;
    __DSB();
    NVIC_ClearPendingIRQ(TIM6_DAC_IRQn);
    TIM6->DIER = saved_dier;
}

/* Dừng ngay: STOP, E-STOP, ALARM, hết thời gian mất liên lạc và lỗi DMA đều đi qua đây. Gọi được từ ngắt lẫn vòng lặp chính.
 * Thứ tự: xóa hệ số tốc độ → chốt đúng số xung đã phát → tắt bộ phát → xóa hàng đợi → đóng phanh → xử lý ENA.
 * ENA được giữ thêm 25 ms cho phanh kẹp xong rồi TIM6 mới tắt; riêng dừng khẩn thì cắt ENA ngay.
 * Sau khi dừng phải nhả phanh, ARM và HOME lại. [v461: stop_now, đồ án sửa] */
ROBOT_ITCM_FUNC static void dung_ngay(void) {
    const uint32_t khoa = khoa_ngat();
    dk_vua_bi_dung = 1u; /* bộ LQR/LQG xóa phần bù và tắt vòng kín ở chu kỳ 1 ms kế tiếp */
    yc_tam_dung = dang_tam_dung = 0;
    feed_dat_q24 = FEED_ONE_Q24;
    feed_dat_phan_nghin = FEED_DEFAULT_PERMILLE;
    FEED_DAT_LAI(0u);
    itcm_xoa(move_xung_no, sizeof move_xung_no);
    /* Dừng không làm mất lựa chọn bỏ qua E-STOP; nó chỉ tự tắt khi khởi động lại, khi mất liên lạc hoặc bằng lệnh BYPASS 0. */
    uint8_t was_bypass = bo_qua_estop;
    /* Lần chạy bị dừng không được báo là đã chạy xong. */
    if (dang_chuyen_dong || hd_so_doan) dot_so_lan_can = UINT32_MAX;
    giam_sat_dat_nhip(0);
    dma_chot_vi_tri_do_dang();
    dma_dung_han();
    dma_loi = 0;
    hd_chot_day = 0u;
    thu_tu_dat_lai();
    uint8_t was_on = on_dang_bat;
    uint8_t hold_mask = driver_dang_bat;
    /* dma_loi vừa được xóa ở trên, nên dừng vì lỗi DMA cũng giữ ENA thêm 25 ms; chỉ dừng khẩn mới cắt ENA ngay. */
    uint8_t estop_cut = (uint8_t)(dma_loi || (!was_bypass && !bench_che_do && estop_dang_tac_dong()));
    uint8_t hold_ena = (uint8_t)(ROBOT_COMMISSIONED && !bench_che_do && was_on && hold_mask && !estop_cut);
    dang_chuyen_dong = 0;
    hd_so_doan = 0;
    hd_head = hd_tail = 0;
    move_da_qua_cu = 0;
    step_dang_cao = 0;
    da_arm = 0;
    da_home = 0;
    on_dang_bat = 0;
    pvt_slot_con = 0u;
    dang_pvt = 0u;
    dma_so_slot = STEP_DMA_SLOTS;
    dma_nua_slot = STEP_DMA_HALF;
    itcm_xoa(truc_pvt, sizeof truc_pvt);
    itcm_xoa(&doan_chay, sizeof doan_chay);
    itcm_xoa((void *)hang_doi, sizeof hang_doi);
    itcm_xoa(dda_tich_luy, sizeof dda_tich_luy);
    itcm_xoa(dda_so_xung, sizeof dda_so_xung);
    itcm_xoa(toc_do_cuoi_hz, sizeof toc_do_cuoi_hz);
    ghi_chan(chan_phanh, 0);
    phanh_da_nha = 0;
    if (hold_ena) {
        driver_dang_bat = hold_mask;
        driver_dat_ena(1);
        ena_giu_them = BRAKE_HOLD_ENA_HALF_MS;
    } else {
        ena_giu_them = 0u;
        driver_dang_bat = 0;
        driver_dat_ena(0);
    }
    __DMB();
    __DSB();
    mo_ngat(khoa);
}

/* Ghi nhớ vị trí lệnh và encoder lúc mất kết nối để giao diện đọc lại bằng lệnh 0x2D.
 * [v461: capture_disconnect_pose_snapshot] */
ROBOT_ITCM_FUNC static void mkn_luu_vi_tri(void) {
    const uint32_t khoa = khoa_ngat();
    enc_doc();
    for (unsigned i = 0u; i < AXES; i++) {
        int64_t diff = enc_dem[i] - enc_goc[i];
        int32_t diff32 =
            (diff < (-2147483647LL - 1LL)) ? (-2147483647 - 1) : ((diff > 2147483647LL) ? 2147483647 : (int32_t)diff);
        mkn_buoc[i] = vi_tri_lenh[i];
        mkn_enc[i] = diff32;
    }
    mkn_co_luu = 1u;
    __DMB();
    __DSB();
    mo_ngat(khoa);
}

/* ===========================================================================================================================
 * MỤC 9. KHỞI ĐỘNG: XUNG NHỊP, BỘ NHỚ, CACHE, NGOẠI VI
 * ========================================================================================================================== */
/* Cấu hình một chân: `mode` 0 = vào, 1 = ra, 2 = chức năng `af`, 3 = analog; `pull` 0 = không, 1 = kéo lên, 2 = kéo xuống.
 * Tốc độ sườn đặt mức cao nhất để xung STEP vuông. [v461: pin_mode] */
static void dat_che_do_chan(chan_t p, uint8_t mode, uint8_t af, uint8_t pull) {
    uint32_t sh = 2u * p.pin;
    p.port->MODER = (p.port->MODER & ~(3u << sh)) | ((uint32_t)mode << sh);
    p.port->PUPDR = (p.port->PUPDR & ~(3u << sh)) | ((uint32_t)pull << sh);
    /* mức tốc độ 3 (cao nhất): sườn dưới 5 ns */
    p.port->OSPEEDR = (p.port->OSPEEDR & ~(3u << sh)) | (3u << sh);
    if (mode == 2) {
        uint32_t a = 4u * (p.pin & 7u), idx = p.pin >> 3;
        p.port->AFR[idx] = (p.port->AFR[idx] & ~(15u << a)) | ((uint32_t)af << a);
    }
}

/* Đặt xung nhịp: thạch anh 25 MHz → PLL1 → CPU 550 MHz, AHB 275 MHz, APB 137,5 MHz (timer 275 MHz).
 * Thạch anh hỏng thì dùng dao động trong chip (CPU 544 MHz) để UART vẫn sống mà báo lỗi.
 * Hàm tự dọn trạng thái do bootloader để lại và làm mới IWDG vì có thể đang chạy từ lần trước. [v461: clock_config] */
static void xung_nhip_cau_hinh(void) {
    /* Watchdog có thể còn chạy từ trước lần reset mềm: làm mới ngay. */
    IWDG1->KR = 0xAAAAu;
    /* Tắt PLL và thạch anh do bootloader để lại, quay về dao động trong rồi mới cài lại từ đầu. */
    RCC->CR |= RCC_CR_HSION;
    for (uint32_t w = 0u; w < 100000u && !(RCC->CR & RCC_CR_HSIRDY); w++) {
        __NOP();
    }
    RCC->CFGR = 0u;
    for (uint32_t w = 0u; w < 100000u && ((RCC->CFGR & RCC_CFGR_SWS) != 0u); w++) {
        __NOP();
    }
    RCC->CR &= ~(RCC_CR_PLL1ON | RCC_CR_PLL2ON | RCC_CR_PLL3ON | RCC_CR_HSEON | RCC_CR_HSEBYP | RCC_CR_CSSHSEON);
    for (uint32_t w = 0u; w < 100000u && (RCC->CR & (RCC_CR_PLL1RDY | RCC_CR_PLL2RDY | RCC_CR_PLL3RDY)); w++) {
        __NOP();
    }
    RCC->CIER = 0u;

    (void)HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
    for (uint32_t act_w = 0u; act_w < 200000u && !__HAL_PWR_GET_FLAG(PWR_FLAG_ACTVOSRDY); act_w++) {
        __NOP();
    }
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
    for (uint32_t vos_w = 0u; vos_w < 200000u && !__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY); vos_w++) {
        __NOP();
    }
    IWDG1->KR = 0xAAAAu;

    RCC_OscInitTypeDef o = {0};
    o.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    o.HSEState = RCC_HSE_ON;
    o.PLL.PLLState = RCC_PLL_ON;
    o.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    o.PLL.PLLM = 5;
    o.PLL.PLLN = 110;
    o.PLL.PLLP = 1;
    o.PLL.PLLQ = 4;
    o.PLL.PLLR = 2;
    o.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
    o.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
    if (HAL_RCC_OscConfig(&o) != HAL_OK) {
        IWDG1->KR = 0xAAAAu;
        /* Thạch anh hỏng: dùng dao động trong 64 MHz → 544 MHz để UART vẫn chạy. */
        RCC_OscInitTypeDef oh = {0};
        oh.OscillatorType = RCC_OSCILLATORTYPE_HSI;
        oh.HSIState = RCC_HSI_DIV1;
        oh.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
        oh.PLL.PLLState = RCC_PLL_ON;
        oh.PLL.PLLSource = RCC_PLLSOURCE_HSI;
        oh.PLL.PLLM = 4;
        oh.PLL.PLLN = 34;
        oh.PLL.PLLP = 1;
        oh.PLL.PLLQ = 4;
        oh.PLL.PLLR = 2;
        oh.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
        oh.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
        (void)HAL_RCC_OscConfig(&oh);
    }
    IWDG1->KR = 0xAAAAu;
    RCC_ClkInitTypeDef c = {0};
    c.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_D1PCLK1 | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2
                  | RCC_CLOCKTYPE_D3PCLK1;
    c.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    c.SYSCLKDivider = RCC_SYSCLK_DIV1;
    c.AHBCLKDivider = RCC_HCLK_DIV2;
    c.APB3CLKDivider = RCC_APB3_DIV2;
    c.APB1CLKDivider = RCC_APB1_DIV2;
    c.APB2CLKDivider = RCC_APB2_DIV2;
    c.APB4CLKDivider = RCC_APB4_DIV2;
    (void)HAL_RCC_ClockConfig(&c, FLASH_LATENCY_3);
    RCC->CSR |= RCC_CSR_LSION;
    for (uint32_t lsi_wait = 0u; lsi_wait < 100000u && !(RCC->CSR & RCC_CSR_LSIRDY); lsi_wait++) {}
    IWDG1->KR = 0xAAAAu;
}

extern uint32_t _siitcm, _sitcm, _eitcm, _ebss;
extern const uint32_t g_pfnVectors[];
extern void Default_Handler(void);
/* Bảng vector ngắt đặt trong DTCM để vào ngắt không phải đọc Flash. */
static uint32_t bang_vector_dtcm[256] __attribute__((section(".dtcm"), aligned(1024)));

/* Chuẩn bị bộ nhớ trước khi bật cache:
 * - vùng MPU 0: SRAM1 + SRAM2 của miền D2 không cache, để DMA và CPU luôn thấy cùng dữ liệu;
 * - vùng MPU 1: vùng hằng số hiệu chuẩn của ST không cache;
 * - vùng MPU 2: chặn 1 KB đầu địa chỉ 0 để bắt lỗi con trỏ NULL;
 * - ghi 0 toàn bộ ITCM cho đúng ECC, xóa mọi bộ đệm DMA và gán giá trị đầu cho biến DTCM.
 * [v461: Motion_Init_D2_Memory_And_MPU] */
static void khoi_tao_sram_d2_mpu(void) {
    const uint32_t khoa = khoa_ngat();
    RCC->AHB2ENR |= (RCC_AHB2ENR_SRAM1EN | RCC_AHB2ENR_SRAM2EN);
    (void)RCC->AHB2ENR;
    __DSB();

    HAL_MPU_Disable();
    /* Vùng 0: SRAM1 + SRAM2 miền D2 (0x30000000, 32 KB), không cache. */
    MPU_Region_InitTypeDef mpu = {0};
    mpu.Enable = MPU_REGION_ENABLE;
    mpu.Number = MPU_REGION_NUMBER0;
    mpu.BaseAddress = 0x30000000U;
    mpu.Size = MPU_REGION_SIZE_32KB;
    mpu.SubRegionDisable = 0x00U;
    mpu.TypeExtField = MPU_TEX_LEVEL1;
    mpu.AccessPermission = MPU_REGION_FULL_ACCESS;
    mpu.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
    mpu.IsShareable = MPU_ACCESS_SHAREABLE;
    mpu.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
    mpu.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
    HAL_MPU_ConfigRegion(&mpu);

    /* Vùng 1: hằng số hiệu chuẩn (0x1FF00000, 128 KB), không cache, để CPU không đọc trước vào ô chưa ghi (lỗi ECC). */
    MPU_Region_InitTypeDef mpu_sys = {0};
    mpu_sys.Enable = MPU_REGION_ENABLE;
    mpu_sys.Number = MPU_REGION_NUMBER1;
    mpu_sys.BaseAddress = 0x1FF00000U;
    mpu_sys.Size = MPU_REGION_SIZE_128KB;
    mpu_sys.SubRegionDisable = 0x00U;
    mpu_sys.TypeExtField = MPU_TEX_LEVEL0;
    mpu_sys.AccessPermission = MPU_REGION_PRIV_RO;
    mpu_sys.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
    mpu_sys.IsShareable = MPU_ACCESS_NOT_SHAREABLE;
    mpu_sys.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
    mpu_sys.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
    HAL_MPU_ConfigRegion(&mpu_sys);

    /* Ghi 0 toàn bộ 64 KB ITCM và 8 KB sau .bss theo từ 64 bit cho đúng ECC, trước khi bật vùng 2 và cache (RM0468 §3.3.2). */
    volatile uint64_t *itcm64 = (volatile uint64_t *)(uintptr_t)0x00000000UL;
    for (uint32_t k = 0u; k < (65536u / 8u); k++) {
        itcm64[k] = 0ULL;
    }
    uintptr_t axi_guard_start = ((uintptr_t)&_ebss + 7u) & ~(uintptr_t)7u;
    volatile uint64_t *axi64 = (volatile uint64_t *)axi_guard_start;
    for (uint32_t k = 0u; k < 1024u; k++) {
        axi64[k] = 0ULL;
    }
    __DSB();

    /* Vùng 2: cấm truy cập 1 KB đầu tiên (0x000–0x3FF) để bắt con trỏ NULL. */
    MPU_Region_InitTypeDef mpu_null = {0};
    mpu_null.Enable = MPU_REGION_ENABLE;
    mpu_null.Number = MPU_REGION_NUMBER2;
    mpu_null.BaseAddress = 0x00000000U;
    mpu_null.Size = MPU_REGION_SIZE_1KB;
    mpu_null.SubRegionDisable = 0x00U;
    mpu_null.TypeExtField = MPU_TEX_LEVEL0;
    mpu_null.AccessPermission = MPU_REGION_NO_ACCESS;
    mpu_null.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
    mpu_null.IsShareable = MPU_ACCESS_NOT_SHAREABLE;
    mpu_null.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
    mpu_null.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
    HAL_MPU_ConfigRegion(&mpu_null);

    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
    __DSB();
    __ISB();

    /* Đọc hằng số hiệu chuẩn một lần khi D-Cache còn tắt. */
    hc_vrefint = doc_flash_he_thong_u16(VREFINT_CAL_ADDR, 24670u);
    hc_nhiet_1 = doc_flash_he_thong_u16(TEMPSENSOR_CAL1_ADDR, 0u);
    hc_nhiet_2 = doc_flash_he_thong_u16(TEMPSENSOR_CAL2_ADDR, 0u);

    memcpy(step_ha_sram, step_ha_goc, sizeof(step_ha_sram));
    memset(song_dma, 0, sizeof(song_dma));
    memset((void *)bench_dich, 0, sizeof(bench_dich));
    memset(rx_ring, 0, sizeof(rx_ring));
    memset(tx_ring, 0, sizeof(tx_ring));
    memset(uart_tx_dma_buf, 0, sizeof(uart_tx_dma_buf));
    memset(ctrl_tx_ring, 0, sizeof(ctrl_tx_ring));
    memset(ctrl_tx_ext_ring, 0, sizeof(ctrl_tx_ext_ring));
    ctrl_tx_ext_head = 0u;
    ctrl_tx_ext_tail = 0u;
    memset((void *)hang_doi, 0, sizeof(hang_doi));
    memset(&doan_chay, 0, sizeof(doan_chay));
    memset(truc_pvt, 0, sizeof(truc_pvt));
    memset((void *)vi_tri_lenh, 0, sizeof(vi_tri_lenh));
    memset(dda_so_xung, 0, sizeof(dda_so_xung));
    memset(dda_tich_luy, 0, sizeof(dda_tich_luy));
    memset(dda_chieu, 0, sizeof(dda_chieu));
    memset(toc_do_cuoi_hz, 0, sizeof(toc_do_cuoi_hz));
    memset(vi_tri_nap, 0, sizeof(vi_tri_nap));
    memset(nua_delta, 0, sizeof(nua_delta));
    memset(slot_delta, 0, sizeof(slot_delta));
    khoi_tao_bien_dtcm();
    __DSB();
    mo_ngat(khoa);
}

#define STM32H723_VECTOR_WORDS 179u

/* Chép mã `.itcm_text` từ Flash vào ITCM, chép bảng vector sang DTCM, bật I-Cache và D-Cache.
 * [v461: Motion_Init_ITCM_VTOR_And_Cache] */
static void khoi_tao_itcm_vtor_cache(void) {
    const uint32_t khoa = khoa_ngat();
    /* Chép theo từ 64 bit để ECC của ITCM luôn đúng. */
    const uint32_t *src = &_siitcm;
    uint32_t *dst = &_sitcm;
    while ((dst + 1) < &_eitcm) {
        uint64_t w64 = (uint64_t)src[0] | ((uint64_t)src[1] << 32u);
        *(volatile uint64_t *)(void *)dst = w64;
        src += 2;
        dst += 2;
    }
    while (dst < &_eitcm) {
        *dst++ = *src++;
    }
    __DSB();
    __ISB();
    SCB_InvalidateICache();
    SCB_EnableICache();
    for (size_t i = 0u; i < 256u; i++) {
        bang_vector_dtcm[i] = (i < STM32H723_VECTOR_WORDS) ? g_pfnVectors[i] : (uint32_t)(uintptr_t)Default_Handler;
    }
    __DSB();
    SCB->VTOR = (uint32_t)bang_vector_dtcm;
    __DSB();
    __ISB();
    SCB_EnableDCache();
    mo_ngat(khoa);
}

static uint64_t mdma_thu_nguon[4] ROBOT_SEC_D2_SRAM2 __attribute__((aligned(8), used));
static uint64_t mdma_thu_giua[4] ROBOT_SEC_D2_SRAM2 __attribute__((aligned(8), used));
static uint64_t mdma_thu_dich[4] ROBOT_SEC_DTCM __attribute__((aligned(8), used));

/* Cho MDMA kênh 0 chép thử 32 byte và đợi xong. Trả 1 nếu không có cờ lỗi. [v461: mdma_run_block_copy_32b] */
static uint8_t mdma_chep_32_byte(const void *src_addr, void *dst_addr, uint32_t ctcr_flags, uint32_t ctbr_flags) {
    if (MDMA_Channel0->CCR & MDMA_CCR_EN) {
        MDMA_Channel0->CCR &= ~MDMA_CCR_EN;
        for (uint32_t w = 0u; w < 20000u && (MDMA_Channel0->CCR & MDMA_CCR_EN); w++) {
            __NOP();
        }
        if (MDMA_Channel0->CCR & MDMA_CCR_EN) return 0u;
    }
    MDMA_Channel0->CCR = 0u;
    MDMA_Channel0->CIFCR = MDMA_CIFCR_CTEIF | MDMA_CIFCR_CCTCIF | MDMA_CIFCR_CBRTIF | MDMA_CIFCR_CBTIF | MDMA_CIFCR_CLTCIF;
    MDMA_Channel0->CTCR = ctcr_flags;
    MDMA_Channel0->CBNDTR = 32UL;
    MDMA_Channel0->CSAR = (uint32_t)(uintptr_t)src_addr;
    MDMA_Channel0->CDAR = (uint32_t)(uintptr_t)dst_addr;
    MDMA_Channel0->CBRUR = 0u;
    MDMA_Channel0->CLAR = 0u;
    MDMA_Channel0->CMAR = 0u;
    MDMA_Channel0->CMDR = 0u;
    MDMA_Channel0->CTBR = ctbr_flags;
    __DSB();
    MDMA_Channel0->CCR = MDMA_CCR_PL_0 | MDMA_CCR_EN;
    __DSB();
    MDMA_Channel0->CCR |= MDMA_CCR_SWRQ;
    for (uint32_t w = 0u; w < 50000u && !(MDMA_Channel0->CISR & (MDMA_CISR_CTCIF | MDMA_CISR_TEIF)); w++) {
        __NOP();
    }
    __DSB();
    const uint32_t cisr = MDMA_Channel0->CISR;
    const uint32_t cesr = MDMA_Channel0->CESR;
    MDMA_Channel0->CCR &= ~MDMA_CCR_EN;
    for (uint32_t w = 0u; w < 10000u && (MDMA_Channel0->CCR & MDMA_CCR_EN); w++) {
        __NOP();
    }
    MDMA_Channel0->CIFCR = MDMA_CIFCR_CTEIF | MDMA_CIFCR_CCTCIF | MDMA_CIFCR_CBRTIF | MDMA_CIFCR_CBTIF | MDMA_CIFCR_CLTCIF;
    return ((cisr & MDMA_CISR_CTCIF) && !(cisr & MDMA_CISR_TEIF) && (cesr == 0u)) ? 1u : 0u;
}

/* Tự kiểm MDMA lúc khởi động, theo đúng bốn kiểu chép sẽ dùng khi chạy:
 * 1. khối 32 byte trong SRAM2;  2. SRAM2 → DTCM;  3. bảng sóng PVT 5 × 128 từ;  4. bảng sóng MOVE 5 × 64 từ.
 * Hai kiểu cuối đạt thì `mdma_song_dat` = 1 và ngắt phát xung giao việc chép cho MDMA; không đạt thì CPU tự chép.
 * Kết thúc trả lại nội dung mặc định cho các bảng sóng. [v461: mdma_hw_selftest] */
static uint8_t mdma_tu_kiem(void) {
    RCC->AHB3ENR |= RCC_AHB3ENR_MDMAEN;
    (void)RCC->AHB3ENR;
    __DSB();
    for (uint32_t k = 0u; k < 4u; k++) {
        mdma_thu_nguon[k] = 0xA55A3C69F00DCAFEULL ^ ((uint64_t)(k + 1u) * 0x1122334455667788ULL);
        mdma_thu_giua[k] = 0ULL;
        mdma_thu_dich[k] = 0ULL;
    }
    __DSB();
    /* 1. Khối 32 byte trong SRAM2, 64 bit mỗi lần. */
    const uint32_t ctcr_axi64 = MDMA_CTCR_SWRM | MDMA_CTCR_BWM | MDMA_CTCR_TRGM_0 | (31UL << MDMA_CTCR_TLEN_Pos)
                                | MDMA_CTCR_SSIZE | MDMA_CTCR_SINC_1 | MDMA_CTCR_SINCOS | MDMA_CTCR_DSIZE | MDMA_CTCR_DINC_1
                                | MDMA_CTCR_DINCOS;
    if (!mdma_chep_32_byte(&mdma_thu_nguon[0], &mdma_thu_giua[0], ctcr_axi64, 0u)) {
        return 0u;
    }
    /* 2. SRAM2 → DTCM: bus 64 bit sang 32 bit. */
    const uint32_t ctcr_dtcm = MDMA_CTCR_SWRM | MDMA_CTCR_BWM | MDMA_CTCR_TRGM_0 | MDMA_CTCR_PKE | (31UL << MDMA_CTCR_TLEN_Pos)
                               | MDMA_CTCR_SSIZE | MDMA_CTCR_SINC_1 | MDMA_CTCR_SINCOS | MDMA_CTCR_DSIZE_1 | MDMA_CTCR_DINC_1
                               | MDMA_CTCR_DINCOS_1;
    uint32_t ctbr_dtcm = 0u;
    if ((((uint32_t)(uintptr_t)&mdma_thu_dich[0]) & 0xFF000000UL) == 0x20000000UL) {
        ctbr_dtcm |= MDMA_CTBR_DBUS;
    }
    if (!mdma_chep_32_byte(&mdma_thu_giua[0], &mdma_thu_dich[0], ctcr_dtcm, ctbr_dtcm)) {
        return 0u;
    }
    for (uint32_t k = 0u; k < 4u; k++) {
        if (mdma_thu_dich[k] != mdma_thu_nguon[k]) {
            return 0u;
        }
    }
    /* 3. Bảng sóng PVT: 5 dòng × 128 từ, mỗi dòng cách nhau 256 từ ở đích. */
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {
        for (unsigned k = 0u; k < PVT_DMA_HALF; k++) {
            song_tam[p][k] = 0x5A000000u | (p << 16u) | k;
            song_dma[p][k] = 0u;
            song_dma[p][PVT_DMA_HALF + k] = 0xDEADBEEFu;
        }
    }
    __DSB();
    if (!(MDMA_Channel0->CCR & MDMA_CCR_EN)) {
        MDMA_Channel0->CCR = 0u;
        MDMA_Channel0->CIFCR = MDMA_CIFCR_CTEIF | MDMA_CIFCR_CCTCIF | MDMA_CIFCR_CBRTIF | MDMA_CIFCR_CBTIF | MDMA_CIFCR_CLTCIF;
        MDMA_Channel0->CTCR = MDMA_CTCR_SWRM | MDMA_CTCR_BWM | MDMA_CTCR_TRGM | MDMA_CTCR_PKE | (127UL << MDMA_CTCR_TLEN_Pos)
                              | MDMA_CTCR_SSIZE_1 | MDMA_CTCR_SINC_1 | MDMA_CTCR_SINCOS_1 | MDMA_CTCR_DSIZE | MDMA_CTCR_DINC_1
                              | MDMA_CTCR_DINCOS;
        MDMA_Channel0->CBNDTR = 512UL | (4UL << MDMA_CBNDTR_BRC_Pos);
        MDMA_Channel0->CSAR = (uint32_t)(uintptr_t)&song_tam[0][0];
        MDMA_Channel0->CDAR = (uint32_t)(uintptr_t)&song_dma[0][0];
        MDMA_Channel0->CBRUR = (512UL << MDMA_CBRUR_DUV_Pos);
        MDMA_Channel0->CLAR = 0u;
        MDMA_Channel0->CMAR = 0u;
        MDMA_Channel0->CMDR = 0u;
        MDMA_Channel0->CTBR = ((((uint32_t)(uintptr_t)&song_tam[0][0]) & 0xFF000000UL) == 0x20000000UL) ? MDMA_CTBR_SBUS : 0u;
        __DSB();
        MDMA_Channel0->CCR = MDMA_CCR_PL_0 | MDMA_CCR_EN;
        __DSB();
        MDMA_Channel0->CCR |= MDMA_CCR_SWRQ;
        for (uint32_t w = 0u; w < 50000u && !(MDMA_Channel0->CISR & (MDMA_CISR_CTCIF | MDMA_CISR_TEIF)); w++) {
            __NOP();
        }
        __DSB();
        const uint32_t cisr2 = MDMA_Channel0->CISR;
        const uint32_t cesr2 = MDMA_Channel0->CESR;
        MDMA_Channel0->CCR &= ~MDMA_CCR_EN;
        for (uint32_t w = 0u; w < 10000u && (MDMA_Channel0->CCR & MDMA_CCR_EN); w++) {
            __NOP();
        }
        MDMA_Channel0->CIFCR = MDMA_CIFCR_CTEIF | MDMA_CIFCR_CCTCIF | MDMA_CIFCR_CBRTIF | MDMA_CIFCR_CBTIF | MDMA_CIFCR_CLTCIF;
        if ((cisr2 & MDMA_CISR_CTCIF) && !(cisr2 & MDMA_CISR_TEIF) && (cesr2 == 0u)) {
            uint8_t ok2d = 1u;
            for (unsigned p = 0u; p < STEP_DMA_PORTS && ok2d; p++) {
                for (unsigned k = 0u; k < PVT_DMA_HALF; k++) {
                    if (song_dma[p][k] != (0x5A000000u | (p << 16u) | k) || song_dma[p][PVT_DMA_HALF + k] != 0xDEADBEEFu) {
                        ok2d = 0u;
                        break;
                    }
                }
            }
            if (ok2d) {
                /* 4. Bảng sóng MOVE: 5 dòng × 64 từ, bỏ qua nửa dòng còn lại ở nguồn. */
                for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {
                    for (unsigned k = 0u; k < STEP_DMA_HALF; k++) {
                        song_tam[p][k] = 0xC3000000u | (p << 16u) | k;
                        song_tam[p][STEP_DMA_HALF + k] = 0xBAD00000u | k;
                    }
                    for (unsigned s = 0u; s < PVT_DMA_SLOTS; s++) {
                        song_dma[p][s] = (s < STEP_DMA_HALF) ? 0u : 0xA5A55A5Au;
                    }
                }
                __DSB();
                MDMA_Channel0->CIFCR =
                    MDMA_CIFCR_CTEIF | MDMA_CIFCR_CCTCIF | MDMA_CIFCR_CBRTIF | MDMA_CIFCR_CBTIF | MDMA_CIFCR_CLTCIF;
                MDMA_Channel0->CTCR = MDMA_CTCR_SWRM | MDMA_CTCR_BWM | MDMA_CTCR_TRGM | MDMA_CTCR_PKE
                                      | (127UL << MDMA_CTCR_TLEN_Pos) | MDMA_CTCR_SSIZE_1 | MDMA_CTCR_SINC_1
                                      | MDMA_CTCR_SINCOS_1 | MDMA_CTCR_DSIZE | MDMA_CTCR_DINC_1 | MDMA_CTCR_DINCOS;
                MDMA_Channel0->CBNDTR = 256UL | (4UL << MDMA_CBNDTR_BRC_Pos);
                MDMA_Channel0->CSAR = (uint32_t)(uintptr_t)&song_tam[0][0];
                MDMA_Channel0->CDAR = (uint32_t)(uintptr_t)&song_dma[0][0];
                MDMA_Channel0->CBRUR = (256UL << MDMA_CBRUR_SUV_Pos) | (768UL << MDMA_CBRUR_DUV_Pos);
                MDMA_Channel0->CLAR = 0u;
                MDMA_Channel0->CTBR =
                    ((((uint32_t)(uintptr_t)&song_tam[0][0]) & 0xFF000000UL) == 0x20000000UL) ? MDMA_CTBR_SBUS : 0u;
                __DSB();
                MDMA_Channel0->CCR = MDMA_CCR_PL_0 | MDMA_CCR_EN;
                __DSB();
                MDMA_Channel0->CCR |= MDMA_CCR_SWRQ;
                for (uint32_t w = 0u; w < 50000u && !(MDMA_Channel0->CISR & (MDMA_CISR_CTCIF | MDMA_CISR_TEIF)); w++) {
                    __NOP();
                }
                __DSB();
                const uint32_t cisr3 = MDMA_Channel0->CISR;
                const uint32_t cesr3 = MDMA_Channel0->CESR;
                MDMA_Channel0->CCR &= ~MDMA_CCR_EN;
                for (uint32_t w = 0u; w < 10000u && (MDMA_Channel0->CCR & MDMA_CCR_EN); w++) {
                    __NOP();
                }
                MDMA_Channel0->CIFCR =
                    MDMA_CIFCR_CTEIF | MDMA_CIFCR_CCTCIF | MDMA_CIFCR_CBRTIF | MDMA_CIFCR_CBTIF | MDMA_CIFCR_CLTCIF;
                if ((cisr3 & MDMA_CISR_CTCIF) && !(cisr3 & MDMA_CISR_TEIF) && (cesr3 == 0u)) {
                    for (unsigned p = 0u; p < STEP_DMA_PORTS && ok2d; p++) {
                        for (unsigned s = 0u; s < PVT_DMA_SLOTS; s++) {
                            const uint32_t exp_w = (s < STEP_DMA_HALF) ? (0xC3000000u | (p << 16u) | s) : 0xA5A55A5Au;
                            if (song_dma[p][s] != exp_w) {
                                ok2d = 0u;
                                break;
                            }
                        }
                    }
                } else {
                    ok2d = 0u;
                }
            }
            mdma_song_dat = ok2d;
        }
    }
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {
        const uint32_t rst = step_ha_sram[p];
        for (unsigned k = 0u; k < PVT_DMA_HALF; k++) {
            song_tam[p][k] = rst;
            song_nghi[p][k] = rst;
        }
        for (unsigned s = 0u; s < PVT_DMA_SLOTS; s++) {
            song_dma[p][s] = 0u;
        }
    }
    __DSB();
    return 1u;
}

/* USART1 (PA9 phát, PA10 thu) 460800 8N1. Thu: DMA2 Stream0 chạy vòng vào `rx_ring`; phát: DMA2 Stream1 đọc thẳng `tx_ring`.
 * Reset cứng USART1 trước khi cài để xóa cấu hình do bootloader trong ROM để lại. [v461: init_usart1_dma_early] */
static void khoi_tao_usart1_dma(void) {
    dat_che_do_chan((chan_t){GPIOA, 9}, 2, 7, 0);
    dat_che_do_chan((chan_t){GPIOA, 10}, 2, 7, 1); /* kéo lên vì đường thu rảnh ở mức cao */
    GPIOA->OSPEEDR &= ~((3u << (2u * 9u)) | (3u << (2u * 10u)));
    RCC->D2CCIP2R &= ~RCC_D2CCIP2R_USART16910SEL_Msk;
    (void)RCC->D2CCIP2R;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;
    (void)RCC->AHB1ENR;
    RCC->AHB1RSTR |= RCC_AHB1RSTR_DMA2RST;
    (void)RCC->AHB1RSTR;
    RCC->AHB1RSTR &= ~RCC_AHB1RSTR_DMA2RST;
    (void)RCC->AHB1RSTR;
    __DSB();

    DMA2_Stream0->CR = 0u;
    DMA_DOI_TAT(DMA2_Stream0);
    DMA2->LIFCR = 0x3Du;
    DMA2_Stream0->PAR = (uint32_t)&USART1->RDR;
    DMA2_Stream0->M0AR = (uint32_t)rx_ring;
    DMA2_Stream0->NDTR = UART_RX_RING_SIZE;
    DMA2_Stream0->FCR = 0u;
    DMAMUX1_Channel8->CCR = DMA_REQUEST_USART1_RX;
    DMA2_Stream0->CR =
        DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_HTIE | DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE | DMA_SxCR_PL_0;
    DMA2_Stream0->CR |= DMA_SxCR_EN;
    __DSB();
    NVIC_ClearPendingIRQ(DMA2_Stream0_IRQn);
    NVIC_SetPriority(DMA2_Stream0_IRQn, 2);
    NVIC_EnableIRQ(DMA2_Stream0_IRQn);

    DMA2_Stream1->CR = 0u;
    DMA_DOI_TAT(DMA2_Stream1);
    DMA2->LIFCR = (0x3Du << 6u);
    DMA2_Stream1->PAR = (uint32_t)&USART1->TDR;
    DMA2_Stream1->M0AR = (uint32_t)uart_tx_dma_buf;
    DMA2_Stream1->NDTR = 0u;
    DMA2_Stream1->FCR = 0u; /* gửi trực tiếp từng byte, không dùng FIFO */
    DMAMUX1_Channel9->CCR = DMA_REQUEST_USART1_TX;
    DMA2_Stream1->CR = DMA_SxCR_DIR_0 | DMA_SxCR_MINC | DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE | DMA_SxCR_PL_0;
    tx_dma_len = 0u;
    tx_dma_busy = 0u;
    __DSB();
    NVIC_ClearPendingIRQ(DMA2_Stream1_IRQn);
    NVIC_SetPriority(DMA2_Stream1_IRQn, 2);
    NVIC_EnableIRQ(DMA2_Stream1_IRQn);

    /* Reset cứng để xóa hết cấu hình của bootloader trong ROM. */
    RCC->APB2RSTR |= RCC_APB2RSTR_USART1RST;
    (void)RCC->APB2RSTR;
    RCC->APB2RSTR &= ~RCC_APB2RSTR_USART1RST;
    (void)RCC->APB2RSTR;
    __DSB();
    USART1->CR1 = 0;
    USART1->CR2 = 0u;
    USART1->PRESC = 0u;
    USART1->BRR = (HAL_RCC_GetPCLK2Freq() + (USART_BAUD >> 1u)) / USART_BAUD;
    USART1->CR3 = USART_CR3_DMAT | USART_CR3_DMAR | USART_CR3_EIE;
    USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF | USART_ICR_IDLECF;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_IDLEIE | USART_CR1_FIFOEN;
    NVIC_ClearPendingIRQ(USART1_IRQn);
    NVIC_SetPriority(USART1_IRQn, 2);
    NVIC_EnableIRQ(USART1_IRQn);
}

/* Cấp xung nhịp ngoại vi, tự kiểm các khối tăng tốc, cài chân, 6 bộ đếm encoder, nút dừng khẩn và ngắt giám sát TIM6.
 * Mức ưu tiên ngắt (số nhỏ hơn được chạy trước):
 *   0: EXTI0 (dừng khẩn), DMA1 Stream4 (phát xung)    1: TIM6 (giám sát, LQR/LQG)    2: USART1, DMA2 (truyền thông)
 * Lúc này phanh đóng, ENA tắt, STEP ở mức thấp. [v461: init_hardware] */
static void khoi_tao_phan_cung(void) {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIOCEN | RCC_AHB4ENR_GPIODEN | RCC_AHB4ENR_GPIOEEN
                    | RCC_AHB4ENR_GPIOFEN | RCC_AHB4ENR_CRCEN;
    RCC->AHB2ENR |= RCC_AHB2ENR_CORDICEN | RCC_AHB2ENR_FMACEN;
    RCC->APB1LENR |= RCC_APB1LENR_TIM2EN | RCC_APB1LENR_TIM3EN | RCC_APB1LENR_TIM4EN | RCC_APB1LENR_TIM6EN;
    RCC->APB1HENR |= RCC_APB1HENR_TIM23EN | RCC_APB1HENR_TIM24EN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_USART1EN;
    (void)RCC->AHB4ENR;
    (void)RCC->AHB2ENR;
    (void)RCC->APB2ENR;
    /* Bật truyền thông trước, để có lỗi ở các bước sau thì máy tính vẫn đọc được. */
    khoi_tao_usart1_dma();
    cordic_dat = cordic_tu_kiem();
    (void)cordic_dat;
    RCC->AHB3ENR |= RCC_AHB3ENR_MDMAEN;
    (void)RCC->AHB3ENR;
    mdma_dat = mdma_tu_kiem();
    fmac_dat = fmac_tu_kiem();
    io_comp_dat = io_comp_khoi_tao();
    adc3_khoi_tao();
    for (unsigned i = 0; i < AXES; i++) {
        ghi_chan(chan_step[i], 0);
        ghi_chan(chan_ena[i], 1);
        dat_che_do_chan(chan_step[i], ROBOT_COMMISSIONED ? 1 : 0, 0, 0);
        dat_che_do_chan(chan_dir[i], ROBOT_COMMISSIONED ? 1 : 0, 0, 0);
        dat_che_do_chan(chan_ena[i], ROBOT_COMMISSIONED ? 1 : 0, 0, 0);
        /* ALM tích cực mức thấp, kéo lên. Đứt dây ALM cũng đọc ra mức cao nên không phát hiện được. */
        dat_che_do_chan(chan_alm[i], 0, 0, 1);
        dat_che_do_chan(enc_cau_hinh[i].a, 2, enc_cau_hinh[i].afa, 1);
        dat_che_do_chan(enc_cau_hinh[i].b, 2, enc_cau_hinh[i].afb, 1);
        TIM_TypeDef *t = enc_cau_hinh[i].tim;
        t->CR1 = 0;
        t->PSC = 0;
        t->ARR = enc_cau_hinh[i].bits == 32 ? 0xffffffffu : 0xffffu;
        /* Lọc 8 mẫu ở 275/8 MHz: bỏ xung nhiễu ngắn hơn khoảng 230 ns, vẫn dư sức đọc 200 000 đếm/s. */
        t->CCMR1 = TIM_CCMR1_CC1S_0 | (9u << TIM_CCMR1_IC1F_Pos) | TIM_CCMR1_CC2S_0 | (9u << TIM_CCMR1_IC2F_Pos);
        t->CCER = enc_cau_hinh[i].invert ? TIM_CCER_CC1P : 0u;
        t->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1; /* đếm cả hai kênh A và B (×4) */
        t->EGR = TIM_EGR_UG;
        t->CR1 = TIM_CR1_CEN;
        enc_tho_truoc[i] = t->CNT;
    }
    ghi_chan(chan_phanh, 0);
    dat_che_do_chan(chan_phanh, ROBOT_COMMISSIONED ? 1 : 0, 0, 0);
    dat_che_do_chan(chan_estop, 0, 0, 2); /* E-STOP kéo xuống: hở dây = dừng */
    for (volatile uint32_t estop_settle = 0u; estop_settle < 2048u; estop_settle++) {
        __NOP();
    }
    estop_cho_on_dinh = 0u;
    estop_chot = 0u;
    estop_ngat = estop_chan_dang_ho() ? 0u : 1u;
    estop_dem_thap = estop_ngat ? ESTOP_DEBOUNCE_TICKS : 0u;
    estop_dem_cao = estop_ngat ? 0u : ESTOP_RELEASE_HALF_MS;
    RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
    (void)RCC->APB4ENR;
    __DSB();
    SYSCFG->EXTICR[0] = (SYSCFG->EXTICR[0] & ~SYSCFG_EXTICR1_EXTI0_Msk) | SYSCFG_EXTICR1_EXTI0_PC;
    EXTI->FTSR1 |= EXTI_FTSR1_TR0;
    EXTI->PR1 = EXTI_PR1_PR0;
    EXTI->IMR1 |= EXTI_IMR1_IM0;
    __DSB();
    NVIC_ClearPendingIRQ(EXTI0_IRQn);
    NVIC_SetPriority(EXTI0_IRQn, 0);
    NVIC_EnableIRQ(EXTI0_IRQn);

    TIM6->PSC = HAL_RCC_GetPCLK1Freq() * 2u / 1000000u - 1u;
    TIM6->ARR = 1000000u / SUPERVISOR_HZ - 1u;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0;
    TIM6->DIER = TIM_DIER_UIE;
    /* Ưu tiên: 0 = dừng khẩn và phát xung, 1 = giám sát, 2 = truyền thông. */
    NVIC_SetPriority(TIM6_DAC_IRQn, 1);
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
    TIM6->CR1 = TIM_CR1_CEN;
    cpu_mhz = SystemCoreClock / 1000000u;
    if (!cpu_mhz) cpu_mhz = 1u;
    ngat_dma_chuan = cpu_mhz * (STEP_DMA_HALF * DMA_BSRR_SLOT_US);
    ngat_dma_lech_max = (SystemCoreClock + 49999999u) / 50000000u;
}

/* ===========================================================================================================================
 * MỤC 10. THU PHÁT UART BẰNG DMA, NGẮT DỪNG KHẨN
 * ========================================================================================================================== */
/* Cập nhật `rx_head` theo số byte DMA còn phải nhận. Vòng đầy thì bật cờ tràn. [v461: usart1_dma_sync_rx_head] */
static inline void rx_cap_nhat_head(void) {
    const uint32_t khoa = khoa_ngat();
    uint16_t ndtr = (uint16_t)DMA2_Stream0->NDTR;
    uint16_t new_head = (uint16_t)((UART_RX_RING_SIZE - ndtr) & UART_RX_RING_MASK);
    if (new_head != rx_head) {
        uint16_t used = (uint16_t)((rx_head - rx_tail) & UART_RX_RING_MASK);
        uint16_t added = (uint16_t)((new_head - rx_head) & UART_RX_RING_MASK);
        uart_rx_total += added;
        if ((uint32_t)used + (uint32_t)added >= UART_RX_RING_SIZE) {
            rx_overflow = 1u;
            rx_overflow_latched = 1u;
        }
        __DMB();
        rx_head = new_head;
    }
    mo_ngat(khoa);
}

ROBOT_ITCM_FUNC static void tx_nap_dma(void);

/* tx_nap_dma() trong vùng khóa ngắt. [đồ án] */
static inline __attribute__((always_inline)) void tx_nap_dma_co_khoa(void) {
    const uint32_t luu = khoa_ngat();
    tx_nap_dma();
    mo_ngat(luu);
}

/* Vòng lặp chính gọi mỗi vòng để đường truyền tự sống lại: đếm và xóa cờ lỗi thu, bật lại DMA thu nếu nó tự tắt,
 * khôi phục các bit cấu hình USART1, mở lại DMA phát nếu bị kẹt. [v461: usart1_recover_hw_errors] */
static inline void usart1_phuc_hoi_loi(void) {
    const uint32_t khoa = khoa_ngat();
    uint32_t err = USART1->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE);
    if (ROBOT_UNLIKELY(err != 0u)) {
        if (err & USART_ISR_FE) uart_rx_framing++;
        if (err & USART_ISR_NE) uart_rx_noise++;
        if (err & USART_ISR_ORE) uart_rx_overrun++;
        if (err & USART_ISR_PE) uart_rx_parity++;
        USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
        __DMB();
        __DSB(); /* chắc chắn cờ đã xóa trước khi đọc lại ISR */
    }
    if (ROBOT_UNLIKELY(!(DMA2_Stream0->CR & DMA_SxCR_EN))) {
        DMA2->LIFCR = 0x3Du;
        DMA2_Stream0->PAR = (uint32_t)&USART1->RDR;
        DMA2_Stream0->M0AR = (uint32_t)rx_ring;
        DMA2_Stream0->NDTR = UART_RX_RING_SIZE;
        DMAMUX1_Channel8->CCR = DMA_REQUEST_USART1_RX;
        rx_head = 0u;
        rx_tail = 0u;
        rx_dma_epoch++;
        __DMB();
        DMA2_Stream0->CR |= DMA_SxCR_EN;
        __DSB();
    }
    if (ROBOT_UNLIKELY((USART1->CR1 & (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_IDLEIE))
                       != (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_IDLEIE))) {
        USART1->CR1 |= (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_IDLEIE);
    }
    if (ROBOT_UNLIKELY((USART1->CR3 & (USART_CR3_DMAT | USART_CR3_DMAR | USART_CR3_EIE))
                       != (USART_CR3_DMAT | USART_CR3_DMAR | USART_CR3_EIE))) {
        USART1->CR3 |= (USART_CR3_DMAT | USART_CR3_DMAR | USART_CR3_EIE);
    }
    const uint32_t tx_lisr = DMA2->LISR;
    if (ROBOT_UNLIKELY(tx_lisr & (DMA_LISR_TEIF1 | DMA_LISR_DMEIF1))) {
        if (DMA2_Stream1->CR & DMA_SxCR_EN) {
            DMA2_Stream1->CR &= ~DMA_SxCR_EN;
            DMA_DOI_TAT(DMA2_Stream1);
        }
        DMA2->LIFCR = (0x3Du << 6u);
        __DSB();
        NVIC_ClearPendingIRQ(DMA2_Stream1_IRQn);
        if (tx_dma_busy && tx_dma_len > 0u) {
            uint16_t rem = (uint16_t)DMA2_Stream1->NDTR;
            uint16_t sent = (rem <= tx_dma_len) ? (uint16_t)(tx_dma_len - rem) : tx_dma_len;
            tx_tail = (uint16_t)((tx_tail + sent) & UART_TX_RING_MASK);
        }
        tx_dma_busy = 0u;
        tx_dma_len = 0u;
        tx_nap_dma();
    } else if (ROBOT_UNLIKELY(tx_dma_busy && !(DMA2_Stream1->CR & DMA_SxCR_EN))) {
        /* DMA đã dừng nhưng ngắt báo xong chưa chạy (đang khóa ngắt): cứ để ngắt đó xử lý.
         * Không có cờ nào treo mà vẫn báo bận thì dọn trạng thái rồi gửi tiếp. */
        if (!(tx_lisr & DMA_LISR_TCIF1) && !NVIC_GetPendingIRQ(DMA2_Stream1_IRQn)) {
            DMA2->LIFCR = (0x3Du << 6u);
            __DSB();
            NVIC_ClearPendingIRQ(DMA2_Stream1_IRQn);
            if (tx_dma_len > 0u) {
                uint16_t rem = (uint16_t)DMA2_Stream1->NDTR;
                uint16_t sent = (rem <= tx_dma_len) ? (uint16_t)(tx_dma_len - rem) : tx_dma_len;
                tx_tail = (uint16_t)((tx_tail + sent) & UART_TX_RING_MASK);
            }
            tx_dma_busy = 0u;
            tx_dma_len = 0u;
            tx_nap_dma();
        }
    } else if (tx_tail != tx_head && !tx_dma_busy && !(DMA2_Stream1->CR & DMA_SxCR_EN)) {
        tx_nap_dma();
    }
    mo_ngat(khoa);
    (void)uart_rx_parity; /* chỉ để đếm, xem bằng debugger */
}

/* Giao cho DMA đoạn liền mạch kế tiếp của `tx_ring` nếu DMA đang rảnh (đoạn quấn vòng gửi thành hai lần).
 * Gọi trong vùng khóa ngắt; ngắt DMA2 Stream1 gọi lại khi gửi xong. [v461: usart1_tx_kick_dma] */
ROBOT_ITCM_FUNC static void tx_nap_dma(void) {
    if (!tx_dma_busy && !(DMA2_Stream1->CR & DMA_SxCR_EN) && (tx_tail != tx_head)) {
        uint16_t t = tx_tail;
        uint16_t h = tx_head;
        uint16_t chunk = (h > t) ? (uint16_t)(h - t) : (uint16_t)(UART_TX_RING_SIZE - t);
        tx_dma_len = chunk;
        DMA2_Stream1->PAR = (uint32_t)&USART1->TDR;
        DMA2_Stream1->M0AR = (uint32_t)&tx_ring[t];
        DMA2_Stream1->NDTR = chunk;
        DMA2->LIFCR = (0x3Du << 6u);
        USART1->ICR = USART_ICR_TCCF;
        __DSB();
        NVIC_ClearPendingIRQ(DMA2_Stream1_IRQn);
        tx_dma_busy = 1u;
        __DMB();
        __DSB();
        DMA2_Stream1->CR |= DMA_SxCR_EN;
    }
}

/* DMA thu: báo mỗi nửa vòng `rx_ring`, hoặc khi DMA gặp lỗi. [v461] */
ROBOT_ITCM_FUNC void DMA2_Stream0_IRQHandler(void) {
    uint32_t lisr = DMA2->LISR;
    DMA2->LIFCR = (lisr & 0x3Du);
    __DSB();
    rx_cap_nhat_head();
    if (ROBOT_UNLIKELY(lisr & (DMA_LISR_TEIF0 | DMA_LISR_DMEIF0))) {
        usart1_phuc_hoi_loi();
    }
}

/* DMA phát: gửi xong một đoạn thì tính số byte đã đi, dời `tx_tail` rồi nạp đoạn sau. [v461] */
ROBOT_ITCM_FUNC void DMA2_Stream1_IRQHandler(void) {
    uint32_t lisr = DMA2->LISR;
    DMA2->LIFCR = (lisr & (0x3Du << 6u));
    __DSB();
    if (lisr & (DMA_LISR_TCIF1 | DMA_LISR_TEIF1 | DMA_LISR_DMEIF1)) {
        if (ROBOT_UNLIKELY(DMA2_Stream1->CR & DMA_SxCR_EN)) {
            DMA2_Stream1->CR &= ~DMA_SxCR_EN;
            DMA_DOI_TAT(DMA2_Stream1);
        }
        /* RM0468 §15.3.17: tắt luồng có thể làm bật cờ TCIF1 muộn, nên xóa cờ sau khi tắt. */
        DMA2->LIFCR = (0x3Du << 6u);
        __DSB();
        if (tx_dma_busy && tx_dma_len > 0u) {
            uint16_t rem = (uint16_t)DMA2_Stream1->NDTR;
            uint16_t sent = (rem <= tx_dma_len) ? (uint16_t)(tx_dma_len - rem) : tx_dma_len;
            tx_tail = (uint16_t)((tx_tail + sent) & UART_TX_RING_MASK);
        }
        tx_dma_busy = 0u;
        tx_dma_len = 0u;
        tx_nap_dma();
    }
}

/* Đường thu im (IDLE) sau một khung → cập nhật `rx_head` ngay, không đợi đầy nửa vòng; cờ lỗi thu → phục hồi. [v461] */
ROBOT_ITCM_FUNC void USART1_IRQHandler(void) {
    uint32_t flags = USART1->ISR;
    if (flags & USART_ISR_IDLE) {
        USART1->ICR = USART_ICR_IDLECF;
        __DSB();
        rx_cap_nhat_head();
    }
    if (ROBOT_UNLIKELY(flags & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE))) {
        usart1_phuc_hoi_loi();
        rx_cap_nhat_head();
    }
}

/* Nhấn dừng khẩn (sườn xuống PC0), ưu tiên cao nhất. Chân phải thấp liền 2 µs mới tính, để nhiễu ngắn không làm dừng robot.
 * Tắt TIM8 trước để cắt xung ngay, sau đó mới gọi dung_ngay() dọn trạng thái. [v461] */
ROBOT_ITCM_FUNC void EXTI0_IRQHandler(void) {
    EXTI->PR1 = EXTI_PR1_PR0;
    __DSB();
    if (ROBOT_UNLIKELY(!bo_qua_estop && !bench_che_do && (estop_cho_on_dinh >= ESTOP_BOOT_SETTLE_HALF_MS))) {
        const uint32_t t0 = DWT->CYCCNT;
        const uint32_t glitch_cyc = (cpu_mhz ? cpu_mhz : 550u) * 2u;
        do {
            if (estop_chan_dang_ho()) return;
        } while ((uint32_t)(DWT->CYCCNT - t0) < glitch_cyc);
        TIM8->BDTR &= ~TIM_BDTR_MOE;
        TIM8->DIER = 0u;
        TIM8->CR1 &= ~TIM_CR1_CEN;
        estop_ngat = 1u;
        if (on_dang_bat || da_arm || phanh_da_nha) estop_chot = 1u;
        dung_ngay();
    }
}

/* ===========================================================================================================================
 * MỤC 11. ĐIỀU KHIỂN GIẢM RUNG LQR / LQG 1 kHz (phần của đồ án)
 * ========================================================================================================================== */
/* Chế độ (lệnh 0x30): 0 không bù, 1 LQR, 3 LQG. Hai chế độ dùng chung ma trận K; LQR lấy trạng thái từ mô hình,
 * LQG thêm bộ lọc Kalman hiệu chỉnh theo encoder. Luật điều khiển nằm ở lqg_rung_khau_v461.c. Chế độ 2 của bản cũ đã bỏ. */
#include "ctrl_runtime_v461.h"  /* trạng thái bộ điều khiển, hằng số encoder và bước */
#include "lqg_rung_khau_v461.h" /* luật LQR/LQG và bộ hệ số */
static lqgrk_state_t lqg_tt;    /* xem bằng debugger: lqg_tt.rung_khau[6] (rad), toc_do_rung[6], xoan[6] */
#define CTRL_DUNG_MO_HINH(m) ((m) == 3u || (m) == 1u)
/* Encoder động cơ 1000 vạch × 4 = 4000 đếm/vòng, bằng số xung lệnh mỗi vòng, nên 1 đếm = 1 bước. */
#define ROBOT_CTRL_ENC_PER_STEP 1
static ctrl_state_t dk_tt; /* u, sai số, số bước bù của chu kỳ gần nhất */
static volatile uint8_t dk_che_do = 0u;
static volatile uint8_t dk_vong_kin = 0u; /* 1 = phát xung bù thật */
static volatile uint8_t dk_chia_nhip = 0u;
static volatile uint8_t dk_lay_moc = 1u;                   /* 1 = chu kỳ tới lấy sai số hiện tại làm mốc 0 */
static volatile uint32_t dk_tick = 0u, dk_chu_ky_max = 0u; /* số chu kỳ 1 ms; thời gian tính lớn nhất (nhịp CPU) */
static int32_t dk_e_moc[AXES], dk_e_truoc[AXES];
/* Vòng số liệu 1 kHz gửi về máy tính: TIM6 ghi ở head, vòng lặp chính lấy ở tail. Chỉ chạy khi máy tính bật. */
#define CTRL_TLM_N         64u
#define CTRL_TLM_PER_FRAME 7u

typedef struct {
    uint32_t tick;
    int16_t e[AXES];
} tlm_mau_t;

static tlm_mau_t tlm_vong[CTRL_TLM_N];
static volatile uint32_t tlm_head = 0u, tlm_tail = 0u, tlm_mat_mau = 0u;
static volatile uint8_t tlm_bat = 0u, tlm_seq = 0u;
static int16_t tlm_bu[AXES], tlm_rung[AXES];

/* Giới hạn về khoảng int16 để đóng vào khung. [đồ án] */
static inline int16_t bao_hoa_i16(int32_t v) { return (int16_t)(v > 32767 ? 32767 : (v < -32768 ? -32768 : v)); }

/* Ghi một mẫu 1 kHz vào vòng `tlm_vong` (ngắt TIM6 gọi); vòng lặp chính đóng khung 0x97 gửi đi.
 * `e` = số encoder − số xung lệnh (bước), `hold` = lệnh bù (bước), `rung` = rung khâu ước lượng (rad).
 * Đầy vòng thì bỏ mẫu và đếm. [đồ án] */
ROBOT_ITCM_FUNC static void tlm_ghi_mau(const int32_t e[AXES], const int32_t hold[AXES], const float rung[AXES]) {
    const uint32_t h = tlm_head;
    if ((uint32_t)(h - tlm_tail) >= CTRL_TLM_N) {
        tlm_mat_mau++;
        return;
    }
    tlm_mau_t *m = &tlm_vong[h & (CTRL_TLM_N - 1u)];
    m->tick = dk_tick;
    for (unsigned i = 0u; i < AXES; i++) {
        m->e[i] = bao_hoa_i16(e[i]);
        tlm_bu[i] = bao_hoa_i16(hold[i]);
        const float r = rung[i] * 1.0e6f; /* đổi rad sang µrad */
        tlm_rung[i] = (int16_t)(r > 32767.f ? 32767 : (r < -32768.f ? -32768 : (int32_t)r));
    }
    __DMB();
    tlm_head = h + 1u;
}

static int32_t dk_vi_tri_moc[AXES];             /* vị trí lệnh lúc lấy mốc */
#define LQGG_Q46_SCALE (1.0 / 70368744177664.0) /* 2^-46 */
#define LQGG_SLOT_HZ   400000.0                 /* số slot PVT mỗi giây */
/* Đường đi của xung bù: TIM6 bỏ vào hộp thư, nap_nua_dem_pvt() lấy ra cộng vào xung nợ của trục. */
static volatile int32_t bu_hop_thu[AXES];
static int32_t bu_da_yeu_cau[AXES];       /* tổng số bước bù đã bỏ vào hộp thư */
static volatile int32_t bu_da_phat[AXES]; /* tổng số bước bù bộ phát đã nhận */
static volatile uint8_t bu_da_ngat = 0u;  /* 1 = đã tự ngắt vì vượt ngưỡng */
static volatile uint8_t bu_con_du = 0u;   /* 1 = hết quỹ đạo mà phần bù chưa về 0 */
#if ROBOT_CTRL_ALLOW_APPLY
/* Ba bảng này được tool đọc lại từ file này để ghi vào hồ sơ chạy: giữ nguyên tên và cách viết. */
static const int32_t CTRL_INJ_CAP_PER_MS[AXES] = {2, 4, 5, 4, 4, 1};           /* bước bù tối đa mỗi ms */
static const int32_t CTRL_INJ_ERR_TRIP[AXES] = {325, 941, 1323, 554, 371, 65}; /* sai số bám quá mức này thì ngắt bù (LQG) */
static const int32_t CTRL_INJ_TOTAL_MAX[AXES] = {140, 448, 640, 255, 163, 10}; /* tổng bước bù quá mức này thì ngắt bù */
#endif

/* Bộ điều khiển giảm rung LQR/LQG, ngắt TIM6 gọi đúng mỗi 1 ms ngay sau khi đọc encoder. Một chu kỳ:
 *   1. sai số e = encoder − (xung lệnh − xung bù đã phát), so với mốc lấy lúc đặt chế độ;
 *   2. vận tốc và gia tốc tham chiếu lấy từ hệ số PVT của đoạn đang phát → mô-men tham chiếu τ;
 *   3. lqgrk_capnhat(): chế độ 1 (LQR) dùng trạng thái mô hình, chế độ 3 (LQG) thêm Kalman từ encoder → số bước cần bù;
 *   4. nếu bật vòng kín: đưa phần bù vào hộp thư `bu_hop_thu`, tối đa CTRL_INJ_CAP_PER_MS bước mỗi ms;
 *   5. lqgrk_du_doan(): tính trước trạng thái cho chu kỳ sau; ghi mẫu gửi về máy tính.
 * Chỉ bù khi đang phát PVT. Cuối quỹ đạo, khi hết đoạn chờ hoặc đã ngắt bù thì kéo phần bù về 0 để robot dừng đúng vị trí lệnh.
 * [đồ án] */
__attribute__((optimize("fp-contract=off"))) ROBOT_ITCM_FUNC static void dieu_khien_1khz(void) {
    if (dk_vua_bi_dung) {
        /* Robot vừa bị dừng: xung chờ phát đã hủy, nên xóa bù và lấy lại mốc. Muốn bù tiếp phải đặt lại chế độ từ máy tính. */
        dk_vua_bi_dung = 0u;
        for (unsigned i = 0u; i < AXES; i++) {
            bu_hop_thu[i] = 0;
            bu_da_yeu_cau[i] = 0;
            bu_da_phat[i] = 0;
        }
        dk_vong_kin = 0u;
        dk_lay_moc = 1u;
        bu_con_du = 0u;
        ctrl_reset(&dk_tt);
        lqgrk_reset(&lqg_tt);
    }
    if (dk_che_do == 0u) {
        if (!tlm_bat) return;
        /* Chế độ 0: không tính bù, chỉ ghi sai số encoder để đo mức rung gốc. */
        static const int32_t z0[AXES] = {0};
        static const float zf[AXES] = {0};
        int32_t e0m[AXES];
        for (unsigned i = 0u; i < AXES; i++) {
            const int64_t rel = enc_dem[i] - enc_goc[i];
            const uint32_t khoa = khoa_ngat();
            const int32_t cmd_i = vi_tri_lenh[i], taken_i = bu_da_phat[i];
            mo_ngat(khoa);
            const int32_t e_raw = (int32_t)(rel / ROBOT_CTRL_ENC_PER_STEP) - (cmd_i - taken_i);
            if (dk_lay_moc) dk_e_moc[i] = e_raw;
            e0m[i] = (int32_t)LQG_ENC_SIGN[i] * (e_raw - dk_e_moc[i]);
        }
        dk_lay_moc = 0u;
        tlm_ghi_mau(e0m, z0, zf);
        dk_tick++;
        return;
    }
    const uint32_t c0 = DWT->CYCCNT;
    float yq[AXES], yw[AXES], dq0[AXES] = {0};
    float lqgg_dq[AXES], lqgg_tau[AXES];
    int32_t lqgg_x[AXES]; /* vị trí lệnh chưa kể phần bù (xung) */
    int32_t e_int[AXES];
    for (unsigned i = 0u; i < AXES; i++) {
        const int64_t rel = enc_dem[i] - enc_goc[i];
        /* Tham chiếu = xung đã phát trừ phần bù đã phát = quỹ đạo gốc máy tính gửi.
         * Đọc cặp số này trong vùng khóa vì ngắt phát xung có thể chen vào giữa. */
        const uint32_t khoa = khoa_ngat();
        const int32_t cmd_i = vi_tri_lenh[i], taken_i = bu_da_phat[i];
        mo_ngat(khoa);
        const int32_t e_raw = (int32_t)(rel / ROBOT_CTRL_ENC_PER_STEP) - (cmd_i - taken_i);
        if (dk_lay_moc) {
            dk_e_moc[i] = e_raw;
            dk_e_truoc[i] = 0;
            dk_vi_tri_moc[i] = cmd_i - taken_i;
        }
        lqgg_x[i] = cmd_i - taken_i;
        lqgg_dq[i] = (float)((cmd_i - taken_i) - dk_vi_tri_moc[i]) * (float)LQG_DQ_STEP[i];
        const int32_t e = (int32_t)LQG_ENC_SIGN[i] * (e_raw - dk_e_moc[i]);
        e_int[i] = e;
        yq[i] = (float)e * (float)LQG_DQ_STEP[i];
        yw[i] = (float)(e - dk_e_truoc[i]) * (float)LQG_DQ_STEP[i] / (float)LQG_TS;
        dk_e_truoc[i] = e;
    }
    if (dk_lay_moc) {
        lqgrk_reset(&lqg_tt);
    }
    dk_lay_moc = 0u;
    if (CTRL_DUNG_MO_HINH(dk_che_do)) {
        /* Vận tốc, gia tốc tham chiếu lấy từ hệ số của đoạn PVT đang phát (Q46 mỗi slot) rồi đổi ra rad/s, rad/s².
         * Đang chạy MOVE hoặc đứng yên thì cả hai bằng 0. */
        float a_r[AXES], v_r[AXES];
        const uint8_t gen_now = (uint8_t)(dang_pvt && dang_sinh_xung);
        const uint32_t khoa = khoa_ngat();
        int64_t vq[AXES], aq[AXES];
        for (unsigned i = 0u; i < AXES; i++) {
            vq[i] = truc_pvt[i].vel_q46;
            aq[i] = truc_pvt[i].acc_q46;
        }
        mo_ngat(khoa);
        for (unsigned i = 0u; i < AXES; i++) {
            const double dqs = (double)LQG_DQ_STEP[i];
            v_r[i] = gen_now ? (float)((double)vq[i] * LQGG_Q46_SCALE * LQGG_SLOT_HZ * dqs) : 0.0f;
            a_r[i] = gen_now ? (float)((double)aq[i] * LQGG_Q46_SCALE * LQGG_SLOT_HZ * LQGG_SLOT_HZ * dqs) : 0.0f;
        }
        int32_t h3[AXES];
        /* Sai số góc + sai số vận tốc → ước lượng rung khâu → lệnh bù. */
        lqgrk_tau_ref(a_r, v_r, lqgg_dq, lqgg_tau);
        lqgrk_hieu_chinh = (uint8_t)(dk_che_do == 3u); /* chế độ 3 (LQG) hiệu chỉnh theo encoder, chế độ 1 (LQR) không */
        lqgrk_dat_tham_chieu(&lqg_tt, lqgg_dq);        /* so encoder với lệnh của đúng thời điểm trước đó (bù trễ driver) */
        lqgrk_bu_gon = 1u;
        lqgrk_dat_vi_tri(lqgg_x); /* khử gợn khớp 4 theo vị trí động cơ */
        lqgrk_capnhat(&lqg_tt, yq, yw, lqgg_tau, h3);
        /* Ước lượng ra NaN/Inf: xóa bộ ước lượng, ngắt bù và báo cờ, không để số hỏng nằm lại. */
        uint8_t xh_hong = 0u;
        for (unsigned r = 0u; r < LQGRK_NX; r++)
            if (!isfinite(lqg_tt.xh[r]) || !isfinite(lqg_tt.xe[r])) {
                xh_hong = 1u;
                break;
            }
        if (xh_hong) {
            lqgrk_reset(&lqg_tt);
            for (unsigned i = 0u; i < AXES; i++) h3[i] = 0;
            bu_da_ngat = 1u;
        }
        for (unsigned i = 0u; i < AXES; i++) {
            dk_tt.hold[i] = h3[i];
            dk_tt.u[i] = lqg_tt.u[i];
            dk_tt.e_q[i] = lqg_tt.e_q[i];
        }
    }
#if ROBOT_CTRL_ALLOW_APPLY
    /* Chỉ bù khi đang phát PVT; chạy MOVE hoặc đứng yên thì không. */
    const uint8_t gen = (uint8_t)(dang_pvt && dang_sinh_xung);
    const uint8_t apply_eff = (uint8_t)(dk_vong_kin && gen && !bu_da_ngat);
    /* Đường tính của chế độ cũ; lệnh 0x30 chỉ nhận 0, 1, 3 nên hiện không chế độ nào đi vào. */
    if (!CTRL_DUNG_MO_HINH(dk_che_do)) ctrl_step(&dk_tt, yq, yw, dq0, dk_che_do, apply_eff);
    if (dk_vong_kin) {
        uint8_t any_res = 0u;
        /* Phần còn lại của quỹ đạo toàn đoạn đứng yên (máy tính thêm 300 ms cuối bài) thì bắt đầu kéo phần bù về 0. */
        uint8_t rem_dwell = 1u;
        for (unsigned i = 0u; i < AXES && rem_dwell; i++)
            if (doan_chay.dp[i] != 0) rem_dwell = 0u;
        for (unsigned k = 0u; k < hd_so_doan && rem_dwell; k++) {
            const doan_t *sg = &hang_doi[(hd_tail + k) & (QUEUE_CAP - 1u)];
            for (unsigned i = 0u; i < AXES; i++)
                if (sg->dp[i] != 0) {
                    rem_dwell = 0u;
                    break;
                }
        }
        for (unsigned i = 0u; i < AXES; i++) {
            if (ctrl_inj_should_trip(ctrl_inj_err_giam_sat(dk_che_do, e_int[i]), bu_da_yeu_cau[i], CTRL_INJ_ERR_TRIP[i],
                                     CTRL_INJ_TOTAL_MAX[i]))
                bu_da_ngat = 1u;
            if (gen) {
                /* Hết đoạn chờ, sắp đứng yên, đã ngắt hoặc tắt vòng kín → kéo bù về 0 để dừng đúng vị trí máy tính tính ra. */
                const uint8_t fade = (uint8_t)(hd_so_doan == 0u || rem_dwell || bu_da_ngat || !apply_eff);
                const int32_t d = ctrl_inj_delta(dk_tt.hold[i], bu_da_yeu_cau[i], CTRL_INJ_CAP_PER_MS[i], fade);
                if (d != 0) {
                    const uint32_t khoa = khoa_ngat();
                    /* Kiểm lại trong vùng khóa: vừa phát xong quỹ đạo thì không gửi nữa, vì hộp thư sẽ không được lấy. */
                    const uint8_t still_gen = (uint8_t)(dang_pvt && dang_sinh_xung);
                    if (still_gen) {
                        bu_hop_thu[i] += d;
                        bu_da_yeu_cau[i] += d;
                    }
                    mo_ngat(khoa);
                }
            }
            /* Còn dư bù = phần đã phát hoặc còn nằm trong hộp thư khi quỹ đạo đã hết. */
            if (!gen && (bu_da_phat[i] != 0 || bu_hop_thu[i] != 0)) any_res = 1u;
        }
        bu_con_du = any_res;
    }
    if (CTRL_DUNG_MO_HINH(dk_che_do)) lqgrk_du_doan(&lqg_tt, bu_da_yeu_cau, lqgg_tau, apply_eff);
#else
    (void)e_int;
    if (!CTRL_DUNG_MO_HINH(dk_che_do))
        ctrl_step(&dk_tt, yq, yw, dq0, dk_che_do, 0u);
    else {
        static const int32_t z6[AXES] = {0};
        lqgrk_du_doan(&lqg_tt, z6, lqgg_tau, 0u);
    }
#endif
    if (tlm_bat) {
        static const float zr[AXES] = {0};
        tlm_ghi_mau(e_int, dk_tt.hold, CTRL_DUNG_MO_HINH(dk_che_do) ? lqg_tt.rung_khau : zr);
    }
    dk_tick++;
    const uint32_t dc = DWT->CYCCNT - c0;
    if (dc > dk_chu_ky_max) dk_chu_ky_max = dc;
}

/* ===========================================================================================================================
 * MỤC 12. NGẮT GIÁM SÁT AN TOÀN TIM6
 * ========================================================================================================================== */
/* Ngắt giám sát, 1 kHz khi nghỉ và 2 kHz khi robot đang bật. Mỗi lần:
 *   1. xem DMA phát xung còn chạy không (đứng yên 2 ms hoặc có cờ lỗi → `dma_loi`);
 *   2. xét thời gian im lặng của máy tính (quá WATCHDOG_MS), lọc nút dừng khẩn, đọc encoder;
 *   3. gọi bộ LQR/LQG đúng 1 kHz;
 *   4. ALARM driver liên tục 3 ms → chốt lỗi và dừng (alarm_guard_step);
 *   5. mất liên lạc khi đang chạy → giảm tốc êm bằng cơ chế PAUSE rồi mới dừng (commloss_step);
 *   6. E-STOP, lỗi DMA, encoder tràn, ALARM → dừng ngay;
 *   7. hết thời gian giữ ENA thì tắt driver, ghi thời gian chạy của ngắt (đã trừ phần bị DMA1 chen vào). [v461, đồ án sửa] */
ROBOT_ITCM_FUNC void TIM6_DAC_IRQHandler(void) {
    const uint32_t preempt0 = dma1_chu_ky_chen;
    uint32_t cycle_start = DWT->CYCCNT;
    TIM6->SR = 0;
    (void)TIM6->SR;
    /* 1. DMA phát xung còn chạy không. */
    if (dma_dang_chay && !dang_tam_dung && ++dma_canh_tick >= (uint8_t)(giam_sat_hz / 1000u)) {
        dma_canh_tick = 0;
        uint16_t remaining = (uint16_t)DMA1_Stream4->NDTR;
        if (remaining == dma_ndtr_truoc)
            dma_dung_yen_ms++;
        else
            dma_dung_yen_ms = 0;
        dma_ndtr_truoc = remaining;
        if (ROBOT_UNLIKELY(dma_dung_yen_ms >= 2u || (DMA1->LISR & 0x030c030cu) || (DMA1->HISR & 0x0000000cu))) dma_loi = 1;
    }
    /* 2. Máy tính còn sống không, nút dừng khẩn, encoder. */
    uint32_t wd_expired = ((uint32_t)((uint32_t)uwTick - rx_lan_cuoi_ms) > WATCHDOG_MS);
    uint8_t raw_estop = estop_loc_nhieu();
    if (ROBOT_UNLIKELY(wd_expired)) {
        bo_qua_estop = 0u;
    }
    uint8_t estop_active = (!bo_qua_estop && !bench_che_do && raw_estop);
    enc_doc();
    /* 3. Bộ LQR/LQG, luôn đúng 1 kHz dù TIM6 chạy 1 hay 2 kHz. */
    if (++dk_chia_nhip >= (uint8_t)(giam_sat_hz / 1000u)) {
        dk_chia_nhip = 0u;
        dieu_khien_1khz();
    }
    /* 4. ALARM của driver. */
    const uint8_t alm_now = alarm_doc_2_tren_3();
    const uint8_t any_live_state =
        (uint8_t)(on_dang_bat || da_arm || da_home || dang_chuyen_dong || dang_tam_dung || yc_tam_dung || hd_so_doan
                  || dma_dang_chay || dang_sinh_xung || phanh_da_nha || driver_dang_bat || ena_giu_them);
    const uint8_t wd_disconnect_active = (uint8_t)(wd_expired
                                                   && (on_dang_bat || da_arm || dang_chuyen_dong || dang_tam_dung || yc_tam_dung
                                                       || hd_so_doan || dma_dang_chay || dang_sinh_xung || phanh_da_nha));
    const uint8_t sup_dt = (giam_sat_hz >= SUPERVISOR_ACTIVE_HZ) ? 1u : 2u;
#if ROBOT_SAFETY_ALARM_STOP
    const uint8_t alarm_trip =
        alarm_guard_step(&alarm_canh, alm_now, driver_dang_bat, (uint8_t)(driver_dang_bat != 0u && !bench_che_do), sup_dt,
                         (uint8_t)ROBOT_ALARM_STOP_MASK);
#else
    const uint8_t alarm_trip = 0u;
    (void)alm_now;
#endif
    const uint8_t hard_fault =
        (uint8_t)((estop_active && any_live_state) || (on_dang_bat && (dma_loi || (!bench_che_do && enc_tran)))
                  || (alarm_trip && any_live_state));
    /* 5. Mất liên lạc. */
    const uint8_t wd_any = (uint8_t)(wd_disconnect_active || (on_dang_bat && wd_expired));
    uint8_t cl_act = COMMLOSS_ACT_NONE;
    if (ROBOT_UNLIKELY(hard_fault)) {
        commloss.state = COMMLOSS_DONE; /* coi như đã xử lý xong, tránh dừng lần hai */
    } else {
        /* Đang giảm tốc vì người dùng bấm PAUSE thì cho giảm tiếp, không cắt ngang. */
        const uint8_t can_decel = (uint8_t)(da_arm && duoc_phep_chay() && dang_chuyen_dong && !dang_tam_dung && !dma_loi);
        const uint8_t motion_ended = (uint8_t)(!dang_chuyen_dong || dang_tam_dung);
        const uint16_t cl_max = dang_pvt ? (uint16_t)COMMLOSS_DECEL_MAX_PVT_HALF_MS : (uint16_t)COMMLOSS_DECEL_MAX_MOVE_HALF_MS;
        cl_act =
            commloss_step(&commloss, wd_any, can_decel, motion_ended, sup_dt, (uint8_t)ROBOT_SAFETY_COMMLOSS_DECEL, cl_max);
    }
    if (ROBOT_UNLIKELY(cl_act == COMMLOSS_ACT_START_DECEL)) {
        /* Mượn cơ chế PAUSE để giảm tốc, giới hạn theo gia tốc an toàn từng trục (khóa ngắt vì ngắt phát xung cũng dùng).
         * Người dùng đã bấm PAUSE thì giữ giới hạn của họ. */
        const uint32_t khoa = khoa_ngat();
        if (!yc_tam_dung) {
            for (unsigned i = 0u; i < AXES; i++) {
                const uint32_t lim = dang_pvt ? PVT_MAX_ACCEL_HZ_S : FEED_RAMP_HZ_S;
                tam_dung_gia_toc[i] = (commloss_gia_toc_hz_s[i] < lim) ? commloss_gia_toc_hz_s[i] : lim;
            }
            feed_truc_chan = AXES;
            feed_so_du = 0;
            __DMB();
            yc_tam_dung = 1;
        }
        __DMB();
        mo_ngat(khoa);
    }
    /* 6. Dừng. */
    if (ROBOT_UNLIKELY(hard_fault || cl_act == COMMLOSS_ACT_STOP)) {
        dung_ngay();
        if (wd_disconnect_active) {
            mkn_luu_vi_tri();
        }
    }
    /* 7. Hết thời gian giữ ENA cho phanh kẹp thì tắt driver. */
    if (ROBOT_UNLIKELY((estop_active || dma_loi) && ena_giu_them > 0u)) {
        ena_giu_them = 0u;
        driver_dang_bat = 0;
        driver_dat_ena(0);
    } else if (ena_giu_them > 0u && !on_dang_bat) {
        uint8_t dt_b = (giam_sat_hz >= SUPERVISOR_ACTIVE_HZ) ? 1u : 2u;
        if (ena_giu_them > dt_b)
            ena_giu_them = (uint16_t)(ena_giu_them - dt_b);
        else {
            ena_giu_them = 0u;
            driver_dang_bat = 0;
            driver_dat_ena(0);
        }
    }
    /* Thời gian chạy của ngắt này, trừ phần ngắt phát xung chen vào. */
    uint32_t raw_cycles = DWT->CYCCNT - cycle_start;
    uint32_t preempt_delta = dma1_chu_ky_chen - preempt0;
    uint32_t cycles = (raw_cycles > preempt_delta) ? (raw_cycles - preempt_delta) : 1u;
    giam_sat_so_ngat++;
    giam_sat_chu_ky += cycles;
    if (cycles > giam_sat_chu_ky_max) {
        giam_sat_chu_ky_max = cycles;
        giam_sat_hz_max = giam_sat_hz;
    }
}

/* ===========================================================================================================================
 * MỤC 13. HÀNG GỬI UART
 * ========================================================================================================================== */
/* Báo cho watchdog phần cứng biết chương trình còn chạy. [v461: iwdg1_refresh] */
static inline void iwdg_lam_moi(void) { IWDG1->KR = 0xAAAAu; }

/* Số byte còn trống trong vòng phát (luôn chừa 1 byte để phân biệt đầy và rỗng). [v461: uart_tx_free_slots] */
static inline uint16_t tx_cho_trong(void) {
    uint16_t h = tx_head;
    uint16_t t = tx_tail;
    __DMB();
    return (uint16_t)((t + UART_TX_RING_MASK - h) & UART_TX_RING_MASK);
}

/* Chuyển khung ưu tiên (ACK, NACK, phiên bản) từ hai vòng `ctrl_tx_*` sang vòng phát chính khi có chỗ.
 * Mỗi phần tử trong vòng ưu tiên = 1 byte độ dài + nội dung khung (≤ 32 byte). [v461: uart_flush_ctrl_tx] */
static void utx_day_sang_tx(void) {
    while (ctrl_tx_tail != ctrl_tx_head) {
        uint16_t c_tail = ctrl_tx_tail;
        uint16_t c_head = ctrl_tx_head;
        __DMB();
        uint16_t c_pending = (uint16_t)((c_head - c_tail) & 255u);
        if (!c_pending) break;
        uint8_t f_len = ctrl_tx_ring[c_tail];
        if (ROBOT_UNLIKELY(f_len == 0u || f_len > 32u || (uint16_t)(f_len + 1u) > c_pending)) {
            ctrl_tx_tail = c_head;
            break;
        }
        if (tx_cho_trong() < (uint16_t)f_len) {
            tx_nap_dma_co_khoa();
            return;
        }
        uint16_t head = tx_head;
        uint16_t rd = (uint16_t)((c_tail + 1u) & 255u);
        for (uint8_t i = 0u; i < f_len; i++) {
            tx_ring[head] = ctrl_tx_ring[rd];
            head = (uint16_t)((head + 1u) & UART_TX_RING_MASK);
            rd = (uint16_t)((rd + 1u) & 255u);
        }
        ctrl_tx_tail = rd;
        const uint32_t khoa = khoa_ngat();
        __DMB();
        tx_head = head;
        tx_nap_dma();
        mo_ngat(khoa);
    }
    while (ctrl_tx_ext_tail != ctrl_tx_ext_head) {
        uint16_t e_tail = ctrl_tx_ext_tail;
        uint16_t e_head = ctrl_tx_ext_head;
        __DMB();
        uint16_t e_pending = (uint16_t)((e_head - e_tail) & CTRL_TX_EXT_MASK);
        if (!e_pending) break;
        uint8_t f_len = ctrl_tx_ext_ring[e_tail];
        if (ROBOT_UNLIKELY(f_len == 0u || f_len > 32u || (uint16_t)(f_len + 1u) > e_pending)) {
            ctrl_tx_ext_tail = e_head;
            break;
        }
        if (tx_cho_trong() < (uint16_t)f_len) {
            tx_nap_dma_co_khoa();
            return;
        }
        uint16_t head = tx_head;
        uint16_t rd = (uint16_t)((e_tail + 1u) & CTRL_TX_EXT_MASK);
        for (uint8_t i = 0u; i < f_len; i++) {
            tx_ring[head] = ctrl_tx_ext_ring[rd];
            head = (uint16_t)((head + 1u) & UART_TX_RING_MASK);
            rd = (uint16_t)((rd + 1u) & CTRL_TX_EXT_MASK);
        }
        ctrl_tx_ext_tail = rd;
        const uint32_t khoa = khoa_ngat();
        __DMB();
        tx_head = head;
        tx_nap_dma();
        mo_ngat(khoa);
    }
}

/* Gửi khung ngắn ưu tiên mà không chờ: vào thẳng vòng phát nếu còn chỗ, không thì xếp vào vòng ưu tiên chính rồi vòng phụ.
 * Cả ba đều đầy mới bỏ khung và đếm vào `uart_tx_dropped`. ACK/NACK nhờ vậy không làm chậm vòng lặp chính.
 * [v461: uart_send_ctrl_nonblock] */
static void utx_gui(const uint8_t *data, size_t n) {
    if (ROBOT_UNLIKELY(!data || !n || n > 32u)) return;
    utx_day_sang_tx();
    if (!utx_con_cho() && tx_cho_trong() >= (uint16_t)n) {
        uint16_t head = tx_head;
        size_t chunk = (size_t)(UART_TX_RING_SIZE - head);
        if (chunk > n) chunk = n;
        memcpy(&tx_ring[head], data, chunk);
        head = (uint16_t)((head + chunk) & UART_TX_RING_MASK);
        if (chunk < n) {
            size_t rem2 = n - chunk;
            memcpy(&tx_ring[head], &data[chunk], rem2);
            head = (uint16_t)((head + rem2) & UART_TX_RING_MASK);
        }
        const uint32_t khoa = khoa_ngat();
        __DMB();
        tx_head = head;
        tx_nap_dma();
        mo_ngat(khoa);
        return;
    }
    uint16_t c_head = ctrl_tx_head;
    uint16_t c_tail = ctrl_tx_tail;
    uint16_t c_free = (uint16_t)((c_tail + 255u - c_head) & 255u);
    if (ctrl_tx_ext_tail == ctrl_tx_ext_head && c_free >= (uint16_t)(n + 1u)) {
        ctrl_tx_ring[c_head] = (uint8_t)n;
        uint16_t wr = (uint16_t)((c_head + 1u) & 255u);
        for (size_t i = 0u; i < n; i++) {
            ctrl_tx_ring[wr] = data[i];
            wr = (uint16_t)((wr + 1u) & 255u);
        }
        __DMB();
        ctrl_tx_head = wr;
    } else {
        uint16_t e_head = ctrl_tx_ext_head;
        uint16_t e_tail = ctrl_tx_ext_tail;
        uint16_t e_free = (uint16_t)((e_tail + CTRL_TX_EXT_MASK - e_head) & CTRL_TX_EXT_MASK);
        if (e_free >= (uint16_t)(n + 1u)) {
            ctrl_tx_ext_ring[e_head] = (uint8_t)n;
            uint16_t wr = (uint16_t)((e_head + 1u) & CTRL_TX_EXT_MASK);
            for (size_t i = 0u; i < n; i++) {
                ctrl_tx_ext_ring[wr] = data[i];
                wr = (uint16_t)((wr + 1u) & CTRL_TX_EXT_MASK);
            }
            __DMB();
            ctrl_tx_ext_head = wr;
        } else {
            uart_tx_dropped++;
        }
    }
    tx_nap_dma_co_khoa();
}

/* Gửi khung bất kỳ, được phép chờ tối đa 20 ms cho vòng phát trống (vẫn làm mới watchdog). Quá hạn thì bỏ khung.
 * [v461: uart_send] */
static void tx_gui(const uint8_t *data, size_t n) {
    if (ROBOT_UNLIKELY(!data || !n || n > UART_TX_RING_MASK)) return;
    size_t written = 0;
    uint32_t wait_start_ms = HAL_GetTick();
    uint32_t tx_wait_spins = 0u;
    uint16_t last_seen_tail = tx_tail;
    while (written < n) {
        uint16_t head = tx_head;
        uint16_t tail = tx_tail;
        if (tail != last_seen_tail) {
            last_seen_tail = tail;
            wait_start_ms = HAL_GetTick();
            tx_wait_spins = 0u;
        }
        uint16_t free_slots = (uint16_t)((tail + UART_TX_RING_MASK - head) & UART_TX_RING_MASK);
        size_t need = (written == 0u) ? n : (n - written);
        if (free_slots < (uint16_t)need) {
            iwdg_lam_moi();
            const uint32_t khoa = khoa_ngat();
            __DMB();
            if (((tx_tail + UART_TX_RING_MASK - tx_head) & UART_TX_RING_MASK) < (uint16_t)need) {
                tx_nap_dma();
            }
            mo_ngat(khoa);
            __NOP();
            iwdg_lam_moi();
            if (tx_tail != last_seen_tail) {
                last_seen_tail = tx_tail;
                wait_start_ms = HAL_GetTick();
                tx_wait_spins = 0u;
                continue;
            }
            if ((uint32_t)(HAL_GetTick() - wait_start_ms) >= 20u || ++tx_wait_spins > 4096u) {
                uart_tx_dropped++;
                return;
            }
            continue;
        }
        tx_wait_spins = 0u;
        size_t rem = n - written;
        size_t chunk = (size_t)(UART_TX_RING_SIZE - head);
        if (chunk > rem) chunk = rem;
        memcpy(&tx_ring[head], &data[written], chunk);
        head = (uint16_t)((head + chunk) & UART_TX_RING_MASK);
        written += chunk;
        if (written < n) {
            size_t rem2 = n - written;
            memcpy(&tx_ring[head], &data[written], rem2);
            head = (uint16_t)((head + rem2) & UART_TX_RING_MASK);
            written += rem2;
        }
        wait_start_ms = HAL_GetTick();
        const uint32_t khoa = khoa_ngat();
        __DMB();
        tx_head = head;
        tx_nap_dma();
        mo_ngat(khoa);
    }
}

/* ===========================================================================================================================
 * MỤC 14. TỐC ĐỘ CHẠY (FEED): TĂNG GIẢM TỐC THEO ĐƯỜNG CONG S
 * ========================================================================================================================== */
/* Đường cong chữ S khi đổi tốc độ: s(u) = (1 − cos πu) / 2, u và kết quả dạng Q24. Gia tốc bắt đầu và kết thúc đều bằng 0
 * nên tay máy không giật khi PAUSE, RESUME, đổi feed. Tính bằng CORDIC; CORDIC không dùng được thì tính đa thức số nguyên.
 * [v461: feed_ramp_shape_c2_q24] */
ROBOT_ITCM_FUNC static inline uint32_t feed_duong_cong_s(uint32_t u_q24) {
    if (u_q24 == 0u) return 0u;
    if (u_q24 >= FEED_ONE_Q24) return FEED_ONE_Q24;
    if (ROBOT_LIKELY(cordic_dat != 0u)) {
        const uint32_t khoa = khoa_ngat();
        for (uint32_t rd_clr = 0u; rd_clr < 4u && (CORDIC->CSR & CORDIC_CSR_RRDY); rd_clr++) {
            (void)CORDIC->RDATA;
        }
        CORDIC->CSR = (0u << CORDIC_CSR_FUNC_Pos) | (6u << CORDIC_CSR_PRECISION_Pos) | (0u << CORDIC_CSR_SCALE_Pos);
        int32_t arg_q31 = (int32_t)(((int64_t)u_q24 - (int64_t)FEED_ONE_Q24) << 7u);
        CORDIC->WDATA = (uint32_t)arg_q31;
        uint32_t ok_rd = 0u;
        int32_t cos_q31 = 0;
        for (uint32_t w = 0u; w < 64u; w++) {
            if (CORDIC->CSR & CORDIC_CSR_RRDY) {
                cos_q31 = (int32_t)CORDIC->RDATA;
                ok_rd = 1u;
                break;
            }
        }
        mo_ngat(khoa);
        if (ROBOT_LIKELY(ok_rd != 0u)) {
            uint64_t sum_q31 = (uint64_t)((int64_t)cos_q31 + 2147483648LL);
            uint32_t sh = (uint32_t)((sum_q31 + 128ULL) >> 8u);
            return (sh > FEED_ONE_Q24) ? FEED_ONE_Q24 : sh;
        }
    }
    /* Không có CORDIC: đa thức số nguyên cho nửa đầu, nửa sau lấy đối xứng. */
    const uint32_t half_q24 = FEED_ONE_Q24 >> 1u;
    const uint8_t mirror = (u_q24 > half_q24) ? 1u : 0u;
    const uint32_t w_q24 = mirror ? (FEED_ONE_Q24 - u_q24) : u_q24;
    const uint32_t x_q30 = w_q24 << 7u;
    const int32_t z = (int32_t)(((uint64_t)x_q30 * (uint64_t)x_q30 + (1ULL << 29u)) >> 30u);
    int32_t acc = -253;
    acc = 13530 + (int32_t)(((int64_t)acc * (int64_t)z + (1LL << 29)) >> 30);
    acc = -493524 + (int32_t)(((int64_t)acc * (int64_t)z + (1LL << 29)) >> 30);
    acc = 11200996 + (int32_t)(((int64_t)acc * (int64_t)z + (1LL << 29)) >> 30);
    acc = -136187780 + (int32_t)(((int64_t)acc * (int64_t)z + (1LL << 29)) >> 30);
    acc = 662337939 + (int32_t)(((int64_t)acc * (int64_t)z + (1LL << 29)) >> 30);
    int32_t s_q30 = (int32_t)(((int64_t)acc * (int64_t)z + (1LL << 29)) >> 30);
    if (s_q30 < 0) s_q30 = 0;
    uint32_t s_q24 = (uint32_t)((s_q30 + 32) >> 6);
    if (s_q24 > half_q24) s_q24 = half_q24;
    return mirror ? (FEED_ONE_Q24 - s_q24) : s_q24;
}

/* Đưa hệ số tốc độ `feed_q24` (Q24, 2^24 = 100 %) tiến dần tới đích; ngắt phát xung gọi mỗi nửa bộ đệm.
 * Đích = 0 khi đang PAUSE hoặc mất điều kiện chạy; bình thường là mức người dùng đặt, chặn dưới mức an toàn của đoạn hiện tại.
 * Tốc độ đổi feed do trục "căng" nhất quyết định (gia tốc cho phép / tốc độ đỉnh nhỏ nhất), nên không trục nào vượt gia tốc.
 * Phần dư phép chia được cộng dồn (`feed_so_du`) để thời gian đổi tốc độ đúng tới từng nấc. [v461: feed_ramp] */
ROBOT_ITCM_FUNC static void feed_cap_nhat(unsigned logical_ticks) {
    const uint32_t prev_feed_snap_q24 = feed_q24;
    if (logical_ticks >= 32u) {
        feed_truoc_q24 = prev_feed_snap_q24;
        feed_noi_suy = 0u;
    }
    uint32_t target_q24 = 0u;
    if (!yc_tam_dung && !dang_tam_dung && !dma_loi && da_arm && on_dang_bat && (!ROBOT_COMMISSIONED || phanh_da_nha)) {
        target_q24 = feed_dat_q24;
        if (target_q24 < FEED_MIN_Q24) target_q24 = FEED_MIN_Q24;
        if (target_q24 > FEED_MAX_Q24) target_q24 = FEED_MAX_Q24;
        uint32_t max_safe_q24 = FEED_MAX_Q24;
        if ((dang_sinh_xung || (!dma_dang_chay && dang_chuyen_dong)) && doan_chay.feed_max_q24 > 0u
            && doan_chay.feed_max_q24 < max_safe_q24) {
            max_safe_q24 = doan_chay.feed_max_q24;
        } else if (!dang_sinh_xung && hd_so_doan > 0u && hang_doi[hd_tail].feed_max_q24 > 0u
                   && hang_doi[hd_tail].feed_max_q24 < max_safe_q24) {
            max_safe_q24 = hang_doi[hd_tail].feed_max_q24;
        }
        if (target_q24 > max_safe_q24) target_q24 = max_safe_q24;
    }
    /* Đích vừa đổi: bắt đầu đường cong S mới từ mức hiện tại. */
    if (target_q24 != feed_dich_q24) {
        feed_dau_q24 = feed_q24;
        feed_dich_q24 = target_q24;
        feed_u_q24 = (feed_q24 == target_q24) ? FEED_ONE_Q24 : 0u;
        feed_so_du = 0ULL;
    }
    if (feed_u_q24 >= FEED_ONE_Q24 || feed_dau_q24 == feed_dich_q24) {
        feed_u_q24 = FEED_ONE_Q24;
        feed_q24 = target_q24;
        feed_pha_q24 = (target_q24 > FEED_ONE_Q24) ? FEED_ONE_Q24 : target_q24;
        return;
    }
    /* Tìm trục chịu gia tốc kém nhất so với tốc độ đỉnh của nó. */
    uint64_t best_num = 0, best_den = 1;
    unsigned best_axis = AXES;
    uint32_t best_cap = 0, best_peak = 1;
    for (unsigned i = 0; i < AXES; i++) {
        uint32_t current = doan_chay.toc_do_tb_hz[i];
        if (dang_sinh_xung && doan_chay.la_pvt) {
            int64_t vq = truc_pvt[i].vel_q46;
            uint64_t abs_vq = (vq < 0) ? (~(uint64_t)vq + 1ULL) : (uint64_t)vq;
            uint32_t inst_hz = (uint32_t)(((abs_vq >> 14u) * 400000ULL) >> 32u);
            if (inst_hz > current) current = inst_hz;
        }
        int64_t planned = toc_do_cuoi_hz[i];
        uint32_t future = (uint32_t)(planned < 0 ? -planned : planned);
        uint32_t peak = current > future ? current : future;
        if (hd_so_doan > 0u) {
            uint8_t next_idx = hd_tail;
            uint32_t next_hz = hang_doi[next_idx].toc_do_tb_hz[i];
            if (hang_doi[next_idx].la_pvt) {
                int64_t nv0 = hang_doi[next_idx].vel_q46[i];
                uint64_t abs_nv0 = (nv0 < 0) ? (~(uint64_t)nv0 + 1ULL) : (uint64_t)nv0;
                uint32_t nv0_hz = (uint32_t)(((abs_nv0 >> 14u) * 400000ULL) >> 32u);
                if (nv0_hz > next_hz) next_hz = nv0_hz;
            }
            if (next_hz > peak) peak = next_hz;
        }
        if (!peak) continue;
        uint32_t cap = yc_tam_dung ? tam_dung_gia_toc[i] : (dang_pvt ? PVT_MAX_ACCEL_HZ_S : tam_dung_gia_toc[i]);
        if (best_axis == AXES || (uint64_t)cap * best_peak < (uint64_t)best_cap * peak) {
            best_axis = i;
            best_cap = cap;
            best_peak = peak;
        }
    }
    /* Tốc độ đổi lớn nhất của đường cong S là π/2 lần đường thẳng → hệ số 314160 / 200000. */
    const uint32_t span_q24 = (feed_dich_q24 > feed_dau_q24) ? (feed_dich_q24 - feed_dau_q24) : (feed_dau_q24 - feed_dich_q24);
    uint32_t du = FEED_ONE_Q24;
    if (best_axis != AXES && span_q24 > 0u) {
        best_num = (uint64_t)best_cap * (uint64_t)logical_ticks * (2ULL * (uint64_t)FEED_ONE_Q24);
        uint64_t scaled_den = ((314160ULL * (uint64_t)best_peak * (uint64_t)span_q24) + ((uint64_t)FEED_ONE_Q24 - 1ULL)) >> 24u;
        best_den = (scaled_den > 0ULL) ? scaled_den : 1ULL;
        if (feed_truc_chan != best_axis) {
            feed_truc_chan = best_axis;
            feed_so_du = 0ULL;
        }
        uint64_t total = best_num + feed_so_du;
        uint64_t q_du = itcm_chia_u64(total, best_den, &feed_so_du);
        du = (q_du >= (uint64_t)FEED_ONE_Q24) ? FEED_ONE_Q24 : (uint32_t)q_du;
    }
    if (FEED_ONE_Q24 - feed_u_q24 > du) {
        feed_u_q24 += du;
    } else {
        feed_u_q24 = FEED_ONE_Q24;
    }
    if (feed_u_q24 >= FEED_ONE_Q24) {
        feed_q24 = feed_dich_q24;
    } else {
        uint64_t shaped_q24 = (uint64_t)feed_duong_cong_s(feed_u_q24);
        uint32_t delta = (uint32_t)(((uint64_t)span_q24 * shaped_q24) >> 24u);
        if (feed_dich_q24 >= feed_dau_q24) {
            feed_q24 = feed_dau_q24 + delta;
        } else {
            uint32_t v = (feed_dau_q24 > delta) ? (feed_dau_q24 - delta) : 0u;
            /* chưa hết đường cong thì chưa về 0 hẳn */
            if (feed_dich_q24 == 0u && v == 0u) v = 1u;
            feed_q24 = (v < feed_dich_q24) ? feed_dich_q24 : v;
        }
    }
    feed_pha_q24 = (feed_q24 > FEED_ONE_Q24) ? FEED_ONE_Q24 : feed_q24;
    if (logical_ticks >= 32u && feed_q24 != prev_feed_snap_q24) {
        feed_noi_suy = 1u;
    }
}

/* ===========================================================================================================================
 * MỤC 15. TRẢ LỜI, ENCODER, TIM8, WATCHDOG, STATUS
 * ========================================================================================================================== */
/* Gửi ACK hoặc NACK cho khung `seq`; NACK kèm 1 byte lý do. [v461: reply] */
static void tra_loi(uint8_t kind, uint8_t seq, uint8_t ly_do) {
    uint8_t bytes[ROBOT_FRAME_MAX];
    size_t n = khung_dong_goi(kind, seq, kind == ROBOT_NACK ? &ly_do : 0, kind == ROBOT_NACK ? 1 : 0, bytes, sizeof bytes);
    if (ROBOT_UNLIKELY(tx_cho_trong() < (uint16_t)n)) {
        tx_nap_dma_co_khoa();
    }
    utx_gui(bytes, n);
}

/* Ghi / đọc số 32 bit little-endian ở địa chỉ không căn. [v461: put32, get32] */
static inline void ghi_u32(uint8_t *p, uint32_t v) { memcpy(p, &v, sizeof(v)); }

static inline uint32_t doc_u32(const uint8_t *p) {
    uint32_t v;
    memcpy(&v, p, sizeof(v));
    return v;
}

#define ENC_16BIT_MASK 0x0Du /* bit của các trục dùng timer 16 bit */

/* Đổi kiểu theo đúng mẫu bit (bù 2), không phụ thuộc cách trình biên dịch ép kiểu. [v461: u16_to_i16_wrap, u32_to_i32_wrap] */
static inline int16_t u16_sang_i16(uint16_t u) {
    int16_t s;
    memcpy(&s, &u, sizeof(s));
    return s;
}

static inline int32_t u32_sang_i32(uint32_t u) {
    int32_t s;
    memcpy(&s, &u, sizeof(s));
    return s;
}

static int32_t enc_delta[AXES]; /* vận tốc encoder đã lọc nhẹ, để dự phòng, chưa dùng */

/* Đọc 6 bộ đếm encoder và cộng dồn vào `enc_dem` (64 bit). Trục 1, 3, 4 dùng timer 16 bit nên hiệu số lấy theo 16 bit có dấu,
 * bộ đếm quay vòng vẫn đúng. Lệch quá khoảng int32 so với gốc thì bật `enc_tran` và robot bị dừng. [v461: sample_encoders] */
ROBOT_ITCM_FUNC static void enc_doc(void) {
    /* Trục 1, 3, 4 dùng timer 16 bit; trục 2, 5, 6 dùng timer 32 bit. */
    const uint32_t khoa = khoa_ngat();
    for (unsigned i = 0; i < AXES; i++) {
        uint32_t now = enc_cau_hinh[i].tim->CNT, old = enc_tho_truoc[i];
        uint32_t raw_diff = now - old;
        int32_t delta = ((ENC_16BIT_MASK >> i) & 1u) ? (int32_t)u16_sang_i16((uint16_t)raw_diff) : u32_sang_i32(raw_diff);
        enc_delta[i] = (int32_t)(((int64_t)enc_delta[i] + (int64_t)delta) >> 1);
        enc_dem[i] += (int64_t)delta;
        enc_tho_truoc[i] = now;
        int64_t rel_diff = enc_dem[i] - enc_goc[i];
        if (ROBOT_UNLIKELY(rel_diff < (-2147483647LL - 1LL) || rel_diff > 2147483647LL)) {
            enc_tran = 1;
        }
    }
    __DMB();
    mo_ngat(khoa);
}

/* Bốn khung STATUS gần nhất, xem bằng debugger. */
typedef struct {
    uint32_t uptime_ms;
    uint8_t seq;
    uint8_t flags;
    uint8_t faults;
    uint8_t count;
    uint8_t brake_alarm;
    int32_t cmd0;
    int32_t enc0;
} status_anh_t;

#define TELEM_SNAP_SLOTS 4u
static status_anh_t status_anh[TELEM_SNAP_SLOTS];
static uint8_t status_anh_ghi;
static uint8_t hd_nhieu_nhat; /* số đoạn chờ nhiều nhất từng có */

/* Chu kỳ một slot của TIM8: 5 µs khi chạy MOVE, 2,5 µs khi chạy PVT. CC1…CC4 lệch nhau 1 nhịp để gọi 4 luồng DMA còn lại.
 * [v461: tim8_load_step_frequency_guard] */
static inline void tim8_nap_chu_ky(void) {
    TIM8->PSC = 0u;
    TIM8->ARR = dang_pvt ? TIM8_PVT_SLOT_ARR : TIM8_DMA_SLOT_ARR;
    TIM8->CR2 = 0u;
    TIM8->CCR1 = 1u;
    TIM8->CCR2 = 2u;
    TIM8->CCR3 = 3u;
    TIM8->CCR4 = 4u;
}

/* Khởi tạo TIM8 làm nhịp phát xung, chưa chạy. [v461: MX_TIM8_Init] */
static void tim8_khoi_tao(void) {
    RCC->APB2ENR |= RCC_APB2ENR_TIM8EN;
    (void)RCC->APB2ENR;
    TIM8->CR1 = 0u;
    TIM8->DIER = 0u;
    dang_pvt = 0u;
    tim8_nap_chu_ky();
    TIM8->EGR = TIM_EGR_UG;
    TIM8->CNT = TIM8_DMA_SLOT_ARR;
    TIM8->SR = 0u;
}

/* Sau reset mềm, watchdog cũ có thể vẫn đang chạy: nới lên khoảng 32,7 s để việc nạp chương trình qua ST-LINK không bị
 * reset giữa chừng. Khi mới cấp điện thì các lệnh này không khởi động watchdog.
 * [v461: iwdg1_stretch_if_active_from_warm_reset] */
static inline void iwdg_noi_dai_sau_reset_am(void) {
    IWDG1->KR = 0xAAAAu;
    IWDG1->KR = 0x5555u;
    IWDG1->PR = 6u;
    IWDG1->RLR = 4095u;
    IWDG1->KR = 0xAAAAu;
}

/* Bật watchdog phần cứng IWDG_TIMEOUT_MS (2 s): vòng lặp chính treo thì chip tự khởi động lại. Không bật khi đang gắn debugger.
 * [v461: iwdg1_init] */
static inline void iwdg_khoi_tao(void) {
    iwdg_noi_dai_sau_reset_am();
#if ROBOT_ENABLE_IWDG
    if ((CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) == 0u) {
        RCC->CSR |= RCC_CSR_LSION;
        for (uint32_t lsi_wait = 0u; lsi_wait < 100000u && !(RCC->CSR & RCC_CSR_LSIRDY); lsi_wait++) {}
        IWDG1->KR = 0xCCCCu;
        IWDG1->KR = 0x5555u;
        IWDG1->PR = 6u;
        IWDG1->RLR = (uint32_t)(((uint64_t)IWDG_TIMEOUT_MS * 125ULL) / 1000ULL - 1ULL);
        for (uint32_t sr_wait = 0u; sr_wait < 100000u && ((IWDG1->SR & 7u) != 0u); sr_wait++) {}
        IWDG1->KR = 0xAAAAu;
    }
#endif
}

/* Gửi khung nếu vòng phát còn ít nhất `min_free` byte và không có khung ưu tiên đang đợi; không đủ thì trả 0 ngay, không chờ.
 * STATUS và khung 0x97 dùng hàm này nên luôn nhường ACK/NACK. [v461: uart_try_send_nonblock] */
static int tx_thu_gui(const uint8_t *data, size_t n, uint16_t min_free) {
    if (ROBOT_UNLIKELY(!data || !n || n > UART_TX_RING_MASK)) return 0;
    if (min_free < (uint16_t)n) min_free = (uint16_t)n;
    utx_day_sang_tx();
    const uint32_t khoa = khoa_ngat();
    __DMB();
    if (ROBOT_UNLIKELY(utx_con_cho() || tx_cho_trong() < min_free)) {
        tx_nap_dma();
        mo_ngat(khoa);
        return 0;
    }
    uint16_t head = tx_head;
    size_t chunk = (size_t)(UART_TX_RING_SIZE - head);
    if (chunk > n) chunk = n;
    memcpy(&tx_ring[head], data, chunk);
    head = (uint16_t)((head + chunk) & UART_TX_RING_MASK);
    if (chunk < n) {
        size_t rem2 = n - chunk;
        memcpy(&tx_ring[head], &data[chunk], rem2);
        head = (uint16_t)((head + rem2) & UART_TX_RING_MASK);
    }
    __DMB();
    tx_head = head;
    tx_nap_dma();
    mo_ngat(khoa);
    return 1;
}

/* Nội dung STATUS lần gửi trước: có thay đổi thì vòng lặp chính gửi ngay, không đợi tới chu kỳ. */
static uint8_t status_tt_truoc = 0u;
static uint8_t status_loi_truoc = 0u;
static uint8_t status_phu_truoc = 0u;
static uint8_t status_da_dong_bo = 0u;

/* Gửi khung STATUS 57 byte, trả 1 nếu đã gửi:
 *   [0..3] thời gian ms   [4] cờ (ON, HOME, encoder tràn, đang chạy, chưa nghiệm thu, thử nghiệm, tạm dừng, đang giảm tốc)
 *   [5] byte lỗi ma_loi()   [6..29] encoder 6 × i32   [30..53] xung lệnh 6 × i32
 *   [54] số đoạn chờ (5 bit, tối đa 31) + driver 1–3   [55] chế độ thử, tràn thu, driver 4–6, bỏ qua E-STOP, phanh
 *   [56] phiên bản giao thức
 * Số liệu lấy trong một vùng khóa ngắt nên encoder và xung lệnh cùng thời điểm. [v461: send_status] */
static int status_gui(void) {
    utx_day_sang_tx();
    if (ROBOT_UNLIKELY(utx_con_cho() || tx_cho_trong() < 576u)) {
        tx_nap_dma_co_khoa();
        if (utx_con_cho() || tx_cho_trong() < 576u) return 0;
    }
    uint8_t frame[68] __attribute__((aligned(4)));
    uint8_t cur_seq = status_seq;
    uint32_t now_ms = HAL_GetTick();
    frame[0] = 0xa5u;
    frame[1] = 0x5au;
    frame[2] = ROBOT_STATUS;
    frame[3] = cur_seq;
    frame[4] = 57u;
    frame[5] = 0u;
    uint8_t *payload = frame + 6;
    int64_t enc_diff_snap[AXES];
    int32_t cmd_snap[AXES];
    uint8_t cur_count, cur_moving, cur_paused, cur_pause_req, cur_homed, cur_on, cur_bench, cur_brake, cur_bypass,
        cur_driver_mask, cur_faults, cur_rx_ovf;
    const uint32_t khoa = khoa_ngat();
    enc_doc();
    for (unsigned i = 0; i < AXES; i++) {
        enc_diff_snap[i] = enc_dem[i] - enc_goc[i];
        cmd_snap[i] = vi_tri_lenh[i];
    }
    cur_count = hd_so_doan;
    cur_moving = dang_chuyen_dong;
    cur_paused = dang_tam_dung;
    cur_pause_req = yc_tam_dung;
    cur_homed = da_home;
    cur_on = on_dang_bat;
    cur_bench = bench_che_do;
    cur_brake = phanh_da_nha;
    cur_bypass = bo_qua_estop;
    cur_driver_mask = driver_dang_bat;
    cur_faults = ma_loi();
    status_alarm = cur_faults;
    cur_rx_ovf = (uint8_t)((rx_overflow != 0u) || (rx_overflow_latched != 0u));
    __DMB();
    __DSB();
    mo_ngat(khoa);
    ghi_u32(payload, now_ms);
    payload[5] = status_alarm;
    for (unsigned i = 0; i < AXES; i++) {
        int64_t difference = enc_diff_snap[i];
        int32_t diff32;
        if (ROBOT_UNLIKELY(difference < (-2147483647LL - 1LL) || difference > 2147483647LL)) {
            enc_tran = 1;
            diff32 = (difference < 0) ? (-2147483647 - 1) : 2147483647;
        } else {
            diff32 = (int32_t)difference;
        }
        ghi_u32(payload + 6 + 4u * i, (uint32_t)diff32);
        ghi_u32(payload + 30 + 4u * i, (uint32_t)cmd_snap[i]);
    }
    uint8_t cur_flags =
        (uint8_t)(((uint32_t)(cur_on != 0)) | (((uint32_t)(cur_homed != 0)) << 1u) | (((uint32_t)(enc_tran != 0)) << 2u)
                  | (((uint32_t)(cur_moving != 0)) << 3u) | ((!ROBOT_COMMISSIONED) << 4u) | (((uint32_t)(cur_bench != 0)) << 5u)
                  | (((uint32_t)(cur_paused != 0)) << 6u) | (((uint32_t)(cur_pause_req && !cur_paused)) << 7u));
    payload[4] = cur_flags;
    if (ROBOT_UNLIKELY(cur_count > hd_nhieu_nhat)) hd_nhieu_nhat = cur_count;
    uint8_t count_5b = (cur_count > 31u) ? 31u : cur_count;
    payload[54] = (uint8_t)((count_5b & 0x1Fu) | ((cur_driver_mask & 0x07u) << 5u));
    uint8_t status_aux = (uint8_t)((cur_bench & 0x03u) | (cur_rx_ovf ? 0x04u : 0u) | (cur_driver_mask & 0x38u)
                                   | (((uint32_t)(cur_brake != 0)) << 7u) | (((uint32_t)(cur_bypass != 0)) << 6u));
    payload[55] = status_aux;
    payload[56] = ROBOT_FW_VERSION;
    uint16_t crc = crc16_tinh(frame + 2, 57 + 4);
    frame[63] = (uint8_t)crc;
    frame[64] = (uint8_t)(crc >> 8);
    if (!tx_thu_gui(frame, 65u, 576u)) {
        return 0;
    }
    if (cur_rx_ovf) {
        const uint32_t khoa = khoa_ngat();
        rx_overflow_latched = 0u;
        mo_ngat(khoa);
    }
    status_seq = (uint8_t)(cur_seq + 1u);
    status_tt_truoc = cur_flags;
    status_loi_truoc = cur_faults;
    status_phu_truoc = (uint8_t)(status_aux & 0xC7u);
    status_da_dong_bo = 1u;
    /* Lưu lại 4 khung STATUS gần nhất để xem bằng debugger. */
    status_anh_t *snap = &status_anh[status_anh_ghi & (TELEM_SNAP_SLOTS - 1u)];
    snap->uptime_ms = now_ms;
    snap->seq = cur_seq;
    snap->flags = cur_flags;
    snap->faults = cur_faults;
    snap->count = cur_count;
    snap->brake_alarm = status_aux;
    snap->enc0 = (int32_t)doc_u32(payload + 6);
    snap->cmd0 = (int32_t)doc_u32(payload + 30);
    status_anh_ghi++;
    return 1;
}

/* ===========================================================================================================================
 * MỤC 16. PHÁT XUNG STEP/DIR: PVT VÀ MOVE
 * ========================================================================================================================== */
/* Chuẩn bị TIM8 và DMA1 cho một lần phát mới. Trả 0 nếu bộ phát cũ chưa dừng hẳn. [v461: tim8_dma_prepare] */
static int tim8_dma_chuan_bi(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM8EN;
    (void)RCC->AHB1ENR;
    if (TIM8->CR1 & TIM_CR1_CEN) return 0;
    for (unsigned p = 0; p < STEP_DMA_PORTS; p++)
        if (dma_luong[p]->CR & DMA_SxCR_EN) return 0;
    TIM8->CR1 = 0;
    TIM8->DIER = 0;
    tim8_nap_chu_ky();
    TIM8->EGR = TIM_EGR_UG;
    TIM8->CNT = dang_pvt ? TIM8_PVT_SLOT_ARR : TIM8_DMA_SLOT_ARR;
    TIM8->SR = 0;
    DMA1->LIFCR = 0x0f7d0f7du;
    DMA1->HIFCR = 0x0000003du;
    return 1;
}

/* Kiểm cả 5 đường TIM8 → DMA → chân STEP lúc khởi động và khi có lệnh DMA_TEST. Chỉ ghi mức thấp ra STEP nên động cơ không
 * nhúc nhích. Chỉ chạy khi robot đang tắt. Trả 1 nếu đủ 128 lần ghi trên mỗi luồng và không có cờ lỗi.
 * [v461: dma_route_test] */
static int dma_kiem_duong_truyen(void) {
    if (on_dang_bat || da_arm || dang_chuyen_dong || hd_so_doan) return 0;
    dang_pvt = 0u;
    if (!tim8_dma_chuan_bi()) return 0;
    for (unsigned i = 0; i < STEP_DMA_PORTS; i++) {
        dma_luong[i]->CR = DMA_SxCR_DIR_0 | DMA_SxCR_PSIZE_1 | DMA_SxCR_MSIZE_1 | DMA_SxCR_PL; /* ưu tiên DMA cao nhất */
        dma_luong[i]->NDTR = 128;
        dma_luong[i]->PAR = (uint32_t)&dma_cong[i]->BSRR;
        dma_luong[i]->M0AR = (uint32_t)&step_ha_sram[i];
        dma_luong[i]->FCR = 0;
        dma_mux[i]->CCR = dma_yeu_cau[i];
        dma_luong[i]->CR |= DMA_SxCR_EN;
    }
    __DSB();
    TIM8->DIER = TIM_DIER_UDE | TIM_DIER_CC1DE | TIM_DIER_CC2DE | TIM_DIER_CC3DE | TIM_DIER_CC4DE;
    uint32_t start = HAL_GetTick();
    int complete = 0;
    TIM8->CR1 = TIM_CR1_CEN;
    do {
        complete = 1;
        for (unsigned i = 0; i < STEP_DMA_PORTS; i++)
            if (dma_luong[i]->NDTR) complete = 0;
    } while (!complete && (uint32_t)(HAL_GetTick() - start) < 5u);
    TIM8->DIER = 0;
    TIM8->CR1 = 0;
    uint32_t errors = (DMA1->LISR & 0x034d034du) | (DMA1->HISR & 0x0000000du);
    dma_dung_han();
    return complete && !errors;
}

/* Ghi nhận cờ lỗi của 5 luồng DMA phát xung cho khung chẩn đoán. [v461: dma_safe_diagnostic] */
ROBOT_ITCM_FUNC static void dma_kiem_loi(void) {
    dma_so_lan_kiem++;
    uint32_t errs = (DMA1->LISR & 0x034d034du) | (DMA1->HISR & 0x0000000du);
    if (errs) {
        dma_ma_loi |= errs;
        dma_kiem_dat = 0;
    }
}

/* Chuyển nửa bảng sóng vừa tính (5 cổng × 64 hoặc 128 slot) từ DTCM sang SRAM1 cho DMA1 đọc, bằng MDMA để CPU không phải chép.
 * `wait_sync` = 1 thì đợi chép xong mới trả về (lúc bắt đầu chạy). MDMA không dùng được thì CPU tự chép.
 * [v461: mdma_kick_wave_2d_to_sram1] */
ROBOT_ITCM_NOLOOP static inline void song_gui_sang_sram1(const uint32_t src_5x128[STEP_DMA_PORTS][PVT_DMA_HALF], unsigned first,
                                                         unsigned words_per_half, uint8_t wait_sync) {
    mdma_cho_xong();
    if (ROBOT_LIKELY(mdma_song_dat && !(MDMA_Channel0->CCR & MDMA_CCR_EN))) {
        const uint32_t block_bytes = (uint32_t)words_per_half << 2u;
        const uint32_t suv_bytes = (uint32_t)(PVT_DMA_HALF - words_per_half) << 2u;
        const uint32_t duv_bytes = (uint32_t)(PVT_DMA_SLOTS - words_per_half) << 2u;
        mdma_nguon = src_5x128;
        mdma_slot = (uint16_t)first;
        mdma_so_slot = (uint16_t)words_per_half;
        __DMB();
        MDMA_Channel0->CIFCR = MDMA_CIFCR_CTEIF | MDMA_CIFCR_CCTCIF | MDMA_CIFCR_CBRTIF | MDMA_CIFCR_CBTIF | MDMA_CIFCR_CLTCIF;
        MDMA_Channel0->CTCR = MDMA_CTCR_SWRM | MDMA_CTCR_BWM | MDMA_CTCR_TRGM | MDMA_CTCR_PKE | (127UL << MDMA_CTCR_TLEN_Pos)
                              | MDMA_CTCR_SSIZE_1 | MDMA_CTCR_SINC_1 | MDMA_CTCR_SINCOS_1 | MDMA_CTCR_DSIZE | MDMA_CTCR_DINC_1
                              | MDMA_CTCR_DINCOS;
        MDMA_Channel0->CBNDTR = block_bytes | (4UL << MDMA_CBNDTR_BRC_Pos);
        MDMA_Channel0->CSAR = (uint32_t)(uintptr_t)&src_5x128[0][0];
        MDMA_Channel0->CDAR = (uint32_t)(uintptr_t)&song_dma[0][first];
        MDMA_Channel0->CBRUR = (suv_bytes << MDMA_CBRUR_SUV_Pos) | (duv_bytes << MDMA_CBRUR_DUV_Pos);
        MDMA_Channel0->CLAR = 0u;
        MDMA_Channel0->CTBR = MDMA_CTBR_SBUS;
        __DSB();
        MDMA_Channel0->CCR = MDMA_CCR_PL | MDMA_CCR_EN;
        __DSB();
        mdma_dang_chep = 1u;
        MDMA_Channel0->CCR |= MDMA_CCR_SWRQ;
        if (ROBOT_UNLIKELY(wait_sync != 0u)) {
            mdma_cho_xong();
        }
        return;
    }
    mdma_chep_bang_cpu(src_5x128, first, words_per_half);
}

/* Như trên cho nửa bộ đệm PVT. [v461: mdma_copy_wave_2d_to_sram1] */
ROBOT_ITCM_NOLOOP static inline void song_chep_sang_sram1(const uint32_t src_5x128[STEP_DMA_PORTS][PVT_DMA_HALF],
                                                          unsigned first) {
    song_gui_sang_sram1(src_5x128, first, PVT_DMA_HALF, (uint8_t)(dma_dang_chay == 0u));
}

/* Tính trước 128 slot (320 µs) xung cho nửa bộ đệm `half`, chế độ PVT. Ngắt DMA1 Stream4 gọi mỗi khi một nửa vừa phát xong.
 * Mỗi trục là một bộ sai phân tiến Q17.46 (vị trí += vận tốc += gia tốc += giật); vị trí vượt ±0,5 bước thì nợ thêm 1 xung.
 * Xung nợ được trả theo ba kiểu, chọn theo tốc độ và có trễ 4 % để không nhảy qua lại:
 *   kieu_xung 0: cao 2 slot, nghỉ 2 slot (≤ 100 kHz)   1: cao 2, nghỉ 1 (≤ 133 kHz)   2: cao 1, nghỉ 1 (≤ 200 kHz)
 * Đổi chiều: ghi DIR trước, chờ 2 slot (5 µs) rồi mới có sườn STEP. Slot cuối của đoạn bù cho đủ đúng `can_phat` xung.
 * Hai đường tính: đường nhanh khi feed = 100 % (nhảy 8, 4, 2 slot nếu chắc chắn không có xung), và đường từng slot khi đang đổi
 * feed, sang đoạn mới hoặc trả nốt xung nợ. Đồ án thêm phần đầu hàm: lấy xung bù LQR/LQG từ `bu_hop_thu`.
 * [v461: dma_fill_half_pvt, đồ án sửa] */
ROBOT_ITCM_NOLOOP static void nap_nua_dem_pvt(unsigned half) {
    uint32_t cycle_start = DWT->CYCCNT;
    mdma_cho_xong();
#if ROBOT_CTRL_ALLOW_APPLY
    /* Lấy xung bù của bộ LQR/LQG cộng vào xung nợ; phần phát bên dưới tự giữ khoảng cách xung và thời gian đổi chiều. */
    if (dang_sinh_xung) {
        for (unsigned i = 0u; i < AXES; i++) {
            const uint32_t khoa = khoa_ngat();
            const int32_t take = bu_hop_thu[i];
            bu_hop_thu[i] = 0;
            if (take != 0) {
                truc_pvt[i].xung_no += take;
                bu_da_phat[i] += take;
            }
            mo_ngat(khoa);
        }
    }
#endif
    unsigned first = half * PVT_DMA_HALF;
    const uint32_t *const rst_p = step_ha_dtcm;
    const uint8_t *const port_p = step_cong_dtcm;
    const uint32_t *const xor_p = step_bsrr_dtcm;
    const uint32_t *const dir_p = dir_bit_dtcm;
    const uint32_t rst0 = rst_p[0], rst1 = rst_p[1], rst2 = rst_p[2], rst3 = rst_p[3], rst4 = rst_p[4];
    if (ROBOT_UNLIKELY(!song_nghi_san_sang)) {
        itcm_dien_u32(song_nghi[0], rst0, PVT_DMA_HALF);
        itcm_dien_u32(song_nghi[1], rst1, PVT_DMA_HALF);
        itcm_dien_u32(song_nghi[2], rst2, PVT_DMA_HALF);
        itcm_dien_u32(song_nghi[3], rst3, PVT_DMA_HALF);
        itcm_dien_u32(song_nghi[4], rst4, PVT_DMA_HALF);
        song_nghi_san_sang = 1u;
    }
    itcm_xoa(nua_delta[half], sizeof nua_delta[half]);
    itcm_xoa(slot_delta[half], sizeof slot_delta[half]);
    nua_co_xung[half] = 0u;
    /* Chỉ tính các trục còn việc: có chuyển động, còn xung nợ, hoặc còn thời gian giữ / nghỉ / chờ DIR. */
    uint8_t active_mask = 0u;
    for (unsigned i = 0u; i < AXES; i++) {
        const truc_pvt_t *ax = &truc_pvt[i];
        if ((dang_sinh_xung && pvt_slot_con > 0u
             && (doan_chay.dp[i] != 0 || ax->vel_q46 != 0 || ax->acc_q46 != 0 || ax->jrk_q46 != 0 || ax->da_phat != ax->can_phat
                 || ax->pos_q46 != 0))
            || ax->xung_no != 0 || ax->giu_muc_cao != 0u || ax->nghi != 0u || ax->cho_dir != 0u) {
            active_mask |= (uint8_t)(1u << i);
        }
    }
    const uint8_t can_step = (uint8_t)(da_arm && on_dang_bat && (!ROBOT_COMMISSIONED || phanh_da_nha) && !dma_loi);
    /* Không có gì để phát: chép bảng sóng nghỉ có sẵn. */
    if (ROBOT_UNLIKELY(active_mask == 0u && !dang_sinh_xung
                       && (!can_step || hd_so_doan == 0u || !hang_doi[hd_tail].la_pvt || feed_q24 == 0u))) {
        if (hd_so_doan == 0u) feed_don_q24 = 0u;
        song_chep_sang_sram1(song_nghi, first);
        __DMB();
        __DSB();
        uint32_t cycles_idle = DWT->CYCCNT - cycle_start;
        if (dma_dang_chay && cycles_idle > nap_chu_ky_max) nap_chu_ky_max = cycles_idle;
        return;
    }
    /* Đang đổi feed thì nội suy feed từng slot, không nhảy bậc giữa hai nửa bộ đệm. */
    const uint8_t do_subslot_ramp = (uint8_t)(feed_noi_suy != 0u && feed_q24 != feed_truoc_q24);
    const int64_t subslot_df_q24 = do_subslot_ramp ? ((int64_t)feed_q24 - (int64_t)feed_truoc_q24) : 0;
    const uint32_t subslot_base_q24 = feed_truoc_q24;
    feed_noi_suy = 0u;

    itcm_dien_u32(song_tam[0], rst0, PVT_DMA_HALF);
    itcm_dien_u32(song_tam[1], rst1, PVT_DMA_HALF);
    itcm_dien_u32(song_tam[2], rst2, PVT_DMA_HALF);
    itcm_dien_u32(song_tam[3], rst3, PVT_DMA_HALF);
    itcm_dien_u32(song_tam[4], rst4, PVT_DMA_HALF);

    unsigned k = 0u;
    while (k < PVT_DMA_HALF) {
        /* Đường nhanh: feed đúng 100 % và đang ở giữa đoạn, tính liền một khúc cho từng trục. */
        if (ROBOT_LIKELY(can_step && !do_subslot_ramp && feed_q24 == FEED_ONE_Q24
                         && (doan_chay.feed_max_q24 == 0u || FEED_ONE_Q24 <= doan_chay.feed_max_q24) && feed_don_q24 == 0u
                         && dang_sinh_xung && pvt_slot_con > 1u)) {
            const unsigned rem_half = PVT_DMA_HALF - k;
            const unsigned seg_body = (unsigned)(pvt_slot_con - 1u);
            const unsigned chunk_len = (seg_body < rem_half) ? seg_body : rem_half;
            const unsigned k_end = k + chunk_len;
            uint32_t *const wave_dir = song_tam[3];
            uint16_t *const pack_p = slot_delta[half];
            for (uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
                const unsigned i = (unsigned)__builtin_ctz(m);
                truc_pvt_t *const ax = &truc_pvt[i];
                uint32_t *const wave_p = song_tam[port_p[i]];
                const uint32_t xor_i = xor_p[i];
                const uint32_t dbit_i = dir_p[i];
                const uint32_t pack_shift = 2u * i;
                int64_t pos = ax->pos_q46;
                int64_t vel = ax->vel_q46;
                int64_t acc = ax->acc_q46;
                const int64_t jrk = ax->jrk_q46;
                const int32_t pend_init = ax->xung_no;
                int32_t pend = pend_init;
                int32_t delta_i = 0;
                uint8_t hold = ax->giu_muc_cao;
                uint8_t cool = ax->nghi;
                uint8_t guard = ax->cho_dir;
                uint8_t sm = ax->kieu_xung;
                int8_t cdir = ax->chieu;
                const uint64_t uvel = (vel < 0) ? (0ULL - (uint64_t)vel) : (uint64_t)vel;
                const uint64_t uacc = (acc < 0) ? (0ULL - (uint64_t)acc) : (uint64_t)acc;
                const uint64_t ujrk = (jrk < 0) ? (0ULL - (uint64_t)jrk) : (uint64_t)jrk;
                /* Chặn trên của |vận tốc| trong khúc này, để biết nhảy 8 hoặc 4 slot có chắc chắn không sinh xung. */
                const uint64_t vmax_q46 = uvel + (uacc << 7u) + (ujrk << 13u);
                const uint8_t sub_96k = (uint8_t)(sm == 0u && vmax_q46 <= (uint64_t)PVT_HYST_100K_DOWN);
                const uint64_t half_m1 = (uint64_t)(PVT_Q46_HALF - 1LL);
                const int64_t lim8 = ((vmax_q46 << 3u) < half_m1) ? (int64_t)(half_m1 - (vmax_q46 << 3u)) : 0LL;
                const int64_t lim4 = ((vmax_q46 << 2u) < half_m1) ? (int64_t)(half_m1 - (vmax_q46 << 2u)) : 0LL;

                for (unsigned s = k; s < k_end;) {
                    if ((hold | guard) == 0u && pend == 0) {
                        if (cool == 0u) {
                            if (lim8 > 0LL && (s + 8u) <= k_end && (uint64_t)(pos + lim8) <= ((uint64_t)lim8 << 1u)) {
                                const uint64_t up = (uint64_t)pos, uv = (uint64_t)vel, ua = (uint64_t)acc, uj = (uint64_t)jrk;
                                const uint64_t ua28 = (ua << 5u) - (ua << 2u);
                                const uint64_t uj28 = (uj << 5u) - (uj << 2u);
                                pos = (int64_t)(up + (uv << 3u) + ua28 + (uj28 << 1u));
                                vel = (int64_t)(uv + (ua << 3u) + uj28);
                                acc = (int64_t)(ua + (uj << 3u));
                                s += 8u;
                                continue;
                            }
                            if (lim4 > 0LL && (s + 4u) <= k_end && (uint64_t)(pos + lim4) <= ((uint64_t)lim4 << 1u)) {
                                const uint64_t up = (uint64_t)pos, uv = (uint64_t)vel, ua = (uint64_t)acc, uj = (uint64_t)jrk;
                                const uint64_t ua6 = (ua << 2u) + (ua << 1u);
                                const uint64_t uj6 = (uj << 2u) + (uj << 1u);
                                pos = (int64_t)(up + (uv << 2u) + ua6 + (uj << 2u));
                                vel = (int64_t)(uv + (ua << 2u) + uj6);
                                acc = (int64_t)(ua + (uj << 2u));
                                s += 4u;
                                continue;
                            }
                        } else if (cool == 2u && lim4 > 0LL && (s + 2u) <= k_end
                                   && (uint64_t)(pos + lim4) <= ((uint64_t)lim4 << 1u)) {
                            const uint64_t up = (uint64_t)pos, uv = (uint64_t)vel, ua = (uint64_t)acc, uj = (uint64_t)jrk;
                            pos = (int64_t)(up + (uv << 1u) + ua);
                            vel = (int64_t)(uv + (ua << 1u) + uj);
                            acc = (int64_t)(ua + (uj << 1u));
                            cool = 0u;
                            s += 2u;
                            continue;
                        }
                    }
                    uint8_t blocked = 0u;
                    uint8_t had_guard = 0u;
                    if (hold > 0u) {
                        wave_p[s] ^= xor_i;
                        hold--;
                        blocked = 1u;
                    } else if (cool > 0u) {
                        cool--;
                        blocked = 1u;
                    }
                    if (guard > 0u) {
                        guard--;
                        had_guard = 1u;
                    }
                    pos += vel;
                    vel += acc;
                    acc += jrk;
                    if (ROBOT_UNLIKELY(pos >= PVT_Q46_HALF)) {
                        pos -= PVT_Q46_ONE;
                        pend += 1;
                    } else if (ROBOT_UNLIKELY(pos <= -PVT_Q46_HALF)) {
                        pos += PVT_Q46_ONE;
                        pend -= 1;
                    }
                    if (!blocked && pend != 0) {
                        const int8_t want_dir = (pend > 0) ? 1 : -1;
                        const uint32_t dir_neg = (uint32_t)(want_dir < 0);
                        /* Đổi chiều: ghi DIR trước, chờ 2 slot. */
                        if (cdir != want_dir) {
                            wave_dir[s] |= dbit_i << (dir_neg << 4u);
                            cdir = want_dir;
                            guard = 2u;
                            sm = 0u;
                        } else if (!had_guard) {
                            const uint32_t abs_pending = dir_neg ? (uint32_t)(-(int64_t)pend) : (uint32_t)pend;
                            wave_p[s] ^= xor_i;
                            if (ROBOT_LIKELY(sub_96k && abs_pending <= 2u)) {
                                hold = 1u;
                                cool = 2u;
                            } else {
                                /* Chọn kiểu xung theo tốc độ; ngưỡng lên và xuống lệch nhau 4 %. */
                                const int64_t raw_abs_vel = (vel < 0) ? -vel : vel;
                                const int64_t abs_vel_q46 = raw_abs_vel & ~(int64_t)0xFFLL;
                                if (abs_vel_q46 > PVT_HYST_133K_UP || (abs_pending > 1u && abs_vel_q46 > PVT_HYST_133K_DOWN)
                                    || abs_pending > 2u) {
                                    sm = 2u;
                                } else if (sm == 2u) {
                                    if (abs_vel_q46 <= PVT_HYST_100K_DOWN && abs_pending <= 1u)
                                        sm = 0u;
                                    else if (abs_vel_q46 <= PVT_HYST_133K_DOWN)
                                        sm = 1u;
                                } else if (sm == 1u) {
                                    if (abs_vel_q46 <= PVT_HYST_100K_DOWN && abs_pending <= 1u) sm = 0u;
                                } else {
                                    if (abs_vel_q46 > PVT_HYST_100K_UP
                                        || (abs_pending > 1u && abs_vel_q46 > PVT_HYST_100K_DOWN))
                                        sm = 1u;
                                }
                                if (sm == 0u) {
                                    hold = 1u;
                                    cool = 2u;
                                } else if (sm == 1u) {
                                    hold = 1u;
                                    cool = (MIN_STEP_GAP - 1u);
                                } else {
                                    hold = 0u;
                                    cool = (MIN_STEP_GAP - 1u);
                                }
                            }
                            pend -= want_dir;
                            delta_i += want_dir;
                            pack_p[s] = (uint16_t)(pack_p[s] | ((1u + dir_neg) << pack_shift));
                        }
                    }
                    s++;
                }
                ax->pos_q46 = pos;
                ax->vel_q46 = vel;
                ax->acc_q46 = acc;
                ax->da_phat += (pend + delta_i - pend_init);
                ax->xung_no = pend;
                ax->giu_muc_cao = hold;
                ax->nghi = cool;
                ax->cho_dir = guard;
                ax->kieu_xung = sm;
                if (ax->chieu != cdir) {
                    ax->chieu = cdir;
                    dda_chieu[i] = cdir;
                }
                vi_tri_nap[i] += delta_i;
                nua_delta[half][i] += delta_i;
            }
            pvt_slot_con -= chunk_len;
            nua_co_xung[half] = (uint16_t)(nua_co_xung[half] + chunk_len);
            k = k_end;
            continue;
        }
        if (ROBOT_UNLIKELY(!dang_sinh_xung && (!can_step || hd_so_doan == 0u || !hang_doi[hd_tail].la_pvt || feed_q24 == 0u))) {
            uint8_t still_draining = 0u;
            for (uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
                const truc_pvt_t *ax = &truc_pvt[(unsigned)__builtin_ctz(m)];
                if (ax->xung_no != 0 || ax->giu_muc_cao != 0u || ax->nghi != 0u || ax->cho_dir != 0u) {
                    still_draining = 1u;
                    break;
                }
            }
            if (!still_draining) {
                if (hd_so_doan == 0u) feed_don_q24 = 0u;
                break;
            }
        }
        /* Đường từng slot: đang đổi feed, sang đoạn mới, hoặc trả nốt xung nợ. */
        uint32_t words[STEP_DMA_PORTS];
        words[0] = rst0;
        words[1] = rst1;
        words[2] = rst2;
        words[3] = rst3;
        words[4] = rst4;
        uint8_t slot_busy = 0u;
        uint32_t held_mask = 0u, cool_mask = 0u, guard_mask = 0u;
        uint32_t slot_delta_pack = 0u;

        for (uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
            unsigned i = (unsigned)__builtin_ctz(m);
            const uint32_t bit = 1u << i;
            truc_pvt_t *ax = &truc_pvt[i];
            if (ax->giu_muc_cao > 0u) {
                words[port_p[i]] ^= xor_p[i];
                ax->giu_muc_cao--;
                held_mask |= bit;
                slot_busy = 1u;
            } else if (ax->nghi > 0u) {
                ax->nghi--;
                cool_mask |= bit;
                slot_busy = 1u;
            }
            if (ax->cho_dir > 0u) {
                ax->cho_dir--;
                guard_mask |= bit;
                slot_busy = 1u;
            }
        }

        if (__builtin_expect(can_step, 1)) {
            for (uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
                unsigned i = (unsigned)__builtin_ctz(m);
                if (truc_pvt[i].xung_no != 0) {
                    slot_busy = 1u;
                    break;
                }
            }
            uint32_t eff_feed_q24 = ROBOT_UNLIKELY(do_subslot_ramp)
                                        ? (uint32_t)((int64_t)subslot_base_q24 + ((subslot_df_q24 * (int64_t)(k + 1u)) >> 7u))
                                        : feed_q24;
            if (dang_sinh_xung && doan_chay.feed_max_q24 > 0u && eff_feed_q24 > doan_chay.feed_max_q24) {
                eff_feed_q24 = doan_chay.feed_max_q24;
            } else if (!dang_sinh_xung && hd_so_doan > 0u && hang_doi[hd_tail].la_pvt && hang_doi[hd_tail].feed_max_q24 > 0u
                       && eff_feed_q24 > hang_doi[hd_tail].feed_max_q24) {
                eff_feed_q24 = hang_doi[hd_tail].feed_max_q24;
            }
            if (ROBOT_LIKELY(!do_subslot_ramp && eff_feed_q24 == FEED_ONE_Q24 && feed_don_q24 == 0u && dang_sinh_xung
                             && pvt_slot_con > 1u)) {
                slot_busy = 1u;
                for (uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
                    unsigned i = (unsigned)__builtin_ctz(m);
                    truc_pvt_t *ax = &truc_pvt[i];
                    int64_t pos = ax->pos_q46 + ax->vel_q46;
                    ax->vel_q46 += ax->acc_q46;
                    ax->acc_q46 += ax->jrk_q46;
                    if (ROBOT_UNLIKELY(pos >= PVT_Q46_HALF)) {
                        pos -= PVT_Q46_ONE;
                        ax->xung_no += 1;
                        ax->da_phat += 1;
                    } else if (ROBOT_UNLIKELY(pos <= -PVT_Q46_HALF)) {
                        pos += PVT_Q46_ONE;
                        ax->xung_no -= 1;
                        ax->da_phat -= 1;
                    }
                    ax->pos_q46 = pos;
                }
                pvt_slot_con--;
            } else {
                /* Feed 50 %: hai slot thật mới tiến một slot quỹ đạo; feed 150 %: có slot thật tiến hai slot quỹ đạo. */
                feed_don_q24 += eff_feed_q24;
                while (__builtin_expect(feed_don_q24 >= FEED_ONE_Q24, 1)) {
                    feed_don_q24 -= FEED_ONE_Q24;
                    if (!dang_sinh_xung && hd_so_doan > 0u && hang_doi[hd_tail].la_pvt) {
                        /* Sang đoạn kế tiếp. Còn xung nợ ngược chiều với đoạn mới thì phải trả hết trước. */
                        uint8_t pvt_rev_conflict = 0u;
                        for (unsigned i = 0u; i < AXES; i++) {
                            int32_t pend = truc_pvt[i].xung_no;
                            int32_t ndp = hang_doi[hd_tail].dp[i];
                            if ((pend > 0 && ndp < 0) || (pend < 0 && ndp > 0)) {
                                pvt_rev_conflict = 1u;
                                break;
                            }
                        }
                        if (pvt_rev_conflict) {
                            feed_don_q24 = 0u;
                            break;
                        }
                        itcm_chep_u32(&doan_chay, (const void *)&hang_doi[hd_tail], sizeof(doan_chay));
                        __DMB();
                        hd_tail = (uint8_t)((hd_tail + 1u) & (QUEUE_CAP - 1u));
                        hd_so_doan--;
                        if (doan_chay.feed_max_q24 > 0u && feed_q24 > doan_chay.feed_max_q24) {
                            feed_q24 = doan_chay.feed_max_q24;
                            eff_feed_q24 = doan_chay.feed_max_q24;
                            if (feed_don_q24 >= FEED_ONE_Q24) feed_don_q24 = FEED_ONE_Q24 - 1u;
                        }
                        if (ROBOT_LIKELY(doan_chay.so_slot > 0u)) {
                            pvt_slot_con = doan_chay.so_slot;
                            dang_sinh_xung = 1u;
                            uint8_t new_mask = 0u;
                            for (unsigned i = 0u; i < AXES; i++) {
                                int32_t dp_i = doan_chay.dp[i];
                                dda_so_xung[i] = (uint32_t)(dp_i < 0 ? -(int64_t)dp_i : (int64_t)dp_i);
                                truc_pvt_t *ax = &truc_pvt[i];
                                ax->pos_q46 = 0;
                                ax->vel_q46 = doan_chay.vel_q46[i];
                                ax->acc_q46 = doan_chay.acc_q46[i];
                                ax->jrk_q46 = doan_chay.jrk_q46[i];
                                ax->da_phat = 0;
                                ax->can_phat = dp_i;
                                if (ax->xung_no != 0 || dp_i != 0 || ax->vel_q46 != 0 || ax->acc_q46 != 0 || ax->jrk_q46 != 0
                                    || ax->giu_muc_cao != 0u || ax->nghi != 0u || ax->cho_dir != 0u) {
                                    new_mask |= (uint8_t)(1u << i);
                                }
                            }
                            active_mask = new_mask;
                        }
                    }
                    if (dang_sinh_xung && pvt_slot_con > 0u) {
                        slot_busy = 1u;
                        uint8_t is_last_slot = (pvt_slot_con == 1u) ? 1u : 0u;
                        for (uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
                            unsigned i = (unsigned)__builtin_ctz(m);
                            truc_pvt_t *ax = &truc_pvt[i];
                            ax->pos_q46 += ax->vel_q46;
                            ax->vel_q46 += ax->acc_q46;
                            ax->acc_q46 += ax->jrk_q46;
                            if (ax->pos_q46 >= PVT_Q46_HALF) {
                                while (ax->pos_q46 >= PVT_Q46_HALF) {
                                    ax->pos_q46 -= PVT_Q46_ONE;
                                    ax->xung_no += 1;
                                    ax->da_phat += 1;
                                }
                            } else if (ax->pos_q46 <= -PVT_Q46_HALF) {
                                while (ax->pos_q46 <= -PVT_Q46_HALF) {
                                    ax->pos_q46 += PVT_Q46_ONE;
                                    ax->xung_no -= 1;
                                    ax->da_phat -= 1;
                                }
                            }
                            /* Slot cuối: bù cho đủ đúng số xung của đoạn. */
                            if (is_last_slot) {
                                int32_t diff = ax->can_phat - ax->da_phat;
                                if (diff != 0) {
                                    ax->xung_no += diff;
                                    ax->da_phat += diff;
                                }
                                ax->pos_q46 = 0;
                            }
                        }
                        pvt_slot_con--;
                        if (pvt_slot_con == 0u) dang_sinh_xung = 0u;
                    } else {
                        feed_don_q24 = 0u;
                        break;
                    }
                }
            }
            /* Phát xung cho các trục đang nợ và không bận giữ hoặc nghỉ. */
            const uint32_t emit_mask = (uint32_t)active_mask & ~(held_mask | cool_mask);
            for (uint32_t m = emit_mask; m != 0u; m &= (m - 1u)) {
                unsigned i = (unsigned)__builtin_ctz(m);
                truc_pvt_t *ax = &truc_pvt[i];
                if (ax->giu_muc_cao == 0u && ax->nghi == 0u && ax->xung_no != 0) {
                    slot_busy = 1u;
                    int8_t want_dir = (ax->xung_no > 0) ? 1 : -1;
                    uint32_t dir_neg = (uint32_t)(want_dir < 0);
                    if (ax->chieu != want_dir) {
                        words[3] |= dir_p[i] << (dir_neg << 4u);
                        ax->chieu = want_dir;
                        dda_chieu[i] = want_dir;
                        ax->cho_dir = 2u;
                        ax->kieu_xung = 0u;
                    } else if (!(guard_mask & (1u << i)) && ax->cho_dir == 0u) {
                        uint32_t abs_pending = dir_neg ? (uint32_t)(-(int64_t)ax->xung_no) : (uint32_t)ax->xung_no;
                        int64_t raw_abs_vel_q46 = (ax->vel_q46 < 0) ? -ax->vel_q46 : ax->vel_q46;
                        int64_t abs_vel_q46 = (int64_t)(((uint64_t)(raw_abs_vel_q46 >> 8u) * (uint64_t)eff_feed_q24) >> 16u);
                        words[port_p[i]] ^= xor_p[i];
                        uint8_t sm = ax->kieu_xung;
                        if (abs_vel_q46 > PVT_HYST_133K_UP || (abs_pending > 1u && abs_vel_q46 > PVT_HYST_133K_DOWN)
                            || abs_pending > 2u) {
                            sm = 2u;
                        } else if (sm == 2u) {
                            if (abs_vel_q46 <= PVT_HYST_100K_DOWN && abs_pending <= 1u)
                                sm = 0u;
                            else if (abs_vel_q46 <= PVT_HYST_133K_DOWN)
                                sm = 1u;
                        } else if (sm == 1u) {
                            if (abs_vel_q46 <= PVT_HYST_100K_DOWN && abs_pending <= 1u) sm = 0u;
                        } else {
                            if (abs_vel_q46 > PVT_HYST_100K_UP || (abs_pending > 1u && abs_vel_q46 > PVT_HYST_100K_DOWN))
                                sm = 1u;
                        }
                        ax->kieu_xung = sm;
                        if (sm == 0u) {
                            ax->giu_muc_cao = 1u;
                            ax->nghi = 2u;
                        } else if (sm == 1u) {
                            ax->giu_muc_cao = 1u;
                            ax->nghi = (MIN_STEP_GAP - 1u);
                        } else {
                            ax->giu_muc_cao = 0u;
                            ax->nghi = (MIN_STEP_GAP - 1u);
                        }
                        ax->xung_no -= want_dir;
                        vi_tri_nap[i] += want_dir;
                        nua_delta[half][i] += want_dir;
                        slot_delta_pack |= ((1u + dir_neg) << (2u * i));
                    }
                }
            }
        }
        slot_delta[half][k] = (uint16_t)slot_delta_pack;
        if (slot_busy) nua_co_xung[half]++;
        song_tam[0][k] = words[0];
        song_tam[1][k] = words[1];
        song_tam[2][k] = words[2];
        song_tam[3][k] = words[3];
        song_tam[4][k] = words[4];
        k++;
    }
    song_chep_sang_sram1(song_tam, first);
    __DMB();
    /* Đợi ghi xong xuống SRAM1; vùng này không cache nên không cần dọn cache. */
    __DSB();
    uint32_t cycles = DWT->CYCCNT - cycle_start;
    if (dma_dang_chay && cycles > nap_chu_ky_max) nap_chu_ky_max = cycles;
}

/* Như trên cho chế độ MOVE: 64 slot 5 µs (320 µs), mỗi tick 10 µs gồm slot chẵn phát sườn lên và slot lẻ hạ STEP.
 * Chia xung bằng DDA: mỗi tick cộng số xung của trục vào bộ tích lũy, tràn quá số tick của đoạn thì phát 1 xung,
 * nên 6 trục luôn tới đích cùng lúc. Chế độ PVT thì chuyển sang nap_nua_dem_pvt(). [v461: dma_fill_half] */
ROBOT_ITCM_FUNC static void nap_nua_dem(unsigned half) {
    if (dang_pvt) {
        nap_nua_dem_pvt(half);
        return;
    }
    uint32_t cycle_start = DWT->CYCCNT;
    mdma_cho_xong();
    unsigned first = half * STEP_DMA_HALF;
    const uint32_t *const rst_p = step_ha_dtcm;
    const uint8_t *const port_p = step_cong_dtcm;
    const uint32_t *const xor_p = step_bsrr_dtcm;
    const uint32_t *const dir_p = dir_bit_dtcm;
    const uint32_t rst0 = rst_p[0], rst1 = rst_p[1], rst2 = rst_p[2], rst3 = rst_p[3], rst4 = rst_p[4];
    if (ROBOT_UNLIKELY(!song_nghi_san_sang)) {
        itcm_dien_u32(song_nghi[0], rst0, PVT_DMA_HALF);
        itcm_dien_u32(song_nghi[1], rst1, PVT_DMA_HALF);
        itcm_dien_u32(song_nghi[2], rst2, PVT_DMA_HALF);
        itcm_dien_u32(song_nghi[3], rst3, PVT_DMA_HALF);
        itcm_dien_u32(song_nghi[4], rst4, PVT_DMA_HALF);
        song_nghi_san_sang = 1u;
    }
    itcm_xoa(nua_delta[half], sizeof nua_delta[half]);
    itcm_xoa(slot_delta[half], sizeof slot_delta[half]);
    nua_co_xung[half] = 0;
    const uint8_t can_step_m = (uint8_t)(da_arm && on_dang_bat && (!ROBOT_COMMISSIONED || phanh_da_nha) && !dma_loi);
    if (ROBOT_UNLIKELY(
            !dang_sinh_xung && !move_pha && (!can_step_m || hd_so_doan == 0u || feed_q24 == 0u)
            && (move_xung_no[0] | move_xung_no[1] | move_xung_no[2] | move_xung_no[3] | move_xung_no[4] | move_xung_no[5])
                   == 0)) {
        if (hd_so_doan == 0u) feed_don_q24 = 0u;
        move_tick_co_xung = 0u;
        song_gui_sang_sram1(song_nghi, first, STEP_DMA_HALF, (uint8_t)(dma_dang_chay == 0u));
        __DMB();
        __DSB();
        uint32_t cyc_idle_m = DWT->CYCCNT - cycle_start;
        if (dma_dang_chay && cyc_idle_m > nap_chu_ky_max) nap_chu_ky_max = cyc_idle_m;
        return;
    }
    itcm_dien_u32(song_tam[0], rst0, STEP_DMA_HALF);
    itcm_dien_u32(song_tam[1], rst1, STEP_DMA_HALF);
    itcm_dien_u32(song_tam[2], rst2, STEP_DMA_HALF);
    itcm_dien_u32(song_tam[3], rst3, STEP_DMA_HALF);
    itcm_dien_u32(song_tam[4], rst4, STEP_DMA_HALF);
    for (unsigned k = 0; k < STEP_DMA_HALF;) {
        /* Đường nhanh: đang ở giữa đoạn và feed đúng 100 %, tính liền một khúc cho từng trục. */
        if (ROBOT_LIKELY(!move_pha && can_step_m && feed_q24 == FEED_ONE_Q24
                         && (doan_chay.feed_max_q24 == 0u || FEED_ONE_Q24 <= doan_chay.feed_max_q24) && feed_don_q24 == 0u
                         && dang_sinh_xung && doan_chay.so_tick > (uint32_t)move_tick_da_qua)) {
            const unsigned rem_ticks_half = (STEP_DMA_HALF - k) >> 1u;
            const unsigned seg_rem_ticks = (unsigned)(doan_chay.so_tick - (uint32_t)move_tick_da_qua);
            const unsigned chunk_ticks = (seg_rem_ticks < rem_ticks_half) ? seg_rem_ticks : rem_ticks_half;
            if (ROBOT_LIKELY(chunk_ticks > 0u)) {
                const unsigned k_end = k + (chunk_ticks << 1u);
                const uint32_t ticks = doan_chay.so_tick;
                uint32_t *const wave_dir = song_tam[3];
                uint16_t *const pack_p = slot_delta[half];
                for (unsigned i = 0u; i < AXES; i++) {
                    const uint32_t mag = dda_so_xung[i];
                    int32_t pend = (int32_t)move_xung_no[i];
                    if (mag == 0u && pend == 0) continue;
                    uint32_t acc = dda_tich_luy[i];
                    const int32_t pdir = (int32_t)dda_chieu[i];
                    uint32_t *const wave_p = song_tam[port_p[i]];
                    const uint32_t xor_i = xor_p[i];
                    const uint32_t dbit_i = dir_p[i];
                    const uint32_t pack_shift = 2u * i;
                    /* Nhảy 4 tick một lần khi chắc chắn bộ tích lũy chưa tràn. */
                    const uint32_t mag4 = (mag > 0u && mag <= (ticks >> 2u)) ? (mag << 2u) : 0u;
                    const uint32_t lim4_mv = (mag4 > 0u && ticks > mag4) ? (ticks - mag4) : 0u;
                    int32_t delta_i = 0;
                    for (unsigned s_idx = k; s_idx < k_end;) {
                        if (pend == 0 && lim4_mv != 0u && (s_idx + 8u) <= k_end && acc < lim4_mv) {
                            acc += mag4;
                            s_idx += 8u;
                            continue;
                        }
                        uint32_t acc_next = acc + mag;
                        acc_next |= (uint32_t)(-(acc_next < acc));
                        if (acc_next >= ticks) {
                            acc_next -= ticks;
                            pend += pdir;
                        }
                        acc = acc_next;
                        if (pend != 0) {
                            const int32_t dir = (pend > 0) ? 1 : -1;
                            const uint32_t dir_neg = (uint32_t)(dir < 0);
                            wave_dir[s_idx] |= dbit_i << (dir_neg << 4u);
                            wave_p[s_idx] ^= xor_i;
                            pend -= dir;
                            delta_i += dir;
                            pack_p[s_idx] = (uint16_t)(pack_p[s_idx] | ((1u + dir_neg) << pack_shift));
                        }
                        s_idx += 2u;
                    }
                    dda_tich_luy[i] = acc;
                    move_xung_no[i] = (int16_t)pend;
                    vi_tri_nap[i] += delta_i;
                    nua_delta[half][i] += delta_i;
                }
                move_tick_da_qua = (uint16_t)(move_tick_da_qua + chunk_ticks);
                if (move_tick_da_qua >= doan_chay.so_tick) dang_sinh_xung = 0u;
                move_tick_co_xung = 1u;
                nua_co_xung[half] = (uint16_t)(nua_co_xung[half] + (chunk_ticks << 1u));
                k = k_end;
                continue;
            }
        }
        if (ROBOT_UNLIKELY(
                !move_pha && !dang_sinh_xung && (!can_step_m || hd_so_doan == 0u || feed_q24 == 0u)
                && (move_xung_no[0] | move_xung_no[1] | move_xung_no[2] | move_xung_no[3] | move_xung_no[4] | move_xung_no[5])
                       == 0)) {
            if (hd_so_doan == 0u) feed_don_q24 = 0u;
            move_tick_co_xung = 0u;
            break;
        }
        uint32_t words[STEP_DMA_PORTS];
        words[0] = rst0;
        words[1] = rst1;
        words[2] = rst2;
        words[3] = rst3;
        words[4] = rst4;
        if (!move_pha) move_tick_co_xung = 0;
        if (__builtin_expect(!move_pha && da_arm && on_dang_bat && (!ROBOT_COMMISSIONED || phanh_da_nha) && !dma_loi, 1)) {
            /* Slot chẵn: tiến một tick theo feed, rồi nâng STEP của các trục có xung. */
            uint32_t eff_feed_q24 = feed_q24;
            if (dang_sinh_xung && doan_chay.feed_max_q24 > 0u && eff_feed_q24 > doan_chay.feed_max_q24) {
                eff_feed_q24 = doan_chay.feed_max_q24;
            } else if (!dang_sinh_xung && hd_so_doan > 0u && hang_doi[hd_tail].feed_max_q24 > 0u
                       && eff_feed_q24 > hang_doi[hd_tail].feed_max_q24) {
                eff_feed_q24 = hang_doi[hd_tail].feed_max_q24;
            }
            uint8_t dir_setup_guard = 0u;
            feed_don_q24 += eff_feed_q24;
            while (__builtin_expect(feed_don_q24 >= FEED_ONE_Q24, 1)) {
                feed_don_q24 -= FEED_ONE_Q24;
                if (!dang_sinh_xung && hd_so_doan) {
                    uint8_t pt_pend_busy = 0u;
                    for (unsigned i = 0u; i < AXES; i++) {
                        if (move_xung_no[i] != 0) {
                            pt_pend_busy = 1u;
                            break;
                        }
                    }
                    if (pt_pend_busy) {
                        feed_don_q24 = 0u;
                        break;
                    }
                    /* Lấy đoạn kế tiếp khi đã phát hết xung của đoạn trước. */
                    const uint32_t prev_ticks = doan_chay.so_tick;
                    itcm_chep_u32(&doan_chay, (const void *)&hang_doi[hd_tail], sizeof(doan_chay));
                    __DMB();
                    hd_tail = (uint8_t)((hd_tail + 1u) & (QUEUE_CAP - 1u));
                    hd_so_doan--;
                    if (doan_chay.feed_max_q24 > 0u && feed_q24 > doan_chay.feed_max_q24) {
                        feed_q24 = doan_chay.feed_max_q24;
                        eff_feed_q24 = doan_chay.feed_max_q24;
                        if (feed_don_q24 >= FEED_ONE_Q24) feed_don_q24 = FEED_ONE_Q24 - 1u;
                    }
                    if (ROBOT_LIKELY(doan_chay.so_tick > 0u)) {
                        move_tick_co_xung = 1;
                        uint8_t dir_changed = 0u;
                        for (unsigned i = 0; i < AXES; i++) {
                            int64_t virtual_pos = (int64_t)vi_tri_nap[i] + (int64_t)move_xung_no[i];
                            int64_t d = (int64_t)doan_chay.dich[i] - virtual_pos;
                            if (d != 0) {
                                uint32_t neg = (uint32_t)(d < 0);
                                int8_t new_dir = neg ? -1 : 1;
                                uint8_t same_dir = (uint8_t)(new_dir == dda_chieu[i] && prev_ticks > 0u);
                                if (new_dir != dda_chieu[i]) dir_changed = 1u;
                                dda_chieu[i] = new_dir;
                                dda_so_xung[i] = (uint32_t)(neg ? -d : d);
                                /* Cùng chiều: quy đổi bộ tích lũy sang độ dài đoạn mới để khoảng cách xung không bị nhảy. */
                                if (same_dir) {
                                    uint32_t sc = (uint32_t)itcm_chia_u64(
                                        (uint64_t)dda_tich_luy[i] * (uint64_t)doan_chay.so_tick + (uint64_t)(prev_ticks >> 1u),
                                        (uint64_t)prev_ticks, NULL);
                                    dda_tich_luy[i] = (sc < doan_chay.so_tick) ? sc : (doan_chay.so_tick - 1u);
                                } else {
                                    dda_tich_luy[i] = doan_chay.so_tick / 2u;
                                }
                            } else {
                                dda_so_xung[i] = 0u;
                                if (prev_ticks > 0u && dda_chieu[i] != 0) {
                                    uint32_t sc = (uint32_t)itcm_chia_u64(
                                        (uint64_t)dda_tich_luy[i] * (uint64_t)doan_chay.so_tick + (uint64_t)(prev_ticks >> 1u),
                                        (uint64_t)prev_ticks, NULL);
                                    dda_tich_luy[i] = (sc < doan_chay.so_tick) ? sc : (doan_chay.so_tick - 1u);
                                } else {
                                    dda_tich_luy[i] = doan_chay.so_tick / 2u;
                                }
                            }
                            uint32_t dir_neg = (uint32_t)(dda_chieu[i] < 0);
                            words[3] |= dir_p[i] << (dir_neg << 4u);
                        }
                        __DMB(); /* DIR phải ra trước sườn STEP đầu tiên */
                        move_tick_da_qua = 0;
                        dang_sinh_xung = 1;
                        if (ROBOT_LIKELY(!dir_changed)) {
                            const uint32_t ticks = doan_chay.so_tick;
                            move_tick_da_qua = 1u;
                            for (unsigned i = 0; i < AXES; i++) {
                                uint32_t acc = dda_tich_luy[i] + dda_so_xung[i];
                                acc |= (uint32_t)(-(acc < dda_tich_luy[i]));
                                if (acc >= ticks) {
                                    acc -= ticks;
                                    move_xung_no[i] = (int16_t)(move_xung_no[i] + dda_chieu[i]);
                                }
                                dda_tich_luy[i] = acc;
                            }
                            if (move_tick_da_qua >= ticks) dang_sinh_xung = 0;
                        } else {
                            /* Có trục đổi chiều: tick này chỉ xuất DIR, xung bắt đầu từ tick sau. */
                            dir_setup_guard = 1u;
                            if (feed_don_q24 >= FEED_ONE_Q24) feed_don_q24 = FEED_ONE_Q24 - 1u;
                            break;
                        }
                    }
                } else if (dang_sinh_xung) {
                    const uint32_t ticks = doan_chay.so_tick;
                    if (ROBOT_UNLIKELY(!ticks)) {
                        dang_sinh_xung = 0;
                    } else {
                        move_tick_co_xung = 1;
                        move_tick_da_qua++;
                        for (unsigned i = 0; i < AXES; i++) {
                            uint32_t acc = dda_tich_luy[i] + dda_so_xung[i];
                            acc |= (uint32_t)(-(acc < dda_tich_luy[i]));
                            if (acc >= ticks) {
                                acc -= ticks;
                                move_xung_no[i] = (int16_t)(move_xung_no[i] + dda_chieu[i]);
                            }
                            dda_tich_luy[i] = acc;
                        }
                        if (move_tick_da_qua >= ticks) dang_sinh_xung = 0;
                    }
                } else {
                    feed_don_q24 = 0u;
                    break;
                }
            }
            if (!dir_setup_guard) {
                int32_t *const half_d = nua_delta[half];
                uint32_t slot_pack = 0u;
                for (unsigned i = 0; i < AXES; i++) {
                    if (move_xung_no[i] != 0) {
                        move_tick_co_xung = 1;
                        int8_t dir = (move_xung_no[i] > 0) ? 1 : -1;
                        uint32_t dir_neg = (uint32_t)(dir < 0);
                        words[3] |= dir_p[i] << (dir_neg << 4u);
                        words[port_p[i]] ^= xor_p[i];
                        move_xung_no[i] = (int16_t)(move_xung_no[i] - dir);
                        vi_tri_nap[i] += dir;
                        half_d[i] += dir;
                        slot_pack |= ((1u + dir_neg) << (2u * i));
                    }
                }
                slot_delta[half][k] = (uint16_t)slot_pack;
            }
        }
        if (move_tick_co_xung) nua_co_xung[half]++;
        song_tam[0][k] = words[0];
        song_tam[1][k] = words[1];
        song_tam[2][k] = words[2];
        song_tam[3][k] = words[3];
        song_tam[4][k] = words[4];
        move_pha ^= 1u;
        k++;
    }
    song_gui_sang_sram1(song_tam, first, STEP_DMA_HALF, (uint8_t)(dma_dang_chay == 0u));
    __DMB();
    /* Đợi ghi xong xuống SRAM1; vùng này không cache nên không cần dọn cache. */
    __DSB();
    uint32_t cycles = DWT->CYCCNT - cycle_start;
    if (dma_dang_chay && cycles > nap_chu_ky_max) nap_chu_ky_max = cycles;
}

/* Bắt đầu phát nếu đang nghỉ: chọn chế độ theo đoạn đầu hàng đợi, đặt lại hệ số tốc độ, tính sẵn cả hai nửa bộ đệm,
 * cài 5 luồng DMA1 (một luồng cho mỗi cổng A–E) rồi cho TIM8 chạy. Trả 0 nếu phần cứng chưa sẵn sàng. Gọi trong vùng khóa ngắt.
 * [v461: dma_start] */
static int dma_bat_dau(void) {
    if (dma_dang_chay) return 1;
    uint8_t next_pvt = (hd_so_doan > 0u && hang_doi[hd_tail].la_pvt) ? 1u : 0u;
    dang_pvt = next_pvt;
    dma_so_slot = next_pvt ? PVT_DMA_SLOTS : STEP_DMA_SLOTS;
    dma_nua_slot = next_pvt ? PVT_DMA_HALF : STEP_DMA_HALF;
    if (!tim8_dma_chuan_bi()) {
        dang_pvt = 0u;
        dma_so_slot = STEP_DMA_SLOTS;
        dma_nua_slot = STEP_DMA_HALF;
        return 0;
    }
    const uint32_t tim_scale = (SystemCoreClock + 137500000u) / 275000000u;
    ngat_dma_chuan = (TIM8->ARR + 1u) * (uint32_t)dma_nua_slot * (tim_scale ? tim_scale : 2u);
#if BENCH_LOOPBACK_SELF_TEST
    ngat_dma_lan_truoc = 0u;
#endif
    dma_loi = 0;
    move_pha = 0;
    move_tick_co_xung = 0;
    dang_sinh_xung = 0;
    dma_nua_dang_phat = 0;
    pvt_slot_con = 0u;
    memset(truc_pvt, 0, sizeof truc_pvt);
    itcm_xoa(move_xung_no, sizeof move_xung_no);
    yc_tam_dung = dang_tam_dung = 0;
    /* Bắt đầu ở mức feed người dùng đặt, không vượt mức đoạn đầu cho phép. */
    uint32_t init_feed = feed_dat_q24;
    if (init_feed < FEED_MIN_Q24) init_feed = FEED_MIN_Q24;
    if (init_feed > FEED_MAX_Q24) init_feed = FEED_MAX_Q24;
    if (hd_so_doan > 0u && hang_doi[hd_tail].feed_max_q24 > 0u && init_feed > hang_doi[hd_tail].feed_max_q24) {
        init_feed = hang_doi[hd_tail].feed_max_q24;
    }
    FEED_DAT_LAI(init_feed);
    dma_canh_tick = 0;
    dma_dung_yen_ms = 0;
    dma_ndtr_truoc = dma_so_slot;
    for (unsigned i = 0; i < AXES; i++) vi_tri_nap[i] = vi_tri_lenh[i];
    /* Tính sẵn cả hai nửa trước khi cho TIM8 chạy. */
    nap_nua_dem(0);
    nap_nua_dem(1);
    for (unsigned p = 0; p < STEP_DMA_PORTS; p++) {
        dma_luong[p]->CR = DMA_SxCR_DIR_0 | DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_PSIZE_1 | DMA_SxCR_MSIZE_1
                           | DMA_SxCR_PL; /* ưu tiên cao nhất cho cả 5 luồng */
        if (p == 4) dma_luong[p]->CR |= DMA_SxCR_HTIE | DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE;
        dma_luong[p]->NDTR = dma_so_slot;
        dma_luong[p]->PAR = bench_che_do == 1u ? (uint32_t)&bench_dich[p] : (uint32_t)&dma_cong[p]->BSRR;
        dma_luong[p]->M0AR = (uint32_t)song_dma[p];
        dma_luong[p]->FCR = 0u;
        dma_mux[p]->CCR = dma_yeu_cau[p];
        dma_luong[p]->CR |= DMA_SxCR_EN;
    }
    NVIC_ClearPendingIRQ(DMA1_Stream4_IRQn);
    NVIC_SetPriority(DMA1_Stream4_IRQn, 0);
    NVIC_EnableIRQ(DMA1_Stream4_IRQn);
    __DSB();
    TIM8->DIER = TIM_DIER_UDE | TIM_DIER_CC1DE | TIM_DIER_CC2DE | TIM_DIER_CC3DE | TIM_DIER_CC4DE;
    dma_dang_chay = 1;
    dang_chuyen_dong = 1;
    TIM8->CR1 = TIM_CR1_CEN;
    return 1;
}

/* Ngắt phát xung, ưu tiên cao nhất, chạy mỗi 320 µs khi DMA phát xong một nửa bộ đệm:
 * kiểm cờ lỗi (có lỗi → dừng ngay) → cộng số xung nửa vừa phát vào `vi_tri_lenh` → cập nhật feed → tính nửa bộ đệm kế tiếp.
 * Phát hết và không còn đoạn chờ thì tắt bộ phát; PAUSE xong giảm tốc thì giữ nguyên trạng thái để RESUME chạy tiếp. [v461] */
ROBOT_ITCM_FUNC void DMA1_Stream4_IRQHandler(void) {
    const uint32_t dma1_enter_cyc = DWT->CYCCNT;
#if BENCH_LOOPBACK_SELF_TEST
    uint32_t irq_cyc = dma1_enter_cyc;
    if (ngat_dma_lan_truoc != 0) {
        uint32_t d_cyc = irq_cyc - ngat_dma_lan_truoc;
        if (d_cyc < ngat_dma_min) ngat_dma_min = d_cyc;
        if (d_cyc > ngat_dma_max) ngat_dma_max = d_cyc;
        uint32_t nominal_cyc = ngat_dma_chuan;
        uint32_t diff = (d_cyc > nominal_cyc) ? (d_cyc - nominal_cyc) : (nominal_cyc - d_cyc);
        ngat_dma_lech_ns = (uint32_t)itcm_chia_u64((uint64_t)diff * 1000ULL, (uint64_t)cpu_mhz, NULL);
        if (ROBOT_UNLIKELY(diff > ngat_dma_lech_max)) ngat_dma_lech_dat = 0;
        ngat_dma_so_lan++;
    }
    ngat_dma_lan_truoc = irq_cyc;
#endif
    /* Cờ nửa đầu / hết vòng cho biết nửa nào vừa phát xong; cả hai cùng bật nghĩa là ngắt đến trễ một nửa bộ đệm = lỗi. */
    uint32_t flags = DMA1->HISR;
    unsigned half = (flags & DMA_HISR_HTIF4) ? 0u : 1u;
    if ((DMA1->LISR & 0x030c030cu) || (flags & 0x0000000cu)
        || (flags & (DMA_HISR_HTIF4 | DMA_HISR_TCIF4)) == (DMA_HISR_HTIF4 | DMA_HISR_TCIF4)) {
        dma_loi = 1;
        dung_ngay();
        dma1_chu_ky_chen += (DWT->CYCCNT - dma1_enter_cyc);
        return;
    }
    if (!(flags & (DMA_HISR_HTIF4 | DMA_HISR_TCIF4))) {
        dma1_chu_ky_chen += (DWT->CYCCNT - dma1_enter_cyc);
        return;
    }
    dma_kiem_loi();
    DMA1->HIFCR = flags & 0x3du;
    /* Nửa vừa phát đã ra chân: cộng vào vị trí lệnh. */
    for (unsigned i = 0; i < AXES; i++) vi_tri_lenh[i] += nua_delta[half][i];
    dma_nua_dang_phat = (uint8_t)(half ^ 1u);
    feed_cap_nhat(32u);
    nap_nua_dem(half);
    int pending = nua_co_xung[0] || nua_co_xung[1];
    /* PAUSE đã giảm hết tốc độ: tắt nhịp, giữ nguyên phần đường còn lại để RESUME. */
    if (yc_tam_dung && !feed_q24 && !pending) {
        TIM8->CR1 = 0;
        dang_tam_dung = 1;
        dang_chuyen_dong = 0;
        if (!dang_sinh_xung && !hd_so_doan) itcm_xoa(toc_do_cuoi_hz, sizeof toc_do_cuoi_hz);
        dma_canh_tick = 0;
        dma_dung_yen_ms = 0;
        dma1_chu_ky_chen += (DWT->CYCCNT - dma1_enter_cyc);
        return;
    }
    /* Phát hết và không còn đoạn chờ: kết thúc lần chạy. */
    if (!dang_sinh_xung && !hd_so_doan && !pending) {
        if (yc_tam_dung) {
            TIM8->CR1 = 0;
            dang_tam_dung = 1;
            yc_tam_dung = 0;
            feed_q24 = 0;
            feed_pha_q24 = 0;
            feed_don_q24 = 0;
            dang_chuyen_dong = 0;
            itcm_xoa(toc_do_cuoi_hz, sizeof toc_do_cuoi_hz);
            dma_canh_tick = 0;
            dma_dung_yen_ms = 0;
            dma1_chu_ky_chen += (DWT->CYCCNT - dma1_enter_cyc);
            return;
        }
        dot_het_doan_ms = (uint32_t)uwTick;
        if (dot_so_lan_can != UINT32_MAX) dot_so_lan_can++;
        yc_tam_dung = dang_tam_dung = 0;
        feed_q24 = feed_dat_q24;
        feed_pha_q24 = (feed_dat_q24 > FEED_ONE_Q24) ? FEED_ONE_Q24 : feed_dat_q24;
        feed_don_q24 = 0u;
        feed_dau_q24 = feed_dat_q24;
        feed_dich_q24 = feed_dat_q24;
        feed_u_q24 = FEED_ONE_Q24;
        feed_truc_chan = AXES;
        feed_so_du = 0ULL;
        itcm_xoa(move_xung_no, sizeof move_xung_no);
        dma_dung_han();
        dang_chuyen_dong = 0;
        itcm_xoa(toc_do_cuoi_hz, sizeof toc_do_cuoi_hz);
    }
    dma1_chu_ky_chen += (DWT->CYCCNT - dma1_enter_cyc);
}

/* Lúc khởi động cho bộ phát chạy một chu kỳ rỗng (chỉ ghi mức thấp) để chắc chắn ngắt DMA hoạt động và tự tắt.
 * [v461: dma_engine_test] */
static int dma_chay_thu(void) {
    if (on_dang_bat || da_arm || dang_chuyen_dong || hd_so_doan) return 0;
    if (!dma_bat_dau()) return 0;
    uint32_t begin = HAL_GetTick();
    while (dma_dang_chay && (uint32_t)(HAL_GetTick() - begin) < 5u) {}
    int pass = !dma_dang_chay && !dma_loi;
    if (dma_dang_chay) dma_dung_han();
    return pass;
}

/* ===========================================================================================================================
 * MỤC 17. NHẬN ĐOẠN PVT VÀO HÀNG ĐỢI
 * ========================================================================================================================== */
/* Đổi đoạn PVT thường (Δp, v0, v1, thời gian) thành đoạn sẵn sàng phát. Kiểm thời gian 2–60 ms, tốc độ trung bình, tốc độ hai
 * đầu và đỉnh tốc độ của từng trục; tính luôn mức feed cao nhất mà đoạn này cho phép. Trả 0 hoặc mã NACK.
 * [v461: pvt_prepare_segment_axes] */
static uint8_t pvt_chuan_bi_doan(uint32_t dt_slots, const int32_t dp_in[AXES], const int16_t v0_in[AXES],
                                 const int16_t v1_in[AXES], uint8_t seq, doan_t *out_seg, int32_t out_end_rate[AXES]) {
    if (ROBOT_UNLIKELY(dt_slots < PVT_DT_SLOTS_MIN || dt_slots > PVT_DT_SLOTS_MAX)) return NACK_SAI_THOI_GIAN;
    const int32_t max_v_raw = (int32_t)((double)PVT_MAX_STEP_HZ * PVT_VEL_SCALE + 0.5);
    doan_t s = {0};
    s.so_slot = dt_slots;
    s.feed_max_q24 = FEED_MAX_Q24;
    s.so_tick = (uint16_t)((dt_slots + 2u) / 4u);
    s.seq = seq;
    s.la_pvt = 1u;
    for (unsigned i = 0u; i < AXES; i++) {
        const int32_t dp_i = dp_in[i];
        const int16_t v0_i = v0_in[i];
        const int16_t v1_i = v1_in[i];
        if (dp_i == 0 && v0_i == 0 && v1_i == 0) {
            s.dp[i] = 0;
            s.vel_q46[i] = 0;
            s.acc_q46[i] = 0;
            s.jrk_q46[i] = 0;
            out_end_rate[i] = 0;
            continue;
        }
        const uint64_t abs_dp = (dp_i < 0) ? (uint64_t)(-(int64_t)dp_i) : (uint64_t)dp_i;
        if (ROBOT_UNLIKELY((abs_dp * 400000ULL) > ((uint64_t)PVT_MAX_STEP_HZ * (uint64_t)dt_slots) || v0_i > max_v_raw
                           || v0_i < -max_v_raw || v1_i > max_v_raw || v1_i < -max_v_raw
                           || !pvt_dinh_toc_do_dat(dp_i, v0_i, v1_i, dt_slots, PVT_PEAK_STEP_HZ))) {
            return NACK_QUA_TOC_DO;
        }
        const double peak_hz = pvt_dinh_toc_do_hz(dp_i, v0_i, v1_i, dt_slots);
        if (peak_hz > 1.0) {
            const double axis_cap_hz = (i < 3u) ? (double)PVT_MAX_STEP_HZ : (double)PVT_WRIST_MAX_STEP_HZ;
            double safe_f = (axis_cap_hz * (double)FEED_ONE_Q24) / peak_hz;
            uint32_t axis_safe_q24;
            if (safe_f >= (double)FEED_MAX_Q24)
                axis_safe_q24 = FEED_MAX_Q24;
            else if (safe_f <= (double)FEED_MIN_Q24)
                axis_safe_q24 = FEED_MIN_Q24;
            else {
                axis_safe_q24 = (uint32_t)safe_f;
                if (axis_safe_q24 > FEED_MIN_Q24) axis_safe_q24 -= 1u;
            }
            if (axis_safe_q24 < s.feed_max_q24) s.feed_max_q24 = axis_safe_q24;
        }
        s.dp[i] = dp_i;
        s.toc_do_tb_hz[i] = (uint32_t)itcm_chia_u64(abs_dp * 400000ULL, dt_slots, NULL);
        pvt_tinh_he_so_q46(dp_i, v0_i, v1_i, dt_slots, &s.vel_q46[i], &s.acc_q46[i], &s.jrk_q46[i]);
        out_end_rate[i] = ((int32_t)v1_i * 25 + (v1_i >= 0 ? 2 : -2)) / 4;
    }
    *out_seg = s;
    return 0u;
}

/* Như trên cho khung 0x2A: máy tính đã tính sẵn hệ số Q17.46, STM32 chỉ dùng số nguyên để kiểm lại chứ không tin ngay:
 * tổng sau N slot phải bằng Δp (sai ≤ N đơn vị cuối), |v| tại 9 điểm trong đoạn không vượt giới hạn trục,
 * |a| ≤ 0,25 bước/slot², tốc độ cuối khớp v1 khai trong khung. Sai một điều kiện là trả NACK 5.
 * [v461: pvt_prepare_q46_segment] */
ROBOT_ITCM_NOLOOP static uint8_t pvt_chuan_bi_doan_q46(const uint8_t *p, uint8_t seq, doan_t *out_seg,
                                                       int32_t out_end_rate[AXES]) {
    /* Bố cục 124 byte: [0] số slot u16  [2] feed tối đa u16 (phần nghìn)  [4] Δp 6 × i16  [16] v1 6 × i16
     * [28] vận tốc phần thấp 6 × u32  [52] phần cao 6 × i16  [64] gia tốc phần thấp 6 × u32  [88] phần cao 6 × i16
     * [100] giật 6 × i32 */
    const uint32_t dt_slots = (uint32_t)(U16_LE(p, 0));
    if (ROBOT_UNLIKELY(dt_slots < PVT_DT_SLOTS_MIN || dt_slots > PVT_DT_SLOTS_MAX)) return NACK_SAI_THOI_GIAN;
    uint32_t safe_pm = (uint32_t)(U16_LE(p, 2));
    if (safe_pm < FEED_MIN_PERMILLE)
        safe_pm = FEED_MIN_PERMILLE;
    else if (safe_pm > FEED_MAX_PERMILLE)
        safe_pm = FEED_MAX_PERMILLE;
    uint32_t safe_q24 = (safe_pm * 2097152u + 62u) / 125u; /* 2^24/1000 = 2097152/125, chia vừa 32 bit */
    if (safe_q24 < FEED_MIN_Q24)
        safe_q24 = FEED_MIN_Q24;
    else if (safe_q24 > FEED_MAX_Q24)
        safe_q24 = FEED_MAX_Q24;

    doan_t s;
    itcm_xoa(&s, sizeof(s));
    s.so_slot = dt_slots;
    s.so_tick = (uint16_t)((dt_slots + 2u) >> 2u);
    s.seq = seq;
    s.la_pvt = 1u;

    const uint64_t n_u64 = (uint64_t)dt_slots;
    const uint64_t m1 = (uint64_t)(dt_slots - 1u);
    const uint64_t c2_sig = (n_u64 * m1) >> 1u;
    uint32_t m0s = dt_slots, m1s = dt_slots - 1u, m2s = dt_slots - 2u;
    if ((m0s & 1u) == 0u)
        m0s >>= 1u;
    else
        m1s >>= 1u;
    if ((m0s % 3u) == 0u)
        m0s /= 3u;
    else if ((m1s % 3u) == 0u)
        m1s /= 3u;
    else
        m2s /= 3u;
    const uint64_t c3_sig = ((uint64_t)m0s * (uint64_t)m1s) * (uint64_t)m2s;

    for (unsigned i = 0u; i < AXES; i++) {
        const int16_t dp16 = u16_sang_i16(U16_LE(p, 4u + 2u * i));
        const int32_t dp_i = (int32_t)dp16;
        const int16_t v1_i = u16_sang_i16(U16_LE(p, 16u + 2u * i));
        const uint32_t vel_lo = doc_u32(p + 28u + 4u * i);
        const int16_t vel_hi = u16_sang_i16(U16_LE(p, 52u + 2u * i));
        const uint32_t acc_lo = doc_u32(p + 64u + 4u * i);
        const int16_t acc_hi = u16_sang_i16(U16_LE(p, 88u + 2u * i));
        const int32_t jrk32 = (int32_t)doc_u32(p + 100u + 4u * i);

        const int64_t vel_q46 = (int64_t)((uint64_t)vel_lo | ((uint64_t)(uint32_t)(int32_t)vel_hi << 32u));
        const int64_t acc_q46 = (int64_t)((uint64_t)acc_lo | ((uint64_t)(uint32_t)(int32_t)acc_hi << 32u));
        const int64_t jrk_q46 = (int64_t)jrk32;

        if (dp_i == 0 && v1_i == 0 && vel_q46 == 0 && acc_q46 == 0 && jrk_q46 == 0) {
            out_end_rate[i] = 0;
            continue;
        }
        const uint32_t axis_cap_hz = (i < 3u) ? PVT_MAX_STEP_HZ : PVT_WRIST_MAX_STEP_HZ;
        const int16_t max_v_axis_raw = (i < 3u) ? 32160 : 8040;
        const uint64_t max_vq46_axis =
            (i < 3u) ? (((uint64_t)PVT_Q46_ONE * 201ULL) / 400ULL) : (((uint64_t)PVT_Q46_ONE * 202ULL) / 1600ULL);
        const uint64_t abs_dp = (dp_i < 0) ? (uint64_t)(-(int64_t)dp_i) : (uint64_t)dp_i;
        const uint64_t abs_acc = (acc_q46 < 0) ? (~(uint64_t)acc_q46 + 1ULL) : (uint64_t)acc_q46;

        /* Tổng sau N slot phải bằng Δp·2^46, sai tối đa N đơn vị cuối. */
        const int64_t sig_err = (int64_t)(n_u64 * (uint64_t)vel_q46 + c2_sig * (uint64_t)acc_q46 + c3_sig * (uint64_t)jrk_q46
                                          - ((uint64_t)(int64_t)dp_i << 46u));
        const uint64_t abs_sig_err = (sig_err < 0) ? (~(uint64_t)sig_err + 1ULL) : (uint64_t)sig_err;

        if (ROBOT_UNLIKELY((abs_dp * 400000ULL) > ((uint64_t)axis_cap_hz * (uint64_t)dt_slots) || v1_i > max_v_axis_raw
                           || v1_i < -max_v_axis_raw || abs_acc > (1ULL << 44u) || abs_sig_err > n_u64)) {
            return NACK_QUA_TOC_DO;
        }
        /* Kiểm |v| tại 9 điểm chia đều đoạn. */
        uint64_t max_abs_v = 0ULL;
        int64_t vk_end = 0;
        for (unsigned oct = 0u; oct <= 8u; oct++) {
            const uint64_t ks = (oct == 8u) ? m1 : (((uint64_t)dt_slots * (uint64_t)oct) >> 3u);
            const uint64_t c2k = (ks * (ks >= 1u ? (ks - 1u) : 0ULL)) >> 1u;
            const int64_t vk = (int64_t)((uint64_t)vel_q46 + ks * (uint64_t)acc_q46 + c2k * (uint64_t)jrk_q46);
            const uint64_t avk = (vk < 0) ? (~(uint64_t)vk + 1ULL) : (uint64_t)vk;
            if (ROBOT_UNLIKELY(avk > max_vq46_axis)) return NACK_QUA_TOC_DO;
            if (oct == 8u) vk_end = vk;
            if (avk > max_abs_v) max_abs_v = avk;
        }
        /* Tốc độ cuối tính từ hệ số phải khớp v1 khai trong khung, sai tối đa 2 đơn vị (12,5 xung/s). */
        const int64_t end_step_corr = (int64_t)((uint64_t)acc_q46 + m1 * (uint64_t)jrk_q46) >> 1;
        const int64_t v1_est_q46 = vk_end + end_step_corr;
        const int64_t v1_err_scaled = 125LL * v1_est_q46 - ((int64_t)v1_i << 37u);
        const uint64_t abs_v1_err = (v1_err_scaled < 0) ? (~(uint64_t)v1_err_scaled + 1ULL) : (uint64_t)v1_err_scaled;
        if (ROBOT_UNLIKELY(abs_v1_err > (250ULL << 37u))) return NACK_QUA_TOC_DO;

        const uint64_t cap_q32 =
            (i < 3u) ? (1ULL << 31u) : (1ULL << 29u); /* giới hạn trục dạng Q32: 200k/400k = 0,5; 50k/400k = 0,125 */
        const uint64_t pk_q32 = max_abs_v >> 14u;
        /* Đoạn này không chịu nổi feed đang khai: chia đôi 10 lần để tìm mức cao nhất còn trong giới hạn. */
        if (safe_q24 > FEED_ONE_Q24
            && ((abs_dp * 400000ULL * (uint64_t)safe_q24)
                    > ((uint64_t)axis_cap_hz * (uint64_t)dt_slots * (uint64_t)FEED_ONE_Q24)
                || (pk_q32 * (uint64_t)safe_q24) > (cap_q32 * (uint64_t)FEED_ONE_Q24))) {
            uint32_t lo = FEED_ONE_Q24, hi = safe_q24;
            for (unsigned b = 0u; b < 10u; b++) {
                const uint32_t mid = (lo + hi) >> 1u;
                if ((abs_dp * 400000ULL * (uint64_t)mid)
                        <= ((uint64_t)axis_cap_hz * (uint64_t)dt_slots * (uint64_t)FEED_ONE_Q24)
                    && (pk_q32 * (uint64_t)mid) <= (cap_q32 * (uint64_t)FEED_ONE_Q24)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            safe_q24 = lo;
        }

        const uint32_t adp32 = (uint32_t)abs_dp;
        if (adp32 <= 10737u) {
            s.toc_do_tb_hz[i] = (adp32 * 400000u) / dt_slots;
        } else {
            const uint32_t n50 = adp32 * 50000u;
            s.toc_do_tb_hz[i] = (n50 / dt_slots) * 8u + ((n50 % dt_slots) * 8u) / dt_slots;
        }
        s.dp[i] = dp_i;
        s.vel_q46[i] = vel_q46;
        s.acc_q46[i] = acc_q46;
        s.jrk_q46[i] = jrk_q46;
        out_end_rate[i] = ((int32_t)v1_i * 25 + (v1_i >= 0 ? 2 : -2)) / 4;
    }
    s.feed_max_q24 = safe_q24;
    itcm_chep_u32(out_seg, &s, sizeof(s));
    return 0u;
}

/* Đưa 1–3 đoạn PVT vào hàng đợi trong một vùng khóa ngắt: nhận hết hoặc không nhận đoạn nào.
 * Kiểm lại ARM, phanh, chế độ, chỗ trống và driver của trục có chuyển động; tính đích cộng dồn; robot đang nghỉ thì phát luôn.
 * Hàng đợi từng đầy thì phải vơi còn 60 đoạn mới nhận tiếp. Trả 0 hoặc mã NACK. [v461: pvt_enqueue_prepared_batch] */
static uint8_t pvt_xep_hang(doan_t *segs, uint8_t n_segs, const int32_t final_rate[AXES]) {
    uint8_t ly_do = 0u;
    const uint32_t khoa = khoa_ngat();
    const uint32_t phanh_ok = PHANH_NHA_THAT();
    /* Từng đầy: đợi còn 60 đoạn mới nhận tiếp. */
    if (ROBOT_UNLIKELY(hd_chot_day && hd_so_doan <= (QUEUE_CAP - 4u))) {
        hd_chot_day = 0u;
    }
    if (ROBOT_UNLIKELY(
            !da_arm || !duoc_phep_chay() || !phanh_da_nha || !phanh_ok
            || ((hd_so_doan > 0u || dma_dang_chay || dang_sinh_xung || dang_chuyen_dong || dang_tam_dung) && !dang_pvt))) {
        ly_do = NACK_SAI_TRANG_THAI;
    } else if (ROBOT_UNLIKELY(((uint32_t)hd_so_doan + (uint32_t)n_segs) > QUEUE_CAP || hd_chot_day)) {
        hd_chot_day = 1u;
        ly_do = NACK_HANG_DOI_DAY;
    } else {
        /* Đích của đoạn mới cộng tiếp từ đích của đoạn cuối trong hàng, hoặc từ vị trí hiện tại. */
        const doan_t *prev = hd_so_doan ? &hang_doi[(hd_head + QUEUE_CAP - 1u) & (QUEUE_CAP - 1u)]
                                        : ((dang_chuyen_dong || (dang_tam_dung && dang_sinh_xung)) ? &doan_chay : 0);
        int64_t running_base[AXES];
        for (unsigned i = 0u; i < AXES; i++) {
            running_base[i] = prev ? (int64_t)prev->dich[i] : (int64_t)vi_tri_lenh[i];
        }
        for (uint8_t k = 0u; k < n_segs && !ly_do; k++) {
            for (unsigned i = 0u; i < AXES; i++) {
                if (ROBOT_UNLIKELY((segs[k].dp[i] || segs[k].vel_q46[i] || segs[k].acc_q46[i] || segs[k].jrk_q46[i])
                                   && !(driver_dang_bat & (1u << i)))) {
                    ly_do = NACK_SAI_TRANG_THAI;
                    break;
                }
                const int64_t tgt = running_base[i] + (int64_t)segs[k].dp[i];
                if (ROBOT_UNLIKELY(tgt < (-2147483647LL - 1LL) || tgt > 2147483647LL)) {
                    ly_do = NACK_QUA_TOC_DO;
                    break;
                }
                segs[k].dich[i] = (int32_t)tgt;
                running_base[i] = tgt;
            }
        }
        if (ROBOT_LIKELY(!ly_do)) {
            const uint8_t old_head = hd_head;
            for (uint8_t k = 0u; k < n_segs; k++) {
                hang_doi[(old_head + k) & (QUEUE_CAP - 1u)] = segs[k];
            }
            __DMB();
            __DSB();
            hd_head = (uint8_t)((old_head + n_segs) & (QUEUE_CAP - 1u));
            hd_so_doan = (uint8_t)(hd_so_doan + n_segs);
            /* Robot đang nghỉ thì bắt đầu phát; không được thì trả lại hàng đợi như cũ. */
            if (ROBOT_UNLIKELY(!dma_bat_dau())) {
                hd_head = old_head;
                hd_so_doan = (uint8_t)(hd_so_doan - n_segs);
                ly_do = NACK_LOI_DMA;
            }
        }
        if (ROBOT_LIKELY(!ly_do)) {
            /* Đoạn đầu tiên của một lần chạy mới: đặt lại số liệu. */
            if (dot_so_lan_can || dot_so_doan == 0u) {
                dot_chay++;
                dot_bat_dau_ms = HAL_GetTick();
                dot_het_doan_ms = 0u;
                dot_so_doan = 0u;
                dot_so_lan_can = 0u;
                nap_chu_ky_max = 0u;
                giam_sat_chu_ky_max = 0u;
            }
            dot_so_doan += (uint32_t)n_segs;
            memcpy(toc_do_cuoi_hz, final_rate, sizeof toc_do_cuoi_hz);
        }
    }
    mo_ngat(khoa);
    return ly_do;
}

/* ===========================================================================================================================
 * MỤC 18. XỬ LÝ LỆNH TỪ MÁY TÍNH
 * ========================================================================================================================== */
static void chan_doan_gui(void);

/* Kiểm số thứ tự khung chuyển động khi máy tính bật STREAM_SEQ_LOCK: 0 = đúng khung đang chờ, 1 = khung gửi lại
 * (đã nhận rồi, chỉ cần ACK), 2 = sai thứ tự. Robot chạy xong và im 300 ms thì tự tắt kiểm.
 * [v461: strict_seq_precheck_motion] */
static inline uint8_t thu_tu_kiem(uint8_t seq) {
    if (!thu_tu_bat) return 0u;
    if (thu_tu_da_nhan > 0u && !dma_dang_chay && !dang_sinh_xung && !dang_chuyen_dong && !dang_tam_dung && hd_so_doan == 0u) {
        if (dot_so_lan_can > 0u && dot_so_lan_can != UINT32_MAX && (uint32_t)(HAL_GetTick() - dot_het_doan_ms) >= 300u) {
            thu_tu_dat_lai();
            return 0u;
        }
    }
    if (seq == thu_tu_cho) return 0u;
    const uint8_t dup_win = thu_tu_da_nhan;
    const uint8_t delta_back = (uint8_t)(thu_tu_cho - seq);
    if (dup_win > 0u && delta_back >= 1u && delta_back <= dup_win) {
        return 1u;
    }
    return 2u;
}

/* Đã nhận khung chuyển động `seq`, chờ khung kế tiếp. [v461: strict_seq_commit_motion] */
static inline void thu_tu_ghi_nhan(uint8_t seq) {
    if (thu_tu_bat) {
        thu_tu_cho = (uint8_t)(seq + 1u);
        if (thu_tu_da_nhan < 64u) thu_tu_da_nhan++;
    }
}

/* Xử lý một khung đã đúng CRC (vòng lặp chính, qua khung_tach). Mỗi lệnh kiểm độ dài và trạng thái, làm việc của mình rồi đặt
 * `ly_do`: 0 → ACK, khác 0 → NACK kèm lý do. Lệnh hợp lệ làm mới `rx_lan_cuoi_ms`, tức báo máy tính còn sống.
 * Điều kiện an toàn được kiểm hai lần: trước để trả lời nhanh, sau đó lại trong vùng khóa ngắt vì ngắt có thể vừa dừng robot.
 * [v461: command, đồ án sửa] */
static bool xu_ly_lenh(const khung_t *f, void *ctx) {
    (void)ctx;
    if (f->type == ROBOT_DIAGNOSTIC) {
        if (f->len == 0u) {
            chan_doan_gui();
            rx_lan_cuoi_ms = HAL_GetTick();
        }
        return true;
    }
    if (f->type == ROBOT_STATUS || f->type == ROBOT_ACK || f->type == ROBOT_NACK || f->type == ROBOT_APP_VERSION_REPLY
        || f->type == ROBOT_DISCONNECT_POSE || f->type == ROBOT_CTRL_STATUS_REPLY) {
        return true; /* khung của chính STM32 dội lại, không phải lệnh */
    }
    /* Có lệnh tới ở tốc độ mới: đổi baud thành công. */
    baud_cho_xac_nhan = 0u;
    uint8_t ly_do = 0;
    switch (f->type) {
    /* --- BENCH: thử bộ phát xung trên bàn, chỉ khi mạch chưa nghiệm thu. --- */
    case ROBOT_BENCH:
        if (f->len != 1 || f->payload[0] > 2u)
            ly_do = NACK_SAI_KHUNG;
        else if (f->payload[0] == 2u && !ROBOT_PIN_BENCH_ALLOWED)
            ly_do = NACK_CHUA_NGHIEM_THU;
        else if (ROBOT_COMMISSIONED || da_arm || dang_chuyen_dong || dang_tam_dung || hd_so_doan || on_dang_bat)
            ly_do = NACK_SAI_TRANG_THAI;
        else {
            dung_ngay();
            const uint32_t khoa = khoa_ngat();
            bench_che_do = f->payload[0];
            for (unsigned i = 0; i < AXES; i++) {
                dat_che_do_chan(chan_step[i], bench_che_do == 2u ? 1u : 0u, 0, 0);
                dat_che_do_chan(chan_dir[i], bench_che_do == 2u ? 1u : 0u, 0, 0);
            }
            __DMB();
            __DSB();
            mo_ngat(khoa);
        }
        break;
    case ROBOT_STATUS:
    case ROBOT_ACK:
    case ROBOT_NACK:
    case ROBOT_APP_VERSION_REPLY:
    case ROBOT_DISCONNECT_POSE:
    case ROBOT_DIAGNOSTIC:
        return true; /* khung dội lại: không trả lời, không tính là máy tính còn sống */
    /* --- DMA_TEST: kiểm đường TIM8 → DMA → STEP, động cơ không nhúc nhích. --- */
    case ROBOT_DMA_TEST:
        if (!ROBOT_COMMISSIONED)
            ly_do = NACK_CHUA_NGHIEM_THU;
        else if (f->len)
            ly_do = NACK_SAI_KHUNG;
        else if (on_dang_bat || da_arm || dang_chuyen_dong || hd_so_doan)
            ly_do = NACK_SAI_TRANG_THAI;
        else if (!dma_kiem_duong_truyen())
            ly_do = NACK_LOI_DMA;
        break;
    /* --- PING: chỉ báo còn liên lạc. --- */
    case ROBOT_PING:
        if (f->len) ly_do = NACK_SAI_KHUNG;
        break;
    /* --- APP_VERSION_QUERY: trả khung 13 chứa số phiên bản. --- */
    case ROBOT_APP_VERSION_QUERY:
        if (f->len)
            ly_do = NACK_SAI_KHUNG;
        else {
            uint8_t payload[2] = {(uint8_t)ROBOT_APP_VERSION, (uint8_t)(ROBOT_APP_VERSION >> 8)};
            uint8_t wire[ROBOT_FRAME_MAX];
            size_t n = khung_dong_goi(ROBOT_APP_VERSION_REPLY, f->seq, payload, sizeof payload, wire, sizeof wire);
            if (ROBOT_UNLIKELY(tx_cho_trong() < (uint16_t)n)) {
                tx_nap_dma_co_khoa();
            }
            utx_gui(wire, n);
            rx_lan_cuoi_ms = HAL_GetTick();
            return true;
        }
        break;
    /* --- ENABLE: bật ENA cho các driver trong mặt nạ (nút EN1…EN6). --- */
    case ROBOT_ENABLE:
        if (!ROBOT_COMMISSIONED)
            ly_do = NACK_CHUA_NGHIEM_THU;
        else if (f->len != 1 || (f->payload[0] & 0xc0u))
            ly_do = NACK_SAI_KHUNG;
        else if (dang_chuyen_dong || dang_tam_dung || hd_so_doan)
            ly_do = NACK_SAI_TRANG_THAI;
        else {
            const uint32_t khoa = khoa_ngat();
            if (dang_chuyen_dong || dang_tam_dung || hd_so_doan || dma_dang_chay || dang_sinh_xung)
                ly_do = NACK_SAI_TRANG_THAI;
            else {
                ena_giu_them = 0u;
                driver_dang_bat = (uint8_t)(f->payload[0] & 0x3Fu);
                if (!bench_che_do) driver_dat_ena(1);
                __DMB();
                __DSB();
            }
            mo_ngat(khoa);
        }
        break;
    /* --- STOP: dừng ngay, rồi xóa chốt E-STOP và ALARM nếu nguyên nhân đã hết. --- */
    case ROBOT_STOP:
        if (f->len)
            ly_do = NACK_SAI_KHUNG;
        else {
            const uint32_t khoa = khoa_ngat();
            TIM8->DIER = 0;
            TIM8->CR1 = 0;
            __DMB();
            __DSB();
            dung_ngay();
            estop_thu_xoa_chot(0u);
            (void)alarm_guard_try_clear(&alarm_canh, alarm_doc_2_tren_3());
            mo_ngat(khoa);
        }
        break;
    /* --- PAUSE: giảm tốc êm rồi đứng yên giữa đường; dữ liệu là gia tốc giảm tốc của 6 trục. --- */
    case ROBOT_PAUSE:
        if (f->len != 24u)
            ly_do = NACK_SAI_KHUNG;
        else if (!da_arm || !duoc_phep_chay() || !dang_chuyen_dong || dang_tam_dung)
            ly_do = NACK_SAI_TRANG_THAI;
        else {
            uint32_t caps[AXES];
            uint32_t max_pause_cap = dang_pvt ? PVT_MAX_ACCEL_HZ_S : ACCEL_LIMIT_HZ_S;
            for (unsigned i = 0; i < AXES; i++) {
                uint32_t cap = doc_u32(f->payload + 4u * i);
                if (ROBOT_UNLIKELY(!cap || cap > max_pause_cap)) {
                    ly_do = NACK_SAI_KHUNG;
                    break;
                }
                caps[i] = dang_pvt ? cap : (cap < FEED_RAMP_HZ_S ? cap : FEED_RAMP_HZ_S);
            }
            if (ROBOT_LIKELY(!ly_do)) {
                const uint32_t khoa = khoa_ngat();
                if (ROBOT_UNLIKELY(!da_arm || !duoc_phep_chay() || !dang_chuyen_dong || dang_tam_dung)) {
                    ly_do = NACK_SAI_TRANG_THAI;
                } else {
                    memcpy(tam_dung_gia_toc, caps, sizeof tam_dung_gia_toc);
                    feed_truc_chan = AXES;
                    feed_so_du = 0;
                    yc_tam_dung = 1;
                    __DMB();
                    __DSB();
                }
                mo_ngat(khoa);
            }
        }
        break;
    /* --- CLEAR_HELD: bỏ phần đường còn lại, giữ ARM và gốc tọa độ. --- */
    case ROBOT_CLEAR_HELD:
        if (f->len)
            ly_do = NACK_SAI_KHUNG;
        else if (!da_arm || !duoc_phep_chay())
            ly_do = NACK_SAI_TRANG_THAI;
        else {
            const uint32_t khoa = khoa_ngat();
            const uint32_t phanh_ok = PHANH_NHA_THAT();
            if (ROBOT_UNLIKELY(!da_arm || !duoc_phep_chay() || !phanh_ok)) {
                ly_do = NACK_SAI_TRANG_THAI;
            } else {
                estop_thu_xoa_chot(0u);
                TIM8->DIER = 0u;
                TIM8->CR1 = 0u;
                __DMB();
                __DSB();
                dma_chot_vi_tri_do_dang();
                dma_dung_han();
                hd_chot_day = 0u;
                thu_tu_dat_lai();
                hd_so_doan = 0;
                hd_head = hd_tail = 0;
                dang_chuyen_dong = 0;
                move_da_qua_cu = 0;
                step_dang_cao = 0;
                pvt_slot_con = 0u;
                dang_pvt = 0u;
                dma_so_slot = STEP_DMA_SLOTS;
                dma_nua_slot = STEP_DMA_HALF;
                memset(truc_pvt, 0, sizeof truc_pvt);
                yc_tam_dung = dang_tam_dung = 0;
                FEED_DAT_LAI(feed_dat_q24);
                itcm_xoa(move_xung_no, sizeof move_xung_no);
                memset(&doan_chay, 0, sizeof doan_chay);
                memset((void *)hang_doi, 0, sizeof hang_doi);
                memset(dda_tich_luy, 0, sizeof dda_tich_luy);
                memset(dda_so_xung, 0, sizeof dda_so_xung);
                memset(toc_do_cuoi_hz, 0, sizeof toc_do_cuoi_hz);
                dot_so_lan_can = UINT32_MAX;
                __DMB();
                __DSB();
            }
            mo_ngat(khoa);
        }
        break;
    /* --- RESUME: chạy tiếp từ chỗ đang tạm dừng. --- */
    case ROBOT_RESUME:
        if (f->len)
            ly_do = NACK_SAI_KHUNG;
        else if (!da_arm || !duoc_phep_chay() || (!dang_tam_dung && !yc_tam_dung))
            ly_do = NACK_SAI_TRANG_THAI;
        else if (commloss.state == COMMLOSS_DECEL)
            ly_do = NACK_SAI_TRANG_THAI; /* đang giảm tốc vì mất liên lạc thì không cho chạy tiếp */
        else {
            const uint32_t khoa = khoa_ngat();
            const uint32_t phanh_ok = PHANH_NHA_THAT();
            if (!da_arm || !duoc_phep_chay() || (!dang_tam_dung && !yc_tam_dung) || !phanh_ok || dma_loi
                || (!bench_che_do && enc_tran) || commloss.state == COMMLOSS_DECEL) {
                ly_do = NACK_SAI_TRANG_THAI;
            } else {
                yc_tam_dung = 0;
                if (dang_tam_dung) {
                    dang_tam_dung = 0;
                    dma_canh_tick = 0;
                    dma_dung_yen_ms = 0;
                    dma_ndtr_truoc = (uint16_t)DMA1_Stream4->NDTR;
                    if (dang_sinh_xung || hd_so_doan > 0u || nua_co_xung[0] || nua_co_xung[1]) {
#if BENCH_LOOPBACK_SELF_TEST
                        ngat_dma_lan_truoc = 0u;
#endif
                        dang_chuyen_dong = 1;
                        __DMB();
                        __DSB();
                        TIM8->CR1 = TIM_CR1_CEN;
                    } else {
                        dma_dung_han();
                        dang_chuyen_dong = 0;
                    }
                }
            }
            mo_ngat(khoa);
        }
        break;
    /* --- ARM: 1 bật ON (cần phanh đã nhả, không E-STOP, không chốt ALARM, encoder không tràn); 0 dừng. --- */
    case ROBOT_ARM:
        if (ROBOT_UNLIKELY(f->len != 1u))
            ly_do = NACK_SAI_KHUNG;
        else if (!f->payload[0])
            dung_ngay();
        else if (ROBOT_UNLIKELY(!ROBOT_COMMISSIONED && !bench_che_do))
            ly_do = NACK_CHUA_NGHIEM_THU;
        else {
            estop_thu_xoa_chot(0u);
            if (ROBOT_UNLIKELY(!phanh_da_nha || (!bench_che_do && (enc_tran || (!bo_qua_estop && estop_dang_tac_dong())))))
                ly_do = NACK_SAI_TRANG_THAI;
            else if (ROBOT_UNLIKELY(alarm_canh.trip_mask != 0u))
                ly_do = NACK_SAI_TRANG_THAI; /* còn chốt ALARM: phải gửi STOP sau khi driver hết lỗi */
            else {
                const uint32_t khoa = khoa_ngat();
                const uint32_t phanh_ok = PHANH_NHA_THAT();
                if (ROBOT_UNLIKELY(!phanh_da_nha || !phanh_ok || alarm_canh.trip_mask != 0u
                                   || (!bench_che_do && (enc_tran || (!bo_qua_estop && estop_dang_tac_dong()))))) {
                    ly_do = NACK_SAI_TRANG_THAI;
                } else {
                    ena_giu_them = 0u;
                    giam_sat_dat_nhip(1);
                    if (!da_arm && !driver_dang_bat) driver_dang_bat = 63u;
                    on_dang_bat = 1;
                    da_arm = 1;
                    if (!dang_chuyen_dong && !dang_sinh_xung && !dang_tam_dung && !yc_tam_dung && !hd_so_doan) {
                        thu_tu_dat_lai();
                    }
                    if (!dang_chuyen_dong && !dang_sinh_xung && !dang_tam_dung && !yc_tam_dung) {
                        feed_q24 = feed_dat_q24;
                        feed_pha_q24 = (feed_dat_q24 > FEED_ONE_Q24) ? FEED_ONE_Q24 : feed_dat_q24;
                        feed_dau_q24 = feed_dat_q24;
                        feed_dich_q24 = feed_dat_q24;
                        feed_u_q24 = FEED_ONE_Q24;
                        feed_truoc_q24 = feed_dat_q24;
                        feed_noi_suy = 0u;
                    }
                    if (!bench_che_do) driver_dat_ena(1);
                    __DMB();
                    __DSB();
                }
                mo_ngat(khoa);
            }
        }
        break;
    /* --- BYPASS: bỏ qua hoặc xét lại nút dừng khẩn. Chỉ dùng khi thử trên bàn; tự tắt khi mất liên lạc. --- */
    case ROBOT_BYPASS:
        if (f->len != 1 || f->payload[0] > 1u)
            ly_do = NACK_SAI_KHUNG;
        else if (dang_chuyen_dong || dang_tam_dung || hd_so_doan)
            ly_do = NACK_SAI_TRANG_THAI;
        else if (!ROBOT_COMMISSIONED)
            ly_do = NACK_CHUA_NGHIEM_THU;
        else {
            const uint32_t khoa = khoa_ngat();
            if (dang_chuyen_dong || dang_tam_dung || hd_so_doan)
                ly_do = NACK_SAI_TRANG_THAI;
            else {
                bo_qua_estop = f->payload[0];
                if (bo_qua_estop) estop_thu_xoa_chot(1u);
                __DMB();
                __DSB();
            }
            mo_ngat(khoa);
            if (!ly_do && !bo_qua_estop && !bench_che_do && estop_dang_tac_dong() && phanh_da_nha) {
                dung_ngay();
            }
        }
        break;
    /* --- BRAKE: 1 nhả phanh, 0 đóng phanh. --- */
    case ROBOT_BRAKE: {
        if (ROBOT_UNLIKELY(f->len != 1u)) {
            ly_do = NACK_SAI_KHUNG;
            break;
        }
        uint8_t req = f->payload[0];
        if (ROBOT_UNLIKELY(req > 1u))
            ly_do = NACK_SAI_KHUNG;
        else if (!req) {
            /* Đóng phanh: dừng hẳn robot rồi mới cắt điện phanh. */
            dung_ngay();
        } else if (ROBOT_UNLIKELY(!bo_qua_estop && !bench_che_do && estop_dang_tac_dong())) {
            ly_do = NACK_SAI_TRANG_THAI;
        } else {
            uint32_t t_start = DWT->CYCCNT;
            const uint32_t khoa = khoa_ngat();
            phanh_da_nha = req;
            if (ROBOT_COMMISSIONED) ghi_chan(chan_phanh, phanh_da_nha);
            __DMB();
            (void)GPIOB->ODR;
            __DSB();
            mo_ngat(khoa);
            phanh_dap_ung_us = (DWT->CYCCNT - t_start) / cpu_mhz;
            if (ROBOT_UNLIKELY(phanh_dap_ung_us > 500u)) phanh_dap_ung_dat = 0;
        }
        break;
    }
    /* --- HOME: lấy vị trí hiện tại làm gốc encoder; vị trí lệnh đặt về 0 hoặc giá trị máy tính gửi. --- */
    case ROBOT_HOME:
        if (ROBOT_UNLIKELY(!ROBOT_COMMISSIONED && !bench_che_do)) ly_do = NACK_CHUA_NGHIEM_THU;
        /* Sai độ dài ở HOME, FEED_OVERRIDE và CTRL_MODE trả mã 2 như giao thức sẵn có, không phải mã 1. */
        else if (ROBOT_UNLIKELY(f->len != 24u && f->len != 0u))
            ly_do = NACK_SAI_TRANG_THAI;
        else {
            const uint32_t khoa = khoa_ngat();
            const uint32_t phanh_ok = PHANH_NHA_THAT();
            if (ROBOT_UNLIKELY(dang_chuyen_dong || dang_tam_dung || hd_so_doan || !da_arm || !duoc_phep_chay() || !phanh_ok)) {
                ly_do = NACK_SAI_TRANG_THAI;
            } else {
                enc_doc();
                hd_chot_day = 0u;
                thu_tu_dat_lai();
                hd_head = hd_tail = 0;
                hd_so_doan = 0;
                move_da_qua_cu = 0;
                pvt_slot_con = 0u;
                dang_pvt = 0u;
                dma_so_slot = STEP_DMA_SLOTS;
                dma_nua_slot = STEP_DMA_HALF;
                memset(truc_pvt, 0, sizeof truc_pvt);
                itcm_xoa(move_xung_no, sizeof move_xung_no);
                feed_dat_q24 = FEED_ONE_Q24;
                feed_dat_phan_nghin = FEED_DEFAULT_PERMILLE;
                FEED_DAT_LAI(FEED_ONE_Q24);
                memset(&doan_chay, 0, sizeof doan_chay);
                memset((void *)hang_doi, 0, sizeof hang_doi);
                memset(dda_so_xung, 0, sizeof dda_so_xung);
                for (unsigned i = 0; i < AXES; i++) {
                    int32_t origin_cmd = (f->len == 24u) ? (int32_t)doc_u32(f->payload + 4u * i) : 0;
                    /* encoder và vị trí lệnh cùng nhận mốc mới */
                    enc_goc[i] = enc_dem[i];
                    enc_delta[i] = 0;
                    vi_tri_lenh[i] = origin_cmd;
                    vi_tri_nap[i] = origin_cmd;
                    dda_tich_luy[i] = 0u;
                    dda_chieu[i] = 0;
                    toc_do_cuoi_hz[i] = 0;
                }
                lqgrk_gon_quen(); /* mốc xung vừa đổi nên phải học lại gợn khớp 4 */
                enc_tran = 0;
                da_home = 1;
                __DMB();
                __DSB();
            }
            mo_ngat(khoa);
        }
        break;
    /* --- MOVE: một đoạn thẳng đều 2–60 ms tới đích 6 trục. Kiểm tốc độ và độ nhảy tốc độ so với đoạn trước. --- */
    case ROBOT_MOVE:
        if (ROBOT_UNLIKELY(!ROBOT_COMMISSIONED && !bench_che_do))
            ly_do = NACK_CHUA_NGHIEM_THU;
        else if (ROBOT_UNLIKELY(f->len != 28u && f->len != 16u))
            ly_do = NACK_SAI_KHUNG;
        else if (ROBOT_UNLIKELY(!da_arm || !duoc_phep_chay()))
            ly_do = NACK_SAI_TRANG_THAI;
        else {
            /* Khung gửi lại thì chỉ ACK, khung nhảy số thì từ chối (các lệnh PVT bên dưới cũng vậy). */
            const uint8_t sseq_mv = thu_tu_kiem(f->seq);
            if (ROBOT_UNLIKELY(sseq_mv == 1u)) {
                rx_lan_cuoi_ms = HAL_GetTick();
                tra_loi(ROBOT_ACK, f->seq, 0u);
                return true;
            }
            if (ROBOT_UNLIKELY(sseq_mv == 2u)) {
                tra_loi(ROBOT_NACK, f->seq, NACK_SAI_THU_TU);
                return true;
            }
            uint32_t us = (f->len == 16u) ? doc_u32(f->payload + 12u) : doc_u32(f->payload);
            if (ROBOT_UNLIKELY(us < 2000u || us > 60000u || (us % TICK_US) != 0u))
                ly_do = NACK_SAI_THOI_GIAN;
            else {
                /* Quãng đường tối đa và độ thay đổi tốc độ tối đa trong đoạn này. */
                const uint32_t max_d = (uint32_t)(((uint64_t)STEP_LIMIT_HZ * (uint64_t)us) / 1000000ULL);
                const uint32_t allowance = (uint32_t)(((uint64_t)ACCEL_LIMIT_HZ_S * (uint64_t)us) / 1000000ULL + 1000000u / us);
                const uint32_t khoa = khoa_ngat();
                const uint32_t phanh_ok = PHANH_NHA_THAT();
                if (ROBOT_UNLIKELY(hd_chot_day && hd_so_doan <= (QUEUE_CAP - 2u))) {
                    hd_chot_day = 0u;
                }
                if (ROBOT_UNLIKELY(!da_arm || !duoc_phep_chay() || !phanh_da_nha || !phanh_ok
                                   || ((hd_so_doan > 0u || dma_dang_chay || dang_sinh_xung || dang_chuyen_dong || dang_tam_dung)
                                       && dang_pvt)))
                    ly_do = NACK_SAI_TRANG_THAI;
                else if (ROBOT_UNLIKELY(hd_so_doan >= QUEUE_CAP || hd_chot_day)) {
                    hd_chot_day = 1u;
                    ly_do = NACK_HANG_DOI_DAY;
                } else {
                    doan_t s = {0};
                    s.so_tick = (uint16_t)(us / TICK_US);
                    s.seq = f->seq;
                    s.feed_max_q24 = FEED_MAX_Q24;
                    const doan_t *prev = hd_so_doan
                                             ? &hang_doi[(hd_head + QUEUE_CAP - 1u) & (QUEUE_CAP - 1u)]
                                             : ((dang_chuyen_dong || (dang_tam_dung && dang_sinh_xung)) ? &doan_chay : 0);
                    if (f->len == 28u) {
                        memcpy(s.dich, f->payload + 4, sizeof(s.dich));
                    } else {
                        for (unsigned i = 0; i < AXES; i++) {
                            int64_t base = prev ? prev->dich[i] : vi_tri_lenh[i];
                            int16_t delta16 = (int16_t)(uint16_t)(U16_LE(f->payload, 2u * i));
                            int64_t tgt = base + (int64_t)delta16;
                            if (ROBOT_UNLIKELY(tgt < (-2147483647LL - 1LL) || tgt > 2147483647LL)) {
                                ly_do = NACK_QUA_TOC_DO;
                                break;
                            }
                            s.dich[i] = (int32_t)tgt;
                        }
                    }
                    int32_t new_rate[AXES] = {0};
                    if (ROBOT_LIKELY(!ly_do)) {
                        uint32_t max_pt_rate_hz = 0u;
                        for (unsigned i = 0; i < AXES; i++) {
                            int64_t base = prev ? prev->dich[i] : vi_tri_lenh[i];
                            int32_t prev_rate = prev ? toc_do_cuoi_hz[i] : 0;
                            int64_t signed_d = (int64_t)s.dich[i] - base;
                            uint64_t d = (uint64_t)(signed_d < 0 ? -signed_d : signed_d);
                            if (ROBOT_UNLIKELY(d && !(driver_dang_bat & (1u << i)))) {
                                ly_do = NACK_SAI_TRANG_THAI;
                                break;
                            }
                            if (ROBOT_UNLIKELY(d > (uint64_t)max_d)) {
                                ly_do = NACK_QUA_TOC_DO;
                                break;
                            }
                            uint32_t rate_mag = d ? (uint32_t)((d * 1000000ULL) / (uint64_t)us) : 0u;
                            uint32_t rate_ceil = d ? (uint32_t)((d * 1000000ULL + (uint64_t)us - 1ULL) / (uint64_t)us) : 0u;
                            s.toc_do_tb_hz[i] = rate_mag;
                            if (rate_ceil > max_pt_rate_hz) max_pt_rate_hz = rate_ceil;
                            new_rate[i] = (signed_d < 0) ? -(int32_t)rate_mag : (int32_t)rate_mag;
                            int64_t change = (int64_t)new_rate[i] - (int64_t)prev_rate;
                            if (change < 0) change = -change;
                            if (ROBOT_UNLIKELY((uint64_t)change > (uint64_t)allowance)) {
                                ly_do = NACK_QUA_GIA_TOC;
                                break;
                            }
                        }
                        if (!ly_do && max_pt_rate_hz > 0u) {
                            /* Feed cao nhất đoạn này cho phép. */
                            uint64_t safe_pt_q24 =
                                ((uint64_t)STEP_LIMIT_HZ * (uint64_t)FEED_ONE_Q24) / (uint64_t)max_pt_rate_hz;
                            if (safe_pt_q24 < (uint64_t)FEED_MIN_Q24) safe_pt_q24 = (uint64_t)FEED_MIN_Q24;
                            if (safe_pt_q24 < (uint64_t)s.feed_max_q24) s.feed_max_q24 = (uint32_t)safe_pt_q24;
                        }
                    }
                    if (ROBOT_LIKELY(!ly_do)) {
                        hang_doi[hd_head] = s;
                        __DMB();
                        __DSB();
                        hd_head = (uint8_t)((hd_head + 1u) & (QUEUE_CAP - 1u));
                        hd_so_doan++;
                        if (ROBOT_UNLIKELY(!dma_bat_dau())) {
                            hd_head = (uint8_t)((hd_head + QUEUE_CAP - 1u) & (QUEUE_CAP - 1u));
                            hd_so_doan--;
                            ly_do = NACK_LOI_DMA;
                        }
                    }
                    if (ROBOT_LIKELY(!ly_do)) {
                        if (dot_so_lan_can || dot_so_doan == 0) {
                            dot_chay++;
                            dot_bat_dau_ms = HAL_GetTick();
                            dot_het_doan_ms = 0;
                            dot_so_doan = 0;
                            dot_so_lan_can = 0;
                            nap_chu_ky_max = 0u;
                            giam_sat_chu_ky_max = 0u;
                        }
                        dot_so_doan++;
                        memcpy(toc_do_cuoi_hz, new_rate, sizeof toc_do_cuoi_hz);
                        thu_tu_ghi_nhan(f->seq);
                    }
                }
                mo_ngat(khoa);
            }
        }
        break;
    /* --- PVT: một đoạn quỹ đạo bậc 3, STM32 tự tính hệ số. --- */
    case ROBOT_PVT:
        if (ROBOT_UNLIKELY(!ROBOT_COMMISSIONED && !bench_che_do))
            ly_do = NACK_CHUA_NGHIEM_THU;
        else if (ROBOT_UNLIKELY(f->len != 52u))
            ly_do = NACK_SAI_KHUNG;
        else if (ROBOT_UNLIKELY(!da_arm || !duoc_phep_chay()))
            ly_do = NACK_SAI_TRANG_THAI;
        else {
            const uint8_t sseq_pvt = thu_tu_kiem(f->seq);
            if (ROBOT_UNLIKELY(sseq_pvt == 1u)) {
                rx_lan_cuoi_ms = HAL_GetTick();
                tra_loi(ROBOT_ACK, f->seq, 0u);
                return true;
            }
            if (ROBOT_UNLIKELY(sseq_pvt == 2u)) {
                tra_loi(ROBOT_NACK, f->seq, NACK_SAI_THU_TU);
                return true;
            }
            const uint32_t dt_slots = doc_u32(f->payload);
            int32_t dp_in[AXES];
            int16_t v0_in[AXES], v1_in[AXES];
            for (unsigned i = 0u; i < AXES; i++) {
                dp_in[i] = (int32_t)doc_u32(f->payload + 4u + 4u * i);
                const uint16_t v0_u = U16_LE(f->payload, 28u + 2u * i);
                const uint16_t v1_u = U16_LE(f->payload, 40u + 2u * i);
                v0_in[i] = u16_sang_i16(v0_u);
                v1_in[i] = u16_sang_i16(v1_u);
            }
            doan_t s;
            int32_t new_rate[AXES] = {0};
            ly_do = pvt_chuan_bi_doan(dt_slots, dp_in, v0_in, v1_in, f->seq, &s, new_rate);
            if (ROBOT_LIKELY(!ly_do)) {
                ly_do = pvt_xep_hang(&s, 1u, new_rate);
                if (ROBOT_LIKELY(!ly_do)) thu_tu_ghi_nhan(f->seq);
            }
        }
        break;
    /* --- PVT_BATCH: 1–3 đoạn, mỗi đoạn 40 byte: u16 slot, 2 byte trống, 6 × i16 Δp, 6 × i16 v0, 6 × i16 v1. --- */
    case ROBOT_PVT_BATCH:
        if (ROBOT_UNLIKELY(!ROBOT_COMMISSIONED && !bench_che_do))
            ly_do = NACK_CHUA_NGHIEM_THU;
        else if (ROBOT_UNLIKELY(f->len != 40u && f->len != 80u && f->len != 120u))
            ly_do = NACK_SAI_KHUNG;
        else if (ROBOT_UNLIKELY(!da_arm || !duoc_phep_chay()))
            ly_do = NACK_SAI_TRANG_THAI;
        else {
            const uint8_t sseq_pb = thu_tu_kiem(f->seq);
            if (ROBOT_UNLIKELY(sseq_pb == 1u)) {
                rx_lan_cuoi_ms = HAL_GetTick();
                tra_loi(ROBOT_ACK, f->seq, 0u);
                return true;
            }
            if (ROBOT_UNLIKELY(sseq_pb == 2u)) {
                tra_loi(ROBOT_NACK, f->seq, NACK_SAI_THU_TU);
                return true;
            }
            const uint8_t batch_k = (uint8_t)(f->len / 40u);
            doan_t segs_k[3];
            int32_t last_rate[AXES] = {0};
            for (uint8_t k = 0u; k < batch_k; k++) {
                const uint8_t *rec = f->payload + (size_t)k * 40u;
                const uint32_t dt_k = (uint32_t)(U16_LE(rec, 0));
                int32_t dp_k[AXES];
                int16_t v0_k[AXES], v1_k[AXES];
                for (unsigned i = 0u; i < AXES; i++) {
                    const uint16_t dp_u = U16_LE(rec, 4u + 2u * i);
                    const uint16_t v0_u = U16_LE(rec, 16u + 2u * i);
                    const uint16_t v1_u = U16_LE(rec, 28u + 2u * i);
                    dp_k[i] = (int32_t)u16_sang_i16(dp_u);
                    v0_k[i] = u16_sang_i16(v0_u);
                    v1_k[i] = u16_sang_i16(v1_u);
                }
                ly_do = pvt_chuan_bi_doan(dt_k, dp_k, v0_k, v1_k, f->seq, &segs_k[k], last_rate);
                if (ROBOT_UNLIKELY(ly_do != 0u)) break;
            }
            if (ROBOT_LIKELY(!ly_do)) {
                ly_do = pvt_xep_hang(segs_k, batch_k, last_rate);
                if (ROBOT_LIKELY(!ly_do)) thu_tu_ghi_nhan(f->seq);
            }
        }
        break;
    /* --- PVT_Q46: đoạn có hệ số máy tính tính sẵn. --- */
    case ROBOT_PVT_Q46:
        if (ROBOT_UNLIKELY(!ROBOT_COMMISSIONED && !bench_che_do))
            ly_do = NACK_CHUA_NGHIEM_THU;
        else if (ROBOT_UNLIKELY(f->len != 124u))
            ly_do = NACK_SAI_KHUNG;
        else if (ROBOT_UNLIKELY(!da_arm || !duoc_phep_chay()))
            ly_do = NACK_SAI_TRANG_THAI;
        else {
            const uint8_t sseq_q46 = thu_tu_kiem(f->seq);
            if (ROBOT_UNLIKELY(sseq_q46 == 1u)) {
                rx_lan_cuoi_ms = HAL_GetTick();
                tra_loi(ROBOT_ACK, f->seq, 0u);
                return true;
            }
            if (ROBOT_UNLIKELY(sseq_q46 == 2u)) {
                tra_loi(ROBOT_NACK, f->seq, NACK_SAI_THU_TU);
                return true;
            }
            doan_t s;
            int32_t new_rate[AXES] = {0};
            ly_do = pvt_chuan_bi_doan_q46(f->payload, f->seq, &s, new_rate);
            if (ROBOT_LIKELY(!ly_do)) {
                ly_do = pvt_xep_hang(&s, 1u, new_rate);
                if (ROBOT_LIKELY(!ly_do)) thu_tu_ghi_nhan(f->seq);
            }
        }
        break;
    /* --- STREAM_SEQ_LOCK: 0 byte hoặc [0, x] tắt; [seq] hoặc [1, seq] bật và chờ khung có số thứ tự đó. --- */
    case ROBOT_STREAM_SEQ_LOCK:
        if (ROBOT_UNLIKELY(f->len > 2u || (f->len == 2u && f->payload[0] > 1u))) {
            ly_do = NACK_SAI_KHUNG;
        } else {
            const uint32_t khoa = khoa_ngat();
            if (f->len == 0u || (f->len == 2u && f->payload[0] == 0u)) {
                thu_tu_dat_lai();
            } else {
                thu_tu_bat = 1u;
                thu_tu_cho = (f->len == 1u) ? f->payload[0] : f->payload[1];
                thu_tu_da_nhan = 0u;
            }
            __DMB();
            __DSB();
            mo_ngat(khoa);
        }
        break;
    /* --- SET_BAUD: trả ACK ở tốc độ cũ, đợi gửi xong rồi mới đổi. 500 ms sau không có lệnh nào thì tự quay về. --- */
    case ROBOT_SET_BAUD:
        if (f->len != 4u)
            ly_do = NACK_SAI_KHUNG;
        else if (dang_chuyen_dong || hd_so_doan || dang_tam_dung || yc_tam_dung || dma_dang_chay)
            ly_do = NACK_SAI_TRANG_THAI;
        else {
            const uint32_t new_baud = doc_u32(f->payload);
            if (new_baud != 460800u && new_baud != 921600u && new_baud != 2000000u) {
                ly_do = NACK_SAI_KHUNG;
            } else {
                USART1->ICR = USART_ICR_TCCF;
                __DSB();
                tra_loi(ROBOT_ACK, f->seq, 0);
                utx_day_sang_tx();
                uint32_t baud_wait_start = HAL_GetTick();
                while ((utx_con_cho() || tx_tail != tx_head || tx_dma_busy || (DMA2_Stream1->CR & DMA_SxCR_EN)
                        || !(USART1->ISR & USART_ISR_TC))
                       && (uint32_t)(HAL_GetTick() - baud_wait_start) < 25u) {
                    utx_day_sang_tx();
                    iwdg_lam_moi();
                }
                const uint32_t khoa = khoa_ngat();
                DMA2_Stream1->CR &= ~DMA_SxCR_EN;
                DMA_DOI_TAT(DMA2_Stream1);
                DMA2->LIFCR = (0x3Du << 6u);
                tx_dma_busy = 0u;
                tx_dma_len = 0u;
                ctrl_tx_tail = ctrl_tx_head;
                ctrl_tx_ext_tail = ctrl_tx_ext_head;
                tx_tail = tx_head;
                USART1->CR1 &= ~USART_CR1_UE;
                const uint32_t pclk2 = HAL_RCC_GetPCLK2Freq();
                const uint32_t prev_brr = USART1->BRR;
                const uint32_t new_brr = (pclk2 + (new_baud >> 1u)) / new_baud;
                const uint32_t uart_ospeed = (new_baud >= 2000000u) ? 1u : 0u;
                GPIOA->OSPEEDR = (GPIOA->OSPEEDR & ~((3u << (2u * 9u)) | (3u << (2u * 10u))))
                                 | ((uart_ospeed << (2u * 9u)) | (uart_ospeed << (2u * 10u)));
                USART1->BRR = new_brr;
                thu_tu_dat_lai();
                USART1->ICR =
                    USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF | USART_ICR_IDLECF | USART_ICR_TCCF;
                USART1->CR1 |= USART_CR1_UE;
                if (prev_brr != new_brr) {
                    baud_brr_cu = prev_brr;
                    baud_luc_doi_ms = HAL_GetTick();
                    baud_cho_xac_nhan = 1u;
                } else {
                    baud_cho_xac_nhan = 0u;
                }
                __DSB();
                mo_ngat(khoa);
                rx_lan_cuoi_ms = HAL_GetTick();
                return true;
            }
        }
        break;
    /* --- FEED_OVERRIDE: tốc độ chạy 50–1500 phần nghìn; đang chạy thì đổi dần theo đường cong S. --- */
    case ROBOT_FEED_OVERRIDE:
        if (ROBOT_UNLIKELY(f->len != 2u)) {
            ly_do = NACK_SAI_TRANG_THAI;
        } else {
            uint16_t raw_pm = U16_LE(f->payload, 0);
            if (raw_pm < FEED_MIN_PERMILLE)
                raw_pm = FEED_MIN_PERMILLE;
            else if (raw_pm > FEED_MAX_PERMILLE)
                raw_pm = FEED_MAX_PERMILLE;
            const uint32_t ovr_q24 = (uint32_t)(((uint64_t)raw_pm * (uint64_t)FEED_ONE_Q24 + 500ULL) / 1000ULL);
            const uint32_t khoa = khoa_ngat();
            feed_dat_phan_nghin = raw_pm;
            feed_dat_q24 = ovr_q24;
            if (!dang_chuyen_dong && !dang_sinh_xung && !dang_tam_dung && !yc_tam_dung) {
                feed_q24 = ovr_q24;
                feed_pha_q24 = (ovr_q24 > FEED_ONE_Q24) ? FEED_ONE_Q24 : ovr_q24;
                feed_dau_q24 = ovr_q24;
                feed_dich_q24 = ovr_q24;
                feed_u_q24 = FEED_ONE_Q24;
                feed_so_du = 0ULL;
            }
            __DMB();
            __DSB();
            mo_ngat(khoa);
        }
        break;
    /* --- GET_DISCONNECT_POSE: vị trí lệnh và encoder lúc mất kết nối (khung 0x95, 49 byte). --- */
    case ROBOT_GET_DISCONNECT_POSE:
        if (ROBOT_UNLIKELY(f->len != 0u)) {
            ly_do = NACK_SAI_KHUNG;
        } else {
            uint8_t payload[49];
            uint8_t snap_valid;
            int32_t snap_steps[AXES];
            int32_t snap_enc[AXES];
            const uint32_t khoa = khoa_ngat();
            snap_valid = mkn_co_luu ? 1u : 0u;
            for (unsigned i = 0u; i < AXES; i++) {
                snap_steps[i] = mkn_buoc[i];
                snap_enc[i] = mkn_enc[i];
            }
            mo_ngat(khoa);
            payload[0] = snap_valid;
            for (unsigned i = 0u; i < AXES; i++) {
                ghi_u32(payload + 1u + 4u * i, (uint32_t)snap_steps[i]);
                ghi_u32(payload + 25u + 4u * i, (uint32_t)snap_enc[i]);
            }
            uint8_t wire[ROBOT_FRAME_MAX];
            size_t n = khung_dong_goi(ROBOT_DISCONNECT_POSE, f->seq, payload, sizeof payload, wire, sizeof wire);
            if (!tx_thu_gui(wire, n, (uint16_t)n)) {
                tx_gui(wire, n);
            }
            rx_lan_cuoi_ms = HAL_GetTick();
            return true;
        }
        break;
    /* --- CLEAR_DISCONNECT_POSE: xóa vị trí đã lưu. --- */
    case ROBOT_CLEAR_DISCONNECT_POSE:
        if (ROBOT_UNLIKELY(f->len != 0u)) {
            ly_do = NACK_SAI_KHUNG;
        } else {
            const uint32_t khoa = khoa_ngat();
            mkn_co_luu = 0u;
            for (unsigned i = 0u; i < AXES; i++) {
                mkn_buoc[i] = 0;
                mkn_enc[i] = 0;
            }
            __DMB();
            __DSB();
            mo_ngat(khoa);
        }
        break;
    /* --- CTRL_MODE: chọn không bù / LQR / LQG, bật vòng kín và số liệu 1 kHz. Chỉ nhận khi robot đứng yên. --- */
    case ROBOT_CTRL_MODE:
        if (ROBOT_UNLIKELY(f->len != 2u && f->len != 3u)) {
            ly_do = NACK_SAI_TRANG_THAI;
        } else if (f->len == 3u && f->payload[2] > 1u) {
            ly_do = NACK_SAI_TRANG_THAI;
        } else if (f->payload[1] != 0u && (!ROBOT_CTRL_ALLOW_APPLY || f->payload[0] == 0u)) {
            ly_do = NACK_SAI_THOI_GIAN; /* chế độ 0 không có vòng kín */
        } else if (f->payload[1] > 1u) {
            ly_do = NACK_SAI_TRANG_THAI;
        } else {
            const uint8_t busy =
                (uint8_t)(dang_chuyen_dong || dang_sinh_xung || dma_dang_chay || hd_so_doan || dang_tam_dung || yc_tam_dung);
            uint8_t md = 0u, ap = 0u;
            const uint32_t khoa = khoa_ngat();
            const uint8_t r = ctrl_mode_request(&dk_tt, &md, &ap, f->payload[0], f->payload[1], busy);
            if (r == 0u) {
                dk_che_do = md;
                dk_vong_kin = ap;
                dk_lay_moc = 1u;
                dk_tick = 0u;
                dk_chu_ky_max = 0u;
                /* Byte thứ 3 (nếu có) bật/tắt khung 0x97; bỏ các mẫu cũ. */
                tlm_bat = (uint8_t)((f->len == 3u) ? (f->payload[2] & 1u) : 0u);
                tlm_tail = tlm_head;
                tlm_mat_mau = 0u;
                lqgrk_reset(&lqg_tt);
                dk_vua_bi_dung = 0u; /* lệnh mới thay cho lần dừng trước */
#if ROBOT_CTRL_ALLOW_APPLY
                for (unsigned i = 0u; i < AXES; i++) {
                    bu_hop_thu[i] = 0;
                    bu_da_yeu_cau[i] = 0;
                    bu_da_phat[i] = 0;
                }
                bu_da_ngat = 0u;
                bu_con_du = 0u;
#endif
            }
            mo_ngat(khoa);
            if (r == 1u)
                ly_do = NACK_SAI_TRANG_THAI;
            else if (r == 2u)
                ly_do = NACK_HANG_DOI_DAY;
        }
        break;
    /* --- CTRL_STATUS: trạng thái bộ LQR/LQG và các chốt an toàn (khung 0x96, 86 byte). --- */
    case ROBOT_CTRL_STATUS:
        if (ROBOT_UNLIKELY(f->len != 0u)) {
            ly_do = NACK_SAI_KHUNG;
        } else {
            uint8_t payload[ROBOT_CTRL_STATUS_LEN];
            float su[AXES], se[AXES];
            int32_t sh[AXES];
            uint32_t stick, scyc;
            uint8_t smode, sapply;
            const uint32_t khoa = khoa_ngat();
            smode = dk_che_do;
            sapply = dk_vong_kin;
            stick = dk_tick;
            scyc = dk_chu_ky_max;
            for (unsigned i = 0u; i < AXES; i++) {
                su[i] = dk_tt.u[i];
                se[i] = dk_tt.e_q[i];
                sh[i] = dk_tt.hold[i];
            }
            uint8_t s_alarm_trip = alarm_canh.trip_mask, s_cl_events = commloss.events, s_flags = 0u;
            int32_t s_taken[AXES];
#if ROBOT_CTRL_ALLOW_APPLY
            for (unsigned i = 0u; i < AXES; i++) s_taken[i] = bu_da_phat[i];
            s_flags |= (uint8_t)(bu_da_ngat ? 0x02u : 0u) | (uint8_t)(bu_con_du ? 0x04u : 0u) | 0x10u;
#else
            for (unsigned i = 0u; i < AXES; i++) s_taken[i] = 0;
#endif
            s_flags |= (uint8_t)(ROBOT_ENABLE_IWDG ? 0x08u : 0u) | (uint8_t)(commloss.state == COMMLOSS_DECEL ? 0x01u : 0u)
                       | (uint8_t)(ROBOT_SAFETY_ALARM_STOP ? 0x20u : 0u) | (uint8_t)(ROBOT_SAFETY_COMMLOSS_DECEL ? 0x40u : 0u);
            mo_ngat(khoa);
            /* [0] chế độ  [1] vòng kín  [2..5] số chu kỳ  [6..9] thời gian tính lớn nhất (nhịp CPU)  [10..33] u 6 × f32 (rad)
             * [34..45] lệnh bù 6 × i16 (bước)  [46..69] sai số 6 × f32 (rad) */
            payload[0] = smode;
            payload[1] = sapply;
            ghi_u32(payload + 2u, stick);
            ghi_u32(payload + 6u, scyc);
            for (unsigned i = 0u; i < AXES; i++) {
                uint32_t w;
                memcpy(&w, &su[i], 4u);
                ghi_u32(payload + 10u + 4u * i, w);
                int32_t h = sh[i];
                if (h > 32767)
                    h = 32767;
                else if (h < -32768)
                    h = -32768;
                payload[34u + 2u * i] = (uint8_t)((uint16_t)h & 0xFFu);
                payload[35u + 2u * i] = (uint8_t)((uint16_t)h >> 8u);
                memcpy(&w, &se[i], 4u);
                ghi_u32(payload + 46u + 4u * i, w);
                int32_t tk = s_taken[i];
                if (tk > 32767)
                    tk = 32767;
                else if (tk < -32768)
                    tk = -32768;
                payload[72u + 2u * i] = (uint8_t)((uint16_t)tk & 0xFFu);
                payload[73u + 2u * i] = (uint8_t)((uint16_t)tk >> 8u);
            }
            /* [70] trục bị chốt ALARM   [72..83] bù đã phát 6 × i16   [84] số lần mất liên lạc   [85] bit 0: LQR bỏ qua encoder
             * [71] cờ: bit 0 đang giảm tốc vì mất liên lạc, 1 bù đã ngắt, 2 còn dư bù, 3 có watchdog, 4 cho phép vòng kín,
             *          5 dừng theo ALARM, 6 giảm tốc khi mất liên lạc */
            payload[70] = s_alarm_trip;
            payload[71] = s_flags;
            payload[84] = s_cl_events;
            payload[85] = 1u; /* LQR không ngắt bù theo encoder vì không dùng encoder để tính bù */
            uint8_t wire[ROBOT_FRAME_MAX];
            size_t n = khung_dong_goi(ROBOT_CTRL_STATUS_REPLY, f->seq, payload, sizeof payload, wire, sizeof wire);
            if (!tx_thu_gui(wire, n, (uint16_t)n)) tx_gui(wire, n);
            rx_lan_cuoi_ms = HAL_GetTick();
            return true;
        }
        break;
    default: ly_do = NACK_LENH_LA; break;
    }
    if (!ly_do) rx_lan_cuoi_ms = HAL_GetTick();
    tra_loi(ly_do ? ROBOT_NACK : ROBOT_ACK, f->seq, ly_do);
    return true;
}

/* ===========================================================================================================================
 * MỤC 19. SỐ LIỆU GỬI ĐỊNH KỲ: 1 kHz VÀ CHẨN ĐOÁN
 * ========================================================================================================================== */
/* Đóng 7 mẫu 1 kHz thành một khung 0x97 (120 byte) nếu máy tính đã bật:
 *   [0..3] tick mẫu đầu   [4] chế độ   [5] vòng kín   [6] số mẫu   [7] cờ: 0 mất mẫu, 1 đang phát PVT, 2 bù đã ngắt, 3 LQR,
 *   4 LQG tự về LQR   [8..11] mã bộ hệ số   [12..95] sai số 7 × 6 × i16 (bước)   [96..107] lệnh bù 6 × i16 (bước)
 *   [108..119] rung khâu 6 × i16 (µrad)
 * Chỉ gửi khi vòng phát còn dư 640 byte để không chen ACK và STATUS; chưa gửi được thì giữ mẫu lại lần sau. [đồ án] */
static void tlm_gui_khung(void) {
    if (!tlm_bat) return;
    const uint32_t t = tlm_tail;
    if ((uint32_t)(tlm_head - t) < CTRL_TLM_PER_FRAME) return;
    uint8_t p[120];
    uint32_t drop;
    const uint32_t khoa = khoa_ngat();
    ghi_u32(p, tlm_vong[t & (CTRL_TLM_N - 1u)].tick);
    p[4] = dk_che_do;
    p[5] = dk_vong_kin;
    p[6] = (uint8_t)CTRL_TLM_PER_FRAME;
    drop = tlm_mat_mau;
    p[7] = (uint8_t)((drop ? 0x01u : 0u) | ((dang_pvt && dang_sinh_xung) ? 0x02u : 0u) | (bu_da_ngat ? 0x04u : 0u)
                     | (CTRL_DUNG_MO_HINH(dk_che_do) && dk_che_do == 1u ? 0x08u : 0u)
                     | (lqg_tt.da_tat_hc ? 0x10u : 0u)); /* LQG đã tự về LQR vì encoder dao động */
    for (unsigned k = 0u; k < CTRL_TLM_PER_FRAME; k++) {
        const tlm_mau_t *m = &tlm_vong[(t + k) & (CTRL_TLM_N - 1u)];
        for (unsigned i = 0u; i < AXES; i++) {
            const uint16_t v = (uint16_t)m->e[i];
            p[12u + 12u * k + 2u * i] = (uint8_t)(v & 0xFFu);
            p[13u + 12u * k + 2u * i] = (uint8_t)(v >> 8u);
        }
    }
    for (unsigned i = 0u; i < AXES; i++) {
        const uint16_t hv = (uint16_t)tlm_bu[i], rv = (uint16_t)tlm_rung[i];
        p[96u + 2u * i] = (uint8_t)(hv & 0xFFu);
        p[97u + 2u * i] = (uint8_t)(hv >> 8u);
        p[108u + 2u * i] = (uint8_t)(rv & 0xFFu);
        p[109u + 2u * i] = (uint8_t)(rv >> 8u);
    }
    mo_ngat(khoa);
    ghi_u32(p + 8u, (uint32_t)LQGRK_DESIGN_ID);
    uint8_t wire[ROBOT_FRAME_MAX];
    const size_t n = khung_dong_goi(ROBOT_CTRL_TLM, tlm_seq, p, sizeof p, wire, sizeof wire);
    if (!n || !tx_thu_gui(wire, n, (uint16_t)(n + 640u))) return;
    tlm_seq++;
    if (drop) tlm_mat_mau = 0u; /* mất mẫu chỉ báo một lần */
    tlm_tail = t + CTRL_TLM_PER_FRAME;
}

static uint8_t chan_doan_da_gui = 0u; /* 1 = lần gọi vừa rồi đã gửi được khung chẩn đoán */

/* Khung chẩn đoán loại 10, 120 byte, mỗi giây một lần hoặc khi được hỏi: bộ đếm lỗi UART, kết quả tự kiểm, nhiệt độ và VDDA,
 * 16 byte thu gần nhất, thời gian chạy của ngắt ("PFR1") và số liệu lần chạy gần nhất ("PFR2"). [v461: send_rx_diagnostics] */
static __attribute__((noinline)) void chan_doan_gui(void) {
    chan_doan_da_gui = 0u;
    utx_day_sang_tx();
    if (ROBOT_UNLIKELY(utx_con_cho() || tx_cho_trong() < 768u)) return;
    uint8_t wire[ROBOT_FRAME_MAX] __attribute__((aligned(4)));
    wire[0] = 0xa5u;
    wire[1] = 0x5au;
    wire[2] = 10u;
    wire[3] = 0u;
    wire[4] = 120u;
    wire[5] = 0u;
    uint8_t *payload = wire + 6;
    ghi_u32(payload, uart_rx_total);
    ghi_u32(payload + 4, uart_rx_framing);
    ghi_u32(payload + 8, uart_rx_noise);
    ghi_u32(payload + 12, uart_rx_overrun);
    ghi_u32(payload + 16, giai_khung.bad);
    ghi_u32(payload + 20, rx_lan_cuoi_ms);
    uint32_t r6_diag = (USART1->BRR & 0xFFFFu) | (cordic_dat ? 0x80000000u : 0x40000000u) | (fmac_dat ? (1u << 29u) : 0u)
                       | (io_comp_dat ? (1u << 28u) : 0u) | (((uint32_t)ma_nhiet_do & 0xFFu) << 20u)
                       | (((uint32_t)ma_vdda & 0x0Fu) << 16u);
    ghi_u32(payload + 24, r6_diag);
    ghi_u32(payload + 28, USART1->CR1);
    uint32_t r8_cr3 = (USART1->CR3 & 0x3FFFFFFFu) | (mdma_dat ? 0xC0000000u : 0x80000000u);
    ghi_u32(payload + 32, r8_cr3);
    ghi_u32(payload + 36, GPIOA->AFR[1]);
    uint16_t end = rx_head;
    __DMB();
    for (unsigned i = 0; i < 16; i++) payload[40 + i] = rx_ring[(end + UART_RX_RING_SIZE - 16u + i) & UART_RX_RING_MASK];
    ghi_u32(payload + 56, dma_duong_truyen_kq); /* 1 = đạt, 2 = hỏng */
    ghi_u32(payload + 60, dma_chay_thu_kq);     /* 1 = đạt, 2 = hỏng */
    ghi_u32(payload + 64, 0x31524650u);         /* "PFR1": thời gian chạy của các ngắt */
    ghi_u32(payload + 68, HAL_GetTick());
    ghi_u32(payload + 72, giam_sat_so_ngat);
    ghi_u32(payload + 76, giam_sat_chu_ky);
    ghi_u32(payload + 80, giam_sat_chu_ky_max);
    ghi_u32(payload + 84, nap_chu_ky_max);
    ghi_u32(payload + 88, SystemCoreClock);
    ghi_u32(payload + 92, (giam_sat_hz & 0xFFFFu) | ((giam_sat_hz_max & 0xFFFFu) << 16u));
    /* "PFR2": lần chạy gần nhất. dot_so_lan_can = 1 là chạy liền một mạch tới hết; UINT32_MAX là bị dừng giữa chừng. */
    const uint32_t khoa = khoa_ngat();
    uint32_t id = dot_chay, begin = dot_bat_dau_ms, finish = dot_het_doan_ms;
    uint32_t accepted = dot_so_doan, drains = dot_so_lan_can;
    mo_ngat(khoa);
    ghi_u32(payload + 96, 0x32524650u);
    ghi_u32(payload + 100, id);
    ghi_u32(payload + 104, begin);
    ghi_u32(payload + 108, finish);
    ghi_u32(payload + 112, accepted);
    ghi_u32(payload + 116, drains);
    uint16_t crc = crc16_tinh(wire + 2, 120u + 4u);
    wire[126] = (uint8_t)crc;
    wire[127] = (uint8_t)(crc >> 8);
    if (tx_thu_gui(wire, 128u, 768u)) {
        chan_doan_da_gui = 1u;
    }
}

/* ===========================================================================================================================
 * MỤC 20. KHỞI ĐỘNG VÀ VÒNG LẶP CHÍNH
 * ========================================================================================================================== */
/* Trình tự khởi động rồi vòng lặp chính. Vòng lặp không có việc gì gấp: phát xung, giám sát và LQR/LQG đều nằm trong ngắt.
 * [v461, đồ án sửa] */
int main(void) {
    /* Dọn trạng thái do bootloader để lại (SysTick, ngắt treo, cờ lỗi Flash), nới watchdog cũ, giữ cổng debugger. */
    __disable_irq();
    iwdg_noi_dai_sau_reset_am();
    DBGMCU->CR |=
        (DBGMCU_CR_DBG_SLEEPD1 | DBGMCU_CR_DBG_STOPD1 | DBGMCU_CR_DBG_STANDBYD1 | DBGMCU_CR_DBG_CKD1EN | DBGMCU_CR_DBG_CKD3EN);
    DBGMCU->APB4FZ1 |= DBGMCU_APB4FZ1_DBG_IWDG1;
    DBGMCU->APB1LFZ1 |= DBGMCU_APB1LFZ1_DBG_TIM6;
    DBGMCU->APB2FZ1 |= DBGMCU_APB2FZ1_DBG_TIM8;
    SysTick->CTRL = 0u;
    SysTick->LOAD = 0u;
    SysTick->VAL = 0u;
    for (uint32_t irq_w = 0u; irq_w < 8u; irq_w++) {
        NVIC->ICER[irq_w] = 0xFFFFFFFFu;
        NVIC->ICPR[irq_w] = 0xFFFFFFFFu;
    }
    FLASH->CCR1 = 0x0FEF0000u;
    __DSB();
    __ISB();

    /* Bộ nhớ và cache phải xong trước khi HAL chạy. */
    fpu_bat_fz_dn();
    khoi_tao_sram_d2_mpu();
    IWDG1->KR = 0xAAAAu;
    khoi_tao_itcm_vtor_cache();
    IWDG1->KR = 0xAAAAu;
    __enable_irq();
    HAL_Init();
    SCB->VTOR = (uint32_t)bang_vector_dtcm;
    __DSB();
    __ISB();
    /* HAL_Init() có thể đổi DBGMCU: đặt lại để ST-LINK luôn nối được; debugger dừng CPU thì IWDG, TIM6, TIM8 cũng đứng yên. */
    DBGMCU->CR |=
        (DBGMCU_CR_DBG_SLEEPD1 | DBGMCU_CR_DBG_STOPD1 | DBGMCU_CR_DBG_STANDBYD1 | DBGMCU_CR_DBG_CKD1EN | DBGMCU_CR_DBG_CKD3EN);
    DBGMCU->APB4FZ1 |= DBGMCU_APB4FZ1_DBG_IWDG1;
    DBGMCU->APB1LFZ1 |= DBGMCU_APB1LFZ1_DBG_TIM6;
    DBGMCU->APB2FZ1 |= DBGMCU_APB2FZ1_DBG_TIM8;
    /* Từ đây CPU chạy 550 MHz. */
    xung_nhip_cau_hinh();
    DBGMCU->CR |=
        (DBGMCU_CR_DBG_SLEEPD1 | DBGMCU_CR_DBG_STOPD1 | DBGMCU_CR_DBG_STANDBYD1 | DBGMCU_CR_DBG_CKD1EN | DBGMCU_CR_DBG_CKD3EN);
    DBGMCU->APB4FZ1 |= DBGMCU_APB4FZ1_DBG_IWDG1;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    iwdg_lam_moi();
    /* Ngoại vi, tự kiểm, rồi mới bật watchdog. */
    khoi_tao_phan_cung();
    iwdg_lam_moi();
    tim8_khoi_tao();
    rx_lan_cuoi_ms = HAL_GetTick();
    iwdg_lam_moi();
    dma_duong_truyen_kq = ROBOT_COMMISSIONED ? (dma_kiem_duong_truyen() ? 1u : 2u) : 0u;
    iwdg_lam_moi();
    dma_chay_thu_kq = ROBOT_COMMISSIONED ? (dma_duong_truyen_kq == 1u && dma_chay_thu() ? 1u : 2u) : 0u;
    iwdg_lam_moi();
    iwdg_khoi_tao();
    rx_lan_cuoi_ms = HAL_GetTick();
    uint32_t last_status = rx_lan_cuoi_ms - 10u;
    uint32_t last_diagnostics = rx_lan_cuoi_ms - 1000u;
    for (;;) {
        iwdg_lam_moi();
        /* Thu: tách khung và xử lý lệnh, mỗi lượt tối đa 512 byte để còn làm việc khác. */
        usart1_phuc_hoi_loi();
        rx_cap_nhat_head();
        utx_day_sang_tx();
        uint16_t rx_budget = UART_RX_RING_SIZE;
        while (rx_tail != rx_head && rx_budget > 0u) {
            iwdg_lam_moi();
            uint32_t khoa = khoa_ngat();
            uint32_t epoch0 = rx_dma_epoch;
            uint16_t head = rx_head;
            uint16_t tail_snap = rx_tail;
            mo_ngat(khoa);
            if (tail_snap == head) break;
            size_t chunk = (head > tail_snap) ? (size_t)(head - tail_snap) : (size_t)(UART_RX_RING_SIZE - tail_snap);
            if (chunk > rx_budget) chunk = rx_budget;
            if (chunk > 512u) chunk = 512u;
            khung_tach(&giai_khung, &rx_ring[tail_snap], chunk, xu_ly_lenh, 0);
            khoa = khoa_ngat();
            /* DMA thu vừa phải khởi động lại: dữ liệu đang đọc dở không còn đúng. */
            if (ROBOT_UNLIKELY(rx_dma_epoch != epoch0)) {
                giai_khung.len = 0u;
                mo_ngat(khoa);
                break;
            }
            rx_tail = (uint16_t)((tail_snap + chunk) & UART_RX_RING_MASK);
            __DMB();
            mo_ngat(khoa);
            rx_budget = (uint16_t)(rx_budget - chunk);
            rx_cap_nhat_head();
            utx_day_sang_tx();
        }
        /* Vòng thu từng tràn: bỏ phần khung dở. */
        if (rx_overflow && rx_tail == rx_head) {
            const uint32_t khoa = khoa_ngat();
            rx_tail = rx_head;
            giai_khung.len = 0;
            giai_khung.bad++;
            rx_overflow = 0;
            __DMB();
            __DSB();
            mo_ngat(khoa);
        }
        uint32_t now = HAL_GetTick();
        /* Đổi baud mà 500 ms không có lệnh nào: quay về tốc độ cũ. */
        if (ROBOT_UNLIKELY(baud_cho_xac_nhan && (uint32_t)(now - baud_luc_doi_ms) >= 500u)) {
            const uint32_t khoa = khoa_ngat();
            if (baud_cho_xac_nhan) {
                DMA2_Stream1->CR &= ~DMA_SxCR_EN;
                DMA_DOI_TAT(DMA2_Stream1);
                DMA2->LIFCR = (0x3Du << 6u);
                tx_dma_busy = 0u;
                tx_dma_len = 0u;
                ctrl_tx_tail = ctrl_tx_head;
                ctrl_tx_ext_tail = ctrl_tx_ext_head;
                tx_tail = tx_head;
                USART1->CR1 &= ~USART_CR1_UE;
                USART1->BRR = baud_brr_cu;
                const uint32_t rb_ospeed = (baud_brr_cu > 0u && baud_brr_cu <= 90u) ? 1u : 0u;
                GPIOA->OSPEEDR = (GPIOA->OSPEEDR & ~((3u << (2u * 9u)) | (3u << (2u * 10u))))
                                 | ((rb_ospeed << (2u * 9u)) | (rb_ospeed << (2u * 10u)));
                USART1->ICR =
                    USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF | USART_ICR_IDLECF | USART_ICR_TCCF;
                USART1->CR1 |= USART_CR1_UE;
                rx_cap_nhat_head();
                rx_tail = rx_head;
                rx_overflow = 0u;
                giai_khung.len = 0u;
                baud_cho_xac_nhan = 0u;
                __DSB();
            }
            mo_ngat(khoa);
        }
        utx_day_sang_tx();
        adc3_do_1hz(now);
        /* STATUS: gửi ngay khi trạng thái đổi, còn lại mỗi 20 ms (10 ms từ 921600 baud). */
        const uint32_t cur_brr = USART1->BRR & 0xFFFFu;
        const uint32_t status_period_ms = (cur_brr > 0u && cur_brr <= 200u && tx_cho_trong() >= 512u) ? 10u : 20u;
        const uint8_t live_state_sig =
            (uint8_t)(((uint32_t)(on_dang_bat != 0)) | (((uint32_t)(da_home != 0)) << 1u) | (((uint32_t)(enc_tran != 0)) << 2u)
                      | (((uint32_t)(dang_chuyen_dong != 0)) << 3u) | ((!ROBOT_COMMISSIONED) << 4u)
                      | (((uint32_t)(bench_che_do != 0)) << 5u) | (((uint32_t)(dang_tam_dung != 0)) << 6u)
                      | (((uint32_t)(yc_tam_dung && !dang_tam_dung)) << 7u));
        const uint8_t live_fault_sig = ma_loi();
        const uint8_t live_rx_ovf = (uint8_t)((rx_overflow != 0u) || (rx_overflow_latched != 0u));
        const uint8_t live_aux_sig =
            (uint8_t)((bench_che_do & 0x03u) | (live_rx_ovf ? 0x04u : 0u) | (((uint32_t)(phanh_da_nha != 0)) << 7u)
                      | (((uint32_t)(bo_qua_estop != 0)) << 6u));
        const uint8_t state_changed = (uint8_t)(!status_da_dong_bo || live_state_sig != status_tt_truoc
                                                || live_fault_sig != status_loi_truoc || live_aux_sig != status_phu_truoc);
        if (state_changed || (uint32_t)(now - last_status) >= status_period_ms) {
            dma_kiem_loi();
            if (status_gui()) last_status = now;
        }
        if ((uint32_t)(now - last_diagnostics) >= 1000u) {
            chan_doan_gui();
            if (chan_doan_da_gui) last_diagnostics = now;
        }
        tlm_gui_khung();
        /* Không dùng lệnh ngủ __WFI() để ST-LINK luôn dừng và nạp được chip. */
        rx_cap_nhat_head();
        /* Còn dữ liệu mà DMA phát đang rảnh thì gửi tiếp. */
        if (tx_tail != tx_head && !tx_dma_busy) {
            const uint32_t khoa = khoa_ngat();
            if (tx_tail != tx_head && !tx_dma_busy) {
                tx_nap_dma();
            }
            mo_ngat(khoa);
        }
    }
}
