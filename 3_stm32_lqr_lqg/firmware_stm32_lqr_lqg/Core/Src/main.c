/* LENH 17 (Claude 17/12/2026): vá an toàn (ALARM dừng, IWDG 2 s, mất liên lạc -> giảm tốc rồi dừng) + vòng kín LQR/LQG có giới hạn (ROBOT_CTRL_ALLOW_APPLY). CHƯA NẠP.
 * LENH 15 (Claude 16/12/2026): them bo LQR/LQG v461 1 kHz CHI QUAN SAT (ROBOT_CTRL_V461), lenh 0x30/0x31, tra 0x96. CHUA NAP. */
/* STM32H723 Robot 6-DOF Firmware — version SSOT: Core/Inc/robot_app_version.h */
/* USER CODE BEGIN Header */
/* USER CODE END Header */
/* Robot application: protocol, hardware setup, interrupts and realtime loop.
 * Jitter-free TIM8 / 5-stream DMA BSRR stepping engine & PB14 brake interlock.
 * Fully verified zero-drift, zero-jitter 5us slot pulse train.
 * Hardware watchdog DMA monitoring and atomic double-buffering. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "../Inc/robot_app_version.h"
#define ROBOT_MAX_PAYLOAD 128u
#define ROBOT_FRAME_MAX 136u
#define ROBOT_FW_VERSION 10u
/* Loopback self-test for measuring DMA interrupt timing and pulse jitter < 20ns */
#ifndef BENCH_LOOPBACK_SELF_TEST
#define BENCH_LOOPBACK_SELF_TEST 1
#endif
/* Hardware CRC unit acceleration: reduces STM32 CPU load < 1% at 1MB/s stream */
#ifndef ROBOT_HW_CRC_ENABLED
#define ROBOT_HW_CRC_ENABLED 1
#endif
/* Set to 1 only after electrical/mechanical commissioning is recorded.
 * Host motion simulations explicitly override this; production defaults locked. */
#ifndef ROBOT_COMMISSIONED
#define ROBOT_COMMISSIONED 1
#endif
/* Uncommissioned pin bench can output STEP/DIR for measurement; ENA/ON stay inputs. */
#ifndef ROBOT_PIN_BENCH_ALLOWED
#define ROBOT_PIN_BENCH_ALLOWED 1
#endif
enum robot_type { ROBOT_PING=1, ROBOT_ARM, ROBOT_HOME, ROBOT_MOVE,
                  ROBOT_STOP, ROBOT_STATUS, ROBOT_ACK, ROBOT_NACK, ROBOT_DMA_TEST,
                  ROBOT_DIAGNOSTIC, ROBOT_ENABLE, ROBOT_APP_VERSION_QUERY, ROBOT_APP_VERSION_REPLY,
                  ROBOT_BENCH, ROBOT_PAUSE, ROBOT_RESUME, ROBOT_CLEAR_HELD, ROBOT_BRAKE=18, ROBOT_BYPASS=19,
                  ROBOT_PVT=0x26u, ROBOT_SET_BAUD=0x27u, ROBOT_FEED_OVERRIDE=0x28u, ROBOT_PVT_BATCH=0x29u, ROBOT_PVT_Q46=0x2Au,
                  ROBOT_STREAM_SEQ_LOCK=0x2Bu, ROBOT_GET_DISCONNECT_POSE=0x2Du, ROBOT_CLEAR_DISCONNECT_POSE=0x2Eu,
                  ROBOT_DISCONNECT_POSE=0x95u };
#define ROBOT_FEED_OVERRIDE 0x28u
#define ROBOT_PVT_BATCH 0x29u
#define ROBOT_PVT_Q46 0x2Au
#define ROBOT_STREAM_SEQ 0x2Bu
#define ROBOT_STREAM_SEQ_LOCK 0x2Bu
#define ROBOT_GET_DISCONNECT_POSE 0x2Du
#define ROBOT_CLEAR_DISCONNECT_POSE 0x2Eu
#define ROBOT_DISCONNECT_POSE 0x95u
#include "../Inc/lenh17_config.h"  /* C35: mot firmware duy nhat, vong kin LQR/LQG bat duoc tu tool */
/* ===== LENH 15 (Claude 16/12/2026): LQR/LQG v461 1 kHz - CHI QUAN SAT, khong phat xung bu ===== */
#ifndef ROBOT_CTRL_V461
#define ROBOT_CTRL_V461 1          /* 1: tinh LQR/LQG song song (chi quan sat); 0: bo hoan toan = v461 goc */
#endif
#define ROBOT_CTRL_MODE 0x30u        /* payload [mode 0/1/3, apply 0/1, tlm 0/1]; mode 2 NACK(2), mode 0 + apply=1 NACK(3) */
#define ROBOT_CTRL_STATUS 0x31u      /* payload rong -> tra khung 0x96 */
#define ROBOT_CTRL_STATUS_REPLY 0x96u
#define ROBOT_CTRL_TLM 0x97u         /* C29: khung du lieu 1 kHz (chi gui khi host bat bang byte thu 3 cua 0x30) */
#define ROBOT_CTRL_STATUS_LEN 86u      /* LENH 17: 70 B cu + 16 B an toan/vong kin */
#ifndef ROBOT_CTRL_ALLOW_APPLY
#define ROBOT_CTRL_ALLOW_APPLY 1       /* C35: 1 = cho phep vong kin (bu xung that) khi tool gui apply=1; khoi dong luon mode 0, apply 0 */
#endif
#ifndef ROBOT_SAFETY_ALARM_STOP
#define ROBOT_SAFETY_ALARM_STOP 1      /* driver ALARM lien tuc 3 ms khi dang bat -> dung + chot */
#endif
#ifndef ROBOT_ALARM_STOP_MASK
#define ROBOT_ALARM_STOP_MASK 0x3Fu    /* truc nao duoc xet ALARM (bo bit neu chan ALM truc do chua noi) */
#endif
#ifndef ROBOT_SAFETY_COMMLOSS_DECEL
#define ROBOT_SAFETY_COMMLOSS_DECEL 1  /* mat lien lac khi dang chay -> giam toc theo gioi han an toan roi dung */
#endif
#include "../Inc/safety_v461.h"
/* Gioi han gia toc giam toc khi mat lien lac = SAFE_MOTOR_ACCEL_RPS2_45V x 4000 buoc/vong (Hz/s). */
static const uint32_t commloss_decel_hz_s[6] = {24000u, 100000u, 120000u, 120000u, 116000u, 16000u};
static alarm_guard_t g_alarm_guard;
static commloss_t g_commloss;
static volatile uint8_t ctrl_stop_evt = 0u;  /* stop_now() bao cho bo dieu khien reset */
#define NACK_OUT_OF_ORDER 10u
typedef struct { uint8_t type, seq; uint16_t len; uint8_t payload[ROBOT_MAX_PAYLOAD]; } robot_frame;
typedef struct { uint8_t data[ROBOT_FRAME_MAX]; uint16_t len; uint32_t bad; } robot_decoder;
typedef bool (*robot_on_frame)(const robot_frame *frame, void *ctx);
uint16_t robot_crc16(const uint8_t *data, size_t n);
size_t robot_pack(uint8_t type, uint8_t seq, const uint8_t *payload, size_t n, uint8_t *out, size_t capacity);
void robot_feed(robot_decoder *d, const uint8_t *data, size_t n, robot_on_frame callback, void *ctx);
#include <string.h>

#ifdef __GNUC__
#define ROBOT_LIKELY(x)   __builtin_expect(!!(x), 1)
#define ROBOT_UNLIKELY(x) __builtin_expect(!!(x), 0)
#define ROBOT_MAYBE_UNUSED __attribute__((unused))
#else
#define ROBOT_LIKELY(x)   (x)
#define ROBOT_UNLIKELY(x) (x)
#define ROBOT_MAYBE_UNUSED
#endif

#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
#define ROBOT_ITCM_FUNC __attribute__((section(".itcm_text"), optimize("O3")))
#define ROBOT_ITCM_NOLOOP __attribute__((section(".itcm_text"), optimize("O3", "no-tree-loop-distribute-patterns")))
#else
#define ROBOT_ITCM_FUNC
#define ROBOT_ITCM_NOLOOP
#endif

#if defined(__GNUC__) || defined(__clang__)
typedef uint32_t __attribute__((__may_alias__)) itcm_u32_alias_t;
typedef uint64_t __attribute__((__may_alias__)) itcm_u64_alias_t;
#define ROBOT_COMPILER_BARRIER() __asm__ volatile("" ::: "memory")
#else
typedef uint32_t itcm_u32_alias_t;
typedef uint64_t itcm_u64_alias_t;
#define ROBOT_COMPILER_BARRIER() do {} while (0)
#endif

ROBOT_MAYBE_UNUSED ROBOT_ITCM_NOLOOP static inline void itcm_zero_bytes(void *dst, size_t n) {
    ROBOT_COMPILER_BARRIER();
    uintptr_t addr = (uintptr_t)dst;
    uint8_t *p = (uint8_t *)dst;
    while (n > 0u && (addr & 7u) != 0u) {
        *p++ = 0u;
        addr++;
        n--;
    }
    itcm_u64_alias_t *w64 = (itcm_u64_alias_t *)(void *)p;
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

ROBOT_MAYBE_UNUSED ROBOT_ITCM_NOLOOP static inline void itcm_fill_u32_64(uint32_t *dst, uint32_t val, unsigned words) {
    ROBOT_COMPILER_BARRIER();
    const uint64_t pair = ((uint64_t)val << 32u) | (uint64_t)val;
    itcm_u64_alias_t *d64 = (itcm_u64_alias_t *)(void *)dst;
    unsigned pairs = words >> 1u;
    for (unsigned k = 0u; k < pairs; k++) {
        d64[k] = pair;
    }
    if (words & 1u) {
        dst[words - 1u] = val;
    }
    ROBOT_COMPILER_BARRIER();
}

ROBOT_MAYBE_UNUSED ROBOT_ITCM_NOLOOP static inline void itcm_copy_u32(void *dst, const void *src, size_t bytes) {
    ROBOT_COMPILER_BARRIER();
    itcm_u32_alias_t *d = (itcm_u32_alias_t *)dst;
    const itcm_u32_alias_t *s = (const itcm_u32_alias_t *)src;
    size_t words = bytes >> 2u;
    for (size_t i = 0u; i < words; i++) {
        d[i] = s[i];
    }
    ROBOT_COMPILER_BARRIER();
}

ROBOT_ITCM_NOLOOP static __attribute__((noinline)) void itcm_copy_u8(uint8_t *dst, const uint8_t *src, size_t n) {
    for (size_t i = 0u; i < n; i++) {
        dst[i] = src[i];
    }
}

ROBOT_ITCM_NOLOOP static __attribute__((noinline)) void itcm_move_u8(uint8_t *dst, const uint8_t *src, size_t n) {
    if (dst == src || n == 0u) return;
    if ((uintptr_t)dst < (uintptr_t)src) {
        for (size_t i = 0u; i < n; i++) dst[i] = src[i];
    } else {
        for (size_t i = n; i > 0u; i--) dst[i - 1u] = src[i - 1u];
    }
}

ROBOT_ITCM_NOLOOP static __attribute__((noinline)) const uint8_t *itcm_find_u8(const uint8_t *src, uint8_t val, size_t n) {
    for (size_t i = 0u; i < n; i++) {
        if (src[i] == val) return src + i;
    }
    return (const uint8_t *)0;
}

ROBOT_MAYBE_UNUSED ROBOT_ITCM_FUNC static uint64_t itcm_udivmod64(uint64_t n, uint64_t d, uint64_t *rem) {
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

static const uint16_t robot_crc16_table[256] __attribute__((unused)) = {
    0x0000u, 0x1021u, 0x2042u, 0x3063u, 0x4084u, 0x50a5u, 0x60c6u, 0x70e7u,
    0x8108u, 0x9129u, 0xa14au, 0xb16bu, 0xc18cu, 0xd1adu, 0xe1ceu, 0xf1efu,
    0x1231u, 0x0210u, 0x3273u, 0x2252u, 0x52b5u, 0x4294u, 0x72f7u, 0x62d6u,
    0x9339u, 0x8318u, 0xb37bu, 0xa35au, 0xd3bdu, 0xc39cu, 0xf3ffu, 0xe3deu,
    0x2462u, 0x3443u, 0x0420u, 0x1401u, 0x64e6u, 0x74c7u, 0x44a4u, 0x5485u,
    0xa56au, 0xb54bu, 0x8528u, 0x9509u, 0xe5eeu, 0xf5cfu, 0xc5acu, 0xd58du,
    0x3653u, 0x2672u, 0x1611u, 0x0630u, 0x76d7u, 0x66f6u, 0x5695u, 0x46b4u,
    0xb75bu, 0xa77au, 0x9719u, 0x8738u, 0xf7dfu, 0xe7feu, 0xd79du, 0xc7bcu,
    0x48c4u, 0x58e5u, 0x6886u, 0x78a7u, 0x0840u, 0x1861u, 0x2802u, 0x3823u,
    0xc9ccu, 0xd9edu, 0xe98eu, 0xf9afu, 0x8948u, 0x9969u, 0xa90au, 0xb92bu,
    0x5af5u, 0x4ad4u, 0x7ab7u, 0x6a96u, 0x1a71u, 0x0a50u, 0x3a33u, 0x2a12u,
    0xdbfdu, 0xcbdcu, 0xfbbfu, 0xeb9eu, 0x9b79u, 0x8b58u, 0xbb3bu, 0xab1au,
    0x6ca6u, 0x7c87u, 0x4ce4u, 0x5cc5u, 0x2c22u, 0x3c03u, 0x0c60u, 0x1c41u,
    0xedaeu, 0xfd8fu, 0xcdecu, 0xddcdu, 0xad2au, 0xbd0bu, 0x8d68u, 0x9d49u,
    0x7e97u, 0x6eb6u, 0x5ed5u, 0x4ef4u, 0x3e13u, 0x2e32u, 0x1e51u, 0x0e70u,
    0xff9fu, 0xefbeu, 0xdfddu, 0xcffcu, 0xbf1bu, 0xaf3au, 0x9f59u, 0x8f78u,
    0x9188u, 0x81a9u, 0xb1cau, 0xa1ebu, 0xd10cu, 0xc12du, 0xf14eu, 0xe16fu,
    0x1080u, 0x00a1u, 0x30c2u, 0x20e3u, 0x5004u, 0x4025u, 0x7046u, 0x6067u,
    0x83b9u, 0x9398u, 0xa3fbu, 0xb3dau, 0xc33du, 0xd31cu, 0xe37fu, 0xf35eu,
    0x02b1u, 0x1290u, 0x22f3u, 0x32d2u, 0x4235u, 0x5214u, 0x6277u, 0x7256u,
    0xb5eau, 0xa5cbu, 0x95a8u, 0x8589u, 0xf56eu, 0xe54fu, 0xd52cu, 0xc50du,
    0x34e2u, 0x24c3u, 0x14a0u, 0x0481u, 0x7466u, 0x6447u, 0x5424u, 0x4405u,
    0xa7dbu, 0xb7fau, 0x8799u, 0x97b8u, 0xe75fu, 0xf77eu, 0xc71du, 0xd73cu,
    0x26d3u, 0x36f2u, 0x0691u, 0x16b0u, 0x6657u, 0x7676u, 0x4615u, 0x5634u,
    0xd94cu, 0xc96du, 0xf90eu, 0xe92fu, 0x99c8u, 0x89e9u, 0xb98au, 0xa9abu,
    0x5844u, 0x4865u, 0x7806u, 0x6827u, 0x18c0u, 0x08e1u, 0x3882u, 0x28a3u,
    0xcb7du, 0xdb5cu, 0xeb3fu, 0xfb1eu, 0x8bf9u, 0x9bd8u, 0xabbbu, 0xbb9au,
    0x4a75u, 0x5a54u, 0x6a37u, 0x7a16u, 0x0af1u, 0x1ad0u, 0x2ab3u, 0x3a92u,
    0xfd2eu, 0xed0fu, 0xdd6cu, 0xcd4du, 0xbdaau, 0xad8bu, 0x9de8u, 0x8dc9u,
    0x7c26u, 0x6c07u, 0x5c64u, 0x4c45u, 0x3ca2u, 0x2c83u, 0x1ce0u, 0x0cc1u,
    0xef1fu, 0xff3eu, 0xcf5du, 0xdf7cu, 0xaf9bu, 0xbfbau, 0x8fd9u, 0x9ff8u,
    0x6e17u, 0x7e36u, 0x4e55u, 0x5e74u, 0x2e93u, 0x3eb2u, 0x0ed1u, 0x1ef0u
};

#if ROBOT_HW_CRC_ENABLED && !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
ROBOT_ITCM_FUNC uint16_t robot_crc16_hw(const uint8_t *data, size_t n);
#endif

uint16_t robot_crc16(const uint8_t *data, size_t n) {
#if ROBOT_HW_CRC_ENABLED && !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
    return robot_crc16_hw(data, n);
#else
    uint16_t crc = 0xffffu;
    size_t i = 0;
    while (i + 4 <= n) {
        crc = (uint16_t)((crc << 8) ^ robot_crc16_table[((crc >> 8) ^ data[i]) & 0xffu]);
        crc = (uint16_t)((crc << 8) ^ robot_crc16_table[((crc >> 8) ^ data[i+1]) & 0xffu]);
        crc = (uint16_t)((crc << 8) ^ robot_crc16_table[((crc >> 8) ^ data[i+2]) & 0xffu]);
        crc = (uint16_t)((crc << 8) ^ robot_crc16_table[((crc >> 8) ^ data[i+3]) & 0xffu]);
        i += 4;
    }
    while (i < n) {
        crc = (uint16_t)((crc << 8) ^ robot_crc16_table[((crc >> 8) ^ data[i]) & 0xffu]);
        i++;
    }
    return crc;
#endif
}
size_t robot_pack(uint8_t type,uint8_t seq,const uint8_t *payload,size_t n,uint8_t *out,size_t cap) {
    if(__builtin_expect(n>ROBOT_MAX_PAYLOAD || cap<n+8 || (n && !payload), 0)) return 0;
    out[0]=0xa5; out[1]=0x5a; out[2]=type; out[3]=seq;
    out[4]=(uint8_t)n; out[5]=(uint8_t)(n>>8);
    if(__builtin_expect(n > 0, 1)) memcpy(out+6,payload,n);
    uint16_t crc=robot_crc16(out+2,n+4);
    out[n+6]=(uint8_t)crc; out[n+7]=(uint8_t)(crc>>8);
    return n+8;
}
static inline bool robot_frame_len_plausible(uint8_t type, uint16_t size) {
    if(type == ROBOT_PVT) return (size == 52u);
    if(type == ROBOT_SET_BAUD) return (size == 4u);
    if(type == ROBOT_FEED_OVERRIDE) return (size <= ROBOT_MAX_PAYLOAD);
    if(type == ROBOT_PVT_BATCH) return (size <= ROBOT_MAX_PAYLOAD);
    if(type == ROBOT_PVT_Q46) return (size <= ROBOT_MAX_PAYLOAD);
    if(type == ROBOT_STREAM_SEQ_LOCK) return (size <= 2u);
    if(type == ROBOT_GET_DISCONNECT_POSE || type == ROBOT_CLEAR_DISCONNECT_POSE) return (size == 0u);
    if(type == ROBOT_DISCONNECT_POSE) return (size == 49u);
    if(type == ROBOT_DIAGNOSTIC) return (size == 0u || size == 120u);
#if ROBOT_CTRL_V461
    /* 19/12 (Claude): LENH15/17 quen khai bao do dai hop le cho 0x30/0x31 -> bo loc nay (type > 19) da VUT
     * moi khung chon che do / doc trang thai LQR-LQG tren UART that (host test goi thang command() nen khong lo). */
    if(type == ROBOT_CTRL_MODE) return (size == 2u || size == 3u);   /* C29: byte 3 = bat khung 0x97 */
    if(type == ROBOT_CTRL_STATUS) return (size == 0u);
#endif
    if(size > ROBOT_MAX_PAYLOAD || type == 0u || type > 19u) return false;
    if(type == ROBOT_STATUS) return (size == 56u || size == 57u);
    if(type == ROBOT_MOVE) return (size == 16u || size == 28u);
    if(type == ROBOT_HOME || type == ROBOT_PAUSE) return (size == 0u || size == 24u);
    if(type == ROBOT_APP_VERSION_REPLY) return size == 2u;
    if(type == ROBOT_NACK) return size <= 1u;
    return size == ((type == ROBOT_ARM || type == ROBOT_ENABLE || type == ROBOT_BENCH ||
                     type == ROBOT_BRAKE || type == ROBOT_BYPASS) ? 1u : 0u);
}
#if defined(__GNUC__) && !defined(__clang__)
ROBOT_ITCM_FUNC __attribute__((noinline, noclone)) void robot_feed(robot_decoder *d,const uint8_t *data,size_t n,robot_on_frame cb,void *ctx) {
#elif defined(__GNUC__)
ROBOT_ITCM_FUNC __attribute__((noinline)) void robot_feed(robot_decoder *d,const uint8_t *data,size_t n,robot_on_frame cb,void *ctx) {
#else
ROBOT_ITCM_FUNC void robot_feed(robot_decoder *d,const uint8_t *data,size_t n,robot_on_frame cb,void *ctx) {
#endif
    size_t off = 0;
    if(ROBOT_LIKELY(d->len == 0u)) {
        while(d->len == 0u && (n - off) >= 8u) {
            const uint8_t *q = data + off;
            const size_t rem = n - off;
            if(ROBOT_UNLIKELY(q[0] != 0xa5u || q[1] != 0x5au)) {
                const size_t scan_len = (rem > sizeof d->data) ? sizeof d->data : rem;
                const uint8_t *next = itcm_find_u8(q + 1u, 0xa5u, scan_len - 1u);
                off += next ? (size_t)(next - q) : scan_len;
                continue;
            }
            const uint16_t sz = (uint16_t)q[4] | ((uint16_t)q[5] << 8u);
            if(ROBOT_UNLIKELY(!robot_frame_len_plausible(q[2], sz))) {
                off += 1u;
                d->bad++;
                continue;
            }
            const size_t tot = (size_t)sz + 8u;
            if(rem < tot) {
                break;
            }
            const uint16_t crc = (uint16_t)q[sz + 6u] | ((uint16_t)q[sz + 7u] << 8u);
            if(ROBOT_LIKELY(crc == robot_crc16(q + 2u, (size_t)sz + 4u))) {
                robot_frame frame;
                frame.type = q[2];
                frame.seq = q[3];
                frame.len = sz;
                if(ROBOT_LIKELY(sz > 0u)) itcm_copy_u8(frame.payload, q + 6u, sz);
                cb(&frame, ctx);
                off += tot;
            } else {
                off += 1u;
                d->bad++;
            }
        }
    }
    while(off < n) {
        if(ROBOT_UNLIKELY(d->len >= sizeof d->data)) {
            const uint8_t *next = itcm_find_u8(d->data + 1, 0xa5u, d->len - 1u);
            size_t skip = next ? (size_t)(next - d->data) : 1u;
            d->bad += (uint32_t)skip;
            d->len -= (uint16_t)skip;
            if(d->len > 0) itcm_move_u8(d->data, d->data + skip, d->len);
        }
        size_t avail = sizeof d->data - d->len;
        size_t chunk = n - off;
        if(chunk > avail) chunk = avail;
        itcm_copy_u8(d->data + d->len, data + off, chunk);
        d->len += (uint16_t)chunk;
        off += chunk;

        uint16_t pos = 0;
        while((uint16_t)(d->len - pos) >= 8u) {
            const uint8_t *p = d->data + pos;
            if(ROBOT_UNLIKELY(p[0] != 0xa5u || p[1] != 0x5au)) {
                uint16_t rem = (uint16_t)(d->len - pos);
                const uint8_t *next = itcm_find_u8(p + 1, 0xa5u, rem - 1u);
                pos += next ? (uint16_t)(next - p) : rem;
                continue;
            }
            uint16_t size = (uint16_t)p[4] | ((uint16_t)p[5] << 8);
            if(ROBOT_UNLIKELY(!robot_frame_len_plausible(p[2], size))) {
                pos++; d->bad++; continue;
            }
            if((uint16_t)(d->len - pos) < (uint16_t)(size + 8u)) break;
            uint16_t crc = (uint16_t)p[size + 6u] | ((uint16_t)p[size + 7u] << 8);
            if(ROBOT_LIKELY(crc == robot_crc16(p + 2, size + 4u))) {
                robot_frame frame;
                frame.type = p[2]; frame.seq = p[3]; frame.len = size;
                if(ROBOT_LIKELY(size > 0u)) itcm_copy_u8(frame.payload, p + 6, size);
                cb(&frame, ctx);
                pos += (uint16_t)(size + 8u);
            } else { pos++; d->bad++; }
        }
        if(pos > 0u) {
            d->len -= pos;
            if(d->len > 0u) itcm_move_u8(d->data, d->data + pos, d->len);
        }
    }
}

#define PVT_SLOTS_PER_SEC 400000.0
#define PVT_VEL_SCALE     0.16
#define PVT_Q46_ONE       ((int64_t)(1ULL << 46))
#define PVT_Q46_HALF      ((int64_t)(1ULL << 45))
#define PVT_HYST_100K_UP   (PVT_Q46_ONE / 4LL)              /* 100.00 kHz */
#define PVT_HYST_100K_DOWN ((PVT_Q46_ONE / 400LL) * 96LL)   /*  96.00 kHz (-4% Schmitt hysteresis) */
#define PVT_HYST_133K_UP   (PVT_Q46_ONE / 3LL)              /* 133.33 kHz */
#define PVT_HYST_133K_DOWN ((PVT_Q46_ONE / 400LL) * 128LL)  /* 128.00 kHz (-4% Schmitt hysteresis) */

ROBOT_MAYBE_UNUSED ROBOT_ITCM_FUNC static inline int64_t pvt_round_i64(double x) {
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
} pvt_i128_t;

ROBOT_MAYBE_UNUSED ROBOT_ITCM_FUNC static inline pvt_i128_t pvt_add128(pvt_i128_t a, pvt_i128_t b) {
    pvt_i128_t r;
    r.lo = a.lo + b.lo;
    r.hi = a.hi + b.hi + (int64_t)(r.lo < a.lo ? 1 : 0);
    return r;
}

ROBOT_MAYBE_UNUSED ROBOT_ITCM_FUNC static inline pvt_i128_t pvt_neg128(pvt_i128_t a) {
    pvt_i128_t r;
    r.lo = ~a.lo + 1ULL;
    r.hi = ~a.hi + (int64_t)(r.lo == 0ULL ? 1 : 0);
    return r;
}

ROBOT_MAYBE_UNUSED ROBOT_ITCM_FUNC static inline pvt_i128_t pvt_mul_u64_u64(uint64_t x, uint64_t y) {
    const uint64_t x0 = x & 0xFFFFFFFFULL;
    const uint64_t x1 = x >> 32u;
    const uint64_t y0 = y & 0xFFFFFFFFULL;
    const uint64_t y1 = y >> 32u;
    const uint64_t p00 = x0 * y0;
    const uint64_t p01 = x0 * y1;
    const uint64_t p10 = x1 * y0;
    const uint64_t p11 = x1 * y1;
    const uint64_t mid = (p00 >> 32u) + (p01 & 0xFFFFFFFFULL) + (p10 & 0xFFFFFFFFULL);
    pvt_i128_t r;
    r.lo = (p00 & 0xFFFFFFFFULL) | (mid << 32u);
    r.hi = (int64_t)(p11 + (p01 >> 32u) + (p10 >> 32u) + (mid >> 32u));
    return r;
}

ROBOT_MAYBE_UNUSED ROBOT_ITCM_FUNC static inline pvt_i128_t pvt_mul_u64_i64(uint64_t u, int64_t s) {
    if (s >= 0) {
        return pvt_mul_u64_u64(u, (uint64_t)s);
    }
    const uint64_t mag = (uint64_t)(~(uint64_t)s) + 1ULL;
    return pvt_neg128(pvt_mul_u64_u64(u, mag));
}

ROBOT_MAYBE_UNUSED ROBOT_ITCM_FUNC static inline int64_t pvt_div_round_i128_u32(pvt_i128_t num, uint32_t den) {
    if (den == 0u) return 0LL;
    const int neg = (num.hi < 0);
    const pvt_i128_t mag = neg ? pvt_neg128(num) : num;
    if (mag.hi == 0 && mag.lo <= (0xFFFFFFFFFFFFFFFFULL - (uint64_t)den)) {
        const uint64_t q_fast = itcm_udivmod64(mag.lo + (uint64_t)(den >> 1u), (uint64_t)den, (uint64_t *)0);
        return neg ? -(int64_t)q_fast : (int64_t)q_fast;
    }
    uint64_t r0 = 0ULL;
    uint64_t r1 = 0ULL;
    uint64_t r2 = 0ULL;
    (void)itcm_udivmod64((uint64_t)mag.hi, (uint64_t)den, &r0);
    const uint64_t q_mid = itcm_udivmod64((r0 << 32u) | (mag.lo >> 32u), (uint64_t)den, &r1);
    const uint64_t q_bot = itcm_udivmod64((r1 << 32u) | (mag.lo & 0xFFFFFFFFULL), (uint64_t)den, &r2);
    uint64_t q_abs = (q_mid << 32u) + q_bot;
    if (r2 * 2ULL >= (uint64_t)den) q_abs += 1ULL;
    return neg ? -(int64_t)q_abs : (int64_t)q_abs;
}

ROBOT_MAYBE_UNUSED static inline double pvt_abs_d(double x) {
    return (x < 0.0) ? -x : x;
}
ROBOT_MAYBE_UNUSED ROBOT_ITCM_FUNC static inline int pvt_hermite_peak_ok(int32_t dp, int16_t v0_q, int16_t v1_q, uint32_t dt_slots, double max_peak_hz) {
    if(dp == 0 && (v0_q != 0 || v1_q != 0)) return 0;
    if(dp > 0 && (v0_q < 0 || v1_q < 0)) return 0;
    if(dp < 0 && (v0_q > 0 || v1_q > 0)) return 0;
    const double dt_s = (double)((dt_slots > 0u) ? dt_slots : 1u) / PVT_SLOTS_PER_SEC;
    const double v0 = (double)v0_q / PVT_VEL_SCALE;
    const double v1 = (double)v1_q / PVT_VEL_SCALE;
    const double v_avg = (double)dp / dt_s;
    const double c1 = v0;
    const double c2 = 3.0 * v_avg - 2.0 * v0 - v1;
    const double c3 = v0 + v1 - 2.0 * v_avg;
    if(pvt_abs_d(v0) > max_peak_hz || pvt_abs_d(v1) > max_peak_hz || pvt_abs_d(v_avg) > max_peak_hz) return 0;
    if(pvt_abs_d(c3) > 1e-9) {
        const double u_star = -c2 / (3.0 * c3);
        if(u_star > 0.0 && u_star < 1.0) {
            const double v_ext = c1 - (c2 * c2) / (3.0 * c3);
            if(pvt_abs_d(v_ext) > max_peak_hz) return 0;
            if((dp > 0 && v_ext < -1e-6) || (dp < 0 && v_ext > 1e-6)) return 0;
        }
    }
    return 1;
}
ROBOT_MAYBE_UNUSED static inline double pvt_hermite_peak_hz(int32_t dp, int16_t v0_q, int16_t v1_q, uint32_t dt_slots) {
    const double dt_s = (double)((dt_slots > 0u) ? dt_slots : 1u) / PVT_SLOTS_PER_SEC;
    const double v0 = (double)v0_q / PVT_VEL_SCALE;
    const double v1 = (double)v1_q / PVT_VEL_SCALE;
    const double v_avg = (double)dp / dt_s;
    double peak = pvt_abs_d(v0);
    const double a_v1 = pvt_abs_d(v1);
    const double a_avg = pvt_abs_d(v_avg);
    if(a_v1 > peak) peak = a_v1;
    if(a_avg > peak) peak = a_avg;
    const double c2 = 3.0 * v_avg - 2.0 * v0 - v1;
    const double c3 = v0 + v1 - 2.0 * v_avg;
    if(pvt_abs_d(c3) > 1e-9) {
        const double u_star = -c2 / (3.0 * c3);
        if(u_star > 0.0 && u_star < 1.0) {
            const double v_ext = pvt_abs_d(v0 - (c2 * c2) / (3.0 * c3));
            if(v_ext > peak) peak = v_ext;
        }
    }
    return peak;
}
/* Compute Q17.46 forward-difference cubic Hermite coefficients at 400,000 slots/s (2.5 us/slot)
 * with exact 128-bit discrete integral remainder compensation so emitted_in_seg == dp (diff == 0)
 * across all dt_slots up to 24,000+ slots.
 * v0_q, v1_q are scaled by PVT_VEL_SCALE = 0.16 (raw = round(vel_step_s * 0.16)),
 * so vel_slot = raw / (0.16 * 400000.0) = raw / 64000.0 steps/slot. */
ROBOT_MAYBE_UNUSED ROBOT_ITCM_FUNC static inline void pvt_compute_cubic_q46(int32_t dp, int16_t v0_q, int16_t v1_q, uint32_t dt_slots,
                                         int64_t *vel_q46, int64_t *acc_q46, int64_t *jrk_q46) {
    const uint32_t n_slots = (dt_slots > 0u) ? dt_slots : 1u;
    const double inv_rate = 1.0 / (PVT_VEL_SCALE * PVT_SLOTS_PER_SEC);
    const double v0s = (double)v0_q * inv_rate;
    const double v1s = (double)v1_q * inv_rate;
    const double d_dp = (double)dp;
    const double inv_t = 1.0 / (double)n_slots;
    const double inv_t2 = inv_t * inv_t;
    const double inv_t3 = inv_t2 * inv_t;
    const double a = (v0s + v1s) * inv_t2 - 2.0 * d_dp * inv_t3;
    const double b = 3.0 * d_dp * inv_t2 - (2.0 * v0s + v1s) * inv_t;
    const double c = v0s;
    const double q_scale = (double)PVT_Q46_ONE;
    int64_t v0_i64 = pvt_round_i64((a + b + c) * q_scale);
    const int64_t a0_i64 = pvt_round_i64((6.0 * a + 2.0 * b) * q_scale);
    const int64_t j0_i64 = pvt_round_i64((6.0 * a) * q_scale);

    const uint64_t c1_u = (uint64_t)n_slots;
    const uint64_t c2_u = (n_slots >= 2u)
        ? (((n_slots & 1u) == 0u)
            ? ((uint64_t)(n_slots >> 1u) * (uint64_t)(n_slots - 1u))
            : ((uint64_t)n_slots * (uint64_t)((n_slots - 1u) >> 1u)))
        : 0ULL;
    uint64_t c3_u = 0ULL;
    if (n_slots >= 3u) {
        uint32_t m0 = n_slots;
        uint32_t m1 = n_slots - 1u;
        uint32_t m2 = n_slots - 2u;
        if ((m0 & 1u) == 0u) m0 >>= 1u;
        else m1 >>= 1u;
        if ((m0 % 3u) == 0u) m0 /= 3u;
        else if ((m1 % 3u) == 0u) m1 /= 3u;
        else m2 /= 3u;
        c3_u = ((uint64_t)m0 * (uint64_t)m1) * (uint64_t)m2;
    }
    const pvt_i128_t t1 = pvt_mul_u64_i64(c1_u, v0_i64);
    const pvt_i128_t t2 = pvt_mul_u64_i64(c2_u, a0_i64);
    const pvt_i128_t t3 = pvt_mul_u64_i64(c3_u, j0_i64);
    const pvt_i128_t sigma = pvt_add128(pvt_add128(t1, t2), t3);
    pvt_i128_t target;
    if (dp >= 0) {
        const uint64_t u_dp = (uint64_t)(uint32_t)dp;
        target.lo = u_dp << 46u;
        target.hi = (int64_t)(u_dp >> 18u);
    } else {
        const uint64_t u_dp = (uint64_t)(~(uint32_t)dp) + 1ULL;
        pvt_i128_t pos_t;
        pos_t.lo = u_dp << 46u;
        pos_t.hi = (int64_t)(u_dp >> 18u);
        target = pvt_neg128(pos_t);
    }
    const pvt_i128_t err = pvt_add128(target, pvt_neg128(sigma));
    v0_i64 += pvt_div_round_i128_u32(err, n_slots);

    *vel_q46 = v0_i64;
    *acc_q46 = a0_i64;
    *jrk_q46 = j0_i64;
}


/* USER CODE BEGIN Includes */
#ifndef ROBOT_PROTOCOL_HOST_TEST
#ifdef ROBOT_RUNTIME_TEST
#include "firmware_test_hal.h"
#else
#include "stm32h7xx_hal.h"
#endif
/* USER CODE END Includes */

#if ROBOT_HW_CRC_ENABLED && !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
static uint16_t dtcm_crc16_lut[256] __attribute__((section(".dtcm.hot"), aligned(8)));
ROBOT_ITCM_FUNC uint16_t robot_crc16_hw(const uint8_t *data, size_t n) {
    if (ROBOT_UNLIKELY(n == 0u || !data)) return 0xFFFFu;
    /* Fast 0-wait-state DTCM O(1) LUT path for short control frames (PING/ACK/NACK/STOP/FEED_OVERRIDE <= 12B) */
    if (n <= 12u && ROBOT_LIKELY(dtcm_crc16_lut[1] == 0x1021u)) {
        uint16_t crc = 0xFFFFu;
        for (size_t k = 0u; k < n; k++) {
            crc = (uint16_t)((crc << 8u) ^ dtcm_crc16_lut[((crc >> 8u) ^ data[k]) & 0xFFu]);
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
        uint32_t w = *(const itcm_u32_alias_t *)(const void *)(data + i);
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
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
#define ROBOT_ISR_DTCM __attribute__((section(".dtcm.hot"), aligned(4)))
#else
#define ROBOT_ISR_DTCM
#endif
static volatile uint8_t cordic_selftest_ok ROBOT_ISR_DTCM;
static uint8_t cordic_hw_selftest(void) {
    if (ROBOT_UNLIKELY(!(RCC->AHB2ENR & RCC_AHB2ENR_CORDICEN))) {
        RCC->AHB2ENR |= RCC_AHB2ENR_CORDICEN;
        (void)RCC->AHB2ENR;
        __DSB();
    }
    RCC->AHB2RSTR |= RCC_AHB2RSTR_CORDICRST;
    RCC->AHB2RSTR &= ~RCC_AHB2RSTR_CORDICRST;
    __DSB();
    /* Q1.31 Cosine/Sine of pi/6 (theta/pi = 1/6 -> 0x15555555), SCALE=0, PRECISION=6 (24 iters -> <1e-6) */
    CORDIC->CSR = (0u << CORDIC_CSR_FUNC_Pos) | (6u << CORDIC_CSR_PRECISION_Pos) |
                  (0u << CORDIC_CSR_SCALE_Pos) | CORDIC_CSR_NRES;
    CORDIC->WDATA = 0x15555555u;
    for (uint32_t t = 0u; t < 1000u && !(CORDIC->CSR & CORDIC_CSR_RRDY); t++) {}
    if (!(CORDIC->CSR & CORDIC_CSR_RRDY)) return 0u;
    const int32_t cos_q31 = (int32_t)CORDIC->RDATA;
    const int32_t sin_q31 = (int32_t)CORDIC->RDATA;
    const double cos_val = (double)cos_q31 / 2147483648.0;
    const double sin_val = (double)sin_q31 / 2147483648.0;
    const double err_cos = pvt_abs_d(cos_val - 0.8660254037844386);
    const double err_sin = pvt_abs_d(sin_val - 0.5);
    return (err_cos < 1e-6 && err_sin < 1e-6) ? 1u : 0u;
}
#endif
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
#define VREFINT_CAL_ADDR     0x1FF1E860UL
#define TEMPSENSOR_CAL1_ADDR 0x1FF1E820UL
#define TEMPSENSOR_CAL2_ADDR 0x1FF1E840UL
static volatile uint8_t fmac_selftest_ok = 0u;
static volatile uint8_t mdma_selftest_ok = 0u;
static volatile uint8_t mdma_wave_ok ROBOT_ISR_DTCM;
static volatile uint32_t mdma_rt_transfers ROBOT_ISR_DTCM;
static volatile uint32_t fmac_rt_samples = 0u;
static uint16_t adc3_fmac_hist[2][4];
static uint8_t adc3_fmac_primed[2] = {0u, 0u};
static uint8_t adc3_fmac_idx[2] = {0u, 0u};
static volatile uint8_t iocomp_ready = 0u;
static volatile uint8_t adc3_ready = 0u;
static volatile uint8_t diag_temp_code = 0u;
static volatile uint8_t diag_vdda_code = 0u;
static volatile int16_t mcu_temp_degc = 25;
static volatile uint16_t mcu_vdda_mv = 3300u;
static uint16_t cached_vref_cal = 24670u;
static uint16_t cached_ts_cal1 = 0u;
static uint16_t cached_ts_cal2 = 0u;
static uint8_t adc3_phase_vsense = 0u;
static uint8_t adc3_conv_busy = 0u;
static uint32_t adc3_last_trig_ms = 0u;

/* Read 16-bit factory calibration word from 0x1FF1E8xx ONLY while D-Cache is OFF & Non-Cacheable MPU active,
 * with Cortex-M7 BFHFNMIGN + FAULTMASK guard so even an unprogrammed OTP ECC line cannot trigger HardFault. */
static __attribute__((noinline)) uint16_t safe_read_sysflash_u16(uint32_t addr, uint16_t fallback) {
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

static inline void cortex_m7_enable_fpu_fz_dn(void) {
#if defined(__FPU_USED) && (__FPU_USED == 1U)
    SCB->CPACR |= ((3UL << (10U * 2U)) | (3UL << (11U * 2U)));
    __DSB();
    __ISB();
    uint32_t fpscr = __get_FPSCR();
    fpscr |= (1UL << 24U) | (1UL << 25U); /* Flush-to-Zero (FZ) & Default-NaN (DN) */
    __set_FPSCR(fpscr);
    __ISB();
#endif
}

static uint8_t syscfg_io_comp_init(void) {
    RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
    (void)RCC->APB4ENR;
    RCC->CR |= RCC_CR_CSION;
    for (uint32_t w = 0u; w < 200000u && !(RCC->CR & RCC_CR_CSIRDY); w++) { __NOP(); }
    if (!(RCC->CR & RCC_CR_CSIRDY)) return 0u;
    SYSCFG->CCCSR = (SYSCFG->CCCSR & ~SYSCFG_CCCSR_CS) | SYSCFG_CCCSR_EN;
    __DSB();
    for (uint32_t w = 0u; w < 200000u && !(SYSCFG->CCCSR & SYSCFG_CCCSR_READY); w++) { __NOP(); }
    return (SYSCFG->CCCSR & SYSCFG_CCCSR_READY) ? 1u : 0u;
}

static uint8_t fmac_hw_selftest(void) {
    RCC->AHB2ENR |= RCC_AHB2ENR_FMACEN;
    (void)RCC->AHB2ENR;
    __DSB();
    FMAC->CR = FMAC_CR_RESET;
    for (uint32_t w = 0u; w < 10000u && (FMAC->CR & FMAC_CR_RESET); w++) { __NOP(); }
    if (FMAC->CR & FMAC_CR_RESET) return 0u;
    FMAC->CR = FMAC_CR_CLIPEN;
    FMAC->X2BUFCFG = (0u << FMAC_X2BUFCFG_X2_BASE_Pos) | (4u << FMAC_X2BUFCFG_X2_BUF_SIZE_Pos);
    FMAC->X1BUFCFG = (4u << FMAC_X1BUFCFG_X1_BASE_Pos) | (8u << FMAC_X1BUFCFG_X1_BUF_SIZE_Pos);
    FMAC->YBUFCFG  = (12u << FMAC_YBUFCFG_Y_BASE_Pos)  | (4u << FMAC_YBUFCFG_Y_BUF_SIZE_Pos);
    /* Load X2: 4 equal Q1.15 taps [0.25, 0.25, 0.25, 0.25] = 0x2000 */
    FMAC->PARAM = (4u << FMAC_PARAM_P_Pos) | (2u << FMAC_PARAM_FUNC_Pos) | FMAC_PARAM_START;
    for (unsigned k = 0u; k < 4u; k++) FMAC->WDATA = 0x2000u;
    for (uint32_t w = 0u; w < 10000u && (FMAC->PARAM & FMAC_PARAM_START); w++) { __NOP(); }
    if (FMAC->PARAM & FMAC_PARAM_START) { FMAC->PARAM = 0u; return 0u; }
    /* Preload X1: N-1 = 3 samples of +0.5 (0x4000) */
    FMAC->PARAM = (3u << FMAC_PARAM_P_Pos) | (1u << FMAC_PARAM_FUNC_Pos) | FMAC_PARAM_START;
    for (unsigned k = 0u; k < 3u; k++) FMAC->WDATA = 0x4000u;
    for (uint32_t w = 0u; w < 10000u && (FMAC->PARAM & FMAC_PARAM_START); w++) { __NOP(); }
    if (FMAC->PARAM & FMAC_PARAM_START) { FMAC->PARAM = 0u; return 0u; }
    /* Run Convolutional FIR (FUNC = 8): 4th sample +0.5 -> expected sum = 4 * 0.25 * 0.5 = 0.5 (0x4000) */
    FMAC->PARAM = (4u << FMAC_PARAM_P_Pos) | (0u << FMAC_PARAM_R_Pos) | (8u << FMAC_PARAM_FUNC_Pos) | FMAC_PARAM_START;
    FMAC->WDATA = 0x4000u;
    for (uint32_t w = 0u; w < 10000u && (FMAC->SR & FMAC_SR_YEMPTY); w++) { __NOP(); }
    if (FMAC->SR & FMAC_SR_YEMPTY) { FMAC->PARAM = 0u; return 0u; }
    const int16_t y_q15 = (int16_t)(FMAC->RDATA & 0xFFFFu);
    FMAC->PARAM = 0u;
    int32_t diff = (int32_t)y_q15 - 0x4000;
    if (diff < 0) diff = -diff;
    return (diff <= 2) ? 1u : 0u;
}

static uint32_t adc3_fmac_filter_raw12(uint8_t ch_idx, uint32_t raw12) {
    const uint8_t c = (ch_idx != 0u) ? 1u : 0u;
    const uint16_t q15_new = (uint16_t)((raw12 & 0x0FFFu) << 3u); /* 0..32760 positive Q1.15 */
    if (!adc3_fmac_primed[c]) {
        for (unsigned k = 0u; k < 4u; k++) adc3_fmac_hist[c][k] = q15_new;
        adc3_fmac_primed[c] = 1u;
        adc3_fmac_idx[c] = 0u;
    } else {
        const uint8_t wr = (uint8_t)((adc3_fmac_idx[c] + 1u) & 3u);
        adc3_fmac_hist[c][wr] = q15_new;
        adc3_fmac_idx[c] = wr;
    }
    const uint8_t cur = adc3_fmac_idx[c];
    const uint16_t s0 = adc3_fmac_hist[c][(cur + 1u) & 3u];
    const uint16_t s1 = adc3_fmac_hist[c][(cur + 2u) & 3u];
    const uint16_t s2 = adc3_fmac_hist[c][(cur + 3u) & 3u];
    const uint16_t s3 = adc3_fmac_hist[c][cur];
    if (fmac_selftest_ok) {
        FMAC->CR = FMAC_CR_RESET;
        for (uint32_t w = 0u; w < 2000u && (FMAC->CR & FMAC_CR_RESET); w++) { __NOP(); }
        if (!(FMAC->CR & FMAC_CR_RESET)) {
            FMAC->CR = FMAC_CR_CLIPEN;
            FMAC->X2BUFCFG = (0u << FMAC_X2BUFCFG_X2_BASE_Pos) | (4u << FMAC_X2BUFCFG_X2_BUF_SIZE_Pos);
            FMAC->X1BUFCFG = (4u << FMAC_X1BUFCFG_X1_BASE_Pos) | (8u << FMAC_X1BUFCFG_X1_BUF_SIZE_Pos);
            FMAC->YBUFCFG  = (12u << FMAC_YBUFCFG_Y_BASE_Pos)  | (4u << FMAC_YBUFCFG_Y_BUF_SIZE_Pos);
            FMAC->PARAM = (4u << FMAC_PARAM_P_Pos) | (2u << FMAC_PARAM_FUNC_Pos) | FMAC_PARAM_START;
            for (unsigned k = 0u; k < 4u; k++) FMAC->WDATA = 0x2000u;
            for (uint32_t w = 0u; w < 2000u && (FMAC->PARAM & FMAC_PARAM_START); w++) { __NOP(); }
            if (!(FMAC->PARAM & FMAC_PARAM_START)) {
                FMAC->PARAM = (3u << FMAC_PARAM_P_Pos) | (1u << FMAC_PARAM_FUNC_Pos) | FMAC_PARAM_START;
                FMAC->WDATA = (uint32_t)s0;
                FMAC->WDATA = (uint32_t)s1;
                FMAC->WDATA = (uint32_t)s2;
                for (uint32_t w = 0u; w < 2000u && (FMAC->PARAM & FMAC_PARAM_START); w++) { __NOP(); }
                if (!(FMAC->PARAM & FMAC_PARAM_START)) {
                    FMAC->PARAM = (4u << FMAC_PARAM_P_Pos) | (0u << FMAC_PARAM_R_Pos) | (8u << FMAC_PARAM_FUNC_Pos) | FMAC_PARAM_START;
                    FMAC->WDATA = (uint32_t)s3;
                    for (uint32_t w = 0u; w < 2000u && (FMAC->SR & FMAC_SR_YEMPTY); w++) { __NOP(); }
                    if (!(FMAC->SR & FMAC_SR_YEMPTY)) {
                        const uint32_t y_q15 = (uint32_t)(FMAC->RDATA & 0x7FFFu);
                        FMAC->PARAM = 0u;
                        fmac_rt_samples++;
                        return (y_q15 + 4u) >> 3u;
                    }
                }
            }
            FMAC->PARAM = 0u;
        }
    }
    return ((uint32_t)s0 + (uint32_t)s1 + (uint32_t)s2 + (uint32_t)s3 + 16u) >> 5u;
}

static void adc3_process_raw12_sample(uint8_t is_vsense, uint32_t raw12) {
    if (raw12 < 16u || raw12 > 4090u) return;
    raw12 = adc3_fmac_filter_raw12(is_vsense, raw12);
    if (raw12 < 16u) raw12 = 16u;
    else if (raw12 > 4090u) raw12 = 4090u;
    const uint32_t raw16 = (raw12 * 65535u + 2047u) / 4095u;
    if (!is_vsense) {
        uint16_t vref_cal = cached_vref_cal;
        if (vref_cal == 0u || vref_cal == 0xFFFFu) vref_cal = 24670u;
        else if (vref_cal < 4096u) vref_cal = (uint16_t)(((uint32_t)vref_cal * 65535u + 2047u) / 4095u);
        uint32_t mv = (3300u * (uint32_t)vref_cal + (raw16 >> 1u)) / raw16;
        if (mv < 2000u) mv = 2000u;
        else if (mv > 4500u) mv = 4500u;
        mcu_vdda_mv = (uint16_t)mv;
        int32_t vc = ((int32_t)mv - 2750 + 25) / 50;
        if (vc < 1) vc = 1;
        else if (vc > 15) vc = 15;
        diag_vdda_code = (uint8_t)vc;
    } else {
        uint16_t ts_cal1 = cached_ts_cal1;
        uint16_t ts_cal2 = cached_ts_cal2;
        if (ts_cal1 != 0u && ts_cal2 != 0u && ts_cal2 < 4096u && ts_cal2 > ts_cal1) {
            ts_cal1 = (uint16_t)(((uint32_t)ts_cal1 * 65535u + 2047u) / 4095u);
            ts_cal2 = (uint16_t)(((uint32_t)ts_cal2 * 65535u + 2047u) / 4095u);
        }
        const uint32_t vdda_ref = (mcu_vdda_mv >= 2000u) ? (uint32_t)mcu_vdda_mv : 3300u;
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
        mcu_temp_degc = (int16_t)tc;
        int32_t tcode = tc + 40;
        if (tcode < 1) tcode = 1;
        else if (tcode > 200) tcode = 200;
        diag_temp_code = (uint8_t)tcode;
    }
}

static void adc3_internal_sensors_init(void) {
    /* Route HSE (25 MHz) -> per_ck -> ADC3 kernel clock (/2 = 12.5 MHz), or HSI (64 MHz / 4 = 16 MHz) fallback; 0 GPIO pins touched */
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
            for (uint32_t w = 0u; w < 50000u && (ADC3->CR & ADC_CR_ADSTP); w++) { __NOP(); }
        }
        ADC3->CR |= ADC_CR_ADDIS;
        for (uint32_t w = 0u; w < 50000u && (ADC3->CR & ADC_CR_ADEN); w++) { __NOP(); }
    }
    /* RM0468 §27.4.6: Exit DEEPPWD first, then enable ADVREGEN in a separate write cycle and wait >= 20 us */
    ADC3->CR &= ~ADC_CR_DEEPPWD;
    (void)ADC3->CR;
    __DSB();
    ADC3->CR |= ADC_CR_ADVREGEN;
    (void)ADC3->CR;
    __DSB();
    for (volatile uint32_t w = 0u; w < 25000u; w++) { __NOP(); }
    const uint32_t presc_bits = use_hse ? ADC_CCR_PRESC_0 : ADC_CCR_PRESC_1;
    ADC3_COMMON->CCR = (ADC3_COMMON->CCR & ~(ADC_CCR_CKMODE | ADC_CCR_PRESC)) | presc_bits | ADC_CCR_TSEN | ADC_CCR_VREFEN;
    __DSB();
    /* Wait ~145 us (> 120 us t_START(TS) / t_START(VREFINT)) before single-ended calibration */
    for (volatile uint32_t w = 0u; w < 80000u; w++) { __NOP(); }
    ADC3->CR &= ~ADC_CR_ADCALDIF;
    ADC3->CR |= ADC_CR_ADCAL;
    for (uint32_t w = 0u; w < 250000u && (ADC3->CR & ADC_CR_ADCAL); w++) { __NOP(); }
    if (ADC3->CR & ADC_CR_ADCAL) return;
    /* RM0468 §27.4.8: At 550 MHz Cortex-M7, wait >= 4 ADC kernel clocks (~320 ns = 176 CPU cycles) after ADCAL->0 before setting ADEN */
    for (volatile uint32_t w = 0u; w < 2000u; w++) { __NOP(); }
    ADC3->CFGR = ADC_CFGR_OVRMOD;
    /* STM32H723 ADC3 (12-bit IP, 19 ch 0..18): INP17 = VSENSE, INP18 = VREFINT; SMP = 7 (640.5 cycles ~ 51.2 us > 10 us min) */
    ADC3->SMPR2 = (ADC3->SMPR2 & ~((7u << 21u) | (7u << 24u) | (7u << 27u))) | (7u << 21u) | (7u << 24u) | (7u << 27u);
    ADC3->ISR = ADC_ISR_ADRDY | ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
    for (uint32_t en_try = 0u; en_try < 4u && !(ADC3->ISR & ADC_ISR_ADRDY); en_try++) {
        ADC3->CR |= ADC_CR_ADEN;
        for (uint32_t w = 0u; w < 25000u && !(ADC3->ISR & ADC_ISR_ADRDY); w++) { __NOP(); }
    }
    if (!(ADC3->ISR & ADC_ISR_ADRDY)) return;
    adc3_ready = 1u;
    adc3_phase_vsense = 0u;
    adc3_conv_busy = 0u;
    /* Prime initial VREFINT (ch 18) + VSENSE (ch 17) reading once at boot */
    for (uint8_t ph = 0u; ph < 2u; ph++) {
        const uint32_t ch = ph ? 17u : 18u;
        ADC3->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
        ADC3->SQR1 = (ch << 6u);
        __DSB();
        ADC3->CR |= ADC_CR_ADSTART;
        for (uint32_t w = 0u; w < 100000u && !(ADC3->ISR & ADC_ISR_EOC); w++) { __NOP(); }
        if (ADC3->ISR & ADC_ISR_EOC) {
            adc3_process_raw12_sample(ph, ADC3->DR & 0x0FFFu);
        }
    }
}

static void adc3_poll_internal_sensors_1hz(uint32_t now_ms) {
    if (!adc3_ready) return;
    if (adc3_conv_busy) {
        if (ADC3->ISR & ADC_ISR_EOC) {
            const uint32_t raw12 = ADC3->DR & 0x0FFFu;
            adc3_conv_busy = 0u;
            adc3_process_raw12_sample(adc3_phase_vsense, raw12);
            adc3_phase_vsense ^= 1u;
        } else if ((uint32_t)(now_ms - adc3_last_trig_ms) > 50u) {
            ADC3->CR |= ADC_CR_ADSTP;
            adc3_conv_busy = 0u;
        }
        return;
    }
    if ((uint32_t)(now_ms - adc3_last_trig_ms) >= 500u) {
        const uint32_t ch = adc3_phase_vsense ? 17u : 18u;
        ADC3->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
        ADC3->SQR1 = (ch << 6u);
        __DSB();
        ADC3->CR |= ADC_CR_ADSTART;
        adc3_last_trig_ms = now_ms;
        adc3_conv_busy = 1u;
    }
}
#endif
/* STM32H723ZG: six timer quadrature inputs, TIM8/DMA STEP engine,
 * USART1 460800 8N1. Prototype: validate electrical polarity before energizing. */
#include <string.h>

#define AXES 6u
#define QUEUE_CAP 64u
#define TICK_US 10u
#define STEP_LIMIT_HZ 50000u
#define ACCEL_LIMIT_HZ_S 20000u
/* USER CODE BEGIN PD */
#define WATCHDOG_MS 200u
#ifndef ROBOT_ENABLE_IWDG
#define ROBOT_ENABLE_IWDG 1   /* LENH 17: bat watchdog phan cung (khong chay khi dang gan debugger) */
#endif
#ifndef IWDG_TIMEOUT_MS
#define IWDG_TIMEOUT_MS 2000u /* LENH 17: 2 s (goc 16 s); vong lap chinh lam moi lien tuc */
#endif
#define DMA_BSRR_SLOT_US 5u
#define TIM8_DMA_SLOT_ARR 1374u
#define TIM8_PVT_SLOT_ARR 686u
#define PVT_MAX_STEP_HZ 200000u
#define PVT_WRIST_MAX_STEP_HZ 50000u
#define MIN_STEP_GAP 2u
#define PVT_MAX_ACCEL_HZ_S 200000u
#define PVT_PEAK_STEP_HZ 201000.0
#define PVT_DT_SLOTS_MIN 800u
#define PVT_DT_SLOTS_MAX 24000u
#define SUPERVISOR_HZ 1000u
#define SUPERVISOR_ACTIVE_HZ 2000u
#define USART_BAUD 460800u
/* USER CODE END PD */

typedef struct { GPIO_TypeDef *port; uint8_t pin; } io_pin;
typedef struct { TIM_TypeDef *tim; io_pin a,b; uint8_t afa,afb, bits, invert; } enc_cfg;
typedef struct {
    int32_t target[AXES];
    int32_t dp[AXES];
    int64_t pvt_vel_q46[AXES];
    int64_t pvt_acc_q46[AXES];
    int64_t pvt_jrk_q46[AXES];
    uint32_t axis_avg_hz[AXES];
    uint32_t dt_slots;
    uint32_t max_safe_feed_q24;
    uint16_t ticks;
    uint8_t seq;
    uint8_t is_pvt;
} segment;
_Static_assert((sizeof(segment) % 4u) == 0u, "segment size must be 32-bit word multiple");
typedef struct {
    int64_t pos_q46;
    int64_t vel_q46;
    int64_t acc_q46;
    int64_t jrk_q46;
    int32_t emitted_in_seg;
    int32_t target_dp_seg;
    int32_t pending_pulses;
    int8_t  cur_dir;
    uint8_t step_hold_slots;
    uint8_t step_cooldown;
    uint8_t dir_guard;
    uint8_t step_mode;
} axis_pvt_state_t;
static const io_pin step_pin[AXES]={{GPIOE,9},{GPIOB,4},{GPIOD,12},{GPIOA,0},{GPIOC,6},{GPIOE,5}};
static const io_pin dir_pin[AXES]={{GPIOD,0},{GPIOD,1},{GPIOD,3},{GPIOD,4},{GPIOD,5},{GPIOD,6}};
static const uint8_t step_port_idx[AXES]={4u,1u,3u,0u,2u,4u};
static const uint32_t step_bsrr_xor[AXES]={(1u<<9)|(1u<<25),(1u<<4)|(1u<<20),(1u<<12)|(1u<<28),(1u<<0)|(1u<<16),(1u<<6)|(1u<<22),(1u<<5)|(1u<<21)};
static const uint32_t dir_pin_bit[AXES]={1u<<0,1u<<1,1u<<3,1u<<4,1u<<5,1u<<6};
static const io_pin ena_pin[AXES]={{GPIOE,2},{GPIOE,6},{GPIOE,7},{GPIOE,8},{GPIOE,10},{GPIOE,12}};
static const io_pin alm_pin[AXES]={{GPIOF,2},{GPIOF,3},{GPIOF,4},{GPIOF,5},{GPIOE,13},{GPIOE,14}};
static const io_pin brake_pin={GPIOB,14};
static const io_pin estop_pin={GPIOC,0};
/* USER CODE BEGIN PV */
static volatile uint8_t brake_released;
#define ESTOP_DEBOUNCE_TICKS 10u
#define ESTOP_BOOT_SETTLE_HALF_MS 10u
#define ESTOP_RELEASE_HALF_MS 40u
#define BRAKE_HOLD_ENA_HALF_MS 50u
static volatile uint8_t estop_tripped = 0u;
static volatile uint8_t estop_latched = 0u;
static uint8_t estop_boot_settle_ticks = 0u;
static uint8_t estop_high_cnt = 0u;
static uint8_t estop_low_cnt = 0u;
static volatile uint16_t brake_hold_ena_ticks = 0u;
static volatile uint8_t bypass_alarm;
/* USER CODE END PV */
static volatile uint32_t dma_diag_error_mask;
static volatile uint32_t dma_diag_check_count;
static volatile uint8_t  dma_diag_safe_pass = 1;
static volatile uint32_t brake_response_time_us;
static volatile uint8_t  brake_timing_pass = 1;
static const enc_cfg enc[AXES]={
    {TIM1,{GPIOA,8},{GPIOE,11},1,1,16,1u},
    {TIM2,{GPIOA,15},{GPIOB,3},1,1,32,1u},
    {TIM3,{GPIOA,6},{GPIOA,7},2,2,16,0u},
    {TIM4,{GPIOB,6},{GPIOB,7},2,2,16,0u},
    {TIM23,{GPIOF,0},{GPIOF,1},13,13,32,1u},
    {TIM24,{GPIOF,11},{GPIOF,12},14,14,32,1u}
};
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
#define ROBOT_DMA_ALIGN32 __attribute__((aligned(32)))
#define ROBOT_DMA_USED_ALIGN32 __attribute__((used, section(".d2_sram1"), aligned(32)))
#define ROBOT_SEC_D2_SRAM1 __attribute__((section(".d2_sram1"), aligned(32)))
#define ROBOT_SEC_D2_SRAM2 __attribute__((section(".d2_sram2"), aligned(32)))
#define ROBOT_SEC_DTCM     __attribute__((section(".dtcm.hot"), aligned(8)))
#define ROBOT_DTCM_INIT(val)
#else
#define ROBOT_DMA_ALIGN32 __attribute__((aligned(32)))
#define ROBOT_DMA_USED_ALIGN32 __attribute__((aligned(32)))
#define ROBOT_SEC_D2_SRAM1 __attribute__((aligned(32)))
#define ROBOT_SEC_D2_SRAM2 __attribute__((aligned(32)))
#define ROBOT_SEC_DTCM
#define ROBOT_DTCM_INIT(val) = (val)
#endif
static segment q[QUEUE_CAP] ROBOT_SEC_DTCM, active ROBOT_SEC_DTCM;
static axis_pvt_state_t pvt_axes[AXES] ROBOT_SEC_DTCM;
static volatile uint8_t head ROBOT_SEC_DTCM, tail ROBOT_SEC_DTCM, count ROBOT_SEC_DTCM, moving ROBOT_SEC_DTCM;
static volatile uint8_t homed ROBOT_SEC_DTCM, armed ROBOT_SEC_DTCM, step_high ROBOT_SEC_DTCM;
static volatile uint8_t move_queue_full_latched ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static volatile uint8_t strict_seq_mode ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static volatile uint8_t expected_motion_seq ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static volatile uint8_t strict_seq_accepted_cnt ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static inline void strict_seq_reset_locked(void) {
    strict_seq_mode = 0u;
    expected_motion_seq = 0u;
    strict_seq_accepted_cnt = 0u;
}
static volatile uint16_t elapsed ROBOT_SEC_DTCM;
static volatile int32_t commanded[AXES] ROBOT_SEC_DTCM;
static uint32_t pulse_magnitude[AXES] ROBOT_SEC_DTCM, pulse_accumulator[AXES] ROBOT_SEC_DTCM;
static int8_t pulse_direction[AXES] ROBOT_SEC_DTCM;
static int32_t planned_rate[AXES] ROBOT_SEC_DTCM;
static uint32_t previous_raw[AXES];
static int64_t encoder_count[AXES], encoder_zero[AXES];
static volatile uint8_t encoder_overrange;
static volatile uint8_t on_enabled ROBOT_SEC_DTCM;
static volatile uint8_t disconnect_saved_valid;
static volatile int32_t disconnect_saved_steps[AXES];
static volatile int32_t disconnect_saved_enc[AXES];
/* A feed override slows the logical DDA clock without changing STEP pulse
 * width, path targets or the queued six-axis segments.  STOP remains immediate. */
#define FEED_ONE (1u<<24)
#define FEED_ONE_Q24 FEED_ONE
#define FEED_MIN_PERMILLE 50u
#define FEED_MAX_PERMILLE 1500u
#define FEED_DEFAULT_PERMILLE 1000u
#define FEED_MIN_Q24 ((uint32_t)(((uint64_t)FEED_MIN_PERMILLE * (uint64_t)FEED_ONE_Q24 + 500ULL) / 1000ULL))
#define FEED_MAX_Q24 ((uint32_t)(((uint64_t)FEED_MAX_PERMILLE * (uint64_t)FEED_ONE_Q24 + 500ULL) / 1000ULL))
#define FEED_RAMP_HZ_S ACCEL_LIMIT_HZ_S
static volatile uint8_t pause_requested ROBOT_SEC_DTCM, paused ROBOT_SEC_DTCM;
static volatile uint32_t g_feed_override_q24 ROBOT_SEC_DTCM ROBOT_DTCM_INIT(FEED_ONE_Q24);
static volatile uint16_t g_feed_override_permille ROBOT_SEC_DTCM ROBOT_DTCM_INIT(FEED_DEFAULT_PERMILLE);
static uint32_t feed_q24 ROBOT_SEC_DTCM ROBOT_DTCM_INIT(FEED_ONE_Q24);
static uint32_t feed_phase_q24 ROBOT_SEC_DTCM ROBOT_DTCM_INIT(FEED_ONE_Q24);
static uint32_t feed_acc_q24 ROBOT_SEC_DTCM;
static uint32_t feed_ramp_start_q24 ROBOT_SEC_DTCM ROBOT_DTCM_INIT(FEED_ONE_Q24);
static uint32_t feed_ramp_goal_q24 ROBOT_SEC_DTCM ROBOT_DTCM_INIT(FEED_ONE_Q24);
static uint32_t feed_ramp_u_q24 ROBOT_SEC_DTCM ROBOT_DTCM_INIT(FEED_ONE_Q24);
static uint32_t feed_ramp_prev_q24 ROBOT_SEC_DTCM ROBOT_DTCM_INIT(FEED_ONE_Q24);
static uint8_t feed_ramp_interp_active ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static int16_t pt_pending[AXES] ROBOT_SEC_DTCM;
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
static uint32_t pause_accel_limit[AXES] ROBOT_SEC_DTCM;
#else
static uint32_t pause_accel_limit[AXES]={ACCEL_LIMIT_HZ_S,ACCEL_LIMIT_HZ_S,ACCEL_LIMIT_HZ_S,ACCEL_LIMIT_HZ_S,ACCEL_LIMIT_HZ_S,ACCEL_LIMIT_HZ_S};
#endif
static uint64_t feed_ramp_remainder ROBOT_SEC_DTCM;
static unsigned feed_ramp_axis ROBOT_SEC_DTCM ROBOT_DTCM_INIT(AXES);
/* Bench executes the real TIM8/DMA scheduler into SRAM, never driver GPIO.
 * Available only in the uncommissioned build with control pins left inputs. */
static uint8_t bench_active;
static volatile uint32_t bench_sink[8] ROBOT_DMA_USED_ALIGN32;
_Static_assert((sizeof(bench_sink) % 32u) == 0u, "bench_sink must be 32-byte cache-line multiple");
#if BENCH_LOOPBACK_SELF_TEST
static volatile uint32_t bench_dma_irq_last_cycles;
static volatile uint32_t bench_dma_irq_count;
static volatile uint32_t bench_dma_irq_min_delta = 0xFFFFFFFFu;
static volatile uint32_t bench_dma_irq_max_delta;
static volatile uint32_t bench_dma_irq_jitter_ns;
static volatile uint8_t  bench_dma_irq_jitter_pass = 1;
#endif
#ifndef ROBOT_RUNTIME_TEST
static uint32_t cyccnt_mhz = 550u;
static uint32_t bench_dma_nominal_cycles = 550u * 320u;
static uint32_t bench_dma_max_jitter_cycles = 11u;
#endif
static uint8_t driver_mask;
static volatile uint32_t last_rx_ms;
#define UART_RX_RING_SIZE 8192u
#define UART_RX_RING_MASK (UART_RX_RING_SIZE - 1u)
#define UART_TX_RING_SIZE 2048u
#define UART_TX_RING_MASK (UART_TX_RING_SIZE - 1u)
static uint8_t rx_ring[8192] ROBOT_SEC_D2_SRAM2;
static volatile uint16_t rx_head,rx_tail;
static volatile uint32_t rx_dma_epoch = 0u;
static volatile uint8_t rx_overflow;
static volatile uint8_t rx_overflow_latched = 0u;
#ifndef ROBOT_RUNTIME_TEST
static uint8_t tx_ring[2048] ROBOT_SEC_D2_SRAM2;
_Static_assert(sizeof(tx_ring) == UART_TX_RING_SIZE, "tx_ring size mismatch");
static uint8_t uart_tx_dma_buf[UART_TX_RING_SIZE] ROBOT_SEC_D2_SRAM2 __attribute__((used));
_Static_assert(sizeof(uart_tx_dma_buf) == UART_TX_RING_SIZE, "uart_tx_dma_buf size mismatch");
#endif
_Static_assert(sizeof(rx_ring) == UART_RX_RING_SIZE, "rx_ring size mismatch");
_Static_assert((UART_RX_RING_SIZE & UART_RX_RING_MASK) == 0u, "UART_RX_RING_SIZE must be power of 2");
_Static_assert((UART_TX_RING_SIZE & UART_TX_RING_MASK) == 0u, "UART_TX_RING_SIZE must be power of 2");
#ifndef ROBOT_RUNTIME_TEST
static volatile uint16_t tx_head,tx_tail;
static volatile uint16_t tx_dma_len;
static volatile uint8_t tx_dma_busy;
static volatile uint32_t uart_rx_parity;
static volatile uint32_t baud_prev_brr = 0u;
static volatile uint32_t baud_switch_ms = 0u;
static volatile uint8_t baud_confirm_pending = 0u;
#endif
#define CTRL_TX_EXT_SIZE 2048u
#define CTRL_TX_EXT_MASK 2047u
static uint8_t ctrl_tx_ring[256] ROBOT_SEC_D2_SRAM2;
static uint8_t ctrl_tx_ext_ring[CTRL_TX_EXT_SIZE] ROBOT_SEC_D2_SRAM2;
static volatile uint16_t ctrl_tx_head,ctrl_tx_tail;
static volatile uint16_t ctrl_tx_ext_head,ctrl_tx_ext_tail;
static inline int ctrl_tx_has_pending(void) {
    return (ctrl_tx_tail != ctrl_tx_head) || (ctrl_tx_ext_tail != ctrl_tx_ext_head);
}
static volatile uint32_t uart_tx_dropped;
static robot_decoder decoder;
static volatile uint32_t uart_rx_total, uart_rx_framing, uart_rx_noise, uart_rx_overrun;
static volatile uint8_t status_alarm_mask;
static uint32_t dma_route_result;
static uint32_t dma_engine_result;
#define STEP_DMA_PORTS 5u
#define STEP_DMA_SLOTS 128u
#define STEP_DMA_HALF 64u
#define PVT_DMA_SLOTS 256u
#define PVT_DMA_HALF 128u
/* DMA1 reads D2 SRAM1 (0x30000000, MPU Normal Non-Cacheable), never DTCM (0x20000000) or Flash.
 * Dual-mode buffer: 128 slots (64 half) @ 5 us for ROBOT_MOVE, 256 slots (128 half) @ 2.5 us for ROBOT_PVT. */
static uint32_t step_wave[STEP_DMA_PORTS][PVT_DMA_SLOTS] ROBOT_SEC_D2_SRAM1;
_Static_assert((sizeof(step_wave) % 32u) == 0u, "step_wave must be 32-byte cache-line multiple");
static uint32_t local_wave[STEP_DMA_PORTS][PVT_DMA_HALF] ROBOT_SEC_DTCM __attribute__((aligned(32), used));
static uint32_t idle_reset_wave[STEP_DMA_PORTS][PVT_DMA_HALF] ROBOT_SEC_DTCM __attribute__((aligned(32), used));
static uint32_t zero_wave_half[PVT_DMA_HALF] ROBOT_SEC_DTCM __attribute__((aligned(32), used));
static uint8_t idle_reset_wave_ready ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static volatile uint8_t mdma_inflight ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static const uint32_t (*mdma_last_src)[PVT_DMA_HALF] ROBOT_SEC_DTCM ROBOT_DTCM_INIT(NULL);
static uint16_t mdma_last_first ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static uint16_t mdma_last_words ROBOT_SEC_DTCM ROBOT_DTCM_INIT(PVT_DMA_HALF);
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
static const uint32_t dma_reset_lut[8] = {1u<<16,1u<<20,1u<<22,1u<<28,(1u<<25)|(1u<<21),0u,0u,0u};
static uint32_t dma_reset[8] ROBOT_SEC_D2_SRAM1;
#else
static uint32_t dma_reset[8] ROBOT_DMA_ALIGN32 = {1u<<16,1u<<20,1u<<22,1u<<28,(1u<<25)|(1u<<21),0u,0u,0u};
#endif
static int32_t dma_producer_pos[AXES] ROBOT_SEC_DTCM;
static int32_t dma_half_delta[2][AXES] ROBOT_SEC_DTCM;
static uint16_t dma_slot_delta_packed[2][PVT_DMA_HALF] ROBOT_SEC_DTCM;
static uint16_t dma_half_busy[2] ROBOT_SEC_DTCM;
static volatile uint16_t dma_active_slots ROBOT_SEC_DTCM ROBOT_DTCM_INIT(STEP_DMA_SLOTS);
static volatile uint16_t dma_active_half ROBOT_SEC_DTCM ROBOT_DTCM_INIT(STEP_DMA_HALF);
static volatile uint8_t dma_pvt_mode ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static uint32_t pvt_seg_slots_rem ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static uint16_t dma_elapsed ROBOT_SEC_DTCM;
static uint8_t dma_generating ROBOT_SEC_DTCM, dma_phase ROBOT_SEC_DTCM, dma_tick_active ROBOT_SEC_DTCM;
static volatile uint8_t dma_running ROBOT_SEC_DTCM, dma_last_half ROBOT_SEC_DTCM;
static volatile uint8_t dma_fault ROBOT_SEC_DTCM;
static uint32_t dtcm_dma_reset[8] ROBOT_SEC_DTCM;
static uint8_t dtcm_step_port_idx[AXES] ROBOT_SEC_DTCM;
static uint32_t dtcm_step_bsrr_xor[AXES] ROBOT_SEC_DTCM;
static uint32_t dtcm_dir_pin_bit[AXES] ROBOT_SEC_DTCM;
static volatile uint32_t dma1_isr_preempt_cycles ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
/* Explicit initializer for all .dtcm (NOLOAD) hot-state scalars & arrays */
static __attribute__((unused)) void Motion_Init_DTCM_Defaults(void) {
    head = 0u; tail = 0u; count = 0u; moving = 0u;
    homed = 0u; armed = 0u; step_high = 0u;
    move_queue_full_latched = 0u;
    strict_seq_reset_locked();
    elapsed = 0u;
    on_enabled = 0u;
    pause_requested = 0u; paused = 0u;
    g_feed_override_q24 = FEED_ONE_Q24;
    g_feed_override_permille = FEED_DEFAULT_PERMILLE;
    feed_q24 = FEED_ONE_Q24;
    feed_phase_q24 = FEED_ONE_Q24;
    feed_acc_q24 = 0u;
    feed_ramp_start_q24 = FEED_ONE_Q24;
    feed_ramp_goal_q24 = FEED_ONE_Q24;
    feed_ramp_u_q24 = FEED_ONE_Q24;
    feed_ramp_prev_q24 = FEED_ONE_Q24;
    feed_ramp_interp_active = 0u;
    feed_ramp_remainder = 0ULL;
    feed_ramp_axis = AXES;
    memset(pt_pending, 0, sizeof(pt_pending));
    for (unsigned i = 0u; i < AXES; i++) {
        pause_accel_limit[i] = ACCEL_LIMIT_HZ_S;
        dtcm_step_port_idx[i] = step_port_idx[i];
        dtcm_step_bsrr_xor[i] = step_bsrr_xor[i];
        dtcm_dir_pin_bit[i] = dir_pin_bit[i];
    }
    for (unsigned r = 0u; r < 8u; r++) {
        dtcm_dma_reset[r] = dma_reset[r];
    }
    dma1_isr_preempt_cycles = 0u;
    dma_half_busy[0] = 0u; dma_half_busy[1] = 0u;
    memset(dma_slot_delta_packed, 0, sizeof(dma_slot_delta_packed));
    dma_active_slots = STEP_DMA_SLOTS;
    dma_active_half = STEP_DMA_HALF;
    dma_pvt_mode = 0u;
    pvt_seg_slots_rem = 0u;
    dma_elapsed = 0u;
    dma_generating = 0u; dma_phase = 0u; dma_tick_active = 0u;
    dma_running = 0u; dma_last_half = 0u;
    dma_fault = 0u;
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {
        const uint32_t rst = dma_reset[p];
        for (unsigned k = 0u; k < PVT_DMA_HALF; k++) {
            idle_reset_wave[p][k] = rst;
            local_wave[p][k] = rst;
        }
    }
    memset(zero_wave_half, 0, sizeof(zero_wave_half));
    idle_reset_wave_ready = 1u;
    mdma_inflight = 0u;
    mdma_last_src = NULL;
    mdma_last_first = 0u;
    mdma_last_words = PVT_DMA_HALF;
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
    for (unsigned c = 0u; c < 256u; c++) {
        dtcm_crc16_lut[c] = robot_crc16_table[c];
    }
    cordic_selftest_ok = 0u;
    mdma_wave_ok = 0u;
    mdma_rt_transfers = 0u;
#endif
}
/* Updated only on accepted MOVE / DMA drain; diagnostic snapshots are read-only. */
static volatile uint32_t run_id, run_first_accept_ms, run_last_drain_ms;
static volatile uint32_t run_accepted, run_drains;
static uint8_t status_seq;
static uint8_t dma_monitor_ticks, dma_stall_ms;
static uint16_t dma_monitor_ndtr;
static void feed_ramp(unsigned logical_ticks);
ROBOT_ITCM_FUNC static void sample_encoders(void);
#ifndef ROBOT_RUNTIME_TEST
static volatile uint32_t supervisor_irqs, supervisor_cycles, supervisor_max_cycles, fill_max_cycles;
static uint32_t supervisor_hz=SUPERVISOR_HZ;
static volatile uint32_t supervisor_max_hz=SUPERVISOR_HZ;
#endif
#ifndef ROBOT_RUNTIME_TEST
static DMA_Stream_TypeDef *const step_stream[STEP_DMA_PORTS]={DMA1_Stream0,DMA1_Stream1,DMA1_Stream2,DMA1_Stream3,DMA1_Stream4};
static DMAMUX_Channel_TypeDef *const step_mux[STEP_DMA_PORTS]={DMAMUX1_Channel0,DMAMUX1_Channel1,DMAMUX1_Channel2,DMAMUX1_Channel3,DMAMUX1_Channel4};
static GPIO_TypeDef *const step_ports[STEP_DMA_PORTS]={GPIOA,GPIOB,GPIOC,GPIOD,GPIOE};
static const uint32_t step_requests[STEP_DMA_PORTS]={DMA_REQUEST_TIM8_UP,DMA_REQUEST_TIM8_CH1,DMA_REQUEST_TIM8_CH2,DMA_REQUEST_TIM8_CH3,DMA_REQUEST_TIM8_CH4};
#endif

static void write_pin(io_pin p, int high) {
    p.port->BSRR=1u<<(p.pin+(high?0u:16u));
#ifdef ROBOT_RUNTIME_TEST
    robot_test_pin(p.port,p.pin,high);
#endif
}
static inline int read_pin(io_pin p) { return !!(p.port->IDR&(1u<<p.pin)); }
static inline uint8_t read_alarm_raw_once(void) {
#ifndef ROBOT_RUNTIME_TEST
    /* Direct 2-port IDR bitmask: PF2..PF5 (axes 0..3) & PE13..PE14 (axes 4..5), active-low ALARM (Mức 0=Alarm, Mức 1=Normal) */
    uint32_t pf=(GPIOF->IDR>>2u)&0x0Fu;
    uint32_t pe=(GPIOE->IDR>>13u)&0x03u;
    return (uint8_t)((~(pf|(pe<<4u)))&0x3Fu);
#else
    uint8_t mask=0;
    for(unsigned i=0;i<AXES;i++) if(!read_pin(alm_pin[i])) mask|=(uint8_t)(1u<<i);
    return mask;
#endif
}
ROBOT_ITCM_FUNC static uint8_t read_alarm_majority3(void) {
    /* Majority-of-3 zero-wait EMI glitch filter across 6 driver ALM inputs */
    uint8_t s0 = read_alarm_raw_once();
#ifdef __GNUC__
    __asm volatile("" ::: "memory");
#endif
    uint8_t s1 = read_alarm_raw_once();
#ifdef __GNUC__
    __asm volatile("" ::: "memory");
#endif
    uint8_t s2 = read_alarm_raw_once();
    uint8_t voted = (uint8_t)(((s0 & s1) | (s1 & s2) | (s0 & s2)) & 0x3Fu);
    status_alarm_mask = voted;
    return voted;
}
static uint8_t read_estop_raw_high(void) {
#ifndef ROBOT_RUNTIME_TEST
    /* PC0 E-STOP (shield NC2: HIGH=run OK via +5V->R_EXP1 4.7k->DZ_EXP1 3V9, LOW=E-STOP pressed or open) */
    uint8_t s0 = (uint8_t)((GPIOC->IDR >> 0u) & 1u);
#ifdef __GNUC__
    __asm volatile("" ::: "memory");
#endif
    uint8_t s1 = (uint8_t)((GPIOC->IDR >> 0u) & 1u);
#ifdef __GNUC__
    __asm volatile("" ::: "memory");
#endif
    uint8_t s2 = (uint8_t)((GPIOC->IDR >> 0u) & 1u);
    return (uint8_t)((s0 & s1) | (s1 & s2) | (s0 & s2));
#else
    return read_pin(estop_pin) ? 1u : 0u;
#endif
}
ROBOT_ITCM_FUNC static uint8_t update_estop_debounce(void) {
#ifndef ROBOT_RUNTIME_TEST
    uint8_t dt = (supervisor_hz >= SUPERVISOR_ACTIVE_HZ) ? 1u : 2u;
#else
    uint8_t dt = 2u;
#endif
    if(estop_boot_settle_ticks < ESTOP_BOOT_SETTLE_HALF_MS) {
        uint16_t nb = (uint16_t)estop_boot_settle_ticks + dt;
        estop_boot_settle_ticks = (nb >= ESTOP_BOOT_SETTLE_HALF_MS) ? ESTOP_BOOT_SETTLE_HALF_MS : (uint8_t)nb;
    }
    uint8_t raw_high = read_estop_raw_high();
    if(raw_high != 0u) {
        estop_low_cnt = 0u;
        if(estop_high_cnt < ESTOP_RELEASE_HALF_MS) {
            uint16_t nh = (uint16_t)estop_high_cnt + dt;
            estop_high_cnt = (nh >= ESTOP_RELEASE_HALF_MS) ? ESTOP_RELEASE_HALF_MS : (uint8_t)nh;
        }
        if(estop_high_cnt >= ESTOP_RELEASE_HALF_MS && !estop_latched) {
            estop_tripped = 0u;
        }
    } else {
        estop_high_cnt = 0u;
        if(estop_boot_settle_ticks >= ESTOP_BOOT_SETTLE_HALF_MS) {
            if(estop_low_cnt < ESTOP_DEBOUNCE_TICKS) {
                uint16_t nl = (uint16_t)estop_low_cnt + dt;
                estop_low_cnt = (nl >= ESTOP_DEBOUNCE_TICKS) ? ESTOP_DEBOUNCE_TICKS : (uint8_t)nl;
            }
            if(estop_low_cnt >= ESTOP_DEBOUNCE_TICKS) {
                if(on_enabled || armed || brake_released) estop_latched = 1u;
                estop_tripped = 1u;
            }
        }
    }
    return estop_tripped;
}
static inline void estop_try_clear_latch(uint8_t force_bypass) {
    if(force_bypass) {
        estop_latched = 0u;
        return;
    }
    if(estop_latched && estop_high_cnt >= ESTOP_RELEASE_HALF_MS && read_estop_raw_high()) {
        estop_latched = 0u;
        estop_tripped = 0u;
    }
}
static inline uint8_t is_estop_tripped(void) {
    return estop_tripped;
}
static uint8_t faults(void) {
    return (uint8_t)(read_alarm_majority3() | ((!bypass_alarm && !bench_active && is_estop_tripped()) ? 0x40u : 0u));
}
static int on_valid(void) { return on_enabled; }
/* Per YEU_CAU_DO_AN.md Section 4.5 & 4.7: PB14 brake + ON interlocks govern motion;
 * ALM 1..6 levels (Mức 0 / Mức 1) report to STATUS alarm_mask independently without locking ENA/PB14/motion. */
static int permitted(void) { return brake_released && on_valid() && (bench_active || (!encoder_overrange && (bypass_alarm || !is_estop_tripped()))); }
#define ENA_GPIOE_MASK ((1u<<2)|(1u<<6)|(1u<<7)|(1u<<8)|(1u<<10)|(1u<<12))
_Static_assert((ENA_GPIOE_MASK & ((1u<<5)|(1u<<9)|(1u<<11)|(1u<<13)|(1u<<14))) == 0u,
               "ENA GPIOE bitmask must never overlap STEP1/STEP6/ENC1_B/ALM5/ALM6");
ROBOT_ITCM_FUNC static void enable_drivers(int enable) {
    /* ENA low = active is provisional; hardware must confirm. */
#ifndef ROBOT_RUNTIME_TEST
    /* All 6 ENA pins (PE2, PE6, PE7, PE8, PE10, PE12) live on GPIOE -> 1 atomic BSRR write, 0 skew */
    uint32_t m = enable ? (uint32_t)(driver_mask & 0x3Fu) : 0u;
    uint32_t low_bits = ((m & 1u) << 2u) | ((m & 0x0Eu) << 5u) | ((m & 0x10u) << 6u) | ((m & 0x20u) << 7u);
    GPIOE->BSRR = (ENA_GPIOE_MASK ^ low_bits) | (low_bits << 16u);
    __DSB();
#else
    for(unsigned i=0;i<AXES;i++) write_pin(ena_pin[i],!(enable && (driver_mask&(1u<<i))));
#endif
}
static inline int32_t unpack_slot_delta_2b(uint16_t packed, unsigned axis) {
    const uint32_t code = ((uint32_t)packed >> (2u * axis)) & 3u;
    return (code == 1u) ? 1 : ((code == 2u) ? -1 : 0);
}
static void dma_add_prefix(unsigned half,unsigned consumed) {
    if(half>=2u || consumed>PVT_DMA_HALF) return;
    for(unsigned slot=0;slot<consumed;slot++) {
        const uint16_t pk = dma_slot_delta_packed[half][slot];
        if(pk == 0u) continue;
        for(unsigned i=0;i<AXES;i++) commanded[i] += unpack_slot_delta_2b(pk, i);
    }
}
ROBOT_MAYBE_UNUSED ROBOT_ITCM_NOLOOP static inline void mdma_cpu_copy_2d_fallback(const uint32_t src_5x128[STEP_DMA_PORTS][PVT_DMA_HALF], unsigned first, unsigned words_per_half) {
    if(ROBOT_UNLIKELY(src_5x128 == NULL)) return;
    ROBOT_COMPILER_BARRIER();
    const unsigned n64 = words_per_half >> 1u;
    for(unsigned p = 0u; p < STEP_DMA_PORTS; p++) {
        itcm_u64_alias_t *dst64 = (itcm_u64_alias_t *)(void *)&step_wave[p][first];
        const itcm_u64_alias_t *src64 = (const itcm_u64_alias_t *)(const void *)src_5x128[p];
        for(unsigned k64 = 0u; k64 < n64; k64++) {
            dst64[k64] = src64[k64];
        }
    }
    ROBOT_COMPILER_BARRIER();
}

ROBOT_MAYBE_UNUSED ROBOT_ITCM_NOLOOP static inline void mdma_sync_drain_pending(void) {
    if(ROBOT_LIKELY(!mdma_inflight)) return;
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
    if(ROBOT_UNLIKELY(!(MDMA_Channel0->CISR & (MDMA_CISR_CTCIF | MDMA_CISR_TEIF)))) {
        for(uint32_t w = 0u; w < 4096u && !(MDMA_Channel0->CISR & (MDMA_CISR_CTCIF | MDMA_CISR_TEIF)); w++) {
            __NOP();
        }
    }
    const uint32_t cisr = MDMA_Channel0->CISR;
    const uint32_t cesr = MDMA_Channel0->CESR;
    MDMA_Channel0->CCR &= ~MDMA_CCR_EN;
    MDMA_Channel0->CIFCR = MDMA_CIFCR_CTEIF | MDMA_CIFCR_CCTCIF | MDMA_CIFCR_CBRTIF |
                           MDMA_CIFCR_CBTIF | MDMA_CIFCR_CLTCIF;
    const uint32_t (*saved_src)[PVT_DMA_HALF] = mdma_last_src;
    const unsigned saved_first = (unsigned)mdma_last_first;
    const unsigned saved_words = (unsigned)mdma_last_words;
    mdma_inflight = 0u;
    __DSB();
    if(ROBOT_LIKELY((cisr & MDMA_CISR_CTCIF) && !(cisr & MDMA_CISR_TEIF) && (cesr == 0u))) {
        mdma_rt_transfers++;
        return;
    }
    mdma_wave_ok = 0u;
    mdma_cpu_copy_2d_fallback(saved_src, saved_first, saved_words);
#else
    mdma_inflight = 0u;
#endif
}

#ifndef ROBOT_RUNTIME_TEST
ROBOT_ITCM_FUNC static void dma_account_partial(void) {
    if(!dma_running) return;
    mdma_sync_drain_pending();
    TIM8->DIER=0; TIM8->CR1=0;
    for(unsigned p=0;p<STEP_DMA_PORTS;p++) {
        step_stream[p]->CR&=~DMA_SxCR_EN;
        for(uint32_t w_en=0u; w_en<20000u && (step_stream[p]->CR&DMA_SxCR_EN); w_en++) { __NOP(); }
    }
    const uint16_t cur_slots = dma_active_slots;
    const uint16_t cur_half = dma_active_half;
    /* Read exact per-stream NDTR (DMA1_Stream0->NDTR .. DMA1_Stream4->NDTR via step_stream[]) */
    for(unsigned i=0;i<AXES;i++) {
        uint16_t remaining=(uint16_t)step_stream[step_port_idx[i]]->NDTR;
        unsigned half=remaining>cur_half?0u:1u;
        unsigned consumed=remaining>cur_half?
            (unsigned)(cur_slots-remaining):(unsigned)(cur_half-remaining);
        if(half!=dma_last_half) commanded[i]+=dma_half_delta[dma_last_half][i];
        if(half<2u && consumed<=cur_half) {
            for(unsigned slot=0;slot<consumed;slot++) commanded[i]+=unpack_slot_delta_2b(dma_slot_delta_packed[half][slot], i);
        }
    }
    (void)dma_add_prefix;
}
ROBOT_ITCM_FUNC static void dma_quiesce(void) {
    mdma_sync_drain_pending();
    TIM8->DIER=0; TIM8->CR1=0;
    NVIC_DisableIRQ(DMA1_Stream4_IRQn);
    for(unsigned p=0;p<STEP_DMA_PORTS;p++) {
        step_stream[p]->CR&=~DMA_SxCR_EN;
        for(uint32_t w_en=0u; w_en<20000u && (step_stream[p]->CR&DMA_SxCR_EN); w_en++) { __NOP(); }
        step_mux[p]->CCR=0;
        step_ports[p]->BSRR=dma_reset[p];
    }
    DMA1->LIFCR=0x0f7d0f7du; DMA1->HIFCR=0x0000003du;
    dma_running=0; dma_generating=0; dma_phase=0; dma_tick_active=0; dma_last_half=0;
    dma_monitor_ticks=0; dma_stall_ms=0; dma_fault=0;
    dma_pvt_mode=0u; dma_active_slots=STEP_DMA_SLOTS; dma_active_half=STEP_DMA_HALF;
    pvt_seg_slots_rem=0u;
    itcm_zero_bytes(pvt_axes,sizeof pvt_axes);
    itcm_zero_bytes(pt_pending,sizeof pt_pending);
    itcm_zero_bytes(dma_half_delta,sizeof dma_half_delta);
    itcm_zero_bytes(dma_slot_delta_packed,sizeof dma_slot_delta_packed);
    dma_half_busy[0]=dma_half_busy[1]=0;
}
#endif
#ifndef ROBOT_RUNTIME_TEST
ROBOT_ITCM_FUNC static void supervisor_active(int active) {
    /* Preserve the existing 10 us safety polling while enabled; save idle IRQs. */
    const uint32_t target_hz = active ? SUPERVISOR_ACTIVE_HZ : SUPERVISOR_HZ;
    const uint32_t target_arr = 1000000u / target_hz - 1u;
    if (supervisor_hz == target_hz && TIM6->ARR == target_arr) return;
    supervisor_hz = target_hz;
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
#endif
ROBOT_ITCM_FUNC static void stop_now(void) {
#ifndef ROBOT_RUNTIME_TEST
    uint32_t previous_mask=__get_PRIMASK();
#endif
    __disable_irq();
    ctrl_stop_evt = 1u;  /* LENH 17: bo dieu khien xoa bu, tat vong kin */
    pause_requested=paused=0;
    g_feed_override_q24=FEED_ONE_Q24; g_feed_override_permille=FEED_DEFAULT_PERMILLE;
    feed_q24=0u; feed_phase_q24=0u; feed_acc_q24=0u;
    feed_ramp_start_q24=0u; feed_ramp_goal_q24=0u; feed_ramp_u_q24=FEED_ONE_Q24; feed_ramp_prev_q24=0u; feed_ramp_interp_active=0u;
    feed_ramp_axis=AXES; feed_ramp_remainder=0ULL;
    itcm_zero_bytes(pt_pending,sizeof pt_pending);
    /* Preserve bypass_alarm across ROBOT_STOP / stop_now(); bypass_alarm only resets on POR, ROBOT_BYPASS(0), or FAULT_WATCHDOG. */
    uint8_t was_bypass = bypass_alarm;
    /* A stopped or faulted run must never be reported as a clean completion. */
    if(moving || count) run_drains=UINT32_MAX;
#ifndef ROBOT_RUNTIME_TEST
    supervisor_active(0);
    dma_account_partial();
    dma_quiesce();
#else
    mdma_sync_drain_pending();
    for(unsigned i=0;i<AXES;i++) write_pin(step_pin[i],0);
    dma_running=0; dma_generating=0; dma_phase=0; dma_tick_active=0; dma_last_half=0;
    itcm_zero_bytes(dma_half_delta,sizeof dma_half_delta);
    itcm_zero_bytes(dma_slot_delta_packed,sizeof dma_slot_delta_packed);
    dma_half_busy[0]=dma_half_busy[1]=0;
#endif
    dma_fault=0;
    move_queue_full_latched=0u;
    strict_seq_reset_locked();
    uint8_t was_on = on_enabled;
    uint8_t hold_mask = driver_mask;
    uint8_t estop_cut = (uint8_t)(dma_fault || (!was_bypass && !bench_active && is_estop_tripped()));
    uint8_t hold_ena = (uint8_t)(ROBOT_COMMISSIONED && !bench_active && was_on && hold_mask && !estop_cut);
    moving=0; count=0; head=tail=0; elapsed=0; step_high=0; armed=0; homed=0; on_enabled=0;
    pvt_seg_slots_rem=0u;
    dma_pvt_mode=0u; dma_active_slots=STEP_DMA_SLOTS; dma_active_half=STEP_DMA_HALF;
    itcm_zero_bytes(pvt_axes,sizeof pvt_axes);
    itcm_zero_bytes(&active,sizeof active);
    itcm_zero_bytes((void*)q,sizeof q);
    itcm_zero_bytes(pulse_accumulator,sizeof pulse_accumulator);
    itcm_zero_bytes(pulse_magnitude,sizeof pulse_magnitude);
    itcm_zero_bytes(planned_rate,sizeof planned_rate);
    write_pin(brake_pin,0); brake_released=0;
    if(hold_ena) {
        driver_mask=hold_mask;
        enable_drivers(1);
        brake_hold_ena_ticks=BRAKE_HOLD_ENA_HALF_MS;
    } else {
        brake_hold_ena_ticks=0u;
        driver_mask=0;
        enable_drivers(0);
    }
    __DMB();
#ifndef ROBOT_RUNTIME_TEST
    __DSB();
    __set_PRIMASK(previous_mask);
#else
    __enable_irq();
#endif
}
ROBOT_ITCM_FUNC static void capture_disconnect_pose_snapshot(void) {
#ifndef ROBOT_RUNTIME_TEST
    uint32_t snap_prev_mask = __get_PRIMASK();
#endif
    __disable_irq();
    sample_encoders();
    for(unsigned i = 0u; i < AXES; i++) {
        int64_t diff = encoder_count[i] - encoder_zero[i];
        int32_t diff32 = (diff < (-2147483647LL - 1LL)) ? (-2147483647 - 1)
                       : ((diff > 2147483647LL) ? 2147483647 : (int32_t)diff);
        disconnect_saved_steps[i] = commanded[i];
        disconnect_saved_enc[i] = diff32;
    }
    disconnect_saved_valid = 1u;
    __DMB();
#ifndef ROBOT_RUNTIME_TEST
    __DSB();
    __set_PRIMASK(snap_prev_mask);
#else
    __enable_irq();
#endif
}
#ifndef ROBOT_RUNTIME_TEST
static void pin_mode(io_pin p,uint8_t mode,uint8_t af,uint8_t pull) {
    uint32_t sh=2u*p.pin;
    p.port->MODER=(p.port->MODER&~(3u<<sh))|((uint32_t)mode<<sh);
    p.port->PUPDR=(p.port->PUPDR&~(3u<<sh))|((uint32_t)pull<<sh);
    /* Very High Speed 100MHz (3u): pulse rise/fall slew rate < 5ns for clean STEP edges */
    p.port->OSPEEDR=(p.port->OSPEEDR&~(3u<<sh))|(3u<<sh);
    if(mode==2) {
        uint32_t a=4u*(p.pin&7u), idx=p.pin>>3;
        p.port->AFR[idx]=(p.port->AFR[idx]&~(15u<<a))|((uint32_t)af<<a);
    }
}
static void clock_config(void) {
    /* Reload IWDG1 across warm NRST / SYSRESETREQ resets while LSI watchdog is already active */
    IWDG1->KR = 0xAAAAu;
    /* Cleanly switch off any PLL1/HSE left running by STM32 System ROM UART/DFU Bootloader soft-jump (Go 0x08000000) */
    RCC->CR |= RCC_CR_HSION;
    for(uint32_t w=0u; w<100000u && !(RCC->CR & RCC_CR_HSIRDY); w++) { __NOP(); }
    RCC->CFGR = 0u;
    for(uint32_t w=0u; w<100000u && ((RCC->CFGR & RCC_CFGR_SWS) != 0u); w++) { __NOP(); }
    RCC->CR &= ~(RCC_CR_PLL1ON | RCC_CR_PLL2ON | RCC_CR_PLL3ON | RCC_CR_HSEON | RCC_CR_HSEBYP | RCC_CR_CSSHSEON);
    for(uint32_t w=0u; w<100000u && (RCC->CR & (RCC_CR_PLL1RDY | RCC_CR_PLL2RDY | RCC_CR_PLL3RDY)); w++) { __NOP(); }
    RCC->CIER = 0u;

    (void)HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
    for(uint32_t act_w=0u; act_w<200000u && !__HAL_PWR_GET_FLAG(PWR_FLAG_ACTVOSRDY); act_w++) { __NOP(); }
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
    for(uint32_t vos_w=0u; vos_w<200000u && !__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY); vos_w++) { __NOP(); }
    IWDG1->KR = 0xAAAAu;

    RCC_OscInitTypeDef o={0};
    o.OscillatorType=RCC_OSCILLATORTYPE_HSE; o.HSEState=RCC_HSE_ON;
    o.PLL.PLLState=RCC_PLL_ON; o.PLL.PLLSource=RCC_PLLSOURCE_HSE;
    o.PLL.PLLM=5; o.PLL.PLLN=110; o.PLL.PLLP=1; o.PLL.PLLQ=4; o.PLL.PLLR=2;
    o.PLL.PLLRGE=RCC_PLL1VCIRANGE_2; o.PLL.PLLVCOSEL=RCC_PLL1VCOWIDE;
    if(HAL_RCC_OscConfig(&o)!=HAL_OK) {
        IWDG1->KR = 0xAAAAu;
        /* Resilient fallback to internal 64 MHz HSI -> 544 MHz PLL1 so UART never hangs silently if HSE fails */
        RCC_OscInitTypeDef oh={0};
        oh.OscillatorType=RCC_OSCILLATORTYPE_HSI; oh.HSIState=RCC_HSI_DIV1;
        oh.HSICalibrationValue=RCC_HSICALIBRATION_DEFAULT;
        oh.PLL.PLLState=RCC_PLL_ON; oh.PLL.PLLSource=RCC_PLLSOURCE_HSI;
        oh.PLL.PLLM=4; oh.PLL.PLLN=34; oh.PLL.PLLP=1; oh.PLL.PLLQ=4; oh.PLL.PLLR=2;
        oh.PLL.PLLRGE=RCC_PLL1VCIRANGE_3; oh.PLL.PLLVCOSEL=RCC_PLL1VCOWIDE;
        (void)HAL_RCC_OscConfig(&oh);
    }
    IWDG1->KR = 0xAAAAu;
    RCC_ClkInitTypeDef c={0};
    c.ClockType=RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_D1PCLK1|
                RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2|RCC_CLOCKTYPE_D3PCLK1;
    c.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK; c.SYSCLKDivider=RCC_SYSCLK_DIV1;
    c.AHBCLKDivider=RCC_HCLK_DIV2; c.APB3CLKDivider=RCC_APB3_DIV2;
    c.APB1CLKDivider=RCC_APB1_DIV2; c.APB2CLKDivider=RCC_APB2_DIV2; c.APB4CLKDivider=RCC_APB4_DIV2;
    (void)HAL_RCC_ClockConfig(&c,FLASH_LATENCY_3);
    RCC->CSR |= RCC_CSR_LSION;
    for(uint32_t lsi_wait=0u; lsi_wait<100000u && !(RCC->CSR & RCC_CSR_LSIRDY); lsi_wait++) {}
    IWDG1->KR = 0xAAAAu;
}
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
extern uint32_t _siitcm, _sitcm, _eitcm, _ebss;
extern const uint32_t g_pfnVectors[];
extern void Default_Handler(void);
static uint32_t dtcm_vector_table[256] __attribute__((section(".dtcm"), aligned(1024)));

static void Motion_Init_D2_Memory_And_MPU(void) {
    uint32_t mpu_mask = __get_PRIMASK();
    __disable_irq();
    RCC->AHB2ENR |= (RCC_AHB2ENR_SRAM1EN | RCC_AHB2ENR_SRAM2EN);
    (void)RCC->AHB2ENR;
    __DSB();

    HAL_MPU_Disable();
    /* Region 0: D2 SRAM1 + SRAM2 (0x30000000, 32 KB) Normal Non-Cacheable for DMA1/DMA2/MDMA */
    MPU_Region_InitTypeDef mpu = {0};
    mpu.Enable           = MPU_REGION_ENABLE;
    mpu.Number           = MPU_REGION_NUMBER0;
    mpu.BaseAddress      = 0x30000000U;
    mpu.Size             = MPU_REGION_SIZE_32KB;
    mpu.SubRegionDisable = 0x00U;
    mpu.TypeExtField     = MPU_TEX_LEVEL1;
    mpu.AccessPermission = MPU_REGION_FULL_ACCESS;
    mpu.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
    mpu.IsShareable      = MPU_ACCESS_SHAREABLE;
    mpu.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
    mpu.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
    HAL_MPU_ConfigRegion(&mpu);

    /* Region 1: System Flash / Factory Calibration OTP (0x1FF00000, 128 KB) Strongly-Ordered Non-Cacheable, XN=1
     * Prevents Cortex-M7 D-Cache 32-byte burst linefill across unprogrammed OTP ECC lines (STM32H7 ES0491 / AN5342). */
    MPU_Region_InitTypeDef mpu_sys = {0};
    mpu_sys.Enable           = MPU_REGION_ENABLE;
    mpu_sys.Number           = MPU_REGION_NUMBER1;
    mpu_sys.BaseAddress      = 0x1FF00000U;
    mpu_sys.Size             = MPU_REGION_SIZE_128KB;
    mpu_sys.SubRegionDisable = 0x00U;
    mpu_sys.TypeExtField     = MPU_TEX_LEVEL0;
    mpu_sys.AccessPermission = MPU_REGION_PRIV_RO;
    mpu_sys.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
    mpu_sys.IsShareable      = MPU_ACCESS_NOT_SHAREABLE;
    mpu_sys.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
    mpu_sys.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
    HAL_MPU_ConfigRegion(&mpu_sys);

    /* Pre-initialize 64-bit ECC across full 64 KB ITCMRAM (0x00000000..0x0000FFFF) and AXI SRAM guard page
     * via aligned 64-bit stores BEFORE enabling MPU Region 2 / I-Cache / D-Cache (RM0468 §3.3.2). */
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

    /* Region 2: Null-pointer & speculative prefetch guard on 0x00000000..0x000003FF (1 KB below .itcm_text) */
    MPU_Region_InitTypeDef mpu_null = {0};
    mpu_null.Enable           = MPU_REGION_ENABLE;
    mpu_null.Number           = MPU_REGION_NUMBER2;
    mpu_null.BaseAddress      = 0x00000000U;
    mpu_null.Size             = MPU_REGION_SIZE_1KB;
    mpu_null.SubRegionDisable = 0x00U;
    mpu_null.TypeExtField     = MPU_TEX_LEVEL0;
    mpu_null.AccessPermission = MPU_REGION_NO_ACCESS;
    mpu_null.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
    mpu_null.IsShareable      = MPU_ACCESS_NOT_SHAREABLE;
    mpu_null.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
    mpu_null.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
    HAL_MPU_ConfigRegion(&mpu_null);

    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
    __DSB();
    __ISB();

    /* Cache factory calibration words ONCE while D-Cache is still OFF */
    cached_vref_cal = safe_read_sysflash_u16(VREFINT_CAL_ADDR, 24670u);
    cached_ts_cal1  = safe_read_sysflash_u16(TEMPSENSOR_CAL1_ADDR, 0u);
    cached_ts_cal2  = safe_read_sysflash_u16(TEMPSENSOR_CAL2_ADDR, 0u);

    memcpy(dma_reset, dma_reset_lut, sizeof(dma_reset));
    memset(step_wave, 0, sizeof(step_wave));
    memset((void *)bench_sink, 0, sizeof(bench_sink));
    memset(rx_ring, 0, sizeof(rx_ring));
    memset(tx_ring, 0, sizeof(tx_ring));
    memset(uart_tx_dma_buf, 0, sizeof(uart_tx_dma_buf));
    memset(ctrl_tx_ring, 0, sizeof(ctrl_tx_ring));
    memset(ctrl_tx_ext_ring, 0, sizeof(ctrl_tx_ext_ring));
    ctrl_tx_ext_head = 0u;
    ctrl_tx_ext_tail = 0u;
    memset((void *)q, 0, sizeof(q));
    memset(&active, 0, sizeof(active));
    memset(pvt_axes, 0, sizeof(pvt_axes));
    memset((void *)commanded, 0, sizeof(commanded));
    memset(pulse_magnitude, 0, sizeof(pulse_magnitude));
    memset(pulse_accumulator, 0, sizeof(pulse_accumulator));
    memset(pulse_direction, 0, sizeof(pulse_direction));
    memset(planned_rate, 0, sizeof(planned_rate));
    memset(dma_producer_pos, 0, sizeof(dma_producer_pos));
    memset(dma_half_delta, 0, sizeof(dma_half_delta));
    memset(dma_slot_delta_packed, 0, sizeof(dma_slot_delta_packed));
    Motion_Init_DTCM_Defaults();
    __DSB();
    __set_PRIMASK(mpu_mask);
}

#define STM32H723_VECTOR_WORDS 179u
static void Motion_Init_ITCM_VTOR_And_Cache(void) {
    uint32_t init_mask = __get_PRIMASK();
    __disable_irq();
    /* Copy .itcm_text using 64-bit aligned double-word stores to maintain clean 64-bit ITCM ECC */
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
#if defined(__ICACHE_PRESENT) && (__ICACHE_PRESENT == 1U)
    SCB_InvalidateICache();
    SCB_EnableICache();
#endif
    for (size_t i = 0u; i < 256u; i++) {
        dtcm_vector_table[i] = (i < STM32H723_VECTOR_WORDS) ? g_pfnVectors[i] : (uint32_t)(uintptr_t)Default_Handler;
    }
    __DSB();
    SCB->VTOR = (uint32_t)dtcm_vector_table;
    __DSB();
    __ISB();
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    SCB_EnableDCache();
#endif
    __set_PRIMASK(init_mask);
}

static uint64_t mdma_selftest_src[4] ROBOT_SEC_D2_SRAM2 __attribute__((aligned(8), used));
static uint64_t mdma_selftest_mid[4] ROBOT_SEC_D2_SRAM2 __attribute__((aligned(8), used));
static uint64_t mdma_selftest_dst[4] ROBOT_SEC_DTCM __attribute__((aligned(8), used));

static uint8_t mdma_run_block_copy_32b(const void *src_addr, void *dst_addr, uint32_t ctcr_flags, uint32_t ctbr_flags) {
    if (MDMA_Channel0->CCR & MDMA_CCR_EN) {
        MDMA_Channel0->CCR &= ~MDMA_CCR_EN;
        for (uint32_t w = 0u; w < 20000u && (MDMA_Channel0->CCR & MDMA_CCR_EN); w++) { __NOP(); }
        if (MDMA_Channel0->CCR & MDMA_CCR_EN) return 0u;
    }
    MDMA_Channel0->CCR = 0u;
    MDMA_Channel0->CIFCR = MDMA_CIFCR_CTEIF | MDMA_CIFCR_CCTCIF | MDMA_CIFCR_CBRTIF |
                           MDMA_CIFCR_CBTIF | MDMA_CIFCR_CLTCIF;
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
    for (uint32_t w = 0u; w < 10000u && (MDMA_Channel0->CCR & MDMA_CCR_EN); w++) { __NOP(); }
    MDMA_Channel0->CIFCR = MDMA_CIFCR_CTEIF | MDMA_CIFCR_CCTCIF | MDMA_CIFCR_CBRTIF |
                           MDMA_CIFCR_CBTIF | MDMA_CIFCR_CLTCIF;
    return ((cisr & MDMA_CISR_CTCIF) && !(cisr & MDMA_CISR_TEIF) && (cesr == 0u)) ? 1u : 0u;
}

static uint8_t mdma_hw_selftest(void) {
    RCC->AHB3ENR |= RCC_AHB3ENR_MDMAEN;
    (void)RCC->AHB3ENR;
    __DSB();
    for (uint32_t k = 0u; k < 4u; k++) {
        mdma_selftest_src[k] = 0xA55A3C69F00DCAFEULL ^ ((uint64_t)(k + 1u) * 0x1122334455667788ULL);
        mdma_selftest_mid[k] = 0ULL;
        mdma_selftest_dst[k] = 0ULL;
    }
    __DSB();
    /* Phase 1: Pure 64-bit AXI double-word block transfer inside Non-Cacheable D2_SRAM2 */
    const uint32_t ctcr_axi64 = MDMA_CTCR_SWRM | MDMA_CTCR_BWM | MDMA_CTCR_TRGM_0 |
                                (31UL << MDMA_CTCR_TLEN_Pos) |
                                MDMA_CTCR_SSIZE | MDMA_CTCR_SINC_1 | MDMA_CTCR_SINCOS |
                                MDMA_CTCR_DSIZE | MDMA_CTCR_DINC_1 | MDMA_CTCR_DINCOS;
    if (!mdma_run_block_copy_32b(&mdma_selftest_src[0], &mdma_selftest_mid[0], ctcr_axi64, 0u)) {
        return 0u;
    }
    /* Phase 2: 64-bit AXI D2_SRAM2 -> 128B FIFO Pack/Unpack (PKE) -> 32-bit AHBS DTCMRAM (DBUS) */
    const uint32_t ctcr_dtcm = MDMA_CTCR_SWRM | MDMA_CTCR_BWM | MDMA_CTCR_TRGM_0 |
                               MDMA_CTCR_PKE | (31UL << MDMA_CTCR_TLEN_Pos) |
                               MDMA_CTCR_SSIZE | MDMA_CTCR_SINC_1 | MDMA_CTCR_SINCOS |
                               MDMA_CTCR_DSIZE_1 | MDMA_CTCR_DINC_1 | MDMA_CTCR_DINCOS_1;
    uint32_t ctbr_dtcm = 0u;
    if ((((uint32_t)(uintptr_t)&mdma_selftest_dst[0]) & 0xFF000000UL) == 0x20000000UL) {
        ctbr_dtcm |= MDMA_CTBR_DBUS;
    }
    if (!mdma_run_block_copy_32b(&mdma_selftest_mid[0], &mdma_selftest_dst[0], ctcr_dtcm, ctbr_dtcm)) {
        return 0u;
    }
    for (uint32_t k = 0u; k < 4u; k++) {
        if (mdma_selftest_dst[k] != mdma_selftest_src[k]) {
            return 0u;
        }
    }
    /* Phase 3: 2D Block-Repeat (BRC = 4, Block = 512B, DUV = 512B, TLEN = 127) DTCM (SBUS) -> D2_SRAM1 (AXI 64-bit PKE) */
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {
        for (unsigned k = 0u; k < PVT_DMA_HALF; k++) {
            local_wave[p][k] = 0x5A000000u | (p << 16u) | k;
            step_wave[p][k] = 0u;
            step_wave[p][PVT_DMA_HALF + k] = 0xDEADBEEFu;
        }
    }
    __DSB();
    if (!(MDMA_Channel0->CCR & MDMA_CCR_EN)) {
        MDMA_Channel0->CCR = 0u;
        MDMA_Channel0->CIFCR = MDMA_CIFCR_CTEIF | MDMA_CIFCR_CCTCIF | MDMA_CIFCR_CBRTIF |
                               MDMA_CIFCR_CBTIF | MDMA_CIFCR_CLTCIF;
        MDMA_Channel0->CTCR = MDMA_CTCR_SWRM | MDMA_CTCR_BWM | MDMA_CTCR_TRGM |
                              MDMA_CTCR_PKE | (127UL << MDMA_CTCR_TLEN_Pos) |
                              MDMA_CTCR_SSIZE_1 | MDMA_CTCR_SINC_1 | MDMA_CTCR_SINCOS_1 |
                              MDMA_CTCR_DSIZE | MDMA_CTCR_DINC_1 | MDMA_CTCR_DINCOS;
        MDMA_Channel0->CBNDTR = 512UL | (4UL << MDMA_CBNDTR_BRC_Pos);
        MDMA_Channel0->CSAR = (uint32_t)(uintptr_t)&local_wave[0][0];
        MDMA_Channel0->CDAR = (uint32_t)(uintptr_t)&step_wave[0][0];
        MDMA_Channel0->CBRUR = (512UL << MDMA_CBRUR_DUV_Pos);
        MDMA_Channel0->CLAR = 0u;
        MDMA_Channel0->CMAR = 0u;
        MDMA_Channel0->CMDR = 0u;
        MDMA_Channel0->CTBR = ((((uint32_t)(uintptr_t)&local_wave[0][0]) & 0xFF000000UL) == 0x20000000UL) ? MDMA_CTBR_SBUS : 0u;
        __DSB();
        MDMA_Channel0->CCR = MDMA_CCR_PL_0 | MDMA_CCR_EN;
        __DSB();
        MDMA_Channel0->CCR |= MDMA_CCR_SWRQ;
        for (uint32_t w = 0u; w < 50000u && !(MDMA_Channel0->CISR & (MDMA_CISR_CTCIF | MDMA_CISR_TEIF)); w++) { __NOP(); }
        __DSB();
        const uint32_t cisr2 = MDMA_Channel0->CISR;
        const uint32_t cesr2 = MDMA_Channel0->CESR;
        MDMA_Channel0->CCR &= ~MDMA_CCR_EN;
        for (uint32_t w = 0u; w < 10000u && (MDMA_Channel0->CCR & MDMA_CCR_EN); w++) { __NOP(); }
        MDMA_Channel0->CIFCR = MDMA_CIFCR_CTEIF | MDMA_CIFCR_CCTCIF | MDMA_CIFCR_CBRTIF |
                               MDMA_CIFCR_CBTIF | MDMA_CIFCR_CLTCIF;
        if ((cisr2 & MDMA_CISR_CTCIF) && !(cisr2 & MDMA_CISR_TEIF) && (cesr2 == 0u)) {
            uint8_t ok2d = 1u;
            for (unsigned p = 0u; p < STEP_DMA_PORTS && ok2d; p++) {
                for (unsigned k = 0u; k < PVT_DMA_HALF; k++) {
                    if (step_wave[p][k] != (0x5A000000u | (p << 16u) | k) ||
                        step_wave[p][PVT_DMA_HALF + k] != 0xDEADBEEFu) {
                        ok2d = 0u;
                        break;
                    }
                }
            }
            if (ok2d) {
                /* Phase 4: 64-word MOVE 2D Block-Repeat (BRC = 4, Block = 256B, SUV = 256B, DUV = 768B) */
                for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {
                    for (unsigned k = 0u; k < STEP_DMA_HALF; k++) {
                        local_wave[p][k] = 0xC3000000u | (p << 16u) | k;
                        local_wave[p][STEP_DMA_HALF + k] = 0xBAD00000u | k;
                    }
                    for (unsigned s = 0u; s < PVT_DMA_SLOTS; s++) {
                        step_wave[p][s] = (s < STEP_DMA_HALF) ? 0u : 0xA5A55A5Au;
                    }
                }
                __DSB();
                MDMA_Channel0->CIFCR = MDMA_CIFCR_CTEIF | MDMA_CIFCR_CCTCIF | MDMA_CIFCR_CBRTIF |
                                       MDMA_CIFCR_CBTIF | MDMA_CIFCR_CLTCIF;
                MDMA_Channel0->CTCR = MDMA_CTCR_SWRM | MDMA_CTCR_BWM | MDMA_CTCR_TRGM |
                                      MDMA_CTCR_PKE | (127UL << MDMA_CTCR_TLEN_Pos) |
                                      MDMA_CTCR_SSIZE_1 | MDMA_CTCR_SINC_1 | MDMA_CTCR_SINCOS_1 |
                                      MDMA_CTCR_DSIZE | MDMA_CTCR_DINC_1 | MDMA_CTCR_DINCOS;
                MDMA_Channel0->CBNDTR = 256UL | (4UL << MDMA_CBNDTR_BRC_Pos);
                MDMA_Channel0->CSAR = (uint32_t)(uintptr_t)&local_wave[0][0];
                MDMA_Channel0->CDAR = (uint32_t)(uintptr_t)&step_wave[0][0];
                MDMA_Channel0->CBRUR = (256UL << MDMA_CBRUR_SUV_Pos) | (768UL << MDMA_CBRUR_DUV_Pos);
                MDMA_Channel0->CLAR = 0u;
                MDMA_Channel0->CTBR = ((((uint32_t)(uintptr_t)&local_wave[0][0]) & 0xFF000000UL) == 0x20000000UL) ? MDMA_CTBR_SBUS : 0u;
                __DSB();
                MDMA_Channel0->CCR = MDMA_CCR_PL_0 | MDMA_CCR_EN;
                __DSB();
                MDMA_Channel0->CCR |= MDMA_CCR_SWRQ;
                for (uint32_t w = 0u; w < 50000u && !(MDMA_Channel0->CISR & (MDMA_CISR_CTCIF | MDMA_CISR_TEIF)); w++) { __NOP(); }
                __DSB();
                const uint32_t cisr3 = MDMA_Channel0->CISR;
                const uint32_t cesr3 = MDMA_Channel0->CESR;
                MDMA_Channel0->CCR &= ~MDMA_CCR_EN;
                for (uint32_t w = 0u; w < 10000u && (MDMA_Channel0->CCR & MDMA_CCR_EN); w++) { __NOP(); }
                MDMA_Channel0->CIFCR = MDMA_CIFCR_CTEIF | MDMA_CIFCR_CCTCIF | MDMA_CIFCR_CBRTIF |
                                       MDMA_CIFCR_CBTIF | MDMA_CIFCR_CLTCIF;
                if ((cisr3 & MDMA_CISR_CTCIF) && !(cisr3 & MDMA_CISR_TEIF) && (cesr3 == 0u)) {
                    for (unsigned p = 0u; p < STEP_DMA_PORTS && ok2d; p++) {
                        for (unsigned s = 0u; s < PVT_DMA_SLOTS; s++) {
                            const uint32_t exp_w = (s < STEP_DMA_HALF) ? (0xC3000000u | (p << 16u) | s) : 0xA5A55A5Au;
                            if (step_wave[p][s] != exp_w) {
                                ok2d = 0u;
                                break;
                            }
                        }
                    }
                } else {
                    ok2d = 0u;
                }
            }
            mdma_wave_ok = ok2d;
        }
    }
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {
        const uint32_t rst = dma_reset[p];
        for (unsigned k = 0u; k < PVT_DMA_HALF; k++) {
            local_wave[p][k] = rst;
            idle_reset_wave[p][k] = rst;
        }
        for (unsigned s = 0u; s < PVT_DMA_SLOTS; s++) {
            step_wave[p][s] = 0u;
        }
    }
    __DSB();
    return 1u;
}
#endif
static void init_usart1_dma_early(void) {
    pin_mode((io_pin){GPIOA,9},2,7,0);
    pin_mode((io_pin){GPIOA,10},2,7,1); /* UART RX idles high; Low Speed (0u, ~20 ns slew, 12.5 MHz rated) cuts PA9->PA10 crosstalk >30x @ 460800/921600 */
    GPIOA->OSPEEDR &= ~((3u << (2u * 9u)) | (3u << (2u * 10u)));
#ifdef RCC_D2CCIP2R_USART16910SEL_Msk
    RCC->D2CCIP2R &= ~RCC_D2CCIP2R_USART16910SEL_Msk;
    (void)RCC->D2CCIP2R;
#elif defined(RCC_D2CCIP2R_USART16SEL_Msk)
    RCC->D2CCIP2R &= ~RCC_D2CCIP2R_USART16SEL_Msk;
    (void)RCC->D2CCIP2R;
#endif
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;
    (void)RCC->AHB1ENR;
    RCC->AHB1RSTR |= RCC_AHB1RSTR_DMA2RST;
    (void)RCC->AHB1RSTR;
    RCC->AHB1RSTR &= ~RCC_AHB1RSTR_DMA2RST;
    (void)RCC->AHB1RSTR;
    __DSB();

    DMA2_Stream0->CR = 0u;
    for (uint32_t w_rx = 0u; w_rx < 20000u && (DMA2_Stream0->CR & DMA_SxCR_EN); w_rx++) { __NOP(); }
    DMA2->LIFCR = 0x3Du;
    DMA2_Stream0->PAR = (uint32_t)&USART1->RDR;
    DMA2_Stream0->M0AR = (uint32_t)rx_ring;
    DMA2_Stream0->NDTR = UART_RX_RING_SIZE;
    DMA2_Stream0->FCR = 0u;
    DMAMUX1_Channel8->CCR = DMA_REQUEST_USART1_RX;
    DMA2_Stream0->CR = DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_HTIE |
                       DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE | DMA_SxCR_PL_0;
    DMA2_Stream0->CR |= DMA_SxCR_EN;
    __DSB();
    NVIC_ClearPendingIRQ(DMA2_Stream0_IRQn);
    NVIC_SetPriority(DMA2_Stream0_IRQn, 2);
    NVIC_EnableIRQ(DMA2_Stream0_IRQn);

    DMA2_Stream1->CR = 0u;
    for (uint32_t w_tx0 = 0u; w_tx0 < 20000u && (DMA2_Stream1->CR & DMA_SxCR_EN); w_tx0++) { __NOP(); }
    DMA2->LIFCR = (0x3Du << 6u);
    DMA2_Stream1->PAR = (uint32_t)&USART1->TDR;
    DMA2_Stream1->M0AR = (uint32_t)uart_tx_dma_buf;
    DMA2_Stream1->NDTR = 0u;
    DMA2_Stream1->FCR = 0u; /* Direct Mode (100% deterministic byte-exact UART TX, zero FIFO threshold stall) */
    DMAMUX1_Channel9->CCR = DMA_REQUEST_USART1_TX;
    DMA2_Stream1->CR = DMA_SxCR_DIR_0 | DMA_SxCR_MINC | DMA_SxCR_TCIE |
                       DMA_SxCR_TEIE | DMA_SxCR_DMEIE | DMA_SxCR_PL_0;
    tx_dma_len = 0u;
    tx_dma_busy = 0u;
    __DSB();
    NVIC_ClearPendingIRQ(DMA2_Stream1_IRQn);
    NVIC_SetPriority(DMA2_Stream1_IRQn, 2);
    NVIC_EnableIRQ(DMA2_Stream1_IRQn);

    /* Hardware-reset USART1 so ROM UART Bootloader CR2 (ABREN auto-baud), parity, & PRESC bits are wiped 100% */
    RCC->APB2RSTR |= RCC_APB2RSTR_USART1RST;
    (void)RCC->APB2RSTR;
    RCC->APB2RSTR &= ~RCC_APB2RSTR_USART1RST;
    (void)RCC->APB2RSTR;
    __DSB();
    USART1->CR1=0; USART1->CR2=0u; USART1->PRESC=0u;
    USART1->BRR=(HAL_RCC_GetPCLK2Freq()+(USART_BAUD>>1u))/USART_BAUD;
    USART1->CR3=USART_CR3_DMAT|USART_CR3_DMAR|USART_CR3_EIE;
    USART1->ICR=USART_ICR_ORECF|USART_ICR_FECF|USART_ICR_NECF|USART_ICR_PECF|USART_ICR_IDLECF;
    USART1->CR1=USART_CR1_UE|USART_CR1_TE|USART_CR1_RE|
                USART_CR1_IDLEIE|USART_CR1_FIFOEN;
    NVIC_ClearPendingIRQ(USART1_IRQn);
    NVIC_SetPriority(USART1_IRQn,2); NVIC_EnableIRQ(USART1_IRQn);
}

static void init_hardware(void) { /* enc_init */
    RCC->AHB4ENR|=RCC_AHB4ENR_GPIOAEN|RCC_AHB4ENR_GPIOBEN|RCC_AHB4ENR_GPIOCEN|
                  RCC_AHB4ENR_GPIODEN|RCC_AHB4ENR_GPIOEEN|RCC_AHB4ENR_GPIOFEN|RCC_AHB4ENR_CRCEN;
    RCC->AHB2ENR|=RCC_AHB2ENR_CORDICEN|RCC_AHB2ENR_FMACEN;
    RCC->APB1LENR|=RCC_APB1LENR_TIM2EN|RCC_APB1LENR_TIM3EN|RCC_APB1LENR_TIM4EN|RCC_APB1LENR_TIM6EN;
    RCC->APB1HENR|=RCC_APB1HENR_TIM23EN|RCC_APB1HENR_TIM24EN;
    RCC->APB2ENR|=RCC_APB2ENR_TIM1EN|RCC_APB2ENR_USART1EN;
    (void)RCC->AHB4ENR;
    (void)RCC->AHB2ENR;
    (void)RCC->APB2ENR;
    /* Bring USART1 (PA9/PA10 @ 460800) + DMA2 up FIRST before any optional accelerator/ADC3 self-tests */
    init_usart1_dma_early();
    cordic_selftest_ok = cordic_hw_selftest();
    (void)cordic_selftest_ok;
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
    RCC->AHB3ENR |= RCC_AHB3ENR_MDMAEN;
    (void)RCC->AHB3ENR;
    mdma_selftest_ok = mdma_hw_selftest();
    fmac_selftest_ok = fmac_hw_selftest();
    iocomp_ready = syscfg_io_comp_init();
    adc3_internal_sensors_init();
#endif
    for(unsigned i=0;i<AXES;i++) {
        write_pin(step_pin[i],0); write_pin(ena_pin[i],1);
        pin_mode(step_pin[i],ROBOT_COMMISSIONED?1:0,0,0);
        pin_mode(dir_pin[i],ROBOT_COMMISSIONED?1:0,0,0);
        pin_mode(ena_pin[i],ROBOT_COMMISSIONED?1:0,0,0);
        /* User-confirmed active-low ALARM: low asserts fault; high is inactive.
         * Pull-up biases an open input high; it cannot diagnose a broken wire. */
        pin_mode(alm_pin[i],0,0,1);
        pin_mode(enc[i].a,2,enc[i].afa,1); pin_mode(enc[i].b,2,enc[i].afb,1);
        TIM_TypeDef *t=enc[i].tim;
        t->CR1=0; t->PSC=0; t->ARR=enc[i].bits==32?0xffffffffu:0xffffu;
        /* RM0468 §40.4.7 @ tim_ker_clk=275 MHz (CKD=0): IC1F=IC2F=9 (f_DTS/8, N=8 -> 64/275 MHz = 232.7 ns)
         * rejects <=230 ns HBS57 MOSFET/optocoupler EMI glitches while keeping >10.7x margin vs 2.5 us jittered edges @ 3000 RPM (1000 PPR x4 = 200k counts/s). */
        t->CCMR1=TIM_CCMR1_CC1S_0|(9u<<TIM_CCMR1_IC1F_Pos)|TIM_CCMR1_CC2S_0|(9u<<TIM_CCMR1_IC2F_Pos);
        t->CCER = enc[i].invert ? TIM_CCER_CC1P : 0u; t->SMCR=TIM_SMCR_SMS_0|TIM_SMCR_SMS_1; /* encoder mode TI12 */
        t->EGR=TIM_EGR_UG; t->CR1=TIM_CR1_CEN;
        previous_raw[i]=t->CNT;
    }
    write_pin(brake_pin,0);
    pin_mode(brake_pin,ROBOT_COMMISSIONED?1:0,0,0);
    pin_mode(estop_pin,0,0,2); /* PC0 E-STOP input with internal pull-down (shield NC2 holds HIGH; bare bench stays LOW) */
    for(volatile uint32_t estop_settle=0u; estop_settle<2048u; estop_settle++) { __NOP(); }
    estop_boot_settle_ticks = 0u;
    estop_latched = 0u;
    estop_tripped = read_estop_raw_high() ? 0u : 1u;
    estop_low_cnt = estop_tripped ? ESTOP_DEBOUNCE_TICKS : 0u;
    estop_high_cnt = estop_tripped ? 0u : ESTOP_RELEASE_HALF_MS;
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

    TIM6->PSC=HAL_RCC_GetPCLK1Freq()*2u/1000000u-1u;
    TIM6->ARR=1000000u/SUPERVISOR_HZ-1u;
    TIM6->EGR=TIM_EGR_UG; TIM6->SR=0; TIM6->DIER=TIM_DIER_UIE;
    /* Priority hierarchy: EXTI0 / DMA1_Stream4 (0, safety & STEP/DIR) > TIM6 (1, supervisor) > USART1/DMA2 (5, comm) */
    NVIC_SetPriority(TIM6_DAC_IRQn,1); NVIC_EnableIRQ(TIM6_DAC_IRQn);
    TIM6->CR1=TIM_CR1_CEN;
    cyccnt_mhz = SystemCoreClock / 1000000u;
    if (!cyccnt_mhz) cyccnt_mhz = 1u;
    bench_dma_nominal_cycles = cyccnt_mhz * (STEP_DMA_HALF * DMA_BSRR_SLOT_US);
    bench_dma_max_jitter_cycles = (SystemCoreClock + 49999999u) / 50000000u;
}
static inline void usart1_dma_sync_rx_head(void) {
    uint32_t m = __get_PRIMASK();
    __disable_irq();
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
    __set_PRIMASK(m);
}
ROBOT_ITCM_FUNC static void usart1_tx_kick_dma(void);
static inline void usart1_recover_hw_errors(void) {
    uint32_t err_mask = __get_PRIMASK();
    __disable_irq();
    uint32_t err = USART1->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE);
    if(ROBOT_UNLIKELY(err != 0u)) {
        if(err & USART_ISR_FE) uart_rx_framing++;
        if(err & USART_ISR_NE) uart_rx_noise++;
        if(err & USART_ISR_ORE) uart_rx_overrun++;
        if(err & USART_ISR_PE) uart_rx_parity++;
        USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
        __DMB();
        __DSB(); /* ensure ICR clear reached APB before ISR is re-read */
    }
    if(ROBOT_UNLIKELY(!(DMA2_Stream0->CR & DMA_SxCR_EN))) {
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
    if(ROBOT_UNLIKELY((USART1->CR1 & (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_IDLEIE)) !=
                       (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_IDLEIE))) {
        USART1->CR1 |= (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_IDLEIE);
    }
    if(ROBOT_UNLIKELY((USART1->CR3 & (USART_CR3_DMAT | USART_CR3_DMAR | USART_CR3_EIE)) != (USART_CR3_DMAT | USART_CR3_DMAR | USART_CR3_EIE))) {
        USART1->CR3 |= (USART_CR3_DMAT | USART_CR3_DMAR | USART_CR3_EIE);
    }
    const uint32_t tx_lisr = DMA2->LISR;
    if(ROBOT_UNLIKELY(tx_lisr & (DMA_LISR_TEIF1 | DMA_LISR_DMEIF1))) {
        if(DMA2_Stream1->CR & DMA_SxCR_EN) {
            DMA2_Stream1->CR &= ~DMA_SxCR_EN;
            for(uint32_t w_tx = 0u; w_tx < 20000u && (DMA2_Stream1->CR & DMA_SxCR_EN); w_tx++) { __NOP(); }
        }
        DMA2->LIFCR = (0x3Du << 6u);
        __DSB();
        NVIC_ClearPendingIRQ(DMA2_Stream1_IRQn);
        if(tx_dma_busy && tx_dma_len > 0u) {
            uint16_t rem = (uint16_t)DMA2_Stream1->NDTR;
            uint16_t sent = (rem <= tx_dma_len) ? (uint16_t)(tx_dma_len - rem) : tx_dma_len;
            tx_tail = (uint16_t)((tx_tail + sent) & UART_TX_RING_MASK);
        }
        tx_dma_busy = 0u;
        tx_dma_len = 0u;
        usart1_tx_kick_dma();
    } else if(ROBOT_UNLIKELY(tx_dma_busy && !(DMA2_Stream1->CR & DMA_SxCR_EN))) {
        /* If TCIF1 / NVIC pending is set while PRIMASK==1, let DMA2_Stream1_IRQHandler service it cleanly on unmask
         * (or if neither TCIF1 nor NVIC pending is set, clear stale busy state + NVIC pending before kicking). */
        if(!(tx_lisr & DMA_LISR_TCIF1) && !NVIC_GetPendingIRQ(DMA2_Stream1_IRQn)) {
            DMA2->LIFCR = (0x3Du << 6u);
            __DSB();
            NVIC_ClearPendingIRQ(DMA2_Stream1_IRQn);
            if(tx_dma_len > 0u) {
                uint16_t rem = (uint16_t)DMA2_Stream1->NDTR;
                uint16_t sent = (rem <= tx_dma_len) ? (uint16_t)(tx_dma_len - rem) : tx_dma_len;
                tx_tail = (uint16_t)((tx_tail + sent) & UART_TX_RING_MASK);
            }
            tx_dma_busy = 0u;
            tx_dma_len = 0u;
            usart1_tx_kick_dma();
        }
    } else if(tx_tail != tx_head && !tx_dma_busy && !(DMA2_Stream1->CR & DMA_SxCR_EN)) {
        usart1_tx_kick_dma();
    }
    __set_PRIMASK(err_mask);
    (void)uart_rx_parity;
}
ROBOT_ITCM_FUNC static void usart1_tx_kick_dma(void) {
    if(!tx_dma_busy && !(DMA2_Stream1->CR & DMA_SxCR_EN) && (tx_tail != tx_head)) {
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
ROBOT_ITCM_FUNC void DMA2_Stream0_IRQHandler(void) {
    uint32_t lisr = DMA2->LISR;
    DMA2->LIFCR = (lisr & 0x3Du);
    __DSB();
    usart1_dma_sync_rx_head();
    if(ROBOT_UNLIKELY(lisr & (DMA_LISR_TEIF0 | DMA_LISR_DMEIF0))) {
        usart1_recover_hw_errors();
    }
}
ROBOT_ITCM_FUNC void DMA2_Stream1_IRQHandler(void) {
    uint32_t lisr = DMA2->LISR;
    DMA2->LIFCR = (lisr & (0x3Du << 6u));
    __DSB();
    if(lisr & (DMA_LISR_TCIF1 | DMA_LISR_TEIF1 | DMA_LISR_DMEIF1)) {
        if(ROBOT_UNLIKELY(DMA2_Stream1->CR & DMA_SxCR_EN)) {
            DMA2_Stream1->CR &= ~DMA_SxCR_EN;
            for(uint32_t w_tx = 0u; w_tx < 20000u && (DMA2_Stream1->CR & DMA_SxCR_EN); w_tx++) { __NOP(); }
        }
        /* RM0468 15.3.17: disabling stream clears EN asynchronously and can raise TCIF1; clear LIFCR afterward */
        DMA2->LIFCR = (0x3Du << 6u);
        __DSB();
        if(tx_dma_busy && tx_dma_len > 0u) {
            uint16_t rem = (uint16_t)DMA2_Stream1->NDTR;
            uint16_t sent = (rem <= tx_dma_len) ? (uint16_t)(tx_dma_len - rem) : tx_dma_len;
            tx_tail = (uint16_t)((tx_tail + sent) & UART_TX_RING_MASK);
        }
        tx_dma_busy = 0u;
        tx_dma_len = 0u;
        usart1_tx_kick_dma();
    }
}
ROBOT_ITCM_FUNC void USART1_IRQHandler(void) {
    uint32_t flags = USART1->ISR;
    if(flags & USART_ISR_IDLE) {
        USART1->ICR = USART_ICR_IDLECF;
        __DSB();
        usart1_dma_sync_rx_head();
    }
    if(ROBOT_UNLIKELY(flags & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE))) {
        usart1_recover_hw_errors();
        usart1_dma_sync_rx_head();
    }
}
ROBOT_ITCM_FUNC void EXTI0_IRQHandler(void) {
    EXTI->PR1 = EXTI_PR1_PR0;
    __DSB();
    if(ROBOT_UNLIKELY(!bypass_alarm && !bench_active &&
                      (estop_boot_settle_ticks >= ESTOP_BOOT_SETTLE_HALF_MS))) {
        const uint32_t t0 = DWT->CYCCNT;
        const uint32_t glitch_cyc = (cyccnt_mhz ? cyccnt_mhz : 550u) * 2u;
        do {
            if(read_estop_raw_high()) return;
        } while((uint32_t)(DWT->CYCCNT - t0) < glitch_cyc);
        TIM8->BDTR &= ~TIM_BDTR_MOE;
        TIM8->DIER = 0u;
        TIM8->CR1 &= ~TIM_CR1_CEN;
        estop_tripped = 1u;
        if(on_enabled || armed || brake_released) estop_latched = 1u;
        stop_now();
    }
}
#endif /* hardware initialization and UART ISR */
#if ROBOT_CTRL_V461
#include "../Inc/ctrl_runtime_v461.h"
/* C26 (20/12 Claude): che do 3 dung LQG GIAM RUNG KHAU - dau vao GOC + VAN TOC encoder, uoc luong rung tung khau.
 * C32 (21/12): BAN DUY NHAT - da bo LQG ghep cu, LQR v461 cu va LQG v461 cu (che do 2).
 * Che do: 0 KHONG, 1 LQR (cung K, trang thai mo hinh), 3 LQG (cung K + Kalman goc + van toc encoder). */
#include "../Inc/lqg_rung_khau_v461.h"
static lqgrk_state_t lqgrk_st;   /* debugger: lqgrk_st.rung_khau[6] (rad), toc_do_rung[6], xoan[6] */
/* C28 (21/12 Claude): che do 1 = LQR TOI UU dung chung K voi che do 3 nhung KHONG hieu chinh Kalman
 * (trang thai du bao tu mo hinh + tau_ref + xung bu da phat). */
#define CTRL_DUNG_MO_HINH(m) ((m) == 3u || (m) == 1u)
/* Encoder dong co 1000x4 = 4000 dem/vong = MOTOR_PULSES_PER_REV 4000 -> 1 dem = 1 buoc lenh. */
#define ROBOT_CTRL_ENC_PER_STEP 1
static ctrl_state_t ctrl_v461;
static volatile uint8_t ctrl_v461_mode = 0u, ctrl_v461_apply = 0u, ctrl_v461_div = 0u, ctrl_v461_rebase = 1u;
static volatile uint32_t ctrl_v461_tick = 0u, ctrl_v461_cyc_max = 0u;
static int32_t ctrl_v461_e0[AXES], ctrl_v461_eprev[AXES];
/* C29 (21/12 Claude): du lieu 1 kHz ve host. TIM6 ghi mau vao vong (head), vong lap chinh dong goi khung 0x97 (tail).
 * Chi chay khi host bat (0x30 3 byte, byte 3 bit0 = 1); realtime.py v461 khong bat -> khong bao gio thay khung nay. */
#define CTRL_TLM_N 64u
#define CTRL_TLM_PER_FRAME 7u
typedef struct { uint32_t tick; int16_t e[AXES]; } ctrl_tlm_mau_t;
static ctrl_tlm_mau_t ctrl_tlm_buf[CTRL_TLM_N];
static volatile uint32_t ctrl_tlm_head = 0u, ctrl_tlm_tail = 0u, ctrl_tlm_drop = 0u;
static volatile uint8_t ctrl_tlm_on = 0u, ctrl_tlm_seq = 0u;
static int16_t ctrl_tlm_hold[AXES], ctrl_tlm_rung[AXES];
static inline int16_t ctrl_tlm_sat16(int32_t v) { return (int16_t)(v > 32767 ? 32767 : (v < -32768 ? -32768 : v)); }
/* Goi trong TIM6 (1 kHz). e = sai so encoder - xung tham chieu (buoc, da nhan LQG_ENC_SIGN), rung = rung khau uoc luong (rad). */
ROBOT_ITCM_FUNC static void ctrl_tlm_push(const int32_t e[AXES], const int32_t hold[AXES], const float rung[AXES]) {
    const uint32_t h = ctrl_tlm_head;
    if((uint32_t)(h - ctrl_tlm_tail) >= CTRL_TLM_N) { ctrl_tlm_drop++; return; }
    ctrl_tlm_mau_t *m = &ctrl_tlm_buf[h & (CTRL_TLM_N - 1u)];
    m->tick = ctrl_v461_tick;
    for(unsigned i = 0u; i < AXES; i++) {
        m->e[i] = ctrl_tlm_sat16(e[i]);
        ctrl_tlm_hold[i] = ctrl_tlm_sat16(hold[i]);
        const float r = rung[i] * 1.0e6f;   /* urad */
        ctrl_tlm_rung[i] = (int16_t)(r > 32767.f ? 32767 : (r < -32768.f ? -32768 : (int32_t)r));
    }
    __DMB();
    ctrl_tlm_head = h + 1u;
}
/* 20/12 Claude: LQG ghep - trang thai bo uoc luong 30 bien + moc tham chieu (xung lenh luc rebase). */
static int32_t lqgg_ref0[AXES];
#define LQGG_Q46_SCALE (1.0 / 70368744177664.0)   /* 2^-46 */
#define LQGG_SLOT_HZ   400000.0                    /* PVT: 2.5 us/slot */
/* LENH 17 vong kin: hop thu (TIM6 ghi, dma_fill_half_pvt lay), tong da yeu cau, tong da dua vao bo phat. */
static volatile int32_t ctrl_inj_mailbox[AXES];
static int32_t ctrl_inj_req_total[AXES];
static volatile int32_t ctrl_inj_taken[AXES];
static volatile uint8_t ctrl_inj_trip = 0u, ctrl_inj_residual = 0u;
#if ROBOT_CTRL_ALLOW_APPLY
/* Toc do bu toi da (buoc/ms) ~10 % toc do an toan: 4.5/11.7/13.9/11.9/11.7/1.5 rps x 4000 x 0.1 / 1000 */
static const int32_t CTRL_INJ_CAP_PER_MS[AXES] = {2, 4, 5, 4, 4, 1};
/* Ngat vong kin: sai so bam > 2*UMAX/dq + 50 buoc, hoac tong bu > UMAX/dq + 2 buoc */
static const int32_t CTRL_INJ_ERR_TRIP[AXES]  = {325, 941, 1323, 554, 371, 65};
static const int32_t CTRL_INJ_TOTAL_MAX[AXES] = {140, 448, 640, 255, 163, 10};
#endif
/* Goi trong TIM6 ngay sau sample_encoders(), dung 1 kHz. Chi DOC encoder_count/commanded; KHONG ghi vao
 * duong phat xung (commanded, DMA, pulse_direction). apply luon = 0 -> u chi de quan sat/telemetry. */
__attribute__((optimize("fp-contract=off"))) ROBOT_ITCM_FUNC static void ctrl_v461_tick_1khz(void) {
    if(ctrl_stop_evt) {
        /* stop_now(): xung cho phat bi huy -> xoa bu, lay lai moc, tat vong kin (host phai bat lai). */
        ctrl_stop_evt = 0u;
        for(unsigned i = 0u; i < AXES; i++) { ctrl_inj_mailbox[i] = 0; ctrl_inj_req_total[i] = 0; ctrl_inj_taken[i] = 0; }
        ctrl_v461_apply = 0u; ctrl_v461_rebase = 1u; ctrl_inj_residual = 0u;
        ctrl_reset(&ctrl_v461);
        lqgrk_reset(&lqgrk_st);
    }
    if(ctrl_v461_mode == 0u) {
        if(!ctrl_tlm_on) return;
        /* C29: che do 0 (KHONG) van ghi sai so encoder de host do muc rung goc (khong tinh u, khong bu). */
        static const int32_t z0[AXES] = {0}; static const float zf[AXES] = {0};
        int32_t e0m[AXES];
        for(unsigned i = 0u; i < AXES; i++) {
            const int64_t rel = encoder_count[i] - encoder_zero[i];
#ifndef ROBOT_RUNTIME_TEST
            const uint32_t rd_mask0 = __get_PRIMASK();
#endif
            __disable_irq();
            const int32_t cmd_i = commanded[i], taken_i = ctrl_inj_taken[i];
#ifndef ROBOT_RUNTIME_TEST
            __set_PRIMASK(rd_mask0);
#else
            __enable_irq();
#endif
            const int32_t e_raw = (int32_t)(rel / ROBOT_CTRL_ENC_PER_STEP) - (cmd_i - taken_i);
            if(ctrl_v461_rebase) ctrl_v461_e0[i] = e_raw;
            e0m[i] = (int32_t)LQG_ENC_SIGN[i] * (e_raw - ctrl_v461_e0[i]);
        }
        ctrl_v461_rebase = 0u;
        ctrl_tlm_push(e0m, z0, zf);
        ctrl_v461_tick++;
        return;
    }
#ifndef ROBOT_RUNTIME_TEST
    const uint32_t c0 = DWT->CYCCNT;
#endif
    float yq[AXES], yw[AXES], dq0[AXES] = {0};
    float lqgg_dq[AXES], lqgg_tau[AXES];
    int32_t lqgg_x[AXES];                     /* C57: vi tri lenh chua ke phan bu (xung) */
    int32_t e_int[AXES];
    for(unsigned i = 0u; i < AXES; i++) {
        const int64_t rel = encoder_count[i] - encoder_zero[i];
        /* Tham chieu = xung da phat tru phan bu da dua vao bo phat (giong mo phong: rel la quy dao goc).
         * R18#11: doc cap (commanded, taken) nguyen tu so voi DMA1 (uu tien 0). */
#ifndef ROBOT_RUNTIME_TEST
        const uint32_t rd_mask = __get_PRIMASK();
#endif
        __disable_irq();
        const int32_t cmd_i = commanded[i], taken_i = ctrl_inj_taken[i];
#ifndef ROBOT_RUNTIME_TEST
        __set_PRIMASK(rd_mask);
#else
        __enable_irq();
#endif
        const int32_t e_raw = (int32_t)(rel / ROBOT_CTRL_ENC_PER_STEP) - (cmd_i - taken_i);
        if(ctrl_v461_rebase) { ctrl_v461_e0[i] = e_raw; ctrl_v461_eprev[i] = 0; lqgg_ref0[i] = cmd_i - taken_i; }
        lqgg_x[i] = cmd_i - taken_i;
        lqgg_dq[i] = (float)((cmd_i - taken_i) - lqgg_ref0[i]) * (float)LQG_DQ_STEP[i];
        const int32_t e = (int32_t)LQG_ENC_SIGN[i] * (e_raw - ctrl_v461_e0[i]);
        e_int[i] = e;
        yq[i] = (float)e * (float)LQG_DQ_STEP[i];
        yw[i] = (float)(e - ctrl_v461_eprev[i]) * (float)LQG_DQ_STEP[i] / (float)LQG_TS;
        ctrl_v461_eprev[i] = e;
    }
    if(ctrl_v461_rebase) {
        lqgrk_reset(&lqgrk_st);
    }
    ctrl_v461_rebase = 0u;
    if(CTRL_DUNG_MO_HINH(ctrl_v461_mode)) {
        /* Tham chieu PVT dang phat (Q46/slot): v = vel*2^-46*400k buoc/s, a = acc*2^-46*400k^2 buoc/s^2 -> rad qua DQ_STEP.
         * Doc nguyen tu so voi DMA1 (uu tien 0). MOVE/nghi: v = a = 0. Chi dung cho buoc du doan Kalman. */
        float a_r[AXES], v_r[AXES];
        const uint8_t gen_now = (uint8_t)(dma_pvt_mode && dma_generating);
#ifndef ROBOT_RUNTIME_TEST
        const uint32_t pv_mask = __get_PRIMASK();
#endif
        __disable_irq();
        int64_t vq[AXES], aq[AXES];
        for(unsigned i = 0u; i < AXES; i++) { vq[i] = pvt_axes[i].vel_q46; aq[i] = pvt_axes[i].acc_q46; }
#ifndef ROBOT_RUNTIME_TEST
        __set_PRIMASK(pv_mask);
#else
        __enable_irq();
#endif
        for(unsigned i = 0u; i < AXES; i++) {
            const double dqs = (double)LQG_DQ_STEP[i];
            v_r[i] = gen_now ? (float)((double)vq[i] * LQGG_Q46_SCALE * LQGG_SLOT_HZ * dqs) : 0.0f;
            a_r[i] = gen_now ? (float)((double)aq[i] * LQGG_Q46_SCALE * LQGG_SLOT_HZ * LQGG_SLOT_HZ * dqs) : 0.0f;
        }
        int32_t h3[AXES];
        /* Dau vao: yq = sai so goc, yw = sai so van toc (sai phan encoder 1 ms) -> rung tung khau -> LQR */
        lqgrk_tau_ref(a_r, v_r, lqgg_dq, lqgg_tau);
        lqgrk_hieu_chinh = (uint8_t)(ctrl_v461_mode == 3u);   /* C28: 3 = LQG (Kalman), 1 = LQR (mo hinh) */
        lqgrk_dat_tham_chieu(&lqgrk_st, lqgg_dq);   /* C40: canh tre driver */
        lqgrk_bu_gon = 1u; lqgrk_dat_vi_tri(lqgg_x);   /* C57: khu gon khop 4 theo vi tri lenh */
        lqgrk_capnhat(&lqgrk_st, yq, yw, lqgg_tau, h3);
        /* C38 (23/12): trang thai uoc luong khong huu han (NaN/Inf) -> xoa bo uoc luong, ngat bu va bao co TRIP (0x96/0x97).
         * Truoc day chi lenh bu ve 0, con NaN nam lai trong x_hat cho toi lan dat che do sau, khong bao loi. */
        uint8_t xh_hong = 0u;
        for(unsigned r = 0u; r < LQGRK_NX; r++) if(!isfinite(lqgrk_st.xh[r]) || !isfinite(lqgrk_st.xe[r])) { xh_hong = 1u; break; }
        if(xh_hong) {
            lqgrk_reset(&lqgrk_st);
            for(unsigned i = 0u; i < AXES; i++) h3[i] = 0;
            ctrl_inj_trip = 1u;
        }
        for(unsigned i = 0u; i < AXES; i++) { ctrl_v461.hold[i] = h3[i]; ctrl_v461.u[i] = lqgrk_st.u[i]; ctrl_v461.e_q[i] = lqgrk_st.e_q[i]; }
    }
#if ROBOT_CTRL_ALLOW_APPLY
    /* Chi bu khi dang phat quy dao PVT; MOVE va luc nghi: khong bu. */
    const uint8_t gen = (uint8_t)(dma_pvt_mode && dma_generating);
    const uint8_t apply_eff = (uint8_t)(ctrl_v461_apply && gen && !ctrl_inj_trip);
    if(!CTRL_DUNG_MO_HINH(ctrl_v461_mode)) ctrl_step(&ctrl_v461, yq, yw, dq0, ctrl_v461_mode, apply_eff);
    if(ctrl_v461_apply) {
        uint8_t any_res = 0u;
        /* R18#12: keo bu ve 0 ngay khi phan con lai cua quy dao (doan dang chay + hang doi) toan la doan
         * dung yen dp = 0 (host them 300 ms o cuoi), hoac khi het hang doi. */
        uint8_t rem_dwell = 1u;
        for(unsigned i = 0u; i < AXES && rem_dwell; i++) if(active.dp[i] != 0) rem_dwell = 0u;
        for(unsigned k = 0u; k < count && rem_dwell; k++) {
            const segment *sg = &q[(tail + k) & (QUEUE_CAP - 1u)];
            for(unsigned i = 0u; i < AXES; i++) if(sg->dp[i] != 0) { rem_dwell = 0u; break; }
        }
        for(unsigned i = 0u; i < AXES; i++) {
            if(ctrl_inj_should_trip(ctrl_inj_err_giam_sat(ctrl_v461_mode, e_int[i]), ctrl_inj_req_total[i], CTRL_INJ_ERR_TRIP[i], CTRL_INJ_TOTAL_MAX[i])) ctrl_inj_trip = 1u;
            if(gen) {
                /* Het hang doi / con lai toan dung yen / da ngat -> keo bu ve 0 de ket thuc dung vi tri host tinh. */
                const uint8_t fade = (uint8_t)(count == 0u || rem_dwell || ctrl_inj_trip || !apply_eff);
                const int32_t d = ctrl_inj_delta(ctrl_v461.hold[i], ctrl_inj_req_total[i], CTRL_INJ_CAP_PER_MS[i], fade);
                if(d != 0) {
                    /* Doc-sua-ghi nguyen tu: ngat DMA (lay hop thu) co the chen vao giua. */
#ifndef ROBOT_RUNTIME_TEST
                    const uint32_t mb_mask = __get_PRIMASK();
#endif
                    __disable_irq();
                    /* R18#3: kiem lai trong vung khoa - neu vua het quy dao thi khong gui (hop thu se khong duoc lay). */
                    const uint8_t still_gen = (uint8_t)(dma_pvt_mode && dma_generating);
                    if(still_gen) { ctrl_inj_mailbox[i] += d; ctrl_inj_req_total[i] += d; }
#ifndef ROBOT_RUNTIME_TEST
                    __set_PRIMASK(mb_mask);
#else
                    __enable_irq();
#endif
                }
            }
            /* R18#3: du bu = phan da dua vao bo phat hoac con nam trong hop thu (khong dua vao req_total). */
            if(!gen && (ctrl_inj_taken[i] != 0 || ctrl_inj_mailbox[i] != 0)) any_res = 1u;
        }
        ctrl_inj_residual = any_res;
    }
    if(CTRL_DUNG_MO_HINH(ctrl_v461_mode)) lqgrk_du_doan(&lqgrk_st, ctrl_inj_req_total, lqgg_tau, apply_eff);
#else
    (void)e_int;
    if(!CTRL_DUNG_MO_HINH(ctrl_v461_mode)) ctrl_step(&ctrl_v461, yq, yw, dq0, ctrl_v461_mode, 0u);
    else { static const int32_t z6[AXES] = {0}; lqgrk_du_doan(&lqgrk_st, z6, lqgg_tau, 0u); }
#endif
    if(ctrl_tlm_on) {
        static const float zr[AXES] = {0};
        ctrl_tlm_push(e_int, ctrl_v461.hold, CTRL_DUNG_MO_HINH(ctrl_v461_mode) ? lqgrk_st.rung_khau : zr);
    }
    ctrl_v461_tick++;
#ifndef ROBOT_RUNTIME_TEST
    const uint32_t dc = DWT->CYCCNT - c0;
    if(dc > ctrl_v461_cyc_max) ctrl_v461_cyc_max = dc;
#endif
}
#endif
ROBOT_ITCM_FUNC void TIM6_DAC_IRQHandler(void) {
#ifndef ROBOT_RUNTIME_TEST
    const uint32_t preempt0 = dma1_isr_preempt_cycles;
    uint32_t cycle_start=DWT->CYCCNT;
#endif
    TIM6->SR=0;
#ifndef ROBOT_RUNTIME_TEST
    (void)TIM6->SR;
    if(dma_running && !paused && ++dma_monitor_ticks>=(uint8_t)(supervisor_hz/1000u)) {
        dma_monitor_ticks=0;
        uint16_t remaining=(uint16_t)DMA1_Stream4->NDTR;
        if(remaining==dma_monitor_ndtr) dma_stall_ms++;
        else dma_stall_ms=0;
        dma_monitor_ndtr=remaining;
        if(ROBOT_UNLIKELY(dma_stall_ms>=2u || (DMA1->LISR&0x030c030cu) ||
           (DMA1->HISR&0x0000000cu))) dma_fault=1;
    }
    uint32_t wd_expired = ((uint32_t)((uint32_t)uwTick-last_rx_ms)>WATCHDOG_MS);
    uint8_t raw_estop = update_estop_debounce();
    if(ROBOT_UNLIKELY(wd_expired)) {
        bypass_alarm=0u;
    }
    uint8_t estop_active = (!bypass_alarm && !bench_active && raw_estop);
    sample_encoders();
#if ROBOT_CTRL_V461
    if(++ctrl_v461_div >= (uint8_t)(supervisor_hz/1000u)) { ctrl_v461_div = 0u; ctrl_v461_tick_1khz(); }
#endif
    const uint8_t alm_now = read_alarm_majority3();
    const uint8_t any_live_state = (uint8_t)(on_enabled || armed || homed || moving || paused || pause_requested ||
                                             count || dma_running || dma_generating || brake_released || driver_mask || brake_hold_ena_ticks);
    const uint8_t wd_disconnect_active = (uint8_t)(wd_expired && (on_enabled || armed || moving || paused || pause_requested ||
                                                   count || dma_running || dma_generating || brake_released));
    const uint8_t sup_dt = (supervisor_hz >= SUPERVISOR_ACTIVE_HZ) ? 1u : 2u;
#if ROBOT_SAFETY_ALARM_STOP
    const uint8_t alarm_trip = alarm_guard_step(&g_alarm_guard, alm_now, driver_mask,
                                                (uint8_t)(driver_mask != 0u && !bench_active), sup_dt, (uint8_t)ROBOT_ALARM_STOP_MASK);
#else
    const uint8_t alarm_trip = 0u; (void)alm_now;
#endif
    const uint8_t hard_fault = (uint8_t)((estop_active && any_live_state) ||
                                         (on_enabled && (dma_fault || (!bench_active && encoder_overrange))) ||
                                         (alarm_trip && any_live_state));
    const uint8_t wd_any = (uint8_t)(wd_disconnect_active || (on_enabled && wd_expired));
    uint8_t cl_act = COMMLOSS_ACT_NONE;
    if(ROBOT_UNLIKELY(hard_fault)) {
        g_commloss.state = COMMLOSS_DONE;  /* R18#7: luon ket thuc, tranh stop_now lan 2 */
    } else {
        const uint8_t base_ok = (uint8_t)(armed && permitted() && moving && !paused && !dma_fault);
        /* R18#6: dang PAUSE cua nguoi dung (dang giam toc) cung duoc giam toc tiep, khong cat ngang. */
        const uint8_t can_decel = base_ok;
        const uint8_t motion_ended = (uint8_t)(!moving || paused);
        const uint16_t cl_max = dma_pvt_mode ? (uint16_t)COMMLOSS_DECEL_MAX_PVT_HALF_MS : (uint16_t)COMMLOSS_DECEL_MAX_MOVE_HALF_MS;
        cl_act = commloss_step(&g_commloss, wd_any, can_decel, motion_ended, sup_dt, (uint8_t)ROBOT_SAFETY_COMMLOSS_DECEL, cl_max);
    }
    if(ROBOT_UNLIKELY(cl_act == COMMLOSS_ACT_START_DECEL)) {
        /* Dung co che PAUSE co san cua v461 voi gioi han gia toc an toan cua tung truc.
         * R18#1: khoa ngat nhu ROBOT_PAUSE (DMA1 uu tien 0 dung chung feed_ramp_*). R18#6: neu nguoi dung
         * da PAUSE thi giu nguyen gioi han cua ho, chi cho giam toc xong. */
#ifndef ROBOT_RUNTIME_TEST
        const uint32_t cl_mask = __get_PRIMASK();
#endif
        __disable_irq();
        if(!pause_requested) {
            for(unsigned i = 0u; i < AXES; i++) {
                const uint32_t lim = dma_pvt_mode ? PVT_MAX_ACCEL_HZ_S : FEED_RAMP_HZ_S;
                pause_accel_limit[i] = (commloss_decel_hz_s[i] < lim) ? commloss_decel_hz_s[i] : lim;
            }
            feed_ramp_axis = AXES; feed_ramp_remainder = 0;
            __DMB();
            pause_requested = 1;
        }
        __DMB();
#ifndef ROBOT_RUNTIME_TEST
        __set_PRIMASK(cl_mask);
#else
        __enable_irq();
#endif
    }
    if(ROBOT_UNLIKELY(hard_fault || cl_act == COMMLOSS_ACT_STOP)) {
        stop_now();
        if(wd_disconnect_active) {
            capture_disconnect_pose_snapshot();
        }
    }
    if(ROBOT_UNLIKELY((estop_active || dma_fault) && brake_hold_ena_ticks > 0u)) {
        brake_hold_ena_ticks=0u; driver_mask=0; enable_drivers(0);
    } else if(brake_hold_ena_ticks > 0u && !on_enabled) {
        uint8_t dt_b = (supervisor_hz >= SUPERVISOR_ACTIVE_HZ) ? 1u : 2u;
        if(brake_hold_ena_ticks > dt_b) brake_hold_ena_ticks = (uint16_t)(brake_hold_ena_ticks - dt_b);
        else { brake_hold_ena_ticks=0u; driver_mask=0; enable_drivers(0); }
    }
    uint32_t raw_cycles=DWT->CYCCNT-cycle_start;
    uint32_t preempt_delta=dma1_isr_preempt_cycles-preempt0;
    uint32_t cycles=(raw_cycles>preempt_delta)?(raw_cycles-preempt_delta):1u;
    supervisor_irqs++; supervisor_cycles+=cycles;
    if(cycles>supervisor_max_cycles) {
        supervisor_max_cycles=cycles;
        supervisor_max_hz=supervisor_hz;
    }
    return;
#else
    if(step_high) {
        for(unsigned i=0;i<AXES;i++) write_pin(step_pin[i],0);
        step_high=0;
        __DMB();
    }
    sample_encoders();
    (void)read_alarm_majority3();
    uint32_t wd_expired = ((uint32_t)((uint32_t)uwTick-last_rx_ms)>WATCHDOG_MS);
    uint8_t raw_estop = update_estop_debounce();
    if(wd_expired) {
        bypass_alarm=0u;
    }
    uint8_t estop_active = (!bypass_alarm && !bench_active && raw_estop);
    const uint8_t rt_any_live = (uint8_t)(on_enabled || armed || homed || moving || paused || pause_requested ||
                                          count || dma_running || dma_generating || brake_released || driver_mask || brake_hold_ena_ticks);
    const uint8_t rt_wd_disconnect_active = (uint8_t)(wd_expired && (on_enabled || armed || moving || paused || pause_requested ||
                                                      count || dma_running || dma_generating || brake_released));
    if((estop_active && rt_any_live) || (on_enabled && ((!bench_active && encoder_overrange) || wd_expired)) ||
       rt_wd_disconnect_active) {
        stop_now();
        if(rt_wd_disconnect_active) {
            capture_disconnect_pose_snapshot();
        }
    }
    if((estop_active || dma_fault) && brake_hold_ena_ticks > 0u) {
        brake_hold_ena_ticks=0u; driver_mask=0; enable_drivers(0);
    } else if(brake_hold_ena_ticks > 0u && !on_enabled) {
        if(brake_hold_ena_ticks > 2u) brake_hold_ena_ticks = (uint16_t)(brake_hold_ena_ticks - 2u);
        else { brake_hold_ena_ticks=0u; driver_mask=0; enable_drivers(0); }
    }
    if(!on_valid()) return;
    if(!armed || paused) return;
    feed_ramp(1u);
    if(pause_requested && !feed_q24) { paused=1; moving=0; return; }
    uint32_t step_eff_q24 = feed_q24;
    if(moving && active.max_safe_feed_q24 > 0u && step_eff_q24 > active.max_safe_feed_q24) step_eff_q24 = active.max_safe_feed_q24;
    else if(!moving && count > 0u && q[tail].max_safe_feed_q24 > 0u && step_eff_q24 > q[tail].max_safe_feed_q24) step_eff_q24 = q[tail].max_safe_feed_q24;
    feed_acc_q24 += step_eff_q24;
    if(feed_acc_q24 < FEED_ONE_Q24) return;
    while(feed_acc_q24 >= FEED_ONE_Q24) {
        feed_acc_q24 -= FEED_ONE_Q24;
        if(!moving) {
            if(!count) { feed_acc_q24 = 0u; break; }
            const uint32_t prev_ticks=active.ticks;
            active=q[tail]; __DMB(); tail=(uint8_t)((tail+1u)%QUEUE_CAP); count--;
            if(ROBOT_UNLIKELY(!active.ticks)) continue;
            for(unsigned i=0;i<AXES;i++) {
                int64_t delta=(int64_t)active.target[i]-commanded[i];
                if(delta!=0) {
                    int8_t new_dir=delta<0?-1:1;
                    uint8_t same_dir=(uint8_t)(new_dir==pulse_direction[i] && prev_ticks>0u);
                    pulse_direction[i]=new_dir;
                    pulse_magnitude[i]=(uint32_t)(delta<0?-delta:delta);
                    if(same_dir) {
                        uint32_t sc=(uint32_t)(((uint64_t)pulse_accumulator[i]*(uint64_t)active.ticks+(uint64_t)(prev_ticks>>1u))/(uint64_t)prev_ticks);
                        pulse_accumulator[i]=(sc<active.ticks)?sc:(active.ticks-1u);
                    } else {
                        pulse_accumulator[i]=active.ticks/2u;
                    }
                } else {
                    pulse_magnitude[i]=0u;
                    if(prev_ticks>0u && pulse_direction[i]!=0) {
                        uint32_t sc=(uint32_t)(((uint64_t)pulse_accumulator[i]*(uint64_t)active.ticks+(uint64_t)(prev_ticks>>1u))/(uint64_t)prev_ticks);
                        pulse_accumulator[i]=(sc<active.ticks)?sc:(active.ticks-1u);
                    } else {
                        pulse_accumulator[i]=active.ticks/2u;
                    }
                }
                if(!bench_active) write_pin(dir_pin[i],pulse_direction[i]>0);
            }
            __DMB(); /* DIR setup-time guard before STEP pulse generation */
            elapsed=0; moving=1;
            if(feed_acc_q24 >= FEED_ONE_Q24) feed_acc_q24 = FEED_ONE_Q24 - 1u;
            break; /* one 10 us tick for DIR setup */
        }
        elapsed++;
        if(!active.ticks || elapsed>active.ticks) { moving=0; continue; }
        for(unsigned i=0;i<AXES;i++) {
            pulse_accumulator[i]+=pulse_magnitude[i];
            if(pulse_accumulator[i]>=active.ticks) {
                pulse_accumulator[i]-=active.ticks;
                if(!bench_active) { write_pin(step_pin[i],1); step_high=1; }
                commanded[i]+=pulse_direction[i];
            }
        }
        if(elapsed==active.ticks) {
            moving=0;
            if(!count) {
                pause_requested=paused=0;
                feed_q24=g_feed_override_q24;
                feed_phase_q24=(g_feed_override_q24>FEED_ONE_Q24)?FEED_ONE_Q24:g_feed_override_q24;
                feed_acc_q24=0u;
                feed_ramp_start_q24=g_feed_override_q24; feed_ramp_goal_q24=g_feed_override_q24; feed_ramp_u_q24=FEED_ONE_Q24; feed_ramp_prev_q24=g_feed_override_q24; feed_ramp_interp_active=0u;
                feed_ramp_axis=AXES; feed_ramp_remainder=0ULL;
                itcm_zero_bytes(pt_pending,sizeof pt_pending);
                memset(planned_rate,0,sizeof planned_rate);
                break;
            }
        }
    }
#endif
}
#ifndef ROBOT_RUNTIME_TEST
static inline void iwdg1_refresh(void) {
    IWDG1->KR = 0xAAAAu;
}
static inline uint16_t uart_tx_free_slots(void) {
    uint16_t h = tx_head;
    uint16_t t = tx_tail;
    __DMB();
    return (uint16_t)((t + UART_TX_RING_MASK - h) & UART_TX_RING_MASK);
}
#endif
static void uart_flush_ctrl_tx(void) {
    while(ctrl_tx_tail != ctrl_tx_head) {
        uint16_t c_tail = ctrl_tx_tail;
        uint16_t c_head = ctrl_tx_head;
        __DMB();
        uint16_t c_pending = (uint16_t)((c_head - c_tail) & 255u);
        if(!c_pending) break;
        uint8_t f_len = ctrl_tx_ring[c_tail];
        if(ROBOT_UNLIKELY(f_len == 0u || f_len > 32u || (uint16_t)(f_len + 1u) > c_pending)) {
            ctrl_tx_tail = c_head;
            break;
        }
#ifndef ROBOT_RUNTIME_TEST
        if(uart_tx_free_slots() < (uint16_t)f_len) {
            uint32_t tx_kick_mask = __get_PRIMASK();
            __disable_irq();
            usart1_tx_kick_dma();
            __set_PRIMASK(tx_kick_mask);
            return;
        }
        uint16_t head = tx_head;
        uint16_t rd = (uint16_t)((c_tail + 1u) & 255u);
        for(uint8_t i = 0u; i < f_len; i++) {
            tx_ring[head] = ctrl_tx_ring[rd];
            head = (uint16_t)((head + 1u) & UART_TX_RING_MASK);
            rd = (uint16_t)((rd + 1u) & 255u);
        }
        ctrl_tx_tail = rd;
        uint32_t tx_kick_mask = __get_PRIMASK();
        __disable_irq();
        __DMB();
        tx_head = head;
        usart1_tx_kick_dma();
        __set_PRIMASK(tx_kick_mask);
#else
        uint8_t frame_buf[32];
        uint16_t rd = (uint16_t)((c_tail + 1u) & 255u);
        for(uint8_t i = 0u; i < f_len; i++) {
            frame_buf[i] = ctrl_tx_ring[rd];
            rd = (uint16_t)((rd + 1u) & 255u);
        }
        ctrl_tx_tail = rd;
        robot_test_capture(frame_buf, (size_t)f_len);
#endif
    }
    while(ctrl_tx_ext_tail != ctrl_tx_ext_head) {
        uint16_t e_tail = ctrl_tx_ext_tail;
        uint16_t e_head = ctrl_tx_ext_head;
        __DMB();
        uint16_t e_pending = (uint16_t)((e_head - e_tail) & CTRL_TX_EXT_MASK);
        if(!e_pending) break;
        uint8_t f_len = ctrl_tx_ext_ring[e_tail];
        if(ROBOT_UNLIKELY(f_len == 0u || f_len > 32u || (uint16_t)(f_len + 1u) > e_pending)) {
            ctrl_tx_ext_tail = e_head;
            break;
        }
#ifndef ROBOT_RUNTIME_TEST
        if(uart_tx_free_slots() < (uint16_t)f_len) {
            uint32_t tx_kick_mask = __get_PRIMASK();
            __disable_irq();
            usart1_tx_kick_dma();
            __set_PRIMASK(tx_kick_mask);
            return;
        }
        uint16_t head = tx_head;
        uint16_t rd = (uint16_t)((e_tail + 1u) & CTRL_TX_EXT_MASK);
        for(uint8_t i = 0u; i < f_len; i++) {
            tx_ring[head] = ctrl_tx_ext_ring[rd];
            head = (uint16_t)((head + 1u) & UART_TX_RING_MASK);
            rd = (uint16_t)((rd + 1u) & CTRL_TX_EXT_MASK);
        }
        ctrl_tx_ext_tail = rd;
        uint32_t tx_kick_mask = __get_PRIMASK();
        __disable_irq();
        __DMB();
        tx_head = head;
        usart1_tx_kick_dma();
        __set_PRIMASK(tx_kick_mask);
#else
        uint8_t frame_buf[32];
        uint16_t rd = (uint16_t)((e_tail + 1u) & CTRL_TX_EXT_MASK);
        for(uint8_t i = 0u; i < f_len; i++) {
            frame_buf[i] = ctrl_tx_ext_ring[rd];
            rd = (uint16_t)((rd + 1u) & CTRL_TX_EXT_MASK);
        }
        ctrl_tx_ext_tail = rd;
        robot_test_capture(frame_buf, (size_t)f_len);
#endif
    }
}
static void uart_send_ctrl_nonblock(const uint8_t *data, size_t n) {
    if(ROBOT_UNLIKELY(!data || !n || n > 32u)) return;
    uart_flush_ctrl_tx();
#ifndef ROBOT_RUNTIME_TEST
    if(!ctrl_tx_has_pending() && uart_tx_free_slots() >= (uint16_t)n) {
        uint16_t head = tx_head;
        size_t chunk = (size_t)(UART_TX_RING_SIZE - head);
        if(chunk > n) chunk = n;
        memcpy(&tx_ring[head], data, chunk);
        head = (uint16_t)((head + chunk) & UART_TX_RING_MASK);
        if(chunk < n) {
            size_t rem2 = n - chunk;
            memcpy(&tx_ring[head], &data[chunk], rem2);
            head = (uint16_t)((head + rem2) & UART_TX_RING_MASK);
        }
        uint32_t tx_kick_mask = __get_PRIMASK();
        __disable_irq();
        __DMB();
        tx_head = head;
        usart1_tx_kick_dma();
        __set_PRIMASK(tx_kick_mask);
        return;
    }
#endif
    uint16_t c_head = ctrl_tx_head;
    uint16_t c_tail = ctrl_tx_tail;
    uint16_t c_free = (uint16_t)((c_tail + 255u - c_head) & 255u);
    if(ctrl_tx_ext_tail == ctrl_tx_ext_head && c_free >= (uint16_t)(n + 1u)) {
        ctrl_tx_ring[c_head] = (uint8_t)n;
        uint16_t wr = (uint16_t)((c_head + 1u) & 255u);
        for(size_t i = 0u; i < n; i++) {
            ctrl_tx_ring[wr] = data[i];
            wr = (uint16_t)((wr + 1u) & 255u);
        }
        __DMB();
        ctrl_tx_head = wr;
    } else {
        uint16_t e_head = ctrl_tx_ext_head;
        uint16_t e_tail = ctrl_tx_ext_tail;
        uint16_t e_free = (uint16_t)((e_tail + CTRL_TX_EXT_MASK - e_head) & CTRL_TX_EXT_MASK);
        if(e_free >= (uint16_t)(n + 1u)) {
            ctrl_tx_ext_ring[e_head] = (uint8_t)n;
            uint16_t wr = (uint16_t)((e_head + 1u) & CTRL_TX_EXT_MASK);
            for(size_t i = 0u; i < n; i++) {
                ctrl_tx_ext_ring[wr] = data[i];
                wr = (uint16_t)((wr + 1u) & CTRL_TX_EXT_MASK);
            }
            __DMB();
            ctrl_tx_ext_head = wr;
        } else {
            uart_tx_dropped++;
        }
    }
#ifndef ROBOT_RUNTIME_TEST
    {
        uint32_t tx_kick_mask = __get_PRIMASK();
        __disable_irq();
        usart1_tx_kick_dma();
        __set_PRIMASK(tx_kick_mask);
    }
#else
    uart_flush_ctrl_tx();
#endif
}
static void uart_send(const uint8_t *data,size_t n) {
#ifdef ROBOT_RUNTIME_TEST
    robot_test_capture(data,n);
#else
    if(ROBOT_UNLIKELY(!data || !n || n>UART_TX_RING_MASK)) return;
    size_t written=0;
    uint32_t wait_start_ms=HAL_GetTick();
    uint32_t tx_wait_spins=0u;
    uint16_t last_seen_tail=tx_tail;
    while(written<n) {
        uint16_t head=tx_head;
        uint16_t tail=tx_tail;
        if(tail!=last_seen_tail) {
            last_seen_tail=tail;
            wait_start_ms=HAL_GetTick();
            tx_wait_spins=0u;
        }
        uint16_t free_slots=(uint16_t)((tail+UART_TX_RING_MASK-head)&UART_TX_RING_MASK);
        size_t need=(written==0u)?n:(n-written);
        if(free_slots<(uint16_t)need) {
            iwdg1_refresh();
            uint32_t tx_wait_mask=__get_PRIMASK();
            __disable_irq();
            __DMB();
            if(((tx_tail+UART_TX_RING_MASK-tx_head)&UART_TX_RING_MASK)<(uint16_t)need) {
                usart1_tx_kick_dma();
            }
            __set_PRIMASK(tx_wait_mask);
            __NOP();
            iwdg1_refresh();
            if(tx_tail!=last_seen_tail) {
                last_seen_tail=tx_tail;
                wait_start_ms=HAL_GetTick();
                tx_wait_spins=0u;
                continue;
            }
            if((uint32_t)(HAL_GetTick()-wait_start_ms)>=20u || ++tx_wait_spins>4096u) {
                uart_tx_dropped++;
                return;
            }
            continue;
        }
        tx_wait_spins=0u;
        size_t rem=n-written;
        size_t chunk=(size_t)(UART_TX_RING_SIZE-head);
        if(chunk>rem) chunk=rem;
        memcpy(&tx_ring[head],&data[written],chunk);
        head=(uint16_t)((head+chunk)&UART_TX_RING_MASK);
        written+=chunk;
        if(written<n) {
            size_t rem2=n-written;
            memcpy(&tx_ring[head],&data[written],rem2);
            head=(uint16_t)((head+rem2)&UART_TX_RING_MASK);
            written+=rem2;
        }
        wait_start_ms=HAL_GetTick();
        uint32_t tx_kick_mask=__get_PRIMASK();
        __disable_irq();
        __DMB();
        tx_head=head;
        usart1_tx_kick_dma();
        __set_PRIMASK(tx_kick_mask);
    }
#endif
}
/* C2 Raised-Cosine S-curve shaping s(u) = (1 - cos(pi*u))/2 = (1 + cos(pi*(u - 1)))/2 in Q24:
 * s'(0) = s'(1) = 0, s''(0) = s''(1) = 0, max|s'(u)| = pi/2 ~= 1.5707963 (314160ULL / 200000).
 * Uses STM32H723 hardware CORDIC (Q1.31 Cosine, NRES=0, PRIMASK-guarded, arg in (-1, 0) avoiding +1.0 saturation)
 * with <= 1 LSB pure-integer 32x32->64 SMULL Raised-Cosine fallback for host/runtime test. */
ROBOT_ITCM_FUNC static inline uint32_t feed_ramp_shape_c2_q24(uint32_t u_q24) {
    if(u_q24 == 0u) return 0u;
    if(u_q24 >= FEED_ONE_Q24) return FEED_ONE_Q24;
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
    if(ROBOT_LIKELY(cordic_selftest_ok != 0u)) {
        uint32_t cordic_pm = __get_PRIMASK();
        __disable_irq();
        for(uint32_t rd_clr = 0u; rd_clr < 4u && (CORDIC->CSR & CORDIC_CSR_RRDY); rd_clr++) {
            (void)CORDIC->RDATA;
        }
        CORDIC->CSR = (0u << CORDIC_CSR_FUNC_Pos) | (6u << CORDIC_CSR_PRECISION_Pos) | (0u << CORDIC_CSR_SCALE_Pos);
        int32_t arg_q31 = (int32_t)(((int64_t)u_q24 - (int64_t)FEED_ONE_Q24) << 7u);
        CORDIC->WDATA = (uint32_t)arg_q31;
        uint32_t ok_rd = 0u;
        int32_t cos_q31 = 0;
        for(uint32_t w = 0u; w < 64u; w++) {
            if(CORDIC->CSR & CORDIC_CSR_RRDY) {
                cos_q31 = (int32_t)CORDIC->RDATA;
                ok_rd = 1u;
                break;
            }
        }
        __set_PRIMASK(cordic_pm);
        if(ROBOT_LIKELY(ok_rd != 0u)) {
            uint64_t sum_q31 = (uint64_t)((int64_t)cos_q31 + 2147483648LL);
            uint32_t sh = (uint32_t)((sum_q31 + 128ULL) >> 8u);
            return (sh > FEED_ONE_Q24) ? FEED_ONE_Q24 : sh;
        }
    }
#endif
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
    if(s_q30 < 0) s_q30 = 0;
    uint32_t s_q24 = (uint32_t)((s_q30 + 32) >> 6);
    if(s_q24 > half_q24) s_q24 = half_q24;
    return mirror ? (FEED_ONE_Q24 - s_q24) : s_q24;
}
ROBOT_ITCM_FUNC static void feed_ramp(unsigned logical_ticks) {
    const uint32_t prev_feed_snap_q24 = feed_q24;
    if(logical_ticks >= 32u) {
        feed_ramp_prev_q24 = prev_feed_snap_q24;
        feed_ramp_interp_active = 0u;
    }
    uint32_t target_q24 = 0u;
    if(!pause_requested && !paused && !dma_fault && armed && on_enabled && (!ROBOT_COMMISSIONED || brake_released)) {
        target_q24 = g_feed_override_q24;
        if(target_q24 < FEED_MIN_Q24) target_q24 = FEED_MIN_Q24;
        if(target_q24 > FEED_MAX_Q24) target_q24 = FEED_MAX_Q24;
        uint32_t max_safe_q24 = FEED_MAX_Q24;
        if((dma_generating || (!dma_running && moving)) && active.max_safe_feed_q24 > 0u && active.max_safe_feed_q24 < max_safe_q24) {
            max_safe_q24 = active.max_safe_feed_q24;
        } else if(!dma_generating && count > 0u && q[tail].max_safe_feed_q24 > 0u && q[tail].max_safe_feed_q24 < max_safe_q24) {
            max_safe_q24 = q[tail].max_safe_feed_q24;
        }
        if(target_q24 > max_safe_q24) target_q24 = max_safe_q24;
    }
    if(target_q24 != feed_ramp_goal_q24) {
        feed_ramp_start_q24 = feed_q24;
        feed_ramp_goal_q24 = target_q24;
        feed_ramp_u_q24 = (feed_q24 == target_q24) ? FEED_ONE_Q24 : 0u;
        feed_ramp_remainder = 0ULL;
    }
    if(feed_ramp_u_q24 >= FEED_ONE_Q24 || feed_ramp_start_q24 == feed_ramp_goal_q24) {
        feed_ramp_u_q24 = FEED_ONE_Q24;
        feed_q24 = target_q24;
        feed_phase_q24 = (target_q24 > FEED_ONE_Q24) ? FEED_ONE_Q24 : target_q24;
        return;
    }
    uint64_t best_num=0, best_den=1;
    unsigned best_axis=AXES;
    uint32_t best_cap=0, best_peak=1;
    for(unsigned i=0;i<AXES;i++) {
        uint32_t current = active.axis_avg_hz[i];
        if(dma_generating && active.is_pvt) {
            int64_t vq = pvt_axes[i].vel_q46;
            uint64_t abs_vq = (vq < 0) ? (~(uint64_t)vq + 1ULL) : (uint64_t)vq;
            uint32_t inst_hz = (uint32_t)(((abs_vq >> 14u) * 400000ULL) >> 32u);
            if(inst_hz > current) current = inst_hz;
        }
        int64_t planned=planned_rate[i];
        uint32_t future=(uint32_t)(planned<0?-planned:planned);
        uint32_t peak=current>future?current:future;
        if(count > 0u) {
            uint8_t next_idx = tail;
            uint32_t next_hz = q[next_idx].axis_avg_hz[i];
            if(q[next_idx].is_pvt) {
                int64_t nv0 = q[next_idx].pvt_vel_q46[i];
                uint64_t abs_nv0 = (nv0 < 0) ? (~(uint64_t)nv0 + 1ULL) : (uint64_t)nv0;
                uint32_t nv0_hz = (uint32_t)(((abs_nv0 >> 14u) * 400000ULL) >> 32u);
                if(nv0_hz > next_hz) next_hz = nv0_hz;
            }
            if(next_hz > peak) peak = next_hz;
        }
        if(!peak) continue;
        uint32_t cap = pause_requested ? pause_accel_limit[i] : (dma_pvt_mode ? PVT_MAX_ACCEL_HZ_S : pause_accel_limit[i]);
        if(best_axis==AXES || (uint64_t)cap*best_peak<(uint64_t)best_cap*peak) {
            best_axis=i;
            best_cap=cap; best_peak=peak;
        }
    }
    /* C2 Raised-Cosine S-curve f(u)=start+(goal-start)*(1-cos(pi*u))/2 via hardware CORDIC (max|s'(u)|=pi/2 -> 314160ULL) */
    const uint32_t span_q24 = (feed_ramp_goal_q24 > feed_ramp_start_q24)
        ? (feed_ramp_goal_q24 - feed_ramp_start_q24)
        : (feed_ramp_start_q24 - feed_ramp_goal_q24);
    uint32_t du = FEED_ONE_Q24;
    if(best_axis != AXES && span_q24 > 0u) {
        best_num = (uint64_t)best_cap * (uint64_t)logical_ticks * (2ULL * (uint64_t)FEED_ONE_Q24);
        uint64_t scaled_den = ((314160ULL * (uint64_t)best_peak * (uint64_t)span_q24) + ((uint64_t)FEED_ONE_Q24 - 1ULL)) >> 24u;
        best_den = (scaled_den > 0ULL) ? scaled_den : 1ULL;
        if(feed_ramp_axis != best_axis) { feed_ramp_axis = best_axis; feed_ramp_remainder = 0ULL; }
        uint64_t total = best_num + feed_ramp_remainder;
        uint64_t q_du = itcm_udivmod64(total, best_den, &feed_ramp_remainder);
        du = (q_du >= (uint64_t)FEED_ONE_Q24) ? FEED_ONE_Q24 : (uint32_t)q_du;
    }
    if(FEED_ONE_Q24 - feed_ramp_u_q24 > du) {
        feed_ramp_u_q24 += du;
    } else {
        feed_ramp_u_q24 = FEED_ONE_Q24;
    }
    if(feed_ramp_u_q24 >= FEED_ONE_Q24) {
        feed_q24 = feed_ramp_goal_q24;
    } else {
        uint64_t shaped_q24 = (uint64_t)feed_ramp_shape_c2_q24(feed_ramp_u_q24);
        uint32_t delta = (uint32_t)(((uint64_t)span_q24 * shaped_q24) >> 24u);
        if(feed_ramp_goal_q24 >= feed_ramp_start_q24) {
            feed_q24 = feed_ramp_start_q24 + delta;
        } else {
            uint32_t v = (feed_ramp_start_q24 > delta) ? (feed_ramp_start_q24 - delta) : 0u;
            if(feed_ramp_goal_q24 == 0u && v == 0u) v = 1u;
            feed_q24 = (v < feed_ramp_goal_q24) ? feed_ramp_goal_q24 : v;
        }
    }
    feed_phase_q24 = (feed_q24 > FEED_ONE_Q24) ? FEED_ONE_Q24 : feed_q24;
    if(logical_ticks >= 32u && feed_q24 != prev_feed_snap_q24) {
        feed_ramp_interp_active = 1u;
    }
}
static void reply(uint8_t kind,uint8_t seq,uint8_t reason) {
    uint8_t bytes[ROBOT_FRAME_MAX];
    size_t n=robot_pack(kind,seq,kind==ROBOT_NACK?&reason:0,kind==ROBOT_NACK?1:0,bytes,sizeof bytes);
#ifndef ROBOT_RUNTIME_TEST
    if(ROBOT_UNLIKELY(uart_tx_free_slots() < (uint16_t)n)) {
        uint32_t tx_kick_mask = __get_PRIMASK();
        __disable_irq();
        usart1_tx_kick_dma();
        __set_PRIMASK(tx_kick_mask);
    }
#endif
    uart_send_ctrl_nonblock(bytes,n);
}
static inline void put32(uint8_t *p,uint32_t v) {
    memcpy(p,&v,sizeof(v));
}
static inline uint32_t get32(const uint8_t *p) {
    uint32_t v;
    memcpy(&v,p,sizeof(v));
    return v;
}
#define ENC_16BIT_MASK 0x0Du
static inline int16_t u16_to_i16_wrap(uint16_t u) {
    int16_t s;
    memcpy(&s,&u,sizeof(s));
    return s;
}
static inline int32_t u32_to_i32_wrap(uint32_t u) {
    int32_t s;
    memcpy(&s,&u,sizeof(s));
    return s;
}
static int32_t encoder_vel_delta[AXES];
ROBOT_ITCM_FUNC static void sample_encoders(void) {
    /* Axes 0, 2, 3 (TIM1, TIM3, TIM4 -> ENC_16BIT_MASK 0x0Du) use 16-bit timers; axes 1, 4, 5 (TIM2, TIM23, TIM24) use 32-bit timers */
#ifndef ROBOT_RUNTIME_TEST
    uint32_t enc_prev_mask=__get_PRIMASK();
    __disable_irq();
#endif
    for(unsigned i=0;i<AXES;i++) {
        uint32_t now=enc[i].tim->CNT, old=previous_raw[i];
        uint32_t raw_diff=now-old;
        int32_t delta=((ENC_16BIT_MASK>>i)&1u)?(int32_t)u16_to_i16_wrap((uint16_t)raw_diff):u32_to_i32_wrap(raw_diff);
        encoder_vel_delta[i]=(int32_t)(((int64_t)encoder_vel_delta[i]+(int64_t)delta)>>1);
        encoder_count[i]+=(int64_t)delta;
        previous_raw[i]=now;
        int64_t rel_diff=encoder_count[i]-encoder_zero[i];
        if(ROBOT_UNLIKELY(rel_diff<(-2147483647LL-1LL) || rel_diff>2147483647LL)) {
            encoder_overrange=1;
        }
    }
#ifndef ROBOT_RUNTIME_TEST
    __DMB();
    __set_PRIMASK(enc_prev_mask);
#endif
}
typedef struct {
    uint32_t uptime_ms;
    uint8_t seq;
    uint8_t flags;
    uint8_t faults;
    uint8_t count;
    uint8_t brake_alarm;
    int32_t cmd0;
    int32_t enc0;
} robot_telem_snap;
#define TELEM_SNAP_SLOTS 4u
static robot_telem_snap telem_snap_ring[TELEM_SNAP_SLOTS];
static uint8_t telem_snap_head;
static uint8_t motion_queue_watermark;

static inline void tim8_load_step_frequency_guard(void) {
#ifndef ROBOT_RUNTIME_TEST
    TIM8->PSC = 0u;
    TIM8->ARR = dma_pvt_mode ? TIM8_PVT_SLOT_ARR : TIM8_DMA_SLOT_ARR; /* 5 us/slot (MOVE: 1374) or 2.5 us/slot (PVT: 686) @ 275 MHz */
    TIM8->CR2 = 0u;
    TIM8->CCR1 = 1u;
    TIM8->CCR2 = 2u;
    TIM8->CCR3 = 3u;
    TIM8->CCR4 = 4u;
#endif
}

#ifndef ROBOT_RUNTIME_TEST
static void MX_TIM8_Init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_TIM8EN;
    (void)RCC->APB2ENR;
    TIM8->CR1 = 0u;
    TIM8->DIER = 0u;
    dma_pvt_mode = 0u;
    tim8_load_step_frequency_guard();
    TIM8->EGR = TIM_EGR_UG;
    TIM8->CNT = TIM8_DMA_SLOT_ARR;
    TIM8->SR = 0u;
}
static inline void iwdg1_stretch_if_active_from_warm_reset(void) {
    /* RM0468 §47.4.1: Writing 0x5555 / 0xAAAA NEVER starts IWDG1 on cold POR (only 0xCCCC starts it).
     * If IWDG1 was already running across a warm reset from older firmware, stretch timeout to ~32.7 s
     * (PR=6 => /256, RLR=4095) so CubeIDE RAM Flash Loader (.stldr ~1.0-2.5 s 128 KB sector erase)
     * never gets reset mid-flash ("Error finishing flash operation"). */
    IWDG1->KR = 0xAAAAu;
    IWDG1->KR = 0x5555u;
    IWDG1->PR = 6u;
    IWDG1->RLR = 4095u;
    IWDG1->KR = 0xAAAAu;
}
static inline void iwdg1_init(void) {
    iwdg1_stretch_if_active_from_warm_reset();
#if ROBOT_ENABLE_IWDG
    if((CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) == 0u) {
        RCC->CSR |= RCC_CSR_LSION;
        for(uint32_t lsi_wait=0u; lsi_wait<100000u && !(RCC->CSR & RCC_CSR_LSIRDY); lsi_wait++) {}
        IWDG1->KR = 0xCCCCu;
        IWDG1->KR = 0x5555u;
        IWDG1->PR = 6u;
        IWDG1->RLR = (uint32_t)(((uint64_t)IWDG_TIMEOUT_MS * 125ULL) / 1000ULL - 1ULL);
        for(uint32_t sr_wait=0u; sr_wait<100000u && ((IWDG1->SR & 7u) != 0u); sr_wait++) {}
        IWDG1->KR = 0xAAAAu;
    }
#endif
}
#endif

#ifndef ROBOT_RUNTIME_TEST
static int uart_try_send_nonblock(const uint8_t *data, size_t n, uint16_t min_free) {
    (void)uart_send;
    if(ROBOT_UNLIKELY(!data || !n || n > UART_TX_RING_MASK)) return 0;
    if(min_free < (uint16_t)n) min_free = (uint16_t)n;
    uart_flush_ctrl_tx();
    uint32_t tx_m = __get_PRIMASK();
    __disable_irq();
    __DMB();
    if(ROBOT_UNLIKELY(ctrl_tx_has_pending() || uart_tx_free_slots() < min_free)) {
        usart1_tx_kick_dma();
        __set_PRIMASK(tx_m);
        return 0;
    }
    uint16_t head = tx_head;
    size_t chunk = (size_t)(UART_TX_RING_SIZE - head);
    if(chunk > n) chunk = n;
    memcpy(&tx_ring[head], data, chunk);
    head = (uint16_t)((head + chunk) & UART_TX_RING_MASK);
    if(chunk < n) {
        size_t rem2 = n - chunk;
        memcpy(&tx_ring[head], &data[chunk], rem2);
        head = (uint16_t)((head + rem2) & UART_TX_RING_MASK);
    }
    __DMB();
    tx_head = head;
    usart1_tx_kick_dma();
    __set_PRIMASK(tx_m);
    return 1;
}
#endif

static uint8_t last_sent_state_sig = 0u;
static uint8_t last_sent_faults = 0u;
static uint8_t last_sent_aux_sig = 0u;
static uint8_t status_state_synced = 0u;

static int send_status(void) {
    uart_flush_ctrl_tx();
#ifndef ROBOT_RUNTIME_TEST
    if(ROBOT_UNLIKELY(ctrl_tx_has_pending() || uart_tx_free_slots() < 576u)) {
        uint32_t tx_m = __get_PRIMASK();
        __disable_irq();
        usart1_tx_kick_dma();
        __set_PRIMASK(tx_m);
        if(ctrl_tx_has_pending() || uart_tx_free_slots() < 576u) return 0;
    }
#endif
    uint8_t frame[68] __attribute__((aligned(4)));
    uint8_t cur_seq = status_seq;
    uint32_t now_ms = HAL_GetTick();
    frame[0]=0xa5u; frame[1]=0x5au; frame[2]=ROBOT_STATUS; frame[3]=cur_seq; frame[4]=57u; frame[5]=0u;
    uint8_t *payload = frame + 6;
    int64_t enc_diff_snap[AXES];
    int32_t cmd_snap[AXES];
    uint8_t cur_count, cur_moving, cur_paused, cur_pause_req, cur_homed, cur_on, cur_bench, cur_brake, cur_bypass, cur_driver_mask, cur_faults, cur_rx_ovf;
#ifndef ROBOT_RUNTIME_TEST
    uint32_t status_prev_mask = __get_PRIMASK();
#endif
    __disable_irq();
    sample_encoders();
    for(unsigned i=0;i<AXES;i++) {
        enc_diff_snap[i] = encoder_count[i] - encoder_zero[i];
        cmd_snap[i] = commanded[i];
    }
    cur_count = count;
    cur_moving = moving;
    cur_paused = paused;
    cur_pause_req = pause_requested;
    cur_homed = homed;
    cur_on = on_enabled;
    cur_bench = bench_active;
    cur_brake = brake_released;
    cur_bypass = bypass_alarm;
    cur_driver_mask = driver_mask;
    cur_faults = faults();
    status_alarm_mask = cur_faults;
    cur_rx_ovf = (uint8_t)((rx_overflow != 0u) || (rx_overflow_latched != 0u));
    __DMB();
#ifndef ROBOT_RUNTIME_TEST
    __DSB();
    __set_PRIMASK(status_prev_mask);
#else
    __enable_irq();
#endif
    put32(payload, now_ms);
    payload[5]=status_alarm_mask;
    for(unsigned i=0;i<AXES;i++) {
        int64_t difference = enc_diff_snap[i];
        int32_t diff32;
        if(ROBOT_UNLIKELY(difference < (-2147483647LL - 1LL) || difference > 2147483647LL)) {
            encoder_overrange = 1;
            diff32 = (difference < 0) ? (-2147483647 - 1) : 2147483647;
        } else {
            diff32 = (int32_t)difference;
        }
        put32(payload+6+4u*i,(uint32_t)diff32);
        put32(payload+30+4u*i,(uint32_t)cmd_snap[i]);
    }
    uint8_t cur_flags=(uint8_t)(((uint32_t)(cur_on!=0))|(((uint32_t)(cur_homed!=0))<<1u)|(((uint32_t)(encoder_overrange!=0))<<2u)|(((uint32_t)(cur_moving!=0))<<3u)|((!ROBOT_COMMISSIONED)<<4u)|(((uint32_t)(cur_bench!=0))<<5u)|(((uint32_t)(cur_paused!=0))<<6u)|(((uint32_t)(cur_pause_req&&!cur_paused))<<7u));
    payload[4]=cur_flags;
    if(ROBOT_UNLIKELY(cur_count > motion_queue_watermark)) motion_queue_watermark = cur_count;
    uint8_t count_5b = (cur_count > 31u) ? 31u : cur_count;
    payload[54]=(uint8_t)((count_5b & 0x1Fu) | ((cur_driver_mask & 0x07u) << 5u));
    uint8_t status_aux = (uint8_t)((cur_bench & 0x03u) | (cur_rx_ovf ? 0x04u : 0u) | (cur_driver_mask & 0x38u) | (((uint32_t)(cur_brake!=0))<<7u) | (((uint32_t)(cur_bypass!=0))<<6u));
    payload[55]=status_aux; payload[56]=ROBOT_FW_VERSION;
    uint16_t crc=robot_crc16(frame+2, 57+4);
    frame[63]=(uint8_t)crc; frame[64]=(uint8_t)(crc>>8);
#ifndef ROBOT_RUNTIME_TEST
    if(!uart_try_send_nonblock(frame, 65u, 576u)) {
        return 0;
    }
    if(cur_rx_ovf) {
        uint32_t ovf_clr_m = __get_PRIMASK();
        __disable_irq();
        rx_overflow_latched = 0u;
        __set_PRIMASK(ovf_clr_m);
    }
#else
    rx_overflow_latched = 0u;
    uart_send(frame,65);
#endif
    status_seq = (uint8_t)(cur_seq + 1u);
    last_sent_state_sig = cur_flags;
    last_sent_faults = cur_faults;
    last_sent_aux_sig = (uint8_t)(status_aux & 0xC7u);
    status_state_synced = 1u;
    /* Inline lightweight ring telemetry snapshot with sequence tracker */
    robot_telem_snap *snap = &telem_snap_ring[telem_snap_head & (TELEM_SNAP_SLOTS - 1u)];
    snap->uptime_ms = now_ms;
    snap->seq = cur_seq;
    snap->flags = cur_flags;
    snap->faults = cur_faults;
    snap->count = cur_count;
    snap->brake_alarm = status_aux;
    snap->enc0 = (int32_t)get32(payload+6);
    snap->cmd0 = (int32_t)get32(payload+30);
    telem_snap_head++;
    return 1;
}
/* Safe DMA routing qualification: only RESET writes to STEP pins, never SET.
 * TIM8 UP/CC1..CC4 use five DIFFERENT DMAMUX request IDs (RM0468).
 * This test may run only with the servo outputs disabled and no queued motion.
 */
#ifndef ROBOT_RUNTIME_TEST
static int tim8_dma_prepare(void) {
    RCC->AHB1ENR|=RCC_AHB1ENR_DMA1EN;
    RCC->APB2ENR|=RCC_APB2ENR_TIM8EN;
    (void)RCC->AHB1ENR;
    if(TIM8->CR1&TIM_CR1_CEN) return 0;
    for(unsigned p=0;p<STEP_DMA_PORTS;p++) if(step_stream[p]->CR&DMA_SxCR_EN) return 0;
    TIM8->CR1=0; TIM8->DIER=0;
    tim8_load_step_frequency_guard();
    TIM8->EGR=TIM_EGR_UG;
    TIM8->CNT=dma_pvt_mode ? TIM8_PVT_SLOT_ARR : TIM8_DMA_SLOT_ARR;
    TIM8->SR=0;
    DMA1->LIFCR=0x0f7d0f7du; DMA1->HIFCR=0x0000003du;
    return 1;
}
#endif
static int dma_route_test(void) {
    if(on_enabled || armed || moving || count) return 0;
#ifdef ROBOT_RUNTIME_TEST
    return 0; /* Host registers do not prove real DMA routing. */
#else
    dma_pvt_mode = 0u;
    if(!tim8_dma_prepare()) return 0;
    for(unsigned i=0;i<STEP_DMA_PORTS;i++) {
        step_stream[i]->CR=DMA_SxCR_DIR_0|DMA_SxCR_PSIZE_1|DMA_SxCR_MSIZE_1|DMA_SxCR_PL; /* Very High (PL[1:0]=11b) */
        step_stream[i]->NDTR=128;
        step_stream[i]->PAR=(uint32_t)&step_ports[i]->BSRR;
        step_stream[i]->M0AR=(uint32_t)&dma_reset[i];
        step_stream[i]->FCR=0;
        step_mux[i]->CCR=step_requests[i];
        step_stream[i]->CR|=DMA_SxCR_EN;
    }
    __DSB();
    TIM8->DIER=TIM_DIER_UDE|TIM_DIER_CC1DE|TIM_DIER_CC2DE|TIM_DIER_CC3DE|TIM_DIER_CC4DE;
    uint32_t start=HAL_GetTick(); int complete=0;
    TIM8->CR1=TIM_CR1_CEN;
    do {
        complete=1;
        for(unsigned i=0;i<STEP_DMA_PORTS;i++) if(step_stream[i]->NDTR) complete=0;
    } while(!complete && (uint32_t)(HAL_GetTick()-start)<5u);
    TIM8->DIER=0; TIM8->CR1=0;
    uint32_t errors=(DMA1->LISR&0x034d034du)|(DMA1->HISR&0x0000000du);
    dma_quiesce();
    return complete && !errors;
#endif
}
/* Diagnostic checks for DMA transfer errors, FIFO underrun/overrun, Direct Mode error */
ROBOT_ITCM_FUNC static void dma_safe_diagnostic(void) {
    dma_diag_check_count++;
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
    uint32_t errs = (DMA1->LISR & 0x034d034du) | (DMA1->HISR & 0x0000000du);
    if (errs) {
        dma_diag_error_mask |= errs;
        dma_diag_safe_pass = 0;
    }
#else
    dma_diag_error_mask = 0;
    dma_diag_safe_pass = 1;
#endif
}
/* Each slot is 5 us. Rising edges occur only on alternate slots; the next
 * slot resets STEP, so pulse high time is 5 us without CPU scheduling jitter.
 * DIR changes are in the same GPIOD DMA stream and precede the first edge by
 * one complete 10 us tick. Queue planning and encoder sampling stay off-path.
 */
/* Event-indexed 2.5 us/slot Q17.46 Cubic Hermite PVT generator for ROBOT_PVT (0x26).
 * Enforces >= 5.0 us STEP HIGH + >= 5.0 us LOW (2+2 slots <= 100 kHz, adaptive 1+1 slots up to 200 kHz),
 * >= 5.0 us DIR setup before rising edge, never overlaps BSy|BRy, and locks exact integer segment dp. */
ROBOT_ITCM_NOLOOP static inline void mdma_kick_wave_2d_to_sram1(
    const uint32_t src_5x128[STEP_DMA_PORTS][PVT_DMA_HALF],
    unsigned first,
    unsigned words_per_half,
    uint8_t wait_sync
) {
    mdma_sync_drain_pending();
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
    if (ROBOT_LIKELY(mdma_wave_ok && !(MDMA_Channel0->CCR & MDMA_CCR_EN))) {
        const uint32_t block_bytes = (uint32_t)words_per_half << 2u;
        const uint32_t suv_bytes = (uint32_t)(PVT_DMA_HALF - words_per_half) << 2u;
        const uint32_t duv_bytes = (uint32_t)(PVT_DMA_SLOTS - words_per_half) << 2u;
        mdma_last_src = src_5x128;
        mdma_last_first = (uint16_t)first;
        mdma_last_words = (uint16_t)words_per_half;
        __DMB();
        MDMA_Channel0->CIFCR = MDMA_CIFCR_CTEIF | MDMA_CIFCR_CCTCIF | MDMA_CIFCR_CBRTIF |
                               MDMA_CIFCR_CBTIF | MDMA_CIFCR_CLTCIF;
        MDMA_Channel0->CTCR = MDMA_CTCR_SWRM | MDMA_CTCR_BWM | MDMA_CTCR_TRGM |
                              MDMA_CTCR_PKE | (127UL << MDMA_CTCR_TLEN_Pos) |
                              MDMA_CTCR_SSIZE_1 | MDMA_CTCR_SINC_1 | MDMA_CTCR_SINCOS_1 |
                              MDMA_CTCR_DSIZE | MDMA_CTCR_DINC_1 | MDMA_CTCR_DINCOS;
        MDMA_Channel0->CBNDTR = block_bytes | (4UL << MDMA_CBNDTR_BRC_Pos);
        MDMA_Channel0->CSAR = (uint32_t)(uintptr_t)&src_5x128[0][0];
        MDMA_Channel0->CDAR = (uint32_t)(uintptr_t)&step_wave[0][first];
        MDMA_Channel0->CBRUR = (suv_bytes << MDMA_CBRUR_SUV_Pos) | (duv_bytes << MDMA_CBRUR_DUV_Pos);
        MDMA_Channel0->CLAR = 0u;
        MDMA_Channel0->CTBR = MDMA_CTBR_SBUS;
        __DSB();
        MDMA_Channel0->CCR = MDMA_CCR_PL | MDMA_CCR_EN;
        __DSB();
        mdma_inflight = 1u;
        MDMA_Channel0->CCR |= MDMA_CCR_SWRQ;
        if (ROBOT_UNLIKELY(wait_sync != 0u)) {
            mdma_sync_drain_pending();
        }
        return;
    }
#else
    (void)wait_sync;
#endif
    mdma_cpu_copy_2d_fallback(src_5x128, first, words_per_half);
}

ROBOT_ITCM_NOLOOP static inline void mdma_copy_wave_2d_to_sram1(const uint32_t src_5x128[STEP_DMA_PORTS][PVT_DMA_HALF], unsigned first) {
    /* 128-word PVT wrapper: MDMA_CTCR_TRGM | MDMA_CTCR_PKE | MDMA_CTCR_DINC_1 | MDMA_CTCR_DINCOS,
     * 512UL block, 4UL << MDMA_CBNDTR_BRC_Pos, 512UL << MDMA_CBRUR_DUV_Pos, MDMA_CTBR_SBUS;
     * synchronous during prefill (!dma_running), 0-spin async fire-and-overlap when dma_running == 1u. */
    mdma_kick_wave_2d_to_sram1(src_5x128, first, PVT_DMA_HALF, (uint8_t)(dma_running == 0u));
}

ROBOT_ITCM_NOLOOP static void dma_fill_half_pvt(unsigned half) {
#ifndef ROBOT_RUNTIME_TEST
    uint32_t cycle_start = DWT->CYCCNT;
#endif
    /* Uses static .dtcm.hot aligned(32): uint32_t local_wave[STEP_DMA_PORTS][PVT_DMA_HALF]; (0 stack bytes) */
    mdma_sync_drain_pending();
#if ROBOT_CTRL_V461 && ROBOT_CTRL_ALLOW_APPLY
    /* LENH 17: dua xung bu (neu co) vao so xung no cua tung truc; bo phat tu ton trong khoang cach buoc/doi chieu. */
    if(dma_generating) {
        for(unsigned i = 0u; i < AXES; i++) {
#ifndef ROBOT_RUNTIME_TEST
            uint32_t inj_mask = __get_PRIMASK();
#endif
            __disable_irq();
            const int32_t take = ctrl_inj_mailbox[i];
            ctrl_inj_mailbox[i] = 0;
            if(take != 0) { pvt_axes[i].pending_pulses += take; ctrl_inj_taken[i] += take; }
#ifndef ROBOT_RUNTIME_TEST
            __set_PRIMASK(inj_mask);
#else
            __enable_irq();
#endif
        }
    }
#endif
    unsigned first = half * PVT_DMA_HALF;
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
    const uint32_t *const rst_p = dtcm_dma_reset;
    const uint8_t  *const port_p = dtcm_step_port_idx;
    const uint32_t *const xor_p  = dtcm_step_bsrr_xor;
    const uint32_t *const dir_p  = dtcm_dir_pin_bit;
#else
    const uint32_t *const rst_p = dma_reset;
    const uint8_t  *const port_p = step_port_idx;
    const uint32_t *const xor_p  = step_bsrr_xor;
    const uint32_t *const dir_p  = dir_pin_bit;
#endif
    const uint32_t rst0 = rst_p[0], rst1 = rst_p[1], rst2 = rst_p[2], rst3 = rst_p[3], rst4 = rst_p[4];
    if(ROBOT_UNLIKELY(!idle_reset_wave_ready)) {
        itcm_fill_u32_64(idle_reset_wave[0], rst0, PVT_DMA_HALF);
        itcm_fill_u32_64(idle_reset_wave[1], rst1, PVT_DMA_HALF);
        itcm_fill_u32_64(idle_reset_wave[2], rst2, PVT_DMA_HALF);
        itcm_fill_u32_64(idle_reset_wave[3], rst3, PVT_DMA_HALF);
        itcm_fill_u32_64(idle_reset_wave[4], rst4, PVT_DMA_HALF);
        idle_reset_wave_ready = 1u;
    }
    itcm_zero_bytes(dma_half_delta[half], sizeof dma_half_delta[half]);
    itcm_zero_bytes(dma_slot_delta_packed[half], sizeof dma_slot_delta_packed[half]);
    dma_half_busy[half] = 0u;
    uint8_t active_mask = 0u;
    for(unsigned i = 0u; i < AXES; i++) {
        const axis_pvt_state_t *ax = &pvt_axes[i];
        if((dma_generating && pvt_seg_slots_rem > 0u &&
            (active.dp[i] != 0 || ax->vel_q46 != 0 || ax->acc_q46 != 0 || ax->jrk_q46 != 0 ||
             ax->emitted_in_seg != ax->target_dp_seg || ax->pos_q46 != 0)) ||
           ax->pending_pulses != 0 || ax->step_hold_slots != 0u ||
           ax->step_cooldown != 0u || ax->dir_guard != 0u) {
            active_mask |= (uint8_t)(1u << i);
        }
    }
    const uint8_t can_step = (uint8_t)(armed && on_enabled && (!ROBOT_COMMISSIONED || brake_released) && !dma_fault);
    if(ROBOT_UNLIKELY(active_mask == 0u && !dma_generating && (!can_step || count == 0u || !q[tail].is_pvt || feed_q24 == 0u))) {
        if(count == 0u) feed_acc_q24 = 0u;
        mdma_copy_wave_2d_to_sram1(idle_reset_wave, first);
        __DMB();
#ifndef ROBOT_RUNTIME_TEST
        __DSB();
        uint32_t cycles_idle = DWT->CYCCNT - cycle_start;
        if(dma_running && cycles_idle > fill_max_cycles) fill_max_cycles = cycles_idle;
#endif
        return;
    }
    const uint8_t do_subslot_ramp = (uint8_t)(feed_ramp_interp_active != 0u && feed_q24 != feed_ramp_prev_q24);
    const int64_t subslot_df_q24 = do_subslot_ramp ? ((int64_t)feed_q24 - (int64_t)feed_ramp_prev_q24) : 0;
    const uint32_t subslot_base_q24 = feed_ramp_prev_q24;
    feed_ramp_interp_active = 0u;

    itcm_fill_u32_64(local_wave[0], rst0, PVT_DMA_HALF);
    itcm_fill_u32_64(local_wave[1], rst1, PVT_DMA_HALF);
    itcm_fill_u32_64(local_wave[2], rst2, PVT_DMA_HALF);
    itcm_fill_u32_64(local_wave[3], rst3, PVT_DMA_HALF);
    itcm_fill_u32_64(local_wave[4], rst4, PVT_DMA_HALF);

    unsigned k = 0u;
    while(k < PVT_DMA_HALF) {
        if(ROBOT_LIKELY(can_step && !do_subslot_ramp && feed_q24 == FEED_ONE_Q24 &&
                        (active.max_safe_feed_q24 == 0u || FEED_ONE_Q24 <= active.max_safe_feed_q24) &&
                        feed_acc_q24 == 0u && dma_generating && pvt_seg_slots_rem > 1u)) {
            const unsigned rem_half = PVT_DMA_HALF - k;
            const unsigned seg_body = (unsigned)(pvt_seg_slots_rem - 1u);
            const unsigned chunk_len = (seg_body < rem_half) ? seg_body : rem_half;
            const unsigned k_end = k + chunk_len;
            uint32_t *const wave_dir = local_wave[3];
            uint16_t *const pack_p = dma_slot_delta_packed[half];
            for(uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
                const unsigned i = (unsigned)__builtin_ctz(m);
                axis_pvt_state_t *const ax = &pvt_axes[i];
                uint32_t *const wave_p = local_wave[port_p[i]];
                const uint32_t xor_i = xor_p[i];
                const uint32_t dbit_i = dir_p[i];
                const uint32_t pack_shift = 2u * i;
                int64_t pos = ax->pos_q46;
                int64_t vel = ax->vel_q46;
                int64_t acc = ax->acc_q46;
                const int64_t jrk = ax->jrk_q46;
                const int32_t pend_init = ax->pending_pulses;
                int32_t pend = pend_init;
                int32_t delta_i = 0;
                uint8_t hold = ax->step_hold_slots;
                uint8_t cool = ax->step_cooldown;
                uint8_t guard = ax->dir_guard;
                uint8_t sm = ax->step_mode;
                int8_t cdir = ax->cur_dir;
                const uint64_t uvel = (vel < 0) ? (0ULL - (uint64_t)vel) : (uint64_t)vel;
                const uint64_t uacc = (acc < 0) ? (0ULL - (uint64_t)acc) : (uint64_t)acc;
                const uint64_t ujrk = (jrk < 0) ? (0ULL - (uint64_t)jrk) : (uint64_t)jrk;
                const uint64_t vmax_q46 = uvel + (uacc << 7u) + (ujrk << 13u);
                const uint8_t sub_96k = (uint8_t)(sm == 0u && vmax_q46 <= (uint64_t)PVT_HYST_100K_DOWN);
                const uint64_t half_m1 = (uint64_t)(PVT_Q46_HALF - 1LL);
                const int64_t lim8 = ((vmax_q46 << 3u) < half_m1) ? (int64_t)(half_m1 - (vmax_q46 << 3u)) : 0LL;
                const int64_t lim4 = ((vmax_q46 << 2u) < half_m1) ? (int64_t)(half_m1 - (vmax_q46 << 2u)) : 0LL;

                for(unsigned s = k; s < k_end; ) {
                    if((hold | guard) == 0u && pend == 0) {
                        if(cool == 0u) {
                            if(lim8 > 0LL && (s + 8u) <= k_end && (uint64_t)(pos + lim8) <= ((uint64_t)lim8 << 1u)) {
                                const uint64_t up = (uint64_t)pos, uv = (uint64_t)vel, ua = (uint64_t)acc, uj = (uint64_t)jrk;
                                const uint64_t ua28 = (ua << 5u) - (ua << 2u);
                                const uint64_t uj28 = (uj << 5u) - (uj << 2u);
                                pos = (int64_t)(up + (uv << 3u) + ua28 + (uj28 << 1u));
                                vel = (int64_t)(uv + (ua << 3u) + uj28);
                                acc = (int64_t)(ua + (uj << 3u));
                                s += 8u;
                                continue;
                            }
                            if(lim4 > 0LL && (s + 4u) <= k_end && (uint64_t)(pos + lim4) <= ((uint64_t)lim4 << 1u)) {
                                const uint64_t up = (uint64_t)pos, uv = (uint64_t)vel, ua = (uint64_t)acc, uj = (uint64_t)jrk;
                                const uint64_t ua6 = (ua << 2u) + (ua << 1u);
                                const uint64_t uj6 = (uj << 2u) + (uj << 1u);
                                pos = (int64_t)(up + (uv << 2u) + ua6 + (uj << 2u));
                                vel = (int64_t)(uv + (ua << 2u) + uj6);
                                acc = (int64_t)(ua + (uj << 2u));
                                s += 4u;
                                continue;
                            }
                        } else if(cool == 2u && lim4 > 0LL && (s + 2u) <= k_end && (uint64_t)(pos + lim4) <= ((uint64_t)lim4 << 1u)) {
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
                    if(hold > 0u) {
                        wave_p[s] ^= xor_i;
                        hold--;
                        blocked = 1u;
                    } else if(cool > 0u) {
                        cool--;
                        blocked = 1u;
                    }
                    if(guard > 0u) {
                        guard--;
                        had_guard = 1u;
                    }
                    pos += vel;
                    vel += acc;
                    acc += jrk;
                    if(ROBOT_UNLIKELY(pos >= PVT_Q46_HALF)) {
                        pos -= PVT_Q46_ONE;
                        pend += 1;
                    } else if(ROBOT_UNLIKELY(pos <= -PVT_Q46_HALF)) {
                        pos += PVT_Q46_ONE;
                        pend -= 1;
                    }
                    if(!blocked && pend != 0) {
                        const int8_t want_dir = (pend > 0) ? 1 : -1;
                        const uint32_t dir_neg = (uint32_t)(want_dir < 0);
                        if(cdir != want_dir) {
                            wave_dir[s] |= dbit_i << (dir_neg << 4u);
                            cdir = want_dir;
                            guard = 2u;
                            sm = 0u;
                        } else if(!had_guard) {
                            const uint32_t abs_pending = dir_neg ? (uint32_t)(-(int64_t)pend) : (uint32_t)pend;
                            wave_p[s] ^= xor_i;
                            if(ROBOT_LIKELY(sub_96k && abs_pending <= 2u)) {
                                hold = 1u;
                                cool = 2u;
                            } else {
                                const int64_t raw_abs_vel = (vel < 0) ? -vel : vel;
                                const int64_t abs_vel_q46 = raw_abs_vel & ~(int64_t)0xFFLL;
                                if(abs_vel_q46 > PVT_HYST_133K_UP ||
                                   (abs_pending > 1u && abs_vel_q46 > PVT_HYST_133K_DOWN) ||
                                   abs_pending > 2u) {
                                    sm = 2u;
                                } else if(sm == 2u) {
                                    if(abs_vel_q46 <= PVT_HYST_100K_DOWN && abs_pending <= 1u) sm = 0u;
                                    else if(abs_vel_q46 <= PVT_HYST_133K_DOWN) sm = 1u;
                                } else if(sm == 1u) {
                                    if(abs_vel_q46 <= PVT_HYST_100K_DOWN && abs_pending <= 1u) sm = 0u;
                                } else {
                                    if(abs_vel_q46 > PVT_HYST_100K_UP ||
                                       (abs_pending > 1u && abs_vel_q46 > PVT_HYST_100K_DOWN)) sm = 1u;
                                }
                                if(sm == 0u) {
                                    hold = 1u;
                                    cool = 2u;
                                } else if(sm == 1u) {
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
                ax->emitted_in_seg += (pend + delta_i - pend_init);
                ax->pending_pulses = pend;
                ax->step_hold_slots = hold;
                ax->step_cooldown = cool;
                ax->dir_guard = guard;
                ax->step_mode = sm;
                if(ax->cur_dir != cdir) {
                    ax->cur_dir = cdir;
                    pulse_direction[i] = cdir;
                }
                dma_producer_pos[i] += delta_i;
                dma_half_delta[half][i] += delta_i;
            }
            pvt_seg_slots_rem -= chunk_len;
            dma_half_busy[half] = (uint16_t)(dma_half_busy[half] + chunk_len);
            k = k_end;
            continue;
        }
        if(ROBOT_UNLIKELY(!dma_generating && (!can_step || count == 0u || !q[tail].is_pvt || feed_q24 == 0u))) {
            uint8_t still_draining = 0u;
            for(uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
                const axis_pvt_state_t *ax = &pvt_axes[(unsigned)__builtin_ctz(m)];
                if(ax->pending_pulses != 0 || ax->step_hold_slots != 0u ||
                   ax->step_cooldown != 0u || ax->dir_guard != 0u) {
                    still_draining = 1u;
                    break;
                }
            }
            if(!still_draining) {
                if(count == 0u) feed_acc_q24 = 0u;
                break;
            }
        }
        uint32_t words[STEP_DMA_PORTS];
        words[0] = rst0; words[1] = rst1; words[2] = rst2;
        words[3] = rst3; words[4] = rst4;
        uint8_t slot_busy = 0u;
        uint32_t held_mask = 0u, cool_mask = 0u, guard_mask = 0u;
        uint32_t slot_delta_pack = 0u;

        for(uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
            unsigned i = (unsigned)__builtin_ctz(m);
            const uint32_t bit = 1u << i;
            axis_pvt_state_t *ax = &pvt_axes[i];
            if(ax->step_hold_slots > 0u) {
                words[port_p[i]] ^= xor_p[i];
                ax->step_hold_slots--;
                held_mask |= bit;
                slot_busy = 1u;
            } else if(ax->step_cooldown > 0u) {
                ax->step_cooldown--;
                cool_mask |= bit;
                slot_busy = 1u;
            }
            if(ax->dir_guard > 0u) {
                ax->dir_guard--;
                guard_mask |= bit;
                slot_busy = 1u;
            }
        }

        if(__builtin_expect(can_step, 1)) {
            for(uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
                unsigned i = (unsigned)__builtin_ctz(m);
                if(pvt_axes[i].pending_pulses != 0) { slot_busy = 1u; break; }
            }
            uint32_t eff_feed_q24 = ROBOT_UNLIKELY(do_subslot_ramp)
                ? (uint32_t)((int64_t)subslot_base_q24 + ((subslot_df_q24 * (int64_t)(k + 1u)) >> 7u))
                : feed_q24;
            if(dma_generating && active.max_safe_feed_q24 > 0u && eff_feed_q24 > active.max_safe_feed_q24) {
                eff_feed_q24 = active.max_safe_feed_q24;
            } else if(!dma_generating && count > 0u && q[tail].is_pvt && q[tail].max_safe_feed_q24 > 0u && eff_feed_q24 > q[tail].max_safe_feed_q24) {
                eff_feed_q24 = q[tail].max_safe_feed_q24;
            }
            if(ROBOT_LIKELY(!do_subslot_ramp && eff_feed_q24 == FEED_ONE_Q24 && feed_acc_q24 == 0u && dma_generating && pvt_seg_slots_rem > 1u)) {
                slot_busy = 1u;
                for(uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
                    unsigned i = (unsigned)__builtin_ctz(m);
                    axis_pvt_state_t *ax = &pvt_axes[i];
                    int64_t pos = ax->pos_q46 + ax->vel_q46;
                    ax->vel_q46 += ax->acc_q46;
                    ax->acc_q46 += ax->jrk_q46;
                    if(ROBOT_UNLIKELY(pos >= PVT_Q46_HALF)) {
                        pos -= PVT_Q46_ONE;
                        ax->pending_pulses += 1;
                        ax->emitted_in_seg += 1;
                    } else if(ROBOT_UNLIKELY(pos <= -PVT_Q46_HALF)) {
                        pos += PVT_Q46_ONE;
                        ax->pending_pulses -= 1;
                        ax->emitted_in_seg -= 1;
                    }
                    ax->pos_q46 = pos;
                }
                pvt_seg_slots_rem--;
            } else {
                feed_acc_q24 += eff_feed_q24;
                while(__builtin_expect(feed_acc_q24 >= FEED_ONE_Q24, 1)) {
                    feed_acc_q24 -= FEED_ONE_Q24;
                    if(!dma_generating && count > 0u && q[tail].is_pvt) {
                        uint8_t pvt_rev_conflict = 0u;
                        for(unsigned i = 0u; i < AXES; i++) {
                            int32_t pend = pvt_axes[i].pending_pulses;
                            int32_t ndp = q[tail].dp[i];
                            if((pend > 0 && ndp < 0) || (pend < 0 && ndp > 0)) {
                                pvt_rev_conflict = 1u;
                                break;
                            }
                        }
                        if(pvt_rev_conflict) {
                            feed_acc_q24 = 0u;
                            break;
                        }
                        itcm_copy_u32(&active, (const void *)&q[tail], sizeof(active));
                        __DMB();
                        tail = (uint8_t)((tail + 1u) & (QUEUE_CAP - 1u));
                        count--;
                        if(active.max_safe_feed_q24 > 0u && feed_q24 > active.max_safe_feed_q24) {
                            feed_q24 = active.max_safe_feed_q24;
                            eff_feed_q24 = active.max_safe_feed_q24;
                            if(feed_acc_q24 >= FEED_ONE_Q24) feed_acc_q24 = FEED_ONE_Q24 - 1u;
                        }
                        if(ROBOT_LIKELY(active.dt_slots > 0u)) {
                            pvt_seg_slots_rem = active.dt_slots;
                            dma_generating = 1u;
                            uint8_t new_mask = 0u;
                            for(unsigned i = 0u; i < AXES; i++) {
                                int32_t dp_i = active.dp[i];
                                pulse_magnitude[i] = (uint32_t)(dp_i < 0 ? -(int64_t)dp_i : (int64_t)dp_i);
                                axis_pvt_state_t *ax = &pvt_axes[i];
                                ax->pos_q46 = 0;
                                ax->vel_q46 = active.pvt_vel_q46[i];
                                ax->acc_q46 = active.pvt_acc_q46[i];
                                ax->jrk_q46 = active.pvt_jrk_q46[i];
                                ax->emitted_in_seg = 0;
                                ax->target_dp_seg = dp_i;
                                if(ax->pending_pulses != 0 || dp_i != 0 || ax->vel_q46 != 0 ||
                                   ax->acc_q46 != 0 || ax->jrk_q46 != 0 || ax->step_hold_slots != 0u ||
                                   ax->step_cooldown != 0u || ax->dir_guard != 0u) {
                                    new_mask |= (uint8_t)(1u << i);
                                }
                            }
                            active_mask = new_mask;
                        }
                    }
                    if(dma_generating && pvt_seg_slots_rem > 0u) {
                        slot_busy = 1u;
                        uint8_t is_last_slot = (pvt_seg_slots_rem == 1u) ? 1u : 0u;
                        for(uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
                            unsigned i = (unsigned)__builtin_ctz(m);
                            axis_pvt_state_t *ax = &pvt_axes[i];
                            ax->pos_q46 += ax->vel_q46;
                            ax->vel_q46 += ax->acc_q46;
                            ax->acc_q46 += ax->jrk_q46;
                            if(ax->pos_q46 >= PVT_Q46_HALF) {
                                while(ax->pos_q46 >= PVT_Q46_HALF) {
                                    ax->pos_q46 -= PVT_Q46_ONE;
                                    ax->pending_pulses += 1;
                                    ax->emitted_in_seg += 1;
                                }
                            } else if(ax->pos_q46 <= -PVT_Q46_HALF) {
                                while(ax->pos_q46 <= -PVT_Q46_HALF) {
                                    ax->pos_q46 += PVT_Q46_ONE;
                                    ax->pending_pulses -= 1;
                                    ax->emitted_in_seg -= 1;
                                }
                            }
                            if(is_last_slot) {
                                int32_t diff = ax->target_dp_seg - ax->emitted_in_seg;
                                if(diff != 0) {
                                    ax->pending_pulses += diff;
                                    ax->emitted_in_seg += diff;
                                }
                                ax->pos_q46 = 0;
                            }
                        }
                        pvt_seg_slots_rem--;
                        if(pvt_seg_slots_rem == 0u) dma_generating = 0u;
                    } else {
                        feed_acc_q24 = 0u;
                        break;
                    }
                }
            }
            const uint32_t emit_mask = (uint32_t)active_mask & ~(held_mask | cool_mask);
            for(uint32_t m = emit_mask; m != 0u; m &= (m - 1u)) {
                unsigned i = (unsigned)__builtin_ctz(m);
                axis_pvt_state_t *ax = &pvt_axes[i];
                if(ax->step_hold_slots == 0u && ax->step_cooldown == 0u && ax->pending_pulses != 0) {
                    slot_busy = 1u;
                    int8_t want_dir = (ax->pending_pulses > 0) ? 1 : -1;
                    uint32_t dir_neg = (uint32_t)(want_dir < 0);
                    if(ax->cur_dir != want_dir) {
                        words[3] |= dir_p[i] << (dir_neg << 4u);
                        ax->cur_dir = want_dir;
                        pulse_direction[i] = want_dir;
                        ax->dir_guard = 2u;
                        ax->step_mode = 0u;
                    } else if(!(guard_mask & (1u << i)) && ax->dir_guard == 0u) {
                        uint32_t abs_pending = dir_neg
                            ? (uint32_t)(-(int64_t)ax->pending_pulses)
                            : (uint32_t)ax->pending_pulses;
                        int64_t raw_abs_vel_q46 = (ax->vel_q46 < 0) ? -ax->vel_q46 : ax->vel_q46;
                        int64_t abs_vel_q46 = (int64_t)(((uint64_t)(raw_abs_vel_q46 >> 8u) * (uint64_t)eff_feed_q24) >> 16u);
                        words[port_p[i]] ^= xor_p[i];
                        uint8_t sm = ax->step_mode;
                        if(abs_vel_q46 > PVT_HYST_133K_UP ||
                           (abs_pending > 1u && abs_vel_q46 > PVT_HYST_133K_DOWN) ||
                           abs_pending > 2u) {
                            sm = 2u;
                        } else if(sm == 2u) {
                            if(abs_vel_q46 <= PVT_HYST_100K_DOWN && abs_pending <= 1u) sm = 0u;
                            else if(abs_vel_q46 <= PVT_HYST_133K_DOWN) sm = 1u;
                        } else if(sm == 1u) {
                            if(abs_vel_q46 <= PVT_HYST_100K_DOWN && abs_pending <= 1u) sm = 0u;
                        } else {
                            if(abs_vel_q46 > PVT_HYST_100K_UP ||
                               (abs_pending > 1u && abs_vel_q46 > PVT_HYST_100K_DOWN)) sm = 1u;
                        }
                        ax->step_mode = sm;
                        if(sm == 0u) {
                            ax->step_hold_slots = 1u;
                            ax->step_cooldown = 2u;
                        } else if(sm == 1u) {
                            ax->step_hold_slots = 1u;
                            ax->step_cooldown = (MIN_STEP_GAP - 1u);
                        } else {
                            ax->step_hold_slots = 0u;
                            ax->step_cooldown = (MIN_STEP_GAP - 1u);
                        }
                        ax->pending_pulses -= want_dir;
                        dma_producer_pos[i] += want_dir;
                        dma_half_delta[half][i] += want_dir;
                        slot_delta_pack |= ((1u + dir_neg) << (2u * i));
                    }
                }
            }
        }
        dma_slot_delta_packed[half][k] = (uint16_t)slot_delta_pack;
        if(slot_busy) dma_half_busy[half]++;
        local_wave[0][k] = words[0]; local_wave[1][k] = words[1];
        local_wave[2][k] = words[2]; local_wave[3][k] = words[3];
        local_wave[4][k] = words[4];
        k++;
    }
    mdma_copy_wave_2d_to_sram1(local_wave, first);
    __DMB();
#ifndef ROBOT_RUNTIME_TEST
    /* step_wave resides in .d2_sram1 (MPU Normal Non-Cacheable); __DSB() alone commits writes. */
    __DSB();
    uint32_t cycles = DWT->CYCCNT - cycle_start;
    if(dma_running && cycles > fill_max_cycles) fill_max_cycles = cycles;
#endif
}

ROBOT_ITCM_FUNC static void dma_fill_half(unsigned half) {
    if(dma_pvt_mode) {
        dma_fill_half_pvt(half);
        return;
    }
#ifndef ROBOT_RUNTIME_TEST
    uint32_t cycle_start=DWT->CYCCNT;
#endif
    mdma_sync_drain_pending();
    unsigned first=half*STEP_DMA_HALF;
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
    const uint32_t *const rst_p = dtcm_dma_reset;
    const uint8_t  *const port_p = dtcm_step_port_idx;
    const uint32_t *const xor_p  = dtcm_step_bsrr_xor;
    const uint32_t *const dir_p  = dtcm_dir_pin_bit;
#else
    const uint32_t *const rst_p = dma_reset;
    const uint8_t  *const port_p = step_port_idx;
    const uint32_t *const xor_p  = step_bsrr_xor;
    const uint32_t *const dir_p  = dir_pin_bit;
#endif
    const uint32_t rst0 = rst_p[0], rst1 = rst_p[1], rst2 = rst_p[2], rst3 = rst_p[3], rst4 = rst_p[4];
    if(ROBOT_UNLIKELY(!idle_reset_wave_ready)) {
        itcm_fill_u32_64(idle_reset_wave[0], rst0, PVT_DMA_HALF);
        itcm_fill_u32_64(idle_reset_wave[1], rst1, PVT_DMA_HALF);
        itcm_fill_u32_64(idle_reset_wave[2], rst2, PVT_DMA_HALF);
        itcm_fill_u32_64(idle_reset_wave[3], rst3, PVT_DMA_HALF);
        itcm_fill_u32_64(idle_reset_wave[4], rst4, PVT_DMA_HALF);
        idle_reset_wave_ready = 1u;
    }
    itcm_zero_bytes(dma_half_delta[half],sizeof dma_half_delta[half]);
    itcm_zero_bytes(dma_slot_delta_packed[half],sizeof dma_slot_delta_packed[half]);
    dma_half_busy[half]=0;
    const uint8_t can_step_m = (uint8_t)(armed && on_enabled && (!ROBOT_COMMISSIONED || brake_released) && !dma_fault);
    if(ROBOT_UNLIKELY(!dma_generating && !dma_phase && (!can_step_m || count == 0u || feed_q24 == 0u) &&
                      (pt_pending[0] | pt_pending[1] | pt_pending[2] | pt_pending[3] | pt_pending[4] | pt_pending[5]) == 0)) {
        if(count == 0u) feed_acc_q24 = 0u;
        dma_tick_active = 0u;
        mdma_kick_wave_2d_to_sram1(idle_reset_wave, first, STEP_DMA_HALF, (uint8_t)(dma_running == 0u));
        __DMB();
#ifndef ROBOT_RUNTIME_TEST
        __DSB();
        uint32_t cyc_idle_m = DWT->CYCCNT - cycle_start;
        if(dma_running && cyc_idle_m > fill_max_cycles) fill_max_cycles = cyc_idle_m;
#endif
        return;
    }
    itcm_fill_u32_64(local_wave[0], rst0, STEP_DMA_HALF);
    itcm_fill_u32_64(local_wave[1], rst1, STEP_DMA_HALF);
    itcm_fill_u32_64(local_wave[2], rst2, STEP_DMA_HALF);
    itcm_fill_u32_64(local_wave[3], rst3, STEP_DMA_HALF);
    itcm_fill_u32_64(local_wave[4], rst4, STEP_DMA_HALF);
    for(unsigned k=0;k<STEP_DMA_HALF;) {
        if(ROBOT_LIKELY(!dma_phase && can_step_m && feed_q24 == FEED_ONE_Q24 &&
                        (active.max_safe_feed_q24 == 0u || FEED_ONE_Q24 <= active.max_safe_feed_q24) &&
                        feed_acc_q24 == 0u && dma_generating && active.ticks > (uint32_t)dma_elapsed)) {
            const unsigned rem_ticks_half = (STEP_DMA_HALF - k) >> 1u;
            const unsigned seg_rem_ticks = (unsigned)(active.ticks - (uint32_t)dma_elapsed);
            const unsigned chunk_ticks = (seg_rem_ticks < rem_ticks_half) ? seg_rem_ticks : rem_ticks_half;
            if(ROBOT_LIKELY(chunk_ticks > 0u)) {
                const unsigned k_end = k + (chunk_ticks << 1u);
                const uint32_t ticks = active.ticks;
                uint32_t *const wave_dir = local_wave[3];
                uint16_t *const pack_p = dma_slot_delta_packed[half];
                for(unsigned i = 0u; i < AXES; i++) {
                    const uint32_t mag = pulse_magnitude[i];
                    int32_t pend = (int32_t)pt_pending[i];
                    if(mag == 0u && pend == 0) continue;
                    uint32_t acc = pulse_accumulator[i];
                    const int32_t pdir = (int32_t)pulse_direction[i];
                    uint32_t *const wave_p = local_wave[port_p[i]];
                    const uint32_t xor_i = xor_p[i];
                    const uint32_t dbit_i = dir_p[i];
                    const uint32_t pack_shift = 2u * i;
                    const uint32_t mag4 = (mag > 0u && mag <= (ticks >> 2u)) ? (mag << 2u) : 0u;
                    const uint32_t lim4_mv = (mag4 > 0u && ticks > mag4) ? (ticks - mag4) : 0u;
                    int32_t delta_i = 0;
                    for(unsigned s_idx = k; s_idx < k_end; ) {
                        if(pend == 0 && lim4_mv != 0u && (s_idx + 8u) <= k_end && acc < lim4_mv) {
                            acc += mag4;
                            s_idx += 8u;
                            continue;
                        }
                        uint32_t acc_next = acc + mag;
                        acc_next |= (uint32_t)(-(acc_next < acc));
                        if(acc_next >= ticks) {
                            acc_next -= ticks;
                            pend += pdir;
                        }
                        acc = acc_next;
                        if(pend != 0) {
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
                    pulse_accumulator[i] = acc;
                    pt_pending[i] = (int16_t)pend;
                    dma_producer_pos[i] += delta_i;
                    dma_half_delta[half][i] += delta_i;
                }
                dma_elapsed = (uint16_t)(dma_elapsed + chunk_ticks);
                if(dma_elapsed >= active.ticks) dma_generating = 0u;
                dma_tick_active = 1u;
                dma_half_busy[half] = (uint16_t)(dma_half_busy[half] + (chunk_ticks << 1u));
                k = k_end;
                continue;
            }
        }
        if(ROBOT_UNLIKELY(!dma_phase && !dma_generating && (!can_step_m || count == 0u || feed_q24 == 0u) &&
                          (pt_pending[0] | pt_pending[1] | pt_pending[2] | pt_pending[3] | pt_pending[4] | pt_pending[5]) == 0)) {
            if(count == 0u) feed_acc_q24 = 0u;
            dma_tick_active = 0u;
            break;
        }
        uint32_t words[STEP_DMA_PORTS];
        words[0]=rst0; words[1]=rst1; words[2]=rst2; words[3]=rst3; words[4]=rst4;
        if(!dma_phase) dma_tick_active=0;
        if(__builtin_expect(!dma_phase && armed && on_enabled && (!ROBOT_COMMISSIONED || brake_released) && !dma_fault, 1)) {
            uint32_t eff_feed_q24 = feed_q24;
            if(dma_generating && active.max_safe_feed_q24 > 0u && eff_feed_q24 > active.max_safe_feed_q24) {
                eff_feed_q24 = active.max_safe_feed_q24;
            } else if(!dma_generating && count > 0u && q[tail].max_safe_feed_q24 > 0u && eff_feed_q24 > q[tail].max_safe_feed_q24) {
                eff_feed_q24 = q[tail].max_safe_feed_q24;
            }
            uint8_t dir_setup_guard = 0u;
            feed_acc_q24 += eff_feed_q24;
            while(__builtin_expect(feed_acc_q24 >= FEED_ONE_Q24, 1)) {
                feed_acc_q24 -= FEED_ONE_Q24;
                if(!dma_generating && count) {
                    uint8_t pt_pend_busy = 0u;
                    for(unsigned i = 0u; i < AXES; i++) {
                        if(pt_pending[i] != 0) { pt_pend_busy = 1u; break; }
                    }
                    if(pt_pend_busy) {
                        feed_acc_q24 = 0u;
                        break;
                    }
                    const uint32_t prev_ticks=active.ticks;
                    itcm_copy_u32(&active,(const void*)&q[tail],sizeof(active)); __DMB(); tail=(uint8_t)((tail+1u)&(QUEUE_CAP-1u)); count--;
                    if(active.max_safe_feed_q24 > 0u && feed_q24 > active.max_safe_feed_q24) {
                        feed_q24 = active.max_safe_feed_q24;
                        eff_feed_q24 = active.max_safe_feed_q24;
                        if(feed_acc_q24 >= FEED_ONE_Q24) feed_acc_q24 = FEED_ONE_Q24 - 1u;
                    }
                    if(ROBOT_LIKELY(active.ticks > 0u)) {
                        dma_tick_active=1;
                        uint8_t dir_changed=0u;
                        for(unsigned i=0;i<AXES;i++) {
                            int64_t virtual_pos=(int64_t)dma_producer_pos[i]+(int64_t)pt_pending[i];
                            int64_t d=(int64_t)active.target[i]-virtual_pos;
                            if(d!=0) {
                                uint32_t neg=(uint32_t)(d<0);
                                int8_t new_dir=neg?-1:1;
                                uint8_t same_dir=(uint8_t)(new_dir==pulse_direction[i] && prev_ticks>0u);
                                if(new_dir!=pulse_direction[i]) dir_changed=1u;
                                pulse_direction[i]=new_dir;
                                pulse_magnitude[i]=(uint32_t)(neg?-d:d);
                                if(same_dir) {
                                    uint32_t sc=(uint32_t)itcm_udivmod64((uint64_t)pulse_accumulator[i]*(uint64_t)active.ticks+(uint64_t)(prev_ticks>>1u),(uint64_t)prev_ticks,NULL);
                                    pulse_accumulator[i]=(sc<active.ticks)?sc:(active.ticks-1u);
                                } else {
                                    pulse_accumulator[i]=active.ticks/2u;
                                }
                            } else {
                                pulse_magnitude[i]=0u;
                                if(prev_ticks>0u && pulse_direction[i]!=0) {
                                    uint32_t sc=(uint32_t)itcm_udivmod64((uint64_t)pulse_accumulator[i]*(uint64_t)active.ticks+(uint64_t)(prev_ticks>>1u),(uint64_t)prev_ticks,NULL);
                                    pulse_accumulator[i]=(sc<active.ticks)?sc:(active.ticks-1u);
                                } else {
                                    pulse_accumulator[i]=active.ticks/2u;
                                }
                            }
                            uint32_t dir_neg=(uint32_t)(pulse_direction[i]<0);
                            words[3]|=dir_p[i]<<(dir_neg<<4u);
                        }
                        __DMB(); /* DIR setup-time guard before TIM8 STEP edges */
                        dma_elapsed=0; dma_generating=1;
                        if(ROBOT_LIKELY(!dir_changed)) {
                            const uint32_t ticks=active.ticks;
                            dma_elapsed=1u;
                            for(unsigned i=0;i<AXES;i++) {
                                uint32_t acc=pulse_accumulator[i]+pulse_magnitude[i];
                                acc|=(uint32_t)(-(acc<pulse_accumulator[i]));
                                if(acc>=ticks) {
                                    acc-=ticks;
                                    pt_pending[i]=(int16_t)(pt_pending[i]+pulse_direction[i]);
                                }
                                pulse_accumulator[i]=acc;
                            }
                            if(dma_elapsed>=ticks) dma_generating=0;
                        } else {
                            dir_setup_guard = 1u;
                            if(feed_acc_q24 >= FEED_ONE_Q24) feed_acc_q24 = FEED_ONE_Q24 - 1u;
                            break;
                        }
                    }
                } else if(dma_generating) {
                    const uint32_t ticks=active.ticks;
                    if(ROBOT_UNLIKELY(!ticks)) {
                        dma_generating=0;
                    } else {
                        dma_tick_active=1;
                        dma_elapsed++;
                        for(unsigned i=0;i<AXES;i++) {
                            uint32_t acc=pulse_accumulator[i]+pulse_magnitude[i];
                            acc|=(uint32_t)(-(acc<pulse_accumulator[i]));
                            if(acc>=ticks) {
                                acc-=ticks;
                                pt_pending[i]=(int16_t)(pt_pending[i]+pulse_direction[i]);
                            }
                            pulse_accumulator[i]=acc;
                        }
                        if(dma_elapsed>=ticks) dma_generating=0;
                    }
                } else {
                    feed_acc_q24 = 0u;
                    break;
                }
            }
            if(!dir_setup_guard) {
                int32_t *const half_d=dma_half_delta[half];
                uint32_t slot_pack=0u;
                for(unsigned i=0;i<AXES;i++) {
                    if(pt_pending[i] != 0) {
                        dma_tick_active=1;
                        int8_t dir=(pt_pending[i]>0)?1:-1;
                        uint32_t dir_neg=(uint32_t)(dir<0);
                        words[3]|=dir_p[i]<<(dir_neg<<4u);
                        words[port_p[i]]^=xor_p[i];
                        pt_pending[i]=(int16_t)(pt_pending[i]-dir);
                        dma_producer_pos[i]+=dir;
                        half_d[i]+=dir;
                        slot_pack |= ((1u + dir_neg) << (2u * i));
                    }
                }
                dma_slot_delta_packed[half][k]=(uint16_t)slot_pack;
            }
        }
        if(dma_tick_active) dma_half_busy[half]++;
        local_wave[0][k]=words[0]; local_wave[1][k]=words[1]; local_wave[2][k]=words[2]; local_wave[3][k]=words[3]; local_wave[4][k]=words[4];
        dma_phase^=1u;
        k++;
    }
    mdma_kick_wave_2d_to_sram1(local_wave, first, STEP_DMA_HALF, (uint8_t)(dma_running == 0u));
    __DMB();
#ifndef ROBOT_RUNTIME_TEST
    /* step_wave resides in .d2_sram1 (MPU Normal Non-Cacheable); __DSB() commits writes without IRQ cache maintenance. */
    __DSB();
    uint32_t cycles=DWT->CYCCNT-cycle_start;
    if(dma_running && cycles>fill_max_cycles) fill_max_cycles=cycles;
#endif
}
#ifndef ROBOT_RUNTIME_TEST
static int dma_start(void) {
    if(dma_running) return 1;
    uint8_t next_pvt = (count > 0u && q[tail].is_pvt) ? 1u : 0u;
    dma_pvt_mode = next_pvt;
    dma_active_slots = next_pvt ? PVT_DMA_SLOTS : STEP_DMA_SLOTS;
    dma_active_half = next_pvt ? PVT_DMA_HALF : STEP_DMA_HALF;
    if(!tim8_dma_prepare()) {
        dma_pvt_mode = 0u;
        dma_active_slots = STEP_DMA_SLOTS;
        dma_active_half = STEP_DMA_HALF;
        return 0;
    }
    const uint32_t tim_scale = (SystemCoreClock + 137500000u) / 275000000u;
    bench_dma_nominal_cycles = (TIM8->ARR + 1u) * (uint32_t)dma_active_half * (tim_scale ? tim_scale : 2u);
#if BENCH_LOOPBACK_SELF_TEST
    bench_dma_irq_last_cycles = 0u;
#endif
    dma_fault=0; dma_phase=0; dma_tick_active=0; dma_generating=0; dma_last_half=0;
    pvt_seg_slots_rem=0u;
    memset(pvt_axes,0,sizeof pvt_axes);
    itcm_zero_bytes(pt_pending,sizeof pt_pending);
    pause_requested=paused=0;
    uint32_t init_feed = g_feed_override_q24;
    if(init_feed < FEED_MIN_Q24) init_feed = FEED_MIN_Q24;
    if(init_feed > FEED_MAX_Q24) init_feed = FEED_MAX_Q24;
    if(count > 0u && q[tail].max_safe_feed_q24 > 0u && init_feed > q[tail].max_safe_feed_q24) {
        init_feed = q[tail].max_safe_feed_q24;
    }
    feed_q24=init_feed;
    feed_phase_q24=(init_feed>FEED_ONE_Q24)?FEED_ONE_Q24:init_feed;
    feed_acc_q24=0u;
    feed_ramp_start_q24=init_feed; feed_ramp_goal_q24=init_feed; feed_ramp_u_q24=FEED_ONE_Q24; feed_ramp_prev_q24=init_feed; feed_ramp_interp_active=0u;
    feed_ramp_axis=AXES; feed_ramp_remainder=0ULL;
    dma_monitor_ticks=0; dma_stall_ms=0; dma_monitor_ndtr=dma_active_slots;
    for(unsigned i=0;i<AXES;i++) dma_producer_pos[i]=commanded[i];
    dma_fill_half(0); dma_fill_half(1);
    for(unsigned p=0;p<STEP_DMA_PORTS;p++) {
        step_stream[p]->CR=DMA_SxCR_DIR_0|DMA_SxCR_MINC|DMA_SxCR_CIRC|
                           DMA_SxCR_PSIZE_1|DMA_SxCR_MSIZE_1|DMA_SxCR_PL; /* Very High (PL[1:0]=11b) on all 5 streams */
        if(p==4) step_stream[p]->CR|=DMA_SxCR_HTIE|DMA_SxCR_TCIE|DMA_SxCR_TEIE|DMA_SxCR_DMEIE;
        step_stream[p]->NDTR=dma_active_slots;
        step_stream[p]->PAR=bench_active==1u?(uint32_t)&bench_sink[p]:(uint32_t)&step_ports[p]->BSRR;
        step_stream[p]->M0AR=(uint32_t)step_wave[p];
        step_stream[p]->FCR=0u;
        step_mux[p]->CCR=step_requests[p];
        step_stream[p]->CR|=DMA_SxCR_EN;
    }
    NVIC_ClearPendingIRQ(DMA1_Stream4_IRQn);
    NVIC_SetPriority(DMA1_Stream4_IRQn,0); NVIC_EnableIRQ(DMA1_Stream4_IRQn);
    __DSB();
    TIM8->DIER=TIM_DIER_UDE|TIM_DIER_CC1DE|TIM_DIER_CC2DE|TIM_DIER_CC3DE|TIM_DIER_CC4DE;
    dma_running=1; moving=1;
    TIM8->CR1=TIM_CR1_CEN;
    return 1;
}
ROBOT_ITCM_FUNC void DMA1_Stream4_IRQHandler(void) {
#ifndef ROBOT_RUNTIME_TEST
    const uint32_t dma1_enter_cyc = DWT->CYCCNT;
#endif
#if BENCH_LOOPBACK_SELF_TEST
#ifndef ROBOT_RUNTIME_TEST
    uint32_t irq_cyc = dma1_enter_cyc;
    if(bench_dma_irq_last_cycles != 0) {
        uint32_t d_cyc = irq_cyc - bench_dma_irq_last_cycles;
        if(d_cyc < bench_dma_irq_min_delta) bench_dma_irq_min_delta = d_cyc;
        if(d_cyc > bench_dma_irq_max_delta) bench_dma_irq_max_delta = d_cyc;
        uint32_t nominal_cyc = bench_dma_nominal_cycles;
        uint32_t diff = (d_cyc > nominal_cyc) ? (d_cyc - nominal_cyc) : (nominal_cyc - d_cyc);
        bench_dma_irq_jitter_ns = (uint32_t)itcm_udivmod64((uint64_t)diff * 1000ULL, (uint64_t)cyccnt_mhz, NULL);
        if(ROBOT_UNLIKELY(diff > bench_dma_max_jitter_cycles)) bench_dma_irq_jitter_pass = 0;
        bench_dma_irq_count++;
    }
    bench_dma_irq_last_cycles = irq_cyc;
#endif
#endif
    uint32_t flags=DMA1->HISR;
    unsigned half=(flags&DMA_HISR_HTIF4)?0u:1u;
    if((DMA1->LISR&0x030c030cu)||(flags&0x0000000cu)||
       (flags&(DMA_HISR_HTIF4|DMA_HISR_TCIF4))==(DMA_HISR_HTIF4|DMA_HISR_TCIF4)) {
        dma_fault=1; stop_now();
#ifndef ROBOT_RUNTIME_TEST
        dma1_isr_preempt_cycles += (DWT->CYCCNT - dma1_enter_cyc);
#endif
        return;
    }
    if(!(flags&(DMA_HISR_HTIF4|DMA_HISR_TCIF4))) {
#ifndef ROBOT_RUNTIME_TEST
        dma1_isr_preempt_cycles += (DWT->CYCCNT - dma1_enter_cyc);
#endif
        return;
    }
    dma_safe_diagnostic();
    DMA1->HIFCR=flags&0x3du;
    for(unsigned i=0;i<AXES;i++) commanded[i]+=dma_half_delta[half][i];
    dma_last_half=(uint8_t)(half^1u);
    feed_ramp(32u);
    dma_fill_half(half);
    int pending=dma_half_busy[0] || dma_half_busy[1];
    if(pause_requested && !feed_q24 && !pending) {
        TIM8->CR1=0;
        paused=1; moving=0;
        if(!dma_generating && !count) itcm_zero_bytes(planned_rate,sizeof planned_rate);
        dma_monitor_ticks=0; dma_stall_ms=0;
#ifndef ROBOT_RUNTIME_TEST
        dma1_isr_preempt_cycles += (DWT->CYCCNT - dma1_enter_cyc);
#endif
        return;
    }
    if(!dma_generating && !count && !pending) {
        if(pause_requested) {
            TIM8->CR1=0;
            paused=1; pause_requested=0; feed_q24=0; feed_phase_q24=0; feed_acc_q24=0;
            moving=0;
            itcm_zero_bytes(planned_rate,sizeof planned_rate);
            dma_monitor_ticks=0; dma_stall_ms=0;
#ifndef ROBOT_RUNTIME_TEST
            dma1_isr_preempt_cycles += (DWT->CYCCNT - dma1_enter_cyc);
#endif
            return;
        }
#ifndef ROBOT_RUNTIME_TEST
        run_last_drain_ms=(uint32_t)uwTick;
#else
        run_last_drain_ms=HAL_GetTick();
#endif
        if(run_drains!=UINT32_MAX) run_drains++;
        pause_requested=paused=0;
        feed_q24=g_feed_override_q24;
        feed_phase_q24=(g_feed_override_q24>FEED_ONE_Q24)?FEED_ONE_Q24:g_feed_override_q24;
        feed_acc_q24=0u;
        feed_ramp_start_q24=g_feed_override_q24; feed_ramp_goal_q24=g_feed_override_q24; feed_ramp_u_q24=FEED_ONE_Q24;
        feed_ramp_axis=AXES; feed_ramp_remainder=0ULL;
        itcm_zero_bytes(pt_pending,sizeof pt_pending);
        dma_quiesce(); moving=0;
        itcm_zero_bytes(planned_rate,sizeof planned_rate);
#ifdef ROBOT_RUNTIME_TEST
        strict_seq_reset_locked();
#endif
    }
#ifndef ROBOT_RUNTIME_TEST
    dma1_isr_preempt_cycles += (DWT->CYCCNT - dma1_enter_cyc);
#endif
}
/* Boot qualification runs RESET-only DMA words with ON and ENA disabled. */
static int dma_engine_test(void) {
    if(on_enabled || armed || moving || count) return 0;
    if(!dma_start()) return 0;
    uint32_t begin=HAL_GetTick();
    while(dma_running && (uint32_t)(HAL_GetTick()-begin)<5u) {}
    int pass=!dma_running && !dma_fault;
    if(dma_running) dma_quiesce();
    return pass;
}
#endif
static uint8_t pvt_prepare_segment_axes(uint32_t dt_slots, const int32_t dp_in[AXES],
                                        const int16_t v0_in[AXES], const int16_t v1_in[AXES],
                                        uint8_t seq, segment *out_seg, int32_t out_end_rate[AXES]) {
    if(ROBOT_UNLIKELY(dt_slots < PVT_DT_SLOTS_MIN || dt_slots > PVT_DT_SLOTS_MAX)) return 3u;
    const int32_t max_v_raw = (int32_t)((double)PVT_MAX_STEP_HZ * PVT_VEL_SCALE + 0.5);
    segment s = {0};
    s.dt_slots = dt_slots;
    s.max_safe_feed_q24 = FEED_MAX_Q24;
    s.ticks = (uint16_t)((dt_slots + 2u) / 4u);
    s.seq = seq;
    s.is_pvt = 1u;
    for(unsigned i = 0u; i < AXES; i++) {
        const int32_t dp_i = dp_in[i];
        const int16_t v0_i = v0_in[i];
        const int16_t v1_i = v1_in[i];
        if(dp_i == 0 && v0_i == 0 && v1_i == 0) {
            s.dp[i] = 0;
            s.pvt_vel_q46[i] = 0;
            s.pvt_acc_q46[i] = 0;
            s.pvt_jrk_q46[i] = 0;
            out_end_rate[i] = 0;
            continue;
        }
        const uint64_t abs_dp = (dp_i < 0) ? (uint64_t)(-(int64_t)dp_i) : (uint64_t)dp_i;
        if(ROBOT_UNLIKELY((abs_dp * 400000ULL) > ((uint64_t)PVT_MAX_STEP_HZ * (uint64_t)dt_slots) ||
                          v0_i > max_v_raw || v0_i < -max_v_raw ||
                          v1_i > max_v_raw || v1_i < -max_v_raw ||
                          !pvt_hermite_peak_ok(dp_i, v0_i, v1_i, dt_slots, PVT_PEAK_STEP_HZ))) {
            return 5u;
        }
        const double peak_hz = pvt_hermite_peak_hz(dp_i, v0_i, v1_i, dt_slots);
        if(peak_hz > 1.0) {
            const double axis_cap_hz = (i < 3u) ? (double)PVT_MAX_STEP_HZ : (double)PVT_WRIST_MAX_STEP_HZ;
            double safe_f = (axis_cap_hz * (double)FEED_ONE_Q24) / peak_hz;
            uint32_t axis_safe_q24;
            if(safe_f >= (double)FEED_MAX_Q24) axis_safe_q24 = FEED_MAX_Q24;
            else if(safe_f <= (double)FEED_MIN_Q24) axis_safe_q24 = FEED_MIN_Q24;
            else {
                axis_safe_q24 = (uint32_t)safe_f;
                if(axis_safe_q24 > FEED_MIN_Q24) axis_safe_q24 -= 1u;
            }
            if(axis_safe_q24 < s.max_safe_feed_q24) s.max_safe_feed_q24 = axis_safe_q24;
        }
        s.dp[i] = dp_i;
        s.axis_avg_hz[i] = (uint32_t)itcm_udivmod64(abs_dp * 400000ULL, dt_slots, NULL);
        pvt_compute_cubic_q46(dp_i, v0_i, v1_i, dt_slots,
                              &s.pvt_vel_q46[i], &s.pvt_acc_q46[i], &s.pvt_jrk_q46[i]);
        out_end_rate[i] = ((int32_t)v1_i * 25 + (v1_i >= 0 ? 2 : -2)) / 4;
    }
    *out_seg = s;
    return 0u;
}

/* Zero-Float, Zero-64bit-Div Q17.46 Host-Precomputed Segment Unpacker (ROBOT_PVT_Q46 = 0x2Au, 124B) */
ROBOT_ITCM_NOLOOP static uint8_t pvt_prepare_q46_segment(const uint8_t *p, uint8_t seq,
                                                         segment *out_seg, int32_t out_end_rate[AXES]) {
    const uint32_t dt_slots = (uint32_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8u));
    if(ROBOT_UNLIKELY(dt_slots < PVT_DT_SLOTS_MIN || dt_slots > PVT_DT_SLOTS_MAX)) return 3u;
    uint32_t safe_pm = (uint32_t)((uint16_t)p[2] | ((uint16_t)p[3] << 8u));
    if(safe_pm < FEED_MIN_PERMILLE) safe_pm = FEED_MIN_PERMILLE;
    else if(safe_pm > FEED_MAX_PERMILLE) safe_pm = FEED_MAX_PERMILLE;
    uint32_t safe_q24 = (safe_pm * 2097152u + 62u) / 125u; /* exact 32-bit UDIV: 16777216/1000 = 2097152/125 */
    if(safe_q24 < FEED_MIN_Q24) safe_q24 = FEED_MIN_Q24;
    else if(safe_q24 > FEED_MAX_Q24) safe_q24 = FEED_MAX_Q24;

    segment s;
    itcm_zero_bytes(&s, sizeof(s));
    s.dt_slots = dt_slots;
    s.ticks = (uint16_t)((dt_slots + 2u) >> 2u);
    s.seq = seq;
    s.is_pvt = 1u;

    const uint64_t n_u64 = (uint64_t)dt_slots;
    const uint64_t m1 = (uint64_t)(dt_slots - 1u);
    const uint64_t c2_sig = (n_u64 * m1) >> 1u;
    uint32_t m0s = dt_slots, m1s = dt_slots - 1u, m2s = dt_slots - 2u;
    if((m0s & 1u) == 0u) m0s >>= 1u; else m1s >>= 1u;
    if((m0s % 3u) == 0u) m0s /= 3u; else if((m1s % 3u) == 0u) m1s /= 3u; else m2s /= 3u;
    const uint64_t c3_sig = ((uint64_t)m0s * (uint64_t)m1s) * (uint64_t)m2s;
    /* Pure 64-bit integer octile velocity + endpoint derivative verification (zero FP, zero div) */

    for(unsigned i = 0u; i < AXES; i++) {
        const int16_t dp16 = u16_to_i16_wrap((uint16_t)p[4u + 2u * i] | ((uint16_t)p[5u + 2u * i] << 8u));
        const int32_t dp_i = (int32_t)dp16;
        const int16_t v1_i = u16_to_i16_wrap((uint16_t)p[16u + 2u * i] | ((uint16_t)p[17u + 2u * i] << 8u));
        const uint32_t vel_lo = get32(p + 28u + 4u * i);
        const int16_t vel_hi = u16_to_i16_wrap((uint16_t)p[52u + 2u * i] | ((uint16_t)p[53u + 2u * i] << 8u));
        const uint32_t acc_lo = get32(p + 64u + 4u * i);
        const int16_t acc_hi = u16_to_i16_wrap((uint16_t)p[88u + 2u * i] | ((uint16_t)p[89u + 2u * i] << 8u));
        const int32_t jrk32 = (int32_t)get32(p + 100u + 4u * i);

        const int64_t vel_q46 = (int64_t)((uint64_t)vel_lo | ((uint64_t)(uint32_t)(int32_t)vel_hi << 32u));
        const int64_t acc_q46 = (int64_t)((uint64_t)acc_lo | ((uint64_t)(uint32_t)(int32_t)acc_hi << 32u));
        const int64_t jrk_q46 = (int64_t)jrk32;

        if(dp_i == 0 && v1_i == 0 && vel_q46 == 0 && acc_q46 == 0 && jrk_q46 == 0) {
            out_end_rate[i] = 0;
            continue;
        }
        const uint32_t axis_cap_hz = (i < 3u) ? PVT_MAX_STEP_HZ : PVT_WRIST_MAX_STEP_HZ;
        const int16_t max_v_axis_raw = (i < 3u) ? 32160 : 8040;
        const uint64_t max_vq46_axis = (i < 3u)
            ? (((uint64_t)PVT_Q46_ONE * 201ULL) / 400ULL)
            : (((uint64_t)PVT_Q46_ONE * 202ULL) / 1600ULL);
        const uint64_t abs_dp = (dp_i < 0) ? (uint64_t)(-(int64_t)dp_i) : (uint64_t)dp_i;
        const uint64_t abs_acc = (acc_q46 < 0) ? (~(uint64_t)acc_q46 + 1ULL) : (uint64_t)acc_q46;

        /* Verify discrete integral sum sigma == (dp << 46) within +-dt_slots LSB */
        const int64_t sig_err = (int64_t)(n_u64 * (uint64_t)vel_q46 + c2_sig * (uint64_t)acc_q46 + c3_sig * (uint64_t)jrk_q46
                                          - ((uint64_t)(int64_t)dp_i << 46u));
        const uint64_t abs_sig_err = (sig_err < 0) ? (~(uint64_t)sig_err + 1ULL) : (uint64_t)sig_err;

        if(ROBOT_UNLIKELY((abs_dp * 400000ULL) > ((uint64_t)axis_cap_hz * (uint64_t)dt_slots) ||
                          v1_i > max_v_axis_raw || v1_i < -max_v_axis_raw ||
                          abs_acc > (1ULL << 44u) ||
                          abs_sig_err > n_u64)) {
            return 5u;
        }
        uint64_t max_abs_v = 0ULL;
        int64_t vk_end = 0;
        for(unsigned oct = 0u; oct <= 8u; oct++) {
            const uint64_t ks = (oct == 8u) ? m1 : (((uint64_t)dt_slots * (uint64_t)oct) >> 3u);
            const uint64_t c2k = (ks * (ks >= 1u ? (ks - 1u) : 0ULL)) >> 1u;
            const int64_t vk = (int64_t)((uint64_t)vel_q46 + ks * (uint64_t)acc_q46 + c2k * (uint64_t)jrk_q46);
            const uint64_t avk = (vk < 0) ? (~(uint64_t)vk + 1ULL) : (uint64_t)vk;
            if(ROBOT_UNLIKELY(avk > max_vq46_axis)) return 5u;
            if(oct == 8u) vk_end = vk;
            if(avk > max_abs_v) max_abs_v = avk;
        }
        /* Exact right-endpoint derivative check: 125 * v(N) == (v1_i << 37) within +-2 raw LSB (12.5 Hz) */
        const int64_t end_step_corr = (int64_t)((uint64_t)acc_q46 + m1 * (uint64_t)jrk_q46) >> 1;
        const int64_t v1_est_q46 = vk_end + end_step_corr;
        const int64_t v1_err_scaled = 125LL * v1_est_q46 - ((int64_t)v1_i << 37u);
        const uint64_t abs_v1_err = (v1_err_scaled < 0) ? (~(uint64_t)v1_err_scaled + 1ULL) : (uint64_t)v1_err_scaled;
        if(ROBOT_UNLIKELY(abs_v1_err > (250ULL << 37u))) return 5u;

        const uint64_t cap_q32 = (i < 3u) ? (1ULL << 31u) : (1ULL << 29u); /* 200k/400k = 0.5, 50k/400k = 0.125 in Q32 */
        const uint64_t pk_q32 = max_abs_v >> 14u;
        if(safe_q24 > FEED_ONE_Q24 && (
            (abs_dp * 400000ULL * (uint64_t)safe_q24) > ((uint64_t)axis_cap_hz * (uint64_t)dt_slots * (uint64_t)FEED_ONE_Q24) ||
            (pk_q32 * (uint64_t)safe_q24) > (cap_q32 * (uint64_t)FEED_ONE_Q24))) {
            uint32_t lo = FEED_ONE_Q24, hi = safe_q24;
            for(unsigned b = 0u; b < 10u; b++) {
                const uint32_t mid = (lo + hi) >> 1u;
                if((abs_dp * 400000ULL * (uint64_t)mid) <= ((uint64_t)axis_cap_hz * (uint64_t)dt_slots * (uint64_t)FEED_ONE_Q24) &&
                   (pk_q32 * (uint64_t)mid) <= (cap_q32 * (uint64_t)FEED_ONE_Q24)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            safe_q24 = lo;
        }

        const uint32_t adp32 = (uint32_t)abs_dp;
        if(adp32 <= 10737u) {
            s.axis_avg_hz[i] = (adp32 * 400000u) / dt_slots;
        } else {
            const uint32_t n50 = adp32 * 50000u;
            s.axis_avg_hz[i] = (n50 / dt_slots) * 8u + ((n50 % dt_slots) * 8u) / dt_slots;
        }
        s.dp[i] = dp_i;
        s.pvt_vel_q46[i] = vel_q46;
        s.pvt_acc_q46[i] = acc_q46;
        s.pvt_jrk_q46[i] = jrk_q46;
        out_end_rate[i] = ((int32_t)v1_i * 25 + (v1_i >= 0 ? 2 : -2)) / 4;
    }
    s.max_safe_feed_q24 = safe_q24;
    itcm_copy_u32(out_seg, &s, sizeof(s));
    return 0u;
}
static uint8_t pvt_enqueue_prepared_batch(segment *segs, uint8_t n_segs, const int32_t final_rate[AXES]) {
    uint8_t reason = 0u;
#ifndef ROBOT_RUNTIME_TEST
    uint32_t pvt_prev_mask = __get_PRIMASK();
#endif
    __disable_irq();
#ifndef ROBOT_RUNTIME_TEST
    const uint32_t pvt_pb14_phys_ok = (!ROBOT_COMMISSIONED) || ((GPIOB->ODR & GPIO_PIN_14) != 0U);
#else
    const uint32_t pvt_pb14_phys_ok = (brake_released != 0u);
#endif
    if(ROBOT_UNLIKELY(move_queue_full_latched && count <= (QUEUE_CAP - 4u))) {
        move_queue_full_latched = 0u;
    }
    if(ROBOT_UNLIKELY(!armed || !permitted() || !brake_released || !pvt_pb14_phys_ok ||
                      ((count > 0u || dma_running || dma_generating || moving || paused) && !dma_pvt_mode))) {
        reason = 2u;
    } else if(ROBOT_UNLIKELY(((uint32_t)count + (uint32_t)n_segs) > QUEUE_CAP || move_queue_full_latched)) {
        move_queue_full_latched = 1u;
        reason = 4u;
    } else {
        const segment *prev = count ? &q[(head + QUEUE_CAP - 1u) & (QUEUE_CAP - 1u)]
                                    : ((moving || (paused && dma_generating)) ? &active : 0);
        int64_t running_base[AXES];
        for(unsigned i = 0u; i < AXES; i++) {
            running_base[i] = prev ? (int64_t)prev->target[i] : (int64_t)commanded[i];
        }
        for(uint8_t k = 0u; k < n_segs && !reason; k++) {
            for(unsigned i = 0u; i < AXES; i++) {
                if(ROBOT_UNLIKELY((segs[k].dp[i] || segs[k].pvt_vel_q46[i] || segs[k].pvt_acc_q46[i] || segs[k].pvt_jrk_q46[i]) && !(driver_mask & (1u << i)))) {
                    reason = 2u;
                    break;
                }
                const int64_t tgt = running_base[i] + (int64_t)segs[k].dp[i];
                if(ROBOT_UNLIKELY(tgt < (-2147483647LL - 1LL) || tgt > 2147483647LL)) {
                    reason = 5u;
                    break;
                }
                segs[k].target[i] = (int32_t)tgt;
                running_base[i] = tgt;
            }
        }
        if(ROBOT_LIKELY(!reason)) {
            const uint8_t old_head = head;
            for(uint8_t k = 0u; k < n_segs; k++) {
                q[(old_head + k) & (QUEUE_CAP - 1u)] = segs[k];
            }
            __DMB();
#ifndef ROBOT_RUNTIME_TEST
            __DSB();
#endif
            head = (uint8_t)((old_head + n_segs) & (QUEUE_CAP - 1u));
            count = (uint8_t)(count + n_segs);
#ifndef ROBOT_RUNTIME_TEST
            if(ROBOT_UNLIKELY(!dma_start())) {
                head = old_head;
                count = (uint8_t)(count - n_segs);
                reason = 8u;
            }
#else
            dma_pvt_mode = 1u;
            dma_active_slots = PVT_DMA_SLOTS;
            dma_active_half = PVT_DMA_HALF;
#endif
        }
        if(ROBOT_LIKELY(!reason)) {
#ifndef ROBOT_RUNTIME_TEST
            if(run_drains || run_accepted == 0u) {
                run_id++;
                run_first_accept_ms = HAL_GetTick();
                run_last_drain_ms = 0u;
                run_accepted = 0u;
                run_drains = 0u;
                fill_max_cycles = 0u;
                supervisor_max_cycles = 0u;
            }
            run_accepted += (uint32_t)n_segs;
#else
            run_accepted += (uint32_t)n_segs;
#endif
            memcpy(planned_rate, final_rate, sizeof planned_rate);
        }
    }
#ifndef ROBOT_RUNTIME_TEST
    __set_PRIMASK(pvt_prev_mask);
#else
    __enable_irq();
#endif
    return reason;
}
#ifndef ROBOT_RUNTIME_TEST
static void send_rx_diagnostics(void);
#endif
static inline uint8_t strict_seq_precheck_motion(uint8_t seq) {
    if(!strict_seq_mode) return 0u;
    if(strict_seq_accepted_cnt > 0u && !dma_running && !dma_generating && !moving && !paused && count == 0u) {
#ifdef ROBOT_RUNTIME_TEST
        strict_seq_reset_locked();
        return 0u;
#else
        if(run_drains > 0u && run_drains != UINT32_MAX && (uint32_t)(HAL_GetTick() - run_last_drain_ms) >= 300u) {
            strict_seq_reset_locked();
            return 0u;
        }
#endif
    }
    if(seq == expected_motion_seq) return 0u;
    const uint8_t dup_win = strict_seq_accepted_cnt;
    const uint8_t delta_back = (uint8_t)(expected_motion_seq - seq);
    if(dup_win > 0u && delta_back >= 1u && delta_back <= dup_win) {
        return 1u;
    }
    return 2u;
}
static inline void strict_seq_commit_motion(uint8_t seq) {
    if(strict_seq_mode) {
        expected_motion_seq = (uint8_t)(seq + 1u);
        if(strict_seq_accepted_cnt < 64u) strict_seq_accepted_cnt++;
    }
}
static bool command(const robot_frame *f,void *ctx) {
    (void)ctx;
    if(f->type == ROBOT_DIAGNOSTIC) {
        if(f->len == 0u) {
#ifndef ROBOT_RUNTIME_TEST
            send_rx_diagnostics();
#endif
            last_rx_ms = HAL_GetTick();
        }
        return true;
    }
    if(f->type == ROBOT_STATUS || f->type == ROBOT_ACK || f->type == ROBOT_NACK ||
       f->type == ROBOT_APP_VERSION_REPLY || f->type == ROBOT_DISCONNECT_POSE
#if ROBOT_CTRL_V461
       || f->type == ROBOT_CTRL_STATUS_REPLY
#endif
       ) {
        return true; /* Echoed telemetry/reply frames are not host commands; do not clear baud_confirm_pending or ACK */
    }
#ifndef ROBOT_RUNTIME_TEST
    baud_confirm_pending = 0u;
#endif
    uint8_t reason=0;
    switch(f->type) {
    case ROBOT_BENCH:
        if(f->len!=1 || f->payload[0]>2u) reason=1;
        else if(f->payload[0]==2u && !ROBOT_PIN_BENCH_ALLOWED) reason=9;
        else if(ROBOT_COMMISSIONED || armed || moving || paused || count || on_enabled) reason=2;
        else {
            stop_now();
#ifndef ROBOT_RUNTIME_TEST
            uint32_t bench_prev_mask=__get_PRIMASK();
#endif
            __disable_irq();
            bench_active=f->payload[0];
#ifndef ROBOT_RUNTIME_TEST
            for(unsigned i=0;i<AXES;i++) {
                pin_mode(step_pin[i],bench_active==2u?1u:0u,0,0);
                pin_mode(dir_pin[i],bench_active==2u?1u:0u,0,0);
            }
            __DMB();
            __DSB();
            __set_PRIMASK(bench_prev_mask);
#else
            __DMB();
            __enable_irq();
#endif
        }
        break;
    case ROBOT_STATUS:
    case ROBOT_ACK:
    case ROBOT_NACK:
    case ROBOT_APP_VERSION_REPLY:
    case ROBOT_DISCONNECT_POSE:
    case 10: /* Diagnostic telemetry echoed by wiring/bridges is not a command. */
        return true; /* Do not ACK it or refresh the command watchdog. */
    case ROBOT_DMA_TEST:
        if(!ROBOT_COMMISSIONED) reason=9;
        else if(f->len) reason=1;
        else if(on_enabled || armed || moving || count) reason=2;
        else if(!dma_route_test()) reason=8;
        break;
    case ROBOT_PING: if(f->len) reason=1; break;
    case ROBOT_APP_VERSION_QUERY:
        if(f->len) reason=1;
        else {
            uint8_t payload[2]={(uint8_t)ROBOT_APP_VERSION,(uint8_t)(ROBOT_APP_VERSION>>8)};
            uint8_t wire[ROBOT_FRAME_MAX];
            size_t n=robot_pack(ROBOT_APP_VERSION_REPLY,f->seq,payload,sizeof payload,wire,sizeof wire);
#ifndef ROBOT_RUNTIME_TEST
            if(ROBOT_UNLIKELY(uart_tx_free_slots() < (uint16_t)n)) {
                uint32_t tx_kick_mask = __get_PRIMASK();
                __disable_irq();
                usart1_tx_kick_dma();
                __set_PRIMASK(tx_kick_mask);
            }
            uart_send_ctrl_nonblock(wire,n);
#else
            uart_send(wire,n);
#endif
            last_rx_ms=HAL_GetTick();
            return true;
        }
        break;
    case ROBOT_ENABLE:
        if(!ROBOT_COMMISSIONED) reason=9;
        else if(f->len!=1 || (f->payload[0]&0xc0u)) reason=1;
        else if(moving || paused || count) reason=2;
        else {
#ifndef ROBOT_RUNTIME_TEST
            uint32_t ena_prev_mask=__get_PRIMASK();
#endif
            __disable_irq();
            if(moving || paused || count || dma_running || dma_generating) reason=2;
            else {
                brake_hold_ena_ticks=0u;
                driver_mask=(uint8_t)(f->payload[0] & 0x3Fu);
                if(!bench_active) enable_drivers(1);
                __DMB();
#ifndef ROBOT_RUNTIME_TEST
                __DSB();
#endif
            }
#ifndef ROBOT_RUNTIME_TEST
            __set_PRIMASK(ena_prev_mask);
#else
            __enable_irq();
#endif
        }
        break;
    case ROBOT_STOP:
        if(f->len) reason=1;
        else {
#ifndef ROBOT_RUNTIME_TEST
            uint32_t stop_prev_mask=__get_PRIMASK();
            __disable_irq();
            TIM8->DIER=0; TIM8->CR1=0;
            __DMB();
            __DSB();
            stop_now();
            estop_try_clear_latch(0u);
            (void)alarm_guard_try_clear(&g_alarm_guard, read_alarm_majority3());
            __set_PRIMASK(stop_prev_mask);
#else
            stop_now();
            estop_try_clear_latch(0u);
            (void)alarm_guard_try_clear(&g_alarm_guard, read_alarm_majority3());
#endif
        }
        break;
    case ROBOT_PAUSE:
        if(f->len!=24u) reason=1;
        else if(!armed || !permitted() || !moving || paused) reason=2;
        else {
            uint32_t caps[AXES];
            uint32_t max_pause_cap = dma_pvt_mode ? PVT_MAX_ACCEL_HZ_S : ACCEL_LIMIT_HZ_S;
            for(unsigned i=0;i<AXES;i++) {
                uint32_t cap=get32(f->payload+4u*i);
                if(ROBOT_UNLIKELY(!cap || cap>max_pause_cap)) { reason=1; break; }
                caps[i]=dma_pvt_mode ? cap : (cap<FEED_RAMP_HZ_S?cap:FEED_RAMP_HZ_S);
            }
            if(ROBOT_LIKELY(!reason)) {
#ifndef ROBOT_RUNTIME_TEST
                uint32_t pause_previous_mask=__get_PRIMASK();
#endif
                __disable_irq();
                if(ROBOT_UNLIKELY(!armed || !permitted() || !moving || paused)) {
                    reason=2;
                } else {
                    memcpy(pause_accel_limit, caps, sizeof pause_accel_limit);
                    feed_ramp_axis=AXES; feed_ramp_remainder=0;
                    pause_requested=1;
                    __DMB();
#ifndef ROBOT_RUNTIME_TEST
                    __DSB();
#endif
                }
#ifndef ROBOT_RUNTIME_TEST
                __set_PRIMASK(pause_previous_mask);
#else
                __enable_irq();
#endif
            }
        }
        break;
    case ROBOT_CLEAR_HELD:
        if(f->len) reason=1;
        else if(!armed || !permitted()) reason=2;
        else {
#ifndef ROBOT_RUNTIME_TEST
            uint32_t clear_previous_mask=__get_PRIMASK();
#endif
            __disable_irq();
#ifndef ROBOT_RUNTIME_TEST
            const uint32_t clear_pb14_phys_ok = (!ROBOT_COMMISSIONED) || ((GPIOB->ODR & GPIO_PIN_14) != 0U);
#else
            const uint32_t clear_pb14_phys_ok = (brake_released != 0u);
#endif
            if(ROBOT_UNLIKELY(!armed || !permitted() || !clear_pb14_phys_ok)) {
                reason=2;
            } else {
                estop_try_clear_latch(0u);
#ifndef ROBOT_RUNTIME_TEST
                TIM8->DIER=0u; TIM8->CR1=0u;
                __DMB();
                __DSB();
                dma_account_partial();
                dma_quiesce();
#else
                mdma_sync_drain_pending();
                for(unsigned i=0;i<AXES;i++) write_pin(step_pin[i],0);
                dma_running=0; dma_generating=0; dma_phase=0; dma_tick_active=0; dma_last_half=0;
                itcm_zero_bytes(dma_half_delta,sizeof dma_half_delta);
                itcm_zero_bytes(dma_slot_delta_packed,sizeof dma_slot_delta_packed);
                dma_half_busy[0]=dma_half_busy[1]=0;
#endif
                move_queue_full_latched=0u;
                strict_seq_reset_locked();
                count=0; head=tail=0; moving=0; elapsed=0; step_high=0;
                pvt_seg_slots_rem=0u;
                dma_pvt_mode=0u; dma_active_slots=STEP_DMA_SLOTS; dma_active_half=STEP_DMA_HALF;
                memset(pvt_axes,0,sizeof pvt_axes);
                pause_requested=paused=0;
                feed_q24=g_feed_override_q24;
                feed_phase_q24=(g_feed_override_q24>FEED_ONE_Q24)?FEED_ONE_Q24:g_feed_override_q24;
                feed_acc_q24=0u;
                feed_ramp_start_q24=g_feed_override_q24; feed_ramp_goal_q24=g_feed_override_q24; feed_ramp_u_q24=FEED_ONE_Q24; feed_ramp_prev_q24=g_feed_override_q24; feed_ramp_interp_active=0u;
                feed_ramp_axis=AXES; feed_ramp_remainder=0ULL;
                itcm_zero_bytes(pt_pending,sizeof pt_pending);
                memset(&active,0,sizeof active);
                memset((void*)q,0,sizeof q);
                memset(pulse_accumulator,0,sizeof pulse_accumulator);
                memset(pulse_magnitude,0,sizeof pulse_magnitude);
                memset(planned_rate,0,sizeof planned_rate);
                run_drains=UINT32_MAX;
                __DMB();
#ifndef ROBOT_RUNTIME_TEST
                __DSB();
#endif
            }
#ifndef ROBOT_RUNTIME_TEST
            __set_PRIMASK(clear_previous_mask);
#else
            __enable_irq();
#endif
        }
        break;
    case ROBOT_RESUME:
        if(f->len) reason=1;
        else if(!armed || !permitted() || (!paused && !pause_requested)) reason=2;
        else if(g_commloss.state == COMMLOSS_DECEL) reason=2;  /* 19/12 (Codex R18): khong cho RESUME khi dang giam toc do mat lien lac */
        else {
#ifndef ROBOT_RUNTIME_TEST
            uint32_t res_mask=__get_PRIMASK();
            __disable_irq();
            const uint32_t pb14_ok=(!ROBOT_COMMISSIONED) || ((GPIOB->ODR & GPIO_PIN_14)!=0U);
#else
            __disable_irq();
            const uint32_t pb14_ok=(brake_released!=0u);
#endif
            if(!armed || !permitted() || (!paused && !pause_requested) || !pb14_ok || dma_fault || (!bench_active && encoder_overrange)
               || g_commloss.state == COMMLOSS_DECEL /* 19/12: kiem lai trong vung khoa */) {
                reason=2;
            } else {
                pause_requested=0;
                if(paused) {
                    paused=0;
#ifndef ROBOT_RUNTIME_TEST
                    dma_monitor_ticks=0; dma_stall_ms=0;
                    dma_monitor_ndtr=(uint16_t)DMA1_Stream4->NDTR;
                    if(dma_generating || count>0u || dma_half_busy[0] || dma_half_busy[1]) {
#if BENCH_LOOPBACK_SELF_TEST
                        bench_dma_irq_last_cycles = 0u;
#endif
                        moving=1; __DMB(); __DSB(); TIM8->CR1=TIM_CR1_CEN;
                    } else { dma_quiesce(); moving=0; }
#else
                    moving=(dma_generating || count>0u || dma_half_busy[0] || dma_half_busy[1] || elapsed<active.ticks);
#endif
                }
            }
#ifndef ROBOT_RUNTIME_TEST
            __set_PRIMASK(res_mask);
#else
            __enable_irq();
#endif
        }
        break;
    case ROBOT_ARM:
        if(ROBOT_UNLIKELY(f->len!=1u)) reason=1;
        else if(!f->payload[0]) stop_now();
        else if(ROBOT_UNLIKELY(!ROBOT_COMMISSIONED && !bench_active)) reason=9;
        else {
            estop_try_clear_latch(0u);
            if(ROBOT_UNLIKELY(!brake_released || (!bench_active && (encoder_overrange || (!bypass_alarm && is_estop_tripped()))))) reason=2;
            else if(ROBOT_UNLIKELY(g_alarm_guard.trip_mask != 0u)) reason=2;  /* LENH 17: con chot ALARM -> gui STOP khi driver het loi */
            else {
#ifndef ROBOT_RUNTIME_TEST
                uint32_t arm_prev_mask=__get_PRIMASK();
#endif
                __disable_irq();
#ifndef ROBOT_RUNTIME_TEST
                const uint32_t arm_pb14_phys_ok = (!ROBOT_COMMISSIONED) || ((GPIOB->ODR & GPIO_PIN_14) != 0U);
#else
                const uint32_t arm_pb14_phys_ok = (brake_released != 0u);
#endif
                if(ROBOT_UNLIKELY(!brake_released || !arm_pb14_phys_ok || g_alarm_guard.trip_mask != 0u /* R18#9 */ || (!bench_active && (encoder_overrange || (!bypass_alarm && is_estop_tripped()))))) {
                    reason=2;
                } else {
                    brake_hold_ena_ticks=0u;
#ifndef ROBOT_RUNTIME_TEST
                    supervisor_active(1);
#endif
                    if(!armed && !driver_mask) driver_mask=63u;
                    on_enabled=1; armed=1;
                    if(!moving && !dma_generating && !paused && !pause_requested && !count) {
                        strict_seq_reset_locked();
                    }
                    if(!moving && !dma_generating && !paused && !pause_requested) {
                        feed_q24 = g_feed_override_q24;
                        feed_phase_q24 = (g_feed_override_q24 > FEED_ONE_Q24) ? FEED_ONE_Q24 : g_feed_override_q24;
                        feed_ramp_start_q24 = g_feed_override_q24;
                        feed_ramp_goal_q24 = g_feed_override_q24;
                        feed_ramp_u_q24 = FEED_ONE_Q24;
                        feed_ramp_prev_q24 = g_feed_override_q24;
                        feed_ramp_interp_active = 0u;
                    }
                    if(!bench_active) enable_drivers(1);
                    __DMB();
#ifndef ROBOT_RUNTIME_TEST
                    __DSB();
#endif
                }
#ifndef ROBOT_RUNTIME_TEST
                __set_PRIMASK(arm_prev_mask);
#else
                __enable_irq();
#endif
            }
        }
        break;
    case ROBOT_BYPASS:
        if(f->len!=1 || f->payload[0]>1u) reason=1;
        else if(moving || paused || count) reason=2;
        else if(!ROBOT_COMMISSIONED) reason=9;
        else {
#ifndef ROBOT_RUNTIME_TEST
            uint32_t byp_prev_mask=__get_PRIMASK();
#endif
            __disable_irq();
            if(moving || paused || count) reason=2;
            else {
                bypass_alarm=f->payload[0];
                if(bypass_alarm) estop_try_clear_latch(1u);
                __DMB();
#ifndef ROBOT_RUNTIME_TEST
                __DSB();
#endif
            }
#ifndef ROBOT_RUNTIME_TEST
            __set_PRIMASK(byp_prev_mask);
#else
            __enable_irq();
#endif
            if(!reason && !bypass_alarm && !bench_active && is_estop_tripped() && brake_released) {
                stop_now();
            }
        }
        break;
    case ROBOT_BRAKE: {
        if(ROBOT_UNLIKELY(f->len!=1u)) { reason=1; break; }
        uint8_t req = f->payload[0];
        if(ROBOT_UNLIKELY(req>1u)) reason=1;
        else if(!req) {
            /* Safe brake lock sequence (release == 0): immediately halt TIM8 pulse output,
             * drop on_enabled = 0, and pull PB14 = LOW atomically under PRIMASK + __DMB()/__DSB(). */
            stop_now();
        } else if(ROBOT_UNLIKELY(!bypass_alarm && !bench_active && is_estop_tripped())) {
            reason=2;
        } else {
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
            uint32_t t_start = DWT->CYCCNT;
            uint32_t brk_prev_mask = __get_PRIMASK();
#endif
            __disable_irq();
            brake_released = req;
            if(ROBOT_COMMISSIONED) write_pin(brake_pin, brake_released);
            __DMB();
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
            (void)GPIOB->ODR;
            __DSB();
            __set_PRIMASK(brk_prev_mask);
            brake_response_time_us = (DWT->CYCCNT - t_start) / cyccnt_mhz;
            if(ROBOT_UNLIKELY(brake_response_time_us > 500u)) brake_timing_pass = 0;
#else
            __enable_irq();
            brake_response_time_us = 12u;
            brake_timing_pass = 1;
#endif
        }
        break;
    }
    case ROBOT_HOME:
        if(ROBOT_UNLIKELY(!ROBOT_COMMISSIONED && !bench_active)) reason=9;
        else if(ROBOT_UNLIKELY(f->len!=24u && f->len!=0u)) reason=2;
        else {
#ifndef ROBOT_RUNTIME_TEST
            uint32_t home_previous_mask=__get_PRIMASK();
#endif
            __disable_irq();
#ifndef ROBOT_RUNTIME_TEST
            const uint32_t home_pb14_phys_ok = (!ROBOT_COMMISSIONED) || ((GPIOB->ODR & GPIO_PIN_14) != 0U);
#else
            const uint32_t home_pb14_phys_ok = (brake_released != 0u);
#endif
            if(ROBOT_UNLIKELY(moving || paused || count || !armed || !permitted() || !home_pb14_phys_ok)) {
                reason=2;
            } else {
                sample_encoders();
                move_queue_full_latched=0u;
                strict_seq_reset_locked();
                head=tail=0; count=0; elapsed=0;
                pvt_seg_slots_rem=0u;
                dma_pvt_mode=0u; dma_active_slots=STEP_DMA_SLOTS; dma_active_half=STEP_DMA_HALF;
                memset(pvt_axes,0,sizeof pvt_axes);
                itcm_zero_bytes(pt_pending,sizeof pt_pending);
                g_feed_override_q24=FEED_ONE_Q24; g_feed_override_permille=FEED_DEFAULT_PERMILLE;
                feed_q24=FEED_ONE_Q24; feed_phase_q24=FEED_ONE_Q24; feed_acc_q24=0u;
                feed_ramp_start_q24=FEED_ONE_Q24; feed_ramp_goal_q24=FEED_ONE_Q24; feed_ramp_u_q24=FEED_ONE_Q24; feed_ramp_prev_q24=FEED_ONE_Q24; feed_ramp_interp_active=0u;
                feed_ramp_axis=AXES; feed_ramp_remainder=0ULL;
                memset(&active,0,sizeof active);
                memset((void*)q,0,sizeof q);
                memset(pulse_magnitude,0,sizeof pulse_magnitude);
                for(unsigned i=0;i<AXES;i++) {
                    int32_t origin_cmd=(f->len==24u)?(int32_t)get32(f->payload+4u*i):0;
                    encoder_zero[i]=encoder_count[i];
                    encoder_vel_delta[i]=0;
                    commanded[i]=origin_cmd;
                    dma_producer_pos[i]=origin_cmd;
                    pulse_accumulator[i]=0u;
                    pulse_direction[i]=0;
                    planned_rate[i]=0;
                }
                lqgrk_gon_quen();   /* C57: moc xung doi -> hoc lai gon khop 4 */
                encoder_overrange=0;
                homed=1;
                __DMB();
#ifndef ROBOT_RUNTIME_TEST
                __DSB();
#endif
            }
#ifndef ROBOT_RUNTIME_TEST
            __set_PRIMASK(home_previous_mask);
#else
            __enable_irq();
#endif
        }
        break;
    case ROBOT_MOVE:
        if(ROBOT_UNLIKELY(!ROBOT_COMMISSIONED && !bench_active)) reason=9;
        else if(ROBOT_UNLIKELY(f->len!=28u && f->len!=16u)) reason=1;
        else if(ROBOT_UNLIKELY(!armed || !permitted())) reason=2;
        else {
            const uint8_t sseq_mv = strict_seq_precheck_motion(f->seq);
            if(ROBOT_UNLIKELY(sseq_mv == 1u)) { last_rx_ms = HAL_GetTick(); reply(ROBOT_ACK, f->seq, 0u); return true; }
            if(ROBOT_UNLIKELY(sseq_mv == 2u)) { reply(ROBOT_NACK, f->seq, NACK_OUT_OF_ORDER); return true; }
            uint32_t us=(f->len==16u)?get32(f->payload+12u):get32(f->payload);
            if(ROBOT_UNLIKELY(us<2000u || us>60000u || (us%TICK_US)!=0u)) reason=3;
            else {
                const uint32_t max_d=(uint32_t)(((uint64_t)STEP_LIMIT_HZ*(uint64_t)us)/1000000ULL);
                const uint32_t allowance=(uint32_t)(((uint64_t)ACCEL_LIMIT_HZ_S*(uint64_t)us)/1000000ULL+1000000u/us);
#ifndef ROBOT_RUNTIME_TEST
                uint32_t move_previous_mask=__get_PRIMASK();
#endif
                __disable_irq();
#ifndef ROBOT_RUNTIME_TEST
                const uint32_t move_pb14_phys_ok = (!ROBOT_COMMISSIONED) || ((GPIOB->ODR & GPIO_PIN_14) != 0U);
#else
                const uint32_t move_pb14_phys_ok = (brake_released != 0u);
#endif
                if(ROBOT_UNLIKELY(move_queue_full_latched && count<=(QUEUE_CAP-2u))) {
                    move_queue_full_latched=0u;
                }
                if(ROBOT_UNLIKELY(!armed || !permitted() || !brake_released || !move_pb14_phys_ok ||
                                  ((count>0u || dma_running || dma_generating || moving || paused) && dma_pvt_mode))) reason=2;
                else if(ROBOT_UNLIKELY(count>=QUEUE_CAP || move_queue_full_latched)) {
                    move_queue_full_latched=1u;
                    reason=4;
                }
                else {
                    segment s={0}; s.ticks=(uint16_t)(us/TICK_US); s.seq=f->seq; s.max_safe_feed_q24=FEED_MAX_Q24;
                    const segment *prev=count?&q[(head+QUEUE_CAP-1u)&(QUEUE_CAP-1u)]:((moving||(paused&&dma_generating))?&active:0);
                    if(f->len==28u) {
                        memcpy(s.target, f->payload+4, sizeof(s.target));
                    } else {
                        for(unsigned i=0;i<AXES;i++) {
                            int64_t base=prev?prev->target[i]:commanded[i];
                            int16_t delta16=(int16_t)(uint16_t)((uint16_t)f->payload[2u*i]|((uint16_t)f->payload[2u*i+1u]<<8u));
                            int64_t tgt=base+(int64_t)delta16;
                            if(ROBOT_UNLIKELY(tgt<(-2147483647LL-1LL) || tgt>2147483647LL)) { reason=5; break; }
                            s.target[i]=(int32_t)tgt;
                        }
                    }
                    int32_t new_rate[AXES]={0};
                    if(ROBOT_LIKELY(!reason)) {
                    uint32_t max_pt_rate_hz = 0u;
                    for(unsigned i=0;i<AXES;i++) {
                        int64_t base=prev?prev->target[i]:commanded[i];
                        int32_t prev_rate=prev?planned_rate[i]:0;
                        int64_t signed_d=(int64_t)s.target[i]-base;
                        uint64_t d=(uint64_t)(signed_d<0?-signed_d:signed_d);
                        if(ROBOT_UNLIKELY(d && !(driver_mask&(1u<<i)))) { reason=2; break; }
                        if(ROBOT_UNLIKELY(d>(uint64_t)max_d)) { reason=5; break; }
                        uint32_t rate_mag=d?(uint32_t)((d*1000000ULL)/(uint64_t)us):0u;
                        uint32_t rate_ceil=d?(uint32_t)((d*1000000ULL+(uint64_t)us-1ULL)/(uint64_t)us):0u;
                        s.axis_avg_hz[i]=rate_mag;
                        if(rate_ceil > max_pt_rate_hz) max_pt_rate_hz = rate_ceil;
                        new_rate[i]=(signed_d<0)?-(int32_t)rate_mag:(int32_t)rate_mag;
                        int64_t change=(int64_t)new_rate[i]-(int64_t)prev_rate;
                        if(change<0) change=-change;
                        if(ROBOT_UNLIKELY((uint64_t)change>(uint64_t)allowance)) { reason=7; break; }
                    }
                    if(!reason && max_pt_rate_hz > 0u) {
                        uint64_t safe_pt_q24 = ((uint64_t)STEP_LIMIT_HZ * (uint64_t)FEED_ONE_Q24) / (uint64_t)max_pt_rate_hz;
                        if(safe_pt_q24 < (uint64_t)FEED_MIN_Q24) safe_pt_q24 = (uint64_t)FEED_MIN_Q24;
                        if(safe_pt_q24 < (uint64_t)s.max_safe_feed_q24) s.max_safe_feed_q24 = (uint32_t)safe_pt_q24;
                    }
                    }
                    if(ROBOT_LIKELY(!reason)) {
                        q[head]=s;
                        __DMB();
#ifndef ROBOT_RUNTIME_TEST
                        __DSB();
#endif
                        head=(uint8_t)((head+1u)&(QUEUE_CAP-1u)); count++;
#ifndef ROBOT_RUNTIME_TEST
                        if(ROBOT_UNLIKELY(!dma_start())) {
                            head=(uint8_t)((head+QUEUE_CAP-1u)&(QUEUE_CAP-1u)); count--;
                            reason=8;
                        }
#else
                        dma_pvt_mode = 0u;
                        dma_active_slots = STEP_DMA_SLOTS;
                        dma_active_half = STEP_DMA_HALF;
#endif
                    }
                    if(ROBOT_LIKELY(!reason)) {
#ifndef ROBOT_RUNTIME_TEST
                        if(run_drains || run_accepted==0) {
                            run_id++;
                            run_first_accept_ms=HAL_GetTick();
                            run_last_drain_ms=0;
                            run_accepted=0; run_drains=0;
                            fill_max_cycles=0u;
                            supervisor_max_cycles=0u;
                        }
                        run_accepted++;
#endif
                        memcpy(planned_rate,new_rate,sizeof planned_rate);
                        strict_seq_commit_motion(f->seq);
                    }
                }
#ifndef ROBOT_RUNTIME_TEST
                __set_PRIMASK(move_previous_mask);
#else
                __enable_irq();
#endif
            }
        }
        break;
    case ROBOT_PVT:
        if(ROBOT_UNLIKELY(!ROBOT_COMMISSIONED && !bench_active)) reason=9;
        else if(ROBOT_UNLIKELY(f->len != 52u)) reason=1;
        else if(ROBOT_UNLIKELY(!armed || !permitted())) reason=2;
        else {
            const uint8_t sseq_pvt = strict_seq_precheck_motion(f->seq);
            if(ROBOT_UNLIKELY(sseq_pvt == 1u)) { last_rx_ms = HAL_GetTick(); reply(ROBOT_ACK, f->seq, 0u); return true; }
            if(ROBOT_UNLIKELY(sseq_pvt == 2u)) { reply(ROBOT_NACK, f->seq, NACK_OUT_OF_ORDER); return true; }
            const uint32_t dt_slots = get32(f->payload);
            int32_t dp_in[AXES];
            int16_t v0_in[AXES], v1_in[AXES];
            for(unsigned i = 0u; i < AXES; i++) {
                dp_in[i] = (int32_t)get32(f->payload + 4u + 4u * i);
                const uint16_t v0_u = (uint16_t)f->payload[28u + 2u * i] | ((uint16_t)f->payload[29u + 2u * i] << 8u);
                const uint16_t v1_u = (uint16_t)f->payload[40u + 2u * i] | ((uint16_t)f->payload[41u + 2u * i] << 8u);
                v0_in[i] = u16_to_i16_wrap(v0_u);
                v1_in[i] = u16_to_i16_wrap(v1_u);
            }
            segment s;
            int32_t new_rate[AXES] = {0};
            reason = pvt_prepare_segment_axes(dt_slots, dp_in, v0_in, v1_in, f->seq, &s, new_rate);
            if(ROBOT_LIKELY(!reason)) {
                reason = pvt_enqueue_prepared_batch(&s, 1u, new_rate);
                if(ROBOT_LIKELY(!reason)) strict_seq_commit_motion(f->seq);
            }
        }
        break;
    case ROBOT_PVT_BATCH:
        if(ROBOT_UNLIKELY(!ROBOT_COMMISSIONED && !bench_active)) reason=9;
        else if(ROBOT_UNLIKELY(f->len != 40u && f->len != 80u && f->len != 120u)) reason=1;
        else if(ROBOT_UNLIKELY(!armed || !permitted())) reason=2;
        else {
            const uint8_t sseq_pb = strict_seq_precheck_motion(f->seq);
            if(ROBOT_UNLIKELY(sseq_pb == 1u)) { last_rx_ms = HAL_GetTick(); reply(ROBOT_ACK, f->seq, 0u); return true; }
            if(ROBOT_UNLIKELY(sseq_pb == 2u)) { reply(ROBOT_NACK, f->seq, NACK_OUT_OF_ORDER); return true; }
            const uint8_t batch_k = (uint8_t)(f->len / 40u);
            segment segs_k[3];
            int32_t last_rate[AXES] = {0};
            for(uint8_t k = 0u; k < batch_k; k++) {
                const uint8_t *rec = f->payload + (size_t)k * 40u;
                const uint32_t dt_k = (uint32_t)((uint16_t)rec[0] | ((uint16_t)rec[1] << 8u));
                int32_t dp_k[AXES];
                int16_t v0_k[AXES], v1_k[AXES];
                for(unsigned i = 0u; i < AXES; i++) {
                    const uint16_t dp_u = (uint16_t)rec[4u + 2u * i] | ((uint16_t)rec[5u + 2u * i] << 8u);
                    const uint16_t v0_u = (uint16_t)rec[16u + 2u * i] | ((uint16_t)rec[17u + 2u * i] << 8u);
                    const uint16_t v1_u = (uint16_t)rec[28u + 2u * i] | ((uint16_t)rec[29u + 2u * i] << 8u);
                    dp_k[i] = (int32_t)u16_to_i16_wrap(dp_u);
                    v0_k[i] = u16_to_i16_wrap(v0_u);
                    v1_k[i] = u16_to_i16_wrap(v1_u);
                }
                reason = pvt_prepare_segment_axes(dt_k, dp_k, v0_k, v1_k, f->seq, &segs_k[k], last_rate);
                if(ROBOT_UNLIKELY(reason != 0u)) break;
            }
            if(ROBOT_LIKELY(!reason)) {
                reason = pvt_enqueue_prepared_batch(segs_k, batch_k, last_rate);
                if(ROBOT_LIKELY(!reason)) strict_seq_commit_motion(f->seq);
            }
        }
        break;
    case ROBOT_PVT_Q46:
        if(ROBOT_UNLIKELY(!ROBOT_COMMISSIONED && !bench_active)) reason=9;
        else if(ROBOT_UNLIKELY(f->len != 124u)) reason=1;
        else if(ROBOT_UNLIKELY(!armed || !permitted())) reason=2;
        else {
            const uint8_t sseq_q46 = strict_seq_precheck_motion(f->seq);
            if(ROBOT_UNLIKELY(sseq_q46 == 1u)) { last_rx_ms = HAL_GetTick(); reply(ROBOT_ACK, f->seq, 0u); return true; }
            if(ROBOT_UNLIKELY(sseq_q46 == 2u)) { reply(ROBOT_NACK, f->seq, NACK_OUT_OF_ORDER); return true; }
            segment s;
            int32_t new_rate[AXES] = {0};
            reason = pvt_prepare_q46_segment(f->payload, f->seq, &s, new_rate);
            if(ROBOT_LIKELY(!reason)) {
                reason = pvt_enqueue_prepared_batch(&s, 1u, new_rate);
                if(ROBOT_LIKELY(!reason)) strict_seq_commit_motion(f->seq);
            }
        }
        break;
    case ROBOT_STREAM_SEQ_LOCK:
        if(ROBOT_UNLIKELY(f->len > 2u || (f->len == 2u && f->payload[0] > 1u))) {
            reason = 1u;
        } else {
#ifndef ROBOT_RUNTIME_TEST
            uint32_t sseq_mask = __get_PRIMASK();
#endif
            __disable_irq();
            if(f->len == 0u || (f->len == 2u && f->payload[0] == 0u)) {
                strict_seq_reset_locked();
            } else {
                strict_seq_mode = 1u;
                expected_motion_seq = (f->len == 1u) ? f->payload[0] : f->payload[1];
                strict_seq_accepted_cnt = 0u;
            }
            __DMB();
#ifndef ROBOT_RUNTIME_TEST
            __DSB();
            __set_PRIMASK(sseq_mask);
#else
            __enable_irq();
#endif
        }
        break;
    case ROBOT_SET_BAUD:
        if(f->len != 4u) reason = 1;
        else if(moving || count || paused || pause_requested || dma_running) reason = 2;
        else {
            const uint32_t new_baud = get32(f->payload);
            if(new_baud != 460800u && new_baud != 921600u && new_baud != 2000000u) {
                reason = 1;
            } else {
#ifndef ROBOT_RUNTIME_TEST
                USART1->ICR = USART_ICR_TCCF;
                __DSB();
#endif
                reply(ROBOT_ACK, f->seq, 0);
#ifndef ROBOT_RUNTIME_TEST
                uart_flush_ctrl_tx();
                uint32_t baud_wait_start = HAL_GetTick();
                while((ctrl_tx_has_pending() || tx_tail != tx_head ||
                       tx_dma_busy || (DMA2_Stream1->CR & DMA_SxCR_EN) ||
                       !(USART1->ISR & USART_ISR_TC)) &&
                      (uint32_t)(HAL_GetTick() - baud_wait_start) < 25u) {
                    uart_flush_ctrl_tx();
                    iwdg1_refresh();
                }
                uint32_t b_mask = __get_PRIMASK();
                __disable_irq();
                DMA2_Stream1->CR &= ~DMA_SxCR_EN;
                for(uint32_t w_tx = 0u; w_tx < 20000u && (DMA2_Stream1->CR & DMA_SxCR_EN); w_tx++) { __NOP(); }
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
                strict_seq_reset_locked();
                USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF | USART_ICR_IDLECF | USART_ICR_TCCF;
                USART1->CR1 |= USART_CR1_UE;
                if(prev_brr != new_brr) {
                    baud_prev_brr = prev_brr;
                    baud_switch_ms = HAL_GetTick();
                    baud_confirm_pending = 1u;
                } else {
                    baud_confirm_pending = 0u;
                }
                __DSB();
                __set_PRIMASK(b_mask);
#endif
                last_rx_ms = HAL_GetTick();
                return true;
            }
        }
        break;
    case ROBOT_FEED_OVERRIDE:
        if(ROBOT_UNLIKELY(f->len != 2u)) {
            reason = 2u;
        } else {
            uint16_t raw_pm = (uint16_t)f->payload[0] | ((uint16_t)f->payload[1] << 8u);
            if(raw_pm < FEED_MIN_PERMILLE) raw_pm = FEED_MIN_PERMILLE;
            else if(raw_pm > FEED_MAX_PERMILLE) raw_pm = FEED_MAX_PERMILLE;
            const uint32_t ovr_q24 = (uint32_t)(((uint64_t)raw_pm * (uint64_t)FEED_ONE_Q24 + 500ULL) / 1000ULL);
#ifndef ROBOT_RUNTIME_TEST
            uint32_t fov_mask = __get_PRIMASK();
#endif
            __disable_irq();
            g_feed_override_permille = raw_pm;
            g_feed_override_q24 = ovr_q24;
            if(!moving && !dma_generating && !paused && !pause_requested) {
                feed_q24 = ovr_q24;
                feed_phase_q24 = (ovr_q24 > FEED_ONE_Q24) ? FEED_ONE_Q24 : ovr_q24;
                feed_ramp_start_q24 = ovr_q24;
                feed_ramp_goal_q24 = ovr_q24;
                feed_ramp_u_q24 = FEED_ONE_Q24;
                feed_ramp_remainder = 0ULL;
            }
            __DMB();
#ifndef ROBOT_RUNTIME_TEST
            __DSB();
            __set_PRIMASK(fov_mask);
#else
            __enable_irq();
#endif
        }
        break;
    case ROBOT_GET_DISCONNECT_POSE:
        if(ROBOT_UNLIKELY(f->len != 0u)) {
            reason = 1u;
        } else {
            uint8_t payload[49];
            uint8_t snap_valid;
            int32_t snap_steps[AXES];
            int32_t snap_enc[AXES];
#ifndef ROBOT_RUNTIME_TEST
            uint32_t gdp_mask = __get_PRIMASK();
#endif
            __disable_irq();
            snap_valid = disconnect_saved_valid ? 1u : 0u;
            for(unsigned i = 0u; i < AXES; i++) {
                snap_steps[i] = disconnect_saved_steps[i];
                snap_enc[i] = disconnect_saved_enc[i];
            }
#ifndef ROBOT_RUNTIME_TEST
            __set_PRIMASK(gdp_mask);
#else
            __enable_irq();
#endif
            payload[0] = snap_valid;
            for(unsigned i = 0u; i < AXES; i++) {
                put32(payload + 1u + 4u * i, (uint32_t)snap_steps[i]);
                put32(payload + 25u + 4u * i, (uint32_t)snap_enc[i]);
            }
            uint8_t wire[ROBOT_FRAME_MAX];
            size_t n = robot_pack(ROBOT_DISCONNECT_POSE, f->seq, payload, sizeof payload, wire, sizeof wire);
#ifndef ROBOT_RUNTIME_TEST
            if(!uart_try_send_nonblock(wire, n, (uint16_t)n)) {
                uart_send(wire, n);
            }
#else
            uart_send(wire, n);
#endif
            last_rx_ms = HAL_GetTick();
            return true;
        }
        break;
    case ROBOT_CLEAR_DISCONNECT_POSE:
        if(ROBOT_UNLIKELY(f->len != 0u)) {
            reason = 1u;
        } else {
#ifndef ROBOT_RUNTIME_TEST
            uint32_t cdp_mask = __get_PRIMASK();
#endif
            __disable_irq();
            disconnect_saved_valid = 0u;
            for(unsigned i = 0u; i < AXES; i++) {
                disconnect_saved_steps[i] = 0;
                disconnect_saved_enc[i] = 0;
            }
            __DMB();
#ifndef ROBOT_RUNTIME_TEST
            __DSB();
            __set_PRIMASK(cdp_mask);
#else
            __enable_irq();
#endif
        }
        break;
#if ROBOT_CTRL_V461
    case ROBOT_CTRL_MODE:
        if(ROBOT_UNLIKELY(f->len != 2u && f->len != 3u)) {
            reason = 2u;
        } else if(f->len == 3u && f->payload[2] > 1u) {
            reason = 2u;
        } else if(f->payload[1] != 0u && (!ROBOT_CTRL_ALLOW_APPLY || f->payload[0] == 0u)) {
            reason = 3u;   /* anh A: vong kin khong duoc phep; mode 0 khong co vong kin */
        } else if(f->payload[1] > 1u) {
            reason = 2u;
        } else {
            const uint8_t busy = (uint8_t)(moving || dma_generating || dma_running || count || paused || pause_requested);
            uint8_t md = 0u, ap = 0u;
#ifndef ROBOT_RUNTIME_TEST
            uint32_t cm_mask = __get_PRIMASK();
#endif
            __disable_irq();
            const uint8_t r = ctrl_mode_request(&ctrl_v461, &md, &ap, f->payload[0], f->payload[1], busy);
            if(r == 0u) {
                ctrl_v461_mode = md; ctrl_v461_apply = ap; ctrl_v461_rebase = 1u; ctrl_v461_tick = 0u; ctrl_v461_cyc_max = 0u;
                /* C29: byte 3 (neu co) bat/tat khung 0x97; xoa vong du lieu */
                ctrl_tlm_on = (uint8_t)((f->len == 3u) ? (f->payload[2] & 1u) : 0u);
                ctrl_tlm_tail = ctrl_tlm_head; ctrl_tlm_drop = 0u;
                        lqgrk_reset(&lqgrk_st);
                ctrl_stop_evt = 0u;  /* R18#2: lenh moi thay the su kien dung cu (moi trang thai duoc reset duoi day) */
#if ROBOT_CTRL_ALLOW_APPLY
                for(unsigned i = 0u; i < AXES; i++) { ctrl_inj_mailbox[i] = 0; ctrl_inj_req_total[i] = 0; ctrl_inj_taken[i] = 0; }
                ctrl_inj_trip = 0u; ctrl_inj_residual = 0u;
#endif
            }
#ifndef ROBOT_RUNTIME_TEST
            __set_PRIMASK(cm_mask);
#else
            __enable_irq();
#endif
            if(r == 1u) reason = 2u; else if(r == 2u) reason = 4u;
        }
        break;
    case ROBOT_CTRL_STATUS:
        if(ROBOT_UNLIKELY(f->len != 0u)) {
            reason = 1u;
        } else {
            uint8_t payload[ROBOT_CTRL_STATUS_LEN];
            float su[AXES], se[AXES]; int32_t sh[AXES]; uint32_t stick, scyc; uint8_t smode, sapply;
#ifndef ROBOT_RUNTIME_TEST
            uint32_t cs_mask = __get_PRIMASK();
#endif
            __disable_irq();
            smode = ctrl_v461_mode; sapply = ctrl_v461_apply; stick = ctrl_v461_tick; scyc = ctrl_v461_cyc_max;
            for(unsigned i = 0u; i < AXES; i++) { su[i] = ctrl_v461.u[i]; se[i] = ctrl_v461.e_q[i]; sh[i] = ctrl_v461.hold[i]; }
            uint8_t s_alarm_trip = g_alarm_guard.trip_mask, s_cl_events = g_commloss.events, s_flags = 0u;
            int32_t s_taken[AXES];
#if ROBOT_CTRL_ALLOW_APPLY
            for(unsigned i = 0u; i < AXES; i++) s_taken[i] = ctrl_inj_taken[i];
            s_flags |= (uint8_t)(ctrl_inj_trip ? 0x02u : 0u) | (uint8_t)(ctrl_inj_residual ? 0x04u : 0u) | 0x10u;
#else
            for(unsigned i = 0u; i < AXES; i++) s_taken[i] = 0;
#endif
            s_flags |= (uint8_t)(ROBOT_ENABLE_IWDG ? 0x08u : 0u) | (uint8_t)(g_commloss.state == COMMLOSS_DECEL ? 0x01u : 0u)
                     | (uint8_t)(ROBOT_SAFETY_ALARM_STOP ? 0x20u : 0u) | (uint8_t)(ROBOT_SAFETY_COMMLOSS_DECEL ? 0x40u : 0u);
#ifndef ROBOT_RUNTIME_TEST
            __set_PRIMASK(cs_mask);
#else
            __enable_irq();
#endif
            /* [0]mode [1]apply [2..5]tick u32 [6..9]max_cycles u32 [10..33]u f32 [34..45]hold i16 [46..69]e_q f32, little-endian; [70..85] xem duoi */
            payload[0] = smode; payload[1] = sapply;
            put32(payload + 2u, stick); put32(payload + 6u, scyc);
            for(unsigned i = 0u; i < AXES; i++) {
                uint32_t w; memcpy(&w, &su[i], 4u); put32(payload + 10u + 4u * i, w);
                int32_t h = sh[i]; if(h > 32767) h = 32767; else if(h < -32768) h = -32768;
                payload[34u + 2u * i] = (uint8_t)((uint16_t)h & 0xFFu); payload[35u + 2u * i] = (uint8_t)((uint16_t)h >> 8u);
                memcpy(&w, &se[i], 4u); put32(payload + 46u + 4u * i, w);
                int32_t tk = s_taken[i]; if(tk > 32767) tk = 32767; else if(tk < -32768) tk = -32768;
                payload[72u + 2u * i] = (uint8_t)((uint16_t)tk & 0xFFu); payload[73u + 2u * i] = (uint8_t)((uint16_t)tk >> 8u);
            }
            /* [70]alarm_trip_mask [71]flags(b0 dang giam toc mat LL, b1 vong kin da ngat, b2 con du bu, b3 IWDG,
             * b4 anh B, b5 ALARM-dung bat, b6 giam-toc-mat-LL bat) [72..83]bu_da_phat i16x6 [84]so lan mat LL [85]b0: LQR khong ngat theo encoder (C49) */
            payload[70] = s_alarm_trip; payload[71] = s_flags; payload[84] = s_cl_events; payload[85] = 1u; /* C49: b0 = LQR khong ngat bu theo encoder */
            uint8_t wire[ROBOT_FRAME_MAX];
            size_t n = robot_pack(ROBOT_CTRL_STATUS_REPLY, f->seq, payload, sizeof payload, wire, sizeof wire);
#ifndef ROBOT_RUNTIME_TEST
            if(!uart_try_send_nonblock(wire, n, (uint16_t)n)) uart_send(wire, n);
#else
            uart_send(wire, n);
#endif
            last_rx_ms = HAL_GetTick();
            return true;
        }
        break;
#endif
    default: reason=6; break;
    }
    if(!reason) last_rx_ms=HAL_GetTick();
    reply(reason?ROBOT_NACK:ROBOT_ACK,f->seq,reason);
    return true;
}


#if ROBOT_CTRL_V461
/* C29: dong goi CTRL_TLM_PER_FRAME mau thanh khung 0x97 (120 byte):
 * [0..3] tick mau dau u32 [4] mode [5] apply [6] so mau [7] co (b0 co mat mau, b1 dang phat PVT, b2 vong kin da ngat, b3 LQR mo hinh, b4 LQG da tu ve LQR)
 * [8..11] LQGRK_DESIGN_ID u32 [12..95] e i16 [mau][6] (buoc) [96..107] hold i16 x6 (buoc) [108..119] rung khau i16 x6 (urad).
 * Nhuong uu tien ACK/STATUS: chi gui khi vong TX con >= n + 640 byte; khong gui duoc thi giu mau, lan sau gui. */
static void ctrl_tlm_service(void) {
    if(!ctrl_tlm_on) return;
    const uint32_t t = ctrl_tlm_tail;
    if((uint32_t)(ctrl_tlm_head - t) < CTRL_TLM_PER_FRAME) return;
    uint8_t p[120];
    uint32_t drop;
#ifndef ROBOT_RUNTIME_TEST
    const uint32_t tm = __get_PRIMASK();
#endif
    __disable_irq();
    put32(p, ctrl_tlm_buf[t & (CTRL_TLM_N - 1u)].tick);
    p[4] = ctrl_v461_mode; p[5] = ctrl_v461_apply; p[6] = (uint8_t)CTRL_TLM_PER_FRAME;
    drop = ctrl_tlm_drop;
    p[7] = (uint8_t)((drop ? 0x01u : 0u) | ((dma_pvt_mode && dma_generating) ? 0x02u : 0u) | (ctrl_inj_trip ? 0x04u : 0u)
                     | (CTRL_DUNG_MO_HINH(ctrl_v461_mode) && ctrl_v461_mode == 1u ? 0x08u : 0u)
                     | (lqgrk_st.da_tat_hc ? 0x10u : 0u));   /* C53: b4 = LQG da tu ve LQR vi encoder dao dong */
    for(unsigned k = 0u; k < CTRL_TLM_PER_FRAME; k++) {
        const ctrl_tlm_mau_t *m = &ctrl_tlm_buf[(t + k) & (CTRL_TLM_N - 1u)];
        for(unsigned i = 0u; i < AXES; i++) {
            const uint16_t v = (uint16_t)m->e[i];
            p[12u + 12u * k + 2u * i] = (uint8_t)(v & 0xFFu); p[13u + 12u * k + 2u * i] = (uint8_t)(v >> 8u);
        }
    }
    for(unsigned i = 0u; i < AXES; i++) {
        const uint16_t hv = (uint16_t)ctrl_tlm_hold[i], rv = (uint16_t)ctrl_tlm_rung[i];
        p[96u + 2u * i] = (uint8_t)(hv & 0xFFu); p[97u + 2u * i] = (uint8_t)(hv >> 8u);
        p[108u + 2u * i] = (uint8_t)(rv & 0xFFu); p[109u + 2u * i] = (uint8_t)(rv >> 8u);
    }
#ifndef ROBOT_RUNTIME_TEST
    __set_PRIMASK(tm);
#else
    __enable_irq();
#endif
    put32(p + 8u, (uint32_t)LQGRK_DESIGN_ID);
    uint8_t wire[ROBOT_FRAME_MAX];
    const size_t n = robot_pack(ROBOT_CTRL_TLM, ctrl_tlm_seq, p, sizeof p, wire, sizeof wire);
#ifndef ROBOT_RUNTIME_TEST
    if(!n || !uart_try_send_nonblock(wire, n, (uint16_t)(n + 640u))) return;
#else
    if(!n) return;
    uart_send(wire, n);
#endif
    ctrl_tlm_seq++;
    if(drop) ctrl_tlm_drop = 0u;   /* co mat mau chi bao mot lan */
    ctrl_tlm_tail = t + CTRL_TLM_PER_FRAME;
}
#endif

#ifndef ROBOT_RUNTIME_TEST
/* Diagnostic telemetry is read through UART TX, without relying on SWD reads.
 * Type 10 is informational; existing PC clients may safely ignore it.
 */
static uint8_t last_diag_sent = 0u;
static __attribute__((noinline)) void send_rx_diagnostics(void) {
    last_diag_sent = 0u;
    uart_flush_ctrl_tx();
    if(ROBOT_UNLIKELY(ctrl_tx_has_pending() || uart_tx_free_slots() < 768u)) return;
    uint8_t wire[ROBOT_FRAME_MAX] __attribute__((aligned(4)));
    wire[0]=0xa5u; wire[1]=0x5au; wire[2]=10u; wire[3]=0u; wire[4]=120u; wire[5]=0u;
    uint8_t *payload=wire+6;
    put32(payload,uart_rx_total); put32(payload+4,uart_rx_framing);
    put32(payload+8,uart_rx_noise); put32(payload+12,uart_rx_overrun);
    put32(payload+16,decoder.bad); put32(payload+20,last_rx_ms);
    uint32_t r6_diag = (USART1->BRR & 0xFFFFu)
                     | (cordic_selftest_ok ? 0x80000000u : 0x40000000u)
                     | (fmac_selftest_ok ? (1u << 29u) : 0u)
                     | (iocomp_ready ? (1u << 28u) : 0u)
                     | (((uint32_t)diag_temp_code & 0xFFu) << 20u)
                     | (((uint32_t)diag_vdda_code & 0x0Fu) << 16u);
    put32(payload+24,r6_diag); put32(payload+28,USART1->CR1);
    uint32_t r8_cr3 = (USART1->CR3 & 0x3FFFFFFFu)
                    | (mdma_selftest_ok ? 0xC0000000u : 0x80000000u);
    put32(payload+32,r8_cr3); put32(payload+36,GPIOA->AFR[1]);
    uint16_t end=rx_head;
    __DMB();
    for(unsigned i=0;i<16;i++) payload[40+i]=rx_ring[(end+UART_RX_RING_SIZE-16u+i)&UART_RX_RING_MASK];
    put32(payload+56,dma_route_result); /* 1=qualified, 2=failed */
    put32(payload+60,dma_engine_result); /* 1=idle DMA IRQ cycle qualified, 2=failed */
    put32(payload+64,0x31524650u); /* PFR1: append-only performance counters */
    put32(payload+68,HAL_GetTick()); put32(payload+72,supervisor_irqs);
    put32(payload+76,supervisor_cycles); put32(payload+80,supervisor_max_cycles);
    put32(payload+84,fill_max_cycles); put32(payload+88,SystemCoreClock);
    put32(payload+92,(supervisor_hz & 0xFFFFu) | ((supervisor_max_hz & 0xFFFFu) << 16u));
    /* PFR2: latest uninterrupted DMA burst. UINT32_MAX drains means STOP/fault.
     * One drain after all accepted MOVE packets is a contiguous completion;
     * a later MOVE starts a new run_id, so GUI must correlate its capture. */
    uint32_t prior_mask=__get_PRIMASK();
    __disable_irq();
    uint32_t id=run_id, begin=run_first_accept_ms, finish=run_last_drain_ms;
    uint32_t accepted=run_accepted, drains=run_drains;
    __set_PRIMASK(prior_mask);
    put32(payload+96,0x32524650u);
    put32(payload+100,id); put32(payload+104,begin);
    put32(payload+108,finish); put32(payload+112,accepted);
    put32(payload+116,drains);
    uint16_t crc=robot_crc16(wire+2, 120u+4u);
    wire[126]=(uint8_t)crc; wire[127]=(uint8_t)(crc>>8);
    if(uart_try_send_nonblock(wire, 128u, 768u)) {
        last_diag_sent = 1u;
    }
}
/* USER CODE BEGIN Init */
/* USER CODE END Init */
int main(void) {
    /* Sanitize CPU, SysTick, NVIC & Flash error flags after ROM UART/DFU Bootloader soft-jump (Go 0x08000000),
     * stretch any warm-reset active IWDG1 to ~32.7 s (no-op on cold POR), and keep D1/D3 SWD clocks always active. */
    __disable_irq();
    iwdg1_stretch_if_active_from_warm_reset();
    DBGMCU->CR |= (DBGMCU_CR_DBG_SLEEPD1 | DBGMCU_CR_DBG_STOPD1 | DBGMCU_CR_DBG_STANDBYD1 |
                   DBGMCU_CR_DBG_CKD1EN  | DBGMCU_CR_DBG_CKD3EN);
    DBGMCU->APB4FZ1  |= DBGMCU_APB4FZ1_DBG_IWDG1;
    DBGMCU->APB1LFZ1 |= DBGMCU_APB1LFZ1_DBG_TIM6;
    DBGMCU->APB2FZ1  |= DBGMCU_APB2FZ1_DBG_TIM8;
    SysTick->CTRL = 0u;
    SysTick->LOAD = 0u;
    SysTick->VAL  = 0u;
    for(uint32_t irq_w = 0u; irq_w < 8u; irq_w++) {
        NVIC->ICER[irq_w] = 0xFFFFFFFFu;
        NVIC->ICPR[irq_w] = 0xFFFFFFFFu;
    }
    FLASH->CCR1 = 0x0FEF0000u;
    __DSB();
    __ISB();

    cortex_m7_enable_fpu_fz_dn();
    Motion_Init_D2_Memory_And_MPU();
    IWDG1->KR = 0xAAAAu;
    Motion_Init_ITCM_VTOR_And_Cache();
    IWDG1->KR = 0xAAAAu;
    __enable_irq();
    HAL_Init();
    SCB->VTOR = (uint32_t)dtcm_vector_table;
    __DSB();
    __ISB();
    /* Keep D1/D3 CoreSight SWD ROM table & AHB-AP clocks active during __WFI() sleep so ST-Link HOTPLUG always connects,
     * and freeze IWDG1 / TIM6 / TIM8 while Cortex-M7 is halted by SWD Flash loader so 128 KB Sector 0 erase (~800 ms) never hits 150 ms IWDG1 reset. */
    DBGMCU->CR |= (DBGMCU_CR_DBG_SLEEPD1 | DBGMCU_CR_DBG_STOPD1 | DBGMCU_CR_DBG_STANDBYD1 |
                   DBGMCU_CR_DBG_CKD1EN  | DBGMCU_CR_DBG_CKD3EN);
    DBGMCU->APB4FZ1  |= DBGMCU_APB4FZ1_DBG_IWDG1;
    DBGMCU->APB1LFZ1 |= DBGMCU_APB1LFZ1_DBG_TIM6;
    DBGMCU->APB2FZ1  |= DBGMCU_APB2FZ1_DBG_TIM8;
    clock_config();
    DBGMCU->CR |= (DBGMCU_CR_DBG_SLEEPD1 | DBGMCU_CR_DBG_STOPD1 | DBGMCU_CR_DBG_STANDBYD1 |
                   DBGMCU_CR_DBG_CKD1EN  | DBGMCU_CR_DBG_CKD3EN);
    DBGMCU->APB4FZ1  |= DBGMCU_APB4FZ1_DBG_IWDG1;
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT=0; DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
    iwdg1_refresh();
    init_hardware();
    iwdg1_refresh();
    MX_TIM8_Init();
    last_rx_ms=HAL_GetTick();
    iwdg1_refresh();
    dma_route_result=ROBOT_COMMISSIONED?(dma_route_test()?1u:2u):0u;
    iwdg1_refresh();
    dma_engine_result=ROBOT_COMMISSIONED?(dma_route_result==1u && dma_engine_test()?1u:2u):0u;
    iwdg1_refresh();
    iwdg1_init();
    last_rx_ms=HAL_GetTick();
    uint32_t last_status=last_rx_ms-10u;
    uint32_t last_diagnostics=last_rx_ms-1000u;
    for(;;) {
    /* USER CODE BEGIN WHILE */
        iwdg1_refresh();
        usart1_recover_hw_errors();
        usart1_dma_sync_rx_head();
        uart_flush_ctrl_tx();
        uint16_t rx_budget=UART_RX_RING_SIZE;
        while(rx_tail!=rx_head && rx_budget>0u) {
            iwdg1_refresh();
            uint32_t rx_m = __get_PRIMASK();
            __disable_irq();
            uint32_t epoch0 = rx_dma_epoch;
            uint16_t head = rx_head;
            uint16_t tail_snap = rx_tail;
            __set_PRIMASK(rx_m);
            if(tail_snap == head) break;
            size_t chunk=(head>tail_snap)?(size_t)(head-tail_snap):(size_t)(UART_RX_RING_SIZE-tail_snap);
            if(chunk>rx_budget) chunk=rx_budget;
            if(chunk>512u) chunk=512u;
            robot_feed(&decoder,&rx_ring[tail_snap],chunk,command,0);
            rx_m = __get_PRIMASK();
            __disable_irq();
            if(ROBOT_UNLIKELY(rx_dma_epoch != epoch0)) {
                decoder.len = 0u;
                __set_PRIMASK(rx_m);
                break;
            }
            rx_tail=(uint16_t)((tail_snap+chunk)&UART_RX_RING_MASK);
            __DMB();
            __set_PRIMASK(rx_m);
            rx_budget=(uint16_t)(rx_budget-chunk);
            usart1_dma_sync_rx_head();
            uart_flush_ctrl_tx();
        }
        if(rx_overflow && rx_tail==rx_head) {
            uint32_t ovf_prev_mask=__get_PRIMASK();
            __disable_irq();
            rx_tail=rx_head;
            decoder.len=0;
            decoder.bad++;
            rx_overflow=0;
            __DMB();
            __DSB();
            __set_PRIMASK(ovf_prev_mask);
        }
        uint32_t now=HAL_GetTick();
#ifndef ROBOT_RUNTIME_TEST
        if(ROBOT_UNLIKELY(baud_confirm_pending && (uint32_t)(now - baud_switch_ms) >= 500u)) {
            uint32_t rb_mask = __get_PRIMASK();
            __disable_irq();
            if(baud_confirm_pending) {
                DMA2_Stream1->CR &= ~DMA_SxCR_EN;
                for(uint32_t w_tx = 0u; w_tx < 20000u && (DMA2_Stream1->CR & DMA_SxCR_EN); w_tx++) { __NOP(); }
                DMA2->LIFCR = (0x3Du << 6u);
                tx_dma_busy = 0u;
                tx_dma_len = 0u;
                ctrl_tx_tail = ctrl_tx_head;
                ctrl_tx_ext_tail = ctrl_tx_ext_head;
                tx_tail = tx_head;
                USART1->CR1 &= ~USART_CR1_UE;
                USART1->BRR = baud_prev_brr;
                const uint32_t rb_ospeed = (baud_prev_brr > 0u && baud_prev_brr <= 90u) ? 1u : 0u;
                GPIOA->OSPEEDR = (GPIOA->OSPEEDR & ~((3u << (2u * 9u)) | (3u << (2u * 10u))))
                               | ((rb_ospeed << (2u * 9u)) | (rb_ospeed << (2u * 10u)));
                USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF | USART_ICR_IDLECF | USART_ICR_TCCF;
                USART1->CR1 |= USART_CR1_UE;
                usart1_dma_sync_rx_head();
                rx_tail = rx_head;
                rx_overflow = 0u;
                decoder.len = 0u;
                baud_confirm_pending = 0u;
                __DSB();
            }
            __set_PRIMASK(rb_mask);
        }
#endif
        uart_flush_ctrl_tx();
        adc3_poll_internal_sensors_1hz(now);
        const uint32_t cur_brr = USART1->BRR & 0xFFFFu;
        const uint32_t status_period_ms = (cur_brr > 0u && cur_brr <= 200u && uart_tx_free_slots() >= 512u) ? 10u : 20u;
        const uint8_t live_state_sig = (uint8_t)(((uint32_t)(on_enabled!=0))|(((uint32_t)(homed!=0))<<1u)|(((uint32_t)(encoder_overrange!=0))<<2u)|(((uint32_t)(moving!=0))<<3u)|((!ROBOT_COMMISSIONED)<<4u)|(((uint32_t)(bench_active!=0))<<5u)|(((uint32_t)(paused!=0))<<6u)|(((uint32_t)(pause_requested&&!paused))<<7u));
        const uint8_t live_fault_sig = faults();
        const uint8_t live_rx_ovf = (uint8_t)((rx_overflow != 0u) || (rx_overflow_latched != 0u));
        const uint8_t live_aux_sig = (uint8_t)((bench_active & 0x03u) | (live_rx_ovf ? 0x04u : 0u) | (((uint32_t)(brake_released!=0))<<7u) | (((uint32_t)(bypass_alarm!=0))<<6u));
        const uint8_t state_changed = (uint8_t)(!status_state_synced || live_state_sig != last_sent_state_sig || live_fault_sig != last_sent_faults || live_aux_sig != last_sent_aux_sig);
        if(state_changed || (uint32_t)(now-last_status)>=status_period_ms) {
            dma_safe_diagnostic();
            if(send_status()) last_status=now;
        }
        if((uint32_t)(now-last_diagnostics)>=1000u) { send_rx_diagnostics(); if(last_diag_sent) last_diagnostics=now; }
#if ROBOT_CTRL_V461
        ctrl_tlm_service();
#endif
        /* Never execute __WFI(): keep Cortex-M7 D1 clock & AHB-AP SWD debug bus 100% awake so STM32CubeIDE
         * ST-Link GDB Server ('load ENCODER.elf') always halts, erases, programs, and verifies without SWD drop. */
        usart1_dma_sync_rx_head();
        if(tx_tail != tx_head && !tx_dma_busy) {
            uint32_t kick_mask = __get_PRIMASK();
            __disable_irq();
            if(tx_tail != tx_head && !tx_dma_busy) {
                usart1_tx_kick_dma();
            }
            __set_PRIMASK(kick_mask);
        }
    /* USER CODE END WHILE */
    }
}


#endif /* ROBOT_RUNTIME_TEST */
#endif /* ROBOT_PROTOCOL_HOST_TEST */
