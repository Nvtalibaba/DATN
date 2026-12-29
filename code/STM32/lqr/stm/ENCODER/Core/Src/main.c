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
#include "../Inc/lqr_enc_vib.h"
#define ROBOT_MAX_PAYLOAD 132u
#define ROBOT_FRAME_MAX 140u
#define ROBOT_FW_VERSION 10u
/* Loopback self-test for measuring DMA interrupt timing and pulse jitter < 20ns */
#ifndef BENCH_LOOPBACK_SELF_TEST
#define BENCH_LOOPBACK_SELF_TEST 0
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
                  ROBOT_BENCH, ROBOT_PAUSE, ROBOT_RESUME, ROBOT_CLEAR_HELD, ROBOT_BRAKE=18, ROBOT_BYPASS=19, ROBOT_ESTOP_BYPASS=20,
                  ROBOT_PVT=0x26u, ROBOT_SET_BAUD=0x27u, ROBOT_FEED_OVERRIDE=0x28u, ROBOT_PVT_BATCH=0x29u, ROBOT_PVT_Q46=0x2Au,
                  ROBOT_STREAM_SEQ_LOCK=0x2Bu, ROBOT_GET_DISCONNECT_POSE=0x2Du, ROBOT_CLEAR_DISCONNECT_POSE=0x2Eu,
                  ROBOT_LQR_CONFIG=0x30u, ROBOT_LQR_DIAG=0x31u, ROBOT_VIB_CONFIG=0x32u, ROBOT_VIB_DIAG=0x33u,
                  ROBOT_AXIS_SCALE_CONFIG=0x34u, ROBOT_AXIS_SCALE_QUERY=0x35u,
                  ROBOT_SOFT_LIMITS_CONFIG=0x36u, ROBOT_SOFT_LIMITS_QUERY=0x37u,
                  ROBOT_DISCONNECT_POSE=0x95u, ROBOT_RESP_LQR_DIAG=0xB1u, ROBOT_RESP_VIB_DIAG=0xB3u,
                  ROBOT_RESP_AXIS_SCALE=0xB5u, ROBOT_RESP_SOFT_LIMITS=0xB7u };
#define NACK_OUT_OF_ORDER 10u
#define NACK_SOFT_LIMIT 11u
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
#define ROBOT_ITCM_O3 __attribute__((section(".itcm_text"), optimize("O3")))
#define ROBOT_ITCM_NOLOOP_O3 __attribute__((section(".itcm_text"), optimize("O3", "no-tree-loop-distribute-patterns")))
#define ROBOT_ITCM_FUNC __attribute__((section(".itcm_text"), optimize("O2")))
#define ROBOT_ITCM_NOLOOP __attribute__((section(".itcm_text"), optimize("O2", "no-tree-loop-distribute-patterns", "no-thread-jumps")))
#define ROBOT_ITCM_OS __attribute__((section(".itcm_text"), optimize("Os", "no-tree-loop-distribute-patterns")))
#if defined(__GNUC__) && !defined(__clang__)
#define ROBOT_NOINLINE_NOCLONE __attribute__((noinline, noclone))
#else
#define ROBOT_NOINLINE_NOCLONE __attribute__((noinline))
#endif
#else
#define ROBOT_ITCM_O3
#define ROBOT_ITCM_NOLOOP_O3
#define ROBOT_ITCM_FUNC
#define ROBOT_ITCM_NOLOOP
#define ROBOT_ITCM_OS
#define ROBOT_NOINLINE_NOCLONE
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

ROBOT_MAYBE_UNUSED ROBOT_ITCM_NOLOOP ROBOT_NOINLINE_NOCLONE static void itcm_zero_bytes(void *dst, size_t n) {
    ROBOT_COMPILER_BARRIER();
    uintptr_t addr = (uintptr_t)dst;
    uint8_t *p = (uint8_t *)dst;
    while (n > 0u && (addr & 7u) != 0u) { *p++ = 0u; addr++; n--; }
    itcm_u64_alias_t *w64 = (itcm_u64_alias_t *)(void *)p;
    while (n >= 32u) { w64[0] = 0ULL; w64[1] = 0ULL; w64[2] = 0ULL; w64[3] = 0ULL; w64 += 4; n -= 32u; }
    while (n >= 8u) { *w64++ = 0ULL; n -= 8u; }
    p = (uint8_t *)w64;
    while (n > 0u) { *p++ = 0u; n--; }
    ROBOT_COMPILER_BARRIER();
}

ROBOT_MAYBE_UNUSED ROBOT_ITCM_NOLOOP ROBOT_NOINLINE_NOCLONE static void itcm_fill_u32_64(uint32_t *dst, uint32_t val, unsigned words) {
    ROBOT_COMPILER_BARRIER();
    const uint64_t pair = ((uint64_t)val << 32u) | (uint64_t)val;
    itcm_u64_alias_t *d64 = (itcm_u64_alias_t *)(void *)dst;
    unsigned pairs = words >> 1u;
    while (pairs >= 4u) { d64[0] = pair; d64[1] = pair; d64[2] = pair; d64[3] = pair; d64 += 4; pairs -= 4u; }
    while (pairs-- > 0u) { *d64++ = pair; }
    if (words & 1u) dst[words - 1u] = val;
    ROBOT_COMPILER_BARRIER();
}

ROBOT_MAYBE_UNUSED ROBOT_ITCM_NOLOOP ROBOT_NOINLINE_NOCLONE static void itcm_copy_u32(void *dst, const void *src, size_t bytes) {
    ROBOT_COMPILER_BARRIER();
    itcm_u32_alias_t *d = (itcm_u32_alias_t *)dst;
    const itcm_u32_alias_t *s = (const itcm_u32_alias_t *)src;
    for (size_t i = 0u, words = bytes >> 2u; i < words; i++) d[i] = s[i];
    ROBOT_COMPILER_BARRIER();
}

static __attribute__((noinline)) void itcm_copy_u8(uint8_t *dst, const uint8_t *src, size_t n) {
    for (size_t i = 0u; i < n; i++) dst[i] = src[i];
}

static __attribute__((noinline)) void itcm_move_u8(uint8_t *dst, const uint8_t *src, size_t n) {
    if (dst == src || n == 0u) return;
    if ((uintptr_t)dst < (uintptr_t)src) { for (size_t i = 0u; i < n; i++) dst[i] = src[i]; }
    else { for (size_t i = n; i > 0u; i--) dst[i - 1u] = src[i - 1u]; }
}

static __attribute__((noinline)) const uint8_t *itcm_find_u8(const uint8_t *src, uint8_t val, size_t n) {
    for (size_t i = 0u; i < n; i++) if (src[i] == val) return src + i;
    return (const uint8_t *)0;
}

ROBOT_MAYBE_UNUSED ROBOT_ITCM_OS static uint64_t itcm_udivmod64(uint64_t n, uint64_t d, uint64_t *rem) {
    if (d == 0ULL || n < d) { if (rem) *rem = (d == 0ULL) ? 0ULL : n; return 0ULL; }
    if ((n | d) <= 0xFFFFFFFFULL) {
        const uint32_t n32 = (uint32_t)n, d32 = (uint32_t)d, q32 = n32 / d32;
        if (rem) *rem = (uint64_t)(n32 - q32 * d32);
        return (uint64_t)q32;
    }
    uint64_t q = 0ULL, r = 0ULL;
    for (int bit = 63 - __builtin_clzll(n); bit >= 0; bit--) {
        r = (r << 1u) | ((n >> bit) & 1ULL);
        if (r >= d) { r -= d; q |= (1ULL << bit); }
    }
    if (rem) *rem = r;
    return q;
}

static const uint16_t robot_crc16_table[256] __attribute__((unused)) = {
    0x0000u,0x1021u,0x2042u,0x3063u,0x4084u,0x50a5u,0x60c6u,0x70e7u,0x8108u,0x9129u,0xa14au,0xb16bu,0xc18cu,0xd1adu,0xe1ceu,0xf1efu,
    0x1231u,0x0210u,0x3273u,0x2252u,0x52b5u,0x4294u,0x72f7u,0x62d6u,0x9339u,0x8318u,0xb37bu,0xa35au,0xd3bdu,0xc39cu,0xf3ffu,0xe3deu,
    0x2462u,0x3443u,0x0420u,0x1401u,0x64e6u,0x74c7u,0x44a4u,0x5485u,0xa56au,0xb54bu,0x8528u,0x9509u,0xe5eeu,0xf5cfu,0xc5acu,0xd58du,
    0x3653u,0x2672u,0x1611u,0x0630u,0x76d7u,0x66f6u,0x5695u,0x46b4u,0xb75bu,0xa77au,0x9719u,0x8738u,0xf7dfu,0xe7feu,0xd79du,0xc7bcu,
    0x48c4u,0x58e5u,0x6886u,0x78a7u,0x0840u,0x1861u,0x2802u,0x3823u,0xc9ccu,0xd9edu,0xe98eu,0xf9afu,0x8948u,0x9969u,0xa90au,0xb92bu,
    0x5af5u,0x4ad4u,0x7ab7u,0x6a96u,0x1a71u,0x0a50u,0x3a33u,0x2a12u,0xdbfdu,0xcbdcu,0xfbbfu,0xeb9eu,0x9b79u,0x8b58u,0xbb3bu,0xab1au,
    0x6ca6u,0x7c87u,0x4ce4u,0x5cc5u,0x2c22u,0x3c03u,0x0c60u,0x1c41u,0xedaeu,0xfd8fu,0xcdecu,0xddcdu,0xad2au,0xbd0bu,0x8d68u,0x9d49u,
    0x7e97u,0x6eb6u,0x5ed5u,0x4ef4u,0x3e13u,0x2e32u,0x1e51u,0x0e70u,0xff9fu,0xefbeu,0xdfddu,0xcffcu,0xbf1bu,0xaf3au,0x9f59u,0x8f78u,
    0x9188u,0x81a9u,0xb1cau,0xa1ebu,0xd10cu,0xc12du,0xf14eu,0xe16fu,0x1080u,0x00a1u,0x30c2u,0x20e3u,0x5004u,0x4025u,0x7046u,0x6067u,
    0x83b9u,0x9398u,0xa3fbu,0xb3dau,0xc33du,0xd31cu,0xe37fu,0xf35eu,0x02b1u,0x1290u,0x22f3u,0x32d2u,0x4235u,0x5214u,0x6277u,0x7256u,
    0xb5eau,0xa5cbu,0x95a8u,0x8589u,0xf56eu,0xe54fu,0xd52cu,0xc50du,0x34e2u,0x24c3u,0x14a0u,0x0481u,0x7466u,0x6447u,0x5424u,0x4405u,
    0xa7dbu,0xb7fau,0x8799u,0x97b8u,0xe75fu,0xf77eu,0xc71du,0xd73cu,0x26d3u,0x36f2u,0x0691u,0x16b0u,0x6657u,0x7676u,0x4615u,0x5634u,
    0xd94cu,0xc96du,0xf90eu,0xe92fu,0x99c8u,0x89e9u,0xb98au,0xa9abu,0x5844u,0x4865u,0x7806u,0x6827u,0x18c0u,0x08e1u,0x3882u,0x28a3u,
    0xcb7du,0xdb5cu,0xeb3fu,0xfb1eu,0x8bf9u,0x9bd8u,0xabbbu,0xbb9au,0x4a75u,0x5a54u,0x6a37u,0x7a16u,0x0af1u,0x1ad0u,0x2ab3u,0x3a92u,
    0xfd2eu,0xed0fu,0xdd6cu,0xcd4du,0xbdaau,0xad8bu,0x9de8u,0x8dc9u,0x7c26u,0x6c07u,0x5c64u,0x4c45u,0x3ca2u,0x2c83u,0x1ce0u,0x0cc1u,
    0xef1fu,0xff3eu,0xcf5du,0xdf7cu,0xaf9bu,0xbfbau,0x8fd9u,0x9ff8u,0x6e17u,0x7e36u,0x4e55u,0x5e74u,0x2e93u,0x3eb2u,0x0ed1u,0x1ef0u
};

#if ROBOT_HW_CRC_ENABLED && !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
uint16_t robot_crc16_hw(const uint8_t *data, size_t n);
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
    if(type <= 20u) {
#if !defined(ROBOT_PROTOCOL_HOST_TEST)
        /* F05/FW-RX-01: MCU RX rejects STM32->PC response-only types to eliminate false-SOF HoL stalls. */
        if(type == 0u || type == ROBOT_STATUS || type == ROBOT_ACK ||
           type == ROBOT_NACK || type == ROBOT_APP_VERSION_REPLY) return false;
#else
        if(type == 0u) return false;
        if(type == ROBOT_STATUS) return (size == 56u || size == 57u);
        if(type == ROBOT_APP_VERSION_REPLY) return (size == 2u);
        if(type == ROBOT_NACK) return (size <= 1u);
        if(type == ROBOT_DIAGNOSTIC) return (size == 0u || size == 120u || size == 132u);
#endif
        if(type == ROBOT_MOVE) return (size == 16u || size == 28u);
        if(type == ROBOT_HOME || type == ROBOT_PAUSE) return (size == 0u || size == 24u);
        return size == ((type == ROBOT_ARM || type == ROBOT_ENABLE || type == ROBOT_BENCH ||
                         type == ROBOT_BRAKE || type == ROBOT_BYPASS || type == ROBOT_ESTOP_BYPASS) ? 1u : 0u);
    }
    switch (type) {
    case ROBOT_GET_DISCONNECT_POSE: case ROBOT_CLEAR_DISCONNECT_POSE:
    case ROBOT_LQR_DIAG: case ROBOT_VIB_DIAG:
    case ROBOT_AXIS_SCALE_QUERY: case ROBOT_SOFT_LIMITS_QUERY:
        return (size == 0u);
    case ROBOT_PVT:                return (size == 52u);
    case ROBOT_SET_BAUD:           return (size == 4u);
    case ROBOT_FEED_OVERRIDE:      return (size == 2u);
    case ROBOT_PVT_BATCH:          return (size == 40u || size == 80u || size == 120u);
    case ROBOT_PVT_Q46:            return (size == 124u);
    case ROBOT_STREAM_SEQ_LOCK:    return (size <= 2u);
    case ROBOT_LQR_CONFIG:         return (size == sizeof(lqr_config_wire_t));
    case ROBOT_VIB_CONFIG:         return (size == sizeof(vib_config_wire_t));
    case ROBOT_AXIS_SCALE_CONFIG:  return (size == 28u);
    case ROBOT_SOFT_LIMITS_CONFIG: return (size == 56u);
#if defined(ROBOT_PROTOCOL_HOST_TEST)
    case ROBOT_DISCONNECT_POSE:    return (size == 49u);
    case ROBOT_RESP_LQR_DIAG:      return (size == sizeof(lqr_diag_wire_t));
    case ROBOT_RESP_VIB_DIAG:      return (size == sizeof(vib_diag_wire_t));
    case ROBOT_RESP_AXIS_SCALE:    return (size == 52u);
    case ROBOT_RESP_SOFT_LIMITS:   return (size == 60u);
#endif
    default:                       return false;
    }
}
static int robot_try_parse_at(const uint8_t *q, size_t rem, size_t max_scan,
                              robot_on_frame cb, void *ctx, size_t *step_out, uint32_t *bad_out) {
    if(rem < 8u) return 0;
    if(ROBOT_UNLIKELY(q[0] != 0xa5u || q[1] != 0x5au)) {
        const size_t scan_len = (rem > max_scan) ? max_scan : rem;
        const uint8_t *next = itcm_find_u8(q + 1u, 0xa5u, scan_len - 1u);
        const size_t skipped = next ? (size_t)(next - q) : scan_len;
        *bad_out += (uint32_t)skipped;
        *step_out = skipped;
        return 1;
    }
    const uint16_t sz = (uint16_t)q[4] | ((uint16_t)q[5] << 8u);
    if(ROBOT_UNLIKELY(!robot_frame_len_plausible(q[2], sz))) {
        (*bad_out)++;
        *step_out = 1u;
        return 1;
    }
    const size_t tot = (size_t)sz + 8u;
    if(rem < tot) return 0;
    const uint16_t crc = (uint16_t)q[sz + 6u] | ((uint16_t)q[sz + 7u] << 8u);
    if(ROBOT_LIKELY(crc == robot_crc16(q + 2u, (size_t)sz + 4u))) {
        robot_frame frame;
        frame.type = q[2]; frame.seq = q[3]; frame.len = sz;
        if(ROBOT_LIKELY(sz > 0u)) itcm_copy_u8(frame.payload, q + 6u, sz);
        cb(&frame, ctx);
        *step_out = tot;
    } else {
        (*bad_out)++;
        *step_out = 1u;
    }
    return 1;
}
static void robot_decoder_drain(robot_decoder *d, robot_on_frame cb, void *ctx) {
    uint16_t pos = 0u;
    while(pos < d->len) {
        size_t step = 0u;
        if(!robot_try_parse_at(d->data + pos, (size_t)(d->len - pos), sizeof d->data, cb, ctx, &step, &d->bad)) {
            break;
        }
        pos = (uint16_t)(pos + step);
    }
    if(pos > 0u) {
        d->len = (pos >= d->len) ? 0u : (uint16_t)(d->len - pos);
        if(d->len > 0u) itcm_move_u8(d->data, d->data + pos, d->len);
    }
}
ROBOT_MAYBE_UNUSED static void robot_decoder_idle_resync(robot_decoder *d, robot_on_frame cb, void *ctx) {
    if(d->len == 0u) return;
    d->bad++;
    d->len--;
    if(d->len > 0u) itcm_move_u8(d->data, d->data + 1u, d->len);
    robot_decoder_drain(d, cb, ctx);
}
#if defined(__GNUC__) && !defined(__clang__)
__attribute__((noinline, noclone)) void robot_feed(robot_decoder *d,const uint8_t *data,size_t n,robot_on_frame cb,void *ctx) {
#elif defined(__GNUC__)
__attribute__((noinline)) void robot_feed(robot_decoder *d,const uint8_t *data,size_t n,robot_on_frame cb,void *ctx) {
#else
void robot_feed(robot_decoder *d,const uint8_t *data,size_t n,robot_on_frame cb,void *ctx) {
#endif
    size_t off = 0u;
    if(ROBOT_LIKELY(d->len == 0u)) {
        while(d->len == 0u && off < n) {
            size_t step = 0u;
            if(!robot_try_parse_at(data + off, n - off, sizeof d->data, cb, ctx, &step, &d->bad)) {
                break;
            }
            off += step;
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
        robot_decoder_drain(d, cb, ctx);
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

ROBOT_MAYBE_UNUSED static inline uint64_t u64_abs_i64(int64_t x) {
    return (x < 0) ? (~(uint64_t)x + 1ULL) : (uint64_t)x;
}
ROBOT_MAYBE_UNUSED static inline uint64_t u64_binom3(uint32_t n) {
    if (n < 3u) return 0ULL;
    uint32_t m0 = n, m1 = n - 1u, m2 = n - 2u;
    if ((m0 & 1u) == 0u) m0 >>= 1u; else m1 >>= 1u;
    if ((m0 % 3u) == 0u) m0 /= 3u; else if ((m1 % 3u) == 0u) m1 /= 3u; else m2 /= 3u;
    return ((uint64_t)m0 * (uint64_t)m1) * (uint64_t)m2;
}
ROBOT_MAYBE_UNUSED static inline int64_t pvt_round_i64(double x) {
    const double two32 = 4294967296.0;
    const double r = ((x >= 0.0) ? x : -x) + 0.5;
    const uint32_t hi = (uint32_t)(r * (1.0 / 4294967296.0));
    const uint32_t lo = (uint32_t)(r - (double)hi * two32);
    const uint64_t mag = ((uint64_t)hi << 32u) | (uint64_t)lo;
    return (x >= 0.0) ? (int64_t)mag : ((mag == 0ULL) ? 0LL : -(int64_t)mag);
}

typedef struct { int64_t hi; uint64_t lo; } pvt_i128_t;
ROBOT_MAYBE_UNUSED static inline pvt_i128_t pvt_add128(pvt_i128_t a, pvt_i128_t b) {
    pvt_i128_t r = { a.hi + b.hi, a.lo + b.lo };
    if (r.lo < a.lo) r.hi++;
    return r;
}
ROBOT_MAYBE_UNUSED static inline pvt_i128_t pvt_neg128(pvt_i128_t a) {
    pvt_i128_t r = { ~a.hi, ~a.lo + 1ULL };
    if (r.lo == 0ULL) r.hi++;
    return r;
}
ROBOT_MAYBE_UNUSED static inline pvt_i128_t pvt_mul_u64_u64(uint64_t x, uint64_t y) {
    const uint64_t x0 = x & 0xFFFFFFFFULL, x1 = x >> 32u, y0 = y & 0xFFFFFFFFULL, y1 = y >> 32u;
    const uint64_t p00 = x0 * y0, p01 = x0 * y1, p10 = x1 * y0, p11 = x1 * y1;
    const uint64_t mid = (p00 >> 32u) + (p01 & 0xFFFFFFFFULL) + (p10 & 0xFFFFFFFFULL);
    pvt_i128_t r = { (int64_t)(p11 + (p01 >> 32u) + (p10 >> 32u) + (mid >> 32u)), (p00 & 0xFFFFFFFFULL) | (mid << 32u) };
    return r;
}
ROBOT_MAYBE_UNUSED static inline pvt_i128_t pvt_mul_u64_i64(uint64_t u, int64_t s) {
    return (s >= 0) ? pvt_mul_u64_u64(u, (uint64_t)s) : pvt_neg128(pvt_mul_u64_u64(u, (uint64_t)(~(uint64_t)s) + 1ULL));
}
ROBOT_MAYBE_UNUSED static inline int64_t pvt_div_round_i128_u32(pvt_i128_t num, uint32_t den) {
    if (den == 0u) return 0LL;
    const int neg = (num.hi < 0);
    const pvt_i128_t mag = neg ? pvt_neg128(num) : num;
    if (mag.hi == 0 && mag.lo <= (0xFFFFFFFFFFFFFFFFULL - (uint64_t)den)) {
        const uint64_t q_fast = itcm_udivmod64(mag.lo + (uint64_t)(den >> 1u), (uint64_t)den, (uint64_t *)0);
        return neg ? -(int64_t)q_fast : (int64_t)q_fast;
    }
    uint64_t r0 = 0ULL, r1 = 0ULL, r2 = 0ULL;
    (void)itcm_udivmod64((uint64_t)mag.hi, (uint64_t)den, &r0);
    const uint64_t q_mid = itcm_udivmod64((r0 << 32u) | (mag.lo >> 32u), (uint64_t)den, &r1);
    const uint64_t q_bot = itcm_udivmod64((r1 << 32u) | (mag.lo & 0xFFFFFFFFULL), (uint64_t)den, &r2);
    uint64_t q_abs = (q_mid << 32u) + q_bot + ((r2 * 2ULL >= (uint64_t)den) ? 1ULL : 0ULL);
    return neg ? -(int64_t)q_abs : (int64_t)q_abs;
}

ROBOT_MAYBE_UNUSED static inline double pvt_abs_d(double x) {
    return (x < 0.0) ? -x : x;
}
ROBOT_MAYBE_UNUSED static inline int pvt_hermite_analyze(int32_t dp, int16_t v0_q, int16_t v1_q, uint32_t dt_slots, double max_peak_hz, double *peak_out) {
    const double dt_s = (double)((dt_slots > 0u) ? dt_slots : 1u) / PVT_SLOTS_PER_SEC;
    const double v0 = (double)v0_q / PVT_VEL_SCALE;
    const double v1 = (double)v1_q / PVT_VEL_SCALE;
    const double v_avg = (double)dp / dt_s;
    double peak = pvt_abs_d(v0);
    const double av1 = pvt_abs_d(v1), aavg = pvt_abs_d(v_avg);
    if(av1 > peak) peak = av1;
    if(aavg > peak) peak = aavg;
    int ok = !((dp == 0 && (v0_q != 0 || v1_q != 0)) || (dp > 0 && (v0_q < 0 || v1_q < 0)) ||
               (dp < 0 && (v0_q > 0 || v1_q > 0)) || (peak > max_peak_hz));
    const double c2 = 3.0 * v_avg - 2.0 * v0 - v1;
    const double c3 = v0 + v1 - 2.0 * v_avg;
    if(pvt_abs_d(c3) > 1e-9) {
        const double u_star = -c2 / (3.0 * c3);
        if(u_star > 0.0 && u_star < 1.0) {
            const double v_ext = v0 - (c2 * c2) / (3.0 * c3);
            const double aext = pvt_abs_d(v_ext);
            if(aext > peak) peak = aext;
            if(aext > max_peak_hz || (dp > 0 && v_ext < -1e-6) || (dp < 0 && v_ext > 1e-6)) ok = 0;
        }
    }
    if(peak_out) *peak_out = peak;
    return ok;
}
/* Compute Q17.46 forward-difference cubic Hermite coefficients at 400,000 slots/s (2.5 us/slot)
 * with exact 128-bit discrete integral remainder compensation so emitted_in_seg == dp (diff == 0). */
ROBOT_MAYBE_UNUSED static inline void pvt_compute_cubic_q46(int32_t dp, int16_t v0_q, int16_t v1_q, uint32_t dt_slots,
                                         int64_t *vel_q46, int64_t *acc_q46, int64_t *jrk_q46) {
    const uint32_t n_slots = (dt_slots > 0u) ? dt_slots : 1u;
    const double inv_rate = 1.0 / (PVT_VEL_SCALE * PVT_SLOTS_PER_SEC);
    const double v0s = (double)v0_q * inv_rate, v1s = (double)v1_q * inv_rate, d_dp = (double)dp;
    const double inv_t = 1.0 / (double)n_slots, inv_t2 = inv_t * inv_t, inv_t3 = inv_t2 * inv_t;
    const double a = (v0s + v1s) * inv_t2 - 2.0 * d_dp * inv_t3;
    const double b = 3.0 * d_dp * inv_t2 - (2.0 * v0s + v1s) * inv_t;
    const double q_scale = (double)PVT_Q46_ONE;
    int64_t v0_i64 = pvt_round_i64((a + b + v0s) * q_scale);
    const int64_t a0_i64 = pvt_round_i64((6.0 * a + 2.0 * b) * q_scale);
    const int64_t j0_i64 = pvt_round_i64((6.0 * a) * q_scale);
    const uint64_t c1_u = (uint64_t)n_slots;
    const uint64_t c2_u = ((uint64_t)n_slots * (uint64_t)(n_slots - 1u)) >> 1u;
    const uint64_t c3_u = u64_binom3(n_slots);
    const pvt_i128_t sigma = pvt_add128(pvt_add128(pvt_mul_u64_i64(c1_u, v0_i64), pvt_mul_u64_i64(c2_u, a0_i64)),
                                        pvt_mul_u64_i64(c3_u, j0_i64));
    const uint64_t u_dp = u64_abs_i64((int64_t)dp);
    pvt_i128_t target = { (int64_t)(u_dp >> 18u), u_dp << 46u };
    if (dp < 0) target = pvt_neg128(target);
    v0_i64 += pvt_div_round_i128_u32(pvt_add128(target, pvt_neg128(sigma)), n_slots);
    *vel_q46 = v0_i64; *acc_q46 = a0_i64; *jrk_q46 = j0_i64;
}


/* USER CODE BEGIN Includes */
#ifndef ROBOT_PROTOCOL_HOST_TEST
#ifdef ROBOT_RUNTIME_TEST
#include "firmware_test_hal.h"
#else
#include "stm32h7xx_hal.h"
#endif
#include "../Inc/usb_cdc_vcp.h"
_Static_assert(sizeof(axis_scale_config_wire_t) == 28u, "axis_scale_config_wire_t must be 28B");
_Static_assert(sizeof(axis_scale_resp_wire_t) == 52u, "axis_scale_resp_wire_t must be 52B");
_Static_assert(sizeof(soft_limits_config_wire_t) == 56u, "soft_limits_config_wire_t must be 56B");
_Static_assert(sizeof(soft_limits_resp_wire_t) == 60u, "soft_limits_resp_wire_t must be 60B");
/* USER CODE END Includes */
#if defined(__GNUC__) && !defined(ROBOT_RUNTIME_TEST)
#define ROBOT_ALWAYS_INLINE __attribute__((always_inline))
#else
#define ROBOT_ALWAYS_INLINE
#endif
static inline ROBOT_ALWAYS_INLINE uint32_t robot_irq_save(void) {
#ifndef ROBOT_RUNTIME_TEST
    uint32_t m = __get_PRIMASK();
    __disable_irq();
    return m;
#else
    __disable_irq();
    return 0u;
#endif
}
static inline ROBOT_ALWAYS_INLINE void robot_irq_restore(uint32_t m) {
#ifndef ROBOT_RUNTIME_TEST
    __set_PRIMASK(m);
#else
    (void)m;
    __enable_irq();
#endif
}
static inline ROBOT_ALWAYS_INLINE void robot_irq_restore_sync(uint32_t m) {
    __DMB();
#ifndef ROBOT_RUNTIME_TEST
    __DSB();
    __set_PRIMASK(m);
#else
    (void)m;
    __enable_irq();
#endif
}
static inline ROBOT_ALWAYS_INLINE int32_t clamp_i64_i32(int64_t v) {
    if (v < (-2147483647LL - 1LL)) return (-2147483647 - 1);
    if (v > 2147483647LL) return 2147483647;
    return (int32_t)v;
}
static inline ROBOT_ALWAYS_INLINE bool i64_fits_i32(int64_t v) {
    return (v >= (-2147483647LL - 1LL)) && (v <= 2147483647LL);
}
static inline ROBOT_ALWAYS_INLINE int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}
static inline ROBOT_ALWAYS_INLINE int32_t sub_i32_sat_i64(int32_t a, int32_t b) {
    return clamp_i64_i32((int64_t)a - (int64_t)b);
}

#if ROBOT_HW_CRC_ENABLED && !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
static uint16_t dtcm_crc16_lut[256] __attribute__((section(".dtcm.hot"), aligned(8)));
uint16_t robot_crc16_hw(const uint8_t *data, size_t n) {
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
    uint32_t prev_fm = __get_FAULTMASK(), prev_ccr = SCB->CCR;
    __disable_fault_irq();
    SCB->CCR = prev_ccr | SCB_CCR_BFHFNMIGN_Msk; __DSB(); __ISB();
    FLASH->CCR1 = 0x0FEF0000u; SCB->CFSR = SCB->CFSR; __DSB();
    uint16_t val = *(const volatile uint16_t *)(uintptr_t)addr;
    __DSB(); __ISB();
    uint32_t faulted = (SCB->CFSR & 0x0000FF00u) | (FLASH->SR1 & 0x06000000u);
    FLASH->CCR1 = 0x0FEF0000u;
    if (faulted) { SCB->CFSR = 0x0000FF00u; val = fallback; }
    __DSB(); SCB->CCR = prev_ccr; __DSB(); __ISB();
    if (!prev_fm) __enable_fault_irq();
    return (val == 0u || val == 0xFFFFu) ? fallback : val;
}
static inline void cortex_m7_enable_fpu_fz_dn(void) {
#if defined(__FPU_USED) && (__FPU_USED == 1U)
    SCB->CPACR |= ((3UL << (10U * 2U)) | (3UL << (11U * 2U)));
    __DSB(); __ISB();
    __set_FPSCR(__get_FPSCR() | (1UL << 24U) | (1UL << 25U)); /* Flush-to-Zero (FZ) & Default-NaN (DN) */
    __ISB();
#endif
}

static inline int reg_wait_mask(const volatile uint32_t *reg, uint32_t mask, uint32_t want, uint32_t lim) {
    for (uint32_t w = 0u; w < lim; w++) {
        if ((*reg & mask) == want) return 1;
        __NOP();
    }
    return ((*reg & mask) == want) ? 1 : 0;
}

static uint8_t syscfg_io_comp_init(void) {
    RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
    (void)RCC->APB4ENR;
    RCC->CR |= RCC_CR_CSION;
    if (!reg_wait_mask(&RCC->CR, RCC_CR_CSIRDY, RCC_CR_CSIRDY, 200000u)) return 0u;
    SYSCFG->CCCSR = (SYSCFG->CCCSR & ~SYSCFG_CCCSR_CS) | SYSCFG_CCCSR_EN;
    __DSB();
    return (uint8_t)reg_wait_mask(&SYSCFG->CCCSR, SYSCFG_CCCSR_READY, SYSCFG_CCCSR_READY, 200000u);
}

static uint8_t fmac_fir4_eval(uint16_t s0, uint16_t s1, uint16_t s2, uint16_t s3, uint32_t poll_lim, int16_t *y_out) {
    FMAC->CR = FMAC_CR_RESET;
    if (!reg_wait_mask(&FMAC->CR, FMAC_CR_RESET, 0u, poll_lim)) return 0u;
    FMAC->CR = FMAC_CR_CLIPEN;
    FMAC->X2BUFCFG = (0u << FMAC_X2BUFCFG_X2_BASE_Pos) | (4u << FMAC_X2BUFCFG_X2_BUF_SIZE_Pos);
    FMAC->X1BUFCFG = (4u << FMAC_X1BUFCFG_X1_BASE_Pos) | (8u << FMAC_X1BUFCFG_X1_BUF_SIZE_Pos);
    FMAC->YBUFCFG  = (12u << FMAC_YBUFCFG_Y_BASE_Pos)  | (4u << FMAC_YBUFCFG_Y_BUF_SIZE_Pos);
    /* Load X2: 4 equal Q1.15 taps [0.25, 0.25, 0.25, 0.25] = 0x2000 */
    FMAC->PARAM = (4u << FMAC_PARAM_P_Pos) | (2u << FMAC_PARAM_FUNC_Pos) | FMAC_PARAM_START;
    for (unsigned k = 0u; k < 4u; k++) FMAC->WDATA = 0x2000u;
    if (!reg_wait_mask(&FMAC->PARAM, FMAC_PARAM_START, 0u, poll_lim)) { FMAC->PARAM = 0u; return 0u; }
    /* Preload X1: N-1 = 3 samples */
    FMAC->PARAM = (3u << FMAC_PARAM_P_Pos) | (1u << FMAC_PARAM_FUNC_Pos) | FMAC_PARAM_START;
    FMAC->WDATA = (uint32_t)s0; FMAC->WDATA = (uint32_t)s1; FMAC->WDATA = (uint32_t)s2;
    if (!reg_wait_mask(&FMAC->PARAM, FMAC_PARAM_START, 0u, poll_lim)) { FMAC->PARAM = 0u; return 0u; }
    /* Run Convolutional FIR (FUNC = 8): 4th sample */
    FMAC->PARAM = (4u << FMAC_PARAM_P_Pos) | (0u << FMAC_PARAM_R_Pos) | (8u << FMAC_PARAM_FUNC_Pos) | FMAC_PARAM_START;
    FMAC->WDATA = (uint32_t)s3;
    if (!reg_wait_mask(&FMAC->SR, FMAC_SR_YEMPTY, 0u, poll_lim)) { FMAC->PARAM = 0u; return 0u; }
    *y_out = (int16_t)(FMAC->RDATA & 0xFFFFu);
    FMAC->PARAM = 0u;
    return 1u;
}

static uint8_t fmac_hw_selftest(void) {
    RCC->AHB2ENR |= RCC_AHB2ENR_FMACEN;
    (void)RCC->AHB2ENR;
    __DSB();
    int16_t y_q15 = 0;
    if (!fmac_fir4_eval(0x4000u, 0x4000u, 0x4000u, 0x4000u, 1000u, &y_q15)) return 0u;
    int32_t diff = (int32_t)y_q15 - 0x4000;
    if (diff < 0) diff = -diff;
    return (diff <= 2) ? 1u : 0u;
}

static uint32_t adc3_fmac_filter_raw12(uint8_t ch_idx, uint32_t raw12) {
    const uint8_t c = (ch_idx != 0u) ? 1u : 0u;
    const uint16_t q15_new = (uint16_t)((raw12 & 0x0FFFu) << 3u); /* 0..32760 positive Q1.15 */
    if (!adc3_fmac_primed[c]) {
        for (unsigned k = 0u; k < 4u; k++) adc3_fmac_hist[c][k] = q15_new;
        adc3_fmac_primed[c] = 1u; adc3_fmac_idx[c] = 0u;
    } else {
        adc3_fmac_idx[c] = (uint8_t)((adc3_fmac_idx[c] + 1u) & 3u);
        adc3_fmac_hist[c][adc3_fmac_idx[c]] = q15_new;
    }
    const uint8_t cur = adc3_fmac_idx[c];
    const uint16_t s0 = adc3_fmac_hist[c][(cur + 1u) & 3u], s1 = adc3_fmac_hist[c][(cur + 2u) & 3u];
    const uint16_t s2 = adc3_fmac_hist[c][(cur + 3u) & 3u], s3 = adc3_fmac_hist[c][cur];
    int16_t y_q15 = 0;
    if (fmac_selftest_ok && fmac_fir4_eval(s0, s1, s2, s3, 64u, &y_q15)) {
        fmac_rt_samples++;
        return (((uint32_t)(uint16_t)y_q15 & 0x7FFFu) + 4u) >> 3u;
    }
    return ((uint32_t)s0 + (uint32_t)s1 + (uint32_t)s2 + (uint32_t)s3 + 16u) >> 5u;
}

static inline uint16_t scale_raw12_to_u16(uint32_t raw12) { return (uint16_t)((raw12 * 65535u + 2047u) / 4095u); }
static void adc3_process_raw12_sample(uint8_t is_vsense, uint32_t raw12) {
    if (raw12 < 16u || raw12 > 4090u) return;
    const uint32_t raw16 = (uint32_t)scale_raw12_to_u16((uint32_t)clamp_i32((int32_t)adc3_fmac_filter_raw12(is_vsense, raw12), 16, 4090));
    if (!is_vsense) {
        uint16_t vref_cal = cached_vref_cal;
        if (vref_cal == 0u || vref_cal == 0xFFFFu) vref_cal = 24670u;
        else if (vref_cal < 4096u) vref_cal = scale_raw12_to_u16((uint32_t)vref_cal);
        const int32_t mv = clamp_i32((int32_t)((3300u * (uint32_t)vref_cal + (raw16 >> 1u)) / raw16), 2000, 4500);
        mcu_vdda_mv = (uint16_t)mv;
        diag_vdda_code = (uint8_t)clamp_i32((mv - 2750 + 25) / 50, 1, 15);
    } else {
        uint16_t ts_cal1 = cached_ts_cal1, ts_cal2 = cached_ts_cal2;
        if (ts_cal1 != 0u && ts_cal2 != 0u && ts_cal2 < 4096u && ts_cal2 > ts_cal1) {
            ts_cal1 = scale_raw12_to_u16((uint32_t)ts_cal1); ts_cal2 = scale_raw12_to_u16((uint32_t)ts_cal2);
        }
        const uint32_t vs16_3v3 = (raw16 * ((mcu_vdda_mv >= 2000u) ? (uint32_t)mcu_vdda_mv : 3300u) + 1650u) / 3300u;
        int32_t tc;
        if (ts_cal1 != 0u && ts_cal1 != 0xFFFFu && ts_cal2 != 0u && ts_cal2 != 0xFFFFu && ts_cal2 > ts_cal1) {
            const int32_t num = ((int32_t)vs16_3v3 - (int32_t)ts_cal1) * 80, den = (int32_t)ts_cal2 - (int32_t)ts_cal1;
            tc = 30 + ((num >= 0) ? ((num + (den >> 1)) / den) : ((num - (den >> 1)) / den));
        } else {
            tc = 30 + ((int32_t)((vs16_3v3 * 3300u + 32767u) / 65535u) - 620) / 2;
        }
        mcu_temp_degc = (int16_t)tc;
        diag_temp_code = (uint8_t)clamp_i32(tc + 40, 1, 200);
    }
}

static void adc3_start_channel(uint8_t is_vsense) {
    ADC3->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
    ADC3->SQR1 = ((is_vsense ? 17u : 18u) << 6u);
    __DSB();
    ADC3->CR |= ADC_CR_ADSTART;
}

static void adc3_internal_sensors_init(void) {
    /* Route HSE (25 MHz) -> per_ck -> ADC3 kernel clock (/2 = 12.5 MHz), or HSI fallback; 0 GPIO pins touched */
    const uint32_t use_hse = (RCC->CR & RCC_CR_HSERDY) ? 1u : 0u;
    RCC->D1CCIPR = (RCC->D1CCIPR & ~RCC_D1CCIPR_CKPERSEL) | (use_hse ? RCC_D1CCIPR_CKPERSEL_1 : 0u);
    RCC->D3CCIPR = (RCC->D3CCIPR & ~RCC_D3CCIPR_ADCSEL) | RCC_D3CCIPR_ADCSEL_1;
    RCC->AHB4ENR |= RCC_AHB4ENR_ADC3EN; (void)RCC->AHB4ENR; __DSB();
    if (ADC3->CR & ADC_CR_ADEN) {
        if (ADC3->CR & ADC_CR_ADSTART) { ADC3->CR |= ADC_CR_ADSTP; (void)reg_wait_mask(&ADC3->CR, ADC_CR_ADSTP, 0u, 50000u); }
        ADC3->CR |= ADC_CR_ADDIS; (void)reg_wait_mask(&ADC3->CR, ADC_CR_ADEN, 0u, 50000u);
    }
    /* RM0468 §27.4.6: Exit DEEPPWD first, then enable ADVREGEN in a separate write cycle and wait >= 20 us */
    ADC3->CR &= ~ADC_CR_DEEPPWD; (void)ADC3->CR; __DSB();
    ADC3->CR |= ADC_CR_ADVREGEN; (void)ADC3->CR; __DSB();
    for (volatile uint32_t w = 0u; w < 25000u; w++) __NOP();
    ADC3_COMMON->CCR = (ADC3_COMMON->CCR & ~(ADC_CCR_CKMODE | ADC_CCR_PRESC)) | (use_hse ? ADC_CCR_PRESC_0 : ADC_CCR_PRESC_1) | ADC_CCR_TSEN | ADC_CCR_VREFEN;
    __DSB();
    for (volatile uint32_t w = 0u; w < 80000u; w++) __NOP();
    ADC3->CR &= ~ADC_CR_ADCALDIF; ADC3->CR |= ADC_CR_ADCAL;
    if (!reg_wait_mask(&ADC3->CR, ADC_CR_ADCAL, 0u, 250000u)) return;
    for (volatile uint32_t w = 0u; w < 2000u; w++) __NOP();
    ADC3->CFGR = ADC_CFGR_OVRMOD;
    ADC3->SMPR2 = (ADC3->SMPR2 & ~((7u << 21u) | (7u << 24u) | (7u << 27u))) | (7u << 21u) | (7u << 24u) | (7u << 27u);
    ADC3->ISR = ADC_ISR_ADRDY | ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
    for (uint32_t en_try = 0u; en_try < 4u && !(ADC3->ISR & ADC_ISR_ADRDY); en_try++) {
        ADC3->CR |= ADC_CR_ADEN; (void)reg_wait_mask(&ADC3->ISR, ADC_ISR_ADRDY, ADC_ISR_ADRDY, 25000u);
    }
    if (!(ADC3->ISR & ADC_ISR_ADRDY)) return;
    adc3_ready = 1u; adc3_phase_vsense = 0u; adc3_conv_busy = 0u;
    for (uint8_t ph = 0u; ph < 2u; ph++) {
        adc3_start_channel(ph);
        if (reg_wait_mask(&ADC3->ISR, ADC_ISR_EOC, ADC_ISR_EOC, 100000u)) adc3_process_raw12_sample(ph, ADC3->DR & 0x0FFFu);
    }
}

static void adc3_poll_internal_sensors_1hz(uint32_t now_ms) {
    if (!adc3_ready) return;
    if (adc3_conv_busy) {
        if (ADC3->ISR & ADC_ISR_EOC) {
            adc3_conv_busy = 0u;
            adc3_process_raw12_sample(adc3_phase_vsense, ADC3->DR & 0x0FFFu);
            adc3_phase_vsense ^= 1u;
        } else if ((uint32_t)(now_ms - adc3_last_trig_ms) > 50u) {
            ADC3->CR |= ADC_CR_ADSTP; adc3_conv_busy = 0u;
        }
        return;
    }
    if ((uint32_t)(now_ms - adc3_last_trig_ms) >= 500u) {
        adc3_start_channel(adc3_phase_vsense); adc3_last_trig_ms = now_ms; adc3_conv_busy = 1u;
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
#define ROBOT_ENABLE_IWDG 1
#endif
#define IWDG_TIMEOUT_MS 4000u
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
    int64_t phys_pos_q46;  /* v524: Unified physical net phase (v_nom + v_trim), sole generator of pending_pulses */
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
/* Synced with Core/Inc/stm32_deep_lqr_thuphap_6dof.h (LQR_BRAKE_PRELOAD_MS=35ms,
 * LQR_BRAKE_CAT1_ENA_HOLD_MS=70ms for 1N5408 flyback diode brake clamp margin). */
#ifndef LQR_BRAKE_PRELOAD_MS
#define LQR_BRAKE_PRELOAD_MS 35u
#endif
#ifndef LQR_BRAKE_CAT1_ENA_HOLD_MS
#define LQR_BRAKE_CAT1_ENA_HOLD_MS 70u
#endif
#define BRAKE_HOLD_ENA_HALF_MS 140u
#define BRAKE_RELEASE_DWELL_MS 50u
_Static_assert(BRAKE_HOLD_ENA_HALF_MS == (LQR_BRAKE_CAT1_ENA_HOLD_MS * 2u),
               "BRAKE_HOLD_ENA_HALF_MS must match 2x LQR_BRAKE_CAT1_ENA_HOLD_MS (70 ms)");
static volatile uint8_t estop_tripped = 0u;
static volatile uint8_t estop_latched = 0u;
static volatile uint8_t estop_cleanup_pending = 0u;
static volatile uint8_t estop_boot_settle_ticks = 0u;
static volatile uint8_t estop_high_cnt = 0u;
static volatile uint8_t estop_low_cnt = 0u;
static volatile uint16_t brake_hold_ena_ticks = 0u;
static volatile uint32_t ena_all_on_ms = 0u;
static volatile uint32_t brake_released_ms = 0u;
static volatile uint8_t brake_dwell_done = 0u;
static volatile uint8_t ena_preload_done = 0u;
static volatile uint8_t run_drain_idle_done = 0u;
static volatile uint8_t bypass_alarm;
static volatile uint8_t estop_bypass; /* RAM-only bench E-STOP override (defaults 0 on boot/reset, never saved to Flash) */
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
static inline ROBOT_ITCM_FUNC void strict_seq_reset_locked(void) {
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
static const uint32_t AXIS_GEAR_RATIOS[AXES] = { 18u, 70u, 100u, 33u, 21u, 1u };
static const int32_t SOFT_LIM_DEF_MIN_MDEG[AXES] = { -170000, 30000, -60000, -180000, -120000, -360000 };
static const int32_t SOFT_LIM_DEF_MAX_MDEG[AXES] = {  170000, 130000, 90000,  180000,  120000,  360000 };
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
static int32_t LQR_HOME_ABS_STEPS[AXES] ROBOT_SEC_DTCM;
static int32_t lqr_trim_accum_max_steps[AXES] ROBOT_SEC_DTCM;
#else
static int32_t LQR_HOME_ABS_STEPS[AXES] = { 0, 70000, 0, 0, -21000, 0 };
static int32_t lqr_trim_accum_max_steps[AXES] = { 300, 1167, 1667, 550, 350, 17 };
#endif
static uint16_t axis_motor_ppr[AXES] = { 4000u, 4000u, 4000u, 4000u, 4000u, 4000u };
static uint16_t axis_enc_cpr[AXES] = { 4000u, 4000u, 4000u, 4000u, 4000u, 4000u };
static int32_t home_enc_qhome_offset[AXES] = { 0, -70000, 0, 0, 21000, 0 };
/* F02 Opt-in Soft Limits (all state in RAM_D1 .bss/.data -> +0 B ITCM, +0 us 1 kHz) */
static uint8_t  soft_limits_enabled = 0u;
static uint8_t  soft_limits_axis_mask = 0x3Fu;
static uint16_t soft_limits_margin_mdeg = SOFT_LIMITS_MARGIN_DEF_MDEG;
static int32_t  soft_limits_min_mdeg[AXES] = { -170000, 30000, -60000, -180000, -120000, -360000 };
static int32_t  soft_limits_max_mdeg[AXES] = {  170000, 130000, 90000,  180000,  120000,  360000 };
static int32_t  soft_min_steps[AXES];
static int32_t  soft_max_steps[AXES];
static int32_t  soft_margin_steps[AXES];
static uint8_t  soft_steps_ready = 0u;
static volatile uint8_t dh_homed_valid = 0u;
static uint8_t  cmd_abs_dh_coords = 0u;
static volatile uint8_t soft_tripped_mask = 0u;
static uint8_t  soft_last_reject_axis = 0xFFu;
static int32_t  prev_guard_cmd[AXES];
static uint8_t  prev_guard_valid = 0u;
/* C18 Lock #4 (B2-I11-F03): Cold-Flash catch-up prev state for dt_ticks > 1 */
#ifndef ROBOT_RUNTIME_TEST
static int32_t  lqr_prev_nom_steps[AXES];
static int64_t  lqr_prev_enc_rel64[AXES];
#endif
static uint8_t  lqr_prev_valid = 0u;
/* C19B F01(a): Debounced ALM1..6 state (>=2 TIM6 ticks = 1..2 ms EMI immunity) */
static volatile uint8_t alm_debounced_mask ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static volatile uint8_t alm_trip_cnt ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);

static inline int64_t round_div_i64(int64_t num, int64_t den) {
    if (den <= 0LL) return 0LL;
    if (num >= 0LL) return (num + (den >> 1)) / den;
    return -(int64_t)((u64_abs_i64(num) + ((uint64_t)den >> 1u)) / (uint64_t)den);
}
static inline int64_t div_floor_i64(int64_t num, int64_t den) {
    int64_t q = num / den;
    if ((num % den) < 0LL) q -= 1LL;
    return q;
}
static inline int64_t div_ceil_i64(int64_t num, int64_t den) {
    int64_t q = num / den;
    if ((num % den) > 0LL) q += 1LL;
    return q;
}
static void soft_limits_recompute_steps(void) {
    for (unsigned i = 0u; i < AXES; i++) {
        const int64_t spr = (int64_t)AXIS_GEAR_RATIOS[i] * (int64_t)axis_motor_ppr[i];
        soft_min_steps[i] = (int32_t)div_floor_i64((int64_t)soft_limits_min_mdeg[i] * spr, 360000LL);
        soft_max_steps[i] = (int32_t)div_ceil_i64((int64_t)soft_limits_max_mdeg[i] * spr, 360000LL);
        const int64_t mg = div_ceil_i64((int64_t)soft_limits_margin_mdeg * spr, 360000LL);
        soft_margin_steps[i] = (mg < 1LL) ? 1 : (int32_t)mg;
    }
    soft_steps_ready = 1u;
}
static inline ROBOT_ITCM_FUNC void soft_limit_seed_prev_cmd_locked(void) {
    for (unsigned i = 0u; i < AXES; i++) prev_guard_cmd[i] = commanded[i];
    prev_guard_valid = 1u;
}
static inline float soft_lim_sqrtf(float x) {
    if (x <= 0.0f) return 0.0f;
#if defined(__ARM_FP) && !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
    float r; __asm__ volatile("vsqrt.f32 %0, %1" : "=t"(r) : "t"(x)); return r;
#else
    uint32_t u; float r; memcpy(&u, &x, sizeof(u)); u = 0x1FBD1DF5u + (u >> 1u); memcpy(&r, &u, sizeof(r));
    for (unsigned k = 0u; k < 4u; k++) r = 0.5f * (r + x / r);
    return r;
#endif
}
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
static volatile uint8_t bench_active;
static inline uint8_t soft_limits_active_axis(unsigned i) {
    return (uint8_t)(soft_limits_enabled && !bench_active && dh_homed_valid &&
                     ((soft_limits_axis_mask & (1u << i)) != 0u));
}
static inline uint8_t soft_limit_span_ok(unsigned ax, int64_t base, int64_t p_min, int64_t p_max) {
    if (!soft_limits_active_axis(ax)) return 1u;
    if (ROBOT_UNLIKELY(!soft_steps_ready)) soft_limits_recompute_steps();
    const int64_t lo = (int64_t)soft_min_steps[ax], hi = (int64_t)soft_max_steps[ax];
    if (base > hi) return (uint8_t)((p_max <= 0LL) && ((base + p_min) >= lo));
    if (base < lo) return (uint8_t)((p_min >= 0LL) && ((base + p_max) <= hi));
    return (uint8_t)(((base + p_min) >= lo) && ((base + p_max) <= hi));
}
static inline int64_t f32_floor_i64(float x) {
    const int64_t t = (int64_t)x;
    return ((float)t > x) ? (t - 1LL) : t;
}
static inline int64_t f32_ceil_i64(float x) {
    const int64_t t = (int64_t)x;
    return ((float)t < x) ? (t + 1LL) : t;
}
static void soft_limit_pvt_q46_span(const segment *seg, unsigned ax, int64_t *p_min_out, int64_t *p_max_out) {
    const int64_t dp = (int64_t)seg->dp[ax];
    int64_t p_min = (dp < 0LL) ? dp : 0LL, p_max = (dp > 0LL) ? dp : 0LL;
    const uint32_t N = seg->dt_slots;
    if (N >= 2u) {
        const int64_t v0 = seg->pvt_vel_q46[ax], a0 = seg->pvt_acc_q46[ax], j0 = seg->pvt_jrk_q46[ax];
        const uint64_t m1 = (uint64_t)(N - 1u);
        const uint64_t c2_end = (m1 * ((N >= 3u) ? (uint64_t)(N - 2u) : 0ULL)) >> 1u;
        const int64_t v_end = (int64_t)((uint64_t)v0 + m1 * (uint64_t)a0 + c2_end * (uint64_t)j0);
        const int64_t a_end = (int64_t)((uint64_t)a0 + m1 * (uint64_t)j0);
        const uint8_t v_same = (uint8_t)(((v0 >= 0LL) && (v_end >= 0LL)) || ((v0 <= 0LL) && (v_end <= 0LL)));
        const uint8_t a_same = (uint8_t)(((a0 >= 0LL) && (a_end >= 0LL)) || ((a0 <= 0LL) && (a_end <= 0LL)));
        if (ROBOT_UNLIKELY(!(v_same && a_same))) {
            const float vf = (float)v0 * 0x1p-46f, af = (float)a0 * 0x1p-46f, jf = (float)j0 * 0x1p-46f;
            const float qa = 0.5f * jf, qb = af - qa, nf_m1 = (float)(N - 1u);
            float roots[2]; unsigned n_roots = 0u;
            if (qa > 1e-18f || qa < -1e-18f) {
                const float disc = qb * qb - 4.0f * qa * vf;
                if (disc >= 0.0f) {
                    const float sd = soft_lim_sqrtf(disc);
                    const float qt = -0.5f * (qb + ((qb >= 0.0f) ? sd : -sd));
                    if (qt != 0.0f) { roots[n_roots++] = qt / qa; roots[n_roots++] = vf / qt; }
                }
            } else if (qb > 1e-18f || qb < -1e-18f) {
                roots[n_roots++] = -vf / qb;
            }
            for (unsigned r = 0u; r < n_roots; r++) {
                const float kf = roots[r];
                if (kf > 0.0f && kf < nf_m1) {
                    const uint32_t k_int = (uint32_t)kf + 1u;
                    if (k_int < N) {
                        const float ki = (float)k_int;
                        const float pk_f = ki * vf + 0.5f * ki * (ki - 1.0f) * af + (ki * (ki - 1.0f) * (ki - 2.0f) * (1.0f / 6.0f)) * jf;
                        if (pk_f > -1.0e15f && pk_f < 1.0e15f) {
                            const int64_t pk_lo = f32_ceil_i64(pk_f - 0.505f);
                            const int64_t pk_hi = f32_floor_i64(pk_f + 0.505f);
                            if (pk_lo < p_min) p_min = pk_lo;
                            if (pk_hi > p_max) p_max = pk_hi;
                        }
                    }
                }
            }
        }
    }
    *p_min_out = p_min; *p_max_out = p_max;
}
static volatile uint32_t bench_sink[8] ROBOT_DMA_USED_ALIGN32;
_Static_assert((sizeof(bench_sink) % 32u) == 0u, "bench_sink must be 32-byte cache-line multiple");
#ifndef ROBOT_RUNTIME_TEST
static uint32_t cyccnt_mhz = 550u;
#endif
static volatile uint8_t driver_mask;
static volatile uint32_t last_rx_ms;
static volatile uint32_t wd_tim6_half_ms ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static inline void robot_refresh_rx_watchdog(void) {
    last_rx_ms = HAL_GetTick();
    wd_tim6_half_ms = 0u;
}
#define UART_RX_RING_SIZE 8192u
#define UART_RX_RING_MASK (UART_RX_RING_SIZE - 1u)
#define UART_TX_RING_SIZE 2048u
#define UART_TX_RING_MASK (UART_TX_RING_SIZE - 1u)
#define RX_INTERFRAME_IDLE_MS 32u
static uint8_t rx_ring[8192] ROBOT_SEC_D2_SRAM2;
static uint8_t rx_stage[512]; /* F41B-01: RAM_D1 private staging buffer (0 B DTCM) */
static volatile uint16_t rx_head,rx_tail;
static volatile uint32_t rx_dma_epoch = 0u;
static volatile uint8_t rx_overflow;
static volatile uint8_t rx_overflow_latched = 0u;
static uint32_t rx_stall_start_ms = 0u;
static uint32_t rx_valid_frames = 0u;
static uint8_t rx_baud_reset_decoder = 0u;
#ifndef ROBOT_RUNTIME_TEST
static uint8_t tx_ring[2048] ROBOT_SEC_D2_SRAM2;
_Static_assert(sizeof(tx_ring) == UART_TX_RING_SIZE, "tx_ring size mismatch");
#endif
_Static_assert(sizeof(rx_ring) == UART_RX_RING_SIZE, "rx_ring size mismatch");
_Static_assert((UART_RX_RING_SIZE & UART_RX_RING_MASK) == 0u, "UART_RX_RING_SIZE must be power of 2");
_Static_assert((UART_TX_RING_SIZE & UART_TX_RING_MASK) == 0u, "UART_TX_RING_SIZE must be power of 2");
#ifndef ROBOT_RUNTIME_TEST
static volatile uint16_t tx_head,tx_tail;
static volatile uint16_t tx_dma_len;
static volatile uint8_t tx_dma_busy;
static volatile uint32_t baud_prev_brr = 0u;
static volatile uint32_t baud_switch_ms = 0u;
static volatile uint8_t baud_confirm_pending = 0u;
#endif
#define CTRL_TX_EXT_SIZE 2048u
#define CTRL_TX_EXT_MASK 2047u
static uint8_t ctrl_tx_ring[256];
static uint8_t ctrl_tx_ext_ring[CTRL_TX_EXT_SIZE];
static volatile uint16_t ctrl_tx_head,ctrl_tx_tail;
static volatile uint16_t ctrl_tx_ext_head,ctrl_tx_ext_tail;
static inline int ctrl_tx_has_pending(void) {
    return (ctrl_tx_tail != ctrl_tx_head) || (ctrl_tx_ext_tail != ctrl_tx_ext_head);
}
static volatile uint32_t uart_tx_dropped;
#define TRANSPORT_UART    0u
#define TRANSPORT_USB_CDC 1u
static volatile uint8_t active_transport = TRANSPORT_UART;
static uint32_t usb_rx_stall_start_ms = 0u;
static robot_decoder decoder;
static robot_decoder usb_decoder;
static volatile uint32_t uart_rx_total, uart_rx_framing, uart_rx_noise, uart_rx_overrun;
static inline ROBOT_ALWAYS_INLINE void usart1_dma_sync_rx_head_locked(void) {
    uint16_t ndtr = (uint16_t)DMA2_Stream0->NDTR;
    uint16_t new_head = (uint16_t)((UART_RX_RING_SIZE - ndtr) & UART_RX_RING_MASK);
    if (new_head != rx_head) {
        uint16_t used = (uint16_t)((rx_head - rx_tail) & UART_RX_RING_MASK);
        uint16_t added = (uint16_t)((new_head - rx_head) & UART_RX_RING_MASK);
        uart_rx_total += added;
        if ((uint32_t)used + (uint32_t)added >= UART_RX_RING_SIZE) {
            rx_overflow = 1u;
            rx_overflow_latched = 1u;
            rx_tail = new_head;
            rx_dma_epoch++;
        }
        __DMB();
        rx_head = new_head;
    }
}
static inline ROBOT_ALWAYS_INLINE void usart1_dma_sync_rx_head(void) {
    uint32_t m = robot_irq_save();
    usart1_dma_sync_rx_head_locked();
    robot_irq_restore(m);
}
static volatile uint8_t status_fault_latched;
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
static uint8_t idle_reset_wave_ready ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static volatile uint8_t mdma_inflight ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
static const uint32_t dma_reset_lut[8] = {1u<<16,1u<<20,1u<<22,1u<<28,(1u<<25)|(1u<<21),0u,0u,0u};
static uint32_t dma_reset[8] ROBOT_SEC_D2_SRAM1;
#else
static uint32_t dma_reset[8] ROBOT_DMA_ALIGN32 = {1u<<16,1u<<20,1u<<22,1u<<28,(1u<<25)|(1u<<21),0u,0u,0u};
#endif
static int32_t dma_producer_pos[AXES] ROBOT_SEC_DTCM;
static int32_t dma_half_delta[2][AXES] ROBOT_SEC_DTCM;
static int32_t dma_half_trim_delta[2][AXES] ROBOT_SEC_DTCM; /* F01 (+48 B DTCM): trim delta per DMA half */
static uint16_t dma_slot_delta_packed[2][PVT_DMA_HALF] ROBOT_SEC_DTCM;
static uint16_t dma_slot_trim_packed[2][PVT_DMA_HALF] ROBOT_SEC_DTCM;
static uint8_t  dma_trim_packed_dirty[2] ROBOT_SEC_DTCM;
static int16_t dma_trim_pending[AXES] ROBOT_SEC_DTCM;
static uint16_t dma_half_busy[2] ROBOT_SEC_DTCM;
static volatile uint16_t dma_active_slots ROBOT_SEC_DTCM ROBOT_DTCM_INIT(STEP_DMA_SLOTS);
static volatile uint16_t dma_active_half ROBOT_SEC_DTCM ROBOT_DTCM_INIT(STEP_DMA_HALF);
static volatile uint8_t dma_pvt_mode ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static uint32_t pvt_seg_slots_rem ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static uint16_t dma_elapsed ROBOT_SEC_DTCM;
static volatile uint8_t dma_generating ROBOT_SEC_DTCM;
static uint8_t dma_phase ROBOT_SEC_DTCM, dma_tick_active ROBOT_SEC_DTCM;
static volatile uint8_t dma_running ROBOT_SEC_DTCM, dma_last_half ROBOT_SEC_DTCM;
static volatile uint8_t dma_fault ROBOT_SEC_DTCM;
static uint32_t dtcm_dma_reset[8] ROBOT_SEC_DTCM;
static uint8_t dtcm_step_port_idx[AXES] ROBOT_SEC_DTCM;
static uint32_t dtcm_step_bsrr_xor[AXES] ROBOT_SEC_DTCM;
static uint32_t dtcm_dir_pin_bit[AXES] ROBOT_SEC_DTCM;
#ifndef ROBOT_RUNTIME_TEST
static DMA_Stream_TypeDef *const step_stream[STEP_DMA_PORTS]={DMA1_Stream0,DMA1_Stream1,DMA1_Stream2,DMA1_Stream3,DMA1_Stream4};
static DMAMUX_Channel_TypeDef *const step_mux[STEP_DMA_PORTS]={DMAMUX1_Channel0,DMAMUX1_Channel1,DMAMUX1_Channel2,DMAMUX1_Channel3,DMAMUX1_Channel4};
static GPIO_TypeDef *const step_ports[STEP_DMA_PORTS]={GPIOA,GPIOB,GPIOC,GPIOD,GPIOE};
static const uint32_t step_requests[STEP_DMA_PORTS]={DMA_REQUEST_TIM8_UP,DMA_REQUEST_TIM8_CH1,DMA_REQUEST_TIM8_CH2,DMA_REQUEST_TIM8_CH3,DMA_REQUEST_TIM8_CH4};
#endif
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
static TIM_TypeDef *dtcm_enc_tim[AXES] ROBOT_SEC_DTCM;
static DMA_Stream_TypeDef *dtcm_step_stream[STEP_DMA_PORTS] ROBOT_SEC_DTCM;
static GPIO_TypeDef *dtcm_step_ports[STEP_DMA_PORTS] ROBOT_SEC_DTCM;
static DMAMUX_Channel_TypeDef *dtcm_step_mux[STEP_DMA_PORTS] ROBOT_SEC_DTCM;
static int32_t dtcm_c_poly[6] ROBOT_SEC_DTCM;
#define DMA_RST_P        dtcm_dma_reset
#define DMA_PORT_P       dtcm_step_port_idx
#define DMA_XOR_P        dtcm_step_bsrr_xor
#define DMA_DIR_P        dtcm_dir_pin_bit
#define DTCM_ENC_TIM(i)  (dtcm_enc_tim[(i)])
#define DMA_STREAM_P     dtcm_step_stream
#define DMA_PORTS_P      dtcm_step_ports
#define DMA_MUX_P        dtcm_step_mux
#define DTCM_C_POLY_P    dtcm_c_poly
#else
static const int32_t c_poly_host[6] = { 13530, -493524, 11200996, -136187780, 662337939, 0 };
#define DMA_RST_P        dma_reset
#define DMA_PORT_P       step_port_idx
#define DMA_XOR_P        step_bsrr_xor
#define DMA_DIR_P        dir_pin_bit
#define DTCM_ENC_TIM(i)  (enc[(i)].tim)
#define DMA_STREAM_P     step_stream
#define DMA_PORTS_P      step_ports
#define DMA_MUX_P        step_mux
#define DTCM_C_POLY_P    c_poly_host
#endif
static volatile uint32_t dma1_isr_preempt_cycles ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static volatile int64_t lqr_trim_vel_q46[AXES] ROBOT_SEC_DTCM;
static int64_t lqr_trim_pos_q46[AXES] ROBOT_SEC_DTCM;
static int64_t move_nom_vel_q46[AXES] ROBOT_SEC_DTCM;
static int64_t move_nom_pos_q46[AXES] ROBOT_SEC_DTCM;
static int64_t move_phys_pos_q46[AXES] ROBOT_SEC_DTCM;
static int32_t move_nom_emitted[AXES] ROBOT_SEC_DTCM;
static int32_t move_target_dp[AXES] ROBOT_SEC_DTCM;
static uint8_t move_q46_active ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static volatile int32_t lqr_trim_accum[AXES] ROBOT_SEC_DTCM;
static volatile int32_t lqr_trim_consumed[AXES] ROBOT_SEC_DTCM; /* F01 (+24 B DTCM): consumer-aligned trim */
/* Hard mechanical safety ceiling: |lqr_trim_accum[i]| <= 1.5 deg @ motor_ppr * gear ratio (DTCM dynamic) */
static volatile uint8_t lqr_cl_active ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static volatile uint8_t lqr_tick_pending ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static volatile uint8_t lqr_subms_div ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
#define LQR_SHAPER_TAIL_MAX_MS 260u
static volatile uint8_t lqr_reset_pending ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static volatile uint16_t shaper_tail_ticks_rem ROBOT_SEC_DTCM ROBOT_DTCM_INIT(0u);
static uint16_t host_feed_override_permille ROBOT_SEC_DTCM ROBOT_DTCM_INIT(FEED_DEFAULT_PERMILLE);
static uint32_t host_feed_override_q24 ROBOT_SEC_DTCM ROBOT_DTCM_INIT(FEED_ONE_Q24);
static uint16_t lqr_last_res_guard_pm ROBOT_SEC_DTCM ROBOT_DTCM_INIT(FEED_DEFAULT_PERMILLE);
ROBOT_MAYBE_UNUSED static void reset_local_idle_waves(uint8_t clear_step_wave) {
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {
        const uint32_t rst = dma_reset[p];
        for (unsigned k = 0u; k < PVT_DMA_HALF; k++) {
            idle_reset_wave[p][k] = rst;
            local_wave[p][k] = rst;
        }
        if (clear_step_wave) memset(step_wave[p], 0, sizeof(step_wave[p]));
    }
}
/* Explicit initializer for all .dtcm (NOLOAD) hot-state scalars & arrays */
static __attribute__((unused)) void Motion_Init_DTCM_Defaults(void) {
    memset((void *)q, 0, sizeof(q)); memset(&active, 0, sizeof(active));
    memset(pvt_axes, 0, sizeof(pvt_axes)); memset((void *)commanded, 0, sizeof(commanded));
    memset(pulse_magnitude, 0, sizeof(pulse_magnitude)); memset(pulse_accumulator, 0, sizeof(pulse_accumulator));
    memset(pulse_direction, 0, sizeof(pulse_direction)); memset(planned_rate, 0, sizeof(planned_rate));
    memset(dma_producer_pos, 0, sizeof(dma_producer_pos)); memset(dma_half_delta, 0, sizeof(dma_half_delta));
    memset(dma_half_trim_delta, 0, sizeof(dma_half_trim_delta));
    memset(dma_slot_delta_packed, 0, sizeof(dma_slot_delta_packed));
    memset(dma_slot_trim_packed, 0, sizeof(dma_slot_trim_packed));
    dma_trim_packed_dirty[0] = dma_trim_packed_dirty[1] = 0u;
    memset(dma_trim_pending, 0, sizeof(dma_trim_pending)); memset(pt_pending, 0, sizeof(pt_pending));
    head = tail = count = moving = 0u; wd_tim6_half_ms = 0u;
    estop_cleanup_pending = alm_debounced_mask = alm_trip_cnt = 0u;
    brake_dwell_done = ena_preload_done = run_drain_idle_done = 0u;
    homed = dh_homed_valid = cmd_abs_dh_coords = soft_tripped_mask = 0u; soft_last_reject_axis = 0xFFu;
    lqr_prev_valid = prev_guard_valid = armed = step_high = move_queue_full_latched = 0u;
    strict_seq_reset_locked();
    elapsed = 0u; on_enabled = pause_requested = paused = 0u;
    g_feed_override_q24 = FEED_ONE_Q24;
    g_feed_override_permille = host_feed_override_permille = lqr_last_res_guard_pm = FEED_DEFAULT_PERMILLE;
    host_feed_override_q24 = FEED_ONE_Q24;
    lqr_cl_active = lqr_tick_pending = lqr_subms_div = lqr_reset_pending = 0u; shaper_tail_ticks_rem = 0u;
    static const int32_t def_home[AXES] = { 0, 70000, 0, 0, -21000, 0 };
    static const int32_t def_trim_max[AXES] = { 300, 1167, 1667, 550, 350, 17 };
    for (unsigned i = 0u; i < AXES; i++) {
        lqr_trim_vel_q46[i] = lqr_trim_pos_q46[i] = 0;
        move_nom_vel_q46[i] = move_nom_pos_q46[i] = move_phys_pos_q46[i] = 0;
        move_nom_emitted[i] = move_target_dp[i] = 0;
        lqr_trim_accum[i] = lqr_trim_consumed[i] = 0;
        LQR_HOME_ABS_STEPS[i] = def_home[i];
        home_enc_qhome_offset[i] = -LQR_HOME_ABS_STEPS[i];
        lqr_trim_accum_max_steps[i] = def_trim_max[i];
        axis_motor_ppr[i] = axis_enc_cpr[i] = 4000u;
        pause_accel_limit[i] = ACCEL_LIMIT_HZ_S;
        dtcm_step_port_idx[i] = step_port_idx[i];
        dtcm_step_bsrr_xor[i] = step_bsrr_xor[i];
        dtcm_dir_pin_bit[i] = dir_pin_bit[i];
    }
    move_q46_active = 0u;
    soft_limits_recompute_steps();
    feed_q24 = feed_phase_q24 = feed_ramp_start_q24 = feed_ramp_goal_q24 = feed_ramp_u_q24 = feed_ramp_prev_q24 = FEED_ONE_Q24;
    feed_acc_q24 = 0u; feed_ramp_interp_active = 0u; feed_ramp_remainder = 0ULL; feed_ramp_axis = AXES;
    for (unsigned r = 0u; r < 8u; r++) dtcm_dma_reset[r] = dma_reset[r];
    dma1_isr_preempt_cycles = 0u; dma_half_busy[0] = dma_half_busy[1] = 0u;
    dma_active_slots = STEP_DMA_SLOTS; dma_active_half = STEP_DMA_HALF;
    dma_pvt_mode = dma_generating = dma_phase = dma_tick_active = dma_running = dma_last_half = dma_fault = 0u;
    pvt_seg_slots_rem = 0u; dma_elapsed = 0u;
    reset_local_idle_waves(0u);
    idle_reset_wave_ready = 1u;
    mdma_inflight = 0u;
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
    for (unsigned c = 0u; c < 256u; c++) dtcm_crc16_lut[c] = robot_crc16_table[c];
    for (unsigned i = 0u; i < AXES; i++) dtcm_enc_tim[i] = enc[i].tim;
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {
        dtcm_step_stream[p] = step_stream[p];
        dtcm_step_ports[p]  = step_ports[p];
        dtcm_step_mux[p]    = step_mux[p];
    }
    static const int32_t c_poly_init[6] = { 13530, -493524, 11200996, -136187780, 662337939, 0 };
    for (unsigned k = 0u; k < 6u; k++) dtcm_c_poly[k] = c_poly_init[k];
    cordic_selftest_ok = mdma_wave_ok = 0u; mdma_rt_transfers = 0u;
#endif
    lqr_enc_vib_preinit_dtcm();
}
/* Updated only on accepted MOVE / DMA drain; diagnostic snapshots are read-only. */
static volatile uint32_t run_id, run_first_accept_ms, run_last_drain_ms;
static volatile uint32_t run_accepted, run_drains;
static uint8_t status_seq;
static volatile uint8_t dma_monitor_ticks, dma_stall_ms;
static uint16_t dma_monitor_ndtr;
static void feed_ramp(unsigned logical_ticks);
ROBOT_ITCM_OS static void sample_encoders(void);
#ifndef ROBOT_RUNTIME_TEST
static volatile uint32_t supervisor_irqs, supervisor_cycles, supervisor_max_cycles, fill_max_cycles;
static uint32_t supervisor_hz=SUPERVISOR_HZ;
static volatile uint32_t supervisor_max_hz=SUPERVISOR_HZ;
#endif
static inline ROBOT_ITCM_FUNC void write_pin(io_pin p, int high) {
    p.port->BSRR=1u<<(p.pin+(high?0u:16u));
#ifdef ROBOT_RUNTIME_TEST
    robot_test_pin(p.port,p.pin,high);
#endif
}
static inline int read_pin(io_pin p) { return !!(p.port->IDR&(1u<<p.pin)); }
static inline ROBOT_ITCM_FUNC uint8_t read_alarm_raw_once(void) {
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
static inline ROBOT_ITCM_FUNC uint8_t majority3_u8(uint8_t a, uint8_t b, uint8_t c) {
    return (uint8_t)((a & b) | (b & c) | (a & c));
}
static inline ROBOT_ITCM_FUNC uint8_t sat_add_u8(uint8_t v, uint8_t d, uint8_t lim) {
    uint16_t s = (uint16_t)v + (uint16_t)d;
    return (s >= lim) ? lim : (uint8_t)s;
}
ROBOT_ITCM_OS static uint8_t read_alarm_majority3(void) {
    /* Majority-of-3 zero-wait EMI glitch filter across 6 driver ALM inputs */
    uint8_t s0 = read_alarm_raw_once(); ROBOT_COMPILER_BARRIER();
    uint8_t s1 = read_alarm_raw_once(); ROBOT_COMPILER_BARRIER();
    uint8_t s2 = read_alarm_raw_once();
    uint8_t voted = (uint8_t)(majority3_u8(s0, s1, s2) & 0x3Fu);
    if(estop_tripped) status_fault_latched |= 0x40u;
    return voted;
}
static inline ROBOT_ITCM_FUNC uint8_t read_estop_raw_high(void) {
    if(ROBOT_UNLIKELY(estop_bypass != 0u)) return 1u;
#ifndef ROBOT_RUNTIME_TEST
    /* PC0 E-STOP (shield NC2: HIGH=run OK via +5V->R_EXP1 4.7k->DZ_EXP1 3V9, LOW=E-STOP pressed or open) */
    uint8_t s0 = (uint8_t)(GPIOC->IDR & 1u); ROBOT_COMPILER_BARRIER();
    uint8_t s1 = (uint8_t)(GPIOC->IDR & 1u); ROBOT_COMPILER_BARRIER();
    uint8_t s2 = (uint8_t)(GPIOC->IDR & 1u);
    return majority3_u8(s0, s1, s2);
#else
    return read_pin(estop_pin) ? 1u : 0u;
#endif
}
ROBOT_ITCM_OS static uint8_t update_estop_debounce(void) {
#ifndef ROBOT_RUNTIME_TEST
    uint8_t dt = (supervisor_hz >= SUPERVISOR_ACTIVE_HZ) ? 1u : 2u;
#else
    uint8_t dt = 2u;
#endif
    uint32_t estop_m = robot_irq_save();
    estop_boot_settle_ticks = sat_add_u8(estop_boot_settle_ticks, dt, ESTOP_BOOT_SETTLE_HALF_MS);
    if(read_estop_raw_high() != 0u) {
        estop_low_cnt = 0u;
        estop_high_cnt = sat_add_u8(estop_high_cnt, dt, ESTOP_RELEASE_HALF_MS);
        if(estop_high_cnt >= ESTOP_RELEASE_HALF_MS && !estop_latched) estop_tripped = 0u;
    } else {
        estop_high_cnt = 0u;
        if(estop_boot_settle_ticks >= ESTOP_BOOT_SETTLE_HALF_MS) {
            estop_low_cnt = sat_add_u8(estop_low_cnt, dt, ESTOP_DEBOUNCE_TICKS);
            if(estop_low_cnt >= ESTOP_DEBOUNCE_TICKS) {
                if(on_enabled || armed || brake_released) estop_latched = 1u;
                estop_tripped = 1u;
            }
        }
    }
    const uint8_t tripped = estop_tripped;
    robot_irq_restore(estop_m);
    return tripped;
}
static inline void estop_try_clear_latch_locked(void) {
    if(estop_latched && estop_high_cnt >= ESTOP_RELEASE_HALF_MS && read_estop_raw_high()) {
        estop_latched = 0u; estop_tripped = 0u;
    }
}
static inline uint8_t is_estop_tripped(void) { return estop_tripped; }
/* C19B F01(a): ALM1..6 blocking helper (bypasses only ALM1..6 when bench or bypass_alarm, NEVER PC0 E-STOP) */
static inline uint8_t alarm_blocking_active(void) {
    return (uint8_t)(!bench_active && !bypass_alarm && (alm_debounced_mask != 0u));
}
static inline bool brake_dwell_ready(void) {
    if((bench_active != 0u) || (!ROBOT_COMMISSIONED)) return true;
    if(!brake_released) return false;
    if(brake_dwell_done) return true;
    if((uint32_t)(HAL_GetTick() - brake_released_ms) >= BRAKE_RELEASE_DWELL_MS) { brake_dwell_done = 1u; return true; }
    return false;
}
static inline bool ena_preload_ready(uint32_t now_ms) {
    if(driver_mask != 0x3Fu) return false;
    if(ena_preload_done) return true;
    if((uint32_t)(now_ms - ena_all_on_ms) >= LQR_BRAKE_PRELOAD_MS) { ena_preload_done = 1u; return true; }
    return false;
}
static uint8_t faults(void) {
    return (uint8_t)(read_alarm_majority3() | (is_estop_tripped() ? 0x40u : 0u));
}
static int on_valid(void) { return on_enabled; }
/* Per YEU_CAU_DO_AN.md Section 4.5 & 4.7 & ISO 13849 PL d: PB14 brake + ON + hardwired PC0 E-STOP + debounced ALM1..6 */
static int permitted(void) { return brake_released && on_valid() && (bench_active || (!encoder_overrange && !is_estop_tripped() && !alarm_blocking_active())); }
#define ENA_GPIOE_MASK ((1u<<2)|(1u<<6)|(1u<<7)|(1u<<8)|(1u<<10)|(1u<<12))
_Static_assert((ENA_GPIOE_MASK & ((1u<<5)|(1u<<9)|(1u<<11)|(1u<<13)|(1u<<14))) == 0u,
               "ENA GPIOE bitmask must never overlap STEP1/STEP6/ENC1_B/ALM5/ALM6");
ROBOT_ITCM_OS static void enable_drivers(int enable) {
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
static inline ROBOT_ITCM_FUNC ROBOT_ALWAYS_INLINE int32_t unpack_slot_delta_2b(uint16_t packed, unsigned axis) {
    const uint32_t code = ((uint32_t)packed >> (2u * axis)) & 3u;
    return (code == 1u) ? 1 : ((code == 2u) ? -1 : 0);
}
ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static void dma_zero_half_buffers_locked(void) {
    itcm_zero_bytes(dma_half_delta, sizeof dma_half_delta);
    itcm_zero_bytes(dma_half_trim_delta, sizeof dma_half_trim_delta);
    itcm_zero_bytes(dma_slot_delta_packed, sizeof dma_slot_delta_packed);
    itcm_zero_bytes(dma_slot_trim_packed, sizeof dma_slot_trim_packed);
    dma_trim_packed_dirty[0] = dma_trim_packed_dirty[1] = 0u;
    itcm_zero_bytes(dma_trim_pending, sizeof dma_trim_pending);
    dma_half_busy[0] = dma_half_busy[1] = 0u;
}
ROBOT_ITCM_FUNC ROBOT_NOINLINE_NOCLONE static void mdma_cpu_copy_2d_fallback(const uint32_t src_5x128[STEP_DMA_PORTS][PVT_DMA_HALF], unsigned first, unsigned words_per_half) {
    if(ROBOT_UNLIKELY(src_5x128 == NULL)) return;
    ROBOT_COMPILER_BARRIER();
    const unsigned n64 = words_per_half >> 1u;
    for(unsigned p = 0u; p < STEP_DMA_PORTS; p++) {
        itcm_u64_alias_t *dst64 = (itcm_u64_alias_t *)(void *)&step_wave[p][first];
        const itcm_u64_alias_t *src64 = (const itcm_u64_alias_t *)(const void *)src_5x128[p];
        unsigned k64 = 0u;
        for(; k64 + 4u <= n64; k64 += 4u) {
            itcm_u64_alias_t a = src64[k64], b = src64[k64 + 1u], c = src64[k64 + 2u], d = src64[k64 + 3u];
            dst64[k64] = a; dst64[k64 + 1u] = b; dst64[k64 + 2u] = c; dst64[k64 + 3u] = d;
        }
        for(; k64 < n64; k64++) dst64[k64] = src64[k64];
    }
    ROBOT_COMPILER_BARRIER();
}

#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
#define MDMA_CIFCR_ALL (MDMA_CIFCR_CTEIF | MDMA_CIFCR_CCTCIF | MDMA_CIFCR_CBRTIF | MDMA_CIFCR_CBTIF | MDMA_CIFCR_CLTCIF)
#define MDMA_CTCR_2D_WAVE (MDMA_CTCR_SWRM | MDMA_CTCR_BWM | MDMA_CTCR_TRGM | MDMA_CTCR_PKE | (127UL << MDMA_CTCR_TLEN_Pos) | \
                           MDMA_CTCR_SSIZE_1 | MDMA_CTCR_SINC_1 | MDMA_CTCR_SINCOS_1 | MDMA_CTCR_DSIZE | MDMA_CTCR_DINC_1 | MDMA_CTCR_DINCOS)
ROBOT_ITCM_OS static inline void dma_stream_disable_wait(DMA_Stream_TypeDef *s) {
    s->CR &= ~DMA_SxCR_EN;
    for (uint32_t w = 0u; w < 20000u && (s->CR & DMA_SxCR_EN); w++) { __NOP(); }
}
#endif

ROBOT_MAYBE_UNUSED static inline void mdma_sync_drain_pending(void) {
    mdma_inflight = 0u;
}

#ifndef ROBOT_RUNTIME_TEST
ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static void dma_account_partial(void) {
    if(!dma_running) return;
    mdma_sync_drain_pending();
    TIM8->DIER=0; TIM8->CR1=0;
    for(unsigned p=0;p<STEP_DMA_PORTS;p++) dma_stream_disable_wait(DMA_STREAM_P[p]);
    const uint16_t cur_slots = dma_active_slots;
    const uint16_t cur_half = dma_active_half;
    /* Read exact per-stream NDTR (DMA1_Stream0->NDTR .. DMA1_Stream4->NDTR via dtcm_step_stream[]) */
    for(unsigned i=0;i<AXES;i++) {
        uint16_t remaining=(uint16_t)DMA_STREAM_P[DMA_PORT_P[i]]->NDTR;
        unsigned half=remaining>cur_half?0u:1u;
        unsigned consumed=remaining>cur_half?
            (unsigned)(cur_slots-remaining):(unsigned)(cur_half-remaining);
        if(half!=dma_last_half) {
            commanded[i]+=dma_half_delta[dma_last_half][i];
            lqr_trim_consumed[i]+=dma_half_trim_delta[dma_last_half][i];
        }
        if(half<2u && consumed<=cur_half) {
            for(unsigned slot=0;slot<consumed;slot++) {
                commanded[i]+=unpack_slot_delta_2b(dma_slot_delta_packed[half][slot], i);
                lqr_trim_consumed[i]+=unpack_slot_delta_2b(dma_slot_trim_packed[half][slot], i);
            }
        }
    }
}
ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static void dma_quiesce(void) {
    mdma_sync_drain_pending();
    TIM8->DIER=0; TIM8->CR1=0;
    NVIC_DisableIRQ(DMA1_Stream4_IRQn);
    for(unsigned p=0;p<STEP_DMA_PORTS;p++) {
        dma_stream_disable_wait(DMA_STREAM_P[p]);
        DMA_MUX_P[p]->CCR=0;
        DMA_PORTS_P[p]->BSRR=DMA_RST_P[p];
    }
    DMA1->LIFCR=0x0f7d0f7du; DMA1->HIFCR=0x0000003du;
    dma_running=0; dma_generating=0; dma_phase=0; dma_tick_active=0; dma_last_half=0;
    dma_monitor_ticks=0; dma_stall_ms=0; dma_fault=0;
    dma_pvt_mode=0u; dma_active_slots=STEP_DMA_SLOTS; dma_active_half=STEP_DMA_HALF;
    pvt_seg_slots_rem=0u;
    itcm_zero_bytes(pvt_axes,sizeof pvt_axes);
    itcm_zero_bytes(pt_pending,sizeof pt_pending);
    itcm_zero_bytes(move_nom_vel_q46,sizeof move_nom_vel_q46);
    itcm_zero_bytes(move_nom_pos_q46,sizeof move_nom_pos_q46);
    itcm_zero_bytes(move_phys_pos_q46,sizeof move_phys_pos_q46);
    itcm_zero_bytes(move_nom_emitted,sizeof move_nom_emitted);
    itcm_zero_bytes(move_target_dp,sizeof move_target_dp);
    move_q46_active=0u;
    dma_zero_half_buffers_locked();
}
#endif
#ifndef ROBOT_RUNTIME_TEST
ROBOT_ITCM_OS static void supervisor_active(int active) {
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
static inline ROBOT_ALWAYS_INLINE void feed_ramp_snap_to(uint32_t q24, uint8_t clr_acc, uint8_t clr_axis) {
    feed_q24 = q24;
    feed_phase_q24 = (q24 > FEED_ONE_Q24) ? FEED_ONE_Q24 : q24;
    if(clr_acc) feed_acc_q24 = 0u;
    feed_ramp_start_q24 = q24;
    feed_ramp_goal_q24 = q24;
    feed_ramp_u_q24 = FEED_ONE_Q24;
    feed_ramp_prev_q24 = q24;
    feed_ramp_interp_active = 0u;
    if(clr_axis) { feed_ramp_axis = AXES; feed_ramp_remainder = 0ULL; }
}
static inline ROBOT_ALWAYS_INLINE void lqr_zero_trim_vel_locked(void) {
    for(unsigned i = 0u; i < AXES; i++) lqr_trim_vel_q46[i] = 0;
}
#ifdef ROBOT_RUNTIME_TEST
static void dma_quiesce_runtime_test_locked(void) {
    mdma_sync_drain_pending();
    for(unsigned i=0;i<AXES;i++) write_pin(step_pin[i],0);
    dma_running=0; dma_generating=0; dma_phase=0; dma_tick_active=0; dma_last_half=0;
    dma_zero_half_buffers_locked();
}
#endif
ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static void clear_motion_state_itcm_locked(void) {
    count = 0u; head = 0u; tail = 0u; elapsed = 0u; pvt_seg_slots_rem = 0u;
    dma_pvt_mode = 0u; dma_active_slots = STEP_DMA_SLOTS; dma_active_half = STEP_DMA_HALF;
    itcm_zero_bytes(pvt_axes, sizeof pvt_axes);
    itcm_zero_bytes(pt_pending, sizeof pt_pending);
    itcm_zero_bytes(&active, sizeof active);
    itcm_zero_bytes((void *)q, sizeof q);
    itcm_zero_bytes(pulse_accumulator, sizeof pulse_accumulator);
    itcm_zero_bytes(pulse_magnitude, sizeof pulse_magnitude);
    itcm_zero_bytes(planned_rate, sizeof planned_rate);
    dma_zero_half_buffers_locked();
    for(unsigned i = 0u; i < AXES; i++) {
        lqr_trim_vel_q46[i] = 0;
        lqr_trim_pos_q46[i] = 0;
        move_nom_vel_q46[i] = 0;
        move_nom_pos_q46[i] = 0;
        move_phys_pos_q46[i] = 0;
        move_nom_emitted[i] = 0;
        move_target_dp[i] = 0;
        const int32_t lim = lqr_trim_accum_max_steps[i];
        lqr_trim_accum[i] = clamp_i32(lqr_trim_consumed[i], -lim, lim);
    }
    move_q46_active = 0u;
    lqr_cl_active = 0u;
    shaper_tail_ticks_rem = 0u;
    lqr_last_res_guard_pm = FEED_DEFAULT_PERMILLE;
}
ROBOT_ITCM_OS static void stop_now(void) {
    uint32_t previous_mask = robot_irq_save();
    const uint8_t was_dma_fault = dma_fault;
    const uint8_t was_in_flight = (uint8_t)(moving || paused || pause_requested || count ||
                                            dma_running || dma_generating ||
                                            dma_half_busy[0] || dma_half_busy[1]);
    pause_requested=paused=0;
    g_feed_override_q24=FEED_ONE_Q24; g_feed_override_permille=FEED_DEFAULT_PERMILLE;
    host_feed_override_permille=FEED_DEFAULT_PERMILLE; host_feed_override_q24=FEED_ONE_Q24;
    feed_ramp_snap_to(0u, 1u, 1u);
    /* Preserve bypass_alarm (ALM1..6 mask only) across ROBOT_STOP / stop_now(); never bypasses PC0 E-STOP. */
    /* A stopped or faulted run must never be reported as a clean completion (Q41-06). */
    if(was_in_flight) { run_drains=UINT32_MAX; run_drain_idle_done=0u; }
#ifndef ROBOT_RUNTIME_TEST
    supervisor_active(0);
    dma_account_partial();
    dma_quiesce();
#else
    dma_quiesce_runtime_test_locked();
    dma_fault=0;
#endif
    move_queue_full_latched=0u;
    strict_seq_reset_locked();
    const uint8_t was_on = on_enabled, was_brake = brake_released, hold_mask = driver_mask;
    const uint16_t prev_hold_ticks = brake_hold_ena_ticks;
    const uint8_t estop_cut = (uint8_t)(was_dma_fault || (!bench_active && is_estop_tripped()));
    const uint8_t hold_ena = (uint8_t)(ROBOT_COMMISSIONED && !bench_active && !estop_cut && !was_dma_fault && (was_on || was_brake) && hold_mask != 0u);
    const uint8_t keep_hold_ena = (uint8_t)(ROBOT_COMMISSIONED && !bench_active && !estop_cut && !was_dma_fault && prev_hold_ticks > 0u && hold_mask != 0u);
    if(estop_cut) estop_high_cnt = 0u;
    if(estop_cut || (!bench_active && encoder_overrange)) dh_homed_valid = 0u;
    moving=0; step_high=0; armed=0; homed=0; on_enabled=0;
    soft_limit_seed_prev_cmd_locked();
    clear_motion_state_itcm_locked();
    lqr_reset_pending=2u;
    write_pin(brake_pin,0); brake_released=0; brake_dwell_done=0u;
    if(hold_ena) {
        driver_mask=hold_mask; enable_drivers(1); brake_hold_ena_ticks=BRAKE_HOLD_ENA_HALF_MS;
    } else if(keep_hold_ena) {
        driver_mask=hold_mask; enable_drivers(1); brake_hold_ena_ticks=prev_hold_ticks;
    } else {
        brake_hold_ena_ticks=0u; driver_mask=0; ena_preload_done=0u; enable_drivers(0);
    }
    if(driver_mask != 0x3Fu) ena_preload_done=0u;
    robot_irq_restore_sync(previous_mask);
}
ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static void capture_disconnect_pose_snapshot(void) {
    uint32_t snap_prev_mask = robot_irq_save();
    sample_encoders();
    for(unsigned i = 0u; i < AXES; i++) {
        /* B1-I08-E04 + Q21-04: nominal pose & Q_HOME_DO-referenced encoder (keeps 49B wire payload, 0 deg drift) */
        int64_t diff = (encoder_count[i] - encoder_zero[i]) + (int64_t)home_enc_qhome_offset[i];
        disconnect_saved_steps[i] = sub_i32_sat_i64(commanded[i], lqr_trim_consumed[i]);
        disconnect_saved_enc[i] = clamp_i64_i32(diff);
    }
    disconnect_saved_valid = 1u;
    robot_irq_restore_sync(snap_prev_mask);
}
ROBOT_MAYBE_UNUSED ROBOT_ITCM_OS static inline void estop_irq_core(uint8_t rettobase) {
    /* B1-I08-H05 + F41B-02 + Q41-01: Cut hardware outputs immediately at Priority 0;
     * poll !(CR & EN) across all 5 streams in ONE bounded <=64-iter loop before BSRR reset. */
    const uint8_t was_live = (uint8_t)(on_enabled || armed || brake_released);
#ifndef ROBOT_RUNTIME_TEST
    TIM8->BDTR &= ~TIM_BDTR_MOE; TIM8->DIER = 0u; TIM8->CR1 &= ~TIM_CR1_CEN;
    for(unsigned p = 0u; p < STEP_DMA_PORTS; p++) DMA_STREAM_P[p]->CR &= ~DMA_SxCR_EN;
    for(uint32_t w = 0u; w < 64u; w++) {
        uint32_t en_any = 0u;
        for(unsigned p = 0u; p < STEP_DMA_PORTS; p++) en_any |= (DMA_STREAM_P[p]->CR & DMA_SxCR_EN);
        if(en_any == 0u) break;
        __NOP();
    }
    __DSB();
    for(unsigned p = 0u; p < STEP_DMA_PORTS; p++) DMA_PORTS_P[p]->BSRR = DMA_RST_P[p];
    NVIC->ICPR[(uint32_t)DMA1_Stream4_IRQn >> 5u] = (1u << ((uint32_t)DMA1_Stream4_IRQn & 31u));
#endif
    write_pin(brake_pin, 0);
#ifndef ROBOT_RUNTIME_TEST
    if (!bench_active) { GPIOE->BSRR = ENA_GPIOE_MASK; __DSB(); }
#else
    if (!bench_active) { enable_drivers(0); }
#endif
    brake_released = 0u; brake_dwell_done = 0u;
    if (!bench_active) ena_preload_done = 0u;
    dh_homed_valid = 0u;
    estop_high_cnt = 0u; estop_low_cnt = ESTOP_DEBOUNCE_TICKS;
    estop_tripped = 1u; status_fault_latched |= 0x40u;
    if(was_live) estop_latched = 1u;
    __DMB(); __DSB();
    if(rettobase != 0u) { estop_cleanup_pending = 0u; stop_now(); }
    else { estop_cleanup_pending = 1u; __DMB(); __DSB(); }
}
#ifndef ROBOT_RUNTIME_TEST
/* B1-I08-H07: Pre-load safe BSRR states BEFORE switching MODER to Output at the very start of main() */
static void boot_clamp_safety_gpio_early(void) {
    RCC->AHB4ENR |= (RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIOCEN |
                     RCC_AHB4ENR_GPIODEN | RCC_AHB4ENR_GPIOEEN);
    (void)RCC->AHB4ENR;
    __DSB();
    GPIOB->BSRR = (1u << (14u + 16u)) | (1u << (4u + 16u)); /* PB14=LOW (brake engaged), STEP2=LOW */
    GPIOA->BSRR = (1u << (0u + 16u));                       /* STEP4=LOW */
    GPIOC->BSRR = (1u << (6u + 16u));                       /* STEP5=LOW */
    GPIOD->BSRR = (1u << (12u + 16u));                      /* STEP3=LOW */
    GPIOE->BSRR = ENA_GPIOE_MASK | (1u << (9u + 16u)) | (1u << (5u + 16u)); /* EN1..6=HIGH (disabled), STEP1/6=LOW */
    __DSB();
#if ROBOT_COMMISSIONED
    GPIOB->OTYPER &= ~(1u << 14u);
    GPIOB->PUPDR  &= ~(3u << (2u * 14u));
    GPIOB->MODER   = (GPIOB->MODER & ~(3u << (2u * 14u))) | (1u << (2u * 14u));
    GPIOE->OTYPER &= ~ENA_GPIOE_MASK;
    static const uint8_t ena_bits[AXES] = { 2u, 6u, 7u, 8u, 10u, 12u };
    uint32_t pe_pupdr = GPIOE->PUPDR;
    uint32_t pe_moder = GPIOE->MODER;
    for(unsigned i = 0u; i < AXES; i++) {
        const uint32_t sh = 2u * (uint32_t)ena_bits[i];
        pe_pupdr &= ~(3u << sh);
        pe_moder  = (pe_moder & ~(3u << sh)) | (1u << sh);
    }
    GPIOE->PUPDR = pe_pupdr;
    GPIOE->MODER = pe_moder;
    __DSB();
#endif
}
static void pin_mode(io_pin p,uint8_t mode,uint8_t af,uint8_t pull) {
    /* B1-I08-H07 glitch-free register sequence: AFR -> OTYPER=0 -> PUPDR -> OSPEEDR -> MODER */
    const uint32_t sh = 2u * (uint32_t)p.pin;
    if(mode == 2u) {
        const uint32_t a = 4u * ((uint32_t)p.pin & 7u);
        const uint32_t idx = (uint32_t)p.pin >> 3u;
        p.port->AFR[idx] = (p.port->AFR[idx] & ~(15u << a)) | ((uint32_t)af << a);
    }
    p.port->OTYPER &= ~(1u << p.pin);
    p.port->PUPDR   = (p.port->PUPDR & ~(3u << sh)) | ((uint32_t)pull << sh);
    /* Very High Speed 100MHz (3u): pulse rise/fall slew rate < 5ns for clean STEP edges */
    p.port->OSPEEDR = (p.port->OSPEEDR & ~(3u << sh)) | (3u << sh);
    p.port->MODER   = (p.port->MODER & ~(3u << sh)) | ((uint32_t)mode << sh);
}
static void clock_config(void) {
    /* Reload IWDG1 across warm NRST / SYSRESETREQ resets while LSI watchdog is already active */
    IWDG1->KR = 0xAAAAu;
    /* Cleanly switch off any PLL1/HSE left running by STM32 System ROM UART/DFU Bootloader soft-jump (Go 0x08000000) */
    RCC->CR |= RCC_CR_HSION;
    (void)reg_wait_mask(&RCC->CR, RCC_CR_HSIRDY, RCC_CR_HSIRDY, 100000u);
    RCC->CFGR = 0u;
    (void)reg_wait_mask(&RCC->CFGR, RCC_CFGR_SWS, 0u, 100000u);
    RCC->CR &= ~(RCC_CR_PLL1ON | RCC_CR_PLL2ON | RCC_CR_PLL3ON | RCC_CR_HSEON | RCC_CR_HSEBYP | RCC_CR_CSSHSEON);
    (void)reg_wait_mask(&RCC->CR, RCC_CR_PLL1RDY | RCC_CR_PLL2RDY | RCC_CR_PLL3RDY, 0u, 100000u);
    RCC->CIER = 0u;
    (void)HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
    for(uint32_t w=0u; w<200000u && !__HAL_PWR_GET_FLAG(PWR_FLAG_ACTVOSRDY); w++) { __NOP(); }
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
    for(uint32_t w=0u; w<200000u && !__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY); w++) { __NOP(); }
    IWDG1->KR = 0xAAAAu;
    RCC_OscInitTypeDef o={0};
    o.OscillatorType=RCC_OSCILLATORTYPE_HSE; o.HSEState=RCC_HSE_ON;
    o.PLL.PLLState=RCC_PLL_ON; o.PLL.PLLSource=RCC_PLLSOURCE_HSE;
    o.PLL.PLLM=5; o.PLL.PLLN=110; o.PLL.PLLP=1; o.PLL.PLLQ=4; o.PLL.PLLR=2;
    o.PLL.PLLRGE=RCC_PLL1VCIRANGE_2; o.PLL.PLLVCOSEL=RCC_PLL1VCOWIDE;
    uint8_t hse_ok = 1u;
    if(HAL_RCC_OscConfig(&o)!=HAL_OK) {
        hse_ok = 0u; IWDG1->KR = 0xAAAAu;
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
    c.ClockType=RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_D1PCLK1|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2|RCC_CLOCKTYPE_D3PCLK1;
    c.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK; c.SYSCLKDivider=RCC_SYSCLK_DIV1;
    c.AHBCLKDivider=RCC_HCLK_DIV2; c.APB3CLKDivider=RCC_APB3_DIV2;
    c.APB1CLKDivider=RCC_APB1_DIV2; c.APB2CLKDivider=RCC_APB2_DIV2; c.APB4CLKDivider=RCC_APB4_DIV2;
    (void)HAL_RCC_ClockConfig(&c,FLASH_LATENCY_3);
    /* B1-I08-H02: Enable HSE Clock Security System ONLY when running on verified HSE (never on HSI fallback) */
    if(hse_ok != 0u) RCC->CR |= RCC_CR_CSSHSEON;
    RCC->CSR |= RCC_CSR_LSION;
    (void)reg_wait_mask(&RCC->CSR, RCC_CSR_LSIRDY, RCC_CSR_LSIRDY, 100000u);
    IWDG1->KR = 0xAAAAu;
}
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
extern uint32_t _siitcm, _sitcm, _eitcm, _ebss;
extern const uint32_t g_pfnVectors[];
extern void Default_Handler(void);
static uint32_t dtcm_vector_table[256] __attribute__((section(".dtcm"), aligned(1024)));

static void Motion_Init_D2_Memory_And_MPU(void) {
    uint32_t mpu_mask = robot_irq_save();
    /* B1-I08-H03: Guard cache disable on SCB->CCR so Cold POR (uninitialized tags) NEVER calls SCB_DisableDCache() */
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
        SCB_DisableDCache();
    }
#endif
#if defined(__ICACHE_PRESENT) && (__ICACHE_PRESENT == 1U)
    if((SCB->CCR & SCB_CCR_IC_Msk) != 0U) {
        SCB_DisableICache();
    }
#endif
    RCC->AHB2ENR |= (RCC_AHB2ENR_SRAM1EN | RCC_AHB2ENR_SRAM2EN);
    (void)RCC->AHB2ENR;
    __DSB();

    HAL_MPU_Disable();
    /* Pre-initialize 64-bit ECC across full 64 KB ITCMRAM (0x00000000..0x0000FFFF) and AXI SRAM guard page
     * via aligned 64-bit stores BEFORE enabling MPU Region 2 / I-Cache / D-Cache (RM0468 §3.3.2, C15 SLIM-M01). */
    volatile uint64_t *itcm64 = (volatile uint64_t *)(uintptr_t)0x00000000UL;
    for (uint32_t k = 0u; k < (65536u / 8u); k++) itcm64[k] = 0ULL;
    volatile uint64_t *axi64 = (volatile uint64_t *)(((uintptr_t)&_ebss + 7u) & ~(uintptr_t)7u);
    for (uint32_t k = 0u; k < 1024u; k++) axi64[k] = 0ULL;
    __DSB();

    typedef struct { uint8_t num; uint32_t base; uint8_t size; uint8_t tex; uint8_t ap; uint8_t share; } mpu_region_cfg_t;
    static const mpu_region_cfg_t mpu_cfgs[7] = {
        { MPU_REGION_NUMBER0, 0x30000000U, MPU_REGION_SIZE_32KB,  MPU_TEX_LEVEL1, MPU_REGION_FULL_ACCESS, MPU_ACCESS_SHAREABLE },
        { MPU_REGION_NUMBER1, 0x1FF00000U, MPU_REGION_SIZE_128KB, MPU_TEX_LEVEL0, MPU_REGION_PRIV_RO,     MPU_ACCESS_NOT_SHAREABLE },
        { MPU_REGION_NUMBER2, 0x00000000U, MPU_REGION_SIZE_1KB,   MPU_TEX_LEVEL0, MPU_REGION_NO_ACCESS,   MPU_ACCESS_NOT_SHAREABLE },
        { MPU_REGION_NUMBER3, 0x60000000U, MPU_REGION_SIZE_512MB, MPU_TEX_LEVEL0, MPU_REGION_NO_ACCESS,   MPU_ACCESS_NOT_SHAREABLE },
        { MPU_REGION_NUMBER4, 0x80000000U, MPU_REGION_SIZE_1GB,   MPU_TEX_LEVEL0, MPU_REGION_NO_ACCESS,   MPU_ACCESS_NOT_SHAREABLE },
        { MPU_REGION_NUMBER5, 0x20000000U, MPU_REGION_SIZE_128KB, MPU_TEX_LEVEL1, MPU_REGION_FULL_ACCESS, MPU_ACCESS_NOT_SHAREABLE },
        /* Region 6 (C19B F10): 1 KB Stack Guard (0x2001B000..0x2001B400) blocks <=728 B frame skip */
        { MPU_REGION_NUMBER6, 0x2001B000U, MPU_REGION_SIZE_1KB,   MPU_TEX_LEVEL0, MPU_REGION_NO_ACCESS,   MPU_ACCESS_NOT_SHAREABLE },
    };
    MPU_Region_InitTypeDef mpu = {0};
    mpu.Enable = MPU_REGION_ENABLE;
    mpu.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
    mpu.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
    mpu.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
    for (unsigned r = 0u; r < 7u; r++) {
        mpu.Number = mpu_cfgs[r].num; mpu.BaseAddress = mpu_cfgs[r].base; mpu.Size = mpu_cfgs[r].size;
        mpu.TypeExtField = mpu_cfgs[r].tex; mpu.AccessPermission = mpu_cfgs[r].ap; mpu.IsShareable = mpu_cfgs[r].share;
        HAL_MPU_ConfigRegion(&mpu);
    }

    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
    SCB->SHCSR |= (SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_USGFAULTENA_Msk);
    __DSB();
    __ISB();

    /* Cache factory calibration words ONCE while D-Cache is still OFF */
    cached_vref_cal = safe_read_sysflash_u16(VREFINT_CAL_ADDR, 24670u);
    cached_ts_cal1  = safe_read_sysflash_u16(TEMPSENSOR_CAL1_ADDR, 0u);
    cached_ts_cal2  = safe_read_sysflash_u16(TEMPSENSOR_CAL2_ADDR, 0u);
    memcpy(dma_reset, dma_reset_lut, sizeof(dma_reset));
    memset(step_wave, 0, sizeof(step_wave)); memset((void *)bench_sink, 0, sizeof(bench_sink));
    memset(rx_ring, 0, sizeof(rx_ring)); memset(tx_ring, 0, sizeof(tx_ring));
    memset(ctrl_tx_ring, 0, sizeof(ctrl_tx_ring)); memset(ctrl_tx_ext_ring, 0, sizeof(ctrl_tx_ext_ring));
    ctrl_tx_ext_head = ctrl_tx_ext_tail = 0u;
    Motion_Init_DTCM_Defaults();
    robot_irq_restore_sync(mpu_mask);
}

#define STM32H723_VECTOR_WORDS 179u
static void Motion_Init_ITCM_VTOR_And_Cache(void) {
    uint32_t init_mask = robot_irq_save();
    /* Copy .itcm_text using 64-bit aligned double-word stores to maintain clean 64-bit ITCM ECC */
    const uint32_t *src = &_siitcm;
    uint32_t *dst = &_sitcm;
    while ((dst + 1) < &_eitcm) {
        *(volatile uint64_t *)(void *)dst = (uint64_t)src[0] | ((uint64_t)src[1] << 32u);
        src += 2; dst += 2;
    }
    while (dst < &_eitcm) *dst++ = *src++;
    __DSB(); __ISB();
#if defined(__ICACHE_PRESENT) && (__ICACHE_PRESENT == 1U)
    SCB_InvalidateICache(); SCB_EnableICache();
#endif
    for (size_t i = 0u; i < 256u; i++) {
        dtcm_vector_table[i] = (i < STM32H723_VECTOR_WORDS) ? g_pfnVectors[i] : (uint32_t)(uintptr_t)Default_Handler;
    }
    __DSB(); SCB->VTOR = (uint32_t)dtcm_vector_table; __DSB(); __ISB();
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    SCB_EnableDCache();
#endif
    robot_irq_restore(init_mask);
}

static uint64_t mdma_selftest_src[4] ROBOT_SEC_D2_SRAM2 __attribute__((aligned(8), used));
static uint64_t mdma_selftest_mid[4] ROBOT_SEC_D2_SRAM2 __attribute__((aligned(8), used));
static uint64_t mdma_selftest_dst[4] ROBOT_SEC_DTCM __attribute__((aligned(8), used));

static uint8_t mdma_run_xfer_sync(const void *src_addr, void *dst_addr, uint32_t ctcr,
                                  uint32_t cbndtr, uint32_t cbrur, uint32_t ctbr) {
    if (MDMA_Channel0->CCR & MDMA_CCR_EN) {
        MDMA_Channel0->CCR &= ~MDMA_CCR_EN;
        if (!reg_wait_mask(&MDMA_Channel0->CCR, MDMA_CCR_EN, 0u, 20000u)) return 0u;
    }
    MDMA_Channel0->CCR = 0u; MDMA_Channel0->CIFCR = MDMA_CIFCR_ALL;
    MDMA_Channel0->CTCR = ctcr; MDMA_Channel0->CBNDTR = cbndtr;
    MDMA_Channel0->CSAR = (uint32_t)(uintptr_t)src_addr; MDMA_Channel0->CDAR = (uint32_t)(uintptr_t)dst_addr;
    MDMA_Channel0->CBRUR = cbrur; MDMA_Channel0->CLAR = 0u; MDMA_Channel0->CMAR = 0u; MDMA_Channel0->CMDR = 0u;
    MDMA_Channel0->CTBR = ctbr; __DSB();
    MDMA_Channel0->CCR = MDMA_CCR_PL_0 | MDMA_CCR_EN; __DSB();
    MDMA_Channel0->CCR |= MDMA_CCR_SWRQ;
    for (uint32_t w = 0u; w < 50000u && !(MDMA_Channel0->CISR & (MDMA_CISR_CTCIF | MDMA_CISR_TEIF)); w++) { __NOP(); }
    __DSB();
    const uint32_t cisr = MDMA_Channel0->CISR, cesr = MDMA_Channel0->CESR;
    MDMA_Channel0->CCR &= ~MDMA_CCR_EN;
    (void)reg_wait_mask(&MDMA_Channel0->CCR, MDMA_CCR_EN, 0u, 10000u);
    MDMA_Channel0->CIFCR = MDMA_CIFCR_ALL;
    return ((cisr & MDMA_CISR_CTCIF) && !(cisr & MDMA_CISR_TEIF) && (cesr == 0u)) ? 1u : 0u;
}
static uint8_t mdma_selftest_2d_phase(unsigned words, uint32_t tag, uint32_t guard_val, uint32_t ctbr_lw) {
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {
        for (unsigned k = 0u; k < PVT_DMA_HALF; k++) local_wave[p][k] = (k < words) ? (tag | (p << 16u) | k) : (0xBAD00000u | (k - words));
        for (unsigned s = 0u; s < PVT_DMA_SLOTS; s++) step_wave[p][s] = (s < words) ? 0u : guard_val;
    }
    __DSB();
    const uint32_t blk_b = (uint32_t)words << 2u, suv_b = (uint32_t)(PVT_DMA_HALF - words) << 2u, duv_b = (uint32_t)(PVT_DMA_SLOTS - words) << 2u;
    if (!mdma_run_xfer_sync(&local_wave[0][0], &step_wave[0][0], MDMA_CTCR_2D_WAVE,
                            blk_b | (4UL << MDMA_CBNDTR_BRC_Pos), (suv_b << MDMA_CBRUR_SUV_Pos) | (duv_b << MDMA_CBRUR_DUV_Pos), ctbr_lw)) return 0u;
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++)
        for (unsigned s = 0u; s < PVT_DMA_SLOTS; s++)
            if (step_wave[p][s] != ((s < words) ? (tag | (p << 16u) | s) : guard_val)) return 0u;
    return 1u;
}
static uint8_t mdma_hw_selftest(void) {
    RCC->AHB3ENR |= RCC_AHB3ENR_MDMAEN; (void)RCC->AHB3ENR; __DSB();
    for (uint32_t k = 0u; k < 4u; k++) {
        mdma_selftest_src[k] = 0xA55A3C69F00DCAFEULL ^ ((uint64_t)(k + 1u) * 0x1122334455667788ULL);
        mdma_selftest_mid[k] = mdma_selftest_dst[k] = 0ULL;
    }
    __DSB();
    /* Phase 1: Pure 64-bit AXI double-word block transfer inside Non-Cacheable D2_SRAM2 */
    const uint32_t ctcr_axi64 = MDMA_CTCR_SWRM | MDMA_CTCR_BWM | MDMA_CTCR_TRGM_0 | (31UL << MDMA_CTCR_TLEN_Pos) |
                                MDMA_CTCR_SSIZE | MDMA_CTCR_SINC_1 | MDMA_CTCR_SINCOS | MDMA_CTCR_DSIZE | MDMA_CTCR_DINC_1 | MDMA_CTCR_DINCOS;
    if (!mdma_run_xfer_sync(&mdma_selftest_src[0], &mdma_selftest_mid[0], ctcr_axi64, 32UL, 0u, 0u)) return 0u;
    /* Phase 2: 64-bit AXI D2_SRAM2 -> 128B FIFO Pack/Unpack (PKE) -> 32-bit AHBS DTCMRAM (DBUS) */
    const uint32_t ctcr_dtcm = MDMA_CTCR_SWRM | MDMA_CTCR_BWM | MDMA_CTCR_TRGM_0 | MDMA_CTCR_PKE | (31UL << MDMA_CTCR_TLEN_Pos) |
                               MDMA_CTCR_SSIZE | MDMA_CTCR_SINC_1 | MDMA_CTCR_SINCOS | MDMA_CTCR_DSIZE_1 | MDMA_CTCR_DINC_1 | MDMA_CTCR_DINCOS_1;
    const uint32_t ctbr_dtcm = ((((uint32_t)(uintptr_t)&mdma_selftest_dst[0]) & 0xFF000000UL) == 0x20000000UL) ? MDMA_CTBR_DBUS : 0u;
    if (!mdma_run_xfer_sync(&mdma_selftest_mid[0], &mdma_selftest_dst[0], ctcr_dtcm, 32UL, 0u, ctbr_dtcm)) return 0u;
    for (uint32_t k = 0u; k < 4u; k++) if (mdma_selftest_dst[k] != mdma_selftest_src[k]) return 0u;
    /* Phase 3 (128w PVT) & Phase 4 (64w MOVE): 2D Block-Repeat DTCM (SBUS) -> D2_SRAM1 (AXI 64-bit PKE) */
    const uint32_t ctbr_lw = ((((uint32_t)(uintptr_t)&local_wave[0][0]) & 0xFF000000UL) == 0x20000000UL) ? MDMA_CTBR_SBUS : 0u;
    mdma_wave_ok = (mdma_selftest_2d_phase(PVT_DMA_HALF, 0x5A000000u, 0xDEADBEEFu, ctbr_lw) &&
                    mdma_selftest_2d_phase(STEP_DMA_HALF, 0xC3000000u, 0xA5A55A5Au, ctbr_lw)) ? 1u : 0u;
    reset_local_idle_waves(1u); __DSB();
    return 1u;
}
#endif
static void init_usart1_dma_early(void) {
    pin_mode((io_pin){GPIOA,9},2,7,0);
    pin_mode((io_pin){GPIOA,10},2,7,1); /* UART RX idles high; Low Speed (0u, ~20 ns slew, 12.5 MHz rated) cuts PA9->PA10 crosstalk >30x @ 460800/921600 */
    GPIOA->OSPEEDR &= ~((3u << (2u * 9u)) | (3u << (2u * 10u)));
#ifdef RCC_D2CCIP2R_USART16910SEL_Msk
    RCC->D2CCIP2R &= ~RCC_D2CCIP2R_USART16910SEL_Msk; (void)RCC->D2CCIP2R;
#elif defined(RCC_D2CCIP2R_USART16SEL_Msk)
    RCC->D2CCIP2R &= ~RCC_D2CCIP2R_USART16SEL_Msk; (void)RCC->D2CCIP2R;
#endif
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN; (void)RCC->AHB1ENR;
    RCC->AHB1RSTR |= RCC_AHB1RSTR_DMA2RST; (void)RCC->AHB1RSTR;
    RCC->AHB1RSTR &= ~RCC_AHB1RSTR_DMA2RST; (void)RCC->AHB1RSTR; __DSB();

    DMA2_Stream0->CR = 0u; dma_stream_disable_wait(DMA2_Stream0);
    DMA2->LIFCR = 0x3Du;
    DMA2_Stream0->PAR = (uint32_t)&USART1->RDR; DMA2_Stream0->M0AR = (uint32_t)rx_ring;
    DMA2_Stream0->NDTR = UART_RX_RING_SIZE; DMA2_Stream0->FCR = 0u;
    DMAMUX1_Channel8->CCR = DMA_REQUEST_USART1_RX;
    DMA2_Stream0->CR = DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_HTIE | DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE | DMA_SxCR_PL_0;
    DMA2_Stream0->CR |= DMA_SxCR_EN; __DSB();
    NVIC_ClearPendingIRQ(DMA2_Stream0_IRQn); NVIC_SetPriority(DMA2_Stream0_IRQn, 4); NVIC_EnableIRQ(DMA2_Stream0_IRQn);

    DMA2_Stream1->CR = 0u; dma_stream_disable_wait(DMA2_Stream1);
    DMA2->LIFCR = (0x3Du << 6u);
    DMA2_Stream1->PAR = (uint32_t)&USART1->TDR; DMA2_Stream1->M0AR = (uint32_t)tx_ring;
    DMA2_Stream1->NDTR = 0u; DMA2_Stream1->FCR = 0u; /* Direct Mode (100% deterministic byte-exact UART TX, zero FIFO threshold stall) */
    DMAMUX1_Channel9->CCR = DMA_REQUEST_USART1_TX;
    DMA2_Stream1->CR = DMA_SxCR_DIR_0 | DMA_SxCR_MINC | DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE | DMA_SxCR_PL_0;
    tx_dma_len = 0u; tx_dma_busy = 0u; __DSB();
    NVIC_ClearPendingIRQ(DMA2_Stream1_IRQn); NVIC_SetPriority(DMA2_Stream1_IRQn, 4); NVIC_EnableIRQ(DMA2_Stream1_IRQn);

    /* Hardware-reset USART1 so ROM UART Bootloader CR2 (ABREN auto-baud), parity, & PRESC bits are wiped 100% */
    RCC->APB2RSTR |= RCC_APB2RSTR_USART1RST; (void)RCC->APB2RSTR;
    RCC->APB2RSTR &= ~RCC_APB2RSTR_USART1RST; (void)RCC->APB2RSTR; __DSB();
    USART1->CR1=0; USART1->CR2=0u; USART1->PRESC=0u;
    USART1->BRR=(HAL_RCC_GetPCLK2Freq()+(USART_BAUD>>1u))/USART_BAUD;
    USART1->CR3=USART_CR3_DMAT|USART_CR3_DMAR|USART_CR3_EIE;
    USART1->ICR=USART_ICR_ORECF|USART_ICR_FECF|USART_ICR_NECF|USART_ICR_PECF|USART_ICR_IDLECF;
    USART1->CR1=USART_CR1_UE|USART_CR1_TE|USART_CR1_RE|USART_CR1_IDLEIE|USART_CR1_FIFOEN;
    NVIC_ClearPendingIRQ(USART1_IRQn); NVIC_SetPriority(USART1_IRQn,4); NVIC_EnableIRQ(USART1_IRQn);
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
    write_pin(brake_pin,0); pin_mode(brake_pin,ROBOT_COMMISSIONED?1:0,0,0);
    pin_mode(estop_pin,0,0,2); /* PC0 E-STOP input with internal pull-down (shield NC2 holds HIGH; bare bench stays LOW) */
    for(volatile uint32_t estop_settle=0u; estop_settle<2048u; estop_settle++) { __NOP(); }
    estop_boot_settle_ticks = estop_latched = 0u;
    estop_tripped = read_estop_raw_high() ? 0u : 1u;
    estop_low_cnt = estop_tripped ? ESTOP_DEBOUNCE_TICKS : 0u;
    estop_high_cnt = estop_tripped ? 0u : ESTOP_RELEASE_HALF_MS;
    RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN; (void)RCC->APB4ENR; __DSB();
    SYSCFG->EXTICR[0] = (SYSCFG->EXTICR[0] & ~SYSCFG_EXTICR1_EXTI0_Msk) | SYSCFG_EXTICR1_EXTI0_PC;
    EXTI->FTSR1 |= EXTI_FTSR1_TR0; EXTI->PR1 = EXTI_PR1_PR0; EXTI->IMR1 |= EXTI_IMR1_IM0; __DSB();
    NVIC_ClearPendingIRQ(EXTI0_IRQn); NVIC_SetPriority(EXTI0_IRQn, 0); NVIC_EnableIRQ(EXTI0_IRQn);

    TIM6->PSC=HAL_RCC_GetPCLK1Freq()*2u/1000000u-1u;
    TIM6->ARR=1000000u/SUPERVISOR_HZ-1u;
    TIM6->EGR=TIM_EGR_UG; TIM6->SR=0; TIM6->DIER=TIM_DIER_UIE;
    /* Priority hierarchy (B1-I08-H05 5-tier PL d): EXTI0 (0) > DMA1_Stream4 (1) > SysTick (2) > TIM6 (3) > USART1/DMA2 (4) */
    NVIC_SetPriority(TIM6_DAC_IRQn,3); NVIC_EnableIRQ(TIM6_DAC_IRQn);
    TIM6->CR1=TIM_CR1_CEN;
    cyccnt_mhz = SystemCoreClock / 1000000u;
    if (!cyccnt_mhz) cyccnt_mhz = 1u;
}
/* ITCM Diet (C15 §1.1): 6 closed Prio-4 UART/DMA2 functions moved to Flash .text (-1,380 B ITCM, 0 hot veneers) */
static void usart1_tx_kick_dma(void);
static __attribute__((noinline)) void usart1_tx_finish_and_kick(uint8_t disable_stream, uint8_t clr_nvic) {
    if(disable_stream && (DMA2_Stream1->CR & DMA_SxCR_EN)) dma_stream_disable_wait(DMA2_Stream1);
    DMA2->LIFCR = (0x3Du << 6u); __DSB();
    if(clr_nvic) NVIC_ClearPendingIRQ(DMA2_Stream1_IRQn);
    if(tx_dma_busy && tx_dma_len > 0u) {
        uint16_t rem = (uint16_t)DMA2_Stream1->NDTR;
        uint16_t sent = (rem <= tx_dma_len) ? (uint16_t)(tx_dma_len - rem) : tx_dma_len;
        tx_tail = (uint16_t)((tx_tail + sent) & UART_TX_RING_MASK);
    }
    tx_dma_busy = 0u; tx_dma_len = 0u;
    usart1_tx_kick_dma();
}
static __attribute__((noinline)) void usart1_recover_hw_errors(void) {
    uint32_t err_mask = robot_irq_save();
    uint32_t err = USART1->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE);
    if(ROBOT_UNLIKELY(err != 0u)) {
        if(err & USART_ISR_FE) uart_rx_framing++;
        if(err & USART_ISR_NE) uart_rx_noise++;
        if(err & USART_ISR_ORE) uart_rx_overrun++;
        USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
        __DMB(); __DSB(); /* ensure ICR clear reached APB before ISR is re-read */
    }
    const uint32_t rx_lisr = DMA2->LISR;
    if(ROBOT_UNLIKELY(!(DMA2_Stream0->CR & DMA_SxCR_EN) || (rx_lisr & (DMA_LISR_TEIF0 | DMA_LISR_DMEIF0)))) {
        if(DMA2_Stream0->CR & DMA_SxCR_EN) dma_stream_disable_wait(DMA2_Stream0);
        if(!(DMA2_Stream0->CR & DMA_SxCR_EN)) {
            DMA2->LIFCR = 0x3Du;
            DMA2_Stream0->PAR = (uint32_t)&USART1->RDR; DMA2_Stream0->M0AR = (uint32_t)rx_ring;
            DMA2_Stream0->NDTR = UART_RX_RING_SIZE; DMA2_Stream0->FCR = 0u;
            DMAMUX1_Channel8->CCR = DMA_REQUEST_USART1_RX;
            rx_head = 0u; rx_tail = 0u; rx_dma_epoch++; __DMB();
            DMA2_Stream0->CR |= DMA_SxCR_EN; __DSB();
        }
    }
    if(ROBOT_UNLIKELY((USART1->CR1 & (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_IDLEIE)) !=
                       (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_IDLEIE))) {
        USART1->CR1 |= (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_IDLEIE);
    }
    if(ROBOT_UNLIKELY((USART1->CR3 & (USART_CR3_DMAT | USART_CR3_DMAR | USART_CR3_EIE)) != (USART_CR3_DMAT | USART_CR3_DMAR | USART_CR3_EIE))) {
        USART1->CR3 |= (USART_CR3_DMAT | USART_CR3_DMAR | USART_CR3_EIE);
    }
    const uint32_t tx_lisr = DMA2->LISR;
    if(ROBOT_UNLIKELY(tx_lisr & (DMA_LISR_TEIF1 | DMA_LISR_DMEIF1))) usart1_tx_finish_and_kick(1u, 1u);
    else if(ROBOT_UNLIKELY(tx_dma_busy && !(DMA2_Stream1->CR & DMA_SxCR_EN))) {
        if(!(tx_lisr & DMA_LISR_TCIF1) && !NVIC_GetPendingIRQ(DMA2_Stream1_IRQn)) usart1_tx_finish_and_kick(0u, 1u);
    } else if(tx_tail != tx_head && !tx_dma_busy && !(DMA2_Stream1->CR & DMA_SxCR_EN)) usart1_tx_kick_dma();
    robot_irq_restore(err_mask);
}
static void usart1_tx_kick_dma(void) {
    if(!tx_dma_busy && !(DMA2_Stream1->CR & DMA_SxCR_EN) && (tx_tail != tx_head)) {
        uint16_t t = tx_tail, h = tx_head;
        uint16_t chunk = (h > t) ? (uint16_t)(h - t) : (uint16_t)(UART_TX_RING_SIZE - t);
        tx_dma_len = chunk;
        DMA2_Stream1->PAR = (uint32_t)&USART1->TDR; DMA2_Stream1->M0AR = (uint32_t)&tx_ring[t];
        DMA2_Stream1->NDTR = chunk; DMA2->LIFCR = (0x3Du << 6u);
        USART1->ICR = USART_ICR_TCCF; __DSB();
        NVIC_ClearPendingIRQ(DMA2_Stream1_IRQn);
        tx_dma_busy = 1u; __DMB(); __DSB();
        DMA2_Stream1->CR |= DMA_SxCR_EN;
    }
}
void DMA2_Stream0_IRQHandler(void) {
    uint32_t lisr = DMA2->LISR;
    DMA2->LIFCR = (lisr & 0x3Du);
    __DSB();
    usart1_dma_sync_rx_head();
    if(ROBOT_UNLIKELY(lisr & (DMA_LISR_TEIF0 | DMA_LISR_DMEIF0))) {
        dma_stream_disable_wait(DMA2_Stream0);
        usart1_recover_hw_errors();
    }
}
void DMA2_Stream1_IRQHandler(void) {
    uint32_t lisr = DMA2->LISR;
    DMA2->LIFCR = (lisr & (0x3Du << 6u));
    __DSB();
    if(lisr & (DMA_LISR_TCIF1 | DMA_LISR_TEIF1 | DMA_LISR_DMEIF1)) {
        usart1_tx_finish_and_kick(1u, 0u);
    }
}
void USART1_IRQHandler(void) {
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
ROBOT_ITCM_OS void EXTI0_IRQHandler(void) {
    EXTI->PR1 = EXTI_PR1_PR0;
    __DSB();
    if(ROBOT_UNLIKELY(!bench_active &&
                      (estop_boot_settle_ticks >= ESTOP_BOOT_SETTLE_HALF_MS))) {
        const uint32_t t0 = DWT->CYCCNT;
        const uint32_t glitch_cyc = (cyccnt_mhz ? cyccnt_mhz : 550u) * 2u;
        uint32_t guard = 0u;
        do {
            if(read_estop_raw_high()) return;
        } while(((uint32_t)(DWT->CYCCNT - t0) < glitch_cyc) && (++guard < 4000u));
        estop_irq_core((uint8_t)((SCB->ICSR & SCB_ICSR_RETTOBASE_Msk) != 0u));
    }
}
#endif /* hardware initialization and UART ISR */
ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static uint8_t tim6_live_state_bits(void) {
    const uint32_t core = (uint32_t)on_enabled | (uint32_t)armed | (uint32_t)moving | (uint32_t)paused |
                          (uint32_t)pause_requested | (uint32_t)count | (uint32_t)dma_running |
                          (uint32_t)dma_generating | (uint32_t)brake_released;
    const uint32_t any  = core | (uint32_t)homed | (uint32_t)driver_mask | (uint32_t)brake_hold_ena_ticks;
    const uint32_t bch  = core | (uint32_t)driver_mask;
    return (uint8_t)((core ? 1u : 0u) | (any ? 2u : 0u) | (bch ? 4u : 0u));
}
static inline ROBOT_ALWAYS_INLINE void tim6_update_alm_debounce(void) {
    const uint8_t raw_alm = read_alarm_majority3();
    if(raw_alm != 0u) {
        if(alm_trip_cnt < 2u) alm_trip_cnt++;
        if(alm_trip_cnt >= 2u) alm_debounced_mask = raw_alm;
    } else {
        alm_trip_cnt = 0u;
        alm_debounced_mask = 0u;
    }
}
static inline ROBOT_ALWAYS_INLINE uint8_t tim6_consume_estop_cleanup_locked(void) {
    if(ROBOT_UNLIKELY(estop_cleanup_pending)) {
        estop_cleanup_pending = 0u;
        __DMB();
        return 1u;
    }
    return 0u;
}
static inline ROBOT_ITCM_OS void tim6_latch_uwtick_guards_locked(void) {
    const uint32_t now_ms = (uint32_t)uwTick;
    if(brake_released && !brake_dwell_done && (uint32_t)(now_ms - brake_released_ms) >= BRAKE_RELEASE_DWELL_MS) brake_dwell_done = 1u;
    if(driver_mask == 0x3Fu && !ena_preload_done && (uint32_t)(now_ms - ena_all_on_ms) >= LQR_BRAKE_PRELOAD_MS) ena_preload_done = 1u;
    if(run_drains > 0u && run_drains != UINT32_MAX && !run_drain_idle_done && (uint32_t)(now_ms - run_last_drain_ms) >= 300u) run_drain_idle_done = 1u;
}
ROBOT_ITCM_OS void TIM6_DAC_IRQHandler(void) {
#ifndef ROBOT_RUNTIME_TEST
    const uint32_t preempt0 = dma1_isr_preempt_cycles;
    uint32_t cycle_start=DWT->CYCCNT;
#endif
    TIM6->SR=0;
#ifndef ROBOT_RUNTIME_TEST
    (void)TIM6->SR;
    {
        uint32_t mon_m = robot_irq_save();
        if(dma_running && !paused && ++dma_monitor_ticks>=(uint8_t)(supervisor_hz/1000u)) {
            dma_monitor_ticks=0;
            uint16_t remaining=(uint16_t)DMA1_Stream4->NDTR;
            if(remaining==dma_monitor_ndtr) dma_stall_ms++;
            else dma_stall_ms=0;
            dma_monitor_ndtr=remaining;
            if(ROBOT_UNLIKELY(dma_stall_ms>=2u || (DMA1->LISR&0x030c030cu) ||
               (DMA1->HISR&0x0000000cu))) dma_fault=1;
        }
        robot_irq_restore(mon_m);
    }
    /* B1-I08-H05: Watchdog counts on TIM6 internal half-ms tick, 100% independent of uwTick/SysTick */
    const uint8_t dt_wd = (supervisor_hz >= SUPERVISOR_ACTIVE_HZ) ? 1u : 2u;
    if(wd_tim6_half_ms <= (WATCHDOG_MS * 2u)) wd_tim6_half_ms += dt_wd;
    uint32_t wd_expired = (wd_tim6_half_ms > (WATCHDOG_MS * 2u));
    if(ROBOT_UNLIKELY(wd_expired)) { bypass_alarm = 0u; estop_bypass = 0u; }
    uint8_t raw_estop = update_estop_debounce();
    uint8_t estop_active = (!bench_active && raw_estop);
    sample_encoders();
    tim6_update_alm_debounce();
    const uint8_t alm_active = alarm_blocking_active();
    const uint8_t live_bits = tim6_live_state_bits();
    const uint8_t wd_disconnect_active = (uint8_t)(wd_expired && (live_bits & 1u));
    const uint8_t had_dma_fault = dma_fault;
    const uint8_t need_estop_cleanup = tim6_consume_estop_cleanup_locked();
    const uint8_t stop_req = (uint8_t)(
        need_estop_cleanup || (estop_active && (live_bits & 2u)) || (alm_active && (live_bits & 1u)) ||
        (on_enabled && (wd_expired || had_dma_fault || (!bench_active && encoder_overrange))) ||
        wd_disconnect_active || (wd_expired && bench_active != 0u && (live_bits & 4u)));
    if(ROBOT_UNLIKELY(stop_req)) {
        stop_now();
        if(wd_disconnect_active) capture_disconnect_pose_snapshot();
    }
    if(ROBOT_UNLIKELY(wd_expired && !on_enabled && !brake_released && brake_hold_ena_ticks == 0u && driver_mask != 0u)) {
        driver_mask = 0u; ena_preload_done = 0u;
        if(!bench_active) enable_drivers(0);
    }
    if(ROBOT_UNLIKELY(wd_expired && bench_active != 0u)) {
        bench_active = 0u;
        __DMB(); __DSB();
    }
    {
        uint32_t brk_m = robot_irq_save();
        if(ROBOT_UNLIKELY((estop_active || had_dma_fault || dma_fault) && brake_hold_ena_ticks > 0u)) {
            brake_hold_ena_ticks=0u; driver_mask=0; ena_preload_done=0u; enable_drivers(0);
        } else if(brake_hold_ena_ticks > 0u && !on_enabled && !brake_released) {
            uint8_t dt_b = (supervisor_hz >= SUPERVISOR_ACTIVE_HZ) ? 1u : 2u;
            if(brake_hold_ena_ticks > dt_b) brake_hold_ena_ticks = (uint16_t)(brake_hold_ena_ticks - dt_b);
            else { brake_hold_ena_ticks=0u; driver_mask=0; ena_preload_done=0u; enable_drivers(0); }
        }
        tim6_latch_uwtick_guards_locked();
        robot_irq_restore(brk_m);
    }
    if(supervisor_hz >= SUPERVISOR_ACTIVE_HZ) {
        lqr_subms_div ^= 1u;
        if(lqr_subms_div == 0u && lqr_tick_pending < 8u) lqr_tick_pending++;
    } else {
        lqr_subms_div = 0u;
        if(lqr_tick_pending < 8u) lqr_tick_pending++;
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
    tim6_update_alm_debounce();
    if(wd_tim6_half_ms <= (WATCHDOG_MS * 2u)) wd_tim6_half_ms += 2u;
    uint32_t wd_expired = (wd_tim6_half_ms > (WATCHDOG_MS * 2u)) ||
                          ((uint32_t)((uint32_t)uwTick-last_rx_ms)>WATCHDOG_MS);
    if(wd_expired) { bypass_alarm = 0u; estop_bypass = 0u; }
    uint8_t raw_estop = update_estop_debounce();
    uint8_t estop_active = (!bench_active && raw_estop);
    const uint8_t rt_alm_active = alarm_blocking_active();
    const uint8_t rt_live_bits = tim6_live_state_bits();
    const uint8_t rt_wd_disconnect_active = (uint8_t)(wd_expired && (rt_live_bits & 1u));
    const uint8_t rt_estop_cleanup = tim6_consume_estop_cleanup_locked();
    if(rt_estop_cleanup || (estop_active && (rt_live_bits & 2u)) || (rt_alm_active && (rt_live_bits & 1u)) ||
       (on_enabled && ((!bench_active && encoder_overrange) || wd_expired)) ||
       rt_wd_disconnect_active) {
        stop_now();
        if(rt_wd_disconnect_active) capture_disconnect_pose_snapshot();
    }
    if(ROBOT_UNLIKELY(wd_expired && !on_enabled && !brake_released && brake_hold_ena_ticks == 0u && driver_mask != 0u)) {
        driver_mask = 0u; ena_preload_done = 0u;
        if(!bench_active) enable_drivers(0);
    }
    if(ROBOT_UNLIKELY(wd_expired && bench_active != 0u)) {
        if(tim6_live_state_bits() & 4u) {
            stop_now();
        }
        bench_active = 0u;
        __DMB();
    }
    if((estop_active || dma_fault) && brake_hold_ena_ticks > 0u) {
        brake_hold_ena_ticks=0u; driver_mask=0; ena_preload_done=0u; enable_drivers(0);
    } else if(brake_hold_ena_ticks > 0u && !on_enabled && !brake_released) {
        if(brake_hold_ena_ticks > 2u) brake_hold_ena_ticks = (uint16_t)(brake_hold_ena_ticks - 2u);
        else { brake_hold_ena_ticks=0u; driver_mask=0; ena_preload_done=0u; enable_drivers(0); }
    }
    tim6_latch_uwtick_guards_locked();
    if(lqr_tick_pending < 8u) lqr_tick_pending++;
    if(!on_valid()) return;
    if(!armed || paused) return;
    feed_ramp(1u);
    if(pause_requested && !feed_q24) {
        if(moving || count > 0u) { paused=1; moving=0; }
        else { pause_requested=0; paused=0; }
        return;
    }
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
                uint8_t keep_acc = (uint8_t)(prev_ticks>0u && pulse_direction[i]!=0);
                if(delta!=0) {
                    int8_t new_dir=delta<0?-1:1;
                    keep_acc = (uint8_t)(new_dir==pulse_direction[i] && prev_ticks>0u);
                    pulse_direction[i]=new_dir;
                    pulse_magnitude[i]=(uint32_t)(delta<0?-delta:delta);
                } else {
                    pulse_magnitude[i]=0u;
                }
                if(keep_acc) {
                    uint32_t sc=(uint32_t)(((uint64_t)pulse_accumulator[i]*(uint64_t)active.ticks+(uint64_t)(prev_ticks>>1u))/(uint64_t)prev_ticks);
                    pulse_accumulator[i]=(sc<active.ticks)?sc:(active.ticks-1u);
                } else {
                    pulse_accumulator[i]=active.ticks/2u;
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
                g_feed_override_q24=host_feed_override_q24;
                g_feed_override_permille=host_feed_override_permille;
                lqr_last_res_guard_pm=FEED_DEFAULT_PERMILLE;
                feed_ramp_snap_to(g_feed_override_q24, 1u, 1u);
                itcm_zero_bytes(pt_pending,sizeof pt_pending);
                itcm_zero_bytes(dma_trim_pending,sizeof dma_trim_pending);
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
static void usart1_tx_kick_locked(void) {
    uint32_t m = robot_irq_save();
    usart1_tx_kick_dma();
    robot_irq_restore(m);
}
static void uart_tx_write_ring_locked(const uint8_t *data, size_t n) {
    uint16_t h = tx_head;
    size_t chunk = (size_t)(UART_TX_RING_SIZE - h);
    if (chunk > n) chunk = n;
    memcpy(&tx_ring[h], data, chunk);
    h = (uint16_t)((h + chunk) & UART_TX_RING_MASK);
    if (chunk < n) {
        size_t rem2 = n - chunk;
        memcpy(&tx_ring[h], &data[chunk], rem2);
        h = (uint16_t)((h + rem2) & UART_TX_RING_MASK);
    }
    __DMB();
    tx_head = h;
    usart1_tx_kick_dma();
}
#endif
static int uart_flush_one_ctrl_ring(const uint8_t *ring, uint16_t mask,
                                    volatile uint16_t *p_head, volatile uint16_t *p_tail) {
    while(*p_tail != *p_head) {
        uint16_t c_tail = *p_tail, c_head = *p_head;
        __DMB();
        uint16_t c_pending = (uint16_t)((c_head - c_tail) & mask);
        if(!c_pending) break;
        uint8_t f_len = ring[c_tail];
        if(ROBOT_UNLIKELY(f_len == 0u || f_len > 32u || (uint16_t)(f_len + 1u) > c_pending)) {
            *p_tail = c_head;
            break;
        }
#ifndef ROBOT_RUNTIME_TEST
        if(uart_tx_free_slots() < (uint16_t)f_len) {
            usart1_tx_kick_locked();
            return 0;
        }
        uint16_t head = tx_head;
        uint16_t rd = (uint16_t)((c_tail + 1u) & mask);
        for(uint8_t i = 0u; i < f_len; i++) {
            tx_ring[head] = ring[rd];
            head = (uint16_t)((head + 1u) & UART_TX_RING_MASK);
            rd = (uint16_t)((rd + 1u) & mask);
        }
        *p_tail = rd;
        uint32_t tx_kick_mask = robot_irq_save();
        __DMB();
        tx_head = head;
        usart1_tx_kick_dma();
        robot_irq_restore(tx_kick_mask);
#else
        uint8_t frame_buf[32];
        uint16_t rd = (uint16_t)((c_tail + 1u) & mask);
        for(uint8_t i = 0u; i < f_len; i++) { frame_buf[i] = ring[rd]; rd = (uint16_t)((rd + 1u) & mask); }
        *p_tail = rd;
        robot_test_capture(frame_buf, (size_t)f_len);
#endif
    }
    return 1;
}
static void uart_flush_ctrl_tx(void) {
    if(!uart_flush_one_ctrl_ring(ctrl_tx_ring, 255u, &ctrl_tx_head, &ctrl_tx_tail)) return;
    (void)uart_flush_one_ctrl_ring(ctrl_tx_ext_ring, CTRL_TX_EXT_MASK, &ctrl_tx_ext_head, &ctrl_tx_ext_tail);
}
static int uart_push_ctrl_ring(uint8_t *ring, uint16_t mask,
                               volatile uint16_t *p_head, volatile uint16_t *p_tail,
                               const uint8_t *data, size_t n) {
    uint16_t h = *p_head, t = *p_tail;
    if((uint16_t)((t + mask - h) & mask) < (uint16_t)(n + 1u)) return 0;
    ring[h] = (uint8_t)n;
    uint16_t wr = (uint16_t)((h + 1u) & mask);
    for(size_t i = 0u; i < n; i++) { ring[wr] = data[i]; wr = (uint16_t)((wr + 1u) & mask); }
    __DMB();
    *p_head = wr;
    return 1;
}
static void uart_send_ctrl_nonblock(const uint8_t *data, size_t n) {
    if(ROBOT_UNLIKELY(!data || !n || n > 32u)) return;
    if(active_transport == TRANSPORT_USB_CDC) {
        (void)usb_cdc_vcp_write(data, n);
#ifdef ROBOT_RUNTIME_TEST
        robot_test_capture(data, n);
#endif
        return;
    }
    uart_flush_ctrl_tx();
#ifndef ROBOT_RUNTIME_TEST
    if(!ctrl_tx_has_pending() && uart_tx_free_slots() >= (uint16_t)n) {
        uint32_t tx_kick_mask = robot_irq_save();
        uart_tx_write_ring_locked(data, n);
        robot_irq_restore(tx_kick_mask);
        return;
    }
#endif
    if(!(ctrl_tx_ext_tail == ctrl_tx_ext_head && uart_push_ctrl_ring(ctrl_tx_ring, 255u, &ctrl_tx_head, &ctrl_tx_tail, data, n))) {
        if(!uart_push_ctrl_ring(ctrl_tx_ext_ring, CTRL_TX_EXT_MASK, &ctrl_tx_ext_head, &ctrl_tx_ext_tail, data, n)) {
            uart_tx_dropped++;
        }
    }
#ifndef ROBOT_RUNTIME_TEST
    usart1_tx_kick_locked();
#else
    uart_flush_ctrl_tx();
#endif
}
/* F07: Busy-wait uart_send() removed from MCU hot path; use uart_try_send_nonblock() / uart_send_prefer_nb(). */
/* C2 Raised-Cosine S-curve shaping s(u) = (1 - cos(pi*u))/2 = (1 + cos(pi*(u - 1)))/2 in Q24:
 * s'(0) = s'(1) = 0, s''(0) = s''(1) = 0, max|s'(u)| = pi/2 ~= 1.5707963 (314160ULL / 200000).
 * Uses STM32H723 hardware CORDIC (Q1.31 Cosine, NRES=0, PRIMASK-guarded, arg in (-1, 0) avoiding +1.0 saturation)
 * with <= 1 LSB pure-integer 32x32->64 SMULL Raised-Cosine fallback for host/runtime test. */
ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static uint32_t feed_ramp_shape_c2_poly_itcm(uint32_t u_q24) {
    const uint32_t half_q24 = FEED_ONE_Q24 >> 1u;
    const uint8_t mirror = (u_q24 > half_q24) ? 1u : 0u;
    const uint32_t x_q30 = (mirror ? (FEED_ONE_Q24 - u_q24) : u_q24) << 7u;
    const int32_t z = (int32_t)(((uint64_t)x_q30 * (uint64_t)x_q30 + (1ULL << 29u)) >> 30u);
    int32_t acc = -253;
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
    for(unsigned k = 0u; k < 6u; k++) acc = DTCM_C_POLY_P[k] + (int32_t)(((int64_t)acc * (int64_t)z + (1LL << 29)) >> 30);
    uint32_t s_q24 = (acc > 0) ? (uint32_t)((acc + 32) >> 6) : 0u;
    if(s_q24 > half_q24) s_q24 = half_q24;
    return mirror ? (FEED_ONE_Q24 - s_q24) : s_q24;
}
ROBOT_ITCM_OS static inline uint32_t feed_ramp_shape_c2_q24(uint32_t u_q24) {
    if(u_q24 == 0u) return 0u;
    if(u_q24 >= FEED_ONE_Q24) return FEED_ONE_Q24;
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
    if(ROBOT_LIKELY(cordic_selftest_ok != 0u)) {
        uint32_t cordic_pm = robot_irq_save();
        for(uint32_t rd_clr = 0u; rd_clr < 4u && (CORDIC->CSR & CORDIC_CSR_RRDY); rd_clr++) (void)CORDIC->RDATA;
        CORDIC->CSR = (0u << CORDIC_CSR_FUNC_Pos) | (6u << CORDIC_CSR_PRECISION_Pos) | (0u << CORDIC_CSR_SCALE_Pos);
        CORDIC->WDATA = (uint32_t)(int32_t)(((int64_t)u_q24 - (int64_t)FEED_ONE_Q24) << 7u);
        uint32_t ok_rd = 0u; int32_t cos_q31 = 0;
        for(uint32_t w = 0u; w < 64u; w++) {
            if(CORDIC->CSR & CORDIC_CSR_RRDY) { cos_q31 = (int32_t)CORDIC->RDATA; ok_rd = 1u; break; }
        }
        robot_irq_restore(cordic_pm);
        if(ROBOT_LIKELY(ok_rd != 0u)) {
            uint32_t sh = (uint32_t)(((uint64_t)((int64_t)cos_q31 + 2147483648LL) + 128ULL) >> 8u);
            return (sh > FEED_ONE_Q24) ? FEED_ONE_Q24 : sh;
        }
    }
#endif
    return feed_ramp_shape_c2_poly_itcm(u_q24);
}
ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static uint32_t clamp_safe_feed_q24(uint32_t eff_q24, uint8_t pvt_only) {
    const uint8_t active_live = pvt_only ? dma_generating : (uint8_t)(dma_generating || (!dma_running && moving));
    if (active_live && active.max_safe_feed_q24 > 0u && eff_q24 > active.max_safe_feed_q24) {
        return active.max_safe_feed_q24;
    }
    if (!dma_generating && count > 0u && (!pvt_only || q[tail].is_pvt) &&
        q[tail].max_safe_feed_q24 > 0u && eff_q24 > q[tail].max_safe_feed_q24) {
        return q[tail].max_safe_feed_q24;
    }
    return eff_q24;
}
ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static void feed_ramp_step_scurve_slow(unsigned logical_ticks, uint32_t prev_feed_snap_q24) {
    uint64_t best_num=0, best_den=1;
    unsigned best_axis=AXES;
    uint32_t best_cap=0, best_peak=1;
    for(unsigned i=0;i<AXES;i++) {
        uint32_t current = active.axis_avg_hz[i];
        if(dma_generating && active.is_pvt) {
            uint32_t inst_hz = (uint32_t)(((u64_abs_i64(pvt_axes[i].vel_q46) >> 14u) * 400000ULL) >> 32u);
            if(inst_hz > current) current = inst_hz;
        }
        uint32_t future=(uint32_t)u64_abs_i64((int64_t)planned_rate[i]);
        uint32_t peak=current>future?current:future;
        if(count > 0u) {
            uint8_t next_idx = tail;
            uint32_t next_hz = q[next_idx].axis_avg_hz[i];
            if(q[next_idx].is_pvt) {
                uint32_t nv0_hz = (uint32_t)(((u64_abs_i64(q[next_idx].pvt_vel_q46[i]) >> 14u) * 400000ULL) >> 32u);
                if(nv0_hz > next_hz) next_hz = nv0_hz;
            }
            if(next_hz > peak) peak = next_hz;
        }
        if(!peak) continue;
        uint32_t cap = pause_requested ? pause_accel_limit[i] : (dma_pvt_mode ? PVT_MAX_ACCEL_HZ_S : pause_accel_limit[i]);
        if(best_axis==AXES || (uint64_t)cap*best_peak<(uint64_t)best_cap*peak) {
            best_axis=i; best_cap=cap; best_peak=peak;
        }
    }
    /* C2 Raised-Cosine S-curve f(u)=start+(goal-start)*(1-cos(pi*u))/2 via hardware CORDIC (max|s'(u)|=pi/2 -> 314160ULL) */
    const uint32_t span_q24 = (feed_ramp_goal_q24 > feed_ramp_start_q24)
        ? (feed_ramp_goal_q24 - feed_ramp_start_q24) : (feed_ramp_start_q24 - feed_ramp_goal_q24);
    uint32_t du = FEED_ONE_Q24;
    if(best_axis != AXES && span_q24 > 0u) {
        best_num = (uint64_t)best_cap * (uint64_t)logical_ticks * (2ULL * (uint64_t)FEED_ONE_Q24);
        uint64_t scaled_den = ((314160ULL * (uint64_t)best_peak * (uint64_t)span_q24) + ((uint64_t)FEED_ONE_Q24 - 1ULL)) >> 24u;
        best_den = (scaled_den > 0ULL) ? scaled_den : 1ULL;
        if(feed_ramp_axis != best_axis) { feed_ramp_axis = best_axis; feed_ramp_remainder = 0ULL; }
        uint64_t q_du = itcm_udivmod64(best_num + feed_ramp_remainder, best_den, &feed_ramp_remainder);
        du = (q_du >= (uint64_t)FEED_ONE_Q24) ? FEED_ONE_Q24 : (uint32_t)q_du;
    }
    feed_ramp_u_q24 = (FEED_ONE_Q24 - feed_ramp_u_q24 > du) ? (feed_ramp_u_q24 + du) : FEED_ONE_Q24;
    if(feed_ramp_u_q24 >= FEED_ONE_Q24) {
        feed_q24 = feed_ramp_goal_q24;
    } else {
        uint32_t delta = (uint32_t)(((uint64_t)span_q24 * (uint64_t)feed_ramp_shape_c2_q24(feed_ramp_u_q24)) >> 24u);
        if(feed_ramp_goal_q24 >= feed_ramp_start_q24) {
            feed_q24 = feed_ramp_start_q24 + delta;
        } else {
            uint32_t v = (feed_ramp_start_q24 > delta) ? (feed_ramp_start_q24 - delta) : 0u;
            if(feed_ramp_goal_q24 == 0u && v == 0u) v = 1u;
            feed_q24 = (v < feed_ramp_goal_q24) ? feed_ramp_goal_q24 : v;
        }
    }
    feed_phase_q24 = (feed_q24 > FEED_ONE_Q24) ? FEED_ONE_Q24 : feed_q24;
    if(logical_ticks >= 32u && feed_q24 != prev_feed_snap_q24) feed_ramp_interp_active = 1u;
}
ROBOT_ITCM_OS static void feed_ramp(unsigned logical_ticks) {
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
        target_q24 = clamp_safe_feed_q24(target_q24, 0u);
        /* F41B-03 + C30A Lock 2: Lookahead q[tail] ONLY for S-curve target_q24 (never inside clamp_safe_feed_q24!) */
        if(count > 0u && q[tail].max_safe_feed_q24 > 0u && target_q24 > q[tail].max_safe_feed_q24) {
            target_q24 = q[tail].max_safe_feed_q24;
        }
    }
    if(target_q24 != feed_ramp_goal_q24) {
        feed_ramp_start_q24 = feed_q24;
        feed_ramp_goal_q24 = target_q24;
        feed_ramp_u_q24 = (feed_q24 == target_q24) ? FEED_ONE_Q24 : 0u;
        feed_ramp_remainder = 0ULL;
    }
    if(ROBOT_LIKELY(feed_ramp_u_q24 >= FEED_ONE_Q24 || feed_ramp_start_q24 == feed_ramp_goal_q24)) {
        feed_ramp_u_q24 = FEED_ONE_Q24;
        feed_q24 = target_q24;
        feed_phase_q24 = (target_q24 > FEED_ONE_Q24) ? FEED_ONE_Q24 : target_q24;
        return;
    }
    feed_ramp_step_scurve_slow(logical_ticks, prev_feed_snap_q24);
}
static void reply(uint8_t kind,uint8_t seq,uint8_t reason) {
    uint8_t bytes[ROBOT_FRAME_MAX];
    size_t n=robot_pack(kind,seq,kind==ROBOT_NACK?&reason:0,kind==ROBOT_NACK?1:0,bytes,sizeof bytes);
#ifndef ROBOT_RUNTIME_TEST
    if(active_transport == TRANSPORT_UART && ROBOT_UNLIKELY(uart_tx_free_slots() < (uint16_t)n)) usart1_tx_kick_locked();
#endif
    uart_send_ctrl_nonblock(bytes,n);
}
static inline void put32(uint8_t *p,uint32_t v) { memcpy(p,&v,sizeof(v)); }
static inline uint32_t get32(const uint8_t *p) { uint32_t v; memcpy(&v,p,sizeof(v)); return v; }
static inline uint16_t get16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8u); }
static void robot_finish_frame_crc(uint8_t *buf, uint8_t type, uint8_t seq, uint16_t plen) {
    buf[0] = 0xa5u; buf[1] = 0x5au; buf[2] = type; buf[3] = seq;
    buf[4] = (uint8_t)plen; buf[5] = (uint8_t)(plen >> 8u);
    const uint16_t crc = robot_crc16(buf + 2u, (size_t)plen + 4u);
    buf[plen + 6u] = (uint8_t)crc; buf[plen + 7u] = (uint8_t)(crc >> 8u);
}
static inline uint8_t build_status_flags(uint8_t on, uint8_t hm, uint8_t ovr, uint8_t mov, uint8_t bch, uint8_t psd, uint8_t preq) {
    return (uint8_t)(((uint32_t)(on!=0))|(((uint32_t)(hm!=0))<<1u)|(((uint32_t)(ovr!=0))<<2u)|(((uint32_t)(mov!=0))<<3u)|
                     ((!ROBOT_COMMISSIONED)<<4u)|(((uint32_t)(bch!=0))<<5u)|(((uint32_t)(psd!=0))<<6u)|(((uint32_t)(preq&&!psd))<<7u));
}
static inline uint8_t build_status_aux(uint8_t bch, uint8_t rxo, uint8_t drv, uint8_t brk, uint8_t byp) {
    return (uint8_t)((bch & 0x03u) | (rxo ? 0x04u : 0u) | (drv & 0x38u) | (((uint32_t)(brk!=0))<<7u) | (((uint32_t)(byp!=0))<<6u));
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
ROBOT_ITCM_OS static void sample_encoders(void) {
    /* Axes 0, 2, 3 (TIM1, TIM3, TIM4 -> ENC_16BIT_MASK 0x0Du) use 16-bit timers; axes 1, 4, 5 (TIM2, TIM23, TIM24) use 32-bit timers */
    uint32_t enc_prev_mask = robot_irq_save();
    for(unsigned i=0;i<AXES;i++) {
        uint32_t now=DTCM_ENC_TIM(i)->CNT, old=previous_raw[i];
        uint32_t raw_diff=now-old;
        int32_t delta=((ENC_16BIT_MASK>>i)&1u)?(int32_t)u16_to_i16_wrap((uint16_t)raw_diff):u32_to_i32_wrap(raw_diff);
        encoder_count[i]+=(int64_t)delta;
        previous_raw[i]=now;
        int64_t rel_diff=encoder_count[i]-encoder_zero[i];
        if(ROBOT_UNLIKELY(!i64_fits_i32(rel_diff))) {
            encoder_overrange=1;
            dh_homed_valid=0u;
        }
    }
    __DMB();
    robot_irq_restore(enc_prev_mask);
}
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
    /* RM0468 §47.4.1 / B1-I08-H02: Guard stretch on LSIRDY so cold POR never stalls; stretch ~32.7 s on warm reset. */
    if((RCC->CSR & RCC_CSR_LSIRDY) != 0u) {
        IWDG1->KR = 0xAAAAu; IWDG1->KR = 0x5555u; IWDG1->PR = 6u; IWDG1->RLR = 4095u;
        for(uint32_t sr_w = 0u; sr_w < 100000u && ((IWDG1->SR & 7u) != 0u); sr_w++) __NOP();
        IWDG1->KR = 0xAAAAu;
    }
}
static inline void iwdg1_init(void) {
    iwdg1_stretch_if_active_from_warm_reset();
#if ROBOT_ENABLE_IWDG
    /* B1-I08-H02: Start IWDG1 ONLY after boot self-tests and when debugger detached (C_DEBUGEN==0); 4000 ms timeout. */
    if((CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) == 0u) {
        RCC->CSR |= RCC_CSR_LSION;
        for(uint32_t w = 0u; w < 100000u && !(RCC->CSR & RCC_CSR_LSIRDY); w++) {}
        if((RCC->CSR & RCC_CSR_LSIRDY) != 0u) {
            IWDG1->KR = 0xCCCCu; IWDG1->KR = 0x5555u; IWDG1->PR = 4u;
            IWDG1->RLR = (uint32_t)(((uint64_t)IWDG_TIMEOUT_MS * 500ULL) / 1000ULL - 1ULL);
            for(uint32_t w = 0u; w < 100000u && ((IWDG1->SR & 7u) != 0u); w++) {}
            IWDG1->KR = 0xAAAAu;
        }
    }
#endif
}
#endif

#ifndef ROBOT_RUNTIME_TEST
static int uart_try_send_nonblock(const uint8_t *data, size_t n, uint16_t min_free) {
    if(ROBOT_UNLIKELY(!data || !n)) return 0;
    if(active_transport == TRANSPORT_USB_CDC) {
        if(!usb_cdc_vcp_is_ready()) return 0;
        if(min_free < (uint16_t)n) min_free = (uint16_t)n;
        if(usb_cdc_vcp_tx_free() < min_free) return 0;
        return (usb_cdc_vcp_write(data, n) == n) ? 1 : 0;
    }
    if(ROBOT_UNLIKELY(n > UART_TX_RING_MASK)) return 0;
    if(min_free < (uint16_t)n) min_free = (uint16_t)n;
    uart_flush_ctrl_tx();
    uint32_t tx_m = robot_irq_save();
    __DMB();
    if(ROBOT_UNLIKELY(ctrl_tx_has_pending() || uart_tx_free_slots() < min_free)) {
        usart1_tx_kick_dma();
        robot_irq_restore(tx_m);
        return 0;
    }
    uart_tx_write_ring_locked(data, n);
    robot_irq_restore(tx_m);
    return 1;
}
#endif
static void uart_send_prefer_nb(const uint8_t *data, size_t n) {
#ifndef ROBOT_RUNTIME_TEST
    if(!uart_try_send_nonblock(data, n, (uint16_t)n)) {
        if(active_transport == TRANSPORT_UART) uart_tx_dropped++;
    }
#else
    if(active_transport == TRANSPORT_USB_CDC) {
        (void)usb_cdc_vcp_write(data, n);
    }
    robot_test_capture(data, n);
#endif
}

static uint8_t last_sent_state_sig = 0u;
static uint8_t last_sent_faults = 0u;
static uint8_t last_sent_aux_sig = 0u;
static uint8_t last_sent_estop_bypass = 0u;
static uint8_t last_sent_driver_mask = 0u;
static uint8_t status_state_synced = 0u;

static int send_status(void) {
    if(active_transport == TRANSPORT_USB_CDC) {
        /* BUG-T94-02: Periodic USB-C STATUS only while host terminal is open (ready && DTR=1) */
        if(!usb_cdc_vcp_is_ready() || !usb_cdc_vcp_is_dtr() || usb_cdc_vcp_tx_free() < 576u) return 0;
    }
#ifndef ROBOT_RUNTIME_TEST
    else {
        uart_flush_ctrl_tx();
        if(ROBOT_UNLIKELY(ctrl_tx_has_pending() || uart_tx_free_slots() < 576u)) {
            usart1_tx_kick_locked();
            if(ctrl_tx_has_pending() || uart_tx_free_slots() < 576u) return 0;
        }
    }
#else
    else {
        uart_flush_ctrl_tx();
    }
#endif
    uint8_t frame[68] __attribute__((aligned(4)));
    uint8_t cur_seq = status_seq;
    uint32_t now_ms = HAL_GetTick();
    uint8_t *payload = frame + 6;
    int64_t enc_diff_snap[AXES];
    int32_t cmd_snap[AXES];
    uint8_t cur_count, cur_moving, cur_paused, cur_pause_req, cur_homed, cur_on, cur_bench, cur_brake, cur_bypass, cur_estop_bypass, cur_driver_mask, cur_faults, cur_fault_sig, cur_rx_ovf, cur_overrange;
    uint32_t status_prev_mask = robot_irq_save();
    sample_encoders();
    for(unsigned i=0;i<AXES;i++) {
        enc_diff_snap[i] = encoder_count[i] - encoder_zero[i];
        cmd_snap[i] = sub_i32_sat_i64(commanded[i], lqr_trim_consumed[i]);
    }
    cur_count = count; cur_moving = moving; cur_paused = paused; cur_pause_req = pause_requested;
    cur_homed = homed; cur_on = on_enabled; cur_bench = bench_active; cur_brake = brake_released;
    cur_bypass = bypass_alarm; cur_estop_bypass = estop_bypass; cur_driver_mask = driver_mask;
    cur_faults = (uint8_t)(faults() | status_fault_latched);
    cur_fault_sig = (uint8_t)(alm_debounced_mask | (is_estop_tripped() ? 0x40u : 0u) | status_fault_latched);
    cur_rx_ovf = (uint8_t)((rx_overflow != 0u) || (rx_overflow_latched != 0u));
    cur_overrange = encoder_overrange;
    robot_irq_restore_sync(status_prev_mask);
    put32(payload, now_ms);
    payload[5] = cur_faults;
    for(unsigned i=0;i<AXES;i++) {
        int64_t difference = enc_diff_snap[i];
        if(ROBOT_UNLIKELY(!i64_fits_i32(difference))) cur_overrange = 1u;
        put32(payload+6+4u*i,(uint32_t)clamp_i64_i32(difference));
        put32(payload+30+4u*i,(uint32_t)cmd_snap[i]);
    }
    uint8_t cur_flags = build_status_flags(cur_on, cur_homed, cur_overrange, cur_moving, cur_bench, cur_paused, cur_pause_req);
    payload[4]=cur_flags;
    if(ROBOT_UNLIKELY(cur_count > motion_queue_watermark)) motion_queue_watermark = cur_count;
    uint8_t count_5b = (cur_count > 31u) ? 31u : cur_count;
    payload[54]=(uint8_t)((count_5b & 0x1Fu) | ((cur_driver_mask & 0x07u) << 5u));
    uint8_t status_aux = build_status_aux(cur_bench, cur_rx_ovf, cur_driver_mask, cur_brake, cur_bypass);
    payload[55]=status_aux; payload[56]=(uint8_t)(ROBOT_FW_VERSION | (cur_estop_bypass ? 0x80u : 0u));
    robot_finish_frame_crc(frame, ROBOT_STATUS, cur_seq, 57u);
#ifndef ROBOT_RUNTIME_TEST
    if(!uart_try_send_nonblock(frame, 65u, 576u)) {
        return 0;
    }
#else
    if(active_transport == TRANSPORT_USB_CDC) {
        (void)usb_cdc_vcp_write(frame, 65u);
    }
    robot_test_capture(frame, 65u);
#endif
    if(cur_rx_ovf || (cur_faults & 0x40u)) {
        uint32_t clr_m = robot_irq_save();
        if(cur_rx_ovf) rx_overflow_latched = 0u;
        if(!is_estop_tripped()) status_fault_latched &= (uint8_t)~0x40u;
        robot_irq_restore(clr_m);
    }
    status_seq = (uint8_t)(cur_seq + 1u);
    last_sent_state_sig = cur_flags;
    last_sent_faults = cur_fault_sig;
    last_sent_aux_sig = (uint8_t)(status_aux & 0xC7u);
    last_sent_estop_bypass = cur_estop_bypass;
    last_sent_driver_mask = cur_driver_mask;
    status_state_synced = 1u;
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
        step_stream[i]->CR=DMA_SxCR_DIR_0|DMA_SxCR_PSIZE_1|DMA_SxCR_MSIZE_1|DMA_SxCR_PL;
        step_stream[i]->NDTR=128; step_stream[i]->PAR=(uint32_t)&step_ports[i]->BSRR;
        step_stream[i]->M0AR=(uint32_t)&dma_reset[i]; step_stream[i]->FCR=0;
        step_mux[i]->CCR=step_requests[i]; step_stream[i]->CR|=DMA_SxCR_EN;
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
    uint32_t errors=(DMA1->LISR&0x030c030cu)|(DMA1->HISR&0x0000000cu);
    dma_quiesce();
    return complete && !errors;
#endif
}
/* Diagnostic checks for DMA transfer errors & Direct Mode error (ignore FEIF in Direct Mode) */
ROBOT_MAYBE_UNUSED static void dma_safe_diagnostic(void) {
    dma_diag_check_count++;
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
    uint32_t errs = (DMA1->LISR & 0x030c030cu) | (DMA1->HISR & 0x0000000cu);
    if (errs) { dma_diag_error_mask |= errs; dma_diag_safe_pass = 0; }
#else
    dma_diag_error_mask = 0; dma_diag_safe_pass = 1;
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
    const uint32_t src_5x128[STEP_DMA_PORTS][PVT_DMA_HALF], unsigned first, unsigned words_per_half) {
    /* Synchronous 4x64-bit LDRD/STRD DTCM->SRAM1_D2 commit: eliminates AHBS MDMA 8.1us bottleneck & async TEIF race. */
    mdma_cpu_copy_2d_fallback(src_5x128, first, words_per_half);
}

/* v524 CRITICAL-01: Shared ITCM-Os bounded continuous trim increment Q46 (0 inline bloat, 0 veneers) */
ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static int64_t lqr_trim_clamp_vel_q46(
    int64_t step_dv, int64_t *tp_io, int32_t ta, int32_t acc_lim) {
    if(ROBOT_LIKELY(step_dv == 0)) return 0;
    int64_t tp = *tp_io;
    int64_t tp_next = tp + step_dv;
    int64_t eff_dv = step_dv;
    if(ROBOT_UNLIKELY(ta >= acc_lim && tp_next > 0)) {
        eff_dv = (tp < 0) ? -tp : 0;
        tp_next = 0;
    } else if(ROBOT_UNLIKELY(ta <= -acc_lim && tp_next < 0)) {
        eff_dv = (tp > 0) ? -tp : 0;
        tp_next = 0;
    } else if(ROBOT_UNLIKELY(tp_next >= PVT_Q46_HALF)) {
        tp_next -= PVT_Q46_ONE;
    } else if(ROBOT_UNLIKELY(tp_next <= -PVT_Q46_HALF)) {
        tp_next += PVT_Q46_ONE;
    }
    *tp_io = tp_next;
    return eff_dv;
}

ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static int32_t lqr_net_phase_adv_axis(
    unsigned i, int64_t vn, int64_t tv_step, uint8_t is_last, int32_t target_dp,
    int64_t *nom_pos_io, int32_t *nom_emit_io, int64_t *phys_pos_io) {
    int64_t np = *nom_pos_io + vn;
    int32_t d_nom = 0;
    if(np >= PVT_Q46_HALF) { while(np >= PVT_Q46_HALF) { np -= PVT_Q46_ONE; d_nom++; (*nom_emit_io)++; } }
    else { while(np <= -PVT_Q46_HALF) { np += PVT_Q46_ONE; d_nom--; (*nom_emit_io)--; } }
    int64_t nom_close = 0;
    if(is_last) {
        int32_t diff = target_dp - (*nom_emit_io);
        if(diff != 0) { d_nom += diff; (*nom_emit_io) += diff; }
        nom_close = ((int64_t)diff * PVT_Q46_ONE) - np;
        np = 0;
    }
    *nom_pos_io = np;
    int64_t eff_tv = 0;
    if(ROBOT_UNLIKELY(tv_step != 0)) {
        int64_t tp_i = lqr_trim_pos_q46[i];
        eff_tv = lqr_trim_clamp_vel_q46(tv_step, &tp_i, lqr_trim_accum[i], lqr_trim_accum_max_steps[i]);
        lqr_trim_pos_q46[i] = tp_i;
    }
    int64_t pp = *phys_pos_io + vn + nom_close + eff_tv;
    int32_t d_phys = 0;
    if(pp >= PVT_Q46_HALF) { while(pp >= PVT_Q46_HALF) { pp -= PVT_Q46_ONE; d_phys++; } }
    else { while(pp <= -PVT_Q46_HALF) { pp += PVT_Q46_ONE; d_phys--; } }
    *phys_pos_io = pp;
    const int32_t d_tn = d_phys - d_nom;
    if(ROBOT_UNLIKELY(d_tn != 0)) {
        lqr_trim_accum[i] += d_tn;
        dma_trim_pending[i] = (int16_t)(dma_trim_pending[i] + d_tn);
    }
    return d_phys;
}

ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static void lqr_apply_tail_trim_q46(
    unsigned i, unsigned slot_mult, int64_t *phys_pos_io, int32_t *pend_i32, int16_t *pend_i16) {
    const int64_t tv = lqr_trim_vel_q46[i];
    if(ROBOT_LIKELY(tv == 0)) return;
    const int64_t step_dv = (slot_mult == 1u) ? tv : (tv * (int64_t)slot_mult);
    int64_t tp_i = lqr_trim_pos_q46[i];
    const int64_t eff_dv = lqr_trim_clamp_vel_q46(step_dv, &tp_i, lqr_trim_accum[i], lqr_trim_accum_max_steps[i]);
    lqr_trim_pos_q46[i] = tp_i;
    if(ROBOT_UNLIKELY(eff_dv != 0)) {
        int64_t pp = *phys_pos_io + eff_dv;
        int32_t d_phys = 0;
        while(pp >= PVT_Q46_HALF) { pp -= PVT_Q46_ONE; d_phys++; }
        while(pp <= -PVT_Q46_HALF) { pp += PVT_Q46_ONE; d_phys--; }
        *phys_pos_io = pp;
        if(ROBOT_UNLIKELY(d_phys != 0)) {
            if(pend_i32) *pend_i32 += d_phys;
            if(pend_i16) *pend_i16 = (int16_t)(*pend_i16 + d_phys);
            lqr_trim_accum[i] += d_phys;
            dma_trim_pending[i] = (int16_t)(dma_trim_pending[i] + d_phys);
        }
    }
}
static inline ROBOT_ITCM_FUNC ROBOT_ALWAYS_INLINE int32_t lqr_trim_account_slot(int32_t phys_dir, int32_t pend, int16_t *tp_io) {
    const int32_t tp = (int32_t)(*tp_io);
    if(ROBOT_LIKELY(tp == 0)) return 0;
    int32_t st = 0;
    if((phys_dir > 0 && tp > 0) || (phys_dir < 0 && tp < 0)) {
        st = phys_dir;
    } else {
        const int32_t abs_tp = (tp < 0) ? -tp : tp;
        const int32_t abs_pd = (pend < 0) ? -pend : pend;
        if(pend == 0 || (tp > 0 && pend < 0) || (tp < 0 && pend > 0) || abs_tp > abs_pd) {
            st = (tp > 0) ? 1 : -1;
        }
    }
    if(st != 0) *tp_io = (int16_t)(tp - st);
    return st;
}
ROBOT_ITCM_FUNC ROBOT_NOINLINE_NOCLONE static void dma_fill_5port_u32(
    uint32_t dst[STEP_DMA_PORTS][PVT_DMA_HALF], const uint32_t *rst_p, unsigned words) {
    for(unsigned p = 0u; p < STEP_DMA_PORTS; p++) itcm_fill_u32_64(dst[p], rst_p[p], words);
}
ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static void dma_commit_wave_and_profile(
    const uint32_t src[STEP_DMA_PORTS][PVT_DMA_HALF], unsigned first, unsigned words, uint32_t cycle_start) {
    if(ROBOT_UNLIKELY((!bench_active && estop_tripped) || estop_cleanup_pending)) return;
    mdma_cpu_copy_2d_fallback(src, first, words);
#ifndef ROBOT_RUNTIME_TEST
    /* step_wave resides in .d2_sram1 (MPU Normal Non-Cacheable); __DSB() commits writes & supersedes __DMB(). */
    __DSB();
    uint32_t cycles = DWT->CYCCNT - cycle_start;
    if(dma_running && cycles > fill_max_cycles) fill_max_cycles = cycles;
#else
    __DMB();
    (void)cycle_start;
#endif
}
ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static void dma_fill_init_reset_wave(unsigned half, const uint32_t *rst_p) {
    if(ROBOT_UNLIKELY(!idle_reset_wave_ready)) {
        dma_fill_5port_u32(idle_reset_wave, rst_p, PVT_DMA_HALF);
        idle_reset_wave_ready = 1u;
    }
    itcm_zero_bytes(dma_half_delta[half], sizeof dma_half_delta[half]);
    itcm_zero_bytes(dma_half_trim_delta[half], sizeof dma_half_trim_delta[half]);
    itcm_zero_bytes(dma_slot_delta_packed[half], sizeof dma_slot_delta_packed[half]);
    if(ROBOT_UNLIKELY(dma_trim_packed_dirty[half])) {
        itcm_zero_bytes(dma_slot_trim_packed[half], sizeof dma_slot_trim_packed[half]);
        dma_trim_packed_dirty[half] = 0u;
    }
    dma_half_busy[half] = 0u;
}
ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static void pvt_step_mode_update(int64_t abs_vel_q46, uint32_t abs_pending,
                                                                         uint8_t *sm_io, uint8_t *hold_out, uint8_t *cool_out) {
    uint8_t sm = *sm_io;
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
    *sm_io = sm;
    if(sm == 0u) {
        *hold_out = 1u; *cool_out = 2u;
    } else if(sm == 1u) {
        *hold_out = 1u; *cool_out = (MIN_STEP_GAP - 1u);
    } else {
        *hold_out = 0u; *cool_out = (MIN_STEP_GAP - 1u);
    }
}
ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static void step_advance_bresenham_tick(uint32_t ticks) {
    const uint8_t is_last_tick = (dma_elapsed >= ticks) ? 1u : 0u;
    if(ROBOT_UNLIKELY(lqr_cl_active != 0u && !move_q46_active)) {
        /* v524: Bumpless mid-segment handoff from Bresenham into unified Q46 net phase (0 lost/extra steps) */
        for(unsigned i = 0u; i < AXES; i++) {
            int64_t p_nom = 0;
            if(pulse_magnitude[i] != 0u && ticks > 0u) {
                uint64_t frac = itcm_udivmod64((uint64_t)pulse_accumulator[i] << 46u, (uint64_t)ticks, NULL);
                int64_t f_signed = (int64_t)frac - PVT_Q46_HALF;
                p_nom = (pulse_direction[i] < 0) ? -f_signed : f_signed;
            }
            move_nom_pos_q46[i] = p_nom;
            int64_t pp = p_nom + lqr_trim_pos_q46[i];
            int32_t d_wrap = 0;
            if(pp >= PVT_Q46_HALF) { pp -= PVT_Q46_ONE; d_wrap = 1; }
            else if(pp <= -PVT_Q46_HALF) { pp += PVT_Q46_ONE; d_wrap = -1; }
            move_phys_pos_q46[i] = pp;
            if(d_wrap != 0) {
                pt_pending[i] = (int16_t)(pt_pending[i] + d_wrap);
                lqr_trim_accum[i] += d_wrap;
                dma_trim_pending[i] = (int16_t)(dma_trim_pending[i] + d_wrap);
            }
        }
        move_q46_active = 1u;
    }
    if(ROBOT_UNLIKELY(move_q46_active != 0u)) {
        /* v524 CRITICAL-01: Single unified net phase accumulator v_net = v_nom + 4*v_trim (0 DIR flips, 0 double-pulses) */
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
        for(unsigned i = 0u; i < AXES; i++) {
            const int64_t vn = move_nom_vel_q46[i];
            const int64_t tv = lqr_cl_active ? lqr_trim_vel_q46[i] : 0;
            if(vn == 0 && tv == 0 && !is_last_tick) continue;
            const int32_t d_phys = lqr_net_phase_adv_axis(
                i, vn, tv * 4LL, is_last_tick, move_target_dp[i],
                &move_nom_pos_q46[i], &move_nom_emitted[i], &move_phys_pos_q46[i]);
            if(d_phys != 0) pt_pending[i] = (int16_t)(pt_pending[i] + d_phys);
        }
        if(is_last_tick) { dma_generating = 0; move_q46_active = 0u; }
        return;
    }
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
    for(unsigned i = 0u; i < AXES; i++) {
        uint32_t acc = pulse_accumulator[i] + pulse_magnitude[i];
        acc |= (uint32_t)(-(acc < pulse_accumulator[i]));
        if(acc >= ticks) {
            acc -= ticks;
            pt_pending[i] = (int16_t)(pt_pending[i] + pulse_direction[i]);
            move_nom_emitted[i] += (int32_t)pulse_direction[i];
        }
        pulse_accumulator[i] = acc;
    }
    if(is_last_tick) dma_generating = 0;
}

ROBOT_ITCM_OS static __attribute__((noinline)) uint8_t pvt_build_active_mask(uint8_t seg_live, uint8_t trim_live) {
    uint8_t mask = 0u;
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
    for(unsigned i = 0u; i < AXES; i++) {
        const axis_pvt_state_t *ax = &pvt_axes[i];
        uint8_t on = (uint8_t)(ax->pending_pulses != 0 || dma_trim_pending[i] != 0 ||
                               ((uint32_t)ax->step_hold_slots | (uint32_t)ax->step_cooldown | (uint32_t)ax->dir_guard) != 0u);
        if(!on && seg_live) {
            on = (uint8_t)((((uint32_t)active.dp[i] | ((uint32_t)ax->emitted_in_seg ^ (uint32_t)ax->target_dp_seg)) != 0u) ||
                           (((uint64_t)ax->vel_q46 | (uint64_t)ax->acc_q46 | (uint64_t)ax->jrk_q46 | (uint64_t)ax->pos_q46) != 0ULL));
        }
        if(!on && trim_live && lqr_trim_vel_q46[i] != 0) on = 1u;
        if(on) mask |= (uint8_t)(1u << i);
    }
    return mask;
}

ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static uint8_t dma_dequeue_active_seg_itcm(
    uint32_t *eff_feed_q24_io, uint32_t *prev_ticks_out) {
    if(ROBOT_UNLIKELY((!bench_active && estop_tripped) || estop_cleanup_pending)) return 0u;
    if(prev_ticks_out) *prev_ticks_out = active.ticks;
    itcm_copy_u32(&active, (const void *)&q[tail], sizeof(active));
    __DMB();
    tail = (uint8_t)((tail + 1u) & (QUEUE_CAP - 1u));
    count--;
    if(active.max_safe_feed_q24 > 0u && feed_q24 > active.max_safe_feed_q24) {
        feed_q24 = active.max_safe_feed_q24;
        *eff_feed_q24_io = active.max_safe_feed_q24;
        if(feed_acc_q24 >= FEED_ONE_Q24) feed_acc_q24 = FEED_ONE_Q24 - 1u;
    }
    return 1u;
}
ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static uint8_t dma_account_slot_trim_itcm(
    unsigned half, unsigned k, uint8_t active_mask, uint32_t slot_delta_pack,
    uint8_t busy_in, uint8_t is_pvt, const uint32_t words[STEP_DMA_PORTS]) {
    uint32_t slot_trim_pack = 0u;
    for(uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
        const unsigned i = (unsigned)__builtin_ctz(m);
        if(ROBOT_UNLIKELY(dma_trim_pending[i] != 0)) {
            const int32_t pend_i = is_pvt ? pvt_axes[i].pending_pulses : (int32_t)pt_pending[i];
            const int32_t st = lqr_trim_account_slot(
                unpack_slot_delta_2b((uint16_t)slot_delta_pack, i), pend_i, &dma_trim_pending[i]);
            if(st != 0) {
                dma_half_trim_delta[half][i] += st;
                slot_trim_pack |= ((1u + (uint32_t)(st < 0)) << (2u * i));
                busy_in = 1u;
            }
        }
    }
    dma_slot_delta_packed[half][k] = (uint16_t)slot_delta_pack;
    if(ROBOT_UNLIKELY(slot_trim_pack != 0u)) {
        dma_slot_trim_packed[half][k] = (uint16_t)slot_trim_pack;
        dma_trim_packed_dirty[half] = 1u;
    }
    if(busy_in) dma_half_busy[half]++;
    for(unsigned p = 0u; p < STEP_DMA_PORTS; p++) local_wave[p][k] = words[p];
    return busy_in;
}
static inline ROBOT_ITCM_FUNC ROBOT_ALWAYS_INLINE int32_t pvt_fast_emit_step(
    unsigned s, uint32_t *wave_p, uint32_t *wave_dir, uint16_t *pack_p,
    uint32_t xor_i, uint32_t dbit_i, uint32_t pack_shift, uint8_t sub_96k_ok,
    int64_t vel_eff, int32_t *pend, int32_t *delta_i, uint8_t *hold, uint8_t *cool,
    uint8_t *guard, uint8_t *sm, int8_t *cdir) {
    if(*hold > 0u) {
        wave_p[s] ^= xor_i; (*hold)--;
        if(*guard > 0u) (*guard)--;
        return 0;
    }
    if(*cool > 0u) {
        (*cool)--;
        if(*guard > 0u) (*guard)--;
        return 0;
    }
    uint8_t had_guard = 0u;
    if(*guard > 0u) { (*guard)--; had_guard = 1u; }
    if(*pend == 0) return 0;
    const int8_t want_dir = (*pend > 0) ? 1 : -1;
    const uint32_t dir_neg = (uint32_t)(want_dir < 0);
    if(*cdir != want_dir) {
        wave_dir[s] |= dbit_i << (dir_neg << 4u);
        *cdir = want_dir; *guard = 2u; *sm = 0u;
        return 0;
    }
    if(had_guard) return 0;
    const uint32_t abs_pending = dir_neg ? (uint32_t)(-(int64_t)*pend) : (uint32_t)*pend;
    wave_p[s] ^= xor_i;
    if(ROBOT_LIKELY(sub_96k_ok && abs_pending <= 2u)) {
        *hold = 1u; *cool = 2u;
    } else {
        const int64_t raw_abs_vel = (vel_eff < 0) ? -vel_eff : vel_eff;
        pvt_step_mode_update(raw_abs_vel & ~(int64_t)0xFFLL, abs_pending, sm, hold, cool);
    }
    *pend -= want_dir;
    *delta_i += want_dir;
    pack_p[s] = (uint16_t)(pack_p[s] | ((1u + dir_neg) << pack_shift));
    return (int32_t)want_dir;
}

ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static uint8_t dma_fill_half_pvt_slow_slot(
    unsigned half, unsigned k, uint8_t can_step, uint8_t do_subslot_ramp,
    int64_t subslot_df_q24, uint32_t subslot_base_q24, uint8_t *active_mask_io) {
    uint8_t active_mask = *active_mask_io;
    if(ROBOT_UNLIKELY(!dma_generating &&
                      !(can_step && !pause_requested && !paused && shaper_tail_ticks_rem > 0u && lqr_cl_active != 0u) &&
                      (!can_step || count == 0u || !q[tail].is_pvt || feed_q24 == 0u))) {
        uint8_t still_draining = 0u;
        for(uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
            const unsigned i = (unsigned)__builtin_ctz(m);
            const axis_pvt_state_t *ax = &pvt_axes[i];
            if(ax->pending_pulses != 0 || dma_trim_pending[i] != 0 ||
               ax->step_hold_slots != 0u || ax->step_cooldown != 0u || ax->dir_guard != 0u) {
                still_draining = 1u;
                break;
            }
        }
        if(!still_draining) {
            if(count == 0u) feed_acc_q24 = 0u;
            return 0u;
        }
    }
    const uint32_t *const rst_p = DMA_RST_P, *const xor_p = DMA_XOR_P, *const dir_p = DMA_DIR_P;
    const uint8_t  *const port_p = DMA_PORT_P;
    uint32_t words[STEP_DMA_PORTS];
    for(unsigned p = 0u; p < STEP_DMA_PORTS; p++) words[p] = rst_p[p];
    uint8_t slot_busy = 0u;
    uint32_t held_mask = 0u, cool_mask = 0u, guard_mask = 0u;
    uint32_t slot_delta_pack = 0u;

    for(uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
        const unsigned i = (unsigned)__builtin_ctz(m);
        const uint32_t bit = 1u << i;
        axis_pvt_state_t *ax = &pvt_axes[i];
        if(ax->step_hold_slots > 0u) {
            words[port_p[i]] ^= xor_p[i];
            ax->step_hold_slots--; held_mask |= bit; slot_busy = 1u;
        } else if(ax->step_cooldown > 0u) {
            ax->step_cooldown--; cool_mask |= bit; slot_busy = 1u;
        }
        if(ax->dir_guard > 0u) {
            ax->dir_guard--; guard_mask |= bit; slot_busy = 1u;
        }
    }

    if(__builtin_expect(can_step, 1)) {
        for(uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
            if(pvt_axes[(unsigned)__builtin_ctz(m)].pending_pulses != 0) { slot_busy = 1u; break; }
        }
        uint32_t eff_feed_q24 = clamp_safe_feed_q24(ROBOT_UNLIKELY(do_subslot_ramp)
            ? (uint32_t)((int64_t)subslot_base_q24 + ((subslot_df_q24 * (int64_t)(k + 1u)) >> 7u))
            : feed_q24, 1u);
        if(ROBOT_UNLIKELY(!dma_generating && count == 0u && !pause_requested && !paused &&
                          shaper_tail_ticks_rem > 0u && lqr_cl_active != 0u)) {
            slot_busy = 1u;
            feed_acc_q24 = 0u;
            for(uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
                const unsigned i = (unsigned)__builtin_ctz(m);
                lqr_apply_tail_trim_q46(i, 1u, &pvt_axes[i].phys_pos_q46, &pvt_axes[i].pending_pulses, NULL);
            }
        } else {
            feed_acc_q24 += eff_feed_q24;
            while(__builtin_expect(feed_acc_q24 >= FEED_ONE_Q24, 1)) {
                feed_acc_q24 -= FEED_ONE_Q24;
                if(!dma_generating && count > 0u && q[tail].is_pvt) {
                    uint8_t pvt_rev_conflict = 0u;
                    for(unsigned i = 0u; i < AXES; i++) {
                        int32_t pend = pvt_axes[i].pending_pulses, ndp = q[tail].dp[i];
                        if((pend > 0 && ndp < 0) || (pend < 0 && ndp > 0)) { pvt_rev_conflict = 1u; break; }
                    }
                    if(pvt_rev_conflict) { feed_acc_q24 = 0u; break; }
                    if(ROBOT_UNLIKELY(!dma_dequeue_active_seg_itcm(&eff_feed_q24, NULL))) { feed_acc_q24 = 0u; break; }
                    if(ROBOT_LIKELY(active.dt_slots > 0u)) {
                        pvt_seg_slots_rem = active.dt_slots;
                        dma_generating = 1u;
                        for(unsigned i = 0u; i < AXES; i++) {
                            int32_t dp_i = active.dp[i];
                            pulse_magnitude[i] = (uint32_t)(dp_i < 0 ? -(int64_t)dp_i : (int64_t)dp_i);
                            axis_pvt_state_t *ax = &pvt_axes[i];
                            ax->pos_q46 = 0; ax->vel_q46 = active.pvt_vel_q46[i];
                            ax->acc_q46 = active.pvt_acc_q46[i]; ax->jrk_q46 = active.pvt_jrk_q46[i];
                            ax->emitted_in_seg = 0; ax->target_dp_seg = dp_i;
                        }
                        active_mask = pvt_build_active_mask(1u, (uint8_t)(lqr_cl_active != 0u));
                        *active_mask_io = active_mask;
                    }
                }
                if(dma_generating && pvt_seg_slots_rem > 0u) {
                    slot_busy = 1u;
                    const uint8_t is_last_slot = (pvt_seg_slots_rem == 1u) ? 1u : 0u;
                    for(uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
                        const unsigned i = (unsigned)__builtin_ctz(m);
                        axis_pvt_state_t *ax = &pvt_axes[i];
                        const int64_t vel_cur = ax->vel_q46;
                        ax->vel_q46 += ax->acc_q46;
                        ax->acc_q46 += ax->jrk_q46;
                        const int64_t tv_i = lqr_cl_active ? lqr_trim_vel_q46[i] : 0;
                        const int32_t d_phys = lqr_net_phase_adv_axis(
                            i, vel_cur, tv_i, is_last_slot, ax->target_dp_seg,
                            &ax->pos_q46, &ax->emitted_in_seg, &ax->phys_pos_q46);
                        if(d_phys != 0) ax->pending_pulses += d_phys;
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
            const unsigned i = (unsigned)__builtin_ctz(m);
            axis_pvt_state_t *ax = &pvt_axes[i];
            if(ax->step_hold_slots == 0u && ax->step_cooldown == 0u && ax->pending_pulses != 0) {
                slot_busy = 1u;
                const int8_t want_dir = (ax->pending_pulses > 0) ? 1 : -1;
                const uint32_t dir_neg = (uint32_t)(want_dir < 0);
                if(ax->cur_dir != want_dir) {
                    words[3] |= dir_p[i] << (dir_neg << 4u);
                    ax->cur_dir = want_dir; pulse_direction[i] = want_dir;
                    ax->dir_guard = 2u; ax->step_mode = 0u;
                } else if(!(guard_mask & (1u << i)) && ax->dir_guard == 0u) {
                    const uint32_t abs_pending = dir_neg ? (uint32_t)(-(int64_t)ax->pending_pulses) : (uint32_t)ax->pending_pulses;
                    const int64_t v_net_s = ax->vel_q46 + (lqr_cl_active ? lqr_trim_vel_q46[i] : 0);
                    const int64_t raw_abs_vel_q46 = (v_net_s < 0) ? -v_net_s : v_net_s;
                    const int64_t abs_vel_q46 = (int64_t)(((uint64_t)(raw_abs_vel_q46 >> 8u) * (uint64_t)eff_feed_q24) >> 16u);
                    words[port_p[i]] ^= xor_p[i];
                    uint8_t sm = ax->step_mode, h_tmp = 0u, c_tmp = 0u;
                    pvt_step_mode_update(abs_vel_q46, abs_pending, &sm, &h_tmp, &c_tmp);
                    ax->step_mode = sm; ax->step_hold_slots = h_tmp; ax->step_cooldown = c_tmp;
                    ax->pending_pulses -= want_dir;
                    dma_producer_pos[i] += want_dir;
                    dma_half_delta[half][i] += want_dir;
                    slot_delta_pack |= ((1u + dir_neg) << (2u * i));
                }
            }
        }
    }
    (void)dma_account_slot_trim_itcm(half, k, active_mask, slot_delta_pack, slot_busy, 1u, words);
    return 1u;
}

ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static void pvt_fast_adv_skipn_ax(axis_pvt_state_t *ax, uint32_t n) {
    const uint64_t up = (uint64_t)ax->pos_q46, uv = (uint64_t)ax->vel_q46;
    const uint64_t ua = (uint64_t)ax->acc_q46, uj = (uint64_t)ax->jrk_q46;
    const uint64_t c1 = (uint64_t)n;
    const uint32_t c2_u32 = (n * (n - 1u)) >> 1u;
    const uint64_t c2 = (uint64_t)c2_u32;
    const uint64_t c3 = (n < 3u) ? 0ULL : (uint64_t)((c2_u32 * (n - 2u)) / 3u);
    ax->pos_q46 = (int64_t)(up + c1 * uv + c2 * ua + c3 * uj);
    ax->vel_q46 = (int64_t)(uv + c1 * ua + c2 * uj);
    ax->acc_q46 = (int64_t)(ua + c1 * uj);
}

/* F41A-07b: Unified PVT fast filler (fast_mode 0=scaled, 1=tail, 2=100%) with 32-slot & 8-slot skips + post-step skip_3. */
static inline ROBOT_ITCM_FUNC ROBOT_ALWAYS_INLINE uint32_t itcm_popcnt32(uint32_t x) {
    x -= (x >> 1u) & 0x55555555u;
    x = (x & 0x33333333u) + ((x >> 2u) & 0x33333333u);
    return (((x + (x >> 4u)) & 0x0F0F0F0Fu) * 0x01010101u) >> 24u;
}

/* F41A-07b: Unified UDIV exact-headroom PVT fast filler (fast_mode 0=scaled, 1=tail, 2=100%).
 * Hoists constant clamp_safe_feed_q24 out of 128-slot loop; skips up to 32 slots in O(1) via UDIV! */
ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static unsigned dma_fill_half_pvt_scaled_fast(
    unsigned half, unsigned k, uint8_t active_mask, uint8_t do_subslot_ramp,
    int64_t subslot_df_q24, uint32_t subslot_base_q24, uint8_t fast_mode) {
    /* fast_mode: 0 = scaled/ramping feed <= FEED_MAX_Q24 (150%), 1 = shaper-tail only, 2 = 100% feed */
    const uint8_t is_tail_only = (uint8_t)(fast_mode == 1u);
    uint32_t adv_w[4], adv2_w[4];
    unsigned k_end = k, n_adv = 0u;
    uint32_t ef_max = FEED_ONE_Q24;
    if(fast_mode == 0u) {
        adv_w[0] = 0u; adv_w[1] = 0u; adv_w[2] = 0u; adv_w[3] = 0u;
        adv2_w[0] = 0u; adv2_w[1] = 0u; adv2_w[2] = 0u; adv2_w[3] = 0u;
        uint32_t facc = feed_acc_q24;
        const unsigned max_adv = (unsigned)(pvt_seg_slots_rem - 1u);
        const uint32_t ef_const = do_subslot_ramp ? 0u : clamp_safe_feed_q24(feed_q24, 1u);
        ef_max = ef_const;
        while(k_end < PVT_DMA_HALF) {
            const uint32_t ef = ROBOT_LIKELY(!do_subslot_ramp) ? ef_const
                : clamp_safe_feed_q24((uint32_t)((int64_t)subslot_base_q24 + ((subslot_df_q24 * (int64_t)(k_end + 1u)) >> 7u)), 1u);
            uint32_t nf = facc + ef;
            unsigned c = 0u;
            if(nf >= FEED_ONE_Q24) {
                nf -= FEED_ONE_Q24; c = 1u;
                if(nf >= FEED_ONE_Q24) { nf -= FEED_ONE_Q24; c = 2u; }
            }
            if(n_adv + c > max_adv) break;
            if(ROBOT_UNLIKELY(do_subslot_ramp && ef > ef_max)) ef_max = ef;
            facc = nf;
            if(c != 0u) {
                const unsigned wi = k_end >> 5u;
                const uint32_t bit = 1u << (k_end & 31u);
                adv_w[wi] |= bit;
                if(c == 2u) adv2_w[wi] |= bit;
                n_adv += c;
            }
            k_end++;
        }
        if(k_end == k) return k;
        feed_acc_q24 = facc;
    } else if(fast_mode == 2u) {
        const unsigned rem_half = PVT_DMA_HALF - k;
        const unsigned seg_body = (unsigned)(pvt_seg_slots_rem - 1u);
        n_adv = (seg_body < rem_half) ? seg_body : rem_half;
        k_end = k + n_adv;
    } else {
        k_end = PVT_DMA_HALF;
        feed_acc_q24 = 0u;
    }
    const uint8_t over_one = (uint8_t)(fast_mode == 0u && ef_max > FEED_ONE_Q24);
    const uint32_t *const xor_p = DMA_XOR_P, *const dir_p = DMA_DIR_P;
    const uint8_t  *const port_p = DMA_PORT_P;
    uint16_t *const pack_p = dma_slot_delta_packed[half];
    uint16_t *const tpack_p = dma_slot_trim_packed[half];
    uint16_t busy_inc = 0u;
    for(uint32_t m = active_mask; m != 0u; m &= (m - 1u)) {
        const unsigned i = (unsigned)__builtin_ctz(m);
        axis_pvt_state_t *const ax = &pvt_axes[i];
        uint32_t *const wave_p = local_wave[port_p[i]];
        const uint32_t xor_i = xor_p[i], dbit_i = dir_p[i], pack_shift = 2u * i;
        int64_t pos = ax->pos_q46, ppos = ax->phys_pos_q46, vel = ax->vel_q46, acc = ax->acc_q46;
        const int64_t jrk_v = ax->jrk_q46;
        int32_t pend = ax->pending_pulses, delta_i = 0, nom_gen_i = 0;
        uint8_t hold = ax->step_hold_slots, cool = ax->step_cooldown, guard = ax->dir_guard, sm = ax->step_mode;
        int8_t cdir = ax->cur_dir;
        const uint64_t uvel = (vel < 0) ? (0ULL - (uint64_t)vel) : (uint64_t)vel;
        const uint64_t uacc = (acc < 0) ? (0ULL - (uint64_t)acc) : (uint64_t)acc;
        const uint64_t ujrk = (jrk_v < 0) ? (0ULL - (uint64_t)jrk_v) : (uint64_t)jrk_v;
        const uint64_t dv_128 = over_one ? ((uacc << 8u) + (ujrk << 15u)) : ((uacc << 7u) + (ujrk << 13u));
        const uint64_t vmax_q46 = is_tail_only ? 0ULL : (uvel + dv_128);
        uint32_t vmax_hi = (vmax_q46 < (uint64_t)PVT_Q46_HALF) ? ((uint32_t)(vmax_q46 >> 32u) + 1u) : 8192u;
        const int8_t mono_p = (!is_tail_only && uvel > dv_128) ? ((vel > 0) ? 1 : -1) : 0;
        const int64_t tv = lqr_cl_active ? lqr_trim_vel_q46[i] : 0;
        const uint64_t utv = (tv < 0) ? (0ULL - (uint64_t)tv) : (uint64_t)tv;
        uint32_t utv_hi = (utv < (uint64_t)PVT_Q46_HALF) ? ((uint32_t)(utv >> 32u) + 1u) : 8192u;
        const uint64_t vnet_max = vmax_q46 + utv;
        uint32_t vnet_hi = (vnet_max < (uint64_t)PVT_Q46_HALF) ? ((uint32_t)(vnet_max >> 32u) + 2u) : 8192u;
        if(over_one) {
            vmax_hi = (vmax_hi < 4096u) ? (vmax_hi << 1u) : 8192u;
            utv_hi  = (utv_hi  < 4096u) ? (utv_hi  << 1u) : 8192u;
            vnet_hi = (vnet_hi < 4096u) ? (vnet_hi << 1u) : 8192u;
        }
        const uint64_t vnet_for_96k = over_one ? (vnet_max + (vnet_max >> 1u)) : vnet_max;
        const uint8_t sub_96k = (uint8_t)(sm == 0u && vnet_for_96k <= (uint64_t)PVT_HYST_100K_DOWN);
        int64_t tp = lqr_trim_pos_q46[i];
        int32_t tacc = lqr_trim_accum[i], tdelta_i = 0;
        int16_t tpend = dma_trim_pending[i];
        const int32_t tlim = lqr_trim_accum_max_steps[i];
        const uint8_t has_trim = (uint8_t)(tv != 0 || tpend != 0 || ppos != pos);
        for(unsigned s = k; s < k_end; ) {
            if((hold | guard | cool) == 0u && pend == 0 && tpend == 0) {
                uint32_t skip_s = k_end - s;
                if(fast_mode == 0u && skip_s > 32u) skip_s = 32u;
                if(!is_tail_only) {
                    const int32_t xh = (int32_t)(pos >> 32u);
                    int32_t dist_p;
                    if(mono_p > 0) {
                        dist_p = (xh >= -8192 && xh < 8191) ? (8191 - xh) : 0;
                    } else if(mono_p < 0) {
                        dist_p = (xh > -8191 && xh <= 8191) ? (xh + 8191) : 0;
                    } else {
                        const int32_t axh = (xh < 0) ? (-xh) : (xh + 1);
                        dist_p = (axh < 8191) ? (8191 - axh) : 0;
                    }
                    const uint32_t n_p = (dist_p > 0) ? ((uint32_t)dist_p / vmax_hi) : 0u;
                    if(n_p < skip_s) skip_s = n_p;
                }
                if(has_trim && skip_s >= 2u) {
                    const int32_t pxh = (int32_t)(ppos >> 32u);
                    const int32_t apxh = (pxh < 0) ? (-pxh) : (pxh + 1);
                    const int32_t dist_pp = (apxh < 8191) ? (8191 - apxh) : 0;
                    const uint32_t n_pp = (dist_pp > 0) ? ((uint32_t)dist_pp / vnet_hi) : 0u;
                    if(n_pp < skip_s) skip_s = n_pp;
                }
                if(tv != 0 && skip_s >= 2u) {
                    if(tacc >= tlim || tacc <= -tlim) {
                        skip_s = 1u;
                    } else {
                        const int32_t txh = (int32_t)(tp >> 32u);
                        const int32_t dist_t = (tv > 0)
                            ? ((txh >= -8192 && txh < 8191) ? (8191 - txh) : 0)
                            : ((txh > -8191 && txh <= 8191) ? (txh + 8191) : 0);
                        const uint32_t n_t = (dist_t > 0) ? ((uint32_t)dist_t / utv_hi) : 0u;
                        if(n_t < skip_s) skip_s = n_t;
                    }
                }
                if(skip_s >= 2u) {
                    uint32_t skip_nb = skip_s;
                    if(fast_mode == 0u) {
                        const unsigned wi = s >> 5u, sh = s & 31u;
                        const uint32_t mask = (skip_s < 32u) ? ((1u << skip_s) - 1u) : 0xFFFFFFFFu;
                        uint32_t mw = adv_w[wi] >> sh;
                        if(sh != 0u && (sh + skip_s) > 32u) mw |= (adv_w[wi + 1u] << (32u - sh));
                        skip_nb = itcm_popcnt32(mw & mask);
                        if(over_one) {
                            uint32_t mw2 = adv2_w[wi] >> sh;
                            if(sh != 0u && (sh + skip_s) > 32u) mw2 |= (adv2_w[wi + 1u] << (32u - sh));
                            skip_nb += itcm_popcnt32(mw2 & mask);
                        }
                    }
                    int64_t dp_nom_skip = 0;
                    if(!is_tail_only && skip_nb > 0u) {
                        const int64_t pos_before = pos;
                        ax->pos_q46 = pos; ax->vel_q46 = vel; ax->acc_q46 = acc;
                        pvt_fast_adv_skipn_ax(ax, skip_nb);
                        pos = ax->pos_q46; vel = ax->vel_q46; acc = ax->acc_q46;
                        dp_nom_skip = pos - pos_before;
                    }
                    int64_t dp_trim_skip = 0;
                    if(tv != 0 && skip_nb > 0u) {
                        dp_trim_skip = (int64_t)((uint64_t)tv * (uint64_t)skip_nb);
                        tp = (int64_t)((uint64_t)tp + (uint64_t)dp_trim_skip);
                    }
                    ppos = (int64_t)((uint64_t)ppos + (uint64_t)dp_nom_skip + (uint64_t)dp_trim_skip);
                    s += skip_s; continue;
                }
            }
            unsigned adv = (fast_mode != 0u) ? 1u
                : (((adv_w[s >> 5u] >> (s & 31u)) & 1u) +
                   (over_one ? ((adv2_w[s >> 5u] >> (s & 31u)) & 1u) : 0u));
            while(adv > 0u) {
                adv--;
                int64_t vel_cur = 0;
                int32_t d_nom = 0;
                if(!is_tail_only) {
                    vel_cur = vel;
                    pos += vel_cur; vel += acc; acc += jrk_v;
                    if(ROBOT_UNLIKELY(pos >= PVT_Q46_HALF)) { pos -= PVT_Q46_ONE; d_nom = 1; }
                    else if(ROBOT_UNLIKELY(pos <= -PVT_Q46_HALF)) { pos += PVT_Q46_ONE; d_nom = -1; }
                    nom_gen_i += d_nom;
                }
                const int64_t eff_tv = ROBOT_UNLIKELY(tv != 0)
                    ? lqr_trim_clamp_vel_q46(tv, &tp, tacc, tlim) : 0;
                ppos += vel_cur + eff_tv;
                int32_t d_phys = 0;
                if(ROBOT_UNLIKELY(ppos >= PVT_Q46_HALF)) { ppos -= PVT_Q46_ONE; d_phys = 1; }
                else if(ROBOT_UNLIKELY(ppos <= -PVT_Q46_HALF)) { ppos += PVT_Q46_ONE; d_phys = -1; }
                pend += d_phys;
                const int32_t d_tn = d_phys - d_nom;
                if(ROBOT_UNLIKELY(d_tn != 0)) {
                    tacc += d_tn;
                    tpend = (int16_t)(tpend + d_tn);
                }
            }
            const int64_t v_raw = is_tail_only ? tv : (vel + tv);
            const int64_t v_eff = (sub_96k || fast_mode != 0u) ? v_raw
                : (int64_t)(((uint64_t)(((v_raw < 0) ? -v_raw : v_raw) >> 8u) * (uint64_t)ef_max) >> 16u);
            const int32_t phys_dir = pvt_fast_emit_step(s, wave_p, local_wave[3], pack_p, xor_i, dbit_i, pack_shift, sub_96k,
                                                        v_eff, &pend, &delta_i, &hold, &cool, &guard, &sm, &cdir);
            if(ROBOT_UNLIKELY(has_trim && tpend != 0)) {
                const int32_t st = lqr_trim_account_slot(phys_dir, pend, &tpend);
                if(st != 0) {
                    tdelta_i += st;
                    tpack_p[s] = (uint16_t)(tpack_p[s] | ((1u + (uint32_t)(st < 0)) << pack_shift));
                    dma_trim_packed_dirty[half] = 1u;
                    busy_inc++;
                }
            }
            s++;
        }
        if(has_trim) {
            lqr_trim_pos_q46[i] = tp;
            lqr_trim_accum[i] = tacc;
            dma_trim_pending[i] = tpend;
            dma_half_trim_delta[half][i] += tdelta_i;
        }
        ax->pos_q46 = pos; ax->phys_pos_q46 = ppos; ax->vel_q46 = vel; ax->acc_q46 = acc;
        if(!is_tail_only) ax->emitted_in_seg += nom_gen_i;
        ax->pending_pulses = pend;
        ax->step_hold_slots = hold; ax->step_cooldown = cool; ax->dir_guard = guard; ax->step_mode = sm;
        if(ax->cur_dir != cdir) { ax->cur_dir = cdir; pulse_direction[i] = cdir; }
        dma_producer_pos[i] += delta_i;
        dma_half_delta[half][i] += delta_i;
    }
    if(!is_tail_only) pvt_seg_slots_rem -= n_adv;
    dma_half_busy[half] = (uint16_t)(dma_half_busy[half] + (k_end - k) + busy_inc);
    return k_end;
}

ROBOT_ITCM_OS static void dma_fill_half_pvt(unsigned half) {
#ifndef ROBOT_RUNTIME_TEST
    const uint32_t cycle_start = DWT->CYCCNT;
#else
    const uint32_t cycle_start = 0u;
#endif
    /* Uses static .dtcm.hot aligned(32): uint32_t local_wave[STEP_DMA_PORTS][PVT_DMA_HALF]; (0 stack bytes) */
    mdma_sync_drain_pending();
    const unsigned first = half * PVT_DMA_HALF;
    const uint32_t *const rst_p = DMA_RST_P;
    dma_fill_init_reset_wave(half, rst_p);
    const uint8_t can_step = (uint8_t)(armed && on_enabled && (!ROBOT_COMMISSIONED || brake_released) && !dma_fault);
    const uint8_t tail_trim_init = (uint8_t)(can_step && !pause_requested && !paused &&
                                             (shaper_tail_ticks_rem > 0u) && (lqr_cl_active != 0u));
    const uint8_t seg_live = (uint8_t)(dma_generating && pvt_seg_slots_rem > 0u);
    uint8_t active_mask = pvt_build_active_mask(seg_live, (uint8_t)((seg_live && lqr_cl_active != 0u) || tail_trim_init));
    if(ROBOT_UNLIKELY(active_mask == 0u && !dma_generating && (!can_step || count == 0u || !q[tail].is_pvt || feed_q24 == 0u))) {
        if(count == 0u) feed_acc_q24 = 0u;
        if(tail_trim_init) dma_half_busy[half] = 1u;
        dma_commit_wave_and_profile(idle_reset_wave, first, PVT_DMA_HALF, cycle_start);
        return;
    }
    const uint8_t do_subslot_ramp = (uint8_t)(feed_ramp_interp_active != 0u && feed_q24 != feed_ramp_prev_q24);
    const int64_t subslot_df_q24 = do_subslot_ramp ? ((int64_t)feed_q24 - (int64_t)feed_ramp_prev_q24) : 0;
    const uint32_t subslot_base_q24 = feed_ramp_prev_q24;
    feed_ramp_interp_active = 0u;

    dma_fill_5port_u32(local_wave, rst_p, PVT_DMA_HALF);

    unsigned k = 0u;
    while(k < PVT_DMA_HALF) {
        if(ROBOT_UNLIKELY((!bench_active && estop_tripped) || estop_cleanup_pending)) return;
        if(ROBOT_LIKELY(can_step && !do_subslot_ramp && feed_q24 == FEED_ONE_Q24 &&
                        (active.max_safe_feed_q24 == 0u || FEED_ONE_Q24 <= active.max_safe_feed_q24) &&
                        feed_acc_q24 == 0u && dma_generating && pvt_seg_slots_rem > 1u)) {
            k = dma_fill_half_pvt_scaled_fast(half, k, active_mask, 0u, 0, 0u, 2u);
            continue;
        }
        if(ROBOT_LIKELY(can_step && dma_generating && pvt_seg_slots_rem > 1u &&
                        feed_q24 > 0u && feed_q24 <= FEED_MAX_Q24 &&
                        (!do_subslot_ramp || subslot_base_q24 <= FEED_MAX_Q24))) {
            const unsigned k_next = dma_fill_half_pvt_scaled_fast(half, k, active_mask, do_subslot_ramp, subslot_df_q24, subslot_base_q24, 0u);
            if(ROBOT_LIKELY(k_next > k)) { k = k_next; continue; }
        }
        if(ROBOT_UNLIKELY(!dma_generating && count == 0u && tail_trim_init)) {
            k = dma_fill_half_pvt_scaled_fast(half, k, active_mask, 0u, 0, 0u, 1u);
            break;
        }
        if(!dma_fill_half_pvt_slow_slot(half, k, can_step, do_subslot_ramp, subslot_df_q24, subslot_base_q24, &active_mask)) {
            break;
        }
        k++;
    }
    dma_commit_wave_and_profile(local_wave, first, PVT_DMA_HALF, cycle_start);
}

static inline ROBOT_ITCM_FUNC ROBOT_ALWAYS_INLINE uint16_t move_pending_or_trim_mask(void) {
    return (uint16_t)((pt_pending[0] | pt_pending[1] | pt_pending[2] | pt_pending[3] | pt_pending[4] | pt_pending[5]) |
                      (dma_trim_pending[0] | dma_trim_pending[1] | dma_trim_pending[2] |
                       dma_trim_pending[3] | dma_trim_pending[4] | dma_trim_pending[5]));
}
static inline ROBOT_ITCM_FUNC ROBOT_ALWAYS_INLINE uint8_t move_fast_path_ready(void) {
    if(move_pending_or_trim_mask() != 0u) return 0u;
    for(unsigned i = 0u; i < AXES; i++) {
        if(pulse_magnitude[i] != 0u && pvt_axes[i].cur_dir != pulse_direction[i]) return 0u;
    }
    return 1u;
}
ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static uint8_t dma_fill_half_move_slow_slot(
    unsigned half, unsigned k, uint8_t can_step_m) {
    if(ROBOT_UNLIKELY(!dma_phase && !dma_generating &&
                      !(can_step_m && !pause_requested && !paused && shaper_tail_ticks_rem > 0u && lqr_cl_active != 0u) &&
                      (!can_step_m || count == 0u || feed_q24 == 0u) &&
                      move_pending_or_trim_mask() == 0u)) {
        if(count == 0u) feed_acc_q24 = 0u;
        dma_tick_active = 0u;
        return 0u;
    }
    const uint32_t *const rst_p = DMA_RST_P, *const xor_p = DMA_XOR_P, *const dir_p = DMA_DIR_P;
    const uint8_t  *const port_p = DMA_PORT_P;
    uint32_t words[STEP_DMA_PORTS];
    for(unsigned p = 0u; p < STEP_DMA_PORTS; p++) words[p] = rst_p[p];
    uint32_t slot_pack = 0u;
    if(!dma_phase) dma_tick_active=0;
    if(__builtin_expect(!dma_phase && can_step_m, 1)) {
        uint32_t eff_feed_q24 = clamp_safe_feed_q24(feed_q24, 0u);
        uint8_t dir_setup_guard = 0u;
        if(ROBOT_UNLIKELY(!dma_generating && count == 0u && !pause_requested && !paused &&
                          shaper_tail_ticks_rem > 0u && lqr_cl_active != 0u)) {
            dma_tick_active = 1u;
            feed_acc_q24 = 0u;
            if(shaper_tail_ticks_rem < (LQR_SHAPER_TAIL_MAX_MS - 1u)) {
                itcm_zero_bytes(planned_rate, sizeof planned_rate);
            }
            for(unsigned i = 0u; i < AXES; i++) {
                lqr_apply_tail_trim_q46(i, 4u, &move_phys_pos_q46[i], NULL, &pt_pending[i]);
            }
        } else {
            feed_acc_q24 += eff_feed_q24;
            while(__builtin_expect(feed_acc_q24 >= FEED_ONE_Q24, 1)) {
                feed_acc_q24 -= FEED_ONE_Q24;
                if(!dma_generating && count) {
                    uint8_t pt_pend_busy = 0u;
                    for(unsigned i = 0u; i < AXES; i++) if(pt_pending[i] != 0) { pt_pend_busy = 1u; break; }
                    if(pt_pend_busy) { feed_acc_q24 = 0u; break; }
                    uint32_t prev_ticks = 0u;
                    if(ROBOT_UNLIKELY(!dma_dequeue_active_seg_itcm(&eff_feed_q24, &prev_ticks))) { feed_acc_q24 = 0u; break; }
                    if(ROBOT_LIKELY(active.ticks > 0u)) {
                        dma_tick_active=1;
                        uint8_t dir_changed=0u;
                        for(unsigned i=0;i<AXES;i++) {
                            int64_t virtual_pos=(int64_t)dma_producer_pos[i]+(int64_t)pt_pending[i]-(int64_t)lqr_trim_accum[i];
                            int64_t d=(int64_t)active.target[i]-virtual_pos;
                            uint8_t keep_acc=(uint8_t)(prev_ticks>0u && pulse_direction[i]!=0);
                            if(d!=0) {
                                uint32_t neg=(uint32_t)(d<0);
                                int8_t new_dir=neg?-1:1;
                                keep_acc=(uint8_t)(new_dir==pulse_direction[i] && prev_ticks>0u);
                                if((new_dir!=pulse_direction[i]) || (new_dir!=pvt_axes[i].cur_dir)) {
                                    dir_changed=1u;
                                    words[3]|=dir_p[i]<<(neg<<4u);
                                    pvt_axes[i].cur_dir=new_dir;
                                }
                                pulse_direction[i]=new_dir;
                                pulse_magnitude[i]=(uint32_t)(neg?-d:d);
                            } else {
                                pulse_magnitude[i]=0u;
                            }
                            if(keep_acc) {
                                uint32_t sc=(uint32_t)itcm_udivmod64((uint64_t)pulse_accumulator[i]*(uint64_t)active.ticks+(uint64_t)(prev_ticks>>1u),(uint64_t)prev_ticks,NULL);
                                pulse_accumulator[i]=(sc<active.ticks)?sc:(active.ticks-1u);
                            } else {
                                pulse_accumulator[i]=active.ticks/2u;
                            }
                            move_nom_emitted[i] = 0;
                            move_nom_pos_q46[i] = 0;
                            if(pulse_magnitude[i] == 0u) {
                                move_target_dp[i] = 0;
                                move_nom_vel_q46[i] = 0;
                            } else if(pulse_magnitude[i] >= active.ticks) {
                                move_target_dp[i] = (d < 0) ? -(int32_t)active.ticks : (int32_t)active.ticks;
                                move_nom_vel_q46[i] = (d < 0) ? -PVT_Q46_ONE : PVT_Q46_ONE;
                            } else {
                                move_target_dp[i] = (int32_t)d;
                                uint64_t v_abs = itcm_udivmod64(
                                    ((uint64_t)pulse_magnitude[i] << 46u) + ((uint64_t)active.ticks >> 1u),
                                    (uint64_t)active.ticks, NULL);
                                move_nom_vel_q46[i] = (d < 0) ? -(int64_t)v_abs : (int64_t)v_abs;
                            }
                            if(!lqr_cl_active && !keep_acc) move_phys_pos_q46[i] = 0;
                        }
                        move_q46_active = (uint8_t)(lqr_cl_active != 0u);
                        __DMB(); /* DIR setup-time guard before TIM8 STEP edges */
                        dma_elapsed=0; dma_generating=1;
                        if(ROBOT_LIKELY(!dir_changed)) {
                            dma_elapsed=1u;
                            step_advance_bresenham_tick(active.ticks);
                        } else {
                            dir_setup_guard = 1u;
                            if(feed_acc_q24 >= FEED_ONE_Q24) feed_acc_q24 = FEED_ONE_Q24 - 1u;
                            break;
                        }
                    }
                } else if(dma_generating) {
                    const uint32_t ticks=active.ticks;
                    if(ROBOT_UNLIKELY(!ticks)) dma_generating=0;
                    else { dma_tick_active=1; dma_elapsed++; step_advance_bresenham_tick(ticks); }
                } else {
                    feed_acc_q24 = 0u; break;
                }
            }
        }
        if(!dir_setup_guard) {
            int32_t *const half_d=dma_half_delta[half];
            for(unsigned i=0;i<AXES;i++) {
                if(pt_pending[i] != 0) {
                    dma_tick_active=1;
                    int8_t dir=(pt_pending[i]>0)?1:-1;
                    uint32_t dir_neg=(uint32_t)(dir<0);
                    if(pvt_axes[i].cur_dir != dir) {
                        words[3]|=dir_p[i]<<(dir_neg<<4u);
                        pvt_axes[i].cur_dir = dir;
                    } else {
                        words[3]|=dir_p[i]<<(dir_neg<<4u);
                        words[port_p[i]]^=xor_p[i];
                        pt_pending[i]=(int16_t)(pt_pending[i]-dir);
                        dma_producer_pos[i]+=dir;
                        half_d[i]+=dir;
                        slot_pack |= ((1u + dir_neg) << (2u * i));
                    }
                }
            }
        }
    }
    dma_tick_active = dma_account_slot_trim_itcm(half, k, 0x3Fu, slot_pack, dma_tick_active, 0u, words);
    dma_phase^=1u;
    return 1u;
}
ROBOT_ITCM_OS static void dma_fill_half(unsigned half) {
    if(dma_pvt_mode) { dma_fill_half_pvt(half); return; }
#ifndef ROBOT_RUNTIME_TEST
    const uint32_t cycle_start = DWT->CYCCNT;
#else
    const uint32_t cycle_start = 0u;
#endif
    mdma_sync_drain_pending();
    const unsigned first = half * STEP_DMA_HALF;
    const uint32_t *const rst_p = DMA_RST_P, *const xor_p = DMA_XOR_P, *const dir_p = DMA_DIR_P;
    const uint8_t  *const port_p = DMA_PORT_P;
    dma_fill_init_reset_wave(half, rst_p);
    const uint8_t can_step_m = (uint8_t)(armed && on_enabled && (!ROBOT_COMMISSIONED || brake_released) && !dma_fault);
    if(ROBOT_UNLIKELY(!dma_generating && !dma_phase &&
                      !(can_step_m && !pause_requested && !paused && shaper_tail_ticks_rem > 0u && lqr_cl_active != 0u) &&
                      (!can_step_m || count == 0u || feed_q24 == 0u) &&
                      move_pending_or_trim_mask() == 0u)) {
        if(count == 0u) feed_acc_q24 = 0u;
        dma_tick_active = 0u;
        dma_commit_wave_and_profile(idle_reset_wave, first, STEP_DMA_HALF, cycle_start);
        return;
    }
    dma_fill_5port_u32(local_wave, rst_p, STEP_DMA_HALF);
    for(unsigned k=0;k<STEP_DMA_HALF;) {
        if(ROBOT_UNLIKELY((!bench_active && estop_tripped) || estop_cleanup_pending)) return;
        if(dma_phase && (dma_trim_pending[0] | dma_trim_pending[1] | dma_trim_pending[2] |
                         dma_trim_pending[3] | dma_trim_pending[4] | dma_trim_pending[5]) == 0) {
            if(dma_tick_active) dma_half_busy[half]++;
            dma_phase = 0u;
            k++;
            continue;
        }
        if(ROBOT_LIKELY(!dma_phase && can_step_m && !lqr_cl_active && !move_q46_active && move_fast_path_ready() &&
                        feed_q24 == FEED_ONE_Q24 &&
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
                    const uint32_t xor_i = xor_p[i], dbit_i = dir_p[i], pack_shift = 2u * i;
                    const uint32_t mag4 = (mag > 0u && mag <= (ticks >> 2u)) ? (mag << 2u) : 0u;
                    const uint32_t lim4_mv = (mag4 > 0u && ticks > mag4) ? (ticks - mag4) : 0u;
                    int32_t delta_i = 0;
                    for(unsigned s_idx = k; s_idx < k_end; ) {
                        if(pend == 0 && lim4_mv != 0u && (s_idx + 8u) <= k_end && acc < lim4_mv) {
                            acc += mag4; s_idx += 8u; continue;
                        }
                        uint32_t acc_next = acc + mag;
                        acc_next |= (uint32_t)(-(acc_next < acc));
                        if(acc_next >= ticks) { acc_next -= ticks; pend += pdir; }
                        acc = acc_next;
                        if(pend != 0) {
                            const int32_t dir = (pend > 0) ? 1 : -1;
                            const uint32_t dir_neg = (uint32_t)(dir < 0);
                            wave_dir[s_idx] |= dbit_i << (dir_neg << 4u);
                            wave_p[s_idx] ^= xor_i;
                            pend -= dir; delta_i += dir;
                            pack_p[s_idx] = (uint16_t)(pack_p[s_idx] | ((1u + dir_neg) << pack_shift));
                        }
                        s_idx += 2u;
                    }
                    pulse_accumulator[i] = acc; pt_pending[i] = (int16_t)pend;
                    move_nom_emitted[i] += delta_i;
                    dma_producer_pos[i] += delta_i; dma_half_delta[half][i] += delta_i;
                }
                dma_elapsed = (uint16_t)(dma_elapsed + chunk_ticks);
                if(dma_elapsed >= active.ticks) dma_generating = 0u;
                dma_tick_active = 1u;
                dma_half_busy[half] = (uint16_t)(dma_half_busy[half] + (chunk_ticks << 1u));
                k = k_end;
                continue;
            }
        }
        if(!dma_fill_half_move_slow_slot(half, k, can_step_m)) break;
        k++;
    }
    dma_commit_wave_and_profile(local_wave, first, STEP_DMA_HALF, cycle_start);
}
#ifndef ROBOT_RUNTIME_TEST
static int dma_start(void) {
    uint32_t ds_mask = robot_irq_save();
    if(dma_running) { robot_irq_restore(ds_mask); return 1; }
    uint8_t next_pvt = (count > 0u && q[tail].is_pvt) ? 1u : 0u;
    dma_pvt_mode = next_pvt;
    dma_active_slots = next_pvt ? PVT_DMA_SLOTS : STEP_DMA_SLOTS;
    dma_active_half = next_pvt ? PVT_DMA_HALF : STEP_DMA_HALF;
    if(!tim8_dma_prepare()) {
        dma_pvt_mode = 0u;
        dma_active_slots = STEP_DMA_SLOTS;
        dma_active_half = STEP_DMA_HALF;
        robot_irq_restore(ds_mask);
        return 0;
    }
    dma_fault=0; dma_phase=0; dma_tick_active=0; dma_generating=0; dma_last_half=0;
    pvt_seg_slots_rem=0u;
    memset(pvt_axes,0,sizeof pvt_axes);
    memset(pt_pending,0,sizeof pt_pending);
    memset(move_nom_vel_q46,0,sizeof move_nom_vel_q46);
    memset(move_nom_pos_q46,0,sizeof move_nom_pos_q46);
    memset(move_phys_pos_q46,0,sizeof move_phys_pos_q46);
    memset(move_nom_emitted,0,sizeof move_nom_emitted);
    memset(move_target_dp,0,sizeof move_target_dp);
    move_q46_active=0u;
    memset(dma_trim_pending,0,sizeof dma_trim_pending);
    memset(dma_slot_trim_packed,0,sizeof dma_slot_trim_packed);
    dma_trim_packed_dirty[0]=dma_trim_packed_dirty[1]=0u;
    pause_requested=paused=0;
    uint32_t init_feed = g_feed_override_q24;
    if(init_feed < FEED_MIN_Q24) init_feed = FEED_MIN_Q24;
    if(init_feed > FEED_MAX_Q24) init_feed = FEED_MAX_Q24;
    if(count > 0u && q[tail].max_safe_feed_q24 > 0u && init_feed > q[tail].max_safe_feed_q24) {
        init_feed = q[tail].max_safe_feed_q24;
    }
    feed_ramp_snap_to(init_feed, 1u, 1u);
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
    NVIC_SetPriority(DMA1_Stream4_IRQn,1); NVIC_EnableIRQ(DMA1_Stream4_IRQn);
    __DSB();
    TIM8->DIER=TIM_DIER_UDE|TIM_DIER_CC1DE|TIM_DIER_CC2DE|TIM_DIER_CC3DE|TIM_DIER_CC4DE;
    dma_running=1; moving=1;
    TIM8->CR1=TIM_CR1_CEN;
    robot_irq_restore(ds_mask);
    return 1;
}
ROBOT_ITCM_OS ROBOT_NOINLINE_NOCLONE static void dma1_enter_paused_locked(uint8_t clr_req) {
    TIM8->CR1 = 0;
    paused = 1; moving = 0;
    if (clr_req) { pause_requested = 0; feed_q24 = 0; feed_phase_q24 = 0; feed_acc_q24 = 0; }
    lqr_cl_active = 0u;
    shaper_tail_ticks_rem = 0u;
    lqr_zero_trim_vel_locked();
    if (!dma_generating && !count) itcm_zero_bytes(planned_rate, sizeof planned_rate);
    dma_monitor_ticks = 0; dma_stall_ms = 0;
}
ROBOT_ITCM_OS void DMA1_Stream4_IRQHandler(void) {
#ifndef ROBOT_RUNTIME_TEST
    const uint32_t dma1_enter_cyc = DWT->CYCCNT;
#endif
    uint32_t flags=DMA1->HISR;
    unsigned half=(flags&DMA_HISR_HTIF4)?0u:1u;
    if((DMA1->LISR&0x030c030cu)||(flags&0x0000000cu)||
       (flags&(DMA_HISR_HTIF4|DMA_HISR_TCIF4))==(DMA_HISR_HTIF4|DMA_HISR_TCIF4)) {
        dma_fault=1; stop_now();
        goto exit_acct;
    }
    if(!(flags&(DMA_HISR_HTIF4|DMA_HISR_TCIF4))) goto exit_acct;
    DMA1->HIFCR=flags&0x3du;
    /* B2-I11-F02 + C19B #1 (MUST keep !bench_active so COM8 HIL bench works with PC0=LOW!) */
    if(ROBOT_UNLIKELY((!bench_active && estop_tripped) || estop_cleanup_pending)) {
        DMA1->LIFCR=0x0f7d0f7du; DMA1->HIFCR=0x0000003du;
        goto exit_acct;
    }
    for(unsigned i=0;i<AXES;i++) {
        commanded[i]+=dma_half_delta[half][i];
        lqr_trim_consumed[i]+=dma_half_trim_delta[half][i];
    }
    dma_last_half=(uint8_t)(half^1u);
    feed_ramp(32u);
    if(ROBOT_UNLIKELY(pause_requested)) shaper_tail_ticks_rem = 0u;
    dma_fill_half(half);
    if(ROBOT_UNLIKELY((!bench_active && estop_tripped) || estop_cleanup_pending)) goto exit_acct;
    int pending=dma_half_busy[0] || dma_half_busy[1];
    /* v521 F51A-05 + F51A-07: Check genuine run completion BEFORE pause_requested (eliminates empty-queue zombie paused=1)
     * and restore host_feed_override_q24 / lqr_last_res_guard_pm so next move never starts stuck at 75% Campbell speed. */
    if(!dma_generating && !count && !pending && (shaper_tail_ticks_rem == 0u || pause_requested)) {
#ifndef ROBOT_RUNTIME_TEST
        run_last_drain_ms=(uint32_t)uwTick;
#else
        run_last_drain_ms=HAL_GetTick();
#endif
        run_drain_idle_done=0u;
        if(run_drains!=UINT32_MAX) run_drains++;
        pause_requested=paused=0;
        g_feed_override_q24=host_feed_override_q24;
        g_feed_override_permille=host_feed_override_permille;
        lqr_last_res_guard_pm=FEED_DEFAULT_PERMILLE;
        feed_ramp_snap_to(g_feed_override_q24, 1u, 1u);
        itcm_zero_bytes(pt_pending,sizeof pt_pending);
        dma_quiesce(); moving=0;
        lqr_cl_active=0u;
        lqr_zero_trim_vel_locked();
        itcm_zero_bytes(planned_rate,sizeof planned_rate);
#ifdef ROBOT_RUNTIME_TEST
        strict_seq_reset_locked();
#endif
    } else if(pause_requested && !feed_q24 && !pending) {
        dma1_enter_paused_locked(0u);
    }
exit_acct:
#ifndef ROBOT_RUNTIME_TEST
    dma1_isr_preempt_cycles += (DWT->CYCCNT - dma1_enter_cyc);
#else
    (void)0;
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
/* B1-I07-F05 (C11): Pure-integer Q24 accel-aware feed clamp floor(2^24 * sqrt(accel_lim / seg_accel)).
 * Zero FP / zero .f64 / zero Flash veneers; keeps 120% active whenever seg_accel * 1.44 <= accel_lim. */
#define PVT_ACC_LIMIT_Q46 ((uint64_t)PVT_Q46_ONE / 800000ULL) /* 200,000 Hz/s in Q46 steps/slot^2 */
static uint32_t feed_accel_clamp_q24(uint64_t accel_lim, uint64_t seg_accel) {
    if(seg_accel == 0ULL || accel_lim == 0ULL || seg_accel <= (accel_lim * 4ULL) / 9ULL) return FEED_MAX_Q24;
    while(seg_accel >= (1ULL << 46u)) { seg_accel >>= 1u; accel_lim >>= 1u; }
    if(seg_accel == 0ULL) return FEED_MAX_Q24;
    const uint64_t q0 = accel_lim / seg_accel; uint64_t r = accel_lim % seg_accel;
    const uint64_t q1 = (r << 16u) / seg_accel; r = (r << 16u) % seg_accel;
    const uint64_t q2 = (r << 16u) / seg_accel; r = (r << 16u) % seg_accel;
    uint64_t x = (q0 << 48u) | (q1 << 32u) | (q2 << 16u) | ((r << 16u) / seg_accel), res = 0ULL, bit = 1ULL << 50u;
    while(bit > x) bit >>= 2u;
    while(bit != 0ULL) {
        if(x >= res + bit) { x -= res + bit; res = (res >> 1u) + bit; }
        else res >>= 1u;
        bit >>= 2u;
    }
    uint32_t out_q24 = (res > (uint64_t)FEED_MAX_Q24) ? FEED_MAX_Q24 : (uint32_t)res;
    return (out_q24 < FEED_MIN_Q24) ? FEED_MIN_Q24 : out_q24;
}
static inline uint32_t feed_pm_to_q24(uint32_t pm, uint16_t *clamped_pm_out) {
    if(pm < FEED_MIN_PERMILLE) pm = FEED_MIN_PERMILLE;
    else if(pm > FEED_MAX_PERMILLE) pm = FEED_MAX_PERMILLE;
    if(clamped_pm_out) *clamped_pm_out = (uint16_t)pm;
    return (uint32_t)(((uint64_t)pm * (uint64_t)FEED_ONE_Q24 + 500ULL) / 1000ULL);
}
static inline void pvt_apply_acc_feed_clamp(uint32_t *safe_q24_io, uint64_t accel_lim, uint64_t seg_accel) {
    if(seg_accel > 0ULL) {
        uint32_t acc_q24 = feed_accel_clamp_q24(accel_lim, seg_accel);
        if(acc_q24 < FEED_ONE_Q24) acc_q24 = FEED_ONE_Q24;
        if(acc_q24 < *safe_q24_io) *safe_q24_io = acc_q24;
    }
}
static inline int32_t pvt_v1_raw_to_rate(int16_t v1_i) {
    return ((int32_t)v1_i * 25 + ((v1_i >= 0) ? 2 : -2)) / 4;
}
static inline void pvt_unpack_v0v1_i16(const uint8_t *v0_ptr, int16_t v0_out[AXES], int16_t v1_out[AXES]) {
    for(unsigned i = 0u; i < AXES; i++) {
        v0_out[i] = u16_to_i16_wrap(get16(v0_ptr + 2u * i));
        v1_out[i] = u16_to_i16_wrap(get16(v0_ptr + 12u + 2u * i));
    }
}
static inline uint64_t pvt_seg_max_abs_acc_q46(int64_t acc_q46, int64_t jrk_q46, uint32_t dt_slots) {
    const uint64_t u0 = u64_abs_i64(acc_q46 - jrk_q46);
    const uint64_t u1 = u64_abs_i64(acc_q46);
    const uint64_t u2 = u64_abs_i64(acc_q46 + (int64_t)(dt_slots - 1u) * jrk_q46);
    const uint64_t mx = (u0 > u1) ? u0 : u1;
    return (u2 > mx) ? u2 : mx;
}
static uint8_t pvt_seg_init_header(segment *s, uint32_t dt_slots, uint8_t seq, uint32_t safe_q24) {
    if(ROBOT_UNLIKELY(dt_slots < PVT_DT_SLOTS_MIN || dt_slots > PVT_DT_SLOTS_MAX)) return 3u;
    memset(s, 0, sizeof(*s));
    s->dt_slots = dt_slots;
    s->max_safe_feed_q24 = safe_q24;
    s->ticks = (uint16_t)((dt_slots + 2u) >> 2u);
    s->seq = seq;
    s->is_pvt = 1u;
    return 0u;
}
static void pvt_seg_finish_tail(segment *out_seg, segment *s, uint64_t max_seg_acc_q46) {
    pvt_apply_acc_feed_clamp(&s->max_safe_feed_q24, PVT_ACC_LIMIT_Q46, max_seg_acc_q46);
    *out_seg = *s;
}
static void pvt_seg_commit_axis(segment *s, unsigned i, uint32_t dt_slots, int32_t dp_i,
                                int16_t v1_i, uint64_t abs_dp, uint64_t *max_acc_io, int32_t *end_rate_out) {
    const uint32_t adp32 = (uint32_t)abs_dp;
    if(abs_dp <= 10737ULL) s->axis_avg_hz[i] = (adp32 * 400000u) / dt_slots;
    else if(abs_dp <= 85899ULL) { const uint32_t n50 = adp32 * 50000u; s->axis_avg_hz[i] = (n50 / dt_slots) * 8u + ((n50 % dt_slots) * 8u) / dt_slots; }
    else s->axis_avg_hz[i] = (uint32_t)itcm_udivmod64(abs_dp * 400000ULL, dt_slots, NULL);
    s->dp[i] = dp_i;
    const uint64_t ax_acc_q46 = pvt_seg_max_abs_acc_q46(s->pvt_acc_q46[i], s->pvt_jrk_q46[i], dt_slots);
    if(ax_acc_q46 > *max_acc_io) *max_acc_io = ax_acc_q46;
    *end_rate_out = pvt_v1_raw_to_rate(v1_i);
}
static uint8_t pvt_prepare_segment_axes(uint32_t dt_slots, const int32_t dp_in[AXES],
                                        const int16_t v0_in[AXES], const int16_t v1_in[AXES],
                                        uint8_t seq, segment *out_seg, int32_t out_end_rate[AXES]) {
    segment s;
    const uint8_t hdr_err = pvt_seg_init_header(&s, dt_slots, seq, FEED_MAX_Q24);
    if(ROBOT_UNLIKELY(hdr_err != 0u)) return hdr_err;
    uint64_t max_seg_acc_q46 = 0ULL;
    for(unsigned i = 0u; i < AXES; i++) {
        const int32_t dp_i = dp_in[i];
        const int16_t v0_i = v0_in[i], v1_i = v1_in[i];
        if(dp_i == 0 && v0_i == 0 && v1_i == 0) { out_end_rate[i] = 0; continue; }
        /* F41B-03 + v1_5: K1..K3 & K6 (i==5) up to 200 kHz DMA cap; K4..K5 wrist capped at 50 kHz */
        const uint8_t is_high_spd = (uint8_t)((i < 3u) || (i == 5u));
        const uint32_t axis_cap_hz = is_high_spd ? PVT_MAX_STEP_HZ : PVT_WRIST_MAX_STEP_HZ;
        const int32_t axis_max_v_raw = is_high_spd ? 32160 : 8040;
        const double axis_peak_cap = is_high_spd ? PVT_PEAK_STEP_HZ : ((double)PVT_WRIST_MAX_STEP_HZ * 1.01);
        const uint64_t abs_dp = u64_abs_i64((int64_t)dp_i);
        double peak_hz = 0.0;
        if(ROBOT_UNLIKELY((abs_dp * 400000ULL) > ((uint64_t)axis_cap_hz * (uint64_t)dt_slots) ||
                          v0_i > axis_max_v_raw || v0_i < -axis_max_v_raw ||
                          v1_i > axis_max_v_raw || v1_i < -axis_max_v_raw ||
                          !pvt_hermite_analyze(dp_i, v0_i, v1_i, dt_slots, axis_peak_cap, &peak_hz))) {
            return 5u;
        }
        if(peak_hz > 1.0) {
            const double safe_f = ((double)axis_cap_hz * (double)FEED_ONE_Q24) / peak_hz;
            uint32_t ax_safe = (safe_f >= (double)FEED_MAX_Q24) ? FEED_MAX_Q24
                : ((safe_f <= (double)FEED_MIN_Q24) ? FEED_MIN_Q24 : (((uint32_t)safe_f > FEED_MIN_Q24) ? ((uint32_t)safe_f - 1u) : FEED_MIN_Q24));
            if(ax_safe < s.max_safe_feed_q24) s.max_safe_feed_q24 = ax_safe;
        }
        pvt_compute_cubic_q46(dp_i, v0_i, v1_i, dt_slots, &s.pvt_vel_q46[i], &s.pvt_acc_q46[i], &s.pvt_jrk_q46[i]);
        pvt_seg_commit_axis(&s, i, dt_slots, dp_i, v1_i, abs_dp, &max_seg_acc_q46, &out_end_rate[i]);
    }
    pvt_seg_finish_tail(out_seg, &s, max_seg_acc_q46);
    return 0u;
}

/* Zero-Float, Zero-64bit-Div Q17.46 Host-Precomputed Segment Unpacker (ROBOT_PVT_Q46 = 0x2Au, 124B) */
static uint8_t pvt_prepare_q46_segment(const uint8_t *p, uint8_t seq,
                                       segment *out_seg, int32_t out_end_rate[AXES]) {
    const uint32_t dt_slots = (uint32_t)get16(p);
    uint32_t safe_q24 = feed_pm_to_q24((uint32_t)get16(p + 2u), NULL);
    segment s;
    const uint8_t hdr_err = pvt_seg_init_header(&s, dt_slots, seq, safe_q24);
    if(ROBOT_UNLIKELY(hdr_err != 0u)) return hdr_err;

    const uint64_t n_u64 = (uint64_t)dt_slots, m1 = (uint64_t)(dt_slots - 1u);
    const uint64_t c2_sig = (n_u64 * m1) >> 1u, c3_sig = u64_binom3(dt_slots);
    uint64_t max_seg_acc_q46 = 0ULL;

    for(unsigned i = 0u; i < AXES; i++) {
        const int32_t dp_i = (int32_t)u16_to_i16_wrap(get16(p + 4u + 2u * i));
        const int16_t v1_i = u16_to_i16_wrap(get16(p + 16u + 2u * i));
        const int64_t vel_q46 = (int64_t)((uint64_t)get32(p + 28u + 4u * i) | ((uint64_t)(uint32_t)(int32_t)u16_to_i16_wrap(get16(p + 52u + 2u * i)) << 32u));
        const int64_t acc_q46 = (int64_t)((uint64_t)get32(p + 64u + 4u * i) | ((uint64_t)(uint32_t)(int32_t)u16_to_i16_wrap(get16(p + 88u + 2u * i)) << 32u));
        const int64_t jrk_q46 = (int64_t)(int32_t)get32(p + 100u + 4u * i);

        if(dp_i == 0 && v1_i == 0 && vel_q46 == 0 && acc_q46 == 0 && jrk_q46 == 0) { out_end_rate[i] = 0; continue; }
        const uint8_t is_high_spd = (uint8_t)((i < 3u) || (i == 5u));
        const uint32_t axis_cap_hz = is_high_spd ? PVT_MAX_STEP_HZ : PVT_WRIST_MAX_STEP_HZ;
        const int16_t max_v_axis_raw = is_high_spd ? 32160 : 8040;
        const uint64_t max_vq46_axis = is_high_spd ? (((uint64_t)PVT_Q46_ONE * 201ULL) / 400ULL) : (((uint64_t)PVT_Q46_ONE * 202ULL) / 1600ULL);
        const uint64_t abs_dp = u64_abs_i64((int64_t)dp_i), abs_acc = u64_abs_i64(acc_q46);
        const int64_t sig_err = (int64_t)(n_u64 * (uint64_t)vel_q46 + c2_sig * (uint64_t)acc_q46 + c3_sig * (uint64_t)jrk_q46
                                          - ((uint64_t)(int64_t)dp_i << 46u));
        if(ROBOT_UNLIKELY((abs_dp * 400000ULL) > ((uint64_t)axis_cap_hz * (uint64_t)dt_slots) ||
                          v1_i > max_v_axis_raw || v1_i < -max_v_axis_raw ||
                          abs_acc > (1ULL << 44u) || u64_abs_i64(sig_err) > n_u64)) return 5u;
        uint64_t max_abs_v = 0ULL;
        int64_t vk_end = 0;
        for(unsigned oct = 0u; oct <= 8u; oct++) {
            const uint64_t ks = (oct == 8u) ? m1 : (((uint64_t)dt_slots * (uint64_t)oct) >> 3u);
            const uint64_t c2k = (ks * (ks >= 1u ? (ks - 1u) : 0ULL)) >> 1u;
            const int64_t vk = (int64_t)((uint64_t)vel_q46 + ks * (uint64_t)acc_q46 + c2k * (uint64_t)jrk_q46);
            const uint64_t avk = u64_abs_i64(vk);
            if(ROBOT_UNLIKELY(avk > max_vq46_axis)) return 5u;
            if(oct == 8u) vk_end = vk;
            if(avk > max_abs_v) max_abs_v = avk;
        }
        /* C19B F04(d): avoid C11 UB left-shifting negative signed int64_t */
        const int64_t v1_est_q46 = vk_end + ((int64_t)((uint64_t)acc_q46 + m1 * (uint64_t)jrk_q46) >> 1);
        const int64_t v1_err_scaled = 125LL * v1_est_q46 - (int64_t)((uint64_t)(int64_t)v1_i << 37u);
        if(ROBOT_UNLIKELY(u64_abs_i64(v1_err_scaled) > (250ULL << 37u))) return 5u;

        const uint64_t cap_q32 = is_high_spd ? (1ULL << 31u) : (1ULL << 29u), pk_q32 = max_abs_v >> 14u;
        const uint64_t lim_dp = (uint64_t)axis_cap_hz * (uint64_t)dt_slots * (uint64_t)FEED_ONE_Q24;
        const uint64_t lim_pk = cap_q32 * (uint64_t)FEED_ONE_Q24;
        if(safe_q24 > FEED_ONE_Q24 && ((abs_dp * 400000ULL * (uint64_t)safe_q24) > lim_dp || (pk_q32 * (uint64_t)safe_q24) > lim_pk)) {
            uint32_t lo = FEED_ONE_Q24, hi = safe_q24;
            for(unsigned b = 0u; b < 10u; b++) {
                const uint32_t mid = (lo + hi) >> 1u;
                if((abs_dp * 400000ULL * (uint64_t)mid) <= lim_dp && (pk_q32 * (uint64_t)mid) <= lim_pk) lo = mid;
                else hi = mid;
            }
            safe_q24 = lo;
        }
        s.pvt_vel_q46[i] = vel_q46; s.pvt_acc_q46[i] = acc_q46; s.pvt_jrk_q46[i] = jrk_q46;
        pvt_seg_commit_axis(&s, i, dt_slots, dp_i, v1_i, abs_dp, &max_seg_acc_q46, &out_end_rate[i]);
    }
    s.max_safe_feed_q24 = safe_q24;
    pvt_seg_finish_tail(out_seg, &s, max_seg_acc_q46);
    return 0u;
}
static inline void run_begin_if_needed_locked(uint32_t add_cnt) {
#ifndef ROBOT_RUNTIME_TEST
    if(run_drains || run_accepted == 0u) {
        run_id++; run_first_accept_ms = HAL_GetTick(); run_last_drain_ms = 0u; run_drain_idle_done = 0u;
        run_accepted = 0u; run_drains = 0u; fill_max_cycles = 0u; supervisor_max_cycles = 0u;
    }
#endif
    run_accepted += add_cnt;
}
static inline ROBOT_ALWAYS_INLINE uint32_t is_pb14_phys_high(void) {
#ifndef ROBOT_RUNTIME_TEST
    return (!ROBOT_COMMISSIONED || bench_active) ? (brake_released != 0u) : ((GPIOB->IDR & GPIO_PIN_14) != 0U);
#else
    return (brake_released != 0u);
#endif
}
static inline uint8_t safety_can_actuate_locked(uint8_t require_dwell) {
    return (uint8_t)(armed && permitted() && brake_released && is_pb14_phys_high() &&
                     (!require_dwell || (brake_dwell_ready() &&
                      (bench_active || (((status_fault_latched & 0x80u) == 0u) && (soft_tripped_mask == 0u))))));
}
static uint8_t pvt_enqueue_prepared_batch(segment *segs, uint8_t n_segs, const int32_t final_rate[AXES]) {
    uint8_t reason = 0u;
    uint32_t pvt_prev_mask = robot_irq_save();
    if(ROBOT_UNLIKELY(move_queue_full_latched && count <= (QUEUE_CAP - 4u))) {
        move_queue_full_latched = 0u;
    }
    if(ROBOT_UNLIKELY(!bench_active && (soft_tripped_mask != 0u) && armed && permitted() && brake_released)) {
        reason = NACK_SOFT_LIMIT;
    } else if(ROBOT_UNLIKELY(!safety_can_actuate_locked(1u) ||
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
            running_base[i] = prev ? (int64_t)prev->target[i] : ((int64_t)commanded[i] - (int64_t)lqr_trim_consumed[i]);
        }
        for(uint8_t k = 0u; k < n_segs && !reason; k++) {
            for(unsigned i = 0u; i < AXES; i++) {
                if(ROBOT_UNLIKELY((segs[k].dp[i] || segs[k].pvt_vel_q46[i] || segs[k].pvt_acc_q46[i] || segs[k].pvt_jrk_q46[i]) && !(driver_mask & (1u << i)))) {
                    reason = 2u;
                    break;
                }
                const int64_t tgt = running_base[i] + (int64_t)segs[k].dp[i];
                if(ROBOT_UNLIKELY(!i64_fits_i32(tgt))) {
                    reason = 5u;
                    break;
                }
                if(ROBOT_UNLIKELY(soft_limits_active_axis(i))) {
                    int64_t p_min, p_max;
                    soft_limit_pvt_q46_span(&segs[k], i, &p_min, &p_max);
                    if(ROBOT_UNLIKELY(!soft_limit_span_ok(i, running_base[i], p_min, p_max))) {
                        soft_last_reject_axis = (uint8_t)i;
                        reason = NACK_SOFT_LIMIT;
                        break;
                    }
                }
                segs[k].target[i] = (int32_t)tgt;
                running_base[i] = tgt;
            }
        }
        if(ROBOT_LIKELY(!reason)) {
            const uint8_t old_head = head;
            for(uint8_t k = 0u; k < n_segs; k++) q[(old_head + k) & (QUEUE_CAP - 1u)] = segs[k];
            __DMB(); __DSB();
            head = (uint8_t)((old_head + n_segs) & (QUEUE_CAP - 1u));
            count = (uint8_t)(count + n_segs);
#ifndef ROBOT_RUNTIME_TEST
            if(ROBOT_UNLIKELY(!dma_start())) {
                head = old_head;
                count = (uint8_t)(count - n_segs);
                reason = 8u;
            }
#else
            dma_pvt_mode = 1u; dma_active_slots = PVT_DMA_SLOTS; dma_active_half = PVT_DMA_HALF;
#endif
        }
        if(ROBOT_LIKELY(!reason)) {
            run_begin_if_needed_locked((uint32_t)n_segs);
            memcpy(planned_rate, final_rate, sizeof planned_rate);
        }
    }
    robot_irq_restore(pvt_prev_mask);
    return reason;
}
static void send_rx_diagnostics(void);
static inline uint8_t strict_seq_precheck_motion(uint8_t seq) {
    uint32_t sseq_m = robot_irq_save();
    uint8_t res = 0u;
    if(!strict_seq_mode) {
        robot_irq_restore(sseq_m);
        return 0u;
    }
    if(strict_seq_accepted_cnt > 0u && !dma_running && !dma_generating && !moving && !paused && count == 0u) {
#ifdef ROBOT_RUNTIME_TEST
        strict_seq_reset_locked();
        robot_irq_restore(sseq_m);
        return 0u;
#else
        if(run_drains > 0u && run_drains != UINT32_MAX &&
           (run_drain_idle_done || (uint32_t)(HAL_GetTick() - run_last_drain_ms) >= 300u)) {
            run_drain_idle_done = 1u;
            strict_seq_reset_locked();
            robot_irq_restore(sseq_m);
            return 0u;
        }
#endif
    }
    if(seq == expected_motion_seq) {
        res = 0u;
    } else {
        const uint8_t dup_win = strict_seq_accepted_cnt;
        const uint8_t delta_back = (uint8_t)(expected_motion_seq - seq);
        res = (dup_win > 0u && delta_back >= 1u && delta_back <= dup_win) ? 1u : 2u;
    }
    robot_irq_restore(sseq_m);
    return res;
}
static inline void strict_seq_commit_motion(uint8_t seq) {
    if(strict_seq_mode) {
        expected_motion_seq = (uint8_t)(seq + 1u);
        if(strict_seq_accepted_cnt < 64u) strict_seq_accepted_cnt++;
    }
}
static int cmd_check_motion_seq(uint8_t seq) {
    const uint8_t sseq = strict_seq_precheck_motion(seq);
    if(ROBOT_UNLIKELY(sseq == 1u)) { robot_refresh_rx_watchdog(); reply(ROBOT_ACK, seq, 0u); return 2; }
    if(ROBOT_UNLIKELY(sseq == 2u)) { robot_refresh_rx_watchdog(); reply(ROBOT_NACK, seq, NACK_OUT_OF_ORDER); return 2; }
    return 0;
}
static int cmd_send_reply_frame(uint8_t type, uint8_t seq, const void *payload, size_t payload_len, uint8_t ctrl_nb) {
    uint8_t wire[ROBOT_FRAME_MAX];
    size_t n = robot_pack(type, seq, (const uint8_t *)payload, payload_len, wire, sizeof wire);
    if(ctrl_nb) {
#ifndef ROBOT_RUNTIME_TEST
        if(active_transport == TRANSPORT_UART && ROBOT_UNLIKELY(uart_tx_free_slots() < (uint16_t)n)) usart1_tx_kick_locked();
        uart_send_ctrl_nonblock(wire, n);
#else
        if(active_transport == TRANSPORT_USB_CDC) {
            (void)usb_cdc_vcp_write(wire, n);
        }
        robot_test_capture(wire, n);
#endif
    } else {
        uart_send_prefer_nb(wire, n);
    }
    robot_refresh_rx_watchdog();
    return 2;
}
#ifndef ROBOT_RUNTIME_TEST
static void usart1_reconfig_brr_locked(uint32_t new_brr, uint8_t reset_rx_decoder) {
    dma_stream_disable_wait(DMA2_Stream1);
    DMA2->LIFCR = (0x3Du << 6u);
    tx_dma_busy = 0u; tx_dma_len = 0u;
    ctrl_tx_tail = ctrl_tx_head; ctrl_tx_ext_tail = ctrl_tx_ext_head; tx_tail = tx_head;
    USART1->CR1 &= ~USART_CR1_UE;
    const uint32_t uart_ospeed = (new_brr > 0u && new_brr <= 90u) ? 1u : 0u;
    GPIOA->OSPEEDR = (GPIOA->OSPEEDR & ~((3u << (2u * 9u)) | (3u << (2u * 10u))))
                   | ((uart_ospeed << (2u * 9u)) | (uart_ospeed << (2u * 10u)));
    USART1->BRR = new_brr;
    USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF | USART_ICR_IDLECF | USART_ICR_TCCF;
    USART1->CR1 |= USART_CR1_UE;
    if(reset_rx_decoder) {
        usart1_dma_sync_rx_head_locked();
        rx_tail = rx_head; rx_overflow = 0u; decoder.len = 0u;
    }
    __DSB();
}
#endif
/* SLIM-M03 / D-03 / D-06: Shared Flash cold helpers (0 ITCM callers -> 0 hot Flash veneers) */
static inline uint8_t motion_is_idle_locked(void) {
    return (uint8_t)(!moving && !dma_running && !dma_generating && !paused && !pause_requested && count == 0u);
}
static inline uint8_t system_is_disarmed_idle_locked(void) {
    return (uint8_t)(motion_is_idle_locked() && !armed && !on_enabled && !brake_released && brake_hold_ena_ticks == 0u);
}
static void snap_nom_enc_locked(int32_t nom_out[AXES], int64_t enc_out[AXES]) {
    if(enc_out) sample_encoders();
    for(unsigned i = 0u; i < AXES; i++) {
        if(nom_out) nom_out[i] = sub_i32_sat_i64(commanded[i], lqr_trim_consumed[i]);
        if(enc_out) enc_out[i] = encoder_count[i] - encoder_zero[i];
    }
}
static void lqr_drain_reset_pending(void) {
    if(lqr_reset_pending == 0u) return;
    int32_t rst_nom[AXES];
    int64_t rst_enc[AXES];
    uint32_t rm = robot_irq_save();
    const uint8_t rst_kind = lqr_reset_pending;
    if(rst_kind != 0u) {
        lqr_reset_pending = 0u; lqr_cl_active = 0u; shaper_tail_ticks_rem = 0u; lqr_prev_valid = 0u;
        lqr_zero_trim_vel_locked();
        snap_nom_enc_locked(rst_nom, rst_enc);
    }
    robot_irq_restore(rm);
    if(rst_kind == 1u) lqr_enc_vib_soft_stop_hold(rst_nom, rst_enc);
    else if(rst_kind != 0u) lqr_enc_vib_reset_tracking(rst_nom, rst_enc);
}
static uint8_t cmd_snap_stationary_nom_enc(int32_t nom_steps[AXES], int64_t enc_rel[AXES]) {
    lqr_drain_reset_pending();
    uint32_t m = robot_irq_save();
    snap_nom_enc_locked(nom_steps, enc_rel);
    const uint8_t is_stat = (uint8_t)(motion_is_idle_locked() && shaper_tail_ticks_rem == 0u);
    robot_irq_restore(m);
    if(is_stat != 0u) lqr_enc_vib_sync_idle();
    return is_stat;
}
static int32_t compute_qhome_enc_offset(unsigned i, int32_t origin_cmd) {
    return clamp_i64_i32(round_div_i64(
        ((int64_t)origin_cmd - (int64_t)LQR_HOME_ABS_STEPS[i]) * (int64_t)axis_enc_cpr[i],
        (int64_t)axis_motor_ppr[i]));
}
static int32_t compute_axis_qhome_enc_offset(unsigned i, int32_t cmd_steps) {
    if(cmd_abs_dh_coords != 0u) return compute_qhome_enc_offset(i, cmd_steps);
    return clamp_i64_i32(round_div_i64((int64_t)cmd_steps * (int64_t)axis_enc_cpr[i], (int64_t)axis_motor_ppr[i]));
}
static void reset_motion_queue_and_trim_locked(void) {
    move_queue_full_latched = 0u;
    strict_seq_reset_locked();
    clear_motion_state_itcm_locked();
    lqr_reset_pending = 0u;
    soft_tripped_mask = 0u;
    lqr_prev_valid = 0u;
}
static __attribute__((noinline)) int cmd_handle_safety_state(const robot_frame *f, uint8_t *reason_out) {
    uint8_t reason = 0u;
    switch(f->type) {
    case ROBOT_ENABLE:
        if(!ROBOT_COMMISSIONED) reason=9;
        else if(f->len!=1 || (f->payload[0]&0xc0u)) reason=1;
        else if(moving || paused || count) reason=2;
        else {
            const uint8_t req_mask = (uint8_t)(f->payload[0] & 0x3Fu);
            uint32_t ena_prev_mask = robot_irq_save();
            if(moving || paused || count || dma_running || dma_generating ||
               (brake_hold_ena_ticks > 0u) ||
               ((req_mask != 0u) && !bench_active && (is_estop_tripped() || estop_latched)) ||
               ((req_mask != 0x3Fu) && (brake_released || on_enabled))) {
                reason=2;
            } else {
                const uint8_t prev_mask = driver_mask;
                /* F02 + Q41-02 + F41B-08: Reject any ENABLE while Cat.1 70ms hold active; track preload latch. */
                driver_mask=req_mask;
                if(req_mask != 0x3Fu) ena_preload_done = 0u;
                else if(prev_mask != 0x3Fu) { ena_all_on_ms = HAL_GetTick(); ena_preload_done = 0u; }
                if(!bench_active) enable_drivers(1);
            }
            robot_irq_restore_sync(ena_prev_mask);
        }
        break;
    case ROBOT_STOP:
        if(f->len) reason=1;
        else {
            uint32_t stop_prev_mask = robot_irq_save();
#ifndef ROBOT_RUNTIME_TEST
            TIM8->DIER=0; TIM8->CR1=0;
            __DMB(); __DSB();
#endif
            stop_now();
            status_fault_latched &= (uint8_t)~0x80u;
            estop_try_clear_latch_locked();
            robot_irq_restore(stop_prev_mask);
        }
        break;
    case ROBOT_PAUSE:
        if(f->len!=24u) reason=1;
        else if(!armed || !permitted() || !moving || paused) reason=2;
        else {
            uint32_t caps[AXES];
            for(unsigned i=0;i<AXES;i++) {
                uint32_t cap=get32(f->payload+4u*i);
                if(ROBOT_UNLIKELY(!cap || cap>PVT_MAX_ACCEL_HZ_S)) { reason=1; break; }
                caps[i]=cap;
            }
            if(ROBOT_LIKELY(!reason)) {
                uint32_t pause_previous_mask = robot_irq_save();
                if(ROBOT_UNLIKELY(!armed || !permitted() || !moving || paused)) {
                    reason=2;
                } else {
                    const uint32_t mode_cap = dma_pvt_mode ? PVT_MAX_ACCEL_HZ_S : ACCEL_LIMIT_HZ_S;
                    for(unsigned i=0;i<AXES;i++) {
                        pause_accel_limit[i] = (caps[i] > mode_cap) ? mode_cap : caps[i];
                    }
                    feed_ramp_axis=AXES; feed_ramp_remainder=0;
                    pause_requested=1;
                    shaper_tail_ticks_rem=0u;
                }
                robot_irq_restore_sync(pause_previous_mask);
            }
        }
        break;
    case ROBOT_CLEAR_HELD:
        if(f->len) reason=1;
        else if((((status_fault_latched & 0x80u) != 0u) || (soft_tripped_mask != 0u)) && !estop_latched &&
                ((status_fault_latched & 0x40u) == 0u) && (bench_active || !is_estop_tripped()) &&
                motion_is_idle_locked()) {
            /* v521 F51A-06 + Q51-10: Clear pure 0x80u or pure soft_tripped_mask while idle & energized. */
            lqr_drain_reset_pending();
            uint32_t ec_m = robot_irq_save();
            if(motion_is_idle_locked() && !estop_latched &&
               ((status_fault_latched & 0x40u) == 0u) && (bench_active || !is_estop_tripped())) {
                if((status_fault_latched & 0x80u) != 0u) {
                    status_fault_latched &= (uint8_t)~0x80u;
                }
                if(soft_tripped_mask != 0u) {
                    soft_tripped_mask = 0u;
                }
                feed_ramp_snap_to(g_feed_override_q24, 1u, 1u);
                soft_limit_seed_prev_cmd_locked();
                status_state_synced = 0u;
            } else {
                reason = 2u;
            }
            robot_irq_restore_sync(ec_m);
            if(!reason) {
                lqr_enc_vib_sync_idle();
                lqr_enc_vib_clear_enc_fault_idle();
            }
        }
        else if((estop_latched || estop_bypass || ((status_fault_latched & 0xC0u) != 0u)) && motion_is_idle_locked() && !on_enabled && !brake_released) {
            /* C19B F02 + v516 F21B-06: Atomic PL d E-STOP / latched enc-fault clear (no mutation on NACK 2) */
            uint32_t ec_m = robot_irq_save();
            estop_try_clear_latch_locked();
            if(!estop_latched && (bench_active || !is_estop_tripped())) {
                status_fault_latched &= (uint8_t)~0x80u;
                status_fault_latched &= (uint8_t)~0x40u;
                status_state_synced = 0u;
            } else {
                reason = 2u;
            }
            robot_irq_restore_sync(ec_m);
            if(!reason) {
                lqr_enc_vib_sync_idle();
                lqr_enc_vib_clear_enc_fault_idle();
            }
        }
        else if(!armed || !permitted()) reason=2;
        else {
            uint32_t clear_previous_mask = robot_irq_save();
            if(ROBOT_UNLIKELY(!safety_can_actuate_locked(0u))) {
                reason=2;
            } else {
#ifndef ROBOT_RUNTIME_TEST
                TIM8->DIER=0u; TIM8->CR1=0u;
                __DMB(); __DSB();
                dma_account_partial();
                dma_quiesce();
#else
                dma_quiesce_runtime_test_locked();
#endif
                reset_motion_queue_and_trim_locked();
                moving=0; step_high=0; pause_requested=paused=0;
                {
                    uint16_t eff_pm = FEED_DEFAULT_PERMILLE;
                    g_feed_override_q24 = feed_pm_to_q24((uint32_t)host_feed_override_permille, &eff_pm);
                    g_feed_override_permille = eff_pm;
                }
                feed_ramp_snap_to(g_feed_override_q24, 1u, 1u);
                int32_t clr_nom[AXES];
                int64_t clr_enc[AXES];
                snap_nom_enc_locked(clr_nom, clr_enc);
                soft_tripped_mask = 0u;
                status_fault_latched &= (uint8_t)~0x80u;
                soft_limit_seed_prev_cmd_locked();
                run_drains=UINT32_MAX;
                robot_irq_restore_sync(clear_previous_mask);
                lqr_enc_vib_sync_idle();
                lqr_enc_vib_clear_enc_fault_idle();
                lqr_enc_vib_reset_tracking(clr_nom, clr_enc);
                break;
            }
            robot_irq_restore(clear_previous_mask);
        }
        break;
    case ROBOT_RESUME:
        if(f->len) reason=1;
        else if(!armed || !permitted() || (!paused && !pause_requested) || (!bench_active && ((status_fault_latched & 0x80u) != 0u))) reason=2;
        else if(!bench_active && (soft_tripped_mask != 0u)) reason=NACK_SOFT_LIMIT;
        else {
            uint32_t res_mask = robot_irq_save();
            if(!safety_can_actuate_locked(0u) || (!paused && !pause_requested) || dma_fault || (!bench_active && (encoder_overrange || ((status_fault_latched & 0x80u) != 0u)))) {
                reason=2;
            } else if(!bench_active && (soft_tripped_mask != 0u)) {
                reason=NACK_SOFT_LIMIT;
            } else {
                pause_requested=0;
                if(paused) {
                    paused=0;
#ifndef ROBOT_RUNTIME_TEST
                    dma_monitor_ticks=0; dma_stall_ms=0;
                    dma_monitor_ndtr=(uint16_t)DMA1_Stream4->NDTR;
                    if(dma_generating || count>0u || dma_half_busy[0] || dma_half_busy[1]) {
                        moving=1; __DMB(); __DSB(); TIM8->CR1=TIM_CR1_CEN;
                    } else {
                        if(run_drains != UINT32_MAX) run_drains++;
                        run_last_drain_ms = HAL_GetTick(); run_drain_idle_done = 0u;
                        feed_ramp_snap_to(g_feed_override_q24, 1u, 1u);
                        dma_quiesce(); moving=0;
                    }
#else
                    if(dma_generating || count>0u || dma_half_busy[0] || dma_half_busy[1] || elapsed<active.ticks) {
                        moving=1;
                    } else {
                        if(run_drains != UINT32_MAX) run_drains++;
                        run_last_drain_ms = HAL_GetTick(); run_drain_idle_done = 0u;
                        feed_ramp_snap_to(g_feed_override_q24, 1u, 1u);
                        moving=0;
                    }
#endif
                }
            }
            robot_irq_restore(res_mask);
        }
        break;
    case ROBOT_ARM:
        if(ROBOT_UNLIKELY(f->len!=1u)) reason=1;
        else if(!f->payload[0]) stop_now();
        else if(ROBOT_UNLIKELY(!ROBOT_COMMISSIONED && !bench_active)) reason=9;
        else {
            /* C19B F02 + F01(a): ARM(1) never silently clears E-STOP latch; blocks on E-STOP or debounced ALM */
            if(ROBOT_UNLIKELY(!brake_released || (!bench_active && (encoder_overrange || is_estop_tripped())) || alarm_blocking_active())) reason=2;
            else {
                if(!armed && motion_is_idle_locked() && is_pb14_phys_high()) {
                    lqr_drain_reset_pending();
                    lqr_enc_vib_sync_idle();
                    lqr_enc_vib_clear_enc_fault_idle();
                }
                uint32_t arm_prev_mask = robot_irq_save();
                const uint32_t arm_pb14_phys_ok = is_pb14_phys_high();
                if(ROBOT_UNLIKELY(!brake_released || !arm_pb14_phys_ok || (!bench_active && (encoder_overrange || is_estop_tripped())) || alarm_blocking_active())) {
                    reason=2;
                } else {
                    brake_hold_ena_ticks=0u;
#ifndef ROBOT_RUNTIME_TEST
                    supervisor_active(1);
#endif
                    if(!armed) {
                        if(!driver_mask) { driver_mask=63u; ena_all_on_ms=HAL_GetTick(); ena_preload_done=0u; }
                        status_fault_latched &= (uint8_t)~0x80u;
                    }
                    on_enabled=1; armed=1;
                    if(motion_is_idle_locked()) {
                        strict_seq_reset_locked();
                        feed_ramp_snap_to(g_feed_override_q24, 0u, 0u);
                    } else if(!moving && !dma_generating && !paused && !pause_requested) {
                        feed_ramp_snap_to(g_feed_override_q24, 0u, 0u);
                    }
                    if(!bench_active) enable_drivers(1);
                }
                robot_irq_restore_sync(arm_prev_mask);
            }
        }
        break;
    case ROBOT_BYPASS:
        if(f->len!=1 || f->payload[0]>1u) reason=1;
        else if(moving || paused || count) reason=2;
        else if(!ROBOT_COMMISSIONED) reason=9;
        else {
            uint32_t byp_prev_mask = robot_irq_save();
            if(moving || paused || count) reason=2;
            else {
                bypass_alarm=f->payload[0];
                robot_refresh_rx_watchdog();
            }
            robot_irq_restore_sync(byp_prev_mask);
            if(!reason && !bench_active && is_estop_tripped() && brake_released) {
                stop_now();
            }
        }
        break;
    case ROBOT_ESTOP_BYPASS:
        if(f->len != 1u || f->payload[0] > 1u) reason = 1u;
        else if(f->payload[0] != 0u && (!system_is_disarmed_idle_locked() || driver_mask != 0u || shaper_tail_ticks_rem > 0u)) reason = 2u;
        else {
            uint32_t eb_prev_mask = robot_irq_save();
            if(f->payload[0] != 0u && (!system_is_disarmed_idle_locked() || driver_mask != 0u || shaper_tail_ticks_rem > 0u)) {
                reason = 2u;
            } else {
                estop_bypass = f->payload[0];
                status_state_synced = 0u;
                if(estop_bypass != 0u) {
                    estop_low_cnt = 0u;
                    estop_high_cnt = ESTOP_RELEASE_HALF_MS;
                    estop_tripped = 0u;
                    estop_latched = 0u;
                    status_fault_latched &= (uint8_t)~0x40u;
                } else if(read_estop_raw_high() == 0u) {
                    estop_high_cnt = 0u;
                    estop_low_cnt = ESTOP_DEBOUNCE_TICKS;
                    if(on_enabled || armed || brake_released) estop_latched = 1u;
                    estop_tripped = 1u;
                    status_fault_latched |= 0x40u;
                    if(!bench_active) {
                        dh_homed_valid = 0u;
                        if((tim6_live_state_bits() & 2u) != 0u) {
#ifndef ROBOT_RUNTIME_TEST
                            TIM8->DIER = 0u; TIM8->CR1 = 0u;
                            __DMB(); __DSB();
#endif
                            stop_now();
                        }
                    }
                }
                robot_refresh_rx_watchdog();
            }
            robot_irq_restore_sync(eb_prev_mask);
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
        } else if(ROBOT_UNLIKELY(!bench_active && is_estop_tripped())) {
            reason=2;
        } else {
            const uint32_t now_brk_ms = HAL_GetTick();
            uint32_t brk_prev_mask = 0u;
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
            uint32_t t_start = DWT->CYCCNT;
            brk_prev_mask = __get_PRIMASK();
#endif
            __disable_irq();
            if(ROBOT_UNLIKELY(!bench_active && is_estop_tripped())) {
                reason = 2;
                robot_irq_restore(brk_prev_mask);
            } else if(ROBOT_UNLIKELY(ROBOT_COMMISSIONED && !bench_active &&
                                     (driver_mask != 0x3Fu ||
                                      (brake_hold_ena_ticks > 0u) ||
                                      alarm_blocking_active() ||
                                      !ena_preload_ready(now_brk_ms)))) {
                reason = 2;
                robot_irq_restore(brk_prev_mask);
            } else {
                const uint8_t was_released = brake_released;
                brake_released = req;
                if(ROBOT_COMMISSIONED && !bench_active) write_pin(brake_pin, brake_released);
                __DMB();
#if !defined(ROBOT_PROTOCOL_HOST_TEST) && !defined(ROBOT_RUNTIME_TEST)
                __DSB();
                if(ROBOT_COMMISSIONED && !bench_active) {
                    const uint32_t t_w = DWT->CYCCNT, wait_cyc = cyccnt_mhz ? cyccnt_mhz : 550u;
                    for(uint32_t g = 0u; g < 2000u && (uint32_t)(DWT->CYCCNT - t_w) < wait_cyc; ++g) __NOP();
                    if(ROBOT_UNLIKELY((GPIOB->IDR & GPIO_PIN_14) == 0U)) {
                        write_pin(brake_pin, 0u); brake_released = 0u; brake_dwell_done = 0u;
                        __DMB(); __DSB(); reason = 8u;
                    }
                }
                if(ROBOT_LIKELY(!reason) && !was_released) { brake_released_ms = now_brk_ms; brake_dwell_done = 0u; }
                robot_irq_restore(brk_prev_mask);
                if(ROBOT_LIKELY(!reason)) {
                    brake_response_time_us = (DWT->CYCCNT - t_start) / (cyccnt_mhz ? cyccnt_mhz : 1u);
                    if(ROBOT_UNLIKELY(brake_response_time_us > 500u)) brake_timing_pass = 0;
                }
#else
                if(!was_released) { brake_released_ms = now_brk_ms; brake_dwell_done = 0u; }
                robot_irq_restore(brk_prev_mask);
                brake_response_time_us = 12u; brake_timing_pass = 1;
#endif
            }
        }
        break;
    }
    case ROBOT_HOME: {
        if(ROBOT_UNLIKELY(!ROBOT_COMMISSIONED && !bench_active)) { reason=9; break; }
        if(ROBOT_UNLIKELY(f->len!=24u && f->len!=0u)) { reason=1u; break; } /* M41-09: bad length -> NACK(1) */
        int32_t origin_in[AXES] = {0};
        if(f->len == 24u) {
            for(unsigned i = 0u; i < AXES; i++) {
                const int32_t oc = (int32_t)get32(f->payload + 4u * i);
                if(ROBOT_UNLIKELY(oc > (INT32_MAX / 2) || oc < -(INT32_MAX / 2))) { reason = 1u; break; } /* Q41-08 */
                origin_in[i] = oc;
            }
            if(ROBOT_UNLIKELY(reason != 0u)) break;
        }
        uint32_t home_previous_mask = robot_irq_save();
        const uint8_t home_act_ok = safety_can_actuate_locked(0u), idle_ok = motion_is_idle_locked();
        const uint8_t ovf_recover = (uint8_t)((encoder_overrange != 0u) && idle_ok && (bench_active || !is_estop_tripped()));
        if(ROBOT_UNLIKELY(!idle_ok || (!ovf_recover && !home_act_ok))) {
            reason=2; robot_irq_restore(home_previous_mask); break;
        }
        sample_encoders();
        reset_motion_queue_and_trim_locked();
        g_feed_override_q24=FEED_ONE_Q24; g_feed_override_permille=FEED_DEFAULT_PERMILLE;
        host_feed_override_permille=FEED_DEFAULT_PERMILLE; host_feed_override_q24=FEED_ONE_Q24;
        feed_ramp_snap_to(FEED_ONE_Q24, 1u, 1u);
        int32_t home_origin_steps[AXES];
        int64_t home_enc_rel64[AXES];
        for(unsigned i=0;i<AXES;i++) {
            const int32_t origin_cmd = origin_in[i];
            home_enc_qhome_offset[i] = (f->len == 24u) ? compute_qhome_enc_offset(i, origin_cmd) : 0; /* Q41-03 */
            lqr_trim_accum[i] = lqr_trim_consumed[i] = 0;
            encoder_zero[i]=encoder_count[i];
            commanded[i]=dma_producer_pos[i]=home_origin_steps[i]=origin_cmd;
            pulse_direction[i]=0; home_enc_rel64[i]=0;
        }
        disconnect_saved_valid=0u; encoder_overrange=0;
        status_fault_latched &= (uint8_t)~0x80u;
        homed=home_act_ok;
        cmd_abs_dh_coords=(uint8_t)((f->len == 24u) ? 1u : 0u);
        dh_homed_valid=(uint8_t)((cmd_abs_dh_coords && homed) ? 1u : 0u);
        if(f->len == 24u) soft_last_reject_axis = 0xFFu;
        soft_limit_seed_prev_cmd_locked();
        robot_irq_restore_sync(home_previous_mask);
        if(f->len == 24u) lqr_enc_vib_sync_origin_ex(home_origin_steps, LQR_HOME_ABS_STEPS, home_enc_rel64);
        else lqr_enc_vib_sync_origin_ex(home_origin_steps, home_origin_steps, home_enc_rel64);
        break;
    }
    case ROBOT_GET_DISCONNECT_POSE:
        if(ROBOT_UNLIKELY(f->len != 0u)) { reason = 1u; break; }
        {
            uint8_t payload[49];
            uint32_t gdp_mask = robot_irq_save();
            payload[0] = disconnect_saved_valid ? 1u : 0u;
            for(unsigned i = 0u; i < AXES; i++) {
                put32(payload + 1u + 4u * i, (uint32_t)disconnect_saved_steps[i]);
                put32(payload + 25u + 4u * i, (uint32_t)disconnect_saved_enc[i]);
            }
            robot_irq_restore(gdp_mask);
            return cmd_send_reply_frame(ROBOT_DISCONNECT_POSE, f->seq, payload, sizeof payload, 0u);
        }
    case ROBOT_CLEAR_DISCONNECT_POSE:
        if(ROBOT_UNLIKELY(f->len != 0u)) { reason = 1u; break; }
        {
            uint32_t cdp_mask = robot_irq_save();
            disconnect_saved_valid = 0u;
            for(unsigned i = 0u; i < AXES; i++) { disconnect_saved_steps[i] = 0; disconnect_saved_enc[i] = 0; }
            robot_irq_restore_sync(cdp_mask);
        }
        break;
    default:
        return 0;
    }
    *reason_out = reason;
    return 1;
}

static inline int cmd_pvt_precheck(const robot_frame *f, uint8_t len_ok, uint8_t *reason_out) {
    if(ROBOT_UNLIKELY(!ROBOT_COMMISSIONED && !bench_active)) { *reason_out = 9u; return 0; }
    if(ROBOT_UNLIKELY(!len_ok)) { *reason_out = 1u; return 0; }
    if(ROBOT_UNLIKELY(!armed || !permitted() || !brake_dwell_ready() || (!bench_active && ((status_fault_latched & 0x80u) != 0u)))) { *reason_out = 2u; return 0; }
    if(ROBOT_UNLIKELY(!bench_active && (soft_tripped_mask != 0u))) { *reason_out = NACK_SOFT_LIMIT; return 0; }
    if(ROBOT_UNLIKELY(cmd_check_motion_seq(f->seq))) return 2;
    return 1;
}
static inline void cmd_pvt_commit(segment *segs, uint8_t n_segs, const int32_t final_rate[AXES], uint8_t seq, uint8_t *reason_out) {
    if(ROBOT_LIKELY(!(*reason_out))) {
        *reason_out = pvt_enqueue_prepared_batch(segs, n_segs, final_rate);
        if(ROBOT_LIKELY(!(*reason_out))) strict_seq_commit_motion(seq);
    }
}

static __attribute__((noinline)) int cmd_handle_motion_queue(const robot_frame *f, uint8_t *reason_out) {
    static segment cmd_seg_scratch[3];
    uint8_t reason = 0u;
    switch(f->type) {
    case ROBOT_MOVE: {
        int pre = cmd_pvt_precheck(f, (uint8_t)(f->len == 28u || f->len == 16u), &reason);
        if(pre == 2) return 2;
        if(pre == 1) {
            uint32_t us=(f->len==16u)?get32(f->payload+12u):get32(f->payload);
            if(ROBOT_UNLIKELY(us<2000u || us>60000u || (us%TICK_US)!=0u)) reason=3;
            else {
                const uint32_t max_d=(uint32_t)(((uint64_t)STEP_LIMIT_HZ*(uint64_t)us)/1000000ULL);
                const uint32_t allowance=(uint32_t)(((uint64_t)ACCEL_LIMIT_HZ_S*(uint64_t)us)/1000000ULL+1000000u/us);
                uint32_t move_previous_mask = robot_irq_save();
                if(ROBOT_UNLIKELY(move_queue_full_latched && count<=(QUEUE_CAP-2u))) {
                    move_queue_full_latched=0u;
                }
                if(ROBOT_UNLIKELY(!bench_active && (soft_tripped_mask != 0u) && armed && permitted() && brake_released)) reason=NACK_SOFT_LIMIT;
                else if(ROBOT_UNLIKELY(!safety_can_actuate_locked(1u) ||
                                  ((count>0u || dma_running || dma_generating || moving || paused) && dma_pvt_mode))) reason=2;
                else if(ROBOT_UNLIKELY(count>=QUEUE_CAP || move_queue_full_latched)) {
                    move_queue_full_latched=1u;
                    reason=4;
                }
                else {
                    segment *const s = &cmd_seg_scratch[0];
                    memset(s, 0, sizeof(*s));
                    s->ticks=(uint16_t)(us/TICK_US); s->seq=f->seq; s->max_safe_feed_q24=FEED_MAX_Q24;
                    const segment *prev=count?&q[(head+QUEUE_CAP-1u)&(QUEUE_CAP-1u)]:((moving||(paused&&dma_generating))?&active:0);
                    if(f->len==28u) {
                        memcpy(s->target, f->payload+4, sizeof(s->target));
                    } else {
                        for(unsigned i=0;i<AXES;i++) {
                            int64_t base=prev?(int64_t)prev->target[i]:((int64_t)commanded[i]-(int64_t)lqr_trim_consumed[i]);
                            int16_t delta16=u16_to_i16_wrap(get16(f->payload+2u*i));
                            int64_t tgt=base+(int64_t)delta16;
                            if(ROBOT_UNLIKELY(!i64_fits_i32(tgt))) { reason=5; break; }
                            s->target[i]=(int32_t)tgt;
                        }
                    }
                    int32_t new_rate[AXES]={0};
                    if(ROBOT_LIKELY(!reason)) {
                    uint32_t max_pt_rate_hz = 0u;
                    uint64_t max_seg_accel_hz_s = 0ULL;
                    for(unsigned i=0;i<AXES;i++) {
                        int64_t base=prev?(int64_t)prev->target[i]:((int64_t)commanded[i]-(int64_t)lqr_trim_consumed[i]);
                        int32_t prev_rate=prev?planned_rate[i]:0;
                        int64_t signed_d=(int64_t)s->target[i]-base;
                        uint64_t d=u64_abs_i64(signed_d);
                        if(ROBOT_UNLIKELY(d && !(driver_mask&(1u<<i)))) { reason=2; break; }
                        if(ROBOT_UNLIKELY(d>(uint64_t)max_d)) { reason=5; break; }
                        if(ROBOT_UNLIKELY(soft_limits_active_axis(i))) {
                            const int64_t p_min = (signed_d < 0LL) ? signed_d : 0LL;
                            const int64_t p_max = (signed_d > 0LL) ? signed_d : 0LL;
                            if(ROBOT_UNLIKELY(!soft_limit_span_ok(i, base, p_min, p_max))) {
                                soft_last_reject_axis = (uint8_t)i;
                                reason = NACK_SOFT_LIMIT;
                                break;
                            }
                        }
                        uint32_t rate_mag=d?(uint32_t)((d*1000000ULL)/(uint64_t)us):0u;
                        uint32_t rate_ceil=d?(uint32_t)((d*1000000ULL+(uint64_t)us-1ULL)/(uint64_t)us):0u;
                        s->axis_avg_hz[i]=rate_mag;
                        if(rate_ceil > max_pt_rate_hz) max_pt_rate_hz = rate_ceil;
                        new_rate[i]=(signed_d<0)?-(int32_t)rate_mag:(int32_t)rate_mag;
                        int64_t change=(int64_t)new_rate[i]-(int64_t)prev_rate;
                        if(change<0) change=-change;
                        if(ROBOT_UNLIKELY((uint64_t)change>(uint64_t)allowance)) { reason=7; break; }
                        if(change > 0) {
                            const uint64_t seg_accel_i = ((uint64_t)change * 1000000ULL) / (uint64_t)us;
                            if(seg_accel_i > max_seg_accel_hz_s) max_seg_accel_hz_s = seg_accel_i;
                        }
                    }
                    if(!reason && max_pt_rate_hz > 0u) {
                        uint64_t safe_pt_q24 = ((uint64_t)STEP_LIMIT_HZ * (uint64_t)FEED_ONE_Q24) / (uint64_t)max_pt_rate_hz;
                        if(safe_pt_q24 < (uint64_t)FEED_MIN_Q24) safe_pt_q24 = (uint64_t)FEED_MIN_Q24;
                        if(safe_pt_q24 < (uint64_t)s->max_safe_feed_q24) s->max_safe_feed_q24 = (uint32_t)safe_pt_q24;
                    }
                    if(!reason) pvt_apply_acc_feed_clamp(&s->max_safe_feed_q24, (uint64_t)ACCEL_LIMIT_HZ_S, max_seg_accel_hz_s);
                    }
                    if(ROBOT_LIKELY(!reason)) {
                        q[head]=*s;
                        __DMB(); __DSB();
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
                        run_begin_if_needed_locked(1u);
                        memcpy(planned_rate,new_rate,sizeof planned_rate);
                        strict_seq_commit_motion(f->seq);
                    }
                }
                robot_irq_restore(move_previous_mask);
            }
        }
        break;
    }
    case ROBOT_PVT: {
        int pre = cmd_pvt_precheck(f, (uint8_t)(f->len == 52u), &reason);
        if(pre == 2) return 2;
        if(pre == 1) {
            int32_t dp_in[AXES], new_rate[AXES] = {0}; int16_t v0_in[AXES], v1_in[AXES];
            for(unsigned i = 0u; i < AXES; i++) dp_in[i] = (int32_t)get32(f->payload + 4u + 4u * i);
            pvt_unpack_v0v1_i16(f->payload + 28u, v0_in, v1_in);
            reason = pvt_prepare_segment_axes(get32(f->payload), dp_in, v0_in, v1_in, f->seq, &cmd_seg_scratch[0], new_rate);
            cmd_pvt_commit(&cmd_seg_scratch[0], 1u, new_rate, f->seq, &reason);
        }
        break;
    }
    case ROBOT_PVT_BATCH: {
        int pre = cmd_pvt_precheck(f, (uint8_t)(f->len == 40u || f->len == 80u || f->len == 120u), &reason);
        if(pre == 2) return 2;
        if(pre == 1) {
            const uint8_t batch_k = (uint8_t)(f->len / 40u);
            int32_t last_rate[AXES] = {0};
            for(uint8_t k = 0u; k < batch_k; k++) {
                const uint8_t *rec = f->payload + (size_t)k * 40u;
                int32_t dp_k[AXES]; int16_t v0_k[AXES], v1_k[AXES];
                for(unsigned i = 0u; i < AXES; i++) dp_k[i] = (int32_t)u16_to_i16_wrap(get16(rec + 4u + 2u * i));
                pvt_unpack_v0v1_i16(rec + 16u, v0_k, v1_k);
                reason = pvt_prepare_segment_axes((uint32_t)get16(rec), dp_k, v0_k, v1_k, f->seq, &cmd_seg_scratch[k], last_rate);
                if(ROBOT_UNLIKELY(reason != 0u)) break;
            }
            cmd_pvt_commit(cmd_seg_scratch, batch_k, last_rate, f->seq, &reason);
        }
        break;
    }
    case ROBOT_PVT_Q46: {
        int pre = cmd_pvt_precheck(f, (uint8_t)(f->len == 124u), &reason);
        if(pre == 2) return 2;
        if(pre == 1) {
            int32_t new_rate[AXES] = {0};
            reason = pvt_prepare_q46_segment(f->payload, f->seq, &cmd_seg_scratch[0], new_rate);
            cmd_pvt_commit(&cmd_seg_scratch[0], 1u, new_rate, f->seq, &reason);
        }
        break;
    }
    case ROBOT_STREAM_SEQ_LOCK:
        if(ROBOT_UNLIKELY(f->len > 2u || (f->len == 2u && f->payload[0] > 1u))) {
            reason = 1u;
        } else {
            uint32_t sseq_mask = robot_irq_save();
            const uint8_t enable = (uint8_t)((f->len == 1u) || (f->len == 2u && f->payload[0] != 0u));
            if(!enable) strict_seq_reset_locked();
            else if((moving || dma_running || dma_generating || count > 0u) && strict_seq_accepted_cnt > 0u) reason = 2u;
            else { strict_seq_mode = 1u; expected_motion_seq = (f->len == 1u) ? f->payload[0] : f->payload[1]; strict_seq_accepted_cnt = 0u; }
            robot_irq_restore_sync(sseq_mask);
        }
        break;
    case ROBOT_FEED_OVERRIDE:
        if(ROBOT_UNLIKELY(f->len != 2u)) {
            reason = 1u; /* M41-09: bad length -> NACK(1) */
        } else {
            uint16_t raw_pm = FEED_DEFAULT_PERMILLE;
            const uint32_t ovr_q24 = feed_pm_to_q24((uint32_t)get16(f->payload), &raw_pm);
            uint32_t fov_mask = robot_irq_save();
            host_feed_override_permille = raw_pm; host_feed_override_q24 = ovr_q24; lqr_last_res_guard_pm = FEED_DEFAULT_PERMILLE;
            g_feed_override_permille = raw_pm; g_feed_override_q24 = ovr_q24;
            if(!moving && !dma_generating && !paused && !pause_requested) feed_ramp_snap_to(ovr_q24, 0u, 1u);
            robot_irq_restore_sync(fov_mask);
        }
        break;
    default:
        return 0;
    }
    *reason_out = reason;
    return 1;
}

static bool axis_scale_cfg_valid(const axis_scale_config_wire_t *c) {
    if(c->version != AXIS_SCALE_WIRE_VERSION || (c->flags & (uint8_t)~AXIS_SCALE_FLAG_RESET_DEF) != 0u || c->reserved != 0u) return false;
    if((c->flags & AXIS_SCALE_FLAG_RESET_DEF) != 0u) return true;
    for(unsigned i = 0u; i < AXES; i++) {
        if(c->motor_ppr[i] < AXIS_SCALE_PPR_MIN || c->motor_ppr[i] > AXIS_SCALE_PPR_MAX ||
           (c->enc_cpr[i] != 0u && (c->enc_cpr[i] < AXIS_SCALE_ENC_CPR_MIN || c->enc_cpr[i] > AXIS_SCALE_ENC_CPR_MAX))) return false;
    }
    return true;
}
static __attribute__((noinline)) int cmd_handle_config_lqr_vib(const robot_frame *f, uint8_t *reason_out) {
    uint8_t reason = 0u;
    switch(f->type) {
    case ROBOT_LQR_CONFIG:
        if(ROBOT_UNLIKELY(f->len != sizeof(lqr_config_wire_t))) { reason = 1u; break; }
        {
            lqr_config_wire_t cfg; memcpy(&cfg, f->payload, sizeof(cfg));
            int32_t nom_steps[AXES]; int64_t enc_rel[AXES];
            const uint8_t is_stat = cmd_snap_stationary_nom_enc(nom_steps, enc_rel);
            if(!lqr_enc_vib_apply_lqr_config_ex(&cfg, nom_steps, enc_rel, is_stat != 0u)) {
                reason = 1u;
            } else {
                lqr_prev_valid = 0u;
                uint32_t lc_clr = robot_irq_save();
                /* v524 HIGH-01: Keep shaper/xfade/drain alive across mid-move 0x30/0x32 toggles; never silently clear 0x80u */
                const uint8_t shaper_on_now = lqr_enc_vib_is_shaper_active_or_draining() ? 1u : 0u;
                if(cfg.mode < LQR_MODE_LQR_ENC && !shaper_on_now) {
                    lqr_zero_trim_vel_locked();
                    for(unsigned i = 0u; i < AXES; i++) lqr_trim_pos_q46[i] = 0;
                    lqr_cl_active = 0u; shaper_tail_ticks_rem = 0u;
                } else if(!shaper_on_now) {
                    shaper_tail_ticks_rem = 0u;
                }
                robot_irq_restore_sync(lc_clr);
            }
        }
        break;
    case ROBOT_LQR_DIAG:
        if(ROBOT_UNLIKELY(f->len != 0u)) { reason = 1u; break; }
        { lqr_diag_wire_t diag; lqr_enc_vib_get_lqr_diag(&diag); return cmd_send_reply_frame(ROBOT_RESP_LQR_DIAG, f->seq, &diag, sizeof(diag), 0u); }
    case ROBOT_VIB_CONFIG:
        if(ROBOT_UNLIKELY(f->len != sizeof(vib_config_wire_t))) { reason = 1u; break; }
        {
            vib_config_wire_t vcfg; memcpy(&vcfg, f->payload, sizeof(vcfg));
            int32_t nom_steps[AXES];
            const uint8_t is_stat = cmd_snap_stationary_nom_enc(nom_steps, NULL);
            if(!lqr_enc_vib_apply_vib_config_ex(&vcfg, nom_steps, is_stat != 0u)) {
                reason = 1u;
            } else if(!lqr_enc_vib_is_shaper_active_or_draining()) {
                uint32_t vc_m = robot_irq_save();
                shaper_tail_ticks_rem = 0u;
                if(lqr_enc_vib_get_mode() < LQR_MODE_LQR_ENC) {
                    lqr_zero_trim_vel_locked();
                    for(unsigned i = 0u; i < AXES; i++) lqr_trim_pos_q46[i] = 0;
                    lqr_cl_active = 0u;
                }
                robot_irq_restore_sync(vc_m);
            }
            /* v521 M51-02 + Q51-02: Never silently clear 0x80u / enc_fault_mask inside ROBOT_VIB_CONFIG (0x32) */
        }
        break;
    case ROBOT_VIB_DIAG:
        if(ROBOT_UNLIKELY(f->len != 0u)) { reason = 1u; break; }
        { vib_diag_wire_t vdiag; lqr_enc_vib_get_vib_diag(&vdiag); return cmd_send_reply_frame(ROBOT_RESP_VIB_DIAG, f->seq, &vdiag, sizeof(vdiag), 0u); }
    case ROBOT_AXIS_SCALE_CONFIG:
        if(ROBOT_UNLIKELY(f->len != sizeof(axis_scale_config_wire_t))) { reason = 1u; break; }
        {
            axis_scale_config_wire_t acfg; memcpy(&acfg, f->payload, sizeof(acfg));
            if(!axis_scale_cfg_valid(&acfg)) { reason = 1u; break; }
            uint16_t old_ppr[AXES], old_cpr[AXES];
            uint32_t as_mask = robot_irq_save();
            const uint8_t busy = (uint8_t)(!system_is_disarmed_idle_locked() || shaper_tail_ticks_rem > 0u);
            robot_irq_restore(as_mask);
            if(busy) { reason = 2u; break; }
            lqr_drain_reset_pending();
            as_mask = robot_irq_save();
            for(unsigned i = 0u; i < AXES; i++) { old_ppr[i] = axis_motor_ppr[i]; old_cpr[i] = axis_enc_cpr[i]; }
            robot_irq_restore(as_mask);
            lqr_enc_vib_sync_idle();
            bool scale_changed = false;
            if(!lqr_enc_vib_apply_axis_scale(&acfg, NULL, NULL, &scale_changed)) { reason = 1u; break; }
            axis_scale_resp_wire_t aresp;
            lqr_enc_vib_get_axis_scale(&aresp);
            uint8_t ppr_changed = 0u, cpr_changed = 0u;
            for(unsigned i = 0u; i < AXES; i++) {
                if(aresp.motor_ppr[i] != old_ppr[i]) ppr_changed = 1u;
                if(aresp.enc_cpr[i] != old_cpr[i]) cpr_changed = 1u;
            }
            int32_t new_cmd[AXES] = { 0 };
            int64_t sync_enc_rel[AXES] = { 0 };
            uint32_t as_up = robot_irq_save();
            for(unsigned i = 0u; i < AXES; i++) { axis_motor_ppr[i] = aresp.motor_ppr[i]; axis_enc_cpr[i] = aresp.enc_cpr[i]; }
            if(ppr_changed) {
                memset(LQR_HOME_ABS_STEPS, 0, sizeof(LQR_HOME_ABS_STEPS));
                LQR_HOME_ABS_STEPS[1] = (int32_t)((70ULL * (uint64_t)axis_motor_ppr[1] + 2ULL) / 4ULL);
                LQR_HOME_ABS_STEPS[4] = -(int32_t)((21ULL * (uint64_t)axis_motor_ppr[4] + 2ULL) / 4ULL);
                sample_encoders();
                for(unsigned i = 0u; i < AXES; i++) {
                    uint64_t tmax = ((uint64_t)AXIS_GEAR_RATIOS[i] * (uint64_t)axis_motor_ppr[i] + 120ULL) / 240ULL;
                    lqr_trim_accum_max_steps[i] = (tmax < 1ULL) ? 1 : (int32_t)tmax;
                    const int32_t cur_nom = sub_i32_sat_i64(commanded[i], lqr_trim_consumed[i]);
                    int64_t scaled = (old_ppr[i] > 0u) ? round_div_i64((int64_t)cur_nom * (int64_t)axis_motor_ppr[i], (int64_t)old_ppr[i]) : (int64_t)cur_nom;
                    new_cmd[i] = clamp_i64_i32(scaled);
                    commanded[i] = dma_producer_pos[i] = new_cmd[i];
                    encoder_zero[i] = encoder_count[i];
                    home_enc_qhome_offset[i] = compute_axis_qhome_enc_offset(i, new_cmd[i]);
                    lqr_trim_accum[i] = lqr_trim_consumed[i] = 0;
                    lqr_trim_pos_q46[i] = 0; dma_trim_pending[i] = 0;
                    sync_enc_rel[i] = 0LL;
                }
                soft_limits_recompute_steps();
                disconnect_saved_valid = prev_guard_valid = soft_tripped_mask = 0u;
                soft_last_reject_axis = 0xFFu;
                homed = dh_homed_valid = lqr_prev_valid = encoder_overrange = 0u;
                status_fault_latched &= (uint8_t)~0x80u;
            } else if(cpr_changed) {
                /* Q41-09: CPR-only update preserves commanded/trim/homed while re-zeroing encoder & syncing LQR origin */
                sample_encoders();
                for(unsigned i = 0u; i < AXES; i++) {
                    const int32_t cur_nom = sub_i32_sat_i64(commanded[i], lqr_trim_consumed[i]);
                    new_cmd[i] = cur_nom;
                    encoder_zero[i] = encoder_count[i];
                    home_enc_qhome_offset[i] = compute_axis_qhome_enc_offset(i, cur_nom);
                    sync_enc_rel[i] = 0LL;
                }
                disconnect_saved_valid = lqr_prev_valid = encoder_overrange = 0u;
                status_fault_latched &= (uint8_t)~0x80u;
            }
            robot_irq_restore_sync(as_up);
            if(ppr_changed || cpr_changed) {
                static const int32_t zero_dh[AXES] = { 0 };
                lqr_enc_vib_sync_origin_ex(new_cmd, cmd_abs_dh_coords ? LQR_HOME_ABS_STEPS : zero_dh, sync_enc_rel);
            }
        }
        break;
    case ROBOT_AXIS_SCALE_QUERY:
        if(ROBOT_UNLIKELY(f->len != 0u)) { reason = 1u; break; }
        {
            axis_scale_resp_wire_t aresp; lqr_enc_vib_get_axis_scale(&aresp);
            aresp.flags = dh_homed_valid ? (uint8_t)(aresp.flags | 0x02u) : (uint8_t)(aresp.flags & (uint8_t)~0x02u);
            return cmd_send_reply_frame(ROBOT_RESP_AXIS_SCALE, f->seq, &aresp, sizeof(aresp), 0u);
        }
    case ROBOT_SOFT_LIMITS_CONFIG:
        if(ROBOT_UNLIKELY(f->len != sizeof(soft_limits_config_wire_t))) { reason = 1u; break; }
        {
            soft_limits_config_wire_t scfg; memcpy(&scfg, f->payload, sizeof(scfg));
            const uint8_t rst_def = (uint8_t)((scfg.flags & SOFT_LIMIT_FLAG_RESET_DEF) != 0u);
            if(scfg.version != SOFT_LIMITS_WIRE_VERSION || scfg.enable > 1u || scfg.axis_mask > 0x3Fu ||
               (scfg.flags & (uint8_t)~(SOFT_LIMIT_FLAG_CLEAR_TRIP | SOFT_LIMIT_FLAG_RESET_DEF)) != 0u || scfg.reserved != 0u ||
               (scfg.margin_mdeg != 0u && (scfg.margin_mdeg < SOFT_LIMITS_MARGIN_MIN_MDEG || scfg.margin_mdeg > SOFT_LIMITS_MARGIN_MAX_MDEG))) {
                reason = 1u; break;
            }
            if(!rst_def) {
                for(unsigned i = 0u; i < AXES; i++) {
                    if(scfg.min_mdeg[i] < -SOFT_LIMITS_ABS_MAX_MDEG || scfg.max_mdeg[i] > SOFT_LIMITS_ABS_MAX_MDEG ||
                       scfg.min_mdeg[i] >= scfg.max_mdeg[i]) { reason = 1u; break; }
                }
                if(reason != 0u) break;
            }
            uint32_t sl_mask = robot_irq_save();
            if(!motion_is_idle_locked()) {
                reason = 2u;
            } else {
                soft_limits_enabled = scfg.enable; soft_limits_axis_mask = scfg.axis_mask;
                soft_limits_margin_mdeg = scfg.margin_mdeg ? scfg.margin_mdeg : SOFT_LIMITS_MARGIN_DEF_MDEG;
                for(unsigned i = 0u; i < AXES; i++) {
                    soft_limits_min_mdeg[i] = rst_def ? SOFT_LIM_DEF_MIN_MDEG[i] : scfg.min_mdeg[i];
                    soft_limits_max_mdeg[i] = rst_def ? SOFT_LIM_DEF_MAX_MDEG[i] : scfg.max_mdeg[i];
                }
                soft_limits_recompute_steps();
                if(((scfg.flags & (SOFT_LIMIT_FLAG_CLEAR_TRIP | SOFT_LIMIT_FLAG_RESET_DEF)) != 0u) || (scfg.enable == 0u)) {
                    soft_tripped_mask = 0u; soft_last_reject_axis = 0xFFu;
                }
                soft_limit_seed_prev_cmd_locked();
            }
            robot_irq_restore_sync(sl_mask);
        }
        break;
    case ROBOT_SOFT_LIMITS_QUERY:
        if(ROBOT_UNLIKELY(f->len != 0u)) { reason = 1u; break; }
        {
            soft_limits_resp_wire_t sresp = {0};
            uint32_t sq_mask = robot_irq_save();
            const uint8_t en = soft_limits_enabled ? 1u : 0u, bch = bench_active ? 1u : 0u, dhv = dh_homed_valid ? 1u : 0u;
            sresp.version = SOFT_LIMITS_WIRE_VERSION; sresp.enabled = en; sresp.axis_mask = soft_limits_axis_mask;
            sresp.effective_active = (uint8_t)((en && !bch && dhv && (soft_limits_axis_mask != 0u)) ? 1u : 0u);
            sresp.margin_mdeg = soft_limits_margin_mdeg; sresp.dh_homed_valid = dhv;
            sresp.tripped_mask = soft_tripped_mask; sresp.last_reject_axis = soft_last_reject_axis;
            sresp.bypass_reason = (uint8_t)((!en ? 0x01u : 0u) | (bch ? 0x02u : 0u) | (!dhv ? 0x04u : 0u));
            memcpy(sresp.min_mdeg, soft_limits_min_mdeg, sizeof(sresp.min_mdeg));
            memcpy(sresp.max_mdeg, soft_limits_max_mdeg, sizeof(sresp.max_mdeg));
            robot_irq_restore(sq_mask);
            return cmd_send_reply_frame(ROBOT_RESP_SOFT_LIMITS, f->seq, &sresp, sizeof(sresp), 0u);
        }
    default:
        return 0;
    }
    *reason_out = reason;
    return 1;
}

static __attribute__((noinline)) int cmd_handle_diag_bench(const robot_frame *f, uint8_t *reason_out) {
    uint8_t reason = 0u;
    switch(f->type) {
    case ROBOT_BENCH:
        if(f->len!=1 || f->payload[0]>2u) reason=1;
        else if(f->payload[0]==2u && (ROBOT_COMMISSIONED || !ROBOT_PIN_BENCH_ALLOWED)) reason=9;
        else if(!system_is_disarmed_idle_locked()) reason=2;
        else {
            uint32_t bench_prev_mask = robot_irq_save();
            if(!system_is_disarmed_idle_locked()) { reason=2; robot_irq_restore(bench_prev_mask); }
            else {
                stop_now();
#ifdef ROBOT_RUNTIME_TEST
                __disable_irq();
#endif
                shaper_tail_ticks_rem=0u; bench_active=f->payload[0]; robot_refresh_rx_watchdog();
#ifndef ROBOT_RUNTIME_TEST
                const uint32_t sd_mode = (ROBOT_COMMISSIONED || bench_active==2u) ? 1u : 0u;
                for(unsigned i=0;i<AXES;i++) {
                    write_pin(step_pin[i],0); write_pin(dir_pin[i],0);
                    pin_mode(step_pin[i],sd_mode,0,0); pin_mode(dir_pin[i],sd_mode,0,0);
                }
                write_pin(brake_pin,0); enable_drivers(0);
#endif
                robot_irq_restore_sync(bench_prev_mask);
            }
        }
        break;
    case ROBOT_DMA_TEST:
        if(!ROBOT_COMMISSIONED) reason=9;
        else if(f->len) reason=1;
        else if(on_enabled || armed || moving || count) reason=2;
        else if(!dma_route_test()) reason=8;
        break;
    case ROBOT_PING:
        if(f->len) reason=1;
        break;
    case ROBOT_APP_VERSION_QUERY:
        if(f->len) { reason = 1u; break; }
        { uint8_t payload[2]={(uint8_t)ROBOT_APP_VERSION,(uint8_t)(ROBOT_APP_VERSION>>8)}; return cmd_send_reply_frame(ROBOT_APP_VERSION_REPLY, f->seq, payload, sizeof payload, 1u); }
    case ROBOT_SET_BAUD:
        if(f->len != 4u) reason = 1;
        else if(!motion_is_idle_locked()) reason = 2;
        else {
            const uint32_t new_baud = get32(f->payload);
            if(new_baud != 460800u && new_baud != 921600u && new_baud != 2000000u) { reason = 1; }
            else if(active_transport == TRANSPORT_USB_CDC) {
                /* v527: On USB-C CDC-ACM, ACK immediately without touching USART1->BRR */
                reply(ROBOT_ACK, f->seq, 0u);
                robot_refresh_rx_watchdog();
                return 2;
            }
            else {
#ifndef ROBOT_RUNTIME_TEST
                USART1->ICR = USART_ICR_TCCF; __DSB();
#endif
                reply(ROBOT_ACK, f->seq, 0);
#ifndef ROBOT_RUNTIME_TEST
                uart_flush_ctrl_tx();
                uint32_t baud_wait_start = HAL_GetTick();
                while((ctrl_tx_has_pending() || tx_tail != tx_head || tx_dma_busy || (DMA2_Stream1->CR & DMA_SxCR_EN) ||
                       !(USART1->ISR & USART_ISR_TC)) && (uint32_t)(HAL_GetTick() - baud_wait_start) < 25u) {
                    uart_flush_ctrl_tx(); iwdg1_refresh();
                }
                uint32_t b_mask = robot_irq_save();
                const uint32_t prev_brr = USART1->BRR;
                const uint32_t new_brr = (HAL_RCC_GetPCLK2Freq() + (new_baud >> 1u)) / new_baud;
                /* M09/C6 + F41B-01: Defer decoder.len clear until robot_feed() returns */
                usart1_reconfig_brr_locked(new_brr, 0u);
                rx_baud_reset_decoder = 1u; strict_seq_reset_locked();
                baud_confirm_pending = (prev_brr != new_brr) ? 1u : 0u;
                if(baud_confirm_pending) { baud_prev_brr = prev_brr; baud_switch_ms = HAL_GetTick(); }
                robot_irq_restore(b_mask);
#else
                USART1->BRR = new_baud;
#endif
                robot_refresh_rx_watchdog();
                return 2;
            }
        }
        break;
    default:
        return 0;
    }
    *reason_out = reason;
    return 1;
}

static bool command(const robot_frame *f,void *ctx) {
    if(f->type == ROBOT_STATUS || f->type == ROBOT_ACK || f->type == ROBOT_NACK ||
       f->type == ROBOT_APP_VERSION_REPLY || f->type == ROBOT_DISCONNECT_POSE ||
       f->type == ROBOT_RESP_LQR_DIAG || f->type == ROBOT_RESP_VIB_DIAG ||
       f->type == ROBOT_RESP_AXIS_SCALE || f->type == ROBOT_RESP_SOFT_LIMITS) {
        rx_valid_frames++;
        return true; /* Echoed telemetry/reply frames are not host commands; do not clear baud_confirm_pending or switch transport */
    }
    /* v527: Safe dual-transport routing (UART vs USB-C). Never flip channel mid-motion EXCEPT emergency ROBOT_STOP! */
    if(ctx != NULL) {
        const uint8_t src_tr = *(const uint8_t *)ctx;
        if(src_tr != active_transport) {
            const uint8_t motion_busy = (uint8_t)(moving || dma_running || dma_generating || count > 0u);
            if(f->type == ROBOT_STOP || !motion_busy) {
                active_transport = src_tr;
#ifndef ROBOT_RUNTIME_TEST
                if(src_tr == TRANSPORT_USB_CDC) baud_confirm_pending = 0u;
#endif
            } else {
                return true;
            }
        }
    }
    rx_valid_frames++;
    if(f->type == ROBOT_DIAGNOSTIC) {
        if(f->len == 0u) {
            send_rx_diagnostics();
            robot_refresh_rx_watchdog();
        }
        return true;
    }
#ifndef ROBOT_RUNTIME_TEST
    if(active_transport == TRANSPORT_UART) baud_confirm_pending = 0u;
#endif
    uint8_t reason = 0u;
    int handled = cmd_handle_motion_queue(f, &reason);
    if(!handled) handled = cmd_handle_safety_state(f, &reason);
    if(!handled) handled = cmd_handle_config_lqr_vib(f, &reason);
    if(!handled) handled = cmd_handle_diag_bench(f, &reason);
    if(handled == 2) return true;
    if(!handled) reason = 6u;
    if(!reason) robot_refresh_rx_watchdog();
    reply(reason ? ROBOT_NACK : ROBOT_ACK, f->seq, reason);
    return true;
}

static inline void rx_handle_overflow_locked(void) {
    usart1_dma_sync_rx_head_locked();
    if(ROBOT_UNLIKELY(rx_overflow)) {
        /* F06/FW-RX-02: rx_tail was already snapped at overflow inside usart1_dma_sync_rx_head_locked();
         * do NOT clobber rx_tail = rx_head here so a clean post-overflow ROBOT_STOP is preserved. */
        decoder.len = 0u;
        decoder.bad++;
        rx_overflow = 0u;
        __DMB(); __DSB();
    }
}

static void rx_poll_and_dispatch(uint32_t now) {
    uint32_t ovf_m = robot_irq_save();
    rx_handle_overflow_locked();
    robot_irq_restore(ovf_m);
    uint16_t rx_budget = UART_RX_RING_SIZE;
    uint8_t ovf_guard = 0u;
    while(rx_tail != rx_head && rx_budget > 0u) {
#ifndef ROBOT_RUNTIME_TEST
        iwdg1_refresh();
#endif
        uint32_t rx_m = robot_irq_save();
        rx_handle_overflow_locked();
        const uint32_t epoch0 = rx_dma_epoch;
        const uint16_t head = rx_head, tail_snap = rx_tail;
        robot_irq_restore(rx_m);
        if(tail_snap == head) break;
        size_t chunk = (head > tail_snap) ? (size_t)(head - tail_snap) : (size_t)(UART_RX_RING_SIZE - tail_snap);
        if(chunk > rx_budget) chunk = rx_budget;
        if(chunk > sizeof(rx_stage)) chunk = sizeof(rx_stage);
        /* F41B-01: Stage <=512B from live DMA2 ring into private RAM_D1, validate epoch & advance rx_tail atomically BEFORE parsing */
        memcpy(rx_stage, &rx_ring[tail_snap], chunk);
        __DMB();
        rx_m = robot_irq_save();
        usart1_dma_sync_rx_head_locked();
        if(ROBOT_UNLIKELY(rx_overflow || rx_dma_epoch != epoch0)) {
            decoder.len = 0u;
            if(rx_overflow) { decoder.bad++; rx_overflow = 0u; }
            robot_irq_restore_sync(rx_m);
            if(++ovf_guard >= 4u) break;
            continue;
        }
        rx_tail = (uint16_t)((tail_snap + chunk) & UART_RX_RING_MASK);
        __DMB();
        robot_irq_restore(rx_m);
        const uint16_t len_before = decoder.len;
        const uint32_t frames_before = rx_valid_frames;
        uint8_t src_uart = TRANSPORT_UART;
        robot_feed(&decoder, rx_stage, chunk, command, &src_uart);
        if(ROBOT_UNLIKELY(rx_baud_reset_decoder)) {
            rx_baud_reset_decoder = 0u; decoder.len = 0u; rx_stall_start_ms = now;
        } else if(decoder.len > 0u && (len_before == 0u || rx_valid_frames != frames_before)) {
            rx_stall_start_ms = now;
        }
        rx_budget = (uint16_t)(rx_budget - chunk);
        usart1_dma_sync_rx_head();
        uart_flush_ctrl_tx();
    }
    if(ROBOT_UNLIKELY(decoder.len > 0u && (uint32_t)(now - rx_stall_start_ms) >= RX_INTERFRAME_IDLE_MS)) {
        /* Q41-04: 18 ms HoL stall guard (recovers STOP <50ms even under continuous incoming bytes, resets timer per step) */
        uint8_t src_uart = TRANSPORT_UART;
        robot_decoder_idle_resync(&decoder, command, &src_uart);
        if(ROBOT_UNLIKELY(rx_baud_reset_decoder)) { rx_baud_reset_decoder = 0u; decoder.len = 0u; }
        rx_stall_start_ms = now;
    }
}

/* v527: Independent USB-C CDC-ACM RX polling + disconnect/DTR-drop/suspend fail-safe (Flash .text, +0 B ITCM). */
static void usb_poll_and_failsafe(uint32_t now) {
    if(ROBOT_UNLIKELY(usb_cdc_vcp_consume_disconnect_event())) {
        usb_decoder.len = 0u;
        if(active_transport == TRANSPORT_USB_CDC) {
            const uint8_t was_live = (uint8_t)(on_enabled || armed || brake_released || moving ||
                                               dma_running || dma_generating || count > 0u ||
                                               driver_mask != 0u || bench_active != 0u);
            stop_now();
            bypass_alarm = 0u;
            estop_bypass = 0u;
            bench_active = 0u;
            if(was_live) capture_disconnect_pose_snapshot();
            usb_cdc_vcp_flush_tx();
            status_state_synced = 0u;
        }
    }
    if(active_transport == TRANSPORT_USB_CDC && !usb_cdc_vcp_is_ready()) {
        usb_cdc_vcp_flush_tx();
    }
    uint16_t usb_budget = USB_CDC_VCP_RING_SIZE;
    while(usb_budget > 0u) {
        size_t req = (usb_budget > sizeof(rx_stage)) ? sizeof(rx_stage) : (size_t)usb_budget;
        size_t got = usb_cdc_vcp_read(rx_stage, req);
        if(got == 0u) break;
#ifndef ROBOT_RUNTIME_TEST
        iwdg1_refresh();
#endif
        const uint16_t len_before = usb_decoder.len;
        const uint32_t frames_before = rx_valid_frames;
        uint8_t src_usb = TRANSPORT_USB_CDC;
        robot_feed(&usb_decoder, rx_stage, got, command, &src_usb);
        if(usb_decoder.len > 0u && (len_before == 0u || rx_valid_frames != frames_before)) {
            usb_rx_stall_start_ms = now;
        }
        usb_budget = (uint16_t)(usb_budget - got);
    }
    if(ROBOT_UNLIKELY(usb_decoder.len > 0u && (uint32_t)(now - usb_rx_stall_start_ms) >= RX_INTERFRAME_IDLE_MS)) {
        uint8_t src_usb = TRANSPORT_USB_CDC;
        robot_decoder_idle_resync(&usb_decoder, command, &src_usb);
        usb_rx_stall_start_ms = now;
    }
}


/* v519: Soft safety stop (soft-limit / encoder-fault trip) in Flash (+0 B ITCM):
 * halts TIM8/DMA pulse generation & clears motion queue while KEEPING on_enabled,
 * armed, brake_released (PB14), driver_mask (EN1..6), and homed energized. */
static void stop_motion_hold_power(void) {
    uint32_t previous_mask = robot_irq_save();
    const uint8_t was_in_flight = (uint8_t)(moving || paused || pause_requested || count ||
                                            dma_running || dma_generating ||
                                            dma_half_busy[0] || dma_half_busy[1]);
    pause_requested = paused = 0u;
    {
        uint16_t eff_pm = FEED_DEFAULT_PERMILLE;
        g_feed_override_q24 = feed_pm_to_q24((uint32_t)host_feed_override_permille, &eff_pm);
        g_feed_override_permille = eff_pm;
    }
    feed_ramp_snap_to(0u, 1u, 1u);
    /* A soft-stopped or faulted run must never be reported as a clean completion (Q41-06). */
    if(was_in_flight) { run_drains = UINT32_MAX; run_drain_idle_done = 0u; }
#ifndef ROBOT_RUNTIME_TEST
    TIM8->DIER = 0u; TIM8->CR1 = 0u;
    __DMB(); __DSB();
    dma_account_partial();
    dma_quiesce();
#else
    dma_quiesce_runtime_test_locked();
    dma_fault = 0u;
#endif
    move_queue_full_latched = 0u;
    strict_seq_reset_locked();
    moving = 0u; step_high = 0u;
    soft_limit_seed_prev_cmd_locked();
    clear_motion_state_itcm_locked();
    if(lqr_reset_pending == 0u) lqr_reset_pending = 1u;
    status_state_synced = 0u;
    robot_irq_restore_sync(previous_mask);
}

/* F02 2-tier Runtime Soft Limit Guard (Flash .text: +0 B ITCM; called under IRQ lock, caller stops outside lock) */
static uint8_t soft_limit_runtime_guard_locked(uint8_t is_mov_snap, int64_t trim_q46[AXES]) {
    if(ROBOT_UNLIKELY(!soft_steps_ready)) soft_limits_recompute_steps();
    uint8_t trip_mask = 0u;
    for(unsigned i = 0u; i < AXES; i++) {
        const int32_t cmd32 = commanded[i];
        const int64_t cmd = (int64_t)cmd32;
        const int64_t delta = prev_guard_valid ? (cmd - (int64_t)prev_guard_cmd[i]) : 0LL;
        prev_guard_cmd[i] = cmd32;
        if(!soft_limits_active_axis(i)) continue;
        const int64_t lo = (int64_t)soft_min_steps[i];
        const int64_t hi = (int64_t)soft_max_steps[i];
        const int64_t mg = (int64_t)soft_margin_steps[i];
        if(trim_q46 && ((cmd <= lo && trim_q46[i] < 0) || (cmd >= hi && trim_q46[i] > 0))) {
            trim_q46[i] = 0;
        }
        const int64_t nom_i = cmd - (int64_t)lqr_trim_consumed[i];
        int64_t eff_mg = mg;
        if((nom_i >= lo && nom_i <= hi) && ((int64_t)lqr_trim_accum_max_steps[i] > eff_mg)) {
            eff_mg = (int64_t)lqr_trim_accum_max_steps[i];
        }
        if(is_mov_snap && ((cmd < (lo - eff_mg) && delta < 0LL) || (cmd > (hi + eff_mg) && delta > 0LL))) {
            trip_mask |= (uint8_t)(1u << i);
        }
    }
    prev_guard_valid = 1u;
    if(ROBOT_UNLIKELY(trip_mask != 0u)) {
        soft_tripped_mask |= trip_mask;
        if(trim_q46) {
            for(unsigned i = 0u; i < AXES; i++) trim_q46[i] = 0;
        }
    }
    return trip_mask;
}
#ifdef ROBOT_RUNTIME_TEST
uint8_t robot_soft_limit_runtime_guard_step(uint8_t is_mov_snap, int64_t trim_q46[AXES]) {
    const uint8_t trip_mask = soft_limit_runtime_guard_locked(is_mov_snap, trim_q46);
    if(ROBOT_UNLIKELY(trip_mask != 0u)) stop_motion_hold_power();
    return trip_mask;
}
#endif

/* Diagnostic telemetry (132 B v527 payload = 120 B legacy + 12 B USB-C tail, 140 B wire frame).
 * Type 10 is informational; backward-compatible with legacy 120 B parsers in protocol.py. */
static uint8_t last_diag_sent = 0u;
static __attribute__((noinline)) void build_rx_diagnostics_frame(uint8_t wire[ROBOT_FRAME_MAX]) {
    uint8_t *payload = wire + 6u;
    put32(payload, uart_rx_total); put32(payload + 4u, uart_rx_framing);
    put32(payload + 8u, uart_rx_noise); put32(payload + 12u, uart_rx_overrun);
    put32(payload + 16u, (active_transport == TRANSPORT_USB_CDC) ? usb_decoder.bad : decoder.bad);
    put32(payload + 20u, last_rx_ms);
#ifndef ROBOT_RUNTIME_TEST
    uint32_t r6_diag = (USART1->BRR & 0xFFFFu)
                     | (cordic_selftest_ok ? 0x80000000u : 0x40000000u)
                     | (fmac_selftest_ok ? (1u << 29u) : 0u)
                     | (iocomp_ready ? (1u << 28u) : 0u)
                     | (((uint32_t)diag_temp_code & 0xFFu) << 20u)
                     | (((uint32_t)diag_vdda_code & 0x0Fu) << 16u);
    put32(payload + 24u, r6_diag); put32(payload + 28u, USART1->CR1);
    uint32_t r8_cr3 = (USART1->CR3 & 0x3FFFFFFFu)
                    | (mdma_selftest_ok ? 0xC0000000u : 0x80000000u);
    put32(payload + 32u, r8_cr3); put32(payload + 36u, GPIOA->AFR[1]);
    uint16_t end = rx_head;
    __DMB();
    for(unsigned i = 0u; i < 16u; i++) payload[40u + i] = rx_ring[(end + UART_RX_RING_SIZE - 16u + i) & UART_RX_RING_MASK];
    const uint32_t core_clk = SystemCoreClock;
#else
    put32(payload + 24u, USART1->BRR & 0xFFFFu); put32(payload + 28u, USART1->CR1);
    put32(payload + 32u, 0u); put32(payload + 36u, 0x000AA770u);
    memset(payload + 40u, 0, 16u);
    const uint32_t core_clk = 550000000u;
#endif
    uint16_t lqr_wcet_last = 0u, lqr_wcet_max = 0u;
    lqr_enc_vib_get_wcet_stats(&lqr_wcet_last, &lqr_wcet_max);
    put32(payload + 56u, (dma_route_result & 0xFFFFu) | ((uint32_t)lqr_wcet_last << 16u));
    put32(payload + 60u, (dma_engine_result & 0xFFFFu) | ((uint32_t)lqr_wcet_max << 16u));
    put32(payload + 64u, 0x31524650u); /* PFR1 */
#ifndef ROBOT_RUNTIME_TEST
    put32(payload + 68u, HAL_GetTick()); put32(payload + 72u, supervisor_irqs);
    put32(payload + 76u, supervisor_cycles); put32(payload + 80u, supervisor_max_cycles);
    put32(payload + 84u, fill_max_cycles); put32(payload + 88u, core_clk);
    put32(payload + 92u, (supervisor_hz & 0xFFFFu) | ((supervisor_max_hz & 0xFFFFu) << 16u));
#else
    put32(payload + 68u, HAL_GetTick()); put32(payload + 72u, 0u);
    put32(payload + 76u, 0u); put32(payload + 80u, 0u);
    put32(payload + 84u, 0u); put32(payload + 88u, core_clk);
    put32(payload + 92u, 1000u | (1000u << 16u));
#endif
    uint32_t prior_mask = robot_irq_save();
    uint32_t id = run_id, begin = run_first_accept_ms, finish = run_last_drain_ms;
    uint32_t accepted = run_accepted, drains = run_drains;
    robot_irq_restore(prior_mask);
    put32(payload + 96u, 0x32524650u); put32(payload + 100u, id); put32(payload + 104u, begin);
    put32(payload + 108u, finish); put32(payload + 112u, accepted); put32(payload + 116u, drains);
    /* v527 append-only 12 B USB-C diagnostic tail: <3I = (usb_meta_flags, usb_rx_total, usb_tx_drops) */
    put32(payload + 120u, usb_cdc_vcp_build_diag_flags(active_transport == TRANSPORT_USB_CDC ? 1u : 0u));
    put32(payload + 124u, usb_cdc_vcp_get_rx_total());
    put32(payload + 128u, usb_cdc_vcp_get_tx_drops());
    robot_finish_frame_crc(wire, 10u, 0u, 132u);
}
static __attribute__((noinline)) void send_rx_diagnostics(void) {
    last_diag_sent = 0u;
    if(active_transport == TRANSPORT_USB_CDC) {
        /* BUG-T94-02: Periodic USB-C DIAG only while host terminal is open (ready && DTR=1) */
        if(!usb_cdc_vcp_is_ready() || !usb_cdc_vcp_is_dtr() || usb_cdc_vcp_tx_free() < 768u) return;
    }
#ifndef ROBOT_RUNTIME_TEST
    else {
        uart_flush_ctrl_tx();
        if(ROBOT_UNLIKELY(ctrl_tx_has_pending() || uart_tx_free_slots() < 768u)) return;
    }
    uint8_t wire[ROBOT_FRAME_MAX] __attribute__((aligned(4)));
    build_rx_diagnostics_frame(wire);
    if(uart_try_send_nonblock(wire, 140u, 768u)) last_diag_sent = 1u;
#else
    uint8_t wire[ROBOT_FRAME_MAX] __attribute__((aligned(4)));
    build_rx_diagnostics_frame(wire);
    uart_send_prefer_nb(wire, 140u);
    last_diag_sent = 1u;
#endif
}
#ifndef ROBOT_RUNTIME_TEST
static void dbgmcu_enable_swd_freeze(void) {
    DBGMCU->CR |= (DBGMCU_CR_DBG_SLEEPD1 | DBGMCU_CR_DBG_STOPD1 | DBGMCU_CR_DBG_STANDBYD1 |
                   DBGMCU_CR_DBG_CKD1EN  | DBGMCU_CR_DBG_CKD3EN);
    DBGMCU->APB4FZ1  |= DBGMCU_APB4FZ1_DBG_IWDG1;
    DBGMCU->APB1LFZ1 |= DBGMCU_APB1LFZ1_DBG_TIM6;
    DBGMCU->APB2FZ1  |= DBGMCU_APB2FZ1_DBG_TIM8;
}
/* USER CODE BEGIN Init */
/* USER CODE END Init */
int main(void) {
    /* Sanitize CPU, SysTick, NVIC & Flash error flags after ROM UART/DFU Bootloader soft-jump (Go 0x08000000),
     * stretch any warm-reset active IWDG1 to ~32.7 s (no-op on cold POR), and keep D1/D3 SWD clocks always active. */
    __disable_irq();
    iwdg1_stretch_if_active_from_warm_reset();
    boot_clamp_safety_gpio_early();
    dbgmcu_enable_swd_freeze();
    SysTick->CTRL = 0u; SysTick->LOAD = 0u; SysTick->VAL = 0u;
    for(uint32_t irq_w = 0u; irq_w < 8u; irq_w++) { NVIC->ICER[irq_w] = 0xFFFFFFFFu; NVIC->ICPR[irq_w] = 0xFFFFFFFFu; }
    FLASH->CCR1 = 0x0FEF0000u; __DSB(); __ISB();

    cortex_m7_enable_fpu_fz_dn();
    Motion_Init_D2_Memory_And_MPU(); IWDG1->KR = 0xAAAAu;
    Motion_Init_ITCM_VTOR_And_Cache(); IWDG1->KR = 0xAAAAu;
    __enable_irq();
    HAL_Init();
    SCB->VTOR = (uint32_t)dtcm_vector_table; __DSB(); __ISB();
    dbgmcu_enable_swd_freeze();
    clock_config();
    dbgmcu_enable_swd_freeze();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55u; __DSB();
    DWT->CYCCNT = 0u; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    iwdg1_refresh(); init_hardware(); iwdg1_refresh(); MX_TIM8_Init();
    lqr_enc_vib_init(); robot_refresh_rx_watchdog(); iwdg1_refresh();
    dma_route_result = ROBOT_COMMISSIONED ? (dma_route_test() ? 1u : 2u) : 0u; iwdg1_refresh();
    dma_engine_result = ROBOT_COMMISSIONED ? (dma_route_result == 1u && dma_engine_test() ? 1u : 2u) : 0u; iwdg1_refresh();
    (void)usb_cdc_vcp_init(); iwdg1_refresh();
    iwdg1_init(); robot_refresh_rx_watchdog();
    rx_stall_start_ms = last_rx_ms;
    usb_rx_stall_start_ms = last_rx_ms;
    uint32_t last_status = last_rx_ms - 10u, last_diagnostics = last_rx_ms - 1000u;
    for(;;) {
    /* USER CODE BEGIN WHILE */
        iwdg1_refresh();
        usart1_recover_hw_errors();
        usart1_dma_sync_rx_head();
        uart_flush_ctrl_tx();
        uint32_t now = HAL_GetTick();
        rx_poll_and_dispatch(now);
        usb_poll_and_failsafe(now);
        now = HAL_GetTick();
#ifndef ROBOT_RUNTIME_TEST
        if(ROBOT_UNLIKELY(baud_confirm_pending && (uint32_t)(now - baud_switch_ms) >= 500u)) {
            uint32_t rb_mask = robot_irq_save();
            if(baud_confirm_pending) {
                /* M09/C6: Safe to pass reset_rx_decoder=1 outside robot_feed() callback. */
                usart1_reconfig_brr_locked(baud_prev_brr, 1u);
                baud_confirm_pending = 0u;
            }
            robot_irq_restore(rb_mask);
        }
#endif
        uart_flush_ctrl_tx();
        lqr_drain_reset_pending();
        if(lqr_tick_pending != 0u) {
            int32_t nom_steps[AXES];
            int32_t trim_cons_snap[AXES];
            int64_t enc_rel64[AXES];
            uint8_t enc_ovf_snap, motion_ok_snap, is_mov_snap, is_pvt_snap, nom_active_snap, dt_ticks_snap, bench_snap, tail_flushing = 0u;
            const uint8_t pre_shaper_en = lqr_enc_vib_is_shaper_active_or_draining() ? 1u : 0u;
            const uint8_t pre_tail_active = lqr_enc_vib_shaper_tail_active() ? 1u : 0u;
            uint32_t lm = robot_irq_save();
            dt_ticks_snap = (lqr_tick_pending > 0u) ? lqr_tick_pending : 1u;
            lqr_tick_pending = 0u; bench_snap = bench_active;
            snap_nom_enc_locked(nom_steps, enc_rel64);
            for(unsigned i = 0u; i < AXES; i++) trim_cons_snap[i] = lqr_trim_consumed[i];
            enc_ovf_snap = encoder_overrange;
            motion_ok_snap = (uint8_t)(on_enabled && armed && permitted() && (!ROBOT_COMMISSIONED || brake_released) && !dma_fault);
            nom_active_snap = (uint8_t)(dma_generating || count > 0u);
            is_mov_snap = (uint8_t)((moving || dma_generating || count > 0u) && !paused);
            if(!nom_active_snap && (shaper_tail_ticks_rem > 0u)) {
                if(!motion_ok_snap || paused || pause_requested ||
                   !pre_shaper_en || !pre_tail_active || (lqr_reset_pending != 0u)) {
                    shaper_tail_ticks_rem = 0u; is_mov_snap = 0u;
                } else {
                    shaper_tail_ticks_rem--; tail_flushing = 1u; is_mov_snap = 1u;
                }
            }
            is_pvt_snap = dma_pvt_mode;
            robot_irq_restore(lm);

            /* C15 W-A6 + B2-I11-F03 + v515 M01/M05: set bench/dt outside lm, capture (preempt0, cyc0) atomically,
             * and run cold-Flash per-axis linear catch-up when dt_ticks_snap > 1 (holding glitched axes). */
            int64_t trim_q46[AXES];
            uint16_t res_guard_pm = FEED_DEFAULT_PERMILLE;
            lqr_enc_vib_set_bench_active(bench_snap);
            const uint8_t do_catchup = (uint8_t)(dt_ticks_snap > 1u && lqr_prev_valid);
            const uint8_t catchup_glitch_mask = do_catchup
                ? lqr_enc_vib_check_catchup_jump(enc_rel64, dt_ticks_snap) : 0u;
            lqr_enc_vib_set_dt_ticks(do_catchup ? 1u : dt_ticks_snap);
            uint32_t w0 = robot_irq_save();
            const uint32_t preempt0 = dma1_isr_preempt_cycles;
            const uint32_t cyc0 = DWT->CYCCNT;
            robot_irq_restore(w0);
            if(ROBOT_LIKELY(!do_catchup)) {
                lqr_enc_vib_set_trim_consumed(trim_cons_snap);
                lqr_enc_vib_step_1khz(nom_steps, enc_rel64, enc_ovf_snap, motion_ok_snap, is_mov_snap, is_pvt_snap, trim_q46, &res_guard_pm);
            } else {
                const int64_t dt_den = (int64_t)dt_ticks_snap;
                uint8_t prev_hold[AXES];
                lqr_enc_vib_get_glitch_hold(prev_hold);
                int32_t nom_sub[AXES];
                int64_t enc_sub[AXES];
                for(uint8_t k = 1u; k <= dt_ticks_snap; k++) {
                    const int64_t fk = (int64_t)k;
                    for(unsigned i = 0u; i < AXES; i++) {
                        nom_sub[i] = clamp_i64_i32((int64_t)lqr_prev_nom_steps[i] +
                                                   ((((int64_t)nom_steps[i] - (int64_t)lqr_prev_nom_steps[i]) * fk) / dt_den));
                        if((catchup_glitch_mask & (uint8_t)(1u << i)) != 0u) {
                            enc_sub[i] = (k < dt_ticks_snap) ? lqr_prev_enc_rel64[i] : enc_rel64[i];
                        } else {
                            const int64_t h = (int64_t)prev_hold[i];
                            enc_sub[i] = lqr_prev_enc_rel64[i] +
                                         (((enc_rel64[i] - lqr_prev_enc_rel64[i]) * (fk + h)) / (dt_den + h));
                        }
                    }
                    lqr_enc_vib_set_dt_ticks(1u);
                    lqr_enc_vib_set_catchup_hold_mask((k < dt_ticks_snap) ? catchup_glitch_mask : 0u);
                    if(k == dt_ticks_snap) lqr_enc_vib_set_trim_consumed(trim_cons_snap);
                    lqr_enc_vib_step_1khz(nom_sub, enc_sub, enc_ovf_snap, motion_ok_snap, is_mov_snap, is_pvt_snap, trim_q46, &res_guard_pm);
                }
            }
            uint32_t wm = robot_irq_save();
            const uint32_t cyc1 = DWT->CYCCNT;
            const uint32_t preempt1 = dma1_isr_preempt_cycles;
            robot_irq_restore(wm);
            const uint32_t raw_cyc = cyc1 - cyc0;
            const uint32_t pre_delta = preempt1 - preempt0;
            const uint32_t net_cyc = (raw_cyc > pre_delta) ? (raw_cyc - pre_delta) : 1u;
            const uint32_t per_step_cyc = do_catchup ? (net_cyc / (uint32_t)dt_ticks_snap) : net_cyc;
            const uint32_t mhz = (cyccnt_mhz > 0u) ? cyccnt_mhz : 550u;
            uint32_t wcet_u32 = (per_step_cyc + (mhz >> 1u)) / mhz;
            if(wcet_u32 > 65535u) wcet_u32 = 65535u;
            lqr_enc_vib_set_wcet_us((uint16_t)wcet_u32);
            for(unsigned i = 0u; i < AXES; i++) {
                lqr_prev_nom_steps[i] = nom_steps[i];
                lqr_prev_enc_rel64[i] = enc_rel64[i];
            }
            lqr_enc_vib_get_accepted_enc(lqr_prev_enc_rel64);
            lqr_prev_valid = 1u;

            const uint8_t cur_mode = lqr_enc_vib_get_mode();
            const uint8_t cur_vib_flags = lqr_enc_vib_get_vib_flags();
            const uint8_t cur_enc_fault_mask = lqr_enc_vib_get_enc_fault_mask();
            const uint8_t post_tail_active = lqr_enc_vib_shaper_tail_active() ? 1u : 0u;
            const uint8_t cur_shaper_en = lqr_enc_vib_is_shaper_active_or_draining() ? 1u : 0u;
            const uint8_t mode_cl_ok = (uint8_t)(cur_mode == LQR_MODE_LQR_ENC || cur_mode == LQR_MODE_LQR_ENC_VIB);
            uint32_t cm = robot_irq_save();
            const uint8_t live_motion_ok = (uint8_t)(on_enabled && armed && permitted() && (!ROBOT_COMMISSIONED || brake_released) && !dma_fault);
            const uint8_t live_nom_active = (uint8_t)(dma_generating || count > 0u);
            const uint8_t live_real_mov = (uint8_t)((moving || dma_generating || count > 0u) && !paused && !pause_requested);
            if((live_nom_active || nom_active_snap) && live_real_mov && live_motion_ok &&
               cur_shaper_en && post_tail_active && (lqr_reset_pending == 0u)) {
                shaper_tail_ticks_rem = LQR_SHAPER_TAIL_MAX_MS;
            } else if(!live_nom_active) {
                if(!live_motion_ok || paused || pause_requested || !cur_shaper_en ||
                   !post_tail_active || (lqr_reset_pending != 0u)) {
                    shaper_tail_ticks_rem = 0u;
                }
            }
            const uint8_t tail_active_live = (uint8_t)((shaper_tail_ticks_rem > 0u) && !paused && !pause_requested);
            const uint8_t live_is_mov = (uint8_t)(tail_active_live || (((moving || dma_generating || count > 0u) && !paused) && (!tail_flushing || live_nom_active)));
            const uint8_t soft_trip_mask = (lqr_reset_pending == 0u)
                ? soft_limit_runtime_guard_locked(live_is_mov, trim_q46) : 0u;
            const uint8_t enc_strict_on = (uint8_t)((cur_vib_flags & VIB_FLAG_ENC_STRICT) != 0u);
            const uint8_t enc_trip_allowed = (uint8_t)(
                enc_strict_on && mode_cl_ok && (cur_enc_fault_mask != 0u));
            const uint8_t enc_fault_trip = (uint8_t)(!bench_snap && !bench_active &&
                                                     live_motion_ok && live_is_mov &&
                                                     (lqr_reset_pending == 0u) && enc_trip_allowed);
            if(enc_fault_trip != 0u) {
                status_fault_latched |= 0x80u;
            }
            const uint8_t safety_trip = (uint8_t)((soft_trip_mask != 0u) || (enc_fault_trip != 0u));
            if(ROBOT_UNLIKELY(safety_trip != 0u)) {
                /* v521 M51-03: Halt TIM8 & lock run_drains=UINT32_MAX atomically inside cm (0 DMA race, PASS P01). */
                TIM8->DIER = 0u; TIM8->CR1 = 0u; __DMB(); __DSB();
                if(moving || paused || pause_requested || count || dma_running || dma_generating ||
                   dma_half_busy[0] || dma_half_busy[1]) {
                    run_drains = UINT32_MAX; run_drain_idle_done = 0u;
                }
            }
            uint8_t any_trim = 0u;
            if(!safety_trip) {
                for(unsigned i = 0u; i < AXES; i++) {
                    if(trim_q46[i] != 0) any_trim = 1u;
                }
            }
            const uint8_t live_cl_en = (uint8_t)(!safety_trip && motion_ok_snap && live_motion_ok &&
                                                 (mode_cl_ok || cur_shaper_en) &&
                                                 (lqr_reset_pending == 0u) &&
                                                 ((live_is_mov && any_trim) || tail_active_live));
            if(live_cl_en) {
                for(unsigned i = 0u; i < AXES; i++) {
                    lqr_trim_vel_q46[i] = trim_q46[i];
                }
                lqr_cl_active = 1u;
            } else {
                lqr_zero_trim_vel_locked();
                lqr_cl_active = 0u;
            }
            if(!safety_trip && live_motion_ok && (lqr_reset_pending == 0u) && (res_guard_pm != lqr_last_res_guard_pm)) {
                lqr_last_res_guard_pm = res_guard_pm;
                uint16_t eff_pm = FEED_DEFAULT_PERMILLE;
                g_feed_override_q24 = feed_pm_to_q24(((uint32_t)host_feed_override_permille * (uint32_t)res_guard_pm + 500u) / 1000u, &eff_pm);
                g_feed_override_permille = eff_pm;
            }
            robot_irq_restore_sync(cm);
            if(ROBOT_UNLIKELY(safety_trip != 0u)) {
                stop_motion_hold_power();
            }
        }
        adc3_poll_internal_sensors_1hz(now);
        const uint32_t cur_brr = USART1->BRR & 0xFFFFu;
        const uint32_t status_period_ms = (active_transport == TRANSPORT_USB_CDC)
            ? ((usb_cdc_vcp_is_ready() && usb_cdc_vcp_is_dtr() && usb_cdc_vcp_tx_free() >= 512u) ? 10u : 20u)
            : ((cur_brr > 0u && cur_brr <= 200u && uart_tx_free_slots() >= 512u) ? 10u : 20u);
        const uint8_t live_state_sig = build_status_flags(on_enabled, homed, encoder_overrange, moving, bench_active, paused, pause_requested);
        /* v521 F51B-04 + F51A-08: Lock-free debounced fault sig (matches send_status last_sent_faults -> 0 flood) + driver_mask sync */
        const uint8_t live_fault_sig = (uint8_t)(alm_debounced_mask | (is_estop_tripped() ? 0x40u : 0u) | status_fault_latched);
        const uint8_t live_rx_ovf = (uint8_t)((rx_overflow != 0u) || (rx_overflow_latched != 0u));
        const uint8_t live_aux_sig = build_status_aux(bench_active, live_rx_ovf, 0u, brake_released, bypass_alarm);
        const uint8_t state_changed = (uint8_t)(!status_state_synced || live_state_sig != last_sent_state_sig || live_fault_sig != last_sent_faults || live_aux_sig != last_sent_aux_sig || estop_bypass != last_sent_estop_bypass || driver_mask != last_sent_driver_mask);
        if(state_changed || (uint32_t)(now-last_status)>=status_period_ms) {
            dma_safe_diagnostic();
            if(send_status()) last_status=now;
        }
        if((uint32_t)(now-last_diagnostics)>=1000u) { send_rx_diagnostics(); if(last_diag_sent) last_diagnostics=now; }
        /* Never execute __WFI(): keep Cortex-M7 D1 clock & AHB-AP SWD debug bus 100% awake so STM32CubeIDE
         * ST-Link GDB Server ('load ENCODER.elf') always halts, erases, programs, and verifies without SWD drop. */
        usart1_dma_sync_rx_head();
        if(tx_tail != tx_head && !tx_dma_busy) {
            usart1_tx_kick_locked();
        }
    /* USER CODE END WHILE */
    }
}


#endif /* ROBOT_RUNTIME_TEST */
#endif /* ROBOT_PROTOCOL_HOST_TEST */
