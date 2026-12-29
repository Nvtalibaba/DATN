/* STM32H723ZGT6 Bare-Metal USB 2.0 CDC-ACM VCP on USB1_OTG_HS (Internal FS PHY 12 Mbps).
 * - Placed 100% in Flash .text / .rodata and RAM_D1 .bss (+0 B ITCM, +0 B DTCM, 0 veneers).
 * - Slave/FIFO mode -> zero D-Cache coherency issues.
 * - VBUS sensing disabled (VBDEN=0, BVALOEN=1, BVALOVAL=1) -> PA9 remains 100% USART1_TX.
 * - Native Windows 10/11 usbser.sys compatible (VID 0x0483, PID 0x5740, CDC-ACM 1.10).
 * - Automatic ZLP emission on exact multiples of 64 B, hardware NAK backpressure on EP1 OUT,
 *   and immediate disconnect/suspend/reset/DTR-fall fail-safe notification. */

#include "usb_cdc_vcp.h"
#include <string.h>

#if !defined(ROBOT_RUNTIME_TEST) && !defined(ROBOT_PROTOCOL_HOST_TEST)
#include "stm32h7xx_hal.h"
#define USB_CDC_HW_TARGET 1
#else
#define USB_CDC_HW_TARGET 0
#endif

#define USB_CDC_RING_MASK       (USB_CDC_VCP_RING_SIZE - 1u)
#define USB_CDC_EP0_MPS         64u
#define USB_CDC_EP1_MPS         64u
#define USB_CDC_EP2_MPS         8u
#define USB_TX1_FIFO_WORDS      256u

/* USB Standard Request Codes */
#define USB_REQ_GET_STATUS          0x00u
#define USB_REQ_CLEAR_FEATURE       0x01u
#define USB_REQ_SET_FEATURE         0x03u
#define USB_REQ_SET_ADDRESS         0x05u
#define USB_REQ_GET_DESCRIPTOR      0x06u
#define USB_REQ_GET_CONFIGURATION   0x08u
#define USB_REQ_SET_CONFIGURATION   0x09u
#define USB_REQ_GET_INTERFACE       0x0Au
#define USB_REQ_SET_INTERFACE       0x0Bu

/* USB Descriptor Types */
#define USB_DESC_TYPE_DEVICE        0x01u
#define USB_DESC_TYPE_CONFIG        0x02u
#define USB_DESC_TYPE_STRING        0x03u

/* CDC Class Request Codes */
#define CDC_REQ_SET_LINE_CODING         0x20u
#define CDC_REQ_GET_LINE_CODING         0x21u
#define CDC_REQ_SET_CONTROL_LINE_STATE  0x22u
#define CDC_REQ_SEND_BREAK              0x23u

/* USB 2.0 Device Descriptor (18 B) — VID 0x0483, PID 0x5740, CDC-ACM (02/02/00) */
static const uint8_t s_dev_desc[18] = {
    18u, 0x01u,                 /* bLength, bDescriptorType (DEVICE) */
    0x00u, 0x02u,               /* bcdUSB 2.00 */
    0x02u, 0x02u, 0x00u,        /* bDeviceClass=CDC, SubClass=ACM, Protocol=0 */
    USB_CDC_EP0_MPS,            /* bMaxPacketSize0 = 64 */
    0x83u, 0x04u,               /* idVendor  = 0x0483 (STMicroelectronics) */
    0x40u, 0x57u,               /* idProduct = 0x5740 (Virtual COM Port) */
    0x00u, 0x02u,               /* bcdDevice = 2.00 */
    1u, 2u, 3u,                 /* iManufacturer, iProduct, iSerialNumber */
    1u                          /* bNumConfigurations = 1 */
};

/* USB 2.0 Configuration Descriptor (67 B): Interface 0 (CDC Control + EP2 IN 8B) +
 * Interface 1 (CDC Data + EP1 OUT 64B + EP1 IN 64B). */
static const uint8_t s_cfg_desc[67] = {
    /* Configuration Descriptor (9 B) */
    9u, 0x02u, 67u, 0u, 2u, 1u, 0u, 0xC0u, 50u,
    /* Interface 0: CDC Communication Control (9 B) */
    9u, 0x04u, 0u, 0u, 1u, 0x02u, 0x02u, 0x01u, 0u,
    /* CDC Header Functional Descriptor (5 B) */
    5u, 0x24u, 0x00u, 0x10u, 0x01u,
    /* CDC Call Management Functional Descriptor (5 B) */
    5u, 0x24u, 0x01u, 0x00u, 0x01u,
    /* CDC ACM Functional Descriptor (4 B): Line Coding + Control Line State */
    4u, 0x24u, 0x02u, 0x02u,
    /* CDC Union Functional Descriptor (5 B): Master IF0, Slave IF1 */
    5u, 0x24u, 0x06u, 0x00u, 0x01u,
    /* Endpoint 2 IN Interrupt (7 B, 8 B MPS, 16 ms interval) */
    7u, 0x05u, 0x82u, 0x03u, USB_CDC_EP2_MPS, 0u, 16u,
    /* Interface 1: CDC Data (9 B) */
    9u, 0x04u, 1u, 0u, 2u, 0x0Au, 0x00u, 0x00u, 0u,
    /* Endpoint 1 OUT Bulk (7 B, 64 B MPS) */
    7u, 0x05u, 0x01u, 0x02u, USB_CDC_EP1_MPS, 0u, 0u,
    /* Endpoint 1 IN Bulk (7 B, 64 B MPS) */
    7u, 0x05u, 0x81u, 0x02u, USB_CDC_EP1_MPS, 0u, 0u
};

static const uint8_t s_str_lang[4] = { 4u, 0x03u, 0x09u, 0x04u }; /* en-US */
static const char s_str_mfg[]  = "DATN Robot 6-DOF";
static const char s_str_prod[] = "STM32H723 Robot 6-DOF USB-C";

/* Controller state (RAM_D1 .bss / .data — 0 B DTCM, 0 B ITCM) */
static uint8_t s_rx_ring[USB_CDC_VCP_RING_SIZE];
static uint8_t s_tx_ring[USB_CDC_VCP_RING_SIZE];
static volatile uint16_t s_rx_head = 0u, s_rx_tail = 0u;
static volatile uint16_t s_tx_head = 0u, s_tx_tail = 0u;

static volatile uint8_t s_inited = 0u;
static volatile uint8_t s_configured = 0u;
static volatile uint8_t s_dtr = 0u;
static volatile uint8_t s_rts = 0u;
static volatile uint8_t s_suspended = 0u;
static volatile uint8_t s_disconnect_event = 0u;
static volatile uint8_t s_dev_addr = 0u;
static volatile uint8_t s_ep1_tx_busy = 0u;
static volatile uint8_t s_ep1_need_zlp = 0u;
static volatile uint8_t s_ep1_out_stalled_full = 0u;
static volatile uint8_t s_ep1_in_halted = 0u;
static volatile uint8_t s_ep1_out_halted = 0u;
static volatile uint8_t s_ep2_in_halted = 0u;

static volatile uint32_t s_rx_total = 0u;
static volatile uint32_t s_rx_drops = 0u;
static volatile uint32_t s_tx_drops = 0u;

/* EP0 Control state */
static uint8_t s_setup_buf[8];
static uint8_t s_ep0_buf[80];
static const uint8_t *s_ep0_tx_ptr = NULL;
static uint16_t s_ep0_tx_rem = 0u;
static uint8_t s_ep0_tx_need_zlp = 0u;
static uint8_t s_ep0_expect_status_out = 0u;
static uint8_t s_ep0_out_pending = 0u;
static uint16_t s_ep0_out_expect = 0u;
static uint16_t s_ep0_out_got = 0u;
static uint8_t s_ep0_out_buf[16];
/* Default CDC line coding: 115200 bps, 1 stop bit (0), no parity (0), 8 data bits */
static uint8_t s_line_coding[7] = { 0x00u, 0xC2u, 0x01u, 0x00u, 0x00u, 0x00u, 0x08u };

#if USB_CDC_HW_TARGET
#define USBx_BASE       USB1_OTG_HS_PERIPH_BASE
#define USBx            ((USB_OTG_GlobalTypeDef *)USBx_BASE)
#define USBx_DEVICE     ((USB_OTG_DeviceTypeDef *)(USBx_BASE + USB_OTG_DEVICE_BASE))
#define USBx_INEP(i)    ((USB_OTG_INEndpointTypeDef *)(USBx_BASE + USB_OTG_IN_ENDPOINT_BASE + ((uint32_t)(i) * USB_OTG_EP_REG_SIZE)))
#define USBx_OUTEP(i)   ((USB_OTG_OUTEndpointTypeDef *)(USBx_BASE + USB_OTG_OUT_ENDPOINT_BASE + ((uint32_t)(i) * USB_OTG_EP_REG_SIZE)))
#define USBx_PCGCCTL    (*(__IO uint32_t *)(USBx_BASE + USB_OTG_PCGCCTL_BASE))
#define USBx_DFIFO(i)   (*(__IO uint32_t *)(USBx_BASE + USB_OTG_FIFO_BASE + ((uint32_t)(i) * USB_OTG_FIFO_SIZE)))

static inline uint32_t usb_irq_lock(void) {
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    return pm;
}
static inline void usb_irq_unlock(uint32_t pm) {
    __DMB();
    __set_PRIMASK(pm);
}
static void usb_flush_tx_fifo_hw(uint32_t num) {
    for (uint32_t w = 0u; w < 20000u && !(USBx->GRSTCTL & USB_OTG_GRSTCTL_AHBIDL); w++) { __NOP(); }
    USBx->GRSTCTL = USB_OTG_GRSTCTL_TXFFLSH | ((num & 0x1Fu) << USB_OTG_GRSTCTL_TXFNUM_Pos);
    for (uint32_t w = 0u; w < 20000u && (USBx->GRSTCTL & USB_OTG_GRSTCTL_TXFFLSH); w++) { __NOP(); }
}
static void usb_flush_rx_fifo_hw(void) {
    for (uint32_t w = 0u; w < 20000u && !(USBx->GRSTCTL & USB_OTG_GRSTCTL_AHBIDL); w++) { __NOP(); }
    USBx->GRSTCTL = USB_OTG_GRSTCTL_RXFFLSH;
    for (uint32_t w = 0u; w < 20000u && (USBx->GRSTCTL & USB_OTG_GRSTCTL_RXFFLSH); w++) { __NOP(); }
}
static void usb_write_fifo_hw(uint8_t ep, const uint8_t *src, uint16_t len) {
    uint16_t words = (uint16_t)((len + 3u) >> 2u);
    for (uint16_t w = 0u; w < words; w++) {
        uint32_t v = 0u;
        const uint16_t off = (uint16_t)(w << 2u);
        for (uint16_t b = 0u; b < 4u && (uint16_t)(off + b) < len; b++) {
            v |= ((uint32_t)src[off + b]) << (b << 3u);
        }
        USBx_DFIFO(ep) = v;
    }
}
static void usb_drain_rx_fifo_hw(uint16_t bcnt) {
    uint16_t words = (uint16_t)((bcnt + 3u) >> 2u);
    for (uint16_t w = 0u; w < words; w++) { (void)USBx_DFIFO(0u); }
}
#else
static uint8_t s_sil_ep0_resp[256];
static uint16_t s_sil_ep0_resp_len = 0u;
static uint8_t s_sil_ep0_stalled = 0u;
static uint8_t s_sil_in_pkt[USB_CDC_VCP_MAX_PKT_SIZE];
static uint16_t s_sil_in_pkt_len = 0u;
static uint8_t s_sil_in_pkt_valid = 0u;
static uint32_t s_sil_flush_hw_ops = 0u;

static inline uint32_t usb_irq_lock(void) { return 0u; }
static inline void usb_irq_unlock(uint32_t pm) { (void)pm; }
#endif

static inline uint16_t ring_used(uint16_t h, uint16_t t) {
    return (uint16_t)((h - t) & USB_CDC_RING_MASK);
}
static inline uint16_t ring_free(uint16_t h, uint16_t t) {
    return (uint16_t)(USB_CDC_RING_MASK - ring_used(h, t));
}

static uint16_t build_ascii_string_desc(uint8_t *dst, const char *str, size_t max_chars) {
    size_t n = 0u;
    while (str[n] != '\0' && n < max_chars) { n++; }
    const uint16_t total = (uint16_t)(2u + (n * 2u));
    dst[0] = (uint8_t)total;
    dst[1] = USB_DESC_TYPE_STRING;
    for (size_t i = 0u; i < n; i++) {
        dst[2u + (i * 2u)] = (uint8_t)str[i];
        dst[3u + (i * 2u)] = 0u;
    }
    return total;
}

static uint16_t build_serial_string_desc(uint8_t *dst) {
    static const char hex_lut[17] = "0123456789ABCDEF";
    uint32_t uid[3];
#if USB_CDC_HW_TARGET
    uid[0] = *(const volatile uint32_t *)(uintptr_t)(UID_BASE + 0x00u);
    uid[1] = *(const volatile uint32_t *)(uintptr_t)(UID_BASE + 0x04u);
    uid[2] = *(const volatile uint32_t *)(uintptr_t)(UID_BASE + 0x08u);
#else
    uid[0] = 0x01234567u;
    uid[1] = 0x89ABCDEFu;
    uid[2] = 0x55AA1234u;
#endif
    char ser[25];
    for (uint32_t w = 0u; w < 3u; w++) {
        uint32_t v = uid[w];
        for (uint32_t n = 0u; n < 8u; n++) {
            ser[(w * 8u) + n] = hex_lut[(v >> ((7u - n) * 4u)) & 0x0Fu];
        }
    }
    ser[24] = '\0';
    return build_ascii_string_desc(dst, ser, 24u);
}

static void ep0_arm_out_setup(void) {
#if USB_CDC_HW_TARGET
    /* ST HAL USB_EP0_OutStart() for DWC2 core > 3.00a: never overwrite while EPENA=1;
     * in Slave mode SETUP reception only requires STUPCNT/PKTCNT/XFRSIZ (no EPENA). */
    if ((USBx_OUTEP(0u)->DOEPCTL & USB_OTG_DOEPCTL_EPENA) != 0u) { return; }
    USBx_OUTEP(0u)->DOEPTSIZ = (3u << USB_OTG_DOEPTSIZ_STUPCNT_Pos) |
                               (1u << USB_OTG_DOEPTSIZ_PKTCNT_Pos) |
                               (3u * 8u);
#endif
}

static void ep0_arm_out_data(uint16_t expect_len) {
    (void)expect_len;
#if USB_CDC_HW_TARGET
    USBx_OUTEP(0u)->DOEPTSIZ = (3u << USB_OTG_DOEPTSIZ_STUPCNT_Pos) |
                               (1u << USB_OTG_DOEPTSIZ_PKTCNT_Pos) |
                               USB_CDC_EP0_MPS;
    USBx_OUTEP(0u)->DOEPCTL = (USBx_OUTEP(0u)->DOEPCTL & ~USB_OTG_DOEPCTL_STALL) |
                              (USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_CNAK);
#endif
}

static void ep0_stall(void) {
    s_ep0_tx_ptr = NULL;
    s_ep0_tx_rem = 0u;
    s_ep0_tx_need_zlp = 0u;
    s_ep0_expect_status_out = 0u;
    s_ep0_out_pending = 0u;
#if USB_CDC_HW_TARGET
    USBx_INEP(0u)->DIEPCTL |= USB_OTG_DIEPCTL_STALL;
    USBx_OUTEP(0u)->DOEPCTL |= USB_OTG_DOEPCTL_STALL;
    ep0_arm_out_setup();
#else
    s_sil_ep0_stalled = 1u;
#endif
}

static void ep0_send_next_chunk(void) {
    uint16_t chunk = (s_ep0_tx_rem > USB_CDC_EP0_MPS) ? USB_CDC_EP0_MPS : s_ep0_tx_rem;
#if USB_CDC_HW_TARGET
    USBx_INEP(0u)->DIEPTSIZ = (1u << USB_OTG_DIEPTSIZ_PKTCNT_Pos) | (uint32_t)chunk;
    USBx_INEP(0u)->DIEPCTL = (USBx_INEP(0u)->DIEPCTL & ~USB_OTG_DIEPCTL_STALL) |
                             (USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_CNAK);
    if (chunk > 0u && s_ep0_tx_ptr != NULL) {
        usb_write_fifo_hw(0u, s_ep0_tx_ptr, chunk);
    }
#else
    if (chunk > 0u && s_ep0_tx_ptr != NULL &&
        (uint16_t)(s_sil_ep0_resp_len + chunk) <= (uint16_t)sizeof(s_sil_ep0_resp)) {
        memcpy(&s_sil_ep0_resp[s_sil_ep0_resp_len], s_ep0_tx_ptr, chunk);
        s_sil_ep0_resp_len = (uint16_t)(s_sil_ep0_resp_len + chunk);
    }
#endif
    if (s_ep0_tx_ptr != NULL) { s_ep0_tx_ptr += chunk; }
    s_ep0_tx_rem = (uint16_t)(s_ep0_tx_rem - chunk);
}

static void ep0_start_in(const uint8_t *data, uint16_t len, uint16_t req_wlen) {
    const uint16_t send_len = (len < req_wlen) ? len : req_wlen;
    s_ep0_tx_ptr = data;
    s_ep0_tx_rem = send_len;
    s_ep0_tx_need_zlp = (uint8_t)((send_len > 0u) && (send_len < req_wlen) && ((send_len % USB_CDC_EP0_MPS) == 0u));
    s_ep0_expect_status_out = 1u;
    ep0_send_next_chunk();
#if !USB_CDC_HW_TARGET
    while (s_ep0_tx_rem > 0u) {
        ep0_send_next_chunk();
    }
    if (s_ep0_tx_need_zlp) {
        s_ep0_tx_need_zlp = 0u;
    }
    if (s_ep0_expect_status_out) {
        s_ep0_expect_status_out = 0u;
        ep0_arm_out_data(0u);
    }
#endif
}

static void ep0_send_zlp(void) {
    s_ep0_tx_ptr = NULL;
    s_ep0_tx_rem = 0u;
    s_ep0_tx_need_zlp = 0u;
    s_ep0_expect_status_out = 0u;
    ep0_send_next_chunk();
}

static void ep1_arm_out_locked(void) {
    if (!s_configured || s_ep1_out_halted) { return; }
    if (ring_free(s_rx_head, s_rx_tail) < USB_CDC_EP1_MPS) {
        s_ep1_out_stalled_full = 1u;
        return;
    }
    s_ep1_out_stalled_full = 0u;
#if USB_CDC_HW_TARGET
    USBx_OUTEP(1u)->DOEPTSIZ = (1u << USB_OTG_DOEPTSIZ_PKTCNT_Pos) | USB_CDC_EP1_MPS;
    USBx_OUTEP(1u)->DOEPCTL |= (USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_CNAK);
#endif
}

static void ep1_flush_tx_locked(void) {
    const uint8_t was_busy = s_ep1_tx_busy;
    s_tx_head = 0u;
    s_tx_tail = 0u;
    s_ep1_tx_busy = 0u;
    s_ep1_need_zlp = 0u;
#if USB_CDC_HW_TARGET
    /* BUG-T94-03: Only touch DIEPCTL(1)/TXFFLSH when EP1 IN is active or TxFIFO is non-empty.
     * Follow RM0468 safe IN EP disable sequence: SGINAK -> GINAKEFF -> EPDIS|SNAK -> EPDISD -> TXFFLSH(1) -> CGINAK. */
    const uint32_t diepctl1 = USBx_INEP(1u)->DIEPCTL;
    const uint32_t txf_free = USBx_INEP(1u)->DTXFSTS & USB_OTG_DTXFSTS_INEPTFSAV_Msk;
    if ((diepctl1 & USB_OTG_DIEPCTL_EPENA) != 0u) {
        USBx_DEVICE->DCTL |= USB_OTG_DCTL_SGINAK;
        for (uint32_t w = 0u; w < 512u && !(USBx->GINTSTS & USB_OTG_GINTSTS_GINAKEFF); w++) { __NOP(); }
        USBx_INEP(1u)->DIEPCTL |= (USB_OTG_DIEPCTL_EPDIS | USB_OTG_DIEPCTL_SNAK);
        for (uint32_t w = 0u; w < 512u && !(USBx_INEP(1u)->DIEPINT & USB_OTG_DIEPINT_EPDISD); w++) { __NOP(); }
        USBx_INEP(1u)->DIEPINT = USB_OTG_DIEPINT_EPDISD;
        usb_flush_tx_fifo_hw(1u);
        USBx_DEVICE->DCTL |= USB_OTG_DCTL_CGINAK;
    } else if (was_busy != 0u || txf_free < USB_TX1_FIFO_WORDS) {
        usb_flush_tx_fifo_hw(1u);
    }
#else
    (void)was_busy;
    s_sil_flush_hw_ops++;
    s_sil_in_pkt_valid = 0u;
    s_sil_in_pkt_len = 0u;
#endif
}

static void ep1_kick_tx_locked(void) {
    if (s_ep1_tx_busy || !s_configured || s_suspended || s_ep1_in_halted) { return; }
    const uint16_t avail = ring_used(s_tx_head, s_tx_tail);
    if (avail == 0u) {
        if (s_ep1_need_zlp) {
            s_ep1_need_zlp = 0u;
            s_ep1_tx_busy = 1u;
#if USB_CDC_HW_TARGET
            USBx_INEP(1u)->DIEPTSIZ = (1u << USB_OTG_DIEPTSIZ_PKTCNT_Pos) | 0u;
            USBx_INEP(1u)->DIEPCTL |= (USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_CNAK);
#else
            s_sil_in_pkt_len = 0u;
            s_sil_in_pkt_valid = 1u;
#endif
        }
        return;
    }
    const uint16_t chunk = (avail > USB_CDC_EP1_MPS) ? USB_CDC_EP1_MPS : avail;
#if USB_CDC_HW_TARGET
    const uint16_t words = (uint16_t)((chunk + 3u) >> 2u);
    if ((USBx_INEP(1u)->DTXFSTS & USB_OTG_DTXFSTS_INEPTFSAV_Msk) < (uint32_t)words) {
        return;
    }
#endif
    uint8_t pkt[USB_CDC_EP1_MPS];
    uint16_t t = s_tx_tail;
    for (uint16_t i = 0u; i < chunk; i++) {
        pkt[i] = s_tx_ring[t];
        t = (uint16_t)((t + 1u) & USB_CDC_RING_MASK);
    }
    s_tx_tail = t;
    s_ep1_need_zlp = (chunk == USB_CDC_EP1_MPS) ? 1u : 0u;
    s_ep1_tx_busy = 1u;
#if USB_CDC_HW_TARGET
    USBx_INEP(1u)->DIEPTSIZ = (1u << USB_OTG_DIEPTSIZ_PKTCNT_Pos) | (uint32_t)chunk;
    USBx_INEP(1u)->DIEPCTL |= (USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_CNAK);
    usb_write_fifo_hw(1u, pkt, chunk);
#else
    memcpy(s_sil_in_pkt, pkt, chunk);
    s_sil_in_pkt_len = chunk;
    s_sil_in_pkt_valid = 1u;
#endif
}

static void usb_activate_cdc_endpoints_locked(uint8_t enable) {
    if (enable) {
        s_configured = 1u;
        s_ep1_in_halted = 0u;
        s_ep1_out_halted = 0u;
        s_ep2_in_halted = 0u;
        ep1_flush_tx_locked();
        s_rx_head = 0u;
        s_rx_tail = 0u;
        s_ep1_out_stalled_full = 0u;
#if USB_CDC_HW_TARGET
        USBx_OUTEP(1u)->DOEPCTL = (USB_CDC_EP1_MPS << USB_OTG_DOEPCTL_MPSIZ_Pos) |
                                  USB_OTG_DOEPCTL_USBAEP |
                                  (2u << USB_OTG_DOEPCTL_EPTYP_Pos) |
                                  USB_OTG_DOEPCTL_SD0PID_SEVNFRM |
                                  USB_OTG_DOEPCTL_SNAK;
        USBx_INEP(1u)->DIEPCTL = (USB_CDC_EP1_MPS << USB_OTG_DIEPCTL_MPSIZ_Pos) |
                                 USB_OTG_DIEPCTL_USBAEP |
                                 (2u << USB_OTG_DIEPCTL_EPTYP_Pos) |
                                 (1u << USB_OTG_DIEPCTL_TXFNUM_Pos) |
                                 USB_OTG_DIEPCTL_SD0PID_SEVNFRM |
                                 USB_OTG_DIEPCTL_SNAK;
        USBx_INEP(2u)->DIEPCTL = (USB_CDC_EP2_MPS << USB_OTG_DIEPCTL_MPSIZ_Pos) |
                                 USB_OTG_DIEPCTL_USBAEP |
                                 (3u << USB_OTG_DIEPCTL_EPTYP_Pos) |
                                 (2u << USB_OTG_DIEPCTL_TXFNUM_Pos) |
                                 USB_OTG_DIEPCTL_SD0PID_SEVNFRM |
                                 USB_OTG_DIEPCTL_SNAK;
        USBx_DEVICE->DAINTMSK |= (1u << 1u) | (1u << 2u) | (1u << 17u);
#endif
        ep1_arm_out_locked();
    } else {
        if (s_configured || s_dtr) { s_disconnect_event = 1u; }
        s_configured = 0u;
        s_dtr = 0u;
        s_rts = 0u;
        ep1_flush_tx_locked();
#if USB_CDC_HW_TARGET
        USBx_DEVICE->DAINTMSK &= ~((1u << 1u) | (1u << 2u) | (1u << 17u));
        USBx_OUTEP(1u)->DOEPCTL &= ~USB_OTG_DOEPCTL_USBAEP;
        USBx_INEP(1u)->DIEPCTL &= ~USB_OTG_DIEPCTL_USBAEP;
        USBx_INEP(2u)->DIEPCTL &= ~USB_OTG_DIEPCTL_USBAEP;
#endif
    }
}

static void usb_handle_bus_reset_locked(void) {
    if (s_configured || s_dtr) { s_disconnect_event = 1u; }
    s_configured = 0u;
    s_dtr = 0u;
    s_rts = 0u;
    s_suspended = 0u;
    s_dev_addr = 0u;
    s_ep0_tx_ptr = NULL;
    s_ep0_tx_rem = 0u;
    s_ep0_tx_need_zlp = 0u;
    s_ep0_expect_status_out = 0u;
    s_ep0_out_pending = 0u;
    s_rx_head = 0u;
    s_rx_tail = 0u;
    s_ep1_out_stalled_full = 0u;
    s_ep1_in_halted = 0u;
    s_ep1_out_halted = 0u;
    s_ep2_in_halted = 0u;
    ep1_flush_tx_locked();
#if USB_CDC_HW_TARGET
    USBx_DEVICE->DCTL &= ~USB_OTG_DCTL_RWUSIG;
    usb_flush_tx_fifo_hw(0x10u);
    usb_flush_rx_fifo_hw();
    for (uint8_t ep = 0u; ep < 4u; ep++) {
        USBx_INEP(ep)->DIEPINT = 0xFB7Fu;
        USBx_INEP(ep)->DIEPCTL &= ~USB_OTG_DIEPCTL_STALL;
        USBx_OUTEP(ep)->DOEPINT = 0xFB7Fu;
        USBx_OUTEP(ep)->DOEPCTL = (USBx_OUTEP(ep)->DOEPCTL & ~USB_OTG_DOEPCTL_STALL) | USB_OTG_DOEPCTL_SNAK;
    }
    USBx_DEVICE->DCFG &= ~USB_OTG_DCFG_DAD_Msk;
    USBx_DEVICE->DIEPMSK = USB_OTG_DIEPMSK_XFRCM;
    USBx_DEVICE->DOEPMSK = USB_OTG_DOEPMSK_STUPM | USB_OTG_DOEPMSK_XFRCM;
    USBx_DEVICE->DAINTMSK = (1u << 0u) | (1u << 16u);
    USBx_DEVICE->DIEPEMPMSK = 0u;
    ep0_arm_out_setup();
#endif
}

static void usb_handle_setup_locked(const uint8_t req[8]) {
    const uint8_t bm_req = req[0];
    const uint8_t b_req  = req[1];
    const uint16_t w_val = (uint16_t)req[2] | ((uint16_t)req[3] << 8u);
    const uint16_t w_idx = (uint16_t)req[4] | ((uint16_t)req[5] << 8u);
    const uint16_t w_len = (uint16_t)req[6] | ((uint16_t)req[7] << 8u);
    const uint8_t req_type = (uint8_t)(bm_req & 0x60u);
    const uint8_t req_rcpt = (uint8_t)(bm_req & 0x1Fu);

    s_ep0_expect_status_out = 0u;
    s_ep0_out_pending = 0u;
    s_ep0_out_expect = 0u;
    s_ep0_out_got = 0u;

    if (req_type == 0x00u) {
        /* Standard USB 2.0 Device / Interface / Endpoint Requests */
        switch (b_req) {
        case USB_REQ_GET_DESCRIPTOR: {
            const uint8_t dtype = (uint8_t)(w_val >> 8u);
            const uint8_t didx  = (uint8_t)(w_val & 0xFFu);
            if (dtype == USB_DESC_TYPE_DEVICE && didx == 0u) {
                ep0_start_in(s_dev_desc, (uint16_t)sizeof(s_dev_desc), w_len);
                return;
            }
            if (dtype == USB_DESC_TYPE_CONFIG && didx == 0u) {
                ep0_start_in(s_cfg_desc, (uint16_t)sizeof(s_cfg_desc), w_len);
                return;
            }
            if (dtype == USB_DESC_TYPE_STRING) {
                if (didx == 0u) {
                    ep0_start_in(s_str_lang, (uint16_t)sizeof(s_str_lang), w_len);
                    return;
                }
                if (didx == 1u) {
                    uint16_t sl = build_ascii_string_desc(s_ep0_buf, s_str_mfg, 32u);
                    ep0_start_in(s_ep0_buf, sl, w_len);
                    return;
                }
                if (didx == 2u) {
                    uint16_t sl = build_ascii_string_desc(s_ep0_buf, s_str_prod, 36u);
                    ep0_start_in(s_ep0_buf, sl, w_len);
                    return;
                }
                if (didx == 3u) {
                    uint16_t sl = build_serial_string_desc(s_ep0_buf);
                    ep0_start_in(s_ep0_buf, sl, w_len);
                    return;
                }
            }
            /* Device Qualifier (0x06), Other Speed (0x07), BOS (0x0F), unknown -> STALL per FS USB 2.0 */
            ep0_stall();
            return;
        }
        case USB_REQ_SET_ADDRESS: {
            const uint8_t addr = (uint8_t)(w_val & 0x7Fu);
            s_dev_addr = addr;
#if USB_CDC_HW_TARGET
            /* DWC2 hardware rule: set DCFG.DAD BEFORE sending Status IN ZLP */
            USBx_DEVICE->DCFG = (USBx_DEVICE->DCFG & ~USB_OTG_DCFG_DAD_Msk) |
                                ((uint32_t)addr << USB_OTG_DCFG_DAD_Pos);
#endif
            ep0_send_zlp();
            return;
        }
        case USB_REQ_SET_CONFIGURATION: {
            const uint8_t cfg = (uint8_t)(w_val & 0xFFu);
            if (cfg == 1u) {
                usb_activate_cdc_endpoints_locked(1u);
                ep0_send_zlp();
            } else if (cfg == 0u) {
                usb_activate_cdc_endpoints_locked(0u);
                ep0_send_zlp();
            } else {
                ep0_stall();
            }
            return;
        }
        case USB_REQ_GET_CONFIGURATION:
            s_ep0_buf[0] = s_configured ? 1u : 0u;
            ep0_start_in(s_ep0_buf, 1u, w_len);
            return;
        case USB_REQ_GET_STATUS:
            s_ep0_buf[0] = 0u;
            s_ep0_buf[1] = 0u;
            if (req_rcpt == 0u) {
                s_ep0_buf[0] = 0x01u; /* Self-powered */
            } else if (req_rcpt == 2u) {
                if (w_idx == 0x81u && s_ep1_in_halted)       { s_ep0_buf[0] = 1u; }
                else if (w_idx == 0x01u && s_ep1_out_halted) { s_ep0_buf[0] = 1u; }
                else if (w_idx == 0x82u && s_ep2_in_halted)  { s_ep0_buf[0] = 1u; }
            }
            ep0_start_in(s_ep0_buf, 2u, w_len);
            return;
        case USB_REQ_CLEAR_FEATURE:
            if (req_rcpt == 2u && w_val == 0u) {
                if (w_idx == 0x81u) {
                    s_ep1_in_halted = 0u;
#if USB_CDC_HW_TARGET
                    USBx_INEP(1u)->DIEPCTL = (USBx_INEP(1u)->DIEPCTL & ~USB_OTG_DIEPCTL_STALL) |
                                             USB_OTG_DIEPCTL_SD0PID_SEVNFRM;
#endif
                    ep1_kick_tx_locked();
                    ep0_send_zlp();
                    return;
                }
                if (w_idx == 0x01u) {
                    s_ep1_out_halted = 0u;
#if USB_CDC_HW_TARGET
                    USBx_OUTEP(1u)->DOEPCTL = (USBx_OUTEP(1u)->DOEPCTL & ~USB_OTG_DOEPCTL_STALL) |
                                              USB_OTG_DOEPCTL_SD0PID_SEVNFRM;
#endif
                    ep1_arm_out_locked();
                    ep0_send_zlp();
                    return;
                }
                if (w_idx == 0x82u) {
                    s_ep2_in_halted = 0u;
#if USB_CDC_HW_TARGET
                    USBx_INEP(2u)->DIEPCTL = (USBx_INEP(2u)->DIEPCTL & ~USB_OTG_DIEPCTL_STALL) |
                                             USB_OTG_DIEPCTL_SD0PID_SEVNFRM;
#endif
                    ep0_send_zlp();
                    return;
                }
            }
            ep0_stall();
            return;
        case USB_REQ_SET_FEATURE:
            if (req_rcpt == 2u && w_val == 0u) {
                if (w_idx == 0x81u) {
                    s_ep1_in_halted = 1u;
#if USB_CDC_HW_TARGET
                    USBx_INEP(1u)->DIEPCTL |= USB_OTG_DIEPCTL_STALL;
#endif
                    ep0_send_zlp();
                    return;
                }
                if (w_idx == 0x01u) {
                    s_ep1_out_halted = 1u;
#if USB_CDC_HW_TARGET
                    USBx_OUTEP(1u)->DOEPCTL |= USB_OTG_DOEPCTL_STALL;
#endif
                    ep0_send_zlp();
                    return;
                }
                if (w_idx == 0x82u) {
                    s_ep2_in_halted = 1u;
#if USB_CDC_HW_TARGET
                    USBx_INEP(2u)->DIEPCTL |= USB_OTG_DIEPCTL_STALL;
#endif
                    ep0_send_zlp();
                    return;
                }
            }
            ep0_stall();
            return;
        case USB_REQ_GET_INTERFACE:
            s_ep0_buf[0] = 0u;
            ep0_start_in(s_ep0_buf, 1u, w_len);
            return;
        case USB_REQ_SET_INTERFACE:
            if (w_val == 0u) { ep0_send_zlp(); }
            else { ep0_stall(); }
            return;
        default:
            ep0_stall();
            return;
        }
    }

    if (req_type == 0x20u) {
        /* CDC ACM Class Requests */
        switch (b_req) {
        case CDC_REQ_SET_LINE_CODING:
            if (w_len == 7u && (bm_req & 0x80u) == 0u) {
                s_ep0_out_pending = CDC_REQ_SET_LINE_CODING;
                s_ep0_out_expect = 7u;
                s_ep0_out_got = 0u;
                ep0_arm_out_data(7u);
                return;
            }
            ep0_stall();
            return;
        case CDC_REQ_GET_LINE_CODING:
            if ((bm_req & 0x80u) != 0u) {
                memcpy(s_ep0_buf, s_line_coding, 7u);
                ep0_start_in(s_ep0_buf, 7u, w_len);
                return;
            }
            ep0_stall();
            return;
        case CDC_REQ_SET_CONTROL_LINE_STATE: {
            const uint8_t new_dtr = (w_val & 0x01u) ? 1u : 0u;
            const uint8_t new_rts = (w_val & 0x02u) ? 1u : 0u;
            if (s_dtr == 1u && new_dtr == 0u) {
                s_disconnect_event = 1u;
                ep1_flush_tx_locked();
            } else if (s_dtr == 0u && new_dtr == 1u) {
                /* BUG-T94-02: Purge stale TX bytes on DTR 0->1 rising edge before new host session */
                ep1_flush_tx_locked();
            }
            s_dtr = new_dtr;
            s_rts = new_rts;
            ep0_send_zlp();
            return;
        }
        case CDC_REQ_SEND_BREAK:
            ep0_send_zlp();
            return;
        default:
            ep0_stall();
            return;
        }
    }

    ep0_stall();
}

static void usb_finish_ep0_out_data_locked(void) {
    if (s_ep0_out_pending == CDC_REQ_SET_LINE_CODING) {
        s_ep0_out_pending = 0u;
        if (s_ep0_out_got >= 7u) {
            memcpy(s_line_coding, s_ep0_out_buf, 7u);
        }
        ep0_send_zlp();
    }
    ep0_arm_out_setup();
}

static void usb_push_rx_bytes_locked(const uint8_t *src, uint16_t len) {
    if (len == 0u) { return; }
    if (ring_free(s_rx_head, s_rx_tail) < len) {
        s_rx_drops += (uint32_t)len;
        return;
    }
    uint16_t h = s_rx_head;
    for (uint16_t i = 0u; i < len; i++) {
        s_rx_ring[h] = src[i];
        h = (uint16_t)((h + 1u) & USB_CDC_RING_MASK);
    }
    s_rx_head = h;
    s_rx_total += (uint32_t)len;
}

uint8_t usb_cdc_vcp_init(void) {
    uint32_t pm = usb_irq_lock();
    s_inited = 0u;
    s_configured = 0u;
    s_dtr = 0u;
    s_rts = 0u;
    s_suspended = 0u;
    s_disconnect_event = 0u;
    s_dev_addr = 0u;
    s_rx_head = s_rx_tail = 0u;
    s_tx_head = s_tx_tail = 0u;
    s_ep1_tx_busy = s_ep1_need_zlp = s_ep1_out_stalled_full = 0u;
    s_ep1_in_halted = s_ep1_out_halted = s_ep2_in_halted = 0u;
    s_rx_total = s_rx_drops = s_tx_drops = 0u;
    s_ep0_tx_ptr = NULL;
    s_ep0_tx_rem = 0u;
    s_ep0_tx_need_zlp = 0u;
    s_ep0_expect_status_out = 0u;
    s_ep0_out_pending = 0u;
    usb_irq_unlock(pm);

#if USB_CDC_HW_TARGET
    /* 1. Enable VDD33USB voltage level detector (external +3V3 on LXB723ZG-P1, USBREGEN=0).
     *    Per ST HAL HAL_PWREx_EnableUSBVoltageDetector(), NEVER abort if USB33RDY stays 0! */
    PWR->CR3 = (PWR->CR3 & ~PWR_CR3_USBREGEN) | PWR_CR3_USB33DEN;
    (void)PWR->CR3;
    for (uint32_t w = 0u; w < 20000u; w++) {
        if ((PWR->CR3 & PWR_CR3_USB33RDY) != 0u) { break; }
        __NOP();
    }

    /* 2. Enable HSI48 (independent of PLL1) & select USBSEL = 0b11 (HSI48) */
    RCC->CR |= RCC_CR_HSI48ON;
    uint32_t ok = 0u;
    for (uint32_t w = 0u; w < 200000u; w++) {
        if ((RCC->CR & RCC_CR_HSI48RDY) != 0u) { ok = 1u; break; }
        __NOP();
    }
    if (!ok) { return 0u; }

    RCC->D2CCIP2R = (RCC->D2CCIP2R & ~RCC_D2CCIP2R_USBSEL_Msk) |
                    (RCC_D2CCIP2R_USBSEL_0 | RCC_D2CCIP2R_USBSEL_1);
    (void)RCC->D2CCIP2R;

    /* 3. Enable CRS auto-trim synchronized to USB1_OTG_HS SOF (1 kHz -> 48 MHz exact) */
    RCC->APB1HENR |= RCC_APB1HENR_CRSEN;
    (void)RCC->APB1HENR;
    CRS->CFGR = (47999u << CRS_CFGR_RELOAD_Pos) |
                (34u << CRS_CFGR_FELIM_Pos) |
                CRS_CFGR_SYNCSRC_1;
    CRS->CR |= (CRS_CR_AUTOTRIMEN | CRS_CR_CEN);

    /* 4. Configure PA11 (DM) & PA12 (DP) as AF10 (OTG1_HS), leaving PA9/PA10 untouched */
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    (void)RCC->AHB4ENR;
    {
        uint32_t gm = usb_irq_lock();
        GPIOA->AFR[1] = (GPIOA->AFR[1] & ~((0xFu << 12u) | (0xFu << 16u))) |
                        ((10u << 12u) | (10u << 16u));
        GPIOA->OTYPER &= ~((1u << 11u) | (1u << 12u));
        GPIOA->PUPDR &= ~((3u << (2u * 11u)) | (3u << (2u * 12u)));
        GPIOA->OSPEEDR = (GPIOA->OSPEEDR & ~((3u << (2u * 11u)) | (3u << (2u * 12u)))) |
                         ((3u << (2u * 11u)) | (3u << (2u * 12u)));
        GPIOA->MODER = (GPIOA->MODER & ~((3u << (2u * 11u)) | (3u << (2u * 12u)))) |
                       ((2u << (2u * 11u)) | (2u << (2u * 12u)));
        usb_irq_unlock(gm);
    }

    /* 5. Enable USB1_OTG_HS clock (disable both ULPIEN & ULPILPEN) & hard-reset peripheral */
    RCC->AHB1LPENR &= ~RCC_AHB1LPENR_USB1OTGHSULPILPEN;
    (void)RCC->AHB1LPENR;
    RCC->AHB1ENR = (RCC->AHB1ENR & ~RCC_AHB1ENR_USB1OTGHSULPIEN) | RCC_AHB1ENR_USB1OTGHSEN;
    (void)RCC->AHB1ENR;
    RCC->AHB1RSTR |= RCC_AHB1RSTR_USB1OTGHSRST;
    (void)RCC->AHB1RSTR;
    RCC->AHB1RSTR &= ~RCC_AHB1RSTR_USB1OTGHSRST;
    (void)RCC->AHB1RSTR;
    __DSB();
    for (uint32_t d = 0u; d < 8000u; d++) { __NOP(); }

    /* 6. USB_CoreInit (STM32H723 Rev Z @ 550 MHz CSRST workaround):
     *    Select Internal FS PHY (PHYSEL=1) + power up transceiver (PWRDWN=1) and wait >= 2 ms
     *    so the 48 MHz FS PHY clock locks BEFORE issuing GRSTCTL.CSRST! */
    USBx->GAHBCFG &= ~USB_OTG_GAHBCFG_GINT;
    USBx->GUSBCFG |= USB_OTG_GUSBCFG_PHYSEL;
    USBx->GCCFG = (USBx->GCCFG & ~(USB_OTG_GCCFG_BCDEN | USB_OTG_GCCFG_DCDEN |
                                   USB_OTG_GCCFG_PDEN  | USB_OTG_GCCFG_SDEN  |
                                   USB_OTG_GCCFG_VBDEN)) | USB_OTG_GCCFG_PWRDWN;
    __DSB();
    {
        const uint32_t t0 = HAL_GetTick();
        for (uint32_t guard = 0u; guard < 2000000u; guard++) {
            if ((uint32_t)(HAL_GetTick() - t0) >= 3u) { break; }
            if ((guard & 0xFFFFu) == 0u) { IWDG1->KR = 0xAAAAu; }
        }
    }
    for (uint32_t w = 0u; w < 400000u && !(USBx->GRSTCTL & USB_OTG_GRSTCTL_AHBIDL); w++) { __NOP(); }
    USBx->GRSTCTL |= USB_OTG_GRSTCTL_CSRST;
    __DSB();
    for (uint32_t w = 0u; w < 400000u && (USBx->GRSTCTL & USB_OTG_GRSTCTL_CSRST); w++) { __DSB(); __NOP(); }
    for (uint32_t w = 0u; w < 400000u && !(USBx->GRSTCTL & USB_OTG_GRSTCTL_AHBIDL); w++) { __NOP(); }
    for (uint32_t d = 0u; d < 8000u; d++) { __NOP(); }
    /* Re-assert PHYSEL + PWRDWN after CSRST so Internal FS PHY stays selected and powered */
    USBx->GUSBCFG |= USB_OTG_GUSBCFG_PHYSEL;
    USBx->GCCFG = (USBx->GCCFG & ~(USB_OTG_GCCFG_BCDEN | USB_OTG_GCCFG_DCDEN |
                                   USB_OTG_GCCFG_PDEN  | USB_OTG_GCCFG_SDEN  |
                                   USB_OTG_GCCFG_VBDEN)) | USB_OTG_GCCFG_PWRDWN;
    __DSB();

    /* 7. USB_SetCurrentMode: Force Device Mode & wait >= 26 ms AND CMOD==0 (max 50 ms) */
    USBx->GUSBCFG = (USBx->GUSBCFG & ~(USB_OTG_GUSBCFG_FHMOD | USB_OTG_GUSBCFG_FDMOD)) |
                    USB_OTG_GUSBCFG_FDMOD;
    {
        const uint32_t t0 = HAL_GetTick();
        for (uint32_t guard = 0u; guard < 10000000u; guard++) {
            const uint32_t elapsed = (uint32_t)(HAL_GetTick() - t0);
            if (elapsed >= 26u && (USBx->GINTSTS & USB_OTG_GINTSTS_CMOD) == 0u) { break; }
            if (elapsed >= 50u) { break; }
            if ((guard & 0xFFFFu) == 0u) { IWDG1->KR = 0xAAAAu; }
        }
    }

    /* 8. USB_DevInit: zero DIEPTXF[0..14], SDIS, B-session override, PCGCCTL=0, DSPD=FS, TRDT=6, 4 KB FIFO */
    for (uint32_t i = 0u; i < 15u; i++) {
        USBx->DIEPTXF[i] = 0u;
    }
    USBx_DEVICE->DCTL |= USB_OTG_DCTL_SDIS;
    USBx->GCCFG &= ~USB_OTG_GCCFG_VBDEN;
    USBx->GOTGCTL |= (USB_OTG_GOTGCTL_BVALOEN | USB_OTG_GOTGCTL_BVALOVAL);
    USBx_PCGCCTL = 0u;
    USBx_DEVICE->DCFG = (USBx_DEVICE->DCFG & ~(USB_OTG_DCFG_DSPD_Msk | USB_OTG_DCFG_DAD_Msk |
                                               USB_OTG_DCFG_PFIVL_Msk)) |
                        (USB_OTG_DCFG_DSPD_0 | USB_OTG_DCFG_DSPD_1);
    USBx->GUSBCFG = (USBx->GUSBCFG & ~USB_OTG_GUSBCFG_TRDT_Msk) | (6u << USB_OTG_GUSBCFG_TRDT_Pos);

    /* Packet RAM allocation: RX=256w + TX0=64w + TX1=256w + TX2=32w = 608w <= 1024w (4 KB) */
    USBx->GRXFSIZ = 256u;
    USBx->DIEPTXF0_HNPTXFSIZ = (64u << USB_OTG_TX0FD_Pos) | 256u;
    USBx->DIEPTXF[0] = (USB_TX1_FIFO_WORDS << USB_OTG_DIEPTXF_INEPTXFD_Pos) | 320u;
    USBx->DIEPTXF[1] = (32u << USB_OTG_DIEPTXF_INEPTXFD_Pos) | 576u;

    usb_flush_tx_fifo_hw(0x10u);
    usb_flush_rx_fifo_hw();

    USBx_DEVICE->DIEPMSK = 0u;
    USBx_DEVICE->DOEPMSK = 0u;
    USBx_DEVICE->DAINTMSK = 0u;
    USBx_DEVICE->DIEPEMPMSK = 0u;
    for (uint8_t ep = 0u; ep < 4u; ep++) {
        if ((USBx_INEP(ep)->DIEPCTL & USB_OTG_DIEPCTL_EPENA) != 0u) {
            USBx_INEP(ep)->DIEPCTL = (ep == 0u) ? USB_OTG_DIEPCTL_SNAK : (USB_OTG_DIEPCTL_EPDIS | USB_OTG_DIEPCTL_SNAK);
        } else {
            USBx_INEP(ep)->DIEPCTL = 0u;
        }
        USBx_INEP(ep)->DIEPTSIZ = 0u;
        USBx_INEP(ep)->DIEPINT = 0xFB7Fu;

        if ((USBx_OUTEP(ep)->DOEPCTL & USB_OTG_DOEPCTL_EPENA) != 0u) {
            USBx_OUTEP(ep)->DOEPCTL = (ep == 0u) ? USB_OTG_DOEPCTL_SNAK : (USB_OTG_DOEPCTL_EPDIS | USB_OTG_DOEPCTL_SNAK);
        } else {
            USBx_OUTEP(ep)->DOEPCTL = 0u;
        }
        USBx_OUTEP(ep)->DOEPTSIZ = 0u;
        USBx_OUTEP(ep)->DOEPINT = 0xFB7Fu;
    }
    USBx->GOTGINT = 0xFFFFFFFFu;
    USBx->GINTSTS = 0xBFFFFFFFu;
    USBx->GINTMSK = USB_OTG_GINTMSK_USBRST |
                    USB_OTG_GINTMSK_ENUMDNEM |
                    USB_OTG_GINTMSK_USBSUSPM |
                    USB_OTG_GINTMSK_WUIM |
                    USB_OTG_GINTMSK_RXFLVLM |
                    USB_OTG_GINTMSK_IEPINT |
                    USB_OTG_GINTMSK_OEPINT;

    /* Brief 5 ms clean disconnect before attaching D+ pull-up */
    {
        const uint32_t t0 = HAL_GetTick();
        for (uint32_t guard = 0u; guard < 2000000u; guard++) {
            if ((uint32_t)(HAL_GetTick() - t0) >= 5u) { break; }
            if ((guard & 0xFFFFu) == 0u) { IWDG1->KR = 0xAAAAu; }
        }
    }

    /* 9. USB_DevConnect: unmask GINT, enable NVIC prio 5, clear STOPCLK/GATECLK & SDIS */
    s_inited = 1u;
    USBx->GAHBCFG |= USB_OTG_GAHBCFG_GINT;
    NVIC_SetPriority(OTG_HS_IRQn, 5u); /* Strictly below EXTI0=0, DMA1=1, SysTick=2, TIM6=3, USART1/DMA2=4 */
    NVIC_ClearPendingIRQ(OTG_HS_IRQn);
    NVIC_EnableIRQ(OTG_HS_IRQn);
    USBx_PCGCCTL &= ~(USB_OTG_PCGCCTL_STOPCLK | USB_OTG_PCGCCTL_GATECLK);
    USBx_DEVICE->DCTL &= ~USB_OTG_DCTL_SDIS;
    __DSB();
#else
    s_inited = 1u;
#endif
    return 1u;
}

void usb_cdc_vcp_irq_handler(void) {
#if USB_CDC_HW_TARGET
    if (!s_inited) { return; }
    const uint32_t gintsts = USBx->GINTSTS & USBx->GINTMSK;
    if (gintsts == 0u) { return; }

    /* 1. USB Bus Reset */
    if (gintsts & USB_OTG_GINTSTS_USBRST) {
        USBx->GINTSTS = USB_OTG_GINTSTS_USBRST;
        usb_handle_bus_reset_locked();
    }

    /* 2. Enumeration Speed Done */
    if (gintsts & USB_OTG_GINTSTS_ENUMDNE) {
        USBx->GINTSTS = USB_OTG_GINTSTS_ENUMDNE;
        (void)USBx_DEVICE->DSTS;
        USBx_INEP(0u)->DIEPCTL &= ~USB_OTG_DIEPCTL_MPSIZ_Msk; /* 0b00 = 64 B MPS on EP0 */
        USBx_DEVICE->DCTL |= (USB_OTG_DCTL_CGINAK | USB_OTG_DCTL_CGONAK);
        USBx->GUSBCFG = (USBx->GUSBCFG & ~USB_OTG_GUSBCFG_TRDT_Msk) | (6u << USB_OTG_GUSBCFG_TRDT_Pos);
        ep0_arm_out_setup();
    }

    /* 3. USB Suspend (cable unplug or host suspend) */
    if (gintsts & USB_OTG_GINTSTS_USBSUSP) {
        USBx->GINTSTS = USB_OTG_GINTSTS_USBSUSP;
        s_suspended = 1u;
        if (s_configured || s_dtr) {
            s_disconnect_event = 1u;
            ep1_flush_tx_locked();
        }
    }

    /* 4. USB Wakeup */
    if (gintsts & USB_OTG_GINTSTS_WKUINT) {
        USBx->GINTSTS = USB_OTG_GINTSTS_WKUINT;
        s_suspended = 0u;
    }

    /* 5. RX FIFO Non-Empty (mask RXFLVLM while popping GRXSTSP per ST HAL HAL_PCD_IRQHandler) */
    if (gintsts & USB_OTG_GINTSTS_RXFLVL) {
        USBx->GINTMSK &= ~USB_OTG_GINTMSK_RXFLVLM;
        for (uint32_t iter = 0u; iter < 32u && (USBx->GINTSTS & USB_OTG_GINTSTS_RXFLVL); iter++) {
            const uint32_t grx = USBx->GRXSTSP;
            const uint8_t ep = (uint8_t)(grx & USB_OTG_GRXSTSP_EPNUM_Msk);
            const uint16_t bcnt = (uint16_t)((grx & USB_OTG_GRXSTSP_BCNT_Msk) >> USB_OTG_GRXSTSP_BCNT_Pos);
            const uint8_t pktsts = (uint8_t)((grx & USB_OTG_GRXSTSP_PKTSTS_Msk) >> USB_OTG_GRXSTSP_PKTSTS_Pos);

            if (pktsts == 6u && ep == 0u && bcnt == 8u) {
                /* SETUP packet received */
                const uint32_t w0 = USBx_DFIFO(0u);
                const uint32_t w1 = USBx_DFIFO(0u);
                s_setup_buf[0] = (uint8_t)(w0);
                s_setup_buf[1] = (uint8_t)(w0 >> 8u);
                s_setup_buf[2] = (uint8_t)(w0 >> 16u);
                s_setup_buf[3] = (uint8_t)(w0 >> 24u);
                s_setup_buf[4] = (uint8_t)(w1);
                s_setup_buf[5] = (uint8_t)(w1 >> 8u);
                s_setup_buf[6] = (uint8_t)(w1 >> 16u);
                s_setup_buf[7] = (uint8_t)(w1 >> 24u);
            } else if (pktsts == 2u) {
                /* OUT Data packet received */
                if (ep == 0u) {
                    const uint16_t words = (uint16_t)((bcnt + 3u) >> 2u);
                    uint16_t rem = bcnt;
                    for (uint16_t w = 0u; w < words; w++) {
                        const uint32_t v = USBx_DFIFO(0u);
                        for (uint16_t b = 0u; b < 4u && rem > 0u; b++, rem--) {
                            if (s_ep0_out_got < (uint16_t)sizeof(s_ep0_out_buf)) {
                                s_ep0_out_buf[s_ep0_out_got++] = (uint8_t)(v >> (b << 3u));
                            }
                        }
                    }
                } else if (ep == 1u) {
                    uint8_t pkt[USB_CDC_EP1_MPS];
                    const uint16_t words = (uint16_t)((bcnt + 3u) >> 2u);
                    uint16_t got = 0u;
                    uint16_t rem = bcnt;
                    for (uint16_t w = 0u; w < words; w++) {
                        /* DWC2 shared RxFIFO is always popped via DFIFO(0) per ST HAL / RM0468 */
                        const uint32_t v = USBx_DFIFO(0u);
                        for (uint16_t b = 0u; b < 4u && rem > 0u; b++, rem--) {
                            if (got < USB_CDC_EP1_MPS) {
                                pkt[got++] = (uint8_t)(v >> (b << 3u));
                            }
                        }
                    }
                    usb_push_rx_bytes_locked(pkt, got);
                } else if (bcnt > 0u) {
                    usb_drain_rx_fifo_hw(bcnt);
                }
            } else if (bcnt > 0u) {
                usb_drain_rx_fifo_hw(bcnt);
            }
        }
        USBx->GINTMSK |= USB_OTG_GINTMSK_RXFLVLM;
    }

    /* 6. OUT Endpoint Interrupts */
    if (gintsts & USB_OTG_GINTSTS_OEPINT) {
        const uint32_t daint_out = (USBx_DEVICE->DAINT & USBx_DEVICE->DAINTMSK) >> 16u;
        if (daint_out & (1u << 0u)) {
            const uint32_t doepint = USBx_OUTEP(0u)->DOEPINT;
            USBx_OUTEP(0u)->DOEPINT = doepint;
            if (doepint & USB_OTG_DOEPINT_STUP) {
                usb_handle_setup_locked(s_setup_buf);
            } else if (doepint & USB_OTG_DOEPINT_XFRC) {
                if (s_ep0_out_pending != 0u) {
                    usb_finish_ep0_out_data_locked();
                } else {
                    ep0_arm_out_setup();
                }
            }
        }
        if (daint_out & (1u << 1u)) {
            const uint32_t doepint = USBx_OUTEP(1u)->DOEPINT;
            USBx_OUTEP(1u)->DOEPINT = doepint;
            if (doepint & USB_OTG_DOEPINT_XFRC) {
                ep1_arm_out_locked();
            }
        }
    }

    /* 7. IN Endpoint Interrupts */
    if (gintsts & USB_OTG_GINTSTS_IEPINT) {
        const uint32_t daint_in = (USBx_DEVICE->DAINT & USBx_DEVICE->DAINTMSK) & 0xFFFFu;
        if (daint_in & (1u << 0u)) {
            const uint32_t diepint = USBx_INEP(0u)->DIEPINT;
            USBx_INEP(0u)->DIEPINT = diepint;
            if (diepint & USB_OTG_DIEPINT_XFRC) {
                if (s_ep0_tx_rem > 0u) {
                    ep0_send_next_chunk();
                } else if (s_ep0_tx_need_zlp) {
                    s_ep0_tx_need_zlp = 0u;
                    ep0_send_next_chunk();
                } else if (s_ep0_expect_status_out) {
                    s_ep0_expect_status_out = 0u;
                    ep0_arm_out_data(0u);
                } else {
                    ep0_arm_out_setup();
                }
            }
        }
        if (daint_in & (1u << 1u)) {
            const uint32_t diepint = USBx_INEP(1u)->DIEPINT;
            USBx_INEP(1u)->DIEPINT = diepint;
            if (diepint & USB_OTG_DIEPINT_XFRC) {
                s_ep1_tx_busy = 0u;
                ep1_kick_tx_locked();
            }
        }
        if (daint_in & (1u << 2u)) {
            USBx_INEP(2u)->DIEPINT = USBx_INEP(2u)->DIEPINT;
        }
    }
#endif
}

size_t usb_cdc_vcp_read(uint8_t *dst, size_t max_len) {
    if (dst == NULL || max_len == 0u) { return 0u; }
    uint32_t pm = usb_irq_lock();
    const uint16_t avail = ring_used(s_rx_head, s_rx_tail);
    const size_t n = (avail < max_len) ? (size_t)avail : max_len;
    uint16_t t = s_rx_tail;
    for (size_t i = 0u; i < n; i++) {
        dst[i] = s_rx_ring[t];
        t = (uint16_t)((t + 1u) & USB_CDC_RING_MASK);
    }
    s_rx_tail = t;
    if (s_ep1_out_stalled_full && ring_free(s_rx_head, s_rx_tail) >= USB_CDC_EP1_MPS) {
        ep1_arm_out_locked();
    }
    usb_irq_unlock(pm);
    return n;
}

size_t usb_cdc_vcp_write(const uint8_t *src, size_t len) {
    if (src == NULL || len == 0u) { return 0u; }
    uint32_t pm = usb_irq_lock();
    if (!s_configured || s_suspended || s_ep1_in_halted || len > (size_t)USB_CDC_RING_MASK) {
        s_tx_drops++;
        usb_irq_unlock(pm);
        return 0u;
    }
    if ((size_t)ring_free(s_tx_head, s_tx_tail) < len) {
        s_tx_drops++;
        ep1_kick_tx_locked();
        usb_irq_unlock(pm);
        return 0u;
    }
    uint16_t h = s_tx_head;
    for (size_t i = 0u; i < len; i++) {
        s_tx_ring[h] = src[i];
        h = (uint16_t)((h + 1u) & USB_CDC_RING_MASK);
    }
    s_tx_head = h;
    ep1_kick_tx_locked();
    usb_irq_unlock(pm);
    return len;
}

uint16_t usb_cdc_vcp_tx_free(void) {
    uint32_t pm = usb_irq_lock();
    const uint16_t f = ring_free(s_tx_head, s_tx_tail);
    usb_irq_unlock(pm);
    return f;
}

uint16_t usb_cdc_vcp_rx_available(void) {
    uint32_t pm = usb_irq_lock();
    const uint16_t a = ring_used(s_rx_head, s_rx_tail);
    usb_irq_unlock(pm);
    return a;
}

void usb_cdc_vcp_flush_tx(void) {
    /* BUG-T94-03: O(1) lock-free fast-path exit when TX ring & EP1 IN are already idle/empty */
    if (s_tx_head == s_tx_tail && s_ep1_tx_busy == 0u && s_ep1_need_zlp == 0u) {
        return;
    }
    uint32_t pm = usb_irq_lock();
    if (s_tx_head != s_tx_tail || s_ep1_tx_busy != 0u || s_ep1_need_zlp != 0u) {
        ep1_flush_tx_locked();
    }
    usb_irq_unlock(pm);
}

uint8_t usb_cdc_vcp_is_configured(void) { return s_configured; }
uint8_t usb_cdc_vcp_is_dtr(void)        { return s_dtr; }
uint8_t usb_cdc_vcp_is_suspended(void)  { return s_suspended; }
uint8_t usb_cdc_vcp_is_ready(void)      { return (uint8_t)(s_configured != 0u && s_suspended == 0u); }

uint8_t usb_cdc_vcp_consume_disconnect_event(void) {
    uint32_t pm = usb_irq_lock();
    const uint8_t ev = s_disconnect_event;
    s_disconnect_event = 0u;
    usb_irq_unlock(pm);
    return ev;
}

uint32_t usb_cdc_vcp_get_rx_total(void) { return s_rx_total; }
uint32_t usb_cdc_vcp_get_tx_drops(void) { return s_tx_drops; }
uint32_t usb_cdc_vcp_get_rx_drops(void) { return s_rx_drops; }

uint32_t usb_cdc_vcp_build_diag_flags(uint8_t active_is_usb) {
    return ((uint32_t)USB_CDC_DIAG_MAGIC_BYTE << USB_CDC_DIAG_MAGIC_SHIFT) |
           (active_is_usb ? 0x01u : 0x00u) |
           (s_configured  ? 0x02u : 0x00u) |
           (s_dtr         ? 0x04u : 0x00u) |
           (s_suspended   ? 0x08u : 0x00u);
}

#if !USB_CDC_HW_TARGET
void usb_cdc_vcp_sil_reset_all(void) {
    (void)usb_cdc_vcp_init();
    s_sil_ep0_resp_len = 0u;
    s_sil_ep0_stalled = 0u;
    s_sil_in_pkt_len = 0u;
    s_sil_in_pkt_valid = 0u;
    s_sil_flush_hw_ops = 0u;
}

void usb_cdc_vcp_sil_bus_event(usb_sil_bus_event_t evt) {
    if (evt == USB_SIL_EVT_RESET) {
        usb_handle_bus_reset_locked();
    } else if (evt == USB_SIL_EVT_ENUM_DONE) {
        ep0_arm_out_setup();
    } else if (evt == USB_SIL_EVT_SUSPEND) {
        s_suspended = 1u;
        if (s_configured || s_dtr) {
            s_disconnect_event = 1u;
            ep1_flush_tx_locked();
        }
    } else if (evt == USB_SIL_EVT_WAKEUP) {
        s_suspended = 0u;
    }
}

int usb_cdc_vcp_sil_setup(const uint8_t setup8[8], const uint8_t *data_out, size_t data_out_len,
                          uint8_t *resp_buf, size_t resp_cap, uint8_t *out_stalled) {
    s_sil_ep0_resp_len = 0u;
    s_sil_ep0_stalled = 0u;
    memcpy(s_setup_buf, setup8, 8u);
    usb_handle_setup_locked(s_setup_buf);
    if (!s_sil_ep0_stalled && s_ep0_out_pending != 0u) {
        s_ep0_out_got = 0u;
        if (data_out != NULL && data_out_len > 0u) {
            const size_t cp = (data_out_len > sizeof(s_ep0_out_buf)) ? sizeof(s_ep0_out_buf) : data_out_len;
            memcpy(s_ep0_out_buf, data_out, cp);
            s_ep0_out_got = (uint16_t)cp;
        }
        usb_finish_ep0_out_data_locked();
    }
    if (out_stalled != NULL) { *out_stalled = s_sil_ep0_stalled; }
    if (s_sil_ep0_stalled) { return -1; }
    if (resp_buf != NULL && resp_cap > 0u && s_sil_ep0_resp_len > 0u) {
        const size_t cp = (s_sil_ep0_resp_len < resp_cap) ? (size_t)s_sil_ep0_resp_len : resp_cap;
        memcpy(resp_buf, s_sil_ep0_resp, cp);
    }
    return (int)s_sil_ep0_resp_len;
}

uint8_t usb_cdc_vcp_sil_rx_out_pkt(const uint8_t *pkt, size_t len) {
    if (!s_configured || s_suspended || s_ep1_out_halted || s_ep1_out_stalled_full) { return 0u; }
    if (len > USB_CDC_EP1_MPS) { len = USB_CDC_EP1_MPS; }
    usb_push_rx_bytes_locked(pkt, (uint16_t)len);
    ep1_arm_out_locked();
    return 1u;
}

uint8_t usb_cdc_vcp_sil_pop_in_pkt(uint8_t out_pkt[USB_CDC_VCP_MAX_PKT_SIZE], uint16_t *out_len) {
    if (!s_sil_in_pkt_valid) { return 0u; }
    const uint16_t n = s_sil_in_pkt_len;
    if (out_pkt != NULL && n > 0u) { memcpy(out_pkt, s_sil_in_pkt, n); }
    if (out_len != NULL) { *out_len = n; }
    s_sil_in_pkt_valid = 0u;
    s_sil_in_pkt_len = 0u;
    s_ep1_tx_busy = 0u;
    ep1_kick_tx_locked();
    return 1u;
}

uint8_t usb_cdc_vcp_sil_get_address(void) { return s_dev_addr; }

void usb_cdc_vcp_sil_get_line_coding(uint8_t out7[7]) {
    if (out7 != NULL) { memcpy(out7, s_line_coding, 7u); }
}

uint32_t usb_cdc_vcp_sil_get_flush_count(void) { return s_sil_flush_hw_ops; }
#endif
