#ifndef USB_CDC_VCP_H
#define USB_CDC_VCP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* USB-C CDC-ACM Virtual COM Port (STM32H723ZGT6 USB1_OTG_HS Internal FS PHY 12 Mbps).
 * All code resides in Flash .text (+0 B ITCM); all rings reside in RAM_D1 (.bss).
 * Slave/FIFO mode avoids USB DMA D-Cache coherency hazards and keeps PA9 (USART1_TX)
 * 100% isolated by disabling VBUS sensing (VBDEN=0, BVALOEN=1, BVALOVAL=1). */

#define USB_CDC_VCP_RING_SIZE        4096u
#define USB_CDC_VCP_MAX_PKT_SIZE     64u
#define USB_CDC_DIAG_MAGIC_SHIFT     8u
#define USB_CDC_DIAG_MAGIC_BYTE      0x55u

/* Initialize USB33 supply, HSI48 + CRS (USB1 SOF), PA11/PA12 AF10, USB1_OTG_HS FS core,
 * and OTG_HS_IRQn (NVIC priority 5). Returns 1 on success, 0 on power/clock timeout
 * (never hangs boot so USART1 always stays operational). */
uint8_t usb_cdc_vcp_init(void);

/* OTG_HS_IRQHandler entry point (Flash .text, NVIC priority 5). */
void usb_cdc_vcp_irq_handler(void);

/* Non-blocking RX read from 4096 B ring buffer; re-arms EP1 OUT if previously backpressured. */
size_t usb_cdc_vcp_read(uint8_t *dst, size_t max_len);

/* Non-blocking TX write into 4096 B ring buffer; returns n on success, 0 if dropped.
 * Automatically appends 0-byte ZLP after bursts ending on an exact multiple of 64 B. */
size_t usb_cdc_vcp_write(const uint8_t *src, size_t len);

/* Available space in TX ring (bytes) and pending bytes in RX ring. */
uint16_t usb_cdc_vcp_tx_free(void);
uint16_t usb_cdc_vcp_rx_available(void);

/* Immediately discard pending TX ring and flush EP1 IN FIFO (never blocks on disconnect). */
void usb_cdc_vcp_flush_tx(void);

/* Connection & health state accessors. */
uint8_t usb_cdc_vcp_is_configured(void);
uint8_t usb_cdc_vcp_is_dtr(void);
uint8_t usb_cdc_vcp_is_suspended(void);
uint8_t usb_cdc_vcp_is_ready(void);

/* Atomically consume latched disconnect/suspend/reset/DTR-fall fail-safe event (returns 1 once). */
uint8_t usb_cdc_vcp_consume_disconnect_event(void);

/* Diagnostic counters & packed metadata for DIAG 0x0A (132 B v527 payload). */
uint32_t usb_cdc_vcp_get_rx_total(void);
uint32_t usb_cdc_vcp_get_tx_drops(void);
uint32_t usb_cdc_vcp_get_rx_drops(void);
uint32_t usb_cdc_vcp_build_diag_flags(uint8_t active_is_usb);

#if defined(ROBOT_RUNTIME_TEST) || defined(ROBOT_PROTOCOL_HOST_TEST)
/* Host C99 SIL & Clang UBSan mock hooks exercising the exact same EP0/CDC/ZLP/ring state machine. */
typedef enum {
    USB_SIL_EVT_RESET = 1,
    USB_SIL_EVT_ENUM_DONE = 2,
    USB_SIL_EVT_SUSPEND = 3,
    USB_SIL_EVT_WAKEUP = 4
} usb_sil_bus_event_t;

void usb_cdc_vcp_sil_reset_all(void);
void usb_cdc_vcp_sil_bus_event(usb_sil_bus_event_t evt);
/* Feed an 8-byte SETUP packet + optional Data OUT stage; returns total Data IN bytes sent (or -1 on STALL). */
int usb_cdc_vcp_sil_setup(const uint8_t setup8[8], const uint8_t *data_out, size_t data_out_len,
                          uint8_t *resp_buf, size_t resp_cap, uint8_t *out_stalled);
/* Feed one Bulk OUT packet (0..64 B) on EP1 OUT. Returns 1 if accepted, 0 if NAKed/backpressured. */
uint8_t usb_cdc_vcp_sil_rx_out_pkt(const uint8_t *pkt, size_t len);
/* Pop the next Bulk IN packet transmitted on EP1 IN (0..64 B, including 0-byte ZLP).
 * Returns 1 if a packet was popped (*out_len set to 0..64), 0 if EP1 IN is idle. */
uint8_t usb_cdc_vcp_sil_pop_in_pkt(uint8_t out_pkt[USB_CDC_VCP_MAX_PKT_SIZE], uint16_t *out_len);
uint8_t usb_cdc_vcp_sil_get_address(void);
void usb_cdc_vcp_sil_get_line_coding(uint8_t out7[7]);
uint32_t usb_cdc_vcp_sil_get_flush_count(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* USB_CDC_VCP_H */
