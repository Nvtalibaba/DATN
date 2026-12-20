/**
 * @file    main.c
 * @brief   DOMINO_TEST v1.1 — 19-OUT / 19-IN Board Verification & DIAG Firmware (STM32H723ZGT6)
 *
 * Designed for testing freshly soldered robot6dof_shield boards with 5V supply + multimeter:
 *  - Exact LXB723ZG-P1 SystemClock_Config (25 MHz HSE -> 550 MHz PLL1, HSI 64->544 MHz fallback)
 *  - NEVER touches PA13 / PA14 (SWDIO / SWCLK)
 *  - Cleanly switches PB4 (NJTRST), PA15 (JTDI), PB3 (JTDO) to GPIO without affecting SWD
 *  - 19 OUTPUT Push-Pull pins (boot = 0 safe), 19 INPUT GPIO_NOPULL default (honest solder check)
 *  - USART1 (PA9 TX / PA10 RX) @ 115200 bps 8N1, 512B RX / 4096B TX IRQ ring + ICR recovery
 *  - Consistent OK <CMD> acknowledgements + <100 ms hardware self-diagnostic command (DIAG)
 *  - 1 ms input polling with 3 ms debounce + edge toggle counters
 *  - 20 Hz (50 ms) automatic STATE telemetry + immediate STATE after every command
 */
#include "main.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* -------------------------------------------------------------------------- */
/* Pin Definitions (19 OUTPUTs, 19 INPUTs — PA13/PA14 SWD strictly untouched) */
/* -------------------------------------------------------------------------- */
typedef struct {
    GPIO_TypeDef *port;
    uint8_t       pin_num;
} gpio_pin_t;

/* [0..5 STEP1..6], [6..11 DIR1..6], [12..17 ENA1..6], [18 BRAKE] */
static const gpio_pin_t k_out_pins[DOMINO_OUT_COUNT] = {
    { GPIOE,  9U }, /*  0: STEP1  PE9  */
    { GPIOB,  4U }, /*  1: STEP2  PB4  (NJTRST -> GPIO) */
    { GPIOD, 12U }, /*  2: STEP3  PD12 */
    { GPIOA,  0U }, /*  3: STEP4  PA0  */
    { GPIOC,  6U }, /*  4: STEP5  PC6  */
    { GPIOE,  5U }, /*  5: STEP6  PE5  */
    { GPIOD,  0U }, /*  6: DIR1   PD0  */
    { GPIOD,  1U }, /*  7: DIR2   PD1  */
    { GPIOD,  3U }, /*  8: DIR3   PD3  */
    { GPIOD,  4U }, /*  9: DIR4   PD4  */
    { GPIOD,  5U }, /* 10: DIR5   PD5  */
    { GPIOD,  6U }, /* 11: DIR6   PD6  */
    { GPIOE,  2U }, /* 12: ENA1   PE2  */
    { GPIOE,  6U }, /* 13: ENA2   PE6  */
    { GPIOE,  7U }, /* 14: ENA3   PE7  */
    { GPIOE,  8U }, /* 15: ENA4   PE8  */
    { GPIOE, 10U }, /* 16: ENA5   PE10 */
    { GPIOE, 12U }, /* 17: ENA6   PE12 */
    { GPIOB, 14U }  /* 18: BRAKE  PB14 */
};

/* [0..5 ALM1..6], [6..17 ENC1A..6B], [18 ESTOP] */
static const gpio_pin_t k_in_pins[DOMINO_IN_COUNT] = {
    { GPIOF,  2U }, /*  0: ALM1   PF2  */
    { GPIOF,  3U }, /*  1: ALM2   PF3  */
    { GPIOF,  4U }, /*  2: ALM3   PF4  */
    { GPIOF,  5U }, /*  3: ALM4   PF5  */
    { GPIOE, 13U }, /*  4: ALM5   PE13 */
    { GPIOE, 14U }, /*  5: ALM6   PE14 */
    { GPIOA,  8U }, /*  6: ENC1A  PA8  */
    { GPIOE, 11U }, /*  7: ENC1B  PE11 */
    { GPIOA, 15U }, /*  8: ENC2A  PA15 (JTDI -> GPIO) */
    { GPIOB,  3U }, /*  9: ENC2B  PB3  (JTDO -> GPIO) */
    { GPIOA,  6U }, /* 10: ENC3A  PA6  */
    { GPIOA,  7U }, /* 11: ENC3B  PA7  */
    { GPIOB,  6U }, /* 12: ENC4A  PB6  */
    { GPIOB,  7U }, /* 13: ENC4B  PB7  */
    { GPIOF,  0U }, /* 14: ENC5A  PF0  */
    { GPIOF,  1U }, /* 15: ENC5B  PF1  */
    { GPIOF, 11U }, /* 16: ENC6A  PF11 */
    { GPIOF, 12U }, /* 17: ENC6B  PF12 */
    { GPIOC,  0U }  /* 18: ESTOP  PC0  */
};

/* -------------------------------------------------------------------------- */
/* USART1 Interrupt Ring Buffers (512B RX, 2048B TX)                          */
/* -------------------------------------------------------------------------- */
#define UART_RX_RING_SIZE       (512U)
#define UART_RX_RING_MASK       (UART_RX_RING_SIZE - 1U)
#define UART_TX_RING_SIZE       (4096U)
#define UART_TX_RING_MASK       (UART_TX_RING_SIZE - 1U)
#define CMD_LINE_MAX            (128U)
#define DEBOUNCE_TICKS_MS       (3U)
#define STATE_PERIOD_MS         (50U)
#define PERIOD_MIN_MS           (20UL)
#define PERIOD_MAX_MS           (60000UL)
#define DIAG_MAX_PAIRS_PRINT    (32UL)

static uint8_t           g_rx_ring[UART_RX_RING_SIZE];
static volatile uint16_t g_rx_head = 0U;
static volatile uint16_t g_rx_tail = 0U;

static uint8_t           g_tx_ring[UART_TX_RING_SIZE];
static volatile uint16_t g_tx_head = 0U;
static volatile uint16_t g_tx_tail = 0U;

/* -------------------------------------------------------------------------- */
/* Application State                                                          */
/* -------------------------------------------------------------------------- */
typedef enum {
    MODE_STOP = 0,
    MODE_MANUAL,
    MODE_ISO,
    MODE_BLINK,
    MODE_BLINKALL,
    MODE_WALK
} domino_mode_t;

static domino_mode_t g_mode             = MODE_STOP;
static uint32_t      g_out_mask         = 0UL;
static uint32_t      g_in_mask          = 0UL;
static int32_t       g_active_idx       = -1;
static uint32_t      g_pattern_step_ms  = 500UL;
static uint32_t      g_pattern_last_ms  = 0UL;
static uint8_t       g_blink_high       = 0U;

static uint8_t       g_in_db_cnt[DOMINO_IN_COUNT];
static uint32_t      g_in_edge_cnt[DOMINO_IN_COUNT];

static char          g_cmd_buf[CMD_LINE_MAX];
static uint16_t      g_cmd_len          = 0U;

/* -------------------------------------------------------------------------- */
/* Error Handler                                                              */
/* -------------------------------------------------------------------------- */
void Error_Handler(void) {
    __disable_irq();
    while (1) {
    }
}

/* -------------------------------------------------------------------------- */
/* System Clock Configuration (Exact LXB723ZG-P1 from ko_encoder main.c)      */
/* -------------------------------------------------------------------------- */
static void SystemClock_Config(void) {
    /* Reload IWDG1 across warm NRST / SYSRESETREQ resets if already active */
    IWDG1->KR = 0xAAAAUL;

    /* Cleanly switch off any PLL/HSE left running by ROM bootloader soft-jump */
    RCC->CR |= RCC_CR_HSION;
    for (uint32_t w = 0UL; (w < 100000UL) && ((RCC->CR & RCC_CR_HSIRDY) == 0UL); ++w) {
        __NOP();
    }
    RCC->CFGR = 0UL;
    for (uint32_t w = 0UL; (w < 100000UL) && ((RCC->CFGR & RCC_CFGR_SWS) != 0UL); ++w) {
        __NOP();
    }
    RCC->CR &= ~(RCC_CR_PLL1ON | RCC_CR_PLL2ON | RCC_CR_PLL3ON |
                 RCC_CR_HSEON | RCC_CR_HSEBYP | RCC_CR_CSSHSEON);
    for (uint32_t w = 0UL;
         (w < 100000UL) && ((RCC->CR & (RCC_CR_PLL1RDY | RCC_CR_PLL2RDY | RCC_CR_PLL3RDY)) != 0UL);
         ++w) {
        __NOP();
    }
    RCC->CIER = 0UL;

    (void)HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
    for (uint32_t w = 0UL; (w < 200000UL) && (!__HAL_PWR_GET_FLAG(PWR_FLAG_ACTVOSRDY)); ++w) {
        __NOP();
    }
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
    for (uint32_t w = 0UL; (w < 200000UL) && (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)); ++w) {
        __NOP();
    }
    IWDG1->KR = 0xAAAAUL;

    RCC_OscInitTypeDef osc = { 0 };
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState       = RCC_HSE_ON;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM       = 5UL;
    osc.PLL.PLLN       = 110UL;
    osc.PLL.PLLP       = 1UL;
    osc.PLL.PLLQ       = 4UL;
    osc.PLL.PLLR       = 2UL;
    osc.PLL.PLLRGE     = RCC_PLL1VCIRANGE_2;
    osc.PLL.PLLVCOSEL  = RCC_PLL1VCOWIDE;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        IWDG1->KR = 0xAAAAUL;
        /* Resilient fallback: 64 MHz HSI -> 544 MHz PLL1 so UART always boots */
        RCC_OscInitTypeDef hsi = { 0 };
        hsi.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
        hsi.HSIState            = RCC_HSI_DIV1;
        hsi.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
        hsi.PLL.PLLState        = RCC_PLL_ON;
        hsi.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
        hsi.PLL.PLLM            = 4UL;
        hsi.PLL.PLLN            = 34UL;
        hsi.PLL.PLLP            = 1UL;
        hsi.PLL.PLLQ            = 4UL;
        hsi.PLL.PLLR            = 2UL;
        hsi.PLL.PLLRGE          = RCC_PLL1VCIRANGE_3;
        hsi.PLL.PLLVCOSEL       = RCC_PLL1VCOWIDE;
        (void)HAL_RCC_OscConfig(&hsi);
    }
    IWDG1->KR = 0xAAAAUL;

    RCC_ClkInitTypeDef clk = { 0 };
    clk.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                         RCC_CLOCKTYPE_D1PCLK1 | RCC_CLOCKTYPE_PCLK1 |
                         RCC_CLOCKTYPE_PCLK2 | RCC_CLOCKTYPE_D3PCLK1;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.SYSCLKDivider  = RCC_SYSCLK_DIV1;
    clk.AHBCLKDivider  = RCC_HCLK_DIV2;
    clk.APB3CLKDivider = RCC_APB3_DIV2;
    clk.APB1CLKDivider = RCC_APB1_DIV2;
    clk.APB2CLKDivider = RCC_APB2_DIV2;
    clk.APB4CLKDivider = RCC_APB4_DIV2;
    (void)HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_3);
    IWDG1->KR = 0xAAAAUL;
}

/* -------------------------------------------------------------------------- */
/* GPIO Helpers (PA13 / PA14 SWD strictly guarded!)                           */
/* -------------------------------------------------------------------------- */
static void gpio_config_pin_raw(GPIO_TypeDef *port, uint8_t pin,
                                uint32_t mode, uint32_t pull,
                                uint32_t speed, uint32_t af) {
    /* Hard guard: NEVER alter PA13 (SWDIO) or PA14 (SWCLK) */
    if ((port == GPIOA) && ((pin == 13U) || (pin == 14U))) {
        return;
    }
    const uint32_t sh2 = (uint32_t)pin * 2UL;
    if (mode == 2UL) {
        const uint32_t afr_idx = (uint32_t)(pin >> 3U);
        const uint32_t sh4     = (uint32_t)(pin & 7U) * 4UL;
        port->AFR[afr_idx] = (port->AFR[afr_idx] & ~(0xFUL << sh4)) | ((af & 0xFUL) << sh4);
    }
    port->OTYPER  &= ~(1UL << pin); /* Push-Pull */
    port->OSPEEDR  = (port->OSPEEDR & ~(3UL << sh2)) | ((speed & 3UL) << sh2);
    port->PUPDR    = (port->PUPDR   & ~(3UL << sh2)) | ((pull  & 3UL) << sh2);
    port->MODER    = (port->MODER   & ~(3UL << sh2)) | ((mode  & 3UL) << sh2);
}

static void domino_apply_outputs(uint32_t mask) {
    g_out_mask = mask & DOMINO_MASK_ALL;
    for (uint32_t i = 0UL; i < DOMINO_OUT_COUNT; ++i) {
        const uint32_t bit = 1UL << k_out_pins[i].pin_num;
        if ((g_out_mask & (1UL << i)) != 0UL) {
            k_out_pins[i].port->BSRR = bit;
        } else {
            k_out_pins[i].port->BSRR = bit << 16U;
        }
    }
}

static uint32_t domino_read_raw_inputs(void) {
    uint32_t raw = 0UL;
    for (uint32_t i = 0UL; i < DOMINO_IN_COUNT; ++i) {
        if ((k_in_pins[i].port->IDR & (1UL << k_in_pins[i].pin_num)) != 0UL) {
            raw |= (1UL << i);
        }
    }
    return raw;
}

static uint32_t domino_read_raw_outputs(void) {
    uint32_t raw = 0UL;
    for (uint32_t i = 0UL; i < DOMINO_OUT_COUNT; ++i) {
        if ((k_out_pins[i].port->IDR & (1UL << k_out_pins[i].pin_num)) != 0UL) {
            raw |= (1UL << i);
        }
    }
    return raw;
}

static void domino_set_input_pupd(uint32_t pull_mode) {
    for (uint32_t i = 0UL; i < DOMINO_IN_COUNT; ++i) {
        gpio_config_pin_raw(k_in_pins[i].port, k_in_pins[i].pin_num,
                            0UL /* INPUT */, pull_mode, 1UL /* MEDIUM */, 0UL);
    }
}

static void domino_set_all_outputs_input(uint32_t pull_mode) {
    for (uint32_t i = 0UL; i < DOMINO_OUT_COUNT; ++i) {
        gpio_config_pin_raw(k_out_pins[i].port, k_out_pins[i].pin_num,
                            0UL /* INPUT */, pull_mode, 1UL /* MEDIUM */, 0UL);
    }
}

static void domino_restore_all_outputs_low(void) {
    for (uint32_t i = 0UL; i < DOMINO_OUT_COUNT; ++i) {
        k_out_pins[i].port->BSRR = (1UL << (k_out_pins[i].pin_num + 16U));
        gpio_config_pin_raw(k_out_pins[i].port, k_out_pins[i].pin_num,
                            1UL /* OUTPUT */, 0UL /* NOPULL */, 1UL /* MEDIUM */, 0UL);
    }
    g_out_mask = 0UL;
}

static void domino_dwt_init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    __DSB();
    DWT->CYCCNT = 0UL;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __DSB();
}

static void domino_delay_us(uint32_t us) {
    const uint32_t mhz = (SystemCoreClock >= 1000000UL) ? (SystemCoreClock / 1000000UL) : 550UL;
    const uint32_t target_cyc = us * mhz;
    const uint32_t start_cyc = DWT->CYCCNT;
    /* Verify DWT counter is running; fallback cleanly to HAL_GetTick() if halted */
    __NOP();
    __NOP();
    if (DWT->CYCCNT != start_cyc) {
        while ((uint32_t)(DWT->CYCCNT - start_cyc) < target_cyc) {
            IWDG1->KR = 0xAAAAUL;
        }
        return;
    }
    const uint32_t ms = (us + 999UL) / 1000UL;
    const uint32_t t0 = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - t0) <= ms) {
        IWDG1->KR = 0xAAAAUL;
    }
}

static void domino_gpio_init(void) {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN |
                    RCC_AHB4ENR_GPIOCEN | RCC_AHB4ENR_GPIODEN |
                    RCC_AHB4ENR_GPIOEEN | RCC_AHB4ENR_GPIOFEN;
    (void)RCC->AHB4ENR;
    __DSB();

    /* 1. Pre-drive all 19 outputs LOW before enabling OUTPUT mode (zero glitch) */
    for (uint32_t i = 0UL; i < DOMINO_OUT_COUNT; ++i) {
        k_out_pins[i].port->BSRR = (1UL << (k_out_pins[i].pin_num + 16U));
        gpio_config_pin_raw(k_out_pins[i].port, k_out_pins[i].pin_num,
                            1UL /* OUTPUT */, 0UL /* NOPULL */, 1UL /* MEDIUM */, 0UL);
    }
    g_out_mask = 0UL;

    /* 2. Configure all 19 inputs as GPIO_NOPULL (honest open/solder-fault read) */
    domino_set_input_pupd(0UL /* GPIO_NOPULL */);

    /* 3. Seed debounced input mask from live hardware state (0 false boot counts) */
    g_in_mask = domino_read_raw_inputs();
    (void)memset(g_in_db_cnt, 0, sizeof(g_in_db_cnt));
    (void)memset(g_in_edge_cnt, 0, sizeof(g_in_edge_cnt));
}

/* -------------------------------------------------------------------------- */
/* USART1 @ 115200 8N1 (PA9 TX / PA10 RX, Interrupt Ring Buffers)             */
/* -------------------------------------------------------------------------- */
static void domino_usart1_init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;
    /* Select PCLK2 as USART1 kernel clock (USART16910SEL = 0 on STM32H723) */
    RCC->D2CCIP2R &= ~RCC_D2CCIP2R_USART16910SEL;
    __DSB();

    /* PA9 = TX (AF7, NOPULL), PA10 = RX (AF7, PULLUP to prevent floating noise) */
    gpio_config_pin_raw(GPIOA,  9U, 2UL /* AF */, 0UL /* NOPULL */, 1UL /* MEDIUM */, 7UL);
    gpio_config_pin_raw(GPIOA, 10U, 2UL /* AF */, 1UL /* PULLUP */, 1UL /* MEDIUM */, 7UL);

    USART1->CR1 = 0UL;
    USART1->CR2 = 0UL;
    USART1->CR3 = 0UL;

    const uint32_t pclk2 = HAL_RCC_GetPCLK2Freq();
    USART1->BRR = (pclk2 + (DOMINO_UART_BAUD / 2UL)) / DOMINO_UART_BAUD;
    USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF |
                  USART_ICR_PECF | USART_ICR_IDLECF | USART_ICR_TCCF;
    __DSB();

    /* Enable UE, TE, RE, RXNEIE (FIFO disabled -> 1-byte direct RXNE/TXE) */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE_RXFNEIE;

    HAL_NVIC_SetPriority(USART1_IRQn, 2UL, 0UL);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

void domino_usart1_irq_handler(void) {
    const uint32_t isr = USART1->ISR;

    /* Clear framing/noise/overrun/parity errors cleanly via ICR + DSB */
    const uint32_t err_flags = isr & (USART_ISR_ORE | USART_ISR_FE |
                                      USART_ISR_NE  | USART_ISR_PE);
    if (err_flags != 0UL) {
        USART1->ICR = err_flags;
        __DSB();
    }

    /* Drain RX data register into 512B circular ring buffer */
    if ((isr & USART_ISR_RXNE_RXFNE) != 0UL) {
        const uint8_t ch   = (uint8_t)(USART1->RDR & 0xFFUL);
        const uint16_t head = g_rx_head;
        const uint16_t next = (uint16_t)((head + 1U) & UART_RX_RING_MASK);
        if (next != g_rx_tail) {
            g_rx_ring[head] = ch;
            g_rx_head = next;
        }
    }

    /* Feed TX data register from 2048B TX ring buffer */
    if (((USART1->CR1 & USART_CR1_TXEIE_TXFNFIE) != 0UL) &&
        ((isr & USART_ISR_TXE_TXFNF) != 0UL)) {
        const uint16_t tail = g_tx_tail;
        if (tail != g_tx_head) {
            USART1->TDR = g_tx_ring[tail];
            g_tx_tail = (uint16_t)((tail + 1U) & UART_TX_RING_MASK);
        } else {
            USART1->CR1 &= ~USART_CR1_TXEIE_TXFNFIE;
        }
    }
}

static bool uart_rx_pop(uint8_t *out_ch) {
    const uint16_t tail = g_rx_tail;
    if (tail == g_rx_head) {
        return false;
    }
    *out_ch = g_rx_ring[tail];
    g_rx_tail = (uint16_t)((tail + 1U) & UART_RX_RING_MASK);
    return true;
}

static void uart_tx_write(const char *data, size_t len) {
    if ((data == NULL) || (len == 0U)) {
        return;
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (size_t i = 0U; i < len; ++i) {
        const uint16_t head = g_tx_head;
        const uint16_t next = (uint16_t)((head + 1U) & UART_TX_RING_MASK);
        if (next == g_tx_tail) {
            break; /* Drop safely if host stalls reading; never block main loop */
        }
        g_tx_ring[head] = (uint8_t)data[i];
        g_tx_head = next;
    }
    USART1->CR1 |= USART_CR1_TXEIE_TXFNFIE;
    __set_PRIMASK(primask);
}

static void uart_tx_str(const char *s) {
    uart_tx_write(s, strlen(s));
}

/* -------------------------------------------------------------------------- */
/* Fast Zero-Heap ASCII Formatting & Parsing Helpers                          */
/* -------------------------------------------------------------------------- */
static char *append_str(char *p, const char *s) {
    while (*s != '\0') {
        *p++ = *s++;
    }
    return p;
}

static char *append_hex5(char *p, uint32_t val) {
    static const char k_hex[16] = "0123456789ABCDEF";
    for (int32_t shift = 16; shift >= 0; shift -= 4) {
        *p++ = k_hex[(val >> (uint32_t)shift) & 0xFUL];
    }
    return p;
}

static char *append_u32(char *p, uint32_t val) {
    char rev[12];
    uint32_t n = 0UL;
    do {
        rev[n++] = (char)('0' + (val % 10UL));
        val /= 10UL;
    } while (val != 0UL);
    while (n > 0UL) {
        *p++ = rev[--n];
    }
    return p;
}

static char *append_i32(char *p, int32_t val) {
    if (val < 0) {
        *p++ = '-';
        const uint32_t mag = (uint32_t)(-(val + 1)) + 1UL;
        return append_u32(p, mag);
    }
    return append_u32(p, (uint32_t)val);
}

static const char *mode_to_str(domino_mode_t m) {
    switch (m) {
        case MODE_STOP:     return "STOP";
        case MODE_MANUAL:   return "MANUAL";
        case MODE_ISO:      return "ISO";
        case MODE_BLINK:    return "BLINK";
        case MODE_BLINKALL: return "BLINKALL";
        case MODE_WALK:     return "WALK";
        default:            return "STOP";
    }
}

static void domino_send_state(void) {
    char line[320];
    char *p = line;

    p = append_str(p, "STATE ");
    p = append_hex5(p, g_out_mask);
    *p++ = ' ';
    p = append_hex5(p, g_in_mask);
    *p++ = ' ';
    p = append_str(p, mode_to_str(g_mode));
    *p++ = ' ';
    p = append_i32(p, g_active_idx);
    *p++ = ' ';
    p = append_u32(p, HAL_GetTick());
    *p++ = ' ';
    for (uint32_t i = 0UL; i < DOMINO_IN_COUNT; ++i) {
        if (i > 0UL) {
            *p++ = ',';
        }
        p = append_u32(p, g_in_edge_cnt[i]);
    }
    *p++ = '\n';

    uart_tx_write(line, (size_t)(p - line));
}

static char to_upper_ascii(char c) {
    if ((c >= 'a') && (c <= 'z')) {
        return (char)(c - ('a' - 'A'));
    }
    return c;
}

static bool streq_ci(const char *a, const char *b) {
    while ((*a != '\0') && (*b != '\0')) {
        if (to_upper_ascii(*a) != to_upper_ascii(*b)) {
            return false;
        }
        ++a;
        ++b;
    }
    return (*a == '\0') && (*b == '\0');
}

static bool parse_u32_dec(const char *s, uint32_t *out) {
    if ((s == NULL) || (*s == '\0')) {
        return false;
    }
    uint32_t v = 0UL;
    while (*s != '\0') {
        if ((*s < '0') || (*s > '9')) {
            return false;
        }
        const uint32_t d = (uint32_t)(*s - '0');
        if (v > ((UINT32_MAX - d) / 10UL)) {
            return false;
        }
        v = (v * 10UL) + d;
        ++s;
    }
    *out = v;
    return true;
}

static bool parse_u32_hex(const char *s, uint32_t *out) {
    if ((s == NULL) || (*s == '\0')) {
        return false;
    }
    if ((s[0] == '0') && ((s[1] == 'x') || (s[1] == 'X'))) {
        s += 2;
    }
    if (*s == '\0') {
        return false;
    }
    uint32_t v = 0UL;
    uint32_t digits = 0UL;
    while (*s != '\0') {
        uint32_t nib;
        if ((*s >= '0') && (*s <= '9')) {
            nib = (uint32_t)(*s - '0');
        } else if ((*s >= 'a') && (*s <= 'f')) {
            nib = (uint32_t)(*s - 'a') + 10UL;
        } else if ((*s >= 'A') && (*s <= 'F')) {
            nib = (uint32_t)(*s - 'A') + 10UL;
        } else {
            return false;
        }
        if (digits >= 8UL) {
            return false;
        }
        v = (v << 4U) | nib;
        ++digits;
        ++s;
    }
    *out = v;
    return true;
}

static uint32_t tokenize_line(char *line, char *tokens[], uint32_t max_tokens) {
    uint32_t count = 0UL;
    char *p = line;
    while ((*p != '\0') && (count < max_tokens)) {
        while ((*p == ' ') || (*p == '\t')) {
            ++p;
        }
        if (*p == '\0') {
            break;
        }
        tokens[count++] = p;
        while ((*p != '\0') && (*p != ' ') && (*p != '\t')) {
            ++p;
        }
        if (*p != '\0') {
            *p++ = '\0';
        }
    }
    return count;
}

/* -------------------------------------------------------------------------- */
/* 1 ms Input Polling (3 ms Debounce) & Pattern Engine                        */
/* -------------------------------------------------------------------------- */
static void domino_poll_inputs_1ms(void) {
    const uint32_t raw = domino_read_raw_inputs();
    for (uint32_t i = 0UL; i < DOMINO_IN_COUNT; ++i) {
        const uint32_t bit = 1UL << i;
        if (((raw ^ g_in_mask) & bit) != 0UL) {
            g_in_db_cnt[i]++;
            if (g_in_db_cnt[i] >= DEBOUNCE_TICKS_MS) {
                g_in_mask ^= bit;
                g_in_db_cnt[i] = 0U;
                g_in_edge_cnt[i]++;
            }
        } else {
            g_in_db_cnt[i] = 0U;
        }
    }
}

static void domino_update_pattern(uint32_t now_ms) {
    if (g_mode == MODE_BLINK) {
        if ((uint32_t)(now_ms - g_pattern_last_ms) >= g_pattern_step_ms) {
            g_pattern_last_ms = now_ms;
            g_blink_high ^= 1U;
            if ((g_blink_high != 0U) && (g_active_idx >= 0) &&
                (g_active_idx < (int32_t)DOMINO_OUT_COUNT)) {
                domino_apply_outputs(1UL << (uint32_t)g_active_idx);
            } else {
                domino_apply_outputs(0UL);
            }
        }
    } else if (g_mode == MODE_BLINKALL) {
        if ((uint32_t)(now_ms - g_pattern_last_ms) >= g_pattern_step_ms) {
            g_pattern_last_ms = now_ms;
            g_blink_high ^= 1U;
            domino_apply_outputs((g_blink_high != 0U) ? DOMINO_MASK_ALL : 0UL);
        }
    } else if (g_mode == MODE_WALK) {
        if ((uint32_t)(now_ms - g_pattern_last_ms) >= g_pattern_step_ms) {
            g_pattern_last_ms = now_ms;
            g_active_idx++;
            if ((g_active_idx < 0) || (g_active_idx >= (int32_t)DOMINO_OUT_COUNT)) {
                g_active_idx = 0;
            }
            domino_apply_outputs(1UL << (uint32_t)g_active_idx);
        }
    }
}

/* -------------------------------------------------------------------------- */
/* Hardware Self-Diagnostic Engine (DIAG — Safe 3.3V, <100 ms, PA13/PA14 Safe)*/
/* -------------------------------------------------------------------------- */
static void domino_run_diag(void) {
    /* Stop any active pattern and park all 19 outputs LOW before sampling */
    g_mode = MODE_STOP;
    g_active_idx = -1;
    g_blink_high = 0U;
    domino_restore_all_outputs_low();
    domino_set_input_pupd(0UL /* NOPULL */);
    domino_delay_us(1000UL);

    /* [A] Input 3-state scan: NOPULL -> PULLUP (3 ms) -> PULLDOWN (3 ms) -> NOPULL */
    const uint32_t in_np = domino_read_raw_inputs();

    domino_set_input_pupd(1UL /* PULLUP */);
    domino_delay_us(3000UL);
    const uint32_t in_up = domino_read_raw_inputs();

    domino_set_input_pupd(2UL /* PULLDOWN */);
    domino_delay_us(3000UL);
    const uint32_t in_dn = domino_read_raw_inputs();

    domino_set_input_pupd(0UL /* NOPULL */);
    domino_delay_us(1000UL);

    /* Emit DIAG_IN <np_hex5> <up_hex5> <dn_hex5>\n */
    {
        char line[64];
        char *p = line;
        p = append_str(p, "DIAG_IN ");
        p = append_hex5(p, in_np);
        *p++ = ' ';
        p = append_hex5(p, in_up);
        *p++ = ' ';
        p = append_hex5(p, in_dn);
        *p++ = '\n';
        uart_tx_write(line, (size_t)(p - line));
    }

    /* [B](i) Output baseline scan: INPUT_PULLDOWN (2 ms) & INPUT_NOPULL (2 ms) */
    domino_set_all_outputs_input(2UL /* PULLDOWN */);
    domino_delay_us(2000UL);
    const uint32_t base_dn = domino_read_raw_outputs();

    domino_set_all_outputs_input(0UL /* NOPULL */);
    domino_delay_us(2000UL);
    const uint32_t base_np = domino_read_raw_outputs();

    uint32_t stuck_lo = 0UL;
    uint32_t stuck_hi = 0UL;
    uint32_t o2o_mask[DOMINO_OUT_COUNT];
    uint32_t o2i_mask[DOMINO_OUT_COUNT];
    (void)memset(o2o_mask, 0, sizeof(o2o_mask));
    (void)memset(o2i_mask, 0, sizeof(o2i_mask));

    /* [B](ii) Drive each output i HIGH (1 ms) while other 18 outputs are INPUT_PULLDOWN */
    domino_set_all_outputs_input(2UL /* PULLDOWN */);
    domino_delay_us(1000UL);
    for (uint32_t i = 0UL; i < DOMINO_OUT_COUNT; ++i) {
        /* Pre-load BSRR HIGH before switching to OUTPUT_PP (zero glitch) */
        k_out_pins[i].port->BSRR = (1UL << k_out_pins[i].pin_num);
        gpio_config_pin_raw(k_out_pins[i].port, k_out_pins[i].pin_num,
                            1UL /* OUTPUT */, 0UL /* NOPULL */, 1UL /* MEDIUM */, 0UL);
        domino_delay_us(1000UL);

        const uint32_t out_idr = domino_read_raw_outputs();
        const uint32_t in_idr  = domino_read_raw_inputs();

        if (((out_idr >> i) & 1UL) == 0UL) {
            stuck_lo |= (1UL << i);
        }
        for (uint32_t j = 0UL; j < DOMINO_OUT_COUNT; ++j) {
            if (j == i) {
                continue;
            }
            if ((((base_dn >> j) & 1UL) == 0UL) && (((out_idr >> j) & 1UL) != 0UL)) {
                const uint32_t a = (i < j) ? i : j;
                const uint32_t b = (i < j) ? j : i;
                o2o_mask[a] |= (1UL << b);
            }
        }
        const uint32_t in_diff = (in_idr ^ in_np) & DOMINO_MASK_ALL;
        if (in_diff != 0UL) {
            o2i_mask[i] |= in_diff;
        }

        /* Release pin i back to INPUT_PULLDOWN */
        gpio_config_pin_raw(k_out_pins[i].port, k_out_pins[i].pin_num,
                            0UL /* INPUT */, 2UL /* PULLDOWN */, 1UL /* MEDIUM */, 0UL);
    }

    /* [B](iii) Drive each output i LOW (1 ms) while other 18 outputs are INPUT_NOPULL */
    domino_set_all_outputs_input(0UL /* NOPULL */);
    domino_delay_us(1000UL);
    for (uint32_t i = 0UL; i < DOMINO_OUT_COUNT; ++i) {
        /* Pre-load BSRR LOW before switching to OUTPUT_PP (zero glitch) */
        k_out_pins[i].port->BSRR = (1UL << (k_out_pins[i].pin_num + 16U));
        gpio_config_pin_raw(k_out_pins[i].port, k_out_pins[i].pin_num,
                            1UL /* OUTPUT */, 0UL /* NOPULL */, 1UL /* MEDIUM */, 0UL);
        domino_delay_us(1000UL);

        const uint32_t out_idr = domino_read_raw_outputs();
        const uint32_t in_idr  = domino_read_raw_inputs();

        if (((out_idr >> i) & 1UL) != 0UL) {
            stuck_hi |= (1UL << i);
        }
        for (uint32_t j = 0UL; j < DOMINO_OUT_COUNT; ++j) {
            if (j == i) {
                continue;
            }
            if ((((base_np >> j) & 1UL) != 0UL) && (((out_idr >> j) & 1UL) == 0UL)) {
                const uint32_t a = (i < j) ? i : j;
                const uint32_t b = (i < j) ? j : i;
                o2o_mask[a] |= (1UL << b);
            }
        }
        const uint32_t in_diff = (in_idr ^ in_np) & DOMINO_MASK_ALL;
        if (in_diff != 0UL) {
            o2i_mask[i] |= in_diff;
        }

        /* Release pin i back to INPUT_NOPULL */
        gpio_config_pin_raw(k_out_pins[i].port, k_out_pins[i].pin_num,
                            0UL /* INPUT */, 0UL /* NOPULL */, 1UL /* MEDIUM */, 0UL);
    }

    /* [B](iv) Restore all 19 outputs safely to OUTPUT_PP = 0 (STOP) & re-seed inputs */
    domino_restore_all_outputs_low();
    domino_set_input_pupd(0UL /* NOPULL */);
    g_in_mask = domino_read_raw_inputs();
    (void)memset(g_in_db_cnt, 0, sizeof(g_in_db_cnt));

    /* Format DIAG_OUT <stuck_lo> <stuck_hi> <base_np> <o2o_csv_or_NONE> <o2i_csv_or_NONE>\n */
    char out_line[768];
    char *p = out_line;
    p = append_str(p, "DIAG_OUT ");
    p = append_hex5(p, stuck_lo);
    *p++ = ' ';
    p = append_hex5(p, stuck_hi);
    *p++ = ' ';
    p = append_hex5(p, base_np);
    *p++ = ' ';

    uint32_t o2o_total = 0UL;
    uint32_t o2o_printed = 0UL;
    for (uint32_t a = 0UL; a < DOMINO_OUT_COUNT; ++a) {
        for (uint32_t b = a + 1UL; b < DOMINO_OUT_COUNT; ++b) {
            if (((o2o_mask[a] >> b) & 1UL) != 0UL) {
                o2o_total++;
                if (o2o_printed < DIAG_MAX_PAIRS_PRINT) {
                    if (o2o_printed > 0UL) {
                        *p++ = ',';
                    }
                    *p++ = 'O';
                    p = append_u32(p, a);
                    *p++ = '-';
                    *p++ = 'O';
                    p = append_u32(p, b);
                    o2o_printed++;
                }
            }
        }
    }
    if (o2o_total == 0UL) {
        p = append_str(p, "NONE");
    } else if (o2o_total > o2o_printed) {
        p = append_str(p, ",+");
        p = append_u32(p, o2o_total - o2o_printed);
    }

    *p++ = ' ';

    uint32_t o2i_total = 0UL;
    uint32_t o2i_printed = 0UL;
    for (uint32_t i = 0UL; i < DOMINO_OUT_COUNT; ++i) {
        for (uint32_t k = 0UL; k < DOMINO_IN_COUNT; ++k) {
            if (((o2i_mask[i] >> k) & 1UL) != 0UL) {
                o2i_total++;
                if (o2i_printed < DIAG_MAX_PAIRS_PRINT) {
                    if (o2i_printed > 0UL) {
                        *p++ = ',';
                    }
                    *p++ = 'O';
                    p = append_u32(p, i);
                    *p++ = '-';
                    *p++ = 'I';
                    p = append_u32(p, k);
                    o2i_printed++;
                }
            }
        }
    }
    if (o2i_total == 0UL) {
        p = append_str(p, "NONE");
    } else if (o2i_total > o2i_printed) {
        p = append_str(p, ",+");
        p = append_u32(p, o2i_total - o2i_printed);
    }
    *p++ = '\n';
    uart_tx_write(out_line, (size_t)(p - out_line));

    /* Verdict: FAIL on any output stuck/short; WARN on floating or all-zero inputs; else PASS */
    if ((stuck_lo != 0UL) || (stuck_hi != 0UL) || (o2o_total > 0UL) || (o2i_total > 0UL)) {
        uart_tx_str("DIAG_END FAIL\n");
    } else if ((((in_up ^ in_dn) & DOMINO_MASK_ALL) != 0UL) ||
               ((in_np == 0UL) && (in_up == 0UL) && (in_dn == 0UL))) {
        uart_tx_str("DIAG_END WARN\n");
    } else {
        uart_tx_str("DIAG_END PASS\n");
    }

    domino_send_state();
}

/* -------------------------------------------------------------------------- */
/* ASCII Command Processor                                                    */
/* -------------------------------------------------------------------------- */
static void domino_handle_command(char *line) {
    char *tok[4];
    const uint32_t ntok = tokenize_line(line, tok, 4UL);
    if (ntok == 0UL) {
        return;
    }

    const uint32_t now_ms = HAL_GetTick();

    if (streq_ci(tok[0], "PING")) {
        uart_tx_str("PONG DOMINO_TEST " DOMINO_FW_VERSION_STR " STM32H723\n");
        domino_send_state();
        return;
    }

    if (streq_ci(tok[0], "DIAG")) {
        domino_run_diag();
        return;
    }

    if (streq_ci(tok[0], "STOP")) {
        g_mode = MODE_STOP;
        g_active_idx = -1;
        g_blink_high = 0U;
        domino_apply_outputs(0UL);
        uart_tx_str("OK STOP\n");
        domino_send_state();
        return;
    }

    if (streq_ci(tok[0], "READ")) {
        domino_send_state();
        return;
    }

    if (streq_ci(tok[0], "RESET_CNT")) {
        (void)memset(g_in_edge_cnt, 0, sizeof(g_in_edge_cnt));
        uart_tx_str("OK RESET_CNT\n");
        domino_send_state();
        return;
    }

    if (streq_ci(tok[0], "OUT")) {
        uint32_t idx = 0UL;
        uint32_t val = 0UL;
        if ((ntok != 3UL) || !parse_u32_dec(tok[1], &idx) || !parse_u32_dec(tok[2], &val) ||
            (idx >= DOMINO_OUT_COUNT) || (val > 1UL)) {
            uart_tx_str("ERR OUT_ARGS\n");
            return;
        }
        g_mode = MODE_MANUAL;
        g_active_idx = (int32_t)idx;
        uint32_t next_mask = g_out_mask;
        if (val != 0UL) {
            next_mask |= (1UL << idx);
        } else {
            next_mask &= ~(1UL << idx);
        }
        domino_apply_outputs(next_mask);
        {
            char ack[32];
            char *p = append_str(ack, "OK OUT ");
            p = append_u32(p, idx);
            *p++ = ' ';
            p = append_u32(p, val);
            *p++ = '\n';
            uart_tx_write(ack, (size_t)(p - ack));
        }
        domino_send_state();
        return;
    }

    if (streq_ci(tok[0], "ISO")) {
        uint32_t idx = 0UL;
        if ((ntok != 2UL) || !parse_u32_dec(tok[1], &idx) || (idx >= DOMINO_OUT_COUNT)) {
            uart_tx_str("ERR ISO_ARGS\n");
            return;
        }
        g_mode = MODE_ISO;
        g_active_idx = (int32_t)idx;
        domino_apply_outputs(1UL << idx);
        {
            char ack[24];
            char *p = append_str(ack, "OK ISO ");
            p = append_u32(p, idx);
            *p++ = '\n';
            uart_tx_write(ack, (size_t)(p - ack));
        }
        domino_send_state();
        return;
    }

    if (streq_ci(tok[0], "MASK")) {
        uint32_t hex_mask = 0UL;
        if ((ntok != 2UL) || !parse_u32_hex(tok[1], &hex_mask)) {
            uart_tx_str("ERR MASK_ARGS\n");
            return;
        }
        g_mode = MODE_MANUAL;
        g_active_idx = -1;
        domino_apply_outputs(hex_mask & DOMINO_MASK_ALL);
        {
            char ack[24];
            char *p = append_str(ack, "OK MASK ");
            p = append_hex5(p, g_out_mask);
            *p++ = '\n';
            uart_tx_write(ack, (size_t)(p - ack));
        }
        domino_send_state();
        return;
    }

    if (streq_ci(tok[0], "BLINK")) {
        uint32_t idx = 0UL;
        uint32_t period_ms = 0UL;
        if ((ntok != 3UL) || !parse_u32_dec(tok[1], &idx) || !parse_u32_dec(tok[2], &period_ms) ||
            (idx >= DOMINO_OUT_COUNT)) {
            uart_tx_str("ERR BLINK_ARGS\n");
            return;
        }
        if (period_ms < PERIOD_MIN_MS) {
            period_ms = PERIOD_MIN_MS;
        } else if (period_ms > PERIOD_MAX_MS) {
            period_ms = PERIOD_MAX_MS;
        }
        g_mode = MODE_BLINK;
        g_active_idx = (int32_t)idx;
        g_pattern_step_ms = period_ms / 2UL;
        g_pattern_last_ms = now_ms;
        g_blink_high = 1U;
        domino_apply_outputs(1UL << idx);
        {
            char ack[32];
            char *p = append_str(ack, "OK BLINK ");
            p = append_u32(p, idx);
            *p++ = ' ';
            p = append_u32(p, period_ms);
            *p++ = '\n';
            uart_tx_write(ack, (size_t)(p - ack));
        }
        domino_send_state();
        return;
    }

    if (streq_ci(tok[0], "BLINKALL")) {
        uint32_t period_ms = 0UL;
        if ((ntok != 2UL) || !parse_u32_dec(tok[1], &period_ms)) {
            uart_tx_str("ERR BLINKALL_ARGS\n");
            return;
        }
        if (period_ms < PERIOD_MIN_MS) {
            period_ms = PERIOD_MIN_MS;
        } else if (period_ms > PERIOD_MAX_MS) {
            period_ms = PERIOD_MAX_MS;
        }
        g_mode = MODE_BLINKALL;
        g_active_idx = -1;
        g_pattern_step_ms = period_ms / 2UL;
        g_pattern_last_ms = now_ms;
        g_blink_high = 1U;
        domino_apply_outputs(DOMINO_MASK_ALL);
        {
            char ack[32];
            char *p = append_str(ack, "OK BLINKALL ");
            p = append_u32(p, period_ms);
            *p++ = '\n';
            uart_tx_write(ack, (size_t)(p - ack));
        }
        domino_send_state();
        return;
    }

    if (streq_ci(tok[0], "WALK")) {
        uint32_t step_ms = 0UL;
        if ((ntok != 2UL) || !parse_u32_dec(tok[1], &step_ms)) {
            uart_tx_str("ERR WALK_ARGS\n");
            return;
        }
        if (step_ms < PERIOD_MIN_MS) {
            step_ms = PERIOD_MIN_MS;
        } else if (step_ms > PERIOD_MAX_MS) {
            step_ms = PERIOD_MAX_MS;
        }
        g_mode = MODE_WALK;
        g_active_idx = 0;
        g_pattern_step_ms = step_ms;
        g_pattern_last_ms = now_ms;
        domino_apply_outputs(1UL << 0U);
        {
            char ack[32];
            char *p = append_str(ack, "OK WALK ");
            p = append_u32(p, step_ms);
            *p++ = '\n';
            uart_tx_write(ack, (size_t)(p - ack));
        }
        domino_send_state();
        return;
    }

    if (streq_ci(tok[0], "PUPD")) {
        if (ntok != 2UL) {
            uart_tx_str("ERR PUPD_ARGS\n");
            return;
        }
        if (streq_ci(tok[1], "NONE")) {
            domino_set_input_pupd(0UL);
            uart_tx_str("OK PUPD NONE\n");
        } else if (streq_ci(tok[1], "UP")) {
            domino_set_input_pupd(1UL);
            uart_tx_str("OK PUPD UP\n");
        } else if (streq_ci(tok[1], "DOWN")) {
            domino_set_input_pupd(2UL);
            uart_tx_str("OK PUPD DOWN\n");
        } else {
            uart_tx_str("ERR PUPD_MODE\n");
            return;
        }
        domino_send_state();
        return;
    }

    uart_tx_str("ERR UNKNOWN_CMD\n");
}

static void domino_service_uart_rx(void) {
    uint8_t ch = 0U;
    while (uart_rx_pop(&ch)) {
        if ((ch == '\n') || (ch == '\r')) {
            if (g_cmd_len > 0U) {
                g_cmd_buf[g_cmd_len] = '\0';
                domino_handle_command(g_cmd_buf);
                g_cmd_len = 0U;
            }
        } else if (g_cmd_len < (CMD_LINE_MAX - 1U)) {
            g_cmd_buf[g_cmd_len++] = (char)ch;
        } else {
            /* Line overflow: reset cleanly */
            g_cmd_len = 0U;
        }
    }
}

/* -------------------------------------------------------------------------- */
/* Main Entry Point                                                           */
/* -------------------------------------------------------------------------- */
int main(void) {
    HAL_Init();
    SystemClock_Config();
    domino_dwt_init();
    domino_gpio_init();
    domino_usart1_init();

    uint32_t last_poll_ms  = HAL_GetTick();
    uint32_t last_state_ms = last_poll_ms;

    uart_tx_str("READY DOMINO_TEST " DOMINO_FW_VERSION_STR " STM32H723\n");
    domino_send_state();

    for (;;) {
        IWDG1->KR = 0xAAAAUL;
        domino_service_uart_rx();

        const uint32_t now_ms = HAL_GetTick();
        if (now_ms != last_poll_ms) {
            /* Execute 1 ms debounce tick per elapsed millisecond (bounded) */
            uint32_t elapsed = now_ms - last_poll_ms;
            if (elapsed > 10UL) {
                elapsed = 10UL;
            }
            last_poll_ms = now_ms;
            for (uint32_t t = 0UL; t < elapsed; ++t) {
                domino_poll_inputs_1ms();
            }
            domino_update_pattern(now_ms);
        }

        if ((uint32_t)(now_ms - last_state_ms) >= STATE_PERIOD_MS) {
            last_state_ms = now_ms;
            domino_send_state();
        }
        /* Never call __WFI(): keep SWD debug bus 100% awake for ST-Link */
    }
}
