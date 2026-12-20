/**
 * @file    main.h
 * @brief   DOMINO_TEST v1.1 firmware header for STM32H723ZGT6 (LXB723ZG-P1)
 */
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32h7xx_hal.h"

#define DOMINO_FW_VERSION_STR   "v1.1"
#define DOMINO_OUT_COUNT        (19U)
#define DOMINO_IN_COUNT         (19U)
#define DOMINO_MASK_ALL         (0x7FFFFUL)
#define DOMINO_UART_BAUD        (115200UL)

void Error_Handler(void);
void domino_usart1_irq_handler(void);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
