/**
 * @file    stm32h7xx_hal_msp.c
 * @brief   HAL MSP initialization for DOMINO_TEST (STM32H723ZGT6)
 */
#include "main.h"

void HAL_MspInit(void) {
    __HAL_RCC_SYSCFG_CLK_ENABLE();
}
