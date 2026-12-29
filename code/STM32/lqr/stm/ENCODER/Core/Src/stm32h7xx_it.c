/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32h7xx_it.c
  * @brief   Interrupt Service Routines.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32h7xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usb_cdc_vcp.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/**
  * @brief PL d Fault-Safe Halt Handler (B1-I08-H01 + B2-I11-F01) in Flash .text (NEVER .itcm_text!).
  *        Pure Thumb-2 register-only assembly (r0..r3, ZERO Stack/RAM accesses) so it
  *        survives Stack Overflow / MPU Stack Guard MemManage Fault / Early Boot Fault:
  *          1. Lock all IRQs immediately (cpsid i).
  *          2. If RCC->APB2ENR.TIM8EN=1: clear TIM8->BDTR.MOE, TIM8->DIER=0, TIM8->CR1.CEN=0.
  *          3. If RCC->AHB1ENR.DMA1EN=1: clear EN on DMA1_Stream0..4 with finite poll (r3<=64).
  *          4. Check RCC->AHB4ENR per port: drop PB14=LOW (fail-safe brake engage) & STEP1..6=LOW.
  *          5. Kick IWDG1->KR=0xAAAA; clock-aware (~68-85 ms @ 550 MHz PLL1 or /8 @ 64 MHz HSI)
  *             anti-NOP-folding Cat.1 delay while motor holding torque clamps mechanical brake.
  *          6. If RCC->AHB4ENR.GPIOEEN=1: cut EN1..6=HIGH (PE2,6,7,8,10,12 = 0x15C4).
  *          7. Never touch RTC->BKPxR; halt cleanly in infinite loop.
  */
__attribute__((used, naked, noreturn))
static void robot_fault_safe_halt_pld(void)
{
  __asm volatile (
    "cpsid i\n"
    "dsb\n"
    "isb\n"

    /* Step 2: Stop TIM8 if RCC->APB2ENR (0x580244F0) bit 1 (TIM8EN) is set */
    "movw r0, #0x44F0\n"
    "movt r0, #0x5802\n"
    "ldr  r1, [r0]\n"
    "tst  r1, #0x00000002\n"
    "beq  1f\n"
    "movw r0, #0x0400\n"
    "movt r0, #0x4001\n"       /* TIM8_BASE = 0x40010400 */
    "ldr  r1, [r0, #0x44]\n"   /* TIM8->BDTR */
    "bic  r1, r1, #0x8000\n"   /* clear MOE */
    "str  r1, [r0, #0x44]\n"
    "movs r2, #0\n"
    "str  r2, [r0, #0x0C]\n"   /* TIM8->DIER = 0 */
    "ldr  r1, [r0, #0x00]\n"   /* TIM8->CR1 */
    "bic  r1, r1, #0x0001\n"   /* clear CEN */
    "str  r1, [r0, #0x00]\n"
    "dsb\n"
    "1:\n"

    /* Step 3: Stop DMA1_Stream0..4 if RCC->AHB1ENR (0x580244D8) bit 0 (DMA1EN) is set */
    "movw r0, #0x44D8\n"
    "movt r0, #0x5802\n"
    "ldr  r1, [r0]\n"
    "tst  r1, #0x00000001\n"
    "beq  2f\n"
    "movw r0, #0x0010\n"
    "movt r0, #0x4002\n"       /* DMA1_Stream0->CR = 0x40020010 */
    "movs r2, #5\n"
    "3:\n"
    "ldr  r1, [r0]\n"
    "bic  r1, r1, #0x0001\n"   /* clear DMA_SxCR_EN */
    "str  r1, [r0]\n"
    "dsb\n"
    "movs r3, #64\n"           /* B2-I11-F01: finite poll (<=64) until EN == 0 */
    "12:\n"
    "ldr  r1, [r0]\n"
    "tst  r1, #0x0001\n"
    "beq  13f\n"
    "subs r3, r3, #1\n"
    "bne  12b\n"
    "13:\n"
    "adds r0, r0, #0x18\n"     /* next stream (+0x18) */
    "subs r2, r2, #1\n"
    "bne  3b\n"
    "dsb\n"
    "2:\n"

    /* Step 4: Check RCC->AHB4ENR (0x580244E0); drop PB14=LOW (brake) + STEP1..6=LOW */
    "movw r0, #0x44E0\n"
    "movt r0, #0x5802\n"
    "ldr  r3, [r0]\n"

    "tst  r3, #0x00000002\n"   /* GPIOBEN (bit 1) */
    "beq  4f\n"
    "movw r0, #0x0418\n"
    "movt r0, #0x5802\n"       /* GPIOB->BSRR = 0x58020418 */
    "movw r1, #0x0000\n"
    "movt r1, #0x4010\n"       /* BR14 (PB14=LOW brake) | BR4 (STEP2=LOW) */
    "str  r1, [r0]\n"
    "4:\n"

    "tst  r3, #0x00000001\n"   /* GPIOAEN (bit 0) */
    "beq  5f\n"
    "movw r0, #0x0018\n"
    "movt r0, #0x5802\n"       /* GPIOA->BSRR = 0x58020018 */
    "mov  r1, #0x00010000\n"   /* BR0 (STEP4 PA0=LOW) */
    "str  r1, [r0]\n"
    "5:\n"

    "tst  r3, #0x00000004\n"   /* GPIOCEN (bit 2) */
    "beq  6f\n"
    "movw r0, #0x0818\n"
    "movt r0, #0x5802\n"       /* GPIOC->BSRR = 0x58020818 */
    "mov  r1, #0x00400000\n"   /* BR6 (STEP5 PC6=LOW) */
    "str  r1, [r0]\n"
    "6:\n"

    "tst  r3, #0x00000008\n"   /* GPIODEN (bit 3) */
    "beq  7f\n"
    "movw r0, #0x0C18\n"
    "movt r0, #0x5802\n"       /* GPIOD->BSRR = 0x58020C18 */
    "mov  r1, #0x10000000\n"   /* BR12 (STEP3 PD12=LOW) */
    "str  r1, [r0]\n"
    "7:\n"

    "tst  r3, #0x00000010\n"   /* GPIOEEN (bit 4) */
    "beq  8f\n"
    "movw r0, #0x1018\n"
    "movt r0, #0x5802\n"       /* GPIOE->BSRR = 0x58021018 */
    "movw r1, #0x0000\n"
    "movt r1, #0x0220\n"       /* BR9 (STEP1 PE9=LOW) | BR5 (STEP6 PE5=LOW) */
    "str  r1, [r0]\n"
    "8:\n"
    "dsb\n"

    /* Step 5: Kick IWDG1->KR=0xAAAA; clock-aware ~68-85 ms anti-NOP-folding Cat.1 delay */
    "movw r0, #0x4800\n"
    "movt r0, #0x5800\n"       /* IWDG1->KR = 0x58004800 (safe even if IWDG inactive) */
    "movw r1, #0xAAAA\n"       /* KR_KEY_RELOAD = 0x0000AAAA */
    "str  r1, [r0]\n"
    "dsb\n"

    "movw r0, #0xAA70\n"
    "movt r0, #0x008E\n"       /* 9,350,000 iters (~68-85 ms @ 550 MHz, 4-5 cyc/iter) */
    "movw r1, #0x4410\n"
    "movt r1, #0x5802\n"       /* RCC->CFGR = 0x58024410 */
    "ldr  r2, [r1]\n"
    "and  r2, r2, #0x38\n"     /* SWS bits [5:3] */
    "cmp  r2, #0x18\n"         /* SWS == 0b011 (PLL1)? */
    "beq  14f\n"
    "lsrs r0, r0, #3\n"        /* HSI 64 MHz (or CSS fallback): /8 -> ~73-91 ms */
    "14:\n"
    "movs r2, #0\n"
    "9:\n"
    "eors r2, r2, r0\n"        /* Serial RAW + APSR dependency chain (no NOP-folding) */
    "adds r2, r2, #1\n"
    "eors r2, r2, r0\n"
    "subs r0, r0, #1\n"
    "bne  9b\n"
    "dsb\n"

    /* Step 6: Cut EN1..6 = HIGH (PE2,6,7,8,10,12 = 0x15C4) if GPIOEEN (bit 4) is set */
    "movw r0, #0x44E0\n"
    "movt r0, #0x5802\n"
    "ldr  r3, [r0]\n"
    "tst  r3, #0x00000010\n"
    "beq  10f\n"
    "movw r0, #0x1018\n"
    "movt r0, #0x5802\n"       /* GPIOE->BSRR = 0x58021018 */
    "movw r1, #0x15C4\n"       /* BS2|BS6|BS7|BS8|BS10|BS12 -> EN1..6 = HIGH */
    "movt r1, #0x0000\n"
    "str  r1, [r0]\n"
    "dsb\n"
    "10:\n"

    /* Step 7: Infinite halt (no RTC->BKPxR writes, 0 RAM/Stack access) */
    "11:\n"
    "b    11b\n"
  );
}
/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/

/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
__attribute__((naked)) void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */
  __asm volatile ("b robot_fault_safe_halt_pld\n");
  /* USER CODE END NonMaskableInt_IRQn 0 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
__attribute__((naked)) void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */
  __asm volatile ("b robot_fault_safe_halt_pld\n");
  /* USER CODE END HardFault_IRQn 0 */
}

/**
  * @brief This function handles Memory management fault.
  */
__attribute__((naked)) void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */
  __asm volatile ("b robot_fault_safe_halt_pld\n");
  /* USER CODE END MemoryManagement_IRQn 0 */
}

/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
__attribute__((naked)) void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */
  __asm volatile ("b robot_fault_safe_halt_pld\n");
  /* USER CODE END BusFault_IRQn 0 */
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
__attribute__((naked)) void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */
  __asm volatile ("b robot_fault_safe_halt_pld\n");
  /* USER CODE END UsageFault_IRQn 0 */
}

/**
  * @brief This function handles System service call via SWI instruction.
  */
void SVC_Handler(void)
{
  /* USER CODE BEGIN SVCall_IRQn 0 */

  /* USER CODE END SVCall_IRQn 0 */
  /* USER CODE BEGIN SVCall_IRQn 1 */

  /* USER CODE END SVCall_IRQn 1 */
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/**
  * @brief This function handles Pendable request for system service.
  */
void PendSV_Handler(void)
{
  /* USER CODE BEGIN PendSV_IRQn 0 */

  /* USER CODE END PendSV_IRQn 0 */
  /* USER CODE BEGIN PendSV_IRQn 1 */

  /* USER CODE END PendSV_IRQn 1 */
}

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */

  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick();
  /* USER CODE BEGIN SysTick_IRQn 1 */

  /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* STM32H7xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32h7xx.s).                    */
/******************************************************************************/

/* USER CODE BEGIN 1 */
/**
  * @brief USB1 OTG HS global interrupt (Flash .text, NVIC Priority 5 < EXTI0/DMA1/SysTick/TIM6/USART1).
  */
void OTG_HS_IRQHandler(void)
{
  usb_cdc_vcp_irq_handler();
}
/* USER CODE END 1 */
