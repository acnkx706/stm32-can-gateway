/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f4xx_it.c
  * @brief   Interrupt Service Routines.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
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

/* 2026-11-27: defined in main.c, filled by HardFault_Handler below.
 * Read them with ST-Link after a crash: a non-zero g_hardfault_pc is the
 * faulting instruction address - look it up in F407ZG.map. */
extern volatile uint32_t g_hardfault_pc;
extern volatile uint32_t g_hardfault_lr;
#include "stm32f4xx_it.h"
#include "sdio_sd.h"   /* 2026-11-27: SD interrupt forwarders */

/* 2026-11-28: R0 hands SysTick, SVC and PendSV to the FreeRTOS port.
 *
 * What: declares the three port.c entry points and pulls in kernel headers.
 * Why: FreeRTOSConfig.h deliberately does not rename xPortSysTickHandler to
 *   SysTick_Handler. The vector symbols stay here and must forward explicitly.
 * Impact: three extra branches on exception entry; no other vector changes.
 * Verify: after the scheduler starts, Q/rf keeps counting and vTaskDelay works.
 */
#include "FreeRTOS.h"
#include "task.h"

extern void vPortSVCHandler(void);
extern void xPortPendSVHandler(void);
extern void xPortSysTickHandler(void);
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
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

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/

/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M4 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
  while (1)
  {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */
    /* 2026-11-27: record the fault PC before hanging.
     * Why: this board has no console. A HardFault hangs silently and the
     *   watchdog then resets it, leaving no clue at all. Saving the stacked
     *   PC lets us look that address up in the .map and see which function died.
     * How: on exception entry the hardware pushes 8 words onto the stack:
     *   sp[0..3]=R0-R3, sp[4]=R12, sp[5]=LR, sp[6]=PC, sp[7]=xPSR.
     *   This is a bare-metal build (no RTOS), so the active stack in Thread
     *   mode is always MSP - no need to decode EXC_RETURN at all. */
    {
        uint32_t *sp;
        uint32_t  ipsr = __get_IPSR();
        uint32_t  psp  = __get_PSP();

        /* 2026-11-28: after R0 the thread mode runs on PSP. The exception
         * frame sits on the stack that was active when the fault hit, so
         * pick PSP when the fault came from a task (IPSR 0, PSP non-zero)
         * and MSP for a fault raised inside an ISR or during start-up. */
        if ((ipsr == 0u) && (psp != 0u))
        {
            sp = (uint32_t *)psp;
        }
        else
        {
            sp = (uint32_t *)__get_MSP();
        }

        g_hardfault_pc = sp[6];
        g_hardfault_lr = sp[5];
    }

  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */

  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
}

/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */

  /* USER CODE END BusFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    /* USER CODE END W1_BusFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */

  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
}

/**
  * @brief This function handles System service call via SWI instruction.
  */
void SVC_Handler(void)
{
  /* 2026-11-28: hand SVC over to the FreeRTOS port.
   *
   * What: calls vPortSVCHandler(), which loads the first task.
   * Why: the initial task stack, PSP and EXC_RETURN are set up in that stub.
   * Impact: only the first vTaskStartScheduler() start is affected.
   * Verify: the boot log shows [RTOS] start scheduler and the loop keeps running.
   */
  vPortSVCHandler();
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
  /* 2026-11-28: hand PendSV over to the FreeRTOS port.
   *
   * What: calls xPortPendSVHandler(), the actual context switch.
   * Why: Cortex-M uses PendSV as the lowest-priority switch point, and HAL
   *   leaves it empty. An empty handler here would freeze the scheduler.
   * Impact: one extra branch per task switch; no switch, no entry.
   * Verify: R1 splits tasks and they must alternate without hanging.
   */
  xPortPendSVHandler();
}

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void)
{
  /* 2026-11-28: SysTick has two owners depending on scheduler state.
   *
   * What: before the scheduler only HAL_IncTick() runs; after it the tick is
   *   forwarded to FreeRTOS and HAL_IncTick() moves to vApplicationTickHook().
   * Why: HAL_Init() to vTaskStartScheduler() contains HAL_Delay() calls up to
   *   3000 ms (W5500 bring-up). Without HAL_IncTick there the boot hangs.
   * Impact: exactly one 1 kHz increment per tick, never twice, never skipped.
   * Verify: the boot log completes, and after start Q/rf and /data values rise.
   */
  if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
  {
    xPortSysTickHandler();
  }
  else
  {
    HAL_IncTick();
  }
}

/******************************************************************************/
/* STM32F4xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f4xx.s).                    */
/******************************************************************************/

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */


/* 2026-11-27: SDIO and its two DMA stream interrupts.
 * Why they are needed: BSP_SD_MspInit enables these three NVIC channels. Missing
 * handlers send the core into Default_Handler, a silent infinite loop.
 * Current sd_diskio uses the blocking API so none of them fire today. */
void SDIO_IRQHandler(void)
{
    BSP_SD_IrqHandler();
}

void DMA2_Stream3_IRQHandler(void)
{
    BSP_SD_DmaRxIrqHandler();
}

void DMA2_Stream6_IRQHandler(void)
{
    BSP_SD_DmaTxIrqHandler();
}
