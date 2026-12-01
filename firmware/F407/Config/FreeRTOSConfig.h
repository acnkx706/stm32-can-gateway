/* FreeRTOS kernel configuration for the F407 CAN gateway.
 *
 * What
 *   Enables a single preemptive task on top of the STM32F407 HAL, with the
 *   Cortex-M4F port (FPU aware), heap_4 allocation and a 16 KB kernel heap.
 *
 * Why
 *   R0 of the RTOS migration only moves the existing main loop into one task.
 *   The heap is fixed at 16 KB so task stacks are the only allocation and it
 *   all happens at start-up (no run-time malloc).
 *
 * Impact
 *   The kernel needs ~0.5 KB of the 128 KB SRAM for the heap array plus the
 *   TCB and idle stack out of that array. The HAL tick source moves to
 *   vApplicationTickHook() so HAL_GetTick() keeps counting at 1 kHz.
 *
 * Verify
 *   Build must stay at the baseline warning count. At run time the TCP command
 *   RTOS reports stack high-water marks and heap head-room; the idle task must
 *   stay above 0 words and the gateway task above 25 percent of its stack.
 *
 * Note: this file is ASCII only on purpose. The project mixes GBK and UTF-8
 * source files; keeping the kernel config ASCII removes that whole risk.
 */

#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/*-----------------------------------------------------------
 * Architecture
 *----------------------------------------------------------*/
#if defined( __ICCARM__ ) || defined( __CC_ARM ) || defined( __GNUC__ )
    #include <stdint.h>
    extern uint32_t SystemCoreClock;
#endif

/* Scheduler behaviour.
 *
 * configTICK_RATE_HZ must stay at 1000 Hz: HAL_Delay() and every HAL_GetTick()
 * timeout in this project were written against a 1 ms HAL tick. A different
 * kernel tick would silently rescale all of them.
 */
#define configUSE_PREEMPTION                    1
#define configUSE_TIME_SLICING                  1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 1
#define configUSE_TICKLESS_IDLE                 0
#define configCPU_CLOCK_HZ                      ( SystemCoreClock )
#define configTICK_RATE_HZ                      ( ( TickType_t ) 1000 )
#define configMAX_PRIORITIES                    ( 7 )

/* Memory.
 *
 * 128 words = 512 bytes for the idle task. The gateway task stack is sized in
 * main.c from the Keil call-graph figure of 1136 bytes maximum depth.
 * 16 KB of heap leaves about 24 KB of SRAM free after this build.
 */
#define configMINIMAL_STACK_SIZE                ( ( uint16_t ) 128 )
#define configTOTAL_HEAP_SIZE                   ( ( size_t ) ( 16 * 1024 ) )
#define configMAX_TASK_NAME_LEN                 ( 16 )
#define configUSE_16_BIT_TICKS                  0
#define configIDLE_SHOULD_YIELD                 1

/* Kernel objects. None are created by R0, but the code is kept linkable for
 * the later phases (SD task hand-off will use a task notification first).
 */
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             1
#define configUSE_COUNTING_SEMAPHORES           1
#define configUSE_QUEUE_SETS                    0
#define configQUEUE_REGISTRY_SIZE               0
#define configUSE_TASK_NOTIFICATIONS            1
#define configUSE_TRACE_FACILITY                0
#define configUSE_STATS_FORMATTING_FUNCTIONS    0
#define configUSE_CO_ROUTINES                   0
#define configMAX_CO_ROUTINE_PRIORITIES         ( 2 )
#define configUSE_TIMERS                        0

/* Diagnostics.
 *
 * Overflow check 2 paints the stack with 0xA5 and checks the last 20 bytes on
 * every context switch, which also catches a stack that was blown by a single
 * deep call. Both hooks are implemented in main.c.
 */
#define configCHECK_FOR_STACK_OVERFLOW          2
#define configUSE_MALLOC_FAILED_HOOK            1

/* Hooks and callbacks.
 *
 * The tick hook is the one place that keeps the HAL time base alive after the
 * scheduler owns SysTick. HAL_Delay() is used by the peripheral bring-up code
 * that runs before vTaskStartScheduler(), so SysTick_Handler() calls HAL_IncTick
 * itself until the scheduler is running (see stm32f4xx_it.c).
 */
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     1

/* Allocation model: dynamic only, one fixed heap, no run-time malloc. */
#define configSUPPORT_STATIC_ALLOCATION         0
#define configSUPPORT_DYNAMIC_ALLOCATION        1
#define configUSE_APPLICATION_TASK_TAG          0
#define configUSE_NEWLIB_REENTRANT              0
#define configGENERATE_RUN_TIME_STATS           0

/* Optional API. The RTOS command in net_tcp.c needs the stack watermarks. */
#define INCLUDE_vTaskPrioritySet                1
#define INCLUDE_uxTaskPriorityGet               1
#define INCLUDE_vTaskDelete                     0
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_vTaskDelayUntil                 1
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskGetSchedulerState          1
#define INCLUDE_xTaskGetCurrentTaskHandle       1
#define INCLUDE_uxTaskGetStackHighWaterMark     1
#define INCLUDE_xTaskGetIdleTaskHandle          1
#define INCLUDE_eTaskGetState                   1
#define INCLUDE_xTaskGetHandle                  1
#define INCLUDE_xTaskResumeFromISR              1

/*-----------------------------------------------------------
 * Cortex-M4 interrupt priorities
 *
 * HAL_Init() sets NVIC_PRIORITYGROUP_4 (4 bits of preemption priority), so
 * configPRIO_BITS must be 4. SysTick and PendSV are forced to priority 15 by
 * the port; every application ISR that may call a FreeRTOS API must be at
 * priority 5 or numerically higher. CAN1/CAN2 ISRs are already at 5.
 *----------------------------------------------------------*/
#ifdef __NVIC_PRIO_BITS
    #define configPRIO_BITS                     __NVIC_PRIO_BITS
#else
    #define configPRIO_BITS                     4
#endif

#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY         15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY    5

#define configKERNEL_INTERRUPT_PRIORITY \
    ( configLIBRARY_LOWEST_INTERRUPT_PRIORITY << ( 8 - configPRIO_BITS ) )
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
    ( configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << ( 8 - configPRIO_BITS ) )

#define configASSERT( x ) \
    do { if( ( x ) == 0 ) { taskDISABLE_INTERRUPTS(); for( ;; ); } } while( 0 )

/* No handler is renamed here on purpose. The vector table symbols SVC_Handler,
 * PendSV_Handler and SysTick_Handler stay owned by stm32f4xx_it.c, which calls
 * vPortSVCHandler(), xPortPendSVHandler() and xPortSysTickHandler() explicitly.
 * Defining xPortSysTickHandler SysTick_Handler would either collide with the
 * existing ISR or (if the ISR were deleted) let the kernel tick run before the
 * scheduler exists, which dereferences a null task list during HAL_Delay().
 */

#endif /* FREERTOS_CONFIG_H */
