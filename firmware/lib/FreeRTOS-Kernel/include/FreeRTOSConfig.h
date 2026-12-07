/*
 * FreeRTOSConfig.h
 * Target: EK-TM4C123GXL (TM4C123GH6PM) - ARM Cortex-M4F @ 80 MHz
 * FreeRTOS Version: 10.x
 *
 * Quadcopter Flight Controller Configuration
 */

#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#ifdef __cplusplus
extern "C"
{
#endif

/*---------------------------------------------------------------------------
 * APPLICATION SPECIFIC DEFINITIONS
 *---------------------------------------------------------------------------*/

/* SCHEDULER BEHAVIOUR */
#define configUSE_PREEMPTION 1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 1 /* Use CLZ instruction on M4 */
#define configUSE_TICKLESS_IDLE 0                 /* Keep full tick for flight control timing */
#define configCPU_CLOCK_HZ ((unsigned long)80000000UL)
#define configTICK_RATE_HZ ((TickType_t)1000) /* 1ms tick */
#define configMAX_PRIORITIES (8)
#define configMINIMAL_STACK_SIZE ((unsigned short)128) /* Words */
#define configMAX_TASK_NAME_LEN (12)
#define configUSE_16_BIT_TICKS 0 /* 32-bit tick counter */
#define configIDLE_SHOULD_YIELD 1
#define configUSE_TASK_NOTIFICATIONS 1
#define configTASK_NOTIFICATION_ARRAY_ENTRIES 3
#define configUSE_MUTEXES 1
#define configUSE_RECURSIVE_MUTEXES 1
#define configUSE_COUNTING_SEMAPHORES 1
#define configUSE_ALTERNATIVE_API 0 /* Deprecated */
#define configQUEUE_REGISTRY_SIZE 8
#define configUSE_QUEUE_SETS 0
#define configUSE_TIME_SLICING 1
#define configUSE_NEWLIB_REENTRANT 0
#define configENABLE_BACKWARD_COMPATIBILITY 0
#define configNUM_THREAD_LOCAL_STORAGE_POINTERS 0
#define configSTACK_DEPTH_TYPE uint16_t
#define configMESSAGE_BUFFER_LENGTH_TYPE size_t

/* MEMORY ALLOCATION */
#define configSUPPORT_STATIC_ALLOCATION 0
#define configSUPPORT_DYNAMIC_ALLOCATION 1
#define configTOTAL_HEAP_SIZE ((size_t)(24 * 1024)) /* 24KB heap */
#define configAPPLICATION_ALLOCATED_HEAP 0

/* HOOK FUNCTION RELATED */
#define configUSE_IDLE_HOOK 0
#define configUSE_TICK_HOOK 0
#define configCHECK_FOR_STACK_OVERFLOW 2 /* Method 2: pattern checking */
#define configUSE_MALLOC_FAILED_HOOK 1
#define configUSE_DAEMON_TASK_STARTUP_HOOK 0

/* RUN TIME AND TASK STATS GATHERING */
#define configGENERATE_RUN_TIME_STATS 0
#define configUSE_TRACE_FACILITY 1
#define configUSE_STATS_FORMATTING_FUNCTIONS 0

/* CO-ROUTINE RELATED - UNUSED */
#define configUSE_CO_ROUTINES 0
#define configMAX_CO_ROUTINE_PRIORITIES (2)

/* SOFTWARE TIMER RELATED */
#define configUSE_TIMERS 1
#define configTIMER_TASK_PRIORITY (3)
#define configTIMER_QUEUE_LENGTH 10
#define configTIMER_TASK_STACK_DEPTH (configMINIMAL_STACK_SIZE * 2)

/*---------------------------------------------------------------------------
 * INTERRUPT NESTING BEHAVIOUR CONFIGURATION
 * Cortex-M4 specific: BASEPRI-based critical sections
 *---------------------------------------------------------------------------*/

/* The highest interrupt priority that can be used by any interrupt service
 * routine that makes calls to interrupt safe FreeRTOS API functions.
 * DO NOT CALL FreeRTOS API FUNCTIONS FROM ANY INTERRUPT WITH PRIORITY HIGHER
 * (numerically lower) THAN THIS. */
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY 0x07      /* 3-bit priority field, value 7 = lowest */
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 0x04 /* Priority 4: highest ISR that can call FreeRTOS API */

/* The values used in configKERNEL_INTERRUPT_PRIORITY and
 * configMAX_SYSCALL_INTERRUPT_PRIORITY must be shifted to the top bits of the
 * 8-bit NVIC priority field (TM4C uses 3 bits → upper 3 bits of the byte). */
#define configKERNEL_INTERRUPT_PRIORITY \
    (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
    (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#define configMAX_API_CALL_INTERRUPT_PRIORITY \
    configMAX_SYSCALL_INTERRUPT_PRIORITY

/* Number of priority bits implemented by the hardware.
 * TM4C123GH6PM implements 3 bits of interrupt priority. */
#define configPRIO_BITS 3

/*---------------------------------------------------------------------------
 * OPTIONAL FUNCTIONS
 *---------------------------------------------------------------------------*/
#define INCLUDE_vTaskPrioritySet 1
#define INCLUDE_uxTaskPriorityGet 1
#define INCLUDE_vTaskDelete 1
#define INCLUDE_vTaskSuspend 1
#define INCLUDE_xResumeFromISR 1
#define INCLUDE_vTaskDelayUntil 1
#define INCLUDE_vTaskDelay 1
#define INCLUDE_xTaskGetSchedulerState 1
#define INCLUDE_xTaskGetCurrentTaskHandle 1
#define INCLUDE_uxTaskGetStackHighWaterMark 1
#define INCLUDE_xTaskGetIdleTaskHandle 1
#define INCLUDE_eTaskGetState 1
#define INCLUDE_xEventGroupSetBitFromISR 1
#define INCLUDE_xTimerPendFunctionCall 1
#define INCLUDE_xTaskAbortDelay 1
#define INCLUDE_xTaskGetHandle 1
#define INCLUDE_xTaskResumeFromISR 1

/*---------------------------------------------------------------------------
 * CORTEX-M4F PORT SPECIFIC VECTOR HANDLER NAMES
 * Map the FreeRTOS kernel interrupt handlers to the names used in the
 * startup_gcc.c vector table.  These MUST match exactly.
 *---------------------------------------------------------------------------*/
#define vPortSVCHandler SVC_Handler
#define xPortPendSVHandler PendSV_Handler
#define xPortSysTickHandler SysTick_Handler

/*---------------------------------------------------------------------------
 * ASSERT / DIAGNOSTIC
 *---------------------------------------------------------------------------*/
/* Halt on assertion failure — useful during development.
 * For production replace with a soft-reset or error-log. */
#define configASSERT(x)           \
    if ((x) == 0)                 \
    {                             \
        taskDISABLE_INTERRUPTS(); \
        for (;;)                  \
            ;                     \
    }

#ifdef __cplusplus
}
#endif

#endif /* FREERTOS_CONFIG_H */