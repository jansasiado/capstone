#ifndef LIVE_FREERTOSCONFIG_H_
#define LIVE_FREERTOSCONFIG_H_

#include <stdint.h>
#include "max78000.h"

#define configCPU_CLOCK_HZ                      ((uint32_t)IPO_FREQ)
#define configTICK_RATE_HZ                      ((TickType_t)1000)
#define configTOTAL_HEAP_SIZE                   ((size_t)(18 * 1024))
#define configMINIMAL_STACK_SIZE                ((uint16_t)128)
#define configMAX_PRIORITIES                    6

#define configUSE_PREEMPTION                    1
#define configUSE_TIME_SLICING                  1
#define configUSE_MUTEXES                       1
#define configUSE_TASK_NOTIFICATIONS            1
#define configUSE_TIMERS                        0
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configUSE_CO_ROUTINES                   0
#define configUSE_16_BIT_TICKS                  0

/* Debug and telemetry guards */
#define configCHECK_FOR_STACK_OVERFLOW          2
#define configUSE_MALLOC_FAILED_HOOK            1
#define configUSE_TRACE_FACILITY                1
#define configUSE_STATS_FORMATTING_FUNCTIONS    1
#define configQUEUE_REGISTRY_SIZE               10
#define configRECORD_STACK_HIGH_ADDRESS         1

#define configASSERT(x)           \
    if ((x) == 0) {               \
        taskDISABLE_INTERRUPTS(); \
        for (;;) {}               \
    }

/* Included API functions */
#define INCLUDE_vTaskPrioritySet                0
#define INCLUDE_vTaskDelete                     0
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_vTaskDelayUntil                 1
#define INCLUDE_uxTaskPriorityGet               0
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_uxTaskGetStackHighWaterMark     1

/* Cortex-M4 NVIC interrupt priority settings */
#define configPRIO_BITS                         __NVIC_PRIO_BITS
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY         7
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY    5
#define configKERNEL_INTERRUPT_PRIORITY \
    ((unsigned char)configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
    ((unsigned char)configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

/* CMSIS handler aliases */
#define vPortSVCHandler                         SVC_Handler
#define xPortPendSVHandler                      PendSV_Handler
#define xPortSysTickHandler                     SysTick_Handler

/* Required by MSDK FreeRTOS-Plus-CLI included via LIB_FREERTOS=1 */
#define configCOMMAND_INT_MAX_OUTPUT_SIZE       1

#endif /* LIVE_FREERTOSCONFIG_H_ */
