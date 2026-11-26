#ifndef __APP_TASKS_H
#define __APP_TASKS_H

#include <stdint.h>

/* 供 Keil Watch 观测的 RTOS 运行状态与双时基计数 */
extern volatile uint32_t g_rtos_tick_cnt;
extern volatile uint32_t g_hal_tick_cnt;
extern volatile uint32_t g_rtos_fsm_hb;
extern volatile uint32_t g_rtos_can_hb;
extern volatile uint32_t g_rtos_mon_hb;

/* 各任务剩余最小栈空间（单位：word = 4字节） */
extern volatile uint32_t g_rtos_hwm_fsm;
extern volatile uint32_t g_rtos_hwm_can;
extern volatile uint32_t g_rtos_hwm_mon;

/* RTOS 异常钩子现场记录（0=正常, 1=Assert, 2=StackOverflow, 3=MallocFailed） */
extern volatile uint32_t g_rtos_fault_flag;
extern volatile const char *g_rtos_assert_file;
extern volatile int g_rtos_assert_line;
extern volatile const char *g_rtos_overflow_task;

void App_RTOS_Start(void);

#endif /* __APP_TASKS_H */
