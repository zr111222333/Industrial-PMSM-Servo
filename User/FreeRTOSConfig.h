#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/* 仅 C 编译阶段引入，避免被汇编文件误包含 */
#if defined(__ICCARM__) || defined(__CC_ARM) || defined(__GNUC__)
    #include <stdint.h>
    extern uint32_t SystemCoreClock;
    /* 断言失败安全停机钩子（在 app_tasks.c 中实现：立即拉低 PF10 封波并锁存文件名/行号） */
    extern void vApplicationAssertFailed(const char *file, int line);
#endif

/* ========================= 1. 调度器核心参数 ========================= */
#define configUSE_PREEMPTION                        1   /* 抢占式调度 */
#define configUSE_PORT_OPTIMISED_TASK_SELECTION     1   /* 启用 Cortex-M4 硬件 CLZ 指令 O(1) 选任务 */
#define configUSE_TICKLESS_IDLE                     0   /* 伺服实时系统禁止低功耗停拍 */
#define configCPU_CLOCK_HZ                          ( SystemCoreClock ) /* 168MHz */
#define configTICK_RATE_HZ                          ( ( TickType_t ) 1000 ) /* 1ms 节拍 */
#define configMAX_PRIORITIES                        ( 8 ) /* 优先级 0~7，够用且就绪表极小 */
#define configMINIMAL_STACK_SIZE                    ( ( uint16_t ) 128 ) /* 128字 = 512字节 */
#define configMAX_TASK_NAME_LEN                     ( 16 )
#define configUSE_16_BIT_TICKS                      0   /* 32位 Tick，M4 上天然原子读 */
#define configIDLE_SHOULD_YIELD                     1
#define configUSE_TIME_SLICING                      1

/* ========================= 2. 内存分配配置 =========================== */
#define configSUPPORT_STATIC_ALLOCATION             0
#define configSUPPORT_DYNAMIC_ALLOCATION            1
/* F407 主 SRAM 128KB，当前裸机 ZI 仅 3.3KB；给 32KB 堆空间绰绰有余 */
#define configTOTAL_HEAP_SIZE                       ( ( size_t ) ( 32 * 1024 ) )

/* ========================= 3. 同步机制与软件定时器 =================== */
#define configUSE_TASK_NOTIFICATIONS                1
#define configUSE_MUTEXES                           1
#define configUSE_RECURSIVE_MUTEXES                 0
#define configUSE_COUNTING_SEMAPHORES               1
#define configQUEUE_REGISTRY_SIZE                   8
#define configUSE_TIMERS                            0   /* 不启用软件定时器，省去 Tmr Svc 任务 */

/* ========================= 4. 安全钩子与调试监控（面试亮点） ========= */
#define configUSE_IDLE_HOOK                         0
#define configUSE_TICK_HOOK                         0
#define configCHECK_FOR_STACK_OVERFLOW              2   /* 方法2：检测栈尾魔数被踩，需实现钩子并安全封波 */
#define configUSE_MALLOC_FAILED_HOOK                1   /* 堆分配失败钩子，需实现并安全封波 */
#define configGENERATE_RUN_TIME_STATS               0
#define configUSE_TRACE_FACILITY                    1   /* 允许查询任务状态与栈高水位 */

/* ========================= 5. 裁剪的 API 函数 ======================== */
#define INCLUDE_vTaskPrioritySet                    0
#define INCLUDE_uxTaskPriorityGet                   1
#define INCLUDE_vTaskDelete                         0
#define INCLUDE_vTaskSuspend                        1
#define INCLUDE_vTaskDelayUntil                     1   /* 周期任务精确节拍（FSM/Monitor必用） */
#define INCLUDE_vTaskDelay                          1
#define INCLUDE_xTaskGetSchedulerState              1
#define INCLUDE_xTaskGetCurrentTaskHandle           1
#define INCLUDE_uxTaskGetStackHighWaterMark         1   /* 第3周输出各任务栈高水位报告必用 */

/* ========================= 6. NVIC 硬实时中断隔离（最核心！） ======== */
#ifdef __NVIC_PRIO_BITS
    #define configPRIO_BITS                         __NVIC_PRIO_BITS
#else
    #define configPRIO_BITS                         4   /* STM32F407 固定 4 位抢占优先级 */
#endif

/* FreeRTOS 内核自身（PendSV / SysTick）设为最低优先级 15 */
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY         15
/*
 * 关键红线：BASEPRI 屏蔽阈值设为 5！
 * - 抢占优先级 1~4（ADC=1, TIM6=2, EXTI9_5=3）：绝对不受 RTOS 临界区屏蔽，严禁调 FromISR API
 * - 抢占优先级 5~15（TIM7=5, CAN1_RX0/SCE=6, SysTick/PendSV=15）：归 RTOS 管辖，可调 FromISR API
 */
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY    5

#define configKERNEL_INTERRUPT_PRIORITY         ( configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS) )
#define configMAX_SYSCALL_INTERRUPT_PRIORITY    ( configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS) )

/* 断言保护：一旦发生优先级错配（如高优先级中断误调 FromISR）立刻安全封波并定格现场 */
#define configASSERT( x )   if( ( x ) == 0 ) { vApplicationAssertFailed( __FILE__, __LINE__ ); }

/* ========================= 7. 三大异常向量接管 ======================= */
/* 移植时需同步删除 User/stm32f4xx_it.c 中的 SVC_Handler / PendSV_Handler / SysTick_Handler */
#define vPortSVCHandler     SVC_Handler
#define xPortPendSVHandler  PendSV_Handler
#define xPortSysTickHandler SysTick_Handler

#endif /* FREERTOS_CONFIG_H */