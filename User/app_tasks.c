#include "app_tasks.h"
#include "main.h"

#include "FreeRTOS.h"
#include "task.h"

/* ========================= Watch 调试观测变量 ========================= */
volatile uint32_t g_rtos_tick_cnt = 0U;
volatile uint32_t g_hal_tick_cnt = 0U;
volatile uint32_t g_rtos_fsm_hb = 0U;
volatile uint32_t g_rtos_can_hb = 0U;
volatile uint32_t g_rtos_mon_hb = 0U;

volatile uint32_t g_rtos_hwm_fsm = 0U;
volatile uint32_t g_rtos_hwm_can = 0U;
volatile uint32_t g_rtos_hwm_mon = 0U;

volatile uint32_t g_rtos_fault_flag = 0U;
volatile const char *g_rtos_assert_file = NULL;
volatile int g_rtos_assert_line = 0;
volatile const char *g_rtos_overflow_task = NULL;

static TaskHandle_t s_task_fsm_handle = NULL;
static TaskHandle_t s_task_can_handle = NULL;
static TaskHandle_t s_task_mon_handle = NULL;

/* ========================= 紧急安全封波辅助 =========================== */
static void App_EmergencyPowerOff(void)
{
    foc_input.Id_ref = 0.0f;
    foc_input.Iq_ref = 0.0f;
    PMSM_PWM_Duty_Set(0U, 0U, 0U);
    PMSM_PWM_Stop();
}

/* ========================= FreeRTOS 安全钩子 ========================== */
void vApplicationAssertFailed(const char *file, int line)
{
    App_EmergencyPowerOff();
    g_rtos_assert_file = file;
    g_rtos_assert_line = line;
    g_rtos_fault_flag = 1U;
    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    App_EmergencyPowerOff();
    g_rtos_overflow_task = pcTaskName;
    g_rtos_fault_flag = 2U;
    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}

void vApplicationMallocFailedHook(void)
{
    App_EmergencyPowerOff();
    g_rtos_fault_flag = 3U;
    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}

/* ========================= 3 个核心业务任务 =========================== */

/* 1. 伺服状态机任务（最高业务优先级，2ms 精确周期） */
static void Task_ServoFSM(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
    (void)pvParameters;

    for (;;)
    {
        Motor_StateTask_1ms();
        g_rtos_fsm_hb++;
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2));
    }
}

/* 2. CAN 通信任务（次高优先级，1ms 周期；后续升级为队列事件阻塞等待） */
static void Task_CAN(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
    (void)pvParameters;

    for (;;)
    {
        Motor_CAN_Task_1ms();
        g_rtos_can_hb++;
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1));
    }
}

/* 3. 监控与本地交互任务（低优先级，10ms 周期：按键消抖 + VOFA 输出 + 栈水位监测） */
static void Task_Monitor(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t hwm_div = 0U;
    (void)pvParameters;

    for (;;)
    {
        uint8_t key_value = key_scan(0);
        float speed = 0.0f;

        if (key_value == KEY0_PRES)
        {
            if (Motor_GetState() == motor_state_idle)
            {
                Motor_SetState(motor_state_current_offset);
                Motor_CAN_NotifyLocalControl();
            }
        }
        else if (key_value == KEY1_PRES)
        {
            if (Motor_GetState() == motor_state_encoder_run)
            {
                speed = g_speed_ref_rpm + 50.0f;
                if (speed > 2700.0f)
                {
                    speed = 2700.0f;
                }
                else if (speed < -2700.0f)
                {
                    speed = -2700.0f;
                }
                Motor_SetSpeedRef(speed);
                Motor_CAN_NotifyLocalControl();
            }
        }
        else if (key_value == KEY2_PRES)
        {
            if (Motor_GetState() == motor_state_encoder_run)
            {
                speed = g_speed_ref_rpm - 50.0f;
                if (speed > 2700.0f)
                {
                    speed = 2700.0f;
                }
                else if (speed < -2700.0f)
                {
                    speed = -2700.0f;
                }
                Motor_SetSpeedRef(speed);
                Motor_CAN_NotifyLocalControl();
            }
        }

        /* 刷新双时基与 10kHz 负载率快照 */
        g_rtos_tick_cnt = (uint32_t)xTaskGetTickCount();
        g_hal_tick_cnt = HAL_GetTick();

        {
            float encoder_theta = g_encoder_elec_angle;
            float encoder_speed_rpm = g_motor_speed;
            Motor_State state_snapshot = Motor_GetState();
            uint32_t fast_period_cycles = SystemCoreClock / 10000U;
            uint32_t fast_cycles_snapshot = g_fast_cycles;
            uint32_t fast_cycles_max_snapshot = g_fast_cycles_max;

            if (fast_period_cycles != 0U)
            {
                g_fast_load_percent = (float)fast_cycles_snapshot * 100.0f / (float)fast_period_cycles;
                g_fast_load_max_percent = (float)fast_cycles_max_snapshot * 100.0f / (float)fast_period_cycles;
            }
            else
            {
                g_fast_load_percent = 0.0f;
                g_fast_load_max_percent = 0.0f;
            }

            printf("%.3f,%.3f,%.3f,%.3f,%.4f,%.2f,%.2f,%.3f,%.3f,%.2f,%.2f,%u,%u,%ld\r\n",
                   I_abc.Ia,
                   I_abc.Ib,
                   I_abc.Ic,
                   (I_abc.Ia + I_abc.Ib + I_abc.Ic),
                   encoder_theta,
                   encoder_speed_rpm,
                   g_speed_ref_now_rpm,
                   I_dq.Id,
                   I_dq.Iq,
                   g_fast_load_percent,
                   g_fast_load_max_percent,
                   (unsigned int)state_snapshot,
                   (unsigned int)g_protect.Fault,
                   (long)g_encoder_cnt_total);
        }

        /* 每 500ms 刷新一次任务栈高水位，方便 Watch 监控 */
        if (++hwm_div >= 50U)
        {
            hwm_div = 0U;
            if (s_task_fsm_handle != NULL)
            {
                g_rtos_hwm_fsm = (uint32_t)uxTaskGetStackHighWaterMark(s_task_fsm_handle);
            }
            if (s_task_can_handle != NULL)
            {
                g_rtos_hwm_can = (uint32_t)uxTaskGetStackHighWaterMark(s_task_can_handle);
            }
            g_rtos_hwm_mon = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
        }

        g_rtos_mon_hb++;
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
    }
}

/* ========================= 创建任务并启动调度器 ======================= */
void App_RTOS_Start(void)
{
    BaseType_t ret;

    ret = xTaskCreate(Task_ServoFSM, "ServoFSM", 256U, NULL, tskIDLE_PRIORITY + 4U, &s_task_fsm_handle);
    configASSERT(ret == pdPASS);

    ret = xTaskCreate(Task_CAN, "CAN", 256U, NULL, tskIDLE_PRIORITY + 3U, &s_task_can_handle);
    configASSERT(ret == pdPASS);

    /* Monitor 任务暂保留 printf 浮点输出，栈给足 512 words (2KB) 防爆栈 */
    ret = xTaskCreate(Task_Monitor, "Monitor", 512U, NULL, tskIDLE_PRIORITY + 1U, &s_task_mon_handle);
    configASSERT(ret == pdPASS);

    vTaskStartScheduler();

    /* 正常永不执行到这里 */
    App_EmergencyPowerOff();
    for (;;)
    {
    }
}
