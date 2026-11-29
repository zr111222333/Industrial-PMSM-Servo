#include "app_tasks.h"
#include "main.h"

#include "FreeRTOS.h"
#include "task.h"

/* 1 = 使用 VOFA+ JustFloat 二进制帧（推荐，省栈/不阻塞）
 * 0 = 临时切回 printf FireWater 文本格式（调试方便，栈占用大/阻塞） 
 */
#define VOFA_USE_JUSTFLOAT      1U
#define VOFA_JUSTFLOAT_CH_NUM   10U     // 10个通道

#if VOFA_USE_JUSTFLOAT
/* 10 个 float (40B) + 4B 帧尾 = 44B，天然 4 字节对齐无 padding */


//第一步：准备一个“打包箱”（定义结构体）
typedef struct
{
    float ch[VOFA_JUSTFLOAT_CH_NUM];// 10个通道，每个4字节，共40字节
    uint8_t tail[4];               // 帧尾，4个字节
}Vofa_JustFloatFrame_t;


//第二步：把数据装进箱子
static void App_VofaSendJustFloat(const float *ch_data)
{
    uint32_t i;
    Vofa_JustFloatFrame_t frame; // 在内存里实例化一个箱子
    for(i=0;i<VOFA_JUSTFLOAT_CH_NUM;i++)
    {
        frame.ch[i]=ch_data[i];// 把要发的10个浮点数，挨个放进箱子的 ch 里
    }

    //第三步：贴上“封条”（填入帧尾）
    /* VOFA+ JustFloat 固定帧尾: IEEE-754 +Inf (小端 00 00 80 7F) */
    frame.tail[0] = 0x00U;
    frame.tail[1] = 0x00U;
    frame.tail[2] = 0x80U;
    frame.tail[3] = 0x7FU;

    //第四步：整箱扔进串口
    HAL_UART_Transmit(&g_uart1_handle,(uint8_t*)&frame,(uint16_t)sizeof(frame), 10U);/* 阻塞超时 10ms */ 
}

#endif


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
// RTOS 断言失败,立即封波并记录出错文件/行号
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

//任务栈溢出,立即封波并记录溢出任务名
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

// 内存分配失败,立即封波并记录故障标志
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

            #if VOFA_USE_JUSTFLOAT
            {
                /* VOFA+ JustFloat 10 通道定义：
                 * I0: Ia (A)           I1: Ib (A)           I2: Ic (A)
                 * I3: 电角度 (rad)      I4: 实际转速 (rpm)    I5: 斜坡给定转速 (rpm)
                 * I6: Id (A)           I7: Iq (A)
                 * I8: 10kHz负载率(%)    I9: 编码器多圈累计位置 (count)
                 */
                float vofa_ch[VOFA_JUSTFLOAT_CH_NUM];
                vofa_ch[0] = I_abc.Ia;
                vofa_ch[1] = I_abc.Ib;
                vofa_ch[2] = I_abc.Ic;
                vofa_ch[3] = encoder_theta;
                vofa_ch[4] = encoder_speed_rpm;
                vofa_ch[5] = g_speed_ref_now_rpm;
                vofa_ch[6] = I_dq.Id;
                vofa_ch[7] = I_dq.Iq;
                vofa_ch[8] = g_fast_load_percent;
                vofa_ch[9] = (float)g_encoder_cnt_total;
                App_VofaSendJustFloat(vofa_ch);
            }
            #else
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
            #endif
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
    //优先级越高数字越大，RTOS 中与中断相反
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
