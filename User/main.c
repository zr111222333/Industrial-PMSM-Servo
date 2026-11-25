#include "./main.h"

static void DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

int main(void)
{
    HAL_Init();                              /* 初始化HAL库（已切换为 NVIC_PRIORITYGROUP_4） */
    sys_stm32_clock_init(336, 8, 2, 7);      /* 设置时钟,168Mhz */
    DWT_Init();                              /* 启动CPU周期计数器 */
    delay_init(168);                         /* 延时初始化（裸机基线阶段暂留，移植FreeRTOS时移除） */
    usart_init(115200);                      /* 串口初始化为115200 */
    led_init();                              /* 初始化LED */
    key_init();                              /* 初始化按键 */

    /* 1. 全部硬件初始化，不开启功率桥 */
    PMSM_TIM_Init();                         /* TIM1三相PWM、死区、CH4 ADC触发通道 */
    Motor_ADC_Init();                        /* ADC1/2/3注入同步 + 规则组循环DMA(无中断) */
    Encoder_Init();                          /* TIM3 AB编码器 + PE6 Z相中断 */
    Motor_CAN_Init();                        /* CAN1 500kbps */
    SpeedLoop_TIM6_Init();                   /* TIM6 1kHz 周期中断 */

    /* 2. 全部软件初始化 */
    PID_Init(&g_current_pid_Id, I_Kp, I_Ki, I_Kd, I_Kb, I_OutMax, I_OutMin);
    PID_Init(&g_current_pid_Iq, I_Kp, I_Ki, I_Kd, I_Kb, I_OutMax, I_OutMin);
    PID_Init(&g_speed_pid, S_Kp, S_Ki, S_Kd, S_Kb, S_OutMax, S_OutMin);
    Foc_Init();
    Motor_Protect_Init();
    Motor_StateInit();

    /* 3. 启动后台采样与周期任务（功率桥仍关断，仅启动 CH4 保持 10kHz ADC 采样） */
    Motor_ADC_Start();
    PMSM_ADC_Trigger_Start();                /* 关桥状态下即保持 10kHz 注入采样，便于核验 g_adc_seq */
    Encoder_Start();
    Motor_CAN_Start();
    SpeedLoop_TIM6_Start();

    /* 4. 启动纯编码器状态机 */
    Motor_SetState(motor_state_idle);
    uint32_t state_task_tick = HAL_GetTick();
    uint32_t vofa_output_tick = state_task_tick;

    while (1)
    {
        uint8_t key_value = key_scan(0);
        float speed = 0.0f;

        if (key_value == 1)                  /* KEY0：从空闲启动（零偏校准 -> d轴对齐 -> 编码器闭环） */
        {
            if (Motor_GetState() == motor_state_idle)
            {
                Motor_SetState(motor_state_current_offset);
                Motor_CAN_NotifyLocalControl();
            }
        }
        else if (key_value == 2)             /* KEY1：加速 +50 rpm */
        {
            if (Motor_GetState() == motor_state_encoder_run)
            {
                speed = g_speed_ref_rpm + 50.0f;
                if (speed > 2700.0f)
                    speed = 2700.0f;
                else if (speed < -2700.0f)
                    speed = -2700.0f;
                Motor_SetSpeedRef(speed);
                Motor_CAN_NotifyLocalControl();
            }
        }
        else if (key_value == 3)             /* KEY2：减速 -50 rpm */
        {
            if (Motor_GetState() == motor_state_encoder_run)
            {
                speed = g_speed_ref_rpm - 50.0f;
                if (speed > 2700.0f)
                    speed = 2700.0f;
                else if (speed < -2700.0f)
                    speed = -2700.0f;
                Motor_SetSpeedRef(speed);
                Motor_CAN_NotifyLocalControl();
            }
        }

        uint32_t now_tick = HAL_GetTick();
        if ((now_tick - state_task_tick) >= 1U)
        {
            state_task_tick = now_tick;
            Motor_CAN_Task_1ms();
            Motor_StateTask_1ms();
        }

        /*
         * VOFA FireWater（约 100Hz，纯编码器基线监测）
         * 状态值：0空闲、1零偏、2对齐、3编码器闭环、4故障。
         */
        if ((now_tick - vofa_output_tick) >= 10U)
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

            vofa_output_tick = now_tick;

            printf("%.4f,%.2f,%.2f,%.3f,%.3f,%.2f,%.2f,%u,%u,%ld\r\n",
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
    }
}
