/*
 * 纯编码器 200Hz 速度闭环（TIM6 1kHz 周期中断，5 分频执行速度环）
 */
#include "PMSM.h"

volatile float g_motor_speed = 0.0f;           /* 编码器计算的机械转速 (rpm) */
volatile float g_PMSM_Speed_NowUse_rpm = 0.0f; /* 当前速度环实际使用的反馈转速 (rpm) */
volatile float g_speed_ref_rpm = 200.0f;       /* 最终目标速度 (rpm) */
volatile float g_speed_ref_now_rpm = 0.0f;     /* 斜坡后的当前速度给定 (rpm) */
static Motor_State s_last_speed_loop_state = motor_state_idle;

TIM_HandleTypeDef htim6;

/* 正反转过零时清除速度 PI 历史，防止原方向积分继续输出 */
static void Motor_SpeedPid_ClearForReverse(void)
{
    g_speed_pid.Error = 0.0f;
    g_speed_pid.Error_Last = 0.0f;
    g_speed_pid.Error_Sum = 0.0f;
    g_speed_pid.Output_raw = 0.0f;
    g_speed_pid.Output = 0.0f;
    foc_input.Iq_ref = 0.0f;
}

/* 阶梯斜坡更新目标转速，反转过零时清积分 */
static void Motor_SpeedRefRamp_Update(void)
{
    float speed_ref_before = g_speed_ref_now_rpm;
    if (g_speed_ref_now_rpm < g_speed_ref_rpm)
    {
        g_speed_ref_now_rpm += SPEED_REF_RAMP_STEP_RPM;
        if (g_speed_ref_now_rpm > g_speed_ref_rpm)
        {
            g_speed_ref_now_rpm = g_speed_ref_rpm;
        }
    }
    else if (g_speed_ref_now_rpm > g_speed_ref_rpm)
    {
        g_speed_ref_now_rpm -= SPEED_REF_RAMP_STEP_RPM;
        if (g_speed_ref_now_rpm < g_speed_ref_rpm)
        {
            g_speed_ref_now_rpm = g_speed_ref_rpm;
        }
    }

    if (((speed_ref_before > 0.0f) && (g_speed_ref_now_rpm < 0.0f)) ||
        ((speed_ref_before < 0.0f) && (g_speed_ref_now_rpm > 0.0f)))
    {
        g_speed_ref_now_rpm = 0.0f;
    }

    if ((speed_ref_before != 0.0f) && (g_speed_ref_now_rpm == 0.0f))
    {
        Motor_SpeedPid_ClearForReverse();
    }
}

void Motor_SetSpeedRef(float speed_ref_rpm)
{
    g_speed_ref_rpm = speed_ref_rpm;
}

void Motor_SetDirection(uint8_t dir)
{
    float speed_abs = fabsf(g_speed_ref_rpm);
    g_speed_ref_rpm = (dir == CCW) ? -speed_abs : speed_abs;
}

/* TIM6: 1kHz 周期中断，用于编码器多圈累计、200Hz 速度环和 1kHz 保护 */
void SpeedLoop_TIM6_Init(void)
{
    __HAL_RCC_TIM6_CLK_ENABLE();
    htim6.Instance = TIM6;
    htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    htim6.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim6.Init.Period = 1000 - 1; /* 1MHz / 1000 = 1kHz = 1ms */
    htim6.Init.Prescaler = 83;    /* 84MHz / 84 = 1MHz */
    htim6.Init.RepetitionCounter = 0;
    HAL_TIM_Base_Init(&htim6);

    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 2, 0); /* GROUP_4下抢占优先级2，低于ADC电流环 */
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
}

void TIM6_DAC_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim6);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    static uint8_t speed_loop_cnt = 0U;

    if (htim->Instance == TIM6)
    {
        Encoder_CNT_Update_MultiTurn();

        speed_loop_cnt++;
        /* 每 5ms 计算速度并运行一次速度环 (200Hz 基线) */
        if (speed_loop_cnt >= 5U)
        {
            Motor_State control_state;

            speed_loop_cnt = 0U;
            g_motor_speed = Encoder_Speed() / (2.0f * PI) * 60.0f;
            g_PMSM_Speed_NowUse_rpm = g_motor_speed;
            control_state = Motor_GetState();

            if (control_state == motor_state_encoder_run)
            {
                /* 首次从对齐态切入闭环时从 0 rpm 起步斜坡，避免转矩冲击 */
                if (s_last_speed_loop_state != motor_state_encoder_run)
                {
                    g_speed_ref_now_rpm = 0.0f;
                    Motor_SpeedPid_ClearForReverse();
                    s_last_speed_loop_state = motor_state_encoder_run;
                }

                Motor_SpeedRefRamp_Update();

                if (g_speed_ref_now_rpm > 0.0f)
                {
                    foc_input.Dir = CW;
                }
                else if (g_speed_ref_now_rpm < 0.0f)
                {
                    foc_input.Dir = CCW;
                }

                g_speed_pid.SetPoint = g_speed_ref_now_rpm;
                foc_input.Id_ref = 0.0f;
                foc_input.Iq_ref = PID_Ctrl(&g_speed_pid, g_PMSM_Speed_NowUse_rpm);
            }
            else
            {
                s_last_speed_loop_state = control_state;
                g_speed_ref_now_rpm = 0.0f;
            }
        }

        /* 1kHz 周期保护检测 */
        Motor_Protect_Check();
    }
    else if (htim->Instance == TIM7)
    {
        /* TIM7 专用 HAL 1ms 时基 */
        HAL_IncTick();
    }
}

void SpeedLoop_TIM6_Start(void)
{
    HAL_TIM_Base_Start_IT(&htim6);
}
