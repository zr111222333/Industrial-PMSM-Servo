#include "Motor_State.h"

/* 当前电机状态，主循环与 ADC 中断都会访问 */
volatile Motor_State g_motor_state = motor_state_idle;
volatile Motor_ControlMode g_motor_control_mode = motor_control_encoder;
volatile float g_foc_elec_angle = 0.0f;

static volatile uint32_t state_tick = 0U;                     /* 进入新状态的时间戳 */
static volatile uint8_t state_entry = 1U;                     /* 标记新状态首次进入 */
static volatile Motor_State s_previous_state = motor_state_idle;

/* 判断当前是不是第一次进入某个状态（无 __disable_irq，避免屏蔽 Pri=1~3 硬实时中断） */
static uint8_t Motor_TakeStateEntry(Motor_State expected_state)
{
    if ((g_motor_state == expected_state) && (state_entry != 0U))
    {
        state_entry = 0U;
        __DMB();
        /* 若在清 entry 瞬间被高优先级故障中断切入 FAULT，立即恢复 entry 标志并返回 0 */
        if (g_motor_state != expected_state)
        {
            state_entry = 1U;
            return 0U;
        }
        return 1U;
    }
    return 0U;
}

/* 状态机初始化 */
void Motor_StateInit(void)
{
    g_motor_state = motor_state_idle;
    g_motor_control_mode = motor_control_encoder;
    state_entry = 1U;
    state_tick = HAL_GetTick();
    s_previous_state = motor_state_idle;
    g_foc_elec_angle = 0.0f;
}

/*
 * @brief 只负责切换状态（严禁调用 __disable_irq 屏蔽硬实时中断）：
 *   1. IDLE：关闭功率桥（保持 CH4 采样）
 *   2. CURRENT_OFFSET：等待停机电流衰减后按 g_adc_seq 采集 50 个新样本零偏
 *   3. ALIGN：施加固定 d 轴电流对齐转子并校准编码器电角度零偏
 *   4. ENCODER_RUN：编码器有感 FOC 闭环运行
 *   5. FAULT：故障锁存封波（高优先级中断可直接调用，始终优先）
 */
void Motor_SetState(Motor_State state)
{
    Motor_State old_state = g_motor_state;

    if (state == motor_state_fault)
    {
        if (old_state != motor_state_fault)
        {
            s_previous_state = old_state;
            state_tick = HAL_GetTick();
            state_entry = 1U;
            __DMB();
            g_motor_state = motor_state_fault;
        }
        return;
    }

    /* 故障状态锁存，只有重新执行 Motor_StateInit 后才能离开 */
    if ((state == old_state) ||
        (old_state == motor_state_fault) ||
        (g_protect.Fault != Fault_NONE))
    {
        return;
    }

    s_previous_state = old_state;
    state_tick = HAL_GetTick();
    state_entry = 1U;
    __DMB();
    g_motor_state = state;
    __DMB();

    /* 二次核验：若切换瞬间被高优先级故障中断抢占，立即回落到故障态 */
    if (g_protect.Fault != Fault_NONE)
    {
        state_entry = 1U;
        __DMB();
        g_motor_state = motor_state_fault;
    }
}

Motor_State Motor_GetState(void)
{
    return g_motor_state;
}

uint8_t Motor_SetControlMode(Motor_ControlMode mode)
{
    if ((mode != motor_control_encoder) || (g_protect.Fault != Fault_NONE))
    {
        return 0U;
    }
    g_motor_control_mode = mode;
    return 1U;
}

Motor_ControlMode Motor_GetControlMode(void)
{
    return g_motor_control_mode;
}

/*
 * @brief 1ms 低频状态机任务（裸机基线版，后续由 FreeRTOS Task_ServoFSM 接管）
 */
void Motor_StateTask_1ms(void)
{
    switch (g_motor_state)
    {
        /* 空闲状态 */
        case motor_state_idle:
        {
            if (Motor_TakeStateEntry(motor_state_idle) != 0U)
            {
                PMSM_PWM_Duty_Set(0U, 0U, 0U);
                PMSM_PWM_Stop();
                foc_input.Id_ref = 0.0f;
                foc_input.Iq_ref = 0.0f;
                PID_Init(&g_current_pid_Id, I_Kp, I_Ki, I_Kd, I_Kb, I_OutMax, I_OutMin);
                PID_Init(&g_current_pid_Iq, I_Kp, I_Ki, I_Kd, I_Kb, I_OutMax, I_OutMin);
            }
            break;
        }

        /* 电流零偏校准 */
        case motor_state_current_offset:
        {
            if (Motor_TakeStateEntry(motor_state_current_offset) != 0U)
            {
                /* 关闭功率桥，保持 CH4 触发 ADC 注入采样 */
                PMSM_PWM_Stop();
                PMSM_ADC_Trigger_Start();
                state_tick = HAL_GetTick();
            }
            /* 等待停机残余电流衰减 */
            if ((HAL_GetTick() - state_tick) >= 200U)
            {
                Motor_ADC_Get_Current_Offset();
                /* 零偏校准完成，进入 d 轴转子对齐 */
                Motor_SetState(motor_state_align);
            }
            break;
        }

        /* d 轴转子对齐状态 */
        case motor_state_align:
        {
            if (Motor_TakeStateEntry(motor_state_align) != 0U)
            {
                PID_Init(&g_current_pid_Id, I_Kp, I_Ki, I_Kd, I_Kb, I_OutMax, I_OutMin);
                PID_Init(&g_current_pid_Iq, I_Kp, I_Ki, I_Kd, I_Kb, I_OutMax, I_OutMin);
                if ((g_motor_state == motor_state_align) && (g_protect.Fault == Fault_NONE))
                {
                    foc_input.Id_ref = Align_Id;
                    foc_input.Iq_ref = 0.0f;
                    PMSM_PWM_Duty_Set(0U, 0U, 0U);
                    PMSM_PWM_Start();
                    state_tick = HAL_GetTick();
                }
                else
                {
                    foc_input.Id_ref = 0.0f;
                    foc_input.Iq_ref = 0.0f;
                }
            }
            /* 等待转子对齐完成 */
            if ((g_motor_state == motor_state_align) && ((HAL_GetTick() - state_tick) >= Align_Time_ms))
            {
                /* 记录当前位置对应的编码器电角度零偏 */
                Encoder_ElecAngle(Encoder_elec_angel_calibrate);
                foc_input.Id_ref = 0.0f;
                foc_input.Iq_ref = 0.0f;
                PID_Init(&g_current_pid_Id, I_Kp, I_Ki, I_Kd, I_Kb, I_OutMax, I_OutMin);
                PID_Init(&g_current_pid_Iq, I_Kp, I_Ki, I_Kd, I_Kb, I_OutMax, I_OutMin);
                /* 对齐完成后直接切入纯编码器有感闭环 */
                Motor_SetState(motor_state_encoder_run);
            }
            break;
        }

        /* 编码器有感 FOC 闭环运行 */
        case motor_state_encoder_run:
        {
            if (Motor_TakeStateEntry(motor_state_encoder_run) != 0U)
            {
                foc_input.Id_ref = 0.0f;
                foc_input.Iq_ref = 0.0f;
                PID_Init(&g_speed_pid, S_Kp, S_Ki, S_Kd, S_Kb, S_OutMax, S_OutMin);
                g_speed_pid.SetPoint = 0.0f;
            }
            break;
        }

        /* 故障锁存 */
        case motor_state_fault:
        {
            if (Motor_TakeStateEntry(motor_state_fault) != 0U)
            {
                foc_input.Id_ref = 0.0f;
                foc_input.Iq_ref = 0.0f;
                PMSM_PWM_Duty_Set(0U, 0U, 0U);
                PMSM_PWM_Stop();
            }
            break;
        }

        default:
        {
            Motor_SetState(motor_state_fault);
            break;
        }
    }
}

/*
 * @brief 10kHz 快速电流环控制入口（纯编码器基线版）
 */
void Motor_FastControlISR(void)
{
    Motor_State state = g_motor_state;

    if (g_protect.Fault != Fault_NONE)
    {
        return;
    }

    if (state == motor_state_align)
    {
        g_foc_elec_angle = 0.0f;
        Foc_Run_Theta(g_foc_elec_angle);
    }
    else if (state == motor_state_encoder_run)
    {
        g_foc_elec_angle = Encoder_ElecAngle(Encoder_elec_angel_read);
        Foc_Run_Theta(g_foc_elec_angle);
    }
}
