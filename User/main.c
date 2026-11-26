#include "./main.h"
#include "./app_tasks.h"

static void DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

int main(void)
{
    HAL_Init();                              /* 初始化HAL库（NVIC_PRIORITYGROUP_4 + TIM7 1ms时基） */
    sys_stm32_clock_init(336, 8, 2, 7);      /* 设置时钟,168Mhz（自动重新按84MHz APB1刷新TIM7时基） */
    DWT_Init();                              /* 启动CPU周期计数器 */
    usart_init(115200);                      /* 串口仅发送模式 115200（VOFA+） */
    led_init();                              /* 初始化LED */
    key_init();                              /* 初始化按键（10ms周期非阻塞消抖） */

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

    /* 3. 启动硬实时后台采样与外环（功率桥仍关断，仅启动 CH4 保持 10kHz ADC 采样） */
    Motor_ADC_Start();
    PMSM_ADC_Trigger_Start();                /* 关桥状态下即保持 10kHz 注入采样 */
    Encoder_Start();
    Motor_CAN_Start();
    SpeedLoop_TIM6_Start();

    /* 4. 初始保持停机空闲态，随后启动 FreeRTOS 调度器 */
    Motor_SetState(motor_state_idle);
    App_RTOS_Start();

    while (1)
    {
    }
}
