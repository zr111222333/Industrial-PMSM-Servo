#include "stm32f4xx_hal.h"

TIM_HandleTypeDef htim7;

/**
 * @brief  使用 TIM7 替代 SysTick 作为 HAL 库 1ms 时基，避免与 FreeRTOS SysTick 冲突
 * @note   由 HAL_Init() 和 HAL_RCC_ClockConfig() 自动调用，动态适配当前 APB1 定时器时钟
 */
HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority)
{
    RCC_ClkInitTypeDef clkconfig;
    uint32_t uwTimclock = 0U;
    uint32_t uwPrescalerValue = 0U;
    uint32_t pFLatency = 0U;

    /* 配置 TIM7 中断优先级（GROUP_4 下固定设在 RTOS 可管理区间，如 Pri=5） */
    if (TickPriority < (1UL << __NVIC_PRIO_BITS))
    {
        HAL_NVIC_SetPriority(TIM7_IRQn, TickPriority, 0U);
        HAL_NVIC_EnableIRQ(TIM7_IRQn);
        uwTickPrio = TickPriority;
    }
    else
    {
        return HAL_ERROR;
    }

    __HAL_RCC_TIM7_CLK_ENABLE();

    HAL_RCC_GetClockConfig(&clkconfig, &pFLatency);
    uwTimclock = HAL_RCC_GetPCLK1Freq();
    if (clkconfig.APB1CLKDivider != RCC_HCLK_DIV1)
    {
        uwTimclock *= 2U;
    }

    /* 分频到 1MHz，周期 1000 -> 1kHz (1ms) */
    uwPrescalerValue = (uint32_t)((uwTimclock / 1000000U) - 1U);

    htim7.Instance = TIM7;
    htim7.Init.Period = (1000000U / 1000U) - 1U;
    htim7.Init.Prescaler = uwPrescalerValue;
    htim7.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&htim7) == HAL_OK)
    {
        return HAL_TIM_Base_Start_IT(&htim7);
    }

    return HAL_ERROR;
}

void HAL_SuspendTick(void)
{
    __HAL_TIM_DISABLE_IT(&htim7, TIM_IT_UPDATE);
}

void HAL_ResumeTick(void)
{
    __HAL_TIM_ENABLE_IT(&htim7, TIM_IT_UPDATE);
}

void TIM7_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim7);
}
