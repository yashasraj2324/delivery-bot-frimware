/**
  ******************************************************************************
  * @file    stm32f4xx_hal_timebase_tim.c
  * @brief   HAL time base based on TIM1 (SysTick reserved for FreeRTOS).
  ******************************************************************************
  */

#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_tim.h"

TIM_HandleTypeDef htim1;

HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority)
{
  RCC_ClkInitTypeDef clkconfig;
  uint32_t uwTimclock = 0U;
  uint32_t uwPrescalerValue = 0U;
  uint32_t pFLatency;

  HAL_NVIC_SetPriority(TIM1_UP_TIM10_IRQn, TickPriority, 0U);
  HAL_NVIC_EnableIRQ(TIM1_UP_TIM10_IRQn);

  __HAL_RCC_TIM1_CLK_ENABLE();

  HAL_RCC_GetClockConfig(&clkconfig, &pFLatency);

  if (clkconfig.APB2CLKDivider == RCC_HCLK_DIV1)
  {
    uwTimclock = HAL_RCC_GetPCLK2Freq();
  }
  else
  {
    uwTimclock = 2U * HAL_RCC_GetPCLK2Freq();
  }

  /* 1 MHz counter clock -> 1 ms period (ARR = 999) */
  uwPrescalerValue = (uint32_t)((uwTimclock / 1000000U) - 1U);

  htim1.Instance = TIM1;
  htim1.Init.Period = (1000000U / 1000U) - 1U;
  htim1.Init.Prescaler = uwPrescalerValue;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.RepetitionCounter = 0U;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  if (HAL_TIM_Base_Init(&htim1) == HAL_OK)
  {
    return HAL_TIM_Base_Start_IT(&htim1);
  }

  return HAL_ERROR;
}

void HAL_SuspendTick(void)
{
  __HAL_TIM_DISABLE_IT(&htim1, TIM_IT_UPDATE);
}

void HAL_ResumeTick(void)
{
  __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_UPDATE);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM1)
  {
    HAL_IncTick();
  }
}
