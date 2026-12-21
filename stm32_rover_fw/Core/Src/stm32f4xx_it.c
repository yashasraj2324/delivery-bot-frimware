#include "main.h"
#include "stm32f4xx_it.h"
#include "FreeRTOS.h"
#include "task.h"
#include "motor_ctrl.h"

extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;
extern UART_HandleTypeDef huart1;
extern TIM_HandleTypeDef htim1;

extern void xPortSysTickHandler(void);

void NMI_Handler(void)
{
  motor_ctrl_force_stop_isr();
  while (1)
  {
  }
}

void HardFault_Handler(void)
{
  motor_ctrl_force_stop_isr();
  while (1)
  {
  }
}

void MemManage_Handler(void)
{
  motor_ctrl_force_stop_isr();
  while (1)
  {
  }
}

void BusFault_Handler(void)
{
  motor_ctrl_force_stop_isr();
  while (1)
  {
  }
}

void UsageFault_Handler(void)
{
  motor_ctrl_force_stop_isr();
  while (1)
  {
  }
}

void DebugMon_Handler(void)
{
}

void SysTick_Handler(void)
{
#if (INCLUDE_xTaskGetSchedulerState == 1)
  if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
  {
    xPortSysTickHandler();
  }
#endif
}

void EXTI9_5_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(US_FRONT_ECHO_Pin);
  HAL_GPIO_EXTI_IRQHandler(US_LEFT_ECHO_Pin);
  HAL_GPIO_EXTI_IRQHandler(US_RIGHT_ECHO_Pin);
}

void TIM1_UP_TIM10_IRQHandler(void)
{
  HAL_TIM_IRQHandler(&htim1);
}

void USART1_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart1);
}

void EXTI15_10_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(ENC_FL_Pin);
  HAL_GPIO_EXTI_IRQHandler(ENC_FR_Pin);
  HAL_GPIO_EXTI_IRQHandler(ENC_RL_Pin);
  HAL_GPIO_EXTI_IRQHandler(ENC_RR_Pin);
}

void DMA2_Stream2_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_usart1_rx);
}

void DMA2_Stream7_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_usart1_tx);
}
