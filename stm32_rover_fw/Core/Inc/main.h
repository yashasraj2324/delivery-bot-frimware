#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);
void Error_Handler(void);

/* ST-LINK VCP (USART2) */
#define USART_TX_Pin              GPIO_PIN_2
#define USART_TX_GPIO_Port        GPIOA
#define USART_RX_Pin              GPIO_PIN_3
#define USART_RX_GPIO_Port        GPIOA

/* SWD Debug */
#define TMS_Pin                   GPIO_PIN_13
#define TMS_GPIO_Port             GPIOA
#define TCK_Pin                   GPIO_PIN_14
#define TCK_GPIO_Port             GPIOA

/* BTS7960 Shared Enable (Active HIGH, Reset LOW) */
#define MOTOR_EN_Pin              GPIO_PIN_5
#define MOTOR_EN_GPIO_Port        GPIOB

/* HC-SR04 Ultrasonic Sensors */
#define US_FRONT_TRIG_Pin         GPIO_PIN_8
#define US_FRONT_TRIG_GPIO_Port   GPIOA
#define US_FRONT_ECHO_Pin         GPIO_PIN_6
#define US_FRONT_ECHO_GPIO_Port   GPIOB
#define US_FRONT_ECHO_EXTI_IRQn   EXTI9_5_IRQn

#define US_LEFT_TRIG_Pin          GPIO_PIN_6
#define US_LEFT_TRIG_GPIO_Port    GPIOA
#define US_LEFT_ECHO_Pin          GPIO_PIN_7
#define US_LEFT_ECHO_GPIO_Port    GPIOA
#define US_LEFT_ECHO_EXTI_IRQn    EXTI9_5_IRQn

#define US_RIGHT_TRIG_Pin         GPIO_PIN_6
#define US_RIGHT_TRIG_GPIO_Port   GPIOC
#define US_RIGHT_ECHO_Pin         GPIO_PIN_8
#define US_RIGHT_ECHO_GPIO_Port   GPIOC
#define US_RIGHT_ECHO_EXTI_IRQn   EXTI9_5_IRQn

/* 4x LM393 Optical Wheel Encoders */
#define ENC_FL_Pin                GPIO_PIN_12
#define ENC_FL_GPIO_Port          GPIOB
#define ENC_FL_EXTI_IRQn          EXTI15_10_IRQn

#define ENC_FR_Pin                GPIO_PIN_13
#define ENC_FR_GPIO_Port          GPIOB
#define ENC_FR_EXTI_IRQn          EXTI15_10_IRQn

#define ENC_RL_Pin                GPIO_PIN_14
#define ENC_RL_GPIO_Port          GPIOB
#define ENC_RL_EXTI_IRQn          EXTI15_10_IRQn

#define ENC_RR_Pin                GPIO_PIN_15
#define ENC_RR_GPIO_Port          GPIOB
#define ENC_RR_EXTI_IRQn          EXTI15_10_IRQn

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
