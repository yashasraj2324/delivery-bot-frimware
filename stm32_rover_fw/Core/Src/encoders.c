#include "encoders.h"

#include "main.h"
#include "motor_ctrl.h"
#include "motor_safety.h"

#include <stddef.h>

#ifndef ENC_FL_Pin
#define ENC_FL_Pin GPIO_PIN_12
#endif
#ifndef ENC_FR_Pin
#define ENC_FR_Pin GPIO_PIN_13
#endif
#ifndef ENC_RL_Pin
#define ENC_RL_Pin GPIO_PIN_14
#endif
#ifndef ENC_RR_Pin
#define ENC_RR_Pin GPIO_PIN_15
#endif

static volatile int32_t ticks[ENCODER_CH_COUNT] = { 0, 0, 0, 0 };
static uint32_t last_cyccnt[ENCODER_CH_COUNT] = { 0U, 0U, 0U, 0U };

void encoders_init(void)
{
    /* Enable DWT cycle counter before computing initial last_cyccnt offsets. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    uint32_t now = DWT->CYCCNT;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (uint8_t i = 0U; i < ENCODER_CH_COUNT; ++i) {
        ticks[i] = 0;
        last_cyccnt[i] = (uint32_t)(now - (uint32_t)ENC_BLIND_CYCLES);
    }
    __set_PRIMASK(primask);
}

void encoders_exti_callback(uint16_t gpio_pin)
{
    uint8_t ch;
    uint8_t side;

    if (gpio_pin == ENC_FL_Pin) {
        ch = ENCODER_CH_FL;
        side = 0U;
    } else if (gpio_pin == ENC_FR_Pin) {
        ch = ENCODER_CH_FR;
        side = 1U;
    } else if (gpio_pin == ENC_RL_Pin) {
        ch = ENCODER_CH_RL;
        side = 0U;
    } else if (gpio_pin == ENC_RR_Pin) {
        ch = ENCODER_CH_RR;
        side = 1U;
    } else {
        return;
    }

    uint32_t now = DWT->CYCCNT;
    if (encoder_dwt_should_accept(now, &last_cyccnt[ch], (uint32_t)ENC_BLIND_CYCLES)) {
        int8_t dir = motor_ctrl_get_encoder_dir(side);
        ticks[ch] += (int32_t)dir;
    }
}

void encoders_get_ticks(int32_t out_ticks[4])
{
    if (out_ticks == NULL) {
        return;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    out_ticks[0] = ticks[0];
    out_ticks[1] = ticks[1];
    out_ticks[2] = ticks[2];
    out_ticks[3] = ticks[3];
    __set_PRIMASK(primask);
}
