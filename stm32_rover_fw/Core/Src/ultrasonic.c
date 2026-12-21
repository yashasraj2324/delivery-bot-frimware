#include "ultrasonic.h"

#include "main.h"

#include <math.h>
#include <stddef.h>

#ifndef US_FRONT_TRIG_Pin
#define US_FRONT_TRIG_Pin       GPIO_PIN_8
#define US_FRONT_TRIG_GPIO_Port GPIOA
#endif
#ifndef US_FRONT_ECHO_Pin
#define US_FRONT_ECHO_Pin       GPIO_PIN_6
#define US_FRONT_ECHO_GPIO_Port GPIOB
#endif

#ifndef US_LEFT_TRIG_Pin
#define US_LEFT_TRIG_Pin        GPIO_PIN_6
#define US_LEFT_TRIG_GPIO_Port  GPIOA
#endif
#ifndef US_LEFT_ECHO_Pin
#define US_LEFT_ECHO_Pin        GPIO_PIN_7
#define US_LEFT_ECHO_GPIO_Port  GPIOA
#endif

#ifndef US_RIGHT_TRIG_Pin
#define US_RIGHT_TRIG_Pin       GPIO_PIN_6
#define US_RIGHT_TRIG_GPIO_Port GPIOC
#endif
#ifndef US_RIGHT_ECHO_Pin
#define US_RIGHT_ECHO_Pin       GPIO_PIN_8
#define US_RIGHT_ECHO_GPIO_Port GPIOC
#endif

typedef struct {
    GPIO_TypeDef *trig_port;
    uint16_t trig_pin;
    GPIO_TypeDef *echo_port;
    uint16_t echo_pin;
} us_pin_map_t;

static const us_pin_map_t s_us_pins[US_SENSOR_COUNT] = {
    { US_FRONT_TRIG_GPIO_Port, US_FRONT_TRIG_Pin, US_FRONT_ECHO_GPIO_Port, US_FRONT_ECHO_Pin },
    { US_LEFT_TRIG_GPIO_Port,  US_LEFT_TRIG_Pin,  US_LEFT_ECHO_GPIO_Port,  US_LEFT_ECHO_Pin  },
    { US_RIGHT_TRIG_GPIO_Port, US_RIGHT_TRIG_Pin, US_RIGHT_ECHO_GPIO_Port, US_RIGHT_ECHO_Pin }
};

static volatile us_echo_state_t echo_state = US_IDLE;
static volatile uint32_t rise_cyccnt = 0U;
static volatile uint32_t fall_cyccnt = 0U;
static volatile float dist_m[US_SENSOR_COUNT] = { INFINITY, INFINITY, INFINITY };
static volatile uint8_t active_idx = 0U;

static uint8_t s_tick_div = 0U;
static bool s_started = false;

static void trigger_sensor(uint8_t idx)
{
    const us_pin_map_t *cfg = &s_us_pins[idx];

    echo_state = US_WAIT_RISE;
    HAL_GPIO_WritePin(cfg->trig_port, cfg->trig_pin, GPIO_PIN_SET);
    uint32_t start = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - start) < US_TRIG_CYCLES_10US) {
        /* Busy wait 10 us (1800 cycles @ 180 MHz) */
    }
    HAL_GPIO_WritePin(cfg->trig_port, cfg->trig_pin, GPIO_PIN_RESET);
}

void ultrasonic_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    for (uint8_t i = 0U; i < US_SENSOR_COUNT; ++i) {
        HAL_GPIO_WritePin(s_us_pins[i].trig_port, s_us_pins[i].trig_pin, GPIO_PIN_RESET);
        dist_m[i] = INFINITY;
    }

    echo_state = US_IDLE;
    rise_cyccnt = 0U;
    fall_cyccnt = 0U;
    active_idx = 0U;
    s_tick_div = 0U;
    s_started = false;
}

bool ultrasonic_step_10ms(uint32_t now_ms,
                          uint8_t *out_ready_idx,
                          float *out_dist_m)
{
    (void)now_ms;

    if (!s_started) {
        s_started = true;
        s_tick_div = 0U;
        active_idx = 0U;
        trigger_sensor(active_idx);
        return false;
    }

    s_tick_div++;
    if (s_tick_div < 3U) {
        return false;
    }
    s_tick_div = 0U;

    uint8_t finished_idx = active_idx;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (echo_state != US_DONE) {
        dist_m[finished_idx] = INFINITY;
    }
    float finished_dist = dist_m[finished_idx];
    echo_state = US_IDLE;
    __set_PRIMASK(primask);

    if (out_ready_idx != NULL) {
        *out_ready_idx = finished_idx;
    }
    if (out_dist_m != NULL) {
        *out_dist_m = finished_dist;
    }

    active_idx = (uint8_t)((finished_idx + 1U) % US_SENSOR_COUNT);
    trigger_sensor(active_idx);

    return true;
}

void ultrasonic_exti_callback(uint16_t gpio_pin)
{
    uint8_t idx = active_idx;
    if (idx >= US_SENSOR_COUNT) {
        return;
    }

    const us_pin_map_t *cfg = &s_us_pins[idx];
    if (gpio_pin != cfg->echo_pin) {
        return;
    }

    GPIO_PinState level = HAL_GPIO_ReadPin(cfg->echo_port, cfg->echo_pin);
    if (level == GPIO_PIN_SET && echo_state == US_WAIT_RISE) {
        rise_cyccnt = DWT->CYCCNT;
        echo_state = US_WAIT_FALL;
    } else if (level == GPIO_PIN_RESET && echo_state == US_WAIT_FALL) {
        fall_cyccnt = DWT->CYCCNT;
        uint32_t pulse_us = (uint32_t)(fall_cyccnt - rise_cyccnt) / 180U;
        if (pulse_us > US_TIMEOUT_US || pulse_us < US_MIN_PULSE_US) {
            dist_m[idx] = INFINITY;
        } else {
            dist_m[idx] = (float)pulse_us * 0.0001715f;
        }
        echo_state = US_DONE;
    }
}

float ultrasonic_get_distance_m(uint8_t idx)
{
    if (idx >= US_SENSOR_COUNT) {
        return INFINITY;
    }
    return dist_m[idx];
}
