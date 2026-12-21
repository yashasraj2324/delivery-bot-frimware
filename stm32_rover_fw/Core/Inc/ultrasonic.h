#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define US_SENSOR_FRONT     0U
#define US_SENSOR_LEFT      1U
#define US_SENSOR_RIGHT     2U
#define US_SENSOR_COUNT     3U

#define US_POLL_PERIOD_MS   30U
#define US_TRIG_CYCLES_10US 1800U
#define US_TIMEOUT_US       18000U
#define US_MIN_PULSE_US     116U

typedef enum {
    US_IDLE = 0,
    US_WAIT_RISE,
    US_WAIT_FALL,
    US_DONE
} us_echo_state_t;

void ultrasonic_init(void);

bool ultrasonic_step_10ms(uint32_t now_ms,
                          uint8_t *out_ready_idx,
                          float *out_dist_m);

void ultrasonic_exti_callback(uint16_t gpio_pin);

float ultrasonic_get_distance_m(uint8_t idx);

#ifdef __cplusplus
}
#endif

#endif /* ULTRASONIC_H */
