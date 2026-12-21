#ifndef ENCODERS_H
#define ENCODERS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ENCODER_CH_FL    0U
#define ENCODER_CH_FR    1U
#define ENCODER_CH_RL    2U
#define ENCODER_CH_RR    3U
#define ENCODER_CH_COUNT 4U

void encoders_init(void);

void encoders_exti_callback(uint16_t gpio_pin);

void encoders_get_ticks(int32_t out_ticks[4]);

#ifdef __cplusplus
}
#endif

#endif /* ENCODERS_H */
