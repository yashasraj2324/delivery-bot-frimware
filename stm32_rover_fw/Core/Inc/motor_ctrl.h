#ifndef MOTOR_CTRL_H
#define MOTOR_CTRL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void motor_ctrl_init(void);

void motor_ctrl_set_cmd_vel(float v, float w);

void motor_ctrl_set_estop(bool latch);

void motor_ctrl_set_agent_connected(bool connected);

void motor_ctrl_step_10ms(uint32_t now_ms, float gz_rps, bool gyro_ready);

void motor_ctrl_get_feedback(int16_t *pwm_l, int16_t *pwm_r);

int8_t motor_ctrl_get_encoder_dir(uint8_t side);

void motor_ctrl_force_stop_isr(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_CTRL_H */
