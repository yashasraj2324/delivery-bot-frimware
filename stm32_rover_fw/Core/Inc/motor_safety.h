#ifndef MOTOR_SAFETY_H
#define MOTOR_SAFETY_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_PWM_SCALE_MAX   1000
#define MOTOR_PWM_CAP         950
#define MOTOR_MIN_MOVE_PWM    480
#define MOTOR_TURN_GAIN       2.0f
#define MOTOR_SLEW_STEP_MAX   55
#define MOTOR_KICKSTART_BOOST 180
#define MOTOR_KICKSTART_MS    120U
/* Stop (target_v == target_w == 0): ramp to 0 this many PWM counts per 10 ms
 * step (950 -> 0 in <= 4 steps), no kickstart, PID cleared. */
#define MOTOR_STOP_SLEW_STEP  300
#define MOTOR_STOP_CMD_EPS    0.005f
#define MOTOR_WATCHDOG_MS     500U

#define ROVER_TRACK_WIDTH_M   0.190f
#define ROVER_MAX_LINEAR_MPS  0.55f
#define ROVER_MAX_ANGULAR_RPS 3.00f

#define ENC_BLIND_CYCLES      360000U
#define ENC_COAST_WINDOW_MS   200U

typedef struct {
    bool estop_latched;
    bool agent_connected;
    bool has_cmd;
    uint32_t last_cmd_ms;
    float target_v;
    float target_w;
    float trim_l;
    float trim_r;
    int16_t cur_pwm_l;
    int16_t cur_pwm_r;
    uint32_t kick_until_ms_l;
    uint32_t kick_until_ms_r;
    int8_t last_nonzero_dir[2];
    uint32_t last_nonzero_ms[2];
    float pid_integral;
    float pid_prev_err;
} motor_safety_state_t;

typedef struct {
    int16_t signed_pwm_l;
    int16_t signed_pwm_r;
    uint16_t l_rpwm_1000;
    uint16_t l_lpwm_1000;
    uint16_t r_rpwm_1000;
    uint16_t r_lpwm_1000;
    bool enable_pb5;
} motor_pwm_outputs_t;

void motor_safety_init(motor_safety_state_t *st, float trim_l, float trim_r);

void motor_safety_set_cmd_vel(motor_safety_state_t *st,
                              float v_mps,
                              float w_rps,
                              uint32_t now_ms);

void motor_safety_set_estop(motor_safety_state_t *st, bool latch);

void motor_safety_set_agent_connected(motor_safety_state_t *st, bool connected);

void motor_safety_step(motor_safety_state_t *st,
                       uint32_t now_ms,
                       float gyro_gz_rps,
                       bool gyro_ready,
                       motor_pwm_outputs_t *out);

int8_t motor_safety_encoder_dir(const motor_safety_state_t *st,
                                uint8_t side,
                                uint32_t now_ms);

bool encoder_dwt_should_accept(uint32_t now_cyccnt,
                               uint32_t *last_cyccnt,
                               uint32_t min_cycles);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_SAFETY_H */
