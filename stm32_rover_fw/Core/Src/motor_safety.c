#include "motor_safety.h"

#include <math.h>
#include <stddef.h>

#define MOTOR_PID_KP         140.0f
#define MOTOR_PID_KI         180.0f
#define MOTOR_PID_KD         0.5f
#define MOTOR_PID_DT_S       0.01f
#define MOTOR_PID_INT_CLAMP  250.0f
#define MOTOR_PID_OUT_CLAMP  300.0f
#define MOTOR_TRIM_MIN       0.5f
#define MOTOR_TRIM_MAX       1.5f

static float clamp_f(float val, float lo, float hi)
{
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

static int16_t clamp_pwm(int32_t val)
{
    if (val > (int32_t)MOTOR_PWM_CAP) {
        return (int16_t)MOTOR_PWM_CAP;
    }
    if (val < -(int32_t)MOTOR_PWM_CAP) {
        return (int16_t)(-MOTOR_PWM_CAP);
    }
    return (int16_t)val;
}

static int16_t round_and_clamp_pwm(float val)
{
    if (!isfinite(val)) {
        return 0;
    }
    float clamped = clamp_f(val, -(float)MOTOR_PWM_CAP, (float)MOTOR_PWM_CAP);
    int32_t rounded = (clamped >= 0.0f) ? (int32_t)(clamped + 0.5f)
                                        : (int32_t)(clamped - 0.5f);
    return clamp_pwm(rounded);
}

static int16_t apply_move_deadband(int16_t raw_pwm)
{
    if (raw_pwm == 0) {
        return 0;
    }
    int32_t mag = (raw_pwm > 0) ? (int32_t)raw_pwm : -(int32_t)raw_pwm;
    int32_t scaled = (int32_t)MOTOR_MIN_MOVE_PWM +
                     ((mag * (int32_t)(MOTOR_PWM_CAP - MOTOR_MIN_MOVE_PWM)) / (int32_t)MOTOR_PWM_CAP);
    if (scaled > (int32_t)MOTOR_PWM_CAP) {
        scaled = (int32_t)MOTOR_PWM_CAP;
    }
    return (raw_pwm > 0) ? (int16_t)scaled : (int16_t)(-scaled);
}

static int16_t step_side_pwm(int16_t desired,
                             int16_t *cur_pwm,
                             uint32_t *kick_until_ms,
                             uint32_t now_ms)
{
    int16_t prev = *cur_pwm;
    int32_t diff = (int32_t)desired - (int32_t)prev;
    int32_t next = (int32_t)prev;

    if (diff > (int32_t)MOTOR_SLEW_STEP_MAX) {
        next += (int32_t)MOTOR_SLEW_STEP_MAX;
    } else if (diff < -(int32_t)MOTOR_SLEW_STEP_MAX) {
        next -= (int32_t)MOTOR_SLEW_STEP_MAX;
    } else {
        next = (int32_t)desired;
    }

    int16_t slewed = clamp_pwm(next);
    *cur_pwm = slewed;

    if (prev == 0 && desired != 0) {
        *kick_until_ms = now_ms + (uint32_t)MOTOR_KICKSTART_MS;
    } else if (desired == 0 && slewed == 0) {
        *kick_until_ms = 0U;
    }

    int32_t output = (int32_t)slewed;
    if (desired != 0 && (int32_t)(*kick_until_ms - now_ms) > 0) {
        int32_t sign = (slewed > 0) ? 1 : ((slewed < 0) ? -1 : ((desired > 0) ? 1 : -1));
        output += sign * (int32_t)MOTOR_KICKSTART_BOOST;
    }

    return clamp_pwm(output);
}

static int16_t ramp_to_zero(int16_t cur)
{
    if (cur > (int16_t)MOTOR_STOP_SLEW_STEP) {
        return (int16_t)(cur - (int16_t)MOTOR_STOP_SLEW_STEP);
    }
    if (cur < -(int16_t)MOTOR_STOP_SLEW_STEP) {
        return (int16_t)(cur + (int16_t)MOTOR_STOP_SLEW_STEP);
    }
    return 0;
}

static void split_hbridge(int16_t signed_pwm, uint16_t *rpwm, uint16_t *lpwm)
{
    if (signed_pwm > 0) {
        *rpwm = (uint16_t)signed_pwm;
        *lpwm = 0U;
    } else if (signed_pwm < 0) {
        *rpwm = 0U;
        *lpwm = (uint16_t)(-signed_pwm);
    } else {
        *rpwm = 0U;
        *lpwm = 0U;
    }
}

void motor_safety_init(motor_safety_state_t *st, float trim_l, float trim_r)
{
    if (st == NULL) {
        return;
    }

    st->estop_latched = false;
    st->agent_connected = false;
    st->has_cmd = false;
    st->last_cmd_ms = 0U;
    st->target_v = 0.0f;
    st->target_w = 0.0f;
    st->trim_l = isfinite(trim_l) ? clamp_f(trim_l, MOTOR_TRIM_MIN, MOTOR_TRIM_MAX) : 1.0f;
    st->trim_r = isfinite(trim_r) ? clamp_f(trim_r, MOTOR_TRIM_MIN, MOTOR_TRIM_MAX) : 1.0f;
    st->cur_pwm_l = 0;
    st->cur_pwm_r = 0;
    st->kick_until_ms_l = 0U;
    st->kick_until_ms_r = 0U;
    st->last_nonzero_dir[0] = 0;
    st->last_nonzero_dir[1] = 0;
    st->last_nonzero_ms[0] = 0U;
    st->last_nonzero_ms[1] = 0U;
    st->pid_integral = 0.0f;
    st->pid_prev_err = 0.0f;
}

void motor_safety_set_cmd_vel(motor_safety_state_t *st,
                              float v_mps,
                              float w_rps,
                              uint32_t now_ms)
{
    if (st == NULL) {
        return;
    }

    float clean_v = isfinite(v_mps)
                        ? clamp_f(v_mps, -ROVER_MAX_LINEAR_MPS, ROVER_MAX_LINEAR_MPS)
                        : 0.0f;
    float clean_w = isfinite(w_rps)
                        ? clamp_f(w_rps, -ROVER_MAX_ANGULAR_RPS, ROVER_MAX_ANGULAR_RPS)
                        : 0.0f;

    st->target_v = clean_v;
    st->target_w = clean_w;
    st->last_cmd_ms = now_ms;
    st->has_cmd = true;
}

void motor_safety_set_estop(motor_safety_state_t *st, bool latch)
{
    if (st == NULL) {
        return;
    }

    st->estop_latched = latch;
    st->target_v = 0.0f;
    st->target_w = 0.0f;
    st->has_cmd = false;
    st->pid_integral = 0.0f;
    st->pid_prev_err = 0.0f;

    if (latch) {
        st->cur_pwm_l = 0;
        st->cur_pwm_r = 0;
        st->kick_until_ms_l = 0U;
        st->kick_until_ms_r = 0U;
    }
}

void motor_safety_set_agent_connected(motor_safety_state_t *st, bool connected)
{
    if (st == NULL) {
        return;
    }

    st->agent_connected = connected;
    if (!connected) {
        st->has_cmd = false;
        st->target_v = 0.0f;
        st->target_w = 0.0f;
        st->pid_integral = 0.0f;
        st->pid_prev_err = 0.0f;
    }
}

void motor_safety_step(motor_safety_state_t *st,
                       uint32_t now_ms,
                       float gyro_gz_rps,
                       bool gyro_ready,
                       motor_pwm_outputs_t *out)
{
    if (st == NULL || out == NULL) {
        return;
    }

    bool wd_expired = !st->has_cmd ||
                      ((uint32_t)(now_ms - st->last_cmd_ms) > (uint32_t)MOTOR_WATCHDOG_MS);

    if (st->estop_latched || !st->agent_connected || wd_expired) {
        st->cur_pwm_l = 0;
        st->cur_pwm_r = 0;
        st->kick_until_ms_l = 0U;
        st->kick_until_ms_r = 0U;
        st->pid_integral = 0.0f;
        st->pid_prev_err = 0.0f;

        out->signed_pwm_l = 0;
        out->signed_pwm_r = 0;
        out->l_rpwm_1000 = 0U;
        out->l_lpwm_1000 = 0U;
        out->r_rpwm_1000 = 0U;
        out->r_lpwm_1000 = 0U;
        out->enable_pb5 = false;
        return;
    }

    /* Explicit stop command: cut fast, never kick, drop the gyro PID state. */
    if (fabsf(st->target_v) < MOTOR_STOP_CMD_EPS && fabsf(st->target_w) < MOTOR_STOP_CMD_EPS) {
        st->pid_integral = 0.0f;
        st->pid_prev_err = 0.0f;
        st->kick_until_ms_l = 0U;
        st->kick_until_ms_r = 0U;
        st->cur_pwm_l = ramp_to_zero(st->cur_pwm_l);
        st->cur_pwm_r = ramp_to_zero(st->cur_pwm_r);

        out->signed_pwm_l = st->cur_pwm_l;
        out->signed_pwm_r = st->cur_pwm_r;
        split_hbridge(st->cur_pwm_l, &out->l_rpwm_1000, &out->l_lpwm_1000);
        split_hbridge(st->cur_pwm_r, &out->r_rpwm_1000, &out->r_lpwm_1000);
        out->enable_pb5 = true;

        if (st->cur_pwm_l != 0) {
            st->last_nonzero_dir[0] = (st->cur_pwm_l > 0) ? 1 : -1;
            st->last_nonzero_ms[0] = now_ms;
        }
        if (st->cur_pwm_r != 0) {
            st->last_nonzero_dir[1] = (st->cur_pwm_r > 0) ? 1 : -1;
            st->last_nonzero_ms[1] = now_ms;
        }
        return;
    }

    float half_track = ROVER_TRACK_WIDTH_M * 0.5f;
    float turn_vel = st->target_w * half_track * MOTOR_TURN_GAIN;
    float v_l = st->target_v - turn_vel;
    float v_r = st->target_v + turn_vel;

    float desired_l_f = (v_l / ROVER_MAX_LINEAR_MPS) * (float)MOTOR_PWM_CAP * st->trim_l;
    float desired_r_f = (v_r / ROVER_MAX_LINEAR_MPS) * (float)MOTOR_PWM_CAP * st->trim_r;

    if (gyro_ready && isfinite(gyro_gz_rps) &&
        (fabsf(st->target_v) > 0.02f || fabsf(st->target_w) > 0.02f)) {
        float err = st->target_w - gyro_gz_rps;
        st->pid_integral = clamp_f(st->pid_integral + (MOTOR_PID_KI * err * MOTOR_PID_DT_S),
                                   -MOTOR_PID_INT_CLAMP,
                                   MOTOR_PID_INT_CLAMP);
        float deriv = (err - st->pid_prev_err) / MOTOR_PID_DT_S;
        st->pid_prev_err = err;

        float pid_corr = clamp_f((MOTOR_PID_KP * err) + st->pid_integral + (MOTOR_PID_KD * deriv),
                                 -MOTOR_PID_OUT_CLAMP,
                                 MOTOR_PID_OUT_CLAMP);
        desired_l_f -= pid_corr;
        desired_r_f += pid_corr;
    } else {
        st->pid_integral = 0.0f;
        st->pid_prev_err = 0.0f;
    }

    int16_t desired_l = apply_move_deadband(round_and_clamp_pwm(desired_l_f));
    int16_t desired_r = apply_move_deadband(round_and_clamp_pwm(desired_r_f));

    int16_t out_l = step_side_pwm(desired_l, &st->cur_pwm_l, &st->kick_until_ms_l, now_ms);
    int16_t out_r = step_side_pwm(desired_r, &st->cur_pwm_r, &st->kick_until_ms_r, now_ms);

    out->signed_pwm_l = out_l;
    out->signed_pwm_r = out_r;
    split_hbridge(out_l, &out->l_rpwm_1000, &out->l_lpwm_1000);
    split_hbridge(out_r, &out->r_rpwm_1000, &out->r_lpwm_1000);
    out->enable_pb5 = true;

    if (out_l != 0) {
        st->last_nonzero_dir[0] = (out_l > 0) ? 1 : -1;
        st->last_nonzero_ms[0] = now_ms;
    }
    if (out_r != 0) {
        st->last_nonzero_dir[1] = (out_r > 0) ? 1 : -1;
        st->last_nonzero_ms[1] = now_ms;
    }
}

int8_t motor_safety_encoder_dir(const motor_safety_state_t *st,
                                uint8_t side,
                                uint32_t now_ms)
{
    if (st == NULL || side > 1U) {
        return 0;
    }

    int16_t cur = (side == 0U) ? st->cur_pwm_l : st->cur_pwm_r;
    if (cur > 0) {
        return 1;
    }
    if (cur < 0) {
        return -1;
    }

    if (st->last_nonzero_dir[side] != 0 &&
        (uint32_t)(now_ms - st->last_nonzero_ms[side]) <= (uint32_t)ENC_COAST_WINDOW_MS) {
        return st->last_nonzero_dir[side];
    }

    return 0;
}

bool encoder_dwt_should_accept(uint32_t now_cyccnt,
                               uint32_t *last_cyccnt,
                               uint32_t min_cycles)
{
    if (last_cyccnt == NULL) {
        return false;
    }

    if ((uint32_t)(now_cyccnt - *last_cyccnt) >= min_cycles) {
        *last_cyccnt = now_cyccnt;
        return true;
    }

    return false;
}
