#include "motor_ctrl.h"

#include "main.h"
#include "motor_safety.h"

#include <stddef.h>

#ifndef MOTOR_EN_Pin
#define MOTOR_EN_Pin       GPIO_PIN_5
#define MOTOR_EN_GPIO_Port GPIOB
#endif

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;

static motor_safety_state_t g_motor_state;
static int16_t g_last_pwm_l = 0;
static int16_t g_last_pwm_r = 0;
static volatile int8_t enc_dir_snapshot[2] = { 0, 0 };

static inline uint32_t motor_irq_save(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static inline void motor_irq_restore(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static inline uint32_t duty_1000_to_ccr(uint16_t duty_1000)
{
    if (duty_1000 > (uint16_t)MOTOR_PWM_CAP) {
        duty_1000 = (uint16_t)MOTOR_PWM_CAP;
    }
    return ((uint32_t)duty_1000 * 4500U) / 1000U;
}

static void apply_zero_hw(void)
{
    HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0U);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 0U);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0U);
}

void motor_ctrl_init(void)
{
    uint32_t pm = motor_irq_save();
    motor_safety_init(&g_motor_state, 1.35f, 1.0f);
    g_last_pwm_l = 0;
    g_last_pwm_r = 0;
    enc_dir_snapshot[0] = 0;
    enc_dir_snapshot[1] = 0;
    motor_irq_restore(pm);

    apply_zero_hw();

    (void)HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    (void)HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
    (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
}

void motor_ctrl_set_cmd_vel(float v, float w)
{
    uint32_t now_ms = HAL_GetTick();
    uint32_t pm = motor_irq_save();
    motor_safety_set_cmd_vel(&g_motor_state, v, w, now_ms);
    motor_irq_restore(pm);
}

void motor_ctrl_set_estop(bool latch)
{
    uint32_t pm = motor_irq_save();
    motor_safety_set_estop(&g_motor_state, latch);
    if (latch) {
        g_last_pwm_l = 0;
        g_last_pwm_r = 0;
        enc_dir_snapshot[0] = 0;
        enc_dir_snapshot[1] = 0;
    }
    motor_irq_restore(pm);

    if (latch) {
        apply_zero_hw();
    }
}

void motor_ctrl_set_agent_connected(bool connected)
{
    uint32_t pm = motor_irq_save();
    motor_safety_set_agent_connected(&g_motor_state, connected);
    if (!connected) {
        g_last_pwm_l = 0;
        g_last_pwm_r = 0;
        enc_dir_snapshot[0] = 0;
        enc_dir_snapshot[1] = 0;
    }
    motor_irq_restore(pm);

    if (!connected) {
        apply_zero_hw();
    }
}

void motor_ctrl_step_10ms(uint32_t now_ms, float gz_rps, bool gyro_ready)
{
    motor_pwm_outputs_t out;

    uint32_t pm = motor_irq_save();
    motor_safety_step(&g_motor_state, now_ms, gz_rps, gyro_ready, &out);
    int8_t dir_l = motor_safety_encoder_dir(&g_motor_state, 0U, now_ms);
    int8_t dir_r = motor_safety_encoder_dir(&g_motor_state, 1U, now_ms);
    g_last_pwm_l = out.signed_pwm_l;
    g_last_pwm_r = out.signed_pwm_r;
    enc_dir_snapshot[0] = dir_l;
    enc_dir_snapshot[1] = dir_r;
    motor_irq_restore(pm);

    if (!out.enable_pb5) {
        apply_zero_hw();
        return;
    }

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, duty_1000_to_ccr(out.l_rpwm_1000));
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, duty_1000_to_ccr(out.l_lpwm_1000));
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, duty_1000_to_ccr(out.r_rpwm_1000));
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, duty_1000_to_ccr(out.r_lpwm_1000));
    HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_SET);
}

void motor_ctrl_get_feedback(int16_t *pwm_l, int16_t *pwm_r)
{
    uint32_t pm = motor_irq_save();
    int16_t l = g_last_pwm_l;
    int16_t r = g_last_pwm_r;
    motor_irq_restore(pm);

    if (pwm_l != NULL) {
        *pwm_l = l;
    }
    if (pwm_r != NULL) {
        *pwm_r = r;
    }
}

int8_t motor_ctrl_get_encoder_dir(uint8_t side)
{
    if (side > 1U) {
        return 0;
    }
    return enc_dir_snapshot[side];
}

void motor_ctrl_force_stop_isr(void)
{
    apply_zero_hw();

    uint32_t pm = motor_irq_save();
    motor_safety_set_estop(&g_motor_state, true);
    g_last_pwm_l = 0;
    g_last_pwm_r = 0;
    enc_dir_snapshot[0] = 0;
    enc_dir_snapshot[1] = 0;
    motor_irq_restore(pm);
}
