#include "mpu6050.h"

#include "main.h"

#include <math.h>
#include <stddef.h>

#define MPU6050_REG_SMPLRT_DIV   0x19U
#define MPU6050_REG_CONFIG       0x1AU
#define MPU6050_REG_GYRO_CONFIG  0x1BU
#define MPU6050_REG_ACCEL_CONFIG 0x1CU
#define MPU6050_REG_ACCEL_XOUT_H 0x3BU
#define MPU6050_REG_PWR_MGMT_1   0x6BU

#define MPU6050_GRAVITY_MPS2     9.80665f
#define MPU6050_ACCEL_LSB_PER_G  8192.0f
#define MPU6050_GYRO_LSB_PER_DPS 65.5f
#define MPU6050_DEG_TO_RAD       0.0174532925f
#define MPU6050_VAR_WIN_LEN      20U

static I2C_HandleTypeDef *s_hi2c = NULL;

static bool s_imu_healthy = false;
static bool s_calibrated = false;
static uint32_t s_i2c_err_count = 0U;
static uint32_t s_consec_err_count = 0U;

static uint16_t s_cal_count = 0U;
static float s_cal_sum_ax = 0.0f;
static float s_cal_sum_ay = 0.0f;
static float s_cal_sum_gz = 0.0f;

static float s_b_ax = 0.0f;
static float s_b_ay = 0.0f;
static float s_b_gz = 0.0f;
static float s_latest_gz_rps = 0.0f;

static float s_amag_ring[MPU6050_VAR_WIN_LEN];
static uint8_t s_amag_idx = 0U;
static uint8_t s_amag_count = 0U;
static bool s_zupt_active = false;
static uint32_t s_zupt_start_ms = 0U;

static bool s_decim_has_first = false;
static mpu6050_sample_t s_decim_first;

static bool mpu6050_write_reg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(hi2c,
                             (uint16_t)MPU6050_I2C_ADDR,
                             (uint16_t)reg,
                             I2C_MEMADD_SIZE_8BIT,
                             &val,
                             1U,
                             MPU6050_I2C_TIMEOUT_MS) == HAL_OK;
}

static bool mpu6050_configure(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == NULL) {
        return false;
    }
    if (!mpu6050_write_reg(hi2c, MPU6050_REG_PWR_MGMT_1, 0x01U)) {
        return false;
    }
    if (!mpu6050_write_reg(hi2c, MPU6050_REG_SMPLRT_DIV, 0x09U)) {
        return false;
    }
    if (!mpu6050_write_reg(hi2c, MPU6050_REG_CONFIG, 0x03U)) {
        return false;
    }
    if (!mpu6050_write_reg(hi2c, MPU6050_REG_GYRO_CONFIG, 0x08U)) {
        return false;
    }
    if (!mpu6050_write_reg(hi2c, MPU6050_REG_ACCEL_CONFIG, 0x08U)) {
        return false;
    }
    return true;
}

static void mpu6050_i2c_delay(void)
{
    for (volatile uint32_t i = 0U; i < 400U; ++i) {
        __NOP();
    }
}

/* A reset mid-transfer can leave the slave holding SDA low. Clock SCL by hand
 * (up to 9 pulses) until it releases SDA, then send a STOP. PB8 = SCL, PB9 = SDA. */
static void mpu6050_unstick_bus(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
    mpu6050_i2c_delay();

    for (uint8_t i = 0U; i < 9U; ++i) {
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_SET) {
            break;
        }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
        mpu6050_i2c_delay();
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
        mpu6050_i2c_delay();
    }

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
    mpu6050_i2c_delay();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
    mpu6050_i2c_delay();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    mpu6050_i2c_delay();

    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_8 | GPIO_PIN_9);
}

static void mpu6050_recover_i2c(void)
{
    if (s_hi2c == NULL) {
        return;
    }

    (void)HAL_I2C_DeInit(s_hi2c);
    if (s_hi2c->Instance == I2C1) {
        mpu6050_unstick_bus();
        __HAL_RCC_I2C1_FORCE_RESET();
        __NOP();
        __NOP();
        __NOP();
        __NOP();
        __HAL_RCC_I2C1_RELEASE_RESET();
    }
    (void)HAL_I2C_Init(s_hi2c);
    (void)mpu6050_configure(s_hi2c);
}

static float mpu6050_update_accel_var(float ax, float ay, float az, bool *out_ready)
{
    float mag = sqrtf((ax * ax) + (ay * ay) + (az * az));
    s_amag_ring[s_amag_idx] = mag;
    s_amag_idx = (uint8_t)((s_amag_idx + 1U) % MPU6050_VAR_WIN_LEN);
    if (s_amag_count < MPU6050_VAR_WIN_LEN) {
        s_amag_count++;
    }

    if (s_amag_count < MPU6050_VAR_WIN_LEN) {
        *out_ready = false;
        return 0.0f;
    }

    float sum = 0.0f;
    for (uint8_t i = 0U; i < MPU6050_VAR_WIN_LEN; ++i) {
        sum += s_amag_ring[i];
    }
    float mean = sum / (float)MPU6050_VAR_WIN_LEN;

    float var_sum = 0.0f;
    for (uint8_t i = 0U; i < MPU6050_VAR_WIN_LEN; ++i) {
        float d = s_amag_ring[i] - mean;
        var_sum += d * d;
    }

    *out_ready = true;
    return var_sum / (float)MPU6050_VAR_WIN_LEN;
}

bool mpu6050_init(I2C_HandleTypeDef *hi2c)
{
    s_hi2c = hi2c;
    s_imu_healthy = false;
    s_calibrated = false;
    s_i2c_err_count = 0U;
    s_consec_err_count = 0U;

    s_cal_count = 0U;
    s_cal_sum_ax = 0.0f;
    s_cal_sum_ay = 0.0f;
    s_cal_sum_gz = 0.0f;

    s_b_ax = 0.0f;
    s_b_ay = 0.0f;
    s_b_gz = 0.0f;
    s_latest_gz_rps = 0.0f;

    s_amag_idx = 0U;
    s_amag_count = 0U;
    s_zupt_active = false;
    s_zupt_start_ms = 0U;
    s_decim_has_first = false;

    if (s_hi2c == NULL) {
        return false;
    }

    if ((s_hi2c->Instance == I2C1) && (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_RESET)) {
        mpu6050_recover_i2c();
    }

    bool ok = mpu6050_configure(s_hi2c);
    s_imu_healthy = ok;
    return ok;
}

bool mpu6050_step_100hz(uint32_t now_ms,
                        int16_t pwm_l,
                        int16_t pwm_r,
                        mpu6050_sample_t *out_50hz_sample,
                        float *out_100hz_gz_rps)
{
    if (s_hi2c == NULL) {
        s_latest_gz_rps = 0.0f;
        if (out_100hz_gz_rps != NULL) {
            *out_100hz_gz_rps = 0.0f;
        }
        return false;
    }

    uint8_t raw[14];
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(s_hi2c,
                                            (uint16_t)MPU6050_I2C_ADDR,
                                            (uint16_t)MPU6050_REG_ACCEL_XOUT_H,
                                            I2C_MEMADD_SIZE_8BIT,
                                            raw,
                                            (uint16_t)sizeof(raw),
                                            MPU6050_I2C_TIMEOUT_MS);

    if (st != HAL_OK) {
        s_i2c_err_count++;
        s_consec_err_count++;
        if (s_consec_err_count >= MPU6050_CONSEC_ERR_RECOVERY) {
            s_imu_healthy = false;
            s_consec_err_count = 0U;
            mpu6050_recover_i2c();
        }
        s_latest_gz_rps = 0.0f;
        if (out_100hz_gz_rps != NULL) {
            *out_100hz_gz_rps = 0.0f;
        }
        return false;
    }

    s_consec_err_count = 0U;
    s_imu_healthy = true;

    int16_t ax_raw = (int16_t)(((uint16_t)raw[0] << 8U) | raw[1]);
    int16_t ay_raw = (int16_t)(((uint16_t)raw[2] << 8U) | raw[3]);
    int16_t az_raw = (int16_t)(((uint16_t)raw[4] << 8U) | raw[5]);
    int16_t gx_raw = (int16_t)(((uint16_t)raw[8] << 8U) | raw[9]);
    int16_t gy_raw = (int16_t)(((uint16_t)raw[10] << 8U) | raw[11]);
    int16_t gz_raw = (int16_t)(((uint16_t)raw[12] << 8U) | raw[13]);

    const float accel_scale = MPU6050_GRAVITY_MPS2 / MPU6050_ACCEL_LSB_PER_G;
    const float gyro_scale = MPU6050_DEG_TO_RAD / MPU6050_GYRO_LSB_PER_DPS;

    float ax_si = (float)ax_raw * accel_scale;
    float ay_si = (float)ay_raw * accel_scale;
    float az_si = (float)az_raw * accel_scale;
    float gx_si = (float)gx_raw * gyro_scale;
    float gy_si = (float)gy_raw * gyro_scale;
    float gz_si = (float)gz_raw * gyro_scale;

    if (!s_calibrated) {
        s_cal_sum_ax += ax_si;
        s_cal_sum_ay += ay_si;
        s_cal_sum_gz += gz_si;
        s_cal_count++;
        if (s_cal_count >= MPU6050_BOOT_CAL_SAMPLES) {
            s_b_ax = s_cal_sum_ax / (float)MPU6050_BOOT_CAL_SAMPLES;
            s_b_ay = s_cal_sum_ay / (float)MPU6050_BOOT_CAL_SAMPLES;
            s_b_gz = s_cal_sum_gz / (float)MPU6050_BOOT_CAL_SAMPLES;
            s_calibrated = true;
        }
    }

    mpu6050_sample_t cur;
    cur.ax = s_calibrated ? (ax_si - s_b_ax) : ax_si;
    cur.ay = s_calibrated ? (ay_si - s_b_ay) : ay_si;
    cur.az = az_si;
    cur.gx = gx_si;
    cur.gy = gy_si;
    cur.gz = s_calibrated ? (gz_si - s_b_gz) : 0.0f;

    bool var_ready = false;
    float acc_var = mpu6050_update_accel_var(cur.ax, cur.ay, cur.az, &var_ready);

    if (s_calibrated && pwm_l == 0 && pwm_r == 0 && var_ready &&
        acc_var < MPU6050_ZUPT_VAR_THRESH) {
        if (!s_zupt_active) {
            s_zupt_active = true;
            s_zupt_start_ms = now_ms;
        } else if ((uint32_t)(now_ms - s_zupt_start_ms) > MPU6050_ZUPT_MIN_MS) {
            s_b_gz = ((1.0f - MPU6050_ZUPT_EMA_ALPHA) * s_b_gz) +
                     (MPU6050_ZUPT_EMA_ALPHA * gz_si);
            cur.gz = 0.0f;
        }
    } else {
        s_zupt_active = false;
    }

    s_latest_gz_rps = s_calibrated ? cur.gz : 0.0f;
    if (out_100hz_gz_rps != NULL) {
        *out_100hz_gz_rps = s_latest_gz_rps;
    }

    if (!s_decim_has_first) {
        s_decim_first = cur;
        s_decim_has_first = true;
        return false;
    }

    s_decim_has_first = false;
    if (out_50hz_sample != NULL) {
        out_50hz_sample->ax = 0.5f * (s_decim_first.ax + cur.ax);
        out_50hz_sample->ay = 0.5f * (s_decim_first.ay + cur.ay);
        out_50hz_sample->az = 0.5f * (s_decim_first.az + cur.az);
        out_50hz_sample->gx = 0.5f * (s_decim_first.gx + cur.gx);
        out_50hz_sample->gy = 0.5f * (s_decim_first.gy + cur.gy);
        out_50hz_sample->gz = 0.5f * (s_decim_first.gz + cur.gz);
    }

    return true;
}

bool mpu6050_is_calibrated(void)
{
    return s_calibrated;
}

bool mpu6050_is_healthy(void)
{
    return s_imu_healthy;
}

uint32_t mpu6050_get_i2c_errors(void)
{
    return s_i2c_err_count;
}

float mpu6050_get_latest_gz_rps(void)
{
    return s_latest_gz_rps;
}
