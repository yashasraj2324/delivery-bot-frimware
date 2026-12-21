#ifndef MPU6050_H
#define MPU6050_H

#include "stm32f4xx_hal.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MPU6050_I2C_ADDR            (0x68U << 1U) /* 0xD0 */
#define MPU6050_I2C_TIMEOUT_MS      5U
#define MPU6050_BOOT_CAL_SAMPLES    200U
#define MPU6050_CONSEC_ERR_RECOVERY 5U
#define MPU6050_ZUPT_MIN_MS         200U
#define MPU6050_ZUPT_VAR_THRESH     0.02f
#define MPU6050_ZUPT_EMA_ALPHA      0.005f

typedef struct {
    float ax;
    float ay;
    float az;
    float gx;
    float gy;
    float gz;
} mpu6050_sample_t;

bool mpu6050_init(I2C_HandleTypeDef *hi2c);

bool mpu6050_step_100hz(uint32_t now_ms,
                        int16_t pwm_l,
                        int16_t pwm_r,
                        mpu6050_sample_t *out_50hz_sample,
                        float *out_100hz_gz_rps);

bool mpu6050_is_calibrated(void);

bool mpu6050_is_healthy(void);

uint32_t mpu6050_get_i2c_errors(void);

float mpu6050_get_latest_gz_rps(void);

#ifdef __cplusplus
}
#endif

#endif /* MPU6050_H */
