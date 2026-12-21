#ifndef UROS_APP_H
#define UROS_APP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float ax;
    float ay;
    float az;
    float gx;
    float gy;
    float gz;
    int32_t ticks[4];
    int16_t pwm_l;
    int16_t pwm_r;
    uint32_t seq;
} uros_sensor_snapshot_t;

void uros_app_update_sensors(const uros_sensor_snapshot_t *snap);
void uros_app_notify_range(uint8_t sensor_idx, float range_m);
void uros_app_run(void);

#ifdef __cplusplus
}
#endif

#endif /* UROS_APP_H */
