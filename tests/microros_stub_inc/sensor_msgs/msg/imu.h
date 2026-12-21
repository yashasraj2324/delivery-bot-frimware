#ifndef SENSOR_MSGS_MSG_IMU_H_
#define SENSOR_MSGS_MSG_IMU_H_

#include <stdbool.h>
#include <string.h>

#include "geometry_msgs/msg/quaternion.h"
#include "geometry_msgs/msg/vector3.h"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "std_msgs/msg/header.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct sensor_msgs__msg__Imu {
    std_msgs__msg__Header header;
    geometry_msgs__msg__Quaternion orientation;
    double orientation_covariance[9];
    geometry_msgs__msg__Vector3 angular_velocity;
    double angular_velocity_covariance[9];
    geometry_msgs__msg__Vector3 linear_acceleration;
    double linear_acceleration_covariance[9];
} sensor_msgs__msg__Imu;

static inline bool sensor_msgs__msg__Imu__init(sensor_msgs__msg__Imu *msg) {
    if (!msg) {
        return false;
    }
    memset(msg, 0, sizeof(*msg));
    return true;
}

static inline void sensor_msgs__msg__Imu__fini(sensor_msgs__msg__Imu *msg) {
    (void)msg;
}

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_MSGS_MSG_IMU_H_ */
