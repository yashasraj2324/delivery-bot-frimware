#ifndef SENSOR_MSGS_MSG_RANGE_H_
#define SENSOR_MSGS_MSG_RANGE_H_

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "rosidl_runtime_c/message_type_support_struct.h"
#include "std_msgs/msg/header.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
    sensor_msgs__msg__Range__ULTRASOUND = 0,
    sensor_msgs__msg__Range__INFRARED = 1
};

typedef struct sensor_msgs__msg__Range {
    std_msgs__msg__Header header;
    uint8_t radiation_type;
    float field_of_view;
    float min_range;
    float max_range;
    float range;
} sensor_msgs__msg__Range;

static inline bool sensor_msgs__msg__Range__init(sensor_msgs__msg__Range *msg) {
    if (!msg) {
        return false;
    }
    memset(msg, 0, sizeof(*msg));
    return true;
}

static inline void sensor_msgs__msg__Range__fini(sensor_msgs__msg__Range *msg) {
    (void)msg;
}

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_MSGS_MSG_RANGE_H_ */
