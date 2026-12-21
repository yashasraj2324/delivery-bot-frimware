#ifndef GEOMETRY_MSGS_MSG_TWIST_H_
#define GEOMETRY_MSGS_MSG_TWIST_H_

#include <stdbool.h>
#include <string.h>

#include "geometry_msgs/msg/vector3.h"
#include "rosidl_runtime_c/message_type_support_struct.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct geometry_msgs__msg__Twist {
    geometry_msgs__msg__Vector3 linear;
    geometry_msgs__msg__Vector3 angular;
} geometry_msgs__msg__Twist;

static inline bool geometry_msgs__msg__Twist__init(geometry_msgs__msg__Twist *msg) {
    if (!msg) {
        return false;
    }
    memset(msg, 0, sizeof(*msg));
    return true;
}

static inline void geometry_msgs__msg__Twist__fini(geometry_msgs__msg__Twist *msg) {
    (void)msg;
}

#ifdef __cplusplus
}
#endif

#endif /* GEOMETRY_MSGS_MSG_TWIST_H_ */
