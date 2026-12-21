#ifndef STD_MSGS_MSG_INT32_MULTI_ARRAY_H_
#define STD_MSGS_MSG_INT32_MULTI_ARRAY_H_

#include <stdbool.h>
#include <string.h>

#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_runtime_c/primitives_sequence.h"
#include "std_msgs/msg/multi_array_layout.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct std_msgs__msg__Int32MultiArray {
    std_msgs__msg__MultiArrayLayout layout;
    rosidl_runtime_c__int32__Sequence data;
} std_msgs__msg__Int32MultiArray;

static inline bool std_msgs__msg__Int32MultiArray__init(
    std_msgs__msg__Int32MultiArray *msg) {
    if (!msg) {
        return false;
    }
    memset(msg, 0, sizeof(*msg));
    return true;
}

static inline void std_msgs__msg__Int32MultiArray__fini(
    std_msgs__msg__Int32MultiArray *msg) {
    (void)msg;
}

#ifdef __cplusplus
}
#endif

#endif /* STD_MSGS_MSG_INT32_MULTI_ARRAY_H_ */
