#ifndef STD_MSGS_MSG_BOOL_H_
#define STD_MSGS_MSG_BOOL_H_

#include <stdbool.h>

#include "rosidl_runtime_c/message_type_support_struct.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct std_msgs__msg__Bool {
    bool data;
} std_msgs__msg__Bool;

static inline bool std_msgs__msg__Bool__init(std_msgs__msg__Bool *msg) {
    if (!msg) {
        return false;
    }
    msg->data = false;
    return true;
}

static inline void std_msgs__msg__Bool__fini(std_msgs__msg__Bool *msg) {
    (void)msg;
}

#ifdef __cplusplus
}
#endif

#endif /* STD_MSGS_MSG_BOOL_H_ */
