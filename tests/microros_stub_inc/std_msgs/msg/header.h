#ifndef STD_MSGS_MSG_HEADER_H_
#define STD_MSGS_MSG_HEADER_H_

#include "builtin_interfaces/msg/time.h"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_runtime_c/string.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct std_msgs__msg__Header {
    builtin_interfaces__msg__Time stamp;
    rosidl_runtime_c__String frame_id;
} std_msgs__msg__Header;

#ifdef __cplusplus
}
#endif

#endif /* STD_MSGS_MSG_HEADER_H_ */
