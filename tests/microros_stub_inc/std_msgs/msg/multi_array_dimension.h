#ifndef STD_MSGS_MSG_MULTI_ARRAY_DIMENSION_H_
#define STD_MSGS_MSG_MULTI_ARRAY_DIMENSION_H_

#include <stddef.h>
#include <stdint.h>

#include "rosidl_runtime_c/string.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct std_msgs__msg__MultiArrayDimension {
    rosidl_runtime_c__String label;
    uint32_t size;
    uint32_t stride;
} std_msgs__msg__MultiArrayDimension;

typedef struct std_msgs__msg__MultiArrayDimension__Sequence {
    std_msgs__msg__MultiArrayDimension *data;
    size_t size;
    size_t capacity;
} std_msgs__msg__MultiArrayDimension__Sequence;

#ifdef __cplusplus
}
#endif

#endif /* STD_MSGS_MSG_MULTI_ARRAY_DIMENSION_H_ */
