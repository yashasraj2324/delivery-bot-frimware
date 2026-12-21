#ifndef STD_MSGS_MSG_MULTI_ARRAY_LAYOUT_H_
#define STD_MSGS_MSG_MULTI_ARRAY_LAYOUT_H_

#include <stdint.h>

#include "std_msgs/msg/multi_array_dimension.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct std_msgs__msg__MultiArrayLayout {
    std_msgs__msg__MultiArrayDimension__Sequence dim;
    uint32_t data_offset;
} std_msgs__msg__MultiArrayLayout;

#ifdef __cplusplus
}
#endif

#endif /* STD_MSGS_MSG_MULTI_ARRAY_LAYOUT_H_ */
