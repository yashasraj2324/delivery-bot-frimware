#ifndef ROSIDL_RUNTIME_C_PRIMITIVES_SEQUENCE_H_
#define ROSIDL_RUNTIME_C_PRIMITIVES_SEQUENCE_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ROSIDL_DEFINE_PRIMITIVE_SEQ(TYPE_NAME, C_TYPE) \
    typedef struct rosidl_runtime_c__##TYPE_NAME##__Sequence { \
        C_TYPE *data; \
        size_t size; \
        size_t capacity; \
    } rosidl_runtime_c__##TYPE_NAME##__Sequence

ROSIDL_DEFINE_PRIMITIVE_SEQ(boolean, bool);
ROSIDL_DEFINE_PRIMITIVE_SEQ(octet, uint8_t);
ROSIDL_DEFINE_PRIMITIVE_SEQ(uint8, uint8_t);
ROSIDL_DEFINE_PRIMITIVE_SEQ(int8, int8_t);
ROSIDL_DEFINE_PRIMITIVE_SEQ(uint16, uint16_t);
ROSIDL_DEFINE_PRIMITIVE_SEQ(int16, int16_t);
ROSIDL_DEFINE_PRIMITIVE_SEQ(uint32, uint32_t);
ROSIDL_DEFINE_PRIMITIVE_SEQ(int32, int32_t);
ROSIDL_DEFINE_PRIMITIVE_SEQ(uint64, uint64_t);
ROSIDL_DEFINE_PRIMITIVE_SEQ(int64, int64_t);
ROSIDL_DEFINE_PRIMITIVE_SEQ(float, float);
ROSIDL_DEFINE_PRIMITIVE_SEQ(double, double);

#ifdef __cplusplus
}
#endif

#endif /* ROSIDL_RUNTIME_C_PRIMITIVES_SEQUENCE_H_ */
