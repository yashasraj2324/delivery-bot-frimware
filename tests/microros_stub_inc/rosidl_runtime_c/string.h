#ifndef ROSIDL_RUNTIME_C_STRING_H_
#define ROSIDL_RUNTIME_C_STRING_H_

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rosidl_runtime_c__String {
    char *data;
    size_t size;
    size_t capacity;
} rosidl_runtime_c__String;

typedef struct rosidl_runtime_c__String__Sequence {
    rosidl_runtime_c__String *data;
    size_t size;
    size_t capacity;
} rosidl_runtime_c__String__Sequence;

#ifdef __cplusplus
}
#endif

#endif /* ROSIDL_RUNTIME_C_STRING_H_ */
