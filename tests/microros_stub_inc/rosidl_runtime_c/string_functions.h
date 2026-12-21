#ifndef ROSIDL_RUNTIME_C_STRING_FUNCTIONS_H_
#define ROSIDL_RUNTIME_C_STRING_FUNCTIONS_H_

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "rosidl_runtime_c/string.h"

#ifdef __cplusplus
extern "C" {
#endif

static inline bool rosidl_runtime_c__String__init(rosidl_runtime_c__String *str) {
    if (!str) {
        return false;
    }
    str->data = NULL;
    str->size = 0;
    str->capacity = 0;
    return true;
}

static inline void rosidl_runtime_c__String__fini(rosidl_runtime_c__String *str) {
    if (str) {
        str->data = NULL;
        str->size = 0;
        str->capacity = 0;
    }
}

static inline bool rosidl_runtime_c__String__assignn(
    rosidl_runtime_c__String *str, const char *value, size_t n) {
    if (!str || !value) {
        return false;
    }
    if (str->data && str->capacity > n) {
        memcpy(str->data, value, n);
        str->data[n] = '\0';
        str->size = n;
    }
    return true;
}

static inline bool rosidl_runtime_c__String__assign(
    rosidl_runtime_c__String *str, const char *value) {
    if (!value) {
        return false;
    }
    return rosidl_runtime_c__String__assignn(str, value, strlen(value));
}

#ifdef __cplusplus
}
#endif

#endif /* ROSIDL_RUNTIME_C_STRING_FUNCTIONS_H_ */
