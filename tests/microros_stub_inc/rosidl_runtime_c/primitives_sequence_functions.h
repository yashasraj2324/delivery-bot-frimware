#ifndef ROSIDL_RUNTIME_C_PRIMITIVES_SEQUENCE_FUNCTIONS_H_
#define ROSIDL_RUNTIME_C_PRIMITIVES_SEQUENCE_FUNCTIONS_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdlib.h>

#include "rosidl_runtime_c/primitives_sequence.h"

#ifdef __cplusplus
extern "C" {
#endif

static inline bool rosidl_runtime_c__int16__Sequence__init(
    rosidl_runtime_c__int16__Sequence *seq, size_t size) {
    if (!seq) {
        return false;
    }
    seq->data = size ? (int16_t *)calloc(size, sizeof(int16_t)) : NULL;
    seq->size = size;
    seq->capacity = size;
    return true;
}

static inline void rosidl_runtime_c__int16__Sequence__fini(
    rosidl_runtime_c__int16__Sequence *seq) {
    if (seq) {
        free(seq->data);
        seq->data = NULL;
        seq->size = 0;
        seq->capacity = 0;
    }
}

static inline bool rosidl_runtime_c__int32__Sequence__init(
    rosidl_runtime_c__int32__Sequence *seq, size_t size) {
    if (!seq) {
        return false;
    }
    seq->data = size ? (int32_t *)calloc(size, sizeof(int32_t)) : NULL;
    seq->size = size;
    seq->capacity = size;
    return true;
}

static inline void rosidl_runtime_c__int32__Sequence__fini(
    rosidl_runtime_c__int32__Sequence *seq) {
    if (seq) {
        free(seq->data);
        seq->data = NULL;
        seq->size = 0;
        seq->capacity = 0;
    }
}

#ifdef __cplusplus
}
#endif

#endif /* ROSIDL_RUNTIME_C_PRIMITIVES_SEQUENCE_FUNCTIONS_H_ */
