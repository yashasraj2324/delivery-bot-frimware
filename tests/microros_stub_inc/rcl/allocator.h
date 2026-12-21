#ifndef RCL_ALLOCATOR_H_
#define RCL_ALLOCATOR_H_

#include "rcutils/allocator.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef rcutils_allocator_t rcl_allocator_t;

static inline rcl_allocator_t rcl_get_default_allocator(void) {
    return rcutils_get_default_allocator();
}

#ifdef __cplusplus
}
#endif

#endif /* RCL_ALLOCATOR_H_ */
