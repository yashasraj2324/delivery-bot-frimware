#ifndef RCL_TYPES_H_
#define RCL_TYPES_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rmw/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef int32_t rcl_ret_t;

#define RCL_RET_OK 0
#define RCL_RET_ERROR 1
#define RCL_RET_TIMEOUT 2
#define RCL_RET_BAD_ALLOC 10
#define RCL_RET_INVALID_ARGUMENT 11

#define RCL_MS_TO_NS(MS) ((int64_t)(MS) * 1000000LL)
#define RCL_US_TO_NS(US) ((int64_t)(US) * 1000LL)
#define RCL_S_TO_NS(S) ((int64_t)(S) * 1000000000LL)
#define RCL_UNUSED(x) (void)(x)

#ifdef __cplusplus
}
#endif

#endif /* RCL_TYPES_H_ */
