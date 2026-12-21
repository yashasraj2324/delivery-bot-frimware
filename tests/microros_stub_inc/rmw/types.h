#ifndef RMW_TYPES_H_
#define RMW_TYPES_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef int32_t rmw_ret_t;

#define RMW_RET_OK 0
#define RMW_RET_ERROR 1
#define RMW_RET_TIMEOUT 2

typedef struct rmw_init_options_s {
    uint64_t instance_id;
    size_t domain_id;
} rmw_init_options_t;

typedef struct rmw_context_s {
    uint64_t instance_id;
    void *impl;
} rmw_context_t;

#ifdef __cplusplus
}
#endif

#endif /* RMW_TYPES_H_ */
