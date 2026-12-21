#ifndef RCL_INIT_H_
#define RCL_INIT_H_

#include "rcl/allocator.h"
#include "rcl/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rcl_init_options_s {
    void *impl;
    rmw_init_options_t rmw_init_options;
} rcl_init_options_t;

typedef struct rcl_context_s {
    void *impl;
    rmw_context_t rmw_context;
} rcl_context_t;

static inline rcl_init_options_t rcl_get_zero_initialized_init_options(void) {
    rcl_init_options_t opts = {NULL, {0U, 0U}};
    return opts;
}

static inline rcl_ret_t rcl_init_options_init(
    rcl_init_options_t *init_options, rcl_allocator_t allocator) {
    (void)init_options;
    (void)allocator;
    return RCL_RET_OK;
}

static inline rcl_ret_t rcl_init_options_fini(rcl_init_options_t *init_options) {
    (void)init_options;
    return RCL_RET_OK;
}

static inline rmw_init_options_t *rcl_init_options_get_rmw_init_options(
    rcl_init_options_t *init_options) {
    return init_options ? &init_options->rmw_init_options : NULL;
}

static inline rcl_context_t rcl_get_zero_initialized_context(void) {
    rcl_context_t ctx = {NULL, {0U, NULL}};
    return ctx;
}

static inline rcl_ret_t rcl_shutdown(rcl_context_t *context) {
    (void)context;
    return RCL_RET_OK;
}

#ifdef __cplusplus
}
#endif

#endif /* RCL_INIT_H_ */
