#ifndef RCL_TIMER_H_
#define RCL_TIMER_H_

#include <stdint.h>

#include "rcl/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rcl_timer_s {
    void *impl;
} rcl_timer_t;

typedef void (*rcl_timer_callback_t)(rcl_timer_t *timer, int64_t last_call_time);

static inline rcl_timer_t rcl_get_zero_initialized_timer(void) {
    rcl_timer_t t = {NULL};
    return t;
}

static inline rcl_ret_t rcl_timer_fini(rcl_timer_t *timer) {
    (void)timer;
    return RCL_RET_OK;
}

static inline rcl_ret_t rcl_timer_cancel(rcl_timer_t *timer) {
    (void)timer;
    return RCL_RET_OK;
}

static inline rcl_ret_t rcl_timer_reset(rcl_timer_t *timer) {
    (void)timer;
    return RCL_RET_OK;
}

#ifdef __cplusplus
}
#endif

#endif /* RCL_TIMER_H_ */
