#ifndef RCL_SUBSCRIPTION_H_
#define RCL_SUBSCRIPTION_H_

#include "rcl/node.h"
#include "rcl/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rcl_subscription_s {
    void *impl;
} rcl_subscription_t;

static inline rcl_subscription_t rcl_get_zero_initialized_subscription(void) {
    rcl_subscription_t s = {NULL};
    return s;
}

static inline rcl_ret_t rcl_subscription_fini(
    rcl_subscription_t *subscription, rcl_node_t *node) {
    (void)subscription;
    (void)node;
    return RCL_RET_OK;
}

#ifdef __cplusplus
}
#endif

#endif /* RCL_SUBSCRIPTION_H_ */
