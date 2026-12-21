#ifndef RCL_NODE_H_
#define RCL_NODE_H_

#include "rcl/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rcl_node_s {
    void *impl;
    const void *context;
} rcl_node_t;

static inline rcl_node_t rcl_get_zero_initialized_node(void) {
    rcl_node_t n = {NULL, NULL};
    return n;
}

static inline rcl_ret_t rcl_node_fini(rcl_node_t *node) {
    (void)node;
    return RCL_RET_OK;
}

#ifdef __cplusplus
}
#endif

#endif /* RCL_NODE_H_ */
