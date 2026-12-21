#ifndef RCL_PUBLISHER_H_
#define RCL_PUBLISHER_H_

#include "rcl/node.h"
#include "rcl/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rcl_publisher_s {
    void *impl;
} rcl_publisher_t;

static inline rcl_publisher_t rcl_get_zero_initialized_publisher(void) {
    rcl_publisher_t p = {NULL};
    return p;
}

static inline rcl_ret_t rcl_publisher_fini(
    rcl_publisher_t *publisher, rcl_node_t *node) {
    (void)publisher;
    (void)node;
    return RCL_RET_OK;
}

static inline rcl_ret_t rcl_publish(
    const rcl_publisher_t *publisher,
    const void *ros_message,
    void *allocation) {
    (void)publisher;
    (void)ros_message;
    (void)allocation;
    return RCL_RET_OK;
}

#ifdef __cplusplus
}
#endif

#endif /* RCL_PUBLISHER_H_ */
