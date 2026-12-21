#ifndef RCLC_TYPES_AND_SUPPORT_H_
#define RCLC_TYPES_AND_SUPPORT_H_

#include "rcl/rcl.h"
#include "rosidl_runtime_c/message_type_support_struct.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rclc_support_t {
    rcl_context_t context;
    rcl_allocator_t *allocator;
    void *clock;
} rclc_support_t;

static inline rcl_ret_t rclc_support_init(
    rclc_support_t *support,
    int argc,
    char const *const *argv,
    rcl_allocator_t *allocator) {
    (void)argc;
    (void)argv;
    if (!support) {
        return RCL_RET_INVALID_ARGUMENT;
    }
    support->context = rcl_get_zero_initialized_context();
    support->allocator = allocator;
    support->clock = NULL;
    return RCL_RET_OK;
}

static inline rcl_ret_t rclc_support_init_with_options(
    rclc_support_t *support,
    int argc,
    char const *const *argv,
    rcl_init_options_t *init_options,
    rcl_allocator_t *allocator) {
    (void)init_options;
    return rclc_support_init(support, argc, argv, allocator);
}

static inline rcl_ret_t rclc_support_fini(rclc_support_t *support) {
    (void)support;
    return RCL_RET_OK;
}

static inline rcl_ret_t rclc_node_init_default(
    rcl_node_t *node,
    const char *name,
    const char *namespace_,
    rclc_support_t *support) {
    (void)node;
    (void)name;
    (void)namespace_;
    (void)support;
    return RCL_RET_OK;
}

static inline rcl_ret_t rclc_publisher_init_default(
    rcl_publisher_t *publisher,
    const rcl_node_t *node,
    const rosidl_message_type_support_t *type_support,
    const char *topic_name) {
    (void)publisher;
    (void)node;
    (void)type_support;
    (void)topic_name;
    return RCL_RET_OK;
}

static inline rcl_ret_t rclc_publisher_init_best_effort(
    rcl_publisher_t *publisher,
    const rcl_node_t *node,
    const rosidl_message_type_support_t *type_support,
    const char *topic_name) {
    (void)publisher;
    (void)node;
    (void)type_support;
    (void)topic_name;
    return RCL_RET_OK;
}

static inline rcl_ret_t rclc_subscription_init_default(
    rcl_subscription_t *subscription,
    const rcl_node_t *node,
    const rosidl_message_type_support_t *type_support,
    const char *topic_name) {
    (void)subscription;
    (void)node;
    (void)type_support;
    (void)topic_name;
    return RCL_RET_OK;
}

static inline rcl_ret_t rclc_subscription_init_best_effort(
    rcl_subscription_t *subscription,
    const rcl_node_t *node,
    const rosidl_message_type_support_t *type_support,
    const char *topic_name) {
    (void)subscription;
    (void)node;
    (void)type_support;
    (void)topic_name;
    return RCL_RET_OK;
}

static inline rcl_ret_t rclc_timer_init_default(
    rcl_timer_t *timer,
    rclc_support_t *support,
    uint64_t timeout_ns,
    rcl_timer_callback_t callback) {
    (void)timer;
    (void)support;
    (void)timeout_ns;
    (void)callback;
    return RCL_RET_OK;
}

static inline rcl_ret_t rclc_timer_init_default2(
    rcl_timer_t *timer,
    rclc_support_t *support,
    uint64_t timeout_ns,
    rcl_timer_callback_t callback,
    bool autostart) {
    (void)timer;
    (void)support;
    (void)timeout_ns;
    (void)callback;
    (void)autostart;
    return RCL_RET_OK;
}

#ifdef __cplusplus
}
#endif

#endif /* RCLC_TYPES_AND_SUPPORT_H_ */
