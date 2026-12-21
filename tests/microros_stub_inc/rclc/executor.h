#ifndef RCLC_EXECUTOR_H_
#define RCLC_EXECUTOR_H_

#include "rclc/rclc.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ON_NEW_DATA = 0,
    ALWAYS = 1
} rclc_executor_handle_invocation_t;

typedef void (*rclc_subscription_callback_t)(const void *msgin);
typedef void (*rclc_subscription_callback_with_context_t)(const void *msgin, void *context);

typedef struct rclc_executor_t {
    rcl_context_t *context;
    size_t max_handles;
    rcl_allocator_t *allocator;
} rclc_executor_t;

static inline rclc_executor_t rclc_executor_get_zero_initialized_executor(void) {
    rclc_executor_t e = {NULL, 0U, NULL};
    return e;
}

static inline rcl_ret_t rclc_executor_init(
    rclc_executor_t *executor,
    rcl_context_t *context,
    const size_t number_of_handles,
    const rcl_allocator_t *allocator) {
    (void)executor;
    (void)context;
    (void)number_of_handles;
    (void)allocator;
    return RCL_RET_OK;
}

static inline rcl_ret_t rclc_executor_add_subscription(
    rclc_executor_t *executor,
    rcl_subscription_t *subscription,
    void *msg,
    rclc_subscription_callback_t callback,
    rclc_executor_handle_invocation_t invocation) {
    (void)executor;
    (void)subscription;
    (void)msg;
    (void)callback;
    (void)invocation;
    return RCL_RET_OK;
}

static inline rcl_ret_t rclc_executor_add_subscription_with_context(
    rclc_executor_t *executor,
    rcl_subscription_t *subscription,
    void *msg,
    rclc_subscription_callback_with_context_t callback,
    void *context,
    rclc_executor_handle_invocation_t invocation) {
    (void)executor;
    (void)subscription;
    (void)msg;
    (void)callback;
    (void)context;
    (void)invocation;
    return RCL_RET_OK;
}

static inline rcl_ret_t rclc_executor_add_timer(
    rclc_executor_t *executor,
    rcl_timer_t *timer) {
    (void)executor;
    (void)timer;
    return RCL_RET_OK;
}

static inline rcl_ret_t rclc_executor_spin_some(
    rclc_executor_t *executor,
    const uint64_t timeout_ns) {
    (void)executor;
    (void)timeout_ns;
    return RCL_RET_OK;
}

static inline rcl_ret_t rclc_executor_spin_one_period(
    rclc_executor_t *executor,
    const uint64_t period_ns) {
    (void)executor;
    (void)period_ns;
    return RCL_RET_OK;
}

static inline rcl_ret_t rclc_executor_fini(rclc_executor_t *executor) {
    (void)executor;
    return RCL_RET_OK;
}

#ifdef __cplusplus
}
#endif

#endif /* RCLC_EXECUTOR_H_ */
