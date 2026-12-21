#ifndef RMW_MICROROS_PING_H_
#define RMW_MICROROS_PING_H_

#include <stdint.h>

#include "rmw/types.h"

#ifdef __cplusplus
extern "C" {
#endif

static inline rmw_ret_t rmw_uros_ping_agent(
    const int timeout_ms, const uint8_t attempts) {
    (void)timeout_ms;
    (void)attempts;
    return RMW_RET_OK;
}

static inline rmw_ret_t rmw_uros_ping_agent_options(
    const int timeout_ms, const uint8_t attempts, rmw_init_options_t *rmw_options) {
    (void)timeout_ms;
    (void)attempts;
    (void)rmw_options;
    return RMW_RET_OK;
}

#ifdef __cplusplus
}
#endif

#endif /* RMW_MICROROS_PING_H_ */
