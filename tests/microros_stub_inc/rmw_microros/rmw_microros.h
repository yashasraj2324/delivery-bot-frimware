#ifndef RMW_MICROROS_RMW_MICROROS_H_
#define RMW_MICROROS_RMW_MICROROS_H_

#include "rmw/types.h"
#include "rmw_microros/custom_transport.h"
#include "rmw_microros/ping.h"
#include "rmw_microros/time_sync.h"

#ifdef __cplusplus
extern "C" {
#endif

static inline rmw_ret_t rmw_uros_set_context_entity_destroy_session_timeout(
    rmw_context_t *context, uint32_t timeout_ms) {
    (void)context;
    (void)timeout_ms;
    return RMW_RET_OK;
}

#ifdef __cplusplus
}
#endif

#endif /* RMW_MICROROS_RMW_MICROROS_H_ */
