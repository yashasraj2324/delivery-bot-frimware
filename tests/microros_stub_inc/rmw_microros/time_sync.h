#ifndef RMW_MICROROS_TIME_SYNC_H_
#define RMW_MICROROS_TIME_SYNC_H_

#include <stdbool.h>
#include <stdint.h>

#include "rmw/types.h"

#ifdef __cplusplus
extern "C" {
#endif

static inline rmw_ret_t rmw_uros_sync_session(const int timeout_ms) {
    (void)timeout_ms;
    return RMW_RET_OK;
}

static inline bool rmw_uros_epoch_synchronized(void) {
    return false;
}

static inline int64_t rmw_uros_epoch_millis(void) {
    return 0;
}

static inline int64_t rmw_uros_epoch_nanos(void) {
    return 0;
}

#ifdef __cplusplus
}
#endif

#endif /* RMW_MICROROS_TIME_SYNC_H_ */
