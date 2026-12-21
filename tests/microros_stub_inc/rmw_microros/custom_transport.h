#ifndef RMW_MICROROS_CUSTOM_TRANSPORT_H_
#define RMW_MICROROS_CUSTOM_TRANSPORT_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rmw/types.h"
#include "uxr/client/profile/transport/custom/custom_transport.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef bool (*rmw_uros_custom_transport_open_cb)(struct uxrCustomTransport *transport);
typedef bool (*rmw_uros_custom_transport_close_cb)(struct uxrCustomTransport *transport);
typedef size_t (*rmw_uros_custom_transport_write_cb)(
    struct uxrCustomTransport *transport, const uint8_t *buf, size_t len, uint8_t *err);
typedef size_t (*rmw_uros_custom_transport_read_cb)(
    struct uxrCustomTransport *transport, uint8_t *buf, size_t len, int timeout, uint8_t *err);

static inline rmw_ret_t rmw_uros_set_custom_transport(
    bool framing,
    void *args,
    rmw_uros_custom_transport_open_cb open_cb,
    rmw_uros_custom_transport_close_cb close_cb,
    rmw_uros_custom_transport_write_cb write_cb,
    rmw_uros_custom_transport_read_cb read_cb) {
    (void)framing;
    (void)args;
    (void)open_cb;
    (void)close_cb;
    (void)write_cb;
    (void)read_cb;
    return RMW_RET_OK;
}

#ifdef __cplusplus
}
#endif

#endif /* RMW_MICROROS_CUSTOM_TRANSPORT_H_ */
