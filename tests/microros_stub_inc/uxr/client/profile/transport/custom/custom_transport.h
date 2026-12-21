#ifndef UXR_CLIENT_PROFILE_TRANSPORT_CUSTOM_CUSTOM_TRANSPORT_H_
#define UXR_CLIENT_PROFILE_TRANSPORT_CUSTOM_CUSTOM_TRANSPORT_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct uxrCustomTransport {
    bool framing;
    void *args;
    bool (*open_cb)(struct uxrCustomTransport *transport);
    bool (*close_cb)(struct uxrCustomTransport *transport);
    size_t (*write_cb)(struct uxrCustomTransport *transport, const uint8_t *buf, size_t len, uint8_t *err);
    size_t (*read_cb)(struct uxrCustomTransport *transport, uint8_t *buf, size_t len, int timeout, uint8_t *err);
} uxrCustomTransport;

#ifdef __cplusplus
}
#endif

#endif /* UXR_CLIENT_PROFILE_TRANSPORT_CUSTOM_CUSTOM_TRANSPORT_H_ */
