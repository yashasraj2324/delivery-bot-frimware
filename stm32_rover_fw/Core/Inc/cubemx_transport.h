#ifndef CUBEMX_TRANSPORT_H
#define CUBEMX_TRANSPORT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if __has_include(<uxr/client/profile/transport/custom/custom_transport.h>)
#include <uxr/client/profile/transport/custom/custom_transport.h>
#elif __has_include(<uxr/client/transport.h>)
#include <uxr/client/transport.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

struct uxrCustomTransport;

bool cubemx_transport_open(struct uxrCustomTransport *transport);
bool cubemx_transport_close(struct uxrCustomTransport *transport);
size_t cubemx_transport_write(struct uxrCustomTransport *transport,
                              const uint8_t *buf,
                              size_t len,
                              uint8_t *err);
size_t cubemx_transport_read(struct uxrCustomTransport *transport,
                             uint8_t *buf,
                             size_t len,
                             int timeout,
                             uint8_t *err);

#ifdef __cplusplus
}
#endif

#endif /* CUBEMX_TRANSPORT_H */
