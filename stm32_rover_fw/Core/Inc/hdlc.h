#ifndef HDLC_H
#define HDLC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HDLC_FLAG_BYTE       0x7EU
#define HDLC_ESC_BYTE        0x7DU
#define HDLC_ESC_XOR         0x20U
#define HDLC_MAX_FRAME_BYTES 4096U
#define HDLC_CRC_INIT        0xFFFFU
#define HDLC_CRC_POLY        0x1021U

typedef struct {
    uint8_t buf[HDLC_MAX_FRAME_BYTES];
    size_t len;
    bool in_frame;
    bool escape_next;
    bool overflow;
    uint32_t crc_errors;
    uint32_t overflow_errors;
} hdlc_decoder_t;

uint16_t hdlc_crc16_ccitt(const uint8_t *data, size_t len);

size_t hdlc_encode(const uint8_t *payload,
                   size_t payload_len,
                   uint8_t *out_buf,
                   size_t out_cap);

void hdlc_decoder_init(hdlc_decoder_t *dec);

int hdlc_decoder_feed(hdlc_decoder_t *dec,
                      uint8_t byte,
                      const uint8_t **out_payload,
                      size_t *out_len);

#ifdef __cplusplus
}
#endif

#endif /* HDLC_H */
