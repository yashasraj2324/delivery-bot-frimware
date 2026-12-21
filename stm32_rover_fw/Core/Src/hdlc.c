#include "hdlc.h"

static bool hdlc_write_stuffed(uint8_t byte,
                               uint8_t *out_buf,
                               size_t out_cap,
                               size_t *pos)
{
    if (byte == HDLC_FLAG_BYTE || byte == HDLC_ESC_BYTE) {
        if (*pos + 2U > out_cap) {
            return false;
        }
        out_buf[(*pos)++] = (uint8_t)HDLC_ESC_BYTE;
        out_buf[(*pos)++] = (uint8_t)(byte ^ HDLC_ESC_XOR);
    } else {
        if (*pos + 1U > out_cap) {
            return false;
        }
        out_buf[(*pos)++] = byte;
    }
    return true;
}

uint16_t hdlc_crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = (uint16_t)HDLC_CRC_INIT;

    if (data == NULL) {
        return crc;
    }

    for (size_t i = 0U; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8U);
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1U) ^ (uint16_t)HDLC_CRC_POLY);
            } else {
                crc = (uint16_t)(crc << 1U);
            }
        }
    }

    return crc;
}

size_t hdlc_encode(const uint8_t *payload,
                   size_t payload_len,
                   uint8_t *out_buf,
                   size_t out_cap)
{
    if (out_buf == NULL || out_cap < 4U) {
        return 0U;
    }
    if (payload_len > 0U && payload == NULL) {
        return 0U;
    }
    if (payload_len > (size_t)(HDLC_MAX_FRAME_BYTES - 2U)) {
        return 0U;
    }

    size_t pos = 0U;
    out_buf[pos++] = (uint8_t)HDLC_FLAG_BYTE;

    for (size_t i = 0U; i < payload_len; ++i) {
        if (!hdlc_write_stuffed(payload[i], out_buf, out_cap, &pos)) {
            return 0U;
        }
    }

    uint16_t crc = hdlc_crc16_ccitt(payload, payload_len);
    uint8_t crc_lo = (uint8_t)(crc & 0xFFU);
    uint8_t crc_hi = (uint8_t)((crc >> 8U) & 0xFFU);

    if (!hdlc_write_stuffed(crc_lo, out_buf, out_cap, &pos)) {
        return 0U;
    }
    if (!hdlc_write_stuffed(crc_hi, out_buf, out_cap, &pos)) {
        return 0U;
    }

    if (pos + 1U > out_cap) {
        return 0U;
    }
    out_buf[pos++] = (uint8_t)HDLC_FLAG_BYTE;

    return pos;
}

void hdlc_decoder_init(hdlc_decoder_t *dec)
{
    if (dec == NULL) {
        return;
    }
    dec->len = 0U;
    dec->in_frame = false;
    dec->escape_next = false;
    dec->overflow = false;
    dec->crc_errors = 0U;
    dec->overflow_errors = 0U;
}

int hdlc_decoder_feed(hdlc_decoder_t *dec,
                      uint8_t byte,
                      const uint8_t **out_payload,
                      size_t *out_len)
{
    if (out_payload != NULL) {
        *out_payload = NULL;
    }
    if (out_len != NULL) {
        *out_len = 0U;
    }
    if (dec == NULL) {
        return -1;
    }

    if (byte == (uint8_t)HDLC_FLAG_BYTE) {
        if (!dec->in_frame) {
            dec->in_frame = true;
            dec->len = 0U;
            dec->escape_next = false;
            dec->overflow = false;
            return 0;
        }

        if (dec->len == 0U && !dec->escape_next && !dec->overflow) {
            return 0;
        }

        bool had_overflow = dec->overflow;
        bool had_escape = dec->escape_next;
        size_t frame_len = dec->len;

        /* Closing flag also acts as potential start of next frame. */
        dec->in_frame = true;
        dec->len = 0U;
        dec->escape_next = false;
        dec->overflow = false;

        if (had_overflow) {
            dec->overflow_errors++;
            return -1;
        }
        if (had_escape || frame_len < 2U) {
            dec->crc_errors++;
            return -1;
        }

        size_t payload_len = frame_len - 2U;
        uint16_t rx_crc = (uint16_t)dec->buf[payload_len] |
                          (uint16_t)((uint16_t)dec->buf[payload_len + 1U] << 8U);
        uint16_t calc_crc = hdlc_crc16_ccitt(dec->buf, payload_len);

        if (rx_crc != calc_crc) {
            dec->crc_errors++;
            return -1;
        }

        if (out_payload != NULL) {
            *out_payload = dec->buf;
        }
        if (out_len != NULL) {
            *out_len = payload_len;
        }
        return 1;
    }

    if (!dec->in_frame) {
        return 0;
    }

    if (dec->overflow) {
        return 0;
    }

    uint8_t decoded = byte;
    if (dec->escape_next) {
        dec->escape_next = false;
        if (byte == (uint8_t)HDLC_ESC_BYTE) {
            dec->crc_errors++;
            dec->in_frame = false;
            dec->len = 0U;
            dec->overflow = false;
            return -1;
        }
        decoded = (uint8_t)(byte ^ (uint8_t)HDLC_ESC_XOR);
    } else if (byte == (uint8_t)HDLC_ESC_BYTE) {
        dec->escape_next = true;
        return 0;
    }

    if (dec->len < (size_t)HDLC_MAX_FRAME_BYTES) {
        dec->buf[dec->len++] = decoded;
    } else {
        dec->overflow = true;
    }

    return 0;
}
