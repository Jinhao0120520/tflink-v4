#include "usb_frame_codec.h"
#include <string.h>

void tf_usb_decoder_init(tf_usb_frame_decoder_t *dec) {
    if (dec == NULL) {
        return;
    }
    memset(dec, 0, sizeof(*dec));
    dec->state = TF_USB_RX_READ_LEN_0;
}

void tf_usb_decoder_reset_on_timeout(tf_usb_frame_decoder_t *dec, uint32_t now_mono_ms, uint32_t timeout_ms) {
    if (dec == NULL || dec->state == TF_USB_RX_READ_LEN_0) {
        return;
    }
    if ((uint32_t)(now_mono_ms - dec->started_at_mono_ms) >= timeout_ms) {
        dec->state = TF_USB_RX_READ_LEN_0;
        dec->expected_len = 0u;
        dec->received_len = 0u;
        dec->timeout_resets++;
    }
}

void tf_usb_decoder_feed(
    tf_usb_frame_decoder_t *dec,
    const uint8_t *bytes,
    size_t len,
    uint32_t now_mono_ms,
    tf_usb_frame_emit_fn on_frame,
    void *user_ctx
) {
    if (dec == NULL || (bytes == NULL && len > 0u)) {
        return;
    }
    for (size_t i = 0u; i < len; ++i) {
        uint8_t b = bytes[i];
        switch (dec->state) {
            case TF_USB_RX_READ_LEN_0:
                dec->len_lo = b;
                dec->started_at_mono_ms = now_mono_ms;
                dec->state = TF_USB_RX_READ_LEN_1;
                break;

            case TF_USB_RX_READ_LEN_1: {
                uint16_t frame_len = (uint16_t)((uint16_t)dec->len_lo | ((uint16_t)b << 8u));
                if (frame_len < TF_OVERHEAD_BYTES || frame_len > TF_MAX_CONTROL_FRAME_BYTES) {
                    dec->invalid_len_resets++;
                    dec->state = TF_USB_RX_READ_LEN_0;
                    dec->expected_len = 0u;
                    dec->received_len = 0u;
                } else {
                    dec->expected_len = frame_len;
                    dec->received_len = 0u;
                    dec->state = TF_USB_RX_READ_PAYLOAD;
                }
                break;
            }

            case TF_USB_RX_READ_PAYLOAD:
                dec->buffer[dec->received_len++] = b;
                if (dec->received_len == dec->expected_len) {
                    tf_frame_view_t view;
                    tf_status_t st = tf_frame_parse(dec->buffer, dec->expected_len, true, &view);
                    if (st == TF_OK) {
                        dec->emitted_frames++;
                        if (on_frame != NULL) {
                            on_frame(dec->buffer, dec->expected_len, user_ctx);
                        }
                    } else {
                        dec->crc_or_parse_drops++;
                    }
                    dec->state = TF_USB_RX_READ_LEN_0;
                    dec->expected_len = 0u;
                    dec->received_len = 0u;
                }
                break;
        }
    }
}

tf_status_t tf_usb_encode_frame(
    const uint8_t *tflink_frame,
    size_t tflink_len,
    uint8_t *out_usb_buf,
    size_t out_cap,
    size_t *out_len
) {
    if (tflink_frame == NULL || out_usb_buf == NULL || out_len == NULL) {
        return TF_ERR_NULL_ARG;
    }
    if (tflink_len < TF_OVERHEAD_BYTES || tflink_len > TF_MAX_CONTROL_FRAME_BYTES) {
        return TF_ERR_PAYLOAD_BOUNDS;
    }
    tf_frame_view_t view;
    tf_status_t st = tf_frame_parse(tflink_frame, tflink_len, true, &view);
    if (st != TF_OK) {
        return st;
    }
    if (out_cap < (2u + tflink_len)) {
        return TF_ERR_BUFFER_TOO_SMALL;
    }
    tf_write_u16_le(out_usb_buf, (uint16_t)tflink_len);
    memcpy(&out_usb_buf[2], tflink_frame, tflink_len);
    *out_len = 2u + tflink_len;
    return TF_OK;
}
