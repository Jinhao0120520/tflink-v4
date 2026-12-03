#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "tf_frame.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    TF_USB_RX_READ_LEN_0 = 0,
    TF_USB_RX_READ_LEN_1 = 1,
    TF_USB_RX_READ_PAYLOAD = 2
} tf_usb_rx_state_t;

typedef void (*tf_usb_frame_emit_fn)(const uint8_t *frame_bytes, uint16_t frame_len, void *user_ctx);

typedef struct {
    tf_usb_rx_state_t state;
    uint8_t len_lo;
    uint16_t expected_len;
    uint16_t received_len;
    uint32_t started_at_mono_ms;
    uint32_t invalid_len_resets;
    uint32_t crc_or_parse_drops;
    uint32_t timeout_resets;
    uint32_t emitted_frames;
    uint8_t buffer[TF_MAX_CONTROL_FRAME_BYTES];
} tf_usb_frame_decoder_t;

void tf_usb_decoder_init(tf_usb_frame_decoder_t *dec);
void tf_usb_decoder_reset_on_timeout(tf_usb_frame_decoder_t *dec, uint32_t now_mono_ms, uint32_t timeout_ms);
void tf_usb_decoder_feed(
    tf_usb_frame_decoder_t *dec,
    const uint8_t *bytes,
    size_t len,
    uint32_t now_mono_ms,
    tf_usb_frame_emit_fn on_frame,
    void *user_ctx
);

tf_status_t tf_usb_encode_frame(
    const uint8_t *tflink_frame,
    size_t tflink_len,
    uint8_t *out_usb_buf,
    size_t out_cap,
    size_t *out_len
);

#ifdef __cplusplus
}
#endif
