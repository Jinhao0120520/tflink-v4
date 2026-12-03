#ifndef TFLINK_GROUND_BRIDGE_ROUTER_H_
#define TFLINK_GROUND_BRIDGE_ROUTER_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "usb_frame_codec.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef bool (*tf_espnow_send_fn_t)(const uint8_t *tf_frame, size_t len, void *user_ctx);
typedef bool (*tf_usb_cdc_write_fn_t)(const uint8_t *usb_framed_bytes, size_t len, void *user_ctx);

typedef struct {
    tf_usb_frame_decoder_t usb_decoder;
    uint8_t expected_peer_mac[6];
    bool peer_configured;
    uint32_t usb_to_espnow_forwarded;
    uint32_t espnow_to_usb_forwarded;
    uint32_t dropped_invalid_or_video;
    uint32_t dropped_unpaired_mac;
} tf_ground_bridge_t;

void tf_ground_bridge_init(tf_ground_bridge_t *bridge, const uint8_t peer_mac[6]);

size_t tf_ground_bridge_on_usb_rx(
    tf_ground_bridge_t *bridge,
    const uint8_t *usb_bytes,
    size_t usb_len,
    uint32_t now_mono_ms,
    tf_espnow_send_fn_t espnow_send,
    void *user_ctx
);

bool tf_ground_bridge_on_espnow_rx(
    tf_ground_bridge_t *bridge,
    const uint8_t src_mac[6],
    const uint8_t *tf_bytes,
    size_t tf_len,
    tf_usb_cdc_write_fn_t usb_write,
    void *user_ctx
);

#ifdef __cplusplus
}
#endif

#endif /* TFLINK_GROUND_BRIDGE_ROUTER_H_ */
