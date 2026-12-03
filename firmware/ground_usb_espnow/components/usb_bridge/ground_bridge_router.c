#include "ground_bridge_router.h"

#include <string.h>

#include "tf_frame.h"

typedef struct {
    tf_ground_bridge_t *bridge;
    tf_espnow_send_fn_t espnow_send;
    void *user_ctx;
    size_t forwarded_count;
} usb_rx_dispatch_ctx_t;

static void on_usb_complete_frame(const uint8_t *frame_bytes, uint16_t frame_len, void *ctx_ptr) {
    usb_rx_dispatch_ctx_t *ctx = (usb_rx_dispatch_ctx_t *)ctx_ptr;
    if (ctx == NULL || ctx->bridge == NULL) {
        return;
    }
    if (frame_len < TF_OVERHEAD_BYTES || frame_len > TF_MAX_CONTROL_FRAME_BYTES) {
        ctx->bridge->dropped_invalid_or_video++;
        return;
    }

    tf_frame_view_t view;
    if (tf_frame_parse(frame_bytes, frame_len, true, &view) != TF_OK) {
        ctx->bridge->dropped_invalid_or_video++;
        return;
    }

    if (ctx->espnow_send != NULL && ctx->espnow_send(frame_bytes, frame_len, ctx->user_ctx)) {
        ctx->bridge->usb_to_espnow_forwarded++;
        ctx->forwarded_count++;
    }
}

void tf_ground_bridge_init(tf_ground_bridge_t *bridge, const uint8_t peer_mac[6]) {
    if (bridge == NULL) {
        return;
    }
    memset(bridge, 0, sizeof(*bridge));
    tf_usb_decoder_init(&bridge->usb_decoder);
    if (peer_mac != NULL) {
        memcpy(bridge->expected_peer_mac, peer_mac, 6U);
        bridge->peer_configured = true;
    }
}

size_t tf_ground_bridge_on_usb_rx(
    tf_ground_bridge_t *bridge,
    const uint8_t *usb_bytes,
    size_t usb_len,
    uint32_t now_mono_ms,
    tf_espnow_send_fn_t espnow_send,
    void *user_ctx
) {
    if (bridge == NULL || usb_bytes == NULL) {
        return 0U;
    }
    usb_rx_dispatch_ctx_t ctx = {
        .bridge = bridge,
        .espnow_send = espnow_send,
        .user_ctx = user_ctx,
        .forwarded_count = 0U
    };
    tf_usb_decoder_feed(
        &bridge->usb_decoder,
        usb_bytes,
        usb_len,
        now_mono_ms,
        on_usb_complete_frame,
        &ctx
    );
    return ctx.forwarded_count;
}

bool tf_ground_bridge_on_espnow_rx(
    tf_ground_bridge_t *bridge,
    const uint8_t src_mac[6],
    const uint8_t *tf_bytes,
    size_t tf_len,
    tf_usb_cdc_write_fn_t usb_write,
    void *user_ctx
) {
    if (bridge == NULL || src_mac == NULL || tf_bytes == NULL || usb_write == NULL) {
        return false;
    }
    if (bridge->peer_configured && memcmp(bridge->expected_peer_mac, src_mac, 6U) != 0) {
        bridge->dropped_unpaired_mac++;
        return false;
    }
    if (tf_len < TF_OVERHEAD_BYTES || tf_len > TF_MAX_CONTROL_FRAME_BYTES) {
        bridge->dropped_invalid_or_video++;
        return false;
    }

    tf_frame_view_t view;
    if (tf_frame_parse(tf_bytes, tf_len, true, &view) != TF_OK) {
        bridge->dropped_invalid_or_video++;
        return false;
    }

    uint8_t usb_framed[2U + TF_MAX_CONTROL_FRAME_BYTES];
    size_t usb_out_len = 0U;
    if (tf_usb_encode_frame(tf_bytes, tf_len, usb_framed, sizeof(usb_framed), &usb_out_len) != TF_OK) {
        bridge->dropped_invalid_or_video++;
        return false;
    }

    if (usb_write(usb_framed, usb_out_len, user_ctx)) {
        bridge->espnow_to_usb_forwarded++;
        return true;
    }
    return false;
}
