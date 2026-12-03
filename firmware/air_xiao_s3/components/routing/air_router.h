#ifndef TFLINK_AIR_ROUTER_H_
#define TFLINK_AIR_ROUTER_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sequence_guard.h"
#include "session_guard.h"
#include "tf_frame.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TF_AIR_ACTION_QUEUE_CAPACITY 8U
#define TF_AIR_MAX_MAVLINK_FRAME_BYTES 228U
#define TF_AIR_DEFAULT_LINK_STALE_MS 300U

typedef int (*tf_uart_write_fn_t)(const uint8_t *bytes, size_t len, void *user_ctx);

typedef struct {
    bool valid;
    uint8_t mavlink_bytes[TF_AIR_MAX_MAVLINK_FRAME_BYTES];
    uint16_t len;
    uint32_t seq;
    uint32_t received_at_mono_ms;
} tf_rc_slot_t;

typedef struct {
    bool valid;
    uint8_t msg_type;
    uint32_t session_id;
    uint32_t action_id;
    uint8_t mavlink_bytes[TF_AIR_MAX_MAVLINK_FRAME_BYTES];
    uint16_t len;
} tf_action_item_t;

typedef struct {
    bool latched;
    bool forwarded_to_uart;
    uint32_t session_id;
    uint32_t action_id;
    uint8_t mavlink_bytes[TF_AIR_MAX_MAVLINK_FRAME_BYTES];
    uint16_t len;
    bool pending_write;
} tf_emergency_slot_t;

typedef struct {
    uint32_t rx_packets_ok;
    uint32_t rx_crc_or_format_drops;
    uint32_t rx_session_drops;
    uint32_t rx_seq_drops;
    uint32_t rx_emergency_locked_drops;
    uint32_t rc_slot_overwrites;
    uint32_t rc_stale_expirations;
    uint32_t rc_readonly_drops;
    uint32_t action_queue_overflows;
    uint32_t mode_cmd_dedup_hits;
    uint32_t uart_frames_written;
    uint32_t uart_write_errors;
} tf_air_counters_t;

typedef struct {
    tf_session_guard_t session_guard;
    tf_seq_guard_t seq_guard;

    tf_rc_slot_t latest_rc;
    tf_action_item_t action_queue[TF_AIR_ACTION_QUEUE_CAPACITY];
    size_t action_head;
    size_t action_tail;
    size_t action_count;

    tf_emergency_slot_t emergency;

    uint32_t forwarded_session_id;
    uint32_t forwarded_action_ids[16];
    size_t forwarded_action_cursor;

    uint32_t link_stale_ms;
    bool has_received_packet;
    bool control_tx_unlocked;
    uint32_t last_valid_packet_mono_ms;
    uint32_t tx_telemetry_seq;
    tf_air_counters_t counters;
} tf_air_router_t;

void tf_air_router_init(tf_air_router_t *router, uint32_t link_stale_ms);

bool tf_air_router_authorize_session(
    tf_air_router_t *router,
    uint32_t session_id,
    tf_control_transport_t transport
);

tf_status_t tf_air_router_ingest_packet(
    tf_air_router_t *router,
    const uint8_t *raw_bytes,
    size_t raw_len,
    tf_control_transport_t source_transport,
    uint32_t local_now_mono_ms
);

bool tf_air_router_uart_tx_step(
    tf_air_router_t *router,
    uint32_t local_now_mono_ms,
    tf_uart_write_fn_t write_fn,
    void *user_ctx
);

tf_status_t tf_air_router_pack_telemetry(
    tf_air_router_t *router,
    const uint8_t *uart_rx_bytes,
    uint16_t uart_rx_len,
    uint32_t local_now_mono_ms,
    uint8_t *out_tf_buf,
    size_t out_capacity,
    size_t *out_written
);

#ifdef __cplusplus
}
#endif

#endif /* TFLINK_AIR_ROUTER_H_ */
