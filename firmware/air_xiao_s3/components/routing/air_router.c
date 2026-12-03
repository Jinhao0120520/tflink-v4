#include "air_router.h"

#include <string.h>

static bool is_action_already_forwarded(const tf_air_router_t *router, uint32_t session_id, uint32_t action_id) {
    if (router->forwarded_session_id != session_id || action_id == 0U) {
        return false;
    }
    for (size_t i = 0U; i < 16U; ++i) {
        if (router->forwarded_action_ids[i] == action_id) {
            return true;
        }
    }
    return false;
}

static void mark_action_forwarded(tf_air_router_t *router, uint32_t session_id, uint32_t action_id) {
    if (router->forwarded_session_id != session_id) {
        memset(router->forwarded_action_ids, 0, sizeof(router->forwarded_action_ids));
        router->forwarded_session_id = session_id;
        router->forwarded_action_cursor = 0U;
    }
    if (is_action_already_forwarded(router, session_id, action_id)) {
        return;
    }
    router->forwarded_action_ids[router->forwarded_action_cursor] = action_id;
    router->forwarded_action_cursor = (router->forwarded_action_cursor + 1U) % 16U;
}

static bool enqueue_action_item(
    tf_air_router_t *router,
    uint8_t msg_type,
    uint32_t session_id,
    uint32_t action_id,
    const uint8_t *mav_bytes,
    uint16_t mav_len
) {
    if (mav_len == 0U || mav_len > TF_AIR_MAX_MAVLINK_FRAME_BYTES) {
        return false;
    }
    for (size_t i = 0U; i < router->action_count; ++i) {
        size_t idx = (router->action_head + i) % TF_AIR_ACTION_QUEUE_CAPACITY;
        if (router->action_queue[idx].valid &&
            router->action_queue[idx].session_id == session_id &&
            router->action_queue[idx].action_id == action_id) {
            router->counters.mode_cmd_dedup_hits++;
            return true;
        }
    }
    if (router->action_count >= TF_AIR_ACTION_QUEUE_CAPACITY) {
        router->counters.action_queue_overflows++;
        return false;
    }
    tf_action_item_t *slot = &router->action_queue[router->action_tail];
    slot->valid = true;
    slot->msg_type = msg_type;
    slot->session_id = session_id;
    slot->action_id = action_id;
    slot->len = mav_len;
    memcpy(slot->mavlink_bytes, mav_bytes, mav_len);
    router->action_tail = (router->action_tail + 1U) % TF_AIR_ACTION_QUEUE_CAPACITY;
    router->action_count++;
    return true;
}

static void update_rc_slot(
    tf_air_router_t *router,
    const uint8_t *rc_mav_bytes,
    uint16_t rc_len,
    uint32_t seq,
    uint32_t local_now_mono_ms
) {
    if (rc_len == 0U || rc_len > TF_AIR_MAX_MAVLINK_FRAME_BYTES) {
        return;
    }
    if (router->latest_rc.valid) {
        router->counters.rc_slot_overwrites++;
    }
    memcpy(router->latest_rc.mavlink_bytes, rc_mav_bytes, rc_len);
    router->latest_rc.len = rc_len;
    router->latest_rc.seq = seq;
    router->latest_rc.received_at_mono_ms = local_now_mono_ms;
    router->latest_rc.valid = true;
}

void tf_air_router_init(tf_air_router_t *router, uint32_t link_stale_ms) {
    if (router == NULL) {
        return;
    }
    memset(router, 0, sizeof(*router));
    tf_session_guard_init(&router->session_guard);
    tf_seq_guard_init(&router->seq_guard, 0x01020304U, TF_SENDER_APP);
    router->link_stale_ms = (link_stale_ms > 0U) ? link_stale_ms : TF_AIR_DEFAULT_LINK_STALE_MS;
}

bool tf_air_router_authorize_session(
    tf_air_router_t *router,
    uint32_t session_id,
    tf_control_transport_t transport
) {
    if (router == NULL) {
        return false;
    }
    if (!tf_session_authorize(&router->session_guard, session_id, transport)) {
        return false;
    }
    tf_seq_guard_init(&router->seq_guard, session_id, TF_SENDER_APP);
    return true;
}

tf_status_t tf_air_router_ingest_packet(
    tf_air_router_t *router,
    const uint8_t *raw_bytes,
    size_t raw_len,
    tf_control_transport_t source_transport,
    uint32_t local_now_mono_ms
) {
    if (router == NULL || raw_bytes == NULL) {
        return TF_ERR_NULL_ARG;
    }

    bool espnow_only = (source_transport == TF_TRANSPORT_ESPNOW);
    tf_frame_view_t view;
    tf_status_t st = tf_frame_parse(raw_bytes, raw_len, espnow_only, &view);
    if (st != TF_OK) {
        router->counters.rx_crc_or_format_drops++;
        return st;
    }

    if (view.sender_id != TF_SENDER_APP) {
        router->counters.rx_session_drops++;
        return TF_ERR_BAD_SENDER;
    }

    /* Extract action_id if applicable before session_guard check */
    uint32_t action_id = 0U;
    tf_mode_event_view_t mode_view;
    tf_action_event_view_t act_view;
    memset(&mode_view, 0, sizeof(mode_view));
    memset(&act_view, 0, sizeof(act_view));

    if (view.msg_type == TF_MSG_MODE_EVENT) {
        st = tf_parse_mode_event_payload(view.payload, view.payload_len, &mode_view);
        if (st != TF_OK) {
            router->counters.rx_crc_or_format_drops++;
            return st;
        }
        action_id = mode_view.action_id;
    } else if (view.msg_type == TF_MSG_ACTION_EVENT || view.msg_type == TF_MSG_EMERGENCY_STOP) {
        st = tf_parse_action_event_payload(view.payload, view.payload_len, &act_view);
        if (st != TF_OK) {
            router->counters.rx_crc_or_format_drops++;
            return st;
        }
        action_id = act_view.action_id;
    } else if (view.msg_type != TF_MSG_RC_DATA) {
        router->counters.rx_crc_or_format_drops++;
        return TF_ERR_BAD_TYPE;
    }

    /* Auto-authorize first session after boot, or allow session rotation/handover
     * once the previous session has been silent for > link_stale_ms (unless emergency-latched). */
    if (!router->emergency.latched && view.session_id != 0U) {
        if (!router->session_guard.active) {
            (void)tf_air_router_authorize_session(router, view.session_id, source_transport);
        } else if ((view.session_id != router->session_guard.session_id ||
                    source_transport != router->session_guard.active_transport) &&
                   router->has_received_packet &&
                   (local_now_mono_ms - router->last_valid_packet_mono_ms) > router->link_stale_ms) {
            router->control_tx_unlocked = false;
            (void)tf_air_router_authorize_session(router, view.session_id, source_transport);
        } else if (router->has_received_packet &&
                   (local_now_mono_ms - router->last_valid_packet_mono_ms) > router->link_stale_ms) {
            /* Relock to read-only if previous control stream went silent > link_stale_ms */
            router->control_tx_unlocked = false;
        }
    }

    if (!tf_session_allow_control_packet(
            &router->session_guard,
            view.session_id,
            view.sender_id,
            source_transport,
            view.msg_type,
            action_id
        )) {
        if (router->emergency.latched) {
            router->counters.rx_emergency_locked_drops++;
        } else {
            router->counters.rx_session_drops++;
        }
        return TF_ERR_BAD_SENDER;
    }

    if (!tf_seq_guard_accept(&router->seq_guard, view.session_id, view.sender_id, view.msg_type, view.seq)) {
        router->counters.rx_seq_drops++;
        return TF_ERR_BAD_SENDER;
    }

    router->has_received_packet = true;
    router->last_valid_packet_mono_ms = local_now_mono_ms;

    if (view.msg_type == TF_MSG_EMERGENCY_STOP) {
        if (act_view.cmd_len > TF_AIR_MAX_MAVLINK_FRAME_BYTES) {
            router->counters.rx_crc_or_format_drops++;
            return TF_ERR_PAYLOAD_BOUNDS;
        }
        router->control_tx_unlocked = true;
        router->latest_rc.valid = false;
        router->action_head = 0U;
        router->action_tail = 0U;
        router->action_count = 0U;

        if (!router->emergency.latched) {
            router->emergency.latched = true;
            router->emergency.forwarded_to_uart = false;
            router->emergency.session_id = view.session_id;
            router->emergency.action_id = act_view.action_id;
            router->emergency.len = act_view.cmd_len;
            memcpy(router->emergency.mavlink_bytes, act_view.cmd_frame, act_view.cmd_len);
            router->emergency.pending_write = true;
        } else if (!router->emergency.forwarded_to_uart &&
                   router->emergency.action_id == act_view.action_id) {
            router->emergency.pending_write = true;
        }
        router->counters.rx_packets_ok++;
        return TF_OK;
    }

    if (view.msg_type == TF_MSG_RC_DATA) {
        update_rc_slot(router, view.payload, view.payload_len, view.seq, local_now_mono_ms);
        router->counters.rx_packets_ok++;
        return TF_OK;
    }

    if (view.msg_type == TF_MSG_MODE_EVENT) {
        /* Unlock FC UART control TX upon explicit flight mode / takeoff command from phone */
        router->control_tx_unlocked = true;
        /* M02: Always update latest RC slot from MODE_EVENT, even if mode command action_id was deduplicated */
        update_rc_slot(router, mode_view.rc_frame, mode_view.rc_len, view.seq, local_now_mono_ms);
        if (is_action_already_forwarded(router, view.session_id, mode_view.action_id)) {
            router->counters.mode_cmd_dedup_hits++;
        } else {
            (void)enqueue_action_item(
                router,
                TF_MSG_MODE_EVENT,
                view.session_id,
                mode_view.action_id,
                mode_view.cmd_frame,
                mode_view.cmd_len
            );
        }
        router->counters.rx_packets_ok++;
        return TF_OK;
    }

    if (view.msg_type == TF_MSG_ACTION_EVENT) {
        /* Unlock FC UART control TX upon explicit ARM / takeoff command from phone */
        router->control_tx_unlocked = true;
        if (!is_action_already_forwarded(router, view.session_id, act_view.action_id)) {
            (void)enqueue_action_item(
                router,
                TF_MSG_ACTION_EVENT,
                view.session_id,
                act_view.action_id,
                act_view.cmd_frame,
                act_view.cmd_len
            );
        }
        router->counters.rx_packets_ok++;
        return TF_OK;
    }

    return TF_ERR_BAD_TYPE;
}

bool tf_air_router_uart_tx_step(
    tf_air_router_t *router,
    uint32_t local_now_mono_ms,
    tf_uart_write_fn_t write_fn,
    void *user_ctx
) {
    if (router == NULL || write_fn == NULL) {
        return false;
    }

    /* Priority 1: Emergency Stop */
    if (router->emergency.latched) {
        if (router->emergency.pending_write && !router->emergency.forwarded_to_uart) {
            int written = write_fn(router->emergency.mavlink_bytes, router->emergency.len, user_ctx);
            if (written == (int)router->emergency.len) {
                router->emergency.forwarded_to_uart = true;
                router->emergency.pending_write = false;
                tf_session_mark_emergency_forwarded(
                    &router->session_guard,
                    router->emergency.session_id,
                    router->emergency.action_id
                );
                mark_action_forwarded(router, router->emergency.session_id, router->emergency.action_id);
                router->counters.uart_frames_written++;
                return true;
            }
            router->counters.uart_write_errors++;
        }
        return false;
    }

    /* Priority 2: Bounded Action / Mode Queue */
    if (router->action_count > 0U) {
        tf_action_item_t *item = &router->action_queue[router->action_head];
        if (item->valid) {
            int written = write_fn(item->mavlink_bytes, item->len, user_ctx);
            if (written == (int)item->len) {
                mark_action_forwarded(router, item->session_id, item->action_id);
                item->valid = false;
                router->action_head = (router->action_head + 1U) % TF_AIR_ACTION_QUEUE_CAPACITY;
                router->action_count--;
                router->counters.uart_frames_written++;
                return true;
            }
            router->counters.uart_write_errors++;
            return false;
        }
    }

    /* Priority 3: Single Latest RC Slot (with link_stale_ms expiration guard T06 + Read-Only pre-takeoff guard) */
    if (router->latest_rc.valid) {
        uint32_t age_ms = local_now_mono_ms - router->latest_rc.received_at_mono_ms;
        if (age_ms > router->link_stale_ms) {
            router->latest_rc.valid = false;
            router->control_tx_unlocked = false;
            router->counters.rc_stale_expirations++;
            return false;
        }
        if (!router->control_tx_unlocked) {
            router->latest_rc.valid = false;
            router->counters.rc_readonly_drops++;
            return false;
        }
        int written = write_fn(router->latest_rc.mavlink_bytes, router->latest_rc.len, user_ctx);
        if (written == (int)router->latest_rc.len) {
            router->latest_rc.valid = false;
            router->counters.uart_frames_written++;
            return true;
        }
        router->counters.uart_write_errors++;
    } else if (router->control_tx_unlocked && router->has_received_packet) {
        if ((local_now_mono_ms - router->last_valid_packet_mono_ms) > router->link_stale_ms) {
            router->control_tx_unlocked = false;
        }
    }

    return false;
}

tf_status_t tf_air_router_pack_telemetry(
    tf_air_router_t *router,
    const uint8_t *uart_rx_bytes,
    uint16_t uart_rx_len,
    uint32_t local_now_mono_ms,
    uint8_t *out_tf_buf,
    size_t out_capacity,
    size_t *out_written
) {
    if (router == NULL || uart_rx_bytes == NULL || out_tf_buf == NULL || out_written == NULL) {
        return TF_ERR_NULL_ARG;
    }
    uint32_t sess = router->session_guard.active ? router->session_guard.session_id : 0x01020304U;
    router->tx_telemetry_seq++;
    return tf_frame_encode(
        TF_MSG_TELEMETRY_RAW,
        0U,
        TF_SENDER_AIR,
        router->tx_telemetry_seq,
        sess,
        local_now_mono_ms,
        uart_rx_bytes,
        uart_rx_len,
        out_tf_buf,
        out_capacity,
        out_written
    );
}
