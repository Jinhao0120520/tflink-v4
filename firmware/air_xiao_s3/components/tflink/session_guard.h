#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    TF_TRANSPORT_NONE = 0,
    TF_TRANSPORT_WIFI_UDP = 1,
    TF_TRANSPORT_ESPNOW = 2
} tf_control_transport_t;

typedef struct {
    bool active;
    uint32_t session_id;
    tf_control_transport_t active_transport;
    bool emergency_latched;
    uint32_t emergency_action_id;
    bool emergency_uart_forwarded;
} tf_session_guard_t;

void tf_session_guard_init(tf_session_guard_t *guard);
bool tf_session_authorize(tf_session_guard_t *guard, uint32_t new_session_id, tf_control_transport_t transport);
bool tf_session_allow_control_packet(
    tf_session_guard_t *guard,
    uint32_t session_id,
    uint8_t sender_id,
    tf_control_transport_t source_transport,
    uint8_t msg_type,
    uint32_t action_id
);
void tf_session_mark_emergency_forwarded(tf_session_guard_t *guard, uint32_t session_id, uint32_t action_id);
bool tf_session_reset_emergency(tf_session_guard_t *guard, bool fc_confirmed_disarmed);

#ifdef __cplusplus
}
#endif
