#include "session_guard.h"
#include "tf_frame.h"
#include <stddef.h>

void tf_session_guard_init(tf_session_guard_t *guard) {
    if (guard == NULL) {
        return;
    }
    guard->active = false;
    guard->session_id = 0u;
    guard->active_transport = TF_TRANSPORT_NONE;
    guard->emergency_latched = false;
    guard->emergency_action_id = 0u;
    guard->emergency_uart_forwarded = false;
}

bool tf_session_authorize(tf_session_guard_t *guard, uint32_t new_session_id, tf_control_transport_t transport) {
    if (guard == NULL || new_session_id == 0u || transport == TF_TRANSPORT_NONE) {
        return false;
    }
    /* §3.5 / §7.3: Emergency latch cannot be cleared automatically by reconnecting */
    if (guard->emergency_latched) {
        return false;
    }
    if (guard->active && guard->session_id == new_session_id && guard->active_transport != transport) {
        /* Explicit transport switch within the same authorized session requires re-auth or new session */
        guard->active_transport = transport;
        return true;
    }
    guard->active = true;
    guard->session_id = new_session_id;
    guard->active_transport = transport;
    return true;
}

bool tf_session_allow_control_packet(
    tf_session_guard_t *guard,
    uint32_t session_id,
    uint8_t sender_id,
    tf_control_transport_t source_transport,
    uint8_t msg_type,
    uint32_t action_id
) {
    if (guard == NULL || !guard->active) {
        return false;
    }
    if (sender_id != TF_SENDER_APP || session_id != guard->session_id || source_transport != guard->active_transport) {
        return false;
    }
    if (msg_type == TF_MSG_EMERGENCY_STOP) {
        if (!guard->emergency_latched) {
            guard->emergency_latched = true;
            guard->emergency_action_id = action_id;
            guard->emergency_uart_forwarded = false;
            return true;
        }
        /* §7.3: Allow redundant retries of the SAME emergency action_id until UART TX completes once */
        if (guard->emergency_action_id == action_id && !guard->emergency_uart_forwarded) {
            return true;
        }
        return false;
    }
    /* Once emergency latch is active, reject all RC_DATA, MODE_EVENT, ACTION_EVENT */
    if (guard->emergency_latched) {
        return false;
    }
    return (msg_type == TF_MSG_RC_DATA ||
            msg_type == TF_MSG_MODE_EVENT ||
            msg_type == TF_MSG_ACTION_EVENT);
}

void tf_session_mark_emergency_forwarded(tf_session_guard_t *guard, uint32_t session_id, uint32_t action_id) {
    if (guard == NULL) {
        return;
    }
    if (guard->emergency_latched && guard->session_id == session_id && guard->emergency_action_id == action_id) {
        guard->emergency_uart_forwarded = true;
    }
}

bool tf_session_reset_emergency(tf_session_guard_t *guard, bool fc_confirmed_disarmed) {
    if (guard == NULL || !fc_confirmed_disarmed) {
        return false;
    }
    guard->emergency_latched = false;
    guard->emergency_action_id = 0u;
    guard->emergency_uart_forwarded = false;
    guard->active = false;
    guard->session_id = 0u;
    guard->active_transport = TF_TRANSPORT_NONE;
    return true;
}
