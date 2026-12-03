#include "sequence_guard.h"
#include "tf_frame.h"
#include <stddef.h>

static const uint8_t k_tracked_types[TF_SEQ_TRACKED_TYPES] = {
    TF_MSG_RC_DATA,
    TF_MSG_MODE_EVENT,
    TF_MSG_ACTION_EVENT,
    TF_MSG_EMERGENCY_STOP,
    TF_MSG_TELEMETRY_RAW,
    TF_MSG_VIDEO_FRAME_CHUNK
};

void tf_seq_guard_init(tf_seq_guard_t *guard, uint32_t session_id, uint8_t sender_id) {
    if (guard == NULL) {
        return;
    }
    guard->session_id = session_id;
    guard->sender_id = sender_id;
    for (size_t i = 0u; i < TF_SEQ_TRACKED_TYPES; ++i) {
        guard->slots[i].msg_type = k_tracked_types[i];
        guard->slots[i].initialized = false;
        guard->slots[i].last_seq = 0u;
    }
}

bool tf_seq_is_newer(uint32_t candidate_seq, uint32_t last_seq) {
    uint32_t diff_u = candidate_seq - last_seq;
    int32_t diff_s = (int32_t)diff_u;
    return (diff_s > 0) && (diff_u <= TF_SEQ_MAX_JUMP);
}

bool tf_seq_guard_accept(tf_seq_guard_t *guard, uint32_t session_id, uint8_t sender_id, uint8_t msg_type, uint32_t seq) {
    if (guard == NULL || session_id == 0u) {
        return false;
    }
    if (guard->session_id != session_id || guard->sender_id != sender_id) {
        return false;
    }
    for (size_t i = 0u; i < TF_SEQ_TRACKED_TYPES; ++i) {
        if (guard->slots[i].msg_type == msg_type) {
            if (!guard->slots[i].initialized) {
                guard->slots[i].initialized = true;
                guard->slots[i].last_seq = seq;
                return true;
            }
            if (tf_seq_is_newer(seq, guard->slots[i].last_seq)) {
                guard->slots[i].last_seq = seq;
                return true;
            }
            return false;
        }
    }
    return false;
}
