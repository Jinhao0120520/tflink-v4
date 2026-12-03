#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TF_SEQ_MAX_JUMP 65536u
#define TF_SEQ_TRACKED_TYPES 6u

typedef struct {
    uint8_t msg_type;
    bool initialized;
    uint32_t last_seq;
} tf_seq_slot_t;

typedef struct {
    uint32_t session_id;
    uint8_t sender_id;
    tf_seq_slot_t slots[TF_SEQ_TRACKED_TYPES];
} tf_seq_guard_t;

void tf_seq_guard_init(tf_seq_guard_t *guard, uint32_t session_id, uint8_t sender_id);

/**
 * Pure helper: returns true if candidate_seq is strictly newer than last_seq
 * under modulo-2^32 signed difference and within TF_SEQ_MAX_JUMP.
 */
bool tf_seq_is_newer(uint32_t candidate_seq, uint32_t last_seq);

/**
 * Check and advance sequence number for (session_id, sender_id, msg_type).
 */
bool tf_seq_guard_accept(tf_seq_guard_t *guard, uint32_t session_id, uint8_t sender_id, uint8_t msg_type, uint32_t seq);

#ifdef __cplusplus
}
#endif
