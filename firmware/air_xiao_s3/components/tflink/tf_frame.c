#include "tf_frame.h"
#include "crc_x25.h"
#include <string.h>

uint16_t tf_read_u16_le(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8u));
}

uint32_t tf_read_u32_le(const uint8_t *p) {
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8u) |
           ((uint32_t)p[2] << 16u) |
           ((uint32_t)p[3] << 24u);
}

void tf_write_u16_le(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8u) & 0xFFu);
}

void tf_write_u32_le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8u) & 0xFFu);
    p[2] = (uint8_t)((v >> 16u) & 0xFFu);
    p[3] = (uint8_t)((v >> 24u) & 0xFFu);
}

bool tf_is_valid_msg_type(uint8_t msg_type) {
    switch (msg_type) {
        case TF_MSG_RC_DATA:
        case TF_MSG_MODE_EVENT:
        case TF_MSG_ACTION_EVENT:
        case TF_MSG_EMERGENCY_STOP:
        case TF_MSG_TELEMETRY_RAW:
        case TF_MSG_VIDEO_FRAME_CHUNK:
            return true;
        default:
            return false;
    }
}

size_t tf_max_payload_for_type(uint8_t msg_type) {
    if (msg_type == TF_MSG_VIDEO_FRAME_CHUNK) {
        return TF_MAX_VIDEO_PAYLOAD_BYTES;
    }
    if (tf_is_valid_msg_type(msg_type)) {
        return TF_MAX_CONTROL_PAYLOAD_BYTES;
    }
    return 0u;
}

static bool tf_is_valid_sender(uint8_t sender_id) {
    return sender_id == TF_SENDER_APP ||
           sender_id == TF_SENDER_AIR ||
           sender_id == TF_SENDER_GROUND_DIAG;
}

static tf_status_t tf_validate_type_specific_payload(uint8_t msg_type, const uint8_t *payload, uint16_t payload_len) {
    if (payload_len == 0u) {
        return TF_ERR_PAYLOAD_BOUNDS;
    }
    switch (msg_type) {
        case TF_MSG_RC_DATA:
            /* Minimum MAVLink 2 frame is 12B framing + >=1B payload; RC_CHANNELS_OVERRIDE is >=30B */
            if (payload_len < 13u || payload[0] != 0xFDu) {
                return TF_ERR_TYPE_LAYOUT;
            }
            return TF_OK;
        case TF_MSG_MODE_EVENT: {
            tf_mode_event_view_t mv;
            return tf_parse_mode_event_payload(payload, payload_len, &mv);
        }
        case TF_MSG_ACTION_EVENT:
        case TF_MSG_EMERGENCY_STOP: {
            tf_action_event_view_t av;
            return tf_parse_action_event_payload(payload, payload_len, &av);
        }
        case TF_MSG_TELEMETRY_RAW:
            return TF_OK;
        case TF_MSG_VIDEO_FRAME_CHUNK: {
            tf_video_chunk_view_t vv;
            return tf_parse_video_chunk_payload(payload, payload_len, &vv);
        }
        default:
            return TF_ERR_BAD_TYPE;
    }
}

tf_status_t tf_frame_parse(const uint8_t *buf, size_t len, bool espnow_only, tf_frame_view_t *out) {
    if (buf == NULL || out == NULL) {
        return TF_ERR_NULL_ARG;
    }
    /* Step 1: Minimum size check */
    if (len < TF_OVERHEAD_BYTES) {
        return TF_ERR_TOO_SHORT;
    }
    /* Step 2: Magic, Version=3, msg_type whitelist, flags=0 */
    if (buf[0] != TF_MAGIC_0 || buf[1] != TF_MAGIC_1) {
        return TF_ERR_BAD_MAGIC;
    }
    if (buf[2] != TF_PROTOCOL_VERSION) {
        return TF_ERR_BAD_VERSION;
    }
    uint8_t msg_type = buf[3];
    if (!tf_is_valid_msg_type(msg_type)) {
        return TF_ERR_BAD_TYPE;
    }
    uint8_t flags = buf[4];
    if (flags != 0u) {
        return TF_ERR_BAD_FLAGS;
    }
    uint8_t sender_id = buf[5];
    if (!tf_is_valid_sender(sender_id)) {
        return TF_ERR_BAD_SENDER;
    }
    /* Step 3: Payload length & transport max bounds check BEFORE reading payload */
    uint16_t payload_len = tf_read_u16_le(&buf[6]);
    size_t expected_total = TF_OVERHEAD_BYTES + (size_t)payload_len;
    if (len != expected_total) {
        return TF_ERR_LENGTH_MISMATCH;
    }
    if (espnow_only && (len > TF_MAX_CONTROL_FRAME_BYTES || msg_type == TF_MSG_VIDEO_FRAME_CHUNK)) {
        return TF_ERR_PAYLOAD_BOUNDS;
    }
    size_t max_payload = tf_max_payload_for_type(msg_type);
    if ((size_t)payload_len > max_payload || payload_len == 0u) {
        return TF_ERR_PAYLOAD_BOUNDS;
    }
    /* Step 4: CRC-16/X25 check */
    uint16_t wire_crc = tf_read_u16_le(&buf[TF_HEADER_BYTES + payload_len]);
    uint16_t calc_crc = tf_crc16_x25(buf, TF_HEADER_BYTES + payload_len);
    if (wire_crc != calc_crc) {
        return TF_ERR_BAD_CRC;
    }
    const uint8_t *payload = &buf[TF_HEADER_BYTES];
    tf_status_t layout_st = tf_validate_type_specific_payload(msg_type, payload, payload_len);
    if (layout_st != TF_OK) {
        return layout_st;
    }

    out->version = buf[2];
    out->msg_type = msg_type;
    out->flags = flags;
    out->sender_id = sender_id;
    out->payload_len = payload_len;
    out->seq = tf_read_u32_le(&buf[8]);
    out->session_id = tf_read_u32_le(&buf[12]);
    out->sender_mono_ms = tf_read_u32_le(&buf[16]);
    out->payload = payload;
    out->crc16 = wire_crc;
    return TF_OK;
}

tf_status_t tf_frame_encode(
    uint8_t msg_type,
    uint8_t flags,
    uint8_t sender_id,
    uint32_t seq,
    uint32_t session_id,
    uint32_t sender_mono_ms,
    const uint8_t *payload,
    uint16_t payload_len,
    uint8_t *out_buf,
    size_t out_cap,
    size_t *out_len
) {
    if (payload == NULL || out_buf == NULL || out_len == NULL) {
        return TF_ERR_NULL_ARG;
    }
    if (!tf_is_valid_msg_type(msg_type)) {
        return TF_ERR_BAD_TYPE;
    }
    if (flags != 0u) {
        return TF_ERR_BAD_FLAGS;
    }
    if (!tf_is_valid_sender(sender_id)) {
        return TF_ERR_BAD_SENDER;
    }
    size_t max_payload = tf_max_payload_for_type(msg_type);
    if (payload_len == 0u || (size_t)payload_len > max_payload) {
        return TF_ERR_PAYLOAD_BOUNDS;
    }
    tf_status_t layout_st = tf_validate_type_specific_payload(msg_type, payload, payload_len);
    if (layout_st != TF_OK) {
        return layout_st;
    }
    size_t total_len = TF_OVERHEAD_BYTES + (size_t)payload_len;
    if (out_cap < total_len) {
        return TF_ERR_BUFFER_TOO_SMALL;
    }

    out_buf[0] = TF_MAGIC_0;
    out_buf[1] = TF_MAGIC_1;
    out_buf[2] = TF_PROTOCOL_VERSION;
    out_buf[3] = msg_type;
    out_buf[4] = flags;
    out_buf[5] = sender_id;
    tf_write_u16_le(&out_buf[6], payload_len);
    tf_write_u32_le(&out_buf[8], seq);
    tf_write_u32_le(&out_buf[12], session_id);
    tf_write_u32_le(&out_buf[16], sender_mono_ms);
    memcpy(&out_buf[TF_HEADER_BYTES], payload, payload_len);

    uint16_t crc = tf_crc16_x25(out_buf, TF_HEADER_BYTES + (size_t)payload_len);
    tf_write_u16_le(&out_buf[TF_HEADER_BYTES + payload_len], crc);
    *out_len = total_len;
    return TF_OK;
}

tf_status_t tf_parse_mode_event_payload(const uint8_t *payload, uint16_t payload_len, tf_mode_event_view_t *out) {
    if (payload == NULL || out == NULL) {
        return TF_ERR_NULL_ARG;
    }
    if (payload_len <= 8u) {
        return TF_ERR_TYPE_LAYOUT;
    }
    uint32_t action_id = tf_read_u32_le(&payload[0]);
    uint16_t cmd_len = tf_read_u16_le(&payload[4]);
    uint16_t rc_len = tf_read_u16_le(&payload[6]);
    if (cmd_len == 0u || rc_len == 0u) {
        return TF_ERR_TYPE_LAYOUT;
    }
    if ((uint32_t)payload_len != (8u + (uint32_t)cmd_len + (uint32_t)rc_len)) {
        return TF_ERR_TYPE_LAYOUT;
    }
    const uint8_t *cmd_frame = &payload[8];
    const uint8_t *rc_frame = &payload[8u + cmd_len];
    /* Both embedded frames must start with MAVLink 2 magic 0xFD and match their MAVLink length header */
    if (cmd_len < 13u || cmd_frame[0] != 0xFDu || ((uint16_t)cmd_frame[1] + 12u) != cmd_len) {
        return TF_ERR_TYPE_LAYOUT;
    }
    if (rc_len < 13u || rc_frame[0] != 0xFDu || ((uint16_t)rc_frame[1] + 12u) != rc_len) {
        return TF_ERR_TYPE_LAYOUT;
    }
    out->action_id = action_id;
    out->cmd_len = cmd_len;
    out->rc_len = rc_len;
    out->cmd_frame = cmd_frame;
    out->rc_frame = rc_frame;
    return TF_OK;
}

tf_status_t tf_parse_action_event_payload(const uint8_t *payload, uint16_t payload_len, tf_action_event_view_t *out) {
    if (payload == NULL || out == NULL) {
        return TF_ERR_NULL_ARG;
    }
    if (payload_len <= 4u) {
        return TF_ERR_TYPE_LAYOUT;
    }
    uint32_t action_id = tf_read_u32_le(&payload[0]);
    uint16_t cmd_len = (uint16_t)(payload_len - 4u);
    const uint8_t *cmd_frame = &payload[4];
    if (cmd_len < 13u || cmd_frame[0] != 0xFDu || ((uint16_t)cmd_frame[1] + 12u) != cmd_len) {
        return TF_ERR_TYPE_LAYOUT;
    }
    out->action_id = action_id;
    out->cmd_len = cmd_len;
    out->cmd_frame = cmd_frame;
    return TF_OK;
}

tf_status_t tf_parse_video_chunk_payload(const uint8_t *payload, uint16_t payload_len, tf_video_chunk_view_t *out) {
    if (payload == NULL || out == NULL) {
        return TF_ERR_NULL_ARG;
    }
    if (payload_len <= TF_VIDEO_HEADER_BYTES || payload_len > TF_MAX_VIDEO_PAYLOAD_BYTES) {
        return TF_ERR_TYPE_LAYOUT;
    }
    uint32_t frame_id = tf_read_u32_le(&payload[0]);
    uint16_t chunk_index = tf_read_u16_le(&payload[4]);
    uint16_t chunk_count = tf_read_u16_le(&payload[6]);
    uint32_t jpeg_total_length = tf_read_u32_le(&payload[8]);
    uint32_t capture_mono_ms = tf_read_u32_le(&payload[12]);
    uint16_t slice_len = (uint16_t)(payload_len - TF_VIDEO_HEADER_BYTES);
    if (chunk_count == 0u || chunk_index >= chunk_count || jpeg_total_length == 0u || slice_len > TF_MAX_VIDEO_SLICE_BYTES) {
        return TF_ERR_TYPE_LAYOUT;
    }
    out->frame_id = frame_id;
    out->chunk_index = chunk_index;
    out->chunk_count = chunk_count;
    out->jpeg_total_length = jpeg_total_length;
    out->capture_mono_ms = capture_mono_ms;
    out->slice_len = slice_len;
    out->slice_bytes = &payload[TF_VIDEO_HEADER_BYTES];
    return TF_OK;
}
