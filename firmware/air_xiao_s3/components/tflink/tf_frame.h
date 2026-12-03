#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TF_MAGIC_0 0x54u /* 'T' */
#define TF_MAGIC_1 0x46u /* 'F' */
#define TF_PROTOCOL_VERSION 0x03u
#define TF_HEADER_BYTES 20u
#define TF_CRC_BYTES 2u
#define TF_OVERHEAD_BYTES (TF_HEADER_BYTES + TF_CRC_BYTES)
#define TF_MAX_CONTROL_FRAME_BYTES 250u
#define TF_MAX_CONTROL_PAYLOAD_BYTES (TF_MAX_CONTROL_FRAME_BYTES - TF_OVERHEAD_BYTES) /* 228 */
#define TF_MAX_VIDEO_FRAME_BYTES 1200u
#define TF_MAX_VIDEO_PAYLOAD_BYTES (TF_MAX_VIDEO_FRAME_BYTES - TF_OVERHEAD_BYTES) /* 1178 */
#define TF_VIDEO_HEADER_BYTES 16u
#define TF_MAX_VIDEO_SLICE_BYTES (TF_MAX_VIDEO_PAYLOAD_BYTES - TF_VIDEO_HEADER_BYTES) /* 1162 */

typedef enum {
    TF_MSG_RC_DATA = 0x01,
    TF_MSG_MODE_EVENT = 0x02,
    TF_MSG_ACTION_EVENT = 0x03,
    TF_MSG_EMERGENCY_STOP = 0x04,
    TF_MSG_TELEMETRY_RAW = 0x10,
    TF_MSG_VIDEO_FRAME_CHUNK = 0x20
} tf_msg_type_t;

typedef enum {
    TF_SENDER_APP = 1,
    TF_SENDER_AIR = 2,
    TF_SENDER_GROUND_DIAG = 3
} tf_sender_id_t;

typedef enum {
    TF_OK = 0,
    TF_ERR_NULL_ARG = -1,
    TF_ERR_TOO_SHORT = -2,
    TF_ERR_BAD_MAGIC = -3,
    TF_ERR_BAD_VERSION = -4,
    TF_ERR_BAD_TYPE = -5,
    TF_ERR_BAD_FLAGS = -6,
    TF_ERR_BAD_SENDER = -7,
    TF_ERR_LENGTH_MISMATCH = -8,
    TF_ERR_PAYLOAD_BOUNDS = -9,
    TF_ERR_BAD_CRC = -10,
    TF_ERR_TYPE_LAYOUT = -11,
    TF_ERR_BUFFER_TOO_SMALL = -12
} tf_status_t;

typedef struct {
    uint8_t version;
    uint8_t msg_type;
    uint8_t flags;
    uint8_t sender_id;
    uint16_t payload_len;
    uint32_t seq;
    uint32_t session_id;
    uint32_t sender_mono_ms;
    const uint8_t *payload;
    uint16_t crc16;
} tf_frame_view_t;

typedef struct {
    uint32_t action_id;
    uint16_t cmd_len;
    uint16_t rc_len;
    const uint8_t *cmd_frame;
    const uint8_t *rc_frame;
} tf_mode_event_view_t;

typedef struct {
    uint32_t action_id;
    uint16_t cmd_len;
    const uint8_t *cmd_frame;
} tf_action_event_view_t;

typedef struct {
    uint32_t frame_id;
    uint16_t chunk_index;
    uint16_t chunk_count;
    uint32_t jpeg_total_length;
    uint32_t capture_mono_ms;
    uint16_t slice_len;
    const uint8_t *slice_bytes;
} tf_video_chunk_view_t;

uint16_t tf_read_u16_le(const uint8_t *p);
uint32_t tf_read_u32_le(const uint8_t *p);
void tf_write_u16_le(uint8_t *p, uint16_t v);
void tf_write_u32_le(uint8_t *p, uint32_t v);

bool tf_is_valid_msg_type(uint8_t msg_type);
size_t tf_max_payload_for_type(uint8_t msg_type);

/**
 * Validate and zero-copy parse a complete TFLink v0x03 frame.
 * If espnow_only is true, rejects any frame > 250 bytes or type == VIDEO_FRAME_CHUNK.
 */
tf_status_t tf_frame_parse(const uint8_t *buf, size_t len, bool espnow_only, tf_frame_view_t *out);

/**
 * Encode a TFLink v0x03 frame into out_buf.
 */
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
);

tf_status_t tf_parse_mode_event_payload(const uint8_t *payload, uint16_t payload_len, tf_mode_event_view_t *out);
tf_status_t tf_parse_action_event_payload(const uint8_t *payload, uint16_t payload_len, tf_action_event_view_t *out);
tf_status_t tf_parse_video_chunk_payload(const uint8_t *payload, uint16_t payload_len, tf_video_chunk_view_t *out);

#ifdef __cplusplus
}
#endif
