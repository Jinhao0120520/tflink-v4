#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define APP_PROTOCOL_MAGIC 0x4452u
#define APP_PROTOCOL_VERSION 1u
#define APP_CONTROL_PACKET_SIZE 36u
#define APP_CONTROL_FLAG_HOLD 0x0001u
#define APP_CONTROL_FLAG_ENABLED 0x0002u

typedef enum {
    APP_MESSAGE_CONTROL = 1,
    APP_MESSAGE_HEARTBEAT = 2,
    APP_MESSAGE_SAFETY = 3,
} app_message_type_t;

typedef struct {
    uint32_t sequence;
    uint64_t sender_timestamp_ms;
    float horizontal_x;
    float horizontal_y;
    int8_t vertical_level;
    float yaw;
    uint8_t mode;
    uint16_t flags;
    int64_t received_at_us;
} app_control_command_t;

bool app_protocol_decode_control(
    const uint8_t *data,
    size_t length,
    int64_t received_at_us,
    app_control_command_t *out_command
);
