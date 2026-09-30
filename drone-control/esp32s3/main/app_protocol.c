#include "app_protocol.h"

#include <math.h>
#include <string.h>

static uint16_t read_u16_be(const uint8_t *p) {
    return ((uint16_t)p[0] << 8) | p[1];
}

static uint32_t read_u32_be(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | p[3];
}

static uint64_t read_u64_be(const uint8_t *p) {
    return ((uint64_t)read_u32_be(p) << 32) | read_u32_be(p + 4);
}

static float read_f32_be(const uint8_t *p) {
    const uint32_t bits = read_u32_be(p);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static uint32_t crc32(const uint8_t *data, size_t length) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            const uint32_t mask = (uint32_t)-(int32_t)(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

bool app_protocol_decode_control(
    const uint8_t *data,
    size_t length,
    int64_t received_at_us,
    app_control_command_t *out_command
) {
    if (data == NULL || out_command == NULL || length != APP_CONTROL_PACKET_SIZE) {
        return false;
    }
    if (read_u16_be(data) != APP_PROTOCOL_MAGIC ||
        data[2] != APP_PROTOCOL_VERSION || data[3] != APP_MESSAGE_CONTROL) {
        return false;
    }
    if (crc32(data, length - 4) != read_u32_be(data + length - 4)) {
        return false;
    }

    app_control_command_t value = {
        .sequence = read_u32_be(data + 4),
        .sender_timestamp_ms = read_u64_be(data + 8),
        .horizontal_x = read_f32_be(data + 16),
        .horizontal_y = read_f32_be(data + 20),
        .vertical_level = (int8_t)data[24],
        .yaw = read_f32_be(data + 25),
        .mode = data[29],
        .flags = read_u16_be(data + 30),
        .received_at_us = received_at_us,
    };
    if (!isfinite(value.horizontal_x) || !isfinite(value.horizontal_y) ||
        !isfinite(value.yaw) || fabsf(value.horizontal_x) > 1.0f ||
        fabsf(value.horizontal_y) > 1.0f || fabsf(value.yaw) > 1.0f ||
        value.vertical_level < -8 || value.vertical_level > 8) {
        return false;
    }
    *out_command = value;
    return true;
}
