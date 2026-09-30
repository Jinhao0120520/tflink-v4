#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "app_protocol.h"
#include "config_store.h"
#include "flight_safety.h"

typedef struct {
    bool connected;
    bool guided;
    bool armed;
    bool gps_valid;
    uint8_t gps_fix_type;
    uint8_t satellites_visible;
    bool altitude_valid;
    float relative_altitude_m;
    uint8_t target_system;
    uint8_t target_component;
    int64_t last_heartbeat_us;
} mavlink_fc_state_t;

void mavlink_bridge_init(void);
void mavlink_bridge_feed(const uint8_t *bytes, size_t length, int64_t now_us);
mavlink_fc_state_t mavlink_bridge_get_state(int64_t now_us);
void mavlink_bridge_send_heartbeat(void);
void mavlink_bridge_request_required_telemetry(void);
bool mavlink_bridge_control_step(const app_control_command_t *latest,
                                 bool command_fresh,
                                 const drone_config_t *config,
                                 flight_safety_state_t *safety,
                                 int64_t now_us);
