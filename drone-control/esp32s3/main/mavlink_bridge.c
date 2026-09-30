#include "mavlink_bridge.h"

#include <math.h>
#include <string.h>
#include "esp_timer.h"
#include "fc_uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "common/mavlink.h"

#define BRIDGE_SYSTEM_ID 255
#define BRIDGE_COMPONENT_ID MAV_COMP_ID_MISSIONPLANNER
#define FC_DEFAULT_SYSTEM_ID 1
#define FC_DEFAULT_COMPONENT_ID MAV_COMP_ID_AUTOPILOT1
#define FC_HEARTBEAT_TIMEOUT_US 3000000LL
#define ARDUCOPTER_GUIDED_MODE 4U
#define VELOCITY_YAWRATE_TYPE_MASK 1479U
#define MAX_YAW_RATE_RPS 0.5235988f

static mavlink_fc_state_t fc_state;
static SemaphoreHandle_t state_mutex;
static int64_t next_guided_request_us;

static float clampf(float value, float minimum, float maximum) {
    return fminf(maximum, fmaxf(minimum, value));
}

static void write_message(mavlink_message_t *message) {
    uint8_t packet[MAVLINK_MAX_PACKET_LEN];
    const uint16_t length = mavlink_msg_to_send_buffer(packet, message);
    fc_uart_write(packet, length);
}

static void target_ids(uint8_t *system_id, uint8_t *component_id) {
    xSemaphoreTake(state_mutex, portMAX_DELAY);
    *system_id = fc_state.target_system ? fc_state.target_system : FC_DEFAULT_SYSTEM_ID;
    *component_id = fc_state.target_component ? fc_state.target_component : FC_DEFAULT_COMPONENT_ID;
    xSemaphoreGive(state_mutex);
}

void mavlink_bridge_init(void) {
    memset(&fc_state, 0, sizeof(fc_state));
    fc_state.target_system = FC_DEFAULT_SYSTEM_ID;
    fc_state.target_component = FC_DEFAULT_COMPONENT_ID;
    state_mutex = xSemaphoreCreateMutex();
}

void mavlink_bridge_feed(const uint8_t *bytes, size_t length, int64_t now_us) {
    if (bytes == NULL || state_mutex == NULL) return;
    mavlink_message_t message;
    mavlink_status_t status;
    for (size_t index = 0; index < length; ++index) {
        if (!mavlink_parse_char(MAVLINK_COMM_0, bytes[index], &message, &status)) continue;
        xSemaphoreTake(state_mutex, portMAX_DELAY);
        if (message.msgid == MAVLINK_MSG_ID_HEARTBEAT &&
            message.compid == MAV_COMP_ID_AUTOPILOT1) {
            mavlink_heartbeat_t heartbeat;
            mavlink_msg_heartbeat_decode(&message, &heartbeat);
            fc_state.target_system = message.sysid;
            fc_state.target_component = message.compid;
            fc_state.last_heartbeat_us = now_us;
            fc_state.connected = true;
            fc_state.guided = heartbeat.custom_mode == ARDUCOPTER_GUIDED_MODE;
            fc_state.armed = (heartbeat.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
        } else if (message.msgid == MAVLINK_MSG_ID_GPS_RAW_INT) {
            mavlink_gps_raw_int_t gps;
            mavlink_msg_gps_raw_int_decode(&message, &gps);
            fc_state.gps_fix_type = gps.fix_type;
            fc_state.satellites_visible = gps.satellites_visible;
            fc_state.gps_valid = gps.fix_type >= GPS_FIX_TYPE_3D_FIX &&
                                 gps.satellites_visible != UINT8_MAX &&
                                 gps.satellites_visible >= 6;
        } else if (message.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT) {
            mavlink_global_position_int_t position;
            mavlink_msg_global_position_int_decode(&message, &position);
            fc_state.relative_altitude_m = position.relative_alt / 1000.0f;
            fc_state.altitude_valid = true;
        }
        xSemaphoreGive(state_mutex);
    }
}

mavlink_fc_state_t mavlink_bridge_get_state(int64_t now_us) {
    mavlink_fc_state_t result = {0};
    if (state_mutex == NULL) return result;
    xSemaphoreTake(state_mutex, portMAX_DELAY);
    result = fc_state;
    xSemaphoreGive(state_mutex);
    result.connected = result.last_heartbeat_us > 0 &&
                       now_us - result.last_heartbeat_us <= FC_HEARTBEAT_TIMEOUT_US;
    if (!result.connected) {
        result.guided = false;
        result.altitude_valid = false;
    }
    return result;
}

void mavlink_bridge_send_heartbeat(void) {
    mavlink_message_t message;
    mavlink_msg_heartbeat_pack(BRIDGE_SYSTEM_ID, BRIDGE_COMPONENT_ID, &message,
                               MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0,
                               MAV_STATE_ACTIVE);
    write_message(&message);
}

static void send_command_long(uint16_t command, float param1, float param2) {
    uint8_t system_id, component_id;
    target_ids(&system_id, &component_id);
    mavlink_message_t message;
    mavlink_msg_command_long_pack(BRIDGE_SYSTEM_ID, BRIDGE_COMPONENT_ID, &message,
                                  system_id, component_id, command, 0,
                                  param1, param2, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    write_message(&message);
}

static void request_interval(uint32_t message_id, float interval_us) {
    send_command_long(MAV_CMD_SET_MESSAGE_INTERVAL, (float)message_id, interval_us);
}

void mavlink_bridge_request_required_telemetry(void) {
    request_interval(MAVLINK_MSG_ID_HEARTBEAT, 1000000.0f);
    request_interval(MAVLINK_MSG_ID_SYS_STATUS, 500000.0f);
    request_interval(MAVLINK_MSG_ID_GPS_RAW_INT, 500000.0f);
    request_interval(MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 100000.0f);
    request_interval(MAVLINK_MSG_ID_VFR_HUD, 200000.0f);
}

static void send_velocity(float forward_mps, float right_mps,
                          float down_mps, float yaw_rate_rps) {
    uint8_t system_id, component_id;
    target_ids(&system_id, &component_id);
    mavlink_message_t message;
    mavlink_msg_set_position_target_local_ned_pack(
        BRIDGE_SYSTEM_ID, BRIDGE_COMPONENT_ID, &message,
        (uint32_t)(esp_timer_get_time() / 1000), system_id, component_id,
        MAV_FRAME_BODY_OFFSET_NED, VELOCITY_YAWRATE_TYPE_MASK,
        0.0f, 0.0f, 0.0f, forward_mps, right_mps, down_mps,
        0.0f, 0.0f, 0.0f, 0.0f, yaw_rate_rps);
    write_message(&message);
}

bool mavlink_bridge_control_step(const app_control_command_t *latest,
                                 bool command_fresh,
                                 const drone_config_t *config,
                                 flight_safety_state_t *safety,
                                 int64_t now_us) {
    if (latest == NULL || config == NULL || safety == NULL ||
        state_mutex == NULL || !config->telemetry_enabled ||
        (latest->flags & APP_CONTROL_FLAG_ENABLED) == 0) return false;

    const mavlink_fc_state_t state = mavlink_bridge_get_state(now_us);
    flight_safety_update_altitude(safety, state.relative_altitude_m,
                                  state.connected && state.altitude_valid);
    if (!state.connected || !state.gps_valid || !state.altitude_valid) return false;
    if (!state.guided) {
        if (!command_fresh) return false;
        if (now_us >= next_guided_request_us) {
            send_command_long(MAV_CMD_DO_SET_MODE,
                              (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                              (float)ARDUCOPTER_GUIDED_MODE);
            next_guided_request_us = now_us + 1000000LL;
        }
        return false;
    }

    app_control_command_t safe = *latest;
    if (!command_fresh || !state.armed) {
        safe.horizontal_x = 0.0f;
        safe.horizontal_y = 0.0f;
        safe.vertical_level = 0;
        safe.yaw = 0.0f;
        safe.flags |= APP_CONTROL_FLAG_HOLD;
    }
    const bool fence_override = flight_safety_apply(safety, config, &safe);

    float right = clampf(safe.horizontal_x, -1.0f, 1.0f);
    float forward = clampf(safe.horizontal_y, -1.0f, 1.0f);
    const float magnitude = hypotf(right, forward);
    if (magnitude > 1.0f) {
        right /= magnitude;
        forward /= magnitude;
    }
    int vertical_level = safe.vertical_level;
    if (vertical_level > 8) vertical_level = 8;
    if (vertical_level < -8) vertical_level = -8;
    float down = vertical_level >= 0
        ? -((float)vertical_level / 8.0f) * config->max_up_speed_mps
        : ((float)-vertical_level / 8.0f) * config->max_down_speed_mps;
    float yaw_rate = clampf(safe.yaw, -1.0f, 1.0f) * MAX_YAW_RATE_RPS;
    right *= config->max_horizontal_speed_mps;
    forward *= config->max_horizontal_speed_mps;

    const bool hold = !fence_override &&
        (!command_fresh || (safe.flags & APP_CONTROL_FLAG_HOLD) != 0 ||
         (fabsf(right) < 0.001f && fabsf(forward) < 0.001f &&
          fabsf(down) < 0.001f && fabsf(yaw_rate) < 0.001f));
    if (hold) right = forward = down = yaw_rate = 0.0f;
    send_velocity(forward, right, down, yaw_rate);
    return fence_override;
}
