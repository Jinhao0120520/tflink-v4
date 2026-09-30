#include "tcp_bridge.h"
#include <errno.h>
#include <math.h>
#include <string.h>
#include <stdatomic.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "fc_uart.h"
#include "mavlink_bridge.h"
#include "common/mavlink.h"
#include "freertos/task.h"
#include "lwip/sockets.h"

// One TCP controller. UDP telemetry/discovery remain available for older apps.
#define TCP_PORT 14550
static const char *TAG = "tcp_bridge";
static QueueHandle_t telemetry_queue, command_queue;
static drone_config_t cfg;
static atomic_bool connected;
typedef struct { unsigned length; uint8_t bytes[256]; } chunk_t;
bool tcp_bridge_connected(void) { return atomic_load(&connected); }
void tcp_bridge_publish(const unsigned char *bytes, unsigned length) {
    if (!tcp_bridge_connected() || !telemetry_queue || !length || length > 256) return;
    chunk_t chunk = {.length = length};
    memcpy(chunk.bytes, bytes, length);
    // Never block the FC receive/control tasks on a slow phone.
    if (xQueueSend(telemetry_queue, &chunk, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Disconnect: telemetry queue full (slow TCP reader)");
        atomic_store(&connected, false);
    }
}
static bool send_all(int fd, const uint8_t *bytes, size_t size) {
    while (size) {
        int n = send(fd, bytes, size, 0);
        if (n <= 0) return false;
        bytes += n; size -= n;
    }
    return true;
}
static void clear_control(void) {
    app_control_command_t hold = {.flags = APP_CONTROL_FLAG_ENABLED | APP_CONTROL_FLAG_HOLD,
        .received_at_us = esp_timer_get_time() - 1000000};
    xQueueOverwrite(command_queue, &hold);
}
static void disable_control(void) {
    app_control_command_t disabled = {0};
    xQueueOverwrite(command_queue, &disabled);
}
static void ack(int fd, uint16_t command, uint8_t result) {
    mavlink_message_t reply;
    uint8_t data[MAVLINK_MAX_PACKET_LEN];
    mavlink_msg_command_ack_pack(255, MAV_COMP_ID_MISSIONPLANNER, &reply,
        command, result, 0, 0, 255, MAV_COMP_ID_MISSIONPLANNER);
    if (!send_all(fd, data, mavlink_msg_to_send_buffer(data, &reply))) atomic_store(&connected, false);
}
static bool target_ok(uint8_t system, uint8_t component, mavlink_fc_state_t state) {
    return (system == 0 || system == state.target_system) &&
        (component == 0 || component == state.target_component);
}
static float unit(float v) { return fmaxf(-1.0f, fminf(1.0f, v)); }
static void receive_message(int fd, mavlink_message_t *msg) {
    const mavlink_fc_state_t state = mavlink_bridge_get_state(esp_timer_get_time());
    if (msg->msgid == MAVLINK_MSG_ID_HEARTBEAT) return;
    if (msg->msgid == MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED) {
        mavlink_set_position_target_local_ned_t v;
        mavlink_msg_set_position_target_local_ned_decode(msg, &v);
        // Accept only explicit body-relative velocity + optional yaw-rate.
        if (!target_ok(v.target_system, v.target_component, state) ||
            v.coordinate_frame != MAV_FRAME_BODY_OFFSET_NED ||
            (v.type_mask != 0x0DC7 && v.type_mask != 0x05C7) ||
            !isfinite(v.vx) || !isfinite(v.vy) || !isfinite(v.vz) || !isfinite(v.yaw_rate) ||
            !state.connected || !state.guided || !state.armed || !state.gps_valid || !state.altitude_valid) return;
        app_control_command_t c = {
            .horizontal_x = unit(v.vy / cfg.max_horizontal_speed_mps),
            .horizontal_y = unit(v.vx / cfg.max_horizontal_speed_mps),
            .vertical_level = (int8_t)lroundf(unit(-v.vz / (v.vz < 0 ? cfg.max_up_speed_mps : cfg.max_down_speed_mps)) * 8),
            .yaw = (v.type_mask & 0x0800) ? 0 : unit(v.yaw_rate / 0.5235988f),
            .flags = APP_CONTROL_FLAG_ENABLED,
            .mode = 1, .received_at_us = esp_timer_get_time()
        };
        xQueueOverwrite(command_queue, &c);
        return;
    }
    uint8_t packet[MAVLINK_MAX_PACKET_LEN];
    mavlink_message_t outgoing;
    if (msg->msgid == MAVLINK_MSG_ID_SET_MODE) {
        mavlink_set_mode_t mode;
        mavlink_msg_set_mode_decode(msg, &mode);
        if (!state.connected || !target_ok(mode.target_system, 0, state) ||
            (mode.custom_mode != 4 && mode.custom_mode != 6 && mode.custom_mode != 9)) return;
        disable_control();
        mavlink_msg_set_mode_pack(255, MAV_COMP_ID_MISSIONPLANNER, &outgoing,
            state.target_system, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode.custom_mode);
    } else if (msg->msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
        mavlink_command_long_t c;
        mavlink_msg_command_long_decode(msg, &c);
        bool allowed = state.connected && target_ok(c.target_system, c.target_component, state);
        allowed = allowed && isfinite(c.param1) && c.param2 == 0 && c.param3 == 0 &&
            c.param4 == 0 && c.param5 == 0 && c.param6 == 0 && c.param7 == 0;
        switch (c.command) {
        case MAV_CMD_COMPONENT_ARM_DISARM:
            allowed = allowed && c.param2 == 0 &&
                ((c.param1 == 1 && state.guided && state.gps_valid && state.altitude_valid) ||
                 (c.param1 == 0 && state.altitude_valid && state.relative_altitude_m < 0.3f));
            break;
        case MAV_CMD_NAV_RETURN_TO_LAUNCH:
        case MAV_CMD_NAV_LAND:
        case MAV_CMD_GET_HOME_POSITION:
            break;
        default: allowed = false; break;
        }
        if (!allowed) { ack(fd, c.command, MAV_RESULT_DENIED); return; }
        if (c.command != MAV_CMD_GET_HOME_POSITION) disable_control();
        mavlink_msg_command_long_pack(255, MAV_COMP_ID_MISSIONPLANNER, &outgoing,
            state.target_system, state.target_component, c.command, c.confirmation,
            c.param1, c.param2, c.param3, c.param4, c.param5, c.param6, c.param7);
    } else {
        // Arbitrary PARAM_SET and flight termination are deliberately not forwarded.
        return;
    }
    fc_uart_write(packet, mavlink_msg_to_send_buffer(packet, &outgoing));
}
static void server_task(void *unused) {
    (void)unused;
    const int listener = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    int yes = 1;
    const struct sockaddr_in addr = {.sin_family=AF_INET, .sin_port=htons(TCP_PORT), .sin_addr.s_addr=htonl(INADDR_ANY)};
    if (listener < 0) { vTaskDelete(NULL); return; }
    setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    if (bind(listener, (const struct sockaddr *)&addr, sizeof(addr)) || listen(listener, 1)) {
        ESP_LOGE(TAG, "TCP listen failed: %d", errno); close(listener); vTaskDelete(NULL); return;
    }
    ESP_LOGI(TAG, "MAVLink TCP ready on port %d", TCP_PORT);
    for (;;) {
        int fd = accept(listener, NULL, NULL);
        if (fd < 0) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }
        struct timeval timeout = {.tv_sec=0, .tv_usec=100000};
        setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
        xQueueReset(telemetry_queue);
        mavlink_message_t rx = {0}, message = {0};
        mavlink_status_t rx_status = {0}, status = {0};
        atomic_store(&connected, true);
        clear_control();
        int64_t last_rx = esp_timer_get_time();
        ESP_LOGI(TAG, "Android TCP connected");
        while (tcp_bridge_connected()) {
            fd_set reads; FD_ZERO(&reads); FD_SET(fd, &reads);
            struct timeval poll = {.tv_sec=0, .tv_usec=10000};
            int ready = select(fd+1, &reads, NULL, NULL, &poll);
            if (ready < 0) { ESP_LOGW(TAG, "Disconnect: select errno=%d", errno); break; }
            if (ready > 0) {
                uint8_t data[512]; int count = recv(fd, data, sizeof(data), 0);
                if (count <= 0) { ESP_LOGW(TAG, "Disconnect: recv=%d errno=%d", count, errno); break; }
                for (int i=0; i<count; ++i) {
                    if (mavlink_frame_char_buffer(&rx, &rx_status, data[i], &message, &status) == MAVLINK_FRAMING_OK) {
                        last_rx = esp_timer_get_time();
                        receive_message(fd, &message);
                    }
                }
            }
            chunk_t chunk;
            for (int i=0; i<8 && xQueueReceive(telemetry_queue, &chunk, 0)==pdTRUE; ++i) {
                if (!send_all(fd, chunk.bytes, chunk.length)) { ESP_LOGW(TAG, "Disconnect: send errno=%d", errno); atomic_store(&connected, false); break; }
            }
            if (esp_timer_get_time() - last_rx > 5000000) { ESP_LOGW(TAG, "Disconnect: no valid MAVLink from App for 5 seconds"); break; }
        }
        atomic_store(&connected, false);
        clear_control();
        shutdown(fd, SHUT_RDWR); close(fd);
        ESP_LOGW(TAG, "Android TCP disconnected; movement commands expired");
    }
}
esp_err_t tcp_bridge_start(const drone_config_t *config, QueueHandle_t commands) {
    cfg = *config; command_queue = commands;
    telemetry_queue = xQueueCreate(32, sizeof(chunk_t));
    if (!telemetry_queue) return ESP_ERR_NO_MEM;
    return xTaskCreate(server_task, "tcp_mavlink", 8192, NULL, 13, NULL) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}
