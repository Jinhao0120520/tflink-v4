#include "app_tasks.h"
#include "tcp_bridge.h"

#include <errno.h>
#include <stdbool.h>
#include <string.h>
#include "app_protocol.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_timer.h"
#include "flight_safety.h"
#include "fc_uart.h"
#include "mavlink_bridge.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "sdkconfig.h"

static const char *TAG = "tasks";
static QueueHandle_t control_queue;
static drone_config_t active_config;
static flight_safety_state_t safety_state;
static struct sockaddr_in app_telemetry_peer;
static bool have_app_peer;
static portMUX_TYPE app_peer_lock = portMUX_INITIALIZER_UNLOCKED;

static void remember_app_peer(const struct sockaddr_in *source) {
    if (source == NULL || source->sin_family != AF_INET) return;
    struct sockaddr_in peer = *source;
    peer.sin_port = htons(CONFIG_DRONE_TELEMETRY_PORT);
    portENTER_CRITICAL(&app_peer_lock);
    app_telemetry_peer = peer;
    have_app_peer = true;
    portEXIT_CRITICAL(&app_peer_lock);
}

static bool copy_app_peer(struct sockaddr_in *out_peer) {
    bool available;
    portENTER_CRITICAL(&app_peer_lock);
    available = have_app_peer;
    if (available) *out_peer = app_telemetry_peer;
    portEXIT_CRITICAL(&app_peer_lock);
    return available;
}

static void discovery_task(void *unused) {
    (void)unused;
    const int socket_fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    const struct sockaddr_in address = {
        .sin_family = AF_INET,
        .sin_port = htons(CONFIG_DRONE_DISCOVERY_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (socket_fd < 0 || bind(socket_fd, (const struct sockaddr *)&address, sizeof(address)) != 0) {
        ESP_LOGE(TAG, "Discovery socket failed: errno=%d", errno);
        if (socket_fd >= 0) close(socket_fd);
        vTaskDelete(NULL);
    }
    static const char request[] = "DRONE_DISCOVER_V1";
    static const char response[] =
        "DRONE_S3_V1;stream=8080;telemetry=14550;control=14560";
    char bytes[64];
    while (true) {
        struct sockaddr_in source = {0};
        socklen_t source_length = sizeof(source);
        const int count = recvfrom(socket_fd, bytes, sizeof(bytes), 0,
                                   (struct sockaddr *)&source, &source_length);
        if (count == (int)(sizeof(request) - 1) &&
            memcmp(bytes, request, sizeof(request) - 1) == 0) {
            remember_app_peer(&source);
            sendto(socket_fd, response, sizeof(response) - 1, 0,
                   (const struct sockaddr *)&source, source_length);
            ESP_LOGI(TAG, "App discovered S3; telemetry target updated");
        }
    }
}

static void udp_receiver_task(void *unused) {
    (void)unused;
    int socket_fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    struct sockaddr_in address = {
        .sin_family = AF_INET,
        .sin_port = htons(CONFIG_DRONE_CONTROL_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (socket_fd < 0 || bind(socket_fd, (struct sockaddr *)&address, sizeof(address)) != 0) {
        ESP_LOGE(TAG, "Control socket failed: errno=%d", errno);
        if (socket_fd >= 0) close(socket_fd);
        vTaskDelete(NULL);
    }

    uint8_t bytes[128];
    uint32_t newest_sequence = 0;
    bool have_sequence = false;
    while (true) {
        struct sockaddr_in source = {0};
        socklen_t source_length = sizeof(source);
        const int count = recvfrom(socket_fd, bytes, sizeof(bytes), 0,
                                   (struct sockaddr *)&source, &source_length);
        app_control_command_t command;
        if (!tcp_bridge_connected() && count == APP_CONTROL_PACKET_SIZE &&
            app_protocol_decode_control(bytes, (size_t)count, esp_timer_get_time(), &command)) {
            remember_app_peer(&source);
            const bool is_newer = !have_sequence || (int32_t)(command.sequence - newest_sequence) > 0;
            if (is_newer) {
                newest_sequence = command.sequence;
                have_sequence = true;
                xQueueOverwrite(control_queue, &command);
            }
        }
    }
}

static void flight_control_task(void *unused) {
    (void)unused;
    app_control_command_t latest = {0};
    bool have_command = false;
    bool fence_was_active = false;
    TickType_t wake_time = xTaskGetTickCount();
    while (true) {
        app_control_command_t received;
        if (xQueueReceive(control_queue, &received, 0) == pdTRUE) {
            latest = received;
            have_command = true;
        }
        const bool fresh = have_command && (esp_timer_get_time() - latest.received_at_us) <= 200000;
        const bool fence_override = have_command && mavlink_bridge_control_step(
            &latest, fresh, &active_config, &safety_state, esp_timer_get_time());
        if (fence_override != fence_was_active) {
            ESP_LOGW(TAG, "Fence recovery %s: altitude=%.2fm limit=%.2fm",
                     fence_override ? "active" : "cleared",
                     safety_state.altitude_m, active_config.max_altitude_m);
            fence_was_active = fence_override;
        }
        vTaskDelayUntil(&wake_time, pdMS_TO_TICKS(20));
    }
}

static void heartbeat_task(void *unused) {
    (void)unused;
    while (true) {
        mavlink_bridge_send_heartbeat();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

static void telemetry_task(void *unused) {
    (void)unused;
    const int socket_fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (socket_fd < 0) {
        ESP_LOGE(TAG, "Telemetry socket failed: errno=%d", errno);
        vTaskDelete(NULL);
    }
    uint8_t bytes[256];
    bool receive_confirmed = false;
    bool forwarding_confirmed = false;
    int64_t next_stream_request_us = 0;
    while (true) {
        const int64_t now_us = esp_timer_get_time();
        if (now_us >= next_stream_request_us) {
            mavlink_bridge_request_required_telemetry();
            next_stream_request_us = now_us + 10000000;
        }
        const int count = fc_uart_read(bytes, sizeof(bytes), pdMS_TO_TICKS(50));
        if (count > 0) {
            mavlink_bridge_feed(bytes, (size_t)count, now_us);
            if (active_config.telemetry_enabled) tcp_bridge_publish(bytes, (unsigned)count);
            if (!receive_confirmed) {
                ESP_LOGI(TAG, "FC UART3 data received; RX/TX wiring and baud are active");
                receive_confirmed = true;
            }
            struct sockaddr_in peer;
            if (active_config.telemetry_enabled && copy_app_peer(&peer)) {
                const int sent = sendto(socket_fd, bytes, (size_t)count, 0,
                                        (const struct sockaddr *)&peer, sizeof(peer));
                if (sent < 0) ESP_LOGW(TAG, "Telemetry UDP send failed: errno=%d", errno);
                else if (!forwarding_confirmed) {
                    ESP_LOGI(TAG, "MAVLink telemetry UDP forwarding active: %d bytes", sent);
                    forwarding_confirmed = true;
                }
            }
        }
    }
}

static void video_task(void *unused) {
    (void)unused;
    while (true) {
        // TODO: Camera capture + latest-frame-only buffer. Never block control tasks.
        vTaskDelay(pdMS_TO_TICKS(33));
    }
}

esp_err_t app_tasks_start(const drone_config_t *config) {
    if (config == NULL) return ESP_ERR_INVALID_ARG;
    active_config = *config;
    mavlink_bridge_init();
    control_queue = xQueueCreate(1, sizeof(app_control_command_t));
    if (control_queue == NULL) return ESP_ERR_NO_MEM;
    ESP_RETURN_ON_ERROR(tcp_bridge_start(config, control_queue), TAG, "TCP bridge start");

    if (xTaskCreate(discovery_task, "discovery", 4096, NULL, 15, NULL) != pdPASS ||
        xTaskCreate(udp_receiver_task, "app_rx", 4096, NULL, 19, NULL) != pdPASS ||
        xTaskCreate(flight_control_task, "flight_ctl", 4096, NULL, 20, NULL) != pdPASS ||
        xTaskCreate(heartbeat_task, "heartbeat", 3072, NULL, 18, NULL) != pdPASS ||
        xTaskCreate(telemetry_task, "telemetry", 4096, NULL, 14, NULL) != pdPASS ||
        xTaskCreate(video_task, "video", 4096, NULL, 6, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
