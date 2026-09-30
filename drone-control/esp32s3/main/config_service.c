#include "config_service.h"

#include <stdlib.h>
#include <string.h>
#include "config_store.h"
#include "mavlink_bridge.h"
#include "esp_timer.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

static const char *TAG = "config_api";
static httpd_handle_t server;

static void delayed_restart(void *unused) {
    (void)unused;
    vTaskDelay(pdMS_TO_TICKS(1500));
    esp_restart();
}

static esp_err_t send_error(httpd_req_t *request, const char *status, const char *message) {
    httpd_resp_set_status(request, status);
    httpd_resp_set_type(request, "application/json");
    char body[160];
    snprintf(body, sizeof(body), "{\"ok\":false,\"error\":\"%s\"}", message);
    return httpd_resp_sendstr(request, body);
}

static bool request_authorized(httpd_req_t *request) {
    char key[80];
    if (httpd_req_get_hdr_value_str(request, "X-Drone-Key", key, sizeof(key)) != ESP_OK) return false;
    return strcmp(key, CONFIG_DRONE_WIFI_AP_PASSWORD) == 0;
}

static esp_err_t post_config(httpd_req_t *request) {
    const mavlink_fc_state_t fc = mavlink_bridge_get_state(esp_timer_get_time());
    if (fc.connected && fc.armed) return send_error(request, "409 Conflict", "disarm_before_config");
    wifi_mode_t mode;
    if (esp_wifi_get_mode(&mode) != ESP_OK || (mode != WIFI_MODE_AP && mode != WIFI_MODE_APSTA))
        return send_error(request, "403 Forbidden", "ap_connection_required");
    if (!request_authorized(request)) return send_error(request, "403 Forbidden", "pairing_required");
    if (request->content_len <= 0 || request->content_len > 1024)
        return send_error(request, "400 Bad Request", "invalid_length");
    char *body = calloc(1, request->content_len + 1);
    if (body == NULL) return send_error(request, "500 Internal Server Error", "out_of_memory");
    int received = 0;
    while (received < request->content_len) {
        const int count = httpd_req_recv(request, body + received, request->content_len - received);
        if (count <= 0) { free(body); return send_error(request, "400 Bad Request", "receive_failed"); }
        received += count;
    }
    drone_config_t candidate;
    esp_err_t result = config_store_parse_json(body, &candidate);
    free(body);
    if (result != ESP_OK) return send_error(request, "400 Bad Request", "invalid_config_json");
    result = config_store_commit(&candidate);
    if (result != ESP_OK) return send_error(request, "500 Internal Server Error", "save_failed");
    ESP_LOGI(TAG, "Config committed from AP client; rebooting into saved settings after ACK");
    httpd_resp_set_type(request, "application/json");
    const esp_err_t response = httpd_resp_sendstr(request, "{\"ok\":true,\"restart_wifi\":true,\"rebooting\":true}");
    if (response == ESP_OK && xTaskCreate(delayed_restart, "cfg_restart", 2048, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Saved config but failed to schedule restart");
    }
    return response;
}

esp_err_t config_service_start(void) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 8081;
    config.ctrl_port = 32770;
    config.stack_size = 6144;
    config.task_priority = 4;
    config.max_open_sockets = 2;
    config.lru_purge_enable = true;
    config.recv_wait_timeout = 3;
    config.send_wait_timeout = 3;
    esp_err_t result = httpd_start(&server, &config);
    if (result != ESP_OK) return result;
    const httpd_uri_t endpoint = { .uri = "/config", .method = HTTP_POST, .handler = post_config };
    result = httpd_register_uri_handler(server, &endpoint);
    if (result == ESP_OK) ESP_LOGI(TAG, "AP-interface-only authenticated config API ready on 192.168.4.1:8081");
    return result;
}
