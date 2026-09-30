#include "app_tasks.h"
#include "camera_service.h"
#include "config_store.h"
#include "config_service.h"
#include "esp_log.h"
#include "fc_uart.h"
#include "wifi_service.h"

static const char *TAG = "drone_bridge";

void app_main(void) {
    ESP_ERROR_CHECK(config_store_init());

    drone_config_t config;
    ESP_ERROR_CHECK(config_store_load(&config));
    ESP_LOGI(TAG, "Config v%lu loaded; limit %.1fm telemetry=%s video=%s aruco_land=%s",
             (unsigned long)config.version, config.max_altitude_m,
             config.telemetry_enabled ? "on" : "off",
             config.video_enabled ? "on" : "off",
             config.aruco_landing_enabled ? "on" : "off");

    ESP_ERROR_CHECK(fc_uart_start(config.mavlink_baudrate));
    ESP_ERROR_CHECK(wifi_service_start(&config));
    if (config.video_enabled) {
        esp_err_t camera_result = camera_service_start();
        if (camera_result != ESP_OK) ESP_LOGE(TAG, "Camera unavailable: %s; network service continues", esp_err_to_name(camera_result));
    }
    else ESP_LOGW(TAG, "Camera disabled by saved JSON");
    ESP_ERROR_CHECK(config_service_start());

    // TODO: Initialize Wi-Fi STA from encrypted NVS; retain provisioning AP fallback.
    // TODO: Initialize FC UART and MAVLink parser before starting control output.
    ESP_ERROR_CHECK(app_tasks_start(&config));
    ESP_LOGI(TAG, "S3 TCP/UDP bridge running; flight commands guarded by FC state and limits");
}
