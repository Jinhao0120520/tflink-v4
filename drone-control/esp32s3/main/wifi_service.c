#include "wifi_service.h"

#include <string.h>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sdkconfig.h"

static const char *TAG = "wifi_manager";
static const EventBits_t STA_GOT_IP = BIT0;
static EventGroupHandle_t events;
static QueueHandle_t updates;

static void event_handler(void *arg, esp_event_base_t base, int32_t id, void *data) {
    (void)arg; (void)data;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(events, STA_GOT_IP);
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(events, STA_GOT_IP);
        wifi_mode_t mode;
        if (esp_wifi_get_mode(&mode) == ESP_OK && mode == WIFI_MODE_APSTA) {
            ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
            ESP_LOGI(TAG, "Station recovered; provisioning AP closed");
        }
        ESP_LOGI(TAG, "Station connected and received IP");
    }
}

static esp_err_t enable_ap(bool keep_station) {
    wifi_config_t ap = {0};
    strlcpy((char *)ap.ap.ssid, CONFIG_DRONE_WIFI_AP_SSID, sizeof(ap.ap.ssid));
    strlcpy((char *)ap.ap.password, CONFIG_DRONE_WIFI_AP_PASSWORD, sizeof(ap.ap.password));
    ap.ap.ssid_len = strlen(CONFIG_DRONE_WIFI_AP_SSID);
    ap.ap.channel = 6;
    ap.ap.max_connection = 2;
    ap.ap.authmode = strlen(CONFIG_DRONE_WIFI_AP_PASSWORD) >= 8 ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    ap.ap.pmf_cfg.required = false;
    ESP_ERROR_CHECK(esp_wifi_set_mode(keep_station ? WIFI_MODE_APSTA : WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_LOGW(TAG, "Provisioning AP enabled: %s at 192.168.4.1", CONFIG_DRONE_WIFI_AP_SSID);
    return ESP_OK;
}

static void connect_saved_station(const drone_config_t *config) {
    wifi_config_t station = {0};
    strlcpy((char *)station.sta.ssid, config->wifi_ssid, sizeof(station.sta.ssid));
    strlcpy((char *)station.sta.password, config->wifi_password, sizeof(station.sta.password));
    station.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    station.sta.pmf_cfg.capable = true;
    station.sta.pmf_cfg.required = false;
    xEventGroupClearBits(events, STA_GOT_IP);
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &station));
    ESP_ERROR_CHECK(esp_wifi_connect());
    ESP_LOGI(TAG, "Provisioning AP closed; connecting to saved station SSID=%s", config->wifi_ssid);

    const EventBits_t result = xEventGroupWaitBits(
        events, STA_GOT_IP, pdFALSE, pdTRUE, pdMS_TO_TICKS(120000));
    if ((result & STA_GOT_IP) == 0) {
        ESP_LOGE(TAG, "Station unavailable for 120 seconds; reopening provisioning AP");
        ESP_ERROR_CHECK(enable_ap(true));
    }
}

static void manager_task(void *arg) {
    drone_config_t current = *(const drone_config_t *)arg;
    free(arg);
    if (current.wifi_ssid[0] == '\0') ESP_ERROR_CHECK(enable_ap(false));
    else connect_saved_station(&current);

    while (true) {
        xQueueReceive(updates, &current, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(1000)); // allow CONFIG_ACK to reach the phone first
        if (current.wifi_ssid[0] == '\0') {
            ESP_LOGI(TAG, "Saved station SSID cleared; keeping provisioning AP available");
            ESP_ERROR_CHECK(enable_ap(false));
        } else {
            connect_saved_station(&current);
        }
    }
}

esp_err_t wifi_service_start(const drone_config_t *config) {
    if (config == NULL) return ESP_ERR_INVALID_ARG;
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, event_handler, NULL));
    events = xEventGroupCreate();
    updates = xQueueCreate(1, sizeof(drone_config_t));
    if (events == NULL || updates == NULL) return ESP_ERR_NO_MEM;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_start());
    drone_config_t *initial = malloc(sizeof(*initial));
    if (initial == NULL) return ESP_ERR_NO_MEM;
    *initial = *config;
    if (xTaskCreate(manager_task, "wifi_manager", 4096, initial, 8, NULL) != pdPASS) {
        free(initial);
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t wifi_service_apply_config(const drone_config_t *config) {
    if (config == NULL || updates == NULL) return ESP_ERR_INVALID_STATE;
    return xQueueOverwrite(updates, config) == pdPASS ? ESP_OK : ESP_FAIL;
}
