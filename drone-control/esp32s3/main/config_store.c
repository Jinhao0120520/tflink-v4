#include "config_store.h"

#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include "cJSON.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *NAMESPACE = "drone_cfg";
static const char *ACTIVE_JSON_KEY = "active_json";
static const char *LKG_JSON_KEY = "last_json";
static const char *ACTIVE_PASSWORD_KEY = "wifi_pass";
static const char *LKG_PASSWORD_KEY = "last_pass";

bool config_store_validate(const drone_config_t *config) {
    return config != NULL && config->version == DRONE_CONFIG_VERSION &&
           strnlen(config->wifi_ssid, sizeof(config->wifi_ssid)) < sizeof(config->wifi_ssid) &&
           strnlen(config->wifi_password, sizeof(config->wifi_password)) < sizeof(config->wifi_password) &&
           (config->wifi_password[0] == '\0' || strlen(config->wifi_password) >= 8) &&
           config->max_altitude_m >= 10.0f && config->max_altitude_m <= 500.0f &&
           config->max_horizontal_speed_mps > 0.0f && config->max_horizontal_speed_mps <= 30.0f &&
           config->max_up_speed_mps > 0.0f && config->max_up_speed_mps <= 10.0f &&
           config->max_down_speed_mps > 0.0f && config->max_down_speed_mps <= 10.0f &&
           config->max_distance_m > 0.0f && config->max_distance_m <= 10000.0f &&
           config->mavlink_baudrate >= 9600 && config->mavlink_baudrate <= 1500000 &&
           config->mission_planner_mode <= MISSION_PLANNER_SERVICE;
}

drone_config_t config_store_factory_defaults(void) {
    return (drone_config_t) {
        .version = DRONE_CONFIG_VERSION,
        .max_altitude_m = 30.0f,
        .max_horizontal_speed_mps = 0.5f,
        .max_up_speed_mps = 0.2f,
        .max_down_speed_mps = 0.2f,
        .max_distance_m = 100.0f,
        .mavlink_baudrate = 921600,
        .mission_planner_mode = MISSION_PLANNER_OFF,
        .telemetry_enabled = true,
        .video_enabled = true,
        .aruco_landing_enabled = false,
    };
}

static bool copy_json_string(const cJSON *parent, const char *name, char *dest, size_t capacity) {
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(parent, name);
    if (!cJSON_IsString(item) || item->valuestring == NULL || strlen(item->valuestring) >= capacity) return false;
    strlcpy(dest, item->valuestring, capacity);
    return true;
}

esp_err_t config_store_parse_json(const char *json, drone_config_t *out_config) {
    if (json == NULL || out_config == NULL) return ESP_ERR_INVALID_ARG;
    cJSON *root = cJSON_Parse(json);
    if (root == NULL) return ESP_ERR_INVALID_ARG;
    drone_config_t parsed = config_store_factory_defaults();
    esp_err_t result = ESP_ERR_INVALID_ARG;
    const cJSON *version = cJSON_GetObjectItemCaseSensitive(root, "config_version");
    const cJSON *wifi = cJSON_GetObjectItemCaseSensitive(root, "wifi");
    const cJSON *limit = cJSON_GetObjectItemCaseSensitive(root, "flight_limit");
    const cJSON *mavlink = cJSON_GetObjectItemCaseSensitive(root, "mavlink");
    if (!cJSON_IsNumber(version) || (version->valueint != 2 && version->valueint != DRONE_CONFIG_VERSION) ||
        !cJSON_IsObject(wifi) || !cJSON_IsObject(limit) || !cJSON_IsObject(mavlink) ||
        !copy_json_string(wifi, "ssid", parsed.wifi_ssid, sizeof(parsed.wifi_ssid))) goto done;
    parsed.version = DRONE_CONFIG_VERSION;
    const cJSON *password = cJSON_GetObjectItemCaseSensitive(wifi, "password");
    if (cJSON_IsString(password) && password->valuestring != NULL) {
        if (strlen(password->valuestring) >= sizeof(parsed.wifi_password)) goto done;
        strlcpy(parsed.wifi_password, password->valuestring, sizeof(parsed.wifi_password));
    }
    const cJSON *altitude = cJSON_GetObjectItemCaseSensitive(limit, "max_altitude");
    if (!cJSON_IsNumber(altitude)) goto done;
    parsed.max_altitude_m = (float)altitude->valuedouble;
    const cJSON *mode = cJSON_GetObjectItemCaseSensitive(mavlink, "mission_planner_mode");
    if (!cJSON_IsString(mode)) goto done;
    if (strcmp(mode->valuestring, "OFF") == 0) parsed.mission_planner_mode = MISSION_PLANNER_OFF;
    else if (strcmp(mode->valuestring, "MONITOR") == 0) parsed.mission_planner_mode = MISSION_PLANNER_MONITOR;
    else if (strcmp(mode->valuestring, "SERVICE") == 0) parsed.mission_planner_mode = MISSION_PLANNER_SERVICE;
    else goto done;
    const cJSON *telemetry_enabled = cJSON_GetObjectItemCaseSensitive(mavlink, "enabled");
    if (cJSON_IsBool(telemetry_enabled)) parsed.telemetry_enabled = cJSON_IsTrue(telemetry_enabled);
    else if (version->valueint == 2) parsed.telemetry_enabled = true;
    const cJSON *features = cJSON_GetObjectItemCaseSensitive(root, "features");
    if (cJSON_IsObject(features)) {
        const cJSON *video_enabled = cJSON_GetObjectItemCaseSensitive(features, "video_enabled");
        const cJSON *aruco_enabled = cJSON_GetObjectItemCaseSensitive(features, "aruco_landing_enabled");
        if (cJSON_IsBool(video_enabled)) parsed.video_enabled = cJSON_IsTrue(video_enabled);
        if (cJSON_IsBool(aruco_enabled)) parsed.aruco_landing_enabled = cJSON_IsTrue(aruco_enabled);
    }
    if (!parsed.video_enabled) parsed.aruco_landing_enabled = false;
    if (!config_store_validate(&parsed)) goto done;
    *out_config = parsed;
    result = ESP_OK;
done:
    cJSON_Delete(root);
    return result;
}

char *config_store_to_json(const drone_config_t *config) {
    if (!config_store_validate(config)) return NULL;
    cJSON *root = cJSON_CreateObject();
    cJSON *wifi = cJSON_AddObjectToObject(root, "wifi");
    cJSON *limit = cJSON_AddObjectToObject(root, "flight_limit");
    cJSON *mavlink = cJSON_AddObjectToObject(root, "mavlink");
    cJSON *features = cJSON_AddObjectToObject(root, "features");
    if (root == NULL || wifi == NULL || limit == NULL || mavlink == NULL || features == NULL) { cJSON_Delete(root); return NULL; }
    cJSON_AddNumberToObject(root, "config_version", DRONE_CONFIG_VERSION);
    cJSON_AddStringToObject(wifi, "ssid", config->wifi_ssid);
    cJSON_AddNumberToObject(limit, "max_altitude", config->max_altitude_m);
    const char *mode = config->mission_planner_mode == MISSION_PLANNER_SERVICE ? "SERVICE" :
                       config->mission_planner_mode == MISSION_PLANNER_MONITOR ? "MONITOR" : "OFF";
    cJSON_AddStringToObject(mavlink, "mission_planner_mode", mode);
    cJSON_AddNumberToObject(mavlink, "baudrate", config->mavlink_baudrate);
    cJSON_AddBoolToObject(mavlink, "enabled", config->telemetry_enabled);
    cJSON_AddBoolToObject(features, "video_enabled", config->video_enabled);
    cJSON_AddBoolToObject(features, "aruco_landing_enabled", config->aruco_landing_enabled);
    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return json;
}

esp_err_t config_store_init(void) {
    esp_err_t result = nvs_flash_init();
    if (result == ESP_ERR_NVS_NO_FREE_PAGES || result == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        result = nvs_flash_init();
    }
    return result;
}

static esp_err_t read_config(nvs_handle_t handle, const char *json_key, const char *password_key,
                             drone_config_t *out) {
    char json[768];
    size_t json_size = sizeof(json);
    esp_err_t result = nvs_get_str(handle, json_key, json, &json_size);
    if (result != ESP_OK) return result;
    result = config_store_parse_json(json, out);
    if (result != ESP_OK) return result;
    size_t password_size = sizeof(out->wifi_password);
    result = nvs_get_str(handle, password_key, out->wifi_password, &password_size);
    if (result == ESP_ERR_NVS_NOT_FOUND) { out->wifi_password[0] = '\0'; result = ESP_OK; }
    return result == ESP_OK && config_store_validate(out) ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t config_store_load(drone_config_t *out_config) {
    if (out_config == NULL) return ESP_ERR_INVALID_ARG;
    nvs_handle_t handle;
    if (nvs_open(NAMESPACE, NVS_READONLY, &handle) == ESP_OK) {
        if (read_config(handle, ACTIVE_JSON_KEY, ACTIVE_PASSWORD_KEY, out_config) == ESP_OK ||
            read_config(handle, LKG_JSON_KEY, LKG_PASSWORD_KEY, out_config) == ESP_OK) {
            nvs_close(handle);
            return ESP_OK;
        }
        nvs_close(handle);
    }
    *out_config = config_store_factory_defaults();
    return ESP_OK;
}

esp_err_t config_store_commit(const drone_config_t *candidate) {
    if (!config_store_validate(candidate)) return ESP_ERR_INVALID_ARG;
    char *json = config_store_to_json(candidate);
    if (json == NULL) return ESP_ERR_NO_MEM;
    nvs_handle_t handle;
    esp_err_t result = nvs_open(NAMESPACE, NVS_READWRITE, &handle);
    if (result != ESP_OK) { cJSON_free(json); return result; }
    char old_json[768]; size_t old_json_size = sizeof(old_json);
    char old_password[65]; size_t old_password_size = sizeof(old_password);
    if (nvs_get_str(handle, ACTIVE_JSON_KEY, old_json, &old_json_size) == ESP_OK) {
        result = nvs_set_str(handle, LKG_JSON_KEY, old_json);
        if (result == ESP_OK && nvs_get_str(handle, ACTIVE_PASSWORD_KEY, old_password, &old_password_size) == ESP_OK)
            result = nvs_set_str(handle, LKG_PASSWORD_KEY, old_password);
    }
    if (result == ESP_OK) result = nvs_set_str(handle, ACTIVE_JSON_KEY, json);
    if (result == ESP_OK) result = nvs_set_str(handle, ACTIVE_PASSWORD_KEY, candidate->wifi_password);
    if (result == ESP_OK) result = nvs_commit(handle);
    nvs_close(handle);
    cJSON_free(json);
    return result;
}
