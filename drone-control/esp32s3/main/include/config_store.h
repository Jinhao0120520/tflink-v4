#pragma once

#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

#define DRONE_CONFIG_VERSION 3u

typedef enum {
    MISSION_PLANNER_OFF = 0,
    MISSION_PLANNER_MONITOR = 1,
    MISSION_PLANNER_SERVICE = 2,
} mission_planner_mode_t;

typedef struct {
    uint32_t version;
    char wifi_ssid[33];
    char wifi_password[65];
    float max_altitude_m;
    float max_horizontal_speed_mps;
    float max_up_speed_mps;
    float max_down_speed_mps;
    float max_distance_m;
    uint32_t mavlink_baudrate;
    mission_planner_mode_t mission_planner_mode;
    bool telemetry_enabled;
    bool video_enabled;
    bool aruco_landing_enabled;
} drone_config_t;

esp_err_t config_store_init(void);
esp_err_t config_store_load(drone_config_t *out_config);
esp_err_t config_store_commit(const drone_config_t *candidate);
drone_config_t config_store_factory_defaults(void);
bool config_store_validate(const drone_config_t *config);
esp_err_t config_store_parse_json(const char *json, drone_config_t *out_config);
char *config_store_to_json(const drone_config_t *config);
