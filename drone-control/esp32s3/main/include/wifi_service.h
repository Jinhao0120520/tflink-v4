#pragma once

#include "esp_err.h"

#include "config_store.h"

esp_err_t wifi_service_start(const drone_config_t *config);
esp_err_t wifi_service_apply_config(const drone_config_t *config);
