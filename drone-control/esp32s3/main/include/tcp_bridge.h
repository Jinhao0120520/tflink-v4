#pragma once
#include "esp_err.h"
#include "app_protocol.h"
#include "config_store.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
esp_err_t tcp_bridge_start(const drone_config_t *config, QueueHandle_t commands);
void tcp_bridge_publish(const unsigned char *bytes, unsigned length);
bool tcp_bridge_connected(void);
