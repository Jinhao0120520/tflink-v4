#pragma once

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#define FC_UART_TX_GPIO 43
#define FC_UART_RX_GPIO 44

esp_err_t fc_uart_start(uint32_t baudrate);
int fc_uart_read(uint8_t *buffer, size_t capacity, TickType_t timeout_ticks);
int fc_uart_write(const uint8_t *data, size_t length);