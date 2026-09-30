#include "fc_uart.h"

#include <stdbool.h>

#include "driver/uart.h"
#include "esp_check.h"
#include "esp_log.h"

static const char *TAG = "fc_uart";
static const uart_port_t FC_UART_PORT = UART_NUM_1;
static bool started = false;

esp_err_t fc_uart_start(uint32_t baudrate) {
    if (started) return ESP_OK;
    if (baudrate < 9600 || baudrate > 1500000) return ESP_ERR_INVALID_ARG;

    const uart_config_t config = {
        .baud_rate = (int)baudrate,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
        .flags = {0},
    };
    ESP_RETURN_ON_ERROR(uart_driver_install(FC_UART_PORT, 8192, 2048, 0, NULL, 0), TAG,
                        "UART driver install failed");
    ESP_RETURN_ON_ERROR(uart_param_config(FC_UART_PORT, &config), TAG,
                        "UART parameter setup failed");
    ESP_RETURN_ON_ERROR(
        uart_set_pin(FC_UART_PORT, FC_UART_TX_GPIO, FC_UART_RX_GPIO,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE),
        TAG,
        "UART pin setup failed"
    );
    started = true;
    ESP_LOGI(TAG, "FC MAVLink UART ready: UART1 TX=GPIO%d RX=GPIO%d baud=%lu",
             FC_UART_TX_GPIO, FC_UART_RX_GPIO, (unsigned long)baudrate);
    return ESP_OK;
}

int fc_uart_read(uint8_t *buffer, size_t capacity, TickType_t timeout_ticks) {
    if (!started || buffer == NULL || capacity == 0) return -1;
    return uart_read_bytes(FC_UART_PORT, buffer, (uint32_t)capacity, timeout_ticks);
}

int fc_uart_write(const uint8_t *data, size_t length) {
    if (!started || data == NULL || length == 0) return -1;
    return uart_write_bytes(FC_UART_PORT, data, length);
}
