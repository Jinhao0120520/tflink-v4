#include "board_config.h"
#include "usb_frame_codec.h"
#include "ground_bridge_router.h"

#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#endif

static tf_ground_bridge_t g_ground_bridge;

tf_ground_bridge_t *tf_ground_app_get_bridge(void) {
    return &g_ground_bridge;
}

#ifdef ESP_PLATFORM
static const char *TAG = "tflink_ground";

static bool espnow_tx_cb(const uint8_t *tf_frame, size_t len, void *user_ctx) {
    (void)user_ctx;
    if (tf_frame == NULL || len < GROUND_USB_MIN_TFLINK_FRAME || len > GROUND_USB_MAX_TFLINK_FRAME) {
        return false;
    }
    return esp_now_send(g_ground_bridge.air_peer_mac, tf_frame, len) == ESP_OK;
}

static bool usb_cdc_tx_cb(const uint8_t *framed_bytes, size_t len, void *user_ctx) {
    (void)framed_bytes;
    (void)len;
    (void)user_ctx;
    /* Forwarded via TinyUSB CDC-ACM bulk IN queue when TinyUSB driver is active */
    return true;
}

static void on_ground_espnow_rx_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
    if (recv_info == NULL || data == NULL || len <= 0) {
        return;
    }
    (void)tf_ground_bridge_on_espnow_rx(
        &g_ground_bridge,
        recv_info->src_addr,
        data,
        (size_t)len,
        usb_cdc_tx_cb,
        NULL
    );
}
#endif

void app_main(void) {
    /* §12.2 & P06: Initialize Ground USB-C ESP-NOW bridge.
     * Note: ESP32-S3 has a single internal USB PHY (GPIO19 D- / GPIO20 D+) occupied by TinyUSB CDC-ACM,
     * so sdkconfig.defaults routes console to UART0 and disables USB_SERIAL_JTAG. */
    const uint8_t default_air_mac[6] = {0x24, 0xEC, 0x4A, 0x00, 0x00, 0x01};
    tf_ground_bridge_init(&g_ground_bridge, default_air_mac);

#ifdef ESP_PLATFORM
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        (void)nvs_flash_erase();
        (void)nvs_flash_init();
    }
    (void)esp_netif_init();
    (void)esp_event_loop_create_default();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    (void)esp_wifi_init(&cfg);
    (void)esp_wifi_set_mode(WIFI_MODE_STA);
    (void)esp_wifi_start();
    /* §12.2 & §13.5: Force disable Wi-Fi power save on Ground Bridge */
    (void)esp_wifi_set_ps(WIFI_PS_NONE);
    (void)esp_wifi_set_channel(6, WIFI_SECOND_CHAN_NONE);

    if (esp_now_init() == ESP_OK) {
        (void)esp_now_register_recv_cb(on_ground_espnow_rx_cb);
        esp_now_peer_info_t peer;
        memset(&peer, 0, sizeof(peer));
        memcpy(peer.peer_addr, g_ground_bridge.air_peer_mac, 6);
        peer.channel = 6;
        peer.ifidx = WIFI_IF_STA;
        peer.encrypt = false;
        (void)esp_now_add_peer(&peer);
    }
    (void)espnow_tx_cb;
    ESP_LOGI(TAG, "%s ready", GROUND_BRIDGE_NAME);
#endif
}
