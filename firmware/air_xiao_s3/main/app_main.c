#include "board_pins.h"
#include "device_config.h"
#include "tf_frame.h"
#include "crc_x25.h"
#include "air_router.h"
#include "air_camera.h"

#include <string.h>

#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_camera.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_psram.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"
#endif

static tf_air_router_t g_air_router;
static tf_air_camera_state_t g_air_camera;

tf_air_router_t *tf_air_app_get_router(void) {
    return &g_air_router;
}

tf_air_camera_state_t *tf_air_app_get_camera(void) {
    return &g_air_camera;
}

#ifdef ESP_PLATFORM
static const char *TAG = "tflink_air";
static int g_udp_ctrl_sock = -1;
static int g_udp_tx_sock = -1;
static struct sockaddr_in g_last_app_addr;
static bool g_has_app_addr = false;
static uint8_t g_ground_peer_mac[6] = {0};
static bool g_has_ground_peer = false;

static uint32_t now_mono_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static int esp_fc_uart_write(const uint8_t *bytes, size_t len, void *user_ctx) {
    (void)user_ctx;
    return uart_write_bytes((uart_port_t)FC_UART_PORT, bytes, len);
}

static void fill_broadcast_dest(struct sockaddr_in *dest, uint16_t port) {
    memset(dest, 0, sizeof(*dest));
    dest->sin_family = AF_INET;
    dest->sin_port = htons(port);
    dest->sin_addr.s_addr = inet_addr(TF_WIFI_BROADCAST_IP);
}

static bool esp_video_udp_send(const uint8_t *datagram, size_t len, void *user_ctx) {
    (void)user_ctx;
    if (g_udp_tx_sock < 0 || datagram == NULL || len > TF_MAX_VIDEO_FRAME_BYTES) {
        return false;
    }
    int sent = -1;
    if (g_has_app_addr) {
        /* Unicast directly to connected phone with pacing and retry for reliable video delivery */
        struct sockaddr_in dest = g_last_app_addr;
        dest.sin_port = htons(TF_UDP_VIDEO_PORT);
        for (int retry = 0; retry < 3; ++retry) {
            sent = sendto(g_udp_tx_sock, datagram, len, MSG_DONTWAIT, (struct sockaddr *)&dest, sizeof(dest));
            if (sent == (int)len) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    } else {
        /* Phone IP not yet known: broadcast to 192.168.4.255 for phone auto-discovery */
        struct sockaddr_in bcast_dest;
        fill_broadcast_dest(&bcast_dest, TF_UDP_VIDEO_PORT);
        sent = sendto(g_udp_tx_sock, datagram, len, MSG_DONTWAIT, (struct sockaddr *)&bcast_dest, sizeof(bcast_dest));
    }
    /* Pace packets (~500us) to allow Wi-Fi DMA to drain without overflowing lwIP socket buffers */
    esp_rom_delay_us(500);
    return (sent == (int)len);
}

static char s_camera_status_msg[50] = "S3 Cam: Initializing...";

static size_t pack_mavlink2_statustext(uint8_t *out_buf, size_t max_len, uint8_t severity, const char *text) {
    if (out_buf == NULL || text == NULL || max_len < 64) {
        return 0;
    }
    static uint8_t s_msg_seq = 0;
    size_t text_len = strlen(text);
    if (text_len > 49) text_len = 49;

    uint8_t payload_len = (uint8_t)(1 + text_len);
    out_buf[0] = 0xFD;
    out_buf[1] = payload_len;
    out_buf[2] = 0;
    out_buf[3] = 0;
    out_buf[4] = s_msg_seq++;
    out_buf[5] = 1; /* sysid */
    out_buf[6] = 1; /* compid */
    out_buf[7] = 253; /* msgid STATUSTEXT */
    out_buf[8] = 0;
    out_buf[9] = 0;
    out_buf[10] = severity;
    memcpy(&out_buf[11], text, text_len);

    out_buf[10 + payload_len] = 83; /* crc_extra for STATUSTEXT */
    uint16_t crc = tf_crc16_x25_Accumulator(&out_buf[1], (size_t)(9 + payload_len + 1));
    out_buf[10 + payload_len] = (uint8_t)(crc & 0xFF);
    out_buf[11 + payload_len] = (uint8_t)((crc >> 8) & 0xFF);

    return (size_t)(12 + payload_len);
}

/**
 * §2.2, §2.3, §14.1: Initialize Seeed XIAO ESP32-S3 Sense camera via esp_camera driver.
 * Supports primary OV3660 and compatible OV2640/OV5640 sensors used on Seeed XIAO Sense boards.
 * Implements 3-tier fallback (20MHz -> 10MHz -> DRAM) for maximum hardware tolerance.
 */
static bool init_ov3660_camera_hw(tf_camera_hw_probe_t *out_probe) {
    memset(out_probe, 0, sizeof(*out_probe));
    out_probe->psram_available = esp_psram_is_initialized();

    tf_ov3660_driver_config_t drv;
    tf_air_camera_build_xiao_ov3660_config(&drv);

    camera_config_t cam_cfg;
    memset(&cam_cfg, 0, sizeof(cam_cfg));
    cam_cfg.pin_pwdn = drv.pin_pwdn;
    cam_cfg.pin_reset = drv.pin_reset;
    cam_cfg.pin_xclk = drv.pin_xclk;
    cam_cfg.pin_sccb_sda = drv.pin_sccb_sda;
    cam_cfg.pin_sccb_scl = drv.pin_sccb_scl;
    cam_cfg.pin_d7 = drv.pin_d7;
    cam_cfg.pin_d6 = drv.pin_d6;
    cam_cfg.pin_d5 = drv.pin_d5;
    cam_cfg.pin_d4 = drv.pin_d4;
    cam_cfg.pin_d3 = drv.pin_d3;
    cam_cfg.pin_d2 = drv.pin_d2;
    cam_cfg.pin_d1 = drv.pin_d1;
    cam_cfg.pin_d0 = drv.pin_d0;
    cam_cfg.pin_vsync = drv.pin_vsync;
    cam_cfg.pin_href = drv.pin_href;
    cam_cfg.pin_pclk = drv.pin_pclk;
    cam_cfg.ledc_timer = LEDC_TIMER_0;
    cam_cfg.ledc_channel = LEDC_CHANNEL_0;
    cam_cfg.pixel_format = PIXFORMAT_JPEG;
    cam_cfg.frame_size = FRAMESIZE_VGA; /* 640x480 hardware JPEG */
    cam_cfg.jpeg_quality = drv.jpeg_quality;

    if (out_probe->psram_available) {
        cam_cfg.fb_count = drv.fb_count;
        cam_cfg.fb_location = CAMERA_FB_IN_PSRAM;
        cam_cfg.grab_mode = CAMERA_GRAB_LATEST;
    } else {
        ESP_LOGW(TAG, "PSRAM not initialized; falling back to DRAM fb_count=1");
        cam_cfg.fb_count = 1;
        cam_cfg.fb_location = CAMERA_FB_IN_DRAM;
        cam_cfg.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    }

    /* Attempt 1: Standard 20MHz XCLK */
    cam_cfg.xclk_freq_hz = 20000000;
    esp_err_t err = esp_camera_init(&cam_cfg);

    /* Attempt 2: If 20MHz failed, retry at 10MHz for signal stability on flexible FPC ribbon */
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_camera_init 20MHz failed (0x%x); retrying at 10MHz...", (unsigned)err);
        (void)esp_camera_deinit();
        cam_cfg.xclk_freq_hz = 10000000;
        err = esp_camera_init(&cam_cfg);
    }

    /* Attempt 3: If PSRAM failed, retry in internal DRAM */
    if (err != ESP_OK && cam_cfg.fb_location == CAMERA_FB_IN_PSRAM) {
        ESP_LOGW(TAG, "esp_camera_init PSRAM failed (0x%x); retrying in internal DRAM...", (unsigned)err);
        (void)esp_camera_deinit();
        cam_cfg.fb_location = CAMERA_FB_IN_DRAM;
        cam_cfg.fb_count = 1;
        cam_cfg.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
        err = esp_camera_init(&cam_cfg);
    }

    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_camera_init failed (0x%x); continuing without video (V01)", (unsigned)err);
        snprintf(s_camera_status_msg, sizeof(s_camera_status_msg), "S3 Cam: Err 0x%X (請確認鏡頭排線)", (unsigned)err);
        return false;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s == NULL) {
        snprintf(s_camera_status_msg, sizeof(s_camera_status_msg), "S3 Cam: Sensor NULL (鏡頭未辨識)");
        return false;
    }
    out_probe->sensor_pid = s->id.PID;
    if (tf_is_supported_camera_pid(s->id.PID)) {
        (void)s->set_vflip(s, drv.sensor_vflip);
        (void)s->set_brightness(s, drv.sensor_brightness);
        (void)s->set_saturation(s, drv.sensor_saturation);
        out_probe->hardware_init_ok = true;
        const char *sensor_name = (s->id.PID == OV3660_EXPECTED_PID) ? "OV3660" :
                                  (s->id.PID == OV5640_EXPECTED_PID) ? "OV5640" : "OV2640";
        snprintf(s_camera_status_msg, sizeof(s_camera_status_msg), "S3 Cam: %s OK (PID 0x%04X)", sensor_name, (unsigned)s->id.PID);
        ESP_LOGI(TAG, "%s camera initialized (PID=0x%04x, VGA JPEG, PSRAM=%d)",
                 sensor_name, (unsigned)s->id.PID, out_probe->psram_available);
        return true;
    }

    snprintf(s_camera_status_msg, sizeof(s_camera_status_msg), "S3 Cam: 不支援 PID 0x%04X", (unsigned)s->id.PID);
    ESP_LOGW(TAG, "Unsupported camera PID=0x%04x (expected OV3660, OV2640, or OV5640)", (unsigned)s->id.PID);
    return false;
}

static void camera_capture_task(void *arg) {
    (void)arg;
    if (!g_air_camera.camera_ready) {
        vTaskDelete(NULL);
        return;
    }
    for (;;) {
        if (g_udp_tx_sock < 0) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        camera_fb_t *fb = esp_camera_fb_get();
        if (fb != NULL) {
            bool control_congested = (g_air_router.action_count > 2U) || g_air_router.emergency.latched;
            uint32_t video_sess = g_air_router.session_guard.active
                ? g_air_router.session_guard.session_id
                : 0x01020304U;
            (void)tf_air_camera_send_jpeg_frame(
                &g_air_camera,
                video_sess,
                now_mono_ms(),
                fb->buf,
                (uint32_t)fb->len,
                control_congested,
                esp_video_udp_send,
                NULL
            );
            esp_camera_fb_return(fb);
        }
        /* ~12.5 fps pacing on low-priority task (priority 6) so 50Hz control is never starved */
        vTaskDelay(pdMS_TO_TICKS(80));
    }
}

static void on_espnow_rx_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
    if (recv_info == NULL || data == NULL || len <= 0) {
        return;
    }
    if (!g_has_ground_peer && recv_info->src_addr != NULL) {
        memcpy(g_ground_peer_mac, recv_info->src_addr, 6);
        esp_now_peer_info_t peer;
        memset(&peer, 0, sizeof(peer));
        memcpy(peer.peer_addr, g_ground_peer_mac, 6);
        peer.channel = TF_WIFI_CHANNEL;
        peer.ifidx = WIFI_IF_AP;
        peer.encrypt = false;
        if (esp_now_add_peer(&peer) == ESP_OK) {
            g_has_ground_peer = true;
        }
    }
    (void)tf_air_router_ingest_packet(
        &g_air_router,
        data,
        (size_t)len,
        TF_TRANSPORT_ESPNOW,
        now_mono_ms()
    );
}

static void control_udp_rx_task(void *arg) {
    (void)arg;
    uint8_t rx_buf[TF_MAX_CONTROL_FRAME_BYTES];
    g_udp_ctrl_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    g_udp_tx_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (g_udp_ctrl_sock < 0) {
        vTaskDelete(NULL);
        return;
    }
    if (g_udp_tx_sock >= 0) {
        int broadcast = 1;
        (void)setsockopt(g_udp_tx_sock, SOL_SOCKET, SO_BROADCAST, &broadcast, sizeof(broadcast));
    }

    struct sockaddr_in bind_addr;
    memset(&bind_addr, 0, sizeof(bind_addr));
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind_addr.sin_port = htons(TF_UDP_CONTROL_PORT);
    (void)bind(g_udp_ctrl_sock, (struct sockaddr *)&bind_addr, sizeof(bind_addr));

    for (;;) {
        struct sockaddr_in src_addr;
        socklen_t addr_len = sizeof(src_addr);
        int n = recvfrom(
            g_udp_ctrl_sock,
            rx_buf,
            sizeof(rx_buf),
            0,
            (struct sockaddr *)&src_addr,
            &addr_len
        );
        if (n >= (int)TF_OVERHEAD_BYTES) {
            g_last_app_addr = src_addr;
            g_has_app_addr = true;
            (void)tf_air_router_ingest_packet(
                &g_air_router,
                rx_buf,
                (size_t)n,
                TF_TRANSPORT_WIFI_UDP,
                now_mono_ms()
            );
        }
    }
}

static void fc_uart_tx_task(void *arg) {
    (void)arg;
    for (;;) {
        while (tf_air_router_uart_tx_step(&g_air_router, now_mono_ms(), esp_fc_uart_write, NULL)) {
            /* Drain queued emergency / action / latest RC atomically */
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

static void fc_uart_rx_task(void *arg) {
    (void)arg;
    uint8_t uart_buf[180];
    uint8_t tf_buf[TF_MAX_CONTROL_FRAME_BYTES];
    uint32_t last_telem_sent_ms = 0;

    /* Pre-calculated MAVLink2 Standby Heartbeat (sysid=1, compid=1, quad, ardupilot, disarmed, standby) */
    static const uint8_t s_s3_standby_hb[21] = {
        0xFDu, 0x09u, 0x00u, 0x00u, 0x00u, 0x01u, 0x01u, 0x00u, 0x00u, 0x00u,
        0x00u, 0x00u, 0x00u, 0x00u, 0x02u, 0x03u, 0x00u, 0x03u, 0x03u, 0x4Fu, 0x5Bu
    };

    for (;;) {
        int rd = uart_read_bytes((uart_port_t)FC_UART_PORT, uart_buf, sizeof(uart_buf), pdMS_TO_TICKS(10));
        const uint8_t *send_bytes = uart_buf;
        uint16_t send_len = 0;

        if (rd > 0) {
            send_bytes = uart_buf;
            send_len = (uint16_t)rd;
        } else {
            uint32_t now = now_mono_ms();
            if ((now - last_telem_sent_ms) >= 1000U) {
                send_bytes = s_s3_standby_hb;
                send_len = (uint16_t)sizeof(s_s3_standby_hb);
            }
        }

        if (send_len > 0) {
            size_t tf_len = 0U;
            if (tf_air_router_pack_telemetry(
                    &g_air_router,
                    send_bytes,
                    send_len,
                    now_mono_ms(),
                    tf_buf,
                    sizeof(tf_buf),
                    &tf_len
                ) == TF_OK) {
                last_telem_sent_ms = now_mono_ms();
                if (g_air_router.session_guard.active_transport == TF_TRANSPORT_ESPNOW && g_has_ground_peer) {
                    (void)esp_now_send(g_ground_peer_mac, tf_buf, tf_len);
                }
                if (g_udp_tx_sock >= 0) {
                    /* Broadcast TFLink TELEMETRY_RAW (:17302) so Phone + PC TFLink clients decode simultaneously */
                    struct sockaddr_in bcast_tf;
                    fill_broadcast_dest(&bcast_tf, TF_UDP_TELEMETRY_PORT);
                    (void)sendto(g_udp_tx_sock, tf_buf, tf_len, MSG_DONTWAIT, (struct sockaddr *)&bcast_tf, sizeof(bcast_tf));

                    if (g_has_app_addr) {
                        struct sockaddr_in dest = g_last_app_addr;
                        dest.sin_port = htons(TF_UDP_TELEMETRY_PORT);
                        (void)sendto(g_udp_tx_sock, tf_buf, tf_len, MSG_DONTWAIT, (struct sockaddr *)&dest, sizeof(dest));
                    }

                    /* Broadcast raw MAVLink2 bytes (:14550) so PC Ground Stations (Mission Planner / QGroundControl)
                     * can simultaneously decode the exact same S3's FC telemetry stream */
                    struct sockaddr_in bcast_mav;
                    fill_broadcast_dest(&bcast_mav, TF_UDP_MAVLINK_GCS_PORT);
                    (void)sendto(g_udp_tx_sock, send_bytes, (size_t)send_len, MSG_DONTWAIT, (struct sockaddr *)&bcast_mav, sizeof(bcast_mav));
                }
            }
        }

        /* Periodically broadcast S3 camera status via MAVLink STATUSTEXT so Phone log container displays it */
        static uint32_t last_status_sent_ms = 0;
        uint32_t now_status = now_mono_ms();
        if ((now_status - last_status_sent_ms) >= 2000U) {
            last_status_sent_ms = now_status;
            uint8_t st_mav[64];
            size_t st_len = pack_mavlink2_statustext(st_mav, sizeof(st_mav), 6, s_camera_status_msg);
            if (st_len > 0) {
                size_t tf_st_len = 0;
                uint8_t tf_st_buf[TF_MAX_CONTROL_FRAME_BYTES];
                if (tf_air_router_pack_telemetry(&g_air_router, st_mav, (uint16_t)st_len, now_status, tf_st_buf, sizeof(tf_st_buf), &tf_st_len) == TF_OK) {
                    if (g_udp_tx_sock >= 0) {
                        struct sockaddr_in bcast_tf;
                        fill_broadcast_dest(&bcast_tf, TF_UDP_TELEMETRY_PORT);
                        (void)sendto(g_udp_tx_sock, tf_st_buf, tf_st_len, MSG_DONTWAIT, (struct sockaddr *)&bcast_tf, sizeof(bcast_tf));
                        if (g_has_app_addr) {
                            struct sockaddr_in dest = g_last_app_addr;
                            dest.sin_port = htons(TF_UDP_TELEMETRY_PORT);
                            (void)sendto(g_udp_tx_sock, tf_st_buf, tf_st_len, MSG_DONTWAIT, (struct sockaddr *)&dest, sizeof(dest));
                        }
                    }
                }
            }
        }
    }
}

static void init_wifi_softap_and_espnow(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        (void)nvs_flash_erase();
        (void)nvs_flash_init();
    }
    (void)esp_netif_init();
    (void)esp_event_loop_create_default();
    (void)esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    (void)esp_wifi_init(&cfg);

    wifi_config_t wifi_cfg;
    memset(&wifi_cfg, 0, sizeof(wifi_cfg));
    strncpy((char *)wifi_cfg.ap.ssid, TF_WIFI_AP_SSID, sizeof(wifi_cfg.ap.ssid) - 1U);
    wifi_cfg.ap.ssid_len = (uint8_t)strlen(TF_WIFI_AP_SSID);
    strncpy((char *)wifi_cfg.ap.password, TF_WIFI_AP_PASS, sizeof(wifi_cfg.ap.password) - 1U);
    wifi_cfg.ap.channel = TF_WIFI_CHANNEL;
    wifi_cfg.ap.max_connection = TF_WIFI_MAX_STA_CONN;
    wifi_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;

    (void)esp_wifi_set_mode(WIFI_MODE_APSTA);
    (void)esp_wifi_set_config(WIFI_IF_AP, &wifi_cfg);
    (void)esp_wifi_start();
    /* §13.2 & §13.5: Disable Wi-Fi modem sleep immediately so SoftAP/ESP-NOW never suffer beacon sleep jitter */
    (void)esp_wifi_set_ps(WIFI_PS_NONE);

    if (esp_now_init() == ESP_OK) {
        (void)esp_now_register_recv_cb(on_espnow_rx_cb);
    }
    ESP_LOGI(TAG, "Air XIAO S3 SoftAP (%s ch=%u) + ESP-NOW ready", TF_WIFI_AP_SSID, (unsigned)TF_WIFI_CHANNEL);
}
#endif

void app_main(void) {
    /* Initialize Air XIAO ESP32-S3 Sense TFLink router (link_stale_ms = 300ms) */
    tf_air_router_init(&g_air_router, TF_LINK_STALE_MS);

#ifdef ESP_PLATFORM
    /* §2.1 & §13.3: Configure UART1 (D6 GPIO43 TX -> FC RX, D7 GPIO44 RX <- FC TX, 57600 8N1).
     * Never route ESP-IDF console logs to UART1; console stays on USB Serial/JTAG. */
    uart_config_t cfg = {
        .baud_rate = FC_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    (void)uart_param_config((uart_port_t)FC_UART_PORT, &cfg);
    (void)uart_set_pin((uart_port_t)FC_UART_PORT, FC_UART_TX_GPIO, FC_UART_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    (void)uart_driver_install((uart_port_t)FC_UART_PORT, TF_UART_RX_RING_BYTES, TF_UART_TX_RING_BYTES, 0, NULL, 0);

    init_wifi_softap_and_espnow();

    /* §13.2 & §14.1 (V01): Probe & initialize OV3660 camera hardware; if absent, control/UART continues unaffected */
    tf_camera_hw_probe_t cam_probe;
    (void)init_ov3660_camera_hw(&cam_probe);
    (void)tf_air_camera_init(&g_air_camera, &cam_probe);

    /* Launch deterministic priority-ordered FreeRTOS tasks per §13.1:
     * fc_uart_tx (19) > ctrl_udp_rx (18) > fc_uart_rx (16) >> camera_capture (6) */
    (void)xTaskCreatePinnedToCore(fc_uart_tx_task, "fc_uart_tx", 4096, NULL, 19, NULL, 1);
    (void)xTaskCreatePinnedToCore(control_udp_rx_task, "ctrl_udp_rx", 4096, NULL, 18, NULL, 0);
    (void)xTaskCreatePinnedToCore(fc_uart_rx_task, "fc_uart_rx", 4096, NULL, 16, NULL, 1);
    if (g_air_camera.camera_ready) {
        (void)xTaskCreatePinnedToCore(camera_capture_task, "cam_capture", 6144, NULL, 6, NULL, 1);
    }
#else
    tf_camera_hw_probe_t cam_probe = {
        .psram_available = true,
        .sensor_pid = OV3660_EXPECTED_PID,
        .hardware_init_ok = true
    };
    (void)tf_air_camera_init(&g_air_camera, &cam_probe);
#endif
}
