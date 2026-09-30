#include "camera_service.h"

#include <stdio.h>
#include <string.h>
#include "esp_check.h"
#include "esp_camera.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_psram.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sensor.h"

static const char *TAG = "ov3660_camera";
static const char *STREAM_TYPE = "multipart/x-mixed-replace;boundary=frame";
static const char *STREAM_BOUNDARY = "\r\n--frame\r\n";
static const char *STREAM_HEADER = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";
static volatile bool stream_active = false;

static esp_err_t health_handler(httpd_req_t *request) {
    sensor_t *sensor = esp_camera_sensor_get();
    char body[160];
    snprintf(
        body,
        sizeof(body),
        "{\"ok\":true,\"sensor\":\"OV3660\",\"pid\":%u,\"psram_bytes\":%u}",
        sensor ? sensor->id.PID : 0,
        (unsigned)esp_psram_get_size()
    );
    httpd_resp_set_type(request, "application/json");
    return httpd_resp_sendstr(request, body);
}

static esp_err_t stream_handler(httpd_req_t *request) {
    stream_active = true;
    esp_err_t result = httpd_resp_set_type(request, STREAM_TYPE);
    char header[96];
    while (result == ESP_OK) {
        camera_fb_t *frame = esp_camera_fb_get();
        if (frame == NULL) {
            ESP_LOGE(TAG, "Capture failed while streaming");
            stream_active = false;
            return ESP_FAIL;
        }
        const int header_length = snprintf(header, sizeof(header), STREAM_HEADER, (unsigned)frame->len);
        result = httpd_resp_send_chunk(request, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
        if (result == ESP_OK) result = httpd_resp_send_chunk(request, header, header_length);
        if (result == ESP_OK) result = httpd_resp_send_chunk(request, (const char *)frame->buf, frame->len);
        esp_camera_fb_return(frame);
    }
    stream_active = false;
    return result;
}

static void idle_capture_task(void *unused) {
    (void)unused;
    while (true) {
        if (!stream_active) {
            camera_fb_t *frame = esp_camera_fb_get();
            if (frame != NULL) esp_camera_fb_return(frame);
        } else {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
}

static esp_err_t start_http_server(void) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 8080;
    config.ctrl_port = 32769;
    config.stack_size = 8192;
    config.task_priority = 5;
    config.max_open_sockets = 3;
    config.lru_purge_enable = true;
    config.recv_wait_timeout = 3;
    config.send_wait_timeout = 3;
    httpd_handle_t server = NULL;
    ESP_RETURN_ON_ERROR(httpd_start(&server, &config), TAG, "HTTP server start failed");

    const httpd_uri_t health = {
        .uri = "/health",
        .method = HTTP_GET,
        .handler = health_handler,
    };
    const httpd_uri_t stream = {
        .uri = "/stream",
        .method = HTTP_GET,
        .handler = stream_handler,
    };
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(server, &health), TAG, "Health route failed");
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(server, &stream), TAG, "Stream route failed");
    if (xTaskCreate(idle_capture_task, "camera_idle", 3072, NULL, 4, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "MJPEG ready: http://192.168.4.1:8080/stream");
    return ESP_OK;
}

esp_err_t camera_service_start(void) {
    if (!esp_psram_is_initialized()) {
        ESP_LOGE(TAG, "PSRAM is not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    const camera_config_t config = {
        .pin_pwdn = -1,
        .pin_reset = -1,
        .pin_xclk = 10,
        .pin_sccb_sda = 40,
        .pin_sccb_scl = 39,
        .pin_d7 = 48,
        .pin_d6 = 11,
        .pin_d5 = 12,
        .pin_d4 = 14,
        .pin_d3 = 16,
        .pin_d2 = 18,
        .pin_d1 = 17,
        .pin_d0 = 15,
        .pin_vsync = 38,
        .pin_href = 47,
        .pin_pclk = 13,
        .xclk_freq_hz = 20000000,
        .ledc_timer = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = FRAMESIZE_VGA,
        .jpeg_quality = 12,
        .fb_count = 2,
        .fb_location = CAMERA_FB_IN_PSRAM,
        .grab_mode = CAMERA_GRAB_LATEST,
    };

    ESP_RETURN_ON_ERROR(esp_camera_init(&config), TAG, "Camera probe/init failed");
    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor == NULL || sensor->id.PID != OV3660_PID) {
        ESP_LOGE(TAG, "Wrong sensor PID: expected 0x%04x, got 0x%04x", OV3660_PID, sensor ? sensor->id.PID : 0);
        esp_camera_deinit();
        return ESP_ERR_NOT_SUPPORTED;
    }

    camera_fb_t *frame = NULL;
    for (int attempt = 1; attempt <= 5; ++attempt) {
        frame = esp_camera_fb_get();
        if (frame != NULL && frame->len >= 4 && frame->buf[0] == 0xff && frame->buf[1] == 0xd8) break;
        if (frame != NULL) {
            esp_camera_fb_return(frame);
            frame = NULL;
        }
        ESP_LOGW(TAG, "JPEG self-test attempt %d/5 failed", attempt);
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    if (frame == NULL) {
        ESP_LOGE(TAG, "First JPEG self-test failed");
        esp_camera_deinit();
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "OV3660 verified: PID=0x%04x JPEG=%u bytes PSRAM=%u bytes",
             sensor->id.PID, (unsigned)frame->len, (unsigned)esp_psram_get_size());
    esp_camera_fb_return(frame);
    return start_http_server();
}
