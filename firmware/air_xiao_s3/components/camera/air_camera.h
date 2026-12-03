#ifndef TFLINK_AIR_CAMERA_H_
#define TFLINK_AIR_CAMERA_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "tf_frame.h"

#ifdef __cplusplus
extern "C" {
#endif

#define OV3660_EXPECTED_PID 0x3660U
#define OV2640_EXPECTED_PID 0x26U
#define OV5640_EXPECTED_PID 0x5640U
#define OV2640_ALT_PID_1    0x2642U
#define OV2640_ALT_PID_2    0x2640U
#define TF_VIDEO_UDP_PORT   17303U

static inline bool tf_is_supported_camera_pid(uint16_t pid) {
    return (pid == OV3660_EXPECTED_PID ||
            pid == OV2640_EXPECTED_PID ||
            pid == OV5640_EXPECTED_PID ||
            pid == OV2640_ALT_PID_1 ||
            pid == OV2640_ALT_PID_2);
}
#define OV3660_XCLK_FREQ_HZ 20000000U
#define OV3660_JPEG_QUALITY_DEFAULT 12U
#define OV3660_PSRAM_FB_COUNT 2U

/**
 * Locked Seeed XIAO ESP32-S3 Sense OV3660 DVP + SCCB hardware driver configuration (§2.2, §2.3, §14.1).
 * Notice pin_d6 (Y8 = GPIO11) and pin_d7 (Y9 = GPIO48) are internal camera ribbon pins,
 * completely distinct from board header D6 (GPIO43 UART1 TX) and D7 (GPIO44 UART1 RX).
 */
typedef struct {
    int pin_pwdn;
    int pin_reset;
    int pin_xclk;
    int pin_sccb_sda;
    int pin_sccb_scl;
    int pin_d7;
    int pin_d6;
    int pin_d5;
    int pin_d4;
    int pin_d3;
    int pin_d2;
    int pin_d1;
    int pin_d0;
    int pin_vsync;
    int pin_href;
    int pin_pclk;
    uint32_t xclk_freq_hz;
    uint8_t jpeg_quality;
    uint8_t fb_count;
    bool fb_in_psram;
    bool grab_latest;
    int8_t sensor_vflip;
    int8_t sensor_brightness;
    int8_t sensor_saturation;
} tf_ov3660_driver_config_t;

typedef struct {
    bool psram_available;
    uint16_t sensor_pid;
    bool hardware_init_ok;
} tf_camera_hw_probe_t;

typedef struct {
    bool camera_ready;
    bool video_suspended_for_control;
    tf_ov3660_driver_config_t driver_cfg;
    uint32_t next_frame_id;
    uint32_t next_video_seq;
    uint32_t init_failures;
    uint32_t frames_captured;
    uint32_t frames_dropped_backpressure;
    uint32_t chunks_emitted;
} tf_air_camera_state_t;

typedef bool (*tf_udp_video_send_fn_t)(const uint8_t *datagram, size_t len, void *user_ctx);

/**
 * Populates the locked Seeed XIAO ESP32-S3 Sense OV3660 hardware pin & DMA configuration (§2.3, §14.1).
 */
void tf_air_camera_build_xiao_ov3660_config(tf_ov3660_driver_config_t *out_cfg);

/**
 * Validates that an OV3660 driver configuration matches the locked XIAO ESP32-S3 Sense pinout and PSRAM rules.
 */
bool tf_air_camera_validate_driver_config(const tf_ov3660_driver_config_t *cfg);

/**
 * Initializes the OV3660 camera subsystem (§2.2, §14.1, V01):
 * If PSRAM is unavailable, sensor PID != 0x3660, or driver init fails,
 * sets camera_ready = false and increments init_failures WITHOUT aborting UART/Control.
 */
bool tf_air_camera_init(tf_air_camera_state_t *cam, const tf_camera_hw_probe_t *probe);

/**
 * Slices a complete JPEG buffer into <= 1162-byte slices with 16-byte video headers
 * and emits TF_MSG_VIDEO_FRAME_CHUNK (0x20) datagrams (<= 1200 bytes) via send_fn (§14.2, V05).
 * If control_congested is true, drops the frame immediately to protect 50Hz RC control (V05).
 */
size_t tf_air_camera_send_jpeg_frame(
    tf_air_camera_state_t *cam,
    uint32_t session_id,
    uint32_t capture_mono_ms,
    const uint8_t *jpeg_bytes,
    uint32_t jpeg_len,
    bool control_congested,
    tf_udp_video_send_fn_t send_fn,
    void *user_ctx
);

#ifdef __cplusplus
}
#endif

#endif /* TFLINK_AIR_CAMERA_H_ */
