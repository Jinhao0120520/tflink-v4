#pragma once

#include <Arduino.h>
#include "esp_camera.h"

class Camera {
public:
    enum class PixelMode : uint8_t {
        Grayscale,
        Rgb565,
    };

    bool begin(PixelMode mode = PixelMode::Grayscale,
               framesize_t frame_size = FRAMESIZE_VGA);
    camera_fb_t *capture(uint64_t &capture_time_us);
    void release(camera_fb_t *frame);
    esp_err_t initError() const { return init_error_; }
    // OV3660 guarded-flow profile only. Both writes and exposure readback must pass.
    bool setFlowExposure(uint16_t shutter_lines, uint8_t gain);
    static float sharpness(const camera_fb_t &frame);

private:
    esp_err_t init_error_{ESP_OK};
    pixformat_t expected_format_{PIXFORMAT_GRAYSCALE};
    framesize_t frame_size_{FRAMESIZE_VGA};
};

