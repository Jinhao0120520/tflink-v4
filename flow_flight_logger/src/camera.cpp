#include "camera.h"

#include <Arduino.h>
#include <Wire.h>
#include <esp_err.h>
#include <esp_timer.h>
#include <math.h>

#ifndef OV3660_FLOW_DRIVER_TUNING
#define OV3660_FLOW_DRIVER_TUNING 0
#endif

#ifndef S3_GUARDED_FLOW_CAMERA
#define S3_GUARDED_FLOW_CAMERA 0
#endif
#if S3_GUARDED_FLOW_CAMERA
#include "s3_flow_guard.h"
#endif

namespace {
// Register names and masks are from Espressif's official OV3660 driver.
// Keep them local so the Arduino prebuilt camera component remains untouched
// and the baseline build can be selected without maintaining a driver fork.
constexpr int kFrameCtrl01 = 0x4201;
constexpr int kFrameCtrl02 = 0x4202;
constexpr int kDriveCapability = 0x302c;
constexpr int kAecManual = 0x3503;
constexpr int kPclkRatio = 0x3824;
constexpr int kVfifoCtrl0c = 0x460c;

bool setMasked(sensor_t *sensor, int reg, int mask, int value,
               const char *name) {
    if (sensor->set_reg == nullptr || sensor->get_reg == nullptr) return false;
    if (sensor->set_reg(sensor, reg, mask, value) != 0) {
        Serial.printf("FLOW_DRIVER register_write_failed name=%s reg=0x%04x\n", name, reg);
        return false;
    }
    const int readback = sensor->get_reg(sensor, reg, mask);
    Serial.printf("FLOW_DRIVER_REG name=%s reg=0x%04x value=0x%02x\n",
                  name, reg, readback);
    return (readback & mask) == (value & mask);
}

bool tuneOv3660ForFlow(sensor_t *sensor) {
#if OV3660_FLOW_DRIVER_TUNING
    bool ok = true;
    // About 44 FPS at 20 MHz XCLK: SYSCLK=80 MHz, PCLK=20 MHz. This is below
    // the ESP32-S3 camera peripheral's tested 20 MHz XCLK/PCLK operating point.
    ok &= sensor->set_pll != nullptr &&
          sensor->set_pll(sensor, 0, 16, 1, 0, 0, 0, 1, 8) == 0;

    // Do not deliberately pass/mask alternating frames inside the sensor.
    ok &= setMasked(sensor, kFrameCtrl01, 0xff, 0x00, "frame_on");
    ok &= setMasked(sensor, kFrameCtrl02, 0xff, 0x00, "frame_off");
    // 2x DVP pad drive gives the 20 MHz PCLK more edge margin on the XIAO
    // flex/board traces without changing clock polarity or sampling phase.
    ok &= setMasked(sensor, kDriveCapability, 0xc0, 0x40, "dvp_drive_2x");
    // Latch manual gain in one frame instead of allowing an extra delayed
    // transition that would appear as global image motion.
    ok &= setMasked(sensor, kAecManual, 0x20, 0x20, "gain_one_frame_latch");

    if (sensor->set_denoise != nullptr) ok &= sensor->set_denoise(sensor, 0) == 0;
    if (sensor->set_sharpness != nullptr) ok &= sensor->set_sharpness(sensor, 1) == 0;
    if (sensor->set_bpc != nullptr) ok &= sensor->set_bpc(sensor, 1) == 0;
    if (sensor->set_wpc != nullptr) ok &= sensor->set_wpc(sensor, 1) == 0;
    if (sensor->set_raw_gma != nullptr) ok &= sensor->set_raw_gma(sensor, 1) == 0;

    if (sensor->get_reg != nullptr) {
        Serial.printf("FLOW_DRIVER_CLOCK pclk_ratio=0x%02x vfifo=0x%02x\n",
                      sensor->get_reg(sensor, kPclkRatio, 0xff),
                      sensor->get_reg(sensor, kVfifoCtrl0c, 0xff));
    }
    Serial.printf("FLOW_DRIVER profile=ov3660_motion_v1 status=%s\n", ok ? "ok" : "failed");
    return ok;
#else
    (void)sensor;
    Serial.println("FLOW_DRIVER profile=espressif_baseline");
    return true;
#endif
}
} // namespace

bool Camera::begin(PixelMode mode, framesize_t frame_size) {
    delay(150); // Power rail stabilization delay

    pinMode(40, INPUT_PULLUP);
    pinMode(39, INPUT_PULLUP);
    delay(10);
    if (digitalRead(40) == 0) {
        pinMode(39, OUTPUT);
        for (int pulse = 0; pulse < 9 && digitalRead(40) == 0; ++pulse) {
            digitalWrite(39, LOW);
            delayMicroseconds(10);
            digitalWrite(39, HIGH);
            delayMicroseconds(10);
        }
        pinMode(39, INPUT_PULLUP);
        delay(5);
    }
    Serial.printf("[Camera] Pin state: SDA(40)=%d, SCL(39)=%d\n", digitalRead(40), digitalRead(39));

    camera_config_t config{};
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = 15;
    config.pin_d1 = 17;
    config.pin_d2 = 18;
    config.pin_d3 = 16;
    config.pin_d4 = 14;
    config.pin_d5 = 12;
    config.pin_d6 = 11;
    config.pin_d7 = 48;
    config.pin_xclk = 10;
    config.pin_pclk = 13;
    config.pin_vsync = 38;
    config.pin_href = 47;
    config.pin_sccb_sda = 40;
    config.pin_sccb_scl = 39;
    config.pin_pwdn = -1;
    config.pin_reset = -1;
    config.xclk_freq_hz = 20000000;
    frame_size_ = frame_size;
    config.frame_size = frame_size_;
    expected_format_ = mode == PixelMode::Rgb565 ? PIXFORMAT_RGB565 : PIXFORMAT_GRAYSCALE;
    config.pixel_format = expected_format_;
    config.grab_mode = CAMERA_GRAB_LATEST;
    // The optical-flow image is small enough to stay in internal DMA-capable
    // RAM. Avoiding PSRAM removes a large, variable-latency copy from every
    // frame. VGA validation and production fiducial frames remain in PSRAM.
    config.fb_location = frame_size_ == FRAMESIZE_QQVGA
        ? CAMERA_FB_IN_DRAM : CAMERA_FB_IN_PSRAM;
    config.fb_count = 2;

    init_error_ = esp_camera_init(&config);
    if (init_error_ != ESP_OK) {
        Serial.printf("[Camera] 20MHz DRAM probe failed: err=0x%x (%s), trying 10MHz DRAM...\n",
                      static_cast<unsigned>(init_error_), esp_err_to_name(init_error_));
        esp_camera_deinit();
        config.xclk_freq_hz = 10000000;
        delay(50);
        init_error_ = esp_camera_init(&config);
        if (init_error_ != ESP_OK) {
            Serial.printf("[Camera] 10MHz DRAM probe failed: err=0x%x (%s), trying 10MHz PSRAM...\n",
                          static_cast<unsigned>(init_error_), esp_err_to_name(init_error_));
            esp_camera_deinit();
            config.fb_location = CAMERA_FB_IN_PSRAM;
            delay(50);
            init_error_ = esp_camera_init(&config);
            if (init_error_ != ESP_OK) {
                esp_camera_deinit();
                Serial.printf("[Camera] All probes failed: err=0x%x (%s) heap=%lu max_blk=%lu psram=%lu\n",
                              static_cast<unsigned>(init_error_), esp_err_to_name(init_error_),
                              static_cast<unsigned long>(ESP.getFreeHeap()),
                              static_cast<unsigned long>(ESP.getMaxAllocHeap()),
                              static_cast<unsigned long>(ESP.getFreePsram()));
                // Failure-only electrical diagnostic: drive 10 MHz XCLK on GPIO 10 and sweep I2C 0x08..0x77
                ledcSetup(0, 10000000, 1);
                ledcAttachPin(10, 0);
                ledcWrite(0, 1);
                delay(30);
                Wire.begin(40, 39, 100000);
                Wire.setTimeOut(20);
                char foundBuf[160] = {0};
                int foundPos = 0;
                int foundCnt = 0;
                uint8_t foundAddrs[16] = {0};
                for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
                    Wire.beginTransmission(addr);
                    if (Wire.endTransmission() == 0) {
                        if (foundCnt < 16) foundAddrs[foundCnt] = addr;
                        ++foundCnt;
                        if (foundPos < static_cast<int>(sizeof(foundBuf)) - 8) {
                            foundPos += snprintf(foundBuf + foundPos, sizeof(foundBuf) - foundPos,
                                                 "%s0x%02X", (foundCnt > 1) ? "," : "", addr);
                        }
                    }
                }
                Serial.printf("[Camera] I2C_SCAN(10MHz XCLK, SDA=40, SCL=39) found=%d addrs=[%s]\n",
                              foundCnt, foundBuf);
                for (int i = 0; i < foundCnt && i < 16; ++i) {
                    const uint8_t a = foundAddrs[i];
                    int r0a = -1, r0b = -1, r300a = -1, r300b = -1;
                    Wire.beginTransmission(a);
                    Wire.write(0x0A);
                    if (Wire.endTransmission(false) == 0 && Wire.requestFrom(a, static_cast<uint8_t>(1)) == 1) {
                        r0a = Wire.read();
                    }
                    Wire.beginTransmission(a);
                    Wire.write(0x0B);
                    if (Wire.endTransmission(false) == 0 && Wire.requestFrom(a, static_cast<uint8_t>(1)) == 1) {
                        r0b = Wire.read();
                    }
                    Wire.beginTransmission(a);
                    Wire.write(0x30);
                    Wire.write(0x0A);
                    if (Wire.endTransmission(false) == 0 && Wire.requestFrom(a, static_cast<uint8_t>(1)) == 1) {
                        r300a = Wire.read();
                    }
                    Wire.beginTransmission(a);
                    Wire.write(0x30);
                    Wire.write(0x0B);
                    if (Wire.endTransmission(false) == 0 && Wire.requestFrom(a, static_cast<uint8_t>(1)) == 1) {
                        r300b = Wire.read();
                    }
                    Serial.printf("[Camera] I2C_ID addr=0x%02X reg0A/0B=0x%02X/0x%02X reg300A/300B=0x%02X/0x%02X\n",
                                  a, r0a & 0xFF, r0b & 0xFF, r300a & 0xFF, r300b & 0xFF);
                }
                Wire.end();
                ledcDetachPin(10);
                return false;
            }
        }
    }

    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor == nullptr) {
        return false;
    }
    // Keep the image geometry fixed after calibration. Exposure and gain remain
    // automatic because the target operates under changing indoor illumination.
    sensor->set_framesize(sensor, frame_size_);
    sensor->set_hmirror(sensor, 0);
    sensor->set_vflip(sensor, sensor->id.PID == OV3660_PID ? 1 : 0);
    sensor->set_lenc(sensor, 1);
    sensor->set_exposure_ctrl(sensor, 1);
    sensor->set_gain_ctrl(sensor, 1);
    sensor->set_gainceiling(sensor, GAINCEILING_16X);
    sensor->set_whitebal(sensor, mode == PixelMode::Rgb565 ? 1 : 0);
#if defined(SCREEN_OPTICAL_TEST_MODE) || defined(OPTICAL_FLOW_BENCH_MODE)
    // A bright LCD drives the OV3660 AEC to a near-black steady state after
    // the first frame.  Lock exposure only for the repeatable monitor bench;
    // production keeps automatic exposure/gain for changing indoor light.
    sensor->set_exposure_ctrl(sensor, 0);
    sensor->set_gain_ctrl(sensor, 0);
    const int qqvga_aec = OV3660_FLOW_DRIVER_TUNING ? 72 : 120;
    const int qqvga_agc = OV3660_FLOW_DRIVER_TUNING ? 14 : 8;
    sensor->set_aec_value(sensor, frame_size_ == FRAMESIZE_QQVGA ? qqvga_aec : 300);
    sensor->set_agc_gain(sensor, frame_size_ == FRAMESIZE_QQVGA ? qqvga_agc : 4);
    Serial.printf("TEST camera manual exposure aec=%d agc=%d\n",
                  frame_size_ == FRAMESIZE_QQVGA ? qqvga_aec : 300,
                  frame_size_ == FRAMESIZE_QQVGA ? qqvga_agc : 4);
#endif
    if (S3_GUARDED_FLOW_CAMERA && sensor->id.PID != OV3660_PID) return false;
    if (sensor->id.PID == OV3660_PID) {
        if (frame_size_ == FRAMESIZE_QQVGA && sensor->set_pll != nullptr &&
            !OV3660_FLOW_DRIVER_TUNING) {
            // Use the driver's supported PLL API. With 20 MHz XCLK this is
            // approximately 30.5 FPS: mul=11, sys_div=1, root_2x=0,
            // pre_div=0, seld5=0, manual PCLK divider=8.
            sensor->set_pll(sensor, 0, 11, 1, 0, 0, 0, 1, 8);
        } else if (frame_size_ == FRAMESIZE_VGA &&
                   expected_format_ == PIXFORMAT_GRAYSCALE &&
                   sensor->set_pll != nullptr) {
            // Upstream ov3660.c leaves non-JPEG VGA at mul=4 (5.55 FPS = 180.1 ms/frame),
            // which exceeds the 150 ms observation age budget before CV even starts.
            // Raise PLL multiplier to 12 (SYSCLK=30 MHz, PCLK=30 MHz -> ~16.7 FPS = ~60.0 ms/frame).
            sensor->set_pll(sensor, 0, 12, 1, 0, 0, 2, 1, 2);
        }
        if (sensor->set_aec2 != nullptr) {
            sensor->set_aec2(sensor, 0);
        }
        if (frame_size_ == FRAMESIZE_QQVGA) {
            if (sensor->set_denoise != nullptr) sensor->set_denoise(sensor, 0);
            if (sensor->set_sharpness != nullptr) sensor->set_sharpness(sensor, 1);
            if (sensor->set_bpc != nullptr) sensor->set_bpc(sensor, 1);
            if (sensor->set_wpc != nullptr) sensor->set_wpc(sensor, 1);
            if (sensor->set_raw_gma != nullptr) sensor->set_raw_gma(sensor, 1);
            setMasked(sensor, kAecManual, 0x20, 0x20, "gain_one_frame_latch");
        }
        if (frame_size_ == FRAMESIZE_QQVGA && !tuneOv3660ForFlow(sensor)) {
            Serial.println("FLOW_DRIVER_FATAL reason=tuning_failed");
            return false;
        }
    }
#if S3_GUARDED_FLOW_CAMERA
    // Isolated profile: continuous QQVGA grayscale DMA in internal RAM; no
    // screen-bench fixed exposure, temporal denoise or frame skipping.
    if (mode != PixelMode::Grayscale || frame_size_ != FRAMESIZE_QQVGA) return false;
    if (!sensor->set_denoise || sensor->set_denoise(sensor,0)!=0 ||
        !sensor->set_sharpness || sensor->set_sharpness(sensor,0)!=0 ||
        !setMasked(sensor,kFrameCtrl01,0xff,0,"guard_frame_on") ||
        !setMasked(sensor,kFrameCtrl02,0xff,0,"guard_frame_off") ||
        !setFlowExposure(32,2)) return false;
#endif
    return true;
}

camera_fb_t *Camera::capture(uint64_t &capture_time_us) {
    camera_fb_t *frame = esp_camera_fb_get();
    // CAMERA_GRAB_LATEST keeps the two-buffer queue pointed at the freshest
    // completed frame. The timestamp is intentionally recorded before CV.
    capture_time_us = static_cast<uint64_t>(esp_timer_get_time());
    if (frame == nullptr || frame->format != expected_format_) {
        if (frame != nullptr) {
            esp_camera_fb_return(frame);
        }
        return nullptr;
    }
#if S3_GUARDED_FLOW_CAMERA
    // SDK timestamp is first DMA buffer time, not dequeue/processing time.
    // The calibrated timing reference offset is applied by the flow adapter.
    const uint64_t stamp=s3flow::frameTimestampUs(frame->timestamp.tv_sec,frame->timestamp.tv_usec);
    if (!stamp || stamp>capture_time_us || frame->width!=160 || frame->height!=120 ||
        frame->len!=19200) { esp_camera_fb_return(frame);return nullptr; }
    capture_time_us=stamp;
#endif
    return frame;
}

bool Camera::setFlowExposure(uint16_t lines,uint8_t gain) {
    sensor_t* s=esp_camera_sensor_get();
    if (!s || s->id.PID!=OV3660_PID || lines<8 || lines>80 || gain<1 || gain>8 ||
        !s->set_exposure_ctrl || !s->set_gain_ctrl || !s->set_aec_value ||
        !s->set_agc_gain || !s->get_reg) return false;
    if (s->set_exposure_ctrl(s,0)!=0 || s->set_gain_ctrl(s,0)!=0 ||
        s->set_aec_value(s,lines)!=0 || s->set_agc_gain(s,gain)!=0) return false;
    const int hi=s->get_reg(s,0x3500,0x0f),mid=s->get_reg(s,0x3501,0xff),
              lo=s->get_reg(s,0x3502,0xf0),manual=s->get_reg(s,0x3503,3),
              gain_hi=s->get_reg(s,0x350a,3),gain_lo=s->get_reg(s,0x350b,0xff);
    if(hi<0||mid<0||lo<0||manual<0||gain_hi<0||gain_lo<0) return false;
    return ((hi<<12)|(mid<<4)|(lo>>4))==lines && manual==3 &&
           ((gain_hi<<8)|gain_lo)==((int(gain)<<4)-1);
}

void Camera::release(camera_fb_t *frame) {
    if (frame != nullptr) {
        esp_camera_fb_return(frame);
    }
}

float Camera::sharpness(const camera_fb_t &frame) {
    if (frame.buf == nullptr || frame.width < 5 || frame.height < 5) {
        return 0.0f;
    }
    // Variance of a sparse 4-neighbour Laplacian using integer accumulation
    // to avoid software-emulated 64-bit double math on ESP32-S3.
    int64_t sum = 0;
    uint64_t sum_sq = 0;
    uint32_t count = 0;
    const int stride = frame.width;
    const uint8_t *buf = frame.buf;
    for (int y = 8; y < frame.height - 8; y += 16) {
        const uint8_t *row = buf + y * stride;
        for (int x = 8; x < frame.width - 8; x += 16) {
            const int32_t lap = 4 * static_cast<int32_t>(row[x])
                                - static_cast<int32_t>(row[x - 1])
                                - static_cast<int32_t>(row[x + 1])
                                - static_cast<int32_t>(row[x - stride])
                                - static_cast<int32_t>(row[x + stride]);
            sum += lap;
            sum_sq += static_cast<uint64_t>(lap * lap);
            ++count;
        }
    }
    if (count == 0) {
        return 0.0f;
    }
    const float inv_n = 1.0f / static_cast<float>(count);
    const float mean = static_cast<float>(sum) * inv_n;
    return static_cast<float>(sum_sq) * inv_n - mean * mean;
}

