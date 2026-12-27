#include <Arduino.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <esp_log.h>
#include <esp_timer.h>

#include "camera.h"
#include "camera_optical_flow.h"
#include "visual_yaw_estimator.h"
#include "h7_mavlink/h7_ground_dialect/mavlink.h"

#ifndef FLOW_NO_LIDAR
#define FLOW_NO_LIDAR 0
#endif

namespace {

constexpr uint8_t MAV_COMP_COMPANION = 197; // MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY
constexpr uint8_t MAV_COMP_AUTOPILOT = 1;

constexpr int CAM_W = 160;
constexpr int CAM_H = 120;
constexpr float FOCAL_PX = 90.96f;
constexpr float FLOW_YAW_SIGN = -1.0f;
constexpr uint64_t MAX_AGE_US = 200000;
constexpr uint32_t MAV_MSG_ID_RANGEFINDER = 173U;
// Calibrated from COM17_00000011.BIN (4826 straight + 1813 CW/CCW rotating frames):
// +4.0 deg optical-flow alignment to IMU body frame, and CG-to-camera lever arm (+8.9 cm fwd, -1.9 cm right)
constexpr float CAM_YAW_OFFSET_RAD = 4.0f * 3.14159265f / 180.0f;
constexpr float CAM_LEVER_X_M = 0.089f;
constexpr float CAM_LEVER_Y_M = -0.019f;
constexpr float NOMINAL_HOVER_H_M = 1.0f;

struct FlowSample {
    uint64_t stamp_us;
    uint32_t dt_us;
    uint32_t proc_us;
    float vx_rad;
    float vy_rad;
    float rot_rad;
    float spread_px;
    float geo_residual_px;
    float isotropy;
    float mean_luma;
    float luma_std;
    float sharpness;
    uint8_t quality;
    uint16_t features;
    uint16_t inliers;
    bool flow_valid;
    bool yaw_valid;
    float vis_yaw_rad;
    float ff_yaw_rad;
    float kf_yaw_rad;
    float yaw_sigma_rad;
    uint8_t yaw_reset_cnt;
    uint8_t yaw_state;
    uint8_t health_flags;
    uint8_t yaw_quality;
    uint32_t yaw_good_frames;
    uint32_t kf_good_cnt;
    uint32_t kf_hops;
};

struct CamStats {
    const char* state = "starting";
    int error = 0;
    int pid = 0;
    uint32_t attempts = 0;
    uint32_t frames = 0;
    uint32_t valid = 0;
    uint32_t rejected = 0;
    uint16_t features = 0;
    uint16_t inliers = 0;
    uint8_t quality = 0;
};

static QueueHandle_t g_flowQueue = nullptr;
static QueueHandle_t g_statsQueue = nullptr;
static Camera g_camera;
static CameraOpticalFlow g_tracker;

static VisualYawConfig defaultYawConfig() {
    VisualYawConfig cfg{};
    cfg.yaw_sign = FLOW_YAW_SIGN;
    return cfg;
}
static VisualYawEstimator g_yawEstimator(defaultYawConfig());
static volatile bool g_visResetReq = false;

// H7 UART state
static HardwareSerial g_h7Wire(1);
static uint8_t g_fcSysId = 0;
static bool g_fcArmed = false;
static uint32_t g_fcCustomMode = 0;
static uint32_t g_lastHbMs = 0;
static uint32_t g_lastReqMs = 0;
static uint32_t g_hbCount = 0;
static uint32_t g_flowSent = 0;
static uint32_t g_txSkips = 0;
static float g_rollDeg = 0.0f, g_pitchDeg = 0.0f, g_yawDeg = 0.0f;
static uint32_t g_lastAttMs = 0;

// RC optical-flow gating state (Roll/Pitch only in FlowHold; Yaw stays active for in-place spin)
static uint16_t g_rcCh1Us = 0;
static uint16_t g_rcCh2Us = 0;
static uint16_t g_rcCh3Us = 0;
static uint16_t g_rcCh4Us = 0;
static uint32_t g_lastRcMs = 0;
static uint32_t g_lastRcReqMs = 0;
static bool g_flowGated = false;
static uint32_t g_flowGatedCnt = 0;
static uint32_t g_lastGateActiveMs = 0;
static uint32_t g_gateStartMs = 0;
static uint32_t g_lastKeepaliveMs = 0;
static const char* g_gateReason = "none";

// Live rangefinder state (RANGEFINDER msg 173) for lever-arm compensation
static float g_rangeM = 0.0f;
static uint32_t g_lastRangeMs = 0;
static uint32_t g_lastRangeReqMs = 0;

static bool validRc(uint16_t v) {
    return v >= 900U && v <= 2100U;
}

// Pure-visual yaw state (independent of EKF3 fused attitude)
static bool g_visYawValid = false;
static float g_visYawRad = 0.0f;
static float g_visYawSigmaRad = 0.45f;
static uint8_t g_visYawState = static_cast<uint8_t>(VisualYawState::Uninitialized);
static uint8_t g_visHealthFlags = 0;
static uint32_t g_visYawSent = 0;
static uint32_t g_yawGoodFrames = 0;
static uint32_t g_kfGoodCnt = 0;
static uint32_t g_kfHops = 0;
static uint32_t g_lastVisSendMs = 0;
static uint32_t g_visTxWindowStartMs = 0;
static uint32_t g_visTxWindowCount = 0;
static float g_visTxHz = 0.0f;
static float g_visLatMs = 0.0f;
static uint8_t g_yawResetCnt = 0;
static FlowSample g_lastVisSample{};
static uint32_t g_lastStatusMs = 0;

static void usbPrintln(const char* s) {
    if (Serial && Serial.availableForWrite() > static_cast<int>(strlen(s)) + 4) {
        Serial.println(s);
    }
}

static bool sendMav(const mavlink_message_t& msg) {
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t n = mavlink_msg_to_send_buffer(buf, &msg);
    if (g_h7Wire.availableForWrite() < static_cast<int>(n)) {
        ++g_txSkips;
        return false;
    }
    return g_h7Wire.write(buf, n) == n;
}

static void cameraTask(void*) {
    CamStats st;
    for (;;) {
        ++st.attempts;
        if (g_camera.begin(Camera::PixelMode::Grayscale, FRAMESIZE_QQVGA)) {
            if (g_tracker.begin(CAM_W, CAM_H, FlowProfile::Balanced, false)) {
                break;
            }
            st.state = "tracker_mem_fail";
            st.error = ESP_ERR_NO_MEM;
            esp_camera_deinit();
        } else {
            st.state = "cam_init_fail";
            st.error = g_camera.initError();
            if (esp_camera_sensor_get()) esp_camera_deinit();
        }
        xQueueOverwrite(g_statsQueue, &st);
        vTaskDelay(pdMS_TO_TICKS(3000));
    }

    st.state = "running";
    st.error = ESP_OK;
    st.pid = esp_camera_sensor_get() ? esp_camera_sensor_get()->id.PID : 0;
    xQueueOverwrite(g_statsQueue, &st);

    uint64_t prevStamp = 0;

    for (;;) {
        if (g_visResetReq) {
            g_visResetReq = false;
            g_yawEstimator.reset(true);
            g_tracker.clearAnchor();
            prevStamp = 0;
        }

        uint64_t dequeue = 0;
        auto* f = g_camera.capture(dequeue);
        if (!f || !f->buf || f->width != CAM_W || f->height != CAM_H ||
            f->len != static_cast<size_t>(CAM_W * CAM_H) || f->format != PIXFORMAT_GRAYSCALE) {
            ++st.rejected;
            prevStamp = 0;
            g_tracker.reset();
            const uint64_t failStamp = static_cast<uint64_t>(esp_timer_get_time());
            VisualYawInput failIn{};
            failIn.stamp_us = failStamp;
            failIn.frame_ok = false;
            failIn.has_anchor = g_tracker.hasAnchor();
            const auto yout = g_yawEstimator.update(failIn);
            if (yout.clear_anchor) g_tracker.clearAnchor();
            FlowSample s{};
            s.stamp_us = failStamp;
            s.yaw_sigma_rad = yout.yaw_sigma_rad;
            s.vis_yaw_rad = yout.yaw_rad;
            s.ff_yaw_rad = yout.ff_yaw_rad;
            s.kf_yaw_rad = yout.kf_yaw_rad;
            s.yaw_reset_cnt = yout.reset_counter;
            s.yaw_state = static_cast<uint8_t>(yout.state);
            s.health_flags = yout.health_flags;
            s.yaw_good_frames = yout.good_frames;
            s.kf_good_cnt = yout.kf_good_count;
            s.kf_hops = yout.kf_hop_count;
            xQueueOverwrite(g_flowQueue, &s);
        } else {
            ++st.frames;
            const uint64_t stamp =
                static_cast<uint64_t>(f->timestamp.tv_sec) * 1000000ULL + f->timestamp.tv_usec;
            const uint64_t now = static_cast<uint64_t>(esp_timer_get_time());
            if (!stamp || stamp > now || now - stamp > MAX_AGE_US) {
                ++st.rejected;
                prevStamp = 0;
                g_tracker.reset();
                VisualYawInput failIn{};
                failIn.stamp_us = now;
                failIn.frame_ok = false;
                failIn.has_anchor = g_tracker.hasAnchor();
                const auto yout = g_yawEstimator.update(failIn);
                if (yout.clear_anchor) g_tracker.clearAnchor();
                FlowSample s{};
                s.stamp_us = now;
                s.yaw_sigma_rad = yout.yaw_sigma_rad;
                s.vis_yaw_rad = yout.yaw_rad;
                s.ff_yaw_rad = yout.ff_yaw_rad;
                s.kf_yaw_rad = yout.kf_yaw_rad;
                s.yaw_reset_cnt = yout.reset_counter;
                s.yaw_state = static_cast<uint8_t>(yout.state);
                s.health_flags = yout.health_flags;
                s.yaw_good_frames = yout.good_frames;
                s.kf_good_cnt = yout.kf_good_count;
                s.kf_hops = yout.kf_hop_count;
                xQueueOverwrite(g_flowQueue, &s);
            } else {
                const uint64_t dt = stamp - prevStamp;
                if (prevStamp && (stamp <= prevStamp || dt < 5000 || dt > MAX_AGE_US)) {
                    ++st.rejected;
                    prevStamp = 0;
                    g_tracker.reset();
                    g_tracker.clearAnchor();
                }
                const uint64_t procStartUs = static_cast<uint64_t>(esp_timer_get_time());
                const auto flow = g_tracker.process(f->buf, f->len, false);
                st.features = flow.features;
                st.inliers = flow.inliers;
                st.quality = flow.quality;

                if (prevStamp && !flow.primed) {
                    const float invDt = 1000000.0f / static_cast<float>(dt);
                    FlowSample s{};
                    s.stamp_us = stamp;
                    s.dt_us = static_cast<uint32_t>(dt);
                    s.vx_rad = atanf(flow.dx_px / FOCAL_PX) * invDt;
                    s.vy_rad = atanf(flow.dy_px / FOCAL_PX) * invDt;
                    s.rot_rad = flow.rotation_rad;
                    s.spread_px = flow.centroid_spread_px;
                    s.geo_residual_px = flow.geo_residual_px;
                    s.isotropy = flow.geometry_isotropy;
                    s.mean_luma = flow.mean_luma;
                    s.luma_std = flow.luma_std;
                    s.sharpness = flow.sharpness;
                    s.quality = flow.quality;
                    s.features = static_cast<uint16_t>(flow.features);
                    s.inliers = static_cast<uint16_t>(flow.inliers);

                    const bool flowFresh = (static_cast<uint64_t>(esp_timer_get_time()) - stamp <= MAX_AGE_US);
                    const bool flowValid = flow.valid && flow.inliers >= 4 && flow.boundary_fraction < 0.6f &&
                        std::isfinite(s.vx_rad) && std::isfinite(s.vy_rad) &&
                        (s.vx_rad * s.vx_rad + s.vy_rad * s.vy_rad < 5.0f * 5.0f) &&
                        flowFresh;
                    s.flow_valid = flowValid;

                    float predDxWork = 0.0f;
                    float predDyWork = 0.0f;
                    float predRotRad = 0.0f;
                    const bool doKf = g_yawEstimator.shouldMatchKeyframe(
                        g_tracker.hasAnchor(), flow, predDxWork, predDyWork, predRotRad);
                    CameraFlowResult kf{};
                    if (doKf) {
                        kf = g_tracker.matchAnchorWithPrior(predDxWork, predDyWork, predRotRad);
                    }

                    VisualYawInput yin{};
                    yin.stamp_us = stamp;
                    yin.dt_us = static_cast<uint32_t>(dt);
                    yin.frame_ok = flowFresh;
                    yin.has_anchor = g_tracker.hasAnchor();
                    yin.ff = flow;
                    yin.kf_attempted = doKf;
                    yin.kf = kf;
                    const auto yout = g_yawEstimator.update(yin);
                    if (yout.clear_anchor) {
                        g_tracker.clearAnchor();
                    } else if (yout.set_anchor) {
                        g_tracker.setAnchor();
                    }

                    s.proc_us = static_cast<uint32_t>(
                        static_cast<uint64_t>(esp_timer_get_time()) - procStartUs);
                    s.yaw_valid = yout.send_vpe;
                    s.vis_yaw_rad = yout.yaw_rad;
                    s.ff_yaw_rad = yout.ff_yaw_rad;
                    s.kf_yaw_rad = yout.kf_yaw_rad;
                    s.yaw_sigma_rad = yout.yaw_sigma_rad;
                    s.yaw_reset_cnt = yout.reset_counter;
                    s.yaw_state = static_cast<uint8_t>(yout.state);
                    s.health_flags = yout.health_flags;
                    s.yaw_quality = yout.quality;
                    s.yaw_good_frames = yout.good_frames;
                    s.kf_good_cnt = yout.kf_good_count;
                    s.kf_hops = yout.kf_hop_count;

                    xQueueOverwrite(g_flowQueue, &s);
                    if (flowValid) ++st.valid;
                    else ++st.rejected;
                }
                prevStamp = stamp;
            }
        }
        if (f) g_camera.release(f);
        xQueueOverwrite(g_statsQueue, &st);
        vTaskDelay(1);
    }
}

static void tickH7Uart(uint32_t now) {
    mavlink_message_t m;
    mavlink_status_t status;
    for (unsigned i = 0; i < 384 && g_h7Wire.available(); ++i) {
        if (!mavlink_parse_char(MAVLINK_COMM_0, g_h7Wire.read(), &m, &status)) continue;
        if (m.compid != MAV_COMP_AUTOPILOT) continue;

        if (m.msgid == MAVLINK_MSG_ID_HEARTBEAT && mavlink_msg_heartbeat_get_autopilot(&m) == 3) {
            g_fcSysId = m.sysid;
            g_lastHbMs = now;
            ++g_hbCount;
            g_fcArmed = (mavlink_msg_heartbeat_get_base_mode(&m) & 0x80) != 0;
            g_fcCustomMode = mavlink_msg_heartbeat_get_custom_mode(&m);
        } else if (g_fcSysId && m.sysid == g_fcSysId &&
                   m.msgid == MAVLINK_MSG_ID_ATTITUDE_QUATERNION) {
            mavlink_attitude_quaternion_t q;
            mavlink_msg_attitude_quaternion_decode(&m, &q);
            float quat[4] = {q.q1, q.q2, q.q3, q.q4};
            const float norm = q.q1 * q.q1 + q.q2 * q.q2 + q.q3 * q.q3 + q.q4 * q.q4;
            if (norm > 0.99f && norm < 1.01f) {
                float r, p, y;
                mavlink_quaternion_to_euler(quat, &r, &p, &y);
                g_rollDeg = r * RAD_TO_DEG;
                g_pitchDeg = p * RAD_TO_DEG;
                g_yawDeg = y * RAD_TO_DEG;
                g_lastAttMs = now;
            }
        } else if (g_fcSysId && m.sysid == g_fcSysId &&
                   m.msgid == MAVLINK_MSG_ID_RC_CHANNELS) {
            mavlink_rc_channels_t rc;
            mavlink_msg_rc_channels_decode(&m, &rc);
            g_rcCh1Us = rc.chan1_raw;
            g_rcCh2Us = rc.chan2_raw;
            g_rcCh3Us = rc.chan3_raw;
            g_rcCh4Us = rc.chan4_raw;
            g_lastRcMs = now;
#if !FLOW_NO_LIDAR
        } else if (g_fcSysId && m.sysid == g_fcSysId &&
                   m.msgid == MAV_MSG_ID_RANGEFINDER) {
            uint8_t raw[8] = {0};
            const size_t nCopy = (m.len < sizeof(raw)) ? static_cast<size_t>(m.len) : sizeof(raw);
            if (nCopy > 0) memcpy(raw, _MAV_PAYLOAD(&m), nCopy);
            float distM = 0.0f;
            memcpy(&distM, raw, sizeof(float));
            if (std::isfinite(distM) && distM >= 0.05f && distM <= 8.0f) {
                g_rangeM = distM;
                g_lastRangeMs = now;
            }
#endif
        }
    }

    if (g_fcSysId && (now - g_lastHbMs <= 3000)) {
        if (now - g_lastReqMs >= 500) {
            g_lastReqMs = now;
            mavlink_msg_heartbeat_pack(g_fcSysId, MAV_COMP_COMPANION, &m, 18, 8, 0, 0, 3);
            sendMav(m);
            mavlink_msg_command_long_pack(g_fcSysId, MAV_COMP_COMPANION, &m,
                                          g_fcSysId, MAV_COMP_AUTOPILOT, 512, 0,
                                          31, 0, 0, 0, 0, 0, 0);
            sendMav(m);
        }
        if (now - g_lastRcReqMs >= 3000U || (g_lastRcMs == 0 && now - g_lastRcReqMs >= 1000U)) {
            g_lastRcReqMs = now;
            // Stream RC_CHANNELS (msg 65) at 20 Hz (50000 us)
            mavlink_msg_command_long_pack(g_fcSysId, MAV_COMP_COMPANION, &m,
                                          g_fcSysId, MAV_COMP_AUTOPILOT, 511, 0,
                                          65.0f, 50000.0f, 0, 0, 0, 0, 0);
            sendMav(m);
        }
#if !FLOW_NO_LIDAR
        if (now - g_lastRangeReqMs >= 3000U || (g_lastRangeMs == 0 && now - g_lastRangeReqMs >= 1000U)) {
            g_lastRangeReqMs = now;
            // Stream RANGEFINDER (msg 173) at 10 Hz (100000 us)
            mavlink_msg_command_long_pack(g_fcSysId, MAV_COMP_COMPANION, &m,
                                          g_fcSysId, MAV_COMP_AUTOPILOT, 511, 0,
                                          173.0f, 100000.0f, 0, 0, 0, 0, 0);
            sendMav(m);
        }
#endif
    }
}

static void tickLed(uint32_t now) {
    CamStats st{};
    if (g_statsQueue) xQueuePeek(g_statsQueue, &st, 0);
    const bool camOk = strcmp(st.state, "running") == 0;
    const bool fcAlive = (g_fcSysId != 0) && (now - g_lastHbMs <= 2500);

    bool ledOn = false;
    if (!camOk) {
        ledOn = ((now / 150U) % 2U) == 0;
    } else if (fcAlive) {
        ledOn = true;
    } else {
        const uint32_t phase = now % 1600U;
        ledOn = (phase < 120U) || (phase >= 260U && phase < 380U);
    }
    digitalWrite(LED_BUILTIN, ledOn ? LOW : HIGH);
}

static void printStatusJson() {
    CamStats st{};
    if (g_statsQueue) xQueuePeek(g_statsQueue, &st, 0);
    const auto visSt = static_cast<VisualYawState>(g_visYawState);
    const char* visReason = VisualYawEstimator::healthReason(g_visHealthFlags, visSt);
    char buf[768];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"flow_visyaw\",\"fc_rx\":\"D7\",\"fc_tx\":\"D6\",\"esp_rx\":\"D6\",\"esp_tx\":\"D7\",\"baud\":115200,\"uwb\":false,\"lidar\":%s,"
             "\"cam\":\"%s\",\"cam_err\":%d,\"pid\":%d,\"frames\":%lu,\"valid\":%lu,"
             "\"qual\":%u,\"feat\":%u,\"inl\":%u,\"fc_sys\":%u,\"hb\":%lu,"
             "\"flow_sent\":%lu,\"vis_sent\":%lu,\"vis_valid\":%s,"
             "\"vis_yaw_d\":%.2f,\"fc_yaw_d\":%.2f,\"vis_sigma_d\":%.2f,"
             "\"vis_hz\":%.1f,\"vis_reason\":\"%s\","
             "\"rc\":[%u,%u,%u,%u],\"rng_m\":%.2f,\"gated\":%s,\"gate_reason\":\"%s\",\"gated_cnt\":%lu}",
             FLOW_NO_LIDAR ? "false" : "true",
             st.state, st.error, st.pid,
             static_cast<unsigned long>(st.frames),
             static_cast<unsigned long>(st.valid),
             static_cast<unsigned>(st.quality),
             static_cast<unsigned>(st.features),
             static_cast<unsigned>(st.inliers),
             static_cast<unsigned>(g_fcSysId),
             static_cast<unsigned long>(g_hbCount),
             static_cast<unsigned long>(g_flowSent),
             static_cast<unsigned long>(g_visYawSent),
             g_visYawValid ? "true" : "false",
             g_visYawRad * RAD_TO_DEG,
             g_yawDeg,
             g_visYawSigmaRad * RAD_TO_DEG,
             g_visTxHz,
             visReason,
             static_cast<unsigned>(g_rcCh1Us),
             static_cast<unsigned>(g_rcCh2Us),
             static_cast<unsigned>(g_rcCh3Us),
             static_cast<unsigned>(g_rcCh4Us),
             g_rangeM,
             g_flowGated ? "true" : "false",
             g_gateReason,
             static_cast<unsigned long>(g_flowGatedCnt));
    usbPrintln(buf);
}

static void printVisYawJson() {
    const auto st = static_cast<VisualYawState>(g_visYawState);
    const char* stateStr = VisualYawEstimator::stateName(st);
    const char* reasonStr = VisualYawEstimator::healthReason(g_visHealthFlags, st);
    char buf[520];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"vis_yaw\",\"valid\":%s,\"state\":\"%s\",\"reason\":\"%s\","
             "\"vis_yaw_d\":%.2f,\"ff_yaw_d\":%.2f,\"kf_yaw_d\":%.2f,\"fc_yaw_d\":%.2f,"
             "\"sigma_d\":%.2f,\"hz\":%.1f,\"lat_ms\":%.1f,\"proc_ms\":%.2f,"
             "\"luma\":%.1f,\"std\":%.1f,\"sharp\":%.1f,\"inl\":%u,"
             "\"spread\":%.1f,\"iso\":%.2f,\"geo_res\":%.2f,"
             "\"kf_good\":%lu,\"kf_hops\":%lu,\"reset_cnt\":%u}",
             g_visYawValid ? "true" : "false", stateStr, reasonStr,
             g_visYawRad * RAD_TO_DEG,
             g_lastVisSample.ff_yaw_rad * RAD_TO_DEG,
             g_lastVisSample.kf_yaw_rad * RAD_TO_DEG,
             g_yawDeg,
             g_visYawSigmaRad * RAD_TO_DEG,
             g_visTxHz, g_visLatMs,
             static_cast<float>(g_lastVisSample.proc_us) * 0.001f,
             g_lastVisSample.mean_luma, g_lastVisSample.luma_std,
             g_lastVisSample.sharpness, static_cast<unsigned>(g_lastVisSample.inliers),
             g_lastVisSample.spread_px, g_lastVisSample.isotropy,
             g_lastVisSample.geo_residual_px,
             static_cast<unsigned long>(g_kfGoodCnt),
             static_cast<unsigned long>(g_kfHops),
             static_cast<unsigned>(g_yawResetCnt));
    usbPrintln(buf);
}

static void handleUsbCommands() {
    static char cmd[64];
    static size_t len = 0;
    while (Serial.available()) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;
        if (c == '\n') {
            cmd[len] = '\0';
            len = 0;
            if (strcmp(cmd, "STATUS") == 0 || strcmp(cmd, "PING") == 0) {
                printStatusJson();
            } else if (strcmp(cmd, "VIS_YAW") == 0) {
                printVisYawJson();
            } else if (strcmp(cmd, "VIS_RESET") == 0) {
                if (g_fcArmed) {
                    usbPrintln("{\"type\":\"vis_reset\",\"ok\":false,\"reason\":\"armed\"}");
                } else {
                    g_visResetReq = true;
                    usbPrintln("{\"type\":\"vis_reset\",\"ok\":true}");
                }
            } else if (len == 0 && cmd[0] != '\0') {
                usbPrintln("{\"type\":\"command_error\"}");
            } else if (cmd[0] != '\0') {
                char ebuf[96];
                snprintf(ebuf, sizeof(ebuf), "{\"type\":\"command_error\",\"cmd\":\"%s\"}", cmd);
                usbPrintln(ebuf);
            }
        } else if (len + 1 < sizeof(cmd)) {
            cmd[len++] = c;
        }
    }
}

} // namespace

void setup() {
    esp_log_level_set("*", ESP_LOG_NONE);
    Serial.setTxBufferSize(4096);
    Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
    Serial.setTxTimeoutMs(5);
#endif
    delay(400);

    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, HIGH);

    g_h7Wire.setRxBufferSize(4096);
    g_h7Wire.setTxBufferSize(1024);
    g_h7Wire.begin(115200, SERIAL_8N1, D6, D7); // H7 TX -> D6 (ESP RX), H7 RX <- D7 (ESP TX)

    g_flowQueue = xQueueCreate(1, sizeof(FlowSample));
    g_statsQueue = xQueueCreate(1, sizeof(CamStats));

    xTaskCreatePinnedToCore(cameraTask, "E-camera", 8192, nullptr, 1, nullptr, 0);

    printStatusJson();
}

void loop() {
    const uint32_t now = millis();
    tickH7Uart(now);
    tickLed(now);
    handleUsbCommands();

    FlowSample s{};
    if (g_flowQueue && xQueueReceive(g_flowQueue, &s, 0) == pdTRUE) {
        g_lastVisSample = s;
        g_visYawValid = s.yaw_valid;
        g_visYawRad = s.vis_yaw_rad;
        g_visYawSigmaRad = s.yaw_sigma_rad;
        g_visYawState = s.yaw_state;
        g_visHealthFlags = s.health_flags;
        g_yawGoodFrames = s.yaw_good_frames;
        g_kfGoodCnt = s.kf_good_cnt;
        g_kfHops = s.kf_hops;
        g_yawResetCnt = s.yaw_reset_cnt;

        const bool fresh = (static_cast<uint64_t>(esp_timer_get_time()) - s.stamp_us) <= MAX_AGE_US;
        const bool fcAlive = (g_fcSysId != 0) && (now - g_lastHbMs <= 2500);

        const bool rcFresh = (g_lastRcMs != 0) && (now - g_lastRcMs <= 600U);
        const bool inFlowHold = (g_fcCustomMode == 22U);
        const bool rcYawActive = inFlowHold && rcFresh &&
            validRc(g_rcCh4Us) && (std::abs(static_cast<int>(g_rcCh4Us) - 1515) > 40);
        const int rpGateThreshUs = rcYawActive ? 110 : 45;
        const bool rcRpMoved = inFlowHold && rcFresh && (
            (validRc(g_rcCh1Us) && std::abs(static_cast<int>(g_rcCh1Us) - 1510) > rpGateThreshUs) ||
            (validRc(g_rcCh2Us) && std::abs(static_cast<int>(g_rcCh2Us) - 1505) > rpGateThreshUs));
        const bool stickMoved = rcRpMoved;
        if (stickMoved) {
            g_lastGateActiveMs = now;
        }
        const bool holdoff = inFlowHold && (g_lastGateActiveMs != 0) && (now - g_lastGateActiveMs < 150U);
        const bool wantGate = stickMoved || holdoff;
        bool keepalive = false;
        if (wantGate) {
            if (g_gateStartMs == 0) {
                g_gateStartMs = now;
                g_lastKeepaliveMs = now;
            } else if (now - g_lastKeepaliveMs >= 3500U) {
                // Allow 1 valid flow frame every 3.5s so EKF3 never hits its 5s aiding timeout
                keepalive = true;
                g_lastKeepaliveMs = now;
            }
        } else {
            g_gateStartMs = 0;
        }
        g_flowGated = wantGate && !keepalive;
        g_gateReason = keepalive ? "ekf_keepalive" :
                       (rcRpMoved ? "rc_rp" :
                       (holdoff ? "holdoff" : "none"));

        if (fresh && fcAlive) {
            if (g_flowGated) {
                mavlink_message_t msg;
                mavlink_msg_optical_flow_pack(
                    g_fcSysId, MAV_COMP_COMPANION, &msg,
                    s.stamp_us, 0, 0, 0, NAN, NAN, 0, -1.0f, 0.0f, 0.0f
                );
                if (sendMav(msg)) {
                    ++g_flowGatedCnt;
                }
            } else if (s.flow_valid) {
#if FLOW_NO_LIDAR
                const float hM = NOMINAL_HOVER_H_M;
#else
                const bool rangeFresh = (g_lastRangeMs != 0) && (now - g_lastRangeMs <= 600U) && (g_rangeM >= 0.25f);
                const float hM = rangeFresh ? fminf(4.0f, g_rangeM) : NOMINAL_HOVER_H_M;
#endif
                const float omegaZ = (s.dt_us >= 5000U && std::isfinite(s.rot_rad))
                    ? (FLOW_YAW_SIGN * s.rot_rad * (1000000.0f / static_cast<float>(s.dt_us)))
                    : 0.0f;
                const float cOff = cosf(CAM_YAW_OFFSET_RAD);
                const float sOff = sinf(CAM_YAW_OFFSET_RAD);
                const float vxBody = cOff * s.vx_rad - sOff * s.vy_rad;
                const float vyBody = sOff * s.vx_rad + cOff * s.vy_rad;
                const float vxCg = vxBody + (CAM_LEVER_X_M / hM) * omegaZ;
                const float vyCg = vyBody + (CAM_LEVER_Y_M / hM) * omegaZ;
                mavlink_message_t msg;
                mavlink_msg_optical_flow_pack(
                    g_fcSysId, MAV_COMP_COMPANION, &msg,
                    s.stamp_us, 0, 0, 0, NAN, NAN, s.quality, -1.0f, vxCg, vyCg
                );
                if (sendMav(msg)) {
                    ++g_flowSent;
                }
            }
        }

        // Strictly independent pure-visual yaw output (20..30 Hz when healthy).
        // Silence when !s.yaw_valid so EKF3 coasts on IMU gyro.
        if (fcAlive && fresh && s.yaw_valid && (now - g_lastVisSendMs >= 25U)) {
            float cov[21] = {0};
            cov[0] = 10.0f;
            cov[6] = 10.0f;
            cov[11] = 10.0f;
            const float yawVar = fmaxf(0.000625f, fminf(0.25f, s.yaw_sigma_rad * s.yaw_sigma_rad));
            cov[15] = yawVar;
            cov[18] = yawVar;
            cov[20] = yawVar;

            mavlink_message_t vmsg;
            mavlink_msg_vision_position_estimate_pack(
                g_fcSysId, MAV_COMP_COMPANION, &vmsg,
                s.stamp_us, 0.0f, 0.0f, 0.0f,
                0.0f, 0.0f, s.vis_yaw_rad, cov, s.yaw_reset_cnt
            );
            if (sendMav(vmsg)) {
                ++g_visYawSent;
                g_lastVisSendMs = now;
                g_visLatMs = 0.001f * static_cast<float>(
                    static_cast<uint64_t>(esp_timer_get_time()) - s.stamp_us);
                if (g_visTxWindowStartMs == 0) g_visTxWindowStartMs = now;
                ++g_visTxWindowCount;
                const uint32_t winMs = now - g_visTxWindowStartMs;
                if (winMs >= 1000U) {
                    g_visTxHz = static_cast<float>(g_visTxWindowCount) * 1000.0f /
                                static_cast<float>(winMs);
                    g_visTxWindowStartMs = now;
                    g_visTxWindowCount = 0;
                }
            }
        }
    }

    if (now - g_lastStatusMs >= 1000U) {
        g_lastStatusMs = now;
        printStatusJson();
    }
}
