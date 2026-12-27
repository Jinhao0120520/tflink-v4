#include <Arduino.h>
#include <FS.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <WiFi.h>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <esp_log.h>
#include <esp_now.h>
#include <esp_timer.h>
#include <esp_wifi.h>

#include "camera.h"
#include "camera_optical_flow.h"
#include "espnow_protocol.h"
#include "ground_field_session.h"
#include "h7_pressure_observer.h"
#include "pure_uwb_observer.h"
#include "h7_mavlink/h7_ground_dialect/mavlink.h"
#include "uwb_driver.h"
#include "uwb_position_solver.h"
#include "visual_yaw_estimator.h"

// ============================================================================
// XIAO ESP32-S3 Sense (Node E / #5) 全功能機載夥伴電腦韌體：
//   1. OV3660 30 Hz 光流 + 對稱梯度 Keyframe 視覺航向 (Core 0)
//   2. BU01 DW1000 UWB 掃描 4 基站 + 2D/3D 離群值剔除定位解算 (Core 1)
//   3. ESP-NOW (CH1, WIFI_PS_NONE) 自動接收基站鎖定座標 + 10 Hz 廣播機載遙測
//   4. H7 UART MAVLink (OPTICAL_FLOW ~30 Hz + VISION_POSITION_ESTIMATE ~10 Hz)
//   5. 2 MB PSRAM 飛行中零寫入 + 落地上鎖自動 Flush LittleFS (/flow_XXXX.csv)
// ============================================================================

namespace {

constexpr uint8_t MAV_COMP_COMPANION = 197; // MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY
constexpr uint8_t MAV_COMP_AUTOPILOT = 1;

constexpr int CAM_W = 160;
constexpr int CAM_H = 120;
constexpr float FOCAL_PX = 90.96f;
constexpr float FLOW_YAW_SIGN = -1.0f;
constexpr uint64_t MAX_AGE_US = 200000;
constexpr size_t PSRAM_LOG_CAP = 2 * 1024 * 1024;
constexpr size_t HEAP_LOG_CAP = 32 * 1024;

constexpr uint8_t kBcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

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

struct EspRxMsg {
    uint32_t received_ms;
    uint8_t len;
    uint8_t data[250];
};

static QueueHandle_t g_flowQueue = nullptr;
static QueueHandle_t g_statsQueue = nullptr;
static QueueHandle_t g_espRxQueue = nullptr;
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
static H7PressureObserver g_pressure;
static uint32_t g_hbCount = 0;
static uint32_t g_flowSent = 0;
static uint32_t g_txSkips = 0;
static float g_rollDeg = 0.0f, g_pitchDeg = 0.0f, g_yawDeg = 0.0f;
static float g_rollRad = 0.0f, g_pitchRad = 0.0f, g_yawRad = 0.0f;
static uint32_t g_lastAttMs = 0;

// Latest flow summary for ESP-NOW & STATUS
static float g_lastFxRads = 0.0f;
static float g_lastFyRads = 0.0f;
static uint8_t g_lastFlowQual = 0;

// Pure-visual dual-path yaw state (independent of EKF3 fused attitude)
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
static uint8_t g_uwbResetCnt = 0;
static bool g_wasUwbPosFresh = false;
static uint32_t g_uwbDropMs = 0;
static FlowSample g_lastVisSample{};
static bool g_visStreamEnable = false;
static uint32_t g_lastVisStreamMs = 0;

// ESP-NOW & Ground Geometry state
static bool g_espNowOk = false;
static uint32_t g_espTxOk = 0;
static uint32_t g_espRxOk = 0;
static uint32_t g_lastEspTxMs = 0;
static char g_macStr[20] = "00:00:00:00:00:00";
static uint32_t g_anchorLastSeenMs[4]{};
static uint8_t g_anchorChipOk[4]{};
static uint8_t g_anchorState[4]{};

// UWB Position state
static Preferences g_prefs;
static uint16_t g_antDelay = uwb_drv::DEFAULT_ANTENNA_DELAY;
static float g_fieldYawDeg = 0.0f;
static float g_zHintCm = 55.0f;
static bool g_uwbPosEnable = true;

static uwb_pos::AnchorGeometry g_geo{};
static const char* g_geoSrc = "none";
static uwb_pos::GroundFieldSession g_fieldSession;
static uwb_drv::UwbSnapshot g_uwbSnap{};
static uint32_t g_lastSweeps = 0;
static uint32_t g_lastPrintedManualSeq = 0;
static uwb_pos::PositionTracker g_posTracker;
static uwb_pos::PositionFix g_uwbFix{};
static uint32_t g_uwbLastValidMs = 0;
static float g_nedN = 0.0f, g_nedE = 0.0f, g_nedD = 0.0f;

// Teammate peer & distributed swarm state
struct PeerTrack {
    bool valid = false;
    bool fix = false;
    uint32_t last_ms = 0;
    float x_cm = 0.0f;
    float y_cm = 0.0f;
    float z_cm = 0.0f;
};
static PeerTrack g_peers[4]{};
static uint8_t g_peerNode = 0;
static uint32_t g_peerLastMs = 0;
static bool g_peerUwbFix = false;
static float g_peerXcm = 0.0f, g_peerYcm = 0.0f, g_peerZcm = 0.0f;

static uint16_t g_rcCh7Us = 0;
static uint16_t g_rcCh8Us = 0;
static uint32_t g_lastRcMs = 0;
static uint32_t g_lastRcReqMs = 0;

static bool g_velValid = false;
static uint32_t g_velPrevMs = 0;
static float g_velPrevXcm = 0.0f, g_velPrevYcm = 0.0f;
static float g_velXcms = 0.0f, g_velYcms = 0.0f;

static bool g_hasPlan = false;
static uint32_t g_planRxMs = 0;
static uwb_proto::SwarmPlanPkt g_planRx{};
static bool g_hasSafety = false;
static uint32_t g_safetyRxMs = 0;
static uwb_proto::SwarmSafetyPkt g_safetyRx{};

static bool g_swarmEnable = true;
static uint32_t g_lastGuidedTxMs = 0;
static uint32_t g_guidedTxCount = 0;
static uint8_t g_swarmActiveCmd = 0;
static uint8_t g_swarmGuardState = 0;

// LittleFS + PSRAM logger state
static bool g_fsOk = false;
static char g_logPath[32] = {0};
static File g_logFile;
static uint8_t* g_logMem = nullptr;
static size_t g_logCap = 0;
static size_t g_logLen = 0;
static bool g_logPsram = false;
static bool g_wasArmed = false;
static uint32_t g_logLines = 0;
static uint32_t g_droppedLines = 0;
static uint32_t g_logBytes = 0;
static size_t g_fsUsedCached = 0;
static size_t g_fsTotalCached = 0;
static uint32_t g_lastFlushMs = 0;
static uint32_t g_lastUsbHbMs = 0;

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

// ============================================================================
// NVS Configuration & Geometry Helpers (Never write NVS while armed!)
// ============================================================================

static void loadNvsConfig() {
    if (g_prefs.begin("uwb_cfg", true)) {
        const uint16_t d = g_prefs.getUShort("ant_delay", uwb_drv::DEFAULT_ANTENNA_DELAY);
        if (d >= 10000 && d <= 22000) g_antDelay = d;
        const float y = g_prefs.getFloat("field_yaw", 0.0f);
        if (std::isfinite(y) && y >= 0.0f && y < 360.0f) g_fieldYawDeg = y;
        const float z = g_prefs.getFloat("z_hint", 55.0f);
        if (std::isfinite(z) && z >= 0.0f && z <= 600.0f) g_zHintCm = z;
        g_uwbPosEnable = g_prefs.getBool("uwb_pos_en", true);
        g_prefs.end();
    }
}

static void saveCfgToNvs() {
    if (g_fcArmed) return;
    if (g_prefs.begin("uwb_cfg", false)) {
        g_prefs.putUShort("ant_delay", g_antDelay);
        g_prefs.putFloat("field_yaw", g_fieldYawDeg);
        g_prefs.putFloat("z_hint", g_zHintCm);
        g_prefs.putBool("uwb_pos_en", g_uwbPosEnable);
        g_prefs.end();
    }
}

static void clearGeoNvs() {
    if (g_fcArmed) return;
    if (g_prefs.begin("uwb_geo", false)) {
        g_prefs.clear();
        g_prefs.end();
    }
}

// ============================================================================
// Core 0 Camera + Symmetric-LK Keyframe Optical Flow Task
// ============================================================================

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
                    yin.frame_ok = (static_cast<uint64_t>(esp_timer_get_time()) - stamp <= MAX_AGE_US);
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

// ============================================================================
// ESP-NOW Setup, RX Dispatch & 10 Hz Airborne State Broadcast
// ============================================================================

void onEspNowRecv(const uint8_t*, const uint8_t* data, int len) {
    if (!g_espRxQueue || !data || len < static_cast<int>(sizeof(uwb_proto::PacketHeader)) ||
        len > 250) {
        return;
    }
    EspRxMsg msg{};
    msg.received_ms = millis();
    msg.len = static_cast<uint8_t>(len);
    memcpy(msg.data, data, msg.len);
    xQueueSend(g_espRxQueue, &msg, 0);
}

static void initEspNow() {
    g_espRxQueue = xQueueCreate(24, sizeof(EspRxMsg));
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false, true);
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_channel(uwb_proto::kWifiChannel, WIFI_SECOND_CHAN_NONE);

    uint8_t mac[6]{};
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    snprintf(g_macStr, sizeof(g_macStr), "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    if (esp_now_init() != ESP_OK) {
        g_espNowOk = false;
        return;
    }
    esp_now_register_recv_cb(onEspNowRecv);

    esp_now_peer_info_t peer{};
    memcpy(peer.peer_addr, kBcastMac, 6);
    peer.channel = 0; // Follow active STA channel (channel 1)
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) {
        g_espNowOk = false;
        return;
    }
    g_espNowOk = true;
}

template <typename PktT>
static bool sendEspNow(const PktT& pkt) {
    if (!g_espNowOk) return false;
    if (esp_now_send(kBcastMac, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt)) == ESP_OK) {
        ++g_espTxOk;
        return true;
    }
    return false;
}

static void invalidateGroundMap() {
    g_geo = {};
    g_geoSrc = "none";
    g_posTracker.reset();
    g_uwbFix = {};
    g_uwbLastValidMs = 0;
    g_velValid = false;
    g_velXcms = g_velYcms = 0.0f;
    g_nedN = g_nedE = g_nedD = 0.0f;
}

static bool geometryChanged(const uwb_pos::AnchorGeometry& a,
                            const uwb_proto::GeometryLockPkt& b) {
    if (!a.locked || a.session_id != b.session_id ||
        a.anchor_count != b.anchor_count || a.valid_mask != b.valid_mask) {
        return true;
    }
    for (int i = 0; i < 4; ++i) {
        if (fabsf(a.x_cm[i] - b.x_cm[i]) > 0.05f ||
            fabsf(a.y_cm[i] - b.y_cm[i]) > 0.05f ||
            fabsf(a.z_cm[i] - b.z_cm[i]) > 0.05f) {
            return true;
        }
    }
    return false;
}

static void tickEspNow(uint32_t now) {
    if (g_geo.locked && !g_fieldSession.current(now)) {
        g_fieldSession.forgetLock();
        invalidateGroundMap();
    }
    if (!g_espNowOk || !g_espRxQueue) return;

    EspRxMsg msg{};
    while (xQueueReceive(g_espRxQueue, &msg, 0) == pdTRUE) {
        const auto* hdr = reinterpret_cast<const uwb_proto::PacketHeader*>(msg.data);
        if (hdr->magic != uwb_proto::kMagic || hdr->version != uwb_proto::kVersion) continue;
        ++g_espRxOk;

        const auto type = static_cast<uwb_proto::MsgType>(hdr->type);
        if (type == uwb_proto::MsgType::Hello &&
            msg.len == sizeof(uwb_proto::HelloPkt)) {
            const auto* p = reinterpret_cast<const uwb_proto::HelloPkt*>(msg.data);
            const uint32_t checkedMs = millis();
            g_fieldSession.observe(*p, msg.received_ms, checkedMs);
            if (g_geo.locked && !g_fieldSession.current(checkedMs)) {
                g_fieldSession.forgetLock();
                invalidateGroundMap();
            }
            if (hdr->src_node >= 1 && hdr->src_node <= 4) {
                const uint8_t idx = hdr->src_node - 1;
                g_anchorLastSeenMs[idx] = now;
                g_anchorChipOk[idx] = p->chip_ok;
                g_anchorState[idx] = p->state;
                if (p->state == static_cast<uint8_t>(uwb_proto::AnchorState::Survey)) {
                    uwb_drv::pauseSweeps(1500);
                }
            }
        } else if (type == uwb_proto::MsgType::GeometryLock &&
                   msg.len == sizeof(uwb_proto::GeometryLockPkt)) {
            const auto* p = reinterpret_cast<const uwb_proto::GeometryLockPkt*>(msg.data);
            // A publishes one immutable geometry per session. Conflicting repeats
            // do not extend the lease for the previously accepted coordinates.
            if (g_geo.locked && g_geo.session_id == p->session_id && geometryChanged(g_geo, *p)) continue;
            if (g_fieldSession.accept(*p, msg.received_ms, millis())) {
                g_geo.locked = true;
                g_geo.session_id = p->session_id;
                g_geo.anchor_count = p->anchor_count;
                g_geo.valid_mask = p->valid_mask;
                for (int i = 0; i < 4; ++i) {
                    g_geo.x_cm[i] = p->x_cm[i];
                    g_geo.y_cm[i] = p->y_cm[i];
                    g_geo.z_cm[i] = p->z_cm[i];
                }
                g_geo.closure_err_cm = p->closure_err_cm;
                g_geo.rms_err_cm = p->rms_err_cm;
                g_geoSrc = "espnow";
                uwb_drv::pauseSweeps(0);
            }
        } else if (type == uwb_proto::MsgType::AirborneState &&
                   msg.len == sizeof(uwb_proto::AirborneStatePkt)) {
            const auto* p = reinterpret_cast<const uwb_proto::AirborneStatePkt*>(msg.data);
            if (hdr->src_node != uwb_drv::NODE && hdr->src_node >= 5 && hdr->src_node <= 8) {
                const uint8_t pidx = hdr->src_node - 5;
                g_peers[pidx].valid = true;
                g_peers[pidx].fix = (p->flags & (1U << 4)) != 0;
                g_peers[pidx].last_ms = now;
                g_peers[pidx].x_cm = p->x_cm;
                g_peers[pidx].y_cm = p->y_cm;
                g_peers[pidx].z_cm = p->z_cm;
                g_peerNode = hdr->src_node;
                g_peerLastMs = now;
                g_peerUwbFix = g_peers[pidx].fix;
                g_peerXcm = p->x_cm;
                g_peerYcm = p->y_cm;
                g_peerZcm = p->z_cm;
            }
        } else if (type == uwb_proto::MsgType::AirborneStateV2 &&
                   msg.len == sizeof(uwb_proto::AirborneStateV2Pkt)) {
            const auto* p = reinterpret_cast<const uwb_proto::AirborneStateV2Pkt*>(msg.data);
            if (hdr->src_node != uwb_drv::NODE && hdr->src_node >= 5 && hdr->src_node <= 8) {
                const uint8_t pidx = hdr->src_node - 5;
                g_peers[pidx].valid = true;
                g_peers[pidx].fix = (p->flags & (1U << 4)) != 0;
                g_peers[pidx].last_ms = now;
                g_peers[pidx].x_cm = p->x_cm;
                g_peers[pidx].y_cm = p->y_cm;
                g_peers[pidx].z_cm = p->z_cm;
                g_peerNode = hdr->src_node;
                g_peerLastMs = now;
                g_peerUwbFix = g_peers[pidx].fix;
                g_peerXcm = p->x_cm;
                g_peerYcm = p->y_cm;
                g_peerZcm = p->z_cm;
            }
        } else if (type == uwb_proto::MsgType::SwarmPlan &&
                   msg.len == sizeof(uwb_proto::SwarmPlanPkt)) {
            memcpy(&g_planRx, msg.data, sizeof(g_planRx));
            g_planRxMs = now;
            g_hasPlan = true;
        } else if (type == uwb_proto::MsgType::SwarmSafety &&
                   msg.len == sizeof(uwb_proto::SwarmSafetyPkt)) {
            memcpy(&g_safetyRx, msg.data, sizeof(g_safetyRx));
            g_safetyRxMs = now;
            g_hasSafety = true;
        }
    }

    now = millis();
    if (now - g_lastEspTxMs >= 100) {
        g_lastEspTxMs = now;
        CamStats cst{};
        if (g_statsQueue) xQueuePeek(g_statsQueue, &cst, 0);
        const bool camOk = strcmp(cst.state, "running") == 0;
        const bool fixFresh = g_uwbFix.valid && (now - g_uwbLastValidMs <= 450U);
        const bool rcFresh = (g_lastRcMs != 0) && (now - g_lastRcMs <= 1500U);
        const bool rcEstop = rcFresh && (g_rcCh7Us > 1700U);

        uint8_t swarmReq = static_cast<uint8_t>(uwb_proto::SwarmCmd::Off);
        if (uwb_drv::NODE == 5) {
            if (rcEstop) {
                swarmReq = static_cast<uint8_t>(uwb_proto::SwarmCmd::EstopHold);
            } else if (g_fcArmed && rcFresh) {
                if (g_rcCh8Us > 1700U) swarmReq = static_cast<uint8_t>(uwb_proto::SwarmCmd::Follow);
                else if (g_rcCh8Us >= 1300U) swarmReq = static_cast<uint8_t>(uwb_proto::SwarmCmd::Hold);
                else swarmReq = static_cast<uint8_t>(uwb_proto::SwarmCmd::Off);
            }
            g_swarmActiveCmd = swarmReq;
        } else {
            swarmReq = g_swarmActiveCmd;
        }

        uwb_proto::AirborneStateV2Pkt pkt{};
        uwb_proto::initHeader(pkt.hdr, uwb_proto::MsgType::AirborneStateV2, uwb_drv::NODE);
        pkt.uptime_ms = now;
        pkt.geo_session_id = g_geo.locked ? g_geo.session_id : 0;
        pkt.fc_sysid = g_fcSysId;
        pkt.flags = (g_fcArmed ? (1U << 0) : 0U) |
                    (camOk ? (1U << 1) : 0U) |
                    (g_uwbSnap.chip_ready ? (1U << 2) : 0U) |
                    (g_geo.locked ? (1U << 3) : 0U) |
                    (fixFresh ? (1U << 4) : 0U) |
                    (rcFresh ? (1U << 5) : 0U) |
                    (rcEstop ? (1U << 6) : 0U) |
                    ((g_fcCustomMode == 4U) ? (1U << 7) : 0U);
        pkt.fc_mode = static_cast<uint8_t>(g_fcCustomMode & 0xFFU);
        pkt.flow_qual = g_lastFlowQual;
        pkt.valid_range_mask = g_uwbSnap.valid_mask;
        pkt.used_anchors = fixFresh ? g_uwbFix.used_count : 0;
        pkt.rc_ch8_us = rcFresh ? g_rcCh8Us : 0U;
        pkt.swarm_req_cmd = swarmReq;
        pkt.peer_range_mask = g_uwbSnap.peer_valid_mask;
        pkt.x_cm = fixFresh ? g_uwbFix.filt_x_cm : 0.0f;
        pkt.y_cm = fixFresh ? g_uwbFix.filt_y_cm : 0.0f;
        pkt.z_cm = fixFresh ? g_uwbFix.filt_z_cm : 0.0f;
        pkt.vx_cms = (fixFresh && g_velValid) ? g_velXcms : 0.0f;
        pkt.vy_cms = (fixFresh && g_velValid) ? g_velYcms : 0.0f;
        pkt.rms_cm = fixFresh ? g_uwbFix.rms_cm : 0.0f;
        pkt.hdop = fixFresh ? g_uwbFix.hdop : 0.0f;
        for (int i = 0; i < 4; ++i) {
            const bool freshA = std::isfinite(g_uwbSnap.ranges_cm[i]) &&
                                g_uwbSnap.range_ms[i] != 0 &&
                                (now - g_uwbSnap.range_ms[i] <= 450U) &&
                                (!g_geo.locked || g_fieldSession.rangeFromMap(g_uwbSnap.range_ms[i], now));
            pkt.ranges_cm[i] = freshA ? g_uwbSnap.ranges_cm[i] : NAN;
            const bool freshP = std::isfinite(g_uwbSnap.peer_ranges_cm[i]) &&
                                g_uwbSnap.peer_ranges_ms[i] != 0 &&
                                (now - g_uwbSnap.peer_ranges_ms[i] <= 450U);
            pkt.peer_ranges_cm[i] = freshP ? g_uwbSnap.peer_ranges_cm[i] : NAN;
        }
        pkt.roll_d = g_rollDeg;
        pkt.pitch_d = g_pitchDeg;
        pkt.yaw_d = g_yawDeg;
        pkt.vis_yaw_d = g_visYawRad * RAD_TO_DEG;
        pkt.fx_rads = g_lastFxRads;
        pkt.fy_rads = g_lastFyRads;
        sendEspNow(pkt);
    }
}

// ============================================================================
// UWB Snapshot & 2D/3D Solver Polling
// ============================================================================

static void tickUwbPosition(uint32_t now) {
    uwb_drv::UwbSnapshot snap{};
    if (!uwb_drv::getSnapshot(snap)) return;
    g_uwbSnap = snap;
    g_antDelay = snap.antenna_delay;

    if (snap.manual_seq != g_lastPrintedManualSeq) {
        g_lastPrintedManualSeq = snap.manual_seq;
        char rbuf[160];
        if (std::isfinite(snap.manual_dist_m)) {
            snprintf(rbuf, sizeof(rbuf),
                     "{\"type\":\"uwb_range\",\"peer\":%u,\"dist_m\":%.3f,\"err\":\"none\"}",
                     static_cast<unsigned>(snap.manual_peer), snap.manual_dist_m);
        } else {
            snprintf(rbuf, sizeof(rbuf),
                     "{\"type\":\"uwb_range\",\"peer\":%u,\"dist_m\":null,\"err\":\"%s\"}",
                     static_cast<unsigned>(snap.manual_peer),
                     snap.manual_err ? snap.manual_err : "unknown");
        }
        usbPrintln(rbuf);
    }

    if (snap.sweeps != g_lastSweeps) {
        g_lastSweeps = snap.sweeps;
        if (g_geo.locked) {
            uint8_t freshMask = 0;
            for (int i = 0; i < 4; ++i) {
                if (std::isfinite(snap.ranges_cm[i]) && g_fieldSession.rangeFromMap(snap.range_ms[i], now)) {
                    freshMask |= static_cast<uint8_t>(1U << i);
                }
            }
            const auto fix = g_posTracker.update(g_geo, snap.ranges_cm, freshMask, g_zHintCm, now);
            g_uwbFix = fix;
            if (fix.valid) {
                if (g_velValid && now > g_velPrevMs) {
                    const float dt = 0.001f * static_cast<float>(now - g_velPrevMs);
                    if (dt >= 0.04f && dt <= 0.60f) {
                        float rvx = (fix.filt_x_cm - g_velPrevXcm) / dt;
                        float rvy = (fix.filt_y_cm - g_velPrevYcm) / dt;
                        const float spd = std::hypotf(rvx, rvy);
                        if (spd > 200.0f && spd > 1e-3f) {
                            rvx *= 200.0f / spd;
                            rvy *= 200.0f / spd;
                        }
                        g_velXcms += 0.35f * (rvx - g_velXcms);
                        g_velYcms += 0.35f * (rvy - g_velYcms);
                    } else if (dt > 0.60f) {
                        g_velXcms = 0.0f;
                        g_velYcms = 0.0f;
                    }
                }
                g_velPrevXcm = fix.filt_x_cm;
                g_velPrevYcm = fix.filt_y_cm;
                g_velPrevMs = now;
                g_velValid = true;
                g_uwbLastValidMs = now;
                uwb_pos::localToNed(fix.filt_x_cm, fix.filt_y_cm, fix.filt_z_cm,
                                    g_fieldYawDeg, g_nedN, g_nedE, g_nedD);
            } else if (now - g_uwbLastValidMs > 600U) {
                g_velValid = false;
                g_velXcms = 0.0f;
                g_velYcms = 0.0f;
            }
        }
    }
}

// ============================================================================
// LittleFS + PSRAM Flight Logger
// ============================================================================

static void pruneOldestLogsIfNeeded() {
    if (!g_fsOk) return;
    while (LittleFS.totalBytes() > 0 && LittleFS.usedBytes() * 100 / LittleFS.totalBytes() >= 82) {
        File root = LittleFS.open("/");
        if (!root) break;
        String oldest = "";
        File entry = root.openNextFile();
        while (entry) {
            String name = String(entry.name());
            if (!name.startsWith("/")) name = "/" + name;
            if (name.startsWith("/flow_") && name.endsWith(".csv") && name != String(g_logPath)) {
                if (oldest.isEmpty() || name < oldest) oldest = name;
            }
            entry = root.openNextFile();
        }
        root.close();
        if (oldest.isEmpty()) break;
        LittleFS.remove(oldest);
    }
}

static void openNextLogFile() {
    if (!g_fsOk) return;
    if (g_logFile) g_logFile.close();
    pruneOldestLogsIfNeeded();

    int maxIdx = 0;
    File root = LittleFS.open("/");
    if (!root) {
        g_logPath[0] = '\0';
        return;
    }
    File entry = root.openNextFile();
    while (entry) {
        String name = String(entry.name());
        int p = name.indexOf("flow_");
        if (p >= 0) {
            int idx = name.substring(p + 5).toInt();
            if (idx > maxIdx) maxIdx = idx;
        }
        entry = root.openNextFile();
    }
    root.close();

    snprintf(g_logPath, sizeof(g_logPath), "/flow_%04d.csv", maxIdx + 1);
    if (LittleFS.exists(g_logPath)) {
        g_logPath[0] = '\0';
        return;
    }
    g_logFile = LittleFS.open(g_logPath, FILE_WRITE);
    g_logLines = 0;
    g_logBytes = 0;
    if (g_logFile) {
        const char* header =
            "t_ms,armed,mode,fx_rads,fy_rads,qual,feat,inl,sent,roll_d,pitch_d,yaw_d,"
            "rot_rads,vis_yaw_d,uwb_fix,uwb_x_cm,uwb_y_cm,uwb_z_cm,uwb_rms,rA,rB,rC,rD,"
            "pressure_hpa,pressure_fc_boot_ms,pressure_rx_age_ms,pressure_fresh,uwb_session_id,uwb_used_mask\n";
        size_t w = g_logFile.print(header);
        g_logFile.flush();
        if (w != strlen(header)) {
            g_logFile.close();
            g_logPath[0] = '\0';
            return;
        }
        g_logBytes += static_cast<uint32_t>(w);
    }
}

static void flushLogBuffer() {
    if (!g_fsOk || !g_logFile || !g_logMem || g_logLen == 0) return;
    if (g_fsTotalCached > 0 && (g_fsUsedCached + g_logLen) * 100 / g_fsTotalCached >= 88) {
        pruneOldestLogsIfNeeded();
    }
    size_t off = 0;
    size_t written = 0;
    while (off < g_logLen) {
        size_t chunk = g_logLen - off;
        if (chunk > 4096) chunk = 4096;
        size_t w = g_logFile.write(g_logMem + off, chunk);
        written += w;
        if (w == 0) break;
        off += w;
    }
    g_logFile.flush();
    g_logBytes += static_cast<uint32_t>(written);
    g_logLen = 0;
    g_fsUsedCached = LittleFS.usedBytes();
}

// ============================================================================
// H7 UART MAVLink RX/TX
// ============================================================================

static void tickH7Uart(uint32_t now) {
    mavlink_message_t m;
    mavlink_status_t status;
    for (unsigned i = 0; i < 384 && g_h7Wire.available(); ++i) {
        if (!mavlink_parse_char(MAVLINK_COMM_0, g_h7Wire.read(), &m, &status)) continue;
        if (m.compid != MAV_COMP_AUTOPILOT) continue;

        if (m.msgid == MAVLINK_MSG_ID_HEARTBEAT && mavlink_msg_heartbeat_get_autopilot(&m) == 3) {
            g_fcSysId = m.sysid;
            g_pressure.heartbeat(m.sysid, now);
            g_lastHbMs = now;
            ++g_hbCount;
            g_fcArmed = (mavlink_msg_heartbeat_get_base_mode(&m) & 0x80) != 0;
            g_fcCustomMode = mavlink_msg_heartbeat_get_custom_mode(&m);
        } else if (g_fcSysId && m.sysid == g_fcSysId &&
                   m.msgid == MAVLINK_MSG_ID_ATTITUDE_QUATERNION) {
            mavlink_attitude_quaternion_t q;
            mavlink_msg_attitude_quaternion_decode(&m, &q);
            float quat[4] = {q.q1, q.q2, q.q3, q.q4};
            float norm = q.q1 * q.q1 + q.q2 * q.q2 + q.q3 * q.q3 + q.q4 * q.q4;
            if (norm > 0.99f && norm < 1.01f) {
                g_pressure.attitudeClock(m.sysid, q.time_boot_ms, now);
                float r, p, y;
                mavlink_quaternion_to_euler(quat, &r, &p, &y);
                g_rollRad = r;
                g_pitchRad = p;
                g_yawRad = y;
                g_rollDeg = r * RAD_TO_DEG;
                g_pitchDeg = p * RAD_TO_DEG;
                g_yawDeg = y * RAD_TO_DEG;
                g_lastAttMs = now;
            }
        } else if (m.msgid == MAVLINK_MSG_ID_SCALED_PRESSURE) {
            mavlink_scaled_pressure_t pressure;
            mavlink_msg_scaled_pressure_decode(&m, &pressure);
            g_pressure.pressure(m.sysid, m.compid, pressure.time_boot_ms, pressure.press_abs, now);
        } else if (g_fcSysId && m.sysid == g_fcSysId &&
                   m.msgid == MAVLINK_MSG_ID_RC_CHANNELS) {
            mavlink_rc_channels_t rc;
            mavlink_msg_rc_channels_decode(&m, &rc);
            g_rcCh7Us = rc.chan7_raw;
            g_rcCh8Us = rc.chan8_raw;
            g_lastRcMs = now;
        }
    }

    if (g_fcSysId && (now - g_lastHbMs <= 3000) && (now - g_lastReqMs >= 500)) {
        g_lastReqMs = now;
        mavlink_msg_heartbeat_pack(g_fcSysId, MAV_COMP_COMPANION, &m, 18, 8, 0, 0, 3);
        sendMav(m);
        mavlink_msg_command_long_pack(g_fcSysId, MAV_COMP_COMPANION, &m,
                                      g_fcSysId, MAV_COMP_AUTOPILOT, 512, 0,
                                      31, 0, 0, 0, 0, 0, 0);
        sendMav(m);
        if (now - g_lastRcReqMs >= 3000 || (g_lastRcMs == 0 && now - g_lastRcReqMs >= 1000)) {
            g_lastRcReqMs = now;
            // Stream RC_CHANNELS (msg 65) at 10 Hz (100000 us); keeps CH5/CH7 untouched
            mavlink_msg_command_long_pack(g_fcSysId, MAV_COMP_COMPANION, &m,
                                          g_fcSysId, MAV_COMP_AUTOPILOT, 511, 0,
                                          65.0f, 100000.0f, 0, 0, 0, 0, 0);
            sendMav(m);
        }
    }
    if (g_pressure.requestDue(now)) {
        mavlink_msg_command_long_pack(g_fcSysId, MAV_COMP_COMPANION, &m,
                                      g_fcSysId, MAV_COMP_AUTOPILOT, 512, 0,
                                      MAVLINK_MSG_ID_SCALED_PRESSURE, 0, 0, 0, 0, 0, 0);
        sendMav(m);
    }
}

// ============================================================================
// Follower Distributed Swarm Execution (Nodes 6..8, GUIDED Mode)
// ============================================================================

static void tickSwarmFollower(uint32_t now) {
    if (uwb_drv::NODE < 6 || uwb_drv::NODE > 8) return;
    if (now - g_lastGuidedTxMs < 100U) return;

    const bool fixFresh = g_uwbFix.valid && (now - g_uwbLastValidMs <= 450U);
    const int slotIdx = static_cast<int>(uwb_drv::NODE) - 6; // 0..2
    const bool safetyFresh = g_hasSafety && (now - g_safetyRxMs <= 550U);
    const bool planFresh = g_hasPlan && (now - g_planRxMs <= 550U);

    uint8_t cmd = static_cast<uint8_t>(uwb_proto::SwarmCmd::Off);
    uint8_t guard = static_cast<uint8_t>(uwb_proto::GuardState::Track);
    float tgtX = g_uwbFix.filt_x_cm;
    float tgtY = g_uwbFix.filt_y_cm;
    float tgtZ = g_uwbFix.filt_z_cm;
    float tgtVx = 0.0f;
    float tgtVy = 0.0f;

    if (safetyFresh) {
        const auto& fs = g_safetyRx.slots[slotIdx];
        cmd = g_safetyRx.swarm_cmd;
        guard = fs.guard_state;
        if (cmd == static_cast<uint8_t>(uwb_proto::SwarmCmd::Follow)) {
            tgtX = fs.safe_x_cm;
            tgtY = fs.safe_y_cm;
            tgtZ = fs.safe_z_cm;
            tgtVx = fs.safe_vx_cms;
            tgtVy = fs.safe_vy_cms;
        }
    } else if (planFresh) {
        const auto& sl = g_planRx.slots[slotIdx];
        cmd = g_planRx.swarm_cmd;
        if (cmd == static_cast<uint8_t>(uwb_proto::SwarmCmd::Follow) && sl.valid) {
            tgtX = sl.x_cm;
            tgtY = sl.y_cm;
            tgtZ = sl.z_cm;
            tgtVx = sl.vx_cms;
            tgtVy = sl.vy_cms;
        }
    } else if (g_fcArmed && g_fcCustomMode == 4U && (g_hasSafety || g_hasPlan)) {
        // Stale link protection during GUIDED flight -> brake at current position
        cmd = static_cast<uint8_t>(uwb_proto::SwarmCmd::Hold);
        guard = static_cast<uint8_t>(uwb_proto::GuardState::StaleHold);
    }

    // Local direct-UWB hard safety reflex even if ground ESP-NOW lags
    for (int p = 0; p < 4; ++p) {
        if ((5 + p) == uwb_drv::NODE) continue;
        const bool pRangeFresh = std::isfinite(g_uwbSnap.peer_ranges_cm[p]) &&
                                 g_uwbSnap.peer_ranges_ms[p] != 0 &&
                                 (now - g_uwbSnap.peer_ranges_ms[p] <= 450U);
        if (!pRangeFresh || g_uwbSnap.peer_ranges_cm[p] >= 150.0f) continue;

        guard = static_cast<uint8_t>(uwb_proto::GuardState::HardRepel);
        const bool peerPosFresh = g_peers[p].valid && g_peers[p].fix && (now - g_peers[p].last_ms <= 550U);
        if (fixFresh && peerPosFresh) {
            const float dx = g_uwbFix.filt_x_cm - g_peers[p].x_cm;
            const float dy = g_uwbFix.filt_y_cm - g_peers[p].y_cm;
            const float d = std::hypotf(dx, dy);
            const float ux = (d >= 5.0f) ? (dx / d) : 1.0f;
            const float uy = (d >= 5.0f) ? (dy / d) : 0.0f;
            tgtX = g_peers[p].x_cm + 165.0f * ux;
            tgtY = g_peers[p].y_cm + 165.0f * uy;
            const float rep = std::fmin(55.0f, 1.1f * (150.0f - g_uwbSnap.peer_ranges_cm[p]));
            tgtVx = rep * ux;
            tgtVy = rep * uy;
        } else {
            tgtX = g_uwbFix.filt_x_cm;
            tgtY = g_uwbFix.filt_y_cm;
            tgtVx = 0.0f;
            tgtVy = 0.0f;
        }
    }

    g_swarmActiveCmd = cmd;
    g_swarmGuardState = guard;

    const bool fcAlive = (g_fcSysId != 0) && (now - g_lastHbMs <= 2500U);
    if (!g_swarmEnable || !fcAlive || !g_fcArmed || g_fcCustomMode != 4U ||
        !g_geo.locked || !fixFresh ||
        cmd == static_cast<uint8_t>(uwb_proto::SwarmCmd::Off)) {
        return;
    }

    if (cmd == static_cast<uint8_t>(uwb_proto::SwarmCmd::Hold) ||
        cmd == static_cast<uint8_t>(uwb_proto::SwarmCmd::EstopHold)) {
        if (guard != static_cast<uint8_t>(uwb_proto::GuardState::HardRepel)) {
            tgtX = g_uwbFix.filt_x_cm;
            tgtY = g_uwbFix.filt_y_cm;
            tgtVx = 0.0f;
            tgtVy = 0.0f;
        }
        tgtZ = g_uwbFix.filt_z_cm;
    }

    float nM = 0.0f, eM = 0.0f, dM = 0.0f;
    float vnMs = 0.0f, veMs = 0.0f, vdMs = 0.0f;
    uwb_pos::localToNed(tgtX, tgtY, tgtZ, g_fieldYawDeg, nM, eM, dM);
    uwb_pos::localToNed(tgtVx, tgtVy, 0.0f, g_fieldYawDeg, vnMs, veMs, vdMs);

    mavlink_message_t spMsg;
    constexpr uint16_t kPosVelMask = 0x0DC0U; // use pos + vel; ignore accel, yaw, yaw_rate
    mavlink_msg_set_position_target_local_ned_pack(
        g_fcSysId, MAV_COMP_COMPANION, &spMsg,
        now, g_fcSysId, MAV_COMP_AUTOPILOT,
        1 /* MAV_FRAME_LOCAL_NED */, kPosVelMask,
        nM, eM, dM, vnMs, veMs, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f
    );
    if (sendMav(spMsg)) {
        ++g_guidedTxCount;
        g_lastGuidedTxMs = now;
    }
}

// ============================================================================
// LED Indicator & USB Command Interface
// ============================================================================

static void tickLed(uint32_t now) {
    CamStats st{};
    if (g_statsQueue) xQueuePeek(g_statsQueue, &st, 0);
    const bool camOk = strcmp(st.state, "running") == 0;
    const bool fixFresh = g_uwbFix.valid && (now - g_uwbLastValidMs <= 450U);

    bool ledOn = false;
    if (!camOk || !g_uwbSnap.chip_ready) {
        // Fast blink: hardware missing or init error
        ledOn = ((now / 150U) % 2U) == 0;
    } else if (fixFresh) {
        // Solid ON: camera + UWB + active 2D/3D fix locked
        ledOn = true;
    } else {
        // Double-blink every 1.6s: camera + ESP-NOW + UWB hardware healthy (flow ready)
        const uint32_t phase = now % 1600U;
        ledOn = (phase < 120U) || (phase >= 260U && phase < 380U);
    }
    digitalWrite(LED_BUILTIN, ledOn ? LOW : HIGH); // XIAO GPIO21 LED is active-low
}

static void printGeoJson() {
    char buf[520];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"geo\",\"locked\":%s,\"src\":\"%s\",\"session\":%lu,\"cnt\":%u,"
             "\"mask\":%u,\"pos_en\":%s,\"yaw_d\":%.1f,\"z_hint_cm\":%.1f,\"ant_delay\":%u,"
             "\"A\":[%.1f,%.1f,%.2f],\"B\":[%.1f,%.1f,%.2f],"
             "\"C\":[%.1f,%.1f,%.2f],\"D\":[%.1f,%.1f,%.2f],"
             "\"closure_cm\":%.2f,\"rms_cm\":%.2f}",
             g_geo.locked ? "true" : "false", g_geoSrc,
             static_cast<unsigned long>(g_geo.session_id),
             static_cast<unsigned>(g_geo.anchor_count),
             static_cast<unsigned>(g_geo.valid_mask),
             g_uwbPosEnable ? "true" : "false",
             g_fieldYawDeg, g_zHintCm, static_cast<unsigned>(g_antDelay),
             g_geo.x_cm[0], g_geo.y_cm[0], g_geo.z_cm[0],
             g_geo.x_cm[1], g_geo.y_cm[1], g_geo.z_cm[1],
             g_geo.x_cm[2], g_geo.y_cm[2], g_geo.z_cm[2],
             g_geo.x_cm[3], g_geo.y_cm[3], g_geo.z_cm[3],
             g_geo.closure_err_cm, g_geo.rms_err_cm);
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

static float diagnosticAnchorRange(unsigned anchor, uint32_t now, uint32_t rowSession) {
    return g_fieldSession.diagnosticRange(g_uwbSnap.ranges_cm[anchor], g_uwbSnap.range_ms[anchor],
                                          now, rowSession);
}

static void printStatusJson() {
    const uint32_t now = millis();
    CamStats st;
    if (g_statsQueue) xQueuePeek(g_statsQueue, &st, 0);

    const uint32_t fieldSession = g_geo.locked && g_fieldSession.current(now) ? g_geo.session_id : 0;
    const bool fixFresh = fieldSession && g_uwbFix.valid && (now - g_uwbLastValidMs <= 450U);
    char rStr[4][12];
    for (int i = 0; i < 4; ++i) {
        const float range = diagnosticAnchorRange(i, now, fieldSession);
        if (std::isfinite(range)) {
            snprintf(rStr[i], sizeof(rStr[i]), "%.1f", range);
        } else {
            snprintf(rStr[i], sizeof(rStr[i]), "null");
        }
    }
    char peerStr[12];
    if (std::isfinite(g_uwbSnap.peer_range_cm) && g_uwbSnap.peer_range_ms != 0 &&
        (now - g_uwbSnap.peer_range_ms <= 450U)) {
        snprintf(peerStr, sizeof(peerStr), "%.1f", g_uwbSnap.peer_range_cm);
    } else {
        snprintf(peerStr, sizeof(peerStr), "null");
    }

    char pressureHpa[20], pressureBoot[16], pressureAge[16];
    g_pressure.format(now, "null", pressureHpa, pressureBoot, pressureAge);
    const auto visSt = static_cast<VisualYawState>(g_visYawState);
    const char* visReason = VisualYawEstimator::healthReason(g_visHealthFlags, visSt);
    char buf[1600];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"flow_logger\",\"node\":%u,\"mac\":\"%s\","
             "\"cam\":\"%s\",\"cam_err\":%d,\"pid\":%d,\"frames\":%lu,\"valid\":%lu,"
             "\"sent\":%lu,\"qual\":%u,\"feat\":%u,\"inl\":%u,\"fc_sys\":%u,\"armed\":%s,\"mode\":%lu,"
             "\"log\":\"%s\",\"lines\":%lu,\"bytes\":%lu,\"fs_used\":%lu,\"fs_total\":%lu,"
             "\"psram\":%s,\"buf_bytes\":%lu,\"dropped\":%lu,"
             "\"vis_sent\":%lu,\"yaw_good\":%lu,\"kf_hops\":%lu,\"fc_yaw_d\":%.1f,\"vis_yaw_d\":%.1f,"
             "\"vis_valid\":%s,\"vis_sigma_d\":%.2f,\"vis_hz\":%.1f,\"vis_lat_ms\":%.1f,\"vis_reason\":\"%s\","
             "\"espnow\":%s,\"esp_ch\":%u,\"esp_tx\":%lu,\"esp_rx\":%lu,"
             "\"uwb_ok\":%s,\"uwb_id\":\"0x%08lX\",\"uwb_lde\":%s,\"uwb_stage\":\"%s\","
             "\"ant_delay\":%u,\"uwb_sweeps\":%lu,\"uwb_rx_resp\":%lu,\"uwb_mask\":%u,"
             "\"r_cm\":[%s,%s,%s,%s],\"peer_cm\":%s,"
             "\"geo_locked\":%s,\"geo_src\":\"%s\",\"geo_cnt\":%u,"
             "\"uwb_pos_en\":%s,\"uwb_fix\":%s,"
             "\"uwb_xyz\":[%.1f,%.1f,%.1f],\"uwb_rms\":%.2f,\"uwb_hdop\":%.2f,\"uwb_jumps\":%lu,"
             "\"peer_node\":%u,\"rc_ch8\":%u,\"swarm_en\":%s,\"swarm_cmd\":%u,\"guard\":%u,\"guided_tx\":%lu,"
             "\"pressure_hpa\":%s,\"pressure_fc_boot_ms\":%s,\"pressure_rx_age_ms\":%s,\"pressure_fresh\":%s,"
             "\"uwb_session_id\":%lu,\"uwb_used_mask\":%u}",
             static_cast<unsigned>(uwb_drv::NODE), g_macStr,
             st.state, st.error, st.pid, static_cast<unsigned long>(st.frames),
             static_cast<unsigned long>(st.valid),
             static_cast<unsigned long>(g_flowSent), static_cast<unsigned>(st.quality),
             static_cast<unsigned>(st.features), static_cast<unsigned>(st.inliers),
             static_cast<unsigned>(g_fcSysId), g_fcArmed ? "true" : "false",
             static_cast<unsigned long>(g_fcCustomMode),
             g_logPath, static_cast<unsigned long>(g_logLines),
             static_cast<unsigned long>(g_logBytes),
             static_cast<unsigned long>(g_fsUsedCached),
             static_cast<unsigned long>(g_fsTotalCached),
             g_logPsram ? "true" : "false", static_cast<unsigned long>(g_logLen),
             static_cast<unsigned long>(g_droppedLines),
             static_cast<unsigned long>(g_visYawSent),
             static_cast<unsigned long>(g_yawGoodFrames),
             static_cast<unsigned long>(g_kfHops),
             g_yawDeg, g_visYawRad * RAD_TO_DEG,
             g_visYawValid ? "true" : "false",
             g_visYawSigmaRad * RAD_TO_DEG,
             g_visTxHz, g_visLatMs, visReason,
             g_espNowOk ? "true" : "false",
             static_cast<unsigned>(uwb_proto::kWifiChannel),
             static_cast<unsigned long>(g_espTxOk),
             static_cast<unsigned long>(g_espRxOk),
             g_uwbSnap.chip_ready ? "true" : "false",
             static_cast<unsigned long>(g_uwbSnap.device_id),
             g_uwbSnap.lde_verified ? "true" : "false",
             g_uwbSnap.radio_stage ? g_uwbSnap.radio_stage : "init",
             static_cast<unsigned>(g_uwbSnap.antenna_delay),
             static_cast<unsigned long>(g_uwbSnap.sweeps),
             static_cast<unsigned long>(g_uwbSnap.rx_responds),
             static_cast<unsigned>(g_uwbSnap.valid_mask),
             rStr[0], rStr[1], rStr[2], rStr[3], peerStr,
             g_geo.locked ? "true" : "false", g_geoSrc,
             static_cast<unsigned>(g_geo.anchor_count),
             g_uwbPosEnable ? "true" : "false",
             fixFresh ? "true" : "false",
             g_uwbFix.filt_x_cm, g_uwbFix.filt_y_cm, g_uwbFix.filt_z_cm,
             g_uwbFix.rms_cm, g_uwbFix.hdop,
             static_cast<unsigned long>(g_uwbFix.jump_rejects),
             (g_peerLastMs != 0 && now - g_peerLastMs <= 2000U)
                 ? static_cast<unsigned>(g_peerNode) : 0U,
             static_cast<unsigned>(g_rcCh8Us),
             g_swarmEnable ? "true" : "false",
             static_cast<unsigned>(g_swarmActiveCmd),
             static_cast<unsigned>(g_swarmGuardState),
             static_cast<unsigned long>(g_guidedTxCount), pressureHpa, pressureBoot, pressureAge,
             g_pressure.fresh(now) ? "true" : "false",
             static_cast<unsigned long>(fieldSession),
             fixFresh ? static_cast<unsigned>(g_uwbFix.used_mask) : 0U);
    usbPrintln(buf);
}

static const char* bench3dStatus(pure_uwb::Status s) {
    using S = pure_uwb::Status;
    switch (s) {
        case S::InvalidMap: return "invalid_map";
        case S::TooFewRanges: return "too_few_ranges";
        case S::WeakGeometry: return "weak_geometry";
        case S::NoIntersection: return "no_intersection";
        case S::BelowFloor: return "below_floor_only";
        case S::NoConvergedFit: return "no_converged_fit";
        case S::ResidualTooHigh: return "residual_too_high";
        case S::OneCandidate: return "one_candidate";
        case S::MultipleCandidates: return "multiple_candidates";
    }
    return "unknown";
}

static void bench3dUnavailable(const char* reason) {
    char message[160];
    snprintf(message, sizeof(message), "{\"type\":\"uwb_3d_status\",\"node\":%u,\"status\":\"%s\",\"candidates\":[]}",
             static_cast<unsigned>(uwb_drv::NODE), reason);
    usbPrintln(message);
}

// USB-requested, disarmed bench observation. No writes to flight/position state.
static void printBench3d() {
    const uint32_t now = millis();
    if (!g_fcSysId || now - g_lastHbMs > 2500U || g_fcArmed) {
        bench3dUnavailable("fresh_disarmed_heartbeat_required");
        return;
    }
    if (!g_geo.locked || !g_geo.session_id || g_geo.valid_mask != 15 ||
        g_geo.anchor_count != 4 || !g_fieldSession.current(now)) {
        bench3dUnavailable("verified_current_field_required");
        return;
    }
    static bool previouslyRun = false;
    static uint32_t previousStart = 0;
    if (previouslyRun && now - previousStart < 1000U) {
        bench3dUnavailable("busy_retry_after_one_second");
        return;
    }
    uwb_drv::UwbSnapshot snap{};
    if (!uwb_drv::getSnapshot(snap) || !snap.chip_ready) {
        bench3dUnavailable("no_uwb_snapshot");
        return;
    }
    pure_uwb::Map map{};
    map.verified = true;
    map.session = g_geo.session_id;
    pure_uwb::Range ranges[4]{};
    char age[4][16], slant[4][20], rssi[4][16], firstPath[4][16];
    for (unsigned i = 0; i < 4; ++i) {
        strcpy(rssi[i], "null");
        strcpy(firstPath[i], "null");
        map.anchor[i] = {g_geo.x_cm[i], g_geo.y_cm[i], g_geo.z_cm[i]};
        if (g_fieldSession.rangeFromMap(snap.range_ms[i], now) &&
            std::isfinite(snap.ranges_cm[i]) && snap.ranges_cm[i] > 0) {
            ranges[i] = {map.session, snap.range_ms[i], snap.ranges_cm[i]};
            snprintf(age[i], sizeof(age[i]), "%lu", static_cast<unsigned long>(now - snap.range_ms[i]));
            snprintf(slant[i], sizeof(slant[i]), "%.8g", static_cast<double>(snap.ranges_cm[i]));
            if (snap.rssi_x10[i] != uwb_drv::NO_POWER_I16)
                snprintf(rssi[i], sizeof(rssi[i]), "%.1f", snap.rssi_x10[i] * .1);
            if (snap.fp_x10[i] != uwb_drv::NO_POWER_I16)
                snprintf(firstPath[i], sizeof(firstPath[i]), "%.1f", snap.fp_x10[i] * .1);
        } else {
            strcpy(age[i], "null");
            strcpy(slant[i], "null");
        }
    }
    previouslyRun = true;
    previousStart = now;
    const auto result = pure_uwb::observe(map, ranges, now, uwb_pos::GroundFieldSession::rangeMaxAgeMs);
    const uint32_t finished = millis();
    if (finished - g_lastHbMs > 2500U || !g_fieldSession.current(finished)) {
        bench3dUnavailable("heartbeat_or_field_expired");
        return;
    }
    // A snapshot is timestamped at capture. Keep old serial observations out of
    // the live result if fitting outlasted any selected range's freshness window.
    for (unsigned i = 0; i < 4; ++i) {
        if ((result.mask & (1u << i)) && !g_fieldSession.rangeFromMap(ranges[i].stamp_ms, finished)) {
            bench3dUnavailable("ranges_expired_during_fit");
            return;
        }
    }
    // One bounded JSON line, emitted only for this diagnostic command.
    static char out[2304];
    size_t used = 0;
    auto append = [&](const char* fmt, ...) {
        if (used >= sizeof(out)) return;
        va_list args;
        va_start(args, fmt);
        const int n = vsnprintf(out + used, sizeof(out) - used, fmt, args);
        va_end(args);
        if (n < 0 || static_cast<size_t>(n) >= sizeof(out) - used) used = sizeof(out);
        else used += static_cast<size_t>(n);
    };
    append("{\"type\":\"uwb_3d_status\",\"node\":%u,\"status\":\"%s\",\"session\":%lu,\"capture_ms\":%lu,"
           "\"compute_ms\":%lu,\"mask\":%u,\"range_age_ms\":[%s,%s,%s,%s],\"r_cm\":[%s,%s,%s,%s],"
           "\"rssi_dbm\":[%s,%s,%s,%s],\"first_path_dbm\":[%s,%s,%s,%s],"
           "\"accuracy_validated\":false,\"rms_limit_cm\":null,\"ambiguous\":%s,\"below_floor_z_cm\":[",
           static_cast<unsigned>(uwb_drv::NODE), bench3dStatus(result.status),
           static_cast<unsigned long>(map.session), static_cast<unsigned long>(now),
           static_cast<unsigned long>(finished - now), static_cast<unsigned>(result.mask), age[0], age[1], age[2], age[3],
           slant[0], slant[1], slant[2], slant[3], rssi[0], rssi[1], rssi[2], rssi[3],
           firstPath[0], firstPath[1], firstPath[2], firstPath[3], result.count > 1 ? "true" : "false");
    for (unsigned i = 0; i < result.below_floor; ++i) append("%s%.9g", i ? "," : "", result.below_floor_z_cm[i]);
    append("],\"candidates\":[");
    for (unsigned i = 0; i < result.count; ++i) {
        const auto& c = result.candidates[i];
        char gain[20] = "null";
        if (std::isfinite(c.vertical_noise_gain)) snprintf(gain, sizeof(gain), "%.8g", c.vertical_noise_gain);
        append("%s{\"xyz_cm\":[%.9g,%.9g,%.9g],\"rms_cm\":%.8g,\"vertical_noise_gain\":%s,"
               "\"weak_z\":%s,\"on_floor\":%s}", i ? "," : "", c.point.x, c.point.y, c.point.z,
               c.rms_cm, gain, c.weak_vertical_geometry ? "true" : "false", c.floor_boundary ? "true" : "false");
    }
    append("]}");
    if (used >= sizeof(out)) bench3dUnavailable("result_too_large");
    else usbPrintln(out);
}

static void handleUsbCommands() {
    static char cmd[96];
    static size_t len = 0;
    while (Serial.available()) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;
        if (c == '\n') {
            cmd[len] = '\0';
            len = 0;
            float fval = 0.0f;
            unsigned uval = 0;
            char extra = 0;

            if (strcmp(cmd, "STATUS") == 0 || strcmp(cmd, "PING") == 0) {
                printStatusJson();
                g_lastUsbHbMs = millis();
            } else if (strcmp(cmd, "VIS_YAW") == 0) {
                printVisYawJson();
            } else if (strcmp(cmd, "VIS_RESET") == 0) {
                if (g_fcArmed) {
                    usbPrintln("{\"type\":\"vis_reset\",\"ok\":false,\"reason\":\"armed\"}");
                } else {
                    g_visResetReq = true;
                    usbPrintln("{\"type\":\"vis_reset\",\"ok\":true}");
                }
            } else if (sscanf(cmd, "VIS_STREAM %u %c", &uval, &extra) == 1 && uval <= 1) {
                g_visStreamEnable = (uval != 0);
                g_lastVisStreamMs = millis();
                printVisYawJson();
            } else if (strcmp(cmd, "GEO") == 0) {
                printGeoJson();
            } else if (strcmp(cmd, "UWB_3D_STATUS") == 0) {
                printBench3d();
            } else if (strcmp(cmd, "RESURVEY") == 0) {
                uwb_proto::CmdResurveyPkt pkt{};
                uwb_proto::initHeader(pkt.hdr, uwb_proto::MsgType::CmdResurvey, uwb_drv::NODE);
                pkt.session_id = g_geo.session_id + 1;
                const bool ok = sendEspNow(pkt);
                if (ok) uwb_drv::pauseSweeps(1500);
                Serial.printf("{\"type\":\"resurvey_sent\",\"ok\":%s,\"session\":%lu}\n",
                              ok ? "true" : "false", static_cast<unsigned long>(pkt.session_id));
            } else if (strcmp(cmd, "CLEAR_GEO") == 0) {
                g_fieldSession.forgetLock();
                invalidateGroundMap();
                clearGeoNvs();
                printGeoJson();
            } else if (sscanf(cmd, "SET_YAW %f %c", &fval, &extra) == 1 &&
                       std::isfinite(fval) && fval >= 0.0f && fval < 360.0f) {
                g_fieldYawDeg = fval;
                saveCfgToNvs();
                printGeoJson();
            } else if (sscanf(cmd, "SET_ZHINT %f %c", &fval, &extra) == 1 &&
                       std::isfinite(fval) && fval >= 0.0f && fval <= 600.0f) {
                g_zHintCm = fval;
                saveCfgToNvs();
                printGeoJson();
            } else if (sscanf(cmd, "SET_DELAY %u %c", &uval, &extra) == 1 &&
                       uval >= 10000 && uval <= 22000) {
                g_antDelay = static_cast<uint16_t>(uval);
                uwb_drv::requestAntennaDelay(g_antDelay);
                saveCfgToNvs();
                printGeoJson();
            } else if (sscanf(cmd, "UWB_POS %u %c", &uval, &extra) == 1 && uval <= 1) {
                g_uwbPosEnable = (uval != 0);
                saveCfgToNvs();
                printStatusJson();
            } else if (sscanf(cmd, "SWARM_EN %u %c", &uval, &extra) == 1 && uval <= 1) {
                g_swarmEnable = (uval != 0);
                printStatusJson();
            } else if (strcmp(cmd, "SWARM_STATUS") == 0) {
                char sbuf[256];
                snprintf(sbuf, sizeof(sbuf),
                         "{\"type\":\"swarm_air\",\"node\":%u,\"en\":%s,\"cmd\":%u,"
                         "\"guard\":%u,\"rc_ch7\":%u,\"rc_ch8\":%u,\"guided_tx\":%lu,"
                         "\"safety_age_ms\":%ld,\"plan_age_ms\":%ld}",
                         static_cast<unsigned>(uwb_drv::NODE),
                         g_swarmEnable ? "true" : "false",
                         static_cast<unsigned>(g_swarmActiveCmd),
                         static_cast<unsigned>(g_swarmGuardState),
                         static_cast<unsigned>(g_rcCh7Us),
                         static_cast<unsigned>(g_rcCh8Us),
                         static_cast<unsigned long>(g_guidedTxCount),
                         g_hasSafety ? static_cast<long>(millis() - g_safetyRxMs) : -1L,
                         g_hasPlan ? static_cast<long>(millis() - g_planRxMs) : -1L);
                usbPrintln(sbuf);
            } else if (sscanf(cmd, "UWB_RANGE %u %c", &uval, &extra) == 1 &&
                       uval >= 1 && uval <= uwb_drv::MAX_NODE_ID && uval != uwb_drv::NODE) {
                uwb_drv::requestSingleRange(static_cast<uint8_t>(uval));
            } else if (strcmp(cmd, "LOGS") == 0) {
                flushLogBuffer();
                Serial.println("---LOGS_BEGIN---");
                if (g_fsOk) {
                    File root = LittleFS.open("/");
                    File entry = root ? root.openNextFile() : File();
                    while (entry) {
                        String n = String(entry.name());
                        if (!n.startsWith("/")) n = "/" + n;
                        if (n.startsWith("/flow_")) {
                            Serial.printf("%s,%lu\n", n.c_str(), static_cast<unsigned long>(entry.size()));
                        }
                        entry = root.openNextFile();
                    }
                    if (root) root.close();
                }
                Serial.println("---LOGS_END---");
            } else if (strncmp(cmd, "DUMP ", 5) == 0) {
                flushLogBuffer();
                String target = String(cmd + 5);
                target.trim();
                if (!target.startsWith("/")) target = "/" + target;
                bool reopenedCurrent = g_logFile && (target == String(g_logPath));
                if (reopenedCurrent && g_logFile) g_logFile.close();

                Serial.printf("---DUMP_BEGIN %s---\n", target.c_str());
                if (g_fsOk && LittleFS.exists(target)) {
                    File f = LittleFS.open(target, FILE_READ);
                    uint8_t chunk[256];
                    while (f && f.available()) {
                        size_t r = f.read(chunk, sizeof(chunk));
                        uint32_t w0 = millis();
                        while (Serial.availableForWrite() < static_cast<int>(r) && millis() - w0 < 250) {
                            delay(1);
                        }
                        Serial.write(chunk, r);
                    }
                    if (f) f.close();
                }
                Serial.printf("\n---DUMP_END %s---\n", target.c_str());

                if (reopenedCurrent && g_fsOk) {
                    g_logFile = LittleFS.open(g_logPath, FILE_APPEND);
                }
            } else if (strcmp(cmd, "CLEAR") == 0) {
                if (g_logFile) g_logFile.close();
                g_logLen = 0;
                g_droppedLines = 0;
                if (g_fsOk) {
                    File root = LittleFS.open("/");
                    File entry = root ? root.openNextFile() : File();
                    while (entry) {
                        String n = String(entry.name());
                        if (!n.startsWith("/")) n = "/" + n;
                        entry = root.openNextFile();
                        if (n.startsWith("/flow_")) LittleFS.remove(n);
                    }
                    if (root) root.close();
                    openNextLogFile();
                    g_fsUsedCached = LittleFS.usedBytes();
                }
                Serial.println("{\"type\":\"clear\",\"ok\":true}");
            } else {
                Serial.printf("{\"type\":\"command_error\",\"cmd\":\"%s\"}\n", cmd);
            }
        } else if (len + 1 < sizeof(cmd)) {
            cmd[len++] = c;
        }
    }
}

} // namespace

void setup() {
    esp_log_level_set("*", ESP_LOG_NONE);
    Serial.setTxBufferSize(8192);
    Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
    Serial.setTxTimeoutMs(5);
#endif
    delay(400);
    printf("\n");

    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, HIGH);

    loadNvsConfig();

    g_logMem = static_cast<uint8_t*>(ps_malloc(PSRAM_LOG_CAP));
    if (g_logMem) {
        g_logCap = PSRAM_LOG_CAP;
        g_logPsram = true;
    } else {
        g_logMem = static_cast<uint8_t*>(malloc(HEAP_LOG_CAP));
        if (g_logMem) {
            g_logCap = HEAP_LOG_CAP;
        }
        g_logPsram = false;
    }

    g_fsOk = LittleFS.begin(true);
    if (g_fsOk) {
        openNextLogFile();
        g_fsTotalCached = LittleFS.totalBytes();
        g_fsUsedCached = LittleFS.usedBytes();
    }

    initEspNow();

    g_h7Wire.setRxBufferSize(4096);
    g_h7Wire.setTxBufferSize(1024);
    g_h7Wire.begin(115200, SERIAL_8N1, D6, D7); // H7 TX6 -> D6, H7 RX6 <- D7

    g_flowQueue = xQueueCreate(1, sizeof(FlowSample));
    g_statsQueue = xQueueCreate(1, sizeof(CamStats));

    // Core 0: OV3660 30 Hz camera + optical flow + Keyframe matcher
    xTaskCreatePinnedToCore(cameraTask, "E-camera", 8192, nullptr, 1, nullptr, 0);
    // Core 1: BU01 DW1000 UWB cooperative sweeping & responder
    uwb_drv::begin(g_antDelay);

    printStatusJson();
}

void loop() {
    uint32_t now = millis();
    tickH7Uart(now);
    tickEspNow(now);
    now = millis();
    tickUwbPosition(now);
    tickSwarmFollower(now);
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

        if (s.flow_valid) {
            g_lastFxRads = s.vx_rad;
            g_lastFyRads = s.vy_rad;
            g_lastFlowQual = s.quality;
        } else {
            g_lastFxRads = 0.0f;
            g_lastFyRads = 0.0f;
            g_lastFlowQual = 0;
        }

        bool sentOk = false;
        const bool fresh = (static_cast<uint64_t>(esp_timer_get_time()) - s.stamp_us) <= MAX_AGE_US;
        const bool fcAlive = (g_fcSysId != 0) && (now - g_lastHbMs <= 2500);
        if (s.flow_valid && fresh && fcAlive) {
            mavlink_message_t msg;
            mavlink_msg_optical_flow_pack(
                g_fcSysId, MAV_COMP_COMPANION, &msg,
                s.stamp_us, 0, 0, 0, NAN, NAN, s.quality, -1.0f, s.vx_rad, s.vy_rad
            );
            if (sendMav(msg)) {
                ++g_flowSent;
                sentOk = true;
            }
        }

        const bool uwbPosReady = g_uwbPosEnable && g_geo.locked &&
                                 g_uwbFix.valid && (now - g_uwbLastValidMs <= 450U);
        if (!uwbPosReady && g_wasUwbPosFresh) {
            g_uwbDropMs = now;
        } else if (uwbPosReady && !g_wasUwbPosFresh &&
                   (g_uwbDropMs == 0 || (now - g_uwbDropMs > 1500U))) {
            ++g_uwbResetCnt;
        }
        g_wasUwbPosFresh = uwbPosReady;

        // Strictly independent pure-visual yaw output (20..30 Hz when healthy).
        // Never feed EKF3 fused attitude back into VISION_POSITION_ESTIMATE.
        if (fcAlive && fresh && s.yaw_valid && (now - g_lastVisSendMs >= 25U)) {
            float cov[21] = {0};
            float tx = 0.0f, ty = 0.0f, tz = 0.0f;
            if (uwbPosReady) {
                const float rmsM = g_uwbFix.rms_cm * 0.01f;
                const float posVar = fmaxf(0.01f, fminf(0.25f, rmsM * rmsM + 0.01f));
                cov[0] = posVar;
                cov[6] = posVar;
                cov[11] = 0.25f;
                tx = g_nedN;
                ty = g_nedE;
                tz = g_nedD;
            } else {
                cov[0] = 10.0f;
                cov[6] = 10.0f;
                cov[11] = 10.0f;
            }
            const float yawVar = fmaxf(0.000625f, fminf(0.25f, s.yaw_sigma_rad * s.yaw_sigma_rad));
            cov[15] = yawVar;
            cov[18] = yawVar;
            cov[20] = yawVar;

            const uint8_t vpeResetCnt = static_cast<uint8_t>(s.yaw_reset_cnt + g_uwbResetCnt);
            mavlink_message_t vmsg;
            mavlink_msg_vision_position_estimate_pack(
                g_fcSysId, MAV_COMP_COMPANION, &vmsg,
                s.stamp_us, tx, ty, tz,
                0.0f, 0.0f, s.vis_yaw_rad, cov, vpeResetCnt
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

        const float dYawFlow = FLOW_YAW_SIGN * s.rot_rad;
        if (s.flow_valid && g_fsOk && g_logFile && g_logMem) {
            // A USB log transfer may have blocked since the main loop clock was read.
            const uint32_t logNow = millis();
            const uint32_t fieldSession = g_geo.locked && g_fieldSession.current(logNow) ? g_geo.session_id : 0;
            const bool fixFresh = fieldSession && g_uwbFix.valid && (logNow - g_uwbLastValidMs <= 450U);
            const float rotRate = s.dt_us ? (dYawFlow * 1000000.0f / static_cast<float>(s.dt_us)) : 0.0f;
            float rOut[4];
            for (int i = 0; i < 4; ++i) {
                const float range = diagnosticAnchorRange(i, logNow, fieldSession);
                rOut[i] = std::isfinite(range) ? range : -1.0f;
            }
            char pressureHpa[20], pressureBoot[16], pressureAge[16];
            g_pressure.format(logNow, "", pressureHpa, pressureBoot, pressureAge);
            char line[320];
            int n = snprintf(
                line, sizeof(line),
                "%lu,%u,%lu,%.4f,%.4f,%u,%u,%u,%u,%.1f,%.1f,%.1f,%.4f,%.1f,"
                "%u,%.1f,%.1f,%.1f,%.2f,%.1f,%.1f,%.1f,%.1f,%s,%s,%s,%u,%lu,%u\n",
                static_cast<unsigned long>(logNow), g_fcArmed ? 1U : 0U,
                static_cast<unsigned long>(g_fcCustomMode),
                s.vx_rad, s.vy_rad, static_cast<unsigned>(s.quality),
                static_cast<unsigned>(s.features), static_cast<unsigned>(s.inliers),
                sentOk ? 1U : 0U,
                g_rollDeg, g_pitchDeg, g_yawDeg,
                rotRate, g_visYawRad * RAD_TO_DEG,
                fixFresh ? 1U : 0U,
                fixFresh ? g_uwbFix.filt_x_cm : 0.0f,
                fixFresh ? g_uwbFix.filt_y_cm : 0.0f,
                fixFresh ? g_uwbFix.filt_z_cm : 0.0f,
                fixFresh ? g_uwbFix.rms_cm : 0.0f,
                rOut[0], rOut[1], rOut[2], rOut[3], pressureHpa, pressureBoot, pressureAge,
                g_pressure.fresh(logNow) ? 1U : 0U,
                static_cast<unsigned long>(fieldSession),
                // Solver-selected anchors, including any outlier exclusion. Bits 0..3 = A..D.
                fixFresh ? static_cast<unsigned>(g_uwbFix.used_mask) : 0U
            );
            if (n > 0 && static_cast<size_t>(n) < sizeof(line)) {
                if (g_logLen + static_cast<size_t>(n) <= g_logCap) {
                    memcpy(g_logMem + g_logLen, line, static_cast<size_t>(n));
                    g_logLen += static_cast<size_t>(n);
                    ++g_logLines;
                } else {
                    ++g_droppedLines;
                }
            }
        }
    }

    if (g_wasArmed && !g_fcArmed) {
        flushLogBuffer();
        g_lastFlushMs = now;
    }
    g_wasArmed = g_fcArmed;

    if (!g_fcArmed && g_logLen > 0 && (g_logLen >= 8192 || now - g_lastFlushMs >= 5000)) {
        g_lastFlushMs = now;
        flushLogBuffer();
    }

    if (g_lastVisSendMs != 0 && (now - g_lastVisSendMs >= 1000U)) {
        g_visTxHz = 0.0f;
        g_visTxWindowStartMs = now;
        g_visTxWindowCount = 0;
        g_visYawValid = false;
    }

    if (g_visStreamEnable && !g_fcArmed && now - g_lastVisStreamMs >= 100U) {
        g_lastVisStreamMs = now;
        printVisYawJson();
    }

    if (!g_fcArmed && now - g_lastUsbHbMs >= 2000) {
        g_lastUsbHbMs = now;
        printStatusJson();
    }

    delay(1);
}
