#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <driver/temp_sensor.h>
#include <esp_log.h>
#include <esp_now.h>
#include <esp_timer.h>
#include <esp_wifi.h>

#include "camera.h"
#include "camera_optical_flow.h"
#include "dual_swarm_protocol.h"
#include "h7_mavlink/h7_ground_dialect/mavlink.h"
#include "uwb_p2p_driver.h"
#include "visual_yaw_estimator.h"
#include "vrb_controller.h"

#ifndef FLOW_NO_LIDAR
#define FLOW_NO_LIDAR 0
#endif

#ifndef DUAL_SWARM_LEADER
#define DUAL_SWARM_LEADER ((UWB_NODE_ID) == 5 ? 1 : 0)
#endif

#if DUAL_SWARM_LEADER && (UWB_NODE_ID == 5) && !FLOW_NO_LIDAR
#include "a_flow_timing.h"
#endif
namespace {

constexpr uint8_t MAV_COMP_COMPANION = 197; // MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY
constexpr uint8_t MAV_COMP_AUTOPILOT = 1;

constexpr int CAM_W = 160;
constexpr int CAM_H = 120;
constexpr float FOCAL_PX = 90.96f;
constexpr float FOCAL_PX_OV2640 = 90.96f;
constexpr float FOCAL_PX_OV3660 = 104.0f;
static volatile float g_focalPx = FOCAL_PX_OV2640;
static volatile uint16_t g_camPid = 0U;
constexpr uint8_t MAV_FRAME_LOCAL_NED = 1U;
constexpr uint16_t VRB_LOCAL_VEL_ACC_MASK = 0x0407U; // ignore pos & yaw; enable vx/vy/vz + smooth afx/afy/afz + yaw_rate
constexpr float FLOW_YAW_SIGN = -1.0f;
constexpr uint64_t MAX_AGE_US = 200000;
constexpr uint32_t MAV_MSG_ID_RANGEFINDER = 173U;

// Calibrated defaults from COM17_00000011.BIN (overridable per-drone via NVS namespace "cam_cal")
constexpr float CAM_YAW_OFFSET_DEG = 4.0f;
constexpr float CAM_LEVER_X_M = 0.089f;
constexpr float CAM_LEVER_Y_M = -0.019f;
constexpr float NOMINAL_HOVER_H_M = 1.0f;

static bool g_focalCustom = false;
static float g_camYawOffsetDeg = CAM_YAW_OFFSET_DEG;
static float g_camLeverXM = CAM_LEVER_X_M;
static float g_camLeverYM = CAM_LEVER_Y_M;

// ArduCopter modes & MAVLink constants
constexpr uint32_t COPTER_MODE_GUIDED = 4U;
constexpr uint32_t COPTER_MODE_LOITER = 5U;
constexpr uint32_t COPTER_MODE_LAND = 9U;
constexpr uint32_t COPTER_MODE_FLOWHOLD = 22U;
constexpr uint16_t MAV_CMD_ARM_DISARM = 400U;
constexpr uint16_t MAV_CMD_NAV_TAKEOFF = 22U;
constexpr uint16_t MAV_CMD_DO_SET_MODE = 176U;
constexpr uint8_t MAV_MODE_CUSTOM_FLAG = 1U;
constexpr uint8_t MAV_FRAME_BODY_OFFSET_NED = 9U;
constexpr uint16_t BODY_VEL_YAWRATE_MASK = 0x05C7U; // ignore pos + accel + yaw; use vx, vy, vz, yaw_rate

// Indoor RC -> body velocity scaling bounds (safe indoor speeds)
constexpr float MAX_BODY_XY_MS = 0.60f;
constexpr float MAX_BODY_CLIMB_MS = 0.50f;
constexpr float MAX_BODY_DESCEND_MS = 0.40f;
constexpr float MAX_YAW_RATE_RADS = 0.80f;

constexpr uint8_t kBcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
#if DUAL_SWARM_LEADER
constexpr uint8_t kPeerMac[6] = {0x10, 0xB4, 0x1D, 0xE9, 0x11, 0x90}; // Follower B (COM22)
#else
constexpr uint8_t kPeerMac[6] = {0x10, 0xB4, 0x1D, 0xE9, 0x11, 0xB8}; // Leader A (COM10)
#endif

struct FlowSample {
#if DUAL_SWARM_LEADER && (UWB_NODE_ID == 5) && !FLOW_NO_LIDAR
    uint64_t flow_ready_us;
    uint64_t yaw_done_us;
#endif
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
    bool home_valid;
    float home_dx_px;
    float home_dy_px;
    uint8_t home_qual;
    uint8_t home_inliers;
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

#if DUAL_SWARM_LEADER && (UWB_NODE_ID == 5) && !FLOW_NO_LIDAR
// Latest-only early copy. The original completion queue remains authoritative
// for yaw, status, dead reckoning and all non-Loiter modes.
static QueueHandle_t g_earlyFlow = nullptr;
static a_flow::Timing g_flowTime;
#endif
static QueueHandle_t g_flowQueue = nullptr;
static QueueHandle_t g_statsQueue = nullptr;
static QueueHandle_t g_espRxQueue = nullptr;
static TaskHandle_t g_loopTaskHandle = nullptr;
static Camera g_camera;
static CameraOpticalFlow g_tracker;

static VisualYawConfig defaultYawConfig() {
    VisualYawConfig cfg{};
    cfg.yaw_sign = FLOW_YAW_SIGN;
    return cfg;
}
static VisualYawEstimator g_yawEstimator(defaultYawConfig());
static volatile bool g_visResetReq = false;

// Ground-absolute floor home_anchor_ (independent from hopping VisualYawEstimator anchor_)
static volatile bool g_homeAnchorSetReq = false;
static volatile bool g_homeAnchorClearReq = false;
static volatile bool g_homeMatchEnable = false;
static volatile float g_homePredDxWork = 0.0f;
static volatile float g_homePredDyWork = 0.0f;
static volatile float g_homePredRotRad = 0.0f;
static bool g_homeLatched = false;
static float g_homeRefN = 0.0f;
static float g_homeRefE = 0.0f;
static float g_homeYawRad = 0.0f;
static float g_homeZM = 1.0f;
static float g_homeCorrN = 0.0f;
static float g_homeCorrE = 0.0f;
static float g_lastHomeErrN = 0.0f;
static float g_lastHomeErrE = 0.0f;
static uint8_t g_lastHomeQual = 0U;
static uint32_t g_lastHomeMs = 0U;
static uint32_t g_homeStillSinceMs = 0U;

// NVS calibration & swarm preferences
static Preferences g_prefs;
static uint16_t g_antDelay = uwb_p2p::DEFAULT_ANTENNA_DELAY;
static uint8_t g_uwbSckPin = uwb_p2p::SCK_PIN;
static const char* g_sckPinSrc = "build_default";
static float g_warnSepM = 1.15f;
static float g_stopSepM = 0.88f;
static bool g_swarmEnable = true;

// H7 UART & flight-controller state
static HardwareSerial g_h7Wire(1);
static uint8_t g_fcSysId = 0;
static bool g_fcArmed = false;
static uint32_t g_fcCustomMode = 0;
static uint32_t g_lastHbMs = 0;
static uint32_t g_lastReqMs = 0;
static uint32_t g_hbCount = 0;
static uint32_t g_flowSent = 0;
static constexpr uint32_t FLOW_LOSS_LAND_MS = 5000U;
static uint32_t g_lastValidFlowMs = 0U;
static uint32_t g_armedSinceMs = 0U;
static uint32_t g_lastFlowFsCmdMs = 0U;
static bool g_flowFsLand = false;
static uint32_t g_txSkips = 0;
static float g_rollDeg = 0.0f, g_pitchDeg = 0.0f, g_yawDeg = 0.0f;
static uint32_t g_lastAttMs = 0;
static volatile float g_fcYawRad = 0.0f;
static volatile uint32_t g_fcYawMs = 0;

// RC state + optical-flow FlowHold gating
static uint16_t g_rcCh1Us = 0;
static uint16_t g_rcCh2Us = 0;
static uint16_t g_rcCh3Us = 0;
static uint16_t g_rcCh4Us = 0;
static uint16_t g_rcCh5Us = 0;
static uint16_t g_rcCh6Us = 0;
static uint16_t g_rcCh7Us = 0;
static uint16_t g_rcCh8Us = 0;
static uint32_t g_lastRcMs = 0;
static uint32_t g_lastRcReqMs = 0;
static uint32_t g_rcRxCnt = 0;
static bool g_rcSimActive = false;
static uint32_t g_rcSimExpireMs = 0;
static uint16_t g_rcSimCh[8] = {0};
// Local NED position telemetry (FC EKF LOCAL_POSITION_NED + optical-flow DR fallback)
static float g_posNm = 0.0f, g_posEm = 0.0f, g_posDm = 0.0f;
static uint32_t g_lastLocalPosMs = 0;
static uint32_t g_lastLocalPosReqMs = 0;
static float g_drPosNm = 0.0f, g_drPosEm = 0.0f;
static bool g_flowGated = false;
static uint32_t g_flowGatedCnt = 0;
static uint32_t g_lastGateActiveMs = 0;
static uint32_t g_gateStartMs = 0;
static uint32_t g_lastKeepaliveMs = 0;
static const char* g_gateReason = "none";

// Barometer relative altitude (Leader A) & LiDAR rangefinder (Follower B)
static float g_groundPressHpa = NAN;
static float g_baroRelZm = 0.0f;
static uint32_t g_lastBaroMs = 0;
static uint32_t g_lastBaroReqMs = 0;

static float g_rangeM = 0.0f;
static uint32_t g_lastRangeMs = 0;
static uint32_t g_lastRangeReqMs = 0;

// Pure-visual yaw state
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
static uint32_t g_lastAttReqMs = 0;
static uint32_t g_lastAttEspTxMs = 0;
static uint32_t g_attSeq = 0;
static float g_chipTempC = NAN;
static uint32_t g_lastTempMs = 0;

static float readChipTempC() {
    float t = temperatureRead(); // TSENS_DAC_L2 (-10..80 C)
    if (!std::isfinite(t) || t >= 75.0f) {
        temp_sensor_config_t cfg = TSENS_CONFIG_DEFAULT();
        cfg.dac_offset = TSENS_DAC_L1; // 20..100 C
        temp_sensor_set_config(cfg);
        temp_sensor_start();
        temp_sensor_read_celsius(&t);
        temp_sensor_stop();
    }
    return t;
}

// UWB & ESP-NOW swarm runtime state
static uwb_p2p::UwbP2pSnapshot g_uwbSnap{};
static bool g_espNowOk = false;
static char g_macStr[20] = "00:00:00:00:00:00";
static uint32_t g_espTxOk = 0;
static uint32_t g_espRxOk = 0;
static volatile uint32_t g_espSendOkCb = 0;
static volatile uint32_t g_espSendFailCb = 0;
static volatile uint32_t g_espRxCbCnt = 0;
static volatile uint8_t g_espLastLen = 0;
static uint32_t g_espDropHdr = 0;
static uint32_t g_espDropLen = 0;
static const char* g_antDelaySrc = "default";
static uint32_t g_syncSeq = 0;
static uint32_t g_replySeq = 0;
static uint32_t g_lastSyncTxMs = 0;
static uint32_t g_lastReplyTxMs = 0;

// Leader received reply / Follower received sync states
static dual_swarm::DualSwarmSyncPkt g_leaderRx{};
static bool g_hasLeaderRx = false;
static uint32_t g_leaderRxMs = 0;

static dual_swarm::DualSwarmReplyPkt g_followerRx{};
static bool g_hasFollowerRx = false;
static uint32_t g_followerRxMs = 0;

static dual_swarm::DualSwarmReplyPkt g_followerCRx{};
static bool g_hasFollowerCRx = false;
static uint32_t g_followerCRxMs = 0;

// Follower RC relay (default ON) & GUIDED actuation / safety state
static bool g_rcRelayMode = true;
static uint32_t g_lastRcOvrTxMs = 0;
static uint32_t g_rcOvrTxCnt = 0;

// v4 Virtual Rigid Body (VRB) runtime state (default OFF -> legacy LOITER remains safe default)
static bool g_vrbEnable = false;
static vrb::VrbRampState g_vrbRamp{};
static vrb::VrbTriEst g_vrbTriEst{};
static dual_swarm::VrbFleetCmdPkt g_vrbFleetCmd{};
static bool g_hasVrbFleetCmd = false;
static uint32_t g_vrbFleetCmdRxMs = 0;
static dual_swarm::VrbPeerStatePkt g_vrbPeers[3]{}; // 0=C(7), 1=A(5), 2=B(6)
static uint32_t g_vrbPeerRxMs[3] = {0, 0, 0};
static uint32_t g_vrbLastPeerTxMs = 0;
static uint32_t g_vrbLastCmdTxMs = 0;
static uint32_t g_vrbLastSetptTxMs = 0;
static uint32_t g_vrbLastUpdateMs = 0;
static uint32_t g_vrbCmdSeq = 0;
static uint32_t g_vrbPeerSeq = 0;
static uint32_t g_vrbTxCnt = 0;
static uint64_t g_vrbDispatchAtUs = 0;
static bool g_vrbDispatchPending = false;
static bool g_vrbTakeoffDone = false;
static uint32_t g_vrbLastTakeoffMs = 0;
static uint32_t g_vrbLastModeCmdMs = 0;
static uint32_t g_vrbLastArmCmdMs = 0;
static bool g_vrbPrevCmdArmed = false;
static bool g_vrbStaleLanded = false;
static bool g_vrbAirAuto = false;
static uint32_t g_vrbExitLoiterUntilMs = 0U;
static uint8_t g_vrbAirPendAction = 0U; // 0=none, 1=GUIDED, 2=LOITER, 3=LAND, 4=ESTOP
static uint16_t g_ch8VrbLatchUs = 965U;
static float g_vrbLAtLatch = 1.25f;
static bool g_ch8VrbMoved = false;
static bool g_vrbSideLatched = false;
static float g_omegaStickFilt = 0.0f;
static uint32_t g_lastVrbRcKeepaliveMs = 0U;

// User-configurable VRB parameters (via USB commands)
static float g_vrbTargetLM = 1.00f;
static float g_vrbOmegaDes = 0.0f;
static float g_vrbTargetZM = 1.00f;
static float g_vrbPayloadKg = 0.0f;
static float g_vrbTetherLenM = 0.0f;
static float g_vrbDroneMassKg = 1.20f;
static vrb::VrbNodeOut g_vrbLastOut{};
static bool g_uwbTrimEnable = true;
static float g_vrbExtVn = 0.0f;
static float g_vrbExtVe = 0.0f;
static uint32_t g_vrbExtVelMs = 0U;
static bool g_vrbExtLandReq = false;
static uint32_t g_vrbExtLandMs = 0U;
static uint16_t g_lastCh8VrUs = 0U;
static int8_t g_lastCh6Zone = -1;

// 3-drone Arming Check telemetry (FC PreArm bit -> ESP-NOW -> C-drone MAVLink NAMED_VALUE_INT "VRB_ARM")
static bool g_fcPreArmOk = false;
static uint32_t g_lastSysStatusMs = 0;
static uint32_t g_lastVrbArmTxMs = 0;
static int32_t g_lastVrbArmMask = 0;

// Common ground-plane LiDAR zero offset & NED velocity from H7 LOCAL_POSITION_NED
static float g_lidarZeroM = 0.0f;
static bool g_lidarZeroed = false;
static float g_velNm = 0.0f;
static float g_velEm = 0.0f;
static float g_velDm = 0.0f;
static bool g_hasPrevLocalPos = false;
static float g_prevPosNm = 0.0f;
static float g_prevPosEm = 0.0f;
static uint32_t g_prevLocalPosMs = 0U;
static float g_odomN = 0.0f;
static float g_odomE = 0.0f;
static float g_odomVxN = 0.0f;
static float g_odomVyE = 0.0f;
static float g_yawAtArmRad = 0.0f;
static bool g_yawArmLatched = false;
static uint16_t g_rcApplied[8] = {};
static bool g_everHadRcSync = false;
static uint32_t g_lastOriginTxMs = 0;
static uint32_t g_lastGuidedTxMs = 0;
static uint32_t g_guidedTxCnt = 0;
static uint32_t g_lastArmCmdMs = 0;
static uint32_t g_lastTakeoffCmdMs = 0;
static uint32_t g_lastLandCmdMs = 0;
static bool g_prevLeaderArmed = false;
static bool g_armLatchedForCycle = false;
static bool g_guidedTakeoffDone = false;
static bool g_staleLandTriggered = false;
static uint8_t g_guardState = static_cast<uint8_t>(dual_swarm::GuardState::Track);
static float g_horizDistM = NAN;

constexpr float kGuardHystM = 0.10f;
constexpr uint16_t kRcDeadbandUs = 20U;
constexpr float MAX_INDOOR_CEILING_M = 2.35f;
static uint32_t g_lastAnyUwbValidMs = 0;

// Gentle closed-loop formation controller using raw absolute LiDAR
constexpr float TARGET_SEP_M = 2.00f;       // 2-drone fallback separation
constexpr float TARGET_TRI_M = 1.00f;       // 3-drone equilateral triangle side length (1.00 m)
constexpr float OPT_FLOW_ALT_M = 1.00f;     // Optimal optical-flow hover altitude
constexpr float SEP_ENGAGE_BAND_M = 0.14f;  // engage outside +/-14 cm to keep sides equal
constexpr float SEP_RELEASE_BAND_M = 0.06f; // release & lock dead-still inside 6 cm hysteresis
constexpr float SEP_DZ_CLEAR_US = 21.0f;    // bare minimum to clear ArduCopter RC1_DZ/RC2_DZ = 20 us
constexpr float SEP_KP_US_PER_M = 28.0f;    // gentle proportional slope beyond release band
constexpr float SEP_KP_OUTWARD_US_PER_M = 110.0f; // stronger outward anti-shrink slope in LOITER
constexpr float SEP_KP_INWARD_US_PER_M = 55.0f;   // gentle inward pull-in slope in LOITER
constexpr float SEP_MAX_ROLL_US = 38.0f;    // legacy scalar bound
constexpr float SEP_MAX_OUTWARD_US = 62.0f; // max outward anti-shrink trim in LOITER
constexpr float SEP_MAX_INWARD_US = 32.0f;  // max inward pull-in trim in LOITER
constexpr float SEP_SLEW_US_TICK = 0.5f;    // 25 us/s silky ramp at 50 Hz
constexpr float ALT_DEADBAND_M = 0.04f;     // +/-4 cm tighter hover consensus deadband
constexpr float ALT_KP_VEL = 1.20f;         // 1/s responsive climb gain
constexpr float ALT_MAX_VEL_MS = 0.55f;     // m/s max follower height correction
constexpr float ALT_SLEW_US_TICK = 6.0f;    // 300 us/s at 50 Hz
static float g_errZFiltM = 0.0f;
static float g_altCh3OutUs = 1515.0f;
static bool g_altHoldActive = false;
static float g_uwbHorizFiltM = NAN;
static float g_uwbAcFiltM = NAN;
static float g_uwbBcFiltM = NAN;
static bool g_sepTrimActive = false;
static float g_sepRollTrimUs = 0.0f;
static float g_sepPitchTrimUs = 0.0f;
static float g_triBaseLM = TARGET_TRI_M;
static float g_triTargetSmoothM = TARGET_TRI_M;
static bool g_triBaseLatched = false;
static uint16_t g_ch8AtLatchUs = 965U;
static bool g_ch8MovedThisFlight = false;
static uint32_t g_sepCheckStartMs = 0U;
static float g_sepCheckStartErrM = 0.0f;
static bool g_sepFaultLatched = false;
static bool g_leaderArmedSeen = false;

static float slewToward(float cur, float target, float maxStep) {
    if (target > cur + maxStep) return cur + maxStep;
    if (target < cur - maxStep) return cur - maxStep;
    return target;
}

static float getAbsLidarZ(bool lidarFresh) {
    if (!lidarFresh || !std::isfinite(g_rangeM)) return 0.0f;
    return fmaxf(0.0f, fminf(3.5f, g_rangeM));
}

static bool validRc(uint16_t v) {
    return v >= 900U && v <= 2100U;
}

static uint16_t filterRcStick(uint16_t raw, uint16_t center, uint16_t deadbandUs, float scale) {
    if (!validRc(raw)) return raw;
    const int diff = static_cast<int>(raw) - static_cast<int>(center);
    if (std::abs(diff) <= static_cast<int>(deadbandUs)) return center;
    const int scaled = static_cast<int>(lroundf(static_cast<float>(diff) * scale));
    int out = static_cast<int>(center) + scaled;
    if (out < 1000) out = 1000;
    if (out > 2000) out = 2000;
    return static_cast<uint16_t>(out);
}

static uint8_t updateGuardHysteresis(uint8_t prevState, bool uwbValid, float horizDistM, uint32_t now) {
    constexpr uint8_t kTrack = static_cast<uint8_t>(dual_swarm::GuardState::Track);
    constexpr uint8_t kSoft = static_cast<uint8_t>(dual_swarm::GuardState::SoftDecel);
    constexpr uint8_t kHard = static_cast<uint8_t>(dual_swarm::GuardState::HardHold);
    if (!uwbValid || !std::isfinite(horizDistM)) {
        // Hold briefly on short drops; release to Track after 1 s without UWB so drones fly normally.
        if (g_lastAnyUwbValidMs != 0 && (now - g_lastAnyUwbValidMs <= 1000U)) {
            return (prevState == kHard || prevState == kSoft) ? prevState : kTrack;
        }
        return kTrack;
    }
    g_lastAnyUwbValidMs = now;
    if (prevState == kHard) {
        if (horizDistM > g_stopSepM + kGuardHystM) {
            return (horizDistM < g_warnSepM + kGuardHystM) ? kSoft : kTrack;
        }
        return kHard;
    }
    if (prevState == kSoft) {
        if (horizDistM < g_stopSepM) return kHard;
        if (horizDistM > g_warnSepM + kGuardHystM) return kTrack;
        return kSoft;
    }
    if (horizDistM < g_stopSepM) return kHard;
    if (horizDistM < g_warnSepM) return kSoft;
    return kTrack;
}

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
// NVS Calibration Loader (Read-Only on boot so factory/bench calibration stays intact)
// ============================================================================

static void loadNvsConfig() {
    bool loaded = false;
    // Priority 1: User's own calibrated DW1000 ANTD saved in NVS namespace "uwb" key "antd"
    if (g_prefs.begin("uwb", true)) {
        if (g_prefs.isKey("antd")) {
            const uint16_t d = g_prefs.getUShort("antd", uwb_p2p::DEFAULT_ANTENNA_DELAY);
            if (d >= 10000U && d <= 22000U) {
                g_antDelay = d;
                g_antDelaySrc = "uwb/antd";
                loaded = true;
            }
        }
        if (g_prefs.isKey("sck_pin")) {
            const uint8_t sp = g_prefs.getUChar("sck_pin", uwb_p2p::SCK_PIN);
            if (sp >= 1U && sp <= 10U) {
                g_uwbSckPin = sp;
                g_sckPinSrc = "uwb/sck_pin";
            }
        }
        g_prefs.end();
    }
    // Priority 2: Legacy namespace "uwb_cfg" key "ant_delay" (avoid old "uwb_cfg/antd" 850kbps value)
    if (!loaded && g_prefs.begin("uwb_cfg", true)) {
        if (g_prefs.isKey("ant_delay")) {
            const uint16_t d = g_prefs.getUShort("ant_delay", uwb_p2p::DEFAULT_ANTENNA_DELAY);
            if (d >= 10000U && d <= 22000U) {
                g_antDelay = d;
                g_antDelaySrc = "uwb_cfg/ant_delay";
            }
        }
        g_prefs.end();
    }
    if (g_prefs.begin("swarm_cfg", true)) {
        const float w = g_prefs.getFloat("warn_sep", 1.15f);
        const float s = g_prefs.getFloat("stop_sep", vrb::kStopSepM);
        if (std::isfinite(w) && std::isfinite(s) && w <= 5.0f) {
            g_stopSepM = fmaxf(vrb::kStopSepM, s);
            g_warnSepM = fmaxf(g_stopSepM + 0.20f, w);
        }
        g_uwbTrimEnable = g_prefs.getBool("uwb_trim", true);
        g_prefs.end();
    }
    if (g_prefs.begin("cam_cal", true)) {
        if (g_prefs.isKey("focal")) {
            const float f = g_prefs.getFloat("focal", FOCAL_PX_OV2640);
            if (std::isfinite(f) && f >= 40.0f && f <= 300.0f) {
                g_focalPx = f;
                g_focalCustom = true;
            }
        }
        if (g_prefs.isKey("yaw_deg")) {
            const float y = g_prefs.getFloat("yaw_deg", CAM_YAW_OFFSET_DEG);
            if (std::isfinite(y) && std::fabs(y) <= 45.0f) {
                g_camYawOffsetDeg = y;
            }
        }
        if (g_prefs.isKey("lx_m")) {
            const float lx = g_prefs.getFloat("lx_m", CAM_LEVER_X_M);
            if (std::isfinite(lx) && std::fabs(lx) <= 0.30f) {
                g_camLeverXM = lx;
            }
        }
        if (g_prefs.isKey("ly_m")) {
            const float ly = g_prefs.getFloat("ly_m", CAM_LEVER_Y_M);
            if (std::isfinite(ly) && std::fabs(ly) <= 0.30f) {
                g_camLeverYM = ly;
            }
        }
        g_prefs.end();
    }
}

static void printCamCalJson(bool savedFlag = false) {
    char cbuf[160];
    snprintf(cbuf, sizeof(cbuf),
             "{\"type\":\"cam_cal\",\"focal\":%.2f,\"custom_focal\":%s,\"yaw_deg\":%.2f,\"lx_m\":%.4f,\"ly_m\":%.4f,\"saved\":%s}",
             g_focalPx, g_focalCustom ? "true" : "false",
             g_camYawOffsetDeg, g_camLeverXM, g_camLeverYM,
             savedFlag ? "true" : "false");
    usbPrintln(cbuf);
}

static void saveAntDelayNvs(uint16_t d) {
    if (g_fcArmed || d < 10000U || d > 22000U) return;
    if (g_prefs.begin("uwb", false)) {
        g_prefs.putUShort("antd", d);
        g_prefs.end();
        g_antDelaySrc = "uwb/antd";
    }
}

static void saveSepNvs(float warnM, float stopM) {
    if (g_fcArmed) return;
    if (g_prefs.begin("swarm_cfg", false)) {
        g_prefs.putFloat("warn_sep", warnM);
        g_prefs.putFloat("stop_sep", stopM);
        g_prefs.end();
    }
}

static void saveUwbTrimNvs(bool en) {
    if (g_fcArmed) return;
    if (g_prefs.begin("swarm_cfg", false)) {
        g_prefs.putBool("uwb_trim", en);
        g_prefs.end();
    }
}

// ============================================================================
// Core 0 Camera + Optical Flow + Visual Yaw Estimator Task
// ============================================================================

static inline void pushFlowSample(const FlowSample& s) {
    if (!g_flowQueue) return;
    if (xQueueSend(g_flowQueue, &s, 0) != pdTRUE) {
        FlowSample dropped{};
        xQueueReceive(g_flowQueue, &dropped, 0);
        xQueueSend(g_flowQueue, &s, 0);
    }
}

static void pushInvalidYawSample(const VisualYawOutput& yout, uint64_t stampUs) {
    FlowSample s{};
    s.stamp_us = stampUs;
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
    pushFlowSample(s);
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
    const uint16_t detectedPid = esp_camera_sensor_get() ? static_cast<uint16_t>(esp_camera_sensor_get()->id.PID) : 0U;
    st.pid = detectedPid;
    g_camPid = detectedPid;
    if (!g_focalCustom) {
        if (detectedPid == 0x3660U) {
            g_focalPx = FOCAL_PX_OV3660;
        } else if (detectedPid == 0x2640U) {
            g_focalPx = FOCAL_PX_OV2640;
        }
    }
    xQueueOverwrite(g_statsQueue, &st);

    uint64_t prevStamp = 0;
    uint64_t lastHomeMatchUs = 0;

    for (;;) {
        if (g_visResetReq) {
            g_visResetReq = false;
            g_yawEstimator.reset(true);
            g_tracker.clearAnchor();
            prevStamp = 0;
        }
        if (g_homeAnchorClearReq) {
            g_homeAnchorClearReq = false;
            g_tracker.clearHomeAnchor();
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
            pushInvalidYawSample(yout, failStamp);
        } else {
            ++st.frames;
            const uint64_t stamp =
                static_cast<uint64_t>(f->timestamp.tv_sec) * 1000000ULL + f->timestamp.tv_usec;
            const uint64_t nowUs = static_cast<uint64_t>(esp_timer_get_time());
            if (!stamp || stamp > nowUs || nowUs - stamp > MAX_AGE_US) {
                ++st.rejected;
                prevStamp = 0;
                g_tracker.reset();
                VisualYawInput failIn{};
                failIn.stamp_us = nowUs;
                failIn.frame_ok = false;
                failIn.has_anchor = g_tracker.hasAnchor();
                const auto yout = g_yawEstimator.update(failIn);
                if (yout.clear_anchor) g_tracker.clearAnchor();
                pushInvalidYawSample(yout, nowUs);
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
                    s.vx_rad = atanf(flow.dx_px / g_focalPx) * invDt;
                    s.vy_rad = atanf(flow.dy_px / g_focalPx) * invDt;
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
#if DUAL_SWARM_LEADER && (UWB_NODE_ID == 5) && !FLOW_NO_LIDAR
                    s.flow_ready_us = static_cast<uint64_t>(esp_timer_get_time());
                    if (g_earlyFlow && flowValid && s.quality > 0U) {
                        xQueueOverwrite(g_earlyFlow, &s);
                        if (g_loopTaskHandle) xTaskNotifyGive(g_loopTaskHandle);
                    }
#endif

                    float predDxWork = 0.0f, predDyWork = 0.0f, predRotRad = 0.0f;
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
                    const uint32_t attMs = g_fcYawMs;
                    const uint32_t nowMs = millis();
                    const float fcYaw = g_fcYawRad;
                    yin.fc_yaw_valid = (attMs != 0U) && ((nowMs - attMs) <= 500U) && std::isfinite(fcYaw);
                    yin.fc_yaw_rad = fcYaw;
                    const auto yout = g_yawEstimator.update(yin);
                    if (yout.clear_anchor) g_tracker.clearAnchor();
                    else if (yout.set_anchor) g_tracker.setAnchor();

                    if (g_homeAnchorSetReq) {
                        g_homeAnchorSetReq = false;
                        g_tracker.setHomeAnchor();
                        lastHomeMatchUs = nowUs;
                    }
                    if (g_homeMatchEnable && g_tracker.hasHomeAnchor() &&
                        (nowUs - lastHomeMatchUs >= 200000ULL)) {
                        lastHomeMatchUs = nowUs;
                        const auto hk = g_tracker.matchHomeAnchorWithPrior(
                            g_homePredDxWork, g_homePredDyWork, g_homePredRotRad);
                        if (hk.valid && hk.inliers >= 6 && hk.geo_residual_px < 1.8f && hk.quality >= 75U) {
                            s.home_valid = true;
                            s.home_dx_px = hk.dx_px;
                            s.home_dy_px = hk.dy_px;
                            s.home_qual = hk.quality;
                            s.home_inliers = hk.inliers;
                        }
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

#if DUAL_SWARM_LEADER && (UWB_NODE_ID == 5) && !FLOW_NO_LIDAR
                    s.yaw_done_us = static_cast<uint64_t>(esp_timer_get_time());
#endif
                    pushFlowSample(s);
                    if (g_loopTaskHandle) xTaskNotifyGive(g_loopTaskHandle);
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
// ESP-NOW Setup & RX Dispatch
// ============================================================================

void onEspNowSend(const uint8_t*, esp_now_send_status_t status) {
    if (status == ESP_NOW_SEND_SUCCESS) ++g_espSendOkCb;
    else ++g_espSendFailCb;
}

void onEspNowRecv(const uint8_t*, const uint8_t* data, int len) {
    ++g_espRxCbCnt;
    g_espLastLen = static_cast<uint8_t>(len > 255 ? 255 : (len < 0 ? 0 : len));
    if (!g_espRxQueue || !data ||
        len < static_cast<int>(sizeof(dual_swarm::PacketHeader)) || len > 250) {
        return;
    }
    const auto* hdr = reinterpret_cast<const dual_swarm::PacketHeader*>(data);
    if (hdr->magic != dual_swarm::kMagic || hdr->version != dual_swarm::kVersion ||
        hdr->src_node == uwb_p2p::NODE ||
        hdr->type == static_cast<uint8_t>(dual_swarm::MsgType::AttitudeTelem)) {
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
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false, true);
    delay(60);
    WiFi.setTxPower(WIFI_POWER_13dBm);
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_promiscuous(false);
    esp_wifi_set_channel(dual_swarm::kWifiChannel, WIFI_SECOND_CHAN_NONE);

    uint8_t mac[6]{};
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    snprintf(g_macStr, sizeof(g_macStr), "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    if (esp_now_init() != ESP_OK) {
        g_espNowOk = false;
        return;
    }
    esp_wifi_set_channel(dual_swarm::kWifiChannel, WIFI_SECOND_CHAN_NONE);
    esp_now_register_send_cb(onEspNowSend);
    esp_now_register_recv_cb(onEspNowRecv);

    esp_now_peer_info_t peer{};
    memcpy(peer.peer_addr, kBcastMac, 6);
    peer.channel = dual_swarm::kWifiChannel;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) {
        g_espNowOk = false;
        return;
    }
    esp_now_peer_info_t upeer{};
    memcpy(upeer.peer_addr, kPeerMac, 6);
    upeer.channel = dual_swarm::kWifiChannel;
    upeer.ifidx = WIFI_IF_STA;
    upeer.encrypt = false;
    esp_now_add_peer(&upeer);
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

static void localNedToTakeoffFrame(float vN, float vE, float& outN, float& outE) {
    if (!g_yawArmLatched) {
        outN = vN;
        outE = vE;
        return;
    }
    const float c = cosf(g_yawAtArmRad);
    const float s = sinf(g_yawAtArmRad);
    outN = vN * c + vE * s;
    outE = -vN * s + vE * c;
}

static void takeoffFrameToLocalNed(float vN, float vE, float& outN, float& outE) {
    if (!g_yawArmLatched) {
        outN = vN;
        outE = vE;
        return;
    }
    const float c = cosf(g_yawAtArmRad);
    const float s = sinf(g_yawAtArmRad);
    outN = vN * c - vE * s;
    outE = vN * s + vE * c;
}

static float getLocalYawDeltaRad(uint32_t now, bool& valid) {
    const bool fcYawFresh = (g_fcYawMs != 0U) && (now - g_fcYawMs <= 600U);
    if (g_yawArmLatched && fcYawFresh) {
        valid = true;
        return vrb::wrapPi(g_fcYawRad - g_yawAtArmRad);
    }
    valid = false;
    return 0.0f;
}

static void seedVrbStateOnEnable(uint32_t now) {
    const bool lidarFresh = (g_lastRangeMs != 0) && (now - g_lastRangeMs <= 600U);
    if (lidarFresh) {
        const float zCorr = fmaxf(0.0f, g_rangeM - g_lidarZeroM);
        if (zCorr >= 0.35f) {
            g_vrbTargetZM = vrb::clampf(zCorr, 0.40f, vrb::kCeilingZM);
        }
    }
    g_vrbRamp.v_fleet_n = 0.0f;
    g_vrbRamp.v_fleet_e = 0.0f;
    g_vrbRamp.a_fleet_n = 0.0f;
    g_vrbRamp.a_fleet_e = 0.0f;
    g_vrbRamp.omega_orbit = 0.0f;
    g_vrbRamp.alpha_orbit = 0.0f;
    g_vrbRamp.target_L = g_vrbTargetLM;
    g_vrbRamp.dL_dt = 0.0f;
    g_vrbRamp.target_z = g_vrbTargetZM;
    g_vrbRamp.theta_orbit = 0.0f;
    g_vrbRamp.g_ref_n = 0.0f;
    g_vrbRamp.g_ref_e = 0.0f;
    g_omegaStickFilt = 0.0f;
    g_vrbOmegaDes = 0.0f;
    g_vrbSideLatched = false;
    g_lastVrbRcKeepaliveMs = 0U;
    vrb::resetTriangleEstimate(g_vrbTriEst, g_vrbTargetLM);
}

static void gatherVrbPeerInputs(uint32_t now, int selfIdx, float zSelfCorr, bool lidarFresh,
                                float odomN[3], float odomE[3], bool odomOk[3],
                                float vx[3], float vy[3], bool velOk[3],
                                float zCorr[3], bool zOk[3],
                                float yawDelta[3], bool yawOk[3]) {
    for (int i = 0; i < 3; ++i) {
        odomN[i] = 0.0f; odomE[i] = 0.0f; odomOk[i] = false;
        vx[i] = 0.0f; vy[i] = 0.0f; velOk[i] = false;
        zCorr[i] = 0.0f; zOk[i] = false;
        yawDelta[i] = 0.0f; yawOk[i] = false;
        if (i == selfIdx) {
            const bool posFresh = (g_lastLocalPosMs != 0U) && (now - g_lastLocalPosMs <= 600U);
            odomN[i] = g_odomN + g_homeCorrN;
            odomE[i] = g_odomE + g_homeCorrE;
            odomOk[i] = posFresh;
            vx[i] = g_odomVxN;
            vy[i] = g_odomVyE;
            velOk[i] = posFresh;
            zCorr[i] = zSelfCorr;
            zOk[i] = lidarFresh;
            yawDelta[i] = getLocalYawDeltaRad(now, yawOk[i]);
        } else if (g_vrbPeerRxMs[i] != 0U && (now - g_vrbPeerRxMs[i] <= 600U)) {
            const bool flowFresh = (g_vrbPeers[i].flags & dual_swarm::kPeerFlowOk) != 0U;
            odomN[i] = g_vrbPeers[i].odom_n_m;
            odomE[i] = g_vrbPeers[i].odom_e_m;
            odomOk[i] = flowFresh && std::isfinite(odomN[i]) && std::isfinite(odomE[i]);
            vx[i] = g_vrbPeers[i].vx_n_ms;
            vy[i] = g_vrbPeers[i].vy_e_ms;
            velOk[i] = flowFresh;
            zCorr[i] = g_vrbPeers[i].z_corr_m;
            zOk[i] = (g_vrbPeers[i].flags & dual_swarm::kPeerLidarOk) != 0U;
            yawDelta[i] = g_vrbPeers[i].yaw_delta_rad;
            yawOk[i] = std::isfinite(yawDelta[i]);
        }
    }
}

static void gatherBestFilteredEdges(uint32_t now, float edgeM[3], uint16_t edgeCnt[3], bool edgeOk[3],
                                    const float zCorr[3] = nullptr, const bool zOk[3] = nullptr) {
    for (int e = 0; e < 3; ++e) {
        edgeM[e] = NAN;
        edgeCnt[e] = 0U;
        edgeOk[e] = false;
    }
    auto peerFresh = [&](uint32_t ms) { return ms != 0U && (now - ms <= 700U); };
    // Single authoritative primary peer per remote edge (prevents 50 Hz edge_cnt ping-pong between two peers):
    //   AB (0): primary A (vtx 1), fallback B (vtx 2)
    //   AC (1): primary A (vtx 1), fallback C (vtx 0)
    //   BC (2): primary B (vtx 2), fallback C (vtx 0)
    auto pickEdge = [&](int e, int primaryVtx, int fallbackVtx) {
        if (peerFresh(g_vrbPeerRxMs[primaryVtx])) {
            const auto& p = g_vrbPeers[primaryVtx];
            const float d = (e == 0) ? p.d_ab_m : ((e == 1) ? p.d_ac_m : p.d_bc_m);
            const uint16_t c = (e == 0) ? p.ab_cnt : ((e == 1) ? p.ac_cnt : p.bc_cnt);
            if (std::isfinite(d) && d > 0.25f) {
                edgeM[e] = d; edgeCnt[e] = c; edgeOk[e] = true; return;
            }
        }
        if (peerFresh(g_vrbPeerRxMs[fallbackVtx])) {
            const auto& p = g_vrbPeers[fallbackVtx];
            const float d = (e == 0) ? p.d_ab_m : ((e == 1) ? p.d_ac_m : p.d_bc_m);
            const uint16_t c = (e == 0) ? p.ab_cnt : ((e == 1) ? p.ac_cnt : p.bc_cnt);
            if (std::isfinite(d) && d > 0.25f) {
                edgeM[e] = d; edgeCnt[e] = c; edgeOk[e] = true;
            }
        }
    };
    pickEdge(0, 1, 2);
    pickEdge(1, 1, 0);
    pickEdge(2, 2, 0);
    // Prefer local DW1000 RangeFilter output when fresh (<= 700 ms)
    if (uwb_p2p::NODE == 5U) {
        if (peerFresh(g_uwbSnap.peer_ok_ms[1]) && std::isfinite(g_uwbSnap.peer_filt_m[1])) {
            edgeM[0] = g_uwbSnap.peer_filt_m[1]; edgeCnt[0] = static_cast<uint16_t>(g_uwbSnap.peer_ok_cnt[1] & 0xFFFFU); edgeOk[0] = true;
        }
        if (peerFresh(g_uwbSnap.peer_ok_ms[2]) && std::isfinite(g_uwbSnap.peer_filt_m[2])) {
            edgeM[1] = g_uwbSnap.peer_filt_m[2]; edgeCnt[1] = static_cast<uint16_t>(g_uwbSnap.peer_ok_cnt[2] & 0xFFFFU); edgeOk[1] = true;
        }
    } else if (uwb_p2p::NODE == 6U) {
        if (peerFresh(g_uwbSnap.peer_ok_ms[0]) && std::isfinite(g_uwbSnap.peer_filt_m[0])) {
            edgeM[0] = g_uwbSnap.peer_filt_m[0]; edgeCnt[0] = static_cast<uint16_t>(g_uwbSnap.peer_ok_cnt[0] & 0xFFFFU); edgeOk[0] = true;
        }
        if (peerFresh(g_uwbSnap.peer_ok_ms[2]) && std::isfinite(g_uwbSnap.peer_filt_m[2])) {
            edgeM[2] = g_uwbSnap.peer_filt_m[2]; edgeCnt[2] = static_cast<uint16_t>(g_uwbSnap.peer_ok_cnt[2] & 0xFFFFU); edgeOk[2] = true;
        }
    } else if (uwb_p2p::NODE == 7U) {
        if (peerFresh(g_uwbSnap.peer_ok_ms[0]) && std::isfinite(g_uwbSnap.peer_filt_m[0])) {
            edgeM[1] = g_uwbSnap.peer_filt_m[0]; edgeCnt[1] = static_cast<uint16_t>(g_uwbSnap.peer_ok_cnt[0] & 0xFFFFU); edgeOk[1] = true;
        }
        if (peerFresh(g_uwbSnap.peer_ok_ms[1]) && std::isfinite(g_uwbSnap.peer_filt_m[1])) {
            edgeM[2] = g_uwbSnap.peer_filt_m[1]; edgeCnt[2] = static_cast<uint16_t>(g_uwbSnap.peer_ok_cnt[1] & 0xFFFFU); edgeOk[2] = true;
        }
    }
    // Project 3D slant UWB ranges onto the horizontal plane using live LiDAR heights
    if (zCorr != nullptr && zOk != nullptr) {
        for (int e = 0; e < 3; ++e) {
            if (edgeOk[e]) {
                const int a = vrb::kEdgeA[e];
                const int b = vrb::kEdgeB[e];
                edgeM[e] = vrb::projectSlantEdgeToHoriz(edgeM[e], zCorr[a], zOk[a], zCorr[b], zOk[b]);
            }
        }
    }
}

static void drainEspNowRx() {
    EspRxMsg rx{};
    while (g_espRxQueue && xQueueReceive(g_espRxQueue, &rx, 0) == pdTRUE) {
        const auto* hdr = reinterpret_cast<const dual_swarm::PacketHeader*>(rx.data);
        if (hdr->magic != dual_swarm::kMagic || hdr->version != dual_swarm::kVersion) {
            ++g_espDropHdr;
            continue;
        }
        if (hdr->src_node == uwb_p2p::NODE) continue;
        if (hdr->type == static_cast<uint8_t>(dual_swarm::MsgType::AttitudeTelem)) continue;

        if (hdr->type == static_cast<uint8_t>(dual_swarm::MsgType::VrbFleetCmd)) {
            if (!uwb_p2p::IS_LEADER && rx.len == sizeof(dual_swarm::VrbFleetCmdPkt)) {
                memcpy(&g_vrbFleetCmd, rx.data, sizeof(g_vrbFleetCmd));
                g_hasVrbFleetCmd = true;
                g_vrbFleetCmdRxMs = rx.received_ms;
                const bool pktActive = (g_vrbFleetCmd.flags & dual_swarm::kVrbActive) != 0U;
                const bool pktEstop = (g_vrbFleetCmd.flags & dual_swarm::kVrbEstop) != 0U;
                const bool pktLand = (g_vrbFleetCmd.flags & dual_swarm::kVrbLandSw) != 0U;
                if (g_uwbTrimEnable && !g_vrbEnable && pktActive && !pktEstop && !pktLand && g_fcArmed) {
                    const bool lidarOk = (g_lastRangeMs != 0) &&
                                         (rx.received_ms - g_lastRangeMs <= 600U) &&
                                         (getAbsLidarZ(true) >= 0.30f);
                    if (lidarOk) {
                        g_vrbTargetLM = vrb::clampf(g_vrbFleetCmd.target_L_m, vrb::kLMin, vrb::kLMax);
                        g_vrbTargetZM = vrb::clampf(g_vrbFleetCmd.target_z_m, 0.40f, vrb::kCeilingZM);
                        seedVrbStateOnEnable(rx.received_ms);
                        g_vrbRamp.theta_orbit = g_vrbFleetCmd.theta_orbit_rad;
                        g_vrbRamp.g_ref_n = g_vrbFleetCmd.g_ref_n_m;
                        g_vrbRamp.g_ref_e = g_vrbFleetCmd.g_ref_e_m;
                        float eM[3] = {NAN, NAN, NAN}; uint16_t eC[3] = {0, 0, 0}; bool eOk[3] = {false, false, false};
                        gatherBestFilteredEdges(rx.received_ms, eM, eC, eOk);
                        vrb::resetTriangleEstimateFromEdges(g_vrbTriEst,
                            eOk[0] ? eM[0] : NAN, eOk[1] ? eM[1] : NAN, eOk[2] ? eM[2] : NAN,
                            g_vrbTargetLM, rx.received_ms, g_vrbFleetCmd.theta_orbit_rad);
                        g_vrbTakeoffDone = true;
                        g_vrbAirAuto = true;
                        g_vrbEnable = true;
                        g_vrbExitLoiterUntilMs = 0U;
                        g_vrbAirPendAction = 1U;
                    }
                } else if (g_vrbAirAuto && (!pktActive || pktEstop || pktLand)) {
                    g_vrbAirAuto = false;
                    g_vrbEnable = false;
                    g_vrbDispatchPending = false;
                    if (pktEstop) {
                        g_vrbAirPendAction = 4U;
                    } else if (pktLand) {
                        g_vrbAirPendAction = 3U;
                    } else if (g_fcArmed && g_fcCustomMode == COPTER_MODE_GUIDED) {
                        g_vrbAirPendAction = 2U;
                        g_vrbExitLoiterUntilMs = rx.received_ms + 2500U;
                    }
                }
                if (g_vrbEnable) {
                    g_vrbDispatchPending = true;
                    g_vrbDispatchAtUs = 0ULL; // Followers execute immediately on packet arrival
                }
                ++g_espRxOk;
            } else if (rx.len != sizeof(dual_swarm::VrbFleetCmdPkt)) {
                ++g_espDropLen;
            }
            continue;
        }
        if (hdr->type == static_cast<uint8_t>(dual_swarm::MsgType::VrbPeerState)) {
            if (rx.len == sizeof(dual_swarm::VrbPeerStatePkt)) {
                const auto* pp = reinterpret_cast<const dual_swarm::VrbPeerStatePkt*>(rx.data);
                const int vIdx = vrb::nodeToVertex(pp->node_id);
                if (vIdx >= 0 && vIdx < 3) {
                    memcpy(&g_vrbPeers[vIdx], rx.data, sizeof(dual_swarm::VrbPeerStatePkt));
                    g_vrbPeerRxMs[vIdx] = rx.received_ms;
                }
                ++g_espRxOk;
            } else {
                ++g_espDropLen;
            }
            continue;
        }
        if (hdr->type == static_cast<uint8_t>(dual_swarm::MsgType::VrbGroundCmd)) {
            if (rx.len == sizeof(dual_swarm::VrbGroundCmdPkt)) {
                dual_swarm::VrbGroundCmdPkt gc{};
                memcpy(&gc, rx.data, sizeof(gc));
                g_uwbTrimEnable = (gc.flags & dual_swarm::kGndUwbTrimEn) != 0U;
                const bool wantVrb = (gc.flags & dual_swarm::kGndVrbEnable) != 0U;
                if (wantVrb && !g_vrbEnable) {
                    seedVrbStateOnEnable(rx.received_ms);
                }
                g_vrbEnable = wantVrb;
                if (std::isfinite(gc.target_L_m)) {
                    g_vrbTargetLM = vrb::clampf(gc.target_L_m, vrb::kLMin, vrb::kLMax);
                }
                if (std::isfinite(gc.target_z_m)) {
                    g_vrbTargetZM = vrb::clampf(gc.target_z_m, 0.40f, vrb::kCeilingZM);
                }
                if (std::isfinite(gc.payload_kg) && gc.payload_kg >= 0.0f &&
                    std::isfinite(gc.tether_len_m) && gc.tether_len_m >= 0.0f &&
                    std::isfinite(gc.drone_mass_kg) && gc.drone_mass_kg >= 0.2f) {
                    g_vrbPayloadKg = ((gc.flags & dual_swarm::kGndSlungLoad) != 0U) ? gc.payload_kg : 0.0f;
                    g_vrbTetherLenM = gc.tether_len_m;
                    g_vrbDroneMassKg = gc.drone_mass_kg;
                }
                if ((gc.flags & dual_swarm::kGndHoldZero) != 0U) {
                    g_vrbExtVn = 0.0f;
                    g_vrbExtVe = 0.0f;
                    g_vrbOmegaDes = 0.0f;
                    g_vrbExtVelMs = 0U;
                } else {
                    if (std::isfinite(gc.omega_rads)) {
                        g_vrbOmegaDes = vrb::clampf(gc.omega_rads, -vrb::kOmegaMax, vrb::kOmegaMax);
                    }
                    if ((gc.flags & dual_swarm::kGndVelActive) != 0U &&
                        std::isfinite(gc.v_n_ms) && std::isfinite(gc.v_e_ms)) {
                        g_vrbExtVn = vrb::clampf(gc.v_n_ms, -1.0f, 1.0f);
                        g_vrbExtVe = vrb::clampf(gc.v_e_ms, -1.0f, 1.0f);
                        g_vrbExtVelMs = rx.received_ms;
                    }
                }
                if ((gc.flags & dual_swarm::kGndLandReq) != 0U) {
                    g_vrbExtLandReq = true;
                    g_vrbExtLandMs = rx.received_ms;
                }
                ++g_espRxOk;
            } else {
                ++g_espDropLen;
            }
            continue;
        }

        if (!uwb_p2p::IS_LEADER &&
            hdr->type == static_cast<uint8_t>(dual_swarm::MsgType::LeaderSync)) {
            if (rx.len == sizeof(dual_swarm::DualSwarmSyncPkt)) {
                memcpy(&g_leaderRx, rx.data, sizeof(g_leaderRx));
                g_hasLeaderRx = true;
                g_leaderRxMs = rx.received_ms;
                if (g_vrbAirAuto) {
                    g_vrbAirAuto = false;
                    g_vrbEnable = false;
                    g_vrbDispatchPending = false;
                    if (g_fcArmed && g_fcCustomMode == COPTER_MODE_GUIDED) {
                        g_vrbAirPendAction = 2U;
                        g_vrbExitLoiterUntilMs = rx.received_ms + 2500U;
                    }
                }
                ++g_espRxOk;
            } else {
                ++g_espDropLen;
            }
        } else if (uwb_p2p::IS_LEADER &&
                   hdr->type == static_cast<uint8_t>(dual_swarm::MsgType::FollowerReply)) {
            if (rx.len == sizeof(dual_swarm::DualSwarmReplyPkt)) {
                if (hdr->src_node == 7U) {
                    memcpy(&g_followerCRx, rx.data, sizeof(g_followerCRx));
                    g_hasFollowerCRx = true;
                    g_followerCRxMs = rx.received_ms;
                } else {
                    memcpy(&g_followerRx, rx.data, sizeof(g_followerRx));
                    g_hasFollowerRx = true;
                    g_followerRxMs = rx.received_ms;
                }
                ++g_espRxOk;
            } else {
                ++g_espDropLen;
            }
        }
    }
}

// ============================================================================
// H7 MAVLink Helpers (Origin Injection, Mode/Arm Commands, Velocity Targets)
// ============================================================================

static void requestMsgInterval(uint32_t msgId, float intervalUs) {
    mavlink_message_t m;
    mavlink_msg_command_long_pack(
        g_fcSysId, MAV_COMP_COMPANION, &m,
        g_fcSysId, MAV_COMP_AUTOPILOT, 511, 0,
        static_cast<float>(msgId), intervalUs, 0, 0, 0, 0, 0);
    sendMav(m);
}

static void sendCommandLong(uint16_t command, float p1, float p2, float p3 = 0.0f,
                            float p4 = 0.0f, float p5 = 0.0f, float p6 = 0.0f, float p7 = 0.0f) {
    if (!g_fcSysId) return;
    mavlink_message_t m;
    mavlink_msg_command_long_pack(
        g_fcSysId, MAV_COMP_COMPANION, &m,
        g_fcSysId, MAV_COMP_AUTOPILOT, command, 0,
        p1, p2, p3, p4, p5, p6, p7);
    sendMav(m);
}

static void sendGlobalOrigin() {
    if (!g_fcSysId) return;
    mavlink_message_t msg{};
    uint8_t* payload = reinterpret_cast<uint8_t*>(_MAV_PAYLOAD_NON_CONST(&msg));
    memset(payload, 0, 21);
    const int32_t lat = 239913000;  // 23.9913 deg local EKF origin
    const int32_t lon = 1215935000; // 121.5935 deg local EKF origin
    const int32_t alt = 0;
    memcpy(payload + 0, &lat, sizeof(lat));
    memcpy(payload + 4, &lon, sizeof(lon));
    memcpy(payload + 8, &alt, sizeof(alt));
    payload[12] = g_fcSysId;
    msg.msgid = 48U; // MAVLINK_MSG_ID_SET_GPS_GLOBAL_ORIGIN
    mavlink_finalize_message(&msg, g_fcSysId, MAV_COMP_COMPANION, 13, 21, 41);
    sendMav(msg);
}

static bool sendRcChannelsOverride(const uint16_t ch[8]) {
    if (!g_fcSysId) return false;
    mavlink_message_t msg{};
    uint8_t* payload = reinterpret_cast<uint8_t*>(_MAV_PAYLOAD_NON_CONST(&msg));
    memset(payload, 0, 18);
    for (int i = 0; i < 8; ++i) {
        memcpy(payload + i * 2, &ch[i], sizeof(uint16_t));
    }
    payload[16] = g_fcSysId;
    payload[17] = MAV_COMP_AUTOPILOT;
    msg.msgid = 70U; // MAVLINK_MSG_ID_RC_CHANNELS_OVERRIDE
    // Use sysid=255 to match MAV_GCS_SYSID=255 on Drone B
    mavlink_finalize_message(&msg, 255U, MAV_COMP_COMPANION, 18, 18, 124);
    return sendMav(msg);
}

static bool sendNamedValueInt(const char* name10, int32_t value, uint32_t nowMs) {
    if (!g_fcSysId || !name10) return false;
    mavlink_message_t msg{};
    uint8_t* payload = reinterpret_cast<uint8_t*>(_MAV_PAYLOAD_NON_CONST(&msg));
    memset(payload, 0, 18);
    memcpy(payload + 0, &nowMs, sizeof(uint32_t));
    memcpy(payload + 4, &value, sizeof(int32_t));
    strncpy(reinterpret_cast<char*>(payload + 8), name10, 10);
    msg.msgid = 252U; // MAVLINK_MSG_ID_NAMED_VALUE_INT
    mavlink_finalize_message(&msg, g_fcSysId, MAV_COMP_COMPANION, 18, 18, 44);
    return sendMav(msg);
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
            const float quat[4] = {q.q1, q.q2, q.q3, q.q4};
            const float norm = q.q1 * q.q1 + q.q2 * q.q2 + q.q3 * q.q3 + q.q4 * q.q4;
            if (norm > 0.99f && norm < 1.01f) {
                float r, p, y;
                mavlink_quaternion_to_euler(quat, &r, &p, &y);
                g_rollDeg = r * RAD_TO_DEG;
                g_pitchDeg = p * RAD_TO_DEG;
                g_yawDeg = y * RAD_TO_DEG;
                g_lastAttMs = now;
                g_fcYawRad = y;
                g_fcYawMs = now;
            }
        } else if (g_fcSysId && m.sysid == g_fcSysId &&
                   m.msgid == MAVLINK_MSG_ID_RC_CHANNELS) {
            mavlink_rc_channels_t rc;
            mavlink_msg_rc_channels_decode(&m, &rc);
            g_rcCh1Us = rc.chan1_raw;
            g_rcCh2Us = rc.chan2_raw;
            g_rcCh3Us = rc.chan3_raw;
            g_rcCh4Us = rc.chan4_raw;
            g_rcCh5Us = rc.chan5_raw;
            g_rcCh6Us = rc.chan6_raw;
            g_rcCh7Us = rc.chan7_raw;
            g_rcCh8Us = rc.chan8_raw;
            g_lastRcMs = now;
            ++g_rcRxCnt;
        } else if (g_fcSysId && m.sysid == g_fcSysId && m.msgid == 32U && m.len >= 16U) {
            // MAVLINK_MSG_ID_LOCAL_POSITION_NED (x=N, y=E, z=D float @ offsets 4, 8, 12)
            float pn = 0.0f, pe = 0.0f, pd = 0.0f;
            const uint8_t* pl = reinterpret_cast<const uint8_t*>(_MAV_PAYLOAD(&m));
            memcpy(&pn, pl + 4, sizeof(float));
            memcpy(&pe, pl + 8, sizeof(float));
            memcpy(&pd, pl + 12, sizeof(float));
            if (std::isfinite(pn) && std::isfinite(pe) && std::isfinite(pd)) {
                if (!g_fcArmed) {
                    g_odomN = 0.0f;
                    g_odomE = 0.0f;
                    g_odomVxN = 0.0f;
                    g_odomVyE = 0.0f;
                    g_hasPrevLocalPos = false;
                } else if (g_hasPrevLocalPos) {
                    const float dtO = static_cast<float>(now - g_prevLocalPosMs) * 0.001f;
                    const float dnNed = pn - g_prevPosNm;
                    const float deNed = pe - g_prevPosEm;
                    if (dtO >= 0.01f && dtO <= 0.50f && hypotf(dnNed, deNed) <= 0.45f) {
                        float dnTf = 0.0f, deTf = 0.0f;
                        localNedToTakeoffFrame(dnNed, deNed, dnTf, deTf);
                        g_odomN += dnTf;
                        g_odomE += deTf;
                        const float rawVn = dnTf / dtO;
                        const float rawVe = deTf / dtO;
                        const float aO = dtO / (0.08f + dtO);
                        g_odomVxN += aO * (rawVn - g_odomVxN);
                        g_odomVyE += aO * (rawVe - g_odomVyE);
                    }
                }
                g_prevPosNm = pn;
                g_prevPosEm = pe;
                g_prevLocalPosMs = now;
                g_hasPrevLocalPos = true;
                g_posNm = pn;
                g_posEm = pe;
                g_posDm = pd;
                g_lastLocalPosMs = now;
            }
            if (m.len >= 28U) {
                float vn = 0.0f, ve = 0.0f, vd = 0.0f;
                memcpy(&vn, pl + 16, sizeof(float));
                memcpy(&ve, pl + 20, sizeof(float));
                memcpy(&vd, pl + 24, sizeof(float));
                if (std::isfinite(vn) && std::isfinite(ve) && std::isfinite(vd)) {
                    g_velNm = vn;
                    g_velEm = ve;
                    g_velDm = vd;
                }
            }
        } else if (g_fcSysId && m.sysid == g_fcSysId && m.msgid == 1U && m.len >= 12U) {
            // MAVLINK_MSG_ID_SYS_STATUS: onboard_control_sensors_health uint32 @ offset 8
            uint32_t health = 0;
            const uint8_t* pl = reinterpret_cast<const uint8_t*>(_MAV_PAYLOAD(&m));
            memcpy(&health, pl + 8, sizeof(uint32_t));
            g_fcPreArmOk = (health & 0x10000000UL) != 0UL; // MAV_SYS_STATUS_PREARM_CHECK
            g_lastSysStatusMs = now;
        } else if (g_fcSysId && m.sysid == g_fcSysId &&
                   m.msgid == MAVLINK_MSG_ID_SCALED_PRESSURE) {
            mavlink_scaled_pressure_t sp;
            mavlink_msg_scaled_pressure_decode(&m, &sp);
            if (std::isfinite(sp.press_abs) && sp.press_abs > 500.0f && sp.press_abs < 1200.0f) {
                if (!std::isfinite(g_groundPressHpa)) {
                    g_groundPressHpa = sp.press_abs;
                } else if (!g_fcArmed) {
                    g_groundPressHpa = 0.90f * g_groundPressHpa + 0.10f * sp.press_abs;
                }
                g_baroRelZm = 8.43f * (g_groundPressHpa - sp.press_abs);
                g_lastBaroMs = now;
            }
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
                if (!g_fcArmed && distM <= 0.30f) {
                    if (!g_lidarZeroed) {
                        g_lidarZeroM = distM;
                        g_lidarZeroed = true;
                    } else {
                        g_lidarZeroM = 0.96f * g_lidarZeroM + 0.04f * distM;
                    }
                }
            }
#endif
        }
    }

    if (g_fcSysId && (now - g_lastHbMs <= 3000U)) {
        if (now - g_lastReqMs >= 500U) {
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
            requestMsgInterval(65U, uwb_p2p::IS_LEADER ? 40000.0f : 50000.0f); // 25 Hz Leader (event burst 50 Hz), 20 Hz Follower
            requestMsgInterval(1U, 500000.0f); // SYS_STATUS at 2 Hz for live MAV_SYS_STATUS_PREARM_CHECK bit
        }
        if (now - g_lastLocalPosReqMs >= 3000U ||
            (g_lastLocalPosMs == 0 && now - g_lastLocalPosReqMs >= 1000U)) {
            g_lastLocalPosReqMs = now;
            requestMsgInterval(32U, 40000.0f); // LOCAL_POSITION_NED at 25 Hz (bias-free odom)
        }
        if (now - g_lastAttReqMs >= 3000U || (g_lastAttMs == 0 && now - g_lastAttReqMs >= 1000U)) {
            g_lastAttReqMs = now;
            requestMsgInterval(31U, 50000.0f); // ATTITUDE_QUATERNION at 20 Hz for smooth 3D tilt
        }
        if (now - g_lastBaroReqMs >= 3000U || (g_lastBaroMs == 0 && now - g_lastBaroReqMs >= 1000U)) {
            g_lastBaroReqMs = now;
            requestMsgInterval(29U, 100000.0f); // SCALED_PRESSURE at 10 Hz
        }
#if !FLOW_NO_LIDAR
        if (now - g_lastRangeReqMs >= 3000U || (g_lastRangeMs == 0 && now - g_lastRangeReqMs >= 1000U)) {
            g_lastRangeReqMs = now;
            requestMsgInterval(173U, 100000.0f); // RANGEFINDER at 10 Hz
        }
        if (!g_fcArmed && (now - g_lastOriginTxMs >= 3000U)) {
            g_lastOriginTxMs = now;
            sendGlobalOrigin();
        }
#endif
    }
}

// ============================================================================
// Leader A (25 Hz ESP-NOW Sync Broadcast) & Follower B (10 Hz GUIDED + Guard)
// ============================================================================

static float mapRcVelocity(uint16_t rawUs, uint16_t centerUs, uint16_t deadzoneUs,
                           float negLimit, float posLimit) {
    if (!validRc(rawUs)) return 0.0f;
    const int diff = static_cast<int>(rawUs) - static_cast<int>(centerUs);
    if (std::abs(diff) <= static_cast<int>(deadzoneUs)) return 0.0f;
    const float span = 400.0f - static_cast<float>(deadzoneUs);
    const float active = static_cast<float>(std::abs(diff) - static_cast<int>(deadzoneUs));
    const float norm = fminf(1.0f, fmaxf(0.0f, active / span));
    return (diff > 0) ? (norm * posLimit) : (norm * negLimit);
}

static void tickLeaderSwarm(uint32_t now, bool camOk, bool fcAlive) {
    if (!uwb_p2p::IS_LEADER) return;

    if (g_rcSimActive && (g_fcArmed || static_cast<int32_t>(now - g_rcSimExpireMs) >= 0)) {
        g_rcSimActive = false;
    }
    const bool simOn = g_rcSimActive && !g_fcArmed;
    const uint16_t curRc[8] = {
        simOn ? g_rcSimCh[0] : g_rcCh1Us,
        simOn ? g_rcSimCh[1] : g_rcCh2Us,
        simOn ? static_cast<uint16_t>(1000U) : g_rcCh3Us,
        simOn ? g_rcSimCh[3] : g_rcCh4Us,
        simOn ? g_rcSimCh[4] : g_rcCh5Us,
        simOn ? g_rcSimCh[5] : g_rcCh6Us,
        simOn ? static_cast<uint16_t>(1900U) : g_rcCh7Us,
        simOn ? g_rcSimCh[7] : g_rcCh8Us,
    };

    static uint16_t s_lastSyncRc[8] = {0};
    static bool s_lastSyncArmed = false;
    static uint32_t s_lastSyncMode = 0xFFFFFFFFU;
    static bool s_lastSyncSim = false;
    static bool s_hasLastSync = false;

    bool changed = !s_hasLastSync || (g_fcArmed != s_lastSyncArmed) ||
                   (g_fcCustomMode != s_lastSyncMode) || (simOn != s_lastSyncSim);
    if (!changed) {
        for (int i = 0; i < 8; ++i) {
            if (std::abs(static_cast<int>(curRc[i]) - static_cast<int>(s_lastSyncRc[i])) >= 10) {
                changed = true;
                break;
            }
        }
    }
    const uint32_t minPeriodMs = changed ? 20U : 40U; // 25 Hz steady hold, instant 50 Hz burst on stick/switch move
    if (now - g_lastSyncTxMs < minPeriodMs) return;
    g_lastSyncTxMs = now;
    memcpy(s_lastSyncRc, curRc, sizeof(s_lastSyncRc));
    s_lastSyncArmed = g_fcArmed;
    s_lastSyncMode = g_fcCustomMode;
    s_lastSyncSim = simOn;
    s_hasLastSync = true;
    const bool rcFresh = simOn || ((g_lastRcMs != 0) && (now - g_lastRcMs <= 600U));
    const bool estop = simOn || (rcFresh && validRc(g_rcCh7Us) && (g_rcCh7Us >= 1700U));
    const bool uwbAbValid = (g_uwbSnap.peer_ok_ms[1] != 0) && (now - g_uwbSnap.peer_ok_ms[1] <= 700U) &&
                            std::isfinite(g_uwbSnap.peer_filt_m[1]);
    const bool uwbAcValid = (g_uwbSnap.peer_ok_ms[2] != 0) && (now - g_uwbSnap.peer_ok_ms[2] <= 700U) &&
                            std::isfinite(g_uwbSnap.peer_filt_m[2]);
    const bool uwbValid = uwbAbValid || (g_uwbSnap.valid && (g_uwbSnap.last_ok_ms != 0) &&
                          (now - g_uwbSnap.last_ok_ms <= 700U));
    const bool cAlive = g_hasFollowerCRx && (now - g_followerCRxMs <= 1200U);
    float uwbBcM = NAN;
    if (g_hasFollowerRx && (now - g_followerRxMs <= 800U) && std::isfinite(g_followerRx.uwb_peer_c_m)) {
        uwbBcM = g_followerRx.uwb_peer_c_m;
    } else if (cAlive && std::isfinite(g_followerCRx.uwb_peer_c_m)) {
        uwbBcM = g_followerCRx.uwb_peer_c_m;
    }

    float cmdVx = 0.0f, cmdVy = 0.0f, cmdVz = 0.0f, cmdYawRate = 0.0f;
    if (fcAlive && g_fcArmed && rcFresh && !estop) {
        // CH2 < 1505 tilts Pitch nose-down -> forward (+vx in BODY_OFFSET_NED)
        cmdVx = mapRcVelocity(g_rcCh2Us, 1505U, 45U, MAX_BODY_XY_MS, -MAX_BODY_XY_MS);
        // CH1 > 1512 tilts Roll right -> right (+vy in BODY_OFFSET_NED)
        cmdVy = mapRcVelocity(g_rcCh1Us, 1512U, 45U, -MAX_BODY_XY_MS, MAX_BODY_XY_MS);
        // CH3 > 1515 climbs UP -> negative vz in NED (+down)
        cmdVz = mapRcVelocity(g_rcCh3Us, 1515U, 85U, MAX_BODY_DESCEND_MS, -MAX_BODY_CLIMB_MS);
        // CH4 > 1515 yaws CW -> positive yaw_rate in NED
        cmdYawRate = mapRcVelocity(g_rcCh4Us, 1515U, 45U, -MAX_YAW_RATE_RADS, MAX_YAW_RATE_RADS);
    }

    uint8_t flags = 0;
    if (g_fcArmed) flags |= dual_swarm::kLeaderArmed;
    if (estop) flags |= dual_swarm::kLeaderEstop;
    if (camOk) flags |= dual_swarm::kLeaderCamOk;
    if (g_uwbSnap.chip_ready) flags |= dual_swarm::kLeaderUwbOk;
    if (uwbValid) flags |= dual_swarm::kLeaderUwbValid;
    if (rcFresh) flags |= dual_swarm::kLeaderRcFresh;
    if (g_lastVisSample.flow_valid) flags |= dual_swarm::kLeaderFlowOk;

    dual_swarm::DualSwarmSyncPkt pkt{};
    dual_swarm::initHeader(pkt.hdr, dual_swarm::MsgType::LeaderSync, uwb_p2p::NODE);
    pkt.seq = ++g_syncSeq;
    pkt.uptime_ms = now;
    pkt.leader_fc_sysid = g_fcSysId;
    pkt.leader_mode = static_cast<uint8_t>(g_fcCustomMode & 0xFFU);
    pkt.flags = flags;
    pkt.formation_mode = (cAlive || uwbAcValid) ? 1U : 0U;
    pkt.cmd_vx_ms = cmdVx;
    pkt.cmd_vy_ms = cmdVy;
    pkt.cmd_vz_ms = cmdVz;
    pkt.cmd_yaw_rate_rads = cmdYawRate;
#if !FLOW_NO_LIDAR
    const bool leaderLidarFresh = (g_lastRangeMs != 0) && (now - g_lastRangeMs <= 600U);
    pkt.leader_z_m = leaderLidarFresh
                         ? getAbsLidarZ(true)
                         : ((now - g_lastBaroMs <= 1000U) ? fmaxf(0.0f, fminf(3.5f, g_baroRelZm)) : 0.0f);
#else
    pkt.leader_z_m = (now - g_lastBaroMs <= 1000U) ? fmaxf(0.0f, fminf(3.5f, g_baroRelZm)) : 0.0f;
#endif
    pkt.leader_yaw_deg = g_visYawValid ? (g_visYawRad * RAD_TO_DEG) : g_yawDeg;
    pkt.uwb_raw_m = uwbAbValid ? g_uwbSnap.peer_raw_m[1] : g_uwbSnap.raw_m;
    pkt.uwb_filt_m = uwbAbValid ? g_uwbSnap.peer_filt_m[1] : (uwbValid ? g_uwbSnap.filt_m : NAN);
    pkt.uwb_ant_delay = g_uwbSnap.antenna_delay;
    pkt.uwb_ac_filt_m = uwbAcValid ? g_uwbSnap.peer_filt_m[2] : NAN;
    pkt.uwb_bc_filt_m = uwbBcM;
    pkt.target_alt_m = OPT_FLOW_ALT_M;
    if (simOn) {
        for (int i = 0; i < 8; ++i) pkt.rc_ch[i] = g_rcSimCh[i];
        pkt.rc_ch[2] = 1000U; // hard safety: throttle zero
        pkt.rc_ch[6] = 1900U; // hard safety: E-stop engaged
    } else {
        pkt.rc_ch[0] = g_rcCh1Us;
        pkt.rc_ch[1] = g_rcCh2Us;
        pkt.rc_ch[2] = g_rcCh3Us;
        pkt.rc_ch[3] = g_rcCh4Us;
        pkt.rc_ch[4] = g_rcCh5Us;
        pkt.rc_ch[5] = g_rcCh6Us;
        pkt.rc_ch[6] = g_rcCh7Us;
        pkt.rc_ch[7] = g_rcCh8Us;
    }
    const bool localPosFresh = (g_lastLocalPosMs != 0) && (now - g_lastLocalPosMs <= 1000U);
    if (localPosFresh) {
        pkt.leader_pos_n_m = g_posNm;
        pkt.leader_pos_e_m = g_posEm;
        pkt.leader_pos_d_m = g_posDm;
        pkt.leader_pos_src = 1U;
    } else if (g_fcArmed || std::fabs(g_drPosNm) > 0.001f || std::fabs(g_drPosEm) > 0.001f) {
        pkt.leader_pos_n_m = g_drPosNm;
        pkt.leader_pos_e_m = g_drPosEm;
        pkt.leader_pos_d_m = -pkt.leader_z_m;
        pkt.leader_pos_src = 2U;
    } else {
        pkt.leader_pos_n_m = 0.0f;
        pkt.leader_pos_e_m = 0.0f;
        pkt.leader_pos_d_m = -pkt.leader_z_m;
        pkt.leader_pos_src = 0U;
    }
    sendEspNow(pkt);
}

static void tickFollowerSwarm(uint32_t now, bool fcAlive) {
    if (uwb_p2p::IS_LEADER) return;

    const bool rcFresh = (g_lastRcMs != 0) && (now - g_lastRcMs <= 600U);
    const bool followerEstop = rcFresh && validRc(g_rcCh7Us) && (g_rcCh7Us >= 1700U);
    const bool inGuided = (g_fcCustomMode == COPTER_MODE_GUIDED);
    const bool lidarFresh = (g_lastRangeMs != 0) && (now - g_lastRangeMs <= 600U);
    const bool armSyncAllowed = g_swarmEnable && fcAlive && inGuided &&
                                rcFresh && validRc(g_rcCh7Us) && !followerEstop;

    const bool linkFresh = g_hasLeaderRx && (now - g_leaderRxMs <= 500U);
    const bool leaderArmed = linkFresh && ((g_leaderRx.flags & dual_swarm::kLeaderArmed) != 0);
    const bool leaderEstop = linkFresh && ((g_leaderRx.flags & dual_swarm::kLeaderEstop) != 0);

    // Best available scalar UWB distances (NODE 6 = B, NODE 7 = C)
    const bool localAbValid = (g_uwbSnap.peer_ok_ms[0] != 0) && (now - g_uwbSnap.peer_ok_ms[0] <= 700U) &&
                              std::isfinite(g_uwbSnap.peer_filt_m[0]);
    const float localUwbA = localAbValid ? g_uwbSnap.peer_filt_m[0] : g_uwbSnap.filt_m;
    const bool localUwbValid = localAbValid || (g_uwbSnap.valid && (g_uwbSnap.last_ok_ms != 0) &&
                               (now - g_uwbSnap.last_ok_ms <= 700U) && std::isfinite(g_uwbSnap.filt_m));
    const float leaderEdgeM = (uwb_p2p::NODE == 7U) ? g_leaderRx.uwb_ac_filt_m : g_leaderRx.uwb_filt_m;
    const bool leaderUwbValid = linkFresh && std::isfinite(leaderEdgeM);
    const bool uwbValid = localUwbValid || leaderUwbValid;
    const float uwbDistM = localUwbValid ? localUwbA : (leaderUwbValid ? leaderEdgeM : NAN);

    // 3-drone triangle edges: d_AB, d_AC, d_BC
    const bool abOk = linkFresh && std::isfinite(g_leaderRx.uwb_filt_m);
    const bool acOk = linkFresh && std::isfinite(g_leaderRx.uwb_ac_filt_m);
    const bool localBcOk = (uwb_p2p::NODE == 6U)
        ? ((g_uwbSnap.peer_ok_ms[2] != 0) && (now - g_uwbSnap.peer_ok_ms[2] <= 700U) && std::isfinite(g_uwbSnap.peer_filt_m[2]))
        : ((g_uwbSnap.peer_ok_ms[1] != 0) && (now - g_uwbSnap.peer_ok_ms[1] <= 700U) && std::isfinite(g_uwbSnap.peer_filt_m[1]));
    const float localBcM = (uwb_p2p::NODE == 6U) ? g_uwbSnap.peer_filt_m[2] : g_uwbSnap.peer_filt_m[1];
    const float bcM = localBcOk ? localBcM : (linkFresh ? g_leaderRx.uwb_bc_filt_m : NAN);

    const float zB = lidarFresh ? getAbsLidarZ(true) : 0.0f;
    const float zA = linkFresh ? fmaxf(0.0f, fminf(3.5f, g_leaderRx.leader_z_m)) : 0.0f;

    float horizDistM = NAN;
    if (uwbValid) {
        const float dz = lidarFresh ? (zB - zA) : 0.0f;
        const float sq = (uwbDistM * uwbDistM) - (dz * dz);
        horizDistM = (sq > 0.0f) ? sqrtf(sq) : 0.0f;
    }
    g_horizDistM = horizDistM;

    if (uwbValid && std::isfinite(horizDistM)) {
        g_uwbHorizFiltM = std::isfinite(g_uwbHorizFiltM)
                              ? (0.96f * g_uwbHorizFiltM + 0.04f * horizDistM)
                              : horizDistM;
    }
    if (acOk) {
        g_uwbAcFiltM = std::isfinite(g_uwbAcFiltM) ? (0.96f * g_uwbAcFiltM + 0.04f * g_leaderRx.uwb_ac_filt_m)
                                                   : g_leaderRx.uwb_ac_filt_m;
    }
    if (std::isfinite(bcM)) {
        g_uwbBcFiltM = std::isfinite(g_uwbBcFiltM) ? (0.96f * g_uwbBcFiltM + 0.04f * bcM) : bcM;
    }

    // Synchronized RC Relay (default ON) vs GUIDED Velocity-Mirror Mode
    if (g_rcRelayMode) {
        if (g_swarmEnable && fcAlive && linkFresh &&
            ((g_leaderRx.flags & dual_swarm::kLeaderRcFresh) != 0) &&
            validRc(g_leaderRx.rc_ch[0]) && validRc(g_leaderRx.rc_ch[2])) {
            g_everHadRcSync = true;
            g_guardState = updateGuardHysteresis(g_guardState, uwbValid, horizDistM, now);
            if (now - g_lastRcOvrTxMs >= 20U) {
                g_lastRcOvrTxMs = now;
                for (int i = 0; i < 8; ++i) g_rcApplied[i] = g_leaderRx.rc_ch[i];
                // Clamp XY/yaw only when armed so disarmed bench checks & yaw arming work even < stop_m.
                float xyScale = 1.0f;
                if (g_fcArmed) {
                    if (g_guardState == static_cast<uint8_t>(dual_swarm::GuardState::HardHold)) {
                        xyScale = 0.0f;
                    } else if (g_guardState == static_cast<uint8_t>(dual_swarm::GuardState::SoftDecel)) {
                        xyScale = 0.50f;
                    }
                }
                const float yawScale =
                    (g_fcArmed && g_guardState == static_cast<uint8_t>(dual_swarm::GuardState::HardHold))
                        ? 0.0f
                        : 1.0f;
                g_rcApplied[0] = filterRcStick(g_leaderRx.rc_ch[0], 1510U, kRcDeadbandUs, xyScale);
                g_rcApplied[1] = filterRcStick(g_leaderRx.rc_ch[1], 1505U, kRcDeadbandUs, xyScale);
                g_rcApplied[3] = filterRcStick(g_leaderRx.rc_ch[3], 1515U, kRcDeadbandUs, yawScale);

                const uint16_t rawCh1 = g_leaderRx.rc_ch[0];
                const uint16_t rawCh2 = g_leaderRx.rc_ch[1];
                const uint16_t rawCh3 = g_leaderRx.rc_ch[2];
                const bool pilotDescending = validRc(rawCh3) && (rawCh3 < 1380U);
                const bool landSwitch = validRc(g_leaderRx.rc_ch[4]) && (g_leaderRx.rc_ch[4] <= 1230U);
                const bool estopSwitch = validRc(g_leaderRx.rc_ch[6]) && (g_leaderRx.rc_ch[6] >= 1700U);
                const bool pilotRollStick =
                    validRc(rawCh1) && (std::abs(static_cast<int>(rawCh1) - 1510) > 45);
                const bool pilotPitchStick =
                    validRc(rawCh2) && (std::abs(static_cast<int>(rawCh2) - 1505) > 45);
                const bool pilotYawStick =
                    validRc(g_leaderRx.rc_ch[3]) && (std::abs(static_cast<int>(g_leaderRx.rc_ch[3]) - 1515) > 45);

                if (!g_fcArmed) {
                    g_leaderArmedSeen = false;
                    g_triBaseLatched = false;
                    g_ch8MovedThisFlight = false;
                    g_sepFaultLatched = false;
                    g_sepCheckStartMs = 0U;
                } else if (leaderArmed) {
                    g_leaderArmedSeen = true;
                }
                const bool leaderInLand = linkFresh && (g_leaderRx.leader_mode == COPTER_MODE_LAND);
                const bool leaderDisarmedAfterAir = g_fcArmed && g_leaderArmedSeen && linkFresh && !leaderArmed;
                const bool forceFollowerLand = g_fcArmed && (leaderInLand || leaderDisarmedAfterAir);

                // A) 50 Hz Height Lock (zB -> zA, clears ArduCopter +/-100 us throttle deadband)
                const bool altLockAllowed = g_fcArmed && leaderArmed && !forceFollowerLand && lidarFresh &&
                                            zA >= 0.12f &&
                                            !pilotDescending && !landSwitch && !estopSwitch;
                if (altLockAllowed) {
                    const float rawErrZ = zA - zB;
                    g_errZFiltM = g_altHoldActive ? (0.85f * g_errZFiltM + 0.15f * rawErrZ) : rawErrZ;
                    if (!g_altHoldActive) {
                        g_altCh3OutUs = static_cast<float>(rawCh3);
                    }
                    g_altHoldActive = true;
                    float targetCh3 = 1515.0f;
                    if (rawCh3 >= 1380U && rawCh3 <= 1620U) {
                        if (std::fabs(g_errZFiltM) <= ALT_DEADBAND_M) {
                            targetCh3 = 1515.0f;
                        } else {
                            const float effErr = (g_errZFiltM > 0.0f)
                                                     ? (g_errZFiltM - ALT_DEADBAND_M)
                                                     : (g_errZFiltM + ALT_DEADBAND_M);
                            const float vz = fmaxf(-ALT_MAX_VEL_MS, fminf(ALT_MAX_VEL_MS, ALT_KP_VEL * effErr));
                            const float offsetUs = 115.0f + (std::fabs(vz) / ALT_MAX_VEL_MS) * 185.0f;
                            targetCh3 = (vz >= 0.0f) ? (1515.0f + offsetUs) : (1515.0f - offsetUs);
                        }
                    } else {
                        const float climbTrim = fmaxf(-160.0f, fminf(160.0f, g_errZFiltM * 300.0f));
                        targetCh3 = fmaxf(1515.0f, fminf(1925.0f, static_cast<float>(rawCh3) + climbTrim));
                    }
                    g_altCh3OutUs = slewToward(g_altCh3OutUs, targetCh3, ALT_SLEW_US_TICK);
                    g_rcApplied[2] =
                        static_cast<uint16_t>(lroundf(fmaxf(1105.0f, fminf(1925.0f, g_altCh3OutUs))));
                } else {
                    g_altHoldActive = false;
                    g_errZFiltM = 0.0f;
                    g_altCh3OutUs = static_cast<float>(rawCh3);
                }

                // B) Gentle 50 Hz UWB Formation Lock (PERMANENT LOCKED GEOMETRY 2026-12-27):
                //    - 3-drone equilateral 1.00 m triangle: C (NODE 7) front apex, A (NODE 5) right-rear, B (NODE 6) left-rear
                //      Reference frame centered on A (NODE 5):
                //        B* = (0.000, -TARGET_TRI_M), C* = (+0.866025*TARGET_TRI_M, -0.500*TARGET_TRI_M)
                //    - 2-drone fallback -> both B & C sit left (-E) of A at TARGET_SEP_M
                const bool sepLockAllowed = g_uwbTrimEnable && g_fcArmed && leaderArmed && !forceFollowerLand &&
                                            !g_sepFaultLatched && lidarFresh && zB >= 0.30f &&
                                            uwbValid && std::isfinite(g_uwbHorizFiltM) &&
                                            !pilotRollStick && !pilotPitchStick && !pilotYawStick && !landSwitch && !estopSwitch;
                float targetRollTrim = 0.0f;
                float targetPitchTrim = 0.0f;
                if (sepLockAllowed) {
                    const bool peerCFresh = (g_vrbPeerRxMs[0] != 0U) && (now - g_vrbPeerRxMs[0] <= 600U) &&
                                            ((g_vrbPeers[0].flags & dual_swarm::kPeerLidarOk) != 0U);
                    const bool peerBFresh = (g_vrbPeerRxMs[2] != 0U) && (now - g_vrbPeerRxMs[2] <= 600U) &&
                                            ((g_vrbPeers[2].flags & dual_swarm::kPeerLidarOk) != 0U);
                    const float zA0 = fmaxf(0.0f, zA - g_lidarZeroM);
                    const float zSelf0 = fmaxf(0.0f, zB - g_lidarZeroM);
                    const float zC = (uwb_p2p::NODE == 7U) ? zSelf0 : (peerCFresh ? g_vrbPeers[0].z_corr_m : zSelf0);
                    const bool zCOk = (uwb_p2p::NODE == 7U) ? lidarFresh : peerCFresh;
                    const float zB0 = (uwb_p2p::NODE == 6U) ? zSelf0 : (peerBFresh ? g_vrbPeers[2].z_corr_m : zSelf0);
                    const bool zBOk = (uwb_p2p::NODE == 6U) ? lidarFresh : peerBFresh;
                    const float hAB = (uwb_p2p::NODE == 6U) ? g_uwbHorizFiltM
                                                            : vrb::projectSlantEdgeToHoriz(g_leaderRx.uwb_filt_m, zA0, linkFresh, zB0, zBOk);
                    const float hAC = (uwb_p2p::NODE == 7U) ? g_uwbHorizFiltM
                                                            : vrb::projectSlantEdgeToHoriz(g_uwbAcFiltM, zA0, linkFresh, zC, zCOk);
                    const float hBC = vrb::projectSlantEdgeToHoriz(g_uwbBcFiltM, zB0, zBOk, zC, zCOk);
                    const bool heightDesync = (std::fabs(zA - zB) > 0.45f) ||
                                              (zCOk && std::fabs(zA0 - zC) > 0.45f);
                    const bool triValid = (g_leaderRx.formation_mode == 1U) &&
                                          std::isfinite(hAB) && hAB > 0.25f &&
                                          std::isfinite(hAC) && hAC > 0.25f &&
                                          std::isfinite(hBC) && hBC > 0.25f;
                    if (triValid) {
                        if (!g_triBaseLatched) {
                            const float measL = (hAB + hAC + hBC) / 3.0f;
                            g_triBaseLM = vrb::clampf(measL, vrb::kLMin, vrb::kLMax);
                            g_triTargetSmoothM = g_triBaseLM;
                            g_ch8AtLatchUs = validRc(g_leaderRx.rc_ch[7]) ? g_leaderRx.rc_ch[7] : 965U;
                            g_ch8MovedThisFlight = false;
                            g_triBaseLatched = true;
                        }
                        float rawTargetTriM = g_triBaseLM;
                        if (validRc(g_leaderRx.rc_ch[7])) {
                            if (!g_ch8MovedThisFlight &&
                                std::abs(static_cast<int>(g_leaderRx.rc_ch[7]) - static_cast<int>(g_ch8AtLatchUs)) >= 40) {
                                g_ch8MovedThisFlight = true;
                            }
                            if (g_ch8MovedThisFlight) {
                                const float dL = (static_cast<float>(static_cast<int>(g_leaderRx.rc_ch[7]) -
                                                                     static_cast<int>(g_ch8AtLatchUs)) / 1100.0f) * 0.85f;
                                rawTargetTriM = vrb::clampf(g_triBaseLM + dL, vrb::kLMin, vrb::kLMax);
                            }
                        }
                        g_triTargetSmoothM = slewToward(g_triTargetSmoothM, rawTargetTriM, 0.006f); // 0.30 m/s smooth ramp at 50 Hz
                        const float targetTriM = g_triTargetSmoothM;
                        const float cosA = fmaxf(-0.98f, fminf(0.98f,
                            (hAB * hAB + hAC * hAC - hBC * hBC) / (2.0f * hAB * hAC)));
                        const float alpha = acosf(cosA);
                        float errN = 0.0f;
                        float errE = 0.0f;
                        if (uwb_p2p::NODE == 7U) {
                            // C (Front Apex, forward-left of A): A->B is -E, A->C is angle alpha forward from -E
                            const float nPos = hAC * sinf(alpha);
                            const float ePos = -hAC * cosf(alpha);
                            errN = 0.866025f * targetTriM - nPos;
                            errE = -0.500f * targetTriM - ePos;
                        } else {
                            // B (Left-Rear, left of A along -E)
                            const float ePos = -hAB;
                            errN = 0.0f;
                            errE = -targetTriM - ePos; // hAB - targetTriM: <0 too close -> -Roll left away from A
                        }
                        const float errNorm = sqrtf(errN * errN + errE * errE);
                        if (!g_sepTrimActive && errNorm > SEP_ENGAGE_BAND_M) {
                            g_sepTrimActive = true;
                        } else if (g_sepTrimActive && errNorm < SEP_RELEASE_BAND_M) {
                            g_sepTrimActive = false;
                        }
                        if (!g_sepTrimActive) {
                            g_sepCheckStartMs = 0U;
                        } else {
                            if (g_sepCheckStartMs == 0U) {
                                g_sepCheckStartMs = now;
                                g_sepCheckStartErrM = errNorm;
                            } else if (now - g_sepCheckStartMs >= 2000U) {
                                if (errNorm > g_sepCheckStartErrM + 0.12f) {
                                    g_sepFaultLatched = true;
                                    g_sepTrimActive = false;
                                    targetRollTrim = 0.0f;
                                    targetPitchTrim = 0.0f;
                                    g_sepCheckStartMs = 0U;
                                } else {
                                    g_sepCheckStartMs = now;
                                    g_sepCheckStartErrM = errNorm;
                                }
                            }
                        }
                        if (g_sepTrimActive && errNorm > 1e-4f) {
                            const float effNorm = fmaxf(0.0f, errNorm - SEP_RELEASE_BAND_M);
                            const float outMag = fminf(SEP_MAX_OUTWARD_US, SEP_DZ_CLEAR_US + SEP_KP_OUTWARD_US_PER_M * effNorm);
                            const float inMag = fminf(SEP_MAX_INWARD_US, SEP_DZ_CLEAR_US + SEP_KP_INWARD_US_PER_M * effNorm);
                            const float rawRoll = (errE / errNorm);
                            targetRollTrim = (rawRoll < 0.0f ? outMag : inMag) * rawRoll;
                            // CH2 < 1505 tilts Pitch nose-down -> +N forward (outward for front apex C)
                            const float rawPitch = -(errN / errNorm);
                            targetPitchTrim = (rawPitch < 0.0f ? outMag : inMag) * rawPitch;
                        }
                    } else if (g_leaderRx.formation_mode == 0U) {
                        // Both B (NODE 6) and C (NODE 7) sit to the left (-E) of A (NODE 5)
                        const float sideSign = -1.0f;
                        const float errD = TARGET_SEP_M - g_uwbHorizFiltM; // >0 too close -> away from A (-E)
                        if (!g_sepTrimActive && std::fabs(errD) > SEP_ENGAGE_BAND_M) {
                            g_sepTrimActive = true;
                        } else if (g_sepTrimActive && std::fabs(errD) < SEP_RELEASE_BAND_M) {
                            g_sepTrimActive = false;
                        }
                        if (g_sepTrimActive) {
                            const float effD = fmaxf(0.0f, std::fabs(errD) - SEP_RELEASE_BAND_M);
                            const float magUs = fminf(SEP_MAX_ROLL_US, SEP_DZ_CLEAR_US + SEP_KP_US_PER_M * effD);
                            targetRollTrim = sideSign * ((errD >= 0.0f) ? magUs : -magUs);
                        }
                    } else {
                        // In 3-drone mode, if triangle UWB drops briefly, hold 0 trim so LOITER stays locked on tile.
                        g_sepTrimActive = false;
                    }
                    const bool anyEdgeTooClose = (hAB <= vrb::kStopSepM) ||
                                                 (std::isfinite(hAC) && hAC <= vrb::kStopSepM) ||
                                                 (std::isfinite(hBC) && hBC <= vrb::kStopSepM);
                    if (heightDesync || anyEdgeTooClose) {
                        // Suppress inward trim during large height desync or whenever any edge <= 0.88 m
                        if (targetRollTrim > 0.0f) targetRollTrim = 0.0f;
                        if (uwb_p2p::NODE == 7U && targetPitchTrim > 0.0f) targetPitchTrim = 0.0f;
                    }
                    if (g_guardState == static_cast<uint8_t>(dual_swarm::GuardState::HardHold)) {
                        // Block motion toward A (+Roll) for both B and C, and block backward (+Pitch) for front apex C.
                        if (targetRollTrim > 0.0f) {
                            targetRollTrim = 0.0f;
                        }
                        if (uwb_p2p::NODE == 7U && targetPitchTrim > 0.0f) {
                            targetPitchTrim = 0.0f;
                        }
                    }
                } else {
                    g_sepTrimActive = false;
                }
                g_sepRollTrimUs = slewToward(g_sepRollTrimUs, targetRollTrim, SEP_SLEW_US_TICK);
                g_sepPitchTrimUs = slewToward(g_sepPitchTrimUs, targetPitchTrim, SEP_SLEW_US_TICK);
                if (g_fcArmed && std::fabs(g_sepRollTrimUs) >= 1.0f) {
                    int out1 = static_cast<int>(g_rcApplied[0]) + static_cast<int>(lroundf(g_sepRollTrimUs));
                    if (out1 < 1105) out1 = 1105;
                    if (out1 > 1925) out1 = 1925;
                    g_rcApplied[0] = static_cast<uint16_t>(out1);
                }
                if (g_fcArmed && std::fabs(g_sepPitchTrimUs) >= 1.0f) {
                    int out2 = static_cast<int>(g_rcApplied[1]) + static_cast<int>(lroundf(g_sepPitchTrimUs));
                    if (out2 < 1105) out2 = 1105;
                    if (out2 > 1925) out2 = 1925;
                    g_rcApplied[1] = static_cast<uint16_t>(out2);
                }

                // Indoor 2.00 m LiDAR ceiling guard on raw absolute LiDAR zB.
                if (g_fcArmed && lidarFresh && zB >= MAX_INDOOR_CEILING_M && g_rcApplied[2] > 1515U) {
                    g_rcApplied[2] = 1515U;
                }
                if (forceFollowerLand && !estopSwitch) {
                    g_rcApplied[0] = 1510U;
                    g_rcApplied[1] = 1505U;
                    g_rcApplied[2] = pilotDescending ? rawCh3 : 1515U;
                    g_rcApplied[3] = 1515U;
                    g_rcApplied[4] = 965U; // Force CH5 Pos 1 = LAND so follower never hangs at 0.30 m when Leader lands/disarms
                }
                // 5 s optical-flow loss auto-LAND failsafe latch on followers
                if (g_flowFsLand && g_fcArmed) {
                    g_rcApplied[4] = 965U; // Force CH5 Pos 1 = LAND
                }
                if (sendRcChannelsOverride(g_rcApplied)) {
                    ++g_rcOvrTxCnt;
                }
            }
        } else if (g_swarmEnable && fcAlive && g_everHadRcSync && !linkFresh) {
            g_guardState = static_cast<uint8_t>(dual_swarm::GuardState::StaleHold);
            if (g_fcArmed && (now - g_leaderRxMs > 1000U) && (now - g_lastRcOvrTxMs >= 50U)) {
                g_lastRcOvrTxMs = now;
                // Safe LAND failsafe: centered sticks + CH5 Pos 1 (965 us = LAND)
                const uint16_t safeFs[8] = {1510U, 1505U, 1500U, 1515U, 965U, 965U, 1000U, 1500U};
                memcpy(g_rcApplied, safeFs, sizeof(safeFs));
                if (sendRcChannelsOverride(safeFs)) {
                    ++g_rcOvrTxCnt;
                }
            } else if (!g_fcArmed) {
                const uint16_t rel[8] = {0, 0, 0, 0, 0, 0, 0, 0};
                memset(g_rcApplied, 0, sizeof(g_rcApplied));
                sendRcChannelsOverride(rel);
                g_everHadRcSync = false;
            }
        } else {
            if (g_everHadRcSync && !g_fcArmed) {
                const uint16_t rel[8] = {0, 0, 0, 0, 0, 0, 0, 0};
                memset(g_rcApplied, 0, sizeof(g_rcApplied));
                sendRcChannelsOverride(rel);
                g_everHadRcSync = false;
            }
            g_guardState = linkFresh ? static_cast<uint8_t>(dual_swarm::GuardState::Track)
                                     : static_cast<uint8_t>(dual_swarm::GuardState::StaleHold);
        }
        g_prevLeaderArmed = false;
        g_armLatchedForCycle = false;
        g_guidedTakeoffDone = false;
        g_lastTakeoffCmdMs = 0;
    } else {
    // Synchronized Arm / Disarm / Land management
    if (linkFresh) {
        g_staleLandTriggered = false;
        if (!g_prevLeaderArmed && leaderArmed && !leaderEstop && armSyncAllowed && !g_fcArmed) {
            g_armLatchedForCycle = true;
        }
        if (!leaderArmed || leaderEstop || !armSyncAllowed) {
            g_armLatchedForCycle = false;
        }

        if (g_armLatchedForCycle && !g_fcArmed && (now - g_lastArmCmdMs >= 1500U)) {
            g_lastArmCmdMs = now;
            sendCommandLong(MAV_CMD_ARM_DISARM, 1.0f, 0.0f);
        }

        if (g_fcArmed && g_swarmEnable && fcAlive && inGuided && !followerEstop &&
            ((g_prevLeaderArmed && !leaderArmed) || leaderEstop)) {
            if (lidarFresh && g_rangeM > 0.25f) {
                if (now - g_lastLandCmdMs >= 1000U) {
                    g_lastLandCmdMs = now;
                    sendCommandLong(MAV_CMD_DO_SET_MODE, static_cast<float>(MAV_MODE_CUSTOM_FLAG),
                                    static_cast<float>(COPTER_MODE_LAND));
                }
            } else if (now - g_lastArmCmdMs >= 1000U) {
                g_lastArmCmdMs = now;
                sendCommandLong(MAV_CMD_ARM_DISARM, 0.0f, 0.0f);
            }
        }
        g_prevLeaderArmed = leaderArmed;
    } else if (!g_hasLeaderRx || (now - g_leaderRxMs > 3000U)) {
        g_prevLeaderArmed = false;
        g_armLatchedForCycle = false;
    }

    // Determine velocity command + scalar UWB separation safety guard
    float outVx = 0.0f, outVy = 0.0f, outVz = 0.0f, outYawRate = 0.0f;
    uint8_t guard = static_cast<uint8_t>(dual_swarm::GuardState::Track);

    if (!linkFresh) {
        guard = static_cast<uint8_t>(dual_swarm::GuardState::StaleHold);
        if (g_hasLeaderRx && (now - g_leaderRxMs > 3000U) &&
            g_swarmEnable && fcAlive && g_fcArmed && inGuided && !followerEstop &&
            !g_staleLandTriggered && (now - g_lastLandCmdMs >= 1500U)) {
            g_lastLandCmdMs = now;
            g_staleLandTriggered = true;
            sendCommandLong(MAV_CMD_DO_SET_MODE, static_cast<float>(MAV_MODE_CUSTOM_FLAG),
                            static_cast<float>(COPTER_MODE_LAND));
        }
    } else if (!leaderArmed || leaderEstop) {
        guard = updateGuardHysteresis(g_guardState, uwbValid, horizDistM, now);
        outVx = outVy = outVz = outYawRate = 0.0f;
    } else {
        guard = updateGuardHysteresis(g_guardState, uwbValid, horizDistM, now);
        if (guard == static_cast<uint8_t>(dual_swarm::GuardState::HardHold)) {
            outVx = 0.0f;
            outVy = 0.0f;
            outYawRate = 0.0f;
            outVz = fmaxf(-0.30f, fminf(0.30f, g_leaderRx.cmd_vz_ms));
        } else if (guard == static_cast<uint8_t>(dual_swarm::GuardState::SoftDecel)) {
            const float denom = fmaxf(0.05f, g_warnSepM - g_stopSepM);
            const float scale = fminf(0.50f, fmaxf(0.0f, (horizDistM - g_stopSepM) / denom));
            outVx = g_leaderRx.cmd_vx_ms * scale;
            outVy = g_leaderRx.cmd_vy_ms * scale;
            outVz = g_leaderRx.cmd_vz_ms;
            outYawRate = g_leaderRx.cmd_yaw_rate_rads;
        } else {
            outVx = g_leaderRx.cmd_vx_ms;
            outVy = g_leaderRx.cmd_vy_ms;
            outVz = g_leaderRx.cmd_vz_ms;
            outYawRate = g_leaderRx.cmd_yaw_rate_rads;
        }
    }
    g_guardState = guard;

    // Track GUIDED takeoff state: ArduCopter ignores BODY_OFFSET_NED velocity targets on the ground until NAV_TAKEOFF.
    if (!g_fcArmed || !inGuided) {
        g_guidedTakeoffDone = false;
        g_lastTakeoffCmdMs = 0;
    } else if (lidarFresh && g_rangeM >= 0.45f) {
        g_guidedTakeoffDone = true;
    }

    // Trigger MAV_CMD_NAV_TAKEOFF (0.70 m) once Leader A commands climb or reaches >= 0.35 m
    if (g_swarmEnable && fcAlive && g_fcArmed && inGuided && !followerEstop &&
        !g_guidedTakeoffDone && linkFresh && leaderArmed && !leaderEstop &&
        (g_leaderRx.cmd_vz_ms < -0.10f || g_leaderRx.leader_z_m >= 0.35f) &&
        (g_lastTakeoffCmdMs == 0 || (now - g_lastTakeoffCmdMs >= 2000U))) {
        g_lastTakeoffCmdMs = now;
        sendCommandLong(MAV_CMD_NAV_TAKEOFF, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.70f);
    }

    // 10 Hz GUIDED BODY_OFFSET_NED setpoint TX only after NAV_TAKEOFF clears ground (g_guidedTakeoffDone)
    if (g_swarmEnable && fcAlive && g_fcArmed && inGuided && !followerEstop &&
        g_guidedTakeoffDone && (now - g_lastGuidedTxMs >= 100U)) {
        // Indoor ceiling guard: block climb command if LiDAR already >= MAX_INDOOR_CEILING_M (2.00 m)
        if (lidarFresh && g_rangeM >= MAX_INDOOR_CEILING_M && outVz < 0.0f) {
            outVz = 0.0f;
        }
        mavlink_message_t spMsg;
        mavlink_msg_set_position_target_local_ned_pack(
            g_fcSysId, MAV_COMP_COMPANION, &spMsg,
            now, g_fcSysId, MAV_COMP_AUTOPILOT,
            MAV_FRAME_BODY_OFFSET_NED, BODY_VEL_YAWRATE_MASK,
            0.0f, 0.0f, 0.0f, outVx, outVy, outVz,
            0.0f, 0.0f, 0.0f, 0.0f, outYawRate
        );
        if (sendMav(spMsg)) {
            ++g_guidedTxCnt;
            g_lastGuidedTxMs = now;
        }
    }
    } // end !g_rcRelayMode

    // 10 Hz Follower reply packet over ESP-NOW
    if (now - g_lastReplyTxMs >= 100U) {
        g_lastReplyTxMs = now;
        uint8_t rflags = 0;
        if (g_fcArmed) rflags |= dual_swarm::kFollowerArmed;
        if (followerEstop) rflags |= dual_swarm::kFollowerEstop;
        if (inGuided) rflags |= dual_swarm::kFollowerGuided;
        if (g_swarmEnable && fcAlive && (g_rcRelayMode || inGuided) && !followerEstop) {
            rflags |= dual_swarm::kFollowerSwarmActive;
        }
        if (g_uwbSnap.chip_ready) rflags |= dual_swarm::kFollowerUwbOk;
        if (localUwbValid) rflags |= dual_swarm::kFollowerUwbValid;
        if (lidarFresh) rflags |= dual_swarm::kFollowerLidarOk;
        if (g_rcRelayMode && g_everHadRcSync && linkFresh) {
            rflags |= dual_swarm::kFollowerRcRelayActive;
        }

        dual_swarm::DualSwarmReplyPkt rp{};
        dual_swarm::initHeader(rp.hdr, dual_swarm::MsgType::FollowerReply, uwb_p2p::NODE);
        rp.seq = ++g_replySeq;
        rp.uptime_ms = now;
        rp.follower_fc_sysid = g_fcSysId;
        rp.follower_mode = static_cast<uint8_t>(g_fcCustomMode & 0xFFU);
        rp.flags = rflags;
        rp.guard_state = g_guardState;
        rp.lidar_m = lidarFresh ? zB : NAN;
        rp.uwb_filt_m = uwbDistM;
        rp.horiz_dist_m = horizDistM;
        rp.uwb_ant_delay = g_uwbSnap.antenna_delay;
        rp.uwb_peer_c_m = localBcOk ? localBcM : NAN;
        CamStats cstReply{};
        if (g_statsQueue) xQueuePeek(g_statsQueue, &cstReply, 0);
        rp.cam_ok = (strcmp(cstReply.state, "running") == 0) ? 1U : 0U;
        rp.flow_qual = static_cast<uint8_t>(cstReply.quality > 255U ? 255U : cstReply.quality);
        rp.guided_tx_cnt = g_guidedTxCnt;
        const bool localPosFresh = (g_lastLocalPosMs != 0) && (now - g_lastLocalPosMs <= 1000U);
        if (localPosFresh) {
            rp.follower_pos_n_m = g_posNm;
            rp.follower_pos_e_m = g_posEm;
            rp.follower_pos_d_m = g_posDm;
            rp.follower_pos_src = 1U;
        } else if (g_fcArmed || std::fabs(g_drPosNm) > 0.001f || std::fabs(g_drPosEm) > 0.001f) {
            rp.follower_pos_n_m = g_drPosNm;
            rp.follower_pos_e_m = g_drPosEm;
            rp.follower_pos_d_m = -(lidarFresh ? g_rangeM : 0.0f);
            rp.follower_pos_src = 2U;
        } else {
            rp.follower_pos_n_m = 0.0f;
            rp.follower_pos_e_m = 0.0f;
            rp.follower_pos_d_m = -(lidarFresh ? g_rangeM : 0.0f);
            rp.follower_pos_src = 0U;
        }
        rp.follower_yaw_deg = g_visYawValid ? (g_visYawRad * RAD_TO_DEG) : g_yawDeg;
        rp.rc_ovr_tx_cnt = g_rcOvrTxCnt;
        const uint16_t fcEcho[8] = {g_rcCh1Us, g_rcCh2Us, g_rcCh3Us, g_rcCh4Us,
                                    g_rcCh5Us, g_rcCh6Us, g_rcCh7Us, g_rcCh8Us};
        for (int i = 0; i < 8; ++i) rp.rc_echo[i] = rcFresh ? fcEcho[i] : 0U;
        sendEspNow(rp);
    }
}

// ============================================================================
// LED, JSON Status Telemetry & USB Commands
// ============================================================================

static void tickLed(uint32_t now) {
    if (uwb_p2p::isDiagBusy()) {
        digitalWrite(LED_BUILTIN, HIGH);
        return;
    }
    CamStats st{};
    if (g_statsQueue) xQueuePeek(g_statsQueue, &st, 0);
    const bool camOk = strcmp(st.state, "running") == 0;
    const bool fcAlive = (g_fcSysId != 0) && (now - g_lastHbMs <= 2500U);

    bool ledOn = false;
    if (!camOk) {
        ledOn = ((now / 150U) % 2U) == 0;
    } else if (fcAlive && g_uwbSnap.chip_ready) {
        ledOn = true;
    } else {
        const uint32_t phase = now % 1600U;
        ledOn = (phase < 120U) || (phase >= 260U && phase < 380U);
    }
    digitalWrite(LED_BUILTIN, ledOn ? LOW : HIGH);
}

static void jsonFloat(char* out, size_t n, float v, int dec = 3) {
    if (std::isfinite(v)) {
        char fmt[8];
        snprintf(fmt, sizeof(fmt), "%%.%df", dec);
        snprintf(out, n, fmt, v);
    } else {
        strncpy(out, "null", n - 1);
        out[n - 1] = '\0';
    }
}

static void printStatusJson() {
    if (!Serial || Serial.availableForWrite() < 128) return;
    CamStats st{};
    if (g_statsQueue) xQueuePeek(g_statsQueue, &st, 0);
    const uint32_t now = millis();
    const uint32_t peerAgeMs = uwb_p2p::IS_LEADER
        ? (g_hasFollowerRx ? (now - g_followerRxMs) : 999999UL)
        : (g_hasLeaderRx ? (now - g_leaderRxMs) : 999999UL);

    char rawS[20], filtS[20], ddbS[20], hS[20], tempS[20];
    jsonFloat(rawS, sizeof(rawS), g_uwbSnap.raw_m, 3);
    jsonFloat(filtS, sizeof(filtS), g_uwbSnap.filt_m, 3);
    jsonFloat(ddbS, sizeof(ddbS), g_uwbSnap.delta_db, 1);
    jsonFloat(hS, sizeof(hS), g_horizDistM, 3);
    jsonFloat(tempS, sizeof(tempS), g_chipTempC, 1);

    const bool localPosFresh = (g_lastLocalPosMs != 0) && (now - g_lastLocalPosMs <= 1000U);
    float myN = 0.0f, myE = 0.0f, myD = 0.0f;
    uint8_t myPosSrc = 0U;
    if (localPosFresh) {
        myN = g_posNm; myE = g_posEm; myD = g_posDm; myPosSrc = 1U;
    } else if (g_fcArmed || std::fabs(g_drPosNm) > 0.001f || std::fabs(g_drPosEm) > 0.001f) {
        myN = g_drPosNm; myE = g_drPosEm;
        myD = -(FLOW_NO_LIDAR ? g_baroRelZm : g_rangeM);
        myPosSrc = 2U;
    } else {
        myD = -(FLOW_NO_LIDAR ? g_baroRelZm : g_rangeM);
    }

    float pN = 0.0f, pE = 0.0f, pD = 0.0f, pYaw = 0.0f;
    uint8_t pPosSrc = 0U;
    uint32_t pRcOvr = 0U;
    uint16_t pRc[4] = {};
    if (uwb_p2p::IS_LEADER && g_hasFollowerRx) {
        pN = g_followerRx.follower_pos_n_m;
        pE = g_followerRx.follower_pos_e_m;
        pD = g_followerRx.follower_pos_d_m;
        pYaw = g_followerRx.follower_yaw_deg;
        pPosSrc = g_followerRx.follower_pos_src;
        pRcOvr = g_followerRx.rc_ovr_tx_cnt;
        for (int i = 0; i < 4; ++i) pRc[i] = g_followerRx.rc_echo[i];
    } else if (!uwb_p2p::IS_LEADER && g_hasLeaderRx) {
        pN = g_leaderRx.leader_pos_n_m;
        pE = g_leaderRx.leader_pos_e_m;
        pD = g_leaderRx.leader_pos_d_m;
        pYaw = g_leaderRx.leader_yaw_deg;
        pPosSrc = g_leaderRx.leader_pos_src;
        for (int i = 0; i < 4; ++i) pRc[i] = g_leaderRx.rc_ch[i];
    }

    const uint16_t rc8[8] = {
        (!uwb_p2p::IS_LEADER && g_rcRelayMode && g_everHadRcSync) ? g_rcApplied[0] : g_rcCh1Us,
        (!uwb_p2p::IS_LEADER && g_rcRelayMode && g_everHadRcSync) ? g_rcApplied[1] : g_rcCh2Us,
        (!uwb_p2p::IS_LEADER && g_rcRelayMode && g_everHadRcSync) ? g_rcApplied[2] : g_rcCh3Us,
        (!uwb_p2p::IS_LEADER && g_rcRelayMode && g_everHadRcSync) ? g_rcApplied[3] : g_rcCh4Us,
        (!uwb_p2p::IS_LEADER && g_rcRelayMode && g_everHadRcSync) ? g_rcApplied[4] : g_rcCh5Us,
        (!uwb_p2p::IS_LEADER && g_rcRelayMode && g_everHadRcSync) ? g_rcApplied[5] : g_rcCh6Us,
        (!uwb_p2p::IS_LEADER && g_rcRelayMode && g_everHadRcSync) ? g_rcApplied[6] : g_rcCh7Us,
        (!uwb_p2p::IS_LEADER && g_rcRelayMode && g_everHadRcSync) ? g_rcApplied[7] : g_rcCh8Us,
    };

    uint8_t wifiCh = 0;
    wifi_second_chan_t wifiSec = WIFI_SECOND_CHAN_NONE;
    esp_wifi_get_channel(&wifiCh, &wifiSec);

    char buf[1536];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"dual_swarm\",\"role\":\"%s\",\"uwb_node\":%u,\"lidar\":%s,"
             "\"cam\":\"%s\",\"qual\":%u,\"fc_sys\":%u,\"armed\":%s,\"fc_mode\":%lu,"
             "\"flow_sent\":%lu,\"vis_sent\":%lu,\"vis_valid\":%s,\"vis_yaw_d\":%.2f,"
             "\"uwb_ok\":%s,\"uwb_id\":\"0x%08lX\",\"uwb_stage\":\"%s\",\"ant_delay\":%u,\"ant_src\":\"%s\","
             "\"uwb_ok_cnt\":%lu,\"uwb_rej_cnt\":%lu,\"uwb_rej\":\"%s\","
             "\"uwb_valid\":%s,\"uwb_raw_m\":%s,\"uwb_filt_m\":%s,\"uwb_delta_db\":%s,"
             "\"horiz_m\":%s,\"guard\":\"%s\",\"warn_m\":%.2f,\"stop_m\":%.2f,"
             "\"esp_ok\":%s,\"wifi_ch\":%u,\"mac\":\"%s\",\"esp_tx\":%lu,\"esp_rx\":%lu,\"esp_tx_cb\":[%lu,%lu],\"esp_rx_dbg\":[%lu,%lu,%lu,%u],\"peer_age_ms\":%lu,"
             "\"swarm_en\":%s,\"relay_mode\":%s,\"guided_tx\":%lu,\"rc_ovr_tx\":%lu,"
             "\"rc\":[%u,%u,%u,%u],\"rc8\":[%u,%u,%u,%u,%u,%u,%u,%u],"
             "\"rc_cnt\":%lu,\"rc_age_ms\":%lu,\"fc_rc8\":[%u,%u,%u,%u,%u,%u,%u,%u],"
             "\"pos_src\":%u,\"pos_ned\":[%.3f,%.3f,%.3f],"
             "\"peer_pos_src\":%u,\"peer_pos_ned\":[%.3f,%.3f,%.3f],\"peer_yaw_d\":%.2f,"
             "\"peer_rc\":[%u,%u,%u,%u],\"peer_rc_ovr_tx\":%lu,\"rng_m\":%.2f,\"baro_z_m\":%.2f,\"temp_c\":%s,\"uwb_sck\":%u,\"uwb_sck_src\":\"%s\",\"roll_d\":%.2f,\"pitch_d\":%.2f}",
             uwb_p2p::IS_LEADER ? "leader_a" : "follower_b",
             static_cast<unsigned>(uwb_p2p::NODE),
             FLOW_NO_LIDAR ? "false" : "true",
             st.state, static_cast<unsigned>(st.quality),
             static_cast<unsigned>(g_fcSysId), g_fcArmed ? "true" : "false",
             static_cast<unsigned long>(g_fcCustomMode),
             static_cast<unsigned long>(g_flowSent),
             static_cast<unsigned long>(g_visYawSent),
             g_visYawValid ? "true" : "false",
             g_visYawRad * RAD_TO_DEG,
             g_uwbSnap.chip_ready ? "true" : "false",
             static_cast<unsigned long>(g_uwbSnap.device_id),
             g_uwbSnap.radio_stage,
             static_cast<unsigned>(g_uwbSnap.antenna_delay),
             g_antDelaySrc,
             static_cast<unsigned long>(g_uwbSnap.ok_count),
             static_cast<unsigned long>(g_uwbSnap.reject_count),
             g_uwbSnap.reject_reason,
             g_uwbSnap.valid ? "true" : "false",
             rawS, filtS, ddbS, hS,
             dual_swarm::guardStateName(g_guardState),
             g_warnSepM, g_stopSepM,
             g_espNowOk ? "true" : "false", static_cast<unsigned>(wifiCh), g_macStr,
             static_cast<unsigned long>(g_espTxOk),
             static_cast<unsigned long>(g_espRxOk),
             static_cast<unsigned long>(g_espSendOkCb),
             static_cast<unsigned long>(g_espSendFailCb),
             static_cast<unsigned long>(g_espRxCbCnt),
             static_cast<unsigned long>(g_espDropHdr),
             static_cast<unsigned long>(g_espDropLen),
             static_cast<unsigned>(g_espLastLen),
             static_cast<unsigned long>(peerAgeMs),
             g_swarmEnable ? "true" : "false",
             g_rcRelayMode ? "true" : "false",
             static_cast<unsigned long>(g_guidedTxCnt),
             static_cast<unsigned long>(g_rcOvrTxCnt),
             static_cast<unsigned>(rc8[0]), static_cast<unsigned>(rc8[1]),
             static_cast<unsigned>(rc8[2]), static_cast<unsigned>(rc8[3]),
             static_cast<unsigned>(rc8[0]), static_cast<unsigned>(rc8[1]),
             static_cast<unsigned>(rc8[2]), static_cast<unsigned>(rc8[3]),
             static_cast<unsigned>(rc8[4]), static_cast<unsigned>(rc8[5]),
             static_cast<unsigned>(rc8[6]), static_cast<unsigned>(rc8[7]),
             static_cast<unsigned long>(g_rcRxCnt),
             static_cast<unsigned long>(g_lastRcMs ? (now - g_lastRcMs) : 999999UL),
             static_cast<unsigned>(g_rcCh1Us), static_cast<unsigned>(g_rcCh2Us),
             static_cast<unsigned>(g_rcCh3Us), static_cast<unsigned>(g_rcCh4Us),
             static_cast<unsigned>(g_rcCh5Us), static_cast<unsigned>(g_rcCh6Us),
             static_cast<unsigned>(g_rcCh7Us), static_cast<unsigned>(g_rcCh8Us),
             static_cast<unsigned>(myPosSrc), myN, myE, myD,
             static_cast<unsigned>(pPosSrc), pN, pE, pD, pYaw,
             static_cast<unsigned>(pRc[0]), static_cast<unsigned>(pRc[1]),
             static_cast<unsigned>(pRc[2]), static_cast<unsigned>(pRc[3]),
             static_cast<unsigned long>(pRcOvr),
             g_rangeM, g_baroRelZm, tempS,
             static_cast<unsigned>(g_uwbSckPin), g_sckPinSrc,
             g_rollDeg, g_pitchDeg);
    usbPrintln(buf);
}

static void printVisYawJson() {
    CamStats cst{};
    if (g_statsQueue) xQueuePeek(g_statsQueue, &cst, 0);
    const auto st = static_cast<VisualYawState>(g_visYawState);
    char tempS[20];
    jsonFloat(tempS, sizeof(tempS), g_chipTempC, 1);
    char buf[680];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"vis_yaw\",\"valid\":%s,\"state\":\"%s\",\"reason\":\"%s\","
             "\"vis_yaw_d\":%.2f,\"fc_yaw_d\":%.2f,\"sigma_d\":%.2f,\"hz\":%.1f,\"lat_ms\":%.1f,"
             "\"inl\":%u,\"kf_good\":%lu,\"kf_hops\":%lu,\"reset_cnt\":%u,"
             "\"cam\":\"%s\",\"cam_err\":%d,\"cam_pid\":\"0x%04X\",\"frames\":%lu,"
             "\"rej\":%lu,\"feat\":%u,\"luma\":%.1f,\"luma_std\":%.1f,\"sharp\":%.1f,\"temp_c\":%s}",
             g_visYawValid ? "true" : "false",
             VisualYawEstimator::stateName(st),
             VisualYawEstimator::healthReason(g_visHealthFlags, st),
             g_visYawRad * RAD_TO_DEG, g_yawDeg, g_visYawSigmaRad * RAD_TO_DEG,
             g_visTxHz, g_visLatMs, static_cast<unsigned>(g_lastVisSample.inliers),
             static_cast<unsigned long>(g_kfGoodCnt),
             static_cast<unsigned long>(g_kfHops),
             static_cast<unsigned>(g_yawResetCnt),
             cst.state, cst.error, static_cast<unsigned>(cst.pid),
             static_cast<unsigned long>(cst.frames),
             static_cast<unsigned long>(cst.rejected),
             static_cast<unsigned>(cst.features),
             g_lastVisSample.mean_luma, g_lastVisSample.luma_std, g_lastVisSample.sharpness, tempS);
    usbPrintln(buf);
}

static void printVrbStatusJson() {
    const uint32_t now = millis();
    const bool cmdFresh = g_hasVrbFleetCmd && (now - g_vrbFleetCmdRxMs <= 500U);
    char buf[720];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"vrb_status\",\"vrb_en\":%s,\"uwb_trim\":%s,\"node\":%u,\"vtx\":%d,\"cam_pid\":\"0x%04X\",\"focal\":%.2f,"
             "\"L_t\":%.2f,\"omega\":%.2f,\"z_t\":%.2f,\"lidar_z0\":%.3f,\"load_kg\":%.2f,\"tether_m\":%.2f,"
             "\"theta_d\":%.1f,\"tri_ok\":%s,\"pN\":[%.2f,%.2f,%.2f],\"pE\":[%.2f,%.2f,%.2f],"
             "\"out_v\":[%.2f,%.2f,%.2f],\"out_a\":[%.2f,%.2f,%.2f],\"a_rad\":[%.2f,%.2f,%.2f],"
             "\"home_ok\":%s,\"home_q\":%u,\"home_corr\":[%.3f,%.3f],\"vrb_tx\":%lu,\"cmd_fresh\":%s,\"arm_mask\":\"0x%03lX\",\"prearm\":%s}",
             g_vrbEnable ? "true" : "false",
             g_uwbTrimEnable ? "true" : "false",
             static_cast<unsigned>(uwb_p2p::NODE),
             vrb::nodeToVertex(uwb_p2p::NODE),
             static_cast<unsigned>(g_camPid),
             g_focalPx,
             g_vrbEnable ? g_vrbRamp.target_L : g_vrbTargetLM,
             g_vrbEnable ? g_vrbRamp.omega_orbit : g_vrbOmegaDes,
             g_vrbEnable ? g_vrbRamp.target_z : g_vrbTargetZM,
             g_lidarZeroM, g_vrbPayloadKg, g_vrbTetherLenM,
             g_vrbLastOut.theta_rad * RAD_TO_DEG,
             g_vrbTriEst.uwb_tri_valid ? "true" : "false",
             g_vrbTriEst.pN[0], g_vrbTriEst.pN[1], g_vrbTriEst.pN[2],
             g_vrbTriEst.pE[0], g_vrbTriEst.pE[1], g_vrbTriEst.pE[2],
             g_vrbLastOut.vx_n, g_vrbLastOut.vy_e, g_vrbLastOut.vz_d,
             g_vrbLastOut.afx_n, g_vrbLastOut.afy_e, g_vrbLastOut.afz_d,
             g_vrbTriEst.aRadHat[0], g_vrbTriEst.aRadHat[1], g_vrbTriEst.aRadHat[2],
             (g_homeLatched && g_lastHomeMs != 0U && (now - g_lastHomeMs <= 1500U)) ? "true" : "false",
             static_cast<unsigned>(g_lastHomeQual),
             g_homeCorrN, g_homeCorrE,
             static_cast<unsigned long>(g_vrbTxCnt),
             cmdFresh ? "true" : "false",
             static_cast<unsigned long>(g_lastVrbArmMask & 0xFFF),
             (g_fcPreArmOk && (now - g_lastSysStatusMs <= 3000U)) ? "true" : "false");
    usbPrintln(buf);
}

static void dispatchVrbPending(bool fcAlive) {
    if (!g_vrbEnable || !g_vrbDispatchPending) return;
    const uint64_t nowUs = static_cast<uint64_t>(esp_timer_get_time());
    if (g_vrbDispatchAtUs != 0ULL && nowUs < g_vrbDispatchAtUs) return;
    g_vrbDispatchPending = false;

    const uint32_t now = millis();
    const int selfIdx = vrb::nodeToVertex(uwb_p2p::NODE);
    if (selfIdx < 0 || selfIdx > 2) return;

    const bool cmdFresh = uwb_p2p::IS_LEADER || (g_hasVrbFleetCmd && (now - g_vrbFleetCmdRxMs <= 600U));
    const bool inGuided = (g_fcCustomMode == COPTER_MODE_GUIDED);
    const bool localEstop = validRc(g_rcCh7Us) && (g_rcCh7Us >= 1700U);
    const bool cmdEstop = cmdFresh && ((g_vrbFleetCmd.flags & dual_swarm::kVrbEstop) != 0U);
    const bool cmdLand = cmdFresh && ((g_vrbFleetCmd.flags & dual_swarm::kVrbLandSw) != 0U);
    const bool cmdArmed = cmdFresh && ((g_vrbFleetCmd.flags & dual_swarm::kVrbArmed) != 0U);
    const bool lidarFresh = (g_lastRangeMs != 0) && (now - g_lastRangeMs <= 600U);
    const float zSelfCorr = lidarFresh ? fmaxf(0.0f, g_rangeM - g_lidarZeroM) : 0.0f;

    // Failsafe: stale link while armed -> switch to LAND
    if (!uwb_p2p::IS_LEADER && !cmdFresh && g_hasVrbFleetCmd && g_fcArmed && inGuided &&
        (now - g_vrbFleetCmdRxMs > 1000U) && !g_vrbStaleLanded && fcAlive) {
        g_vrbStaleLanded = true;
        sendCommandLong(MAV_CMD_DO_SET_MODE, static_cast<float>(MAV_MODE_CUSTOM_FLAG),
                        static_cast<float>(COPTER_MODE_LAND));
        return;
    }
    if (cmdFresh) g_vrbStaleLanded = false;

    // Synchronized CH6 LAND / CH7 E-stop handling on followers
    if (!uwb_p2p::IS_LEADER && fcAlive && cmdFresh) {
        if (cmdEstop) {
            const uint16_t estopOvr[8] = {1510U, 1505U, 1105U, 1515U, 965U, 965U, 2065U, 965U};
            sendRcChannelsOverride(estopOvr);
            g_vrbAirAuto = false;
            g_vrbEnable = false;
            g_vrbDispatchPending = false;
            return;
        }
        if (cmdLand && g_fcArmed && (now - g_vrbLastModeCmdMs >= 1000U)) {
            g_vrbLastModeCmdMs = now;
            sendCommandLong(MAV_CMD_DO_SET_MODE, static_cast<float>(MAV_MODE_CUSTOM_FLAG),
                            static_cast<float>(COPTER_MODE_LAND));
        } else if (g_vrbAirAuto && g_fcArmed && !inGuided && !cmdLand &&
                   (now - g_vrbLastModeCmdMs >= 400U)) {
            g_vrbLastModeCmdMs = now;
            sendCommandLong(MAV_CMD_DO_SET_MODE, static_cast<float>(MAV_MODE_CUSTOM_FLAG),
                            static_cast<float>(COPTER_MODE_GUIDED));
        }
        if (!g_vrbAirAuto && cmdArmed && !g_vrbPrevCmdArmed && !cmdEstop && !cmdLand && !g_fcArmed &&
            (now - g_vrbLastArmCmdMs >= 1500U)) {
            g_vrbLastArmCmdMs = now;
            if (!inGuided) {
                sendCommandLong(MAV_CMD_DO_SET_MODE, static_cast<float>(MAV_MODE_CUSTOM_FLAG),
                                static_cast<float>(COPTER_MODE_GUIDED));
            }
            sendCommandLong(MAV_CMD_ARM_DISARM, 1.0f, 0.0f);
        }
        g_vrbPrevCmdArmed = cmdArmed;

        // Keep RC_CHANNELS_OVERRIDE alive at 20 Hz on followers during VRB GUIDED to prevent Radio Failsafe / LAND blips
        if (!cmdEstop && !cmdLand && (now - g_lastVrbRcKeepaliveMs >= 50U)) {
            g_lastVrbRcKeepaliveMs = now;
            const uint16_t kaCh[8] = {
                1510U, 1505U, 1515U, 1515U, 2065U,
                validRc(g_vrbFleetCmd.rc_ch[5]) ? g_vrbFleetCmd.rc_ch[5] : static_cast<uint16_t>(1500U),
                validRc(g_vrbFleetCmd.rc_ch[6]) ? g_vrbFleetCmd.rc_ch[6] : static_cast<uint16_t>(965U),
                validRc(g_vrbFleetCmd.rc_ch[7]) ? g_vrbFleetCmd.rc_ch[7] : static_cast<uint16_t>(1328U)
            };
            if (sendRcChannelsOverride(kaCh)) {
                ++g_rcOvrTxCnt;
            }
        }
    }

    // Gather symmetric peer states & best available horizontal filtered UWB triangle edges
    float odomN[3] = {0}, odomE[3] = {0};
    bool odomOk[3] = {false, false, false};
    float vx[3] = {0}, vy[3] = {0}, zCorr[3] = {0}, yawDelta[3] = {0};
    bool velOk[3] = {false, false, false}, zOk[3] = {false, false, false}, yawOk[3] = {false, false, false};
    gatherVrbPeerInputs(now, selfIdx, zSelfCorr, lidarFresh,
                        odomN, odomE, odomOk, vx, vy, velOk, zCorr, zOk, yawDelta, yawOk);

    const float dtS = (g_vrbLastUpdateMs != 0 && now > g_vrbLastUpdateMs)
                          ? fminf(0.10f, static_cast<float>(now - g_vrbLastUpdateMs) * 0.001f)
                          : 0.02f;
    if (!uwb_p2p::IS_LEADER) {
        g_vrbLastUpdateMs = now;
        // Followers mirror Leader A's authoritative estimate when available (zero cross-drone divergence)
        if (cmdFresh && (g_vrbFleetCmd.est_flags & dual_swarm::kVrbEstInit) != 0U) {
            bool localStopClose = false;
            auto localEdgeFresh = [&](uint32_t ms) { return ms != 0U && (now - ms <= 700U); };
            if (uwb_p2p::NODE == 6U) {
                if (localEdgeFresh(g_uwbSnap.peer_ok_ms[0]) && std::isfinite(g_uwbSnap.peer_filt_m[0])) {
                    const float h = vrb::projectSlantEdgeToHoriz(g_uwbSnap.peer_filt_m[0], zCorr[1], zOk[1], zCorr[2], zOk[2]);
                    if (h <= vrb::kStopSepM) localStopClose = true;
                }
                if (localEdgeFresh(g_uwbSnap.peer_ok_ms[2]) && std::isfinite(g_uwbSnap.peer_filt_m[2])) {
                    const float h = vrb::projectSlantEdgeToHoriz(g_uwbSnap.peer_filt_m[2], zCorr[2], zOk[2], zCorr[0], zOk[0]);
                    if (h <= vrb::kStopSepM) localStopClose = true;
                }
            } else if (uwb_p2p::NODE == 7U) {
                if (localEdgeFresh(g_uwbSnap.peer_ok_ms[0]) && std::isfinite(g_uwbSnap.peer_filt_m[0])) {
                    const float h = vrb::projectSlantEdgeToHoriz(g_uwbSnap.peer_filt_m[0], zCorr[1], zOk[1], zCorr[0], zOk[0]);
                    if (h <= vrb::kStopSepM) localStopClose = true;
                }
                if (localEdgeFresh(g_uwbSnap.peer_ok_ms[1]) && std::isfinite(g_uwbSnap.peer_filt_m[1])) {
                    const float h = vrb::projectSlantEdgeToHoriz(g_uwbSnap.peer_filt_m[1], zCorr[2], zOk[2], zCorr[0], zOk[0]);
                    if (h <= vrb::kStopSepM) localStopClose = true;
                }
            }
            vrb::applyAuthoritativeEstimate(
                g_vrbTriEst, g_vrbFleetCmd.est_pN, g_vrbFleetCmd.est_pE, g_vrbFleetCmd.est_edge_m,
                (g_vrbFleetCmd.est_flags & dual_swarm::kVrbEstTriValid) != 0U,
                (g_vrbFleetCmd.est_flags & dual_swarm::kVrbEstStopClose) != 0U,
                (g_vrbFleetCmd.est_flags & dual_swarm::kVrbEstShapeLocked) != 0U,
                localStopClose);
        } else {
            float edgeM[3] = {NAN, NAN, NAN};
            uint16_t edgeCnt[3] = {0U, 0U, 0U};
            bool edgeOk[3] = {false, false, false};
            gatherBestFilteredEdges(now, edgeM, edgeCnt, edgeOk, zCorr, zOk);
            vrb::updateTriangleEstimate(g_vrbTriEst, vx, vy, velOk, edgeM, edgeCnt, edgeOk,
                                        now, dtS, g_vrbFleetCmd.target_L_m, odomN, odomE, odomOk);
        }
    }

    const bool slungOn = (g_vrbFleetCmd.flags & dual_swarm::kVrbSlungLoad) != 0U;
    g_vrbLastOut = vrb::computeNodeCommand(
        selfIdx, g_vrbTriEst, vx, vy, velOk, zCorr, zOk,
        g_vrbFleetCmd.v_fleet_n_ms, g_vrbFleetCmd.v_fleet_e_ms,
        g_vrbFleetCmd.theta_orbit_rad, g_vrbFleetCmd.omega_orbit_rads,
        g_vrbFleetCmd.g_ref_n_m, g_vrbFleetCmd.g_ref_e_m,
        g_vrbFleetCmd.target_L_m, g_vrbFleetCmd.dL_dt_ms, g_vrbFleetCmd.target_z_m,
        slungOn, g_vrbFleetCmd.payload_mass_kg, g_vrbFleetCmd.tether_len_m, g_vrbFleetCmd.drone_mass_kg,
        dtS, yawDelta, yawOk, g_vrbFleetCmd.alpha_orbit_rads2);

    if (!fcAlive || !g_fcArmed || !inGuided || localEstop || cmdEstop || cmdLand || !cmdFresh) {
        if (!g_fcArmed || !inGuided) {
            g_vrbTakeoffDone = false;
            g_vrbLastTakeoffMs = 0;
        }
        return;
    }

    if (lidarFresh && zSelfCorr >= 0.35f) {
        g_vrbTakeoffDone = true;
    }
    if (!g_vrbAirAuto && !g_vrbTakeoffDone && (now - g_vrbLastTakeoffMs >= 2000U)) {
        g_vrbLastTakeoffMs = now;
        sendCommandLong(MAV_CMD_NAV_TAKEOFF, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                        fmaxf(0.55f, g_vrbFleetCmd.target_z_m));
        return;
    }

    if (now - g_vrbLastSetptTxMs >= 18U) {
        g_vrbLastSetptTxMs = now;
        mavlink_message_t spMsg;
        float vrbYawRate = g_vrbLastOut.yaw_rate_rads;
        // SWC Pos 1 (<1300 us) = self-rotation (allow CH4 yaw rate)
        if (validRc(g_vrbFleetCmd.rc_ch[5]) && (g_vrbFleetCmd.rc_ch[5] < 1300U) &&
            validRc(g_vrbFleetCmd.rc_ch[3])) {
            vrbYawRate = mapRcVelocity(g_vrbFleetCmd.rc_ch[3], 1515U, 50U, -0.45f, 0.45f);
        }
        float cmdVxN = 0.0f, cmdVyE = 0.0f, cmdAfxN = 0.0f, cmdAfyE = 0.0f;
        takeoffFrameToLocalNed(g_vrbLastOut.vx_n, g_vrbLastOut.vy_e, cmdVxN, cmdVyE);
        takeoffFrameToLocalNed(g_vrbLastOut.afx_n, g_vrbLastOut.afy_e, cmdAfxN, cmdAfyE);
        mavlink_msg_set_position_target_local_ned_pack(
            g_fcSysId, MAV_COMP_COMPANION, &spMsg,
            now, g_fcSysId, MAV_COMP_AUTOPILOT,
            MAV_FRAME_LOCAL_NED, VRB_LOCAL_VEL_ACC_MASK,
            0.0f, 0.0f, 0.0f,
            cmdVxN, cmdVyE, g_vrbLastOut.vz_d,
            cmdAfxN, cmdAfyE, 0.0f,
            0.0f, vrbYawRate);
        if (sendMav(spMsg)) {
            ++g_vrbTxCnt;
        }
    }
}

static void tickAirborneVrbSwitch(uint32_t now, bool fcAlive) {
    // Execute pending follower transition queued in drainEspNowRx()
    if (!uwb_p2p::IS_LEADER && g_vrbAirPendAction != 0U) {
        const uint8_t act = g_vrbAirPendAction;
        g_vrbAirPendAction = 0U;
        if (fcAlive) {
            if (act == 4U) {
                const uint16_t estopOvr[8] = {1510U, 1505U, 1105U, 1515U, 965U, 965U, 2065U, 965U};
                sendRcChannelsOverride(estopOvr);
            } else if (act == 3U) {
                g_vrbLastModeCmdMs = now;
                sendCommandLong(MAV_CMD_DO_SET_MODE, static_cast<float>(MAV_MODE_CUSTOM_FLAG),
                                static_cast<float>(COPTER_MODE_LAND));
            } else if (act == 2U && g_fcArmed && g_fcCustomMode == COPTER_MODE_GUIDED) {
                g_vrbLastModeCmdMs = now;
                sendCommandLong(MAV_CMD_DO_SET_MODE, static_cast<float>(MAV_MODE_CUSTOM_FLAG),
                                static_cast<float>(COPTER_MODE_LOITER));
            } else if (act == 1U && g_fcArmed && g_fcCustomMode != COPTER_MODE_GUIDED) {
                g_vrbLastModeCmdMs = now;
                sendCommandLong(MAV_CMD_DO_SET_MODE, static_cast<float>(MAV_MODE_CUSTOM_FLAG),
                                static_cast<float>(COPTER_MODE_GUIDED));
            }
        }
    }

    if (uwb_p2p::IS_LEADER) {
        const bool rcFresh = (g_lastRcMs != 0) && (now - g_lastRcMs <= 600U);
        const bool estop = rcFresh && validRc(g_rcCh7Us) && (g_rcCh7Us >= 1700U);
        const bool landSw = rcFresh && validRc(g_rcCh5Us) && (g_rcCh5Us <= 1230U);
        const bool ch5Loiter = rcFresh && validRc(g_rcCh5Us) && (g_rcCh5Us > 1700U);
        // CH6 Pos 1 (<1300) = LOITER fallback; Pos 2 (1300..1700) = GUIDED Rigid-Triangle Hold; Pos 3 (>1700) = GUIDED Orbit
        const bool ch6Vrb = rcFresh && validRc(g_rcCh6Us) && (g_rcCh6Us >= 1300U);
        const bool lidarFresh = (g_lastRangeMs != 0) && (now - g_lastRangeMs <= 600U);
        const float zA = getAbsLidarZ(lidarFresh);

        if (!g_vrbEnable && g_uwbTrimEnable && fcAlive && g_fcArmed && rcFresh &&
            !estop && !landSw && ch5Loiter && ch6Vrb && lidarFresh && zA >= 0.45f) {
            float odomN[3] = {0}, odomE[3] = {0}; bool odomOk[3] = {false, false, false};
            float vx[3] = {0}, vy[3] = {0}, zCorr[3] = {0}, yawDelta[3] = {0};
            bool velOk[3] = {false, false, false}, zOk[3] = {false, false, false}, yawOk[3] = {false, false, false};
            gatherVrbPeerInputs(now, vrb::nodeToVertex(uwb_p2p::NODE), fmaxf(0.0f, g_rangeM - g_lidarZeroM), lidarFresh,
                                odomN, odomE, odomOk, vx, vy, velOk, zCorr, zOk, yawDelta, yawOk);
            float eM[3] = {NAN, NAN, NAN}; uint16_t eC[3] = {0, 0, 0}; bool eOk[3] = {false, false, false};
            gatherBestFilteredEdges(now, eM, eC, eOk, zCorr, zOk);
            // Always latch real average side length when all 3 filtered edges are valid (ignore CH8 until pilot moves it >=40 us)
            const bool triInitOk = eOk[0] && eOk[1] && eOk[2] && vrb::triangleInequalityOk(eM[0], eM[1], eM[2], 0.05f);
            if (triInitOk) {
                g_vrbTargetLM = vrb::clampf((eM[0] + eM[1] + eM[2]) / 3.0f, vrb::kLMin, vrb::kLMax);
            } else if (validRc(g_rcCh8Us)) {
                const float u = vrb::clampf((static_cast<float>(g_rcCh8Us) - 965.0f) / 1100.0f, 0.0f, 1.0f);
                g_vrbTargetLM = vrb::clampf(vrb::kLMin + u * (vrb::kLMax - vrb::kLMin), vrb::kLMin, vrb::kLMax);
            }
            g_vrbLAtLatch = g_vrbTargetLM;
            g_ch8VrbLatchUs = validRc(g_rcCh8Us) ? g_rcCh8Us : 965U;
            g_ch8VrbMoved = false;
            g_lastCh8VrUs = g_ch8VrbLatchUs;
            g_vrbAirAuto = true;
            g_vrbEnable = true;
            seedVrbStateOnEnable(now);
            g_vrbSideLatched = triInitOk;
            float initTheta = 0.0f;
            if (g_vrbPeerRxMs[0] != 0U && (now - g_vrbPeerRxMs[0] <= 600U) &&
                std::isfinite(g_vrbPeers[0].yaw_delta_rad)) {
                initTheta = g_vrbPeers[0].yaw_delta_rad;
            } else {
                bool yawOkSelf = false;
                const float selfYaw = getLocalYawDeltaRad(now, yawOkSelf);
                if (yawOkSelf) initTheta = selfYaw;
            }
            g_vrbRamp.theta_orbit = initTheta;
            vrb::resetTriangleEstimateFromEdges(g_vrbTriEst,
                eOk[0] ? eM[0] : NAN, eOk[1] ? eM[1] : NAN, eOk[2] ? eM[2] : NAN,
                g_vrbTargetLM, now, initTheta);
            g_vrbTakeoffDone = true;
            g_vrbExitLoiterUntilMs = 0U;
            g_vrbLastModeCmdMs = now;
            sendCommandLong(MAV_CMD_DO_SET_MODE, static_cast<float>(MAV_MODE_CUSTOM_FLAG),
                            static_cast<float>(COPTER_MODE_GUIDED));
        } else if (g_vrbAirAuto && g_vrbEnable) {
            const bool shouldExit = !g_uwbTrimEnable || !g_fcArmed || !rcFresh || estop || landSw ||
                                    !ch5Loiter || !ch6Vrb || (lidarFresh && zA < 0.22f);
            if (shouldExit) {
                dual_swarm::VrbFleetCmdPkt cp{};
                dual_swarm::initHeader(cp.hdr, dual_swarm::MsgType::VrbFleetCmd, uwb_p2p::NODE);
                cp.seq = ++g_vrbCmdSeq;
                cp.tx_uptime_us = static_cast<uint32_t>(esp_timer_get_time());
                uint8_t cf = 0U; // kVrbActive cleared
                if (g_fcArmed) cf |= dual_swarm::kVrbArmed;
                if (estop) cf |= dual_swarm::kVrbEstop;
                if (landSw) cf |= dual_swarm::kVrbLandSw;
                cp.flags = cf;
                cp.state = estop ? 4U : (landSw ? 3U : 0U);
                cp.target_L_m = g_vrbRamp.target_L;
                cp.target_z_m = g_vrbRamp.target_z;
                cp.theta_orbit_rad = g_vrbRamp.theta_orbit;
                cp.g_ref_n_m = g_vrbRamp.g_ref_n;
                cp.g_ref_e_m = g_vrbRamp.g_ref_e;
                for (int i = 0; i < 3; ++i) {
                    sendEspNow(cp);
                }
                g_vrbAirAuto = false;
                g_vrbEnable = false;
                g_vrbDispatchPending = false;
                g_omegaStickFilt = 0.0f;
                g_vrbOmegaDes = 0.0f;
                g_ch8VrbMoved = false;
                g_vrbSideLatched = false;
                if (g_fcArmed && fcAlive && !estop && !landSw && ch5Loiter &&
                    g_fcCustomMode == COPTER_MODE_GUIDED) {
                    g_vrbLastModeCmdMs = now;
                    g_vrbExitLoiterUntilMs = now + 2500U;
                    sendCommandLong(MAV_CMD_DO_SET_MODE, static_cast<float>(MAV_MODE_CUSTOM_FLAG),
                                    static_cast<float>(COPTER_MODE_LOITER));
                }
            } else if (fcAlive && g_fcCustomMode != COPTER_MODE_GUIDED &&
                       (now - g_vrbLastModeCmdMs >= 400U)) {
                g_vrbLastModeCmdMs = now;
                sendCommandLong(MAV_CMD_DO_SET_MODE, static_cast<float>(MAV_MODE_CUSTOM_FLAG),
                                static_cast<float>(COPTER_MODE_GUIDED));
            }
        }
    }

    // Both Leader & Followers: retry returning to LOITER after exiting airborne VRB
    if (!g_vrbEnable && g_vrbExitLoiterUntilMs != 0U) {
        if (!g_fcArmed || g_fcCustomMode != COPTER_MODE_GUIDED ||
            static_cast<int32_t>(now - g_vrbExitLoiterUntilMs) >= 0) {
            g_vrbExitLoiterUntilMs = 0U;
        } else if (fcAlive && (now - g_vrbLastModeCmdMs >= 400U)) {
            g_vrbLastModeCmdMs = now;
            sendCommandLong(MAV_CMD_DO_SET_MODE, static_cast<float>(MAV_MODE_CUSTOM_FLAG),
                            static_cast<float>(COPTER_MODE_LOITER));
        }
    }
}

static void tickVrbSwarm(uint32_t now, bool fcAlive) {
    const int selfIdx = vrb::nodeToVertex(uwb_p2p::NODE);
    if (selfIdx < 0) return;

    const bool fcYawFresh = (g_fcYawMs != 0U) && (now - g_fcYawMs <= 600U);
    if (!g_fcArmed) {
        g_yawArmLatched = false;
        g_odomN = 0.0f;
        g_odomE = 0.0f;
        g_odomVxN = 0.0f;
        g_odomVyE = 0.0f;
        g_hasPrevLocalPos = false;
        if (g_homeLatched || g_homeCorrN != 0.0f || g_homeCorrE != 0.0f) {
            g_homeLatched = false;
            g_homeCorrN = 0.0f;
            g_homeCorrE = 0.0f;
            g_lastHomeErrN = 0.0f;
            g_lastHomeErrE = 0.0f;
            g_lastHomeQual = 0U;
            g_lastHomeMs = 0U;
            g_homeStillSinceMs = 0U;
            g_homeMatchEnable = false;
            g_homeAnchorClearReq = true;
        }
    } else if (!g_yawArmLatched && fcYawFresh) {
        g_yawArmLatched = true;
        g_yawAtArmRad = g_fcYawRad;
    }

    // 1) All 3 nodes broadcast symmetric VrbPeerStatePkt (50 Hz when VRB active, 10 Hz standby)
    const uint32_t peerPeriodMs = g_vrbEnable ? 20U : 100U;
    if (now - g_vrbLastPeerTxMs >= peerPeriodMs) {
        g_vrbLastPeerTxMs = now;
        const bool lidarFresh = (g_lastRangeMs != 0) && (now - g_lastRangeMs <= 600U);
        const bool localPosFresh = (g_lastLocalPosMs != 0) && (now - g_lastLocalPosMs <= 600U);
        const bool uwbFresh = (g_uwbSnap.last_ok_ms != 0) && (now - g_uwbSnap.last_ok_ms <= 1500U);
        CamStats cst{};
        if (g_statsQueue) xQueuePeek(g_statsQueue, &cst, 0);

        dual_swarm::VrbPeerStatePkt pp{};
        dual_swarm::initHeader(pp.hdr, dual_swarm::MsgType::VrbPeerState, uwb_p2p::NODE);
        pp.seq = ++g_vrbPeerSeq;
        pp.tx_uptime_us = static_cast<uint32_t>(esp_timer_get_time());
        pp.node_id = uwb_p2p::NODE;
        uint8_t pf = 0;
        if (g_fcArmed) pf |= dual_swarm::kPeerArmed;
        if (g_fcCustomMode == COPTER_MODE_GUIDED) pf |= dual_swarm::kPeerGuided;
        if (lidarFresh) pf |= dual_swarm::kPeerLidarOk;
        if (localPosFresh) pf |= dual_swarm::kPeerFlowOk;
        if (uwbFresh) pf |= dual_swarm::kPeerUwbOk;
        if (validRc(g_rcCh7Us) && g_rcCh7Us >= 1700U) pf |= dual_swarm::kPeerEstop;
        if (g_lidarZeroed) pf |= dual_swarm::kPeerGroundZeroed;
        if (g_fcPreArmOk && (now - g_lastSysStatusMs <= 3000U)) pf |= dual_swarm::kPeerFcPreArmOk;
        pp.flags = pf;
        pp.flow_qual = static_cast<uint8_t>(cst.quality > 255U ? 255U : cst.quality);
        pp.cam_pid_short = (g_camPid == 0x3660U) ? 0x36U : ((g_camPid == 0x2640U) ? 0x26U : 0U);
        pp.z_corr_m = lidarFresh ? fmaxf(0.0f, g_rangeM - g_lidarZeroM) : 0.0f;
        pp.vz_ms = -g_velDm;
        pp.vx_n_ms = g_odomVxN;
        pp.vy_e_ms = g_odomVyE;
        pp.odom_n_m = g_odomN + g_homeCorrN;
        pp.odom_e_m = g_odomE + g_homeCorrE;
        const bool homeFresh = g_homeLatched && (g_lastHomeMs != 0U) && (now - g_lastHomeMs <= 1500U);
        pp.home_err_n_m = homeFresh ? g_lastHomeErrN : 0.0f;
        pp.home_err_e_m = homeFresh ? g_lastHomeErrE : 0.0f;
        pp.home_qual = homeFresh ? g_lastHomeQual : 0U;
        bool yawOkSelf = false;
        pp.yaw_delta_rad = getLocalYawDeltaRad(now, yawOkSelf);
        pp.d_ab_m = NAN;
        pp.d_ac_m = NAN;
        pp.d_bc_m = NAN;
        pp.ab_cnt = 0U;
        pp.ac_cnt = 0U;
        pp.bc_cnt = 0U;
        // Broadcast ONLY RangeFilter-accepted distances + monotonic sample counters (<= 700 ms fresh)
        if (uwb_p2p::NODE == 5U) {
            if (g_uwbSnap.peer_ok_ms[1] != 0 && now - g_uwbSnap.peer_ok_ms[1] <= 700U && std::isfinite(g_uwbSnap.peer_filt_m[1])) {
                pp.d_ab_m = g_uwbSnap.peer_filt_m[1];
                pp.ab_cnt = static_cast<uint16_t>(g_uwbSnap.peer_ok_cnt[1] & 0xFFFFU);
            }
            if (g_uwbSnap.peer_ok_ms[2] != 0 && now - g_uwbSnap.peer_ok_ms[2] <= 700U && std::isfinite(g_uwbSnap.peer_filt_m[2])) {
                pp.d_ac_m = g_uwbSnap.peer_filt_m[2];
                pp.ac_cnt = static_cast<uint16_t>(g_uwbSnap.peer_ok_cnt[2] & 0xFFFFU);
            }
        } else if (uwb_p2p::NODE == 6U) {
            if (g_uwbSnap.peer_ok_ms[0] != 0 && now - g_uwbSnap.peer_ok_ms[0] <= 700U && std::isfinite(g_uwbSnap.peer_filt_m[0])) {
                pp.d_ab_m = g_uwbSnap.peer_filt_m[0];
                pp.ab_cnt = static_cast<uint16_t>(g_uwbSnap.peer_ok_cnt[0] & 0xFFFFU);
            }
            if (g_uwbSnap.peer_ok_ms[2] != 0 && now - g_uwbSnap.peer_ok_ms[2] <= 700U && std::isfinite(g_uwbSnap.peer_filt_m[2])) {
                pp.d_bc_m = g_uwbSnap.peer_filt_m[2];
                pp.bc_cnt = static_cast<uint16_t>(g_uwbSnap.peer_ok_cnt[2] & 0xFFFFU);
            }
        } else if (uwb_p2p::NODE == 7U) {
            if (g_uwbSnap.peer_ok_ms[0] != 0 && now - g_uwbSnap.peer_ok_ms[0] <= 700U && std::isfinite(g_uwbSnap.peer_filt_m[0])) {
                pp.d_ac_m = g_uwbSnap.peer_filt_m[0];
                pp.ac_cnt = static_cast<uint16_t>(g_uwbSnap.peer_ok_cnt[0] & 0xFFFFU);
            }
            if (g_uwbSnap.peer_ok_ms[1] != 0 && now - g_uwbSnap.peer_ok_ms[1] <= 700U && std::isfinite(g_uwbSnap.peer_filt_m[1])) {
                pp.d_bc_m = g_uwbSnap.peer_filt_m[1];
                pp.bc_cnt = static_cast<uint16_t>(g_uwbSnap.peer_ok_cnt[1] & 0xFFFFU);
            }
        }
        g_vrbPeers[selfIdx] = pp;
        g_vrbPeerRxMs[selfIdx] = now;
        sendEspNow(pp);
    }

    // 1b) Compute 3-drone Arming Check bitmask (vtx 0=C, 1=A, 2=B; 4 bits per drone: online|s3Ok|fcPreArm|armed)
    //     and send at 5 Hz to C-drone FC via MAVLink NAMED_VALUE_INT "VRB_ARM" for 2x2 LED + buzzer indicator.
    if (now - g_lastVrbArmTxMs >= 200U) {
        g_lastVrbArmTxMs = now;
        int32_t mask = 0;
        for (int vtx = 0; vtx < 3; ++vtx) {
            const bool online = (vtx == selfIdx) ||
                                (g_vrbPeerRxMs[vtx] != 0 && (now - g_vrbPeerRxMs[vtx] <= 1200U));
            const auto& p = g_vrbPeers[vtx];
            const bool s3Ok = online && (p.cam_pid_short != 0U) &&
                              ((p.flags & dual_swarm::kPeerLidarOk) != 0U) &&
                              ((p.flags & dual_swarm::kPeerUwbOk) != 0U);
            const bool fcPreArm = online && ((p.flags & dual_swarm::kPeerFcPreArmOk) != 0U);
            const bool armed = online && ((p.flags & dual_swarm::kPeerArmed) != 0U);
            const int32_t nib = (online ? 1 : 0) | (s3Ok ? 2 : 0) |
                                (fcPreArm ? 4 : 0) | (armed ? 8 : 0);
            mask |= (nib << (vtx * 4));
        }
        g_lastVrbArmMask = mask;
        if (uwb_p2p::NODE == 7U && fcAlive) {
            sendNamedValueInt("VRB_ARM", mask, now);
        }
    }

    // 2) Futaba T6K CH8 (VR) proportional triangle scaling & CH6 orbit/spin selector on Leader A
    if (uwb_p2p::IS_LEADER) {
        const bool rcLive = (g_lastRcMs != 0) && (now - g_lastRcMs <= 600U);
        if (rcLive) {
            if (validRc(g_rcCh8Us)) {
                if (g_vrbAirAuto) {
                    if (!g_ch8VrbMoved &&
                        std::abs(static_cast<int>(g_rcCh8Us) - static_cast<int>(g_ch8VrbLatchUs)) >= 40) {
                        g_ch8VrbMoved = true;
                    }
                    if (g_ch8VrbMoved &&
                        std::abs(static_cast<int>(g_rcCh8Us) - static_cast<int>(g_lastCh8VrUs)) >= 12) {
                        g_lastCh8VrUs = g_rcCh8Us;
                        // Relative delta scaling from entry latch: turning UP ALWAYS expands, DOWN shrinks
                        const float dL = (static_cast<float>(static_cast<int>(g_rcCh8Us) -
                                                             static_cast<int>(g_ch8VrbLatchUs)) / 1100.0f) * 0.85f;
                        g_vrbTargetLM = vrb::clampf(g_vrbLAtLatch + dL, vrb::kLMin, vrb::kLMax);
                    }
                } else if (g_lastCh8VrUs == 0U ||
                           std::abs(static_cast<int>(g_rcCh8Us) - static_cast<int>(g_lastCh8VrUs)) >= 12) {
                    g_lastCh8VrUs = g_rcCh8Us;
                    const float u = vrb::clampf((static_cast<float>(g_rcCh8Us) - 965.0f) / 1100.0f, 0.0f, 1.0f);
                    g_vrbTargetLM = vrb::clampf(vrb::kLMin + u * (vrb::kLMax - vrb::kLMin), vrb::kLMin, vrb::kLMax);
                }
            }
            if (validRc(g_rcCh6Us)) {
                const int8_t zone = (g_rcCh6Us > 1700U) ? 2 : ((g_rcCh6Us >= 1300U) ? 1 : 0);
                g_lastCh6Zone = zone;
                const bool throttleAtBottom = validRc(g_rcCh3Us) && (g_rcCh3Us < 1180U);
                static uint32_t s_lastCh4FiltMs = 0U;
                const float dtRc = (s_lastCh4FiltMs != 0U && now > s_lastCh4FiltMs)
                                       ? vrb::clampf(static_cast<float>(now - s_lastCh4FiltMs) * 0.001f, 0.001f, 0.10f)
                                       : 0.02f;
                s_lastCh4FiltMs = now;
                if (zone == 2 && !throttleAtBottom && validRc(g_rcCh4Us)) {
                    // SWC Pos 3 (>1700 us) = smooth virtual-centroid orbit driven by CH4 yaw stick (LPF tau = 0.30 s)
                    const float rawOmega = mapRcVelocity(g_rcCh4Us, 1515U, 55U, -vrb::kOmegaMax, vrb::kOmegaMax);
                    const float alpha = dtRc / (0.30f + dtRc);
                    g_omegaStickFilt += alpha * (rawOmega - g_omegaStickFilt);
                    if (rawOmega == 0.0f && std::fabs(g_omegaStickFilt) < 0.005f) {
                        g_omegaStickFilt = 0.0f;
                    }
                    g_vrbOmegaDes = g_omegaStickFilt;
                } else {
                    g_omegaStickFilt = 0.0f;
                    g_vrbOmegaDes = 0.0f;
                }
            }
        }
    }

    // 3) Node 5 (A, Right-Rear) acts solely as RC repeater + 50 Hz synchronized broadcaster
    if (uwb_p2p::IS_LEADER && g_vrbEnable && (now - g_vrbLastCmdTxMs >= 20U)) {
        const float dtS = (g_vrbLastCmdTxMs != 0 && now > g_vrbLastCmdTxMs)
                              ? fminf(0.10f, static_cast<float>(now - g_vrbLastCmdTxMs) * 0.001f)
                              : 0.02f;
        g_vrbLastCmdTxMs = now;

        const bool rcFresh = (g_lastRcMs != 0) && (now - g_lastRcMs <= 600U);
        const bool estop = rcFresh && validRc(g_rcCh7Us) && (g_rcCh7Us >= 1700U);
        const bool extLandActive = g_vrbExtLandReq && (now - g_vrbExtLandMs <= 1500U);
        const bool landSw = (rcFresh && validRc(g_rcCh5Us) && (g_rcCh5Us <= 1230U)) || extLandActive;
        if (extLandActive && g_fcArmed && fcAlive && (now - g_vrbLastModeCmdMs >= 1000U)) {
            g_vrbLastModeCmdMs = now;
            sendCommandLong(MAV_CMD_DO_SET_MODE, static_cast<float>(MAV_MODE_CUSTOM_FLAG),
                            static_cast<float>(COPTER_MODE_LAND));
        }
        float vNDes = 0.0f, vEDes = 0.0f;
        if (g_fcArmed && !estop && !landSw) {
            float rcVn = 0.0f, rcVe = 0.0f;
            if (rcFresh) {
                const float vFwd = mapRcVelocity(g_rcCh2Us, 1505U, 45U, 1.0f, -1.0f);
                const float vRight = mapRcVelocity(g_rcCh1Us, 1510U, 45U, -1.0f, 1.0f);
                const float cTh = cosf(g_vrbRamp.theta_orbit);
                const float sTh = sinf(g_vrbRamp.theta_orbit);
                rcVn = vFwd * cTh - vRight * sTh;
                rcVe = vFwd * sTh + vRight * cTh;
                if (validRc(g_rcCh3Us)) {
                    const float vz = mapRcVelocity(g_rcCh3Us, 1515U, 85U, -0.40f, 0.40f);
                    g_vrbTargetZM = vrb::clampf(g_vrbTargetZM + vz * dtS, 0.40f, vrb::kCeilingZM);
                }
            }
            if (std::fabs(rcVn) > 0.01f || std::fabs(rcVe) > 0.01f) {
                vNDes = rcVn;
                vEDes = rcVe;
            } else if (g_vrbExtVelMs != 0U && (now - g_vrbExtVelMs <= 600U)) {
                vNDes = g_vrbExtVn;
                vEDes = g_vrbExtVe;
            }
        }
        // Gather peer states & horizontal edges, run authoritative estimator on Leader A BEFORE broadcast
        const bool lidarFreshL = (g_lastRangeMs != 0U) && (now - g_lastRangeMs <= 600U);
        const float zSelfCorrL = lidarFreshL ? fmaxf(0.0f, g_rangeM - g_lidarZeroM) : 0.0f;
        float odomN[3] = {0}, odomE[3] = {0}; bool odomOk[3] = {false, false, false};
        float vx[3] = {0}, vy[3] = {0}, zCorr[3] = {0}, yawDelta[3] = {0};
        bool velOk[3] = {false, false, false}, zOk[3] = {false, false, false}, yawOk[3] = {false, false, false};
        gatherVrbPeerInputs(now, selfIdx, zSelfCorrL, lidarFreshL,
                            odomN, odomE, odomOk, vx, vy, velOk, zCorr, zOk, yawDelta, yawOk);
        float edgeM[3] = {NAN, NAN, NAN}; uint16_t edgeCnt[3] = {0, 0, 0}; bool edgeOk[3] = {false, false, false};
        gatherBestFilteredEdges(now, edgeM, edgeCnt, edgeOk, zCorr, zOk);

        // Late-latch real average side length when all 3 edges first become valid (prevents CH8=965 snap-in)
        if (g_vrbAirAuto && !g_vrbSideLatched && !g_ch8VrbMoved) {
            if (edgeOk[0] && edgeOk[1] && edgeOk[2] && vrb::triangleInequalityOk(edgeM[0], edgeM[1], edgeM[2], 0.05f)) {
                g_vrbTargetLM = vrb::clampf((edgeM[0] + edgeM[1] + edgeM[2]) / 3.0f, vrb::kLMin, vrb::kLMax);
                g_vrbLAtLatch = g_vrbTargetLM;
                g_vrbRamp.target_L = g_vrbTargetLM;
                g_vrbRamp.dL_dt = 0.0f;
                g_vrbSideLatched = true;
                if (!g_vrbTriEst.uwb_tri_valid) {
                    vrb::resetTriangleEstimateFromEdges(g_vrbTriEst, edgeM[0], edgeM[1], edgeM[2],
                                                        g_vrbTargetLM, now, g_vrbRamp.theta_orbit);
                }
            }
        }
        const float dtEstS = (g_vrbLastUpdateMs != 0 && now > g_vrbLastUpdateMs)
                                 ? fminf(0.10f, static_cast<float>(now - g_vrbLastUpdateMs) * 0.001f)
                                 : dtS;
        g_vrbLastUpdateMs = now;
        bool homeOk[3] = {false, false, false};
        for (int i = 0; i < 3; ++i) {
            if (i == selfIdx) {
                homeOk[i] = g_homeLatched && (g_lastHomeMs != 0U) && (now - g_lastHomeMs <= 1500U) && (g_lastHomeQual >= 75U);
            } else if (g_vrbPeerRxMs[i] != 0U && (now - g_vrbPeerRxMs[i] <= 600U)) {
                homeOk[i] = g_vrbPeers[i].home_qual >= 75U;
            }
        }
        vrb::updateTriangleEstimate(g_vrbTriEst, vx, vy, velOk, edgeM, edgeCnt, edgeOk,
                                    now, dtEstS, g_vrbRamp.target_L, odomN, odomE, odomOk, homeOk);

        const bool triSafe = g_vrbTriEst.uwb_tri_valid && !g_vrbTriEst.stopTooClose;
        if (!triSafe) {
            vNDes = 0.0f;
            vEDes = 0.0f;
        }
        const float omegaDesCmd = (g_fcArmed && !estop && !landSw && triSafe) ? g_vrbOmegaDes : 0.0f;
        const bool slungOn = (g_vrbPayloadKg > 0.01f && g_vrbTetherLenM > 0.30f);
        vrb::stepFleetRamp(g_vrbRamp, vNDes, vEDes, omegaDesCmd, g_vrbTargetLM,
                           g_vrbTargetZM, slungOn, g_vrbTetherLenM, dtS);

        dual_swarm::VrbFleetCmdPkt cp{};
        dual_swarm::initHeader(cp.hdr, dual_swarm::MsgType::VrbFleetCmd, uwb_p2p::NODE);
        cp.seq = ++g_vrbCmdSeq;
        cp.tx_uptime_us = static_cast<uint32_t>(esp_timer_get_time());
        uint8_t cf = dual_swarm::kVrbActive;
        if (g_fcArmed) cf |= dual_swarm::kVrbArmed;
        if (estop) cf |= dual_swarm::kVrbEstop;
        if (landSw) cf |= dual_swarm::kVrbLandSw;
        if (slungOn) cf |= dual_swarm::kVrbSlungLoad;
        if (std::fabs(omegaDesCmd) > 0.01f || std::fabs(g_vrbRamp.omega_orbit) > 0.01f) cf |= dual_swarm::kVrbOrbitEn;
        if (std::fabs(g_vrbRamp.dL_dt) > 0.01f) cf |= dual_swarm::kVrbScaleEn;
        cp.flags = cf;
        cp.state = estop ? 4U : (landSw ? 3U : (g_fcArmed ? 2U : 0U));
        cp.v_fleet_n_ms = g_vrbRamp.v_fleet_n;
        cp.v_fleet_e_ms = g_vrbRamp.v_fleet_e;
        cp.a_fleet_n_ms2 = g_vrbRamp.a_fleet_n;
        cp.a_fleet_e_ms2 = g_vrbRamp.a_fleet_e;
        cp.omega_orbit_rads = g_vrbRamp.omega_orbit;
        cp.alpha_orbit_rads2 = g_vrbRamp.alpha_orbit;
        cp.target_L_m = g_vrbRamp.target_L;
        cp.dL_dt_ms = g_vrbRamp.dL_dt;
        cp.target_z_m = g_vrbRamp.target_z;
        cp.payload_mass_kg = g_vrbPayloadKg;
        cp.tether_len_m = g_vrbTetherLenM;
        cp.drone_mass_kg = g_vrbDroneMassKg;
        cp.rc_ch[0] = g_rcCh1Us; cp.rc_ch[1] = g_rcCh2Us; cp.rc_ch[2] = g_rcCh3Us; cp.rc_ch[3] = g_rcCh4Us;
        cp.rc_ch[4] = g_rcCh5Us; cp.rc_ch[5] = g_rcCh6Us; cp.rc_ch[6] = g_rcCh7Us; cp.rc_ch[7] = g_rcCh8Us;
        cp.theta_orbit_rad = g_vrbRamp.theta_orbit;
        cp.g_ref_n_m = g_vrbRamp.g_ref_n;
        cp.g_ref_e_m = g_vrbRamp.g_ref_e;
        for (int i = 0; i < 3; ++i) {
            cp.est_pN[i] = g_vrbTriEst.pN[i];
            cp.est_pE[i] = g_vrbTriEst.pE[i];
            cp.est_edge_m[i] = g_vrbTriEst.edgeAccepted[i] ? g_vrbTriEst.lastAcceptedM[i] : NAN;
        }
        uint8_t ef = 0U;
        if (g_vrbTriEst.initialized) ef |= dual_swarm::kVrbEstInit;
        if (g_vrbTriEst.uwb_tri_valid) ef |= dual_swarm::kVrbEstTriValid;
        if (g_vrbTriEst.stopTooClose) ef |= dual_swarm::kVrbEstStopClose;
        if (g_vrbTriEst.shapeLocked) ef |= dual_swarm::kVrbEstShapeLocked;
        if (g_vrbTriEst.homeLocked) ef |= dual_swarm::kVrbEstHomeLocked;
        cp.est_flags = ef;

        g_vrbFleetCmd = cp;
        g_hasVrbFleetCmd = true;
        g_vrbFleetCmdRxMs = now;
        sendEspNow(cp);

        // Non-blocking 2.5 ms alignment delay so A, B, and C dispatch UART6 simultaneously
        g_vrbDispatchPending = true;
        g_vrbDispatchAtUs = static_cast<uint64_t>(esp_timer_get_time()) + 2500ULL;
    }

    dispatchVrbPending(fcAlive);
}

static void printUwbTriJson() {
    const uint32_t now = millis();
    float abRaw = NAN, acRaw = NAN, bcRaw = NAN;
    float abFilt = NAN, acFilt = NAN, bcFilt = NAN;
    float ddb[3] = {NAN, NAN, NAN};
    uint32_t rawCnt[3] = {0, 0, 0};
    uint32_t okCnt[3] = {0, 0, 0};
    auto fresh = [&](uint32_t ms) { return ms != 0U && (now - ms <= 1500U); };
    if (uwb_p2p::NODE == 5U) {
        if (fresh(g_uwbSnap.peer_raw_ms[1])) abRaw = g_uwbSnap.peer_raw_m[1];
        if (fresh(g_uwbSnap.peer_raw_ms[2])) acRaw = g_uwbSnap.peer_raw_m[2];
        if (fresh(g_uwbSnap.peer_ok_ms[1])) abFilt = g_uwbSnap.peer_filt_m[1];
        if (fresh(g_uwbSnap.peer_ok_ms[2])) acFilt = g_uwbSnap.peer_filt_m[2];
        if (fresh(g_vrbPeerRxMs[2]) && std::isfinite(g_vrbPeers[2].d_bc_m)) bcRaw = g_vrbPeers[2].d_bc_m;
        else if (fresh(g_vrbPeerRxMs[0]) && std::isfinite(g_vrbPeers[0].d_bc_m)) bcRaw = g_vrbPeers[0].d_bc_m;
        bcFilt = bcRaw;
        ddb[0] = g_uwbSnap.peer_delta_db[1]; ddb[1] = g_uwbSnap.peer_delta_db[2];
        rawCnt[0] = g_uwbSnap.peer_raw_cnt[1]; rawCnt[1] = g_uwbSnap.peer_raw_cnt[2];
        okCnt[0] = g_uwbSnap.peer_ok_cnt[1]; okCnt[1] = g_uwbSnap.peer_ok_cnt[2];
    } else if (uwb_p2p::NODE == 6U) {
        if (fresh(g_uwbSnap.peer_raw_ms[0])) abRaw = g_uwbSnap.peer_raw_m[0];
        if (fresh(g_uwbSnap.peer_raw_ms[2])) bcRaw = g_uwbSnap.peer_raw_m[2];
        if (fresh(g_uwbSnap.peer_ok_ms[0])) abFilt = g_uwbSnap.peer_filt_m[0];
        if (fresh(g_uwbSnap.peer_ok_ms[2])) bcFilt = g_uwbSnap.peer_filt_m[2];
        if (fresh(g_vrbPeerRxMs[1]) && std::isfinite(g_vrbPeers[1].d_ac_m)) acRaw = g_vrbPeers[1].d_ac_m;
        else if (fresh(g_vrbPeerRxMs[0]) && std::isfinite(g_vrbPeers[0].d_ac_m)) acRaw = g_vrbPeers[0].d_ac_m;
        acFilt = acRaw;
        ddb[0] = g_uwbSnap.peer_delta_db[0]; ddb[2] = g_uwbSnap.peer_delta_db[2];
        rawCnt[0] = g_uwbSnap.peer_raw_cnt[0]; rawCnt[2] = g_uwbSnap.peer_raw_cnt[2];
        okCnt[0] = g_uwbSnap.peer_ok_cnt[0]; okCnt[2] = g_uwbSnap.peer_ok_cnt[2];
    } else if (uwb_p2p::NODE == 7U) {
        if (fresh(g_uwbSnap.peer_raw_ms[0])) acRaw = g_uwbSnap.peer_raw_m[0];
        if (fresh(g_uwbSnap.peer_raw_ms[1])) bcRaw = g_uwbSnap.peer_raw_m[1];
        if (fresh(g_uwbSnap.peer_ok_ms[0])) acFilt = g_uwbSnap.peer_filt_m[0];
        if (fresh(g_uwbSnap.peer_ok_ms[1])) bcFilt = g_uwbSnap.peer_filt_m[1];
        if (fresh(g_vrbPeerRxMs[1]) && std::isfinite(g_vrbPeers[1].d_ab_m)) abRaw = g_vrbPeers[1].d_ab_m;
        else if (fresh(g_vrbPeerRxMs[2]) && std::isfinite(g_vrbPeers[2].d_ab_m)) abRaw = g_vrbPeers[2].d_ab_m;
        abFilt = abRaw;
        ddb[1] = g_uwbSnap.peer_delta_db[0]; ddb[2] = g_uwbSnap.peer_delta_db[1];
        rawCnt[1] = g_uwbSnap.peer_raw_cnt[0]; rawCnt[2] = g_uwbSnap.peer_raw_cnt[1];
        okCnt[1] = g_uwbSnap.peer_ok_cnt[0]; okCnt[2] = g_uwbSnap.peer_ok_cnt[1];
    }
    const bool triOk = std::isfinite(abRaw) && std::isfinite(acRaw) && std::isfinite(bcRaw) &&
                       abRaw > 0.15f && acRaw > 0.15f && bcRaw > 0.15f &&
                       (abRaw + acRaw > bcRaw + 0.05f) &&
                       (abRaw + bcRaw > acRaw + 0.05f) &&
                       (acRaw + bcRaw > abRaw + 0.05f);
    char sAbR[16], sAcR[16], sBcR[16], sAbF[16], sAcF[16], sBcF[16], sD0[16], sD1[16], sD2[16];
    jsonFloat(sAbR, sizeof(sAbR), abRaw, 3); jsonFloat(sAcR, sizeof(sAcR), acRaw, 3); jsonFloat(sBcR, sizeof(sBcR), bcRaw, 3);
    jsonFloat(sAbF, sizeof(sAbF), abFilt, 3); jsonFloat(sAcF, sizeof(sAcF), acFilt, 3); jsonFloat(sBcF, sizeof(sBcF), bcFilt, 3);
    jsonFloat(sD0, sizeof(sD0), ddb[0], 1); jsonFloat(sD1, sizeof(sD1), ddb[1], 1); jsonFloat(sD2, sizeof(sD2), ddb[2], 1);
    char tbuf[320];
    snprintf(tbuf, sizeof(tbuf),
             "{\"type\":\"uwb_tri\",\"node\":%u,\"ab_raw\":%s,\"ac_raw\":%s,\"bc_raw\":%s,"
             "\"ab_filt\":%s,\"ac_filt\":%s,\"bc_filt\":%s,\"ddb\":[%s,%s,%s],"
             "\"raw_cnt\":[%lu,%lu,%lu],\"ok_cnt\":[%lu,%lu,%lu],\"att\":%lu,\"rej\":%lu,\"tri_ok\":%s}",
             static_cast<unsigned>(uwb_p2p::NODE), sAbR, sAcR, sBcR, sAbF, sAcF, sBcF,
             sD0, sD1, sD2,
             static_cast<unsigned long>(rawCnt[0]), static_cast<unsigned long>(rawCnt[1]), static_cast<unsigned long>(rawCnt[2]),
             static_cast<unsigned long>(okCnt[0]), static_cast<unsigned long>(okCnt[1]), static_cast<unsigned long>(okCnt[2]),
             static_cast<unsigned long>(g_uwbSnap.attempts), static_cast<unsigned long>(g_uwbSnap.reject_count),
             triOk ? "true" : "false");
    usbPrintln(tbuf);
}

static void handleUsbCommands() {
    static char cmd[96];
    static size_t len = 0;
    while (Serial.available()) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;
        if (c == '\n') {
            cmd[len] = '\0';
            len = 0;
            if (cmd[0] == '\0') continue;

            unsigned uval = 0;
            float f1 = 0.0f, f2 = 0.0f;
            char extra = 0;
            if (strcmp(cmd, "STATUS") == 0 || strcmp(cmd, "PING") == 0 ||
                strcmp(cmd, "UWB_STATUS") == 0 || strcmp(cmd, "SWARM_STATUS") == 0) {
                printStatusJson();
            } else if (strcmp(cmd, "UWB_TRI") == 0) {
                printUwbTriJson();
#if DUAL_SWARM_LEADER && (UWB_NODE_ID == 5) && !FLOW_NO_LIDAR
            } else if (strcmp(cmd, "A_FLOW_DIAG") == 0) {
                char diag[312];
                snprintf(diag, sizeof(diag),
                    "{\"type\":\"a_flow_time\",\"available\":%u,\"early\":%u,\"normal\":%u,"
                    "\"suppressed\":%u,\"write_fail\":%u,\"age_us\":%u,\"peak_age_us\":%u,"
                    "\"yaw_wait_us\":%u,\"peak_yaw_wait_us\":%u}",
                    unsigned(g_earlyFlow!=nullptr), unsigned(g_flowTime.early), unsigned(g_flowTime.late),
                    unsigned(g_flowTime.duplicates), unsigned(g_flowTime.failed), unsigned(g_flowTime.lastAgeUs),
                    unsigned(g_flowTime.peakAgeUs), unsigned(g_flowTime.lastWaitUs), unsigned(g_flowTime.peakWaitUs));
                usbPrintln(diag);
#endif
            } else if (strcmp(cmd, "VIS_YAW") == 0) {
                printVisYawJson();
            } else if (strcmp(cmd, "GET_DELAY") == 0) {
                char dbuf[80];
                snprintf(dbuf, sizeof(dbuf), "{\"type\":\"uwb_delay\",\"ant_delay\":%u}",
                         static_cast<unsigned>(g_antDelay));
                usbPrintln(dbuf);
            } else if (sscanf(cmd, "SET_DELAY %u %c", &uval, &extra) == 1 &&
                       uval >= 10000U && uval <= 22000U) {
                if (g_fcArmed) {
                    usbPrintln("{\"type\":\"uwb_delay\",\"ok\":false,\"reason\":\"armed\"}");
                } else {
                    g_antDelay = static_cast<uint16_t>(uval);
                    uwb_p2p::requestAntennaDelay(g_antDelay);
                    saveAntDelayNvs(g_antDelay);
                    char dbuf[96];
                    snprintf(dbuf, sizeof(dbuf), "{\"type\":\"uwb_delay\",\"ok\":true,\"ant_delay\":%u}",
                             static_cast<unsigned>(g_antDelay));
                    usbPrintln(dbuf);
                }
            } else if (sscanf(cmd, "SWARM_EN %u %c", &uval, &extra) == 1 && uval <= 1U) {
                g_swarmEnable = (uval == 1U);
                char sbuf[80];
                snprintf(sbuf, sizeof(sbuf), "{\"type\":\"swarm_en\",\"swarm_en\":%s}",
                         g_swarmEnable ? "true" : "false");
                usbPrintln(sbuf);
            } else if (sscanf(cmd, "SET_SEP %f %f %c", &f1, &f2, &extra) == 2 &&
                       std::isfinite(f1) && std::isfinite(f2) &&
                       f2 >= vrb::kStopSepM && f1 > f2 && f1 <= 5.0f) {
                if (g_fcArmed) {
                    usbPrintln("{\"type\":\"swarm_sep\",\"ok\":false,\"reason\":\"armed\"}");
                } else {
                    g_warnSepM = f1;
                    g_stopSepM = f2;
                    saveSepNvs(g_warnSepM, g_stopSepM);
                    char sbuf[112];
                    snprintf(sbuf, sizeof(sbuf),
                             "{\"type\":\"swarm_sep\",\"ok\":true,\"warn_m\":%.2f,\"stop_m\":%.2f}",
                             g_warnSepM, g_stopSepM);
                    usbPrintln(sbuf);
                }
            } else if (strcmp(cmd, "POS_RESET") == 0) {
                g_drPosNm = 0.0f;
                g_drPosEm = 0.0f;
                usbPrintln("{\"type\":\"pos_reset\",\"ok\":true}");
            } else if (strcmp(cmd, "RC_SIM_OFF") == 0) {
                g_rcSimActive = false;
                usbPrintln("{\"type\":\"rc_sim\",\"active\":false}");
            } else if (strncmp(cmd, "RC_SIM ", 7) == 0) {
                unsigned c[8] = {0};
                if (!uwb_p2p::IS_LEADER) {
                    usbPrintln("{\"type\":\"rc_sim\",\"ok\":false,\"reason\":\"not_leader\"}");
                } else if (g_fcArmed) {
                    usbPrintln("{\"type\":\"rc_sim\",\"ok\":false,\"reason\":\"armed\"}");
                } else if (sscanf(cmd + 7, "%u %u %u %u %u %u %u %u %c",
                                  &c[0], &c[1], &c[2], &c[3], &c[4], &c[5], &c[6], &c[7], &extra) == 8 &&
                           validRc(c[0]) && validRc(c[1]) && validRc(c[2]) && validRc(c[3]) &&
                           validRc(c[4]) && validRc(c[5]) && validRc(c[6]) && validRc(c[7])) {
                    for (int i = 0; i < 8; ++i) g_rcSimCh[i] = static_cast<uint16_t>(c[i]);
                    g_rcSimCh[2] = 1000U; // hard safety: throttle zero
                    g_rcSimCh[6] = 1900U; // hard safety: E-stop engaged
                    g_rcSimExpireMs = millis() + 3000U;
                    g_rcSimActive = true;
                    usbPrintln("{\"type\":\"rc_sim\",\"ok\":true,\"active\":true,\"ch3\":1000,\"ch7\":1900,\"ttl_ms\":3000}");
                } else {
                    usbPrintln("{\"type\":\"rc_sim\",\"ok\":false,\"reason\":\"bad_args\"}");
                }
            } else if (sscanf(cmd, "RELAY_MODE %u %c", &uval, &extra) == 1 && uval <= 1U) {
                g_rcRelayMode = (uval == 1U);
                char rbuf[80];
                snprintf(rbuf, sizeof(rbuf), "{\"type\":\"relay_mode\",\"relay_mode\":%s}",
                         g_rcRelayMode ? "true" : "false");
                usbPrintln(rbuf);
            } else if (strcmp(cmd, "VIS_RESET") == 0) {
                if (g_fcArmed) {
                    usbPrintln("{\"type\":\"vis_reset\",\"ok\":false,\"reason\":\"armed\"}");
                } else {
                    g_visResetReq = true;
                    usbPrintln("{\"type\":\"vis_reset\",\"ok\":true}");
                }
            } else if (strcmp(cmd, "UWB_PROBE") == 0) {
                if (g_fcArmed) {
                    usbPrintln("{\"type\":\"uwb_probe\",\"ok\":false,\"reason\":\"armed\"}");
                } else {
                    uwb_p2p::requestSpiDiag();
                    usbPrintln("{\"type\":\"uwb_probe\",\"ok\":true}");
                }
            } else if (sscanf(cmd, "UWB_POLL %u %c", &uval, &extra) == 1 &&
                       uval >= 5U && uval <= 7U && uval != uwb_p2p::NODE) {
                uwb_p2p::requestSinglePoll(static_cast<uint8_t>(uval));
                usbPrintln("{\"type\":\"uwb_poll\",\"ok\":true}");
            } else if (strcmp(cmd, "TEMP") == 0) {
                g_chipTempC = readChipTempC();
                g_lastTempMs = millis();
                char tempS[20], tbuf[64];
                jsonFloat(tempS, sizeof(tempS), g_chipTempC, 1);
                snprintf(tbuf, sizeof(tbuf), "{\"type\":\"temp\",\"temp_c\":%s}", tempS);
                usbPrintln(tbuf);
            } else if (strcmp(cmd, "VRB_STATUS") == 0) {
                printVrbStatusJson();
            } else if (sscanf(cmd, "VRB_EN %u %c", &uval, &extra) == 1 && uval <= 1U) {
                const bool wasVrb = g_vrbEnable;
                g_vrbAirAuto = false;
                g_vrbAirPendAction = 0U;
                g_vrbExitLoiterUntilMs = 0U;
                g_vrbEnable = (uval == 1U);
                if (g_vrbEnable && !wasVrb) {
                    seedVrbStateOnEnable(millis());
                }
                g_vrbDispatchPending = false;
                printVrbStatusJson();
            } else if (sscanf(cmd, "VRB_L %f %c", &f1, &extra) == 1 &&
                       std::isfinite(f1) && f1 >= vrb::kLMin && f1 <= vrb::kLMax) {
                g_vrbTargetLM = f1;
                printVrbStatusJson();
            } else if (sscanf(cmd, "VRB_OMEGA %f %c", &f1, &extra) == 1 &&
                       std::isfinite(f1) && f1 >= -vrb::kOmegaMax && f1 <= vrb::kOmegaMax) {
                g_vrbOmegaDes = f1;
                printVrbStatusJson();
            } else if (sscanf(cmd, "VRB_Z %f %c", &f1, &extra) == 1 &&
                       std::isfinite(f1) && f1 >= 0.40f && f1 <= vrb::kCeilingZM) {
                g_vrbTargetZM = f1;
                printVrbStatusJson();
            } else if (sscanf(cmd, "UWB_TRIM %u %c", &uval, &extra) == 1 && uval <= 1U) {
                g_uwbTrimEnable = (uval == 1U);
                saveUwbTrimNvs(g_uwbTrimEnable);
                char tbuf[64];
                snprintf(tbuf, sizeof(tbuf), "{\"type\":\"uwb_trim\",\"uwb_trim\":%s}",
                         g_uwbTrimEnable ? "true" : "false");
                usbPrintln(tbuf);
            } else if (sscanf(cmd, "VRB_VEL %f %f %c", &f1, &f2, &extra) == 2 &&
                       std::isfinite(f1) && std::isfinite(f2)) {
                g_vrbExtVn = vrb::clampf(f1, -1.0f, 1.0f);
                g_vrbExtVe = vrb::clampf(f2, -1.0f, 1.0f);
                g_vrbExtVelMs = millis();
                char vbuf[96];
                snprintf(vbuf, sizeof(vbuf),
                         "{\"type\":\"vrb_vel\",\"ok\":true,\"vn\":%.2f,\"ve\":%.2f}",
                         g_vrbExtVn, g_vrbExtVe);
                usbPrintln(vbuf);
            } else if (strcmp(cmd, "VRB_HOLD") == 0) {
                g_vrbExtVn = 0.0f;
                g_vrbExtVe = 0.0f;
                g_vrbOmegaDes = 0.0f;
                g_vrbExtVelMs = 0U;
                printVrbStatusJson();
            } else if (strcmp(cmd, "VRB_LAND") == 0) {
                g_vrbExtLandReq = true;
                g_vrbExtLandMs = millis();
                if (g_fcArmed && g_fcSysId != 0) {
                    sendCommandLong(MAV_CMD_DO_SET_MODE, static_cast<float>(MAV_MODE_CUSTOM_FLAG),
                                    static_cast<float>(COPTER_MODE_LAND));
                }
                usbPrintln("{\"type\":\"vrb_land\",\"ok\":true}");
            } else if (strncmp(cmd, "VRB_LOAD ", 9) == 0) {
                float pKg = 0.0f, tLen = 0.0f, dKg = 1.20f;
                if (sscanf(cmd + 9, "%f %f %f %c", &pKg, &tLen, &dKg, &extra) == 3 &&
                    std::isfinite(pKg) && std::isfinite(tLen) && std::isfinite(dKg) &&
                    pKg >= 0.0f && tLen >= 0.0f && dKg >= 0.2f) {
                    g_vrbPayloadKg = pKg;
                    g_vrbTetherLenM = tLen;
                    g_vrbDroneMassKg = dKg;
                    printVrbStatusJson();
                } else {
                    usbPrintln("{\"type\":\"vrb_load\",\"ok\":false,\"reason\":\"bad_args\"}");
                }
            } else if (strcmp(cmd, "GET_CAM_CAL") == 0) {
                printCamCalJson(false);
            } else if (strncmp(cmd, "SET_CAM_CAL ", 12) == 0) {
                float fNew = 0.0f, yNew = 0.0f, lxNew = 0.0f, lyNew = 0.0f;
                if (g_fcArmed) {
                    usbPrintln("{\"type\":\"cam_cal\",\"ok\":false,\"reason\":\"armed\"}");
                } else if (sscanf(cmd + 12, "%f %f %f %f %c", &fNew, &yNew, &lxNew, &lyNew, &extra) == 4 &&
                           std::isfinite(fNew) && fNew >= 40.0f && fNew <= 300.0f &&
                           std::isfinite(yNew) && std::fabs(yNew) <= 45.0f &&
                           std::isfinite(lxNew) && std::fabs(lxNew) <= 0.30f &&
                           std::isfinite(lyNew) && std::fabs(lyNew) <= 0.30f) {
                    if (g_prefs.begin("cam_cal", false)) {
                        g_prefs.putFloat("focal", fNew);
                        g_prefs.putFloat("yaw_deg", yNew);
                        g_prefs.putFloat("lx_m", lxNew);
                        g_prefs.putFloat("ly_m", lyNew);
                        g_prefs.end();
                        g_focalPx = fNew;
                        g_focalCustom = true;
                        g_camYawOffsetDeg = yNew;
                        g_camLeverXM = lxNew;
                        g_camLeverYM = lyNew;
                        printCamCalJson(true);
                    } else {
                        usbPrintln("{\"type\":\"cam_cal\",\"ok\":false,\"reason\":\"nvs_err\"}");
                    }
                } else {
                    usbPrintln("{\"type\":\"cam_cal\",\"ok\":false,\"reason\":\"bad_args\"}");
                }
            } else if (strcmp(cmd, "RESET_CAM_CAL") == 0) {
                if (g_fcArmed) {
                    usbPrintln("{\"type\":\"cam_cal\",\"ok\":false,\"reason\":\"armed\"}");
                } else {
                    if (g_prefs.begin("cam_cal", false)) {
                        g_prefs.clear();
                        g_prefs.end();
                    }
                    g_focalCustom = false;
                    g_focalPx = (g_camPid == 0x3660U) ? FOCAL_PX_OV3660 : FOCAL_PX_OV2640;
                    g_camYawOffsetDeg = CAM_YAW_OFFSET_DEG;
                    g_camLeverXM = CAM_LEVER_X_M;
                    g_camLeverYM = CAM_LEVER_Y_M;
                    printCamCalJson(true);
                }
            } else if (sscanf(cmd, "SET_FOCAL %f %c", &f1, &extra) == 1 &&
                       std::isfinite(f1) && f1 >= 40.0f && f1 <= 300.0f) {
                g_focalPx = f1;
                g_focalCustom = true;
                char fbuf[80];
                snprintf(fbuf, sizeof(fbuf), "{\"type\":\"focal\",\"ok\":true,\"focal\":%.2f}", g_focalPx);
                usbPrintln(fbuf);
            } else if (sscanf(cmd, "SET_SCK %u %c", &uval, &extra) == 1 &&
                       uval >= 1U && uval <= 10U) {
                if (g_fcArmed) {
                    usbPrintln("{\"type\":\"uwb_sck\",\"ok\":false,\"reason\":\"armed\"}");
                } else if (g_prefs.begin("uwb", false)) {
                    g_prefs.putUChar("sck_pin", static_cast<uint8_t>(uval));
                    g_prefs.end();
                    g_uwbSckPin = static_cast<uint8_t>(uval);
                    g_sckPinSrc = "uwb/sck_pin";
                    char sbuf[112];
                    snprintf(sbuf, sizeof(sbuf),
                             "{\"type\":\"uwb_sck\",\"ok\":true,\"sck_pin\":%u,\"reboot_required\":true}",
                             static_cast<unsigned>(g_uwbSckPin));
                    usbPrintln(sbuf);
                } else {
                    usbPrintln("{\"type\":\"uwb_sck\",\"ok\":false,\"reason\":\"nvs_err\"}");
                }
            } else {
                char ebuf[128];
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

    loadNvsConfig();
    initEspNow();

    g_h7Wire.setRxBufferSize(4096);
    g_h7Wire.setTxBufferSize(1024);
    g_h7Wire.begin(115200, SERIAL_8N1, D6, D7); // H7 TX -> D6 (ESP RX), H7 RX <- D7 (ESP TX)

    g_flowQueue = xQueueCreate(4, sizeof(FlowSample));
    g_statsQueue = xQueueCreate(1, sizeof(CamStats));
#if DUAL_SWARM_LEADER && (UWB_NODE_ID == 5) && !FLOW_NO_LIDAR
    if (g_flowQueue && g_statsQueue) g_earlyFlow = xQueueCreate(1, sizeof(FlowSample));
#endif

    g_loopTaskHandle = xTaskGetCurrentTaskHandle();
    xTaskCreatePinnedToCore(cameraTask, "E-camera", 8192, nullptr, 2, nullptr, 1);
    uwb_p2p::begin(g_antDelay, g_uwbSckPin);
    vTaskPrioritySet(nullptr, 3);

    g_chipTempC = readChipTempC();
    g_lastTempMs = millis();
    printStatusJson();
}

#if DUAL_SWARM_LEADER && (UWB_NODE_ID == 5) && !FLOW_NO_LIDAR
// Both paths run on the UART owner. No writes on the camera core.
static void emitAFlow(const FlowSample& s, uint32_t now, bool early) {
#if FLOW_NO_LIDAR
    const float hM = NOMINAL_HOVER_H_M;
#else
    const bool rangeFresh = (g_lastRangeMs != 0) && (now - g_lastRangeMs <= 600U) && (g_rangeM >= 0.12f);
    const float hM = rangeFresh ? fmaxf(0.15f, fminf(4.0f, g_rangeM)) : NOMINAL_HOVER_H_M;
#endif
    const float omegaZ = (s.dt_us >= 5000U && std::isfinite(s.rot_rad))
        ? (FLOW_YAW_SIGN * s.rot_rad * (1000000.0f / static_cast<float>(s.dt_us)))
        : 0.0f;
    const float yawOffRad = g_camYawOffsetDeg * DEG_TO_RAD;
    const float cOff = cosf(yawOffRad);
    const float sOff = sinf(yawOffRad);
    const float vxBody = cOff * s.vx_rad - sOff * s.vy_rad;
    const float vyBody = sOff * s.vx_rad + cOff * s.vy_rad;
    const float vxCg = vxBody + (g_camLeverXM / hM) * omegaZ;
    const float vyCg = vyBody + (g_camLeverYM / hM) * omegaZ;
    const float dtFrameS = (s.dt_us >= 5000U && s.dt_us <= 200000U)
        ? (static_cast<float>(s.dt_us) * 1e-6f)
        : 0.033f;
    if (!early) {
        if (!g_fcArmed) {
            g_drPosNm = 0.0f;
            g_drPosEm = 0.0f;
        } else if (s.dt_us >= 5000U && s.dt_us <= 200000U) {
            const float vBodyFwd = vyCg * hM;
            const float vBodyRight = -vxCg * hM;
            const float yawRad = g_visYawValid ? g_visYawRad : (g_yawDeg * DEG_TO_RAD);
            const float cy = cosf(yawRad);
            const float sy = sinf(yawRad);
            g_drPosNm = fmaxf(-20.0f, fminf(20.0f, g_drPosNm + (cy * vBodyFwd - sy * vBodyRight) * dtFrameS));
            g_drPosEm = fmaxf(-20.0f, fminf(20.0f, g_drPosEm + (sy * vBodyFwd + cy * vBodyRight) * dtFrameS));
        }
    }
    const uint64_t txUs = static_cast<uint64_t>(esp_timer_get_time());
    if (!g_flowTime.allow(s.stamp_us, txUs, MAX_AGE_US)) return;
    const int16_t flowXInt = static_cast<int16_t>(lroundf(fmaxf(-30000.0f, fminf(30000.0f, vxCg * dtFrameS * 355.0f))));
    const int16_t flowYInt = static_cast<int16_t>(lroundf(fmaxf(-30000.0f, fminf(30000.0f, vyCg * dtFrameS * 355.0f))));
    mavlink_message_t msg;
    mavlink_msg_optical_flow_pack(
        g_fcSysId, MAV_COMP_COMPANION, &msg,
        s.stamp_us, 0, flowXInt, flowYInt, NAN, NAN, s.quality, -1.0f, vxCg, vyCg
    );
    const bool accepted = sendMav(msg);
    g_flowTime.commit(s.stamp_us, txUs, early, accepted);
    if (accepted) {
        ++g_flowSent;
        if (s.quality >= 50U) g_lastValidFlowMs = now;
    }
}
#endif

void loop() {
    const uint32_t now = millis();
    uwb_p2p::getSnapshot(g_uwbSnap);
    drainEspNowRx();
    tickH7Uart(now);
    tickLed(now);
    handleUsbCommands();

    CamStats cst{};
    if (g_statsQueue) xQueuePeek(g_statsQueue, &cst, 0);
    const bool camOk = strcmp(cst.state, "running") == 0;
    const bool fcAlive = (g_fcSysId != 0) && (now - g_lastHbMs <= 2500U);

    FlowSample s{};
#if DUAL_SWARM_LEADER && (UWB_NODE_ID == 5) && !FLOW_NO_LIDAR
    if (g_earlyFlow && xQueueReceive(g_earlyFlow, &s, 0) == pdTRUE &&
        a_flow::Timing::eligible(fcAlive, g_fcCustomMode, s.flow_valid, s.quality))
        emitAFlow(s, now, true);
#endif
    while (g_flowQueue && xQueueReceive(g_flowQueue, &s, 0) == pdTRUE) {
#if DUAL_SWARM_LEADER && (UWB_NODE_ID == 5) && !FLOW_NO_LIDAR
        g_flowTime.completed(s.flow_ready_us, s.yaw_done_us);
#endif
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

        // Ground-absolute home_anchor_ update (Core 1 only; communicates to Core 0 via volatile flags)
        if (g_fcArmed) {
            const bool hLidarFresh = (g_lastRangeMs != 0U) && (now - g_lastRangeMs <= 600U) && (g_rangeM >= 0.15f);
            const float hM = hLidarFresh ? fmaxf(0.15f, fminf(4.0f, g_rangeM)) : NOMINAL_HOVER_H_M;
            const float zCorrNow = hLidarFresh ? fmaxf(0.0f, g_rangeM - g_lidarZeroM) : 0.0f;
            const float yawNow = g_visYawValid ? g_visYawRad : (g_yawDeg * DEG_TO_RAD);
            const float yawOffRad = g_camYawOffsetDeg * DEG_TO_RAD;
            const float cOff = cosf(yawOffRad);
            const float sOff = sinf(yawOffRad);

            const bool rcStickCentered = !(validRc(g_rcCh1Us) && std::abs(static_cast<int>(g_rcCh1Us) - 1510) > 45) &&
                                         !(validRc(g_rcCh2Us) && std::abs(static_cast<int>(g_rcCh2Us) - 1505) > 45) &&
                                         !(validRc(g_rcCh4Us) && std::abs(static_cast<int>(g_rcCh4Us) - 1515) > 45);
            const float activeOmega = g_vrbEnable
                                          ? (uwb_p2p::IS_LEADER ? g_vrbRamp.omega_orbit : g_vrbFleetCmd.omega_orbit_rads)
                                          : 0.0f;
            const bool isStill = (zCorrNow >= 0.45f) &&
                                 (hypotf(g_odomVxN, g_odomVyE) < 0.08f) &&
                                 (std::fabs(activeOmega) < 0.01f) &&
                                 (!uwb_p2p::IS_LEADER || rcStickCentered);
            if (isStill) {
                if (g_homeStillSinceMs == 0U) g_homeStillSinceMs = now;
            } else {
                g_homeStillSinceMs = 0U;
            }
            const bool needRecapture = g_homeLatched && isStill &&
                                       (now - g_homeStillSinceMs >= 600U) &&
                                       (hypotf((g_odomN + g_homeCorrN) - g_homeRefN,
                                               (g_odomE + g_homeCorrE) - g_homeRefE) > 0.65f);
            if ((!g_homeLatched && isStill && (now - g_homeStillSinceMs >= 600U)) || needRecapture) {
                g_homeRefN = g_odomN + g_homeCorrN;
                g_homeRefE = g_odomE + g_homeCorrE;
                g_homeYawRad = yawNow;
                g_homeZM = zCorrNow;
                g_homeLatched = true;
                g_homeAnchorSetReq = true;
            }

            if (g_homeLatched && zCorrNow >= 0.40f) {
                const float dTfN = (g_odomN + g_homeCorrN) - g_homeRefN;
                const float dTfE = (g_odomE + g_homeCorrE) - g_homeRefE;
                const float dYaw = vrb::wrapPi(yawNow - g_homeYawRad);
                const bool withinWindow = (hypotf(dTfN, dTfE) < 0.55f) &&
                                          (std::fabs(zCorrNow - g_homeZM) < 0.35f) &&
                                          (std::fabs(dYaw) < 0.30f);
                g_homeMatchEnable = withinWindow;
                if (withinWindow) {
                    float dNedN = 0.0f, dNedE = 0.0f;
                    takeoffFrameToLocalNed(dTfN, dTfE, dNedN, dNedE);
                    const float cyH = cosf(g_homeYawRad);
                    const float syH = sinf(g_homeYawRad);
                    const float dBodyFwd = dNedN * cyH + dNedE * syH;
                    const float dBodyRight = -dNedN * syH + dNedE * cyH;
                    const float bodyY = dBodyFwd / hM;
                    const float bodyX = -dBodyRight / hM;
                    const float radX = cOff * bodyX + sOff * bodyY;
                    const float radY = -sOff * bodyX + cOff * bodyY;
                    constexpr float kWorkScale = 128.0f / 160.0f;
                    g_homePredDxWork = tanf(radX) * g_focalPx * kWorkScale;
                    g_homePredDyWork = tanf(radY) * g_focalPx * kWorkScale;
                    g_homePredRotRad = FLOW_YAW_SIGN * dYaw;
                }
                if (s.home_valid && s.home_inliers >= 6U && s.home_qual >= 75U) {
                    const float radX = atanf(s.home_dx_px / g_focalPx);
                    const float radY = atanf(s.home_dy_px / g_focalPx);
                    const float bodyX = cOff * radX - sOff * radY;
                    const float bodyY = sOff * radX + cOff * radY;
                    const float dBodyFwd = bodyY * hM;
                    const float dBodyRight = -bodyX * hM;
                    const float cyH = cosf(g_homeYawRad);
                    const float syH = sinf(g_homeYawRad);
                    const float dNedN = dBodyFwd * cyH - dBodyRight * syH;
                    const float dNedE = dBodyFwd * syH + dBodyRight * cyH;
                    float visDn = 0.0f, visDe = 0.0f;
                    localNedToTakeoffFrame(dNedN, dNedE, visDn, visDe);
                    const float resN = (g_homeRefN + visDn) - (g_odomN + g_homeCorrN);
                    const float resE = (g_homeRefE + visDe) - (g_odomE + g_homeCorrE);
                    const float resNorm = hypotf(resN, resE);
                    if (std::isfinite(resNorm) && resNorm <= 0.50f) {
                        const float wHuber = (resNorm <= vrb::kHomeHuberDeltaM)
                                                 ? 1.0f
                                                 : (vrb::kHomeHuberDeltaM / resNorm);
                        const float step = vrb::kHomeCenterGain * wHuber;
                        g_homeCorrN += step * resN;
                        g_homeCorrE += step * resE;
                        g_lastHomeErrN = resN;
                        g_lastHomeErrE = resE;
                        g_lastHomeQual = s.home_qual;
                        g_lastHomeMs = now;
                    }
                }
            } else {
                g_homeMatchEnable = false;
            }
        } else {
            g_homeMatchEnable = false;
        }

        const bool fresh = (static_cast<uint64_t>(esp_timer_get_time()) - s.stamp_us) <= MAX_AGE_US;
        const bool rcFresh = (g_lastRcMs != 0) && (now - g_lastRcMs <= 600U);
        const bool inFlowHold = (g_fcCustomMode == COPTER_MODE_FLOWHOLD);
        const bool rcYawActive = inFlowHold && rcFresh &&
            validRc(g_rcCh4Us) && (std::abs(static_cast<int>(g_rcCh4Us) - 1515) > 40);
        const int rpGateThreshUs = rcYawActive ? 110 : 45;
        const bool rcRpMoved = inFlowHold && rcFresh && (
            (validRc(g_rcCh1Us) && std::abs(static_cast<int>(g_rcCh1Us) - 1510) > rpGateThreshUs) ||
            (validRc(g_rcCh2Us) && std::abs(static_cast<int>(g_rcCh2Us) - 1505) > rpGateThreshUs));
        if (rcRpMoved) {
            g_lastGateActiveMs = now;
        }
        const bool holdoff = inFlowHold && (g_lastGateActiveMs != 0) && (now - g_lastGateActiveMs < 150U);
        const bool wantGate = rcRpMoved || holdoff;
        bool keepalive = false;
        if (wantGate) {
            if (g_gateStartMs == 0) {
                g_gateStartMs = now;
                g_lastKeepaliveMs = now;
            } else if (now - g_lastKeepaliveMs >= 3500U) {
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
                if (sendMav(msg)) ++g_flowGatedCnt;
            } else if (s.flow_valid) {
#if DUAL_SWARM_LEADER && (UWB_NODE_ID == 5) && !FLOW_NO_LIDAR
                emitAFlow(s, now, false);
#else
#if FLOW_NO_LIDAR
                const float hM = NOMINAL_HOVER_H_M;
#else
                const bool rangeFresh = (g_lastRangeMs != 0) && (now - g_lastRangeMs <= 600U) && (g_rangeM >= 0.12f);
                const float hM = rangeFresh ? fmaxf(0.15f, fminf(4.0f, g_rangeM)) : NOMINAL_HOVER_H_M;
#endif
                const float omegaZ = (s.dt_us >= 5000U && std::isfinite(s.rot_rad))
                    ? (FLOW_YAW_SIGN * s.rot_rad * (1000000.0f / static_cast<float>(s.dt_us)))
                    : 0.0f;
                const float yawOffRad = g_camYawOffsetDeg * DEG_TO_RAD;
                const float cOff = cosf(yawOffRad);
                const float sOff = sinf(yawOffRad);
                const float vxBody = cOff * s.vx_rad - sOff * s.vy_rad;
                const float vyBody = sOff * s.vx_rad + cOff * s.vy_rad;
                const float vxCg = vxBody + (g_camLeverXM / hM) * omegaZ;
                const float vyCg = vyBody + (g_camLeverYM / hM) * omegaZ;
                const float dtFrameS = (s.dt_us >= 5000U && s.dt_us <= 200000U)
                    ? (static_cast<float>(s.dt_us) * 1e-6f)
                    : 0.033f;
                if (!g_fcArmed) {
                    g_drPosNm = 0.0f;
                    g_drPosEm = 0.0f;
                } else if (s.dt_us >= 5000U && s.dt_us <= 200000U) {
                    const float vBodyFwd = vyCg * hM;
                    const float vBodyRight = -vxCg * hM;
                    const float yawRad = g_visYawValid ? g_visYawRad : (g_yawDeg * DEG_TO_RAD);
                    const float cy = cosf(yawRad);
                    const float sy = sinf(yawRad);
                    g_drPosNm = fmaxf(-20.0f, fminf(20.0f, g_drPosNm + (cy * vBodyFwd - sy * vBodyRight) * dtFrameS));
                    g_drPosEm = fmaxf(-20.0f, fminf(20.0f, g_drPosEm + (sy * vBodyFwd + cy * vBodyRight) * dtFrameS));
                }
                const int16_t flowXInt = static_cast<int16_t>(lroundf(fmaxf(-30000.0f, fminf(30000.0f, vxCg * dtFrameS * 355.0f))));
                const int16_t flowYInt = static_cast<int16_t>(lroundf(fmaxf(-30000.0f, fminf(30000.0f, vyCg * dtFrameS * 355.0f))));
                mavlink_message_t msg;
                mavlink_msg_optical_flow_pack(
                    g_fcSysId, MAV_COMP_COMPANION, &msg,
                    s.stamp_us, 0, flowXInt, flowYInt, NAN, NAN, s.quality, -1.0f, vxCg, vyCg
                );
                if (sendMav(msg)) {
                    ++g_flowSent;
                    if (s.quality >= 50U) g_lastValidFlowMs = now;
                }
#endif
            }
        }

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

    // 5-second valid optical-flow loss failsafe: latch auto-LAND while armed until disarmed
    if (!g_fcArmed) {
        g_armedSinceMs = 0U;
        g_flowFsLand = false;
    } else {
        if (g_armedSinceMs == 0U) g_armedSinceMs = now;
        const uint32_t flowRefMs = (g_lastValidFlowMs > g_armedSinceMs) ? g_lastValidFlowMs : g_armedSinceMs;
        if (fcAlive && (now - flowRefMs >= FLOW_LOSS_LAND_MS)) {
            g_flowFsLand = true;
        }
        if (g_flowFsLand && fcAlive && g_fcCustomMode != COPTER_MODE_LAND &&
            (g_lastFlowFsCmdMs == 0U || now - g_lastFlowFsCmdMs >= 1000U)) {
            g_lastFlowFsCmdMs = now;
            sendCommandLong(MAV_CMD_DO_SET_MODE, static_cast<float>(MAV_MODE_CUSTOM_FLAG),
                            static_cast<float>(COPTER_MODE_LAND));
        }
    }

    tickAirborneVrbSwitch(now, fcAlive);
    if (g_vrbEnable) {
        tickVrbSwarm(now, fcAlive);
    } else {
        tickVrbSwarm(now, fcAlive); // keep 50 Hz peer state broadcast alive even when VRB is standby
        tickLeaderSwarm(now, camOk, fcAlive);
        tickFollowerSwarm(now, fcAlive);
    }

    if (fcAlive && g_lastAttMs != 0 && (now - g_lastAttMs <= 1000U) && (now - g_lastAttEspTxMs >= 100U)) {
        g_lastAttEspTxMs = now;
        dual_swarm::AttitudeTelemPkt apkt{};
        dual_swarm::initHeader(apkt.hdr, dual_swarm::MsgType::AttitudeTelem, uwb_p2p::NODE);
        apkt.seq = ++g_attSeq;
        apkt.roll_deg = g_rollDeg;
        apkt.pitch_deg = g_pitchDeg;
        apkt.yaw_deg = g_yawDeg;
        apkt.valid = 1U;
        apkt.role = uwb_p2p::IS_LEADER ? 1U : ((uwb_p2p::NODE == 7U) ? 3U : 2U);
        sendEspNow(apkt);
    }

    if (now - g_lastTempMs >= 1000U) {
        g_lastTempMs = now;
        g_chipTempC = readChipTempC();
    }
    if (now - g_lastStatusMs >= 200U) { // 5 Hz live JSON telemetry for 3D viewer
        g_lastStatusMs = now;
        printStatusJson();
    }
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1));
}
