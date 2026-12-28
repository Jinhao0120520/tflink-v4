#pragma once

#include <Arduino.h>
#include <DW1000Ng.hpp>
#include <DW1000NgRanging.hpp>
#include <DW1000NgTime.hpp>
#include <DW1000NgUtils.hpp>
#include <SPI.h>
#include <SPIporting.hpp>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <driver/adc.h>
#include <driver/gpio.h>
#include <esp_adc_cal.h>

#ifndef UWB_NODE_ID
#define UWB_NODE_ID 5
#endif

#ifndef DUAL_SWARM_LEADER
#define DUAL_SWARM_LEADER ((UWB_NODE_ID) == 5 ? 1 : 0)
#endif

namespace uwb_p2p {

constexpr uint8_t CS_PIN = 1;
constexpr uint8_t RESET_PIN = 2;
#ifndef UWB_SCK_PIN
#define UWB_SCK_PIN 7
#endif
constexpr uint8_t SCK_PIN = UWB_SCK_PIN;
constexpr uint8_t MISO_PIN = 8;
constexpr uint8_t MOSI_PIN = 9;

constexpr uint8_t NODE = UWB_NODE_ID;
constexpr bool IS_LEADER = (DUAL_SWARM_LEADER != 0);
constexpr uint8_t PEER_NODE = IS_LEADER ? 6 : 5;
static_assert(NODE == 5 || NODE == 6 || NODE == 7, "Swarm UWB expects NODE 5 (Leader A), 6 (Follower B), or 7 (Follower C)");

constexpr uint16_t PAN = 0x9e73;
constexpr uint32_t EXPECTED_DEVICE_ID = 0xDECA0130;
constexpr uint16_t DEFAULT_ANTENNA_DELAY = 16436;

// TCU_FLY_UWB_Paper_AREA_Rev6.docx Table 2 (LEGACY = 0: Ch5 / 6.8 Mbps / 64 MHz PRF / Code 9)
constexpr uint16_t WAIT_US = 4000;
constexpr uint32_t WAIT_MS = 18;
constexpr uint32_t MEASURE_TIMEOUT_MS = 14;
constexpr uint16_t FINAL_DELAY_US = 2300;
constexpr uint16_t SFD_TIMEOUT = 129;
constexpr uint32_t POLL_PERIOD_MS = 45; // 3-slot TDMA: 5->6, 5->7, token 6->7 (~135ms full triangle)

constexpr unsigned WIRE_SIZE = 25;
constexpr unsigned PHASE = 11;
constexpr unsigned TOKEN = 12;
constexpr unsigned DATA = 13;
constexpr uint32_t NO_RANGE = UINT32_MAX;
constexpr int16_t NO_POWER_I16 = -32768; // 0x8000

// 5-pt median + stationary-aware 1D CV Kalman + hysteresis deadband latch (DeltaP NLOS guard)
class RangeFilter {
    struct Sample { float d, variance; uint32_t ms; };
    static constexpr float kMaxSpeed = 2.5f;
    static constexpr uint32_t kMaxGapMs = 1500;
    static constexpr float kHoldBandM = 0.025f;  // +-2.5 cm hold deadband when stationary
    static constexpr float kBreakBandM = 0.045f; // 4.5 cm break-out threshold to follow real motion
    static constexpr unsigned kJumpConfirmCount = 4U;
    Sample window_[5]{}, candidates_[kJumpConfirmCount]{};
    unsigned count_ = 0, candidateCount_ = 0;
    bool tracking_ = false;
    uint32_t filterMs_ = 0;
    float d_ = 0.0f, v_ = 0.0f, p00_ = 0.0f, p01_ = 0.0f, p11_ = 0.0f;
    bool hasHeld_ = false;
    bool holdLocked_ = false;
    float heldD_ = 0.0f;
    float prevCand_ = 0.0f;
    uint8_t moveStreak_ = 0;
    uint8_t stillStreak_ = 0;

    static bool plausible(const Sample& prev, const Sample& next) {
        const uint32_t dt = next.ms - prev.ms;
        return dt > 0 && dt <= kMaxGapMs &&
               std::fabs(next.d - prev.d) <= 0.20f + kMaxSpeed * (static_cast<float>(dt) * 0.001f);
    }

public:
    const char* update(float metres, float deltaDb, uint32_t ms, float& filtered, float& speed) {
        if (!std::isfinite(metres) || metres <= 0.02f || metres >= 80.0f ||
            !std::isfinite(deltaDb) || deltaDb >= 13.5f) {
            candidateCount_ = 0;
            if (!std::isfinite(deltaDb)) return "rf_invalid";
            return deltaDb >= 13.5f ? "nlos" : "range_invalid";
        }
        const float sigma = (deltaDb < 6.0f) ? 0.04f : ((deltaDb < 10.0f) ? 0.10f : 0.16f);
        const Sample sample{metres, sigma * sigma, ms};
        if (count_ > 0U) {
            const Sample& last = window_[count_ - 1U];
            const uint32_t elapsed = ms - last.ms;
            if (!elapsed || elapsed >= 0x80000000u) return "time_order";
            if (elapsed > kMaxGapMs) {
                *this = RangeFilter{};
            } else if (!plausible(last, sample)) {
                if (deltaDb >= 10.0f) {
                    candidateCount_ = 0;
                    return "jump";
                }
                if (candidateCount_ &&
                    (!plausible(candidates_[candidateCount_ - 1U], sample) ||
                     std::fabs(sample.d - candidates_[candidateCount_ - 1U].d) > 0.18f)) {
                    candidateCount_ = 0;
                }
                if (candidateCount_ < kJumpConfirmCount) {
                    candidates_[candidateCount_++] = sample;
                    return "jump";
                }
                for (unsigned i = 0; i < kJumpConfirmCount; ++i) {
                    window_[i] = candidates_[i];
                }
                count_ = kJumpConfirmCount;
                tracking_ = false;
            }
        }
        candidateCount_ = 0;
        if (count_ == 5U) {
            for (unsigned i = 0; i < 4U; ++i) window_[i] = window_[i + 1U];
            count_ = 4;
        }
        window_[count_++] = sample;
        if (count_ < 5U) return "warming";

        // 5-element insertion sort for robust multipath median rejection
        float vals[5] = {window_[0].d, window_[1].d, window_[2].d, window_[3].d, window_[4].d};
        for (unsigned i = 1; i < 5U; ++i) {
            const float key = vals[i];
            int j = static_cast<int>(i) - 1;
            while (j >= 0 && vals[j] > key) {
                vals[j + 1] = vals[j];
                --j;
            }
            vals[j + 1] = key;
        }
        const float z = vals[2];
        const uint32_t midMs = window_[2].ms;
        float r = window_[0].variance;
        for (unsigned i = 1; i < 5U; ++i) r = std::fmax(r, window_[i].variance);

        bool stationary = false;
        if (!tracking_) {
            tracking_ = true;
            d_ = z;
            v_ = 0.0f;
            p00_ = r;
            p01_ = 0.0f;
            p11_ = 0.25f;
            stationary = true;
        } else {
            const float dt = static_cast<float>(midMs - filterMs_) * 0.001f;
            const float h = 0.5f * dt * dt;
            const float predicted = d_ + dt * v_;
            const float residual = z - predicted;
            const float projectedVar = p00_ + 2.0f * dt * p01_ + dt * dt * p11_;
            if (std::fabs(residual) > 0.18f && residual * residual > 9.0f * (projectedVar + r)) {
                p11_ = std::fmax(p11_, 0.25f);
            }
            stationary = (std::fabs(residual) < 0.045f) && (std::fabs(v_) < 0.08f);
            const float accelVar = stationary ? 0.00004f : 0.025f;
            const float a00 = p00_ + 2.0f * dt * p01_ + dt * dt * p11_ + h * h * accelVar;
            const float a01 = p01_ + dt * p11_ + h * dt * accelVar;
            const float a11 = p11_ + dt * dt * accelVar;
            const float invS = 1.0f / (a00 + r);
            d_ = predicted + a00 * invS * residual;
            v_ = std::fmax(-1.2f, std::fmin(1.2f, v_ + a01 * invS * residual));
            p00_ = r * a00 * invS;
            p01_ = r * a01 * invS;
            p11_ = a11 - a01 * a01 * invS;
            if (stationary) {
                v_ *= 0.80f;
            } else if ((z - d_) * v_ < -0.003f) {
                v_ *= 0.40f;
            }
        }
        filterMs_ = midMs;
        // Omit velocity forward projection across 130 ms median lag to prevent stop overshoot
        const float cand = std::fmax(0.0f, d_);

        // Output hysteresis deadband latch: freeze micro-jitter while hovering, unlock on real motion
        if (!hasHeld_) {
            heldD_ = cand;
            prevCand_ = cand;
            hasHeld_ = true;
            holdLocked_ = true;
            moveStreak_ = 0;
            stillStreak_ = 0;
        } else if (holdLocked_) {
            const float diff = std::fabs(cand - heldD_);
            if (diff <= kHoldBandM) {
                moveStreak_ = 0;
            } else if (diff >= kBreakBandM) {
                if (++moveStreak_ >= 2U) {
                    holdLocked_ = false;
                    heldD_ = cand;
                    moveStreak_ = 0;
                    stillStreak_ = 0;
                }
            } else {
                if (++moveStreak_ >= 4U) {
                    heldD_ += 0.25f * (cand - heldD_);
                    moveStreak_ = 0;
                }
            }
        } else {
            heldD_ = cand;
            if (std::fabs(v_) < 0.06f && std::fabs(cand - prevCand_) < 0.015f) {
                if (++stillStreak_ >= 4U) {
                    holdLocked_ = true;
                    stillStreak_ = 0;
                    moveStreak_ = 0;
                }
            } else {
                stillStreak_ = 0;
            }
        }
        prevCand_ = cand;
        filtered = heldD_;
        speed = holdLocked_ ? 0.0f : v_;
        return nullptr;
    }
};

struct UwbP2pSnapshot {
    bool chip_ready = false;
    bool lde_verified = false;
    uint32_t device_id = 0;
    uint16_t antenna_delay = DEFAULT_ANTENNA_DELAY;
    uint32_t attempts = 0;
    uint32_t ok_count = 0;
    uint32_t reject_count = 0;
    bool valid = false;
    float raw_m = NAN;
    float filt_m = NAN;
    float speed_mps = 0.0f;
    float rssi_dbm = NAN;
    float fp_dbm = NAN;
    float delta_db = NAN;
    uint32_t last_ok_ms = 0;
    const char* radio_stage = "init";
    const char* reject_reason = "none";
    float peer_raw_m[3] = {NAN, NAN, NAN};
    float peer_filt_m[3] = {NAN, NAN, NAN};
    float peer_delta_db[3] = {NAN, NAN, NAN};
    uint32_t peer_ok_ms[3] = {0, 0, 0};
    uint32_t peer_ok_cnt[3] = {0, 0, 0};
    uint32_t peer_raw_ms[3] = {0, 0, 0};
    uint32_t peer_raw_cnt[3] = {0, 0, 0};
};

namespace detail {

enum class Phase : uint8_t { Poll = 1, Response, Final, Result, Token };
using Frame = byte[WIRE_SIZE];

// Paper Table 2: Channel 5, 6.8 Mbps, 64 MHz PRF, Preamble 128, Code 9, Standard SFD
const device_configuration_t RADIO_CONFIG = {
    false,
    false,
    true,
    true,
    false,
    SFDMode::STANDARD_SFD,
    Channel::CHANNEL_5,
    DataRate::RATE_6800KBPS,
    PulseFrequency::FREQ_64MHZ,
    PreambleLength::LEN_128,
    PreambleCode::CODE_9
};

const frame_filtering_configuration_t FRAME_FILTER = {
    false, false, true, false, false, false, false, false
};

static QueueHandle_t g_snapQueue = nullptr;
static QueueHandle_t g_delayQueue = nullptr;
static TaskHandle_t g_taskHandle = nullptr;
static std::atomic<bool> g_pauseActive{false};
static std::atomic<uint32_t> g_pauseUntilMs{0};
static std::atomic<bool> g_diagReq{false};
static std::atomic<bool> g_diagBusy{false};
static std::atomic<uint8_t> g_manualPollTarget{0};

static bool chipReady = false;
static bool ldeVerified = false;
static uint8_t g_sckPin = SCK_PIN;
static uint8_t spiMode = SPI_MODE0;
static uint32_t deviceId = 0;
static uint16_t antennaDelay = DEFAULT_ANTENNA_DELAY;
static uint8_t macSequence = 0;
static uint8_t exchangeSequence = 0;
static const char* radioStage = "identify";
static RangeFilter g_peerFilters[3];
static UwbP2pSnapshot g_snap{};
static uint8_t g_tdmaSlot = 0;

inline void resetModule() {
    digitalWrite(RESET_PIN, LOW);
    pinMode(RESET_PIN, OUTPUT_OPEN_DRAIN);
    vTaskDelay(pdMS_TO_TICKS(2));
    pinMode(RESET_PIN, INPUT);
    vTaskDelay(pdMS_TO_TICKS(10));
}

inline uint32_t readShortRegister(byte header, uint32_t speed) {
    uint32_t id = 0;
    SPI.beginTransaction(SPISettings(speed, MSBFIRST, spiMode));
    digitalWrite(CS_PIN, LOW);
    delayMicroseconds(5);
    SPI.transfer(header);
    for (unsigned i = 0; i < 4; ++i) {
        id |= static_cast<uint32_t>(SPI.transfer(0x00)) << (8 * i);
    }
    digitalWrite(CS_PIN, HIGH);
    SPI.endTransaction();
    return id;
}

inline uint32_t readDeviceId() {
    return readShortRegister(0x00, 1000000);
}

inline void publishSnapshot() {
    g_snap.chip_ready = chipReady;
    g_snap.lde_verified = ldeVerified;
    g_snap.device_id = deviceId;
    g_snap.antenna_delay = antennaDelay;
    g_snap.radio_stage = radioStage;
    if (g_snapQueue) {
        xQueueOverwrite(g_snapQueue, &g_snap);
    }
}

inline void checkRadio() {
    if (!chipReady) resetModule();
    deviceId = readDeviceId();
    if (deviceId != EXPECTED_DEVICE_ID) {
        chipReady = false;
        for (uint8_t candidate : {SPI_MODE0, SPI_MODE1, SPI_MODE2, SPI_MODE3}) {
            spiMode = candidate;
            deviceId = readDeviceId();
            if (deviceId == EXPECTED_DEVICE_ID && readDeviceId() == EXPECTED_DEVICE_ID) break;
        }
    }
    if (deviceId != EXPECTED_DEVICE_ID) {
        radioStage = "identify";
        return;
    }
    if (chipReady) return;

    radioStage = "post_reset_id";
    SPIporting::setSPImode(spiMode);
    DW1000Ng::initializeNoInterrupt(CS_PIN, RESET_PIN);
    if (readDeviceId() != EXPECTED_DEVICE_ID) return;

    radioStage = "leading_edge";
    DW1000Ng::applyConfiguration(RADIO_CONFIG);
    ldeVerified = DW1000Ng::configureLeadingEdge(9, true);
    if (!ldeVerified) {
        ldeVerified = DW1000Ng::configureLeadingEdge(13, false);
    }

    radioStage = "pan_readback";
    DW1000Ng::setNetworkId(PAN);
    DW1000Ng::setDeviceAddress(NODE);
    byte network[2], address[2];
    DW1000Ng::getNetworkId(network);
    DW1000Ng::getDeviceAddress(address);
    if (network[0] != (PAN & 0xff) || network[1] != (PAN >> 8) ||
        address[0] != NODE || address[1] != 0) {
        return;
    }

    DW1000Ng::enableFrameFiltering(FRAME_FILTER);
    DW1000Ng::setAntennaDelay(antennaDelay);
    DW1000Ng::setPreambleDetectionTimeout(0);
    DW1000Ng::setSfdDetectionTimeout(SFD_TIMEOUT);
    DW1000Ng::setReceiveFrameWaitTimeoutPeriod(WAIT_US);
    DW1000Ng::startReceive();
    chipReady = true;
    radioStage = ldeVerified ? "ready" : "leading_edge_unverified";
}

inline void makeFrame(Frame& frame, uint8_t destination, Phase phase, uint8_t token) {
    memset(frame, 0, sizeof(frame));
    frame[0] = 0x41;
    frame[1] = 0x88;
    frame[2] = ++macSequence;
    frame[3] = static_cast<byte>(PAN & 0xff);
    frame[4] = static_cast<byte>(PAN >> 8);
    frame[5] = destination;
    frame[7] = NODE;
    frame[9] = 0xD6;
    frame[10] = 0xA2;
    frame[PHASE] = static_cast<byte>(phase);
    frame[TOKEN] = token;
}

inline bool readFrame(Frame& frame) {
    DW1000Ng::clearReceiveStatus();
    if (DW1000Ng::getReceivedDataLength() != sizeof(frame)) return false;
    DW1000Ng::getReceivedData(frame, sizeof(frame));
    const uint8_t src = frame[7];
    return frame[0] == 0x41 && frame[1] == 0x88 &&
           frame[3] == (PAN & 0xff) && frame[4] == (PAN >> 8) &&
           frame[5] == NODE && frame[6] == 0 &&
           (src == 5 || src == 6 || src == 7) && src != NODE && frame[8] == 0 &&
           frame[9] == 0xD6 && frame[10] == 0xA2;
}

inline bool transmit(Frame& frame, TransmitMode mode = TransmitMode::IMMEDIATE) {
    DW1000Ng::clearTransmitStatus();
    DW1000Ng::setTransmitData(frame, sizeof(frame));
    DW1000Ng::startTransmit(mode);
    const uint32_t started = millis();
    uint32_t lastYieldMs = started;
    while (!DW1000Ng::isTransmitDone()) {
        const uint32_t cur = millis();
        if (cur - started >= WAIT_MS) {
            DW1000Ng::forceTRxOff();
            return false;
        }
        if (cur != lastYieldMs) {
            lastYieldMs = cur;
            taskYIELD();
        }
    }
    DW1000Ng::clearTransmitStatus();
    return true;
}

inline bool receive(Frame& frame, uint8_t sender, Phase phase, uint8_t token,
                    bool alreadyListening = false, uint32_t timeoutMs = WAIT_MS) {
    if (!alreadyListening) DW1000Ng::startReceive();
    const uint32_t started = millis();
    uint32_t lastYieldMs = started;
    while (millis() - started < timeoutMs) {
        if (DW1000Ng::isReceiveDone()) {
            if (readFrame(frame) && frame[7] == sender &&
                frame[PHASE] == static_cast<byte>(phase) && frame[TOKEN] == token) {
                return true;
            }
        } else if (DW1000Ng::isReceiveFailed()) {
            DW1000Ng::clearReceiveFailedStatus();
        } else if (DW1000Ng::isReceiveTimeout()) {
            DW1000Ng::clearReceiveTimeoutStatus();
        } else {
            const uint32_t cur = millis();
            if (cur != lastYieldMs) {
                lastYieldMs = cur;
                taskYIELD();
            }
            continue;
        }
        DW1000Ng::startReceive();
    }
    DW1000Ng::forceTRxOff();
    return false;
}

inline int16_t encodePower(float power) {
    if (!std::isfinite(power) || power < -3000.0f || power > 3000.0f) return NO_POWER_I16;
    return static_cast<int16_t>(lroundf(power * 10.0f));
}

inline void applyFilteredObservation(uint8_t peerNode, float rawM, float rxDbm, float fpDbm, uint32_t nowMs) {
    if (peerNode < 5 || peerNode > 7) return;
    const unsigned slot = static_cast<unsigned>(peerNode - 5);
    const float deltaDb = (std::isfinite(rxDbm) && std::isfinite(fpDbm)) ? (rxDbm - fpDbm) : NAN;
    g_snap.peer_raw_m[slot] = rawM;
    g_snap.peer_delta_db[slot] = deltaDb;
    g_snap.peer_raw_ms[slot] = nowMs;
    ++g_snap.peer_raw_cnt[slot];

    // Keep legacy scalar snapshot synced with primary edge (B=6 for A, A=5 for B/C) or active fallback edge
    const bool hasPrimary = IS_LEADER ? (g_snap.peer_ok_ms[1] != 0U) : (g_snap.peer_ok_ms[0] != 0U);
    const bool updateLegacy = (IS_LEADER && peerNode == 6) || (!IS_LEADER && peerNode == 5) || !hasPrimary;
    if (updateLegacy) {
        g_snap.raw_m = rawM;
        g_snap.rssi_dbm = rxDbm;
        g_snap.fp_dbm = fpDbm;
        g_snap.delta_db = deltaDb;
    }

    float filtM = 0.0f, speedMps = 0.0f;
    const char* reason = g_peerFilters[slot].update(rawM, deltaDb, nowMs, filtM, speedMps);
    if (reason == nullptr) {
        g_snap.peer_filt_m[slot] = filtM;
        g_snap.peer_ok_ms[slot] = nowMs;
        ++g_snap.peer_ok_cnt[slot];
        ++g_snap.ok_count;
        g_snap.reject_reason = "none";
        if (updateLegacy) {
            g_snap.filt_m = filtM;
            g_snap.speed_mps = speedMps;
            g_snap.last_ok_ms = nowMs;
            g_snap.valid = true;
        }
    } else {
        ++g_snap.reject_count;
        g_snap.reject_reason = reason;
    }
}

// Responder (NODE 6 or 7): handles Poll -> Response -> Final -> Result, updating per-peer filter
inline void respond(const Frame& poll) {
    const uint8_t peer = poll[7];
    const uint8_t token = poll[TOKEN];
    const uint64_t pollRx = DW1000Ng::getReceiveTimestamp();

    Frame frame;
    makeFrame(frame, peer, Phase::Response, token);
    if (!transmit(frame)) return;
    const uint64_t responseTx = DW1000Ng::getTransmitTimestamp();
    if (!receive(frame, peer, Phase::Final, token)) return;

    const uint64_t finalRx = DW1000Ng::getReceiveTimestamp();
    const uint64_t pollTx = DW1000NgUtils::bytesAsValue(&frame[DATA], 4);
    const uint64_t responseRx = DW1000NgUtils::bytesAsValue(&frame[DATA + 4], 4);
    const uint64_t finalTx = DW1000NgUtils::bytesAsValue(&frame[DATA + 8], 4);
    const double uncorrected = DW1000NgRanging::computeRangeAsymmetric(
        pollTx, pollRx, responseTx, responseRx, finalTx, finalRx);
    const double distance = DW1000NgRanging::correctRange(uncorrected);

    const float rxDbm = DW1000Ng::getReceivePower();
    const float fpDbm = DW1000Ng::getFirstPathPower();
    const uint16_t rssi = static_cast<uint16_t>(encodePower(rxDbm));
    const uint16_t fp = static_cast<uint16_t>(encodePower(fpDbm));
    const uint32_t mm = (std::isfinite(distance) && distance > 0.0 && distance < 250.0)
        ? static_cast<uint32_t>(lround(distance * 1000.0)) : NO_RANGE;

    makeFrame(frame, peer, Phase::Result, token);
    DW1000NgUtils::writeValueToBytes(&frame[DATA], mm, 4);
    DW1000NgUtils::writeValueToBytes(&frame[DATA + 4], rssi, 2);
    DW1000NgUtils::writeValueToBytes(&frame[DATA + 6], fp, 2);
    if (transmit(frame)) {
        ++g_snap.attempts;
        if (mm != NO_RANGE) {
            applyFilteredObservation(peer, static_cast<float>(mm) * 0.001f, rxDbm, fpDbm, millis());
        } else {
            ++g_snap.reject_count;
            g_snap.reject_reason = "no_range";
        }
        publishSnapshot();
    }
}

// Initiator (NODE 5 or delegated NODE 6): initiates Poll -> Response -> Final -> Result with targetNode
inline const char* measurePeer(uint8_t targetNode, uint8_t token, Frame& result, int16_t& rssiOut, int16_t& fpOut) {
    rssiOut = NO_POWER_I16;
    fpOut = NO_POWER_I16;

    Frame frame;
    DW1000Ng::forceTRxOff();
    DW1000Ng::clearReceiveStatus();

    struct AutoReceive {
        AutoReceive() { DW1000Ng::setWait4Response(1); }
        ~AutoReceive() { DW1000Ng::setWait4Response(0); }
    } autoReceive;

    DW1000Ng::clearReceiveFailedStatus();
    DW1000Ng::clearReceiveTimeoutStatus();

    makeFrame(frame, targetNode, Phase::Poll, token);
    if (!transmit(frame)) return "poll_tx_timeout";
    const uint64_t pollTx = DW1000Ng::getTransmitTimestamp();
    if (!receive(frame, targetNode, Phase::Response, token, true, MEASURE_TIMEOUT_MS)) {
        return "response_timeout";
    }
    const uint64_t responseRx = DW1000Ng::getReceiveTimestamp();

    const uint64_t finalScheduled = (DW1000Ng::getSystemTimestamp() +
        DW1000NgTime::microsecondsToUWBTime(FINAL_DELAY_US)) & ~0x1ffULL;
    byte schedule[5];
    DW1000NgUtils::writeValueToBytes(schedule, finalScheduled, sizeof(schedule));
    DW1000Ng::setDelayedTRX(schedule);

    makeFrame(frame, targetNode, Phase::Final, token);
    DW1000NgUtils::writeValueToBytes(&frame[DATA], pollTx, 4);
    DW1000NgUtils::writeValueToBytes(&frame[DATA + 4], responseRx, 4);
    DW1000NgUtils::writeValueToBytes(
        &frame[DATA + 8], finalScheduled + DW1000Ng::getTxAntennaDelay(), 4);
    if (!transmit(frame, TransmitMode::DELAYED)) return "final_tx_timeout";
    if (!receive(result, targetNode, Phase::Result, token, true, MEASURE_TIMEOUT_MS)) {
        return "result_timeout";
    }

    rssiOut = static_cast<int16_t>(DW1000NgUtils::bytesAsValue(&result[DATA + 4], 2));
    fpOut = static_cast<int16_t>(DW1000NgUtils::bytesAsValue(&result[DATA + 6], 2));
    return nullptr;
}

inline uint32_t readDevIdOnPins(uint8_t csPin, uint8_t sckPin, uint8_t misoPin, uint8_t mosiPin,
                                uint32_t hz, uint8_t mode) {
    pinMode(csPin, OUTPUT);
    digitalWrite(csPin, HIGH);
    SPI.end();
    SPI.begin(sckPin, misoPin, mosiPin, csPin);
    uint32_t id = 0;
    SPI.beginTransaction(SPISettings(hz, MSBFIRST, mode));
    digitalWrite(csPin, LOW);
    delayMicroseconds(10);
    SPI.transfer(0x00);
    for (unsigned i = 0; i < 4; ++i) {
        id |= static_cast<uint32_t>(SPI.transfer(0x00)) << (8 * i);
    }
    digitalWrite(csPin, HIGH);
    SPI.endTransaction();
    return id;
}

inline void probeSpiCombo(const char* label, uint8_t csPin, uint8_t rstPin,
                          uint8_t sckPin, uint8_t misoPin, uint8_t mosiPin,
                          uint32_t hz, bool doReset) {
    pinMode(csPin, OUTPUT);
    digitalWrite(csPin, HIGH);
    if (doReset) {
        digitalWrite(rstPin, LOW);
        pinMode(rstPin, OUTPUT_OPEN_DRAIN);
        vTaskDelay(pdMS_TO_TICKS(5));
        pinMode(rstPin, INPUT);
        vTaskDelay(pdMS_TO_TICKS(20));
    } else {
        pinMode(rstPin, INPUT);
    }
    const int rstLvl = digitalRead(rstPin);
    uint32_t vals[4] = {};
    const uint8_t modes[4] = {SPI_MODE0, SPI_MODE1, SPI_MODE2, SPI_MODE3};
    for (int i = 0; i < 4; ++i) {
        vals[i] = readDevIdOnPins(csPin, sckPin, misoPin, mosiPin, hz, modes[i]);
    }
    if (Serial) {
        Serial.printf("UWB_DIAG_SPI label=%s cs=%u rst=%u sck=%u miso=%u mosi=%u hz=%lu rst_lvl=%d "
                      "m0=0x%08lX m1=0x%08lX m2=0x%08lX m3=0x%08lX\n",
                      label, csPin, rstPin, sckPin, misoPin, mosiPin,
                      static_cast<unsigned long>(hz), rstLvl,
                      static_cast<unsigned long>(vals[0]),
                      static_cast<unsigned long>(vals[1]),
                      static_cast<unsigned long>(vals[2]),
                      static_cast<unsigned long>(vals[3]));
    }
    vTaskDelay(pdMS_TO_TICKS(5));
}

inline uint8_t bbTransferByte(uint8_t sckPin, uint8_t misoPin, uint8_t mosiPin,
                              uint8_t outByte, uint8_t cpol, bool cpha) {
    uint8_t inByte = 0;
    const uint8_t active = cpol ? LOW : HIGH;
    for (int bit = 7; bit >= 0; --bit) {
        const uint8_t outBit = (outByte & (1U << bit)) ? HIGH : LOW;
        if (!cpha) {
            digitalWrite(mosiPin, outBit);
            delayMicroseconds(10);
            digitalWrite(sckPin, active);
            delayMicroseconds(10);
            if (digitalRead(misoPin)) inByte |= static_cast<uint8_t>(1U << bit);
            digitalWrite(sckPin, cpol);
        } else {
            digitalWrite(sckPin, active);
            digitalWrite(mosiPin, outBit);
            delayMicroseconds(10);
            digitalWrite(sckPin, cpol);
            delayMicroseconds(10);
            if (digitalRead(misoPin)) inByte |= static_cast<uint8_t>(1U << bit);
        }
    }
    return inByte;
}

inline uint32_t bitbangReadDevId(uint8_t csPin, uint8_t sckPin, uint8_t misoPin,
                                 uint8_t mosiPin, uint8_t mode) {
    const uint8_t cpol = (mode == 2 || mode == 3) ? HIGH : LOW;
    const bool cpha = (mode == 1 || mode == 3);
    pinMode(csPin, OUTPUT);
    pinMode(sckPin, OUTPUT);
    pinMode(mosiPin, OUTPUT);
    pinMode(misoPin, INPUT);
    digitalWrite(csPin, HIGH);
    digitalWrite(sckPin, cpol);
    digitalWrite(mosiPin, LOW);
    delayMicroseconds(20);
    digitalWrite(csPin, LOW);
    delayMicroseconds(20);
    (void)bbTransferByte(sckPin, misoPin, mosiPin, 0x00, cpol, cpha);
    uint32_t id = 0;
    for (unsigned i = 0; i < 4; ++i) {
        id |= static_cast<uint32_t>(bbTransferByte(sckPin, misoPin, mosiPin, 0x00, cpol, cpha)) << (8 * i);
    }
    digitalWrite(csPin, HIGH);
    delayMicroseconds(20);
    pinMode(sckPin, INPUT);
    pinMode(mosiPin, INPUT);
    return id;
}

inline void probeBitbangCombo(const char* label, uint8_t csPin, uint8_t sckPin,
                              uint8_t misoPin, uint8_t mosiPin) {
    uint32_t vals[4] = {};
    for (uint8_t m = 0; m < 4; ++m) {
        vals[m] = bitbangReadDevId(csPin, sckPin, misoPin, mosiPin, m);
    }
    if (Serial) {
        Serial.printf("UWB_DIAG_BB label=%s cs=%u sck=%u miso=%u mosi=%u "
                      "m0=0x%08lX m1=0x%08lX m2=0x%08lX m3=0x%08lX\n",
                      label, csPin, sckPin, misoPin, mosiPin,
                      static_cast<unsigned long>(vals[0]),
                      static_cast<unsigned long>(vals[1]),
                      static_cast<unsigned long>(vals[2]),
                      static_cast<unsigned long>(vals[3]));
    }
    vTaskDelay(pdMS_TO_TICKS(5));
}

inline void runSpiDiagnostic() {
    g_diagBusy.store(true, std::memory_order_release);
    SPI.end();
    pinMode(21, OUTPUT);
    digitalWrite(21, HIGH); // Keep Sense SD_CS/LED deasserted during SPI bus probe
    if (Serial) Serial.println("{\"type\":\"uwb_diag_start\"}");
    vTaskDelay(pdMS_TO_TICKS(5));

    // 1. ADC1 millivolt measurements keeping internal pull-up/pull-down enabled (bypassing pinMode(ANALOG) reset)
    esp_adc_cal_characteristics_t adcChars{};
    esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTEN_DB_12, ADC_WIDTH_BIT_12, 1100, &adcChars);
    adc1_config_width(ADC_WIDTH_BIT_12);
    const uint8_t mvPins[] = {1, 2, g_sckPin, 8, 9, 7};
    for (size_t idx = 0; idx < sizeof(mvPins); ++idx) {
        if (idx == 5 && g_sckPin == 7) continue;
        const uint8_t pin = mvPins[idx];
        const auto ch = static_cast<adc1_channel_t>(pin - 1); // ESP32-S3: GPIO1..9 -> ADC1_CH0..8
        const auto g = static_cast<gpio_num_t>(pin);
        adc1_config_channel_atten(ch, ADC_ATTEN_DB_12);
        gpio_pullup_dis(g);
        gpio_pulldown_dis(g);
        delayMicroseconds(150);
        const uint32_t mvRaw = esp_adc_cal_raw_to_voltage(adc1_get_raw(ch), &adcChars);
        gpio_pullup_en(g);
        delayMicroseconds(150);
        const uint32_t mvPu = esp_adc_cal_raw_to_voltage(adc1_get_raw(ch), &adcChars);
        gpio_pullup_dis(g);
        gpio_pulldown_en(g);
        delayMicroseconds(150);
        const uint32_t mvPd = esp_adc_cal_raw_to_voltage(adc1_get_raw(ch), &adcChars);
        gpio_pulldown_dis(g);
        pinMode(pin, INPUT);
        if (Serial) {
            Serial.printf("UWB_DIAG_MV gpio=%u mv_raw=%lu mv_pu=%lu mv_pd=%lu\n",
                          pin,
                          static_cast<unsigned long>(mvRaw),
                          static_cast<unsigned long>(mvPu),
                          static_cast<unsigned long>(mvPd));
        }
        vTaskDelay(pdMS_TO_TICKS(3));
    }

    // 2. Safe active drive readback ONLY on DW1000 pure input pins (never push-pull RST!)
    for (uint8_t pin : {CS_PIN, g_sckPin, MOSI_PIN}) {
        gpio_set_direction(static_cast<gpio_num_t>(pin), GPIO_MODE_INPUT_OUTPUT);
        gpio_set_level(static_cast<gpio_num_t>(pin), 1);
        delayMicroseconds(100);
        const int drvHi = gpio_get_level(static_cast<gpio_num_t>(pin));
        gpio_set_level(static_cast<gpio_num_t>(pin), 0);
        delayMicroseconds(100);
        const int drvLo = gpio_get_level(static_cast<gpio_num_t>(pin));
        pinMode(pin, INPUT);
        if (Serial) {
            Serial.printf("UWB_DIAG_DRV gpio=%u hi=%d lo=%d\n", pin, drvHi, drvLo);
        }
        vTaskDelay(pdMS_TO_TICKS(3));
    }

    // 3. DW1000 open-drain reset (10 ms) + SLEEP wake pulse on CS (1 ms low) + 50 kHz bit-bang SPI
    digitalWrite(RESET_PIN, LOW);
    pinMode(RESET_PIN, OUTPUT_OPEN_DRAIN);
    vTaskDelay(pdMS_TO_TICKS(10));
    pinMode(RESET_PIN, INPUT);
    vTaskDelay(pdMS_TO_TICKS(25));

    pinMode(CS_PIN, OUTPUT);
    digitalWrite(CS_PIN, LOW);
    vTaskDelay(pdMS_TO_TICKS(1));
    digitalWrite(CS_PIN, HIGH);
    vTaskDelay(pdMS_TO_TICKS(10));

    probeBitbangCombo("bb_std",         CS_PIN,    g_sckPin, MISO_PIN, MOSI_PIN);
    probeBitbangCombo("bb_swap_io",     CS_PIN,    g_sckPin, MOSI_PIN, MISO_PIN);
    probeBitbangCombo("bb_swap_cs_rst", RESET_PIN, g_sckPin, MISO_PIN, MOSI_PIN);

    const uint8_t pins[] = {1, 2, 3, 4, 5, 6, 7, 8, 9};
    for (uint8_t pin : pins) {
        pinMode(pin, INPUT);
        delayMicroseconds(50);
        const int raw = digitalRead(pin);
        pinMode(pin, INPUT_PULLUP);
        delayMicroseconds(50);
        const int pu = digitalRead(pin);
        pinMode(pin, INPUT_PULLDOWN);
        delayMicroseconds(50);
        const int pd = digitalRead(pin);
        pinMode(pin, INPUT);
        if (Serial) {
            Serial.printf("UWB_DIAG_PIN gpio=%u raw=%d pu=%d pd=%d\n", pin, raw, pu, pd);
        }
        vTaskDelay(pdMS_TO_TICKS(3));
    }

    pinMode(CS_PIN, OUTPUT);
    digitalWrite(CS_PIN, HIGH);
    pinMode(MISO_PIN, INPUT_PULLUP);
    delayMicroseconds(50);
    const int hiPu = digitalRead(MISO_PIN);
    pinMode(MISO_PIN, INPUT_PULLDOWN);
    delayMicroseconds(50);
    const int hiPd = digitalRead(MISO_PIN);

    digitalWrite(CS_PIN, LOW);
    pinMode(MISO_PIN, INPUT_PULLUP);
    delayMicroseconds(50);
    const int loPu = digitalRead(MISO_PIN);
    pinMode(MISO_PIN, INPUT_PULLDOWN);
    delayMicroseconds(50);
    const int loPd = digitalRead(MISO_PIN);

    digitalWrite(CS_PIN, HIGH);
    pinMode(MISO_PIN, INPUT);
    if (Serial) {
        Serial.printf("UWB_DIAG_CS_MISO cs_hi=(pu=%d,pd=%d) cs_lo=(pu=%d,pd=%d)\n",
                      hiPu, hiPd, loPu, loPd);
    }
    vTaskDelay(pdMS_TO_TICKS(5));

    probeSpiCombo("std_200k_rst",   CS_PIN,    RESET_PIN, g_sckPin, MISO_PIN, MOSI_PIN,  200000UL, true);
    probeSpiCombo("std_1M_norst",   CS_PIN,    RESET_PIN, g_sckPin, MISO_PIN, MOSI_PIN, 1000000UL, false);
    probeSpiCombo("swap_miso_mosi", CS_PIN,    RESET_PIN, g_sckPin, MOSI_PIN, MISO_PIN,  200000UL, true);
    probeSpiCombo("swap_cs_rst",    RESET_PIN, CS_PIN,    g_sckPin, MISO_PIN, MOSI_PIN,  200000UL, true);
    if (g_sckPin != 3) probeSpiCombo("cs_d2_g3", 3, RESET_PIN, g_sckPin, MISO_PIN, MOSI_PIN, 200000UL, false);
    if (g_sckPin != 4) probeSpiCombo("cs_d3_g4", 4, RESET_PIN, g_sckPin, MISO_PIN, MOSI_PIN, 200000UL, false);
    if (g_sckPin != 5) probeSpiCombo("cs_d4_g5", 5, RESET_PIN, g_sckPin, MISO_PIN, MOSI_PIN, 200000UL, false);
    if (g_sckPin != 6) probeSpiCombo("cs_d5_g6", 6, RESET_PIN, g_sckPin, MISO_PIN, MOSI_PIN, 200000UL, false);

    SPI.end();
    for (uint8_t pin : {3, 4, 5, 6}) {
        if (pin != g_sckPin) pinMode(pin, INPUT);
    }
    pinMode(RESET_PIN, INPUT);
    pinMode(CS_PIN, OUTPUT);
    digitalWrite(CS_PIN, HIGH);
    SPI.begin(g_sckPin, MISO_PIN, MOSI_PIN, CS_PIN);
    chipReady = false;
    checkRadio();
    publishSnapshot();
    if (Serial) Serial.println("{\"type\":\"uwb_diag_done\"}");
    g_diagBusy.store(false, std::memory_order_release);
}

inline void uwbTask(void*) {
    pinMode(CS_PIN, OUTPUT);
    digitalWrite(CS_PIN, HIGH);
    SPI.begin(g_sckPin, MISO_PIN, MOSI_PIN, CS_PIN);
    checkRadio();
    publishSnapshot();

    uint32_t lastCheckMs = millis();
    uint32_t lastPollMs = 0;

    for (;;) {
        if (g_diagReq.exchange(false, std::memory_order_acq_rel)) {
            runSpiDiagnostic();
            lastCheckMs = millis();
        }
        const uint32_t now = millis();

        uint16_t newDelay = 0;
        while (g_delayQueue && xQueueReceive(g_delayQueue, &newDelay, 0) == pdTRUE) {
            if (newDelay >= 10000U && newDelay <= 22000U) {
                antennaDelay = newDelay;
                if (chipReady) {
                    DW1000Ng::forceTRxOff();
                    DW1000Ng::setAntennaDelay(antennaDelay);
                    DW1000Ng::startReceive();
                }
                publishSnapshot();
            }
        }

        if (!chipReady) {
            if (now - lastCheckMs >= 2000U) {
                lastCheckMs = now;
                checkRadio();
                publishSnapshot();
            }
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        if (now - lastCheckMs >= 5000U) {
            lastCheckMs = now;
            if (readDeviceId() != EXPECTED_DEVICE_ID) {
                chipReady = false;
                checkRadio();
                publishSnapshot();
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }
        }

        bool paused = false;
        if (g_pauseActive.load(std::memory_order_relaxed)) {
            const uint32_t until = g_pauseUntilMs.load(std::memory_order_relaxed);
            if (static_cast<int32_t>(until - now) > 0) {
                paused = true;
            } else {
                g_pauseActive.store(false, std::memory_order_relaxed);
            }
        }

        if (IS_LEADER) {
            if (!paused && (now - lastPollMs >= POLL_PERIOD_MS)) {
                lastPollMs = now;
                const uint8_t slot = g_tdmaSlot;
                g_tdmaSlot = static_cast<uint8_t>((g_tdmaSlot + 1U) % 3U);
                if (slot == 2U) {
                    // Slot 2: hand UWB token to Follower B (NODE 6) to measure d_BC (6 <-> 7) collision-free
                    Frame tok{};
                    DW1000Ng::forceTRxOff();
                    makeFrame(tok, 6, Phase::Token, 7);
                    (void)transmit(tok);
                    DW1000Ng::startReceive();
                } else {
                    const uint8_t targetNode = (slot == 0U) ? 6U : 7U;
                    ++g_snap.attempts;
                    Frame res{};
                    int16_t rssiX10 = NO_POWER_I16, fpX10 = NO_POWER_I16;
                    const char* err = measurePeer(targetNode, ++exchangeSequence, res, rssiX10, fpX10);
                    DW1000Ng::startReceive();
                    if (err != nullptr) {
                        ++g_snap.reject_count;
                        g_snap.reject_reason = err;
                    } else {
                        const uint32_t mm = DW1000NgUtils::bytesAsValue(&res[DATA], 4);
                        if (mm == NO_RANGE || mm < 20 || mm > 80000) {
                            ++g_snap.reject_count;
                            g_snap.reject_reason = "no_range";
                        } else {
                            const float rxDbm = (rssiX10 == NO_POWER_I16) ? NAN : (static_cast<float>(rssiX10) * 0.1f);
                            const float fpDbm = (fpX10 == NO_POWER_I16) ? NAN : (static_cast<float>(fpX10) * 0.1f);
                            applyFilteredObservation(targetNode, static_cast<float>(mm) * 0.001f, rxDbm, fpDbm, millis());
                        }
                    }
                    publishSnapshot();
                }
            }
            vTaskDelay(pdMS_TO_TICKS(4));
        } else {
            const uint8_t manualTgt = g_manualPollTarget.exchange(0, std::memory_order_acq_rel);
            if (!paused && (manualTgt == 5U || manualTgt == 6U || manualTgt == 7U) && manualTgt != NODE) {
                ++g_snap.attempts;
                Frame res{};
                int16_t rssiX10 = NO_POWER_I16, fpX10 = NO_POWER_I16;
                const char* err = measurePeer(manualTgt, ++exchangeSequence, res, rssiX10, fpX10);
                DW1000Ng::startReceive();
                if (err != nullptr) {
                    ++g_snap.reject_count;
                    g_snap.reject_reason = err;
                } else {
                    const uint32_t mm = DW1000NgUtils::bytesAsValue(&res[DATA], 4);
                    if (mm == NO_RANGE || mm < 20 || mm > 80000) {
                        ++g_snap.reject_count;
                        g_snap.reject_reason = "no_range";
                    } else {
                        const float rxDbm = (rssiX10 == NO_POWER_I16) ? NAN : (static_cast<float>(rssiX10) * 0.1f);
                        const float fpDbm = (fpX10 == NO_POWER_I16) ? NAN : (static_cast<float>(fpX10) * 0.1f);
                        applyFilteredObservation(manualTgt, static_cast<float>(mm) * 0.001f, rxDbm, fpDbm, millis());
                    }
                }
                publishSnapshot();
            } else if (DW1000Ng::isReceiveDone()) {
                Frame frame;
                if (readFrame(frame)) {
                    if (frame[PHASE] == static_cast<byte>(Phase::Poll)) {
                        respond(frame);
                    } else if (NODE == 6 && frame[PHASE] == static_cast<byte>(Phase::Token) && frame[7] == 5) {
                        const uint8_t targetNode = frame[TOKEN];
                        ++g_snap.attempts;
                        Frame res{};
                        int16_t rssiX10 = NO_POWER_I16, fpX10 = NO_POWER_I16;
                        const char* err = measurePeer(targetNode, ++exchangeSequence, res, rssiX10, fpX10);
                        if (err != nullptr) {
                            ++g_snap.reject_count;
                            g_snap.reject_reason = err;
                        } else {
                            const uint32_t mm = DW1000NgUtils::bytesAsValue(&res[DATA], 4);
                            if (mm == NO_RANGE || mm < 20 || mm > 80000) {
                                ++g_snap.reject_count;
                                g_snap.reject_reason = "no_range";
                            } else {
                                const float rxDbm = (rssiX10 == NO_POWER_I16) ? NAN : (static_cast<float>(rssiX10) * 0.1f);
                                const float fpDbm = (fpX10 == NO_POWER_I16) ? NAN : (static_cast<float>(fpX10) * 0.1f);
                                applyFilteredObservation(targetNode, static_cast<float>(mm) * 0.001f, rxDbm, fpDbm, millis());
                            }
                        }
                        publishSnapshot();
                    }
                }
                DW1000Ng::startReceive();
            } else if (DW1000Ng::isReceiveFailed()) {
                DW1000Ng::clearReceiveFailedStatus();
                DW1000Ng::startReceive();
            } else if (DW1000Ng::isReceiveTimeout()) {
                DW1000Ng::clearReceiveTimeoutStatus();
                DW1000Ng::startReceive();
            }
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
}

} // namespace detail

inline void begin(uint16_t initial_antenna_delay = DEFAULT_ANTENNA_DELAY,
                  uint8_t sck_pin = SCK_PIN) {
    if (detail::g_taskHandle != nullptr) return;
    if (sck_pin >= 1U && sck_pin <= 10U) {
        detail::g_sckPin = sck_pin;
    }
    detail::antennaDelay = (initial_antenna_delay >= 10000U && initial_antenna_delay <= 22000U)
        ? initial_antenna_delay : DEFAULT_ANTENNA_DELAY;
    detail::g_snap.antenna_delay = detail::antennaDelay;
    detail::g_snapQueue = xQueueCreate(1, sizeof(UwbP2pSnapshot));
    detail::g_delayQueue = xQueueCreate(4, sizeof(uint16_t));
    xTaskCreatePinnedToCore(detail::uwbTask, "E-uwb-p2p", 8192, nullptr, 1, &detail::g_taskHandle, 0);
}

inline bool getSnapshot(UwbP2pSnapshot& out) {
    if (!detail::g_snapQueue) return false;
    return xQueuePeek(detail::g_snapQueue, &out, 0) == pdTRUE;
}

inline bool requestAntennaDelay(uint16_t delay) {
    if (!detail::g_delayQueue) return false;
    return xQueueSend(detail::g_delayQueue, &delay, 0) == pdTRUE;
}

inline void pauseRanging(uint32_t duration_ms) {
    if (duration_ms == 0) {
        detail::g_pauseActive.store(false, std::memory_order_relaxed);
    } else {
        detail::g_pauseUntilMs.store(millis() + duration_ms, std::memory_order_relaxed);
        detail::g_pauseActive.store(true, std::memory_order_relaxed);
    }
}

inline void requestSpiDiag() {
    detail::g_diagReq.store(true, std::memory_order_release);
}

inline bool isDiagBusy() {
    return detail::g_diagBusy.load(std::memory_order_acquire);
}

inline void requestSinglePoll(uint8_t targetNode) {
    detail::g_manualPollTarget.store(targetNode, std::memory_order_release);
}

} // namespace uwb_p2p
