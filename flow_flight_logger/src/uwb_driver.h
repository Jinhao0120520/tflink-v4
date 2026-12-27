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

#ifndef UWB_NODE_ID
#define UWB_NODE_ID 5
#endif

namespace uwb_drv {

constexpr uint8_t CS_PIN = 1;
constexpr uint8_t RESET_PIN = 2;
constexpr uint8_t SCK_PIN = 7;
constexpr uint8_t MISO_PIN = 8;
constexpr uint8_t MOSI_PIN = 9;

constexpr uint8_t NODE = UWB_NODE_ID;
static_assert(NODE >= 5 && NODE <= 8, "Airborne UWB_NODE_ID must be 5..8");
constexpr uint8_t TEAMMATE_NODE = (NODE == 5) ? 6 : 5;
constexpr uint8_t MAX_NODE_ID = 8;
constexpr uint16_t PAN = 0x9e73;
constexpr uint32_t EXPECTED_DEVICE_ID = 0xDECA0130;
constexpr uint16_t DEFAULT_ANTENNA_DELAY = 16436;

constexpr uint16_t WAIT_US = 18000;
constexpr uint32_t WAIT_MS = 23;
constexpr uint32_t MEASURE_TIMEOUT_MS = 18;
constexpr uint16_t FINAL_DELAY_US = 3000;
constexpr unsigned WIRE_SIZE = 25;
constexpr unsigned PHASE = 11;
constexpr unsigned TOKEN = 12;
constexpr unsigned DATA = 13;
constexpr uint32_t NO_RANGE = UINT32_MAX;
constexpr int16_t NO_POWER_I16 = -32768; // 0x8000

struct UwbSnapshot {
    bool chip_ready = false;
    bool lde_verified = false;
    uint32_t device_id = 0;
    uint16_t antenna_delay = DEFAULT_ANTENNA_DELAY;
    uint32_t sweeps = 0;
    uint32_t rx_responds = 0;
    uint32_t sweep_ms = 0;
    uint8_t valid_mask = 0;
    float ranges_cm[4] = {NAN, NAN, NAN, NAN};
    uint32_t range_ms[4] = {0, 0, 0, 0};
    int16_t rssi_x10[4] = {NO_POWER_I16, NO_POWER_I16, NO_POWER_I16, NO_POWER_I16};
    int16_t fp_x10[4] = {NO_POWER_I16, NO_POWER_I16, NO_POWER_I16, NO_POWER_I16};
    float peer_range_cm = NAN;
    uint32_t peer_range_ms = 0;
    uint8_t peer_valid_mask = 0;
    float peer_ranges_cm[4] = {NAN, NAN, NAN, NAN}; // index 0=node5 .. 3=node8
    uint32_t peer_ranges_ms[4] = {0, 0, 0, 0};
    const char* radio_stage = "init";
    uint32_t manual_seq = 0;
    uint8_t manual_peer = 0;
    float manual_dist_m = NAN;
    const char* manual_err = "none";
};

namespace detail {

enum class Phase : uint8_t { Poll = 1, Response, Final, Result };
using Frame = byte[WIRE_SIZE];

const device_configuration_t RADIO_CONFIG = {
    false, false, true, true, true, SFDMode::STANDARD_SFD, Channel::CHANNEL_5,
    DataRate::RATE_850KBPS, PulseFrequency::FREQ_16MHZ, PreambleLength::LEN_1024,
    PreambleCode::CODE_3
};

const frame_filtering_configuration_t FRAME_FILTER = {
    false, false, true, false, false, false, false, false
};

enum class CmdType : uint8_t { SetDelay = 1, SingleRange = 2 };
struct CmdReq {
    CmdType type;
    uint16_t value;
};

static QueueHandle_t g_snapQueue = nullptr;
static QueueHandle_t g_cmdQueue = nullptr;
static TaskHandle_t g_taskHandle = nullptr;
static std::atomic<bool> g_pauseActive{false};
static std::atomic<uint32_t> g_pauseUntilMs{0};

static bool chipReady = false;
static bool ldeVerified = false;
static uint8_t spiMode = SPI_MODE0;
static uint32_t deviceId = 0;
static uint16_t antennaDelay = DEFAULT_ANTENNA_DELAY;
static uint8_t macSequence = 0;
static uint8_t exchangeSequence = 0;
static const char* radioStage = "identify";
static UwbSnapshot g_snap{};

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
    ldeVerified = DW1000Ng::configureLeadingEdge(13, false);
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
    DW1000Ng::setSfdDetectionTimeout(1100);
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
    return frame[0] == 0x41 && frame[1] == 0x88 &&
           frame[3] == (PAN & 0xff) && frame[4] == (PAN >> 8) &&
           frame[5] == NODE && frame[6] == 0 &&
           frame[7] >= 1 && frame[7] <= MAX_NODE_ID &&
           frame[7] != NODE && frame[8] == 0 &&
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

    const uint16_t rssi = static_cast<uint16_t>(encodePower(DW1000Ng::getReceivePower()));
    const uint16_t fp = static_cast<uint16_t>(encodePower(DW1000Ng::getFirstPathPower()));
    const uint32_t mm = std::isfinite(distance) && distance > 0.0 && distance < 250.0
        ? static_cast<uint32_t>(lround(distance * 1000.0)) : NO_RANGE;

    makeFrame(frame, peer, Phase::Result, token);
    DW1000NgUtils::writeValueToBytes(&frame[DATA], mm, 4);
    DW1000NgUtils::writeValueToBytes(&frame[DATA + 4], rssi, 2);
    DW1000NgUtils::writeValueToBytes(&frame[DATA + 6], fp, 2);
    if (transmit(frame)) {
        ++g_snap.rx_responds;
    }
}

inline const char* measure(uint8_t peer, uint8_t token, Frame& result,
                           int16_t& rssiOut, int16_t& fpOut) {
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

    makeFrame(frame, peer, Phase::Poll, token);
    if (!transmit(frame)) return "poll_tx_timeout";
    const uint64_t pollTx = DW1000Ng::getTransmitTimestamp();
    if (!receive(frame, peer, Phase::Response, token, true, MEASURE_TIMEOUT_MS)) {
        return "response_timeout";
    }
    const uint64_t responseRx = DW1000Ng::getReceiveTimestamp();

    const uint64_t finalScheduled = (DW1000Ng::getSystemTimestamp() +
        DW1000NgTime::microsecondsToUWBTime(FINAL_DELAY_US)) & ~0x1ffULL;
    byte schedule[5];
    DW1000NgUtils::writeValueToBytes(schedule, finalScheduled, sizeof(schedule));
    DW1000Ng::setDelayedTRX(schedule);

    makeFrame(frame, peer, Phase::Final, token);
    DW1000NgUtils::writeValueToBytes(&frame[DATA], pollTx, 4);
    DW1000NgUtils::writeValueToBytes(&frame[DATA + 4], responseRx, 4);
    DW1000NgUtils::writeValueToBytes(
        &frame[DATA + 8], finalScheduled + DW1000Ng::getTxAntennaDelay(), 4);
    if (!transmit(frame, TransmitMode::DELAYED)) return "final_tx_timeout";
    if (!receive(result, peer, Phase::Result, token, true, MEASURE_TIMEOUT_MS)) {
        return "result_timeout";
    }

    rssiOut = static_cast<int16_t>(DW1000NgUtils::bytesAsValue(&result[DATA + 4], 2));
    fpOut = static_cast<int16_t>(DW1000NgUtils::bytesAsValue(&result[DATA + 6], 2));
    return nullptr;
}

inline void pollIncoming() {
    if (!chipReady) return;
    if (DW1000Ng::isReceiveDone()) {
        Frame frame;
        if (readFrame(frame) && frame[PHASE] == static_cast<byte>(Phase::Poll)) {
            const uint32_t before = g_snap.rx_responds;
            respond(frame);
            if (g_snap.rx_responds != before) {
                xQueueOverwrite(g_snapQueue, &g_snap);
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

inline void uwbTask(void*) {
    pinMode(CS_PIN, OUTPUT);
    digitalWrite(CS_PIN, HIGH);
    SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);
    checkRadio();
    publishSnapshot();

    uint32_t lastCheckMs = millis();
    uint32_t lastSweepMs = 0;
    uint8_t consecMiss[7] = {0, 0, 0, 0, 0, 0, 0};
    uint32_t backoffUntilMs[7] = {0, 0, 0, 0, 0, 0, 0};

    for (;;) {
        const uint32_t now = millis();

        CmdReq req{};
        while (g_cmdQueue && xQueueReceive(g_cmdQueue, &req, 0) == pdTRUE) {
            if (req.type == CmdType::SetDelay && req.value >= 10000 && req.value <= 22000) {
                antennaDelay = req.value;
                if (chipReady) {
                    DW1000Ng::forceTRxOff();
                    DW1000Ng::setAntennaDelay(antennaDelay);
                    DW1000Ng::startReceive();
                }
                publishSnapshot();
            } else if (req.type == CmdType::SingleRange &&
                       req.value >= 1 && req.value <= MAX_NODE_ID && req.value != NODE) {
                const uint8_t peer = static_cast<uint8_t>(req.value);
                ++g_snap.manual_seq;
                g_snap.manual_peer = peer;
                g_snap.manual_dist_m = NAN;
                if (!chipReady) {
                    g_snap.manual_err = "chip_unavailable";
                } else {
                    Frame res{};
                    int16_t rssi = NO_POWER_I16, fp = NO_POWER_I16;
                    const char* err = measure(peer, ++exchangeSequence, res, rssi, fp);
                    DW1000Ng::startReceive();
                    if (err) {
                        g_snap.manual_err = err;
                    } else {
                        const uint32_t mm = DW1000NgUtils::bytesAsValue(&res[DATA], 4);
                        if (mm == NO_RANGE || mm < 50 || mm > 100000) {
                            g_snap.manual_err = "invalid_distance";
                        } else {
                            g_snap.manual_err = "none";
                            g_snap.manual_dist_m = static_cast<float>(mm) * 0.001f;
                            if (peer >= 1 && peer <= 4) {
                                const uint8_t idx = peer - 1;
                                g_snap.ranges_cm[idx] = static_cast<float>(mm) * 0.1f;
                                g_snap.range_ms[idx] = millis();
                                g_snap.rssi_x10[idx] = rssi;
                                g_snap.fp_x10[idx] = fp;
                            } else if (peer >= 5 && peer <= 8 && peer != NODE) {
                                const uint8_t pidx = peer - 5;
                                g_snap.peer_ranges_cm[pidx] = static_cast<float>(mm) * 0.1f;
                                g_snap.peer_ranges_ms[pidx] = millis();
                            }
                        }
                    }
                }
                publishSnapshot();
            }
        }

        if (!chipReady) {
            if (now - lastCheckMs >= 2000) {
                lastCheckMs = now;
                checkRadio();
                publishSnapshot();
            }
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        // Check periodic chip health every 5s when idle
        if (now - lastCheckMs >= 5000) {
            lastCheckMs = now;
            if (readDeviceId() != EXPECTED_DEVICE_ID) {
                chipReady = false;
                checkRadio();
                publishSnapshot();
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }
        }

        pollIncoming();

        bool paused = false;
        if (g_pauseActive.load(std::memory_order_relaxed)) {
            const uint32_t until = g_pauseUntilMs.load(std::memory_order_relaxed);
            if (static_cast<int32_t>(until - millis()) > 0) {
                paused = true;
            } else {
                g_pauseActive.store(false, std::memory_order_relaxed);
            }
        }

        if (!paused && (millis() - lastSweepMs >= 100)) {
            lastSweepMs = millis();
            uint8_t freshMask = 0;

            for (uint8_t idx = 0; idx < 7; ++idx) {
                if (g_pauseActive.load(std::memory_order_relaxed)) break;
                const uint32_t t = millis();
                if (consecMiss[idx] >= 3 && static_cast<int32_t>(t - backoffUntilMs[idx]) < 0) {
                    continue;
                }
                uint8_t peer = idx + 1;
                if (idx >= 4) {
                    peer = static_cast<uint8_t>(5 + (idx - 4));
                    if (peer >= NODE) ++peer;
                }
                Frame res{};
                int16_t rssi = NO_POWER_I16, fp = NO_POWER_I16;
                const char* err = measure(peer, ++exchangeSequence, res, rssi, fp);
                DW1000Ng::startReceive();

                bool got = false;
                if (!err) {
                    const uint32_t mm = DW1000NgUtils::bytesAsValue(&res[DATA], 4);
                    if (mm != NO_RANGE && mm >= 50 && mm <= 50000) {
                        const float cm = static_cast<float>(mm) * 0.1f;
                        const uint32_t nowMs = millis();
                        if (idx < 4) {
                            g_snap.ranges_cm[idx] = cm;
                            g_snap.range_ms[idx] = nowMs;
                            g_snap.rssi_x10[idx] = rssi;
                            g_snap.fp_x10[idx] = fp;
                            freshMask |= static_cast<uint8_t>(1U << idx);
                        } else if (peer >= 5 && peer <= 8) {
                            const uint8_t pidx = static_cast<uint8_t>(peer - 5);
                            g_snap.peer_ranges_cm[pidx] = cm;
                            g_snap.peer_ranges_ms[pidx] = nowMs;
                        }
                        consecMiss[idx] = 0;
                        backoffUntilMs[idx] = 0;
                        got = true;
                    }
                }
                if (!got) {
                    if (consecMiss[idx] < 250) ++consecMiss[idx];
                    if (consecMiss[idx] >= 3) {
                        backoffUntilMs[idx] = millis() + 500;
                    }
                }
                vTaskDelay(pdMS_TO_TICKS(2));
            }

            const uint32_t endMs = millis();
            uint8_t recentMask = freshMask;
            for (uint8_t idx = 0; idx < 4; ++idx) {
                if (std::isfinite(g_snap.ranges_cm[idx]) && g_snap.range_ms[idx] != 0 &&
                    (endMs - g_snap.range_ms[idx] <= 450U)) {
                    recentMask |= static_cast<uint8_t>(1U << idx);
                }
            }
            uint8_t peerMask = 0;
            float nearestCm = NAN;
            uint32_t nearestMs = 0;
            for (uint8_t p = 0; p < 4; ++p) {
                if ((5 + p) == NODE) continue;
                if (std::isfinite(g_snap.peer_ranges_cm[p]) && g_snap.peer_ranges_ms[p] != 0 &&
                    (endMs - g_snap.peer_ranges_ms[p] <= 450U)) {
                    peerMask |= static_cast<uint8_t>(1U << p);
                    if (!std::isfinite(nearestCm) || g_snap.peer_ranges_cm[p] < nearestCm) {
                        nearestCm = g_snap.peer_ranges_cm[p];
                        nearestMs = g_snap.peer_ranges_ms[p];
                    }
                }
            }
            g_snap.valid_mask = recentMask;
            g_snap.peer_valid_mask = peerMask;
            g_snap.peer_range_cm = nearestCm;
            g_snap.peer_range_ms = nearestMs;
            g_snap.sweep_ms = endMs;
            ++g_snap.sweeps;
            publishSnapshot();
        } else {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
}

} // namespace detail

inline void begin(uint16_t initial_antenna_delay = DEFAULT_ANTENNA_DELAY) {
    if (detail::g_taskHandle != nullptr) return;
    detail::antennaDelay = initial_antenna_delay;
    detail::g_snap.antenna_delay = initial_antenna_delay;
    detail::g_snapQueue = xQueueCreate(1, sizeof(UwbSnapshot));
    detail::g_cmdQueue = xQueueCreate(8, sizeof(detail::CmdReq));
    xTaskCreatePinnedToCore(detail::uwbTask, "E-uwb", 8192, nullptr, 1, &detail::g_taskHandle, 1);
}

inline bool getSnapshot(UwbSnapshot& out) {
    if (!detail::g_snapQueue) return false;
    return xQueuePeek(detail::g_snapQueue, &out, 0) == pdTRUE;
}

inline void pauseSweeps(uint32_t duration_ms) {
    if (duration_ms == 0) {
        detail::g_pauseActive.store(false, std::memory_order_relaxed);
    } else {
        detail::g_pauseUntilMs.store(millis() + duration_ms, std::memory_order_relaxed);
        detail::g_pauseActive.store(true, std::memory_order_relaxed);
    }
}

inline bool requestAntennaDelay(uint16_t delay) {
    if (!detail::g_cmdQueue) return false;
    const detail::CmdReq req{detail::CmdType::SetDelay, delay};
    return xQueueSend(detail::g_cmdQueue, &req, 0) == pdTRUE;
}

inline bool requestSingleRange(uint8_t peer) {
    if (!detail::g_cmdQueue) return false;
    const detail::CmdReq req{detail::CmdType::SingleRange, peer};
    return xQueueSend(detail::g_cmdQueue, &req, 0) == pdTRUE;
}

} // namespace uwb_drv
