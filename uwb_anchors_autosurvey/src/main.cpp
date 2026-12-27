#include <Arduino.h>
#include <SPI.h>
#include <algorithm>
#include <cmath>
#include <cstring>

#include <DW1000Ng.hpp>
#include <DW1000NgRanging.hpp>
#include <DW1000NgTime.hpp>
#include <DW1000NgUtils.hpp>
#include <SPIporting.hpp>

#if !defined(UWB_NO_WIFI)
#define UWB_NO_WIFI 0
#endif

#if !UWB_NO_WIFI
#include <WiFi.h>
#include <esp_now.h>
#include <esp_system.h>
#include <esp_wifi.h>
#endif

#include "anchor_autosurvey_solver.h"
#include "espnow_protocol.h"
#include "swarm_edge_compute.h"

namespace {

constexpr uint8_t CS_PIN = 1;
constexpr uint8_t RESET_PIN = 2;
constexpr uint8_t SCK_PIN = 7;
constexpr uint8_t MISO_PIN = 8;
constexpr uint8_t MOSI_PIN = 9;

constexpr uint8_t NODE = UWB_NODE_ID; // 1=A, 2=B, 3=C, 4=D
constexpr uint8_t MAX_NODE_ID = 8;    // 5..8=Airborne Tags (5=Drone1, 6=Drone2, ...)
static_assert(NODE >= 1 && NODE <= 4, "Anchor UWB_NODE_ID must be 1..4");

constexpr unsigned ID_BLINKS = NODE;
constexpr uint32_t ID_CYCLE_MS = NODE == 3 ? 5200 : 3500;
constexpr uint32_t ID_PULSE_SLOT_MS = NODE == 3 ? 1100 : 400;
constexpr uint32_t ID_PULSE_ON_MS = NODE == 3 ? 750 : 180;

constexpr uint16_t PAN = 0x9e73;
constexpr uint32_t EXPECTED_DEVICE_ID = 0xDECA0130;
constexpr uint32_t HEARTBEAT_MS = 2000;
constexpr uint16_t WAIT_US = 18000;
constexpr uint32_t WAIT_MS = 23;
constexpr uint16_t FINAL_DELAY_US = 3000;
constexpr uint16_t DEFAULT_ANTENNA_DELAY = 16436;
constexpr unsigned WIRE_SIZE = 25;
constexpr unsigned PHASE = 11;
constexpr unsigned TOKEN = 12;
constexpr unsigned DATA = 13;
constexpr uint32_t NO_RANGE = UINT32_MAX;
constexpr uint16_t NO_POWER = 0x8000;

constexpr uint8_t BURST_SAMPLES = 25;
constexpr uint32_t DISCOVER_MS = 2500;
constexpr uint32_t HELLO_PERIOD_MS = 250;
constexpr uint32_t LOCK_BCAST_MS = 1000;
constexpr uint32_t BURST_SPACING_MS = 10;
constexpr uint32_t EXCHANGE_BUDGET_MS = 4 * WAIT_MS + 25; // two TX, two RX, SPI/setup allowance
constexpr uint32_t BURST_BUDGET_MS = BURST_SAMPLES * (EXCHANGE_BUDGET_MS + BURST_SPACING_MS);
constexpr uint32_t CMD_QUEUE_MAX_MS = 250;
constexpr uint32_t CMD_TIMEOUT_MS = CMD_QUEUE_MAX_MS + BURST_BUDGET_MS + 250; // queue, burst, report
constexpr uint32_t EDGE_RETRY_PAUSE_MS = 250;
constexpr uint32_t EPOCH_MS = 30000;
constexpr uint8_t SURVEY_COORDINATOR = 1; // a full A..D geometry always includes A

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

bool chipReady = false;
uint8_t spiMode = SPI_MODE0;
uint32_t deviceId = 0;
uint32_t lastHeartbeat = 0;
uint8_t macSequence = 0;
uint8_t exchangeSequence = 0;
uint16_t antennaDelay = DEFAULT_ANTENNA_DELAY;
const char* radioStage = "identify";
uint32_t addressReadback = 0;
uint32_t ldeReadback = 0;
bool ldeVerified = false;
uint32_t rxRespondCount = 0;

void resetModule() {
    digitalWrite(RESET_PIN, LOW);
    pinMode(RESET_PIN, OUTPUT_OPEN_DRAIN);
    delay(2);
    pinMode(RESET_PIN, INPUT);
    delay(10);
}

uint32_t readShortRegister(byte header, uint32_t speed) {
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

uint32_t readDeviceId() {
    return readShortRegister(0x00, 1000000);
}

void checkRadio() {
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
    ldeReadback = DW1000Ng::readLeadingEdgeConfiguration();
    radioStage = "pan_readback";
    DW1000Ng::setNetworkId(PAN);
    DW1000Ng::setDeviceAddress(NODE);
    byte network[2], address[2];
    DW1000Ng::getNetworkId(network);
    DW1000Ng::getDeviceAddress(address);
    addressReadback = static_cast<uint32_t>(network[1]) << 24 |
                      static_cast<uint32_t>(network[0]) << 16 |
                      static_cast<uint32_t>(address[1]) << 8 | address[0];
    if (network[0] != (PAN & 0xff) || network[1] != (PAN >> 8) ||
        address[0] != NODE || address[1] != 0) return;
    DW1000Ng::enableFrameFiltering(FRAME_FILTER);
    DW1000Ng::setAntennaDelay(antennaDelay);
    DW1000Ng::setPreambleDetectionTimeout(0);
    DW1000Ng::setSfdDetectionTimeout(1100);
    DW1000Ng::setReceiveFrameWaitTimeoutPeriod(WAIT_US);
    DW1000Ng::startReceive();
    chipReady = true;
    radioStage = ldeVerified ? "ready" : "leading_edge_unverified";
}

void makeFrame(Frame& frame, uint8_t destination, Phase phase, uint8_t token) {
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

bool readFrame(Frame& frame) {
    DW1000Ng::clearReceiveStatus();
    if (DW1000Ng::getReceivedDataLength() != sizeof(frame)) return false;
    DW1000Ng::getReceivedData(frame, sizeof(frame));
    return frame[0] == 0x41 && frame[1] == 0x88 &&
           frame[3] == (PAN & 0xff) && frame[4] == (PAN >> 8) &&
           frame[5] == NODE && frame[6] == 0 && frame[7] >= 1 && frame[7] <= MAX_NODE_ID &&
           frame[7] != NODE && frame[8] == 0 && frame[9] == 0xD6 && frame[10] == 0xA2;
}

bool transmit(Frame& frame, TransmitMode mode = TransmitMode::IMMEDIATE) {
    DW1000Ng::clearTransmitStatus();
    DW1000Ng::setTransmitData(frame, sizeof(frame));
    DW1000Ng::startTransmit(mode);
    const uint32_t started = millis();
    while (!DW1000Ng::isTransmitDone()) {
        if (millis() - started >= WAIT_MS) {
            DW1000Ng::forceTRxOff();
            return false;
        }
    }
    DW1000Ng::clearTransmitStatus();
    return true;
}

bool receive(Frame& frame, uint8_t sender, Phase phase, uint8_t token) {
    DW1000Ng::startReceive();
    const uint32_t started = millis();
    while (millis() - started < WAIT_MS) {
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
            continue;
        }
        DW1000Ng::startReceive();
    }
    DW1000Ng::forceTRxOff();
    return false;
}

uint16_t encodePower(float power) {
    if (!std::isfinite(power) || power < -3000 || power > 3000) return NO_POWER;
    return static_cast<uint16_t>(static_cast<int16_t>(lroundf(power * 10)));
}

void formatPower(char* text, size_t size, uint16_t value) {
    if (value == NO_POWER) {
        snprintf(text, size, "null");
    } else {
        snprintf(text, size, "%.1f", static_cast<int16_t>(value) / 10.0);
    }
}

void respond(const Frame& poll) {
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
    const uint16_t rssi = encodePower(DW1000Ng::getReceivePower());
    const uint16_t fp = encodePower(DW1000Ng::getFirstPathPower());
    const uint32_t mm = std::isfinite(distance) && distance > 0.0 && distance < 250.0
        ? static_cast<uint32_t>(lround(distance * 1000)) : NO_RANGE;

    makeFrame(frame, peer, Phase::Result, token);
    DW1000NgUtils::writeValueToBytes(&frame[DATA], mm, 4);
    DW1000NgUtils::writeValueToBytes(&frame[DATA + 4], rssi, 2);
    DW1000NgUtils::writeValueToBytes(&frame[DATA + 6], fp, 2);
    if (transmit(frame)) {
        ++rxRespondCount;
    }
}

const char* measure(uint8_t peer, uint8_t token, Frame& result) {
    Frame frame;
    DW1000Ng::forceTRxOff();
    DW1000Ng::clearReceiveStatus();
    makeFrame(frame, peer, Phase::Poll, token);
    if (!transmit(frame)) return "poll_tx_timeout";
    const uint64_t pollTx = DW1000Ng::getTransmitTimestamp();
    if (!receive(frame, peer, Phase::Response, token)) return "response_timeout";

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
    if (!receive(result, peer, Phase::Result, token)) return "result_timeout";
    return nullptr;
}

void listen() {
    if (DW1000Ng::isReceiveDone()) {
        Frame frame;
        if (readFrame(frame) && frame[PHASE] == static_cast<byte>(Phase::Poll)) {
            respond(frame);
        }
    } else if (DW1000Ng::isReceiveFailed()) {
        DW1000Ng::clearReceiveFailedStatus();
    } else if (DW1000Ng::isReceiveTimeout()) {
        DW1000Ng::clearReceiveTimeoutStatus();
    } else {
        return;
    }
    DW1000Ng::startReceive();
}

#if !UWB_NO_WIFI
void refreshSurveyHello();
#endif

uwb_autosurvey::EdgeMeasurement runBurst(uint8_t peer, uint8_t samples) {
    uwb_autosurvey::EdgeMeasurement out{};
    if (!chipReady || peer == NODE || peer < 1 || peer > 4) return out;
    float vals[40]{};
    uint8_t n = 0;
    uint8_t consecMiss = 0;
    const uint8_t target = samples > 40 ? 40 : samples;

    const uint32_t burstStart = millis();
    for (uint8_t k = 0; k < target; ++k) {
        if (millis() - burstStart >= BURST_BUDGET_MS - EXCHANGE_BUDGET_MS) break;
#if !UWB_NO_WIFI
        refreshSurveyHello(); // between complete exchanges, never inside poll/final timing
#endif
        const uint8_t tok = ++exchangeSequence;
        Frame result{};
        const char* err = measure(peer, tok, result);
        if (!err) {
            const uint32_t mm = DW1000NgUtils::bytesAsValue(&result[DATA], 4);
            if (mm != NO_RANGE && mm > 50 && mm < 100000) {
                vals[n++] = static_cast<float>(mm) * 0.1f; // mm -> cm
                consecMiss = 0;
            } else {
                ++consecMiss;
            }
        } else {
            ++consecMiss;
        }
        if (n == 0 && consecMiss >= 6) {
            break; // Fast abort when peer is absent/off
        }
        delay(BURST_SPACING_MS);
    }
    DW1000Ng::startReceive();

    out.count = n;
    if (n >= 8) {
        std::sort(vals, vals + n);
        const float med = (n & 1U) ? vals[n / 2] : 0.5f * (vals[n / 2 - 1] + vals[n / 2]);
        float devs[40]{};
        for (uint8_t i = 0; i < n; ++i) devs[i] = fabsf(vals[i] - med);
        std::sort(devs, devs + n);
        const float mad = (n & 1U) ? devs[n / 2] : 0.5f * (devs[n / 2 - 1] + devs[n / 2]);
        out.median_cm = med;
        out.mad_cm = mad;
        out.valid = true;
    }
    return out;
}

#if !UWB_NO_WIFI
constexpr uint8_t kBcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

struct RxMsg {
    uint32_t received_ms;
    uint8_t len;
    uint8_t data[250];
};

static QueueHandle_t g_rxQueue = nullptr;
static bool g_wifiReady = false;
static uwb_proto::AnchorState g_state = uwb_proto::AnchorState::Discover;
static uint32_t g_discoverStartMs = 0;
static uint32_t g_lastHelloMs = 0;
static uint32_t g_lastLockBcastMs = 0;
static uint32_t g_sessionId = 1;
static uint8_t g_coordinatorId = SURVEY_COORDINATOR;
static uint32_t g_peerLastSeenMs[5]{};
static uint8_t g_peerChipOk[5]{};

static uwb_autosurvey::EdgeMeasurement g_edges[6]{};
static uwb_autosurvey::SurveyResult g_survey{};
static uint8_t g_surveyEdgeCursor = 0;
// Indices refer to the original wire order in kEdgePairs.
constexpr uint8_t BASE_EDGES[] = {0, 2, 4};  // AB, AD, BD
constexpr uint8_t HIGH_EDGES[] = {1, 5, 3};  // AC, CD, BC
static uint8_t g_nextPhaseSlot = 0;
static bool g_baseEstablished = false;
static bool g_waitingCmd = false;
static uint32_t g_cmdSentMs = 0;
static uint32_t g_measureToken = 0; // echoed in the existing measurement packet's session_id
static uint32_t g_surveyEpochStartMs = 0;
static uint32_t g_nextEdgeMs = 0;
static bool g_reverseEdge[6]{};
static uint8_t g_pendingInitiator = 0;
static uint8_t g_pendingPeer = 0;
static bool g_seenCoordinatorHello = false;
static bool g_announcedEpoch = false;
static bool g_haveLastReport = false;
static uwb_proto::MeasReportPkt g_lastReport{};
static uint32_t g_lastReportMs = 0;
static uint32_t g_espTxOk = 0;
static uint32_t g_espRxOk = 0;
static uint32_t g_airRxCount = 0;
static uint32_t g_lastAirRxMs = 0;
static uint8_t g_lastAirNode = 0;
static uint32_t g_lastResurveyMs = 0;

static swarm_edge::EdgeEngine g_swarm{};
static uint32_t g_swarmTxCount = 0;
static uint32_t g_swarmSeq = 0;
static uint32_t g_lastSwarmTickMs = 0;
static uint32_t g_lastAuditPrintMs = 0;
static uint32_t g_lastWatchdogPrintMs = 0;
static uint8_t g_lastSwarmCmd = 0;
static uwb_proto::SwarmPlanPkt g_lastPlanCache{};
static uwb_proto::SwarmSafetyPkt g_lastSafetyCache{};

constexpr const char* pillarRoleName() {
    return NODE == 1 ? "planner"
         : (NODE == 2 ? "safety" : (NODE == 3 ? "auditor" : "watchdog"));
}

void onEspNowRecv(const uint8_t*, const uint8_t* data, int len) {
    if (!g_rxQueue || !data || len < (int)sizeof(uwb_proto::PacketHeader) || len > 250) return;
    RxMsg msg{};
    msg.received_ms = millis();
    msg.len = static_cast<uint8_t>(len);
    memcpy(msg.data, data, msg.len);
    xQueueSend(g_rxQueue, &msg, 0);
}

void initEspNow() {
    g_rxQueue = xQueueCreate(24, sizeof(RxMsg));
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false, true);
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_channel(uwb_proto::kWifiChannel, WIFI_SECOND_CHAN_NONE);
    if (esp_now_init() != ESP_OK) {
        g_wifiReady = false;
        return;
    }
    esp_now_register_recv_cb(onEspNowRecv);
    esp_now_peer_info_t peer{};
    memcpy(peer.peer_addr, kBcastMac, 6);
    peer.channel = uwb_proto::kWifiChannel;
    peer.encrypt = false;
    esp_now_add_peer(&peer);
    g_wifiReady = true;
}

template <typename Pkt>
bool sendEspNow(const Pkt& pkt) {
    if (!g_wifiReady) return false;
    esp_err_t err = esp_now_send(kBcastMac, reinterpret_cast<const uint8_t*>(&pkt), sizeof(Pkt));
    if (err == ESP_OK) {
        ++g_espTxOk;
        return true;
    }
    return false;
}

uint8_t activeWifiMask(uint32_t now) {
    uint8_t mask = chipReady ? static_cast<uint8_t>(1u << (NODE - 1)) : 0;
    for (uint8_t id = 1; id <= 4; ++id) {
        if (id == NODE) continue;
        if (g_peerChipOk[id] && (now - g_peerLastSeenMs[id] <= 5000)) {
            mask |= static_cast<uint8_t>(1u << (id - 1));
        }
    }
    return mask;
}

bool broadcastHello(uint32_t now) {
    uwb_proto::HelloPkt pkt{};
    uwb_proto::initHeader(pkt.hdr, uwb_proto::MsgType::Hello, NODE);
    pkt.chip_ok = chipReady ? 1 : 0;
    pkt.state = static_cast<uint8_t>(g_state);
    pkt.antenna_delay = antennaDelay;
    pkt.uptime_ms = now;
    pkt.session_id = g_sessionId;
    return sendEspNow(pkt);
}

void refreshSurveyHello() {
    const uint32_t now = millis();
    if (g_state != uwb_proto::AnchorState::Survey || now - g_lastHelloMs < HELLO_PERIOD_MS) return;
    if (broadcastHello(now)) g_lastHelloMs = now;
}

void broadcastLock() {
    if (!g_survey.locked || g_survey.anchor_count != 4 || g_survey.valid_mask != 0x0F) return;
    uwb_proto::GeometryLockPkt pkt{};
    uwb_proto::initHeader(pkt.hdr, uwb_proto::MsgType::GeometryLock, NODE);
    pkt.session_id = g_sessionId;
    pkt.locked = g_survey.locked ? 1 : 0;
    pkt.anchor_count = g_survey.anchor_count;
    pkt.valid_mask = g_survey.valid_mask;
    pkt.coordinator_id = NODE;
    for (int i = 0; i < 4; ++i) {
        pkt.x_cm[i] = g_survey.x_cm[i];
        pkt.y_cm[i] = g_survey.y_cm[i];
        pkt.z_cm[i] = g_survey.z_cm[i];
    }
    pkt.closure_err_cm = g_survey.closure_err_cm;
    pkt.rms_err_cm = g_survey.rms_err_cm;
    sendEspNow(pkt);
}

void printLockJson() {
    Serial.printf("{\"type\":\"geometry_lock\",\"node\":%u,\"locked\":%s,\"count\":%u,"
                  "\"mask\":%u,\"status\":\"%s\",\"closure_cm\":%.2f,\"rms_cm\":%.2f,\"vol\":%.4f,"
                  "\"coords\":[[%.1f,%.1f,%.2f],[%.1f,%.1f,%.2f],[%.1f,%.1f,%.2f],[%.1f,%.1f,%.2f]]}\n",
                  NODE, g_survey.locked ? "true" : "false", g_survey.anchor_count, g_survey.valid_mask,
                  g_survey.status ? g_survey.status : "unknown",
                  g_survey.closure_err_cm, g_survey.rms_err_cm, g_survey.volume_ratio,
                  g_survey.x_cm[0], g_survey.y_cm[0], g_survey.z_cm[0],
                  g_survey.x_cm[1], g_survey.y_cm[1], g_survey.z_cm[1],
                  g_survey.x_cm[2], g_survey.y_cm[2], g_survey.z_cm[2],
                  g_survey.x_cm[3], g_survey.y_cm[3], g_survey.z_cm[3]);
}

void startFreshDiscover(uint32_t now) {
    g_state = uwb_proto::AnchorState::Discover;
    g_discoverStartMs = now;
    // A remote job from the previous epoch may still own the radio slot.
    // startSurveyEpoch() preserves its remaining reservation.
    g_survey = {};
    for (int i = 0; i < 6; ++i) g_edges[i] = {};
    g_swarm.reset();
    g_lastSwarmCmd = 0;
    ++g_sessionId;
}

// Only the coordinator owns the edge cache. Successful independent directions
// share one undirected edge and one bounded measurement period.
void startSurveyEpoch(uint32_t now) {
    g_state = uwb_proto::AnchorState::Survey;
    g_surveyEpochStartMs = now;
    g_nextEdgeMs = now + EDGE_RETRY_PAUSE_MS;
    if (g_waitingCmd && now - g_cmdSentMs < CMD_TIMEOUT_MS) {
        g_nextEdgeMs = g_cmdSentMs + CMD_TIMEOUT_MS + EDGE_RETRY_PAUSE_MS;
    }
    g_waitingCmd = false;
    g_surveyEdgeCursor = 0;
    g_nextPhaseSlot = 0;
    g_baseEstablished = false;
    g_survey = {};
    for (auto& edge : g_edges) edge = {};
    ++g_sessionId;
    if (g_sessionId == 0) ++g_sessionId;
    g_announcedEpoch = broadcastHello(now);
    if (g_announcedEpoch) g_lastHelloMs = now;
    Serial.printf("{\"type\":\"survey_epoch\",\"session\":%lu,\"phase\":\"ABD\"}\n",
                  static_cast<unsigned long>(g_sessionId));
}

void finishEdge(uwb_autosurvey::EdgeMeasurement result, uint32_t now) {
    const uint8_t edge = g_surveyEdgeCursor;
    const uint8_t a = uwb_autosurvey::kEdgePairs[edge][0];
    const uint8_t b = uwb_autosurvey::kEdgePairs[edge][1];
    const float dz = uwb_autosurvey::kDefaultAnchorZCm[a] - uwb_autosurvey::kDefaultAnchorZCm[b];
    float horizontal;
    result.valid = result.valid && result.count >= 8 && result.count <= BURST_SAMPLES &&
                   std::isfinite(result.mad_cm) && result.mad_cm >= 0.0f && result.mad_cm <= 4.5f &&
                   uwb_autosurvey::detail::slantToHorizontal(result.median_cm, dz, horizontal);
    g_edges[edge] = result;
    if (!result.valid) g_reverseEdge[edge] = !g_reverseEdge[edge];
    Serial.printf("{\"type\":\"edge\",\"edge\":%u,\"pair\":[%u,%u],\"valid\":%s,"
                  "\"cm\":%.2f,\"mad\":%.2f,\"n\":%u,\"session\":%lu,\"initiator\":%u}\n",
                  edge, a+1, b+1, result.valid ? "true" : "false",
                  result.median_cm, result.mad_cm, result.count,
                  static_cast<unsigned long>(g_sessionId), g_pendingInitiator);
    g_waitingCmd = false;
    g_nextEdgeMs = now + EDGE_RETRY_PAUSE_MS;
}

bool establishSurveyBase() {
    float h[3];
    for (uint8_t i = 0; i < 3; ++i) {
        const uint8_t edge = BASE_EDGES[i];
        const uint8_t* pair = uwb_autosurvey::kEdgePairs[edge];
        const float dz = uwb_autosurvey::kDefaultAnchorZCm[pair[0]] -
                         uwb_autosurvey::kDefaultAnchorZCm[pair[1]];
        if (!uwb_autosurvey::detail::slantToHorizontal(g_edges[edge].median_cm, dz, h[i])) return false;
    }
    uwb_autosurvey::detail::BaseABD base{};
    if (!uwb_autosurvey::detail::establishBaseABD(h[0], h[1], h[2], base)) return false;
    // This is a survey diagnostic in the B-positive frame, never an airborne lock.
    Serial.printf("{\"type\":\"survey_base\",\"session\":%lu,\"frame\":\"D_origin_A_X_B_posY\","
                  "\"D_xy_cm\":[0,0],\"A_xy_cm\":[%.2f,0],\"B_xy_cm\":[%.2f,%.2f]}\n",
                  static_cast<unsigned long>(g_sessionId), base.x_a, base.x_b, base.y_b);
    return true;
}

void dispatchEdge(uint32_t now) {
    const uint8_t* pair = uwb_autosurvey::kEdgePairs[g_surveyEdgeCursor];
    const uint8_t direction = g_reverseEdge[g_surveyEdgeCursor] ? 1 : 0;
    g_pendingInitiator = pair[direction] + 1;
    g_pendingPeer = pair[1 - direction] + 1;
    if (g_pendingInitiator == NODE) {
        const auto result = runBurst(g_pendingPeer, BURST_SAMPLES);
        finishEdge(result, millis());
        return;
    }
    uwb_proto::CmdMeasurePkt cmd{};
    uwb_proto::initHeader(cmd.hdr, uwb_proto::MsgType::CmdMeasure, NODE);
    cmd.session_id = ++g_measureToken;
    cmd.initiator_id = g_pendingInitiator;
    cmd.peer_id = g_pendingPeer;
    cmd.edge_idx = g_surveyEdgeCursor;
    cmd.samples = BURST_SAMPLES;
    cmd.timeout_ms = CMD_TIMEOUT_MS;
    if (sendEspNow(cmd)) {
        g_cmdSentMs = now;
        g_waitingCmd = true;
    } else {
        finishEdge({}, now);
    }
}

void printAirborneV2Json(const uwb_proto::AirborneStateV2Pkt& p) {
    if (!Serial || Serial.availableForWrite() <= 400) return;
    char rStr[4][12], pStr[4][12];
    for (int i = 0; i < 4; ++i) {
        if (std::isfinite(p.ranges_cm[i])) snprintf(rStr[i], sizeof(rStr[i]), "%.1f", p.ranges_cm[i]);
        else snprintf(rStr[i], sizeof(rStr[i]), "null");
        if (std::isfinite(p.peer_ranges_cm[i])) snprintf(pStr[i], sizeof(pStr[i]), "%.1f", p.peer_ranges_cm[i]);
        else snprintf(pStr[i], sizeof(pStr[i]), "null");
    }
    Serial.printf(
        "{\"type\":\"airborne_v2\",\"rx_by\":%u,\"node\":%u,\"fc_sys\":%u,"
        "\"armed\":%s,\"cam_ok\":%s,\"uwb_ok\":%s,\"geo_locked\":%s,\"fix\":%s,"
        "\"rc_ch8\":%u,\"req_cmd\":%u,\"mode\":%u,\"qual\":%u,"
        "\"xyz_cm\":[%.1f,%.1f,%.1f],\"vel_cms\":[%.1f,%.1f],"
        "\"r_cm\":[%s,%s,%s,%s],\"peer_cm\":[%s,%s,%s,%s],\"session\":%lu}\n",
        static_cast<unsigned>(NODE), static_cast<unsigned>(p.hdr.src_node),
        static_cast<unsigned>(p.fc_sysid),
        (p.flags & (1U << 0)) ? "true" : "false",
        (p.flags & (1U << 1)) ? "true" : "false",
        (p.flags & (1U << 2)) ? "true" : "false",
        (p.flags & (1U << 3)) ? "true" : "false",
        (p.flags & (1U << 4)) ? "true" : "false",
        static_cast<unsigned>(p.rc_ch8_us),
        static_cast<unsigned>(p.swarm_req_cmd),
        static_cast<unsigned>(p.fc_mode),
        static_cast<unsigned>(p.flow_qual),
        p.x_cm, p.y_cm, p.z_cm, p.vx_cms, p.vy_cms,
        rStr[0], rStr[1], rStr[2], rStr[3],
        pStr[0], pStr[1], pStr[2], pStr[3],
        static_cast<unsigned long>(p.geo_session_id));
}

void printAirborneJson(const uwb_proto::AirborneStatePkt& p) {
    if (!Serial || Serial.availableForWrite() <= 360) return;
    char rStr[4][12];
    for (int i = 0; i < 4; ++i) {
        if (std::isfinite(p.ranges_cm[i])) {
            snprintf(rStr[i], sizeof(rStr[i]), "%.1f", p.ranges_cm[i]);
        } else {
            snprintf(rStr[i], sizeof(rStr[i]), "null");
        }
    }
    Serial.printf(
        "{\"type\":\"airborne\",\"rx_by\":%u,\"node\":%u,\"fc_sys\":%u,"
        "\"armed\":%s,\"cam_ok\":%s,\"uwb_ok\":%s,\"geo_locked\":%s,\"fix\":%s,"
        "\"mode\":%u,\"qual\":%u,\"mask\":%u,\"used\":%u,"
        "\"xyz_cm\":[%.1f,%.1f,%.1f],\"rms_cm\":%.2f,\"hdop\":%.2f,"
        "\"r_cm\":[%s,%s,%s,%s],"
        "\"att_d\":[%.1f,%.1f,%.1f],\"vis_yaw_d\":%.1f,"
        "\"flow\":[%.3f,%.3f],\"session\":%lu}\n",
        static_cast<unsigned>(NODE),
        static_cast<unsigned>(p.hdr.src_node),
        static_cast<unsigned>(p.fc_sysid),
        (p.flags & (1U << 0)) ? "true" : "false",
        (p.flags & (1U << 1)) ? "true" : "false",
        (p.flags & (1U << 2)) ? "true" : "false",
        (p.flags & (1U << 3)) ? "true" : "false",
        (p.flags & (1U << 4)) ? "true" : "false",
        static_cast<unsigned>(p.fc_mode),
        static_cast<unsigned>(p.flow_qual),
        static_cast<unsigned>(p.valid_range_mask),
        static_cast<unsigned>(p.used_anchors),
        p.x_cm, p.y_cm, p.z_cm, p.rms_cm, p.hdop,
        rStr[0], rStr[1], rStr[2], rStr[3],
        p.roll_d, p.pitch_d, p.yaw_d, p.vis_yaw_d,
        p.fx_rads, p.fy_rads,
        static_cast<unsigned long>(p.geo_session_id));
}

void processEspNowQueue(uint32_t now) {
    if (!g_rxQueue) return;
    RxMsg msg{};
    while (xQueueReceive(g_rxQueue, &msg, 0) == pdTRUE) {
        if (msg.len < sizeof(uwb_proto::PacketHeader)) continue;
        const auto* hdr = reinterpret_cast<const uwb_proto::PacketHeader*>(msg.data);
        if (hdr->magic != uwb_proto::kMagic || hdr->version != uwb_proto::kVersion) continue;
        if (hdr->src_node == 0 || hdr->src_node == NODE) continue;

        const auto type = static_cast<uwb_proto::MsgType>(hdr->type);
        if (type == uwb_proto::MsgType::AirborneState &&
            hdr->src_node >= 5 && hdr->src_node <= 8 &&
            msg.len == sizeof(uwb_proto::AirborneStatePkt)) {
            ++g_espRxOk;
            ++g_airRxCount;
            g_lastAirRxMs = now;
            g_lastAirNode = hdr->src_node;
            const auto* p = reinterpret_cast<const uwb_proto::AirborneStatePkt*>(msg.data);
            g_swarm.ingestAirborneV1(*p, now);
            printAirborneJson(*p);
            continue;
        }
        if (type == uwb_proto::MsgType::AirborneStateV2 &&
            hdr->src_node >= 5 && hdr->src_node <= 8 &&
            msg.len == sizeof(uwb_proto::AirborneStateV2Pkt)) {
            ++g_espRxOk;
            ++g_airRxCount;
            g_lastAirRxMs = now;
            g_lastAirNode = hdr->src_node;
            const auto* p = reinterpret_cast<const uwb_proto::AirborneStateV2Pkt*>(msg.data);
            g_swarm.ingestAirborneV2(*p, now);
            printAirborneV2Json(*p);
            continue;
        }
        if (type == uwb_proto::MsgType::SwarmPlan &&
            msg.len == sizeof(uwb_proto::SwarmPlanPkt)) {
            ++g_espRxOk;
            const auto* p = reinterpret_cast<const uwb_proto::SwarmPlanPkt*>(msg.data);
            g_swarm.ingestPlan(*p, now);
            g_lastSwarmCmd = p->swarm_cmd;
            continue;
        }
        if (type == uwb_proto::MsgType::SwarmSafety &&
            msg.len == sizeof(uwb_proto::SwarmSafetyPkt)) {
            ++g_espRxOk;
            const auto* p = reinterpret_cast<const uwb_proto::SwarmSafetyPkt*>(msg.data);
            g_swarm.ingestSafety(*p, now);
            g_lastSwarmCmd = p->swarm_cmd;
            continue;
        }
        if (type == uwb_proto::MsgType::CmdResurvey &&
            hdr->src_node >= 1 && hdr->src_node <= MAX_NODE_ID &&
            msg.len == sizeof(uwb_proto::CmdResurveyPkt)) {
            ++g_espRxOk;
            if (now - g_lastResurveyMs > 2000U) {
                g_lastResurveyMs = now;
                startFreshDiscover(now);
            }
            continue;
        }
        if (hdr->src_node < 1 || hdr->src_node > 4) continue;
        ++g_espRxOk;

        if (type == uwb_proto::MsgType::Hello && msg.len == sizeof(uwb_proto::HelloPkt)) {
            const auto* p = reinterpret_cast<const uwb_proto::HelloPkt*>(msg.data);
            g_peerLastSeenMs[hdr->src_node] = now;
            g_peerChipOk[hdr->src_node] = p->chip_ok;
            if (hdr->src_node == SURVEY_COORDINATOR) {
                g_seenCoordinatorHello = true;
                if (p->session_id != g_sessionId) {
                    g_sessionId = p->session_id;
                    g_state = uwb_proto::AnchorState::Discover;
                    g_survey = {};
                }
            }
        } else if (type == uwb_proto::MsgType::CmdMeasure && msg.len == sizeof(uwb_proto::CmdMeasurePkt)) {
            const auto* p = reinterpret_cast<const uwb_proto::CmdMeasurePkt*>(msg.data);
            if (hdr->src_node == SURVEY_COORDINATOR && p->initiator_id == NODE &&
                millis() - msg.received_ms <= CMD_QUEUE_MAX_MS &&
                p->peer_id >= 1 && p->peer_id <= 4 &&
                uwb_autosurvey::edgeIndex(NODE - 1, p->peer_id - 1) == p->edge_idx &&
                p->samples >= 8 && p->samples <= 40) {
                if (g_haveLastReport && millis() - g_lastReportMs <= CMD_TIMEOUT_MS &&
                    p->session_id == g_lastReport.session_id &&
                    p->peer_id == g_lastReport.peer_id && p->edge_idx == g_lastReport.edge_idx) {
                    sendEspNow(g_lastReport);
                    continue;
                }
                g_survey = {};
                g_state = uwb_proto::AnchorState::Survey;
                const auto em = runBurst(p->peer_id, p->samples);
                uwb_proto::MeasReportPkt rep{};
                uwb_proto::initHeader(rep.hdr, uwb_proto::MsgType::MeasReport, NODE);
                rep.session_id = p->session_id;
                rep.initiator_id = NODE;
                rep.peer_id = p->peer_id;
                rep.edge_idx = p->edge_idx;
                rep.valid = em.valid ? 1 : 0;
                rep.median_cm = em.median_cm;
                rep.mad_cm = em.mad_cm;
                rep.n_valid = em.count;
                g_lastReport = rep;
                g_lastReportMs = millis();
                g_haveLastReport = true;
                for (int r = 0; r < 3; ++r) {
                    sendEspNow(rep);
                    delay(12);
                }
            }
        } else if (type == uwb_proto::MsgType::MeasReport && msg.len == sizeof(uwb_proto::MeasReportPkt)) {
            const auto* p = reinterpret_cast<const uwb_proto::MeasReportPkt*>(msg.data);
            const uint32_t receivedMs = millis();
            if (NODE == SURVEY_COORDINATOR && g_state == uwb_proto::AnchorState::Survey &&
                g_waitingCmd && receivedMs - g_cmdSentMs < CMD_TIMEOUT_MS &&
                receivedMs - g_surveyEpochStartMs < EPOCH_MS &&
                p->session_id == g_measureToken && p->edge_idx == g_surveyEdgeCursor &&
                p->initiator_id == g_pendingInitiator && hdr->src_node == g_pendingInitiator &&
                p->peer_id == g_pendingPeer) {
                uwb_autosurvey::EdgeMeasurement em{};
                em.valid = (p->valid == 1);
                em.count = p->n_valid;
                em.median_cm = p->median_cm;
                em.mad_cm = p->mad_cm;
                finishEdge(em, receivedMs);
            }
        } else if (type == uwb_proto::MsgType::GeometryLock && msg.len == sizeof(uwb_proto::GeometryLockPkt)) {
            const auto* p = reinterpret_cast<const uwb_proto::GeometryLockPkt*>(msg.data);
            if (p->locked == 1 && p->anchor_count == 4 && p->valid_mask == 0x0F &&
                hdr->src_node == SURVEY_COORDINATOR && p->coordinator_id == hdr->src_node &&
                (!g_seenCoordinatorHello || p->session_id == g_sessionId)) {
                const bool newlyLocked = (g_state != uwb_proto::AnchorState::Locked);
                g_coordinatorId = p->coordinator_id;
                g_sessionId = p->session_id;
                g_survey.locked = true;
                g_survey.anchor_count = p->anchor_count;
                g_survey.valid_mask = p->valid_mask;
                for (int i = 0; i < 4; ++i) {
                    g_survey.x_cm[i] = p->x_cm[i];
                    g_survey.y_cm[i] = p->y_cm[i];
                    g_survey.z_cm[i] = p->z_cm[i];
                }
                g_survey.closure_err_cm = p->closure_err_cm;
                g_survey.rms_err_cm = p->rms_err_cm;
                g_survey.status = "locked_4";
                g_state = uwb_proto::AnchorState::Locked;
                if (newlyLocked) {
                    DW1000Ng::startReceive();
                    printLockJson();
                }
            }
        }
    }
}

void tickAutoSurvey(uint32_t now) {
    processEspNowQueue(now);

    // Processing an incoming burst may have advanced the real clock.
    now = millis();
    if (now - g_lastHelloMs >= HELLO_PERIOD_MS && broadcastHello(now)) {
        g_lastHelloMs = now;
        if (NODE == SURVEY_COORDINATOR && g_state == uwb_proto::AnchorState::Survey && !g_announcedEpoch) {
            g_announcedEpoch = true;
            if (static_cast<int32_t>(g_nextEdgeMs - now) < static_cast<int32_t>(EDGE_RETRY_PAUSE_MS)) {
                g_nextEdgeMs = now + EDGE_RETRY_PAUSE_MS;
            }
        }
    }

    if (g_state == uwb_proto::AnchorState::Discover) {
        // A is the lowest id in every complete four-anchor field. Probe even
        // when a peer's HELLO has been lost; only actual UWB ranges qualify.
        if (NODE == SURVEY_COORDINATOR && chipReady && now - g_discoverStartMs >= DISCOVER_MS) {
            startSurveyEpoch(now);
        }
        return;
    }

    if (g_state == uwb_proto::AnchorState::Survey) {
        if (NODE != SURVEY_COORDINATOR) return;
        if (now - g_surveyEpochStartMs >= EPOCH_MS) {
            startSurveyEpoch(now);
            return;
        }
        if (g_waitingCmd) {
            if (now - g_cmdSentMs >= CMD_TIMEOUT_MS) finishEdge({}, now);
            return;
        }
        if (!g_announcedEpoch || static_cast<int32_t>(now - g_nextEdgeMs) < 0) return;
        const uint8_t* phase = g_baseEstablished ? HIGH_EDGES : BASE_EDGES;
        for (uint8_t checked = 0; checked < 3; ++checked) {
            g_surveyEdgeCursor = phase[g_nextPhaseSlot];
            g_nextPhaseSlot = (g_nextPhaseSlot + 1U) % 3U;
            if (!g_edges[g_surveyEdgeCursor].valid) {
                dispatchEdge(now);
                return;
            }
        }
        if (!g_baseEstablished) {
            if (!establishSurveyBase()) {
                Serial.printf("{\"type\":\"survey_reject\",\"session\":%lu,\"reason\":\"invalid_ABD_triangle\"}\n",
                              static_cast<unsigned long>(g_sessionId));
                startSurveyEpoch(now);
                return;
            }
            g_baseEstablished = true;
            g_nextPhaseSlot = 0;
            return;
        }

        g_survey = uwb_autosurvey::solveAutoSurvey(g_edges, uwb_autosurvey::kDefaultAnchorZCm);
        printLockJson();
        if (g_survey.locked && g_survey.anchor_count == 4 && g_survey.valid_mask == 0x0F) {
            g_state = uwb_proto::AnchorState::Locked;
            broadcastLock();
            g_lastLockBcastMs = now;
            DW1000Ng::startReceive();
        } else {
            // A coherent but inconsistent set must never be reused as a lock.
            startSurveyEpoch(now);
        }
        return;
    }

    if (g_state == uwb_proto::AnchorState::Locked) {
        if (g_coordinatorId == NODE && now - g_lastLockBcastMs >= LOCK_BCAST_MS) {
            g_lastLockBcastMs = now;
            broadcastLock();
        }
    }
}

void tickSwarmEdgeCompute(uint32_t now) {
    if (g_state != uwb_proto::AnchorState::Locked) return;
    if (now - g_lastSwarmTickMs < 100U) return;
    g_lastSwarmTickMs = now;

    const uint8_t actMask = g_swarm.activeDroneMask(now);
    if (NODE == 1) {
        if (actMask != 0 || g_lastSwarmCmd != 0) {
            if (g_swarm.buildSwarmPlan(g_survey, g_sessionId, now, NODE, ++g_swarmSeq, false, g_lastPlanCache)) {
                g_swarm.ingestPlan(g_lastPlanCache, now);
                g_lastSwarmCmd = g_lastPlanCache.swarm_cmd;
                if (sendEspNow(g_lastPlanCache)) ++g_swarmTxCount;
            }
        }
    } else if (NODE == 2) {
        const uwb_proto::SwarmPlanPkt* planPtr = g_swarm.freshPlan(now);
        if (!planPtr && g_swarm.shouldFailoverPlan(now)) {
            if (g_swarm.buildSwarmPlan(g_survey, g_sessionId, now, NODE, ++g_swarmSeq, true, g_lastPlanCache)) {
                g_swarm.ingestPlan(g_lastPlanCache, now);
                if (sendEspNow(g_lastPlanCache)) ++g_swarmTxCount;
                planPtr = &g_lastPlanCache;
            }
        }
        if (actMask != 0 || g_lastSwarmCmd != 0) {
            if (g_swarm.buildSwarmSafety(planPtr, g_survey, g_sessionId, now, NODE, ++g_swarmSeq, false, g_lastSafetyCache)) {
                g_swarm.ingestSafety(g_lastSafetyCache, now);
                g_lastSwarmCmd = g_lastSafetyCache.swarm_cmd;
                if (sendEspNow(g_lastSafetyCache)) ++g_swarmTxCount;
            }
        }
    } else if (NODE == 3) {
        const auto sum = g_swarm.auditDrones(g_survey, now);
        if (sum.active_mask != 0 && (now - g_lastAuditPrintMs >= 500U)) {
            g_lastAuditPrintMs = now;
            if (Serial && Serial.availableForWrite() > 200) {
                Serial.printf(
                    "{\"type\":\"swarm_audit\",\"node\":3,\"active\":%u,\"alert\":%u,"
                    "\"resid_cm\":[%.1f,%.1f,%.1f,%.1f],\"worst\":[%u,%u,%u,%u]}\n",
                    static_cast<unsigned>(sum.active_mask),
                    static_cast<unsigned>(sum.alert_mask),
                    sum.entries[0].max_resid_cm, sum.entries[1].max_resid_cm,
                    sum.entries[2].max_resid_cm, sum.entries[3].max_resid_cm,
                    static_cast<unsigned>(sum.entries[0].worst_anchor),
                    static_cast<unsigned>(sum.entries[1].worst_anchor),
                    static_cast<unsigned>(sum.entries[2].worst_anchor),
                    static_cast<unsigned>(sum.entries[3].worst_anchor));
            }
        }
    } else if (NODE == 4) {
        g_swarm.tickWatchdog(now);
        if (g_swarm.shouldFailoverSafety(now)) {
            const uwb_proto::SwarmPlanPkt* planPtr = g_swarm.freshPlan(now);
            if (g_swarm.buildSwarmSafety(planPtr, g_survey, g_sessionId, now, NODE, ++g_swarmSeq, true, g_lastSafetyCache)) {
                g_swarm.ingestSafety(g_lastSafetyCache, now);
                g_lastSwarmCmd = g_lastSafetyCache.swarm_cmd;
                if (sendEspNow(g_lastSafetyCache)) ++g_swarmTxCount;
            }
        }
        if (actMask != 0 && (now - g_lastWatchdogPrintMs >= 1000U)) {
            g_lastWatchdogPrintMs = now;
            if (Serial && Serial.availableForWrite() > 200) {
                Serial.printf(
                    "{\"type\":\"swarm_watchdog\",\"node\":4,\"active\":%u,\"events\":%u,"
                    "\"plan_fo\":%s,\"safety_fo\":%s}\n",
                    static_cast<unsigned>(actMask),
                    static_cast<unsigned>(g_swarm.ringCount()),
                    g_swarm.shouldFailoverPlan(now) ? "true" : "false",
                    g_swarm.shouldFailoverSafety(now) ? "true" : "false");
            }
        }
    }
}
#endif

void updateNodeIndicator(uint32_t now) {
    static bool wasLit = false;
    bool lit = false;
#if !UWB_NO_WIFI
    if (g_state != uwb_proto::AnchorState::Locked) {
        lit = ((now / 150) % 2) == 0;
    } else
#endif
    {
        const uint32_t cycleTime = now % ID_CYCLE_MS;
        lit = cycleTime < ID_BLINKS * ID_PULSE_SLOT_MS &&
              cycleTime % ID_PULSE_SLOT_MS < ID_PULSE_ON_MS;
    }
    if (lit != wasLit) {
        digitalWrite(LED_BUILTIN, lit ? LOW : HIGH);
        wasLit = lit;
    }
}

void reportStatus() {
#if UWB_NO_WIFI
    Serial.printf("{\"type\":\"node_hb\",\"node\":%u,\"wifi\":false,\"state\":\"responder_nowifi\","
                  "\"chip_ok\":%s,\"dev_id\":\"0x%08lX\",\"ant_delay\":%u,\"stage\":\"%s\","
                  "\"rx_ok\":%lu}\n",
                  NODE, chipReady ? "true" : "false",
                  static_cast<unsigned long>(deviceId), antennaDelay, radioStage,
                  static_cast<unsigned long>(rxRespondCount));
#else
    const char* stName = g_state == uwb_proto::AnchorState::Locked ? "locked"
                       : (g_state == uwb_proto::AnchorState::Survey ? "survey" : "discover");
    Serial.printf("{\"type\":\"node_hb\",\"node\":%u,\"role\":\"%s\",\"wifi\":true,\"state\":\"%s\","
                  "\"coord\":%u,\"wifi_mask\":%u,\"locked\":%s,\"anchor_cnt\":%u,"
                  "\"chip_ok\":%s,\"dev_id\":\"0x%08lX\",\"ant_delay\":%u,\"stage\":\"%s\","
                  "\"rx_ok\":%lu,\"esp_tx\":%lu,\"esp_rx\":%lu,\"air_rx\":%lu,"
                  "\"swarm_tx\":%lu,\"swarm_cmd\":%u,\"active_drones\":%u}\n",
                  NODE, pillarRoleName(), stName, g_coordinatorId, activeWifiMask(millis()),
                  g_survey.locked ? "true" : "false", g_survey.anchor_count,
                  chipReady ? "true" : "false",
                  static_cast<unsigned long>(deviceId), antennaDelay, radioStage,
                  static_cast<unsigned long>(rxRespondCount),
                  static_cast<unsigned long>(g_espTxOk),
                  static_cast<unsigned long>(g_espRxOk),
                  static_cast<unsigned long>(g_airRxCount),
                  static_cast<unsigned long>(g_swarmTxCount),
                  static_cast<unsigned>(g_lastSwarmCmd),
                  static_cast<unsigned>(g_swarm.activeDroneMask(millis())));
#endif
}

void reportRange(uint8_t peer) {
    const uint8_t token = ++exchangeSequence;
    Frame result;
    const char* error = "chip_unavailable";
    if (chipReady) {
        error = measure(peer, token, result);
        DW1000Ng::startReceive();
    }
    if (!error) {
        const auto mm = DW1000NgUtils::bytesAsValue(&result[DATA], 4);
        if (mm == NO_RANGE) {
            error = "invalid_distance";
        } else {
            char rssi[20], fp[20];
            formatPower(rssi, sizeof(rssi), DW1000NgUtils::bytesAsValue(&result[DATA + 4], 2));
            formatPower(fp, sizeof(fp), DW1000NgUtils::bytesAsValue(&result[DATA + 6], 2));
            Serial.printf("{\"type\":\"range\",\"node\":%u,\"peer\":%u,\"seq\":%u,"
                          "\"distance_m\":%.3f,\"rssi\":%s,\"fp\":%s}\n",
                          NODE, peer, token, mm / 1000.0, rssi, fp);
            return;
        }
    }
    Serial.printf("{\"type\":\"range\",\"node\":%u,\"peer\":%u,\"seq\":%u,\"error\":\"%s\"}\n",
                  NODE, peer, token, error);
}

void handleCommands() {
    static char command[48];
    static size_t length = 0;
    static bool overflow = false;
    for (unsigned i = 0; i < sizeof(command) && Serial.available(); ++i) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;
        if (c != '\n') {
            if (length < sizeof(command) - 1) command[length++] = c;
            else overflow = true;
            continue;
        }
        command[length] = '\0';
        unsigned value = 0;
        char extra = 0;
        if (!overflow && sscanf(command, "RANGE %u %c", &value, &extra) == 1 &&
            value >= 1 && value <= MAX_NODE_ID && value != NODE) {
            reportRange(value);
        } else if (!overflow && (strcmp(command, "PING") == 0 || strcmp(command, "STATUS") == 0)) {
            reportStatus();
#if !UWB_NO_WIFI
            if (g_survey.locked) printLockJson();
#endif
        } else if (!overflow && strcmp(command, "SWARM_STATUS") == 0) {
#if !UWB_NO_WIFI
            const uint32_t nowMs = millis();
            Serial.printf("{\"type\":\"swarm_status\",\"node\":%u,\"role\":\"%s\","
                          "\"active_drones\":%u,\"swarm_cmd\":%u,\"swarm_tx\":%lu,"
                          "\"plan_fo\":%s,\"safety_fo\":%s}\n",
                          NODE, pillarRoleName(),
                          static_cast<unsigned>(g_swarm.activeDroneMask(nowMs)),
                          static_cast<unsigned>(g_lastSwarmCmd),
                          static_cast<unsigned long>(g_swarmTxCount),
                          g_swarm.shouldFailoverPlan(nowMs) ? "true" : "false",
                          g_swarm.shouldFailoverSafety(nowMs) ? "true" : "false");
#else
            Serial.printf("{\"type\":\"swarm_status\",\"node\":%u,\"role\":\"responder_nowifi\"}\n", NODE);
#endif
        } else if (!overflow && strcmp(command, "SWARM_LOG") == 0) {
            const size_t cnt = g_swarm.ringCount();
            const size_t start = g_swarm.ringStartIdx();
            const auto* ring = g_swarm.ringData();
            Serial.printf("{\"type\":\"swarm_log\",\"node\":%u,\"count\":%u,\"events\":[",
                          NODE, static_cast<unsigned>(cnt));
            for (size_t k = 0; k < cnt; ++k) {
                const auto& ev = ring[(start + k) % 32U];
                Serial.printf("%s{\"ms\":%lu,\"code\":%u,\"node\":%u,\"cm\":%.1f}",
                              k ? "," : "", static_cast<unsigned long>(ev.ms),
                              static_cast<unsigned>(ev.code), static_cast<unsigned>(ev.node), ev.val_cm);
            }
            Serial.println("]}");
        } else if (!overflow && strcmp(command, "SURVEY") == 0) {
#if !UWB_NO_WIFI
            uwb_proto::CmdResurveyPkt pkt{};
            uwb_proto::initHeader(pkt.hdr, uwb_proto::MsgType::CmdResurvey, NODE);
            pkt.session_id = g_sessionId + 1;
            sendEspNow(pkt);
            startFreshDiscover(millis());
#endif
            reportStatus();
        } else if (!overflow && sscanf(command, "DELAY %u %c", &value, &extra) == 1 &&
                   value >= 10000 && value <= 22000 && chipReady) {
            antennaDelay = value;
            DW1000Ng::forceTRxOff();
            DW1000Ng::setAntennaDelay(antennaDelay);
            DW1000Ng::startReceive();
            reportStatus();
        } else {
            Serial.printf("{\"type\":\"command_error\",\"node\":%u}\n", NODE);
        }
        length = 0;
        overflow = false;
    }
}

} // namespace

void setup() {
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, HIGH);
    Serial.setTxBufferSize(2048);
    Serial.begin(115200);
    Serial.setTxTimeoutMs(5);

    pinMode(CS_PIN, OUTPUT);
    digitalWrite(CS_PIN, HIGH);
    SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);
    checkRadio();

#if !UWB_NO_WIFI
    initEspNow();
    g_measureToken = esp_random();
    g_sessionId = esp_random() | 1U;
    g_discoverStartMs = millis();
#endif

    lastHeartbeat = millis();
    reportStatus();
}

void loop() {
    const uint32_t now = millis();
    updateNodeIndicator(now);
    if (chipReady) listen();

#if !UWB_NO_WIFI
    tickAutoSurvey(now);
    tickSwarmEdgeCompute(now);
#endif

    handleCommands();
    if (now - lastHeartbeat >= HEARTBEAT_MS) {
        checkRadio();
        reportStatus();
        lastHeartbeat = now;
    }
    delay(1);
}
