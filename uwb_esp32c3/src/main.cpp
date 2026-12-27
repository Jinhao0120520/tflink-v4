#include <Arduino.h>
#include "range_filter.h"
#include <SPI.h>
#include <DW1000Ng.hpp>
#include <SPIporting.hpp>
#include <DW1000NgUtils.hpp>
#include <DW1000NgTime.hpp>
#include <DW1000NgConstants.hpp>
#include <DW1000NgRanging.hpp>
#include <DW1000NgRTLS.hpp>

// ============================================================================
// ESP32-C3 + B&T BU01 (DW1000) 安全腳位定義 (避開 GPIO 2/8/9 啟動腳與 18/19 USB腳)
// ============================================================================
#if CONFIG_IDF_TARGET_ESP32S3
// XIAO ESP32-S3 實際接線：D1=RST, D2=IRQ(未用), IO1(D0)=CS, D8=CLK, D9=MISO, D10=MOSI
static const uint8_t PIN_RST  = 2; // D1
static const uint8_t PIN_SCK  = 7; // D8
static const uint8_t PIN_MISO = 8; // D9
static const uint8_t PIN_MOSI = 9; // D10
static const uint8_t PIN_SS   = 1; // IO1 (D0)
#else
static const uint8_t PIN_RST  = 3; // BU01 Pin 3  (RSTn)
static const uint8_t PIN_SCK  = 4; // BU01 Pin 20 (CLK)
static const uint8_t PIN_MISO = 5; // BU01 Pin 19 (MISO)
static const uint8_t PIN_MOSI = 6; // BU01 Pin 18 (MOSI)
static const uint8_t PIN_SS   = 7; // BU01 Pin 17 (CSn)
#endif

// 天線延遲預設基準值 (亦可在 3D 上位機直接一鍵軟體校準偏移，免重燒)
static uint16_t g_antennaDelay = 16436;

// Build both endpoints with -DUWB_LEGACY_PHY=1 to use the original air settings.
#ifndef UWB_LEGACY_PHY
#define UWB_LEGACY_PHY 0
#endif
static constexpr uint16_t sfdTimeout = UWB_LEGACY_PHY ? 273 : 129;
static constexpr uint16_t finalDelayUs = UWB_LEGACY_PHY ? 1000 : 2300;
static uint32_t lastRadioActivityMs = 0;
static device_configuration_t DEFAULT_CONFIG = {
    false,
    true,
    true,
    true,
    false,
    SFDMode::STANDARD_SFD,
    Channel::CHANNEL_5,
#if UWB_LEGACY_PHY
    DataRate::RATE_850KBPS,
    PulseFrequency::FREQ_16MHZ,
    PreambleLength::LEN_256,
    PreambleCode::CODE_3
#else
    DataRate::RATE_6800KBPS,
    PulseFrequency::FREQ_64MHZ,
    PreambleLength::LEN_128,
    PreambleCode::CODE_9
#endif
};

// 同時向原生 USB CDC (Serial) 與硬體 UART0 (Serial0) 安全非阻塞輸出，通吃所有 ESP32-C3 板型
static void dualPrintln(const char* line) {
    Serial0.println(line);
#if ARDUINO_USB_CDC_ON_BOOT
    if (Serial && Serial.availableForWrite() > (int)strlen(line) + 4) {
        Serial.println(line);
    }
#endif
}

static bool checkChipConnected(char* idOut, size_t idLen) {
    SPIporting::setSPIspeed(SPIClock::FAST);
    char msg[128] = {0};
    DW1000Ng::getPrintableDeviceIdentifier(msg);
    strncpy(idOut, msg, idLen - 1);
    idOut[idLen - 1] = '\0';
    return (strstr(msg, "DECA") != nullptr);
}

#if defined(UWB_ROLE_ANCHOR)
// ============================================================================
// 主機 (Anchor)：插在電腦 USB，負責雙向測距計算並即時回傳給 3D 上位機
// ============================================================================
static frame_filtering_configuration_t ANCHOR_FRAME_FILTER_CONFIG = {
    false, false, true, false, false, false, false, true
};

static byte tag_shortAddress[] = {0x05, 0x00};
static uint16_t blink_rate = 60; // 約 12~15 Hz 即時更新率

static RangeFilter rangeFilter;
static uint32_t bootId;
static uint32_t pktSeq = 0;
static uint32_t lastHeartbeatMs = 0;
static uint32_t lastRangeMs = 0;
static char g_devId[64] = {0};
static bool g_chipOk = false;

static void emitRange(float raw, uint32_t stamp) {
    const float rx = DW1000Ng::getReceivePower();
    const float fp = DW1000Ng::getFirstPathPower();
    const float delta = rx - fp;
    float filtered = 0, speed = 0;
    const char* reason = rangeFilter.update(raw, delta, stamp, filtered, speed);
    // JSON numbers must be finite. Keep rejected observations available for calibration.
    auto number = [](char (&buf)[24], float value) {
        if (std::isfinite(value)) snprintf(buf, sizeof(buf), "%.3f", value);
        else strcpy(buf, "null");
    };
    char rawText[24], rxText[24], fpText[24];
    number(rawText, raw);
    number(rxText, rx);
    number(fpText, fp);
    char out[256];
    ++pktSeq;
    if (reason) {
        snprintf(out, sizeof(out),
                 R"({"type":"uwb_rejected","seq":%lu,"boot":%lu,"t_ms":%lu,"raw_m":%s,"rssi":%s,"fp":%s,"reason":"%s"})",
                 (unsigned long)pktSeq, (unsigned long)bootId, (unsigned long)stamp,
                 rawText, rxText, fpText, reason);
    } else {
        lastRangeMs = stamp;
        snprintf(out, sizeof(out),
                 R"({"type":"uwb","seq":%lu,"boot":%lu,"t_ms":%lu,"raw_m":%s,"avg_m":%.3f,"speed_mps":%.3f,"rssi":%s,"fp":%s})",
                 (unsigned long)pktSeq, (unsigned long)bootId, (unsigned long)stamp,
                 rawText, filtered, speed, rxText, fpText);
    }
    dualPrintln(out);
}

static void initAnchorUwb() {
    lastRadioActivityMs = millis();
    DW1000Ng::initializeNoInterrupt(PIN_SS, PIN_RST);
    rangeFilter = RangeFilter{};
    g_chipOk = checkChipConnected(g_devId, sizeof(g_devId));
    if (!g_chipOk) return;

    DW1000Ng::applyConfiguration(DEFAULT_CONFIG);
    DW1000Ng::enableFrameFiltering(ANCHOR_FRAME_FILTER_CONFIG);
    DW1000Ng::setEUI("AA:BB:CC:DD:EE:FF:00:01");
    DW1000Ng::setPreambleDetectionTimeout(UWB_LEGACY_PHY ? 64 : 0);
    DW1000Ng::setSfdDetectionTimeout(sfdTimeout);
    DW1000Ng::setReceiveFrameWaitTimeoutPeriod(UWB_LEGACY_PHY ? 2000 : 4000);
    DW1000Ng::setNetworkId(RTLS_APP_ID);
    DW1000Ng::setDeviceAddress(1);
    DW1000Ng::setAntennaDelay(g_antennaDelay);
    DW1000Ng::startReceive();
}

void setup() {
    Serial0.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
    Serial.begin(115200);
    Serial.setTxTimeoutMs(5);
#endif
    delay(800);

    SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI);
    bootId = esp_random();
    initAnchorUwb();

    char line[192];
    snprintf(line, sizeof(line),
             "{\"type\":\"status\",\"role\":\"ANCHOR\",\"chip_ok\":%s,\"dev_id\":\"%s\"}",
             g_chipOk ? "true" : "false", g_devId);
    dualPrintln(line);
}

void loop() {
    uint32_t now = millis();

    // 每 1.5 秒回報一次主機健康心跳 (方便上位機顯示晶片焊接狀態與等待從機提示)
    if (now - lastHeartbeatMs >= 1500) {
        lastHeartbeatMs = now;
        char hb[240];
        snprintf(hb, sizeof(hb),
                 R"({"type":"hb","role":"ANCHOR","chip_ok":%s,"dev_id":"%s","age_ms":%lu})",
                 g_chipOk ? "true" : "false", g_devId,
                 (unsigned long)(lastRangeMs == 0 ? 999999UL : (now - lastRangeMs)));
        dualPrintln(hb);
    }

    if (now - lastRadioActivityMs > 2000) initAnchorUwb();
    if (!g_chipOk) { delay(10); return; }
    if (DW1000Ng::isReceiveTimeout()) {
        DW1000Ng::clearReceiveTimeoutStatus();
        DW1000Ng::startReceive();
    }

    if (DW1000Ng::isReceiveDone()) {
        lastRadioActivityMs = millis();
        DW1000Ng::clearReceiveStatus();
        size_t recv_len = DW1000Ng::getReceivedDataLength();
        if (recv_len > 0 && recv_len <= 64) {
            byte recv_data[64];
            DW1000Ng::getReceivedData(recv_data, recv_len);

            if (recv_data[0] == BLINK && recv_len >= 10) {
                DW1000NgRTLS::transmitRangingInitiation(&recv_data[2], tag_shortAddress);
                DW1000NgRTLS::waitForTransmission();

                RangeAcceptResult result = DW1000NgRTLS::anchorRangeAccept(
                    NextActivity::ACTIVITY_FINISHED, blink_rate
                );
                if (result.success) emitRange(result.range, millis());
            }
        }
        DW1000Ng::startReceive();
    }
    delay(1);
}

#else
// ============================================================================
// 從機 (Tag)：插行動電源手持走動，不依賴電腦 USB 即可全速自動發起雙向測距
// ============================================================================
static frame_filtering_configuration_t TAG_FRAME_FILTER_CONFIG = {
    false, false, true, false, false, false, false, false
};

static uint32_t blink_rate = 60;
static uint32_t lastDiagMs = 0;
static uint32_t okCount = 0;
static char g_devId[64] = {0};

static bool g_tagChipOk = false;

static void initTagUwb() {
    lastRadioActivityMs = millis();
    DW1000Ng::initializeNoInterrupt(PIN_SS, PIN_RST);
    g_tagChipOk = checkChipConnected(g_devId, sizeof(g_devId));
    if (!g_tagChipOk) return;

    DW1000Ng::applyConfiguration(DEFAULT_CONFIG);
    DW1000Ng::enableFrameFiltering(TAG_FRAME_FILTER_CONFIG);
    DW1000Ng::setEUI("AA:BB:CC:DD:EE:FF:00:02");
    DW1000Ng::setPreambleDetectionTimeout(UWB_LEGACY_PHY ? 15 : 0);
    DW1000Ng::setSfdDetectionTimeout(sfdTimeout);
    DW1000Ng::setReceiveFrameWaitTimeoutPeriod(UWB_LEGACY_PHY ? 1500 : 4000);
    DW1000Ng::setNetworkId(RTLS_APP_ID);
    DW1000Ng::setAntennaDelay(g_antennaDelay);
}

void setup() {
    Serial0.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
    Serial.begin(115200);
    Serial.setTxTimeoutMs(5);
#endif
    delay(1200);

    SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI);
    initTagUwb();

    char msg[160];
    snprintf(msg, sizeof(msg),
             "{\"type\":\"tag_hb\",\"role\":\"TAG\",\"chip_ok\":%s,\"dev_id\":\"%s\",\"ok_cnt\":0}",
             g_tagChipOk ? "true" : "false", g_devId);
    dualPrintln(msg);
}

void loop() {
    uint32_t now = millis();
    if (now - lastDiagMs >= 1500) {
        lastDiagMs = now;
        char msg[160];
        snprintf(msg, sizeof(msg),
                 "{\"type\":\"tag_hb\",\"role\":\"TAG\",\"chip_ok\":%s,\"dev_id\":\"%s\",\"ok_cnt\":%lu}",
                 g_tagChipOk ? "true" : "false", g_devId, (unsigned long)okCount);
        dualPrintln(msg);
    }

    if (now - lastRadioActivityMs > 2000) initTagUwb();
    if (g_tagChipOk) {
        const auto request = DW1000NgRTLS::tagRangeRequest();
        if (request.success) lastRadioActivityMs = millis();
        const auto res = request.success
            ? DW1000NgRTLS::tagRangeInfrastructure(request.target_anchor, finalDelayUs)
            : RangeInfrastructureResult{false, 0};
        if (res.success) {
            lastRadioActivityMs = millis();
            okCount++;
            if (res.new_blink_rate >= 30 && res.new_blink_rate <= 500) {
                blink_rate = res.new_blink_rate;
            }
        }
        delay(blink_rate);
    } else {
        delay(100);
    }
}
#endif
