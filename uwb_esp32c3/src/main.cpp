#include <Arduino.h>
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

static device_configuration_t DEFAULT_CONFIG = {
    false,
    true,
    true,
    true,
    false,
    SFDMode::STANDARD_SFD,
    Channel::CHANNEL_5,
    DataRate::RATE_850KBPS,
    PulseFrequency::FREQ_16MHZ,
    PreambleLength::LEN_256,
    PreambleCode::CODE_3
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
    char msg[128] = {0};
    SPIporting::setSPIspeed(SPIClock::SLOW);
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

static float distBuf[5] = {0};
static uint8_t bufIdx = 0;
static bool bufFull = false;
static uint32_t pktSeq = 0;
static uint32_t lastHeartbeatMs = 0;
static uint32_t lastRangeMs = 0;
static char g_devId[64] = {0};
static bool g_chipOk = false;
static int g_misoPu = -1;
static uint32_t g_idCs1 = 0;
static uint32_t g_idCs4 = 0;

static void initAnchorUwb() {
    DW1000Ng::initializeNoInterrupt(PIN_SS, PIN_RST);
    g_chipOk = checkChipConnected(g_devId, sizeof(g_devId));

    DW1000Ng::applyConfiguration(DEFAULT_CONFIG);
    DW1000Ng::enableFrameFiltering(ANCHOR_FRAME_FILTER_CONFIG);
    DW1000Ng::setEUI("AA:BB:CC:DD:EE:FF:00:01");
    DW1000Ng::setPreambleDetectionTimeout(64);
    DW1000Ng::setSfdDetectionTimeout(273);
    DW1000Ng::setReceiveFrameWaitTimeoutPeriod(2000);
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

    // 快速硬體診斷：檢查 MISO 準位，並以低速直接讀取 DW1000 Reg 0x00 (測試 CS=1 與 CS=4)
    pinMode(PIN_MISO, INPUT_PULLUP);
    delay(2);
    g_misoPu = digitalRead(PIN_MISO);
    pinMode(PIN_MISO, INPUT);

    auto probeReg0 = [&](uint8_t csPin) -> uint32_t {
        pinMode(csPin, OUTPUT);
        digitalWrite(csPin, HIGH);
        delay(2);
        SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
        digitalWrite(csPin, LOW);
        SPI.transfer(0x00);
        uint32_t b0 = SPI.transfer(0x00);
        uint32_t b1 = SPI.transfer(0x00);
        uint32_t b2 = SPI.transfer(0x00);
        uint32_t b3 = SPI.transfer(0x00);
        digitalWrite(csPin, HIGH);
        SPI.endTransaction();
        return (b3 << 24) | (b2 << 16) | (b1 << 8) | b0;
    };
    g_idCs1 = probeReg0(1);
    g_idCs4 = probeReg0(4);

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
        g_chipOk = checkChipConnected(g_devId, sizeof(g_devId));
        if (!g_chipOk) {
            initAnchorUwb();
        }
        char hb[240];
        snprintf(hb, sizeof(hb),
                 "{\"type\":\"hb\",\"role\":\"ANCHOR\",\"chip_ok\":%s,\"dev_id\":\"%s\",\"miso_pu\":%d,\"cs1\":\"%08lX\",\"cs4\":\"%08lX\",\"age_ms\":%lu}",
                 g_chipOk ? "true" : "false", g_devId,
                 g_misoPu, (unsigned long)g_idCs1, (unsigned long)g_idCs4,
                 (unsigned long)(lastRangeMs == 0 ? 999999UL : (now - lastRangeMs)));
        dualPrintln(hb);
    }

    if (DW1000Ng::isReceiveTimeout()) {
        DW1000Ng::clearReceiveTimeoutStatus();
        DW1000Ng::startReceive();
    }

    if (DW1000Ng::isReceiveDone()) {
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
                if (result.success && isfinite(result.range) && result.range > -5.0 && result.range < 250.0) {
                    float rawDist = (float)result.range;
                    if (rawDist < 0.0f) rawDist = 0.0f;

                    distBuf[bufIdx] = rawDist;
                    bufIdx = (bufIdx + 1) % 5;
                    if (bufIdx == 0) bufFull = true;

                    uint8_t count = bufFull ? 5 : bufIdx;
                    float sum = 0.0f;
                    for (uint8_t i = 0; i < count; i++) sum += distBuf[i];
                    float avgDist = sum / (float)count;

                    float rxPower = DW1000Ng::getReceivePower();
                    float fpPower = DW1000Ng::getFirstPathPower();
                    pktSeq++;
                    lastRangeMs = millis();

                    char out[220];
                    snprintf(out, sizeof(out),
                             "{\"type\":\"uwb\",\"seq\":%lu,\"raw_m\":%.3f,\"avg_m\":%.3f,\"rssi\":%.1f,\"fp\":%.1f}",
                             (unsigned long)pktSeq, rawDist, avgDist, rxPower, fpPower);
                    dualPrintln(out);
                }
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
    DW1000Ng::initializeNoInterrupt(PIN_SS, PIN_RST);
    g_tagChipOk = checkChipConnected(g_devId, sizeof(g_devId));

    DW1000Ng::applyConfiguration(DEFAULT_CONFIG);
    DW1000Ng::enableFrameFiltering(TAG_FRAME_FILTER_CONFIG);
    DW1000Ng::setEUI("AA:BB:CC:DD:EE:FF:00:02");
    DW1000Ng::setPreambleDetectionTimeout(15);
    DW1000Ng::setSfdDetectionTimeout(273);
    DW1000Ng::setReceiveFrameWaitTimeoutPeriod(1500);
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
        g_tagChipOk = checkChipConnected(g_devId, sizeof(g_devId));
        if (!g_tagChipOk) {
            initTagUwb();
        }
        char msg[160];
        snprintf(msg, sizeof(msg),
                 "{\"type\":\"tag_hb\",\"role\":\"TAG\",\"chip_ok\":%s,\"dev_id\":\"%s\",\"ok_cnt\":%lu}",
                 g_tagChipOk ? "true" : "false", g_devId, (unsigned long)okCount);
        dualPrintln(msg);
    }

    if (g_tagChipOk) {
        RangeInfrastructureResult res = DW1000NgRTLS::tagTwrLocalize(1000);
        if (res.success) {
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
