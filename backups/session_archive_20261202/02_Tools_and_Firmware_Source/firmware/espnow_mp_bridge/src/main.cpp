#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// Onboard user LED pins:
// - XIAO ESP32-S3: GPIO 21 (Active LOW)
// - XIAO ESP32-C3: GPIO 10 (D10) (High/Low depending on external wiring, we enable both to guarantee solid ON)
#if defined(CONFIG_IDF_TARGET_ESP32S3)
static constexpr int LED_PIN = 21;
static constexpr bool LED_ACTIVE_LEVEL = LOW; // S3 built-in LED is active LOW
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
static constexpr int LED_PIN = 10; // D10 on XIAO C3
static constexpr bool LED_ACTIVE_LEVEL = HIGH; // Standard external LED pull-down
#else
static constexpr int LED_PIN = 21;
static constexpr bool LED_ACTIVE_LEVEL = LOW;
#endif

// Hard-bound MAC addresses for zero-loss bidirectional link
static const uint8_t AIR_S3_MAC_1[6]  = {0x10, 0xB4, 0x1D, 0xE9, 0x11, 0x90}; // S3 Unit #1
static const uint8_t AIR_S3_MAC_2[6]  = {0x10, 0xB4, 0x1D, 0xE9, 0x11, 0xB8}; // S3 Unit #2
static const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static uint8_t s_active_air_s3_mac[6] = {0x10, 0xB4, 0x1D, 0xE9, 0x11, 0xB8}; // Default to currently plugged S3

// Fixed Wi-Fi Channel for ESP-NOW (Channel 6 locked)
static constexpr uint8_t FIXED_ESPNOW_CHANNEL = 6;

// Packet buffer for serial -> espnow forwarding
static constexpr size_t ESPNOW_CHUNK_SIZE = 240; // Max payload per ESP-NOW packet is 250 bytes
static uint8_t s_serial_tx_buf[ESPNOW_CHUNK_SIZE];
static size_t s_serial_tx_len = 0;
static uint32_t s_last_serial_rx_ms = 0;

// Video packet header over ESP-NOW
struct VideoPktHeader {
    uint8_t  magic[2];       // 'V', 'I'
    uint16_t frame_seq;
    uint8_t  chunk_idx;
    uint8_t  total_chunks;
    uint16_t chunk_len;
} __attribute__((packed));

static constexpr size_t MAX_CHUNK_PAYLOAD = 220;
static constexpr size_t FRAME_BUF_SIZE = 16384;
static uint8_t s_frame_buf[FRAME_BUF_SIZE];
static uint8_t s_ready_buf[FRAME_BUF_SIZE];
static volatile size_t s_ready_len = 0;
static volatile bool s_frame_ready = false;

static uint16_t s_cur_frame_seq = 0xFFFF;
static uint32_t s_chunks_mask = 0;
static uint8_t s_cur_total_chunks = 0;
static size_t s_cur_frame_len = 0;
static bool s_receiving_frame = false;

// Stream frame delimiter: 0xFF, 0xAA, 0x55, 0xFF
static const uint8_t VIDEO_FRAME_MAGIC[4] = {0xFF, 0xAA, 0x55, 0xFF};

static void processVideoPacket(const uint8_t *data, int len) {
    if (len < static_cast<int>(sizeof(VideoPktHeader))) return;
    const VideoPktHeader *hdr = reinterpret_cast<const VideoPktHeader *>(data);
    const uint8_t *payload = data + sizeof(VideoPktHeader);
    const size_t payload_len = hdr->chunk_len;

    if (hdr->chunk_idx >= 32 || hdr->total_chunks > 32 || hdr->total_chunks == 0) return;

    if (hdr->frame_seq != s_cur_frame_seq) {
        // New frame sequence detected
        s_cur_frame_seq = hdr->frame_seq;
        s_chunks_mask = 0;
        s_cur_total_chunks = hdr->total_chunks;
        s_cur_frame_len = 0;
        s_receiving_frame = true;
    }

    if (s_receiving_frame && hdr->total_chunks == s_cur_total_chunks) {
        const size_t offset = static_cast<size_t>(hdr->chunk_idx) * MAX_CHUNK_PAYLOAD;
        if (offset + payload_len <= FRAME_BUF_SIZE) {
            memcpy(s_frame_buf + offset, payload, payload_len);
            s_chunks_mask |= (1UL << hdr->chunk_idx);

            if (hdr->chunk_idx == (hdr->total_chunks - 1)) {
                s_cur_frame_len = offset + payload_len;
            }
        }

        const uint32_t expected_mask = (s_cur_total_chunks >= 32) ? 0xFFFFFFFFUL : ((1UL << s_cur_total_chunks) - 1UL);
        // Only if 100% of chunks were received with zero missing chunks, copy to ready buffer
        if (s_chunks_mask == expected_mask && s_cur_frame_len > 0) {
            if (!s_frame_ready) {
                memcpy(s_ready_buf, s_frame_buf, s_cur_frame_len);
                s_ready_len = s_cur_frame_len;
                s_frame_ready = true;
            }
            s_receiving_frame = false;
        }
    }
}

// Callback when data is received over ESP-NOW from Air S3
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void onEspNowDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
    if (data == nullptr || len <= 0) return;

    if (recv_info != nullptr && recv_info->src_addr != nullptr) {
        memcpy(s_active_air_s3_mac, recv_info->src_addr, 6);
    }

    if (len >= static_cast<int>(sizeof(VideoPktHeader)) && data[0] == 'V' && data[1] == 'I') {
        processVideoPacket(data, len);
    } else {
        // Output raw MAVLink telemetry bytes directly to USB Serial (Mission Planner)
        Serial.write(data, static_cast<size_t>(len));
    }
}
#else
void onEspNowDataRecv(const uint8_t *mac, const uint8_t *data, int len) {
    if (data == nullptr || len <= 0) return;
    if (mac != nullptr) {
        memcpy(s_active_air_s3_mac, mac, 6);
    }

    if (len >= static_cast<int>(sizeof(VideoPktHeader)) && data[0] == 'V' && data[1] == 'I') {
        processVideoPacket(data, len);
    } else {
        Serial.write(data, static_cast<size_t>(len));
    }
}
#endif

static bool sendEspNowPacket(const uint8_t *buf, size_t len) {
    if (len == 0 || buf == nullptr) return false;
    esp_err_t err = esp_now_send(s_active_air_s3_mac, buf, len);
    if (err == ESP_ERR_ESPNOW_NO_MEM) {
        const uint32_t t0 = millis();
        while (err == ESP_ERR_ESPNOW_NO_MEM && (millis() - t0) < 50) {
            delayMicroseconds(500);
            err = esp_now_send(s_active_air_s3_mac, buf, len);
        }
    }
    return (err == ESP_OK);
}

void setup() {
    // 1. Solid LED ON at power-up (user requirement)
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LED_ACTIVE_LEVEL);
    pinMode(21, OUTPUT);
    digitalWrite(21, LOW); // Active low on S3
    pinMode(10, OUTPUT);
    digitalWrite(10, HIGH); // Pull-up / active high on C3

    // 2. Mission Planner USB Virtual COM port initialization with expanded buffers
    Serial.setRxBufferSize(4096);
    Serial.setTxBufferSize(16384);
    Serial.begin(115200);

    // 3. Wi-Fi & ESP-NOW initialization in Station mode
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);

    // Set fixed Wi-Fi channel (Channel 6)
    esp_wifi_set_channel(FIXED_ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

    // 4. Boost Wi-Fi RF output power for external high-gain base antenna (20 dBm / 100mW)
    esp_wifi_set_max_tx_power(80);

    // 5. Initialize ESP-NOW
    if (esp_now_init() != ESP_OK) {
        delay(100);
        esp_now_init();
    }

    esp_now_register_recv_cb(onEspNowDataRecv);

    // Register bound Air S3 peers (both S3 Unit #1 and S3 Unit #2)
    esp_now_peer_info_t peer1{};
    memcpy(peer1.peer_addr, AIR_S3_MAC_1, 6);
    peer1.channel = 0;
    peer1.ifidx = WIFI_IF_STA;
    peer1.encrypt = false;
    esp_now_add_peer(&peer1);

    esp_now_peer_info_t peer2{};
    memcpy(peer2.peer_addr, AIR_S3_MAC_2, 6);
    peer2.channel = 0;
    peer2.ifidx = WIFI_IF_STA;
    peer2.encrypt = false;
    esp_now_add_peer(&peer2);

    // Also register broadcast peer for fallback
    esp_now_peer_info_t bcast_peer{};
    memcpy(bcast_peer.peer_addr, BROADCAST_MAC, 6);
    bcast_peer.channel = 0;
    bcast_peer.ifidx = WIFI_IF_STA;
    bcast_peer.encrypt = false;
    esp_now_add_peer(&bcast_peer);

    // Ensure LED remains solidly ON
    digitalWrite(LED_PIN, LED_ACTIVE_LEVEL);
    digitalWrite(21, LOW);
    digitalWrite(10, HIGH);
}

void loop() {
    // Keep LED solidly ON at all times
    digitalWrite(LED_PIN, LED_ACTIVE_LEVEL);
    digitalWrite(21, LOW);
    digitalWrite(10, HIGH);

    // Output complete validated video frames outside Wi-Fi interrupt callback
    if (s_frame_ready) {
        const uint32_t total_len = static_cast<uint32_t>(s_ready_len);
        Serial.write(VIDEO_FRAME_MAGIC, 4);
        Serial.write(reinterpret_cast<const uint8_t *>(&total_len), 4);
        Serial.write(s_ready_buf, s_ready_len);
        s_frame_ready = false;
    }

    // Read incoming MAVLink bytes from Mission Planner USB Serial
    while (Serial.available() > 0) {
        const int c = Serial.read();
        if (c < 0) break;
        s_serial_tx_buf[s_serial_tx_len++] = static_cast<uint8_t>(c);
        s_last_serial_rx_ms = millis();

        // Flush immediately if buffer reaches chunk limit
        if (s_serial_tx_len >= ESPNOW_CHUNK_SIZE) {
            sendEspNowPacket(s_serial_tx_buf, s_serial_tx_len);
            s_serial_tx_len = 0;
            delay(1); // 1ms pacing
        }
    }

    // Flush any pending bytes if idle for more than 3ms (MAVLink frame boundary)
    if (s_serial_tx_len > 0 && (millis() - s_last_serial_rx_ms) >= 3) {
        sendEspNowPacket(s_serial_tx_buf, s_serial_tx_len);
        s_serial_tx_len = 0;
    }

    delay(1);
}
