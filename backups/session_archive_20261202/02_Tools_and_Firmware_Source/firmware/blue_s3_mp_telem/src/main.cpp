/**
 * SparkNavi Blue2 (TELEM1) <-> Seeed XIAO ESP32-S3 <-> Mission Planner Telemetry Radio
 *
 * Pure Bi-Directional Wireless MAVLink 1/2 Bridge (No Camera / Zero Vision Overhead)
 *
 * Hardware Pinout (Seeed XIAO ESP32-S3 <-> SparkNavi Blue2 TELEM1 6-pin JST-GH):
 *   - XIAO 5V            <-- BLUE TELEM1 Pin 1 (+5V)  [or power via USB during bench test]
 *   - XIAO D7 (GPIO44 RX) <-- BLUE TELEM1 Pin 2 (TX)
 *   - XIAO D6 (GPIO43 TX) --> BLUE TELEM1 Pin 3 (RX)
 *   - BLUE TELEM1 Pin 4/5 (CTS/RTS): Leave unconnected (3-wire UART; set BRD_SER1_RTSCTS=0 if needed)
 *   - XIAO GND           <-> BLUE TELEM1 Pin 6 (GND)
 *
 * Wireless Endpoints for Mission Planner:
 *   - SoftAP Always-On: SSID "BLUE-S3-TELEM" (Password: "blues38888"), IP 192.168.4.1
 *   - Station Mode: Connects to configured 2.4GHz router (default SSID "L1002", password in NVS)
 *   - mDNS Hostname: blue-s3.local
 *   - TCP Server: Port 5760 (Mission Planner default) & Port 14550 (TCP_NODELAY enabled)
 *   - UDP Socket: Port 14550 (Auto-broadcast discovery + zero-config unicast lock to Mission Planner)
 *   - Web Dashboard & Config: http://192.168.4.1/ or http://blue-s3.local/
 *   - USB Serial CLI (COM port @ 115200): WIFI <ssid> <pass> | BAUD <57600|115200|921600|AUTO> | SWAP | STATUS
 */

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <WiFiServer.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <esp_wifi.h>

#include "mavlink_types.h"
#include "ardupilotmega/mavlink.h"

namespace {

constexpr int LED_PIN = 21; // XIAO ESP32-S3 user LED (Active LOW)
constexpr int DEFAULT_TX_GPIO = 43; // XIAO D6 -> BLUE TELEM1 RX
constexpr int DEFAULT_RX_GPIO = 44; // XIAO D7 <- BLUE TELEM1 TX

constexpr const char *AP_SSID_DEFAULT = "BLUE-S3-TELEM";
constexpr const char *AP_PASS_DEFAULT = "blues38888";
constexpr const char *STA_SSID_DEFAULT = "L1002";
constexpr const char *MDNS_HOSTNAME = "blue-s3";

constexpr uint16_t MP_TCP_PORT_PRIMARY = 5760;
constexpr uint16_t MP_TCP_PORT_ALT = 14550;
constexpr uint16_t MP_UDP_PORT = 14550;

constexpr size_t MAX_TCP_CLIENTS = 4;
constexpr size_t MAX_UDP_PEERS = 4;
constexpr uint32_t UDP_PEER_TIMEOUT_MS = 30000;
constexpr uint32_t SCAN_DWELL_MS = 2500;
constexpr uint32_t FC_LINK_TIMEOUT_MS = 3000;
constexpr uint32_t STA_RETRY_INTERVAL_MS = 12000;

struct UartProfile {
    int tx_pin;
    int rx_pin;
    uint32_t baud;
    const char *label;
};

static const UartProfile kScanProfiles[] = {
    {43, 44, 57600,  "D6(GPIO43 TX)->FC_RX, D7(GPIO44 RX)<-FC_TX @ 57600 [TELEM1 Default]"},
    {43, 44, 115200, "D6(GPIO43 TX)->FC_RX, D7(GPIO44 RX)<-FC_TX @ 115200"},
    {44, 43, 57600,  "D7(GPIO44 TX)->FC_RX, D6(GPIO43 RX)<-FC_TX @ 57600 [Swapped TX/RX]"},
    {44, 43, 115200, "D7(GPIO44 TX)->FC_RX, D6(GPIO43 RX)<-FC_TX @ 115200 [Swapped TX/RX]"},
    {43, 44, 921600, "D6(GPIO43 TX)->FC_RX, D7(GPIO44 RX)<-FC_TX @ 921600"},
    {44, 43, 921600, "D7(GPIO44 TX)->FC_RX, D6(GPIO43 RX)<-FC_TX @ 921600 [Swapped TX/RX]"},
};
constexpr size_t NUM_SCAN_PROFILES = sizeof(kScanProfiles) / sizeof(kScanProfiles[0]);

struct UdpPeer {
    bool active = false;
    IPAddress ip;
    uint16_t port = MP_UDP_PORT;
    uint32_t last_seen_ms = 0;
};

struct FcLinkStats {
    bool locked = false;
    bool connected = false;
    uint32_t last_mav_ms = 0;
    uint32_t rx_bytes_total = 0;
    uint32_t tx_bytes_total = 0;
    uint32_t rx_pkts_total = 0;
    uint32_t tx_pkts_total = 0;
    uint32_t rx_pkts_window = 0;
    uint32_t tx_pkts_window = 0;
    uint32_t rx_bytes_window = 0;
    uint32_t rx_pkt_rate = 0;
    uint32_t tx_pkt_rate = 0;
    uint32_t rx_byte_rate = 0;
    uint8_t sysid = 0;
    uint8_t compid = 0;
    uint8_t mav_type = 0;
    uint8_t base_mode = 0;
    uint32_t custom_mode = 0;
    bool armed = false;
    float voltage_v = 0.0f;
    int8_t battery_pct = -1;
    char mode_name[16] = "--";
    char last_statustext[52] = "";
};

HardwareSerial SerialFC(1);
Preferences prefs;
WiFiServer tcpServer5760(MP_TCP_PORT_PRIMARY);
WiFiServer tcpServer14550(MP_TCP_PORT_ALT);
WiFiClient tcpClients[MAX_TCP_CLIENTS];
WiFiUDP udp;
WebServer webServer(80);

FcLinkStats g_fc;
UdpPeer g_udp_peers[MAX_UDP_PEERS];

String g_sta_ssid = STA_SSID_DEFAULT;
String g_sta_pass = "";
uint32_t g_cfg_baud = 0; // 0 = AUTO scan
bool g_cfg_swap_pins = false;

size_t g_scan_idx = 0;
int g_active_tx_pin = DEFAULT_TX_GPIO;
int g_active_rx_pin = DEFAULT_RX_GPIO;
uint32_t g_active_baud = 57600;
uint32_t g_last_scan_ms = 0;
uint32_t g_last_sta_attempt_ms = 0;
uint32_t g_last_rate_calc_ms = 0;
uint32_t g_last_usb_log_ms = 0;
uint32_t g_led_pulse_until_ms = 0;
bool g_mdns_started = false;
bool g_ping_probe_active = false;
bool g_ap_active = false;
uint32_t g_sta_connect_start_ms = 0;

uint8_t g_fc_to_net_buf[1024];
size_t g_fc_to_net_len = 0;
uint32_t g_fc_to_net_first_byte_ms = 0;

mavlink_message_t g_rx_mav_msg;
mavlink_status_t g_rx_mav_status;
mavlink_message_t g_tx_mav_msg;
mavlink_status_t g_tx_mav_status;

void usbLogPrintf(const char *fmt, ...) {
    // Non-blocking guard: never block Core 1 if USB cable is unplugged in flight ([DEC-006])
    if (!Serial || Serial.availableForWrite() < 128) {
        return;
    }
    char buf[256];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    Serial.print(buf);
}

void decodeCopterMode(uint32_t mode, char *out, size_t out_len) {
    switch (mode) {
        case 0:  strncpy(out, "STABILIZE", out_len); break;
        case 1:  strncpy(out, "ACRO", out_len); break;
        case 2:  strncpy(out, "ALT_HOLD", out_len); break;
        case 3:  strncpy(out, "AUTO", out_len); break;
        case 4:  strncpy(out, "GUIDED", out_len); break;
        case 5:  strncpy(out, "LOITER", out_len); break;
        case 6:  strncpy(out, "RTL", out_len); break;
        case 7:  strncpy(out, "CIRCLE", out_len); break;
        case 9:  strncpy(out, "LAND", out_len); break;
        case 11: strncpy(out, "DRIFT", out_len); break;
        case 13: strncpy(out, "SPORT", out_len); break;
        case 15: strncpy(out, "AUTOTUNE", out_len); break;
        case 16: strncpy(out, "POSHOLD", out_len); break;
        case 17: strncpy(out, "BRAKE", out_len); break;
        case 21: strncpy(out, "SMART_RTL", out_len); break;
        case 22: strncpy(out, "FLOWHOLD", out_len); break;
        default: snprintf(out, out_len, "MODE_%u", static_cast<unsigned>(mode)); break;
    }
    out[out_len - 1] = '\0';
}

void applyUartSettings(int tx_pin, int rx_pin, uint32_t baud, const char *reason) {
    SerialFC.end();
    delay(15);
    SerialFC.setRxBufferSize(16384);
    SerialFC.setTxBufferSize(8192);
    SerialFC.begin(baud, SERIAL_8N1, rx_pin, tx_pin);
    g_active_tx_pin = tx_pin;
    g_active_rx_pin = rx_pin;
    g_active_baud = baud;
    memset(&g_rx_mav_status, 0, sizeof(g_rx_mav_status));
    usbLogPrintf("[BLUE-S3] UART1 -> TX=GPIO%d RX=GPIO%d @ %u (%s)\r\n",
                 tx_pin, rx_pin, static_cast<unsigned>(baud), reason);
}

void startConfiguredUart() {
    if (g_cfg_baud > 0) {
        const int tx = g_cfg_swap_pins ? DEFAULT_RX_GPIO : DEFAULT_TX_GPIO;
        const int rx = g_cfg_swap_pins ? DEFAULT_TX_GPIO : DEFAULT_RX_GPIO;
        g_fc.locked = true;
        applyUartSettings(tx, rx, g_cfg_baud, "Fixed NVS Config");
    } else {
        g_fc.locked = false;
        g_scan_idx = 0;
        g_last_scan_ms = millis();
        const int saved_tx = prefs.getInt("l_tx", kScanProfiles[0].tx_pin);
        const int saved_rx = prefs.getInt("l_rx", kScanProfiles[0].rx_pin);
        const uint32_t saved_baud = prefs.getUInt("l_baud", kScanProfiles[0].baud);
        applyUartSettings(saved_tx, saved_rx, saved_baud, "Last-Good / Default Candidate");
    }
}

void enableFallbackAp() {
    if (g_ap_active) return;
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID_DEFAULT, AP_PASS_DEFAULT, 6, 0, 4);
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);
    WiFi.setTxPower(WIFI_POWER_15dBm);
    g_ap_active = true;
    usbLogPrintf("[BLUE-S3] Outdoor/Fallback SoftAP active: SSID='%s' PASS='%s' IP=%s\r\n",
                 AP_SSID_DEFAULT, AP_PASS_DEFAULT, WiFi.softAPIP().toString().c_str());
}

void connectStaIfConfigured() {
    const uint32_t now = millis();
    g_last_sta_attempt_ms = now;
    if (g_sta_ssid.length() > 0 && g_sta_pass.length() > 0) {
        g_ap_active = false;
        g_sta_connect_start_ms = now;
        // Pure WIFI_STA eliminates SoftAP home-channel lock so 2.4GHz multi-BSSID routers (like L1002) associate cleanly
        WiFi.softAPdisconnect(true);
        WiFi.mode(WIFI_STA);
        WiFi.setSleep(false);
        esp_wifi_set_ps(WIFI_PS_NONE);
        WiFi.setTxPower(WIFI_POWER_11dBm);
        WiFi.setAutoReconnect(true);
        WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
        WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
        WiFi.setMinSecurity(WIFI_AUTH_WPA_PSK);
        WiFi.begin(g_sta_ssid.c_str(), g_sta_pass.c_str());
        usbLogPrintf("[BLUE-S3] Connecting pure WIFI_STA to '%s' (20s fallback to SoftAP '%s' if unavailable)...\r\n",
                     g_sta_ssid.c_str(), AP_SSID_DEFAULT);
    } else {
        enableFallbackAp();
    }
}

void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
    switch (event) {
        case ARDUINO_EVENT_WIFI_AP_START:
            WiFi.setSleep(false);
            esp_wifi_set_ps(WIFI_PS_NONE);
            break;
        case ARDUINO_EVENT_WIFI_STA_CONNECTED:
            usbLogPrintf("[BLUE-S3] STA Associated with '%s' on ch=%u, waiting DHCP...\r\n",
                         g_sta_ssid.c_str(), static_cast<unsigned>(info.wifi_sta_connected.channel));
            break;
        case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
            usbLogPrintf("[BLUE-S3] STA Disconnected from '%s' (reason=%u)\r\n",
                         g_sta_ssid.c_str(), static_cast<unsigned>(info.wifi_sta_disconnected.reason));
            break;
        case ARDUINO_EVENT_WIFI_STA_GOT_IP:
            WiFi.setSleep(false);
            esp_wifi_set_ps(WIFI_PS_NONE);
            if (!g_mdns_started) {
                if (MDNS.begin(MDNS_HOSTNAME)) {
                    MDNS.addService("mavlink", "tcp", MP_TCP_PORT_PRIMARY);
                    MDNS.addService("http", "tcp", 80);
                    g_mdns_started = true;
                }
            }
            usbLogPrintf("[BLUE-S3] STA Connected! SSID='%s' IP=%s (mDNS: %s.local) -> Mission Planner TCP %s:5760 or UDP 14550\r\n",
                         g_sta_ssid.c_str(),
                         WiFi.localIP().toString().c_str(),
                         MDNS_HOSTNAME,
                         WiFi.localIP().toString().c_str());
            break;
        default:
            break;
    }
}

size_t countActiveTcpClients() {
    size_t n = 0;
    for (size_t i = 0; i < MAX_TCP_CLIENTS; ++i) {
        if (tcpClients[i] && tcpClients[i].connected()) {
            ++n;
        }
    }
    return n;
}

size_t countActiveUdpPeers(uint32_t now_ms) {
    size_t n = 0;
    for (size_t i = 0; i < MAX_UDP_PEERS; ++i) {
        if (g_udp_peers[i].active) {
            if (now_ms - g_udp_peers[i].last_seen_ms <= UDP_PEER_TIMEOUT_MS) {
                ++n;
            } else {
                g_udp_peers[i].active = false;
            }
        }
    }
    return n;
}

void registerUdpPeer(const IPAddress &ip, uint16_t port, uint32_t now_ms) {
    if (port == 0) return;
    int free_slot = -1;
    int oldest_slot = 0;
    uint32_t oldest_age = 0;

    for (size_t i = 0; i < MAX_UDP_PEERS; ++i) {
        if (g_udp_peers[i].active && g_udp_peers[i].ip == ip && g_udp_peers[i].port == port) {
            g_udp_peers[i].last_seen_ms = now_ms;
            return;
        }
        if (!g_udp_peers[i].active && free_slot < 0) {
            free_slot = static_cast<int>(i);
        }
        uint32_t age = now_ms - g_udp_peers[i].last_seen_ms;
        if (age >= oldest_age) {
            oldest_age = age;
            oldest_slot = static_cast<int>(i);
        }
    }
    const int idx = (free_slot >= 0) ? free_slot : oldest_slot;
    g_udp_peers[idx].active = true;
    g_udp_peers[idx].ip = ip;
    g_udp_peers[idx].port = port;
    g_udp_peers[idx].last_seen_ms = now_ms;
    usbLogPrintf("[BLUE-S3] Learned Mission Planner UDP peer: %s:%u\r\n",
                 ip.toString().c_str(), static_cast<unsigned>(port));
}

void acceptNewTcpClients(WiFiServer &server) {
    if (!server.hasClient()) {
        return;
    }
    WiFiClient incoming = server.available();
    if (!incoming) {
        return;
    }
    incoming.setNoDelay(true);

    for (size_t i = 0; i < MAX_TCP_CLIENTS; ++i) {
        if (!tcpClients[i] || !tcpClients[i].connected()) {
            if (tcpClients[i]) {
                tcpClients[i].stop();
            }
            tcpClients[i] = incoming;
            usbLogPrintf("[BLUE-S3] Mission Planner TCP client #%u connected from %s\r\n",
                         static_cast<unsigned>(i),
                         tcpClients[i].remoteIP().toString().c_str());
            return;
        }
    }
    // All slots full: replace disconnected or reject cleanly
    incoming.stop();
}

void forwardToNetwork(const uint8_t *data, size_t len, uint32_t now_ms) {
    if (len == 0) return;

    // 1. Forward to all connected TCP clients (Mission Planner TCP 5760 / 14550)
    for (size_t i = 0; i < MAX_TCP_CLIENTS; ++i) {
        if (tcpClients[i] && tcpClients[i].connected()) {
            // Non-blocking safety: drop dead/stalled socket if TX buffer cannot accept frame
            if (tcpClients[i].availableForWrite() >= static_cast<int>(len)) {
                tcpClients[i].write(data, len);
            }
        }
    }

    // 2. Forward to learned unicast UDP Mission Planner peers
    // NOTE: Never call WiFi.softAPIP() when !g_ap_active because Arduino-ESP32 softAPIP() secretly calls enableAP(true)!
    bool has_ap_peer = false;
    bool has_sta_peer = false;
    const IPAddress ap_ip = g_ap_active ? WiFi.softAPIP() : IPAddress(0, 0, 0, 0);
    const IPAddress sta_ip = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP() : IPAddress(0, 0, 0, 0);
    const IPAddress sta_mask = (WiFi.status() == WL_CONNECTED) ? WiFi.subnetMask() : IPAddress(255, 255, 255, 0);

    for (size_t i = 0; i < MAX_UDP_PEERS; ++i) {
        if (!g_udp_peers[i].active) continue;
        if (now_ms - g_udp_peers[i].last_seen_ms > UDP_PEER_TIMEOUT_MS) {
            g_udp_peers[i].active = false;
            continue;
        }
        const IPAddress &pip = g_udp_peers[i].ip;
        if (g_ap_active && pip[0] == ap_ip[0] && pip[1] == ap_ip[1] && pip[2] == ap_ip[2]) {
            has_ap_peer = true;
        } else {
            has_sta_peer = true;
        }
        udp.beginPacket(pip, g_udp_peers[i].port);
        udp.write(data, len);
        udp.endPacket();
    }

    // 3. Auto-discovery broadcast on SoftAP (192.168.4.255:14550) when SoftAP is active
    if (g_ap_active && !has_ap_peer && WiFi.softAPgetStationNum() > 0) {
        IPAddress ap_bcast(ap_ip[0], ap_ip[1], ap_ip[2], 255);
        udp.beginPacket(ap_bcast, MP_UDP_PORT);
        udp.write(data, len);
        udp.endPacket();
    }

    // 4. Auto-discovery broadcast on STA LAN (e.g. L1002 192.168.0.255:14550) until Mission Planner replies
    if (!has_sta_peer && WiFi.status() == WL_CONNECTED && sta_ip[0] != 0) {
        IPAddress sta_bcast(
            sta_ip[0] | (~sta_mask[0] & 0xFF),
            sta_ip[1] | (~sta_mask[1] & 0xFF),
            sta_ip[2] | (~sta_mask[2] & 0xFF),
            sta_ip[3] | (~sta_mask[3] & 0xFF)
        );
        udp.beginPacket(sta_bcast, MP_UDP_PORT);
        udp.write(data, len);
        udp.endPacket();
    }
}

void writeToFlightController(const uint8_t *data, size_t len) {
    if (len == 0) return;
    // Only transmit to FC UART once locked (or fixed baud configured) so we never inject wrong-baud noise
    if (!g_fc.locked) {
        return;
    }
    size_t written = SerialFC.write(data, len);
    g_fc.tx_bytes_total += static_cast<uint32_t>(written);
    for (size_t i = 0; i < written; ++i) {
        if (mavlink_parse_char(MAVLINK_COMM_1, data[i], &g_tx_mav_msg, &g_tx_mav_status)) {
            g_fc.tx_pkts_total++;
            g_fc.tx_pkts_window++;
        }
    }
}

void inspectFcMavlinkMessage(const mavlink_message_t &msg, uint32_t now_ms) {
    if (!g_fc.locked) {
        g_fc.locked = true;
        if (prefs.getInt("l_tx", -1) != g_active_tx_pin ||
            prefs.getInt("l_rx", -1) != g_active_rx_pin ||
            prefs.getUInt("l_baud", 0) != g_active_baud) {
            prefs.putInt("l_tx", g_active_tx_pin);
            prefs.putInt("l_rx", g_active_rx_pin);
            prefs.putUInt("l_baud", g_active_baud);
        }
        usbLogPrintf("[BLUE-S3] >>> LOCKED onto BLUE Flight Controller MAVLink! TX=GPIO%d RX=GPIO%d @ %u (SYS=%u COMP=%u) <<<\r\n",
                     g_active_tx_pin, g_active_rx_pin, static_cast<unsigned>(g_active_baud),
                     msg.sysid, msg.compid);
    }

    g_fc.connected = true;
    g_fc.last_mav_ms = now_ms;
    g_fc.rx_pkts_total++;
    g_fc.rx_pkts_window++;
    g_led_pulse_until_ms = now_ms + 35;

    // Track primary autopilot state (ignore non-autopilot components for mode/armed display)
    if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT && msg.compid == MAV_COMP_ID_AUTOPILOT1) {
        mavlink_heartbeat_t hb;
        mavlink_msg_heartbeat_decode(&msg, &hb);
        g_fc.sysid = msg.sysid;
        g_fc.compid = msg.compid;
        g_fc.mav_type = hb.type;
        g_fc.base_mode = hb.base_mode;
        g_fc.custom_mode = hb.custom_mode;
        g_fc.armed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
        decodeCopterMode(hb.custom_mode, g_fc.mode_name, sizeof(g_fc.mode_name));
    } else if (msg.msgid == MAVLINK_MSG_ID_SYS_STATUS) {
        mavlink_sys_status_t sys;
        mavlink_msg_sys_status_decode(&msg, &sys);
        if (sys.voltage_battery != UINT16_MAX) {
            g_fc.voltage_v = static_cast<float>(sys.voltage_battery) * 0.001f;
        }
        g_fc.battery_pct = sys.battery_remaining;
    } else if (msg.msgid == MAVLINK_MSG_ID_STATUSTEXT) {
        mavlink_statustext_t st;
        mavlink_msg_statustext_decode(&msg, &st);
        memcpy(g_fc.last_statustext, st.text, 50);
        g_fc.last_statustext[50] = '\0';
        usbLogPrintf("[BLUE-S3] FC STATUSTEXT: %s\r\n", g_fc.last_statustext);
    } else if (msg.msgid == MAVLINK_MSG_ID_PARAM_VALUE && g_ping_probe_active) {
        g_ping_probe_active = false;
        mavlink_param_value_t pv;
        mavlink_msg_param_value_decode(&msg, &pv);
        char pid[17];
        memcpy(pid, pv.param_id, 16);
        pid[16] = '\0';
        usbLogPrintf("[BLUE-S3] >>> BI-DIRECTIONAL UART VERIFIED! FC replied PARAM_VALUE: %s = %.2f (%u params total) <<<\r\n",
                     pid, pv.param_value, pv.param_count);
    }
}

void setupWebRoutes() {
    webServer.on("/status", HTTP_GET, []() {
        const uint32_t now_ms = millis();
        const String sta_ip = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : String("0.0.0.0");
        const String ap_ip_str = g_ap_active ? WiFi.softAPIP().toString() : String("OFF");
        char json[768];
        snprintf(
            json, sizeof(json),
            "{\"fc_locked\":%s,\"fc_connected\":%s,\"tx_gpio\":%d,\"rx_gpio\":%d,\"baud\":%u,"
            "\"sysid\":%u,\"compid\":%u,\"mode\":\"%s\",\"armed\":%s,\"voltage_v\":%.2f,\"battery_pct\":%d,"
            "\"rx_pkt_s\":%u,\"tx_pkt_s\":%u,\"rx_B_s\":%u,\"rx_pkts\":%u,\"tx_pkts\":%u,"
            "\"ap_ssid\":\"%s\",\"ap_ip\":\"%s\",\"sta_ssid\":\"%s\",\"sta_connected\":%s,\"sta_ip\":\"%s\","
            "\"tcp_clients\":%u,\"udp_peers\":%u}",
            g_fc.locked ? "true" : "false",
            g_fc.connected ? "true" : "false",
            g_active_tx_pin, g_active_rx_pin, static_cast<unsigned>(g_active_baud),
            g_fc.sysid, g_fc.compid, g_fc.mode_name, g_fc.armed ? "true" : "false",
            g_fc.voltage_v, static_cast<int>(g_fc.battery_pct),
            static_cast<unsigned>(g_fc.rx_pkt_rate), static_cast<unsigned>(g_fc.tx_pkt_rate),
            static_cast<unsigned>(g_fc.rx_byte_rate),
            static_cast<unsigned>(g_fc.rx_pkts_total), static_cast<unsigned>(g_fc.tx_pkts_total),
            AP_SSID_DEFAULT, ap_ip_str.c_str(),
            g_sta_ssid.c_str(), (WiFi.status() == WL_CONNECTED) ? "true" : "false", sta_ip.c_str(),
            static_cast<unsigned>(countActiveTcpClients()),
            static_cast<unsigned>(countActiveUdpPeers(now_ms))
        );
        webServer.send(200, "application/json", json);
    });

    webServer.on("/config", HTTP_POST, []() {
        if (webServer.hasArg("ssid")) {
            g_sta_ssid = webServer.arg("ssid");
            g_sta_ssid.trim();
            prefs.putString("sta_ssid", g_sta_ssid);
        }
        if (webServer.hasArg("pass")) {
            String p = webServer.arg("pass");
            if (p.length() > 0 || webServer.hasArg("clear_pass")) {
                g_sta_pass = p;
                prefs.putString("sta_pass", g_sta_pass);
            }
        }
        if (webServer.hasArg("baud")) {
            uint32_t b = static_cast<uint32_t>(webServer.arg("baud").toInt());
            if (b == 0 || b == 57600 || b == 115200 || b == 921600) {
                g_cfg_baud = b;
                prefs.putUInt("baud", g_cfg_baud);
                startConfiguredUart();
            }
        }
        webServer.sendHeader("Location", "/");
        webServer.send(303, "text/plain", "Saved. Reconnecting...");
        delay(100);
        WiFi.disconnect(false);
        connectStaIfConfigured();
    });

    webServer.on("/", HTTP_GET, []() {
        const String sta_ip = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : String("未連線");
        const String ap_ip_str = g_ap_active ? WiFi.softAPIP().toString() : String("OFF (STA 模式)");
        const String target_ip = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : ap_ip_str;
        String html;
        html.reserve(2600);
        html += "<!doctype html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>";
        html += "<title>BLUE2 <-> XIAO S3 數傳控制台</title>";
        html += "<style>body{font-family:system-ui,sans-serif;background:#0f172a;color:#e2e8f0;max-width:680px;margin:24px auto;padding:0 16px}"
                ".card{background:#1e293b;border-radius:12px;padding:16px 20px;margin-bottom:16px;border:1px solid #334155}"
                "h1{font-size:1.3rem;margin:0 0 12px;color:#38bdf8}h2{font-size:1rem;margin:0 0 10px;color:#94a3b8}"
                ".ok{color:#4ade80;font-weight:700}.warn{color:#fbbf24;font-weight:700}"
                "code{background:#0f172a;padding:3px 7px;border-radius:6px;color:#7dd3fc}"
                "input,select,button{padding:8px 10px;border-radius:8px;border:1px solid #475569;background:#0f172a;color:#f8fafc;margin:4px 0;width:100%;box-sizing:border-box}"
                "button{background:#0284c7;border:none;font-weight:700;cursor:pointer;margin-top:8px}</style></head><body>";
        html += "<h1>SparkNavi Blue2 ↔ XIAO ESP32-S3 無線數傳</h1>";
        html += "<div class='card'><h2>飛控 TELEM1 狀態</h2><p>狀態：<span id='fcs' class='";
        html += g_fc.connected ? "ok'>已連線 LOCKED" : "warn'>掃描等待中...";
        html += "</span></p><p>腳位與鮑率：<code>TX=GPIO" + String(g_active_tx_pin) + " / RX=GPIO" + String(g_active_rx_pin) + " @ " + String(g_active_baud) + "</code></p>";
        html += "<p>模式 / 電壓：<code id='fcm'>" + String(g_fc.mode_name) + (g_fc.armed ? " (ARMED)" : " (DISARMED)") + " | " + String(g_fc.voltage_v, 2) + "V</code></p>";
        html += "<p>MAVLink 速率：<code id='fcr'>RX " + String(g_fc.rx_pkt_rate) + " pkt/s | TX " + String(g_fc.tx_pkt_rate) + " pkt/s</code></p></div>";

        html += "<div class='card'><h2>Mission Planner 連線方式</h2>";
        html += "<p>1. <b>TCP 連線（推薦，讀參數最快最穩）</b>：右上角選 <code>TCP</code> → Connect → 輸入 IP <code>" + target_ip + "</code>（或 <code>blue-s3.local</code>）→ Port <code>5760</code></p>";
        html += "<p>2. <b>UDP 零設定連線</b>：右上角選 <code>UDP</code> → Connect → Port <code>14550</code></p>";
        html += "<p>區網 STA (" + g_sta_ssid + ")：<code>" + sta_ip + "</code> ｜ S3 熱點 (" + String(AP_SSID_DEFAULT) + ")：<code>" + ap_ip_str + "</code></p></div>";

        html += "<div class='card'><h2>Wi-Fi 區網 (L1002) 與 TELEM1 鮑率設定</h2><form method='POST' action='/config'>";
        html += "<label>2.4GHz Wi-Fi SSID</label><input name='ssid' value='" + g_sta_ssid + "'>";
        html += "<label>Wi-Fi 密碼（儲存在 S3 NVS，不寫入程式碼）</label><input name='pass' type='password' placeholder='輸入 Wi-Fi 密碼'>";
        html += "<label>TELEM1 鮑率</label><select name='baud'>";
        html += String("<option value='0'") + (g_cfg_baud == 0 ? " selected" : "") + ">AUTO 自動偵測鎖定 (57600 / 115200 / 921600 + 防反接)</option>";
        html += String("<option value='57600'") + (g_cfg_baud == 57600 ? " selected" : "") + ">固定 57600 (BLUE TELEM1 預設)</option>";
        html += String("<option value='115200'") + (g_cfg_baud == 115200 ? " selected" : "") + ">固定 115200</option>";
        html += String("<option value='921600'") + (g_cfg_baud == 921600 ? " selected" : "") + ">固定 921600</option></select>";
        html += "<button type='submit'>儲存並套用</button></form></div>";

        html += "<script>setInterval(async()=>{try{const r=await fetch('/status');const d=await r.json();"
                "const s=document.getElementById('fcs');s.textContent=d.fc_connected?'已連線 LOCKED (SYS '+d.sysid+')':(d.fc_locked?'已鎖定等待資料':'掃描等待中...');"
                "s.className=d.fc_connected?'ok':'warn';"
                "document.getElementById('fcm').textContent=d.mode+(d.armed?' (ARMED)':' (DISARMED)')+' | '+d.voltage_v.toFixed(2)+'V';"
                "document.getElementById('fcr').textContent='RX '+d.rx_pkt_s+' pkt/s ('+d.rx_B_s+' B/s) | TX '+d.tx_pkt_s+' pkt/s | TCP:'+d.tcp_clients+' UDP:'+d.udp_peers;"
                "}catch(e){}},1000);</script></body></html>";
        webServer.send(200, "text/html; charset=utf-8", html);
    });
}

void printStatusBanner() {
    const String sta_ip = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : String("DISCONNECTED");
    const String ap_ip_str = g_ap_active ? WiFi.softAPIP().toString() : String("OFF");
    usbLogPrintf(
        "\r\n================ BLUE2 <-> XIAO S3 TELEMETRY RADIO ================\r\n"
        "  FC Link    : %s (%s) | TX=GPIO%d RX=GPIO%d @ %u\r\n"
        "  FC State   : SYS=%u COMP=%u Mode=%s %s Batt=%.2fV\r\n"
        "  Throughput : RX=%u pkt/s (%u B/s, total=%u) | TX=%u pkt/s (total=%u)\r\n"
        "  SoftAP     : SSID='%s' PASS='%s' IP=%s\r\n"
        "  STA Wi-Fi  : SSID='%s' IP=%s (mDNS: %s.local)\r\n"
        "  MP Ports   : TCP 5760, TCP 14550, UDP 14550 | Clients TCP=%u UDP=%u\r\n"
        "  Wiring     : XIAO D6(GPIO43)->BLUE TELEM1 RX(Pin3), D7(GPIO44)<-TELEM1 TX(Pin2), GND<->Pin6\r\n"
        "  Commands   : WIFI <ssid> <pass> | BAUD <AUTO|57600|115200|921600> | SWAP | STATUS\r\n"
        "===================================================================\r\n",
        g_fc.connected ? "CONNECTED" : "WAITING",
        g_fc.locked ? "LOCKED" : "AUTO-SCAN",
        g_active_tx_pin, g_active_rx_pin, static_cast<unsigned>(g_active_baud),
        g_fc.sysid, g_fc.compid, g_fc.mode_name, g_fc.armed ? "ARMED" : "DISARMED", g_fc.voltage_v,
        static_cast<unsigned>(g_fc.rx_pkt_rate), static_cast<unsigned>(g_fc.rx_byte_rate),
        static_cast<unsigned>(g_fc.rx_pkts_total),
        static_cast<unsigned>(g_fc.tx_pkt_rate), static_cast<unsigned>(g_fc.tx_pkts_total),
        AP_SSID_DEFAULT, AP_PASS_DEFAULT, ap_ip_str.c_str(),
        g_sta_ssid.c_str(), sta_ip.c_str(), MDNS_HOSTNAME,
        static_cast<unsigned>(countActiveTcpClients()),
        static_cast<unsigned>(countActiveUdpPeers(millis()))
    );
}

void pollUsbCli() {
    static char cmd_buf[128];
    static size_t cmd_len = 0;

    while (Serial.available() > 0) {
        int ch = Serial.read();
        if (ch < 0) break;
        if (ch == '\r' || ch == '\n') {
            if (cmd_len == 0) continue;
            cmd_buf[cmd_len] = '\0';
            cmd_len = 0;

            String line(cmd_buf);
            line.trim();
            if (line.equalsIgnoreCase("STATUS") || line.equalsIgnoreCase("HELP")) {
                printStatusBanner();
            } else if (line.startsWith("WIFI ") || line.startsWith("wifi ")) {
                String rest = line.substring(5);
                rest.trim();
                int sp = rest.indexOf(' ');
                if (sp > 0) {
                    g_sta_ssid = rest.substring(0, sp);
                    g_sta_pass = rest.substring(sp + 1);
                    g_sta_ssid.trim();
                    g_sta_pass.trim();
                    prefs.putString("sta_ssid", g_sta_ssid);
                    prefs.putString("sta_pass", g_sta_pass);
                    usbLogPrintf("[BLUE-S3] Saved Wi-Fi SSID='%s' to NVS. Connecting...\r\n", g_sta_ssid.c_str());
                    WiFi.disconnect(false);
                    connectStaIfConfigured();
                } else {
                    usbLogPrintf("[BLUE-S3] Usage: WIFI <ssid> <password>\r\n");
                }
            } else if (line.startsWith("WIFI_OPEN ") || line.startsWith("wifi_open ")) {
                g_sta_ssid = line.substring(10);
                g_sta_ssid.trim();
                g_sta_pass = "";
                prefs.putString("sta_ssid", g_sta_ssid);
                prefs.putString("sta_pass", "");
                WiFi.disconnect(false);
                WiFi.begin(g_sta_ssid.c_str());
            } else if (line.startsWith("BAUD ") || line.startsWith("baud ")) {
                String arg = line.substring(5);
                arg.trim();
                if (arg.equalsIgnoreCase("AUTO")) {
                    g_cfg_baud = 0;
                    prefs.putUInt("baud", 0);
                    startConfiguredUart();
                } else {
                    uint32_t b = static_cast<uint32_t>(arg.toInt());
                    if (b == 57600 || b == 115200 || b == 921600) {
                        g_cfg_baud = b;
                        prefs.putUInt("baud", b);
                        startConfiguredUart();
                    } else {
                        usbLogPrintf("[BLUE-S3] Supported BAUD: AUTO, 57600, 115200, 921600\r\n");
                    }
                }
            } else if (line.equalsIgnoreCase("SWAP")) {
                g_cfg_swap_pins = !g_cfg_swap_pins;
                prefs.putBool("swap", g_cfg_swap_pins);
                if (g_cfg_baud == 0) {
                    g_cfg_baud = g_active_baud;
                }
                startConfiguredUart();
            } else if (line.equalsIgnoreCase("PINGFC")) {
                g_ping_probe_active = true;
                mavlink_message_t m;
                uint8_t buf[MAVLINK_MAX_PACKET_LEN];
                const uint8_t target_sys = g_fc.sysid ? g_fc.sysid : 1;
                mavlink_msg_param_request_read_pack(
                    255, MAV_COMP_ID_MISSIONPLANNER, &m,
                    target_sys, MAV_COMP_ID_AUTOPILOT1, "SERIAL1_BAUD", -1
                );
                uint16_t n = mavlink_msg_to_send_buffer(buf, &m);
                writeToFlightController(buf, n);
                mavlink_msg_command_long_pack(
                    255, MAV_COMP_ID_MISSIONPLANNER, &m,
                    target_sys, MAV_COMP_ID_AUTOPILOT1,
                    42428, 0, 0, 0, 0, 0, 0, 0, 0
                );
                n = mavlink_msg_to_send_buffer(buf, &m);
                writeToFlightController(buf, n);
                usbLogPrintf("[BLUE-S3] Sent bi-directional TX probe (PARAM_REQUEST_READ + BANNER) -> BLUE FC!\r\n");
            } else if (line.equalsIgnoreCase("WIFISCAN")) {
                usbLogPrintf("[BLUE-S3] Scanning 2.4GHz Wi-Fi networks...\r\n");
                WiFi.disconnect(false);
                delay(50);
                int n = WiFi.scanNetworks(false, true);
                usbLogPrintf("[BLUE-S3] Scan found %d networks:\r\n", n);
                for (int i = 0; i < n && i < 15; ++i) {
                    usbLogPrintf("  #%d: SSID='%s' RSSI=%d dBm ch=%d auth=%d\r\n",
                                 i + 1, WiFi.SSID(i).c_str(), WiFi.RSSI(i), WiFi.channel(i), WiFi.encryptionType(i));
                    delay(5);
                }
                WiFi.scanDelete();
                connectStaIfConfigured();
            } else if (line.equalsIgnoreCase("APONLY")) {
                g_sta_pass = "";
                enableFallbackAp();
            }
        } else if (cmd_len + 1 < sizeof(cmd_buf)) {
            cmd_buf[cmd_len++] = static_cast<char>(ch);
        }
    }
}

} // namespace

void setup() {
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW); // Solid ON during boot

    // CRITICAL ([DEC-006]): 1ms timeout + 4KB ring prevents loop hang when airborne without USB host!
    Serial.setRxBufferSize(1024);
    Serial.setTxBufferSize(4096);
    Serial.setTxTimeoutMs(1);
    Serial.begin(115200);
    delay(150);

    prefs.begin("blue_telem", false);
    g_sta_ssid = prefs.getString("sta_ssid", STA_SSID_DEFAULT);
    g_sta_pass = prefs.getString("sta_pass", "");
    g_cfg_baud = prefs.getUInt("baud", 0);
    g_cfg_swap_pins = prefs.getBool("swap", false);

    // 1. Start UART1 to SparkNavi Blue2 TELEM1 (no debug logs ever touch GPIO43/44)
    startConfiguredUart();

    // 2. Start Wi-Fi with WIFI_PS_NONE (pure STA when L1002 configured; fallback to SoftAP after 20s if away)
    WiFi.onEvent(onWiFiEvent);
    connectStaIfConfigured();

    // 3. Start Mission Planner TCP (5760 + 14550) & UDP (14550) + Web UI (:80)
    tcpServer5760.begin();
    tcpServer5760.setNoDelay(true);
    tcpServer14550.begin();
    tcpServer14550.setNoDelay(true);
    udp.begin(MP_UDP_PORT);

    setupWebRoutes();
    webServer.begin();

    g_last_rate_calc_ms = millis();
    g_last_usb_log_ms = millis();
    printStatusBanner();
}

void loop() {
    const uint32_t now_ms = millis();

    // 1. Accept any incoming Mission Planner TCP connections
    acceptNewTcpClients(tcpServer5760);
    acceptNewTcpClients(tcpServer14550);

    // 2. Passive UART Auto-Scanner (only runs while unlocked in AUTO mode)
    if (!g_fc.locked && g_cfg_baud == 0 && (now_ms - g_last_scan_ms >= SCAN_DWELL_MS)) {
        g_last_scan_ms = now_ms;
        g_scan_idx = (g_scan_idx + 1) % NUM_SCAN_PROFILES;
        const UartProfile &p = kScanProfiles[g_scan_idx];
        applyUartSettings(p.tx_pin, p.rx_pin, p.baud, p.label);
    }

    // 3. Read BLUE Flight Controller TELEM1 -> Forward MAVLink frame-aligned chunks to Mission Planner
    int avail = SerialFC.available();
    while (avail > 0) {
        const int c = SerialFC.read();
        if (c < 0) break;
        --avail;

        const uint8_t byte = static_cast<uint8_t>(c);
        g_fc.rx_bytes_total++;
        g_fc.rx_bytes_window++;

        if (g_fc_to_net_len == 0) {
            g_fc_to_net_first_byte_ms = now_ms;
        }
        g_fc_to_net_buf[g_fc_to_net_len++] = byte;

        const bool frame_done = mavlink_parse_char(MAVLINK_COMM_0, byte, &g_rx_mav_msg, &g_rx_mav_status);
        if (frame_done) {
            inspectFcMavlinkMessage(g_rx_mav_msg, now_ms);
        }

        // Flush on complete MAVLink frame (if locked) or buffer threshold so UDP datagrams stay frame-aligned
        if ((g_fc.locked && frame_done && g_fc_to_net_len >= 64) ||
            g_fc_to_net_len >= 512) {
            if (g_fc.locked) {
                forwardToNetwork(g_fc_to_net_buf, g_fc_to_net_len, now_ms);
            }
            g_fc_to_net_len = 0;
        }
    }

    // Flush remaining UART bytes after >= 2ms idle (minimal latency for single HEARTBEAT / ACK)
    if (g_fc_to_net_len > 0 && (now_ms - g_fc_to_net_first_byte_ms >= 2)) {
        if (g_fc.locked) {
            forwardToNetwork(g_fc_to_net_buf, g_fc_to_net_len, now_ms);
        }
        g_fc_to_net_len = 0;
    }

    // 4. Read Mission Planner TCP clients -> Forward directly to BLUE FC TELEM1
    uint8_t net_rx_buf[512];
    for (size_t i = 0; i < MAX_TCP_CLIENTS; ++i) {
        if (!tcpClients[i]) continue;
        if (!tcpClients[i].connected()) {
            tcpClients[i].stop();
            continue;
        }
        while (tcpClients[i].available() > 0) {
            int n = tcpClients[i].read(net_rx_buf, sizeof(net_rx_buf));
            if (n > 0) {
                writeToFlightController(net_rx_buf, static_cast<size_t>(n));
            } else {
                break;
            }
        }
    }

    // 5. Read Mission Planner UDP (14550) -> Learn peer & Forward directly to BLUE FC TELEM1
    int udp_pkt_len = udp.parsePacket();
    while (udp_pkt_len > 0) {
        registerUdpPeer(udp.remoteIP(), udp.remotePort(), now_ms);
        while (udp_pkt_len > 0) {
            int n = udp.read(net_rx_buf, sizeof(net_rx_buf));
            if (n <= 0) break;
            writeToFlightController(net_rx_buf, static_cast<size_t>(n));
            udp_pkt_len -= n;
        }
        udp_pkt_len = udp.parsePacket();
    }

    // 6. FC Link Timeout tracking (keep UART locked so hot-replugging TELEM1 recovers immediately)
    if (g_fc.connected && (now_ms - g_fc.last_mav_ms > FC_LINK_TIMEOUT_MS)) {
        g_fc.connected = false;
    }

    // 7. Outdoor SoftAP fallback: if pure STA could not reach L1002 within 20s after boot/config,
    //    automatically switch to standalone SoftAP ("BLUE-S3-TELEM", 192.168.4.1)
    if (!g_ap_active && g_sta_ssid.length() > 0 && g_sta_pass.length() > 0 &&
        WiFi.status() != WL_CONNECTED && (now_ms - g_sta_connect_start_ms >= 20000)) {
        enableFallbackAp();
    }

    // 8. Web server + USB CLI
    webServer.handleClient();
    pollUsbCli();

    // 9. 1 Hz throughput calculation & USB status line
    if (now_ms - g_last_rate_calc_ms >= 1000) {
        const uint32_t dt_ms = now_ms - g_last_rate_calc_ms;
        g_fc.rx_pkt_rate = (g_fc.rx_pkts_window * 1000U) / dt_ms;
        g_fc.tx_pkt_rate = (g_fc.tx_pkts_window * 1000U) / dt_ms;
        g_fc.rx_byte_rate = (g_fc.rx_bytes_window * 1000U) / dt_ms;
        g_fc.rx_pkts_window = 0;
        g_fc.tx_pkts_window = 0;
        g_fc.rx_bytes_window = 0;
        g_last_rate_calc_ms = now_ms;
    }

    if (now_ms - g_last_usb_log_ms >= 2000) {
        g_last_usb_log_ms = now_ms;
        const String sta_ip = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : String("--");
        const String ap_ip_str = g_ap_active ? WiFi.softAPIP().toString() : String("OFF");
        usbLogPrintf("[BLUE-S3] FC:%s(%s TX=%d RX=%d @%u) | Mode=%s %s | RX=%u pkt/s(%u B/s) TX=%u pkt/s | AP=%s STA=%s | TCP=%u UDP=%u\r\n",
                     g_fc.connected ? "OK" : "WAIT",
                     g_fc.locked ? "LOCKED" : "SCAN",
                     g_active_tx_pin, g_active_rx_pin, static_cast<unsigned>(g_active_baud),
                     g_fc.mode_name, g_fc.armed ? "ARM" : "DISARM",
                     static_cast<unsigned>(g_fc.rx_pkt_rate), static_cast<unsigned>(g_fc.rx_byte_rate),
                     static_cast<unsigned>(g_fc.tx_pkt_rate),
                     ap_ip_str.c_str(), sta_ip.c_str(),
                     static_cast<unsigned>(countActiveTcpClients()),
                     static_cast<unsigned>(countActiveUdpPeers(now_ms)));
    }

    // 10. Status LED (Active LOW on GPIO 21):
    //     - Connected: Solid ON with brief OFF flicker on incoming MAVLink frames
    //     - Waiting/Scanning: 500ms slow blink
    if (g_fc.connected) {
        digitalWrite(LED_PIN, (now_ms < g_led_pulse_until_ms) ? HIGH : LOW);
    } else {
        digitalWrite(LED_PIN, ((now_ms / 500U) & 1U) ? HIGH : LOW);
    }
}
