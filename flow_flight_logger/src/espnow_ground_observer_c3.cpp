#include <Arduino.h>
#include <WiFi.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <driver/temp_sensor.h>
#include <esp_log.h>
#include <esp_now.h>
#include <esp_wifi.h>

#include "dual_swarm_protocol.h"

namespace {

constexpr uint8_t kEspOui[3] = {0x18, 0xFE, 0x34};
constexpr uint8_t kBcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
constexpr uint8_t kGroundNodeId = 9U;
constexpr size_t kMaxFollowers = 4;

struct RxItem {
    uint32_t rx_ms;
    int8_t rssi;
    uint8_t src_mac[6];
    uint8_t from_promisc;
    uint8_t len;
    uint8_t data[250];
};

struct FollowerSlot {
    bool used = false;
    uint8_t mac[6]{};
    dual_swarm::DualSwarmReplyPkt pkt{};
    int8_t rssi = 0;
    uint32_t rx_cnt = 0;
    uint32_t last_ms = 0;
    uint32_t last_seq = 0;
    bool has_seq = false;
    float roll_deg = 0.0f;
    float pitch_deg = 0.0f;
    uint32_t last_att_ms = 0;
};

static QueueHandle_t g_rxQueue = nullptr;
static bool g_espNowOk = false;
static bool g_promiscOk = false;
static char g_myMacStr[20] = "00:00:00:00:00:00";

static volatile uint32_t g_mgmtRxCnt = 0;
static volatile uint32_t g_promiscHitCnt = 0;
static volatile uint32_t g_espnowCbCnt = 0;
static volatile uint32_t g_dropCnt = 0;

static bool g_hasA = false;
static uint8_t g_macA[6]{};
static dual_swarm::DualSwarmSyncPkt g_pktA{};
static int8_t g_rssiA = 0;
static uint32_t g_rxCntA = 0;
static uint32_t g_lastAMs = 0;
static uint32_t g_lastSeqA = 0;
static bool g_hasSeqA = false;
static float g_rollA = 0.0f;
static float g_pitchA = 0.0f;
static uint32_t g_lastAttAMs = 0;

static FollowerSlot g_followers[kMaxFollowers]{};
static int g_latestFollowerIdx = -1;

static float g_chipTempC = NAN;
static uint32_t g_lastTempMs = 0;
static uint32_t g_lastDualOutMs = 0;
static uint32_t g_lastObsOutMs = 0;
static uint32_t g_lastVrbOutMs = 0;
static uint32_t g_gndCmdSeq = 0;
static uint32_t g_vrbRxCnt = 0;
static dual_swarm::VrbPeerStatePkt g_vrbPeers[3]{}; // 0=C(7), 1=A(5), 2=B(6)
static uint32_t g_vrbPeerRxMs[3] = {0, 0, 0};

static int vrbNodeToIdx(uint8_t nodeId) {
    switch (nodeId) {
    case 7U: return 0; // C (Front)
    case 5U: return 1; // A (Right-Rear)
    case 6U: return 2; // B (Left-Rear)
    default: return -1;
    }
}

static float readChipTempC() {
    float t = temperatureRead();
    if (!std::isfinite(t) || t >= 75.0f) {
        temp_sensor_config_t cfg = TSENS_CONFIG_DEFAULT();
        cfg.dac_offset = TSENS_DAC_L1;
        temp_sensor_set_config(cfg);
        temp_sensor_start();
        temp_sensor_read_celsius(&t);
        temp_sensor_stop();
    }
    return t;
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

static void formatMac(const uint8_t mac[6], char* out, size_t n) {
    snprintf(out, n, "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static void usbPrintln(const char* s) {
    if (Serial && Serial.availableForWrite() > static_cast<int>(strlen(s)) + 4) {
        Serial.println(s);
    }
}

static bool isValidSwarmPacket(const uint8_t* data, size_t len) {
    if (!data || len < sizeof(dual_swarm::PacketHeader)) return false;
    dual_swarm::PacketHeader hdr{};
    memcpy(&hdr, data, sizeof(hdr));
    if (hdr.magic != dual_swarm::kMagic || hdr.version != dual_swarm::kVersion) return false;
    if (hdr.type == static_cast<uint8_t>(dual_swarm::MsgType::LeaderSync)) {
        return len == sizeof(dual_swarm::DualSwarmSyncPkt);
    }
    if (hdr.type == static_cast<uint8_t>(dual_swarm::MsgType::FollowerReply)) {
        return len == sizeof(dual_swarm::DualSwarmReplyPkt);
    }
    if (hdr.type == static_cast<uint8_t>(dual_swarm::MsgType::AttitudeTelem)) {
        return len == sizeof(dual_swarm::AttitudeTelemPkt);
    }
    if (hdr.type == static_cast<uint8_t>(dual_swarm::MsgType::VrbPeerState)) {
        return len == sizeof(dual_swarm::VrbPeerStatePkt);
    }
    return false;
}

static void enqueueRx(const uint8_t srcMac[6], const uint8_t* data, size_t len,
                      int8_t rssi, uint8_t fromPromisc) {
    if (!g_rxQueue || !isValidSwarmPacket(data, len) || len > 250) return;
    RxItem item{};
    item.rx_ms = millis();
    item.rssi = rssi;
    if (srcMac) memcpy(item.src_mac, srcMac, 6);
    item.from_promisc = fromPromisc;
    item.len = static_cast<uint8_t>(len);
    memcpy(item.data, data, item.len);
    if (xQueueSend(g_rxQueue, &item, 0) != pdTRUE) {
        ++g_dropCnt;
    }
}

void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
    ++g_espnowCbCnt;
    if (len > 0) {
        enqueueRx(mac, data, static_cast<size_t>(len), 0, 0);
    }
}

void onPromiscRx(void* buf, wifi_promiscuous_pkt_type_t type) {
    if (type != WIFI_PKT_MGMT || !buf) return;
    ++g_mgmtRxCnt;

    const auto* ppkt = static_cast<const wifi_promiscuous_pkt_t*>(buf);
    const uint8_t* p = ppkt->payload;
    const size_t sigLen = static_cast<size_t>(ppkt->rx_ctrl.sig_len);
    if (sigLen < 39 || p[0] != 0xD0) return;
    if (p[24] != 0x7F || memcmp(p + 25, kEspOui, 3) != 0) return;
    if (p[32] != 0xDD) return;

    const size_t elemLen = p[33];
    if (elemLen < 5 + sizeof(dual_swarm::PacketHeader)) return;
    if (34 + elemLen > sigLen) return;
    if (memcmp(p + 34, kEspOui, 3) != 0 || p[37] != 0x04) return;

    const uint8_t* payload = p + 39;
    const size_t payloadLen = elemLen - 5;
    if (!isValidSwarmPacket(payload, payloadLen)) return;

    ++g_promiscHitCnt;
    enqueueRx(p + 10, payload, payloadLen, static_cast<int8_t>(ppkt->rx_ctrl.rssi), 1);
}

static int findOrAllocFollower(const uint8_t mac[6]) {
    int freeIdx = -1;
    int oldestIdx = 0;
    for (size_t i = 0; i < kMaxFollowers; ++i) {
        if (g_followers[i].used && memcmp(g_followers[i].mac, mac, 6) == 0) {
            return static_cast<int>(i);
        }
        if (!g_followers[i].used && freeIdx < 0) freeIdx = static_cast<int>(i);
        if (g_followers[i].used && g_followers[i].last_ms < g_followers[oldestIdx].last_ms) {
            oldestIdx = static_cast<int>(i);
        }
    }
    const int idx = (freeIdx >= 0) ? freeIdx : oldestIdx;
    g_followers[idx] = FollowerSlot{};
    g_followers[idx].used = true;
    memcpy(g_followers[idx].mac, mac, 6);
    return idx;
}

static void drainRxQueue() {
    if (!g_rxQueue) return;
    RxItem item{};
    while (xQueueReceive(g_rxQueue, &item, 0) == pdTRUE) {
        dual_swarm::PacketHeader hdr{};
        memcpy(&hdr, item.data, sizeof(hdr));
        if (hdr.type == static_cast<uint8_t>(dual_swarm::MsgType::LeaderSync)) {
            dual_swarm::DualSwarmSyncPkt pkt{};
            memcpy(&pkt, item.data, sizeof(pkt));
            if (g_hasSeqA && memcmp(g_macA, item.src_mac, 6) == 0 && pkt.seq == g_lastSeqA &&
                (item.rx_ms - g_lastAMs < 120U)) {
                if (item.from_promisc) g_rssiA = item.rssi;
                continue;
            }
            g_hasA = true;
            g_hasSeqA = true;
            g_lastSeqA = pkt.seq;
            memcpy(g_macA, item.src_mac, 6);
            g_pktA = pkt;
            if (item.from_promisc || g_rssiA == 0) g_rssiA = item.rssi;
            ++g_rxCntA;
            g_lastAMs = item.rx_ms;
        } else if (hdr.type == static_cast<uint8_t>(dual_swarm::MsgType::FollowerReply)) {
            dual_swarm::DualSwarmReplyPkt pkt{};
            memcpy(&pkt, item.data, sizeof(pkt));
            const int idx = findOrAllocFollower(item.src_mac);
            FollowerSlot& slot = g_followers[idx];
            if (slot.has_seq && pkt.seq == slot.last_seq && (item.rx_ms - slot.last_ms < 120U)) {
                if (item.from_promisc) slot.rssi = item.rssi;
                continue;
            }
            slot.has_seq = true;
            slot.last_seq = pkt.seq;
            slot.pkt = pkt;
            if (item.from_promisc || slot.rssi == 0) slot.rssi = item.rssi;
            ++slot.rx_cnt;
            slot.last_ms = item.rx_ms;
            g_latestFollowerIdx = idx;
        } else if (hdr.type == static_cast<uint8_t>(dual_swarm::MsgType::AttitudeTelem)) {
            dual_swarm::AttitudeTelemPkt apkt{};
            memcpy(&apkt, item.data, sizeof(apkt));
            if (!std::isfinite(apkt.roll_deg) || !std::isfinite(apkt.pitch_deg)) continue;
            if (apkt.role == 1U || (g_hasA && memcmp(g_macA, item.src_mac, 6) == 0)) {
                g_rollA = apkt.roll_deg;
                g_pitchA = apkt.pitch_deg;
                g_lastAttAMs = item.rx_ms;
            } else if (apkt.role == 2U) {
                const int idx = findOrAllocFollower(item.src_mac);
                g_followers[idx].roll_deg = apkt.roll_deg;
                g_followers[idx].pitch_deg = apkt.pitch_deg;
                g_followers[idx].last_att_ms = item.rx_ms;
            }
        } else if (hdr.type == static_cast<uint8_t>(dual_swarm::MsgType::VrbPeerState)) {
            dual_swarm::VrbPeerStatePkt pp{};
            memcpy(&pp, item.data, sizeof(pp));
            const int vIdx = vrbNodeToIdx(pp.node_id);
            if (vIdx >= 0 && vIdx < 3) {
                g_vrbPeers[vIdx] = pp;
                g_vrbPeerRxMs[vIdx] = item.rx_ms;
                ++g_vrbRxCnt;
            }
        }
    }
}

static void printLeaderJson(uint32_t now) {
    if (!g_hasA) return;
    char macS[20], rawS[20], filtS[20], hS[20], tempS[20];
    formatMac(g_macA, macS, sizeof(macS));
    jsonFloat(rawS, sizeof(rawS), g_pktA.uwb_raw_m, 3);
    jsonFloat(filtS, sizeof(filtS), g_pktA.uwb_filt_m, 3);
    const char* guardName = "Unknown";
    float peerN = 0.0f, peerE = 0.0f, peerD = 0.0f, peerYaw = 0.0f;
    uint8_t peerPosSrc = 0;
    uint16_t peerRc[4] = {};
    uint32_t peerRcOvr = 0;
    float horizM = NAN;
    if (g_latestFollowerIdx >= 0 && g_followers[g_latestFollowerIdx].used) {
        const auto& b = g_followers[g_latestFollowerIdx].pkt;
        guardName = dual_swarm::guardStateName(b.guard_state);
        horizM = b.horiz_dist_m;
        peerN = b.follower_pos_n_m;
        peerE = b.follower_pos_e_m;
        peerD = b.follower_pos_d_m;
        peerYaw = b.follower_yaw_deg;
        peerPosSrc = b.follower_pos_src;
        for (int i = 0; i < 4; ++i) peerRc[i] = b.rc_echo[i];
        peerRcOvr = b.rc_ovr_tx_cnt;
    }
    jsonFloat(hS, sizeof(hS), horizM, 3);
    jsonFloat(tempS, sizeof(tempS), g_chipTempC, 1);
    const bool armed = (g_pktA.flags & dual_swarm::kLeaderArmed) != 0;
    const bool camOk = (g_pktA.flags & dual_swarm::kLeaderCamOk) != 0;
    const bool uwbOk = (g_pktA.flags & dual_swarm::kLeaderUwbOk) != 0;
    const bool uwbValid = (g_pktA.flags & dual_swarm::kLeaderUwbValid) != 0;
    const uint32_t ageMs = now - g_lastAMs;

    char buf[1536];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"dual_swarm\",\"ground_c3\":true,\"role\":\"leader_a\",\"uwb_node\":%u,"
             "\"lidar\":false,\"cam\":\"%s\",\"qual\":%u,\"fc_sys\":%u,\"armed\":%s,\"fc_mode\":%u,"
             "\"flow_sent\":0,\"vis_sent\":0,\"vis_valid\":%s,\"vis_yaw_d\":%.2f,"
             "\"uwb_ok\":%s,\"uwb_id\":\"%s\",\"uwb_stage\":\"%s\",\"ant_delay\":%u,\"ant_src\":\"espnow\","
             "\"uwb_ok_cnt\":%lu,\"uwb_rej_cnt\":0,\"uwb_rej\":\"none\","
             "\"uwb_valid\":%s,\"uwb_raw_m\":%s,\"uwb_filt_m\":%s,\"uwb_delta_db\":null,"
             "\"horiz_m\":%s,\"guard\":\"%s\",\"warn_m\":1.00,\"stop_m\":0.70,"
             "\"esp_ok\":%s,\"wifi_ch\":%u,\"mac\":\"%s\",\"esp_tx\":%lu,\"esp_rx\":%lu,"
             "\"peer_age_ms\":%lu,\"swarm_en\":true,\"relay_mode\":true,\"guided_tx\":0,\"rc_ovr_tx\":0,"
             "\"rc\":[%u,%u,%u,%u],\"rc8\":[%u,%u,%u,%u,%u,%u,%u,%u],"
             "\"rc_cnt\":%lu,\"rc_age_ms\":%lu,\"fc_rc8\":[%u,%u,%u,%u,%u,%u,%u,%u],"
             "\"pos_src\":%u,\"pos_ned\":[%.3f,%.3f,%.3f],"
             "\"peer_pos_src\":%u,\"peer_pos_ned\":[%.3f,%.3f,%.3f],\"peer_yaw_d\":%.2f,"
             "\"peer_rc\":[%u,%u,%u,%u],\"peer_rc_ovr_tx\":%lu,\"rng_m\":0.00,\"baro_z_m\":%.2f,"
             "\"rssi_dbm\":%d,\"age_ms\":%lu,\"temp_c\":%s,\"roll_d\":%.2f,\"pitch_d\":%.2f}",
             static_cast<unsigned>(g_pktA.hdr.src_node),
             camOk ? "running" : "unknown",
             ((g_pktA.flags & dual_swarm::kLeaderFlowOk) != 0) ? 100U : 0U,
             static_cast<unsigned>(g_pktA.leader_fc_sysid),
             armed ? "true" : "false",
             static_cast<unsigned>(g_pktA.leader_mode),
             camOk ? "true" : "false",
             g_pktA.leader_yaw_deg,
             uwbOk ? "true" : "false",
             uwbOk ? "0xDECA0130" : "0x00000000",
             uwbOk ? "ready" : "wait",
             static_cast<unsigned>(g_pktA.uwb_ant_delay),
             static_cast<unsigned long>(g_rxCntA),
             uwbValid ? "true" : "false",
             rawS, filtS, hS, guardName,
             g_espNowOk ? "true" : "false",
             static_cast<unsigned>(dual_swarm::kWifiChannel),
             macS,
             static_cast<unsigned long>(g_pktA.seq),
             static_cast<unsigned long>(g_rxCntA),
             static_cast<unsigned long>(ageMs),
             static_cast<unsigned>(g_pktA.rc_ch[0]), static_cast<unsigned>(g_pktA.rc_ch[1]),
             static_cast<unsigned>(g_pktA.rc_ch[2]), static_cast<unsigned>(g_pktA.rc_ch[3]),
             static_cast<unsigned>(g_pktA.rc_ch[0]), static_cast<unsigned>(g_pktA.rc_ch[1]),
             static_cast<unsigned>(g_pktA.rc_ch[2]), static_cast<unsigned>(g_pktA.rc_ch[3]),
             static_cast<unsigned>(g_pktA.rc_ch[4]), static_cast<unsigned>(g_pktA.rc_ch[5]),
             static_cast<unsigned>(g_pktA.rc_ch[6]), static_cast<unsigned>(g_pktA.rc_ch[7]),
             static_cast<unsigned long>(g_rxCntA),
             static_cast<unsigned long>(ageMs),
             static_cast<unsigned>(g_pktA.rc_ch[0]), static_cast<unsigned>(g_pktA.rc_ch[1]),
             static_cast<unsigned>(g_pktA.rc_ch[2]), static_cast<unsigned>(g_pktA.rc_ch[3]),
             static_cast<unsigned>(g_pktA.rc_ch[4]), static_cast<unsigned>(g_pktA.rc_ch[5]),
             static_cast<unsigned>(g_pktA.rc_ch[6]), static_cast<unsigned>(g_pktA.rc_ch[7]),
             static_cast<unsigned>(g_pktA.leader_pos_src),
             g_pktA.leader_pos_n_m, g_pktA.leader_pos_e_m, g_pktA.leader_pos_d_m,
             static_cast<unsigned>(peerPosSrc), peerN, peerE, peerD, peerYaw,
             static_cast<unsigned>(peerRc[0]), static_cast<unsigned>(peerRc[1]),
             static_cast<unsigned>(peerRc[2]), static_cast<unsigned>(peerRc[3]),
             static_cast<unsigned long>(peerRcOvr),
             g_pktA.leader_z_m,
             static_cast<int>(g_rssiA),
             static_cast<unsigned long>(ageMs),
             tempS,
             g_rollA, g_pitchA);
    usbPrintln(buf);
}

static void printFollowerJson(uint32_t now) {
    char tempS[20];
    jsonFloat(tempS, sizeof(tempS), g_chipTempC, 1);
    for (size_t idx = 0; idx < kMaxFollowers; ++idx) {
        if (!g_followers[idx].used || (now - g_followers[idx].last_ms > 3000U)) continue;
        const FollowerSlot& s = g_followers[idx];
        const auto& b = s.pkt;
        char macS[20], filtS[20], hS[20];
        formatMac(s.mac, macS, sizeof(macS));
        jsonFloat(filtS, sizeof(filtS), b.uwb_filt_m, 3);
        jsonFloat(hS, sizeof(hS), b.horiz_dist_m, 3);
        const bool armed = (b.flags & dual_swarm::kFollowerArmed) != 0;
        const bool uwbOk = (b.flags & dual_swarm::kFollowerUwbOk) != 0;
        const bool uwbValid = (b.flags & dual_swarm::kFollowerUwbValid) != 0;
        const bool lidarOk = (b.flags & dual_swarm::kFollowerLidarOk) != 0;
        const bool relayOn = (b.flags & dual_swarm::kFollowerRcRelayActive) != 0;
        const float rngVal = std::isfinite(b.lidar_m) ? b.lidar_m : 0.0f;
        const uint32_t ageMs = now - s.last_ms;
        const char* roleName = (b.hdr.src_node == 7U) ? "follower_c" : "follower_b";

        char buf[1536];
        snprintf(buf, sizeof(buf),
                 "{\"type\":\"dual_swarm\",\"ground_c3\":true,\"role\":\"%s\",\"uwb_node\":%u,"
                 "\"lidar\":%s,\"cam\":\"%s\",\"qual\":%u,\"fc_sys\":%u,\"armed\":%s,\"fc_mode\":%u,"
                 "\"flow_sent\":0,\"vis_sent\":0,\"vis_valid\":%s,\"vis_yaw_d\":%.2f,"
                 "\"uwb_ok\":%s,\"uwb_id\":\"%s\",\"uwb_stage\":\"%s\",\"ant_delay\":%u,\"ant_src\":\"espnow\","
                 "\"uwb_ok_cnt\":%lu,\"uwb_rej_cnt\":0,\"uwb_rej\":\"none\","
                 "\"uwb_valid\":%s,\"uwb_raw_m\":%s,\"uwb_filt_m\":%s,\"uwb_delta_db\":null,"
                 "\"horiz_m\":%s,\"guard\":\"%s\",\"warn_m\":1.00,\"stop_m\":0.70,"
                 "\"esp_ok\":%s,\"wifi_ch\":%u,\"mac\":\"%s\",\"esp_tx\":%lu,\"esp_rx\":%lu,"
                 "\"peer_age_ms\":%lu,\"swarm_en\":true,\"relay_mode\":%s,\"guided_tx\":%lu,\"rc_ovr_tx\":%lu,"
                 "\"rc\":[%u,%u,%u,%u],\"rc8\":[%u,%u,%u,%u,%u,%u,%u,%u],"
                 "\"rc_cnt\":%lu,\"rc_age_ms\":%lu,\"fc_rc8\":[%u,%u,%u,%u,%u,%u,%u,%u],"
                 "\"pos_src\":%u,\"pos_ned\":[%.3f,%.3f,%.3f],"
                 "\"peer_pos_src\":%u,\"peer_pos_ned\":[%.3f,%.3f,%.3f],\"peer_yaw_d\":%.2f,"
                 "\"peer_rc\":[%u,%u,%u,%u],\"peer_rc_ovr_tx\":%lu,\"rng_m\":%.2f,\"baro_z_m\":0.00,"
                 "\"rssi_dbm\":%d,\"age_ms\":%lu,\"temp_c\":%s,\"roll_d\":%.2f,\"pitch_d\":%.2f}",
                 roleName,
                 static_cast<unsigned>(b.hdr.src_node),
                 lidarOk ? "true" : "false",
                 b.cam_ok ? "running" : "cam_init_fail",
                 static_cast<unsigned>(b.flow_qual),
                 static_cast<unsigned>(b.follower_fc_sysid),
                 armed ? "true" : "false",
                 static_cast<unsigned>(b.follower_mode),
                 b.cam_ok ? "true" : "false",
                 b.follower_yaw_deg,
                 uwbOk ? "true" : "false",
                 uwbOk ? "0xDECA0130" : "0x00000000",
                 uwbOk ? "ready" : "wait",
                 static_cast<unsigned>(b.uwb_ant_delay),
                 static_cast<unsigned long>(s.rx_cnt),
                 uwbValid ? "true" : "false",
                 filtS, filtS, hS,
                 dual_swarm::guardStateName(b.guard_state),
                 g_espNowOk ? "true" : "false",
                 static_cast<unsigned>(dual_swarm::kWifiChannel),
                 macS,
                 static_cast<unsigned long>(b.seq),
                 static_cast<unsigned long>(s.rx_cnt),
                 static_cast<unsigned long>(ageMs),
                 relayOn ? "true" : "false",
                 static_cast<unsigned long>(b.guided_tx_cnt),
                 static_cast<unsigned long>(b.rc_ovr_tx_cnt),
                 static_cast<unsigned>(b.rc_echo[0]), static_cast<unsigned>(b.rc_echo[1]),
                 static_cast<unsigned>(b.rc_echo[2]), static_cast<unsigned>(b.rc_echo[3]),
                 static_cast<unsigned>(b.rc_echo[0]), static_cast<unsigned>(b.rc_echo[1]),
                 static_cast<unsigned>(b.rc_echo[2]), static_cast<unsigned>(b.rc_echo[3]),
                 static_cast<unsigned>(b.rc_echo[4]), static_cast<unsigned>(b.rc_echo[5]),
                 static_cast<unsigned>(b.rc_echo[6]), static_cast<unsigned>(b.rc_echo[7]),
                 static_cast<unsigned long>(b.rc_ovr_tx_cnt),
                 static_cast<unsigned long>(ageMs),
                 static_cast<unsigned>(b.rc_echo[0]), static_cast<unsigned>(b.rc_echo[1]),
                 static_cast<unsigned>(b.rc_echo[2]), static_cast<unsigned>(b.rc_echo[3]),
                 static_cast<unsigned>(b.rc_echo[4]), static_cast<unsigned>(b.rc_echo[5]),
                 static_cast<unsigned>(b.rc_echo[6]), static_cast<unsigned>(b.rc_echo[7]),
                 static_cast<unsigned>(b.follower_pos_src),
                 b.follower_pos_n_m, b.follower_pos_e_m, b.follower_pos_d_m,
                 static_cast<unsigned>(g_hasA ? g_pktA.leader_pos_src : 0U),
                 g_hasA ? g_pktA.leader_pos_n_m : 0.0f,
                 g_hasA ? g_pktA.leader_pos_e_m : 0.0f,
                 g_hasA ? g_pktA.leader_pos_d_m : 0.0f,
                 g_hasA ? g_pktA.leader_yaw_deg : 0.0f,
                 static_cast<unsigned>(g_hasA ? g_pktA.rc_ch[0] : 0U),
                 static_cast<unsigned>(g_hasA ? g_pktA.rc_ch[1] : 0U),
                 static_cast<unsigned>(g_hasA ? g_pktA.rc_ch[2] : 0U),
                 static_cast<unsigned>(g_hasA ? g_pktA.rc_ch[3] : 0U),
                 static_cast<unsigned long>(b.rc_ovr_tx_cnt),
                 rngVal,
                 static_cast<int>(s.rssi),
                 static_cast<unsigned long>(ageMs),
                 tempS,
                 s.roll_deg, s.pitch_deg);
        usbPrintln(buf);
    }
}

static void printObserverStatus(uint32_t now) {
    char tempS[20], aMacS[20] = "", bMacS[20] = "";
    jsonFloat(tempS, sizeof(tempS), g_chipTempC, 1);
    if (g_hasA) formatMac(g_macA, aMacS, sizeof(aMacS));
    uint32_t bRx = 0, bAge = 999999UL;
    int bRssi = 0;
    if (g_latestFollowerIdx >= 0 && g_followers[g_latestFollowerIdx].used) {
        const auto& s = g_followers[g_latestFollowerIdx];
        formatMac(s.mac, bMacS, sizeof(bMacS));
        bRx = s.rx_cnt;
        bAge = now - s.last_ms;
        bRssi = s.rssi;
    }
    const uint32_t aAge = g_hasA ? (now - g_lastAMs) : 999999UL;
    char buf[512];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"ground_observer\",\"mac\":\"%s\",\"wifi_ch\":%u,\"esp_ok\":%s,"
             "\"promisc\":%s,\"temp_c\":%s,\"mgmt_rx\":%lu,\"espnow_rx\":%lu,"
             "\"espnow_cb\":%lu,\"drops\":%lu,\"vrb_rx\":%lu,"
             "\"a_rx\":%lu,\"a_age_ms\":%lu,\"a_rssi\":%d,\"a_mac\":\"%s\","
             "\"b_rx\":%lu,\"b_age_ms\":%lu,\"b_rssi\":%d,\"b_mac\":\"%s\"}",
             g_myMacStr,
             static_cast<unsigned>(dual_swarm::kWifiChannel),
             g_espNowOk ? "true" : "false",
             g_promiscOk ? "true" : "false",
             tempS,
             static_cast<unsigned long>(g_mgmtRxCnt),
             static_cast<unsigned long>(g_promiscHitCnt + g_espnowCbCnt),
             static_cast<unsigned long>(g_espnowCbCnt),
             static_cast<unsigned long>(g_dropCnt),
             static_cast<unsigned long>(g_vrbRxCnt),
             static_cast<unsigned long>(g_rxCntA),
             static_cast<unsigned long>(aAge),
             static_cast<int>(g_rssiA),
             aMacS,
             static_cast<unsigned long>(bRx),
             static_cast<unsigned long>(bAge),
             bRssi,
             bMacS);
    usbPrintln(buf);
}

static void printVrbPeersJson(uint32_t now) {
    bool anyFresh = false;
    for (int i = 0; i < 3; ++i) {
        if (g_vrbPeerRxMs[i] != 0U && (now - g_vrbPeerRxMs[i] <= 3000U)) {
            anyFresh = true;
            break;
        }
    }
    if (!anyFresh) return;

    char buf[960];
    size_t pos = 0;
    pos += snprintf(buf + pos, sizeof(buf) - pos, "{\"type\":\"vrb_gnd_peers\",\"nodes\":[");
    for (int i = 0; i < 3; ++i) {
        if (i > 0) pos += snprintf(buf + pos, sizeof(buf) - pos, ",");
        const auto& p = g_vrbPeers[i];
        const uint32_t age = (g_vrbPeerRxMs[i] != 0U) ? (now - g_vrbPeerRxMs[i]) : 999999UL;
        char dab[16], dac[16], dbc[16];
        jsonFloat(dab, sizeof(dab), p.d_ab_m, 3);
        jsonFloat(dac, sizeof(dac), p.d_ac_m, 3);
        jsonFloat(dbc, sizeof(dbc), p.d_bc_m, 3);
        pos += snprintf(buf + pos, sizeof(buf) - pos,
                        "{\"vtx\":%d,\"node\":%u,\"age_ms\":%lu,\"flags\":%u,\"qual\":%u,"
                        "\"cam_pid\":%u,\"z_m\":%.3f,\"vz\":%.2f,\"vn\":%.2f,\"ve\":%.2f,"
                        "\"d_ab\":%s,\"d_ac\":%s,\"d_bc\":%s}",
                        i,
                        static_cast<unsigned>(p.node_id),
                        static_cast<unsigned long>(age),
                        static_cast<unsigned>(p.flags),
                        static_cast<unsigned>(p.flow_qual),
                        static_cast<unsigned>(p.cam_pid_short),
                        p.z_corr_m, p.vz_ms, p.vx_n_ms, p.vy_e_ms,
                        dab, dac, dbc);
        if (pos >= sizeof(buf) - 16) break;
    }
    snprintf(buf + pos, sizeof(buf) - pos, "]}");
    usbPrintln(buf);
}

static void handleUsbCommands() {
    static char cmd[160];
    static size_t len = 0;
    while (Serial.available()) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;
        if (c == '\n') {
            cmd[len] = '\0';
            len = 0;
            if (cmd[0] == '\0') continue;
            if (strcmp(cmd, "STATUS") == 0 || strcmp(cmd, "PING") == 0) {
                printObserverStatus(millis());
            } else if (strcmp(cmd, "TEMP") == 0) {
                g_chipTempC = readChipTempC();
                g_lastTempMs = millis();
                char tempS[20], tbuf[64];
                jsonFloat(tempS, sizeof(tempS), g_chipTempC, 1);
                snprintf(tbuf, sizeof(tbuf), "{\"type\":\"temp\",\"temp_c\":%s}", tempS);
                usbPrintln(tbuf);
            } else if (strcmp(cmd, "POS_RESET") == 0) {
                usbPrintln("{\"type\":\"pos_reset\",\"ok\":true,\"ground_c3\":true}");
            } else if (strcmp(cmd, "VIS_RESET") == 0) {
                usbPrintln("{\"type\":\"vis_reset\",\"ok\":true,\"ground_c3\":true}");
            } else if (strncmp(cmd, "GND_VRB ", 8) == 0) {
                unsigned flagsU = 0;
                float vn = 0.0f, ve = 0.0f, omega = 0.0f, L = 1.0f, z = 1.0f;
                float pKg = 0.0f, tLen = 0.0f, dKg = 1.2f;
                char extra = 0;
                if (sscanf(cmd + 8, "%u %f %f %f %f %f %f %f %f %c",
                           &flagsU, &vn, &ve, &omega, &L, &z, &pKg, &tLen, &dKg, &extra) == 9 &&
                    g_espNowOk) {
                    dual_swarm::VrbGroundCmdPkt gp{};
                    dual_swarm::initHeader(gp.hdr, dual_swarm::MsgType::VrbGroundCmd, kGroundNodeId);
                    gp.seq = ++g_gndCmdSeq;
                    gp.tx_uptime_ms = millis();
                    gp.flags = static_cast<uint8_t>(flagsU & 0xFFU);
                    gp.v_n_ms = vn;
                    gp.v_e_ms = ve;
                    gp.omega_rads = omega;
                    gp.target_L_m = L;
                    gp.target_z_m = z;
                    gp.payload_kg = pKg;
                    gp.tether_len_m = tLen;
                    gp.drone_mass_kg = dKg;
                    const esp_err_t rc = esp_now_send(
                        kBcastMac, reinterpret_cast<const uint8_t*>(&gp), sizeof(gp));
                    char gbuf[96];
                    snprintf(gbuf, sizeof(gbuf),
                             "{\"type\":\"gnd_vrb\",\"ok\":%s,\"seq\":%lu}",
                             (rc == ESP_OK) ? "true" : "false",
                             static_cast<unsigned long>(gp.seq));
                    usbPrintln(gbuf);
                } else {
                    usbPrintln("{\"type\":\"gnd_vrb\",\"ok\":false,\"reason\":\"bad_args\"}");
                }
            } else {
                char ebuf[96];
                snprintf(ebuf, sizeof(ebuf), "{\"type\":\"command_error\",\"cmd\":\"%s\"}", cmd);
                usbPrintln(ebuf);
            }
        } else if (len + 1 < sizeof(cmd)) {
            cmd[len++] = c;
        }
    }
}

static void initObserverRadio() {
    g_rxQueue = xQueueCreate(32, sizeof(RxItem));
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false, true);
    delay(60);
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_channel(dual_swarm::kWifiChannel, WIFI_SECOND_CHAN_NONE);

    uint8_t mac[6]{};
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    formatMac(mac, g_myMacStr, sizeof(g_myMacStr));

    if (esp_now_init() == ESP_OK) {
        esp_now_register_recv_cb(onEspNowRecv);
        esp_now_peer_info_t bpeer{};
        memcpy(bpeer.peer_addr, kBcastMac, 6);
        bpeer.channel = dual_swarm::kWifiChannel;
        bpeer.ifidx = WIFI_IF_STA;
        bpeer.encrypt = false;
        esp_now_add_peer(&bpeer);
        g_espNowOk = true;
    }

    wifi_promiscuous_filter_t filt{};
    filt.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT;
    esp_wifi_set_promiscuous_filter(&filt);
    esp_wifi_set_promiscuous_rx_cb(onPromiscRx);
    g_promiscOk = (esp_wifi_set_promiscuous(true) == ESP_OK);
    esp_wifi_set_channel(dual_swarm::kWifiChannel, WIFI_SECOND_CHAN_NONE);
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

    initObserverRadio();
    g_chipTempC = readChipTempC();
    g_lastTempMs = millis();
    printObserverStatus(g_lastTempMs);
}

void loop() {
    const uint32_t now = millis();
    drainRxQueue();
    handleUsbCommands();

    if (now - g_lastTempMs >= 1000U) {
        g_lastTempMs = now;
        g_chipTempC = readChipTempC();
    }
    if (now - g_lastDualOutMs >= 200U) { // 5 Hz JSON for dual_drone_3d_viewer.py
        g_lastDualOutMs = now;
        printLeaderJson(now);
        printFollowerJson(now);
    }
    if (now - g_lastVrbOutMs >= 200U) { // 5 Hz JSON for swarm_mobile_rc_server.py
        g_lastVrbOutMs = now;
        printVrbPeersJson(now);
    }
    if (now - g_lastObsOutMs >= 500U) { // 2 Hz ground observer heartbeat
        g_lastObsOutMs = now;
        printObserverStatus(now);
    }
    vTaskDelay(1);
}
