#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

#include "anchor_autosurvey_solver.h"
#include "espnow_protocol.h"

namespace swarm_edge {

constexpr uint32_t TRACK_TIMEOUT_MS = 550U;
constexpr uint32_t PLAN_STALE_MS = 650U;
constexpr uint32_t FAILOVER_TIMEOUT_MS = 600U;

constexpr float FENCE_INSET_CM = 30.0f;
constexpr float FENCE_MIN_SPAN_CM = 120.0f;
constexpr float Z_MIN_CM = 60.0f;
constexpr float Z_MAX_CM = 300.0f;
constexpr float MAX_VEL_CMS = 150.0f;

// SITL-verified funnel + keep-out anti-collision parameters (cm, cm/s)
constexpr float D_FUNNEL_CM = 240.0f;
constexpr float D_WARN_CM = 195.0f;
constexpr float D_SAFE_CM = 150.0f;
constexpr float R_KEEPOUT_CM = 165.0f;
constexpr float MAX_REPEL_CMS = 55.0f;
constexpr float RESID_OUTLIER_CM = 20.0f;

// Formation offsets (dx, dy, dz in A_LOCAL_Z_UP cm) relative to Leader (node 5)
// Slot 0 = node 6 (Drone 2), Slot 1 = node 7 (Drone 3), Slot 2 = node 8 (Drone 4)
constexpr float kDefaultOffsetsCm[3][3] = {
    { -120.0f, +150.0f, 0.0f },
    { -120.0f, -150.0f, 0.0f },
    { -240.0f,    0.0f, 0.0f },
};

inline float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline void clampVel2D(float& vx, float& vy, float max_spd = MAX_VEL_CMS) {
    const float spd = std::hypotf(vx, vy);
    if (spd > max_spd && spd > 1e-3f) {
        const float s = max_spd / spd;
        vx *= s;
        vy *= s;
    }
}

struct DroneTrack {
    bool seen = false;
    bool armed = false;
    bool cam_ok = false;
    bool uwb_ok = false;
    bool geo_locked = false;
    bool uwb_fix = false;
    bool rc_valid = false;
    bool rc_estop = false;
    bool guided_mode = false;
    uint32_t last_rx_ms = 0;
    uint32_t prev_pos_ms = 0;
    uint32_t geo_session_id = 0;
    uint8_t fc_sysid = 0;
    uint8_t fc_mode = 0;
    uint8_t valid_range_mask = 0;
    uint8_t peer_range_mask = 0;
    uint8_t used_anchors = 0;
    uint16_t rc_ch8_us = 0;
    uint8_t swarm_req_cmd = static_cast<uint8_t>(uwb_proto::SwarmCmd::Off);
    float x_cm = 0.0f;
    float y_cm = 0.0f;
    float z_cm = 0.0f;
    float prev_x_cm = 0.0f;
    float prev_y_cm = 0.0f;
    float vx_cms = 0.0f;
    float vy_cms = 0.0f;
    float ranges_cm[4] = {NAN, NAN, NAN, NAN};
    float peer_ranges_cm[4] = {NAN, NAN, NAN, NAN};

    bool fresh(uint32_t now_ms) const {
        return seen && (now_ms - last_rx_ms <= TRACK_TIMEOUT_MS);
    }
};

struct AuditEntry {
    uint8_t node = 0;
    bool fresh_fix = false;
    uint8_t used_anchors = 0;
    uint8_t outlier_mask = 0;
    uint8_t worst_anchor = 0;
    float max_resid_cm = 0.0f;
};

struct AuditSummary {
    uint8_t active_mask = 0;
    uint8_t alert_mask = 0;
    AuditEntry entries[4]{};
};

struct SwarmEvent {
    uint32_t ms = 0;
    uint8_t code = 0; // 1=PlanFailover, 2=SafetyFailover, 3=HardRepel, 4=LeaderStale, 5=Estop
    uint8_t node = 0;
    float val_cm = 0.0f;
};

class EdgeEngine {
public:
    void reset() {
        for (auto& d : drones_) d = DroneTrack{};
        has_plan_ = false;
        last_plan_rx_ms_ = 0;
        last_primary_plan_ms_ = 0;
        last_plan_ = {};
        has_safety_ = false;
        last_safety_rx_ms_ = 0;
        last_primary_safety_ms_ = 0;
        last_safety_ = {};
        prev_swarm_cmd_ = static_cast<uint8_t>(uwb_proto::SwarmCmd::Off);
        ring_head_ = 0;
        ring_count_ = 0;
        prev_plan_failover_ = false;
        prev_safety_failover_ = false;
        prev_leader_stale_ = false;
    }

    void ingestAirborneV2(const uwb_proto::AirborneStateV2Pkt& p, uint32_t now_ms) {
        if (p.hdr.src_node < 5 || p.hdr.src_node > 8) return;
        DroneTrack& d = drones_[p.hdr.src_node - 5];
        const bool wasFix = d.seen && d.uwb_fix && (now_ms - d.prev_pos_ms <= 600U);

        d.seen = true;
        d.last_rx_ms = now_ms;
        d.geo_session_id = p.geo_session_id;
        d.fc_sysid = p.fc_sysid;
        d.fc_mode = p.fc_mode;
        d.armed = (p.flags & (1U << 0)) != 0;
        d.cam_ok = (p.flags & (1U << 1)) != 0;
        d.uwb_ok = (p.flags & (1U << 2)) != 0;
        d.geo_locked = (p.flags & (1U << 3)) != 0;
        d.uwb_fix = (p.flags & (1U << 4)) != 0;
        d.rc_valid = (p.flags & (1U << 5)) != 0;
        d.rc_estop = (p.flags & (1U << 6)) != 0;
        d.guided_mode = (p.flags & (1U << 7)) != 0;
        d.valid_range_mask = p.valid_range_mask;
        d.peer_range_mask = p.peer_range_mask;
        d.used_anchors = p.used_anchors;
        d.rc_ch8_us = p.rc_ch8_us;
        d.swarm_req_cmd = p.swarm_req_cmd;

        for (int i = 0; i < 4; ++i) {
            d.ranges_cm[i] = p.ranges_cm[i];
            d.peer_ranges_cm[i] = p.peer_ranges_cm[i];
        }

        if (d.uwb_fix && std::isfinite(p.x_cm) && std::isfinite(p.y_cm) && std::isfinite(p.z_cm)) {
            float rawVx = std::isfinite(p.vx_cms) ? p.vx_cms : 0.0f;
            float rawVy = std::isfinite(p.vy_cms) ? p.vy_cms : 0.0f;
            if (rawVx == 0.0f && rawVy == 0.0f && wasFix && now_ms > d.prev_pos_ms) {
                const float dt = 0.001f * static_cast<float>(now_ms - d.prev_pos_ms);
                if (dt >= 0.04f && dt <= 0.60f) {
                    rawVx = (p.x_cm - d.prev_x_cm) / dt;
                    rawVy = (p.y_cm - d.prev_y_cm) / dt;
                }
            }
            clampVel2D(rawVx, rawVy);
            d.vx_cms = wasFix ? (d.vx_cms + 0.30f * (rawVx - d.vx_cms)) : rawVx;
            d.vy_cms = wasFix ? (d.vy_cms + 0.30f * (rawVy - d.vy_cms)) : rawVy;
            clampVel2D(d.vx_cms, d.vy_cms);
            d.x_cm = p.x_cm;
            d.y_cm = p.y_cm;
            d.z_cm = p.z_cm;
            d.prev_x_cm = p.x_cm;
            d.prev_y_cm = p.y_cm;
            d.prev_pos_ms = now_ms;
        } else {
            d.vx_cms = 0.0f;
            d.vy_cms = 0.0f;
        }
    }

    void ingestAirborneV1(const uwb_proto::AirborneStatePkt& p, uint32_t now_ms) {
        if (p.hdr.src_node < 5 || p.hdr.src_node > 8) return;
        DroneTrack& d = drones_[p.hdr.src_node - 5];
        const bool wasFix = d.seen && d.uwb_fix && (now_ms - d.prev_pos_ms <= 600U);

        d.seen = true;
        d.last_rx_ms = now_ms;
        d.geo_session_id = p.geo_session_id;
        d.fc_sysid = p.fc_sysid;
        d.fc_mode = p.fc_mode;
        d.armed = (p.flags & (1U << 0)) != 0;
        d.cam_ok = (p.flags & (1U << 1)) != 0;
        d.uwb_ok = (p.flags & (1U << 2)) != 0;
        d.geo_locked = (p.flags & (1U << 3)) != 0;
        d.uwb_fix = (p.flags & (1U << 4)) != 0;
        d.rc_valid = false;
        d.rc_estop = false;
        d.guided_mode = (p.fc_mode == 4);
        d.valid_range_mask = p.valid_range_mask;
        d.peer_range_mask = 0;
        d.used_anchors = p.used_anchors;
        d.rc_ch8_us = 0;
        d.swarm_req_cmd = static_cast<uint8_t>(uwb_proto::SwarmCmd::Hold);

        for (int i = 0; i < 4; ++i) {
            d.ranges_cm[i] = p.ranges_cm[i];
            d.peer_ranges_cm[i] = NAN;
        }

        if (d.uwb_fix && std::isfinite(p.x_cm) && std::isfinite(p.y_cm) && std::isfinite(p.z_cm)) {
            float rawVx = 0.0f, rawVy = 0.0f;
            if (wasFix && now_ms > d.prev_pos_ms) {
                const float dt = 0.001f * static_cast<float>(now_ms - d.prev_pos_ms);
                if (dt >= 0.04f && dt <= 0.60f) {
                    rawVx = (p.x_cm - d.prev_x_cm) / dt;
                    rawVy = (p.y_cm - d.prev_y_cm) / dt;
                }
            }
            clampVel2D(rawVx, rawVy);
            d.vx_cms = wasFix ? (d.vx_cms + 0.30f * (rawVx - d.vx_cms)) : 0.0f;
            d.vy_cms = wasFix ? (d.vy_cms + 0.30f * (rawVy - d.vy_cms)) : 0.0f;
            clampVel2D(d.vx_cms, d.vy_cms);
            d.x_cm = p.x_cm;
            d.y_cm = p.y_cm;
            d.z_cm = p.z_cm;
            d.prev_x_cm = p.x_cm;
            d.prev_y_cm = p.y_cm;
            d.prev_pos_ms = now_ms;
        }
    }

    void ingestPlan(const uwb_proto::SwarmPlanPkt& p, uint32_t now_ms) {
        has_plan_ = true;
        last_plan_rx_ms_ = now_ms;
        if (p.hdr.src_node == 1) {
            last_primary_plan_ms_ = now_ms;
        }
        last_plan_ = p;
    }

    void ingestSafety(const uwb_proto::SwarmSafetyPkt& p, uint32_t now_ms) {
        has_safety_ = true;
        last_safety_rx_ms_ = now_ms;
        if (p.hdr.src_node == 2) {
            last_primary_safety_ms_ = now_ms;
        }
        last_safety_ = p;
    }

    uint8_t activeDroneMask(uint32_t now_ms) const {
        uint8_t mask = 0;
        for (int i = 0; i < 4; ++i) {
            if (drones_[i].fresh(now_ms)) {
                mask |= static_cast<uint8_t>(1U << i);
            }
        }
        return mask;
    }

    uint8_t fixedDroneMask(uint32_t now_ms) const {
        uint8_t mask = 0;
        for (int i = 0; i < 4; ++i) {
            if (drones_[i].fresh(now_ms) && drones_[i].uwb_fix) {
                mask |= static_cast<uint8_t>(1U << i);
            }
        }
        return mask;
    }

    // Pillar A (Node 1) or Pillar B hot failover (Node 2)
    bool buildSwarmPlan(const uwb_autosurvey::SurveyResult& geo, uint32_t session_id,
                        uint32_t now_ms, uint8_t src_node, uint32_t seq, bool is_failover,
                        uwb_proto::SwarmPlanPkt& out) {
        out = {};
        uwb_proto::initHeader(out.hdr, uwb_proto::MsgType::SwarmPlan, src_node);
        out.seq = seq;
        out.uptime_ms = now_ms;
        out.geo_session_id = session_id;
        out.leader_node = 5;
        out.active_drone_mask = activeDroneMask(now_ms);

        // Compute room geofence from locked valid anchors
        bool fenceOk = false;
        float minX = 0.0f, maxX = 0.0f, minY = 0.0f, maxY = 0.0f;
        if (geo.locked && geo.valid_mask != 0) {
            bool first = true;
            for (int i = 0; i < 4; ++i) {
                if ((geo.valid_mask & (1U << i)) == 0) continue;
                if (first) {
                    minX = maxX = geo.x_cm[i];
                    minY = maxY = geo.y_cm[i];
                    first = false;
                } else {
                    minX = std::min(minX, geo.x_cm[i]);
                    maxX = std::max(maxX, geo.x_cm[i]);
                    minY = std::min(minY, geo.y_cm[i]);
                    maxY = std::max(maxY, geo.y_cm[i]);
                }
            }
            if (!first) {
                fenceOk = true;
                if (maxX - minX >= FENCE_MIN_SPAN_CM) {
                    minX += FENCE_INSET_CM;
                    maxX -= FENCE_INSET_CM;
                }
                if (maxY - minY >= FENCE_MIN_SPAN_CM) {
                    minY += FENCE_INSET_CM;
                    maxY -= FENCE_INSET_CM;
                }
            }
        }
        out.fence_min_x_cm = minX;
        out.fence_max_x_cm = maxX;
        out.fence_min_y_cm = minY;
        out.fence_max_y_cm = maxY;

        const DroneTrack& leader = drones_[0];
        const bool leaderFresh = leader.fresh(now_ms);
        out.rc_ch8_us = leader.rc_ch8_us;
        out.flags = (is_failover ? (1U << 0) : 0U) |
                    (fenceOk ? (1U << 1) : 0U) |
                    ((leaderFresh && leader.uwb_fix) ? (1U << 2) : 0U);

        uint8_t cmd = static_cast<uint8_t>(uwb_proto::SwarmCmd::Off);
        if (leaderFresh) {
            if (leader.rc_estop ||
                leader.swarm_req_cmd == static_cast<uint8_t>(uwb_proto::SwarmCmd::EstopHold)) {
                cmd = static_cast<uint8_t>(uwb_proto::SwarmCmd::EstopHold);
            } else if (!leader.armed) {
                cmd = static_cast<uint8_t>(uwb_proto::SwarmCmd::Off);
            } else if (leader.swarm_req_cmd <= static_cast<uint8_t>(uwb_proto::SwarmCmd::EstopHold)) {
                cmd = leader.swarm_req_cmd;
            } else if (leader.rc_valid) {
                if (leader.rc_ch8_us > 1700U) cmd = static_cast<uint8_t>(uwb_proto::SwarmCmd::Follow);
                else if (leader.rc_ch8_us >= 1300U) cmd = static_cast<uint8_t>(uwb_proto::SwarmCmd::Hold);
                else cmd = static_cast<uint8_t>(uwb_proto::SwarmCmd::Off);
            } else {
                cmd = static_cast<uint8_t>(uwb_proto::SwarmCmd::Hold);
            }
        } else if (prev_swarm_cmd_ == static_cast<uint8_t>(uwb_proto::SwarmCmd::Follow) ||
                   prev_swarm_cmd_ == static_cast<uint8_t>(uwb_proto::SwarmCmd::Hold)) {
            cmd = static_cast<uint8_t>(uwb_proto::SwarmCmd::Hold);
        }
        out.swarm_cmd = cmd;
        prev_swarm_cmd_ = cmd;

        for (int s = 0; s < 3; ++s) {
            auto& sl = out.slots[s];
            sl.target_node = static_cast<uint8_t>(6 + s);
            const DroneTrack& fol = drones_[s + 1];
            const bool folFreshFix = fol.fresh(now_ms) && fol.uwb_fix;

            if (cmd == static_cast<uint8_t>(uwb_proto::SwarmCmd::Follow) &&
                leaderFresh && leader.uwb_fix) {
                float tx = leader.x_cm + kDefaultOffsetsCm[s][0];
                float ty = leader.y_cm + kDefaultOffsetsCm[s][1];
                const float tz = clampf(leader.z_cm + kDefaultOffsetsCm[s][2], Z_MIN_CM, Z_MAX_CM);
                bool clamped = false;
                if (fenceOk) {
                    const float cx = clampf(tx, minX, maxX);
                    const float cy = clampf(ty, minY, maxY);
                    clamped = (cx != tx || cy != ty);
                    tx = cx;
                    ty = cy;
                }
                sl.valid = 1;
                sl.fence_clamped = clamped ? 1U : 0U;
                sl.x_cm = tx;
                sl.y_cm = ty;
                sl.z_cm = tz;
                sl.vx_cms = leader.vx_cms;
                sl.vy_cms = leader.vy_cms;
            } else if (folFreshFix) {
                float hx = fol.x_cm, hy = fol.y_cm;
                bool clamped = false;
                if (fenceOk) {
                    const float cx = clampf(hx, minX, maxX);
                    const float cy = clampf(hy, minY, maxY);
                    clamped = (cx != hx || cy != hy);
                    hx = cx;
                    hy = cy;
                }
                sl.valid = 1;
                sl.fence_clamped = clamped ? 1U : 0U;
                sl.x_cm = hx;
                sl.y_cm = hy;
                sl.z_cm = clampf(fol.z_cm, Z_MIN_CM, Z_MAX_CM);
                sl.vx_cms = 0.0f;
                sl.vy_cms = 0.0f;
            }
        }
        return true;
    }

    // Check if Pillar B (node 2) should take over planning from Pillar A (node 1)
    bool shouldFailoverPlan(uint32_t now_ms) const {
        if (activeDroneMask(now_ms) == 0) return false;
        return (last_primary_plan_ms_ == 0 && now_ms > 5000U) ||
               (last_primary_plan_ms_ != 0 && now_ms - last_primary_plan_ms_ > FAILOVER_TIMEOUT_MS);
    }

    // Check if Pillar D (node 4) should take over safety from Pillar B (node 2)
    bool shouldFailoverSafety(uint32_t now_ms) const {
        if (activeDroneMask(now_ms) == 0) return false;
        return (last_primary_safety_ms_ == 0 && now_ms > 5000U) ||
               (last_primary_safety_ms_ != 0 && now_ms - last_primary_safety_ms_ > FAILOVER_TIMEOUT_MS);
    }

    // Pillar B (Node 2) or Pillar D hot failover (Node 4)
    bool buildSwarmSafety(const uwb_proto::SwarmPlanPkt* planPtr,
                          const uwb_autosurvey::SurveyResult& geo,
                          uint32_t session_id, uint32_t now_ms,
                          uint8_t src_node, uint32_t seq, bool is_failover,
                          uwb_proto::SwarmSafetyPkt& out) {
        out = {};
        uwb_proto::initHeader(out.hdr, uwb_proto::MsgType::SwarmSafety, src_node);
        out.seq = seq;
        out.uptime_ms = now_ms;
        out.geo_session_id = session_id;
        out.min_global_sep_cm = NAN;

        const bool planFresh = (planPtr != nullptr) &&
                               ((planPtr == &last_plan_ && has_plan_ && now_ms - last_plan_rx_ms_ <= PLAN_STALE_MS) ||
                                (planPtr != &last_plan_));
        if (!planFresh) {
            out.swarm_cmd = static_cast<uint8_t>(uwb_proto::SwarmCmd::Hold);
            out.alarm_flags = (1U << 2) | (is_failover ? (1U << 3) : 0U);
            for (int s = 0; s < 3; ++s) {
                auto& fs = out.slots[s];
                fs.target_node = static_cast<uint8_t>(6 + s);
                fs.guard_state = static_cast<uint8_t>(uwb_proto::GuardState::StaleHold);
                fs.min_peer_cm = NAN;
                const DroneTrack& fol = drones_[s + 1];
                if (fol.fresh(now_ms) && fol.uwb_fix) {
                    fs.safe_x_cm = fol.x_cm;
                    fs.safe_y_cm = fol.y_cm;
                    fs.safe_z_cm = clampf(fol.z_cm, Z_MIN_CM, Z_MAX_CM);
                }
            }
            return true;
        }

        const auto& plan = *planPtr;
        out.swarm_cmd = plan.swarm_cmd;
        const bool fenceOk = (plan.flags & (1U << 1)) != 0;
        if (is_failover) out.alarm_flags |= (1U << 3);

        for (int s = 0; s < 3; ++s) {
            auto& fs = out.slots[s];
            const uint8_t selfNode = static_cast<uint8_t>(6 + s);
            const auto& sl = plan.slots[s];
            fs.target_node = selfNode;
            fs.guard_state = static_cast<uint8_t>(uwb_proto::GuardState::Track);
            fs.nearest_peer = 0;
            fs.min_peer_cm = NAN;
            fs.safe_x_cm = sl.x_cm;
            fs.safe_y_cm = sl.y_cm;
            fs.safe_z_cm = sl.z_cm;
            fs.safe_vx_cms = (plan.swarm_cmd == static_cast<uint8_t>(uwb_proto::SwarmCmd::Follow)) ? sl.vx_cms : 0.0f;
            fs.safe_vy_cms = (plan.swarm_cmd == static_cast<uint8_t>(uwb_proto::SwarmCmd::Follow)) ? sl.vy_cms : 0.0f;

            const DroneTrack& self = drones_[s + 1];
            const bool selfFresh = self.fresh(now_ms) && self.uwb_fix;
            if (!selfFresh || !sl.valid) {
                continue;
            }

            // Evaluate ALL active peers among node 5..8 (supports 2..4 drones / up to 6 pairs)
            float repVx = 0.0f, repVy = 0.0f;
            for (int p = 0; p < 4; ++p) {
                const uint8_t peerNode = static_cast<uint8_t>(5 + p);
                if (peerNode == selfNode) continue;
                const DroneTrack& peer = drones_[p];
                const bool peerFresh = peer.fresh(now_ms) && peer.uwb_fix;

                float uwbD = NAN;
                if ((self.peer_range_mask & (1U << p)) && std::isfinite(self.peer_ranges_cm[p])) {
                    uwbD = self.peer_ranges_cm[p];
                }
                if (peerFresh && (peer.peer_range_mask & (1U << (s + 1))) &&
                    std::isfinite(peer.peer_ranges_cm[s + 1])) {
                    const float sym = peer.peer_ranges_cm[s + 1];
                    uwbD = std::isfinite(uwbD) ? std::min(uwbD, sym) : sym;
                }

                float coordD = NAN;
                float dx = 0.0f, dy = 0.0f;
                if (peerFresh) {
                    dx = self.x_cm - peer.x_cm;
                    dy = self.y_cm - peer.y_cm;
                    coordD = std::sqrt(dx * dx + dy * dy + (self.z_cm - peer.z_cm) * (self.z_cm - peer.z_cm));
                }

                if (!std::isfinite(uwbD) && !std::isfinite(coordD)) continue;
                const float dEff = (std::isfinite(uwbD) && std::isfinite(coordD))
                    ? std::min(uwbD, coordD)
                    : (std::isfinite(uwbD) ? uwbD : coordD);

                if (!std::isfinite(fs.min_peer_cm) || dEff < fs.min_peer_cm) {
                    fs.min_peer_cm = dEff;
                    fs.nearest_peer = peerNode;
                }
                if (!std::isfinite(out.min_global_sep_cm) || dEff < out.min_global_sep_cm) {
                    out.min_global_sep_cm = dEff;
                }

                if (dEff >= D_FUNNEL_CM) continue;

                // Separation vector away from peer
                float ux = 1.0f, uy = 0.0f;
                const float norm2D = std::hypotf(dx, dy);
                if (norm2D >= 5.0f) {
                    ux = dx / norm2D;
                    uy = dy / norm2D;
                } else {
                    const float ang = 1.0472f * static_cast<float>(s);
                    ux = std::cos(ang);
                    uy = std::sin(ang);
                }

                if (peerFresh) {
                    const float tdx = fs.safe_x_cm - peer.x_cm;
                    const float tdy = fs.safe_y_cm - peer.y_cm;
                    const float cmdR = std::hypotf(tdx, tdy);
                    float tux = ux, tuy = uy;
                    if (cmdR >= 5.0f) {
                        tux = tdx / cmdR;
                        tuy = tdy / cmdR;
                    }
                    if (dEff < D_SAFE_CM) {
                        fs.guard_state = static_cast<uint8_t>(uwb_proto::GuardState::HardRepel);
                        out.alarm_flags |= (1U << 0) | (1U << 1);
                        const float minTargetR = std::max(R_KEEPOUT_CM, norm2D);
                        if (cmdR < minTargetR) {
                            fs.safe_x_cm = peer.x_cm + minTargetR * tux;
                            fs.safe_y_cm = peer.y_cm + minTargetR * tuy;
                        }

                        const float vIn = (fs.safe_vx_cms - peer.vx_cms) * (-ux) +
                                          (fs.safe_vy_cms - peer.vy_cms) * (-uy);
                        if (vIn > 0.0f) {
                            fs.safe_vx_cms += vIn * ux;
                            fs.safe_vy_cms += vIn * uy;
                        }
                        const float rep = std::min(MAX_REPEL_CMS, 1.1f * (D_SAFE_CM - dEff));
                        repVx += rep * ux;
                        repVy += rep * uy;
                    } else if (dEff < D_WARN_CM) {
                        if (fs.guard_state < static_cast<uint8_t>(uwb_proto::GuardState::SoftDecel)) {
                            fs.guard_state = static_cast<uint8_t>(uwb_proto::GuardState::SoftDecel);
                        }
                        out.alarm_flags |= (1U << 0);
                        if (cmdR < R_KEEPOUT_CM) {
                            fs.safe_x_cm = peer.x_cm + R_KEEPOUT_CM * tux;
                            fs.safe_y_cm = peer.y_cm + R_KEEPOUT_CM * tuy;
                        }
                        const float vInCap = std::max(0.0f, 0.45f * (dEff - D_SAFE_CM));
                        const float vIn = (fs.safe_vx_cms - peer.vx_cms) * (-ux) +
                                          (fs.safe_vy_cms - peer.vy_cms) * (-uy);
                        if (vIn > vInCap) {
                            fs.safe_vx_cms += (vIn - vInCap) * ux;
                            fs.safe_vy_cms += (vIn - vInCap) * uy;
                        }
                    } else {
                        if (fs.guard_state == static_cast<uint8_t>(uwb_proto::GuardState::Track)) {
                            fs.guard_state = static_cast<uint8_t>(uwb_proto::GuardState::Funnel);
                        }
                        if (cmdR < R_KEEPOUT_CM) {
                            fs.safe_x_cm = peer.x_cm + R_KEEPOUT_CM * tux;
                            fs.safe_y_cm = peer.y_cm + R_KEEPOUT_CM * tuy;
                        }
                    }
                } else if (dEff < D_SAFE_CM) {
                    // Direct peer UWB is critically close even though peer ESP-NOW fix missing: stop closing
                    fs.guard_state = static_cast<uint8_t>(uwb_proto::GuardState::HardRepel);
                    out.alarm_flags |= (1U << 0) | (1U << 1);
                    fs.safe_x_cm = self.x_cm;
                    fs.safe_y_cm = self.y_cm;
                    fs.safe_vx_cms = 0.0f;
                    fs.safe_vy_cms = 0.0f;
                }
            }

            if (repVx != 0.0f || repVy != 0.0f) {
                clampVel2D(repVx, repVy, MAX_REPEL_CMS);
                fs.safe_vx_cms += repVx;
                fs.safe_vy_cms += repVy;
            }
            clampVel2D(fs.safe_vx_cms, fs.safe_vy_cms);

            if (fenceOk) {
                fs.safe_x_cm = clampf(fs.safe_x_cm, plan.fence_min_x_cm, plan.fence_max_x_cm);
                fs.safe_y_cm = clampf(fs.safe_y_cm, plan.fence_min_y_cm, plan.fence_max_y_cm);
            }
            if (plan.swarm_cmd != static_cast<uint8_t>(uwb_proto::SwarmCmd::Follow)) {
                // In Hold / EstopHold / Off keep zero velocity unless hard-repel is actively separating
                if (fs.guard_state != static_cast<uint8_t>(uwb_proto::GuardState::HardRepel)) {
                    fs.safe_vx_cms = 0.0f;
                    fs.safe_vy_cms = 0.0f;
                }
            }
        }
        return true;
    }

    // Pillar C (Node 3): multi-drone range-residual / multipath auditor
    AuditSummary auditDrones(const uwb_autosurvey::SurveyResult& geo, uint32_t now_ms) const {
        AuditSummary sum{};
        for (int i = 0; i < 4; ++i) {
            auto& ae = sum.entries[i];
            ae.node = static_cast<uint8_t>(5 + i);
            const DroneTrack& d = drones_[i];
            if (!d.fresh(now_ms)) continue;
            sum.active_mask |= static_cast<uint8_t>(1U << i);
            ae.fresh_fix = d.uwb_fix;
            ae.used_anchors = d.used_anchors;
            if (!d.uwb_fix || !geo.locked) continue;

            for (int k = 0; k < 4; ++k) {
                const uint8_t bit = static_cast<uint8_t>(1U << k);
                if ((geo.valid_mask & d.valid_range_mask & bit) == 0) continue;
                if (!std::isfinite(d.ranges_cm[k])) continue;
                const float pred = std::sqrt(
                    (d.x_cm - geo.x_cm[k]) * (d.x_cm - geo.x_cm[k]) +
                    (d.y_cm - geo.y_cm[k]) * (d.y_cm - geo.y_cm[k]) +
                    (d.z_cm - geo.z_cm[k]) * (d.z_cm - geo.z_cm[k])
                );
                const float err = std::fabs(pred - d.ranges_cm[k]);
                if (err > ae.max_resid_cm) {
                    ae.max_resid_cm = err;
                    ae.worst_anchor = static_cast<uint8_t>(k + 1);
                }
                if (err > RESID_OUTLIER_CM) {
                    ae.outlier_mask |= bit;
                    sum.alert_mask |= static_cast<uint8_t>(1U << i);
                }
            }
        }
        return sum;
    }

    // Pillar D (Node 4): record alarms into 32-entry ring buffer
    void tickWatchdog(uint32_t now_ms) {
        if (activeDroneMask(now_ms) == 0) {
            prev_plan_failover_ = false;
            prev_safety_failover_ = false;
            prev_leader_stale_ = false;
            return;
        }
        const bool pf = shouldFailoverPlan(now_ms);
        if (pf && !prev_plan_failover_) logEvent(now_ms, 1, 1, 0.0f);
        prev_plan_failover_ = pf;

        const bool sf = shouldFailoverSafety(now_ms);
        if (sf && !prev_safety_failover_) logEvent(now_ms, 2, 2, 0.0f);
        prev_safety_failover_ = sf;

        const bool lst = !drones_[0].fresh(now_ms);
        if (lst && !prev_leader_stale_) logEvent(now_ms, 4, 5, 0.0f);
        prev_leader_stale_ = lst;

        if (has_safety_ && (now_ms - last_safety_rx_ms_ <= PLAN_STALE_MS)) {
            if ((last_safety_.alarm_flags & (1U << 1)) != 0) {
                for (int s = 0; s < 3; ++s) {
                    if (last_safety_.slots[s].guard_state == static_cast<uint8_t>(uwb_proto::GuardState::HardRepel)) {
                        logEvent(now_ms, 3, last_safety_.slots[s].target_node, last_safety_.slots[s].min_peer_cm);
                    }
                }
            }
            if (last_safety_.swarm_cmd == static_cast<uint8_t>(uwb_proto::SwarmCmd::EstopHold)) {
                logEvent(now_ms, 5, 5, 0.0f);
            }
        }
    }

    const SwarmEvent* ringData() const { return ring_; }
    size_t ringCount() const { return ring_count_; }
    size_t ringStartIdx() const { return (ring_count_ < 32U) ? 0U : ring_head_; }

    const uwb_proto::SwarmPlanPkt* freshPlan(uint32_t now_ms) const {
        return (has_plan_ && (now_ms - last_plan_rx_ms_ <= PLAN_STALE_MS)) ? &last_plan_ : nullptr;
    }

    const uwb_proto::SwarmSafetyPkt* freshSafety(uint32_t now_ms) const {
        return (has_safety_ && (now_ms - last_safety_rx_ms_ <= PLAN_STALE_MS)) ? &last_safety_ : nullptr;
    }

    const DroneTrack& track(int idx) const { return drones_[idx]; }

private:
    void logEvent(uint32_t now_ms, uint8_t code, uint8_t node, float val_cm) {
        if (ring_count_ > 0) {
            const size_t prev = (ring_head_ + 31U) % 32U;
            if (ring_[prev].code == code && ring_[prev].node == node && (now_ms - ring_[prev].ms < 1000U)) {
                return;
            }
        }
        SwarmEvent ev{};
        ev.ms = now_ms;
        ev.code = code;
        ev.node = node;
        ev.val_cm = val_cm;
        ring_[ring_head_] = ev;
        ring_head_ = (ring_head_ + 1U) % 32U;
        if (ring_count_ < 32U) ++ring_count_;
    }

    DroneTrack drones_[4]{};
    bool has_plan_ = false;
    uint32_t last_plan_rx_ms_ = 0;
    uint32_t last_primary_plan_ms_ = 0;
    uwb_proto::SwarmPlanPkt last_plan_{};

    bool has_safety_ = false;
    uint32_t last_safety_rx_ms_ = 0;
    uint32_t last_primary_safety_ms_ = 0;
    uwb_proto::SwarmSafetyPkt last_safety_{};

    uint8_t prev_swarm_cmd_ = static_cast<uint8_t>(uwb_proto::SwarmCmd::Off);
    SwarmEvent ring_[32]{};
    size_t ring_head_ = 0;
    size_t ring_count_ = 0;
    bool prev_plan_failover_ = false;
    bool prev_safety_failover_ = false;
    bool prev_leader_stale_ = false;
};

} // namespace swarm_edge
