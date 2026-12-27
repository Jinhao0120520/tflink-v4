#pragma once

#include <cmath>
#include <limits>
#include "espnow_protocol.h"

namespace uwb_pos {

// A sends Hello every 250 ms and broadcasts the completed map every second.
// A session is immutable after lock. Node uptimes and local arrival times are
// different clocks; only differences within the same clock are compared.
class GroundFieldSession {
public:
    static constexpr uint32_t helloTimeoutMs = 2000;
    static constexpr uint32_t lockTimeoutMs = 3500;
    static constexpr uint32_t rangeMaxAgeMs = 450;

    void observe(const uwb_proto::HelloPkt& p, uint32_t received, uint32_t now) {
        using State = uwb_proto::AnchorState;
        if (!p.session_id || now - received > helloTimeoutMs ||
            p.state > static_cast<uint8_t>(State::Locked)) return;
        const auto state = static_cast<State>(p.state);
        if (p.hdr.src_node >= 2 && p.hdr.src_node <= 4) {
            if (!hasLock_) return;
            // Peers learn the session from A. Their Hellos may corroborate a map
            // already acquired from A but cannot supply coordinates or start one.
            Peer& peer = peers_[p.hdr.src_node - 2];
            if (p.session_id != session_ || !p.chip_ok || state != State::Locked) {
                peer = {};
            } else if (!peer.seen || static_cast<int32_t>(p.uptime_ms - peer.uptime) > 0) {
                peer = {true, p.uptime_ms, received};
            }
            return;
        }
        if (p.hdr.src_node != 1) return;
        if (session_ != p.session_id) {
            for (uint32_t id : retired_) {
                if (id == p.session_id) return;
            }
            if (session_) {
                retired_[retireIndex_] = session_;
                retireIndex_ = (retireIndex_ + 1U) % (sizeof(retired_) / sizeof(retired_[0]));
            }
            session_ = p.session_id;
            state_ = state;
            lockedHellos_ = 0;
            forgetLock();
        } else {
            if (static_cast<int32_t>(p.uptime_ms - uptime_) <= 0 || state < state_) return;
            if (received - helloRx_ > helloTimeoutMs) {
                lockedHellos_ = 0;
            }
        }
        state_ = state;
        uptime_ = p.uptime_ms;
        helloRx_ = received;
        if (!p.chip_ok || state != State::Locked) {
            lockedHellos_ = 0;
            forgetLock();
        } else if (lockedHellos_ < 2) {
            ++lockedHellos_;
        }
    }

    bool accept(const uwb_proto::GeometryLockPkt& p, uint32_t received, uint32_t now) {
        if (p.hdr.src_node != 1 || p.coordinator_id != 1 || !p.session_id ||
            p.session_id != session_ || p.locked != 1 || p.anchor_count != 4 ||
            p.valid_mask != 0x0F || lockedHellos_ != 2 || now - helloRx_ > helloTimeoutMs ||
            now - received > helloTimeoutMs || !validGeometry(p)) return false;
        if (!hasLock_) firstLockRx_ = received;
        hasLock_ = true;
        lockRx_ = received;
        return true;
    }

    bool current(uint32_t now) const {
        if (!hasLock_) return false;
        if (lockedHellos_ == 2 && now - helloRx_ <= helloTimeoutMs && now - lockRx_ <= lockTimeoutMs) return true;
        for (const Peer& peer : peers_) {
            if (!peer.seen || now - peer.received > helloTimeoutMs) return false;
        }
        return true;
    }

    bool rangeFromMap(uint32_t sample, uint32_t now) const {
        const uint32_t age = now - sample;
        return current(now) && sample != 0 && age <= rangeMaxAgeMs &&
               (now - firstLockRx_ > rangeMaxAgeMs || static_cast<int32_t>(sample - firstLockRx_) > 0);
    }

    // A session of zero explicitly labels raw radio diagnostics. Once a row
    // carries a field session, its slants must come from after that map's lock.
    float diagnosticRange(float cm, uint32_t sample, uint32_t now, uint32_t rowSession) const {
        if (std::isfinite(cm) && sample && now - sample <= rangeMaxAgeMs &&
            (!rowSession || (rowSession == session_ && rangeFromMap(sample, now)))) return cm;
        return std::numeric_limits<float>::quiet_NaN();
    }

    void forgetLock() {
        hasLock_ = false;
        for (Peer& peer : peers_) peer = {};
    }

private:
    static bool validGeometry(const uwb_proto::GeometryLockPkt& p) {
        // These are the coordinator's final solve4 residual gates in centimetres.
        if (!(p.closure_err_cm >= 0 && p.closure_err_cm <= 8.0f &&
              p.rms_err_cm >= 0 && p.rms_err_cm <= 5.0f)) return false;
        for (unsigned i = 0; i < 4; ++i) {
            if (!std::isfinite(p.x_cm[i]) || !std::isfinite(p.y_cm[i]) ||
                !std::isfinite(p.z_cm[i])) return false;
            for (unsigned j = 0; j < i; ++j) {
                if (p.x_cm[i] == p.x_cm[j] && p.y_cm[i] == p.y_cm[j] &&
                    p.z_cm[i] == p.z_cm[j]) return false;
            }
        }
        // ABD must span a horizontal triangle. Scale the roundoff tolerance
        // by the two sides, so the numerical test has no assumed field size.
        const double ax = static_cast<double>(p.x_cm[0]) - p.x_cm[3];
        const double ay = static_cast<double>(p.y_cm[0]) - p.y_cm[3];
        const double bx = static_cast<double>(p.x_cm[1]) - p.x_cm[3];
        const double by = static_cast<double>(p.y_cm[1]) - p.y_cm[3];
        const double sides = std::hypot(ax, ay) * std::hypot(bx, by);
        return std::fabs(ax * by - ay * bx) > std::numeric_limits<float>::epsilon() * sides;
    }

    struct Peer { bool seen; uint32_t uptime; uint32_t received; };
    Peer peers_[3] = {};
    uint32_t session_ = 0, uptime_ = 0, helloRx_ = 0, lockRx_ = 0, firstLockRx_ = 0;
    // A picks a random initial session on reboot. Remember recently abandoned
    // sessions so a delayed Locked Hello and map cannot roll back a relocation.
    uint32_t retired_[8] = {};
    unsigned retireIndex_ = 0;
    uwb_proto::AnchorState state_ = uwb_proto::AnchorState::Discover;
    uint8_t lockedHellos_ = 0;
    bool hasLock_ = false;
};

} // namespace uwb_pos
