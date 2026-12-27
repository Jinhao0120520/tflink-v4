#pragma once

#include <cmath>
#include <cstdint>
#include <cstdio>

class H7PressureObserver {
public:
    static constexpr uint32_t freshMs = 1500;
    static constexpr uint32_t linkMs = 3000;
    static constexpr uint32_t quietMs = 270;

    void heartbeat(uint8_t sysid, uint32_t now) {
        if (!sysid) return;
        if (sysid != system_ || now - heartbeatRx_ > linkMs) {
            *this = H7PressureObserver{};
            system_ = sysid;
            requestTime_ = now;
        }
        if (havePressure_ && now - pressureRx_ > freshMs - sourceLag_) expired_ = true;
        heartbeatRx_ = now;
    }

    // ATTITUDE_QUATERNION and SCALED_PRESSURE use the same H7 boot clock.
    // A reboot can only have started after the last accepted clock sample
    // (allowing for its transport delay). Ignore small or implausible rollbacks.
    void attitudeClock(uint8_t sysid, uint32_t boot, uint32_t now) {
        if (!live(sysid, now)) return;
        if (haveClock_) {
            const int32_t step = static_cast<int32_t>(boot - clockBoot_);
            if (!step) return;
            // Both timers advance at essentially the same rate. A packet from
            // before a reboot may look far in the future on the new clock.
            if (step > 0 && static_cast<int64_t>(step) > static_cast<int64_t>(now-clockRx_) + freshMs) return;
            if (step < 0) {
                const uint32_t sinceClock = now - clockRx_;
                if (step >= -static_cast<int32_t>(linkMs) ||
                    static_cast<uint64_t>(boot) > static_cast<uint64_t>(sinceClock) + freshMs) return;
                const int32_t candidateStep = static_cast<int32_t>(boot - pendingBoot_);
                const uint32_t sinceCandidate = now - pendingRx_;
                const int64_t clockSkew = static_cast<int64_t>(candidateStep) - sinceCandidate;
                if (!pendingClock_ || candidateStep <= 0 ||
                    sinceCandidate == 0 || sinceCandidate > linkMs ||
                    clockSkew < -static_cast<int64_t>(freshMs) || clockSkew > freshMs) {
                    pendingClock_ = true;
                    pendingBoot_ = boot;
                    pendingRx_ = now;
                    return;
                }
                havePressure_ = false;
                retryMs_ = 1000;
                requestTime_ = now;
            }
        }
        haveClock_ = true;
        pendingClock_ = false;
        clockBoot_ = boot;
        clockRx_ = now;
    }

    bool pressure(uint8_t sysid, uint8_t compid, uint32_t boot, float hPa, uint32_t now) {
        if (compid != 1 || !live(sysid, now) || !haveClock_ || pendingClock_ ||
            now - clockRx_ > linkMs || !std::isfinite(hPa) || hPa <= 0) return false;
        const uint32_t predictedBoot = clockBoot_ + (now - clockRx_);
        const int32_t lag = static_cast<int32_t>(predictedBoot - boot);
        if (lag > static_cast<int32_t>(freshMs) || lag < -static_cast<int32_t>(freshMs) ||
            (havePressure_ && static_cast<int32_t>(boot - pressureBoot_) <= 0)) return false;
        pressureBoot_ = boot;
        pressureRx_ = now;
        sourceLag_ = lag > 0 ? static_cast<uint32_t>(lag) : 0;
        hPa_ = hPa;
        havePressure_ = true;
        expired_ = false;
        retryMs_ = quietMs;
        requestTime_ = now;
        return true;
    }

    bool fresh(uint32_t now) const {
        return havePressure_ && !expired_ && !pendingClock_ && live(system_, now) &&
               now - pressureRx_ <= freshMs - sourceLag_;
    }

    // A normal 4–5 Hz stream resets this timer before it expires. Timely
    // responses to a one-shot read allow about four samples per second. A
    // missing response backs off separately from the record's freshness bound.
    bool requestDue(uint32_t now) {
        if (!live(system_, now) || now - requestTime_ < retryMs_) return false;
        requestTime_ = now;
        retryMs_ = retryMs_ < 4000 ? retryMs_ * 2 : 8000;
        return true;
    }

    // A stale sample has no pressure value. Retain its time and age so a log
    // reader can distinguish a dropout from an instrument which never reported.
    void format(uint32_t now, const char* missing, char (&hPa)[20],
                char (&boot)[16], char (&age)[16]) const {
        if (fresh(now)) std::snprintf(hPa, sizeof(hPa), "%.9g", static_cast<double>(hPa_));
        else std::snprintf(hPa, sizeof(hPa), "%s", missing);
        if (havePressure_) {
            std::snprintf(boot, sizeof(boot), "%lu", static_cast<unsigned long>(pressureBoot_));
            std::snprintf(age, sizeof(age), "%lu", static_cast<unsigned long>(now - pressureRx_));
        } else {
            std::snprintf(boot, sizeof(boot), "%s", missing);
            std::snprintf(age, sizeof(age), "%s", missing);
        }
    }

private:
    bool live(uint8_t sysid, uint32_t now) const {
        return sysid && sysid == system_ && now - heartbeatRx_ <= linkMs;
    }
    uint8_t system_ = 0;
    uint32_t heartbeatRx_ = 0;
    bool haveClock_ = false, pendingClock_ = false;
    uint32_t clockBoot_ = 0, clockRx_ = 0, pendingBoot_ = 0, pendingRx_ = 0;
    bool havePressure_ = false, expired_ = false;
    uint32_t pressureBoot_ = 0, pressureRx_ = 0, sourceLag_ = 0;
    float hPa_ = 0;
    uint32_t requestTime_ = 0, retryMs_ = 1000;
};
