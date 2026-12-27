#pragma once

#include <cmath>
#include <cstdint>

// Single link. Units are metres, seconds and dB. USB arrival times never enter the filter.
class RangeFilter {
    struct Sample { float d, variance; uint32_t ms; };
    static constexpr float maxSpeed = 2.5f;
    static constexpr uint32_t maxGapMs = 500;
    Sample window[3]{}, candidates[2]{};
    unsigned count = 0, candidateCount = 0;
    bool tracking = false;
    uint32_t filterMs = 0;
    float d = 0, v = 0, p00 = 0, p01 = 0, p11 = 0;

    static bool plausible(const Sample& prev, const Sample& next) {
        const uint32_t dt = next.ms - prev.ms;
        return dt > 0 && dt <= maxGapMs &&
               std::fabs(next.d - prev.d) <= 0.15f + maxSpeed * (dt * 0.001f);
    }

public:
    // Returns nullptr for a measurement update, otherwise the diagnostic reason.
    const char* update(float metres, float deltaDb, uint32_t ms, float& filtered, float& speed) {
        if (!std::isfinite(metres) || metres <= 0.00001f || metres >= 250.0f ||
            !std::isfinite(deltaDb) || deltaDb >= 10.0f) {
            candidateCount = 0;
            if (!std::isfinite(deltaDb)) return "rf_invalid";
            return deltaDb >= 10.0f ? "nlos" : "range_invalid";
        }
        const float sigma = deltaDb < 6.0f ? 0.04f : 0.12f;
        const Sample sample{metres, sigma * sigma, ms};
        if (count) {
            const Sample& last = window[count - 1];
            const uint32_t elapsed = ms - last.ms;
            if (!elapsed || elapsed >= 0x80000000u) return "time_order";
            if (elapsed > maxGapMs) {
                *this = RangeFilter{};
            } else if (!plausible(last, sample)) {
                // Require three consecutive, mutually consistent LOS samples to reacquire.
                if (deltaDb >= 6.0f) {
                    candidateCount = 0;
                    return "jump";
                }
                if (candidateCount && !plausible(candidates[candidateCount - 1], sample)) candidateCount = 0;
                if (candidateCount < 2) {
                    candidates[candidateCount++] = sample;
                    return "jump";
                }
                window[0] = candidates[0];
                window[1] = candidates[1];
                count = 2;
                tracking = false;
            }
        }
        candidateCount = 0;
        if (count == 3) {
            window[0] = window[1];
            window[1] = window[2];
            count = 2;
        }
        window[count++] = sample;
        if (count < 3) return "warming";

        const auto& a = window[0];
        const auto& b = window[1];
        const auto& c = window[2];
        const float z = std::fmax(std::fmin(a.d, b.d), std::fmin(std::fmax(a.d, b.d), c.d));
        const float r = std::fmax(a.variance, std::fmax(b.variance, c.variance));
        // A causal median represents the middle epoch on monotone motion.
        // Update there, then project to the current measurement timestamp.
        if (!tracking) {
            tracking = true;
            d = z;
            v = 0;
            p00 = r;
            p01 = 0;
            p11 = maxSpeed * maxSpeed;
        } else {
            const float dt = (b.ms - filterMs) * 0.001f;
            const float h = 0.5f * dt * dt;
            // A quiet process model limits stationary jitter. A median innovation
            // larger than three standard deviations admits a change of velocity.
            const float predicted = d + dt * v;
            const float residual = z - predicted;
            const float projectedVariance = p00 + 2 * dt * p01 + dt * dt * p11;
            if (residual * residual > 9 * (projectedVariance + r)) p11 = std::fmax(p11, 1.0f);
            constexpr float accelerationVariance = 0.0004f;  // (m/s^2)^2
            const float a00 = p00 + 2 * dt * p01 + dt * dt * p11 + h * h * accelerationVariance;
            const float a01 = p01 + dt * p11 + h * dt * accelerationVariance;
            const float a11 = p11 + dt * dt * accelerationVariance;
            const float invS = 1.0f / (a00 + r);
            d = predicted + a00 * invS * residual;
            v += a01 * invS * residual;
            p00 = r * a00 * invS;
            p01 = r * a01 * invS;
            p11 = a11 - a01 * a01 * invS;
        }
        filterMs = b.ms;
        // The newest sample can contradict a forward projection at a turn.
        // In that case keep the median-based estimate until the next update.
        const float change = c.d - b.d;
        const bool reversing = change * v < 0 && change * change > 6.25f * (b.variance + c.variance);
        const float projection = reversing ? 0.0f : v * ((ms - b.ms) * 0.001f);
        filtered = std::fmax(0.0f, d + projection);
        speed = v;
        return nullptr;
    }
};
