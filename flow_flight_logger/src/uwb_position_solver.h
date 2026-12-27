#pragma once

#include <cmath>
#include <cstdint>

namespace uwb_pos {

struct AnchorGeometry {
    bool locked = false;
    uint32_t session_id = 0;
    uint8_t anchor_count = 0; // 3 or 4
    uint8_t valid_mask = 0;   // bit 0=A .. bit 3=D
    float x_cm[4] = {};
    float y_cm[4] = {};
    float z_cm[4] = {};
    float closure_err_cm = 0.0f;
    float rms_err_cm = 0.0f;
};

struct RawSolve {
    bool valid = false;
    uint8_t used_mask = 0;
    uint8_t used_count = 0;
    float x_cm = 0.0f;
    float y_cm = 0.0f;
    float z_cm = 0.0f;
    float rms_cm = 0.0f;
    float hdop = 0.0f;
};

struct PositionFix {
    bool valid = false;
    bool outlier_dropped = false;
    uint8_t used_mask = 0;
    uint8_t used_count = 0;
    int8_t dropped_idx = -1;
    float raw_x_cm = 0.0f;
    float raw_y_cm = 0.0f;
    float raw_z_cm = 0.0f;
    float filt_x_cm = 0.0f;
    float filt_y_cm = 0.0f;
    float filt_z_cm = 0.0f;
    float rms_cm = 0.0f;
    float hdop = 0.0f;
    uint32_t jump_rejects = 0;
};

namespace detail {

inline double slantCost(const AnchorGeometry& geo, const float ranges_cm[4],
                        const int idx[4], int n, double x, double y, double z) {
    double sumSq = 0.0;
    for (int k = 0; k < n; ++k) {
        const int a = idx[k];
        const double dx = x - static_cast<double>(geo.x_cm[a]);
        const double dy = y - static_cast<double>(geo.y_cm[a]);
        const double dz = z - static_cast<double>(geo.z_cm[a]);
        const double d = std::sqrt(dx * dx + dy * dy + dz * dz);
        const double e = d - static_cast<double>(ranges_cm[a]);
        sumSq += e * e;
    }
    return sumSq;
}

} // namespace detail

inline RawSolve solve2D(const AnchorGeometry& geo, const float ranges_cm[4],
                        uint8_t range_mask, float z_est_cm,
                        bool has_warm, float warm_x, float warm_y) {
    RawSolve out{};
    if (!geo.locked) return out;

    int idx[4]{};
    int n = 0;
    uint8_t activeMask = 0;
    for (int i = 0; i < 4; ++i) {
        const uint8_t bit = static_cast<uint8_t>(1U << i);
        if ((geo.valid_mask & range_mask & bit) == 0) continue;
        if (!std::isfinite(ranges_cm[i]) || ranges_cm[i] < 15.0f || ranges_cm[i] > 3000.0f) continue;
        if (!std::isfinite(geo.x_cm[i]) || !std::isfinite(geo.y_cm[i]) || !std::isfinite(geo.z_cm[i])) continue;
        idx[n++] = i;
        activeMask |= bit;
    }
    out.used_mask = activeMask;
    out.used_count = static_cast<uint8_t>(n);
    if (n < 3) return out;

    double z = static_cast<double>(std::isfinite(z_est_cm) ? z_est_cm : 55.0f);
    if (z < 0.0) z = 0.0;
    if (z > 600.0) z = 600.0;
    out.z_cm = static_cast<float>(z);

    // Closed-form 2D linear least-squares seed using idx[0] as reference anchor
    const int i0 = idx[0];
    const double x0 = geo.x_cm[i0];
    const double y0 = geo.y_cm[i0];
    const double dz0 = z - static_cast<double>(geo.z_cm[i0]);
    const double r0 = ranges_cm[i0];

    double m00 = 0.0, m01 = 0.0, m11 = 0.0, rhs0 = 0.0, rhs1 = 0.0;
    double cx = x0, cy = y0;
    for (int k = 1; k < n; ++k) {
        const int ik = idx[k];
        const double xk = geo.x_cm[ik];
        const double yk = geo.y_cm[ik];
        const double dzk = z - static_cast<double>(geo.z_cm[ik]);
        const double rk = ranges_cm[ik];
        cx += xk;
        cy += yk;

        const double ax = 2.0 * (xk - x0);
        const double ay = 2.0 * (yk - y0);
        const double b = (r0 * r0 - rk * rk) - (dz0 * dz0) + (dzk * dzk) +
                         (xk * xk - x0 * x0) + (yk * yk - y0 * y0);

        m00 += ax * ax;
        m01 += ax * ay;
        m11 += ay * ay;
        rhs0 += ax * b;
        rhs1 += ay * b;
    }

    double x = cx / static_cast<double>(n);
    double y = cy / static_cast<double>(n);
    const double mdet = m00 * m11 - m01 * m01;
    if (std::fabs(mdet) > 1e-3) {
        const double sx = (m11 * rhs0 - m01 * rhs1) / mdet;
        const double sy = (-m01 * rhs0 + m00 * rhs1) / mdet;
        if (std::isfinite(sx) && std::isfinite(sy)) {
            x = sx;
            y = sy;
        }
    }

    if (has_warm && std::isfinite(warm_x) && std::isfinite(warm_y)) {
        const double wx = static_cast<double>(warm_x);
        const double wy = static_cast<double>(warm_y);
        if (detail::slantCost(geo, ranges_cm, idx, n, wx, wy, z) <
            detail::slantCost(geo, ranges_cm, idx, n, x, y, z)) {
            x = wx;
            y = wy;
        }
    }

    // Damped 2D Gauss-Newton refinement against full 3D slant ranges
    for (int iter = 0; iter < 12; ++iter) {
        double h00 = 1e-4, h01 = 0.0, h11 = 1e-4;
        double g0 = 0.0, g1 = 0.0;
        for (int k = 0; k < n; ++k) {
            const int ik = idx[k];
            const double dx = x - static_cast<double>(geo.x_cm[ik]);
            const double dy = y - static_cast<double>(geo.y_cm[ik]);
            const double dz = z - static_cast<double>(geo.z_cm[ik]);
            const double d = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (d < 1e-3) continue;
            const double jx = dx / d;
            const double jy = dy / d;
            const double err = static_cast<double>(ranges_cm[ik]) - d;
            h00 += jx * jx;
            h01 += jx * jy;
            h11 += jy * jy;
            g0 += jx * err;
            g1 += jy * err;
        }
        const double det = h00 * h11 - h01 * h01;
        if (!(det > 1e-8)) break;
        double stepX = (h11 * g0 - h01 * g1) / det;
        double stepY = (-h01 * g0 + h00 * g1) / det;
        const double stepNorm = std::hypot(stepX, stepY);
        if (!std::isfinite(stepNorm)) break;
        if (stepNorm > 150.0) {
            const double scale = 150.0 / stepNorm;
            stepX *= scale;
            stepY *= scale;
        }
        x += stepX;
        y += stepY;
        if (stepNorm < 1e-3) break;
    }

    // Evaluate final residuals & undamped horizontal DOP
    double sumSq = 0.0;
    double h00 = 0.0, h01 = 0.0, h11 = 0.0;
    for (int k = 0; k < n; ++k) {
        const int ik = idx[k];
        const double dx = x - static_cast<double>(geo.x_cm[ik]);
        const double dy = y - static_cast<double>(geo.y_cm[ik]);
        const double dz = z - static_cast<double>(geo.z_cm[ik]);
        const double d = std::sqrt(dx * dx + dy * dy + dz * dz);
        const double err = d - static_cast<double>(ranges_cm[ik]);
        sumSq += err * err;
        if (d >= 1e-3) {
            const double jx = dx / d;
            const double jy = dy / d;
            h00 += jx * jx;
            h01 += jx * jy;
            h11 += jy * jy;
        }
    }

    const double det = h00 * h11 - h01 * h01;
    out.x_cm = static_cast<float>(x);
    out.y_cm = static_cast<float>(y);
    out.rms_cm = static_cast<float>(std::sqrt(sumSq / static_cast<double>(n)));
    if (!(det > 1e-4) || !std::isfinite(det)) {
        out.hdop = 99.0f;
        return out;
    }
    out.hdop = static_cast<float>(std::sqrt((h00 + h11) / det));
    out.valid = std::isfinite(out.x_cm) && std::isfinite(out.y_cm) &&
                out.rms_cm <= 18.0f && out.hdop > 0.0f && out.hdop <= 4.5f;
    return out;
}

inline RawSolve solveWithOutlierRejection(const AnchorGeometry& geo,
                                          const float ranges_cm[4],
                                          uint8_t range_mask,
                                          float z_est_cm,
                                          bool has_warm,
                                          float warm_x,
                                          float warm_y,
                                          bool& outlier_dropped,
                                          int8_t& dropped_idx) {
    outlier_dropped = false;
    dropped_idx = -1;

    RawSolve full = solve2D(geo, ranges_cm, range_mask, z_est_cm, has_warm, warm_x, warm_y);
    if (full.used_count == 4 && (!full.valid || full.rms_cm > 8.0f)) {
        RawSolve best3{};
        int8_t bestDrop = -1;
        for (int k = 0; k < 4; ++k) {
            const uint8_t subMask = static_cast<uint8_t>(full.used_mask & ~(1U << k));
            RawSolve cand = solve2D(geo, ranges_cm, subMask, z_est_cm, has_warm, warm_x, warm_y);
            if (!cand.valid) continue;
            if (!best3.valid || cand.rms_cm < best3.rms_cm) {
                best3 = cand;
                bestDrop = static_cast<int8_t>(k);
            }
        }
        if (best3.valid && best3.rms_cm <= 6.0f && best3.hdop <= 4.0f &&
            (!full.valid || best3.rms_cm < 0.5f * full.rms_cm)) {
            outlier_dropped = true;
            dropped_idx = bestDrop;
            return best3;
        }
    }
    return full;
}

class PositionTracker {
public:
    void reset() {
        initialized_ = false;
        last_valid_ms_ = 0;
        filt_x_ = 0.0f;
        filt_y_ = 0.0f;
        filt_z_ = 0.0f;
        pending_x_ = 0.0f;
        pending_y_ = 0.0f;
        consec_jumps_ = 0;
        jump_rejects_ = 0;
    }

    PositionFix update(const AnchorGeometry& geo, const float ranges_cm[4],
                       uint8_t range_mask, float z_est_cm, uint32_t now_ms) {
        PositionFix fix{};
        fix.filt_x_cm = filt_x_;
        fix.filt_y_cm = filt_y_;
        fix.filt_z_cm = filt_z_;
        fix.jump_rejects = jump_rejects_;

        bool outlierDropped = false;
        int8_t droppedIdx = -1;
        const bool warmOk = initialized_ && (now_ms - last_valid_ms_ <= 3000U);
        const RawSolve raw = solveWithOutlierRejection(
            geo, ranges_cm, range_mask, z_est_cm,
            warmOk, filt_x_, filt_y_, outlierDropped, droppedIdx
        );
        fix.used_mask = raw.used_mask;
        fix.used_count = raw.used_count;
        fix.outlier_dropped = outlierDropped;
        fix.dropped_idx = droppedIdx;
        fix.raw_x_cm = raw.x_cm;
        fix.raw_y_cm = raw.y_cm;
        fix.raw_z_cm = raw.z_cm;
        fix.rms_cm = raw.rms_cm;
        fix.hdop = raw.hdop;

        if (!raw.valid) {
            return fix;
        }

        const bool freshTrack = initialized_ && (now_ms - last_valid_ms_ <= 2000U);
        bool snapFilter = !initialized_ || (now_ms - last_valid_ms_ > 2000U);
        if (freshTrack) {
            const float jump = std::hypotf(raw.x_cm - filt_x_, raw.y_cm - filt_y_);
            if (jump > 65.0f) {
                if (consec_jumps_ > 0 &&
                    std::hypotf(raw.x_cm - pending_x_, raw.y_cm - pending_y_) < 30.0f) {
                    ++consec_jumps_;
                } else {
                    pending_x_ = raw.x_cm;
                    pending_y_ = raw.y_cm;
                    consec_jumps_ = 1;
                }
                if (consec_jumps_ < 3) {
                    ++jump_rejects_;
                    fix.jump_rejects = jump_rejects_;
                    return fix;
                }
                consec_jumps_ = 0;
                snapFilter = true;
            } else {
                consec_jumps_ = 0;
            }
        } else {
            consec_jumps_ = 0;
        }

        if (snapFilter) {
            filt_x_ = raw.x_cm;
            filt_y_ = raw.y_cm;
            filt_z_ = raw.z_cm;
        } else {
            constexpr float kAlphaXy = 0.38f;
            constexpr float kAlphaZ = 0.25f;
            filt_x_ += kAlphaXy * (raw.x_cm - filt_x_);
            filt_y_ += kAlphaXy * (raw.y_cm - filt_y_);
            filt_z_ += kAlphaZ * (raw.z_cm - filt_z_);
        }
        initialized_ = true;
        last_valid_ms_ = now_ms;

        fix.valid = true;
        fix.filt_x_cm = filt_x_;
        fix.filt_y_cm = filt_y_;
        fix.filt_z_cm = filt_z_;
        fix.jump_rejects = jump_rejects_;
        return fix;
    }

private:
    bool initialized_ = false;
    uint32_t last_valid_ms_ = 0;
    float filt_x_ = 0.0f;
    float filt_y_ = 0.0f;
    float filt_z_ = 0.0f;
    float pending_x_ = 0.0f;
    float pending_y_ = 0.0f;
    uint8_t consec_jumps_ = 0;
    uint32_t jump_rejects_ = 0;
};

// Transforms A_LOCAL_Z_UP (+X = A->B, +Y = Left of A->B, +Z = Up, cm) to ArduPilot LOCAL_NED (m)
inline void localToNed(float x_cm, float y_cm, float z_cm, float field_yaw_deg,
                       float& north_m, float& east_m, float& down_m) {
    constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;
    const float rad = field_yaw_deg * kDegToRad;
    const float c = std::cos(rad);
    const float s = std::sin(rad);
    north_m = 0.01f * (x_cm * c + y_cm * s);
    east_m = 0.01f * (x_cm * s - y_cm * c);
    down_m = -0.01f * z_cm;
}

} // namespace uwb_pos
