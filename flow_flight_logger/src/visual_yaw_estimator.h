#pragma once

#include <math.h>
#include <stdint.h>

#include "camera_optical_flow.h"

enum class VisualYawState : uint8_t {
    Uninitialized = 0,
    Tracking = 1,
    Degraded = 2,
    Lost = 3,
};

struct VisualYawConfig {
    float yaw_sign = -1.0f;
    uint8_t kf_check_interval = 3;
    float kf_trigger_edge_px = 3.2f;
    float kf_hop_rot_rad = 0.095f;
    float kf_hop_shift_work_px = 4.2f;
    uint8_t recovery_confirm_frames = 3;
    uint64_t degraded_timeout_us = 350000ULL;
    uint64_t blackout_reset_us = 1000000ULL;
    float min_sigma_rad = 0.025f;
    float max_sigma_rad = 0.45f;
    float trans_coupling_gain = 0.015f;
};

struct VisualYawInput {
    uint64_t stamp_us{};
    uint32_t dt_us{};
    bool frame_ok{};
    bool has_anchor{};
    CameraFlowResult ff{};
    bool kf_attempted{};
    CameraFlowResult kf{};
    bool fc_yaw_valid{};
    float fc_yaw_rad{};
};

struct VisualYawOutput {
    bool send_vpe{};
    bool set_anchor{};
    bool clear_anchor{};
    bool kf_accepted{};
    bool kf_hopped{};
    VisualYawState state{VisualYawState::Uninitialized};
    uint8_t health_flags{};
    uint8_t quality{};
    uint8_t reset_counter{};
    float yaw_rad{};
    float ff_yaw_rad{};
    float kf_yaw_rad{};
    float yaw_sigma_rad{};
    float yaw_var_rad2{};
    uint32_t good_frames{};
    uint32_t kf_good_count{};
    uint32_t kf_hop_count{};
};

class VisualYawEstimator {
public:
    explicit VisualYawEstimator(const VisualYawConfig &cfg = {}) : cfg_(cfg) {}

    void reset(bool increment_counter = false) {
        state_ = VisualYawState::Uninitialized;
        yaw_rad_ = 0.0f;
        ff_yaw_rad_ = 0.0f;
        kf_yaw_rad_ = 0.0f;
        anchor_yaw_rad_ = 0.0f;
        cum_dx_work_ = 0.0f;
        cum_dy_work_ = 0.0f;
        cum_rot_rad_ = 0.0f;
        drift_var_rad2_ = cfg_.min_sigma_rad * cfg_.min_sigma_rad;
        confirm_streak_ = 0;
        frames_since_kf_ = 0;
        kf_fail_streak_ = 0;
        outage_start_us_ = 0;
        if (increment_counter) {
            reset_counter_ = (reset_counter_ == 255U)
                ? 1U
                : static_cast<uint8_t>(reset_counter_ + 1U);
        } else {
            reset_counter_ = 0;
        }
    }

    bool shouldMatchKeyframe(bool has_anchor, const CameraFlowResult &ff,
                             float &pred_dx_work, float &pred_dy_work,
                             float &pred_rot_rad) const {
        if (state_ != VisualYawState::Tracking && state_ != VisualYawState::Degraded) {
            pred_dx_work = 0.0f;
            pred_dy_work = 0.0f;
            pred_rot_rad = 0.0f;
            return false;
        }
        composeWithFrame(ff, pred_dx_work, pred_dy_work, pred_rot_rad);
        if (!has_anchor || !ff.rot_valid) {
            return false;
        }
        const float edge_shift = hypotf(pred_dx_work, pred_dy_work) +
                                 48.0f * fabsf(pred_rot_rad);
        return (frames_since_kf_ + 1U >= cfg_.kf_check_interval) ||
               (edge_shift >= cfg_.kf_trigger_edge_px);
    }

    VisualYawOutput update(const VisualYawInput &in) {
        VisualYawOutput out{};
        out.health_flags = in.ff.health_flags;
        out.quality = in.ff.quality;
        out.reset_counter = reset_counter_;
        out.yaw_rad = yaw_rad_;
        out.ff_yaw_rad = ff_yaw_rad_;
        out.kf_yaw_rad = kf_yaw_rad_;
        out.yaw_sigma_rad = cfg_.max_sigma_rad;
        out.yaw_var_rad2 = cfg_.max_sigma_rad * cfg_.max_sigma_rad;
        out.good_frames = good_frames_;
        out.kf_good_count = kf_good_count_;
        out.kf_hop_count = kf_hop_count_;

        if (!in.frame_ok || !in.ff.rot_valid) {
            confirm_streak_ = 0;
            if (state_ == VisualYawState::Tracking) {
                state_ = VisualYawState::Degraded;
                outage_start_us_ = in.stamp_us;
            } else if (state_ == VisualYawState::Degraded &&
                       in.stamp_us >= outage_start_us_ &&
                       (in.stamp_us - outage_start_us_) >= cfg_.degraded_timeout_us) {
                state_ = VisualYawState::Lost;
                cum_dx_work_ = 0.0f;
                cum_dy_work_ = 0.0f;
                cum_rot_rad_ = 0.0f;
                out.clear_anchor = true;
            }
            out.state = state_;
            out.send_vpe = false;
            return out;
        }

        // Initial lock or recovery from Lost requires consecutive valid frames.
        if (state_ == VisualYawState::Uninitialized || state_ == VisualYawState::Lost) {
            if (confirm_streak_ < 255U) ++confirm_streak_;
            if (confirm_streak_ < cfg_.recovery_confirm_frames) {
                out.state = state_;
                out.send_vpe = false;
                return out;
            }
            const float prev_yaw = yaw_rad_;
            const bool was_lost = (state_ == VisualYawState::Lost);
            if (reset_counter_ == 0U) {
                reset_counter_ = 1U;
                const float seed = in.fc_yaw_valid ? wrapPi(in.fc_yaw_rad) : 0.0f;
                yaw_rad_ = seed;
                ff_yaw_rad_ = seed;
                kf_yaw_rad_ = seed;
            } else if (was_lost) {
                const float seed = in.fc_yaw_valid ? wrapPi(in.fc_yaw_rad) : yaw_rad_;
                const bool blackout_long = (in.stamp_us >= outage_start_us_) &&
                                           ((in.stamp_us - outage_start_us_) >= cfg_.blackout_reset_us);
                const bool yaw_diverged = in.fc_yaw_valid && (fabsf(wrapPi(seed - prev_yaw)) > 0.12f);
                if (in.fc_yaw_valid) {
                    yaw_rad_ = seed;
                    ff_yaw_rad_ = seed;
                    kf_yaw_rad_ = seed;
                }
                if (blackout_long || yaw_diverged) {
                    reset_counter_ = (reset_counter_ == 255U)
                        ? 1U
                        : static_cast<uint8_t>(reset_counter_ + 1U);
                }
            }
            state_ = VisualYawState::Tracking;
            anchor_yaw_rad_ = yaw_rad_;
            kf_yaw_rad_ = yaw_rad_;
            drift_var_rad2_ = cfg_.min_sigma_rad * cfg_.min_sigma_rad;
            cum_dx_work_ = 0.0f;
            cum_dy_work_ = 0.0f;
            cum_rot_rad_ = 0.0f;
            frames_since_kf_ = 0;
            kf_fail_streak_ = 0;
            ++good_frames_;
            out.set_anchor = true;
            out.state = state_;
            out.reset_counter = reset_counter_;
            out.yaw_rad = yaw_rad_;
            out.ff_yaw_rad = ff_yaw_rad_;
            out.kf_yaw_rad = kf_yaw_rad_;
            out.yaw_sigma_rad = clampf(cfg_.min_sigma_rad, cfg_.min_sigma_rad, cfg_.max_sigma_rad);
            out.yaw_var_rad2 = out.yaw_sigma_rad * out.yaw_sigma_rad;
            out.good_frames = good_frames_;
            out.send_vpe = true;
            return out;
        }

        // Recovering from short Degraded state or continuing Tracking.
        state_ = VisualYawState::Tracking;
        ++good_frames_;

        // Path A: frame-to-frame rotation integration.
        const float d_yaw_ff = cfg_.yaw_sign * in.ff.rotation_rad;
        ff_yaw_rad_ = wrapPi(ff_yaw_rad_ + d_yaw_ff);
        yaw_rad_ = wrapPi(yaw_rad_ + d_yaw_ff);

        float next_dx = 0.0f;
        float next_dy = 0.0f;
        float next_rot = 0.0f;
        composeWithFrame(in.ff, next_dx, next_dy, next_rot);
        cum_dx_work_ = next_dx;
        cum_dy_work_ = next_dy;
        cum_rot_rad_ = next_rot;

        const float step_sigma = fmaxf(in.ff.rot_sigma_rad, 0.002f);
        const float trans_work = hypotf(in.ff.dx_work_px, in.ff.dy_work_px);
        const float trans_penalty = cfg_.trans_coupling_gain *
            (trans_work / fmaxf(in.ff.centroid_spread_px, 12.0f));
        drift_var_rad2_ = fminf(
            cfg_.max_sigma_rad * cfg_.max_sigma_rad,
            drift_var_rad2_ + step_sigma * step_sigma + trans_penalty * trans_penalty);

        if (!in.has_anchor) {
            anchor_yaw_rad_ = yaw_rad_;
            cum_dx_work_ = 0.0f;
            cum_dy_work_ = 0.0f;
            cum_rot_rad_ = 0.0f;
            frames_since_kf_ = 0;
            kf_fail_streak_ = 0;
            out.set_anchor = true;
        } else if (in.kf_attempted) {
            // Path B: keyframe-anchored drift correction.
            frames_since_kf_ = 0;
            bool kf_ok = in.kf.rot_valid &&
                         in.kf.boundary_fraction < 0.35f &&
                         fabsf(in.kf.rotation_rad) < 0.25f;
            if (kf_ok) {
                const float kf_yaw = wrapPi(anchor_yaw_rad_ + cfg_.yaw_sign * in.kf.rotation_rad);
                const float kf_sigma = fmaxf(in.kf.rot_sigma_rad, 0.004f);
                const float kf_var = kf_sigma * kf_sigma;
                const float innov = wrapPi(kf_yaw - yaw_rad_);
                const float gate = clampf(
                    3.5f * sqrtf(drift_var_rad2_ + kf_var + 0.0004f),
                    0.05f, 0.22f);
                if (fabsf(innov) <= gate) {
                    const float gain = clampf(
                        (drift_var_rad2_ + 0.65f * kf_var) / (drift_var_rad2_ + kf_var),
                        0.45f, 0.90f);
                    yaw_rad_ = wrapPi(yaw_rad_ + gain * innov);
                    kf_yaw_rad_ = kf_yaw;
                    drift_var_rad2_ = fmaxf(
                        0.0001f,
                        (1.0f - gain) * drift_var_rad2_ + gain * gain * kf_var * 0.25f);
                    kf_fail_streak_ = 0;
                    ++kf_good_count_;
                    out.kf_accepted = true;

                    const float kf_shift = hypotf(in.kf.dx_work_px, in.kf.dy_work_px);
                    if (fabsf(in.kf.rotation_rad) >= cfg_.kf_hop_rot_rad ||
                        kf_shift >= cfg_.kf_hop_shift_work_px ||
                        in.kf.boundary_fraction >= 0.15f ||
                        in.kf.inliers < 8U ||
                        in.kf.residual_px > 24.0f) {
                        anchor_yaw_rad_ = kf_yaw;
                        cum_dx_work_ = 0.0f;
                        cum_dy_work_ = 0.0f;
                        cum_rot_rad_ = 0.0f;
                        out.set_anchor = true;
                        out.kf_hopped = true;
                        ++kf_hop_count_;
                    }
                } else {
                    kf_ok = false;
                }
            }
            if (!kf_ok) {
                ++kf_fail_streak_;
                const float edge_shift = hypotf(cum_dx_work_, cum_dy_work_) +
                                         48.0f * fabsf(cum_rot_rad_);
                if (edge_shift >= 4.5f || kf_fail_streak_ >= 2U) {
                    anchor_yaw_rad_ = yaw_rad_;
                    cum_dx_work_ = 0.0f;
                    cum_dy_work_ = 0.0f;
                    cum_rot_rad_ = 0.0f;
                    drift_var_rad2_ = fminf(
                        cfg_.max_sigma_rad * cfg_.max_sigma_rad,
                        drift_var_rad2_ + 0.015f * 0.015f);
                    kf_fail_streak_ = 0;
                    out.set_anchor = true;
                    out.kf_hopped = true;
                    ++kf_hop_count_;
                }
            }
        } else {
            if (frames_since_kf_ < 255U) ++frames_since_kf_;
        }

        const float qual_pen = (in.ff.quality < 140U)
            ? (140.0f / static_cast<float>(in.ff.quality > 30U ? in.ff.quality : 30U))
            : 1.0f;
        const float iso_pen = (in.ff.geometry_isotropy < 0.35f)
            ? (0.35f / fmaxf(in.ff.geometry_isotropy, 0.12f))
            : 1.0f;
        const float res_pen = (in.ff.geo_residual_px > 0.25f)
            ? (in.ff.geo_residual_px / 0.25f)
            : 1.0f;
        const float sharp_pen = (in.ff.sharpness > 0.0f && in.ff.sharpness < 2.0f)
            ? (2.0f / fmaxf(in.ff.sharpness, 0.85f))
            : 1.0f;
        const float meas_var = (cfg_.min_sigma_rad * cfg_.min_sigma_rad) *
                               qual_pen * iso_pen * res_pen * sharp_pen;
        const float raw_sigma = sqrtf(
            meas_var +
            drift_var_rad2_ +
            in.ff.rot_sigma_rad * in.ff.rot_sigma_rad +
            trans_penalty * trans_penalty);

        out.yaw_sigma_rad = clampf(raw_sigma, cfg_.min_sigma_rad, cfg_.max_sigma_rad);
        out.yaw_var_rad2 = out.yaw_sigma_rad * out.yaw_sigma_rad;
        out.state = state_;
        out.reset_counter = reset_counter_;
        out.yaw_rad = yaw_rad_;
        out.ff_yaw_rad = ff_yaw_rad_;
        out.kf_yaw_rad = kf_yaw_rad_;
        out.good_frames = good_frames_;
        out.kf_good_count = kf_good_count_;
        out.kf_hop_count = kf_hop_count_;
        out.send_vpe = true;
        return out;
    }

    VisualYawState state() const { return state_; }
    float yawRad() const { return yaw_rad_; }
    uint8_t resetCounter() const { return reset_counter_; }

    static const char *stateName(VisualYawState state) {
        switch (state) {
        case VisualYawState::Tracking: return "tracking";
        case VisualYawState::Degraded: return "degraded";
        case VisualYawState::Lost: return "lost";
        default: return "uninit";
        }
    }

    static const char *healthReason(uint8_t flags, VisualYawState state) {
        if (flags & flow_health::kTooDark) return "too_dark";
        if (flags & flow_health::kTooBright) return "too_bright";
        if (flags & flow_health::kLowContrast) return "low_contrast";
        if (flags & flow_health::kBlurry) return "blurry";
        if (flags & flow_health::kLowFeatures) return "low_features";
        if (flags & flow_health::kPoorGeometry) return "poor_geometry";
        if (flags & flow_health::kHighResidual) return "high_residual";
        if (state == VisualYawState::Degraded) return "degraded";
        if (state == VisualYawState::Lost) return "lost";
        if (state == VisualYawState::Uninitialized) return "uninit";
        return "ok";
    }

private:
    static constexpr float kPi = 3.14159265358979323846f;

    static float wrapPi(float a) {
        while (a > kPi) a -= 2.0f * kPi;
        while (a < -kPi) a += 2.0f * kPi;
        return a;
    }

    static float clampf(float v, float lo, float hi) {
        return v < lo ? lo : (v > hi ? hi : v);
    }

    void composeWithFrame(const CameraFlowResult &ff,
                          float &out_dx, float &out_dy, float &out_rot) const {
        const float c = cosf(ff.rotation_rad);
        const float s = sinf(ff.rotation_rad);
        out_dx = c * cum_dx_work_ - s * cum_dy_work_ + ff.dx_work_px;
        out_dy = s * cum_dx_work_ + c * cum_dy_work_ + ff.dy_work_px;
        out_rot = cum_rot_rad_ + ff.rotation_rad;
    }

    VisualYawConfig cfg_{};
    VisualYawState state_{VisualYawState::Uninitialized};
    float yaw_rad_{0.0f};
    float ff_yaw_rad_{0.0f};
    float kf_yaw_rad_{0.0f};
    float anchor_yaw_rad_{0.0f};
    float cum_dx_work_{0.0f};
    float cum_dy_work_{0.0f};
    float cum_rot_rad_{0.0f};
    float drift_var_rad2_{0.025f * 0.025f};
    uint8_t confirm_streak_{0};
    uint8_t frames_since_kf_{0};
    uint8_t kf_fail_streak_{0};
    uint8_t reset_counter_{0};
    uint64_t outage_start_us_{0};
    uint32_t good_frames_{0};
    uint32_t kf_good_count_{0};
    uint32_t kf_hop_count_{0};
};
