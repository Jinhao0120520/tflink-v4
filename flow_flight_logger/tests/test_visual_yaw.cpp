#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "../src/camera_optical_flow.h"
#include "../src/visual_yaw_estimator.h"

namespace {

constexpr uint16_t kW = 160;
constexpr uint16_t kH = 120;
constexpr float kPi = 3.14159265358979323846f;
constexpr float kRadToDeg = 180.0f / kPi;
constexpr float kDegToRad = kPi / 180.0f;
constexpr uint32_t kFrameDtUs = 33333U; // 30 Hz

float wrapDeg(float deg) {
    while (deg > 180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
}

uint32_t nextRng(uint32_t &state) {
    state = state * 1664525U + 1013904223U;
    return state;
}

float randSigned(uint32_t &state) {
    const float u = static_cast<float>(nextRng(state) >> 8) / 16777215.0f;
    return 2.0f * u - 1.0f;
}

uint32_t hashCell(int32_t gx, int32_t gy) {
    uint32_t h = static_cast<uint32_t>(gx) * 374761393U +
                 static_cast<uint32_t>(gy) * 668265263U;
    h = (h ^ (h >> 13)) * 1274126177U;
    return h ^ (h >> 16);
}

// Non-periodic multi-scale corner-rich ground pattern for bilinear sampling.
float sampleGround(float x, float y) {
    const float base =
        128.0f +
        24.0f * sinf(0.11f * x + 0.04f * y) * cosf(0.09f * y - 0.03f * x) +
        18.0f * sinf(0.23f * x - 0.17f * y) +
        14.0f * cosf(0.19f * x + 0.27f * y);

    // Deterministic 14x14 px cell features with sharp edges for Shi-Tomasi corners.
    constexpr float kCell = 14.0f;
    const int32_t gx = static_cast<int32_t>(floorf(x / kCell));
    const int32_t gy = static_cast<int32_t>(floorf(y / kCell));
    const float lx = x - static_cast<float>(gx) * kCell;
    const float ly = y - static_cast<float>(gy) * kCell;
    const uint32_t h = hashCell(gx, gy);
    const float cx = 3.5f + static_cast<float>(h & 7U);
    const float cy = 3.5f + static_cast<float>((h >> 3) & 7U);
    const float dx = lx - cx;
    const float dy = ly - cy;
    const float d2 = dx * dx + dy * dy;
    const float sign = (h & 64U) ? 1.0f : -1.0f;
    const float blob = sign * 52.0f * expf(-d2 / 6.5f);

    float v = base + blob;
    if (v < 8.0f) v = 8.0f;
    if (v > 247.0f) v = 247.0f;
    return v;
}

std::vector<uint8_t> renderFrame(float tx, float ty, float drone_yaw_rad,
                                 float noise_amp, uint32_t &rng,
                                 int blur_passes = 0,
                                 bool half_blank = false) {
    std::vector<uint8_t> img(static_cast<size_t>(kW) * kH, 0);
    const float cx = 0.5f * static_cast<float>(kW);
    const float cy = 0.5f * static_cast<float>(kH);
    const float c = cosf(drone_yaw_rad);
    const float s = sinf(drone_yaw_rad);

    for (uint16_t v = 0; v < kH; ++v) {
        const float dv = static_cast<float>(v) - cy;
        for (uint16_t u = 0; u < kW; ++u) {
            const float du = static_cast<float>(u) - cx;
            float val = 128.0f;
            if (!half_blank || u < (kW / 2U + 12U)) {
                const float wx = tx + c * du - s * dv;
                const float wy = ty + s * du + c * dv;
                val = sampleGround(wx, wy);
            }
            val += noise_amp * randSigned(rng);
            const int iv = static_cast<int>(lroundf(val));
            img[static_cast<size_t>(v) * kW + u] =
                static_cast<uint8_t>(std::max(0, std::min(255, iv)));
        }
    }

    for (int p = 0; p < blur_passes; ++p) {
        std::vector<uint8_t> tmp = img;
        for (int y = 1; y < kH - 1; ++y) {
            for (int x = 1; x < kW - 1; ++x) {
                int sum = 0;
                for (int ky = -1; ky <= 1; ++ky) {
                    for (int kx = -1; kx <= 1; ++kx) {
                        sum += tmp[static_cast<size_t>(y + ky) * kW + (x + kx)];
                    }
                }
                img[static_cast<size_t>(y) * kW + x] = static_cast<uint8_t>(sum / 9);
            }
        }
    }
    return img;
}

std::vector<uint8_t> renderSolid(float mean_luma, float noise_amp, uint32_t &rng) {
    std::vector<uint8_t> img(static_cast<size_t>(kW) * kH, 0);
    for (size_t i = 0; i < img.size(); ++i) {
        const int iv = static_cast<int>(lroundf(mean_luma + noise_amp * randSigned(rng)));
        img[i] = static_cast<uint8_t>(std::max(0, std::min(255, iv)));
    }
    return img;
}

VisualYawOutput stepPipeline(CameraOpticalFlow &tracker,
                             VisualYawEstimator &est,
                             const std::vector<uint8_t> &frame,
                             uint64_t stamp_us,
                             uint32_t dt_us,
                             bool &ran_step,
                             CameraFlowResult *out_ff = nullptr) {
    const CameraFlowResult ff = tracker.process(frame.data(), frame.size(), false);
    if (out_ff) *out_ff = ff;
    if (ff.primed) {
        ran_step = false;
        return VisualYawOutput{};
    }
    ran_step = true;
    float pred_dx = 0.0f;
    float pred_dy = 0.0f;
    float pred_rot = 0.0f;
    const bool do_kf = est.shouldMatchKeyframe(
        tracker.hasAnchor(), ff, pred_dx, pred_dy, pred_rot);
    CameraFlowResult kf{};
    if (do_kf) {
        kf = tracker.matchAnchorWithPrior(pred_dx, pred_dy, pred_rot);
    }
    VisualYawInput yin{};
    yin.stamp_us = stamp_us;
    yin.dt_us = dt_us;
    yin.frame_ok = true;
    yin.has_anchor = tracker.hasAnchor();
    yin.ff = ff;
    yin.kf_attempted = do_kf;
    yin.kf = kf;
    const VisualYawOutput out = est.update(yin);
    if (out.clear_anchor) {
        tracker.clearAnchor();
    } else if (out.set_anchor) {
        tracker.setAnchor();
    }
    return out;
}

void testStatic60sDrift() {
    CameraOpticalFlow tracker;
    assert(tracker.begin(kW, kH, FlowProfile::Balanced, false));
    VisualYawEstimator est(VisualYawConfig{-1.0f});
    uint32_t rng = 0x12345678U;
    uint64_t t_us = 1000000ULL;

    float max_abs_deg = 0.0f;
    float final_abs_deg = 0.0f;
    uint32_t steps = 0;
    uint32_t valid_steps = 0;
    VisualYawOutput last{};

    for (int i = 0; i < 1805; ++i) {
        t_us += kFrameDtUs;
        const float jx = 0.04f * randSigned(rng);
        const float jy = 0.04f * randSigned(rng);
        const auto frame = renderFrame(jx, jy, 0.0f, 2.5f, rng);
        bool ran = false;
        const auto out = stepPipeline(tracker, est, frame, t_us, kFrameDtUs, ran);
        if (!ran) continue;
        ++steps;
        if (out.send_vpe) {
            ++valid_steps;
            const float abs_deg = fabsf(wrapDeg(out.yaw_rad * kRadToDeg));
            if (abs_deg > max_abs_deg) max_abs_deg = abs_deg;
            final_abs_deg = abs_deg;
        }
        last = out;
    }

    const float valid_ratio = static_cast<float>(valid_steps) / static_cast<float>(steps);
    std::printf("[Case 1] Static 60s: max_drift=%.3f deg, final_drift=%.3f deg, "
                "valid_ratio=%.3f, kf_good=%lu, kf_hops=%lu\n",
                max_abs_deg, final_abs_deg, valid_ratio,
                static_cast<unsigned long>(last.kf_good_count),
                static_cast<unsigned long>(last.kf_hop_count));
    assert(valid_ratio > 0.98f);
    assert(max_abs_deg < 1.0f);
    assert(final_abs_deg < 1.0f);
    assert(last.kf_hop_count <= 2U);
}

void runRotationCase(const char *label, float target_deg, int move_frames) {
    CameraOpticalFlow tracker;
    assert(tracker.begin(kW, kH, FlowProfile::Balanced, false));
    VisualYawEstimator est(VisualYawConfig{-1.0f});
    uint32_t rng = 0x9E3779B9U ^ static_cast<uint32_t>(move_frames * 97);
    uint64_t t_us = 2000000ULL;

    // Warm-up 5 static frames to confirm lock.
    for (int i = 0; i < 6; ++i) {
        t_us += kFrameDtUs;
        bool ran = false;
        stepPipeline(tracker, est, renderFrame(0.0f, 0.0f, 0.0f, 2.0f, rng),
                     t_us, kFrameDtUs, ran);
    }

    VisualYawOutput last{};
    for (int i = 1; i <= move_frames; ++i) {
        t_us += kFrameDtUs;
        const float frac = static_cast<float>(i) / static_cast<float>(move_frames);
        const float yaw_rad = (target_deg * frac) * kDegToRad;
        bool ran = false;
        last = stepPipeline(tracker, est, renderFrame(0.0f, 0.0f, yaw_rad, 2.0f, rng),
                            t_us, kFrameDtUs, ran);
        assert(ran && last.send_vpe);
    }

    // Hold 3 frames at target angle to allow final keyframe check.
    for (int i = 0; i < 3; ++i) {
        t_us += kFrameDtUs;
        bool ran = false;
        last = stepPipeline(tracker, est,
                            renderFrame(0.0f, 0.0f, target_deg * kDegToRad, 2.0f, rng),
                            t_us, kFrameDtUs, ran);
        assert(ran && last.send_vpe);
    }

    const float est_deg = wrapDeg(last.yaw_rad * kRadToDeg);
    const float ff_deg = wrapDeg(last.ff_yaw_rad * kRadToDeg);
    const float err_deg = fabsf(wrapDeg(est_deg - target_deg));
    std::printf("[Case 2 %s] target=%.1f deg, est=%.3f deg, ff_only=%.3f deg, "
                "err=%.3f deg, kf_good=%lu, kf_hops=%lu\n",
                label, target_deg, est_deg, ff_deg, err_deg,
                static_cast<unsigned long>(last.kf_good_count),
                static_cast<unsigned long>(last.kf_hop_count));
    assert(err_deg < 2.0f);
    assert(last.kf_good_count > 0U);
    assert(last.kf_hop_count > 0U);
}

void testRotations90Deg() {
    runRotationCase("30dps_CW", 90.0f, 90);
    runRotationCase("90dps_CW", 90.0f, 30);
    runRotationCase("90dps_CCW", -90.0f, 30);
}

void runTranslationCase(const char *label, float vx_px, float vy_px,
                        int frames, bool half_blank) {
    CameraOpticalFlow tracker;
    assert(tracker.begin(kW, kH, FlowProfile::Balanced, false));
    VisualYawEstimator est(VisualYawConfig{-1.0f});
    uint32_t rng = 0x517CC1B7U;
    uint64_t t_us = 3000000ULL;

    for (int i = 0; i < 6; ++i) {
        t_us += kFrameDtUs;
        bool ran = false;
        stepPipeline(tracker, est, renderFrame(0.0f, 0.0f, 0.0f, 2.0f, rng, 0, half_blank),
                     t_us, kFrameDtUs, ran);
    }

    float max_abs_deg = 0.0f;
    float final_deg = 0.0f;
    VisualYawOutput last{};
    for (int i = 1; i <= frames; ++i) {
        t_us += kFrameDtUs;
        bool ran = false;
        last = stepPipeline(tracker, est,
                            renderFrame(vx_px * i, vy_px * i, 0.0f, 2.0f, rng, 0, half_blank),
                            t_us, kFrameDtUs, ran);
        assert(ran && last.send_vpe);
        const float abs_deg = fabsf(wrapDeg(last.yaw_rad * kRadToDeg));
        if (abs_deg > max_abs_deg) max_abs_deg = abs_deg;
        final_deg = wrapDeg(last.yaw_rad * kRadToDeg);
    }

    std::printf("[Case 3 %s] max_false_yaw=%.3f deg, final_yaw=%.3f deg, "
                "kf_good=%lu, kf_hops=%lu\n",
                label, max_abs_deg, final_deg,
                static_cast<unsigned long>(last.kf_good_count),
                static_cast<unsigned long>(last.kf_hop_count));
    assert(max_abs_deg < 1.0f);
}

void testPureTranslation() {
    runTranslationCase("X_150px", 2.5f, 0.0f, 60, false);
    runTranslationCase("Y_150px", 0.0f, 2.5f, 60, false);
    runTranslationCase("Diag_170px", 2.0f, 2.0f, 60, false);
    runTranslationCase("HalfTextured_X80px", 2.0f, 0.0f, 40, true);
}

void testImageFailureAndRecovery() {
    uint32_t rng = 0xCAFEBABEU;

    auto verifyReject = [&](const char *name, const std::vector<uint8_t> &f0,
                            const std::vector<uint8_t> &f1, uint8_t expected_flag) {
        CameraOpticalFlow tracker;
        assert(tracker.begin(kW, kH, FlowProfile::Balanced, false));
        VisualYawEstimator est(VisualYawConfig{-1.0f});
        bool ran = false;
        CameraFlowResult ff{};
        stepPipeline(tracker, est, f0, 1000000ULL, kFrameDtUs, ran);
        const auto out = stepPipeline(tracker, est, f1, 1000000ULL + kFrameDtUs, kFrameDtUs, ran, &ff);
        assert(ran);
        std::printf("[Case 4 %s] send_vpe=%d, flags=0x%02x (%s), luma=%.1f, std=%.1f, sharp=%.2f\n",
                    name, out.send_vpe ? 1 : 0, out.health_flags,
                    VisualYawEstimator::healthReason(out.health_flags, out.state),
                    ff.mean_luma, ff.luma_std, ff.sharpness);
        assert(!out.send_vpe);
        assert((out.health_flags & expected_flag) != 0U);
    };

    verifyReject("too_dark", renderSolid(4.0f, 1.5f, rng),
                 renderSolid(4.0f, 1.5f, rng), flow_health::kTooDark);
    verifyReject("too_bright", renderSolid(252.0f, 1.5f, rng),
                 renderSolid(252.0f, 1.5f, rng), flow_health::kTooBright);
    verifyReject("low_contrast", renderSolid(128.0f, 1.0f, rng),
                 renderSolid(128.0f, 1.0f, rng), flow_health::kLowContrast);
    verifyReject("blurry", renderFrame(0.0f, 0.0f, 0.0f, 1.0f, rng, 35),
                 renderFrame(0.0f, 0.0f, 0.0f, 1.0f, rng, 35), flow_health::kBlurry);

    // 1.5s blackout after active tracking -> must drop to Lost and bump reset_counter on recovery.
    CameraOpticalFlow tracker;
    assert(tracker.begin(kW, kH, FlowProfile::Balanced, false));
    VisualYawEstimator est(VisualYawConfig{-1.0f});
    uint64_t t_us = 4000000ULL;
    VisualYawOutput out{};
    for (int i = 0; i < 10; ++i) {
        t_us += kFrameDtUs;
        bool ran = false;
        out = stepPipeline(tracker, est, renderFrame(0.0f, 0.0f, 0.0f, 2.0f, rng),
                           t_us, kFrameDtUs, ran);
    }
    assert(out.send_vpe);
    const uint8_t pre_reset = out.reset_counter;

    for (int i = 0; i < 45; ++i) {
        t_us += kFrameDtUs;
        bool ran = false;
        out = stepPipeline(tracker, est, renderSolid(3.0f, 1.0f, rng),
                           t_us, kFrameDtUs, ran);
        assert(ran && !out.send_vpe);
    }
    assert(out.state == VisualYawState::Lost);

    // Recovery: first valid frame primes/fails dark->bright pair or counts 1/3;
    // ensure send_vpe stays false until 3 consecutive valid frames confirm.
    int valid_streak = 0;
    bool recovered = false;
    uint8_t post_reset = pre_reset;
    for (int i = 0; i < 10; ++i) {
        t_us += kFrameDtUs;
        bool ran = false;
        out = stepPipeline(tracker, est, renderFrame(0.0f, 0.0f, 0.0f, 2.0f, rng),
                           t_us, kFrameDtUs, ran);
        if (out.health_flags == 0 && out.state != VisualYawState::Tracking) {
            ++valid_streak;
            assert(!out.send_vpe);
        }
        if (out.send_vpe) {
            recovered = true;
            post_reset = out.reset_counter;
            break;
        }
    }
    assert(recovered);
    assert(valid_streak >= 2);
    assert(post_reset == static_cast<uint8_t>(pre_reset + 1U));
    std::printf("[Case 4 blackout_recovery] pre_reset=%u, post_reset=%u, valid_streak_before_lock=%d\n",
                pre_reset, post_reset, valid_streak);
}

void testUncertaintyResponsiveness() {
    uint32_t rng = 0xDEADBEEFU;
    auto measureSigma = [&](float noise_amp, bool half_blank) {
        CameraOpticalFlow tracker;
        assert(tracker.begin(kW, kH, FlowProfile::Balanced, false));
        VisualYawEstimator est(VisualYawConfig{-1.0f});
        uint64_t t_us = 5000000ULL;
        VisualYawOutput out{};
        for (int i = 0; i < 20; ++i) {
            t_us += kFrameDtUs;
            bool ran = false;
            out = stepPipeline(tracker, est,
                               renderFrame(1.2f * i, 0.0f, 0.0f, noise_amp, rng, 0, half_blank),
                               t_us, kFrameDtUs, ran);
        }
        assert(out.send_vpe);
        return out.yaw_sigma_rad;
    };

    const float sigma_clean = measureSigma(1.5f, false);
    const float sigma_degraded = measureSigma(14.0f, true);
    std::printf("[Case 5 uncertainty] sigma_clean=%.3f deg (%.4f rad), "
                "sigma_degraded=%.3f deg (%.4f rad)\n",
                sigma_clean * kRadToDeg, sigma_clean,
                sigma_degraded * kRadToDeg, sigma_degraded);
    assert(sigma_clean >= 0.025f && sigma_clean <= 0.45f);
    assert(sigma_degraded >= 0.025f && sigma_degraded <= 0.45f);
    assert(sigma_degraded > sigma_clean);
}

} // namespace

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    testStatic60sDrift();
    testRotations90Deg();
    testPureTranslation();
    testImageFailureAndRecovery();
    testUncertaintyResponsiveness();
    std::puts("ALL visual yaw tests PASSED");
    return 0;
}
