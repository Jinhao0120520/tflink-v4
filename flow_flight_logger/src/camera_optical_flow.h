#pragma once

#include <stddef.h>
#include <stdint.h>

enum class FlowProfile : uint8_t {
    Fast = 0,
    Balanced = 1,
    Stable = 2,
};

namespace flow_health {
constexpr uint8_t kTooDark = 1U << 0;
constexpr uint8_t kTooBright = 1U << 1;
constexpr uint8_t kLowContrast = 1U << 2;
constexpr uint8_t kBlurry = 1U << 3;
constexpr uint8_t kLowFeatures = 1U << 4;
constexpr uint8_t kPoorGeometry = 1U << 5;
constexpr uint8_t kHighResidual = 1U << 6;
} // namespace flow_health

struct CameraFlowResult {
    bool valid{};
    bool primed{};
    float dx_px{};             // current image displacement, full-resolution pixels
    float dy_px{};
    float scale_delta{};       // positive: scene expands (camera approaches ground)
    float rotation_rad{};      // positive: scene rotates clockwise in image coordinates
    float spread_px{};         // RMS distance of inlier tile centers from inlier centroid
    float residual_px{};
    float mean_abs_diff{};     // downsampled frame-to-frame image change
    float mean_uniqueness{};
    float boundary_fraction{};
    uint8_t false_zero_rejected{};
    uint8_t quality{};         // 0..255, texture + consensus + match uniqueness
    uint8_t features{};
    uint8_t inliers{};
    uint8_t extra_matches{};   // Independent tiles found by the offset grid.
    float dx_work_px{};
    float dy_work_px{};
    float mean_luma{};
    float luma_std{};
    float sharpness{};
    float clipped_fraction{};
    float geo_residual_px{};
    float centroid_spread_px{};
    float geometry_isotropy{};
    float rot_sigma_rad{};
    uint8_t health_flags{};
    bool rot_valid{};
};

class CameraOpticalFlow {
public:
    CameraOpticalFlow() = default;
    ~CameraOpticalFlow();

    CameraOpticalFlow(const CameraOpticalFlow &) = delete;
    CameraOpticalFlow &operator=(const CameraOpticalFlow &) = delete;

    bool begin(uint16_t source_width, uint16_t source_height, FlowProfile profile,
               bool multiscale_qqvga=false);
    void nextScale();
    void reset();
    void setProfile(FlowProfile profile);
    FlowProfile profile() const { return profile_; }

    // rgb565=false expects one byte per source pixel. rgb565=true expects
    // little-endian RGB565 and converts it to luminance before matching.
    CameraFlowResult process(const uint8_t *frame, size_t length, bool rgb565);

    void setAnchor();
    void clearAnchor();
    bool hasAnchor() const { return have_anchor_; }
    CameraFlowResult matchAnchor();
    CameraFlowResult matchAnchorWithPrior(float pred_dx_work, float pred_dy_work, float pred_rot_rad);

    // Non-overwritten ground-absolute home anchor (independent from hopping yaw anchor_)
    void setHomeAnchor();
    void clearHomeAnchor();
    bool hasHomeAnchor() const { return have_home_anchor_; }
    CameraFlowResult matchHomeAnchorWithPrior(float pred_dx_work, float pred_dy_work, float pred_rot_rad);

    uint16_t workWidth() const { return work_width_; }
    uint16_t workHeight() const { return work_height_; }
    static const char *profileName(FlowProfile profile);

private:
    struct Settings {
        uint8_t grid_x;
        uint8_t grid_y;
        uint8_t search_radius;
        uint8_t texture_gate;
        uint8_t match_error_gate;
        float uniqueness_gate;
        float inlier_gate;
    };

    static Settings settings(FlowProfile profile);
    bool prepare(const uint8_t *source, size_t length, bool rgb565);
    CameraFlowResult matchPair(const uint8_t *ref, const uint8_t *cur, uint32_t abs_diff_sum,
                               bool use_prior = false, float pred_dx_work = 0.0f,
                               float pred_dy_work = 0.0f, float pred_rot_rad = 0.0f) const;
    static float median(float *values, uint8_t count);

    uint16_t source_width_{};
    uint16_t source_height_{};
    uint16_t work_width_{};
    uint16_t work_height_{};
    void configureSampling();
    bool multiscale_{};
    uint16_t source_x_[160]{};
    uint16_t source_y_[120]{};
    uint32_t prepared_abs_diff_sum_{};
    float prepared_mean_luma_{};
    float prepared_luma_std_{};
    float prepared_clipped_fraction_{};
    float prepared_sharpness_{};
    uint8_t *previous_{};
    uint8_t *current_{};
    uint8_t *anchor_{};
    uint8_t *home_anchor_{};
    bool have_previous_{};
    bool have_anchor_{};
    bool have_home_anchor_{};
    FlowProfile profile_{FlowProfile::Balanced};
};
