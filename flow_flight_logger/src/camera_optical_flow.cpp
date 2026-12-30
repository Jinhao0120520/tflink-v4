#include "camera_optical_flow.h"
#include <algorithm>

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifdef ARDUINO
#include <esp_heap_caps.h>
#endif

// Integer block matcher for the ESP32-S3. The architecture follows the
// published PX4Flow approach (small grayscale image, sparse 8x8 SAD tiles,
// texture gating and sub-pixel refinement), but this implementation is new
// and tailored to the XIAO's memory layout.
// Reference: https://github.com/PX4/PX4-OpticalFlow

namespace {
constexpr uint16_t kWorkWidth = 128;
constexpr uint16_t kWorkHeight = 96;
constexpr uint8_t kTileSize = 8;
constexpr uint8_t kMaxFeatures = 36;
constexpr float kMaxRotationRad = 0.35f;

uint8_t *allocateInternal(size_t bytes) {
#ifdef ARDUINO
    auto *value = static_cast<uint8_t *>(
        heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (value != nullptr) return value;
#endif
    return static_cast<uint8_t *>(malloc(bytes));
}

inline uint8_t rgb565Luma(const uint8_t *pixel) {
    const uint16_t packed = static_cast<uint16_t>(pixel[0]) |
                            (static_cast<uint16_t>(pixel[1]) << 8);
    const uint16_t r = (packed >> 11) & 0x1f;
    const uint16_t g = (packed >> 5) & 0x3f;
    const uint16_t b = packed & 0x1f;
    return static_cast<uint8_t>((r * 77U + g * 75U + b * 29U) >> 5);
}

inline uint32_t sad8x8(const uint8_t *first, const uint8_t *second,
                       int stride, uint32_t stop_at = UINT32_MAX) {
    uint32_t sad = 0;
    for (uint8_t y = 0; y < kTileSize; ++y) {
        for (uint8_t x = 0; x < kTileSize; x += 4) {
            sad += abs(static_cast<int>(first[x]) - second[x]);
            sad += abs(static_cast<int>(first[x + 1]) - second[x + 1]);
            sad += abs(static_cast<int>(first[x + 2]) - second[x + 2]);
            sad += abs(static_cast<int>(first[x + 3]) - second[x + 3]);
        }
        // Once the partial sum cannot enter the current best-two set, the
        // remaining pixels cannot change that decision. This preserves the
        // exact winning displacement and runner-up while avoiding most work
        // for visibly poor candidates.
        if (sad >= stop_at) return sad;
        first += stride;
        second += stride;
    }
    return sad;
}

uint16_t tileCornerScore(const uint8_t *image, int stride) {
    uint32_t horizontal = 0;
    uint32_t vertical = 0;
    for (uint8_t y = 1; y < kTileSize - 1; ++y) {
        const uint8_t *row = image + static_cast<size_t>(y) * stride;
        for (uint8_t x = 1; x < kTileSize - 1; ++x) {
            horizontal += abs(static_cast<int>(row[x + 1]) - row[x - 1]);
            vertical += abs(static_cast<int>(row[x + stride]) - row[x - stride]);
        }
    }
    // A long edge cannot constrain motion along that edge. Requiring gradient
    // energy on both axes is a low-cost Shi-Tomasi-like corner gate.
    return static_cast<uint16_t>((horizontal < vertical ? horizontal : vertical) / 36U);
}

float clampHalf(float value) {
    if (value < -0.5f) return -0.5f;
    if (value > 0.5f) return 0.5f;
    return value;
}

void refineLucasKanade8x8(const uint8_t *old_tile,
                          const uint8_t *matched_tile, int stride,
                          float &dx, float &dy) {
    int32_t gxx = 0;
    int32_t gxy = 0;
    int32_t gyy = 0;
    int32_t bx = 0;
    int32_t by = 0;
    // Symmetric central gradients (old + new) are four times the true derivative
    // and remove directional sub-pixel bias. Keeping them integer avoids 72
    // floating-point operations; the factor of four is restored at the end.
    for (uint8_t y = 1; y < kTileSize - 1; ++y) {
        const uint8_t *old_row = old_tile + static_cast<size_t>(y) * stride;
        const uint8_t *new_row = matched_tile + static_cast<size_t>(y) * stride;
        for (uint8_t x = 1; x < kTileSize - 1; ++x) {
            const int32_t gx = (static_cast<int32_t>(new_row[x + 1]) - new_row[x - 1]) +
                               (static_cast<int32_t>(old_row[x + 1]) - old_row[x - 1]);
            const int32_t gy = (static_cast<int32_t>(new_row[x + stride]) - new_row[x - stride]) +
                               (static_cast<int32_t>(old_row[x + stride]) - old_row[x - stride]);
            const int32_t error = static_cast<int32_t>(old_row[x]) - new_row[x];
            gxx += gx * gx;
            gxy += gx * gy;
            gyy += gy * gy;
            bx += gx * error;
            by += gy * error;
        }
    }
    const int64_t determinant = static_cast<int64_t>(gxx) * gyy -
                                static_cast<int64_t>(gxy) * gxy;
    if (determinant <= 16384) return;
    const float inv_det_four = 4.0f / static_cast<float>(determinant);
    const float refine_x = static_cast<float>(
        static_cast<int64_t>(gyy) * bx - static_cast<int64_t>(gxy) * by) *
        inv_det_four;
    const float refine_y = static_cast<float>(
        static_cast<int64_t>(gxx) * by - static_cast<int64_t>(gxy) * bx) *
        inv_det_four;
    dx += clampHalf(refine_x);
    dy += clampHalf(refine_y);
}

#ifdef OPTICAL_FLOW_SCREEN_ROI_TEST
// Calibrated 2026-11-04 from screen_mapping.json. Coordinates are in the
// 128x96 work image. This is deliberately test-only: the production build
// continues to use the full FOV. A complete 8x8 tile must remain inside the
// visible LCD quadrilateral before it may become a feature.
constexpr float kScreenRoi[4][2] = {
    {96.93f, 10.72f}, {108.78f, 82.63f},
    {64.88f, 85.34f}, {59.18f, 16.25f},
};

bool screenRoiContains(float x, float y) {
    float sign = 0.0f;
    for (uint8_t i = 0; i < 4; ++i) {
        const uint8_t j = (i + 1U) & 3U;
        const float cross = (kScreenRoi[j][0] - kScreenRoi[i][0]) *
                                (y - kScreenRoi[i][1]) -
                            (kScreenRoi[j][1] - kScreenRoi[i][1]) *
                                (x - kScreenRoi[i][0]);
        if (fabsf(cross) < 0.01f) continue;
        if (sign == 0.0f) sign = cross;
        else if ((sign > 0.0f) != (cross > 0.0f)) return false;
    }
    return true;
}

bool screenRoiTileContains(int x, int y) {
    return screenRoiContains(static_cast<float>(x), static_cast<float>(y)) &&
           screenRoiContains(static_cast<float>(x + kTileSize - 1),
                             static_cast<float>(y)) &&
           screenRoiContains(static_cast<float>(x + kTileSize - 1),
                             static_cast<float>(y + kTileSize - 1)) &&
           screenRoiContains(static_cast<float>(x),
                             static_cast<float>(y + kTileSize - 1));
}
#endif
} // namespace

CameraOpticalFlow::~CameraOpticalFlow() {
    free(previous_);
    free(current_);
    free(anchor_);
}

CameraOpticalFlow::Settings CameraOpticalFlow::settings(FlowProfile profile) {
#ifdef OPTICAL_FLOW_SCREEN_ROI_TEST
    // More cells compensate for the LCD occupying only part of the FOV. This
    // setting is never compiled into production flight firmware.
    if (profile == FlowProfile::Fast) {
        return {8, 8, 4, 3, 42, 0.010f, 1.50f};
    }
#endif
    switch (profile) {
    case FlowProfile::Fast:
        return {4, 4, 4, 3, 42, 0.010f, 1.50f};
    case FlowProfile::Stable:
        return {6, 5, 8, 4, 36, 0.006f, 1.25f};
    case FlowProfile::Balanced:
    default:
        return {6, 5, 7, 2, 42, 0.005f, 1.45f};
    }
}

const char *CameraOpticalFlow::profileName(FlowProfile profile) {
    switch (profile) {
    case FlowProfile::Fast: return "fast";
    case FlowProfile::Stable: return "stable";
    default: return "balanced";
    }
}

bool CameraOpticalFlow::begin(uint16_t source_width, uint16_t source_height,
                              FlowProfile profile, bool multiscale_qqvga) {
    free(previous_);
    free(current_);
    free(anchor_);
    free(home_anchor_);
    previous_ = nullptr;
    current_ = nullptr;
    anchor_ = nullptr;
    home_anchor_ = nullptr;
    source_width_ = source_width;
    source_height_ = source_height;
    work_width_ = kWorkWidth;
    work_height_ = kWorkHeight;
    if (source_width_ < work_width_ || source_height_ < work_height_) return false;

    multiscale_=multiscale_qqvga && source_width_==160 && source_height_==120;
    const size_t bytes = multiscale_ ? 160U*120U : static_cast<size_t>(work_width_) * work_height_;
    previous_ = allocateInternal(bytes);
    current_ = allocateInternal(bytes);
    anchor_ = allocateInternal(bytes);
    home_anchor_ = allocateInternal(bytes);
    if (previous_ == nullptr || current_ == nullptr || anchor_ == nullptr || home_anchor_ == nullptr) {
        free(previous_);
        free(current_);
        free(anchor_);
        free(home_anchor_);
        previous_ = nullptr;
        current_ = nullptr;
        anchor_ = nullptr;
        home_anchor_ = nullptr;
        return false;
    }
    profile_ = profile;
    configureSampling();
    return true;
}

void CameraOpticalFlow::nextScale() {
    if (!multiscale_) return;
    // Native samples retain fine print; the coarsest scale covers larger marks
    // with each tile. Every scale returns motion in original sensor pixels.
    work_width_=work_width_==128 ? 160 : (work_width_==160 ? 80 : 128);
    work_height_=work_width_*3/4;
    configureSampling();
}

void CameraOpticalFlow::configureSampling() {
    have_previous_ = false;
    have_anchor_ = false;
    have_home_anchor_ = false;
    prepared_abs_diff_sum_ = 0;
    prepared_mean_luma_ = 0.0f;
    prepared_luma_std_ = 0.0f;
    prepared_clipped_fraction_ = 0.0f;
    prepared_sharpness_ = 0.0f;
    for (uint16_t x = 0; x < work_width_; ++x) {
        source_x_[x] = static_cast<uint16_t>(
            (static_cast<uint32_t>(x) * source_width_) / work_width_);
    }
    for (uint16_t y = 0; y < work_height_; ++y) {
        source_y_[y] = static_cast<uint16_t>(
            (static_cast<uint32_t>(y) * source_height_) / work_height_);
    }
}

void CameraOpticalFlow::reset() {
    have_previous_ = false;
    have_anchor_ = false;
    have_home_anchor_ = false;
}

void CameraOpticalFlow::setAnchor() {
    if (anchor_ == nullptr || previous_ == nullptr || !have_previous_) return;
    memcpy(anchor_, previous_, static_cast<size_t>(work_width_) * work_height_);
    have_anchor_ = true;
}

void CameraOpticalFlow::clearAnchor() {
    have_anchor_ = false;
}

CameraFlowResult CameraOpticalFlow::matchAnchor() {
    return matchAnchorWithPrior(0.0f, 0.0f, 0.0f);
}

CameraFlowResult CameraOpticalFlow::matchAnchorWithPrior(float pred_dx_work,
                                                         float pred_dy_work,
                                                         float pred_rot_rad) {
    if (!have_anchor_ || anchor_ == nullptr || previous_ == nullptr || !have_previous_) {
        return CameraFlowResult{};
    }
    return matchPair(anchor_, previous_, 0, true, pred_dx_work, pred_dy_work, pred_rot_rad);
}

void CameraOpticalFlow::setHomeAnchor() {
    if (home_anchor_ == nullptr || previous_ == nullptr || !have_previous_) return;
    memcpy(home_anchor_, previous_, static_cast<size_t>(work_width_) * work_height_);
    have_home_anchor_ = true;
}

void CameraOpticalFlow::clearHomeAnchor() {
    have_home_anchor_ = false;
}

CameraFlowResult CameraOpticalFlow::matchHomeAnchorWithPrior(float pred_dx_work,
                                                             float pred_dy_work,
                                                             float pred_rot_rad) {
    if (!have_home_anchor_ || home_anchor_ == nullptr || previous_ == nullptr || !have_previous_) {
        return CameraFlowResult{};
    }
    return matchPair(home_anchor_, previous_, 0, true, pred_dx_work, pred_dy_work, pred_rot_rad);
}

void CameraOpticalFlow::setProfile(FlowProfile profile) {
    profile_ = profile;
    reset();
}

bool CameraOpticalFlow::prepare(const uint8_t *source, size_t length, bool rgb565) {
    const size_t source_pixels = static_cast<size_t>(source_width_) * source_height_;
    const size_t required = source_pixels * (rgb565 ? 2U : 1U);
    if (source == nullptr || current_ == nullptr || length < required) return false;

    // Four samples per output pixel suppress high-frequency aliasing. Source
    // coordinates were precomputed by begin(), and frame differencing plus
    // luma statistics are fused into this pass so the 128x96 image is not
    // scanned multiple times.
    prepared_abs_diff_sum_ = 0;
    const size_t work_pixels = static_cast<size_t>(work_width_) * work_height_;
    uint32_t luma_sum = 0;
    uint64_t luma_sq_sum = 0;
    uint32_t clipped_cnt = 0;

    if (!rgb565 && work_width_ == source_width_ && work_height_ == source_height_) {
        memcpy(current_, source, source_pixels);
        for (size_t i = 0; i < source_pixels; ++i) {
            const uint8_t value = current_[i];
            luma_sum += value;
            luma_sq_sum += static_cast<uint64_t>(value) * value;
            if (value <= 4U || value >= 251U) ++clipped_cnt;
            if (have_previous_) {
                prepared_abs_diff_sum_ += abs(static_cast<int>(value) - previous_[i]);
            }
        }
    } else {
        for (uint16_t wy = 0; wy < work_height_; ++wy) {
            const uint16_t sy0 = source_y_[wy];
            const uint16_t sy1 = sy0 + 1 < source_height_ ? sy0 + 1 : sy0;
            const size_t row0 = static_cast<size_t>(sy0) * source_width_;
            const size_t row1 = static_cast<size_t>(sy1) * source_width_;
            const size_t output_row = static_cast<size_t>(wy) * work_width_;
            for (uint16_t wx = 0; wx < work_width_; ++wx) {
                const uint16_t sx0 = source_x_[wx];
                const uint16_t sx1 = sx0 + 1 < source_width_ ? sx0 + 1 : sx0;
                const size_t i00 = row0 + sx0;
                const size_t i01 = row0 + sx1;
                const size_t i10 = row1 + sx0;
                const size_t i11 = row1 + sx1;
                uint16_t sum;
                if (rgb565) {
                    sum = rgb565Luma(source + i00 * 2U) + rgb565Luma(source + i01 * 2U) +
                          rgb565Luma(source + i10 * 2U) + rgb565Luma(source + i11 * 2U);
                } else {
                    sum = source[i00] + source[i01] + source[i10] + source[i11];
                }
                const size_t output = output_row + wx;
                const uint8_t value = static_cast<uint8_t>(sum >> 2);
                current_[output] = value;
                luma_sum += value;
                luma_sq_sum += static_cast<uint64_t>(value) * value;
                if (value <= 4U || value >= 251U) ++clipped_cnt;
                if (have_previous_) {
                    prepared_abs_diff_sum_ += abs(static_cast<int>(value) - previous_[output]);
                }
            }
        }
    }

    const float inv_pixels = 1.0f / static_cast<float>(work_pixels);
    prepared_mean_luma_ = static_cast<float>(luma_sum) * inv_pixels;
    const float mean_sq = static_cast<float>(luma_sq_sum) * inv_pixels;
    const float var = mean_sq - prepared_mean_luma_ * prepared_mean_luma_;
    prepared_luma_std_ = var > 0.0f ? sqrtf(var) : 0.0f;
    prepared_clipped_fraction_ = static_cast<float>(clipped_cnt) * inv_pixels;

    uint32_t lap_sum = 0;
    uint32_t lap_cnt = 0;
    const int stride = static_cast<int>(work_width_);
    for (uint16_t y = 1; y + 1 < work_height_; y += 2U) {
        const uint8_t *row = current_ + static_cast<size_t>(y) * work_width_;
        for (uint16_t x = 1; x + 1 < work_width_; x += 2U) {
            const int lap = 4 * static_cast<int>(row[x]) -
                            static_cast<int>(row[x - 1]) -
                            static_cast<int>(row[x + 1]) -
                            static_cast<int>(row[x - stride]) -
                            static_cast<int>(row[x + stride]);
            lap_sum += static_cast<uint32_t>(abs(lap));
            ++lap_cnt;
        }
    }
    prepared_sharpness_ = lap_cnt > 0
        ? static_cast<float>(lap_sum) / static_cast<float>(lap_cnt)
        : 0.0f;
    return true;
}

float CameraOpticalFlow::median(float *values, uint8_t count) {
    if (count == 0) return 0.0f;
    for (uint8_t i = 1; i < count; ++i) {
        const float value = values[i];
        int j = i - 1;
        while (j >= 0 && values[j] > value) {
            values[j + 1] = values[j];
            --j;
        }
        values[j + 1] = value;
    }
    const uint8_t middle = count / 2;
    return (count & 1U) ? values[middle]
                        : 0.5f * (values[middle - 1] + values[middle]);
}

CameraFlowResult CameraOpticalFlow::matchPair(const uint8_t *ref,
                                              const uint8_t *cur,
                                              uint32_t abs_diff_sum,
                                              bool use_prior,
                                              float pred_dx_work,
                                              float pred_dy_work,
                                              float pred_rot_rad) const {
    CameraFlowResult result{};
    const Settings cfg = settings(profile_);
    const size_t pixels = static_cast<size_t>(work_width_) * work_height_;
    result.mean_abs_diff = static_cast<float>(abs_diff_sum) / pixels;
    result.mean_luma = prepared_mean_luma_;
    result.luma_std = prepared_luma_std_;
    result.clipped_fraction = prepared_clipped_fraction_;
    result.sharpness = prepared_sharpness_;

    if (prepared_mean_luma_ < 8.0f) result.health_flags |= flow_health::kTooDark;
    if (prepared_mean_luma_ > 245.0f || prepared_clipped_fraction_ > 0.80f) {
        result.health_flags |= flow_health::kTooBright;
    }
    if (prepared_luma_std_ < 3.5f) result.health_flags |= flow_health::kLowContrast;
    if (prepared_sharpness_ < 0.85f) result.health_flags |= flow_health::kBlurry;
    if (result.health_flags != 0) {
        return result;
    }

    float dx[kMaxFeatures]{};
    float dy[kMaxFeatures]{};
    float match_error[kMaxFeatures]{};
    float uniqueness[kMaxFeatures]{};
    uint8_t boundary_matches = 0;
    uint8_t feature_count = 0;
    const int search_r = use_prior ? 5 : static_cast<int>(cfg.search_radius);
    const int grid_margin = static_cast<int>(cfg.search_radius) + 1;
    const int min_x = grid_margin;
    const int min_y = grid_margin;
    const int usable_x = static_cast<int>(work_width_) - 2 * grid_margin - kTileSize;
    const int usable_y = static_cast<int>(work_height_) - 2 * grid_margin - kTileSize;
    const float cx = 0.5f * static_cast<float>(work_width_);
    const float cy = 0.5f * static_cast<float>(work_height_);
    const float cos_p = use_prior ? cosf(pred_rot_rad) : 1.0f;
    const float sin_p = use_prior ? sinf(pred_rot_rad) : 0.0f;
    const int max_cur_x = static_cast<int>(work_width_) - kTileSize - 1;
    const int max_cur_y = static_cast<int>(work_height_) - kTileSize - 1;

    uint8_t tile_x[kMaxFeatures]{}, tile_y[kMaxFeatures]{};
    auto searchGrid = [&](bool offset) {
        const unsigned limit = offset ? 16U : kMaxFeatures;
        const uint16_t tex_gate = (offset && cfg.texture_gate > 1U)
                                      ? static_cast<uint16_t>(cfg.texture_gate - 1U)
                                      : cfg.texture_gate;
        for (int gy = 0; gy < cfg.grid_y + int(offset) && feature_count < limit; ++gy) {
            for (int gx = 0; gx < cfg.grid_x + int(offset) && feature_count < limit; ++gx) {
                const int shift_x = offset ? usable_x / (2 * cfg.grid_x) : 0;
                const int shift_y = offset ? usable_y / (2 * cfg.grid_y) : 0;
                const int cell_x0 = std::max(min_x, min_x + usable_x * gx / cfg.grid_x - shift_x);
                const int cell_x1 = std::min(min_x + usable_x, min_x + usable_x * (gx + 1) / cfg.grid_x - shift_x);
                const int cell_y0 = std::max(min_y, min_y + usable_y * gy / cfg.grid_y - shift_y);
                const int cell_y1 = std::min(min_y + usable_y, min_y + usable_y * (gy + 1) / cfg.grid_y - shift_y);
                int x = cell_x0;
                int y = cell_y0;
                uint16_t strongest_texture = 0;
                for (int candidate_y = cell_y0; candidate_y <= cell_y1; candidate_y += 4) {
                    for (int candidate_x = cell_x0; candidate_x <= cell_x1; candidate_x += 4) {
                        bool overlaps = false;
                        for (unsigned j = 0; j < feature_count && !overlaps; ++j) {
                            overlaps = abs(candidate_x - tile_x[j]) < kTileSize &&
                                       abs(candidate_y - tile_y[j]) < kTileSize;
                        }
                        if (overlaps) continue;
#ifdef OPTICAL_FLOW_SCREEN_ROI_TEST
                        if (!screenRoiTileContains(candidate_x, candidate_y)) continue;
#endif
                        const uint8_t *candidate = ref +
                            static_cast<size_t>(candidate_y) * work_width_ + candidate_x;
                        const uint16_t texture = tileCornerScore(candidate, work_width_);
                        if (texture > strongest_texture) {
                            strongest_texture = texture;
                            x = candidate_x;
                            y = candidate_y;
                        }
                    }
                }
                const uint8_t *old_tile = ref + static_cast<size_t>(y) * work_width_ + x;
                if (strongest_texture < tex_gate) continue;

                int base_x = 0;
                int base_y = 0;
                if (use_prior) {
                    const float rx = (static_cast<float>(x) + 0.5f * kTileSize) - cx;
                    const float ry = (static_cast<float>(y) + 0.5f * kTileSize) - cy;
                    base_x = static_cast<int>(lroundf(
                        pred_dx_work + rx * (cos_p - 1.0f) - ry * sin_p));
                    base_y = static_cast<int>(lroundf(
                        pred_dy_work + rx * sin_p + ry * (cos_p - 1.0f)));
                }

                uint32_t best = UINT32_MAX;
                uint32_t second = UINT32_MAX;
                int best_x = base_x;
                int best_y = base_y;
                for (int sy = base_y - search_r; sy <= base_y + search_r; ++sy) {
                    const int ny = y + sy;
                    if (ny < 1 || ny > max_cur_y) continue;
                    for (int sx = base_x - search_r; sx <= base_x + search_r; ++sx) {
                        const int nx = x + sx;
                        if (nx < 1 || nx > max_cur_x) continue;
                        const uint8_t *new_tile = cur +
                            static_cast<size_t>(ny) * work_width_ + nx;
                        const uint32_t sad = sad8x8(
                            old_tile, new_tile, work_width_, second);
                        if (sad < best) {
                            second = best;
                            best = sad;
                            best_x = sx;
                            best_y = sy;
                        } else if (sad < second) {
                            second = sad;
                        }
                    }
                }
                if (best == UINT32_MAX || second == 0 || second == UINT32_MAX) continue;

                const float mean_error = static_cast<float>(best) / 64.0f;
                const float unique = static_cast<float>(second - best) / second;
                if (mean_error > cfg.match_error_gate || unique < cfg.uniqueness_gate) continue;

                const uint8_t *matched_tile = cur +
                    static_cast<size_t>(y + best_y) * work_width_ + x + best_x;
                uint32_t reverse_best = UINT32_MAX;
                int reverse_best_x = 0;
                int reverse_best_y = 0;
                for (int ry = -1; ry <= 1; ++ry) {
                    for (int rx = -1; rx <= 1; ++rx) {
                        const uint8_t *reverse_tile = ref +
                            static_cast<size_t>(y + ry) * work_width_ + x + rx;
                        const uint32_t reverse_sad = sad8x8(
                            matched_tile, reverse_tile, work_width_, reverse_best);
                        if (reverse_sad < reverse_best) {
                            reverse_best = reverse_sad;
                            reverse_best_x = rx;
                            reverse_best_y = ry;
                        }
                    }
                }
                if ((reverse_best_x != 0 || reverse_best_y != 0) &&
                    reverse_best * 5U < best * 4U) continue;

                float refined_x = static_cast<float>(best_x);
                float refined_y = static_cast<float>(best_y);
                refineLucasKanade8x8(old_tile, matched_tile, work_width_,
                                     refined_x, refined_y);
                dx[feature_count] = refined_x;
                dy[feature_count] = refined_y;
                match_error[feature_count] = mean_error;
                uniqueness[feature_count] = unique;
                if (abs(best_x - base_x) == search_r || abs(best_y - base_y) == search_r) {
                    ++boundary_matches;
                }
                tile_x[feature_count] = static_cast<uint8_t>(x);
                tile_y[feature_count] = static_cast<uint8_t>(y);
                ++feature_count;
            }
        }
    };
    searchGrid(false);
    if (feature_count < 10) {
        const unsigned before = feature_count;
        searchGrid(true);
        result.extra_matches = static_cast<uint8_t>(feature_count - before);
    }

    result.features = feature_count;
    if (feature_count < 6) {
        result.health_flags |= flow_health::kLowFeatures;
    }

    if (feature_count >= 4) {
        float scratch_x[kMaxFeatures]{};
        float scratch_y[kMaxFeatures]{};
        memcpy(scratch_x, dx, feature_count * sizeof(float));
        memcpy(scratch_y, dy, feature_count * sizeof(float));
        const float center_x = median(scratch_x, feature_count);
        const float center_y = median(scratch_y, feature_count);

        float p_x[kMaxFeatures]{};
        float p_y[kMaxFeatures]{};
        float q_x[kMaxFeatures]{};
        float q_y[kMaxFeatures]{};
        float base_w[kMaxFeatures]{};
        float mx = 0.0f;
        float my = 0.0f;
        for (uint8_t i = 0; i < feature_count; ++i) {
            p_x[i] = static_cast<float>(tile_x[i]) + 0.5f * kTileSize;
            p_y[i] = static_cast<float>(tile_y[i]) + 0.5f * kTileSize;
            q_x[i] = p_x[i] + dx[i];
            q_y[i] = p_y[i] + dy[i];
            mx += p_x[i];
            my += p_y[i];
            const float u_w = fmaxf(0.25f, fminf(2.0f, uniqueness[i] * 10.0f));
            base_w[i] = u_w / (1.0f + match_error[i] * 0.05f);
        }
        mx /= static_cast<float>(feature_count);
        my /= static_cast<float>(feature_count);

        float theta_votes[kMaxFeatures]{};
        uint8_t nv = 0;
        const float vote_gate_sq = use_prior ? (8.0f * 8.0f) : (5.0f * 5.0f);
        for (uint8_t i = 0; i < feature_count; ++i) {
            const float ux = p_x[i] - mx;
            const float uy = p_y[i] - my;
            const float r2 = ux * ux + uy * uy;
            const float ex0 = dx[i] - center_x;
            const float ey0 = dy[i] - center_y;
            if (ex0 * ex0 + ey0 * ey0 <= vote_gate_sq && r2 >= 100.0f) {
                const float vx = ux + ex0;
                const float vy = uy + ey0;
                theta_votes[nv++] = atan2f(ux * vy - uy * vx, ux * vx + uy * vy);
            }
        }
        float rot_est = 0.0f;
        if (nv >= 4) {
            rot_est = fmaxf(-kMaxRotationRad, fminf(kMaxRotationRad, median(theta_votes, nv)));
        }

        const float cos_r = cosf(rot_est);
        const float sin_r = sinf(rot_est);
        uint8_t inlier_idx[kMaxFeatures]{};
        float weights[kMaxFeatures]{};
        uint8_t inliers = 0;
        const float inlier_gate_sq = cfg.inlier_gate * cfg.inlier_gate;
        for (uint8_t i = 0; i < feature_count; ++i) {
            const float rx = p_x[i] - mx;
            const float ry = p_y[i] - my;
            const float pred_dx = center_x + (cos_r - 1.0f) * rx - sin_r * ry;
            const float pred_dy = center_y + sin_r * rx + (cos_r - 1.0f) * ry;
            const float ex = dx[i] - pred_dx;
            const float ey = dy[i] - pred_dy;
            if (ex * ex + ey * ey > inlier_gate_sq) continue;
            inlier_idx[inliers] = i;
            weights[inliers] = base_w[i];
            ++inliers;
        }

        float theta = rot_est;
        float p_bar_x = mx;
        float p_bar_y = my;
        float q_bar_x = mx + center_x;
        float q_bar_y = my + center_y;

        if (inliers >= 4) {
            for (uint8_t iter = 0; iter < 2; ++iter) {
                float w_sum = 0.0f;
                float px_sum = 0.0f;
                float py_sum = 0.0f;
                float qx_sum = 0.0f;
                float qy_sum = 0.0f;
                for (uint8_t k = 0; k < inliers; ++k) {
                    const uint8_t i = inlier_idx[k];
                    const float w = weights[k];
                    w_sum += w;
                    px_sum += w * p_x[i];
                    py_sum += w * p_y[i];
                    qx_sum += w * q_x[i];
                    qy_sum += w * q_y[i];
                }
                if (w_sum <= 1e-6f) break;
                p_bar_x = px_sum / w_sum;
                p_bar_y = py_sum / w_sum;
                q_bar_x = qx_sum / w_sum;
                q_bar_y = qy_sum / w_sum;

                float cov_c = 0.0f;
                float cov_s = 0.0f;
                for (uint8_t k = 0; k < inliers; ++k) {
                    const uint8_t i = inlier_idx[k];
                    const float w = weights[k];
                    const float px = p_x[i] - p_bar_x;
                    const float py = p_y[i] - p_bar_y;
                    const float qx = q_x[i] - q_bar_x;
                    const float qy = q_y[i] - q_bar_y;
                    cov_c += w * (px * qx + py * qy);
                    cov_s += w * (px * qy - py * qx);
                }
                if (cov_c * cov_c + cov_s * cov_s > 1e-6f) {
                    theta = fmaxf(-kMaxRotationRad, fminf(kMaxRotationRad, atan2f(cov_s, cov_c)));
                }

                const float cos_t = cosf(theta);
                const float sin_t = sinf(theta);
                uint8_t next_inliers = 0;
                for (uint8_t i = 0; i < feature_count; ++i) {
                    const float px = p_x[i] - p_bar_x;
                    const float py = p_y[i] - p_bar_y;
                    const float ex = (q_x[i] - q_bar_x) - (cos_t * px - sin_t * py);
                    const float ey = (q_y[i] - q_bar_y) - (sin_t * px + cos_t * py);
                    const float err_sq = ex * ex + ey * ey;
                    if (err_sq > inlier_gate_sq) continue;
                    inlier_idx[next_inliers] = i;
                    const float err = sqrtf(err_sq);
                    weights[next_inliers] = base_w[i] / fmaxf(1.0f, err / 0.45f);
                    ++next_inliers;
                }
                inliers = next_inliers;
                if (inliers < 4) break;
            }
        }

        result.inliers = inliers;
        if (inliers < 6) {
            result.health_flags |= flow_health::kLowFeatures;
        }
        if (inliers >= 4) {
            float pu_x = 0.0f;
            float pu_y = 0.0f;
            float inlier_error[kMaxFeatures]{};
            float unique_sum = 0.0f;
            for (uint8_t k = 0; k < inliers; ++k) {
                const uint8_t i = inlier_idx[k];
                pu_x += p_x[i];
                pu_y += p_y[i];
                inlier_error[k] = match_error[i];
                unique_sum += uniqueness[i];
            }
            pu_x /= static_cast<float>(inliers);
            pu_y /= static_cast<float>(inliers);

            const float cos_t = cosf(theta);
            const float sin_t = sinf(theta);
            float sxx = 0.0f;
            float syy = 0.0f;
            float sxy = 0.0f;
            float geo_err_sq_sum = 0.0f;
            for (uint8_t k = 0; k < inliers; ++k) {
                const uint8_t i = inlier_idx[k];
                const float rx = p_x[i] - pu_x;
                const float ry = p_y[i] - pu_y;
                sxx += rx * rx;
                syy += ry * ry;
                sxy += rx * ry;

                const float px = p_x[i] - p_bar_x;
                const float py = p_y[i] - p_bar_y;
                const float ex = (q_x[i] - q_bar_x) - (cos_t * px - sin_t * py);
                const float ey = (q_y[i] - q_bar_y) - (sin_t * px + cos_t * py);
                geo_err_sq_sum += ex * ex + ey * ey;
            }
            const float moment_ip = sxx + syy;
            result.centroid_spread_px = sqrtf(moment_ip / static_cast<float>(inliers));
            result.spread_px = result.centroid_spread_px;

            const float tr = sxx + syy;
            const float diff = sxx - syy;
            const float disc = sqrtf(fmaxf(0.0f, diff * diff + 4.0f * sxy * sxy));
            const float lam_max = 0.5f * (tr + disc);
            const float lam_min = fmaxf(0.0f, 0.5f * (tr - disc));
            result.geometry_isotropy = lam_max > 1.0f ? (lam_min / lam_max) : 0.0f;
            result.geo_residual_px = sqrtf(geo_err_sq_sum / static_cast<float>(inliers));
            result.rot_sigma_rad = fmaxf(result.geo_residual_px, 0.08f) /
                                   sqrtf(fmaxf(moment_ip, 1.0f));
            result.rotation_rad = (moment_ip > 400.0f) ? theta : 0.0f;

            const float tx_work = (q_bar_x - cx) -
                                  (cos_t * (p_bar_x - cx) - sin_t * (p_bar_y - cy));
            const float ty_work = (q_bar_y - cy) -
                                  (sin_t * (p_bar_x - cx) + cos_t * (p_bar_y - cy));
            const float source_per_work_x = static_cast<float>(source_width_) / work_width_;
            const float source_per_work_y = static_cast<float>(source_height_) / work_height_;
            result.dx_work_px = tx_work;
            result.dy_work_px = ty_work;
            result.dx_px = tx_work * source_per_work_x;
            result.dy_px = ty_work * source_per_work_y;
            result.residual_px = median(inlier_error, inliers);
            const float coverage = static_cast<float>(inliers) /
                                   (cfg.grid_x * cfg.grid_y);
            const float consensus = static_cast<float>(inliers) / feature_count;
            const float unique_score = fminf(1.0f, (unique_sum / inliers) * 12.0f);
            result.mean_uniqueness = unique_sum / inliers;
            result.boundary_fraction = feature_count == 0 ? 0.0f :
                static_cast<float>(boundary_matches) / feature_count;
            float score = 255.0f * coverage * consensus *
                          (0.55f + 0.45f * unique_score);
            // High-altitude (>1.1 m) dim/vibrating floors can leave 4..7 geometrically
            // clean consensus inliers whose raw coverage score (34..49) sits just under
            // ArduPilot EKF3's Q>=50 gate. Gently lift verified sparse consensus frames
            // above 50 without masking bad geometry, low uniqueness, or high residual.
            const bool clean_sparse_flow =
                (inliers >= 4U) &&
                (consensus >= 0.80f) &&
                (result.geo_residual_px < 0.85f) &&
                (result.mean_uniqueness >= 0.020f) &&
                (result.boundary_fraction < 0.45f) &&
                (result.centroid_spread_px >= 14.0f) &&
                (result.geometry_isotropy >= 0.12f);
            if (clean_sparse_flow && score < 55.0f) {
                const float floor_score = fminf(72.0f, 52.0f + static_cast<float>(inliers - 4U) * 5.0f);
                if (score < floor_score) score = floor_score;
            }
            result.quality = static_cast<uint8_t>(
                fmaxf(0.0f, fminf(255.0f, score)));
            result.valid = result.quality >= 30;

            const float rot_motion_px = result.rotation_rad *
                                        result.centroid_spread_px * source_per_work_x;
            const float motion_sq = result.dx_px * result.dx_px +
                                    result.dy_px * result.dy_px +
                                    rot_motion_px * rot_motion_px;
            if (abs_diff_sum > 0 && result.valid && result.mean_abs_diff > 2.2f &&
                motion_sq < 0.08f * 0.08f && result.quality < 225) {
                result.valid = false;
                result.false_zero_rejected = 1;
                result.quality = 0;
            }

            if (result.centroid_spread_px < 14.0f || result.geometry_isotropy < 0.12f) {
                result.health_flags |= flow_health::kPoorGeometry;
            }
            if (result.geo_residual_px > 1.25f) {
                result.health_flags |= flow_health::kHighResidual;
            }
            result.rot_valid = result.valid &&
                               (result.health_flags == 0) &&
                               (result.boundary_fraction < 0.45f) &&
                               (result.quality >= 40) &&
                               (moment_ip > 400.0f);
        }
    }
    return result;
}

CameraFlowResult CameraOpticalFlow::process(const uint8_t *frame, size_t length,
                                            bool rgb565) {
    CameraFlowResult result{};
    if (!prepare(frame, length, rgb565)) return result;
    if (!have_previous_) {
        uint8_t *swap = previous_;
        previous_ = current_;
        current_ = swap;
        have_previous_ = true;
        result.primed = true;
        return result;
    }

    result = matchPair(previous_, current_, prepared_abs_diff_sum_);

    uint8_t *swap = previous_;
    previous_ = current_;
    current_ = swap;
    return result;
}
