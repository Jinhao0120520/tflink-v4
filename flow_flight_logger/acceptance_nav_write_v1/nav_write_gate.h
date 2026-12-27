#pragma once
#include <cmath>
namespace nav_write {
struct Input {
    bool present;
    bool fresh;
    bool producer_valid;
    float disagreement;
    float limit;  // Caller supplies a separately validated, source-specific bound.
};
enum class Reason { Accepted, Missing, Stale, Invalid, BadLimit, Jump };
inline Reason assess(Input x) {
    if (!x.present) return Reason::Missing;
    if (!x.fresh) return Reason::Stale;
    if (!x.producer_valid || !std::isfinite(x.disagreement)) return Reason::Invalid;
    if (!std::isfinite(x.limit) || x.limit <= 0.0f) return Reason::BadLimit;
    return std::fabs(x.disagreement) > x.limit ? Reason::Jump : Reason::Accepted;
}
inline float yaw_disagreement_rad(float measured, float predicted) {
    return std::remainder(measured - predicted, 6.2831853071795864769f);
}
struct Result { Reason position; Reason heading; Reason flow_velocity; };
inline Result assess_separately(Input position, Input heading, Input flow_velocity) {
    return {assess(position), assess(heading), assess(flow_velocity)};
}
enum class CombinedPose { SendBoth, BlockMissingOrRejectedField };
// Stock combined pose cannot be treated as two independent optional channels.
// This containment check must not be mistaken for a split transport.
inline CombinedPose combined_pose(Result x) {
    return x.position == Reason::Accepted && x.heading == Reason::Accepted ?
        CombinedPose::SendBoth : CombinedPose::BlockMissingOrRejectedField;
}
} // namespace nav_write

