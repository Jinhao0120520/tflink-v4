#include "nav_write_gate.h"
#include <cassert>
#include <cstdio>
#include <limits>
using namespace nav_write;
int main() {
    const Input ok{true,true,true,0.01f,0.25f};
    auto miss=ok; miss.present=false;
    auto stale=ok; stale.fresh=false;
    auto jump=ok; jump.disagreement=2;
    auto nan=ok; nan.disagreement=std::numeric_limits<float>::quiet_NaN();
    auto limit=ok; limit.limit=0;
    auto bad=ok; bad.producer_valid=false;
    auto a=assess_separately(miss,ok,ok);
    assert(a.position==Reason::Missing && a.heading==Reason::Accepted && a.flow_velocity==Reason::Accepted);
    auto b=assess_separately(ok,jump,stale);
    assert(b.position==Reason::Accepted && b.heading==Reason::Jump && b.flow_velocity==Reason::Stale);
    for (int i=0;i<4;++i) assert(assess(jump)==Reason::Jump);
    assert(assess(nan)==Reason::Invalid && assess(bad)==Reason::Invalid && assess(limit)==Reason::BadLimit);
    constexpr float deg=0.01745329251994f;
    assert(std::fabs(yaw_disagreement_rad(1*deg,359*deg)-2*deg)<0.0001f);
    assert(std::fabs(yaw_disagreement_rad(359*deg,1*deg)+2*deg)<0.0001f);
    assert(combined_pose(a)==CombinedPose::BlockMissingOrRejectedField);
    assert(combined_pose(b)==CombinedPose::BlockMissingOrRejectedField);
    assert(combined_pose(assess_separately(ok,ok,stale))==CombinedPose::SendBoth);
    std::puts("PASS: independent gates, repeated jump, nonfinite/stale, wraparound, combined-packet containment");
}

