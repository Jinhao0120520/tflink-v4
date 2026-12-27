#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <limits>
#include "../src/ground_field_session.h"
#include "../src/uwb_position_solver.h"

using State = uwb_proto::AnchorState;
using Guard = uwb_pos::GroundFieldSession;

static void hello(Guard& field, unsigned node, uint32_t session, State state,
                  uint32_t uptime, uint32_t received, bool chip = true) {
    uwb_proto::HelloPkt p{};
    p.hdr.src_node = node;
    p.chip_ok = chip;
    p.state = static_cast<uint8_t>(state);
    p.session_id = session;
    p.uptime_ms = uptime;
    field.observe(p, received, received);
}

static uwb_proto::GeometryLockPkt map(uint32_t session) {
    uwb_proto::GeometryLockPkt p{};
    p.hdr.src_node = p.coordinator_id = 1;
    p.session_id = session;
    p.locked = 1;
    p.anchor_count = 4;
    p.valid_mask = 15;
    const bool previousVenue = session == 100;
    p.x_cm[0] = previousVenue ? 811.f : 510.f;
    p.x_cm[1] = previousVenue ? 175.f : 130.f;
    p.x_cm[2] = previousVenue ? 584.f : 400.f;
    p.y_cm[1] = previousVenue ? -347.f : -210.f;
    p.y_cm[2] = previousVenue ? 341.f : 270.f;
    p.z_cm[0] = 51.52f; p.z_cm[1] = 51.2f;
    p.z_cm[2] = 75.2f; p.z_cm[3] = 49.2f;
    p.closure_err_cm = 3.0f; p.rms_err_cm = 0.8f;
    return p;
}

static void lockedPair(Guard& field, uint32_t session, uint32_t t) {
    hello(field, 1, session, State::Locked, t, t);
    hello(field, 1, session, State::Locked, t + 250, t + 250);
}

int main() {
    Guard f;
    const auto oldMap = map(100);
    const auto newMap = map(724900);
    assert(!f.current(10) && !f.accept(oldMap,10,10));
    assert(f.diagnosticRange(134.5f,5,10,0) == 134.5f);
    assert(std::isnan(f.diagnosticRange(134.5f,5,500,0)));
    assert(std::isnan(f.diagnosticRange(134.5f,0,10,0)));
    assert(std::isnan(f.diagnosticRange(134.5f,5,10,100)));
    for (unsigned n = 2; n <= 4; ++n) hello(f,n,100,State::Locked,9000,100);
    assert(!f.current(100) && !f.accept(oldMap,100,100));

    lockedPair(f,100,500);
    auto partial = oldMap;
    partial.anchor_count = 3; partial.valid_mask = 14;
    assert(!f.accept(partial,750,750));
    partial = oldMap; partial.hdr.src_node = 2;
    assert(!f.accept(partial,750,750));
    partial = oldMap; partial.coordinator_id = 2;
    assert(!f.accept(partial,750,750));
    partial = oldMap; partial.y_cm[2] = std::numeric_limits<float>::quiet_NaN();
    assert(!f.accept(partial,750,750));
    partial = oldMap;
    for (unsigned i = 0; i < 4; ++i) partial.x_cm[i] = partial.y_cm[i] = partial.z_cm[i] = 0;
    assert(!f.accept(partial,750,750));
    partial = oldMap; partial.y_cm[1] = 0; // distinct physical points, collinear ABD
    assert(!f.accept(partial,750,750));
    partial = oldMap;
    partial.x_cm[2] = partial.x_cm[1]; partial.y_cm[2] = partial.y_cm[1]; partial.z_cm[2] = partial.z_cm[1];
    assert(!f.accept(partial,750,750));
    partial = oldMap; partial.closure_err_cm = -0.1f;
    assert(!f.accept(partial,750,750));
    partial = oldMap; partial.closure_err_cm = 8.01f;
    assert(!f.accept(partial,750,750));
    partial = oldMap; partial.rms_err_cm = 5.01f;
    assert(!f.accept(partial,750,750));
    partial = oldMap; partial.rms_err_cm = std::numeric_limits<float>::infinity();
    assert(!f.accept(partial,750,750));
    partial = oldMap; partial.closure_err_cm = 8; partial.rms_err_cm = 5;
    assert(f.accept(partial,750,750));
    assert(f.accept(oldMap,750,750) && f.current(751));
    assert(!f.rangeFromMap(749,760) && f.rangeFromMap(759,760));
    hello(f,1,100,State::Survey,700,800);
    assert(f.current(800));  // delayed pre-lock Hello for this same survey

    // A restarts in the next venue with an unrelated session and lower uptime.
    hello(f,1,724900,State::Discover,50,1000);
    assert(!f.current(1000));
    assert(f.diagnosticRange(201.f,980,1000,0) == 201.f);
    hello(f,1,724900,State::Survey,150,1100);
    hello(f,1,100,State::Locked,850,1150);
    assert(!f.accept(oldMap,1150,1150) && !f.accept(newMap,1150,1150));
    hello(f,1,724900,State::Locked,500,1450);
    hello(f,1,724900,State::Locked,500,1500); // duplicate cannot grant a lease
    assert(!f.accept(newMap,1500,1500));
    hello(f,1,724900,State::Locked,750,1700);
    assert(!f.accept(oldMap,1700,1700));
    assert(f.accept(newMap,1700,1700));
    assert(!f.rangeFromMap(1699,1710) && f.rangeFromMap(1705,1710));
    assert(std::isnan(f.diagnosticRange(201.f,1699,1710,newMap.session_id)));
    assert(f.diagnosticRange(205.f,1705,1710,newMap.session_id) == 205.f);
    assert(std::isnan(f.diagnosticRange(205.f,1705,1710,oldMap.session_id)));
    // All four cache entries are under 450 ms old; only D was actually
    // measured after this field's lock. This session must not inherit A/B/C.
    const uint32_t transitioning[4] = {1680,1699,1700,1705};
    unsigned currentRanges = 0;
    for (unsigned i = 0; i < 4; ++i) {
        if (f.rangeFromMap(transitioning[i],1710)) currentRanges |= 1U << i;
    }
    assert(currentRanges == 8 && !f.rangeFromMap(1705,6200));
    hello(f,1,100,State::Survey,950,1750);
    assert(f.current(1750));

    // A has gone completely silent. All three independent current-session
    // followers sustain this already established map even across both A timeouts.
    for (uint32_t t = 2000; t <= 7500; t += 250) {
        for (unsigned n = 2; n <= 4; ++n) hello(f,n,724900,State::Locked,t,t);
        assert(f.current(t));
    }
    // Three tag slants (BCD) continue to produce a position with this four-node map.
    uwb_pos::AnchorGeometry geo{};
    geo.locked = true; geo.session_id = 724900; geo.anchor_count = 4; geo.valid_mask = 15;
    float ranges[4];
    for (unsigned i = 0; i < 4; ++i) {
        geo.x_cm[i] = newMap.x_cm[i];
        geo.y_cm[i] = newMap.y_cm[i];
        geo.z_cm[i] = newMap.z_cm[i];
        ranges[i] = std::hypot(std::hypot(geo.x_cm[i]-100,geo.y_cm[i]-80),geo.z_cm[i]-55);
    }
    uint8_t mask = 0;
    const uint32_t stamp[4] = {7000,7490,7480,7470};
    for (unsigned i = 0; i < 4; ++i) if (f.rangeFromMap(stamp[i],7500)) mask |= 1U << i;
    assert(mask == 14);
    uwb_pos::PositionTracker tracker;
    const auto fix = tracker.update(geo,ranges,mask,55,7500);
    assert(fix.valid && fix.used_count == 3);
    // Ideal slants from an independently supplied fixture height. This only
    // checks subset indexing and geometry, not field-measured accuracy.
    const uint8_t triples[] = {7, 11, 13, 14}; // ABC, ABD, ACD, BCD
    uint32_t sampleMs = 7500;
    for (uint8_t triple : triples) {
        sampleMs += 100;
        uwb_pos::PositionTracker cold;
        const auto first = cold.update(geo,ranges,triple,55,sampleMs);
        const auto switched = tracker.update(geo,ranges,triple,55,sampleMs);
        for (const auto* out : {&first, &switched}) {
            assert(out->valid && out->used_count == 3 && out->used_mask == triple);
            assert(std::hypot(out->filt_x_cm - 100, out->filt_y_cm - 80) < 0.01f);
            assert(std::fabs(out->filt_z_cm - 55) < 0.01f);
        }
    }

    // D's identical uptime replay cannot keep the quorum fresh.
    for (uint32_t t = 7750; t <= 9750; t += 250) {
        hello(f,2,724900,State::Locked,t,t);
        hello(f,3,724900,State::Locked,t,t);
        hello(f,4,724900,State::Locked,7500,t);
    }
    assert(!f.current(9750));
    f.forgetLock();  // called by the firmware as soon as the lease expires
    for (unsigned n = 2; n <= 4; ++n) hello(f,n,724900,State::Locked,10000,10000);
    assert(!f.current(10000) && !f.accept(newMap,10000,10000));
    lockedPair(f,724900,10300);
    assert(f.accept(newMap,10700,10700));

    // Clock rollover within one coordinator uptime does not create a new site.
    Guard rollover;
    hello(rollover,1,31,State::Locked,0xffffff80U,0xffffff80U);
    hello(rollover,1,31,State::Locked,128,128);
    assert(rollover.accept(map(31),130,130));
    assert(rollover.rangeFromMap(141,150));
    std::puts("ground field session cases passed");
}
