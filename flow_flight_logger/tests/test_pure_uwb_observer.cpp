#include "../src/pure_uwb_observer.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <limits>

using namespace pure_uwb;

static void range_to(const Map &m, Point p, Range r[4]) {
    for (int i = 0; i < 4; i++)
        r[i] = {m.session, 100, detail::norm(detail::sub(m.anchor[i], p))};
}

int main(int argc, char **argv) {
    if (argc == 2 && std::strcmp(argv[1], "--replay") == 0) {
        Map m{};
        m.verified = true;
        unsigned session;
        if (std::scanf("%u", &session) != 1)
            return 2;
        m.session = session;
        for (auto &a : m.anchor)
            if (std::scanf("%lf %lf %lf", &a.x, &a.y, &a.z) != 3)
                return 2;
        unsigned now, mask;
        while (std::scanf("%u %u", &now, &mask) == 2) {
            Range r[4];
            for (int i = 0; i < 4; i++) {
                double cm;
                if (std::scanf("%lf", &cm) != 1)
                    return 2;
                r[i] = {mask & (1u << i) ? m.session : 0u, now, cm};
            }
            const auto out = observe(m, r, now, 450);
            std::printf("%u %u %u %u", out.mask, out.count, out.below_floor,
                        static_cast<unsigned>(out.status));
            for (unsigned i = 0; i < out.count; i++) {
                const auto &c = out.candidates[i];
                std::printf(" %.9f %.9f %.9f %.9f %.9f", c.point.x, c.point.y, c.point.z, c.rms_cm,
                            c.vertical_noise_gain);
            }
            for (unsigned i = 0; i < out.below_floor; i++)
                std::printf(" %.9f", out.below_floor_z_cm[i]);
            std::puts("");
        }
        return 0;
    }
    const Map flat = {true, 41, {{0, 0, 50}, {400, 0, 50}, {0, 400, 50}, {400, 400, 50}}};
    Range r[4];
    const Point p = {100, 140, 20};
    range_to(flat, p, r);
    auto o = observe(flat, r, 110, 450);
    assert(o.status == Status::MultipleCandidates && o.count == 2 && o.mask == 15);
    assert(std::abs(o.candidates[0].point.z - 20) < 1e-4 && std::abs(o.candidates[1].point.z - 80) < 1e-4);
    for (const unsigned mask : {7u, 11u, 13u, 14u}) {
        range_to(flat, p, r);
        for (int i = 0; i < 4; i++)
            if (!(mask & (1u << i)))
                r[i].session = 42;
        o = observe(flat, r, 110, 450);
        assert(o.mask == mask && o.count == 2 && o.status == Status::MultipleCandidates);
    }
    range_to(flat, {100, 140, 50}, r);
    r[0].cm = std::numeric_limits<double>::quiet_NaN();
    o = observe(flat, r, 110, 450);
    assert(o.count == 1 && o.candidates[0].weak_vertical_geometry);
    assert(o.status == Status::WeakGeometry);
    r[1].stamp_ms = 111;
    assert(observe(flat, r, 110, 450).status == Status::TooFewRanges);
    r[1].stamp_ms = 0xfffffffeu;
    r[2].stamp_ms = r[3].stamp_ms = 5;
    assert(observe(flat, r, 10, 30).mask == 14);
    assert(observe(flat, r, 1000, 30).status == Status::TooFewRanges);
    Map invalid = flat;
    invalid.verified = false;
    assert(observe(invalid, r, 10, 30).status == Status::InvalidMap);
    invalid = flat;
    invalid.anchor[1] = flat.anchor[0];
    assert(observe(invalid, r, 10, 30).status == Status::InvalidMap);
    const Map line = {true, 42, {{0, 0, 50}, {200, 0, 50}, {400, 0, 50}, {600, 0, 50}}};
    range_to(line, {125, 60, 130}, r);
    assert(observe(line, r, 110, 450).status == Status::WeakGeometry);
    for (auto &v : r)
        v = {flat.session, 100, 1};
    r[3].session = 0;
    assert(observe(flat, r, 110, 450).status == Status::NoIntersection);
    const Map tall = {true, 43, {{0, 0, 0}, {400, 0, 45}, {0, 420, 120}, {175, 125, 290}}};
    range_to(tall, {160, 170, 200}, r);
    o = observe(tall, r, 110, 450, 0, 0.01);
    assert(o.status == Status::OneCandidate && o.count >= 1);
    bool found = false;
    for (unsigned i = 0; i < o.count; i++)
        if (detail::norm(detail::sub(o.candidates[i].point, {160, 170, 200})) < 1e-4)
            found = true;
    assert(found);
    const Map old = {
        true, 44, {{811.3, 0, 51.52}, {174.7, -346.6, 51.2}, {583.8, 341.2, 75.2}, {0, 0, 49.2}}};
    const double median[] = {125.2, 741.6, 352.4, 784.8};
    for (int i = 0; i < 4; i++)
        r[i] = {44, 100, median[i]};
    o = observe(old, r, 110, 450);
    assert(o.count == 2);
    assert(o.candidates[0].floor_boundary && std::abs(o.candidates[0].rms_cm - 14.965871) < 1e-4);
    assert(std::abs(o.candidates[1].point.z - 156.08827) < 1e-3 &&
           std::abs(o.candidates[1].rms_cm - 3.219726) < 1e-4);
    assert(observe(old, r, 110, 450, 0, 1).status == Status::ResidualTooHigh);
    std::puts("PASS pure UWB mask, session, age, wrap, mirrors, weak geometry, true floor constraint, "
              "four-slant SciPy fixture.");
}
