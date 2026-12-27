#pragma once

// Ground-bench observation only. Coordinates and slant distances in cm, Z up.
// No FC, radio, vehicle commands, state estimator, prior height, or heap use.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace pure_uwb {
struct Point {
    double x, y, z;
};
struct Map {
    bool verified;
    uint32_t session;
    Point anchor[4];
};
struct Range {
    uint32_t session, stamp_ms;
    double cm;
};
enum class Status {
    InvalidMap,
    TooFewRanges,
    WeakGeometry,
    NoIntersection,
    BelowFloor,
    NoConvergedFit,
    ResidualTooHigh,
    OneCandidate,
    MultipleCandidates
};
struct Candidate {
    Point point;
    double rms_cm;
    // Linearized Z standard-deviation multiplier for independent, equally noisy
    // slants. Infinity means no first-order vertical resolution after fitting XY.
    double vertical_noise_gain;
    bool floor_boundary, weak_vertical_geometry;
};
struct Result {
    Status status = Status::InvalidMap;
    uint8_t mask = 0, range_count = 0, count = 0, below_floor = 0;
    double below_floor_z_cm[2] = {};
    double best_triangle_relative_area = 0;
    Candidate candidates[10] = {};
};
namespace detail {
inline Point sub(Point a, Point b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
inline Point add(Point a, Point b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
inline Point mul(Point p, double k) {
    return {p.x * k, p.y * k, p.z * k};
}
inline double dot(Point a, Point b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline Point cross(Point a, Point b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double norm(Point p) {
    return std::sqrt(dot(p, p));
}
inline bool finite(Point p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

struct Triangle {
    double area = 0, baseline = 0;
    bool usable = false;
    Point foot{}, normal{}, root[2]{};
    unsigned roots = 0;
};
inline Triangle sphere_triplet(const Map &m, const Range r[4], int i, int j, int k) {
    Triangle t;
    const double ab = norm(sub(m.anchor[i], m.anchor[j])), ac = norm(sub(m.anchor[i], m.anchor[k])),
                 bc = norm(sub(m.anchor[j], m.anchor[k]));
    if (ac > ab && ac >= bc)
        std::swap(j, k);
    else if (bc > ab && bc >= ac)
        std::swap(i, k);
    const Point a = m.anchor[i];
    const double side = norm(sub(m.anchor[j], a));
    if (!(side > 1e-7))
        return t;
    const Point ex = mul(sub(m.anchor[j], a), 1 / side);
    const Point third = mul(sub(m.anchor[k], a), 1 / side);
    const Point normal = cross(ex, third);
    t.area = norm(normal);
    t.baseline = side;
    // Reject triangles with less than 0.1% altitude relative to their longest side.
    if (!(t.area > 1e-3))
        return t;
    t.normal = mul(normal, 1 / t.area);
    const Point ey = cross(t.normal, ex);
    const double ri = r[i].cm / side, rj = r[j].cm / side, rk = r[k].cm / side;
    const double x = ((ri - rj) * (ri + rj) + 1) / 2;
    const double y = ((ri - rk) * (ri + rk) + dot(third, third) - 2 * x * dot(third, ex)) / (2 * t.area);
    t.foot = add(a, mul(add(mul(ex, x), mul(ey, y)), side));
    if (!finite(t.foot))
        return t;
    t.usable = true;
    const double h2 = ri * ri - x * x - y * y;
    const double tol =
        64 * std::numeric_limits<double>::epsilon() * std::max(1., std::max(ri * ri, x * x + y * y));
    if (h2 < -tol)
        return t;
    if (h2 <= tol) {
        t.root[0] = t.foot;
        t.roots = 1;
        return t;
    }
    const Point offset = mul(t.normal, side * std::sqrt(h2));
    t.root[0] = sub(t.foot, offset);
    t.root[1] = add(t.foot, offset);
    t.roots = 2;
    return t;
}

struct Linearization {
    double cost = 0, h[3][3] = {}, g[3] = {};
};
inline Linearization linearize(const Map &m, const Range r[4], uint8_t mask, Point p) {
    Linearization s;
    for (int i = 0; i < 4; i++)
        if (mask & (1u << i)) {
            const Point v = sub(p, m.anchor[i]);
            const double d = norm(v), e = d - r[i].cm;
            s.cost += e * e;
            if (d < 1e-10)
                continue;
            const double j[3] = {v.x / d, v.y / d, v.z / d};
            for (int a = 0; a < 3; a++) {
                s.g[a] += j[a] * e;
                for (int b = 0; b < 3; b++)
                    s.h[a][b] += j[a] * j[b];
            }
        }
    return s;
}
inline double noise_gain(const Linearization &s) {
    const auto &h = s.h;
    const double det = h[0][0] * h[1][1] - h[0][1] * h[0][1];
    if (!(det > 1e-12))
        return std::numeric_limits<double>::infinity();
    const double z =
        h[2][2] -
        (h[1][1] * h[0][2] * h[0][2] - 2 * h[0][1] * h[0][2] * h[1][2] + h[0][0] * h[1][2] * h[1][2]) / det;
    return z > 1e-12 ? 1 / std::sqrt(z) : std::numeric_limits<double>::infinity();
}
inline bool solve_step(const Linearization &s, double damping, bool floor_active, double out[3]) {
    double a[3][4] = {};
    const int n = floor_active ? 2 : 3;
    for (int i = 0; i < n; i++) {
        for (int k = 0; k < n; k++)
            a[i][k] = s.h[i][k] + (i == k ? damping : 0);
        a[i][n] = -s.g[i];
    }
    for (int k = 0; k < n; k++) {
        int p = k;
        for (int j = k + 1; j < n; j++)
            if (std::abs(a[j][k]) > std::abs(a[p][k]))
                p = j;
        if (!(std::abs(a[p][k]) > 1e-14))
            return false;
        for (int j = k; j <= n; j++)
            std::swap(a[k][j], a[p][j]);
        for (int j = k + 1; j < n; j++) {
            const double f = a[j][k] / a[k][k];
            for (int l = k; l <= n; l++)
                a[j][l] -= f * a[k][l];
        }
    }
    for (int i = n - 1; i >= 0; i--) {
        double v = a[i][n];
        for (int j = i + 1; j < n; j++)
            v -= a[i][j] * out[j];
        out[i] = v / a[i][i];
    }
    return true;
}
inline bool refine(const Map &m, const Range r[4], uint8_t mask, double floor, Point &p) {
    p.z = std::max(p.z, floor);
    double lambda = 1e-4;
    for (int it = 0; it < 75; it++) {
        const auto s = linearize(m, r, mask, p);
        const bool active = p.z <= floor + 1e-8 && s.g[2] > 0;
        if (std::max(std::abs(s.g[0]), std::max(std::abs(s.g[1]), active ? 0. : std::abs(s.g[2]))) < 1e-5)
            return true;
        double step[3] = {};
        if (!solve_step(s, lambda, active, step))
            return false;
        const Point trial = {p.x + step[0], p.y + step[1], std::max(floor, p.z + step[2])};
        const double new_cost = linearize(m, r, mask, trial).cost;
        if (finite(trial) && new_cost < s.cost) {
            p = trial;
            lambda = std::max(1e-10, lambda / 3);
        } else {
            lambda *= 8;
            if (lambda > 1e12)
                break;
        }
    }
    const auto s = linearize(m, r, mask, p);
    return std::abs(s.g[0]) < 1e-4 && std::abs(s.g[1]) < 1e-4 &&
           (std::abs(s.g[2]) < 1e-4 || (p.z <= floor + 1e-8 && s.g[2] >= 0));
}
inline void add_candidate(Result &out, const Map &m, const Range r[4], Point p, double floor) {
    if (!finite(p))
        return;
    const auto s = linearize(m, r, out.mask, p);
    const double gain = noise_gain(s);
    const Candidate c = {p, std::sqrt(s.cost / out.range_count), gain, std::abs(p.z - floor) < 1e-7,
                         gain > 20.};
    if (out.range_count == 4) {
        // Reject a stationary saddle. On the floor with positive inward cost
        // slope, only tangent directions must have nonnegative curvature.
        double h[3][3] = {};
        for (int i = 0; i < 4; i++) {
            const Point v = sub(p, m.anchor[i]);
            const double d = norm(v);
            if (d < 1e-9)
                return;
            const double w = r[i].cm / d, j[3] = {v.x / d, v.y / d, v.z / d};
            for (int a = 0; a < 3; a++)
                for (int b = 0; b < 3; b++)
                    h[a][b] += (a == b ? 1 - w : 0) + w * j[a] * j[b];
        }
        const int dims = c.floor_boundary && s.g[2] > 1e-5 ? 2 : 3;
        for (int a = 0; a < dims; a++) {
            if (h[a][a] < -1e-7)
                return;
            for (int b = 0; b < a; b++)
                if (h[a][a] * h[b][b] - h[a][b] * h[a][b] < -1e-7)
                    return;
        }
        const double det = h[0][0] * (h[1][1] * h[2][2] - h[1][2] * h[1][2]) -
                           h[0][1] * (h[0][1] * h[2][2] - h[0][2] * h[1][2]) +
                           h[0][2] * (h[0][1] * h[1][2] - h[0][2] * h[1][1]);
        if (dims == 3 && det < -1e-7)
            return;
    }
    for (unsigned i = 0; i < out.count; i++)
        if (norm(sub(p, out.candidates[i].point)) < 1e-3) {
            if (c.rms_cm < out.candidates[i].rms_cm)
                out.candidates[i] = c;
            return;
        }
    if (out.count < 10)
        out.candidates[out.count++] = c;
}
} // namespace detail

// Caller must supply the surveyed, verified map and the session that actually
// produced each range. stamp_ms and now_ms use the same local uint32_t clock.
// Optional rms_limit_cm is a caller's independent tolerance, not an accuracy estimate.
inline Result observe(const Map &map, const Range ranges[4], uint32_t now_ms, uint32_t max_age_ms,
                      double floor_cm = 0, double rms_limit_cm = std::numeric_limits<double>::infinity()) {
    using namespace detail;
    Result out;
    if (!map.verified || !map.session || !ranges || !std::isfinite(floor_cm) || !(rms_limit_cm >= 0) ||
        max_age_ms >= 0x80000000u)
        return out;
    for (int i = 0; i < 4; i++) {
        if (!finite(map.anchor[i]))
            return out;
        for (int j = 0; j < i; j++)
            if (norm(sub(map.anchor[i], map.anchor[j])) < 1e-7)
                return out;
        if (ranges[i].session == map.session && uint32_t(now_ms - ranges[i].stamp_ms) <= max_age_ms &&
            std::isfinite(ranges[i].cm) && ranges[i].cm > 0) {
            out.mask |= 1u << i;
            ++out.range_count;
        }
    }
    if (out.range_count < 3) {
        out.status = Status::TooFewRanges;
        return out;
    }
    for (int omit = 0; omit < 4; omit++) {
        int indices[3] = {}, n = 0;
        for (int i = 0; i < 4; i++)
            if (i != omit && (out.mask & (1u << i)))
                indices[n++] = i;
        if (n != 3)
            continue;
        const auto t = sphere_triplet(map, ranges, indices[0], indices[1], indices[2]);
        out.best_triangle_relative_area = std::max(out.best_triangle_relative_area, t.area);
        if (!t.usable)
            continue;
        if (out.range_count == 3) {
            for (unsigned i = 0; i < t.roots; i++) {
                Point p = t.root[i];
                if (p.z < floor_cm - 1e-7)
                    out.below_floor_z_cm[out.below_floor++] = p.z;
                else {
                    p.z = std::max(p.z, floor_cm);
                    add_candidate(out, map, ranges, p, floor_cm);
                }
            }
        } else {
            // Mirror seeds cover both sides of each anchor plane. With noisy
            // nonintersecting spheres use their radical-plane foot and normal.
            // These starting guesses come solely from the map and raw ranges.
            for (unsigned i = 0; i < 2; i++) {
                Point p =
                    t.roots == 2 ? t.root[i] : add(t.foot, mul(t.normal, (i ? 1. : -1.) * .2 * t.baseline));
                if (refine(map, ranges, out.mask, floor_cm, p))
                    add_candidate(out, map, ranges, p, floor_cm);
            }
        }
    }
    if (!out.count) {
        out.status = out.best_triangle_relative_area <= 1e-3 ? Status::WeakGeometry
                     : out.below_floor                       ? Status::BelowFloor
                     : out.range_count == 3                  ? Status::NoIntersection
                                                             : Status::NoConvergedFit;
        return out;
    }
    std::sort(out.candidates, out.candidates + out.count,
              [](const Candidate &a, const Candidate &b) { return a.point.z < b.point.z; });
    unsigned plausible = 0;
    bool any_resolved = false;
    for (unsigned i = 0; i < out.count; i++)
        if (out.candidates[i].rms_cm <= rms_limit_cm) {
            ++plausible;
            any_resolved |= !out.candidates[i].weak_vertical_geometry;
        }
    out.status = !plausible      ? Status::ResidualTooHigh
                 : !any_resolved ? Status::WeakGeometry
                 : plausible > 1 ? Status::MultipleCandidates
                                 : Status::OneCandidate;
    return out;
}
} // namespace pure_uwb
