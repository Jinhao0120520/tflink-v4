#pragma once

#include <cmath>
#include <cstdint>

namespace uwb_autosurvey {

// Exact measured pillar antenna heights above floor datum (cm):
// Index 0=A (node1), 1=B (node2), 2=C (node3), 3=D (node4)
constexpr float kDefaultAnchorZCm[4] = { 51.52f, 51.20f, 75.20f, 49.20f };

// 6 undirected pairs over 4 anchors:
// 0:(A,B), 1:(A,C), 2:(A,D), 3:(B,C), 4:(B,D), 5:(C,D)
constexpr uint8_t kEdgePairs[6][2] = {
    {0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 3}, {2, 3}
};

struct EdgeMeasurement {
    float median_cm{0.0f};
    float mad_cm{0.0f};
    uint16_t count{0};
    bool valid{false};
};

struct SurveyResult {
    bool locked{false};
    uint8_t anchor_count{0}; // 4, 3, or 0
    uint8_t valid_mask{0};   // bit 0=A .. bit 3=D
    float x_cm[4]{};
    float y_cm[4]{};
    float z_cm[4]{};
    float closure_err_cm{0.0f};
    float rms_err_cm{0.0f};
    float volume_ratio{0.0f};
    const char* status{"uninitialized"};
};

inline int edgeIndex(uint8_t i, uint8_t j) {
    if (i == j || i >= 4 || j >= 4) return -1;
    if (i > j) {
        uint8_t t = i;
        i = j;
        j = t;
    }
    if (i == 0 && j == 1) return 0;
    if (i == 0 && j == 2) return 1;
    if (i == 0 && j == 3) return 2;
    if (i == 1 && j == 2) return 3;
    if (i == 1 && j == 3) return 4;
    if (i == 2 && j == 3) return 5;
    return -1;
}

namespace detail {

inline float dist3D(const float x[4], const float y[4], const float z[4], int i, int j) {
    const float dx = x[i] - x[j];
    const float dy = y[i] - y[j];
    const float dz = z[i] - z[j];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

inline bool slantToHorizontal(float d_cm, float dz_cm, float& h_out) {
    if (!std::isfinite(d_cm) || d_cm <= std::fabs(dz_cm) + 15.0f) return false;
    const float h2 = d_cm * d_cm - dz_cm * dz_cm;
    if (!(h2 > 30.0f * 30.0f)) return false;
    h_out = std::sqrt(h2);
    return std::isfinite(h_out);
}

// Solves A^T A x = A^T b in double precision for 5 unknowns via Gaussian elimination
inline bool solve5x5(double A[5][5], double b[5], double x[5]) {
    double M[5][6];
    for (int r = 0; r < 5; ++r) {
        for (int c = 0; c < 5; ++c) M[r][c] = A[r][c];
        M[r][5] = b[r];
    }
    for (int col = 0; col < 5; ++col) {
        int piv = col;
        double max_v = std::fabs(M[col][col]);
        for (int r = col + 1; r < 5; ++r) {
            double v = std::fabs(M[r][col]);
            if (v > max_v) {
                max_v = v;
                piv = r;
            }
        }
        if (!(max_v > 1e-12)) return false;
        if (piv != col) {
            for (int k = col; k < 6; ++k) {
                double tmp = M[col][k];
                M[col][k] = M[piv][k];
                M[piv][k] = tmp;
            }
        }
        const double inv_p = 1.0 / M[col][col];
        for (int r = col + 1; r < 5; ++r) {
            const double f = M[r][col] * inv_p;
            for (int k = col; k < 6; ++k) {
                M[r][k] -= f * M[col][k];
            }
        }
    }
    for (int r = 4; r >= 0; --r) {
        double sum = M[r][5];
        for (int c = r + 1; c < 5; ++c) {
            sum -= M[r][c] * x[c];
        }
        x[r] = sum / M[r][r];
    }
    return true;
}

struct BaseABD {
    float x_a;
    float x_b;
    float y_b;
};

// Horizontal distances, after correcting the three slant ranges for the
// configured antenna heights. D is the origin and B defines the +Y side.
inline bool establishBaseABD(float ab, float ad, float bd, BaseABD& base) {
    if (!(ab > 0 && ad > 0 && bd > 0)) return false;
    base.x_a = ad;
    base.x_b = (ad * ad + bd * bd - ab * ab) / (2.0f * ad);
    const float y_b_sq = bd * bd - base.x_b * base.x_b;
    if (!(y_b_sq > 0.0f) || !std::isfinite(y_b_sq)) return false;
    base.y_b = std::sqrt(y_b_sq);
    return true;
}

inline SurveyResult solve4(const EdgeMeasurement edges[6], const float z_cm[4]) {
    SurveyResult res{};
    for (int i = 0; i < 4; ++i) res.z_cm[i] = z_cm[i];

    float h[6]{};
    for (int e = 0; e < 6; ++e) {
        if (!edges[e].valid || edges[e].count < 8) {
            res.status = "missing_edges";
            return res;
        }
        if (!std::isfinite(edges[e].mad_cm) || edges[e].mad_cm > 4.5f) {
            res.status = "high_mad";
            return res;
        }
        const uint8_t i = kEdgePairs[e][0];
        const uint8_t j = kEdgePairs[e][1];
        if (!slantToHorizontal(edges[e].median_cm, z_cm[i] - z_cm[j], h[e])) {
            res.status = "edge_shorter_than_dz";
            return res;
        }
    }

    // Construct ABD first. Only C has two candidates in this working frame.
    BaseABD base{};
    if (!establishBaseABD(h[0], h[2], h[4], base)) {
        res.status = "invalid_ABD_triangle";
        return res;
    }
    const float hDA = h[2];
    const float hDC = h[5];
    const float hAC = h[1];
    const float dBC = edges[3].median_cm;

    const float xC = (hDA * hDA + hDC * hDC - hAC * hAC) / (2.0f * hDA);
    const float yC_sq = hDC * hDC - xC * xC;
    if (!(yC_sq >= 25.0f * 25.0f)) {
        res.status = "collinear";
        return res;
    }
    const float yC = std::sqrt(yC_sq);

    float tx[4] = {base.x_a, base.x_b, xC, 0.0f};
    float ty[4] = {0.0f, base.y_b, yC, 0.0f};
    const float d_plus = dist3D(tx, ty, z_cm, 1, 2);
    const float err_plus = std::fabs(d_plus - dBC);

    ty[2] = -yC;
    const float d_minus = dist3D(tx, ty, z_cm, 1, 2);
    const float err_minus = std::fabs(d_minus - dBC);

    if (err_plus <= 8.0f && err_minus <= 8.0f) {
        res.status = "ambiguous_C_side";
        return res;
    }
    if (err_plus <= err_minus) {
        ty[2] = +yC;
        res.closure_err_cm = err_plus;
    } else {
        res.closure_err_cm = err_minus;
    }

    if (res.closure_err_cm > 8.0f) {
        res.status = "closure_residual_too_high";
        return res;
    }

    // Damped Gauss-Newton 2D polish on 5 free variables:
    // p[0]=xA (idx 0.x), p[1]=xB (idx 1.x), p[2]=yB (idx 1.y), p[3]=xC (idx 2.x), p[4]=yC (idx 2.y)
    // Fixed: D=(0,0), yA=0, z[0..3]
    double p[5] = {tx[0], tx[1], ty[1], tx[2], ty[2]};
    auto evalCost = [&](const double pv[5], double& cost_out) {
        double px[4] = {pv[0], pv[1], pv[3], 0.0};
        double py[4] = {0.0,   pv[2], pv[4], 0.0};
        cost_out = 0.0;
        for (int e = 0; e < 6; ++e) {
            int i = kEdgePairs[e][0];
            int j = kEdgePairs[e][1];
            double dx = px[i] - px[j];
            double dy = py[i] - py[j];
            double dz = static_cast<double>(z_cm[i]) - static_cast<double>(z_cm[j]);
            double d = std::sqrt(dx * dx + dy * dy + dz * dz);
            double r = d - static_cast<double>(edges[e].median_cm);
            cost_out += r * r;
        }
    };

    double cur_cost = 0.0;
    evalCost(p, cur_cost);
    double damp = 1e-4;
    for (int iter = 0; iter < 12; ++iter) {
        double px[4] = {p[0], p[1], p[3], 0.0};
        double py[4] = {0.0,  p[2], p[4], 0.0};
        double H[5][5]{};
        double g[5]{};
        for (int e = 0; e < 6; ++e) {
            int i = kEdgePairs[e][0];
            int j = kEdgePairs[e][1];
            double dx = px[i] - px[j];
            double dy = py[i] - py[j];
            double dz = static_cast<double>(z_cm[i]) - static_cast<double>(z_cm[j]);
            double d = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (d < 1e-6) continue;
            double r = d - static_cast<double>(edges[e].median_cm);
            // Jacobian row J[5] wrt [xA, xB, yB, xC, yC]
            double J[5]{};
            double ux = dx / d;
            double uy = dy / d;
            auto accum = [&](int node, double s) {
                if (node == 0) { J[0] += s * ux; }
                else if (node == 1) { J[1] += s * ux; J[2] += s * uy; }
                else if (node == 2) { J[3] += s * ux; J[4] += s * uy; }
            };
            accum(i, +1.0);
            accum(j, -1.0);
            for (int a = 0; a < 5; ++a) {
                g[a] -= J[a] * r;
                for (int b = 0; b < 5; ++b) {
                    H[a][b] += J[a] * J[b];
                }
            }
        }
        for (int a = 0; a < 5; ++a) H[a][a] += damp;
        double step[5]{};
        if (!solve5x5(H, g, step)) {
            damp *= 10.0;
            continue;
        }
        double cand[5];
        double step_sq = 0.0;
        for (int a = 0; a < 5; ++a) {
            cand[a] = p[a] + step[a];
            step_sq += step[a] * step[a];
        }
        double cand_cost = 0.0;
        evalCost(cand, cand_cost);
        if (cand_cost < cur_cost) {
            for (int a = 0; a < 5; ++a) p[a] = cand[a];
            cur_cost = cand_cost;
            damp = std::fmax(1e-7, damp * 0.3);
            if (step_sq < 1e-6) break;
        } else {
            damp *= 10.0;
        }
    }

    // The airborne frame uses C on +Y. Reflect both points together only at
    // publication; neither the ranges nor the antenna heights change.
    const double native_y_sign = p[4] < 0.0 ? -1.0 : 1.0;
    res.x_cm[0] = static_cast<float>(p[0]);
    res.y_cm[0] = 0.0f;
    res.x_cm[1] = static_cast<float>(p[1]);
    res.y_cm[1] = static_cast<float>(p[2] * native_y_sign);
    res.x_cm[2] = static_cast<float>(p[3]);
    res.y_cm[2] = static_cast<float>(p[4] * native_y_sign);
    res.x_cm[3] = 0.0f;
    res.y_cm[3] = 0.0f;

    if (res.x_cm[0] < 20.0f || res.y_cm[2] < 20.0f) {
        res.status = "collinear";
        return res;
    }

    res.rms_err_cm = static_cast<float>(std::sqrt(cur_cost / 6.0));
    if (!std::isfinite(res.rms_err_cm) || res.rms_err_cm > 5.0f) {
        res.status = "closure_residual_too_high";
        return res;
    }

    // Compute volume ratio matching e_onboard_geometry.h
    double max_edge = 0.0;
    for (int i = 0; i < 4; ++i) {
        for (int j = i + 1; j < 4; ++j) {
            double d = dist3D(res.x_cm, res.y_cm, res.z_cm, i, j);
            if (d > max_edge) max_edge = d;
        }
    }
    const double ux = res.x_cm[1] - res.x_cm[0], uy = res.y_cm[1] - res.y_cm[0], uz = res.z_cm[1] - res.z_cm[0];
    const double vx = res.x_cm[2] - res.x_cm[0], vy = res.y_cm[2] - res.y_cm[0], vz = res.z_cm[2] - res.z_cm[0];
    const double wx = res.x_cm[3] - res.x_cm[0], wy = res.y_cm[3] - res.y_cm[0], wz = res.z_cm[3] - res.z_cm[0];
    const double det = ux * (vy * wz - vz * wy) - uy * (vx * wz - vz * wx) + uz * (vx * wy - vy * wx);
    res.volume_ratio = max_edge > 0.0 ? static_cast<float>(std::fabs(det) / (max_edge * max_edge * max_edge)) : 0.0f;

    res.locked = true;
    res.anchor_count = 4;
    res.valid_mask = 0x0F;
    res.status = "locked_4";
    return res;
}

inline SurveyResult solve3(const EdgeMeasurement edges[6], const float z_cm[4], int p0, int p1, int p2) {
    SurveyResult res{};
    for (int i = 0; i < 4; ++i) res.z_cm[i] = z_cm[i];

    const int e01 = edgeIndex(static_cast<uint8_t>(p0), static_cast<uint8_t>(p1));
    const int e02 = edgeIndex(static_cast<uint8_t>(p0), static_cast<uint8_t>(p2));
    const int e12 = edgeIndex(static_cast<uint8_t>(p1), static_cast<uint8_t>(p2));
    if (e01 < 0 || e02 < 0 || e12 < 0) {
        res.status = "missing_edges";
        return res;
    }
    const int tri[3] = {e01, e02, e12};
    float h[3]{};
    const int pairs[3][2] = {{p0, p1}, {p0, p2}, {p1, p2}};
    for (int k = 0; k < 3; ++k) {
        const auto& em = edges[tri[k]];
        if (!em.valid || em.count < 8) {
            res.status = "missing_edges";
            return res;
        }
        if (!std::isfinite(em.mad_cm) || em.mad_cm > 4.5f) {
            res.status = "high_mad";
            return res;
        }
        if (!slantToHorizontal(em.median_cm, z_cm[pairs[k][0]] - z_cm[pairs[k][1]], h[k])) {
            res.status = "edge_shorter_than_dz";
            return res;
        }
    }

    const float h01 = h[0], h02 = h[1], h12 = h[2];
    const float x2 = (h01 * h01 + h02 * h02 - h12 * h12) / (2.0f * h01);
    const float y2_sq = h02 * h02 - x2 * x2;
    if (!(y2_sq >= 25.0f * 25.0f)) {
        res.status = "collinear";
        return res;
    }

    res.x_cm[p0] = 0.0f;
    res.y_cm[p0] = 0.0f;
    res.x_cm[p1] = h01;
    res.y_cm[p1] = 0.0f;
    res.x_cm[p2] = x2;
    res.y_cm[p2] = std::sqrt(y2_sq);

    double sq = 0.0;
    for (int k = 0; k < 3; ++k) {
        double d = dist3D(res.x_cm, res.y_cm, res.z_cm, pairs[k][0], pairs[k][1]);
        double err = d - edges[tri[k]].median_cm;
        sq += err * err;
    }
    res.rms_err_cm = static_cast<float>(std::sqrt(sq / 3.0));
    res.closure_err_cm = res.rms_err_cm;
    if (!(res.rms_err_cm < 1.0f)) {
        res.status = "closure_residual_too_high";
        return res;
    }

    res.locked = true;
    res.anchor_count = 3;
    res.valid_mask = static_cast<uint8_t>((1u << p0) | (1u << p1) | (1u << p2));
    res.status = "locked_3_triangle";
    return res;
}

} // namespace detail

inline SurveyResult solveAutoSurvey(const EdgeMeasurement edges[6],
                                    const float z_cm[4] = kDefaultAnchorZCm) {
    bool all6 = true;
    for (int e = 0; e < 6; ++e) {
        if (!edges[e].valid || edges[e].count < 8) {
            all6 = false;
            break;
        }
    }
    if (all6) {
        return detail::solve4(edges, z_cm);
    }

    // Try 3-anchor triangle fallback in priority order: prefer D-A-C, A-B-C, D-B-C, D-A-B
    const int candidates[4][3] = {
        {3, 0, 2}, // D, A, C (has C height offset)
        {0, 1, 2}, // A, B, C
        {3, 1, 2}, // D, B, C
        {3, 0, 1}, // D, A, B
    };
    SurveyResult best_fail{};
    best_fail.status = "missing_edges";
    for (int c = 0; c < 4; ++c) {
        int p0 = candidates[c][0], p1 = candidates[c][1], p2 = candidates[c][2];
        int e01 = edgeIndex(p0, p1), e02 = edgeIndex(p0, p2), e12 = edgeIndex(p1, p2);
        if (edges[e01].valid && edges[e02].valid && edges[e12].valid) {
            SurveyResult r = detail::solve3(edges, z_cm, p0, p1, p2);
            if (r.locked) return r;
            best_fail = r;
        }
    }
    return best_fail;
}

} // namespace uwb_autosurvey
