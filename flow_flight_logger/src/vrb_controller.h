#pragma once

#include <math.h>
#include <stdint.h>

namespace vrb {

// ============================================================================
// Virtual Rigid Body (VRB) v5 — Decoupled Ground-Centroid + Equal-Triangle
// RANGE + orbit2 Controller (based on Codex 8,082-run digital twin & orbit2)
// Top-down geometry (all noses pointing +N, centroid at (0, 0), R = L / sqrt(3)):
//   Vertex 0 — C (Node 7, Front Apex, Nose LED):          (+R,     0)
//   Vertex 1 — A (Node 5, Right-Rear, RC Repeater, BR):   (-0.5*R, +0.5*L)
//   Vertex 2 — B (Node 6, Left-Rear, BL):                 (-0.5*R, -0.5*L)
// Edges:
//   0 = AB (vtx 1 <-> 2), 1 = AC (vtx 1 <-> 0), 2 = BC (vtx 2 <-> 0)
// Chirality locked CW: C -> A -> B (CCW: C -> B -> A) in NED (+N, +E, +D).
// Header-only C++17 with no Arduino dependencies (safe for host tests).
// ============================================================================

constexpr float kSqrt3 = 1.7320508f;
constexpr float kGravity = 9.80665f;
constexpr float kLMin = 0.95f;             // Min side length (avoid downwash interaction)
constexpr float kLMax = 2.00f;             // Max indoor side length
constexpr float kStopSepM = 0.70f;         // Hard proximity stop separation (m)
constexpr float kAFleetMax = 0.90f;        // m/s^2 indoor translation ramp cap
constexpr float kDLRateMax = 0.25f;        // m/s synchronized scaling rate cap
constexpr float kOmegaMax = 0.26f;         // rad/s (~15 deg/s) smooth fixed-heading orbit cap
constexpr float kAlphaOrbitMax = 0.25f;    // rad/s^2 (~14 deg/s^2) orbit angular accel cap
constexpr float kYawFollowKp = 1.60f;      // rad/s per rad rigid-body heading lock (C->theta, A/B->C)
constexpr float kYawRateMax = 0.45f;       // rad/s (~26 deg/s) coordinated yaw rate cap
constexpr float kSinThetaMax = 0.6428f;    // sin(40 deg) hard ceiling (sweet spot 25..35 deg)
constexpr float kCeilingZM = 2.35f;        // Indoor ceiling guard (m, accommodates slung-load hover)

// Decoupled ground-centroid & Huber flow-aided UWB controller (v5.3)
// Optical flow predicts 50 Hz vertex motion; UWB updates apply a Huber robust kernel
// (zero covariance collapse, zero stale lockout). Anti-collision caps inward speed.
constexpr float kCenterKp = 0.85f;         // (m/s) per m ground-centroid lock (auxiliary flow hold)
constexpr float kCenterKd = 0.22f;         // damping on fleet mean velocity error
constexpr float kShapeKp = 0.65f;          // (m/s) per m vertex phase/shape lock
constexpr float kShapeKd = 0.25f;          // flow damping on relative velocity error
constexpr float kUwbDirectKp = 0.55f;      // (m/s) per m gentle UWB edge pull-in (d > L*)
constexpr float kUwbShrinkKp = 1.45f;      // (m/s) per m strong UWB anti-shrink push-out (d < L*)
constexpr float kFbSmoothTauS = 0.12f;     // LPF tau on observer feedback only (orbit2)
constexpr float kEdgeFuseGain = 0.50f;     // Huber-weighted equal-and-opposite gain per fresh edge
constexpr float kEdgeHuberDeltaM = 0.18f;  // Huber robust kernel scale on flow-vs-UWB residual (m)
constexpr float kEdgeGlitchGateM = 0.65f;  // extreme single-packet glitch guard (m)
constexpr float kEdgeJumpConsistentM = 0.25f; // inter-sample consistency for glitch confirm (m)
constexpr uint8_t kEdgeJumpConfirm = 2U;   // consecutive consistent samples required to accept extreme jump
constexpr uint32_t kEdgeMaxAgeMs = 750U;   // tightened max age before triangle marked invalid
constexpr float kMaxInwardSpeedMs = 0.15f; // independent inward radial contraction speed cap (m/s)
constexpr float kTriEngageErrM = 0.065f;   // unlock shape lock above 6.5 cm vertex error
constexpr float kTriReleaseErrM = 0.030f;  // lock dead-still inside 3.0 cm vertex error
constexpr float kEdgeEngageErrM = 0.040f;  // unlock if any accepted UWB edge deviates > 4.0 cm from L*
constexpr float kEdgeReleaseErrM = 0.025f; // allow lock only when all 3 edges within 2.5 cm of L*
constexpr float kHeightKp = 0.85f;         // (m/s) per m to target z*
constexpr float kHeightConsK = 0.35f;      // (m/s) per m neighbor height consensus
constexpr float kHeightVMax = 0.40f;       // m/s vertical correction cap
constexpr float kVelXyMax = 0.45f;         // m/s common proportional XY speed cap
constexpr float kVelSlewMax = 0.70f;       // m/s^2 common proportional XY slew cap
constexpr float kAccXyMax = 3.50f;         // m/s^2 legacy accel clamp (kept zero in vel-only mode)

// Nominal unit outward directions from centroid for vertices 0=C, 1=A, 2=B
constexpr float kNomDirN[3] = { 1.0f, -0.5f, -0.5f };
constexpr float kNomDirE[3] = { 0.0f,  0.8660254f, -0.8660254f };

// Edge index -> endpoint vertex pair: 0=AB(1,2), 1=AC(1,0), 2=BC(2,0)
constexpr int kEdgeA[3] = { 1, 1, 2 };
constexpr int kEdgeB[3] = { 2, 0, 0 };

inline float clampf(float x, float lo, float hi) {
    return fmaxf(lo, fminf(hi, x));
}

inline float projectSlantEdgeToHoriz(float d3d, float zA, bool zAOk, float zB, bool zBOk) {
    if (!isfinite(d3d)) return d3d;
    if (zAOk && zBOk && isfinite(zA) && isfinite(zB)) {
        const float dz = zA - zB;
        const float sq = d3d * d3d - dz * dz;
        return (sq > 0.04f) ? sqrtf(sq) : 0.20f;
    }
    return d3d;
}

inline float wrapPi(float a) {
    if (!isfinite(a)) return 0.0f;
    constexpr float kTwoPi = 6.28318531f;
    return remainderf(a, kTwoPi);
}

inline int nodeToVertex(uint8_t nodeId) {
    switch (nodeId) {
    case 7U: return 0; // C — Front Apex
    case 5U: return 1; // A — Right-Rear (RC receiver + broadcast repeater)
    case 6U: return 2; // B — Left-Rear
    default: return -1;
    }
}

inline uint8_t vertexToNode(int idx) {
    switch (idx) {
    case 0: return 7U;
    case 1: return 5U;
    case 2: return 6U;
    default: return 0U;
    }
}

// ============================================================================
// 1. Fleet Motion Ramp Limiter (run on Node 5 = A before 50 Hz ESP-NOW broadcast)
// ============================================================================

struct VrbRampState {
    float v_fleet_n = 0.0f;
    float v_fleet_e = 0.0f;
    float a_fleet_n = 0.0f;
    float a_fleet_e = 0.0f;
    float omega_orbit = 0.0f;
    float alpha_orbit = 0.0f;
    float target_L = 1.00f;
    float dL_dt = 0.0f;
    float target_z = 1.00f;
    float theta_orbit = 0.0f;
    float g_ref_n = 0.0f;
    float g_ref_e = 0.0f;
};

inline void stepFleetRamp(VrbRampState& st,
                          float v_n_des,
                          float v_e_des,
                          float omega_des,
                          float L_des,
                          float z_base_target,
                          bool slung_load_en,
                          float tether_len_m,
                          float dt_s) {
    if (dt_s <= 1e-4f || dt_s > 0.25f) return;

    // 2D vector acceleration clamp for fleet translation
    const float dvN = v_n_des - st.v_fleet_n;
    const float dvE = v_e_des - st.v_fleet_e;
    const float maxDv = kAFleetMax * dt_s;
    const float dvNorm = sqrtf(dvN * dvN + dvE * dvE);
    if (dvNorm > maxDv && dvNorm > 1e-6f) {
        const float s = maxDv / dvNorm;
        st.a_fleet_n = (dvN * s) / dt_s;
        st.a_fleet_e = (dvE * s) / dt_s;
    } else {
        st.a_fleet_n = dvN / dt_s;
        st.a_fleet_e = dvE / dt_s;
    }
    st.v_fleet_n += st.a_fleet_n * dt_s;
    st.v_fleet_e += st.a_fleet_e * dt_s;
    st.g_ref_n += st.v_fleet_n * dt_s;
    st.g_ref_e += st.v_fleet_e * dt_s;

    // Fixed-heading orbit angular velocity ramp (+CW viewed from above in NED)
    const float omegaClamped = clampf(omega_des, -kOmegaMax, kOmegaMax);
    const float dOmega = clampf(omegaClamped - st.omega_orbit,
                                -kAlphaOrbitMax * dt_s, kAlphaOrbitMax * dt_s);
    st.alpha_orbit = dOmega / dt_s;
    st.omega_orbit += dOmega;
    st.theta_orbit += st.omega_orbit * dt_s;

    // Side-length L* clamp (also enforce tether angle theta <= 40 deg when loaded)
    float LMaxEff = kLMax;
    if (slung_load_en && tether_len_m > 0.30f) {
        const float LFromTether = tether_len_m * kSinThetaMax * kSqrt3;
        LMaxEff = fminf(LMaxEff, LFromTether);
        if (LMaxEff < kLMin) LMaxEff = kLMin;
    }
    const float LClamped = clampf(L_des, kLMin, LMaxEff);
    const float dL = clampf(LClamped - st.target_L, -kDLRateMax * dt_s, kDLRateMax * dt_s);
    st.dL_dt = dL / dt_s;
    st.target_L += dL;

    // Geometric height coupling during slung-load scaling so payload z stays constant
    if (slung_load_en && tether_len_m > 0.30f) {
        const float R = st.target_L / kSqrt3;
        const float dz = sqrtf(fmaxf(0.01f, tether_len_m * tether_len_m - R * R));
        st.target_z = clampf(z_base_target + dz, 0.40f, kCeilingZM);
    } else {
        st.target_z = clampf(z_base_target, 0.35f, kCeilingZM);
    }
}

// ============================================================================
// 2. Decoupled Ground-Frame Flow + Per-Edge Single-Fusion UWB Triangle Estimator
//    Vertices: 0 = C (Front), 1 = A (Right-Rear), 2 = B (Left-Rear)
//    pN, pE are kept in ground frame relative to initial centroid G0 = (0, 0).
// ============================================================================

struct VrbTriEst {
    float pN[3] = {0.0f, 0.0f, 0.0f};
    float pE[3] = {0.0f, 0.0f, 0.0f};
    bool initialized = false;
    bool uwb_tri_valid = false;
    bool stopTooClose = false;
    bool uwbSeeded = false;   // true once geometry came from a complete consistent UWB triangle
    uint8_t uwb_jump_streak = 0;

    // Per-edge single-fusion + 4-sample jump-confirmation state (0=AB, 1=AC, 2=BC)
    uint16_t lastEdgeCnt[3] = {0U, 0U, 0U};
    bool hasEdgeCnt[3] = {false, false, false};
    uint32_t lastEdgeMs[3] = {0U, 0U, 0U};
    float jumpBuf[3][kEdgeJumpConfirm] = {};
    uint8_t jumpCnt[3] = {0U, 0U, 0U};
    float lastAcceptedM[3] = {0.0f, 0.0f, 0.0f};
    bool edgeAccepted[3] = {false, false, false};

    // Controller LPF (observer feedback only), common-limited last command, and lock latch
    float fbFiltN[3] = {0.0f, 0.0f, 0.0f};
    float fbFiltE[3] = {0.0f, 0.0f, 0.0f};
    float lastCmdN[3] = {0.0f, 0.0f, 0.0f};
    float lastCmdE[3] = {0.0f, 0.0f, 0.0f};
    float lastOdomN[3] = {0.0f, 0.0f, 0.0f};
    float lastOdomE[3] = {0.0f, 0.0f, 0.0f};
    bool hasLastOdom[3] = {false, false, false};
    bool shapeLocked = false;
};

inline void clearControllerState(VrbTriEst& est) {
    for (int i = 0; i < 3; ++i) {
        est.fbFiltN[i] = 0.0f;
        est.fbFiltE[i] = 0.0f;
        est.lastCmdN[i] = 0.0f;
        est.lastCmdE[i] = 0.0f;
        est.lastOdomN[i] = 0.0f;
        est.lastOdomE[i] = 0.0f;
        est.hasLastOdom[i] = false;
        est.lastEdgeCnt[i] = 0U;
        est.hasEdgeCnt[i] = false;
        est.lastEdgeMs[i] = 0U;
        est.jumpCnt[i] = 0U;
        est.lastAcceptedM[i] = 0.0f;
        est.edgeAccepted[i] = false;
        for (uint8_t k = 0U; k < kEdgeJumpConfirm; ++k) {
            est.jumpBuf[i][k] = 0.0f;
        }
    }
    est.uwb_jump_streak = 0U;
    est.stopTooClose = false;
    est.shapeLocked = false;
}

inline void resetTriangleEstimate(VrbTriEst& est, float L_init = 1.00f, float init_theta_rad = 0.0f) {
    clearControllerState(est);
    const float R = L_init / kSqrt3;
    const float ct = cosf(init_theta_rad);
    const float st = sinf(init_theta_rad);
    for (int i = 0; i < 3; ++i) {
        const float n0 = R * kNomDirN[i];
        const float e0 = R * kNomDirE[i];
        est.pN[i] = n0 * ct - e0 * st;
        est.pE[i] = n0 * st + e0 * ct;
    }
    est.initialized = true;
    est.uwb_tri_valid = false;
    est.uwbSeeded = false;
}

inline bool triangleInequalityOk(float dAB, float dAC, float dBC, float margin = 0.05f) {
    return isfinite(dAB) && isfinite(dAC) && isfinite(dBC) &&
           dAB > 0.25f && dAC > 0.25f && dBC > 0.25f &&
           (dAC + dBC > dAB + margin) &&
           (dAC + dAB > dBC + margin) &&
           (dBC + dAB > dAC + margin);
}

inline void resetTriangleEstimateFromEdges(VrbTriEst& est,
                                           float d_ab_m,
                                           float d_ac_m,
                                           float d_bc_m,
                                           float L_fallback = 1.00f,
                                           uint32_t now_ms = 0U,
                                           float init_theta_rad = 0.0f) {
    if (!triangleInequalityOk(d_ab_m, d_ac_m, d_bc_m, 0.05f)) {
        resetTriangleEstimate(est, L_fallback, init_theta_rad);
        if ((isfinite(d_ab_m) && d_ab_m > 0.05f && d_ab_m <= kStopSepM) ||
            (isfinite(d_ac_m) && d_ac_m > 0.05f && d_ac_m <= kStopSepM) ||
            (isfinite(d_bc_m) && d_bc_m > 0.05f && d_bc_m <= kStopSepM)) {
            est.stopTooClose = true;
        }
        return;
    }
    clearControllerState(est);

    // Law of cosines at front apex C (0): opposite side is AB
    const float cosC = clampf(
        (d_ac_m * d_ac_m + d_bc_m * d_bc_m - d_ab_m * d_ab_m) / (2.0f * d_ac_m * d_bc_m),
        -0.98f, 0.98f);
    const float gamma = acosf(cosC);
    constexpr float kPi = 3.14159265f;

    // Place C at (0,0), bisector along -N (pi):
    //   A (Right-Rear, idx=1): thetaA = +pi - 0.5*gamma -> N < 0, E > 0
    //   B (Left-Rear,  idx=2): thetaB = -pi + 0.5*gamma -> N < 0, E < 0
    const float thetaA = kPi - 0.5f * gamma;
    const float thetaB = -kPi + 0.5f * gamma;
    const float uN[3] = { 0.0f, d_ac_m * cosf(thetaA), d_bc_m * cosf(thetaB) };
    const float uE[3] = { 0.0f, d_ac_m * sinf(thetaA), d_bc_m * sinf(thetaB) };
    const float cN = (uN[0] + uN[1] + uN[2]) / 3.0f;
    const float cE = (uE[0] + uE[1] + uE[2]) / 3.0f;
    const float ct = cosf(init_theta_rad);
    const float st = sinf(init_theta_rad);
    for (int i = 0; i < 3; ++i) {
        const float n0 = uN[i] - cN;
        const float e0 = uE[i] - cE;
        est.pN[i] = n0 * ct - e0 * st;
        est.pE[i] = n0 * st + e0 * ct;
    }

    est.lastAcceptedM[0] = d_ab_m;
    est.lastAcceptedM[1] = d_ac_m;
    est.lastAcceptedM[2] = d_bc_m;
    for (int e = 0; e < 3; ++e) {
        est.edgeAccepted[e] = true;
        est.lastEdgeMs[e] = now_ms;
    }
    est.stopTooClose = (d_ab_m <= kStopSepM) || (d_ac_m <= kStopSepM) || (d_bc_m <= kStopSepM);
    est.initialized = true;
    est.uwb_tri_valid = true;
    est.uwbSeeded = true;
}

inline void applyAuthoritativeEstimate(VrbTriEst& est,
                                       const float pN[3],
                                       const float pE[3],
                                       const float edgeM[3],
                                       bool triValid,
                                       bool stopTooClose,
                                       bool shapeLocked,
                                       bool localStopClose) {
    for (int i = 0; i < 3; ++i) {
        if (isfinite(pN[i]) && isfinite(pE[i])) {
            est.pN[i] = pN[i];
            est.pE[i] = pE[i];
        }
        if (isfinite(edgeM[i]) && edgeM[i] > 0.20f) {
            est.lastAcceptedM[i] = edgeM[i];
            est.edgeAccepted[i] = true;
        }
    }
    est.initialized = true;
    est.uwbSeeded = true;
    est.uwb_tri_valid = triValid;
    est.stopTooClose = stopTooClose || localStopClose;
    est.shapeLocked = shapeLocked && !localStopClose;
}

inline void updateTriangleEstimate(VrbTriEst& est,
                                   const float vx_n[3],
                                   const float vy_e[3],
                                   const bool vel_valid[3],
                                   const float edge_m[3],
                                   const uint16_t edge_cnt[3],
                                   const bool edge_valid[3],
                                   uint32_t now_ms,
                                   float dt_s,
                                   float L_fallback = 1.00f,
                                   const float* odom_n = nullptr,
                                   const float* odom_e = nullptr,
                                   const bool* odom_valid = nullptr) {
    if (!est.initialized) {
        resetTriangleEstimateFromEdges(est,
                                       edge_valid[0] ? edge_m[0] : NAN,
                                       edge_valid[1] ? edge_m[1] : NAN,
                                       edge_valid[2] ? edge_m[2] : NAN,
                                       L_fallback,
                                       now_ms);
    }

    // One-time UWB re-seed: if the estimator started from the nominal fallback triangle (edges missing at VRB
    // entry), snap geometry to the first complete, consistent UWB triangle instead of slowly Huber-converging
    // (a slow convergence would make the controller push the fleet outward while est < real). Centroid and
    // rotation phase are preserved.
    if (!est.uwbSeeded && edge_valid[0] && edge_valid[1] && edge_valid[2] &&
        triangleInequalityOk(edge_m[0], edge_m[1], edge_m[2], 0.05f)) {
        const float cN0 = (est.pN[0] + est.pN[1] + est.pN[2]) / 3.0f;
        const float cE0 = (est.pE[0] + est.pE[1] + est.pE[2]) / 3.0f;
        const float phi0 = atan2f(est.pE[0] - cE0, est.pN[0] - cN0);
        resetTriangleEstimateFromEdges(est, edge_m[0], edge_m[1], edge_m[2], L_fallback, now_ms, phi0);
        for (int i = 0; i < 3; ++i) {
            est.pN[i] += cN0;
            est.pE[i] += cE0;
        }
    }

    // Step A: Bias-free position-delta odometry (preferred) with optical-flow velocity fallback
    for (int i = 0; i < 3; ++i) {
        if (odom_n != nullptr && odom_e != nullptr && odom_valid != nullptr &&
            odom_valid[i] && isfinite(odom_n[i]) && isfinite(odom_e[i])) {
            if (est.hasLastOdom[i]) {
                const float dn = odom_n[i] - est.lastOdomN[i];
                const float de = odom_e[i] - est.lastOdomE[i];
                if (hypotf(dn, de) <= 0.50f) {
                    est.pN[i] += dn;
                    est.pE[i] += de;
                }
            }
            est.lastOdomN[i] = odom_n[i];
            est.lastOdomE[i] = odom_e[i];
            est.hasLastOdom[i] = true;
        } else if (dt_s > 1e-4f && dt_s <= 0.25f &&
                   vel_valid[i] && isfinite(vx_n[i]) && isfinite(vy_e[i])) {
            est.pN[i] += vx_n[i] * dt_s;
            est.pE[i] += vy_e[i] * dt_s;
        }
    }

    // Step B: Fresh-only, per-edge single-fusion with 4-sample outlier gate
    // Equal-and-opposite correction strictly preserves centroid G_hat!
    for (int e = 0; e < 3; ++e) {
        if (!edge_valid[e] || !isfinite(edge_m[e]) || edge_m[e] < 0.25f || edge_m[e] > 6.0f) {
            continue;
        }
        // Only fuse each fresh edge sample once (prevents 50 Hz over-weighting of stale UWB).
        if (est.hasEdgeCnt[e] && edge_cnt[e] == est.lastEdgeCnt[e]) {
            continue;
        }
        est.hasEdgeCnt[e] = true;
        est.lastEdgeCnt[e] = edge_cnt[e];

        const int a = kEdgeA[e];
        const int b = kEdgeB[e];
        const float dN = est.pN[a] - est.pN[b];
        const float dE = est.pE[a] - est.pE[b];
        const float l = hypotf(dN, dE);
        if (l < 0.15f) continue;

        const float meas = edge_m[e];
        const float r = meas - l;
        const float absR = fabsf(r);

        // Extreme single-packet glitch guard (no hard triViol lockout so stale BC cannot reject real shrinking AB/AC)
        if (absR > kEdgeGlitchGateM) {
            if (est.jumpCnt[e] > 0U &&
                fabsf(meas - est.jumpBuf[e][est.jumpCnt[e] - 1U]) > kEdgeJumpConsistentM) {
                est.jumpCnt[e] = 0U;
            }
            if (est.jumpCnt[e] < kEdgeJumpConfirm) {
                est.jumpBuf[e][est.jumpCnt[e]++] = meas;
            }
            if (est.jumpCnt[e] < kEdgeJumpConfirm) {
                est.uwb_jump_streak = static_cast<uint8_t>(est.jumpCnt[e]);
                continue;
            }
            est.jumpCnt[e] = 0U;
            est.uwb_jump_streak = 0U;
        } else {
            est.jumpCnt[e] = 0U;
            est.uwb_jump_streak = 0U;
        }

        // Huber robust kernel: full weight inside kEdgeHuberDeltaM, bounded influence on multipath outliers
        const float wHuber = (absR <= kEdgeHuberDeltaM) ? 1.0f : (kEdgeHuberDeltaM / absR);
        const float effStep = wHuber * r;
        const float corr = 0.5f * kEdgeFuseGain * effStep / l;
        est.pN[a] += corr * dN;
        est.pE[a] += corr * dE;
        est.pN[b] -= corr * dN;
        est.pE[b] -= corr * dE;

        est.lastAcceptedM[e] = l + effStep;
        est.edgeAccepted[e] = true;
        est.lastEdgeMs[e] = now_ms;
    }

    // Freshness check: all 3 edges must be accepted and fresh within kEdgeMaxAgeMs
    bool allFresh = true;
    bool anyTooClose = false;
    bool allClear = true;
    for (int e = 0; e < 3; ++e) {
        if (!est.edgeAccepted[e]) {
            allFresh = false;
            allClear = false;
            continue;
        }
        if (now_ms != 0U && (now_ms - est.lastEdgeMs[e] > kEdgeMaxAgeMs)) {
            allFresh = false;
        }
        const float estLen = hypotf(est.pN[kEdgeA[e]] - est.pN[kEdgeB[e]],
                                    est.pE[kEdgeA[e]] - est.pE[kEdgeB[e]]);
        if (est.lastAcceptedM[e] <= kStopSepM || estLen < kStopSepM) {
            anyTooClose = true;
        }
        if (est.lastAcceptedM[e] <= kStopSepM + 0.08f || estLen <= kStopSepM + 0.08f) {
            allClear = false;
        }
    }
    est.uwb_tri_valid = allFresh;
    if (anyTooClose) {
        est.stopTooClose = true;
    } else if (allClear) {
        est.stopTooClose = false;
    }

    // CW chirality guard (C=0 front, A=1 right-rear, B=2 left-rear -> cross > 0 in NED)
    const float cross = (est.pN[1] - est.pN[0]) * (est.pE[2] - est.pE[0]) -
                        (est.pE[1] - est.pE[0]) * (est.pN[2] - est.pN[0]);
    if (est.uwb_tri_valid && cross <= 0.05f &&
        triangleInequalityOk(est.lastAcceptedM[0], est.lastAcceptedM[1], est.lastAcceptedM[2], 0.05f)) {
        const float cN = (est.pN[0] + est.pN[1] + est.pN[2]) / 3.0f;
        const float cE = (est.pE[0] + est.pE[1] + est.pE[2]) / 3.0f;
        const float phi = atan2f(est.pE[0] - cE, est.pN[0] - cN);
        const float dAB = est.lastAcceptedM[0];
        const float dAC = est.lastAcceptedM[1];
        const float dBC = est.lastAcceptedM[2];
        const float cosC = clampf(
            (dAC * dAC + dBC * dBC - dAB * dAB) / (2.0f * dAC * dBC),
            -0.98f, 0.98f);
        const float gamma = acosf(cosC);
        constexpr float kPi = 3.14159265f;
        const float thetaA = kPi - 0.5f * gamma;
        const float thetaB = -kPi + 0.5f * gamma;
        const float uN[3] = { 0.0f, dAC * cosf(thetaA), dBC * cosf(thetaB) };
        const float uE[3] = { 0.0f, dAC * sinf(thetaA), dBC * sinf(thetaB) };
        const float ucN = (uN[0] + uN[1] + uN[2]) / 3.0f;
        const float ucE = (uE[0] + uE[1] + uE[2]) / 3.0f;
        const float cp = cosf(phi);
        const float sp = sinf(phi);
        for (int i = 0; i < 3; ++i) {
            const float n0 = uN[i] - ucN;
            const float e0 = uE[i] - ucE;
            est.pN[i] = cN + (n0 * cp - e0 * sp);
            est.pE[i] = cE + (n0 * sp + e0 * cp);
        }
    }
}

// ============================================================================
// 3. Decoupled Ground-Centroid + Discrete Chord FF + LPF Feedback + Common Limit
// ============================================================================

struct VrbNodeOut {
    float vx_n = 0.0f;       // NED velocity North (m/s)
    float vy_e = 0.0f;       // NED velocity East (m/s)
    float vz_d = 0.0f;       // NED velocity Down (m/s, negative = climb)
    float afx_n = 0.0f;      // Always 0 in velocity-only smooth mode (kept for telemetry ABI)
    float afy_e = 0.0f;
    float afz_d = 0.0f;
    float yaw_rate_rads = 0.0f; // Coordinated rigid-body yaw rate (+CW rad/s)
    float theta_rad = 0.0f;  // Tether half-angle when loaded, otherwise orbit angle (rad)
    float hover_fz_n = 0.0f; // Vertical static weight share mg/3 (N)
};

inline VrbNodeOut computeNodeCommand(int selfIdx,
                                     VrbTriEst& est,
                                     const float vx_meas_n[3],
                                     const float vy_meas_e[3],
                                     const bool vel_valid[3],
                                     const float z_corr_m[3],
                                     const bool z_valid[3],
                                     float v_fleet_n,
                                     float v_fleet_e,
                                     float theta_orbit,
                                     float omega_orbit,
                                     float g_ref_n,
                                     float g_ref_e,
                                     float target_L_m,
                                     float dL_dt_ms,
                                     float target_z_m,
                                     bool slung_load_en,
                                     float payload_mass_kg,
                                     float tether_len_m,
                                     float drone_mass_kg,
                                     float dt_s,
                                     const float* yaw_delta_rad = nullptr,
                                     const bool* yaw_valid = nullptr) {
    VrbNodeOut out{};
    if (selfIdx < 0 || selfIdx > 2) return out;
    const float dt = clampf(dt_s, 0.005f, 0.10f);

    // 1) Common-plane LiDAR height consensus (target z* + neighbor difference damping)
    const float zSelf = z_valid[selfIdx] && isfinite(z_corr_m[selfIdx]) ? z_corr_m[selfIdx] : target_z_m;
    float zCons = 0.0f;
    for (int j = 0; j < 3; ++j) {
        if (j == selfIdx || !z_valid[j] || !isfinite(z_corr_m[j])) continue;
        zCons += (z_corr_m[j] - zSelf);
    }
    float vzUp = clampf(kHeightKp * (target_z_m - zSelf) + kHeightConsK * zCons,
                        -kHeightVMax, kHeightVMax);
    if (zSelf >= kCeilingZM && vzUp > 0.0f) {
        vzUp = 0.0f;
    }
    out.vz_d = -vzUp;

    // 2) Safety veto: never blindly orbit when any UWB edge is stale/missing or inside stop boundary
    const bool motionAllowed = est.uwb_tri_valid && !est.stopTooClose;
    const float omegaEff = motionAllowed ? omega_orbit : 0.0f;
    const float vFleetNEff = motionAllowed ? v_fleet_n : 0.0f;
    const float vFleetEEff = motionAllowed ? v_fleet_e : 0.0f;
    const float dLEff = motionAllowed ? dL_dt_ms : 0.0f;

    // 3) Ground centroid & mean measured velocity
    const float cN = (est.pN[0] + est.pN[1] + est.pN[2]) / 3.0f;
    const float cE = (est.pE[0] + est.pE[1] + est.pE[2]) / 3.0f;
    float vBarN = 0.0f, vBarE = 0.0f;
    int vCnt = 0;
    for (int i = 0; i < 3; ++i) {
        if (vel_valid[i] && isfinite(vx_meas_n[i]) && isfinite(vy_meas_e[i])) {
            vBarN += vx_meas_n[i];
            vBarE += vy_meas_e[i];
            ++vCnt;
        }
    }
    if (vCnt > 0) {
        vBarN /= static_cast<float>(vCnt);
        vBarE /= static_cast<float>(vCnt);
    }

    // 4) Common ground-centroid lock (pulls fleet smoothly back to g_ref when stick released)
    //    If UWB triangle is invalid/stale, freeze centroid & shape commands to 0 (safe hold).
    const float u0N = est.uwb_tri_valid
                          ? (vFleetNEff + kCenterKp * (g_ref_n - cN) + kCenterKd * (vFleetNEff - vBarN))
                          : 0.0f;
    const float u0E = est.uwb_tri_valid
                          ? (vFleetEEff + kCenterKp * (g_ref_e - cE) + kCenterKd * (vFleetEEff - vBarE))
                          : 0.0f;

    // 5) Equal-triangle vertex targets, discrete chord feedforward & anti-chatter shape lock
    const float RNow = clampf(target_L_m, kLMin, kLMax) / kSqrt3;
    const float RNext = clampf(target_L_m + dLEff * dt, kLMin, kLMax) / kSqrt3;
    const float c0 = cosf(theta_orbit);
    const float s0 = sinf(theta_orbit);
    const float c1 = cosf(theta_orbit + omegaEff * dt);
    const float s1 = sinf(theta_orbit + omegaEff * dt);

    float ffN[3] = {0.0f, 0.0f, 0.0f};
    float ffE[3] = {0.0f, 0.0f, 0.0f};
    float posErrN[3] = {0.0f, 0.0f, 0.0f};
    float posErrE[3] = {0.0f, 0.0f, 0.0f};
    float maxPosErr = 0.0f;
    float maxEdgeErr = 0.0f;
    for (int e = 0; e < 3; ++e) {
        if (est.edgeAccepted[e]) {
            const float ee = fabsf(est.lastAcceptedM[e] - target_L_m);
            if (ee > maxEdgeErr) maxEdgeErr = ee;
        }
    }

    for (int i = 0; i < 3; ++i) {
        const float d0N = RNow * kNomDirN[i];
        const float d0E = RNow * kNomDirE[i];
        const float d1N = RNext * kNomDirN[i];
        const float d1E = RNext * kNomDirE[i];

        // CW rotation in NED (+N, +E): rot(n, e, a) = (n*cos(a) - e*sin(a), n*sin(a) + e*cos(a))
        const float qN = d0N * c0 - d0E * s0;
        const float qE = d0N * s0 + d0E * c0;
        const float qNextN = d1N * c1 - d1E * s1;
        const float qNextE = d1N * s1 + d1E * c1;

        ffN[i] = motionAllowed ? ((qNextN - qN) / dt) : 0.0f;
        ffE[i] = motionAllowed ? ((qNextE - qE) / dt) : 0.0f;
        posErrN[i] = qN - (est.pN[i] - cN);
        posErrE[i] = qE - (est.pE[i] - cE);
        if (est.stopTooClose) {
            // Strip any inward radial shape error while inside stop separation
            const float rN = est.pN[i] - cN;
            const float rE = est.pE[i] - cE;
            const float rLen = hypotf(rN, rE);
            if (rLen > 0.10f) {
                const float uN = rN / rLen;
                const float uE = rE / rLen;
                const float dot = posErrN[i] * uN + posErrE[i] * uE;
                if (dot < 0.0f) {
                    posErrN[i] -= dot * uN;
                    posErrE[i] -= dot * uE;
                }
            }
        }
        const float pe = hypotf(posErrN[i], posErrE[i]);
        if (pe > maxPosErr) maxPosErr = pe;
    }

    const bool moving = (fabsf(omegaEff) > 0.005f) ||
                        (hypotf(vFleetNEff, vFleetEEff) > 0.02f) ||
                        (fabsf(dLEff) > 0.005f);
    if (moving || est.stopTooClose) {
        est.shapeLocked = false;
    } else if (!est.shapeLocked && maxPosErr < kTriReleaseErrM && maxEdgeErr < kEdgeReleaseErrM) {
        est.shapeLocked = true;
    } else if (est.shapeLocked && (maxPosErr > kTriEngageErrM || maxEdgeErr > kEdgeEngageErrM)) {
        est.shapeLocked = false;
    }
    const float shapeScale = (!est.uwb_tri_valid || est.shapeLocked || !est.initialized) ? 0.0f : 1.0f;

    float fbN[3] = {0.0f, 0.0f, 0.0f};
    float fbE[3] = {0.0f, 0.0f, 0.0f};
    float avgFbN = 0.0f, avgFbE = 0.0f;
    for (int i = 0; i < 3; ++i) {
        float velErrN = 0.0f, velErrE = 0.0f;
        if (vel_valid[i] && isfinite(vx_meas_n[i]) && isfinite(vy_meas_e[i])) {
            velErrN = ffN[i] - (vx_meas_n[i] - vBarN);
            velErrE = ffE[i] - (vy_meas_e[i] - vBarE);
        }
        fbN[i] = shapeScale * (kShapeKp * posErrN[i] + kShapeKd * velErrN);
        fbE[i] = shapeScale * (kShapeKp * posErrE[i] + kShapeKd * velErrE);
    }

    // Direct zero-mean UWB pairwise edge separation spring (UWB-primary anti-shrink):
    // pushes pair apart strongly whenever filtered UWB distance < target_L_m, even if
    // optical flow carries a steady drift bias (like B#41's 0.15 m/s flow-vs-EKF bias).
    if (est.initialized && !est.shapeLocked) {
        for (int e = 0; e < 3; ++e) {
            if (!est.edgeAccepted[e]) continue;
            // When triangle is invalid (stale edge), only allow anti-shrink separation on fresh edges
            if (!est.uwb_tri_valid && !est.stopTooClose) continue;
            const int a = kEdgeA[e];
            const int b = kEdgeB[e];
            const float dN = est.pN[a] - est.pN[b];
            const float dE = est.pE[a] - est.pE[b];
            const float l = hypotf(dN, dE);
            if (l < 0.15f) continue;
            const float errL = est.lastAcceptedM[e] - target_L_m;
            if ((!est.uwb_tri_valid || est.stopTooClose) && errL >= 0.0f) continue;
            const float kEdge = (errL < 0.0f) ? kUwbShrinkKp : kUwbDirectKp;
            const float pushMag = -0.5f * kEdge * errL; // >0 pushes a away from b
            const float uN = dN / l;
            const float uE = dE / l;
            fbN[a] += pushMag * uN;
            fbE[a] += pushMag * uE;
            fbN[b] -= pushMag * uN;
            fbE[b] -= pushMag * uE;
        }
    }

    for (int i = 0; i < 3; ++i) {
        avgFbN += fbN[i];
        avgFbE += fbE[i];
    }
    avgFbN /= 3.0f;
    avgFbE /= 3.0f;

    // 6) Independent inward contraction speed cap + LPF observer feedback ONLY + common proportional caps
    const float maxInward = (est.stopTooClose || !est.uwb_tri_valid)
                                ? 0.0f
                                : fmaxf(kMaxInwardSpeedMs,
                                        (dLEff < -0.01f ? (fabsf(dLEff) / kSqrt3 + 0.06f) : 0.0f));
    const float alpha = 1.0f - expf(-dt / kFbSmoothTauS);
    float targetN[3] = {0.0f, 0.0f, 0.0f};
    float targetE[3] = {0.0f, 0.0f, 0.0f};
    float maxSpd = 0.0f;
    for (int i = 0; i < 3; ++i) {
        float relN = fbN[i] - avgFbN;
        float relE = fbE[i] - avgFbE;
        const float rN = est.pN[i] - cN;
        const float rE = est.pE[i] - cE;
        const float rLen = hypotf(rN, rE);
        if (rLen > 0.10f) {
            const float uN = rN / rLen;
            const float uE = rE / rLen;
            const float vRad = relN * uN + relE * uE;
            if (vRad < -maxInward) {
                relN -= (vRad + maxInward) * uN;
                relE -= (vRad + maxInward) * uE;
            }
        }
        const float corrN = u0N + relN;
        const float corrE = u0E + relE;
        est.fbFiltN[i] += alpha * (corrN - est.fbFiltN[i]);
        est.fbFiltE[i] += alpha * (corrE - est.fbFiltE[i]);
        targetN[i] = ffN[i] + est.fbFiltN[i];
        targetE[i] = ffE[i] + est.fbFiltE[i];
        const float spd = hypotf(targetN[i], targetE[i]);
        if (spd > maxSpd) maxSpd = spd;
    }

    const float speedScale = (maxSpd > kVelXyMax && maxSpd > 1e-6f) ? (kVelXyMax / maxSpd) : 1.0f;
    float dN[3] = {0.0f, 0.0f, 0.0f};
    float dE[3] = {0.0f, 0.0f, 0.0f};
    float maxDelta = 0.0f;
    for (int i = 0; i < 3; ++i) {
        dN[i] = targetN[i] * speedScale - est.lastCmdN[i];
        dE[i] = targetE[i] * speedScale - est.lastCmdE[i];
        const float dl = hypotf(dN[i], dE[i]);
        if (dl > maxDelta) maxDelta = dl;
    }
    const float maxStep = kVelSlewMax * dt;
    const float slewScale = (maxDelta > maxStep && maxDelta > 1e-6f) ? (maxStep / maxDelta) : 1.0f;
    for (int i = 0; i < 3; ++i) {
        est.lastCmdN[i] += dN[i] * slewScale;
        est.lastCmdE[i] += dE[i] * slewScale;
    }

    // 7) Slung-load metadata (no raw accel spikes injected into velocity-only mode)
    out.theta_rad = theta_orbit;
    if (slung_load_en && payload_mass_kg > 0.01f && tether_len_m > 0.30f && drone_mass_kg > 0.10f) {
        const float sinT = clampf(RNow / tether_len_m, 0.0f, kSinThetaMax);
        out.theta_rad = asinf(sinT);
        out.hover_fz_n = (payload_mass_kg * kGravity) / 3.0f;
    }

    out.vx_n = est.lastCmdN[selfIdx];
    out.vy_e = est.lastCmdE[selfIdx];
    out.afx_n = 0.0f;
    out.afy_e = 0.0f;
    out.afz_d = 0.0f;

    if (!motionAllowed) {
        out.yaw_rate_rads = 0.0f;
    } else {
        float psiTarget = theta_orbit;
        // A (1) and B (2) actively follow C's (0) live heading when fresh; fallback to theta_orbit
        if (selfIdx != 0 && yaw_delta_rad != nullptr && yaw_valid != nullptr &&
            yaw_valid[0] && isfinite(yaw_delta_rad[0])) {
            psiTarget = yaw_delta_rad[0];
        }
        float yawRate = omegaEff;
        if (yaw_delta_rad != nullptr && yaw_valid != nullptr &&
            yaw_valid[selfIdx] && isfinite(yaw_delta_rad[selfIdx])) {
            const float yawErr = wrapPi(psiTarget - yaw_delta_rad[selfIdx]);
            yawRate = omegaEff + kYawFollowKp * yawErr;
        }
        out.yaw_rate_rads = clampf(yawRate, -kYawRateMax, kYawRateMax);
    }
    return out;
}

} // namespace vrb
