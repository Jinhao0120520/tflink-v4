#pragma once

#include <math.h>
#include <stdint.h>

namespace vrb {

// ============================================================================
// Virtual Rigid Body (VRB) v4 — Symmetric 3-Drone Controller
// Top-down geometry (all noses pointing +N, centroid at (0, 0), R = L / sqrt(3)):
//   Vertex 0 — C (Node 7, Front Apex, Nose LED):          (+R,     0)
//   Vertex 1 — A (Node 5, Right-Rear, RC Repeater, BR):   (-0.5*R, +0.5*L)
//   Vertex 2 — B (Node 6, Left-Rear, BL):                 (-0.5*R, -0.5*L)
// Chirality locked CW: C -> A -> B (CCW: C -> B -> A) in NED (+N, +E, +D).
// Header-only C++17 with no Arduino dependencies (safe for host tests).
// ============================================================================

constexpr float kSqrt3 = 1.7320508f;
constexpr float kGravity = 9.80665f;
constexpr float kLMin = 0.95f;           // Min side length (avoid downwash interaction)
constexpr float kLMax = 2.00f;           // Max indoor side length
constexpr float kAFleetMax = 1.35f;      // m/s^2 indoor translation ramp cap
constexpr float kDLRateMax = 0.35f;      // m/s synchronized scaling rate cap
constexpr float kOmegaMax = 0.60f;       // rad/s fixed-heading orbit cap
constexpr float kAlphaOrbitMax = 0.80f;  // rad/s^2 orbit angular accel cap
constexpr float kSinThetaMax = 0.6428f;  // sin(40 deg) hard ceiling (sweet spot 25..35 deg)
constexpr float kCeilingZM = 1.95f;      // Indoor ceiling guard (m)

// Symmetric spring-damper & height consensus gains
constexpr float kEdgeDeadbandM = 0.04f;  // +/-4 cm deadband against UWB jitter
constexpr float kSpringKp = 0.65f;       // (m/s) per m
constexpr float kSpringKd = 0.25f;       // damping on projected relative velocity
constexpr float kSpringVMax = 0.45f;     // m/s cap on rigidity correction
constexpr float kHeightKp = 0.85f;       // (m/s) per m to target z*
constexpr float kHeightConsK = 0.35f;    // (m/s) per m neighbor height consensus
constexpr float kHeightVMax = 0.45f;     // m/s vertical correction cap
constexpr float kVelXyMax = 1.60f;       // m/s final XY safety clamp
constexpr float kAccXyMax = 3.50f;       // m/s^2 final XY accel FF safety clamp
constexpr float kUwbBlendAlpha = 0.15f;  // complementary blend per 50 Hz tick

// Nominal unit outward directions from centroid for vertices 0=C, 1=A, 2=B
constexpr float kNomDirN[3] = { 1.0f, -0.5f, -0.5f };
constexpr float kNomDirE[3] = { 0.0f,  0.8660254f, -0.8660254f };

inline float clampf(float x, float lo, float hi) {
    return fmaxf(lo, fminf(hi, x));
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

    // Fixed-heading orbit angular velocity ramp
    const float omegaClamped = clampf(omega_des, -kOmegaMax, kOmegaMax);
    const float dOmega = clampf(omegaClamped - st.omega_orbit,
                                -kAlphaOrbitMax * dt_s, kAlphaOrbitMax * dt_s);
    st.alpha_orbit = dOmega / dt_s;
    st.omega_orbit += dOmega;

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
// 2. Infrastructure-Free Scalar UWB + Flow Complementary 2D Triangle Estimator
//    Vertices: 0 = C (Front), 1 = A (Right-Rear), 2 = B (Left-Rear)
// ============================================================================

struct VrbTriEst {
    float pN[3];
    float pE[3];
    bool initialized = false;
    bool uwb_tri_valid = false;
    uint8_t uwb_jump_streak = 0;
};

inline void resetTriangleEstimate(VrbTriEst& est, float L_init = 1.00f) {
    const float R = L_init / kSqrt3;
    for (int i = 0; i < 3; ++i) {
        est.pN[i] = R * kNomDirN[i];
        est.pE[i] = R * kNomDirE[i];
    }
    est.initialized = true;
    est.uwb_tri_valid = false;
    est.uwb_jump_streak = 0;
}

inline void updateTriangleEstimate(VrbTriEst& est,
                                   const float vx_n[3],
                                   const float vy_e[3],
                                   const bool vel_valid[3],
                                   float d_ab_m,
                                   float d_ac_m,
                                   float d_bc_m,
                                   float dt_s,
                                   float L_fallback = 1.00f) {
    if (!est.initialized) {
        resetTriangleEstimate(est, L_fallback);
    }

    // Step A: Predict relative 2D positions from exchanged optical-flow velocities
    if (dt_s > 1e-4f && dt_s <= 0.25f) {
        float meanVN = 0.0f, meanVE = 0.0f;
        int cnt = 0;
        for (int i = 0; i < 3; ++i) {
            if (vel_valid[i] && isfinite(vx_n[i]) && isfinite(vy_e[i])) {
                meanVN += vx_n[i];
                meanVE += vy_e[i];
                ++cnt;
            }
        }
        if (cnt > 0) {
            meanVN /= static_cast<float>(cnt);
            meanVE /= static_cast<float>(cnt);
            for (int i = 0; i < 3; ++i) {
                const float vn = vel_valid[i] && isfinite(vx_n[i]) ? vx_n[i] : meanVN;
                const float ve = vel_valid[i] && isfinite(vy_e[i]) ? vy_e[i] : meanVE;
                est.pN[i] += (vn - meanVN) * dt_s;
                est.pE[i] += (ve - meanVE) * dt_s;
            }
        }
    }

    // Step B: Re-center centroid to (0, 0)
    const float cN0 = (est.pN[0] + est.pN[1] + est.pN[2]) / 3.0f;
    const float cE0 = (est.pE[0] + est.pE[1] + est.pE[2]) / 3.0f;
    for (int i = 0; i < 3; ++i) {
        est.pN[i] -= cN0;
        est.pE[i] -= cE0;
    }

    // Step C: Scalar UWB law-of-cosines update with locked CW C -> A -> B chirality
    const bool okRanges = isfinite(d_ab_m) && isfinite(d_ac_m) && isfinite(d_bc_m) &&
                          d_ab_m > 0.25f && d_ac_m > 0.25f && d_bc_m > 0.25f &&
                          (d_ac_m + d_bc_m > d_ab_m + 0.05f) &&
                          (d_ac_m + d_ab_m > d_bc_m + 0.05f) &&
                          (d_bc_m + d_ab_m > d_ac_m + 0.05f);
    if (!okRanges) {
        est.uwb_tri_valid = false;
        est.uwb_jump_streak = 0;
        return;
    }
    // Reject sudden non-physical UWB jump spikes so out-of-triangle outliers never enter state
    if (est.uwb_tri_valid) {
        const float curAC = hypotf(est.pN[0] - est.pN[1], est.pE[0] - est.pE[1]);
        const float curBC = hypotf(est.pN[0] - est.pN[2], est.pE[0] - est.pE[2]);
        const float curAB = hypotf(est.pN[1] - est.pN[2], est.pE[1] - est.pE[2]);
        if (curAB > 0.25f && curAC > 0.25f && curBC > 0.25f &&
            (fabsf(d_ab_m - curAB) > 0.45f || fabsf(d_ac_m - curAC) > 0.45f || fabsf(d_bc_m - curBC) > 0.45f)) {
            if (++est.uwb_jump_streak < 5U) {
                return;
            }
        }
    }
    est.uwb_jump_streak = 0;
    est.uwb_tri_valid = true;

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
    float uN[3] = { 0.0f, d_ac_m * cosf(thetaA), d_bc_m * cosf(thetaB) };
    float uE[3] = { 0.0f, d_ac_m * sinf(thetaA), d_bc_m * sinf(thetaB) };

    const float uCN = (uN[0] + uN[1] + uN[2]) / 3.0f;
    const float uCE = (uE[0] + uE[1] + uE[2]) / 3.0f;
    // 2D Kabsch optimal rotation across all 3 vertices (immune to asymmetric UWB edge bias)
    float kDot = 0.0f;
    float kCross = 0.0f;
    for (int i = 0; i < 3; ++i) {
        uN[i] -= uCN;
        uE[i] -= uCE;
        kDot += uN[i] * est.pN[i] + uE[i] * est.pE[i];
        kCross += uN[i] * est.pE[i] - uE[i] * est.pN[i];
    }
    const float phi = (kDot * kDot + kCross * kCross > 1e-4f) ? atan2f(kCross, kDot) : 0.0f;
    const float cPhi = cosf(phi);
    const float sPhi = sinf(phi);
    for (int i = 0; i < 3; ++i) {
        const float rN = cPhi * uN[i] - sPhi * uE[i];
        const float rE = sPhi * uN[i] + cPhi * uE[i];
        est.pN[i] = (1.0f - kUwbBlendAlpha) * est.pN[i] + kUwbBlendAlpha * rN;
        est.pE[i] = (1.0f - kUwbBlendAlpha) * est.pE[i] + kUwbBlendAlpha * rE;
    }
}

// ============================================================================
// 3. Symmetric 4-Term Superposition + Slung-Load Feedforward + Height Consensus
// ============================================================================

struct VrbNodeOut {
    float vx_n = 0.0f;      // NED velocity North (m/s)
    float vy_e = 0.0f;      // NED velocity East (m/s)
    float vz_d = 0.0f;      // NED velocity Down (m/s, negative = climb)
    float afx_n = 0.0f;     // NED accel feedforward North (m/s^2)
    float afy_e = 0.0f;     // NED accel feedforward East (m/s^2)
    float afz_d = 0.0f;     // NED accel feedforward Down (m/s^2)
    float theta_rad = 0.0f; // Current nominal tether half-angle from vertical (rad)
    float hover_fz_n = 0.0f;// Vertical static weight share mg/3 (N, for hover thrust offset)
};

inline VrbNodeOut computeNodeCommand(int selfIdx,
                                     const VrbTriEst& est,
                                     const float vx_meas_n[3],
                                     const float vy_meas_e[3],
                                     const bool vel_valid[3],
                                     const float z_corr_m[3],
                                     const bool z_valid[3],
                                     float v_fleet_n,
                                     float v_fleet_e,
                                     float a_fleet_n,
                                     float a_fleet_e,
                                     float omega_orbit,
                                     float alpha_orbit,
                                     float target_L_m,
                                     float dL_dt_ms,
                                     float target_z_m,
                                     bool slung_load_en,
                                     float payload_mass_kg,
                                     float tether_len_m,
                                     float drone_mass_kg) {
    VrbNodeOut out{};
    if (selfIdx < 0 || selfIdx > 2) return out;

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

    // Unit outward radial vector from centroid
    const float rN = est.pN[selfIdx];
    const float rE = est.pE[selfIdx];
    const float rNorm = sqrtf(rN * rN + rE * rE);
    const float uRN = (rNorm > 0.10f) ? (rN / rNorm) : kNomDirN[selfIdx];
    const float uRE = (rNorm > 0.10f) ? (rE / rNorm) : kNomDirE[selfIdx];

    // 2) Term 1: Fleet translation velocity + acceleration feedforward
    float vN = v_fleet_n;
    float vE = v_fleet_e;
    float aN = a_fleet_n;
    float aE = a_fleet_e;

    // 3) Term 2: Fixed-heading orbit tangential velocity + centripetal/tangential accel FF
    //    In NED (+N, +E, +D), +omega is clockwise viewed from above: omega x r = (-omega*rE, +omega*rN)
    vN += -omega_orbit * rE;
    vE +=  omega_orbit * rN;
    aN += -(omega_orbit * omega_orbit) * rN - alpha_orbit * rE;
    aE += -(omega_orbit * omega_orbit) * rE + alpha_orbit * rN;

    // 4) Term 3: Synchronized radial scaling velocity (dR/dt = dL/dt / sqrt(3))
    const float vScale = dL_dt_ms / kSqrt3;
    vN += vScale * uRN;
    vE += vScale * uRE;

    // 5) Term 4: Leaderless symmetric UWB spring-damper rigidity correction
    float vCorrN = 0.0f;
    float vCorrE = 0.0f;
    if (est.uwb_tri_valid) {
        for (int j = 0; j < 3; ++j) {
            if (j == selfIdx) continue;
            const float dN = est.pN[j] - rN;
            const float dE = est.pE[j] - rE;
            const float d = sqrtf(dN * dN + dE * dE);
            if (d < 0.20f) continue;
            const float uN = dN / d;
            const float uE = dE / d;
            const float err = d - target_L_m;
            float errEff = 0.0f;
            if (err > kEdgeDeadbandM) errEff = err - kEdgeDeadbandM;
            else if (err < -kEdgeDeadbandM) errEff = err + kEdgeDeadbandM;

            float vRelProj = 0.0f;
            if (vel_valid[selfIdx] && vel_valid[j] &&
                isfinite(vx_meas_n[selfIdx]) && isfinite(vy_meas_e[selfIdx]) &&
                isfinite(vx_meas_n[j]) && isfinite(vy_meas_e[j])) {
                vRelProj = (vx_meas_n[j] - vx_meas_n[selfIdx]) * uN +
                           (vy_meas_e[j] - vy_meas_e[selfIdx]) * uE;
            }
            const float pull = kSpringKp * errEff + kSpringKd * vRelProj;
            vCorrN += pull * uN;
            vCorrE += pull * uE;
        }
        const float cNorm = sqrtf(vCorrN * vCorrN + vCorrE * vCorrE);
        if (cNorm > kSpringVMax && cNorm > 1e-6f) {
            const float s = kSpringVMax / cNorm;
            vCorrN *= s;
            vCorrE *= s;
        }
    }
    vN += vCorrN;
    vE += vCorrE;

    // 6) Cooperative 3-tether slung-load outward radial tilt feedforward
    if (slung_load_en && payload_mass_kg > 0.01f && tether_len_m > 0.30f && drone_mass_kg > 0.10f) {
        const float R = target_L_m / kSqrt3;
        const float sinT = clampf(R / tether_len_m, 0.0f, kSinThetaMax);
        const float cosT = sqrtf(fmaxf(0.10f, 1.0f - sinT * sinT));
        const float tanT = sinT / cosT;
        out.theta_rad = asinf(sinT);
        out.hover_fz_n = (payload_mass_kg * kGravity) / 3.0f;
        const float aRadFF = (payload_mass_kg / (3.0f * drone_mass_kg)) * kGravity * tanT;
        aN += aRadFF * uRN;
        aE += aRadFF * uRE;
    }

    // 7) Final safety clamps
    const float vNorm = sqrtf(vN * vN + vE * vE);
    if (vNorm > kVelXyMax && vNorm > 1e-6f) {
        const float s = kVelXyMax / vNorm;
        vN *= s;
        vE *= s;
    }
    const float aNorm = sqrtf(aN * aN + aE * aE);
    if (aNorm > kAccXyMax && aNorm > 1e-6f) {
        const float s = kAccXyMax / aNorm;
        aN *= s;
        aE *= s;
    }

    out.vx_n = vN;
    out.vy_e = vE;
    out.afx_n = aN;
    out.afy_e = aE;
    out.afz_d = 0.0f;
    return out;
}

} // namespace vrb
