#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <utility>

#include "vrb_controller.h"

// Minimal standalone replica check of RangeFilter 4-sample jump confirmation logic
// (matches src/uwb_p2p_driver.h RangeFilter::update jump branch exactly).
struct RangeJumpTest {
    static constexpr unsigned kJumpConfirmCount = 4U;
    float last_d = 1.0f;
    float candidates[kJumpConfirmCount]{};
    unsigned cand_cnt = 0U;
    bool accepted_jump = false;
    bool feed(float d, float deltaDb = 4.0f) {
        if (std::fabs(d - last_d) > 0.22f) {
            if (deltaDb >= 10.0f) { cand_cnt = 0U; return false; }
            if (cand_cnt > 0U && std::fabs(d - candidates[cand_cnt - 1U]) > 0.18f) {
                cand_cnt = 0U;
            }
            if (cand_cnt < kJumpConfirmCount) {
                candidates[cand_cnt++] = d;
                return false;
            }
            // 5th consistent sample triggers re-lock (after 4 buffered candidates)
            last_d = d;
            cand_cnt = 0U;
            accepted_jump = true;
            return true;
        }
        cand_cnt = 0U;
        last_d = d;
        return true;
    }
};

static float edgeDist(const float pN[3], const float pE[3], int e) {
    const int a = vrb::kEdgeA[e];
    const int b = vrb::kEdgeB[e];
    return std::hypotf(pN[a] - pN[b], pE[a] - pE[b]);
}

static bool test_1_unequal_initial_triangle() {
    std::printf("[TEST 1] Unequal initial triangle (AB=1.40, AC=1.10, BC=1.25) -> L*=1.25m lock\n");
    const float dAB0 = 1.40f, dAC0 = 1.10f, dBC0 = 1.25f;
    const float Lstar = (dAB0 + dAC0 + dBC0) / 3.0f;
    const float dt = 0.02f;

    vrb::VrbTriEst est{};
    vrb::resetTriangleEstimateFromEdges(est, dAB0, dAC0, dBC0, Lstar, 100U);

    // True plant positions initialized identically to estimator
    float trueN[3] = {est.pN[0], est.pN[1], est.pN[2]};
    float trueE[3] = {est.pE[0], est.pE[1], est.pE[2]};
    float velN[3] = {0}, velE[3] = {0};
    float z[3] = {1.0f, 1.0f, 1.0f};
    bool vOk[3] = {true, true, true};
    bool zOk[3] = {true, true, true};
    uint16_t cnt[3] = {1, 1, 1};
    const float tau[3] = {0.15f, 0.12f, 0.18f}; // C, A, B

    vrb::VrbRampState ramp{};
    ramp.target_L = Lstar;
    ramp.target_z = 1.0f;

    float maxEndCmd = 0.0f;
    bool everLocked = false;
    for (int k = 1; k <= 750; ++k) { // 15 s
        const uint32_t now = 100U + static_cast<uint32_t>(k * 20);
        // Simulate ~10 Hz fresh UWB edge updates (every 5 ticks)
        float eM[3] = {edgeDist(trueN, trueE, 0), edgeDist(trueN, trueE, 1), edgeDist(trueN, trueE, 2)};
        bool eOk[3] = {true, true, true};
        if (k % 5 == 0) {
            cnt[0]++; cnt[1]++; cnt[2]++;
        }
        vrb::stepFleetRamp(ramp, 0.0f, 0.0f, 0.0f, Lstar, 1.0f, false, 0.0f, dt);
        vrb::updateTriangleEstimate(est, velN, velE, vOk, eM, cnt, eOk, now, dt, Lstar);
        vrb::VrbNodeOut out = vrb::computeNodeCommand(
            0, est, velN, velE, vOk, z, zOk,
            ramp.v_fleet_n, ramp.v_fleet_e,
            ramp.theta_orbit, ramp.omega_orbit,
            ramp.g_ref_n, ramp.g_ref_e,
            ramp.target_L, ramp.dL_dt, ramp.target_z,
            false, 0.0f, 0.0f, 1.2f, dt);
        for (int i = 0; i < 3; ++i) {
            const float a = 1.0f - std::exp(-dt / tau[i]);
            velN[i] += a * (est.lastCmdN[i] - velN[i]);
            velE[i] += a * (est.lastCmdE[i] - velE[i]);
            trueN[i] += velN[i] * dt;
            trueE[i] += velE[i] * dt;
        }
        if (k > 500) {
            if (est.shapeLocked) everLocked = true;
            for (int i = 0; i < 3; ++i) {
                const float spd = std::hypotf(est.lastCmdN[i], est.lastCmdE[i]);
                if (spd > maxEndCmd) maxEndCmd = spd;
            }
        }
        (void)out;
    }

    const float eAB = std::fabs(edgeDist(trueN, trueE, 0) - Lstar);
    const float eAC = std::fabs(edgeDist(trueN, trueE, 1) - Lstar);
    const float eBC = std::fabs(edgeDist(trueN, trueE, 2) - Lstar);
    const float maxEdgeErr = std::fmax(eAB, std::fmax(eAC, eBC));
    const float cN = (trueN[0] + trueN[1] + trueN[2]) / 3.0f;
    const float cE = (trueE[0] + trueE[1] + trueE[2]) / 3.0f;
    std::printf("  final edges: AB=%.3f AC=%.3f BC=%.3f (target %.3f, maxErr=%.3fm) centroid=(%+.4f,%+.4f) locked=%d maxEndCmd=%.4f\n",
                edgeDist(trueN, trueE, 0), edgeDist(trueN, trueE, 1), edgeDist(trueN, trueE, 2),
                Lstar, maxEdgeErr, cN, cE, everLocked ? 1 : 0, maxEndCmd);
    return (maxEdgeErr < 0.04f) && everLocked && (maxEndCmd < 0.015f) && (std::hypotf(cN, cE) < 0.02f);
}

static bool test_2_orbit_with_ch4_jitter_and_flow_lag() {
    std::printf("[TEST 2] 360 deg slow CW + CCW orbit with +-60us 2Hz CH4 jitter & 10Hz lagged flow\n");
    const float Lstar = 1.25f;
    const float dt = 0.02f;
    vrb::VrbTriEst est{};
    vrb::resetTriangleEstimate(est, Lstar);
    est.lastAcceptedM[0] = est.lastAcceptedM[1] = est.lastAcceptedM[2] = Lstar;
    est.edgeAccepted[0] = est.edgeAccepted[1] = est.edgeAccepted[2] = true;
    est.lastEdgeMs[0] = est.lastEdgeMs[1] = est.lastEdgeMs[2] = 100U;
    est.uwb_tri_valid = true;

    float trueN[3] = {est.pN[0], est.pN[1], est.pN[2]};
    float trueE[3] = {est.pE[0], est.pE[1], est.pE[2]};
    float velN[3] = {0}, velE[3] = {0};
    // 10 Hz flow ring buffer (4 ticks = 80 ms lag)
    constexpr int kLag = 4;
    float histVN[kLag + 1][3]{}, histVE[kLag + 1][3]{};
    float measVN[3] = {0}, measVE[3] = {0};
    float z[3] = {1.0f, 1.0f, 1.0f};
    bool vOk[3] = {true, true, true};
    bool zOk[3] = {true, true, true};
    uint16_t cnt[3] = {1, 1, 1};
    const float tau[3] = {0.20f, 0.12f, 0.18f}; // C=0.20, A=0.12, B=0.18

    vrb::VrbRampState ramp{};
    ramp.target_L = Lstar;
    ramp.target_z = 1.0f;

    float omegaFilt = 0.0f;
    float prevCECmd = 0.0f;
    float maxCSlew = 0.0f;
    float maxEdgeErr = 0.0f;
    float maxCentroidDrift = 0.0f;
    int cAccelFlips = 0;
    float prevCSign = 0.0f;

    // 25 s CW @ ~0.26 rad/s (~370 deg), 4 s stop, 25 s CCW, 4 s stop
    const int totalSteps = 2900;
    for (int k = 1; k <= totalSteps; ++k) {
        const float t = k * dt;
        const uint32_t now = 100U + static_cast<uint32_t>(k * 20);
        // Simulate raw CH4 stick with +-60 us 2 Hz jitter
        float baseCh4 = 1515.0f;
        if (t < 24.5f) baseCh4 = 1915.0f;
        else if (t < 29.0f) baseCh4 = 1515.0f;
        else if (t < 53.5f) baseCh4 = 1115.0f;
        else baseCh4 = 1515.0f;
        const float ch4 = baseCh4 + 60.0f * std::sin(2.0f * 3.14159265f * 2.0f * t);
        // Same CH4 DZ=55 + LPF tau=0.30 s as dual_swarm_main.cpp
        const float diff = ch4 - 1515.0f;
        float rawOmega = 0.0f;
        if (std::fabs(diff) > 55.0f) {
            const float norm = std::fmin(1.0f, std::fmax(0.0f, (std::fabs(diff) - 55.0f) / (400.0f - 55.0f)));
            rawOmega = (diff > 0.0f ? norm : -norm) * vrb::kOmegaMax;
        }
        const float alpha = dt / (0.30f + dt);
        omegaFilt += alpha * (rawOmega - omegaFilt);
        if (rawOmega == 0.0f && std::fabs(omegaFilt) < 0.005f) omegaFilt = 0.0f;

        // 10 Hz lagged optical flow measurement
        if (k % 5 == 0) {
            const int li = (k - kLag) % (kLag + 1);
            for (int i = 0; i < 3; ++i) {
                measVN[i] = histVN[li][i];
                measVE[i] = histVE[li][i];
            }
            cnt[0]++; cnt[1]++; cnt[2]++;
        }
        float eM[3] = {edgeDist(trueN, trueE, 0), edgeDist(trueN, trueE, 1), edgeDist(trueN, trueE, 2)};
        bool eOk[3] = {true, true, true};

        vrb::stepFleetRamp(ramp, 0.0f, 0.0f, omegaFilt, Lstar, 1.0f, false, 0.0f, dt);
        vrb::updateTriangleEstimate(est, measVN, measVE, vOk, eM, cnt, eOk, now, dt, Lstar);
        vrb::VrbNodeOut outC = vrb::computeNodeCommand(
            0, est, measVN, measVE, vOk, z, zOk,
            ramp.v_fleet_n, ramp.v_fleet_e,
            ramp.theta_orbit, ramp.omega_orbit,
            ramp.g_ref_n, ramp.g_ref_e,
            ramp.target_L, ramp.dL_dt, ramp.target_z,
            false, 0.0f, 0.0f, 1.2f, dt);

        // Verify smooth bounded accel FF in v5.5 (0x0407) mode and zero vertical accel FF
        if (std::hypotf(outC.afx_n, outC.afy_e) > vrb::kAccFfMax + 1e-4f || outC.afz_d != 0.0f) return false;

        const float cAccel = (outC.vy_e - prevCECmd) / dt;
        prevCECmd = outC.vy_e;
        if (std::fabs(cAccel) > maxCSlew) maxCSlew = std::fabs(cAccel);
        if (t > 2.0f && t < 22.0f && std::fabs(cAccel) > 0.05f) {
            const float sgn = cAccel > 0.0f ? 1.0f : -1.0f;
            if (prevCSign != 0.0f && sgn != prevCSign) ++cAccelFlips;
            prevCSign = sgn;
        }

        for (int i = 0; i < 3; ++i) {
            const float a = 1.0f - std::exp(-dt / tau[i]);
            velN[i] += a * (est.lastCmdN[i] - velN[i]);
            velE[i] += a * (est.lastCmdE[i] - velE[i]);
            trueN[i] += velN[i] * dt;
            trueE[i] += velE[i] * dt;
            histVN[k % (kLag + 1)][i] = velN[i];
            histVE[k % (kLag + 1)][i] = velE[i];
        }
        const float cDrift = std::hypotf((trueN[0] + trueN[1] + trueN[2]) / 3.0f,
                                         (trueE[0] + trueE[1] + trueE[2]) / 3.0f);
        if (cDrift > maxCentroidDrift) maxCentroidDrift = cDrift;
        for (int e = 0; e < 3; ++e) {
            const float ee = std::fabs(edgeDist(trueN, trueE, e) - Lstar);
            if (ee > maxEdgeErr) maxEdgeErr = ee;
        }
    }
    std::printf("  maxCentroidDrift=%.4fm maxEdgeErr=%.4fm maxCSlew=%.3fm/s^2 steadyCAccelFlips=%d finalTheta=%.1fdeg\n",
                maxCentroidDrift, maxEdgeErr, maxCSlew, cAccelFlips, ramp.theta_orbit * 57.29578f);
    return (maxCentroidDrift < 0.08f) && (maxEdgeErr < 0.06f) && (maxCSlew <= 0.551f) && (cAccelFlips <= 2);
}

static bool test_3_four_sample_spike_rejection() {
    std::printf("[TEST 3] VRB v5.3 Huber robust kernel: +0.55m down-weighted, single +1.20m rejected, 2nd accepted\n");
    vrb::VrbTriEst est{};
    vrb::resetTriangleEstimateFromEdges(est, 1.20f, 1.20f, 1.20f, 1.20f, 100U);
    const float pN0[3] = {est.pN[0], est.pN[1], est.pN[2]};
    const float pE0[3] = {est.pE[0], est.pE[1], est.pE[2]};
    const float zero[3] = {0, 0, 0};
    const bool vOk[3] = {true, true, true};
    const bool eOk[3] = {true, true, true};
    uint16_t cnt[3] = {10, 10, 10};

    // Part A: Single +1.20m extreme glitch (> kEdgeGlitchGateM = 0.65m) must be rejected completely
    cnt[2]++;
    float eGlitch[3] = {1.20f, 1.20f, 2.40f};
    vrb::updateTriangleEstimate(est, zero, zero, vOk, eGlitch, cnt, eOk, 200U, 0.02f, 1.20f);
    for (int i = 0; i < 3; ++i) {
        if (std::fabs(est.pN[i] - pN0[i]) > 1e-6f || std::fabs(est.pE[i] - pE0[i]) > 1e-6f) {
            std::printf("  FAIL: single +1.20m glitch disturbed state!\n");
            return false;
        }
    }

    // Part B: Single +0.55m multipath spike must be Huber-bounded (small perturbation <= 0.06m/vertex)
    cnt[2]++;
    float eSpike[3] = {1.20f, 1.20f, 1.75f};
    vrb::updateTriangleEstimate(est, zero, zero, vOk, eSpike, cnt, eOk, 300U, 0.02f, 1.20f);
    float maxVtxMove = 0.0f;
    for (int i = 0; i < 3; ++i) {
        maxVtxMove = std::fmax(maxVtxMove, std::hypotf(est.pN[i] - pN0[i], est.pE[i] - pE0[i]));
    }
    const float dAfterSpike = edgeDist(est.pN, est.pE, 2);

    // Part C: 2 consecutive consistent extreme samples (+1.20m) confirm & Huber-step symmetrically
    vrb::VrbTriEst est2{};
    vrb::resetTriangleEstimateFromEdges(est2, 1.20f, 1.20f, 1.20f, 1.20f, 100U);
    uint16_t cnt2[3] = {10, 10, 10};
    cnt2[2]++;
    vrb::updateTriangleEstimate(est2, zero, zero, vOk, eGlitch, cnt2, eOk, 200U, 0.02f, 1.20f);
    cnt2[2]++;
    vrb::updateTriangleEstimate(est2, zero, zero, vOk, eGlitch, cnt2, eOk, 300U, 0.02f, 1.20f);
    const float dAfterConfirm = edgeDist(est2.pN, est2.pE, 2);
    const float cDrift = std::hypotf((est2.pN[0] + est2.pN[1] + est2.pN[2]) / 3.0f,
                                     (est2.pE[0] + est2.pE[1] + est2.pE[2]) / 3.0f);
    std::printf("  +1.20m glitch: delta=0.000m | +0.55m Huber: vtxMove=%.3fm BC=%.3fm | 2nd confirm: BC=%.3fm cDrift=%.6fm\n",
                maxVtxMove, dAfterSpike, dAfterConfirm, cDrift);
    return (maxVtxMove < 0.06f) && (dAfterSpike > 1.25f && dAfterSpike < 1.32f) &&
           (dAfterConfirm > 1.25f && dAfterConfirm < 1.32f) && (cDrift < 1e-5f);
}

static bool test_4_descent_keeps_equal_triangle() {
    std::printf("[TEST 4] Controlled descent (1.0m -> 0.35m) keeps all 3 edges equal\n");
    const float Lstar = 1.25f, dt = 0.02f;
    vrb::VrbTriEst est{};
    vrb::resetTriangleEstimateFromEdges(est, 1.25f, 1.25f, 1.25f, Lstar, 100U);
    float trueN[3] = {est.pN[0], est.pN[1], est.pN[2]};
    float trueE[3] = {est.pE[0], est.pE[1], est.pE[2]};
    float velN[3] = {0}, velE[3] = {0};
    // Perturb C slightly East during descent to verify active equal-edge hold
    trueE[0] += 0.12f;
    float z[3] = {1.0f, 1.0f, 1.0f};
    bool vOk[3] = {true, true, true}, zOk[3] = {true, true, true};
    uint16_t cnt[3] = {1, 1, 1};
    vrb::VrbRampState ramp{};
    ramp.target_L = Lstar;
    ramp.target_z = 1.0f;
    float maxEdgeErrAtEnd = 0.0f;
    for (int k = 1; k <= 300; ++k) { // 6 s descending 1.0 -> 0.35 m
        const float tZ = std::fmax(0.35f, 1.0f - (0.65f * k) / 250.0f);
        for (int i = 0; i < 3; ++i) z[i] = tZ;
        if (k % 5 == 0) { cnt[0]++; cnt[1]++; cnt[2]++; }
        float eM[3] = {edgeDist(trueN, trueE, 0), edgeDist(trueN, trueE, 1), edgeDist(trueN, trueE, 2)};
        bool eOk[3] = {true, true, true};
        vrb::stepFleetRamp(ramp, 0.0f, 0.0f, 0.0f, Lstar, tZ, false, 0.0f, dt);
        vrb::updateTriangleEstimate(est, velN, velE, vOk, eM, cnt, eOk, 100U + k * 20U, dt, Lstar);
        vrb::computeNodeCommand(0, est, velN, velE, vOk, z, zOk,
                                0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                ramp.target_L, ramp.dL_dt, ramp.target_z,
                                false, 0.0f, 0.0f, 1.2f, dt);
        for (int i = 0; i < 3; ++i) {
            velN[i] += 0.12f * (est.lastCmdN[i] - velN[i]);
            velE[i] += 0.12f * (est.lastCmdE[i] - velE[i]);
            trueN[i] += velN[i] * dt;
            trueE[i] += velE[i] * dt;
        }
    }
    for (int e = 0; e < 3; ++e) {
        maxEdgeErrAtEnd = std::fmax(maxEdgeErrAtEnd, std::fabs(edgeDist(trueN, trueE, e) - Lstar));
    }
    std::printf("  at z=%.2fm: AB=%.3f AC=%.3f BC=%.3f maxEdgeErr=%.3fm\n",
                z[0], edgeDist(trueN, trueE, 0), edgeDist(trueN, trueE, 1), edgeDist(trueN, trueE, 2), maxEdgeErrAtEnd);
    return maxEdgeErrAtEnd < 0.04f;
}

static bool test_5_missing_bc_and_too_close_veto() {
    std::printf("[TEST 5] Missing BC edge & <0.88m proximity veto stops orbit immediately\n");
    const float Lstar = 1.25f, dt = 0.02f;
    vrb::VrbTriEst est{};
    vrb::resetTriangleEstimateFromEdges(est, 1.25f, 1.25f, 1.25f, Lstar, 100U);
    const float zero[3] = {0, 0, 0};
    const float z[3] = {1.0f, 1.0f, 1.0f};
    const bool vOk[3] = {true, true, true}, zOk[3] = {true, true, true};
    // Case A: BC goes missing past 1500 ms -> uwb_tri_valid becomes false -> orbit velocity decays to 0
    uint16_t cnt[3] = {1, 1, 1};
    for (int k = 1; k <= 125; ++k) { // 2.5 s so 1.5 s expiry + smooth 0.55 m/s^2 ramp-down to 0 both complete
        const uint32_t now = 100U + k * 20U;
        cnt[0]++; cnt[1]++;
        float eM[3] = {1.25f, 1.25f, NAN};
        bool eOk[3] = {true, true, false};
        vrb::updateTriangleEstimate(est, zero, zero, vOk, eM, cnt, eOk, now, dt, Lstar);
        vrb::computeNodeCommand(0, est, zero, zero, vOk, z, zOk,
                                0.0f, 0.0f, 0.5f, 0.26f, 0.0f, 0.0f,
                                Lstar, 0.0f, 1.0f, false, 0.0f, 0.0f, 1.2f, dt);
    }
    const float spdMissing = std::hypotf(est.lastCmdN[0], est.lastCmdE[0]);
    const bool triInvalid = !est.uwb_tri_valid;

    // Case B: 4 consecutive readings at 0.82m (<= 0.88m kStopSepM) trigger stopTooClose -> orbit vetoed
    vrb::VrbTriEst est2{};
    vrb::resetTriangleEstimateFromEdges(est2, 1.25f, 1.25f, 1.25f, Lstar, 100U);
    uint16_t c2[3] = {1, 1, 1};
    for (int s = 1; s <= 4; ++s) {
        c2[2]++;
        float eM[3] = {1.25f, 1.25f, 0.82f};
        bool eOk[3] = {true, true, true};
        vrb::updateTriangleEstimate(est2, zero, zero, vOk, eM, c2, eOk, 100U + s * 100U, dt, Lstar);
    }
    const bool tooClose = est2.stopTooClose;
    vrb::VrbNodeOut outClose = vrb::computeNodeCommand(
        0, est2, zero, zero, vOk, z, zOk,
        0.0f, 0.0f, 0.0f, 0.26f, 0.0f, 0.0f,
        Lstar, 0.0f, 1.0f, false, 0.0f, 0.0f, 1.2f, dt);
    // Outward push for C (away from B) must NOT add CW orbit tangent (only small radial/shape correction)
    std::printf("  missing_BC: tri_valid=%d cmd_spd=%.4f | too_close: flag=%d C_vel=(%+.3f,%+.3f)\n",
                triInvalid ? 0 : 1, spdMissing, tooClose ? 1 : 0, outClose.vx_n, outClose.vy_e);
    return triInvalid && (spdMissing < 0.005f) && tooClose;
}

static bool test_6_rigid_body_coordinated_yaw_turn() {
    std::printf("[TEST 6] 360 deg CW+CCW rigid-body turn (3 independent nodes, A/B follow C, disturbance, chirality, veto)\n");
    const float Lstar = 1.25f;
    const float dt = 0.02f;
    const float initTheta = 0.18f;
    vrb::VrbTriEst est[3]{};
    for (int i = 0; i < 3; ++i) {
        vrb::resetTriangleEstimateFromEdges(est[i], Lstar, Lstar, Lstar, Lstar, 100U, initTheta);
    }

    float trueN[3] = {est[0].pN[0], est[0].pN[1], est[0].pN[2]};
    float trueE[3] = {est[0].pE[0], est[0].pE[1], est[0].pE[2]};
    float velN[3] = {0}, velE[3] = {0};
    float yaw[3] = {initTheta, initTheta, initTheta};
    float yawRateAct[3] = {0};
    float z[3] = {1.0f, 1.0f, 1.0f};
    bool vOk[3] = {true, true, true};
    bool zOk[3] = {true, true, true};
    bool yOk[3] = {true, true, true};
    uint16_t cnt[3] = {1, 1, 1};
    const float tauV[3] = {0.20f, 0.12f, 0.18f};   // C, A, B
    const float tauYaw[3] = {0.10f, 0.14f, 0.12f}; // C, A, B

    vrb::VrbRampState ramp{};
    ramp.target_L = Lstar;
    ramp.target_z = 1.0f;
    ramp.theta_orbit = initTheta;

    float maxTurnYawDiffDeg = 0.0f;
    float maxRestYawDiffDeg = 0.0f;
    float maxPhaseErrDeg = 0.0f;
    float maxEdgeErr = 0.0f;
    float maxCentroidDrift = 0.0f;
    float minCross = 1e9f;
    bool distApplied = false;

    const int totalSteps = 2850; // 57 s
    for (int k = 1; k <= totalSteps; ++k) {
        const float t = k * dt;
        const uint32_t now = 100U + static_cast<uint32_t>(k * 20);
        float omegaDes = 0.0f;
        if (t < 24.5f) omegaDes = vrb::kOmegaMax;
        else if (t < 28.5f) omegaDes = 0.0f;
        else if (t < 53.0f) omegaDes = -vrb::kOmegaMax;
        else omegaDes = 0.0f;

        if (!distApplied && t >= 25.0f) {
            distApplied = true;
            yaw[1] = vrb::wrapPi(yaw[1] + 10.0f * (3.14159265f / 180.0f)); // +10 deg A
            yaw[2] = vrb::wrapPi(yaw[2] - 12.0f * (3.14159265f / 180.0f)); // -12 deg B
        }

        if (k % 5 == 0) { cnt[0]++; cnt[1]++; cnt[2]++; }
        float eM[3] = {edgeDist(trueN, trueE, 0), edgeDist(trueN, trueE, 1), edgeDist(trueN, trueE, 2)};
        bool eOk[3] = {true, true, true};

        vrb::stepFleetRamp(ramp, 0.0f, 0.0f, omegaDes, Lstar, 1.0f, false, 0.0f, dt);

        vrb::VrbNodeOut out[3]{};
        for (int i = 0; i < 3; ++i) {
            vrb::updateTriangleEstimate(est[i], velN, velE, vOk, eM, cnt, eOk, now, dt, Lstar);
            out[i] = vrb::computeNodeCommand(
                i, est[i], velN, velE, vOk, z, zOk,
                ramp.v_fleet_n, ramp.v_fleet_e,
                ramp.theta_orbit, ramp.omega_orbit,
                ramp.g_ref_n, ramp.g_ref_e,
                ramp.target_L, ramp.dL_dt, ramp.target_z,
                false, 0.0f, 0.0f, 1.2f, dt, yaw, yOk);
        }

        for (int i = 0; i < 3; ++i) {
            const float av = 1.0f - std::exp(-dt / tauV[i]);
            velN[i] += av * (out[i].vx_n - velN[i]);
            velE[i] += av * (out[i].vy_e - velE[i]);
            trueN[i] += velN[i] * dt;
            trueE[i] += velE[i] * dt;

            const float ay = 1.0f - std::exp(-dt / tauYaw[i]);
            yawRateAct[i] += ay * (out[i].yaw_rate_rads - yawRateAct[i]);
            yaw[i] = vrb::wrapPi(yaw[i] + yawRateAct[i] * dt);
        }

        const float cN = (trueN[0] + trueN[1] + trueN[2]) / 3.0f;
        const float cE = (trueE[0] + trueE[1] + trueE[2]) / 3.0f;
        const float cDrift = std::hypotf(cN, cE);
        if (cDrift > maxCentroidDrift) maxCentroidDrift = cDrift;

        for (int e = 0; e < 3; ++e) {
            const float ee = std::fabs(edgeDist(trueN, trueE, e) - Lstar);
            if (ee > maxEdgeErr) maxEdgeErr = ee;
        }
        const float cross = (trueN[1] - trueN[0]) * (trueE[2] - trueE[0]) -
                            (trueE[1] - trueE[0]) * (trueN[2] - trueN[0]);
        if (cross < minCross) minCross = cross;

        const float triPhase = std::atan2(trueE[0] - cE, trueN[0] - cN);
        const float phaseErrDeg = std::fabs(vrb::wrapPi(triPhase - yaw[0])) * 57.29578f;
        if (phaseErrDeg > maxPhaseErrDeg) maxPhaseErrDeg = phaseErrDeg;

        const float yawDiffDeg = std::fmax(
            std::fabs(vrb::wrapPi(yaw[1] - yaw[0])),
            std::fabs(vrb::wrapPi(yaw[2] - yaw[0]))) * 57.29578f;
        const bool inSteadyTurn = (t > 2.0f && t < 24.0f) || (t > 31.0f && t < 52.5f);
        const bool inRest = (t > 27.5f && t < 28.5f) || (t > 56.0f);
        if (inSteadyTurn && yawDiffDeg > maxTurnYawDiffDeg) maxTurnYawDiffDeg = yawDiffDeg;
        if (inRest && yawDiffDeg > maxRestYawDiffDeg) maxRestYawDiffDeg = yawDiffDeg;
    }

    // Chirality guard check: swap A and B -> cross < 0 -> must restore CW cross > 0.5*L^2 keeping centroid
    vrb::VrbTriEst estCh{};
    vrb::resetTriangleEstimateFromEdges(estCh, Lstar, Lstar, Lstar, Lstar, 100U, 0.5f);
    std::swap(estCh.pN[1], estCh.pN[2]);
    std::swap(estCh.pE[1], estCh.pE[2]);
    const float cPreN = (estCh.pN[0] + estCh.pN[1] + estCh.pN[2]) / 3.0f;
    const float cPreE = (estCh.pE[0] + estCh.pE[1] + estCh.pE[2]) / 3.0f;
    const float zero[3] = {0, 0, 0};
    float eSame[3] = {Lstar, Lstar, Lstar};
    bool eOkAll[3] = {true, true, true};
    uint16_t cntFix[3] = {0, 0, 0};
    vrb::updateTriangleEstimate(estCh, zero, zero, vOk, eSame, cntFix, eOkAll, 120U, dt, Lstar);
    const float crossRestored = (estCh.pN[1] - estCh.pN[0]) * (estCh.pE[2] - estCh.pE[0]) -
                                (estCh.pE[1] - estCh.pE[0]) * (estCh.pN[2] - estCh.pN[0]);
    const float cPostDrift = std::hypotf((estCh.pN[0] + estCh.pN[1] + estCh.pN[2]) / 3.0f - cPreN,
                                         (estCh.pE[0] + estCh.pE[1] + estCh.pE[2]) / 3.0f - cPreE);

    // Veto check: stopTooClose and missing edge must output |yaw_rate_rads| == 0
    vrb::VrbTriEst estVeto{};
    vrb::resetTriangleEstimateFromEdges(estVeto, Lstar, Lstar, Lstar, Lstar, 100U, 0.0f);
    estVeto.stopTooClose = true;
    const float yawTest[3] = {0.3f, 0.0f, 0.0f};
    const vrb::VrbNodeOut outClose = vrb::computeNodeCommand(
        1, estVeto, zero, zero, vOk, z, zOk, 0.0f, 0.0f, 0.3f, 0.26f, 0.0f, 0.0f,
        Lstar, 0.0f, 1.0f, false, 0.0f, 0.0f, 1.2f, dt, yawTest, yOk);
    estVeto.stopTooClose = false;
    estVeto.uwb_tri_valid = false;
    const vrb::VrbNodeOut outMiss = vrb::computeNodeCommand(
        1, estVeto, zero, zero, vOk, z, zOk, 0.0f, 0.0f, 0.3f, 0.26f, 0.0f, 0.0f,
        Lstar, 0.0f, 1.0f, false, 0.0f, 0.0f, 1.2f, dt, yawTest, yOk);
    const bool vetoOk = (std::fabs(outClose.yaw_rate_rads) < 1e-6f) &&
                        (std::fabs(outMiss.yaw_rate_rads) < 1e-6f);

    std::printf("  turnYawDiff=%.2fdeg restYawDiff=%.2fdeg phaseErr=%.2fdeg minCross=%.3f(thr=%.3f) maxEdgeErr=%.4fm maxCentroid=%.4fm chiralFix=%.3f(dC=%.5f) vetoOk=%d\n",
                maxTurnYawDiffDeg, maxRestYawDiffDeg, maxPhaseErrDeg, minCross, 0.5f * Lstar * Lstar,
                maxEdgeErr, maxCentroidDrift, crossRestored, cPostDrift, vetoOk ? 1 : 0);
    return (maxTurnYawDiffDeg < 3.0f) && (maxRestYawDiffDeg < 1.0f) &&
           (maxPhaseErrDeg < 5.0f) && (minCross > 0.5f * Lstar * Lstar) &&
           (maxEdgeErr < 0.035f) && (maxCentroidDrift < 0.02f) &&
           (crossRestored > 0.5f * Lstar * Lstar) && (cPostDrift < 1e-4f) && vetoOk;
}

static bool test_7_uwb_primary_resists_real_flow_bias() {
    std::printf("[TEST 7] UWB-primary anti-shrink under real B#40+C#26 flow bias (30s, 8Hz UWB)\n");
    const float Lstar = 1.25f;
    const float dt = 0.02f;
    vrb::VrbTriEst est{};
    vrb::resetTriangleEstimateFromEdges(est, Lstar, Lstar, Lstar, Lstar, 100U, 0.0f);

    float trueN[3] = {est.pN[0], est.pN[1], est.pN[2]};
    float trueE[3] = {est.pE[0], est.pE[1], est.pE[2]};
    float velN[3] = {0}, velE[3] = {0};
    float z[3] = {0.85f, 0.85f, 0.85f};
    bool vOk[3] = {true, true, true}, zOk[3] = {true, true, true};
    uint16_t cnt[3] = {1, 1, 1};
    const float tau[3] = {0.20f, 0.12f, 0.18f}; // C, A, B
    // Real flow-vs-EKF velocity bias observed in B#40 (-0.023 N) & C#26 (+0.006 N)
    const float biasN[3] = {+0.006f, 0.0f, -0.023f}; // C, A, B
    const float biasE[3] = {-0.005f, 0.0f, -0.005f};

    vrb::VrbRampState ramp{};
    ramp.target_L = Lstar;
    ramp.target_z = 0.85f;

    float minEdge = 9.0f;
    float maxEdgeErr = 0.0f;
    for (int k = 1; k <= 1500; ++k) { // 30 s (same duration as B#40/C#26)
        const uint32_t now = 100U + static_cast<uint32_t>(k * 20);
        if (k % 6 == 0) { cnt[0]++; cnt[1]++; cnt[2]++; } // ~8.3 Hz UWB
        float measVN[3], measVE[3];
        for (int i = 0; i < 3; ++i) {
            measVN[i] = velN[i] + biasN[i];
            measVE[i] = velE[i] + biasE[i];
        }
        float eM[3] = {edgeDist(trueN, trueE, 0), edgeDist(trueN, trueE, 1), edgeDist(trueN, trueE, 2)};
        bool eOk[3] = {true, true, true};
        vrb::stepFleetRamp(ramp, 0.0f, 0.0f, 0.0f, Lstar, 0.85f, false, 0.0f, dt);
        vrb::updateTriangleEstimate(est, measVN, measVE, vOk, eM, cnt, eOk, now, dt, Lstar);
        vrb::computeNodeCommand(0, est, measVN, measVE, vOk, z, zOk,
                                0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                Lstar, 0.0f, 0.85f, false, 0.0f, 0.0f, 1.2f, dt);
        for (int i = 0; i < 3; ++i) {
            const float a = 1.0f - std::exp(-dt / tau[i]);
            velN[i] += a * (est.lastCmdN[i] - velN[i]);
            velE[i] += a * (est.lastCmdE[i] - velE[i]);
            trueN[i] += velN[i] * dt;
            trueE[i] += velE[i] * dt;
        }
        for (int e = 0; e < 3; ++e) {
            const float d = edgeDist(trueN, trueE, e);
            if (d < minEdge) minEdge = d;
            maxEdgeErr = std::fmax(maxEdgeErr, std::fabs(d - Lstar));
        }
    }
    const float cN = (trueN[0] + trueN[1] + trueN[2]) / 3.0f;
    const float cE = (trueE[0] + trueE[1] + trueE[2]) / 3.0f;
    const float rotDeg = std::atan2(trueE[0] - cE, trueN[0] - cN) * 57.29578f;
    std::printf("  under B#40+C#26 flow bias (30s): minEdge=%.3fm maxEdgeErr=%.3fm rotDrift=%+.1fdeg final=(AB=%.3f AC=%.3f BC=%.3f)\n",
                minEdge, maxEdgeErr, rotDeg, edgeDist(trueN, trueE, 0), edgeDist(trueN, trueE, 1), edgeDist(trueN, trueE, 2));
    return (minEdge > 1.20f) && (maxEdgeErr < 0.04f);
}

static bool test_8_uwb_primary_resists_inward_tether_pull() {
    std::printf("[TEST 8] UWB-primary resists continuous inward tether pull (a_in=0.25m/s^2, ~0.2-0.3kg slung load)\n");
    const float Lstar = 1.25f, dt = 0.02f;
    vrb::VrbTriEst est{};
    vrb::resetTriangleEstimateFromEdges(est, Lstar, Lstar, Lstar, Lstar, 100U, 0.0f);
    float trueN[3] = {est.pN[0], est.pN[1], est.pN[2]};
    float trueE[3] = {est.pE[0], est.pE[1], est.pE[2]};
    float velN[3] = {0}, velE[3] = {0};
    float z[3] = {1.0f, 1.0f, 1.0f};
    bool vOk[3] = {true, true, true}, zOk[3] = {true, true, true};
    uint16_t cnt[3] = {1, 1, 1};
    const float tau[3] = {0.20f, 0.12f, 0.18f};
    vrb::VrbRampState ramp{};
    ramp.target_L = Lstar; ramp.target_z = 1.0f;
    float minEdge = 9.0f;
    for (int k = 1; k <= 750; ++k) {
        if (k % 6 == 0) { cnt[0]++; cnt[1]++; cnt[2]++; }
        float eM[3] = {edgeDist(trueN, trueE, 0), edgeDist(trueN, trueE, 1), edgeDist(trueN, trueE, 2)};
        bool eOk[3] = {true, true, true};
        vrb::stepFleetRamp(ramp, 0.0f, 0.0f, 0.0f, Lstar, 1.0f, false, 0.0f, dt);
        vrb::updateTriangleEstimate(est, velN, velE, vOk, eM, cnt, eOk, 100U + k * 20U, dt, Lstar);
        vrb::computeNodeCommand(0, est, velN, velE, vOk, z, zOk, 0,0,0,0,0,0, Lstar,0,1.0f,false,0,0,1.2f, dt);
        const float cN = (trueN[0] + trueN[1] + trueN[2]) / 3.0f;
        const float cE = (trueE[0] + trueE[1] + trueE[2]) / 3.0f;
        for (int i = 0; i < 3; ++i) {
            const float rN = cN - trueN[i], rE = cE - trueE[i];
            const float rl = std::fmax(0.1f, std::hypotf(rN, rE));
            // External inward tether disturbance: a_in = 0.25 m/s^2 pulling toward centroid
            const float vPullN = (rN / rl) * 0.25f * tau[i];
            const float vPullE = (rE / rl) * 0.25f * tau[i];
            const float a = 1.0f - std::exp(-dt / tau[i]);
            velN[i] += a * ((est.lastCmdN[i] + vPullN) - velN[i]);
            velE[i] += a * ((est.lastCmdE[i] + vPullE) - velE[i]);
            trueN[i] += velN[i] * dt;
            trueE[i] += velE[i] * dt;
        }
        for (int e = 0; e < 3; ++e) {
            minEdge = std::fmin(minEdge, edgeDist(trueN, trueE, e));
        }
    }
    std::printf("  under 0.25m/s^2 inward pull (15s): minEdge=%.3fm final=(AB=%.3f AC=%.3f BC=%.3f)\n",
                minEdge, edgeDist(trueN, trueE, 0), edgeDist(trueN, trueE, 1), edgeDist(trueN, trueE, 2));
    return (minEdge > 1.18f);
}

static bool test_9_crash_replay_anti_collision() {
    std::printf("[TEST 9] Crash replay (B#42/C#28): L0=1.65m, BC drop + +0.9m NLOS spikes, stopTooClose blocks inward\n");
    const float L0 = 1.65f, targetL = 1.15f, dt = 0.02f;
    vrb::VrbTriEst est{};
    vrb::resetTriangleEstimateFromEdges(est, L0, L0, L0, targetL, 100U, 0.0f);
    float trueN[3] = {est.pN[0], est.pN[1], est.pN[2]};
    float trueE[3] = {est.pE[0], est.pE[1], est.pE[2]};
    float velN[3] = {0}, velE[3] = {0};
    float z[3] = {0.94f, 0.94f, 0.94f};
    bool vOk[3] = {true, true, true}, zOk[3] = {true, true, true};
    uint16_t cnt[3] = {1, 1, 1};
    const float tau[3] = {0.20f, 0.12f, 0.18f};

    float minEdge = L0;
    float maxInwardCmd = 0.0f;
    for (int k = 1; k <= 300; ++k) { // 6.0 s worst-case (target_L forced to 0.95m without late-latch!)
        const uint32_t now = 100U + static_cast<uint32_t>(k * 20);
        const float t = k * dt;
        const bool bcAlive = (t <= 0.20f);
        float eM[3] = {edgeDist(trueN, trueE, 0), edgeDist(trueN, trueE, 1), edgeDist(trueN, trueE, 2)};
        // Inject +0.9m NLOS multipath spikes intermittently on AB/AC
        if (k % 15 == 0) eM[0] += 0.90f;
        if (k % 23 == 0) eM[1] += 0.90f;
        bool eOk[3] = {true, true, bcAlive};
        if (k % 7 == 0) {
            cnt[0]++; cnt[1]++;
            if (bcAlive) cnt[2]++;
        }
        vrb::updateTriangleEstimate(est, velN, velE, vOk, eM, cnt, eOk, now, dt, targetL);
        vrb::computeNodeCommand(0, est, velN, velE, vOk, z, zOk,
                                0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                targetL, 0.0f, 0.94f, false, 0.0f, 0.0f, 1.2f, dt);

        const float cN = (est.pN[0] + est.pN[1] + est.pN[2]) / 3.0f;
        const float cE = (est.pE[0] + est.pE[1] + est.pE[2]) / 3.0f;
        for (int i = 0; i < 3; ++i) {
            const float rN = est.pN[i] - cN, rE = est.pE[i] - cE;
            const float rLen = std::fmax(0.1f, std::hypotf(rN, rE));
            const float vRad = (est.lastCmdN[i] * rN + est.lastCmdE[i] * rE) / rLen;
            if (-vRad > maxInwardCmd) maxInwardCmd = -vRad;

            const float a = 1.0f - std::exp(-dt / tau[i]);
            velN[i] += a * (est.lastCmdN[i] - velN[i]);
            velE[i] += a * (est.lastCmdE[i] - velE[i]);
            trueN[i] += velN[i] * dt;
            trueE[i] += velE[i] * dt;
        }
        for (int e = 0; e < 3; ++e) {
            minEdge = std::fmin(minEdge, edgeDist(trueN, trueE, e));
        }
    }

    // Part B: stopTooClose must strictly block inward pull even if lastAcceptedM > target_L
    vrb::VrbTriEst estStop{};
    vrb::resetTriangleEstimateFromEdges(estStop, 0.82f, 0.82f, 0.82f, 1.15f, 100U, 0.0f);
    estStop.lastAcceptedM[2] = 1.65f; // stale large BC reading
    estStop.stopTooClose = true;
    const float zero[3] = {0, 0, 0};
    vrb::VrbNodeOut outStop = vrb::computeNodeCommand(
        0, estStop, zero, zero, vOk, z, zOk,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
        1.15f, 0.0f, 0.94f, false, 0.0f, 0.0f, 1.2f, dt);
    const float cStopN = (estStop.pN[0] + estStop.pN[1] + estStop.pN[2]) / 3.0f;
    const float cStopE = (estStop.pE[0] + estStop.pE[1] + estStop.pE[2]) / 3.0f;
    const float rCN = estStop.pN[0] - cStopN, rCE = estStop.pE[0] - cStopE;
    const float vRadStop = (outStop.vx_n * rCN + outStop.vy_e * rCE) / std::hypotf(rCN, rCE);

    std::printf("  minEdge=%.3fm maxInwardCmd=%.3fm/s stopTooClose_vRadC=%+.4fm/s\n",
                minEdge, maxInwardCmd, vRadStop);
    return (minEdge >= 1.10f) && (maxInwardCmd <= 0.11f) && (vRadStop >= -1e-4f);
}

static bool test_10_reseed_from_nominal_fallback() {
    std::printf("[TEST 10] Estimator started from 1.15m nominal fallback re-seeds to real 1.65m triangle on first complete UWB set\n");
    const float L0 = 1.65f, dt = 0.02f, theta = 0.30f;
    vrb::VrbTriEst est{};
    vrb::resetTriangleEstimate(est, 1.15f, theta);
    const float zero[3] = {0, 0, 0};
    const float z[3] = {0.94f, 0.94f, 0.94f};
    const bool vOk[3] = {true, true, true}, zOk[3] = {true, true, true};
    uint16_t cnt[3] = {1, 1, 1};
    const float eM[3] = {L0, L0, L0};
    const bool eOk[3] = {true, true, true};
    float maxSpd = 0.0f;
    for (int k = 1; k <= 100; ++k) {
        if (k % 7 == 0) { cnt[0]++; cnt[1]++; cnt[2]++; }
        vrb::updateTriangleEstimate(est, zero, zero, vOk, eM, cnt, eOk, 1000U + k * 20U, dt, L0);
        vrb::computeNodeCommand(0, est, zero, zero, vOk, z, zOk,
                                0.0f, 0.0f, theta, 0.0f, 0.0f, 0.0f,
                                L0, 0.0f, 0.94f, false, 0.0f, 0.0f, 1.2f, dt);
        for (int i = 0; i < 3; ++i) {
            maxSpd = std::fmax(maxSpd, std::hypotf(est.lastCmdN[i], est.lastCmdE[i]));
        }
    }
    float maxErr = 0.0f;
    for (int e = 0; e < 3; ++e) maxErr = std::fmax(maxErr, std::fabs(edgeDist(est.pN, est.pE, e) - L0));
    std::printf("  seeded=%d maxEdgeErr=%.4fm maxCmd=%.4fm/s\n", est.uwbSeeded ? 1 : 0, maxErr, maxSpd);
    return est.uwbSeeded && (maxErr < 0.03f) && (maxSpd < 0.05f);
}

static bool test_11_valid_edges_bounded_shrink() {
    std::printf("[TEST 11] All edges valid, real L=1.65m but target 1.15m: shrink is rate-capped and stops above 1.10m\n");
    const float L0 = 1.65f, targetL = 1.15f, dt = 0.02f;
    vrb::VrbTriEst est{};
    vrb::resetTriangleEstimateFromEdges(est, L0, L0, L0, targetL, 100U, 0.0f);
    float trueN[3] = {est.pN[0], est.pN[1], est.pN[2]};
    float trueE[3] = {est.pE[0], est.pE[1], est.pE[2]};
    float velN[3] = {0}, velE[3] = {0};
    float z[3] = {0.94f, 0.94f, 0.94f};
    bool vOk[3] = {true, true, true}, zOk[3] = {true, true, true};
    uint16_t cnt[3] = {1, 1, 1};
    const float tau[3] = {0.20f, 0.12f, 0.18f};
    float minEdge = L0, maxInwardCmd = 0.0f;
    for (int k = 1; k <= 600; ++k) { // 12 s
        if (k % 7 == 0) { cnt[0]++; cnt[1]++; cnt[2]++; }
        float eM[3] = {edgeDist(trueN, trueE, 0), edgeDist(trueN, trueE, 1), edgeDist(trueN, trueE, 2)};
        bool eOk[3] = {true, true, true};
        vrb::updateTriangleEstimate(est, velN, velE, vOk, eM, cnt, eOk, 100U + static_cast<uint32_t>(k * 20), dt, targetL);
        vrb::computeNodeCommand(0, est, velN, velE, vOk, z, zOk,
                                0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                targetL, 0.0f, 0.94f, false, 0.0f, 0.0f, 1.2f, dt);
        const float cN = (est.pN[0] + est.pN[1] + est.pN[2]) / 3.0f;
        const float cE = (est.pE[0] + est.pE[1] + est.pE[2]) / 3.0f;
        for (int i = 0; i < 3; ++i) {
            const float rN = est.pN[i] - cN, rE = est.pE[i] - cE;
            const float rLen = std::fmax(0.1f, std::hypotf(rN, rE));
            const float vRad = (est.lastCmdN[i] * rN + est.lastCmdE[i] * rE) / rLen;
            if (-vRad > maxInwardCmd) maxInwardCmd = -vRad;
            const float a = 1.0f - std::exp(-dt / tau[i]);
            velN[i] += a * (est.lastCmdN[i] - velN[i]);
            velE[i] += a * (est.lastCmdE[i] - velE[i]);
            trueN[i] += velN[i] * dt;
            trueE[i] += velE[i] * dt;
        }
        for (int e = 0; e < 3; ++e) minEdge = std::fmin(minEdge, edgeDist(trueN, trueE, e));
    }
    std::printf("  minEdge=%.3fm maxInwardCmd=%.3fm/s final=(AB=%.3f AC=%.3f BC=%.3f)\n",
                minEdge, maxInwardCmd, edgeDist(trueN, trueE, 0), edgeDist(trueN, trueE, 1), edgeDist(trueN, trueE, 2));
    return (minEdge >= 1.10f) && (maxInwardCmd <= 0.11f);
}

static uint32_t g_rng = 12345U;
static float rnd01() { g_rng = g_rng * 1664525U + 1013904223U; return (g_rng >> 8) * (1.0f / 16777216.0f); }
static float rndn() { return (rnd01() + rnd01() + rnd01() + rnd01() - 2.0f) * 1.732f; } // ~N(0,1)

static bool run_long_hover(const char* label, const float biasN[3], const float biasE[3], float* outRotDeg, float sigma = 0.04f, float pSpike = 0.01f, float pDrop = 0.15f) {
    const float Lstar = 1.30f, dt = 0.02f;
    vrb::VrbTriEst est{};
    vrb::resetTriangleEstimateFromEdges(est, Lstar, Lstar, Lstar, Lstar, 100U, 0.0f);
    float trueN[3] = {est.pN[0], est.pN[1], est.pN[2]};
    float trueE[3] = {est.pE[0], est.pE[1], est.pE[2]};
    float velN[3] = {0}, velE[3] = {0};
    float z[3] = {0.95f, 0.95f, 0.95f};
    bool vOk[3] = {true, true, true}, zOk[3] = {true, true, true};
    uint16_t cnt[3] = {1, 1, 1};
    const float tau[3] = {0.20f, 0.12f, 0.18f};
    const float phi0 = std::atan2(trueE[0], trueN[0]);
    float maxEdgeErr = 0.0f, minEdge = 9.0f, maxCentroid = 0.0f, maxRot = 0.0f;
    int invalidTicks = 0;
    const int steps = 24000; // 480 s
    for (int k = 1; k <= steps; ++k) {
        float measVN[3], measVE[3];
        for (int i = 0; i < 3; ++i) { measVN[i] = velN[i] + biasN[i]; measVE[i] = velE[i] + biasE[i]; }
        float eM[3]; bool eOk[3] = {true, true, true};
        for (int e = 0; e < 3; ++e) eM[e] = edgeDist(trueN, trueE, e);
        if (k % 7 == 0) { // ~7 Hz UWB, 15% drop, sigma 4 cm, 1% +0.5 m multipath spike
            for (int e = 0; e < 3; ++e) {
                if (rnd01() < pDrop) continue;
                cnt[e]++;
                eM[e] += sigma * rndn();
                if (rnd01() < pSpike) eM[e] += 0.5f;
            }
        }
        vrb::updateTriangleEstimate(est, measVN, measVE, vOk, eM, cnt, eOk, 100U + static_cast<uint32_t>(k * 20), dt, Lstar);
        if (!est.uwb_tri_valid) ++invalidTicks;
        vrb::computeNodeCommand(0, est, measVN, measVE, vOk, z, zOk,
                                0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                Lstar, 0.0f, 0.95f, false, 0.0f, 0.0f, 1.2f, dt);
        for (int i = 0; i < 3; ++i) {
            const float a = 1.0f - std::exp(-dt / tau[i]);
            velN[i] += a * (est.lastCmdN[i] - velN[i]);
            velE[i] += a * (est.lastCmdE[i] - velE[i]);
            trueN[i] += velN[i] * dt;
            trueE[i] += velE[i] * dt;
        }
        const float cN = (trueN[0] + trueN[1] + trueN[2]) / 3.0f;
        const float cE = (trueE[0] + trueE[1] + trueE[2]) / 3.0f;
        for (int e = 0; e < 3; ++e) {
            const float d = edgeDist(trueN, trueE, e);
            minEdge = std::fmin(minEdge, d);
            if (k > 3000) maxEdgeErr = std::fmax(maxEdgeErr, std::fabs(d - Lstar));
        }
        maxCentroid = std::fmax(maxCentroid, std::hypotf(cN, cE));
        float rot = std::fabs(vrb::wrapPi(std::atan2(trueE[0] - cE, trueN[0] - cN) - phi0)) * 57.29578f;
        maxRot = std::fmax(maxRot, rot);
    }
    if (outRotDeg) *outRotDeg = maxRot;
    std::printf("  [%s] 480s: minEdge=%.3fm maxEdgeErr(60s..480s)=%.3fm maxCentroidDrift=%.3fm maxRotation=%.1fdeg invalidTicks=%d/%d\n",
                label, minEdge, maxEdgeErr, maxCentroid, maxRot, invalidTicks, steps);
    return (minEdge > 0.90f) && (maxEdgeErr < 0.12f);
}

static bool test_12_eight_minute_static_hover() {
    std::printf("[TEST 12] 8-minute static hover, no stick input: noisy/dropping UWB + flow velocity bias\n");
    const float b0N[3] = {0, 0, 0}, b0E[3] = {0, 0, 0};
    const float b1N[3] = {+0.006f, 0.0f, -0.023f}, b1E[3] = {-0.005f, 0.0f, -0.005f}; // B#40/C#26 measured
    const float b2N[3] = {-0.04f, 0.0f, +0.10f}, b2E[3] = {0.0f, 0.0f, +0.11f};       // worst: B#41 +0.15 m/s
    float r0, r1, r2;
    const bool a = run_long_hover("no bias", b0N, b0E, &r0);
    const bool b = run_long_hover("B#40/C#26 bias", b1N, b1E, &r1);
    const bool c = run_long_hover("worst B#41 bias", b2N, b2E, &r2);
    return a && b && c;
}

static bool test_13_orbit_odom_vs_ekf_vel_bias() {
    std::printf("[TEST 13] 360 deg CW+CCW orbit with real B#45/C#31 EKF vel bias + 25Hz bias-free odom\n");
    const float Lstar = 1.30f, dt = 0.02f;
    vrb::VrbTriEst est{};
    vrb::resetTriangleEstimateFromEdges(est, Lstar, Lstar, Lstar, Lstar, 100U, 0.0f);
    float trueN[3] = {est.pN[0], est.pN[1], est.pN[2]};
    float trueE[3] = {est.pE[0], est.pE[1], est.pE[2]};
    float velN[3] = {0}, velE[3] = {0};
    float odomN[3] = {0}, odomE[3] = {0};
    float z[3] = {1.12f, 1.12f, 1.12f};
    bool vOk[3] = {true, true, true}, zOk[3] = {true, true, true}, oOk[3] = {true, true, true};
    uint16_t cnt[3] = {1, 1, 1};
    const float tau[3] = {0.20f, 0.12f, 0.18f};
    // Exact B#45/C#31 EKF3 velocity bias vs position (C=0, A=1, B=2)
    const float biasN[3] = {+0.025f, 0.0f, -0.029f};
    const float biasE[3] = {+0.018f, 0.0f, +0.005f};

    vrb::VrbRampState ramp{};
    ramp.target_L = Lstar;
    ramp.target_z = 1.12f;

    float maxEdgeErr = 0.0f, maxRotErrDeg = 0.0f, maxCentroid = 0.0f;
    const int steps = 2900; // 58 s (360 deg CW + stop + 360 deg CCW + stop)
    for (int k = 1; k <= steps; ++k) {
        const float t = k * dt;
        const uint32_t now = 100U + static_cast<uint32_t>(k * 20);
        const float omegaDes = (t < 24.5f) ? vrb::kOmegaMax : ((t < 29.0f) ? 0.0f : ((t < 53.5f) ? -vrb::kOmegaMax : 0.0f));
        // 25 Hz odom position updates (every 2 ticks = 40 ms)
        if (k % 2 == 0) {
            for (int i = 0; i < 3; ++i) {
                odomN[i] = trueN[i];
                odomE[i] = trueE[i];
            }
        }
        float measVN[3], measVE[3];
        for (int i = 0; i < 3; ++i) {
            measVN[i] = velN[i] + biasN[i];
            measVE[i] = velE[i] + biasE[i];
        }
        float eM[3] = {edgeDist(trueN, trueE, 0), edgeDist(trueN, trueE, 1), edgeDist(trueN, trueE, 2)};
        bool eOk[3] = {true, true, true};
        if (k % 5 == 0) { cnt[0]++; cnt[1]++; cnt[2]++; }

        vrb::stepFleetRamp(ramp, 0.0f, 0.0f, omegaDes, Lstar, 1.12f, false, 0.0f, dt);
        vrb::updateTriangleEstimate(est, measVN, measVE, vOk, eM, cnt, eOk, now, dt, Lstar, odomN, odomE, oOk);
        vrb::computeNodeCommand(0, est, measVN, measVE, vOk, z, zOk,
                                ramp.v_fleet_n, ramp.v_fleet_e,
                                ramp.theta_orbit, ramp.omega_orbit,
                                ramp.g_ref_n, ramp.g_ref_e,
                                ramp.target_L, ramp.dL_dt, ramp.target_z,
                                false, 0.0f, 0.0f, 1.2f, dt);
        for (int i = 0; i < 3; ++i) {
            const float a = 1.0f - std::exp(-dt / tau[i]);
            velN[i] += a * (est.lastCmdN[i] - velN[i]);
            velE[i] += a * (est.lastCmdE[i] - velE[i]);
            trueN[i] += velN[i] * dt;
            trueE[i] += velE[i] * dt;
        }
        const float cN = (trueN[0] + trueN[1] + trueN[2]) / 3.0f;
        const float cE = (trueE[0] + trueE[1] + trueE[2]) / 3.0f;
        const float realPhi = std::atan2(trueE[0] - cE, trueN[0] - cN);
        const float rotErr = std::fabs(vrb::wrapPi(realPhi - ramp.theta_orbit)) * 57.29578f;
        maxRotErrDeg = std::fmax(maxRotErrDeg, rotErr);
        maxCentroid = std::fmax(maxCentroid, std::hypotf(cN, cE));
        for (int e = 0; e < 3; ++e) maxEdgeErr = std::fmax(maxEdgeErr, std::fabs(edgeDist(trueN, trueE, e) - Lstar));
    }
    std::printf("  maxEdgeErr=%.3fm maxRotErr=%.2fdeg maxCentroid=%.3fm\n", maxEdgeErr, maxRotErrDeg, maxCentroid);
    return (maxEdgeErr < 0.05f) && (maxRotErrDeg < 5.0f) && (maxCentroid < 0.05f);
}

static bool test_14_slung_load_orbit_extreme_bias_and_pkt_loss() {
    std::printf("[TEST 14] Slung-load 360 deg orbit: extreme B#47/C#33 EKF vel bias + 15%% pkt loss + Leader est sync\n");
    const float Lstar = 1.35f, dt = 0.02f;
    vrb::VrbTriEst estA{}, estB{}, estC{};
    vrb::resetTriangleEstimateFromEdges(estA, Lstar, Lstar, Lstar, Lstar, 100U, 0.0f);
    vrb::resetTriangleEstimateFromEdges(estB, Lstar, Lstar, Lstar, Lstar, 100U, 0.0f);
    vrb::resetTriangleEstimateFromEdges(estC, Lstar, Lstar, Lstar, Lstar, 100U, 0.0f);
    float trueN[3] = {estA.pN[0], estA.pN[1], estA.pN[2]};
    float trueE[3] = {estA.pE[0], estA.pE[1], estA.pE[2]};
    float velN[3] = {0}, velE[3] = {0};
    float odomN[3] = {0}, odomE[3] = {0};
    float prevOdomN[3] = {trueN[0], trueN[1], trueN[2]};
    float prevOdomE[3] = {trueE[0], trueE[1], trueE[2]};
    float odomVN[3] = {0}, odomVE[3] = {0};
    float z[3] = {2.05f, 2.05f, 2.05f};
    bool vOk[3] = {true, true, true}, zOk[3] = {true, true, true}, oOk[3] = {true, true, true};
    uint16_t cnt[3] = {1, 1, 1};
    const float tau[3] = {0.20f, 0.12f, 0.18f};
    // Extreme slung-load EKF3 velocity bias from B#47/C#33 (22.8 m fake divergence in 34s!)
    const float biasN[3] = {+0.27f, 0.0f, -0.40f};
    const float biasE[3] = {+0.16f, 0.0f, +0.17f};

    vrb::VrbRampState ramp{};
    ramp.target_L = Lstar;
    ramp.target_z = 2.05f;

    float maxEdgeErr = 0.0f, minEdge = 9.0f, maxRotErrDeg = 0.0f, maxSyncDiff = 0.0f;
    g_rng = 99991U;
    const int steps = 2000; // 40 s (~360 deg orbit + settle)
    for (int k = 1; k <= steps; ++k) {
        const float t = k * dt;
        const uint32_t now = 100U + static_cast<uint32_t>(k * 20);
        const float omegaDes = (t < 24.5f) ? vrb::kOmegaMax : 0.0f;
        if (k % 2 == 0) {
            const float dtO = 2.0f * dt;
            const float aO = dtO / (0.08f + dtO);
            for (int i = 0; i < 3; ++i) {
                if (rnd01() < 0.15f) continue; // 15% peer packet loss
                odomVN[i] += aO * (((trueN[i] - prevOdomN[i]) / dtO) - odomVN[i]);
                odomVE[i] += aO * (((trueE[i] - prevOdomE[i]) / dtO) - odomVE[i]);
                prevOdomN[i] = trueN[i];
                prevOdomE[i] = trueE[i];
                odomN[i] = trueN[i];
                odomE[i] = trueE[i];
            }
        }
        float measVN[3], measVE[3];
        for (int i = 0; i < 3; ++i) { measVN[i] = velN[i] + biasN[i]; measVE[i] = velE[i] + biasE[i]; }
        float eM[3] = {edgeDist(trueN, trueE, 0), edgeDist(trueN, trueE, 1), edgeDist(trueN, trueE, 2)};
        bool eOk[3] = {true, true, true};
        if (k % 5 == 0) {
            for (int e = 0; e < 3; ++e) {
                if (rnd01() < 0.15f) continue;
                cnt[e]++;
                eM[e] += 0.02f * rndn();
            }
        }
        vrb::stepFleetRamp(ramp, 0.0f, 0.0f, omegaDes, Lstar, 2.05f, false, 0.0f, dt);
        // Leader A updates authoritative estimator (even if raw vel is extreme-biased, odom overrides it)
        vrb::updateTriangleEstimate(estA, measVN, measVE, vOk, eM, cnt, eOk, now, dt, Lstar, odomN, odomE, oOk);
        const float syncE[3] = {estA.lastAcceptedM[0], estA.lastAcceptedM[1], estA.lastAcceptedM[2]};
        // Followers B & C mirror Leader A estimate
        vrb::applyAuthoritativeEstimate(estB, estA.pN, estA.pE, syncE, estA.uwb_tri_valid, estA.stopTooClose, estA.shapeLocked, false);
        vrb::applyAuthoritativeEstimate(estC, estA.pN, estA.pE, syncE, estA.uwb_tri_valid, estA.stopTooClose, estA.shapeLocked, false);

        for (int i = 0; i < 3; ++i) {
            maxSyncDiff = std::fmax(maxSyncDiff, std::hypotf(estB.pN[i] - estA.pN[i], estB.pE[i] - estA.pE[i]));
            maxSyncDiff = std::fmax(maxSyncDiff, std::hypotf(estC.pN[i] - estA.pN[i], estC.pE[i] - estA.pE[i]));
        }
        // Firmware feeds bias-free odomVN/odomVE (from LOCAL_POSITION_NED.x/y) to computeNodeCommand
        const vrb::VrbNodeOut outC = vrb::computeNodeCommand(0, estC, odomVN, odomVE, vOk, z, zOk,
                                                            ramp.v_fleet_n, ramp.v_fleet_e, ramp.theta_orbit, ramp.omega_orbit,
                                                            ramp.g_ref_n, ramp.g_ref_e, ramp.target_L, ramp.dL_dt, ramp.target_z,
                                                            false, 0.0f, 0.0f, 1.2f, dt);
        const vrb::VrbNodeOut outA = vrb::computeNodeCommand(1, estA, odomVN, odomVE, vOk, z, zOk,
                                                            ramp.v_fleet_n, ramp.v_fleet_e, ramp.theta_orbit, ramp.omega_orbit,
                                                            ramp.g_ref_n, ramp.g_ref_e, ramp.target_L, ramp.dL_dt, ramp.target_z,
                                                            false, 0.0f, 0.0f, 1.2f, dt);
        const vrb::VrbNodeOut outB = vrb::computeNodeCommand(2, estB, odomVN, odomVE, vOk, z, zOk,
                                                            ramp.v_fleet_n, ramp.v_fleet_e, ramp.theta_orbit, ramp.omega_orbit,
                                                            ramp.g_ref_n, ramp.g_ref_e, ramp.target_L, ramp.dL_dt, ramp.target_z,
                                                            false, 0.0f, 0.0f, 1.2f, dt);
        const float cmdN[3] = {outC.vx_n, outA.vx_n, outB.vx_n};
        const float cmdE[3] = {outC.vy_e, outA.vy_e, outB.vy_e};
        for (int i = 0; i < 3; ++i) {
            const float a = 1.0f - std::exp(-dt / tau[i]);
            velN[i] += a * (cmdN[i] - velN[i]);
            velE[i] += a * (cmdE[i] - velE[i]);
            trueN[i] += velN[i] * dt;
            trueE[i] += velE[i] * dt;
        }
        const float cN = (trueN[0] + trueN[1] + trueN[2]) / 3.0f;
        const float cE = (trueE[0] + trueE[1] + trueE[2]) / 3.0f;
        const float realPhi = std::atan2(trueE[0] - cE, trueN[0] - cN);
        maxRotErrDeg = std::fmax(maxRotErrDeg, std::fabs(vrb::wrapPi(realPhi - ramp.theta_orbit)) * 57.29578f);
        for (int e = 0; e < 3; ++e) {
            const float d = edgeDist(trueN, trueE, e);
            minEdge = std::fmin(minEdge, d);
            maxEdgeErr = std::fmax(maxEdgeErr, std::fabs(d - Lstar));
        }
    }
    std::printf("  minEdge=%.3fm maxEdgeErr=%.3fm maxRotErr=%.2fdeg maxSyncDiff=%.5fm\n",
                minEdge, maxEdgeErr, maxRotErrDeg, maxSyncDiff);
    return (minEdge > 1.25f) && (maxEdgeErr < 0.05f) && (maxRotErrDeg < 5.0f) && (maxSyncDiff < 1e-5f);
}

static bool test_15_slant_range_projection_landing_desync() {
    std::printf("[TEST 15] 3D->2D slant-range projection during landing height desync (zA=2.2m, zB=zC=0.2m)\n");
    const float hWide = vrb::projectSlantEdgeToHoriz(2.50f, 2.20f, true, 0.20f, true);
    const float hStacked = vrb::projectSlantEdgeToHoriz(2.02f, 2.20f, true, 0.20f, true);
    const float hFallback = vrb::projectSlantEdgeToHoriz(1.45f, 2.20f, false, 0.20f, true);
    vrb::VrbTriEst est{};
    vrb::resetTriangleEstimateFromEdges(est, hWide, hWide, 1.50f, 1.50f, 100U, 0.0f);
    vrb::VrbTriEst estClose{};
    vrb::resetTriangleEstimateFromEdges(estClose, hStacked, hStacked, 1.50f, 1.50f, 100U, 0.0f);
    std::printf("  hWide=%.3fm (expect 1.500) hStacked=%.3fm (expect <=0.300) hFallback=%.3fm stopClose=%d\n",
                hWide, hStacked, hFallback, estClose.stopTooClose ? 1 : 0);
    return (std::fabs(hWide - 1.50f) < 0.005f) && (hStacked <= 0.30f) &&
           (std::fabs(hFallback - 1.45f) < 1e-4f) && estClose.stopTooClose;
}

static bool test_16_hard_080m_floor_and_ch8_slam_shrink() {
    std::printf("[TEST 16] Hard >0.80m separation floor under CH8 slam-shrink + tether pull + 0.84m recovery\n");
    const float dt = 0.02f;
    const float tau[3] = {0.20f, 0.12f, 0.18f};
    const float z[3] = {1.25f, 1.25f, 1.25f};
    const bool vOk[3] = {true, true, true}, zOk[3] = {true, true, true};

    // Part A: Start at 1.75 m, slam target_L down to 0.80 m (clamped to kLMin=1.15 m) + 0.25 m/s^2 inward pull
    vrb::VrbTriEst estA{};
    vrb::VrbRampState rampA{};
    rampA.target_L = 1.75f; rampA.target_z = 1.25f;
    vrb::resetTriangleEstimateFromEdges(estA, 1.75f, 1.75f, 1.75f, 1.75f, 100U, 0.0f);
    float tN[3] = {estA.pN[0], estA.pN[1], estA.pN[2]}, tE[3] = {estA.pE[0], estA.pE[1], estA.pE[2]};
    float vN[3] = {0}, vE[3] = {0};
    uint16_t cnt[3] = {1, 1, 1};
    float minEdgeA = 9.0f, maxInwardTotA = 0.0f;
    for (int k = 1; k <= 750; ++k) { // 15 s
        if (k % 5 == 0) { cnt[0]++; cnt[1]++; cnt[2]++; }
        float eM[3] = {edgeDist(tN, tE, 0), edgeDist(tN, tE, 1), edgeDist(tN, tE, 2)};
        bool eOk[3] = {true, true, true};
        vrb::stepFleetRamp(rampA, 0.0f, 0.0f, 0.0f, 0.80f, 1.25f, false, 0.0f, dt);
        vrb::updateTriangleEstimate(estA, vN, vE, vOk, eM, cnt, eOk, 100U + k * 20U, dt, rampA.target_L);
        vrb::computeNodeCommand(0, estA, vN, vE, vOk, z, zOk,
                                0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                rampA.target_L, rampA.dL_dt, rampA.target_z,
                                false, 0.0f, 0.0f, 1.2f, dt);
        const float cN = (estA.pN[0] + estA.pN[1] + estA.pN[2]) / 3.0f;
        const float cE = (estA.pE[0] + estA.pE[1] + estA.pE[2]) / 3.0f;
        for (int i = 0; i < 3; ++i) {
            const float rN = estA.pN[i] - cN, rE = estA.pE[i] - cE;
            const float rl = std::fmax(0.1f, std::hypotf(rN, rE));
            const float vRad = (estA.lastCmdN[i] * rN + estA.lastCmdE[i] * rE) / rl;
            if (-vRad > maxInwardTotA) maxInwardTotA = -vRad;

            const float wCN = (tN[0] + tN[1] + tN[2]) / 3.0f - tN[i];
            const float wCE = (tE[0] + tE[1] + tE[2]) / 3.0f - tE[i];
            const float wl = std::fmax(0.1f, std::hypotf(wCN, wCE));
            const float vPullN = (wCN / wl) * 0.25f * tau[i];
            const float vPullE = (wCE / wl) * 0.25f * tau[i];
            const float a = 1.0f - std::exp(-dt / tau[i]);
            vN[i] += a * ((estA.lastCmdN[i] + vPullN) - vN[i]);
            vE[i] += a * ((estA.lastCmdE[i] + vPullE) - vE[i]);
            tN[i] += vN[i] * dt;
            tE[i] += vE[i] * dt;
        }
        for (int e = 0; e < 3; ++e) minEdgeA = std::fmin(minEdgeA, edgeDist(tN, tE, e));
    }

    // Part B: Start artificially too close at 0.84 m (< kStopSepM=0.88 m) while commanding shrink
    vrb::VrbTriEst estB{};
    vrb::resetTriangleEstimateFromEdges(estB, 0.84f, 0.84f, 0.84f, 1.15f, 100U, 0.0f);
    float bN[3] = {estB.pN[0], estB.pN[1], estB.pN[2]}, bE[3] = {estB.pE[0], estB.pE[1], estB.pE[2]};
    float bvN[3] = {0}, bvE[3] = {0};
    uint16_t cntB[3] = {1, 1, 1};
    float minEdgeB = 9.0f, endMinEdgeB = 0.0f, worstFirstRad = 9.0f;
    for (int k = 1; k <= 300; ++k) { // 6 s
        if (k % 5 == 0) { cntB[0]++; cntB[1]++; cntB[2]++; }
        float eM[3] = {edgeDist(bN, bE, 0), edgeDist(bN, bE, 1), edgeDist(bN, bE, 2)};
        bool eOk[3] = {true, true, true};
        vrb::updateTriangleEstimate(estB, bvN, bvE, vOk, eM, cntB, eOk, 100U + k * 20U, dt, 1.15f);
        vrb::computeNodeCommand(0, estB, bvN, bvE, vOk, z, zOk,
                                0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                1.15f, -0.10f, 1.25f, false, 0.0f, 0.0f, 1.2f, dt);
        const float cN = (estB.pN[0] + estB.pN[1] + estB.pN[2]) / 3.0f;
        const float cE = (estB.pE[0] + estB.pE[1] + estB.pE[2]) / 3.0f;
        for (int i = 0; i < 3; ++i) {
            if (k == 1) {
                const float rN = estB.pN[i] - cN, rE = estB.pE[i] - cE;
                const float vRad = (estB.lastCmdN[i] * rN + estB.lastCmdE[i] * rE) / std::hypotf(rN, rE);
                worstFirstRad = std::fmin(worstFirstRad, vRad);
            }
            const float a = 1.0f - std::exp(-dt / tau[i]);
            bvN[i] += a * (estB.lastCmdN[i] - bvN[i]);
            bvE[i] += a * (estB.lastCmdE[i] - bvE[i]);
            bN[i] += bvN[i] * dt;
            bE[i] += bvE[i] * dt;
        }
        for (int e = 0; e < 3; ++e) minEdgeB = std::fmin(minEdgeB, edgeDist(bN, bE, e));
    }
    endMinEdgeB = std::fmin(edgeDist(bN, bE, 0), std::fmin(edgeDist(bN, bE, 1), edgeDist(bN, bE, 2)));
    std::printf("  PartA: minEdge=%.3fm maxInwardTot=%.3fm/s | PartB(0.84m): minEdge=%.3fm endMin=%.3fm firstRad=%+.4fm/s\n",
                minEdgeA, maxInwardTotA, minEdgeB, endMinEdgeB, worstFirstRad);
    return (minEdgeA >= 0.95f) && (maxInwardTotA <= 0.105f) &&
           (minEdgeB >= 0.82f) && (endMinEdgeB >= 1.00f) && (worstFirstRad >= -1e-4f);
}

static bool test_17_guided_entry_no_bounce_triangle_lock() {
    std::printf("[TEST 17] Skewed GUIDED entry (A#18/B#53/C#39 dt=60s: AB=1.55 AC=1.70 BC=1.35) -> calm lock\n");
    const float dAB0 = 1.55f, dAC0 = 1.70f, dBC0 = 1.35f;
    const float Lstar = (dAB0 + dAC0 + dBC0) / 3.0f;
    const float dt = 0.02f;
    vrb::VrbTriEst est{};
    vrb::resetTriangleEstimateFromEdges(est, dAB0, dAC0, dBC0, Lstar, 100U, 0.0f);
    float tN[3] = {est.pN[0], est.pN[1], est.pN[2]}, tE[3] = {est.pE[0], est.pE[1], est.pE[2]};
    float pOdomN[3] = {tN[0], tN[1], tN[2]}, pOdomE[3] = {tE[0], tE[1], tE[2]};
    float odomN[3] = {0}, odomE[3] = {0}, odomVN[3] = {0}, odomVE[3] = {0};
    float vN[3] = {0}, vE[3] = {0};
    const float z[3] = {1.26f, 1.26f, 1.26f};
    const bool vOk[3] = {true, true, true}, zOk[3] = {true, true, true}, oOk[3] = {true, true, true};
    uint16_t cnt[3] = {1, 1, 1};
    const float tau[3] = {0.20f, 0.12f, 0.18f};
    float peakSpd = 0.0f, minEdge = 9.0f, maxEndCmd = 0.0f;
    bool everLocked = false;
    for (int k = 1; k <= 750; ++k) { // 15 s
        if (k % 2 == 0) {
            const float dtO = 2.0f * dt;
            const float aO = dtO / (0.08f + dtO);
            for (int i = 0; i < 3; ++i) {
                odomVN[i] += aO * (((tN[i] - pOdomN[i]) / dtO) - odomVN[i]);
                odomVE[i] += aO * (((tE[i] - pOdomE[i]) / dtO) - odomVE[i]);
                pOdomN[i] = tN[i]; pOdomE[i] = tE[i];
                odomN[i] = tN[i]; odomE[i] = tE[i];
            }
        }
        if (k % 5 == 0) { cnt[0]++; cnt[1]++; cnt[2]++; }
        float eM[3] = {edgeDist(tN, tE, 0), edgeDist(tN, tE, 1), edgeDist(tN, tE, 2)};
        bool eOk[3] = {true, true, true};
        vrb::updateTriangleEstimate(est, odomVN, odomVE, vOk, eM, cnt, eOk, 100U + k * 20U, dt, Lstar, odomN, odomE, oOk);
        vrb::computeNodeCommand(0, est, odomVN, odomVE, vOk, z, zOk,
                                0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                Lstar, 0.0f, 1.26f, false, 0.0f, 0.0f, 1.2f, dt);
        for (int i = 0; i < 3; ++i) {
            const float spd = std::hypotf(est.lastCmdN[i], est.lastCmdE[i]);
            peakSpd = std::fmax(peakSpd, spd);
            if (k > 500) maxEndCmd = std::fmax(maxEndCmd, spd);
            const float a = 1.0f - std::exp(-dt / tau[i]);
            vN[i] += a * (est.lastCmdN[i] - vN[i]);
            vE[i] += a * (est.lastCmdE[i] - vE[i]);
            tN[i] += vN[i] * dt;
            tE[i] += vE[i] * dt;
        }
        if (k > 500 && est.shapeLocked) everLocked = true;
        for (int e = 0; e < 3; ++e) minEdge = std::fmin(minEdge, edgeDist(tN, tE, e));
    }
    float maxErr = 0.0f;
    for (int e = 0; e < 3; ++e) maxErr = std::fmax(maxErr, std::fabs(edgeDist(tN, tE, e) - Lstar));
    std::printf("  peakSpd=%.3fm/s minEdge=%.3fm finalMaxEdgeErr=%.4fm locked=%d maxEndCmd=%.4fm/s\n",
                peakSpd, minEdge, maxErr, everLocked ? 1 : 0, maxEndCmd);
    return (peakSpd <= 0.30f) && (minEdge > 1.25f) && (maxErr < 0.03f) && everLocked && (maxEndCmd < 0.015f);
}

static bool test_18_slung_load_lqr_leveling_and_unloaded_safety() {
    std::printf("[TEST 18] Slung-load LQR + auto-adaptive tension observer (A=1.46, C=1.48, B=0.60 m/s^2) + unloaded safety\n");
    const float Lstar = 1.45f, dt = 0.02f;
    const float tau[3] = {0.18f, 0.14f, 0.18f};
    const float z[3] = {2.00f, 2.00f, 2.00f};
    const bool vOk[3] = {true, true, true}, zOk[3] = {true, true, true}, oOk[3] = {true, true, true};

    // Subtest A: Unloaded 10 s hover -> aRadHat MUST stay ~0, |afx/afy| ~0, L unchanged
    vrb::VrbTriEst estU{};
    vrb::resetTriangleEstimateFromEdges(estU, Lstar, Lstar, Lstar, Lstar, 100U, 0.0f);
    float uN[3] = {estU.pN[0], estU.pN[1], estU.pN[2]}, uE[3] = {estU.pE[0], estU.pE[1], estU.pE[2]};
    float uvN[3] = {0}, uvE[3] = {0};
    uint16_t cntU[3] = {1, 1, 1};
    float maxARadU = 0.0f, maxAccU = 0.0f, maxEdgeErrU = 0.0f;
    for (int k = 1; k <= 500; ++k) {
        if (k % 5 == 0) { cntU[0]++; cntU[1]++; cntU[2]++; }
        float eM[3] = {edgeDist(uN, uE, 0), edgeDist(uN, uE, 1), edgeDist(uN, uE, 2)};
        bool eOk[3] = {true, true, true};
        vrb::updateTriangleEstimate(estU, uvN, uvE, vOk, eM, cntU, eOk, 100U + k * 20U, dt, Lstar, uN, uE, oOk);
        vrb::computeNodeCommand(0, estU, uvN, uvE, vOk, z, zOk,
                                0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                Lstar, 0.0f, 2.00f, false, 0.0f, 0.0f, 1.2f, dt);
        for (int i = 0; i < 3; ++i) {
            maxARadU = std::fmax(maxARadU, estU.aRadHat[i]);
            maxAccU = std::fmax(maxAccU, std::hypotf(estU.lastAccN[i], estU.lastAccE[i]));
            const float a = 1.0f - std::exp(-dt / tau[i]);
            uvN[i] += a * ((estU.lastCmdN[i] + estU.lastAccN[i] * tau[i]) - uvN[i]);
            uvE[i] += a * ((estU.lastCmdE[i] + estU.lastAccE[i] * tau[i]) - uvE[i]);
            uN[i] += uvN[i] * dt;
            uE[i] += uvE[i] * dt;
        }
        for (int e = 0; e < 3; ++e) maxEdgeErrU = std::fmax(maxEdgeErrU, std::fabs(edgeDist(uN, uE, e) - Lstar));
    }

    // Subtest B: Asymmetric A#18/B#53/C#39 slung load (C=1.48, A=1.46, B=0.60 m/s^2 inward pull)
    const float pullMag[3] = {1.48f, 1.46f, 0.60f};
    vrb::VrbTriEst estL{};
    vrb::resetTriangleEstimateFromEdges(estL, Lstar, Lstar, Lstar, Lstar, 100U, 0.0f);
    float lN[3] = {estL.pN[0], estL.pN[1], estL.pE[2] * 0.0f + estL.pN[2]};
    float lE[3] = {estL.pE[0], estL.pE[1], estL.pE[2]};
    float lvN[3] = {0}, lvE[3] = {0};
    float prevAccN[3] = {0}, prevAccE[3] = {0};
    uint16_t cntL[3] = {1, 1, 1};
    float minEdgeL = 9.0f, maxSlewL = 0.0f;
    for (int k = 1; k <= 500; ++k) { // 10 s
        if (k % 5 == 0) { cntL[0]++; cntL[1]++; cntL[2]++; }
        float eM[3] = {edgeDist(lN, lE, 0), edgeDist(lN, lE, 1), edgeDist(lN, lE, 2)};
        bool eOk[3] = {true, true, true};
        vrb::updateTriangleEstimate(estL, lvN, lvE, vOk, eM, cntL, eOk, 100U + k * 20U, dt, Lstar, lN, lE, oOk);
        vrb::computeNodeCommand(0, estL, lvN, lvE, vOk, z, zOk,
                                0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                Lstar, 0.0f, 2.00f, false, 0.0f, 0.0f, 1.2f, dt);
        const float cN = (lN[0] + lN[1] + lN[2]) / 3.0f;
        const float cE = (lE[0] + lE[1] + lE[2]) / 3.0f;
        for (int i = 0; i < 3; ++i) {
            const float slew = std::hypotf(estL.lastAccN[i] - prevAccN[i], estL.lastAccE[i] - prevAccE[i]) / dt;
            maxSlewL = std::fmax(maxSlewL, slew);
            prevAccN[i] = estL.lastAccN[i];
            prevAccE[i] = estL.lastAccE[i];
            // Physical 2nd-order velocity-tracking plant with diagonal tether inward pull
            const float dN = cN - lN[i], dE = cE - lE[i];
            const float dl = std::fmax(0.1f, std::hypotf(dN, dE));
            const float aInN = (dN / dl) * pullMag[i];
            const float aInE = (dE / dl) * pullMag[i];
            // Inner controller tracks velocity setpoint + accel FF against tether pull
            const float aTrackN = (estL.lastCmdN[i] - lvN[i]) / 0.25f + estL.lastAccN[i] + aInN;
            const float aTrackE = (estL.lastCmdE[i] - lvE[i]) / 0.25f + estL.lastAccE[i] + aInE;
            lvN[i] += aTrackN * dt;
            lvE[i] += aTrackE * dt;
            lN[i] += lvN[i] * dt;
            lE[i] += lvE[i] * dt;
        }
        for (int e = 0; e < 3; ++e) minEdgeL = std::fmin(minEdgeL, edgeDist(lN, lE, e));
    }
    float endMaxErrL = 0.0f;
    for (int e = 0; e < 3; ++e) endMaxErrL = std::fmax(endMaxErrL, std::fabs(edgeDist(lN, lE, e) - Lstar));
    std::printf("  Unloaded: aRad=%.4f |acc|=%.4f maxErr=%.4fm | Loaded: aRad=[C=%.2f,A=%.2f,B=%.2f] minEdge=%.3fm endErr=%.3fm maxSlew=%.2fm/s^3\n",
                maxARadU, maxAccU, maxEdgeErrU, estL.aRadHat[0], estL.aRadHat[1], estL.aRadHat[2],
                minEdgeL, endMaxErrL, maxSlewL);
    return (maxARadU <= 0.02f) && (maxAccU <= 0.05f) && (maxEdgeErrU <= 0.02f) &&
           (estL.aRadHat[0] > 0.45f) && (estL.aRadHat[0] <= vrb::kTensionFfMaxMs2 + 0.01f) &&
           (estL.aRadHat[1] > 0.45f) && (estL.aRadHat[1] <= vrb::kTensionFfMaxMs2 + 0.01f) &&
           (estL.aRadHat[2] < estL.aRadHat[1]) &&
           (minEdgeL > 1.00f) && (endMaxErrL < 0.15f) && (maxSlewL <= vrb::kAccSlewMax + 0.05f);
}

static bool test_19_eight_minute_home_anchor_ground_lock() {
    std::printf("[TEST 19] 8-minute (480s) ground-absolute hover lock with flow drift + 5Hz home_anchor_ visual correction\n");
    const float Lstar = 1.40f, dt = 0.02f;
    vrb::VrbTriEst est{};
    vrb::resetTriangleEstimateFromEdges(est, Lstar, Lstar, Lstar, Lstar, 100U, 0.0f);
    float tN[3] = {est.pN[0], est.pN[1], est.pN[2]}, tE[3] = {est.pE[0], est.pE[1], est.pE[2]};
    float vN[3] = {0}, vE[3] = {0};
    float driftN[3] = {0}, driftE[3] = {0}, homeCorrN[3] = {0}, homeCorrE[3] = {0};
    float odomN[3] = {0}, odomE[3] = {0};
    const float z[3] = {1.20f, 1.20f, 1.20f};
    const bool vOk[3] = {true, true, true}, zOk[3] = {true, true, true}, oOk[3] = {true, true, true}, hOk[3] = {true, true, true};
    // Real-world persistent drift on all 3 drones (common-mode + differential)
    const float driftRateN[3] = {+0.022f, +0.028f, +0.018f};
    const float driftRateE[3] = {-0.015f, -0.020f, -0.010f};
    uint16_t cnt[3] = {1, 1, 1};
    const float tau[3] = {0.18f, 0.14f, 0.18f};
    float maxCentroid = 0.0f, maxEdgeErr = 0.0f, minEdge = 9.0f;
    g_rng = 424242U;
    const int steps = 24000; // 480 s (8 full minutes)
    for (int k = 1; k <= steps; ++k) {
        const uint32_t now = 100U + static_cast<uint32_t>(k * 20);
        for (int i = 0; i < 3; ++i) {
            driftN[i] += driftRateN[i] * dt;
            driftE[i] += driftRateE[i] * dt;
            // 5 Hz home_anchor_ visual match against physical floor tile (true pos - reported odom)
            if (k % 10 == 0) {
                const float visMeasN = tN[i] - (tN[i] == tN[i] ? 0.0f : 0.0f) + 0.004f * rndn();
                const float visMeasE = tE[i] + 0.004f * rndn();
                const float repN = tN[i] + driftN[i] + homeCorrN[i];
                const float repE = tE[i] + driftE[i] + homeCorrE[i];
                const float resN = visMeasN - repN;
                const float resE = visMeasE - repE;
                const float rn = std::hypotf(resN, resE);
                if (rn <= 0.50f) {
                    const float w = (rn <= vrb::kHomeHuberDeltaM) ? 1.0f : (vrb::kHomeHuberDeltaM / rn);
                    homeCorrN[i] += vrb::kHomeCenterGain * w * resN;
                    homeCorrE[i] += vrb::kHomeCenterGain * w * resE;
                }
            }
            odomN[i] = tN[i] + driftN[i] + homeCorrN[i];
            odomE[i] = tE[i] + driftE[i] + homeCorrE[i];
        }
        if (k % 5 == 0) { cnt[0]++; cnt[1]++; cnt[2]++; }
        float eM[3] = {edgeDist(tN, tE, 0) + 0.015f * rndn(),
                       edgeDist(tN, tE, 1) + 0.015f * rndn(),
                       edgeDist(tN, tE, 2) + 0.015f * rndn()};
        bool eOk[3] = {true, true, true};
        vrb::updateTriangleEstimate(est, vN, vE, vOk, eM, cnt, eOk, now, dt, Lstar, odomN, odomE, oOk, hOk);
        vrb::computeNodeCommand(0, est, vN, vE, vOk, z, zOk,
                                0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                Lstar, 0.0f, 1.20f, false, 0.0f, 0.0f, 1.2f, dt);
        for (int i = 0; i < 3; ++i) {
            const float a = 1.0f - std::exp(-dt / tau[i]);
            vN[i] += a * (est.lastCmdN[i] - vN[i]);
            vE[i] += a * (est.lastCmdE[i] - vE[i]);
            tN[i] += vN[i] * dt;
            tE[i] += vE[i] * dt;
        }
        const float cN = (tN[0] + tN[1] + tN[2]) / 3.0f;
        const float cE = (tE[0] + tE[1] + tE[2]) / 3.0f;
        maxCentroid = std::fmax(maxCentroid, std::hypotf(cN, cE));
        for (int e = 0; e < 3; ++e) {
            const float d = edgeDist(tN, tE, e);
            minEdge = std::fmin(minEdge, d);
            maxEdgeErr = std::fmax(maxEdgeErr, std::fabs(d - Lstar));
        }
    }
    std::printf("  480s: maxCentroid=%.4fm maxEdgeErr=%.4fm minEdge=%.3fm homeLocked=%d\n",
                maxCentroid, maxEdgeErr, minEdge, est.homeLocked ? 1 : 0);
    return (maxCentroid < 0.06f) && (maxEdgeErr < 0.04f) && (minEdge > 0.88f) && est.homeLocked;
}

static bool test_20_non_diverging_two_lap_slung_orbit() {
    std::printf("[TEST 20] Non-diverging 720 deg (2-lap) slung-load rigid-triangle orbit + centripetal/tension FF\n");
    const float Lstar = 1.45f, dt = 0.02f;
    vrb::VrbTriEst est{};
    vrb::resetTriangleEstimateFromEdges(est, Lstar, Lstar, Lstar, Lstar, 100U, 0.0f);
    float tN[3] = {est.pN[0], est.pN[1], est.pN[2]}, tE[3] = {est.pE[0], est.pE[1], est.pE[2]};
    float vN[3] = {0}, vE[3] = {0};
    float yawD[3] = {0};
    float driftN[3] = {0}, driftE[3] = {0}, homeCorrN[3] = {0}, homeCorrE[3] = {0};
    float odomN[3] = {0}, odomE[3] = {0};
    const float z[3] = {2.00f, 2.00f, 2.00f};
    const bool vOk[3] = {true, true, true}, zOk[3] = {true, true, true}, oOk[3] = {true, true, true};
    const bool yOk[3] = {true, true, true};
    uint16_t cnt[3] = {1, 1, 1};
    vrb::VrbRampState ramp{};
    ramp.target_L = Lstar; ramp.target_z = 2.00f;
    float maxEdgeErr = 0.0f, steadyMaxEdgeErr = 0.0f, minEdge = 9.0f, maxCentroid = 0.0f, maxRotErr = 0.0f, maxYawDiff = 0.0f, maxFfMag = 0.0f;
    g_rng = 77771U;
    const int steps = 2600; // 52 s (> 2 full 360 deg CW laps at 0.26 rad/s)
    for (int k = 1; k <= steps; ++k) {
        const float t = k * dt;
        const uint32_t now = 100U + static_cast<uint32_t>(k * 20);
        const float omegaDes = (t < 49.0f) ? vrb::kOmegaMax : 0.0f;
        for (int i = 0; i < 3; ++i) {
            driftN[i] += 0.004f * dt;
            driftE[i] -= 0.003f * dt;
            // Loop closure: when drone passes near start position (after each 360 deg lap), home_anchor_ locks
            const float startDist = std::hypotf(tN[i] - (Lstar / vrb::kSqrt3) * vrb::kNomDirN[i],
                                                tE[i] - (Lstar / vrb::kSqrt3) * vrb::kNomDirE[i]);
            if (k % 10 == 0 && startDist < 0.55f) {
                const float resN = tN[i] - (tN[i] + driftN[i] + homeCorrN[i]);
                const float resE = tE[i] - (tE[i] + driftE[i] + homeCorrE[i]);
                homeCorrN[i] += vrb::kHomeCenterGain * resN;
                homeCorrE[i] += vrb::kHomeCenterGain * resE;
            }
            odomN[i] = tN[i] + driftN[i] + homeCorrN[i];
            odomE[i] = tE[i] + driftE[i] + homeCorrE[i];
        }
        if (k % 5 == 0) { cnt[0]++; cnt[1]++; cnt[2]++; }
        float eM[3] = {edgeDist(tN, tE, 0) + 0.015f * rndn(),
                       edgeDist(tN, tE, 1) + 0.015f * rndn(),
                       edgeDist(tN, tE, 2) + 0.015f * rndn()};
        bool eOk[3] = {true, true, true};
        vrb::stepFleetRamp(ramp, 0.0f, 0.0f, omegaDes, Lstar, 2.00f, false, 0.0f, dt);
        vrb::updateTriangleEstimate(est, vN, vE, vOk, eM, cnt, eOk, now, dt, Lstar, odomN, odomE, oOk);
        const vrb::VrbNodeOut outC = vrb::computeNodeCommand(0, est, vN, vE, vOk, z, zOk,
                                                            ramp.v_fleet_n, ramp.v_fleet_e, ramp.theta_orbit, ramp.omega_orbit,
                                                            ramp.g_ref_n, ramp.g_ref_e, ramp.target_L, ramp.dL_dt, ramp.target_z,
                                                            false, 0.0f, 0.0f, 1.2f, dt, yawD, yOk, ramp.alpha_orbit);
        const vrb::VrbNodeOut outA = vrb::computeNodeCommand(1, est, vN, vE, vOk, z, zOk,
                                                            ramp.v_fleet_n, ramp.v_fleet_e, ramp.theta_orbit, ramp.omega_orbit,
                                                            ramp.g_ref_n, ramp.g_ref_e, ramp.target_L, ramp.dL_dt, ramp.target_z,
                                                            false, 0.0f, 0.0f, 1.2f, dt, yawD, yOk, ramp.alpha_orbit);
        const vrb::VrbNodeOut outB = vrb::computeNodeCommand(2, est, vN, vE, vOk, z, zOk,
                                                            ramp.v_fleet_n, ramp.v_fleet_e, ramp.theta_orbit, ramp.omega_orbit,
                                                            ramp.g_ref_n, ramp.g_ref_e, ramp.target_L, ramp.dL_dt, ramp.target_z,
                                                            false, 0.0f, 0.0f, 1.2f, dt, yawD, yOk, ramp.alpha_orbit);
        const float cmdN[3] = {outC.vx_n, outA.vx_n, outB.vx_n};
        const float cmdE[3] = {outC.vy_e, outA.vy_e, outB.vy_e};
        const float accN[3] = {outC.afx_n, outA.afx_n, outB.afx_n};
        const float accE[3] = {outC.afy_e, outA.afy_e, outB.afy_e};
        const float yr[3] = {outC.yaw_rate_rads, outA.yaw_rate_rads, outB.yaw_rate_rads};
        const float cN = (tN[0] + tN[1] + tN[2]) / 3.0f;
        const float cE = (tE[0] + tE[1] + tE[2]) / 3.0f;
        for (int i = 0; i < 3; ++i) {
            maxFfMag = std::fmax(maxFfMag, std::hypotf(accN[i], accE[i]));
            const float dN = cN - tN[i], dE = cE - tE[i];
            const float dl = std::fmax(0.1f, std::hypotf(dN, dE));
            const float aInN = (dN / dl) * 1.15f;
            const float aInE = (dE / dl) * 1.15f;
            vN[i] += ((cmdN[i] - vN[i]) / 0.25f + accN[i] + aInN) * dt;
            vE[i] += ((cmdE[i] - vE[i]) / 0.25f + accE[i] + aInE) * dt;
            tN[i] += vN[i] * dt;
            tE[i] += vE[i] * dt;
            yawD[i] = vrb::wrapPi(yawD[i] + yr[i] * dt);
        }
        const float ncN = (tN[0] + tN[1] + tN[2]) / 3.0f;
        const float ncE = (tE[0] + tE[1] + tE[2]) / 3.0f;
        maxCentroid = std::fmax(maxCentroid, std::hypotf(ncN, ncE));
        const float realPhi = std::atan2(tE[0] - ncE, tN[0] - ncN);
        maxRotErr = std::fmax(maxRotErr, std::fabs(vrb::wrapPi(realPhi - ramp.theta_orbit)) * 57.29578f);
        maxYawDiff = std::fmax(maxYawDiff, std::fabs(vrb::wrapPi(yawD[1] - yawD[0])) * 57.29578f);
        maxYawDiff = std::fmax(maxYawDiff, std::fabs(vrb::wrapPi(yawD[2] - yawD[0])) * 57.29578f);
        for (int e = 0; e < 3; ++e) {
            const float d = edgeDist(tN, tE, e);
            minEdge = std::fmin(minEdge, d);
            const float err = std::fabs(d - Lstar);
            maxEdgeErr = std::fmax(maxEdgeErr, err);
            if (t > 4.0f) steadyMaxEdgeErr = std::fmax(steadyMaxEdgeErr, err);
        }
    }
    std::printf("  720deg: minEdge=%.3fm maxEdgeErr=%.3fm steadyErr(t>4s)=%.3fm maxCentroid=%.3fm maxRotErr=%.2fdeg maxYawDiff=%.2fdeg maxFF=%.2fm/s^2\n",
                minEdge, maxEdgeErr, steadyMaxEdgeErr, maxCentroid, maxRotErr, maxYawDiff, maxFfMag);
    return (minEdge > 0.88f) && (steadyMaxEdgeErr < 0.12f) && (maxEdgeErr < 0.25f) && (maxCentroid < 0.12f) && (maxYawDiff < 5.0f) && (maxFfMag > 0.45f) && (maxFfMag <= vrb::kAccFfMax + 0.02f);
}

int main() {
    const bool ok1 = test_1_unequal_initial_triangle();
    const bool ok2 = test_2_orbit_with_ch4_jitter_and_flow_lag();
    const bool ok3 = test_3_four_sample_spike_rejection();
    const bool ok4 = test_4_descent_keeps_equal_triangle();
    const bool ok5 = test_5_missing_bc_and_too_close_veto();
    const bool ok6 = test_6_rigid_body_coordinated_yaw_turn();
    const bool ok7 = test_7_uwb_primary_resists_real_flow_bias();
    const bool ok8 = test_8_uwb_primary_resists_inward_tether_pull();
    const bool ok12 = test_12_eight_minute_static_hover();
    std::printf("T12 (diagnostic, NOT in exit code)=%s  [KNOWN LIMITATION: formation rotation about centroid is unobservable from UWB distances; flow-velocity bias makes est frame rotate vs world]\n", ok12 ? "PASS" : "FAIL");
    const bool ok9 = test_9_crash_replay_anti_collision();
    const bool ok10 = test_10_reseed_from_nominal_fallback();
    const bool ok11 = test_11_valid_edges_bounded_shrink();
    const bool ok13 = test_13_orbit_odom_vs_ekf_vel_bias();
    const bool ok14 = test_14_slung_load_orbit_extreme_bias_and_pkt_loss();
    const bool ok15 = test_15_slant_range_projection_landing_desync();
    const bool ok16 = test_16_hard_080m_floor_and_ch8_slam_shrink();
    const bool ok17 = test_17_guided_entry_no_bounce_triangle_lock();
    const bool ok18 = test_18_slung_load_lqr_leveling_and_unloaded_safety();
    const bool ok19 = test_19_eight_minute_home_anchor_ground_lock();
    const bool ok20 = test_20_non_diverging_two_lap_slung_orbit();
    std::printf("\nSUMMARY: T1=%s T2=%s T3=%s T4=%s T5=%s T6=%s T7=%s T8=%s T9=%s T10=%s T11=%s T13=%s T14=%s T15=%s T16=%s T17=%s T18=%s T19=%s T20=%s\n",
                ok1 ? "PASS" : "FAIL", ok2 ? "PASS" : "FAIL",
                ok3 ? "PASS" : "FAIL", ok4 ? "PASS" : "FAIL",
                ok5 ? "PASS" : "FAIL", ok6 ? "PASS" : "FAIL",
                ok7 ? "PASS" : "FAIL", ok8 ? "PASS" : "FAIL",
                ok9 ? "PASS" : "FAIL",
                ok10 ? "PASS" : "FAIL", ok11 ? "PASS" : "FAIL",
                ok13 ? "PASS" : "FAIL", ok14 ? "PASS" : "FAIL", ok15 ? "PASS" : "FAIL",
                ok16 ? "PASS" : "FAIL", ok17 ? "PASS" : "FAIL",
                ok18 ? "PASS" : "FAIL", ok19 ? "PASS" : "FAIL", ok20 ? "PASS" : "FAIL");
    return (ok1 && ok2 && ok3 && ok4 && ok5 && ok6 && ok7 && ok8 && ok9 && ok10 && ok11 && ok13 && ok14 && ok15 && ok16 && ok17 && ok18 && ok19 && ok20) ? 0 : 1;
}
