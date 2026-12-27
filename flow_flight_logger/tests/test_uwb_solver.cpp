#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

#include "../src/uwb_position_solver.h"

namespace {

uwb_pos::AnchorGeometry makeTestGeo() {
    uwb_pos::AnchorGeometry g{};
    g.locked = true;
    g.session_id = 1;
    g.anchor_count = 4;
    g.valid_mask = 0x0F;
    // A(0,0), B(300,0), C(300,300), D(0,300) with user's measured pillar heights
    g.x_cm[0] = 0.0f;   g.y_cm[0] = 0.0f;   g.z_cm[0] = 51.52f;
    g.x_cm[1] = 300.0f; g.y_cm[1] = 0.0f;   g.z_cm[1] = 51.20f;
    g.x_cm[2] = 300.0f; g.y_cm[2] = 300.0f; g.z_cm[2] = 75.20f;
    g.x_cm[3] = 0.0f;   g.y_cm[3] = 300.0f; g.z_cm[3] = 49.20f;
    return g;
}

float slant(const uwb_pos::AnchorGeometry& g, int i, float x, float y, float z) {
    const float dx = x - g.x_cm[i];
    const float dy = y - g.y_cm[i];
    const float dz = z - g.z_cm[i];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

bool near(float a, float b, float eps) {
    return std::isfinite(a) && std::fabs(a - b) <= eps;
}

} // namespace

int main() {
    const auto g = makeTestGeo();
    int failed = 0;

    // 1. 4-anchor noisy 2D recovery (+/- 2 cm noise)
    {
        const float tx = 140.0f, ty = 175.0f, tz = 95.0f;
        const float noise[4] = { +1.8f, -1.6f, +1.5f, -1.7f };
        float r[4]{};
        for (int i = 0; i < 4; ++i) r[i] = slant(g, i, tx, ty, tz) + noise[i];
        const auto s = uwb_pos::solve2D(g, r, 0x0F, tz, false, 0.0f, 0.0f);
        const float err = std::hypotf(s.x_cm - tx, s.y_cm - ty);
        if (!s.valid || s.used_count != 4 || err >= 3.0f) {
            std::printf("[FAIL] Test 1 noisy 4-anchor: valid=%d err=%.2f rms=%.2f\n",
                        s.valid, err, s.rms_cm);
            ++failed;
        } else {
            std::printf("[PASS] Test 1 noisy 4-anchor: err=%.2f cm, rms=%.2f cm, hdop=%.2f\n",
                        err, s.rms_cm, s.hdop);
        }
    }

    // 2. 3-anchor triangle fallback (D absent)
    {
        auto g3 = g;
        g3.anchor_count = 3;
        g3.valid_mask = 0x07;
        const float tx = 185.0f, ty = 110.0f, tz = 120.0f;
        float r[4]{};
        for (int i = 0; i < 3; ++i) r[i] = slant(g3, i, tx, ty, tz);
        r[3] = NAN;
        const auto s = uwb_pos::solve2D(g3, r, 0x07, tz, false, 0.0f, 0.0f);
        const float err = std::hypotf(s.x_cm - tx, s.y_cm - ty);
        if (!s.valid || s.used_count != 3 || err >= 0.2f) {
            std::printf("[FAIL] Test 2 triangle fallback: valid=%d err=%.3f rms=%.3f\n",
                        s.valid, err, s.rms_cm);
            ++failed;
        } else {
            std::printf("[PASS] Test 2 triangle fallback: err=%.3f cm, hdop=%.2f\n",
                        err, s.hdop);
        }
    }

    // 3. 4-anchor LOO outlier rejection (+45 cm NLOS bias on C)
    {
        const float tx = 120.0f, ty = 210.0f, tz = 80.0f;
        float r[4]{};
        for (int i = 0; i < 4; ++i) r[i] = slant(g, i, tx, ty, tz);
        r[2] += 45.0f; // C corrupted
        bool dropped = false;
        int8_t droppedIdx = -1;
        const auto s = uwb_pos::solveWithOutlierRejection(
            g, r, 0x0F, tz, false, 0.0f, 0.0f, dropped, droppedIdx);
        const float err = std::hypotf(s.x_cm - tx, s.y_cm - ty);
        if (!s.valid || !dropped || droppedIdx != 2 || err >= 1.0f) {
            std::printf("[FAIL] Test 3 LOO outlier: valid=%d drop=%d idx=%d err=%.2f rms=%.2f\n",
                        s.valid, dropped, droppedIdx, err, s.rms_cm);
            ++failed;
        } else {
            std::printf("[PASS] Test 3 LOO outlier: dropped=%d (C), err=%.3f cm, rms=%.3f cm\n",
                        droppedIdx, err, s.rms_cm);
        }
    }

    // 4. Single-frame +120 cm jump rejected, then 3 consecutive consistent fixes re-lock
    {
        uwb_pos::PositionTracker tr;
        float r[4]{};
        const float tz = 100.0f;
        for (int i = 0; i < 4; ++i) r[i] = slant(g, i, 100.0f, 100.0f, tz);
        auto f0 = tr.update(g, r, 0x0F, tz, 1000);

        float rSpike[4]{};
        for (int i = 0; i < 4; ++i) rSpike[i] = slant(g, i, 220.0f, 100.0f, tz);
        auto f1 = tr.update(g, rSpike, 0x0F, tz, 1100);
        const float moveAfterSpike = std::hypotf(f1.filt_x_cm - 100.0f, f1.filt_y_cm - 100.0f);

        auto f2 = tr.update(g, rSpike, 0x0F, tz, 1200);
        auto f3 = tr.update(g, rSpike, 0x0F, tz, 1300);
        const float errRelock = std::hypotf(f3.filt_x_cm - 220.0f, f3.filt_y_cm - 100.0f);

        if (!f0.valid || f1.valid || f1.jump_rejects != 1 || moveAfterSpike >= 1.0f ||
            f2.valid || !f3.valid || errRelock >= 0.5f) {
            std::printf("[FAIL] Test 4 jump filter: f1_rej=%u move=%.2f f2_v=%d f3_v=%d relock_err=%.2f\n",
                        f1.jump_rejects, moveAfterSpike, f2.valid, f3.valid, errRelock);
            ++failed;
        } else {
            std::printf("[PASS] Test 4 jump filter: spike rejected (rejects=1, move=%.2f), relocked err=%.3f cm\n",
                        moveAfterSpike, errRelock);
        }
    }

    // 5. localToNed sign checks at 0, 90, 180, 270 deg
    {
        float n = 0, e = 0, d = 0;
        bool ok = true;
        // Local: +100 cm on X (A->B), +200 cm on Y (Left of A->B), +50 cm Up
        uwb_pos::localToNed(100.0f, 200.0f, 50.0f, 0.0f, n, e, d);
        ok &= near(n, 1.0f, 1e-4f) && near(e, -2.0f, 1e-4f) && near(d, -0.5f, 1e-4f);

        uwb_pos::localToNed(100.0f, 200.0f, 50.0f, 90.0f, n, e, d);
        ok &= near(n, 2.0f, 1e-4f) && near(e, 1.0f, 1e-4f) && near(d, -0.5f, 1e-4f);

        uwb_pos::localToNed(100.0f, 200.0f, 50.0f, 180.0f, n, e, d);
        ok &= near(n, -1.0f, 1e-4f) && near(e, 2.0f, 1e-4f) && near(d, -0.5f, 1e-4f);

        uwb_pos::localToNed(100.0f, 200.0f, 50.0f, 270.0f, n, e, d);
        ok &= near(n, -2.0f, 1e-4f) && near(e, -1.0f, 1e-4f) && near(d, -0.5f, 1e-4f);

        if (!ok) {
            std::printf("[FAIL] Test 5 localToNed failed\n");
            ++failed;
        } else {
            std::printf("[PASS] Test 5 localToNed verified at 0/90/180/270 deg\n");
        }
    }

    return failed == 0 ? 0 : 1;
}
