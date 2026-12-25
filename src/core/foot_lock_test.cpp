// foot_lock_test.cpp — checks foot_lock.h without models or a GPU.
//   * real mocap + synthetic root drift: feet end up still, the root path is recovered
//   * every bundled template: the leg joints are recognised, a still pose stays put
//   * a scene cut (root jump) is not smoothed over
// Usage: foot_lock_test REPO_ROOT.  Exits 0 on success, 1 on failure.

#include "foot_lock.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

// After the standard headers: mathLibrary.h defines a vector() macro.
extern "C" {
#include "bvh_loader.h"
#include "calculate/bvh_transform.h"
}

static int g_fail = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++g_fail; printf("FAIL %s:%d: ", __FILE__, __LINE__); \
                              printf(__VA_ARGS__); printf("\n"); } } while (0)

// RMS horizontal distance between two root paths, ignoring a constant offset.
static double root_rms(const float* a, const std::vector<float>& b, int n, int stride)
{
    double sum = 0;
    for (int c : {0, 2})
    {
        double mean = 0;
        for (int f = 0; f < n; ++f) mean += (a[(size_t)f*stride+c] - b[(size_t)f*stride+c]) / n;
        for (int f = 0; f < n; ++f) { double d = a[(size_t)f*stride+c] - b[(size_t)f*stride+c] - mean; sum += d*d; }
    }
    return std::sqrt(sum / n);
}

int main(int argc, char** argv)
{
    const std::string root = argc > 1 ? argv[1] : ".";
    BVH_MotionCapture mc;

    std::memset(&mc, 0, sizeof(mc));
    const std::string clip = root + "/scripts/gmr_configs/reference_lafan1_dance1_subject2.bvh";
    CHECK(bvh_loadBVH(clip.c_str(), &mc, 1.0f), "cannot load %s", clip.c_str());
    if (g_fail) return 1;
    const int n = 600, stride = (int)mc.numberOfValuesPerFrame;
    const float* src = mc.motionValues + (size_t)1200 * stride;
    const std::vector<float> truth(src, src + (size_t)n * stride);
    std::vector<float> m = truth;
    for (int f = 0; f < n; ++f)     // root channels are X Y Z first in this file
    {
        m[(size_t)f*stride+0] += 5.f  * std::sin(f * 0.045f);
        m[(size_t)f*stride+1] += 3.f  * std::sin(f * 0.060f);
        m[(size_t)f*stride+2] += 15.f * std::sin(f * 0.035f);
    }
    const double drift = root_rms(m.data(), truth, n, stride);
    FootLockReport r = foot_lock(&mc, m.data(), n, mc.frameTime);
    const double left = root_rms(m.data(), truth, n, stride);
    CHECK(r.ok, "%s", r.why);
    CHECK(r.contact_frames > 400, "contacts %d", r.contact_frames);
    CHECK(r.skate_before > 5.f && r.skate_after < 0.5f, "skate %.2f -> %.2f cm/s", r.skate_before, r.skate_after);
    CHECK(left < 0.4 * drift, "root error %.1f -> %.1f cm", drift, left);

    // The live solver on the same drift: no future frames, so it is allowed to be worse.
    for (int k : {1, 6})        // 30 and 5 fps
    {
        m = truth;
        for (int f = 0; f < n; ++f) m[(size_t)f*stride+2] += 15.f * std::sin(f * 0.035f);
        FootLockLive live;
        // A streaming writer's clip has no motion of its own; the solver must not need any.
        const unsigned int frames = mc.numberOfFrames, values = mc.motionValuesSize;
        mc.numberOfFrames = 0; mc.motionValuesSize = 0;
        const char* why = live.init(&mc);
        mc.numberOfFrames = frames; mc.motionValuesSize = values;
        CHECK(!why, "live: %s", why);
        BVH_Transform xf; std::memset(&xf, 0, sizeof(xf));
        bvh_allocateTransform(&mc, &xf);
        BVHJointID toe[2] = {0, 0};
        bvh_getJointIDFromJointName(&mc, "LeftToe", &toe[0]);
        bvh_getJointIDFromJointName(&mc, "RightToe", &toe[1]);
        float prev[2][2] = {}; int was = 0, planted = 0; double moved = 0; int pairs = 0;
        for (int f = 0; f < n; f += k)
        {
            float* row = m.data() + (size_t)f*stride;
            mc.numberOfFrames = 0; mc.motionValuesSize = 0;
            const int on = live.step(row, k * mc.frameTime);
            mc.numberOfFrames = frames; mc.motionValuesSize = values;
            bvh_loadTransformForMotionBuffer(&mc, row, &xf, 0);
            for (int s = 0; s < 2; ++s)
            {
                const float x = xf.joint[toe[s]].pos3D[0], z = xf.joint[toe[s]].pos3D[2];
                if (on & was & (1 << s)) { moved += std::hypot(x - prev[s][0], z - prev[s][1]); ++pairs; }
                planted += (on >> s) & 1;
                prev[s][0] = x; prev[s][1] = z;
            }
            was = on;
        }
        bvh_freeTransform(&xf);
        const double skate = pairs ? moved / pairs / (k * mc.frameTime) : 1e9;
        CHECK(planted > 400 / k, "live /%d: contacts %d", k, planted);
        CHECK(skate < 1.0, "live /%d: planted feet move at %.2f cm/s", k, skate);
    }

    // Two shots 5 m apart: each is solved alone, so the cut keeps its size.
    m = truth;
    for (int f = n/2; f < n; ++f) m[(size_t)f*stride] += 500.f;
    r = foot_lock(&mc, m.data(), n, mc.frameTime);
    const float jump = m[(size_t)(n/2)*stride] - m[(size_t)(n/2-1)*stride];
    CHECK(r.ok && std::fabs(jump - 500.f) < 20.f, "cut became %.1f cm", jump);
    bvh_free(&mc);

    for (const char* name : {"body_mhr", "mocapnet", "mixamo", "lafan", "lafan_mhr"})
    {
        std::memset(&mc, 0, sizeof(mc));
        const std::string path = root + "/bvh/" + name + ".bvh";
        CHECK(bvh_loadBVH(path.c_str(), &mc, 1.0f), "cannot load %s", path.c_str());
        if (!mc.jointHierarchy) continue;
        std::vector<float> still((size_t)60 * mc.numberOfValuesPerFrame, 0.f);
        r = foot_lock(&mc, still.data(), 60, 1.f/30);
        float biggest = 0;
        for (float v : still) biggest = std::max(biggest, std::fabs(v));
        CHECK(r.ok, "%s: %s", name, r.why);
        CHECK(r.contact_frames == 120, "%s: contacts %d", name, r.contact_frames);
        CHECK(biggest < 6.f, "%s: a still pose moved by %.2f", name, biggest);
        bvh_free(&mc);
    }
    printf(g_fail ? "%d check(s) failed\n" : "foot_lock_test: all checks passed\n", g_fail);
    return g_fail ? 1 : 0;
}
