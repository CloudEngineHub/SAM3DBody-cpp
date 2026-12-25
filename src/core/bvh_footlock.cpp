// bvh_footlock — remove foot skate from an existing BVH file (foot_lock.h).
// The same pass as --foot-contact, without re-running inference.

#include "foot_lock.h"

extern "C" {
#include "bvh_loader.h"
#include "export/bvh_to_bvh.h"
}

#include <cstdio>
#include <cstdlib>
#include <cstring>

int main(int argc, char** argv)
{
    const char *in = nullptr, *out = nullptr;
    float fps = 0;
    FootLockOptions opt;
    LiveFootLockOptions live_opt;
    bool live = false;
    for (int i = 1; i < argc; ++i)
    {
        auto val = [&](const char* flag, float& v) {
            if (std::strcmp(argv[i], flag) || i + 1 >= argc) return false;
            v = (float)std::atof(argv[++i]); return true;
        };
        if (val("--fps", fps)) continue;
        if (val("--enter-speed", opt.enter_speed))  { live_opt.enter_speed = opt.enter_speed; continue; }
        if (val("--hold-speed",  opt.hold_speed))   { live_opt.hold_speed  = opt.hold_speed;  continue; }
        if (val("--height-band", opt.height_band))  { live_opt.height_band = opt.height_band; continue; }
        if (val("--drift-tau",   opt.drift_tau_s))  { live_opt.drift_tau_s = opt.drift_tau_s; continue; }
        if (val("--max-pull", live_opt.max_pull) || val("--enter-time", live_opt.enter_s) ||
            val("--root-tau", live_opt.root_tau_s)) { live = true; continue; }
        if (!std::strcmp(argv[i], "--no-level")) { opt.level = false; continue; }
        if (!std::strcmp(argv[i], "--live")) { live = true; continue; }
        if (argv[i][0] == '-') { in = nullptr; break; }
        if (!in) in = argv[i]; else if (!out) out = argv[i]; else { in = nullptr; break; }
    }
    if (!in || !out)
    {
        printf("Usage: %s IN.bvh OUT.bvh [options]\n"
               "  --no-level         Keep contact heights (stairs, slopes) instead of one flat floor\n"
               "  --live             Use the causal solver of the live streams (for comparison); also\n"
               "                     --max-pull CM, --enter-time S, --root-tau S\n"
               "  --fps N            Override the file's Frame Time (output keeps the file's own)\n"
               "  --enter-speed V    A foot is planted below V cm/s (default %.0f)\n"
               "  --hold-speed V     ... and until it exceeds V cm/s (default %.0f)\n"
               "  --height-band CM   ... while at most CM above the lowest recent foot (default %.0f)\n"
               "  --drift-tau S      Root correction returns to the observed path over S s (default %.0f)\n",
               argv[0], FootLockOptions().enter_speed, FootLockOptions().hold_speed,
               FootLockOptions().height_band, FootLockOptions().drift_tau_s);
        return 2;
    }
    BVH_MotionCapture mc;
    std::memset(&mc, 0, sizeof(mc));
    if (!bvh_loadBVH(in, &mc, 1.0f)) { fprintf(stderr, "could not load %s\n", in); return 1; }
    if (live)
    {
        FootLockLive lock;
        const char* why = lock.init(&mc, live_opt);
        if (why) { fprintf(stderr, "nothing changed, no output written: %s\n", why); bvh_free(&mc); return 1; }
        int planted = 0;
        for (unsigned int f = 0; f < mc.numberOfFrames; ++f)
        {
            const int feet = lock.step(mc.motionValues + (size_t)f * mc.numberOfValuesPerFrame, fps > 0 ? 1.0f / fps : mc.frameTime);
            planted += (feet & 1) + (feet >> 1);
        }
        const int ok = dumpBVHToBVH(out, &mc, 1, 1);
        printf("%s: %u frames, %d planted foot-frames (live solver)\n", out, mc.numberOfFrames, planted);
        bvh_free(&mc);
        return ok ? 0 : 1;
    }
    const FootLockReport r = foot_lock(&mc, mc.motionValues, (int)mc.numberOfFrames,
                                       fps > 0 ? 1.0f / fps : mc.frameTime, opt);
    if (!r.ok) { fprintf(stderr, "nothing changed, no output written: %s\n", r.why); bvh_free(&mc); return 1; }
    const int ok = dumpBVHToBVH(out, &mc, 1, 1);
    printf("%s: %u frames, %d planted foot-frames, foot speed while planted %.1f -> %.1f cm/s, "
           "max root shift %.1f cm, %d out of reach\n", out, mc.numberOfFrames, r.contact_frames,
           r.skate_before, r.skate_after, r.max_root_shift, r.overreach);
    bvh_free(&mc);
    return ok ? 0 : 1;
}
