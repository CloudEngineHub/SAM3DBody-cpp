#pragma once
// foot_lock.h — foot-skate removal on BVH motion rows: foot_lock() for a whole
// clip, FootLockLive for one frame at a time with no added latency.
//
// Used by BVHWriter (--foot-contact) at close() and by the standalone
// bvh_footlock tool.  Needs no models and no GPU: only the hierarchy, the final
// OFFSETs and the motion rows, so what it sees is exactly what gets exported.

#include <memory>

struct BVH_MotionCapture;

struct FootLockOptions
{
    // A foot becomes planted below enter_speed and stays planted until it exceeds
    // hold_speed (cm/s, measured after the root drift has been removed).
    float enter_speed   = 20.0f;
    float hold_speed    = 45.0f;
    float height_band   = 8.0f;    // cm above the lowest foot position of the last/next 0.5 s
    float min_contact_s = 0.10f;   // shortest contact kept
    float blend_s       = 0.13f;   // time to ease in/out of a lock, spent while the foot is free
    float split_cm      = 6.0f;    // re-anchor a contact that really travels further than this
    float drift_tau_s   = 4.0f;    // root correction decays back to the observed path this slowly
    bool  level         = true;    // bring every contact to one floor height (off: keep stairs/slopes)
};

struct FootLockReport
{
    bool  ok              = false;
    int   contact_frames  = 0;     // summed over both feet
    float floor_y         = 0.f;   // cm, last processed segment
    float skate_before    = 0.f;   // mean planted-foot speed, cm/s
    float skate_after     = 0.f;
    float max_root_shift  = 0.f;   // cm
    int   overreach       = 0;     // contact frames whose lock the leg could not quite reach
    const char* why       = "";    // reason when !ok
};

// Edits `motion` (frames × mc->numberOfValuesPerFrame, BVH units = cm/deg) in place.
// Y is up.  A root jump of more than 50 cm between frames (scene cut, identity
// swap) splits the clip; the parts are solved independently.
FootLockReport foot_lock(BVH_MotionCapture* mc, float* motion, int frames,
                         float frame_time, const FootLockOptions& opt = FootLockOptions());

struct LiveFootLockOptions
{
    // Looser than the offline ones: a planted foot is judged with the root drift still in it.
    float enter_speed   = 45.0f;   // cm/s
    float hold_speed    = 60.0f;
    float height_band   = 6.0f;    // cm above the recent lowest foot
    float enter_s       = 0.06f;   // time a foot must qualify before it is planted
    float max_pull      = 10.0f;   // cm; a foot this far from its anchor is let go
    float speed_tau_s   = 0.05f;
    float root_tau_s    = 0.06f;   // how fast the root follows the planted feet
    float drift_tau_s   = 4.0f;    // ... and returns to the observed path in the air
    float release_tau_s = 0.07f;   // easing of a foot after it lifts off
};

// Causal version for live streams.  Edits each row in place; the first row, and any
// row after a pause or a root jump, passes through unchanged.
class FootLockLive
{
public:
    FootLockLive();
    ~FootLockLive();
    // nullptr on success, otherwise why this template cannot be used.  mc must outlive this.
    const char* init(BVH_MotionCapture* mc, const LiveFootLockOptions& opt = LiveFootLockOptions());
    bool active() const { return state_ != nullptr; }
    int  step(float* row, float dt);    // dt = seconds since the previous row; returns bit 0/1 = left/right planted
    void reset();

private:
    struct State;
    std::unique_ptr<State> state_;
};
