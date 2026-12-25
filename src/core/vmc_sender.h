#pragma once
// vmc_sender.h — live VMC protocol output (--vmc HOST[:PORT]).
//
// Streams one person as Unity-humanoid bone rotations in OSC bundles over UDP,
// the protocol read by Warudo, VSeeFace, VMagicMirror, EVMC4U (Unity), VMC4UE
// (Unreal) and Blender VMC add-ons.  See https://protocol.vmc.info/english.
//
// VMC wants rotations relative to a normalized T-pose, which is what the BVH
// retarget onto the T-posed bvh/mixamo.bvh already yields, so the pose comes from
// a private BVHWriter on that template.  Linux/POSIX only (open() fails elsewhere).

#include <chrono>
#include <string>
#include <vector>

#include "bvh_writer.h"

class VmcSender
{
public:
    static constexpr int DEFAULT_PORT = 39539;

    VmcSender() = default;
    ~VmcSender() { close(); }
    VmcSender(const VmcSender&)            = delete;
    VmcSender& operator=(const VmcSender&) = delete;

    // `target` = "HOST" or "HOST:PORT" (IPv4 or a host name).
    bool open(const std::string& target, const std::string& lbs_path, const BVHWriterOptions& opt,
              const std::string& template_path = "./bvh/mixamo.bvh");
    bool is_open() const { return fd_ >= 0; }

    // Pin planted feet (BVHWriter::set_stream_foot_lock).  Call after open().
    // frame_time = seconds between frames of a video file, 0 for a camera.
    void set_foot_lock(float frame_time);

    // Call once per frame; nullptr = nobody tracked (receivers are told so).
    void send(const fsb::MHRResult* person);
    void close();

private:
    void flush(std::vector<std::string>& messages);

    BVHWriter   writer_;
    int         fd_ = -1;
    bool        warned_ = false;
    std::chrono::steady_clock::time_point start_, last_;
    // The body arrives in camera space.  Walk relative to where the person was first
    // seen, with a floor that follows the lowest foot (quickly down, slowly up).
    bool        placed_ = false;
    float       origin_[2] = {0, 0};
    float       floor_ = 0;
    std::vector<BVHWriter::StreamBone> bones_;
};
