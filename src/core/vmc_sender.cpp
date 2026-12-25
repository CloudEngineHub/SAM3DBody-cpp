// vmc_sender.cpp — see vmc_sender.h.
#include "vmc_sender.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#if !defined(_WIN32)
  #include <netdb.h>
  #include <sys/socket.h>
  #include <unistd.h>
#endif

namespace {

struct BoneName { const char* bvh; const char* unity; };
const BoneName BODY_BONES[] = {
    {"Hips","Hips"}, {"Spine","Spine"}, {"Spine1","Chest"}, {"Spine2","UpperChest"}, {"Neck","Neck"}, {"Head","Head"},
};
const BoneName SIDE_BONES[] = {     // prefixed with Left / Right on both sides
    {"Shoulder","Shoulder"}, {"Arm","UpperArm"}, {"ForeArm","LowerArm"}, {"Hand","Hand"},
    {"UpLeg","UpperLeg"}, {"Leg","LowerLeg"}, {"Foot","Foot"}, {"ToeBase","Toes"},
    {"HandThumb1","ThumbProximal"},   {"HandThumb2","ThumbIntermediate"},   {"HandThumb3","ThumbDistal"},
    {"HandIndex1","IndexProximal"},   {"HandIndex2","IndexIntermediate"},   {"HandIndex3","IndexDistal"},
    {"HandMiddle1","MiddleProximal"}, {"HandMiddle2","MiddleIntermediate"}, {"HandMiddle3","MiddleDistal"},
    {"HandRing1","RingProximal"},     {"HandRing2","RingIntermediate"},     {"HandRing3","RingDistal"},
    {"HandPinky1","LittleProximal"},  {"HandPinky2","LittleIntermediate"},  {"HandPinky3","LittleDistal"},
};

std::string unity_name(const char* bvh)
{
    static const char PREFIX[] = "mixamorig:";
    if (!std::strncmp(bvh, PREFIX, sizeof(PREFIX) - 1)) bvh += sizeof(PREFIX) - 1;
    for (const BoneName& b : BODY_BONES) if (!std::strcmp(bvh, b.bvh)) return b.unity;
    for (const char* side : {"Left", "Right"})
    {
        const size_t n = std::strlen(side);
        if (std::strncmp(bvh, side, n)) continue;
        for (const BoneName& b : SIDE_BONES) if (!std::strcmp(bvh + n, b.bvh)) return std::string(side) + b.unity;
    }
    return "";
}

// ── OSC 1.0 encoding: big-endian, everything padded to 4 bytes ──────────────
void put_u32(std::string& s, uint32_t v)
{
    const char b[4] = {(char)(v >> 24), (char)(v >> 16), (char)(v >> 8), (char)v};
    s.append(b, 4);
}
void put_float(std::string& s, float f) { uint32_t v; std::memcpy(&v, &f, 4); put_u32(s, v); }
void put_string(std::string& s, const std::string& t) { s += t; s.append(4 - t.size() % 4, '\0'); }

std::string transform_message(const char* address, const std::string& name, const float p[3], const float q[4])
{
    std::string m;
    put_string(m, address); put_string(m, ",sfffffff"); put_string(m, name);
    for (int i = 0; i < 3; ++i) put_float(m, p[i]);
    for (int i = 0; i < 4; ++i) put_float(m, q[i]);
    return m;
}

} // namespace

#if defined(_WIN32)

bool VmcSender::open(const std::string&, const std::string&, const BVHWriterOptions&, const std::string&)
{
    fprintf(stderr, "[vmc] --vmc is not implemented on Windows\n");
    return false;
}
void VmcSender::flush(std::vector<std::string>&) {}
void VmcSender::close() {}

#else

bool VmcSender::open(const std::string& target, const std::string& lbs_path, const BVHWriterOptions& opt,
                     const std::string& template_path)
{
    std::string host = target;
    int port = DEFAULT_PORT;
    const size_t colon = target.rfind(':');
    if (colon != std::string::npos)
    {
        host = target.substr(0, colon);
        port = std::atoi(target.c_str() + colon + 1);
    }
    if (host.empty() || port < 1 || port > 65535)
    {
        fprintf(stderr, "[vmc] --vmc expects HOST or HOST:PORT, got '%s'\n", target.c_str());
        return false;
    }
    addrinfo hints{}, *info = nullptr;
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    if (int err = getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &info))
    {
        fprintf(stderr, "[vmc] cannot resolve '%s': %s\n", host.c_str(), gai_strerror(err));
        return false;
    }
    fd_ = socket(info->ai_family, info->ai_socktype, info->ai_protocol);
    const bool ok = fd_ >= 0 && connect(fd_, info->ai_addr, info->ai_addrlen) == 0;
    freeaddrinfo(info);
    if (!ok || !writer_.open(template_path, "", 1.0f / 30.0f, lbs_path, opt))
    {
        fprintf(stderr, "[vmc] could not start streaming to %s:%d\n", host.c_str(), port);
        if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
        return false;
    }
    start_ = last_ = std::chrono::steady_clock::now();
    placed_ = false;
    fprintf(stderr, "[vmc] streaming the top person to %s:%d (UDP)\n", host.c_str(), port);
    return true;
}

// Bundles stay below an Ethernet MTU so no datagram is fragmented.
void VmcSender::flush(std::vector<std::string>& messages)
{
    static const std::string HEAD("#bundle\0\0\0\0\0\0\0\0\1", 16);     // timetag "immediately"
    std::string packet = HEAD;
    auto emit = [&] {
        // UDP to a receiver that is not up yet reports ECONNREFUSED; keep going until it appears.
        if (::send(fd_, packet.data(), packet.size(), MSG_DONTWAIT) < 0 &&
            errno != ECONNREFUSED && errno != EAGAIN && !warned_)
        {
            fprintf(stderr, "[vmc] send failed: %s\n", std::strerror(errno));
            warned_ = true;
        }
        packet = HEAD;
    };
    for (const std::string& m : messages)
    {
        if (packet.size() + 4 + m.size() > 1400) emit();
        put_u32(packet, (uint32_t)m.size());
        packet += m;
    }
    emit();
}

void VmcSender::close()
{
    if (fd_ < 0) return;
    send(nullptr);
    ::close(fd_);
    fd_ = -1;
}

#endif

void VmcSender::set_foot_lock(float frame_time)
{
    if (!is_open()) return;
    writer_.set_frame_time(frame_time);
    if (writer_.set_stream_foot_lock(frame_time <= 0)) fprintf(stderr, "[vmc] live foot lock on\n");
}

void VmcSender::send(const fsb::MHRResult* person)
{
    if (!is_open()) return;
    const auto now = std::chrono::steady_clock::now();
    const float dt = std::chrono::duration<float>(now - last_).count();
    last_ = now;

    std::vector<std::string> messages;
    const bool tracked = person && writer_.stream_frame_bones(*person, bones_);
    if (tracked)
    {
        float low = 1e30f;
        for (const auto& b : bones_)
            if (std::strstr(b.name, "Foot") || std::strstr(b.name, "Toe")) low = std::min(low, b.world[1]);
        if (!placed_)
        {
            origin_[0] = bones_[0].world[0]; origin_[1] = bones_[0].world[2];
            floor_ = low; placed_ = true;
        }
        const float tau = low < floor_ ? 0.05f : 2.0f;      // a jump is shorter than 2 s
        floor_ += (low - floor_) * (1.0f - std::exp(-dt / tau));

        const float zero[3] = {0, 0, 0}, identity[4] = {0, 0, 0, 1};
        messages.push_back(transform_message("/VMC/Ext/Root/Pos", "root", zero, identity));
        for (const auto& b : bones_)
        {
            const std::string name = unity_name(b.name);
            if (name.empty()) continue;
            float p[3] = {b.offset[0], b.offset[1], b.offset[2]};
            if (b.parent < 0) { p[0] = b.world[0] - origin_[0]; p[1] = b.world[1] - floor_; p[2] = b.world[2] - origin_[1]; }
            // cm → m, and BVH's right-handed +X-is-left to Unity's left-handed axes: mirror X.
            const float pu[3] = {-0.01f * p[0], 0.01f * p[1], 0.01f * p[2]};
            const float qu[4] = {b.q[0], -b.q[1], -b.q[2], b.q[3]};
            messages.push_back(transform_message("/VMC/Ext/Bone/Pos", name, pu, qu));
        }
    }
    std::string time, ok;
    put_string(time, "/VMC/Ext/T"); put_string(time, ",f");
    put_float(time, std::chrono::duration<float>(now - start_).count());
    put_string(ok, "/VMC/Ext/OK"); put_string(ok, ",i"); put_u32(ok, tracked ? 1 : 0);
    messages.push_back(time);
    messages.push_back(ok);
    flush(messages);
}
