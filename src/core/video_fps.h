#pragma once
// video_fps.h — the real frame rate of a video file.
//
// Matroska/WebM need not store a frame rate, and OpenCV/FFmpeg then report the
// container's 1 ms clock as "1000 fps" (and duration x 1000 as the frame count).
// Everything timed per second goes wrong with it: the smoothing cutoff, the BVH
// Frame Time, --start.  When the reported rate is implausible, measure it from the
// frame timestamps instead.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include <opencv2/videoio.hpp>

namespace fsb {

constexpr double MAX_PLAUSIBLE_FPS = 120.0;     // above this, check the timestamps

// `reported` is CAP_PROP_FPS of the file at `path`.
inline double video_file_fps(const std::string& path, double reported)
{
    if (reported >= 1.0 && reported <= MAX_PLAUSIBLE_FPS) return reported;
    if (path.find("://") != std::string::npos) return 30.0;     // a live stream: nothing to rewind
    // Decoding advances the capture, so use a second one.
    cv::VideoCapture probe(path);
    double first = -1, last = -1;
    int intervals = 0;
    for (int i = 0; i < 120 && probe.grab(); ++i)
    {
        const double t = probe.get(cv::CAP_PROP_POS_MSEC);
        if (first < 0) first = last = t;
        else if (t > last) { last = t; ++intervals; }      // the final frame can report 0
    }
    double fps = intervals > 0 ? 1000.0 * intervals / (last - first) : 0.0;
    if (fps < 1.0 || fps > 1000.0) fps = 30.0;
    if (std::fabs(fps - reported) > 0.01 * fps)
        fprintf(stderr, "[video] %s reports %.4g fps; its timestamps say %.4g — using that\n",
                path.c_str(), reported, fps);
    return fps;
}

// CAP_PROP_FRAME_COUNT is duration x reported rate for such files.
inline int video_file_frames(const cv::VideoCapture& cap, double fps)
{
    const double n = cap.get(cv::CAP_PROP_FRAME_COUNT), reported = cap.get(cv::CAP_PROP_FPS);
    return (int)std::lround(reported > MAX_PLAUSIBLE_FPS && fps > 0 ? n * fps / reported : n);
}

// OpenCV seeks by reported rate; when that is wrong, step to the frame instead.
// (Capture: cv::VideoCapture or the renderer's RobustCapture.)
template <class Capture>
void seek_video_frame(Capture& cap, int frame)
{
    if (cap.get(cv::CAP_PROP_FPS) <= MAX_PLAUSIBLE_FPS) cap.set(cv::CAP_PROP_POS_FRAMES, (double)frame);
    else for (int i = 0; i < frame && cap.grab(); ++i) {}
}

} // namespace fsb
