"""Real frame rate of a video file (Python twin of src/core/video_fps.h).

WebM need not store a frame rate and OpenCV then reports the 1 ms container clock
as 1000 fps; measure the frame timestamps when the reported rate is implausible.
"""
import cv2


def video_file_fps(path, reported, fallback=30.0):
    path = str(path)
    if path.isdigit() or "://" in path or 1.0 <= reported <= 120.0:   # live source, or fine
        return reported if reported >= 1.0 else fallback
    probe = cv2.VideoCapture(path)
    times = []
    while len(times) < 120 and probe.grab():
        t = probe.get(cv2.CAP_PROP_POS_MSEC)
        if not times or t > times[-1]:          # the final frame can report 0
            times.append(t)
    probe.release()
    fps = 1000.0 * (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 else 0.0
    return fps if 1.0 <= fps <= 1000.0 else fallback
