#pragma once
#include <QSize>
#include <QString>
#include <functional>

class Viewport;
class SimulationEngine;

// Renders the recorded run frame by frame (Viewport::renderImage) into an
// MP4 or GIF through ffmpeg, or PNG frames in a folder. Used by the
// timeline's Export Video and the robot API's video.export.
namespace video {

struct Job {
    QString kind = "mp4";     // mp4, gif, png
    QString out;              // the file, or the folder for png
    int     fps = 30;
    QSize   size{1920, 1080}; // made even
    bool    fitScene = true;  // whole scene, else what the viewport shows
    double  from = 0, to = 0; // seconds of the recording
};

struct Result {
    bool    ok = false;
    bool    cancelled = false;
    QString error;
    int     frames = 0;
    QSize   size;
};

// `progress(done, total)` returns false to cancel. Leaves the timeline where it was.
Result render(Viewport* viewport, SimulationEngine* sim, Job job, const std::function<bool(int, int)>& progress = {});

} // namespace video
