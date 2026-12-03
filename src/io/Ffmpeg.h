#pragma once
#include <QSize>
#include <QString>
#include <QStringList>
#ifdef MS_COMPONENTS
#include "io/ComponentManager.h"
#endif

// ffmpeg for video export (TimelineBar). On Windows it is a component the app
// downloads (Export Video › Download ffmpeg), looked for in the components
// folder before PATH; elsewhere it comes from the system.
namespace ffmpeg {

// The ffmpeg program to run, or empty when there is none
QString executable();

// `ffmpeg -hide_banner -encoders` (empty if it doesn't run)
QString encoderList(const QString& exe);

// The H.264 encoder an encoder list offers, best first: libx264 (system
// builds), libopenh264, h264_mf (Windows' own), else mpeg4 (MPEG-4 Part 2)
QString videoEncoder(const QString& encoderList);

// Output arguments for an MP4 of `size` at `fps` with `encoder`, up to the
// file name (yuv420p, fast start)
QStringList mp4Args(const QString& encoder, QSize size, int fps);

#ifdef MS_COMPONENTS
inline const char* kId = "ffmpeg";
// The pinned LGPL build (cmake/FfmpegRuntime.cmake): ffmpeg.exe, its DLLs and
// the licence, in <components>/ffmpeg/<version>
ComponentManager::Component component();
// The release zip's entry → path in the component folder, or empty to skip
QString mapZipEntry(const QString& entry);
#endif

} // namespace ffmpeg
