#include "VideoExport.h"
#include "io/Ffmpeg.h"
#include "physics/SimulationEngine.h"
#include "viewport/Viewport.h"
#include <QDir>
#include <QImage>
#include <QProcess>
#include <algorithm>
#include <cmath>

namespace video {

Result render(Viewport* viewport, SimulationEngine* sim, Job job, const std::function<bool(int, int)>& progress) {
    Result r;
    const Recording& rec = sim->recording();
    if (rec.frames() < 2) { r.error = "Nothing is recorded yet: run the simulation first."; return r; }
    const QString ffmpegExe = ffmpeg::executable();
    if (job.kind != "png" && ffmpegExe.isEmpty()) { r.error = "ffmpeg was not found; install it for MP4 and GIF, or export PNG frames."; return r; }
    const double t0 = std::clamp(std::min(job.from, job.to), 0.0, rec.duration());
    const double t1 = std::clamp(std::max(job.from, job.to), 0.0, rec.duration());
    // Frame size: even numbers (H.264 needs them)
    const QSize size(std::max(2, job.size.width() & ~1), std::max(2, job.size.height() & ~1));
    r.size = size;
    if (job.kind == "png" && !QDir().mkpath(job.out)) { r.error = "Can't make the folder " + job.out; return r; }

    QProcess proc;
    if (job.kind != "png") {
        QStringList args = {"-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgba",
                            "-s", QString("%1x%2").arg(size.width()).arg(size.height()),
                            "-r", QString::number(job.fps), "-i", "-"};
        if (job.kind == "mp4")
            args << ffmpeg::mp4Args(ffmpeg::videoEncoder(ffmpeg::encoderList(ffmpegExe)), size, job.fps) << job.out;
        else
            args << "-vf" << "split[a][b];[a]palettegen=stats_mode=diff[p];[b][p]paletteuse=dither=bayer"
                 << "-loop" << "0" << job.out;
        proc.start(ffmpegExe, args);
        if (!proc.waitForStarted()) { r.error = "Could not start ffmpeg."; return r; }
    }

    const int restore = sim->isScrubbing() ? sim->viewFrame() : -1;
    const int count = std::max(1, int(std::floor((t1 - t0) * job.fps)) + 1);
    for (int i = 0; i < count; ++i) {
        if (progress && !progress(i, count)) { r.cancelled = true; break; }
        sim->seek(rec.frameAt(t0 + double(i) / job.fps));
        QImage img = viewport->renderImage(size, job.fitScene);
        if (img.isNull()) { r.error = "The viewport could not render a frame of this size."; r.cancelled = true; break; }
        if (job.kind == "png") {
            img.save(QDir(job.out).filePath(QString("frame_%1.png").arg(i + 1, 5, 10, QChar('0'))));
        } else {
            img = img.convertToFormat(QImage::Format_RGBA8888);
            for (int y = 0; y < img.height(); ++y)
                proc.write(reinterpret_cast<const char*>(img.constScanLine(y)), qint64(img.width()) * 4);
            while (proc.bytesToWrite() > (8 << 20)) proc.waitForBytesWritten(1000);
        }
        ++r.frames;
    }
    if (progress) progress(count, count);
    if (job.kind != "png") {
        proc.closeWriteChannel();
        if (r.cancelled) proc.kill();
        proc.waitForFinished(-1);
        if (!r.cancelled && (proc.exitStatus() != QProcess::NormalExit || proc.exitCode() != 0))
            r.error = QString::fromLocal8Bit(proc.readAllStandardError()).trimmed();
    }
    if (restore >= 0) sim->seek(restore); else sim->seekLive();
    r.ok = r.error.isEmpty() && !r.cancelled;
    return r;
}

} // namespace video
