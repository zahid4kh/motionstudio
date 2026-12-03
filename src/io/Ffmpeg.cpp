#include "Ffmpeg.h"
#include <QFileInfo>
#include <QProcess>
#include <QRegularExpression>
#include <QStandardPaths>
#include <algorithm>
#ifdef MS_COMPONENTS
#include "import/StepBackend.h"
#include <FfmpegRuntime.h>
#include <QDir>
#endif

namespace ffmpeg {

QString executable() {
#ifdef MS_COMPONENTS
    const QString dir = StepBackend::componentsRoot() + "/ffmpeg/" + ffmpegruntime::kVersion;
    if (QFileInfo::exists(dir + "/manifest.json") && QFileInfo::exists(dir + "/bin/ffmpeg.exe"))
        return QDir::toNativeSeparators(dir + "/bin/ffmpeg.exe");
#endif
    return QStandardPaths::findExecutable("ffmpeg");
}

QString encoderList(const QString& exe) {
    if (exe.isEmpty()) return {};
    QProcess p;
    p.start(exe, {"-hide_banner", "-encoders"});
    if (!p.waitForFinished(10000)) { p.kill(); p.waitForFinished(1000); return {}; }
    return QString::fromLocal8Bit(p.readAllStandardOutput());
}

QString videoEncoder(const QString& encoderList) {
    // Lines like " V....D libx264              libx264 H.264 / AVC / …"
    QStringList video;
    static const QRegularExpression line(R"(^\s*V\S{5}\s+(\S+))");
    for (const QString& l : encoderList.split('\n')) {
        const QRegularExpressionMatch m = line.match(l);
        if (m.hasMatch()) video << m.captured(1);
    }
    for (const char* e : {"libx264", "libopenh264", "h264_mf"})
        if (video.contains(e)) return e;
    return "mpeg4";
}

QStringList mp4Args(const QString& encoder, QSize size, int fps) {
    QStringList a{"-c:v", encoder};
    if (encoder == "libx264") {
        a << "-preset" << "slow" << "-tune" << "animation" << "-crf" << "16";
    } else if (encoder == "mpeg4") {
        a << "-q:v" << "2";
    } else {
        // Bitrate-driven encoders: about 0.2 bits per pixel, plenty for rendered frames
        const double bits = double(size.width()) * size.height() * std::max(1, fps) * 0.2;
        const qint64 rate = qint64(std::clamp(bits, 2e6, 80e6));
        a << "-b:v" << QString::number(rate);
    }
    a << "-pix_fmt" << "yuv420p" << "-movflags" << "+faststart";
    return a;
}

#ifdef MS_COMPONENTS
QString mapZipEntry(const QString& entry) {
    const QStringList parts = QString(entry).replace('\\', '/').split('/', Qt::SkipEmptyParts);
    if (parts.size() == 2 && parts.last().compare("LICENSE.txt", Qt::CaseInsensitive) == 0)
        return "licenses/ffmpeg/LICENSE.txt";
    if (parts.size() != 3 || parts.at(1) != "bin") return {};
    const QString file = parts.last();
    if (file.compare("ffmpeg.exe", Qt::CaseInsensitive) == 0) return "bin/ffmpeg.exe";
    for (const char* d : ffmpegruntime::kDlls)
        if (file.compare(QLatin1String(d), Qt::CaseInsensitive) == 0) return "bin/" + file;
    return {};
}

ComponentManager::Component component() {
    ComponentManager::Component c;
    c.id = kId;
    c.title = "ffmpeg";
    c.version = ffmpegruntime::kVersion;
    ComponentManager::Source zip;
    zip.url = ffmpegruntime::kZipUrl;
    zip.sha256 = ffmpegruntime::kZipSha256;
    zip.size = ffmpegruntime::kZipSize;
    zip.map = mapZipEntry;
    c.sources << zip;
    c.requiredFiles << "bin/ffmpeg.exe" << "licenses/ffmpeg/LICENSE.txt";
    for (const char* d : ffmpegruntime::kDlls) c.requiredFiles << QString("bin/") + d;
    c.check = [](const QString& dir) -> QString {
        QProcess p;
        p.start(dir + "/bin/ffmpeg.exe", {"-hide_banner", "-version"});
        const bool done = p.waitForStarted(10000) && p.waitForFinished(20000);
        if (!done) p.kill();
        const QString out = QString::fromLocal8Bit(p.readAllStandardOutput());
        if (done && p.exitStatus() == QProcess::NormalExit && p.exitCode() == 0 && out.startsWith("ffmpeg version"))
            return {};
        return QString("The downloaded ffmpeg doesn't run (%1). Try again, or check whether antivirus software "
                       "blocked %2.").arg(done ? QString("exit code %1").arg(p.exitCode()) : p.errorString(),
                                          QDir::toNativeSeparators(dir + "/bin/ffmpeg.exe"));
    };
    c.inUse = [] { return false; };   // runs only while a video is exported
    return c;
}
#endif

} // namespace ffmpeg
