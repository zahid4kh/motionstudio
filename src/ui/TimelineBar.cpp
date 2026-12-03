#include "TimelineBar.h"
#include "Theme.h"
#include "io/Ffmpeg.h"
#include "physics/SimulationEngine.h"
#include "viewport/Viewport.h"
#include <QApplication>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QEventLoop>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QProcess>
#include <QProgressDialog>
#include <QPushButton>
#include <QSlider>
#include <QMouseEvent>
#include <QSettings>
#include <QStyle>
#include <QStyleOptionSlider>
#include <QVBoxLayout>
#include <cmath>
#ifdef MS_COMPONENTS
#include "io/ComponentManager.h"
#endif

namespace {
// A click on the groove jumps there (a timeline, not a page-stepping slider)
class ScrubSlider : public QSlider {
public:
    using QSlider::QSlider;
protected:
    void mousePressEvent(QMouseEvent* e) override {
        if (e->button() == Qt::LeftButton) {
            QStyleOptionSlider opt;
            initStyleOption(&opt);
            const QRect handle = style()->subControlRect(QStyle::CC_Slider, &opt, QStyle::SC_SliderHandle, this);
            if (!handle.contains(e->pos())) {
                const int span = width() - handle.width();
                const int x = int(e->position().x()) - handle.width() / 2;
                setValue(QStyle::sliderValueFromPosition(minimum(), maximum(), x, span));
            }
        }
        QSlider::mousePressEvent(e);
    }
};
} // namespace

TimelineBar::TimelineBar(SimulationEngine* sim, Viewport* viewport, QWidget* parent)
    : QWidget(parent), m_sim(sim), m_viewport(viewport)
{
    setObjectName("island");
    setAttribute(Qt::WA_StyledBackground);
    auto* h = new QHBoxLayout(this);
    h->setContentsMargins(12, 6, 8, 6);
    h->setSpacing(8);

    m_rec = new QLabel("● REC");
    m_rec->setObjectName("recChip");
    m_rec->setToolTip("Every scan is recorded until Reset. Pause, then drag the timeline to look back.");
    m_slider = new ScrubSlider(Qt::Horizontal);
    m_slider->setToolTip("Drag to look back through the run (pauses the simulation). "
                         "Play or Step continue from the latest scan.");
    m_time = new QLabel;
    m_time->setObjectName("timeChip");
    m_live = new QPushButton(Theme::icon("chevrons-right"), "Live");
    m_live->setToolTip("Back to the latest scan");
    m_export = new QPushButton(Theme::icon("film"), "Export Video…");
    m_export->setToolTip("Save the recorded run as an MP4 video, an animated GIF or PNG frames");
    h->addWidget(m_rec);
    h->addWidget(m_slider, 1);
    h->addWidget(m_time);
    h->addWidget(m_live);
    h->addWidget(m_export);

    connect(m_slider, &QSlider::valueChanged, this, [this](int v) {
        if (!m_updating) m_sim->seek(v);
    });
    connect(m_live, &QPushButton::clicked, m_sim, &SimulationEngine::seekLive);
    connect(m_export, &QPushButton::clicked, this, &TimelineBar::exportRun);
    connect(m_sim, &SimulationEngine::stepped, this, &TimelineBar::sync);
    connect(m_sim, &SimulationEngine::scrubbed, this, &TimelineBar::sync);
    connect(m_sim, &SimulationEngine::stateChanged, this, &TimelineBar::sync);
    connect(m_sim, &SimulationEngine::activeChanged, this, [this](bool active) {
        setVisible(active);
        sync();
    });
    setVisible(false);
}

void TimelineBar::sync() {
    const Recording& rec = m_sim->recording();
    const int last = std::max(0, rec.frames() - 1);
    const int frame = m_sim->viewFrame();
    m_updating = true;
    m_slider->setRange(0, last);
    m_slider->setValue(std::max(0, frame));
    m_updating = false;
    const bool running = m_sim->isRunning();
    m_rec->setProperty("active", running && !rec.full());
    m_rec->setText(rec.full() ? "■ FULL" : running ? "● REC" : "❚❚");
    m_rec->setToolTip(rec.full() ? "The recording is full (20 minutes); later scans are not recorded."
                                 : "Every scan is recorded until Reset. Pause, then drag the timeline to look back.");
    Theme::repolish(m_rec);
    m_time->setText(QString("%1 / %2 s").arg(rec.time(frame), 0, 'f', 2).arg(rec.duration(), 0, 'f', 2));
    m_live->setEnabled(m_sim->isScrubbing());
    m_export->setEnabled(!running && rec.frames() > 1);
}

// ── Export ───────────────────────────────────────────────────────────────────

void TimelineBar::exportRun() {
    const Recording& rec = m_sim->recording();
    if (rec.frames() < 2) return;
    QString ffmpegExe = ffmpeg::executable();

    // Settings
    QDialog dlg(this);
    dlg.setWindowTitle("Export Video");
    auto* vb = new QVBoxLayout(&dlg);
    vb->setContentsMargins(18, 16, 18, 16);
    vb->setSpacing(10);
    auto* title = new QLabel("Export the recorded run");
    title->setObjectName("dialogTitle");
    vb->addWidget(title);
    const QString about = "Frames are rendered offscreen at the size you pick, from the viewport's view direction, so "
                          "docked panels don't crop them. Selection, hover and the gizmo are left out.";
    QString missing = "ffmpeg was not found, so only PNG frames can be saved. Install ffmpeg for MP4 and GIF.";
    QPushButton* download = nullptr;
#ifdef MS_COMPONENTS
    if (m_components && m_components->component(ffmpeg::kId)) {
        const ComponentManager::Source* src = m_components->sourceFor(ffmpeg::kId);
        const QString mb = src && src->size > 0 ? QString("%1 MB").arg(qRound(double(src->size) / (1024.0 * 1024.0))) : QString();
        missing = QString("MP4 and GIF need ffmpeg, a free video encoder. Download it once%1, or save PNG frames.")
                      .arg(mb.isEmpty() ? QString() : " (about " + mb + ")");
        download = new QPushButton(Theme::icon("download"), mb.isEmpty() ? QString("Download ffmpeg")
                                                                         : QString("Download ffmpeg (%1)").arg(mb));
        download->setToolTip("Download ffmpeg (LGPL) and install it for this user, for MP4 and GIF export");
        download->setAccessibleName("Download ffmpeg");
        download->setAutoDefault(false);
    }
#endif
    auto* sub = new QLabel(ffmpegExe.isEmpty() ? missing : about);
    sub->setObjectName("hint");
    sub->setWordWrap(true);
    sub->setAccessibleName("Export notes");
    vb->addWidget(sub);
    if (download) {
        vb->addWidget(download, 0, Qt::AlignLeft);   // hidden, it takes no space
        download->setVisible(ffmpegExe.isEmpty());
    }
    auto* form = new QFormLayout;
    form->setLabelAlignment(Qt::AlignRight);
    auto* format = new QComboBox;
    format->setAccessibleName("Format");
    if (!ffmpegExe.isEmpty()) {
        format->addItem("MP4 video", "mp4");
        format->addItem("Animated GIF", "gif");
    }
    format->addItem("PNG frames (a folder)", "png");
    auto* fps = new QComboBox;
    for (int f : {15, 24, 30, 60}) fps->addItem(QString("%1 fps").arg(f), f);
    fps->setCurrentIndex(2);
    QSettings settings("MotionStudio", "MotionStudio");
    const QSize viewSize = m_viewport->size() * m_viewport->devicePixelRatioF();
    auto* resolution = new QComboBox;
    resolution->addItem("Full HD — 1920 × 1080", QSize(1920, 1080));
    resolution->addItem("4K — 3840 × 2160", QSize(3840, 2160));
    resolution->addItem("1440p — 2560 × 1440", QSize(2560, 1440));
    resolution->addItem("HD — 1280 × 720", QSize(1280, 720));
    resolution->addItem("Square — 1080 × 1080", QSize(1080, 1080));
    resolution->addItem("Vertical — 1080 × 1920", QSize(1080, 1920));
    resolution->addItem(QString("Viewport size — %1 × %2").arg(viewSize.width()).arg(viewSize.height()), QSize());
    const QString savedResolution = settings.value("export/resolution", "Full HD").toString();
    for (int i = 0; i < resolution->count(); ++i)
        if (resolution->itemText(i).section(" — ", 0, 0) == savedResolution) resolution->setCurrentIndex(i);
    auto* framing = new QComboBox;
    framing->addItem("Fit the whole scene", true);
    framing->addItem("Everything the viewport shows", false);
    framing->setToolTip("Fit the whole scene: the viewport's view direction, zoomed so every part fills the frame.\n"
                        "Everything the viewport shows: its camera as it is, backed off just enough that\n"
                        "all of the viewport's picture fits the video's shape.");
    framing->setCurrentIndex(settings.value("export/framing", "fit").toString() == "fit" ? 0 : 1);
    fps->setCurrentIndex(std::max(0, fps->findData(settings.value("export/fps", 30).toInt())));
    format->setCurrentIndex(std::max(0, format->findData(settings.value("export/format", "mp4").toString())));
    auto* from = new QDoubleSpinBox;
    auto* to = new QDoubleSpinBox;
    for (auto* sp : {from, to}) {
        sp->setRange(0, rec.duration());
        sp->setDecimals(2);
        sp->setSuffix(" s");
        sp->setSingleStep(0.5);
    }
    to->setValue(rec.duration());
    auto* range = new QHBoxLayout;
    range->addWidget(from);
    range->addWidget(new QLabel("to"));
    range->addWidget(to);
    form->addRow("Format", format);
    form->addRow("Frame rate", fps);
    form->addRow("Resolution", resolution);
    form->addRow("Framing", framing);
    form->addRow("Time", range);
    vb->addLayout(form);
    auto* btns = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    btns->button(QDialogButtonBox::Ok)->setText("Export…");
    btns->button(QDialogButtonBox::Ok)->setDefault(true);
    vb->addWidget(btns);
    btns->button(QDialogButtonBox::Ok)->setFocus();
    connect(btns, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    connect(btns, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    if (download) {
        connect(download, &QPushButton::clicked, &dlg, [&] {
            if (!installFfmpeg(&dlg)) return;
            ffmpegExe = ffmpeg::executable();
            if (ffmpegExe.isEmpty()) return;
            download->hide();
            sub->setText(about);
            format->insertItem(0, "MP4 video", "mp4");
            format->insertItem(1, "Animated GIF", "gif");
            format->setCurrentIndex(0);
            btns->button(QDialogButtonBox::Ok)->setFocus();
            dlg.adjustSize();
        });
    }
    if (dlg.exec() != QDialog::Accepted) return;

    const QString kind = format->currentData().toString();
    const int rate = fps->currentData().toInt();
    const bool fitScene = framing->currentData().toBool();
    settings.setValue("export/resolution", resolution->currentText().section(" — ", 0, 0));
    settings.setValue("export/framing", fitScene ? "fit" : "view");
    settings.setValue("export/fps", rate);
    settings.setValue("export/format", kind);
    const double t0 = std::min(from->value(), to->value()), t1 = std::max(from->value(), to->value());

    QString out;
    if (kind == "png") {
        out = QFileDialog::getExistingDirectory(this, "Folder for the PNG frames", QDir::homePath());
    } else {
        const QString filter = kind == "mp4" ? "MP4 video (*.mp4)" : "Animated GIF (*.gif)";
        out = QFileDialog::getSaveFileName(this, "Export Video", QDir::home().filePath("motionstudio." + kind), filter);
        if (!out.isEmpty() && QFileInfo(out).suffix().toLower() != kind) out += "." + kind;
    }
    if (out.isEmpty()) return;

    // Frame size: even numbers (H.264 needs them)
    QSize size = resolution->currentData().toSize();
    if (!size.isValid()) size = viewSize;
    size = QSize(std::max(2, size.width() & ~1), std::max(2, size.height() & ~1));

    QProcess proc;
    if (kind != "png") {
        QStringList args = {"-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgba",
                            "-s", QString("%1x%2").arg(size.width()).arg(size.height()),
                            "-r", QString::number(rate), "-i", "-"};
        if (kind == "mp4")
            args << ffmpeg::mp4Args(ffmpeg::videoEncoder(ffmpeg::encoderList(ffmpegExe)), size, rate) << out;
        else
            args << "-vf" << "split[a][b];[a]palettegen=stats_mode=diff[p];[b][p]paletteuse=dither=bayer"
                 << "-loop" << "0" << out;
        proc.start(ffmpegExe, args);
        if (!proc.waitForStarted()) {
            QMessageBox::warning(this, "Export Video", "Could not start ffmpeg.");
            return;
        }
    }

    const int restore = m_sim->isScrubbing() ? m_sim->viewFrame() : -1;
    const int count = std::max(1, int(std::floor((t1 - t0) * rate)) + 1);
    QProgressDialog progress("Rendering frames…", "Cancel", 0, count, this);
    progress.setWindowModality(Qt::WindowModal);
    progress.setMinimumDuration(0);
    bool cancelled = false;
    QString error;
    for (int i = 0; i < count; ++i) {
        progress.setValue(i);
        QApplication::processEvents();
        if (progress.wasCanceled()) { cancelled = true; break; }
        m_sim->seek(rec.frameAt(t0 + double(i) / rate));
        QImage img = m_viewport->renderImage(size, fitScene);
        if (img.isNull()) { error = "The viewport could not render a frame of this size."; cancelled = true; break; }
        if (kind == "png") {
            img.save(QDir(out).filePath(QString("frame_%1.png").arg(i + 1, 5, 10, QChar('0'))));
        } else {
            img = img.convertToFormat(QImage::Format_RGBA8888);
            for (int y = 0; y < img.height(); ++y)
                proc.write(reinterpret_cast<const char*>(img.constScanLine(y)), qint64(img.width()) * 4);
            while (proc.bytesToWrite() > (8 << 20)) proc.waitForBytesWritten(1000);
        }
    }
    progress.setLabelText("Encoding…");
    QApplication::processEvents();
    if (kind != "png") {
        proc.closeWriteChannel();
        if (cancelled) proc.kill();
        proc.waitForFinished(-1);
        if (!cancelled && (proc.exitStatus() != QProcess::NormalExit || proc.exitCode() != 0))
            error = QString::fromLocal8Bit(proc.readAllStandardError()).trimmed();
    }
    progress.setValue(count);
    if (restore >= 0) m_sim->seek(restore); else m_sim->seekLive();

    if (!error.isEmpty()) {
        QMessageBox::warning(this, "Export Video", "Export failed:\n\n" + error.left(800));
        return;
    }
    if (cancelled) { emit statusMessage("Export cancelled", false); return; }
    emit statusMessage(QString("Exported %1 frames (%2 × %3) to %4").arg(count).arg(size.width()).arg(size.height())
                           .arg(QDir::toNativeSeparators(out)), true);
}

bool TimelineBar::installFfmpeg(QWidget* parent) {
#ifdef MS_COMPONENTS
    if (!m_components || m_components->busy()) return false;
    for (;;) {
        QProgressDialog progress("Starting…", "Cancel", 0, 0, parent);
        progress.setWindowTitle("Download ffmpeg");
        progress.setWindowModality(Qt::WindowModal);
        progress.setMinimumDuration(0);
        progress.setAutoClose(false);
        progress.setAutoReset(false);
        progress.setMinimumWidth(420);
        progress.setAccessibleName("ffmpeg download progress");
        bool ok = false;
        QString message;
        QEventLoop loop;
        auto onProgress = connect(m_components, &ComponentManager::progress, &progress,
            [&progress](ComponentManager::Stage stage, qint64 done, qint64 total) {
                const auto mb = [](qint64 b) { return QString::number(double(b) / (1024.0 * 1024.0), 'f', 0) + " MB"; };
                switch (stage) {
                case ComponentManager::Stage::Downloading:
                    progress.setLabelText(total > 0 ? QString("Downloading ffmpeg: %1 of %2").arg(mb(done), mb(total))
                                                    : QString("Downloading ffmpeg: %1").arg(mb(done)));
                    break;
                case ComponentManager::Stage::Verifying: progress.setLabelText("Checking the download…"); break;
                case ComponentManager::Stage::Extracting: progress.setLabelText("Unpacking…"); break;
                case ComponentManager::Stage::Checking: progress.setLabelText("Checking that ffmpeg runs…"); break;
                }
                if (total > 0) {
                    progress.setRange(0, 1000);
                    progress.setValue(int(1000.0 * double(done) / double(total)));
                } else {
                    progress.setRange(0, 0);
                }
            });
        auto onFinished = connect(m_components, &ComponentManager::finished, &loop,
            [&](bool success, const QString& msg) {
                ok = success;
                message = msg;
                loop.quit();
            });
        connect(&progress, &QProgressDialog::canceled, &loop, [this] { m_components->cancel(); });
        progress.show();
        const bool started = m_components->install(ffmpeg::kId);
        if (started) loop.exec();
        disconnect(onProgress);
        disconnect(onFinished);
        if (!started) return false;
        const bool cancelled = progress.wasCanceled();
        progress.close();
        if (ok) {
            emit statusMessage(message, true);
            return true;
        }
        if (cancelled) return false;
        QMessageBox box(QMessageBox::Warning, "Download ffmpeg", "ffmpeg could not be installed.\n\n" + message,
                        QMessageBox::Retry | QMessageBox::Cancel, parent);
        box.setDefaultButton(QMessageBox::Retry);
        if (box.exec() != QMessageBox::Retry) return false;
    }
#else
    Q_UNUSED(parent)
    return false;
#endif
}
