#include "StepSupportDialog.h"
#include "Theme.h"
#include "import/StepBackend.h"
#include <QApplication>
#include <QClipboard>
#include <QDesktopServices>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QProgressBar>
#include <QPushButton>
#include <QSettings>
#include <QUrl>
#include <QVBoxLayout>
#ifdef MS_COMPONENTS
#include "import/OcctComponent.h"
#include "io/ComponentManager.h"
#endif

namespace {

QString megabytes(qint64 bytes) {
    return QString::number(double(bytes) / (1024.0 * 1024.0), 'f', bytes < 10 * 1024 * 1024 ? 1 : 0) + " MB";
}

QString duration(double seconds) {
    if (seconds < 60) return QString("%1 s").arg(qMax(1, int(seconds + 0.5)));
    const int m = int(seconds / 60 + 0.5);
    return m < 60 ? QString("%1 min").arg(m) : QString("%1 h %2 min").arg(m / 60).arg(m % 60);
}

#ifdef MS_COMPONENTS
qint64 downloadSize(ComponentManager* c) {
    const ComponentManager::Source* s = c ? c->sourceFor(occtcomponent::kId) : nullptr;
    return s ? s->size : 0;
}
#endif

} // namespace

StepSupportDialog::StepSupportDialog(ComponentManager* components, QWidget* parent)
    : QDialog(parent), m_components(components)
{
    setWindowTitle("STEP Import Support");
    setMinimumWidth(560);
    auto* vb = new QVBoxLayout(this);
    vb->setContentsMargins(18, 16, 18, 16);
    vb->setSpacing(10);

    auto* title = new QLabel("STEP Import Support");
    title->setObjectName("dialogTitle");
    vb->addWidget(title);

    m_state = new QLabel;
    m_state->setWordWrap(true);
    m_state->setTextInteractionFlags(Qt::TextSelectableByMouse);
    m_state->setAccessibleName("STEP import state");
    vb->addWidget(m_state);

    m_about = new QLabel;
    m_about->setObjectName("hint");
    m_about->setWordWrap(true);
    m_about->setOpenExternalLinks(true);
    m_about->setTextInteractionFlags(Qt::TextBrowserInteraction);
    m_about->setAccessibleName("About OpenCASCADE");
    vb->addWidget(m_about);

    m_noteLabel = new QLabel;
    m_noteLabel->setWordWrap(true);
    m_noteLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
    m_noteLabel->setAccessibleName("Result");
    vb->addWidget(m_noteLabel);

    m_stage = new QLabel;
    m_stage->setAccessibleName("Install stage");
    vb->addWidget(m_stage);
    m_bar = new QProgressBar;
    m_bar->setTextVisible(false);
    m_bar->setAccessibleName("Install progress");
    vb->addWidget(m_bar);
    m_rate = new QLabel;
    m_rate->setObjectName("hint");
    m_rate->setAccessibleName("Download speed");
    vb->addWidget(m_rate);
    vb->addStretch();

    auto button = [this](const char* icon, const QString& text, const QString& tip) {
        auto* b = new QPushButton(Theme::icon(icon), text, this);
        b->setProperty("iconName", QString(icon));
        b->setToolTip(tip);
        b->setAccessibleName(QString(text).remove('&').remove(QChar(0x2026)).trimmed());
        b->setAutoDefault(false);
        return b;
    };
    m_install = button("download", "Download and Install", "Download OpenCASCADE and install it for this user");
    m_install->setObjectName("primaryButton");
    m_install->setIcon(Theme::icon(m_install->property("iconName").toString(), Theme::Tint::OnAccent));
    m_existing = button("folder-open", "Use an Existing Installation…", "Choose a folder that holds OpenCASCADE's DLLs");
    m_openFolder = button("folder-open", "Open Folder", "Show the folder OpenCASCADE is loaded from");
    m_check = button("circle-check", "Check Files", "Check that every file STEP import needs is there and undamaged");
    m_repair = button("wrench", "Repair", "Download and install OpenCASCADE again");
    m_repair->setObjectName("primaryButton");
    m_repair->setIcon(Theme::icon(m_repair->property("iconName").toString(), Theme::Tint::OnAccent));
    m_remove = button("trash-2", "Remove", "Delete the OpenCASCADE installed by MotionStudio");
    m_retry = button("refresh-cw", "Retry", "Try the installation again (a download continues where it stopped)");
    m_retry->setObjectName("primaryButton");
    m_retry->setIcon(Theme::icon(m_retry->property("iconName").toString(), Theme::Tint::OnAccent));
    m_copy = button("copy", "Copy Details", "Copy what went wrong, for a support request");
    m_cancel = button("x", "Cancel", "Stop the installation");
    m_close = new QPushButton("Close", this);
    m_close->setAccessibleName("Close");

    auto* bar = new QHBoxLayout;
    for (QPushButton* b : {m_install, m_repair, m_retry, m_existing, m_openFolder, m_check, m_remove, m_copy})
        bar->addWidget(b);
    bar->addStretch();
    bar->addWidget(m_cancel);
    bar->addWidget(m_close);
    vb->addLayout(bar);

    connect(m_install, &QPushButton::clicked, this, &StepSupportDialog::startInstall);
    connect(m_repair, &QPushButton::clicked, this, &StepSupportDialog::startInstall);
    connect(m_retry, &QPushButton::clicked, this, &StepSupportDialog::startInstall);
    connect(m_existing, &QPushButton::clicked, this, &StepSupportDialog::useExisting);
    connect(m_check, &QPushButton::clicked, this, &StepSupportDialog::checkFiles);
    connect(m_remove, &QPushButton::clicked, this, &StepSupportDialog::remove);
    connect(m_openFolder, &QPushButton::clicked, this, [] {
        const QString dir = StepBackend::status().occtDir;
        if (!dir.isEmpty()) QDesktopServices::openUrl(QUrl::fromLocalFile(dir));
    });
    connect(m_copy, &QPushButton::clicked, this, [this] {
        QApplication::clipboard()->setText(QString("MotionStudio %1, STEP import (OpenCASCADE %2)\n%3")
                                               .arg(QApplication::applicationVersion(),
                                                    StepBackend::requiredOcctVersion(), m_failure));
        m_note = "Copied.";
        m_noteTone.clear();
        refresh();
    });
    connect(m_cancel, &QPushButton::clicked, this, &StepSupportDialog::reject);
    connect(m_close, &QPushButton::clicked, this, &StepSupportDialog::reject);

#ifdef MS_COMPONENTS
    if (m_components) {
        connect(m_components, &ComponentManager::progress, this,
                [this](ComponentManager::Stage st, qint64 done, qint64 total) { onProgress(int(st), done, total); });
        connect(m_components, &ComponentManager::finished, this, &StepSupportDialog::onFinished);
        if (m_components->busy()) { m_mode = Mode::Installing; m_clock.start(); }
    }
#endif
    refresh();
}

bool StepSupportDialog::fromComponents() const {
    const StepBackend::Status s = StepBackend::status();
    return s.state == StepBackend::State::Ready
        && QDir::fromNativeSeparators(s.occtDir).contains("/components/occt/", Qt::CaseInsensitive);
}

void StepSupportDialog::refresh() {
    const StepBackend::Status s = m_mode == Mode::Status ? StepBackend::load() : StepBackend::status();
    using St = StepBackend::State;
    const bool installer = m_components != nullptr;
    const bool installing = m_mode == Mode::Installing;
    const bool failed = m_mode == Mode::Failed;
    const QString version = StepBackend::requiredOcctVersion();

    for (QPushButton* b : {m_install, m_repair, m_retry, m_existing, m_openFolder, m_check, m_remove, m_copy, m_cancel})
        b->hide();
    m_close->setVisible(!installing);
    m_stage->setVisible(installing);
    m_bar->setVisible(installing);
    m_rate->setVisible(installing);
    m_about->hide();
    m_state->setProperty("tone", QVariant());

    if (installing) {
        m_state->setText(QString("Installing OpenCASCADE %1 for this user…").arg(version));
        m_cancel->show();
    } else if (failed) {
        m_state->setText("The installation didn't finish.");
        m_state->setProperty("tone", "error");
        m_note = m_failure;
        m_noteTone = "error";
        m_retry->show();
        m_copy->show();
        m_existing->show();
    } else {
        switch (s.state) {
        case St::BuiltIn:
            m_state->setText(QString("STEP import is built in (OpenCASCADE %1 from the system).").arg(s.occtVersion));
            m_state->setProperty("tone", "ok");
            break;
        case St::NoPlugin:
            m_state->setText("This MotionStudio was built without STEP import. Install the OpenCASCADE "
                             "development packages and build it again to import STEP files.");
            break;
        case St::Ready:
            m_state->setText(QString("STEP import is ready: OpenCASCADE %1, loaded from %2.")
                                 .arg(s.occtVersion, s.occtDir));
            m_state->setProperty("tone", "ok");
            m_openFolder->show();
            m_check->show();
            m_remove->setVisible(installer && fromComponents());
            // Check Files found a damaged installation: offer what its message asks for
            m_repair->setVisible(installer && fromComponents() && m_noteTone == "error");
            break;
        case St::NotInstalled: {
            m_state->setText(QString("STEP import needs OpenCASCADE %1, which isn't installed.").arg(version));
            QString about = "OpenCASCADE is the free CAD kernel that reads STEP files. MotionStudio installs "
                            "the parts it needs for you, for this user only (no administrator rights needed).";
#ifdef MS_COMPONENTS
            if (installer) {
                const qint64 size = downloadSize(m_components);
                about += QString("<br><br>Download: %1 (about 60 MB once installed)<br>Folder: %2")
                             .arg(size > 0 ? "about " + megabytes(size) : QString("size unknown"),
                                  QDir::toNativeSeparators(m_components->versionDir(occtcomponent::kId)).toHtmlEscaped());
            }
#endif
            about += "<br>Licence: LGPL 2.1 with the OCCT exception, free to use in any project "
                     "(<a href=\"https://dev.opencascade.org/resources/licensing\">view licence</a>).";
            m_about->setText(about);
            m_about->show();
            m_install->setVisible(installer);
            m_existing->setVisible(installer);
            break;
        }
        case St::Broken:
            m_state->setText(s.message);
            m_state->setProperty("tone", "error");
            m_repair->setVisible(installer);
            m_existing->setVisible(installer);
            m_remove->setVisible(installer && !s.occtDir.isEmpty()
                                 && QDir::fromNativeSeparators(s.occtDir).contains("/components/occt/", Qt::CaseInsensitive));
            break;
        }
    }
    m_noteLabel->setText(m_note);
    m_noteLabel->setVisible(!m_note.isEmpty());
    m_noteLabel->setProperty("tone", m_noteTone.isEmpty() ? QVariant() : QVariant(m_noteTone));
    Theme::repolish(m_state);
    Theme::repolish(m_noteLabel);
    adjustSize();
}

void StepSupportDialog::startInstall() {
#ifdef MS_COMPONENTS
    if (!m_components) return;
    m_note.clear();
    m_noteTone.clear();
    m_failure.clear();
    m_mode = Mode::Installing;
    m_firstBytes = -1;
    m_clock.start();
    m_stage->setText("Starting…");
    m_bar->setRange(0, 0);
    m_rate->clear();
    refresh();
    if (!m_components->busy()) m_components->install(occtcomponent::kId);
#endif
}

void StepSupportDialog::onProgress(int stage, qint64 done, qint64 total) {
#ifdef MS_COMPONENTS
    using Stage = ComponentManager::Stage;
    if (m_mode != Mode::Installing) { m_mode = Mode::Installing; refresh(); }
    switch (Stage(stage)) {
    case Stage::Downloading: {
        m_stage->setText(total > 0 ? QString("Downloading: %1 of %2").arg(megabytes(done), megabytes(total))
                                   : QString("Downloading: %1").arg(megabytes(done)));
        if (m_firstBytes < 0) { m_firstBytes = done; m_clock.restart(); }
        const double secs = m_clock.elapsed() / 1000.0;
        const double rate = secs > 1 ? double(done - m_firstBytes) / secs : 0;
        if (rate > 0) {
            QString text = megabytes(qint64(rate)) + "/s";
            if (total > done) text += " · " + duration(double(total - done) / rate) + " left";
            m_rate->setText(text);
        }
        break;
    }
    case Stage::Verifying:
        m_stage->setText("Checking the download…");
        m_rate->clear();
        break;
    case Stage::Extracting:
        m_stage->setText("Unpacking…");
        m_rate->clear();
        break;
    case Stage::Checking:
        m_stage->setText("Checking that STEP import loads…");
        break;
    }
    if (total > 0) {
        m_bar->setRange(0, 1000);
        m_bar->setValue(int(1000.0 * double(done) / double(total)));
    } else {
        m_bar->setRange(0, 0);
    }
#else
    Q_UNUSED(stage) Q_UNUSED(done) Q_UNUSED(total)
#endif
}

void StepSupportDialog::onFinished(bool ok, const QString& message) {
    m_noteTone.clear();
    if (ok) {
        m_mode = Mode::Status;
        const StepBackend::Status s = StepBackend::load();
        m_note = s.state == StepBackend::State::Ready && !fromComponents()
                   ? message + " It is used from the next start; until then STEP import keeps using "
                               + s.occtDir + "."
                   : QString();
    } else {
        m_mode = Mode::Failed;
        m_failure = message;
    }
    refresh();
}

void StepSupportDialog::useExisting() {
#ifdef MS_COMPONENTS
    const QString dir = QFileDialog::getExistingDirectory(this, "Folder with OpenCASCADE " + StepBackend::requiredOcctVersion());
    if (dir.isEmpty()) return;
    const StepBackend::Status before = StepBackend::status();
    const StepBackend::Status s = occtcomponent::useExisting(dir);
    if (s.state != StepBackend::State::Ready) {
        QMessageBox::warning(this, "Use an Existing Installation",
                             s.state == StepBackend::State::NotInstalled
                                 ? QString("%1 holds no OpenCASCADE DLLs (TKernel.dll). Choose the folder of an "
                                           "OpenCASCADE %2 installation, or its bin folder.")
                                       .arg(QDir::toNativeSeparators(dir), StepBackend::requiredOcctVersion())
                                 : s.message);
        return;
    }
    m_mode = Mode::Status;
    m_failure.clear();
    m_noteTone.clear();
    if (before.state == StepBackend::State::Ready && before.occtDir != s.occtDir)
        m_note = QString("STEP import will use %1 from the next start.").arg(s.occtDir);
    else
        m_note.clear();
    refresh();
#endif
}

void StepSupportDialog::checkFiles() {
    const StepBackend::Status s = StepBackend::status();
    QString problem;
#ifdef MS_COMPONENTS
    if (m_components && fromComponents()) {
        const ComponentManager::Status cs = m_components->detect(occtcomponent::kId);
        if (cs.state != ComponentManager::State::Installed) problem = cs.message;
    }
#endif
    if (problem.isEmpty()) {
        const StepBackend::Status c = StepBackend::check(StepBackend::binDirsFor(s.occtDir));
        if (c.state != StepBackend::State::Ready) problem = c.message;
    }
    m_note = problem.isEmpty() ? "Every file STEP import needs is there." : problem;
    m_noteTone = problem.isEmpty() ? "ok" : "error";
    refresh();
}

void StepSupportDialog::remove() {
#ifdef MS_COMPONENTS
    if (!m_components) return;
    if (QMessageBox::question(this, "Remove OpenCASCADE",
                              "Remove the OpenCASCADE that MotionStudio installed? STEP import won't work until "
                              "it is installed again.") != QMessageBox::Yes)
        return;
    m_note = m_components->uninstall(occtcomponent::kId);
    m_noteTone.clear();
    refresh();
#endif
}

void StepSupportDialog::reject() {
    if (m_mode == Mode::Installing) {
#ifdef MS_COMPONENTS
        if (QMessageBox::question(this, "Cancel Installation",
                                  "Stop installing OpenCASCADE? A download continues where it stopped next time.")
            != QMessageBox::Yes)
            return;
        if (m_components) m_components->cancel();
#endif
        m_mode = Mode::Status;
    }
    QDialog::reject();
}

bool StepSupportDialog::offerInstall(ComponentManager* components, QWidget* parent) {
    const StepBackend::Status s = StepBackend::load();
    using St = StepBackend::State;
    if (s.state == St::Ready || s.state == St::BuiltIn) return true;
#ifdef MS_COMPONENTS
    if (components && (s.state == St::NotInstalled || s.state == St::Broken)) {
        const qint64 size = downloadSize(components);
        const QString what = s.state == St::NotInstalled
            ? QString("Importing STEP files needs OpenCASCADE, a free CAD kernel (%1 download). "
                      "Download and install it now?").arg(size > 0 ? "about " + megabytes(size) : QString("one"))
            : s.message + "\n\nInstall OpenCASCADE again now?";
        QMessageBox box(QMessageBox::Question, "STEP Import", what, QMessageBox::NoButton, parent);
        QPushButton* go = box.addButton("Install and Import", QMessageBox::AcceptRole);
        box.addButton(QMessageBox::Cancel);
        box.setDefaultButton(go);
        box.exec();
        if (box.clickedButton() != go) return false;
        StepSupportDialog dlg(components, parent);
        connect(components, &ComponentManager::finished, &dlg, [&dlg](bool ok) {
            if (ok && StepBackend::status().state == St::Ready) dlg.accept();
        });
        dlg.startInstall();
        dlg.exec();
        return StepBackend::status().state == St::Ready;
    }
#else
    Q_UNUSED(components)
#endif
    QMessageBox::warning(parent, "STEP Import Unavailable", s.message);
    return false;
}
