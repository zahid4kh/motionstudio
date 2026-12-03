#include "OcctComponent.h"
#include "StepBackend.h"
#include <OcctRuntime.h>
#include <QDir>
#include <QRegularExpression>
#include <QSet>
#include <QSettings>

namespace occtcomponent {

namespace {

const QSet<QString>& runtimeDlls() {
    static const QSet<QString> dlls = [] {
        QSet<QString> s;
        for (const char* d : occtruntime::kDlls) s.insert(QString::fromLatin1(d).toLower());
        return s;
    }();
    return dlls;
}

} // namespace

QString mapOfficialEntry(const QString& entry) {
    const QString e = QString(entry).replace('\\', '/');
    const QStringList parts = e.split('/', Qt::SkipEmptyParts);
    if (parts.size() < 2) return {};
    const QString file = parts.last();
    const QString lower = file.toLower();

    // DLLs: opencascade-*/win64/vc14/bin/X.dll, 3rdparty-*/<lib>/bin[/win64]/X.dll
    if (lower.endsWith(".dll")) {
        if (!runtimeDlls().contains(lower)) return {};
        const QString dir = parts.at(parts.size() - 2).toLower();
        const QString up = parts.size() >= 3 ? parts.at(parts.size() - 3).toLower() : QString();
        if (dir == "bin" || (dir == "win64" && up == "bin")) return "bin/" + file;
        return {};
    }
    // Licence texts, under the library they belong to
    static const QRegularExpression licence("^(licen[cs]e.*|copying.*|.*_lgpl_.*|occt_lgpl_exception.*|gplv\\d.*)\\.txt$",
                                            QRegularExpression::CaseInsensitiveOption);
    if (!licence.match(file).hasMatch()) return {};
    if (parts.size() == 2 && parts.first().startsWith("opencascade-", Qt::CaseInsensitive))
        return "licenses/opencascade/" + file;
    if (parts.size() == 3 && parts.first().startsWith("3rdparty-", Qt::CaseInsensitive))
        return "licenses/" + parts.at(1) + "/" + file;
    return {};
}

StepBackend::Status useExisting(const QString& dir) {
    const StepBackend::Status s = StepBackend::check(StepBackend::binDirsFor(dir));
    if (s.state == StepBackend::State::Ready)
        QSettings("MotionStudio", "MotionStudio").setValue("occt/dir", QDir::fromNativeSeparators(dir));
    return s;
}

ComponentManager::Component make() {
    ComponentManager::Component c;
    c.id = kId;
    c.title = "OpenCASCADE";
    c.version = occtruntime::kVersion;

    ComponentManager::Source pack;
    pack.url = occtruntime::kPackUrl;
    pack.sha256 = occtruntime::kPackSha256;
    pack.size = occtruntime::kPackSize;
    if (!pack.url.isEmpty()) c.sources << pack;

    ComponentManager::Source zip;
    zip.url = occtruntime::kZipUrl;
    zip.sha256 = occtruntime::kZipSha256;
    zip.size = occtruntime::kZipSize;
    zip.map = mapOfficialEntry;
    c.sources << zip;

    for (const char* d : occtruntime::kDlls) c.requiredFiles << QString("bin/") + d;

    c.check = [](const QString& dir) -> QString {
        const StepBackend::Status s = StepBackend::check(StepBackend::binDirsFor(dir));
        return s.state == StepBackend::State::Ready ? QString() : s.message;
    };
    // Loaded DLLs can't be deleted: in use once STEP import came from this folder
    c.inUse = [] {
        const StepBackend::Status s = StepBackend::status();
        if (s.state != StepBackend::State::Ready) return false;
        const QString mine = QDir::cleanPath(QDir::fromNativeSeparators(s.occtDir)).toLower();
        return mine.contains("/components/occt/");
    };
    return c;
}

} // namespace occtcomponent
