#include "StepBackend.h"
#include <QCoreApplication>
#include <QDir>
#include <QFileInfo>
#include <QSettings>
#include <QStandardPaths>
#include <algorithm>
#include <mutex>

#if defined(MS_STEP_BUILTIN)
#include "occt/StepOcct.h"
#endif

#if defined(MS_STEP_PLUGIN)
#include "occt/StepOcct.h"
#include <QFile>
#include <QSet>
#include <windows.h>
#endif

namespace StepBackend {

namespace {

std::mutex s_mutex;
bool       s_tried = false;
Status     s_status;
QString    s_first;   // setFirstDir (motionstudio-server --occt)
#if defined(MS_STEP_PLUGIN)
const MsStepPlugin* s_plugin = nullptr;
#endif

} // namespace

QString requiredOcctVersion() {
#if defined(MS_STEP_BUILTIN)
    return QString::fromLatin1(StepOcct::occtVersion());
#elif defined(MS_STEP_PLUGIN)
    return QStringLiteral(MS_OCCT_VERSION);
#else
    return {};
#endif
}

QStringList binDirsFor(const QString& root) {
    if (root.isEmpty()) return {};
    const QDir d(root);
    auto hasKernel = [](const QString& dir) {
        return QFileInfo::exists(dir + "/TKernel.dll") || QFileInfo::exists(dir + "/libTKernel.so");
    };
    if (hasKernel(d.absolutePath())) {
        // A bin folder itself; an official release's has its third-party
        // DLLs next to it (…/opencascade-x/win64/vc14/bin → …/3rdparty-vc14-64)
        QStringList dirs{d.absolutePath()};
        QDir up(d.absolutePath());
        for (int i = 0; i < 4 && up.cdUp(); ++i) {
            const QStringList third = up.entryList({"3rdparty-*"}, QDir::Dirs);
            if (third.isEmpty()) continue;
            for (const QString& t : third) {
                const QDir td(up.filePath(t));
                for (const QString& lib : td.entryList(QDir::Dirs | QDir::NoDotAndDotDot))
                    for (const QString& sub : {QStringLiteral("bin"), QStringLiteral("bin/win64")}) {
                        const QString b = td.filePath(lib + "/" + sub);
                        if (!QDir(b).entryList({"*.dll"}, QDir::Files).isEmpty()) dirs << b;
                    }
            }
            break;
        }
        return dirs;
    }
    for (const QString& sub : {QStringLiteral("bin"), QStringLiteral("win64/vc14/bin")})
        if (hasKernel(d.filePath(sub))) return binDirsFor(d.filePath(sub));
    // The folder the release zip was extracted into
    for (const QString& occt : d.entryList({"opencascade-*"}, QDir::Dirs)) {
        const QStringList dirs = binDirsFor(d.filePath(occt));
        if (!dirs.isEmpty()) return dirs;
    }
    return {};
}

#if defined(MS_STEP_PLUGIN)

namespace {

QString pluginPath() {
    return QCoreApplication::applicationDirPath() + "/MotionStudioStep.dll";
}

QString fileVersion(const QString& path) {
    const std::wstring w = QDir::toNativeSeparators(path).toStdWString();
    DWORD handle = 0;
    const DWORD size = GetFileVersionInfoSizeW(w.c_str(), &handle);
    if (!size) return {};
    QByteArray data(int(size), 0);
    if (!GetFileVersionInfoW(w.c_str(), 0, size, data.data())) return {};
    VS_FIXEDFILEINFO* info = nullptr;
    UINT len = 0;
    if (!VerQueryValueW(data.data(), L"\\", reinterpret_cast<void**>(&info), &len) || !info) return {};
    return QString("%1.%2.%3").arg(HIWORD(info->dwFileVersionMS)).arg(LOWORD(info->dwFileVersionMS))
                              .arg(HIWORD(info->dwFileVersionLS));
}

// The DLL names a PE file imports (its import directory), read from the file
QStringList peImports(const QString& path) {
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return {};
    const QByteArray b = f.readAll();
    auto u16 = [&](qsizetype o) { return o + 2 <= b.size() ? quint16(uchar(b[o]) | uchar(b[o + 1]) << 8) : 0; };
    auto u32 = [&](qsizetype o) {
        return o + 4 <= b.size() ? quint32(uchar(b[o]) | uchar(b[o + 1]) << 8 | uchar(b[o + 2]) << 16 | quint32(uchar(b[o + 3])) << 24) : 0u;
    };
    const quint32 pe = u32(0x3c);
    if (pe + 24 > quint32(b.size()) || u32(pe) != 0x00004550) return {};
    const quint16 sections = u16(pe + 6), optSize = u16(pe + 20);
    const qsizetype opt = pe + 24;
    const bool pe32plus = u16(opt) == 0x20b;
    const quint32 importRva = u32(opt + (pe32plus ? 120 : 104));
    const qsizetype secTable = opt + optSize;
    auto toOffset = [&](quint32 rva) -> qsizetype {
        for (int i = 0; i < sections; ++i) {
            const qsizetype s = secTable + i * 40;
            const quint32 va = u32(s + 12), vsize = std::max(u32(s + 8), u32(s + 16)), raw = u32(s + 20);
            if (rva >= va && rva < va + vsize) return qsizetype(raw) + (rva - va);
        }
        return -1;
    };
    QStringList names;
    for (qsizetype d = toOffset(importRva); d >= 0 && d + 20 <= b.size(); d += 20) {
        const quint32 nameRva = u32(d + 12);
        if (!nameRva) break;
        const qsizetype n = toOffset(nameRva);
        if (n < 0) break;
        names << QString::fromLatin1(b.constData() + n, qsizetype(qstrnlen(b.constData() + n, size_t(b.size() - n))));
    }
    return names;
}

// The first DLL the plugin needs, directly or through OCCT, that is in none
// of `dirs`, the exe's folder, the loaded modules or the system folder
QString missingDependency(const QString& start, const QStringList& dirs) {
    wchar_t sys[MAX_PATH];
    const QString system = GetSystemDirectoryW(sys, MAX_PATH) ? QString::fromWCharArray(sys) : QString();
    QStringList where = dirs;
    where << QCoreApplication::applicationDirPath();
    QSet<QString> seen;
    QStringList todo{start};
    while (!todo.isEmpty()) {
        const QString file = todo.takeFirst();
        for (const QString& name : peImports(file)) {
            const QString key = name.toLower();
            if (seen.contains(key) || key.startsWith("api-ms-") || key.startsWith("ext-ms-")) continue;
            seen.insert(key);
            QString found;
            for (const QString& dir : where)
                if (QFileInfo::exists(dir + "/" + name)) { found = dir + "/" + name; break; }
            if (!found.isEmpty()) {
                // Only OCCT's own and third-party DLLs are followed further
                if (!found.startsWith(QCoreApplication::applicationDirPath(), Qt::CaseInsensitive)) todo << found;
                continue;
            }
            // Qt and the C++ runtime are loaded already; OCCT's own toolkits
            // must come from the OCCT folder
            if (!key.startsWith("tk") && GetModuleHandleW(reinterpret_cast<const wchar_t*>(name.utf16()))) continue;
            if (!system.isEmpty() && QFileInfo::exists(system + "/" + name)) continue;
            return name;
        }
    }
    return {};
}

QStringList searchDirs(QString* origin) {
    QStringList dirs;
    if (!s_first.isEmpty()) {   // given on the command line: that or nothing
        *origin = s_first;
        return binDirsFor(s_first);
    }
    const QString chosen = QSettings("MotionStudio", "MotionStudio").value("occt/dir").toString();
    if (!chosen.isEmpty() && !(dirs = binDirsFor(chosen)).isEmpty()) { *origin = chosen; return dirs; }
    const QString bundled = QCoreApplication::applicationDirPath() + "/occt";
    if (!(dirs = binDirsFor(bundled)).isEmpty()) { *origin = bundled; return dirs; }
    const QString component = componentsRoot() + "/occt/" + QStringLiteral(MS_OCCT_VERSION);
    if (!(dirs = binDirsFor(component)).isEmpty()) { *origin = component; return dirs; }
#ifdef MS_DEV_OCCT_BIN
    if (qEnvironmentVariable("MS_NO_DEV_OCCT") != "1") {
        for (const QString& d : QStringLiteral(MS_DEV_OCCT_BIN).split('|', Qt::SkipEmptyParts))
            if (QFileInfo::exists(d)) dirs << d;
        if (!dirs.isEmpty() && binDirsFor(dirs.first()).size() > 0) { *origin = dirs.first(); return dirs; }
        dirs.clear();
    }
#endif
    return {};
}

QString winError(DWORD code) {
    wchar_t* text = nullptr;
    FormatMessageW(FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS,
                   nullptr, code, 0, reinterpret_cast<wchar_t*>(&text), 0, nullptr);
    const QString s = text ? QString::fromWCharArray(text).trimmed() : QString("error %1").arg(code);
    LocalFree(text);
    return s;
}

Status broken(const QString& dir, const QString& message) {
    Status s;
    s.state = State::Broken;
    s.occtDir = QDir::toNativeSeparators(dir);
    s.occtVersion = requiredOcctVersion();
    s.message = message;
    return s;
}

Status checkLocked(const QStringList& dirs) {
    Status s;
    s.occtVersion = requiredOcctVersion();
    if (dirs.isEmpty() || !QFileInfo::exists(dirs.first() + "/TKernel.dll")) {
        s.state = State::NotInstalled;
        s.message = QString("STEP import needs OpenCASCADE %1, which isn't installed.").arg(s.occtVersion);
        return s;
    }
    const QString dir = dirs.first();
    if (!QFileInfo::exists(pluginPath()))
        return broken(dir, "MotionStudioStep.dll is missing from the program folder. Reinstall MotionStudio.");
    const QString have = fileVersion(dir + "/TKernel.dll");
    if (!have.isEmpty() && have != s.occtVersion)
        return broken(dir, QString("OpenCASCADE %1 is in %2, but this MotionStudio needs %3.")
                               .arg(have, QDir::toNativeSeparators(dir), s.occtVersion));
    const QString missing = missingDependency(pluginPath(), dirs);
    if (!missing.isEmpty())
        return broken(dir, QString("%1 is missing from the OpenCASCADE installation in %2.")
                               .arg(missing, QDir::toNativeSeparators(dir)));
    s.state = State::Ready;
    s.occtDir = QDir::toNativeSeparators(dir);
    return s;
}

Status loadLocked() {
    if (s_plugin) return s_status;
    QString origin;
    const QStringList dirs = searchDirs(&origin);
    Status s = checkLocked(dirs);
    if (s.state != State::Ready) return s;
    const QString dir = dirs.first();

    // The OCCT folders join the search for this load only: the process's
    // own DLL search (Qt's plugins, PATH in dev builds) stays as it was
    std::vector<DLL_DIRECTORY_COOKIE> cookies;
    for (const QString& d : dirs)
        if (DLL_DIRECTORY_COOKIE c = AddDllDirectory(reinterpret_cast<const wchar_t*>(QDir::toNativeSeparators(d).utf16())))
            cookies.push_back(c);
    const UINT oldMode = SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOOPENFILEERRORBOX);
    HMODULE module = LoadLibraryExW(reinterpret_cast<const wchar_t*>(QDir::toNativeSeparators(pluginPath()).utf16()), nullptr,
                                    LOAD_LIBRARY_SEARCH_DEFAULT_DIRS | LOAD_LIBRARY_SEARCH_USER_DIRS | LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR);
    const DWORD error = module ? 0 : GetLastError();
    SetErrorMode(oldMode);
    if (!module) {
        for (DLL_DIRECTORY_COOKIE c : cookies) RemoveDllDirectory(c);
        if (error == ERROR_MOD_NOT_FOUND) {
            const QString missing = missingDependency(pluginPath(), dirs);
            return broken(dir, QString("%1 could not be found for OpenCASCADE in %2.")
                                   .arg(missing.isEmpty() ? QString("A DLL") : missing, QDir::toNativeSeparators(dir)));
        }
        if (error == ERROR_PROC_NOT_FOUND)
            return broken(dir, QString("OpenCASCADE version mismatch: the DLLs in %1 aren't the %2 this MotionStudio needs.")
                                   .arg(QDir::toNativeSeparators(dir), requiredOcctVersion()));
        return broken(dir, QString("STEP import could not be loaded: %1").arg(winError(error)));
    }
    // Kept for the rest of the run: OCCT and the plugin stay loaded, so the
    // directories stay added
    auto entry = reinterpret_cast<MsStepPluginEntry>(reinterpret_cast<void*>(GetProcAddress(module, "msStepPlugin")));
    const MsStepPlugin* plugin = entry ? entry() : nullptr;
    if (!plugin || plugin->abi != kMsStepPluginAbi) {
        FreeLibrary(module);
        for (DLL_DIRECTORY_COOKIE c : cookies) RemoveDllDirectory(c);
        return broken(dir, "MotionStudioStep.dll doesn't belong to this MotionStudio. Reinstall MotionStudio.");
    }
    if (QString::fromLatin1(plugin->occtVersion) != requiredOcctVersion()) {
        FreeLibrary(module);
        for (DLL_DIRECTORY_COOKIE c : cookies) RemoveDllDirectory(c);
        return broken(dir, "MotionStudioStep.dll was built for another OpenCASCADE. Reinstall MotionStudio.");
    }
    s_plugin = plugin;
    s.occtVersion = QString::fromLatin1(plugin->occtVersion);
    s.message = QString("OpenCASCADE %1 from %2").arg(s.occtVersion, QDir::toNativeSeparators(dir));
    return s;
}

} // namespace

Status check(const QStringList& dirs) {
    std::lock_guard<std::mutex> lock(s_mutex);
    return checkLocked(dirs);
}

Status load() {
    std::lock_guard<std::mutex> lock(s_mutex);
    s_tried = true;
    s_status = loadLocked();
    return s_status;
}

Status status() {
    {
        std::lock_guard<std::mutex> lock(s_mutex);
        if (s_tried) return s_status;
    }
    return load();
}

bool importFile(const QString& path, StepImporter::Part& rootOut, QString& errorOut,
                const StepImporter::ProgressFn& progress) {
    const Status s = status();
    if (s.state != State::Ready) {
        errorOut = s.message;
        return false;
    }
    return s_plugin->importFile(path, rootOut, errorOut, progress);
}

#else // compiled in, or no STEP import at all

namespace {

Status makeStatus() {
    Status s;
#if defined(MS_STEP_BUILTIN)
    s.state = State::BuiltIn;
    s.occtVersion = requiredOcctVersion();
    s.message = QString("OpenCASCADE %1, built in").arg(s.occtVersion);
#else
    s.state = State::NoPlugin;
    s.message = "STEP import is unavailable: MotionStudio was built without OpenCASCADE. "
                "Install the libocct-*-dev packages and rebuild.";
#endif
    return s;
}

} // namespace

Status check(const QStringList&) { return makeStatus(); }
Status load() { return makeStatus(); }
Status status() { return makeStatus(); }

bool importFile(const QString& path, StepImporter::Part& rootOut, QString& errorOut,
                const StepImporter::ProgressFn& progress) {
#if defined(MS_STEP_BUILTIN)
    return StepOcct::importFile(path, rootOut, errorOut, progress);
#else
    Q_UNUSED(path); Q_UNUSED(rootOut); Q_UNUSED(progress);
    errorOut = makeStatus().message;
    return false;
#endif
}

#endif

void setFirstDir(const QString& dir) {
    std::lock_guard<std::mutex> lock(s_mutex);
    s_first = dir;
}

QString componentsRoot() {
    // Not AppLocalDataLocation: motionstudio-server has another application name
    return QStandardPaths::writableLocation(QStandardPaths::GenericDataLocation) + "/MotionStudio/components";
}

bool available() {
    const State s = status().state;
    return s == State::BuiltIn || s == State::Ready;
}

} // namespace StepBackend
