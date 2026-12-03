#pragma once
#include <QDateTime>
#include <QElapsedTimer>
#include <QFile>
#include <QObject>
#include <QPointer>
#include <QCryptographicHash>
#include <QStringList>
#include <functional>
#include <memory>

class QNetworkAccessManager;
class QNetworkReply;

// Installs optional components (OpenCASCADE for STEP import, ffmpeg for video export)
// into the user's folder from inside the app, so end users never need an
// external tool: download (resumable, proxy-aware) → SHA-256 → unzip into
// <version>.tmp → rename to <version> (a half-extracted folder never counts)
// → check. One install at a time. Windows only (MS_COMPONENTS).
class ComponentManager : public QObject {
    Q_OBJECT
public:
    // Where a component can come from, preferred first
    struct Source {
        QString url;
        QString sha256;      // of the downloaded file, lower-case hex
        qint64  size = 0;    // bytes, for the dialog ("about 250 MB"); 0 = unknown
        // Zip entry → path in the component folder, empty to skip. Unset: the
        // zip is the component's own layout (with a manifest.json).
        std::function<QString(const QString& entry)> map;
    };
    struct Component {
        QString id;              // folder name: "occt"
        QString title;           // "OpenCASCADE"
        QString version;         // "7.9.3"
        QList<Source> sources;   // entries with an empty url are skipped
        QStringList requiredFiles;   // relative to the version folder, e.g. "bin/TKernel.dll"
        // After installing: an empty string if the component works, else why not
        std::function<QString(const QString& dir)> check;
        // Whether the component's files are in use (loaded DLLs can't be deleted)
        std::function<bool()> inUse;
    };

    enum class State { NotInstalled, Installed, Broken };
    struct Status {
        State   state = State::NotInstalled;
        QString dir;        // the version folder
        QString message;
    };

    enum class Stage { Downloading, Verifying, Extracting, Checking };

    explicit ComponentManager(QObject* parent = nullptr);
    ~ComponentManager() override;

    void add(const Component& c);
    const Component* component(const QString& id) const;
    // Base folder (default StepBackend::componentsRoot()); tests set their own
    void setRoot(const QString& root) { m_root = root; }
    QString root() const { return m_root; }
    QString versionDir(const QString& id) const;

    // Installed (manifest.json and every file it and requiredFiles list
    // exist), Broken (a file is missing) or NotInstalled. Doesn't hash.
    Status detect(const QString& id) const;
    // Which source install() would use (an occt/downloadUrl-style override
    // keeps the hash): the first with a URL
    const Source* sourceFor(const QString& id) const;
    void setUrlOverride(const QString& id, const QString& url) { m_override[id] = url; }

    // Starts an install; progress() and finished() follow. False if one runs.
    bool install(const QString& id);
    bool busy() const { return !m_job.id.isEmpty(); }
    void cancel();
    // Deletes the installed version, or (files in use) schedules it for the
    // next start; returns what happened, for people
    QString uninstall(const QString& id);
    // Deletes what uninstall() scheduled; call at start, before loading
    void removePending();
    // Puts a folder of ours on the list removePending() deletes
    static void removeAtNextStart(const QString& dir);

signals:
    void progress(ComponentManager::Stage stage, qint64 done, qint64 total);
    void finished(bool ok, const QString& message);

private:
    struct Job {
        QString id;
        Source  source;
        QString partPath, filePath;
        qint64  resumeFrom = 0;
        bool    cancelled = false;
        std::unique_ptr<QFile> file;
        std::unique_ptr<QCryptographicHash> hash;
    };
    void startDownload();
    void onReadyRead();
    void onDownloadFinished();
    void verifyAndExtract();
    void fail(const QString& message);
    void succeed(const QString& message);
    QString networkError(QNetworkReply* reply) const;

    QString m_root;
    QList<Component> m_components;
    QHash<QString, QString> m_override;
    QNetworkAccessManager* m_net = nullptr;
    QPointer<QNetworkReply> m_reply;
    Job m_job;
};

namespace components {
// Unzips `zip` into `dir` (created), mapping entry names with `map` (unset:
// as they are). Refuses entries that would land outside `dir` ("zip slip").
// Returns an empty string, or what went wrong.
QString unzip(const QString& zip, const QString& dir,
              const std::function<QString(const QString&)>& map,
              const std::function<bool(qint64 done, qint64 total)>& progress = {});
QString sha256(const QString& file);
} // namespace components
