#include "ComponentManager.h"
#include "import/StepBackend.h"
#include <QCoreApplication>
#include <QDir>
#include <QDirIterator>
#include <QFileInfo>
#include <QFutureWatcher>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QNetworkAccessManager>
#include <QNetworkProxyFactory>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QSettings>
#include <QSslSocket>
#include <QStandardPaths>
#include <QThread>
#include <QTimer>
#include <QUrl>
#include <QtConcurrent/QtConcurrentRun>
#include <miniz.h>

namespace components {

QString sha256(const QString& path) {
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return {};
    QCryptographicHash h(QCryptographicHash::Sha256);
    h.addData(&f);
    return QString::fromLatin1(h.result().toHex());
}

namespace {

size_t readAt(void* opaque, mz_uint64 offset, void* buffer, size_t n) {
    auto* f = static_cast<QFile*>(opaque);
    if (!f->seek(qint64(offset))) return 0;
    const qint64 got = f->read(static_cast<char*>(buffer), qint64(n));
    return got < 0 ? 0 : size_t(got);
}

size_t writeOut(void* opaque, mz_uint64, const void* buffer, size_t n) {
    auto* f = static_cast<QFile*>(opaque);
    const qint64 put = f->write(static_cast<const char*>(buffer), qint64(n));
    return put < 0 ? 0 : size_t(put);
}

// A relative path that stays inside its folder
bool safeRelative(const QString& rel) {
    if (rel.isEmpty() || rel.startsWith('/') || rel.startsWith('\\') || rel.contains(':')) return false;
    for (const QString& part : QString(rel).replace('\\', '/').split('/'))
        if (part == "..") return false;
    return true;
}

} // namespace

QString unzip(const QString& zipPath, const QString& dir,
              const std::function<QString(const QString&)>& map,
              const std::function<bool(qint64, qint64)>& progress) {
    QFile in(zipPath);
    if (!in.open(QIODevice::ReadOnly)) return QString("Can't open %1: %2").arg(QDir::toNativeSeparators(zipPath), in.errorString());
    mz_zip_archive zip{};
    zip.m_pRead = readAt;
    zip.m_pIO_opaque = &in;
    if (!mz_zip_reader_init(&zip, mz_uint64(in.size()), 0))
        return QString("%1 isn't a zip file, or it is damaged.").arg(QDir::toNativeSeparators(zipPath));
    struct Closer { mz_zip_archive* z; ~Closer() { mz_zip_reader_end(z); } } closer{&zip};

    // What goes where, checked before anything is written
    struct Item { mz_uint index; QString rel; qint64 size; };
    std::vector<Item> items;
    qint64 total = 0;
    const mz_uint count = mz_zip_reader_get_num_files(&zip);
    for (mz_uint i = 0; i < count; ++i) {
        mz_zip_archive_file_stat st;
        if (!mz_zip_reader_file_stat(&zip, i, &st)) return "The zip file is damaged.";
        if (mz_zip_reader_is_file_a_directory(&zip, i)) continue;
        const QString name = QString::fromUtf8(st.m_filename);
        if (!map && !safeRelative(name))
            return QString("The zip file holds an unsafe path (%1); nothing was installed.").arg(name);
        const QString rel = map ? map(name) : name;
        if (rel.isEmpty()) continue;
        if (!safeRelative(rel))
            return QString("The zip file holds an unsafe path (%1); nothing was installed.").arg(name);
        items.push_back({i, rel, qint64(st.m_uncomp_size)});
        total += qint64(st.m_uncomp_size);
    }

    QDir root(dir);
    if (!root.mkpath(".")) return QString("Can't create %1.").arg(QDir::toNativeSeparators(dir));
    qint64 done = 0;
    for (const Item& it : items) {
        const QString out = root.filePath(it.rel);
        if (!QDir().mkpath(QFileInfo(out).path())) return QString("Can't create %1.").arg(QDir::toNativeSeparators(QFileInfo(out).path()));
        QFile f(out);
        if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
            QString why = f.errorString();
            if (QFileInfo(out).absoluteFilePath().size() >= 250)   // MAX_PATH without long-path support
                why += " (the path is too long: choose a folder with a shorter path)";
            return QString("Can't write %1: %2").arg(QDir::toNativeSeparators(out), why);
        }
        if (!mz_zip_reader_extract_to_callback(&zip, it.index, writeOut, &f, 0)) {
            const QString why = f.error() != QFile::NoError ? f.errorString()
                              : QString::fromLatin1(mz_zip_get_error_string(mz_zip_get_last_error(&zip)));
            return QString("Can't unpack %1: %2").arg(it.rel, why);
        }
        f.close();
        done += it.size;
        if (progress && !progress(done, total)) return QStringLiteral("cancelled");
    }
    return {};
}

} // namespace components

// ── ComponentManager ─────────────────────────────────────────────────────────

ComponentManager::ComponentManager(QObject* parent) : QObject(parent) {
    m_root = StepBackend::componentsRoot();
    // Company proxies (and their PAC files) as Windows has them
    QNetworkProxyFactory::setUseSystemConfiguration(true);
    m_net = new QNetworkAccessManager(this);
}

ComponentManager::~ComponentManager() {
    if (m_reply) m_reply->abort();
}

void ComponentManager::add(const Component& c) {
    for (Component& have : m_components)
        if (have.id == c.id) { have = c; return; }
    m_components.push_back(c);
}

const ComponentManager::Component* ComponentManager::component(const QString& id) const {
    for (const Component& c : m_components)
        if (c.id == id) return &c;
    return nullptr;
}

QString ComponentManager::versionDir(const QString& id) const {
    const Component* c = component(id);
    return c ? m_root + "/" + c->id + "/" + c->version : QString();
}

ComponentManager::Status ComponentManager::detect(const QString& id) const {
    Status s;
    const Component* c = component(id);
    if (!c) { s.message = "Unknown component " + id; return s; }
    s.dir = QDir::toNativeSeparators(versionDir(id));
    const QString dir = versionDir(id);
    if (!QFileInfo(dir).isDir()) {
        s.message = QString("%1 %2 isn't installed.").arg(c->title, c->version);
        return s;
    }
    QStringList files = c->requiredFiles;
    QFile mf(dir + "/manifest.json");
    if (!mf.open(QIODevice::ReadOnly)) {
        s.state = State::Broken;
        s.message = QString("The %1 installation in %2 is incomplete (no manifest.json). Repair it.").arg(c->title, s.dir);
        return s;
    }
    for (const QJsonValue& v : QJsonDocument::fromJson(mf.readAll()).object().value("files").toArray())
        files << v.toObject().value("name").toString();
    for (const QString& f : files)
        if (!f.isEmpty() && !QFileInfo::exists(dir + "/" + f)) {
            s.state = State::Broken;
            s.message = QString("%1 is missing from the %2 installation in %3. Repair it.")
                            .arg(QDir::toNativeSeparators(f), c->title, s.dir);
            return s;
        }
    s.state = State::Installed;
    s.message = QString("%1 %2 is installed in %3.").arg(c->title, c->version, s.dir);
    return s;
}

const ComponentManager::Source* ComponentManager::sourceFor(const QString& id) const {
    const Component* c = component(id);
    if (!c) return nullptr;
    for (const Source& s : c->sources)
        if (!s.url.isEmpty()) return &s;
    return nullptr;
}

bool ComponentManager::install(const QString& id) {
    if (busy()) return false;
    const Component* c = component(id);
    const Source* src = sourceFor(id);
    m_job = Job{};
    m_job.id = id;
    if (!c || !src) {
        QTimer::singleShot(0, this, [this, id] { fail(QString("There is no download for %1.").arg(id)); });
        return true;
    }
    m_job.source = *src;
    {   // installing again cancels a removal scheduled for the next start
        QSettings settings("MotionStudio", "MotionStudio");
        QStringList pending = settings.value("components/pendingRemoval").toStringList();
        if (pending.removeAll(versionDir(id)) > 0) {
            if (pending.isEmpty()) settings.remove("components/pendingRemoval");
            else settings.setValue("components/pendingRemoval", pending);
        }
    }
    if (!m_override.value(id).isEmpty()) m_job.source.url = m_override.value(id);
    const QUrl url(m_job.source.url);
    QString name = url.fileName();
    if (name.isEmpty()) name = c->id + "-" + c->version + ".zip";
    const QString dl = m_root + "/" + c->id + "/.download";
    if (!QDir().mkpath(dl)) {
        QTimer::singleShot(0, this, [this, dl] { fail(QString("Can't create %1.").arg(QDir::toNativeSeparators(dl))); });
        return true;
    }
    m_job.filePath = dl + "/" + name;
    m_job.partPath = m_job.filePath + ".part";
    if (QFileInfo::exists(m_job.filePath))   // downloaded before, not installed yet
        QTimer::singleShot(0, this, [this] { verifyAndExtract(); });
    else
        QTimer::singleShot(0, this, [this] { startDownload(); });
    return true;
}

void ComponentManager::startDownload() {
    const QUrl url(m_job.source.url);
    if (url.scheme() == "https" && !QSslSocket::supportsSsl()) {
        fail("Secure downloads (TLS) aren't available in this MotionStudio: its TLS plugin is missing. "
             "Reinstall MotionStudio.");
        return;
    }
    m_job.file = std::make_unique<QFile>(m_job.partPath);
    if (!m_job.file->open(QIODevice::ReadWrite)) {
        fail(QString("Can't write %1: %2").arg(QDir::toNativeSeparators(m_job.partPath), m_job.file->errorString()));
        return;
    }
    // Carry on where an earlier download stopped
    m_job.hash = std::make_unique<QCryptographicHash>(QCryptographicHash::Sha256);
    m_job.resumeFrom = m_job.file->size();
    if (m_job.resumeFrom > 0) {
        m_job.hash->addData(m_job.file.get());
        m_job.file->seek(m_job.resumeFrom);
    }
    QNetworkRequest req(url);
    req.setHeader(QNetworkRequest::UserAgentHeader, "MotionStudio");
    req.setAttribute(QNetworkRequest::RedirectPolicyAttribute, QNetworkRequest::NoLessSafeRedirectPolicy);
    req.setTransferTimeout(60000);
    if (m_job.resumeFrom > 0 && url.scheme().startsWith("http"))
        req.setRawHeader("Range", "bytes=" + QByteArray::number(m_job.resumeFrom) + "-");
    else if (m_job.resumeFrom > 0) {   // file:// and others can't resume
        m_job.file->resize(0);
        m_job.hash->reset();
        m_job.resumeFrom = 0;
    }
    m_reply = m_net->get(req);
    connect(m_reply, &QNetworkReply::readyRead, this, &ComponentManager::onReadyRead);
    connect(m_reply, &QNetworkReply::finished, this, &ComponentManager::onDownloadFinished);
    connect(m_reply, &QNetworkReply::downloadProgress, this, [this](qint64 got, qint64 total) {
        const qint64 all = total > 0 ? m_job.resumeFrom + total : m_job.source.size;
        emit progress(Stage::Downloading, m_job.resumeFrom + got, all);
    });
}

void ComponentManager::onReadyRead() {
    if (!m_reply || !m_job.file) return;
    const int status = m_reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
    if (m_job.resumeFrom > 0 && status == 200) {   // the server sends it all again
        m_job.file->resize(0);
        m_job.file->seek(0);
        m_job.hash->reset();
        m_job.resumeFrom = 0;
    }
    if (status >= 400) return;   // the error page isn't the file
    const QByteArray data = m_reply->readAll();
    if (m_job.file->write(data) != data.size()) {
        const QString why = m_job.file->errorString();
        m_job.file.reset();   // first: abort() emits finished, which then does nothing
        m_reply->abort();
        fail(QString("Can't write %1 (%2). Is the disk full?").arg(QDir::toNativeSeparators(m_job.partPath), why));
        return;
    }
    m_job.hash->addData(data);
}

QString ComponentManager::networkError(QNetworkReply* reply) const {
    const QUrl url = reply->url();
    const int status = reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
    switch (reply->error()) {
        case QNetworkReply::HostNotFoundError:
        case QNetworkReply::TemporaryNetworkFailureError:
        case QNetworkReply::NetworkSessionFailedError:
        case QNetworkReply::ConnectionRefusedError:
        case QNetworkReply::TimeoutError:
        case QNetworkReply::OperationCanceledError:
        case QNetworkReply::RemoteHostClosedError:
            return QString("No connection to %1. Check the network connection (and the proxy settings), "
                           "then try again: the download continues where it stopped.").arg(url.host());
        case QNetworkReply::ProxyAuthenticationRequiredError:
        case QNetworkReply::ProxyConnectionRefusedError:
        case QNetworkReply::ProxyNotFoundError:
            return "The proxy server refuses the download (it may need a password, which MotionStudio can't give). "
                   "Ask your IT department, or use an existing installation.";
        case QNetworkReply::SslHandshakeFailedError:
            return QString("The secure connection to %1 failed (%2).").arg(url.host(), reply->errorString());
        case QNetworkReply::ContentNotFoundError:
            return QString("The download link is out of date (HTTP 404): %1").arg(url.toString());
        default:
            break;
    }
    if (reply->errorString().contains("TLS initialization failed", Qt::CaseInsensitive))
        return "Secure downloads (TLS) aren't available in this MotionStudio: its TLS plugin is missing. Reinstall MotionStudio.";
    if (status >= 400)
        return QString("The server answered HTTP %1 for %2.").arg(status).arg(url.toString());
    return QString("The download failed: %1").arg(reply->errorString());
}

void ComponentManager::onDownloadFinished() {
    QNetworkReply* reply = m_reply;
    if (!reply) return;
    reply->deleteLater();
    m_reply = nullptr;
    if (!m_job.file) return;   // failed while writing
    m_job.file->close();
    if (m_job.cancelled) {
        m_job.file.reset();
        fail("Cancelled. Install again to continue the download where it stopped.");
        return;
    }
    const int status = reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
    if (reply->error() != QNetworkReply::NoError || status >= 400) {
        if (status == 416) QFile::remove(m_job.partPath);   // a stale partial file
        const QString why = networkError(reply);
        m_job.file.reset();
        fail(why);
        return;
    }
    m_job.file.reset();
    QFile::remove(m_job.filePath);
    if (!QFile::rename(m_job.partPath, m_job.filePath)) {
        fail(QString("Can't rename %1.").arg(QDir::toNativeSeparators(m_job.partPath)));
        return;
    }
    verifyAndExtract();
}

void ComponentManager::verifyAndExtract() {
    const Component* c = component(m_job.id);
    if (!c) { fail("Unknown component"); return; }
    emit progress(Stage::Verifying, 0, 0);
    const QString expected = m_job.source.sha256.toLower();
    const QString filePath = m_job.filePath;
    const QString target = this->versionDir(m_job.id);
    const QString tmp = target + ".tmp";
    const QString old = target + ".old";
    const Source source = m_job.source;
    const QStringList required = c->requiredFiles;
    const QString hashed = m_job.hash ? QString::fromLatin1(m_job.hash->result().toHex()) : QString();
    const QString title = c->title, version = c->version;
    QPointer<ComponentManager> self(this);

    auto* watcher = new QFutureWatcher<QString>(this);
    connect(watcher, &QFutureWatcher<QString>::finished, this, [this, watcher, c] {
        const QString error = watcher->result();
        watcher->deleteLater();
        if (!error.isEmpty()) { fail(error); return; }
        emit progress(Stage::Checking, 0, 0);
        const QString dir = versionDir(m_job.id);
        const QString problem = c->check ? c->check(dir) : QString();
        QFile::remove(m_job.filePath);
        if (!problem.isEmpty()) {   // a folder that doesn't work isn't installed
            QDir(dir).removeRecursively();
            fail(problem);
            return;
        }
        // The folder it replaced keeps DLLs that are loaded (a repair while in use): delete it next time
        if (QFileInfo(dir + ".old").isDir()) removeAtNextStart(dir + ".old");
        succeed(QString("%1 %2 is installed in %3.").arg(c->title, c->version, QDir::toNativeSeparators(dir)));
    });
    watcher->setFuture(QtConcurrent::run([=]() -> QString {
        // Verifying
        const QString got = hashed.isEmpty() ? components::sha256(filePath) : hashed;
        if (expected.isEmpty() || got != expected) {
            QFile::remove(filePath);
            return QString("The download is damaged (its SHA-256 doesn't match), so it was deleted. Try again.");
        }
        // Extracting, into a folder that only counts once it is renamed
        QDir(tmp).removeRecursively();
        auto report = [self](qint64 done, qint64 total) {
            if (!self) return false;
            QMetaObject::invokeMethod(self, [self, done, total] {
                if (self) emit self->progress(Stage::Extracting, done, total);
            }, Qt::QueuedConnection);
            return true;
        };
        const QString unzipError = components::unzip(filePath, tmp, source.map, report);
        if (!unzipError.isEmpty()) { QDir(tmp).removeRecursively(); return unzipError; }

        QJsonObject manifest;
        if (source.map) {
            // From someone else's zip: write the manifest for what was taken
            QJsonArray files;
            QDirIterator it(tmp, QDir::Files, QDirIterator::Subdirectories);
            while (it.hasNext()) {
                const QString f = it.next();
                files.append(QJsonObject{{"name", QDir(tmp).relativeFilePath(f)},
                                         {"size", double(QFileInfo(f).size())},
                                         {"sha256", components::sha256(f)}});
            }
            manifest = QJsonObject{{"component", QFileInfo(target).dir().dirName()}, {"version", version},
                                   {"arch", "x64"}, {"files", files}};
            QFile mf(tmp + "/manifest.json");
            if (!mf.open(QIODevice::WriteOnly)) { QDir(tmp).removeRecursively(); return QString("Can't write %1.").arg(QDir::toNativeSeparators(mf.fileName())); }
            mf.write(QJsonDocument(manifest).toJson());
        } else {
            // A pack: every file as its manifest says
            QFile mf(tmp + "/manifest.json");
            if (!mf.open(QIODevice::ReadOnly)) { QDir(tmp).removeRecursively(); return "The download has no manifest.json."; }
            manifest = QJsonDocument::fromJson(mf.readAll()).object();
            if (manifest.value("version").toString() != version) {
                QDir(tmp).removeRecursively();
                return QString("The download holds %1 %2, not %3.").arg(title, manifest.value("version").toString(), version);
            }
            for (const QJsonValue& v : manifest.value("files").toArray()) {
                const QJsonObject o = v.toObject();
                const QString f = tmp + "/" + o.value("name").toString();
                if (components::sha256(f) != o.value("sha256").toString().toLower()) {
                    QDir(tmp).removeRecursively();
                    return QString("%1 in the download is damaged. Try again.").arg(o.value("name").toString());
                }
            }
        }
        for (const QString& r : required)
            if (!QFileInfo::exists(tmp + "/" + r)) {
                QDir(tmp).removeRecursively();
                return QString("The download has no %1.").arg(r);
            }
        QFile inst(tmp + "/installed.json");
        if (inst.open(QIODevice::WriteOnly))
            inst.write(QJsonDocument(QJsonObject{{"version", version},
                                                 {"date", QDateTime::currentDateTimeUtc().toString(Qt::ISODate)},
                                                 {"source", source.url}}).toJson());
        inst.close();

        // Swap in; antivirus scanners hold fresh DLLs for a moment
        QDir(old).removeRecursively();
        auto renameRetrying = [](const QString& from, const QString& to) {
            for (int i = 0; i < 20; ++i) {
                if (QDir().rename(from, to)) return true;
                QThread::msleep(250);
            }
            return false;
        };
        if (QFileInfo(target).isDir() && !renameRetrying(target, old)) {
            QDir(tmp).removeRecursively();
            return QString("%1 is in use. Restart MotionStudio and try again.").arg(QDir::toNativeSeparators(target));
        }
        if (!renameRetrying(tmp, target)) {
            QDir(tmp).removeRecursively();
            return QString("Can't rename %1 (access denied, or an antivirus program holds it). Try again.")
                       .arg(QDir::toNativeSeparators(tmp));
        }
        QDir(old).removeRecursively();
        return QString();
    }));
}

void ComponentManager::cancel() {
    if (!busy()) return;
    m_job.cancelled = true;
    if (m_reply) m_reply->abort();
}

void ComponentManager::fail(const QString& message) {
    m_job = Job{};
    emit finished(false, message);
}

void ComponentManager::succeed(const QString& message) {
    m_job = Job{};
    emit finished(true, message);
}

QString ComponentManager::uninstall(const QString& id) {
    const Component* c = component(id);
    if (!c) return "Unknown component " + id;
    const QString dir = versionDir(id);
    if (!QFileInfo(dir).isDir()) return QString("%1 isn't installed.").arg(c->title);
    if (c->inUse && c->inUse()) {
        removeAtNextStart(dir);
        return QString("%1 is in use; it will be removed when MotionStudio next starts.").arg(c->title);
    }
    if (!QDir(dir).removeRecursively())
        return QString("Some files in %1 couldn't be deleted.").arg(QDir::toNativeSeparators(dir));
    return QString("%1 %2 was removed.").arg(c->title, c->version);
}

void ComponentManager::removeAtNextStart(const QString& dir) {
    QSettings settings("MotionStudio", "MotionStudio");
    QStringList pending = settings.value("components/pendingRemoval").toStringList();
    if (!pending.contains(dir)) pending << dir;
    settings.setValue("components/pendingRemoval", pending);
}

void ComponentManager::removePending() {
    QSettings settings("MotionStudio", "MotionStudio");
    const QStringList pending = settings.value("components/pendingRemoval").toStringList();
    if (pending.isEmpty()) return;
    QStringList left;
    const QString root = QDir(m_root).absolutePath();
    for (const QString& dir : pending) {
        if (!QDir(dir).absolutePath().startsWith(root + "/", Qt::CaseInsensitive)) continue;   // only our own
        if (!QDir(dir).removeRecursively()) left << dir;
    }
    if (left.isEmpty()) settings.remove("components/pendingRemoval");
    else settings.setValue("components/pendingRemoval", left);
}
