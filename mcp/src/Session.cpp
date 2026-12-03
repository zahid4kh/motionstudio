#include "Session.h"
#include "McpServer.h"
#include "TcpBackend.h"
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFileInfo>
#include <QStandardPaths>
#include <QTcpServer>
#include <QTimer>

namespace mcp {

using namespace schema;

namespace {
#ifdef Q_OS_WIN
const QString kExe = ".exe";
#else
const QString kExe;
#endif

quint16 freePort() {
    QTcpServer probe;
    if (!probe.listen(QHostAddress::LocalHost, 0)) return 0;
    const quint16 p = probe.serverPort();
    probe.close();
    return p;
}
} // namespace

Session::Session(McpServer* server, TcpBackend* backend, Options options, QObject* parent)
    : QObject(parent), m_server(server), m_backend(backend), m_opt(std::move(options)) {}

Session::~Session() {
    if (m_headless) {
        m_headless->disconnect(this);
        m_headless->kill();
        m_headless->waitForFinished(2000);
    }
}

QString Session::findProgram(const QString& explicitPath, const QString& baseName) const {
    if (!explicitPath.isEmpty()) return explicitPath;
    const QString here = QCoreApplication::applicationDirPath();
    // Installed side by side, or in the build tree (build/mcp/motionstudio-mcp → build/)
    for (const QString& dir : {here, here + "/..", here + "/../bin"}) {
        const QString p = QDir(dir).absoluteFilePath(baseName + kExe);
        if (QFileInfo(p).isExecutable() && !QFileInfo(p).isDir()) return QDir::cleanPath(p);
    }
    return QStandardPaths::findExecutable(baseName);
}

QString Session::appProgram() const {
    QString p = findProgram(m_opt.appPath, "MotionStudio");
    if (p.isEmpty()) p = QStandardPaths::findExecutable("motionstd");   // the Debian packages' launcher
    return p;
}
QString Session::serverProgram() const { return findProgram(m_opt.serverPath, "motionstudio-server"); }
bool Session::headlessRunning() const { return m_headless && m_headless->state() == QProcess::Running; }

std::vector<Tool> Session::tools() {
    auto bind = [this](void (Session::*f)(std::shared_ptr<ToolCall>)) {
        QPointer<Session> self = this;
        return [self, f](std::shared_ptr<ToolCall> c) {
            if (self) (self.data()->*f)(c);
            else c->fail("the session is gone");
        };
    };
    return {
        T("studio_status").set("session").readOnly().run(bind(&Session::status))
            .title("Is MotionStudio there?")
            .desc("Where these tools are connected (the MotionStudio app, or a headless engine this server started), whether it "
                  "answers, and if so: version, app window or not, the open project, the simulation's state, what the scene holds. "
                  "Call it first."),
        T("studio_connect").set("session").run(bind(&Session::connectTo))
            .title("Connect to another MotionStudio")
            .desc("Points the tools at a MotionStudio robot API on another port or computer (Tools › Robot API in the app; "
                  "default 127.0.0.1:5800).")
            .arg("host", str("Default 127.0.0.1."))
            .arg("port", integer("Default 5800.")),
        T("studio_launch_app").set("session").openWorld().timeout(90).run(bind(&Session::launchApp))
            .title("Open the MotionStudio app")
            .desc("Starts the MotionStudio app window (optionally with a project) and connects to it once its robot API answers. "
                  "Use it when studio_status says nothing is running and the user wants to watch. If the app is already open, it "
                  "only connects.")
            .arg("project", str("Absolute path of a .mstudio project to open.")),
        T("studio_start_headless").set("session").timeout(60).run(bind(&Session::startHeadless))
            .title("Start a headless engine")
            .desc("Starts motionstudio-server (the simulation without a window) on a free port and connects the tools to it: for "
                  "batch work, tests and CI, when no one needs to watch. Loads a project, builds a robot or humanoid preset, or "
                  "starts empty. Screenshots, the camera and undo need the app. Stops the previous headless engine.")
            .arg("project", str("Absolute path of a .mstudio project."))
            .arg("robotPreset", str("Build a Robot Builder preset instead: an exact preset name, or part of one (the first "
                                    "match wins: \"6-axis\", \"SCARA\", \"palletizer\", \"cobot\"). An unknown name fails with the list."))
            .arg("humanoidPreset", str("Build a Humanoid Builder preset instead: a name or part of one (\"Full-size\" …)."))
            .arg("speed", num("Simulation speed factor 0.05 … 20 (default 1)."))
            .arg("opcua", boolean("Also serve OPC UA (port 4840).")),
        T("studio_stop_headless").set("session").destructive().run(bind(&Session::stopHeadless))
            .title("Stop the headless engine")
            .desc("Stops the motionstudio-server this server started (unsaved changes in it are lost) and points the tools back at "
                  "the app's address."),
    };
}

void Session::waitUntilAnswering(int seconds, std::function<void(bool)> then) {
    const qint64 until = QDateTime::currentMSecsSinceEpoch() + qint64(seconds) * 1000;
    auto attempt = std::make_shared<std::function<void()>>();
    QPointer<Session> self = this;
    *attempt = [self, until, then, attempt] {
        if (!self) return then(false);
        self->m_backend->call("hello", {}, [self, until, then, attempt](const QJsonObject& r) {
            if (!r.contains("error")) return then(true);
            if (!self || QDateTime::currentMSecsSinceEpoch() > until) return then(false);
            QTimer::singleShot(500, self, [attempt] { (*attempt)(); });
        });
    };
    (*attempt)();
}

void Session::status(std::shared_ptr<ToolCall> call) {
    QJsonObject out{{"target", m_backend->describe()},
                    {"headless", headlessRunning()},
                    {"appProgram", appProgram()},
                    {"serverProgram", serverProgram()}};
    if (headlessRunning()) out["headlessLoaded"] = m_headlessWhat;
    call->api("app.capabilities", {}, [this, call, out](const QJsonObject& r) mutable {
        if (r.contains("error")) {
            out["connected"] = false;
            out["problem"] = r.value("error").toObject().value("message").toString();
            out["next"] = "Ask the user whether to open the MotionStudio app (studio_launch_app) or run without a window "
                          "(studio_start_headless). If the app is open, its robot API may be off or on another port "
                          "(Tools › Robot API): then studio_connect.";
            return call->finish(out);
        }
        out["connected"] = true;
        const QJsonObject caps = r.value("result").toObject();
        QJsonObject c = caps;
        c.remove("methods");
        out["capabilities"] = c;
        call->api("sim.state", {}, [this, call, out](const QJsonObject& s) mutable {
            out["simulation"] = s.value("result").toObject();
            call->api("scene.info", {}, [call, out](const QJsonObject& i) mutable {
                out["scene"] = i.value("result").toObject();
                call->finish(out);
            });
        });
    });
}

void Session::connectTo(std::shared_ptr<ToolCall> call) {
    const QString host = call->args.value("host").toString(m_opt.host);
    const int port = call->args.value("port").toInt(m_opt.port);
    if (port <= 0 || port > 65535) return call->fail("port must be 1 … 65535");
    m_backend->setTarget(host, quint16(port));
    status(call);
}

void Session::launchApp(std::shared_ptr<ToolCall> call) {
    const QString project = call->args.value("project").toString();
    if (!project.isEmpty() && !QFileInfo::exists(project)) return call->fail("there is no file " + project);
    // Already open? Only connect (a project is opened through the API then)
    m_backend->setTarget(m_opt.host, m_opt.port);
    m_backend->call("hello", {}, [this, call, project](const QJsonObject& r) {
        if (call->answered()) return;
        if (!r.contains("error")) {
            if (project.isEmpty()) return status(call);
            return call->api("scene.open", {{"path", project}}, [this, call](const QJsonObject& o) {
                if (o.contains("error")) return call->failApi(o.value("error").toObject());
                status(call);
            });
        }
        const QString app = appProgram();
        if (app.isEmpty()) return call->fail("can't find the MotionStudio program; start it yourself, or pass --app to motionstudio-mcp");
        QStringList args;
        if (!project.isEmpty()) args << project;
        if (!QProcess::startDetached(app, args)) return call->fail("could not start " + app);
        call->progress(0, -1, "starting MotionStudio…");
        waitUntilAnswering(60, [this, call, app](bool ok) {
            if (call->answered()) return;
            if (!ok) return call->fail(QString("started %1, but its robot API doesn't answer on %2. The user can turn it on "
                                               "under Tools › Robot API (port %3).").arg(app, m_backend->describe()).arg(m_opt.port));
            status(call);
        });
    });
}

void Session::startHeadless(std::shared_ptr<ToolCall> call) {
    const QString server = serverProgram();
    if (server.isEmpty()) return call->fail("can't find motionstudio-server; pass --server to motionstudio-mcp");
    if (m_headless) {
        m_headless->disconnect(this);
        m_headless->kill();
        m_headless->waitForFinished(2000);
        m_headless->deleteLater();
    }
    const quint16 port = freePort();
    if (!port) return call->fail("no free port for the engine");
    QStringList args;
    const QJsonObject& a = call->args;
    if (a.contains("robotPreset")) { args << "--robot" << a.value("robotPreset").toString(); m_headlessWhat = "robot preset " + a.value("robotPreset").toString(); }
    else if (a.contains("humanoidPreset")) { args << "--humanoid" << a.value("humanoidPreset").toString(); m_headlessWhat = "humanoid preset " + a.value("humanoidPreset").toString(); }
    else if (a.contains("project")) {
        const QString p = a.value("project").toString();
        if (!QFileInfo::exists(p)) return call->fail("there is no file " + p);
        args << p;
        m_headlessWhat = p;
    } else m_headlessWhat = "an empty scene";
    args << "--port" << QString::number(port);
    if (a.contains("speed")) args << "--speed" << QString::number(a.value("speed").toDouble());
    if (a.value("opcua").toBool()) args << "--opcua";

    auto* proc = new QProcess(this);
    m_headless = proc;
    m_headlessLog.clear();
    proc->setProcessChannelMode(QProcess::MergedChannels);
#ifdef Q_OS_LINUX
    // Packages keep libmujoco next to the programs (the launch scripts add it too)
    QProcessEnvironment env = QProcessEnvironment::systemEnvironment();
    const QString dir = QFileInfo(server).absolutePath();
    const QString path = env.value("LD_LIBRARY_PATH");
    env.insert("LD_LIBRARY_PATH", path.isEmpty() ? dir : dir + ":" + path);
    proc->setProcessEnvironment(env);
#endif
    auto answered = std::make_shared<bool>(false);
    connect(proc, &QProcess::readyReadStandardOutput, this, [this, proc, call, port, answered] {
        m_headlessLog += QString::fromUtf8(proc->readAllStandardOutput());
        if (m_headlessLog.size() > 20000) m_headlessLog = m_headlessLog.right(20000);
        if (*answered || !m_headlessLog.contains("Serving")) return;
        *answered = true;
        m_backend->setTarget("127.0.0.1", port);
        status(call);
    });
    connect(proc, &QProcess::finished, this, [this, proc, call, answered](int code) {
        if (!*answered) {
            *answered = true;
            call->fail(QString("motionstudio-server stopped (exit %1): %2").arg(code).arg(m_headlessLog.trimmed().right(2000)));
        }
        if (m_headless == proc) m_headless = nullptr;
        proc->deleteLater();
    });
    proc->start(server, args);
}

void Session::stopHeadless(std::shared_ptr<ToolCall> call) {
    if (!headlessRunning()) return call->fail("no headless engine is running");
    m_headless->disconnect(this);
    m_headless->kill();
    m_headless->waitForFinished(3000);
    m_headless->deleteLater();
    m_headless = nullptr;
    m_backend->setTarget(m_opt.host, m_opt.port);
    call->finish(QJsonObject{{"stopped", true}, {"target", m_backend->describe()}});
}

} // namespace mcp
