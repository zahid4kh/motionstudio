#pragma once
#include "Tools.h"
#include <QObject>
#include <QPointer>
#include <QProcess>

namespace mcp {

class McpServer;
class TcpBackend;

// The bridge's own tools (toolset "session"): where MotionStudio is, opening
// the app, and running a headless engine (motionstudio-server) as a child.
class Session : public QObject {
    Q_OBJECT
public:
    struct Options {
        QString host = "127.0.0.1";
        quint16 port = 5800;
        QString appPath;      // MotionStudio; empty: found next to this program
        QString serverPath;   // motionstudio-server; likewise
    };
    Session(McpServer* server, TcpBackend* backend, Options options, QObject* parent = nullptr);
    ~Session() override;

    std::vector<Tool> tools();
    // The programs, as found: next to this one, the build folder, then PATH
    QString appProgram() const;
    QString serverProgram() const;
    bool    headlessRunning() const;

private:
    void status(std::shared_ptr<ToolCall> call);
    void connectTo(std::shared_ptr<ToolCall> call);
    void launchApp(std::shared_ptr<ToolCall> call);
    void startHeadless(std::shared_ptr<ToolCall> call);
    void stopHeadless(std::shared_ptr<ToolCall> call);
    // Calls `then(connected)` once the backend answers, polling for up to `seconds`
    void waitUntilAnswering(int seconds, std::function<void(bool)> then);
    QString findProgram(const QString& explicitPath, const QString& baseName) const;

    McpServer*  m_server;
    TcpBackend* m_backend;
    Options     m_opt;
    QPointer<QProcess> m_headless;
    QString     m_headlessWhat;
    QString     m_headlessLog;
};

} // namespace mcp
