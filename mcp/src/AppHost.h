#pragma once
#include "Tools.h"
#include <QHostAddress>
#include <QObject>
#include <QStringList>

class ApiServer;

namespace mcp {

class HttpTransport;
class McpServer;

// MCP inside the MotionStudio app: the HTTP endpoint (http://127.0.0.1:5801/mcp)
// whose sessions drive this app's robot API in process, with every API tool,
// the resources and prompts, and an in-app studio_status.
class AppHost : public QObject {
    Q_OBJECT
public:
    static constexpr quint16 kDefaultPort = 5801;

    explicit AppHost(ApiServer* api, QObject* parent = nullptr);
    ~AppHost() override;

    bool    start(quint16 port, const QHostAddress& address = QHostAddress::LocalHost, const QString& token = {});
    void    stop();
    bool    isListening() const;
    quint16 port() const;
    QString url() const;
    QString lastError() const;
    int     sessionCount() const;

    // Toolsets offered (empty: all) and read-only; apply to open sessions too
    void        setToolsets(const QStringList& sets);
    QStringList toolsets() const { return m_toolsets; }
    void        setReadOnly(bool readOnly);
    bool        readOnly() const { return m_readOnly; }

    // The catalog a session offers (for the panel and tests)
    static std::vector<Tool> tools();
    // A server set up as the app's sessions are, on `backend`
    static void setUp(McpServer& server);

signals:
    void sessionsChanged(int count);
    void sessionStarted(const QString& clientName);

private:
    McpServer* makeSession(QObject* parent);

    ApiServer*     m_api;
    HttpTransport* m_http;
    QStringList    m_toolsets;
    bool           m_readOnly = false;
};

} // namespace mcp
