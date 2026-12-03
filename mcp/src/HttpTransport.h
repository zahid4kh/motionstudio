#pragma once
#include <QHash>
#include <QHostAddress>
#include <QJsonObject>
#include <QObject>
#include <QPointer>
#include <functional>
#include <map>

class QTcpServer;
class QTcpSocket;

namespace mcp {

class McpServer;

// MCP's Streamable HTTP transport (2025-03-26 and later), for clients that
// connect by URL: POST /mcp carries one JSON-RPC message. A request is
// answered with application/json, or with an SSE stream (text/event-stream)
// when it asks for progress, which carries its progress notifications and
// then its answer. Notifications and responses get 202. initialize starts a
// session (Mcp-Session-Id header; each has its own McpServer from the
// factory); DELETE ends it. GET is 405: the server opens no stream of its own.
//
// Security: localhost by default; a browser's Origin must be this computer's
// (DNS rebinding) unless a bearer token is set and given.
class HttpTransport : public QObject {
    Q_OBJECT
public:
    // Makes the McpServer of a new session (parented to `parent`)
    using Factory = std::function<McpServer*(QObject* parent)>;

    explicit HttpTransport(Factory factory, QObject* parent = nullptr);
    ~HttpTransport() override;

    bool    start(quint16 port, const QHostAddress& address = QHostAddress::LocalHost);
    void    stop();
    bool    isListening() const;
    quint16 port() const;
    QString url() const;            // http://127.0.0.1:port/mcp
    QString lastError() const { return m_error; }
    // Required as "Authorization: Bearer <token>" when not empty
    void    setToken(const QString& token) { m_token = token; }
    QString token() const { return m_token; }

    int  sessionCount() const { return int(m_sessions.size()); }
    // Calls f on every session's server (toolset changes)
    void forEachSession(const std::function<void(McpServer*)>& f);

signals:
    void sessionsChanged(int count);
    void sessionStarted(const QString& clientName);

private:
    struct Request {
        QByteArray method, path;
        QHash<QByteArray, QByteArray> headers;   // lower-case names
        QByteArray body;
    };
    struct Session {
        McpServer* server = nullptr;
        qint64     lastUsed = 0;
    };
    // An HTTP request waiting for the answer to its JSON-RPC request
    struct Open {
        QPointer<QTcpSocket> socket;
        bool sse = false;
    };

    void onConnection();
    void onReadyRead(QTcpSocket* s);
    void serve(QTcpSocket* s, const Request& r);
    void post(QTcpSocket* s, const Request& r);
    void respond(QTcpSocket* s, int status, const QByteArray& body, const QByteArray& contentType = "application/json",
                 const QList<QPair<QByteArray, QByteArray>>& extra = {}, bool close = false);
    void routeOut(const QString& sessionId, const QJsonObject& msg, const QJsonValue& related);
    McpServer* newSession(QString* id);
    void endSession(const QString& id);
    bool originAllowed(const Request& r) const;

    Factory     m_factory;
    QTcpServer* m_server = nullptr;
    QTcpServer* m_server6 = nullptr;
    QHostAddress m_address;
    QString     m_error, m_token;
    QHash<QTcpSocket*, QByteArray> m_buffers;
    std::map<QString, Session> m_sessions;
    std::map<QString, std::map<QString, Open>> m_open;   // session → request id key → waiting socket
};

} // namespace mcp
