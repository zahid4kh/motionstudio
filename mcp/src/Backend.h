#pragma once
#include <QJsonObject>
#include <QObject>
#include <QString>
#include <functional>

namespace mcp {

// Where the MCP server sends robot API requests (api/PROTOCOL.md): the app or
// motionstudio-server over TCP (TcpBackend), or an ApiServer in the same
// process (LocalBackend, the app's own HTTP endpoint).
class Backend : public QObject {
    Q_OBJECT
public:
    using Done = std::function<void(const QJsonObject& reply)>;   // {"result"} or {"error": {code, message}}
    using QObject::QObject;
    // Sends one request. `done` is called exactly once, also when the
    // connection fails (error code "not_running") or drops ("disconnected").
    virtual void call(const QString& method, const QJsonObject& params, Done done) = 0;
    virtual bool isConnected() const = 0;
    // For people: "MotionStudio on 127.0.0.1:5800", "this app"
    virtual QString describe() const = 0;
    // The client's name for the app's activity log (sent with hello)
    virtual void setClientName(const QString& name) { m_client = name; }

signals:
    void connectionChanged(bool connected);

protected:
    QString m_client = "mcp";
};

} // namespace mcp
