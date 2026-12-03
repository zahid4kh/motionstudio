#pragma once
#include "Backend.h"
#include <QByteArray>
#include <QTcpSocket>
#include <map>
#include <vector>

namespace mcp {

// The robot API over TCP (JSON lines). Connects on the first call and again
// after the connection drops; calls made while connecting wait for it.
class TcpBackend : public Backend {
    Q_OBJECT
public:
    explicit TcpBackend(QString host = "127.0.0.1", quint16 port = 5800, QObject* parent = nullptr);
    ~TcpBackend() override;

    void    setTarget(const QString& host, quint16 port);   // drops the connection
    QString host() const { return m_host; }
    quint16 port() const { return m_port; }

    void    call(const QString& method, const QJsonObject& params, Done done) override;
    bool    isConnected() const override;
    QString describe() const override;

private:
    struct Queued { QString method; QJsonObject params; Done done; };
    void connectNow();
    void onConnected();
    void onFailed(const QString& why);
    void onReadyRead();
    void write(const QString& method, const QJsonObject& params, Done done);
    void failAll(const QString& code, const QString& message);

    QString     m_host;
    quint16     m_port;
    QTcpSocket* m_socket = nullptr;
    QByteArray  m_buffer;
    long long   m_next = 1;
    std::map<long long, Done> m_waiting;   // sent, by id
    std::vector<Queued> m_queued;          // made while connecting
    bool        m_connecting = false;
};

} // namespace mcp
