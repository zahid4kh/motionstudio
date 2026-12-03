#include "TcpBackend.h"
#include <QJsonDocument>
#include <QTimer>

namespace mcp {

namespace {
QJsonObject errorReply(const QString& code, const QString& message) {
    return QJsonObject{{"error", QJsonObject{{"code", code}, {"message", message}}}};
}
constexpr int kConnectMs = 1500;
} // namespace

TcpBackend::TcpBackend(QString host, quint16 port, QObject* parent)
    : Backend(parent), m_host(std::move(host)), m_port(port) {}

TcpBackend::~TcpBackend() {
    if (m_socket) { m_socket->disconnect(this); m_socket->abort(); }
}

void TcpBackend::setTarget(const QString& host, quint16 port) {
    const bool was = isConnected();
    if (m_socket) {
        m_socket->disconnect(this);
        m_socket->abort();
        m_socket->deleteLater();
        m_socket = nullptr;
    }
    m_connecting = false;
    failAll("disconnected", "the connection was switched to another MotionStudio");
    m_host = host;
    m_port = port;
    if (was) emit connectionChanged(false);
}

bool TcpBackend::isConnected() const {
    return m_socket && m_socket->state() == QAbstractSocket::ConnectedState && !m_connecting;
}

QString TcpBackend::describe() const { return QString("MotionStudio on %1:%2").arg(m_host).arg(m_port); }

void TcpBackend::call(const QString& method, const QJsonObject& params, Done done) {
    if (isConnected()) return write(method, params, std::move(done));
    m_queued.push_back({method, params, std::move(done)});
    if (!m_connecting) connectNow();
}

void TcpBackend::connectNow() {
    if (m_socket) { m_socket->disconnect(this); m_socket->abort(); m_socket->deleteLater(); }
    m_buffer.clear();
    m_connecting = true;
    m_socket = new QTcpSocket(this);
    QTcpSocket* s = m_socket;
    connect(s, &QTcpSocket::connected, this, &TcpBackend::onConnected);
    connect(s, &QTcpSocket::readyRead, this, &TcpBackend::onReadyRead);
    connect(s, &QTcpSocket::errorOccurred, this, [this, s](QAbstractSocket::SocketError) {
        if (s == m_socket) onFailed(s->errorString());
    });
    connect(s, &QTcpSocket::disconnected, this, [this, s] {
        if (s != m_socket) return;
        m_socket->deleteLater();
        m_socket = nullptr;
        m_connecting = false;
        failAll("disconnected", "MotionStudio closed the connection (was it closed or reset?)");
        emit connectionChanged(false);
    });
    QTimer::singleShot(kConnectMs, s, [this, s] {
        if (s == m_socket && m_connecting) onFailed("no answer");
    });
    s->connectToHost(m_host, m_port);
}

void TcpBackend::onConnected() {
    m_socket->setSocketOption(QAbstractSocket::LowDelayOption, 1);
    m_connecting = false;
    // Introduce ourselves: the app's activity log shows the agent's name
    write("hello", QJsonObject{{"client", m_client}}, [](const QJsonObject&) {});
    std::vector<Queued> q;
    q.swap(m_queued);
    for (Queued& c : q) write(c.method, c.params, std::move(c.done));
    emit connectionChanged(true);
}

void TcpBackend::onFailed(const QString& why) {
    if (m_socket) {
        m_socket->disconnect(this);
        m_socket->abort();
        m_socket->deleteLater();
        m_socket = nullptr;
    }
    const bool was = !m_connecting;
    m_connecting = false;
    failAll("not_running", QString("MotionStudio isn't answering on %1:%2 (%3)").arg(m_host).arg(m_port).arg(why));
    if (was) emit connectionChanged(false);
}

void TcpBackend::failAll(const QString& code, const QString& message) {
    std::vector<Queued> q;
    q.swap(m_queued);
    std::map<long long, Done> w;
    w.swap(m_waiting);
    for (Queued& c : q) c.done(errorReply(code, message));
    for (auto& [id, done] : w) done(errorReply(code, message));
}

void TcpBackend::write(const QString& method, const QJsonObject& params, Done done) {
    const long long id = m_next++;
    m_waiting[id] = std::move(done);
    QJsonObject req{{"id", double(id)}, {"method", method}};
    if (!params.isEmpty()) req["params"] = params;
    m_socket->write(QJsonDocument(req).toJson(QJsonDocument::Compact) + '\n');
}

void TcpBackend::onReadyRead() {
    m_buffer += m_socket->readAll();
    int nl;
    while ((nl = m_buffer.indexOf('\n')) >= 0) {
        const QByteArray line = m_buffer.left(nl);
        m_buffer.remove(0, nl + 1);
        const QJsonObject o = QJsonDocument::fromJson(line).object();
        const long long id = (long long)o.value("id").toDouble(-1);
        auto it = m_waiting.find(id);
        if (it == m_waiting.end()) continue;
        Done done = std::move(it->second);
        m_waiting.erase(it);
        QJsonObject reply = o;
        reply.remove("id");
        done(reply);
    }
}

} // namespace mcp
