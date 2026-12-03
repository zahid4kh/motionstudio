#include "HttpTransport.h"
#include "McpServer.h"
#include "io/TcpListen.h"
#include <QDateTime>
#include <QJsonArray>
#include <QJsonDocument>
#include <QTcpServer>
#include <QTcpSocket>
#include <QUrl>
#include <QUuid>

namespace mcp {

namespace {
constexpr qsizetype kMaxHeader = 64 * 1024;
constexpr qsizetype kMaxBody = 64 * 1024 * 1024;
constexpr size_t kMaxSessions = 64;

QString idKey(const QJsonValue& id) {
    return QString::fromUtf8(QJsonDocument(QJsonArray{id}).toJson(QJsonDocument::Compact));
}

QByteArray reason(int status) {
    switch (status) {
    case 200: return "OK";
    case 202: return "Accepted";
    case 204: return "No Content";
    case 400: return "Bad Request";
    case 401: return "Unauthorized";
    case 403: return "Forbidden";
    case 404: return "Not Found";
    case 405: return "Method Not Allowed";
    case 413: return "Payload Too Large";
    case 415: return "Unsupported Media Type";
    default:  return "Error";
    }
}

QByteArray rpcError(int code, const QString& message) {
    return QJsonDocument(QJsonObject{{"jsonrpc", "2.0"}, {"id", QJsonValue()},
                                     {"error", QJsonObject{{"code", code}, {"message", message}}}})
        .toJson(QJsonDocument::Compact);
}

bool isLocalHost(const QString& host) {
    const QString h = host.toLower();
    return h == "localhost" || h == "127.0.0.1" || h == "::1" || h == "[::1]";
}
} // namespace

HttpTransport::HttpTransport(Factory factory, QObject* parent) : QObject(parent), m_factory(std::move(factory)) {}

HttpTransport::~HttpTransport() { stop(); }

bool HttpTransport::start(quint16 port, const QHostAddress& address) {
    stop();
    m_server = new QTcpServer(this);
    if (!tcplisten::listen(m_server, address, port, &m_error)) {
        delete m_server;
        m_server = nullptr;
        return false;
    }
    m_address = address;
    m_error.clear();
    connect(m_server, &QTcpServer::newConnection, this, &HttpTransport::onConnection);
    m_server6 = tcplisten::ipv6Twin(this, address, m_server->serverPort());
    if (m_server6) connect(m_server6, &QTcpServer::newConnection, this, &HttpTransport::onConnection);
    return true;
}

void HttpTransport::stop() {
    for (QTcpServer* s : {m_server, m_server6})
        if (s) { s->close(); s->deleteLater(); }
    m_server = m_server6 = nullptr;
    for (auto it = m_buffers.begin(); it != m_buffers.end(); ++it) it.key()->disconnectFromHost();
    m_buffers.clear();
    m_open.clear();
    const bool had = !m_sessions.empty();
    for (auto& [id, s] : m_sessions) s.server->deleteLater();
    m_sessions.clear();
    if (had) emit sessionsChanged(0);
}

bool HttpTransport::isListening() const { return m_server && m_server->isListening(); }
quint16 HttpTransport::port() const { return m_server ? m_server->serverPort() : 0; }
QString HttpTransport::url() const { return QString("http://127.0.0.1:%1/mcp").arg(port()); }

void HttpTransport::forEachSession(const std::function<void(McpServer*)>& f) {
    for (auto& [id, s] : m_sessions) f(s.server);
}

void HttpTransport::onConnection() {
    auto* server = qobject_cast<QTcpServer*>(sender());
    while (QTcpSocket* s = server->nextPendingConnection()) {
        m_buffers.insert(s, {});
        connect(s, &QTcpSocket::readyRead, this, [this, s] { onReadyRead(s); });
        connect(s, &QTcpSocket::disconnected, this, [this, s] {
            m_buffers.remove(s);
            s->deleteLater();
        });
    }
}

void HttpTransport::onReadyRead(QTcpSocket* s) {
    if (!m_buffers.contains(s)) return;
    QByteArray& buf = m_buffers[s];
    buf += s->readAll();
    for (;;) {
        const qsizetype end = buf.indexOf("\r\n\r\n");
        if (end < 0) {
            if (buf.size() > kMaxHeader) { respond(s, 413, rpcError(-32600, "headers too large"), "application/json", {}, true); buf.clear(); }
            return;
        }
        Request r;
        const QList<QByteArray> lines = buf.left(end).split('\n');
        const QList<QByteArray> first = lines.value(0).trimmed().split(' ');
        r.method = first.value(0).toUpper();
        r.path = first.value(1);
        for (int i = 1; i < lines.size(); ++i) {
            const qsizetype colon = lines[i].indexOf(':');
            if (colon > 0) r.headers.insert(lines[i].left(colon).trimmed().toLower(), lines[i].mid(colon + 1).trimmed());
        }
        const qsizetype length = r.headers.value("content-length", "0").toLongLong();
        if (length < 0 || length > kMaxBody) { respond(s, 413, rpcError(-32600, "request too large"), "application/json", {}, true); buf.clear(); return; }
        if (buf.size() < end + 4 + length) return;   // the rest of the body is still coming
        r.body = buf.mid(end + 4, length);
        buf.remove(0, end + 4 + length);
        serve(s, r);
        if (!m_buffers.contains(s)) return;
    }
}

bool HttpTransport::originAllowed(const Request& r) const {
    const QByteArray origin = r.headers.value("origin");
    if (origin.isEmpty() || origin == "null") return true;
    if (isLocalHost(QUrl(QString::fromUtf8(origin)).host())) return true;
    return !m_token.isEmpty();   // another computer's page: only with the token (checked next)
}

void HttpTransport::serve(QTcpSocket* s, const Request& r) {
    QList<QPair<QByteArray, QByteArray>> cors;
    const QByteArray origin = r.headers.value("origin");
    if (!origin.isEmpty() && originAllowed(r)) {
        cors << QPair<QByteArray, QByteArray>{"Access-Control-Allow-Origin", origin}
             << QPair<QByteArray, QByteArray>{"Access-Control-Expose-Headers", "Mcp-Session-Id"}
             << QPair<QByteArray, QByteArray>{"Vary", "Origin"};
    }
    const QByteArray path = r.path.split('?').value(0);
    if (path != "/mcp" && path != "/mcp/") return respond(s, 404, rpcError(-32600, "the MCP endpoint is /mcp"), "application/json", cors);
    if (!originAllowed(r)) return respond(s, 403, rpcError(-32600, "requests from other web pages are refused"), "application/json");
    if (r.method == "OPTIONS") {
        cors << QPair<QByteArray, QByteArray>{"Access-Control-Allow-Methods", "POST, GET, DELETE, OPTIONS"}
             << QPair<QByteArray, QByteArray>{"Access-Control-Allow-Headers",
                                              "Content-Type, Accept, Authorization, Mcp-Session-Id, Mcp-Protocol-Version, Last-Event-ID"};
        return respond(s, 204, {}, {}, cors);
    }
    if (!m_token.isEmpty() && r.headers.value("authorization") != "Bearer " + m_token.toUtf8())
        return respond(s, 401, rpcError(-32600, "this MotionStudio wants a token: Authorization: Bearer <token>"), "application/json",
                       cors + QList<QPair<QByteArray, QByteArray>>{{"WWW-Authenticate", "Bearer"}});
    if (r.method == "GET")
        return respond(s, 405, {}, {}, cors + QList<QPair<QByteArray, QByteArray>>{{"Allow", "POST, DELETE"}});
    if (r.method == "DELETE") {
        const QString id = QString::fromUtf8(r.headers.value("mcp-session-id"));
        if (!m_sessions.count(id)) return respond(s, 404, rpcError(-32600, "no such session"), "application/json", cors);
        endSession(id);
        return respond(s, 200, {}, {}, cors);
    }
    if (r.method != "POST") return respond(s, 405, {}, {}, cors + QList<QPair<QByteArray, QByteArray>>{{"Allow", "POST, DELETE"}});

    const QByteArray version = r.headers.value("mcp-protocol-version");
    if (!version.isEmpty() && !McpServer::supportedVersions().contains(QString::fromUtf8(version)))
        return respond(s, 400, rpcError(-32600, "unsupported MCP-Protocol-Version " + QString::fromUtf8(version)), "application/json", cors);
    QJsonParseError err;
    const QJsonDocument doc = QJsonDocument::fromJson(r.body, &err);
    if (err.error != QJsonParseError::NoError) return respond(s, 400, rpcError(-32700, err.errorString()), "application/json", cors);
    if (!doc.isObject()) return respond(s, 400, rpcError(-32600, "send one JSON-RPC message per request"), "application/json", cors);
    const QJsonObject msg = doc.object();
    const QString method = msg.value("method").toString();

    QString sid = QString::fromUtf8(r.headers.value("mcp-session-id"));
    McpServer* server = nullptr;
    if (method == "initialize" && sid.isEmpty()) {
        server = newSession(&sid);
    } else {
        if (sid.isEmpty()) return respond(s, 400, rpcError(-32600, "no Mcp-Session-Id: initialize first"), "application/json", cors);
        auto it = m_sessions.find(sid);
        if (it == m_sessions.end()) return respond(s, 404, rpcError(-32600, "the session has ended: initialize again"), "application/json", cors);
        it->second.lastUsed = QDateTime::currentMSecsSinceEpoch();
        server = it->second.server;
    }

    const bool isRequest = msg.contains("id") && !method.isEmpty();
    if (!isRequest) {
        respond(s, 202, {}, {}, cors);
        server->handle(msg);
        return;
    }
    // Progress wanted (and the client takes streams): answer as SSE
    const bool sse = msg.value("params").toObject().value("_meta").toObject().contains("progressToken")
                     && r.headers.value("accept").contains("text/event-stream");
    Open open;
    open.socket = s;
    open.sse = sse;
    m_open[sid][idKey(msg.value("id"))] = open;
    if (sse) {
        QByteArray head = "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-cache\r\n"
                          "Connection: close\r\nMcp-Session-Id: " + sid.toUtf8() + "\r\n";
        for (const auto& [k, v] : cors) head += k + ": " + v + "\r\n";
        s->write(head + "\r\n");
    }
    // Answers coming later carry the CORS headers too
    if (!cors.isEmpty()) s->setProperty("mcpCors", QVariant::fromValue(cors.value(0).second));
    server->handle(msg);
}

void HttpTransport::routeOut(const QString& sessionId, const QJsonObject& msg, const QJsonValue& related) {
    if (related.isUndefined() || related.isNull()) return;   // not part of a request: no stream to put it on
    auto sit = m_open.find(sessionId);
    if (sit == m_open.end()) return;
    auto it = sit->second.find(idKey(related));
    if (it == sit->second.end()) return;
    const bool final = msg.contains("id") && (msg.contains("result") || msg.contains("error"));
    QTcpSocket* s = it->second.socket;
    if (!s) { if (final) sit->second.erase(it); return; }
    const QByteArray json = QJsonDocument(msg).toJson(QJsonDocument::Compact);
    if (it->second.sse) {
        s->write("event: message\ndata: " + json + "\n\n");
        if (final) {
            sit->second.erase(it);
            s->disconnectFromHost();
        }
        return;
    }
    if (!final) return;   // progress for a plain JSON answer has nowhere to go
    sit->second.erase(it);
    QList<QPair<QByteArray, QByteArray>> extra{{"Mcp-Session-Id", sessionId.toUtf8()}};
    const QByteArray origin = s->property("mcpCors").toByteArray();
    if (!origin.isEmpty())
        extra << QPair<QByteArray, QByteArray>{"Access-Control-Allow-Origin", origin}
              << QPair<QByteArray, QByteArray>{"Access-Control-Expose-Headers", "Mcp-Session-Id"};
    respond(s, 200, json, "application/json", extra);
}

void HttpTransport::respond(QTcpSocket* s, int status, const QByteArray& body, const QByteArray& contentType,
                            const QList<QPair<QByteArray, QByteArray>>& extra, bool close) {
    if (!s || s->state() != QAbstractSocket::ConnectedState) return;
    QByteArray head = "HTTP/1.1 " + QByteArray::number(status) + " " + reason(status) + "\r\n";
    if (!body.isEmpty() && !contentType.isEmpty()) head += "Content-Type: " + contentType + "\r\n";
    head += "Content-Length: " + QByteArray::number(body.size()) + "\r\n";
    for (const auto& [k, v] : extra) head += k + ": " + v + "\r\n";
    if (close) head += "Connection: close\r\n";
    s->write(head + "\r\n" + body);
    if (close) s->disconnectFromHost();
}

McpServer* HttpTransport::newSession(QString* id) {
    // Too many: the one unused longest goes
    if (m_sessions.size() >= kMaxSessions) {
        auto oldest = m_sessions.begin();
        for (auto it = m_sessions.begin(); it != m_sessions.end(); ++it)
            if (it->second.lastUsed < oldest->second.lastUsed) oldest = it;
        endSession(oldest->first);
    }
    *id = QUuid::createUuid().toString(QUuid::WithoutBraces);
    McpServer* server = m_factory(this);
    const QString sid = *id;
    server->setOut([this, sid](const QJsonObject& msg, const QJsonValue& related) { routeOut(sid, msg, related); });
    connect(server, &McpServer::initializedChanged, this, &HttpTransport::sessionStarted);
    m_sessions[sid] = Session{server, QDateTime::currentMSecsSinceEpoch()};
    emit sessionsChanged(int(m_sessions.size()));
    return server;
}

void HttpTransport::endSession(const QString& id) {
    auto it = m_sessions.find(id);
    if (it == m_sessions.end()) return;
    it->second.server->setOut({});
    it->second.server->deleteLater();
    m_sessions.erase(it);
    m_open.erase(id);
    emit sessionsChanged(int(m_sessions.size()));
}

} // namespace mcp
