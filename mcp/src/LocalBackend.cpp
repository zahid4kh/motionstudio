#include "LocalBackend.h"
#include "io/ApiServer.h"

namespace mcp {

LocalBackend::LocalBackend(ApiServer* api, QObject* parent) : Backend(parent), m_api(api) {
    m_peer = api->openPeer([this](const QJsonObject& reply) {
        const long long id = (long long)reply.value("id").toDouble(-1);
        auto it = m_waiting.find(id);
        if (it == m_waiting.end()) return;
        Done done = std::move(it->second);
        m_waiting.erase(it);
        QJsonObject r = reply;
        r.remove("id");
        done(r);
    }, m_client);
}

LocalBackend::~LocalBackend() {
    if (m_api) m_api->closePeer(m_peer);
}

void LocalBackend::setClientName(const QString& name) {
    Backend::setClientName(name);
    if (m_api) m_api->dispatch(m_peer, QJsonObject{{"id", -1}, {"method", "hello"}, {"params", QJsonObject{{"client", name}}}});
}

void LocalBackend::call(const QString& method, const QJsonObject& params, Done done) {
    if (!m_api) {
        done(QJsonObject{{"error", QJsonObject{{"code", "not_running"}, {"message", "MotionStudio is closing"}}}});
        return;
    }
    const long long id = m_next++;
    m_waiting[id] = std::move(done);
    m_api->dispatch(m_peer, QJsonObject{{"id", double(id)}, {"method", method}, {"params", params}});
}

} // namespace mcp
