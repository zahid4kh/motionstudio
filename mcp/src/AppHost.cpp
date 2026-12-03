#include "AppHost.h"
#include "HttpTransport.h"
#include "LocalBackend.h"
#include "McpServer.h"
#include "Resources.h"

namespace mcp {

namespace {
// studio_status for a session inside the app: always connected to it
Tool appStatusTool() {
    return T("studio_status").set("session").readOnly()
        .title("Is MotionStudio there?")
        .desc("What these tools are connected to (the MotionStudio app this endpoint is in): version, the open project, "
              "the simulation's state, what the scene holds. Call it first.")
        .run([](std::shared_ptr<ToolCall> call) {
            call->api("app.capabilities", {}, [call](const QJsonObject& r) {
                QJsonObject out{{"target", "this MotionStudio app (in-app MCP over HTTP)"}, {"connected", true}};
                QJsonObject caps = r.value("result").toObject();
                caps.remove("methods");
                out["capabilities"] = caps;
                call->api("sim.state", {}, [call, out](const QJsonObject& s) mutable {
                    out["simulation"] = s.value("result").toObject();
                    call->api("scene.info", {}, [call, out](const QJsonObject& i) mutable {
                        out["scene"] = i.value("result").toObject();
                        call->finish(out);
                    });
                });
            });
        });
}
} // namespace

AppHost::AppHost(ApiServer* api, QObject* parent)
    : QObject(parent), m_api(api), m_http(new HttpTransport([this](QObject* p) { return makeSession(p); }, this)) {
    connect(m_http, &HttpTransport::sessionsChanged, this, &AppHost::sessionsChanged);
    connect(m_http, &HttpTransport::sessionStarted, this, &AppHost::sessionStarted);
}

AppHost::~AppHost() = default;

std::vector<Tool> AppHost::tools() {
    std::vector<Tool> all{appStatusTool()};
    for (Tool& t : apiTools()) all.push_back(std::move(t));
    return all;
}

void AppHost::setUp(McpServer& server) {
    server.addTools(tools());
    addStandardResources(server);
    addStandardPrompts(server);
}

McpServer* AppHost::makeSession(QObject* parent) {
    auto* backend = new LocalBackend(m_api);
    auto* server = new McpServer(backend, parent);
    backend->setParent(server);
    setUp(*server);
    server->setToolsets(m_toolsets);
    server->setReadOnly(m_readOnly);
    return server;
}

bool AppHost::start(quint16 port, const QHostAddress& address, const QString& token) {
    m_http->setToken(token);
    return m_http->start(port, address);
}
void AppHost::stop() { m_http->stop(); }
bool AppHost::isListening() const { return m_http->isListening(); }
quint16 AppHost::port() const { return m_http->port(); }
QString AppHost::url() const { return m_http->url(); }
QString AppHost::lastError() const { return m_http->lastError(); }
int AppHost::sessionCount() const { return m_http->sessionCount(); }

void AppHost::setToolsets(const QStringList& sets) {
    m_toolsets = sets;
    m_http->forEachSession([&](McpServer* s) { s->setToolsets(sets); });
}

void AppHost::setReadOnly(bool readOnly) {
    m_readOnly = readOnly;
    m_http->forEachSession([&](McpServer* s) { s->setReadOnly(readOnly); });
}

} // namespace mcp
