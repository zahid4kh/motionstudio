// Resources every MotionStudio MCP server offers: the protocol, and live views
// of the scene read through the robot API.
#include "Resources.h"
#include "Backend.h"
#include "McpServer.h"
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>

static void initMcpResources() { Q_INIT_RESOURCE(mcp); }

namespace mcp {

namespace {

QString pretty(const QJsonValue& v) {
    return QString::fromUtf8(v.isArray() ? QJsonDocument(v.toArray()).toJson(QJsonDocument::Indented)
                                         : QJsonDocument(v.toObject()).toJson(QJsonDocument::Indented));
}

// A resource read through one API method
auto viaApi(const QString& method, QJsonObject params = {}) {
    return [method, params](McpServer* s, std::function<void(const QString&)> done, std::function<void(const QString&)> fail) {
        if (!s->backend()) return fail("no MotionStudio connection");
        s->backend()->call(method, params, [done, fail](const QJsonObject& r) {
            if (r.contains("error")) {
                const QJsonObject e = r.value("error").toObject();
                return fail(e.value("code").toString() + ": " + e.value("message").toString());
            }
            done(pretty(r.value("result")));
        });
    };
}

} // namespace

void addStandardResources(McpServer& server) {
    initMcpResources();
    server.addResource({"motionstudio://protocol", "protocol", "Robot API protocol",
                        "Every method the tools call, with all parameters, units and error codes (api/PROTOCOL.md).",
                        "text/markdown",
                        [](McpServer*, std::function<void(const QString&)> done, std::function<void(const QString&)> fail) {
                            QFile f(":/mcp/PROTOCOL.md");
                            if (!f.open(QIODevice::ReadOnly)) return fail("the protocol isn't built in");
                            done(QString::fromUtf8(f.readAll()));
                        }});
    server.addResource({"motionstudio://scene", "scene", "The open scene",
                        "Summary of the open scene (scene_info): file, objects, robots, joints, automation names.",
                        "application/json", viaApi("scene.info")});
    server.addResource({"motionstudio://scene/objects", "objects", "Scene tree (top two levels)",
                        "The objects at the top two levels of the scene tree, with ids and types.",
                        "application/json", viaApi("scene.objects", {{"depth", 2}})});
    server.addResource({"motionstudio://scene/robots", "robots", "Robots in the scene",
                        "Every machine with actuated joints, its joints and tools.",
                        "application/json", viaApi("scene.robots")});
    server.addResourceTemplate({"motionstudio://object/{id}", "object", "An object",
                                "One object (object_get) by its id.", "application/json", "motionstudio://object/",
                                [](McpServer* s, const QString& rest, std::function<void(const QString&)> done,
                                   std::function<void(const QString&)> fail) {
                                    viaApi("object.get", {{"object", "#" + rest}})(s, done, fail);
                                }});
}

} // namespace mcp
