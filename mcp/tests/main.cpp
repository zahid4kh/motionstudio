// Tests for the MCP server: the protocol, the tool catalog, calls through an
// in-process robot API, and the stdio program end to end (with a headless
// motionstudio-server). Run: ./build/McpTests [name-filter]; exit 0 = passed.
#include "src/AppHost.h"
#include "src/LocalBackend.h"
#include "src/McpServer.h"
#include "src/Resources.h"
#include "io/ApiServer.h"
#include "physics/SimulationEngine.h"
#include "robot/RobotBuilder.h"
#include "scene/SceneGraph.h"
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QJsonArray>
#include <QJsonDocument>
#include <QProcess>
#include <QRegularExpression>
#include <QSet>
#include <QTcpServer>
#include <QTcpSocket>
#include <cmath>
#include <cstdio>
#include <functional>
#include <vector>

using namespace mcp;

static int g_checks = 0, g_failures = 0;
#define CHECK(cond) do { ++g_checks; if (!(cond)) { ++g_failures; \
    std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define CHECK_NEAR(a, b, tol) do { ++g_checks; double _a = (a), _b = (b); \
    if (!(std::fabs(_a - _b) <= (tol))) { ++g_failures; \
    std::printf("  FAIL %s:%d: %s = %g, expected %g\n", __FILE__, __LINE__, #a, _a, _b); } } while (0)

struct Test { const char* name; std::function<void()> fn; };
std::vector<Test>& registry() { static std::vector<Test> t; return t; }
struct Register { Register(const char* n, std::function<void()> f) { registry().push_back({n, std::move(f)}); } };
#define TEST(name) static void name(); static Register reg_##name(#name, name); static void name()

namespace {

// A scene with a robot, its simulation and API, and an MCP server on top
struct Rig {
    SceneGraph g;
    SimulationEngine sim{&g};
    ApiServer api{&g, &sim};
    LocalBackend backend{&api};
    McpServer server{&backend};
    std::vector<QJsonObject> out;   // everything the server sent
    int next = 1;
    QString robot;

    explicit Rig(bool withRobot = true) {
        sim.setSpeedFactor(20);
        if (withRobot) {
            robot::build(g, robot::defaultSpec(robot::Kind::Articulated));
            robot = ApiServer::findRobots(g).front().name;
        }
        server.setOut([this](const QJsonObject& m, const QJsonValue&) { out.push_back(m); });
        server.addTools(apiTools());
        addStandardResources(server);
        addStandardPrompts(server);
    }
    int send(const QString& method, const QJsonObject& params = {}) {
        const int id = next++;
        server.handle(QJsonObject{{"jsonrpc", "2.0"}, {"id", id}, {"method", method}, {"params", params}});
        return id;
    }
    QJsonObject wait(int id, int ms = 30000) {
        QElapsedTimer t;
        t.start();
        while (t.elapsed() < ms) {
            for (const QJsonObject& m : out)
                if (m.contains("id") && m.value("id").toInt() == id && !m.contains("method")) return m;
            QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
        }
        return {};
    }
    QJsonObject request(const QString& method, const QJsonObject& params = {}) { return wait(send(method, params)); }
    QJsonObject tool(const QString& name, const QJsonObject& args = {}) {
        return request("tools/call", {{"name", name}, {"arguments", args}}).value("result").toObject();
    }
    void initialize() {
        request("initialize", {{"protocolVersion", "2025-06-18"}, {"capabilities", QJsonObject{}},
                               {"clientInfo", QJsonObject{{"name", "tests"}, {"version", "1"}}}});
        server.handle(QJsonObject{{"jsonrpc", "2.0"}, {"method", "notifications/initialized"}});
    }
};

QJsonObject structured(const QJsonObject& r) { return r.value("structuredContent").toObject(); }
QString text(const QJsonObject& r) { return r.value("content").toArray().first().toObject().value("text").toString(); }
bool isError(const QJsonObject& r) { return r.value("isError").toBool(); }

} // namespace

TEST(mcpLifecycle) {
    Rig r;
    QJsonObject init = r.request("initialize", {{"protocolVersion", "2025-06-18"},
                                                {"clientInfo", QJsonObject{{"name", "tests"}}}});
    const QJsonObject res = init.value("result").toObject();
    CHECK(res.value("protocolVersion").toString() == "2025-06-18");
    CHECK(res.value("serverInfo").toObject().value("name").toString() == "motionstudio");
    CHECK(res.value("capabilities").toObject().contains("tools"));
    CHECK(res.value("instructions").toString().contains("mm"));
    CHECK(r.server.clientName() == "tests");
    // An unknown version gets the newest one we speak
    init = r.request("initialize", {{"protocolVersion", "1999-01-01"}});
    CHECK(init.value("result").toObject().value("protocolVersion").toString() == McpServer::supportedVersions().front());
    CHECK(r.request("ping").value("result").isObject());
    CHECK(r.request("no/such").value("error").toObject().value("code").toInt() == -32601);
    CHECK(r.request("tools/call", {{"name", "no_such_tool"}}).value("error").toObject().value("code").toInt() == -32602);
    r.out.clear();
    r.server.handleText("{not json");
    CHECK(!r.out.empty() && r.out.back().value("error").toObject().value("code").toInt() == -32700);
    // Notifications get no answer
    r.out.clear();
    r.server.handle(QJsonObject{{"jsonrpc", "2.0"}, {"method", "notifications/initialized"}});
    CHECK(r.out.empty());
    CHECK(r.server.initialized());
}

TEST(mcpCatalogIsWellFormed) {
    Rig r(false);
    const QRegularExpression nameRe("^[a-z][a-z0-9_]{1,63}$");
    QSet<QString> names, methods;
    QSet<QString> sets;
    for (const auto& [s, about] : toolsets()) sets.insert(s);
    for (const Tool& t : r.server.allTools()) {
        CHECK(nameRe.match(t.name).hasMatch());
        if (names.contains(t.name)) std::printf("  duplicate tool %s\n", qPrintable(t.name));
        CHECK(!names.contains(t.name));
        names.insert(t.name);
        CHECK(!t.title.isEmpty() && t.description.size() > 20);
        CHECK(sets.contains(t.toolset));
        CHECK(!t.method.isEmpty() || t.run);
        if (!t.method.isEmpty()) methods.insert(t.method);
        CHECK(t.schema.value("type").toString() == "object");
        const QJsonObject props = t.schema.value("properties").toObject();
        for (const QJsonValue& req : t.schema.value("required").toArray()) {
            if (!props.contains(req.toString())) std::printf("  %s: required %s not in properties\n", qPrintable(t.name), qPrintable(req.toString()));
            CHECK(props.contains(req.toString()));
        }
        if (t.motion) CHECK(props.contains("wait"));
        // Every property is described
        for (auto it = props.begin(); it != props.end(); ++it) {
            const QJsonObject p = it.value().toObject();
            const bool described = !p.value("description").toString().isEmpty() || p.contains("enum");
            if (!described) std::printf("  %s.%s has no description\n", qPrintable(t.name), qPrintable(it.key()));
            CHECK(described);
        }
        CHECK(t.toJson().value("annotations").toObject().contains("readOnlyHint"));
    }
    // Every method of the API has a tool, the app window's too
    QStringList all = r.api.methods();
    for (const QString& m : ApiServer::appMethods()) if (!all.contains(m)) all << m;
    for (const QString& m : all) {
        if (methodsWithoutTool().contains(m)) continue;
        if (!methods.contains(m)) std::printf("  no tool for API method %s\n", qPrintable(m));
        CHECK(methods.contains(m));
    }
}

TEST(mcpToolsetsAndReadOnly) {
    Rig r(false);
    r.initialize();
    const size_t all = r.server.visibleTools().size();
    CHECK(all == r.server.allTools().size());
    r.out.clear();
    r.server.setToolsets({"robots"});
    CHECK(!r.out.empty() && r.out.back().value("method").toString() == "notifications/tools/list_changed");
    for (const Tool* t : r.server.visibleTools()) CHECK(t->toolset == "robots" || t->toolset == "session");
    CHECK(r.server.findTool("scene_open") == nullptr);
    CHECK(r.server.findTool("tool_move_linear") != nullptr);
    r.server.setToolsets({});
    r.server.setReadOnly(true);
    for (const Tool* t : r.server.visibleTools()) CHECK(t->readOnly);
    CHECK(r.server.findTool("scene_info") != nullptr);
    CHECK(r.server.findTool("object_remove") == nullptr);
    r.server.setReadOnly(false);
    r.server.setExcludedTools({"object_remove"});
    CHECK(r.server.findTool("object_remove") == nullptr);
    const QJsonArray listed = r.request("tools/list").value("result").toObject().value("tools").toArray();
    CHECK(size_t(listed.size()) == all - 1);
}

TEST(mcpToolsBuildAndMove) {
    Rig r;
    r.initialize();
    // Build: a frame, a box hanging from it on a revolute joint
    QJsonObject res = r.tool("object_add", {{"type", "frame"}, {"name", "Stand"}, {"position", QJsonObject{{"x", 2000}}}});
    CHECK(!isError(res) && structured(res).value("name").toString() == "Stand");
    res = r.tool("object_add", {{"type", "box"}, {"name", "Arm"}, {"parent", "Stand"},
                                {"size", QJsonObject{{"x", 400}, {"y", 50}, {"z", 50}}}});
    CHECK(!isError(res));
    res = r.tool("joint_add", {{"parent", "Stand"}, {"child", "Arm"}, {"axis", QJsonObject{{"y", 1}}},
                               {"min", -90}, {"max", 90}, {"name", "Swing"}});
    CHECK(!isError(res) && structured(res).value("actuator").toObject().value("name").toString() == "Swing");
    CHECK(text(r.tool("scene_check")).contains("\"ok\":true"));
    // A move waits until it is done
    res = r.tool("robot_move_joints", {{"joints", QJsonObject{{"Swing", 45}}}});
    CHECK(!isError(res) && structured(res).value("state").toString() == "done");
    CHECK_NEAR(structured(r.tool("actuator_get", {{"name", "Swing"}})).value("value").toDouble(), 45, 1e-6);
    // A linear move of the robot, relative
    const double y0 = structured(r.tool("tool_pose", {{"robot", r.robot}})).value("y").toDouble();
    res = r.tool("tool_move_linear", {{"robot", r.robot}, {"target", QJsonObject{{"y", -50}}}, {"relative", true}});
    CHECK(!isError(res));
    CHECK_NEAR(structured(r.tool("tool_pose", {{"robot", r.robot}})).value("y").toDouble(), y0 - 50, 0.5);

    // Errors come back as tool errors with a hint
    res = r.tool("object_set", {{"object", "Arm"}, {"name", "Arm2"}});
    CHECK(isError(res) && text(res).startsWith("simulation_active") && text(res).contains("sim_reset"));
    res = r.tool("object_get", {{"object", "Nothing"}});
    CHECK(isError(res) && text(res).contains("not_found") && text(res).contains("Hint"));
    res = r.tool("object_get", {});
    CHECK(isError(res) && text(res).contains("missing argument \"object\""));
    CHECK(!isError(r.tool("sim_reset")));
    CHECK(!isError(r.tool("object_set", {{"object", "Arm"}, {"name", "Arm2"}})));
}

TEST(mcpMovesAreCappedProgressAndCancel) {
    Rig r;
    r.initialize();
    r.sim.setSpeedFactor(0.05);   // the move takes long in real time
    r.server.setMaxWait(1);
    QJsonObject res = r.tool("robot_move_joints", {{"robot", r.robot}, {"joints", QJsonObject{{r.robot + "1", 120}}}});
    // The robot's first actuator may be named after the robot: find it
    if (isError(res)) {
        const QJsonArray joints = structured(r.tool("robot_info", {{"robot", r.robot}})).value("joints").toArray();
        res = r.tool("robot_move_joints", {{"robot", r.robot},
                                           {"joints", QJsonObject{{joints.first().toObject().value("name").toString(), 120}}}});
    }
    CHECK(!isError(res));
    CHECK(structured(res).value("state").toString() == "running");
    CHECK(structured(res).value("note").toString().contains("motion_wait"));
    const int motion = structured(res).value("motion").toInt();
    CHECK(r.request("tools/call", {{"name", "motion_cancel"}, {"arguments", QJsonObject{{"motion", motion}}}})
              .value("result").toObject().value("isError").toBool() == false);
    CHECK(structured(r.tool("motion_status", {{"motion", motion}})).value("state").toString() == "cancelled");

    // Progress while waiting, and a cancelled request cancels its motion
    r.server.setMaxWait(30);
    const QJsonArray joints = structured(r.tool("robot_info", {{"robot", r.robot}})).value("joints").toArray();
    const QString j1 = joints.first().toObject().value("name").toString();
    r.out.clear();
    const int id = r.send("tools/call", {{"name", "robot_move_joints"},
                                         {"arguments", QJsonObject{{"joints", QJsonObject{{j1, -60}}}}},
                                         {"_meta", QJsonObject{{"progressToken", "p1"}}}});
    QElapsedTimer t;
    t.start();
    bool progressed = false;
    while (t.elapsed() < 5000 && !progressed) {
        for (const QJsonObject& m : r.out)
            progressed |= m.value("method").toString() == "notifications/progress" &&
                          m.value("params").toObject().value("progressToken").toString() == "p1";
        QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
    }
    CHECK(progressed);
    r.server.handle(QJsonObject{{"jsonrpc", "2.0"}, {"method", "notifications/cancelled"},
                                {"params", QJsonObject{{"requestId", id}}}});
    // No answer for the cancelled request, and the motion was cancelled
    QCoreApplication::processEvents(QEventLoop::AllEvents, 50);
    bool answered = false;
    for (const QJsonObject& m : r.out) answered |= m.value("id").toInt() == id && !m.contains("method");
    CHECK(!answered);
    const QJsonObject st = structured(r.tool("motion_status", {{"motion", motion + 1}}));
    CHECK(st.value("state").toString() == "cancelled");
}

TEST(mcpResourcesAndPrompts) {
    Rig r;
    r.initialize();
    const QJsonArray list = r.request("resources/list").value("result").toObject().value("resources").toArray();
    QStringList uris;
    for (const QJsonValue& v : list) uris << v.toObject().value("uri").toString();
    CHECK(uris.contains("motionstudio://protocol") && uris.contains("motionstudio://scene"));
    QJsonObject read = r.request("resources/read", {{"uri", "motionstudio://protocol"}});
    CHECK(read.value("result").toObject().value("contents").toArray().first().toObject().value("text").toString()
              .contains("wire protocol"));
    read = r.request("resources/read", {{"uri", "motionstudio://scene"}});
    CHECK(read.value("result").toObject().value("contents").toArray().first().toObject().value("text").toString()
              .contains("robots"));
    const int rootId = structured(r.tool("object_get", {{"object", r.robot}})).value("id").toInt();
    read = r.request("resources/read", {{"uri", QString("motionstudio://object/%1").arg(rootId)}});
    CHECK(read.value("result").toObject().value("contents").toArray().first().toObject().value("text").toString()
              .contains(r.robot));
    CHECK(r.request("resources/read", {{"uri", "motionstudio://nothing"}}).contains("error"));
    CHECK(!r.request("resources/templates/list").value("result").toObject().value("resourceTemplates").toArray().isEmpty());

    const QJsonArray prompts = r.request("prompts/list").value("result").toObject().value("prompts").toArray();
    CHECK(prompts.size() >= 3);
    const QJsonObject p = r.request("prompts/get", {{"name", "build_twin_from_step"},
                                                    {"arguments", QJsonObject{{"path", "/tmp/x.stp"}}}});
    CHECK(p.value("result").toObject().value("messages").toArray().first().toObject().value("content").toObject()
              .value("text").toString().contains("/tmp/x.stp"));
    CHECK(r.request("prompts/get", {{"name", "build_twin_from_step"}}).contains("error"));
}

// The stdio program, end to end: it starts a headless engine and drives it
namespace {
struct HttpReply {
    int status = 0;
    QHash<QByteArray, QByteArray> headers;
    QByteArray body;
};

// One HTTP request on its own connection; reads until the answer is complete
// (Content-Length) or the server closes (an SSE stream)
HttpReply http(quint16 port, const QByteArray& method, const QByteArray& body = {},
               const QList<QPair<QByteArray, QByteArray>>& headers = {}, const QByteArray& path = "/mcp") {
    QTcpSocket s;
    s.connectToHost(QHostAddress::LocalHost, port);
    HttpReply r;
    QElapsedTimer t;
    t.start();
    while (s.state() != QAbstractSocket::ConnectedState && t.elapsed() < 3000) QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
    QByteArray req = method + " " + path + " HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: " + QByteArray::number(body.size()) + "\r\n";
    for (const auto& [k, v] : headers) req += k + ": " + v + "\r\n";
    s.write(req + "\r\n" + body);
    QByteArray buf;
    while (t.elapsed() < 30000) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
        buf += s.readAll();
        const qsizetype end = buf.indexOf("\r\n\r\n");
        if (end >= 0) {
            const QList<QByteArray> lines = buf.left(end).split('\n');
            r.status = lines.value(0).split(' ').value(1).toInt();
            for (int i = 1; i < lines.size(); ++i) {
                const qsizetype c = lines[i].indexOf(':');
                if (c > 0) r.headers[lines[i].left(c).trimmed().toLower()] = lines[i].mid(c + 1).trimmed();
            }
            if (r.headers.contains("content-length")) {
                const qsizetype n = r.headers["content-length"].toLongLong();
                if (buf.size() >= end + 4 + n) { r.body = buf.mid(end + 4, n); return r; }
            } else if (s.state() != QAbstractSocket::ConnectedState) {
                r.body = buf.mid(end + 4);
                return r;
            }
        }
    }
    return r;
}

QJsonObject jsonOf(const QByteArray& b) { return QJsonDocument::fromJson(b).object(); }
QByteArray rpc(int id, const QString& method, const QJsonObject& params = {}) {
    QJsonObject m{{"jsonrpc", "2.0"}, {"method", method}, {"params", params}};
    if (id) m["id"] = id;
    return QJsonDocument(m).toJson(QJsonDocument::Compact);
}
} // namespace

TEST(mcpHttpSessionsJsonSseAndSecurity) {
    SceneGraph g;
    SimulationEngine sim(&g);
    ApiServer api(&g, &sim);
    robot::build(g, robot::defaultSpec(robot::Kind::Articulated));
    sim.setSpeedFactor(20);
    AppHost host(&api);
    QTcpServer probe;
    probe.listen(QHostAddress::LocalHost, 0);
    const quint16 port = probe.serverPort();
    probe.close();
    CHECK(host.start(port));
    CHECK(host.url() == QString("http://127.0.0.1:%1/mcp").arg(port));
    const QList<QPair<QByteArray, QByteArray>> json{{"Content-Type", "application/json"}, {"Accept", "application/json, text/event-stream"}};

    // initialize starts a session
    HttpReply r = http(port, "POST", rpc(1, "initialize", {{"protocolVersion", "2025-06-18"}, {"capabilities", QJsonObject{}},
                                                         {"clientInfo", QJsonObject{{"name", "http-test"}, {"version", "1"}}}}), json);
    CHECK(r.status == 200);
    const QByteArray sid = r.headers.value("mcp-session-id");
    CHECK(!sid.isEmpty());
    CHECK(jsonOf(r.body).value("result").toObject().value("protocolVersion").toString() == "2025-06-18");
    CHECK(host.sessionCount() == 1);
    auto withSession = json + QList<QPair<QByteArray, QByteArray>>{{"Mcp-Session-Id", sid}, {"MCP-Protocol-Version", "2025-06-18"}};
    CHECK(http(port, "POST", rpc(0, "notifications/initialized"), withSession).status == 202);

    // Plain JSON answers
    r = http(port, "POST", rpc(2, "tools/list"), withSession);
    CHECK(r.status == 200 && r.headers.value("content-type") == "application/json");
    const QJsonArray tools = jsonOf(r.body).value("result").toObject().value("tools").toArray();
    bool status = false;
    for (const QJsonValue& t : tools) status |= t.toObject().value("name").toString() == "studio_status";
    CHECK(status && tools.size() > 100);
    r = http(port, "POST", rpc(3, "tools/call", {{"name", "studio_status"}, {"arguments", QJsonObject{}}}), withSession);
    const QJsonObject st = jsonOf(r.body).value("result").toObject().value("structuredContent").toObject();
    CHECK(st.value("connected").toBool() && st.value("scene").toObject().value("objects").toInt() > 5);

    // With a progress token: an SSE stream with progress, then the answer
    const QString robotName = ApiServer::findRobots(g).front().name;
    r = http(port, "POST", rpc(4, "tools/call", {{"name", "robot_move_joints"},
                                                 {"arguments", QJsonObject{{"robot", robotName}, {"joints", QJsonObject{{"A1", 30}}}}},
                                                 {"_meta", QJsonObject{{"progressToken", "p1"}}}}), withSession);
    CHECK(r.status == 200 && r.headers.value("content-type") == "text/event-stream");
    const QList<QByteArray> events = r.body.split('\n');
    int progress = 0;
    QJsonObject final;
    for (const QByteArray& line : events) {
        if (!line.startsWith("data: ")) continue;
        const QJsonObject m = jsonOf(line.mid(6));
        if (m.value("method").toString() == "notifications/progress") ++progress;
        if (m.value("id").toInt() == 4) final = m;
    }
    CHECK(progress >= 1);
    CHECK(!final.value("result").toObject().value("isError").toBool());

    // Mistakes and refusals
    CHECK(http(port, "POST", rpc(5, "tools/list"), json).status == 400);                                       // no session
    CHECK(http(port, "POST", rpc(5, "tools/list"), json + QList<QPair<QByteArray, QByteArray>>{{"Mcp-Session-Id", "nope"}}).status == 404);
    CHECK(http(port, "GET", {}, withSession).status == 405);
    CHECK(http(port, "POST", rpc(6, "tools/list"), withSession, "/other").status == 404);
    CHECK(http(port, "POST", "[1,2]", withSession).status == 400);
    CHECK(http(port, "POST", rpc(7, "tools/list"), withSession + QList<QPair<QByteArray, QByteArray>>{{"Origin", "http://evil.example"}}).status == 403);
    r = http(port, "POST", rpc(8, "tools/list"), withSession + QList<QPair<QByteArray, QByteArray>>{{"Origin", "http://localhost:6274"}});
    CHECK(r.status == 200 && r.headers.value("access-control-allow-origin") == "http://localhost:6274");
    CHECK(http(port, "OPTIONS", {}, {{"Origin", "http://localhost:6274"}}).status == 204);
    CHECK(http(port, "POST", rpc(9, "ping"), json + QList<QPair<QByteArray, QByteArray>>{{"Mcp-Session-Id", sid}, {"MCP-Protocol-Version", "1999-01-01"}}).status == 400);

    // Toolsets apply to open sessions
    host.setToolsets({"objects"});
    r = http(port, "POST", rpc(10, "tools/list"), withSession);
    CHECK(jsonOf(r.body).value("result").toObject().value("tools").toArray().size() < 30);
    host.setToolsets({});

    // DELETE ends the session
    CHECK(http(port, "DELETE", {}, withSession).status == 200);
    CHECK(host.sessionCount() == 0);
    CHECK(http(port, "POST", rpc(11, "tools/list"), withSession).status == 404);

    // A token
    host.stop();
    CHECK(host.start(port, QHostAddress::LocalHost, "s3cret"));
    const QByteArray init = rpc(1, "initialize", {{"protocolVersion", "2025-06-18"}, {"capabilities", QJsonObject{}},
                                                   {"clientInfo", QJsonObject{{"name", "t"}, {"version", "1"}}}});
    CHECK(http(port, "POST", init, json).status == 401);
    CHECK(http(port, "POST", init, json + QList<QPair<QByteArray, QByteArray>>{{"Authorization", "Bearer s3cret"}}).status == 200);
    host.stop();
}

TEST(mcpStdioEndToEnd) {
    QProcess p;
    p.setProgram(QString(MS_BUILD_DIR) + "/motionstudio-mcp");
    p.setArguments({"--port", "1"});   // nothing answers there: the agent has to start an engine
    p.start();
    CHECK(p.waitForStarted(5000));
    int next = 1;
    QByteArray buf;
    auto call = [&](const QString& method, const QJsonObject& params, int ms = 60000) {
        const int id = next++;
        p.write(QJsonDocument(QJsonObject{{"jsonrpc", "2.0"}, {"id", id}, {"method", method}, {"params", params}})
                    .toJson(QJsonDocument::Compact) + '\n');
        QElapsedTimer t;
        t.start();
        while (t.elapsed() < ms) {
            p.waitForReadyRead(50);
            buf += p.readAllStandardOutput();
            int nl;
            while ((nl = buf.indexOf('\n')) >= 0) {
                const QJsonObject o = QJsonDocument::fromJson(buf.left(nl)).object();
                buf.remove(0, nl + 1);
                if (o.value("id").toInt() == id && !o.contains("method")) return o;
            }
        }
        return QJsonObject{};
    };
    auto tool = [&](const QString& name, const QJsonObject& args = {}) {
        return call("tools/call", {{"name", name}, {"arguments", args}}).value("result").toObject();
    };
    const QJsonObject init = call("initialize", {{"protocolVersion", "2025-03-26"}, {"clientInfo", QJsonObject{{"name", "e2e"}}}});
    CHECK(init.value("result").toObject().value("protocolVersion").toString() == "2025-03-26");
    p.write("{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}\n");
    const QJsonArray tools = call("tools/list", {}).value("result").toObject().value("tools").toArray();
    CHECK(tools.size() > 60);

    QJsonObject st = tool("studio_status");
    CHECK(structured(st).value("connected").toBool() == false);
    CHECK(isError(tool("scene_info")) );
    st = tool("studio_start_headless", {{"robotPreset", "6-axis"}, {"speed", 20}});
    CHECK(!isError(st) && structured(st).value("connected").toBool());
    CHECK(structured(st).value("capabilities").toObject().value("app").toBool() == false);
    const QJsonArray robots = structured(tool("scene_robots")).value("result").toArray();
    CHECK(robots.size() == 1);
    const QString robot = robots.first().toObject().value("name").toString();
    const QJsonObject m = tool("tool_move_linear", {{"robot", robot}, {"target", QJsonObject{{"z", 30}}}, {"relative", true}});
    CHECK(!isError(m) && structured(m).value("state").toString() == "done");
    // An app-window method says so
    // (view tools come later; the API answers not_available for them)
    CHECK(!isError(tool("studio_stop_headless")));
    CHECK(structured(tool("studio_status")).value("connected").toBool() == false);
    p.closeWriteChannel();
    CHECK(p.waitForFinished(5000));
    CHECK(p.exitCode() == 0);
}

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    app.setApplicationVersion(MS_VERSION);
    const QString filter = argc > 1 ? QString(argv[1]) : QString();
    int run = 0;
    for (const Test& t : registry()) {
        if (!filter.isEmpty() && !QString(t.name).contains(filter)) continue;
        const int before = g_failures;
        t.fn();
        ++run;
        std::printf("%s %s\n", g_failures == before ? "ok  " : "FAIL", t.name);
    }
    std::printf("\n%d tests, %d checks, %d failures\n", run, g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
