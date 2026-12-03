#include "McpServer.h"
#include "Backend.h"
#include <QCoreApplication>
#include <QDateTime>
#include <QJsonArray>
#include <QJsonDocument>
#include <QTimer>

namespace mcp {

namespace {

constexpr int kParseError = -32700, kInvalidRequest = -32600, kMethodNotFound = -32601,
              kInvalidParams = -32602;

QString idKey(const QJsonValue& id) {
    return id.isString() ? "s:" + id.toString() : "n:" + QString::number(id.toDouble(), 'g', 17);
}

QString compact(const QJsonValue& v) {
    if (v.isObject()) return QString::fromUtf8(QJsonDocument(v.toObject()).toJson(QJsonDocument::Compact));
    if (v.isArray()) return QString::fromUtf8(QJsonDocument(v.toArray()).toJson(QJsonDocument::Compact));
    if (v.isString()) return v.toString();
    if (v.isBool()) return v.toBool() ? "true" : "false";
    if (v.isDouble()) return QString::number(v.toDouble(), 'g', 12);
    return "null";
}

} // namespace

// ── ToolCall ─────────────────────────────────────────────────────────────────

Backend* ToolCall::backend() const { return server ? server->backend() : nullptr; }

void ToolCall::api(const QString& method, const QJsonObject& params, std::function<void(const QJsonObject&)> done) {
    Backend* b = backend();
    if (!b) return fail("no MotionStudio connection");
    std::weak_ptr<ToolCall> self = shared_from_this();
    b->call(method, params, [self, done = std::move(done)](const QJsonObject& reply) {
        auto c = self.lock();
        if (!c || c->m_answered) return;
        done(reply);
    });
}

void ToolCall::progress(double p, double total, const QString& message) {
    if (progressToken.isNull() || progressToken.isUndefined() || m_answered || !server) return;
    QJsonObject params{{"progressToken", progressToken}, {"progress", p}};
    if (total > 0) params["total"] = total;
    if (!message.isEmpty()) params["message"] = message;
    server->notify("notifications/progress", params, requestId);
}

void ToolCall::finish(const QJsonValue& result) {
    QJsonObject structured = result.isObject() ? result.toObject() : QJsonObject{{"result", result}};
    finishContent(QJsonArray{QJsonObject{{"type", "text"}, {"text", compact(result)}}}, structured);
}

void ToolCall::finishContent(const QJsonArray& content, const QJsonObject& structured) {
    QJsonObject r{{"content", content}};
    if (!structured.isEmpty()) r["structuredContent"] = structured;
    answer(r);
}

void ToolCall::fail(const QString& message) {
    answer(QJsonObject{{"content", QJsonArray{QJsonObject{{"type", "text"}, {"text", message}}}}, {"isError", true}});
}

void ToolCall::failApi(const QJsonObject& error) {
    const QString code = error.value("code").toString();
    QString text = QString("%1: %2").arg(code, error.value("message").toString());
    const QString hint = McpServer::hintFor(code);
    if (!hint.isEmpty()) text += "\nHint: " + hint;
    QJsonObject structured{{"error", error}};
    answer(QJsonObject{{"content", QJsonArray{QJsonObject{{"type", "text"}, {"text", text}}}},
                       {"structuredContent", structured}, {"isError", true}});
}

void ToolCall::answer(const QJsonObject& result) {
    if (m_answered) return;
    m_answered = true;
    auto keep = shared_from_this();   // the server drops its reference while answering
    if (server) server->finished(this, result);
}

// ── Server ───────────────────────────────────────────────────────────────────

McpServer::McpServer(Backend* backend, QObject* parent) : QObject(parent), m_backend(backend) {}
McpServer::~McpServer() = default;

void McpServer::setBackend(Backend* backend) { m_backend = backend; }

const QStringList& McpServer::supportedVersions() {
    static const QStringList v = {"2025-11-25", "2025-06-18", "2025-03-26", "2024-11-05"};
    return v;
}

QString McpServer::instructions() {
    return QStringLiteral(
        "MotionStudio is a digital-twin and robot simulator. These tools drive the MotionStudio the user has open "
        "(or a headless engine): build scenes from CAD, add joints, physics, sensors and automation, run the "
        "simulation, move robots and read results.\n"
        "- Units: lengths mm, angles degrees, times seconds; Y is up. Poses are {x, y, z, rx, ry, rz} (Euler XYZ, degrees).\n"
        "- Start with studio_status (or scene_info) to see what is open. If MotionStudio isn't running, ask the "
        "user, then use studio_launch_app (with a window) or studio_start_headless (without).\n"
        "- Objects are named by name, path (\"Cell/Robot\") or #id; replies carry ids, prefer them.\n"
        "- The scene can't be edited while the simulation is active: call sim_reset first. Call scene_check "
        "before sim_play to see what would stop it.\n"
        "- Moves wait until done (up to a limit, then they report the motion id: use motion_wait).\n"
        "- Automation expressions are in the automation's own units (metres for slides, degrees for revolute joints).\n"
        "- Don't throw away the user's unsaved work: scene_new/scene_open need discard: true then; ask first.\n"
        "- The protocol resource motionstudio://protocol documents every parameter.");
}

QString McpServer::hintFor(const QString& code) {
    if (code == "simulation_active") return "Call sim_reset first: the scene can only change while the simulation is reset.";
    if (code == "not_available") return "This needs the MotionStudio app window. Use studio_launch_app (ask the user), or work without it.";
    if (code == "not_running" || code == "disconnected")
        return "MotionStudio isn't reachable. Ask the user, then call studio_launch_app (opens the app) or "
               "studio_start_headless (an engine without a window), or studio_connect if it uses another port.";
    if (code == "unsaved") return "The open project has unsaved changes: save it with scene_save, or pass discard: true if the user agrees to lose them.";
    if (code == "ambiguous") return "Several objects match: name it by path or by #id (scene_objects lists them).";
    if (code == "not_found") return "Check the names with scene_info, scene_objects or scene_robots.";
    if (code == "simulation") return "Call scene_check to list what stops the simulation, and fix those first.";
    if (code == "step_unavailable") return "STEP import needs OpenCASCADE: the user can install it in MotionStudio under Tools › STEP Import Support.";
    if (code == "out_of_reach") return "Try a target closer to the robot (robot_info gives its joints; tool_pose its current pose).";
    if (code == "timeout") return "It is still going on: wait again (motion_wait, sim_wait) or check the state.";
    return {};
}

void McpServer::addTools(std::vector<Tool> tools) {
    for (Tool& t : tools) {
        auto it = std::find_if(m_tools.begin(), m_tools.end(), [&](const Tool& o) { return o.name == t.name; });
        if (it != m_tools.end()) *it = std::move(t);
        else m_tools.push_back(std::move(t));
    }
    toolsChanged();
}

void McpServer::setToolsets(const QStringList& enabled) { m_toolsets = enabled; toolsChanged(); }
void McpServer::setExcludedTools(const QStringList& names) { m_excluded = names; toolsChanged(); }
void McpServer::setReadOnly(bool readOnly) { m_readOnly = readOnly; toolsChanged(); }

void McpServer::toolsChanged() {
    if (m_initialized) notify("notifications/tools/list_changed", {});
}

std::vector<const Tool*> McpServer::visibleTools() const {
    std::vector<const Tool*> out;
    for (const Tool& t : m_tools) {
        if (t.toolset != "session" && !m_toolsets.isEmpty() && !m_toolsets.contains(t.toolset)) continue;
        if (m_excluded.contains(t.name)) continue;
        if (m_readOnly && !t.readOnly) continue;
        out.push_back(&t);
    }
    return out;
}

const Tool* McpServer::findTool(const QString& name) const {
    for (const Tool* t : visibleTools()) if (t->name == name) return t;
    return nullptr;
}

void McpServer::send(const QJsonObject& msg, const QJsonValue& related) {
    if (m_out) m_out(msg, related);
}

void McpServer::notify(const QString& method, const QJsonObject& params, const QJsonValue& related) {
    QJsonObject msg{{"jsonrpc", "2.0"}, {"method", method}};
    if (!params.isEmpty()) msg["params"] = params;
    send(msg, related);
}

void McpServer::resourceChanged(const QString& uri) {
    if (m_subscribed.contains(uri)) notify("notifications/resources/updated", {{"uri", uri}});
}

void McpServer::reply(const QJsonValue& id, const QJsonValue& result) {
    send(QJsonObject{{"jsonrpc", "2.0"}, {"id", id}, {"result", result}}, id);
}

void McpServer::replyError(const QJsonValue& id, int code, const QString& message) {
    send(QJsonObject{{"jsonrpc", "2.0"}, {"id", id.isUndefined() ? QJsonValue() : id},
                     {"error", QJsonObject{{"code", code}, {"message", message}}}}, id);
}

void McpServer::handleText(const QByteArray& text) {
    QJsonParseError err;
    const QJsonDocument doc = QJsonDocument::fromJson(text, &err);
    if (err.error != QJsonParseError::NoError) return replyError(QJsonValue(), kParseError, err.errorString());
    if (doc.isArray()) {
        for (const QJsonValue& v : doc.array())
            if (v.isObject()) handle(v.toObject());
            else replyError(QJsonValue(), kInvalidRequest, "a batch holds JSON-RPC objects");
        return;
    }
    if (!doc.isObject()) return replyError(QJsonValue(), kInvalidRequest, "not a JSON-RPC message");
    handle(doc.object());
}

void McpServer::handle(const QJsonObject& msg) {
    const QString method = msg.value("method").toString();
    const QJsonValue id = msg.value("id");
    const bool isRequest = msg.contains("id") && !method.isEmpty();
    const QJsonObject params = msg.value("params").toObject();

    if (method.isEmpty()) return;   // a response to something we sent: we send no requests
    if (!isRequest) {
        if (method == "notifications/initialized") {
            m_initialized = true;
            emit initializedChanged(m_clientName);
        } else if (method == "notifications/cancelled") {
            auto it = m_calls.find(idKey(params.value("requestId")));
            if (it != m_calls.end()) if (auto c = it->second) {
                c->m_cancelled = true;
                if (c->onCancel) c->onCancel();
                c->m_answered = true;   // no answer is sent for a cancelled request
                emit toolCalled(c->tool ? c->tool->name : QString(), "cancelled");
                m_calls.erase(it);
            }
        }
        return;
    }
    if (method == "initialize") return onInitialize(id, params);
    if (method == "ping") return reply(id, QJsonObject{});
    if (method == "tools/list") return onToolsList(id, params);
    if (method == "tools/call") return onToolsCall(id, params);
    if (method == "resources/list") return onResourcesList(id);
    if (method == "resources/read") return onResourcesRead(id, params);
    if (method == "resources/templates/list") {
        QJsonArray list;
        for (const ResourceTemplate& t : m_templates)
            list.append(QJsonObject{{"uriTemplate", t.uriTemplate}, {"name", t.name}, {"title", t.title},
                                    {"description", t.description}, {"mimeType", t.mimeType}});
        return reply(id, QJsonObject{{"resourceTemplates", list}});
    }
    if (method == "resources/subscribe" || method == "resources/unsubscribe") {
        const QString uri = params.value("uri").toString();
        if (method == "resources/subscribe") m_subscribed.insert(uri);
        else m_subscribed.remove(uri);
        return reply(id, QJsonObject{});
    }
    if (method == "prompts/list") return onPromptsList(id);
    if (method == "prompts/get") return onPromptsGet(id, params);
    if (method == "logging/setLevel") return reply(id, QJsonObject{});
    if (method == "completion/complete")
        return reply(id, QJsonObject{{"completion", QJsonObject{{"values", QJsonArray{}}, {"hasMore", false}}}});
    replyError(id, kMethodNotFound, QString("there is no method \"%1\"").arg(method));
}

void McpServer::onInitialize(const QJsonValue& id, const QJsonObject& params) {
    const QString asked = params.value("protocolVersion").toString();
    m_version = supportedVersions().contains(asked) ? asked : supportedVersions().front();
    const QJsonObject info = params.value("clientInfo").toObject();
    m_clientName = info.value("name").toString();
    if (m_backend && !m_clientName.isEmpty()) m_backend->setClientName("mcp: " + m_clientName);
    QJsonObject caps{
        {"tools", QJsonObject{{"listChanged", true}}},
        {"resources", QJsonObject{{"subscribe", true}, {"listChanged", false}}},
        {"prompts", QJsonObject{{"listChanged", false}}},
        {"logging", QJsonObject{}},
    };
    reply(id, QJsonObject{
        {"protocolVersion", m_version},
        {"capabilities", caps},
        {"serverInfo", QJsonObject{{"name", "motionstudio"}, {"title", "MotionStudio"},
                                   {"version", QCoreApplication::applicationVersion()}}},
        {"instructions", instructions()},
    });
}

void McpServer::onToolsList(const QJsonValue& id, const QJsonObject&) {
    QJsonArray list;
    for (const Tool* t : visibleTools()) list.append(t->toJson());
    reply(id, QJsonObject{{"tools", list}});
}

void McpServer::onToolsCall(const QJsonValue& id, const QJsonObject& params) {
    const QString name = params.value("name").toString();
    const Tool* tool = findTool(name);
    if (!tool) return replyError(id, kInvalidParams, QString("there is no tool \"%1\"").arg(name));
    const QJsonValue argsV = params.value("arguments");
    if (!argsV.isUndefined() && !argsV.isNull() && !argsV.isObject())
        return replyError(id, kInvalidParams, "\"arguments\" must be an object");

    auto call = std::make_shared<ToolCall>();
    call->args = argsV.toObject();
    call->tool = tool;
    call->requestId = id;
    call->progressToken = params.value("_meta").toObject().value("progressToken");
    call->server = this;
    m_calls[idKey(id)] = call;

    // Required arguments: a tool error the agent can fix
    const QJsonArray required = tool->schema.value("required").toArray();
    for (const QJsonValue& r : required)
        if (!call->args.contains(r.toString()))
            return call->fail(QString("missing argument \"%1\" (see the tool's input schema)").arg(r.toString()));

    // Every call has a deadline, so an agent is never left waiting forever
    const int timeout = tool->timeout > 0 ? tool->timeout : m_timeout;
    std::weak_ptr<ToolCall> weak = call;
    QTimer::singleShot(timeout * 1000, this, [weak, timeout] {
        if (auto c = weak.lock(); c && !c->answered())
            c->fail(QString("no answer within %1 s; it may still be going on in MotionStudio").arg(timeout));
    });
    if (tool->run) tool->run(call);
    else runApiTool(call);
}

void McpServer::runApiTool(std::shared_ptr<ToolCall> call) {
    const Tool* tool = call->tool;
    QJsonObject params = tool->mapArgs ? tool->mapArgs(call->args) : call->args;
    const bool waitForIt = tool->motion && params.value("wait").toBool(true);
    if (tool->motion) params["wait"] = false;   // the server waits itself: capped, with progress and cancel
    const qint64 started = QDateTime::currentMSecsSinceEpoch();

    // A long answer without motion (STEP import, waits): progress now and then
    // so the client knows it is alive
    if (!tool->motion && !call->progressToken.isNull() && !call->progressToken.isUndefined()) {
        auto* beat = new QTimer(this);
        std::weak_ptr<ToolCall> weak = call;
        int* n = new int(0);
        connect(beat, &QTimer::timeout, this, [beat, weak, n] {
            auto c = weak.lock();
            if (!c || c->answered()) { beat->deleteLater(); delete n; return; }
            c->progress(++*n, -1, "working…");
        });
        beat->start(2000);
    }

    std::weak_ptr<ToolCall> weak = call;
    call->api(tool->method, params, [this, weak, waitForIt, started](const QJsonObject& reply) {
        auto c = weak.lock();
        if (!c) return;
        if (reply.contains("error")) return c->failApi(reply.value("error").toObject());
        const QJsonValue result = reply.value("result");
        if (!waitForIt) return c->finish(result);
        const int motion = result.toObject().value("motion").toInt(-1);
        if (motion < 0) return c->finish(result);
        c->onCancel = [this, motion] {
            if (m_backend) m_backend->call("motion.cancel", {{"motion", motion}}, [](const QJsonObject&) {});
        };
        waitForMotion(c, motion, started);
    });
}

// Polls the motion until it ends (or the wait limit), reporting progress
void McpServer::waitForMotion(std::shared_ptr<ToolCall> call, int motion, qint64 startedMs) {
    std::weak_ptr<ToolCall> weak = call;
    call->api("motion.status", {{"motion", motion}}, [this, weak, motion, startedMs](const QJsonObject& reply) {
        auto c = weak.lock();
        if (!c) return;
        if (reply.contains("error")) return c->failApi(reply.value("error").toObject());
        QJsonObject st = reply.value("result").toObject();
        const QString state = st.value("state").toString();
        if (state == "done") return c->finish(st);
        if (state == "failed" || state == "cancelled")
            return c->failApi(QJsonObject{{"code", st.value("code").toString(state)},
                                          {"message", st.value("error").toString("the motion " + state)},
                                          {"motion", motion}});
        c->progress(st.value("progress").toDouble(), 1, QString("motion %1 %2").arg(motion).arg(state));
        if (QDateTime::currentMSecsSinceEpoch() - startedMs > qint64(m_maxWait) * 1000) {
            st["note"] = QString("still %1 after %2 s: call motion_wait with motion %3 to wait for the end, "
                                 "or motion_cancel to stop it").arg(state).arg(m_maxWait).arg(motion);
            return c->finish(st);
        }
        QTimer::singleShot(200, this, [this, weak, motion, startedMs] {
            if (auto c2 = weak.lock(); c2 && !c2->answered()) waitForMotion(c2, motion, startedMs);
        });
    });
}

void McpServer::finished(ToolCall* call, const QJsonObject& result) {
    if (call->m_cancelled) return;
    m_calls.erase(idKey(call->requestId));
    reply(call->requestId, result);
    emit toolCalled(call->tool ? call->tool->name : QString(),
                    result.value("isError").toBool() ? "error" : "ok");
}

void McpServer::onResourcesList(const QJsonValue& id) {
    QJsonArray list;
    for (const Resource& r : m_resources)
        list.append(QJsonObject{{"uri", r.uri}, {"name", r.name}, {"title", r.title},
                                {"description", r.description}, {"mimeType", r.mimeType}});
    reply(id, QJsonObject{{"resources", list}});
}

void McpServer::onResourcesRead(const QJsonValue& id, const QJsonObject& params) {
    const QString uri = params.value("uri").toString();
    auto done = [this, id, uri](const QString& mime) {
        return [this, id, uri, mime](const QString& text) {
            reply(id, QJsonObject{{"contents", QJsonArray{QJsonObject{{"uri", uri}, {"mimeType", mime}, {"text", text}}}}});
        };
    };
    auto fail = [this, id](const QString& message) { replyError(id, kInvalidParams, message); };
    for (const Resource& r : m_resources)
        if (r.uri == uri) return r.read(this, done(r.mimeType), fail);
    for (const ResourceTemplate& t : m_templates)
        if (uri.startsWith(t.prefix)) return t.read(this, uri.mid(t.prefix.size()), done(t.mimeType), fail);
    replyError(id, -32002, QString("there is no resource %1").arg(uri));
}

void McpServer::onPromptsList(const QJsonValue& id) {
    QJsonArray list;
    for (const Prompt& p : m_prompts) {
        QJsonArray args;
        for (const Prompt::Arg& a : p.args)
            args.append(QJsonObject{{"name", a.name}, {"description", a.description}, {"required", a.required}});
        list.append(QJsonObject{{"name", p.name}, {"title", p.title}, {"description", p.description}, {"arguments", args}});
    }
    reply(id, QJsonObject{{"prompts", list}});
}

void McpServer::onPromptsGet(const QJsonValue& id, const QJsonObject& params) {
    const QString name = params.value("name").toString();
    for (const Prompt& p : m_prompts) {
        if (p.name != name) continue;
        const QJsonObject args = params.value("arguments").toObject();
        for (const Prompt::Arg& a : p.args)
            if (a.required && args.value(a.name).toString().isEmpty())
                return replyError(id, kInvalidParams, QString("the prompt needs \"%1\"").arg(a.name));
        return reply(id, QJsonObject{
            {"description", p.description},
            {"messages", QJsonArray{QJsonObject{{"role", "user"},
                                                {"content", QJsonObject{{"type", "text"}, {"text", p.text(args)}}}}}}});
    }
    replyError(id, kInvalidParams, QString("there is no prompt \"%1\"").arg(name));
}

} // namespace mcp
