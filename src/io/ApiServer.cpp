#include "ApiServer.h"
#include "TcpListen.h"
#include "ApiCommon.h"
#include "../core/Catalog.h"
#include "../automation/Kinematics.h"
#include "../physics/SimulationEngine.h"
#include "../robot/Gait.h"
#include "../scene/SceneGraph.h"
#include "../import/StepBackend.h"
#include "Ffmpeg.h"
#include "OpcUaServer.h"
#include <QCoreApplication>
#include <QJsonArray>
#include <QJsonDocument>
#include <QTcpServer>
#include <QTcpSocket>
#include <QtMath>
#include <algorithm>
#include <cmath>
#include <functional>
#include <set>

using namespace apicommon;

namespace {

constexpr int    kMaxLine = 64 << 20;          // a request longer than this closes the connection (a long take is MBs)

using MS = AutomationEngine::MotionState;

bool isTcp(const QString& name) { return name.contains("TCP", Qt::CaseInsensitive); }

// A machine's tools: frames named …TCP… that its own joints move, else (with
// two joints or more) the deepest object at the end of its longest chain, or
// where the longest chains split (a wrist carrying two fingers)
std::vector<int> toolsOf(const SceneGraph& g, int root, const std::vector<int>& joints) {
    const std::set<int> mine(joints.begin(), joints.end());
    auto ownChain = [&](int id) {
        std::vector<int> c;
        for (int j : kin::chainTo(g, id)) if (mine.count(j)) c.push_back(j);
        return c;
    };
    std::vector<int> sub, tools;
    collect(g, root, sub);
    for (int id : sub)
        if (isTcp(g.getObject(id)->name) && !ownChain(id).empty()) tools.push_back(id);
    if (!tools.empty() || joints.size() < 2) return tools;
    size_t longest = 0;
    for (int id : sub) longest = std::max(longest, ownChain(id).size());
    if (longest == 0) return tools;
    int best = -1, bestDepth = -1;
    std::vector<int> common;
    bool first = true;
    for (int id : sub) {
        const std::vector<int> c = ownChain(id);
        if (c.size() != longest) continue;
        if (first) { common = c; first = false; }
        else {
            size_t k = 0;
            while (k < common.size() && k < c.size() && common[k] == c[k]) ++k;
            common.resize(k);
        }
        int depth = 0;
        for (const SceneObject* o = g.getObject(id); o && o->id != root; o = g.getObject(o->parentId)) ++depth;
        if (depth > bestDepth) { best = id; bestDepth = depth; }
    }
    if (common.size() < longest && !common.empty()) best = g.getJoint(common.back())->childBodyId;
    if (best != -1) tools.push_back(best);
    return tools;
}

} // namespace


ApiServer::ApiServer(SceneGraph* scene, SimulationEngine* sim, QObject* parent)
    : QObject(parent), m_scene(scene), m_sim(sim)
{
    catalog::initResources();   // templates, library and help for their methods
    connect(m_sim->automation(), &AutomationEngine::scanned, this, &ApiServer::sampleTakes);
    connect(m_sim->automation(), &AutomationEngine::scanned, this, &ApiServer::checkPending);
    connect(m_sim, &SimulationEngine::activeChanged, this, [this](bool active) {
        if (!active) checkPending();
    });
}

// No signals while being destroyed: their receivers may already be gone
ApiServer::~ApiServer() { blockSignals(true); stop(); }

// ── Robots ───────────────────────────────────────────────────────────────────

QString ApiServer::pathOf(const SceneGraph& g, int id) {
    QStringList parts;
    for (const SceneObject* o = g.getObject(id); o; o = g.getObject(o->parentId)) parts.prepend(o->name);
    return parts.join('/');
}

// Joints are one machine when one hangs below another, or when their top
// joints sit on one rigid part below the scene's top (the pelvis of a
// humanoid carries its waist and both hips) or on one a joint moves (an MJCF
// walker's torso on unactuated root slides). A machine's root is the highest
// object above them that holds no other machine's joints.
std::vector<ApiServer::Robot> ApiServer::findRobots(const SceneGraph& g) {
    std::vector<int> joints;
    for (int mid : g.motorIdsSorted())
        if (const Motor* m = g.getMotor(mid); m && g.getJoint(m->jointId)) joints.push_back(m->jointId);
    if (joints.empty()) return {};

    std::map<int, int> parent;   // union-find over joint ids
    std::function<int(int)> find = [&](int j) { return parent[j] == j ? j : parent[j] = find(parent[j]); };
    auto unite = [&](int a, int b) { parent[find(a)] = find(b); };
    std::map<int, int> actuatedByChild;
    for (int j : joints) { parent[j] = j; actuatedByChild[g.getJoint(j)->childBodyId] = j; }

    // Each joint joins the nearest actuated joint above it (through followers)
    std::set<int> tops;
    for (int j : joints) {
        bool found = false;
        for (const SceneObject* o = g.getObject(g.getJoint(j)->parentBodyId); o; o = g.getObject(o->parentId)) {
            auto it = actuatedByChild.find(o->id);
            if (it != actuatedByChild.end()) { unite(j, it->second); found = true; break; }
        }
        if (!found) tops.insert(j);
    }
    auto ancestors = [&](int id) {
        std::vector<int> out;
        for (const SceneObject* o = g.getObject(id); o; o = g.getObject(o->parentId)) out.push_back(o->id);
        return out;   // self first
    };
    auto lca = [&](int a, int b) {
        if (a == -1) return b;
        const std::vector<int> aa = ancestors(a);
        for (int x : ancestors(b))
            if (std::find(aa.begin(), aa.end(), x) != aa.end()) return x;
        return -1;
    };
    // The rigid part an object belongs to: up to a joint's child or the top
    std::set<int> jointChildren;
    for (const auto& [jid, j] : g.allJoints()) jointChildren.insert(j.childBodyId);
    auto rigidRoot = [&](int id) {
        int r = id;
        for (const SceneObject* o = g.getObject(id); o; o = g.getObject(o->parentId)) {
            r = o->id;
            if (jointChildren.count(o->id)) break;
        }
        return r;
    };
    // Where each group's top joints sit
    std::map<int, int> base;   // group → lowest common ancestor of its top joints' parents
    for (int t : tops) base[find(t)] = lca(base.count(find(t)) ? base[find(t)] : -1, g.getJoint(t)->parentBodyId);
    for (bool merged = true; merged;) {
        merged = false;
        for (auto a = base.begin(); a != base.end() && !merged; ++a)
            for (auto b = std::next(a); b != base.end() && !merged; ++b) {
                const int l = lca(a->second, b->second);
                // Not on the static part they stand on (two arms on a floor),
                // but on one a joint carries (a torso riding on root slides)
                if (l == -1 || rigidRoot(a->second) != rigidRoot(b->second) || (l == rigidRoot(a->second) && !jointChildren.count(l)))
                    continue;
                unite(a->first, b->first);
                const int keep = find(a->first);
                const int at = l;
                base.erase(a->first == keep ? b->first : a->first);
                base[keep] = at;
                merged = true;
            }
    }

    std::map<int, std::vector<int>> groups;
    for (int j : joints) groups[find(j)].push_back(j);
    std::vector<Robot> out;
    for (auto& [key, members] : groups) {
        int start = base.count(key) ? base[key] : g.getJoint(members.front())->parentBodyId;
        if (!g.getObject(start)) continue;
        const std::set<int> mine(members.begin(), members.end());
        auto onlyMine = [&](int id) {
            std::vector<int> sub;
            collect(g, id, sub);
            for (int o : sub) {
                auto it = actuatedByChild.find(o);
                if (it != actuatedByChild.end() && !mine.count(it->second)) return false;
            }
            return true;
        };
        int root = start;
        // A machine on a part that carries other machines too (a turntable
        // in a cell) is named after what moves
        std::vector<int> myTops;
        for (int t : tops) if (mine.count(t)) myTops.push_back(t);
        if (!onlyMine(start) && myTops.size() == 1) root = g.getJoint(myTops.front())->childBodyId;
        while (true) {
            const SceneObject* o = g.getObject(root);
            if (!o || o->parentId == -1 || !onlyMine(o->parentId)) break;
            root = o->parentId;
        }
        Robot r;
        r.root = root;
        r.name = g.getObject(root)->name;
        r.path = pathOf(g, root);
        r.joints = members;
        r.tools = toolsOf(g, root, members);
        out.push_back(std::move(r));
    }
    std::sort(out.begin(), out.end(), [](const Robot& a, const Robot& b) { return a.path < b.path; });
    return out;
}

// ── Server ───────────────────────────────────────────────────────────────────

bool ApiServer::start(quint16 port, const QHostAddress& address) {
    stop();
    m_server = new QTcpServer(this);
    if (!tcplisten::listen(m_server, address, port, &m_error)) {
        delete m_server;
        m_server = nullptr;
        return false;
    }
    m_error.clear();
    m_requests = 0;
    connect(m_server, &QTcpServer::newConnection, this, &ApiServer::onNewConnection);
    m_server6 = tcplisten::ipv6Twin(this, address, m_server->serverPort());
    if (m_server6) connect(m_server6, &QTcpServer::newConnection, this, &ApiServer::onNewConnection);
    return true;
}

void ApiServer::stop() {
    m_pending.clear();
    const bool had = !m_peers.empty();
    for (auto it = m_peers.begin(); it != m_peers.end();) {
        if (QTcpSocket* s = it->second.socket) {
            s->disconnect(this);
            s->abort();
            s->deleteLater();
            it = m_peers.erase(it);
        } else {
            ++it;   // in-process peers stay: they close themselves
        }
    }
    m_socketPeer.clear();
    m_takes.clear();
    if (m_server) {
        m_server->close();
        delete m_server;
        m_server = nullptr;
    }
    if (m_server6) {
        m_server6->close();
        delete m_server6;
        m_server6 = nullptr;
    }
    if (had) emit clientsChanged(clientCount());
}

bool ApiServer::isListening() const { return m_server && m_server->isListening(); }
quint16 ApiServer::port() const { return m_server ? m_server->serverPort() : 0; }

int ApiServer::openPeer(Sender sendFn, const QString& client) {
    const int id = m_nextPeer++;
    PeerRt& p = m_peers[id];
    p.send = std::move(sendFn);
    p.client = client;
    emit clientsChanged(clientCount());
    return id;
}

void ApiServer::closePeer(int peer) {
    auto it = m_peers.find(peer);
    if (it == m_peers.end()) return;
    // Its motions carry on; only the answers it waits for are dropped
    m_pending.erase(std::remove_if(m_pending.begin(), m_pending.end(),
                                   [peer](const Pending& p) { return p.peer == peer; }),
                    m_pending.end());
    for (auto t = m_takes.begin(); t != m_takes.end();)
        t = t->second.peer == peer ? m_takes.erase(t) : std::next(t);
    if (QTcpSocket* s = it->second.socket) {
        m_socketPeer.remove(s);
        s->deleteLater();
    }
    m_peers.erase(it);
    emit clientsChanged(clientCount());
}

void ApiServer::onNewConnection() {
    auto* server = qobject_cast<QTcpServer*>(sender());
    if (!server) return;
    while (QTcpSocket* s = server->nextPendingConnection()) {
        s->setSocketOption(QAbstractSocket::LowDelayOption, 1);
        const int id = m_nextPeer++;
        PeerRt& p = m_peers[id];
        p.socket = s;
        p.send = [s](const QJsonObject& msg) {
            if (s->state() == QAbstractSocket::ConnectedState)
                s->write(QJsonDocument(msg).toJson(QJsonDocument::Compact) + '\n');
        };
        m_socketPeer.insert(s, id);
        connect(s, &QTcpSocket::readyRead, this, [this, s] { onReadyRead(s); });
        connect(s, &QTcpSocket::disconnected, this, [this, s] { onDisconnected(s); });
        emit clientsChanged(clientCount());
    }
}

void ApiServer::onDisconnected(QTcpSocket* s) {
    const int peer = m_socketPeer.value(s, 0);
    if (peer) closePeer(peer);
    else s->deleteLater();
}

void ApiServer::onReadyRead(QTcpSocket* s) {
    const int peer = m_socketPeer.value(s, 0);
    if (!peer) return;
    QByteArray& buf = m_peers[peer].buffer;
    buf += s->readAll();
    int nl;
    while ((nl = buf.indexOf('\n')) >= 0) {
        const QByteArray line = buf.left(nl).trimmed();
        buf.remove(0, nl + 1);
        if (!line.isEmpty()) handleLine(peer, line);
        if (!m_peers.count(peer)) return;   // disconnected while handling
    }
    if (buf.size() > kMaxLine) {
        send(peer, QJsonObject{{"id", QJsonValue()}, {"error", QJsonObject{{"code", "bad_request"},
                                                                            {"message", "request too long"}}}});
        s->disconnectFromHost();
    }
}

void ApiServer::send(int peer, const QJsonObject& msg) {
    auto it = m_peers.find(peer);
    if (it != m_peers.end() && it->second.send) it->second.send(msg);
}

void ApiServer::answerLater(int peer, const QJsonValue& id, const QJsonObject& reply) {
    QJsonObject msg = reply;
    msg["id"] = id;
    send(peer, msg);
}

void ApiServer::raise(const QString& code, const QString& message) { fail(code, message); }

void ApiServer::registerMethod(const QString& name, Handler handler) { m_extra[name] = std::move(handler); }

// Methods only the app window can answer: motionstudio-server says not_available
const QStringList& ApiServer::appMethods() {
    static const QStringList m = {
        "view.screenshot", "view.camera", "view.fit", "view.preset", "view.projection", "view.section",
        "edit.undo", "edit.redo", "edit.history", "app.panel", "video.export",
    };
    return m;
}

QStringList ApiServer::methods() const {
    QStringList out;
    for (const auto& [name, h] : handlers()) out << name;
    for (const auto& [name, h] : m_extra) if (!out.contains(name)) out << name;
    out.sort();
    return out;
}

const std::map<QString, ApiServer::Handler>& ApiServer::handlers() {
    static const std::map<QString, Handler> h = {
        {"hello",            &ApiServer::hello},
        {"app.capabilities", &ApiServer::appCapabilities},
        {"app.message",      &ApiServer::appMessage},
        {"sim.state",        &ApiServer::simState},
        {"sim.play",         &ApiServer::simPlay},
        {"sim.pause",        &ApiServer::simPause},
        {"sim.reset",        &ApiServer::simReset},
        {"sim.speed",        &ApiServer::simSpeed},
        {"sim.wait",         &ApiServer::simWait},
        {"scene.robots",     &ApiServer::sceneRobots},
        {"robot.info",       &ApiServer::robotInfo},
        {"robot.joints",     &ApiServer::robotJoints},
        {"robot.moveJoints", &ApiServer::robotMoveJoints},
        {"robot.moveToPose", &ApiServer::robotMoveToPose},
        {"robot.home",       &ApiServer::robotHome},
        {"robot.stop",       &ApiServer::robotStop},
        {"tool.pose",        &ApiServer::toolPose},
        {"tool.moveL",       [](ApiServer* s, const QJsonObject& p, Call& c) { return s->toolMove(p, c, true); }},
        {"tool.moveJ",       [](ApiServer* s, const QJsonObject& p, Call& c) { return s->toolMove(p, c, false); }},
        {"motion.status",    &ApiServer::motionStatus},
        {"motion.wait",      &ApiServer::motionWait},
        {"motion.cancel",    &ApiServer::motionCancel},
        {"actuator.get",     &ApiServer::actuatorGet},
        {"actuator.run",     &ApiServer::actuatorRun},
        {"signal.list",      &ApiServer::signalList},
        {"signal.get",       &ApiServer::signalGet},
        {"signal.set",       &ApiServer::signalSet},
        {"signal.waitUntil", &ApiServer::signalWaitUntil},
        {"humanoid.walk",     &ApiServer::humanoidWalk},
        {"humanoid.walkTo",   &ApiServer::humanoidWalkTo},
        {"humanoid.walkPath", &ApiServer::humanoidWalkPath},
        {"humanoid.steps",    &ApiServer::humanoidSteps},
        {"humanoid.stop",     &ApiServer::humanoidStop},
        {"humanoid.state",    &ApiServer::humanoidState},
        {"robot.play",        &ApiServer::robotPlay},
        {"take.start",        &ApiServer::takeStart},
        {"take.stop",         &ApiServer::takeStop},
        {"take.status",       &ApiServer::takeStatus},
        {"robot.presets",     &ApiServer::robotPresets},
        {"selection.get",     &ApiServer::selectionGet},
        {"selection.set",     &ApiServer::selectionSet},
        {"modbus.status",     &ApiServer::modbusStatus},
        {"modbus.start",      &ApiServer::modbusStart},
        {"modbus.stop",       &ApiServer::modbusStop},
        {"modbus.assign",     &ApiServer::modbusAssign},
        {"opcua.status",      &ApiServer::opcuaStatus},
        {"opcua.start",       &ApiServer::opcuaStart},
        {"opcua.stop",        &ApiServer::opcuaStop},
        {"opcua.nodes",       &ApiServer::opcuaNodes},
        {"opcuaClient.status",     &ApiServer::uaClientStatus},
        {"opcuaClient.connect",    &ApiServer::uaClientConnect},
        {"opcuaClient.disconnect", &ApiServer::uaClientDisconnect},
        {"opcuaClient.browse",     &ApiServer::uaClientBrowse},
        {"opcuaClient.read",       &ApiServer::uaClientRead},
        {"opcuaClient.write",      &ApiServer::uaClientWrite},
        {"opcuaClient.call",       &ApiServer::uaClientCall},
        {"robot.specDefs",    &ApiServer::robotSpecDefs},
        {"robot.build",       &ApiServer::robotBuild},
        {"robot.analyze",     &ApiServer::robotAnalyze},
        {"humanoid.presets",  &ApiServer::humanoidPresets},
        {"humanoid.specDefs", &ApiServer::humanoidSpecDefs},
        {"humanoid.build",    &ApiServer::humanoidBuild},
        {"clip.add",        &ApiServer::motionAdd},
        {"clip.import",     &ApiServer::motionImport},
        {"clip.get",        &ApiServer::motionGet},
        {"clip.export",     &ApiServer::motionExport},
        {"clip.generate",   &ApiServer::motionGenerate},
        {"clip.train",      &ApiServer::motionTrain},
        {"scene.new",         &ApiServer::sceneNew},
        {"scene.open",        &ApiServer::sceneOpen},
        {"scene.save",        &ApiServer::sceneSave},
        {"scene.info",        &ApiServer::sceneInfo},
        {"scene.check",       &ApiServer::sceneCheck},
        {"scene.objects",     &ApiServer::sceneObjects},
        {"scene.import",      &ApiServer::sceneImport},
        {"object.add",        &ApiServer::objectAdd},
        {"object.get",        &ApiServer::objectGet},
        {"object.set",        &ApiServer::objectSet},
        {"object.remove",     &ApiServer::objectRemove},
        {"object.group",      &ApiServer::objectGroup},
        {"object.duplicate",  &ApiServer::objectDuplicate},
        {"object.bounds",     &ApiServer::objectBounds},
        {"object.features",   &ApiServer::objectFeatures},
        {"joint.add",         &ApiServer::jointAdd},
        {"joint.get",         &ApiServer::jointGet},
        {"joint.set",         &ApiServer::jointSet},
        {"joint.remove",      &ApiServer::jointRemove},
        {"body.set",          &ApiServer::bodySet},
        {"belt.set",          &ApiServer::beltSet},
        {"signal.add",        &ApiServer::signalAdd},
        {"sensor.add",        &ApiServer::sensorAdd},
        {"pose.add",          &ApiServer::poseAdd},
        {"sequence.add",      &ApiServer::sequenceAdd},
        {"sequence.get",      &ApiServer::sequenceGet},
        {"source.add",        &ApiServer::sourceAdd},
        {"sink.add",          &ApiServer::sinkAdd},
        {"automation.remove", &ApiServer::automationRemove},
        {"automation.list",   &ApiServer::automationList},
        {"automation.get",    &ApiServer::automationGet},
        {"expr.check",        &ApiServer::exprCheck},
        {"expr.symbols",      &ApiServer::exprSymbols},
        {"expr.functions",    &ApiServer::exprFunctions},
        {"expr.eval",         &ApiServer::exprEval},
        {"sequence.status",   &ApiServer::sequenceStatus},
        {"runtime.status",    &ApiServer::runtimeStatus},
        {"sensor.read",       &ApiServer::sensorRead},
        {"sim.step",          &ApiServer::simStep},
        {"timeline.info",     &ApiServer::timelineInfo},
        {"timeline.seek",     &ApiServer::timelineSeek},
        {"timeline.values",   &ApiServer::timelineValues},
        {"interference.enable", &ApiServer::interferenceEnable},
        {"interference.events", &ApiServer::interferenceEvents},
        {"template.list",     &ApiServer::templateList},
        {"component.list",    &ApiServer::componentList},
        {"help.topics",       &ApiServer::helpTopics},
        {"help.get",          &ApiServer::helpGet},
        {"signal.define",     &ApiServer::signalDefine},
        {"sensor.set",        &ApiServer::sensorSet},
        {"source.set",        &ApiServer::sourceSet},
        {"sink.set",          &ApiServer::sinkSet},
        {"sequence.set",      &ApiServer::sequenceSet},
        {"pose.teachOnPart",  &ApiServer::poseTeachOnPart},
        {"joints.storeInit",  &ApiServer::jointsStoreInit},
        {"joints.toInit",     &ApiServer::jointsToInit},
        {"mate.add",          &ApiServer::mateAdd},
        {"mate.list",         &ApiServer::mateList},
        {"mate.set",          &ApiServer::mateSet},
        {"mate.remove",       &ApiServer::mateRemove},
        {"assembly.solve",    &ApiServer::assemblySolve},
        {"scene.raycast",     &ApiServer::sceneRaycast},
        {"measure.distance",  &ApiServer::measureDistance},
        {"object.showAll",    &ApiServer::objectShowAll},
        {"scene.export",      &ApiServer::sceneExport},
        {"template.open",     &ApiServer::templateOpen},
        {"component.insert",  &ApiServer::componentInsert},
    };
    return h;
}

void ApiServer::handleLine(int peer, const QByteArray& line) {
    QJsonParseError perr;
    const QJsonDocument doc = QJsonDocument::fromJson(line, &perr);
    if (perr.error != QJsonParseError::NoError || !doc.isObject()) {
        ++m_requests;
        send(peer, QJsonObject{{"id", QJsonValue()}, {"error", QJsonObject{{"code", "bad_request"},
             {"message", "each line must be one JSON object: " +
                         (perr.error != QJsonParseError::NoError ? perr.errorString() : QString("not an object"))}}}});
        return;
    }
    dispatch(peer, doc.object());
}

void ApiServer::dispatch(int peer, const QJsonObject& req) {
    ++m_requests;
    emit activity();
    Call call;
    call.peer = peer;
    call.id = req.value("id");
    const QString method = req.value("method").toString();
    auto client = [&] { auto it = m_peers.find(peer); return it == m_peers.end() ? QString() : it->second.client; };
    auto error = [&](const QString& code, const QString& message) {
        send(peer, QJsonObject{{"id", call.id}, {"error", QJsonObject{{"code", code}, {"message", message}}}});
        emit requestHandled(client(), method, code);
    };
    Handler handler;
    if (auto e = m_extra.find(method); e != m_extra.end()) handler = e->second;
    else if (auto it = handlers().find(method); it != handlers().end()) handler = it->second;
    else if (appMethods().contains(method))
        return error("not_available", QString("%1 needs the MotionStudio app window; motionstudio-server can't do it").arg(method));
    else
        return error("unknown_method", method.isEmpty() ? QString("no \"method\"")
                                                        : QString("there is no method \"%1\"").arg(method));
    const QJsonValue pv = req.value("params");
    if (!pv.isUndefined() && !pv.isNull() && !pv.isObject()) return error("bad_request", "\"params\" must be an object");
    try {
        const QJsonValue result = handler(this, pv.toObject(), call);
        if (call.async) { emit requestHandled(client(), method, "later"); return; }
        if (call.deferred) {
            call.pending.peer = peer;
            call.pending.id = call.id;
            m_pending.push_back(std::move(call.pending));
            emit requestHandled(client(), method, "later");
            return;
        }
        send(peer, QJsonObject{{"id", call.id}, {"result", result}});
        emit requestHandled(client(), method, "ok");
    } catch (const ApiError& e) {
        error(e.code, e.message);
    }
}

void ApiServer::checkPending() {
    AutomationEngine* a = m_sim->automation();
    const bool active = a->isActive();
    const double now = a->time();
    for (size_t i = 0; i < m_pending.size();) {
        Pending& p = m_pending[i];
        QJsonObject reply{{"id", p.id}};
        bool answered = true;
        auto error = [&](const QString& code, const QString& message) {
            reply["error"] = QJsonObject{{"code", code}, {"message", message}};
        };
        if (p.kind == Pending::Kind::Motion) {
            const auto st = a->motionStatus(p.motion);
            if (st.state == MS::Done) reply["result"] = motionReply(p.motion);
            else if (st.finished()) {
                QJsonObject e{{"code", st.code}, {"message", st.error}, {"motion", p.motion}};
                reply["error"] = e;
            } else if (p.timeoutAt >= 0 && now >= p.timeoutAt - 1e-9)
                error("timeout", QString("motion %1 is still %2").arg(p.motion).arg(AutomationEngine::motionStateName(st.state)));
            else answered = false;
        } else if (!active) {
            error("reset", "the simulation was reset");
        } else if (p.kind == Pending::Kind::Time) {
            if (now >= p.until - 1e-9) reply["result"] = QJsonObject{{"time", now}};
            else answered = false;
        } else {
            if (a->evaluate(p.condition) != 0.0) reply["result"] = QJsonObject{{"time", now}};
            else if (p.timeoutAt >= 0 && now >= p.timeoutAt - 1e-9)
                error("timeout", QString("\"%1\" did not become true in time").arg(p.conditionText));
            else answered = false;
        }
        if (!answered) { ++i; continue; }
        const int peer = p.peer;
        m_pending.erase(m_pending.begin() + long(i));
        send(peer, reply);
    }
}

// ── Helpers ──────────────────────────────────────────────────────────────────

void ApiServer::ensureRunning() {
    if (m_sim->isRunning()) return;
    if (!m_sim->isActive()) {
        const QStringList errs = AutomationEngine::validateAll(*m_scene);
        if (!errs.isEmpty()) fail("simulation", "the simulation can't start: " + errs.join("; "));
    }
    m_sim->play();
    if (!m_sim->isRunning()) fail("simulation", "the simulation can't start");
}

int ApiServer::objectParam(const QString& what, const QString& name, int within) const {
    // "#id" (an object's id, from object.get or scene.objects: stable until the scene is reloaded)
    if (name.startsWith('#')) {
        bool okId = false;
        const int id = name.mid(1).toInt(&okId);
        const SceneObject* o = okId ? m_scene->getObject(id) : nullptr;
        if (!o || o->copyOf != -1) fail("not_found", QString("there is no %1 %2").arg(what, name));
        return id;
    }
    // Exact name or path (or the end of a path), preferring objects under `within`
    std::vector<int> hits;
    for (const auto& [id, o] : m_scene->allObjects()) {
        if (o.copyOf != -1) continue;
        if (name.contains('/')) {
            const QString path = pathOf(*m_scene, id);
            if (path == name || path.endsWith('/' + name)) hits.push_back(id);
        } else if (o.name == name) {
            hits.push_back(id);
        }
    }
    if (within != -1) {
        std::vector<int> inside;
        for (int id : hits)
            if (inSubtree(*m_scene, within, id)) inside.push_back(id);
        if (!inside.empty()) hits = inside;
    }
    if (hits.size() == 1) return hits.front();
    if (hits.empty()) fail("not_found", QString("there is no %1 \"%2\"").arg(what, name));
    QStringList paths;
    for (int id : hits) paths << QString("%1 (#%2)").arg(pathOf(*m_scene, id)).arg(id);
    fail("ambiguous", QString("%1 objects are called \"%2\"; use a path or #id: %3").arg(hits.size()).arg(name, listOf(paths)));
}

ApiServer::Robot ApiServer::robotParam(const QJsonObject& p, bool required) const {
    const QString name = text(p, "robot", required);
    if (name.isEmpty()) return {};
    const auto robots = findRobots(*m_scene);
    for (const Robot& r : robots)
        if (r.path == name || r.name == name || r.path.endsWith('/' + name)) {
            // Names can repeat: only take a match by name when it is the only one
            const int n = int(std::count_if(robots.begin(), robots.end(), [&](const Robot& o) {
                return o.path == name || o.name == name || o.path.endsWith('/' + name); }));
            if (n == 1 || r.path == name) return r;
        }
    // Any object with actuated joints below it works as a robot
    const int id = objectParam("robot", name);
    Robot r;
    r.root = id;
    r.name = m_scene->getObject(id)->name;
    r.path = pathOf(*m_scene, id);
    for (int mid : m_scene->motorIdsSorted())
        if (const Motor* m = m_scene->getMotor(mid))
            if (const Joint* j = m_scene->getJoint(m->jointId); j && inSubtree(*m_scene, id, j->childBodyId))
                r.joints.push_back(j->id);
    if (r.joints.empty()) {
        QStringList names;
        for (const Robot& o : robots) names << o.path;
        fail("not_found", QString("\"%1\" has no actuated joints; robots: %2").arg(name, names.isEmpty() ? QString("none") : listOf(names)));
    }
    r.tools = toolsOf(*m_scene, id, r.joints);
    return r;
}

int ApiServer::toolParam(const QJsonObject& p, const Robot& r) const {
    const QString name = text(p, "tool", false);
    if (!name.isEmpty()) return objectParam("tool", name, r.root);
    if (r.root == -1) fail("bad_request", "give a \"robot\" or a \"tool\"");
    if (r.tools.size() == 1) return r.tools.front();
    if (r.tools.empty()) fail("not_found", QString("%1 has no tool; name an object as the tool").arg(r.name));
    QStringList names;
    for (int t : r.tools) names << m_scene->getObject(t)->name;
    fail("ambiguous", QString("%1 has %2 tools: pick one of %3").arg(r.name).arg(names.size()).arg(listOf(names)));
}

int ApiServer::jointByName(const QString& name, const Robot* r) const {
    for (const auto& [mid, m] : m_scene->allMotors()) {
        if (m.name != name) continue;
        if (r && r->root != -1 && std::find(r->joints.begin(), r->joints.end(), m.jointId) == r->joints.end())
            fail("not_found", QString("%1 is not a joint of %2").arg(name, r->name));
        return m.jointId;
    }
    QStringList names;
    if (r && r->root != -1)
        for (int j : r->joints) { if (const Motor* m = m_scene->motorForJoint(j)) names << m->name; }
    else
        for (const auto& [mid, m] : m_scene->allMotors()) names << m.name;
    fail("not_found", QString("there is no joint \"%1\"%2").arg(name, names.isEmpty() ? QString()
                                                                    : "; joints: " + listOf(names, 30)));
}

QJsonObject ApiServer::poseOf(int objectId, int frameId) const {
    const QMatrix4x4 ref = frameId != -1 ? kin::toolFrame(*m_scene, frameId) : QMatrix4x4();
    const Transform t = SceneGraph::toTransform(ref.inverted() * kin::toolFrame(*m_scene, objectId));
    return QJsonObject{{"x", round6(t.position.x() * kMm)}, {"y", round6(t.position.y() * kMm)},
                       {"z", round6(t.position.z() * kMm)}, {"rx", round6(t.rotation.x())},
                       {"ry", round6(t.rotation.y())}, {"rz", round6(t.rotation.z())}};
}

QJsonObject ApiServer::motionReply(int id) const {
    const auto st = m_sim->automation()->motionStatus(id);
    QJsonObject o{{"motion", id}, {"state", AutomationEngine::motionStateName(st.state)}, {"progress", st.progress}};
    if (!st.code.isEmpty()) { o["code"] = st.code; o["error"] = st.error; }
    return o;
}

QJsonValue ApiServer::submit(const QJsonObject& p, Call& call, const AutomationEngine::MotionRequest& req) {
    ensureRunning();
    QString code, err;
    const int id = m_sim->automation()->submitMotion(req, &code, &err);
    if (!id) fail(code, err);
    if (flag(p, "wait", true)) {
        call.deferred = true;
        call.pending.kind = Pending::Kind::Motion;
        call.pending.motion = id;
        return {};
    }
    return motionReply(id);
}

// ── Methods ──────────────────────────────────────────────────────────────────

QJsonValue ApiServer::hello(const QJsonObject& p, Call& c) {
    if (given(p, "client")) if (auto it = m_peers.find(c.peer); it != m_peers.end())
        it->second.client = p.value("client").toString().left(80);
    return QJsonObject{{"server", "MotionStudio"},
                       {"app", m_app},
                       {"version", QCoreApplication::applicationVersion()},
                       {"protocol", kProtocol},
                       {"units", QJsonObject{{"length", "mm"}, {"angle", "deg"}, {"time", "s"}}}};
}

// What this MotionStudio can do: the window, STEP import, physics, OPC UA, video
QJsonValue ApiServer::appCapabilities(const QJsonObject&, Call&) {
    const StepBackend::Status step = StepBackend::status();
    const bool stepOk = step.state == StepBackend::State::Ready || step.state == StepBackend::State::BuiltIn;
    QJsonObject stepJ{{"available", stepOk}, {"occt", step.occtVersion}};
    if (!stepOk) stepJ["message"] = step.message;
#ifdef MUJOCO_ENABLED
    const bool physics = true;
#else
    const bool physics = false;
#endif
    return QJsonObject{{"version", QCoreApplication::applicationVersion()},
                       {"protocol", kProtocol},
                       {"app", m_app},
                       {"step", stepJ},
                       {"physics", physics},
                       {"opcua", OpcUaServer::available()},
                       {"video", m_app && !ffmpeg::executable().isEmpty()},
                       {"methods", QJsonArray::fromStringList(methods())}};
}

// A short note in the app's status bar (what a program is doing)
QJsonValue ApiServer::appMessage(const QJsonObject& p, Call&) {
    const QString t = text(p, "text").left(200);
    emit statusMessage(t);
    return QJsonObject{{"shown", m_app}};
}

QJsonValue ApiServer::simState(const QJsonObject&, Call&) {
    return QJsonObject{{"active", m_sim->isActive()}, {"running", m_sim->isRunning()},
                       {"time", m_sim->automation()->isActive() ? m_sim->automation()->time() : 0.0},
                       {"speed", m_sim->speedFactor()}};
}

QJsonValue ApiServer::simPlay(const QJsonObject& p, Call& c) {
    ensureRunning();
    return simState(p, c);
}

QJsonValue ApiServer::simPause(const QJsonObject& p, Call& c) {
    m_sim->pause();
    return simState(p, c);
}

QJsonValue ApiServer::simReset(const QJsonObject& p, Call& c) {
    m_sim->reset();
    return simState(p, c);
}

QJsonValue ApiServer::simSpeed(const QJsonObject& p, Call& c) {
    const double f = number(p, "factor", -1);
    if (f <= 0) fail("bad_request", "\"factor\" must be a positive number (1 = real time)");
    m_sim->setSpeedFactor(f);
    return simState(p, c);
}

QJsonValue ApiServer::simWait(const QJsonObject& p, Call& c) {
    const double s = number(p, "seconds", -1);
    if (s < 0) fail("bad_request", "\"seconds\" must be zero or more");
    ensureRunning();
    c.deferred = true;
    c.pending.kind = Pending::Kind::Time;
    c.pending.until = m_sim->automation()->time() + s;
    return {};
}

QJsonValue ApiServer::sceneRobots(const QJsonObject&, Call&) {
    QJsonArray out;
    for (const Robot& r : findRobots(*m_scene)) {
        QJsonArray joints, tools;
        for (int j : r.joints) if (const Motor* m = m_scene->motorForJoint(j)) joints.append(m->name);
        for (int t : r.tools) tools.append(m_scene->getObject(t)->name);
        out.append(QJsonObject{{"name", r.name}, {"path", r.path}, {"joints", joints}, {"tools", tools},
                               {"walks", gait::canWalk(*m_scene, r.root)}});
    }
    return out;
}

QJsonValue ApiServer::robotInfo(const QJsonObject& p, Call&) {
    const Robot r = robotParam(p);
    QJsonArray joints, tools, poses;
    for (int jid : r.joints) {
        const Joint* j = m_scene->getJoint(jid);
        const Motor* m = m_scene->motorForJoint(jid);
        if (!j || !m) continue;
        const bool prismatic = j->type == JointType::Prismatic;
        QJsonObject o{{"name", m->name},
                      {"type", prismatic ? "prismatic" : "revolute"},
                      {"unit", prismatic ? "mm" : "deg"},
                      {"value", toApi(*j, j->currentValue)},
                      {"speed", toApi(*j, m->velocity)},
                      {"acceleration", toApi(*j, m->acceleration)}};
        if (!prismatic && j->continuous) o["continuous"] = true;
        else { o["min"] = toApi(*j, std::min(j->limitMin, j->limitMax)); o["max"] = toApi(*j, std::max(j->limitMin, j->limitMax)); }
        joints.append(o);
    }
    for (int t : r.tools)
        tools.append(QJsonObject{{"name", m_scene->getObject(t)->name}, {"path", pathOf(*m_scene, t)},
                                 {"joints", int(kin::chainTo(*m_scene, t).size())}});
    const std::set<int> mine(r.joints.begin(), r.joints.end());
    for (const auto& [id, pose] : m_scene->allPoses())
        if (std::any_of(pose.jointValues.begin(), pose.jointValues.end(), [&](auto& kv) { return mine.count(kv.first) > 0; }))
            poses.append(pose.name);
    return QJsonObject{{"name", r.name}, {"path", r.path}, {"joints", joints}, {"tools", tools}, {"poses", poses},
                       {"walks", gait::canWalk(*m_scene, r.root)}};
}

QJsonValue ApiServer::robotJoints(const QJsonObject& p, Call&) {
    const Robot r = robotParam(p);
    QJsonObject out;
    for (int jid : r.joints)
        if (const Motor* m = m_scene->motorForJoint(jid))
            out[m->name] = toApi(*m_scene->getJoint(jid), m_scene->getJoint(jid)->currentValue);
    return out;
}

QJsonValue ApiServer::robotMoveJoints(const QJsonObject& p, Call& c) {
    const Robot r = robotParam(p, false);
    const QJsonValue jv = p.value("joints");
    if (!jv.isObject() || jv.toObject().isEmpty())
        fail("bad_request", "\"joints\" must be an object of joint names and values, e.g. {\"J1\": 30}");
    AutomationEngine::MotionRequest req;
    const QJsonObject jo = jv.toObject();
    for (auto it = jo.begin(); it != jo.end(); ++it) {
        if (!it.value().isDouble()) fail("bad_request", QString("the value of %1 must be a number").arg(it.key()));
        const int jid = jointByName(it.key(), r.root != -1 ? &r : nullptr);
        req.joints[jid] = fromApi(*m_scene->getJoint(jid), it.value().toDouble());
    }
    req.relativeJoints = flag(p, "relative", false);
    req.speed = number(p, "speed", 0);
    req.label = "moveJoints";
    return submit(p, c, req);
}

QJsonValue ApiServer::robotMoveToPose(const QJsonObject& p, Call& c) {
    const Robot r = robotParam(p, false);
    const QString name = text(p, "pose");
    const Pose* pose = nullptr;
    QStringList names;
    for (const auto& [id, ps] : m_scene->allPoses()) {
        if (ps.name == name) pose = &ps;
        names << ps.name;
    }
    if (!pose) fail("not_found", QString("there is no pose \"%1\"%2").arg(name, names.isEmpty() ? QString() : "; poses: " + listOf(names)));
    if (pose->isRelative())
        fail("bad_request", QString("%1 was taught on a part; move to it from a sequence (MoveL / MoveToPose)").arg(name));
    AutomationEngine::MotionRequest req;
    for (auto& [jid, v] : pose->jointValues) {
        if (!m_scene->motorForJoint(jid)) continue;
        if (r.root != -1 && std::find(r.joints.begin(), r.joints.end(), jid) == r.joints.end()) continue;
        req.joints[jid] = v;
    }
    if (req.joints.empty()) fail("bad_request", QString("%1 holds no joint of %2").arg(name, r.name));
    req.speed = number(p, "speed", 0);
    req.label = "moveToPose " + name;
    return submit(p, c, req);
}

QJsonValue ApiServer::robotHome(const QJsonObject& p, Call& c) {
    const Robot r = robotParam(p);
    QStringList candidates{r.name + " Home", "Home"};
    for (const QString& n : candidates)
        for (const auto& [id, ps] : m_scene->allPoses())
            if (ps.name == n && !ps.isRelative()) {
                QJsonObject q = p;
                q["pose"] = n;
                return robotMoveToPose(q, c);
            }
    fail("not_found", QString("%1 has no home pose (a pose called \"%1 Home\" or \"Home\")").arg(r.name));
}

QJsonValue ApiServer::robotStop(const QJsonObject& p, Call&) {
    const Robot r = robotParam(p, false);
    AutomationEngine* a = m_sim->automation();
    const std::set<int> joints(r.joints.begin(), r.joints.end());
    const int n = a->isActive() ? a->cancelMotions(r.root != -1 ? joints : std::set<int>{}, "stopped") : 0;
    return QJsonObject{{"stopped", n}};
}

QJsonValue ApiServer::toolPose(const QJsonObject& p, Call&) {
    const Robot r = robotParam(p, false);
    const int tool = toolParam(p, r);
    const QString frame = text(p, "frame", false);
    int ref = r.root;
    if (frame == "world") ref = -1;
    else if (!frame.isEmpty() && frame != "base") ref = objectParam("frame", frame);
    return poseOf(tool, ref);
}

QJsonValue ApiServer::toolMove(const QJsonObject& p, Call& c, bool linear) {
    Robot r = robotParam(p, false);
    const int tool = toolParam(p, r);
    if (r.root == -1)   // the robot the tool belongs to gives the base frame
        for (const Robot& o : findRobots(*m_scene))
            if (inSubtree(*m_scene, o.root, tool)) { r = o; break; }

    AutomationEngine::MotionRequest req;
    req.kind = linear ? AutomationEngine::MotionKind::Linear : AutomationEngine::MotionKind::JointsToPose;
    req.tool = tool;
    req.label = linear ? "moveL" : "moveJ";
    const QString base = text(p, "base", false);
    if (!base.isEmpty()) {
        // Only the joints below `base` move (a humanoid's arm without its waist)
        const int b = objectParam("base", base, r.root);
        for (int jid : kin::chainTo(*m_scene, tool))
            if (inSubtree(*m_scene, b, m_scene->getJoint(jid)->childBodyId) && m_scene->getJoint(jid)->childBodyId != b)
                req.chain.push_back(jid);
        if (req.chain.empty()) fail("bad_request", QString("no actuated joint lies between %1 and the tool").arg(base));
    }

    const QJsonValue tv = p.value("target");
    if (!tv.isObject()) fail("bad_request", "\"target\" must be an object with any of x, y, z, rx, ry, rz");
    const QJsonObject t = tv.toObject();
    for (auto it = t.begin(); it != t.end(); ++it)
        if (!QStringList{"x", "y", "z", "rx", "ry", "rz"}.contains(it.key()))
            fail("bad_request", QString("unknown target field \"%1\" (use x, y, z, rx, ry, rz)").arg(it.key()));
    auto get = [&](const char* k, double scale) -> std::optional<double> {
        const QJsonValue v = t.value(k);
        if (v.isUndefined() || v.isNull()) return std::nullopt;
        if (!v.isDouble()) fail("bad_request", QString("target %1 must be a number").arg(k));
        return v.toDouble() * scale;
    };
    auto& g = req.goal;
    g.x = get("x", 1 / kMm); g.y = get("y", 1 / kMm); g.z = get("z", 1 / kMm);
    g.rx = get("rx", 1); g.ry = get("ry", 1); g.rz = get("rz", 1);
    g.relative = flag(p, "relative", false);
    const QString frame = text(p, "frame", false);
    if (frame == "tool") { g.relative = true; g.toolAxes = true; }
    else if (frame == "world") g.frameId = -1;
    else if (frame.isEmpty() || frame == "base") g.frameId = r.root;
    else g.frameId = objectParam("frame", frame);

    const double speed = number(p, "speed", 0);
    if (speed < 0) fail("bad_request", "\"speed\" must be positive");
    req.speed = linear ? speed / kMm : speed;
    return submit(p, c, req);
}

QJsonValue ApiServer::motionStatus(const QJsonObject& p, Call&) {
    const int id = int(number(p, "motion", -1));
    if (!m_sim->automation()->hasMotion(id)) fail("not_found", QString("there is no motion %1").arg(id));
    return motionReply(id);
}

QJsonValue ApiServer::motionWait(const QJsonObject& p, Call& c) {
    const int id = int(number(p, "motion", -1));
    AutomationEngine* a = m_sim->automation();
    if (!a->hasMotion(id)) fail("not_found", QString("there is no motion %1").arg(id));
    c.deferred = true;
    c.pending.kind = Pending::Kind::Motion;
    c.pending.motion = id;
    const double timeout = number(p, "timeout", -1);
    if (timeout >= 0) c.pending.timeoutAt = a->time() + timeout;
    return {};
}

QJsonValue ApiServer::motionCancel(const QJsonObject& p, Call&) {
    const int id = int(number(p, "motion", -1));
    AutomationEngine* a = m_sim->automation();
    if (!a->hasMotion(id)) fail("not_found", QString("there is no motion %1").arg(id));
    a->cancelMotion(id);
    return motionReply(id);
}

QJsonValue ApiServer::actuatorGet(const QJsonObject& p, Call&) {
    const Joint& j = *m_scene->getJoint(jointByName(text(p, "name"), nullptr));
    return QJsonObject{{"name", p.value("name")}, {"unit", j.type == JointType::Prismatic ? "mm" : "deg"},
                       {"value", toApi(j, j.currentValue)}};
}

QJsonValue ApiServer::actuatorRun(const QJsonObject& p, Call&) {
    const int jid = jointByName(text(p, "name"), nullptr);
    const double speed = number(p, "speed", 0);
    ensureRunning();
    QString err;
    if (!m_sim->automation()->runActuator(jid, fromApi(*m_scene->getJoint(jid), speed), &err)) fail("simulation", err);
    return QJsonObject{{"name", p.value("name")}, {"speed", speed}};
}

QJsonValue ApiServer::signalList(const QJsonObject&, Call&) {
    QJsonArray out;
    AutomationEngine* a = m_sim->automation();
    for (const auto& [id, s] : m_scene->allSignals())
        out.append(QJsonObject{{"name", s.name},
                               {"kind", signalKindName(s.kind)},
                               {"type", signalTypeName(s.type)},
                               {"writable", s.kind == SignalKind::Input || s.kind == SignalKind::Internal},
                               {"value", a->isActive() ? a->value(s.name) : coerceSignal(s.type, s.initialValue)}});
    return out;
}

QJsonValue ApiServer::signalGet(const QJsonObject& p, Call&) {
    const QString name = text(p, "name");
    AutomationEngine* a = m_sim->automation();
    if (a->isActive()) {
        if (a->slotOf(name) < 0) fail("not_found", QString("there is no signal \"%1\"").arg(name));
        return QJsonObject{{"value", a->value(name)}};
    }
    for (const auto& [id, s] : m_scene->allSignals())
        if (s.name == name) return QJsonObject{{"value", coerceSignal(s.type, s.initialValue)}};
    if (AutomationEngine::symbolNames(*m_scene).contains(name))
        fail("not_running", QString("%1 has a value only while the simulation runs").arg(name));
    fail("not_found", QString("there is no signal \"%1\"").arg(name));
}

QJsonValue ApiServer::signalSet(const QJsonObject& p, Call&) {
    const QString name = text(p, "name");
    Signal* s = m_scene->findSignal(name);
    if (!s) fail("not_found", QString("there is no signal \"%1\"").arg(name));
    if (s->kind != SignalKind::Input && s->kind != SignalKind::Internal)
        fail("bad_request", QString("%1 is a %2 signal; only Input and Internal signals can be set")
                                .arg(name, signalKindName(s->kind)));
    const QJsonValue v = p.value("value");
    if (!v.isDouble() && !v.isBool()) fail("bad_request", "\"value\" must be a number or true/false");
    ensureRunning();
    const double value = coerceSignal(s->type, v.isBool() ? (v.toBool() ? 1 : 0) : v.toDouble());
    m_sim->automation()->setInput(name, value);
    return QJsonObject{{"value", value}};
}

QJsonValue ApiServer::signalWaitUntil(const QJsonObject& p, Call& c) {
    const QString cond = text(p, "condition");
    ensureRunning();
    AutomationEngine* a = m_sim->automation();
    QString err;
    if (!a->compileExpression(cond, c.pending.condition, &err)) fail("bad_request", QString("\"%1\": %2").arg(cond, err));
    c.pending.kind = Pending::Kind::Condition;
    c.pending.conditionText = cond;
    const double timeout = number(p, "timeout", -1);
    if (timeout >= 0) c.pending.timeoutAt = a->time() + timeout;
    c.deferred = true;
    return {};
}

// ── Walking ──────────────────────────────────────────────────────────────────

AutomationEngine::WalkRequest ApiServer::walkRequest(const QJsonObject& p, const Robot& r) const {
    AutomationEngine::WalkRequest w;
    w.root = r.root;
    const QString lf = text(p, "leftFoot", false), rf = text(p, "rightFoot", false);
    if (!lf.isEmpty()) w.leftFoot = objectParam("left foot", lf, r.root);
    if (!rf.isEmpty()) w.rightFoot = objectParam("right foot", rf, r.root);
    // The gait: lengths in mm, angles in degrees; anything left out comes from the legs' size
    gait::Params& g = w.params;
    auto positive = [&](const char* key, double scale) {
        const double v = number(p, key, 0);
        if (v < 0) fail("bad_request", QString("\"%1\" must be positive").arg(key));
        return v * scale;
    };
    g.stepLength  = positive("stepLength", 1 / kMm);
    g.sideStep    = positive("sideStep", 1 / kMm);
    g.turnPerStep = qDegreesToRadians(positive("turnPerStep", 1));
    g.stepHeight  = positive("stepHeight", 1 / kMm);
    g.stepTime    = positive("stepTime", 1);
    g.speed       = positive("speed", 1 / kMm);
    if (p.contains("crouch")) g.crouch = positive("crouch", 1 / kMm);
    if (p.contains("sway")) g.sway = positive("sway", 1 / kMm);
    if (p.contains("armSwing")) g.armSwing = qDegreesToRadians(positive("armSwing", 1));
    return w;
}

QJsonValue ApiServer::submitWalk(const QJsonObject& p, Call& c, AutomationEngine::WalkRequest w, const QString& label) {
    // Checked before the simulation starts, so a robot without legs fails at once
    QString code, err;
    if (!m_sim->automation()->makeWalker(w, &code, &err)) fail(code, err);
    AutomationEngine::MotionRequest req;
    req.kind = AutomationEngine::MotionKind::Walk;
    req.walk = std::move(w);
    req.label = label;
    return submit(p, c, req);
}

QJsonValue ApiServer::humanoidWalk(const QJsonObject& p, Call& c) {
    const Robot r = robotParam(p);
    AutomationEngine::WalkRequest w = walkRequest(p, r);
    w.forward = number(p, "forward", 0) / kMm;
    w.left = number(p, "sideways", 0) / kMm;
    w.turn = number(p, "turn", 0);
    return submitWalk(p, c, std::move(w), "walk");
}

namespace {
// x and z of a point: {"x": …, "z": …} or [x, z]
QPointF pointOf(const QJsonValue& v, int index) {
    if (v.isArray() && v.toArray().size() == 2 && v.toArray()[0].isDouble() && v.toArray()[1].isDouble())
        return QPointF(v.toArray()[0].toDouble() / kMm, v.toArray()[1].toDouble() / kMm);
    if (v.isObject() && v.toObject().value("x").isDouble() && v.toObject().value("z").isDouble())
        return QPointF(v.toObject().value("x").toDouble() / kMm, v.toObject().value("z").toDouble() / kMm);
    fail("bad_request", QString("point %1 must be {\"x\": …, \"z\": …} or [x, z] in mm").arg(index + 1));
}
gait::Place footstepOf(const QJsonValue& v, int index) {
    const QJsonArray a = v.toArray();
    if (v.isArray() && a.size() == 3 && a[0].isDouble() && a[1].isDouble() && a[2].isDouble())
        return {a[0].toDouble() / kMm, a[1].toDouble() / kMm, a[2].toDouble()};
    const QJsonObject o = v.toObject();
    if (v.isObject() && o.value("x").isDouble() && o.value("z").isDouble() && o.value("heading").isDouble())
        return {o.value("x").toDouble() / kMm, o.value("z").toDouble() / kMm, o.value("heading").toDouble()};
    fail("bad_request", QString("footstep %1 must be {\"x\", \"z\", \"heading\"} or [x, z, heading] (mm, degrees)").arg(index + 1));
}
} // namespace

QJsonValue ApiServer::humanoidSteps(const QJsonObject& p, Call& c) {
    const Robot r = robotParam(p);
    AutomationEngine::WalkRequest w = walkRequest(p, r);
    const QJsonValue steps = p.value("steps");
    if (!steps.isArray() || steps.toArray().isEmpty())
        fail("bad_request", "\"steps\" must be a list of footsteps {\"x\", \"z\", \"heading\"} (mm, degrees)");
    const QJsonArray a = steps.toArray();
    for (int i = 0; i < a.size(); ++i) w.footsteps.push_back(footstepOf(a[i], i));
    const QString first = text(p, "first", false);
    if (first == "left") w.firstSide = 0;
    else if (first == "right") w.firstSide = 1;
    else if (!first.isEmpty()) fail("bad_request", "\"first\" must be \"left\" or \"right\"");
    const QString frame = text(p, "frame", false);
    if (frame == "robot" || frame == "base") w.fromStart = true;
    else if (!frame.isEmpty() && frame != "world") w.frameId = objectParam("frame", frame);
    return submitWalk(p, c, std::move(w), "steps");
}

QJsonValue ApiServer::humanoidWalkTo(const QJsonObject& p, Call& c) {
    QJsonObject q = p;
    if (!p.value("x").isDouble() || !p.value("z").isDouble())
        fail("bad_request", "give \"x\" and \"z\" (mm) of where to walk; \"heading\" (degrees) is optional");
    q["points"] = QJsonArray{QJsonValue(QJsonArray{p.value("x"), p.value("z")})};
    return humanoidWalkPath(q, c);
}

QJsonValue ApiServer::humanoidWalkPath(const QJsonObject& p, Call& c) {
    const Robot r = robotParam(p);
    AutomationEngine::WalkRequest w = walkRequest(p, r);
    w.path = true;
    const QJsonValue pts = p.value("points");
    if (!pts.isArray()) fail("bad_request", "\"points\" must be a list of {\"x\", \"z\"} (mm)");
    const QJsonArray a = pts.toArray();
    for (int i = 0; i < a.size(); ++i) w.points.push_back(pointOf(a[i], i));
    if (p.contains("heading") && !p.value("heading").isNull()) w.heading = number(p, "heading", 0);
    if (w.points.empty() && !w.heading) fail("bad_request", "\"points\" is empty");
    const QString frame = text(p, "frame", false);
    if (frame == "robot" || frame == "base") w.fromStart = true;
    else if (!frame.isEmpty() && frame != "world") w.frameId = objectParam("frame", frame);
    return submitWalk(p, c, std::move(w), "walkPath");
}

QJsonValue ApiServer::humanoidStop(const QJsonObject& p, Call&) {
    const Robot r = robotParam(p);
    AutomationEngine* a = m_sim->automation();
    return QJsonObject{{"stopping", a->isActive() ? a->stopWalking(r.root) : 0}};
}

QJsonValue ApiServer::humanoidState(const QJsonObject& p, Call&) {
    const Robot r = robotParam(p);
    gait::Legs legs;
    QString why;
    if (!gait::findLegs(*m_scene, r.root, &legs, &why)) fail("bad_request", why);
    const gait::Place at = gait::placeOf(kin::toolFrame(*m_scene, r.root));
    QJsonObject o{{"x", round6(at.x * kMm)}, {"z", round6(at.z * kMm)}, {"heading", round6(qRadiansToDegrees(at.heading))},
                  {"walking", false}};
    AutomationEngine* a = m_sim->automation();
    if (a->isActive())
        for (const AutomationEngine::WalkView& v : a->walks()) {
            if (v.root != r.root) continue;
            o["walking"] = true;
            if (v.motion) o["motion"] = v.motion;
            o["step"] = std::min(v.stepsDone + 1, v.steps);
            o["steps"] = v.steps;
            break;
        }
    o["legs"] = QJsonObject{{"left", m_scene->getObject(legs.foot[0])->name}, {"right", m_scene->getObject(legs.foot[1])->name},
                            {"length", round6(legs.legLength * kMm)}, {"hipWidth", round6(legs.hipWidth * kMm)}};
    gait::Params g;
    gait::resolve(g, legs);
    o["gait"] = QJsonObject{{"stepLength", round6(g.stepLength * kMm)}, {"sideStep", round6(g.sideStep * kMm)},
                            {"turnPerStep", round6(qRadiansToDegrees(g.turnPerStep))},
                            {"stepHeight", round6(g.stepHeight * kMm)}, {"stepTime", round6(g.stepTime)},
                            {"speed", round6(g.stepLength / g.stepTime * kMm)}, {"crouch", round6(g.crouch * kMm)},
                            {"sway", round6(g.sway * kMm)}, {"armSwing", round6(qRadiansToDegrees(g.armSwing))}};
    return o;
}

// ── Takes ────────────────────────────────────────────────────────────────────

void ApiServer::sampleTakes() {
    for (auto& [id, t] : m_takes) t.recorder->sample(*m_sim->automation());
}

QJsonValue ApiServer::takeStart(const QJsonObject& p, Call& c) {
    const Robot r = robotParam(p);
    const double rate = number(p, "rate", 0);
    if (rate < 0 || !std::isfinite(rate)) fail("bad_request", "rate must be positive (samples per second), or 0 for every scan");
    TakeRt t;
    t.peer = c.peer;
    t.recorder = std::make_unique<take::Recorder>(*m_scene, r.root, r.joints, rate);
    const int id = m_nextTake++;
    QJsonArray cols;
    for (const QString& col : t.recorder->take().columns) cols.append(col);
    m_takes[id] = std::move(t);
    return QJsonObject{{"take", id}, {"robot", r.name}, {"columns", cols}};
}

QJsonValue ApiServer::takeStatus(const QJsonObject& p, Call&) {
    const int id = int(number(p, "take", -1));
    auto it = m_takes.find(id);
    if (it == m_takes.end()) fail("not_found", QString("take %1 is not recording").arg(id));
    const take::Take& t = it->second.recorder->take();
    return QJsonObject{{"take", id}, {"robot", t.robot}, {"frames", int(t.rows.size())}, {"duration", round6(t.duration())}};
}

QJsonValue ApiServer::takeStop(const QJsonObject& p, Call&) {
    const int id = int(number(p, "take", -1));
    auto it = m_takes.find(id);
    if (it == m_takes.end()) fail("not_found", QString("take %1 is not recording").arg(id));
    const take::Take& t = it->second.recorder->take();
    QJsonArray cols, rows;
    for (const QString& col : t.columns) cols.append(col);
    for (const std::vector<double>& row : t.rows) {
        QJsonArray a;
        for (double v : row) a.append(std::round(v * 1000.0) / 1000.0);
        rows.append(a);
    }
    QJsonObject o{{"take", id}, {"robot", t.robot}, {"rate", round6(t.rate)}, {"columns", cols}, {"rows", rows}};
    // Kept as a motion clip in the project too
    if (given(p, "keep")) {
        QJsonObject q{{"name", text(p, "keep")}, {"replace", flag(p, "replace", false)},
                      {"robot", pathOf(*m_scene, it->second.recorder->root())}};
        take::Take copy = t;
        m_takes.erase(it);
        o["kept"] = addClip(q, std::move(copy), "Motion");
        return o;
    }
    m_takes.erase(it);
    return o;
}

QJsonValue ApiServer::robotPlay(const QJsonObject& p, Call& c) {
    const Robot r = robotParam(p);
    const QJsonArray cols = p.value("columns").toArray();
    const QJsonArray rows = p.value("rows").toArray();
    if (cols.isEmpty() || rows.isEmpty()) fail("bad_request", "\"columns\" and \"rows\" must be lists (a take)");
    take::Take t;
    for (const QJsonValue& v : cols) t.columns << v.toString();
    if (!t.columns.contains("t")) fail("bad_request", "a take needs a \"t\" column (seconds)");
    t.rows.reserve(size_t(rows.size()));
    for (int i = 0; i < rows.size(); ++i) {
        const QJsonArray row = rows[i].toArray();
        if (row.size() != cols.size()) fail("bad_request", QString("row %1 has %2 values for %3 columns").arg(i).arg(row.size()).arg(cols.size()));
        std::vector<double> v;
        v.reserve(size_t(row.size()));
        for (int k = 0; k < row.size(); ++k) {
            if (!row[k].isDouble()) fail("bad_request", QString("row %1: \"%2\" is not a number").arg(i).arg(t.columns[k]));
            v.push_back(row[k].toDouble());
        }
        t.rows.push_back(std::move(v));
    }
    QString err;
    std::shared_ptr<AutomationEngine::PlayRequest> play =
        AutomationEngine::playRequestFor(*m_scene, r.root, r.joints, t, flag(p, "place", true), &err);
    if (!play) fail("bad_request", err);
    play->relative = flag(p, "relative", false);
    play->speed = number(p, "speed", 1);
    AutomationEngine::MotionRequest req;
    req.kind = AutomationEngine::MotionKind::Play;
    req.play = play;
    req.label = "play";
    return submit(p, c, req);
}
