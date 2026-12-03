// Robot API: external I/O — the Modbus TCP server, the OPC UA server, and an
// OPC UA client for any server (a PLC's, an HMI's, this app's own).
#include "ApiServer.h"
#include "ApiCommon.h"
#include "ModbusServer.h"
#include "OpcUaClient.h"
#include "OpcUaServer.h"
#include "../physics/SimulationEngine.h"
#include <QJsonArray>
#include <QTimer>

using namespace apicommon;

void ApiServer::setModbus(ModbusServer* modbus) { m_modbus = modbus; }
void ApiServer::setOpcUa(OpcUaServer* opcua) { m_opcua = opcua; }

ModbusServer* ApiServer::modbus() {
    if (!m_modbus) m_modbus = new ModbusServer(m_scene, m_sim, this);
    return m_modbus;
}

OpcUaServer* ApiServer::opcua() {
    if (!m_opcua) m_opcua = new OpcUaServer(m_scene, m_sim, this);
    return m_opcua;
}

namespace {
QHostAddress addressParam(const QJsonObject& p) {
    return flag(p, "any", false) ? QHostAddress::Any : QHostAddress::LocalHost;
}

quint16 portParam(const QJsonObject& p, int fallback) {
    const double port = number(p, "port", fallback);
    if (port < 1 || port > 65535 || port != std::floor(port)) fail("bad_request", "\"port\" is 1 … 65535");
    return quint16(port);
}
} // namespace

// ── Modbus ───────────────────────────────────────────────────────────────────

QJsonValue ApiServer::modbusStatus(const QJsonObject&, Call&) {
    ModbusServer* m = modbus();
    QJsonArray map;
    for (const ModbusServer::Entry& e : ModbusServer::buildMap(*m_scene))
        map.append(QJsonObject{{"signal", e.signal}, {"table", ModbusServer::tableName(e.table)}, {"address", e.address},
                               {"words", e.words},
                               {"type", e.type == SignalType::Bool ? "bool" : e.type == SignalType::Int ? "int" : "real"}});
    int unaddressed = 0;
    for (const auto& [id, s] : m_scene->allSignals()) if (s.ioAddress < 0) ++unaddressed;
    QJsonObject o{{"running", m->isListening()}, {"clients", m->clientCount()}, {"requests", double(m->requestCount())},
                  {"map", map}, {"unaddressed", unaddressed},
                  {"problems", QJsonArray::fromStringList(ModbusServer::validate(*m_scene))}};
    if (m->isListening()) o["port"] = m->port();
    if (!m->lastError().isEmpty()) o["error"] = m->lastError();
    return o;
}

QJsonValue ApiServer::modbusStart(const QJsonObject& p, Call& c) {
    ModbusServer* m = modbus();
    m->stop();
    if (!m->start(portParam(p, 5020), addressParam(p))) fail("io_error", "Modbus can't listen: " + m->lastError());
    emit ioChanged();
    emit statusMessage(QString("An agent started the Modbus server on port %1").arg(m->port()));
    return modbusStatus(p, c);
}

QJsonValue ApiServer::modbusStop(const QJsonObject& p, Call& c) {
    modbus()->stop();
    emit ioChanged();
    return modbusStatus(p, c);
}

QJsonValue ApiServer::modbusAssign(const QJsonObject& p, Call& c) {
    requireEditable();
    const int n = ModbusServer::assignAddresses(*m_scene);
    if (n) m_scene->notifyAutomationChanged();
    QJsonObject o = modbusStatus(p, c).toObject();
    o["assigned"] = n;
    return o;
}

// ── OPC UA server ────────────────────────────────────────────────────────────

QJsonValue ApiServer::opcuaStatus(const QJsonObject&, Call&) {
    OpcUaServer* u = opcua();
    QJsonObject o{{"available", OpcUaServer::available()}, {"running", u->isListening()},
                  {"nodes", int(OpcUaServer::buildNodes(*m_scene).size())}, {"namespace", OpcUaServer::kNamespaceUri}};
    if (u->isListening()) {
        o["endpoint"] = u->endpointUrl();
        o["sessions"] = u->sessionCount();
    }
    QJsonObject held;
    for (auto it = u->heldInputs().begin(); it != u->heldInputs().end(); ++it) held[it.key()] = it.value();
    if (!held.isEmpty()) o["heldInputs"] = held;
    if (!u->lastError().isEmpty()) o["error"] = u->lastError();
    return o;
}

QJsonValue ApiServer::opcuaStart(const QJsonObject& p, Call& c) {
    if (!OpcUaServer::available()) fail("not_available", "this MotionStudio was built without OPC UA");
    OpcUaServer* u = opcua();
    u->stop();
    if (!u->start(portParam(p, OpcUaServer::kDefaultPort), addressParam(p)))
        fail("io_error", "OPC UA can't start: " + u->lastError());
    emit ioChanged();
    emit statusMessage("An agent started the OPC UA server at " + u->endpointUrl());
    return opcuaStatus(p, c);
}

QJsonValue ApiServer::opcuaStop(const QJsonObject& p, Call& c) {
    opcua()->stop();
    emit ioChanged();
    return opcuaStatus(p, c);
}

QJsonValue ApiServer::opcuaNodes(const QJsonObject& p, Call&) {
    if (flag(p, "csv", false)) return QJsonObject{{"csv", OpcUaServer::nodeListCsv(*m_scene)}};
    QJsonArray out;
    for (const OpcUaServer::Node& n : OpcUaServer::buildNodes(*m_scene))
        out.append(QJsonObject{{"nodeId", "ns=1;s=" + n.nodeId}, {"path", n.path},
                               {"type", n.type == SignalType::Bool ? "Boolean" : n.type == SignalType::Int ? "Int32" : "Double"},
                               {"writable", n.writable}, {"description", n.description}});
    return out;
}

// ── OPC UA client ────────────────────────────────────────────────────────────

OpcUaClient* ApiServer::uaClient() {
    if (!OpcUaClient::available()) fail("not_available", "this MotionStudio was built without OPC UA");
    if (m_uaClient) return m_uaClient;
    m_uaClient = new OpcUaClient(this);
    connect(m_uaClient, &OpcUaClient::valueChanged, this,
            [this](const QString& node, const QVariant& v, const QString& type, const QString& status) {
                UaValue& x = m_uaValues[node];
                x.value = v;
                x.type = type;
                x.status = status;
                x.have = true;
            });
    connect(m_uaClient, &OpcUaClient::watched, this, [this](const QString& node, const QString& name, bool writable, const QString& error) {
        if (!error.isEmpty()) return;
        UaValue& x = m_uaValues[node];
        x.name = name;
        x.writable = writable;
    });
    connect(m_uaClient, &OpcUaClient::connectionChanged, this, [this](bool connected, const QString&) {
        if (!connected) m_uaValues.clear();
    });
    return m_uaClient;
}

// Answers a call once: `arm` connects signals (with `guard` as their context)
// and calls `done` with the reply; an empty reply only ends the wait (another
// call answers). After `seconds` without one, a timeout error.
void ApiServer::answerWhen(Call& c, double seconds, const UaArm& arm) {
    c.async = true;
    const int peer = c.peer;
    const QJsonValue id = c.id;
    auto answered = std::make_shared<bool>(false);
    QObject* guard = new QObject(this);
    std::function<void(QJsonObject)> done = [this, peer, id, answered, guard](QJsonObject reply) {
        if (*answered) return;
        *answered = true;
        if (!reply.isEmpty()) answerLater(peer, id, reply);
        guard->deleteLater();   // drops its connections and the timer
    };
    QTimer::singleShot(int(seconds * 1000), guard, [done] {
        done(QJsonObject{{"error", QJsonObject{{"code", "timeout"}, {"message", "the OPC UA server didn't answer in time"}}}});
    });
    arm(done, guard);
}

namespace {
QJsonObject ok(const QJsonValue& v) { return QJsonObject{{"result", v}}; }
QJsonObject err(const QString& code, const QString& message) {
    return QJsonObject{{"error", QJsonObject{{"code", code}, {"message", message}}}};
}
QString kindName(OpcUaClient::NodeKind k) {
    return k == OpcUaClient::NodeKind::Object ? "object" : k == OpcUaClient::NodeKind::Variable ? "variable"
         : k == OpcUaClient::NodeKind::Method ? "method" : "other";
}
} // namespace

QJsonObject ApiServer::uaStatusJson() const {
    QJsonObject o{{"connected", m_uaClient && m_uaClient->isConnected()}};
    if (m_uaClient && m_uaClient->isConnected()) {
        o["url"] = m_uaClient->url();
        o["motionStudio"] = m_uaClient->motionStudioNamespace() >= 0;
        if (m_uaClient->motionStudioNamespace() >= 0) o["namespace"] = m_uaClient->motionStudioNamespace();
    }
    return o;
}

QJsonValue ApiServer::uaClientStatus(const QJsonObject&, Call&) {
    if (!OpcUaClient::available()) return QJsonObject{{"available", false}, {"connected", false}};
    return uaStatusJson();
}

QJsonValue ApiServer::uaClientConnect(const QJsonObject& p, Call& c) {
    OpcUaClient* ua = uaClient();
    const QString url = text(p, "url");
    if (!url.startsWith("opc.tcp://")) fail("bad_request", "an OPC UA address starts with opc.tcp:// (opc.tcp://127.0.0.1:4840)");
    if (ua->isConnected() && ua->url() == url) return uaStatusJson();
    answerWhen(c, number(p, "timeout", 10), [this, ua, url](auto done, QObject* guard) {
        connect(ua, &OpcUaClient::connectionChanged, guard, [this, done](bool connected, const QString& message) mutable {
            if (connected) done(ok(uaStatusJson()));
            else done(err("io_error", "could not connect: " + message));
        });
        ua->connectTo(url);
    });
    return {};
}

QJsonValue ApiServer::uaClientDisconnect(const QJsonObject&, Call&) {
    if (m_uaClient) m_uaClient->disconnectFromServer();
    m_uaValues.clear();
    return QJsonObject{{"connected", false}};
}

void ApiServer::requireUaConnected() {
    if (!uaClient()->isConnected()) fail("bad_request", "not connected: opcuaClient.connect first");
}

QJsonValue ApiServer::uaClientBrowse(const QJsonObject& p, Call& c) {
    requireUaConnected();
    const QString node = given(p, "node") ? text(p, "node") : QString(OpcUaClient::kObjectsFolder);
    OpcUaClient* ua = m_uaClient;
    answerWhen(c, 10, [ua, node](auto done, QObject* guard) {
        connect(ua, &OpcUaClient::browsed, guard,
                [node, done](const QString& parent, const QList<OpcUaClient::BrowseItem>& children, const QString& error) mutable {
                    if (parent != node) return;
                    if (!error.isEmpty()) return done(err("bad_request", error));
                    QJsonArray out;
                    for (const OpcUaClient::BrowseItem& b : children)
                        out.append(QJsonObject{{"nodeId", b.nodeId}, {"name", b.name}, {"kind", kindName(b.kind)}});
                    done(ok(QJsonObject{{"node", node}, {"children", out}}));
                });
        ua->browse(node);
    });
    return {};
}

QJsonObject ApiServer::uaValueJson(const QString& node) const {
    const UaValue& x = m_uaValues.value(node);
    return QJsonObject{{"node", node}, {"name", x.name}, {"value", QJsonValue::fromVariant(x.value)}, {"type", x.type},
                       {"status", x.status}, {"writable", x.writable}};
}

// Subscribes to `node` (once; later reads answer from the subscription) and
// calls `then` with its first value, or answers an error
void ApiServer::withUaValue(Call& c, const QString& node, std::function<QJsonObject()> then) {
    if (m_uaValues.value(node).have) {
        answerWhen(c, 1, [then](auto done, QObject*) mutable { done(then()); });
        return;
    }
    OpcUaClient* ua = m_uaClient;
    answerWhen(c, 10, [this, ua, node, then](auto done, QObject* guard) {
        connect(ua, &OpcUaClient::watched, guard,
                [node, done](const QString& n, const QString&, bool, const QString& error) mutable {
                    if (n == node && !error.isEmpty()) done(err("bad_request", QString("%1: %2").arg(node, error)));
                });
        connect(ua, &OpcUaClient::valueChanged, guard, [this, node, done, then](const QString& n) mutable {
            if (n == node && m_uaValues.value(node).have) done(then());
        });
        ua->watch(node);
    });
}

QJsonValue ApiServer::uaClientRead(const QJsonObject& p, Call& c) {
    requireUaConnected();
    const QString node = text(p, "node");
    withUaValue(c, node, [this, node] { return ok(uaValueJson(node)); });
    return {};
}

QJsonValue ApiServer::uaClientWrite(const QJsonObject& p, Call& c) {
    requireUaConnected();
    const QString node = text(p, "node");
    if (!p.contains("value")) fail("bad_request", "give a \"value\"");
    const QVariant value = p.value("value").toVariant();
    const int peer = c.peer;
    const QJsonValue id = c.id;
    OpcUaClient* ua = m_uaClient;
    // The type comes from the node's value, so read it first
    withUaValue(c, node, [this, ua, node, value, peer, id]() -> QJsonObject {
        Call later;
        later.peer = peer;
        later.id = id;
        answerWhen(later, 10, [this, ua, node, value](auto done, QObject* guard) {
            connect(ua, &OpcUaClient::written, guard, [this, node, value, done](const QString& n, const QString& error) mutable {
                if (n != node) return;
                if (!error.isEmpty()) return done(err("bad_request", QString("%1: %2").arg(node, error)));
                QJsonObject o = uaValueJson(node);
                o["value"] = QJsonValue::fromVariant(value);
                o["written"] = true;
                done(ok(o));
            });
            ua->write(node, value, m_uaValues.value(node).type);
        });
        return {};   // answered by the write
    });
    return {};
}

QJsonValue ApiServer::uaClientCall(const QJsonObject& p, Call& c) {
    requireUaConnected();
    const QString object = text(p, "object"), method = text(p, "method");
    OpcUaClient* ua = m_uaClient;
    answerWhen(c, 10, [ua, object, method](auto done, QObject* guard) {
        connect(ua, &OpcUaClient::called, guard, [method, done](const QString& m, const QString& error) mutable {
            if (m != method) return;
            if (!error.isEmpty()) return done(err("bad_request", QString("%1: %2").arg(method, error)));
            done(ok(QJsonObject{{"method", method}, {"called", true}}));
        });
        ua->call(object, method);
    });
    return {};
}
